// SPDX-License-Identifier: GPL-2.0
/*
 * The main window's input capture (the DE firmware's M0_CAP) as a V4L2 capture
 * device: the whole input frame as the display pipeline receives it, 10-bit
 * YCbCr 4:4:4, full size. Its ring of three frames is the firmware's own, exposed
 * as it is (one vb2 buffer per slot); a grab freezes the window's input and hands
 * out the frame the display is reading (MIF_R_M0_OSC0), complete and held still
 * while userspace has it.
 */

#include <linux/delay.h>
#include <linux/io.h>

#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-v4l2.h>

#include "lg1314_drm.h"

#define DE_CMD_SET_WIN_FREEZE	0x53	/* LX_DE_WIN_FREEZE_T {win, enable, location} */
#define  FREEZE_LOC_INPUT	1

/* where the firmware places M0_CAP's ring in the memory layout we give it */
#define CAP_Y_OFF		0x0		/* in de-prew */
#define CAP_C_OFF		0x2790000	/* in de-frm */
#define CAP_RING		3
#define CAP_TRIES		3

/* the display's read addresses for the main window (MIF_R_M0_OSC0) */
#define MIF_R_M0_OSC0_Y		0xc9007c2c
#define MIF_R_M0_OSC0_C		0xc9007e2c

/* 10-bit samples, four in five bytes, MSB first; CbCr interleaved per pixel */
#define CAP_PIX_FMT		v4l2_fourcc('L', 'G', '4', 'A')
#define CAP_PITCH_Y(w)		((w) * 10 / 8)
#define CAP_PITCH_C(w)		((w) * 20 / 8)
#define CAP_SETTLE_MS		40		/* two frames at 50 Hz */

struct cap_buf {
	struct vb2_v4l2_buffer	vb;
	struct list_head	list;
};

struct lg1314_cap {
	struct lg1314_capbuf	cb;		/* first: the queue's drv_priv */
	struct lg1314_drm	*lg;
	struct v4l2_device	v4l2;
	struct video_device	vdev;
	struct vb2_queue	q;
	struct mutex		lock;		/* the device's ioctls */
	void __iomem		*mif_y, *mif_c;
	struct list_head	queued;		/* under lock */
	u32			width, height;
	bool			frozen;
	u32			sequence;
};

/*
 * Freeze (or release) the input of every window carrying the picture: window 0,
 * and window 1 too for a picture split over the receiver ports (each window runs
 * one path; with only window 0 frozen the capture stage's chroma goes wrong).
 */
static int cap_freeze(struct lg1314_cap *c, bool on)
{
	int wins = c->lg->input.sig.split > 1 ? 2 : 1, i, ret = 0;

	if (c->frozen == on)
		return 0;
	for (i = 0; i < wins; i++) {
		int win = on ? i : wins - 1 - i;
		u32 cmd[3] = { win, on, FREEZE_LOC_INPUT };

		ret = lg1314_de_cmd(c->lg, DE_CMD_SET_WIN_FREEZE, cmd, sizeof(cmd)) ?: ret;
	}
	if (!ret)
		c->frozen = on;
	return ret;
}

/* The shown input's size; the capture stage only runs while an input is shown. */
static int cap_source(struct lg1314_cap *c, u32 *w, u32 *h)
{
	struct lg1314_drm *lg = c->lg;

	if (!lg->input.shown)
		return -ENOLINK;
	*w = lg->input.sig.timings.bt.width;
	*h = lg->input.sig.timings.bt.height;
	return *w && *h ? 0 : -ENOLINK;
}

static int cap_layout(struct lg1314_cap *c)
{
	struct lg1314_de_mem *m = &c->lg->de_mem;
	u32 w, h;
	int ret = cap_source(c, &w, &h), i;

	if (ret)
		return ret;
	c->width = w;
	c->height = h;
	c->cb.nbufs = CAP_RING;
	c->cb.y_size = CAP_PITCH_Y(w) * h;
	c->cb.c_size = CAP_PITCH_C(w) * h;
	for (i = 0; i < CAP_RING; i++) {
		c->cb.y[i] = m->prew.start + CAP_Y_OFF + i * ALIGN(c->cb.y_size, SZ_4K);
		c->cb.c[i] = m->frm.start + CAP_C_OFF + i * ALIGN(c->cb.c_size, SZ_4K);
	}
	if (c->cb.y[CAP_RING - 1] + c->cb.y_size > m->prew.end + 1 ||
	    c->cb.c[CAP_RING - 1] + c->cb.c_size > m->frm.end + 1)
		return -ERANGE;
	return 0;
}

/* The ring slot the display is reading, or -1 if it isn't one of ours. */
static int cap_shown_slot(struct lg1314_cap *c)
{
	u32 y = readl(c->mif_y), cc = readl(c->mif_c);
	int i;

	for (i = 0; i < CAP_RING; i++)
		if (y == c->cb.y[i] && cc == c->cb.c[i])
			return i;
	dev_warn_ratelimited(c->lg->dev, "input capture: display reads %#x/%#x, not a ring slot\n",
			     y, cc);
	return -1;
}

static struct cap_buf *cap_take_queued(struct lg1314_cap *c, unsigned int index)
{
	struct cap_buf *b;

	list_for_each_entry(b, &c->queued, list) {
		if (b->vb.vb2_buf.index == index) {
			list_del(&b->list);
			return b;
		}
	}
	return NULL;
}

/* Freeze on a fresh frame and hand it out, if userspace has its slot queued. */
static void cap_grab(struct lg1314_cap *c)
{
	struct cap_buf *b = NULL;
	int tries, slot;

	for (tries = 0; tries < CAP_TRIES && !b; tries++) {
		cap_freeze(c, false);
		msleep(CAP_SETTLE_MS);
		if (cap_freeze(c, true))
			break;
		msleep(CAP_SETTLE_MS);
		slot = cap_shown_slot(c);
		if (slot < 0)
			break;
		b = cap_take_queued(c, slot);
	}
	if (!b)
		return;		/* stays frozen or not; the next QBUF tries again */
	b->vb.sequence = c->sequence++;
	b->vb.field = V4L2_FIELD_NONE;
	b->vb.vb2_buf.timestamp = ktime_get_ns();
	vb2_set_plane_payload(&b->vb.vb2_buf, 0, c->cb.y_size);
	vb2_set_plane_payload(&b->vb.vb2_buf, 1, c->cb.c_size);
	vb2_buffer_done(&b->vb.vb2_buf, VB2_BUF_STATE_DONE);
}

/* ---- buffers ---- */

static int cap_queue_setup(struct vb2_queue *q, unsigned int *nbuffers, unsigned int *nplanes,
			   unsigned int sizes[], struct device *alloc_devs[])
{
	struct lg1314_cap *c = vb2_get_drv_priv(q);
	int ret = cap_layout(c);

	if (ret)
		return ret;
	*nbuffers = CAP_RING;
	if (*nplanes)
		return *nplanes == 2 && sizes[0] >= c->cb.y_size && sizes[1] >= c->cb.c_size ?
		       0 : -EINVAL;
	*nplanes = 2;
	sizes[0] = c->cb.y_size;
	sizes[1] = c->cb.c_size;
	return 0;
}

/* Each QBUF while streaming brings back a frame taken after it. */
static void cap_buf_queue(struct vb2_buffer *vb)
{
	struct lg1314_cap *c = vb2_get_drv_priv(vb->vb2_queue);
	struct cap_buf *b = container_of(to_vb2_v4l2_buffer(vb), struct cap_buf, vb);

	list_add_tail(&b->list, &c->queued);
	if (vb2_start_streaming_called(vb->vb2_queue))
		cap_grab(c);
}

static int cap_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct lg1314_cap *c = vb2_get_drv_priv(q);

	c->sequence = 0;
	cap_grab(c);
	return 0;
}

static void cap_stop_streaming(struct vb2_queue *q)
{
	struct lg1314_cap *c = vb2_get_drv_priv(q);
	struct cap_buf *b, *n;

	cap_freeze(c, false);
	list_for_each_entry_safe(b, n, &c->queued, list) {
		list_del(&b->list);
		vb2_buffer_done(&b->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops cap_qops = {
	.queue_setup		= cap_queue_setup,
	.buf_queue		= cap_buf_queue,
	.start_streaming	= cap_start_streaming,
	.stop_streaming		= cap_stop_streaming,
};

/* ---- ioctls ---- */

static int cap_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "lg1314-cap", sizeof(cap->driver));
	strscpy(cap->card, "LG1314 input capture (M0_CAP)", sizeof(cap->card));
	return 0;
}

static int cap_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = CAP_PIX_FMT;
	strscpy(f->description, "10-bit YCbCr 4:4:4 packed (LG M0_CAP)",
		sizeof(f->description));
	return 0;
}

static int cap_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct lg1314_cap *c = video_drvdata(file);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	u32 w = 0, h = 0;

	if (vb2_is_busy(&c->q)) {
		w = c->width;
		h = c->height;
	} else {
		cap_source(c, &w, &h);
	}
	memset(pix, 0, sizeof(*pix));
	pix->width = w;
	pix->height = h;
	pix->pixelformat = CAP_PIX_FMT;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_REC709;
	pix->num_planes = 2;
	pix->plane_fmt[0].bytesperline = CAP_PITCH_Y(w);
	pix->plane_fmt[0].sizeimage = CAP_PITCH_Y(w) * h;
	pix->plane_fmt[1].bytesperline = CAP_PITCH_C(w);
	pix->plane_fmt[1].sizeimage = CAP_PITCH_C(w) * h;
	return 0;
}

static const struct v4l2_ioctl_ops cap_ioctl_ops = {
	.vidioc_querycap		= cap_querycap,
	.vidioc_enum_fmt_vid_cap	= cap_enum_fmt,
	.vidioc_g_fmt_vid_cap_mplane	= cap_g_fmt,
	.vidioc_s_fmt_vid_cap_mplane	= cap_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane	= cap_g_fmt,
	.vidioc_reqbufs			= vb2_ioctl_reqbufs,
	.vidioc_querybuf		= vb2_ioctl_querybuf,
	.vidioc_qbuf			= vb2_ioctl_qbuf,
	.vidioc_dqbuf			= vb2_ioctl_dqbuf,
	.vidioc_expbuf			= vb2_ioctl_expbuf,
	.vidioc_streamon		= vb2_ioctl_streamon,
	.vidioc_streamoff		= vb2_ioctl_streamoff,
};

static int cap_release(struct file *file)
{
	struct lg1314_cap *c = video_drvdata(file);
	int ret = vb2_fop_release(file);

	mutex_lock(&c->lock);
	if (!vb2_is_busy(&c->q))
		cap_freeze(c, false);
	mutex_unlock(&c->lock);
	return ret;
}

static const struct v4l2_file_operations cap_fops = {
	.owner		= THIS_MODULE,
	.open		= v4l2_fh_open,
	.release	= cap_release,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= vb2_fop_mmap,
	.poll		= vb2_fop_poll,
};

int lg1314_cap_init(struct lg1314_drm *lg)
{
	struct device *dev = lg->dev;
	struct lg1314_cap *c;
	int ret;

	if (!lg->de_mem.prew.start || !lg->de_mem.frm.start)
		return -ENODEV;
	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->lg = lg;
	mutex_init(&c->lock);
	INIT_LIST_HEAD(&c->queued);
	c->mif_y = devm_ioremap(dev, MIF_R_M0_OSC0_Y, 4);
	c->mif_c = devm_ioremap(dev, MIF_R_M0_OSC0_C, 4);
	if (!c->mif_y || !c->mif_c)
		return -ENOMEM;

	ret = v4l2_device_register(dev, &c->v4l2);
	if (ret)
		return ret;

	c->q.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	c->q.io_modes = VB2_MMAP | VB2_DMABUF;
	c->q.drv_priv = c;
	c->q.buf_struct_size = sizeof(struct cap_buf);
	c->q.ops = &cap_qops;
	c->q.mem_ops = &lg1314_capbuf_mem_ops;
	c->q.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	c->q.min_reqbufs_allocation = CAP_RING;
	c->q.lock = &c->lock;
	c->q.dev = dev;
	ret = vb2_queue_init(&c->q);
	if (ret)
		goto err;

	strscpy(c->vdev.name, "lg1314-cap", sizeof(c->vdev.name));
	c->vdev.fops = &cap_fops;
	c->vdev.ioctl_ops = &cap_ioctl_ops;
	c->vdev.release = video_device_release_empty;
	c->vdev.v4l2_dev = &c->v4l2;
	c->vdev.queue = &c->q;
	c->vdev.lock = &c->lock;
	c->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(&c->vdev, c);
	ret = video_register_device(&c->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err;
	lg->cap = c;
	dev_info(dev, "input capture (M0_CAP) as /dev/video%d\n", c->vdev.num);
	return 0;

err:
	v4l2_device_unregister(&c->v4l2);
	return ret;
}

void lg1314_cap_fini(struct lg1314_drm *lg)
{
	struct lg1314_cap *c = lg->cap;

	if (!c)
		return;
	video_unregister_device(&c->vdev);
	v4l2_device_unregister(&c->v4l2);
	lg->cap = NULL;
}
