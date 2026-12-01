// SPDX-License-Identifier: GPL-2.0
/*
 * Video-to-memory (VTM) as a V4L2 capture device: the DE firmware writes a
 * scaled copy of the main window's video (no OSD), 8-bit NV12 at a size asked
 * for, into a ring of its own buffers in de-vt, while the picture carries on.
 *
 * The buffers are exposed as they are, zero-copy. Nothing holds a dequeued
 * buffer: the firmware comes back to it after a few frames, so a streaming
 * consumer has to be done with it (or have copied it) by then. A single-frame
 * grab stops streaming after its DQBUF, which stops the writes.
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/workqueue.h>

#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-v4l2.h>

#include "lg1314_drm.h"

#define DE_CMD_GET_FRAME_FOR_WEBOS	0x4d	/* {u32 win, u32 block address, u32 enable} */

/* LX_DE_VTM_FRAME_INFO_T: the request, then the firmware's copy */
#define VTM_COPY		0x80
#define VTM_ADDR		0x04
#define VTM_EN			0x08
#define VTM_RATE		0x0c	/* display frames skipped between captures */
#define VTM_FLAGS		0x10	/* u8 frz, isSecure, location, buffer count */
#define  VTM_FLAGS_VAL(loc, count) (0xff << 8 | (loc) << 16 | (count) << 24)
#define  VTM_LOC_SOURCE		0
#define  VTM_LOC_DISPLAY	1
#define VTM_STRIDE		0x14
#define VTM_Y(i)		(0x1c + (i) * 4)
#define VTM_C(i)		(0x30 + (i) * 4)
#define VTM_R_IDX		0x44
#define VTM_WIN_SIZE		0x54	/* u16 w, h: what it writes */
#define VTM_EXT_LOC		0x64
#define VTM_CROP		0x68	/* u16 w, h, x, y */
#define VTM_OUT			0x70	/* u16 w, h, x, y */
#define VTM_EXT_RATE		0x78

#define VTM_BUFS		LG1314_CAPBUF_MAX
#define VTM_POLL_MS		2
#define VTM_START_MS		1000
#define VTM_MAX_W		1920
#define VTM_MAX_H		1080
#define VTM_MIN			64
#define VTM_MAX_FPS		60

struct vtm_buf {
	struct vb2_v4l2_buffer	vb;
	struct list_head	list;
};

struct lg1314_vtm {
	struct lg1314_capbuf	cb;		/* first: the queue's drv_priv */
	struct lg1314_drm	*lg;
	struct v4l2_device	v4l2;
	struct video_device	vdev;
	struct vb2_queue	q;
	struct mutex		lock;		/* the device's ioctls */
	void __iomem		*blk;

	bool			on;
	bool			ring_known;	/* cb filled in for width x height */
	u32			width, height;	/* asked for */
	u32			stride;
	u32			fps;		/* asked for; 0: as many as it can */

	spinlock_t		slock;		/* queued */
	struct list_head	queued;
	u32			last_idx;
	u32			sequence;
	struct delayed_work	poll;
};

static u32 vtm_rd(struct lg1314_vtm *v, u32 off)
{
	return readl(v->blk + VTM_COPY + off);
}

static void vtm_wr_both(struct lg1314_vtm *v, u32 off, u32 val)
{
	writel(val, v->blk + off);
	writel(val, v->blk + VTM_COPY + off);
}

static int vtm_cmd(struct lg1314_vtm *v, u32 enable)
{
	u32 cmd[3] = { 0, (u32)v->lg->de_mem.fw_m0.start, enable };

	return lg1314_de_cmd(v->lg, DE_CMD_GET_FRAME_FOR_WEBOS, cmd, sizeof(cmd));
}

/* The source tap mangles split inputs' chroma; the display tap doesn't. */
static u32 vtm_location(struct lg1314_drm *lg)
{
	return lg->input.shown && lg->input.sig.split > 1 ? VTM_LOC_DISPLAY : VTM_LOC_SOURCE;
}

static u32 vtm_display_hz(struct lg1314_drm *lg)
{
	u32 hz = READ_ONCE(lg->input.panel_hz);

	return hz ?: lg1314_panel_hz(lg->refresh_mhz);
}

static u32 vtm_skip(struct lg1314_vtm *v)
{
	u32 hz = vtm_display_hz(v->lg);

	return v->fps ? max(DIV_ROUND_CLOSEST(hz, v->fps), 1U) - 1 : 0;
}

static u32 vtm_actual_fps(struct lg1314_vtm *v)
{
	return min(vtm_display_hz(v->lg) / (vtm_skip(v) + 1), VTM_MAX_FPS);
}

/* The main window's source size: the HDMI input shown, or the video plane's. */
static int vtm_source(struct lg1314_drm *lg, u32 *w, u32 *h)
{
	if (lg->input.shown) {
		*w = lg->input.sig.timings.bt.width;
		*h = lg->input.sig.timings.bt.height;
	} else if (lg->video.src_set && lg->video.in.w) {
		*w = lg->video.in.w;
		*h = lg->video.in.h;
	} else {
		return -ENOLINK;
	}
	return 0;
}

static void vtm_stop(struct lg1314_vtm *v)
{
	if (!v->on)
		return;
	vtm_wr_both(v, VTM_EN, 0);
	vtm_cmd(v, 0);
	v->on = false;
}

static bool vtm_addr_ok(u32 a)
{
	return a && a != 0xffffffff;
}

/* Start capturing at width x height; learn (or check) the firmware's ring. */
static int vtm_start(struct lg1314_vtm *v)
{
	struct lg1314_capbuf cb = { .nbufs = VTM_BUFS };
	u32 sw, sh, loc, want = v->height << 16 | v->width;
	unsigned long timeout;
	int ret, i;

	if (v->on)
		return 0;
	ret = vtm_source(v->lg, &sw, &sh);
	if (ret)
		return ret;
	loc = vtm_location(v->lg);

	memset_io(v->blk, 0, 2 * VTM_COPY);
	vtm_wr_both(v, VTM_ADDR, v->lg->de_mem.fw_m0.start);
	vtm_wr_both(v, VTM_EN, 1);
	vtm_wr_both(v, VTM_RATE, vtm_skip(v));
	vtm_wr_both(v, VTM_FLAGS, VTM_FLAGS_VAL(loc, VTM_BUFS));
	vtm_wr_both(v, VTM_EXT_LOC, loc);
	vtm_wr_both(v, VTM_CROP, sh << 16 | sw);
	vtm_wr_both(v, VTM_OUT, want);
	vtm_wr_both(v, VTM_EXT_RATE, vtm_skip(v));
	/* where the ring may go */
	writel(v->lg->de_mem.vt.start, v->blk + VTM_Y(0));
	writel(v->lg->de_mem.vt.start, v->blk + VTM_C(0));
	ret = vtm_cmd(v, 1);
	if (ret)
		return ret;
	v->on = true;

	timeout = jiffies + msecs_to_jiffies(VTM_START_MS);
	while (!vtm_addr_ok(vtm_rd(v, VTM_Y(0))) || vtm_rd(v, VTM_WIN_SIZE) != want) {
		if (time_after(jiffies, timeout)) {
			vtm_stop(v);
			return -ENOLINK;
		}
		msleep(10);
	}
	v->stride = vtm_rd(v, VTM_STRIDE);
	cb.y_size = v->stride * v->height;
	cb.c_size = v->stride * v->height / 2;
	for (i = 0; i < VTM_BUFS; i++) {
		cb.y[i] = vtm_rd(v, VTM_Y(i));
		cb.c[i] = vtm_rd(v, VTM_C(i));
		if (!vtm_addr_ok(cb.y[i]) || !vtm_addr_ok(cb.c[i])) {
			vtm_stop(v);
			return -EIO;
		}
	}
	if (v->ring_known && (cb.y_size != v->cb.y_size ||
			      memcmp(cb.y, v->cb.y, sizeof(cb.y)) ||
			      memcmp(cb.c, v->cb.c, sizeof(cb.c)))) {
		/* buffers are mapped where the ring was: don't hand out others */
		dev_warn(v->lg->dev, "VTM ring moved; reallocate the buffers\n");
		vtm_stop(v);
		return -EAGAIN;
	}
	v->cb = cb;
	v->ring_known = true;
	return 0;
}

/* ---- frames ---- */

static void vtm_poll(struct work_struct *work)
{
	struct lg1314_vtm *v = container_of(work, struct lg1314_vtm, poll.work);
	struct vtm_buf *b, *found = NULL;
	unsigned long flags;
	u32 idx = vtm_rd(v, VTM_R_IDX);

	if (idx < VTM_BUFS && idx != v->last_idx) {
		spin_lock_irqsave(&v->slock, flags);
		list_for_each_entry(b, &v->queued, list) {
			if (b->vb.vb2_buf.index == idx) {
				found = b;
				list_del(&b->list);
				break;
			}
		}
		spin_unlock_irqrestore(&v->slock, flags);
		v->last_idx = idx;
		if (found) {
			found->vb.sequence = v->sequence++;
			found->vb.vb2_buf.timestamp = ktime_get_ns();
			found->vb.field = V4L2_FIELD_NONE;
			vb2_set_plane_payload(&found->vb.vb2_buf, 0, v->cb.y_size);
			vb2_set_plane_payload(&found->vb.vb2_buf, 1, v->cb.c_size);
			vb2_buffer_done(&found->vb.vb2_buf, VB2_BUF_STATE_DONE);
		}
	}
	schedule_delayed_work(&v->poll, msecs_to_jiffies(VTM_POLL_MS));
}

static int vtm_queue_setup(struct vb2_queue *q, unsigned int *nbuffers, unsigned int *nplanes,
			   unsigned int sizes[], struct device *alloc_devs[])
{
	struct lg1314_vtm *v = vb2_get_drv_priv(q);
	int ret;

	/* the ring's addresses come from the firmware */
	v->ring_known = false;
	ret = vtm_start(v);
	if (ret)
		return ret;
	*nbuffers = VTM_BUFS;
	if (*nplanes)
		return *nplanes == 2 && sizes[0] >= v->cb.y_size && sizes[1] >= v->cb.c_size ?
		       0 : -EINVAL;
	*nplanes = 2;
	sizes[0] = v->cb.y_size;
	sizes[1] = v->cb.c_size;
	return 0;
}

static void vtm_buf_queue(struct vb2_buffer *vb)
{
	struct lg1314_vtm *v = vb2_get_drv_priv(vb->vb2_queue);
	struct vtm_buf *b = container_of(to_vb2_v4l2_buffer(vb), struct vtm_buf, vb);
	unsigned long flags;

	spin_lock_irqsave(&v->slock, flags);
	list_add_tail(&b->list, &v->queued);
	spin_unlock_irqrestore(&v->slock, flags);
}

static void vtm_return_all(struct lg1314_vtm *v, enum vb2_buffer_state state)
{
	struct vtm_buf *b, *n;
	unsigned long flags;

	spin_lock_irqsave(&v->slock, flags);
	list_for_each_entry_safe(b, n, &v->queued, list) {
		list_del(&b->list);
		vb2_buffer_done(&b->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&v->slock, flags);
}

static int vtm_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct lg1314_vtm *v = vb2_get_drv_priv(q);
	int ret = vtm_start(v);

	if (ret) {
		vtm_return_all(v, VB2_BUF_STATE_QUEUED);
		return ret;
	}
	v->last_idx = vtm_rd(v, VTM_R_IDX);
	v->sequence = 0;
	schedule_delayed_work(&v->poll, 0);
	return 0;
}

static void vtm_stop_streaming(struct vb2_queue *q)
{
	struct lg1314_vtm *v = vb2_get_drv_priv(q);

	cancel_delayed_work_sync(&v->poll);
	vtm_stop(v);
	vtm_return_all(v, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops vtm_qops = {
	.queue_setup		= vtm_queue_setup,
	.buf_queue		= vtm_buf_queue,
	.start_streaming	= vtm_start_streaming,
	.stop_streaming		= vtm_stop_streaming,
};

/* ---- ioctls ---- */

static int vtm_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "lg1314-vtm", sizeof(cap->driver));
	strscpy(cap->card, "LG1314 scaled video capture (VTM)", sizeof(cap->card));
	return 0;
}

static int vtm_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_NV12M;
	return 0;
}

static void vtm_fill_fmt(struct v4l2_pix_format_mplane *pix, u32 w, u32 h)
{
	memset(pix, 0, sizeof(*pix));
	pix->width = w;
	pix->height = h;
	pix->pixelformat = V4L2_PIX_FMT_NV12M;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_REC709;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_709;
	pix->quantization = V4L2_QUANTIZATION_LIM_RANGE;
	pix->num_planes = 2;
	/* the firmware's stride is the width */
	pix->plane_fmt[0].bytesperline = w;
	pix->plane_fmt[0].sizeimage = w * h;
	pix->plane_fmt[1].bytesperline = w;
	pix->plane_fmt[1].sizeimage = w * h / 2;
}

static int vtm_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct lg1314_vtm *v = video_drvdata(file);

	vtm_fill_fmt(&f->fmt.pix_mp, v->width, v->height);
	return 0;
}

static int vtm_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;

	vtm_fill_fmt(pix, clamp(ALIGN(pix->width, 16), VTM_MIN, VTM_MAX_W),
		     clamp(ALIGN(pix->height, 2), VTM_MIN, VTM_MAX_H));
	return 0;
}

static int vtm_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct lg1314_vtm *v = video_drvdata(file);

	if (vb2_is_busy(&v->q))
		return -EBUSY;
	vtm_try_fmt(file, priv, f);
	v->width = f->fmt.pix_mp.width;
	v->height = f->fmt.pix_mp.height;
	return 0;
}

static int vtm_g_parm(struct file *file, void *priv, struct v4l2_streamparm *a)
{
	struct lg1314_vtm *v = video_drvdata(file);
	struct v4l2_captureparm *cp = &a->parm.capture;

	memset(cp, 0, sizeof(*cp));
	cp->capability = V4L2_CAP_TIMEPERFRAME;
	cp->timeperframe = (struct v4l2_fract){ 1, vtm_actual_fps(v) };
	cp->readbuffers = VTM_BUFS;
	return 0;
}

static int vtm_s_parm(struct file *file, void *priv, struct v4l2_streamparm *a)
{
	struct lg1314_vtm *v = video_drvdata(file);
	struct v4l2_fract *t = &a->parm.capture.timeperframe;

	if (vb2_is_streaming(&v->q))
		return -EBUSY;
	v->fps = t->numerator && t->denominator ?
		 min(DIV_ROUND_CLOSEST(t->denominator, t->numerator), VTM_MAX_FPS) : 0;
	return vtm_g_parm(file, priv, a);
}

static const struct v4l2_ioctl_ops vtm_ioctl_ops = {
	.vidioc_querycap		= vtm_querycap,
	.vidioc_enum_fmt_vid_cap	= vtm_enum_fmt,
	.vidioc_g_fmt_vid_cap_mplane	= vtm_g_fmt,
	.vidioc_s_fmt_vid_cap_mplane	= vtm_s_fmt,
	.vidioc_try_fmt_vid_cap_mplane	= vtm_try_fmt,
	.vidioc_g_parm			= vtm_g_parm,
	.vidioc_s_parm			= vtm_s_parm,
	.vidioc_reqbufs			= vb2_ioctl_reqbufs,
	.vidioc_querybuf		= vb2_ioctl_querybuf,
	.vidioc_qbuf			= vb2_ioctl_qbuf,
	.vidioc_dqbuf			= vb2_ioctl_dqbuf,
	.vidioc_expbuf			= vb2_ioctl_expbuf,
	.vidioc_streamon		= vb2_ioctl_streamon,
	.vidioc_streamoff		= vb2_ioctl_streamoff,
};

static int vtm_release(struct file *file)
{
	struct lg1314_vtm *v = video_drvdata(file);
	int ret = vb2_fop_release(file);

	mutex_lock(&v->lock);
	if (!vb2_is_busy(&v->q))
		vtm_stop(v);
	mutex_unlock(&v->lock);
	return ret;
}

static const struct v4l2_file_operations vtm_fops = {
	.owner		= THIS_MODULE,
	.open		= v4l2_fh_open,
	.release	= vtm_release,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= vb2_fop_mmap,
	.poll		= vb2_fop_poll,
};

int lg1314_vtm_init(struct lg1314_drm *lg)
{
	struct device *dev = lg->dev;
	struct lg1314_vtm *v;
	int ret;

	v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return -ENOMEM;
	v->lg = lg;
	v->width = 960;
	v->height = 540;
	v->blk = devm_ioremap(dev, lg->de_mem.fw_m0.start, 2 * VTM_COPY);
	if (!v->blk)
		return -ENOMEM;
	mutex_init(&v->lock);
	spin_lock_init(&v->slock);
	INIT_LIST_HEAD(&v->queued);
	INIT_DELAYED_WORK(&v->poll, vtm_poll);

	ret = v4l2_device_register(dev, &v->v4l2);
	if (ret)
		return ret;

	v->q.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	v->q.io_modes = VB2_MMAP | VB2_DMABUF;
	v->q.drv_priv = v;
	v->q.buf_struct_size = sizeof(struct vtm_buf);
	v->q.ops = &vtm_qops;
	v->q.mem_ops = &lg1314_capbuf_mem_ops;
	v->q.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	v->q.min_queued_buffers = 2;
	v->q.min_reqbufs_allocation = VTM_BUFS;	/* queue_setup caps it there too */
	v->q.lock = &v->lock;
	v->q.dev = dev;
	ret = vb2_queue_init(&v->q);
	if (ret)
		goto err;

	strscpy(v->vdev.name, "lg1314-vtm", sizeof(v->vdev.name));
	v->vdev.fops = &vtm_fops;
	v->vdev.ioctl_ops = &vtm_ioctl_ops;
	v->vdev.release = video_device_release_empty;
	v->vdev.v4l2_dev = &v->v4l2;
	v->vdev.queue = &v->q;
	v->vdev.lock = &v->lock;
	v->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(&v->vdev, v);
	ret = video_register_device(&v->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err;
	lg->vtm = v;
	dev_info(dev, "scaled video capture (VTM) as /dev/video%d\n", v->vdev.num);
	return 0;

err:
	v4l2_device_unregister(&v->v4l2);
	return ret;
}

void lg1314_vtm_fini(struct lg1314_drm *lg)
{
	struct lg1314_vtm *v = lg->vtm;

	if (!v)
		return;
	video_unregister_device(&v->vdev);
	v4l2_device_unregister(&v->v4l2);
	lg->vtm = NULL;
}
