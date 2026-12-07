// SPDX-License-Identifier: GPL-2.0
/*
 * The DE's general capture path (GCP) as a V4L2 capture device.
 *
 * While enabled the DE firmware writes every frame of the main window's input,
 * full size, 8-bit NV12, into a ring of three buffers of its own (in de-frm) and
 * reports them in a block in its shared memory. The buffers are exposed as they
 * are, zero-copy: a dequeued buffer is held with the block's freeze, which keeps
 * the firmware off one buffer, so userspace can hold one buffer at a time.
 *
 * The firmware captures by moving the main window's capture stage onto these
 * buffers (8-bit 4:2:0), and the panel shows black while it does.
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/workqueue.h>

#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-v4l2.h>

#include "lg1314_drm.h"

#define DE_CMD_SET_GCP_MODE	0x5e	/* {u32 block address, u32 mode} */
#define GCP_BLK_OFF		0x8000	/* in de-fw-m0: the second 32 KiB slot */
#define GCP_COPY		0x188	/* LX_DE_GCP_INFO_T: request, then the firmware's */
#define GCP_ADDR		0x00
#define GCP_ENABLE		0x04
#define GCP_MUTE		0x08	/* 1 in both copies before each command */
#define GCP_R_IDX		0x0c	/* the latest frame */
#define GCP_BL_INFO(i)		(0x14 + (i) * 0x18)	/* {sampling, bitdepth, stride, w, h, pts} */
#define GCP_EL_INFO(i)		(0x5c + (i) * 0x18)
#define GCP_OUT_INFO(i)		(0xa4 + (i) * 0x18)
#define  GCP_INFO_SAMPLING	0x00	/* LX_DE_SCALER_CSAMPLE_T: 0 4:2:0 */
#define  GCP_INFO_BITDEPTH	0x04	/* LX_DE_BPP_TYPE_T: 0 8-bit, 1 10-bit packed */
#define  GCP_INFO_STRIDE	0x08
#define  GCP_INFO_W		0x0c
#define  GCP_INFO_H		0x10
#define  GCP_INFO_PTS		0x14
#define GCP_BL_BUF(i)		(0xec + (i) * 0x10)	/* {y, c, ...} */
#define GCP_FRZ			0x180	/* u16 frz, u16 frz_idx */
#define GCP_MAX_W		3840
#define GCP_MAX_H		2160
#define GCP_BUFS		3
#define GCP_POLL_MS		2
#define GCP_START_MS		500

struct gcp_buf {
	struct vb2_v4l2_buffer	vb;
	struct list_head	list;
};

struct lg1314_gcp {
	struct lg1314_capbuf	cb;		/* first: the queue's drv_priv */
	struct lg1314_drm	*lg;
	struct v4l2_device	v4l2;
	struct video_device	vdev;
	struct vb2_queue	q;
	struct mutex		lock;		/* the device's ioctls */
	void __iomem		*blk;

	bool			on;
	u32			width, height, stride;

	spinlock_t		slock;		/* queued, held */
	struct list_head	queued;
	struct gcp_buf		*held;
	u32			last_pts[GCP_BUFS];
	u32			sequence;
	struct delayed_work	poll;
};

static u32 gcp_rd(struct lg1314_gcp *g, u32 off)
{
	return readl(g->blk + GCP_COPY + off);
}

/* The request copy; the second copy is the firmware's, only read. */
static void gcp_wr(struct lg1314_gcp *g, u32 off, u32 v)
{
	writel(v, g->blk + off);
}

static u32 gcp_addr(struct lg1314_gcp *g)
{
	return g->lg->de_mem.fw_m0.start + GCP_BLK_OFF;
}

/* As stock's kernel (DE_IO_SetGeneralCapturePath) does before each command. */
static int gcp_mode(struct lg1314_gcp *g, u32 mode)
{
	u32 cmd[2] = { gcp_addr(g), mode };

	writel(1, g->blk + GCP_MUTE);
	writel(1, g->blk + GCP_COPY + GCP_MUTE);
	return lg1314_de_cmd(g->lg, DE_CMD_SET_GCP_MODE, cmd, sizeof(cmd));
}

/* Stock's per-buffer freeze (_GCP_SetInputBufferFreeze): the request copy only. */
static void gcp_freeze(struct lg1314_gcp *g, u32 frz, u32 idx)
{
	gcp_wr(g, GCP_ENABLE, 1);
	gcp_wr(g, GCP_FRZ, frz | idx << 16);
}

static void gcp_stop(struct lg1314_gcp *g)
{
	if (!g->on)
		return;
	gcp_freeze(g, 0, 0);
	gcp_mode(g, 0);
	g->on = false;
}

/* The request stock's VT HAL writes before starting (_GCP_Open). */
static void gcp_request(struct lg1314_gcp *g)
{
	int i;

	memset_io(g->blk, 0, 2 * GCP_COPY);
	gcp_wr(g, GCP_ADDR, gcp_addr(g));
	gcp_wr(g, GCP_ENABLE, 1);
	gcp_wr(g, GCP_MUTE, 1);
	for (i = 0; i < GCP_BUFS; i++) {
		/* base layer: asked for as 10-bit packed (the firmware gives 8-bit) */
		gcp_wr(g, GCP_BL_INFO(i) + GCP_INFO_SAMPLING, 0);
		gcp_wr(g, GCP_BL_INFO(i) + GCP_INFO_BITDEPTH, 1);
		gcp_wr(g, GCP_BL_INFO(i) + GCP_INFO_W, GCP_MAX_W);
		gcp_wr(g, GCP_BL_INFO(i) + GCP_INFO_H, GCP_MAX_H);
		gcp_wr(g, GCP_EL_INFO(i) + GCP_INFO_W, 0);
		gcp_wr(g, GCP_EL_INFO(i) + GCP_INFO_H, 0);
		gcp_wr(g, GCP_OUT_INFO(i) + GCP_INFO_STRIDE, GCP_MAX_W);
		gcp_wr(g, GCP_OUT_INFO(i) + GCP_INFO_W, GCP_MAX_W);
		gcp_wr(g, GCP_OUT_INFO(i) + GCP_INFO_H, GCP_MAX_H);
	}
	gcp_wr(g, GCP_R_IDX, 0);
}

/* Start the path and learn its frames' layout. */
static int gcp_start(struct lg1314_gcp *g)
{
	unsigned long timeout;
	int ret, i;

	if (g->on)
		return 0;
	gcp_request(g);
	ret = gcp_mode(g, 1);
	if (ret)
		return ret;
	g->on = true;

	timeout = jiffies + msecs_to_jiffies(GCP_START_MS);
	while (!gcp_rd(g, GCP_BL_BUF(GCP_BUFS - 1)) || !gcp_rd(g, GCP_BL_INFO(0) + GCP_INFO_W)) {
		if (time_after(jiffies, timeout)) {
			gcp_stop(g);
			return -ENOLINK;	/* no input on the main window */
		}
		msleep(10);
	}
	g->width = gcp_rd(g, GCP_BL_INFO(0) + GCP_INFO_W);
	g->height = gcp_rd(g, GCP_BL_INFO(0) + GCP_INFO_H);
	g->stride = gcp_rd(g, GCP_BL_INFO(0) + GCP_INFO_STRIDE);
	g->cb.nbufs = GCP_BUFS;
	g->cb.y_size = g->stride * g->height;
	g->cb.c_size = g->stride * g->height / 2;
	for (i = 0; i < GCP_BUFS; i++) {
		g->cb.y[i] = gcp_rd(g, GCP_BL_BUF(i));
		g->cb.c[i] = gcp_rd(g, GCP_BL_BUF(i) + 4);
	}
	return 0;
}

/* ---- frames ---- */

/* Hand the newest frame to userspace if its buffer is queued and none is held. */
static void gcp_poll(struct work_struct *work)
{
	struct lg1314_gcp *g = container_of(work, struct lg1314_gcp, poll.work);
	struct gcp_buf *b, *found = NULL;
	unsigned long flags;
	u32 idx, pts;

	idx = gcp_rd(g, GCP_R_IDX);
	if (idx < GCP_BUFS) {
		pts = gcp_rd(g, GCP_BL_INFO(idx) + GCP_INFO_PTS);
		spin_lock_irqsave(&g->slock, flags);
		if (!g->held && pts != g->last_pts[idx]) {
			list_for_each_entry(b, &g->queued, list) {
				if (b->vb.vb2_buf.index == idx) {
					found = b;
					break;
				}
			}
		}
		if (found) {
			/* keep the firmware off it while userspace has it */
			gcp_freeze(g, 1, idx);
			list_del(&found->list);
			g->held = found;
			g->last_pts[idx] = pts;
		}
		spin_unlock_irqrestore(&g->slock, flags);
		if (found) {
			found->vb.sequence = g->sequence++;
			found->vb.vb2_buf.timestamp = ktime_get_ns();
			found->vb.field = V4L2_FIELD_NONE;
			vb2_set_plane_payload(&found->vb.vb2_buf, 0, g->stride * g->height);
			vb2_set_plane_payload(&found->vb.vb2_buf, 1, g->stride * g->height / 2);
			vb2_buffer_done(&found->vb.vb2_buf, VB2_BUF_STATE_DONE);
		}
	}
	schedule_delayed_work(&g->poll, msecs_to_jiffies(GCP_POLL_MS));
}

static int gcp_queue_setup(struct vb2_queue *q, unsigned int *nbuffers, unsigned int *nplanes,
			   unsigned int sizes[], struct device *alloc_devs[])
{
	struct lg1314_gcp *g = vb2_get_drv_priv(q);
	int ret;

	ret = gcp_start(g);
	if (ret)
		return ret;
	*nbuffers = GCP_BUFS;
	if (*nplanes)
		return *nplanes == 2 && sizes[0] >= g->stride * g->height &&
		       sizes[1] >= g->stride * g->height / 2 ? 0 : -EINVAL;
	*nplanes = 2;
	sizes[0] = g->stride * g->height;
	sizes[1] = g->stride * g->height / 2;
	return 0;
}

static void gcp_buf_queue(struct vb2_buffer *vb)
{
	struct lg1314_gcp *g = vb2_get_drv_priv(vb->vb2_queue);
	struct gcp_buf *b = container_of(to_vb2_v4l2_buffer(vb), struct gcp_buf, vb);
	unsigned long flags;

	spin_lock_irqsave(&g->slock, flags);
	list_add_tail(&b->list, &g->queued);
	if (g->held == b) {
		g->held = NULL;
		gcp_freeze(g, 0, 0);
	}
	spin_unlock_irqrestore(&g->slock, flags);
}

static void gcp_return_all(struct lg1314_gcp *g, enum vb2_buffer_state state)
{
	struct gcp_buf *b, *n;
	unsigned long flags;

	spin_lock_irqsave(&g->slock, flags);
	list_for_each_entry_safe(b, n, &g->queued, list) {
		list_del(&b->list);
		vb2_buffer_done(&b->vb.vb2_buf, state);
	}
	g->held = NULL;
	spin_unlock_irqrestore(&g->slock, flags);
}

static int gcp_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct lg1314_gcp *g = vb2_get_drv_priv(q);
	int ret = gcp_start(g), i;

	if (ret) {
		gcp_return_all(g, VB2_BUF_STATE_QUEUED);
		return ret;
	}
	for (i = 0; i < GCP_BUFS; i++)
		g->last_pts[i] = gcp_rd(g, GCP_BL_INFO(i) + GCP_INFO_PTS);
	g->sequence = 0;
	schedule_delayed_work(&g->poll, 0);
	return 0;
}

static void gcp_stop_streaming(struct vb2_queue *q)
{
	struct lg1314_gcp *g = vb2_get_drv_priv(q);

	cancel_delayed_work_sync(&g->poll);
	gcp_stop(g);
	gcp_return_all(g, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops gcp_qops = {
	.queue_setup		= gcp_queue_setup,
	.buf_queue		= gcp_buf_queue,
	.start_streaming	= gcp_start_streaming,
	.stop_streaming		= gcp_stop_streaming,
};

/* ---- ioctls ---- */

static int gcp_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "lg1314-gcp", sizeof(cap->driver));
	strscpy(cap->card, "LG1314 video capture (GCP)", sizeof(cap->card));
	return 0;
}

static int gcp_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_NV12M;
	return 0;
}

static int gcp_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct lg1314_gcp *g = video_drvdata(file);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	bool was_on = g->on;
	int ret;

	/* the size is the input's: ask the firmware */
	ret = gcp_start(g);
	if (ret)
		return ret;
	if (!was_on && !vb2_is_busy(&g->q))
		gcp_stop(g);

	memset(pix, 0, sizeof(*pix));
	pix->width = g->width;
	pix->height = g->height;
	pix->pixelformat = V4L2_PIX_FMT_NV12M;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_REC709;
	pix->num_planes = 2;
	pix->plane_fmt[0].bytesperline = g->stride;
	pix->plane_fmt[0].sizeimage = g->stride * g->height;
	pix->plane_fmt[1].bytesperline = g->stride;
	pix->plane_fmt[1].sizeimage = g->stride * g->height / 2;
	return 0;
}

static const struct v4l2_ioctl_ops gcp_ioctl_ops = {
	.vidioc_querycap		= gcp_querycap,
	.vidioc_enum_fmt_vid_cap	= gcp_enum_fmt,
	.vidioc_g_fmt_vid_cap_mplane	= gcp_g_fmt,
	.vidioc_s_fmt_vid_cap_mplane	= gcp_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane	= gcp_g_fmt,
	.vidioc_reqbufs			= vb2_ioctl_reqbufs,
	.vidioc_querybuf		= vb2_ioctl_querybuf,
	.vidioc_qbuf			= vb2_ioctl_qbuf,
	.vidioc_dqbuf			= vb2_ioctl_dqbuf,
	.vidioc_expbuf			= vb2_ioctl_expbuf,
	.vidioc_streamon		= vb2_ioctl_streamon,
	.vidioc_streamoff		= vb2_ioctl_streamoff,
};

static int gcp_release(struct file *file)
{
	struct lg1314_gcp *g = video_drvdata(file);
	int ret = vb2_fop_release(file);

	mutex_lock(&g->lock);
	if (!vb2_is_busy(&g->q))
		gcp_stop(g);
	mutex_unlock(&g->lock);
	return ret;
}

static const struct v4l2_file_operations gcp_fops = {
	.owner		= THIS_MODULE,
	.open		= v4l2_fh_open,
	.release	= gcp_release,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= vb2_fop_mmap,
	.poll		= vb2_fop_poll,
};

int lg1314_gcp_init(struct lg1314_drm *lg)
{
	struct device *dev = lg->dev;
	struct lg1314_gcp *g;
	int ret;

	g = devm_kzalloc(dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;
	g->lg = lg;
	g->blk = devm_ioremap(dev, lg->de_mem.fw_m0.start + GCP_BLK_OFF, 2 * GCP_COPY);
	if (!g->blk)
		return -ENOMEM;
	mutex_init(&g->lock);
	spin_lock_init(&g->slock);
	INIT_LIST_HEAD(&g->queued);
	INIT_DELAYED_WORK(&g->poll, gcp_poll);

	ret = v4l2_device_register(dev, &g->v4l2);
	if (ret)
		return ret;

	g->q.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	g->q.io_modes = VB2_MMAP | VB2_DMABUF;
	g->q.drv_priv = g;
	g->q.buf_struct_size = sizeof(struct gcp_buf);
	g->q.ops = &gcp_qops;
	g->q.mem_ops = &lg1314_capbuf_mem_ops;
	g->q.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	/* the firmware's ring: exactly three, one of which userspace may hold */
	g->q.min_queued_buffers = GCP_BUFS - 1;
	g->q.min_reqbufs_allocation = GCP_BUFS;	/* queue_setup caps it there too */
	g->q.lock = &g->lock;
	g->q.dev = dev;
	ret = vb2_queue_init(&g->q);
	if (ret)
		goto err;

	strscpy(g->vdev.name, "lg1314-gcp", sizeof(g->vdev.name));
	g->vdev.fops = &gcp_fops;
	g->vdev.ioctl_ops = &gcp_ioctl_ops;
	g->vdev.release = video_device_release_empty;
	g->vdev.v4l2_dev = &g->v4l2;
	g->vdev.queue = &g->q;
	g->vdev.lock = &g->lock;
	g->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(&g->vdev, g);
	ret = video_register_device(&g->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err;
	lg->gcp = g;
	dev_info(dev, "video capture (GCP) as /dev/video%d\n", g->vdev.num);
	return 0;

err:
	v4l2_device_unregister(&g->v4l2);
	return ret;
}

void lg1314_gcp_fini(struct lg1314_drm *lg)
{
	struct lg1314_gcp *g = lg->gcp;

	if (!g)
		return;
	video_unregister_device(&g->vdev);
	v4l2_device_unregister(&g->v4l2);
	lg->gcp = NULL;
}
