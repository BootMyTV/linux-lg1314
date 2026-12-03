// SPDX-License-Identifier: GPL-2.0
/*
 * LG1314 cursor plane: the OSD's cursor layer (OSD4 / CSR0, osdx_ctrl[4]).
 *
 * The layer is positioned in panel pixels and shows its bitmap 1:1: its 2x
 * mode (reg_crsr_{h,v}_x2_en) does nothing on the blend path the display
 * runs (stock knows: FBDEV_M19_HW_WA_1X_CSR_DISP_ON_BLEND_PATH). So this
 * plane's position is in the mode's pixels (scaled to the panel here) and its
 * image in panel pixels: for a 1920x1080 mode, supply the cursor at twice the
 * size it should appear. That keeps legacy cursor updates (which are 1:1 in
 * DRM's terms) asynchronous and the cursor sharp.
 *
 * The edge handling follows stock (FBDEV_M19_CMN_WriteOSDHeader, CSR0): the
 * layer takes no negative position, so a cursor past the left or top edge
 * starts its bitmap further in (16-byte aligned: 4 pixels); at the right and
 * bottom edges at least 16 x 2 pixels must stay shown or it shows garbage.
 */

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_blend.h>
#include <drm/drm_plane.h>

#include "lg1314_drm.h"

#define CSR_REG(field)		(OSD_BANK_PHYS + CSR_CTRL_BASE + (field))

#define CSR_MAX			256	/* largest cursor image, panel pixels */
#define CSR_MIN_W		16	/* shown at the right edge (one 64-byte read) */
#define CSR_MIN_H		2	/* at the bottom edge */

static const u32 lg1314_cursor_formats[] = {
	DRM_FORMAT_ARGB8888,
};

/* The layer's channel order and byte swap: as OSD0's linear scanout. */
void lg1314_cursor_hw_init(struct lg1314_drm *lg)
{
	lg1314_osd_layer_init(lg, CSR_CTRL_BASE);
	lg1314_wr(lg, CSR_REG(OSD_CTRL_SWAP), OSD_SWAP_LINEAR);
	lg1314_wr(lg, CSR_REG(OSD_CTRL_PDEC),
		  (lg1314_rd(lg, CSR_REG(OSD_CTRL_PDEC)) & ~OSD_PDEC_CH_MASK) |
		  OSD_PDEC_CH_LINEAR);
	lg1314_cursor_hide(lg);
}

/* The layer is shown with both osd_en and osd_sync_enable (stock). */
void lg1314_cursor_hide(struct lg1314_drm *lg)
{
	lg1314_wr(lg, CSR_REG(OSD_CTRL_MAIN),
		  lg1314_rd(lg, CSR_REG(OSD_CTRL_MAIN)) & ~OSD_EN);
	lg1314_wr(lg, CSR_REG(OSD_CTRL_SYNC0),
		  lg1314_rd(lg, CSR_REG(OSD_CTRL_SYNC0)) & ~OSD_SYNC_EN);
}

/* Panel pixels per mode pixel: 2 for 1080p, 1 for the native 4K mode. */
static int lg1314_cursor_scale(const struct drm_plane_state *ps)
{
	const struct drm_crtc_state *cs = ps->crtc ? ps->crtc->state : NULL;

	if (!cs || !cs->mode.hdisplay)
		return 1;
	return max(1, LG1314_PANEL_W / cs->mode.hdisplay);
}

/* Show the plane's state on the layer, or hide it. */
void lg1314_cursor_show(struct lg1314_drm *lg, struct drm_plane_state *ps)
{
	struct drm_framebuffer *fb = ps->fb;
	int k, x, y, w, h;
	u32 addr, pitch, hdr[7];
	int i;

	if (!lg->enabled)
		return;
	if (!fb || !ps->crtc || !ps->visible) {
		lg1314_cursor_hide(lg);
		return;
	}

	k = lg1314_cursor_scale(ps);
	x = ps->crtc_x * k;
	y = ps->crtc_y * k;
	w = fb->width;
	h = fb->height;
	pitch = fb->pitches[0];
	addr = drm_fb_dma_get_gem_addr(fb, ps, 0);

	if (x >= LG1314_PANEL_W || y >= LG1314_PANEL_H || x + w <= 0 || y + h <= 0) {
		lg1314_cursor_hide(lg);
		return;
	}
	if (x < 0) {
		int off = ALIGN(-x, 4);

		if (off >= w) {
			lg1314_cursor_hide(lg);
			return;
		}
		addr += off * 4;
		w -= off;
		x = 0;
	}
	if (y < 0) {
		addr += -y * pitch;
		h += y;
		y = 0;
	}
	if (x + w > LG1314_PANEL_W) {
		x = min(ALIGN(x, 4), LG1314_PANEL_W - CSR_MIN_W);
		w = LG1314_PANEL_W - x;
	}
	if (y + h > LG1314_PANEL_H) {
		y = min(y, LG1314_PANEL_H - CSR_MIN_H);
		h = LG1314_PANEL_H - y;
	}

	hdr[0] = y | (x << 16);				/* ypos | xpos */
	hdr[1] = h | (w << 16);				/* h_mem | w_mem */
	hdr[2] = hdr[1];				/* h_out | w_out: 1:1 */
	hdr[3] = ((pitch >> 3) & 0xffff) | (0xff << 16) |	/* wpl | galpha */
		 (OSD_PXLFMT_ARGB8888 << 24) | (OSD_PXLDEPTH_32BPP << 28);
	hdr[4] = 0;
	hdr[5] = 0;
	hdr[6] = addr;
	for (i = 0; i < 7; i++)
		lg1314_wr(lg, CSR_REG(OSD_CTRL_HDR0 + i * 4), hdr[i]);
	lg1314_wr(lg, CSR_REG(OSD_BASE_ADDR), addr);

	/* latched at the next vsync */
	lg1314_wr(lg, CSR_REG(OSD_CTRL_MAIN),
		  lg1314_rd(lg, CSR_REG(OSD_CTRL_MAIN)) | OSD_EN | OSD_HDR_READY);
	lg1314_wr(lg, CSR_REG(OSD_CTRL_SYNC0),
		  lg1314_rd(lg, CSR_REG(OSD_CTRL_SYNC0)) | OSD_SYNC_EN);
}

static int lg1314_cursor_atomic_check(struct drm_plane *plane,
				      struct drm_atomic_state *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = ps->fb;
	struct drm_crtc_state *cs;

	if (!fb || !ps->crtc)
		return 0;
	if (fb->width > CSR_MAX || fb->height > CSR_MAX)
		return -EINVAL;
	/* the whole image; the bitmap address and stride in 16-byte units */
	if (ps->src_x || ps->src_y || ps->src_w >> 16 != fb->width ||
	    ps->src_h >> 16 != fb->height || fb->pitches[0] % 16 ||
	    fb->offsets[0] % 16)
		return -EINVAL;

	cs = drm_atomic_get_new_crtc_state(state, ps->crtc);
	return drm_atomic_helper_check_plane_state(ps, cs, DRM_PLANE_NO_SCALING,
						   DRM_PLANE_NO_SCALING, true, true);
}

static void lg1314_cursor_atomic_update(struct drm_plane *plane,
					struct drm_atomic_state *state)
{
	lg1314_cursor_show(to_lg1314(plane->dev),
			   drm_atomic_get_new_plane_state(state, plane));
}

/* Legacy cursor moves and image changes: straight to the registers. */
static int lg1314_cursor_atomic_async_check(struct drm_plane *plane,
					    struct drm_atomic_state *state, bool flip)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);

	if (!ps->crtc || !ps->crtc->state->active)
		return -EINVAL;
	return lg1314_cursor_atomic_check(plane, state);
}

static void lg1314_cursor_atomic_async_update(struct drm_plane *plane,
					      struct drm_atomic_state *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_plane_state *cur = plane->state;

	swap(cur->fb, ps->fb);
	cur->crtc_x = ps->crtc_x;
	cur->crtc_y = ps->crtc_y;
	cur->crtc_w = ps->crtc_w;
	cur->crtc_h = ps->crtc_h;
	cur->src_x = ps->src_x;
	cur->src_y = ps->src_y;
	cur->src_w = ps->src_w;
	cur->src_h = ps->src_h;
	cur->src = ps->src;
	cur->dst = ps->dst;
	cur->visible = ps->visible;
	lg1314_cursor_show(to_lg1314(plane->dev), cur);
}

static const struct drm_plane_helper_funcs lg1314_cursor_helper_funcs = {
	.atomic_check = lg1314_cursor_atomic_check,
	.atomic_update = lg1314_cursor_atomic_update,
	.atomic_async_check = lg1314_cursor_atomic_async_check,
	.atomic_async_update = lg1314_cursor_atomic_async_update,
};

static const struct drm_plane_funcs lg1314_cursor_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

int lg1314_cursor_init(struct lg1314_drm *lg)
{
	struct drm_device *drm = &lg->drm;
	int ret;

	ret = drm_universal_plane_init(drm, &lg->cursor, 0, &lg1314_cursor_funcs,
				       lg1314_cursor_formats,
				       ARRAY_SIZE(lg1314_cursor_formats), NULL,
				       DRM_PLANE_TYPE_CURSOR, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&lg->cursor, &lg1314_cursor_helper_funcs);
	/* above the OSD */
	ret = drm_plane_create_zpos_immutable_property(&lg->cursor, 2);
	if (ret)
		return ret;
	drm->mode_config.cursor_width = CSR_MAX;
	drm->mode_config.cursor_height = CSR_MAX;
	return 0;
}
