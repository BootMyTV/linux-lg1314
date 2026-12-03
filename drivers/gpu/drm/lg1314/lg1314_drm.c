// SPDX-License-Identifier: GPL-2.0
/* DRM/KMS driver for the LG1314 display pipeline (LG OLED55B9PLA). */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/aperture.h>
#include <linux/dma-mapping.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>
#include <linux/bitfield.h>
#include <linux/interrupt.h>

#include "lg1314_drm.h"

static const struct {
	u32 phys;
	u32 size;
} lg1314_regions[LG1314_REG_COUNT] = {
	[LG1314_REG_OSD]    = { 0xc9010000, 0x2000 },
	[LG1314_REG_OVI]    = { 0xc9070000, 0x10000 },
	[LG1314_REG_CTOP]   = { 0xc9300000, 0x10000 },
	[LG1314_REG_DE_IPC] = { 0xc9026000, 0x1000 },
	[LG1314_REG_DPE]    = { 0xc9020000, 0x1000 },
	[LG1314_REG_PLL]    = { 0xc9c10000, 0x1000 },
	[LG1314_REG_IMX]    = { IMX_PHYS, 0x100 },
	[LG1314_REG_PE_HDR] = { 0xc9005800, 0x1400 },	/* HDR blocks, windows 0 and 1 */
	[LG1314_REG_PE_ND]  = { 0xc9003000, 0x2000 },
	[LG1314_REG_DE_OUT] = { 0xc900b000, 0x2000 },
};

void __iomem *lg1314_map(struct lg1314_drm *lg, u32 phys)
{
	int i;

	for (i = 0; i < LG1314_REG_COUNT; i++) {
		struct lg1314_mmio *m = &lg->mmio[i];

		if (phys >= m->phys && phys < m->phys + m->size)
			return m->virt + (phys - m->phys);
	}
	WARN_ONCE(1, "lg1314: unmapped reg %#x\n", phys);
	return NULL;
}

void lg1314_wr(struct lg1314_drm *lg, u32 phys, u32 val)
{
	void __iomem *p = lg1314_map(lg, phys);

	if (p)
		writel(val, p);
}

u32 lg1314_rd(struct lg1314_drm *lg, u32 phys)
{
	void __iomem *p = lg1314_map(lg, phys);

	return p ? readl(p) : 0;
}

/* -------------------------------------------------------------- KMS core -- */

/*
 * One CRTC: the OSD (primary plane) and the video plane, mixed by the display
 * engine. Vblank is every other OSD mixer vsync: the panel refreshes at twice
 * the mode's rate, locked to the video output's tick (lg1314_de_frame_lock).
 */

/*
 * Refresh rates (mHz): the video output's tick, half the panel's 96, 100 or
 * 120 Hz. Film and PAL-rate video take twice its frame rate (Kodi matches
 * double rates), each picture on screen for two ticks.
 */
static const unsigned int lg1314_refresh[] = { 47952, 48000, 50000, 59940, 60000 };

/* A mode's refresh, one of lg1314_refresh[] (0: none). */
static unsigned int lg1314_mode_refresh(const struct drm_display_mode *m)
{
	u64 mhz;
	int i;

	if (!m->htotal || !m->vtotal)
		return 0;
	mhz = div_u64((u64)m->clock * 1000000, m->htotal * m->vtotal);
	for (i = 0; i < ARRAY_SIZE(lg1314_refresh); i++)
		if (abs((s64)mhz - lg1314_refresh[i]) * 5000 <= lg1314_refresh[i])
			return lg1314_refresh[i];
	return 0;
}

unsigned int lg1314_panel_hz(unsigned int refresh_mhz)
{
	return refresh_mhz < 49000 ? 96 : refresh_mhz < 55000 ? 100 : 120;
}

/* The panel and the video output follow the mode's refresh. */
static void lg1314_crtc_set_refresh(struct lg1314_drm *lg,
				    const struct drm_display_mode *m)
{
	unsigned int r = lg1314_mode_refresh(m) ?: 60000;

	if (r == lg->refresh_mhz)
		return;
	drm_dbg_kms(&lg->drm, "refresh %u.%03u Hz, panel %u Hz\n",
		    r / 1000, r % 1000, lg1314_panel_hz(r));
	lg->refresh_mhz = r;
	/* while an input shows, the panel is locked to it */
	if (lg->de_fw_loaded && !lg1314_input_owns_rate(lg))
		lg1314_de_frame_lock(lg, lg1314_panel_hz(r));
	lg1314_video_set_tick(lg, r);
	drm_calc_timestamping_constants(&lg->crtc, m);
	lg1314_status_update(lg);
}

static const u32 lg1314_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
};

/*
 * AFBC scanout: Arm 16x16 superblocks, sparse body. That is what stock webOS
 * scans and what Panfrost renders on Midgard. With stock's decoder settings
 * a YTR buffer shows garbage (no YTR enable is known), so only the plain
 * variant is offered, and only for ARGB8888: Panfrost's XRGB8888 AFBC comes
 * out with blue lost whatever the OSD's channel order (cfw/4k-osd.md).
 */
#define LG1314_AFBC_MOD	DRM_FORMAT_MOD_ARM_AFBC(AFBC_FORMAT_MOD_BLOCK_SIZE_16x16 | \
						AFBC_FORMAT_MOD_SPARSE)
/*
 * Off by default: Kodi renders one ARGB AFBC surface and registers it as
 * XRGB8888 while no video plays, and AFBC mode ignores hdr3's global alpha,
 * so its GUI comes out tinted (cfw/4k-osd.md, pass 6).
 */
static bool afbc;
module_param(afbc, bool, 0444);
MODULE_PARM_DESC(afbc, "Offer AFBC scanout (ARGB8888) on the OSD plane (default off)");

static const u64 lg1314_primary_modifiers[] = {
	LG1314_AFBC_MOD,
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

static bool lg1314_primary_format_mod_supported(struct drm_plane *plane,
						u32 format, u64 modifier)
{
	return modifier == DRM_FORMAT_MOD_LINEAR ||
	       (afbc && modifier == LG1314_AFBC_MOD &&
		format == DRM_FORMAT_ARGB8888);
}

static void lg1314_osd_show(struct lg1314_drm *lg, struct drm_plane_state *ps)
{
	struct drm_framebuffer *fb = ps->fb;

	lg1314_osd_flip(lg, drm_fb_dma_get_gem_addr(fb, ps, 0), fb->pitches[0],
			fb->width, fb->height, !fb->format->has_alpha,
			drm_is_afbc(fb->modifier));
}

/* ---- primary plane (OSD) ---- */

/* The OSD takes 1280x720 to 3840x2160, full screen; the device minimum is
 * lower, for video frames on the video plane. */
static int lg1314_primary_atomic_check(struct drm_plane *plane,
				       struct drm_atomic_state *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = ps->fb;
	struct drm_crtc_state *cs;

	if (!fb || !ps->crtc)
		return 0;
	if (fb->width < LG1314_FB_MIN_W || fb->height < LG1314_FB_MIN_H)
		return -EINVAL;
	/*
	 * A 3840-wide AFBC plane hangs the decoder partway through the frame
	 * (cfw/4k-osd.md, pass 6). Unsolved, so AFBC is limited to the
	 * SR-scaled sizes.
	 */
	if (drm_is_afbc(fb->modifier) && fb->width > LG1314_FB_W) {
		drm_dbg_kms(plane->dev, "AFBC wider than %u not supported\n",
			    LG1314_FB_W);
		return -EINVAL;
	}

	cs = drm_atomic_get_new_crtc_state(state, ps->crtc);
	return drm_atomic_helper_check_plane_state(ps, cs, DRM_PLANE_NO_SCALING,
						   DRM_PLANE_NO_SCALING,
						   false, false);
}

static void lg1314_primary_atomic_update(struct drm_plane *plane,
					 struct drm_atomic_state *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct lg1314_drm *lg = to_lg1314(plane->dev);

	if (!lg->enabled)
		return;
	/* No framebuffer: the display stays on, showing only the video plane. */
	if (ps->fb)
		lg1314_osd_show(lg, ps);
	lg1314_osd_layer(lg, ps->fb);
}

static const struct drm_plane_helper_funcs lg1314_primary_helper_funcs = {
	.atomic_check = lg1314_primary_atomic_check,
	.atomic_update = lg1314_primary_atomic_update,
};

static const struct drm_plane_funcs lg1314_primary_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
	.format_mod_supported = lg1314_primary_format_mod_supported,
};

/* ---- CRTC ---- */

/*
 * Vblank: every other panel refresh (OSD mixer vsync); while video is shown,
 * the video output's tick instead (DE sync pulse i5 following the video
 * source), which is when a new video frame is latched. The panel runs close
 * to, but not phase-locked with, twice that tick.
 */
static irqreturn_t lg1314_vsync_irq(int irq, void *arg)
{
	struct lg1314_drm *lg = arg;
	bool vblank;

	if (!lg1314_osd_vsync_ack(lg))
		return IRQ_NONE;
	lg1314_osd_sharpen_update(lg);

	vblank = !READ_ONCE(lg->video_phase) && (++lg->vsync_count & 1);
	if (vblank) {
		drm_crtc_handle_vblank(&lg->crtc);
		/* an HDMI input has no video ticks: the HDR work runs from here */
		if (READ_ONCE(lg->input.shown))
			lg1314_hdr_tick(lg);
	}
	return IRQ_HANDLED;
}

static irqreturn_t lg1314_video_tick_irq(int irq, void *arg)
{
	struct lg1314_drm *lg = arg;

	if (!(lg1314_rd(lg, DE_IPC_PHYS + DE_IPC_CPU_FLAG) & DE_IPC_CPU_FLAG_IMX) ||
	    !(lg1314_rd(lg, IMX_PHYS + IMX_INTR_REG) & IMX_PULSE_I5))
		return IRQ_NONE;
	lg1314_wr(lg, IMX_PHYS + IMX_INTR_REG, IMX_PULSE_I5);

	if (READ_ONCE(lg->video_phase)) {
		u64 now = ktime_get_ns();

		if (!lg->tick_n++)
			lg->tick_first_ns = now;
		lg->tick_last_ns = now;
		WRITE_ONCE(lg->tick_seq, lg->tick_seq + 1);
		drm_crtc_handle_vblank(&lg->crtc);
		lg1314_hdr_tick(lg);
	}
	return IRQ_HANDLED;
}

void lg1314_vsync_video_phase(struct lg1314_drm *lg, bool on)
{
	u32 pulse = lg1314_rd(lg, IMX_PHYS + IMX_CTRL_INTR_PULSE);
	u32 mask = lg1314_rd(lg, IMX_PHYS + IMX_INTR_MASK);
	u32 mux = lg1314_rd(lg, IMX_PHYS + IMX_INTR_MUX);

	u32 en = lg1314_rd(lg, DE_IPC_PHYS + DE_IPC_CPU_FLAG_EN);

	if (on) {
		pulse = (pulse & ~IMX_PULSE_I5_CFG) |
			FIELD_PREP(IMX_PULSE_I5_CFG, IMX_PULSE_SRC0);
		lg1314_wr(lg, IMX_PHYS + IMX_CTRL_INTR_PULSE, pulse);
		lg1314_wr(lg, IMX_PHYS + IMX_INTR_REG, IMX_PULSE_I5);
		lg1314_wr(lg, IMX_PHYS + IMX_INTR_MUX, mux | IMX_PULSE_I5);
		lg1314_wr(lg, IMX_PHYS + IMX_INTR_MASK, mask & ~IMX_PULSE_I5);
		lg->tick_n = 0;
		WRITE_ONCE(lg->video_phase, true);
		lg1314_wr(lg, DE_IPC_PHYS + DE_IPC_CPU_FLAG_EN, en | DE_IPC_CPU_FLAG_IMX);
	} else {
		lg1314_wr(lg, DE_IPC_PHYS + DE_IPC_CPU_FLAG_EN, en & ~DE_IPC_CPU_FLAG_IMX);
		lg1314_wr(lg, IMX_PHYS + IMX_INTR_MASK, mask | IMX_PULSE_I5);
		lg1314_wr(lg, IMX_PHYS + IMX_INTR_MUX, mux & ~IMX_PULSE_I5);
		lg1314_wr(lg, IMX_PHYS + IMX_INTR_REG, IMX_PULSE_I5);
		WRITE_ONCE(lg->video_phase, false);
	}
}

static int lg1314_enable_vblank(struct drm_crtc *crtc)
{
	lg1314_osd_vsync_irq(to_lg1314(crtc->dev), true);
	return 0;
}

static void lg1314_disable_vblank(struct drm_crtc *crtc)
{
	lg1314_osd_vsync_irq(to_lg1314(crtc->dev), false);
}

static void lg1314_crtc_atomic_enable(struct drm_crtc *crtc,
				      struct drm_atomic_state *state)
{
	struct lg1314_drm *lg = to_lg1314(crtc->dev);
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, &lg->primary);
	int ret;

	/* the boot loader hands over a lit panel: EVDD off before the link is touched */
	if (lg1314_panel_evdd_is_on(lg)) {
		ret = lg1314_panel_evdd(lg, false);
		if (ret)
			return;
		lg1314_ovi_disable(lg);
	}

	ret = lg1314_panel_vcc(lg, true);
	if (ret)
		return;

	lg1314_crtc_set_refresh(lg, &crtc->state->adjusted_mode);
	lg1314_osd_init(lg);
	lg1314_cursor_hw_init(lg);

	ret = lg1314_ovi_enable(lg);
	if (ret)
		goto err_vcc;
	lg1314_dpg_attach(lg);

	/*
	 * The DE firmware is downloaded once and keeps running across display
	 * off/on: downloading it again onto the running core leaves it unable
	 * to take commands.
	 */
	if (!lg->de_fw_loaded) {
		ret = lg1314_de_load_fw(lg);
		if (ret)
			goto err_ovi;
		lg->de_fw_loaded = true;
		lg1314_video_de_release(lg);
		if (!lg1314_de_wait_ready(lg)) {
			lg1314_de_frame_lock(lg, lg1314_panel_hz(lg->refresh_mhz));
			lg1314_hdr_init(lg);
		}
	}

	/* First frame before the panel lights up. */
	lg1314_osd_enable(lg, true);
	if (ps && ps->fb)
		lg1314_osd_show(lg, ps);
	lg1314_osd_layer(lg, ps && ps->fb);

	ret = lg1314_panel_evdd(lg, true);
	if (ret)
		goto err_evdd;

	lg->enabled = true;
	/* the planes were updated before the CRTC came up */
	if (lg->cursor.state)
		lg1314_cursor_show(lg, lg->cursor.state);
	lg1314_video_crtc_enabled(lg);
	drm_crtc_vblank_on(crtc);
	return;

err_evdd:
	lg1314_panel_evdd(lg, false);
err_ovi:
	lg1314_ovi_disable(lg);
err_vcc:
	lg1314_panel_vcc(lg, false);
}

static void lg1314_crtc_atomic_disable(struct drm_crtc *crtc,
				       struct drm_atomic_state *state)
{
	struct lg1314_drm *lg = to_lg1314(crtc->dev);
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);

	drm_crtc_vblank_off(crtc);
	lg1314_input_set(lg, 0);

	if (lg->enabled) {
		lg1314_cursor_hide(lg);
		lg->enabled = false;
		lg1314_osd_enable(lg, false);
		lg1314_panel_evdd(lg, false);
		lg1314_ovi_disable(lg);
		/* stock never switches an OLED's Vcc off for power-off or suspend */
		if (lg->keep_vcc)
			msleep(LG1314_DATA_TO_PANEL_POW_OFF);
		else
			lg1314_panel_vcc(lg, false);
	}

	spin_lock_irq(&crtc->dev->event_lock);
	if (cs->event) {
		drm_crtc_send_vblank_event(crtc, cs->event);
		cs->event = NULL;
	}
	spin_unlock_irq(&crtc->dev->event_lock);
}

/* An input leaving window 0 goes before the planes update (the video plane
 * may take the window in the same commit). */
static void lg1314_crtc_atomic_begin(struct drm_crtc *crtc,
				     struct drm_atomic_state *state)
{
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);
	struct drm_crtc_state *old = drm_atomic_get_old_crtc_state(state, crtc);
	unsigned int in = cs->active ? to_lg1314_crtc_state(cs)->video_input : 0;

	if (to_lg1314_crtc_state(old)->video_input && !in)
		lg1314_input_set(to_lg1314(crtc->dev), 0);
}

/*
 * Complete the flip at the next vblank, unless the video plane took the
 * event: then it completes when the video frame is on screen.
 */
static void lg1314_crtc_atomic_flush(struct drm_crtc *crtc,
				     struct drm_atomic_state *state)
{
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);
	struct drm_pending_vblank_event *event;

	if (cs->active)
		lg1314_crtc_set_refresh(to_lg1314(crtc->dev), &cs->adjusted_mode);
	lg1314_input_set(to_lg1314(crtc->dev),
			 cs->active ? to_lg1314_crtc_state(cs)->video_input : 0);
	lg1314_hdr_commit(to_lg1314(crtc->dev), state);

	spin_lock_irq(&crtc->dev->event_lock);
	event = cs->event;
	cs->event = NULL;
	if (event) {
		if (cs->active && drm_crtc_vblank_get(crtc) == 0)
			drm_crtc_arm_vblank_event(crtc, event);
		else
			drm_crtc_send_vblank_event(crtc, event);
	}
	spin_unlock_irq(&crtc->dev->event_lock);
}

static enum drm_mode_status
lg1314_crtc_mode_valid(struct drm_crtc *crtc, const struct drm_display_mode *m)
{
	return lg1314_mode_refresh(m) ? MODE_OK : MODE_BAD_VSCAN;
}

/*
 * A change of refresh alone (same size, the CRTC staying on) needs no
 * modeset: the flush retimes the panel and the video output, without the
 * panel power cycle of a full disable/enable.
 */
static int lg1314_crtc_atomic_check(struct drm_crtc *crtc,
				    struct drm_atomic_state *state)
{
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);
	struct drm_crtc_state *old = drm_atomic_get_old_crtc_state(state, crtc);
	struct lg1314_drm *lg = to_lg1314(crtc->dev);

	/* an input takes window 0: not with a picture on the video plane */
	if (to_lg1314_crtc_state(cs)->video_input) {
		if (!lg1314_input_rx(lg))
			return -ENODEV;
		if (lg->video.vdec_np) {
			struct drm_plane_state *ps =
				drm_atomic_get_plane_state(state, &lg->video.plane);

			if (IS_ERR(ps))
				return PTR_ERR(ps);
			if (ps->fb && ps->crtc)
				return -EBUSY;
		}
	}

	if (cs->mode_changed && cs->active && old->active &&
	    !cs->active_changed && !cs->connectors_changed &&
	    cs->mode.hdisplay == old->mode.hdisplay &&
	    cs->mode.vdisplay == old->mode.vdisplay)
		cs->mode_changed = false;
	return 0;
}

static const struct drm_crtc_helper_funcs lg1314_crtc_helper_funcs = {
	.mode_valid = lg1314_crtc_mode_valid,
	.atomic_check = lg1314_crtc_atomic_check,
	.atomic_begin = lg1314_crtc_atomic_begin,
	.atomic_enable = lg1314_crtc_atomic_enable,
	.atomic_disable = lg1314_crtc_atomic_disable,
	.atomic_flush = lg1314_crtc_atomic_flush,
};

static void lg1314_crtc_destroy_state(struct drm_crtc *crtc, struct drm_crtc_state *s)
{
	__drm_atomic_helper_crtc_destroy_state(s);
	kfree(to_lg1314_crtc_state(s));
}

static void lg1314_crtc_reset(struct drm_crtc *crtc)
{
	struct lg1314_crtc_state *s = kzalloc(sizeof(*s), GFP_KERNEL);

	if (crtc->state)
		lg1314_crtc_destroy_state(crtc, crtc->state);
	__drm_atomic_helper_crtc_reset(crtc, s ? &s->base : NULL);
}

static struct drm_crtc_state *lg1314_crtc_duplicate_state(struct drm_crtc *crtc)
{
	struct lg1314_crtc_state *s = kzalloc(sizeof(*s), GFP_KERNEL);

	if (!s)
		return NULL;
	__drm_atomic_helper_crtc_duplicate_state(crtc, &s->base);
	s->video_input = to_lg1314_crtc_state(crtc->state)->video_input;
	return &s->base;
}

static int lg1314_crtc_set_property(struct drm_crtc *crtc, struct drm_crtc_state *s,
				    struct drm_property *prop, u64 val)
{
	if (prop != to_lg1314(crtc->dev)->input.prop)
		return -EINVAL;
	to_lg1314_crtc_state(s)->video_input = val;
	return 0;
}

static int lg1314_crtc_get_property(struct drm_crtc *crtc, const struct drm_crtc_state *s,
				    struct drm_property *prop, u64 *val)
{
	if (prop != to_lg1314(crtc->dev)->input.prop)
		return -EINVAL;
	*val = container_of(s, struct lg1314_crtc_state, base)->video_input;
	return 0;
}

static const struct drm_crtc_funcs lg1314_crtc_funcs = {
	.reset = lg1314_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = lg1314_crtc_duplicate_state,
	.atomic_destroy_state = lg1314_crtc_destroy_state,
	.atomic_set_property = lg1314_crtc_set_property,
	.atomic_get_property = lg1314_crtc_get_property,
	.enable_vblank = lg1314_enable_vblank,
	.disable_vblank = lg1314_disable_vblank,
};

/* --------------------------------------------------------------- connector -- */

/*
 * The OSD graphics plane is SR-scaled to the 3840x2160 panel. The OSD header
 * input size is set from the framebuffer per flip; the SR output is fixed to
 * the panel. Timings are nominal; the real panel timing is fixed by the OVI
 * VX1 table.
 */
#define LG1314_MODE(clk, hd, hss, hse, ht, vd, vss, vse, vt, type) \
	{ DRM_MODE("", DRM_MODE_TYPE_DRIVER | (type), clk, hd, hss, hse, ht, 0, \
		   vd, vss, vse, vt, 0, DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC) }
/*
 * The 1000/1001 clock, rounded up (74.176, 148.352, 593.407 MHz): Kodi takes
 * a mode as a 1000/1001 rate only when its clock (kHz) isn't a multiple of 5.
 */
#define LG1314_CLK_1001(clk)	(((clk) * 1000 + 1000) / 1001)
/* each size at 60, 59.94, 50, 48 and 47.952 Hz: the CEA clocks and lines */
#define LG1314_MODES(clk, clk48, hd, hss, hse, ht60, ht50, ht48, vd, vss, vse, vt, type) \
	LG1314_MODE(clk, hd, hss, hse, ht60, vd, vss, vse, vt, type),		\
	LG1314_MODE(LG1314_CLK_1001(clk), hd, hss, hse, ht60, vd, vss, vse, vt, 0),	\
	LG1314_MODE(clk, hd, hss, hse, ht50, vd, vss, vse, vt, 0),		\
	LG1314_MODE(clk48, hd, hss, hse, ht48, vd, vss, vse, vt, 0),		\
	LG1314_MODE(LG1314_CLK_1001(clk48), hd, hss, hse, ht48, vd, vss, vse, vt, 0)

static const struct drm_display_mode lg1314_modes[] = {
	/*
	 * Native 4K plane (1:1, OSD buffer mode). NB: slips lines under heavy
	 * memory traffic (OSD fetch starved on LBUS); see cfw/4k-osd.md.
	 */
	LG1314_MODES(594000, 594000, 3840, 4016, 4104, 4400, 5280, 5500,
		     2160, 2168, 2178, 2250, 0),
	LG1314_MODES(148500, 148500, 1920, 2008, 2052, 2200, 2640, 2750,
		     1080, 1084, 1089, 1125, DRM_MODE_TYPE_PREFERRED),
	/* 720p48 (CEA has none): the 60 Hz lines at a lower clock */
	LG1314_MODES(74250, 59400, 1280, 1390, 1430, 1650, 1980, 1650,
		     720, 725, 730, 750, 0),
};

static int lg1314_conn_get_modes(struct drm_connector *connector)
{
	int i, count = 0;

	lg1314_hdr_edid(connector);

	for (i = 0; i < ARRAY_SIZE(lg1314_modes); i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &lg1314_modes[i]);
		if (!mode)
			continue;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
		count++;
	}
	return count;
}

static const struct drm_connector_helper_funcs lg1314_conn_helper_funcs = {
	.get_modes = lg1314_conn_get_modes,
};

static const struct drm_connector_funcs lg1314_conn_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

/* ------------------------------------------------------------------- driver -- */

static const struct drm_framebuffer_funcs lg1314_fb_funcs = {
	.destroy = drm_gem_fb_destroy,
	.create_handle = drm_gem_fb_create_handle,
};

/* drm_gem_fb_create, plus the AFBC size checks for AFBC framebuffers. */
static struct drm_framebuffer *
lg1314_fb_create(struct drm_device *dev, struct drm_file *file,
		 const struct drm_format_info *info,
		 const struct drm_mode_fb_cmd2 *mode_cmd)
{
	struct drm_afbc_framebuffer *afbc_fb;
	int ret;

	afbc_fb = kzalloc(sizeof(*afbc_fb), GFP_KERNEL);
	if (!afbc_fb)
		return ERR_PTR(-ENOMEM);

	ret = drm_gem_fb_init_with_funcs(dev, &afbc_fb->base, file, info,
					 mode_cmd, &lg1314_fb_funcs);
	if (ret) {
		kfree(afbc_fb);
		return ERR_PTR(ret);
	}

	if (drm_is_afbc(mode_cmd->modifier[0])) {
		ret = drm_gem_fb_afbc_init(dev, info, mode_cmd, afbc_fb);
		if (ret) {
			drm_framebuffer_put(&afbc_fb->base);
			return ERR_PTR(ret);
		}
	}
	return &afbc_fb->base;
}

static const struct drm_mode_config_funcs lg1314_mode_config_funcs = {
	.fb_create = lg1314_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

DEFINE_DRM_GEM_DMA_FOPS(lg1314_fops);

static struct drm_driver lg1314_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &lg1314_fops,
	.name = "lg1314",
	.desc = "LG1314 OLED display",
	.major = 1,
	.minor = 0,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static int lg1314_init_mode_config(struct lg1314_drm *lg)
{
	struct drm_device *drm = &lg->drm;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	/* each plane checks its own minimum (the cursor's images are small) */
	drm->mode_config.min_width = 1;
	drm->mode_config.max_width = LG1314_PANEL_W;
	drm->mode_config.min_height = 1;
	drm->mode_config.max_height = LG1314_PANEL_H;
	drm->mode_config.funcs = &lg1314_mode_config_funcs;

	drm_connector_helper_add(&lg->connector, &lg1314_conn_helper_funcs);
	ret = drm_connector_init(drm, &lg->connector, &lg1314_conn_funcs,
				 DRM_MODE_CONNECTOR_DPI);
	if (ret)
		return ret;

	ret = drm_universal_plane_init(drm, &lg->primary, 0, &lg1314_primary_funcs,
				       lg1314_formats, ARRAY_SIZE(lg1314_formats),
				       afbc ? lg1314_primary_modifiers :
					      lg1314_primary_modifiers + 1,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&lg->primary, &lg1314_primary_helper_funcs);
	/* The OSD sits above the video plane. */
	ret = drm_plane_create_zpos_immutable_property(&lg->primary, 1);
	if (ret)
		return ret;

	ret = lg1314_cursor_init(lg);
	if (ret)
		return ret;

	ret = drm_crtc_init_with_planes(drm, &lg->crtc, &lg->primary, &lg->cursor,
					&lg1314_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&lg->crtc, &lg1314_crtc_helper_funcs);

	ret = drm_simple_encoder_init(drm, &lg->encoder, DRM_MODE_ENCODER_NONE);
	if (ret)
		return ret;
	lg->encoder.possible_crtcs = drm_crtc_mask(&lg->crtc);
	ret = drm_connector_attach_encoder(&lg->connector, &lg->encoder);
	if (ret)
		return ret;
	ret = lg1314_hdr_init_props(lg);
	if (ret)
		return ret;

	ret = lg1314_video_init(lg);
	if (ret)
		return ret;
	ret = lg1314_input_init(lg);
	if (ret)
		return ret;
	/* the capture devices are extras: the display comes up without them */
	ret = lg1314_gcp_init(lg);
	if (ret)
		dev_warn(lg->dev, "no GCP capture device: %d\n", ret);
	ret = lg1314_vtm_init(lg);
	if (ret)
		dev_warn(lg->dev, "no VTM capture device: %d\n", ret);
	ret = lg1314_cap_init(lg);
	if (ret)
		dev_warn(lg->dev, "no input capture device: %d\n", ret);

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);
	return 0;
}

/* A reserved-memory region of ours, by its memory-region-names entry. */
static int lg1314_get_region(struct lg1314_drm *lg, const char *name,
			     struct resource *res)
{
	struct device_node *np;
	int idx, ret;

	idx = of_property_match_string(lg->dev->of_node, "memory-region-names", name);
	if (idx < 0)
		return dev_err_probe(lg->dev, idx, "missing %s region\n", name);
	np = of_parse_phandle(lg->dev->of_node, "memory-region", idx);
	if (!np)
		return dev_err_probe(lg->dev, -EINVAL, "bad %s region\n", name);
	ret = of_address_to_resource(np, 0, res);
	of_node_put(np);
	return ret;
}

/* The DE firmware image region and the memory layout handed to the firmware. */
static int lg1314_get_de_regions(struct lg1314_drm *lg)
{
	struct lg1314_de_mem *m = &lg->de_mem;
	struct resource fw;
	int ret, idx;

	ret = lg1314_get_region(lg, "de-fw", &fw);
	if (!ret)
		ret = lg1314_get_region(lg, "de-fw-m0", &m->fw_m0);
	if (!ret)
		ret = lg1314_get_region(lg, "de-prew", &m->prew);
	if (!ret)
		ret = lg1314_get_region(lg, "de-hdr", &m->hdr);
	if (!ret)
		ret = lg1314_get_region(lg, "de-frm", &m->frm);
	if (!ret)
		ret = lg1314_get_region(lg, "de-vt", &m->vt);
	if (!ret)
		ret = lg1314_get_region(lg, "be", &m->be);
	if (!ret)
		ret = lg1314_get_region(lg, "vdec-dpb", &m->vdec_dpb);
	if (!ret)
		ret = lg1314_get_region(lg, "scanout", &m->scanout);
	if (ret)
		return ret;
	if (of_property_read_u32(lg->dev->of_node, "lge,de-model", &m->model))
		return dev_err_probe(lg->dev, -EINVAL, "missing lge,de-model\n");

	lg->de_fw_phys = fw.start;
	lg->de_fw_size = resource_size(&fw);

	/* Optional: the span of every "vdec-shared" region. */
	ret = of_property_count_strings(lg->dev->of_node, "memory-region-names");
	for (idx = 0; idx < ret; idx++) {
		const char *name;
		struct device_node *np;
		struct resource r;

		if (of_property_read_string_index(lg->dev->of_node, "memory-region-names",
						  idx, &name) || strcmp(name, "vdec-shared"))
			continue;
		np = of_parse_phandle(lg->dev->of_node, "memory-region", idx);
		if (!np || of_address_to_resource(np, 0, &r)) {
			of_node_put(np);
			return dev_err_probe(lg->dev, -EINVAL, "bad vdec-shared region\n");
		}
		of_node_put(np);
		if (!m->vdec_shared.end) {
			m->vdec_shared = r;
		} else {
			m->vdec_shared.start = min(m->vdec_shared.start, r.start);
			m->vdec_shared.end = max(m->vdec_shared.end, r.end);
		}
	}

	/* The DE reads pictures from the decoded-picture and surface pools. */
	lg->video_mem_start = min(m->vdec_dpb.start, m->scanout.start);
	lg->video_mem_end = max(m->vdec_dpb.end, m->scanout.end) + 1;
	return 0;
}

static int lg1314_get_micom(struct lg1314_drm *lg)
{
	struct device_node *np;

	np = of_parse_phandle(lg->dev->of_node, "lge,micom", 0);
	if (!np)
		return dev_err_probe(lg->dev, -EINVAL, "missing lge,micom phandle\n");

	lg->micom = of_find_i2c_device_by_node(np);
	of_node_put(np);
	if (!lg->micom)
		return -EPROBE_DEFER;
	return 0;
}

/* The panel's timing controller, for its highlight boost (optional). */
static int lg1314_get_tcon(struct lg1314_drm *lg)
{
	struct device_node *np;

	np = of_parse_phandle(lg->dev->of_node, "lge,tcon", 0);
	if (!np)
		return 0;
	lg->hdr.tcon = of_find_i2c_device_by_node(np);
	of_node_put(np);
	return lg->hdr.tcon ? 0 : -EPROBE_DEFER;
}

static void lg1314_release_rmem(void *dev)
{
	of_reserved_mem_device_release(dev);
}

static void lg1314_pm_debugfs_init(struct lg1314_drm *lg);

static int lg1314_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct lg1314_drm *lg;
	int ret, i;

	/*
	 * Scanout buffers come from the "scanout" pool (idx 0). -EBUSY: the
	 * pool is still attached from an earlier binding that didn't release
	 * it (older builds of this driver); it's the same pool, so carry on.
	 * Attached before the DRM device, so it is released after it.
	 */
	ret = of_reserved_mem_device_init_by_idx(dev, dev->of_node, 0);
	if (ret && ret != -EBUSY)
		return dev_err_probe(dev, ret, "no scanout memory region\n");
	ret = devm_add_action_or_reset(dev, lg1314_release_rmem, dev);
	if (ret)
		return ret;

	lg = devm_drm_dev_alloc(dev, &lg1314_drm_driver, struct lg1314_drm, drm);
	if (IS_ERR(lg))
		return PTR_ERR(lg);
	lg->osd_sharpen = -1;	/* the hardware's: unknown until set */
	lg->dev = dev;
	platform_set_drvdata(pdev, lg);

	ret = lg1314_dpg_init(lg);	/* may defer for the EEPROM: do it first */
	if (ret)
		return ret;

	ret = drmm_mutex_init(&lg->drm, &lg->de_lock);
	if (ret)
		return ret;
	ret = lg1314_hdr_setup(lg);
	if (ret)
		return ret;

	for (i = 0; i < LG1314_REG_COUNT; i++) {
		lg->mmio[i].phys = lg1314_regions[i].phys;
		lg->mmio[i].size = lg1314_regions[i].size;
		lg->mmio[i].virt = devm_ioremap(dev, lg1314_regions[i].phys,
						lg1314_regions[i].size);
		if (!lg->mmio[i].virt)
			return -ENOMEM;
	}

	ret = lg1314_ovi_init(lg);
	if (ret)
		return ret;
	lg->tcon_i2c_en = devm_gpiod_get_optional(dev, "tcon-i2c-enable", GPIOD_ASIS);
	if (IS_ERR(lg->tcon_i2c_en))
		return dev_err_probe(dev, PTR_ERR(lg->tcon_i2c_en), "tcon-i2c-enable gpio\n");

	ret = lg1314_get_micom(lg);
	if (ret)
		return ret;
	ret = lg1314_get_tcon(lg);
	if (ret)
		goto err_micom;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* The DE firmware image and working-memory regions. */
	ret = lg1314_get_de_regions(lg);
	if (ret)
		goto err_micom;

	ret = lg1314_init_mode_config(lg);
	if (ret)
		goto err_video;

	lg->irq = platform_get_irq(pdev, 0);
	if (lg->irq < 0) {
		ret = lg->irq;
		goto err_video;
	}
	lg1314_osd_vsync_irq(lg, false);
	ret = devm_request_irq(dev, lg->irq, lg1314_vsync_irq, IRQF_SHARED,
			       "lg1314-vsync", lg);
	if (ret)
		goto err_video;

	ret = platform_get_irq(pdev, 1);
	if (ret < 0)
		goto err_video;
	ret = devm_request_irq(dev, ret, lg1314_video_tick_irq, IRQF_SHARED,
			       "lg1314-video-tick", lg);
	if (ret)
		goto err_video;

	/* DE IPC (firmware -> host): Dolby Vision record requests */
	ret = platform_get_irq_optional(pdev, 2);
	if (ret > 0)
		ret = lg1314_dovi_init(lg, ret);
	else if (ret == -ENXIO)
		ret = 0;
	if (ret)
		goto err_video;

	/*
	 * Evict any firmware framebuffer before we take over the display.
	 * lxboot leaves the OSD scanning out a linear buffer that the boot
	 * DT can expose as a simple-framebuffer (driven by simpledrm/fbcon);
	 * that buffer lives apart from our scanout pool, so remove all
	 * conflicting framebuffers by name rather than by our own aperture.
	 */
	ret = aperture_remove_all_conflicting_devices(lg1314_drm_driver.name);
	if (ret)
		goto err_video;

	ret = lg1314_status_init(lg);
	if (ret)
		goto err_video;

	ret = drm_dev_register(&lg->drm, 0);
	if (ret)
		goto err_video;
	lg1314_de_debugfs_init(lg);
	lg1314_ovi_debugfs_init(lg);
	lg1314_pm_debugfs_init(lg);
	lg1314_video_debugfs_init(lg);
	lg1314_dpg_debugfs_init(lg);

	drm_client_setup(&lg->drm, NULL);
	return 0;

err_video:
	lg1314_cap_fini(lg);
	lg1314_vtm_fini(lg);
	lg1314_gcp_fini(lg);
	lg1314_input_fini(lg);
	lg1314_video_fini(lg);
err_micom:
	if (lg->hdr.tcon)
		put_device(&lg->hdr.tcon->dev);
	put_device(&lg->micom->dev);
	return ret;
}

static void lg1314_remove(struct platform_device *pdev)
{
	struct lg1314_drm *lg = platform_get_drvdata(pdev);

	lg1314_osd_detach(lg);
	lg1314_dpg_detach(lg);
	drm_dev_unplug(&lg->drm);
	/* the timing controller while the panel is still powered */
	lg1314_hdr_fini(lg);
	drm_atomic_helper_shutdown(&lg->drm);
	lg1314_cap_fini(lg);
	lg1314_vtm_fini(lg);
	lg1314_gcp_fini(lg);
	lg1314_input_fini(lg);
	lg1314_video_fini(lg);
	if (lg->hdr.tcon)
		put_device(&lg->hdr.tcon->dev);
	put_device(&lg->micom->dev);
}

static void lg1314_shutdown(struct platform_device *pdev)
{
	struct lg1314_drm *lg = platform_get_drvdata(pdev);

	lg1314_hdr_fini(lg);
	lg->keep_vcc = true;
	drm_atomic_helper_shutdown(&lg->drm);
}

static int lg1314_pm_suspend(struct device *dev)
{
	struct lg1314_drm *lg = dev_get_drvdata(dev);
	int ret;

	lg->keep_vcc = true;
	ret = drm_mode_config_helper_suspend(&lg->drm);
	lg->keep_vcc = false;
	return ret;
}

/* The DE firmware doesn't survive STR. */
static int lg1314_pm_resume(struct device *dev)
{
	struct lg1314_drm *lg = dev_get_drvdata(dev);

	lg->de_fw_loaded = false;
	return drm_mode_config_helper_resume(&lg->drm);
}

static DEFINE_SIMPLE_DEV_PM_OPS(lg1314_pm_ops, lg1314_pm_suspend, lg1314_pm_resume);

#ifdef CONFIG_DEBUG_FS
/* "pm_cycle": this driver's suspend and resume, without a system suspend. */
static ssize_t lg1314_pm_cycle_write(struct file *file, const char __user *ubuf,
				     size_t count, loff_t *ppos)
{
	struct lg1314_drm *lg = file->private_data;
	int ret;

	ret = lg1314_pm_suspend(lg->dev);
	if (ret)
		return ret;
	msleep(2000);
	ret = lg1314_pm_resume(lg->dev);
	return ret ? ret : count;
}

static const struct file_operations lg1314_pm_cycle_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = lg1314_pm_cycle_write,
	.llseek = default_llseek,
};

static void lg1314_pm_debugfs_init(struct lg1314_drm *lg)
{
	debugfs_create_file("pm_cycle", 0200, lg->drm.debugfs_root, lg,
			    &lg1314_pm_cycle_fops);
}
#else
static void lg1314_pm_debugfs_init(struct lg1314_drm *lg) { }
#endif

static const struct of_device_id lg1314_of_match[] = {
	{ .compatible = "lge,lg1314-drm" },
	{ }
};
MODULE_DEVICE_TABLE(of, lg1314_of_match);

static struct platform_driver lg1314_platform_driver = {
	.probe = lg1314_probe,
	.remove = lg1314_remove,
	.shutdown = lg1314_shutdown,
	.driver = {
		.name = "lg1314-drm",
		.of_match_table = lg1314_of_match,
		.pm = pm_sleep_ptr(&lg1314_pm_ops),
	},
};
module_platform_driver(lg1314_platform_driver);

MODULE_DESCRIPTION("LG1314 OLED DRM driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(DE_FW_NAME);
