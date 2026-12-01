# SPDX-License-Identifier: GPL-2.0
lg1314-drm-y := lg1314_drm.o lg1314_ovi.o lg1314_de.o lg1314_panel.o lg1314_osd.o lg1314_cursor.o lg1314_video.o lg1314_hdr.o lg1314_dovi.o lg1314_dovi_dm.o \
	lg1314_status.o lg1314_hdr_tf.o lg1314_hdr10plus.o lg1314_input.o \
	lg1314_dpg.o lg1314_dpg_curve.o lg1314_capbuf.o lg1314_gcp.o lg1314_vtm.o lg1314_cap.o

# Dolby Vision display management is floating point
CFLAGS_lg1314_dovi_dm.o += $(CC_FLAGS_FPU) -fno-math-errno
CFLAGS_REMOVE_lg1314_dovi_dm.o += $(CC_FLAGS_NO_FPU)
# so are the HDR transfer functions (computed once at init)
CFLAGS_lg1314_hdr_tf.o += $(CC_FLAGS_FPU) -fno-math-errno
CFLAGS_REMOVE_lg1314_hdr_tf.o += $(CC_FLAGS_NO_FPU)
# and the HDR10+ tone curves
CFLAGS_lg1314_hdr10plus.o += $(CC_FLAGS_FPU) -fno-math-errno
CFLAGS_REMOVE_lg1314_hdr10plus.o += $(CC_FLAGS_NO_FPU)
# and the output gamma curve
CFLAGS_lg1314_dpg_curve.o += $(CC_FLAGS_FPU) -fno-math-errno
CFLAGS_REMOVE_lg1314_dpg_curve.o += $(CC_FLAGS_NO_FPU)

obj-$(CONFIG_DRM_LG1314) += lg1314-drm.o
