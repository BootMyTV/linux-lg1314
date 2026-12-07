// SPDX-License-Identifier: GPL-2.0
/*
 * The output gamma LUT's power curve, in floating point (built with the FPU
 * enabled; the caller brackets it with kernel_fpu_begin() / kernel_fpu_end()).
 */
#include "lg1314_fpmath.h"
#include "lg1314_drm.h"

/*
 * @lut[i] = (i / 1023) ^ (@gamma_x100 / 220) at 15 bits: the panel's own
 * response is 2.2 (factory, in the TCON), so this makes the display's overall
 * gamma @gamma_x100 / 100, as the vendor's gGammaTBL curves do (190: x^0.864,
 * 240: x^1.091).
 */
void lg1314_dpg_curve(u16 *lut, unsigned int gamma_x100)
{
	double e = gamma_x100 / 220.0;
	int i;

	for (i = 0; i < LG1314_DPG_PTS; i++) {
		double v = dm_pow(i / (double)(LG1314_DPG_PTS - 1), e) *
			   LG1314_DPG_MAX + 0.5;

		lut[i] = v >= LG1314_DPG_MAX ? LG1314_DPG_MAX : (u16)v;
	}
}
