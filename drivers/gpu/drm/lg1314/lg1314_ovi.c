// SPDX-License-Identifier: GPL-2.0
/* LG1314 OVI bring-up: drive the VX1 link to the OLED panel. */

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/nvmem-consumer.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include "lg1314_drm.h"
#include "lg1314_ovi_tbl.h"

static void ovi_apply(struct lg1314_drm *lg, const struct lg1314_ovi_reg *tbl,
		      size_t n)
{
	bool ignore = false;
	size_t i;

	for (i = 0; i < n; i++) {
		u32 op = tbl[i].addr & LG1314_OVI_OP_MASK;

		switch (op) {
		case LG1314_OVI_OP_WAIT:
			if (!ignore)
				udelay(tbl[i].val);
			break;
		case LG1314_OVI_OP_CHECK:
			if (tbl[i].val >= LG1314_OVI_SET_A0_START)
				ignore = (tbl[i].val != LG1314_OVI_SET_A0_START);
			else if (tbl[i].val == LG1314_OVI_CHECK_END)
				ignore = false;
			break;
		default: /* WRITE */
			if (!ignore)
				lg1314_wr(lg, tbl[i].addr, tbl[i].val);
			break;
		}
	}
}

/* Display PLL with spread spectrum, then the DPE path. */
static void ovi_disp_pll(struct lg1314_drm *lg)
{
	lg1314_wr(lg, LG1314_OVI_SS_REG1, 0x10212694);
	lg1314_wr(lg, LG1314_OVI_SS_REG2, 0x0aa40080);
	lg1314_wr(lg, LG1314_OVI_SS_REG3, lg1314_rd(lg, LG1314_OVI_SS_REG3) | 0x01400000);
	lg1314_wr(lg, LG1314_OVI_DISP_PLL_REG, 0xff800000);
	udelay(100);
	lg1314_wr(lg, LG1314_OVI_SS_REG1, 0x10212690);

	lg1314_wr(lg, LG1314_OVI_DPE_PATH_REG, 0x1);
}

/*
 * Per-chip swing trim: one fuse nibble per lane moves the lane's 3-bit swing
 * level. lxboot's steps and unsigned clamp, so an underflow ends at 7 too.
 */
#define OVI_SWING_LANES		24

static u32 ovi_swing_trim(u32 level, u32 n)
{
	static const s8 step[11] = { 0, 3, 3, 2, 1, 0, 0, -1, -2, -2, -3 };

	if (!level || n < 1 || n > 10)
		return level;
	return min_t(u32, level + step[n], 7);
}

/* Fuse nibble of each lane: 0x98 bits 24-31, 0xa0, 0xa4, then 0xa8 bits 8-31. */
static u32 ovi_swing_nibble(const u32 *otp, int lane)
{
	if (lane < 2)
		return otp[0] >> (24 + 4 * lane) & 0xf;
	if (lane < 10)
		return otp[2] >> (4 * (lane - 2)) & 0xf;
	if (lane < 18)
		return otp[3] >> (4 * (lane - 10)) & 0xf;
	return otp[4] >> (8 + 4 * (lane - 18)) & 0xf;
}

/* Lanes 0-9, 10-19, 20-23 in three registers, 3 bits each. */
static void ovi_swing_correct(struct lg1314_drm *lg)
{
	static const u32 regs[] = { 0xc930a00c, 0xc930a010, 0xc930a014 };
	int lane;

	for (lane = 0; lane < OVI_SWING_LANES; lane++) {
		u32 reg = regs[lane / 10], shift = 3 * (lane % 10);
		u32 v = lg1314_rd(lg, reg);
		u32 level = v >> shift & 7;

		level = ovi_swing_trim(level, ovi_swing_nibble(lg->swing_otp, lane));
		lg1314_wr(lg, reg, (v & ~(7 << shift)) | level << shift);
	}
}

/* Without the fuses the table's swing is used. */
int lg1314_ovi_init(struct lg1314_drm *lg)
{
	struct nvmem_cell *cell;
	size_t len;
	void *buf;

	cell = devm_nvmem_cell_get(lg->dev, "vx1-swing");
	if (IS_ERR(cell)) {
		if (PTR_ERR(cell) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev_info(lg->dev, "no swing trim fuses: %pe\n", cell);
		return 0;
	}
	buf = nvmem_cell_read(cell, &len);
	if (IS_ERR(buf))
		return dev_err_probe(lg->dev, PTR_ERR(buf), "swing trim fuses\n");
	if (len == sizeof(lg->swing_otp)) {
		memcpy(lg->swing_otp, buf, len);
		lg->swing_trim = lg->swing_otp[4] & 0xff;
	}
	kfree(buf);
	return 0;
}

int lg1314_ovi_enable(struct lg1314_drm *lg)
{
	ovi_disp_pll(lg);
	ovi_apply(lg, lg1314_de_disp_init, ARRAY_SIZE(lg1314_de_disp_init));
	ovi_apply(lg, lg1314_ovi_4k120_vx1_16lane, ARRAY_SIZE(lg1314_ovi_4k120_vx1_16lane));
	if (lg->swing_trim)
		ovi_swing_correct(lg);
	lg1314_wr(lg, LG1314_OVI_CLKGATE_REG, 0x01dd7240);
	lg1314_wr(lg, LG1314_OVI_CTOP_C418_REG,
		  lg1314_rd(lg, LG1314_OVI_CTOP_C418_REG) | BIT(22));
	return 0;
}

void lg1314_ovi_disable(struct lg1314_drm *lg)
{
	lg1314_wr(lg, LG1314_OVI_CHPOWER_REG, 0);
}

#ifdef CONFIG_DEBUG_FS
/* T-CON pattern generator (OVI_HW_M19_SetPatternGenerator): bypasses DE/OSD/PE. */
#define TCON_PGEN_CTL		0xc90700d4
#define  PGEN_TEST		BIT(0)
#define  PGEN_MODE		GENMASK(7, 3)
#define TCON_PGEN_AGPR1		0xc90700e4
#define TCON_PGEN_AGPG1		0xc90700e8
#define TCON_PGEN_AGPB1		0xc90700ec

static const struct {
	const char *name;
	int mode;	/* -1: off */
} ovi_tpg_modes[] = {
	{ "off", -1 }, { "white", 0x0 }, { "black", 0x4 }, { "bars", 0x3 },
};

static ssize_t ovi_tpg_write(struct file *file, const char __user *ubuf,
			     size_t count, loff_t *ppos)
{
	struct lg1314_drm *lg = file->private_data;
	char buf[16];
	size_t i;
	u32 v;

	if (count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = 0;
	strim(buf);
	for (i = 0; i < ARRAY_SIZE(ovi_tpg_modes); i++)
		if (!strcmp(buf, ovi_tpg_modes[i].name))
			break;
	if (i == ARRAY_SIZE(ovi_tpg_modes))
		return -EINVAL;

	lg1314_wr(lg, TCON_PGEN_AGPR1, 0x3ff);
	lg1314_wr(lg, TCON_PGEN_AGPG1, 0x3ff);
	lg1314_wr(lg, TCON_PGEN_AGPB1, 0x3ff);
	v = lg1314_rd(lg, TCON_PGEN_CTL);
	if (ovi_tpg_modes[i].mode < 0)
		v &= ~PGEN_TEST;
	else
		v = (v & ~0xff) | FIELD_PREP(PGEN_MODE, ovi_tpg_modes[i].mode) | PGEN_TEST;
	lg1314_wr(lg, TCON_PGEN_CTL, v);
	return count;
}

static const struct file_operations ovi_tpg_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = ovi_tpg_write,
	.llseek = default_llseek,
};

void lg1314_ovi_debugfs_init(struct lg1314_drm *lg)
{
	debugfs_create_file("tpg", 0200, lg->drm.debugfs_root, lg, &ovi_tpg_fops);
}
#else
void lg1314_ovi_debugfs_init(struct lg1314_drm *lg) { }
#endif
