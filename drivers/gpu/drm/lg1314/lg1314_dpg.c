// SPDX-License-Identifier: GPL-2.0
/*
 * The output stage's gamma LUT (DPE "LED" block, DPG): three 1024-entry 15-bit
 * LUTs after the OSD mixer, so they shape video and GUI alike. The vendor puts
 * its gamma choice (1.9 / 2.2 / 2.4 / BT.1886, as powers relative to the
 * panel's native 2.2) and its colour temperature (per-channel gains) here; see
 * cfw/picture_quality.md. The colour temperature starts from the unit's factory
 * white balance (board EEPROM, nvmem cell "white-balance"). Neutral settings
 * (gamma 2.2, unity gains) leave the LUT off, as at power-on.
 */
#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/fpu.h>
#include <linux/fs.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "lg1314_drm.h"

#define DPG_EN			0xc9020600
#define DPG_EN_ON		BIT(0)
#define DPG_WR_DONE		0xc9020604
#define DPG_WR_DONE_ON		BIT(0)
#define DPG_WDATA		0xc9020608
#define DPG_WDATA_DATA		GENMASK(14, 0)
#define DPG_WDATA_ADDR		GENMASK(25, 16)
#define DPG_WDATA_WE		GENMASK(30, 28)	/* R 4, G 2, B 1 */

#define DPG_LUT_BYTES		(3 * LG1314_DPG_PTS * sizeof(u16))

/*
 * dpg_gamma: the display's gamma × 100 (default 220: the panel as it is).
 * dpg_white: the white point: a factory white balance point (warm, the
 *   default, is the vendor's Cinema / Expert "Warm 2"; normal; cool), native
 *   (the panel's own: unity gains), or custom (reads so once a gain is set).
 *   Writing a point loads its gains.
 * dpg_gain_r/g/b: the per-channel gains in use, per mille, at most 1000.
 *   Writing one makes the white point custom (the others keep their values).
 * dpg_custom: use the LUT written to debugfs dpg_lut instead of the above.
 */
enum {
	DPG_WHITE_COOL, DPG_WHITE_NORMAL, DPG_WHITE_WARM,	/* factory order */
	DPG_WHITE_NATIVE, DPG_WHITE_CUSTOM,
};
static const char * const dpg_white_names[] = {
	"cool", "normal", "warm", "native", "custom",
};

static unsigned int dpg_gamma = 220;
static bool dpg_custom;

static DEFINE_MUTEX(dpg_lock);
static struct lg1314_drm *dpg_dev;		/* under dpg_lock */
static int dpg_white = DPG_WHITE_WARM;		/* under dpg_lock */
static u32 dpg_custom_gain[3] = { 1000000, 1000000, 1000000 };	/* ppm, under dpg_lock */
static u16 dpg_custom_lut[3][LG1314_DPG_PTS];	/* under dpg_lock */
static bool dpg_custom_valid;			/* under dpg_lock */

/*
 * The gains (ppm) for the white point: the factory point's once @lg has read
 * them (unity before, or without factory data). dpg_lock held.
 */
static void dpg_gains(struct lg1314_drm *lg, u32 gain[3])
{
	int c;

	for (c = 0; c < 3; c++) {
		if (dpg_white == DPG_WHITE_CUSTOM)
			gain[c] = dpg_custom_gain[c];
		else if (dpg_white < DPG_WHITE_NATIVE && lg && lg->dpg.factory_valid)
			gain[c] = lg->dpg.factory[dpg_white][c];
		else
			gain[c] = 1000000;
	}
}

static void dpg_write(struct lg1314_drm *lg, const u16 lut[3][LG1314_DPG_PTS])
{
	static const u8 we[3] = { 4, 2, 1 };
	int c, i;

	for (c = 0; c < 3; c++)
		for (i = 0; i < LG1314_DPG_PTS; i++)
			lg1314_wr(lg, DPG_WDATA,
				  FIELD_PREP(DPG_WDATA_WE, we[c]) |
				  FIELD_PREP(DPG_WDATA_ADDR, i) |
				  FIELD_PREP(DPG_WDATA_DATA, lut[c][i]));
	lg1314_wr(lg, DPG_WR_DONE, DPG_WR_DONE_ON);
}

/* The LUT as the params say, if not so already. dpg_lock held. */
static void dpg_apply(struct lg1314_drm *lg)
{
	unsigned int gamma = clamp(READ_ONCE(dpg_gamma), 100U, 300U);
	bool custom = READ_ONCE(dpg_custom) && dpg_custom_valid;
	u16 (*lut)[LG1314_DPG_PTS] = lg->dpg.next;
	u32 gain[3];	/* parts per million */
	bool on;
	int c, i;

	dpg_gains(lg, gain);
	on = custom || gamma != 220 ||
	     gain[0] != 1000000 || gain[1] != 1000000 || gain[2] != 1000000;

	if (!on) {
		if (lg->dpg.state != 0)
			lg1314_wr(lg, DPG_EN, 0);
		lg->dpg.state = 0;
		return;
	}

	if (custom) {
		memcpy(lut, dpg_custom_lut, sizeof(dpg_custom_lut));
	} else {
		kernel_fpu_begin();
		lg1314_dpg_curve(lut[0], gamma);
		kernel_fpu_end();
		for (c = 2; c >= 0; c--)
			for (i = 0; i < LG1314_DPG_PTS; i++)
				lut[c][i] = min_t(u64, LG1314_DPG_MAX,
					DIV_ROUND_CLOSEST_ULL((u64)lut[0][i] * gain[c], 1000000));
	}

	if (lg->dpg.state == 1 && !memcmp(lut, lg->dpg.lut, sizeof(lg->dpg.lut)))
		return;
	dpg_write(lg, lut);
	memcpy(lg->dpg.lut, lut, sizeof(lg->dpg.lut));
	if (lg->dpg.state != 1)
		lg1314_wr(lg, DPG_EN, DPG_EN_ON);
	lg->dpg.state = 1;
}

/* dpg_lock held */
static void dpg_update_locked(void)
{
	if (dpg_dev)
		dpg_apply(dpg_dev);
}

static void dpg_update(void)
{
	mutex_lock(&dpg_lock);
	dpg_update_locked();
	mutex_unlock(&dpg_lock);
}

static int dpg_set_uint(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_uint(val, kp);

	if (!ret)
		dpg_update();
	return ret;
}

static int dpg_set_bool(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_bool(val, kp);

	if (!ret)
		dpg_update();
	return ret;
}

static int dpg_set_white(const char *val, const struct kernel_param *kp)
{
	int i = sysfs_match_string(dpg_white_names, val);

	if (i < 0)
		return i;
	mutex_lock(&dpg_lock);
	if (i == DPG_WHITE_CUSTOM && dpg_white != DPG_WHITE_CUSTOM)
		dpg_gains(dpg_dev, dpg_custom_gain);	/* custom from what's in use */
	dpg_white = i;
	dpg_update_locked();
	mutex_unlock(&dpg_lock);
	return 0;
}

static int dpg_get_white(char *buf, const struct kernel_param *kp)
{
	int ret;

	mutex_lock(&dpg_lock);
	ret = sysfs_emit(buf, "%s\n", dpg_white_names[dpg_white]);
	mutex_unlock(&dpg_lock);
	return ret;
}

/* kp->arg: the channel, 0 R, 1 G, 2 B */
static int dpg_set_gain(const char *val, const struct kernel_param *kp)
{
	int c = *(const int *)kp->arg;
	unsigned int v;
	int ret = kstrtouint(val, 0, &v);

	if (ret)
		return ret;
	if (v > 1000)
		return -EINVAL;
	mutex_lock(&dpg_lock);
	if (dpg_white != DPG_WHITE_CUSTOM)
		dpg_gains(dpg_dev, dpg_custom_gain);	/* the others keep theirs */
	dpg_custom_gain[c] = v * 1000;
	dpg_white = DPG_WHITE_CUSTOM;
	dpg_update_locked();
	mutex_unlock(&dpg_lock);
	return 0;
}

static int dpg_get_gain(char *buf, const struct kernel_param *kp)
{
	int c = *(const int *)kp->arg;
	u32 gain[3];

	mutex_lock(&dpg_lock);
	dpg_gains(dpg_dev, gain);
	mutex_unlock(&dpg_lock);
	return sysfs_emit(buf, "%u\n", DIV_ROUND_CLOSEST(gain[c], 1000));
}

static const struct kernel_param_ops dpg_white_ops = {
	.set = dpg_set_white,
	.get = dpg_get_white,
};

static const struct kernel_param_ops dpg_gain_ops = {
	.set = dpg_set_gain,
	.get = dpg_get_gain,
};

static const struct kernel_param_ops dpg_uint_ops = {
	.set = dpg_set_uint,
	.get = param_get_uint,
};

static const struct kernel_param_ops dpg_bool_ops = {
	.set = dpg_set_bool,
	.get = param_get_bool,
};

static const int dpg_chan[3] = { 0, 1, 2 };

module_param_cb(dpg_gamma, &dpg_uint_ops, &dpg_gamma, 0644);
__MODULE_PARM_TYPE(dpg_gamma, "uint");
MODULE_PARM_DESC(dpg_gamma, "Display gamma x 100, 100-300 (default 220: the panel's own; 240: 2.4 / BT.1886 on OLED)");
module_param_cb(dpg_white, &dpg_white_ops, NULL, 0644);
__MODULE_PARM_TYPE(dpg_white, "string");
MODULE_PARM_DESC(dpg_white, "White point: warm (default: the factory Warm 2, as Cinema / Expert), normal, cool (factory white balance), native, custom (after setting a gain)");
module_param_cb(dpg_gain_r, &dpg_gain_ops, (void *)&dpg_chan[0], 0644);
__MODULE_PARM_TYPE(dpg_gain_r, "uint");
MODULE_PARM_DESC(dpg_gain_r, "White point: red gain in use, per mille, at most 1000 (setting it makes dpg_white custom)");
module_param_cb(dpg_gain_g, &dpg_gain_ops, (void *)&dpg_chan[1], 0644);
__MODULE_PARM_TYPE(dpg_gain_g, "uint");
MODULE_PARM_DESC(dpg_gain_g, "White point: green gain in use, per mille, at most 1000 (setting it makes dpg_white custom)");
module_param_cb(dpg_gain_b, &dpg_gain_ops, (void *)&dpg_chan[2], 0644);
__MODULE_PARM_TYPE(dpg_gain_b, "uint");
MODULE_PARM_DESC(dpg_gain_b, "White point: blue gain in use, per mille, at most 1000 (setting it makes dpg_white custom)");
module_param_cb(dpg_custom, &dpg_bool_ops, &dpg_custom, 0644);
__MODULE_PARM_TYPE(dpg_custom, "bool");
MODULE_PARM_DESC(dpg_custom, "Use the LUT written to debugfs dpg_lut instead of dpg_gamma / dpg_white (set by writing one)");

/* The vendor's u8 gain (0xc0 = 1.0) in ppm: 0 → 0.5, 192 → 1.0, 255 → 1.164 */
static u32 dpg_factory_gain(u8 v)
{
	return v <= 192 ? 500000 + 500000 * v / 192 :
			  1000000 + 164000 * (v - 192) / 63;
}

/*
 * The factory white balance from the board NVM (stock's NVM_WB_DATA_T at
 * 0x582): cool, normal, warm, each R, G, B gain then R, G, B offset. Probe
 * time; -EPROBE_DEFER until the EEPROM is there. Without it: native white.
 */
int lg1314_dpg_init(struct lg1314_drm *lg)
{
	struct nvmem_cell *cell;
	size_t len;
	u8 *wb;
	int p, c;

	cell = devm_nvmem_cell_get(lg->dev, "white-balance");
	if (IS_ERR(cell)) {
		if (PTR_ERR(cell) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev_info(lg->dev, "no factory white balance (%pe): native white\n", cell);
		return 0;
	}
	wb = nvmem_cell_read(cell, &len);
	if (IS_ERR(wb)) {
		dev_warn(lg->dev, "factory white balance: %pe: native white\n", wb);
		return 0;
	}
	if (len != 18) {
		dev_warn(lg->dev, "factory white balance: %zu bytes: native white\n", len);
		goto out;
	}
	for (p = 0; p < 3; p++) {
		const u8 *pt = wb + p * 6;

		if (pt[0] < 0x40 || pt[1] < 0x40 || pt[2] < 0x40) {
			dev_warn(lg->dev, "factory white balance: %6ph implausible: native white\n", wb);
			goto out;
		}
		for (c = 0; c < 3; c++)
			lg->dpg.factory[p][c] = dpg_factory_gain(pt[c]);
		if (pt[3] != 0x40 || pt[4] != 0x40 || pt[5] != 0x40)
			dev_info(lg->dev, "factory white balance: %s offsets %3ph not applied\n",
				 dpg_white_names[p], pt + 3);
		dev_info(lg->dev, "factory white balance %s: R %u G %u B %u (ppm)\n",
			 dpg_white_names[p], lg->dpg.factory[p][0],
			 lg->dpg.factory[p][1], lg->dpg.factory[p][2]);
	}
	lg->dpg.factory_valid = true;
out:
	kfree(wb);
	return 0;
}

/*
 * Let param writes reach @lg's hardware, applying them: on every display
 * enable (after the OVI is up), so the LUT is written afresh.
 */
void lg1314_dpg_attach(struct lg1314_drm *lg)
{
	mutex_lock(&dpg_lock);
	dpg_dev = lg;
	lg->dpg.state = -1;	/* unknown: write */
	dpg_apply(lg);
	mutex_unlock(&dpg_lock);
}

void lg1314_dpg_detach(struct lg1314_drm *lg)
{
	mutex_lock(&dpg_lock);
	dpg_dev = NULL;
	mutex_unlock(&dpg_lock);
}

#ifdef CONFIG_DEBUG_FS
/*
 * dpg_lut: R, G, B × 1024 u16 little endian, 15 bit (6144 bytes). A write
 * that completes the 6144 bytes (one or several writes from offset 0) loads
 * the LUT and sets dpg_custom; a value above 32767 fails that write. Reading
 * gives the LUT in use (the generated one when not custom; identity while the
 * LUT is off).
 */
struct dpg_file {
	__le16	lut[3][LG1314_DPG_PTS];
	size_t	len;
};

static int dpg_lut_open(struct inode *inode, struct file *file)
{
	struct lg1314_drm *lg = inode->i_private;
	struct dpg_file *f = kzalloc(sizeof(*f), GFP_KERNEL);
	int c, i;

	if (!f)
		return -ENOMEM;
	mutex_lock(&dpg_lock);
	for (c = 0; c < 3; c++)
		for (i = 0; i < LG1314_DPG_PTS; i++)
			f->lut[c][i] = cpu_to_le16(lg->dpg.state == 1 ? lg->dpg.lut[c][i] :
				i * LG1314_DPG_MAX / (LG1314_DPG_PTS - 1));
	mutex_unlock(&dpg_lock);
	file->private_data = f;
	return 0;
}

static ssize_t dpg_lut_read(struct file *file, char __user *ubuf,
			    size_t count, loff_t *ppos)
{
	struct dpg_file *f = file->private_data;

	return simple_read_from_buffer(ubuf, count, ppos, f->lut, DPG_LUT_BYTES);
}

static ssize_t dpg_lut_write(struct file *file, const char __user *ubuf,
			     size_t count, loff_t *ppos)
{
	struct dpg_file *f = file->private_data;
	loff_t pos = *ppos;
	ssize_t n;
	int c, i;

	if (pos != f->len)	/* from offset 0, in order */
		return -EINVAL;
	n = simple_write_to_buffer(f->lut, DPG_LUT_BYTES, ppos, ubuf, count);
	if (n <= 0)
		return n;
	f->len = *ppos;
	if (f->len < DPG_LUT_BYTES)
		return n;

	for (c = 0; c < 3; c++)
		for (i = 0; i < LG1314_DPG_PTS; i++)
			if (le16_to_cpu(f->lut[c][i]) > LG1314_DPG_MAX)
				return -EINVAL;
	mutex_lock(&dpg_lock);
	for (c = 0; c < 3; c++)
		for (i = 0; i < LG1314_DPG_PTS; i++)
			dpg_custom_lut[c][i] = le16_to_cpu(f->lut[c][i]);
	dpg_custom_valid = true;
	WRITE_ONCE(dpg_custom, true);
	if (dpg_dev)
		dpg_apply(dpg_dev);
	mutex_unlock(&dpg_lock);
	return n;
}

static int dpg_lut_release(struct inode *inode, struct file *file)
{
	kfree(file->private_data);
	return 0;
}

static const struct file_operations dpg_lut_fops = {
	.owner = THIS_MODULE,
	.open = dpg_lut_open,
	.read = dpg_lut_read,
	.write = dpg_lut_write,
	.release = dpg_lut_release,
	.llseek = default_llseek,
};

void lg1314_dpg_debugfs_init(struct lg1314_drm *lg)
{
	debugfs_create_file("dpg_lut", 0600, lg->drm.debugfs_root, lg,
			    &dpg_lut_fops);
}
#else
void lg1314_dpg_debugfs_init(struct lg1314_drm *lg) { }
#endif
