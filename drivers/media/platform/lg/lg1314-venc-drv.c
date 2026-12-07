// SPDX-License-Identifier: GPL-2.0
/*
 * LG1314 video encoder: a Verisilicon Hantro H1, as a stateful V4L2 mem2mem
 * H.264 encoder (baseline, main or high profile; I and P frames; fixed QP).
 *
 * The H1 writes each slice NAL unit, header included, after the SPS and PPS
 * this driver puts at the start of an IDR frame's buffer. Its slice headers
 * assume log2_max_frame_num = 16 and pic_order_cnt_type = 2, so the SPS says
 * so. With CABAC, I frames still use CAVLC (PPS 0) and P frames CABAC (PPS 1).
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "lg1314-venc-cabac.h"
#include "lg1314-venc-rc.h"

#define H1_ID				0x000
#define H1_INTERRUPT			0x004
#define  H1_INT_FRAME_RDY		BIT(2)
#define  H1_INT_DIS			BIT(1)
#define  H1_INT_IRQ			BIT(0)
#define H1_AXI_CTRL			0x008
#define  H1_AXI_OUTPUT_SWAP16		BIT(15)
#define  H1_AXI_INPUT_SWAP16		BIT(14)
#define  H1_AXI_BURST_LEN(x)		((x) << 8)
#define  H1_AXI_OUTPUT_SWAP32		BIT(3)
#define  H1_AXI_INPUT_SWAP32		BIT(2)
#define  H1_AXI_OUTPUT_SWAP8		BIT(1)
#define  H1_AXI_INPUT_SWAP8		BIT(0)
#define H1_DEVICE_CTRL			0x00c
#define  H1_DEV_OUTPUT_SWAPS		GENMASK(27, 22)	/* scaler and MV outputs: 8/16/32 */
#define H1_ADDR_OUTPUT_STREAM		0x014
#define H1_ADDR_OUTPUT_CTRL		0x018	/* NAL size table */
#define H1_ADDR_REF_LUMA		0x01c
#define H1_ADDR_REF_CHROMA		0x020
#define H1_ADDR_REC_LUMA		0x024
#define H1_ADDR_REC_CHROMA		0x028
#define H1_ADDR_IN_PLANE_0		0x02c
#define H1_ADDR_IN_PLANE_1		0x030
#define H1_ENC_CTRL			0x038
#define  H1_ENC_TIMEOUT_EN		BIT(31)
#define  H1_ENC_MV_WRITE		BIT(30)
#define  H1_ENC_NAL_MODE		BIT(29)
#define  H1_ENC_WIDTH(mbs)		((mbs) << 19)
#define  H1_ENC_HEIGHT(mbs)		((mbs) << 10)
#define  H1_ENC_REC_WRITE_DIS		BIT(6)		/* not a reference: no reconstruction */
#define  H1_ENC_PIC_INTRA		(1 << 3)
#define  H1_ENC_MODE_H264		(3 << 1)
#define  H1_ENC_EN			BIT(0)
#define H1_IN_IMG_CTRL			0x03c
#define  H1_IN_ROW_LEN(x)		((x) << 12)
#define  H1_IN_OVRFLR_D4(x)		((x) << 10)
#define  H1_IN_OVRFLB(x)		((x) << 6)
#define  H1_IN_FMT_NV12			(1 << 2)
#define H1_ENC_CTRL0			0x040
#define  H1_CTRL0_INIT_QP(x)		((x) << 26)
#define  H1_CTRL0_CHROMA_QP_OFFSET(x)	(((x) & 0x1f) << 13)
#define  H1_CTRL0_IDR_PICID(x)		((x) << 1)
#define H1_ENC_CTRL1			0x044
#define  H1_CTRL1_PPS_ID(x)		((x) << 24)
#define  H1_CTRL1_INTRA_PRED_MODE(x)	((x) << 16)
#define  H1_CTRL1_FRAME_NUM(x)		(x)
#define H1_ENC_CTRL2			0x048
#define  H1_CTRL2_DISABLE_QUARTER_PIXMV	BIT(22)
#define  H1_CTRL2_TRANS8X8		BIT(21)
#define  H1_CTRL2_CABAC_INIT_IDC(x)	((x) << 19)
#define  H1_CTRL2_CABAC			BIT(18)
#define  H1_CTRL2_INTER4X4_MODE		BIT(17)
#define  H1_CTRL2_INTRA16X16_MODE(x)	(x)
#define H1_ENC_CTRL3			0x04c
#define  H1_CTRL3_MUTIMV_EN		BIT(30)
#define  H1_CTRL3_MV_PENALTY_1_4P(x)	((x) << 20)
#define  H1_CTRL3_MV_PENALTY_4P(x)	((x) << 10)
#define  H1_CTRL3_MV_PENALTY_1P(x)	(x)
#define H1_ENC_CTRL4			0x050
#define H1_ENC_CTRL5			0x054
#define  H1_CTRL5_MACROBLOCK_PENALTY(x)	((x) << 24)
#define  H1_CTRL5_INTER_MODE(x)		(x)
#define H1_STR_HDR_REM_MSB		0x058
#define H1_STR_HDR_REM_LSB		0x05c
#define H1_STR_BUF_LIMIT		0x060	/* after a frame: bits written */
#define H1_MAD_CTRL			0x064
#define  H1_MAD_QP_SUM			GENMASK(20, 0)	/* after a frame, halved */
#define H1_QP_VAL			0x06c
#define H1_ADDR_REF2_LUMA		0x070	/* the second reference; the first when only one */
#define H1_ADDR_REF2_CHROMA		0x074
#define  H1_QP_LUM(x)			((x) << 26)
#define  H1_QP_MAX(x)			((x) << 20)
#define  H1_QP_MIN(x)			((x) << 14)
#define H1_H264_REFERENCE_IDX		0x084
#define H1_REG_090			0x090
#define  H1_090_PENALTY(x)		((x) << 24)
#define H1_RLC_CTRL			0x094
#define  H1_RLC_NONZERO			GENMASK(22, 0)	/* after a frame, quartered */
#define H1_STABILIZATION_OUTPUT		0x0a0
#define H1_ADDR_CABAC_TBL		0x0cc
#define H1_ADDR_MV_OUT			0x0d0
#define H1_INTRA_AREA_CTRL		0x0e0
#define H1_CIR_INTRA_CTRL		0x0e4
#define H1_FIRST_ROI_AREA		0x0f0
#define H1_SECOND_ROI_AREA		0x0f4
#define H1_MVC_CTRL			0x0f8
#define  H1_MVC_MV16X16_FAVOR(x)	((x) << 28)
#define H1_HW_CONFIG			0x0fc
#define  H1_CFG_MAX_WIDTH		GENMASK(11, 0)
#define H1_ADDR_MB_MAP			0x11c
#define H1_DMV_4P_1P_PENALTY(i)		(0x180 + (i) * 4)
#define H1_DMV_QPEL_PENALTY(i)		(0x200 + (i) * 4)
#define H1_REG_498			0x498
#define H1_REG_49C			0x49c
#define  H1_49C_QP_BELOW_45		BIT(16)

/* LG's wrapper around the H1: its interrupt goes out through here */
#define WRAP_INTR_I_EN			0x20
#define WRAP_INTR_I_CL			0x24
#define WRAP_INTR_E_EN			0x30
#define WRAP_INTR_E_CL			0x34
#define  WRAP_INTR_DE			BIT(1)
#define  WRAP_INTR_H1			BIT(2)
#define  WRAP_INTR_CL_ALL		(BIT(0) | BIT(1))

/* The H1's interrupt reaches the GIC through the video decoder's RC0 block. */
#define RC0_CPU_INTR_EN			0x0
#define RC0_CPU_INTR_ST			0x4
#define  RC0_INTR2_VENC			BIT(8)

#define VENC_MIN_W			96
#define VENC_MIN_H			64
#define VENC_NAL_TABLE_SIZE		SZ_4K
#define VENC_MV_BYTES_PER_MB		0x38
#define VENC_CABAC_STRIDE		0x1d0
#define VENC_CABAC_TABLE_SIZE		(VENC_QP_NUM * 2 * VENC_CABAC_STRIDE)
#define VENC_HDR_MAX			128
#define VENC_TIMEOUT_MS			1000
#define VENC_QP_NUM			52
#define VENC_CHROMA_QP_OFFSET		2

/* indexed by QP */
static const u16 h264_intra16_favor[VENC_QP_NUM] = {
	24, 24, 24, 26, 27, 30, 32, 35, 39, 43, 48, 53, 58,
	64, 71, 78, 85, 93, 102, 111, 121, 131, 142, 154, 167, 180,
	195, 211, 229, 248, 271, 296, 326, 361, 404, 457, 523, 607, 714,
	852, 1034, 1272, 1588, 2008, 2568, 3318, 4323, 5672, 7486, 9928, 13216, 17648,
};

static const u16 h264_prev_mode_favor[VENC_QP_NUM] = {
	7, 7, 8, 8, 9, 9, 10, 10, 11, 12, 12, 13, 14,
	15, 16, 17, 18, 19, 20, 21, 22, 24, 25, 27, 29, 30,
	32, 34, 36, 38, 41, 43, 46, 49, 51, 55, 58, 61, 65,
	69, 73, 78, 82, 87, 93, 98, 104, 110, 117, 124, 132, 140,
};

static const u16 h264_inter_favor[VENC_QP_NUM] = {
	4, 4, 5, 6, 6, 7, 8, 9, 10, 12, 13, 15, 17,
	19, 21, 24, 26, 30, 34, 38, 42, 48, 53, 60, 68, 76,
	85, 96, 107, 121, 136, 152, 171, 192, 215, 242, 272, 305, 342,
	384, 431, 484, 544, 610, 685, 769, 863, 969, 1088, 1221, 1370, 1538,
};

static const u16 h264_skip_sad_penalty[VENC_QP_NUM] = {
	255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 240, 224,
	208, 192, 176, 160, 144, 128, 112, 96, 80, 64, 60, 56, 52,
	48, 44, 40, 36, 32, 28, 24, 20, 18, 16, 16, 15, 15,
	14, 14, 13, 13, 12, 12, 11, 11, 10, 10, 9, 9, 8,
};

static const u16 h264_diff_mv_penalty4p[VENC_QP_NUM] = {
	2, 2, 2, 3, 3, 3, 4, 4, 5, 5, 6, 7, 8,
	9, 10, 11, 12, 14, 16, 17, 20, 22, 25, 28, 31, 35,
	39, 44, 49, 55, 62, 70, 78, 88, 98, 110, 124, 139, 156,
	175, 197, 221, 248, 278, 312, 351, 394, 442, 496, 557, 625, 701,
};

static const u16 h264_diff_mv_penalty[VENC_QP_NUM] = {
	2, 2, 3, 3, 3, 4, 4, 4, 5, 6, 6, 7, 8,
	9, 10, 11, 13, 14, 16, 18, 20, 23, 26, 29, 32, 36,
	40, 45, 51, 57, 64, 72, 81, 91, 102, 114, 128, 144, 161,
	181, 203, 228, 256, 287, 323, 362, 406, 456, 512, 575, 645, 724,
};

static const u8 h264_dmv_penalty[128] = {	/* 4 * sqrt(i * 4 * 6) */
	0,   19,   27,   33,   39,   43,   48,   51,   55,   58,
	61,   64,   67,   70,   73,   75,   78,   80,   83,   85,
	87,   89,   91,   93,   96,   97,   99,  101,  103,  105,
	107,  109,  110,  112,  114,  115,  117,  119,  120,  122,
	123,  125,  126,  128,  129,  131,  132,  134,  135,  137,
	138,  139,  141,  142,  144,  145,  146,  147,  149,  150,
	151,  153,  154,  155,  156,  157,  159,  160,  161,  162,
	163,  165,  166,  167,  168,  169,  170,  171,  173,  174,
	175,  176,  177,  178,  179,  180,  181,  182,  183,  184,
	185,  186,  187,  188,  189,  190,  192,  192,  193,  194,
	195,  196,  197,  198,  199,  200,  201,  202,  203,  204,
	205,  206,  207,  208,  209,  210,  211,  211,  212,  213,
	214,  215,  216,  217,  218,  219,  219,  220
};

struct venc_dev {
	struct device *dev;
	struct v4l2_device v4l2_dev;
	struct video_device vfd;
	struct v4l2_m2m_dev *m2m_dev;
	struct mutex lock;		/* the video device's ioctls */
	void __iomem *base;
	void __iomem *wrap;
	void __iomem *intr;		/* RC0 CPU interrupt enable/status */
	spinlock_t intr_lock;		/* RC0_CPU_INTR_EN, shared with the decoder block */
	u32 max_width;
	struct delayed_work watchdog;
};

struct venc_dma {
	void *cpu;
	dma_addr_t dma;
	size_t size;
};

struct venc_ctx {
	struct v4l2_fh fh;
	struct venc_dev *venc;
	struct v4l2_ctrl_handler hdl;
	struct v4l2_ctrl *gop_size, *qp_i, *qp_p, *profile, *level, *entropy;
	struct v4l2_ctrl *frame_rc, *rc_mode, *bitrate, *qp_min, *qp_max, *cpb_size;

	/* the OUTPUT (raw) format; the CAPTURE size follows from it */
	u32 width, height, stride;
	u32 src_fmt;			/* NV12 (one buffer) or NV12M (Y and C apart) */
	u32 luma_size, src_size, dst_size;
	struct v4l2_fract frame_interval;
	enum v4l2_colorspace colorspace;
	enum v4l2_xfer_func xfer_func;
	enum v4l2_ycbcr_encoding ycbcr_enc;
	enum v4l2_quantization quant;

	struct venc_dma rec[2];		/* reconstructed frames: one is the next reference */
	struct venc_dma nal_table;
	/* needed for every H.264 stream */
	struct venc_dma mv_out, cabac, mb_map;
	unsigned int rec_idx;
	unsigned int frame_in_gop;
	u32 frame_num;
	u32 idr_pic_id;
	bool force_key;
	u8 profile_idc;		/* of the stream being written */
	struct venc_rc rc;
	bool rc_started;	/* a frame has gone through the rate control */
	bool rc_dirty;		/* its controls changed */
	u32 hdr_bytes;		/* in the current frame */
	bool use_cabac;		/* P frames use CABAC, through PPS 1; I frames stay CAVLC */
};

static inline struct venc_ctx *fh_to_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct venc_ctx, fh);
}

static void h1_wr(struct venc_dev *venc, u32 reg, u32 val)
{
	writel_relaxed(val, venc->base + reg);
}

static u32 h1_rd(struct venc_dev *venc, u32 reg)
{
	return readl(venc->base + reg);
}

/* ---- H.264 parameter sets ---- */

struct bitwriter {
	u8 *buf;
	size_t size, pos;	/* bytes */
	u32 acc;
	int nbits;
	int zeros;		/* trailing zero bytes, for emulation prevention */
};

static void bw_byte(struct bitwriter *bw, u8 b)
{
	if (bw->zeros >= 2 && b <= 3) {
		if (bw->pos < bw->size)
			bw->buf[bw->pos++] = 3;
		bw->zeros = 0;
	}
	if (bw->pos < bw->size)
		bw->buf[bw->pos++] = b;
	bw->zeros = b ? 0 : bw->zeros + 1;
}

static void bw_bits(struct bitwriter *bw, u32 val, int n)
{
	while (n--) {
		bw->acc = bw->acc << 1 | (val >> n & 1);
		if (++bw->nbits == 8) {
			bw_byte(bw, bw->acc);
			bw->acc = 0;
			bw->nbits = 0;
		}
	}
}

static void bw_ue(struct bitwriter *bw, u32 val)
{
	int len = fls(val + 1);

	bw_bits(bw, 0, len - 1);
	bw_bits(bw, val + 1, len);
}

static void bw_se(struct bitwriter *bw, s32 val)
{
	bw_ue(bw, val > 0 ? 2 * val - 1 : -2 * val);
}

static void bw_nal_start(struct bitwriter *bw, u8 nal_header)
{
	static const u8 start[] = { 0, 0, 0, 1 };

	if (bw->pos + sizeof(start) <= bw->size)
		memcpy(bw->buf + bw->pos, start, sizeof(start));
	bw->pos += sizeof(start);
	bw->zeros = 0;
	bw_bits(bw, nal_header, 8);
}

static void bw_rbsp_trailing(struct bitwriter *bw)
{
	bw_bits(bw, 1, 1);
	if (bw->nbits)
		bw_bits(bw, 0, 8 - bw->nbits);
}

/* level_idc for each V4L2_MPEG_VIDEO_H264_LEVEL_* */
static const u8 venc_level_idc[] = {
	10, 9, 11, 12, 13, 20, 21, 22, 30, 31, 32, 40, 41, 42, 50, 51,
};

static u32 venc_level(struct venc_ctx *ctx)
{
	u32 min = venc_level_idc[ctx->level->val];
	static const struct { u32 level, frame_mbs, mbs_per_sec; } levels[] = {
		{ 30, 1620, 40500 }, { 31, 3600, 108000 }, { 32, 5120, 216000 },
		{ 40, 8192, 245760 }, { 42, 8704, 522240 },
	};
	u32 mbs = DIV_ROUND_UP(ctx->width, 16) * DIV_ROUND_UP(ctx->height, 16);
	u32 rate = mbs * DIV_ROUND_UP(ctx->frame_interval.denominator,
				      ctx->frame_interval.numerator);
	int i;

	/* at least 4.0 and the requested level */
	for (i = 0; i < ARRAY_SIZE(levels); i++)
		if (levels[i].level >= max(min, 40U) && mbs <= levels[i].frame_mbs &&
		    rate <= levels[i].mbs_per_sec)
			return levels[i].level;
	return max(min, 51U);
}

static int venc_hrd_scale(u32 x, int shift);

/* SPS and PPS, padded to the H1's 64-bit output alignment. Returns the length. */
static size_t venc_write_headers(struct venc_ctx *ctx, u8 *buf, size_t size)
{
	u32 mbw = DIV_ROUND_UP(ctx->width, 16), mbh = DIV_ROUND_UP(ctx->height, 16);
	u32 crop_r = (mbw * 16 - ctx->width) / 2, crop_b = (mbh * 16 - ctx->height) / 2;
	struct bitwriter bw = { .buf = buf, .size = size };
	bool full;
	int pps;

	bw_nal_start(&bw, 0x27);		/* nal_ref_idc 1, SPS */
	switch (v4l2_ctrl_g_ctrl(ctx->profile)) {
	case V4L2_MPEG_VIDEO_H264_PROFILE_HIGH:
		ctx->profile_idc = 100;
		break;
	case V4L2_MPEG_VIDEO_H264_PROFILE_MAIN:
		ctx->profile_idc = 77;
		break;
	default:
		ctx->profile_idc = 66;
	}
	ctx->use_cabac = ctx->profile_idc >= 77 &&
		     v4l2_ctrl_g_ctrl(ctx->entropy) == V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC;
	bw_bits(&bw, ctx->profile_idc, 8);
	/* constraint_set0..2: each cleared by the profiles above the one it names */
	bw_bits(&bw, ctx->profile_idc <= 66, 1);
	bw_bits(&bw, ctx->profile_idc <= 77, 1);
	bw_bits(&bw, ctx->profile_idc <= 88, 1);
	bw_bits(&bw, 0, 5);
	bw_bits(&bw, venc_level(ctx), 8);
	bw_ue(&bw, 0);				/* seq_parameter_set_id */
	if (ctx->profile_idc >= 100) {
		bw_ue(&bw, 1);			/* chroma_format_idc: 4:2:0 */
		bw_ue(&bw, 0);			/* bit_depth_luma_minus8 */
		bw_ue(&bw, 0);			/* bit_depth_chroma_minus8 */
		bw_bits(&bw, 0, 1);		/* qpprime_y_zero_transform_bypass */
		bw_bits(&bw, 0, 1);		/* seq_scaling_matrix_present */
	}
	bw_ue(&bw, 12);				/* log2_max_frame_num_minus4 */
	bw_ue(&bw, 2);				/* pic_order_cnt_type */
	bw_ue(&bw, 1);				/* max_num_ref_frames */
	bw_bits(&bw, 0, 1);			/* gaps_in_frame_num_value_allowed */
	bw_ue(&bw, mbw - 1);
	bw_ue(&bw, mbh - 1);
	bw_bits(&bw, 1, 1);			/* frame_mbs_only */
	bw_bits(&bw, 1, 1);			/* direct_8x8_inference */
	bw_bits(&bw, crop_r || crop_b, 1);
	if (crop_r || crop_b) {
		bw_ue(&bw, 0);
		bw_ue(&bw, crop_r);
		bw_ue(&bw, 0);
		bw_ue(&bw, crop_b);
	}
	bw_bits(&bw, 1, 1);			/* vui_parameters_present */
	bw_bits(&bw, 0, 1);			/* aspect_ratio_info_present */
	bw_bits(&bw, 0, 1);			/* overscan_info_present */
	full = ctx->quant == V4L2_QUANTIZATION_FULL_RANGE;
	bw_bits(&bw, full, 1);			/* video_signal_type_present */
	if (full) {
		bw_bits(&bw, 5, 3);		/* video_format: unspecified */
		bw_bits(&bw, 1, 1);		/* video_full_range */
		bw_bits(&bw, 0, 1);		/* colour_description_present */
	}
	bw_bits(&bw, 0, 1);			/* chroma_loc_info_present */
	bw_bits(&bw, 1, 1);			/* timing_info_present */
	bw_bits(&bw, ctx->frame_interval.numerator, 32);	/* num_units_in_tick */
	bw_bits(&bw, ctx->frame_interval.denominator * 2, 32);	/* time_scale */
	bw_bits(&bw, 1, 1);			/* fixed_frame_rate */
	bw_bits(&bw, ctx->rc.hrd, 1);		/* nal_hrd_parameters_present */
	if (ctx->rc.hrd) {
		u32 br = ctx->rc.bit_rate, cpb = ctx->rc.cpb_size, tick = ctx->frame_interval.numerator;
		int brs = venc_hrd_scale(br, 6), cps = venc_hrd_scale(cpb, 4), tol = 1;

		while (tick > 2 && (1u << tol) < tick)
			tol++;
		bw_ue(&bw, 0);			/* cpb_cnt_minus1 */
		bw_bits(&bw, brs + 1, 4);	/* bit_rate_scale */
		bw_bits(&bw, cps + 1, 4);	/* cpb_size_scale */
		bw_ue(&bw, (br >> (brs + 7)) - 1);
		bw_ue(&bw, (cpb >> (cps + 5)) - 1);
		bw_bits(&bw, 0, 1);		/* cbr_flag */
		bw_bits(&bw, 23, 5);		/* initial_cpb_removal_delay_length_minus1 */
		bw_bits(&bw, 23, 5);		/* cpb_removal_delay_length_minus1 */
		bw_bits(&bw, 23, 5);		/* dpb_output_delay_length_minus1 */
		bw_bits(&bw, tol, 5);		/* time_offset_length */
	}
	bw_bits(&bw, 0, 1);			/* vcl_hrd_parameters_present */
	if (ctx->rc.hrd)
		bw_bits(&bw, 0, 1);		/* low_delay_hrd */
	bw_bits(&bw, 0, 1);			/* pic_struct_present */
	bw_bits(&bw, 1, 1);			/* bitstream_restriction */
	bw_bits(&bw, 1, 1);			/* motion_vectors_over_pic_boundaries */
	bw_ue(&bw, 0);				/* max_bytes_per_pic_denom */
	bw_ue(&bw, 0);				/* max_bits_per_mb_denom */
	bw_ue(&bw, 9);				/* log2_max_mv_length_horizontal */
	bw_ue(&bw, 7);				/* log2_max_mv_length_vertical */
	bw_ue(&bw, 0);				/* max_num_reorder_frames */
	bw_ue(&bw, 1);				/* max_dec_frame_buffering */
	bw_rbsp_trailing(&bw);

	for (pps = 0; pps <= ctx->use_cabac; pps++) {
		bw_nal_start(&bw, 0x28);		/* nal_ref_idc 1, PPS */
		bw_ue(&bw, pps);			/* pic_parameter_set_id */
		bw_ue(&bw, 0);				/* seq_parameter_set_id */
		bw_bits(&bw, pps, 1);			/* entropy_coding_mode: CABAC in PPS 1 */
		bw_bits(&bw, 0, 1);			/* bottom_field_pic_order_in_frame_present */
		bw_ue(&bw, 0);				/* num_slice_groups_minus1 */
		bw_ue(&bw, 0);				/* num_ref_idx_l0_default_active_minus1 */
		bw_ue(&bw, 0);				/* num_ref_idx_l1_default_active_minus1 */
		bw_bits(&bw, 0, 1);			/* weighted_pred */
		bw_bits(&bw, 0, 2);			/* weighted_bipred_idc */
		bw_se(&bw, 0);				/* pic_init_qp_minus26 */
		bw_se(&bw, 0);				/* pic_init_qs_minus26 */
		bw_se(&bw, VENC_CHROMA_QP_OFFSET);	/* chroma_qp_index_offset */
		bw_bits(&bw, 1, 1);			/* deblocking_filter_control_present */
		bw_bits(&bw, 0, 1);			/* constrained_intra_pred */
		bw_bits(&bw, 0, 1);			/* redundant_pic_cnt_present */
		if (ctx->profile_idc >= 100) {
			bw_bits(&bw, 1, 1);		/* transform_8x8_mode */
			bw_bits(&bw, 0, 1);		/* pic_scaling_matrix_present */
			bw_se(&bw, VENC_CHROMA_QP_OFFSET);	/* second_chroma_qp_index_offset */
		}
		bw_rbsp_trailing(&bw);
	}

	/* trailing_zero_8bits up to the hardware's alignment */
	while (bw.pos % 8 && bw.pos < size)
		buf[bw.pos++] = 0;
	return bw.pos;
}

/* ---- rate control ---- */

/* the smallest scale with x >> (scale + shift) fitting 12 bits */
static int venc_hrd_scale(u32 x, int shift)
{
	int scale = 0;

	while (x >> (scale + shift) > 0xfff)
		scale++;
	return scale;
}

static void venc_rc_setup(struct venc_ctx *ctx, bool new_stream)
{
	struct venc_rc *rc = &ctx->rc;
	bool on = v4l2_ctrl_g_ctrl(ctx->frame_rc);
	s32 bitrate = v4l2_ctrl_g_ctrl(ctx->bitrate), cpb;

	rc->mbs = DIV_ROUND_UP(ctx->width, 16) * DIV_ROUND_UP(ctx->height, 16);
	rc->mb_rows = DIV_ROUND_UP(ctx->height, 16);
	rc->out_rate_num = ctx->frame_interval.denominator;
	rc->out_rate_denom = ctx->frame_interval.numerator;
	rc->time_scale = ctx->frame_interval.denominator;
	rc->gop_len = v4l2_ctrl_g_ctrl(ctx->gop_size);
	/* at most 6 bits per pixel per frame */
	bitrate = min_t(s64, bitrate, (s64)rc->mbs * 3 * 1024 * rc->out_rate_num /
			rc->out_rate_denom / 2);
	rc->intra_qp_delta = -3;
	rc->pic_rc = on;
	rc->hrd = on && v4l2_ctrl_g_ctrl(ctx->rc_mode) == V4L2_MPEG_VIDEO_BITRATE_MODE_CBR;
	rc->fast_adapt = rc->hrd;
	if (on) {
		rc->qp_min = v4l2_ctrl_g_ctrl(ctx->qp_min);
		rc->qp_max = max(v4l2_ctrl_g_ctrl(ctx->qp_max), rc->qp_min);
		if (new_stream || bitrate != rc->bit_rate)
			rc->qp_hdr = -1;
		rc->fixed_intra_qp = 0;
	} else {
		rc->qp_min = 0;
		rc->qp_max = 51;
		rc->qp_hdr = v4l2_ctrl_g_ctrl(ctx->qp_p);
		rc->fixed_intra_qp = v4l2_ctrl_g_ctrl(ctx->qp_i);
	}
	rc->qp = rc->qp_hdr;
	new_stream |= bitrate != rc->bit_rate;
	rc->bit_rate = bitrate;
	cpb = v4l2_ctrl_g_ctrl(ctx->cpb_size) * 8000;
	if (!cpb)
		cpb = bitrate / 4;
	cpb = max_t(s64, cpb, (s64)bitrate * rc->out_rate_denom / rc->out_rate_num);
	/* to what the SPS can express */
	cpb = cpb >> (venc_hrd_scale(cpb, 4) + 5) << (venc_hrd_scale(cpb, 4) + 5);
	rc->cpb_size = cpb;
	if (venc_rc_init(rc, new_stream)) {
		/* only an out-of-range QP fails: fall back to the middle */
		rc->qp_hdr = 26;
		venc_rc_init(rc, new_stream);
	}
	if (!on)
		rc->qp = rc->qp_hdr;
	ctx->rc_dirty = false;
}

/* ---- hardware ---- */

static void venc_set_params(struct venc_ctx *ctx, int qp, bool intra)
{
	struct venc_dev *venc = ctx->venc;
	int i;

	h1_wr(venc, H1_ENC_CTRL0, H1_CTRL0_INIT_QP(26) |
	      H1_CTRL0_CHROMA_QP_OFFSET(VENC_CHROMA_QP_OFFSET) |
	      H1_CTRL0_IDR_PICID(ctx->idr_pic_id));
	h1_wr(venc, H1_ENC_CTRL1, H1_CTRL1_PPS_ID(ctx->use_cabac && !intra) |
	      H1_CTRL1_INTRA_PRED_MODE(h264_prev_mode_favor[qp]) |
	      H1_CTRL1_FRAME_NUM(ctx->frame_num));
	/* 4x4 inter partitions are disallowed above level 3.0 */
	h1_wr(venc, H1_ENC_CTRL2, (ctx->profile_idc >= 100 ? H1_CTRL2_TRANS8X8 : 0) |
	      (ctx->use_cabac && !intra ? H1_CTRL2_CABAC : 0) | H1_CTRL2_CABAC_INIT_IDC(0) |
	      (venc_level(ctx) > 30 ? H1_CTRL2_INTER4X4_MODE : 0) |
	      H1_CTRL2_INTRA16X16_MODE(h264_intra16_favor[qp]));
	h1_wr(venc, H1_ENC_CTRL3, H1_CTRL3_MUTIMV_EN |
	      H1_CTRL3_MV_PENALTY_1P(max(1, (h264_diff_mv_penalty[qp] * 4 / 5 + 4) >> 3)) |
	      H1_CTRL3_MV_PENALTY_4P(max(1, (h264_diff_mv_penalty4p[qp] / 10 + 4) >> 3)) |
	      H1_CTRL3_MV_PENALTY_1_4P(h264_diff_mv_penalty[qp]));
	/* the skip penalty's field is 8 bits; the hardware gets the low byte of x10 */
	h1_wr(venc, H1_ENC_CTRL5,
	      H1_CTRL5_MACROBLOCK_PENALTY((h264_skip_sad_penalty[qp] * 10) & 0xff) |
	      H1_CTRL5_INTER_MODE(h264_inter_favor[qp]));
	h1_wr(venc, H1_ENC_CTRL4, 0);
	h1_wr(venc, H1_REG_090, H1_090_PENALTY(min(255, h264_diff_mv_penalty[qp] >> 1)));
	h1_wr(venc, H1_STR_HDR_REM_MSB, 0);
	h1_wr(venc, H1_STR_HDR_REM_LSB, 0);
	h1_wr(venc, H1_RLC_CTRL, 0);
	h1_wr(venc, H1_MAD_CTRL, 0);
	h1_wr(venc, H1_QP_VAL, H1_QP_LUM(qp) | H1_QP_MAX(ctx->rc.qp_max) |
	      H1_QP_MIN(ctx->rc.qp_min));
	h1_wr(venc, H1_FIRST_ROI_AREA, 0);
	h1_wr(venc, H1_SECOND_ROI_AREA, 0);
	h1_wr(venc, H1_STABILIZATION_OUTPUT, 0);
	h1_wr(venc, H1_CIR_INTRA_CTRL, 0);
	h1_wr(venc, H1_INTRA_AREA_CTRL, 0);
	h1_wr(venc, H1_MVC_CTRL, H1_MVC_MV16X16_FAVOR(10));
	h1_wr(venc, H1_H264_REFERENCE_IDX, 0);
	h1_wr(venc, H1_REG_498, 0x34);
	h1_wr(venc, H1_REG_49C, 8 | 1 << 4 | 0x18 << 8 | 1 << 13 |
	      (qp < 45 ? H1_49C_QP_BELOW_45 : 0));

	/* four per register, the first in the top byte */
	for (i = 0; i < 128; i += 4) {
		u32 p = 0, q = 0;
		int k;

		for (k = 0; k < 4; k++) {
			int n = i + k;

			p |= ((h264_dmv_penalty[n] + 1) / 2) << (8 * (3 - k));
			/* the exp-Golomb length of the signed MV difference n */
			q |= min(255, 2 * fls(n ? 2 * n : 1) - 1) << (8 * (3 - k));
		}
		h1_wr(venc, H1_DMV_4P_1P_PENALTY(i / 4), p);
		h1_wr(venc, H1_DMV_QPEL_PENALTY(i / 4), q);
	}
}

static void venc_device_run(void *priv)
{
	struct venc_ctx *ctx = priv;
	struct venc_dev *venc = ctx->venc;
	struct vb2_v4l2_buffer *src, *dst;
	u32 mbw = DIV_ROUND_UP(ctx->width, 16), mbh = DIV_ROUND_UP(ctx->height, 16);
	unsigned int ref = ctx->rec_idx ^ 1;
	dma_addr_t src_dma, src_c_dma, dst_dma;
	size_t hdr = 0;
	bool intra;
	int qp;

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);

	if (!ctx->rc_started || ctx->rc_dirty)
		venc_rc_setup(ctx, !ctx->rc_started);
	intra = ctx->frame_in_gop == 0 || ctx->force_key;
	if (intra) {
		u8 *va = vb2_plane_vaddr(&dst->vb2_buf, 0);

		if (!va) {
			v4l2_m2m_buf_done_and_job_finish(venc->m2m_dev, ctx->fh.m2m_ctx,
							 VB2_BUF_STATE_ERROR);
			return;
		}
		ctx->frame_in_gop = 0;
		ctx->frame_num = 0;
		ctx->force_key = false;
		hdr = venc_write_headers(ctx, va, VENC_HDR_MAX);
	}
	venc_rc_before_pic(&ctx->rc, ctx->rc_started ? ctx->frame_interval.numerator : 0,
			   intra ? VENC_RC_SLICE_I : VENC_RC_SLICE_P);
	ctx->rc_started = true;
	qp = ctx->rc.qp_hdr;
	ctx->hdr_bytes = hdr;

	src_dma = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	src_c_dma = ctx->src_fmt == V4L2_PIX_FMT_NV12M ?
		    vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 1) : src_dma + ctx->luma_size;
	dst_dma = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);

	h1_wr(venc, H1_ENC_CTRL, H1_ENC_MODE_H264);
	venc_set_params(ctx, qp, intra);

	h1_wr(venc, H1_IN_IMG_CTRL, H1_IN_ROW_LEN(ctx->stride) |
	      H1_IN_OVRFLR_D4((mbw * 16 - ctx->width) / 4) |
	      H1_IN_OVRFLB(mbh * 16 - ctx->height) | H1_IN_FMT_NV12);

	h1_wr(venc, H1_ADDR_OUTPUT_STREAM, dst_dma + hdr);
	/* in 8-byte units; after the frame it holds the bits written */
	h1_wr(venc, H1_STR_BUF_LIMIT, ((vb2_plane_size(&dst->vb2_buf, 0) - hdr) >> 3) & ~7);
	memset(ctx->nal_table.cpu, 0, ctx->nal_table.size);
	h1_wr(venc, H1_ADDR_OUTPUT_CTRL, ctx->nal_table.dma);
	h1_wr(venc, H1_ADDR_MV_OUT, ctx->mv_out.dma);
	h1_wr(venc, H1_ADDR_CABAC_TBL, ctx->cabac.dma);
	h1_wr(venc, H1_ADDR_MB_MAP, ctx->mb_map.dma);
	h1_wr(venc, H1_ADDR_REF_LUMA, ctx->rec[ref].dma);
	h1_wr(venc, H1_ADDR_REF_CHROMA, ctx->rec[ref].dma + mbw * mbh * 256);
	h1_wr(venc, H1_ADDR_REF2_LUMA, ctx->rec[ref].dma);
	h1_wr(venc, H1_ADDR_REF2_CHROMA, ctx->rec[ref].dma + mbw * mbh * 256);
	h1_wr(venc, H1_ADDR_REC_LUMA, ctx->rec[ctx->rec_idx].dma);
	h1_wr(venc, H1_ADDR_REC_CHROMA, ctx->rec[ctx->rec_idx].dma + mbw * mbh * 256);
	h1_wr(venc, H1_ADDR_IN_PLANE_0, src_dma);
	h1_wr(venc, H1_ADDR_IN_PLANE_1, src_c_dma);
	h1_wr(venc, H1_DEVICE_CTRL, H1_DEV_OUTPUT_SWAPS);
	h1_wr(venc, H1_AXI_CTRL, H1_AXI_OUTPUT_SWAP16 | H1_AXI_INPUT_SWAP16 |
	      H1_AXI_BURST_LEN(16) | H1_AXI_OUTPUT_SWAP32 | H1_AXI_INPUT_SWAP32 |
	      H1_AXI_OUTPUT_SWAP8 | H1_AXI_INPUT_SWAP8);

	dst->vb2_buf.planes[0].bytesused = hdr;	/* the IRQ adds the slices */
	if (intra)
		dst->flags |= V4L2_BUF_FLAG_KEYFRAME;
	else
		dst->flags &= ~V4L2_BUF_FLAG_KEYFRAME;

	schedule_delayed_work(&venc->watchdog, msecs_to_jiffies(VENC_TIMEOUT_MS));
	wmb();		/* everything set up before the start */
	writel(H1_ENC_TIMEOUT_EN | H1_ENC_MV_WRITE | H1_ENC_NAL_MODE | H1_ENC_WIDTH(mbw) |
	       H1_ENC_HEIGHT(mbh) | (intra ? H1_ENC_PIC_INTRA : 0) |
	       H1_ENC_MODE_H264 | H1_ENC_EN,
	       venc->base + H1_ENC_CTRL);
}

static void venc_job_done(struct venc_dev *venc, bool ok)
{
	struct venc_ctx *ctx = v4l2_m2m_get_curr_priv(venc->m2m_dev);
	struct vb2_v4l2_buffer *src, *dst;
	u32 bytes;

	if (!ctx)
		return;
	src = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (!src || !dst)
		goto finish;

	bytes = h1_rd(venc, H1_STR_BUF_LIMIT) / 8;
	vb2_set_plane_payload(&dst->vb2_buf, 0,
			      dst->vb2_buf.planes[0].bytesused + bytes);
	v4l2_m2m_buf_copy_metadata(src, dst, true);
	if (v4l2_m2m_is_last_draining_src_buf(ctx->fh.m2m_ctx, src)) {
		static const struct v4l2_event eos = { .type = V4L2_EVENT_EOS };

		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_event_queue_fh(&ctx->fh, &eos);
		v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
	}
	if (ok) {
		venc_rc_after_pic(&ctx->rc,
				  FIELD_GET(H1_RLC_NONZERO, h1_rd(venc, H1_RLC_CTRL)) << 2,
				  ctx->hdr_bytes + bytes,
				  FIELD_GET(H1_MAD_QP_SUM, h1_rd(venc, H1_MAD_CTRL)) << 1);
		ctx->rec_idx ^= 1;
		ctx->frame_num = (ctx->frame_num + 1) & 0xffff;
		if (dst->flags & V4L2_BUF_FLAG_KEYFRAME)
			ctx->idr_pic_id = (ctx->idr_pic_id + 1) & 0xf;
		if (++ctx->frame_in_gop >= v4l2_ctrl_g_ctrl(ctx->gop_size))
			ctx->frame_in_gop = 0;
	} else {
		/* the next frame starts afresh */
		ctx->frame_in_gop = 0;
	}
	v4l2_m2m_buf_done(src, ok ? VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR);
	v4l2_m2m_buf_done(dst, ok ? VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR);
finish:
	v4l2_m2m_job_finish(venc->m2m_dev, ctx->fh.m2m_ctx);
}

static irqreturn_t venc_irq(int irq, void *data)
{
	struct venc_dev *venc = data;
	u32 status;

	if (!(readl(venc->intr + RC0_CPU_INTR_ST) & RC0_INTR2_VENC))
		return IRQ_NONE;
	status = h1_rd(venc, H1_INTERRUPT);
	h1_wr(venc, H1_INTERRUPT, 0);
	h1_wr(venc, H1_AXI_CTRL, 0);
	writel(WRAP_INTR_CL_ALL, venc->wrap + WRAP_INTR_I_CL);
	writel(WRAP_INTR_CL_ALL, venc->wrap + WRAP_INTR_E_CL);
	if (!cancel_delayed_work(&venc->watchdog))
		return IRQ_HANDLED;	/* the watchdog has it */
	if (!(status & H1_INT_FRAME_RDY))
		dev_warn(venc->dev, "frame failed: status %#x\n", status);
	venc_job_done(venc, status & H1_INT_FRAME_RDY);
	return IRQ_HANDLED;
}

static void venc_watchdog(struct work_struct *work)
{
	struct venc_dev *venc = container_of(work, struct venc_dev, watchdog.work);

	u32 status = h1_rd(venc, H1_INTERRUPT);

	dev_err_ratelimited(venc->dev, "no interrupt: status %#x, RC0 %#x/%#x\n", status,
			    readl(venc->intr + RC0_CPU_INTR_EN), readl(venc->intr + RC0_CPU_INTR_ST));
	h1_wr(venc, H1_ENC_CTRL, 0);
	h1_wr(venc, H1_INTERRUPT, 0);
	h1_wr(venc, H1_AXI_CTRL, 0);
	venc_job_done(venc, status & H1_INT_FRAME_RDY);
}

static const struct v4l2_m2m_ops venc_m2m_ops = {
	.device_run = venc_device_run,
};

/* ---- formats ---- */

static void venc_update_sizes(struct venc_ctx *ctx)
{
	ctx->stride = ALIGN(ctx->width, 16);
	ctx->luma_size = ctx->stride * ctx->height;
	ctx->src_size = ctx->luma_size * 3 / 2;
	ctx->dst_size = ALIGN(ctx->src_size + VENC_HDR_MAX, SZ_4K);
}

static unsigned int venc_src_planes(u32 fmt)
{
	return fmt == V4L2_PIX_FMT_NV12M ? 2 : 1;
}

static int venc_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "lg1314-venc", sizeof(cap->driver));
	strscpy(cap->card, "LG1314 H1 encoder", sizeof(cap->card));
	return 0;
}

static int venc_enum_fmt_out(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	static const u32 fmts[] = { V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV12M };

	if (f->index >= ARRAY_SIZE(fmts))
		return -EINVAL;
	f->pixelformat = fmts[f->index];
	return 0;
}

static int venc_enum_fmt_cap(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_H264;
	f->flags = V4L2_FMT_FLAG_COMPRESSED;
	return 0;
}

static int venc_enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *fs)
{
	struct venc_ctx *ctx = fh_to_ctx(file_to_v4l2_fh(file));

	if (fs->index || (fs->pixel_format != V4L2_PIX_FMT_NV12 &&
			  fs->pixel_format != V4L2_PIX_FMT_NV12M &&
			  fs->pixel_format != V4L2_PIX_FMT_H264))
		return -EINVAL;
	fs->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fs->stepwise.min_width = VENC_MIN_W;
	fs->stepwise.max_width = ctx->venc->max_width;
	fs->stepwise.step_width = 4;
	fs->stepwise.min_height = VENC_MIN_H;
	fs->stepwise.max_height = ctx->venc->max_width;
	fs->stepwise.step_height = 2;
	return 0;
}

static void venc_fill_planes(struct v4l2_pix_format_mplane *pix, u32 fmt, u32 stride)
{
	u32 luma = stride * pix->height;

	pix->pixelformat = fmt;
	pix->num_planes = venc_src_planes(fmt);
	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	pix->plane_fmt[0].bytesperline = stride;
	if (pix->num_planes == 2) {
		pix->plane_fmt[0].sizeimage = luma;
		pix->plane_fmt[1].bytesperline = stride;
		pix->plane_fmt[1].sizeimage = luma / 2;
	} else {
		pix->plane_fmt[0].sizeimage = luma * 3 / 2;
	}
}

static void venc_fill_out(struct venc_ctx *ctx, struct v4l2_pix_format_mplane *pix)
{
	pix->width = ctx->width;
	pix->height = ctx->height;
	pix->field = V4L2_FIELD_NONE;
	venc_fill_planes(pix, ctx->src_fmt, ctx->stride);
	pix->colorspace = ctx->colorspace;
	pix->xfer_func = ctx->xfer_func;
	pix->ycbcr_enc = ctx->ycbcr_enc;
	pix->quantization = ctx->quant;
}

static int venc_g_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	venc_fill_out(fh_to_ctx(file_to_v4l2_fh(file)), &f->fmt.pix_mp);
	return 0;
}

static int venc_g_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct venc_ctx *ctx = fh_to_ctx(file_to_v4l2_fh(file));
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;

	venc_fill_out(ctx, pix);
	pix->pixelformat = V4L2_PIX_FMT_H264;
	pix->num_planes = 1;
	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	pix->plane_fmt[0].sizeimage = ctx->dst_size;
	return 0;
}

static int venc_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct venc_ctx *ctx = fh_to_ctx(file_to_v4l2_fh(file));
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;

	if (pix->pixelformat != V4L2_PIX_FMT_NV12M)
		pix->pixelformat = V4L2_PIX_FMT_NV12;
	pix->field = V4L2_FIELD_NONE;
	pix->width = clamp(ALIGN(pix->width, 4), VENC_MIN_W, ctx->venc->max_width);
	pix->height = clamp(ALIGN(pix->height, 2), VENC_MIN_H, ctx->venc->max_width);
	venc_fill_planes(pix, pix->pixelformat, ALIGN(pix->width, 16));
	return 0;
}

static int venc_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct venc_ctx *ctx = fh_to_ctx(file_to_v4l2_fh(file));
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	int ret;

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)) ||
	    vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)))
		return -EBUSY;
	ret = venc_try_fmt_out(file, priv, f);
	if (ret)
		return ret;
	ctx->src_fmt = pix->pixelformat;
	ctx->width = pix->width;
	ctx->height = pix->height;
	ctx->colorspace = pix->colorspace;
	ctx->xfer_func = pix->xfer_func;
	ctx->ycbcr_enc = pix->ycbcr_enc;
	ctx->quant = pix->quantization;
	venc_update_sizes(ctx);
	return 0;
}

static int venc_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct venc_ctx *ctx = fh_to_ctx(file_to_v4l2_fh(file));
	u32 size = f->fmt.pix_mp.plane_fmt[0].sizeimage;

	if (size > ctx->dst_size && !vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)))
		ctx->dst_size = ALIGN(size, SZ_4K);
	return venc_g_fmt_cap(file, priv, f);
}

static int venc_g_parm(struct file *file, void *priv, struct v4l2_streamparm *a)
{
	struct venc_ctx *ctx = fh_to_ctx(file_to_v4l2_fh(file));

	if (!V4L2_TYPE_IS_OUTPUT(a->type))
		return -EINVAL;
	a->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	a->parm.output.timeperframe = ctx->frame_interval;
	return 0;
}

static int venc_s_parm(struct file *file, void *priv, struct v4l2_streamparm *a)
{
	struct venc_ctx *ctx = fh_to_ctx(file_to_v4l2_fh(file));
	struct v4l2_fract *t = &a->parm.output.timeperframe;

	if (!V4L2_TYPE_IS_OUTPUT(a->type))
		return -EINVAL;
	if (t->numerator && t->denominator)
		ctx->frame_interval = *t;
	return venc_g_parm(file, priv, a);
}

static int venc_subscribe_event(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	return v4l2_ctrl_subscribe_event(fh, sub);
}

static const struct v4l2_ioctl_ops venc_ioctl_ops = {
	.vidioc_querycap		= venc_querycap,
	.vidioc_enum_fmt_vid_out	= venc_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap	= venc_enum_fmt_cap,
	.vidioc_enum_framesizes		= venc_enum_framesizes,
	.vidioc_g_fmt_vid_out_mplane	= venc_g_fmt_out,
	.vidioc_try_fmt_vid_out_mplane	= venc_try_fmt_out,
	.vidioc_s_fmt_vid_out_mplane	= venc_s_fmt_out,
	.vidioc_g_fmt_vid_cap_mplane	= venc_g_fmt_cap,
	.vidioc_try_fmt_vid_cap_mplane	= venc_g_fmt_cap,
	.vidioc_s_fmt_vid_cap_mplane	= venc_s_fmt_cap,
	.vidioc_g_parm			= venc_g_parm,
	.vidioc_s_parm			= venc_s_parm,

	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,
	.vidioc_encoder_cmd		= v4l2_m2m_ioctl_encoder_cmd,
	.vidioc_try_encoder_cmd		= v4l2_m2m_ioctl_try_encoder_cmd,

	.vidioc_subscribe_event		= venc_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

/* ---- queues ---- */

static void venc_free_internal(struct venc_ctx *ctx)
{
	struct device *dev = ctx->venc->dev;
	int i;

	for (i = 0; i < ARRAY_SIZE(ctx->rec); i++) {
		if (ctx->rec[i].cpu)
			dma_free_coherent(dev, ctx->rec[i].size, ctx->rec[i].cpu,
					  ctx->rec[i].dma);
		ctx->rec[i].cpu = NULL;
	}
	for (i = 0; i < 4; i++) {
		struct venc_dma *d = (struct venc_dma *[]){ &ctx->nal_table, &ctx->mv_out,
							     &ctx->cabac, &ctx->mb_map }[i];

		if (d->cpu)
			dma_free_coherent(dev, d->size, d->cpu, d->dma);
		d->cpu = NULL;
	}
}

static int venc_alloc(struct device *dev, struct venc_dma *d, size_t size)
{
	d->size = size;
	d->cpu = dma_alloc_coherent(dev, size, &d->dma, GFP_KERNEL);
	return d->cpu ? 0 : -ENOMEM;
}

/*
 * The H1's CABAC contexts, initialised for every QP: per QP, the I-slice
 * table then the cabac_init_idc one, each 8-byte group byte-reversed.
 */
static void venc_cabac_fill(u8 *buf, int init_idc)
{
	int qp, k, i;

	for (qp = 0; qp < VENC_QP_NUM; qp++) {
		for (k = 0; k < 2; k++) {
			const s8 (*mn)[2] = venc_cabac_init[k ? 1 + init_idc : 0];
			u8 *t = buf + (qp * 2 + k) * VENC_CABAC_STRIDE;

			for (i = 0; i < VENC_CABAC_CTXS; i++) {
				int pre = clamp(((mn[i][0] * qp) >> 4) + mn[i][1], 1, 126);

				t[i] = pre <= 63 ? (63 - pre) << 1 : (pre - 64) << 1 | 1;
			}
		}
	}
	for (i = 0; i < VENC_CABAC_TABLE_SIZE; i += 8)
		swab64s((u64 *)(buf + i));
}

static int venc_alloc_internal(struct venc_ctx *ctx)
{
	struct device *dev = ctx->venc->dev;
	size_t luma = ALIGN(ctx->width, 16) * ALIGN(ctx->height, 16);
	u32 mbs = luma / 256;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(ctx->rec); i++) {
		ret = venc_alloc(dev, &ctx->rec[i], luma * 3 / 2);
		if (ret)
			goto err;
	}
	ret = venc_alloc(dev, &ctx->nal_table, VENC_NAL_TABLE_SIZE);
	if (!ret)
		ret = venc_alloc(dev, &ctx->mv_out, mbs * VENC_MV_BYTES_PER_MB);
	if (!ret)
		ret = venc_alloc(dev, &ctx->cabac, VENC_CABAC_TABLE_SIZE);
	if (!ret)
		venc_cabac_fill(ctx->cabac.cpu, 0);
	if (!ret)
		ret = venc_alloc(dev, &ctx->mb_map, ((mbs * 4 + 0x3f) >> 6) << 3);
	if (!ret)
		return 0;
err:
	venc_free_internal(ctx);
	return ret;
}

static int venc_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			    unsigned int *nplanes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	struct venc_ctx *ctx = vb2_get_drv_priv(vq);
	unsigned int want[2], n = 1, i;

	if (!V4L2_TYPE_IS_OUTPUT(vq->type)) {
		want[0] = ctx->dst_size;
	} else if (ctx->src_fmt == V4L2_PIX_FMT_NV12M) {
		n = 2;
		want[0] = ctx->luma_size;
		want[1] = ctx->luma_size / 2;
	} else {
		want[0] = ctx->src_size;
	}
	if (*nplanes) {
		if (*nplanes != n)
			return -EINVAL;
		for (i = 0; i < n; i++)
			if (sizes[i] < want[i])
				return -EINVAL;
		return 0;
	}
	*nplanes = n;
	for (i = 0; i < n; i++)
		sizes[i] = want[i];
	return 0;
}

static int venc_buf_prepare(struct vb2_buffer *vb)
{
	struct venc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	if (!V4L2_TYPE_IS_OUTPUT(vb->type))
		return vb2_plane_size(vb, 0) < ctx->dst_size ? -EINVAL : 0;
	if (ctx->src_fmt == V4L2_PIX_FMT_NV12M) {
		if (vb2_plane_size(vb, 0) < ctx->luma_size ||
		    vb2_plane_size(vb, 1) < ctx->luma_size / 2)
			return -EINVAL;
		vb2_set_plane_payload(vb, 0, ctx->luma_size);
		vb2_set_plane_payload(vb, 1, ctx->luma_size / 2);
		return 0;
	}
	if (vb2_plane_size(vb, 0) < ctx->src_size)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, ctx->src_size);
	return 0;
}

static void venc_buf_queue(struct vb2_buffer *vb)
{
	struct venc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static int venc_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct venc_ctx *ctx = vb2_get_drv_priv(q);

	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, q);
	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		ctx->frame_in_gop = 0;
		ctx->rec_idx = 0;
		ctx->rc_started = false;
		return 0;
	}
	return venc_alloc_internal(ctx);
}

static void venc_stop_streaming(struct vb2_queue *q)
{
	struct venc_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		vbuf = V4L2_TYPE_IS_OUTPUT(q->type) ?
		       v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
		       v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}
	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, q);
	if (!V4L2_TYPE_IS_OUTPUT(q->type))
		venc_free_internal(ctx);
}

static const struct vb2_ops venc_qops = {
	.queue_setup		= venc_queue_setup,
	.buf_prepare		= venc_buf_prepare,
	.buf_queue		= venc_buf_queue,
	.start_streaming	= venc_start_streaming,
	.stop_streaming		= venc_stop_streaming,
};

static int venc_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct venc_ctx *ctx = priv;
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src->io_modes = VB2_MMAP | VB2_DMABUF;
	src->drv_priv = ctx;
	src->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src->ops = &venc_qops;
	src->mem_ops = &vb2_dma_contig_memops;
	src->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src->lock = &ctx->venc->lock;
	src->dev = ctx->venc->dev;
	ret = vb2_queue_init(src);
	if (ret)
		return ret;

	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst->io_modes = VB2_MMAP | VB2_DMABUF;
	dst->drv_priv = ctx;
	dst->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst->ops = &venc_qops;
	dst->mem_ops = &vb2_dma_contig_memops;
	dst->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst->lock = &ctx->venc->lock;
	dst->dev = ctx->venc->dev;
	return vb2_queue_init(dst);
}

/* ---- controls ---- */

static int venc_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct venc_ctx *ctx = container_of(ctrl->handler, struct venc_ctx, hdl);

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		ctx->force_key = true;
		break;
	case V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE:
	case V4L2_CID_MPEG_VIDEO_BITRATE_MODE:
	case V4L2_CID_MPEG_VIDEO_BITRATE:
	case V4L2_CID_MPEG_VIDEO_H264_MIN_QP:
	case V4L2_CID_MPEG_VIDEO_H264_MAX_QP:
	case V4L2_CID_MPEG_VIDEO_H264_CPB_SIZE:
	case V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP:
	case V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP:
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
		ctx->rc_dirty = true;
		break;
	}
	return 0;
}

static const struct v4l2_ctrl_ops venc_ctrl_ops = {
	.s_ctrl = venc_s_ctrl,
};

static int venc_init_ctrls(struct venc_ctx *ctx)
{
	struct v4l2_ctrl_handler *hdl = &ctx->hdl;

	v4l2_ctrl_handler_init(hdl, 14);
	ctx->gop_size = v4l2_ctrl_new_std(hdl, &venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_GOP_SIZE,
					  1, 65535, 1, 60);
	ctx->qp_i = v4l2_ctrl_new_std(hdl, &venc_ctrl_ops,
				      V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP, 0, 51, 1, 28);
	ctx->qp_p = v4l2_ctrl_new_std(hdl, &venc_ctrl_ops,
				      V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP, 0, 51, 1, 28);
	v4l2_ctrl_new_std(hdl, &venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0, 0, 0, 0);
	ctx->profile = v4l2_ctrl_new_std_menu(hdl, &venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_H264_PROFILE,
			V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
			~(BIT(V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE) |
			  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE) |
			  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_MAIN) |
			  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH)),
			V4L2_MPEG_VIDEO_H264_PROFILE_HIGH);
	ctx->level = v4l2_ctrl_new_std_menu(hdl, &venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_H264_LEVEL,
			V4L2_MPEG_VIDEO_H264_LEVEL_5_1, 0, V4L2_MPEG_VIDEO_H264_LEVEL_4_0);
	ctx->frame_rc = v4l2_ctrl_new_std(hdl, &venc_ctrl_ops,
					  V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 0, 1, 1, 1);
	ctx->rc_mode = v4l2_ctrl_new_std_menu(hdl, &venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
			V4L2_MPEG_VIDEO_BITRATE_MODE_CBR,
			~(BIT(V4L2_MPEG_VIDEO_BITRATE_MODE_VBR) | BIT(V4L2_MPEG_VIDEO_BITRATE_MODE_CBR)),
			V4L2_MPEG_VIDEO_BITRATE_MODE_VBR);
	ctx->bitrate = v4l2_ctrl_new_std(hdl, &venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_BITRATE,
					 10000, 60000000, 1, 10000000);
	ctx->qp_min = v4l2_ctrl_new_std(hdl, &venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_H264_MIN_QP,
					0, 51, 1, 10);
	ctx->qp_max = v4l2_ctrl_new_std(hdl, &venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_H264_MAX_QP,
					0, 51, 1, 51);
	/* kB; 0: a quarter of a second at the bitrate */
	ctx->cpb_size = v4l2_ctrl_new_std(hdl, &venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_H264_CPB_SIZE,
					  0, 0x3fffffff / 8000, 1, 0);
	ctx->entropy = v4l2_ctrl_new_std_menu(hdl, &venc_ctrl_ops,
			V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE,
			V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC, 0,
			V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC);
	v4l2_ctrl_new_std(hdl, &venc_ctrl_ops, V4L2_CID_MIN_BUFFERS_FOR_OUTPUT, 1, 1, 1, 1);
	if (hdl->error) {
		int ret = hdl->error;

		v4l2_ctrl_handler_free(hdl);
		return ret;
	}
	ctx->fh.ctrl_handler = hdl;
	return v4l2_ctrl_handler_setup(hdl);
}

/* ---- file ---- */

static int venc_open(struct file *file)
{
	struct venc_dev *venc = video_drvdata(file);
	struct venc_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->venc = venc;
	ctx->width = 1280;
	ctx->height = 720;
	ctx->src_fmt = V4L2_PIX_FMT_NV12;
	ctx->frame_interval = (struct v4l2_fract){ 1, 30 };
	ctx->colorspace = V4L2_COLORSPACE_REC709;
	venc_update_sizes(ctx);

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ret = venc_init_ctrls(ctx);
	if (ret)
		goto err_fh;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(venc->m2m_dev, ctx, venc_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_ctrls;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&ctx->hdl);
err_fh:
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int venc_release(struct file *file)
{
	struct venc_ctx *ctx = fh_to_ctx(file_to_v4l2_fh(file));
	struct venc_dev *venc = ctx->venc;

	mutex_lock(&venc->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&venc->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->hdl);
	venc_free_internal(ctx);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations venc_fops = {
	.owner		= THIS_MODULE,
	.open		= venc_open,
	.release	= venc_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

/* ---- probe ---- */

/* The wrapper gates the H1 interrupt onto the GIC. */
static void venc_intr_enable(struct venc_dev *venc, bool on)
{
	u32 i_en = readl(venc->wrap + WRAP_INTR_I_EN) & ~(WRAP_INTR_DE | WRAP_INTR_H1);
	u32 e_en = readl(venc->wrap + WRAP_INTR_E_EN) & ~WRAP_INTR_H1;
	unsigned long flags;
	u32 v;

	writel(i_en | (on ? WRAP_INTR_DE | WRAP_INTR_H1 : 0), venc->wrap + WRAP_INTR_I_EN);
	writel(e_en | (on ? WRAP_INTR_H1 : 0), venc->wrap + WRAP_INTR_E_EN);
	spin_lock_irqsave(&venc->intr_lock, flags);
	v = readl(venc->intr + RC0_CPU_INTR_EN);
	writel(on ? v | RC0_INTR2_VENC : v & ~RC0_INTR2_VENC, venc->intr + RC0_CPU_INTR_EN);
	spin_unlock_irqrestore(&venc->intr_lock, flags);
}

static void venc_release_rmem(void *dev)
{
	of_reserved_mem_device_release(dev);
}

static int venc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct venc_dev *venc;
	u32 id;
	int irq, ret;

	venc = devm_kzalloc(dev, sizeof(*venc), GFP_KERNEL);
	if (!venc)
		return -ENOMEM;
	venc->dev = dev;
	mutex_init(&venc->lock);
	spin_lock_init(&venc->intr_lock);
	INIT_DELAYED_WORK(&venc->watchdog, venc_watchdog);

	venc->base = devm_platform_ioremap_resource_byname(pdev, "h1");
	if (IS_ERR(venc->base))
		return PTR_ERR(venc->base);
	venc->wrap = devm_platform_ioremap_resource_byname(pdev, "wrapper");
	if (IS_ERR(venc->wrap))
		return PTR_ERR(venc->wrap);
	/* inside the video decoder's register block: not requested exclusively */
	{
		struct resource *r = platform_get_resource_byname(pdev, IORESOURCE_MEM, "intr");

		if (!r)
			return -EINVAL;
		venc->intr = devm_ioremap(dev, r->start, resource_size(r));
		if (!venc->intr)
			return -ENOMEM;
	}

	id = h1_rd(venc, H1_ID);
	if (id >> 16 != 0x4831)
		return dev_err_probe(dev, -ENODEV, "not an H1: id %#x\n", id);
	venc->max_width = FIELD_GET(H1_CFG_MAX_WIDTH, h1_rd(venc, H1_HW_CONFIG));
	if (!venc->max_width)
		venc->max_width = 1920;

	ret = of_reserved_mem_device_init(dev);
	if (ret)
		return dev_err_probe(dev, ret, "memory region\n");
	ret = devm_add_action_or_reset(dev, venc_release_rmem, dev);
	if (ret)
		return ret;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	h1_wr(venc, H1_ENC_CTRL, 0);
	h1_wr(venc, H1_INTERRUPT, 0);
	writel(WRAP_INTR_CL_ALL, venc->wrap + WRAP_INTR_I_CL);
	writel(WRAP_INTR_CL_ALL, venc->wrap + WRAP_INTR_E_CL);
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	ret = devm_request_irq(dev, irq, venc_irq, IRQF_SHARED, dev_name(dev), venc);
	if (ret)
		return ret;
	venc_intr_enable(venc, true);

	ret = v4l2_device_register(dev, &venc->v4l2_dev);
	if (ret)
		goto err_intr;
	venc->m2m_dev = v4l2_m2m_init(&venc_m2m_ops);
	if (IS_ERR(venc->m2m_dev)) {
		ret = PTR_ERR(venc->m2m_dev);
		goto err_v4l2;
	}

	venc->vfd = (struct video_device){
		.fops = &venc_fops,
		.ioctl_ops = &venc_ioctl_ops,
		.minor = -1,
		.release = video_device_release_empty,
		.lock = &venc->lock,
		.v4l2_dev = &venc->v4l2_dev,
		.vfl_dir = VFL_DIR_M2M,
		.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING,
	};
	strscpy(venc->vfd.name, "lg1314-venc", sizeof(venc->vfd.name));
	video_set_drvdata(&venc->vfd, venc);
	ret = video_register_device(&venc->vfd, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;

	platform_set_drvdata(pdev, venc);
	dev_info(dev, "H1 %#x, up to %u pixels wide, /dev/video%d\n", id, venc->max_width,
		 venc->vfd.num);
	return 0;

err_m2m:
	v4l2_m2m_release(venc->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&venc->v4l2_dev);
err_intr:
	venc_intr_enable(venc, false);
	return ret;
}

static void venc_remove(struct platform_device *pdev)
{
	struct venc_dev *venc = platform_get_drvdata(pdev);

	video_unregister_device(&venc->vfd);
	v4l2_m2m_release(venc->m2m_dev);
	v4l2_device_unregister(&venc->v4l2_dev);
	venc_intr_enable(venc, false);
	cancel_delayed_work_sync(&venc->watchdog);
}

static const struct of_device_id venc_of_match[] = {
	{ .compatible = "lge,lg1314-venc" },
	{ }
};
MODULE_DEVICE_TABLE(of, venc_of_match);

static struct platform_driver venc_driver = {
	.probe = venc_probe,
	.remove = venc_remove,
	.driver = {
		.name = "lg1314-venc",
		.of_match_table = venc_of_match,
	},
};
module_platform_driver(venc_driver);

MODULE_DESCRIPTION("LG1314 H.264 video encoder (Hantro H1)");
MODULE_LICENSE("GPL");
