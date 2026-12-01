/* SPDX-License-Identifier: GPL-2.0 */
#ifndef LG1314_VENC_RC_H
#define LG1314_VENC_RC_H

#include <linux/types.h>

#define VENC_RC_QP_NUM		52
#define VENC_RC_SLICE_P		0
#define VENC_RC_SLICE_I		2
#define VENC_RC_SLICE_I_ALT	7

/* a window of (qstep, bits per 128 MBs) samples, or (for errors) the last three */
struct venc_linreg {
	s32 a1, a2;		/* bits = a1 / qstep + a2 / qstep^2 */
	s32 qp_prev;
	s32 qs[10];
	s32 bits[10];
	s32 pos, len;
};

struct venc_rc {
	/* configuration */
	bool pic_rc, mb_rc, pic_skip, hrd;
	s32 mbs, mb_rows;
	s32 qp;			/* the QP without picture RC */
	s32 qp_hdr;		/* -1 at init: chosen from the bitrate */
	s32 qp_min, qp_max;
	s32 out_rate_num, out_rate_denom;	/* frame rate num / denom */
	s32 time_scale;		/* units per second of the time increments */
	s32 bit_rate, cpb_size;
	s32 gop_len;
	s32 intra_qp_delta;
	s32 fixed_intra_qp;	/* 0: none */
	s32 mb_qp_adjust[3];
	bool fast_adapt;		/* no QP step limit, I frames capped lower (CBR) */
	bool fast_adapt_boost;

	/* state */
	s32 coeff_cnt_max;
	s32 nonzero_cnt, src_prm, qp_sum;
	int slice_type_cur, slice_type_prev;
	bool frame_coded;
	s32 qp_hdr_prev, qp_target, qp_last;
	s32 initial_delay, cpb_removal_delay, cpb_removal_offset;
	s32 word_cnt_target[10];
	s32 cp_distance, checkpoints;
	s32 bit_per_pic;
	s32 pic_time_inc;
	s32 virtual_bit_pic, virtual_bit_cnt;
	s32 skip_frame_target, skipped_frames;
	s32 bucket_level, bucket_target;
	s32 gop_rem;
	s32 seconds, avg_rate;
	bool hrd_sei_enabled;
	s32 sei_delay, sei_offset;
	s32 time_count, sei_time_hi;
	struct venc_linreg linreg, r_error;
	struct venc_linreg intra_linreg, intra_error;
	s32 intra_qp_avg;
	s32 intra_qs[10], intra_ratio[10];
	s32 intra_ratio_pos, intra_ratio_len;
	s32 target_pic_size, frame_bits;
	s32 qp_sum_total, err_sum, err_pic_sum;
	s32 gop_qp_sum, gop_qp_div, gop_bits, gop_avg_bits;
	s32 frame_cnt;
	s32 intra_interval;
	s32 gop_frames_max, gop_frame;
};

int venc_rc_init(struct venc_rc *rc, bool new_stream);
void venc_rc_before_pic(struct venc_rc *rc, s32 time_inc, int slice);
void venc_rc_after_pic(struct venc_rc *rc, s32 nonzero_cnt, s32 bytes, s32 qp_sum);

#endif
