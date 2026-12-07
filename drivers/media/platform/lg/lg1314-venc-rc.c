// SPDX-License-Identifier: GPL-2.0
/*
 * Rate control for the LG1314 H1 encoder: picture-level QP from a linear
 * bits-vs-qstep model, a virtual buffer against the target bitrate and an
 * optional HRD buffer, as LG's encoder library does it.
 */

#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/string.h>

#include "lg1314-venc-rc.h"

static const s32 q_step[VENC_RC_QP_NUM] = {
	3, 3, 3, 4, 4, 5, 5, 6, 7, 7, 8, 9, 10, 11, 13, 14, 16, 18, 20, 23, 25, 28, 32, 36,
	40, 45, 51, 57, 64, 72, 80, 90, 101, 114, 128, 144, 160, 180, 203, 228, 256, 288,
	320, 360, 405, 456, 513, 577, 640, 720, 810, 896,
};

static bool is_intra(int slice)
{
	return slice == VENC_RC_SLICE_I || slice == VENC_RC_SLICE_I_ALT;
}

/* a * b / c without overflowing, saturating at +-INT_MAX */
static s32 calc(s32 a, s32 b, s32 c)
{
	u32 small, big, uc, q;
	int sign = 1, lead, shift = 0;

	if (!a || !b)
		return 0;
	if ((s32)((u32)a * (u32)b) / b == a && c)
		return (s32)((u32)a * (u32)b) / c;
	if (a < 0) {
		a = -a;
		sign = -sign;
	}
	if (b < 0) {
		b = -b;
		sign = -sign;
	}
	if (c < 0) {
		c = -c;
		sign = -sign;
	}
	if (!c)
		return sign * INT_MAX;
	uc = c;
	small = min_t(s32, a, b);
	big = max_t(s32, a, b);
	if (!(big & ~1u)) {
		lead = 30;
		big = 1;
	} else {
		lead = __builtin_clz(big) - 1;
	}
	if (uc < small) {
		do {
			shift++;
		} while (uc < small >> shift);
		if (lead < shift)
			return sign * INT_MAX;
	}
	q = (big << (lead - shift)) / uc;
	return (s32)((q * small) >> (lead - shift)) * sign;
}

/* rounded n / d, rounding away from zero like the library */
static s32 div_round(s32 n, s32 d)
{
	if (!d)
		return 0;
	return (n + ((n < 0 ? -1 : 1) * d) / 2) / d;
}

static s32 initial_qp(s32 bits, s32 pels)
{
	static const s32 thr[] = { 27, 44, 72, 119, 192, 314, 453, 653, INT_MAX };
	static const s32 qp[] = { 49, 45, 41, 37, 33, 29, 25, 21, 17 };
	s32 mbs, scale, v;
	int i;

	if (bits > 1000000)
		return 17;
	if (!(bits >> 5))
		return 51;
	mbs = pels >> 8;
	scale = (mbs * 3) / 4 + 350;
	v = ((mbs + 250) * (bits >> 5)) / scale;
	v = calc(v, 8000, mbs << 6);
	for (i = 0; thr[i] < v; i++)
		;
	return qp[i];
}

static s32 get_avg_bits(const struct venc_linreg *lr, int n)
{
	s32 sum = 0, pos = lr->pos;
	int len = lr->len, cnt;

	if (!len)
		return 0;
	if (n == -1 || n > len)
		n = len;
	cnt = n;
	while (n--) {
		if (!pos)
			pos = len;
		pos--;
		sum += lr->bits[pos];
		if (sum < 0)
			return cnt - n ? INT_MAX / (cnt - n) : 0;
	}
	return cnt ? (sum + cnt / 2) / cnt : 0;
}

/* the QP whose modelled bits land nearest the target */
static s32 new_pic_quant(const struct venc_linreg *lr, s32 target, bool clamp_step)
{
	s32 a1 = lr->a1, a2 = lr->a2, qp_prev = lr->qp_prev;
	s32 best_qp = qp_prev, prev_qp = 0, prev_diff = 0, diff_min = INT_MAX;
	int s1 = a1 < 0 ? -1 : 1, s2 = a2 < 0 ? -1 : 1;
	s32 qp = qp_prev, step, tmp, diff, d;

	if (!a1 && !a2)
		return qp_prev;
	do {
		step = q_step[qp];
		if (!step) {
			tmp = a2 + a1 - target;
		} else {
			s32 step2 = step * step;

			tmp = (a1 + step * s1 / 2) / step + (a2 + step2 * s2 / 2) / step2 - target;
		}
		diff = abs(tmp);
		if (diff_min <= diff)
			break;
		if (diff_min == INT_MAX) {
			prev_diff = diff;
			prev_qp = qp;
		} else {
			prev_diff = diff_min;
			prev_qp = best_qp;
		}
		diff_min = diff;
		best_qp = qp;
		if (tmp > 0) {
			if (qp > 50)
				break;
			qp++;
		} else {
			if (qp < 1)
				break;
			qp--;
		}
	} while ((u32)qp < VENC_RC_QP_NUM);

	d = abs(prev_diff - diff_min);
	tmp = abs(target);
	if (d <= tmp >> 4)
		best_qp = prev_qp;
	if (clamp_step) {
		d = best_qp - qp_prev;
		if (d >= 3)
			return d < 9 ? qp_prev + 2 : qp_prev + 4;
		if (d <= -3)
			return qp_prev - 2;
	}
	return best_qp;
}

/* least-squares fit of bits = a1 / qstep + a2 / qstep^2 over the window */
static void update_model(struct venc_linreg *lr)
{
	s32 n = lr->len, sx = 0, sy = 0, sxx, sxy = 0, a1, a2, sxsx;
	int i;

	if (n) {
		s32 acc = 0;

		for (i = n - 1; i >= 0; i--)
			sx += lr->qs[i];
		for (i = n - 1; i >= 0; i--) {
			acc += lr->qs[i] * lr->qs[i] * lr->bits[i];
			if (acc < 0) {
				acc = -1;
				break;
			}
		}
		sy = acc < 0 ? 0x3ffffff : (acc + 16 >= 0 ? acc + 16 : acc + 47) >> 5;
	}
	sxsx = sx * sx;

	for (i = n - 1; i >= 0; i--) {
		s32 q = lr->qs[i];
		u32 b = lr->bits[i], q3 = q * q * q, t;

		if ((s32)b < (s32)q3) {
			t = (s32)q3 + ((s32)q3 < 0 ? -16 : 16);
			sxy += (((s32)t + ((s32)t < 0 ? 31 : 0)) >> 5) * b;
		} else {
			t = (s32)b + ((s32)b < 0 ? -16 : 16);
			sxy += (((s32)t + ((s32)t < 0 ? 31 : 0)) >> 5) * q3;
		}
		if (sxy < 0) {
			sxy = INT_MAX;
			goto sat;
		}
	}
	sxy = (n && sxy >= INT_MAX / n) ? INT_MAX : n * sxy;
sat:
	if (sy) {
		s32 lim = INT_MAX / sy;

		sxy -= sx < lim ? sy * sx : INT_MAX;
	} else {
		sxy = 0;
	}

	sxx = 0;
	for (i = n - 1; i >= 0; i--)
		sxx += lr->qs[i] * lr->qs[i] * n;

	if (sxx - sxsx == 0) {
		a2 = lr->a1 ? clamp((lr->a1 * 2) / 3, -0x3a83a, 0x3a83a) : 0;
	} else {
		a2 = clamp(calc(sxy, 32, sxx - sxsx), -0x3a83a, 0x3a83a);
	}
	if (n) {
		a1 = div_round(sy * 32, n) - div_round(sx * a2, n);
		if (n > 0) {
			lr->a1 = a2;
			lr->a2 = a1;
		}
	}
}

static void update_rc_error(struct venc_linreg *e, s32 bits, s32 gop_len)
{
	e->len = 3;
	if (bits == INT_MAX) {
		e->bits[0] = 0;
		if (!gop_len) {
			e->bits[1] = 0;
			e->bits[2] = 0;
		} else {
			e->bits[2] = 0;
			e->bits[1] /= gop_len;
		}
		return;
	}
	e->bits[0] = bits - e->bits[2];
	if (bits > 0) {
		if (bits + e->bits[1] > e->bits[1])
			e->bits[1] += bits;
	} else if (bits && bits + e->bits[1] < e->bits[1]) {
		e->bits[1] += bits;
	}
	e->bits[2] = bits;
}

static s32 avg_rc_error(const struct venc_linreg *e)
{
	s32 a = e->bits[1], b = e->bits[2];

	if ((u32)(b + 0xffffffe) < 0x1ffffffd && (u32)(a + 0xffffffe) < 0x1ffffffd)
		return div_round((a + b * 2) * 2, 100);
	return calc(b, 4, 100) + calc(a, 2, 100);
}

static void linreg_reset(struct venc_linreg *lr, s32 qp)
{
	memset(lr, 0, sizeof(*lr));
	lr->qs[0] = 0x380;
	lr->qp_prev = qp;
}

/*
 * Beyond the library: with an HRD, keep frames from overfilling the encoder
 * side of the buffer (the decoder's underflowing), less an eighth for model error.
 */
static s32 hrd_room(const struct venc_rc *rc)
{
	return rc->cpb_size - rc->bucket_level - rc->cpb_size / 8;
}

/* the lowest QP from qp up whose modelled I frame fits */
static s32 hrd_intra_qp(const struct venc_rc *rc, s32 qp)
{
	const struct venc_linreg *lr = &rc->intra_linreg;
	s32 room = hrd_room(rc);

	if (!lr->a1 && !lr->a2)
		return qp;
	for (qp = max(qp, 0); qp < rc->qp_max; qp++) {
		s32 qs = q_step[qp], pred = lr->a1 / qs + lr->a2 / (qs * qs);

		if (calc(pred, rc->mbs, 128) <= room)
			break;
	}
	return qp;
}

int venc_rc_init(struct venc_rc *rc, bool new_stream)
{
	s32 qp;

	if (rc->qp_max >= VENC_RC_QP_NUM)
		return -EINVAL;
	if (rc->qp_hdr == -1) {
		qp = initial_qp(calc(rc->bit_rate, rc->out_rate_denom, rc->out_rate_num),
				rc->mbs << 8);
		rc->qp_hdr = clamp(qp, rc->qp_min, rc->qp_max);
	}
	if (rc->qp_hdr > rc->qp_max || rc->qp_hdr < rc->qp_min)
		return -EINVAL;

	rc->mb_qp_adjust[0] = clamp(rc->mb_qp_adjust[0], -8, 7);
	rc->mb_qp_adjust[1] = clamp(rc->mb_qp_adjust[1], -51, 51);
	rc->mb_qp_adjust[2] = clamp(rc->mb_qp_adjust[2], -51, 51);
	if (rc->hrd)
		rc->pic_rc = true;

	rc->frame_coded = true;
	rc->qp = rc->qp_hdr;
	rc->slice_type_cur = VENC_RC_SLICE_I;
	rc->slice_type_prev = VENC_RC_SLICE_P;
	rc->qp_hdr_prev = rc->qp_hdr;
	rc->coeff_cnt_max = rc->mbs * 384;
	rc->bit_per_pic = calc(rc->bit_rate, rc->out_rate_denom, rc->out_rate_num);
	rc->cp_distance = 0;
	rc->checkpoints = 0;
	if (!new_stream)
		return 0;

	rc->r_error.len = 3;
	rc->intra_error.len = 3;
	memset(rc->r_error.bits, 0, sizeof(rc->r_error.bits));
	memset(rc->intra_error.bits, 0, sizeof(rc->intra_error.bits));
	linreg_reset(&rc->linreg, rc->qp_hdr);
	linreg_reset(&rc->intra_linreg, rc->qp_hdr);
	rc->gop_rem = rc->gop_len;
	rc->intra_interval = rc->gop_len;
	rc->gop_frames_max = rc->gop_len;
	rc->gop_frame = rc->gop_len;
	rc->target_pic_size = 0;
	rc->frame_bits = 0;
	rc->gop_qp_sum = 0;
	rc->gop_qp_div = 0;
	rc->pic_time_inc = 0;
	rc->virtual_bit_pic = 0;
	rc->virtual_bit_cnt = 0;
	rc->hrd_sei_enabled = rc->hrd;
	if (rc->hrd) {
		s32 init = calc(rc->cpb_size, 60, 100);

		rc->initial_delay = calc(90000, rc->cpb_size, rc->bit_rate);
		rc->cpb_removal_delay = calc(90000, init, rc->bit_rate);
		rc->cpb_removal_offset = rc->initial_delay - rc->cpb_removal_delay;
		rc->bucket_level = rc->cpb_size - init;
		rc->bucket_target = rc->cpb_size - init;
		rc->sei_delay = rc->cpb_removal_delay;
		rc->sei_offset = rc->cpb_removal_offset;
	}
	return 0;
}

void venc_rc_before_pic(struct venc_rc *rc, s32 time_inc, int slice)
{
	s32 bit_rate = rc->bit_rate, vbc = rc->virtual_bit_cnt, surplus, bits, avg_intra = 0;
	s32 gop_left, frames_left, tmp, qp, qp_avg, gop_reset_left = 0;
	bool step_limit;
	int i;

	rc->slice_type_cur = slice;
	rc->frame_coded = true;

	rc->pic_time_inc += time_inc;
	if (rc->pic_time_inc >= rc->time_scale) {
		s32 n = rc->seconds, avg = 0;

		do {
			vbc -= bit_rate;
			n++;
			avg = n ? vbc / n : 0;
			rc->pic_time_inc -= rc->time_scale;
		} while (rc->pic_time_inc >= rc->time_scale);
		rc->bucket_target += vbc - rc->virtual_bit_cnt;
		rc->virtual_bit_cnt = vbc;
		rc->seconds = n;
		rc->avg_rate = avg + bit_rate;
	}
	tmp = calc(bit_rate, rc->pic_time_inc, rc->time_scale);
	rc->virtual_bit_pic = tmp;
	if (rc->hrd) {
		if (rc->bucket_target < tmp) {
			rc->bucket_level = 0;
			vbc += tmp - rc->bucket_target;
			rc->bucket_target = tmp;
			rc->virtual_bit_cnt = vbc;
		} else {
			rc->bucket_level = rc->bucket_target - tmp;
		}
	}
	vbc = clamp(vbc, -0x1fffffff, 0x1fffffff);
	rc->virtual_bit_cnt = vbc;
	surplus = clamp(tmp - vbc, -0x1fffffff, 0x1fffffff);
	memset(rc->word_cnt_target, 0, sizeof(rc->word_cnt_target));

	/* the GOP */
	if (!rc->gop_rem) {
		s32 len = rc->intra_interval;

		rc->gop_rem = len - 1;
		rc->r_error.bits[0] = 0;
		rc->r_error.len = 3;
		if (!len) {
			rc->r_error.bits[1] = 0;
			rc->r_error.bits[2] = 0;
			if (slice == rc->slice_type_prev) {
				gop_reset_left = -1;
			} else {
				rc->intra_error.len = 3;
				rc->intra_error.bits[2] = 0;
				rc->intra_error.bits[0] = 0;
				rc->intra_error.bits[1] = 0;
			}
		} else {
			rc->r_error.bits[1] /= len;
			rc->r_error.bits[2] = 0;
			if (slice != rc->slice_type_prev) {
				rc->intra_error.len = 3;
				rc->intra_error.bits[0] = 0;
				rc->intra_error.bits[2] = 0;
				rc->intra_error.bits[1] /= len;
			}
		}
	} else {
		rc->gop_rem--;
	}
	gop_left = gop_reset_left ? gop_reset_left : rc->gop_rem;
	tmp = rc->intra_interval;

	/* the extra an I frame costs over a P frame, spread over the GOP's P frames */
	if (!is_intra(slice) && rc->gop_frames_max >= 2) {
		s32 n = rc->intra_ratio_len, pos = rc->intra_ratio_pos, sum = 0, cnt;

		if (n) {
			cnt = min(n, 10);
			for (i = cnt; i--;) {
				if (!pos)
					pos = n;
				pos--;
				sum += rc->intra_ratio[pos];
				if (sum < 0) {
					sum = INT_MAX / (cnt - i);
					goto ratio;
				}
			}
			sum = (sum + cnt / 2) / cnt;
		}
ratio:
		avg_intra = ((rc->gop_frames_max * rc->bit_per_pic * sum) / 100 -
			     rc->bit_per_pic) / (rc->gop_frames_max - 1);
		if (avg_intra < 0)
			avg_intra = 0;
	}
	frames_left = tmp < 24 ? 3 : tmp >> 3;
	if (frames_left < gop_left)
		frames_left = gop_left;
	bits = surplus + (rc->gop_frames_max - rc->gop_frame) * avg_intra;
	tmp = div_round(bits, frames_left) + rc->bit_per_pic - avg_intra;
	rc->target_pic_size = max(tmp, (rc->mb_rows + 6) * 16);
	if (rc->hrd)
		rc->target_pic_size = min(rc->target_pic_size,
					  max(hrd_room(rc), (rc->mb_rows + 6) * 16));

	if (rc->pic_skip) {
		s32 third = rc->bit_per_pic / 3;

		if ((!rc->pic_rc || !rc->skip_frame_target) &&
		    rc->virtual_bit_pic - rc->virtual_bit_cnt < -third)
			rc->skip_frame_target++;
		if (third < rc->virtual_bit_pic - rc->virtual_bit_cnt && rc->skip_frame_target > 0)
			rc->skip_frame_target--;
		if (rc->skipped_frames < rc->skip_frame_target) {
			rc->skipped_frames++;
			rc->frame_coded = false;
		} else {
			rc->skipped_frames = 0;
		}
	}

	step_limit = !rc->fast_adapt;
	if (rc->pic_rc) {
		if (rc->hrd)
			step_limit = rc->frame_bits <= rc->cpb_size - rc->bucket_level && step_limit;

		if (!is_intra(slice)) {
			tmp = rc->target_pic_size - avg_rc_error(&rc->r_error);
			tmp = tmp < 0 ? 0 : min(tmp, rc->target_pic_size * 2);
			qp = new_pic_quant(&rc->linreg, calc(tmp, 128, rc->mbs), step_limit);
			if (rc->fast_adapt_boost && rc->fast_adapt)
				qp = min(qp + 9, 51);
			qp = clamp(qp, rc->qp_min, rc->qp_max);
			rc->qp_hdr = qp;
			rc->qp_hdr_prev = qp;
			goto coded;
		}

		/* an I frame: from the GOP's P frames' QP and the I frames' own model */
		{
			s32 lim = rc->fast_adapt ? 50 : 95, sum = rc->gop_qp_sum, div = rc->gop_qp_div;

			qp_avg = rc->qp_hdr_prev;
			if (sum && div)
				qp_avg = div_round(sum, div);
			if (div != -1)
				tmp = div_round(rc->gop_bits, div + 1);
			else
				tmp = rc->gop_bits;
			rc->gop_avg_bits = tmp;
			if (rc->gop_bits) {
				s32 ratio = calc(get_avg_bits(&rc->intra_linreg, 1), rc->mbs, 128);

				rc->intra_qp_avg = qp_avg;
				ratio = div_round(ratio * 100, rc->gop_bits);
				rc->intra_qs[rc->intra_ratio_pos] = q_step[qp_avg];
				rc->intra_ratio[rc->intra_ratio_pos] = min(ratio, lim);
				rc->intra_ratio_pos = rc->intra_ratio_pos + 1 > 9 ? 0 : rc->intra_ratio_pos + 1;
				if (rc->intra_ratio_len < 10)
					rc->intra_ratio_len++;
			}
			rc->gop_qp_sum = 0;
			rc->gop_qp_div = 0;
			rc->gop_bits = 0;
			qp = (rc->qp_hdr_prev + qp_avg + 1) / 2;
			rc->qp_hdr = qp;
			if (is_intra(rc->slice_type_prev)) {
				tmp = rc->target_pic_size - avg_rc_error(&rc->intra_error);
				tmp = tmp < 0 ? 0 : min(tmp, rc->target_pic_size * 2);
				qp = new_pic_quant(&rc->intra_linreg, calc(tmp, 128, rc->mbs),
						   step_limit);
			}
			qp = clamp(qp, rc->qp_min, rc->qp_max);
			rc->qp_hdr = qp;
			rc->qp_hdr_prev = qp;
		}
	} else {
		qp = clamp(rc->qp, rc->qp_min, rc->qp_max);
		rc->qp_hdr = qp;
		rc->qp_hdr_prev = qp;
		if (!is_intra(slice))
			goto coded;
	}

	/* an I frame's QP: fixed, or the P QP plus the intra delta */
	tmp = rc->fixed_intra_qp;
	if (!tmp) {
		tmp = rc->qp_hdr;
		if (!is_intra(rc->slice_type_prev))
			tmp += rc->intra_qp_delta;
	}
	if (rc->hrd)
		tmp = hrd_intra_qp(rc, tmp);
	qp = clamp(tmp, rc->qp_min, rc->qp_max);
	rc->qp_hdr = qp;
	if (rc->gop_frame > 1)
		rc->gop_frames_max = rc->gop_frame;
	rc->gop_frame = 1;
	goto done;

coded:
	rc->gop_frame++;
	rc->gop_qp_sum += qp;
	rc->gop_qp_div++;
	if (rc->gop_frames_max < rc->gop_frame)
		rc->gop_frames_max = rc->gop_frame;
done:
	rc->nonzero_cnt = 0;
	rc->qp_sum = 0;
	rc->slice_type_prev = slice;
	rc->qp_target = rc->qp_hdr;
	rc->qp_last = rc->qp_hdr;
	rc->time_count += time_inc;
	rc->sei_time_hi = 0;
}

void venc_rc_after_pic(struct venc_rc *rc, s32 nonzero_cnt, s32 bytes, s32 qp_sum)
{
	struct venc_linreg *lr;
	s32 bits = bytes * 8, err, tmp;

	rc->nonzero_cnt = nonzero_cnt;
	rc->qp_sum = qp_sum;
	rc->frame_bits = bits;
	rc->gop_bits += bits;
	rc->frame_cnt++;
	err = min(bits - rc->target_pic_size, rc->target_pic_size * 2);

	if (is_intra(rc->slice_type_cur)) {
		update_rc_error(&rc->intra_error, err, rc->intra_interval);
		lr = &rc->intra_linreg;
	} else {
		rc->src_prm = calc(bits, 256, nonzero_cnt ? nonzero_cnt : 1);
		update_rc_error(&rc->r_error, err, rc->intra_interval);
		lr = &rc->linreg;
	}

	tmp = calc(bits, 128, rc->mbs);
	lr->qp_prev = rc->qp_hdr_prev;
	lr->qs[lr->pos] = q_step[rc->qp_hdr_prev];
	lr->bits[lr->pos] = tmp;
	lr->pos = lr->pos + 1 > 9 ? 0 : lr->pos + 1;
	if (lr->len < 10)
		lr->len++;
	update_model(lr);

	rc->qp_sum_total += rc->qp_hdr;
	rc->virtual_bit_cnt += bits;
	rc->bucket_target += bits;
	rc->bucket_level += bits;
	rc->err_sum += abs(rc->virtual_bit_cnt - rc->virtual_bit_pic);
	rc->err_pic_sum += abs(bits - rc->target_pic_size);
	if (rc->hrd) {
		tmp = calc(90000, rc->cpb_size - rc->bucket_level, rc->bit_rate);
		rc->cpb_removal_delay = tmp;
		rc->sei_delay = tmp;
		rc->cpb_removal_offset = rc->initial_delay - tmp;
		rc->sei_offset = rc->cpb_removal_offset;
	}
}
