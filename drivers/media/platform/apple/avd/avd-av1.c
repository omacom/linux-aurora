/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Apple AVD VPU codec driver
 *
 * Copyright The Asahi Linux Contributors
 * Copyright 2023 Eileen Yoon <eyn@gmx.com>
 *
 * Copyright (c) 2023, Collabora
 *	Benjamin Gaignard <benjamin.gaignard@collabora.com>
 *
 * Copyright (c) 2014 Rockchip Electronics Co., Ltd.
 *	Hertz Wong <hertz.wong@rock-chips.com>
 *	Herman Chen <herman.chen@rock-chips.com>
 *
 * Copyright (C) 2014 Google, Inc.
 *	Tomasz Figa <tfiga@chromium.org>
 */

#include <kunit/visibility.h>
#include <media/videobuf2-dma-contig.h>

#include "avd.h"
#include "avd-av1-entropymode.h"
#include "avd-inst.h"

/*
 * This comes from
 * verisilicon/rockchip_vpu981_hw_av1_dec.c
 *
 * These 3 values aren't defined enum v4l2_av1_segment_feature because
 * they are not part of the specification
 */
#define V4L2_AV1_SEG_LVL_ALT_LF_Y_H	2
#define V4L2_AV1_SEG_LVL_ALT_LF_U	3
#define V4L2_AV1_SEG_LVL_ALT_LF_V	4

#define DIV_LUT_BITS		8
#define DIV_LUT_PREC_BITS	14
#define WARPEDMODEL_PREC_BITS	16
#define WARP_PARAM_REDUCE_BITS	6

#define DIV_LUT_NUM	BIT(DIV_LUT_BITS)

#define AV1_DIV_ROUND_UP_POW2(value, n)			\
({							\
	typeof(n) _n  = (n);				\
	u64 _value = (value);				\
	(_value + (BIT_ULL(_n) >> 1)) >> _n;		\
})

#define AV1_DIV_ROUND_UP_POW2_SIGNED(value, n)				\
({									\
	typeof(n) _n_  = (n);						\
	s64 _value_ = (value);						\
	(((_value_) < 0) ? -(s64)AV1_DIV_ROUND_UP_POW2(-(u64)_value_, _n_) \
		: (s64)AV1_DIV_ROUND_UP_POW2((u64)_value_, _n_));	\
})

#define AV1_REF_SCALE_SHIFT	14
#define SUPERRES_SCALE_BITS	14
#define SUPERRES_EXTRA_BITS	8
#define SUPERRES_SCALE_MASK	((1 << 14) - 1)

#define AV1_CODEC_MODE_INTRABC(v)	FIELD_PREP(BIT(28), !!(v))

#define AV1_HDR_JNT_COMP(v)		FIELD_PREP(BIT(0), !!(v))
#define AV1_HDR_ORDER_HINT_BITS(v)	FIELD_PREP(GENMASK(3, 1), v)
#define AV1_HDR_ORDER_HINT(v)		FIELD_PREP(BIT(4), !!(v))
#define AV1_HDR_DUAL_FILTER(v)		FIELD_PREP(BIT(5), !!(v))
#define AV1_HDR_MASKED_COMPOUND(v)	FIELD_PREP(BIT(6), !!(v))
#define AV1_HDR_INTERINTRA_COMPOUND(v)	FIELD_PREP(BIT(7), !!(v))
#define AV1_HDR_INTRA_EDGE_FILTER(v)	FIELD_PREP(BIT(8), !!(v))
#define AV1_HDR_FILTER_INTRA(v)		FIELD_PREP(BIT(9), !!(v))
#define AV1_HDR_128X128_SUPERBLOCK(v)	FIELD_PREP(BIT(10), !!(v))
#define AV1_HDR_SCREEN_CONTENT_TOOLS(v)	FIELD_PREP(BIT(11), !!(v))

#define AV1_FLAGS_TX_MODE_LARGEST(v)		FIELD_PREP(BIT(0), !!(v))
#define AV1_FLAGS_TX_MODE_SELECT(v)		FIELD_PREP(BIT(1), !!(v))
#define AV1_FLAGS_TX_REDUCED_SET(v)		FIELD_PREP(BIT(2), !!(v))
#define AV1_FLAGS_ALLOW_WARPED_MOTION(v)	FIELD_PREP(BIT(3), !!(v))
#define AV1_FLAGS_SKIP_MODE(v)			FIELD_PREP(BIT(4), !!(v))
#define AV1_FLAGS_MOTION_IS_SWITCHABLE(v)	FIELD_PREP(BIT(5), !!(v))
#define AV1_FLAGS_INTRABC(v)			FIELD_PREP(BIT(6), !!(v))
#define AV1_FLAGS_INTEGER_MV(v)			FIELD_PREP(BIT(7), !!(v))
#define AV1_FLAGS_DISABLE_CDF_UPDATE(v)		FIELD_PREP(BIT(8), !!(v))
#define AV1_FLAGS_TX_MODE_ONLY_4X4(v)		FIELD_PREP(BIT(9), !!(v))
#define AV1_FLAGS_HIGH_PRECISION_MV(v)		FIELD_PREP(BIT(10), !!(v))
#define AV1_FLAGS_REF_FRAME_MVS(v)		FIELD_PREP(BIT(12), !!(v))
#define AV1_FLAGS_SEG_TEMPORAL_UPDATE(v)	FIELD_PREP(BIT(13), !!(v))
#define AV1_FLAGS_SEG_UPDATE_MAP(v)		FIELD_PREP(BIT(14), !!(v))
#define AV1_FLAGS_SEG_ENABLED(v)		FIELD_PREP(BIT(15), !!(v))
#define AV1_FLAGS_SEG_UPDATE_DATA(v)		FIELD_PREP(BIT(16), !!(v))
#define AV1_FLAGS_INTRA(v)			FIELD_PREP(BIT(31), !!(v))
#define AV1_FLAGS_SKIP_MODE1(v)			FIELD_PREP(GENMASK(19, 17), v)
#define AV1_FLAGS_SKIP_MODE0(v)			FIELD_PREP(GENMASK(22, 20), v)
#define AV1_FLAGS_ORDER_HINT(v)			FIELD_PREP(GENMASK(30, 23), v)

#define AV1_FLAGS_REFERENCE_SELECT(v)		FIELD_PREP(BIT(28), !!(v))
#define AV1_FLAGS_INTERPOLATION_FILTER(v)	FIELD_PREP(GENMASK(31, 29), v)

#define AV1_SIGN_BIAS(v, i)	(!!(v) << (i))
#define AV1_REF_SLOT(v, i)	(((v) & 7) << (7 + ((i) * 3)))

#define AV1_SEG_ALT_Q(v)	FIELD_PREP(GENMASK(8, 0), v)
#define AV1_SEG_ALT_Q_EN(v)	FIELD_PREP(BIT(9), !!(v))
#define AV1_SEG_REF_FRAME(v)	FIELD_PREP(GENMASK(12, 10), v)
#define AV1_SEG_REF_FRAME_EN(v)	FIELD_PREP(BIT(13), !!(v))
#define AV1_SEG_REF_SKIP_EN(v)	FIELD_PREP(BIT(14), !!(v))
#define AV1_SEG_REF_GMV_EN(v)	FIELD_PREP(BIT(15), !!(v))

#define AV1_SEG_LF_V(v)		FIELD_PREP(GENMASK(6, 0), v)
#define AV1_SEG_LF_V_EN(v)	FIELD_PREP(BIT(7), !!(v))
#define AV1_SEG_LF_U(v)		FIELD_PREP(GENMASK(14, 8), v)
#define AV1_SEG_LF_U_EN(v)	FIELD_PREP(BIT(15), !!(v))
#define AV1_SEG_LF_Y_H(v)	FIELD_PREP(GENMASK(22, 16), v)
#define AV1_SEG_LF_Y_H_EN(v)	FIELD_PREP(BIT(23), !!(v))
#define AV1_SEG_LF_Y_V(v)	FIELD_PREP(GENMASK(30, 24), v)
#define AV1_SEG_LF_Y_V_EN(v)	FIELD_PREP(BIT(31), !!(v))

#define AV1_SEG_UNK0(v)		FIELD_PREP(BIT(16), !!(v))

#define AV1_QP_U_AC(v)		FIELD_PREP(GENMASK(6, 0), v)
#define AV1_QP_U_DC(v)		FIELD_PREP(GENMASK(13, 7), v)
#define AV1_QP_Y_DC(v)		FIELD_PREP(GENMASK(20, 14), v)
#define AV1_QP_BASE_IDX(v)	FIELD_PREP(GENMASK(28, 21), v)
#define AV1_QP_DELTA_RES(v)	FIELD_PREP(GENMASK(30, 29), v)
#define AV1_QP_PRESENT(v)	FIELD_PREP(BIT(31), !!(v))
#define AV1_QP_V_DC(v)		FIELD_PREP(GENMASK(26, 20), v)
#define AV1_QP_V_AC(v)		FIELD_PREP(GENMASK(19, 13), v)
#define AV1_QP_QMATRIX(v)	FIELD_PREP(BIT(12), !!(v))
#define AV1_QP_QM_Y(v)		FIELD_PREP(GENMASK(11, 8), v)
#define AV1_QP_QM_U(v)		FIELD_PREP(GENMASK(7, 4), v)
#define AV1_QP_QM_V(v)		FIELD_PREP(GENMASK(3, 0), v)

#define AV1_GM_VALID(v)		FIELD_PREP(BIT(30), !!(v))
#define AV1_GM_TYPE(v)		FIELD_PREP(GENMASK(31, 30), v)
#define AV1_GM_PARAM0(v)	FIELD_PREP(GENMASK(29, 15), v)
#define AV1_GM_PARAM1(v)	FIELD_PREP(GENMASK(14, 0), v)

#define AV1_GM_PARAM_SHEAR0(v)	FIELD_PREP(GENMASK(15, 0), v)
#define AV1_GM_PARAM_SHEAR1(v)	FIELD_PREP(GENMASK(31, 16), v)

#define AV1_ORDER_HINT0(v)	FIELD_PREP(GENMASK(7, 0), v)
#define AV1_ORDER_HINT1(v)	FIELD_PREP(GENMASK(15, 8), v)
#define AV1_ORDER_HINT2(v)	FIELD_PREP(GENMASK(23, 16), v)
#define AV1_ORDER_HINT3(v)	FIELD_PREP(GENMASK(31, 24), v)
#define AV1_ORDER_HINT_REF(v)	FIELD_PREP(GENMASK(31, 29), v)

#define AV1_LF_DELTA_ENABLED(v)	FIELD_PREP(BIT(27), !!(v))
#define AV1_LF_DELTA_MULTI(v)	FIELD_PREP(BIT(28), !!(v))
#define AV1_LF_DELTA_PRESENT(v)	FIELD_PREP(BIT(31), !!(v))
#define AV1_LF_DELTA_RES(v)	FIELD_PREP(GENMASK(30, 29), v)
#define AV1_LF_LV3(v)		FIELD_PREP(GENMASK(5, 0), v)
#define AV1_LF_LV2(v)		FIELD_PREP(GENMASK(11, 6), v)
#define AV1_LF_LV1(v)		FIELD_PREP(GENMASK(17, 12), v)
#define AV1_LF_LV0(v)		FIELD_PREP(GENMASK(23, 18), v)

#define AV1_LF_SHARPNESS(v)	FIELD_PREP(GENMASK(31, 28), v)
#define AV1_LF_REF0(v)		FIELD_PREP(GENMASK(27, 21), v)
#define AV1_LF_REF1(v)		FIELD_PREP(GENMASK(20, 14), v)
#define AV1_LF_REF2(v)		FIELD_PREP(GENMASK(13, 7), v)
#define AV1_LF_REF3(v)		FIELD_PREP(GENMASK(6, 0), v)

#define AV1_LF_MODE0(v)		FIELD_PREP(GENMASK(13, 7), v)
#define AV1_LF_MODE1(v)		FIELD_PREP(GENMASK(6, 0), v)

#define AV1_CDEF_EN(v)		FIELD_PREP(BIT(28), !!(v))
#define AV1_CDEF_BITS(v)	FIELD_PREP(GENMASK(25, 24), v)
#define AV1_CDEF_DAMPING(v)	FIELD_PREP(GENMASK(27, 26), v)

#define AV1_CDEF_Y_PRI(v)	FIELD_PREP(GENMASK(11, 8), v)
#define AV1_CDEF_Y_SEC(v)	FIELD_PREP(GENMASK(7, 6), v)
#define AV1_CDEF_UV_PRI(v)	FIELD_PREP(GENMASK(5, 2), v)
#define AV1_CDEF_UV_SEC(v)	FIELD_PREP(GENMASK(1, 0), v)

#define AV1_CDEF_LO(v)	FIELD_PREP(GENMASK(11, 0), v)
#define AV1_CDEF_HI(v)	FIELD_PREP(GENMASK(23, 12), v)

#define AV1_LR_TYPE0(v)	FIELD_PREP(GENMASK(11, 10), v)
#define AV1_LR_TYPE1(v)	FIELD_PREP(GENMASK(9, 8), v)
#define AV1_LR_TYPE2(v)	FIELD_PREP(GENMASK(7, 6), v)

#define AV1_LR_UNIT2(v)	FIELD_PREP(GENMASK(1, 0), v)
#define AV1_LR_UNIT1(v)	FIELD_PREP(GENMASK(3, 2), v)
#define AV1_LR_UNIT0(v)	FIELD_PREP(GENMASK(5, 4), v)

#define AV1_REF_ORDER_HINT(v)	FIELD_PREP(GENMASK(23, 0), v)
#define AV1_REF_SCALE_X(v)	FIELD_PREP(GENMASK(31, 16), v)
#define AV1_REF_SCALE_Y(v)	FIELD_PREP(GENMASK(15, 0), v)

#define AV1_SUPERRES_USE(v)	FIELD_PREP(BIT(31), !!(v))
#define AV1_SUPERRES_DENOM(v)	FIELD_PREP(GENMASK(30, 28), v)
/* im gonna asume 16 like the others */
#define AV1_SUPERRES_UPSCALE(v)	FIELD_PREP(GENMASK(16, 0), v)

#define AV1_UPSCALE_STEPX(v)	FIELD_PREP(GENMASK(13, 0), v)
#define AV1_UPSCALE_UPSCX(v)	FIELD_PREP(GENMASK(31, 14), v)

#define AVD_CDFS_SIZE	sizeof(struct avd_av1_cdfs)

/* Imported planes can have an unaligned length; AVD aligns the tail address. */
#define AVD_AV1_COLOR_OFFSET(dst, cl) \
	(ALIGN_DOWN((dst), AVD_ALIGN) - ALIGN(cl, AVD_ALIGN))

#define AV1_PRIMARY_REF_NONE	7

struct avd_av1_run {
	struct avd_run base;

	struct {
		dma_addr_t probs_out;
		dma_addr_t color;
		dma_addr_t seg;
		dma_addr_t prev_seg;
	} addresses;

	const struct v4l2_ctrl_av1_sequence *seq;
	const struct v4l2_ctrl_av1_frame *frame;
	/* Private copy of the tile-group control, freed by avd_av1_run(). */
	struct v4l2_ctrl_av1_tile_group_entry *tile_group;
	unsigned int tile_group_entries;
	/* The tile grid tile_group was checked against */
	unsigned int tile_rows;
	unsigned int tile_cols;
	const struct v4l2_ctrl_av1_film_grain *grain;
};

struct avd_av1_ctx {
	struct avd_av1_stream *stream;
	/* PP kicks for the frame: one per tile, up to V4L2_AV1_MAX_TILE_COUNT */
	u32 submit_num;
	struct {
		struct avd_buf inst;
		struct avd_buf pipe_state;
		struct avd_buf probs;
		struct avd_buf probs_out;
		struct avd_buf no_prev_seg;
		struct avd_buf saved_seg;
		struct avd_buf prev_seg;
		struct avd_buf above_info;
		struct avd_buf rf_above_info;
		struct avd_buf az_above;
		struct avd_buf ip_above;
		struct avd_buf lf_above;
		struct avd_buf lf_above_info;
		struct avd_buf lf_left;
		struct avd_buf lf_left_info;
		struct avd_buf sr_left;
		struct avd_buf rf_left;
		struct avd_buf rf_left_info;
		struct avd_buf mv_above_info;
	} bufs;
};

#define AVD_AV1_BANKS AVD_MAX_FRAMES
/* Three motion field sources and the previous segmentation map */
#define AVD_AV1_TAIL_REFS 4

struct avd_av1_bank {
	struct avd_av1_ctx codec;
	bool busy;
	bool prepared;
	bool vp_done;
	struct avd_decoded_buffer *dst;
	/* References whose CAPTURE tail the picture reads, see avd_av1_tail_busy() */
	struct avd_decoded_buffer *tail_refs[AVD_AV1_TAIL_REFS];
	unsigned int num_tail_refs;
	u64 timestamp;
	u32 flags;
	u32 width;
	u32 height;
	u8 seg_flags;
};

struct avd_av1_stream {
	unsigned int nbanks;
	struct avd_av1_bank bank[AVD_AV1_BANKS];
	struct avd_av1_bank *b;

	/* What the run being built took from the controls, see avd_ctrl_copy(). */
	struct {
		struct v4l2_ctrl_av1_sequence seq;
		struct v4l2_ctrl_av1_frame frame;
		struct v4l2_ctrl_av1_film_grain grain;
	} params;

	/* Reusable per-context copy of the tile-group control array. */
	struct v4l2_ctrl_av1_tile_group_entry *tile_group;
	unsigned int tile_group_cap;
};

/*
 * Timestamp of the reference a ref_frame_idx entry names. The entries are
 * -1 on frames that use no references (FFmpeg fills key frames that way);
 * indexing reference_frame_ts with them read out of bounds. Return a
 * timestamp no buffer has, so the lookup takes the missing-reference path.
 */
static u64 avd_av1_ref_ts(const struct v4l2_ctrl_av1_frame *frame, int idx)
{
	if (idx < 0 || idx >= V4L2_AV1_TOTAL_REFS_PER_FRAME)
		return U64_MAX;
	return frame->reference_frame_ts[idx];
}

static bool avd_av1_default_cdf(const struct v4l2_ctrl_av1_frame *frame)
{
	return frame->primary_ref_frame == AV1_PRIMARY_REF_NONE ||
	       frame->frame_type == V4L2_AV1_KEY_FRAME ||
	       frame->frame_type == V4L2_AV1_INTRA_ONLY_FRAME ||
	       (frame->flags & V4L2_AV1_FRAME_FLAG_ERROR_RESILIENT_MODE);
}

static bool avd_av1_writes_seg(u8 flags)
{
	return (flags & V4L2_AV1_SEGMENTATION_FLAG_ENABLED) &&
	       (flags & V4L2_AV1_SEGMENTATION_FLAG_UPDATE_MAP);
}

/*
 * Queued CDF output is private coherent VP storage, published by the tagged
 * VP callback after the queue's dma_rmb(). The motion field is written by VP,
 * so a named reference only needs its VP_DONE before another picture reads it;
 * CAPTURE segmentation maps retain their PP boundary. Slot timestamps, not
 * refresh order, select inputs.
 */
static bool avd_av1_depends(const struct v4l2_ctrl_av1_frame *frame,
			   const struct avd_av1_bank *bank)
{
	/* Preserve same-VP ordering for named references when engines differ. */
	for (unsigned int i = 0; i < V4L2_AV1_REFS_PER_FRAME; i++) {
		if (avd_av1_ref_ts(frame, frame->ref_frame_idx[i]) != bank->timestamp)
			continue;
		/* Pairs with the release of vp_done in avd_av1_vp_done(). */
		if (!smp_load_acquire(&bank->vp_done))
			return true;
	}

	if (frame->primary_ref_frame >= AV1_PRIMARY_REF_NONE ||
	    avd_av1_ref_ts(frame, frame->ref_frame_idx[frame->primary_ref_frame]) !=
			bank->timestamp)
		return false;
	return (frame->segmentation.flags & V4L2_AV1_SEGMENTATION_FLAG_ENABLED) &&
	       avd_av1_writes_seg(bank->seg_flags) &&
	       DIV_ROUND_UP(bank->width + 1, 8) ==
		       DIV_ROUND_UP(frame->frame_width_minus_1 + 1, 8) &&
	       DIV_ROUND_UP(bank->height + 1, 8) ==
		       DIV_ROUND_UP(frame->frame_height_minus_1 + 1, 8);
}

/*
 * A client may queue a CAPTURE buffer as the destination of a new picture
 * while earlier pictures still read it as a reference. The firmware starts PP
 * in submission order on its single PP engine, so the new picture's PP writes
 * the pixels only after every earlier PP has read them. The motion field in
 * the CAPTURE tail and the buffer's saved segmentation map have no such order:
 * prepare fills the segmentation map from the host, and VP may write both
 * while earlier pictures are still in PP. Hold the new picture while a busy
 * bank reads them.
 */
static bool avd_av1_tail_busy(const struct avd_av1_stream *av1_ctx,
			      const struct avd_decoded_buffer *dst)
{
	/* Two CAPTURE indices may share one DMA-BUF, and so one motion field. */
	const struct dma_buf *dbuf = dst->base.vb.vb2_buf.planes[0].dbuf;

	for (unsigned int i = 0; i < av1_ctx->nbanks; i++) {
		const struct avd_av1_bank *bank = &av1_ctx->bank[i];

		if (!READ_ONCE(bank->busy))
			continue;
		for (unsigned int j = 0; j < bank->num_tail_refs; j++) {
			const struct avd_decoded_buffer *ref = bank->tail_refs[j];

			if (ref == dst ||
			    (dbuf && ref->base.vb.vb2_buf.planes[0].dbuf == dbuf))
				return true;
		}
	}
	return false;
}

/* Record a reference whose CAPTURE tail the picture being built reads by DMA. */
static void avd_av1_note_tail_ref(struct avd_ctx *ctx,
				  const struct avd_decoded_buffer *dst,
				  struct avd_decoded_buffer *ref)
{
	struct avd_av1_stream *av1_ctx = ((struct avd_av1_ctx *)ctx->priv)->stream;
	struct avd_av1_bank *bank = av1_ctx->b;

	if (av1_ctx->nbanks < 2 || ref == dst)
		return;
	for (unsigned int i = 0; i < bank->num_tail_refs; i++)
		if (bank->tail_refs[i] == ref)
			return;
	if (bank->num_tail_refs < AVD_AV1_TAIL_REFS)
		bank->tail_refs[bank->num_tail_refs++] = ref;
}

static bool avd_av1_ready(struct avd_ctx *ctx)
{
	struct avd_av1_ctx *codec = smp_load_acquire(&ctx->priv);
	struct avd_av1_stream *av1_ctx;
	struct vb2_v4l2_buffer *src, *dst;
	struct v4l2_ctrl_handler *hdl;
	struct v4l2_ctrl_ref *ref;
	const struct v4l2_ctrl_av1_frame *frame = NULL;
	bool ready = false, free = false, busy = false;

	if (!codec)
		return false;
	av1_ctx = codec->stream;
	for (unsigned int i = 0; i < av1_ctx->nbanks; i++) {
		if (!READ_ONCE(av1_ctx->bank[i].busy))
			free = true;
		else if (!smp_load_acquire(&av1_ctx->bank[i].prepared))
			return false;
		else
			busy = true;
	}
	if (!free || !busy)
		return free;
	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	if (!src || !src->vb2_buf.req_obj.req)
		return false;
	hdl = v4l2_ctrl_request_hdl_find(src->vb2_buf.req_obj.req, &ctx->ctrl_hdl);
	if (!hdl)
		return false;
	/*
	 * The queued request is immutable and cannot complete while its OUTPUT
	 * is still on the ready queue. Read p_req, never the previous picture's
	 * shared p_cur, without taking a sleeping control mutex under queue_lock.
	 */
	list_for_each_entry(ref, &hdl->ctrl_refs, node)
		if (ref->ctrl->id == V4L2_CID_STATELESS_AV1_FRAME && ref->p_req_valid) {
			frame = ref->p_req.p;
			break;
		}
	if (frame) {
		ready = true;
		for (unsigned int i = 0; i < av1_ctx->nbanks; i++)
			if (READ_ONCE(av1_ctx->bank[i].busy) &&
			    avd_av1_depends(frame, &av1_ctx->bank[i]))
				ready = false;
		/* m2m pairs the next OUTPUT with the next CAPTURE buffer. */
		dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
		if (ready && dst &&
		    avd_av1_tail_busy(av1_ctx, vb2_to_avd_decoded_buf(&dst->vb2_buf)))
			ready = false;
	}
	v4l2_ctrl_request_hdl_put(hdl);
	return ready;
}

static struct avd_av1_bank *avd_av1_ref_bank(struct avd_av1_stream *av1_ctx,
					 struct avd_decoded_buffer *ref)
{
	if (av1_ctx->nbanks > 1 && ref->bank && ref->bank <= av1_ctx->nbanks) {
		struct avd_av1_bank *bank = &av1_ctx->bank[ref->bank - 1];

		/* Pairs with smp_store_release(&bank->prepared, true) in avd_av1_run(). */
		if (READ_ONCE(bank->busy) && smp_load_acquire(&bank->prepared) &&
		    READ_ONCE(bank->dst) == ref)
			return bank;
	}
	return NULL;
}

/*
 * from verisilicon/rockchip_vpu981_hw_av1_dec.c
 */
static const short div_lut[DIV_LUT_NUM + 1] = {
	16384, 16320, 16257, 16194, 16132, 16070, 16009, 15948, 15888, 15828, 15768,
	15709, 15650, 15592, 15534, 15477, 15420, 15364, 15308, 15252, 15197, 15142,
	15087, 15033, 14980, 14926, 14873, 14821, 14769, 14717, 14665, 14614, 14564,
	14513, 14463, 14413, 14364, 14315, 14266, 14218, 14170, 14122, 14075, 14028,
	13981, 13935, 13888, 13843, 13797, 13752, 13707, 13662, 13618, 13574, 13530,
	13487, 13443, 13400, 13358, 13315, 13273, 13231, 13190, 13148, 13107, 13066,
	13026, 12985, 12945, 12906, 12866, 12827, 12788, 12749, 12710, 12672, 12633,
	12596, 12558, 12520, 12483, 12446, 12409, 12373, 12336, 12300, 12264, 12228,
	12193, 12157, 12122, 12087, 12053, 12018, 11984, 11950, 11916, 11882, 11848,
	11815, 11782, 11749, 11716, 11683, 11651, 11619, 11586, 11555, 11523, 11491,
	11460, 11429, 11398, 11367, 11336, 11305, 11275, 11245, 11215, 11185, 11155,
	11125, 11096, 11067, 11038, 11009, 10980, 10951, 10923, 10894, 10866, 10838,
	10810, 10782, 10755, 10727, 10700, 10673, 10645, 10618, 10592, 10565, 10538,
	10512, 10486, 10460, 10434, 10408, 10382, 10356, 10331, 10305, 10280, 10255,
	10230, 10205, 10180, 10156, 10131, 10107, 10082, 10058, 10034, 10010, 9986,
	9963,  9939,  9916,  9892,  9869,  9846,  9823,  9800,  9777,  9754,  9732,
	9709,  9687,  9664,  9642,  9620,  9598,  9576,  9554,  9533,  9511,  9489,
	9468,  9447,  9425,  9404,  9383,  9362,  9341,  9321,  9300,  9279,  9259,
	9239,  9218,  9198,  9178,  9158,  9138,  9118,  9098,  9079,  9059,  9039,
	9020,  9001,  8981,  8962,  8943,  8924,  8905,  8886,  8867,  8849,  8830,
	8812,  8793,  8775,  8756,  8738,  8720,  8702,  8684,  8666,  8648,  8630,
	8613,  8595,  8577,  8560,  8542,  8525,  8508,  8490,  8473,  8456,  8439,
	8422,  8405,  8389,  8372,  8355,  8339,  8322,  8306,  8289,  8273,  8257,
	8240,  8224,  8208,  8192,
};

static inline int avd_av1_dec_get_msb(u32 n)
{
	if (n == 0)
		return 0;
	return 31 ^ __builtin_clz(n);
}

static short avd_av1_dec_resolve_divisor_32(u32 d, short *shift)
{
	int f;
	u64 e;

	*shift = avd_av1_dec_get_msb(d);
	/* e is obtained from D after resetting the most significant 1 bit. */
	e = d - ((u32)1 << *shift);
	/* Get the most significant DIV_LUT_BITS (8) bits of e into f */
	if (*shift > DIV_LUT_BITS)
		f = AV1_DIV_ROUND_UP_POW2(e, *shift - DIV_LUT_BITS);
	else
		f = e << (DIV_LUT_BITS - *shift);
	if (f > DIV_LUT_NUM)
		return -1;
	*shift += DIV_LUT_PREC_BITS;
	/* Use f as lookup into the precomputed table of multipliers */
	return div_lut[f];
}

/*
 * Compute round_div(prod * y, 2^shift) without signed 64-bit overflow.
 * Callers ensure |prod| <= 2^62, y <= BIT(DIV_LUT_PREC_BITS), and
 * shift >= DIV_LUT_PREC_BITS.
 */
static s64 avd_av1_mul_div_pow2_signed(s64 prod, u32 y, unsigned int shift)
{
	const u64 p = prod < 0 ? -(u64)prod : (u64)prod;
	const u64 q_hi = (p >> DIV_LUT_PREC_BITS) * y;
	const u64 rem = (p & (BIT_ULL(DIV_LUT_PREC_BITS) - 1)) * y;
	const unsigned int k = shift - DIV_LUT_PREC_BITS;
	u64 mag;

	if (!k)
		mag = q_hi + ((rem + BIT_ULL(DIV_LUT_PREC_BITS - 1)) >>
			      DIV_LUT_PREC_BITS);
	else
		mag = (q_hi + (rem >> DIV_LUT_PREC_BITS) + BIT_ULL(k - 1)) >> k;

	return prod < 0 ? -(s64)mag : (s64)mag;
}

VISIBLE_IF_KUNIT void
avd_av1_dec_get_shear_params(const s32 *params, s64 *alpha,
			     s64 *beta, s64 *gamma, s64 *delta)
{
	const s32 *mat = params;
	short shift;
	short y;
	s64 gv_q, dv_q;

	*alpha = 0;
	*beta = 0;
	*gamma = 0;
	*delta = 0;

	if (mat[2] <= 0)
		return;

	y = avd_av1_dec_resolve_divisor_32((u32)mat[2], &shift);
	if (y < 0)
		return;

	*alpha = clamp_val((s64)mat[2] - (1LL << WARPEDMODEL_PREC_BITS),
			   (s64)S16_MIN, (s64)S16_MAX);
	*beta = clamp_val((s64)mat[3], (s64)S16_MIN, (s64)S16_MAX);

	gv_q = avd_av1_mul_div_pow2_signed((s64)mat[4] * (1LL << WARPEDMODEL_PREC_BITS),
					   (u32)y, shift);
	*gamma = clamp_val(gv_q, (s64)S16_MIN, (s64)S16_MAX);

	dv_q = avd_av1_mul_div_pow2_signed((s64)mat[3] * mat[4], (u32)y, shift);
	*delta = clamp_val((s64)mat[5] - dv_q - (1LL << WARPEDMODEL_PREC_BITS),
			   (s64)S16_MIN, (s64)S16_MAX);

	*alpha = AV1_DIV_ROUND_UP_POW2_SIGNED(*alpha, WARP_PARAM_REDUCE_BITS)
		 * (1 << WARP_PARAM_REDUCE_BITS);
	*beta = AV1_DIV_ROUND_UP_POW2_SIGNED(*beta, WARP_PARAM_REDUCE_BITS)
		* (1 << WARP_PARAM_REDUCE_BITS);
	*gamma = AV1_DIV_ROUND_UP_POW2_SIGNED(*gamma, WARP_PARAM_REDUCE_BITS)
		 * (1 << WARP_PARAM_REDUCE_BITS);
	*delta = AV1_DIV_ROUND_UP_POW2_SIGNED(*delta, WARP_PARAM_REDUCE_BITS)
		* (1 << WARP_PARAM_REDUCE_BITS);
}
EXPORT_SYMBOL_IF_KUNIT(avd_av1_dec_get_shear_params);

static void set_refs(struct avd_ctx *ctx, struct avd_av1_run *run)
{
	struct avd_av1_ctx *av1_ctx = ctx->priv;
	const struct v4l2_ctrl_av1_frame *frame = run->frame;
	const struct v4l2_av1_global_motion *gm = &frame->global_motion;
	int i, ref_idx;
	struct avd_decoded_buffer *dst, *ref;
	bool intrabc = !!(frame->flags & V4L2_AV1_FRAME_FLAG_ALLOW_INTRABC);
	int height, width, x_scale, y_scale;
	height = frame->frame_height_minus_1 + 1;
	width = frame->frame_width_minus_1 + 1;
	dma_addr_t addr;
	s64 alpha = 0, beta = 0, gamma = 0, delta = 0;
	dst = vb2_to_avd_decoded_buf(&run->base.bufs.dst->vb2_buf);

	push(0, "ref_cnst0");
	pusha(av1_ctx->bufs.mv_above_info.addr, "mv_above_info", 0);

	for (i = 0; i < 4; i++)
		push(0, "ref_cnst1");

	for (i = 0; i < (intrabc ? 1 : V4L2_AV1_REFS_PER_FRAME); i++) {
		if (intrabc) {
			ref = dst;
		} else {
			ref_idx = i + V4L2_AV1_REF_LAST_FRAME;
			ref = avd_get_ref_buf(
				ctx, &dst->base.vb,
				avd_av1_ref_ts(frame, frame->ref_frame_idx[i]));
		}
		addr = vb2_dma_contig_plane_dma_addr(&ref->base.vb.vb2_buf, 0) +
		       ref->comp.start_offset;

		if (!intrabc) {
			int shift =
				(gm->flags[ref_idx] &
				 V4L2_AV1_GLOBAL_MOTION_FLAG_IS_TRANSLATION) ?
					(WARPEDMODEL_PREC_BITS -
					 2) - (frame->flags & V4L2_AV1_FRAME_FLAG_ALLOW_HIGH_PRECISION_MV ?
						       1 :
						       0) :
					10;
			push(AV1_GM_TYPE(gm->type[ref_idx]) |
				     AV1_GM_PARAM0(gm->params[ref_idx][0] >>
						   shift) |
				     AV1_GM_PARAM1(gm->params[ref_idx][1] >>
						   shift),
			     "ref_gm_mv");
			push(AV1_GM_VALID(!(V4L2_AV1_GLOBAL_MOTION_IS_INVALID(
						    ref_idx) &
					    gm->invalid)) |
				     AV1_GM_PARAM0(AV1_DIV_ROUND_UP_POW2_SIGNED(
					     gm->params[ref_idx][2], 1)) |
				     AV1_GM_PARAM1(AV1_DIV_ROUND_UP_POW2_SIGNED(
					     gm->params[ref_idx][3], 1)),
			     "ref_gm_param");
			push(AV1_GM_PARAM1(gm->params[ref_idx][5] >> 1) |
				     AV1_GM_PARAM0(gm->params[ref_idx][4] >> 1),
			     "ref_gm_unk2");
			avd_av1_dec_get_shear_params(&gm->params[ref_idx][0],
						     &alpha, &beta, &gamma,
						     &delta);
			push(AV1_GM_PARAM_SHEAR0(beta) |
				     AV1_GM_PARAM_SHEAR1(alpha),
			     "ref_gm_beta_alpha");

			push(AV1_GM_PARAM_SHEAR0(delta) |
				     AV1_GM_PARAM_SHEAR1(gamma),
			     "ref_gm_delta_gamma");
		}
		push(AVD_REF_FLAG_CONST |
			     AV1_REF_ORDER_HINT(
				     intrabc ? 0 : frame->order_hints[ref_idx]),
		     "ref_flag");
		push(AVD_HDR_HEIGHT(ref->av1.height) |
			     AVD_HDR_WIDTH(ref->av1.width),
		     "ref_height_width");

		x_scale = ((ref->av1.upscaled_width << AV1_REF_SCALE_SHIFT) +
			   (width / 2)) /
			  width;
		y_scale = (((ref->av1.height + 1) << AV1_REF_SCALE_SHIFT) +
			   (height / 2)) /
			  height;
		push(AV1_REF_SCALE_X(x_scale) | AV1_REF_SCALE_Y(y_scale),
		     "ref_scale");

		push_comp(ctx, addr, ref->comp.offsets);
	}
}

VISIBLE_IF_KUNIT int avd_av1_get_dist(const struct v4l2_ctrl_av1_sequence *seq,
				      int a, int b)
{
	int diff, m;

	if (!seq->order_hint_bits || seq->order_hint_bits > 8)
		return 0;

	diff = a - b;
	m = 1 << (seq->order_hint_bits - 1);
	diff = (diff & (m - 1)) - (diff & m);

	return diff;
}
EXPORT_SYMBOL_IF_KUNIT(avd_av1_get_dist);

static bool is_valid_ref_frame(struct avd_ctx *ctx, struct avd_av1_run *run,
			       struct avd_decoded_buffer *dst, int mi_cols,
			       int mi_rows,
			       enum v4l2_av1_reference_frame ref_frame)
{
	const struct v4l2_ctrl_av1_frame *frame = run->frame;
	struct avd_decoded_buffer *ref = avd_get_ref_buf(
		ctx, &dst->base.vb,
		avd_av1_ref_ts(frame, frame->ref_frame_idx[ref_frame -
						      V4L2_AV1_REF_LAST_FRAME]));
	int ref_mi_cols = DIV_ROUND_UP(ref->av1.width + 1, 8);
	int ref_mi_rows = DIV_ROUND_UP(ref->av1.height + 1, 8);
	bool intra_only = ((ref->av1.frame_type == V4L2_AV1_KEY_FRAME) ||
			   (ref->av1.frame_type == V4L2_AV1_INTRA_ONLY_FRAME));

	return ref != dst && ref_mi_cols == mi_cols && ref_mi_rows == mi_rows &&
	       !intra_only;
}

static int avd_select_refs(struct avd_ctx *ctx, struct avd_av1_run *run,
			   u8 *selected_refs)
{
	const struct v4l2_ctrl_av1_frame *frame = run->frame;
	const struct v4l2_ctrl_av1_sequence *seq = run->seq;
	int ref_stamp = 2;
	struct avd_decoded_buffer *dst, *ref;
	bool use_last;
	int ref_num = 0;
	int order_hint = frame->order_hint;
	int mi_cols = DIV_ROUND_UP(frame->frame_width_minus_1 + 1, 8);
	int mi_rows = DIV_ROUND_UP(frame->frame_height_minus_1 + 1, 8);
	dst = vb2_to_avd_decoded_buf(&run->base.bufs.dst->vb2_buf);

	int last_ref_idx = frame->ref_frame_idx[V4L2_AV1_REF_INTRA_FRAME];
	if (seq->flags & (V4L2_AV1_SEQUENCE_FLAG_ENABLE_ORDER_HINT |
			  V4L2_AV1_SEQUENCE_FLAG_ENABLE_REF_FRAME_MVS)) {
		ref = avd_get_ref_buf(ctx, &dst->base.vb,
				      avd_av1_ref_ts(frame, last_ref_idx));
		if (dst != ref) {
			use_last =
				(ref->av1.order_hints[V4L2_AV1_REF_ALTREF_FRAME] !=
				 frame->order_hints[V4L2_AV1_REF_GOLDEN_FRAME]);
			if (use_last &&
			    is_valid_ref_frame(ctx, run, dst, mi_cols, mi_rows,
					       V4L2_AV1_REF_LAST_FRAME))
				selected_refs[ref_num++] =
					V4L2_AV1_REF_LAST_FRAME;
			ref_stamp--;
		}

		if (avd_av1_get_dist(
			    run->seq,
			    frame->order_hints[V4L2_AV1_REF_BWDREF_FRAME],
			    order_hint) > 0 &&
		    is_valid_ref_frame(ctx, run, dst, mi_cols, mi_rows,
				       V4L2_AV1_REF_BWDREF_FRAME)) {
			selected_refs[ref_num++] = V4L2_AV1_REF_BWDREF_FRAME;
			ref_stamp--;
		}

		if (avd_av1_get_dist(
			    run->seq,
			    frame->order_hints[V4L2_AV1_REF_ALTREF2_FRAME],
			    order_hint) > 0 &&
		    is_valid_ref_frame(ctx, run, dst, mi_cols, mi_rows,
				       V4L2_AV1_REF_ALTREF2_FRAME)) {
			selected_refs[ref_num++] = V4L2_AV1_REF_ALTREF2_FRAME;
			ref_stamp--;
		}

		if (ref_stamp >= 0 &&
		    avd_av1_get_dist(
			    run->seq,
			    frame->order_hints[V4L2_AV1_REF_ALTREF_FRAME],
			    order_hint) > 0 &&
		    is_valid_ref_frame(ctx, run, dst, mi_cols, mi_rows,
				       V4L2_AV1_REF_ALTREF_FRAME)) {
			selected_refs[ref_num++] = V4L2_AV1_REF_ALTREF_FRAME;
			ref_stamp--;
		}

		if (ref_stamp >= 0 &&
		    is_valid_ref_frame(ctx, run, dst, mi_cols, mi_rows,
				       V4L2_AV1_REF_LAST2_FRAME)) {
			selected_refs[ref_num++] = V4L2_AV1_REF_LAST2_FRAME;
			ref_stamp--;
		}
	}

	return ref_num;
}

static void set_ref_hints(struct avd_ctx *ctx, struct avd_av1_run *run,
			  u8 *selected_refs)
{
	const struct v4l2_ctrl_av1_frame *frame = run->frame;
	int i, ref_idx;
	struct avd_decoded_buffer *dst, *ref;
	dst = vb2_to_avd_decoded_buf(&run->base.bufs.dst->vb2_buf);

	for (i = 0; i < 3; i++) {
		if (selected_refs[i] < V4L2_AV1_REF_LAST_FRAME) {
			push(0, "");
			push(0, "");
		} else {
			ref_idx = frame->ref_frame_idx[selected_refs[i] -
						       V4L2_AV1_REF_LAST_FRAME];
			ref = avd_get_ref_buf(
				ctx, &dst->base.vb,
				avd_av1_ref_ts(frame, ref_idx));

			push(AV1_ORDER_HINT0(ref->av1.order_hints[3]) |
				     AV1_ORDER_HINT1(ref->av1.order_hints[2]) |
				     AV1_ORDER_HINT2(ref->av1.order_hints[1]) |
				     AV1_ORDER_HINT_REF(
					     (frame->flags &
					      V4L2_AV1_FRAME_FLAG_USE_REF_FRAME_MVS) ?
						     selected_refs[i] :
						     0),
			     "order_hints0");

			push(AV1_ORDER_HINT0(ref->av1.order_hints[7]) |
				     AV1_ORDER_HINT1(ref->av1.order_hints[6]) |
				     AV1_ORDER_HINT2(ref->av1.order_hints[5]) |
				     AV1_ORDER_HINT3(ref->av1.order_hints[4]),
			     "order_hints1");
		}
	}
}

static void set_ref_hdr(struct avd_ctx *ctx, struct avd_av1_run *run)
{
	const struct v4l2_ctrl_av1_frame *frame = run->frame;
	u8 ref_slots[7] = { 1, 2, 3, 4, 5, 6, 7 };
	int sign_bias = 0;
	int ref_slot = 0;
	int i, j;
	/* point to the first index where the frames equal */
	for (i = 0; i < 6; i++) {
		for (j = i + 1; j < 7; j++) {
			if (avd_av1_ref_ts(frame, frame->ref_frame_idx[i]) ==
			    avd_av1_ref_ts(frame, frame->ref_frame_idx[j])) {
				ref_slots[j] = ref_slots[i];
				break;
			}
		}
	}
	for (i = 0; i < 7; i++) {
		sign_bias |= AV1_SIGN_BIAS(
			avd_av1_get_dist(
				run->seq,
				frame->order_hints[i + V4L2_AV1_REF_LAST_FRAME],
				frame->order_hint) > 0,
			6 - i);

		ref_slot |= AV1_REF_SLOT(ref_slots[i], 6 - i);
	}
	push(ref_slot | sign_bias |
		     AV1_FLAGS_REFERENCE_SELECT(
			     frame->flags &
			     V4L2_AV1_FRAME_FLAG_REFERENCE_SELECT) |
		     AV1_FLAGS_INTERPOLATION_FILTER(
			     frame->interpolation_filter),
	     "reference_select");
}

/* 7.16. Upscaling process */
static void calc_upscale(int frame_width, int upscaled_width, int sub_x,
			 int *step_x, int *initial_subpel_x)
{
	int downscaled_plane_w, upscaled_plane_w, err;

	downscaled_plane_w = AV1_DIV_ROUND_UP_POW2(frame_width, sub_x);
	upscaled_plane_w = AV1_DIV_ROUND_UP_POW2(upscaled_width, sub_x);
	*step_x = ((downscaled_plane_w << SUPERRES_SCALE_BITS) +
		   (upscaled_plane_w / 2)) /
		  upscaled_plane_w;
	err = (upscaled_plane_w * *step_x) -
	      (downscaled_plane_w << SUPERRES_SCALE_BITS);
	*initial_subpel_x = (-((upscaled_plane_w - downscaled_plane_w)
			       << (SUPERRES_SCALE_BITS - 1)) +
			     upscaled_plane_w / 2) /
				    upscaled_plane_w +
			    (1 << (SUPERRES_EXTRA_BITS - 1)) - err / 2;
	*initial_subpel_x &= SUPERRES_SCALE_MASK;
}

VISIBLE_IF_KUNIT u32
avd_av1_hdr_common(const struct v4l2_ctrl_av1_sequence *seq,
		   const struct v4l2_ctrl_av1_frame *frame)
{
	u32 flags = seq->flags;
	u32 order_hint_bits =
		(flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_ORDER_HINT) &&
		seq->order_hint_bits ? seq->order_hint_bits - 1 : 0;

	return AVD_HDR_COMMON_CHROMA_FORMAT(1) |
	       AVD_HDR_COMMON_BIT_DEPTH_C(seq->bit_depth - 8) |
	       AVD_HDR_COMMON_BIT_DEPTH_L(seq->bit_depth - 8) |
	       AV1_HDR_JNT_COMP(flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_JNT_COMP) |
	       AV1_HDR_DUAL_FILTER(flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_DUAL_FILTER) |
	       AV1_HDR_ORDER_HINT_BITS(order_hint_bits) |
	       AV1_HDR_ORDER_HINT(flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_ORDER_HINT) |
	       AV1_HDR_MASKED_COMPOUND(flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_MASKED_COMPOUND) |
	       AV1_HDR_INTERINTRA_COMPOUND(flags &
					   V4L2_AV1_SEQUENCE_FLAG_ENABLE_INTERINTRA_COMPOUND) |
	       AV1_HDR_INTRA_EDGE_FILTER(flags &
					 V4L2_AV1_SEQUENCE_FLAG_ENABLE_INTRA_EDGE_FILTER) |
	       AV1_HDR_FILTER_INTRA(flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_FILTER_INTRA) |
	       AV1_HDR_128X128_SUPERBLOCK(flags &
					  V4L2_AV1_SEQUENCE_FLAG_USE_128X128_SUPERBLOCK) |
	       AV1_HDR_SCREEN_CONTENT_TOOLS(frame->flags &
					    V4L2_AV1_FRAME_FLAG_ALLOW_SCREEN_CONTENT_TOOLS);
}
EXPORT_SYMBOL_IF_KUNIT(avd_av1_hdr_common);

static void set_header(struct avd_ctx *ctx, struct avd_av1_run *run)
{
	struct avd_av1_ctx *av1_ctx = ctx->priv;
	const struct v4l2_ctrl_av1_frame *frame = run->frame;
	const struct v4l2_ctrl_av1_sequence *seq = run->seq;
	const struct v4l2_av1_loop_restoration *lr = &frame->loop_restoration;
	const struct v4l2_av1_cdef *cdef = &frame->cdef;
	const struct v4l2_av1_segmentation *seg = &frame->segmentation;
	u32 bytesperline;
	int i, segid, segval, ref_idx;
	int step_x, initial_subpel_x;
	u8 selected_refs[3] = { 0, 0, 0 };
	bool coded_lossless = frame->tx_mode == V4L2_AV1_TX_MODE_ONLY_4X4;
	bool intrabc = !!(frame->flags & V4L2_AV1_FRAME_FLAG_ALLOW_INTRABC);
	bool intra_only = !!((frame->frame_type == V4L2_AV1_KEY_FRAME ||
			      frame->frame_type == V4L2_AV1_INTRA_ONLY_FRAME));
	bool cdef_enabled =
		!(!(seq->flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_CDEF) ||
		  frame->flags & V4L2_AV1_FRAME_FLAG_ALLOW_INTRABC ||
		  coded_lossless);

	struct avd_decoded_buffer *dst, *ref;
	dma_addr_t ref_addr;
	dst = vb2_to_avd_decoded_buf(&run->base.bufs.dst->vb2_buf);

	push(AVD_OP_HDR | AVD_OP_HDR_FLAG_DECOMP(ctx->decomp) |
		     AVD_OP_HDR_FLAG_INTRA(intra_only && !intrabc) |
		     AVD_OP_HDR_CONST | AVD_OP_HDR_FLAG_PIPE_STATE(1),
	     "op_hdr");

	push(AVD_HDR_CODEC_MODE(AVD_CODEC_AV1) |
		     AV1_CODEC_MODE_INTRABC(intrabc),
	     "codec");

	/*
	 * TODO: height_width_* are kinda weird
	 * on most samples this is true
	 */
	push(AVD_HDR_HEIGHT(frame->frame_height_minus_1) |
		     AVD_HDR_WIDTH(frame->frame_width_minus_1),
	     "height_width_1");
	push(0, "");
	push(AVD_HDR_HEIGHT(frame->frame_height_minus_1) |
		     AVD_HDR_WIDTH(frame->frame_width_minus_1),
	     "height_width_2");

	push(avd_av1_hdr_common(seq, frame), "hdr_common");

	push(AV1_FLAGS_TX_MODE_LARGEST(frame->tx_mode ==
				       V4L2_AV1_TX_MODE_LARGEST) |
		     AV1_FLAGS_TX_MODE_SELECT(frame->tx_mode ==
					      V4L2_AV1_TX_MODE_SELECT) |
		     AV1_FLAGS_TX_REDUCED_SET(
			     frame->flags &
			     V4L2_AV1_FRAME_FLAG_REDUCED_TX_SET) |
		     AV1_FLAGS_ALLOW_WARPED_MOTION(
			     frame->flags &
			     V4L2_AV1_FRAME_FLAG_ALLOW_WARPED_MOTION) |
		     AV1_FLAGS_SKIP_MODE(
			     frame->flags &
			     V4L2_AV1_FRAME_FLAG_SKIP_MODE_PRESENT) |
		     AV1_FLAGS_MOTION_IS_SWITCHABLE(
			     frame->flags &
			     V4L2_AV1_FRAME_FLAG_IS_MOTION_MODE_SWITCHABLE) |
		     AV1_FLAGS_INTRABC(frame->flags &
				       V4L2_AV1_FRAME_FLAG_ALLOW_INTRABC) |
		     AV1_FLAGS_INTEGER_MV(
			     frame->flags &
			     V4L2_AV1_FRAME_FLAG_FORCE_INTEGER_MV) |
		     AV1_FLAGS_DISABLE_CDF_UPDATE(
			     frame->flags &
			     V4L2_AV1_FRAME_FLAG_DISABLE_CDF_UPDATE) |
		     AV1_FLAGS_TX_MODE_ONLY_4X4(frame->tx_mode ==
						V4L2_AV1_TX_MODE_ONLY_4X4) |
		     AV1_FLAGS_HIGH_PRECISION_MV(
			     frame->flags &
			     V4L2_AV1_FRAME_FLAG_ALLOW_HIGH_PRECISION_MV) |
		     AV1_FLAGS_REF_FRAME_MVS(
			     frame->flags &
			     V4L2_AV1_FRAME_FLAG_USE_REF_FRAME_MVS) |
		     AV1_FLAGS_SEG_TEMPORAL_UPDATE(
			     frame->segmentation.flags &
			     V4L2_AV1_SEGMENTATION_FLAG_TEMPORAL_UPDATE) |
		     AV1_FLAGS_SEG_UPDATE_MAP(
			     frame->segmentation.flags &
			     V4L2_AV1_SEGMENTATION_FLAG_UPDATE_MAP) |
		     AV1_FLAGS_SEG_ENABLED(frame->segmentation.flags &
					   V4L2_AV1_SEGMENTATION_FLAG_ENABLED) |
		     /* im not sure this is correct */
		     AV1_FLAGS_SEG_UPDATE_DATA(
			     frame->segmentation.flags &
			     V4L2_AV1_SEGMENTATION_FLAG_UPDATE_DATA) |
		     AV1_FLAGS_SKIP_MODE1(
			     frame->flags & V4L2_AV1_FRAME_FLAG_SKIP_MODE_ALLOWED ?
				     frame->skip_mode_frame[1] - 1 :
				     7) |
		     AV1_FLAGS_SKIP_MODE0(
			     frame->flags & V4L2_AV1_FRAME_FLAG_SKIP_MODE_ALLOWED ?
				     frame->skip_mode_frame[0] - 1 :
				     7) |
		     AV1_FLAGS_ORDER_HINT(frame->order_hint) |
		     AV1_FLAGS_INTRA(intra_only),
	     "av1_flags0");

	set_ref_hdr(ctx, run);

	for (segid = 0; segid < V4L2_AV1_MAX_SEGMENTS; segid++) {
#define SEG_FEAT_EN(feat) \
	(seg->feature_enabled[segid] & V4L2_AV1_SEGMENT_FEATURE_ENABLED(feat))
		/* what? why? */
		segval = AV1_SEG_UNK0(frame->tx_mode ==
				      V4L2_AV1_TX_MODE_ONLY_4X4);

		segval |= AV1_SEG_ALT_Q(
			seg->feature_data[segid][V4L2_AV1_SEG_LVL_ALT_Q]);
		segval |= AV1_SEG_ALT_Q_EN(SEG_FEAT_EN(V4L2_AV1_SEG_LVL_ALT_Q));
		segval |= AV1_SEG_REF_FRAME(
			seg->feature_data[segid][V4L2_AV1_SEG_LVL_REF_FRAME]);
		segval |= AV1_SEG_REF_FRAME_EN(
			SEG_FEAT_EN(V4L2_AV1_SEG_LVL_REF_FRAME));
		segval |= AV1_SEG_REF_SKIP_EN(
			SEG_FEAT_EN(V4L2_AV1_SEG_LVL_REF_SKIP));
		segval |= AV1_SEG_REF_GMV_EN(
			SEG_FEAT_EN(V4L2_AV1_SEG_LVL_REF_GLOBALMV));
		push(segval, "seg_0");
		segval = 0;
		segval |= AV1_SEG_LF_V(
			seg->feature_data[segid][V4L2_AV1_SEG_LVL_ALT_LF_V]);
		segval |=
			AV1_SEG_LF_V_EN(SEG_FEAT_EN(V4L2_AV1_SEG_LVL_ALT_LF_V));
		segval |= AV1_SEG_LF_U(
			seg->feature_data[segid][V4L2_AV1_SEG_LVL_ALT_LF_U]);
		segval |=
			AV1_SEG_LF_U_EN(SEG_FEAT_EN(V4L2_AV1_SEG_LVL_ALT_LF_U));
		segval |= AV1_SEG_LF_Y_H(
			seg->feature_data[segid][V4L2_AV1_SEG_LVL_ALT_LF_Y_H]);
		segval |= AV1_SEG_LF_Y_H_EN(
			SEG_FEAT_EN(V4L2_AV1_SEG_LVL_ALT_LF_Y_H));
		segval |= AV1_SEG_LF_Y_V(
			seg->feature_data[segid][V4L2_AV1_SEG_LVL_ALT_LF_Y_V]);
		segval |= AV1_SEG_LF_Y_V_EN(
			SEG_FEAT_EN(V4L2_AV1_SEG_LVL_ALT_LF_Y_V));
		push(segval, "seg_1");
#undef SEG_FEAT_EN
	}

	push(AVD_HDR_FEAT_VP9, "feat_en");

	avd_select_refs(ctx, run, selected_refs);
	set_ref_hints(ctx, run, selected_refs);

	push(0, "");
	push(0, "");

	pusha(run->addresses.probs_out, "probs_out", 0);
	pusha(av1_ctx->bufs.probs.addr, "probs", 1);
	pusha(av1_ctx->bufs.above_info.addr, "col", 0);
	pusha(run->addresses.seg, "seg", 0);
	pusha(run->addresses.prev_seg, "prev_seg", 1);
	pusha(run->addresses.color, "w_color", 0);

	for (i = 0; i < 3; i++) {
		if (selected_refs[i] < V4L2_AV1_REF_LAST_FRAME) {
			pusha((dma_addr_t)0, "", 0);
		} else {
			ref_idx = frame->ref_frame_idx[selected_refs[i] -
						       V4L2_AV1_REF_LAST_FRAME];
			ref = avd_get_ref_buf(
				ctx, &dst->base.vb,
				avd_av1_ref_ts(frame, ref_idx));
			ref_addr =
				vb2_dma_contig_plane_dma_addr(
					&ref->base.vb.vb2_buf, 0) +
				AVD_AV1_COLOR_OFFSET(
					ref->base.vb.vb2_buf.planes[0].length,
					ref->av1.color_size);

			pusha(ref_addr, "r_color", ref_idx);
			avd_av1_note_tail_ref(ctx, dst, ref);
		}
	}

	push(AV1_QP_PRESENT(frame->quantization.flags &
			    V4L2_AV1_QUANTIZATION_FLAG_DELTA_Q_PRESENT) |
		     AV1_QP_DELTA_RES(frame->quantization.delta_q_res) |
		     AV1_QP_BASE_IDX(frame->quantization.base_q_idx) |
		     AV1_QP_Y_DC(frame->quantization.delta_q_y_dc) |
		     AV1_QP_U_DC(frame->quantization.delta_q_u_dc) |
		     AV1_QP_U_AC(frame->quantization.delta_q_u_ac),
	     "qp_base_q_idx");

	push(AV1_QP_V_DC(frame->quantization.delta_q_v_dc) |
		     AV1_QP_V_AC(frame->quantization.delta_q_v_ac) |
		     AV1_QP_QMATRIX(frame->quantization.flags &
				    V4L2_AV1_QUANTIZATION_FLAG_USING_QMATRIX) |
		     AV1_QP_QM_Y(frame->quantization.qm_y) |
		     AV1_QP_QM_U(frame->quantization.qm_u) |
		     AV1_QP_QM_V(frame->quantization.qm_v),
	     "qp_qm");

	push(AV1_LF_DELTA_ENABLED(frame->loop_filter.flags &
				  V4L2_AV1_LOOP_FILTER_FLAG_DELTA_ENABLED) |
		     AV1_LF_DELTA_PRESENT(
			     frame->loop_filter.flags &
			     V4L2_AV1_LOOP_FILTER_FLAG_DELTA_LF_PRESENT) |
		     AV1_LF_DELTA_MULTI(
			     frame->loop_filter.flags &
			     V4L2_AV1_LOOP_FILTER_FLAG_DELTA_LF_MULTI) |
		     AV1_LF_DELTA_RES(frame->loop_filter.delta_lf_res) |
		     AV1_LF_SHARPNESS(frame->loop_filter.sharpness) |
		     AV1_LF_LV0(frame->loop_filter.level[0]) |
		     AV1_LF_LV1(frame->loop_filter.level[1]) |
		     AV1_LF_LV2(frame->loop_filter.level[2]) |
		     AV1_LF_LV3(frame->loop_filter.level[3]),
	     "lf_update");

	push(AV1_LF_REF0(frame->loop_filter.ref_deltas[0]) |
		     AV1_LF_REF1(frame->loop_filter.ref_deltas[1]) |
		     AV1_LF_REF2(frame->loop_filter.ref_deltas[2]) |
		     AV1_LF_REF3(frame->loop_filter.ref_deltas[3]),
	     "lf_sharp_ref_deltas");

	push(AV1_LF_REF0(frame->loop_filter.ref_deltas[4]) |
		     AV1_LF_REF1(frame->loop_filter.ref_deltas[5]) |
		     AV1_LF_REF2(frame->loop_filter.ref_deltas[6]) |
		     AV1_LF_REF3(frame->loop_filter.ref_deltas[7]),
	     "lf_ref_deltas");

	push(AV1_LF_MODE0(frame->loop_filter.mode_deltas[0]) |
		     AV1_LF_MODE1(frame->loop_filter.mode_deltas[1]),
	     "lf_mode");

#define AVD_AV1_SEC_FIXUP(i) ((i) == 4 ? 3 : i)

#define AV1_CDEF_PACK_ONE(i)                                          \
	(AV1_CDEF_Y_PRI(cdef->y_pri_strength[i]) |                    \
	 AV1_CDEF_Y_SEC(AVD_AV1_SEC_FIXUP(cdef->y_sec_strength[i])) | \
	 AV1_CDEF_UV_PRI(cdef->uv_pri_strength[i]) |                  \
	 AV1_CDEF_UV_SEC(AVD_AV1_SEC_FIXUP(cdef->uv_sec_strength[i])))

#define AV1_CDEF_PACK(i)                            \
	AV1_CDEF_HI(AV1_CDEF_PACK_ONE(((i) * 2))) | \
		AV1_CDEF_LO(AV1_CDEF_PACK_ONE(((i) * 2) + 1))
	push(AV1_CDEF_EN(cdef_enabled) | AV1_CDEF_BITS(frame->cdef.bits) |
		     AV1_CDEF_DAMPING(frame->cdef.damping_minus_3) |
		     AV1_CDEF_PACK(0),
	     "cdef0");
	push(AV1_CDEF_PACK(1), "cdef1");
	push(AV1_CDEF_PACK(2), "cdef2");
	push(AV1_CDEF_PACK(3), "cdef3");
#undef AV1_CDEF_PACK_ONE
#undef AV1_CDEF_PACK

	push(AV1_SUPERRES_USE(frame->flags & V4L2_AV1_FRAME_FLAG_USE_SUPERRES) |
		     AV1_SUPERRES_DENOM(
			     frame->flags & V4L2_AV1_FRAME_FLAG_USE_SUPERRES ?
				     (frame->superres_denom - 1) :
				     0) |
		     AV1_SUPERRES_UPSCALE(frame->upscaled_width - 1),
	     "superres");

	calc_upscale(frame->frame_width_minus_1 + 1, frame->upscaled_width, 0,
		     &step_x, &initial_subpel_x);
	push(AV1_UPSCALE_UPSCX(initial_subpel_x) | AV1_UPSCALE_STEPX(step_x),
	     "upscale_p0");
	calc_upscale(frame->frame_width_minus_1 + 1, frame->upscaled_width,
		     !!(seq->flags & V4L2_AV1_SEQUENCE_FLAG_SUBSAMPLING_X),
		     &step_x, &initial_subpel_x);
	push(AV1_UPSCALE_UPSCX(initial_subpel_x) | AV1_UPSCALE_STEPX(step_x),
	     "upscale_p1");

	u8 restoration_unit_size[V4L2_AV1_NUM_PLANES_MAX] = { 3, 3, 3 };

	if (lr->flags & V4L2_AV1_LOOP_RESTORATION_FLAG_USES_LR) {
		restoration_unit_size[0] = 1 + lr->lr_unit_shift;
		restoration_unit_size[1] =
			1 + lr->lr_unit_shift - lr->lr_uv_shift;
		restoration_unit_size[2] =
			1 + lr->lr_unit_shift - lr->lr_uv_shift;
	}

	push(AV1_LR_TYPE0(frame->loop_restoration.frame_restoration_type[0]) |
		     AV1_LR_TYPE1(
			     frame->loop_restoration.frame_restoration_type[1]) |
		     AV1_LR_TYPE2(
			     frame->loop_restoration.frame_restoration_type[2]) |
		     AV1_LR_UNIT0(restoration_unit_size[0]) |
		     AV1_LR_UNIT1(restoration_unit_size[1]) |
		     AV1_LR_UNIT2(restoration_unit_size[2]),
	     "lr");

	push(0, "");
	push(0, "");
	pusha(av1_ctx->bufs.pipe_state.addr, "pipe_state", 0);
	pusha(av1_ctx->bufs.ip_above.addr, "ip_above", 0);
	pusha(av1_ctx->bufs.lf_above.addr, "lf_above", 2);
	pusha(av1_ctx->bufs.lf_above_info.addr, "lf_above_info", 3);
	pusha(av1_ctx->bufs.lf_left.addr, "lf_left", 0);
	pusha(av1_ctx->bufs.lf_left_info.addr, "lf_left_info", 1);
	/* make it obvious if its used */
	pusha((dma_addr_t)0xa0a0a0a0a0a0, "", 0);
	pusha(av1_ctx->bufs.rf_above_info.addr, "rf_above_info", 0);
	pusha(av1_ctx->bufs.sr_left.addr, "sr_left", 2);
	pusha(av1_ctx->bufs.rf_left_info.addr, "rf_left_info", 1);
	pusha(av1_ctx->bufs.rf_left.addr, "rf_left", 3);

	push(0, "mark_section");

	push_comp(ctx, run->base.comp_out, ctx->comp.offsets);

	pusha((u64)0, "packed_fmt_scratch", 0);

	/* ignored if decomp is disabled */
	bytesperline = ctx->decoded_fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
	pusha(run->base.y_out, "y", 0);
	push(bytesperline, "bytesperline_y");
	pusha(run->base.uv_out, "uv", 0);
	push(bytesperline, "bytesperline_uv");

	push(0, "mark_section");

	push(AVD_HDR_HEIGHT(frame->render_height_minus_1 + 1) |
		     AVD_HDR_WIDTH(frame->render_width_minus_1 + 1),
	     "height_width_3");
	if (!intra_only || intrabc)
		set_refs(ctx, run);
}

static void set_tiles(struct avd_ctx *ctx, struct avd_av1_run *run)
{
	struct avd_av1_ctx *av1_ctx = ctx->priv;
	const struct v4l2_ctrl_av1_frame *frame = run->frame;
	const struct v4l2_ctrl_av1_sequence *seq = run->seq;
	const struct v4l2_ctrl_av1_tile_group_entry *tile_group;
	const struct v4l2_av1_tile_info *tile_info = &frame->tile_info;
	int row, col, sb_row, sb_col, tile_id;
	int sb_shift =
		seq->flags & V4L2_AV1_SEQUENCE_FLAG_USE_128X128_SUPERBLOCK ? 5 :
									     4;

	av1_ctx->submit_num = run->tile_cols * run->tile_rows;

	for (row = 0; row < run->tile_rows; row++) {
		for (col = 0; col < run->tile_cols; col++) {
			ctx->job.num++;
			tile_id = row * run->tile_cols + col;
			tile_group = &run->tile_group[tile_id];

			push_coded_data(ctx,
					run->base.coded_in +
					tile_group->tile_offset,
					0);
			push(tile_group->tile_size, "tile_size");

			sb_row =
				tile_info->mi_row_starts[tile_group->tile_row] >>
				sb_shift;
			sb_col =
				tile_info->mi_col_starts[tile_group->tile_col] >>
				sb_shift;
			push(AVD_OP_SL_DIM_START |
				     AVD_OP_SL_DIM_START_Y(sb_row) |
				     AVD_OP_SL_DIM_START_X(sb_col),
			     "tile_op_start");

			push(AVD_SL_DIM_END_ROW(
				     !(frame->flags &
				       V4L2_AV1_FRAME_FLAG_DISABLE_FRAME_END_UPDATE_CDF) &&
						     tile_id ==
							     tile_info->context_update_tile_id ?
					     8 :
					     0) |
				     AVD_SL_DIM_END_COL(col) |
				     AVD_SL_DIM_END_Y(
					     sb_row +
					     tile_info->height_in_sbs_minus_1
						     [tile_group->tile_row]) |
				     AVD_SL_DIM_END_X(
					     sb_col +
					     tile_info->width_in_sbs_minus_1
						     [tile_group->tile_col]),
			     "tile_op_end");
#ifdef DEBUG_INST
			pr_info("\n");
#endif
		}
	}
}

/*
 * Populate coherent input/output CDF buffers for the frame being built.
 * A live producer owns its coherent bank probs_out until PP retirement; a
 * retired reference keeps its saved CDFs in driver-owned memory so non-coherent
 * CAPTURE cache maintenance can neither discard nor race with them.
 */
static void avd_av1_prepare_prob(struct avd_ctx *ctx, struct avd_av1_run *run)
{
	struct avd_av1_ctx *codec = ctx->priv;
	struct avd_av1_stream *stream = codec->stream;
	struct avd_decoded_buffer *dst, *ref = NULL;
	struct avd_av1_bank *bank = NULL;

	dst = vb2_to_avd_decoded_buf(&run->base.bufs.dst->vb2_buf);
	if (!avd_av1_default_cdf(run->frame)) {
		ref = avd_get_ref_buf(ctx, &dst->base.vb,
				      avd_av1_ref_ts(run->frame,
						     run->frame->ref_frame_idx
							[run->frame->primary_ref_frame]));
		bank = avd_av1_ref_bank(stream, ref);
	}

	if (bank) {
		memcpy(codec->bufs.probs.cpu, bank->codec.bufs.probs_out.cpu,
		       AVD_CDFS_SIZE);
	} else if (ref && ref != dst && ref->av1_cdfs) {
		memcpy(codec->bufs.probs.cpu, ref->av1_cdfs, AVD_CDFS_SIZE);
	} else {
		avd_av1_default_coeff_probs(run->frame->quantization.base_q_idx,
					    codec->bufs.probs.cpu);
		avd_av1_set_default_cdfs(codec->bufs.probs.cpu);
	}

	/*
	 * AVD writes nothing when DISABLE_FRAME_END_UPDATE_CDF is enabled:
	 * seed the coherent output buffer so retirement preserves the input
	 * CDFs without touching the CAPTURE buffer by CPU.
	 */
	memcpy(codec->bufs.probs_out.cpu, codec->bufs.probs.cpu, AVD_CDFS_SIZE);
	run->addresses.probs_out = codec->bufs.probs_out.addr;
}

/*
 * The segment ids the frame reads as the previous ones (load_previous_segment_ids()):
 * the primary reference frame's map if that frame has the same size, else zeroes.
 * The AVD reads them whenever segmentation is on, and writes the frame's map only
 * when update_map is set; otherwise fill in the map the spec saves with the frame.
 *
 * Saved maps live in coherent driver-owned avd_buf allocations on each
 * avd_decoded_buffer rather than the CAPTURE vb2_buffer tail, keeping CPU
 * writes coherent with DMA and immune to vb2_dc_finish() cache invalidation.
 */
static void avd_av1_prepare_seg(struct avd_ctx *ctx, struct avd_av1_run *run)
{
	struct avd_av1_ctx *codec = ctx->priv;
	struct avd_av1_stream *stream = codec->stream;
	const struct v4l2_ctrl_av1_frame *frame = run->frame;
	u8 flags = frame->segmentation.flags;
	struct avd_decoded_buffer *dst, *ref = NULL;
	struct avd_av1_bank *bank = NULL;
	void *seg, *prev_seg = NULL;

	dst = vb2_to_avd_decoded_buf(&run->base.bufs.dst->vb2_buf);
	seg = dst->av1_seg.cpu;
	run->addresses.seg = dst->av1_seg.addr;

	if (frame->primary_ref_frame != AV1_PRIMARY_REF_NONE) {
		ref = avd_get_ref_buf(ctx, &dst->base.vb,
				      avd_av1_ref_ts(frame,
						     frame->ref_frame_idx
							[frame->primary_ref_frame]));
		/* avd_get_ref_buf() returns dst for a missing reference */
		/* same MiCols and MiRows, as libdav1d compares them */
		if (ref == dst ||
		    DIV_ROUND_UP(ref->av1.width + 1, 8) !=
			    DIV_ROUND_UP(frame->frame_width_minus_1 + 1, 8) ||
		    DIV_ROUND_UP(ref->av1.height + 1, 8) !=
			    DIV_ROUND_UP(frame->frame_height_minus_1 + 1, 8)) {
			ref = NULL;
		} else if (stream->nbanks > 1) {
			bank = avd_av1_ref_bank(stream, ref);
		}
	}

	if (bank && !avd_av1_writes_seg(bank->seg_flags)) {
		/* Copy into our bank: producer PP can retire during our VP. */
		memcpy(codec->bufs.prev_seg.cpu, bank->codec.bufs.saved_seg.cpu,
		       dst->av1.seg_size);
		run->addresses.prev_seg = codec->bufs.prev_seg.addr;
		prev_seg = codec->bufs.prev_seg.cpu;
	} else if (ref && ref->av1_seg.cpu &&
		   ref->av1_seg.size >= dst->av1.seg_size) {
		run->addresses.prev_seg = ref->av1_seg.addr;
		prev_seg = ref->av1_seg.cpu;
		avd_av1_note_tail_ref(ctx, dst, ref);
	} else {
		run->addresses.prev_seg = codec->bufs.no_prev_seg.addr;
	}

	if (!(flags & V4L2_AV1_SEGMENTATION_FLAG_ENABLED) ||
	    (!(flags & V4L2_AV1_SEGMENTATION_FLAG_UPDATE_MAP) && !prev_seg))
		memset(seg, 0, dst->av1.seg_size);
	else if (!(flags & V4L2_AV1_SEGMENTATION_FLAG_UPDATE_MAP))
		memcpy(seg, prev_seg, dst->av1.seg_size);

	if (stream->nbanks > 1 && !avd_av1_writes_seg(flags))
		memcpy(codec->bufs.saved_seg.cpu, seg, dst->av1.seg_size);
}

static int avd_av1_seg_size(int w, int h)
{
	/* 3 bits per 4x4 block, in rows of 128x128 superblocks (64x64 fit too) */
	return ALIGN(ALIGN(w, 128) * ALIGN(h, 128) / 128 * 3, AVD_ALIGN);
}

static int avd_color_size(int h, int w)
{
	/*
	 * in reality its dependent on quality
	 * 64 with lower quality
	 */
	return ALIGN(w, 128) * ALIGN(h, 128) / 16;
}

/*
 * A picture stores everything a later picture can inherit from it (AV1 7.20)
 * with its own CAPTURE buffer: these fields, the motion field and segment ids
 * at the buffer's tail, and the CDFs at the tail or in its bank. Later pictures
 * find it through reference_frame_ts, so refresh_frame_flags is never read;
 * V4L2_CID_APPLE_AVD_AV1_REFRESH_UNUSED tells userspace so. Keep it that way.
 */
static void update_dec_buf_info(struct avd_decoded_buffer *buf,
				const struct v4l2_ctrl_av1_sequence *seq,
				const struct v4l2_ctrl_av1_frame *frame)
{
	int i;
	buf->av1.width = frame->frame_width_minus_1;
	buf->av1.height = frame->frame_height_minus_1;
	buf->av1.upscaled_width = frame->upscaled_width;
	buf->av1.bit_depth = seq->bit_depth;
	buf->av1.frame_type = frame->frame_type;
	buf->av1.intrabc = frame->flags & V4L2_AV1_FRAME_FLAG_ALLOW_INTRABC;

	buf->av1.color_size = avd_color_size(frame->frame_width_minus_1 + 1,
					     frame->frame_height_minus_1 + 1);
	buf->av1.seg_size = avd_av1_seg_size(frame->frame_width_minus_1 + 1,
					     frame->frame_height_minus_1 + 1);

	for (i = 0; i < V4L2_AV1_TOTAL_REFS_PER_FRAME; i++)
		buf->av1.order_hints[i] = frame->order_hints[i];

	for (i = 0; i < V4L2_AV1_REFS_PER_FRAME; i++)
		buf->av1.ref_frame_idx[i] = frame->ref_frame_idx[i];
}

/*
 * The engine fetches each tile from these: bad values make it read wild
 * addresses. set_tiles() also looks each entry's tile_row and tile_col up in
 * the frame's tile_info arrays; in a conformant stream they are below
 * TileRows and TileCols (AV1 5.11.1, tile_group_obu()), and TileRows and
 * TileCols are at most MAX_TILE_ROWS and MAX_TILE_COLS (AV1 section 3).
 */
VISIBLE_IF_KUNIT int
avd_av1_check_tiles(struct device *dev, unsigned int tile_rows,
		    unsigned int tile_cols,
		    const struct v4l2_ctrl_av1_tile_group_entry *tile_group,
		    unsigned int entries, size_t payload)
{
	unsigned int tiles = tile_cols * tile_rows;
	unsigned int t;

	if (tile_rows > V4L2_AV1_MAX_TILE_ROWS ||
	    tile_cols > V4L2_AV1_MAX_TILE_COLS)
		return -EINVAL;
	if (entries < tiles) {
		dev_err_ratelimited(dev, "AV1: %u tiles but %u tile entries\n",
				    tiles, entries);
		return -EINVAL;
	}
	for (t = 0; t < tiles; t++) {
		const struct v4l2_ctrl_av1_tile_group_entry *e = &tile_group[t];

		if ((u64)e->tile_offset + e->tile_size > payload) {
			dev_err_ratelimited(dev, "AV1: tile %u at %u+%u past %zu bytes\n",
					    t, e->tile_offset, e->tile_size, payload);
			return -EINVAL;
		}
		if (e->tile_row >= tile_rows || e->tile_col >= tile_cols) {
			dev_err_ratelimited(dev, "AV1: tile %u at row %u col %u of %ux%u\n",
					    t, e->tile_row, e->tile_col,
					    tile_rows, tile_cols);
			return -EINVAL;
		}
	}
	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(avd_av1_check_tiles);

/*
 * The tiles of one dimension must cover the frame's superblocks the way
 * tile_info() lays them out (AV1 5.9.15): at least one tile, tile i starting
 * at the superblocks of the tiles before it, << sbShift, in MI units, and
 * the tile sizes adding up to the frame's superblocks. set_tiles() programs
 * each tile's start and end from these, and the work buffers are sized from
 * the tile sizes.
 */
static int avd_av1_check_tile_dim(const u32 *mi_starts, const u32 *sbs_minus_1,
				  unsigned int tiles, unsigned int max_tiles,
				  u32 mi_size, unsigned int sb_shift)
{
	u32 sbs = (mi_size + (1 << sb_shift) - 1) >> sb_shift;
	u32 start = 0;
	unsigned int i;

	if (!tiles || tiles > max_tiles)
		return -EINVAL;
	for (i = 0; i < tiles; i++) {
		if (start >= sbs || mi_starts[i] != start << sb_shift ||
		    sbs_minus_1[i] >= sbs - start)
			return -EINVAL;
		start += sbs_minus_1[i] + 1;
	}
	return start == sbs ? 0 : -EINVAL;
}

/*
 * The frame is MiCols x MiRows 4x4 blocks (AV1 5.9.9, compute_image_size()),
 * in superblocks of 16 or 32 of them (sbShift 4 or 5, AV1 5.9.15). The tile
 * whose CDFs are kept is one of the frame's tiles (AV1 6.8.14).
 */
VISIBLE_IF_KUNIT int
avd_av1_check_tile_info(struct device *dev,
			const struct v4l2_ctrl_av1_sequence *seq,
			const struct v4l2_ctrl_av1_frame *frame)
{
	const struct v4l2_av1_tile_info *t = &frame->tile_info;
	unsigned int sb_shift =
		seq->flags & V4L2_AV1_SEQUENCE_FLAG_USE_128X128_SUPERBLOCK ? 5 : 4;
	u32 mi_cols = 2 * (((u32)frame->frame_width_minus_1 + 1 + 7) >> 3);
	u32 mi_rows = 2 * (((u32)frame->frame_height_minus_1 + 1 + 7) >> 3);

	if (avd_av1_check_tile_dim(t->mi_col_starts, t->width_in_sbs_minus_1,
				   t->tile_cols, V4L2_AV1_MAX_TILE_COLS,
				   mi_cols, sb_shift) ||
	    avd_av1_check_tile_dim(t->mi_row_starts, t->height_in_sbs_minus_1,
				   t->tile_rows, V4L2_AV1_MAX_TILE_ROWS,
				   mi_rows, sb_shift)) {
		dev_err_ratelimited(dev, "AV1: %ux%u tiles do not cover the %ux%u frame\n",
				    t->tile_cols, t->tile_rows,
				    frame->frame_width_minus_1 + 1,
				    frame->frame_height_minus_1 + 1);
		return -EINVAL;
	}
	if (t->context_update_tile_id >= t->tile_cols * t->tile_rows)
		return -EINVAL;

	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(avd_av1_check_tile_info);

/*
 * Setting a larger tile-group array reallocates the control's storage and
 * frees the old one under the control lock, which the run does not otherwise
 * hold. Copy the entries under that lock; the run checks and uses the copy.
 */
static int avd_av1_copy_tile_group_buf(struct v4l2_ctrl *ctrl,
				       struct v4l2_ctrl_av1_tile_group_entry **buf,
				       unsigned int *cap, unsigned int *entries)
{
	unsigned int elems;
	size_t bytes;

	v4l2_ctrl_lock(ctrl);
	elems = ctrl->elems;
	bytes = elems * ctrl->elem_size;
	if (elems > *cap) {
		struct v4l2_ctrl_av1_tile_group_entry *tmp;

		tmp = krealloc_array(*buf, elems, ctrl->elem_size, GFP_KERNEL);
		if (!tmp) {
			v4l2_ctrl_unlock(ctrl);
			return -ENOMEM;
		}
		*buf = tmp;
		*cap = elems;
	}
	if (bytes)
		memcpy(*buf, ctrl->p_cur.p, bytes);
	*entries = elems;
	v4l2_ctrl_unlock(ctrl);
	return 0;
}

#if IS_ENABLED(CONFIG_KUNIT)
struct v4l2_ctrl_av1_tile_group_entry *
avd_av1_copy_tile_group(struct v4l2_ctrl *ctrl, unsigned int *entries)
{
	struct v4l2_ctrl_av1_tile_group_entry *copy = NULL;
	unsigned int cap = 0;

	if (avd_av1_copy_tile_group_buf(ctrl, &copy, &cap, entries))
		return NULL;
	return copy;
}
EXPORT_SYMBOL_IF_KUNIT(avd_av1_copy_tile_group);
#endif

/*
 * Only the AV1 Main profile at 4:2:0 (8 and 10 bits) decodes. A High
 * profile (4:4:4) frame is never completed: it times out and the whole
 * decoder is reset, failing every other stream's frames too. Professional
 * (4:2:2, 12-bit) has no capture format. Refuse anything but Main 4:2:0
 * when the sequence is set and again when a frame runs, so it never
 * reaches the decoder.
 */
static enum avd_image_fmt
avd_av1_seq_image_fmt(const struct v4l2_ctrl_av1_sequence *seq)
{
	/* avd_av1_validate_sequence() admits only Main profile 4:2:0. */
	return seq->bit_depth == 8 ? AVD_IMG_FMT_420_8BIT :
				     AVD_IMG_FMT_420_10BIT;
}

static int avd_av1_validate_sequence(struct avd_ctx *ctx,
				     const struct v4l2_ctrl_av1_sequence *seq)
{
	const u32 subsampling = V4L2_AV1_SEQUENCE_FLAG_SUBSAMPLING_X |
				V4L2_AV1_SEQUENCE_FLAG_SUBSAMPLING_Y;

	if (seq->seq_profile != 0)
		return -EINVAL;
	if (seq->bit_depth != 8 && seq->bit_depth != 10)
		return -EINVAL;
	if (seq->flags & V4L2_AV1_SEQUENCE_FLAG_MONO_CHROME)
		return -EINVAL; /* monochrome (4:0:0) is refused */
	if ((seq->flags & subsampling) != subsampling)
		return -EINVAL;
	if (seq->flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_ORDER_HINT) {
		if (!seq->order_hint_bits || seq->order_hint_bits > 8)
			return -EINVAL;
	} else if (seq->order_hint_bits) {
		return -EINVAL;
	}

	return 0;
}

/*
 * The map, CDFs and color data sit at the end of the CAPTURE buffer, sized by
 * the frame, so the frame must fit the CAPTURE format. So must the width it
 * is upscaled to, which goes into the header as it is and divides the scale
 * factors: superres only widens the frame, from frame_width to upscaled_width
 * (AV1 7.16), and without it the two are equal (AV1 5.9.8, superres_params()).
 *
 * The coded format bounds the buffers, not the frames in them: AV1 codes
 * frames down to 1x1 (frame size override, reference scaling). Frames under
 * 16 pixels a side do not decode; 4x4, 8x8 and 16x8 hang the firmware until
 * the frame times out and the decoder is reset. Refuse them here.
 */
#define AVD_AV1_MIN_FRAME	16

VISIBLE_IF_KUNIT int
avd_av1_check_frame_size(const struct v4l2_ctrl_av1_frame *frame, u32 width,
			 u32 height)
{
	u32 frame_width;

	if (frame->frame_width_minus_1 >= width ||
	    frame->frame_height_minus_1 >= height)
		return -EINVAL;
	if (frame->frame_width_minus_1 + 1 < AVD_AV1_MIN_FRAME ||
	    frame->frame_height_minus_1 + 1 < AVD_AV1_MIN_FRAME)
		return -EINVAL;

	frame_width = frame->frame_width_minus_1 + 1;
	if (frame->upscaled_width < frame_width ||
	    frame->upscaled_width > width)
		return -EINVAL;
	if (!(frame->flags & V4L2_AV1_FRAME_FLAG_USE_SUPERRES) &&
	    frame->upscaled_width != frame_width)
		return -EINVAL;
	/*
	 * With superres the denominator goes into the header less one; the
	 * stream codes it as 9 to 16 (AV1 5.9.8), the control core only
	 * bounds it from above.
	 */
	if ((frame->flags & V4L2_AV1_FRAME_FLAG_USE_SUPERRES) &&
	    frame->superres_denom < 9)
		return -EINVAL;

	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(avd_av1_check_frame_size);

static int avd_av1_validate_frame(const struct v4l2_ctrl_av1_frame *frame)
{
	const struct v4l2_av1_loop_restoration *lr = &frame->loop_restoration;
	unsigned int i;

	if (frame->primary_ref_frame > AV1_PRIMARY_REF_NONE)
		return -EINVAL;
	if (frame->primary_ref_frame != AV1_PRIMARY_REF_NONE) {
		s8 idx = frame->ref_frame_idx[frame->primary_ref_frame];

		if (idx < 0 || idx >= V4L2_AV1_TOTAL_REFS_PER_FRAME)
			return -EINVAL;
	}
	if (frame->flags & V4L2_AV1_FRAME_FLAG_SKIP_MODE_ALLOWED) {
		for (i = 0; i < ARRAY_SIZE(frame->skip_mode_frame); i++)
			if (frame->skip_mode_frame[i] < V4L2_AV1_REF_LAST_FRAME ||
			    frame->skip_mode_frame[i] > V4L2_AV1_REF_ALTREF_FRAME)
				return -EINVAL;
	}
	if (lr->flags & V4L2_AV1_LOOP_RESTORATION_FLAG_USES_LR) {
		if (lr->lr_unit_shift > 2 || lr->lr_uv_shift > 1)
			return -EINVAL;
	}
	for (i = 0; i < ARRAY_SIZE(lr->frame_restoration_type); i++)
		if (lr->frame_restoration_type[i] >
		    V4L2_AV1_FRAME_RESTORE_SWITCHABLE)
			return -EINVAL;

	return 0;
}

static int avd_av1_run_preamble(struct avd_ctx *ctx, struct avd_av1_run *run)
{
	struct avd_av1_stream *av1_ctx = ((struct avd_av1_ctx *)ctx->priv)->stream;
	struct v4l2_ctrl *ctrl;
	size_t dst_len, tail_len, tlb_len;
	int ret;

	avd_run_preamble(ctx, &run->base);
	if (run->base.setup_err)
		return run->base.setup_err;

	/*
	 * The checks below and the builders must see the same parameters, and
	 * the controls can be set again at any time: use copies.
	 */
	ret = avd_ctrl_copy(ctx, V4L2_CID_STATELESS_AV1_SEQUENCE,
			    &av1_ctx->params.seq, sizeof(av1_ctx->params.seq));
	if (!ret)
		ret = avd_ctrl_copy(ctx, V4L2_CID_STATELESS_AV1_FRAME,
				    &av1_ctx->params.frame,
				    sizeof(av1_ctx->params.frame));
	if (!ret)
		ret = avd_ctrl_copy(ctx, V4L2_CID_STATELESS_AV1_FILM_GRAIN,
				    &av1_ctx->params.grain,
				    sizeof(av1_ctx->params.grain));
	if (WARN_ON(ret))
		return ret;
	run->seq = &av1_ctx->params.seq;
	run->frame = &av1_ctx->params.frame;
	run->grain = &av1_ctx->params.grain;

	/* The sequence may have been set, unchecked, while another codec was selected. */
	ret = avd_av1_validate_sequence(ctx, run->seq);
	if (!ret)
		ret = avd_check_run_image_fmt(ctx,
					      avd_av1_seq_image_fmt(run->seq));
	if (ret)
		return ret;

	ret = avd_av1_check_frame_size(run->frame,
				       ctx->decoded_fmt.fmt.pix_mp.width,
				       ctx->decoded_fmt.fmt.pix_mp.height);
	/*
	 * The upscaled frame is the stored picture. Until the reference grid
	 * of a superres frame is known, its coded width must also fall on
	 * the same Interchange tile columns.
	 */
	if (!ret)
		ret = avd_check_ix_grid(ctx, run->frame->upscaled_width,
					run->frame->frame_height_minus_1 + 1);
	if (!ret)
		ret = avd_check_ix_grid(ctx, run->frame->frame_width_minus_1 + 1,
					run->frame->frame_height_minus_1 + 1);
	if (ret)
		return ret;

	/*
	 * The CDF, segmentation, skip-mode and loop-restoration builders index
	 * reference arrays and pack fixed-width bitfields from these fields,
	 * and the control framework does not range-check them.
	 */
	ret = avd_av1_validate_frame(run->frame);
	if (ret)
		return ret;

	ret = avd_av1_check_tile_info(ctx->dev->dev, run->seq, run->frame);
	if (ret)
		return ret;

	ctrl = v4l2_ctrl_find(&ctx->ctrl_hdl,
			      V4L2_CID_STATELESS_AV1_TILE_GROUP_ENTRY);
	if (WARN_ON(!ctrl))
		return -EINVAL;
	ret = avd_av1_copy_tile_group_buf(ctrl, &av1_ctx->tile_group,
					  &av1_ctx->tile_group_cap,
					  &run->tile_group_entries);
	if (ret)
		return ret;
	run->tile_group = av1_ctx->tile_group;
	run->tile_rows = run->frame->tile_info.tile_rows;
	run->tile_cols = run->frame->tile_info.tile_cols;
	ret = avd_av1_check_tiles(ctx->dev->dev, run->tile_rows, run->tile_cols,
				  run->tile_group, run->tile_group_entries,
				  vb2_get_plane_payload(&run->base.bufs.src->vb2_buf, 0));
	if (ret)
		return ret;

	dst_len = run->base.bufs.dst->vb2_buf.planes[0].length;
	tlb_len = avd_color_size(run->frame->frame_width_minus_1 + 1,
				 run->frame->frame_height_minus_1 + 1);
	tail_len = ALIGN(tlb_len, AVD_ALIGN);
	if (ALIGN_DOWN(dst_len, AVD_ALIGN) < tail_len)
		return -EINVAL;

	run->addresses.color =
		run->base.y_out + AVD_AV1_COLOR_OFFSET(dst_len, tlb_len);
	return 0;
}

/* run() has selected a free bank; retain its mappings when capacity suffices. */
static int avd_av1_alloc_work_buf(struct avd_ctx *ctx, struct avd_buf *buf,
				  size_t size)
{
	if (size && buf->cpu && buf->size >= size) {
		/* Preserve fresh-allocation contents, including hardware scratch. */
		memset(buf->cpu, 0, size);
		return 0;
	}
	return avd_buf_alloc(ctx->dev, buf, size);
}

static int avd_av1_alloc_work_bufs(struct avd_ctx *ctx, struct avd_av1_run *run)
{
	struct avd_av1_ctx *av1_ctx = ctx->priv;
	const struct v4l2_ctrl_av1_frame *frame = run->frame;
	const struct v4l2_ctrl_av1_sequence *seq = run->seq;
	const struct v4l2_av1_tile_info *tile_info = &frame->tile_info;
	int ret, max_sb_col = 0, max_sb_row = 0, i, sb_cols1 = 0, sb_cols2 = 0,
		 sb;
	int sb_shift =
		seq->flags & V4L2_AV1_SEQUENCE_FLAG_USE_128X128_SUPERBLOCK ? 1 :
									     0;
	int w = frame->frame_width_minus_1 + 1;
	int h = frame->frame_height_minus_1 + 1;
	int bit_depth = seq->bit_depth;

	if (av1_ctx->stream->nbanks > 1) {
		ret = avd_av1_alloc_work_buf(ctx, &av1_ctx->bufs.saved_seg,
				    avd_av1_seg_size(w, h));
		if (ret)
			return ret;
		ret = avd_av1_alloc_work_buf(ctx, &av1_ctx->bufs.prev_seg,
				    avd_av1_seg_size(w, h));
		if (ret)
			return ret;
	}

	for (i = 0; i < tile_info->tile_cols; i++) {
		sb = tile_info->width_in_sbs_minus_1[i] + 1;
		max_sb_col = sb > max_sb_col ? sb : max_sb_col;
		sb_cols1 += ALIGN((sb << sb_shift) * 44, 128);
		/* wrong alignment? */
		sb_cols2 += ALIGN((sb << sb_shift) * 12, 128);
	}

	max_sb_col <<= sb_shift;

	ret = avd_av1_alloc_work_buf(ctx, &av1_ctx->bufs.mv_above_info, max_sb_col * 80);
	if (ret)
		return ret;

	/* first frame this is always much smaller */
	ret = avd_av1_alloc_work_buf(ctx, &av1_ctx->bufs.above_info, max_sb_col * 400);
	if (ret)
		return ret;

	ret = avd_av1_alloc_work_buf(ctx, &av1_ctx->bufs.lf_above_info, sb_cols1);
	if (ret)
		return ret;

	ret = avd_av1_alloc_work_buf(ctx, &av1_ctx->bufs.ip_above,
			    max_sb_col * bit_depth * 22);
	if (ret)
		return ret;

	ret = avd_av1_alloc_work_buf(ctx, &av1_ctx->bufs.lf_above,
			    ALIGN(ALIGN(w, 8) * bit_depth * 2 +
					  tile_info->tile_cols * bit_depth * 16,
				  128));
	if (ret)
		return ret;

	ret = avd_av1_alloc_work_buf(ctx, &av1_ctx->bufs.rf_above_info, sb_cols2);
	if (ret)
		return ret;

	/* zeroes, read as the previous segment ids when no reference has them */
	if (av1_ctx->bufs.no_prev_seg.size < avd_av1_seg_size(w, h)) {
		ret = avd_av1_alloc_work_buf(ctx, &av1_ctx->bufs.no_prev_seg,
				    avd_av1_seg_size(w, h));
		if (ret)
			return ret;
	}

	/* this is not a mistake, but im not sure why */
	if (tile_info->tile_cols > 1) {
		for (i = 0; i < tile_info->tile_rows; i++) {
			sb = tile_info->height_in_sbs_minus_1[i] + 1;
			max_sb_row = sb > max_sb_row ? sb : max_sb_row;
		}

		max_sb_row = max_sb_row << sb_shift;

		ret = avd_av1_alloc_work_buf(ctx, &av1_ctx->bufs.lf_left_info,
				    max_sb_row * 72);
		if (ret)
			return ret;

		/*
		 * they all share the pattern of max_sb_row * something where
		 * something is a block of luma and chroma aligned to
		 * something. Depending on the height, the last
		 * (or second last??) block has a different size from the
		 * rest.
		 *
		 * I counted blocks as luma or chroma with padding until it
		 * changes to the other
		 */
		ret = avd_av1_alloc_work_buf(ctx, &av1_ctx->bufs.lf_left,
				    (max_sb_row * 72 + 1) * 2 * bit_depth);
		if (ret)
			return ret;

		ret = avd_av1_alloc_work_buf(ctx, &av1_ctx->bufs.sr_left,
				    max_sb_row * bit_depth * (53 + 52));
		if (ret)
			return ret;

		ret = avd_av1_alloc_work_buf(
			ctx, &av1_ctx->bufs.rf_left,
			max_sb_row * bit_depth *
				(192 + 96 + (bit_depth > 8 ? 12 : 0)));
		if (ret)
			return ret;

		ret = avd_av1_alloc_work_buf(ctx, &av1_ctx->bufs.rf_left_info,
				    max_sb_row * 24);
		if (ret)
			return ret;
	}

	return 0;
}

static int avd_av1_alloc_buf_state(struct avd_ctx *ctx,
				   struct avd_decoded_buffer *dst,
				   int width, int height)
{
	size_t seg_size = avd_av1_seg_size(width, height);
	int ret;

	if (!dst->av1_cdfs) {
		dst->av1_cdfs = kzalloc_obj(*dst->av1_cdfs);
		if (!dst->av1_cdfs)
			return -ENOMEM;
	}

	if (!dst->av1_seg.cpu || dst->av1_seg.size < seg_size) {
		ret = avd_buf_alloc(ctx->dev, &dst->av1_seg, seg_size);
		if (ret)
			return ret;
	}

	return 0;
}

static int avd_av1_run(struct avd_ctx *ctx)
{
	struct avd_av1_run run = {};
	struct avd_av1_stream *av1_ctx = ((struct avd_av1_ctx *)ctx->priv)->stream;
	struct avd_av1_bank *bank = NULL;
	struct avd_decoded_buffer *dst;
	int ret;

	ret = avd_av1_run_preamble(ctx, &run);
	if (ret) {
		avd_run_postamble(ctx, &run.base);
		goto out;
	}

	dst = vb2_to_avd_decoded_buf(&run.base.bufs.dst->vb2_buf);
	if (av1_ctx->nbanks > 1) {
		for (unsigned int i = 0; i < av1_ctx->nbanks; i++)
			if (!av1_ctx->bank[i].busy) {
				bank = &av1_ctx->bank[i];
				break;
			}
		if (!bank) {
			avd_run_postamble(ctx, &run.base);
			ret = -EBUSY;
			goto out;
		}
	} else {
		bank = &av1_ctx->bank[0];
	}

	ret = avd_av1_alloc_buf_state(ctx, dst,
				      run.frame->frame_width_minus_1 + 1,
				      run.frame->frame_height_minus_1 + 1);
	if (ret) {
		avd_run_postamble(ctx, &run.base);
		goto out;
	}

	if (av1_ctx->nbanks > 1) {
		av1_ctx->b = bank;
		smp_store_release(&ctx->priv, &bank->codec);
		WRITE_ONCE(bank->prepared, false);
		WRITE_ONCE(bank->vp_done, false);
		WRITE_ONCE(bank->busy, true);
		bank->dst = dst;
		bank->num_tail_refs = 0;
		bank->timestamp = run.base.bufs.src->vb2_buf.timestamp;
		bank->flags = run.frame->flags;
		bank->width = run.frame->frame_width_minus_1;
		bank->height = run.frame->frame_height_minus_1;
		bank->seg_flags = run.frame->segmentation.flags;
		dst->bank = bank - av1_ctx->bank + 1;
	} else {
		av1_ctx->b = bank;
		bank->dst = dst;
		dst->bank = 1;
	}

	ret = avd_init_job(ctx, AVD_CODEC_AV1,
			   run.tile_cols * run.tile_rows + 1);
	if (ret) {
		avd_run_postamble(ctx, &run.base);
		goto out;
	}

	ret = avd_av1_alloc_work_bufs(ctx, &run);
	if (ret) {
		avd_run_postamble(ctx, &run.base);
		goto out;
	}

	update_dec_buf_info(dst, run.seq, run.frame);

	avd_av1_prepare_prob(ctx, &run);
	avd_av1_prepare_seg(ctx, &run);

	set_header(ctx, &run);
	set_tiles(ctx, &run);
	if (av1_ctx->nbanks > 1) {
		ctx->job_fifo = av1_ctx->b->codec.bufs.inst.addr;
		smp_store_release(&av1_ctx->b->prepared, true);
	}

	avd_run_postamble(ctx, &run.base);

	ret = avd_submit_job(ctx);
out:
	return ret;
}


/*
 * VP writes probs_out, independently of PP reconstruction. The queue executes
 * dma_rmb() before this callback. Publish coherent output, never read a live
 * CAPTURE tail. PP still owns the bank and all buffer/request lifetimes.
 */
static void avd_av1_vp_done(struct avd_ctx *ctx, struct vb2_v4l2_buffer *dst)
{
	struct avd_av1_stream *stream = ((struct avd_av1_ctx *)ctx->priv)->stream;
	struct avd_decoded_buffer *buf = vb2_to_avd_decoded_buf(&dst->vb2_buf);
	struct avd_av1_bank *bank = avd_av1_ref_bank(stream, buf);

	if (bank)
		smp_store_release(&bank->vp_done, true);
}

static void avd_av1_done(struct avd_ctx *ctx, struct vb2_v4l2_buffer *src,
			 struct vb2_v4l2_buffer *dst, enum vb2_buffer_state result)
{
	struct avd_av1_stream *av1_ctx = ((struct avd_av1_ctx *)ctx->priv)->stream;
	struct avd_decoded_buffer *buf = vb2_to_avd_decoded_buf(&dst->vb2_buf);

	if (buf->bank && buf->bank <= av1_ctx->nbanks) {
		struct avd_av1_bank *bank = &av1_ctx->bank[buf->bank - 1];

		if (bank->dst == buf) {
			if (result == VB2_BUF_STATE_DONE) {
				dma_rmb();
				if (buf->av1_cdfs &&
				    bank->codec.bufs.probs_out.cpu)
					memcpy(buf->av1_cdfs,
					       bank->codec.bufs.probs_out.cpu,
					       AVD_CDFS_SIZE);
			}
			WRITE_ONCE(bank->busy, false);
			WRITE_ONCE(bank->dst, NULL);
		}
		buf->bank = 0;
	}
}

static int avd_av1_alloc_bufs(struct avd_ctx *ctx, struct avd_av1_bank *bank)
{
	struct avd_dev *avd = ctx->dev;
	int ret;

	ret = avd_buf_alloc(avd, &bank->codec.bufs.inst, ctx->fifo_size);
	if (ret)
		return ret;

	/* no m1 to worry about :) */
	ret = avd_buf_alloc(avd, &bank->codec.bufs.pipe_state, 0x200);
	if (ret)
		return ret;

	ret = avd_buf_alloc(avd, &bank->codec.bufs.probs,
			    sizeof(struct avd_av1_cdfs));
	if (ret)
		return ret;

	ret = avd_buf_alloc(avd, &bank->codec.bufs.probs_out, AVD_CDFS_SIZE);
	if (ret)
		return ret;

	return 0;
}

static void avd_av1_free(struct avd_ctx *ctx, struct avd_av1_stream *av1_ctx)
{
	struct avd_dev *avd = ctx->dev;

	for (unsigned int i = 0; i < av1_ctx->nbanks; i++) {
		struct avd_av1_bank *bank = &av1_ctx->bank[i];

		avd_buf_free(avd, &bank->codec.bufs.above_info);
		avd_buf_free(avd, &bank->codec.bufs.rf_above_info);
		avd_buf_free(avd, &bank->codec.bufs.az_above);
		avd_buf_free(avd, &bank->codec.bufs.ip_above);
		avd_buf_free(avd, &bank->codec.bufs.lf_above);
		avd_buf_free(avd, &bank->codec.bufs.lf_above_info);
		avd_buf_free(avd, &bank->codec.bufs.lf_left);
		avd_buf_free(avd, &bank->codec.bufs.lf_left_info);
		avd_buf_free(avd, &bank->codec.bufs.sr_left);
		avd_buf_free(avd, &bank->codec.bufs.rf_left);
		avd_buf_free(avd, &bank->codec.bufs.rf_left_info);
		avd_buf_free(avd, &bank->codec.bufs.no_prev_seg);
		avd_buf_free(avd, &bank->codec.bufs.mv_above_info);

		avd_buf_free(avd, &bank->codec.bufs.pipe_state);
		avd_buf_free(avd, &bank->codec.bufs.inst);
		avd_buf_free(avd, &bank->codec.bufs.probs);
		avd_buf_free(avd, &bank->codec.bufs.probs_out);
		avd_buf_free(avd, &bank->codec.bufs.saved_seg);
		avd_buf_free(avd, &bank->codec.bufs.prev_seg);
	}
	kfree(av1_ctx->tile_group);
	kfree(av1_ctx);
}

static void avd_av1_stop(struct avd_ctx *ctx)
{
	avd_av1_free(ctx, ((struct avd_av1_ctx *)ctx->priv)->stream);
	ctx->priv = NULL;
	ctx->max_frames = 1;
}

static int avd_av1_start(struct avd_ctx *ctx)
{
	struct avd_av1_stream *av1_ctx;
	int ret;

	av1_ctx = kzalloc(sizeof(*av1_ctx), GFP_KERNEL);
	if (!av1_ctx)
		return -ENOMEM;

	av1_ctx->nbanks = avd_qfw_has_vp_done(ctx->dev) ?
		avd_qfw_picture_banks(ctx->dev, AVD_CODEC_AV1) : 1;
	av1_ctx->b = &av1_ctx->bank[0];
	for (unsigned int i = 0; i < av1_ctx->nbanks; i++) {
		av1_ctx->bank[i].codec.stream = av1_ctx;
		ret = avd_av1_alloc_bufs(ctx, &av1_ctx->bank[i]);
		if (ret)
			goto err_free_ctx;
	}
	ctx->max_frames = av1_ctx->nbanks;
	/* Readiness must never see partially allocated bank storage. */
	smp_store_release(&ctx->priv, &av1_ctx->bank[0].codec);
	return 0;

err_free_ctx:
	avd_av1_free(ctx, av1_ctx);
	return ret;
}

static enum avd_image_fmt avd_av1_get_image_fmt(struct avd_ctx *ctx,
						struct v4l2_ctrl *ctrl)
{
	if (ctrl->id != V4L2_CID_STATELESS_AV1_SEQUENCE)
		return AVD_IMG_FMT_ANY;

	return avd_av1_seq_image_fmt(ctrl->p_new.p_av1_sequence);
}

static unsigned int avd_av1_pp_kicks(struct avd_ctx *ctx)
{
	struct avd_av1_ctx *priv = ctx->priv;

	return max_t(u32, priv->submit_num, 1);
}

static void avd_av1_submit(struct avd_ctx *ctx)
{
	struct avd_av1_ctx *av1_ctx = ctx->priv;
	struct avd_dev *avd = ctx->dev;

	writel(AVD_OP_EXEC |
		       AVD_OP_EXEC_FLAG_START_REV4(avd->variant->revision ==
						   4) |
		       AVD_OP_EXEC_FIFO_IDX(ctx->fifo_idx) |
		       AVD_OP_EXEC_FIFO_MASK(avd->variant->fifo_slots),
	       avd->ctrl + avd->variant->submit_offset);
	for (u32 i = 1; i < av1_ctx->submit_num; i++) {
		writel(AVD_OP_EXEC | AVD_OP_EXEC_FIFO_IDX(ctx->fifo_idx) |
			       AVD_OP_EXEC_FIFO_MASK(avd->variant->fifo_slots),
		       avd->ctrl + avd->variant->submit_offset);
	}
}

static void avd_av1_adjust_decoded_fmt(struct avd_ctx *ctx,
				       struct v4l2_pix_format_mplane *pix_mp)
{
	/* Keep the motion-field region aligned after compressed storage. */
	pix_mp->plane_fmt[0].sizeimage =
		ALIGN(pix_mp->plane_fmt[0].sizeimage, AVD_ALIGN);
	pix_mp->plane_fmt[0].sizeimage +=
		ALIGN(avd_color_size(pix_mp->width, pix_mp->height), AVD_ALIGN);
}

/*
 * Frames in flight may still read @dst as a reference. With banks, PP writes
 * its pixels after theirs, in submission order, and avd_av1_ready() holds the
 * picture while a busy bank reads its tail. Check the tail again here: the
 * job may be a retry, and the pin wait still covers a busy tail.
 */
static bool avd_av1_dst_reuse_ordered(struct avd_ctx *ctx,
				      const struct avd_decoded_buffer *dst)
{
	/* Pairs with the release of ctx->priv in avd_av1_run() and _start(). */
	struct avd_av1_ctx *codec = smp_load_acquire(&ctx->priv);

	return codec && codec->stream->nbanks > 1 &&
	       !avd_av1_tail_busy(codec->stream, dst);
}

static int avd_av1_try_ctrl(struct avd_ctx *ctx, struct v4l2_ctrl *ctrl)
{
	struct vb2_queue *vq;
	int ret;

	if (ctrl->id == V4L2_CID_STATELESS_AV1_SEQUENCE)
		return avd_av1_validate_sequence(ctx,
						 ctrl->p_new.p_av1_sequence);
	/* width should also be > 8 */
	if (ctrl->id != V4L2_CID_STATELESS_AV1_FRAME)
		return 0;

	ret = avd_av1_validate_frame(ctrl->p_new.p_av1_frame);
	if (ret)
		return ret;

	/*
	 * The CAPTURE format is fixed while its buffers are allocated: a frame
	 * that does not fit them cannot be decoded, as the run finds too.
	 * Before that the format may still be set to the stream's.
	 */
	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (vb2_is_busy(vq))
		return avd_av1_check_frame_size(ctrl->p_new.p_av1_frame,
						ctx->decoded_fmt.fmt.pix_mp.width,
						ctx->decoded_fmt.fmt.pix_mp.height);
	return 0;
}

const struct avd_coded_fmt_ops avd_av1_fmt_ops = {
	.adjust_decoded_fmt = avd_av1_adjust_decoded_fmt,
	.start = avd_av1_start,
	.stop = avd_av1_stop,
	.run = avd_av1_run,
	.done = avd_av1_done,
	.vp_done = avd_av1_vp_done,
	.ready = avd_av1_ready,
	.dst_reuse_ordered = avd_av1_dst_reuse_ordered,
	.submit = avd_av1_submit,
	.pp_kicks = avd_av1_pp_kicks,
	.try_ctrl = avd_av1_try_ctrl,
	.get_image_fmt = avd_av1_get_image_fmt,
};

#if IS_ENABLED(CONFIG_KUNIT)
struct avd_av1_kunit_mem {
	dma_addr_t dma;
	void *vaddr;
};

static void *avd_av1_kunit_cookie(struct vb2_buffer *vb, void *buf_priv)
{
	struct avd_av1_kunit_mem *mem = buf_priv;

	return &mem->dma;
}

static void *avd_av1_kunit_vaddr(struct vb2_buffer *vb, void *buf_priv)
{
	struct avd_av1_kunit_mem *mem = buf_priv;

	return mem->vaddr;
}

static const struct vb2_mem_ops avd_av1_kunit_mem_ops = {
	.cookie = avd_av1_kunit_cookie,
	.vaddr = avd_av1_kunit_vaddr,
};

int avd_av1_kunit_preamble_addrs(u32 dst_len, dma_addr_t y_out,
				 dma_addr_t *color)
{
	static const struct v4l2_ctrl_config seq_cfg = {
		.id = V4L2_CID_STATELESS_AV1_SEQUENCE,
	};
	static const struct v4l2_ctrl_config frame_cfg = {
		.id = V4L2_CID_STATELESS_AV1_FRAME,
	};
	static const struct v4l2_ctrl_config tile_cfg = {
		.id = V4L2_CID_STATELESS_AV1_TILE_GROUP_ENTRY,
		.dims = { V4L2_AV1_MAX_TILE_COUNT },
	};
	static const struct v4l2_ctrl_config grain_cfg = {
		.id = V4L2_CID_STATELESS_AV1_FILM_GRAIN,
	};
	static const struct avd_variant variant = {
		.revision = 4,
		.quirks = AVD_QUIRK_LSR,
		.capabilities = BIT(AVD_CODEC_AV1),
	};
	struct avd_av1_kunit_mem src_mem, dst_mem;
	struct avd_decoded_buffer *dst = NULL;
	struct v4l2_m2m_buffer *src = NULL;
	struct v4l2_m2m_ctx *m2m = NULL;
	struct avd_av1_stream *stream = NULL;
	struct avd_av1_ctx *av1_ctx = NULL;
	struct avd_dev *avd = NULL;
	struct avd_ctx *ctx = NULL;
	struct avd_av1_run run = {};
	struct v4l2_ctrl *sctrl, *fctrl, *tctrl, *gctrl;
	struct v4l2_ctrl_av1_sequence *seq;
	struct v4l2_ctrl_av1_frame *frame;
	struct v4l2_ctrl_av1_tile_group_entry *tiles;
	u8 payload[4] = {};
	int ret;

	avd = kzalloc_obj(*avd);
	ctx = kzalloc_obj(*ctx);
	m2m = kzalloc_obj(*m2m);
	stream = kzalloc_obj(*stream);
	av1_ctx = kzalloc_obj(*av1_ctx);
	src = kzalloc_obj(*src);
	dst = kzalloc_obj(*dst);
	if (!avd || !ctx || !m2m || !stream || !av1_ctx || !src || !dst) {
		ret = -ENOMEM;
		goto out;
	}

	avd->variant = &variant;
	avd->capabilities = BIT(AVD_CODEC_AV1);
	av1_ctx->stream = stream;
	ctx->dev = avd;
	ctx->priv = av1_ctx;
	ctx->fh.m2m_ctx = m2m;
	ctx->coded_fmt_desc = avd_find_coded_fmt_desc(ctx,
						      V4L2_PIX_FMT_AV1_FRAME);
	if (!ctx->coded_fmt_desc) {
		ret = -EINVAL;
		goto out;
	}
	ctx->coded_fmt.fmt.pix_mp.width = 1920;
	ctx->coded_fmt.fmt.pix_mp.height = 1080;
	ctx->decoded_fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
	ctx->decoded_fmt.fmt.pix_mp.width = 1920;
	ctx->decoded_fmt.fmt.pix_mp.height = 1080;
	ctx->decoded_fmt.fmt.pix_mp.plane_fmt[0].bytesperline = 1920;
	ctx->image_fmt = AVD_IMG_FMT_420_8BIT;
	fill_comp(&ctx->comp, AVD_IMG_FMT_420_8BIT, 1920, 1080);
	ctx->fifo_size = avd_fifo_size(1920, 1080);
	spin_lock_init(&ctx->ref_lock);
	INIT_LIST_HEAD(&ctx->refs);
	init_waitqueue_head(&ctx->ref_wait);

	INIT_LIST_HEAD(&m2m->out_q_ctx.rdy_queue);
	INIT_LIST_HEAD(&m2m->cap_q_ctx.rdy_queue);
	spin_lock_init(&m2m->out_q_ctx.rdy_spinlock);
	spin_lock_init(&m2m->cap_q_ctx.rdy_spinlock);
	m2m->out_q_ctx.q.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	m2m->out_q_ctx.q.mem_ops = &avd_av1_kunit_mem_ops;
	m2m->cap_q_ctx.q.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	m2m->cap_q_ctx.q.mem_ops = &avd_av1_kunit_mem_ops;

	src_mem = (struct avd_av1_kunit_mem){
		.dma = 0x110000000ULL,
		.vaddr = payload,
	};
	dst_mem = (struct avd_av1_kunit_mem){
		.dma = y_out,
		.vaddr = NULL,
	};

	src->vb.vb2_buf.vb2_queue = &m2m->out_q_ctx.q;
	src->vb.vb2_buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src->vb.vb2_buf.num_planes = 1;
	src->vb.vb2_buf.planes[0].mem_priv = &src_mem;
	src->vb.vb2_buf.planes[0].length = sizeof(payload);
	src->vb.vb2_buf.planes[0].bytesused = sizeof(payload);

	dst->base.vb.vb2_buf.vb2_queue = &m2m->cap_q_ctx.q;
	dst->base.vb.vb2_buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst->base.vb.vb2_buf.num_planes = 1;
	dst->base.vb.vb2_buf.planes[0].mem_priv = &dst_mem;
	dst->base.vb.vb2_buf.planes[0].length = dst_len;

	v4l2_m2m_buf_queue(m2m, &src->vb);
	v4l2_m2m_buf_queue(m2m, &dst->base.vb);

	v4l2_ctrl_handler_init(&ctx->ctrl_hdl, 4);
	sctrl = v4l2_ctrl_new_custom(&ctx->ctrl_hdl, &seq_cfg, NULL);
	fctrl = v4l2_ctrl_new_custom(&ctx->ctrl_hdl, &frame_cfg, NULL);
	tctrl = v4l2_ctrl_new_custom(&ctx->ctrl_hdl, &tile_cfg, NULL);
	gctrl = v4l2_ctrl_new_custom(&ctx->ctrl_hdl, &grain_cfg, NULL);
	if (ctx->ctrl_hdl.error || !sctrl || !fctrl || !tctrl || !gctrl) {
		ret = ctx->ctrl_hdl.error ?: -EINVAL;
		goto out_ctrls;
	}

	seq = sctrl->p_cur.p_av1_sequence;
	seq->bit_depth = 8;
	seq->flags = V4L2_AV1_SEQUENCE_FLAG_SUBSAMPLING_X |
		     V4L2_AV1_SEQUENCE_FLAG_SUBSAMPLING_Y;

	frame = fctrl->p_cur.p_av1_frame;
	frame->frame_width_minus_1 = 1919;
	frame->frame_height_minus_1 = 1079;
	frame->upscaled_width = 1920;
	frame->primary_ref_frame = AV1_PRIMARY_REF_NONE;
	frame->tile_info.tile_cols = 1;
	frame->tile_info.tile_rows = 1;
	frame->tile_info.width_in_sbs_minus_1[0] = 29;
	frame->tile_info.height_in_sbs_minus_1[0] = 16;

	tiles = tctrl->p_cur.p_av1_tile_group_entry;
	tiles[0].tile_offset = 0;
	tiles[0].tile_size = sizeof(payload);
	tiles[0].tile_row = 0;
	tiles[0].tile_col = 0;

	ret = avd_av1_run_preamble(ctx, &run);
	if (!ret)
		*color = run.addresses.color;
	kfree(run.tile_group);

out_ctrls:
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
out:
	kfree(dst);
	kfree(src);
	kfree(av1_ctx);
	kfree(stream);
	kfree(m2m);
	kfree(ctx);
	kfree(avd);
	return ret;
}
EXPORT_SYMBOL_IF_KUNIT(avd_av1_kunit_preamble_addrs);

static bool avd_av1_kunit_mem_is(const void *buf, u8 val, size_t len)
{
	const u8 *p = buf;
	size_t i;

	for (i = 0; i < len; i++) {
		if (p[i] != val)
			return false;
	}
	return true;
}

static bool avd_av1_kunit_addr_in_capture(dma_addr_t addr, dma_addr_t base,
					  size_t len)
{
	return addr >= base && addr < base + len;
}

int avd_av1_kunit_noncoherent_state(unsigned int nbanks,
				    struct avd_av1_kunit_state_result *res)
{
	const int width = 128, height = 128;
	const size_t seg_size = avd_av1_seg_size(width, height);
	const size_t cap_size = SZ_64K;
	struct avd_av1_kunit_mem dst_mem[3];
	struct avd_decoded_buffer *dst[3] = {};
	struct vb2_v4l2_buffer *src = NULL;
	struct vb2_queue *cap_q = NULL;
	struct avd_av1_stream *stream = NULL;
	struct avd_dev *avd = NULL;
	struct avd_ctx *ctx = NULL;
	struct avd_frame *building = NULL;
	struct v4l2_ctrl_av1_sequence seq = {
		.bit_depth = 8,
		.flags = V4L2_AV1_SEQUENCE_FLAG_SUBSAMPLING_X |
			 V4L2_AV1_SEQUENCE_FLAG_SUBSAMPLING_Y,
	};
	struct v4l2_ctrl_av1_frame *frame = NULL;
	struct avd_av1_run run = {};
	u8 *cap_buf[3] = {};
	void *seg_backing[3] = {};
	void *bank_probs[2] = {};
	void *bank_probs_out[2] = {};
	void *bank_no_prev_seg[2] = {};
	void *bank_saved_seg[2] = {};
	void *bank_prev_seg[2] = {};
	unsigned int i;
	int ret = 0;

	memset(res, 0, sizeof(*res));
	if (!nbanks || nbanks > 2)
		return -EINVAL;

	avd = kzalloc_obj(*avd);
	ctx = kzalloc_obj(*ctx);
	cap_q = kzalloc_obj(*cap_q);
	stream = kzalloc_obj(*stream);
	src = kzalloc_obj(*src);
	building = kzalloc_obj(*building);
	frame = kzalloc_obj(*frame);
	if (!avd || !ctx || !cap_q || !stream || !src || !building || !frame) {
		ret = -ENOMEM;
		goto out;
	}

	for (i = 0; i < ARRAY_SIZE(dst); i++) {
		dst[i] = kzalloc_obj(*dst[i]);
		cap_buf[i] = kmalloc(cap_size, GFP_KERNEL);
		seg_backing[i] = kzalloc(seg_size, GFP_KERNEL);
		if (!dst[i] || !cap_buf[i] || !seg_backing[i]) {
			ret = -ENOMEM;
			goto out;
		}
		dst[i]->av1_cdfs = kzalloc_obj(*dst[i]->av1_cdfs);
		if (!dst[i]->av1_cdfs) {
			ret = -ENOMEM;
			goto out;
		}
		memset(cap_buf[i], 0xa5, cap_size);
		dst[i]->av1_seg.cpu = seg_backing[i];
		dst[i]->av1_seg.addr = 0x300000000ULL + i * 0x100000ULL;
		dst[i]->av1_seg.size = seg_size;
	}

	for (i = 0; i < nbanks; i++) {
		struct avd_av1_bank *b = &stream->bank[i];

		bank_probs[i] = kzalloc(AVD_CDFS_SIZE, GFP_KERNEL);
		bank_probs_out[i] = kzalloc(AVD_CDFS_SIZE, GFP_KERNEL);
		bank_no_prev_seg[i] = kzalloc(seg_size, GFP_KERNEL);
		bank_saved_seg[i] = kzalloc(seg_size, GFP_KERNEL);
		bank_prev_seg[i] = kzalloc(seg_size, GFP_KERNEL);
		if (!bank_probs[i] || !bank_probs_out[i] ||
		    !bank_no_prev_seg[i] || !bank_saved_seg[i] ||
		    !bank_prev_seg[i]) {
			ret = -ENOMEM;
			goto out;
		}
		b->codec.stream = stream;
		b->codec.bufs.probs.cpu = bank_probs[i];
		b->codec.bufs.probs.addr = 0x200000000ULL + i * 0x100000ULL;
		b->codec.bufs.probs.size = AVD_CDFS_SIZE;
		b->codec.bufs.probs_out.cpu = bank_probs_out[i];
		b->codec.bufs.probs_out.addr = 0x210000000ULL + i * 0x100000ULL;
		b->codec.bufs.probs_out.size = AVD_CDFS_SIZE;
		b->codec.bufs.no_prev_seg.cpu = bank_no_prev_seg[i];
		b->codec.bufs.no_prev_seg.addr = 0x220000000ULL + i * 0x100000ULL;
		b->codec.bufs.no_prev_seg.size = seg_size;
		b->codec.bufs.saved_seg.cpu = bank_saved_seg[i];
		b->codec.bufs.saved_seg.addr = 0x230000000ULL + i * 0x100000ULL;
		b->codec.bufs.saved_seg.size = seg_size;
		b->codec.bufs.prev_seg.cpu = bank_prev_seg[i];
		b->codec.bufs.prev_seg.addr = 0x240000000ULL + i * 0x100000ULL;
		b->codec.bufs.prev_seg.size = seg_size;
	}

	stream->nbanks = nbanks;
	stream->b = &stream->bank[0];
	ctx->dev = avd;
	ctx->priv = &stream->bank[0].codec;
	spin_lock_init(&ctx->ref_lock);
	init_waitqueue_head(&ctx->ref_wait);
	INIT_LIST_HEAD(&ctx->refs);

	cap_q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	cap_q->mem_ops = &avd_av1_kunit_mem_ops;
	cap_q->drv_priv = ctx;
	cap_q->non_coherent_mem = 1;

	for (i = 0; i < ARRAY_SIZE(dst); i++) {
		dst_mem[i] = (struct avd_av1_kunit_mem){
			.dma = 0x100000000ULL + i * 0x1000000ULL,
			.vaddr = cap_buf[i],
		};
		dst[i]->base.vb.vb2_buf.vb2_queue = cap_q;
		dst[i]->base.vb.vb2_buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		dst[i]->base.vb.vb2_buf.num_planes = 1;
		dst[i]->base.vb.vb2_buf.planes[0].mem_priv = &dst_mem[i];
		dst[i]->base.vb.vb2_buf.planes[0].length = cap_size;
		dst[i]->base.vb.vb2_buf.timestamp = 1000 + i;
	}

	building->ctx = ctx;
	avd->building = building;

	/*
	 * Frame 0: keyframe with UPDATE_CDF and segmentation ENABLED|UPDATE_MAP.
	 * Hardware writes probs_out and seg to coherent driver buffers.
	 */
	frame->frame_type = V4L2_AV1_KEY_FRAME;
	frame->primary_ref_frame = AV1_PRIMARY_REF_NONE;
	frame->frame_width_minus_1 = width - 1;
	frame->frame_height_minus_1 = height - 1;
	frame->upscaled_width = width;
	frame->segmentation.flags = V4L2_AV1_SEGMENTATION_FLAG_ENABLED |
				    V4L2_AV1_SEGMENTATION_FLAG_UPDATE_MAP;
	for (i = 0; i < V4L2_AV1_REFS_PER_FRAME; i++)
		frame->ref_frame_idx[i] = -1;

	avd_ref_publish(ctx, dst[0], 1000);
	update_dec_buf_info(dst[0], &seq, frame);
	stream->bank[0].dst = dst[0];
	stream->bank[0].busy = nbanks > 1;
	stream->bank[0].prepared = nbanks > 1;
	stream->bank[0].seg_flags = frame->segmentation.flags;
	dst[0]->bank = 1;

	memset(&run, 0, sizeof(run));
	run.seq = &seq;
	run.frame = frame;
	run.base.bufs.dst = &dst[0]->base.vb;
	run.base.y_out = dst_mem[0].dma;
	avd_av1_prepare_prob(ctx, &run);
	avd_av1_prepare_seg(ctx, &run);

	res->probs_out_off_capture =
		run.addresses.probs_out == stream->bank[0].codec.bufs.probs_out.addr &&
		!avd_av1_kunit_addr_in_capture(run.addresses.probs_out,
					       dst_mem[0].dma, cap_size);
	res->seg_off_capture =
		run.addresses.seg == dst[0]->av1_seg.addr &&
		!avd_av1_kunit_addr_in_capture(run.addresses.seg,
					       dst_mem[0].dma, cap_size);
	res->dst_cap_untouched = avd_av1_kunit_mem_is(cap_buf[0], 0xa5, cap_size);

	/* Simulate hardware writing updated CDFs and segment map. */
	memset(stream->bank[0].codec.bufs.probs_out.cpu, 0x6c, AVD_CDFS_SIZE);
	memset(dst[0]->av1_seg.cpu, 0x5a, seg_size);

	avd_av1_done(ctx, src, &dst[0]->base.vb, VB2_BUF_STATE_DONE);
	avd_frame_put_refs(building);
	/* Simulate vb2_dc_finish() invalidating (dc ivac) CAPTURE cache lines. */
	memset(cap_buf[0], 0x00, cap_size);
	/* Also poison bank probs_out to prove Frame 1 reads retired dst[0] state. */
	memset(stream->bank[0].codec.bufs.probs_out.cpu, 0x11, AVD_CDFS_SIZE);

	/*
	 * Frame 1: inter frame referencing retired dst[0] with
	 * DISABLE_FRAME_END_UPDATE_CDF and segmentation ENABLED without UPDATE_MAP.
	 */
	memset(frame, 0, sizeof(*frame));
	frame->frame_type = V4L2_AV1_INTER_FRAME;
	frame->primary_ref_frame = 0;
	frame->ref_frame_idx[0] = 0;
	frame->reference_frame_ts[0] = 1000;
	frame->frame_width_minus_1 = width - 1;
	frame->frame_height_minus_1 = height - 1;
	frame->upscaled_width = width;
	frame->flags = V4L2_AV1_FRAME_FLAG_DISABLE_FRAME_END_UPDATE_CDF;
	frame->segmentation.flags = V4L2_AV1_SEGMENTATION_FLAG_ENABLED;

	avd_ref_publish(ctx, dst[1], 1001);
	update_dec_buf_info(dst[1], &seq, frame);
	stream->bank[0].dst = dst[1];
	stream->bank[0].busy = nbanks > 1;
	stream->bank[0].prepared = nbanks > 1;
	stream->bank[0].seg_flags = frame->segmentation.flags;
	dst[1]->bank = 1;

	memset(&run, 0, sizeof(run));
	run.seq = &seq;
	run.frame = frame;
	run.base.bufs.dst = &dst[1]->base.vb;
	run.base.y_out = dst_mem[1].dma;
	avd_av1_prepare_prob(ctx, &run);
	avd_av1_prepare_seg(ctx, &run);

	res->updated_cdf_survived =
		avd_av1_kunit_mem_is(stream->bank[0].codec.bufs.probs.cpu, 0x6c,
				     AVD_CDFS_SIZE) &&
		avd_av1_kunit_mem_is(stream->bank[0].codec.bufs.probs_out.cpu,
				     0x6c, AVD_CDFS_SIZE);
	res->hw_seg_copied =
		run.addresses.prev_seg == dst[0]->av1_seg.addr &&
		run.addresses.seg == dst[1]->av1_seg.addr &&
		avd_av1_kunit_mem_is(dst[1]->av1_seg.cpu, 0x5a, seg_size);
	res->dst_cap_untouched &= avd_av1_kunit_mem_is(cap_buf[1], 0xa5, cap_size);

	/* DISABLE_FRAME_END_UPDATE_CDF: hardware writes nothing to probs_out. */
	avd_av1_done(ctx, src, &dst[1]->base.vb, VB2_BUF_STATE_DONE);
	avd_frame_put_refs(building);
	/* Simulate vb2_dc_finish() invalidating (dc ivac) dst[1] CAPTURE lines. */
	memset(cap_buf[1], 0x00, cap_size);
	memset(stream->bank[0].codec.bufs.probs_out.cpu, 0x22, AVD_CDFS_SIZE);

	/*
	 * Frame 2: inter frame referencing retired dst[1] with NULL CAPTURE
	 * vaddr (non-CPU-mappable DMABUF / DMA_ATTR_NO_KERNEL_MAPPING).
	 */
	dst_mem[1].vaddr = NULL;
	dst_mem[2].vaddr = NULL;
	frame->reference_frame_ts[0] = 1001;
	frame->flags = 0;
	frame->segmentation.flags = V4L2_AV1_SEGMENTATION_FLAG_ENABLED;

	avd_ref_publish(ctx, dst[2], 1002);
	update_dec_buf_info(dst[2], &seq, frame);
	stream->bank[0].dst = dst[2];
	stream->bank[0].busy = nbanks > 1;
	stream->bank[0].prepared = nbanks > 1;
	stream->bank[0].seg_flags = frame->segmentation.flags;
	dst[2]->bank = 1;

	memset(&run, 0, sizeof(run));
	run.seq = &seq;
	run.frame = frame;
	run.base.bufs.dst = &dst[2]->base.vb;
	run.base.y_out = dst_mem[2].dma;
	avd_av1_prepare_prob(ctx, &run);
	avd_av1_prepare_seg(ctx, &run);

	res->preserved_cdf_survived =
		avd_av1_kunit_mem_is(stream->bank[0].codec.bufs.probs.cpu, 0x6c,
				     AVD_CDFS_SIZE);
	res->prev_seg_uses_driver_buf =
		run.addresses.prev_seg == dst[1]->av1_seg.addr;
	res->cpu_seg_survived =
		avd_av1_kunit_mem_is(dst[1]->av1_seg.cpu, 0x5a, seg_size) &&
		avd_av1_kunit_mem_is(dst[2]->av1_seg.cpu, 0x5a, seg_size);
	res->null_vaddr_ok = avd_av1_kunit_mem_is(cap_buf[2], 0xa5, cap_size);

	/* Error retirement must preserve dst[2]'s prior saved CDFs. */
	memset(dst[2]->av1_cdfs, 0x77, AVD_CDFS_SIZE);
	memset(stream->bank[0].codec.bufs.probs_out.cpu, 0x33, AVD_CDFS_SIZE);
	avd_av1_done(ctx, src, &dst[2]->base.vb, VB2_BUF_STATE_ERROR);
	avd_frame_put_refs(building);
	res->error_preserved_cdf =
		avd_av1_kunit_mem_is(dst[2]->av1_cdfs, 0x77, AVD_CDFS_SIZE) &&
		!stream->bank[0].busy && !dst[2]->bank;

	/* Segmentation disabled must zero dst[2]->av1_seg cleanly. */
	memset(dst[2]->av1_seg.cpu, 0xff, seg_size);
	frame->segmentation.flags = 0;
	avd_av1_prepare_seg(ctx, &run);
	avd_frame_put_refs(building);
	res->disabled_seg_zeroed =
		avd_av1_kunit_mem_is(dst[2]->av1_seg.cpu, 0x00, seg_size);

	/* Exercise avd_buf_cleanup() freeing av1_cdfs and clearing av1_seg. */
	for (i = 0; i < ARRAY_SIZE(dst); i++) {
		avd_queue_ops.buf_cleanup(&dst[i]->base.vb.vb2_buf);
		if (dst[i]->av1_cdfs || dst[i]->av1_seg.cpu)
			ret = -EINVAL;
	}

out:
	if (building)
		avd_frame_put_refs(building);
	for (i = 0; i < nbanks; i++) {
		kfree(bank_probs[i]);
		kfree(bank_probs_out[i]);
		kfree(bank_no_prev_seg[i]);
		kfree(bank_saved_seg[i]);
		kfree(bank_prev_seg[i]);
	}
	for (i = 0; i < ARRAY_SIZE(dst); i++) {
		if (dst[i])
			kfree(dst[i]->av1_cdfs);
		kfree(dst[i]);
		kfree(cap_buf[i]);
		kfree(seg_backing[i]);
	}
	kfree(frame);
	kfree(building);
	kfree(src);
	kfree(stream);
	kfree(cap_q);
	kfree(ctx);
	kfree(avd);
	return ret;
}
EXPORT_SYMBOL_IF_KUNIT(avd_av1_kunit_noncoherent_state);

int avd_av1_kunit_multibank_overlap(bool *cdf_inherited, bool *seg_isolated,
				    bool *retired_cdf_survived,
				    bool *dst_cap_untouched)
{
	const int width = 128, height = 128;
	const size_t seg_size = avd_av1_seg_size(width, height);
	const size_t cap_size = SZ_64K;
	struct avd_av1_kunit_mem dst_mem[2];
	struct avd_decoded_buffer *dst[2] = {};
	struct vb2_v4l2_buffer *src = NULL;
	struct vb2_queue *cap_q = NULL;
	struct avd_av1_stream *stream = NULL;
	struct avd_dev *avd = NULL;
	struct avd_ctx *ctx = NULL;
	struct avd_frame *building = NULL;
	struct v4l2_ctrl_av1_sequence seq = {
		.bit_depth = 8,
		.flags = V4L2_AV1_SEQUENCE_FLAG_SUBSAMPLING_X |
			 V4L2_AV1_SEQUENCE_FLAG_SUBSAMPLING_Y,
	};
	struct v4l2_ctrl_av1_frame *frame = NULL;
	struct avd_av1_run run = {};
	u8 *cap_buf[2] = {};
	void *seg_backing[2] = {};
	void *bank_probs[2] = {};
	void *bank_probs_out[2] = {};
	void *bank_no_prev_seg[2] = {};
	void *bank_saved_seg[2] = {};
	void *bank_prev_seg[2] = {};
	unsigned int i;
	int ret = 0;

	*cdf_inherited = false;
	*seg_isolated = false;
	*retired_cdf_survived = false;
	*dst_cap_untouched = false;

	avd = kzalloc_obj(*avd);
	ctx = kzalloc_obj(*ctx);
	cap_q = kzalloc_obj(*cap_q);
	stream = kzalloc_obj(*stream);
	src = kzalloc_obj(*src);
	building = kzalloc_obj(*building);
	frame = kzalloc_obj(*frame);
	if (!avd || !ctx || !cap_q || !stream || !src || !building || !frame) {
		ret = -ENOMEM;
		goto out;
	}

	for (i = 0; i < ARRAY_SIZE(dst); i++) {
		dst[i] = kzalloc_obj(*dst[i]);
		cap_buf[i] = kmalloc(cap_size, GFP_KERNEL);
		seg_backing[i] = kzalloc(seg_size, GFP_KERNEL);
		if (!dst[i] || !cap_buf[i] || !seg_backing[i]) {
			ret = -ENOMEM;
			goto out;
		}
		dst[i]->av1_cdfs = kzalloc_obj(*dst[i]->av1_cdfs);
		if (!dst[i]->av1_cdfs) {
			ret = -ENOMEM;
			goto out;
		}
		memset(cap_buf[i], 0xa5, cap_size);
		dst[i]->av1_seg.cpu = seg_backing[i];
		dst[i]->av1_seg.addr = 0x300000000ULL + i * 0x100000ULL;
		dst[i]->av1_seg.size = seg_size;
	}

	for (i = 0; i < 2; i++) {
		struct avd_av1_bank *b = &stream->bank[i];

		bank_probs[i] = kzalloc(AVD_CDFS_SIZE, GFP_KERNEL);
		bank_probs_out[i] = kzalloc(AVD_CDFS_SIZE, GFP_KERNEL);
		bank_no_prev_seg[i] = kzalloc(seg_size, GFP_KERNEL);
		bank_saved_seg[i] = kzalloc(seg_size, GFP_KERNEL);
		bank_prev_seg[i] = kzalloc(seg_size, GFP_KERNEL);
		if (!bank_probs[i] || !bank_probs_out[i] ||
		    !bank_no_prev_seg[i] || !bank_saved_seg[i] ||
		    !bank_prev_seg[i]) {
			ret = -ENOMEM;
			goto out;
		}
		b->codec.stream = stream;
		b->codec.bufs.probs.cpu = bank_probs[i];
		b->codec.bufs.probs.addr = 0x200000000ULL + i * 0x100000ULL;
		b->codec.bufs.probs.size = AVD_CDFS_SIZE;
		b->codec.bufs.probs_out.cpu = bank_probs_out[i];
		b->codec.bufs.probs_out.addr = 0x210000000ULL + i * 0x100000ULL;
		b->codec.bufs.probs_out.size = AVD_CDFS_SIZE;
		b->codec.bufs.no_prev_seg.cpu = bank_no_prev_seg[i];
		b->codec.bufs.no_prev_seg.addr = 0x220000000ULL + i * 0x100000ULL;
		b->codec.bufs.no_prev_seg.size = seg_size;
		b->codec.bufs.saved_seg.cpu = bank_saved_seg[i];
		b->codec.bufs.saved_seg.addr = 0x230000000ULL + i * 0x100000ULL;
		b->codec.bufs.saved_seg.size = seg_size;
		b->codec.bufs.prev_seg.cpu = bank_prev_seg[i];
		b->codec.bufs.prev_seg.addr = 0x240000000ULL + i * 0x100000ULL;
		b->codec.bufs.prev_seg.size = seg_size;
	}

	stream->nbanks = 2;
	stream->b = &stream->bank[0];
	ctx->dev = avd;
	ctx->priv = &stream->bank[0].codec;
	spin_lock_init(&ctx->ref_lock);
	init_waitqueue_head(&ctx->ref_wait);
	INIT_LIST_HEAD(&ctx->refs);

	cap_q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	cap_q->mem_ops = &avd_av1_kunit_mem_ops;
	cap_q->drv_priv = ctx;
	cap_q->non_coherent_mem = 1;

	for (i = 0; i < ARRAY_SIZE(dst); i++) {
		dst_mem[i] = (struct avd_av1_kunit_mem){
			.dma = 0x100000000ULL + i * 0x1000000ULL,
			.vaddr = cap_buf[i],
		};
		dst[i]->base.vb.vb2_buf.vb2_queue = cap_q;
		dst[i]->base.vb.vb2_buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		dst[i]->base.vb.vb2_buf.num_planes = 1;
		dst[i]->base.vb.vb2_buf.planes[0].mem_priv = &dst_mem[i];
		dst[i]->base.vb.vb2_buf.planes[0].length = cap_size;
		dst[i]->base.vb.vb2_buf.timestamp = 2000 + i;
	}

	building->ctx = ctx;
	avd->building = building;

	/* Producer Frame 0 is still busy in bank 0 after VP_DONE (!writes_seg). */
	frame->frame_type = V4L2_AV1_KEY_FRAME;
	frame->primary_ref_frame = AV1_PRIMARY_REF_NONE;
	frame->frame_width_minus_1 = width - 1;
	frame->frame_height_minus_1 = height - 1;
	frame->upscaled_width = width;
	frame->segmentation.flags = 0;

	avd_ref_publish(ctx, dst[0], 2000);
	update_dec_buf_info(dst[0], &seq, frame);
	stream->bank[0].dst = dst[0];
	stream->bank[0].busy = true;
	stream->bank[0].prepared = true;
	stream->bank[0].vp_done = true;
	stream->bank[0].seg_flags = 0;
	dst[0]->bank = 1;

	/* Poison dst[0]->av1_cdfs to verify live bank 0 probs_out is read instead. */
	memset(dst[0]->av1_cdfs, 0xee, AVD_CDFS_SIZE);
	memset(stream->bank[0].codec.bufs.probs_out.cpu, 0x7e, AVD_CDFS_SIZE);
	memset(stream->bank[0].codec.bufs.saved_seg.cpu, 0x42, seg_size);

	/* Consumer Frame 1 prepares in bank 1 while bank 0 is still busy. */
	stream->b = &stream->bank[1];
	ctx->priv = &stream->bank[1].codec;
	memset(frame, 0, sizeof(*frame));
	frame->frame_type = V4L2_AV1_INTER_FRAME;
	frame->primary_ref_frame = 0;
	frame->ref_frame_idx[0] = 0;
	frame->reference_frame_ts[0] = 2000;
	frame->frame_width_minus_1 = width - 1;
	frame->frame_height_minus_1 = height - 1;
	frame->upscaled_width = width;
	frame->segmentation.flags = V4L2_AV1_SEGMENTATION_FLAG_ENABLED;

	avd_ref_publish(ctx, dst[1], 2001);
	update_dec_buf_info(dst[1], &seq, frame);
	stream->bank[1].dst = dst[1];
	stream->bank[1].busy = true;
	stream->bank[1].prepared = true;
	stream->bank[1].seg_flags = frame->segmentation.flags;
	dst[1]->bank = 2;

	memset(&run, 0, sizeof(run));
	run.seq = &seq;
	run.frame = frame;
	run.base.bufs.dst = &dst[1]->base.vb;
	run.base.y_out = dst_mem[1].dma;
	avd_av1_prepare_prob(ctx, &run);
	avd_av1_prepare_seg(ctx, &run);

	/* Retire producer Frame 0, wipe CAPTURE (dc ivac), then clobber bank 0. */
	avd_av1_done(ctx, src, &dst[0]->base.vb, VB2_BUF_STATE_DONE);
	memset(cap_buf[0], 0x00, cap_size);
	memset(stream->bank[0].codec.bufs.probs_out.cpu, 0x99, AVD_CDFS_SIZE);
	memset(stream->bank[0].codec.bufs.saved_seg.cpu, 0x99, seg_size);

	*cdf_inherited =
		avd_av1_kunit_mem_is(stream->bank[1].codec.bufs.probs.cpu, 0x7e,
				     AVD_CDFS_SIZE) &&
		avd_av1_kunit_mem_is(stream->bank[1].codec.bufs.probs_out.cpu,
				     0x7e, AVD_CDFS_SIZE);
	*seg_isolated =
		run.addresses.prev_seg == stream->bank[1].codec.bufs.prev_seg.addr &&
		run.addresses.prev_seg != stream->bank[0].codec.bufs.saved_seg.addr &&
		avd_av1_kunit_mem_is(stream->bank[1].codec.bufs.prev_seg.cpu,
				     0x42, seg_size) &&
		avd_av1_kunit_mem_is(dst[1]->av1_seg.cpu, 0x42, seg_size);
	*retired_cdf_survived =
		avd_av1_kunit_mem_is(dst[0]->av1_cdfs, 0x7e, AVD_CDFS_SIZE) &&
		!stream->bank[0].busy && stream->bank[1].busy;
	*dst_cap_untouched = avd_av1_kunit_mem_is(cap_buf[1], 0xa5, cap_size);

	avd_av1_done(ctx, src, &dst[1]->base.vb, VB2_BUF_STATE_DONE);
	avd_frame_put_refs(building);

	for (i = 0; i < ARRAY_SIZE(dst); i++)
		avd_queue_ops.buf_cleanup(&dst[i]->base.vb.vb2_buf);

out:
	if (building)
		avd_frame_put_refs(building);
	for (i = 0; i < 2; i++) {
		kfree(bank_probs[i]);
		kfree(bank_probs_out[i]);
		kfree(bank_no_prev_seg[i]);
		kfree(bank_saved_seg[i]);
		kfree(bank_prev_seg[i]);
	}
	for (i = 0; i < ARRAY_SIZE(dst); i++) {
		if (dst[i])
			kfree(dst[i]->av1_cdfs);
		kfree(dst[i]);
		kfree(cap_buf[i]);
		kfree(seg_backing[i]);
	}
	kfree(frame);
	kfree(building);
	kfree(src);
	kfree(stream);
	kfree(cap_q);
	kfree(ctx);
	kfree(avd);
	return ret;
}
EXPORT_SYMBOL_IF_KUNIT(avd_av1_kunit_multibank_overlap);
#endif
