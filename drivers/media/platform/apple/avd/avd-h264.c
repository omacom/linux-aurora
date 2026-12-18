/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Apple AVD VPU codec driver
 *
 * Copyright The Asahi Linux Contributors
 * Copyright 2023 Eileen Yoon <eyn@gmx.com>
 *
 * Copyright (c) 2014 Rockchip Electronics Co., Ltd.
 *	Hertz Wong <hertz.wong@rock-chips.com>
 *	Herman Chen <herman.chen@rock-chips.com>
 *
 * Copyright (C) 2014 Google, Inc.
 *	Tomasz Figa <tfiga@chromium.org>
 */

#include <kunit/visibility.h>
#include <linux/dev_printk.h>
#include <linux/mm.h>

#include <media/v4l2-h264.h>
#include <media/videobuf2-dma-contig.h>

#include "avd.h"
#include "avd-inst.h"
#include "avd-h264-params.h"
#include "avd-h264-parse.h"
#include "avd-queue-internal.h"

#define H264_SCL_DIMS	(0x1000000 | ((64 / 4) << 5) | (((16 / 4) << 5) - 1))

#define h264_FLAG_CI_PRED(v)			FIELD_PREP(BIT(19), !!(v))
#define H264_FLAG_ENTROPY_CODING_MODE(v)	FIELD_PREP(BIT(20), !!(v))
#define H264_FLAG_NOT_IDR(v)			FIELD_PREP(BIT(21), !!(v))

#define H264_TRANSFORM_8X8_MODE(v)		FIELD_PREP(BIT(7), !!(v))

/*
 * Most slices held for one picture. This bounds the slice table, the job
 * table and the memory that a client can pin.
 */
#define MAX_SLICES	4096

struct avd_h264_run {
	struct avd_run base;

	const struct v4l2_ctrl_h264_decode_params *decode_params;
	const struct v4l2_ctrl_h264_sps *sps;
	const struct v4l2_ctrl_h264_pps *pps;
	const struct v4l2_ctrl_h264_slice_params *slice_params;

	const struct v4l2_ctrl_h264_scaling_matrix *scaling_matrix;
	const struct v4l2_ctrl_h264_pred_weights *pred_weights;

	struct run_addr {
		dma_addr_t mv_color;
	} addresses;

	s32 decode_mode;
	s32 start_code;
	s32 cur_poc;
	u8 num_valid;
	u32 slice_data_off;
	dma_addr_t slice_addr;
	u32 slice_len;
};

/*
 * One bank per picture in flight. The queued transport retains a bank for PP
 * while the advertised VP pool processes later pictures. Everything the
 * hardware reads or writes for a picture, and the CPU copies of its slices,
 * exists once per bank. Old queue firmware keeps two; legacy uses one.
 */
#define AVD_H264_BANKS	AVD_MAX_FRAMES

struct avd_bank {
	bool pending_intra;
	bool monochrome;
	bool busy;		/* a picture of this bank is not retired yet */
	struct avd_frame *submitted; /* frame owning the final slice */
	struct avd_buf *slices;
	size_t slice_num;
	size_t alloc_slice_num;
	/* allocated size of the held slices */
	size_t slice_bytes;
	u32 last_mb;
	/* the size of the held picture, set by its first slice */
	struct avd_h264_pic_size pic;
	/* destination of the held picture's first slice and its generation */
	struct avd_decoded_buffer *dst;
	u32 dst_gen;
	/* DPB of the held picture's first slice, and the buffers it found */
	u64 ref_ts[V4L2_H264_NUM_DPB_ENTRIES];
	unsigned int ref_valid;
	struct avd_decoded_buffer *ref_buf[V4L2_H264_NUM_DPB_ENTRIES];
	u32 ref_gen[V4L2_H264_NUM_DPB_ENTRIES];

	struct avd_h264_bufs {
		/* VP to PP instruction FIFO for pictures of this bank */
		struct avd_buf inst;
		struct avd_buf pipe_state;
		struct avd_buf above_info;
		struct avd_buf lf_above_info;
		struct avd_buf lf_above;
		struct avd_buf ip_above;
		struct avd_buf mv_above_info;
	} bufs;
};

/* state */
struct avd_h264_ctx {
	struct avd_h264_reflists {
		struct v4l2_h264_reference p[V4L2_H264_REF_LIST_LEN];
		struct v4l2_h264_reference b0[V4L2_H264_REF_LIST_LEN];
		struct v4l2_h264_reference b1[V4L2_H264_REF_LIST_LEN];
	} reflists;

	unsigned int nbanks;
	struct avd_bank bank[AVD_H264_BANKS];
	/* bank of the picture being built */
	struct avd_bank *b;

	/* What the run being built took from the controls, see avd_ctrl_copy(). */
	struct {
		struct v4l2_ctrl_h264_decode_params decode_params;
		struct v4l2_ctrl_h264_sps sps;
		struct v4l2_ctrl_h264_pps pps;
		struct v4l2_ctrl_h264_slice_params slice_params;
		struct v4l2_ctrl_h264_scaling_matrix scaling_matrix;
		struct v4l2_ctrl_h264_pred_weights pred_weights;
	} params;
};

/* ffmpeg submits wrong timestamp, use first_mb_in_slice as a workaround */
#define is_new_frame(sl) \
	(sl->first_mb_in_slice == 0) /* (ctx->fh.m2m_ctx->new_frame) */

/* scaling matrix */
static const u32 default_8x8_intra[] = {
	0x060a0d10, 0x0a0b1012, 0x0d101217, 0x10121719, 0x1217191b, 0x17191b1d,
	0x191b1d1f, 0x1b1d1f21, 0x1217191b, 0x17191b1d, 0x191b1d1f, 0x1b1d1f21,
	0x1d1f2124, 0x1f212426, 0x21242628, 0x2426282a,
};
static const u32 default_8x8_inter[] = {
	0x090d0f11, 0x0d0d1113, 0x0f111315, 0x11131516, 0x13151618, 0x15161819,
	0x1618191b, 0x18191b1c, 0x13151618, 0x15161819, 0x1618191b, 0x18191b1c,
	0x191b1c1e, 0x1b1c1e20, 0x1c1e2021, 0x1e202123,
};

static inline u32 mv_color_size(struct avd_ctx *ctx, u32 w, u32 h)
{
	u32 per_mb = ctx->dev->variant->quirks & AVD_QUIRK_H264_MV_128 ? 128 : 64;

	return (DIV_ROUND_UP(w, 16) + 1) * (DIV_ROUND_UP(h, 16) + 1) * per_mb;
}

/*
 * The colocated MV table sits at the end of a CAPTURE buffer of @len bytes.
 * Behind an Interchange image it starts on an AVD_ALIGN boundary, which
 * avd_h264_adjust_decoded_fmt() reserves: the 128-byte aligned image can end
 * inside a 256-byte block, and the LSR address form, which drops the low 8
 * bits, would move the table back into the CbCr metadata.
 */
static u32 avd_h264_mv_offset(struct avd_ctx *ctx, u32 len)
{
	u32 mv_len = mv_color_size(ctx, fmt_width(ctx), fmt_height(ctx));

	/* Callers check the length first, see avd_h264_cap_backed(). */
	if (len < mv_len)
		return 0;
	if (avd_fmt_is_interchange(ctx->decoded_fmt.fmt.pix_mp.pixelformat))
		return round_down(len - mv_len, AVD_ALIGN);
	return len - mv_len;
}

/*
 * avd_find_ref() returns only mapped buffers. Use one as a reference only
 * while its plane holds the picture, the compressed reference area and the
 * MV table of the negotiated layout.
 */
static bool avd_h264_cap_backed(struct avd_ctx *ctx, struct vb2_buffer *vb)
{
	u32 min_len = ctx->comp.start_offset + ctx->comp.size;

	if (avd_fmt_is_interchange(ctx->decoded_fmt.fmt.pix_mp.pixelformat))
		min_len = ALIGN(min_len, AVD_ALIGN);
	min_len += mv_color_size(ctx, fmt_width(ctx), fmt_height(ctx));

	return vb->planes[0].length >= min_len;
}

/*
 * The header of a held picture keeps the reference addresses its first slice
 * found, and each slice's colocated MV address is a DPB entry. The last
 * slice submits them all but pins only the references it finds itself. Those
 * are the same buffers, with the same memory, only while every slice names
 * the DPB of the first one and finds each entry in the buffer, and the
 * generation of its memory, that the first slice found.
 */
static bool avd_h264_held_refs_kept(struct avd_ctx *ctx, struct avd_bank *bank,
				    const struct avd_h264_run *run, bool first)
{
	const struct v4l2_h264_dpb_entry *dpb = run->decode_params->dpb;
	struct avd_decoded_buffer *buf;
	struct vb2_buffer *vb;
	unsigned int valid = 0;
	u32 gen;

	for (int i = 0; i < ARRAY_SIZE(run->decode_params->dpb); i++) {
		if (!(dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_VALID))
			continue;
		valid |= 1U << i;
		vb = avd_find_ref_gen(ctx, dpb[i].reference_ts, &gen);
		buf = vb ? vb2_to_avd_decoded_buf(vb) : NULL;
		if (first) {
			bank->ref_ts[i] = dpb[i].reference_ts;
			bank->ref_buf[i] = buf;
			bank->ref_gen[i] = gen;
		} else if (bank->ref_ts[i] != dpb[i].reference_ts ||
			   bank->ref_buf[i] != buf || bank->ref_gen[i] != gen) {
			return false;
		}
	}
	if (first)
		bank->ref_valid = valid;

	return valid == bank->ref_valid;
}

/* sorry for the formatting */

static void stream_refs(struct avd_ctx *ctx, struct avd_h264_run *run)
{
	const struct v4l2_ctrl_h264_decode_params *decode = run->decode_params;
	const struct v4l2_h264_dpb_entry *dpb = decode->dpb;
	struct avd_h264_ctx *h264_ctx = ctx->priv;
	struct avd_decoded_buffer *dst, *ref;
	dma_addr_t addr;

	dst = vb2_to_avd_decoded_buf(&run->base.bufs.dst->vb2_buf);

	push(0, "");
	pusha(h264_ctx->b->bufs.mv_above_info.addr, "mv_above_info", 7);
	pusha(run->addresses.mv_color, "mv_color", 0);

	push(0, "");
	push(0, "");
	push(0, "");
	push(0, "");

	for (int i = 0; i < ARRAY_SIZE(decode->dpb); i++) {
		if (!(dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_VALID))
			continue;

		ref = avd_get_ref_buf(ctx, &dst->base.vb, dpb[i].reference_ts);

		addr = vb2_dma_contig_plane_dma_addr(&ref->base.vb.vb2_buf, 0) +
		       ref->comp.start_offset;

		push(AVD_REF_NUM(run->num_valid - 1) | AVD_REF_FLAG_CONST |
			     AVD_REF_FLAG_LONG(
				     dpb[i].flags &
				     V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM) |
			     AVD_REF_DELTA_POC(run->cur_poc -
					       dpb[i].top_field_order_cnt),
		     "hdr_d0_ref_hdr");

		push_comp(ctx, addr, ctx->comp.offsets);
	}
}

static void stream_scaling(struct avd_ctx *ctx, struct avd_h264_run *run)
{
	const struct v4l2_ctrl_h264_pps *pps = run->pps;
	const struct v4l2_ctrl_h264_scaling_matrix *scaling =
		run->scaling_matrix;

	push(H264_SCL_DIMS, "hdr_4c_pic_scaling_list_dims");

	for (int i = 0; i < 6; i++)
		for (int j = 0; j < 16; j += 4)
			push(AVD_SCALING_I3(
				     scaling->scaling_list_4x4[i][j + 0]) |
				     AVD_SCALING_I2(
					     scaling->scaling_list_4x4[i][j + 1]) |
				     AVD_SCALING_I1(
					     scaling->scaling_list_4x4[i][j + 2]) |
				     AVD_SCALING_I0(
					     scaling->scaling_list_4x4[i][j + 3]),
			     "scl_46c_pic_scaling_matrix_4x4");

	/* Instead of 8x8 raster scan order avd expects 4 4x4 subblocks */
	static const u8 map[16] = {
		0,  8,	16, 24, /* top left */
		4,  12, 20, 28, /* top right */
		32, 40, 48, 56, /* bottom left */
		36, 44, 52, 60, /* bottom right */
	};

	/* 7.3.2.2, only matrix 0 and 1 are used if chroma_format_idc < 3 */
	if (pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE) {
		for (int i = 0; i < 2; i++)
			for (int j = 0; j < 16; j++)
				push(AVD_SCALING_I3(scaling->scaling_list_8x8
							    [i][map[j] + 0]) |
					     AVD_SCALING_I2(
						     scaling->scaling_list_8x8
							     [i][map[j] + 1]) |
					     AVD_SCALING_I1(
						     scaling->scaling_list_8x8
							     [i][map[j] + 2]) |
					     AVD_SCALING_I0(
						     scaling->scaling_list_8x8
							     [i][map[j] + 3]),
				     "scl_4cc_pic_scaling_matrix_8x8");

	} else {
		for (int i = 0; i < ARRAY_SIZE(default_8x8_intra); i++)
			push(default_8x8_intra[i],
			     "scl_4cc_pic_scaling_matrix_8x8");
		for (int i = 0; i < ARRAY_SIZE(default_8x8_inter); i++)
			push(default_8x8_inter[i],
			     "scl_4cc_pic_scaling_matrix_8x8");
	}
}

/*
 * A scaling matrix whose used lists are all 16 is Flat_4x4_16/Flat_8x8_16,
 * which is what the decoder applies when no list is loaded (H.264 7.4.2.1.1).
 * FFmpeg and the VA path always hand one over, so loading it per picture
 * costs PP time for nothing; macOS leaves the list section empty here.
 */
VISIBLE_IF_KUNIT bool
avd_h264_scaling_is_flat(const struct v4l2_ctrl_h264_pps *pps,
			 const struct v4l2_ctrl_h264_scaling_matrix *scaling)
{
	for (int i = 0; i < 6; i++)
		for (int j = 0; j < 16; j++)
			if (scaling->scaling_list_4x4[i][j] != 16)
				return false;

	if (pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE)
		for (int i = 0; i < 2; i++)
			for (int j = 0; j < 64; j++)
				if (scaling->scaling_list_8x8[i][j] != 16)
					return false;

	return true;
}
EXPORT_SYMBOL_IF_KUNIT(avd_h264_scaling_is_flat);

static bool avd_h264_intra_header(const struct avd_h264_run *run)
{
	/*
	 * frame_num gaps can evict every real reference. A non-IDR I picture
	 * still decodes without references, but an inter header has no way to
	 * encode an empty reference table: its count lives in the first entry.
	 * Use the same reference-free header as an IDR picture in that case.
	 */
	return (run->decode_params->flags & V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC) ||
	       (!run->num_valid &&
		run->slice_params->slice_type == V4L2_H264_SLICE_TYPE_I);
}

static void stream_hdr(struct avd_ctx *ctx, struct avd_h264_run *run)
{
	const struct v4l2_ctrl_h264_sps *sps = run->sps;
	const struct v4l2_ctrl_h264_pps *pps = run->pps;
	struct avd_dev *avd = ctx->dev;
	struct avd_h264_ctx *h264_ctx = ctx->priv;
	u32 bytesperline;
	u32 width = (sps->pic_width_in_mbs_minus1 + 1) * 16;
	u32 height = (sps->pic_height_in_map_units_minus1 + 1) * 16;
	bool intra_header = avd_h264_intra_header(run);

	push(AVD_OP_HDR | AVD_OP_HDR_FLAG_DECOMP(ctx->decomp) |
		     AVD_OP_HDR_FLAG_INTRA(intra_header) |
		     AVD_OP_HDR_CONST |
		     AVD_OP_HDR_FLAG_PIPE_STATE(
			     !(avd->variant->quirks & AVD_QUIRK_NO_PIPE_STATE)),
	     "hdr_34_start_hdr");

	push(AVD_HDR_CODEC_MODE(AVD_CODEC_H264), "hdr_38_mode");

	push(AVD_HDR_HEIGHT(height - 1) | AVD_HDR_WIDTH(width - 1),
	     "hdr_3c_height_width");

	push(0, "hdr_40_zero");

	push(AVD_HDR_HEIGHT((height - 1) >> 3) |
		     AVD_HDR_WIDTH((width - 1) >> 3),
	     "hdr_28_height_width_shift3");

	/* TODO: did i mix up luma/chroma in hevc or here? */
	push(AVD_HDR_COMMON_CHROMA_FORMAT(sps->chroma_format_idc) |
		     AVD_HDR_COMMON_BIT_DEPTH_L(sps->bit_depth_luma_minus8) |
		     AVD_HDR_COMMON_BIT_DEPTH_C(sps->bit_depth_chroma_minus8) |
		     AVD_HDR_COMMON_MIN_LUMA_CBS(1) |
		     AVD_HDR_COMMON_LUMA_CBS(1) |
		     H264_TRANSFORM_8X8_MODE(
			     pps->flags &
			     V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE) |
		     AVD_HDR_COMMON_FLAG0(
			     sps->flags &
			     V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE),
	     "hdr_2c_sps_param");

	push(H264_FLAG_ENTROPY_CODING_MODE(
		     pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE) |
		     H264_FLAG_NOT_IDR(!intra_header) |
		     h264_FLAG_CI_PRED(
			     pps->flags &
			     V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED),
	     "hdr_44_flags");

	push(AVD_HDR_H26X_QP_OFFSET_CB(pps->chroma_qp_index_offset) |
		     AVD_HDR_H26X_QP_OFFSET_CR(
			     pps->second_chroma_qp_index_offset),
	     "hdr_48_chroma_qp_index_offset");

	push(AVD_HDR_FEAT_H26X | AVD_HDR_FEAT_COMMON | AVD_HDR_FEAT_H264 |
		     AVD_HDR_FEAT_PIPE_STATE_EN(
			     !(avd->variant->quirks & AVD_QUIRK_NO_PIPE_STATE)),
	     "hdr_58_const_3a");

	push(0, "");
	push(0, "");

	if (avd->variant->revision == 3)
		push(0, "zero");

	pusha(h264_ctx->b->bufs.above_info.addr, "hdr_9c_pps_tile_addr_lsb8", 0);

	push(0, "");
	push(0, "");

	if (avd->variant->revision == 3)
		push(0, "zero");
	else if (!(avd->variant->quirks & AVD_QUIRK_NO_PIPE_STATE))
		pusha(h264_ctx->b->bufs.pipe_state.addr, "pipe_state", 0);

	pusha(h264_ctx->b->bufs.ip_above.addr, "ip_above", 1);
	pusha(h264_ctx->b->bufs.lf_above.addr, "lf_above", 2);
	pusha(h264_ctx->b->bufs.lf_above_info.addr, "lf_above_info", 3);
	push(0, "");

	push_comp(ctx, run->base.comp_out, ctx->comp.offsets);

	bytesperline = ctx->decoded_fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
	if (avd->variant->quirks & AVD_QUIRK_LSR)
		bytesperline = bytesperline >> 4;

	pusha(run->base.y_out, "hdr_210_y_addr_lsb8", 0);
	push(bytesperline, "hdr_218_width_align");
	pusha(run->base.uv_out, "hdr_214_uv_addr_lsb8", 0);
	push(bytesperline, "hdr_21c_width_align");

	push(0, "cm3_mark_end_section");
	push(((height - 1) << 16) | (width - 1), "hdr_54_height_width");

	if (!intra_header)
		stream_refs(ctx, run);

	if ((pps->flags & V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT) &&
	    !avd_h264_scaling_is_flat(pps, run->scaling_matrix))
		stream_scaling(ctx, run);
	else
		push(0, "cm3_mark_end_section_scl");
}

#define DEFAULT_WEIGHT_DENOM \
	(AVD_OP_WEIGHTS_HDR_LUMA(5) | AVD_OP_WEIGHTS_HDR_CHROMA(5))

static void stream_weights(struct avd_ctx *ctx, struct avd_h264_run *run)
{
	int luma_denom, chroma_denom;
	struct v4l2_h264_weight_factors factors;
	const struct v4l2_ctrl_h264_pred_weights *weights = run->pred_weights;
	const struct v4l2_ctrl_h264_pps *pps = run->pps;
	const struct v4l2_ctrl_h264_slice_params *sl = run->slice_params;

	bool pred_weight_req = V4L2_H264_CTRL_PRED_WEIGHTS_REQUIRED(pps, sl);
	bool default_weights = pps->weighted_bipred_idc == 2 &&
			       !pred_weight_req;

	push(AVD_OP_WEIGHTS_HDR | AVD_OP_WEIGHTS_HDR_FLAG1(default_weights) |
		     AVD_OP_WEIGHTS_HDR_FLAG0(pred_weight_req) |
		     AVD_OP_WEIGHTS_HDR_LUMA(
			     !default_weights ?
				     weights->luma_log2_weight_denom :
				     0) |
		     AVD_OP_WEIGHTS_HDR_CHROMA(
			     !default_weights ?
				     weights->chroma_log2_weight_denom :
				     0) |
		     (default_weights ? DEFAULT_WEIGHT_DENOM : 0),
	     "slc_76c_cmd_weights_denom");

	if (!pred_weight_req)
		return;

	luma_denom = 1 << weights->luma_log2_weight_denom;
	chroma_denom = 1 << weights->chroma_log2_weight_denom;

	for (int y = 0; y < 2; y++) {
		if (y == 1 && sl->slice_type != V4L2_H264_SLICE_TYPE_B)
			break;

		factors = weights->weight_factors[y];
		int to = y == 0 ? sl->num_ref_idx_l0_active_minus1 :
				  sl->num_ref_idx_l1_active_minus1;
		for (int i = 0; i < to + 1; i++) {
			/* Avd only expects offsets/weights if they are not the default
			 * ones, otherwise we get artifacts */
			if ((factors.luma_weight[i] != luma_denom) ||
			    (factors.luma_offset[i] != 0)) {
				push(AVD_OP_WEIGHTS | AVD_OP_WEIGHTS_IDENT(1) |
					     AVD_OP_WEIGHTS_LIST_IDX(y) |
					     AVD_OP_WEIGHTS_INDEX(i) |
					     AVD_OP_WEIGHTS_WEIGHT(
						     factors.luma_weight[i]),
				     "slc_luma_weights");
				push(AVD_OP_OFFSETS |
					     AVD_OP_OFFSETS_OFFSET(
						     factors.luma_offset[i]),
				     "slc_luma_offsets");
			}

			if ((factors.chroma_weight[i][0] != chroma_denom) ||
			    (factors.chroma_offset[i][0] != 0) ||
			    (factors.chroma_weight[i][1] != chroma_denom) ||
			    (factors.chroma_offset[i][1] != 0)) {
				push(AVD_OP_WEIGHTS | AVD_OP_WEIGHTS_IDENT(2) |
					     AVD_OP_WEIGHTS_LIST_IDX(y) |
					     AVD_OP_WEIGHTS_INDEX(i) |
					     AVD_OP_WEIGHTS_WEIGHT(
						     factors.chroma_weight[i][0]),
				     "slc_chroma_weights[0]");
				push(AVD_OP_OFFSETS |
					     AVD_OP_OFFSETS_OFFSET(
						     factors.chroma_offset[i][0]),
				     "slc_chroma_offsets[0]");
				push(AVD_OP_WEIGHTS | AVD_OP_WEIGHTS_IDENT(3) |
					     AVD_OP_WEIGHTS_LIST_IDX(y) |
					     AVD_OP_WEIGHTS_INDEX(i) |
					     AVD_OP_WEIGHTS_WEIGHT(
						     factors.chroma_weight[i][1]),
				     "slc_chroma_weights[1]");
				push(AVD_OP_OFFSETS |
					     AVD_OP_OFFSETS_OFFSET(
						     factors.chroma_offset[i][1]),
				     "slc_chroma_offsets[1]");
			}
		}
	}
}

/*
 * Find the slice data in a slice: skip the two bytes in front of the slice
 * header, then the header_len bytes of the header itself, which do not count
 * its emulation prevention bytes. At least one byte of slice data must follow.
 */
VISIBLE_IF_KUNIT bool avd_h264_find_slice_data(const u8 *data, u32 len,
					       u32 header_len, u32 *off)
{
	u32 pos = 2, bytes_read = 2;

	while (bytes_read < header_len && pos < len) {
		if (data[pos - 2] != 0x00 || data[pos - 1] != 0x00 ||
		    data[pos] != 0x03)
			bytes_read++;
		pos++;
	}

	if (pos >= len)
		return false;

	*off = pos;
	return true;
}

/* Bytes of slice header in front of the slice data. */
static u32 avd_h264_header_len(const struct avd_h264_run *run)
{
	/* CABAC slice data starts on a byte boundary. */
	bool cabac = run->pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE;

	return (run->slice_params->header_bit_size + (cabac ? 7 : 0)) / 8;
}

/* queue_mutex keeps the bank and its final slice's frame together until done(). */
static bool avd_h264_ref_is_intra(struct avd_ctx *ctx, struct vb2_buffer *vb,
				  u32 gen)
{
	struct avd_h264_ctx *h264 = ctx->priv;
	struct avd_decoded_buffer *buf = vb2_to_avd_decoded_buf(vb);
	const struct avd_bank *bank;
	unsigned long flags;
	bool valid;

	if (buf->h264_intra)
		return true;
	if (!buf->bank || buf->bank > h264->nbanks)
		return false;
	bank = &h264->bank[buf->bank - 1];
	if (!bank->busy || !bank->submitted || !bank->pending_intra ||
	    bank->dst != buf || bank->dst_gen != gen)
		return false;

	/* An IRQ may already have reported failure ahead of retirement. */
	spin_lock_irqsave(&ctx->dev->queue_lock, flags);
	valid = !bank->submitted->status && !avd_slot_expired(bank->submitted, jiffies);
	spin_unlock_irqrestore(&ctx->dev->queue_lock, flags);
	return valid;
}

static void stream_slice_data(struct avd_ctx *ctx, struct avd_h264_run *run,
			      dma_addr_t data_dma, u32 data_len, u8 bit_off)
{
	const struct v4l2_ctrl_h264_decode_params *decode = run->decode_params;
	const struct v4l2_ctrl_h264_pps *pps = run->pps;
	const struct v4l2_ctrl_h264_sps *sps = run->sps;
	const struct v4l2_ctrl_h264_slice_params *sl = run->slice_params;
	struct avd_h264_ctx *h264_ctx = ctx->priv;
	struct vb2_buffer *col = NULL;
	bool b_slice = sl->slice_type == V4L2_H264_SLICE_TYPE_B;
	bool col_intra = false;

	if (sl->slice_type != V4L2_H264_SLICE_TYPE_I)
		h264_ctx->b->pending_intra = false;
	if (b_slice) {
		u64 ts = decode->dpb[sl->ref_pic_list1[0].index].reference_ts;
		u32 gen;

		col = avd_find_ref_gen(ctx, ts, &gen);
		col_intra = col && avd_h264_ref_is_intra(ctx, col, gen);
	}

	push_coded_data(ctx, data_dma, AVD_OP_CODED_DATA_BIT_OFF(bit_off));

	/* should not include trailing 0? */
	push(data_len, "slc_a88_slice_hdr_size");

	push(AVD_OP_SL_LOC |
		     AVD_OP_SL_LOC_Y(sl->first_mb_in_slice /
				     (sps->pic_width_in_mbs_minus1 + 1)) |
		     AVD_OP_SL_LOC_X(sl->first_mb_in_slice %
				     (sps->pic_width_in_mbs_minus1 + 1)),
	     "cm3_cmd_exec_mb_vp");

	push(AVD_OP_QP | AVD_OP_QP_VAL(26 + pps->pic_init_qp_minus26 +
				       sl->slice_qp_delta),
	     "slc_a70_cmd_quant_param");

	push(AVD_OP_DBLK |
		     AVD_OP_DBLK_FLAG_FULL_EN(
			     sl->disable_deblocking_filter_idc == 0) |
		     AVD_OP_DBLK_FLAG_EN(sl->disable_deblocking_filter_idc !=
					 1) |
		     AVD_OP_DBLK_OFF1(sl->slice_beta_offset_div2) |
		     AVD_OP_DBLK_OFF0(sl->slice_alpha_c0_offset_div2),
	     "slc_a74_cmd_deblocking_filter");

	if (sl->slice_type == V4L2_H264_SLICE_TYPE_P ||
	    sl->slice_type == V4L2_H264_SLICE_TYPE_B) {
		u32 num_ref_idx_active = sl->num_ref_idx_l0_active_minus1 + 1;
		for (u32 i = 0; i < num_ref_idx_active; i++)
			push(AVD_OP_REF | AVD_OP_REF_LIST_IDX(0) |
				     AVD_OP_REF_LOOP_IDX(i) |
				     AVD_OP_REF_DBP_IDX(
					     avd_h264_ref_slot(decode,
							       sl->ref_pic_list0[i].index)),
			     "slc_6e8_cmd_ref_list_0");

		if (sl->slice_type == V4L2_H264_SLICE_TYPE_B) {
			u32 num_ref_idx_active =
				sl->num_ref_idx_l1_active_minus1 + 1;
			for (u32 i = 0; i < num_ref_idx_active; i++)
				push(AVD_OP_REF | AVD_OP_REF_LIST_IDX(1) |
					     AVD_OP_REF_LOOP_IDX(i) |
					     AVD_OP_REF_DBP_IDX(
						     avd_h264_ref_slot(decode,
								       sl->ref_pic_list1[i].index)),
				     "slc_6e8_cmd_ref_list_0");
		}
		stream_weights(ctx, run);
	}

	if (sl->first_mb_in_slice == 0) {
		push(AVD_OP_SL_DIM_START, "cm3_cmd_set_mb_dims");
		push(AVD_SL_DIM_END_Y(sps->pic_height_in_map_units_minus1) |
			     AVD_SL_DIM_END_X(sps->pic_width_in_mbs_minus1),
		     "cm3_set_mb_dims");
	}

	push(AVD_OP_SL_REF | AVD_OP_SL_REF_FLAG_CABAC(sl->cabac_init_idc == 1) |
		     AVD_OP_SL_REF_FLAG0(col_intra) |
		     AVD_OP_SL_REF_FLAG1(sl->cabac_init_idc == 2) |
		     AVD_OP_SL_REF_FLAG2(
			     sl->slice_type == V4L2_H264_SLICE_TYPE_B &&
			     !(sl->flags &
			       V4L2_H264_SLICE_FLAG_DIRECT_SPATIAL_MV_PRED)) |
		     AVD_OP_SL_REF_NUM_L0(sl->num_ref_idx_l0_active_minus1) |
		     AVD_OP_SL_REF_NUM_L1(sl->num_ref_idx_l1_active_minus1) |
		     AVD_OP_SL_REF_SLICE_P(sl->slice_type ==
					   V4L2_H264_SLICE_TYPE_P) |
		     AVD_OP_SL_REF_SLICE_I(sl->slice_type ==
					   V4L2_H264_SLICE_TYPE_I) |
		     AVD_OP_SL_REF_SLICE_B(b_slice && !col_intra),
	     "slc_6e4_cmd_ref_type");

	if (b_slice && !col_intra) {
		dma_addr_t mv_color_addr = run->addresses.mv_color;

		if (col)
			mv_color_addr = vb2_dma_contig_plane_dma_addr(col, 0) +
					avd_h264_mv_offset(ctx, col->planes[0].length);

		pusha(mv_color_addr, "slc_a78_sps_tile_addr2_lsb8", 0);
	}
}

static void stream_slice(struct avd_ctx *ctx, struct avd_h264_run *run)
{
	bool cavlc = !(run->pps->flags &
		       V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE);
	u32 off = run->slice_data_off;

	stream_slice_data(ctx, run, run->slice_addr + off,
			  run->slice_len - off,
			  cavlc ? (run->slice_params->header_bit_size % 8) : 0);
}

static int avd_h264_alloc_bufs(struct avd_ctx *ctx, struct avd_bank *bank)
{
	struct avd_dev *dev = ctx->dev;
	int ret, w, bit_depth, mb;
	w = fmt_width(ctx);
	bit_depth = (ctx->image_fmt == AVD_IMG_FMT_420_10BIT ||
		     ctx->image_fmt == AVD_IMG_FMT_422_10BIT) ?
			    10 :
			    8;

	ret = avd_buf_alloc(dev, &bank->bufs.inst, ctx->fifo_size);
	if (ret) {
		return ret;
	}

	if (!(dev->variant->quirks & AVD_QUIRK_NO_PIPE_STATE)) {
		ret = avd_buf_alloc(dev, &bank->bufs.pipe_state, 0x200);
		if (ret) {
			return ret;
		}
	}

	mb = DIV_ROUND_UP(w, 16);

	ret = avd_buf_alloc(dev, &bank->bufs.above_info, mb * 20);
	if (ret)
		return ret;

	ret = avd_buf_alloc(dev, &bank->bufs.ip_above, bit_depth * 4 * mb);
	if (ret)
		return ret;

	ret = avd_buf_alloc(dev, &bank->bufs.lf_above,
			    bit_depth * 4 * 4 * mb);
	if (ret)
		return ret;

	ret = avd_buf_alloc(dev, &bank->bufs.lf_above_info, 32 * mb);
	if (ret)
		return ret;

	ret = avd_buf_alloc(dev, &bank->bufs.mv_above_info, 32 * mb);
	if (ret)
		return ret;

	return 0;
}

static int avd_h264_validate_pps(struct avd_ctx *ctx,
				 const struct v4l2_ctrl_h264_pps *pps)
{
	if (pps->num_slice_groups_minus1 != 0) {
		dev_err_ratelimited(ctx->dev->dev,
				    "H.264 slice groups (FMO) are unsupported: no slice-group map in the stateless API\n");
		return -EINVAL;
	}

	return 0;
}

static int avd_h264_validate_slice(struct avd_ctx *ctx,
				   const struct v4l2_ctrl_h264_slice_params *sl)
{
	if (!avd_h264_slice_type_supported(sl)) {
		dev_err_ratelimited(ctx->dev->dev,
				    "H.264 slice type %u is unsupported (SP/SI switching pictures)\n",
				    sl->slice_type);
		return -EINVAL;
	}

	return 0;
}

static enum avd_image_fmt
avd_h264_sps_image_fmt(const struct v4l2_ctrl_h264_sps *sps)
{
	return avd_sps_image_fmt(sps->bit_depth_luma_minus8,
				 sps->chroma_format_idc);
}

/*
 * H.264 7.4.2.1.1: the picture is PicWidthInMbs macroblocks wide and
 * FrameHeightInMbs = (2 - frame_mbs_only_flag) * PicHeightInMapUnits high.
 * The decoded buffers and the per-row scratch are sized from the OUTPUT
 * format, which S_FMT rounds up to whole macroblocks, so a picture must fit
 * in it.
 */
VISIBLE_IF_KUNIT int
avd_h264_validate_sps_fmt(struct avd_ctx *ctx,
			  const struct v4l2_ctrl_h264_sps *sps)
{
	u32 width = (sps->pic_width_in_mbs_minus1 + 1) * 16;
	u32 height = (sps->pic_height_in_map_units_minus1 + 1) * 16 *
		     (sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY ? 1 : 2);

	if (width > ctx->coded_fmt.fmt.pix_mp.width ||
	    height > ctx->coded_fmt.fmt.pix_mp.height)
		return -EINVAL;
	if (sps->chroma_format_idc > 2)
		/* Only 4:0:0, 4:2:0 and 4:2:2 are supported */
		return -EINVAL;
	if (sps->bit_depth_luma_minus8 != sps->bit_depth_chroma_minus8) {
		dev_err_ratelimited(ctx->dev->dev,
				    "H.264 unequal luma/chroma bit depths (%u/%u) are unsupported\n",
				    sps->bit_depth_luma_minus8 + 8,
				    sps->bit_depth_chroma_minus8 + 8);
		return -EINVAL;
	}
	if (sps->bit_depth_luma_minus8 != 0 && sps->bit_depth_luma_minus8 != 2)
		/* Only 8 and 10 bit have capture formats */
		return -EINVAL;

	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(avd_h264_validate_sps_fmt);

VISIBLE_IF_KUNIT int avd_h264_validate_sps(struct avd_ctx *ctx,
					   const struct v4l2_ctrl_h264_sps *sps)
{
	int ret = avd_h264_validate_sps_fmt(ctx, sps);

	if (ret)
		return ret;
	if (!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY))
		/* no interlaced support */
		return -EINVAL;
	if (sps->log2_max_frame_num_minus4 > 12 || sps->pic_order_cnt_type > 2)
		return -EINVAL;
	if (sps->pic_order_cnt_type == 0 &&
	    sps->log2_max_pic_order_cnt_lsb_minus4 > 12)
		return -EINVAL;

	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(avd_h264_validate_sps);

static bool avd_h264_sps_is_fmt_init(const struct v4l2_ctrl_h264_sps *sps)
{
	return !sps->flags && !sps->pic_width_in_mbs_minus1 &&
	       !sps->pic_height_in_map_units_minus1;
}

VISIBLE_IF_KUNIT int
avd_h264_validate_sps_ctrl(struct avd_ctx *ctx,
			   const struct v4l2_ctrl_h264_sps *sps,
			   bool streaming)
{
	if (!streaming && avd_h264_sps_is_fmt_init(sps))
		return avd_h264_validate_sps_fmt(ctx, sps);

	return avd_h264_validate_sps(ctx, sps);
}
EXPORT_SYMBOL_IF_KUNIT(avd_h264_validate_sps_ctrl);

/* Reset slice accounting for one bank while retaining allocated slice buffers. */
static void avd_h264_drop_bank_slices(struct avd_bank *bank)
{
	bank->slice_num = 0;
	bank->slice_bytes = 0;
	bank->last_mb = 0;
}

/* Free all retained slice buffers for one bank on stream stop. */
static void avd_h264_free_bank_slices(struct avd_ctx *ctx, struct avd_bank *bank)
{
	if (bank->slices) {
		for (size_t i = 0; i < bank->alloc_slice_num; i++)
			avd_buf_free(ctx->dev, &bank->slices[i]);
	}
	avd_h264_drop_bank_slices(bank);
}

/*
 * CAPTURE stopped: vb2 returned the held picture's destination and forgot the
 * timestamps of its references, so the slices still to come could not pin
 * the references its header names. Drop the picture and its program.
 */
static void avd_h264_cap_stop(struct avd_ctx *ctx)
{
	struct avd_h264_ctx *h264_ctx = ctx->priv;
	struct vb2_queue *q = &ctx->fh.m2m_ctx->cap_q_ctx.q;
	struct avd_bank *bank;
	unsigned int i, id;

	if (!h264_ctx)
		return;
	bank = h264_ctx->b;
	if (!bank->busy || bank->submitted)
		return;

	id = bank - h264_ctx->bank + 1;
	for (i = 0; i < q->max_num_buffers; i++) {
		struct vb2_buffer *vb = vb2_get_buffer(q, i);

		if (vb && vb2_to_avd_decoded_buf(vb)->bank == id)
			vb2_to_avd_decoded_buf(vb)->bank = 0;
	}
	avd_h264_drop_bank_slices(bank);
	bank->busy = false;
	kvfree(ctx->job.segments);
	ctx->job.segments = NULL;
	ctx->job.max = 0;
	ctx->job.cap = 0;
}

static void avd_h264_stop(struct avd_ctx *ctx)
{
	struct avd_h264_ctx *h264_ctx = ctx->priv;
	struct avd_dev *dev = ctx->dev;
	unsigned int i;

	ctx->max_frames = 1;
	ctx->scratch_sized = false;
	if (!h264_ctx)
		return;

	for (i = 0; i < AVD_H264_BANKS; i++) {
		struct avd_bank *bank = &h264_ctx->bank[i];

		avd_buf_free(dev, &bank->bufs.pipe_state);
		avd_buf_free(dev, &bank->bufs.inst);
		avd_buf_free(dev, &bank->bufs.above_info);
		avd_buf_free(dev, &bank->bufs.lf_above_info);
		avd_buf_free(dev, &bank->bufs.lf_above);
		avd_buf_free(dev, &bank->bufs.ip_above);
		avd_buf_free(dev, &bank->bufs.mv_above_info);
		avd_h264_free_bank_slices(ctx, bank);
		kfree(bank->slices);
	}

	kfree(h264_ctx);
	ctx->priv = NULL;
}

VISIBLE_IF_KUNIT size_t
avd_h264_start_slices(const struct v4l2_ctrl_h264_sps *sps);

static int avd_h264_start(struct avd_ctx *ctx)
{
	struct avd_h264_ctx *h264_ctx;
	struct v4l2_ctrl *ctrl;
	int ret;

	ctrl = v4l2_ctrl_find(&ctx->ctrl_hdl, V4L2_CID_STATELESS_H264_SPS);
	if (!ctrl)
		return -EINVAL;

	/*
	 * Pre-streaming format-negotiation controls (for example Chromium's
	 * V4L2VideoDecoder::SetExtCtrlsInit) populate chroma format and bit
	 * depth with flags and dimensions zeroed before the first frame
	 * request supplies the parsed SPS. Allow that minimal init control
	 * here while rejecting populated interlaced SPS structs upfront;
	 * avd_h264_run() enforces full avd_h264_validate_sps() per frame.
	 */
	ret = avd_h264_validate_sps_ctrl(ctx, ctrl->p_cur.p_h264_sps, false);
	if (ret)
		return ret;

	h264_ctx = kzalloc(sizeof(*h264_ctx), GFP_KERNEL_ACCOUNT);
	if (!h264_ctx)
		return -ENOMEM;

	ctx->priv = h264_ctx;
	/* Overlap pictures only where the firmware chains VP to PP itself. */
	h264_ctx->nbanks = avd_qfw_picture_banks(ctx->dev, AVD_CODEC_H264);
	h264_ctx->b = &h264_ctx->bank[0];

	for (unsigned int i = 0; i < h264_ctx->nbanks; i++) {
		struct avd_bank *bank = &h264_ctx->bank[i];

		bank->alloc_slice_num =
			avd_h264_start_slices(ctrl->p_cur.p_h264_sps);
		bank->slices = kcalloc(bank->alloc_slice_num,
				       sizeof(*bank->slices), GFP_KERNEL_ACCOUNT);
		if (!bank->slices) {
			ret = -ENOMEM;
			goto err_free_ctx;
		}

		ret = avd_h264_alloc_bufs(ctx, bank);
		if (ret)
			goto err_free_ctx;
	}
	ctx->max_frames = h264_ctx->nbanks;
	/* avd_h264_alloc_bufs() sized the scratch rows for this depth */
	ctx->scratch_fmt = ctx->image_fmt;
	ctx->scratch_sized = true;

	return 0;

err_free_ctx:
	avd_h264_stop(ctx);
	return ret;
}

static int avd_h264_run_preamble(struct avd_ctx *ctx, struct avd_h264_run *run)
{
	struct avd_h264_ctx *h264_ctx = ctx->priv;
	u32 dst_len;

	avd_run_preamble(ctx, &run->base);

	dst_len = run->base.bufs.dst->vb2_buf.planes[0].length;
	run->addresses.mv_color = run->base.y_out +
				  avd_h264_mv_offset(ctx, dst_len);

	if (run->base.setup_err)
		return run->base.setup_err;

	/*
	 * The checks in avd_h264_run() and the builders must see the same
	 * parameters, and the controls can be set again at any time: use
	 * copies.
	 */
	if (avd_ctrl_copy(ctx, V4L2_CID_STATELESS_H264_DECODE_MODE,
			  &run->decode_mode, sizeof(run->decode_mode)) ||
	    avd_ctrl_copy(ctx, V4L2_CID_STATELESS_H264_START_CODE,
			  &run->start_code, sizeof(run->start_code)) ||
	    avd_ctrl_copy(ctx, V4L2_CID_STATELESS_H264_DECODE_PARAMS,
			  &h264_ctx->params.decode_params,
			  sizeof(h264_ctx->params.decode_params)) ||
	    avd_ctrl_copy(ctx, V4L2_CID_STATELESS_H264_SPS,
			  &h264_ctx->params.sps,
			  sizeof(h264_ctx->params.sps)) ||
	    avd_ctrl_copy(ctx, V4L2_CID_STATELESS_H264_PPS,
			  &h264_ctx->params.pps,
			  sizeof(h264_ctx->params.pps)) ||
	    avd_ctrl_copy(ctx, V4L2_CID_STATELESS_H264_SCALING_MATRIX,
			  &h264_ctx->params.scaling_matrix,
			  sizeof(h264_ctx->params.scaling_matrix)))
		return -EINVAL;

	if (run->decode_mode == V4L2_STATELESS_H264_DECODE_MODE_SLICE_BASED &&
	    (avd_ctrl_copy(ctx, V4L2_CID_STATELESS_H264_SLICE_PARAMS,
			   &h264_ctx->params.slice_params,
			   sizeof(h264_ctx->params.slice_params)) ||
	     avd_ctrl_copy(ctx, V4L2_CID_STATELESS_H264_PRED_WEIGHTS,
			   &h264_ctx->params.pred_weights,
			   sizeof(h264_ctx->params.pred_weights))))
		return -EINVAL;

	run->decode_params = &h264_ctx->params.decode_params;
	run->sps = &h264_ctx->params.sps;
	run->pps = &h264_ctx->params.pps;
	run->slice_params = &h264_ctx->params.slice_params;
	run->scaling_matrix = &h264_ctx->params.scaling_matrix;
	run->pred_weights = &h264_ctx->params.pred_weights;

	/* The CPU fills 4:0:0 chroma into linear rows, which Interchange lacks. */
	if (!run->sps->chroma_format_idc &&
	    avd_fmt_is_interchange(ctx->decoded_fmt.fmt.pix_mp.pixelformat))
		return -EINVAL;

	return 0;
}

static int avd_h264_realloc_slices(struct avd_ctx *ctx, size_t max_slices)
{
	struct avd_h264_ctx *h264_ctx = ctx->priv;
	void *tmp;
	size_t old_alloc_slice_num = h264_ctx->b->alloc_slice_num;
	size_t alloc_slice_num;

	tmp = h264_ctx->b->slices;
	/* grow by half, and by at least one for a one-row picture */
	alloc_slice_num = old_alloc_slice_num +
			  max_t(size_t, old_alloc_slice_num / 2, 1);
	alloc_slice_num = min(alloc_slice_num, max_slices);
	h264_ctx->b->slices = kcalloc(alloc_slice_num, sizeof(*h264_ctx->b->slices),
				   GFP_KERNEL);
	if (!h264_ctx->b->slices) {
		/* make deallocating a little easier */
		h264_ctx->b->slices = tmp;
		return -ENOMEM;
	}

	h264_ctx->b->alloc_slice_num = alloc_slice_num;
	if (old_alloc_slice_num)
		memcpy(h264_ctx->b->slices, tmp,
		       sizeof(*h264_ctx->b->slices) * old_alloc_slice_num);
	kfree(tmp);

	/* a slice that arrives before the frame's header has no job table yet */
	if (!ctx->job.segments || !ctx->job.max)
		return 0;

	if (alloc_slice_num + 1 > ctx->job.cap) {
		tmp = ctx->job.segments;
		ctx->job.segments = kvcalloc(alloc_slice_num + 1,
					     sizeof(*ctx->job.segments),
					     GFP_KERNEL);
		if (!ctx->job.segments) {
			ctx->job.segments = tmp;
			return -ENOMEM;
		}

		memcpy(ctx->job.segments, tmp,
		       sizeof(*ctx->job.segments) * (ctx->job.num + 1));
		kvfree(tmp);
		ctx->job.cap = alloc_slice_num + 1;
	} else {
		for (size_t i = ctx->job.max; i < alloc_slice_num + 1; i++)
			ctx->job.segments[i].num = 0;
	}
	ctx->job.max = alloc_slice_num + 1;

	return 0;
}

/*
 * Check that every reference in the slice's ref lists points at a DPB entry
 * that is VALID. stream_refs() only pushes a reference header (and its RVRA
 * addresses) for VALID entries and the slice command indexes their packed
 * header slots, so a reference to any other entry makes the VP dereference an
 * uninitialised reference slot: that ends in a DART translation fault, a
 * frame that never completes and a watchdog reset of the VP, which also
 * disturbs the other contexts. It happens whenever a client starts decoding
 * on a non-IDR frame (joining a live RTSP stream mid-GOP): ffmpeg's
 * v4l2request hwaccel leaves the index of a missing reference at 0 and the
 * DPB is empty. Refuse such slices before anything is pushed; the client gets
 * the capture buffer back with V4L2_BUF_FLAG_ERROR, as for corrupt input.
 */
static bool avd_h264_refs_valid(const struct avd_h264_run *run)
{
	const struct v4l2_ctrl_h264_slice_params *sl = run->slice_params;
	const struct v4l2_h264_dpb_entry *dpb = run->decode_params->dpb;
	const struct v4l2_h264_reference *lists[2] = {
		sl->ref_pic_list0, sl->ref_pic_list1
	};
	u32 num[2] = {
		sl->num_ref_idx_l0_active_minus1 + 1,
		sl->num_ref_idx_l1_active_minus1 + 1
	};
	int nlists;

	if (sl->slice_type == V4L2_H264_SLICE_TYPE_P)
		nlists = 1;
	else if (sl->slice_type == V4L2_H264_SLICE_TYPE_B)
		nlists = 2;
	else
		return true;

	for (int l = 0; l < nlists; l++) {
		if (num[l] > V4L2_H264_REF_LIST_LEN)
			return false;
		for (u32 i = 0; i < num[l]; i++) {
			u8 idx = lists[l][i].index;

			if (idx >= V4L2_H264_NUM_DPB_ENTRIES ||
			    !(dpb[idx].flags & V4L2_H264_DPB_ENTRY_FLAG_VALID))
				return false;
		}
	}

	return true;
}

/*
 * Pin and check the CAPTURE buffers that stream_refs() and the B slice
 * colocated MV address take from the DPB timestamps, before any of their
 * addresses is read. A timestamp with no buffer falls back to the
 * destination buffer.
 */
static bool avd_h264_refs_backed(struct avd_ctx *ctx,
				 const struct avd_h264_run *run)
{
	const struct v4l2_ctrl_h264_slice_params *sl = run->slice_params;
	const struct v4l2_h264_dpb_entry *dpb = run->decode_params->dpb;
	struct vb2_buffer *vb;

	for (int i = 0; i < ARRAY_SIZE(run->decode_params->dpb); i++) {
		if (!(dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_VALID))
			continue;
		vb = avd_find_ref(ctx, dpb[i].reference_ts);
		if (vb && !avd_h264_cap_backed(ctx, vb))
			return false;
	}

	if (sl->slice_type == V4L2_H264_SLICE_TYPE_B) {
		vb = avd_find_ref(ctx,
				  dpb[sl->ref_pic_list1[0].index].reference_ts);
		if (vb && !avd_h264_cap_backed(ctx, vb))
			return false;
	}

	return true;
}

/*
 * Every slice codes at least one macroblock, so a picture has no more slices
 * than macroblocks, counting both fields of a frame.
 */
static size_t avd_h264_max_slices(const struct v4l2_ctrl_h264_sps *sps)
{
	size_t mbs = (size_t)(sps->pic_width_in_mbs_minus1 + 1) *
		     (sps->pic_height_in_map_units_minus1 + 1);

	if (!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY))
		mbs *= 2;

	return min_t(size_t, mbs, MAX_SLICES);
}

/* Slice table entries made at STREAMON: one slice per row to begin with. */
VISIBLE_IF_KUNIT size_t
avd_h264_start_slices(const struct v4l2_ctrl_h264_sps *sps)
{
	return min_t(size_t, sps->pic_height_in_map_units_minus1 + 1,
		     avd_h264_max_slices(sps));
}
EXPORT_SYMBOL_IF_KUNIT(avd_h264_start_slices);

/*
 * Coded data held for one picture. A picture of PCM macroblocks is about the
 * size of the decoded one and emulation prevention adds at most one byte for
 * every two, so twice the decoded buffer is enough; MAX_SLICES pages leave
 * room for small pictures cut into many slices.
 */
static size_t avd_h264_slice_budget(size_t decoded_size)
{
	return max_t(size_t, 2 * decoded_size, MAX_SLICES * PAGE_SIZE);
}

/* Check that one more slice of len bytes fits in the current picture. */
VISIBLE_IF_KUNIT bool avd_h264_slice_fits(const struct v4l2_ctrl_h264_sps *sps,
					  size_t held, size_t held_bytes,
					  u32 len, size_t decoded_size)
{
	return held < avd_h264_max_slices(sps) &&
	       held_bytes + PAGE_ALIGN((size_t)len) <=
	       avd_h264_slice_budget(decoded_size);
}

/*
 * Start a new picture in a bank no unretired picture uses, and remember the
 * bank in its CAPTURE buffer so retirement frees the right one.
 */
static int avd_h264_pick_bank(struct avd_ctx *ctx, struct vb2_v4l2_buffer *dst)
{
	struct avd_h264_ctx *h264_ctx = ctx->priv;
	struct avd_bank *bank = NULL;
	unsigned int i;

	/* A picture whose last slice never came: start over in its bank. */
	if (h264_ctx->b->busy && !h264_ctx->b->submitted)
		bank = h264_ctx->b;
	for (i = 0; !bank && i < h264_ctx->nbanks; i++)
		if (!h264_ctx->bank[i].busy)
			bank = &h264_ctx->bank[i];
	if (!bank)
		return -EBUSY;
	avd_h264_drop_bank_slices(bank);
	bank->busy = true;
	bank->pending_intra = true;
	bank->submitted = NULL;
	bank->dst = vb2_to_avd_decoded_buf(&dst->vb2_buf);
	bank->dst_gen = avd_ref_buf_gen(ctx, bank->dst);
	h264_ctx->b = bank;
	/* 0 means no bank, so a stale or missing value never frees one. */
	bank->dst->bank = bank - h264_ctx->bank + 1;
	return 0;
}

/*
 * The header of a held picture holds the DMA addresses of its first slice's
 * destination. A later slice continues that picture only while m2m still
 * holds that destination, in the same memory: a flush returns a held
 * destination without CAPTURE STREAMOFF, and the buffer can come back as
 * the next destination, with its bank marker, in new memory.
 */
static bool avd_h264_held_dst_kept(struct avd_ctx *ctx, struct avd_bank *bank,
				   struct vb2_v4l2_buffer *dst, bool first)
{
	struct avd_h264_ctx *h264_ctx = ctx->priv;
	struct avd_decoded_buffer *buf = vb2_to_avd_decoded_buf(&dst->vb2_buf);

	if (!bank->busy || bank->submitted ||
	    buf->bank != bank - h264_ctx->bank + 1 || buf != bank->dst)
		return false;

	return first || (dst->is_held &&
			 avd_ref_buf_gen(ctx, buf) == bank->dst_gen);
}

/*
 * Drop a held picture that can no longer be finished. CAPTURE buffers are
 * freed only after STREAMOFF, whose cap_stop() drops the picture, so the
 * destination of its first slice is still a valid buffer here.
 */
static void avd_h264_discard_held(struct avd_ctx *ctx,
				  struct vb2_v4l2_buffer *dst)
{
	struct avd_h264_ctx *h264_ctx = ctx->priv;
	struct avd_bank *bank = h264_ctx->b;
	struct avd_decoded_buffer *buf = vb2_to_avd_decoded_buf(&dst->vb2_buf);
	unsigned int id = bank - h264_ctx->bank + 1;

	if (!bank->busy || bank->submitted)
		return;
	if (bank->dst->bank == id)
		bank->dst->bank = 0;
	if (buf->bank == id)
		buf->bank = 0;
	avd_h264_drop_bank_slices(bank);
	bank->busy = false;
}

/* A rejected slice must never release the other picture's DMA-owned bank. */
static void avd_h264_abort_picture(struct avd_ctx *ctx,
				   struct vb2_v4l2_buffer *dst)
{
	struct avd_h264_ctx *h264_ctx = ctx->priv;
	struct avd_bank *bank = h264_ctx->b;
	struct avd_decoded_buffer *buf = vb2_to_avd_decoded_buf(&dst->vb2_buf);

	if (!bank->busy || bank->submitted ||
	    buf->bank != bank - h264_ctx->bank + 1)
		return;
	avd_h264_drop_bank_slices(bank);
	bank->busy = false;
	buf->bank = 0;
}

/*
 * A held CAPTURE buffer never holds a decoded picture: a picture goes to the
 * hardware only with its last slice, which clears HOLD, and frame-based mode
 * rejects HOLD. Drop the picture of the buffer FLUSH returns, so its bank,
 * slices and marker do not outlive it. The marker goes even when OUTPUT
 * STREAMOFF already freed the banks, so a later done() of this buffer never
 * takes a stale index for a bank it owns.
 */
static bool avd_h264_flush_held(struct avd_ctx *ctx,
				struct vb2_v4l2_buffer *dst)
{
	struct avd_h264_ctx *h264_ctx = ctx->priv;
	struct avd_decoded_buffer *buf = vb2_to_avd_decoded_buf(&dst->vb2_buf);
	struct avd_bank *bank;

	if (h264_ctx) {
		bank = h264_ctx->b;
		if (bank->busy && !bank->submitted && bank->dst == buf) {
			avd_h264_discard_held(ctx, dst);
			kvfree(ctx->job.segments);
			ctx->job.segments = NULL;
			ctx->job.max = 0;
			ctx->job.cap = 0;
		}
	}
	buf->bank = 0;
	return true;
}

static int avd_h264_run_frame(struct avd_ctx *ctx, struct avd_h264_run *run)
{
	struct avd_h264_ctx *h264_ctx = ctx->priv;
	struct v4l2_h264_reflist_builder reflist_builder;
	struct avd_h264_nalu nalu;
	size_t max_slices, num_slices, slice_idx;
	u32 payload_len, cursor, last_mb;
	const u8 *data;
	bool is_idr = false;
	int ret;

	/* Abort any stale unfinished slice-based picture if mode switched. */
	if (h264_ctx->b->busy && !h264_ctx->b->submitted) {
		struct avd_decoded_buffer *dst_buf =
			vb2_to_avd_decoded_buf(&run->base.bufs.dst->vb2_buf);

		if (dst_buf->bank == h264_ctx->b - h264_ctx->bank + 1)
			dst_buf->bank = 0;
		avd_h264_drop_bank_slices(h264_ctx->b);
		h264_ctx->b->busy = false;
	}
	kvfree(ctx->job.segments);
	ctx->job.segments = NULL;
	ctx->job.max = 0;
	ctx->job.cap = 0;

	if (run->base.bufs.src->flags & V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF) {
		dev_dbg_ratelimited(ctx->dev->dev,
				    "HOLD_CAPTURE_BUF is unsupported in frame-based H.264 mode\n");
		return -EINVAL;
	}

	payload_len = vb2_get_plane_payload(&run->base.bufs.src->vb2_buf, 0);
	data = vb2_plane_vaddr(&run->base.bufs.src->vb2_buf, 0);
	if (!data || !payload_len)
		return -EINVAL;

	max_slices = avd_h264_max_slices(run->sps);
	cursor = 0;
	num_slices = 0;
	while ((ret = avd_h264_next_frame_nalu(data, payload_len,
					       run->start_code,
					       &cursor, &nalu)) > 0) {
		num_slices++;
		if (num_slices > max_slices) {
			dev_err_ratelimited(ctx->dev->dev,
					    "too many slices in H.264 frame, dropping it\n");
			return -EINVAL;
		}
	}
	if (ret < 0 || !num_slices) {
		dev_dbg_ratelimited(ctx->dev->dev,
				    "no valid H.264 slice NALUs in frame buffer\n");
		return -EINVAL;
	}

	ret = avd_h264_pick_bank(ctx, run->base.bufs.dst);
	if (ret)
		return ret;

	h264_ctx->b->monochrome = run->sps->chroma_format_idc == 0;

	ret = avd_init_job(ctx, AVD_CODEC_H264, num_slices + 1);
	if (ret)
		return ret;

	v4l2_h264_init_reflist_builder(&reflist_builder, run->decode_params,
				       run->sps, run->decode_params->dpb);
	run->num_valid = avd_h264_num_refs(run->decode_params);
	run->cur_poc = reflist_builder.cur_pic_order_count;

	v4l2_h264_build_p_ref_list(&reflist_builder, h264_ctx->reflists.p);
	v4l2_h264_build_b_ref_lists(&reflist_builder, h264_ctx->reflists.b0,
				    h264_ctx->reflists.b1);

	cursor = 0;
	slice_idx = 0;
	last_mb = 0;
	while ((ret = avd_h264_next_frame_nalu(data, payload_len,
					       run->start_code,
					       &cursor, &nalu)) > 0) {
		u32 slice_data_off;
		u8 slice_bit_off;

		if (slice_idx == 0)
			is_idr = nalu.nal_unit_type == 5;
		else if ((nalu.nal_unit_type == 5) != is_idr)
			return -EINVAL;

		ret = avd_h264_parse_slice_header(data + nalu.off, nalu.len,
						  nalu.nal_ref_idc,
						  nalu.nal_unit_type,
						  run->sps, run->pps,
						  run->decode_params,
						  reflist_builder.num_valid,
						  h264_ctx->reflists.p,
						  h264_ctx->reflists.b0,
						  h264_ctx->reflists.b1,
						  &h264_ctx->params.slice_params,
						  &h264_ctx->params.pred_weights,
						  &slice_data_off,
						  &slice_bit_off);
		if (ret)
			return ret;

		if (!avd_h264_slice_order_supported(slice_idx, last_mb,
						    run->slice_params->first_mb_in_slice)) {
			dev_err_ratelimited(ctx->dev->dev,
					    "H.264 arbitrary slice order (ASO) is unsupported\n");
			return -EINVAL;
		}

		if (!avd_h264_refs_valid(run)) {
			dev_dbg_ratelimited(ctx->dev->dev,
					    "slice references an invalid DPB entry, dropping frame\n");
			return -EINVAL;
		}

		if (!avd_h264_refs_backed(ctx, run)) {
			dev_dbg_ratelimited(ctx->dev->dev,
					    "slice references a CAPTURE buffer without memory, dropping frame\n");
			return -EINVAL;
		}

		if (slice_idx == 0)
			stream_hdr(ctx, run);

		ctx->job.num++;
		stream_slice_data(ctx, run,
				  run->base.coded_in + nalu.off + slice_data_off,
				  nalu.len - slice_data_off, slice_bit_off);

		last_mb = run->slice_params->first_mb_in_slice;
		slice_idx++;
	}
	if (ret < 0 || slice_idx != num_slices)
		return -EINVAL;

	return 0;
}

static int avd_h264_run(struct avd_ctx *ctx)
{
	struct avd_h264_ctx *h264_ctx = ctx->priv;
	struct v4l2_h264_reflist_builder reflist_builder;
	struct avd_h264_run run;
	struct avd_h264_pic_size pic;
	size_t held = h264_ctx->b->busy && !h264_ctx->b->submitted ?
		      h264_ctx->b->slice_num : 0;
	int ret;

	ret = avd_h264_run_preamble(ctx, &run);
	if (ret)
		goto err_free_jobs;

	/* Recheck controls applied from this request before building instructions. */
	ret = avd_h264_validate_sps(ctx, run.sps);
	if (!ret)
		ret = avd_check_run_image_fmt(ctx,
					      avd_h264_sps_image_fmt(run.sps));
	if (!ret)
		ret = avd_check_ix_grid(ctx,
					(run.sps->pic_width_in_mbs_minus1 + 1) * 16,
					(run.sps->pic_height_in_map_units_minus1 + 1) * 16 *
					(run.sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY ?
					 1 : 2));
	if (!ret)
		ret = avd_h264_validate_pps(ctx, run.pps);
	if (ret)
		goto err_free_jobs;

	if (!avd_h264_mode_supported(run.decode_mode, run.start_code)) {
		ret = -EINVAL;
		goto err_free_jobs;
	}

	if (run.decode_mode == V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED) {
		ret = avd_h264_run_frame(ctx, &run);
		if (ret)
			goto err_free_jobs;
		avd_run_postamble(ctx, &run.base);
		ctx->job_fifo = h264_ctx->b->bufs.inst.addr;
		h264_ctx->b->submitted = ctx->dev->building;
		return avd_submit_job(ctx);
	}

	ret = avd_h264_validate_slice(ctx, run.slice_params);
	if (ret)
		goto err_free_jobs;

	/* Check before pick_bank() can discard an unfinished picture's slices. */
	if (!avd_h264_slice_order_supported(held, h264_ctx->b->last_mb,
					    run.slice_params->first_mb_in_slice)) {
		dev_err_ratelimited(ctx->dev->dev,
				    "H.264 arbitrary slice order (ASO) is unsupported\n");
		ret = -EINVAL;
		goto err_free_jobs;
	}

	/* The slice starts in its picture; later slices keep the held picture's size. */
	pic = avd_h264_pic_size(run.sps, run.decode_params);
	if (!avd_h264_slice_in_picture(&pic, run.sps, run.decode_params,
				       run.slice_params->first_mb_in_slice) ||
	    (held && !avd_h264_same_pic_size(&pic, &h264_ctx->b->pic))) {
		dev_err_ratelimited(ctx->dev->dev,
				    "H.264 slice at macroblock %u is outside its %llu macroblock picture\n",
				    run.slice_params->first_mb_in_slice, pic.mbs);
		ret = -EINVAL;
		goto err_free_jobs;
	}

	if (is_new_frame(run.slice_params)) {
		ret = avd_h264_pick_bank(ctx, run.base.bufs.dst);
		if (ret)
			goto err_free_jobs;
		h264_ctx->b->pic = pic;
	}

	if (!avd_h264_held_dst_kept(ctx, h264_ctx->b, run.base.bufs.dst,
				    is_new_frame(run.slice_params))) {
		dev_dbg_ratelimited(ctx->dev->dev,
				    "held picture lost its destination, dropping it\n");
		avd_h264_discard_held(ctx, run.base.bufs.dst);
		ret = -EINVAL;
		goto err_free_jobs;
	}

	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	u32 payload_len = vb2_get_plane_payload(&src->vb2_buf, 0);
	const u8 *data = vb2_plane_vaddr(&src->vb2_buf, 0);

	if (!data || !avd_h264_find_slice_data(data, payload_len,
					       avd_h264_header_len(&run),
					       &run.slice_data_off)) {
		dev_dbg_ratelimited(ctx->dev->dev,
				    "slice has no data after its header\n");
		ret = -EINVAL;
		goto err_free_jobs;
	}

	if (!avd_h264_slice_fits(run.sps, h264_ctx->b->slice_num,
				 h264_ctx->b->slice_bytes, payload_len,
				 ctx->decoded_fmt.fmt.pix_mp.plane_fmt[0].sizeimage)) {
		dev_err_ratelimited(ctx->dev->dev,
				    "too many slices for one picture, dropping it\n");
		ret = -EINVAL;
		goto err_free_jobs;
	}

	if (h264_ctx->b->slice_num >= h264_ctx->b->alloc_slice_num) {
		ret = avd_h264_realloc_slices(ctx, avd_h264_max_slices(run.sps));
		if (ret)
			goto err_free_jobs;
	}

	if (run.base.bufs.src->flags & V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF) {
		struct avd_buf *slice_buf;

		slice_buf = &h264_ctx->b->slices[h264_ctx->b->slice_num];
		if (!slice_buf->cpu || slice_buf->size < payload_len) {
			ret = avd_buf_alloc(ctx->dev, slice_buf, payload_len);
			if (ret)
				goto err_free_jobs;
		}
		memcpy(slice_buf->cpu, data, payload_len);
		run.slice_addr = slice_buf->addr;
	} else {
		/*
		 * Final (and single-slice) OUTPUT buffers remain DMA-mapped
		 * until hardware completion, so point hardware directly at them.
		 */
		run.slice_addr = run.base.coded_in;
	}
	run.slice_len = payload_len;
	h264_ctx->b->slice_num++;
	h264_ctx->b->last_mb = run.slice_params->first_mb_in_slice;
	h264_ctx->b->slice_bytes += PAGE_ALIGN((size_t)payload_len);
	h264_ctx->b->monochrome = run.sps->chroma_format_idc == 0;

	/* Build the P/B{0,1} ref lists. */
	v4l2_h264_init_reflist_builder(&reflist_builder, run.decode_params,
				       run.sps, run.decode_params->dpb);

	/* stream_refs() emits VALID entries, including inactive references. */
	run.num_valid = avd_h264_num_refs(run.decode_params);
	run.cur_poc = reflist_builder.cur_pic_order_count;

	v4l2_h264_build_p_ref_list(&reflist_builder, h264_ctx->reflists.p);
	v4l2_h264_build_b_ref_lists(&reflist_builder, h264_ctx->reflists.b0,
				    h264_ctx->reflists.b1);

	if (!avd_h264_refs_valid(&run)) {
		dev_dbg_ratelimited(ctx->dev->dev,
				    "slice references an invalid DPB entry, dropping frame\n");
		ret = -EINVAL;
		goto err_free_jobs;
	}

	if (!avd_h264_refs_backed(ctx, &run)) {
		dev_dbg_ratelimited(ctx->dev->dev,
				    "slice references a CAPTURE buffer without memory, dropping frame\n");
		ret = -EINVAL;
		goto err_free_jobs;
	}

	if (!avd_h264_held_refs_kept(ctx, h264_ctx->b, &run,
				     is_new_frame(run.slice_params))) {
		dev_dbg_ratelimited(ctx->dev->dev,
				    "references of the held picture changed, dropping it\n");
		ret = -EINVAL;
		goto err_free_jobs;
	}

	if (is_new_frame(run.slice_params)) {
		/* the header segment plus one per slice */
		ret = avd_init_job(ctx, AVD_CODEC_H264,
				   h264_ctx->b->alloc_slice_num + 1);
		if (ret)
			goto err_free_jobs;
		stream_hdr(ctx, &run);
	}

	if (!ctx->job.segments || !ctx->job.max) {
		ret = -EINVAL;
		goto err_free_jobs;
	}

	ctx->job.num++;
	stream_slice(ctx, &run);
	avd_run_postamble(ctx, &run.base);

	if (run.base.bufs.src->flags & V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF) {
		avd_job_finish(ctx, VB2_BUF_STATE_DONE);
		return 0;
	}

	ctx->job_fifo = h264_ctx->b->bufs.inst.addr;
	h264_ctx->b->submitted = ctx->dev->building;
	return avd_submit_job(ctx);

err_free_jobs:
	avd_h264_abort_picture(ctx, run.base.bufs.dst);
	kvfree(ctx->job.segments);
	ctx->job.segments = NULL;
	ctx->job.max = 0;
	ctx->job.cap = 0;
	avd_run_postamble(ctx, &run.base);
	return ret;
}

static void avd_h264_done(struct avd_ctx *ctx, struct vb2_v4l2_buffer *src_buf,
			  struct vb2_v4l2_buffer *dst_buf,
			  enum vb2_buffer_state result)
{
	struct avd_h264_ctx *h264_ctx = ctx->priv;
	struct avd_decoded_buffer *buf;
	struct avd_bank *bank;

	if (src_buf->flags & V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF || !dst_buf)
		return;

	buf = vb2_to_avd_decoded_buf(&dst_buf->vb2_buf);
	if (!buf->bank || buf->bank > h264_ctx->nbanks)
		return;
	bank = &h264_ctx->bank[buf->bank - 1];
	buf->h264_intra = result == VB2_BUF_STATE_DONE && bank->submitted &&
			  bank->pending_intra;
	buf->bank = 0;
	avd_h264_drop_bank_slices(bank);
	bank->busy = false;
	bank->submitted = NULL;

	/* 4:0:0 has no chroma to decode; the picture is grey */
	if (bank->monochrome && result == VB2_BUF_STATE_DONE) {
		const struct v4l2_pix_format_mplane *pix = &ctx->decoded_fmt.fmt.pix_mp;
		struct avd_decoded_buffer *dst =
			vb2_to_avd_decoded_buf(&dst_buf->vb2_buf);

		/* vb2 must return cache ownership before the CPU writes. */
		dst->grey_chroma_offset =
			(size_t)pix->plane_fmt[0].bytesperline * pix->height;
		dst->grey_chroma_10bit =
			ctx->image_fmt == AVD_IMG_FMT_420_10BIT;
	}
}

static enum avd_image_fmt avd_h264_get_image_fmt(struct avd_ctx *ctx,
						 struct v4l2_ctrl *ctrl)
{
	if (ctrl->id != V4L2_CID_STATELESS_H264_SPS)
		return AVD_IMG_FMT_ANY;

	return avd_h264_sps_image_fmt(ctrl->p_new.p_h264_sps);
}

static void avd_h264_adjust_decoded_fmt(struct avd_ctx *ctx,
					struct v4l2_pix_format_mplane *pix_mp)
{
	/*
	 * Keep the MV table outside the Interchange image, see
	 * avd_h264_mv_offset(). The table is placed for the coded size, which
	 * can be wider than an Interchange image on 32-pixel tile columns.
	 */
	if (avd_fmt_is_interchange(pix_mp->pixelformat))
		pix_mp->plane_fmt[0].sizeimage =
			ALIGN(pix_mp->plane_fmt[0].sizeimage, AVD_ALIGN);
	pix_mp->plane_fmt[0].sizeimage +=
		mv_color_size(ctx, max(pix_mp->width, fmt_width(ctx)),
			      max(pix_mp->height, fmt_height(ctx)));
}

static int avd_h264_try_ctrl(struct avd_ctx *ctx, struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_STATELESS_H264_SPS) {
		struct vb2_queue *vq =
			ctx->fh.m2m_ctx ?
				v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
						V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) :
				NULL;

		return avd_h264_validate_sps_ctrl(ctx, ctrl->p_new.p_h264_sps,
						  vq && vb2_is_streaming(vq));
	}
	if (ctrl->id == V4L2_CID_STATELESS_H264_PPS)
		return avd_h264_validate_pps(ctx, ctrl->p_new.p_h264_pps);
	if (ctrl->id == V4L2_CID_STATELESS_H264_SLICE_PARAMS)
		return avd_h264_validate_slice(ctx, ctrl->p_new.p_h264_slice_params);

	return 0;
}

static void avd_h264_submit(struct avd_ctx *ctx)
{
	writel_relaxed(
		AVD_OP_EXEC |
			AVD_OP_EXEC_FLAG_START_REV4(
				ctx->dev->variant->revision == 4) |
			AVD_OP_EXEC_FLAG_START_REV3(
				ctx->dev->variant->revision == 3) |
			AVD_OP_EXEC_FIFO_IDX(ctx->fifo_idx) |
			AVD_OP_EXEC_FIFO_MASK(ctx->dev->variant->fifo_slots),
		ctx->dev->ctrl + ctx->dev->variant->submit_offset);
}

const struct avd_coded_fmt_ops avd_h264_fmt_ops = {
	.adjust_decoded_fmt = avd_h264_adjust_decoded_fmt,
	.start = avd_h264_start,
	.stop = avd_h264_stop,
	.cap_stop = avd_h264_cap_stop,
	.flush_held = avd_h264_flush_held,
	.done = avd_h264_done,
	.run = avd_h264_run,
	.submit = avd_h264_submit,
	.try_ctrl = avd_h264_try_ctrl,
	.get_image_fmt = avd_h264_get_image_fmt,
};
