/* SPDX-License-Identifier: MIT */

#ifndef AVD_INST_H_
#define AVD_INST_H_
/* instruction stream things  */
#include <linux/bitfield.h>
#include <linux/types.h>

#include "avd.h"

#define AVD_OP_EXEC			FIELD_PREP(GENMASK(31, 24), 0x2b)
#define AVD_OP_EXEC_FIFO_MASK(v)	FIELD_PREP(GENMASK(3, 0), v)
#define AVD_OP_EXEC_FIFO_IDX(v)		FIELD_PREP(GENMASK(7, 4), v)
#define AVD_OP_EXEC_FLAG_START_REV3(v)	FIELD_PREP(BIT(8), !!(v))
#define AVD_OP_EXEC_FLAG_START_REV4(v)	FIELD_PREP(BIT(9), !!(v))
#define AVD_OP_EXEC_FLAG_END(v)		FIELD_PREP(BIT(10), !!(v))
#define AVD_OP_EXEC_REV3_VP9_MASK	FIELD_PREP(GENMASK(23, 12), 0xfff)

#define AVD_OP_HDR			FIELD_PREP(GENMASK(31, 20), 0x2db)
#define AVD_OP_HDR_CONST		FIELD_PREP(GENMASK(10, 0), 0x2e0)

/*
 * only for 10 bit.
 * output in packed p010 / nv15 kinda format
 * 10 bits per component. With groups of tree packed into 4 bytes (little
 * endian order)
 *  P  3  2  1
 * [2:10:10:10]
 *
 * additionally, av1 and vp9 need an extra scratch buffer if this is set
 */
#define AVD_OP_HDR_FLAG_PACKED(v)	FIELD_PREP(BIT(10), !!(v))
/* decompress pixel data */
#define AVD_OP_HDR_FLAG_DECOMP(v)	FIELD_PREP(BIT(12), !!(v))
#define AVD_OP_HDR_FLAG_INTRA(v)	FIELD_PREP(BIT(13), !!(v))
#define AVD_OP_HDR_FLAG_PIPE_STATE(v)	FIELD_PREP(BIT(19), !!(v))

#define AVD_OP_WEIGHTS_HDR		FIELD_PREP(GENMASK(31, 20), 0x2dd)
#define AVD_OP_WEIGHTS_HDR_CHROMA(v)	FIELD_PREP(GENMASK(2, 0), v)
#define AVD_OP_WEIGHTS_HDR_LUMA(v)	FIELD_PREP(GENMASK(5, 3), v)
#define AVD_OP_WEIGHTS_HDR_FLAG0(v)	FIELD_PREP(BIT(6), !!(v))
#define AVD_OP_WEIGHTS_HDR_FLAG1(v)	FIELD_PREP(BIT(7), !!(v))

#define AVD_OP_WEIGHTS			FIELD_PREP(GENMASK(31, 20), 0x2de)
#define AVD_OP_WEIGHTS_WEIGHT(v)	FIELD_PREP(GENMASK(8, 0), v)
#define AVD_OP_WEIGHTS_INDEX(v)		FIELD_PREP(GENMASK(12, 9), v)
#define AVD_OP_WEIGHTS_LIST_IDX(v)	FIELD_PREP(BIT(13), v)
/* 1 = luma, 2,3 = chroma[{0,1}] */
#define AVD_OP_WEIGHTS_IDENT(v)		FIELD_PREP(GENMASK(16, 14), v)

#define AVD_OP_OFFSETS			FIELD_PREP(GENMASK(31, 20), 0x2df)
#define AVD_OP_OFFSETS_OFFSET(v)	FIELD_PREP(GENMASK(15, 0), v)

#define AVD_OP_CODED_DATA		FIELD_PREP(GENMASK(31, 20), 0x2d8)
/* High 13 bits of the coded bitstream DMA address; low 32 bits follow. */
#define AVD_OP_CODED_DATA_ADDR_BITS	13
#define AVD_OP_CODED_DATA_ADDR(v)	FIELD_PREP(GENMASK(AVD_OP_CODED_DATA_ADDR_BITS - 1, 0), v)
#define AVD_CODED_DATA_ADDR_BITS	(32 + AVD_OP_CODED_DATA_ADDR_BITS)
#define AVD_OP_CODED_DATA_FLAG0(v)	FIELD_PREP(BIT(13), !!(v))
#define AVD_OP_CODED_DATA_FLAG1(v)	FIELD_PREP(BIT(14), !!(v))
#define AVD_OP_CODED_DATA_BIT_OFF(v)	FIELD_PREP(GENMASK(18, 15), v)

/* not super happy with xy */
#define AVD_OP_SL_LOC			FIELD_PREP(GENMASK(31, 24), 0x2c)
#define AVD_OP_SL_LOC_X(v)		FIELD_PREP(GENMASK(11, 0), v)
#define AVD_OP_SL_LOC_Y(v)		FIELD_PREP(GENMASK(23, 12), v)

#define AVD_OP_SL_DIM_START		FIELD_PREP(GENMASK(31, 24), 0x2a)
#define AVD_OP_SL_DIM_START_X(v)	FIELD_PREP(GENMASK(11, 0), v)
#define AVD_OP_SL_DIM_START_Y(v)	FIELD_PREP(GENMASK(23, 12), v)

/* end is not an op */
#define AVD_SL_DIM_END_X(v)		FIELD_PREP(GENMASK(11, 0), v)
#define AVD_SL_DIM_END_Y(v)		FIELD_PREP(GENMASK(23, 12), v)
#define AVD_SL_DIM_END_COL(v)		FIELD_PREP(GENMASK(27, 24), v)
#define AVD_SL_DIM_END_ROW(v)		FIELD_PREP(GENMASK(31, 28), v)

#define AVD_OP_SL_REF			FIELD_PREP(GENMASK(31, 24), 0x2d)
#define AVD_OP_SL_REF_MAX_MERGE(v)	FIELD_PREP(GENMASK(3, 1), v)

#define AVD_OP_SL_REF_FLAG0(v)		FIELD_PREP(BIT(4), !!(v))
#define AVD_OP_SL_REF_FLAG_CABAC(v)	FIELD_PREP(BIT(5), !!(v))
#define AVD_OP_SL_REF_FLAG1(v)		FIELD_PREP(BIT(6), !!(v))
#define AVD_OP_SL_REF_NUM_L0(v)		FIELD_PREP(GENMASK(15, 11), v)
#define AVD_OP_SL_REF_NUM_L1(v)		FIELD_PREP(GENMASK(10, 7), v)
#define AVD_OP_SL_REF_FLAG2(v)		FIELD_PREP(BIT(15), !!(v))
#define AVD_OP_SL_REF_SLICE_P(v)	FIELD_PREP(BIT(16), !!(v))
#define AVD_OP_SL_REF_SLICE_I(v)	FIELD_PREP(BIT(17), !!(v))
/* not really kinda more like has_ref_and_ref_is_valid_ref */
#define AVD_OP_SL_REF_SLICE_B(v)	FIELD_PREP(BIT(18), !!(v))

#define AVD_OP_QP			FIELD_PREP(GENMASK(31, 20), 0x2d9)
#define AVD_OP_QP_CR_OFF(v)		FIELD_PREP(GENMASK(4, 0), v)
#define AVD_OP_QP_CB_OFF(v)		FIELD_PREP(GENMASK(9, 5), v)
#define AVD_OP_QP_VAL(v)		FIELD_PREP(GENMASK(17, 10), v)

#define AVD_OP_DBLK			FIELD_PREP(GENMASK(31, 20), 0x2da)
#define AVD_OP_DBLK_FLAG_SAO_CHROMA(v)	FIELD_PREP(BIT(6), !!(v))
#define AVD_OP_DBLK_FLAG_SAO_LUMA(v)	FIELD_PREP(BIT(7), !!(v))
#define AVD_OP_DBLK_OFF0(v)		FIELD_PREP(GENMASK(11, 8), v)
#define AVD_OP_DBLK_OFF1(v)		FIELD_PREP(GENMASK(16, 12), v)
#define AVD_OP_DBLK_FLAG_EN(v)		FIELD_PREP(BIT(16), !!(v))
#define AVD_OP_DBLK_FLAG_FULL_EN(v)	FIELD_PREP(BIT(17), !!(v))
#define AVD_OP_DBLK_FLAG_TILES_EN(v)	FIELD_PREP(BIT(18), !!(v))
#define AVD_OP_DBLK_FLAG_PCM_EN(v)	FIELD_PREP(BIT(19), !!(v))

#define AVD_OP_REF			FIELD_PREP(GENMASK(31, 20), 0x2dc)
/* same order as they where submitted */
#define AVD_OP_REF_DBP_IDX(v)		FIELD_PREP(GENMASK(3, 0), v)
#define AVD_OP_REF_LOOP_IDX(v)		FIELD_PREP(GENMASK(7, 4), v)
#define AVD_OP_REF_LIST_IDX(v)		FIELD_PREP(GENMASK(11, 8), v)

/*
 * now comes all common / shared
 */
#define AVD_HDR_CODEC_MODE(v)		FIELD_PREP(GENMASK(28, 24), v)
#define AVD_HDR_WIDTH(v)		FIELD_PREP(GENMASK(15, 0), v)
#define AVD_HDR_HEIGHT(v)		FIELD_PREP(GENMASK(31, 16), v)

#define AVD_HDR_FEAT_H264		FIELD_PREP(GENMASK(3, 0), 10)
#define AVD_HDR_FEAT_PIPE_STATE_EN(v)	FIELD_PREP(GENMASK(7, 4), (v) ? 3 : 0)
#define AVD_HDR_FEAT_H26X		FIELD_PREP(BIT(20), 1)
#define AVD_HDR_FEAT_COMMON		FIELD_PREP(BIT(21), 1)
#define AVD_HDR_FEAT_VP9		FIELD_PREP(BIT(17), 1)


#define AVD_HDR_COMMON_FLAG0(v)		FIELD_PREP(BIT(0), !!(v))
/*
 * this is hevc specifik
 * TODO
 * some of this is likeley wrong, it wont work without the overlap...
 */
#define AVD_HDR_COMMON_TR_INTRA(v)	FIELD_PREP(GENMASK(4, 1), v)
#define AVD_HDR_COMMON_TR_INTER(v)	FIELD_PREP(GENMASK(7, 4), v)
/* luma {transform,coding} block size */
#define AVD_HDR_COMMON_LUMA_TBS(v)	FIELD_PREP(GENMASK(8, 7), v)
#define AVD_HDR_COMMON_MIN_LUMA_TBS(v)	FIELD_PREP(GENMASK(10, 9), v)
#define AVD_HDR_COMMON_LUMA_CBS(v)	FIELD_PREP(GENMASK(12, 11), v)
#define AVD_HDR_COMMON_MIN_LUMA_CBS(v)	FIELD_PREP(GENMASK(14, 13), v)
#define AVD_HDR_COMMON_BIT_DEPTH_L(v)	FIELD_PREP(GENMASK(18, 15), v)
#define AVD_HDR_COMMON_BIT_DEPTH_C(v)	FIELD_PREP(GENMASK(23, 19), v)
/* TODO: did not bother checking max chroma idc */
#define AVD_HDR_COMMON_CHROMA_FORMAT(v)	FIELD_PREP(GENMASK(26, 24), v)

#define AVD_HDR_H26X_QP_OFFSET_CR(v)	FIELD_PREP(GENMASK(4, 0), v)
#define AVD_HDR_H26X_QP_OFFSET_CB(v)	FIELD_PREP(GENMASK(9, 5), v)

#define AVD_SCALING_I0(v)		FIELD_PREP(GENMASK(7, 0), v)
#define AVD_SCALING_I1(v)		FIELD_PREP(GENMASK(15, 8), v)
#define AVD_SCALING_I2(v)		FIELD_PREP(GENMASK(23, 16), v)
#define AVD_SCALING_I3(v)		FIELD_PREP(GENMASK(31, 24), v)

#define AVD_REF_NUM(v)			FIELD_PREP(GENMASK(31, 28), v)
#define AVD_REF_FLAG_CONST		FIELD_PREP(BIT(24), 1)
#define AVD_REF_FLAG_LONG(v)		FIELD_PREP(BIT(17), !!(v))
#define AVD_REF_DELTA_POC(v)		FIELD_PREP(GENMASK(16, 0), v)

/*
 * The VP writes the parsed picture to the instruction FIFO buffer and the PP
 * reads it back. The hardware only gets the base address, so a picture whose
 * parse output runs past the end makes the VP write outside the buffer (DART
 * fault, then a frame timeout). The output grows with the picture area: AV1
 * keyframes coded close to the OUTPUT buffer size used up to 1.8 bytes per
 * pixel at 1080p, 4K and 8K (tools/asahi/avd-fifo-size-tests.py). Size the
 * buffer from the largest picture the stream may decode with headroom over
 * that, keeping the historical 12 MiB as the floor.
 */
#define AVD_FIFO_MIN_SIZE		(12 << 20)
#define AVD_FIFO_BYTES_PER_PIXEL	3
#define AVD_FIFO_ALIGN			(1 << 20)

static inline u32 avd_fifo_size(u32 width, u32 height)
{
	u64 size = (u64)width * height * AVD_FIFO_BYTES_PER_PIXEL;

	size = (size + AVD_FIFO_ALIGN - 1) & ~(u64)(AVD_FIFO_ALIGN - 1);
	return size > AVD_FIFO_MIN_SIZE ? size : AVD_FIFO_MIN_SIZE;
}

static inline u32 swrap(u32 x, u32 w)
{
	return x & (w - 1);
}
static inline bool boolify(u32 v)
{
	return !!(v);
}

static inline void push(struct avd_ctx *ctx, u32 inst)
{
	struct avd_job *job = &ctx->job;
	struct avd_segment *seg;

	if (job->num >= job->max) {
		job->overflow = true;
		return;
	}
	seg = &job->segments[job->num];
	if (seg->num >= AVD_MAX_INST) {
		job->overflow = true;
		return;
	}
	seg->instructions[seg->num++] = inst;
}

/*
 * Shifted addressing (AVD_QUIRK_LSR): instruction-stream addresses and the
 * instruction FIFO base register hold one u32 word of addr >> 8 (40 bits),
 * while compressed-plane addresses hold one u32 word of (addr + offset) >> 7
 * (39 bits). Compressed-plane addressing is the narrowest LSR encoding.
 */
#define AVD_LSR_ADDR_SHIFT		8
#define AVD_LSR_ADDR_BITS		(32 + AVD_LSR_ADDR_SHIFT)
#define AVD_LSR_COMP_ADDR_SHIFT		7
#define AVD_LSR_COMP_ADDR_BITS		(32 + AVD_LSR_COMP_ADDR_SHIFT)

static inline bool avd_addr_fits_bits(u64 addr, unsigned int bits)
{
	if (!bits || bits > 64)
		return false;
	return bits == 64 || (addr >> bits) == 0;
}

static inline void push_address(struct avd_ctx *ctx, dma_addr_t addr)
{
	if (ctx->dev->variant->quirks & AVD_QUIRK_LSR) {
		if (!avd_addr_fits_bits(addr, AVD_LSR_ADDR_BITS)) {
			ctx->job.overflow = true;
			return;
		}
		push(ctx, (u32)((addr >> AVD_LSR_ADDR_SHIFT) & 0xffffffff));
	} else {
		push(ctx, (u32)(addr & 0xffffffff));
		push(ctx, (u32)(addr >> 32));
	}
}
static inline void push_comp(struct avd_ctx *ctx, dma_addr_t addr,
			     u32 offsets[4])
{
	if (ctx->dev->variant->quirks & AVD_QUIRK_LSR) {
		for (int i = 0; i < 4; i++) {
			u64 plane = (u64)addr + offsets[i];

			if (plane < (u64)addr ||
			    !avd_addr_fits_bits(plane, AVD_LSR_COMP_ADDR_BITS)) {
				ctx->job.overflow = true;
				return;
			}
			push(ctx, (u32)((plane >> AVD_LSR_COMP_ADDR_SHIFT) &
					0xffffffff));
		}
	} else {
		for (int i = 0; i < 4; i++) {
			u64 plane = (u64)addr + offsets[i];

			if (plane < (u64)addr) {
				ctx->job.overflow = true;
				return;
			}
			push_address(ctx, plane);
		}
	}
}

static inline void push_coded_data(struct avd_ctx *ctx, dma_addr_t addr,
				   u32 flags)
{
	if (!avd_addr_fits_bits(addr, AVD_CODED_DATA_ADDR_BITS)) {
		ctx->job.overflow = true;
		return;
	}
	push(ctx, AVD_OP_CODED_DATA | flags |
	     AVD_OP_CODED_DATA_ADDR((u32)(addr >> 32)));
	push(ctx, (u32)(addr & 0xffffffff));
}

#ifdef DEBUG_INST
#define push(inst, name)                                           \
	do {                                                       \
		dev_info(ctx->dev->dev, "%8x | %s", (inst), name); \
		push(ctx, inst);                                   \
	} while (0)

#else
#define push(inst, name) push(ctx, inst)
#endif

#ifdef DEBUG_INST_ADDR
#define pusha(inst, name, i)                                                   \
	do {                                                                   \
		dev_info(ctx->dev->dev, "%8llx | %s[%d]", (inst) & 0xffffffff, \
			 name, i);                                             \
		dev_info(ctx->dev->dev, "%8llx | %s[%d] (high)", (inst) >> 32, \
			 name, i);                                             \
		push_address(ctx, inst);                                       \
	} while (0)

#else
#define pusha(inst, name, i) push_address(ctx, inst)
#endif

#endif /* AVD_INST_H_ */
