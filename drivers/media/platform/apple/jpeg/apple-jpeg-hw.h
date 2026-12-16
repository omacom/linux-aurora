/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Apple Silicon JPEG engine: register map, encode and decode job programming.
 *
 * Offsets follow the public m1n1 map (proxyclient/m1n1/hw/jpeg.py, MIT) for
 * the control and 0x1000 blocks. T8140 widens every DMA address to a 64-bit
 * low/high pair, which moves the colour, format and identity registers up.
 */
#ifndef APPLE_JPEG_HW_H
#define APPLE_JPEG_HW_H

#include <linux/align.h>
#include <linux/bits.h>
#include <linux/limits.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/mm.h>
#include <linux/overflow.h>
#include <linux/sizes.h>
#include <linux/types.h>

#define APPLE_JPEG_REG_SIZE		0x4000

#define AJ_MAIN_RUN			0x000
#define AJ_MODE				0x008
#define  AJ_MODE_RESET			0x100
#define  AJ_MODE_SETUP			0x13e
#define  AJ_MODE_IDENTIFY		0x147
#define  AJ_MODE_OPEN			0x17f
#define  AJ_MODE_IDLE			0x743
#define  AJ_MODE_ENCODE			0x74f
#define  AJ_MODE_DECODE			0x757
#define AJ_DEBUG_STATUS			0x00c
#define AJ_IRQ_MASK			0x020
#define AJ_STATUS			0x024
#define  AJ_STATUS_DONE			BIT(0)
#define  AJ_STATUS_ERRORS		GENMASK(7, 1)
#define AJ_CODEC			0x028
#define  AJ_CODEC_422			1
#define  AJ_CODEC_420			3
#define  AJ_CODEC_444			0
#define  AJ_CODEC_GREY			4
#define AJ_CODEC_MODE			0x02c	/* 1 encode */
#define AJ_DECODE_ENABLE		0x034
#define AJ_ENCODE_ENABLE		0x038
#define AJ_CHROMA_HALVE_H		0x03c
#define AJ_CHROMA_HALVE_V		0x044
#define AJ_CHROMA_DOUBLE_H		0x04c
#define AJ_CHROMA_DOUBLE_V		0x054
#define AJ_PX_USE_PLANE1		0x058
#define AJ_PX_MCUS_W			0x05c
#define AJ_PX_MCUS_H			0x060
#define AJ_PX_PLANE0_WIDTH_M1		0x064
#define AJ_PX_PLANE0_HEIGHT_M1		0x068
#define AJ_PX_PLANE0_TILE_H		0x06c
#define AJ_PX_PLANE0_TILE_V		0x070
#define AJ_PX_PLANE0_STRIDE		0x074
#define AJ_PX_PLANE1_WIDTH_M1		0x078
#define AJ_PX_PLANE1_HEIGHT_M1		0x07c
#define AJ_PX_PLANE1_TILE_H		0x080
#define AJ_PX_PLANE1_TILE_V		0x084
#define AJ_PX_PLANE1_STRIDE		0x088
#define AJ_T6050_PX_MODE		0x08c	/* T6050: the input's chroma layout */
#define AJ_PIXEL_FORMAT_YUV_PLANES	4
#define AJ_T6050_PRE_ENCODE		0x1dc	/* T6050: cleared before MODE_ENCODE */
#define AJ_T6050_ENC_CTRL		0x334
#define  AJ_T6050_ENC_CTRL_ENCODE	0x35
#define AJ_T6050_DEC_WIDTH		0x360	/* T6050: decode output width */
#define AJ_T6050_DEC_HEIGHT		0x364	/* T6050: decode output height */
/* Decode geometry and output format, from layout->decode_block_base. */
#define AJ_DEC_MCUS_W			0x00
#define AJ_DEC_MCUS_H			0x04
#define AJ_DEC_RIGHT_PIXELS		0x08
#define AJ_DEC_BOTTOM_PIXELS		0x0c
#define AJ_DEC_RIGHT_SAMPLES		0x10
#define AJ_DEC_BOTTOM_SAMPLES		0x14
#define AJ_DEC_SCALE			0x18
#define AJ_DEC_PIXEL_FORMAT		0x1c
#define  AJ_DEC_FMT_444			0	/* Y plane, CbCr plane */
#define  AJ_DEC_FMT_422			1
#define  AJ_DEC_FMT_420			2
#define AJ_JPEG_IO_FLAGS		0x1000
#define  AJ_IO_FLAGS_ORDER		(BIT(4) | BIT(5))
#define  AJ_IO_FLAGS_422		1
#define  AJ_IO_FLAGS_420		2
#define  AJ_IO_FLAGS_444		0
#define  AJ_IO_FLAGS_GREY		3
#define  AJ_IO_FLAGS_T6050		BIT(7)
#define  AJ_IO_FLAGS_DECODE		BIT(3)
#define  AJ_IO_FLAGS_FROM_STREAM	7	/* decode: sampling from the frame header */
#define AJ_COMMAND			0x1004
#define AJ_QTBL_SEL			0x100c
#define  AJ_QTBL_SEL_LUMA_CHROMA	0x14	/* Y: table 0, Cb and Cr: table 1 */
#define AJ_HUFFMAN_TABLE		0x1010
#define  AJ_HUFFMAN_BASELINE		0x3c
/* T6050: two-bit selectors, Y DC/AC table 0, Cb and Cr DC/AC table 1. */
#define  AJ_HUFFMAN_T6050		0x550
#define AJ_RST_INTERVAL			0x1014
#define AJ_JPEG_HEIGHT			0x1018
#define AJ_JPEG_WIDTH			0x101c
#define AJ_COMPRESSED_BYTES		0x1020
#define AJ_OUTPUT_FLAGS			0x1024
#define AJ_DEC_STREAM_CTRL		0x1028
#define  AJ_DEC_STREAM_CTRL_BASELINE	0x400
#define AJ_INT_STATUS			0x102c
#define  AJ_INT_STATUS_DONE		BIT(31)
#define AJ_BITSTREAM_CORRUPTION		0x1030
#define AJ_QTBL(t)			(0x1100 + 0x40 * (t))
/* T6050: 64 16-bit entries per table, two per word, the earlier one high. */
#define AJ_QTBL16(t)			(0x1100 + 0x80 * (t))

#define AJ_HWREV_MASK			0xffff0fff
/* ADT hw-type 0x101008; its stepping nibble is masked off like T8140's. */
#define AJ_HWREV_T6041			0x100008
/* ADT hw-type "e0010" on both T6020 engines (J416s), not T8112's 0x0e0008. */
#define AJ_HWREV_T6020			0x0e0010
/* ADT hw-type of the T8122/T6030/T6031/T6032 engines (not yet read back). */
#define AJ_HWREV_T8122			0x0f0008
#define AJ_HWREV_T8140			0x110000
/* ADT hw-type 0x111010, its stepping nibble masked off. */
#define AJ_HWREV_T6050			0x110010
/* ADT hw-type 0x120008, its stepping nibble masked off. */
#define AJ_HWREV_T8152			0x120008

struct apple_jpeg_write {
	u32 offset;
	u32 value;
};

/*
 * Written after the reset handshake. On T6050 each DMA gets an identifier,
 * unique across the two engines that share one DART: per_stream entries add
 * 8 for each DART stream.
 */
struct apple_jpeg_dma_id {
	u16 offset;
	u16 value;
	bool per_stream;
};

/* Only the control/geometry and JPEG blocks are common to both layouts. */
struct apple_jpeg_reg_layout {
	u16 input_plane0, input_plane1, input_end;
	u16 pipe_limit0, pipe_limit1;
	u16 output_start0, output_start1, output_end;
	u16 matrix_base;
	u16 encode_format, component_pos_base, convert_cs;
	u16 prefetch_read, prefetch_write, tiling;
	u16 timeout, hwrev, image_width, image_height;
	u16 decode_block_base;
	u8 dma_addr_bits;
	bool reset_complete;
	const struct apple_jpeg_write *defaults;
	u16 num_defaults;
	const struct apple_jpeg_dma_id *dma_ids;
	u16 num_dma_ids;
	bool t6050_job;		/* jobs programmed as on T6050 */
};

struct apple_jpeg_variant {
	const struct apple_jpeg_reg_layout *layout;
	u32 hwrev_mask;
	u32 hwrev;
	u32 int_done_mask;
	bool decode;		/* decode verified on this engine */
};

extern const struct apple_jpeg_variant apple_jpeg_t6000;
extern const struct apple_jpeg_variant apple_jpeg_t6020;
extern const struct apple_jpeg_variant apple_jpeg_t6041;
extern const struct apple_jpeg_variant apple_jpeg_t6050;
extern const struct apple_jpeg_variant apple_jpeg_t8112;
extern const struct apple_jpeg_variant apple_jpeg_t8122;
extern const struct apple_jpeg_variant apple_jpeg_t8140;
extern const struct apple_jpeg_variant apple_jpeg_t8152;

/* Chroma subsampling of the raw input, which the JPEG keeps. */
enum apple_jpeg_subsampling {
	AJ_SUBSAMPLING_420,	/* NV12 */
	AJ_SUBSAMPLING_422,	/* NV16 */
	AJ_SUBSAMPLING_444,	/* NV24, T6050 job layout only */
	AJ_SUBSAMPLING_GREY,	/* GREY, T6050 job layout only */
};

bool apple_jpeg_has_subsampling(const struct apple_jpeg_reg_layout *layout,
				enum apple_jpeg_subsampling s);

/* MCU height: 16 rows for 4:2:0, 8 for the others. */
static inline u32 apple_jpeg_mcu_rows(enum apple_jpeg_subsampling s)
{
	return s == AJ_SUBSAMPLING_420 ? 16 : 8;
}

static inline bool
apple_jpeg_hwrev_supported(const struct apple_jpeg_variant *variant, u32 hwrev)
{
	if (!variant || !variant->hwrev || !hwrev || hwrev == U32_MAX)
		return false;
	return (hwrev & variant->hwrev_mask) == variant->hwrev;
}

struct apple_jpeg_job {
	u32 width;
	u32 height;
	enum apple_jpeg_subsampling subsampling;
	u32 luma_stride;
	u32 chroma_stride;
	u64 luma;
	u64 chroma;
	u64 input_end;		/* inclusive */
	u64 output;
	u32 output_size;
	u32 quality;		/* 1 to 100 */
	u32 restart_interval;
};

/*
 * Raw input: one buffer, the luma rows, then the interleaved CbCr rows
 * (V4L2 NV12/NV16/NV24; GREY has no chroma). The CbCr rows have the luma
 * stride, twice it for NV24, whose chroma is full width. The engine
 * prefetches its input up to AJ_INPUT_END, so both planes must sit in one
 * buffer that ends there: with separate plane buffers it read past the end
 * of whichever plane lies lower and faulted. It also fetches whole MCU rows
 * (16 for 4:2:0, 8 otherwise); the luma overrun lands in the chroma rows, and
 * the buffer carries the chroma rows up to the MCU boundary after the
 * visible ones. Without chroma, the luma rows themselves are padded to it.
 */
struct apple_jpeg_layout {
	u32 bytesperline;
	u32 chroma_stride;
	u32 chroma_offset;
	u32 sizeimage;
};

static inline void apple_jpeg_raw_layout(u32 width, u32 height,
					 enum apple_jpeg_subsampling s,
					 struct apple_jpeg_layout *l)
{
	u64 bpl = ALIGN((u64)width, 16);
	u64 rows = ALIGN((u64)height, apple_jpeg_mcu_rows(s));
	u64 coff, cstride, cbytes, size;

	if (!l)
		return;
	l->bytesperline = min_t(u64, bpl, U32_MAX);
	if (check_mul_overflow(bpl, (u64)height, &coff) || coff > U32_MAX)
		coff = U32_MAX;
	l->chroma_offset = coff;
	switch (s) {
	case AJ_SUBSAMPLING_420:
		cstride = bpl;
		if (check_mul_overflow(cstride, rows / 2, &cbytes) ||
		    check_add_overflow(coff, cbytes, &size))
			size = U32_MAX;
		break;
	case AJ_SUBSAMPLING_422:
		cstride = bpl;
		if (check_mul_overflow(cstride, rows, &cbytes) ||
		    check_add_overflow(coff, cbytes, &size))
			size = U32_MAX;
		break;
	case AJ_SUBSAMPLING_444:
		if (check_mul_overflow(bpl, 2ULL, &cstride))
			cstride = U32_MAX;
		if (check_mul_overflow(cstride, rows, &cbytes) ||
		    check_add_overflow(coff, cbytes, &size))
			size = U32_MAX;
		break;
	default:
		cstride = 0;
		if (check_mul_overflow(bpl, rows, &size))
			size = U32_MAX;
		break;
	}
	l->chroma_stride = min_t(u64, cstride, U32_MAX);
	l->sizeimage = min_t(u64, size, U32_MAX);
}

/* A kept CAPTURE size above the worst case is honoured up to this. */
#define APPLE_JPEG_CODED_LIMIT		SZ_64M

/*
 * Budget two bytes per sample in the MCU-padded image, including the
 * chroma blocks (as in TurboJPEG's output sizing). Restart intervals can
 * change between jobs. Allow one marker and one possibly stuffed padding
 * byte per MCU, plus the existing header allowance.
 */
static inline u32 apple_jpeg_coded_size(u32 width, u32 height,
					enum apple_jpeg_subsampling s, u32 keep)
{
	u32 mcu_width = s < AJ_SUBSAMPLING_444 ? 16 : 8;
	u32 mcu_height = apple_jpeg_mcu_rows(s);
	u32 samples = mcu_width * mcu_height;
	u64 mcus_w = DIV_ROUND_UP_ULL(width, mcu_width);
	u64 mcus_h = DIV_ROUND_UP_ULL(height, mcu_height);
	u64 cap = ALIGN_DOWN((u64)U32_MAX, PAGE_SIZE);
	u64 mcus, bytes, need, limit;

	if (s != AJ_SUBSAMPLING_GREY)
		samples += 2 * 8 * 8;

	if (check_mul_overflow(mcus_w, mcus_h, &mcus) ||
	    check_mul_overflow(mcus, (u64)(2 * samples + 4), &bytes) ||
	    check_add_overflow(bytes, (u64)SZ_16K, &bytes) ||
	    bytes > cap)
		need = cap;
	else
		need = PAGE_ALIGN(bytes);
	limit = max_t(u64, need, APPLE_JPEG_CODED_LIMIT);

	if (keep > need)
		need = min_t(u64, PAGE_ALIGN((u64)keep), limit);
	return need;
}

/* Enough for the default image, the job and both quantisation tables. */
#define APPLE_JPEG_MAX_WRITES		256

void apple_jpeg_quant_tables(u32 quality, u8 luma[64], u8 chroma[64]);
u32 apple_jpeg_timeout(u32 width, u32 height);
int apple_jpeg_dma_ids(const struct apple_jpeg_reg_layout *layout, u32 stream,
		       struct apple_jpeg_write *w, unsigned int max);
int apple_jpeg_defaults(const struct apple_jpeg_reg_layout *layout, bool encode,
			struct apple_jpeg_write *w, unsigned int max);
int apple_jpeg_build_job(const struct apple_jpeg_reg_layout *layout,
			 const struct apple_jpeg_job *job, struct apple_jpeg_write *w,
			 unsigned int max);

/*
 * Decode: the engine parses the whole baseline JPEG (tables, restart
 * markers) from the input buffer itself; the driver only checks the
 * envelope and programs the geometry. Output is Y then interleaved CbCr in
 * one buffer, as for the encoder's input.
 */
struct apple_jpeg_dec_job {
	u32 width;
	u32 height;
	enum apple_jpeg_subsampling coded;	/* the JPEG's sampling */
	enum apple_jpeg_subsampling out;	/* the raw output's */
	u64 input;
	u32 input_size;		/* the whole input buffer, not just the payload */
	u64 luma;
	u64 chroma;
	u32 luma_stride;
	u32 chroma_stride;
	u64 output_end;		/* inclusive */
};

/* MCU width of a JPEG's sampling: 16 for 4:2:0 and 4:2:2, else 8. */
static inline u32 apple_jpeg_mcu_cols(enum apple_jpeg_subsampling s)
{
	return s < AJ_SUBSAMPLING_444 ? 16 : 8;
}

/*
 * Raw decode output. The engine writes whole MCUs, so the buffer carries
 * the MCU-padded image: @coded_height rows of luma, then the chroma rows.
 */
struct apple_jpeg_dec_layout {
	u32 coded_width;
	u32 coded_height;
	u32 bytesperline;
	u32 chroma_stride;
	u32 chroma_offset;
	u32 sizeimage;
};

/* What a decode needs from a JPEG's headers. */
struct apple_jpeg_dec_header {
	u16 width;
	u16 height;
	enum apple_jpeg_subsampling coded;
};

int apple_jpeg_parse_header(void *buf, size_t len, struct apple_jpeg_dec_header *hdr);
void apple_jpeg_dec_layout(u32 width, u32 height, enum apple_jpeg_subsampling coded,
			   enum apple_jpeg_subsampling out, struct apple_jpeg_dec_layout *l);
bool apple_jpeg_can_decode(const struct apple_jpeg_variant *variant,
			   enum apple_jpeg_subsampling coded,
			   enum apple_jpeg_subsampling out);
int apple_jpeg_build_decode(const struct apple_jpeg_variant *variant,
			    const struct apple_jpeg_dec_job *job,
			    struct apple_jpeg_write *w, unsigned int max);

#if IS_ENABLED(CONFIG_KUNIT)
struct apple_jpeg;
struct apple_jpeg_ctx;
struct device;
struct file;
enum v4l2_buf_type;
struct v4l2_m2m_dev;
struct v4l2_m2m_ctx;
struct v4l2_device;

void aj_write(struct apple_jpeg *jpeg, u32 reg, u32 val);
u32 aj_read(struct apple_jpeg *jpeg, u32 reg);
void aj_finish(struct apple_jpeg *jpeg, struct apple_jpeg_ctx *ctx, int err);
int aj_reset(struct apple_jpeg *jpeg);
int aj_verify_power_off(struct apple_jpeg *jpeg);
int aj_streamoff(struct file *file, void *priv, enum v4l2_buf_type type);
struct apple_jpeg_ctx *aj_kunit_start_job(struct apple_jpeg *jpeg, struct file *file,
					  struct v4l2_m2m_ctx *m2m_ctx);
int aj_force_suspend(struct device *dev);
int aj_suspend(struct device *dev);
void aj_free(struct v4l2_device *v4l2_dev);
void aj_cleanup(void *data);
int aj_unbind(struct apple_jpeg *jpeg);
struct v4l2_device *aj_kunit_v4l2_dev(struct apple_jpeg *jpeg);
struct apple_jpeg *aj_kunit_alloc_dev(struct device *dev,
				      struct v4l2_m2m_dev *m2m_dev);
void aj_kunit_free_dev(struct apple_jpeg *jpeg);
void aj_kunit_set_watchdog_state(struct apple_jpeg *jpeg,
				 struct apple_jpeg_ctx *active,
				 unsigned long deadline, bool arm_watchdog);
void aj_kunit_run_watchdog(struct apple_jpeg *jpeg);
void aj_kunit_get_watchdog_state(struct apple_jpeg *jpeg,
				 struct apple_jpeg_ctx **active,
				 bool *watchdog_pending);
#endif

#endif /* APPLE_JPEG_HW_H */
