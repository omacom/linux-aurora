// SPDX-License-Identifier: GPL-2.0-only
/* KUnit tests for Apple JPEG identity matching, encode and decode job programming. */
#include <kunit/device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>
#include <linux/anon_inodes.h>
#include <linux/file.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "apple-jpeg-hw.h"

static void apple_jpeg_hwrev_test(struct kunit *test)
{
	/* The stepping nibble (bits 15:12) is ignored. */
	KUNIT_EXPECT_TRUE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t8140, 0x110000));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t8140, 0x11f000));
	KUNIT_EXPECT_FALSE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t8140, 0x110001));
	KUNIT_EXPECT_FALSE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t8140, 0xd1013));
	KUNIT_EXPECT_FALSE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t8140, 0));
	KUNIT_EXPECT_FALSE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t8140, U32_MAX));
	KUNIT_EXPECT_FALSE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t6041, 0x110000));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t6041, 0x101008));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t6041, 0x10f008));
	KUNIT_EXPECT_FALSE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t6041, 0x101009));
	KUNIT_EXPECT_FALSE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t8140, 0x101008));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t6050, 0x111010));
	KUNIT_EXPECT_FALSE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t6050, 0x110000));
	KUNIT_EXPECT_FALSE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t8140, 0x111010));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t8152, 0x120008));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t8152, 0x121008));
	KUNIT_EXPECT_FALSE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t8152, 0x111010));
	KUNIT_EXPECT_FALSE(test, apple_jpeg_hwrev_supported(NULL, 0x110000));
}

static void apple_jpeg_quant_test(struct kunit *test)
{
	u8 luma[64], chroma[64];

	/* Quality 50 is the Annex K table itself. */
	apple_jpeg_quant_tables(50, luma, chroma);
	KUNIT_EXPECT_EQ(test, luma[0], 16);
	KUNIT_EXPECT_EQ(test, luma[63], 99);
	KUNIT_EXPECT_EQ(test, chroma[0], 17);
	/* Quality 75 halves it, rounding to nearest. */
	apple_jpeg_quant_tables(75, luma, chroma);
	KUNIT_EXPECT_EQ(test, luma[0], 8);
	KUNIT_EXPECT_EQ(test, luma[1], 6);	/* 11 * 50 / 100 = 5.5 */
	KUNIT_EXPECT_EQ(test, chroma[63], 50);
	/* The extremes clamp to 1..255. */
	apple_jpeg_quant_tables(100, luma, chroma);
	KUNIT_EXPECT_EQ(test, luma[0], 1);
	apple_jpeg_quant_tables(1, luma, chroma);
	KUNIT_EXPECT_EQ(test, luma[0], 255);
	KUNIT_EXPECT_EQ(test, chroma[63], 255);
}

static struct apple_jpeg_job apple_jpeg_test_job(void)
{
	return (struct apple_jpeg_job){
		.width = 1920, .height = 1080,
		.luma_stride = 1920, .chroma_stride = 1920,
		.luma = 0x10000100000ULL, .chroma = 0x10000400000ULL,
		.input_end = 0x100004fffffULL,
		.output = 0x10001000000ULL, .output_size = 0x800000,
		.quality = 75,
	};
}

static u32 apple_jpeg_last(const struct apple_jpeg_write *w, int n, u32 offset)
{
	u32 value = 0xdeadbeef;

	for (int i = 0; i < n; i++)
		if (w[i].offset == offset)
			value = w[i].value;
	return value;
}

static void apple_jpeg_job_420_test(struct kunit *test)
{
	struct apple_jpeg_write *w = kunit_kcalloc(test, APPLE_JPEG_MAX_WRITES, sizeof(*w),
						   GFP_KERNEL);
	struct apple_jpeg_job job = apple_jpeg_test_job();
	int n;

	KUNIT_ASSERT_NOT_NULL(test, w);
	n = apple_jpeg_build_job(apple_jpeg_t8140.layout, &job, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	/* Mode opens first; the start command is the very last write. */
	KUNIT_EXPECT_EQ(test, w[0].offset, AJ_MODE);
	KUNIT_EXPECT_EQ(test, w[0].value, AJ_MODE_SETUP);
	KUNIT_EXPECT_EQ(test, w[n - 2].offset, AJ_MAIN_RUN);
	KUNIT_EXPECT_EQ(test, w[n - 2].value, 1);
	KUNIT_EXPECT_EQ(test, w[n - 1].offset, AJ_COMMAND);
	KUNIT_EXPECT_EQ(test, w[n - 1].value, 1);

	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CODEC), AJ_CODEC_420);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_MCUS_W), 120);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_MCUS_H), 68);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_PLANE0_TILE_V), 16);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_PLANE1_HEIGHT_M1), 539);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x090), 0x00100000);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x090 + 4), 0x100);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0b0), 0x004fffff);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0d0), 0x01000000);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0e0), 0x017fffff);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0b8), 3);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_JPEG_IO_FLAGS), 0x32);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x1c0), 0x03000000);	/* floor */
	/* Table slot 0 holds luma 8, 6, 5, 8 at quality 75, MSB first. */
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_QTBL(0)), 0x08060508);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_QTBL_SEL), 0x14);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_IRQ_MASK), 0xff);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x19c), 1);
}

static void apple_jpeg_job_422_test(struct kunit *test)
{
	struct apple_jpeg_write *w = kunit_kcalloc(test, APPLE_JPEG_MAX_WRITES, sizeof(*w),
						   GFP_KERNEL);
	struct apple_jpeg_job job = apple_jpeg_test_job();
	int n;

	KUNIT_ASSERT_NOT_NULL(test, w);
	job.subsampling = AJ_SUBSAMPLING_422;
	job.width = 641;	/* odd width: chroma rounds up */
	job.luma_stride = 656;
	job.chroma_stride = 656;
	n = apple_jpeg_build_job(apple_jpeg_t8140.layout, &job, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CODEC), AJ_CODEC_422);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_MCUS_W), 41);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_MCUS_H), 135);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_PLANE1_WIDTH_M1), 641);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_PLANE1_HEIGHT_M1), 1079);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0b8), 8);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0bc), 2);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_JPEG_IO_FLAGS), 0x31);
	/* Large pictures get three cycles per input byte. */
	KUNIT_EXPECT_EQ(test, apple_jpeg_timeout(8192, 8192), 3 * 8192 * 8192);
}

static void apple_jpeg_job_reject_test(struct kunit *test)
{
	struct apple_jpeg_write *w = kunit_kcalloc(test, APPLE_JPEG_MAX_WRITES, sizeof(*w),
						   GFP_KERNEL);
	const struct apple_jpeg_reg_layout *layout = apple_jpeg_t8140.layout;
	struct apple_jpeg_job job;
	int ret;

	KUNIT_ASSERT_NOT_NULL(test, w);
	job = apple_jpeg_test_job();
	job.luma_stride = 1000;
	ret = apple_jpeg_build_job(layout, &job, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_EXPECT_EQ(test, ret, -EINVAL);
	job = apple_jpeg_test_job();
	job.output += 16;
	ret = apple_jpeg_build_job(layout, &job, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_EXPECT_EQ(test, ret, -EINVAL);
	job = apple_jpeg_test_job();
	job.input_end = job.chroma - 1;
	ret = apple_jpeg_build_job(layout, &job, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_EXPECT_EQ(test, ret, -EINVAL);
	job = apple_jpeg_test_job();
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_job(layout, &job, w, 10), -ENOSPC);
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_job(NULL, &job, w, APPLE_JPEG_MAX_WRITES), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_job(layout, NULL, w, APPLE_JPEG_MAX_WRITES),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_job(layout, &job, NULL, 1), -EINVAL);
}

static void apple_jpeg_layout_test(struct kunit *test)
{
	const struct apple_jpeg_reg_layout *wide = apple_jpeg_t8140.layout;
	const struct apple_jpeg_reg_layout *legacy = apple_jpeg_t6000.layout;

	KUNIT_EXPECT_PTR_EQ(test, apple_jpeg_t8112.layout, wide);
	KUNIT_EXPECT_PTR_EQ(test, apple_jpeg_t6020.layout, wide);
	KUNIT_EXPECT_PTR_EQ(test, apple_jpeg_t6041.layout, wide);
	KUNIT_EXPECT_PTR_EQ(test, apple_jpeg_t8122.layout, wide);
	KUNIT_EXPECT_PTR_NE(test, legacy, wide);
	KUNIT_EXPECT_TRUE(test, wide->reset_complete);
	KUNIT_EXPECT_TRUE(test, legacy->reset_complete);
	KUNIT_EXPECT_EQ(test, legacy->num_defaults, 111);
	KUNIT_EXPECT_EQ(test, wide->dma_addr_bits, 64);
	KUNIT_EXPECT_EQ(test, legacy->dma_addr_bits, 32);
	KUNIT_EXPECT_EQ(test, wide->input_plane0, 0x090);
	KUNIT_EXPECT_EQ(test, wide->input_plane1, 0x0a0);
	KUNIT_EXPECT_EQ(test, wide->input_end, 0x0b0);
	KUNIT_EXPECT_EQ(test, wide->pipe_limit0, 0x0b8);
	KUNIT_EXPECT_EQ(test, wide->pipe_limit1, 0x0bc);
	KUNIT_EXPECT_EQ(test, wide->output_start0, 0x0c0);
	KUNIT_EXPECT_EQ(test, wide->output_start1, 0x0d0);
	KUNIT_EXPECT_EQ(test, wide->output_end, 0x0e0);
	KUNIT_EXPECT_EQ(test, wide->matrix_base, 0x0e8);
	KUNIT_EXPECT_EQ(test, wide->encode_format, 0x13c);
	KUNIT_EXPECT_EQ(test, wide->component_pos_base, 0x140);
	KUNIT_EXPECT_EQ(test, wide->convert_cs, 0x150);
	KUNIT_EXPECT_EQ(test, wide->prefetch_read, 0x154);
	KUNIT_EXPECT_EQ(test, wide->prefetch_write, 0x158);
	KUNIT_EXPECT_EQ(test, wide->tiling, 0x19c);
	KUNIT_EXPECT_EQ(test, wide->timeout, 0x1c0);
	KUNIT_EXPECT_EQ(test, wide->hwrev, 0x1c4);
	KUNIT_EXPECT_EQ(test, wide->image_width, 0x258);
	KUNIT_EXPECT_EQ(test, wide->image_height, 0x25c);
	KUNIT_EXPECT_EQ(test, wide->decode_block_base, 0x16c);
	KUNIT_EXPECT_EQ(test, legacy->input_plane0, 0x08c);
	KUNIT_EXPECT_EQ(test, legacy->input_plane1, 0x090);
	KUNIT_EXPECT_EQ(test, legacy->input_end, 0x09c);
	KUNIT_EXPECT_EQ(test, legacy->pipe_limit0, 0x094);
	KUNIT_EXPECT_EQ(test, legacy->pipe_limit1, 0x098);
	KUNIT_EXPECT_EQ(test, legacy->output_start0, 0x0a0);
	KUNIT_EXPECT_EQ(test, legacy->output_start1, 0x0a4);
	KUNIT_EXPECT_EQ(test, legacy->output_end, 0x0a8);
	KUNIT_EXPECT_EQ(test, legacy->matrix_base, 0x0ac);
	KUNIT_EXPECT_EQ(test, legacy->encode_format, 0x100);
	KUNIT_EXPECT_EQ(test, legacy->component_pos_base, 0x104);
	KUNIT_EXPECT_EQ(test, legacy->convert_cs, 0x114);
	KUNIT_EXPECT_EQ(test, legacy->prefetch_read, 0x118);
	KUNIT_EXPECT_EQ(test, legacy->prefetch_write, 0x11c);
	KUNIT_EXPECT_EQ(test, legacy->tiling, 0x160);
	KUNIT_EXPECT_EQ(test, legacy->timeout, 0x184);
	KUNIT_EXPECT_EQ(test, legacy->hwrev, 0x188);
	KUNIT_EXPECT_EQ(test, legacy->image_width, 0x20c);
	KUNIT_EXPECT_EQ(test, legacy->image_height, 0x210);
	KUNIT_EXPECT_EQ(test, legacy->decode_block_base, 0x130);
	KUNIT_EXPECT_EQ(test, apple_jpeg_t8140.int_done_mask, BIT(31));
	KUNIT_EXPECT_EQ(test, apple_jpeg_t6050.int_done_mask, BIT(31));
	KUNIT_EXPECT_EQ(test, apple_jpeg_t8112.int_done_mask, BIT(31) | BIT(30));
	KUNIT_EXPECT_EQ(test, apple_jpeg_t6020.int_done_mask, BIT(31) | BIT(30));
	KUNIT_EXPECT_EQ(test, apple_jpeg_t8122.int_done_mask, BIT(31) | BIT(30));
	KUNIT_EXPECT_EQ(test, apple_jpeg_t6000.int_done_mask, BIT(31));
}

/* T6050: T8140's register map, its own reset image and per-engine DMA identifiers. */
static void apple_jpeg_t6050_layout_test(struct kunit *test)
{
	const struct apple_jpeg_reg_layout *wide = apple_jpeg_t8140.layout;
	const struct apple_jpeg_reg_layout *l = apple_jpeg_t6050.layout;
	struct apple_jpeg_write w[16];
	int n;

	KUNIT_EXPECT_PTR_NE(test, l, wide);
	KUNIT_EXPECT_EQ(test, l->input_plane0, wide->input_plane0);
	KUNIT_EXPECT_EQ(test, l->output_start0, wide->output_start0);
	KUNIT_EXPECT_EQ(test, l->output_end, wide->output_end);
	KUNIT_EXPECT_EQ(test, l->hwrev, wide->hwrev);
	KUNIT_EXPECT_EQ(test, l->image_height, wide->image_height);
	KUNIT_EXPECT_EQ(test, l->dma_addr_bits, 64);
	KUNIT_EXPECT_EQ(test, l->num_defaults, 124);
	KUNIT_EXPECT_EQ(test, l->defaults[l->num_defaults - 1].offset, 0x020);
	KUNIT_EXPECT_EQ(test, wide->num_dma_ids, 0);

	n = apple_jpeg_dma_ids(l, 0, w, ARRAY_SIZE(w));
	KUNIT_ASSERT_EQ(test, n, 12);
	KUNIT_EXPECT_EQ(test, w[0].offset, 0x098);
	KUNIT_EXPECT_EQ(test, w[0].value, 1);
	KUNIT_EXPECT_EQ(test, w[11].value, 8);
	n = apple_jpeg_dma_ids(l, 1, w, ARRAY_SIZE(w));
	KUNIT_ASSERT_EQ(test, n, 12);
	KUNIT_EXPECT_EQ(test, w[0].value, 9);
	KUNIT_EXPECT_EQ(test, w[2].value, 0x7f);	/* shared, not per engine */
	KUNIT_EXPECT_EQ(test, w[6].value, 8);
	KUNIT_EXPECT_EQ(test, w[11].value, 16);
	KUNIT_EXPECT_EQ(test, apple_jpeg_dma_ids(l, 0, w, 11), -ENOSPC);
	/* Stream index whose 8 * stream overflows u32 must not wrap to engine 0. */
	KUNIT_EXPECT_EQ(test, apple_jpeg_dma_ids(l, BIT(29), w, ARRAY_SIZE(w)), -ERANGE);
	KUNIT_EXPECT_EQ(test, apple_jpeg_dma_ids(l, U32_MAX, w, ARRAY_SIZE(w)), -ERANGE);
	KUNIT_EXPECT_EQ(test, apple_jpeg_dma_ids(NULL, 0, w, ARRAY_SIZE(w)), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_jpeg_dma_ids(l, 0, NULL, 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_jpeg_defaults(NULL, true, w, ARRAY_SIZE(w)), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_jpeg_defaults(l, true, NULL, 1), -EINVAL);
	/* The T6050 job takes every subsampling; the older ones 4:2:0 and 4:2:2. */
	KUNIT_EXPECT_TRUE(test, apple_jpeg_has_subsampling(l, AJ_SUBSAMPLING_420));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_has_subsampling(l, AJ_SUBSAMPLING_422));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_has_subsampling(l, AJ_SUBSAMPLING_444));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_has_subsampling(l, AJ_SUBSAMPLING_GREY));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_has_subsampling(wide, AJ_SUBSAMPLING_422));
	KUNIT_EXPECT_FALSE(test, apple_jpeg_has_subsampling(wide, AJ_SUBSAMPLING_444));
}

/* The first write to @offset at or after @from, or -1. */
static int apple_jpeg_index(const struct apple_jpeg_write *w, int n, int from, u32 offset)
{
	for (int i = from; i < n; i++)
		if (w[i].offset == offset)
			return i;
	return -1;
}

/* The T6050 programming of the subsamplings besides 4:2:0, as checked on a J815 */
static const struct apple_jpeg_t6050_case {
	enum apple_jpeg_subsampling subsampling;
	u32 codec, io, mcu_w, mcu_h, tile0_w, tile1_w;
} apple_jpeg_t6050_cases[] = {
	{ AJ_SUBSAMPLING_422, AJ_CODEC_422, AJ_IO_FLAGS_422, 16, 8, 2, 2 },
	{ AJ_SUBSAMPLING_444, AJ_CODEC_444, AJ_IO_FLAGS_444, 8, 8, 1, 2 },
	{ AJ_SUBSAMPLING_GREY, AJ_CODEC_GREY, AJ_IO_FLAGS_GREY, 8, 8, 1, 0 },
};

/* T6050 jobs: macOS's sequence, with 16-bit tables and no plane size registers. */
static void apple_jpeg_t6050_job_test(struct kunit *test)
{
	struct apple_jpeg_write *w = kunit_kcalloc(test, APPLE_JPEG_MAX_WRITES, sizeof(*w),
						   GFP_KERNEL);
	const struct apple_jpeg_reg_layout *l = apple_jpeg_t6050.layout;
	struct apple_jpeg_job job = apple_jpeg_test_job();
	static const u32 absent[] = { 0x064, 0x068, 0x078, 0x07c, 0x150, AJ_QTBL16(2) };
	int n;

	KUNIT_ASSERT_NOT_NULL(test, w);
	job.quality = 50;
	/* Tiling sits inside this reset image: set in place, nothing appended. */
	n = apple_jpeg_defaults(l, true, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_ASSERT_EQ(test, n, 124);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, l->tiling), 1);
	n = apple_jpeg_defaults(l, false, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, l->tiling), 0);

	n = apple_jpeg_build_job(l, &job, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_ASSERT_EQ(test, n, 238);
	KUNIT_EXPECT_EQ(test, w[0].offset, AJ_MODE);
	KUNIT_EXPECT_EQ(test, w[0].value, AJ_MODE_SETUP);
	KUNIT_EXPECT_EQ(test, w[126].offset, AJ_MODE);
	KUNIT_EXPECT_EQ(test, w[126].value, AJ_MODE_OPEN);
	KUNIT_EXPECT_EQ(test, w[n - 2].offset, AJ_MAIN_RUN);
	KUNIT_EXPECT_EQ(test, w[n - 1].offset, AJ_COMMAND);
	for (unsigned int i = 0; i < ARRAY_SIZE(absent); i++)
		KUNIT_EXPECT_EQ(test, apple_jpeg_index(w, n, 0, absent[i]), -1);

	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CODEC), AJ_CODEC_420);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_T6050_PX_MODE), 3);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_T6050_ENC_CTRL), 0x35);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_MCUS_H), 68);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_PLANE0_STRIDE), 1920);
	/* The pipe limits keep the reset image's value. */
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0b8), 0x7f);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0bc), 0x7f);
	/* Low address words first, then the high ones. */
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0e0), 0x017fffff);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0e4), 0x100);
	KUNIT_EXPECT_LT(test, apple_jpeg_index(w, n, 127, 0x0e0),
			apple_jpeg_index(w, n, 127, 0x094));
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_JPEG_IO_FLAGS), 0xb2);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_HUFFMAN_TABLE), 0x550);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_QTBL_SEL), 0x14);
	/* Annex K at quality 50, two entries per word, the first one high. */
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_QTBL16(0)), 0x0010000b);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_QTBL16(0) + 0x7c), 0x00670063);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_QTBL16(1)), 0x00110012);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_QTBL16(1) + 0x7c), 0x00630063);

	/* The other subsamplings: codec, chroma layout, MCU grid, tiles, header */
	for (unsigned int i = 0; i < ARRAY_SIZE(apple_jpeg_t6050_cases); i++) {
		const struct apple_jpeg_t6050_case *c = &apple_jpeg_t6050_cases[i];
		struct apple_jpeg_layout rl;

		job.subsampling = c->subsampling;
		apple_jpeg_raw_layout(job.width, job.height, c->subsampling, &rl);
		/* NV24's chroma rows are full width: twice the luma stride */
		job.chroma_stride = c->subsampling == AJ_SUBSAMPLING_444 ? 2 * job.width : job.width;
		job.input_end = job.chroma + rl.sizeimage - 1;
		n = apple_jpeg_build_job(l, &job, w, APPLE_JPEG_MAX_WRITES);
		KUNIT_ASSERT_GT(test, n, 0);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CODEC), c->codec);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_T6050_PX_MODE), c->codec);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_MCUS_W),
				DIV_ROUND_UP(job.width, c->mcu_w));
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_MCUS_H),
				DIV_ROUND_UP(job.height, c->mcu_h));
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_PLANE0_TILE_H), c->tile0_w);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_USE_PLANE1), !!c->tile1_w);
		if (c->tile1_w)
			KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_PLANE1_TILE_H),
					c->tile1_w);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_JPEG_IO_FLAGS),
				AJ_IO_FLAGS_T6050 | AJ_IO_FLAGS_ORDER | c->io);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_T6050_ENC_CTRL), 0x35);
	}
}

static void apple_jpeg_older_hwrev_test(struct kunit *test)
{
	const struct apple_jpeg_variant *variants[] = {
		&apple_jpeg_t6000, &apple_jpeg_t6041, &apple_jpeg_t6050,
		&apple_jpeg_t8112, &apple_jpeg_t8140,
		&apple_jpeg_t8122, &apple_jpeg_t6020,
	};
	const u32 raw[] = { 0x0d1013, 0x101008, 0x111010, 0x0e0008, 0x110000, 0x0f0008, 0x0e0010 };

	for (unsigned int i = 0; i < ARRAY_SIZE(variants); i++) {
		KUNIT_EXPECT_EQ(test, variants[i]->hwrev_mask, 0xffff0fff);
		for (unsigned int nibble = 0; nibble < 16; nibble++) {
			u32 hwrev = (raw[i] & 0xffff0fff) | (nibble << 12);

			KUNIT_EXPECT_TRUE(test, apple_jpeg_hwrev_supported(variants[i], hwrev));
		}
		for (unsigned int j = 0; j < ARRAY_SIZE(raw); j++)
			KUNIT_EXPECT_EQ(test, apple_jpeg_hwrev_supported(variants[i], raw[j]),
					i == j);
		KUNIT_EXPECT_FALSE(test, apple_jpeg_hwrev_supported(variants[i], raw[i] ^ 1));
		KUNIT_EXPECT_FALSE(test, apple_jpeg_hwrev_supported(variants[i], 0));
		KUNIT_EXPECT_FALSE(test, apple_jpeg_hwrev_supported(variants[i], U32_MAX));
	}
	/* The legacy selector is not in the HWREV namespace. */
	KUNIT_EXPECT_FALSE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t6000, 0x0a0103));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_hwrev_supported(&apple_jpeg_t6000, 0x0d2013));
}

static void apple_jpeg_legacy_job_test(struct kunit *test)
{
	struct apple_jpeg_write *w = kunit_kcalloc(test, APPLE_JPEG_MAX_WRITES,
						 sizeof(*w), GFP_KERNEL);
	struct apple_jpeg_job job = apple_jpeg_test_job();
	int n;

	KUNIT_ASSERT_NOT_NULL(test, w);
	job.luma = 0x100000;
	job.chroma = 0x400000;
	job.output = 0x1000000;
	for (unsigned int is422 = 0; is422 < 2; is422++) {
		u32 input_end = is422 ? 0x5ffff8 : 0x4ffff8;

		job.subsampling = is422 ? AJ_SUBSAMPLING_422 : AJ_SUBSAMPLING_420;
		job.input_end = input_end;
		n = apple_jpeg_build_job(apple_jpeg_t6000.layout, &job, w,
					 APPLE_JPEG_MAX_WRITES);
		KUNIT_ASSERT_GT(test, n, 0);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x08c), 0x100000);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x090), 0x400000);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x094), is422 ? 8 : 3);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x098), is422 ? 2 : 1);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x09c), input_end | 7);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0a0), 0x1000000);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0a4), 0x1000000);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0a8), 0x17fffff);
		/* One default and one job write for each single-word pointer. */
		for (unsigned int pointer = 0; pointer < 6; pointer++) {
			const u32 offsets[] = { 0x08c, 0x090, 0x09c, 0x0a0, 0x0a4, 0x0a8 };
			unsigned int count = 0;

			for (int i = 0; i < n; i++)
				count += w[i].offset == offsets[pointer];
			KUNIT_EXPECT_EQ(test, count, 2);
		}
		/* A spurious output high half would overwrite the matrix. */
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0ac), 0);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x100), 4);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x10c), 1);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x114), 0);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x118), 1);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x11c), 0);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x160), 1);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x184), 0x03000000);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x20c), 1920);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x210), 1080);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_JPEG_IO_FLAGS), is422 ? 0x31 : 0x32);
		KUNIT_EXPECT_EQ(test, w[n - 1].offset, AJ_COMMAND);
	}
	/* Last representable inclusive boundaries are valid. */
	job.input_end = U32_MAX;
	job.output = 0xff800000;
	n = apple_jpeg_build_job(apple_jpeg_t6000.layout, &job, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0a8), U32_MAX);
}

static void apple_jpeg_defaults_test(struct kunit *test)
{
	struct apple_jpeg_write *w = kunit_kcalloc(test, APPLE_JPEG_MAX_WRITES,
						 sizeof(*w), GFP_KERNEL);
	const struct apple_jpeg_reg_layout *wide = apple_jpeg_t8140.layout;
	const struct apple_jpeg_reg_layout *legacy = apple_jpeg_t6000.layout;
	int n;

	KUNIT_ASSERT_NOT_NULL(test, w);
	n = apple_jpeg_defaults(wide, false, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0b0), U32_MAX);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0b4), 0xf);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0e4), 0xf);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x19c), 0);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x280), 0x1f40);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x294), 7);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x2b0), 7);
	/* Neither reset image may write its read-only identity register. */
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x1c4), 0xdeadbeef);
	n = apple_jpeg_defaults(legacy, true, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x09c), U32_MAX);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0a8), U32_MAX);
	for (u32 off = 0x0d8; off <= 0x0fc; off += 4)
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, off), 0xff);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x160), 1);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x188), 0xdeadbeef);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x120), 0xdeadbeef);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x124), 0xdeadbeef);
	/* Wide reset literals must not leak into the legacy image. */
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x280), 0xdeadbeef);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x2b0), 0xdeadbeef);
	/* The sparse scratch block: one non-zero default, holes stay holes. */
	KUNIT_EXPECT_EQ(test, n, 112);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x234), 0x1f40);
	for (u32 off = 0x1fc; off <= 0x25c; off += 4) {
		if (off == 0x20c || off == 0x210 || off == 0x234 || off == 0x238 ||
		    off == 0x24c)
			continue;
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, off), 0);
	}
	for (u32 off = 0x1a0; off <= 0x1d4; off += 4) {
		if (off == 0x1a4 || off == 0x1b8)
			continue;
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, off), 0);
	}
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x1a4), 0xdeadbeef);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x1b8), 0xdeadbeef);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x20c), 0xdeadbeef);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x210), 0xdeadbeef);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x238), 0xdeadbeef);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x24c), 0xdeadbeef);
	n = apple_jpeg_defaults(legacy, false, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_EXPECT_EQ(test, n, 112);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x160), 0);
	KUNIT_EXPECT_EQ(test, apple_jpeg_defaults(legacy, true, w, 111), -ENOSPC);
	KUNIT_EXPECT_EQ(test, apple_jpeg_defaults(wide, true, w, 1), -ENOSPC);
	KUNIT_EXPECT_EQ(test, apple_jpeg_defaults(legacy, true, w, 1), -ENOSPC);
}

static void apple_jpeg_address_reject_test(struct kunit *test)
{
	struct apple_jpeg_write *w = kunit_kcalloc(test, APPLE_JPEG_MAX_WRITES,
						 sizeof(*w), GFP_KERNEL);
	struct apple_jpeg_job job = apple_jpeg_test_job();
	int ret;

	KUNIT_ASSERT_NOT_NULL(test, w);
	/* Each address and inclusive end must fit, without truncation. */
	job.luma = 0x100000;
	job.chroma = 0x400000;
	job.input_end = 0x4fffff;
	job.output = 0x1000000;
	for (unsigned int i = 0; i < 5; i++) {
		struct apple_jpeg_job bad = job;

		switch (i) {
		case 0:
			bad.luma |= BIT_ULL(32);
			bad.input_end = bad.luma + 0x500000;
			break;
		case 1:
			bad.chroma |= BIT_ULL(32);
			bad.input_end = bad.chroma + 0x500000;
			break;
		case 2:
			bad.input_end |= BIT_ULL(32);
			break;
		case 3:
			bad.output |= BIT_ULL(32);
			break;
		default:
			bad.output = 0xffffffe0;
			break;
		}
		w[0].value = 0xdeadbeef;
		ret = apple_jpeg_build_job(apple_jpeg_t6000.layout, &bad, w,
					   APPLE_JPEG_MAX_WRITES);
		KUNIT_EXPECT_EQ(test, ret, -ERANGE);
		KUNIT_EXPECT_EQ(test, w[0].value, 0xdeadbeef);
	}
	job.output = U64_MAX & ~31ULL;
	ret = apple_jpeg_build_job(apple_jpeg_t8140.layout, &job, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_EXPECT_EQ(test, ret, -ERANGE);
}

/*
 * One buffer: chroma straight after the visible luma rows, then chroma up to
 * the MCU boundary. 1080p NV12: chroma at 1080 rows, 544 chroma rows.
 */
static void apple_jpeg_raw_layout_test(struct kunit *test)
{
	static const struct {
		u32 w, h;
		enum apple_jpeg_subsampling s;
		u32 bpl, chroma, size;
	} cases[] = {
		{ 1920, 1080, AJ_SUBSAMPLING_420, 1920, 1920 * 1080, 1920 * (1080 + 544) },
		{ 1280, 720, AJ_SUBSAMPLING_420, 1280, 1280 * 720, 1280 * (720 + 360) },
		{ 640, 480, AJ_SUBSAMPLING_420, 640, 640 * 480, 640 * (480 + 240) },
		{ 3840, 2160, AJ_SUBSAMPLING_420, 3840, 3840 * 2160, 3840 * (2160 + 1080) },
		/* Odd height and a width that pads the stride to 16. */
		{ 642, 481, AJ_SUBSAMPLING_420, 656, 656 * 481, 656 * (481 + 248) },
		/* 4:2:2 MCUs are 8 rows high and chroma has every row. */
		{ 1920, 1084, AJ_SUBSAMPLING_422, 1920, 1920 * 1084, 1920 * (1084 + 1088) },
		/* 4:4:4: full-width interleaved chroma, twice the luma stride. */
		{ 640, 480, AJ_SUBSAMPLING_444, 640, 640 * 480, 640 * 480 + 1280 * 480 },
		/* GREY: the luma rows alone, padded to the 8-row MCU. */
		{ 640, 481, AJ_SUBSAMPLING_GREY, 640, 640 * 481, 640 * 488 },
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(cases); i++) {
		struct apple_jpeg_layout l;

		apple_jpeg_raw_layout(cases[i].w, cases[i].h, cases[i].s, &l);
		KUNIT_EXPECT_EQ(test, l.bytesperline, cases[i].bpl);
		KUNIT_EXPECT_EQ(test, l.chroma_offset, cases[i].chroma);
		KUNIT_EXPECT_EQ(test, l.sizeimage, cases[i].size);
		/* The 4-byte start alignment of luma carries to chroma. */
		KUNIT_EXPECT_EQ(test, l.chroma_offset & 3, 0U);
	}
}

static void apple_jpeg_coded_size_test(struct kunit *test)
{
	static const struct {
		u32 width, height;
		enum apple_jpeg_subsampling subsampling;
		u32 unaligned;
	} cases[] = {
		{ 3840, 2160, AJ_SUBSAMPLING_420, 25029184 },
		{ 3840, 2160, AJ_SUBSAMPLING_422, 33453184 },
		{ 3840, 2160, AJ_SUBSAMPLING_444, 50301184 },
		{ 3840, 2160, AJ_SUBSAMPLING_GREY, 17123584 },
		{ 638, 481, AJ_SUBSAMPLING_422, 1275424 },
		{ 16384, 16384, AJ_SUBSAMPLING_444, 1627406336 },
	};
	u32 need720 = PAGE_ALIGN(2795584);
	u32 need1080 = PAGE_ALIGN(6315904);

	for (unsigned int i = 0; i < ARRAY_SIZE(cases); i++) {
		u32 size = apple_jpeg_coded_size(cases[i].width, cases[i].height,
						cases[i].subsampling, 0);

		KUNIT_EXPECT_EQ(test, size, (u32)PAGE_ALIGN(cases[i].unaligned));
	}

	/* CAPTURE was sized at the 1080p default before OUTPUT moved to 720p. */
	KUNIT_EXPECT_EQ(test, apple_jpeg_coded_size(1280, 720, AJ_SUBSAMPLING_420, 4096),
			need720);
	KUNIT_EXPECT_EQ(test, apple_jpeg_coded_size(1280, 720, AJ_SUBSAMPLING_420, need1080),
			need1080);
	KUNIT_EXPECT_EQ(test, apple_jpeg_coded_size(1280, 720, AJ_SUBSAMPLING_420, need1080 - 1),
			need1080);
	KUNIT_EXPECT_EQ(test, apple_jpeg_coded_size(1280, 720, AJ_SUBSAMPLING_420, U32_MAX),
			(u32)APPLE_JPEG_CODED_LIMIT);
	/* A mode that needs more than the client limit still gets its minimum. */
	KUNIT_EXPECT_EQ(test, apple_jpeg_coded_size(16384, 16384, AJ_SUBSAMPLING_444, U32_MAX),
			(u32)PAGE_ALIGN(1627406336));
	/* Oversized dimensions must saturate instead of wrapping or truncating u32. */
	{
		u32 cap = ALIGN_DOWN((u64)U32_MAX, PAGE_SIZE);

		KUNIT_EXPECT_EQ(test, apple_jpeg_coded_size(U32_MAX, 1080, AJ_SUBSAMPLING_420, 0),
				cap);
		KUNIT_EXPECT_EQ(test, apple_jpeg_coded_size(1920, U32_MAX, AJ_SUBSAMPLING_420, 0),
				cap);
		KUNIT_EXPECT_EQ(test, apple_jpeg_coded_size(65535, 65535, AJ_SUBSAMPLING_444, 0),
				cap);
	}
}

/* ---- decode ------------------------------------------------------------ */

/*
 * A minimal JPEG header: SOI, SOF (marker @sof), SOS, two bytes of entropy
 * data and EOI. @ids gives each component's identifier and H/V factors.
 */
static size_t apple_jpeg_test_hdr(u8 *b, u8 sof, u8 precision, u16 w, u16 h, u8 nf,
				  const u8 (*comp)[2], u8 ns, u8 tdta)
{
	size_t n = 0;

	b[n++] = 0xff; b[n++] = 0xd8;
	b[n++] = 0xff; b[n++] = sof;
	b[n++] = 0; b[n++] = 8 + 3 * nf;
	b[n++] = precision;
	b[n++] = h >> 8; b[n++] = h;
	b[n++] = w >> 8; b[n++] = w;
	b[n++] = nf;
	for (unsigned int i = 0; i < nf; i++) {
		b[n++] = comp[i][0];
		b[n++] = comp[i][1];
		b[n++] = i ? 1 : 0;
	}
	b[n++] = 0xff; b[n++] = 0xda;
	b[n++] = 0; b[n++] = 6 + 2 * ns;
	b[n++] = ns;
	for (unsigned int i = 0; i < ns; i++) {
		b[n++] = comp[i][0];
		b[n++] = i ? tdta : 0;
	}
	b[n++] = 0; b[n++] = 63; b[n++] = 0;
	b[n++] = 0x12; b[n++] = 0x34;
	b[n++] = 0xff; b[n++] = 0xd9;
	return n;
}

static void apple_jpeg_parse_test(struct kunit *test)
{
	static const u8 c420[3][2] = { { 1, 0x22 }, { 2, 0x11 }, { 3, 0x11 } };
	static const u8 c422[3][2] = { { 1, 0x21 }, { 2, 0x11 }, { 3, 0x11 } };
	static const u8 c444[3][2] = { { 1, 0x11 }, { 2, 0x11 }, { 3, 0x11 } };
	static const u8 c411[3][2] = { { 1, 0x41 }, { 2, 0x11 }, { 3, 0x11 } };
	static const u8 cmyk[4][2] = { { 1, 0x11 }, { 2, 0x11 }, { 3, 0x11 }, { 4, 0x11 } };
	struct apple_jpeg_dec_header hdr;
	u8 *b = kunit_kzalloc(test, 128, GFP_KERNEL);
	size_t n;

	KUNIT_ASSERT_NOT_NULL(test, b);
	n = apple_jpeg_test_hdr(b, 0xc0, 8, 1920, 1080, 3, c420, 3, 0x11);
	KUNIT_EXPECT_EQ(test, apple_jpeg_parse_header(b, n, &hdr), 0);
	KUNIT_EXPECT_EQ(test, hdr.width, 1920);
	KUNIT_EXPECT_EQ(test, hdr.height, 1080);
	KUNIT_EXPECT_EQ(test, hdr.coded, AJ_SUBSAMPLING_420);

	n = apple_jpeg_test_hdr(b, 0xc0, 8, 643, 479, 3, c422, 3, 0x11);
	KUNIT_EXPECT_EQ(test, apple_jpeg_parse_header(b, n, &hdr), 0);
	KUNIT_EXPECT_EQ(test, hdr.coded, AJ_SUBSAMPLING_422);
	n = apple_jpeg_test_hdr(b, 0xc0, 8, 33, 17, 3, c444, 3, 0x11);
	KUNIT_EXPECT_EQ(test, apple_jpeg_parse_header(b, n, &hdr), 0);
	KUNIT_EXPECT_EQ(test, hdr.coded, AJ_SUBSAMPLING_444);
	n = apple_jpeg_test_hdr(b, 0xc0, 8, 642, 482, 1, c444, 1, 0);
	KUNIT_EXPECT_EQ(test, apple_jpeg_parse_header(b, n, &hdr), 0);
	KUNIT_EXPECT_EQ(test, hdr.coded, AJ_SUBSAMPLING_GREY);

	/* Progressive, 8-bit extended, 12-bit, 4:1:1, four components. */
	n = apple_jpeg_test_hdr(b, 0xc2, 8, 640, 480, 3, c420, 3, 0x11);
	KUNIT_EXPECT_LT(test, apple_jpeg_parse_header(b, n, &hdr), 0);
	n = apple_jpeg_test_hdr(b, 0xc1, 8, 640, 480, 3, c420, 3, 0x11);
	KUNIT_EXPECT_EQ(test, apple_jpeg_parse_header(b, n, &hdr), -EOPNOTSUPP);
	n = apple_jpeg_test_hdr(b, 0xc1, 12, 640, 480, 3, c420, 3, 0x11);
	KUNIT_EXPECT_EQ(test, apple_jpeg_parse_header(b, n, &hdr), -EOPNOTSUPP);
	n = apple_jpeg_test_hdr(b, 0xc0, 8, 640, 480, 3, c411, 3, 0x11);
	KUNIT_EXPECT_EQ(test, apple_jpeg_parse_header(b, n, &hdr), -EOPNOTSUPP);
	n = apple_jpeg_test_hdr(b, 0xc0, 8, 640, 480, 4, cmyk, 4, 0x11);
	KUNIT_EXPECT_EQ(test, apple_jpeg_parse_header(b, n, &hdr), -EOPNOTSUPP);
	/* A scan of one of three components, or a third Huffman table. */
	n = apple_jpeg_test_hdr(b, 0xc0, 8, 640, 480, 3, c420, 1, 0x11);
	KUNIT_EXPECT_EQ(test, apple_jpeg_parse_header(b, n, &hdr), -EOPNOTSUPP);
	n = apple_jpeg_test_hdr(b, 0xc0, 8, 640, 480, 3, c420, 3, 0x21);
	KUNIT_EXPECT_EQ(test, apple_jpeg_parse_header(b, n, &hdr), -EOPNOTSUPP);
	/* Cut before the scan header, and not a JPEG at all. */
	n = apple_jpeg_test_hdr(b, 0xc0, 8, 640, 480, 3, c420, 3, 0x11);
	KUNIT_EXPECT_LT(test, apple_jpeg_parse_header(b, 21, &hdr), 0);
	b[0] = 0;
	KUNIT_EXPECT_LT(test, apple_jpeg_parse_header(b, n, &hdr), 0);

	/* Non-baseline SOS spectral selection or successive approximation. */
	n = apple_jpeg_test_hdr(b, 0xc0, 8, 640, 480, 3, c420, 3, 0x11);
	b[n - 7] = 1;	/* Ss = 1 */
	KUNIT_EXPECT_EQ(test, apple_jpeg_parse_header(b, n, &hdr), -EOPNOTSUPP);
	n = apple_jpeg_test_hdr(b, 0xc0, 8, 640, 480, 3, c420, 3, 0x11);
	b[n - 6] = 62;	/* Se = 62 */
	KUNIT_EXPECT_EQ(test, apple_jpeg_parse_header(b, n, &hdr), -EOPNOTSUPP);
	n = apple_jpeg_test_hdr(b, 0xc0, 8, 640, 480, 3, c420, 3, 0x11);
	b[n - 5] = 0x10;	/* Ah = 1 */
	KUNIT_EXPECT_EQ(test, apple_jpeg_parse_header(b, n, &hdr), -EOPNOTSUPP);

	/* Greyscale sampling factors outside ITU-T T.81 range 1..4. */
	{
		static const u8 gzero[1][2] = { { 1, 0x00 } };
		static const u8 ghigh[1][2] = { { 1, 0x51 } };
		static const u8 dupid[3][2] = { { 1, 0x22 }, { 1, 0x11 }, { 3, 0x11 } };

		n = apple_jpeg_test_hdr(b, 0xc0, 8, 640, 480, 1, gzero, 1, 0);
		KUNIT_EXPECT_EQ(test, apple_jpeg_parse_header(b, n, &hdr), -EINVAL);
		n = apple_jpeg_test_hdr(b, 0xc0, 8, 640, 480, 1, ghigh, 1, 0);
		KUNIT_EXPECT_EQ(test, apple_jpeg_parse_header(b, n, &hdr), -EINVAL);
		/* Duplicate SOF0 component identifiers. */
		n = apple_jpeg_test_hdr(b, 0xc0, 8, 640, 480, 3, dupid, 3, 0x11);
		KUNIT_EXPECT_EQ(test, apple_jpeg_parse_header(b, n, &hdr), -EINVAL);
		KUNIT_EXPECT_EQ(test, apple_jpeg_parse_header(NULL, n, &hdr), -EINVAL);
		KUNIT_EXPECT_EQ(test, apple_jpeg_parse_header(b, n, NULL), -EINVAL);
	}
}

static void apple_jpeg_dec_layout_test(struct kunit *test)
{
	static const struct {
		u32 w, h;
		enum apple_jpeg_subsampling coded, out;
		u32 cw, ch, cstride, coff, size;
	} cases[] = {
		{ 1920, 1080, AJ_SUBSAMPLING_420, AJ_SUBSAMPLING_420, 1920, 1088, 1920,
		  1920 * 1088, 1920 * 1088 * 3 / 2 },
		{ 642, 482, AJ_SUBSAMPLING_420, AJ_SUBSAMPLING_420, 656, 496, 656,
		  656 * 496, 656 * 496 * 3 / 2 },
		{ 643, 479, AJ_SUBSAMPLING_422, AJ_SUBSAMPLING_422, 656, 480, 656,
		  656 * 480, 656 * 480 * 2 },
		{ 642, 482, AJ_SUBSAMPLING_444, AJ_SUBSAMPLING_444, 656, 488, 1312,
		  656 * 488, 656 * 488 * 3 },
		{ 1920, 1080, AJ_SUBSAMPLING_GREY, AJ_SUBSAMPLING_420, 1920, 1080, 1920,
		  1920 * 1080, 1920 * 1080 * 3 / 2 },
		{ 1920, 1080, AJ_SUBSAMPLING_420, AJ_SUBSAMPLING_444, 1920, 1088, 3840,
		  1920 * 1088, 1920 * 1088 * 3 },
	};
	struct apple_jpeg_dec_layout l;

	for (unsigned int i = 0; i < ARRAY_SIZE(cases); i++) {
		apple_jpeg_dec_layout(cases[i].w, cases[i].h, cases[i].coded, cases[i].out, &l);
		KUNIT_EXPECT_EQ(test, l.coded_width, cases[i].cw);
		KUNIT_EXPECT_EQ(test, l.coded_height, cases[i].ch);
		KUNIT_EXPECT_EQ(test, l.bytesperline, cases[i].cw);
		KUNIT_EXPECT_EQ(test, l.chroma_stride, cases[i].cstride);
		KUNIT_EXPECT_EQ(test, l.chroma_offset, cases[i].coff);
		KUNIT_EXPECT_EQ(test, l.sizeimage, cases[i].size);
	}
}

static struct apple_jpeg_dec_job apple_jpeg_test_dec_job(void)
{
	struct apple_jpeg_dec_layout l;
	struct apple_jpeg_dec_job job = {
		.width = 1920, .height = 1080,
		.coded = AJ_SUBSAMPLING_420, .out = AJ_SUBSAMPLING_420,
		.input = 0x10000100000ULL, .input_size = 0x800000,
		.luma = 0x10001000000ULL,
	};

	apple_jpeg_dec_layout(job.width, job.height, job.coded, job.out, &l);
	job.chroma = job.luma + l.chroma_offset;
	job.luma_stride = l.bytesperline;
	job.chroma_stride = l.chroma_stride;
	job.output_end = job.luma + l.sizeimage - 1;
	return job;
}

static void apple_jpeg_decode_job_test(struct kunit *test)
{
	struct apple_jpeg_write *w = kunit_kcalloc(test, APPLE_JPEG_MAX_WRITES, sizeof(*w),
						   GFP_KERNEL);
	const struct apple_jpeg_reg_layout *rl = apple_jpeg_t8140.layout;
	struct apple_jpeg_dec_job job = apple_jpeg_test_dec_job();
	u32 base = rl->decode_block_base;
	int n;

	KUNIT_ASSERT_NOT_NULL(test, w);
	n = apple_jpeg_build_decode(&apple_jpeg_t8140, &job, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_EQ(test, w[0].offset, (u32)AJ_MODE);
	KUNIT_EXPECT_EQ(test, w[0].value, (u32)AJ_MODE_SETUP);
	KUNIT_EXPECT_EQ(test, w[n - 2].offset, (u32)AJ_MAIN_RUN);
	KUNIT_EXPECT_EQ(test, w[n - 2].value, 1U);
	KUNIT_EXPECT_EQ(test, w[n - 1].offset, (u32)AJ_COMMAND);
	KUNIT_EXPECT_EQ(test, w[n - 1].value, 1U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_MODE), (u32)AJ_MODE_DECODE);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_DECODE_ENABLE), 1U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_ENCODE_ENABLE), 0U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CODEC_MODE), 0U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CODEC), (u32)AJ_CODEC_420);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, base + AJ_DEC_PIXEL_FORMAT),
			(u32)AJ_DEC_FMT_420);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, base + AJ_DEC_MCUS_W), 120U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, base + AJ_DEC_MCUS_H), 68U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, base + AJ_DEC_BOTTOM_PIXELS), 8U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, base + AJ_DEC_BOTTOM_SAMPLES), 4U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, base + AJ_DEC_SCALE), 0U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_MCUS_W), 120U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_MCUS_H), 68U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_PLANE0_TILE_V), 16U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_PLANE1_TILE_V), 8U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_PLANE1_HEIGHT_M1), 539U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_PLANE0_STRIDE), 1920U);
	/* Wide addresses: low then high word. */
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, rl->input_plane0), 0x00100000U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, rl->input_plane0 + 4), 0x100U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, rl->input_end), 0x008fffffU);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, rl->output_start1),
			lower_32_bits(job.chroma));
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, rl->output_end),
			lower_32_bits(job.output_end));
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, rl->pipe_limit0), 0x1fU);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, rl->prefetch_write), 1U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_DEC_STREAM_CTRL),
			(u32)AJ_DEC_STREAM_CTRL_BASELINE);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_JPEG_IO_FLAGS), 0x3fU);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, rl->tiling), 0U);

	/* 4:2:2 at an odd width: the half-filled chroma column counts. */
	job.width = 643;
	job.height = 479;
	job.coded = AJ_SUBSAMPLING_422;
	job.out = AJ_SUBSAMPLING_422;
	job.luma_stride = 656;
	job.chroma_stride = 656;
	n = apple_jpeg_build_decode(&apple_jpeg_t8140, &job, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, base + AJ_DEC_RIGHT_PIXELS), 3U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, base + AJ_DEC_RIGHT_SAMPLES), 2U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_PLANE1_WIDTH_M1), 643U);

	/* 4:4:4 to NV12: chroma halved both ways, 8-pixel MCUs. */
	job.coded = AJ_SUBSAMPLING_444;
	job.out = AJ_SUBSAMPLING_420;
	n = apple_jpeg_build_decode(&apple_jpeg_t8140, &job, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CODEC), (u32)AJ_CODEC_444);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, base + AJ_DEC_MCUS_W), 81U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_MCUS_W), 41U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CHROMA_HALVE_H), 1U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CHROMA_HALVE_V), 1U);

	/* Greyscale: no horizontal halving of the absent chroma. */
	job.coded = AJ_SUBSAMPLING_GREY;
	n = apple_jpeg_build_decode(&apple_jpeg_t8140, &job, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CODEC), (u32)AJ_CODEC_GREY);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CHROMA_HALVE_H), 0U);
}

static void apple_jpeg_t6050_decode_job_test(struct kunit *test)
{
	struct apple_jpeg_write *w = kunit_kcalloc(test, APPLE_JPEG_MAX_WRITES, sizeof(*w),
						   GFP_KERNEL);
	static const u32 absent[] = {
		0x064, 0x068, 0x078, 0x07c, 0x0e8, 0x0ec, 0x0f0, 0x0f4,
		0x0f8, 0x0fc, 0x100, 0x104, 0x108, 0x10c, 0x110, 0x150,
	};
	struct apple_jpeg_variant t6050_dec = apple_jpeg_t6050;
	struct apple_jpeg_variant t8152_dec = apple_jpeg_t8152;
	const struct apple_jpeg_reg_layout *rl = t6050_dec.layout;
	struct apple_jpeg_dec_job job = apple_jpeg_test_dec_job();
	u32 base = rl->decode_block_base;
	int n;

	KUNIT_ASSERT_NOT_NULL(test, w);
	t6050_dec.decode = true;
	t8152_dec.decode = true;

	KUNIT_EXPECT_TRUE(test, apple_jpeg_can_decode(&t6050_dec, AJ_SUBSAMPLING_420,
						      AJ_SUBSAMPLING_420));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_can_decode(&t8152_dec, AJ_SUBSAMPLING_GREY,
						      AJ_SUBSAMPLING_444));
	KUNIT_EXPECT_FALSE(test, apple_jpeg_can_decode(&t6050_dec, AJ_SUBSAMPLING_420,
						       AJ_SUBSAMPLING_GREY));

	n = apple_jpeg_build_decode(&t6050_dec, &job, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_EQ(test, w[0].offset, (u32)AJ_MODE);
	KUNIT_EXPECT_EQ(test, w[0].value, (u32)AJ_MODE_SETUP);
	KUNIT_EXPECT_EQ(test, w[126].offset, (u32)AJ_MODE);
	KUNIT_EXPECT_EQ(test, w[126].value, (u32)AJ_MODE_OPEN);
	KUNIT_EXPECT_EQ(test, w[n - 2].offset, (u32)AJ_MAIN_RUN);
	KUNIT_EXPECT_EQ(test, w[n - 2].value, 1U);
	KUNIT_EXPECT_EQ(test, w[n - 1].offset, (u32)AJ_COMMAND);
	KUNIT_EXPECT_EQ(test, w[n - 1].value, 1U);

	for (unsigned int i = 0; i < ARRAY_SIZE(absent); i++)
		KUNIT_EXPECT_EQ(test, apple_jpeg_index(w, n, 0, absent[i]), -1);

	/* T6050 pipe limits / DMA IDs must keep their reset value (0x7f). */
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0b8), 0x7fU);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0bc), 0x7fU);
	KUNIT_EXPECT_EQ(test, apple_jpeg_index(w, n, 127, 0x0b8), -1);
	KUNIT_EXPECT_EQ(test, apple_jpeg_index(w, n, 127, 0x0bc), -1);

	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_MODE), (u32)AJ_MODE_DECODE);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_DECODE_ENABLE), 1U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_ENCODE_ENABLE), 0U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CODEC_MODE), 0U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CODEC), (u32)AJ_CODEC_420);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, rl->image_width), 1920U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, rl->image_height), 1080U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_T6050_DEC_WIDTH), 1920U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_T6050_DEC_HEIGHT), 1080U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_T6050_PX_MODE), (u32)AJ_CODEC_420);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, base + AJ_DEC_PIXEL_FORMAT),
			(u32)AJ_DEC_FMT_420);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, base + AJ_DEC_MCUS_W), 120U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, base + AJ_DEC_MCUS_H), 68U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, base + AJ_DEC_BOTTOM_PIXELS), 8U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, base + AJ_DEC_BOTTOM_SAMPLES), 4U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, base + AJ_DEC_SCALE), 0U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_PX_PLANE0_STRIDE), 1920U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, rl->tiling), 0U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, rl->prefetch_read), 0U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, rl->prefetch_write), 1U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_T6050_PRE_ENCODE), 0U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_DEC_STREAM_CTRL),
			(u32)AJ_DEC_STREAM_CTRL_BASELINE);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_JPEG_IO_FLAGS),
			(u32)(AJ_IO_FLAGS_T6050 | AJ_IO_FLAGS_ORDER |
			      AJ_IO_FLAGS_DECODE | AJ_IO_FLAGS_FROM_STREAM));

	/* Low address words first, then every high address word. */
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, rl->input_plane0), 0x00100000U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, rl->input_plane0 + 4), 0x100U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, rl->output_end),
			lower_32_bits(job.output_end));
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, rl->output_end + 4),
			upper_32_bits(job.output_end));
	KUNIT_EXPECT_LT(test, apple_jpeg_index(w, n, 127, rl->output_end),
			apple_jpeg_index(w, n, 127, rl->input_plane0 + 4));

	/* T8152 shares the T6050 layout; verify 4:2:2, 4:4:4 and greyscale. */
	job.width = 643;
	job.height = 479;
	job.coded = AJ_SUBSAMPLING_422;
	job.out = AJ_SUBSAMPLING_422;
	job.luma_stride = 656;
	job.chroma_stride = 656;
	n = apple_jpeg_build_decode(&t8152_dec, &job, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CODEC), (u32)AJ_CODEC_422);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_T6050_PX_MODE), (u32)AJ_CODEC_422);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, base + AJ_DEC_RIGHT_PIXELS), 3U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, base + AJ_DEC_RIGHT_SAMPLES), 2U);

	job.coded = AJ_SUBSAMPLING_444;
	job.out = AJ_SUBSAMPLING_444;
	job.chroma_stride = 1312;
	n = apple_jpeg_build_decode(&t8152_dec, &job, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CODEC), (u32)AJ_CODEC_444);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_T6050_PX_MODE), (u32)AJ_CODEC_444);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, base + AJ_DEC_PIXEL_FORMAT),
			(u32)AJ_DEC_FMT_444);

	job.coded = AJ_SUBSAMPLING_GREY;
	job.out = AJ_SUBSAMPLING_420;
	job.chroma_stride = 656;
	n = apple_jpeg_build_decode(&t8152_dec, &job, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CODEC), (u32)AJ_CODEC_GREY);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_T6050_PX_MODE), (u32)AJ_CODEC_420);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CHROMA_HALVE_H), 0U);
}

static void apple_jpeg_decode_reject_test(struct kunit *test)
{
	struct apple_jpeg_write *w = kunit_kcalloc(test, APPLE_JPEG_MAX_WRITES, sizeof(*w),
						   GFP_KERNEL);
	struct apple_jpeg_dec_job job;

	KUNIT_ASSERT_NOT_NULL(test, w);
	/* Decode is enabled only where it was verified. */
	KUNIT_EXPECT_TRUE(test, apple_jpeg_can_decode(&apple_jpeg_t8140, AJ_SUBSAMPLING_420,
						      AJ_SUBSAMPLING_420));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_can_decode(&apple_jpeg_t6041, AJ_SUBSAMPLING_GREY,
						      AJ_SUBSAMPLING_444));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_can_decode(&apple_jpeg_t8122, AJ_SUBSAMPLING_422,
						      AJ_SUBSAMPLING_420));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_can_decode(&apple_jpeg_t8112, AJ_SUBSAMPLING_420,
						      AJ_SUBSAMPLING_420));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_can_decode(&apple_jpeg_t6020, AJ_SUBSAMPLING_420,
						      AJ_SUBSAMPLING_420));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_can_decode(&apple_jpeg_t6000, AJ_SUBSAMPLING_420,
						      AJ_SUBSAMPLING_420));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_can_decode(&apple_jpeg_t6000, AJ_SUBSAMPLING_GREY,
						      AJ_SUBSAMPLING_444));
	KUNIT_EXPECT_FALSE(test, apple_jpeg_can_decode(&apple_jpeg_t6041, AJ_SUBSAMPLING_420,
						       AJ_SUBSAMPLING_GREY));
	KUNIT_EXPECT_FALSE(test, apple_jpeg_can_decode(&apple_jpeg_t6000, AJ_SUBSAMPLING_420,
						       AJ_SUBSAMPLING_GREY));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_can_decode(&apple_jpeg_t6050, AJ_SUBSAMPLING_420,
						      AJ_SUBSAMPLING_420));
	KUNIT_EXPECT_FALSE(test, apple_jpeg_can_decode(&apple_jpeg_t6050, AJ_SUBSAMPLING_420,
						       AJ_SUBSAMPLING_GREY));
	KUNIT_EXPECT_TRUE(test, apple_jpeg_can_decode(&apple_jpeg_t8152, AJ_SUBSAMPLING_420,
						      AJ_SUBSAMPLING_420));
	KUNIT_EXPECT_FALSE(test, apple_jpeg_can_decode(&apple_jpeg_t8152, AJ_SUBSAMPLING_420,
						       AJ_SUBSAMPLING_GREY));
	KUNIT_EXPECT_FALSE(test, apple_jpeg_can_decode(NULL, AJ_SUBSAMPLING_420,
						       AJ_SUBSAMPLING_420));

	job = apple_jpeg_test_dec_job();
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_decode(NULL, &job, w, APPLE_JPEG_MAX_WRITES),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_decode(&apple_jpeg_t8140, NULL, w,
						      APPLE_JPEG_MAX_WRITES), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_decode(&apple_jpeg_t8140, &job, NULL, 1), -EINVAL);
	{
		struct apple_jpeg_variant no_dec = apple_jpeg_t8152;

		no_dec.decode = false;
		KUNIT_EXPECT_FALSE(test, apple_jpeg_can_decode(&no_dec, AJ_SUBSAMPLING_420,
							       AJ_SUBSAMPLING_420));
		KUNIT_EXPECT_EQ(test, apple_jpeg_build_decode(&no_dec, &job, w,
							      APPLE_JPEG_MAX_WRITES), -EOPNOTSUPP);
	}
	job.input |= 4;
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_decode(&apple_jpeg_t8140, &job, w,
						      APPLE_JPEG_MAX_WRITES), -EINVAL);
	job = apple_jpeg_test_dec_job();
	job.luma_stride = 1904;
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_decode(&apple_jpeg_t8140, &job, w,
						      APPLE_JPEG_MAX_WRITES), -EINVAL);
	job = apple_jpeg_test_dec_job();
	job.input_size = 0;
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_decode(&apple_jpeg_t8140, &job, w,
						      APPLE_JPEG_MAX_WRITES), -EINVAL);
	job = apple_jpeg_test_dec_job();
	job.output_end = job.chroma - 1;
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_decode(&apple_jpeg_t8140, &job, w,
						      APPLE_JPEG_MAX_WRITES), -EINVAL);
	job = apple_jpeg_test_dec_job();
	job.width = 0;
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_decode(&apple_jpeg_t8140, &job, w,
						      APPLE_JPEG_MAX_WRITES), -EINVAL);
	job = apple_jpeg_test_dec_job();
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_decode(&apple_jpeg_t8140, &job, w, 8), -ENOSPC);
}

static void apple_jpeg_legacy_decode_job_test(struct kunit *test)
{
	struct apple_jpeg_write *w = kunit_kcalloc(test, APPLE_JPEG_MAX_WRITES, sizeof(*w),
						   GFP_KERNEL);
	const struct apple_jpeg_reg_layout *rl = apple_jpeg_t6000.layout;
	struct apple_jpeg_dec_layout dl;
	struct apple_jpeg_dec_job job = {
		.width = 1920, .height = 1080,
		.coded = AJ_SUBSAMPLING_420, .out = AJ_SUBSAMPLING_420,
		.input = 0x100000, .input_size = 0x800000,
		.luma = 0x1000000,
	};
	int n;

	KUNIT_ASSERT_NOT_NULL(test, w);
	KUNIT_ASSERT_EQ(test, rl->decode_block_base, 0x130);
	apple_jpeg_dec_layout(job.width, job.height, job.coded, job.out, &dl);
	job.chroma = job.luma + dl.chroma_offset;
	job.luma_stride = dl.bytesperline;
	job.chroma_stride = dl.chroma_stride;
	job.output_end = job.luma + dl.sizeimage - 1;

	n = apple_jpeg_build_decode(&apple_jpeg_t6000, &job, w, APPLE_JPEG_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_EQ(test, w[0].offset, (u32)AJ_MODE);
	KUNIT_EXPECT_EQ(test, w[0].value, (u32)AJ_MODE_SETUP);
	KUNIT_EXPECT_EQ(test, w[n - 2].offset, (u32)AJ_MAIN_RUN);
	KUNIT_EXPECT_EQ(test, w[n - 2].value, 1U);
	KUNIT_EXPECT_EQ(test, w[n - 1].offset, (u32)AJ_COMMAND);
	KUNIT_EXPECT_EQ(test, w[n - 1].value, 1U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_MODE), (u32)AJ_MODE_DECODE);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_DECODE_ENABLE), 1U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_ENCODE_ENABLE), 0U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CODEC_MODE), 0U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_CODEC), (u32)AJ_CODEC_420);

	/* Decode block sits at 0x130 on the legacy32 layout. */
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x130 + AJ_DEC_MCUS_W), 120U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x130 + AJ_DEC_MCUS_H), 68U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x130 + AJ_DEC_RIGHT_PIXELS), 16U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x130 + AJ_DEC_BOTTOM_PIXELS), 8U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x130 + AJ_DEC_RIGHT_SAMPLES), 8U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x130 + AJ_DEC_BOTTOM_SAMPLES), 4U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x130 + AJ_DEC_SCALE), 0U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x130 + AJ_DEC_PIXEL_FORMAT),
			(u32)AJ_DEC_FMT_420);

	/* Single-word 32-bit DMA addresses must not overwrite adjacent registers. */
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x08c), 0x00100000U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x090), 0x00100000U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x094), 0x1fU);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x098), 1U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x09c), 0x008fffffU);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0a0), 0x01000000U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0a4), lower_32_bits(job.chroma));
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0a8), lower_32_bits(job.output_end));
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0ac), 0x100U);
	for (unsigned int pointer = 0; pointer < 6; pointer++) {
		const u32 offsets[] = { 0x08c, 0x090, 0x09c, 0x0a0, 0x0a4, 0x0a8 };
		unsigned int count = 0;

		for (int i = 0; i < n; i++)
			count += w[i].offset == offsets[pointer];
		KUNIT_EXPECT_EQ(test, count, 2U);
	}
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x118), 0U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x11c), 1U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x160), 0U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x184), 0x03000000U);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_DEC_STREAM_CTRL),
			(u32)AJ_DEC_STREAM_CTRL_BASELINE);
	KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, AJ_JPEG_IO_FLAGS), 0x3fU);

	/* Last representable 32-bit inclusive boundaries are valid. */
	{
		struct apple_jpeg_dec_job edge = job;

		edge.input = 0xff800000;
		edge.output_end = U32_MAX;
		n = apple_jpeg_build_decode(&apple_jpeg_t6000, &edge, w, APPLE_JPEG_MAX_WRITES);
		KUNIT_ASSERT_GT(test, n, 0);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x09c), U32_MAX);
		KUNIT_EXPECT_EQ(test, apple_jpeg_last(w, n, 0x0a8), U32_MAX);
	}

	/* Any >32-bit DMA address or 32-bit end overflow must fail with -ERANGE. */
	for (unsigned int i = 0; i < 5; i++) {
		struct apple_jpeg_dec_job bad = job;
		int ret;

		switch (i) {
		case 0:
			bad.input |= BIT_ULL(32);
			break;
		case 1:
			bad.input = 0xffffffe0;
			break;
		case 2:
			bad.luma |= BIT_ULL(32);
			bad.chroma = bad.luma + dl.chroma_offset;
			bad.output_end = bad.luma + dl.sizeimage - 1;
			break;
		case 3:
			bad.chroma |= BIT_ULL(32);
			bad.output_end = bad.chroma + dl.sizeimage;
			break;
		default:
			bad.output_end |= BIT_ULL(32);
			break;
		}
		w[0].value = 0xdeadbeef;
		ret = apple_jpeg_build_decode(&apple_jpeg_t6000, &bad, w, APPLE_JPEG_MAX_WRITES);
		KUNIT_EXPECT_EQ(test, ret, -ERANGE);
		KUNIT_EXPECT_EQ(test, w[0].value, 0xdeadbeefU);
	}
}

/*
 * Encode/decode builders must verify that the full luma and chroma DMA spans
 * fit inside [luma/chroma, input_end] and [luma, chroma) / [chroma, output_end]
 * without overlap or u64 wrap, and raw/decode layout helpers must saturate on
 * 32-bit overflow rather than wrapping to zero or a smaller size.
 */
static void apple_jpeg_plane_bounds_and_layout_overflow_test(struct kunit *test)
{
	struct apple_jpeg_write *w = kunit_kcalloc(test, APPLE_JPEG_MAX_WRITES, sizeof(*w),
						   GFP_KERNEL);
	const struct apple_jpeg_reg_layout *wide = apple_jpeg_t8140.layout;
	const struct apple_jpeg_reg_layout *t6050 = apple_jpeg_t6050.layout;
	struct apple_jpeg_layout rl;
	struct apple_jpeg_dec_layout dl;
	struct apple_jpeg_job enc;
	struct apple_jpeg_dec_job dec;

	KUNIT_ASSERT_NOT_NULL(test, w);

	/* Encode 4:2:0: exact input_end succeeds; 1 byte short on chroma or luma fails. */
	apple_jpeg_raw_layout(1920, 1080, AJ_SUBSAMPLING_420, &rl);
	enc = apple_jpeg_test_job();
	enc.chroma = enc.luma + rl.chroma_offset;
	enc.input_end = enc.luma + rl.sizeimage - 1;
	KUNIT_EXPECT_GT(test, apple_jpeg_build_job(wide, &enc, w, APPLE_JPEG_MAX_WRITES), 0);
	enc.input_end--;
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_job(wide, &enc, w, APPLE_JPEG_MAX_WRITES), -EINVAL);

	/* Encode 4:2:2 / 4:4:4: chroma plane exceeding input_end must fail. */
	apple_jpeg_raw_layout(1920, 1080, AJ_SUBSAMPLING_422, &rl);
	enc = apple_jpeg_test_job();
	enc.subsampling = AJ_SUBSAMPLING_422;
	enc.chroma = enc.luma + rl.chroma_offset;
	enc.input_end = enc.luma + rl.sizeimage - 1;
	KUNIT_EXPECT_GT(test, apple_jpeg_build_job(wide, &enc, w, APPLE_JPEG_MAX_WRITES), 0);
	enc.input_end--;
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_job(wide, &enc, w, APPLE_JPEG_MAX_WRITES), -EINVAL);

	apple_jpeg_raw_layout(1920, 1080, AJ_SUBSAMPLING_444, &rl);
	enc = apple_jpeg_test_job();
	enc.subsampling = AJ_SUBSAMPLING_444;
	enc.chroma_stride = rl.chroma_stride;
	enc.chroma = enc.luma + rl.chroma_offset;
	enc.input_end = enc.luma + rl.sizeimage - 1;
	KUNIT_EXPECT_GT(test, apple_jpeg_build_job(t6050, &enc, w, APPLE_JPEG_MAX_WRITES), 0);
	enc.input_end--;
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_job(t6050, &enc, w, APPLE_JPEG_MAX_WRITES), -EINVAL);

	/* Encode GREY: MCU-padded luma must fit within input_end. */
	apple_jpeg_raw_layout(640, 481, AJ_SUBSAMPLING_GREY, &rl);
	enc = apple_jpeg_test_job();
	enc.width = 640;
	enc.height = 481;
	enc.subsampling = AJ_SUBSAMPLING_GREY;
	enc.luma_stride = rl.bytesperline;
	enc.chroma_stride = 0;
	enc.chroma = enc.luma;
	enc.input_end = enc.luma + rl.sizeimage - 1;
	KUNIT_EXPECT_GT(test, apple_jpeg_build_job(t6050, &enc, w, APPLE_JPEG_MAX_WRITES), 0);
	enc.input_end--;
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_job(t6050, &enc, w, APPLE_JPEG_MAX_WRITES), -EINVAL);

	/* Decode: exact boundaries succeed; overlapping chroma or short output_end fail. */
	dec = apple_jpeg_test_dec_job();
	KUNIT_EXPECT_GT(test, apple_jpeg_build_decode(&apple_jpeg_t8140, &dec, w,
						      APPLE_JPEG_MAX_WRITES), 0);
	dec.output_end--;
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_decode(&apple_jpeg_t8140, &dec, w,
						      APPLE_JPEG_MAX_WRITES), -EINVAL);
	dec = apple_jpeg_test_dec_job();
	dec.chroma -= 32;
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_decode(&apple_jpeg_t8140, &dec, w,
						      APPLE_JPEG_MAX_WRITES), -EINVAL);
	dec = apple_jpeg_test_dec_job();
	dec.chroma = dec.luma;
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_decode(&apple_jpeg_t8140, &dec, w,
						      APPLE_JPEG_MAX_WRITES), -EINVAL);

	/* Layout helpers: 65535x65535 and U32_MAX must saturate, never wrap to 0 or smaller. */
	apple_jpeg_raw_layout(65535, 65535, AJ_SUBSAMPLING_420, &rl);
	KUNIT_EXPECT_EQ(test, rl.bytesperline, 65536U);
	KUNIT_EXPECT_EQ(test, rl.chroma_offset, 65536U * 65535U);
	KUNIT_EXPECT_EQ(test, rl.sizeimage, U32_MAX);

	apple_jpeg_raw_layout(U32_MAX, U32_MAX, AJ_SUBSAMPLING_444, &rl);
	KUNIT_EXPECT_EQ(test, rl.bytesperline, U32_MAX);
	KUNIT_EXPECT_EQ(test, rl.sizeimage, U32_MAX);

	apple_jpeg_dec_layout(65535, 65535, AJ_SUBSAMPLING_420, AJ_SUBSAMPLING_420, &dl);
	KUNIT_EXPECT_EQ(test, dl.coded_width, 65536U);
	KUNIT_EXPECT_EQ(test, dl.coded_height, 65536U);
	KUNIT_EXPECT_EQ(test, dl.chroma_offset, U32_MAX);
	KUNIT_EXPECT_EQ(test, dl.sizeimage, U32_MAX);

	apple_jpeg_dec_layout(49152, 49152, AJ_SUBSAMPLING_444, AJ_SUBSAMPLING_444, &dl);
	KUNIT_EXPECT_EQ(test, dl.chroma_offset, 49152U * 49152U);
	KUNIT_EXPECT_EQ(test, dl.sizeimage, U32_MAX);

	/* 64-bit plane end wraparound must fail with -ERANGE; NULL layouts are safe. */
	enc = apple_jpeg_test_job();
	enc.chroma = U64_MAX - 31;
	enc.input_end = U64_MAX;
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_job(wide, &enc, w, APPLE_JPEG_MAX_WRITES), -ERANGE);

	dec = apple_jpeg_test_dec_job();
	dec.chroma = U64_MAX - 31;
	dec.output_end = U64_MAX;
	KUNIT_EXPECT_EQ(test, apple_jpeg_build_decode(&apple_jpeg_t8140, &dec, w,
						      APPLE_JPEG_MAX_WRITES), -ERANGE);

	apple_jpeg_raw_layout(1920, 1080, AJ_SUBSAMPLING_420, NULL);
	apple_jpeg_dec_layout(1920, 1080, AJ_SUBSAMPLING_420, AJ_SUBSAMPLING_420, NULL);
}

struct aj_test_wd_obs {
	unsigned int writes;
	unsigned int resets;
	unsigned int resets_at_finish;
	int reset_error;
	int power_off_error;
	unsigned int power_checks;
	struct v4l2_m2m_dev *m2m;
	struct v4l2_m2m_ctx *m2m_ctx;
	unsigned int finishes;
	struct apple_jpeg_ctx *finished_ctx;
	int finish_err;
	unsigned int frees;
};

static void aj_test_stub_write(struct apple_jpeg *jpeg, u32 reg, u32 val)
{
	struct kunit *test = kunit_get_current_test();
	struct aj_test_wd_obs *obs = test ? test->priv : NULL;

	if (obs)
		obs->writes++;
}

static int aj_test_stub_reset(struct apple_jpeg *jpeg)
{
	struct kunit *test = kunit_get_current_test();
	struct aj_test_wd_obs *obs = test->priv;

	obs->resets++;
	return obs->reset_error;
}

static int aj_test_stub_power_off(struct apple_jpeg *jpeg)
{
	struct kunit *test = kunit_get_current_test();
	struct aj_test_wd_obs *obs = test->priv;

	obs->power_checks++;
	return obs->power_off_error;
}

static void aj_test_stub_finish(struct apple_jpeg *jpeg,
				struct apple_jpeg_ctx *ctx, int err)
{
	struct kunit *test = kunit_get_current_test();
	struct aj_test_wd_obs *obs = test ? test->priv : NULL;

	if (obs) {
		obs->resets_at_finish = obs->resets;
		obs->finishes++;
		obs->finished_ctx = ctx;
		obs->finish_err = err;
		if (obs->m2m_ctx)
			v4l2_m2m_job_finish(obs->m2m, obs->m2m_ctx);
	}
}

static void aj_test_stub_free(struct v4l2_device *v4l2_dev)
{
	struct aj_test_wd_obs *obs = kunit_get_current_test()->priv;

	obs->frees++;
}

static int aj_test_stub_force_suspend_fail(struct device *dev)
{
	return -EBUSY;
}

static void aj_test_free_dev_action(void *data)
{
	aj_kunit_free_dev(data);
}

static void aj_test_release_m2m_action(void *data)
{
	v4l2_m2m_release(data);
}

static void aj_test_pm_disable_action(void *data)
{
	pm_runtime_disable(data);
}

struct aj_test_m2m_ctx {
	struct device *dev;
	struct mutex lock;	/* serialises test vb2 queues */
	struct v4l2_m2m_dev *m2m_dev;
	struct v4l2_m2m_ctx *m2m_ctx;
	unsigned int pending;
	unsigned int run_count;
	bool hold_job;
};

static int aj_test_m2m_job_ready(void *priv)
{
	struct aj_test_m2m_ctx *tctx = priv;

	return tctx->pending > 0;
}

static void aj_test_m2m_device_run(void *priv)
{
	struct aj_test_m2m_ctx *tctx = priv;

	tctx->pending--;
	tctx->run_count++;
	if (tctx->hold_job)
		return;
	v4l2_m2m_job_finish(tctx->m2m_dev, tctx->m2m_ctx);
}

static const struct v4l2_m2m_ops aj_test_m2m_ops = {
	.device_run = aj_test_m2m_device_run,
	.job_ready = aj_test_m2m_job_ready,
};

static int aj_test_queue_setup(struct vb2_queue *q, unsigned int *nbufs,
			       unsigned int *nplanes, unsigned int sizes[],
			       struct device *alloc_devs[])
{
	return 0;
}

static void aj_test_buf_queue(struct vb2_buffer *vb)
{
}

static const struct vb2_ops aj_test_vb2_ops = {
	.queue_setup = aj_test_queue_setup,
	.buf_queue = aj_test_buf_queue,
};

static int aj_test_queue_init(void *priv, struct vb2_queue *src,
			      struct vb2_queue *dst)
{
	struct aj_test_m2m_ctx *tctx = priv;
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src->io_modes = VB2_MMAP;
	src->drv_priv = tctx;
	src->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src->ops = &aj_test_vb2_ops;
	src->mem_ops = &vb2_dma_contig_memops;
	src->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src->lock = &tctx->lock;
	src->dev = tctx->dev;
	ret = vb2_queue_init(src);
	if (ret)
		return ret;

	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst->io_modes = VB2_MMAP;
	dst->drv_priv = tctx;
	dst->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst->ops = &aj_test_vb2_ops;
	dst->mem_ops = &vb2_dma_contig_memops;
	dst->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst->lock = &tctx->lock;
	dst->dev = tctx->dev;
	return vb2_queue_init(dst);
}

static void aj_test_release_m2m_ctx_action(void *data)
{
	struct v4l2_m2m_ctx *m2m_ctx = data;

	v4l2_m2m_get_src_vq(m2m_ctx)->streaming = 0;
	v4l2_m2m_get_dst_vq(m2m_ctx)->streaming = 0;
	v4l2_m2m_ctx_release(m2m_ctx);
}

static void apple_jpeg_watchdog_unpowered_no_mmio_test(struct kunit *test)
{
	struct apple_jpeg_ctx *dummy_ctx = (struct apple_jpeg_ctx *)(uintptr_t)0x1234;
	struct apple_jpeg_ctx *active = dummy_ctx;
	struct aj_test_wd_obs *obs;
	struct device *dev;
	struct apple_jpeg *jpeg;
	int ret;

	obs = kunit_kzalloc(test, sizeof(*obs), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, obs);

	dev = kunit_device_register(test, "aj-watchdog-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	jpeg = aj_kunit_alloc_dev(dev, NULL);
	KUNIT_ASSERT_NOT_NULL(test, jpeg);
	ret = kunit_add_action_or_reset(test, aj_test_free_dev_action, jpeg);
	KUNIT_ASSERT_EQ(test, ret, 0);

	pm_runtime_enable(dev);
	ret = kunit_add_action_or_reset(test, aj_test_pm_disable_action, dev);
	KUNIT_ASSERT_EQ(test, ret, 0);

	test->priv = obs;
	kunit_activate_static_stub(test, aj_write, aj_test_stub_write);
	kunit_activate_static_stub(test, aj_reset, aj_test_stub_reset);
	kunit_activate_static_stub(test, aj_verify_power_off, aj_test_stub_power_off);
	kunit_activate_static_stub(test, aj_finish, aj_test_stub_finish);

	/*
	 * Case 1: runtime PM is enabled and the device is RPM_SUSPENDED.
	 * Watchdog must retire the active job without touching engine MMIO.
	 */
	pm_runtime_get_noresume(dev);
	aj_kunit_set_watchdog_state(jpeg, dummy_ctx, jiffies - 1, false);
	aj_kunit_run_watchdog(jpeg);
	aj_kunit_get_watchdog_state(jpeg, &active, NULL);

	KUNIT_EXPECT_EQ(test, obs->writes, 0U);
	KUNIT_EXPECT_EQ(test, obs->resets, 0U);
	KUNIT_EXPECT_EQ(test, obs->finishes, 1U);
	KUNIT_EXPECT_PTR_EQ(test, obs->finished_ctx, dummy_ctx);
	KUNIT_EXPECT_EQ(test, obs->finish_err, -ETIMEDOUT);
	KUNIT_EXPECT_NULL(test, active);
	KUNIT_EXPECT_EQ(test, obs->power_checks, 1U);
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 1);

	/*
	 * Case 2: device is RPM_ACTIVE. Watchdog pins PM under hw_lock,
	 * quiesces AJ_MAIN_RUN + AJ_IRQ_MASK, and releases its PM reference.
	 */
	*obs = (struct aj_test_wd_obs){};
	pm_runtime_disable(dev);
	KUNIT_ASSERT_EQ(test, pm_runtime_set_active(dev), 0);
	pm_runtime_enable(dev);
	aj_kunit_set_watchdog_state(jpeg, dummy_ctx, jiffies - 1, false);
	aj_kunit_run_watchdog(jpeg);
	aj_kunit_get_watchdog_state(jpeg, &active, NULL);

	KUNIT_EXPECT_EQ(test, obs->resets_at_finish, 1U);
	KUNIT_EXPECT_EQ(test, obs->writes, 2U);
	KUNIT_EXPECT_EQ(test, obs->finishes, 1U);
	KUNIT_EXPECT_EQ(test, obs->finish_err, -ETIMEDOUT);
	KUNIT_EXPECT_NULL(test, active);
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 1);

	/*
	 * Case 3: stale watchdog firing before current job's deadline must not
	 * cancel the job or touch MMIO.
	 */
	*obs = (struct aj_test_wd_obs){};
	aj_kunit_set_watchdog_state(jpeg, dummy_ctx,
				    jiffies + msecs_to_jiffies(60000), false);
	aj_kunit_run_watchdog(jpeg);
	aj_kunit_get_watchdog_state(jpeg, &active, NULL);

	KUNIT_EXPECT_EQ(test, obs->writes, 0U);
	KUNIT_EXPECT_EQ(test, obs->finishes, 0U);
	KUNIT_EXPECT_PTR_EQ(test, active, dummy_ctx);
	aj_kunit_set_watchdog_state(jpeg, NULL, 0, false);
	pm_runtime_put_noidle(dev);
}

static const struct file_operations aj_test_fops = {
	.owner = THIS_MODULE,
};

static void apple_jpeg_persistent_failure_test(struct kunit *test)
{
	struct aj_test_wd_obs obs = { .reset_error = -ETIMEDOUT,
				      .power_off_error = -EBUSY };
	struct aj_test_m2m_ctx *tctx;
	struct v4l2_m2m_dev *m2m;
	struct apple_jpeg_ctx *ctx;
	struct apple_jpeg *jpeg;
	struct device *dev;
	struct file *file;
	bool pending;

	dev = kunit_device_register(test, "aj-recovery");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	m2m = v4l2_m2m_init(&aj_test_m2m_ops);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, m2m);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, aj_test_release_m2m_action, m2m), 0);
	jpeg = aj_kunit_alloc_dev(dev, m2m);
	KUNIT_ASSERT_NOT_NULL(test, jpeg);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, aj_test_free_dev_action, jpeg), 0);
	tctx = kunit_kzalloc(test, sizeof(*tctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, tctx);
	tctx->hold_job = true;
	tctx->dev = dev;
	tctx->m2m_dev = m2m;
	mutex_init(&tctx->lock);
	tctx->m2m_ctx = v4l2_m2m_ctx_init(m2m, tctx, aj_test_queue_init);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, tctx->m2m_ctx);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, aj_test_release_m2m_ctx_action,
							tctx->m2m_ctx), 0);
	v4l2_m2m_set_src_buffered(tctx->m2m_ctx, true);
	v4l2_m2m_set_dst_buffered(tctx->m2m_ctx, true);
	v4l2_m2m_get_src_vq(tctx->m2m_ctx)->streaming = 1;
	v4l2_m2m_get_dst_vq(tctx->m2m_ctx)->streaming = 1;
	obs.m2m = m2m;
	obs.m2m_ctx = tctx->m2m_ctx;
	file = anon_inode_getfile("aj-test", &aj_test_fops, NULL, O_RDWR);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, file);
	ctx = aj_kunit_start_job(jpeg, file, tctx->m2m_ctx);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	test->priv = &obs;
	kunit_activate_static_stub(test, aj_write, aj_test_stub_write);
	kunit_activate_static_stub(test, aj_reset, aj_test_stub_reset);
	kunit_activate_static_stub(test, aj_verify_power_off, aj_test_stub_power_off);
	kunit_activate_static_stub(test, aj_finish, aj_test_stub_finish);

	tctx->pending = 1;
	v4l2_m2m_try_schedule(tctx->m2m_ctx);
	KUNIT_EXPECT_PTR_EQ(test, v4l2_m2m_get_curr_priv(m2m), tctx);

	/* Runtime PM disabled, even with an active status and a job pin. */
	KUNIT_ASSERT_EQ(test, pm_runtime_set_active(dev), 0);
	pm_runtime_get_noresume(dev);
	aj_kunit_run_watchdog(jpeg);
	aj_kunit_get_watchdog_state(jpeg, NULL, &pending);
	KUNIT_EXPECT_FALSE(test, pending);
	KUNIT_EXPECT_EQ(test, obs.writes, 0U);
	KUNIT_EXPECT_EQ(test, obs.resets, 0U);
	KUNIT_EXPECT_EQ(test, obs.finishes, 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 1);

	pm_runtime_enable(dev);
	KUNIT_EXPECT_EQ(test, aj_streamoff(file, NULL, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE), -EBUSY);
	KUNIT_EXPECT_EQ(test, obs.resets, 1U);
	KUNIT_EXPECT_EQ(test, obs.writes, 2U);
	KUNIT_EXPECT_EQ(test, obs.finishes, 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 1);
	KUNIT_EXPECT_EQ(test, file_count(file), 2UL);
	fput(file);	/* Last userspace close leaves DMA and its queues pinned. */
	KUNIT_EXPECT_EQ(test, aj_suspend(dev), -EBUSY);
	KUNIT_EXPECT_EQ(test, file_count(file), 1UL);
	KUNIT_EXPECT_PTR_EQ(test, v4l2_m2m_get_curr_priv(m2m), tctx);
	KUNIT_EXPECT_EQ(test, obs.finishes, 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 1);
	aj_kunit_run_watchdog(jpeg);
	KUNIT_EXPECT_EQ(test, obs.power_checks, 3U);

	/* Cancellation and suspend can retry, each with one bounded attempt. */
	obs.power_off_error = 0;
	KUNIT_EXPECT_EQ(test, aj_suspend(dev), 0);
	KUNIT_EXPECT_EQ(test, obs.finishes, 1U);
	KUNIT_EXPECT_PTR_EQ(test, obs.finished_ctx, ctx);
	KUNIT_EXPECT_EQ(test, obs.power_checks, 4U);
	KUNIT_EXPECT_NULL(test, v4l2_m2m_get_curr_priv(m2m));
	/* The finish stub observes completion without consuming the job pin. */
	pm_runtime_put_noidle(dev);
	pm_runtime_disable(dev);
}

/* Unbind during a job whose DMA cannot be fenced, as after a hung engine. */
static void apple_jpeg_unbind_job_test(struct kunit *test)
{
	struct aj_test_wd_obs obs = { .reset_error = -ETIMEDOUT,
				      .power_off_error = -EBUSY };
	struct aj_test_m2m_ctx *tctx;
	struct v4l2_device *v4l2;
	struct v4l2_m2m_dev *m2m;
	struct apple_jpeg_ctx *ctx;
	struct apple_jpeg *jpeg;
	struct device *dev;
	struct file *file;
	bool pending;

	dev = kunit_device_register(test, "aj-unbind");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	m2m = v4l2_m2m_init(&aj_test_m2m_ops);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, m2m);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, aj_test_release_m2m_action, m2m), 0);
	jpeg = aj_kunit_alloc_dev(dev, m2m);
	KUNIT_ASSERT_NOT_NULL(test, jpeg);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, aj_test_free_dev_action, jpeg), 0);
	v4l2 = aj_kunit_v4l2_dev(jpeg);
	KUNIT_ASSERT_EQ(test, v4l2_device_register(dev, v4l2), 0);
	v4l2->release = aj_free;
	v4l2_device_get(v4l2);	/* An open video node. */
	tctx = kunit_kzalloc(test, sizeof(*tctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, tctx);
	tctx->hold_job = true;
	tctx->dev = dev;
	tctx->m2m_dev = m2m;
	mutex_init(&tctx->lock);
	tctx->m2m_ctx = v4l2_m2m_ctx_init(m2m, tctx, aj_test_queue_init);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, tctx->m2m_ctx);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, aj_test_release_m2m_ctx_action,
							tctx->m2m_ctx), 0);
	v4l2_m2m_set_src_buffered(tctx->m2m_ctx, true);
	v4l2_m2m_set_dst_buffered(tctx->m2m_ctx, true);
	v4l2_m2m_get_src_vq(tctx->m2m_ctx)->streaming = 1;
	v4l2_m2m_get_dst_vq(tctx->m2m_ctx)->streaming = 1;
	obs.m2m = m2m;
	obs.m2m_ctx = tctx->m2m_ctx;
	file = anon_inode_getfile("aj-test", &aj_test_fops, NULL, O_RDWR);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, file);
	ctx = aj_kunit_start_job(jpeg, file, tctx->m2m_ctx);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	test->priv = &obs;
	kunit_activate_static_stub(test, aj_write, aj_test_stub_write);
	kunit_activate_static_stub(test, aj_reset, aj_test_stub_reset);
	kunit_activate_static_stub(test, aj_verify_power_off, aj_test_stub_power_off);
	kunit_activate_static_stub(test, aj_finish, aj_test_stub_finish);
	kunit_activate_static_stub(test, aj_free, aj_test_stub_free);

	tctx->pending = 1;
	v4l2_m2m_try_schedule(tctx->m2m_ctx);
	KUNIT_EXPECT_PTR_EQ(test, v4l2_m2m_get_curr_priv(m2m), tctx);
	KUNIT_ASSERT_EQ(test, pm_runtime_set_active(dev), 0);
	pm_runtime_get_noresume(dev);

	/* Runtime PM disabled and power-off refused: unbind keeps the job. */
	KUNIT_EXPECT_EQ(test, aj_unbind(jpeg), -EBUSY);
	KUNIT_EXPECT_EQ(test, obs.writes, 0U);
	KUNIT_EXPECT_EQ(test, obs.finishes, 0U);
	KUNIT_EXPECT_EQ(test, obs.power_checks, 1U);
	KUNIT_EXPECT_PTR_EQ(test, v4l2_m2m_get_curr_priv(m2m), tctx);
	aj_kunit_get_watchdog_state(jpeg, NULL, &pending);
	KUNIT_EXPECT_FALSE(test, pending);
	KUNIT_EXPECT_EQ(test, file_count(file), 2UL);
	fput(file);	/* Last close: the job's reference defers release. */
	KUNIT_EXPECT_EQ(test, file_count(file), 1UL);

	/* Devm teardown drops unbind's reference, not the open node's. */
	aj_cleanup(jpeg);
	KUNIT_EXPECT_EQ(test, obs.frees, 0U);

	/* Once power-off is confirmed the job ends once and drops the file. */
	obs.power_off_error = 0;
	KUNIT_EXPECT_EQ(test, aj_unbind(jpeg), 0);
	KUNIT_EXPECT_EQ(test, obs.finishes, 1U);
	KUNIT_EXPECT_PTR_EQ(test, obs.finished_ctx, ctx);
	KUNIT_EXPECT_EQ(test, obs.finish_err, -ETIMEDOUT);
	KUNIT_EXPECT_NULL(test, v4l2_m2m_get_curr_priv(m2m));
	KUNIT_EXPECT_EQ(test, obs.frees, 0U);

	/* The deferred release of the last open file frees the state. */
	v4l2_device_put(v4l2);
	KUNIT_EXPECT_EQ(test, obs.frees, 1U);
	pm_runtime_put_noidle(dev);
}

static void apple_jpeg_suspend_cancels_watchdog_test(struct kunit *test)
{
	struct v4l2_m2m_dev *m2m_dev;
	struct device *dev;
	struct apple_jpeg *jpeg;
	bool pending = true;
	int ret;

	dev = kunit_device_register(test, "aj-suspend-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	m2m_dev = v4l2_m2m_init(&aj_test_m2m_ops);
	KUNIT_ASSERT_FALSE(test, IS_ERR(m2m_dev));
	ret = kunit_add_action_or_reset(test, aj_test_release_m2m_action,
					m2m_dev);
	KUNIT_ASSERT_EQ(test, ret, 0);

	jpeg = aj_kunit_alloc_dev(dev, m2m_dev);
	KUNIT_ASSERT_NOT_NULL(test, jpeg);
	ret = kunit_add_action_or_reset(test, aj_test_free_dev_action, jpeg);
	KUNIT_ASSERT_EQ(test, ret, 0);

	aj_kunit_set_watchdog_state(jpeg, NULL, 0, true);
	aj_kunit_get_watchdog_state(jpeg, NULL, &pending);
	KUNIT_ASSERT_TRUE(test, pending);

	KUNIT_EXPECT_EQ(test, aj_suspend(dev), 0);
	aj_kunit_get_watchdog_state(jpeg, NULL, &pending);
	KUNIT_EXPECT_FALSE(test, pending);
}

static void apple_jpeg_suspend_error_resumes_m2m_test(struct kunit *test)
{
	struct aj_test_m2m_ctx *tctx;
	struct v4l2_m2m_dev *m2m_dev;
	struct v4l2_m2m_ctx *m2m_ctx;
	struct device *dev;
	struct apple_jpeg *jpeg;
	bool pending = true;
	int ret;

	tctx = kunit_kzalloc(test, sizeof(*tctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, tctx);

	dev = kunit_device_register(test, "aj-suspend-err-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	m2m_dev = v4l2_m2m_init(&aj_test_m2m_ops);
	KUNIT_ASSERT_FALSE(test, IS_ERR(m2m_dev));
	ret = kunit_add_action_or_reset(test, aj_test_release_m2m_action,
					m2m_dev);
	KUNIT_ASSERT_EQ(test, ret, 0);

	tctx->dev = dev;
	mutex_init(&tctx->lock);
	tctx->m2m_dev = m2m_dev;
	m2m_ctx = v4l2_m2m_ctx_init(m2m_dev, tctx, aj_test_queue_init);
	KUNIT_ASSERT_FALSE(test, IS_ERR(m2m_ctx));
	tctx->m2m_ctx = m2m_ctx;
	ret = kunit_add_action_or_reset(test, aj_test_release_m2m_ctx_action,
					m2m_ctx);
	KUNIT_ASSERT_EQ(test, ret, 0);

	v4l2_m2m_set_src_buffered(m2m_ctx, true);
	v4l2_m2m_set_dst_buffered(m2m_ctx, true);
	v4l2_m2m_get_src_vq(m2m_ctx)->streaming = 1;
	v4l2_m2m_get_dst_vq(m2m_ctx)->streaming = 1;

	jpeg = aj_kunit_alloc_dev(dev, m2m_dev);
	KUNIT_ASSERT_NOT_NULL(test, jpeg);
	ret = kunit_add_action_or_reset(test, aj_test_free_dev_action, jpeg);
	KUNIT_ASSERT_EQ(test, ret, 0);

	aj_kunit_set_watchdog_state(jpeg, NULL, 0, true);
	kunit_activate_static_stub(test, aj_force_suspend,
				   aj_test_stub_force_suspend_fail);

	KUNIT_EXPECT_EQ(test, aj_suspend(dev), -EBUSY);
	aj_kunit_get_watchdog_state(jpeg, NULL, &pending);
	KUNIT_EXPECT_FALSE(test, pending);

	/*
	 * After a failed suspend, m2m_dev must have been resumed so new jobs
	 * are not permanently wedged behind QUEUE_PAUSED.
	 */
	tctx->pending = 1;
	v4l2_m2m_try_schedule(m2m_ctx);
	KUNIT_EXPECT_EQ(test, tctx->run_count, 1U);
}

static struct kunit_case apple_jpeg_cases[] = {
	KUNIT_CASE(apple_jpeg_hwrev_test),
	KUNIT_CASE(apple_jpeg_layout_test),
	KUNIT_CASE(apple_jpeg_older_hwrev_test),
	KUNIT_CASE(apple_jpeg_t6050_layout_test),
	KUNIT_CASE(apple_jpeg_t6050_job_test),
	KUNIT_CASE(apple_jpeg_legacy_job_test),
	KUNIT_CASE(apple_jpeg_address_reject_test),
	KUNIT_CASE(apple_jpeg_defaults_test),
	KUNIT_CASE(apple_jpeg_quant_test),
	KUNIT_CASE(apple_jpeg_job_420_test),
	KUNIT_CASE(apple_jpeg_job_422_test),
	KUNIT_CASE(apple_jpeg_job_reject_test),
	KUNIT_CASE(apple_jpeg_raw_layout_test),
	KUNIT_CASE(apple_jpeg_coded_size_test),
	KUNIT_CASE(apple_jpeg_parse_test),
	KUNIT_CASE(apple_jpeg_dec_layout_test),
	KUNIT_CASE(apple_jpeg_decode_job_test),
	KUNIT_CASE(apple_jpeg_t6050_decode_job_test),
	KUNIT_CASE(apple_jpeg_legacy_decode_job_test),
	KUNIT_CASE(apple_jpeg_decode_reject_test),
	KUNIT_CASE(apple_jpeg_plane_bounds_and_layout_overflow_test),
	KUNIT_CASE(apple_jpeg_watchdog_unpowered_no_mmio_test),
	KUNIT_CASE(apple_jpeg_persistent_failure_test),
	KUNIT_CASE(apple_jpeg_unbind_job_test),
	KUNIT_CASE(apple_jpeg_suspend_cancels_watchdog_test),
	KUNIT_CASE(apple_jpeg_suspend_error_resumes_m2m_test),
	{ }
};

static struct kunit_suite apple_jpeg_suite = {
	.name = "apple-jpeg",
	.test_cases = apple_jpeg_cases,
};
kunit_test_suite(apple_jpeg_suite);

MODULE_DESCRIPTION("KUnit tests for the Apple JPEG encoder and decoder");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("EXPORTED_FOR_KUNIT_TESTING");
