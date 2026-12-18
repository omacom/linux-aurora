// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the Apple scaler/CSC register encodings.
 *
 * The expected words are what the engine was driven with for the same
 * conversions in our macOS capture (traces/display/20261108-msr-trace),
 * and they equal the textbook BT.601/BT.709/BT.2020 matrices in Q3.12.
 */
#include <kunit/device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>
#include <linux/array_size.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/fcntl.h>
#include <linux/fdtable.h>
#include <linux/kthread.h>
#include <linux/math.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>

#include "apple-scaler-hw.h"
#include "apple-scaler-msr23.h"
#include "apple-scaler-regs.h"

struct asc_csc_case {
	const char *name;
	enum v4l2_ycbcr_encoding enc;
	enum v4l2_quantization quant;
	bool yuv_to_rgb;
	u16 coef[9];
	u32 pre[3];
	u32 post[3];
};

static const struct asc_csc_case asc_csc_cases[] = {
	{ "BT.709 limited to RGB", V4L2_YCBCR_ENC_709, V4L2_QUANTIZATION_LIM_RANGE, true,
	  { 0x12a1, 0x0000, 0x1caf, 0x12a1, 0xfc97, 0xf779, 0x12a1, 0x21cc, 0x0000 },
	  { 0x03eff000, 0x037fe000, 0x037fe000 }, { 0, 0, 0 } },
	{ "BT.601 limited to RGB", V4L2_YCBCR_ENC_601, V4L2_QUANTIZATION_LIM_RANGE, true,
	  { 0x12a1, 0x0000, 0x1989, 0x12a1, 0xf9bb, 0xf2fe, 0x12a1, 0x2047, 0x0000 },
	  { 0x03eff000, 0x037fe000, 0x037fe000 }, { 0, 0, 0 } },
	{ "BT.709 full to RGB", V4L2_YCBCR_ENC_709, V4L2_QUANTIZATION_FULL_RANGE, true,
	  { 0x1000, 0x0000, 0x1932, 0x1000, 0xfd01, 0xf883, 0x1000, 0x1db1, 0x0000 },
	  { 0x00000000, 0x037fe000, 0x037fe000 }, { 0, 0, 0 } },
	{ "BT.2020 limited to RGB", V4L2_YCBCR_ENC_BT2020, V4L2_QUANTIZATION_LIM_RANGE, true,
	  { 0x12a1, 0x0000, 0x1adc, 0x12a1, 0xfd01, 0xf598, 0x12a1, 0x2245, 0x0000 },
	  { 0x03eff000, 0x037fe000, 0x037fe000 }, { 0, 0, 0 } },
	{ "RGB to BT.709 limited", V4L2_YCBCR_ENC_709, V4L2_QUANTIZATION_LIM_RANGE, false,
	  { 0x02ec, 0x09d4, 0x00fe, 0xfe64, 0xfa95, 0x0707, 0x0707, 0xf99e, 0xff5b },
	  { 0, 0, 0 }, { 0x00101000, 0x00802000, 0x00802000 } },
	{ "RGB to BT.601 limited", V4L2_YCBCR_ENC_601, V4L2_QUANTIZATION_LIM_RANGE, false,
	  { 0x041c, 0x0811, 0x0191, 0xfda1, 0xfb58, 0x0707, 0x0707, 0xfa1e, 0xfedb },
	  { 0, 0, 0 }, { 0x00101000, 0x00802000, 0x00802000 } },
};

static void asc_csc_case_desc(const struct asc_csc_case *c, char *desc)
{
	strscpy(desc, c->name, KUNIT_PARAM_DESC_SIZE);
}

KUNIT_ARRAY_PARAM(asc_csc, asc_csc_cases, asc_csc_case_desc);

static void asc_test_csc(struct kunit *test)
{
	const struct asc_csc_case *c = test->param_value;
	struct asc_csc csc;
	int i;

	KUNIT_ASSERT_EQ(test, asc_csc_compute(c->enc, c->quant, c->yuv_to_rgb, &csc), 0);
	for (i = 0; i < 9; i++)
		KUNIT_EXPECT_EQ_MSG(test, (u16)csc.coef[i / 3][i % 3], c->coef[i],
				    "coefficient %d", i);
	for (i = 0; i < 3; i++) {
		KUNIT_EXPECT_EQ_MSG(test, asc_csc_offset_reg(csc.pre[i]), c->pre[i],
				    "pre-offset %d", i);
		KUNIT_EXPECT_EQ_MSG(test, asc_csc_offset_reg(csc.post[i]), c->post[i],
				    "post-offset %d", i);
	}
}

static void asc_test_csc_rejects(struct kunit *test)
{
	struct asc_csc csc;

	KUNIT_EXPECT_EQ(test, asc_csc_compute(V4L2_YCBCR_ENC_SMPTE240M,
					      V4L2_QUANTIZATION_LIM_RANGE, true, &csc),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, asc_csc_compute(V4L2_YCBCR_ENC_BT2020_CONST_LUM,
					      V4L2_QUANTIZATION_LIM_RANGE, true, &csc),
			-EINVAL);
}

/* Every matrix row must reproduce white and black exactly (to rounding). */
static void asc_test_csc_white(struct kunit *test)
{
	static const enum v4l2_ycbcr_encoding encs[] = {
		V4L2_YCBCR_ENC_601, V4L2_YCBCR_ENC_709, V4L2_YCBCR_ENC_BT2020,
	};
	struct asc_csc csc;
	int e, row;

	for (e = 0; e < ARRAY_SIZE(encs); e++) {
		KUNIT_ASSERT_EQ(test, asc_csc_compute(encs[e], V4L2_QUANTIZATION_FULL_RANGE,
						      false, &csc), 0);
		/* RGB -> YCbCr: Y row sums to 1.0, chroma rows to 0. */
		KUNIT_EXPECT_LE(test, abs(csc.coef[0][0] + csc.coef[0][1] + csc.coef[0][2] - 4096), 1);
		for (row = 1; row < 3; row++)
			KUNIT_EXPECT_LE(test, abs(csc.coef[row][0] + csc.coef[row][1] +
						  csc.coef[row][2]), 1);
	}
}

static void asc_test_ratio(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, asc_scale_ratio(1920, 1920), 0x400000);
	KUNIT_EXPECT_EQ(test, asc_scale_ratio(1920, 1280), 0x600000);
	KUNIT_EXPECT_EQ(test, asc_scale_ratio(1280, 1920), 0x2aaaa8);
	KUNIT_EXPECT_EQ(test, asc_scale_ratio(640, 1920), 0x155554);
	KUNIT_EXPECT_EQ(test, asc_scale_ratio(1920, 640), 0xc00000);
	KUNIT_EXPECT_EQ(test, asc_scale_ratio(1, 0), 0);
}

static void asc_test_formats(struct kunit *test)
{
	const struct asc_format *f;
	unsigned int i;

	f = asc_find_format(V4L2_PIX_FMT_NV12M);
	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_EXPECT_EQ(test, f->layout, 0xc);
	KUNIT_EXPECT_EQ(test, f->code, 0x1);
	KUNIT_EXPECT_EQ(test, f->sampling, 0x6);
	KUNIT_EXPECT_EQ(test, f->swizzle, 0x03000102);

	f = asc_find_format(V4L2_PIX_FMT_ARGB32);
	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_EXPECT_EQ(test, f->code, 0x1e);
	KUNIT_EXPECT_EQ(test, f->swizzle, 0x03020100);

	KUNIT_EXPECT_NULL(test, asc_find_format(V4L2_PIX_FMT_YUYV));

	for (i = 0; (f = asc_format_by_index(i)); i++) {
		KUNIT_EXPECT_GE(test, f->planes, 1);
		KUNIT_EXPECT_LE(test, f->planes, 2);
		KUNIT_EXPECT_EQ(test, f->yuv, f->layout != 0x1);
		KUNIT_EXPECT_EQ(test, f->planes == 2, f->yuv);
	}
}


/*
 * Final register state of three jobs as the engine was driven on macOS
 * (1920x1080, same size): NV12 BT.709 limited -> ARGB32, ARGB32 -> NV12
 * BT.709 limited, P010 BT.2020 limited -> ARGB32. The CSC matrix words
 * (0x3814..0x3834) are covered by asc_test_csc.
 */
static const struct asc_reg asc_expect_nv12_709_argb[] = {
	{ 0x00080, 0x00000001 }, { 0x0008c, 0x8000ffff }, { 0x00098, 0xfffffffe },
	{ 0x000e4, 0x00000000 }, { 0x000e8, 0x00000038 }, { 0x00110, 0x00000094 },
	{ 0x00124, 0x00000000 }, { 0x00180, 0x0000000c }, { 0x00184, 0x00000001 },
	{ 0x00188, 0x00000006 }, { 0x0018c, 0x00000000 }, { 0x00190, 0x00000000 },
	{ 0x00198, 0x007f0200 }, { 0x0019c, 0x00000100 }, { 0x001a0, 0x009ea600 },
	{ 0x001a4, 0x00000100 }, { 0x001d8, 0x00000780 }, { 0x001dc, 0x00000780 },
	{ 0x001e8, 0x00000000 }, { 0x001ec, 0x00000000 }, { 0x001f0, 0x00000000 },
	{ 0x001f8, 0x03000102 }, { 0x001fc, 0x00000780 }, { 0x00200, 0x00000438 },
	{ 0x00204, 0x0007d311 }, { 0x00208, 0x0007d311 }, { 0x0020c, 0x0007d311 },
	{ 0x00210, 0x0007d311 }, { 0x00214, 0x00000707 }, { 0x00218, 0x00000707 },
	{ 0x0021c, 0x00000707 }, { 0x00220, 0x00000707 }, { 0x00224, 0x00000020 },
	{ 0x00228, 0x00000020 }, { 0x0022c, 0x00000020 }, { 0x00230, 0x00000020 },
	{ 0x00234, 0x00000780 }, { 0x00238, 0x000003c0 }, { 0x0023c, 0x00000780 },
	{ 0x00244, 0x00000438 }, { 0x00248, 0x0000021c }, { 0x0024c, 0x00000438 },
	{ 0x00254, 0x00000001 }, { 0x00280, 0x00000001 }, { 0x00284, 0x0000801e },
	{ 0x00288, 0x00008000 }, { 0x0028c, 0x00008000 }, { 0x00290, 0x00000000 },
	{ 0x00294, 0x00000100 }, { 0x00298, 0x00000000 }, { 0x0029c, 0x00000000 },
	{ 0x002a0, 0x00000000 }, { 0x002a4, 0x00000000 }, { 0x002c0, 0x00001e00 },
	{ 0x002c4, 0x00000000 }, { 0x002c8, 0x00000000 }, { 0x002cc, 0x00000000 },
	{ 0x002d0, 0x00000000 }, { 0x002d4, 0x00000000 }, { 0x002d8, 0x03020100 },
	{ 0x002dc, 0x00000780 }, { 0x002e0, 0x00000438 }, { 0x002e4, 0x000ac211 },
	{ 0x002e8, 0x000ac211 }, { 0x002ec, 0x000ac211 }, { 0x002f0, 0x0c0ac207 },
	{ 0x002f4, 0x0c0ac207 }, { 0x002f8, 0x0c0ac207 }, { 0x002fc, 0x04000620 },
	{ 0x00300, 0x04000620 }, { 0x00304, 0x04000620 }, { 0x00308, 0x00000780 },
	{ 0x0030c, 0x00000780 }, { 0x00310, 0x00000780 }, { 0x00314, 0x00000438 },
	{ 0x00318, 0x00000438 }, { 0x0031c, 0x00000438 }, { 0x00380, 0x00000000 },
	{ 0x00480, 0x00000000 }, { 0x00800, 0x0000000d }, { 0x00804, 0x00000000 },
	{ 0x00808, 0x00000800 }, { 0x0080c, 0x00000800 }, { 0x00810, 0x00000000 },
	{ 0x00814, 0x00000000 }, { 0x00818, 0x00000800 }, { 0x0081c, 0x00000800 },
	{ 0x00820, 0x00000000 }, { 0x00824, 0x0000000c }, { 0x00900, 0x00000000 },
	{ 0x00a00, 0x00000000 }, { 0x01000, 0x00000002 }, { 0x01004, 0x00000000 },
	{ 0x01008, 0x00000000 }, { 0x0100c, 0x00400000 }, { 0x01010, 0x00400000 },
	{ 0x01014, 0x00400000 }, { 0x01018, 0x00400000 }, { 0x0101c, 0x00000000 },
	{ 0x01020, 0x00400000 }, { 0x01024, 0x00400000 }, { 0x02000, 0x00000002 },
	{ 0x02004, 0x00000000 }, { 0x02008, 0x00000000 }, { 0x0200c, 0x00400000 },
	{ 0x02010, 0x00400000 }, { 0x02014, 0x00400000 }, { 0x02018, 0x00400000 },
	{ 0x0201c, 0x00000000 }, { 0x02020, 0x00400000 }, { 0x02024, 0x00400000 },
	{ 0x03000, 0x00000000 }, { 0x03800, 0x000e0003 }, { 0x03804, 0x0000000c },
	{ 0x03808, 0x03eff000 }, { 0x0380c, 0x037fe000 }, { 0x03810, 0x037fe000 },
	{ 0x03838, 0x00000000 }, { 0x0383c, 0x00000000 }, { 0x03840, 0x00000000 },
	{ 0x07418, 0xffffffff }, { 0x0a98c, 0x80000001 }, { 0x0a990, 0x80000001 },
	{ 0x0a994, 0x80000001 }, { 0x0a998, 0x7fffffff }, { 0x0a99c, 0x7fffffff },
	{ 0x0a9a0, 0x7fffffff }, { 0x0a9a4, 0x80000001 }, { 0x0a9a8, 0x80000001 },
	{ 0x0a9ac, 0x80000001 }, { 0x0a9b0, 0x7fffffff }, { 0x0a9b4, 0x7fffffff },
	{ 0x0a9b8, 0x7fffffff }, { 0x13800, 0x00000000 }, { 0x13804, 0x00000000 },
	{ 0x13808, 0x00000000 }, { 0x1380c, 0x00000000 }, { 0x13810, 0x00000008 },
	{ 0x13814, 0x00000028 }, { 0x13818, 0x00000028 }, { 0x1381c, 0x00000020 },
	{ 0x13c00, 0x00000001 }, { 0x13c04, 0x00000000 }, { 0x13c10, 0x00000008 },
	{ 0x13c14, 0x00000008 }, { 0x13c18, 0x00000008 }, { 0x13c1c, 0x00000008 },
	{ 0x16000, 0x00000000 }, { 0x16004, 0x244024c0 }, { 0x16080, 0x00000000 },
	{ 0x16084, 0x0b710367 }, { 0x16088, 0x00000128 }, { 0x16504, 0x02000500 },
	{ 0x16508, 0x00003200 }, { 0x1651c, 0x00851400 }, { 0x16534, 0x00000008 },
	{ 0x16568, 0x00250500 }, { 0x16588, 0x00496513 }, { 0x16600, 0x00000015 },
	{ 0x16800, 0x00000000 }, { 0x25080, 0x00000000 }, { 0x2e300, 0x03804038 },
	{ 0x2e304, 0xa0a0a0a0 }, { 0x2e308, 0x02550000 }, { 0x2e30c, 0x02550255 },
	{ 0x2e310, 0x00000000 }, { 0x2e314, 0x00100008 }, { 0x2e318, 0x02550000 },
};

static const struct asc_reg asc_expect_argb_nv12_709[] = {
	{ 0x00080, 0x00000001 }, { 0x0008c, 0x0000ffff }, { 0x00098, 0xfffffffe },
	{ 0x000e4, 0x00000000 }, { 0x000e8, 0x00000038 }, { 0x00110, 0x000000b4 },
	{ 0x00124, 0x00000000 }, { 0x00180, 0x00000001 }, { 0x00184, 0x0000001e },
	{ 0x00188, 0x00000000 }, { 0x0018c, 0x00000000 }, { 0x00190, 0x00000000 },
	{ 0x00198, 0x00300000 }, { 0x0019c, 0x00000100 }, { 0x001a0, 0x00000000 },
	{ 0x001a4, 0x00000000 }, { 0x001a8, 0x00000000 }, { 0x001ac, 0x00000000 },
	{ 0x001d8, 0x00001e00 }, { 0x001dc, 0x00000000 }, { 0x001e0, 0x00000000 },
	{ 0x001e8, 0x00000000 }, { 0x001ec, 0x00000000 }, { 0x001f0, 0x00000000 },
	{ 0x001f8, 0x03020100 }, { 0x001fc, 0x00000780 }, { 0x00200, 0x00000438 },
	{ 0x00204, 0x0007d311 }, { 0x00208, 0x0007d311 }, { 0x0020c, 0x0007d311 },
	{ 0x00210, 0x0007d311 }, { 0x00214, 0x00000707 }, { 0x00218, 0x00000707 },
	{ 0x0021c, 0x00000707 }, { 0x00220, 0x00000707 }, { 0x00224, 0x00000020 },
	{ 0x00228, 0x00000020 }, { 0x0022c, 0x00000020 }, { 0x00230, 0x00000020 },
	{ 0x00234, 0x00000780 }, { 0x00238, 0x00000780 }, { 0x0023c, 0x00000780 },
	{ 0x00244, 0x00000438 }, { 0x00248, 0x00000438 }, { 0x0024c, 0x00000438 },
	{ 0x00254, 0x00000001 }, { 0x00280, 0x0000000c }, { 0x00284, 0x00008001 },
	{ 0x00288, 0x00008006 }, { 0x0028c, 0x00008000 }, { 0x00290, 0x00000200 },
	{ 0x00294, 0x00000100 }, { 0x00298, 0x001fa600 }, { 0x0029c, 0x00000100 },
	{ 0x002c0, 0x00000780 }, { 0x002c4, 0x00000780 }, { 0x002cc, 0x00000000 },
	{ 0x002d0, 0x00000000 }, { 0x002d4, 0x00000000 }, { 0x002d8, 0x03000102 },
	{ 0x002dc, 0x00000780 }, { 0x002e0, 0x00000438 }, { 0x002e4, 0x000ac211 },
	{ 0x002e8, 0x000ac211 }, { 0x002ec, 0x000ac211 }, { 0x002f0, 0x0c0ac207 },
	{ 0x002f4, 0x0c0ac207 }, { 0x002f8, 0x0c0ac207 }, { 0x002fc, 0x04000620 },
	{ 0x00300, 0x04000620 }, { 0x00304, 0x04000620 }, { 0x00308, 0x00000780 },
	{ 0x0030c, 0x000003c0 }, { 0x00310, 0x00000780 }, { 0x00314, 0x00000438 },
	{ 0x00318, 0x0000021c }, { 0x0031c, 0x00000438 }, { 0x00380, 0x00000000 },
	{ 0x00480, 0x00000000 }, { 0x00800, 0x0000000c }, { 0x00824, 0x0000000c },
	{ 0x00900, 0x00010103 }, { 0x00a00, 0x00000000 }, { 0x01000, 0x00000000 },
	{ 0x01004, 0x00000000 }, { 0x01008, 0x00000000 }, { 0x0100c, 0x00400000 },
	{ 0x01010, 0x00400000 }, { 0x01014, 0x00400000 }, { 0x01018, 0x00400000 },
	{ 0x0101c, 0x00000000 }, { 0x01020, 0x00400000 }, { 0x01024, 0x00400000 },
	{ 0x02000, 0x00000000 }, { 0x02004, 0x00000000 }, { 0x02008, 0x00000000 },
	{ 0x0200c, 0x00400000 }, { 0x02010, 0x00400000 }, { 0x02014, 0x00400000 },
	{ 0x02018, 0x00400000 }, { 0x0201c, 0x00000000 }, { 0x02020, 0x00400000 },
	{ 0x02024, 0x00400000 }, { 0x03000, 0x00000000 }, { 0x03800, 0x000e0003 },
	{ 0x03804, 0x0000000c }, { 0x03808, 0x00000000 }, { 0x0380c, 0x00000000 },
	{ 0x03810, 0x00000000 }, { 0x03838, 0x00101000 }, { 0x0383c, 0x00802000 },
	{ 0x03840, 0x00802000 }, { 0x07418, 0xffffffff }, { 0x0a98c, 0x80000001 },
	{ 0x0a990, 0x80000001 }, { 0x0a994, 0x80000001 }, { 0x0a998, 0x7fffffff },
	{ 0x0a99c, 0x7fffffff }, { 0x0a9a0, 0x7fffffff }, { 0x0a9a4, 0x80000001 },
	{ 0x0a9a8, 0x80000001 }, { 0x0a9ac, 0x80000001 }, { 0x0a9b0, 0x7fffffff },
	{ 0x0a9b4, 0x7fffffff }, { 0x0a9b8, 0x7fffffff }, { 0x13800, 0x00000000 },
	{ 0x13804, 0x00000000 }, { 0x13808, 0x00000000 }, { 0x1380c, 0x00000000 },
	{ 0x13810, 0x00000008 }, { 0x13814, 0x00000008 }, { 0x13818, 0x00000008 },
	{ 0x1381c, 0x00000008 }, { 0x13c00, 0x00000001 }, { 0x13c04, 0x00000000 },
	{ 0x13c10, 0x00000008 }, { 0x13c14, 0x00000028 }, { 0x13c18, 0x00000028 },
	{ 0x13c1c, 0x00000020 }, { 0x16000, 0x00000000 }, { 0x16004, 0x244024c0 },
	{ 0x16080, 0x00000000 }, { 0x16084, 0x0b710367 }, { 0x16088, 0x00000128 },
	{ 0x16504, 0x02000500 }, { 0x16508, 0x00003200 }, { 0x1651c, 0x00851400 },
	{ 0x16534, 0x00000008 }, { 0x16568, 0x00250500 }, { 0x16588, 0x00496513 },
	{ 0x16600, 0x00000015 }, { 0x16800, 0x00000000 }, { 0x25080, 0x00000000 },
	{ 0x2e300, 0x03804038 }, { 0x2e304, 0xa0a0a0a0 }, { 0x2e308, 0x02550000 },
	{ 0x2e30c, 0x02550255 }, { 0x2e310, 0x00000000 }, { 0x2e314, 0x00100008 },
	{ 0x2e318, 0x02550000 },
};

static const struct asc_reg asc_expect_p010_2020_argb[] = {
	{ 0x00080, 0x00000001 }, { 0x0008c, 0x8000ffff }, { 0x00098, 0xfffffffe },
	{ 0x000e4, 0x00000000 }, { 0x000e8, 0x00000038 }, { 0x00110, 0x000000bc },
	{ 0x00124, 0x00000000 }, { 0x00180, 0x0000000c }, { 0x00184, 0x00000002 },
	{ 0x00188, 0x00000012 }, { 0x0018c, 0x00000000 }, { 0x00190, 0x00000000 },
	{ 0x00198, 0x007f0200 }, { 0x0019c, 0x00000100 }, { 0x001a0, 0x00be4a00 },
	{ 0x001a4, 0x00000100 }, { 0x001d8, 0x00000f00 }, { 0x001dc, 0x00000f00 },
	{ 0x001e8, 0x00000000 }, { 0x001ec, 0x00000000 }, { 0x001f0, 0x00000000 },
	{ 0x001f8, 0x03000102 }, { 0x001fc, 0x00000780 }, { 0x00200, 0x00000438 },
	{ 0x00204, 0x0007d311 }, { 0x00208, 0x0007d311 }, { 0x0020c, 0x0007d311 },
	{ 0x00210, 0x0007d311 }, { 0x00214, 0x00000707 }, { 0x00218, 0x00000707 },
	{ 0x0021c, 0x00000707 }, { 0x00220, 0x00000707 }, { 0x00224, 0x00000020 },
	{ 0x00228, 0x00000020 }, { 0x0022c, 0x00000020 }, { 0x00230, 0x00000020 },
	{ 0x00234, 0x00000780 }, { 0x00238, 0x000003c0 }, { 0x0023c, 0x00000780 },
	{ 0x00244, 0x00000438 }, { 0x00248, 0x0000021c }, { 0x0024c, 0x00000438 },
	{ 0x00254, 0x00000001 }, { 0x00280, 0x00000001 }, { 0x00284, 0x0000801e },
	{ 0x00288, 0x00008000 }, { 0x0028c, 0x00008000 }, { 0x00290, 0x00000000 },
	{ 0x00294, 0x00000100 }, { 0x00298, 0x00000000 }, { 0x0029c, 0x00000000 },
	{ 0x002a0, 0x00000000 }, { 0x002a4, 0x00000000 }, { 0x002c0, 0x00001e00 },
	{ 0x002c4, 0x00000000 }, { 0x002c8, 0x00000000 }, { 0x002cc, 0x00000000 },
	{ 0x002d0, 0x00000000 }, { 0x002d4, 0x00000000 }, { 0x002d8, 0x03020100 },
	{ 0x002dc, 0x00000780 }, { 0x002e0, 0x00000438 }, { 0x002e4, 0x000ac211 },
	{ 0x002e8, 0x000ac211 }, { 0x002ec, 0x000ac211 }, { 0x002f0, 0x0c0ac207 },
	{ 0x002f4, 0x0c0ac207 }, { 0x002f8, 0x0c0ac207 }, { 0x002fc, 0x04000620 },
	{ 0x00300, 0x04000620 }, { 0x00304, 0x04000620 }, { 0x00308, 0x00000780 },
	{ 0x0030c, 0x00000780 }, { 0x00310, 0x00000780 }, { 0x00314, 0x00000438 },
	{ 0x00318, 0x00000438 }, { 0x0031c, 0x00000438 }, { 0x00380, 0x00000000 },
	{ 0x00480, 0x00000000 }, { 0x00800, 0x0000000d }, { 0x00804, 0x00000000 },
	{ 0x00808, 0x00000800 }, { 0x0080c, 0x00000800 }, { 0x00810, 0x00000000 },
	{ 0x00814, 0x00000000 }, { 0x00818, 0x00000800 }, { 0x0081c, 0x00000800 },
	{ 0x00820, 0x00000000 }, { 0x00824, 0x0000000c }, { 0x00900, 0x00000000 },
	{ 0x00a00, 0x02020200 }, { 0x00a80, 0x00000000 }, { 0x00a84, 0x00000002 },
	{ 0x00a88, 0x00000000 }, { 0x00a8c, 0x00000002 }, { 0x00a90, 0x00000003 },
	{ 0x00a94, 0x00000001 }, { 0x00a98, 0x00000003 }, { 0x00a9c, 0x00000001 },
	{ 0x00aa0, 0x00000000 }, { 0x00aa4, 0x00000002 }, { 0x00aa8, 0x00000000 },
	{ 0x00aac, 0x00000002 }, { 0x00ab0, 0x00000003 }, { 0x00ab4, 0x00000001 },
	{ 0x00ab8, 0x00000003 }, { 0x00abc, 0x00000001 }, { 0x01000, 0x00000002 },
	{ 0x01004, 0x00000000 }, { 0x01008, 0x00000000 }, { 0x0100c, 0x00400000 },
	{ 0x01010, 0x00400000 }, { 0x01014, 0x00400000 }, { 0x01018, 0x00400000 },
	{ 0x0101c, 0x00000000 }, { 0x01020, 0x00400000 }, { 0x01024, 0x00400000 },
	{ 0x02000, 0x00000002 }, { 0x02004, 0x00000000 }, { 0x02008, 0x00000000 },
	{ 0x0200c, 0x00400000 }, { 0x02010, 0x00400000 }, { 0x02014, 0x00400000 },
	{ 0x02018, 0x00400000 }, { 0x0201c, 0x00000000 }, { 0x02020, 0x00400000 },
	{ 0x02024, 0x00400000 }, { 0x03000, 0x00000000 }, { 0x03800, 0x000e0003 },
	{ 0x03804, 0x0000000c }, { 0x03808, 0x03eff000 }, { 0x0380c, 0x037fe000 },
	{ 0x03810, 0x037fe000 }, { 0x03838, 0x00000000 }, { 0x0383c, 0x00000000 },
	{ 0x03840, 0x00000000 }, { 0x07418, 0xffffffff }, { 0x0a98c, 0x80000001 },
	{ 0x0a990, 0x80000001 }, { 0x0a994, 0x80000001 }, { 0x0a998, 0x7fffffff },
	{ 0x0a99c, 0x7fffffff }, { 0x0a9a0, 0x7fffffff }, { 0x0a9a4, 0x80000001 },
	{ 0x0a9a8, 0x80000001 }, { 0x0a9ac, 0x80000001 }, { 0x0a9b0, 0x7fffffff },
	{ 0x0a9b4, 0x7fffffff }, { 0x0a9b8, 0x7fffffff }, { 0x13800, 0x00000000 },
	{ 0x13804, 0x00000000 }, { 0x13808, 0x00000000 }, { 0x1380c, 0x00000000 },
	{ 0x13810, 0x0000000a }, { 0x13814, 0x0000002a }, { 0x13818, 0x0000002a },
	{ 0x1381c, 0x00000020 }, { 0x13c00, 0x00000001 }, { 0x13c04, 0x00000000 },
	{ 0x13c10, 0x00000008 }, { 0x13c14, 0x00000008 }, { 0x13c18, 0x00000008 },
	{ 0x13c1c, 0x00000008 }, { 0x16000, 0x00000000 }, { 0x16004, 0x244024c0 },
	{ 0x16080, 0x00000000 }, { 0x16084, 0x0b710367 }, { 0x16088, 0x00000128 },
	{ 0x16504, 0x02000500 }, { 0x16508, 0x00003200 }, { 0x1651c, 0x00851400 },
	{ 0x16534, 0x00000008 }, { 0x16568, 0x00250500 }, { 0x16588, 0x00496513 },
	{ 0x16600, 0x00000015 }, { 0x16800, 0x00000000 }, { 0x25080, 0x00000000 },
	{ 0x2e300, 0x03804038 }, { 0x2e304, 0xa0a0a0a0 }, { 0x2e308, 0x02550000 },
	{ 0x2e30c, 0x02550255 }, { 0x2e310, 0x00000000 }, { 0x2e314, 0x00100008 },
	{ 0x2e318, 0x02550000 },
};


struct asc_job_case {
	const char *name;
	u32 src, dst;
	enum v4l2_ycbcr_encoding enc;
	const struct asc_reg *expect;
	unsigned int n;
};

#define ASC_JOB_CASE(_n, _s, _d, _e, _x) \
	{ _n, _s, _d, _e, _x, ARRAY_SIZE(_x) }

static const struct asc_job_case asc_job_cases[] = {
	ASC_JOB_CASE("NV12 BT.709 to ARGB32", V4L2_PIX_FMT_NV12M, V4L2_PIX_FMT_ARGB32,
		     V4L2_YCBCR_ENC_709, asc_expect_nv12_709_argb),
	ASC_JOB_CASE("ARGB32 to NV12 BT.709", V4L2_PIX_FMT_ARGB32, V4L2_PIX_FMT_NV12M,
		     V4L2_YCBCR_ENC_709, asc_expect_argb_nv12_709),
	ASC_JOB_CASE("P010 BT.2020 to ARGB32", V4L2_PIX_FMT_P010, V4L2_PIX_FMT_ARGB32,
		     V4L2_YCBCR_ENC_BT2020, asc_expect_p010_2020_argb),
};

static void asc_job_case_desc(const struct asc_job_case *c, char *desc)
{
	strscpy(desc, c->name, KUNIT_PARAM_DESC_SIZE);
}

KUNIT_ARRAY_PARAM(asc_job, asc_job_cases, asc_job_case_desc);

static u32 asc_expect_get(const struct asc_job_case *c, u32 off)
{
	unsigned int i;

	for (i = 0; i < c->n; i++)
		if (c->expect[i].off == off)
			return c->expect[i].val;
	return 0;
}

static void asc_image_from_expect(const struct asc_job_case *c, struct asc_image *img,
				  u32 fourcc, u32 plane, u32 stride)
{
	unsigned int i;

	img->fmt = asc_find_format(fourcc);
	img->width = 1920;
	img->height = 1080;
	for (i = 0; i < ASC_MAX_PLANES; i++) {
		img->dva[i] = asc_expect_get(c, plane + 8 * i) |
			      (u64)asc_expect_get(c, plane + 8 * i + 4) << 32;
		img->stride[i] = asc_expect_get(c, stride + 4 * i);
	}
}

static bool asc_is_matrix(u32 off)
{
	return off >= ASC_CSC_COEF(0, 0) && off <= ASC_CSC_COEF(2, 2);
}

static void asc_test_job(struct kunit *test)
{
	const struct asc_job_case *c = test->param_value;
	struct asc_reg *w;
	struct asc_csc csc;
	struct asc_job job = {};
	unsigned int i, j;
	int n;

	w = kunit_kcalloc(test, ASC_JOB_MAX_WRITES, sizeof(*w), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, w);

	asc_image_from_expect(c, &job.src, c->src, 0x198, 0x1d8);
	asc_image_from_expect(c, &job.dst, c->dst, 0x290, 0x2c0);
	KUNIT_ASSERT_NOT_NULL(test, job.src.fmt);
	KUNIT_ASSERT_NOT_NULL(test, job.dst.fmt);
	KUNIT_ASSERT_EQ(test, asc_csc_compute(c->enc, V4L2_QUANTIZATION_LIM_RANGE,
					      job.src.fmt->yuv, &csc), 0);
	job.csc = &csc;
	job.transform_id = asc_expect_get(c, ASC_TRANSFORM_ID);
	job.msr20 = true;	/* traced on the J616s (MSR21) */

	n = asc_job_build(&job, w, ASC_JOB_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);

	/* START last, the pre-start tag right before it. */
	KUNIT_EXPECT_EQ(test, w[n - 1].off, ASC_START);
	KUNIT_EXPECT_EQ(test, w[n - 1].val, 1);
	KUNIT_EXPECT_EQ(test, w[n - 2].off, ASC_PRE_START);

	/* Every register macOS set ends with the same value... */
	for (i = 0; i < c->n; i++) {
		u32 val = 0;
		bool found = false;

		for (j = 0; j < n; j++)
			if (w[j].off == c->expect[i].off) {
				val = w[j].val;
				found = true;
			}
		KUNIT_EXPECT_TRUE_MSG(test, found, "%#x not written", c->expect[i].off);
		KUNIT_EXPECT_EQ_MSG(test, val, c->expect[i].val, "register %#x",
				    c->expect[i].off);
	}
	/* ...and nothing else is written. */
	for (j = 0; j < n; j++) {
		bool known = asc_is_matrix(w[j].off);

		for (i = 0; i < c->n && !known; i++)
			known = c->expect[i].off == w[j].off;
		KUNIT_EXPECT_TRUE_MSG(test, known, "unexpected write %#x", w[j].off);
	}
}

/* Final register values of one macOS job on the MacBook Neo (addresses and tag left out) */
static const struct asc_reg t_l8v0_from_nv12[] = {
	{ 0x00080, 0x00000001 }, { 0x0008c, 0x0000ffff }, { 0x00098, 0xfffffffe },
	{ 0x000e4, 0x00000000 }, { 0x000e8, 0x00000038 }, { 0x00124, 0x00000000 },
	{ 0x00180, 0x0000000c }, { 0x00184, 0x00000001 }, { 0x00188, 0x00000006 },
	{ 0x0018c, 0x00000000 }, { 0x00190, 0x00000000 }, { 0x001d8, 0x00000780 },
	{ 0x001dc, 0x00000780 }, { 0x001e8, 0x00000000 }, { 0x001ec, 0x00000000 },
	{ 0x001f0, 0x00000000 }, { 0x001f8, 0x03000102 }, { 0x001fc, 0x00000780 },
	{ 0x00200, 0x00000438 }, { 0x00234, 0x00000780 }, { 0x00238, 0x000003c0 },
	{ 0x0023c, 0x00000780 }, { 0x00244, 0x00000438 }, { 0x00248, 0x0000021c },
	{ 0x0024c, 0x00000438 }, { 0x00280, 0x0000000c }, { 0x00284, 0x00008078 },
	{ 0x00288, 0x00008046 }, { 0x0028c, 0x00008040 }, { 0x002c0, 0x0000f000 },
	{ 0x002c4, 0x00007800 }, { 0x002cc, 0x00000000 }, { 0x002d0, 0x00000000 },
	{ 0x002d4, 0x00000000 }, { 0x002d8, 0x03000102 }, { 0x002dc, 0x00000780 },
	{ 0x002e0, 0x00000438 }, { 0x00308, 0x00000780 }, { 0x0030c, 0x000003c0 },
	{ 0x00310, 0x00000780 }, { 0x00314, 0x00000438 }, { 0x00318, 0x0000021c },
	{ 0x0031c, 0x00000438 }, { 0x00380, 0x00000000 }, { 0x00480, 0x00000000 },
	{ 0x00800, 0x0000000c }, { 0x00804, 0x00000000 }, { 0x00808, 0x00000800 },
	{ 0x0080c, 0x00000800 }, { 0x00810, 0x00000000 }, { 0x00814, 0x00000000 },
	{ 0x00818, 0x00000800 }, { 0x0081c, 0x00000800 }, { 0x00820, 0x00000000 },
	{ 0x00824, 0x0000000c }, { 0x00900, 0x00000000 }, { 0x00a00, 0x00000000 },
	{ 0x01000, 0x00000002 }, { 0x01004, 0x00000000 }, { 0x01008, 0x00000000 },
	{ 0x0100c, 0x00400000 }, { 0x01010, 0x00400000 }, { 0x01014, 0x00400000 },
	{ 0x01018, 0x00400000 }, { 0x0101c, 0x00000000 }, { 0x01020, 0x00400000 },
	{ 0x01024, 0x00400000 }, { 0x02000, 0x00000002 }, { 0x02004, 0x00000000 },
	{ 0x02008, 0x00000000 }, { 0x0200c, 0x00400000 }, { 0x02010, 0x00400000 },
	{ 0x02014, 0x00400000 }, { 0x02018, 0x00400000 }, { 0x0201c, 0x00000000 },
	{ 0x02020, 0x00400000 }, { 0x02024, 0x00400000 }, { 0x03000, 0x00000000 },
	{ 0x03800, 0x000e0000 }, { 0x07418, 0xffffffff }, { 0x13800, 0x00000000 },
	{ 0x13804, 0x00000000 }, { 0x13808, 0x00000000 }, { 0x1380c, 0x00000000 },
	{ 0x13810, 0x00000008 }, { 0x13814, 0x00000028 }, { 0x13818, 0x00000028 },
	{ 0x1381c, 0x00000020 }, { 0x13c00, 0x00000001 }, { 0x13c04, 0x00000000 },
	{ 0x13c10, 0x00000008 }, { 0x13c14, 0x00000028 }, { 0x13c18, 0x00000028 },
	{ 0x13c1c, 0x00000020 }, { 0x16000, 0x00000000 }, { 0x16080, 0x00000000 },
	{ 0x16084, 0x0b710367 }, { 0x16088, 0x00000128 }, { 0x16504, 0x02000500 },
	{ 0x16508, 0x00003200 }, { 0x1651c, 0x00851400 }, { 0x16534, 0x00000008 },
	{ 0x16568, 0x00250500 }, { 0x16588, 0x00496513 }, { 0x16600, 0x00000015 },
	{ 0x16800, 0x00000000 }, { 0x25080, 0x00000000 }, { 0x2e300, 0x03804038 },
	{ 0x2e304, 0xa0a0a0a0 }, { 0x2e308, 0x02550000 }, { 0x2e30c, 0x02550255 },
	{ 0x2e310, 0x00000000 }, { 0x2e314, 0x00100008 }, { 0x2e318, 0x02550000 },
};

/* Final register values of one macOS job on the MacBook Neo (addresses and tag left out) */
static const struct asc_reg t_l8v0_to_nv12[] = {
	{ 0x00080, 0x00000001 }, { 0x0008c, 0x0000ffff }, { 0x00098, 0xfffffffe },
	{ 0x000e4, 0x00000000 }, { 0x000e8, 0x00000038 }, { 0x00124, 0x00000000 },
	{ 0x00180, 0x0000000c }, { 0x00184, 0x00000078 }, { 0x00188, 0x00000046 },
	{ 0x0018c, 0x00000040 }, { 0x00190, 0x00000040 }, { 0x001d8, 0x0000f000 },
	{ 0x001dc, 0x00007800 }, { 0x001e8, 0x00000000 }, { 0x001ec, 0x00000000 },
	{ 0x001f0, 0x00000000 }, { 0x001f8, 0x03000102 }, { 0x001fc, 0x00000780 },
	{ 0x00200, 0x00000438 }, { 0x00234, 0x00000780 }, { 0x00238, 0x000003c0 },
	{ 0x0023c, 0x00000780 }, { 0x00244, 0x00000438 }, { 0x00248, 0x0000021c },
	{ 0x0024c, 0x00000438 }, { 0x00280, 0x0000000c }, { 0x00284, 0x00008001 },
	{ 0x00288, 0x00008006 }, { 0x0028c, 0x00008000 }, { 0x002c0, 0x00000780 },
	{ 0x002c4, 0x00000780 }, { 0x002cc, 0x00000000 }, { 0x002d0, 0x00000000 },
	{ 0x002d4, 0x00000000 }, { 0x002d8, 0x03000102 }, { 0x002dc, 0x00000780 },
	{ 0x002e0, 0x00000438 }, { 0x00308, 0x00000780 }, { 0x0030c, 0x000003c0 },
	{ 0x00310, 0x00000780 }, { 0x00314, 0x00000438 }, { 0x00318, 0x0000021c },
	{ 0x0031c, 0x00000438 }, { 0x00380, 0x00000000 }, { 0x00480, 0x00000000 },
	{ 0x00800, 0x0000000c }, { 0x00804, 0x00000000 }, { 0x00808, 0x00000800 },
	{ 0x0080c, 0x00000800 }, { 0x00810, 0x00000000 }, { 0x00814, 0x00000000 },
	{ 0x00818, 0x00000800 }, { 0x0081c, 0x00000800 }, { 0x00820, 0x00000000 },
	{ 0x00824, 0x0000000c }, { 0x00900, 0x00000000 }, { 0x00a00, 0x00000000 },
	{ 0x01000, 0x00000002 }, { 0x01004, 0x00000000 }, { 0x01008, 0x00000000 },
	{ 0x0100c, 0x00400000 }, { 0x01010, 0x00400000 }, { 0x01014, 0x00400000 },
	{ 0x01018, 0x00400000 }, { 0x0101c, 0x00000000 }, { 0x01020, 0x00400000 },
	{ 0x01024, 0x00400000 }, { 0x02000, 0x00000002 }, { 0x02004, 0x00000000 },
	{ 0x02008, 0x00000000 }, { 0x0200c, 0x00400000 }, { 0x02010, 0x00400000 },
	{ 0x02014, 0x00400000 }, { 0x02018, 0x00400000 }, { 0x0201c, 0x00000000 },
	{ 0x02020, 0x00400000 }, { 0x02024, 0x00400000 }, { 0x03000, 0x00000000 },
	{ 0x03800, 0x000e0000 }, { 0x07418, 0xffffffff }, { 0x13800, 0x00000000 },
	{ 0x13804, 0x00000000 }, { 0x13808, 0x00000000 }, { 0x1380c, 0x00000000 },
	{ 0x13810, 0x00000008 }, { 0x13814, 0x00000028 }, { 0x13818, 0x00000028 },
	{ 0x1381c, 0x00000020 }, { 0x13c00, 0x00000001 }, { 0x13c04, 0x00000000 },
	{ 0x13c10, 0x00000008 }, { 0x13c14, 0x00000028 }, { 0x13c18, 0x00000028 },
	{ 0x13c1c, 0x00000020 }, { 0x16000, 0x00000000 }, { 0x16080, 0x00000000 },
	{ 0x16084, 0x0b710367 }, { 0x16088, 0x00000128 }, { 0x16504, 0x02000500 },
	{ 0x16508, 0x00003200 }, { 0x1651c, 0x00851400 }, { 0x16534, 0x00000008 },
	{ 0x16568, 0x00250500 }, { 0x16588, 0x00496513 }, { 0x16600, 0x00000015 },
	{ 0x16800, 0x00000000 }, { 0x25080, 0x00000000 }, { 0x2e300, 0x03804038 },
	{ 0x2e304, 0xa0a0a0a0 }, { 0x2e308, 0x02550000 }, { 0x2e30c, 0x02550255 },
	{ 0x2e310, 0x00000000 }, { 0x2e314, 0x00100008 }, { 0x2e318, 0x02550000 },
};

/* Layout of a 1080p lossless picture: the AVE temporal filter's surface. */
static void asc_test_lossless_geom(struct kunit *test)
{
	struct asc_lossless_geom g;

	asc_lossless_geom(1920, 1080, &g);
	KUNIT_EXPECT_EQ(test, g.tiles_x, 60);
	KUNIT_EXPECT_EQ(test, g.y_pitch, 0xf000);
	KUNIT_EXPECT_EQ(test, g.y_meta, 0x1fe000);
	KUNIT_EXPECT_EQ(test, g.c, 0x21e000);
	KUNIT_EXPECT_EQ(test, g.c_pitch, 0x7800);
	KUNIT_EXPECT_EQ(test, g.c_meta, 0x31d000);
	KUNIT_EXPECT_EQ(test, g.bytes, 0x325000);
}

static u32 t_final(const struct asc_reg *w, int n, u32 off, bool *found)
{
	u32 val = 0;

	*found = false;
	for (int j = 0; j < n; j++)
		if (w[j].off == off) {
			val = w[j].val;
			*found = true;
		}
	return val;
}

/*
 * NV12 <-> lossless at 1080p on the MacBook Neo (MSR22): every register macOS
 * set ends with the same value, and the four planes of the lossless side
 * sit at the picture's region offsets.
 */
static void asc_test_job_lossless(struct kunit *test)
{
	const struct {
		const struct asc_reg *expect;
		unsigned int n;
		bool to_lossless;
	} cases[] = {
		{ t_l8v0_from_nv12, ARRAY_SIZE(t_l8v0_from_nv12), true },
		{ t_l8v0_to_nv12, ARRAY_SIZE(t_l8v0_to_nv12), false },
	};
	const u64 lin = 0x10000000000ULL, cmp = 0x10001000000ULL;
	struct asc_lossless_geom g;
	struct asc_reg *w;

	w = kunit_kcalloc(test, ASC_JOB_MAX_WRITES, sizeof(*w), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, w);
	asc_lossless_geom(1920, 1080, &g);

	for (unsigned int c = 0; c < ARRAY_SIZE(cases); c++) {
		struct asc_image nv12 = {
			.fmt = asc_find_format(V4L2_PIX_FMT_NV12),
			.width = 1920, .height = 1080,
			.dva = { lin, lin + 1920 * 1080 }, .stride = { 1920, 1920 },
		};
		struct asc_image l8 = {
			.fmt = asc_find_format(V4L2_PIX_FMT_APPLE_L8V0),
			.width = 1920, .height = 1080,
			.dva = { cmp, cmp + g.c }, .meta = { cmp + g.y_meta, cmp + g.c_meta },
			.stride = { g.y_pitch, g.c_pitch },
		};
		struct asc_job job = {
			.src = cases[c].to_lossless ? nv12 : l8,
			.dst = cases[c].to_lossless ? l8 : nv12,
			.msr20 = true,
		};
		u32 m = cases[c].to_lossless ? 0x2a8 : 0x1b8;
		u32 p = cases[c].to_lossless ? 0x290 : 0x198;
		bool found;
		int n;

		KUNIT_ASSERT_NOT_NULL(test, l8.fmt);
		n = asc_job_build(&job, w, ASC_JOB_MAX_WRITES);
		KUNIT_ASSERT_GT(test, n, 0);
		for (unsigned int i = 0; i < cases[c].n; i++) {
			u32 val = t_final(w, n, cases[c].expect[i].off, &found);

			KUNIT_EXPECT_TRUE_MSG(test, found, "case %u: %#x not written",
					      c, cases[c].expect[i].off);
			KUNIT_EXPECT_EQ_MSG(test, val, cases[c].expect[i].val,
					    "case %u: register %#x", c,
					    cases[c].expect[i].off);
		}
		KUNIT_EXPECT_EQ(test, t_final(w, n, p, &found), lower_32_bits(cmp));
		KUNIT_EXPECT_EQ(test, t_final(w, n, p + 8, &found), lower_32_bits(cmp + g.c));
		KUNIT_EXPECT_EQ(test, t_final(w, n, m, &found), lower_32_bits(cmp + g.y_meta));
		KUNIT_EXPECT_EQ(test, t_final(w, n, m + 8, &found), lower_32_bits(cmp + g.c_meta));
		KUNIT_EXPECT_EQ(test, t_final(w, n, m + 4, &found), upper_32_bits(cmp));
	}
}

static void asc_test_job_rejects(struct kunit *test)
{
	struct asc_reg *w = kunit_kcalloc(test, ASC_JOB_MAX_WRITES, sizeof(*w), GFP_KERNEL);
	struct asc_lossless_geom g;
	struct asc_csc csc;
	struct asc_job job = {
		.src = { .fmt = asc_find_format(V4L2_PIX_FMT_NV12M), .width = 64, .height = 64,
			 .stride = { 64, 64 } },
		.dst = { .fmt = asc_find_format(V4L2_PIX_FMT_ARGB32), .width = 64, .height = 64,
			 .stride = { 256 * 4 } },
	};

	KUNIT_ASSERT_NOT_NULL(test, w);
	/* Y'CbCr to RGB without a matrix */
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	KUNIT_ASSERT_EQ(test, asc_csc_compute(V4L2_YCBCR_ENC_709,
					      V4L2_QUANTIZATION_LIM_RANGE, true, &csc), 0);
	job.csc = &csc;
	KUNIT_EXPECT_GT(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), 0);
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, 8), -ENOSPC);
	/* up to 4x either way per axis */
	job.dst.width = 16;
	KUNIT_EXPECT_GT(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), 0);
	job.dst.width = 15;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	job.dst.width = 256;
	KUNIT_EXPECT_GT(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), 0);
	job.dst.width = 258;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	job.dst.width = 64;
	job.dst.height = 0;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	/* the lossless layout converts at 1:1 only */
	job.dst.height = 64;
	job.csc = NULL;
	job.dst.fmt = asc_find_format(V4L2_PIX_FMT_APPLE_L8V0);
	KUNIT_ASSERT_NOT_NULL(test, job.dst.fmt);
	asc_lossless_geom(job.dst.width, job.dst.height, &g);
	job.dst.stride[0] = g.y_pitch;
	job.dst.stride[1] = g.c_pitch;
	KUNIT_EXPECT_GT(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), 0);
	job.dst.width = 32;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
}

/* Every phase of every filter set sums to 1.0 and the kernels are symmetric. */
static void asc_test_filters(struct kunit *test)
{
	static const u32 steps[] = { 0x155554, 0x2aaaa8, 0x3fffff, 0x492490, 0x600000,
				     0x800000, 0xaaaaa8, 0x1000000 };

	for (unsigned int i = 0; i < ARRAY_SIZE(steps); i++) {
		const struct asc_filter *f = asc_filter_for(steps[i]);

		KUNIT_ASSERT_NOT_NULL(test, f);
		KUNIT_EXPECT_GE(test, f->ratio, steps[i]);
		for (unsigned int taps = 9; taps <= 15; taps += 6)
			for (unsigned int slot = 0; slot < ASC_FILTER_PHASES; slot++) {
				int sum = 0;

				for (unsigned int t = 0; t < taps; t++) {
					unsigned int ms = ASC_FILTER_PHASES - slot;
					unsigned int mt = taps - 1 - t;
					s16 v = asc_filter_coef(f, taps, t, slot);

					sum += v;
					/*
					 * A left phase mirrors the right one (slot 16,
					 * half a pixel left, has no right twin).
					 */
					if (slot && slot != ASC_FILTER_PHASES / 2)
						KUNIT_EXPECT_EQ(test, v,
								asc_filter_coef(f, taps, mt, ms));
				}
				KUNIT_EXPECT_EQ_MSG(test, sum, 4096, "step %#x taps %u slot %u",
						    steps[i], taps, slot);
			}
		/* the 9-tap kernel sits on the centre taps of the 15-tap bank */
		for (unsigned int slot = 0; slot < ASC_FILTER_PHASES; slot++)
			for (unsigned int t = 0; t < 3; t++) {
				KUNIT_EXPECT_EQ(test, asc_filter_coef(f, 15, t, slot), 0);
				KUNIT_EXPECT_EQ(test, asc_filter_coef(f, 15, 14 - t, slot), 0);
			}
	}
	/* the upscaling set interpolates: phase 0 passes the source through */
	KUNIT_EXPECT_EQ(test, asc_filter_coef(asc_filter_for(0x2aaaa8), 9, 4, 0), 4096);
	KUNIT_EXPECT_EQ(test, asc_filter_coef(asc_filter_for(0x2aaaa8), 9, 5, 0), 0);
	/* steps past 4x have no set */
	KUNIT_EXPECT_NULL(test, asc_filter_for(0x1000004));
}

struct asc_scale_case {
	const char *name;
	u32 src, dst;
	u32 sw, sh, dw, dh;
	/* final values: V and H flags, step, inverse step, phases (luma, chroma) */
	u32 flags, step, inv, init, cinit;
	u32 c800, c900;
};

/*
 * Scaled jobs as macOS programs them (traces/display/20261108-msr-trace
 * phases I, D, L: flags, steps and chroma resampling), with this driver's
 * centred initial phases, which differ from macOS when downscaling (macOS
 * starts on the first source pixel). Both axes scale by the same factor.
 */
static const struct asc_scale_case asc_scale_cases[] = {
	{ "NV12 1080p to NV12 720p", V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV12,
	  1920, 1080, 1280, 720, 0x1e3, 0x600000, 0x2aaaa8, 0x100000, 0x200000, 0xd, 0x10103 },
	{ "NV12 1080p to ARGB32 720p", V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_ARGB32,
	  1920, 1080, 1280, 720, 0x1e3, 0x600000, 0x2aaaa8, 0x100000, 0x100000, 0xd, 0 },
	{ "ARGB32 360p to ARGB32 1080p", V4L2_PIX_FMT_ARGB32, V4L2_PIX_FMT_ARGB32,
	  640, 360, 1920, 1080, 0x61, 0x155554, 0xc00000, 0x6aaaab, 0x6aaaa8, 0xc, 0 },
	{ "NV12 720p to NV12 1080p", V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV12,
	  1280, 720, 1920, 1080, 0x63, 0x2aaaa8, 0x600000, 0x755555, 0x6aaaa8, 0xd, 0x10103 },
	/* 4x: the phase (1.5 pixels) stops just under one pixel */
	{ "NV12 1080p to NV12 270p", V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV12,
	  1920, 1080, 480, 270, 0x1e3, 0x1000000, 0x100000, 0x3ffffc, 0x3ffffc, 0xd, 0x10103 },
};

static void asc_scale_case_desc(const struct asc_scale_case *c, char *desc)
{
	strscpy(desc, c->name, KUNIT_PARAM_DESC_SIZE);
}

KUNIT_ARRAY_PARAM(asc_scale, asc_scale_cases, asc_scale_case_desc);

static void asc_test_job_scaled(struct kunit *test)
{
	const struct asc_scale_case *c = test->param_value;
	struct asc_reg *w = kunit_kcalloc(test, ASC_JOB_MAX_WRITES, sizeof(*w), GFP_KERNEL);
	struct asc_csc csc;
	struct asc_job job = {
		.src = { .fmt = asc_find_format(c->src), .width = c->sw, .height = c->sh,
			 .dva = { 0x100000000ULL, 0x100800000ULL }, .stride = { 7680, 7680 } },
		.dst = { .fmt = asc_find_format(c->dst), .width = c->dw, .height = c->dh,
			 .dva = { 0x200000000ULL, 0x200800000ULL }, .stride = { 7680, 7680 } },
		.transform_id = 0xc4,
		.msr20 = true,
	};
	bool found;
	int n;

	KUNIT_ASSERT_NOT_NULL(test, w);
	KUNIT_ASSERT_NOT_NULL(test, job.src.fmt);
	KUNIT_ASSERT_NOT_NULL(test, job.dst.fmt);
	if (job.src.fmt->yuv != job.dst.fmt->yuv) {
		KUNIT_ASSERT_EQ(test, asc_csc_compute(V4L2_YCBCR_ENC_709,
						      V4L2_QUANTIZATION_LIM_RANGE,
						      job.src.fmt->yuv, &csc), 0);
		job.csc = &csc;
	}
	n = asc_job_build(&job, w, ASC_JOB_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_EQ(test, w[n - 1].off, ASC_START);

	for (u32 base = 0x1000; base <= 0x2000; base += 0x1000) {
		unsigned int taps = base == 0x1000 ? 9 : 15;
		const struct asc_filter *f = asc_filter_for(c->step);

		KUNIT_EXPECT_EQ(test, t_final(w, n, base, &found), c->flags);
		KUNIT_EXPECT_EQ(test, t_final(w, n, base + 0x0c, &found), c->step);
		KUNIT_EXPECT_EQ(test, t_final(w, n, base + 0x20, &found), c->step);
		KUNIT_EXPECT_EQ(test, t_final(w, n, base + 0x10, &found), c->step);
		KUNIT_EXPECT_EQ(test, t_final(w, n, base + 0x14, &found), c->inv);
		KUNIT_EXPECT_EQ(test, t_final(w, n, base + 0x18, &found), c->inv);
		KUNIT_EXPECT_EQ(test, t_final(w, n, base + 0x24, &found), c->inv);
		KUNIT_EXPECT_EQ(test, t_final(w, n, base + 0x04, &found), c->init);
		KUNIT_EXPECT_EQ(test, t_final(w, n, base + 0x1c, &found), c->init);
		KUNIT_EXPECT_EQ(test, t_final(w, n, base + 0x08, &found), c->cinit);
		/* both banks hold the selected set: one per word, then two per word */
		KUNIT_ASSERT_NOT_NULL(test, f);
		for (unsigned int i = 0; i < taps * ASC_FILTER_PHASES; i++) {
			u16 v = asc_filter_coef(f, taps, i / ASC_FILTER_PHASES,
						i % ASC_FILTER_PHASES);
			u32 b1 = t_final(w, n, base + 0xc00 + 4 * (i / 2), &found);

			KUNIT_EXPECT_EQ(test, t_final(w, n, base + 0x400 + 4 * i, &found),
					(u32)v << 16 | v);
			KUNIT_EXPECT_TRUE(test, found);
			KUNIT_EXPECT_EQ(test, i & 1 ? b1 >> 16 : b1 & 0xffff, v);
		}
		/* nothing past the bank */
		KUNIT_EXPECT_EQ(test, t_final(w, n, base + 0x400 + 4 * taps * ASC_FILTER_PHASES,
					      &found), 0);
		KUNIT_EXPECT_FALSE(test, found);
	}
	KUNIT_EXPECT_EQ(test, t_final(w, n, 0x480, &found), 0);
	KUNIT_EXPECT_EQ(test, t_final(w, n, 0x800, &found), c->c800);
	KUNIT_EXPECT_EQ(test, t_final(w, n, 0x900, &found), c->c900);
	KUNIT_EXPECT_EQ(test, t_final(w, n, 0x2dc, &found), c->dw);
	KUNIT_EXPECT_EQ(test, t_final(w, n, 0x2e0, &found), c->dh);
	KUNIT_EXPECT_EQ(test, t_final(w, n, 0x1fc, &found), c->sw);
	KUNIT_EXPECT_EQ(test, t_final(w, n, 0x200, &found), c->sh);
}

/* One axis scaled, the other at 1:1: the 1:1 axis runs no filter. */
static void asc_test_job_one_axis(struct kunit *test)
{
	struct asc_reg *w = kunit_kcalloc(test, ASC_JOB_MAX_WRITES, sizeof(*w), GFP_KERNEL);
	struct asc_job job = {
		.src = { .fmt = asc_find_format(V4L2_PIX_FMT_NV12), .width = 1920, .height = 1080,
			 .stride = { 1920, 1920 } },
		.dst = { .fmt = asc_find_format(V4L2_PIX_FMT_NV12), .width = 1920, .height = 720,
			 .stride = { 1920, 1920 } },
	};
	bool found;
	int n;

	KUNIT_ASSERT_NOT_NULL(test, w);
	n = asc_job_build(&job, w, ASC_JOB_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_EQ(test, t_final(w, n, 0x1000, &found), 0x1e3);
	KUNIT_EXPECT_EQ(test, t_final(w, n, 0x100c, &found), 0x600000);
	KUNIT_EXPECT_EQ(test, t_final(w, n, 0x2000, &found), 0x2);
	KUNIT_EXPECT_EQ(test, t_final(w, n, 0x200c, &found), 0x400000);
	KUNIT_EXPECT_EQ(test, t_final(w, n, 0x2004, &found), 0);
	t_final(w, n, 0x2400, &found);
	KUNIT_EXPECT_FALSE(test, found);
	t_final(w, n, 0x1400, &found);
	KUNIT_EXPECT_TRUE(test, found);
	KUNIT_EXPECT_LE(test, n, ASC_JOB_MAX_WRITES);
}

/*
 * An XRGB32 destination is programmed write for write like ARGB32: the
 * engine writes both four bytes per pixel, and a source without alpha has
 * the fill on, as macOS drives every Y'CbCr to R'G'B' job.
 */
static void asc_test_job_xrgb(struct kunit *test)
{
	static const u32 sources[] = {
		V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV12M, V4L2_PIX_FMT_P010,
		V4L2_PIX_FMT_ARGB32, V4L2_PIX_FMT_XRGB32,
	};
	struct asc_reg *a, *x;
	struct asc_csc csc;

	a = kunit_kcalloc(test, ASC_JOB_MAX_WRITES, sizeof(*a), GFP_KERNEL);
	x = kunit_kcalloc(test, ASC_JOB_MAX_WRITES, sizeof(*x), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, a);
	KUNIT_ASSERT_NOT_NULL(test, x);
	KUNIT_ASSERT_EQ(test, asc_csc_compute(V4L2_YCBCR_ENC_709, V4L2_QUANTIZATION_LIM_RANGE,
					      true, &csc), 0);

	for (unsigned int i = 0; i < ARRAY_SIZE(sources); i++) {
		struct asc_job job = {
			.src = {
				.fmt = asc_find_format(sources[i]),
				.width = 1280, .height = 720,
				.dva = { 0x100000000ULL, 0x100400000ULL },
				.stride = { 5120, 2560 },
			},
			.dst = {
				.width = 1280, .height = 720,
				.dva = { 0x200000000ULL }, .stride = { 5120 },
			},
			.transform_id = 0x94,
			.msr20 = true,
		};
		int na, nx;
		u32 fill = 0;

		KUNIT_ASSERT_NOT_NULL(test, job.src.fmt);
		job.csc = job.src.fmt->yuv ? &csc : NULL;
		job.dst.fmt = asc_find_format(V4L2_PIX_FMT_ARGB32);
		na = asc_job_build(&job, a, ASC_JOB_MAX_WRITES);
		job.dst.fmt = asc_find_format(V4L2_PIX_FMT_XRGB32);
		nx = asc_job_build(&job, x, ASC_JOB_MAX_WRITES);
		KUNIT_ASSERT_GT(test, na, 0);
		KUNIT_ASSERT_EQ(test, nx, na);
		for (int j = 0; j < na; j++) {
			KUNIT_EXPECT_EQ_MSG(test, x[j].off, a[j].off, "source %p4cc, write %d",
					    &sources[i], j);
			KUNIT_EXPECT_EQ_MSG(test, x[j].val, a[j].val, "source %p4cc, register %#x",
					    &sources[i], a[j].off);
			if (x[j].off == 0x8c)
				fill = x[j].val;
		}
		KUNIT_EXPECT_EQ_MSG(test, fill, job.src.fmt->alpha ? 0x0000ffffU : 0x8000ffffU,
				    "source %p4cc", &sources[i]);
	}
}

/* ---- MSR23 job builder ---- */

static u32 msr23_word(const u32 *img, u32 off)
{
	return img[off / 4];
}

static void msr23_pic(struct msr23_pic *p, u32 fourcc, u32 w, u32 h, u32 bpp, u32 cstride_mul)
{
	*p = (struct msr23_pic){ fourcc, w, h, { w * bpp, cstride_mul * w } };
}

/*
 * BGRA -> NV12 BT.709 at 1080p: sizes, plane codes and the matrix of block 3
 * as asc_csc_compute() gives it.
 */
static void asc_test_msr23_csc(struct kunit *test)
{
	u32 *img = kunit_kzalloc(test, MSR23_IMG_LEN, GFP_KERNEL);
	struct msr23_job job = { .enc = V4L2_YCBCR_ENC_709 };
	struct msr23_built out;
	struct asc_csc csc;
	unsigned int r, c;

	KUNIT_ASSERT_NOT_NULL(test, img);
	msr23_pic(&job.src, V4L2_PIX_FMT_ABGR32, 1920, 1080, 4, 0);
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV12, 1920, 1080, 1, 1);
	KUNIT_ASSERT_EQ(test, msr23_build(&job, img, &out), 0);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B0 + 0x70), 1079 << 16 | 1919);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x58), 7680);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x7c), 1920);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B14 + 0x4), 0x8001);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B14 + 0x8), 0x8006);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B14 + 0x8c), 960);	/* chroma width */
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B14 + 0x98), 540);	/* chroma height */
	KUNIT_ASSERT_EQ(test, asc_csc_compute(V4L2_YCBCR_ENC_709, V4L2_QUANTIZATION_LIM_RANGE,
					      false, &csc), 0);
	for (r = 0; r < 3; r++)
		for (c = 0; c < 3; c++)
			KUNIT_EXPECT_EQ(test, msr23_word(img, 0x1e00 + 0x34 + 12 * r + 4 * c),
					(u16)csc.coef[r][c]);
	/* the output offsets: limited-range black and the chroma midpoint */
	KUNIT_EXPECT_EQ(test, msr23_word(img, 0x1e00 + 0x58), 0x1010);
	KUNIT_EXPECT_EQ(test, msr23_word(img, 0x1e00 + 0x5c), 0x8020);
	KUNIT_EXPECT_EQ(test, out.planes[0], 1);
	KUNIT_EXPECT_EQ(test, out.planes[1], 2);
	/* no scaling: both filter axes at unit step */
	KUNIT_EXPECT_EQ(test, msr23_word(img, 0x9080 + 0x8c), BIT(22));
	KUNIT_EXPECT_EQ(test, msr23_word(img, 0x9080 + 0x40c), BIT(22));
}

/*
 * BGRA 4K -> 1080p: Q22 steps and inverses per axis; 1080p -> 4K: the centre
 * initial phase -1/4.
 */
static void asc_test_msr23_scale(struct kunit *test)
{
	u32 *img = kunit_kzalloc(test, MSR23_IMG_LEN, GFP_KERNEL);
	struct msr23_job job = {};
	struct msr23_built out;

	KUNIT_ASSERT_NOT_NULL(test, img);
	msr23_pic(&job.src, V4L2_PIX_FMT_ABGR32, 3840, 2160, 4, 0);
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 1920, 1080, 4, 0);
	KUNIT_ASSERT_EQ(test, msr23_build(&job, img, &out), 0);
	KUNIT_EXPECT_EQ(test, msr23_word(img, 0x9080 + 0x8c), 2 << 22);	/* vertical step */
	KUNIT_EXPECT_EQ(test, msr23_word(img, 0x9080 + 0x94), 1 << 21);	/* its inverse */
	/* horizontal step */
	KUNIT_EXPECT_EQ(test, msr23_word(img, 0x9080 + 0x40c), 2 << 22);
	/* no initial phase when downscaling */
	KUNIT_EXPECT_EQ(test, msr23_word(img, 0x9080 + 0x84), 0);
	KUNIT_EXPECT_GE(test, out.nc0, 43);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B0 + 0xec), out.nc1 << 16 | out.nc0);

	memset(img, 0, MSR23_IMG_LEN);
	msr23_pic(&job.src, V4L2_PIX_FMT_ABGR32, 1920, 1080, 4, 0);
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 3840, 2160, 4, 0);
	KUNIT_ASSERT_EQ(test, msr23_build(&job, img, &out), 0);
	KUNIT_EXPECT_EQ(test, msr23_word(img, 0x9080 + 0x8c), 1 << 21);
	/* -1/4 in 24-bit Q22 */
	KUNIT_EXPECT_EQ(test, msr23_word(img, 0x9080 + 0x84), 0xf00000);
	/* one axis only: the other stays at a unit step */
	memset(img, 0, MSR23_IMG_LEN);
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 960, 1080, 4, 0);
	KUNIT_ASSERT_EQ(test, msr23_build(&job, img, &out), 0);
	KUNIT_EXPECT_EQ(test, msr23_word(img, 0x9080 + 0x8c), BIT(22));
	KUNIT_EXPECT_EQ(test, msr23_word(img, 0x9080 + 0x40c), 2 << 22);
}

/* What the builder does not cover. */
static void asc_test_msr23_rejects(struct kunit *test)
{
	u32 *img = kunit_kzalloc(test, MSR23_IMG_LEN, GFP_KERNEL);
	struct msr23_job job = {};
	struct msr23_built out;

	KUNIT_ASSERT_NOT_NULL(test, img);
	msr23_pic(&job.src, V4L2_PIX_FMT_GREY, 1920, 1080, 1, 0);
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV12, 1920, 1080, 1, 1);
	/* grey only to grey */
	KUNIT_EXPECT_EQ(test, msr23_build(&job, img, &out), -EINVAL);
	msr23_pic(&job.src, V4L2_PIX_FMT_ABGR32, 3840, 2160, 4, 0);
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 480, 270, 4, 0);
	KUNIT_EXPECT_EQ(test, msr23_build(&job, img, &out), -EINVAL);		/* 8x down */
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 1919, 1080, 4, 0);
	KUNIT_EXPECT_EQ(test, msr23_build(&job, img, &out), -EINVAL);		/* odd width */
	msr23_pic(&job.dst, V4L2_PIX_FMT_ARGB2101010, 1920, 1080, 4, 0);
	KUNIT_EXPECT_EQ(test, msr23_build(&job, img, &out), -EINVAL);		/* no 2:10:10:10 */
	KUNIT_EXPECT_FALSE(test, msr23_format_ok(V4L2_PIX_FMT_ARGB2101010));
	KUNIT_EXPECT_TRUE(test, msr23_format_ok(V4L2_PIX_FMT_P010));
	/* above 4K UHD in area, and 4x up per axis (allowed) */
	msr23_pic(&job.src, V4L2_PIX_FMT_ABGR32, 4096, 2304, 4, 0);
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 1920, 1080, 4, 0);
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	msr23_pic(&job.src, V4L2_PIX_FMT_ABGR32, 480, 270 * 2, 4, 0);
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 1920, 1080, 4, 0);
	KUNIT_EXPECT_EQ(test, msr23_check(&job), 0);

	/* geometry: odd, outside, too small; rotations other than quarter turns */
	msr23_pic(&job.src, V4L2_PIX_FMT_NV12, 1920, 1080, 1, 1);
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV12, 960, 540, 1, 1);
	job.crop = (struct v4l2_rect){ 101, 50, 960, 540 };
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	job.crop = (struct v4l2_rect){ 1000, 50, 960, 540 };
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	job.crop = (struct v4l2_rect){ -2, 0, 960, 540 };
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	job.crop = (struct v4l2_rect){};
	job.compose = (struct v4l2_rect){ 0, 0, 960, 32 };
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	job.compose = (struct v4l2_rect){};
	job.rotate = 45;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	/* the ratio is the rotated source's: 1080 -> 256 is beyond 4x */
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV12, 256, 1920, 1, 1);
	job.rotate = 0;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	job.rotate = 90;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV12, 540, 960, 1, 1);
	KUNIT_EXPECT_EQ(test, msr23_check(&job), 0);
	/* 4:2:2 turns only by half turns */
	msr23_pic(&job.src, V4L2_PIX_FMT_NV16, 1920, 1080, 1, 1);
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV16, 1080, 1920, 1, 1);
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV16, 1920, 1080, 1, 1);
	job.rotate = 180;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), 0);
}

/* Crop, compose, rotation and mirrors: region sizes, origins and the pipe word's orientation. */
static void asc_test_msr23_geometry(struct kunit *test)
{
	static const struct {
		u16 rotate;
		bool hflip, vflip;
		u32 code;
	} orient[] = {
		{ 0, false, false, 0 },		{ 0, true, false, 0x20 },
		{ 0, false, true, 0x40 },	{ 0, true, true, 0x10 },
		{ 90, false, false, 0x08 },	{ 90, true, false, 0x28 },
		{ 90, false, true, 0x48 },	{ 90, true, true, 0x18 },
		{ 180, false, false, 0x10 },	{ 180, true, false, 0x40 },
		{ 180, false, true, 0x20 },	{ 270, false, false, 0x18 },
		{ 270, true, false, 0x38 },	{ 270, false, true, 0x58 },
	};
	u32 *img = kunit_kzalloc(test, MSR23_IMG_LEN, GFP_KERNEL);
	u32 *ref = kunit_kzalloc(test, MSR23_IMG_LEN, GFP_KERNEL);
	struct msr23_job job = {};
	struct msr23_built out;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, img);
	KUNIT_ASSERT_NOT_NULL(test, ref);

	/* 960x540 at (100, 50) of an NV12 1080p source: origins per plane, planes whole */
	msr23_pic(&job.src, V4L2_PIX_FMT_NV12, 1920, 1080, 1, 1);
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV12, 960, 540, 1, 1);
	job.crop = (struct v4l2_rect){ 100, 50, 960, 540 };
	KUNIT_ASSERT_EQ(test, msr23_build(&job, img, &out), 0);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x68), 50 << 16 | 100);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x6c), 25 << 16 | 50);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x7c), 960);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x80), 540);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0xb4), 1920);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0xb8), 960);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0xc4), 1080);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B0 + 0x68), 0);	/* no scaling */

	/* 1920x1080 into 1280x720 at (0, 280) of 1280x1280: the scaler of 1280x720 */
	job = (struct msr23_job){};
	msr23_pic(&job.src, V4L2_PIX_FMT_ABGR32, 1920, 1080, 4, 0);
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 1280, 720, 4, 0);
	KUNIT_ASSERT_EQ(test, msr23_build(&job, ref, &out), 0);
	memset(img, 0, MSR23_IMG_LEN);
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 1280, 1280, 4, 0);
	job.compose = (struct v4l2_rect){ 0, 280, 1280, 720 };
	KUNIT_ASSERT_EQ(test, msr23_build(&job, img, &out), 0);
	/* written as a 1280x720 picture 280 rows into the planes */
	KUNIT_EXPECT_EQ(test, out.dst_off[0], 280 * 1280 * 4);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B14 + 0x4c), 0);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B14 + 0x40), 1280 * 4);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B14 + 0x5c), 1280);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B14 + 0x60), 720);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B14 + 0x94), 720);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B0 + 0x70), 719 << 16 | 1279);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B0 + 0x68), msr23_word(ref, MSR23_B0 + 0x68));
	KUNIT_EXPECT_MEMEQ(test, img + 0x9080 / 4, ref + 0x9080 / 4, 0x500);
	/* NV12: the chroma plane's offset is in CbCr pairs and chroma rows */
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV12, 1280, 1280, 1, 1);
	job.compose = (struct v4l2_rect){ 64, 280, 1152, 720 };
	job.enc = V4L2_YCBCR_ENC_709;
	memset(img, 0, MSR23_IMG_LEN);
	KUNIT_ASSERT_EQ(test, msr23_build(&job, img, &out), 0);
	KUNIT_EXPECT_EQ(test, out.dst_off[0], 280 * 1280 + 64);
	KUNIT_EXPECT_EQ(test, out.dst_off[1], 140 * 1280 + 64);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B14 + 0x8c), 576);	/* chroma width */

	/* the source side of the channel map: 0x30 for a conversion at 1:1 only */
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B0 + 0x78) & 0xffff, 8);
	job = (struct msr23_job){};
	msr23_pic(&job.src, V4L2_PIX_FMT_NV12, 1920, 1080, 1, 1);
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV12, 1920, 1080, 1, 1);
	memset(img, 0, MSR23_IMG_LEN);
	KUNIT_ASSERT_EQ(test, msr23_build(&job, img, &out), 0);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B0 + 0x78) & 0xffff, 8);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B0 + 0x7c) & 0xffff, 0x28);
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 1920, 1080, 4, 0);
	job.enc = V4L2_YCBCR_ENC_709;
	memset(img, 0, MSR23_IMG_LEN);
	KUNIT_ASSERT_EQ(test, msr23_build(&job, img, &out), 0);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B0 + 0x78) & 0xffff, 0x30);

	/* a quarter turn: the source keeps its own size, the pipe the destination's */
	job = (struct msr23_job){};
	msr23_pic(&job.src, V4L2_PIX_FMT_ABGR32, 1920, 1080, 4, 0);
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 1080, 1920, 4, 0);
	job.rotate = 90;
	memset(img, 0, MSR23_IMG_LEN);
	KUNIT_ASSERT_EQ(test, msr23_build(&job, img, &out), 0);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x7c), 1920);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x58), 7680);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B0 + 0x68), 0);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B0 + 0x70), 1919 << 16 | 1079);

	/* a conversion at 1:1 with a quarter turn: the matrix where a scaled job has it */
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV12, 1080, 1920, 1, 1);
	job.enc = V4L2_YCBCR_ENC_709;
	memset(img, 0, MSR23_IMG_LEN);
	KUNIT_ASSERT_EQ(test, msr23_build(&job, img, &out), 0);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B0 + 0x64) & BIT(16), 0);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B0 + 0x6c) & 3, 3);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B0 + 0x78) & 0xffff, 8);
	/* ... and with a mirror or half turn it is refused, unless the job scales */
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV12, 1920, 1080, 1, 1);
	job.rotate = 0;
	job.hflip = true;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	job.hflip = false;
	job.rotate = 180;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV12, 1280, 720, 1, 1);
	KUNIT_EXPECT_EQ(test, msr23_check(&job), 0);
	job.rotate = 0;
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 1920, 1080, 4, 0);
	job.hflip = true;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), 0);	/* same format */

	/* the orientation codes */
	for (i = 0; i < ARRAY_SIZE(orient); i++) {
		bool quarter = orient[i].rotate % 180;

		job = (struct msr23_job){ .rotate = orient[i].rotate, .hflip = orient[i].hflip,
					  .vflip = orient[i].vflip };
		msr23_pic(&job.src, V4L2_PIX_FMT_ABGR32, 1920, 1080, 4, 0);
		msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, quarter ? 1080 : 1920,
			  quarter ? 1920 : 1080, 4, 0);
		memset(img, 0, MSR23_IMG_LEN);
		KUNIT_ASSERT_EQ(test, msr23_build(&job, img, &out), 0);
		KUNIT_EXPECT_EQ_MSG(test, msr23_word(img, MSR23_B0 + 0x64) & 0x78, orient[i].code,
				    "rotate %u hflip %d vflip %d", orient[i].rotate,
				    orient[i].hflip, orient[i].vflip);
	}
}

/*
 * The block list: each block inside the image, at a 128-byte boundary (block
 * words hold offset >> 7), and no two overlapping.
 */
static void asc_test_msr23_blocks(struct kunit *test)
{
	unsigned int i, j;

	for (i = 0; i < MSR23_NBLOCKS; i++) {
		u32 a = msr23_blocks[i].off, end = a + (msr23_blocks[i].size >> 20) * 32;

		KUNIT_EXPECT_LE(test, end, MSR23_IMG_LEN);
		KUNIT_EXPECT_EQ(test, a % 0x80, 0);
		for (j = 0; j < i; j++) {
			u32 b = msr23_blocks[j].off, bend = b + (msr23_blocks[j].size >> 20) * 32;

			KUNIT_EXPECT_TRUE(test, end <= b || bend <= a);
		}
	}
}

/*
 * MSR23 height bounds and CSC encoding validation: tall narrow pictures must
 * not slip past msr23_check() to truncate 16-bit register fields, and invalid
 * Y'CbCr encodings on CSC jobs must be rejected before msr23_build() mutates
 * the register image.
 */
static void asc_test_msr23_height_and_enc_rejects(struct kunit *test)
{
	u32 *img = kunit_kzalloc(test, MSR23_IMG_LEN, GFP_KERNEL);
	struct msr23_job job = {};
	struct msr23_built out;

	KUNIT_ASSERT_NOT_NULL(test, img);

	/* 64x65538 fits MSR23_MAX_PIXELS but overflows 16-bit register height fields. */
	msr23_pic(&job.src, V4L2_PIX_FMT_ABGR32, 64, 65538, 4, 0);
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 64, 65538, 4, 0);
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	KUNIT_EXPECT_EQ(test, msr23_build(&job, img, &out), -EINVAL);

	/* Height just above MSR23_MAX_WIDTH is rejected on either side and under rotation. */
	msr23_pic(&job.src, V4L2_PIX_FMT_ABGR32, 64, MSR23_MAX_WIDTH + 2, 4, 0);
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 64, 2048, 4, 0);
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);

	msr23_pic(&job.src, V4L2_PIX_FMT_ABGR32, 64, 2048, 4, 0);
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 64, MSR23_MAX_WIDTH + 2, 4, 0);
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);

	msr23_pic(&job.src, V4L2_PIX_FMT_ABGR32, 64, MSR23_MAX_WIDTH + 2, 4, 0);
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 2048, 64, 4, 0);
	job.rotate = 90;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);

	/* Height at MSR23_MAX_WIDTH remains valid when area fits MSR23_MAX_PIXELS. */
	job.rotate = 0;
	msr23_pic(&job.src, V4L2_PIX_FMT_ABGR32, 64, MSR23_MAX_WIDTH, 4, 0);
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 64, MSR23_MAX_WIDTH, 4, 0);
	KUNIT_EXPECT_EQ(test, msr23_check(&job), 0);

	/* Unsupported encoding on a CSC job must fail in msr23_check() before writing img. */
	job = (struct msr23_job){ .enc = V4L2_YCBCR_ENC_DEFAULT };
	msr23_pic(&job.src, V4L2_PIX_FMT_NV12, 640, 480, 1, 1);
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 640, 480, 4, 0);
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	memset(img, 0, MSR23_IMG_LEN);
	KUNIT_EXPECT_EQ(test, msr23_build(&job, img, &out), -EINVAL);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B0 + 0xc), 0U);

	job.enc = V4L2_YCBCR_ENC_SMPTE240M;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);

	/* Same-family jobs need no CSC matrix and keep working with default encoding. */
	job.enc = V4L2_YCBCR_ENC_DEFAULT;
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV12, 640, 480, 1, 1);
	KUNIT_EXPECT_EQ(test, msr23_check(&job), 0);
}

/*
 * Direct-MMIO asc_job_build() must reject MSR23-only formats, and
 * asc_scale_ok() must not wrap 32-bit multiplication at >= BIT(30).
 */
static void asc_test_job_msr23_only_and_scale_overflow(struct kunit *test)
{
	static const u32 msr23_fourccs[] = {
		V4L2_PIX_FMT_ABGR32,
		V4L2_PIX_FMT_NV16,
		V4L2_PIX_FMT_NV24,
		V4L2_PIX_FMT_GREY,
	};
	struct asc_reg *w = kunit_kcalloc(test, ASC_JOB_MAX_WRITES, sizeof(*w), GFP_KERNEL);
	struct asc_csc csc;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, w);
	KUNIT_ASSERT_EQ(test, asc_csc_compute(V4L2_YCBCR_ENC_709,
					      V4L2_QUANTIZATION_LIM_RANGE, true, &csc), 0);

	for (i = 0; i < ARRAY_SIZE(msr23_fourccs); i++) {
		const struct asc_format *f = asc_find_format(msr23_fourccs[i]);
		const struct asc_format *rgb = asc_find_format(V4L2_PIX_FMT_ARGB32);
		struct asc_job job = {
			.src = { .fmt = f, .width = 64, .height = 64, .stride = { 256, 256 } },
			.dst = { .fmt = rgb, .width = 64, .height = 64, .stride = { 256 } },
			.csc = f && f->yuv ? &csc : NULL,
		};

		KUNIT_ASSERT_NOT_NULL(test, f);
		KUNIT_EXPECT_EQ_MSG(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES),
				    -EINVAL, "src fourcc %#x", msr23_fourccs[i]);

		job.src.fmt = rgb;
		job.dst.fmt = f;
		job.csc = f->yuv ? &csc : NULL;
		KUNIT_EXPECT_EQ_MSG(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES),
				    -EINVAL, "dst fourcc %#x", msr23_fourccs[i]);
	}

	/* 32-bit ASC_MAX_SCALE * out wraps to 0 at BIT(30) without 64-bit math. */
	KUNIT_EXPECT_TRUE(test, asc_scale_ok(BIT(30), BIT(30)));
	KUNIT_EXPECT_TRUE(test, asc_scale_ok(U32_MAX, U32_MAX));
	KUNIT_EXPECT_TRUE(test, asc_scale_ok(0x40000004U, 0x10000001U));
	KUNIT_EXPECT_FALSE(test, asc_scale_ok(0x40000005U, 0x10000001U));
	KUNIT_EXPECT_FALSE(test, asc_scale_ok(0x10000001U, 0x40000005U));
}

/* Out-of-range phase slots, taps, and NULL filter pointers must return 0. */
static void asc_test_filter_coef_bounds(struct kunit *test)
{
	const struct asc_filter *f = asc_filter_for(0x2aaaa8);

	KUNIT_ASSERT_NOT_NULL(test, f);
	/* Phase slot 32 must not alias phase 0 (4096), and > 32 must not read OOB. */
	KUNIT_EXPECT_EQ(test, asc_filter_coef(f, 9, 4, ASC_FILTER_PHASES), 0);
	KUNIT_EXPECT_EQ(test, asc_filter_coef(f, 9, 4, ASC_FILTER_PHASES + 1), 0);
	KUNIT_EXPECT_EQ(test, asc_filter_coef(f, 9, 4, U32_MAX), 0);
	/* Out-of-range tap indices and NULL filter pointers must return 0. */
	KUNIT_EXPECT_EQ(test, asc_filter_coef(f, 9, 9, 0), 0);
	KUNIT_EXPECT_EQ(test, asc_filter_coef(f, 0, 0, 0), 0);
	KUNIT_EXPECT_EQ(test, asc_filter_coef(f, 9, U32_MAX, 0), 0);
	KUNIT_EXPECT_EQ(test, asc_filter_coef(NULL, 9, 4, 0), 0);
}

/*
 * MSR23 stride validation, compose offset overflow protection, and partial
 * zero-width crop/compose rectangle rejection.
 */
static void asc_test_msr23_stride_and_region_bounds(struct kunit *test)
{
	u32 *img = kunit_kzalloc(test, MSR23_IMG_LEN, GFP_KERNEL);
	struct msr23_job job = {};
	struct msr23_built out;

	KUNIT_ASSERT_NOT_NULL(test, img);

	/* Zero or undersized plane 0 stride on either side must be rejected. */
	msr23_pic(&job.src, V4L2_PIX_FMT_ABGR32, 640, 480, 4, 0);
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 640, 480, 4, 0);
	KUNIT_EXPECT_EQ(test, msr23_check(&job), 0);

	job.src.stride[0] = 0;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	job.src.stride[0] = 640 * 4 - 4;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	job.src.stride[0] = 640 * 4;

	job.dst.stride[0] = 0;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	job.dst.stride[0] = 640 * 4 - 4;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);

	/* 10-bit P010 needs 2 bytes per luma sample and 2 bytes per chroma sample. */
	job = (struct msr23_job){};
	msr23_pic(&job.src, V4L2_PIX_FMT_P010, 640, 480, 2, 2);
	msr23_pic(&job.dst, V4L2_PIX_FMT_P010, 640, 480, 2, 2);
	KUNIT_EXPECT_EQ(test, msr23_check(&job), 0);
	job.src.stride[0] = 640;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	job.src.stride[0] = 1280;
	job.src.stride[1] = 640;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);

	/* Two-plane Y'CbCr formats must validate chroma stride (including NV24 2*width). */
	job = (struct msr23_job){};
	msr23_pic(&job.src, V4L2_PIX_FMT_NV12, 640, 480, 1, 1);
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV24, 640, 480, 1, 2);
	KUNIT_EXPECT_EQ(test, msr23_check(&job), 0);
	job.src.stride[1] = 0;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	job.src.stride[1] = 640;
	job.dst.stride[1] = 640;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);

	/* Large strides that wrap 32-bit dst_off[0] or dst_off[1] must be rejected. */
	job = (struct msr23_job){};
	msr23_pic(&job.src, V4L2_PIX_FMT_ABGR32, 640, 640, 4, 0);
	msr23_pic(&job.dst, V4L2_PIX_FMT_ABGR32, 1280, 1280, 4, 0);
	job.compose = (struct v4l2_rect){ 0, 256, 640, 640 };
	job.dst.stride[0] = 0x01000000U;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	KUNIT_EXPECT_EQ(test, msr23_build(&job, img, &out), -EINVAL);

	job = (struct msr23_job){};
	msr23_pic(&job.src, V4L2_PIX_FMT_NV12, 640, 640, 1, 1);
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV12, 1280, 1280, 1, 1);
	job.compose = (struct v4l2_rect){ 64, 512, 640, 640 };
	job.dst.stride[1] = 0x01000000U;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	KUNIT_EXPECT_EQ(test, msr23_build(&job, img, &out), -EINVAL);

	/* Partial rectangles with width == 0 must not silently become whole-picture. */
	job = (struct msr23_job){};
	msr23_pic(&job.src, V4L2_PIX_FMT_NV12, 640, 480, 1, 1);
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV12, 640, 480, 1, 1);
	job.crop = (struct v4l2_rect){ -4, 0, 0, 100 };
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	job.crop = (struct v4l2_rect){ 100, 50, 0, 0 };
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	job.crop = (struct v4l2_rect){};
	job.compose = (struct v4l2_rect){ 0, 0, 0, 32 };
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
	job.compose = (struct v4l2_rect){};
	KUNIT_EXPECT_EQ(test, msr23_check(&job), 0);

	/* NULL pointers must return -EINVAL rather than dereferencing. */
	KUNIT_EXPECT_EQ(test, msr23_check(NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, msr23_build(NULL, img, &out), -EINVAL);
	KUNIT_EXPECT_EQ(test, msr23_build(&job, NULL, &out), -EINVAL);
	KUNIT_EXPECT_EQ(test, msr23_build(&job, img, NULL), -EINVAL);
}

/*
 * Direct-MMIO asc_job_build() must validate linear and lossless plane strides,
 * reject 32-bit stride/lossless geometry overflows, and reject odd dimensions
 * on 4:2:0 subsampled formats while accepting valid boundary inputs.
 */
static void asc_test_job_stride_and_align_bounds(struct kunit *test)
{
	struct asc_reg *w = kunit_kcalloc(test, ASC_JOB_MAX_WRITES, sizeof(*w), GFP_KERNEL);
	const struct asc_format *argb = asc_find_format(V4L2_PIX_FMT_ARGB32);
	const struct asc_format *nv12 = asc_find_format(V4L2_PIX_FMT_NV12);
	const struct asc_format *p010 = asc_find_format(V4L2_PIX_FMT_P010);
	const struct asc_format *l8v0 = asc_find_format(V4L2_PIX_FMT_APPLE_L8V0);
	struct asc_lossless_geom g;
	struct asc_job job;

	KUNIT_ASSERT_NOT_NULL(test, w);
	KUNIT_ASSERT_NOT_NULL(test, argb);
	KUNIT_ASSERT_NOT_NULL(test, nv12);
	KUNIT_ASSERT_NOT_NULL(test, p010);
	KUNIT_ASSERT_NOT_NULL(test, l8v0);

	/* Positive boundary control: exact row bytes and odd 1:1 RGB dimensions. */
	job = (struct asc_job){
		.src = { .fmt = argb, .width = 641, .height = 481, .stride = { 641 * 4 } },
		.dst = { .fmt = argb, .width = 641, .height = 481, .stride = { 641 * 4 } },
	};
	KUNIT_EXPECT_GT(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), 0);

	/* Zero or undersized linear RGB strides on src or dst must be rejected. */
	job.src.stride[0] = 0;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	job.src.stride[0] = 641 * 4 - 1;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	job.src.stride[0] = 641 * 4;
	job.dst.stride[0] = 0;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	job.dst.stride[0] = 641 * 4 - 1;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);

	/* 32-bit width * bpp overflow must not wrap and pass stride checks. */
	job = (struct asc_job){
		.src = { .fmt = argb, .width = 0x40000001U, .height = 4, .stride = { 4 } },
		.dst = { .fmt = argb, .width = 0x40000001U, .height = 4, .stride = { 4 } },
	};
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);

	/* NV12: exact luma/chroma strides succeed; undersized or odd dims fail. */
	job = (struct asc_job){
		.src = { .fmt = nv12, .width = 640, .height = 480, .stride = { 640, 640 } },
		.dst = { .fmt = nv12, .width = 640, .height = 480, .stride = { 640, 640 } },
	};
	KUNIT_EXPECT_GT(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), 0);
	job.src.stride[0] = 639;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	job.src.stride[0] = 640;
	job.src.stride[1] = 639;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	job.src.stride[1] = 640;
	job.dst.stride[1] = 0;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	job.dst.stride[1] = 640;

	/* Odd subsampled width/height (including 1px -> 0 chroma) must fail. */
	job.src.width = 641;
	job.src.stride[0] = 642;
	job.src.stride[1] = 642;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	job.src.width = 640;
	job.dst.height = 481;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	job = (struct asc_job){
		.src = { .fmt = nv12, .width = 1, .height = 2, .stride = { 16, 16 } },
		.dst = { .fmt = nv12, .width = 2, .height = 2, .stride = { 16, 16 } },
	};
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);

	/* P010: 16-bit samples need 2 * width bytes on both planes. */
	job = (struct asc_job){
		.src = { .fmt = p010, .width = 640, .height = 480, .stride = { 1280, 1280 } },
		.dst = { .fmt = p010, .width = 640, .height = 480, .stride = { 1280, 1280 } },
	};
	KUNIT_EXPECT_GT(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), 0);
	job.src.stride[0] = 1279;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	job.src.stride[0] = 1280;
	job.dst.stride[1] = 1279;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);

	/* Lossless L8V0: tile-row pitches must cover y_pitch and c_pitch, no u32 wrap. */
	asc_lossless_geom(1920, 1080, &g);
	job = (struct asc_job){
		.src = { .fmt = nv12, .width = 1920, .height = 1080, .stride = { 1920, 1920 } },
		.dst = { .fmt = l8v0, .width = 1920, .height = 1080,
			 .stride = { g.y_pitch, g.c_pitch } },
	};
	KUNIT_EXPECT_GT(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), 0);
	job.dst.stride[0] = g.y_pitch - 1;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	job.dst.stride[0] = g.y_pitch;
	job.dst.stride[1] = g.c_pitch - 1;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	job = (struct asc_job){
		.src = { .fmt = l8v0, .width = 65536, .height = 65536,
			 .stride = { U32_MAX, U32_MAX } },
		.dst = { .fmt = l8v0, .width = 65536, .height = 65536,
			 .stride = { U32_MAX, U32_MAX } },
	};
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);

	/* NULL pointers must return -EINVAL rather than dereferencing. */
	job = (struct asc_job){
		.src = { .fmt = argb, .width = 64, .height = 64, .stride = { 256 } },
		.dst = { .fmt = argb, .width = 64, .height = 64, .stride = { 256 } },
	};
	KUNIT_EXPECT_EQ(test, asc_job_build(NULL, w, ASC_JOB_MAX_WRITES), -EINVAL);
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, NULL, 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, NULL, 0), -ENOSPC);
	KUNIT_EXPECT_EQ(test, asc_csc_compute(V4L2_YCBCR_ENC_709,
					      V4L2_QUANTIZATION_LIM_RANGE, true, NULL), -EINVAL);
	asc_lossless_geom(1920, 1080, NULL);
}

static void asc_test_fill_al8v_yuv_colorimetry(struct kunit *test)
{
	static const u32 dst_fmts[] = {
		V4L2_PIX_FMT_NV12,
		V4L2_PIX_FMT_NV12M,
		V4L2_PIX_FMT_P010,
	};
	struct v4l2_pix_format_mplane ref, pix;
	unsigned int i;

	/* AL8V (BT.601 + FULL) -> NV12/NV12M/P010 preserves YUV colorimetry. */
	for (i = 0; i < ARRAY_SIZE(dst_fmts); i++) {
		ref = (struct v4l2_pix_format_mplane){
			.width = 640,
			.height = 360,
			.pixelformat = V4L2_PIX_FMT_APPLE_L8V0,
			.colorspace = V4L2_COLORSPACE_SMPTE170M,
			.ycbcr_enc = V4L2_YCBCR_ENC_601,
			.quantization = V4L2_QUANTIZATION_FULL_RANGE,
		};
		pix = (struct v4l2_pix_format_mplane){
			.width = 640,
			.height = 360,
			.pixelformat = dst_fmts[i],
		};
		KUNIT_ASSERT_EQ(test,
				asc_fill_fmt_kunit(&pix, &ref, V4L2_PIX_FMT_NV12, false),
				0);
		KUNIT_EXPECT_EQ(test, pix.ycbcr_enc, (u8)V4L2_YCBCR_ENC_601);
		KUNIT_EXPECT_EQ(test, pix.quantization, (u8)V4L2_QUANTIZATION_FULL_RANGE);
	}

	/* AL8V (BT.2020 + FULL) -> NV12/NV12M/P010 preserves BT.2020 + FULL. */
	for (i = 0; i < ARRAY_SIZE(dst_fmts); i++) {
		ref = (struct v4l2_pix_format_mplane){
			.width = 640,
			.height = 360,
			.pixelformat = V4L2_PIX_FMT_APPLE_L8V0,
			.colorspace = V4L2_COLORSPACE_REC709,
			.ycbcr_enc = V4L2_YCBCR_ENC_BT2020,
			.quantization = V4L2_QUANTIZATION_FULL_RANGE,
		};
		pix = (struct v4l2_pix_format_mplane){
			.width = 640,
			.height = 360,
			.pixelformat = dst_fmts[i],
		};
		KUNIT_ASSERT_EQ(test,
				asc_fill_fmt_kunit(&pix, &ref, V4L2_PIX_FMT_NV12, false),
				0);
		KUNIT_EXPECT_EQ(test, pix.ycbcr_enc, (u8)V4L2_YCBCR_ENC_BT2020);
		KUNIT_EXPECT_EQ(test, pix.quantization, (u8)V4L2_QUANTIZATION_FULL_RANGE);
	}

	/* RGB source must not overwrite explicit destination YUV colorimetry. */
	ref = (struct v4l2_pix_format_mplane){
		.width = 640,
		.height = 360,
		.pixelformat = V4L2_PIX_FMT_ARGB32,
		.colorspace = V4L2_COLORSPACE_REC709,
		.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
	};
	pix = (struct v4l2_pix_format_mplane){
		.width = 640,
		.height = 360,
		.pixelformat = V4L2_PIX_FMT_NV12,
		.ycbcr_enc = V4L2_YCBCR_ENC_601,
		.quantization = V4L2_QUANTIZATION_LIM_RANGE,
	};
	KUNIT_ASSERT_EQ(test,
			asc_fill_fmt_kunit(&pix, &ref, V4L2_PIX_FMT_NV12, false),
			0);
	KUNIT_EXPECT_EQ(test, pix.ycbcr_enc, (u8)V4L2_YCBCR_ENC_601);
	KUNIT_EXPECT_EQ(test, pix.quantization, (u8)V4L2_QUANTIZATION_LIM_RANGE);
}

/* MSR23 lossless 4:2:0 (AL8V): format words, tile pitches, negotiation, and rejects. */
static void asc_test_msr23_lossless(struct kunit *test)
{
	u32 *img = kunit_kzalloc(test, MSR23_IMG_LEN, GFP_KERNEL);
	struct v4l2_pix_format_mplane pix, ref;
	struct asc_lossless_geom g;
	struct msr23_job job = {};
	struct msr23_built out;

	KUNIT_ASSERT_NOT_NULL(test, img);
	KUNIT_EXPECT_TRUE(test, msr23_format_ok(V4L2_PIX_FMT_APPLE_L8V0));

	/* fw_fronted (MSR23/MSR24) negotiates AL8V with its single-plane lossless geometry. */
	asc_lossless_geom(1920, 1080, &g);
	pix = (struct v4l2_pix_format_mplane){
		.width = 1920,
		.height = 1080,
		.pixelformat = V4L2_PIX_FMT_APPLE_L8V0,
	};
	KUNIT_ASSERT_EQ(test, asc_fill_fmt_kunit(&pix, NULL, V4L2_PIX_FMT_NV12, true), 0);
	KUNIT_EXPECT_EQ(test, pix.pixelformat, (u32)V4L2_PIX_FMT_APPLE_L8V0);
	KUNIT_EXPECT_EQ(test, pix.num_planes, (u8)1);
	KUNIT_EXPECT_EQ(test, pix.plane_fmt[0].bytesperline, g.y_pitch);
	KUNIT_EXPECT_EQ(test, pix.plane_fmt[0].sizeimage, g.bytes);

	/* AL8V -> NV12 colorimetry propagation on fw_fronted. */
	ref = (struct v4l2_pix_format_mplane){
		.width = 1920,
		.height = 1080,
		.pixelformat = V4L2_PIX_FMT_APPLE_L8V0,
		.colorspace = V4L2_COLORSPACE_REC709,
		.ycbcr_enc = V4L2_YCBCR_ENC_601,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
	};
	pix = (struct v4l2_pix_format_mplane){
		.width = 1920,
		.height = 1080,
		.pixelformat = V4L2_PIX_FMT_NV12,
	};
	KUNIT_ASSERT_EQ(test, asc_fill_fmt_kunit(&pix, &ref, V4L2_PIX_FMT_NV12, true), 0);
	KUNIT_EXPECT_EQ(test, pix.ycbcr_enc, (u8)V4L2_YCBCR_ENC_601);
	KUNIT_EXPECT_EQ(test, pix.quantization, (u8)V4L2_QUANTIZATION_FULL_RANGE);

	/* NV12 -> AL8V (1080p): WDMA lossless format words and tile pitches. */
	msr23_pic(&job.src, V4L2_PIX_FMT_NV12, 1920, 1080, 1, 1);
	job.dst = (struct msr23_pic){
		.fourcc = V4L2_PIX_FMT_APPLE_L8V0,
		.width = 1920,
		.height = 1080,
		.stride = { g.y_pitch, g.c_pitch },
	};
	KUNIT_ASSERT_EQ(test, msr23_build(&job, img, &out), 0);
	KUNIT_EXPECT_EQ(test, out.planes[0], (u8)2);
	KUNIT_EXPECT_EQ(test, out.planes[1], (u8)2);
	KUNIT_EXPECT_EQ(test, out.dst_off[0], 0U);
	KUNIT_EXPECT_EQ(test, out.dst_off[1], 0U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x4), 0x1U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x8), 0x6U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B14 + 0x4), 0x8078U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B14 + 0x8), 0x8046U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B14 + 0xc), 0x8040U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B14 + 0x40), g.y_pitch);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B14 + 0x44), g.c_pitch);

	/* AL8V -> NV12 (1080p): RDMA lossless format words (including unused slots 2 and 3). */
	memset(img, 0, MSR23_IMG_LEN);
	job.src = job.dst;
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV12, 1920, 1080, 1, 1);
	KUNIT_ASSERT_EQ(test, msr23_build(&job, img, &out), 0);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x4), 0x78U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x8), 0x46U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0xc), 0x40U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x10), 0x40U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x58), g.y_pitch);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x5c), g.c_pitch);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B14 + 0x4), 0x8001U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B14 + 0x8), 0x8006U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B14 + 0xc), 0x8000U);

	/* AL8V source crop: RDMA region registers carry the crop; pointers stay at base. */
	memset(img, 0, MSR23_IMG_LEN);
	msr23_pic(&job.dst, V4L2_PIX_FMT_NV12, 960, 540, 1, 1);
	job.crop = (struct v4l2_rect){ 100, 50, 960, 540 };
	KUNIT_ASSERT_EQ(test, msr23_build(&job, img, &out), 0);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x4), 0x78U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x8), 0x46U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x58), g.y_pitch);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x5c), g.c_pitch);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x68), 50U << 16 | 100U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x6c), 25U << 16 | 50U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x7c), 960U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0x80), 540U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0xb4), 1920U);
	KUNIT_EXPECT_EQ(test, msr23_word(img, MSR23_B1 + 0xc4), 1080U);
	job.crop = (struct v4l2_rect){};

	/* Wrong lossless stride is rejected. */
	job.src.stride[0] = 1920;
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);

	/* Partial compose into a lossless destination is rejected. */
	job = (struct msr23_job){};
	msr23_pic(&job.src, V4L2_PIX_FMT_NV12, 1280, 720, 1, 1);
	job.dst = (struct msr23_pic){
		.fourcc = V4L2_PIX_FMT_APPLE_L8V0,
		.width = 1920,
		.height = 1080,
		.stride = { g.y_pitch, g.c_pitch },
	};
	job.compose = (struct v4l2_rect){ 0, 0, 1280, 720 };
	KUNIT_EXPECT_EQ(test, msr23_check(&job), -EINVAL);
}

static void t_expect_reg(struct kunit *test, const struct asc_reg *w, int n,
			 u32 off, u32 val)
{
	bool found;
	u32 got = t_final(w, n, off, &found);

	KUNIT_EXPECT_TRUE_MSG(test, found, "register %#x not written", off);
	KUNIT_EXPECT_EQ_MSG(test, got, val, "register %#x", off);
}

static void asc_test_job_msr10(struct kunit *test)
{
	struct asc_reg *w = kunit_kcalloc(test, ASC_JOB_MAX_WRITES, sizeof(*w), GFP_KERNEL);
	struct asc_lossless_geom g;
	struct asc_csc csc;
	struct asc_job job = {};
	bool found;
	u32 off;
	int n;

	KUNIT_ASSERT_NOT_NULL(test, w);
	KUNIT_ASSERT_EQ(test, asc_csc_compute(V4L2_YCBCR_ENC_709,
					      V4L2_QUANTIZATION_LIM_RANGE, true, &csc), 0);

	/* NV12 BT.709 -> ARGB32 (640x480, 1:1): 32-bit DMA layout shifted vs MSR12+. */
	job = (struct asc_job){
		.src = {
			.fmt = asc_find_format(V4L2_PIX_FMT_NV12M),
			.width = 640, .height = 480,
			.dva = { 0xffc00000U, 0xffc4b000U },
			.stride = { 640, 640 },
		},
		.dst = {
			.fmt = asc_find_format(V4L2_PIX_FMT_ARGB32),
			.width = 640, .height = 480,
			.dva = { 0xffa00000U },
			.stride = { 640 * 4 },
		},
		.csc = &csc,
		.transform_id = 0x14,
		.msr10 = true,
	};
	n = asc_job_build(&job, w, ASC_JOB_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_EXPECT_EQ(test, w[n - 1].off, ASC_START);
	KUNIT_EXPECT_EQ(test, w[n - 1].val, 1U);
	KUNIT_EXPECT_EQ(test, w[n - 2].off, ASC_PRE_START);

	/* RDMA registers shifted -0x24 relative to MSR12+. */
	t_expect_reg(test, w, n, 0x180, 0xc);
	t_expect_reg(test, w, n, 0x184, 0x1);
	t_expect_reg(test, w, n, 0x188, 0x6);
	t_expect_reg(test, w, n, 0x18c, 0x0);
	t_expect_reg(test, w, n, 0x190, 0x0);
	t_expect_reg(test, w, n, 0x194, 0xffc00000);
	t_expect_reg(test, w, n, 0x198, 0xffc4b000);
	t_expect_reg(test, w, n, 0x1b4, 640);
	t_expect_reg(test, w, n, 0x1b8, 640);
	t_expect_reg(test, w, n, 0x1c4, 0);
	t_expect_reg(test, w, n, 0x1c8, 0);
	t_expect_reg(test, w, n, 0x1cc, 0);
	t_expect_reg(test, w, n, 0x1d4, 0x03000102);
	t_expect_reg(test, w, n, 0x1d8, 640);
	t_expect_reg(test, w, n, 0x1dc, 480);
	t_expect_reg(test, w, n, 0x1e0, 0x0007d311);
	t_expect_reg(test, w, n, 0x1f0, 0x00000707);
	t_expect_reg(test, w, n, 0x200, 0x00000020);
	t_expect_reg(test, w, n, 0x210, 640);
	t_expect_reg(test, w, n, 0x214, 320);
	t_expect_reg(test, w, n, 0x218, 640);
	t_expect_reg(test, w, n, 0x220, 480);
	t_expect_reg(test, w, n, 0x224, 240);
	t_expect_reg(test, w, n, 0x228, 480);

	/* WDMA registers shifted -0x18 relative to MSR12+, with bit 11 set. */
	t_expect_reg(test, w, n, 0x280, 0x1);
	t_expect_reg(test, w, n, 0x284, 0x081e);
	t_expect_reg(test, w, n, 0x288, 0x0800);
	t_expect_reg(test, w, n, 0x28c, 0x0800);
	t_expect_reg(test, w, n, 0x290, 0xffa00000);
	t_expect_reg(test, w, n, 0x294, 0);
	t_expect_reg(test, w, n, 0x298, 0);
	t_expect_reg(test, w, n, 0x2a8, 2560);
	t_expect_reg(test, w, n, 0x2ac, 0);
	t_expect_reg(test, w, n, 0x2b0, 0);
	t_expect_reg(test, w, n, 0x2b4, 0);
	t_expect_reg(test, w, n, 0x2b8, 0);
	t_expect_reg(test, w, n, 0x2bc, 0);
	t_expect_reg(test, w, n, 0x2c0, 0x03020100);
	t_expect_reg(test, w, n, 0x2c4, 640);
	t_expect_reg(test, w, n, 0x2c8, 480);
	t_expect_reg(test, w, n, 0x2cc, 0x000ac211);
	t_expect_reg(test, w, n, 0x2d8, 0x0c0ac207);
	t_expect_reg(test, w, n, 0x2e4, 0x04000620);
	t_expect_reg(test, w, n, 0x2f0, 640);
	t_expect_reg(test, w, n, 0x2f4, 640);
	t_expect_reg(test, w, n, 0x2f8, 640);
	t_expect_reg(test, w, n, 0x2fc, 480);
	t_expect_reg(test, w, n, 0x300, 480);
	t_expect_reg(test, w, n, 0x304, 480);

	/* MSR12+-only DMA tail and MSR20-only registers must not be written. */
	for (off = 0x22c; off <= 0x254; off += 4) {
		t_final(w, n, off, &found);
		KUNIT_EXPECT_FALSE_MSG(test, found, "MSR10 wrote MSR12+ RDMA reg %#x", off);
	}
	for (off = 0x308; off <= 0x31c; off += 4) {
		t_final(w, n, off, &found);
		KUNIT_EXPECT_FALSE_MSG(test, found, "MSR10 wrote MSR12+ WDMA reg %#x", off);
	}
	t_final(w, n, 0x2e300, &found);
	KUNIT_EXPECT_FALSE(test, found);
	t_final(w, n, 0x2e318, &found);
	KUNIT_EXPECT_FALSE(test, found);

	/* 1-plane RGB -> RGB writes 3 plane/stride slots per side in 32-bit layout. */
	job.src = (struct asc_image){
		.fmt = asc_find_format(V4L2_PIX_FMT_ARGB32),
		.width = 640, .height = 480,
		.dva = { 0xffc00000U },
		.stride = { 2560 },
	};
	job.csc = NULL;
	n = asc_job_build(&job, w, ASC_JOB_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	t_expect_reg(test, w, n, 0x194, 0xffc00000);
	t_expect_reg(test, w, n, 0x198, 0);
	t_expect_reg(test, w, n, 0x19c, 0);
	t_expect_reg(test, w, n, 0x1b4, 2560);
	t_expect_reg(test, w, n, 0x1b8, 0);
	t_expect_reg(test, w, n, 0x1bc, 0);

	/* NV12 <-> AL8V lossless on MSR10 uses 32-bit metadata slots (0x1a4 / 0x29c). */
	asc_lossless_geom(1920, 1080, &g);
	{
		const u32 lin = 0xf0000000U, cmp = 0xf1000000U;
		struct asc_image nv12 = {
			.fmt = asc_find_format(V4L2_PIX_FMT_NV12),
			.width = 1920, .height = 1080,
			.dva = { lin, lin + 1920 * 1080 },
			.stride = { 1920, 1920 },
		};
		struct asc_image l8 = {
			.fmt = asc_find_format(V4L2_PIX_FMT_APPLE_L8V0),
			.width = 1920, .height = 1080,
			.dva = { cmp, cmp + g.c },
			.meta = { cmp + g.y_meta, cmp + g.c_meta },
			.stride = { g.y_pitch, g.c_pitch },
		};

		job = (struct asc_job){ .src = nv12, .dst = l8, .msr10 = true };
		n = asc_job_build(&job, w, ASC_JOB_MAX_WRITES);
		KUNIT_ASSERT_GT(test, n, 0);
		t_expect_reg(test, w, n, 0x284, 0x0878);
		t_expect_reg(test, w, n, 0x288, 0x0846);
		t_expect_reg(test, w, n, 0x28c, 0x0840);
		t_expect_reg(test, w, n, 0x290, cmp);
		t_expect_reg(test, w, n, 0x294, cmp + g.c);
		t_expect_reg(test, w, n, 0x29c, cmp + g.y_meta);
		t_expect_reg(test, w, n, 0x2a0, cmp + g.c_meta);
		t_expect_reg(test, w, n, 0x2a8, g.y_pitch);
		t_expect_reg(test, w, n, 0x2ac, g.c_pitch);

		/* Lossless destination metadata above 32 bits is rejected on MSR10. */
		job.dst.meta[1] = 0x100000000ULL;
		KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);

		job = (struct asc_job){ .src = l8, .dst = nv12, .msr10 = true };
		n = asc_job_build(&job, w, ASC_JOB_MAX_WRITES);
		KUNIT_ASSERT_GT(test, n, 0);
		t_expect_reg(test, w, n, 0x184, 0x78);
		t_expect_reg(test, w, n, 0x188, 0x46);
		t_expect_reg(test, w, n, 0x18c, 0x40);
		t_expect_reg(test, w, n, 0x190, 0x40);
		t_expect_reg(test, w, n, 0x194, cmp);
		t_expect_reg(test, w, n, 0x198, cmp + g.c);
		t_expect_reg(test, w, n, 0x1a4, cmp + g.y_meta);
		t_expect_reg(test, w, n, 0x1a8, cmp + g.c_meta);
		t_expect_reg(test, w, n, 0x1b4, g.y_pitch);
		t_expect_reg(test, w, n, 0x1b8, g.c_pitch);

		/* Lossless source metadata above 32 bits is rejected on MSR10. */
		job.src.meta[0] = 0x100000000ULL;
		KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	}

	/* Scaled NV12 1080p -> 720p on MSR10. */
	job = (struct asc_job){
		.src = {
			.fmt = asc_find_format(V4L2_PIX_FMT_NV12),
			.width = 1920, .height = 1080,
			.dva = { 0xf0000000U, 0xf0200000U },
			.stride = { 1920, 1920 },
		},
		.dst = {
			.fmt = asc_find_format(V4L2_PIX_FMT_NV12),
			.width = 1280, .height = 720,
			.dva = { 0xf1000000U, 0xf1100000U },
			.stride = { 1280, 1280 },
		},
		.msr10 = true,
	};
	n = asc_job_build(&job, w, ASC_JOB_MAX_WRITES);
	KUNIT_ASSERT_GT(test, n, 0);
	t_expect_reg(test, w, n, 0x1d8, 1920);
	t_expect_reg(test, w, n, 0x1dc, 1080);
	t_expect_reg(test, w, n, 0x2c4, 1280);
	t_expect_reg(test, w, n, 0x2c8, 720);
	t_expect_reg(test, w, n, 0x1000, 0x1e3);
	t_expect_reg(test, w, n, 0x2000, 0x1e3);
	t_expect_reg(test, w, n, 0x100c, 0x600000);
	t_expect_reg(test, w, n, 0x200c, 0x600000);

	/* Contradictory flags and 64-bit plane DVAs are rejected on MSR10. */
	job.msr20 = true;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	job.msr20 = false;
	job.src.dva[0] = 0x100000000ULL;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	job.src.dva[0] = 0xf0000000U;
	job.src.dva[1] = 0x100000000ULL;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
	job.src.dva[1] = 0xf0200000U;
	job.dst.dva[0] = 0x100000000ULL;
	KUNIT_EXPECT_EQ(test, asc_job_build(&job, w, ASC_JOB_MAX_WRITES), -EINVAL);
}

struct asc_test_obs {
	struct device *dev;
	struct apple_scaler *asc;
	struct apple_scaler_ctx *next_ctx;
	struct apple_scaler_ctx *finished_ctx;
	struct apple_scaler_ctx *wd_saw_active;
	unsigned int submits;
	bool wd_pending_at_submit;
	struct apple_scaler_ctx *active_at_submit;
	unsigned int resets;
	int reset_err;
	int irq_depth;
	int irq_depth_at_reset;
	int irq_depth_at_complete;
	unsigned int disable_irqs;
	unsigned int enable_irqs;
	unsigned int frees;
	unsigned int finishes;
	int finish_err;
	bool finish_powered_off;
	bool suspended_at_complete;
	unsigned int restarts;
	bool restart_fail;
	unsigned int msr_runs;
	int msr_run_err;
	bool msr_run_fault;
	bool active_at_run;
	bool started_at_run;
	bool wd_busy_at_complete;
	unsigned int finishes_before_wd_exit;
	struct completion wd_entered;
	struct completion wd_release;
	work_func_t orig_wd_func;
};

static struct asc_test_obs *asc_test_blocking_obs;

static void asc_test_blocking_watchdog(struct work_struct *work)
{
	struct asc_test_obs *obs = asc_test_blocking_obs;

	complete(&obs->wd_entered);
	wait_for_completion_timeout(&obs->wd_release, msecs_to_jiffies(2000));
	obs->wd_saw_active = asc_kunit_get_active(obs->asc);
	if (!obs->wd_saw_active)
		obs->orig_wd_func(work);
}

static int asc_test_wd_releaser(void *data)
{
	struct asc_test_obs *obs = data;

	msleep(30);
	obs->finishes_before_wd_exit = READ_ONCE(obs->finishes);
	complete(&obs->wd_release);
	return 0;
}

static void asc_test_stub_submit_regs(struct apple_scaler *asc, int n)
{
	struct kunit *test = kunit_get_current_test();
	struct asc_test_obs *obs = test ? test->priv : NULL;

	if (!obs)
		return;
	obs->submits++;
	obs->wd_pending_at_submit = delayed_work_pending(asc_kunit_watchdog(asc));
	obs->active_at_submit = asc_kunit_active_unlocked(asc);
}

static int asc_test_stub_reset_engine(struct apple_scaler *asc)
{
	struct kunit *test = kunit_get_current_test();
	struct asc_test_obs *obs = test ? test->priv : NULL;

	if (!obs)
		return 0;
	obs->resets++;
	obs->irq_depth_at_reset = obs->irq_depth;
	return obs->reset_err;
}

static void asc_test_stub_disable_irq(struct apple_scaler *asc)
{
	struct kunit *test = kunit_get_current_test();
	struct asc_test_obs *obs = test ? test->priv : NULL;

	if (!obs)
		return;
	obs->disable_irqs++;
	obs->irq_depth++;
}

static void asc_test_stub_enable_irq(struct apple_scaler *asc)
{
	struct kunit *test = kunit_get_current_test();
	struct asc_test_obs *obs = test ? test->priv : NULL;

	if (!obs)
		return;
	obs->enable_irqs++;
	obs->irq_depth--;
}

static void asc_test_stub_free(struct v4l2_device *v4l2_dev)
{
	struct kunit *test = kunit_get_current_test();
	struct asc_test_obs *obs = test ? test->priv : NULL;

	if (obs)
		obs->frees++;
}

static void asc_test_stub_complete(struct apple_scaler *asc,
				   struct apple_scaler_ctx *ctx, int err,
				   bool powered_off)
{
	struct kunit *test = kunit_get_current_test();
	struct asc_test_obs *obs = test ? test->priv : NULL;

	if (!obs)
		return;
	obs->irq_depth_at_complete = obs->irq_depth;
	obs->wd_busy_at_complete = work_busy(&asc_kunit_watchdog(asc)->work) != 0;
	obs->finished_ctx = ctx;
	obs->finish_err = err;
	obs->finish_powered_off = powered_off;
	WRITE_ONCE(obs->finishes, obs->finishes + 1);
	if (obs->next_ctx)
		asc_kunit_set_active(asc, obs->next_ctx);
}

static void asc_test_free_dev_action(void *data)
{
	asc_kunit_free_dev(data);
}

static void asc_test_release_m2m_action(void *data)
{
	v4l2_m2m_release(data);
}

static void asc_test_release_m2m_ctx_action(void *data)
{
	v4l2_m2m_ctx_release(data);
}

static void asc_test_pm_disable_action(void *data)
{
	pm_runtime_disable(data);
}

static void *asc_test_mem_cookie(struct vb2_buffer *vb, void *buf_priv)
{
	return buf_priv;
}

static const struct vb2_mem_ops asc_test_mem_ops = {
	.cookie = asc_test_mem_cookie,
};

static int asc_test_queue_setup(struct vb2_queue *q, unsigned int *nbufs,
				unsigned int *nplanes, unsigned int sizes[],
				struct device *alloc_devs[])
{
	return 0;
}

static void asc_test_buf_queue(struct vb2_buffer *vb)
{
}

static const struct vb2_ops asc_test_vb2_ops = {
	.queue_setup = asc_test_queue_setup,
	.buf_queue = asc_test_buf_queue,
};

struct asc_test_m2m_priv {
	struct device *dev;
	struct mutex lock;	/* serialises test vb2 queues */
	struct v4l2_m2m_dev *m2m_dev;
	struct v4l2_m2m_ctx *m2m_ctx;
	unsigned int pending;
	unsigned int run_count;
	bool hold_job;
};

static int asc_test_queue_init(void *priv, struct vb2_queue *src,
			       struct vb2_queue *dst)
{
	struct asc_test_m2m_priv *p = priv;
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src->io_modes = VB2_MMAP;
	src->drv_priv = p;
	src->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src->ops = &asc_test_vb2_ops;
	src->mem_ops = &asc_test_mem_ops;
	src->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src->lock = &p->lock;
	src->dev = p->dev;
	ret = vb2_queue_init(src);
	if (ret)
		return ret;

	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst->io_modes = VB2_MMAP;
	dst->drv_priv = p;
	dst->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst->ops = &asc_test_vb2_ops;
	dst->mem_ops = &asc_test_mem_ops;
	dst->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst->lock = &p->lock;
	dst->dev = p->dev;
	return vb2_queue_init(dst);
}

static int asc_test_m2m_job_ready(void *priv)
{
	struct asc_test_m2m_priv *p = priv;

	return p->pending > 0;
}

static void asc_test_m2m_run(void *priv)
{
	struct asc_test_m2m_priv *p = priv;

	p->pending--;
	p->run_count++;
	if (p->hold_job)
		return;
	v4l2_m2m_job_finish(p->m2m_dev, p->m2m_ctx);
}

static const struct v4l2_m2m_ops asc_test_hold_m2m_ops = {
	.device_run = asc_test_m2m_run,
	.job_ready = asc_test_m2m_job_ready,
};

struct asc_test_job_finisher_arg {
	struct v4l2_m2m_dev *m2m;
	struct v4l2_m2m_ctx *m2m_ctx;
	unsigned int delay_ms;
};

static int asc_test_job_finisher(void *data)
{
	struct asc_test_job_finisher_arg *arg = data;

	msleep(arg->delay_ms);
	v4l2_m2m_job_finish(arg->m2m, arg->m2m_ctx);
	return 0;
}

static void asc_test_noop_run(void *priv)
{
}

static const struct v4l2_m2m_ops asc_test_noop_m2m_ops = {
	.device_run = asc_test_noop_run,
};

/* Watchdog must be armed under hw_lock before START registers are written. */
static void asc_test_watchdog_armed_before_start(struct kunit *test)
{
	struct asc_test_obs obs = {};
	struct asc_test_m2m_priv *priv;
	struct v4l2_m2m_buffer *src_buf, *dst_buf;
	struct v4l2_m2m_dev *m2m;
	struct v4l2_m2m_ctx *m2m_ctx;
	struct apple_scaler_ctx *ctx;
	struct apple_scaler *asc;
	struct device *dev;
	dma_addr_t src_dma = 0x10000000, dst_dma = 0x10400000;
	u8 *regs;

	dev = kunit_device_register(test, "asc-wd-arm");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	regs = kunit_kzalloc(test, 0x28000, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	m2m = v4l2_m2m_init(&asc_test_noop_m2m_ops);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, m2m);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_release_m2m_action, m2m), 0);

	priv = kunit_kzalloc(test, sizeof(*priv), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, priv);
	priv->dev = dev;
	mutex_init(&priv->lock);
	m2m_ctx = v4l2_m2m_ctx_init(m2m, priv, asc_test_queue_init);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, m2m_ctx);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_release_m2m_ctx_action,
							m2m_ctx), 0);

	src_buf = kunit_kzalloc(test, sizeof(*src_buf), GFP_KERNEL);
	dst_buf = kunit_kzalloc(test, sizeof(*dst_buf), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, src_buf);
	KUNIT_ASSERT_NOT_NULL(test, dst_buf);
	src_buf->vb.vb2_buf.vb2_queue = v4l2_m2m_get_src_vq(m2m_ctx);
	src_buf->vb.vb2_buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_buf->vb.vb2_buf.num_planes = 1;
	src_buf->vb.vb2_buf.planes[0].mem_priv = &src_dma;
	dst_buf->vb.vb2_buf.vb2_queue = v4l2_m2m_get_dst_vq(m2m_ctx);
	dst_buf->vb.vb2_buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_buf->vb.vb2_buf.num_planes = 1;
	dst_buf->vb.vb2_buf.planes[0].mem_priv = &dst_dma;
	v4l2_m2m_buf_queue(m2m_ctx, &src_buf->vb);
	v4l2_m2m_buf_queue(m2m_ctx, &dst_buf->vb);

	asc = asc_kunit_alloc_dev(dev, m2m, false, (void __iomem *)regs, 0x28000);
	KUNIT_ASSERT_NOT_NULL(test, asc);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_free_dev_action, asc), 0);
	ctx = asc_kunit_alloc_ctx(asc, m2m_ctx);
	KUNIT_ASSERT_NOT_NULL(test, ctx);

	KUNIT_ASSERT_EQ(test, pm_runtime_set_active(dev), 0);
	pm_runtime_enable(dev);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_pm_disable_action, dev), 0);

	test->priv = &obs;
	kunit_activate_static_stub(test, asc_submit_regs, asc_test_stub_submit_regs);
	kunit_activate_static_stub(test, asc_complete, asc_test_stub_complete);

	asc_kunit_device_run(ctx);
	KUNIT_EXPECT_EQ(test, obs.submits, 1U);
	KUNIT_EXPECT_PTR_EQ(test, obs.active_at_submit, ctx);
	KUNIT_EXPECT_TRUE(test, obs.wd_pending_at_submit);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(asc_kunit_watchdog(asc)));

	/* A completion IRQ immediately cancels the armed watchdog. */
	*(u32 *)(regs + ASC_IRQ_STATUS) = ASC_IRQ_DONE;
	KUNIT_EXPECT_EQ(test, asc_kunit_irq(asc), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, obs.finishes, 1U);
	KUNIT_EXPECT_EQ(test, obs.finish_err, 0);
	KUNIT_EXPECT_NULL(test, asc_kunit_get_active(asc));
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(asc_kunit_watchdog(asc)));
	pm_runtime_put_noidle(dev);
}

/* asc_irq() must wait for an in-flight watchdog before completing Job 1. */
static void asc_test_irq_syncs_watchdog_before_finish(struct kunit *test)
{
	struct asc_test_obs obs = {};
	struct apple_scaler_ctx *ctx1, *ctx2;
	struct delayed_work *wd;
	struct apple_scaler *asc;
	struct task_struct *rel;
	struct device *dev;
	u8 *regs;

	dev = kunit_device_register(test, "asc-irq-sync");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	regs = kunit_kzalloc(test, 0x28000, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	asc = asc_kunit_alloc_dev(dev, NULL, false, (void __iomem *)regs, 0x28000);
	KUNIT_ASSERT_NOT_NULL(test, asc);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_free_dev_action, asc), 0);
	ctx1 = asc_kunit_alloc_ctx(asc, NULL);
	ctx2 = asc_kunit_alloc_ctx(asc, NULL);
	KUNIT_ASSERT_NOT_NULL(test, ctx1);
	KUNIT_ASSERT_NOT_NULL(test, ctx2);

	KUNIT_ASSERT_EQ(test, pm_runtime_set_active(dev), 0);
	pm_runtime_enable(dev);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_pm_disable_action, dev), 0);
	pm_runtime_get_noresume(dev);

	init_completion(&obs.wd_entered);
	init_completion(&obs.wd_release);
	obs.asc = asc;
	obs.next_ctx = ctx2;
	wd = asc_kunit_watchdog(asc);
	obs.orig_wd_func = wd->work.func;
	asc_test_blocking_obs = &obs;
	wd->work.func = asc_test_blocking_watchdog;

	test->priv = &obs;
	kunit_activate_static_stub(test, asc_complete, asc_test_stub_complete);

	asc_kunit_set_active(asc, ctx1);
	*(u32 *)(regs + ASC_IRQ_STATUS) = ASC_IRQ_DONE;
	mod_delayed_work(system_percpu_wq, wd, 0);
	KUNIT_ASSERT_NE(test, wait_for_completion_timeout(&obs.wd_entered,
							  msecs_to_jiffies(2000)), 0UL);

	rel = kthread_run(asc_test_wd_releaser, &obs, "asc-wd-rel");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, rel);

	KUNIT_EXPECT_EQ(test, asc_kunit_irq(asc), IRQ_HANDLED);
	flush_delayed_work(wd);
	wd->work.func = obs.orig_wd_func;
	asc_test_blocking_obs = NULL;

	/*
	 * Job 1 must not complete while Job 1's watchdog is still executing,
	 * and Job 2 started on completion must remain active untouched.
	 */
	KUNIT_EXPECT_EQ(test, obs.finishes_before_wd_exit, 0U);
	KUNIT_EXPECT_FALSE(test, obs.wd_busy_at_complete);
	KUNIT_EXPECT_NULL(test, obs.wd_saw_active);
	KUNIT_EXPECT_EQ(test, obs.finishes, 1U);
	KUNIT_EXPECT_PTR_EQ(test, obs.finished_ctx, ctx1);
	KUNIT_EXPECT_PTR_EQ(test, asc_kunit_get_active(asc), ctx2);
	asc_kunit_set_active(asc, NULL);
	pm_runtime_put_noidle(dev);
}

/* asc_watchdog() must re-enable the IRQ line before asc_complete(). */
static void asc_test_watchdog_enables_irq_before_finish(struct kunit *test)
{
	struct asc_test_obs obs = {};
	struct apple_scaler_ctx *ctx;
	struct apple_scaler *asc;
	struct device *dev;
	u8 *regs;

	dev = kunit_device_register(test, "asc-wd-irq");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	regs = kunit_kzalloc(test, 0x28000, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	asc = asc_kunit_alloc_dev(dev, NULL, false, (void __iomem *)regs, 0x28000);
	KUNIT_ASSERT_NOT_NULL(test, asc);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_free_dev_action, asc), 0);
	ctx = asc_kunit_alloc_ctx(asc, NULL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);

	KUNIT_ASSERT_EQ(test, pm_runtime_set_active(dev), 0);
	pm_runtime_enable(dev);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_pm_disable_action, dev), 0);
	pm_runtime_get_noresume(dev);

	test->priv = &obs;
	kunit_activate_static_stub(test, asc_disable_irq, asc_test_stub_disable_irq);
	kunit_activate_static_stub(test, asc_enable_irq, asc_test_stub_enable_irq);
	kunit_activate_static_stub(test, asc_reset_engine, asc_test_stub_reset_engine);
	kunit_activate_static_stub(test, asc_complete, asc_test_stub_complete);

	/* Case 1: engine reset succeeds. */
	asc_kunit_set_active(asc, ctx);
	asc_kunit_run_watchdog(asc);
	KUNIT_EXPECT_EQ(test, obs.disable_irqs, 1U);
	KUNIT_EXPECT_EQ(test, obs.enable_irqs, 1U);
	KUNIT_EXPECT_EQ(test, obs.irq_depth, 0);
	KUNIT_EXPECT_EQ(test, obs.resets, 1U);
	KUNIT_EXPECT_EQ(test, obs.irq_depth_at_reset, 1);
	KUNIT_EXPECT_EQ(test, obs.finishes, 1U);
	KUNIT_EXPECT_EQ(test, obs.finish_err, -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, obs.finish_powered_off);
	KUNIT_EXPECT_EQ(test, obs.irq_depth_at_complete, 0);

	/* Case 2: reset fails and engine is powered off before completion. */
	obs = (struct asc_test_obs){ .reset_err = -ETIMEDOUT };
	asc_kunit_set_active(asc, ctx);
	asc_kunit_run_watchdog(asc);
	KUNIT_EXPECT_EQ(test, obs.disable_irqs, 1U);
	KUNIT_EXPECT_EQ(test, obs.enable_irqs, 1U);
	KUNIT_EXPECT_EQ(test, obs.irq_depth, 0);
	KUNIT_EXPECT_EQ(test, obs.resets, 1U);
	KUNIT_EXPECT_EQ(test, obs.irq_depth_at_reset, 1);
	KUNIT_EXPECT_EQ(test, obs.finishes, 1U);
	KUNIT_EXPECT_EQ(test, obs.finish_err, -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, obs.finish_powered_off);
	KUNIT_EXPECT_EQ(test, obs.irq_depth_at_complete, 0);
}

static int asc_test_stub_force_suspend_fail(struct device *dev)
{
	return -EBUSY;
}

static int asc_test_stub_force_suspend_ok(struct device *dev)
{
	return 0;
}

/*
 * If pm_runtime_force_suspend() fails during system sleep, the PM core does
 * not call asc_resume(). asc_suspend() must still cancel the watchdog and
 * resume m2m_dev so future jobs are not permanently wedged behind QUEUE_PAUSED.
 */
static void asc_test_suspend_error_resumes_m2m(struct kunit *test)
{
	struct asc_test_m2m_priv *priv;
	struct v4l2_m2m_dev *m2m;
	struct apple_scaler *asc;
	struct device *dev;

	dev = kunit_device_register(test, "asc-suspend-err");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	m2m = v4l2_m2m_init(&asc_test_hold_m2m_ops);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, m2m);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_release_m2m_action, m2m), 0);

	priv = kunit_kzalloc(test, sizeof(*priv), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, priv);
	priv->dev = dev;
	priv->m2m_dev = m2m;
	mutex_init(&priv->lock);
	priv->m2m_ctx = v4l2_m2m_ctx_init(m2m, priv, asc_test_queue_init);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, priv->m2m_ctx);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_release_m2m_ctx_action,
							priv->m2m_ctx), 0);

	v4l2_m2m_set_src_buffered(priv->m2m_ctx, true);
	v4l2_m2m_set_dst_buffered(priv->m2m_ctx, true);
	v4l2_m2m_get_src_vq(priv->m2m_ctx)->streaming = 1;
	v4l2_m2m_get_dst_vq(priv->m2m_ctx)->streaming = 1;

	asc = asc_kunit_alloc_dev(dev, m2m, false, NULL, 0);
	KUNIT_ASSERT_NOT_NULL(test, asc);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_free_dev_action, asc), 0);

	mod_delayed_work(system_percpu_wq, asc_kunit_watchdog(asc), msecs_to_jiffies(60000));
	KUNIT_ASSERT_TRUE(test, delayed_work_pending(asc_kunit_watchdog(asc)));

	kunit_activate_static_stub(test, asc_force_suspend, asc_test_stub_force_suspend_fail);
	KUNIT_EXPECT_EQ(test, asc_suspend(dev), -EBUSY);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(asc_kunit_watchdog(asc)));

	priv->pending = 1;
	v4l2_m2m_try_schedule(priv->m2m_ctx);
	KUNIT_EXPECT_EQ(test, priv->run_count, 1U);

	/* Successful suspend keeps m2m_dev paused until resume. */
	kunit_activate_static_stub(test, asc_force_suspend, asc_test_stub_force_suspend_ok);
	KUNIT_EXPECT_EQ(test, asc_suspend(dev), 0);
	priv->pending = 1;
	v4l2_m2m_try_schedule(priv->m2m_ctx);
	KUNIT_EXPECT_EQ(test, priv->run_count, 1U);
	v4l2_m2m_resume(m2m);
	KUNIT_EXPECT_EQ(test, priv->run_count, 2U);
}

static void asc_test_msr23_dummy_work(struct work_struct *work)
{
	msleep(20);
}

static struct dev_pm_domain asc_test_msr23_pm_domain = {
	.ops = {
		.runtime_suspend = asc_runtime_suspend,
		.runtime_resume = asc_runtime_resume,
	},
};

static void asc_test_msr23_pm_cleanup(void *data)
{
	struct device *dev = data;

	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	dev->pm_domain = NULL;
}

static void asc_test_stub_msr23_restart(struct msr23 *m)
{
	struct kunit *test = kunit_get_current_test();
	struct asc_test_obs *obs = test ? test->priv : NULL;

	if (!obs)
		return;
	obs->restarts++;
	asc_kunit_msr23_set_state(obs->asc, true, !obs->restart_fail);
}

static int asc_test_stub_msr23_run(struct msr23 *m, struct apple_scaler_ctx *ctx,
				   struct vb2_buffer *src, struct vb2_buffer *dst)
{
	struct kunit *test = kunit_get_current_test();
	struct asc_test_obs *obs = test ? test->priv : NULL;

	if (!obs)
		return 0;
	obs->msr_runs++;
	obs->active_at_run = pm_runtime_active(obs->dev);
	obs->started_at_run = asc_kunit_msr23_started(obs->asc);
	if (obs->msr_run_fault)
		asc_kunit_msr23_set_state(obs->asc, true, false);
	return obs->msr_run_err;
}

static void asc_test_stub_msr23_complete(struct apple_scaler *asc,
					 struct apple_scaler_ctx *ctx, int err,
					 bool powered_off)
{
	struct kunit *test = kunit_get_current_test();
	struct asc_test_obs *obs = test ? test->priv : NULL;

	if (!obs)
		return;
	obs->finished_ctx = ctx;
	obs->finish_err = err;
	obs->finish_powered_off = powered_off;
	obs->suspended_at_complete = pm_runtime_status_suspended(obs->dev);
	WRITE_ONCE(obs->finishes, obs->finishes + 1);
	if (!powered_off)
		pm_runtime_put_autosuspend(obs->dev);
}

static bool asc_test_wait_rpm_suspended(struct device *dev, unsigned int timeout_ms)
{
	unsigned int waited = 0;

	while (waited < timeout_ms) {
		if (pm_runtime_status_suspended(dev))
			return true;
		msleep(20);
		waited += 20;
	}
	return pm_runtime_status_suspended(dev);
}

/*
 * MSR23 runtime PM lifecycle: probe powers down cleanly without restarting,
 * the first job wakes and restarts the core, back-to-back jobs reuse the warm
 * core, and an idle timeout suspends it so the next job restarts cleanly.
 */
static void asc_test_msr23_rpm_lifecycle(struct kunit *test)
{
	struct asc_test_obs obs = {};
	struct asc_test_m2m_priv *priv;
	struct v4l2_m2m_buffer *src_buf, *dst_buf;
	struct v4l2_m2m_dev *m2m;
	struct v4l2_m2m_ctx *m2m_ctx;
	struct apple_scaler_ctx *ctx;
	struct apple_scaler *asc;
	struct device *dev;

	dev = kunit_device_register(test, "asc-msr23-rpm");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	m2m = v4l2_m2m_init(&asc_test_noop_m2m_ops);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, m2m);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_release_m2m_action, m2m), 0);

	priv = kunit_kzalloc(test, sizeof(*priv), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, priv);
	priv->dev = dev;
	mutex_init(&priv->lock);
	m2m_ctx = v4l2_m2m_ctx_init(m2m, priv, asc_test_queue_init);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, m2m_ctx);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_release_m2m_ctx_action,
							m2m_ctx), 0);

	src_buf = kunit_kzalloc(test, sizeof(*src_buf), GFP_KERNEL);
	dst_buf = kunit_kzalloc(test, sizeof(*dst_buf), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, src_buf);
	KUNIT_ASSERT_NOT_NULL(test, dst_buf);
	src_buf->vb.vb2_buf.vb2_queue = v4l2_m2m_get_src_vq(m2m_ctx);
	src_buf->vb.vb2_buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_buf->vb.vb2_buf.num_planes = 1;
	dst_buf->vb.vb2_buf.vb2_queue = v4l2_m2m_get_dst_vq(m2m_ctx);
	dst_buf->vb.vb2_buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_buf->vb.vb2_buf.num_planes = 1;
	v4l2_m2m_buf_queue(m2m_ctx, &src_buf->vb);
	v4l2_m2m_buf_queue(m2m_ctx, &dst_buf->vb);

	asc = asc_kunit_alloc_dev(dev, m2m, true, NULL, 0);
	KUNIT_ASSERT_NOT_NULL(test, asc);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_free_dev_action, asc), 0);
	KUNIT_ASSERT_NOT_NULL(test, asc_kunit_attach_msr23(asc));
	ctx = asc_kunit_alloc_ctx(asc, m2m_ctx);
	KUNIT_ASSERT_NOT_NULL(test, ctx);

	dev->pm_domain = &asc_test_msr23_pm_domain;
	pm_runtime_set_autosuspend_delay(dev, 50);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_msr23_pm_cleanup, dev), 0);

	obs.dev = dev;
	obs.asc = asc;
	test->priv = &obs;
	kunit_activate_static_stub(test, msr23_restart, asc_test_stub_msr23_restart);
	kunit_activate_static_stub(test, msr23_run, asc_test_stub_msr23_run);
	kunit_activate_static_stub(test, asc_complete, asc_test_stub_msr23_complete);

	/* Probe bring-up (probed == false): resume must not invoke msr23_restart(). */
	KUNIT_ASSERT_EQ(test, pm_runtime_resume_and_get(dev), 0);
	KUNIT_EXPECT_EQ(test, obs.restarts, 0U);
	asc_kunit_msr23_set_state(asc, true, true);
	pm_runtime_put_sync_suspend(dev);
	KUNIT_EXPECT_TRUE(test, pm_runtime_status_suspended(dev));
	KUNIT_EXPECT_FALSE(test, asc_kunit_msr23_started(asc));

	/* Job 1 from suspended: wakes, restarts the core, and stays active for autosuspend. */
	asc_kunit_msr23_run_work(asc, ctx);
	KUNIT_EXPECT_EQ(test, obs.restarts, 1U);
	KUNIT_EXPECT_EQ(test, obs.msr_runs, 1U);
	KUNIT_EXPECT_TRUE(test, obs.active_at_run);
	KUNIT_EXPECT_TRUE(test, obs.started_at_run);
	KUNIT_EXPECT_EQ(test, obs.finishes, 1U);
	KUNIT_EXPECT_EQ(test, obs.finish_err, 0);
	KUNIT_EXPECT_FALSE(test, obs.finish_powered_off);
	KUNIT_EXPECT_TRUE(test, pm_runtime_active(dev));

	/* Job 2 while warm: reuses the running core without restarting. */
	asc_kunit_msr23_run_work(asc, ctx);
	KUNIT_EXPECT_EQ(test, obs.restarts, 1U);
	KUNIT_EXPECT_EQ(test, obs.msr_runs, 2U);
	KUNIT_EXPECT_TRUE(test, obs.active_at_run);
	KUNIT_EXPECT_EQ(test, obs.finish_err, 0);

	/* Idle autosuspend powers the core off; Job 3 restarts it cleanly. */
	KUNIT_ASSERT_TRUE(test, asc_test_wait_rpm_suspended(dev, 1000));
	KUNIT_EXPECT_FALSE(test, asc_kunit_msr23_started(asc));

	asc_kunit_msr23_run_work(asc, ctx);
	KUNIT_EXPECT_EQ(test, obs.restarts, 2U);
	KUNIT_EXPECT_EQ(test, obs.msr_runs, 3U);
	KUNIT_EXPECT_TRUE(test, obs.active_at_run);
	KUNIT_EXPECT_TRUE(test, obs.started_at_run);
	KUNIT_EXPECT_EQ(test, obs.finish_err, 0);
	KUNIT_ASSERT_TRUE(test, asc_test_wait_rpm_suspended(dev, 1000));
}

/*
 * MSR23 failure, system sleep, and unbind PM invariants:
 * - A job that takes the core out of service powers off before completion.
 * - A failed restart returns -EIO and powers off immediately.
 * - System sleep while already runtime-suspended never calls msr23_restart().
 * - System sleep while forced active restarts the core on resume.
 * - Unbind while autosuspend is pending powers off synchronously.
 */
static void asc_test_msr23_rpm_failure_and_sleep(struct kunit *test)
{
	struct asc_test_obs obs = {};
	struct asc_test_m2m_priv *priv;
	struct v4l2_m2m_buffer *src_buf, *dst_buf;
	struct v4l2_m2m_dev *m2m;
	struct v4l2_m2m_ctx *m2m_ctx;
	struct apple_scaler_ctx *ctx;
	struct apple_scaler *asc;
	struct device *dev;

	dev = kunit_device_register(test, "asc-msr23-pm-edge");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	m2m = v4l2_m2m_init(&asc_test_noop_m2m_ops);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, m2m);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_release_m2m_action, m2m), 0);

	priv = kunit_kzalloc(test, sizeof(*priv), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, priv);
	priv->dev = dev;
	mutex_init(&priv->lock);
	m2m_ctx = v4l2_m2m_ctx_init(m2m, priv, asc_test_queue_init);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, m2m_ctx);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_release_m2m_ctx_action,
							m2m_ctx), 0);

	src_buf = kunit_kzalloc(test, sizeof(*src_buf), GFP_KERNEL);
	dst_buf = kunit_kzalloc(test, sizeof(*dst_buf), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, src_buf);
	KUNIT_ASSERT_NOT_NULL(test, dst_buf);
	src_buf->vb.vb2_buf.vb2_queue = v4l2_m2m_get_src_vq(m2m_ctx);
	src_buf->vb.vb2_buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_buf->vb.vb2_buf.num_planes = 1;
	dst_buf->vb.vb2_buf.vb2_queue = v4l2_m2m_get_dst_vq(m2m_ctx);
	dst_buf->vb.vb2_buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_buf->vb.vb2_buf.num_planes = 1;
	v4l2_m2m_buf_queue(m2m_ctx, &src_buf->vb);
	v4l2_m2m_buf_queue(m2m_ctx, &dst_buf->vb);

	asc = asc_kunit_alloc_dev(dev, m2m, true, NULL, 0);
	KUNIT_ASSERT_NOT_NULL(test, asc);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_free_dev_action, asc), 0);
	KUNIT_ASSERT_NOT_NULL(test, asc_kunit_attach_msr23(asc));
	asc_kunit_msr23_set_state(asc, true, false);
	ctx = asc_kunit_alloc_ctx(asc, m2m_ctx);
	KUNIT_ASSERT_NOT_NULL(test, ctx);

	dev->pm_domain = &asc_test_msr23_pm_domain;
	pm_runtime_set_autosuspend_delay(dev, 60000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_msr23_pm_cleanup, dev), 0);

	obs.dev = dev;
	obs.asc = asc;
	test->priv = &obs;
	kunit_activate_static_stub(test, msr23_restart, asc_test_stub_msr23_restart);
	kunit_activate_static_stub(test, msr23_run, asc_test_stub_msr23_run);
	kunit_activate_static_stub(test, asc_complete, asc_test_stub_msr23_complete);

	/* 1. Faulted job: synchronous suspend before asc_complete(). */
	obs.msr_run_fault = true;
	obs.msr_run_err = -ETIMEDOUT;
	asc_kunit_msr23_run_work(asc, ctx);
	KUNIT_EXPECT_EQ(test, obs.restarts, 1U);
	KUNIT_EXPECT_EQ(test, obs.msr_runs, 1U);
	KUNIT_EXPECT_EQ(test, obs.finish_err, -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, obs.finish_powered_off);
	KUNIT_EXPECT_TRUE(test, obs.suspended_at_complete);
	KUNIT_EXPECT_TRUE(test, pm_runtime_status_suspended(dev));
	obs.msr_run_fault = false;
	obs.msr_run_err = 0;

	/* 2. Failed restart on resume: skip msr23_run(), return -EIO, power off. */
	obs.restart_fail = true;
	asc_kunit_msr23_run_work(asc, ctx);
	KUNIT_EXPECT_EQ(test, obs.restarts, 2U);
	KUNIT_EXPECT_EQ(test, obs.msr_runs, 1U);
	KUNIT_EXPECT_EQ(test, obs.finish_err, -EIO);
	KUNIT_EXPECT_TRUE(test, obs.finish_powered_off);
	KUNIT_EXPECT_TRUE(test, obs.suspended_at_complete);
	KUNIT_EXPECT_TRUE(test, pm_runtime_status_suspended(dev));
	obs.restart_fail = false;

	/* 3. System sleep while already runtime-suspended: stays suspended, no restart. */
	pm_runtime_get_noresume(dev);	/* mirrors dpm_prepare() */
	KUNIT_EXPECT_EQ(test, asc_suspend(dev), 0);
	KUNIT_EXPECT_EQ(test, asc_resume(dev), 0);
	pm_runtime_put_noidle(dev);	/* mirrors dpm_complete() */
	KUNIT_EXPECT_EQ(test, obs.restarts, 2U);
	KUNIT_EXPECT_TRUE(test, pm_runtime_status_suspended(dev));

	/* 4. System sleep while forced active (power/control=on): restarts on resume. */
	pm_runtime_forbid(dev);
	KUNIT_EXPECT_EQ(test, obs.restarts, 3U);
	KUNIT_EXPECT_TRUE(test, asc_kunit_msr23_started(asc));
	pm_runtime_get_noresume(dev);	/* mirrors dpm_prepare() */
	KUNIT_EXPECT_EQ(test, asc_suspend(dev), 0);
	KUNIT_EXPECT_FALSE(test, asc_kunit_msr23_started(asc));
	KUNIT_EXPECT_EQ(test, asc_resume(dev), 0);
	pm_runtime_put_noidle(dev);	/* mirrors dpm_complete() */
	KUNIT_EXPECT_EQ(test, obs.restarts, 4U);
	KUNIT_EXPECT_TRUE(test, asc_kunit_msr23_started(asc));
	pm_runtime_allow(dev);

	/* 5. Unbind while active with 60s autosuspend armed: powers off synchronously. */
	KUNIT_EXPECT_TRUE(test, pm_runtime_active(dev));
	asc_unbind(asc);
	KUNIT_EXPECT_TRUE(test, pm_runtime_status_suspended(dev));
	KUNIT_EXPECT_FALSE(test, asc_kunit_msr23_started(asc));
}

/*
 * Unbind must drain any live job, cancel work, disable direct-MMIO IRQ, and
 * keep asc + m2m_dev alive via v4l2_dev until the last open fd closes.
 */
static void asc_test_unbind_drains_job_and_defers_free(struct kunit *test)
{
	struct asc_test_obs obs = {};
	struct asc_test_m2m_priv *priv;
	struct asc_test_job_finisher_arg fin;
	struct v4l2_device *v4l2;
	struct v4l2_m2m_dev *m2m;
	struct apple_scaler *asc;
	struct task_struct *t;
	struct work_struct *mw;
	struct device *dev;

	/* Direct-MMIO path: active job, armed watchdog, IRQ, and open fd. */
	dev = kunit_device_register(test, "asc-unbind-mmio");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	m2m = v4l2_m2m_init(&asc_test_hold_m2m_ops);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, m2m);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_release_m2m_action, m2m), 0);

	asc = asc_kunit_alloc_dev(dev, m2m, false, NULL, 0);
	KUNIT_ASSERT_NOT_NULL(test, asc);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_free_dev_action, asc), 0);
	v4l2 = asc_kunit_v4l2_dev(asc);
	KUNIT_ASSERT_EQ(test, v4l2_device_register(dev, v4l2), 0);
	v4l2->release = asc_free;
	v4l2_device_get(v4l2);	/* Open /dev/videoN file descriptor. */

	priv = kunit_kzalloc(test, sizeof(*priv), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, priv);
	priv->dev = dev;
	priv->m2m_dev = m2m;
	priv->hold_job = true;
	mutex_init(&priv->lock);
	priv->m2m_ctx = v4l2_m2m_ctx_init(m2m, priv, asc_test_queue_init);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, priv->m2m_ctx);
	v4l2_m2m_set_src_buffered(priv->m2m_ctx, true);
	v4l2_m2m_set_dst_buffered(priv->m2m_ctx, true);
	v4l2_m2m_get_src_vq(priv->m2m_ctx)->streaming = 1;
	v4l2_m2m_get_dst_vq(priv->m2m_ctx)->streaming = 1;

	test->priv = &obs;
	kunit_activate_static_stub(test, asc_disable_irq, asc_test_stub_disable_irq);
	kunit_activate_static_stub(test, asc_free, asc_test_stub_free);

	/* Start one job and arm the watchdog. */
	priv->pending = 1;
	v4l2_m2m_try_schedule(priv->m2m_ctx);
	KUNIT_ASSERT_PTR_EQ(test, v4l2_m2m_get_curr_priv(m2m), priv);
	mod_delayed_work(system_percpu_wq, asc_kunit_watchdog(asc), msecs_to_jiffies(60000));
	KUNIT_ASSERT_TRUE(test, delayed_work_pending(asc_kunit_watchdog(asc)));

	fin = (struct asc_test_job_finisher_arg){
		.m2m = m2m,
		.m2m_ctx = priv->m2m_ctx,
		.delay_ms = 20,
	};
	t = kthread_run(asc_test_job_finisher, &fin, "asc-unbind-fin");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t);

	asc_unbind(asc);
	KUNIT_EXPECT_NULL(test, v4l2_m2m_get_curr_priv(m2m));
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(asc_kunit_watchdog(asc)));
	KUNIT_EXPECT_EQ(test, obs.disable_irqs, 1U);

	/* Queue is paused: further schedules must not start new jobs. */
	priv->pending = 1;
	v4l2_m2m_try_schedule(priv->m2m_ctx);
	KUNIT_EXPECT_EQ(test, priv->run_count, 1U);

	/* Devres teardown drops unbind's ref, not the open fd's ref. */
	asc_cleanup(asc);
	KUNIT_EXPECT_EQ(test, obs.frees, 0U);

	/* Post-unbind close (asc_release) can safely lock and release m2m_ctx. */
	mutex_lock(asc_kunit_lock(asc));
	v4l2_m2m_ctx_release(priv->m2m_ctx);
	mutex_unlock(asc_kunit_lock(asc));
	KUNIT_EXPECT_EQ(test, obs.frees, 0U);

	/* Final video_put -> v4l2_device_put frees asc exactly once. */
	v4l2_device_put(v4l2);
	KUNIT_EXPECT_EQ(test, obs.frees, 1U);

	/* Firmware-fronted (MSR23) path: cancels msr->work, no IRQ disable. */
	obs = (struct asc_test_obs){};
	dev = kunit_device_register(test, "asc-unbind-fw");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	m2m = v4l2_m2m_init(&asc_test_hold_m2m_ops);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, m2m);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_release_m2m_action, m2m), 0);

	asc = asc_kunit_alloc_dev(dev, m2m, true, NULL, 0);
	KUNIT_ASSERT_NOT_NULL(test, asc);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_free_dev_action, asc), 0);
	v4l2 = asc_kunit_v4l2_dev(asc);
	KUNIT_ASSERT_EQ(test, v4l2_device_register(dev, v4l2), 0);
	v4l2->release = asc_free;
	v4l2_device_get(v4l2);

	mw = asc_kunit_attach_msr23(asc);
	KUNIT_ASSERT_NOT_NULL(test, mw);
	mw->func = asc_test_msr23_dummy_work;
	queue_work(system_dfl_wq, mw);

	asc_unbind(asc);
	KUNIT_EXPECT_EQ(test, obs.disable_irqs, 0U);
	KUNIT_EXPECT_FALSE(test, work_busy(mw) != 0);

	asc_cleanup(asc);
	KUNIT_EXPECT_EQ(test, obs.frees, 0U);
	v4l2_device_put(v4l2);
	KUNIT_EXPECT_EQ(test, obs.frees, 1U);
}

/* buf_prepare: OUTPUT data_offset and payload checks, all planes before any update. */
struct asc_prep_case {
	const char *name;
	u32 fourcc;
	bool fw_fronted;
	enum vb2_memory memory;
	u32 packed;	/* bytes in one unpadded 642-pixel luma line */
};

static const struct asc_prep_case asc_prep_cases[] = {
	{ "ARGB32 MMAP", V4L2_PIX_FMT_ARGB32, false, VB2_MEMORY_MMAP, 2568 },
	{ "ARGB32 DMABUF", V4L2_PIX_FMT_ARGB32, false, VB2_MEMORY_DMABUF, 2568 },
	{ "XRGB32 MMAP", V4L2_PIX_FMT_XRGB32, false, VB2_MEMORY_MMAP, 2568 },
	{ "XRGB32 DMABUF", V4L2_PIX_FMT_XRGB32, false, VB2_MEMORY_DMABUF, 2568 },
	{ "NV12 MMAP", V4L2_PIX_FMT_NV12, false, VB2_MEMORY_MMAP, 642 },
	{ "NV12 DMABUF", V4L2_PIX_FMT_NV12, false, VB2_MEMORY_DMABUF, 642 },
	{ "NV12 MSR23 MMAP", V4L2_PIX_FMT_NV12, true, VB2_MEMORY_MMAP, 642 },
	{ "NV12M MMAP", V4L2_PIX_FMT_NV12M, false, VB2_MEMORY_MMAP, 642 },
	{ "NV12M DMABUF", V4L2_PIX_FMT_NV12M, false, VB2_MEMORY_DMABUF, 642 },
	{ "NV12M MSR23 DMABUF", V4L2_PIX_FMT_NV12M, true, VB2_MEMORY_DMABUF, 642 },
	{ "P010 MMAP", V4L2_PIX_FMT_P010, false, VB2_MEMORY_MMAP, 1284 },
	{ "P010 DMABUF", V4L2_PIX_FMT_P010, false, VB2_MEMORY_DMABUF, 1284 },
	{ "L8V0 MMAP", V4L2_PIX_FMT_APPLE_L8V0, false, VB2_MEMORY_MMAP, 642 },
	{ "L8V0 DMABUF", V4L2_PIX_FMT_APPLE_L8V0, false, VB2_MEMORY_DMABUF, 642 },
};

static void asc_prep_case_desc(const struct asc_prep_case *c, char *desc)
{
	strscpy(desc, c->name, KUNIT_PARAM_DESC_SIZE);
}

KUNIT_ARRAY_PARAM(asc_prep, asc_prep_cases, asc_prep_case_desc);

struct asc_prep {
	struct v4l2_pix_format_mplane pix;
	struct vb2_queue q;
	struct vb2_buffer vb;
	dma_addr_t dva[VB2_MAX_PLANES];
	u32 last;	/* the plane a negative case breaks */
};

/* 642x482: every format rounds its stride up past the packed line. */
static struct asc_prep *asc_prep_alloc(struct kunit *test, u32 type)
{
	const struct asc_prep_case *c = test->param_value;
	struct asc_prep *t;
	unsigned int i;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	t->pix.pixelformat = c->fourcc;
	t->pix.width = 642;
	t->pix.height = 482;
	KUNIT_ASSERT_EQ(test, asc_fill_fmt_kunit(&t->pix, NULL, c->fourcc, c->fw_fronted), 0);
	KUNIT_ASSERT_EQ(test, t->pix.pixelformat, c->fourcc);
	KUNIT_ASSERT_EQ(test, t->pix.num_planes, c->fourcc == V4L2_PIX_FMT_NV12M ? 2 : 1);
	KUNIT_EXPECT_EQ(test, t->pix.plane_fmt[0].bytesperline % (c->fw_fronted ? 16 : 128), 0);
	KUNIT_EXPECT_GT(test, t->pix.plane_fmt[0].bytesperline, c->packed);

	t->q.type = type;
	t->q.mem_ops = &asc_test_mem_ops;
	t->vb.vb2_queue = &t->q;
	t->vb.type = type;
	t->vb.memory = c->memory;
	t->vb.num_planes = t->pix.num_planes;
	for (i = 0; i < t->pix.num_planes; i++) {
		t->dva[i] = SZ_16M * (i + 1);
		t->vb.planes[i].mem_priv = &t->dva[i];
		t->vb.planes[i].length = t->pix.plane_fmt[i].sizeimage;
	}
	t->last = t->pix.num_planes - 1;
	return t;
}

static void asc_prep_expect_used(struct kunit *test, const struct asc_prep *t, const u32 *used)
{
	unsigned int i;

	for (i = 0; i < t->pix.num_planes; i++)
		KUNIT_EXPECT_EQ_MSG(test, t->vb.planes[i].bytesused, used[i], "plane %u", i);
}

static void asc_prep_snapshot(const struct asc_prep *t, u32 *used)
{
	unsigned int i;

	for (i = 0; i < t->pix.num_planes; i++)
		used[i] = t->vb.planes[i].bytesused;
}

static void asc_test_prepare_output_ok(struct kunit *test)
{
	u32 used[VB2_MAX_PLANES];
	struct asc_prep *t;
	unsigned int i;

	/* bytesused 0: the whole plane image */
	t = asc_prep_alloc(test, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	KUNIT_EXPECT_EQ(test, asc_prepare_planes(&t->pix, &t->vb), 0);
	for (i = 0; i < t->pix.num_planes; i++)
		used[i] = t->pix.plane_fmt[i].sizeimage;
	asc_prep_expect_used(test, t, used);

	/* exact payload, kept */
	t = asc_prep_alloc(test, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	for (i = 0; i < t->pix.num_planes; i++)
		t->vb.planes[i].bytesused = t->pix.plane_fmt[i].sizeimage;
	KUNIT_EXPECT_EQ(test, asc_prepare_planes(&t->pix, &t->vb), 0);
	asc_prep_expect_used(test, t, used);

	/* padded payload in a larger plane, kept */
	t = asc_prep_alloc(test, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	for (i = 0; i < t->pix.num_planes; i++) {
		t->vb.planes[i].length = t->pix.plane_fmt[i].sizeimage + SZ_4K;
		t->vb.planes[i].bytesused = t->vb.planes[i].length;
	}
	asc_prep_snapshot(t, used);
	KUNIT_EXPECT_EQ(test, asc_prepare_planes(&t->pix, &t->vb), 0);
	asc_prep_expect_used(test, t, used);

	/* one plane given, the other left at 0 */
	t = asc_prep_alloc(test, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	t->vb.planes[t->last].bytesused = t->pix.plane_fmt[t->last].sizeimage;
	KUNIT_EXPECT_EQ(test, asc_prepare_planes(&t->pix, &t->vb), 0);
	for (i = 0; i < t->pix.num_planes; i++)
		used[i] = t->pix.plane_fmt[i].sizeimage;
	asc_prep_expect_used(test, t, used);
}

enum asc_prep_break {
	ASC_PREP_DATA_OFFSET,
	ASC_PREP_DATA_OFFSET_ALL,
	ASC_PREP_SHORT_PAYLOAD,
	ASC_PREP_LONG_PAYLOAD,
	ASC_PREP_SHORT_PLANE,
	ASC_PREP_UNALIGNED,
	ASC_PREP_NR_BREAKS,
};

static void asc_prep_break(struct asc_prep *t, enum asc_prep_break b)
{
	struct vb2_plane *p = &t->vb.planes[t->last];
	u32 size = t->pix.plane_fmt[t->last].sizeimage;
	unsigned int i;

	switch (b) {
	case ASC_PREP_DATA_OFFSET:
		p->length = size + 128;
		p->bytesused = size + 128;
		p->data_offset = 128;
		break;
	case ASC_PREP_DATA_OFFSET_ALL:
		for (i = 0; i < t->pix.num_planes; i++) {
			t->vb.planes[i].length += 128;
			t->vb.planes[i].bytesused = t->vb.planes[i].length;
			t->vb.planes[i].data_offset = 128;
		}
		break;
	case ASC_PREP_SHORT_PAYLOAD:
		p->bytesused = size - 1;
		break;
	case ASC_PREP_LONG_PAYLOAD:
		p->bytesused = size + 1;
		break;
	case ASC_PREP_SHORT_PLANE:
		p->length = size - 1;
		break;
	case ASC_PREP_UNALIGNED:
		t->dva[t->last] += 64;
		break;
	default:
		break;
	}
}

static void asc_test_prepare_output_rejects(struct kunit *test)
{
	u32 used[VB2_MAX_PLANES];
	struct asc_prep *t;
	int b;

	for (b = 0; b < ASC_PREP_NR_BREAKS; b++) {
		t = asc_prep_alloc(test, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
		asc_prep_break(t, b);
		asc_prep_snapshot(t, used);
		KUNIT_EXPECT_EQ_MSG(test, asc_prepare_planes(&t->pix, &t->vb), -EINVAL,
				    "break %d", b);
		asc_prep_expect_used(test, t, used);
	}
}

static void asc_test_prepare_capture(struct kunit *test)
{
	static const u32 zero[VB2_MAX_PLANES];
	u32 used[VB2_MAX_PLANES];
	struct asc_prep *t;
	unsigned int i;

	t = asc_prep_alloc(test, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	for (i = 0; i < t->pix.num_planes; i++)
		t->vb.planes[i].bytesused = 1;
	KUNIT_EXPECT_EQ(test, asc_prepare_planes(&t->pix, &t->vb), 0);
	asc_prep_expect_used(test, t, zero);

	/* a short or unaligned last plane: no plane's payload is touched */
	for (i = 0; i < 2; i++) {
		t = asc_prep_alloc(test, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
		for (int j = 0; j < t->pix.num_planes; j++)
			t->vb.planes[j].bytesused = 1;
		asc_prep_break(t, i ? ASC_PREP_UNALIGNED : ASC_PREP_SHORT_PLANE);
		asc_prep_snapshot(t, used);
		KUNIT_EXPECT_EQ(test, asc_prepare_planes(&t->pix, &t->vb), -EINVAL);
		asc_prep_expect_used(test, t, used);
	}
}

/*
 * The same buffers through the production queues: CREATE_BUFS with every
 * plane 4 KiB past its image, then PREPARE_BUF, so vb2 converts the payloads
 * before asc_buf_prepare() sees them.
 */
static struct sg_table *asc_test_dmabuf_map(struct dma_buf_attachment *at,
					    enum dma_data_direction dir)
{
	struct sg_table *sgt = kzalloc_obj(*sgt);

	if (!sgt || sg_alloc_table(sgt, 1, GFP_KERNEL)) {
		kfree(sgt);
		return ERR_PTR(-ENOMEM);
	}
	sg_dma_address(sgt->sgl) = *(dma_addr_t *)at->dmabuf->priv;
	sg_dma_len(sgt->sgl) = at->dmabuf->size;
	return sgt;
}

static void asc_test_dmabuf_unmap(struct dma_buf_attachment *at, struct sg_table *sgt,
				  enum dma_data_direction dir)
{
	sg_free_table(sgt);
	kfree(sgt);
}

/* The last reference can drop after the test, from the delayed fput work. */
static void asc_test_dmabuf_release(struct dma_buf *dbuf)
{
	kfree(dbuf->priv);
}

static const struct dma_buf_ops asc_test_dmabuf_ops = {
	.map_dma_buf = asc_test_dmabuf_map,
	.unmap_dma_buf = asc_test_dmabuf_unmap,
	.release = asc_test_dmabuf_release,
};

static void asc_test_close_fd_action(void *fd)
{
	close_fd((uintptr_t)fd);
}

/* A dma-buf of @size at device address @dva, as a file descriptor. */
static int asc_test_dmabuf_fd(struct kunit *test, size_t size, dma_addr_t dva)
{
	DEFINE_DMA_BUF_EXPORT_INFO(info);
	struct dma_buf *dbuf;
	dma_addr_t *priv;
	int fd;

	priv = kmalloc_obj(*priv);
	KUNIT_ASSERT_NOT_NULL(test, priv);
	*priv = dva;
	info.ops = &asc_test_dmabuf_ops;
	info.size = size;
	info.priv = priv;
	dbuf = dma_buf_export(&info);
	if (IS_ERR(dbuf))
		kfree(priv);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dbuf);
	fd = dma_buf_fd(dbuf, O_CLOEXEC);
	if (fd < 0)
		dma_buf_put(dbuf);
	KUNIT_ASSERT_GE(test, fd, 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_close_fd_action,
							(void *)(uintptr_t)fd), 0);
	return fd;
}

struct asc_vb2 {
	struct apple_scaler *asc;
	struct vb2_queue *src;
	const struct v4l2_pix_format_mplane *pix;
	u32 len[VB2_MAX_PLANES];
};

/* Queue one OUTPUT buffer with these payloads and return them as prepared. */
static int asc_vb2_prepare(struct kunit *test, struct asc_vb2 *t, const u32 *used, u32 *out)
{
	const struct asc_prep_case *c = test->param_value;
	struct v4l2_plane planes[VIDEO_MAX_PLANES] = {};
	struct v4l2_create_buffers create = {
		.count = 1,
		.memory = c->memory,
		.format.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
		.format.fmt.pix_mp = *t->pix,
	};
	struct v4l2_buffer b = {
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
		.memory = c->memory,
		.length = t->pix->num_planes,
		.m.planes = planes,
	};
	unsigned int i;
	int ret;

	for (i = 0; i < t->pix->num_planes; i++)
		create.format.fmt.pix_mp.plane_fmt[i].sizeimage = t->len[i];
	mutex_lock(asc_kunit_lock(t->asc));
	ret = vb2_create_bufs(t->src, &create);
	mutex_unlock(asc_kunit_lock(t->asc));
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, create.count, 1);

	b.index = create.index;
	for (i = 0; i < t->pix->num_planes; i++) {
		planes[i].bytesused = used[i];
		if (c->memory == VB2_MEMORY_DMABUF) {
			planes[i].length = t->len[i];
			planes[i].m.fd = asc_test_dmabuf_fd(test, t->len[i], SZ_16M * (i + 1));
		}
	}
	mutex_lock(asc_kunit_lock(t->asc));
	ret = vb2_prepare_buf(t->src, NULL, &b);
	mutex_unlock(asc_kunit_lock(t->asc));
	for (i = 0; i < t->pix->num_planes; i++) {
		out[i] = planes[i].bytesused;
		KUNIT_EXPECT_EQ(test, planes[i].length, t->len[i]);
	}
	return ret;
}

static void asc_test_prepare_vb2_padded(struct kunit *test)
{
	const struct asc_prep_case *c = test->param_value;
	u32 used[VB2_MAX_PLANES] = {}, want[VB2_MAX_PLANES], got[VB2_MAX_PLANES];
	struct v4l2_pix_format_mplane *pix;
	struct v4l2_m2m_ctx *m2m_ctx;
	struct apple_scaler_ctx *ctx;
	struct v4l2_m2m_dev *m2m;
	struct asc_vb2 t = {};
	struct device *dev;
	unsigned int i, p, row;
	char name[24];

	/* one name per parameter: DEBUG_KOBJECT_RELEASE keeps the last one a while */
	snprintf(name, sizeof(name), "asc-prep-vb2-%td", c - asc_prep_cases);
	dev = kunit_device_register(test, name);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	KUNIT_ASSERT_EQ(test, dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(64)), 0);
	m2m = v4l2_m2m_init(&asc_test_noop_m2m_ops);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, m2m);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_release_m2m_action, m2m), 0);
	t.asc = asc_kunit_alloc_dev(dev, m2m, c->fw_fronted, NULL, 0);
	KUNIT_ASSERT_NOT_NULL(test, t.asc);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_free_dev_action, t.asc), 0);
	ctx = asc_kunit_alloc_ctx(t.asc, NULL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);

	pix = asc_kunit_q_fmt(ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	pix->pixelformat = c->fourcc;
	pix->width = 642;
	pix->height = 482;
	KUNIT_ASSERT_EQ(test, asc_fill_fmt_kunit(pix, NULL, c->fourcc, c->fw_fronted), 0);
	KUNIT_ASSERT_EQ(test, pix->pixelformat, c->fourcc);
	t.pix = pix;
	for (i = 0; i < pix->num_planes; i++)
		t.len[i] = pix->plane_fmt[i].sizeimage + SZ_4K;
	if (c->fourcc == V4L2_PIX_FMT_NV12M && !c->fw_fronted) {
		KUNIT_EXPECT_EQ(test, pix->plane_fmt[0].sizeimage, 370176);
		KUNIT_EXPECT_EQ(test, t.len[0], 374272);
	}

	m2m_ctx = v4l2_m2m_ctx_init(m2m, ctx, asc_queue_init);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, m2m_ctx);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, asc_test_release_m2m_ctx_action,
							m2m_ctx), 0);
	t.src = v4l2_m2m_get_src_vq(m2m_ctx);
	KUNIT_EXPECT_TRUE(test, t.src->allow_zero_bytesused);
	KUNIT_EXPECT_FALSE(test, v4l2_m2m_get_dst_vq(m2m_ctx)->allow_zero_bytesused);

	/* plane p gets 0, sizeimage + 1 or its length; every other plane its image */
	for (p = 0; p < pix->num_planes; p++) {
		for (row = 0; row < 3; row++) {
			u32 size = pix->plane_fmt[p].sizeimage;

			for (i = 0; i < pix->num_planes; i++)
				used[i] = pix->plane_fmt[i].sizeimage;
			used[p] = row == 0 ? 0 : row == 1 ? size + 1 : t.len[p];
			memcpy(want, used, sizeof(want));
			want[p] = row ? used[p] : size;
			KUNIT_EXPECT_EQ(test, asc_vb2_prepare(test, &t, used, got), 0);
			for (i = 0; i < pix->num_planes; i++)
				KUNIT_EXPECT_EQ_MSG(test, got[i], want[i], "plane %u, row %u on %u",
						    i, row, p);
		}
	}
}

static struct kunit_case asc_test_cases[] = {
	KUNIT_CASE_PARAM(asc_test_csc, asc_csc_gen_params),
	KUNIT_CASE(asc_test_csc_rejects),
	KUNIT_CASE(asc_test_csc_white),
	KUNIT_CASE(asc_test_ratio),
	KUNIT_CASE(asc_test_formats),
	KUNIT_CASE_PARAM(asc_test_job, asc_job_gen_params),
	KUNIT_CASE(asc_test_job_rejects),
	KUNIT_CASE(asc_test_lossless_geom),
	KUNIT_CASE(asc_test_job_lossless),
	KUNIT_CASE(asc_test_job_xrgb),
	KUNIT_CASE(asc_test_filters),
	KUNIT_CASE_PARAM(asc_test_job_scaled, asc_scale_gen_params),
	KUNIT_CASE(asc_test_job_one_axis),
	KUNIT_CASE(asc_test_msr23_csc),
	KUNIT_CASE(asc_test_msr23_scale),
	KUNIT_CASE(asc_test_msr23_rejects),
	KUNIT_CASE(asc_test_msr23_geometry),
	KUNIT_CASE(asc_test_msr23_blocks),
	KUNIT_CASE(asc_test_msr23_height_and_enc_rejects),
	KUNIT_CASE(asc_test_job_msr23_only_and_scale_overflow),
	KUNIT_CASE(asc_test_filter_coef_bounds),
	KUNIT_CASE(asc_test_msr23_stride_and_region_bounds),
	KUNIT_CASE(asc_test_job_stride_and_align_bounds),
	KUNIT_CASE(asc_test_fill_al8v_yuv_colorimetry),
	KUNIT_CASE(asc_test_msr23_lossless),
	KUNIT_CASE(asc_test_job_msr10),
	KUNIT_CASE(asc_test_watchdog_armed_before_start),
	KUNIT_CASE(asc_test_irq_syncs_watchdog_before_finish),
	KUNIT_CASE(asc_test_watchdog_enables_irq_before_finish),
	KUNIT_CASE(asc_test_unbind_drains_job_and_defers_free),
	KUNIT_CASE(asc_test_suspend_error_resumes_m2m),
	KUNIT_CASE(asc_test_msr23_rpm_lifecycle),
	KUNIT_CASE(asc_test_msr23_rpm_failure_and_sleep),
	KUNIT_CASE_PARAM(asc_test_prepare_output_ok, asc_prep_gen_params),
	KUNIT_CASE_PARAM(asc_test_prepare_output_rejects, asc_prep_gen_params),
	KUNIT_CASE_PARAM(asc_test_prepare_capture, asc_prep_gen_params),
	KUNIT_CASE_PARAM(asc_test_prepare_vb2_padded, asc_prep_gen_params),
	{}
};

static struct kunit_suite asc_test_suite = {
	.name = "apple-scaler",
	.test_cases = asc_test_cases,
};
kunit_test_suite(asc_test_suite);

MODULE_IMPORT_NS("DMA_BUF");
MODULE_IMPORT_NS("EXPORTED_FOR_KUNIT_TESTING");
MODULE_DESCRIPTION("KUnit tests for the Apple scaler/CSC encodings");
MODULE_LICENSE("GPL");
