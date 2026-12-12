// SPDX-License-Identifier: GPL-2.0
/*
 * KUnit tests for the VP9 frame checks of the Apple video decoder.
 */

#include <kunit/test.h>
#include <media/v4l2-mem2mem.h>

#include "avd.h"

struct avd_vp9_tiling_case {
	const char *desc;
	u32 width;
	u32 height;
	u8 tile_rows_log2;
	u8 tile_cols_log2;
	int ret;
};

static const struct avd_vp9_tiling_case avd_vp9_tiling_cases[] = {
	{ "one tile", 1920, 1080, 0, 0, 0 },
	{ "two tile rows", 1920, 1080, 1, 0, 0 },
	{ "four tile rows", 1920, 1080, 2, 0, 0 },
	{ "eight tile rows", 1920, 1080, 3, 0, -EINVAL },
	{ "2^26 tile rows", 4096, 1080, 26, 6, -EINVAL },
	{ "2^31 tile rows", 4096, 1080, 31, 1, -EINVAL },
	{ "255 tile rows log2", 1920, 1080, 255, 0, -EINVAL },
	{ "four tile columns at 1920", 1920, 1080, 0, 2, 0 },
	{ "eight tile columns at 1920", 1920, 1080, 0, 3, -EINVAL },
	{ "sixteen tile columns at 4096", 4096, 1080, 2, 4, 0 },
	{ "32 tile columns at 4096", 4096, 1080, 0, 5, -EINVAL },
	{ "64 tile columns at 4096", 4096, 1080, 0, 6, -EINVAL },
	{ "two tile columns at 64", 64, 1080, 0, 1, -EINVAL },
	{ "one tile column at 8192", 8192, 1080, 0, 0, -EINVAL },
	{ "two tile columns at 8192", 8192, 1080, 0, 1, 0 },
	{ "16 tile columns at 8192", 8192, 1080, 0, 4, 0 },
	{ "32 tile columns at 8192", 8192, 1080, 0, 5, -EINVAL },
	{ "16 tile columns at 65536", 65536, 1080, 0, 4, 0 },
	{ "256 tile columns at 65536", 65536, 1080, 0, 8, -EINVAL },
	{ "two tile rows at height 64", 1920, 64, 1, 0, -EINVAL },
	{ "four tile rows at height 64", 1920, 64, 2, 0, -EINVAL },
	{ "two tile rows at height 128", 1920, 128, 1, 0, 0 },
	{ "four tile rows at height 128", 1920, 128, 2, 0, -EINVAL },
	{ "four tile rows at height 192", 1920, 192, 2, 0, -EINVAL },
	{ "four tile rows at height 256", 1920, 256, 2, 0, 0 },
};

KUNIT_ARRAY_PARAM_DESC(avd_vp9_tiling, avd_vp9_tiling_cases, desc);

static void avd_vp9_tiling_test(struct kunit *test)
{
	const struct avd_vp9_tiling_case *c = test->param_value;
	struct v4l2_ctrl_vp9_frame frame = {
		.frame_width_minus_1 = c->width - 1,
		.frame_height_minus_1 = c->height - 1,
		.tile_rows_log2 = c->tile_rows_log2,
		.tile_cols_log2 = c->tile_cols_log2,
	};

	KUNIT_EXPECT_EQ(test, avd_vp9_check_tiling(&frame), c->ret);
}

#define AVD_TEST_MAX_TILES	2

struct avd_vp9_tiles_case {
	const char *desc;
	const u8 *data;
	u32 payload;
	u32 header;
	unsigned int tiles;
	int ret;
	u32 offsets[AVD_TEST_MAX_TILES];
	u32 sizes[AVD_TEST_MAX_TILES];
};

/* Two tiles after a 2-byte header: a 3-byte tile, then the rest. */
static const u8 avd_test_two_tiles[] = {
	0xaa, 0xbb, 0x00, 0x00, 0x00, 0x03, 0x01, 0x02, 0x03, 0x04, 0x05,
};

/* The first tile's size reaches one byte past the payload. */
static const u8 avd_test_long_tile[] = {
	0xaa, 0xbb, 0x00, 0x00, 0x00, 0x06, 0x01, 0x02, 0x03, 0x04, 0x05,
};

/* The first tile's size is the largest u32. */
static const u8 avd_test_huge_tile[] = {
	0xaa, 0xbb, 0xff, 0xff, 0xff, 0xff, 0x01, 0x02, 0x03, 0x04, 0x05,
};

/* The first tile fills the payload and leaves nothing for the last one. */
static const u8 avd_test_no_last_tile[] = {
	0xaa, 0xbb, 0x00, 0x00, 0x00, 0x05, 0x01, 0x02, 0x03, 0x04, 0x05,
};

/* An empty first tile. */
static const u8 avd_test_empty_tile[] = {
	0xaa, 0xbb, 0x00, 0x00, 0x00, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05,
};

static const struct avd_vp9_tiles_case avd_vp9_tiles_cases[] = {
	{ "one tile", avd_test_two_tiles, 11, 2, 1, 0, { 2 }, { 9 } },
	{ "two tiles", avd_test_two_tiles, 11, 2, 2, 0, { 6, 9 }, { 3, 2 } },
	{ "headers beyond the payload", avd_test_two_tiles, 11, 12, 1, -EINVAL },
	{ "headers fill the payload", avd_test_two_tiles, 11, 11, 1, -EINVAL },
	{ "headers beyond the payload, two tiles", avd_test_two_tiles, 11,
	  0xffff + 0xffff, 2, -EINVAL },
	{ "three bytes for a tile size", avd_test_two_tiles, 5, 2, 2, -EINVAL },
	{ "no bytes for a tile size", avd_test_two_tiles, 2, 2, 2, -EINVAL },
	{ "tile beyond the payload", avd_test_long_tile, 11, 2, 2, -EINVAL },
	{ "tile size wraps", avd_test_huge_tile, 11, 2, 2, -EINVAL },
	{ "no data for the last tile", avd_test_no_last_tile, 11, 2, 2, -EINVAL,
	  { 6 }, { 5 } },
	{ "empty tile", avd_test_empty_tile, 11, 2, 2, -EINVAL },
	{ "no mapping", NULL, 11, 2, 1, -EINVAL },
};

KUNIT_ARRAY_PARAM_DESC(avd_vp9_tiles, avd_vp9_tiles_cases, desc);

/* Walks the tiles as set_tiles() does. */
static void avd_vp9_tiles_test(struct kunit *test)
{
	const struct avd_vp9_tiles_case *c = test->param_value;
	u32 offset = c->header, size;
	int ret = 0;

	for (unsigned int i = 0; i < c->tiles; i++) {
		ret = avd_vp9_next_tile(c->data, c->payload, i == c->tiles - 1,
					&offset, &size);
		if (ret)
			break;
		KUNIT_EXPECT_EQ(test, offset, c->offsets[i]);
		KUNIT_EXPECT_EQ(test, size, c->sizes[i]);
		KUNIT_EXPECT_LE(test, (u64)offset + size, (u64)c->payload);
		offset += size;
	}
	KUNIT_EXPECT_EQ(test, ret, c->ret);
}

/* The frame size against a 1920x1088 coded format. */
static void avd_vp9_frame_fits_test(struct kunit *test)
{
	struct v4l2_ctrl_vp9_frame frame = {
		.frame_width_minus_1 = 1919,
		.frame_height_minus_1 = 1079,
	};

	KUNIT_EXPECT_TRUE(test, avd_vp9_frame_fits(&frame, 1920, 1088));
	frame.frame_height_minus_1 = 1087;
	KUNIT_EXPECT_TRUE(test, avd_vp9_frame_fits(&frame, 1920, 1088));
	frame.frame_width_minus_1 = 959;
	frame.frame_height_minus_1 = 539;
	KUNIT_EXPECT_TRUE(test, avd_vp9_frame_fits(&frame, 1920, 1088));

	frame.frame_width_minus_1 = 1920;
	frame.frame_height_minus_1 = 1079;
	KUNIT_EXPECT_FALSE(test, avd_vp9_frame_fits(&frame, 1920, 1088));
	frame.frame_width_minus_1 = 1919;
	frame.frame_height_minus_1 = 1088;
	KUNIT_EXPECT_FALSE(test, avd_vp9_frame_fits(&frame, 1920, 1088));
	frame.frame_width_minus_1 = 4095;
	frame.frame_height_minus_1 = 2175;
	KUNIT_EXPECT_FALSE(test, avd_vp9_frame_fits(&frame, 64, 64));
	frame.frame_width_minus_1 = 0xffff;
	frame.frame_height_minus_1 = 0xffff;
	KUNIT_EXPECT_FALSE(test, avd_vp9_frame_fits(&frame, 4096, 4096));
}

/*
 * The map covers every 8x8 block at 3 bits: 1440x2560 (an Instagram VP9
 * rendition) needs 21600 bytes, more than the 16 KiB page the old per-width
 * size rounded up to. Measured on T6040: 1408x1984 (16368 bytes) decoded
 * bit-exact, 1344x2112 (16632 bytes) did not.
 */
static void avd_vp9_seg_map_size_test(struct kunit *test)
{
	static const u32 sizes[][2] = {
		{ 64, 64 }, { 1080, 1920 }, { 1344, 2112 }, { 1440, 2560 },
		{ 2560, 1440 }, { 4096, 2176 },
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(sizes); i++) {
		u32 w = sizes[i][0], h = sizes[i][1];

		KUNIT_EXPECT_GE(test, avd_vp9_seg_map_size(w, h),
				DIV_ROUND_UP(DIV_ROUND_UP(w, 8) * DIV_ROUND_UP(h, 8) * 3, 8));
	}
	KUNIT_EXPECT_EQ(test, avd_vp9_seg_map_size(1440, 2560), 23 * 40 * 24);
}

/*
 * A frame larger than the OUTPUT format is refused when the control is set,
 * once the OUTPUT queue streams and the format can no longer follow it.
 */
static void avd_vp9_try_frame_size_test(struct kunit *test)
{
	static const struct v4l2_ctrl_config cfg = {
		.id = V4L2_CID_STATELESS_VP9_FRAME,
	};
	struct v4l2_m2m_ctx *m2m_ctx;
	struct v4l2_ctrl_vp9_frame *frame;
	struct v4l2_ctrl *ctrl;
	struct avd_ctx *ctx;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	m2m_ctx = kunit_kzalloc(test, sizeof(*m2m_ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, m2m_ctx);
	ctx->fh.m2m_ctx = m2m_ctx;
	ctx->coded_fmt.fmt.pix_mp.width = 1920;
	ctx->coded_fmt.fmt.pix_mp.height = 1088;

	v4l2_ctrl_handler_init(&ctx->ctrl_hdl, 1);
	ctrl = v4l2_ctrl_new_custom(&ctx->ctrl_hdl, &cfg, NULL);
	KUNIT_ASSERT_EQ(test, ctx->ctrl_hdl.error, 0);
	KUNIT_ASSERT_NOT_NULL(test, ctrl);
	frame = ctrl->p_new.p_vp9_frame;

	/* Not streaming: the format may still be set to the stream's size. */
	frame->frame_width_minus_1 = 4095;
	frame->frame_height_minus_1 = 2159;
	KUNIT_EXPECT_EQ(test, avd_vp9_fmt_ops.try_ctrl(ctx, ctrl), 0);

	m2m_ctx->out_q_ctx.q.streaming = 1;
	KUNIT_EXPECT_EQ(test, avd_vp9_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);
	frame->frame_width_minus_1 = 1919;
	frame->frame_height_minus_1 = 1088;
	KUNIT_EXPECT_EQ(test, avd_vp9_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);
	frame->frame_height_minus_1 = 1087;
	KUNIT_EXPECT_EQ(test, avd_vp9_fmt_ops.try_ctrl(ctx, ctrl), 0);
	frame->frame_width_minus_1 = 1279;
	frame->frame_height_minus_1 = 719;
	KUNIT_EXPECT_EQ(test, avd_vp9_fmt_ops.try_ctrl(ctx, ctrl), 0);

	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
}

static void avd_vp9_inter_prob_adapt_test(struct kunit *test)
{
	u8 tx16[2][2] = {};
	bool dangling = true;

	KUNIT_ASSERT_EQ(test, avd_vp9_kunit_update_inter_probs(tx16, &dangling), 0);
	KUNIT_EXPECT_FALSE(test, dangling);
	KUNIT_EXPECT_NE(test, tx16[0][0], 0);
}

static void avd_vp9_error_done_preserves_last_test(struct kunit *test)
{
	bool last_preserved = false, seg_reset_preserved = false;
	bool done_updates_last = false;

	KUNIT_ASSERT_EQ(test,
			avd_vp9_kunit_error_done_preserves_last(&last_preserved,
								&seg_reset_preserved,
								&done_updates_last),
			0);
	KUNIT_EXPECT_TRUE(test, last_preserved);
	KUNIT_EXPECT_TRUE(test, seg_reset_preserved);
	KUNIT_EXPECT_TRUE(test, done_updates_last);
}

static void avd_vp9_bad_tiles_preserves_state_test(struct kunit *test)
{
	bool fctx_preserved = false, seg_preserved = false;
	int run_ret = 0;

	KUNIT_ASSERT_EQ(test,
			avd_vp9_kunit_bad_tiles_preserves_state(&run_ret,
								&fctx_preserved,
								&seg_preserved),
			0);
	KUNIT_EXPECT_EQ(test, run_ret, -EINVAL);
	KUNIT_EXPECT_TRUE(test, fctx_preserved);
	KUNIT_EXPECT_TRUE(test, seg_preserved);
}

static void avd_vp9_ref_scale_valid_test(struct kunit *test)
{
	/* Zero dimensions must be rejected to avoid ref - 1 underflow and div0. */
	KUNIT_EXPECT_FALSE(test, avd_vp9_ref_scale_valid(0, 1080, 1920, 1080));
	KUNIT_EXPECT_FALSE(test, avd_vp9_ref_scale_valid(1920, 0, 1920, 1080));
	KUNIT_EXPECT_FALSE(test, avd_vp9_ref_scale_valid(0, 0, 1920, 1080));
	KUNIT_EXPECT_FALSE(test, avd_vp9_ref_scale_valid(1920, 1080, 0, 1080));
	KUNIT_EXPECT_FALSE(test, avd_vp9_ref_scale_valid(1920, 1080, 1920, 0));

	/* 1:1, exact 2x downscale, and exact 16x upscale are allowed. */
	KUNIT_EXPECT_TRUE(test, avd_vp9_ref_scale_valid(1920, 1080, 1920, 1080));
	KUNIT_EXPECT_TRUE(test, avd_vp9_ref_scale_valid(1920, 1080, 960, 540));
	KUNIT_EXPECT_TRUE(test, avd_vp9_ref_scale_valid(64, 64, 1024, 1024));

	/* Past 2x downscale (including 4x Q14 overflow) or 16x upscale fails. */
	KUNIT_EXPECT_FALSE(test, avd_vp9_ref_scale_valid(1920, 1080, 959, 540));
	KUNIT_EXPECT_FALSE(test, avd_vp9_ref_scale_valid(1920, 1080, 960, 539));
	KUNIT_EXPECT_FALSE(test, avd_vp9_ref_scale_valid(1920, 1080, 480, 270));
	KUNIT_EXPECT_FALSE(test, avd_vp9_ref_scale_valid(64, 64, 1025, 1024));
	KUNIT_EXPECT_FALSE(test, avd_vp9_ref_scale_valid(64, 64, 1024, 1025));

	/* Large u32 values must not overflow intermediate scaling checks. */
	KUNIT_EXPECT_TRUE(test, avd_vp9_ref_scale_valid(U32_MAX, U32_MAX,
							U32_MAX, U32_MAX));
	KUNIT_EXPECT_FALSE(test, avd_vp9_ref_scale_valid(U32_MAX, 1080, 1, 1080));
	KUNIT_EXPECT_FALSE(test, avd_vp9_ref_scale_valid(1, 1080, U32_MAX, 1080));
}

static void avd_vp9_bad_ref_preserves_state_test(struct kunit *test)
{
	bool fctx_preserved = false, seg_preserved = false;
	int run_ret = 0;

	/* 0x0 reference on an inter frame fails without mutating VP9 state. */
	KUNIT_ASSERT_EQ(test,
			avd_vp9_kunit_bad_ref_preserves_state(0, 0, 1280, 720,
							      &run_ret,
							      &fctx_preserved,
							      &seg_preserved),
			0);
	KUNIT_EXPECT_EQ(test, run_ret, -EINVAL);
	KUNIT_EXPECT_TRUE(test, fctx_preserved);
	KUNIT_EXPECT_TRUE(test, seg_preserved);

	/* 4x-downscale reference (1920x1080 -> 480x270) fails before state commit. */
	run_ret = 0;
	fctx_preserved = false;
	seg_preserved = false;
	KUNIT_ASSERT_EQ(test,
			avd_vp9_kunit_bad_ref_preserves_state(1920, 1080,
							      480, 270,
							      &run_ret,
							      &fctx_preserved,
							      &seg_preserved),
			0);
	KUNIT_EXPECT_EQ(test, run_ret, -EINVAL);
	KUNIT_EXPECT_TRUE(test, fctx_preserved);
	KUNIT_EXPECT_TRUE(test, seg_preserved);
}

static struct kunit_case avd_vp9_test_cases[] = {
	KUNIT_CASE(avd_vp9_frame_fits_test),
	KUNIT_CASE(avd_vp9_seg_map_size_test),
	KUNIT_CASE(avd_vp9_try_frame_size_test),
	KUNIT_CASE_PARAM(avd_vp9_tiling_test, avd_vp9_tiling_gen_params),
	KUNIT_CASE_PARAM(avd_vp9_tiles_test, avd_vp9_tiles_gen_params),
	KUNIT_CASE(avd_vp9_inter_prob_adapt_test),
	KUNIT_CASE(avd_vp9_error_done_preserves_last_test),
	KUNIT_CASE(avd_vp9_bad_tiles_preserves_state_test),
	KUNIT_CASE(avd_vp9_ref_scale_valid_test),
	KUNIT_CASE(avd_vp9_bad_ref_preserves_state_test),
	{}
};

static struct kunit_suite avd_vp9_test_suite = {
	.name = "apple-avd-vp9",
	.test_cases = avd_vp9_test_cases,
};

kunit_test_suite(avd_vp9_test_suite);
