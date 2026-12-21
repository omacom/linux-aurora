// SPDX-License-Identifier: GPL-2.0
/*
 * KUnit tests for the AV1 tile and frame size checks of the Apple video
 * decoder.
 */

#include <kunit/test.h>
#include <linux/slab.h>
#include <media/v4l2-mem2mem.h>

#include "avd.h"
#include "avd-av1-entropymode.h"

#define AVD_TEST_PAYLOAD	4096

/* A rows x cols layout, entries in raster order, each tile 100 bytes. */
static void avd_av1_test_layout(struct v4l2_ctrl_av1_tile_group_entry *e,
				unsigned int rows, unsigned int cols)
{
	unsigned int r, c;

	for (r = 0; r < rows; r++)
		for (c = 0; c < cols; c++, e++) {
			e->tile_offset = (r * cols + c) * 100;
			e->tile_size = 100;
			e->tile_row = r;
			e->tile_col = c;
		}
}

static void avd_av1_tiles_valid_test(struct kunit *test)
{
	struct v4l2_ctrl_av1_tile_group_entry e[6] = {};

	avd_av1_test_layout(e, 2, 3);
	KUNIT_EXPECT_EQ(test, avd_av1_check_tiles(NULL, 2, 3, e, 6,
						  AVD_TEST_PAYLOAD), 0);
	/* Entries past the frame's tiles are not looked at. */
	e[5].tile_row = U32_MAX;
	KUNIT_EXPECT_EQ(test, avd_av1_check_tiles(NULL, 1, 3, e, 6,
						  AVD_TEST_PAYLOAD), 0);
	/* No tiles, no entries. */
	KUNIT_EXPECT_EQ(test, avd_av1_check_tiles(NULL, 0, 0, e, 0,
						  AVD_TEST_PAYLOAD), 0);
}

static void avd_av1_tiles_count_test(struct kunit *test)
{
	struct v4l2_ctrl_av1_tile_group_entry e[6] = {};

	avd_av1_test_layout(e, 2, 3);
	KUNIT_EXPECT_EQ(test, avd_av1_check_tiles(NULL, 2, 3, e, 5,
						  AVD_TEST_PAYLOAD), -EINVAL);
	KUNIT_EXPECT_EQ(test, avd_av1_check_tiles(NULL, V4L2_AV1_MAX_TILE_ROWS + 1,
						  1, e, 6, AVD_TEST_PAYLOAD),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, avd_av1_check_tiles(NULL, 1,
						  V4L2_AV1_MAX_TILE_COLS + 1,
						  e, 6, AVD_TEST_PAYLOAD),
			-EINVAL);
}

static void avd_av1_tiles_extent_test(struct kunit *test)
{
	struct v4l2_ctrl_av1_tile_group_entry e[6] = {};

	avd_av1_test_layout(e, 2, 3);
	/* The last tile ends exactly at the payload's end. */
	KUNIT_EXPECT_EQ(test, avd_av1_check_tiles(NULL, 2, 3, e, 6, 600), 0);
	KUNIT_EXPECT_EQ(test, avd_av1_check_tiles(NULL, 2, 3, e, 6, 599),
			-EINVAL);
	e[2].tile_offset = U32_MAX;
	KUNIT_EXPECT_EQ(test, avd_av1_check_tiles(NULL, 2, 3, e, 6,
						  AVD_TEST_PAYLOAD), -EINVAL);
	e[2].tile_offset = 200;
	e[2].tile_size = U32_MAX;
	KUNIT_EXPECT_EQ(test, avd_av1_check_tiles(NULL, 2, 3, e, 6,
						  AVD_TEST_PAYLOAD), -EINVAL);
}

struct avd_av1_rowcol_case {
	const char *desc;
	unsigned int idx;
	u32 tile_row;
	u32 tile_col;
	int ret;
};

/* Entry idx of a 2x3 layout gets tile_row/tile_col; every other entry is valid. */
static const struct avd_av1_rowcol_case avd_av1_rowcol_cases[] = {
	{ "last row and column", 5, 1, 2, 0 },
	{ "row equals tile_rows", 5, 2, 2, -EINVAL },
	{ "column equals tile_cols", 5, 1, 3, -EINVAL },
	{ "first entry, row equals tile_rows", 0, 2, 0, -EINVAL },
	{ "row past the tile_info arrays", 3, V4L2_AV1_MAX_TILE_ROWS + 1, 0, -EINVAL },
	{ "column past the tile_info arrays", 3, 0, V4L2_AV1_MAX_TILE_COLS + 1, -EINVAL },
	{ "huge row", 1, 0x3fffffff, 0, -EINVAL },
	{ "huge column", 1, 0, 0x3fffffff, -EINVAL },
	{ "row U32_MAX", 4, U32_MAX, 1, -EINVAL },
	{ "column U32_MAX", 4, 1, U32_MAX, -EINVAL },
};

KUNIT_ARRAY_PARAM_DESC(avd_av1_rowcol, avd_av1_rowcol_cases, desc);

static void avd_av1_tiles_rowcol_test(struct kunit *test)
{
	const struct avd_av1_rowcol_case *c = test->param_value;
	struct v4l2_ctrl_av1_tile_group_entry e[6] = {};

	avd_av1_test_layout(e, 2, 3);
	e[c->idx].tile_row = c->tile_row;
	e[c->idx].tile_col = c->tile_col;
	KUNIT_EXPECT_EQ(test, avd_av1_check_tiles(NULL, 2, 3, e, 6,
						  AVD_TEST_PAYLOAD), c->ret);
}

/*
 * The run takes its own copy of the tile-group entries: replacing and freeing
 * the control's storage afterwards, as setting a larger array does, leaves
 * the copy and its count intact.
 */
static void avd_av1_copy_tile_group_test(struct kunit *test)
{
	struct v4l2_ctrl_av1_tile_group_entry expect[6] = {};
	struct v4l2_ctrl_av1_tile_group_entry *src, *bigger, *copy;
	struct v4l2_ctrl_handler *hdl;
	struct v4l2_ctrl *ctrl;
	unsigned int entries = 0;

	hdl = kunit_kzalloc(test, sizeof(*hdl), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, hdl);
	ctrl = kunit_kzalloc(test, sizeof(*ctrl), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctrl);
	KUNIT_ASSERT_EQ(test, v4l2_ctrl_handler_init(hdl, 0), 0);

	src = kcalloc(ARRAY_SIZE(expect), sizeof(*src), GFP_KERNEL);
	bigger = kcalloc(V4L2_AV1_MAX_TILE_COUNT, sizeof(*bigger), GFP_KERNEL);
	if (!src || !bigger) {
		kfree(src);
		kfree(bigger);
		v4l2_ctrl_handler_free(hdl);
		KUNIT_FAIL(test, "out of memory");
		return;
	}
	avd_av1_test_layout(expect, 2, 3);
	memcpy(src, expect, sizeof(expect));
	ctrl->handler = hdl;
	ctrl->elems = ARRAY_SIZE(expect);
	ctrl->elem_size = sizeof(*src);
	ctrl->p_cur.p = src;

	copy = avd_av1_copy_tile_group(ctrl, &entries);
	KUNIT_EXPECT_EQ(test, entries, ARRAY_SIZE(expect));

	/* A larger array replaces and frees the old storage. */
	memset(bigger, 0xff, V4L2_AV1_MAX_TILE_COUNT * sizeof(*bigger));
	ctrl->p_cur.p = bigger;
	ctrl->elems = V4L2_AV1_MAX_TILE_COUNT;
	memset(src, 0xff, sizeof(expect));
	kfree(src);

	if (copy) {
		KUNIT_EXPECT_MEMEQ(test, copy, expect, sizeof(expect));
		KUNIT_EXPECT_EQ(test, avd_av1_check_tiles(NULL, 2, 3, copy,
							  entries,
							  AVD_TEST_PAYLOAD), 0);
	} else {
		KUNIT_FAIL(test, "no copy");
	}
	KUNIT_EXPECT_EQ(test, entries, ARRAY_SIZE(expect));

	kfree(copy);
	kfree(bigger);
	v4l2_ctrl_handler_free(hdl);
}

struct avd_av1_size_case {
	const char *desc;
	u32 width;
	u32 height;
	u32 upscaled_width;
	bool superres;
	int ret;
	u8 denom;
};

/* Frames for 1920x1088 CAPTURE buffers. */
static const struct avd_av1_size_case avd_av1_size_cases[] = {
	{ "frame of the buffer size", 1920, 1088, 1920, false, 0 },
	{ "smaller frame", 1280, 720, 1280, false, 0 },
	{ "one sample", 1, 1, 1, false, -EINVAL },
	{ "superres to the buffer width", 960, 1080, 1920, true, 0, 16 },
	{ "superres to a smaller width", 1000, 1080, 1280, true, 0, 16 },
	{ "superres with equal widths", 1920, 1080, 1920, true, 0, 16 },
	{ "frame wider than the buffer", 1921, 1080, 1921, false, -EINVAL },
	{ "frame higher than the buffer", 1920, 1089, 1920, false, -EINVAL },
	{ "frame width wraps", 0, 1080, 1920, false, -EINVAL },
	{ "frame height wraps", 1920, 0, 1920, false, -EINVAL },
	{ "no upscaled width", 1920, 1080, 0, false, -EINVAL },
	{ "no upscaled width, superres", 1920, 1080, 0, true, -EINVAL, 16 },
	{ "upscaled width below the frame's", 1920, 1080, 1919, true, -EINVAL, 16 },
	{ "upscaled width past the buffer", 960, 1080, 1921, true, -EINVAL, 16 },
	{ "huge upscaled width", 960, 1080, U32_MAX, true, -EINVAL, 16 },
	{ "upscaled width without superres", 960, 1080, 1920, false, -EINVAL },
	{ "superres, smallest denominator", 1072, 1080, 1920, true, 0, 9 },
	{ "superres, no denominator", 960, 1080, 1920, true, -EINVAL, 0 },
	{ "superres, denominator below 9", 960, 1080, 1920, true, -EINVAL, 8 },
	{ "smallest frame", 16, 16, 16, false, 0, 0 },
	{ "narrower than 16", 8, 16, 8, false, -EINVAL, 0 },
	{ "shorter than 16", 32, 8, 32, false, -EINVAL, 0 },
	{ "4x4", 4, 4, 4, false, -EINVAL, 0 },
};

KUNIT_ARRAY_PARAM_DESC(avd_av1_size, avd_av1_size_cases, desc);

static void avd_av1_frame_size_test(struct kunit *test)
{
	const struct avd_av1_size_case *c = test->param_value;
	struct v4l2_ctrl_av1_frame *frame;

	frame = kunit_kzalloc(test, sizeof(*frame), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, frame);
	frame->frame_width_minus_1 = c->width - 1;
	frame->frame_height_minus_1 = c->height - 1;
	frame->upscaled_width = c->upscaled_width;
	frame->superres_denom = c->denom;
	if (c->superres)
		frame->flags |= V4L2_AV1_FRAME_FLAG_USE_SUPERRES;

	KUNIT_EXPECT_EQ(test, avd_av1_check_frame_size(frame, 1920, 1088),
			c->ret);
}

/*
 * A frame that does not fit the CAPTURE format is refused when the control
 * is set, once CAPTURE buffers are allocated and the format can no longer
 * follow it.
 */
static void avd_av1_try_frame_size_test(struct kunit *test)
{
	static const struct v4l2_ctrl_config cfg = {
		.id = V4L2_CID_STATELESS_AV1_FRAME,
	};
	struct v4l2_m2m_ctx *m2m_ctx;
	struct v4l2_ctrl_av1_frame *frame;
	struct v4l2_ctrl *ctrl;
	struct avd_ctx *ctx;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	m2m_ctx = kunit_kzalloc(test, sizeof(*m2m_ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, m2m_ctx);
	ctx->fh.m2m_ctx = m2m_ctx;
	ctx->decoded_fmt.fmt.pix_mp.width = 1920;
	ctx->decoded_fmt.fmt.pix_mp.height = 1088;

	v4l2_ctrl_handler_init(&ctx->ctrl_hdl, 1);
	ctrl = v4l2_ctrl_new_custom(&ctx->ctrl_hdl, &cfg, NULL);
	KUNIT_ASSERT_EQ(test, ctx->ctrl_hdl.error, 0);
	KUNIT_ASSERT_NOT_NULL(test, ctrl);
	frame = ctrl->p_new.p_av1_frame;

	/* No buffers: the format may still be set to the stream's size. */
	frame->frame_width_minus_1 = 3839;
	frame->frame_height_minus_1 = 2159;
	frame->upscaled_width = 3840;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), 0);

	m2m_ctx->cap_q_ctx.q.is_busy = 1;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);
	frame->frame_width_minus_1 = 1919;
	frame->frame_height_minus_1 = 1079;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);
	frame->upscaled_width = 1920;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), 0);
	frame->upscaled_width = 0;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);

	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
}

struct avd_av1_tile_case {
	const char *desc;
	u16 width, height;
	bool sb128;
	u8 cols, rows;
	/* mi_*_starts and *_in_sbs_minus_1 of the first tiles */
	u32 col_start[3], col_sbs[3];
	u32 row_start[3], row_sbs[3];
	u8 context_tile;
	int ret;
};

/*
 * 1920x1080 is 480x270 MI units: 30x17 superblocks of 64, 15x9 of 128.
 * Two uniform tiles per dimension are 15+15 columns and 9+8 rows.
 */
static const struct avd_av1_tile_case avd_av1_tile_cases[] = {
	{ "64x64, one tile", 64, 64, false, 1, 1, {0}, {0}, {0}, {0}, 0, 0 },
	{ "64x64, 4096x4096 superblock tile", 64, 64, false, 1, 1,
	  {0}, {4095}, {0}, {4095}, 0, -EINVAL },
	{ "64x64, tile one superblock too wide", 64, 64, false, 1, 1,
	  {0}, {1}, {0}, {0}, 0, -EINVAL },
	{ "64x64, tile one superblock too high", 64, 64, false, 1, 1,
	  {0}, {0}, {0}, {1}, 0, -EINVAL },
	{ "66x66, two partial superblocks", 66, 66, false, 2, 2,
	  {0, 16}, {0, 0}, {0, 16}, {0, 0}, 0, 0 },
	{ "1080p, one tile", 1920, 1080, false, 1, 1, {0}, {29}, {0}, {16}, 0, 0 },
	{ "1080p, 2x2 tiles", 1920, 1080, false, 2, 2,
	  {0, 240}, {14, 14}, {0, 144}, {8, 7}, 0, 0 },
	{ "1080p, 128x128 superblocks", 1920, 1080, true, 1, 1,
	  {0}, {14}, {0}, {8}, 0, 0 },
	{ "1080p, 64x64 layout with 128x128 superblocks", 1920, 1080, true, 1, 1,
	  {0}, {29}, {0}, {16}, 0, -EINVAL },
	{ "1080p, second column one MI early", 1920, 1080, false, 2, 1,
	  {0, 239}, {14, 14}, {0}, {16}, 0, -EINVAL },
	{ "1080p, second row one superblock late", 1920, 1080, false, 1, 2,
	  {0}, {29}, {0, 160}, {8, 7}, 0, -EINVAL },
	{ "1080p, first column not at 0", 1920, 1080, false, 1, 1,
	  {16}, {29}, {0}, {16}, 0, -EINVAL },
	{ "1080p, columns short of the frame", 1920, 1080, false, 2, 1,
	  {0, 240}, {14, 13}, {0}, {16}, 0, -EINVAL },
	{ "1080p, columns past the frame", 1920, 1080, false, 2, 1,
	  {0, 240}, {14, 15}, {0}, {16}, 0, -EINVAL },
	{ "1080p, third column past the frame", 1920, 1080, false, 3, 1,
	  {0, 240, 480}, {14, 14, 0}, {0}, {16}, 0, -EINVAL },
	{ "1080p, largest width", 1920, 1080, false, 1, 1,
	  {0}, {U32_MAX}, {0}, {16}, 0, -EINVAL },
	{ "1080p, width wrapping to the next column", 1920, 1080, false, 2, 1,
	  {0, 0}, {U32_MAX, 29}, {0}, {16}, 0, -EINVAL },
	{ "1080p, largest height", 1920, 1080, false, 1, 1,
	  {0}, {29}, {0}, {U32_MAX}, 0, -EINVAL },
	{ "1080p, no tiles", 1920, 1080, false, 0, 0, {}, {}, {}, {}, 0, -EINVAL },
	{ "1080p, no columns", 1920, 1080, false, 0, 1, {}, {}, {0}, {16}, 0, -EINVAL },
	{ "1080p, more columns than tile_info has", 1920, 1080, false,
	  V4L2_AV1_MAX_TILE_COLS + 1, 1, {0}, {0}, {0}, {16}, 0, -EINVAL },
	{ "1080p, CDFs from the last tile", 1920, 1080, false, 2, 2,
	  {0, 240}, {14, 14}, {0, 144}, {8, 7}, 3, 0 },
	{ "1080p, CDFs from past the tiles", 1920, 1080, false, 2, 2,
	  {0, 240}, {14, 14}, {0, 144}, {8, 7}, 4, -EINVAL },
};

KUNIT_ARRAY_PARAM_DESC(avd_av1_tile, avd_av1_tile_cases, desc);

/* The tiles cover the frame's superblock grid, no more and no less. */
static void avd_av1_tile_info_test(struct kunit *test)
{
	const struct avd_av1_tile_case *c = test->param_value;
	struct v4l2_ctrl_av1_sequence seq = {
		.flags = c->sb128 ? V4L2_AV1_SEQUENCE_FLAG_USE_128X128_SUPERBLOCK : 0,
	};
	struct v4l2_ctrl_av1_frame *frame;
	struct v4l2_av1_tile_info *t;
	unsigned int i;

	frame = kunit_kzalloc(test, sizeof(*frame), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, frame);
	frame->frame_width_minus_1 = c->width - 1;
	frame->frame_height_minus_1 = c->height - 1;
	frame->upscaled_width = c->width;
	t = &frame->tile_info;
	t->tile_cols = c->cols;
	t->tile_rows = c->rows;
	t->context_update_tile_id = c->context_tile;
	for (i = 0; i < ARRAY_SIZE(c->col_start); i++) {
		t->mi_col_starts[i] = c->col_start[i];
		t->width_in_sbs_minus_1[i] = c->col_sbs[i];
		t->mi_row_starts[i] = c->row_start[i];
		t->height_in_sbs_minus_1[i] = c->row_sbs[i];
	}

	KUNIT_EXPECT_EQ(test, avd_av1_check_tile_info(NULL, &seq, frame), c->ret);
}

static void avd_av1_shear_params_reset_test(struct kunit *test)
{
	static const s32 nonpos_mat[6] = { 0, 0, 0, 128, 256, 65536 };
	static const s32 neg_mat[6] = { 0, 0, -65536, 128, 256, 65536 };
	s64 alpha = 640, beta = -320, gamma = 128, delta = -64;

	avd_av1_dec_get_shear_params(nonpos_mat, &alpha, &beta, &gamma, &delta);
	KUNIT_EXPECT_EQ(test, alpha, 0);
	KUNIT_EXPECT_EQ(test, beta, 0);
	KUNIT_EXPECT_EQ(test, gamma, 0);
	KUNIT_EXPECT_EQ(test, delta, 0);

	alpha = 128;
	beta = 256;
	gamma = -128;
	delta = -256;
	avd_av1_dec_get_shear_params(neg_mat, &alpha, &beta, &gamma, &delta);
	KUNIT_EXPECT_EQ(test, alpha, 0);
	KUNIT_EXPECT_EQ(test, beta, 0);
	KUNIT_EXPECT_EQ(test, gamma, 0);
	KUNIT_EXPECT_EQ(test, delta, 0);
}

static void avd_av1_shear_params_overflow_test(struct kunit *test)
{
	/* Identity affine matrix produces zero shear parameters. */
	static const s32 ident[6] = { 0, 0, 1 << 16, 0, 0, 1 << 16 };
	/*
	 * mat[2] = 1, mat[4] = 0x10000 -> gv >> 14 == 2^32, which truncates
	 * to 0 if cast to int before clamping to [S16_MIN, S16_MAX].
	 */
	static const s32 gamma_wrap_zero[6] = { 0, 0, 1, 0, 0x10000, 1 << 16 };
	/*
	 * mat[2] = 1, mat[4] = 0x8000 -> gv >> 14 == 2^31, which truncates
	 * to S32_MIN (negative) if cast to int before clamping.
	 */
	static const s32 gamma_wrap_sign[6] = { 0, 0, 1, 0, 0x8000, 1 << 16 };
	/*
	 * mat[3] * mat[4] * y == 2^64 overflows s64 to 0 when multiplied
	 * directly, masking a large negative delta.
	 */
	static const s32 delta_mul_ovf[6] = {
		0, 0, 1 << 16, 1 << 25, 1 << 25, 1 << 16
	};
	/* Extreme negative inputs must saturate cleanly without UB. */
	static const s32 extreme_min[6] = {
		0, 0, S32_MAX, S32_MIN, S32_MIN, S32_MIN
	};
	s64 alpha, beta, gamma, delta;

	avd_av1_dec_get_shear_params(ident, &alpha, &beta, &gamma, &delta);
	KUNIT_EXPECT_EQ(test, alpha, 0);
	KUNIT_EXPECT_EQ(test, beta, 0);
	KUNIT_EXPECT_EQ(test, gamma, 0);
	KUNIT_EXPECT_EQ(test, delta, 0);

	avd_av1_dec_get_shear_params(gamma_wrap_zero, &alpha, &beta, &gamma,
				     &delta);
	KUNIT_EXPECT_EQ(test, gamma, 32768);

	avd_av1_dec_get_shear_params(gamma_wrap_sign, &alpha, &beta, &gamma,
				     &delta);
	KUNIT_EXPECT_EQ(test, gamma, 32768);

	avd_av1_dec_get_shear_params(delta_mul_ovf, &alpha, &beta, &gamma,
				     &delta);
	KUNIT_EXPECT_EQ(test, delta, -32768);

	avd_av1_dec_get_shear_params(extreme_min, &alpha, &beta, &gamma,
				     &delta);
	KUNIT_EXPECT_EQ(test, alpha, 32768);
	KUNIT_EXPECT_EQ(test, beta, -32768);
	KUNIT_EXPECT_EQ(test, gamma, -32768);
	KUNIT_EXPECT_EQ(test, delta, -32768);
}

static void avd_av1_try_sequence_order_hint_test(struct kunit *test)
{
	static const struct v4l2_ctrl_config cfg = {
		.id = V4L2_CID_STATELESS_AV1_SEQUENCE,
	};
	const u32 base_flags = V4L2_AV1_SEQUENCE_FLAG_SUBSAMPLING_X |
			       V4L2_AV1_SEQUENCE_FLAG_SUBSAMPLING_Y;
	struct v4l2_ctrl_av1_sequence *seq;
	struct v4l2_ctrl *ctrl;
	struct avd_ctx *ctx;
	u8 bits;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);

	v4l2_ctrl_handler_init(&ctx->ctrl_hdl, 1);
	ctrl = v4l2_ctrl_new_custom(&ctx->ctrl_hdl, &cfg, NULL);
	KUNIT_ASSERT_EQ(test, ctx->ctrl_hdl.error, 0);
	KUNIT_ASSERT_NOT_NULL(test, ctrl);
	seq = ctrl->p_new.p_av1_sequence;

	seq->seq_profile = 0;
	seq->bit_depth = 8;
	seq->flags = base_flags;
	seq->order_hint_bits = 0;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), 0);

	/* Order hint disabled must carry order_hint_bits == 0. */
	seq->order_hint_bits = 8;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);

	/* Order hint enabled requires order_hint_bits in 1..8 (AV1 5.5.1). */
	seq->flags = base_flags | V4L2_AV1_SEQUENCE_FLAG_ENABLE_ORDER_HINT;
	seq->order_hint_bits = 0;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);

	for (bits = 1; bits <= 8; bits++) {
		seq->order_hint_bits = bits;
		KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), 0);
	}

	seq->order_hint_bits = 9;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);
	seq->order_hint_bits = 32;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);
	seq->order_hint_bits = 255;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);

	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
}

static void avd_av1_get_dist_test(struct kunit *test)
{
	struct v4l2_ctrl_av1_sequence seq = {};

	/* Disabled or out-of-range bit widths must return 0 safely. */
	seq.order_hint_bits = 0;
	KUNIT_EXPECT_EQ(test, avd_av1_get_dist(&seq, 10, 5), 0);

	seq.order_hint_bits = 8;
	KUNIT_EXPECT_EQ(test, avd_av1_get_dist(&seq, 10, 5), 5);
	KUNIT_EXPECT_EQ(test, avd_av1_get_dist(&seq, 5, 10), -5);
	KUNIT_EXPECT_EQ(test, avd_av1_get_dist(&seq, 2, 254), 4);
	KUNIT_EXPECT_EQ(test, avd_av1_get_dist(&seq, 254, 2), -4);

	seq.order_hint_bits = 9;
	KUNIT_EXPECT_EQ(test, avd_av1_get_dist(&seq, 10, 5), 0);
	seq.order_hint_bits = 32;
	KUNIT_EXPECT_EQ(test, avd_av1_get_dist(&seq, 10, 5), 0);
	seq.order_hint_bits = 255;
	KUNIT_EXPECT_EQ(test, avd_av1_get_dist(&seq, 10, 5), 0);
}

static void avd_av1_try_frame_params_test(struct kunit *test)
{
	static const struct v4l2_ctrl_config cfg = {
		.id = V4L2_CID_STATELESS_AV1_FRAME,
	};
	struct v4l2_m2m_ctx *m2m_ctx;
	struct v4l2_ctrl_av1_frame *frame;
	struct v4l2_ctrl *ctrl;
	struct avd_ctx *ctx;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	m2m_ctx = kunit_kzalloc(test, sizeof(*m2m_ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, m2m_ctx);
	ctx->fh.m2m_ctx = m2m_ctx;

	v4l2_ctrl_handler_init(&ctx->ctrl_hdl, 1);
	ctrl = v4l2_ctrl_new_custom(&ctx->ctrl_hdl, &cfg, NULL);
	KUNIT_ASSERT_EQ(test, ctx->ctrl_hdl.error, 0);
	KUNIT_ASSERT_NOT_NULL(test, ctrl);
	frame = ctrl->p_new.p_av1_frame;

	/* Valid baseline frame with no primary reference. */
	memset(frame, 0, sizeof(*frame));
	frame->primary_ref_frame = 7;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), 0);

	/* Out-of-range primary_ref_frame or invalid primary ref_frame_idx. */
	frame->primary_ref_frame = 8;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);
	frame->primary_ref_frame = 255;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);
	frame->primary_ref_frame = 0;
	frame->ref_frame_idx[0] = -1;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);
	frame->ref_frame_idx[0] = V4L2_AV1_TOTAL_REFS_PER_FRAME;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);
	frame->ref_frame_idx[0] = 0;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), 0);

	/*
	 * Skip-mode references must be inter frames 1..7 (AV1 6.8.22); 0
	 * underflows skip_mode_frame[i] - 1 and >7 wraps the 3-bit field.
	 */
	frame->flags = V4L2_AV1_FRAME_FLAG_SKIP_MODE_ALLOWED;
	frame->skip_mode_frame[0] = V4L2_AV1_REF_INTRA_FRAME;
	frame->skip_mode_frame[1] = V4L2_AV1_REF_LAST_FRAME;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);
	frame->skip_mode_frame[0] = V4L2_AV1_REF_LAST_FRAME;
	frame->skip_mode_frame[1] = V4L2_AV1_REF_INTRA_FRAME;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);
	frame->skip_mode_frame[0] = V4L2_AV1_REF_ALTREF_FRAME + 1;
	frame->skip_mode_frame[1] = V4L2_AV1_REF_LAST_FRAME;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);
	frame->skip_mode_frame[0] = V4L2_AV1_REF_LAST_FRAME;
	frame->skip_mode_frame[1] = V4L2_AV1_REF_ALTREF_FRAME;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), 0);

	/*
	 * Loop restoration unit shifts: lr_unit_shift is 0..2 (3 overflows
	 * the 2-bit AV1_LR_UNIT0 field to 0) and lr_uv_shift is 0..1; per
	 * AV1 5.9.20 lr_unit_shift == 0 with lr_uv_shift == 1 is valid on
	 * 4:2:0 64x64 superblocks (64 luma, 32 chroma -> unit codes 1, 0, 0).
	 */
	frame->flags = 0;
	frame->loop_restoration.flags = V4L2_AV1_LOOP_RESTORATION_FLAG_USES_LR;
	frame->loop_restoration.lr_unit_shift = 3;
	frame->loop_restoration.lr_uv_shift = 0;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);
	frame->loop_restoration.lr_unit_shift = 2;
	frame->loop_restoration.lr_uv_shift = 2;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);
	frame->loop_restoration.lr_unit_shift = 0;
	frame->loop_restoration.lr_uv_shift = 1;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), 0);
	frame->loop_restoration.lr_unit_shift = 2;
	frame->loop_restoration.lr_uv_shift = 1;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), 0);
	frame->loop_restoration.lr_unit_shift = 0;
	frame->loop_restoration.lr_uv_shift = 0;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), 0);

	/* Out-of-range restoration types must not wrap 2-bit AV1_LR_TYPE*. */
	frame->loop_restoration.frame_restoration_type[1] =
		V4L2_AV1_FRAME_RESTORE_SWITCHABLE + 1;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), -EINVAL);
	frame->loop_restoration.frame_restoration_type[1] =
		V4L2_AV1_FRAME_RESTORE_SWITCHABLE;
	KUNIT_EXPECT_EQ(test, avd_av1_fmt_ops.try_ctrl(ctx, ctrl), 0);

	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
}

static void avd_av1_hdr_common_order_hint_test(struct kunit *test)
{
	struct v4l2_ctrl_av1_sequence seq = {
		.bit_depth = 8,
		.flags = V4L2_AV1_SEQUENCE_FLAG_SUBSAMPLING_X |
			 V4L2_AV1_SEQUENCE_FLAG_SUBSAMPLING_Y,
		.order_hint_bits = 0,
	};
	struct v4l2_ctrl_av1_frame *frame;
	u32 hdr;

	frame = kunit_kzalloc(test, sizeof(*frame), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, frame);

	/*
	 * With ENABLE_ORDER_HINT clear, order_hint_bits is 0; bits 3:1 must
	 * stay 0 rather than underflowing (0 - 1) into 7.
	 */
	hdr = avd_av1_hdr_common(&seq, frame);
	KUNIT_EXPECT_EQ(test, (hdr >> 1) & 7U, 0U);
	KUNIT_EXPECT_EQ(test, (hdr >> 4) & 1U, 0U);

	/* With ENABLE_ORDER_HINT set, bits 3:1 encode order_hint_bits - 1. */
	seq.flags |= V4L2_AV1_SEQUENCE_FLAG_ENABLE_ORDER_HINT;
	for (u8 bits = 1; bits <= 8; bits++) {
		seq.order_hint_bits = bits;
		hdr = avd_av1_hdr_common(&seq, frame);
		KUNIT_EXPECT_EQ(test, (hdr >> 1) & 7U, (u32)(bits - 1));
		KUNIT_EXPECT_EQ(test, (hdr >> 4) & 1U, 1U);
	}
}

static void avd_av1_preamble_dst_len_test(struct kunit *test)
{
	static const struct {
		const char *desc;
		u32 dst_len;
		int expect_ret;
	} cases[] = {
		{ "normal 1080p unaligned", 7000064U + 79U, 0 },
		{ "2 GiB INT_MIN boundary", 0x80000000U, 0 },
		{ "2 GiB + 16 MiB", 0x81000000U, 0 },
		{ "U32_MAX unaligned", U32_MAX, 0 },
		{ "exact color tail fit", 138240U, 0 },
		{ "one byte short of color tail", 138240U - 1U, -EINVAL },
		{ "undersized 4 KiB", 4096U, -EINVAL },
	};
	const dma_addr_t y_out = 0x120000000ULL;
	const u64 color_sz = 138240ULL;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		dma_addr_t color = 0;
		u64 aligned_dst = (u64)cases[i].dst_len & ~255ULL;
		int ret;

		ret = avd_av1_kunit_preamble_addrs(cases[i].dst_len, y_out,
						   &color);
		KUNIT_EXPECT_EQ_MSG(test, ret, cases[i].expect_ret, "%s",
				    cases[i].desc);
		if (cases[i].expect_ret)
			continue;

		KUNIT_EXPECT_EQ_MSG(test, color, y_out + aligned_dst - color_sz,
				    "%s", cases[i].desc);
	}
}

static void avd_av1_expect_noncoherent_state(struct kunit *test,
					     unsigned int nbanks)
{
	struct avd_av1_kunit_state_result res = {};

	KUNIT_ASSERT_EQ(test, avd_av1_kunit_noncoherent_state(nbanks, &res), 0);
	KUNIT_EXPECT_TRUE(test, res.dst_cap_untouched);
	KUNIT_EXPECT_TRUE(test, res.probs_out_off_capture);
	KUNIT_EXPECT_TRUE(test, res.updated_cdf_survived);
	KUNIT_EXPECT_TRUE(test, res.preserved_cdf_survived);
	KUNIT_EXPECT_TRUE(test, res.error_preserved_cdf);
	KUNIT_EXPECT_TRUE(test, res.seg_off_capture);
	KUNIT_EXPECT_TRUE(test, res.hw_seg_copied);
	KUNIT_EXPECT_TRUE(test, res.cpu_seg_survived);
	KUNIT_EXPECT_TRUE(test, res.prev_seg_uses_driver_buf);
	KUNIT_EXPECT_TRUE(test, res.disabled_seg_zeroed);
	KUNIT_EXPECT_TRUE(test, res.null_vaddr_ok);
}

static void avd_av1_noncoherent_single_bank_test(struct kunit *test)
{
	avd_av1_expect_noncoherent_state(test, 1);
}

static void avd_av1_noncoherent_multibank_test(struct kunit *test)
{
	avd_av1_expect_noncoherent_state(test, 2);
}

static void avd_av1_multibank_overlap_state_test(struct kunit *test)
{
	bool cdf_inherited = false;
	bool seg_isolated = false;
	bool retired_cdf_survived = false;
	bool dst_cap_untouched = false;

	KUNIT_ASSERT_EQ(test,
			avd_av1_kunit_multibank_overlap(&cdf_inherited,
							&seg_isolated,
							&retired_cdf_survived,
							&dst_cap_untouched),
			0);
	KUNIT_EXPECT_TRUE(test, cdf_inherited);
	KUNIT_EXPECT_TRUE(test, seg_isolated);
	KUNIT_EXPECT_TRUE(test, retired_cdf_survived);
	KUNIT_EXPECT_TRUE(test, dst_cap_untouched);
}

static void avd_av1_adjust_decoded_fmt_tail_test(struct kunit *test)
{
	struct v4l2_pix_format_mplane pix = {
		.width = 1920,
		.height = 1080,
		.plane_fmt[0].sizeimage = 1000,
	};

	avd_av1_fmt_ops.adjust_decoded_fmt(NULL, &pix);
	/* 1000 aligned to 256 (1024) + aligned 1080p motion field (138240). */
	KUNIT_EXPECT_EQ(test, pix.plane_fmt[0].sizeimage, 1024U + 138240U);
}

static struct kunit_case avd_av1_test_cases[] = {
	KUNIT_CASE(avd_av1_tiles_valid_test),
	KUNIT_CASE(avd_av1_tiles_count_test),
	KUNIT_CASE(avd_av1_tiles_extent_test),
	KUNIT_CASE_PARAM(avd_av1_tiles_rowcol_test, avd_av1_rowcol_gen_params),
	KUNIT_CASE(avd_av1_copy_tile_group_test),
	KUNIT_CASE_PARAM(avd_av1_frame_size_test, avd_av1_size_gen_params),
	KUNIT_CASE(avd_av1_try_frame_size_test),
	KUNIT_CASE_PARAM(avd_av1_tile_info_test, avd_av1_tile_gen_params),
	KUNIT_CASE(avd_av1_shear_params_reset_test),
	KUNIT_CASE(avd_av1_shear_params_overflow_test),
	KUNIT_CASE(avd_av1_try_sequence_order_hint_test),
	KUNIT_CASE(avd_av1_get_dist_test),
	KUNIT_CASE(avd_av1_try_frame_params_test),
	KUNIT_CASE(avd_av1_hdr_common_order_hint_test),
	KUNIT_CASE(avd_av1_preamble_dst_len_test),
	KUNIT_CASE(avd_av1_noncoherent_single_bank_test),
	KUNIT_CASE(avd_av1_noncoherent_multibank_test),
	KUNIT_CASE(avd_av1_multibank_overlap_state_test),
	KUNIT_CASE(avd_av1_adjust_decoded_fmt_tail_test),
	{}
};

static struct kunit_suite avd_av1_test_suite = {
	.name = "apple-avd-av1",
	.test_cases = avd_av1_test_cases,
};

kunit_test_suite(avd_av1_test_suite);
