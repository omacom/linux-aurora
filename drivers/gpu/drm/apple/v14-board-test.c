// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * The 14.x IOMFB board records: which record a DCP gets with which panel node,
 * and which DCP firmware image a record admits. The J516C (T6031) record
 * admits only the T6030 image, whose IOMFB layouts were validated, and
 * refuses every other. Which DCPs stamp their swaps: the internal panel of a
 * T6030 board, the J516C record and the J504 ProMotion panel; the J514C and
 * 60 Hz Air T8122 panels and external processors keep zero timestamps, byte
 * for byte.
 */
#include <kunit/test.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "dcp-internal.h"
#include "iomfb_v14_7_board.h"
#include "iomfb_v14_7_swap.h"

#define T6030_DCP_IMAGE	"DDF38191-93B3-324A-BC8F-643006F5AC82"
#define J613_DCP_IMAGE	"90F849E1-B422-367E-B389-50246F8DEC47"
#define J516C_DCP_IMAGE	"F493F03E-CC40-3D89-9A08-5F259BA2B246"

struct board_ctx {
	const char *dcp;
	const char *panel;		/* the DCP's panel node compatible; NULL: none */
};

static bool board_ctx_dcp_is(const void *ctx, const char *compat)
{
	const struct board_ctx *c = ctx;

	return !strcmp(c->dcp, compat);
}

static bool board_ctx_panel_is(const void *ctx, const char *compat)
{
	const struct board_ctx *c = ctx;

	return c->panel && !strcmp(c->panel, compat);
}

/* The record of a DCP with compatible @dcp and a panel node @panel (NULL: none). */
static const struct dcp_v14_board *board_for(const char *dcp, const char *panel, bool *known)
{
	const struct board_ctx ctx = { .dcp = dcp, .panel = panel };

	return dcp_v14_board_select(board_ctx_dcp_is, board_ctx_panel_is, &ctx, known);
}

/* The panel nodes the board device trees put under the DCP. */
static const char j516[] = "apple,panel-j516";	/* J516S, J516C, J516M */
static const char j514[] = "apple,panel-j514";	/* J514S, J514C, J514M */
static const char j613[] = "apple,panel-j613";
static const char j615[] = "apple,panel-j615";
static const char j504[] = "apple,panel-j504";

static void v14_board_j516c(struct kunit *test)
{
	const struct dcp_v14_board *b;
	bool known;

	b = board_for("apple,t6031-dcp", j516, &known);
	KUNIT_ASSERT_NOT_NULL(test, b);
	KUNIT_EXPECT_TRUE(test, known);
	KUNIT_EXPECT_STREQ(test, b->name, "J516C");
	KUNIT_EXPECT_STREQ(test, b->debugfs, "dcp-j516c");
	KUNIT_EXPECT_STREQ(test, b->panel, j516);
	KUNIT_EXPECT_STREQ(test, b->handoff, "apple,t6031-handoff");
	KUNIT_EXPECT_STREQ(test, b->firmware_uuid, J516C_DCP_IMAGE);
	KUNIT_EXPECT_EQ(test, b->panel_width, 3456);
	KUNIT_EXPECT_EQ(test, b->panel_height, 2234);
	KUNIT_EXPECT_TRUE(test, b->promotion);
	KUNIT_EXPECT_TRUE(test, b->log_bringup);
	/* No colour matrix method is known for this board. */
	KUNIT_EXPECT_EQ(test, b->ctm_set, 0);
	KUNIT_EXPECT_EQ(test, b->ctm_get, 0);
}

/*
 * The J514C: the same T6031 DCP and image on the 3024x1964 J514 panel, with
 * the J516C's stamps, nits block and base EDID, the first boots logged.
 */
static void v14_board_j514c(struct kunit *test)
{
	const struct dcp_v14_board *b;
	bool known;

	b = board_for("apple,t6031-dcp", j514, &known);
	KUNIT_ASSERT_NOT_NULL(test, b);
	KUNIT_EXPECT_TRUE(test, known);
	KUNIT_EXPECT_STREQ(test, b->name, "J514C");
	KUNIT_EXPECT_STREQ(test, b->debugfs, "dcp-j514c");
	KUNIT_EXPECT_STREQ(test, b->panel, j514);
	KUNIT_EXPECT_STREQ(test, b->handoff, "apple,t6031-handoff");
	KUNIT_EXPECT_STREQ(test, b->firmware_uuid, J516C_DCP_IMAGE);
	KUNIT_EXPECT_EQ(test, b->panel_width, 3024);
	KUNIT_EXPECT_EQ(test, b->panel_height, 1964);
	KUNIT_EXPECT_TRUE(test, b->promotion);
	KUNIT_EXPECT_TRUE(test, b->log_bringup);
	KUNIT_EXPECT_EQ(test, b->ctm_set, 0);
	/* The EDID is built from its own panel node, apple,panel-j514. */
	KUNIT_EXPECT_TRUE(test, b->base_edid);
	KUNIT_EXPECT_TRUE(test, b->panel_nits);
	KUNIT_EXPECT_TRUE(test, dcp_v14_board_stamps_swaps(b, false));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_stamps_swaps(b, true));
	KUNIT_EXPECT_TRUE(test, dcp_v14_board_admits(b, J516C_DCP_IMAGE));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_admits(b, T6030_DCP_IMAGE));
	/* Not the J516C record. */
	KUNIT_EXPECT_PTR_NE(test, b, board_for("apple,t6031-dcp", j516, &known));
}

static void v14_board_j514m(struct kunit *test)
{
	const struct dcp_v14_board *b;
	bool known;

	b = board_for("apple,t6034-dcp", j514, &known);
	KUNIT_ASSERT_NOT_NULL(test, b);
	KUNIT_EXPECT_TRUE(test, known);
	KUNIT_EXPECT_STREQ(test, b->panel, "apple,panel-j514");
	KUNIT_EXPECT_STREQ(test, b->handoff, "apple,t6034-handoff");
	KUNIT_EXPECT_TRUE(test, dcp_v14_board_admits(b, J516C_DCP_IMAGE));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_admits(b, T6030_DCP_IMAGE));
	KUNIT_EXPECT_EQ(test, b->panel_width, 3024);
	KUNIT_EXPECT_EQ(test, b->panel_height, 1964);
	KUNIT_EXPECT_TRUE(test, b->base_edid);
	KUNIT_EXPECT_TRUE(test, b->panel_nits);
	KUNIT_EXPECT_TRUE(test, dcp_v14_board_stamps_swaps(b, false));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_stamps_swaps(b, true));
	KUNIT_EXPECT_PTR_NE(test, b, board_for("apple,t6034-dcp", j516, &known));
	KUNIT_EXPECT_NULL(test, board_for("apple,t6034-dcp", NULL, &known));
	KUNIT_EXPECT_TRUE(test, known);
}

static void v14_board_j516m(struct kunit *test)
{
	const struct dcp_v14_board *b;
	bool known;

	b = board_for("apple,t6034-dcp", j516, &known);
	KUNIT_ASSERT_NOT_NULL(test, b);
	KUNIT_EXPECT_TRUE(test, known);
	KUNIT_EXPECT_STREQ(test, b->name, "J516M");
	KUNIT_EXPECT_STREQ(test, b->debugfs, "dcp-j516m");
	KUNIT_EXPECT_STREQ(test, b->panel, "apple,panel-j516");
	KUNIT_EXPECT_STREQ(test, b->handoff, "apple,t6034-handoff");
	KUNIT_EXPECT_STREQ(test, b->firmware_uuid, J516C_DCP_IMAGE);
	KUNIT_EXPECT_EQ(test, b->panel_width, 3456);
	KUNIT_EXPECT_EQ(test, b->panel_height, 2234);
	KUNIT_EXPECT_TRUE(test, b->promotion);
	KUNIT_EXPECT_TRUE(test, b->log_bringup);
	KUNIT_EXPECT_TRUE(test, b->base_edid);
	KUNIT_EXPECT_TRUE(test, b->panel_nits);
	KUNIT_EXPECT_TRUE(test, dcp_v14_board_stamps_swaps(b, false));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_stamps_swaps(b, true));
	KUNIT_EXPECT_TRUE(test, dcp_v14_board_admits(b, J516C_DCP_IMAGE));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_admits(b, T6030_DCP_IMAGE));
	KUNIT_EXPECT_PTR_NE(test, b, board_for("apple,t6034-dcp", j514, &known));
}

/*
 * A T6031 DCP is matched by its panel node: a T6034 (J514M, J516M) with the
 * J514 or J516 panel gets that panel's T6031 record (its DCP image is still
 * checked against the record's); no panel node or another panel is refused.
 */
static void v14_board_t6031_other_boards(struct kunit *test)
{
	bool known;

	KUNIT_EXPECT_NULL(test, board_for("apple,t6031-dcp", NULL, &known));
	KUNIT_EXPECT_TRUE(test, known);
	KUNIT_EXPECT_NULL(test, board_for("apple,t6031-dcp", "apple,panel-j614", &known));
	KUNIT_EXPECT_TRUE(test, known);
	KUNIT_EXPECT_NULL(test, board_for("apple,t6031-dcp", j613, &known));
	KUNIT_EXPECT_TRUE(test, known);
	/* Not a 14.x internal DCP at all. */
	KUNIT_EXPECT_NULL(test, board_for("apple,t8112-dcp", j516, &known));
	KUNIT_EXPECT_FALSE(test, known);
}

/* The DCP image the record admits: this Mac's own, exactly. */
static void v14_board_j516c_image(struct kunit *test)
{
	const struct dcp_v14_board *b;
	bool known;

	b = board_for("apple,t6031-dcp", j516, &known);
	KUNIT_ASSERT_NOT_NULL(test, b);
	KUNIT_EXPECT_TRUE(test, dcp_v14_board_admits(b, J516C_DCP_IMAGE));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_admits(b, NULL));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_admits(b, ""));
	/* The other 14.7 DCP images are not this Mac's. */
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_admits(b, T6030_DCP_IMAGE));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_admits(b, J613_DCP_IMAGE));
	/* This Mac's PMP image is not a DCP image. */
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_admits(b, "07FF4C5B-CB2E-3DE6-95FF-3B107D19B7AB"));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_admits(b, "f493f03e-cc40-3d89-9a08-5f259ba2b246"));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_admits(b, J516C_DCP_IMAGE " "));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_admits(b, "F493F03E-CC40-3D89-9A08-5F259BA2B24"));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_admits(b, "00000000-0000-0000-0000-000000000000"));
}

/* The other fields of the records that were there before are unchanged. */
static void v14_board_unchanged(struct kunit *test)
{
	const struct dcp_v14_board *b;
	bool known;

	b = board_for("apple,t6030-dcp", j516, &known);
	KUNIT_ASSERT_NOT_NULL(test, b);
	KUNIT_EXPECT_STREQ(test, b->name, "T6030");
	KUNIT_EXPECT_STREQ(test, b->debugfs, "dcp-t6030");
	KUNIT_EXPECT_NULL(test, b->panel);
	KUNIT_EXPECT_STREQ(test, b->handoff, "apple,t6030-handoff");
	KUNIT_EXPECT_STREQ(test, b->firmware_uuid, T6030_DCP_IMAGE);
	KUNIT_EXPECT_EQ(test, b->panel_width, 0);
	KUNIT_EXPECT_EQ(test, b->panel_height, 0);
	KUNIT_EXPECT_TRUE(test, b->promotion);
	KUNIT_EXPECT_FALSE(test, b->log_bringup);
	KUNIT_EXPECT_EQ(test, b->ctm_set, 0);
	KUNIT_EXPECT_TRUE(test, dcp_v14_board_admits(b, T6030_DCP_IMAGE));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_admits(b, J613_DCP_IMAGE));
	/* The T6030 record serves a T6030 DCP with any panel, as before. */
	KUNIT_EXPECT_PTR_EQ(test, board_for("apple,t6030-dcp", j514, &known), b);
	KUNIT_EXPECT_PTR_EQ(test, board_for("apple,t6030-dcp", NULL, &known), b);

	b = board_for("apple,t8122-dcp", j613, &known);
	KUNIT_ASSERT_NOT_NULL(test, b);
	KUNIT_EXPECT_STREQ(test, b->name, "J613");
	KUNIT_EXPECT_STREQ(test, b->handoff, "apple,t8122-handoff");
	KUNIT_EXPECT_STREQ(test, b->firmware_uuid, J613_DCP_IMAGE);
	KUNIT_EXPECT_EQ(test, b->panel_width, 2560);
	KUNIT_EXPECT_EQ(test, b->panel_height, 1664);
	KUNIT_EXPECT_FALSE(test, b->promotion);
	KUNIT_EXPECT_FALSE(test, b->log_bringup);
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_admits(b, T6030_DCP_IMAGE));

	/* A T8122 DCP with a T6031 panel has no record. */
	KUNIT_EXPECT_NULL(test, board_for("apple,t8122-dcp", j516, &known));
	KUNIT_EXPECT_TRUE(test, known);
}

/* The T6030, J516C, J514C and J504 ProMotion internal panels stamp their swaps. */
static void v14_board_swap_timestamps(struct kunit *test)
{
	const struct dcp_v14_board *j516c_b, *j514c_b, *t6030_b, *j613_b, *j504_b;
	bool known;

	j516c_b = board_for("apple,t6031-dcp", j516, &known);
	j514c_b = board_for("apple,t6031-dcp", j514, &known);
	t6030_b = board_for("apple,t6030-dcp", j516, &known);
	j613_b = board_for("apple,t8122-dcp", j613, &known);
	j504_b = board_for("apple,t8122-dcp", j504, &known);
	KUNIT_ASSERT_TRUE(test, j516c_b && j514c_b && t6030_b && j613_b && j504_b);

	KUNIT_EXPECT_TRUE(test, j516c_b->swap_timestamps);
	KUNIT_EXPECT_TRUE(test, j514c_b->swap_timestamps);
	KUNIT_EXPECT_TRUE(test, t6030_b->swap_timestamps);
	KUNIT_EXPECT_FALSE(test, j613_b->swap_timestamps);
	KUNIT_EXPECT_TRUE(test, j504_b->swap_timestamps);

	KUNIT_EXPECT_TRUE(test, dcp_v14_board_stamps_swaps(j516c_b, false));
	KUNIT_EXPECT_TRUE(test, dcp_v14_board_stamps_swaps(j514c_b, false));
	/* The external role, the 60 Hz Air panel, no record. */
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_stamps_swaps(j514c_b, true));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_stamps_swaps(j516c_b, true));
	KUNIT_EXPECT_TRUE(test, dcp_v14_board_stamps_swaps(t6030_b, false));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_stamps_swaps(j613_b, false));
	KUNIT_EXPECT_TRUE(test, dcp_v14_board_stamps_swaps(j504_b, false));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_stamps_swaps(j504_b, true));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_stamps_swaps(NULL, false));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_stamps_swaps(NULL, true));
}

/*
 * A stamped swap holds 120 in timestamp slots 0, 1 and 6 and is otherwise the
 * encoded record, with or without a surface; an unstamped one keeps every
 * slot zero.
 */
static void v14_swap_timestamps_encoding(struct kunit *test)
{
	const size_t end = DCP_V14_SWAP_TIMESTAMP(DCP_V14_SWAP_TIMESTAMPS);
	u8 surface[DCP_V14_SURFACE_SIZE];
	unsigned int i, pass;
	u8 *plain, *stamped;

	plain = kunit_kzalloc(test, DCP_V14_SWAP_SIZE, GFP_KERNEL);
	stamped = kunit_kzalloc(test, DCP_V14_SWAP_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_TRUE(test, plain && stamped);
	dcp_v14_encode_surface(surface, DCP_V14_FORMAT_BGRA, 3456 * 4, 3456, 2160, true);

	for (pass = 0; pass < 2; pass++) {
		const u8 *s = pass ? surface : NULL;

		dcp_v14_encode_swap(plain, 0x2a, 0xff000000, s, 0x10000, pass ? 3456 : 0,
				    pass ? 2160 : 0, 74, 0);
		dcp_v14_encode_swap(stamped, 0x2a, 0xff000000, s, 0x10000, pass ? 3456 : 0,
				    pass ? 2160 : 0, 74, 0);
		dcp_v14_swap_timestamps(stamped);

		for (i = 0; i < DCP_V14_SWAP_TIMESTAMPS; i++) {
			size_t at = DCP_V14_SWAP_TIMESTAMP(i);
			u64 want = i == 0 || i == 1 || i == 6 ? 120 : 0;

			KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le64(plain + at), 0,
					    "surface %u: unstamped slot %u", pass, i);
			KUNIT_EXPECT_EQ_MSG(test, get_unaligned_le64(stamped + at), want,
					    "surface %u: slot %u", pass, i);
		}
		/* The rest of the record, from the word after slot 6, is unchanged. */
		KUNIT_EXPECT_EQ(test,
				memcmp(plain + end, stamped + end, DCP_V14_SWAP_SIZE - end), 0);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(stamped + DCP_V14_SWAP_ID), 0x2a);
	}
}

/*
 * J504 (14" M3 MacBook Pro): the J613 image on the T8122 DCP, its own 3024x1964
 * ProMotion panel, the qualified level block (brightness) and stamped swaps, selected by
 * the DCP's panel node (apple,panel-j504). The other T8122 Macs (J433, J434) have no record.
 */
static void v14_board_j504(struct kunit *test)
{
	const struct dcp_v14_board *b, *air;
	bool known;

	b = board_for("apple,t8122-dcp", j504, &known);
	KUNIT_ASSERT_NOT_NULL(test, b);
	air = board_for("apple,t8122-dcp", j613, &known);
	KUNIT_ASSERT_NOT_NULL(test, air);
	KUNIT_EXPECT_PTR_NE(test, b, air);
	KUNIT_EXPECT_STREQ(test, b->name, "J504");
	KUNIT_EXPECT_STREQ(test, b->panel, j504);
	KUNIT_EXPECT_STREQ(test, b->handoff, "apple,t8122-handoff");
	KUNIT_EXPECT_STREQ(test, b->firmware_uuid, J613_DCP_IMAGE);
	KUNIT_EXPECT_EQ(test, b->panel_width, 3024);
	KUNIT_EXPECT_EQ(test, b->panel_height, 1964);
	KUNIT_EXPECT_TRUE(test, b->promotion);
	KUNIT_EXPECT_TRUE(test, b->log_bringup);
	KUNIT_EXPECT_TRUE(test, b->panel_nits);
	KUNIT_EXPECT_EQ(test, b->ctm_set, air->ctm_set);
	KUNIT_EXPECT_EQ(test, b->ctm_get, air->ctm_get);
	KUNIT_EXPECT_TRUE(test, dcp_v14_board_admits(b, J613_DCP_IMAGE));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_admits(b, T6030_DCP_IMAGE));
	KUNIT_EXPECT_FALSE(test, dcp_v14_board_admits(b, J516C_DCP_IMAGE));
	KUNIT_EXPECT_TRUE(test, dcp_v14_board_stamps_swaps(b, false));

	/* The T8122 iMacs (J433, J434) have no panel node under the DCP: no record. */
	KUNIT_EXPECT_NULL(test, board_for("apple,t8122-dcp", NULL, &known));
	KUNIT_EXPECT_TRUE(test, known);
	KUNIT_EXPECT_NULL(test, board_for("apple,t8122-dcp", j514, &known));
	/* Each Air gets its own record by its panel. */
	b = board_for("apple,t8122-dcp", j615, &known);
	KUNIT_ASSERT_NOT_NULL(test, b);
	KUNIT_EXPECT_STREQ(test, b->name, "J615");
	KUNIT_EXPECT_PTR_NE(test, b, air);
	/* Another SoC's DCP with the J504 panel gets no J504 record. */
	KUNIT_EXPECT_NULL(test, board_for("apple,t6031-dcp", j504, &known));
}

static void v14_encode_surface_l10r(struct kunit *test)
{
	u8 opaque[DCP_V14_SURFACE_SIZE], alpha[DCP_V14_SURFACE_SIZE];

	dcp_v14_encode_surface(opaque, DCP_V14_FORMAT_L10R, 3024 * 4, 3024, 1964, true);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(opaque + DCP_V14_SURF_FORMAT),
			(u32)DCP_V14_FORMAT_L10R);
	KUNIT_EXPECT_EQ(test, opaque[DCP_V14_SURF_OPAQUE], 1);

	dcp_v14_encode_surface(alpha, DCP_V14_FORMAT_L10R, 3024 * 4, 3024, 1964, false);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(alpha + DCP_V14_SURF_FORMAT),
			(u32)DCP_V14_FORMAT_L10R);
	KUNIT_EXPECT_EQ(test, alpha[DCP_V14_SURF_OPAQUE], 0);
}

/*
 * The panel behind the boot framebuffer. The T6030 record has no panel
 * size, so a kept notch (aura chosen.asahi,show-notch=1) is known only from
 * the boot loader: a 14" J514S boots with 3024x1964 and 74 notch rows either
 * as 1890 rows (hidden) or 1964 (kept), and is 1964 rows high both ways.
 */
static void v14_boot_panel_height(struct kunit *test)
{
	/* Unsized board (T6030 J514S): hidden, kept. */
	KUNIT_EXPECT_EQ(test, dcp_boot_panel_height(1890, 74, 0, false), 1964);
	KUNIT_EXPECT_EQ(test, dcp_boot_panel_height(1964, 74, 0, true), 1964);
	/* Unsized board (T6030 J516S), kept. */
	KUNIT_EXPECT_EQ(test, dcp_boot_panel_height(2234, 74, 0, true), 2234);
	/* Sized board (J504): known by height with or without the chosen flag. */
	KUNIT_EXPECT_EQ(test, dcp_boot_panel_height(1964, 74, 1964, false), 1964);
	KUNIT_EXPECT_EQ(test, dcp_boot_panel_height(1964, 74, 1964, true), 1964);
	KUNIT_EXPECT_EQ(test, dcp_boot_panel_height(1890, 74, 1964, false), 1964);
	/* Sized board with a contradictory chosen flag still derives from fb_height. */
	KUNIT_EXPECT_EQ(test, dcp_boot_panel_height(1890, 74, 1964, true), 1964);
	KUNIT_EXPECT_EQ(test, dcp_boot_panel_height(1800, 64, 1864, true), 1864);
	/* No notch: the framebuffer is the panel whatever the flag says. */
	KUNIT_EXPECT_EQ(test, dcp_boot_panel_height(1664, 0, 1664, true), 1664);
	KUNIT_EXPECT_EQ(test, dcp_boot_panel_height(1080, 0, 0, false), 1080);
}

static struct kunit_case v14_board_cases[] = {
	KUNIT_CASE(v14_boot_panel_height),
	KUNIT_CASE(v14_board_j504),
	KUNIT_CASE(v14_board_j516c),
	KUNIT_CASE(v14_board_j514c),
	KUNIT_CASE(v14_board_j514m),
	KUNIT_CASE(v14_board_j516m),
	KUNIT_CASE(v14_board_t6031_other_boards),
	KUNIT_CASE(v14_board_j516c_image),
	KUNIT_CASE(v14_board_unchanged),
	KUNIT_CASE(v14_board_swap_timestamps),
	KUNIT_CASE(v14_swap_timestamps_encoding),
	KUNIT_CASE(v14_encode_surface_l10r),
	{}
};

static struct kunit_suite v14_board_suite = {
	.name = "apple-dcp-v14-board",
	.test_cases = v14_board_cases,
};

kunit_test_suite(v14_board_suite);
