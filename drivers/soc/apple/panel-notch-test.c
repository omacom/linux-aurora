// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit tests for the built-in panel's notch geometry (panel-notch.h): the
 * record's packed form, and the translation of a whole-panel touch axis onto the
 * picture below a hidden notch.
 */
#include <kunit/test.h>
#include <linux/soc/apple/panel-notch.h>

/* A 1986-row panel with 74 notch rows, its touch axis 1986 positions. */
#define ROWS	1986
#define NOTCH	74

/* The record's word, on a value of the test's own: the live record is the display's. */
static void panel_notch_state(struct kunit *test)
{
	struct apple_panel_notch n;

	n = apple_panel_notch_unpack(apple_panel_notch_pack(ROWS, NOTCH));
	KUNIT_EXPECT_EQ(test, n.panel_rows, ROWS);
	KUNIT_EXPECT_EQ(test, n.top, NOTCH);

	n = apple_panel_notch_unpack(apple_panel_notch_pack(ROWS, 0));
	KUNIT_EXPECT_EQ(test, n.panel_rows, ROWS);
	KUNIT_EXPECT_EQ(test, n.top, 0);

	/* Withdrawn, or no picture left: nothing published. */
	KUNIT_EXPECT_EQ(test, apple_panel_notch_pack(0, NOTCH), 0);
	KUNIT_EXPECT_EQ(test, apple_panel_notch_pack(ROWS, ROWS), 0);
	KUNIT_EXPECT_EQ(test, apple_panel_notch_pack(ROWS, U32_MAX), 0);
	n = apple_panel_notch_unpack(0);
	KUNIT_EXPECT_EQ(test, n.panel_rows, 0);
	KUNIT_EXPECT_EQ(test, n.top, 0);
	KUNIT_EXPECT_EQ(test, apple_panel_notch_band(&n, ROWS), 0);
}

static void panel_notch_band(struct kunit *test)
{
	struct apple_panel_notch hidden = { ROWS, NOTCH };
	struct apple_panel_notch shown = { ROWS, 0 };
	struct apple_panel_notch none = { };
	struct apple_panel_notch full = { ROWS, ROWS };

	KUNIT_EXPECT_EQ(test, apple_panel_notch_band(&hidden, ROWS), NOTCH);
	/* An axis of another size gets the band in its own positions. */
	KUNIT_EXPECT_EQ(test, apple_panel_notch_band(&hidden, ROWS / 2), NOTCH / 2);
	KUNIT_EXPECT_EQ(test, apple_panel_notch_band(&hidden, 2 * ROWS), 2 * NOTCH);
	KUNIT_EXPECT_EQ(test, apple_panel_notch_band(&shown, ROWS), 0);
	KUNIT_EXPECT_EQ(test, apple_panel_notch_band(&none, ROWS), 0);
	KUNIT_EXPECT_EQ(test, apple_panel_notch_band(&full, ROWS), 0);
	KUNIT_EXPECT_EQ(test, apple_panel_notch_band(&hidden, 1), 0);
}

static void panel_notch_map_shown(struct kunit *test)
{
	u32 y, out;

	/* No band: identity everywhere, nothing dropped. */
	for (y = 0; y < ROWS; y += 97) {
		KUNIT_EXPECT_TRUE(test, apple_panel_notch_map(0, ROWS, y, &out));
		KUNIT_EXPECT_EQ(test, out, y);
	}
	KUNIT_EXPECT_TRUE(test, apple_panel_notch_map(0, ROWS, ROWS - 1, &out));
	KUNIT_EXPECT_EQ(test, out, ROWS - 1);
}

static void panel_notch_map_hidden(struct kunit *test)
{
	u32 y, out, last = 0;

	/* The band is dropped and pinned to the picture's top edge. */
	KUNIT_EXPECT_FALSE(test, apple_panel_notch_map(NOTCH, ROWS, 0, &out));
	KUNIT_EXPECT_EQ(test, out, 0);
	KUNIT_EXPECT_FALSE(test, apple_panel_notch_map(NOTCH, ROWS, NOTCH - 1, &out));
	KUNIT_EXPECT_EQ(test, out, 0);

	/* The picture's edges are the axis's edges. */
	KUNIT_EXPECT_TRUE(test, apple_panel_notch_map(NOTCH, ROWS, NOTCH, &out));
	KUNIT_EXPECT_EQ(test, out, 0);
	KUNIT_EXPECT_TRUE(test, apple_panel_notch_map(NOTCH, ROWS, ROWS - 1, &out));
	KUNIT_EXPECT_EQ(test, out, ROWS - 1);
	KUNIT_EXPECT_TRUE(test, apple_panel_notch_map(NOTCH, ROWS, ROWS + 5, &out));
	KUNIT_EXPECT_EQ(test, out, ROWS - 1);

	/* The picture's middle row is the axis's middle. */
	KUNIT_EXPECT_TRUE(test, apple_panel_notch_map(NOTCH, ROWS,
						      NOTCH + (ROWS - 1 - NOTCH) / 2, &out));
	KUNIT_EXPECT_EQ(test, out, (ROWS - 1) / 2);

	/* Monotonic, no gap wider than the stretch (span + 1 over span). */
	for (y = NOTCH; y < ROWS; y++) {
		KUNIT_ASSERT_TRUE(test, apple_panel_notch_map(NOTCH, ROWS, y, &out));
		if (y > NOTCH) {
			KUNIT_EXPECT_GE(test, out, last);
			KUNIT_EXPECT_LE(test, out - last, 2);
		}
		last = out;
	}
}

static struct kunit_case panel_notch_cases[] = {
	KUNIT_CASE(panel_notch_state),
	KUNIT_CASE(panel_notch_band),
	KUNIT_CASE(panel_notch_map_shown),
	KUNIT_CASE(panel_notch_map_hidden),
	{ }
};

static struct kunit_suite panel_notch_suite = {
	.name = "apple-panel-notch",
	.test_cases = panel_notch_cases,
};

kunit_test_suite(panel_notch_suite);

MODULE_DESCRIPTION("KUnit tests for the Apple panel notch geometry");
MODULE_LICENSE("Dual MIT/GPL");
