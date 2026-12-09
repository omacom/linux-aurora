// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Included by diag_shim.c. Runs on a private copy of the state, never on the
 * live one, which a bound SEP may be using while the suite runs.
 */
#include <kunit/test.h>

static void sep_diag_fill(struct sep_diag_state *diag, int value)
{
	atomic_set(&diag->attach, value);
	atomic_set(&diag->endpoints, value);
	atomic_set(&diag->keystore, value);
	atomic_set(&diag->keybag, value);
	atomic_set(&diag->sensor, value);
	atomic_set(&diag->touchid, value);
	atomic_set(&diag->sensor_attach, value);
	atomic_set(&diag->restore, value);
	atomic_set(&diag->xart_refusals, value);
	atomic_set(&diag->matching, value);
}

/* A second probe starts every per-instance value over. */
static void sep_diag_reset_clears_the_instance(struct kunit *test)
{
	struct sep_diag_state *diag;

	diag = kunit_kzalloc(test, sizeof(*diag), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, diag);
	sep_diag_fill(diag, 7);
	diag->xart_guard = 1;
	diag->xart_guard_list = true;

	sep_diag_reset_instance(diag);

	KUNIT_EXPECT_EQ(test, atomic_read(&diag->attach), SEP_DIAG_ATTACH_PENDING);
	KUNIT_EXPECT_EQ(test, atomic_read(&diag->endpoints), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&diag->keystore), SEP_DIAG_KEYSTORE_UNKNOWN);
	KUNIT_EXPECT_EQ(test, atomic_read(&diag->keybag), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&diag->touchid), SEP_DIAG_TOUCHID_PENDING);
	KUNIT_EXPECT_EQ(test, atomic_read(&diag->sensor_attach), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&diag->restore), 0);
}

/* What belongs to the SPI device or was just set for this probe stays. */
static void sep_diag_reset_keeps_the_rest(struct kunit *test)
{
	struct sep_diag_state *diag;

	diag = kunit_kzalloc(test, sizeof(*diag), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, diag);
	sep_diag_fill(diag, 7);
	diag->xart_guard = 1;
	diag->xart_guard_list = true;

	sep_diag_reset_instance(diag);

	KUNIT_EXPECT_EQ(test, atomic_read(&diag->sensor), 7);
	KUNIT_EXPECT_EQ(test, atomic_read(&diag->xart_refusals), 7);
	KUNIT_EXPECT_EQ(test, atomic_read(&diag->matching), 7);
	KUNIT_EXPECT_EQ(test, diag->xart_guard, 1U);
	KUNIT_EXPECT_TRUE(test, diag->xart_guard_list);
}

/* The values a reset leaves are the ones a first probe starts from. */
static void sep_diag_reset_matches_a_first_probe(struct kunit *test)
{
	struct sep_diag_state *fresh, *reset;

	fresh = kunit_kzalloc(test, sizeof(*fresh), GFP_KERNEL);
	reset = kunit_kzalloc(test, sizeof(*reset), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, fresh);
	KUNIT_ASSERT_NOT_NULL(test, reset);
	sep_diag_fill(reset, -1);
	sep_diag_reset_instance(reset);

	KUNIT_EXPECT_EQ(test, atomic_read(&reset->attach), atomic_read(&fresh->attach));
	KUNIT_EXPECT_EQ(test, atomic_read(&reset->keystore), atomic_read(&fresh->keystore));
	KUNIT_EXPECT_EQ(test, atomic_read(&reset->touchid), atomic_read(&fresh->touchid));
}

static struct kunit_case sep_diag_test_cases[] = {
	KUNIT_CASE(sep_diag_reset_clears_the_instance),
	KUNIT_CASE(sep_diag_reset_keeps_the_rest),
	KUNIT_CASE(sep_diag_reset_matches_a_first_probe),
	{}
};

static struct kunit_suite sep_diag_test_suite = {
	.name = "apple_sep_diag",
	.test_cases = sep_diag_test_cases,
};

kunit_test_suite(sep_diag_test_suite);
