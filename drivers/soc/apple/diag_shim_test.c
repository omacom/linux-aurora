// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit tests for the diag shim's failure counts: they count since the probe
 * that registered the group, so a registration starts them at 0. Included from
 * diag_shim.c. Works on fixture-owned counts only: the production sep_diag
 * state, its sysfs group and kernfs references are never touched.
 */
#include <kunit/test.h>

static unsigned int diag_test_read(struct kunit *test, const atomic_t *count)
{
	char *buf = kunit_kzalloc(test, PAGE_SIZE, GFP_KERNEL);
	unsigned int value;

	KUNIT_ASSERT_NOT_NULL(test, buf);
	/* The same formatting the sysfs attributes use. */
	KUNIT_ASSERT_GT(test, sep_diag_count_emit(buf, count), 0);
	KUNIT_ASSERT_EQ(test, kstrtouint(strim(buf), 10, &value), 0);
	return value;
}

static void diag_failure_counts_start_at_each_probe(struct kunit *test)
{
	struct sep_diag_bind_counts *counts = kunit_kzalloc(test, sizeof(*counts), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, counts);
	/* A bind that registered and then failed its attach. */
	sep_diag_bind_counts_reset(counts);
	atomic_inc(&counts->sensor_bringup_failures);
	atomic_inc(&counts->sensor_bringup_failures);
	atomic_inc(&counts->capture_frame_errors);
	KUNIT_EXPECT_EQ(test, diag_test_read(test, &counts->sensor_bringup_failures), 2U);
	KUNIT_EXPECT_EQ(test, diag_test_read(test, &counts->capture_frame_errors), 1U);

	/* The next probe's registration starts both at 0; they count on from there. */
	sep_diag_bind_counts_reset(counts);
	KUNIT_EXPECT_EQ(test, diag_test_read(test, &counts->sensor_bringup_failures), 0U);
	KUNIT_EXPECT_EQ(test, diag_test_read(test, &counts->capture_frame_errors), 0U);
	atomic_inc(&counts->capture_frame_errors);
	KUNIT_EXPECT_EQ(test, diag_test_read(test, &counts->capture_frame_errors), 1U);
}

static void diag_hdcp_emits_every_state(struct kunit *test)
{
	char *buf = kunit_kzalloc(test, PAGE_SIZE, GFP_KERNEL);
	atomic_t state = ATOMIC_INIT(SEP_DIAG_HDCP_PENDING);

	KUNIT_ASSERT_NOT_NULL(test, buf);
	KUNIT_ASSERT_GT(test, sep_diag_hdcp_emit(buf, &state), 0);
	KUNIT_EXPECT_STREQ(test, buf, "pending\n");

	atomic_set(&state, SEP_DIAG_HDCP_READY);
	KUNIT_ASSERT_GT(test, sep_diag_hdcp_emit(buf, &state), 0);
	KUNIT_EXPECT_STREQ(test, buf, "ready\n");

	atomic_set(&state, SEP_DIAG_HDCP_ABSENT);
	KUNIT_ASSERT_GT(test, sep_diag_hdcp_emit(buf, &state), 0);
	KUNIT_EXPECT_STREQ(test, buf, "absent\n");

	atomic_set(&state, SEP_DIAG_HDCP_QUARANTINED);
	KUNIT_ASSERT_GT(test, sep_diag_hdcp_emit(buf, &state), 0);
	KUNIT_EXPECT_STREQ(test, buf, "quarantined\n");
}

static struct kunit_case diag_shim_test_cases[] = {
	KUNIT_CASE(diag_failure_counts_start_at_each_probe),
	KUNIT_CASE(diag_hdcp_emits_every_state),
	{}
};

static struct kunit_suite diag_shim_test_suite = {
	.name = "apple-sep-diag-shim",
	.test_cases = diag_shim_test_cases,
};
kunit_test_suite(diag_shim_test_suite);
