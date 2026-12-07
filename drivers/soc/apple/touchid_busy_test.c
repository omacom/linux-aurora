// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit tests for the Touch ID busy window: a press received while a capture
 * runs or within APPLE_TOUCHID_GRACE_MS after the last one ended belongs to
 * Touch ID; a press received before a capture started never does, however
 * late it is handled. Pure arithmetic on a local state; the driver's global
 * state is not touched.
 *
 * Included by touchid_busy.c.
 */

#include <kunit/test.h>

#define TOUCHID_TEST_MS(ms)	((u64)(ms) * NSEC_PER_MSEC)
#define TOUCHID_TEST_GRACE	TOUCHID_TEST_MS(APPLE_TOUCHID_GRACE_MS)

static void touchid_busy_test_never_used(struct kunit *test)
{
	struct touchid_busy st = {};

	KUNIT_EXPECT_FALSE(test, touchid_busy_at(&st, 0));
	KUNIT_EXPECT_FALSE(test, touchid_busy_at(&st, TOUCHID_TEST_MS(5000)));
}

static void touchid_busy_test_capture_running(struct kunit *test)
{
	struct touchid_busy st = { .captures = 1, .since_ns = TOUCHID_TEST_MS(10000) };

	KUNIT_EXPECT_TRUE(test, touchid_busy_at(&st, TOUCHID_TEST_MS(10000)));
	KUNIT_EXPECT_TRUE(test, touchid_busy_at(&st, TOUCHID_TEST_MS(70000)));
	/* Received before the capture started, handled while it runs. */
	KUNIT_EXPECT_FALSE(test, touchid_busy_at(&st, TOUCHID_TEST_MS(9999)));
	/* A count gone negative by a bug is not busy. */
	st.captures = -1;
	KUNIT_EXPECT_FALSE(test, touchid_busy_at(&st, TOUCHID_TEST_MS(70000)));
}

static void touchid_busy_test_grace(struct kunit *test)
{
	u64 end = TOUCHID_TEST_MS(10000);
	struct touchid_busy st = { .last_begin_ns = TOUCHID_TEST_MS(8000), .last_end_ns = end };

	KUNIT_EXPECT_TRUE(test, touchid_busy_at(&st, end));
	KUNIT_EXPECT_TRUE(test, touchid_busy_at(&st, end + TOUCHID_TEST_GRACE - 1));
	KUNIT_EXPECT_FALSE(test, touchid_busy_at(&st, end + TOUCHID_TEST_GRACE));
	KUNIT_EXPECT_FALSE(test, touchid_busy_at(&st, end + TOUCHID_TEST_MS(60000)));
}

/* Received during the last capture, handled after it ended. */
static void touchid_busy_test_received_during(struct kunit *test)
{
	struct touchid_busy st = {
		.last_begin_ns = TOUCHID_TEST_MS(8000),
		.last_end_ns = TOUCHID_TEST_MS(10000),
	};

	KUNIT_EXPECT_TRUE(test, touchid_busy_at(&st, TOUCHID_TEST_MS(8000)));
	KUNIT_EXPECT_TRUE(test, touchid_busy_at(&st, TOUCHID_TEST_MS(9700)));
}

/* Received before the last capture started, handled after it ended. */
static void touchid_busy_test_received_before(struct kunit *test)
{
	struct touchid_busy st = {
		.last_begin_ns = TOUCHID_TEST_MS(8000),
		.last_end_ns = TOUCHID_TEST_MS(10000),
	};

	KUNIT_EXPECT_FALSE(test, touchid_busy_at(&st, TOUCHID_TEST_MS(7999)));
	KUNIT_EXPECT_FALSE(test, touchid_busy_at(&st, 0));
}

/* A new capture started inside the last one's grace time. */
static void touchid_busy_test_back_to_back(struct kunit *test)
{
	struct touchid_busy st = {
		.captures = 1,
		.since_ns = TOUCHID_TEST_MS(10500),
		.last_begin_ns = TOUCHID_TEST_MS(8000),
		.last_end_ns = TOUCHID_TEST_MS(10000),
	};

	/* Between the two: still the first one's grace. */
	KUNIT_EXPECT_TRUE(test, touchid_busy_at(&st, TOUCHID_TEST_MS(10200)));
	KUNIT_EXPECT_TRUE(test, touchid_busy_at(&st, TOUCHID_TEST_MS(30000)));
	KUNIT_EXPECT_FALSE(test, touchid_busy_at(&st, TOUCHID_TEST_MS(7000)));
}

static struct kunit_case touchid_busy_test_cases[] = {
	KUNIT_CASE(touchid_busy_test_never_used),
	KUNIT_CASE(touchid_busy_test_capture_running),
	KUNIT_CASE(touchid_busy_test_grace),
	KUNIT_CASE(touchid_busy_test_received_during),
	KUNIT_CASE(touchid_busy_test_received_before),
	KUNIT_CASE(touchid_busy_test_back_to_back),
	{}
};

static struct kunit_suite touchid_busy_test_suite = {
	.name = "apple-touchid-busy",
	.test_cases = touchid_busy_test_cases,
};

kunit_test_suite(touchid_busy_test_suite);
