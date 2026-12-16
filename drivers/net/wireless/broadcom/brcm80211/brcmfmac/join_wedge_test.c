// SPDX-License-Identifier: ISC
#include <kunit/test.h>

#include "join_wedge.h"

#define MS(ms)	msecs_to_jiffies(ms)

static void brcmf_wedge_scan_busy_while_idle(struct kunit *test)
{
	struct brcmf_join_wedge w;
	unsigned long t = 1000;
	int i;

	brcmf_wedge_init(&w);
	/* Enough refusals, but all within the window: not yet. */
	for (i = 0; i < BRCMF_WEDGE_SCAN_BUSY_MIN + 3; i++)
		KUNIT_EXPECT_EQ(test, brcmf_wedge_scan_busy(&w, t + MS(i * 1000), true),
				BRCMF_WEDGE_NONE);
	/* The window has passed and the refusals kept coming. */
	KUNIT_EXPECT_EQ(test, brcmf_wedge_scan_busy(&w, t + MS(BRCMF_WEDGE_SCAN_BUSY_MS), true),
			BRCMF_WEDGE_SCAN_BUSY);
}

static void brcmf_wedge_scan_busy_needs_count(struct kunit *test)
{
	struct brcmf_join_wedge w;
	unsigned long t = 5;
	int i;

	brcmf_wedge_init(&w);
	/* A long gap but too few refusals: iwd backing off to one scan in 5 min. */
	for (i = 0; i < BRCMF_WEDGE_SCAN_BUSY_MIN - 1; i++)
		KUNIT_EXPECT_EQ(test, brcmf_wedge_scan_busy(&w, t + MS(i * 300000), true),
				BRCMF_WEDGE_NONE);
	KUNIT_EXPECT_EQ(test, brcmf_wedge_scan_busy(&w, t + MS(i * 300000), true),
			BRCMF_WEDGE_SCAN_BUSY);
}

static void brcmf_wedge_scan_busy_reset(struct kunit *test)
{
	struct brcmf_join_wedge w;
	unsigned long t = 0;
	int i;

	brcmf_wedge_init(&w);
	for (i = 0; i < BRCMF_WEDGE_SCAN_BUSY_MIN - 1; i++)
		brcmf_wedge_scan_busy(&w, t + MS(i * 20000), true);
	/* A scan that started ends the streak. */
	brcmf_wedge_scan_started(&w);
	KUNIT_EXPECT_EQ(test, brcmf_wedge_scan_busy(&w, t + MS(i * 20000), true),
			BRCMF_WEDGE_NONE);

	brcmf_wedge_init(&w);
	for (i = 0; i < BRCMF_WEDGE_SCAN_BUSY_MIN - 1; i++)
		brcmf_wedge_scan_busy(&w, t + MS(i * 20000), true);
	/* Busy while a join or connection explains it ends the streak. */
	KUNIT_EXPECT_EQ(test, brcmf_wedge_scan_busy(&w, t + MS(i * 20000), false),
			BRCMF_WEDGE_NONE);
	KUNIT_EXPECT_EQ(test, brcmf_wedge_scan_busy(&w, t + MS(i * 20000 + 1), true),
			BRCMF_WEDGE_NONE);
}

/* One join: started at @start, failed after @ms. */
static enum brcmf_wedge_kind join_fail(struct brcmf_join_wedge *w,
				       unsigned long start, unsigned int ms)
{
	brcmf_wedge_join_started(w, start);
	return brcmf_wedge_join_done(w, start + MS(ms), false, false);
}

static void brcmf_wedge_join_fast_failures(struct kunit *test)
{
	struct brcmf_join_wedge w;
	unsigned long t = 100;
	int i;

	brcmf_wedge_init(&w);
	/* 20-40 ms failures, one join every 3 s, as on 2026-12-07. */
	for (i = 0; i < BRCMF_WEDGE_JOIN_FAIL_MIN - 1; i++)
		KUNIT_EXPECT_EQ(test, join_fail(&w, t + MS(i * 3000), 30),
				BRCMF_WEDGE_NONE);
	KUNIT_EXPECT_EQ(test, join_fail(&w, t + MS(i * 3000), 30),
			BRCMF_WEDGE_JOIN_FAST_FAIL);
}

static void brcmf_wedge_join_burst_not_enough(struct kunit *test)
{
	struct brcmf_join_wedge w;
	unsigned long t = 100;
	int i;

	brcmf_wedge_init(&w);
	/* Many fast failures inside the window: not yet. */
	for (i = 0; i < 2 * BRCMF_WEDGE_JOIN_FAIL_MIN; i++)
		KUNIT_EXPECT_EQ(test, join_fail(&w, t + MS(i * 100), 30),
				BRCMF_WEDGE_NONE);
}

static void brcmf_wedge_join_slow_or_success_resets(struct kunit *test)
{
	struct brcmf_join_wedge w;
	unsigned long t = 100;
	int i;

	brcmf_wedge_init(&w);
	for (i = 0; i < BRCMF_WEDGE_JOIN_FAIL_MIN - 1; i++)
		join_fail(&w, t + MS(i * 3000), 30);
	/* An authentication timeout over the air (seconds) ends the streak. */
	KUNIT_EXPECT_EQ(test, join_fail(&w, t + MS(i * 3000), 4000),
			BRCMF_WEDGE_NONE);
	KUNIT_EXPECT_EQ(test, join_fail(&w, t + MS(i * 3000 + 5000), 30),
			BRCMF_WEDGE_NONE);

	brcmf_wedge_init(&w);
	for (i = 0; i < BRCMF_WEDGE_JOIN_FAIL_MIN - 1; i++)
		join_fail(&w, t + MS(i * 3000), 30);
	brcmf_wedge_join_started(&w, t + MS(i * 3000));
	KUNIT_EXPECT_EQ(test, brcmf_wedge_join_done(&w, t + MS(i * 3000 + 900), true, false),
			BRCMF_WEDGE_NONE);
	KUNIT_EXPECT_EQ(test, join_fail(&w, t + MS(i * 3000 + 5000), 30),
			BRCMF_WEDGE_NONE);
}

static void brcmf_wedge_join_unmatched_failure(struct kunit *test)
{
	struct brcmf_join_wedge w;
	unsigned long t = 100;
	int i;

	brcmf_wedge_init(&w);
	/* Failures with no join handed to the firmware are not timed. */
	for (i = 0; i < 2 * BRCMF_WEDGE_JOIN_FAIL_MIN; i++)
		KUNIT_EXPECT_EQ(test, brcmf_wedge_join_done(&w, t + MS(i * 3000), false, false),
				BRCMF_WEDGE_NONE);
	/* Nor is a join the firmware refused outright. */
	brcmf_wedge_join_started(&w, t);
	brcmf_wedge_join_aborted(&w);
	KUNIT_EXPECT_EQ(test, brcmf_wedge_join_done(&w, t + MS(10), false, false),
			BRCMF_WEDGE_NONE);
	KUNIT_EXPECT_EQ(test, w.fail_count, 0U);
}

static void brcmf_wedge_join_peer_busy(struct kunit *test)
{
	struct brcmf_join_wedge w;
	unsigned long t = 300;
	int i;

	brcmf_wedge_init(&w);
	/*
	 * Another interface runs an AP: fast failures spaced 3 s apart, which
	 * would reach recovery on their own, neither recover nor count.
	 */
	for (i = 0; i < 2 * BRCMF_WEDGE_JOIN_FAIL_MIN; i++) {
		brcmf_wedge_join_started(&w, t + MS(i * 3000));
		KUNIT_EXPECT_EQ(test, brcmf_wedge_join_done(&w, t + MS(i * 3000 + 40), false, true),
				BRCMF_WEDGE_NONE);
	}
	KUNIT_EXPECT_EQ(test, w.fail_count, 0U);

	/* A streak built while idle ends when the peer comes up. */
	for (i = 0; i < BRCMF_WEDGE_JOIN_FAIL_MIN - 1; i++)
		join_fail(&w, t + MS(60000 + i * 3000), 40);
	KUNIT_EXPECT_EQ(test, w.fail_count, (u32)(BRCMF_WEDGE_JOIN_FAIL_MIN - 1));
	brcmf_wedge_join_started(&w, t + MS(80000));
	KUNIT_EXPECT_EQ(test, brcmf_wedge_join_done(&w, t + MS(80040), false, true),
			BRCMF_WEDGE_NONE);
	KUNIT_EXPECT_EQ(test, w.fail_count, 0U);
}

static void brcmf_wedge_jiffies_wrap(struct kunit *test)
{
	struct brcmf_join_wedge w;
	unsigned long t = ULONG_MAX - MS(10000);
	int i;

	brcmf_wedge_init(&w);
	for (i = 0; i < BRCMF_WEDGE_SCAN_BUSY_MIN - 1; i++)
		KUNIT_EXPECT_EQ(test, brcmf_wedge_scan_busy(&w, t + MS(i * 1000), true),
				BRCMF_WEDGE_NONE);
	KUNIT_EXPECT_EQ(test, brcmf_wedge_scan_busy(&w, t + MS(BRCMF_WEDGE_SCAN_BUSY_MS), true),
			BRCMF_WEDGE_SCAN_BUSY);
}

static struct kunit_case brcmf_join_wedge_cases[] = {
	KUNIT_CASE(brcmf_wedge_scan_busy_while_idle),
	KUNIT_CASE(brcmf_wedge_scan_busy_needs_count),
	KUNIT_CASE(brcmf_wedge_scan_busy_reset),
	KUNIT_CASE(brcmf_wedge_join_fast_failures),
	KUNIT_CASE(brcmf_wedge_join_burst_not_enough),
	KUNIT_CASE(brcmf_wedge_join_slow_or_success_resets),
	KUNIT_CASE(brcmf_wedge_join_unmatched_failure),
	KUNIT_CASE(brcmf_wedge_join_peer_busy),
	KUNIT_CASE(brcmf_wedge_jiffies_wrap),
	{}
};

static struct kunit_suite brcmf_join_wedge_suite = {
	.name = "brcmfmac-join-wedge",
	.test_cases = brcmf_join_wedge_cases,
};

kunit_test_suite(brcmf_join_wedge_suite);

MODULE_DESCRIPTION("KUnit tests for brcmfmac join wedge detection");
MODULE_LICENSE("Dual BSD/GPL");
