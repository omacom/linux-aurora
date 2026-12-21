// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <kunit/test.h>
#include <linux/soc/apple/pmp-cooling.h>
#include <linux/soc/apple/pmp-power-policy.h>
#include <linux/time64.h>
#include "apple-pmp-confirm.h"
#include "apple-pmp-hold.h"

static void apple_pmp_test_fault_recovery(struct kunit *test)
{
	struct apple_pmp_cooling state;
	unsigned int i;

	apple_pmp_cooling_init(&state);
	for (i = 0; i < 100; i++)
		apple_pmp_cooling_sample(&state, 20000000, 50000, 0);
	KUNIT_EXPECT_TRUE(test, state.hard);
	KUNIT_EXPECT_EQ(test, state.good_reads, 1U);
	for (i = 2; i <= 10; i++)
		apple_pmp_cooling_sample(&state, i * 20000000ULL, 50000, 0);
	KUNIT_EXPECT_FALSE(test, state.hard);
	KUNIT_EXPECT_EQ(test, state.level, 8U);
	apple_pmp_cooling_sample(&state, 400000000, 50000, 0);
	KUNIT_EXPECT_EQ(test, state.level, 7U);
	apple_pmp_cooling_sample(&state, 405000000, 50000, -EIO);
	KUNIT_EXPECT_TRUE(test, state.hard);
	KUNIT_EXPECT_EQ(test, state.level, 8U);
}

static void apple_pmp_test_poll_cadence(struct kunit *test)
{
	struct apple_pmp_cooling state;
	unsigned int i;

	apple_pmp_cooling_init(&state);
	KUNIT_EXPECT_TRUE(test, apple_pmp_cooling_fast(&state, 50000, 0));
	for (i = 1; i <= 10; i++)
		apple_pmp_cooling_sample(&state, i * 20000000ULL, 50000, 0);
	KUNIT_EXPECT_FALSE(test, state.hard);
	/* Recovery still holds a cooling level until it has been released. */
	KUNIT_EXPECT_TRUE(test, apple_pmp_cooling_fast(&state, 50000, 0));
	for (i = 0; i < 40 && state.level; i++)
		apple_pmp_cooling_sample(&state, 400000000ULL + i * 100000000ULL,
					 50000, 0);
	KUNIT_EXPECT_EQ(test, state.level, 0U);
	KUNIT_EXPECT_FALSE(test, apple_pmp_cooling_fast(&state, 50000, 0));
	KUNIT_EXPECT_FALSE(test, apple_pmp_cooling_fast(&state, APPLE_PMP_FAST_POLL_MC - 1, 0));
	KUNIT_EXPECT_TRUE(test, apple_pmp_cooling_fast(&state, APPLE_PMP_FAST_POLL_MC, 0));
	KUNIT_EXPECT_TRUE(test, apple_pmp_cooling_fast(&state, 50000, -EIO));
}

static void apple_pmp_test_critical_confirmation(struct kunit *test)
{
	struct apple_pmp_confirmation state = {};
	unsigned int i;

	for (i = 0; i < 100; i++)
		apple_pmp_confirmation_sample(&state, APPLE_PMP_CRITICAL_MC, 0, 10000000);
	KUNIT_EXPECT_EQ(test, state.count, 1U);
	KUNIT_EXPECT_FALSE(test, state.confirmed);
	apple_pmp_confirmation_sample(&state, APPLE_PMP_CRITICAL_MC, -EIO, 15000000);
	KUNIT_EXPECT_EQ(test, state.count, 0U);
	for (i = 0; i < 3; i++)
		apple_pmp_confirmation_sample(&state, APPLE_PMP_CRITICAL_MC, 0,
					      20000000 + i * 5000000ULL);
	KUNIT_EXPECT_TRUE(test, state.confirmed);
	apple_pmp_confirmation_sample(&state, 0, -EIO, 40000000);
	KUNIT_EXPECT_TRUE(test, state.confirmed);
}

static void apple_pmp_test_power_validation(struct kunit *test)
{
	struct apple_pmp_power_policy state;
	u32 mw;
	u32 rails[3] = { 4000, 1000, 0 };

	KUNIT_EXPECT_TRUE(test, apple_pmp_power_decode(0x3f800000, &mw));
	KUNIT_EXPECT_EQ(test, mw, 1000U);
	KUNIT_EXPECT_FALSE(test, apple_pmp_power_decode(0x7f800000, &mw));
	KUNIT_EXPECT_FALSE(test, apple_pmp_power_decode(0xbf800000, &mw));
	KUNIT_EXPECT_FALSE(test, apple_pmp_power_decode(0x42500000, &mw));
	apple_pmp_power_init(&state);
	apple_pmp_power_sample(&state, 500000000, rails, 60000, -EIO);
	KUNIT_EXPECT_TRUE(test, state.fault);
	KUNIT_EXPECT_EQ(test, state.level[0], 8U);
	KUNIT_EXPECT_EQ(test, state.level[1], 8U);
}

static void apple_pmp_test_gpu_budget_freshness(struct kunit *test)
{
	u64 now = 10000000000ULL;
	u64 publication = apple_pmp_gpu_budget_pack(3, now);

	KUNIT_EXPECT_EQ(test, apple_pmp_gpu_budget_level(0, now), 8U);
	KUNIT_EXPECT_EQ(test, apple_pmp_gpu_budget_level(publication, now), 3U);
	KUNIT_EXPECT_EQ(test, apple_pmp_gpu_budget_level(publication,
				 now + APPLE_PMP_POWER_STALE_NS), 3U);
	KUNIT_EXPECT_EQ(test, apple_pmp_gpu_budget_level(publication,
				 now + APPLE_PMP_POWER_STALE_NS + 1000000), 8U);
	KUNIT_EXPECT_EQ(test, apple_pmp_gpu_budget_level(publication, now - 1000000), 8U);
	KUNIT_EXPECT_EQ(test, apple_pmp_gpu_budget_level(publication | 15, now), 8U);
	KUNIT_EXPECT_EQ(test, apple_pmp_gpu_budget_level(
			 apple_pmp_gpu_budget_pack(0, now), now), 0U);
	KUNIT_EXPECT_EQ(test, apple_pmp_gpu_budget_level(
			 apple_pmp_gpu_budget_pack(100, now), now), 8U);
}

static void apple_pmp_test_shared_power_arbitration(struct kunit *test)
{
	struct apple_pmp_power_policy state;
	u32 rails[3] = {2000, 500, 12000};
	u32 idle[3] = {2000, 500, 500};

	apple_pmp_power_init(&state);
	/* A confirmed, warm, exhausted-burst policy with all domains released. */
	for (unsigned int i = 1; i <= 3; i++)
		apple_pmp_power_sample(&state, i * 500000000ULL, idle, 85000, 0);
	state.level[0] = state.level[1] = state.level[2] = 0;
	apple_pmp_power_sample(&state, 2500000000ULL, rails, 85000, 0);
	KUNIT_EXPECT_EQ(test, state.total_mw, 14500);
	/* GPU is the largest measured consumer even with its existing 4x weight. */
	KUNIT_EXPECT_EQ(test, state.level[0], 0U);
	KUNIT_EXPECT_EQ(test, state.level[1], 0U);
	KUNIT_EXPECT_EQ(test, state.level[2], 1U);
	/* Repeated observations cannot buy another control step. */
	apple_pmp_power_sample(&state, 2500000000ULL, idle, 85000, 0);
	KUNIT_EXPECT_EQ(test, state.level[2], 1U);
	apple_pmp_power_sample(&state, 3500000000ULL, idle, 85000, 0);
	KUNIT_EXPECT_EQ(test, state.level[2], 0U);
	apple_pmp_power_sample(&state, 4000000000ULL, idle, 85000, -EIO);
	KUNIT_EXPECT_TRUE(test, state.fault);
	KUNIT_EXPECT_EQ(test, state.level[2], 8U);
}

static void apple_pmp_test_gpu_attachment(struct kunit *test)
{
	struct apple_pmp_power_policy state;
	u32 rails[3] = {2000, 500, 12000};

	apple_pmp_power_init(&state);
	apple_pmp_power_set_active(&state, 3);
	KUNIT_EXPECT_EQ(test, state.level[2], 0U);
	for (unsigned int i = 1; i <= 3; i++)
		apple_pmp_power_sample(&state, i * 500000000ULL, rails, 85000, 0);
	KUNIT_EXPECT_EQ(test, state.total_mw, 2500);
	KUNIT_EXPECT_EQ(test, state.level[2], 0U);
	apple_pmp_power_set_active(&state, 7);
	KUNIT_EXPECT_EQ(test, state.level[2], 8U);
	apple_pmp_power_sample(&state, 2000000000ULL, rails, 85000, 0);
	KUNIT_EXPECT_EQ(test, state.total_mw, 14500);
	apple_pmp_power_set_active(&state, 3);
	apple_pmp_power_sample(&state, 2500000000ULL, rails, 85000, -EIO);
	KUNIT_EXPECT_EQ(test, state.level[0], 8U);
	KUNIT_EXPECT_EQ(test, state.level[1], 8U);
	KUNIT_EXPECT_EQ(test, state.level[2], 0U);
}

static void apple_pmp_test_gated_hold(struct kunit *test)
{
	struct apple_pmp_gated_hold hold;
	long mc = 0;

	apple_pmp_gated_hold_reset(&hold);
	/* Startup fails closed on -ENODATA even when CPUs are idle. */
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 1000000000ULL, &mc,
						    -ENODATA, true),
			-ENODATA);

	/* Seed with a cool valid reading. */
	mc = 45000;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 1000000000ULL, &mc,
						    0, true),
			0);
	KUNIT_EXPECT_EQ(test, mc, 45000L);
	KUNIT_EXPECT_EQ(test, hold.real_valid_ns, 1000000000ULL);

	/*
	 * Idle CPUs ride out dark sensors up to APPLE_PMP_GATED_IDLE_CAP_NS,
	 * advancing valid_ns while keeping real_valid_ns anchored to the last
	 * real sample.
	 */
	mc = 0;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 10000000000ULL, &mc,
						    -ENODATA, true),
			0);
	KUNIT_EXPECT_EQ(test, mc, 45000L);
	KUNIT_EXPECT_EQ(test, hold.valid_ns, 10000000000ULL);
	KUNIT_EXPECT_EQ(test, hold.real_valid_ns, 1000000000ULL);

	/* Once work begins, the hold lasts < APPLE_PMP_GATED_HOLD_NS, then fails closed. */
	mc = 0;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold,
						    10000000000ULL +
						    APPLE_PMP_GATED_HOLD_NS - 1,
						    &mc, -ENODATA, false),
			0);
	KUNIT_EXPECT_EQ(test, mc, 45000L);
	mc = 0;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold,
						    10000000000ULL +
						    APPLE_PMP_GATED_HOLD_NS,
						    &mc, -ENODATA, false),
			-ENODATA);
	KUNIT_EXPECT_EQ(test, hold.valid_ns, 0ULL);
	KUNIT_EXPECT_EQ(test, hold.real_valid_ns, 0ULL);

	/* A fault cannot clear on subsequent idle -ENODATA without a live sample. */
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 13000000000ULL, &mc,
						    -ENODATA, true),
			-ENODATA);

	/* Absolute idle cap fails closed even when CPUs stay idle continuously. */
	mc = 48000;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 20000000000ULL, &mc,
						    0, true),
			0);
	mc = 0;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold,
						    20000000000ULL +
						    APPLE_PMP_GATED_IDLE_CAP_NS - 1,
						    &mc, -ENODATA, true),
			0);
	KUNIT_EXPECT_EQ(test, mc, 48000L);
	mc = 0;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold,
						    20000000000ULL +
						    APPLE_PMP_GATED_IDLE_CAP_NS,
						    &mc, -ENODATA, true),
			-ENODATA);
	KUNIT_EXPECT_EQ(test, hold.valid_ns, 0ULL);
	KUNIT_EXPECT_EQ(test, hold.real_valid_ns, 0ULL);

	/* Busy transition near the idle cap still cannot exceed the absolute cap. */
	mc = 49000;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 40000000000ULL, &mc,
						    0, true),
			0);
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold,
						    40000000000ULL +
						    APPLE_PMP_GATED_IDLE_CAP_NS -
						    500000000ULL,
						    &mc, -ENODATA, true),
			0);
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold,
						    40000000000ULL +
						    APPLE_PMP_GATED_IDLE_CAP_NS,
						    &mc, -ENODATA, false),
			-ENODATA);

	/*
	 * A reading at APPLE_PMP_GATED_HOLD_MC is held only across one transient
	 * refresh glitch (up to APPLE_PMP_TRANSIENT_HOLD_NS), even while idle.
	 */
	mc = APPLE_PMP_GATED_HOLD_MC;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 60000000000ULL, &mc,
						    0, true),
			0);
	mc = 0;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 60000000000ULL +
						    APPLE_PMP_TRANSIENT_HOLD_NS,
						    &mc, -ENODATA, true),
			0);
	KUNIT_EXPECT_EQ(test, mc, (long)APPLE_PMP_GATED_HOLD_MC);
	KUNIT_EXPECT_EQ(test, hold.valid_ns, 60000000000ULL);
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 60000000000ULL +
						    APPLE_PMP_TRANSIENT_HOLD_NS + 1,
						    &mc, -ENODATA, true),
			-ENODATA);
	KUNIT_EXPECT_EQ(test, hold.valid_ns, 0ULL);
	KUNIT_EXPECT_EQ(test, hold.real_valid_ns, 0ULL);

	/* At or above passive throttling there is no transient hold either. */
	mc = APPLE_PMP_PASSIVE_MC;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 62000000000ULL, &mc,
						    0, true),
			0);
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 62000000001ULL, &mc,
						    -ENODATA, true),
			-ENODATA);

	/* Non-ENODATA errors always fail closed and invalidate the hold. */
	mc = 50000;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 65000000000ULL, &mc,
						    0, true),
			0);
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 65100000000ULL, &mc,
						    -EIO, true),
			-EIO);
	KUNIT_EXPECT_EQ(test, hold.valid_ns, 0ULL);
	KUNIT_EXPECT_EQ(test, hold.real_valid_ns, 0ULL);

	/*
	 * Sleep resume restarts the busy-hold clock for a cool valid hold, but
	 * keeps the real-sample age: ktime does not count the suspended time.
	 */
	mc = 52000;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 70000000000ULL, &mc,
						    0, false),
			0);
	apple_pmp_gated_hold_resume(&hold, 71500000000ULL);
	KUNIT_EXPECT_EQ(test, hold.valid_ns, 71500000000ULL);
	KUNIT_EXPECT_EQ(test, hold.real_valid_ns, 70000000000ULL);
	mc = 0;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 73000000000ULL, &mc,
						    -ENODATA, false),
			0);
	KUNIT_EXPECT_EQ(test, mc, 52000L);

	/*
	 * Aborted suspends run .complete without a new sample: however often it
	 * runs, the absolute cap still counts from the last real read.
	 */
	apple_pmp_gated_hold_resume(&hold, 80000000000ULL);
	apple_pmp_gated_hold_resume(&hold, 84900000000ULL);
	KUNIT_EXPECT_EQ(test, hold.real_valid_ns, 70000000000ULL);
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 70000000000ULL +
						    APPLE_PMP_GATED_IDLE_CAP_NS - 1,
						    &mc, -ENODATA, true),
			0);
	apple_pmp_gated_hold_resume(&hold, 70000000000ULL +
				    APPLE_PMP_GATED_IDLE_CAP_NS - 1);
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 70000000000ULL +
						    APPLE_PMP_GATED_IDLE_CAP_NS,
						    &mc, -ENODATA, true),
			-ENODATA);
	KUNIT_EXPECT_EQ(test, hold.real_valid_ns, 0ULL);
	mc = 52000;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 151000000000ULL, &mc,
						    0, false),
			0);

	/* Resume must not grant a hold after a hot reading or fault. */
	mc = APPLE_PMP_GATED_HOLD_MC;
	KUNIT_EXPECT_EQ(test,
			apple_pmp_gated_hold_sample(&hold, 152000000000ULL, &mc,
						    0, false),
			0);
	apple_pmp_gated_hold_resume(&hold, 160000000000ULL);
	KUNIT_EXPECT_EQ(test, hold.valid_ns, 152000000000ULL);
	KUNIT_EXPECT_EQ(test, hold.real_valid_ns, 152000000000ULL);
	apple_pmp_gated_hold_reset(&hold);
	apple_pmp_gated_hold_resume(&hold, 165000000000ULL);
	KUNIT_EXPECT_EQ(test, hold.valid_ns, 0ULL);
	KUNIT_EXPECT_EQ(test, hold.real_valid_ns, 0ULL);
}

/*
 * A load that powers its cluster for 30 ms of every 100 ms, with the slow samples
 * in the gated part. Slow sampling alone loses the sensors to the 2 s hold; fast
 * sampling while dark and busy reads the cluster before that.
 */
static void apple_pmp_test_dark_fast(struct kunit *test)
{
	const u64 ms = 1000000ULL;
	unsigned int pass;

	const u64 real = 1000 * ms;
	const u64 hold_ns = APPLE_PMP_GATED_HOLD_NS;

	KUNIT_EXPECT_TRUE(test, apple_pmp_dark_fast(-ENODATA, false, real, real));
	KUNIT_EXPECT_FALSE(test, apple_pmp_dark_fast(-ENODATA, true, real, real));
	KUNIT_EXPECT_FALSE(test, apple_pmp_dark_fast(0, false, real, real));
	KUNIT_EXPECT_FALSE(test, apple_pmp_dark_fast(-EIO, false, real, real));
	/* Idle: slow until the dark span outlasts the busy hold, then fast. */
	KUNIT_EXPECT_FALSE(test, apple_pmp_dark_fast(-ENODATA, true, real,
						     real + hold_ns - 1));
	KUNIT_EXPECT_TRUE(test, apple_pmp_dark_fast(-ENODATA, true, real,
						    real + hold_ns));
	KUNIT_EXPECT_TRUE(test, apple_pmp_dark_fast(-ENODATA, true, real,
						    real + hold_ns + APPLE_PMP_DARK_FAST_NS - 1));
	/* ...and slow again once the window has passed. */
	KUNIT_EXPECT_FALSE(test, apple_pmp_dark_fast(-ENODATA, true, real,
						     real + hold_ns + APPLE_PMP_DARK_FAST_NS));
	KUNIT_EXPECT_FALSE(test, apple_pmp_dark_fast(-ENODATA, true, 0, real));
	KUNIT_EXPECT_FALSE(test, apple_pmp_dark_fast(0, true, real, real + hold_ns));

	for (pass = 0; pass < 2; pass++) {
		struct apple_pmp_gated_hold hold;
		unsigned int faults = 0, reads = 0;
		u64 t = 1000 * ms, worst = 0;
		long mc = 70000;

		apple_pmp_gated_hold_reset(&hold);
		KUNIT_EXPECT_EQ(test, apple_pmp_gated_hold_sample(&hold, t, &mc, 0, false), 0);
		t += 50 * ms;
		while (t < 11000 * ms) {
			u64 phase;
			int raw;

			div64_u64_rem(t, 100 * ms, &phase);
			raw = phase < 30 * ms ? 0 : -ENODATA;
			mc = 70000;
			reads += !raw;
			if (apple_pmp_gated_hold_sample(&hold, t, &mc, raw, false))
				faults++;
			else
				worst = max(worst, t - hold.real_valid_ns);
			t += pass && apple_pmp_dark_fast(raw, false, hold.dark_ns, t) ?
			     5 * ms : 100 * ms;
		}
		if (pass) {
			KUNIT_EXPECT_EQ(test, faults, 0U);
			KUNIT_EXPECT_GT(test, reads, 0U);
			KUNIT_EXPECT_LE(test, worst, 150 * ms);
		} else {
			KUNIT_EXPECT_GT(test, faults, 0U);
			KUNIT_EXPECT_EQ(test, reads, 0U);
		}
	}
}

/*
 * An idle machine whose sensors read valid for 10 ms of every 300 ms, with
 * the 100 ms slow polls always landing in the dark part. Slow sampling alone
 * never reads them again and loses the hold at APPLE_PMP_GATED_IDLE_CAP_NS;
 * fast sampling once a dark span outlasts the busy hold finds the next burst
 * and goes back to the slow cadence.
 */
static void apple_pmp_test_dark_fast_idle(struct kunit *test)
{
	const u64 ms = 1000000ULL, end = 61000 * ms;
	unsigned int pass;

	for (pass = 0; pass < 2; pass++) {
		struct apple_pmp_gated_hold hold;
		unsigned int faults = 0, reads = 0, polls = 0;
		u64 t = 1000 * ms, worst = 0;
		long mc = 45000;

		apple_pmp_gated_hold_reset(&hold);
		KUNIT_EXPECT_EQ(test, apple_pmp_gated_hold_sample(&hold, t, &mc, 0, true), 0);
		t += 50 * ms;
		while (t < end) {
			u64 phase, dark = hold.dark_ns;
			int raw;

			div64_u64_rem(t, 300 * ms, &phase);
			raw = phase < 10 * ms ? 0 : -ENODATA;
			mc = 45000;
			reads += !raw;
			polls++;
			if (apple_pmp_gated_hold_sample(&hold, t, &mc, raw, true))
				faults++;
			else
				worst = max(worst, t - hold.real_valid_ns);
			t += pass && apple_pmp_dark_fast(raw, true, dark, t) ?
			     5 * ms : 100 * ms;
		}
		if (pass) {
			KUNIT_EXPECT_EQ(test, faults, 0U);
			KUNIT_EXPECT_GT(test, reads, 0U);
			KUNIT_EXPECT_LE(test, worst, APPLE_PMP_GATED_HOLD_NS + 400 * ms);
			/* Mostly slow: well under a quarter of an all-fast run. */
			KUNIT_EXPECT_LT(test, polls, (unsigned int)div64_u64(end, 5 * ms) / 4);
		} else {
			KUNIT_EXPECT_GT(test, faults, 0U);
			KUNIT_EXPECT_EQ(test, reads, 0U);
		}
	}
}

/*
 * An idle machine whose sensors go dark for good after one real reading. The
 * dark-span probe window fires once and dark_fast stays false after
 * window_end; once the hold fails closed at APPLE_PMP_GATED_IDLE_CAP_NS
 * (clearing real_valid_ns), cooling fault recovery takes over fast polling
 * while dark_fast remains false. A wake restarts the dark span and allows one
 * more window.
 */
static void apple_pmp_test_dark_fast_gone(struct kunit *test)
{
	const u64 ms = 1000000ULL, start = 1000 * ms, end = 61000 * ms;
	struct apple_pmp_cooling cooling;
	struct apple_pmp_gated_hold hold;
	unsigned int faults = 0, pre_cap_fast = 0, pre_cap_late_fast = 0, fault_fast = 0;
	unsigned int dark_late_fast = 0;
	u64 t = start, window_end, wake;
	long mc = 45000;

	/* Settle startup cooling so cadence reflects dark-window and cap transitions. */
	apple_pmp_gated_hold_reset(&hold);
	apple_pmp_cooling_init(&cooling);
	while (apple_pmp_cooling_fast(&cooling, mc, 0)) {
		t += 5 * ms;
		KUNIT_EXPECT_EQ(test, apple_pmp_gated_hold_sample(&hold, t, &mc, 0, true), 0);
		apple_pmp_cooling_sample(&cooling, t, mc, 0);
	}
	window_end = t + APPLE_PMP_GATED_HOLD_NS + APPLE_PMP_DARK_FAST_NS;
	t += 50 * ms;
	while (t < end) {
		u64 dark = hold.dark_ns;
		bool f, df;
		int ret;

		mc = 45000;
		ret = apple_pmp_gated_hold_sample(&hold, t, &mc, -ENODATA, true);
		apple_pmp_cooling_sample(&cooling, t, mc, ret);
		df = apple_pmp_dark_fast(-ENODATA, true, dark, t);
		f = apple_pmp_poll_fast(&cooling, mc, ret, -ENODATA, true, dark, t);
		if (ret) {
			faults++;
			fault_fast += f;
		} else {
			pre_cap_fast += f;
			pre_cap_late_fast += f && t >= window_end;
		}
		dark_late_fast += df && t >= window_end;
		t += f ? 5 * ms : 100 * ms;
	}
	KUNIT_EXPECT_GT(test, faults, 0U);
	KUNIT_EXPECT_EQ(test, fault_fast, faults);
	KUNIT_EXPECT_EQ(test, hold.real_valid_ns, 0ULL);
	KUNIT_EXPECT_EQ(test, pre_cap_late_fast, 0U);
	KUNIT_EXPECT_EQ(test, dark_late_fast, 0U);
	KUNIT_EXPECT_LE(test, pre_cap_fast,
			(unsigned int)div64_u64(APPLE_PMP_DARK_FAST_NS, 5 * ms) + 1);

	wake = t + 1000 * ms;
	apple_pmp_gated_hold_resume(&hold, wake);
	KUNIT_EXPECT_FALSE(test, apple_pmp_dark_fast(-ENODATA, true, hold.dark_ns, wake));
	KUNIT_EXPECT_TRUE(test, apple_pmp_dark_fast(-ENODATA, true, hold.dark_ns,
						    wake + APPLE_PMP_GATED_HOLD_NS));
	KUNIT_EXPECT_FALSE(test, apple_pmp_dark_fast(-ENODATA, true, hold.dark_ns,
						     wake + APPLE_PMP_GATED_HOLD_NS +
						     APPLE_PMP_DARK_FAST_NS));
}

static void apple_pmp_test_dark_fast_gpu_busy(struct kunit *test)
{
	bool idle_gpu = apple_pmp_die_idle(true, 0, 43);
	bool busy_gpu = apple_pmp_die_idle(true, 0, 1630);
	bool threshold_gpu = apple_pmp_die_idle(true, 0, APPLE_PMP_GPU_BUSY_MW);
	bool stale_err = apple_pmp_die_idle(true, -ENODATA, 1630);
	/* Inside the busy hold of a dark span, so idle stays on the slow cadence. */
	const u64 real = 1000000000ULL;

	/*
	 * When CPUs are idle but a valid GPU rail reading meets or exceeds
	 * APPLE_PMP_GPU_BUSY_MW, gated hold uses the 2 s busy cap, so dark
	 * sampling must switch to the fast cadence rather than stay on the
	 * 100 ms slow poll. A failed rail read keeps the stale value and does
	 * not force fast dark polling.
	 */
	KUNIT_EXPECT_FALSE(test, apple_pmp_dark_fast(-ENODATA, idle_gpu, real, real));
	KUNIT_EXPECT_TRUE(test, apple_pmp_dark_fast(-ENODATA, busy_gpu, real, real));
	KUNIT_EXPECT_TRUE(test, apple_pmp_dark_fast(-ENODATA, threshold_gpu, real, real));
	KUNIT_EXPECT_FALSE(test, apple_pmp_dark_fast(-ENODATA, stale_err, real, real));
	KUNIT_EXPECT_FALSE(test, apple_pmp_dark_fast(0, busy_gpu, real, real));
}

static void apple_pmp_test_die_idle(struct kunit *test)
{
	/* An idle J773g's highest GPU rail reading, and one under a light GPU load. */
	KUNIT_EXPECT_TRUE(test, apple_pmp_die_idle(true, 0, 43));
	KUNIT_EXPECT_FALSE(test, apple_pmp_die_idle(true, 0, 1630));
	KUNIT_EXPECT_TRUE(test, apple_pmp_die_idle(true, 0, APPLE_PMP_GPU_BUSY_MW - 1));
	KUNIT_EXPECT_FALSE(test, apple_pmp_die_idle(true, 0, APPLE_PMP_GPU_BUSY_MW));
	/* A failed read keeps the last rail value: it says nothing about now. */
	KUNIT_EXPECT_TRUE(test, apple_pmp_die_idle(true, -ENODATA, 1630));
	KUNIT_EXPECT_FALSE(test, apple_pmp_die_idle(false, 0, 0));
	KUNIT_EXPECT_FALSE(test, apple_pmp_die_idle(false, -ENODATA, 0));
}

/*
 * Ten idle minutes with one reading every 14 s must cost no sensor error and
 * keep fast polling bounded to the dark-span window [HOLD, HOLD + DARK_FAST)
 * using the production combined cadence expression.
 */
static void apple_pmp_test_dark_idle_rate(struct kunit *test)
{
	const u64 start = 10ULL * NSEC_PER_SEC, dark = 14ULL * NSEC_PER_SEC;
	const unsigned int max_fast_per_span =
		(unsigned int)div64_u64(APPLE_PMP_DARK_FAST_NS, 5ULL * NSEC_PER_MSEC);
	unsigned int polls = 0, fast_polls = 0, span_fast = 0, errors = 0;
	struct apple_pmp_cooling cooling;
	struct apple_pmp_gated_hold hold;
	u64 now = 0, real = 0;
	bool fast = true;

	apple_pmp_gated_hold_reset(&hold);
	apple_pmp_cooling_init(&cooling);
	while (now < start + 600ULL * NSEC_PER_SEC) {
		bool valid = now < start || now - real >= dark;
		u64 dark_ns = hold.dark_ns;
		long mc = valid ? 46000 : 0;
		int raw_ret = valid ? 0 : -ENODATA;
		bool was_fast = fast;
		int ret;

		now += (fast ? 5 : 100) * NSEC_PER_MSEC;
		if (valid)
			real = now;
		ret = apple_pmp_gated_hold_sample(&hold, now, &mc, raw_ret, true);
		apple_pmp_cooling_sample(&cooling, now, mc, ret);
		fast = apple_pmp_poll_fast(&cooling, mc, ret, raw_ret, true, dark_ns, now);
		if (now > start) {
			polls++;
			errors += ret != 0;
			if (was_fast) {
				fast_polls++;
				span_fast++;
				/* +1 for an armed hrtimer tick before fast_poll clears. */
				KUNIT_EXPECT_LE(test, span_fast, max_fast_per_span + 1);
			}
			if (valid)
				span_fast = 0;
		}
	}
	KUNIT_EXPECT_EQ(test, errors, 0U);
	KUNIT_EXPECT_GT(test, fast_polls, 0U);
	/* Bounded fast windows plus slow cadence: far below 120,000 all-fast polls. */
	KUNIT_EXPECT_LT(test, polls, 30000U);
}

static void apple_pmp_test_cpu_idle_tracker(struct kunit *test)
{
	struct apple_pmp_idle_tracker tracker;
	struct apple_pmp_cpu_sample cpus[10] = {};
	struct apple_pmp_idle_acc acc;
	unsigned int i;

	/* Summed permille avoids per-CPU truncation (10 CPUs x 2.9% = 290). */
	KUNIT_EXPECT_EQ(test, apple_pmp_cpus_busy_permille(0, 0, 10), 1000U);
	KUNIT_EXPECT_EQ(test, apple_pmp_cpus_busy_permille(100, 1000, 0), 1000U);
	KUNIT_EXPECT_EQ(test, apple_pmp_cpus_busy_permille(29000, 1000000, 10), 290U);
	KUNIT_EXPECT_EQ(test, apple_pmp_cpus_busy_permille(24000, 1000000, 10), 240U);
	KUNIT_EXPECT_EQ(test, apple_pmp_cpus_busy_permille(25000, 1000000, 10), 250U);

	apple_pmp_idle_tracker_reset(&tracker);
	KUNIT_EXPECT_TRUE(test, apple_pmp_idle_window_due(&tracker, 100000000ULL));

	/* First call only primes per-CPU baselines and fails closed (not idle). */
	apple_pmp_idle_begin(&acc, tracker.window_ns != 0);
	for (i = 0; i < ARRAY_SIZE(cpus); i++)
		apple_pmp_idle_add_cpu(&acc, &cpus[i], true, 100000, 100000);
	KUNIT_EXPECT_FALSE(test, apple_pmp_idle_finish(&tracker, &acc, 100000000ULL));

	/* Inside APPLE_PMP_IDLE_WINDOW_NS, window is not due yet. */
	KUNIT_EXPECT_FALSE(test,
			   apple_pmp_idle_window_due(&tracker,
						     100000000ULL +
						     APPLE_PMP_IDLE_WINDOW_NS - 1));
	KUNIT_EXPECT_TRUE(test,
			  apple_pmp_idle_window_due(&tracker,
						    100000000ULL +
						    APPLE_PMP_IDLE_WINDOW_NS));

	/* Ten CPUs each at 2.9% busy sum to 290 permille (>= 250) -> busy. */
	apple_pmp_idle_begin(&acc, tracker.window_ns != 0);
	for (i = 0; i < ARRAY_SIZE(cpus); i++)
		apple_pmp_idle_add_cpu(&acc, &cpus[i], true, 197100, 200000);
	KUNIT_EXPECT_FALSE(test, apple_pmp_idle_finish(&tracker, &acc, 200000000ULL));

	/* Ten CPUs each at 2.4% busy sum to 240 permille (< 250) -> idle. */
	apple_pmp_idle_begin(&acc, tracker.window_ns != 0);
	for (i = 0; i < ARRAY_SIZE(cpus); i++)
		apple_pmp_idle_add_cpu(&acc, &cpus[i], true, 294700, 300000);
	KUNIT_EXPECT_TRUE(test, apple_pmp_idle_finish(&tracker, &acc, 300000000ULL));

	/* One CPU at 25% + nine fully idle (with slight tick skew di > dw) -> busy. */
	apple_pmp_idle_begin(&acc, tracker.window_ns != 0);
	apple_pmp_idle_add_cpu(&acc, &cpus[0], true, 369700, 400000);
	for (i = 1; i < ARRAY_SIZE(cpus); i++)
		apple_pmp_idle_add_cpu(&acc, &cpus[i], true, 394800, 400000);
	KUNIT_EXPECT_FALSE(test, apple_pmp_idle_finish(&tracker, &acc, 400000000ULL));

	/* Offline CPU clears its baseline without breaking idle detection. */
	apple_pmp_idle_begin(&acc, tracker.window_ns != 0);
	apple_pmp_idle_add_cpu(&acc, &cpus[0], false, 0, 0);
	for (i = 1; i < ARRAY_SIZE(cpus); i++)
		apple_pmp_idle_add_cpu(&acc, &cpus[i], true, 494800, 500000);
	KUNIT_EXPECT_TRUE(test, apple_pmp_idle_finish(&tracker, &acc, 500000000ULL));
	KUNIT_EXPECT_EQ(test, cpus[0].wall, 0ULL);

	/* Re-onlining CPU 0 fails closed for one window to re-prime its baseline. */
	apple_pmp_idle_begin(&acc, tracker.window_ns != 0);
	apple_pmp_idle_add_cpu(&acc, &cpus[0], true, 600000, 600000);
	for (i = 1; i < ARRAY_SIZE(cpus); i++)
		apple_pmp_idle_add_cpu(&acc, &cpus[i], true, 594800, 600000);
	KUNIT_EXPECT_FALSE(test, apple_pmp_idle_finish(&tracker, &acc, 600000000ULL));

	/* Next window with all CPUs primed and quiet is idle again. */
	apple_pmp_idle_begin(&acc, tracker.window_ns != 0);
	apple_pmp_idle_add_cpu(&acc, &cpus[0], true, 700000, 700000);
	for (i = 1; i < ARRAY_SIZE(cpus); i++)
		apple_pmp_idle_add_cpu(&acc, &cpus[i], true, 694800, 700000);
	KUNIT_EXPECT_TRUE(test, apple_pmp_idle_finish(&tracker, &acc, 700000000ULL));

	/* Zero idle advance on one CPU counts as 100% busy for that core -> busy. */
	apple_pmp_idle_begin(&acc, tracker.window_ns != 0);
	apple_pmp_idle_add_cpu(&acc, &cpus[0], true, 700000, 800000);
	for (i = 1; i < ARRAY_SIZE(cpus); i++)
		apple_pmp_idle_add_cpu(&acc, &cpus[i], true, 794800, 800000);
	KUNIT_EXPECT_FALSE(test, apple_pmp_idle_finish(&tracker, &acc, 800000000ULL));

	/* Non-advancing wall time on any online CPU fails closed. */
	apple_pmp_idle_begin(&acc, tracker.window_ns != 0);
	apple_pmp_idle_add_cpu(&acc, &cpus[0], true, 700000, 800000);
	for (i = 1; i < ARRAY_SIZE(cpus); i++)
		apple_pmp_idle_add_cpu(&acc, &cpus[i], true, 894800, 900000);
	KUNIT_EXPECT_FALSE(test, apple_pmp_idle_finish(&tracker, &acc, 900000000ULL));

	/* All CPUs offline fails closed. */
	apple_pmp_idle_begin(&acc, tracker.window_ns != 0);
	for (i = 0; i < ARRAY_SIZE(cpus); i++)
		apple_pmp_idle_add_cpu(&acc, &cpus[i], false, 0, 0);
	KUNIT_EXPECT_FALSE(test, apple_pmp_idle_finish(&tracker, &acc, 1000000000ULL));
}

static void apple_pmp_test_zone_notify(struct kunit *test)
{
	struct apple_pmp_zone_notify notify;
	const u64 interval = 100000000ULL;

	apple_pmp_zone_notify_reset(&notify);

	/* Healthy updates are throttled to the governor interval (never re-enable). */
	KUNIT_EXPECT_EQ(test,
			(int)apple_pmp_zone_notify_step(&notify, 100000000ULL, 0,
							false, interval),
			APPLE_PMP_ZONE_UPDATE);
	KUNIT_EXPECT_EQ(test,
			(int)apple_pmp_zone_notify_step(&notify, 150000000ULL, 0,
							false, interval),
			APPLE_PMP_ZONE_NONE);
	KUNIT_EXPECT_EQ(test,
			(int)apple_pmp_zone_notify_step(&notify, 200000000ULL, 0,
							false, interval),
			APPLE_PMP_ZONE_UPDATE);

	/* Fault entry notifies once; subsequent fault polls let thermal_core back off. */
	KUNIT_EXPECT_EQ(test,
			(int)apple_pmp_zone_notify_step(&notify, 205000000ULL,
							-ENODATA, false, interval),
			APPLE_PMP_ZONE_UPDATE);
	KUNIT_EXPECT_EQ(test,
			(int)apple_pmp_zone_notify_step(&notify, 210000000ULL,
							-ENODATA, false, interval),
			APPLE_PMP_ZONE_NONE);
	KUNIT_EXPECT_EQ(test,
			(int)apple_pmp_zone_notify_step(&notify, 500000000ULL,
							-ENODATA, false, interval),
			APPLE_PMP_ZONE_NONE);

	/* Recovery notifies immediately without waiting for the governor interval. */
	KUNIT_EXPECT_EQ(test,
			(int)apple_pmp_zone_notify_step(&notify, 505000000ULL, 0,
							false, interval),
			APPLE_PMP_ZONE_UPDATE);
	KUNIT_EXPECT_EQ(test,
			(int)apple_pmp_zone_notify_step(&notify, 510000000ULL, 0,
							false, interval),
			APPLE_PMP_ZONE_NONE);

	/* Recovery after thermal_zone_broken_disable() re-enables, then updates on next poll. */
	KUNIT_EXPECT_EQ(test,
			(int)apple_pmp_zone_notify_step(&notify, 600000000ULL,
							-ENODATA, false, interval),
			APPLE_PMP_ZONE_UPDATE);
	KUNIT_EXPECT_EQ(test,
			(int)apple_pmp_zone_notify_step(&notify, 700000000ULL,
							-ENODATA, true, interval),
			APPLE_PMP_ZONE_NONE);
	KUNIT_EXPECT_EQ(test,
			(int)apple_pmp_zone_notify_step(&notify, 705000000ULL, 0,
							true, interval),
			APPLE_PMP_ZONE_REENABLE);
	/* Failed re-enable retries are throttled to interval_ns. */
	KUNIT_EXPECT_EQ(test,
			(int)apple_pmp_zone_notify_step(&notify, 710000000ULL, 0,
							true, interval),
			APPLE_PMP_ZONE_NONE);
	/* A recurring fault while re-enable is pending stays quiet until recovery. */
	KUNIT_EXPECT_EQ(test,
			(int)apple_pmp_zone_notify_step(&notify, 715000000ULL,
							-ENODATA, true, interval),
			APPLE_PMP_ZONE_NONE);
	KUNIT_EXPECT_EQ(test,
			(int)apple_pmp_zone_notify_step(&notify, 720000000ULL, 0,
							true, interval),
			APPLE_PMP_ZONE_REENABLE);
	KUNIT_EXPECT_EQ(test,
			(int)apple_pmp_zone_notify_step(&notify, 820000000ULL, 0,
							true, interval),
			APPLE_PMP_ZONE_REENABLE);
	/* Once re-enable clears fault_disabled, the next good sample updates immediately. */
	KUNIT_EXPECT_EQ(test,
			(int)apple_pmp_zone_notify_step(&notify, 825000000ULL, 0,
							false, interval),
			APPLE_PMP_ZONE_UPDATE);
}

static void apple_pmp_test_fault_disable_origin(struct kunit *test)
{
	int core_task = 0, user_task = 0;

	/* The core's broken-sensor disable runs in the task whose read failed. */
	KUNIT_EXPECT_TRUE(test, apple_pmp_fault_disable(&core_task, &core_task,
							-ENODATA));
	KUNIT_EXPECT_TRUE(test, apple_pmp_fault_disable(&core_task, &core_task,
							-EIO));
	/* A user space disable during the same fault comes from another task. */
	KUNIT_EXPECT_FALSE(test, apple_pmp_fault_disable(&core_task, &user_task,
							 -ENODATA));
	/* No failed read, or a healthy or still-starting zone: never a fault disable. */
	KUNIT_EXPECT_FALSE(test, apple_pmp_fault_disable(NULL, &user_task,
							 -ENODATA));
	KUNIT_EXPECT_FALSE(test, apple_pmp_fault_disable(&core_task, &core_task, 0));
	KUNIT_EXPECT_FALSE(test, apple_pmp_fault_disable(&core_task, &core_task,
							 -EAGAIN));
	/*
	 * A user task that reads a failing temp and then writes mode=disabled
	 * itself is not recorded as the failed reader, so its disable stays.
	 */
	KUNIT_EXPECT_PTR_EQ(test, apple_pmp_fault_reader(&user_task, false), NULL);
	KUNIT_EXPECT_FALSE(test,
			   apple_pmp_fault_disable(apple_pmp_fault_reader(&user_task, false),
						   &user_task, -ENODATA));
	KUNIT_EXPECT_PTR_EQ(test, apple_pmp_fault_reader(&core_task, true),
			    (const void *)&core_task);
	KUNIT_EXPECT_TRUE(test,
			  apple_pmp_fault_disable(apple_pmp_fault_reader(&core_task, true),
						  &core_task, -ENODATA));
}

static void apple_pmp_test_unbudgeted(struct kunit *test)
{
	struct apple_pmp_power_policy state;
	u32 rails[3] = {20000, 4000, 12000};
	unsigned long long now = 0;
	unsigned int i;

	apple_pmp_power_init_unbudgeted(&state);
	apple_pmp_power_set_active(&state, 7);
	/* A cool start grants no burst credit; restricted until confirmed. */
	for (i = 1; i <= 3; i++)
		apple_pmp_power_sample(&state, now += 500000000ULL, rails, 50000, 0);
	KUNIT_EXPECT_FALSE(test, state.fault);
	KUNIT_EXPECT_EQ(test, state.credit_mj, 0LL);
	KUNIT_EXPECT_EQ(test, state.level[0] + state.level[1] + state.level[2], 23U);
	/* Then one step per second, however hot and loaded. */
	for (i = 0; i < 20; i++)
		apple_pmp_power_sample(&state, now += 500000000ULL, rails, 105000, 0);
	KUNIT_EXPECT_EQ(test, state.level[0] + state.level[1] + state.level[2], 13U);
	/* Sustained heavy load on a hot die never restricts again. */
	for (i = 0; i < 1200; i++)
		apple_pmp_power_sample(&state, now += 500000000ULL, rails, 105000, 0);
	KUNIT_EXPECT_EQ(test, state.total_mw, 36000);
	KUNIT_EXPECT_EQ(test, state.level[0], 0U);
	KUNIT_EXPECT_EQ(test, state.level[1], 0U);
	KUNIT_EXPECT_EQ(test, state.level[2], 0U);
	KUNIT_EXPECT_EQ(test, state.credit_mj, 0LL);
	/* A rail fault still selects full protection. */
	apple_pmp_power_sample(&state, now += 500000000ULL, rails, 105000, -EIO);
	KUNIT_EXPECT_TRUE(test, state.fault);
	KUNIT_EXPECT_EQ(test, state.level[0], 8U);
	KUNIT_EXPECT_EQ(test, state.level[2], 8U);
	/* Recovery: three good samples, then one step per second. */
	for (i = 0; i < 22; i++)
		apple_pmp_power_sample(&state, now += 500000000ULL, rails, 105000, 0);
	KUNIT_EXPECT_EQ(test, state.level[0] + state.level[1] + state.level[2], 14U);
	for (i = 0; i < 38; i++)
		apple_pmp_power_sample(&state, now += 500000000ULL, rails, 105000, 0);
	KUNIT_EXPECT_EQ(test, state.level[0] + state.level[1] + state.level[2], 0U);
	/* A telemetry gap also selects full protection. */
	apple_pmp_power_sample(&state, now += 2500000000ULL, rails, 105000, 0);
	KUNIT_EXPECT_TRUE(test, state.fault);
	KUNIT_EXPECT_EQ(test, state.level[1], 8U);
}

static void apple_pmp_test_unbudgeted_dark(struct kunit *test)
{
	struct apple_pmp_power_policy state, budgeted;
	u32 rails[3] = {400, 200, 100};
	u32 load[3] = {15000, 3000, 0};
	unsigned long long now = 0;
	unsigned int i;

	apple_pmp_power_init_unbudgeted(&state);
	apple_pmp_power_set_active(&state, 7);
	for (i = 0; i < 60; i++)
		apple_pmp_power_sample(&state, now += 500000000ULL, load, 60000, 0);
	KUNIT_EXPECT_FALSE(test, state.fault);
	KUNIT_EXPECT_EQ(test, state.level[0] + state.level[1] + state.level[2], 0U);
	/* A 10 s dark-sensor span keeps rail telemetry fresh without clamping. */
	for (i = 0; i < 20; i++)
		apple_pmp_power_dark(&state, now += 500000000ULL, rails);
	KUNIT_EXPECT_FALSE(test, state.fault);
	KUNIT_EXPECT_EQ(test, state.last_ns, now);
	KUNIT_EXPECT_EQ(test, state.total_mw, 700);
	KUNIT_EXPECT_EQ(test, state.level[0] + state.level[1] + state.level[2], 0U);
	apple_pmp_power_sample(&state, now += 500000000ULL, load, 65000, 0);
	KUNIT_EXPECT_FALSE(test, state.fault);
	KUNIT_EXPECT_EQ(test, state.level[0] + state.level[1] + state.level[2], 0U);
	/* A genuine >2 s gap while dark still fails closed. */
	apple_pmp_power_dark(&state, now += 2500000000ULL, rails);
	KUNIT_EXPECT_TRUE(test, state.fault);
	KUNIT_EXPECT_EQ(test, state.level[0], 8U);
	KUNIT_EXPECT_EQ(test, state.level[1], 8U);
	KUNIT_EXPECT_EQ(test, state.level[2], 8U);
	/* Dark samples never clear a latched fault or release levels. */
	for (i = 0; i < 10; i++)
		apple_pmp_power_dark(&state, now += 500000000ULL, rails);
	KUNIT_EXPECT_TRUE(test, state.fault);
	KUNIT_EXPECT_EQ(test, state.level[0] + state.level[1] + state.level[2], 24U);
	/* On a budgeted (Air) policy, apple_pmp_power_dark() is a no-op. */
	apple_pmp_power_init(&budgeted);
	apple_pmp_power_set_active(&budgeted, 3);
	apple_pmp_power_sample(&budgeted, 500000000ULL, load, 60000, 0);
	apple_pmp_power_dark(&budgeted, 1000000000ULL, rails);
	KUNIT_EXPECT_EQ(test, budgeted.last_ns, 500000000ULL);
	KUNIT_EXPECT_EQ(test, budgeted.total_mw, 18000);
}

/* Rail polls run 500 ms apart plus workqueue and SMC time; J773g measured 504-509 ms. */
#define APPLE_PMP_TEST_POLL_NS 505000000ULL

static void apple_pmp_test_missing_steady(struct kunit *test,
					  struct apple_pmp_power_policy *state,
					  unsigned long long *now)
{
	const u32 load[3] = {8000, 1100, 12000};
	unsigned int i;

	apple_pmp_power_init_unbudgeted(state);
	apple_pmp_power_set_active(state, 7);
	for (i = 0; i < 60; i++)
		apple_pmp_power_sample(state, *now += APPLE_PMP_TEST_POLL_NS, load, 70000, 0);
	KUNIT_EXPECT_FALSE(test, state->fault);
	KUNIT_EXPECT_EQ(test, state->level[0] + state->level[1] + state->level[2], 0U);
}

static void apple_pmp_test_unbudgeted_missing(struct kunit *test)
{
	struct apple_pmp_power_policy state, budgeted;
	const u32 load[3] = {8000, 1100, 12000};
	const unsigned long long poll = APPLE_PMP_TEST_POLL_NS;
	unsigned long long now = 0, last;
	unsigned int i;

	/* Three zero reads on the jittered cadence, then a real sample 2.02 s
	 * after the last real one: all held, and the real sample is no gap.
	 */
	apple_pmp_test_missing_steady(test, &state, &now);
	last = state.last_ns;
	for (i = 0; i < 3; i++) {
		KUNIT_EXPECT_TRUE(test, apple_pmp_power_missing(&state, now += poll));
		KUNIT_EXPECT_EQ(test, state.last_ns, last);
	}
	apple_pmp_power_sample(&state, now += poll, load, 70000, 0);
	KUNIT_EXPECT_GT(test, now - last, 2000000000ULL);
	KUNIT_EXPECT_FALSE(test, state.fault);
	KUNIT_EXPECT_EQ(test, state.last_ns, now);
	KUNIT_EXPECT_EQ(test, state.level[0] + state.level[1] + state.level[2], 0U);

	/* A late real sample 2.4 s after the last real one, after held zero
	 * reads, is no gap either.
	 */
	apple_pmp_test_missing_steady(test, &state, &now);
	last = state.last_ns;
	for (i = 0; i < 3; i++)
		KUNIT_EXPECT_TRUE(test, apple_pmp_power_missing(&state, now += poll));
	now = last + 2400000000ULL;
	apple_pmp_power_sample(&state, now, load, 70000, 0);
	KUNIT_EXPECT_FALSE(test, state.fault);
	KUNIT_EXPECT_EQ(test, state.level[0] + state.level[1] + state.level[2], 0U);
	/* With no zero read in between, the same delay is still a telemetry gap. */
	apple_pmp_power_sample(&state, now += 2400000000ULL, load, 70000, 0);
	KUNIT_EXPECT_TRUE(test, state.fault);

	/* Zero reads past 2 s: every one from there fails closed, the last real
	 * sample time stays put, and real samples then recover as from any fault.
	 */
	apple_pmp_test_missing_steady(test, &state, &now);
	last = state.last_ns;
	for (i = 0; i < 3; i++)
		KUNIT_EXPECT_TRUE(test, apple_pmp_power_missing(&state, now += poll));
	KUNIT_EXPECT_FALSE(test, state.fault);
	for (i = 0; i < 7; i++) {
		KUNIT_EXPECT_FALSE(test, apple_pmp_power_missing(&state, now += poll));
		KUNIT_EXPECT_TRUE(test, state.fault);
		KUNIT_EXPECT_EQ(test, state.last_ns, last);
		KUNIT_EXPECT_EQ(test, state.level[0] + state.level[1] + state.level[2], 24U);
	}
	for (i = 0; i < 2; i++)
		apple_pmp_power_sample(&state, now += poll, load, 70000, 0);
	KUNIT_EXPECT_TRUE(test, state.fault);
	KUNIT_EXPECT_EQ(test, state.level[0] + state.level[1] + state.level[2], 24U);
	apple_pmp_power_sample(&state, now += poll, load, 70000, 0);
	KUNIT_EXPECT_FALSE(test, state.fault);
	KUNIT_EXPECT_EQ(test, state.level[0] + state.level[1] + state.level[2], 23U);
	for (i = 0; i < 50; i++)
		apple_pmp_power_sample(&state, now += poll, load, 70000, 0);
	KUNIT_EXPECT_FALSE(test, state.fault);
	KUNIT_EXPECT_EQ(test, state.level[0] + state.level[1] + state.level[2], 0U);

	/* No real sample yet: fail closed. */
	apple_pmp_power_init_unbudgeted(&state);
	KUNIT_EXPECT_FALSE(test, apple_pmp_power_missing(&state, 500000000ULL));
	KUNIT_EXPECT_TRUE(test, state.fault);
	/* A budgeted (Air) board fails closed on the first zero read, as before. */
	apple_pmp_power_init(&budgeted);
	apple_pmp_power_set_active(&budgeted, 7);
	now = 0;
	for (i = 0; i < 3; i++)
		apple_pmp_power_sample(&budgeted, now += 500000000ULL, load, 60000, 0);
	KUNIT_EXPECT_FALSE(test, budgeted.fault);
	KUNIT_EXPECT_FALSE(test, apple_pmp_power_missing(&budgeted, now += 500000000ULL));
	KUNIT_EXPECT_TRUE(test, budgeted.fault);
	KUNIT_EXPECT_EQ(test, budgeted.last_ns, now);
	KUNIT_EXPECT_EQ(test, budgeted.level[0] + budgeted.level[1] + budgeted.level[2], 24U);
}

static void apple_pmp_test_power_resume(struct kunit *test)
{
	const unsigned int load[3] = { 1200, 800, 1000 };
	struct apple_pmp_power_policy state;
	struct apple_pmp_gpu_lease lease = {};
	u64 epoch, now = 0, pause_ns, wake_ns;
	unsigned int i;

	apple_pmp_power_init(&state);
	apple_pmp_power_set_active(&state, 7);
	epoch = apple_pmp_gpu_lease_attach(&lease);
	for (i = 0; i < 3; i++)
		apple_pmp_power_sample(&state, now += 500000000ULL, load, 65000, 0);
	KUNIT_EXPECT_FALSE(test, state.fault);

	/* Healthy 300 ms pre-suspend sample age survives a 19 s paused window. */
	pause_ns = now + 300000000ULL;
	wake_ns = pause_ns + 19000000000ULL;
	apple_pmp_power_resume(&state, pause_ns, wake_ns);
	KUNIT_EXPECT_EQ(test, wake_ns - state.last_ns, 300000000ULL);
	apple_pmp_gpu_lease_publish(&lease, epoch, state.level[2], state.last_ns);
	KUNIT_EXPECT_EQ(test, apple_pmp_gpu_lease_level(&lease, epoch, wake_ns),
			state.level[2]);

	/* Already-stale sample (>3 s old) stays stale across sleep and aborted suspends. */
	pause_ns = state.last_ns + APPLE_PMP_POWER_STALE_NS + 500000000ULL;
	wake_ns = pause_ns + 5000000000ULL;
	apple_pmp_power_resume(&state, pause_ns, wake_ns);
	KUNIT_EXPECT_EQ(test, wake_ns - state.last_ns,
			APPLE_PMP_POWER_STALE_NS + 500000000ULL);
	apple_pmp_gpu_lease_publish(&lease, epoch, 0, state.last_ns);
	KUNIT_EXPECT_EQ(test, apple_pmp_gpu_lease_level(&lease, epoch, wake_ns), 8U);

	/* Repeated aborted suspends advance age by awake intervals and never revive. */
	pause_ns = wake_ns + 100000000ULL;
	wake_ns = pause_ns + 50000000ULL;
	apple_pmp_power_resume(&state, pause_ns, wake_ns);
	KUNIT_EXPECT_EQ(test, wake_ns - state.last_ns,
			APPLE_PMP_POWER_STALE_NS + 600000000ULL);
	apple_pmp_gpu_lease_publish(&lease, epoch, 0, state.last_ns);
	KUNIT_EXPECT_EQ(test, apple_pmp_gpu_lease_level(&lease, epoch, wake_ns), 8U);

	/* Fractional-ms boundary: 3000.3 ms age must stay expired across 50.3 ms pause. */
	state.last_ns = 1000800000ULL;
	pause_ns = 4001100000ULL;
	wake_ns = 4051400000ULL;
	KUNIT_EXPECT_GT(test, pause_ns - state.last_ns, APPLE_PMP_POWER_STALE_NS);
	apple_pmp_power_resume(&state, pause_ns, wake_ns);
	KUNIT_EXPECT_GT(test, wake_ns - state.last_ns, APPLE_PMP_POWER_STALE_NS);
	/* Even if ms truncation alone would show 3000 ms, ns check rejects republication. */
	KUNIT_EXPECT_EQ(test, wake_ns / 1000000ULL - state.last_ns / 1000000ULL, 3000ULL);
	KUNIT_EXPECT_EQ(test, wake_ns - state.last_ns, 3000300000ULL);

	/* Zero-rail timestamp shifts alongside last_ns on unbudgeted boards. */
	apple_pmp_power_init_unbudgeted(&state);
	apple_pmp_power_set_active(&state, 7);
	now = 0;
	for (i = 0; i < 3; i++)
		apple_pmp_power_sample(&state, now += 500000000ULL, load, 65000, 0);
	KUNIT_EXPECT_TRUE(test, apple_pmp_power_missing(&state, now += 500000000ULL));
	pause_ns = now + 200000000ULL;
	wake_ns = pause_ns + 10000000000ULL;
	apple_pmp_power_resume(&state, pause_ns, wake_ns);
	KUNIT_EXPECT_EQ(test, wake_ns - state.zero_ns, 200000000ULL);
	KUNIT_EXPECT_EQ(test, wake_ns - state.last_ns, 700000000ULL);
}

static struct kunit_case apple_pmp_policy_cases[] = {
	KUNIT_CASE(apple_pmp_test_fault_recovery),
	KUNIT_CASE(apple_pmp_test_poll_cadence),
	KUNIT_CASE(apple_pmp_test_critical_confirmation),
	KUNIT_CASE(apple_pmp_test_power_validation),
	KUNIT_CASE(apple_pmp_test_gpu_budget_freshness),
	KUNIT_CASE(apple_pmp_test_shared_power_arbitration),
	KUNIT_CASE(apple_pmp_test_gpu_attachment),
	KUNIT_CASE(apple_pmp_test_gated_hold),
	KUNIT_CASE(apple_pmp_test_dark_fast),
	KUNIT_CASE(apple_pmp_test_dark_fast_idle),
	KUNIT_CASE(apple_pmp_test_dark_fast_gone),
	KUNIT_CASE(apple_pmp_test_dark_fast_gpu_busy),
	KUNIT_CASE(apple_pmp_test_die_idle),
	KUNIT_CASE(apple_pmp_test_dark_idle_rate),
	KUNIT_CASE(apple_pmp_test_cpu_idle_tracker),
	KUNIT_CASE(apple_pmp_test_zone_notify),
	KUNIT_CASE(apple_pmp_test_fault_disable_origin),
	KUNIT_CASE(apple_pmp_test_unbudgeted),
	KUNIT_CASE(apple_pmp_test_unbudgeted_dark),
	KUNIT_CASE(apple_pmp_test_unbudgeted_missing),
	KUNIT_CASE(apple_pmp_test_power_resume),
	{},
};

static struct kunit_suite apple_pmp_policy_suite = {
	.name = "apple-pmp-policy",
	.test_cases = apple_pmp_policy_cases,
};
kunit_test_suite(apple_pmp_policy_suite);
MODULE_DESCRIPTION("KUnit tests for the Apple PMP thermal policy");
MODULE_LICENSE("Dual MIT/GPL");
