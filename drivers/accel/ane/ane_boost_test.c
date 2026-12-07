// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit tests for ANE engine-busy CPU cluster boost release timing and
 * cpufreq policy leader selection. Included by ane_boost.c when KUnit is
 * reachable.
 */
#include <kunit/test.h>
#include <linux/cpumask.h>
#include <linux/delay.h>

struct ane_boost_test_state {
	struct ane_device ane;
	unsigned int saved_idle_ms;
};

static void ane_boost_test_cleanup(void *data)
{
	struct ane_boost_test_state *s = data;

	ane_boost_exit(&s->ane);
	WRITE_ONCE(boost_idle_ms, s->saved_idle_ms);
	kfree(s);
}

static struct ane_boost_test_state *ane_boost_test_setup(struct kunit *test)
{
	struct ane_boost_test_state *s;
	int ret;

	s = kzalloc_obj(*s, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, s);
	s->saved_idle_ms = READ_ONCE(boost_idle_ms);

	ret = kunit_add_action_or_reset(test, ane_boost_test_cleanup, s);
	KUNIT_ASSERT_EQ(test, ret, 0);

	ret = ane_boost_init(&s->ane);
	KUNIT_ASSERT_EQ(test, ret, 0);
	return s;
}

static bool ane_boost_test_is_on(struct ane_boost *b)
{
	bool on;

	mutex_lock(&b->lock);
	on = b->on;
	mutex_unlock(&b->lock);
	return on;
}

static void ane_boost_test_wait_off(struct ane_boost *b, unsigned int max_ms)
{
	unsigned int waited;

	for (waited = 0; waited < max_ms; waited += 20) {
		if (!ane_boost_test_is_on(b) && !delayed_work_pending(&b->off))
			return;
		msleep(20);
	}
	flush_delayed_work(&b->off);
}

static void ane_boost_idle_increase_rearms_test(struct kunit *test)
{
	struct ane_boost_test_state *s = ane_boost_test_setup(test);
	struct ane_boost *b = &s->ane.boost;

	/*
	 * Arm boost release with a short idle delay, then raise boost_idle_ms
	 * before the delayed work runs. When the initial timer expires early,
	 * ane_boost_off_work() must re-arm for the remaining delay instead of
	 * leaving the boost stuck on indefinitely.
	 */
	WRITE_ONCE(boost_idle_ms, 20);
	ane_boost_begin(&s->ane);
	KUNIT_ASSERT_TRUE(test, ane_boost_test_is_on(b));

	ane_boost_end(&s->ane);
	WRITE_ONCE(boost_idle_ms, 80);

	/* Trigger the early expiry deterministically before the 80 ms deadline. */
	flush_delayed_work(&b->off);
	KUNIT_EXPECT_TRUE(test, ane_boost_test_is_on(b));
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&b->off));

	/* Once the raised deadline passes, the re-armed work must drop boost. */
	ane_boost_test_wait_off(b, 500);
	KUNIT_EXPECT_FALSE(test, ane_boost_test_is_on(b));
}

static void ane_boost_idle_positive_controls_test(struct kunit *test)
{
	struct ane_boost_test_state *s = ane_boost_test_setup(test);
	struct ane_boost *b = &s->ane.boost;

	/* Normal idle expiry drops boost after the unchanged delay. */
	WRITE_ONCE(boost_idle_ms, 20);
	ane_boost_begin(&s->ane);
	KUNIT_ASSERT_TRUE(test, ane_boost_test_is_on(b));
	ane_boost_end(&s->ane);
	ane_boost_test_wait_off(b, 500);
	KUNIT_EXPECT_FALSE(test, ane_boost_test_is_on(b));

	/* Lowering boost_idle_ms to 0 while pending drops boost immediately. */
	WRITE_ONCE(boost_idle_ms, 200);
	ane_boost_begin(&s->ane);
	KUNIT_ASSERT_TRUE(test, ane_boost_test_is_on(b));
	ane_boost_end(&s->ane);
	WRITE_ONCE(boost_idle_ms, 0);
	flush_delayed_work(&b->off);
	KUNIT_EXPECT_FALSE(test, ane_boost_test_is_on(b));

	/* A new submit running when off_work fires must keep boost active. */
	WRITE_ONCE(boost_idle_ms, 20);
	ane_boost_begin(&s->ane);
	ane_boost_end(&s->ane);
	ane_boost_begin(&s->ane);
	flush_delayed_work(&b->off);
	KUNIT_EXPECT_TRUE(test, ane_boost_test_is_on(b));
	ane_boost_end(&s->ane);
	ane_boost_test_wait_off(b, 500);
	KUNIT_EXPECT_FALSE(test, ane_boost_test_is_on(b));
}

struct ane_boost_policy_test_state {
	struct cpufreq_policy policy;
	bool cpus_alloc;
	bool related_alloc;
};

static void ane_boost_policy_test_cleanup(void *data)
{
	struct ane_boost_policy_test_state *s = data;

	if (s->related_alloc)
		free_cpumask_var(s->policy.related_cpus);
	if (s->cpus_alloc)
		free_cpumask_var(s->policy.cpus);
	kfree(s);
}

static void ane_boost_policy_leader_test(struct kunit *test)
{
	struct ane_boost_policy_test_state *s;
	int ret;

	s = kzalloc_obj(*s, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, s);
	ret = kunit_add_action_or_reset(test, ane_boost_policy_test_cleanup, s);
	KUNIT_ASSERT_EQ(test, ret, 0);

	s->cpus_alloc = zalloc_cpumask_var(&s->policy.cpus, GFP_KERNEL);
	KUNIT_ASSERT_TRUE(test, s->cpus_alloc);
	s->related_alloc = zalloc_cpumask_var(&s->policy.related_cpus, GFP_KERNEL);
	KUNIT_ASSERT_TRUE(test, s->related_alloc);

	/* Positive control: all cluster CPUs online -> CPU 0 is the sole leader. */
	cpumask_set_cpu(0, s->policy.related_cpus);
	cpumask_set_cpu(0, s->policy.cpus);
	if (nr_cpu_ids >= 2) {
		cpumask_set_cpu(1, s->policy.related_cpus);
		cpumask_set_cpu(1, s->policy.cpus);
	}
	KUNIT_EXPECT_TRUE(test, ane_boost_policy_leader(0, &s->policy));
	if (nr_cpu_ids >= 2)
		KUNIT_EXPECT_FALSE(test, ane_boost_policy_leader(1, &s->policy));

	/* All cluster CPUs offline -> no CPU may be treated as leader. */
	cpumask_clear(s->policy.cpus);
	KUNIT_EXPECT_FALSE(test, ane_boost_policy_leader(0, &s->policy));

	/*
	 * Lowest-numbered CPU offline on an SMP cluster -> the first online CPU
	 * (CPU 1) must be selected as leader so the cluster is not skipped.
	 */
	if (nr_cpu_ids >= 2) {
		cpumask_set_cpu(1, s->policy.cpus);
		KUNIT_EXPECT_FALSE(test, ane_boost_policy_leader(0, &s->policy));
		KUNIT_EXPECT_TRUE(test, ane_boost_policy_leader(1, &s->policy));
	}
}

static struct kunit_case ane_boost_test_cases[] = {
	KUNIT_CASE(ane_boost_idle_increase_rearms_test),
	KUNIT_CASE(ane_boost_idle_positive_controls_test),
	KUNIT_CASE(ane_boost_policy_leader_test),
	{}
};

static struct kunit_suite ane_boost_test_suite = {
	.name = "ane-boost",
	.test_cases = ane_boost_test_cases,
};

kunit_test_suite(ane_boost_test_suite);
