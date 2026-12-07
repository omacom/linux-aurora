// SPDX-License-Identifier: GPL-2.0
/*
 * KUnit tests for wakeup IRQ consumption during dark-wake resume.
 */

#include <kunit/test.h>
#include <linux/suspend.h>

static int pm_wakeup_test_init(struct kunit *test)
{
	pm_wakeup_clear(0);
	pm_suspend_clear_flags();
	return 0;
}

static void pm_wakeup_test_exit(struct kunit *test)
{
	pm_wakeup_clear(0);
	pm_suspend_clear_flags();
}

static void pm_wakeup_consume_single_irq_test(struct kunit *test)
{
	pm_system_irq_wakeup(141);
	KUNIT_EXPECT_EQ(test, pm_wakeup_irq(), 141U);
	KUNIT_EXPECT_TRUE(test, pm_wakeup_pending());

	pm_wakeup_consume_irq(141);
	KUNIT_EXPECT_EQ(test, pm_wakeup_irq(), 0U);
	KUNIT_EXPECT_FALSE(test, pm_wakeup_pending());
}

static void pm_wakeup_consume_preserves_second_irq_test(struct kunit *test)
{
	pm_system_irq_wakeup(141);
	pm_system_irq_wakeup(200);
	KUNIT_EXPECT_EQ(test, pm_wakeup_irq(), 141U);
	KUNIT_EXPECT_TRUE(test, pm_wakeup_pending());

	pm_wakeup_consume_irq(141);
	KUNIT_EXPECT_EQ(test, pm_wakeup_irq(), 200U);
	KUNIT_EXPECT_TRUE(test, pm_wakeup_pending());

	pm_wakeup_consume_irq(200);
	KUNIT_EXPECT_EQ(test, pm_wakeup_irq(), 0U);
	KUNIT_EXPECT_FALSE(test, pm_wakeup_pending());
}

static void pm_wakeup_consume_mismatch_noop_test(struct kunit *test)
{
	pm_system_irq_wakeup(200);

	pm_wakeup_consume_irq(141);
	KUNIT_EXPECT_EQ(test, pm_wakeup_irq(), 200U);
	KUNIT_EXPECT_TRUE(test, pm_wakeup_pending());
}

static void pm_wakeup_consume_preserves_non_irq_wakeup_test(struct kunit *test)
{
	pm_system_irq_wakeup(141);
	pm_system_wakeup();

	pm_wakeup_consume_irq(141);
	KUNIT_EXPECT_EQ(test, pm_wakeup_irq(), 0U);
	KUNIT_EXPECT_TRUE(test, pm_wakeup_pending());
}

static void pm_wakeup_consume_zero_noop_test(struct kunit *test)
{
	pm_system_wakeup();

	pm_wakeup_consume_irq(0);
	KUNIT_EXPECT_EQ(test, pm_wakeup_irq(), 0U);
	KUNIT_EXPECT_TRUE(test, pm_wakeup_pending());
}

static void pm_dark_wake_consumes_matching_irq_test(struct kunit *test)
{
	pm_system_irq_wakeup(38);
	pm_set_dark_wake_irq(38);

	pm_consume_dark_wake();
	KUNIT_EXPECT_TRUE(test, pm_dark_wake());
	KUNIT_EXPECT_EQ(test, pm_wakeup_irq(), 0U);
	KUNIT_EXPECT_FALSE(test, pm_wakeup_pending());
}

static void pm_dark_wake_firmware_only_no_irq_test(struct kunit *test)
{
	pm_set_dark_wake_irq(38);
	pm_consume_dark_wake();
	KUNIT_EXPECT_TRUE(test, pm_dark_wake());
	KUNIT_EXPECT_EQ(test, pm_wakeup_irq(), 0U);
	KUNIT_EXPECT_FALSE(test, pm_wakeup_pending());

	pm_suspend_clear_flags();
	pm_set_dark_wake();
	pm_consume_dark_wake();
	KUNIT_EXPECT_TRUE(test, pm_dark_wake());
	KUNIT_EXPECT_EQ(test, pm_wakeup_irq(), 0U);
	KUNIT_EXPECT_FALSE(test, pm_wakeup_pending());
}

static void pm_dark_wake_consumes_smc_preserves_second_irq_test(struct kunit *test)
{
	pm_system_irq_wakeup(38);
	pm_system_irq_wakeup(200);
	pm_set_dark_wake_irq(38);

	pm_consume_dark_wake();
	KUNIT_EXPECT_FALSE(test, pm_dark_wake());
	KUNIT_EXPECT_EQ(test, pm_wakeup_irq(), 200U);
	KUNIT_EXPECT_TRUE(test, pm_wakeup_pending());
}

static void pm_dark_wake_preserves_sole_unrelated_irq_test(struct kunit *test)
{
	pm_system_irq_wakeup(200);
	pm_set_dark_wake_irq(38);

	pm_consume_dark_wake();
	KUNIT_EXPECT_FALSE(test, pm_dark_wake());
	KUNIT_EXPECT_EQ(test, pm_wakeup_irq(), 200U);
	KUNIT_EXPECT_TRUE(test, pm_wakeup_pending());

	pm_wakeup_clear(0);
	pm_suspend_clear_flags();
	pm_system_irq_wakeup(200);
	pm_set_dark_wake();

	pm_consume_dark_wake();
	KUNIT_EXPECT_FALSE(test, pm_dark_wake());
	KUNIT_EXPECT_EQ(test, pm_wakeup_irq(), 200U);
	KUNIT_EXPECT_TRUE(test, pm_wakeup_pending());
}

static void pm_dark_wake_preserves_unrelated_irq_before_smc_test(struct kunit *test)
{
	pm_system_irq_wakeup(200);
	pm_system_irq_wakeup(38);
	pm_set_dark_wake_irq(38);

	pm_consume_dark_wake();
	KUNIT_EXPECT_FALSE(test, pm_dark_wake());
	KUNIT_EXPECT_EQ(test, pm_wakeup_irq(), 200U);
	KUNIT_EXPECT_TRUE(test, pm_wakeup_pending());

	/* Neither IRQ was dropped: consuming 200 leaves 38 pending. */
	pm_wakeup_consume_irq(200);
	KUNIT_EXPECT_EQ(test, pm_wakeup_irq(), 38U);
	KUNIT_EXPECT_TRUE(test, pm_wakeup_pending());
}

static struct kunit_case pm_wakeup_test_cases[] = {
	KUNIT_CASE(pm_wakeup_consume_single_irq_test),
	KUNIT_CASE(pm_wakeup_consume_preserves_second_irq_test),
	KUNIT_CASE(pm_wakeup_consume_mismatch_noop_test),
	KUNIT_CASE(pm_wakeup_consume_preserves_non_irq_wakeup_test),
	KUNIT_CASE(pm_wakeup_consume_zero_noop_test),
	KUNIT_CASE(pm_dark_wake_consumes_matching_irq_test),
	KUNIT_CASE(pm_dark_wake_firmware_only_no_irq_test),
	KUNIT_CASE(pm_dark_wake_consumes_smc_preserves_second_irq_test),
	KUNIT_CASE(pm_dark_wake_preserves_sole_unrelated_irq_test),
	KUNIT_CASE(pm_dark_wake_preserves_unrelated_irq_before_smc_test),
	{},
};

static struct kunit_suite pm_wakeup_test_suite = {
	.name = "pm-wakeup-kunit-test",
	.init = pm_wakeup_test_init,
	.exit = pm_wakeup_test_exit,
	.test_cases = pm_wakeup_test_cases,
};

kunit_test_suites(&pm_wakeup_test_suite);
