// SPDX-License-Identifier: GPL-2.0
/*
 * KUnit tests for hibernation restore-state lifetime across PM transitions.
 */

#include <kunit/test.h>
#include <linux/notifier.h>
#include <linux/suspend.h>

struct hibernate_pm_observer {
	struct notifier_block nb;
	unsigned long expected_event;
	unsigned int calls;
	bool saw_restored;
	int saw_cold;
	bool saw_loading_on_prepare;
};

static int hibernate_observer_notify(struct notifier_block *nb,
				     unsigned long action, void *unused)
{
	struct hibernate_pm_observer *obs =
		container_of(nb, struct hibernate_pm_observer, nb);

	if (action == PM_RESTORE_PREPARE)
		obs->saw_loading_on_prepare = pm_hibernate_is_loading();

	if (action != obs->expected_event)
		return NOTIFY_DONE;

	obs->calls++;
	obs->saw_restored = pm_hibernate_is_restored();
	obs->saw_cold = pm_hibernate_restored_cold();
	return NOTIFY_OK;
}

static int hibernate_reject_prepare(struct notifier_block *nb,
				    unsigned long action, void *unused)
{
	if (action == PM_HIBERNATION_PREPARE)
		return notifier_from_errno(-EBUSY);
	return NOTIFY_DONE;
}

static void hibernate_test_unregister_notifier(void *data)
{
	unregister_pm_notifier(data);
}

static void hibernate_test_reset_state(void *unused)
{
	WRITE_ONCE(hibernate_restored, false);
	WRITE_ONCE(hibernate_restored_cold, -ENODATA);
	hibernate_set_loading(false);
}

static void hibernate_test_arm_cold_restored(struct kunit *test)
{
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, hibernate_test_reset_state, NULL),
			0);
	WRITE_ONCE(hibernate_restored, true);
	WRITE_ONCE(hibernate_restored_cold, 1);
	KUNIT_ASSERT_TRUE(test, pm_hibernate_is_restored());
	KUNIT_ASSERT_EQ(test, pm_hibernate_restored_cold(), 1);
}

static struct hibernate_pm_observer *
hibernate_test_register_observer(struct kunit *test, unsigned long expected_event)
{
	struct hibernate_pm_observer *obs;

	obs = kunit_kzalloc(test, sizeof(*obs), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, obs);

	obs->nb.notifier_call = hibernate_observer_notify;
	obs->nb.priority = 10;
	obs->expected_event = expected_event;
	obs->saw_restored = true;
	obs->saw_cold = 1;

	KUNIT_ASSERT_EQ(test, register_pm_notifier(&obs->nb), 0);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  hibernate_test_unregister_notifier,
						  &obs->nb),
			0);
	return obs;
}

static void hibernate_test_aborted_prepare_clears_restored(struct kunit *test)
{
	struct hibernate_pm_observer *obs;
	struct notifier_block *reject;

	hibernate_test_arm_cold_restored(test);
	obs = hibernate_test_register_observer(test, PM_POST_HIBERNATION);

	reject = kunit_kzalloc(test, sizeof(*reject), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, reject);
	reject->notifier_call = hibernate_reject_prepare;
	reject->priority = 0;

	KUNIT_ASSERT_EQ(test, register_pm_notifier(reject), 0);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  hibernate_test_unregister_notifier,
						  reject),
			0);

	KUNIT_EXPECT_EQ(test,
			pm_notifier_call_chain_robust(PM_HIBERNATION_PREPARE,
						      PM_POST_HIBERNATION),
			-EBUSY);
	KUNIT_EXPECT_EQ(test, obs->calls, 1U);
	KUNIT_EXPECT_FALSE(test, obs->saw_restored);
	KUNIT_EXPECT_EQ(test, obs->saw_cold, 0);
	KUNIT_EXPECT_FALSE(test, pm_hibernate_is_restored());
	KUNIT_EXPECT_EQ(test, pm_hibernate_restored_cold(), 0);
}

static void hibernate_test_post_hibernate_abort_clears_restored(struct kunit *test)
{
	struct hibernate_pm_observer *obs;

	hibernate_test_arm_cold_restored(test);
	obs = hibernate_test_register_observer(test, PM_POST_HIBERNATION);

	KUNIT_ASSERT_EQ(test,
			pm_notifier_call_chain_robust(PM_HIBERNATION_PREPARE,
						      PM_POST_HIBERNATION),
			0);
	pm_notifier_call_chain(PM_POST_HIBERNATION);

	KUNIT_EXPECT_EQ(test, obs->calls, 1U);
	KUNIT_EXPECT_FALSE(test, obs->saw_restored);
	KUNIT_EXPECT_EQ(test, obs->saw_cold, 0);
	KUNIT_EXPECT_FALSE(test, pm_hibernate_is_restored());
	KUNIT_EXPECT_EQ(test, pm_hibernate_restored_cold(), 0);
}

static void hibernate_test_restore_prepare_clears_restored(struct kunit *test)
{
	struct hibernate_pm_observer *obs;

	hibernate_test_arm_cold_restored(test);
	obs = hibernate_test_register_observer(test, PM_POST_RESTORE);

	KUNIT_ASSERT_EQ(test,
			pm_notifier_call_chain_robust(PM_RESTORE_PREPARE,
						      PM_POST_RESTORE),
			0);
	KUNIT_EXPECT_TRUE(test, obs->saw_loading_on_prepare);
	KUNIT_EXPECT_TRUE(test, pm_hibernate_is_loading());
	KUNIT_EXPECT_FALSE(test, pm_hibernate_is_restored());
	KUNIT_EXPECT_EQ(test, pm_hibernate_restored_cold(), 0);

	pm_notifier_call_chain(PM_POST_RESTORE);
	KUNIT_EXPECT_EQ(test, obs->calls, 1U);
	KUNIT_EXPECT_FALSE(test, obs->saw_restored);
	KUNIT_EXPECT_EQ(test, obs->saw_cold, 0);
	KUNIT_EXPECT_FALSE(test, pm_hibernate_is_loading());
}

static void hibernate_test_suspend_prepare_clears_restored(struct kunit *test)
{
	struct hibernate_pm_observer *obs;

	hibernate_test_arm_cold_restored(test);
	obs = hibernate_test_register_observer(test, PM_POST_SUSPEND);

	KUNIT_ASSERT_EQ(test,
			pm_notifier_call_chain_robust(PM_SUSPEND_PREPARE,
						      PM_POST_SUSPEND),
			0);
	pm_notifier_call_chain(PM_POST_SUSPEND);

	KUNIT_EXPECT_EQ(test, obs->calls, 1U);
	KUNIT_EXPECT_FALSE(test, obs->saw_restored);
	KUNIT_EXPECT_EQ(test, obs->saw_cold, 0);
	KUNIT_EXPECT_FALSE(test, pm_hibernate_is_restored());
	KUNIT_EXPECT_EQ(test, pm_hibernate_restored_cold(), 0);
}

static struct kunit_case hibernate_test_cases[] = {
	KUNIT_CASE(hibernate_test_aborted_prepare_clears_restored),
	KUNIT_CASE(hibernate_test_post_hibernate_abort_clears_restored),
	KUNIT_CASE(hibernate_test_restore_prepare_clears_restored),
	KUNIT_CASE(hibernate_test_suspend_prepare_clears_restored),
	{}
};

static struct kunit_suite hibernate_test_suite = {
	.name = "pm-hibernate",
	.test_cases = hibernate_test_cases,
};

kunit_test_suite(hibernate_test_suite);
