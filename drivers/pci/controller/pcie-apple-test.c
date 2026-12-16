// SPDX-License-Identifier: GPL-2.0
/*
 * KUnit tests for Apple PCIe host bridge sleep-recovery teardown and
 * quiesce ordering. Included by pcie-apple.c when CONFIG_PCIE_APPLE_KUNIT_TEST
 * is enabled.
 */

#include <kunit/test.h>

static void apple_pcie_test_noop_work(struct work_struct *work)
{
}

static int apple_pcie_test_pm_notify(struct notifier_block *nb,
				     unsigned long action, void *data)
{
	return NOTIFY_DONE;
}

static void apple_pcie_test_unregister_pm(void *data)
{
	struct notifier_block *nb = data;

	unregister_pm_notifier(nb);
}

static void apple_pcie_remove_quiesces_neo_sleep_test(struct kunit *test)
{
	struct apple_pcie *pcie;
	struct apple_pcie_neo_cold *cold;

	pcie = kunit_kzalloc(test, sizeof(*pcie), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pcie);
	cold = kunit_kzalloc(test, sizeof(*cold), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, cold);

	pcie->neo_cold = cold;
	INIT_WORK(&pcie->neo_radio_work, apple_pcie_test_noop_work);
	INIT_WORK(&pcie->neo_recover_work, apple_pcie_test_noop_work);
	pcie->neo_pm_nb.notifier_call = apple_pcie_test_pm_notify;
	KUNIT_ASSERT_EQ(test, register_pm_notifier(&pcie->neo_pm_nb), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_pcie_test_unregister_pm,
							&pcie->neo_pm_nb), 0);

	pcie->neo_fn_state[0] = kzalloc(16, GFP_KERNEL);
	pcie->neo_fn_state[1] = kzalloc(16, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pcie->neo_fn_state[0]);
	KUNIT_ASSERT_NOT_NULL(test, pcie->neo_fn_state[1]);

	apple_pcie_quiesce_sleep(pcie, true);

	KUNIT_EXPECT_NULL(test, pcie->neo_cold);
	KUNIT_EXPECT_NULL(test, pcie->neo_pm_nb.notifier_call);
	if (IS_ENABLED(CONFIG_PM_SLEEP))
		KUNIT_EXPECT_EQ(test, unregister_pm_notifier(&pcie->neo_pm_nb), -ENOENT);
	KUNIT_EXPECT_NULL(test, pcie->neo_fn_state[0]);
	KUNIT_EXPECT_NULL(test, pcie->neo_fn_state[1]);
	KUNIT_EXPECT_FALSE(test, queue_work(system_highpri_wq, &pcie->neo_radio_work));
	KUNIT_EXPECT_FALSE(test, queue_work(system_dfl_wq, &pcie->neo_recover_work));
}

static void apple_pcie_remove_quiesces_t6050_sleep_test(struct kunit *test)
{
	struct apple_pcie *pcie;
	struct apple_pcie_port *port;

	pcie = kunit_kzalloc(test, sizeof(*pcie), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pcie);
	port = kunit_kzalloc(test, sizeof(*port), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, port);

	pcie->t6050_port = port;
	INIT_WORK(&pcie->t6050_unpark_work, apple_pcie_test_noop_work);
	pcie->t6050_pm_nb.notifier_call = apple_pcie_test_pm_notify;
	KUNIT_ASSERT_EQ(test, register_pm_notifier(&pcie->t6050_pm_nb), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_pcie_test_unregister_pm,
							&pcie->t6050_pm_nb), 0);

	apple_pcie_quiesce_sleep(pcie, true);

	KUNIT_EXPECT_NULL(test, pcie->t6050_pm_nb.notifier_call);
	if (IS_ENABLED(CONFIG_PM_SLEEP))
		KUNIT_EXPECT_EQ(test, unregister_pm_notifier(&pcie->t6050_pm_nb), -ENOENT);
	KUNIT_EXPECT_FALSE(test, queue_work(system_freezable_wq, &pcie->t6050_unpark_work));
}

static void apple_pcie_shutdown_quiesces_sleep_works_test(struct kunit *test)
{
	struct apple_pcie *pcie;
	struct apple_pcie_neo_cold *cold;
	struct apple_pcie_port *port;

	pcie = kunit_kzalloc(test, sizeof(*pcie), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pcie);
	cold = kunit_kzalloc(test, sizeof(*cold), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, cold);
	port = kunit_kzalloc(test, sizeof(*port), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, port);

	pcie->neo_cold = cold;
	pcie->t6050_port = port;
	INIT_WORK(&pcie->neo_radio_work, apple_pcie_test_noop_work);
	INIT_WORK(&pcie->neo_recover_work, apple_pcie_test_noop_work);
	INIT_WORK(&pcie->t6050_unpark_work, apple_pcie_test_noop_work);

	pcie->neo_pm_nb.notifier_call = apple_pcie_test_pm_notify;
	KUNIT_ASSERT_EQ(test, register_pm_notifier(&pcie->neo_pm_nb), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_pcie_test_unregister_pm,
							&pcie->neo_pm_nb), 0);

	pcie->t6050_pm_nb.notifier_call = apple_pcie_test_pm_notify;
	KUNIT_ASSERT_EQ(test, register_pm_notifier(&pcie->t6050_pm_nb), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_pcie_test_unregister_pm,
							&pcie->t6050_pm_nb), 0);

	apple_pcie_quiesce_sleep(pcie, false);

	KUNIT_EXPECT_FALSE(test, queue_work(system_highpri_wq, &pcie->neo_radio_work));
	KUNIT_EXPECT_FALSE(test, queue_work(system_dfl_wq, &pcie->neo_recover_work));
	KUNIT_EXPECT_FALSE(test, queue_work(system_freezable_wq, &pcie->t6050_unpark_work));
	/* Shutdown keeps PM notifier state intact until device remove. */
	KUNIT_EXPECT_PTR_EQ(test, pcie->neo_pm_nb.notifier_call, &apple_pcie_test_pm_notify);
	KUNIT_EXPECT_PTR_EQ(test, pcie->t6050_pm_nb.notifier_call, &apple_pcie_test_pm_notify);
}

static void apple_pcie_radio_sleep_managed_test(struct kunit *test)
{
	struct device *non_pci, *host;
	struct pci_host_bridge *bridge;
	struct pci_bus *root_bus, *child_bus;
	struct pci_dev *pdev;
	struct device_node *host_np;
	struct property *managed_prop;

	non_pci = kunit_kzalloc(test, sizeof(*non_pci), GFP_KERNEL);
	host = kunit_kzalloc(test, sizeof(*host), GFP_KERNEL);
	bridge = kunit_kzalloc(test, sizeof(*bridge), GFP_KERNEL);
	root_bus = kunit_kzalloc(test, sizeof(*root_bus), GFP_KERNEL);
	child_bus = kunit_kzalloc(test, sizeof(*child_bus), GFP_KERNEL);
	pdev = kunit_kzalloc(test, sizeof(*pdev), GFP_KERNEL);
	host_np = kunit_kzalloc(test, sizeof(*host_np), GFP_KERNEL);
	managed_prop = kunit_kzalloc(test, sizeof(*managed_prop), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, non_pci);
	KUNIT_ASSERT_NOT_NULL(test, host);
	KUNIT_ASSERT_NOT_NULL(test, bridge);
	KUNIT_ASSERT_NOT_NULL(test, root_bus);
	KUNIT_ASSERT_NOT_NULL(test, child_bus);
	KUNIT_ASSERT_NOT_NULL(test, pdev);
	KUNIT_ASSERT_NOT_NULL(test, host_np);
	KUNIT_ASSERT_NOT_NULL(test, managed_prop);
	managed_prop->name = "apple,managed-sids";

	KUNIT_EXPECT_FALSE(test, apple_radio_sleep_managed(NULL));
	KUNIT_EXPECT_FALSE(test, apple_radio_sleep_managed(non_pci));

	pdev->dev.bus = &pci_bus_type;
	KUNIT_EXPECT_FALSE(test, apple_radio_sleep_managed(&pdev->dev));

	pdev->bus = child_bus;
	child_bus->parent = root_bus;
	KUNIT_EXPECT_FALSE(test, apple_radio_sleep_managed(&pdev->dev));

	root_bus->bridge = &bridge->dev;
	bridge->dev.parent = host;
	KUNIT_EXPECT_FALSE(test, apple_radio_sleep_managed(&pdev->dev));

	host->of_node = host_np;
	KUNIT_EXPECT_FALSE(test, apple_radio_sleep_managed(&pdev->dev));

	host_np->properties = managed_prop;
	KUNIT_EXPECT_TRUE(test, apple_radio_sleep_managed(&pdev->dev));
	/* Outside an active sleep transaction, owned stays false while managed is true. */
	KUNIT_EXPECT_FALSE(test, apple_radio_sleep_owned(&pdev->dev));
}

static struct kunit_case apple_pcie_sleep_test_cases[] = {
	KUNIT_CASE(apple_pcie_remove_quiesces_neo_sleep_test),
	KUNIT_CASE(apple_pcie_remove_quiesces_t6050_sleep_test),
	KUNIT_CASE(apple_pcie_shutdown_quiesces_sleep_works_test),
	KUNIT_CASE(apple_pcie_radio_sleep_managed_test),
	{}
};

static struct kunit_suite apple_pcie_sleep_test_suite = {
	.name = "apple-pcie-sleep",
	.test_cases = apple_pcie_sleep_test_cases,
};
kunit_test_suite(apple_pcie_sleep_test_suite);
