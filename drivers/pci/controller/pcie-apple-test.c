// SPDX-License-Identifier: GPL-2.0
/*
 * KUnit tests for Apple PCIe host bridge sleep-recovery teardown and
 * quiesce ordering. Included by pcie-apple.c when CONFIG_PCIE_APPLE_KUNIT_TEST
 * is enabled.
 */

#include <kunit/platform_device.h>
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

/*
 * The disk check is registered on the hosts that set their links up again after a deep
 * sleep, and not on a tunnelled host, whose PCIe-C sleep has its own disk handling.
 */
static void apple_pcie_disk_veto_hosts_test(struct kunit *test)
{
	const struct of_device_id *id;
	const struct hw_info *t8103 = NULL, *t8103_pciec = NULL, *t8132 = NULL;
	struct apple_pcie *pcie;

	for (id = apple_pcie_of_match; id->compatible[0]; id++) {
		if (!strcmp(id->compatible, "apple,t8103-pcie"))
			t8103 = id->data;
		else if (!strcmp(id->compatible, "apple,t8103-pciec"))
			t8103_pciec = id->data;
		else if (!strcmp(id->compatible, "apple,t8132-pcie"))
			t8132 = id->data;
	}
	KUNIT_ASSERT_NOT_NULL(test, t8103);
	KUNIT_ASSERT_NOT_NULL(test, t8103_pciec);
	KUNIT_ASSERT_NOT_NULL(test, t8132);

	pcie = kunit_kzalloc(test, sizeof(*pcie), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pcie);
	/* A conventional host: set up again at the wake. */
	pcie->hw = t8103;
	KUNIT_EXPECT_TRUE(test, apple_pcie_s2r_reinit(pcie));
	KUNIT_EXPECT_TRUE(test, apple_pcie_deep_cuts_links(pcie));
	/* A tunnelled host: its PCIe-C sleep handles its disks. */
	pcie->hw = t8103_pciec;
	KUNIT_EXPECT_FALSE(test, apple_pcie_s2r_reinit(pcie));
	KUNIT_EXPECT_FALSE(test, apple_pcie_deep_cuts_links(pcie));
	/* A host with managed SIDs (the radio's two): its other ports are trained again. */
	pcie->hw = t8132;
	pcie->managed_sids = BIT(1) | BIT(2);
	KUNIT_EXPECT_FALSE(test, apple_pcie_s2r_reinit(pcie));
	KUNIT_EXPECT_TRUE(test, apple_pcie_deep_cuts_links(pcie));
}

#ifdef CONFIG_BLOCK
static void apple_pcie_disk_test_submit_bio(struct bio *bio)
{
	bio_io_error(bio);
}

static const struct block_device_operations apple_pcie_disk_test_fops = {
	.owner = THIS_MODULE,
	.submit_bio = apple_pcie_disk_test_submit_bio,
};

static void apple_pcie_disk_test_remove(void *data)
{
	struct gendisk *disk = data;

	del_gendisk(disk);
	put_disk(disk);
}

/*
 * A disk below a function counts as in use only while something has it open, and a disk
 * two levels down (a function below a port) counts once.
 */
static void apple_pcie_disk_in_use_test(struct kunit *test)
{
	struct apple_pcie_tunnel_use use = {};
	struct platform_device *fn, *host, *port;
	struct gendisk *disk;
	struct file *file;

	/* No host bridge behind the device: nothing to check */
	host = kunit_platform_device_alloc(test, "apple-pcie-disk-host", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, host);
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, host), 0);
	KUNIT_EXPECT_FALSE(test, apple_pcie_deep_loses_disk(&host->dev));

	port = kunit_platform_device_alloc(test, "apple-pcie-disk-port", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, port);
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, port), 0);
	fn = kunit_platform_device_alloc(test, "apple-pcie-disk-test", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, fn);
	fn->dev.parent = &port->dev;
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, fn), 0);

	disk = blk_alloc_disk(NULL, NUMA_NO_NODE);
	KUNIT_ASSERT_FALSE(test, IS_ERR_OR_NULL(disk));
	disk->fops = &apple_pcie_disk_test_fops;
	strscpy(disk->disk_name, "applepcietest", DISK_NAME_LEN);
	if (device_add_disk(&fn->dev, disk, NULL)) {
		put_disk(disk);
		KUNIT_FAIL_AND_ABORT(test, "no test disk");
	}
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_pcie_disk_test_remove, disk),
			0);
	apple_pcie_disks_below(&port->dev, &use);
	KUNIT_EXPECT_EQ(test, use.disks, 1);
	KUNIT_EXPECT_EQ(test, use.open, 0);

	file = bdev_file_open_by_dev(disk_devt(disk), BLK_OPEN_READ, NULL, NULL);
	KUNIT_ASSERT_FALSE(test, IS_ERR(file));
	use = (struct apple_pcie_tunnel_use){};
	apple_pcie_disks_below(&port->dev, &use);
	KUNIT_EXPECT_EQ(test, use.disks, 1);
	KUNIT_EXPECT_EQ(test, use.open, 1);

	bdev_fput(file);
	/* A kernel thread's last fput is deferred. */
	flush_delayed_fput();
	use = (struct apple_pcie_tunnel_use){};
	apple_pcie_disks_below(&port->dev, &use);
	KUNIT_EXPECT_EQ(test, use.open, 0);
}

#ifdef CONFIG_SUSPEND
static void apple_pcie_host_disk_test_bridge_release(struct device *dev)
{
}

static void apple_pcie_host_disk_test_bridge_del(void *data)
{
	struct device *dev = data;

	device_del(dev);
	put_device(dev);
}

static void apple_pcie_host_disk_test_flags(void *data)
{
	pm_suspend_global_flags = (unsigned long)data;
}

#if IS_BUILTIN(CONFIG_PCIE_APPLE)
static void apple_pcie_host_disk_test_mem_sleep(void *data)
{
	mem_sleep_current = (suspend_state_t)(unsigned long)data;
}
#endif

/*
 * The recheck as the sleep is prepared: a disk opened after the veto refuses the deep sleep
 * and asks for the suspend-to-idle retry; with nothing open it lets the sleep go on.
 */
static void apple_pcie_disk_recheck_test(struct kunit *test)
{
	struct platform_device *fn, *host, *port;
	struct pci_host_bridge *bridge;
	struct apple_pcie *pcie;
	struct gendisk *disk;
	struct file *file;

	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_pcie_host_disk_test_flags,
				(void *)(unsigned long)pm_suspend_global_flags), 0);
	pm_suspend_global_flags = 0;

	bridge = kunit_kzalloc(test, sizeof(*bridge), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, bridge);
	device_initialize(&bridge->dev);
	bridge->dev.release = apple_pcie_host_disk_test_bridge_release;
	KUNIT_ASSERT_EQ(test, dev_set_name(&bridge->dev, "apple-pcie-disk-bridge"), 0);
	KUNIT_ASSERT_EQ(test, device_add(&bridge->dev), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_pcie_host_disk_test_bridge_del,
							&bridge->dev), 0);

	host = kunit_platform_device_alloc(test, "apple-pcie-recheck-host", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, host);
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, host), 0);
	platform_set_drvdata(host, bridge);
	pcie = kunit_kzalloc(test, sizeof(*pcie), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pcie);
	pcie->dev = &host->dev;

	port = kunit_platform_device_alloc(test, "apple-pcie-recheck-port", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, port);
	port->dev.parent = &bridge->dev;
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, port), 0);
	fn = kunit_platform_device_alloc(test, "apple-pcie-recheck-fn", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, fn);
	fn->dev.parent = &port->dev;
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, fn), 0);

	disk = blk_alloc_disk(NULL, NUMA_NO_NODE);
	KUNIT_ASSERT_FALSE(test, IS_ERR_OR_NULL(disk));
	disk->fops = &apple_pcie_disk_test_fops;
	strscpy(disk->disk_name, "applepcierecheck", DISK_NAME_LEN);
	if (device_add_disk(&fn->dev, disk, NULL)) {
		put_disk(disk);
		KUNIT_FAIL_AND_ABORT(test, "no test disk");
	}
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_pcie_disk_test_remove, disk),
			0);

	/* Attached but not open: the deep sleep goes on. */
	KUNIT_EXPECT_EQ(test, apple_pcie_disk_recheck(pcie->dev), 0);
	KUNIT_EXPECT_FALSE(test, pm_suspend_fallback_s2idle());

	/* Opened after the veto: refused, with the suspend-to-idle retry asked for. */
	file = bdev_file_open_by_dev(disk_devt(disk), BLK_OPEN_READ, NULL, NULL);
	KUNIT_ASSERT_FALSE(test, IS_ERR(file));
	KUNIT_EXPECT_EQ(test, apple_pcie_disk_recheck(pcie->dev), -EBUSY);
	KUNIT_EXPECT_TRUE(test, pm_suspend_fallback_s2idle());

	/* Only PM_SUSPEND_PREPARE is answered. */
	pm_suspend_global_flags = 0;
	pcie->disk_check_nb.notifier_call = apple_pcie_disk_check_notify;
	KUNIT_EXPECT_EQ(test, apple_pcie_disk_check_notify(&pcie->disk_check_nb,
							    PM_POST_SUSPEND, NULL), NOTIFY_DONE);
	KUNIT_EXPECT_FALSE(test, pm_suspend_fallback_s2idle());

#if IS_BUILTIN(CONFIG_PCIE_APPLE)
	/*
	 * The notifier as the suspend core calls it, with deep the default sleep for the test:
	 * mem_sleep_current, restored after it, is only reachable when the driver is built in.
	 */
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_pcie_host_disk_test_mem_sleep,
				(void *)(unsigned long)mem_sleep_current), 0);
	mem_sleep_current = PM_SUSPEND_MEM;

	/* A deep sleep prepared with the disk open: the chain stops and asks for s2idle. */
	pm_suspend_global_flags = 0;
	KUNIT_EXPECT_EQ(test, apple_pcie_disk_check_notify(&pcie->disk_check_nb,
							    PM_SUSPEND_PREPARE, NULL),
			notifier_from_errno(-EBUSY));
	KUNIT_EXPECT_TRUE(test, pm_suspend_fallback_s2idle());

	/* No platform sleep ("freeze", or the s2idle retry): never refused. */
	pm_suspend_global_flags = 0;
	pm_set_suspend_no_platform();
	KUNIT_EXPECT_EQ(test, apple_pcie_disk_check_notify(&pcie->disk_check_nb,
							    PM_SUSPEND_PREPARE, NULL), NOTIFY_DONE);
	KUNIT_EXPECT_FALSE(test, pm_suspend_fallback_s2idle());

	/* s2idle the default: never refused either. */
	mem_sleep_current = PM_SUSPEND_TO_IDLE;
	pm_suspend_global_flags = 0;
	KUNIT_EXPECT_EQ(test, apple_pcie_disk_check_notify(&pcie->disk_check_nb,
							    PM_SUSPEND_PREPARE, NULL), NOTIFY_DONE);
	KUNIT_EXPECT_FALSE(test, pm_suspend_fallback_s2idle());
#endif

	bdev_fput(file);
	flush_delayed_fput();
	KUNIT_EXPECT_EQ(test, apple_pcie_disk_recheck(pcie->dev), 0);
#if !IS_BUILTIN(CONFIG_PCIE_APPLE)
	kunit_mark_skipped(test, "notifier with deep the default: needs the driver built in");
#endif
}
#endif /* CONFIG_SUSPEND */
#endif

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

static void apple_pcie_pme_turn_off_offset_test(struct kunit *test)
{
	const struct of_device_id *id;
	const struct hw_info *t8103 = NULL, *fallback = NULL, *t8152 = NULL;

	for (id = apple_pcie_of_match; id->compatible[0]; id++) {
		if (!strcmp(id->compatible, "apple,t8103-pcie"))
			t8103 = id->data;
		else if (!strcmp(id->compatible, "apple,pcie"))
			fallback = id->data;
		else if (!strcmp(id->compatible, "apple,t8152-pcie"))
			t8152 = id->data;
	}

	KUNIT_ASSERT_NOT_NULL(test, t8103);
	KUNIT_ASSERT_NOT_NULL(test, fallback);
	KUNIT_ASSERT_NOT_NULL(test, t8152);
	KUNIT_EXPECT_EQ(test, t8103->port_pme_turn_off, PORT_T8103_PME_TURN_OFF);
	KUNIT_EXPECT_EQ(test, fallback->port_pme_turn_off, PORT_T8103_PME_TURN_OFF);
	KUNIT_EXPECT_EQ(test, t8103->port_pme_turn_off, 0x0008cU);
	KUNIT_EXPECT_EQ(test, t8152->port_pme_turn_off, PORT_PME_TURN_OFF);
	KUNIT_EXPECT_EQ(test, t8152->port_pme_turn_off, 0x00088U);
}
static void apple_pcie_t8103_s2r_noirq_match_test(struct kunit *test)
{
	const struct of_device_id *id;
	const struct hw_info *t8103 = NULL, *t6000 = NULL, *fallback = NULL;
	int t8103_idx = -1, t6000_idx = -1, fallback_idx = -1, i = 0;

	for (id = apple_pcie_of_match; id->compatible[0]; id++, i++) {
		if (!strcmp(id->compatible, "apple,t8103-pcie")) {
			t8103 = id->data;
			t8103_idx = i;
		} else if (!strcmp(id->compatible, "apple,t6000-pcie")) {
			t6000 = id->data;
			t6000_idx = i;
		} else if (!strcmp(id->compatible, "apple,pcie")) {
			fallback = id->data;
			fallback_idx = i;
		}
	}

	KUNIT_ASSERT_NOT_NULL(test, t8103);
	KUNIT_ASSERT_NOT_NULL(test, fallback);
	KUNIT_ASSERT_NOT_NULL(test, t6000);
	KUNIT_EXPECT_LT(test, t8103_idx, fallback_idx);
	KUNIT_EXPECT_LT(test, t6000_idx, fallback_idx);
	KUNIT_EXPECT_PTR_EQ(test, t6000, t8103);
	KUNIT_EXPECT_TRUE(test, t8103->s2r_noirq);
	KUNIT_EXPECT_FALSE(test, fallback->s2r_noirq);
	KUNIT_EXPECT_EQ(test, t8103->phy_lane_ctl, fallback->phy_lane_ctl);
	KUNIT_EXPECT_EQ(test, t8103->port_msiaddr, fallback->port_msiaddr);
	KUNIT_EXPECT_EQ(test, t8103->port_refclk, fallback->port_refclk);
	KUNIT_EXPECT_EQ(test, t8103->port_perst, fallback->port_perst);
	KUNIT_EXPECT_EQ(test, t8103->port_pme_turn_off, fallback->port_pme_turn_off);
	KUNIT_EXPECT_EQ(test, t8103->port_rid2sid, fallback->port_rid2sid);
	KUNIT_EXPECT_EQ(test, t8103->max_rid2sid, fallback->max_rid2sid);
}

static void apple_pcie_t8112_s2r_noirq_match_test(struct kunit *test)
{
	const struct of_device_id *id;
	const struct hw_info *t8103 = NULL, *t8112 = NULL, *fallback = NULL;
	int t8112_idx = -1, fallback_idx = -1, i = 0;

	for (id = apple_pcie_of_match; id->compatible[0]; id++, i++) {
		if (!strcmp(id->compatible, "apple,t8103-pcie")) {
			t8103 = id->data;
		} else if (!strcmp(id->compatible, "apple,t8112-pcie")) {
			t8112 = id->data;
			t8112_idx = i;
		} else if (!strcmp(id->compatible, "apple,pcie")) {
			fallback = id->data;
			fallback_idx = i;
		}
	}

	KUNIT_ASSERT_NOT_NULL(test, t8103);
	KUNIT_ASSERT_NOT_NULL(test, t8112);
	KUNIT_ASSERT_NOT_NULL(test, fallback);
	KUNIT_EXPECT_LT(test, t8112_idx, fallback_idx);
	KUNIT_EXPECT_PTR_EQ(test, t8112, t8103);
	KUNIT_EXPECT_TRUE(test, t8112->s2r_noirq);
	KUNIT_EXPECT_FALSE(test, fallback->s2r_noirq);
	KUNIT_EXPECT_EQ(test, t8112->phy_lane_ctl, fallback->phy_lane_ctl);
	KUNIT_EXPECT_EQ(test, t8112->port_msiaddr, fallback->port_msiaddr);
	KUNIT_EXPECT_EQ(test, t8112->port_refclk, fallback->port_refclk);
	KUNIT_EXPECT_EQ(test, t8112->port_perst, fallback->port_perst);
	KUNIT_EXPECT_EQ(test, t8112->port_pme_turn_off, fallback->port_pme_turn_off);
	KUNIT_EXPECT_EQ(test, t8112->port_rid2sid, fallback->port_rid2sid);
	KUNIT_EXPECT_EQ(test, t8112->max_rid2sid, fallback->max_rid2sid);
}

static void apple_pcie_t8122_s2r_noirq_match_test(struct kunit *test)
{
	const struct of_device_id *id;
	const struct hw_info *t8122 = NULL, *t602x = NULL;
	int t8122_idx = -1, t602x_idx = -1, i = 0;
	struct hw_info expected;

	for (id = apple_pcie_of_match; id->compatible[0]; id++, i++) {
		if (!strcmp(id->compatible, "apple,t8122-pcie")) {
			t8122 = id->data;
			t8122_idx = i;
		} else if (!strcmp(id->compatible, "apple,t6020-pcie")) {
			t602x = id->data;
			t602x_idx = i;
		}
	}

	KUNIT_ASSERT_NOT_NULL(test, t8122);
	KUNIT_ASSERT_NOT_NULL(test, t602x);
	KUNIT_EXPECT_LT(test, t8122_idx, t602x_idx);
	KUNIT_EXPECT_TRUE(test, t8122->s2r_noirq);
	KUNIT_EXPECT_FALSE(test, t602x->s2r_noirq);

	/* Nothing else may differ from the fallback the T8122 used before. */
	expected = *t602x;
	expected.s2r_noirq = true;
	KUNIT_EXPECT_MEMEQ(test, t8122, &expected, sizeof(expected));
}

static void apple_pcie_t8103_pciec_s2idle_hold_test(struct kunit *test)
{
	const struct of_device_id *id;
	const struct hw_info *t8103_pciec = NULL;

	for (id = apple_pcie_of_match; id->compatible[0]; id++) {
		if (!strcmp(id->compatible, "apple,t8103-pciec")) {
			t8103_pciec = id->data;
			break;
		}
	}

	KUNIT_ASSERT_NOT_NULL(test, t8103_pciec);
	KUNIT_EXPECT_TRUE(test, t8103_pciec->tunneled);
	KUNIT_EXPECT_FALSE(test, t8103_pciec->tunnel_intr2axi);
	KUNIT_EXPECT_TRUE(test, t8103_pciec->s2idle_hold_domain);
}

static struct kunit_case apple_pcie_sleep_test_cases[] = {
	KUNIT_CASE(apple_pcie_disk_veto_hosts_test),
#ifdef CONFIG_BLOCK
	KUNIT_CASE(apple_pcie_disk_in_use_test),
#ifdef CONFIG_SUSPEND
	KUNIT_CASE(apple_pcie_disk_recheck_test),
#endif
#endif
	KUNIT_CASE(apple_pcie_remove_quiesces_neo_sleep_test),
	KUNIT_CASE(apple_pcie_remove_quiesces_t6050_sleep_test),
	KUNIT_CASE(apple_pcie_shutdown_quiesces_sleep_works_test),
	KUNIT_CASE(apple_pcie_radio_sleep_managed_test),
	KUNIT_CASE(apple_pcie_pme_turn_off_offset_test),
	KUNIT_CASE(apple_pcie_t8103_s2r_noirq_match_test),
	KUNIT_CASE(apple_pcie_t8112_s2r_noirq_match_test),
	KUNIT_CASE(apple_pcie_t8122_s2r_noirq_match_test),
	KUNIT_CASE(apple_pcie_t8103_pciec_s2idle_hold_test),
	{}
};

static struct kunit_suite apple_pcie_sleep_test_suite = {
	.name = "apple-pcie-sleep",
	.test_cases = apple_pcie_sleep_test_cases,
};
kunit_test_suite(apple_pcie_sleep_test_suite);
