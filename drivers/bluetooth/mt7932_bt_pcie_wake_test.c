// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for how mt7932_bt_pcie classifies received events while the
 * system suspends with wakeup armed. Built as part of mt7932_bt_pcie.c,
 * so the tests reach its static helpers.
 */
#include <kunit/test.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/kthread.h>

static void bt7932_wake_event_bredr_test(struct kunit *test)
{
	/* Connection Request: bdaddr, class of device, link type. */
	static const u8 request[] = { HCI_EV_CONN_REQUEST, 10,
				      1, 2, 3, 4, 5, 6, 0x40, 0x25, 0x00, 0x01 };
	static const u8 complete[] = { HCI_EV_CONN_COMPLETE, 11, 0x00, 0x01, 0x00,
				       1, 2, 3, 4, 5, 6, 0x01, 0x00 };
	static const u8 sync[] = { HCI_EV_SYNC_CONN_COMPLETE, 1, 0x00 };

	KUNIT_EXPECT_EQ(test, bt7932_wake_event(request, sizeof(request)), BT7932_WAKE_REMOTE);
	KUNIT_EXPECT_EQ(test, bt7932_wake_event(complete, sizeof(complete)), BT7932_WAKE_REMOTE);
	KUNIT_EXPECT_EQ(test, bt7932_wake_event(sync, sizeof(sync)), BT7932_WAKE_REMOTE);
}

static void bt7932_wake_event_le_test(struct kunit *test)
{
	static const u8 adv[] = { HCI_EV_LE_META, 2, HCI_EV_LE_ADVERTISING_REPORT, 1 };
	static const u8 direct[] = { HCI_EV_LE_META, 1, HCI_EV_LE_DIRECT_ADV_REPORT };
	static const u8 ext[] = { HCI_EV_LE_META, 1, HCI_EV_LE_EXT_ADV_REPORT };
	/* LE Connection Complete and Read Remote Features Complete. */
	static const u8 conn[] = { HCI_EV_LE_META, 1, HCI_EV_LE_CONN_COMPLETE };
	static const u8 features[] = { HCI_EV_LE_META, 1, 0x04 };
	static const u8 no_subevent[] = { HCI_EV_LE_META, 0 };

	KUNIT_EXPECT_EQ(test, bt7932_wake_event(adv, sizeof(adv)), BT7932_WAKE_ADVERTISING);
	KUNIT_EXPECT_EQ(test, bt7932_wake_event(direct, sizeof(direct)), BT7932_WAKE_ADVERTISING);
	KUNIT_EXPECT_EQ(test, bt7932_wake_event(ext, sizeof(ext)), BT7932_WAKE_ADVERTISING);
	KUNIT_EXPECT_EQ(test, bt7932_wake_event(conn, sizeof(conn)), BT7932_WAKE_NONE);
	KUNIT_EXPECT_EQ(test, bt7932_wake_event(features, sizeof(features)), BT7932_WAKE_NONE);
	KUNIT_EXPECT_EQ(test, bt7932_wake_event(no_subevent, sizeof(no_subevent)),
			BT7932_WAKE_NONE);
}

/* The replies to the commands that set up suspend must never end it. */
static void bt7932_wake_event_replies_test(struct kunit *test)
{
	/* Command Complete for LE Set Scan Enable, Command Status. */
	static const u8 cc[] = { HCI_EV_CMD_COMPLETE, 4, 0x01, 0x0c, 0x20, 0x00 };
	static const u8 cs[] = { HCI_EV_CMD_STATUS, 4, 0x00, 0x01, 0x0d, 0x20 };
	static const u8 disconn[] = { HCI_EV_DISCONN_COMPLETE, 4, 0x00, 0x01, 0x00, 0x15 };
	/* Vendor events, including the MediaTek vendor channel reply. */
	static const u8 vendor[] = { HCI_EV_VENDOR, 1, 0x00 };
	static const u8 mtk[] = { 0xe4, 5, 0x02, 0x01, 0x01, 0x00, 0x00 };

	KUNIT_EXPECT_EQ(test, bt7932_wake_event(cc, sizeof(cc)), BT7932_WAKE_NONE);
	KUNIT_EXPECT_EQ(test, bt7932_wake_event(cs, sizeof(cs)), BT7932_WAKE_NONE);
	KUNIT_EXPECT_EQ(test, bt7932_wake_event(disconn, sizeof(disconn)), BT7932_WAKE_NONE);
	KUNIT_EXPECT_EQ(test, bt7932_wake_event(vendor, sizeof(vendor)), BT7932_WAKE_NONE);
	KUNIT_EXPECT_EQ(test, bt7932_wake_event(mtk, sizeof(mtk)), BT7932_WAKE_NONE);
}

/* A Hardware Error ends the sleep so that recovery runs awake. */
static void bt7932_wake_event_error_test(struct kunit *test)
{
	static const u8 error[] = { HCI_EV_HARDWARE_ERROR, 1, 0x00 };

	KUNIT_EXPECT_EQ(test, bt7932_wake_event(error, sizeof(error)), BT7932_WAKE_ERROR);
}

/* The wake log names the event and the remote address it carries. */
static void bt7932_wake_name_bredr_test(struct kunit *test)
{
	static const u8 request[] = { HCI_EV_CONN_REQUEST, 10,
				      1, 2, 3, 4, 5, 6, 0x40, 0x25, 0x00, 0x01 };
	static const u8 complete[] = { HCI_EV_CONN_COMPLETE, 11, 0x00, 0x01, 0x00,
				       1, 2, 3, 4, 5, 6, 0x01, 0x00 };
	static const u8 sync_short[] = { HCI_EV_SYNC_CONN_COMPLETE, 1, 0x00 };
	static const u8 error[] = { HCI_EV_HARDWARE_ERROR, 1, 0x00 };
	const u8 *addr;

	KUNIT_EXPECT_STREQ(test, bt7932_wake_name(request, sizeof(request), &addr),
			   "connection request");
	KUNIT_EXPECT_PTR_EQ(test, addr, &request[2]);
	KUNIT_EXPECT_STREQ(test, bt7932_wake_name(complete, sizeof(complete), &addr),
			   "connection complete");
	KUNIT_EXPECT_PTR_EQ(test, addr, &complete[5]);
	bt7932_wake_name(sync_short, sizeof(sync_short), &addr);
	KUNIT_EXPECT_NULL(test, addr);
	KUNIT_EXPECT_STREQ(test, bt7932_wake_name(error, sizeof(error), &addr), "hardware error");
	KUNIT_EXPECT_NULL(test, addr);
}

static void bt7932_wake_name_le_test(struct kunit *test)
{
	/* Subevent, one report, event type, address type, address, data length, RSSI. */
	static const u8 adv[] = { HCI_EV_LE_META, 12, HCI_EV_LE_ADVERTISING_REPORT, 1,
				  0x00, 0x01, 1, 2, 3, 4, 5, 6, 0x00, 0xc0 };
	/* The extended report's event type takes two bytes. */
	static const u8 ext[] = { HCI_EV_LE_META, 11, HCI_EV_LE_EXT_ADV_REPORT, 1,
				  0x13, 0x00, 0x01, 1, 2, 3, 4, 5, 6 };
	static const u8 adv_short[] = { HCI_EV_LE_META, 2, HCI_EV_LE_ADVERTISING_REPORT, 1 };
	const u8 *addr;

	KUNIT_EXPECT_STREQ(test, bt7932_wake_name(adv, sizeof(adv), &addr),
			   "LE advertising report");
	KUNIT_EXPECT_PTR_EQ(test, addr, &adv[6]);
	KUNIT_EXPECT_STREQ(test, bt7932_wake_name(ext, sizeof(ext), &addr),
			   "LE extended advertising report");
	KUNIT_EXPECT_PTR_EQ(test, addr, &ext[7]);
	bt7932_wake_name(adv_short, sizeof(adv_short), &addr);
	KUNIT_EXPECT_NULL(test, addr);
}

struct bt7932_open_test_ctx {
	struct bt7932 bt;
	struct hci_dev *hdev;
	struct completion started;
	struct completion done;
	int ret;
};

static void bt7932_test_free_hdev(void *data)
{
	hci_free_dev(data);
}

static int bt7932_open_test_fn(void *data)
{
	struct bt7932_open_test_ctx *ctx = data;

	complete(&ctx->started);
	ctx->ret = bt7932_open(ctx->hdev);
	complete(&ctx->done);
	return 0;
}

static void bt7932_open_wait_sleeper(struct bt7932 *bt)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(500);

	while (!wq_has_sleeper(&bt->wake_wait) && time_before(jiffies, deadline))
		usleep_range(2000, 5000);
}

static void bt7932_open_unblocks_on_fault_test(struct kunit *test)
{
	struct bt7932_open_test_ctx *ctx;
	struct task_struct *task;
	bool unblocked;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);

	ctx->hdev = hci_alloc_dev();
	KUNIT_ASSERT_NOT_NULL(test, ctx->hdev);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, bt7932_test_free_hdev,
						  ctx->hdev),
			0);
	hci_set_drvdata(ctx->hdev, &ctx->bt);

	mutex_init(&ctx->bt.lock);
	init_waitqueue_head(&ctx->bt.wake_wait);
	skb_queue_head_init(&ctx->bt.tx_queue);
	ctx->bt.hdev = ctx->hdev;
	ctx->bt.ipc_ready = true;
	ctx->bt.pm_state = BT7932_RUNNING;

	/* Terminal fault must unblock bt7932_open() while tx_blocked stays set. */
	init_completion(&ctx->started);
	init_completion(&ctx->done);
	WRITE_ONCE(ctx->bt.tx_blocked, true);
	task = kthread_run(bt7932_open_test_fn, ctx, "bt7932-open-fault");
	KUNIT_ASSERT_FALSE(test, IS_ERR(task));
	KUNIT_ASSERT_TRUE(test,
			  wait_for_completion_timeout(&ctx->started,
						      msecs_to_jiffies(500)));
	bt7932_open_wait_sleeper(&ctx->bt);

	WRITE_ONCE(ctx->bt.fault, true);
	wake_up_all(&ctx->bt.wake_wait);
	unblocked = wait_for_completion_timeout(&ctx->done,
						msecs_to_jiffies(500)) != 0;
	if (!unblocked) {
		WRITE_ONCE(ctx->bt.tx_blocked, false);
		wake_up_all(&ctx->bt.wake_wait);
		wait_for_completion(&ctx->done);
	}
	KUNIT_EXPECT_TRUE(test, unblocked);
	KUNIT_EXPECT_EQ(test, ctx->ret, -EHOSTDOWN);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(ctx->bt.opened));

	/* Stopping during teardown must also unblock bt7932_open(). */
	reinit_completion(&ctx->started);
	reinit_completion(&ctx->done);
	WRITE_ONCE(ctx->bt.fault, false);
	WRITE_ONCE(ctx->bt.tx_blocked, true);
	task = kthread_run(bt7932_open_test_fn, ctx, "bt7932-open-stop");
	KUNIT_ASSERT_FALSE(test, IS_ERR(task));
	KUNIT_ASSERT_TRUE(test,
			  wait_for_completion_timeout(&ctx->started,
						      msecs_to_jiffies(500)));
	bt7932_open_wait_sleeper(&ctx->bt);

	WRITE_ONCE(ctx->bt.stopping, true);
	wake_up_all(&ctx->bt.wake_wait);
	unblocked = wait_for_completion_timeout(&ctx->done,
						msecs_to_jiffies(500)) != 0;
	if (!unblocked) {
		WRITE_ONCE(ctx->bt.tx_blocked, false);
		wake_up_all(&ctx->bt.wake_wait);
		wait_for_completion(&ctx->done);
	}
	KUNIT_EXPECT_TRUE(test, unblocked);
	KUNIT_EXPECT_EQ(test, ctx->ret, -EHOSTDOWN);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(ctx->bt.opened));
}

struct bt7932_resume_test_ctx {
	struct bt7932 bt;
	struct pci_dev pdev;
	struct pci_bus bus;
	u8 arena[256];
	struct fwnode_handle *fwnode;
	struct irq_domain *domain;
	unsigned int irq;
	bool irq_requested;
	int wake_depth;
	unsigned int wake_disable_calls;
	unsigned int irq_enable_calls;
	unsigned int irq_disable_calls;
};

static int bt7932_test_pci_read(struct pci_bus *bus, unsigned int devfn,
				int where, int size, u32 *val)
{
	*val = ~0U;
	return PCIBIOS_DEVICE_NOT_FOUND;
}

static int bt7932_test_pci_write(struct pci_bus *bus, unsigned int devfn,
				 int where, int size, u32 val)
{
	return PCIBIOS_DEVICE_NOT_FOUND;
}

static struct pci_ops bt7932_test_pci_ops = {
	.read = bt7932_test_pci_read,
	.write = bt7932_test_pci_write,
};

static void bt7932_test_irq_noop(struct irq_data *data)
{
}

static void bt7932_test_irq_enable(struct irq_data *data)
{
	struct bt7932_resume_test_ctx *ctx = irq_data_get_irq_chip_data(data);

	ctx->irq_enable_calls++;
}

static void bt7932_test_irq_disable(struct irq_data *data)
{
	struct bt7932_resume_test_ctx *ctx = irq_data_get_irq_chip_data(data);

	ctx->irq_disable_calls++;
}

static int bt7932_test_irq_set_wake(struct irq_data *data, unsigned int on)
{
	struct bt7932_resume_test_ctx *ctx = irq_data_get_irq_chip_data(data);

	if (on) {
		ctx->wake_depth++;
	} else {
		ctx->wake_depth--;
		ctx->wake_disable_calls++;
	}
	return 0;
}

static struct irq_chip bt7932_test_irq_chip = {
	.name = "bt7932-kunit",
	.irq_mask = bt7932_test_irq_noop,
	.irq_unmask = bt7932_test_irq_noop,
	.irq_enable = bt7932_test_irq_enable,
	.irq_disable = bt7932_test_irq_disable,
	.irq_set_wake = bt7932_test_irq_set_wake,
};

static int bt7932_test_irq_map(struct irq_domain *d, unsigned int virq,
			       irq_hw_number_t hw)
{
	irq_set_chip_and_handler(virq, &bt7932_test_irq_chip, handle_simple_irq);
	irq_set_chip_data(virq, d->host_data);
	return 0;
}

static const struct irq_domain_ops bt7932_test_irq_domain_ops = {
	.map = bt7932_test_irq_map,
};

static irqreturn_t bt7932_test_irq_handler(int irq, void *data)
{
	return IRQ_NONE;
}

static void bt7932_resume_test_cleanup(void *data)
{
	struct bt7932_resume_test_ctx *ctx = data;

	while (ctx->wake_depth > 0)
		disable_irq_wake(ctx->irq);
	if (ctx->irq_requested)
		free_irq(ctx->irq, ctx);
	if (ctx->irq)
		irq_dispose_mapping(ctx->irq);
	if (ctx->domain)
		irq_domain_remove(ctx->domain);
	if (ctx->fwnode)
		irq_domain_free_fwnode(ctx->fwnode);
}

static atomic_t bt7932_test_recover_calls;

static void bt7932_test_radio_recover_stub(void)
{
	atomic_inc(&bt7932_test_recover_calls);
}

static void bt7932_resume_absent_disarms_wakeup_test(struct kunit *test)
{
	struct bt7932_resume_test_ctx *ctx;
	int ret;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  bt7932_resume_test_cleanup,
						  ctx),
			0);

	ctx->fwnode = irq_domain_alloc_named_fwnode("bt7932-kunit");
	KUNIT_ASSERT_NOT_NULL(test, ctx->fwnode);
	ctx->domain = irq_domain_create_simple(ctx->fwnode, 1, 0,
					       &bt7932_test_irq_domain_ops,
					       ctx);
	KUNIT_ASSERT_NOT_NULL(test, ctx->domain);
	ctx->irq = irq_create_mapping(ctx->domain, 0);
	KUNIT_ASSERT_NE(test, ctx->irq, 0U);
	KUNIT_ASSERT_EQ(test,
			request_irq(ctx->irq, bt7932_test_irq_handler, 0,
				    "bt7932-kunit", ctx),
			0);
	ctx->irq_requested = true;

	/* Mirror armed wakeup after bt7932_resume_noirq() held the IRQ. */
	KUNIT_ASSERT_EQ(test, enable_irq_wake(ctx->irq), 0);
	disable_irq(ctx->irq);
	ctx->irq_enable_calls = 0;

	ctx->bus.ops = &bt7932_test_pci_ops;
	ctx->pdev.bus = &ctx->bus;
	ctx->pdev.dev.init_name = "bt7932-kunit";
	ctx->pdev.error_state = pci_channel_io_perm_failure;
	ctx->pdev.saved_config_space[0] = 0x12345678;
	ctx->pdev.state_saved = false;
	pci_set_drvdata(&ctx->pdev, &ctx->bt);

	mutex_init(&ctx->bt.lock);
	init_waitqueue_head(&ctx->bt.wake_wait);
	ctx->bt.pdev = &ctx->pdev;
	ctx->bt.arena = ctx->arena;
	ctx->bt.irq = ctx->irq;
	ctx->bt.irq_requested = true;
	ctx->bt.wake_tracking = true;
	ctx->bt.wake_armed = true;
	ctx->bt.tx_blocked = true;
	ctx->bt.irq_held = true;
	ctx->bt.pci_saved = true;

	atomic_set(&bt7932_test_recover_calls, 0);
	kunit_activate_static_stub(test, bt7932_radio_recover,
				   bt7932_test_radio_recover_stub);

	ret = bt7932_resume(&ctx->pdev.dev);
	KUNIT_EXPECT_EQ(test, ret, -ENODEV);
	KUNIT_EXPECT_EQ(test, atomic_read(&bt7932_test_recover_calls), 1);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(ctx->bt.fault));
	KUNIT_EXPECT_FALSE(test, ctx->bt.wake_tracking);
	KUNIT_EXPECT_FALSE(test, ctx->bt.wake_armed);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(ctx->bt.tx_blocked));
	KUNIT_EXPECT_FALSE(test, ctx->bt.irq_held);
	KUNIT_EXPECT_FALSE(test, ctx->bt.pci_saved);
	KUNIT_EXPECT_EQ(test, ctx->wake_depth, 0);
	KUNIT_EXPECT_EQ(test, ctx->wake_disable_calls, 1U);
	/* Absent device must not be passed to pci_save_state(). */
	KUNIT_EXPECT_FALSE(test, ctx->pdev.state_saved);
	KUNIT_EXPECT_EQ(test, ctx->pdev.saved_config_space[0], 0x12345678U);
	/* IRQ must remain disabled at depth 1 (fault), never briefly enabled. */
	KUNIT_EXPECT_EQ(test, ctx->irq_enable_calls, 0U);
	if (ctx->irq_enable_calls == 0) {
		enable_irq(ctx->irq);
		KUNIT_EXPECT_EQ(test, ctx->irq_enable_calls, 1U);
	}
}

static struct kunit_case bt7932_wake_test_cases[] = {
	KUNIT_CASE(bt7932_wake_event_bredr_test),
	KUNIT_CASE(bt7932_wake_event_le_test),
	KUNIT_CASE(bt7932_wake_event_replies_test),
	KUNIT_CASE(bt7932_wake_event_error_test),
	KUNIT_CASE(bt7932_wake_name_bredr_test),
	KUNIT_CASE(bt7932_wake_name_le_test),
	KUNIT_CASE(bt7932_open_unblocks_on_fault_test),
	KUNIT_CASE(bt7932_resume_absent_disarms_wakeup_test),
	{}
};

static struct kunit_suite bt7932_wake_test_suite = {
	.name = "mt7932-bt-wake",
	.test_cases = bt7932_wake_test_cases,
};

kunit_test_suite(bt7932_wake_test_suite);
