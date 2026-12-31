// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit tests for hci_bcm4377 transport and recovery. Built as part of
 * hci_bcm4377.c, so the tests reach its static helpers. They run without
 * the radio: BAR0 and the shared ring state are plain kernel memory.
 */
#include <kunit/test.h>
#include <linux/delay.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/vmalloc.h>

#define BCM4377_TEST_BAR0_SIZE 0x200

struct bcm4377_test_ctx {
	struct bcm4377_data *bcm4377;
	struct pci_dev *pdev;
};

static int bcm4377_test_init(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->pdev = kunit_kzalloc(test, sizeof(*ctx->pdev), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx->pdev);
	ctx->pdev->dev.init_name = "bcm4377-kunit";
	ctx->bcm4377 = kunit_kzalloc(test, sizeof(*ctx->bcm4377), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx->bcm4377);
	ctx->bcm4377->pdev = ctx->pdev;
	ctx->bcm4377->ring_state =
		kunit_kzalloc(test, sizeof(*ctx->bcm4377->ring_state), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx->bcm4377->ring_state);
	ctx->bcm4377->bar0 = (void __iomem *)kunit_kzalloc(test, BCM4377_TEST_BAR0_SIZE,
							   GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, (void __force *)ctx->bcm4377->bar0);
	test->priv = ctx;
	return 0;
}

/*
 * The slot the host fills comes from its own producer index: whatever the
 * device leaves in the shared head, the entry lands inside the ring.
 */
static void bcm4377_enqueue_uses_host_head_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;
	struct bcm4377_transfer_ring *ring = &bcm4377->hci_h2d_ring;
	const size_t slot = sizeof(struct bcm4377_xfer_ring_entry) + 16;
	const size_t guard = slot;
	struct bcm4377_xfer_ring_entry *entry;
	u8 data[8], *buf;
	size_t i;

	ring->ring_id = BCM4377_XFER_RING_HCI_H2D;
	ring->n_entries = 4;
	ring->payload_size = 16;
	ring->sync = true;
	spin_lock_init(&ring->lock);
	buf = kunit_kzalloc(test, ring->n_entries * slot + guard, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, buf);
	ring->ring = buf;
	memset(data, 0x5a, sizeof(data));

	/* A head one past the last slot, as the device could write it. */
	bcm4377->ring_state->xfer_ring_head[ring->ring_id] = cpu_to_le16(4);
	KUNIT_ASSERT_EQ(test, bcm4377_enqueue(bcm4377, ring, data, sizeof(data), false), 0);

	for (i = 0; i < guard; i++)
		KUNIT_EXPECT_EQ(test, buf[ring->n_entries * slot + i], 0);
	entry = (void *)buf;
	KUNIT_EXPECT_EQ(test, le16_to_cpu(entry->len), sizeof(data));
	KUNIT_EXPECT_EQ(test, entry->flags, BCM4377_XFER_RING_FLAG_PAYLOAD_IN_FOOTER);
	KUNIT_EXPECT_EQ(test, ring->head, 1);
	KUNIT_EXPECT_EQ(test, le16_to_cpu(bcm4377->ring_state->xfer_ring_head[ring->ring_id]), 1);

	/* A far-off value written later does not move the next slot either. */
	bcm4377->ring_state->xfer_ring_head[ring->ring_id] = cpu_to_le16(0xffff);
	KUNIT_ASSERT_EQ(test, bcm4377_enqueue(bcm4377, ring, data, sizeof(data), false), 0);
	entry = (void *)(buf + slot);
	KUNIT_EXPECT_EQ(test, le16_to_cpu(entry->len), sizeof(data));
	KUNIT_EXPECT_EQ(test, ring->head, 2);
	for (i = 0; i < guard; i++)
		KUNIT_EXPECT_EQ(test, buf[ring->n_entries * slot + i], 0);
}

/*
 * An event whose payload sits in the completion entry's footer can be no
 * longer than that footer; a longer one is dropped and the ring moves on.
 */
static void bcm4377_footer_event_len_test(struct kunit *test)
{
	static const u32 lens[] = { 9, 0xfffffff8, 0xffffffff, 8 };
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;
	struct bcm4377_transfer_ring *ring = &bcm4377->hci_d2h_ring;
	struct bcm4377_completion_ring_entry *entry;
	struct bcm4377_completion_ring cring = {
		.ring_id = BCM4377_EVENT_RING_HCI_ACL,
		.payload_size = 8,
		.n_entries = 2,
		.transfer_rings = BIT(BCM4377_XFER_RING_HCI_D2H),
	};
	size_t i;

	ring->ring_id = BCM4377_XFER_RING_HCI_D2H;
	ring->n_entries = 8;
	ring->virtual = true;
	ring->enabled = true;
	spin_lock_init(&ring->lock);
	/* Room past the footer, so a missing check reads this, not a neighbour. */
	cring.ring = kunit_kzalloc(test, 2 * (sizeof(*entry) + cring.payload_size) + 64,
				   GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, cring.ring);
	entry = cring.ring;
	entry->ring_id = cpu_to_le16(BCM4377_XFER_RING_HCI_D2H);
	entry->flags = BCM4377_XFER_RING_FLAG_PAYLOAD_IN_FOOTER;

	/* No HCI device: an accepted frame is freed by hci_recv_frame(). */
	for (i = 0; i < ARRAY_SIZE(lens); i++) {
		entry->len = cpu_to_le32(lens[i]);
		bcm4377_handle_completion(bcm4377, &cring, 0);
		KUNIT_EXPECT_EQ(test, ring->head, i + 1);
	}
}

/*
 * BCM4388 returns separate ID and transport arrays for Read Local Supported
 * Codecs v2; verify re-interleaving against a live BCM4388 capture.
 */
static void bcm4377_fixup_codecs_v2_bcm4388_test(struct kunit *test)
{
	static const u8 raw[] = {
		HCI_EV_CMD_COMPLETE, 0x19, 0x01, 0x0d, 0x10,
		0x00, 0x07,
		0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06,
		0x02, 0x02, 0x02, 0x02, 0x02, 0x02, 0x04,
		0x01,
		0x75, 0x00, 0x10, 0x00,
		0x02,
	};
	static const u8 expected[] = {
		HCI_EV_CMD_COMPLETE, 0x19, 0x01, 0x0d, 0x10,
		0x00, 0x07,
		0x00, 0x02, 0x01, 0x02, 0x02, 0x02, 0x03, 0x02,
		0x04, 0x02, 0x05, 0x02, 0x06, 0x04,
		0x01,
		0x75, 0x00, 0x10, 0x00, 0x02,
	};
	struct sk_buff *skb;

	skb = bt_skb_alloc(sizeof(raw), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, skb);
	memcpy(skb_put(skb, sizeof(raw)), raw, sizeof(raw));

	bcm4377_fixup_codecs_v2(skb);
	KUNIT_EXPECT_EQ(test, skb->len, sizeof(expected));
	KUNIT_EXPECT_EQ(test, memcmp(skb->data, expected, sizeof(expected)), 0);
	kfree_skb(skb);
}

static void bcm4377_fixup_codecs_v2_multi_vendor_test(struct kunit *test)
{
	static const u8 raw[] = {
		HCI_EV_CMD_COMPLETE, 0x14, 0x01, 0x0d, 0x10,
		0x00, 0x02,
		0x05, 0x06,
		0x02, 0x04,
		0x02,
		0x75, 0x00, 0x10, 0x00,
		0x4c, 0x00, 0x01, 0x02,
		0x02, 0x04,
	};
	static const u8 expected[] = {
		HCI_EV_CMD_COMPLETE, 0x14, 0x01, 0x0d, 0x10,
		0x00, 0x02,
		0x05, 0x02, 0x06, 0x04,
		0x02,
		0x75, 0x00, 0x10, 0x00, 0x02,
		0x4c, 0x00, 0x01, 0x02, 0x04,
	};
	struct sk_buff *skb;

	skb = bt_skb_alloc(sizeof(raw), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, skb);
	memcpy(skb_put(skb, sizeof(raw)), raw, sizeof(raw));

	bcm4377_fixup_codecs_v2(skb);
	KUNIT_EXPECT_EQ(test, skb->len, sizeof(expected));
	KUNIT_EXPECT_EQ(test, memcmp(skb->data, expected, sizeof(expected)), 0);
	kfree_skb(skb);
}

static void bcm4377_fixup_codecs_v2_ignored_test(struct kunit *test)
{
	static const u8 err_status[] = {
		HCI_EV_CMD_COMPLETE, 0x08, 0x01, 0x0d, 0x10,
		0x12, 0x01, 0x05, 0x02, 0x00,
	};
	static const u8 other_opcode[] = {
		HCI_EV_CMD_COMPLETE, 0x08, 0x01, 0x0b, 0x10,
		0x00, 0x01, 0x05, 0x02, 0x00,
	};
	static const u8 truncated_skb[] = {
		HCI_EV_CMD_COMPLETE, 0x19, 0x01, 0x0d, 0x10,
		0x00, 0x07, 0x00, 0x01, 0x02,
	};
	static const u8 truncated_plen[] = {
		HCI_EV_CMD_COMPLETE, 0x08, 0x01, 0x0d, 0x10,
		0x00, 0x07, 0x00, 0x01, 0x02,
	};
	static const u8 empty_codecs[] = {
		HCI_EV_CMD_COMPLETE, 0x06, 0x01, 0x0d, 0x10,
		0x00, 0x00, 0x00,
	};
	static const struct {
		const u8 *data;
		size_t len;
	} cases[] = {
		{ err_status, sizeof(err_status) },
		{ other_opcode, sizeof(other_opcode) },
		{ truncated_skb, sizeof(truncated_skb) },
		{ truncated_plen, sizeof(truncated_plen) },
		{ empty_codecs, sizeof(empty_codecs) },
	};
	size_t i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		struct sk_buff *skb = bt_skb_alloc(cases[i].len, GFP_KERNEL);

		KUNIT_ASSERT_NOT_NULL(test, skb);
		memcpy(skb_put(skb, cases[i].len), cases[i].data, cases[i].len);
		bcm4377_fixup_codecs_v2(skb);
		KUNIT_EXPECT_EQ(test, skb->len, cases[i].len);
		KUNIT_EXPECT_EQ(test, memcmp(skb->data, cases[i].data, cases[i].len), 0);
		kfree_skb(skb);
	}
}

struct bcm4377_kunit_cfg {
	u32 regs[64];
	bool absent;
};

static int bcm4377_kunit_cfg_read(struct pci_bus *bus, unsigned int devfn,
				  int where, int size, u32 *val)
{
	struct bcm4377_kunit_cfg *cfg = bus->sysdata;
	u32 word;

	if (where < 0 || where + size > sizeof(cfg->regs))
		return PCIBIOS_BAD_REGISTER_NUMBER;
	if (cfg->absent) {
		*val = size == 1 ? 0xff : (size == 2 ? 0xffff : 0xffffffff);
		return PCIBIOS_SUCCESSFUL;
	}
	word = cfg->regs[where / 4];
	if (size == 1)
		*val = (word >> ((where & 3) * 8)) & 0xff;
	else if (size == 2)
		*val = (word >> ((where & 2) * 8)) & 0xffff;
	else
		*val = word;
	return PCIBIOS_SUCCESSFUL;
}

static int bcm4377_kunit_cfg_write(struct pci_bus *bus, unsigned int devfn,
				   int where, int size, u32 val)
{
	struct bcm4377_kunit_cfg *cfg = bus->sysdata;

	if (where < 0 || where + size > sizeof(cfg->regs) || size != 4)
		return PCIBIOS_BAD_REGISTER_NUMBER;
	if (cfg->absent)
		return PCIBIOS_SUCCESSFUL;
	cfg->regs[where / 4] = val;
	return PCIBIOS_SUCCESSFUL;
}

static struct pci_ops bcm4377_kunit_pci_ops = {
	.read = bcm4377_kunit_cfg_read,
	.write = bcm4377_kunit_cfg_write,
};

static void bcm4377_kunit_vfree(void *ptr)
{
	vfree(ptr);
}

static struct bcm4377_kunit_cfg *bcm4377_test_attach_pci(struct kunit *test,
							 struct bcm4377_data *bcm4377)
{
	struct bcm4377_kunit_cfg *cfg;
	struct pci_bus *bus;
	struct pci_dev *pdev = bcm4377->pdev;

	cfg = kunit_kzalloc(test, sizeof(*cfg), GFP_KERNEL);
	bus = kunit_kzalloc(test, sizeof(*bus), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, cfg);
	KUNIT_ASSERT_NOT_NULL(test, bus);

	cfg->regs[PCI_VENDOR_ID / 4] =
		PCI_VENDOR_ID_BROADCOM | ((u32)BCM4388_DEVICE_ID << 16);
	cfg->regs[PCI_COMMAND / 4] = PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER;

	bus->ops = &bcm4377_kunit_pci_ops;
	bus->sysdata = cfg;
	pdev->bus = bus;
	pdev->devfn = PCI_DEVFN(0, 1);
	pdev->vendor = PCI_VENDOR_ID_BROADCOM;
	pdev->device = BCM4388_DEVICE_ID;
	dev_set_drvdata(&pdev->dev, bcm4377);
	bcm4377->hw = &bcm4377_hw_variants[BCM4388];
	return cfg;
}

static void bcm4377_mmio_ready_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_kunit_cfg *cfg = bcm4377_test_attach_pci(test, ctx->bcm4377);

	KUNIT_EXPECT_TRUE(test, bcm4377_mmio_ready(ctx->pdev));

	cfg->absent = true;
	KUNIT_EXPECT_FALSE(test, bcm4377_mmio_ready(ctx->pdev));
	cfg->absent = false;

	cfg->regs[PCI_COMMAND / 4] = 0;
	KUNIT_EXPECT_FALSE(test, bcm4377_mmio_ready(ctx->pdev));

	cfg->regs[PCI_COMMAND / 4] = 0xffff;
	KUNIT_EXPECT_FALSE(test, bcm4377_mmio_ready(ctx->pdev));
}

static void bcm4377_resume_absent_skips_bar0_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;
	struct bcm4377_kunit_cfg *cfg = bcm4377_test_attach_pci(test, bcm4377);

	cfg->absent = true;
	bcm4377->quiesced = true;
	bcm4377->resume_powered = true;
	/* NULL BAR0 ensures any unguarded MMIO access faults the test. */
	bcm4377->bar0 = NULL;

	KUNIT_EXPECT_EQ(test, bcm4377_resume(&ctx->pdev->dev), -ENODEV);
	KUNIT_EXPECT_FALSE(test, bcm4377->quiesced);
	KUNIT_EXPECT_FALSE(test, bcm4377->resume_powered);
}

static void bcm4377_resume_mmio_disabled_skips_bar0_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;
	struct bcm4377_kunit_cfg *cfg = bcm4377_test_attach_pci(test, bcm4377);

	cfg->regs[PCI_COMMAND / 4] = 0;
	bcm4377->quiesced = true;
	bcm4377->resume_powered = true;
	bcm4377->bar0 = NULL;

	KUNIT_EXPECT_EQ(test, bcm4377_resume(&ctx->pdev->dev), -ENODEV);
	KUNIT_EXPECT_FALSE(test, bcm4377->quiesced);
	KUNIT_EXPECT_FALSE(test, bcm4377->resume_powered);
}

static void bcm4377_read_rom_ready_guards_bar2_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;
	struct bcm4377_kunit_cfg *cfg = bcm4377_test_attach_pci(test, bcm4377);
	bool ready = true;

	/* NULL BAR2 ensures any unguarded MMIO read faults the test. */
	bcm4377->bar2 = NULL;

	cfg->absent = true;
	KUNIT_EXPECT_EQ(test, bcm4377_read_rom_ready(bcm4377, "absent", &ready), -EIO);
	cfg->absent = false;

	cfg->regs[PCI_COMMAND / 4] = 0;
	KUNIT_EXPECT_EQ(test, bcm4377_read_rom_ready(bcm4377, "no-mmio", &ready), -EIO);
}

static void bcm4377_read_rom_ready_cold_rom_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;
	struct bcm4377_kunit_cfg *cfg = bcm4377_test_attach_pci(test, bcm4377);
	size_t bar2_sz = bcm4377->hw->bar2_offset + BCM4377_BAR2_RTI_STATUS + sizeof(u32);
	bool ready = false;
	void *bar2;

	bar2 = vzalloc(bar2_sz);
	KUNIT_ASSERT_NOT_NULL(test, bar2);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, bcm4377_kunit_vfree, bar2), 0);
	bcm4377->bar2 = (void __iomem *)bar2;

	KUNIT_EXPECT_EQ(test, bcm4377_read_rom_ready(bcm4377, "cold", &ready), 0);
	KUNIT_EXPECT_TRUE(test, ready);
	KUNIT_EXPECT_EQ(test, cfg->regs[BCM4377_PCIECFG_BAR0_WINDOW1 / 4],
			bcm4377->hw->bar0_window1);
}

static void bcm4377_clamp_acl_mtu_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct hci_dev *hdev;

	hdev = kunit_kzalloc(test, sizeof(*hdev), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, hdev);
	hci_set_drvdata(hdev, ctx->bcm4377);

	hdev->acl_mtu = 2586;
	hdev->le_mtu = 251;
	bcm4377_clamp_acl_mtu(hdev);
	KUNIT_EXPECT_EQ(test, hdev->acl_mtu, 2586);
	KUNIT_EXPECT_EQ(test, hdev->le_mtu, 251);

	hdev->acl_mtu = BCM4377_MAX_ACL_SIZE;
	hdev->le_mtu = BCM4377_MAX_ACL_SIZE;
	bcm4377_clamp_acl_mtu(hdev);
	KUNIT_EXPECT_EQ(test, hdev->acl_mtu, BCM4377_MAX_ACL_SIZE);
	KUNIT_EXPECT_EQ(test, hdev->le_mtu, BCM4377_MAX_ACL_SIZE);

	hdev->acl_mtu = BCM4377_MAX_ACL_SIZE + 1;
	hdev->le_mtu = 8192;
	bcm4377_clamp_acl_mtu(hdev);
	KUNIT_EXPECT_EQ(test, hdev->acl_mtu, BCM4377_MAX_ACL_SIZE);
	KUNIT_EXPECT_EQ(test, hdev->le_mtu, BCM4377_MAX_ACL_SIZE);
}

/*
 * An event arriving for a disabled transfer ring must be ignored without
 * advancing the host head, shared ring_state, or ringing the doorbell.
 */
static void bcm4377_handle_event_disabled_ring_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;
	struct bcm4377_transfer_ring *ring = &bcm4377->hci_d2h_ring;
	u8 payload[8] = { 0 };

	ring->ring_id = BCM4377_XFER_RING_HCI_D2H;
	ring->doorbell = BCM4377_DOORBELL_HCI_D2H;
	ring->n_entries = 8;
	ring->virtual = true;
	ring->enabled = false;
	spin_lock_init(&ring->lock);

	bcm4377_handle_event(bcm4377, ring, 0,
			     BCM4377_XFER_RING_FLAG_PAYLOAD_IN_FOOTER,
			     HCI_EVENT_PKT, payload, sizeof(payload),
			     sizeof(payload));

	KUNIT_EXPECT_EQ(test, ring->head, 0);
	KUNIT_EXPECT_EQ(test,
			le16_to_cpu(bcm4377->ring_state->xfer_ring_head[ring->ring_id]),
			0);
	KUNIT_EXPECT_EQ(test, ioread32(bcm4377->bar0 + BCM4377_BAR0_DOORBELL), 0U);
}

/*
 * If enqueueing the CREATE_XFER_RING control message fails, the transfer ring
 * must stay disabled with head 0 and no doorbell write.
 */
static void bcm4377_create_transfer_ring_enqueue_error_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;
	struct bcm4377_transfer_ring *ctrl = &bcm4377->control_h2d_ring;
	struct bcm4377_transfer_ring *ring = &bcm4377->hci_d2h_ring;
	int ret;

	/* Make control_h2d_ring full so bcm4377_enqueue() fails immediately. */
	ctrl->ring_id = BCM4377_XFER_RING_CONTROL;
	ctrl->payload_size = BCM4377_CONTROL_MSG_SIZE;
	ctrl->allow_wait = true;
	ctrl->n_entries = 4;
	ctrl->head = 3;
	spin_lock_init(&ctrl->lock);
	bcm4377->ring_state->xfer_ring_tail[ctrl->ring_id] = cpu_to_le16(0);

	ring->ring_id = BCM4377_XFER_RING_HCI_D2H;
	ring->doorbell = BCM4377_DOORBELL_HCI_D2H;
	ring->virtual = true;
	ring->n_entries = 16;
	spin_lock_init(&ring->lock);

	ret = bcm4377_create_transfer_ring(bcm4377, ring);

	KUNIT_EXPECT_LT(test, ret, 0);
	KUNIT_EXPECT_FALSE(test, ring->enabled);
	KUNIT_EXPECT_EQ(test, ring->head, 0);
	KUNIT_EXPECT_EQ(test,
			le16_to_cpu(bcm4377->ring_state->xfer_ring_head[ring->ring_id]),
			0);
	KUNIT_EXPECT_EQ(test, ioread32(bcm4377->bar0 + BCM4377_BAR0_DOORBELL), 0U);
}

struct bcm4377_kunit_ctrl_responder {
	struct bcm4377_data *bcm4377;
	u16 fail_create_xfer_ring_id;
	u16 destroyed_xfer_rings[8];
	size_t n_destroyed_xfer_rings;
};

static void bcm4377_kunit_stop_kthread(void *data)
{
	kthread_stop(data);
}

static int bcm4377_kunit_ctrl_responder_fn(void *data)
{
	struct bcm4377_kunit_ctrl_responder *resp = data;
	struct bcm4377_data *bcm4377 = resp->bcm4377;
	struct bcm4377_transfer_ring *ctrl = &bcm4377->control_h2d_ring;
	const size_t slot = sizeof(struct bcm4377_xfer_ring_entry) + ctrl->payload_size;
	u16 tail = 0;

	while (!kthread_should_stop()) {
		struct bcm4377_xfer_ring_entry *entry;
		const u8 *payload;
		u16 raw_msgid;
		u8 msg_type;
		bool ack = true;
		unsigned long flags;

		spin_lock_irqsave(&ctrl->lock, flags);
		if (tail == ctrl->head) {
			spin_unlock_irqrestore(&ctrl->lock, flags);
			usleep_range(500, 1000);
			continue;
		}

		entry = ctrl->ring + tail * slot;
		payload = ctrl->ring + tail * slot + sizeof(*entry);
		raw_msgid = le16_to_cpu(entry->id);
		msg_type = payload[0];

		if (msg_type == BCM4377_CONTROL_MSG_CREATE_XFER_RING) {
			const struct bcm4377_create_transfer_ring_msg *msg =
				(const void *)payload;

			if (le16_to_cpu(msg->ring_id) == resp->fail_create_xfer_ring_id)
				ack = false;
		} else if (msg_type == BCM4377_CONTROL_MSG_DESTROY_XFER_RING) {
			const struct bcm4377_destroy_transfer_ring_msg *msg =
				(const void *)payload;

			if (resp->n_destroyed_xfer_rings <
			    ARRAY_SIZE(resp->destroyed_xfer_rings))
				resp->destroyed_xfer_rings[resp->n_destroyed_xfer_rings++] =
					le16_to_cpu(msg->ring_id);
		}

		tail = (tail + 1) % ctrl->n_entries;
		bcm4377->ring_state->xfer_ring_tail[ctrl->ring_id] = cpu_to_le16(tail);
		spin_unlock_irqrestore(&ctrl->lock, flags);

		if (ack)
			bcm4377_handle_ack(bcm4377, ctrl, raw_msgid);
	}

	return 0;
}

static void bcm4377_test_init_cring(struct kunit *test,
				    struct bcm4377_completion_ring *ring,
				    enum bcm4377_completion_ring_id id)
{
	ring->ring_id = id;
	ring->n_entries = 4;
	ring->ring = kunit_kzalloc(test,
				   ring->n_entries *
					   sizeof(struct bcm4377_completion_ring_entry),
				   GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ring->ring);
}

/*
 * When creating hci_d2h_ring fails in bcm4377_hci_open_rings(), unwind must
 * destroy hci_h2d_ring (not the uncreated hci_d2h_ring) and disable it.
 */
static void bcm4377_hci_open_rings_d2h_fail_unwind_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;
	struct bcm4377_transfer_ring *ctrl = &bcm4377->control_h2d_ring;
	struct bcm4377_kunit_ctrl_responder *resp;
	struct task_struct *task;
	size_t ctrl_slot;
	int ret;

	resp = kunit_kzalloc(test, sizeof(*resp), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, resp);

	ctrl->ring_id = BCM4377_XFER_RING_CONTROL;
	ctrl->doorbell = BCM4377_DOORBELL_CONTROL;
	ctrl->payload_size = BCM4377_CONTROL_MSG_SIZE;
	ctrl->allow_wait = true;
	ctrl->n_entries = 32;
	spin_lock_init(&ctrl->lock);
	ctrl_slot = sizeof(struct bcm4377_xfer_ring_entry) + ctrl->payload_size;
	ctrl->ring = kunit_kzalloc(test, ctrl->n_entries * ctrl_slot, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctrl->ring);
	ctrl->events = kunit_kcalloc(test, ctrl->n_entries, sizeof(*ctrl->events),
				     GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctrl->events);

	bcm4377_test_init_cring(test, &bcm4377->hci_acl_ack_ring,
				BCM4377_ACK_RING_HCI_ACL);
	bcm4377_test_init_cring(test, &bcm4377->hci_acl_event_ring,
				BCM4377_EVENT_RING_HCI_ACL);
	bcm4377_test_init_cring(test, &bcm4377->sco_ack_ring,
				BCM4377_ACK_RING_SCO);
	bcm4377_test_init_cring(test, &bcm4377->sco_event_ring,
				BCM4377_EVENT_RING_SCO);

	bcm4377->hci_h2d_ring.ring_id = BCM4377_XFER_RING_HCI_H2D;
	bcm4377->hci_h2d_ring.doorbell = BCM4377_DOORBELL_HCI_H2D;
	bcm4377->hci_h2d_ring.n_entries = 16;
	spin_lock_init(&bcm4377->hci_h2d_ring.lock);

	bcm4377->hci_d2h_ring.ring_id = BCM4377_XFER_RING_HCI_D2H;
	bcm4377->hci_d2h_ring.doorbell = BCM4377_DOORBELL_HCI_D2H;
	bcm4377->hci_d2h_ring.virtual = true;
	bcm4377->hci_d2h_ring.n_entries = 16;
	spin_lock_init(&bcm4377->hci_d2h_ring.lock);

	resp->bcm4377 = bcm4377;
	resp->fail_create_xfer_ring_id = BCM4377_XFER_RING_HCI_D2H;

	task = kthread_run(bcm4377_kunit_ctrl_responder_fn, resp,
			   "bcm4377-kunit-ctrl");
	KUNIT_ASSERT_FALSE(test, IS_ERR(task));
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, bcm4377_kunit_stop_kthread,
						  task),
			0);

	ret = bcm4377_hci_open_rings(bcm4377);
	kunit_release_action(test, bcm4377_kunit_stop_kthread, task);

	KUNIT_EXPECT_EQ(test, ret, -ETIMEDOUT);
	KUNIT_ASSERT_EQ(test, resp->n_destroyed_xfer_rings, 1U);
	KUNIT_EXPECT_EQ(test, resp->destroyed_xfer_rings[0],
			BCM4377_XFER_RING_HCI_H2D);
	KUNIT_EXPECT_FALSE(test, bcm4377->hci_h2d_ring.enabled);
	KUNIT_EXPECT_FALSE(test, bcm4377->hci_d2h_ring.enabled);
	KUNIT_EXPECT_FALSE(test, bcm4377->sco_event_ring.enabled);
	KUNIT_EXPECT_FALSE(test, bcm4377->sco_ack_ring.enabled);
	KUNIT_EXPECT_FALSE(test, bcm4377->hci_acl_event_ring.enabled);
	KUNIT_EXPECT_FALSE(test, bcm4377->hci_acl_ack_ring.enabled);
}

/*
 * Hibernation restore must block the MSI handler before resume_device_irqs()
 * unmasks interrupts, because the frozen image's rings do not match the
 * controller and private BAR windows may be unprogrammed until rebind.
 */
static void bcm4377_restore_noirq_blocks_irq_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;

	if (!IS_ENABLED(CONFIG_PM_SLEEP))
		kunit_skip(test, "CONFIG_PM_SLEEP is disabled");

	bcm4377_test_attach_pci(test, bcm4377);
	/* NULL BAR2 ensures any unblocked bcm4377_irq() MMIO read faults. */
	bcm4377->bar2 = NULL;

	KUNIT_ASSERT_NOT_NULL(test, bcm4377_ops.restore_noirq);
	KUNIT_EXPECT_EQ(test, bcm4377_ops.restore_noirq(&ctx->pdev->dev), 0);
	KUNIT_ASSERT_TRUE(test, READ_ONCE(bcm4377->irq_blocked));
	KUNIT_EXPECT_EQ(test, bcm4377_irq(0, bcm4377), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, atomic_read(&bcm4377->irq_count), 0);
}

/*
 * bcm4377_restore() must keep IRQs blocked and clear stale sleep-tracking
 * state so neither a pending MSI nor a high-window radio (where rebind is
 * skipped) touches stale rings or BAR2.
 */
static void bcm4377_restore_blocks_irq_and_clears_state_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;

	bcm4377_test_attach_pci(test, bcm4377);
	bcm4377->bar2 = NULL;
	bcm4377->quiesced = true;
	bcm4377->hci_quiesced = true;
	WRITE_ONCE(bcm4377->unquiesce_pending, true);
	bcm4377->windows_reset = true;
	bcm4377->rom_ready = true;
	bcm4377->dark_held = true;
	bcm4377->resume_powered = true;
	WRITE_ONCE(bcm4377->setup_retry_blocked, true);

	KUNIT_EXPECT_EQ(test, bcm4377_restore(&ctx->pdev->dev), 0);
	KUNIT_EXPECT_TRUE(test, bcm4377->needs_reset);
	KUNIT_EXPECT_FALSE(test, bcm4377->dark_held);
	KUNIT_EXPECT_FALSE(test, bcm4377->quiesced);
	KUNIT_EXPECT_FALSE(test, bcm4377->hci_quiesced);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(bcm4377->unquiesce_pending));
	KUNIT_EXPECT_FALSE(test, bcm4377->resume_powered);
	KUNIT_EXPECT_FALSE(test, bcm4377->windows_reset);
	KUNIT_EXPECT_FALSE(test, bcm4377->rom_ready);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(bcm4377->setup_retry_blocked));
	KUNIT_ASSERT_TRUE(test, READ_ONCE(bcm4377->irq_blocked));
	KUNIT_EXPECT_EQ(test, bcm4377_irq(0, bcm4377), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, atomic_read(&bcm4377->irq_count), 0);
}

static void bcm4377_kunit_free_hdev(void *data)
{
	struct hci_dev *hdev = data;

	clear_bit(HCI_UP, &hdev->flags);
	hci_free_dev(hdev);
}

static struct hci_dev *bcm4377_test_attach_hci(struct kunit *test,
					       struct bcm4377_data *bcm4377)
{
	struct hci_dev *hdev = hci_alloc_dev();

	KUNIT_ASSERT_NOT_NULL(test, hdev);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, bcm4377_kunit_free_hdev, hdev), 0);
	hci_set_drvdata(hdev, bcm4377);
	bcm4377->hdev = hdev;
	return hdev;
}

/* An open that won req_lock has already booted firmware, with rom_ready false. */
static void bcm4377_power_lost_after_open_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;
	struct hci_dev *hdev = bcm4377_test_attach_hci(test, bcm4377);

	bcm4377->bar2 = NULL;
	bcm4377->hci_h2d_ring.enabled = true;
	bcm4377->hci_h2d_ring.head = 3;
	set_bit(HCI_UP, &hdev->flags);

	KUNIT_EXPECT_EQ(test, bcm4377_recover_power_lost(bcm4377, false), 0);
	KUNIT_EXPECT_TRUE(test, test_bit(HCI_UP, &hdev->flags));
	KUNIT_EXPECT_TRUE(test, bcm4377->hci_h2d_ring.enabled);
	KUNIT_EXPECT_EQ(test, bcm4377->hci_h2d_ring.head, 3);
	KUNIT_EXPECT_FALSE(test, bcm4377->needs_reset);
	KUNIT_EXPECT_FALSE(test, bcm4377->rom_ready);
	KUNIT_EXPECT_FALSE(test, bcm4377->power_lost_booting);

	/* Closing again before the worker runs must also leave firmware alone. */
	clear_bit(HCI_UP, &hdev->flags);
	KUNIT_EXPECT_EQ(test, bcm4377_recover_power_lost(bcm4377, false), 0);
}

struct bcm4377_kunit_recovery {
	struct bcm4377_data *bcm4377;
	struct completion started;
	struct completion done;
	int ret;
};

static int bcm4377_kunit_recovery_fn(void *data)
{
	struct bcm4377_kunit_recovery *recovery = data;

	complete(&recovery->started);
	recovery->ret = bcm4377_recover_power_lost(recovery->bcm4377, false);
	complete(&recovery->done);
	return 0;
}

static void bcm4377_power_lost_serializes_open_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;
	struct hci_dev *hdev = bcm4377_test_attach_hci(test, bcm4377);
	struct bcm4377_kunit_recovery recovery = { .bcm4377 = bcm4377 };
	struct task_struct *task;
	unsigned long started, done;

	init_completion(&recovery.started);
	init_completion(&recovery.done);
	bcm4377->bar2 = NULL;
	bcm4377->needs_reset = true;
	hci_req_sync_lock(hdev);
	task = kthread_create(bcm4377_kunit_recovery_fn, &recovery, "bcm4377-recovery");
	if (IS_ERR(task)) {
		hci_req_sync_unlock(hdev);
		KUNIT_FAIL(test, "cannot start recovery thread");
		return;
	}
	get_task_struct(task);
	wake_up_process(task);
	started = wait_for_completion_timeout(&recovery.started, HZ);
	/* Model the open finishing while the deferred worker waits for req_lock. */
	bcm4377->needs_reset = false;
	set_bit(HCI_UP, &hdev->flags);
	hci_req_sync_unlock(hdev);
	done = wait_for_completion_timeout(&recovery.done, HZ);
	kthread_stop_put(task);

	KUNIT_EXPECT_NE(test, started, 0UL);
	KUNIT_EXPECT_NE(test, done, 0UL);
	KUNIT_EXPECT_EQ(test, recovery.ret, 0);
	KUNIT_EXPECT_TRUE(test, test_bit(HCI_UP, &hdev->flags));
}

static int bcm4377_kunit_device_lock_fn(void *data)
{
	struct bcm4377_kunit_recovery *recovery = data;
	struct bcm4377_data *bcm4377 = recovery->bcm4377;

	/* The lock order used by suspend and unregister. */
	device_lock(&bcm4377->pdev->dev);
	complete(&recovery->started);
	hci_req_sync_lock(bcm4377->hdev);
	hci_req_sync_unlock(bcm4377->hdev);
	device_unlock(&bcm4377->pdev->dev);
	complete(&recovery->done);
	return 0;
}

static void bcm4377_open_reset_lock_contention_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;
	struct hci_dev *hdev = bcm4377_test_attach_hci(test, bcm4377);
	struct bcm4377_kunit_recovery recovery = { .bcm4377 = bcm4377 };
	struct task_struct *task;
	unsigned long started, done;
	int ret = 0;

	bcm4377_test_attach_pci(test, bcm4377);
	mutex_init(&ctx->pdev->dev.mutex);
	/* Advertise reset support; contention prevents any method from running. */
	ctx->pdev->reset_methods[0] = 1;
	bcm4377->needs_reset = true;
	init_completion(&recovery.started);
	init_completion(&recovery.done);
	hci_req_sync_lock(hdev);
	task = kthread_create(bcm4377_kunit_device_lock_fn, &recovery, "bcm4377-lock");
	if (IS_ERR(task)) {
		hci_req_sync_unlock(hdev);
		KUNIT_FAIL(test, "cannot start device lock thread");
		return;
	}
	get_task_struct(task);
	wake_up_process(task);
	started = wait_for_completion_timeout(&recovery.started, HZ);
	if (started)
		ret = bcm4377_hci_open(hdev);
	hci_req_sync_unlock(hdev);
	done = wait_for_completion_timeout(&recovery.done, HZ);
	kthread_stop_put(task);

	KUNIT_EXPECT_NE(test, started, 0UL);
	KUNIT_EXPECT_NE(test, done, 0UL);
	KUNIT_EXPECT_EQ(test, ret, -EAGAIN);
	KUNIT_EXPECT_TRUE(test, bcm4377->needs_reset);
	KUNIT_EXPECT_FALSE(test, bcm4377->own_reset);
}

static void bcm4377_open_reset_removing_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;
	struct hci_dev *hdev = bcm4377_test_attach_hci(test, bcm4377);
	int ret;

	bcm4377_test_attach_pci(test, bcm4377);
	bcm4377->needs_reset = true;
	WRITE_ONCE(bcm4377->removing, true);
	hci_req_sync_lock(hdev);
	ret = bcm4377_hci_open(hdev);
	hci_req_sync_unlock(hdev);

	KUNIT_EXPECT_EQ(test, ret, -ENODEV);
	KUNIT_EXPECT_TRUE(test, bcm4377->needs_reset);
	KUNIT_EXPECT_FALSE(test, bcm4377->own_reset);
}

static struct hci_dev *bcm4377_test_init_resume_recovery(struct kunit *test,
							 struct bcm4377_data *bcm4377)
{
	struct hci_dev *hdev = bcm4377_test_attach_hci(test, bcm4377);

	bcm4377_test_attach_pci(test, bcm4377);
	bcm4377->hw = &bcm4377_hw_variants[BCM4378];
	spin_lock_init(&bcm4377->resume_lock);
	INIT_WORK(&bcm4377->resume_work, bcm4377_resume_recovery_work);
	INIT_WORK(&bcm4377->power_lost_work, bcm4377_power_lost_work);
	INIT_DELAYED_WORK(&bcm4377->setup_retry_work, bcm4377_setup_retry_work);
	/* Nonzero sentinel lets bcm4377_queue_rebind() record hits without PCI rebind. */
	bcm4377->dma_window_base = 1;
	set_bit(HCI_UP, &hdev->flags);
	return hdev;
}

/*
 * After a deep sleep that takes the power-lost resume path, timeout recovery
 * must be unblocked once power_lost_work is queued, while still deferring
 * rebind until firmware boot finishes.
 */
static void bcm4377_resume_power_lost_unblocks_timeout_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;
	struct hci_dev *hdev = bcm4377_test_init_resume_recovery(test, bcm4377);
	int i;

	bcm4377->resume_epoch = 3;
	bcm4377->resume_armed = true;
	bcm4377->resume_guarded = true;

	bcm4377_resume_recovery_stop(bcm4377);
	KUNIT_EXPECT_TRUE(test, bcm4377->resume_blocked);
	KUNIT_EXPECT_FALSE(test, bcm4377->resume_armed);
	KUNIT_EXPECT_FALSE(test, bcm4377->resume_guarded);
	KUNIT_EXPECT_EQ(test, bcm4377->resume_epoch, 4ULL);

	/* Timeouts while suspended stay blocked. */
	bcm4377_hci_timeout(hdev);
	KUNIT_EXPECT_FALSE(test, test_bit(0, &bcm4377->reboot_reported));

	/* Hold req_lock so power_lost_work blocks at boot entry during the check. */
	hci_req_sync_lock(hdev);
	KUNIT_ASSERT_EQ(test, bcm4377_resume_power_lost(&ctx->pdev->dev, bcm4377), 0);
	KUNIT_EXPECT_FALSE(test, bcm4377->resume_blocked);
	KUNIT_EXPECT_FALSE(test, bcm4377->resume_guarded);
	KUNIT_EXPECT_TRUE(test, bcm4377->needs_reset);

	/* Let power_lost_work enter bcm4377_recover_power_lost() and block on req_lock. */
	for (i = 0; i < 200 && !READ_ONCE(bcm4377->power_lost_booting); i++)
		usleep_range(500, 1000);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(bcm4377->power_lost_booting));

	/* Timeout while firmware is still booting after sleep does not rebind. */
	bcm4377_hci_timeout(hdev);
	KUNIT_EXPECT_FALSE(test, test_bit(0, &bcm4377->reboot_reported));

	/* Model boot completion and drain power_lost_work cleanly. */
	bcm4377->needs_reset = false;
	hci_req_sync_unlock(hdev);
	flush_work(&bcm4377->power_lost_work);

	/* Ordinary runtime timeout recovery must work after deep sleep. */
	bcm4377_hci_timeout(hdev);
	KUNIT_EXPECT_TRUE(test, test_bit(0, &bcm4377->reboot_reported));
}

/*
 * bcm4377_resume_recovery_stop() must clear resume_guarded so a subsequent
 * sleep_finish/unblock restores ordinary timeout recovery, while sleep_finish
 * after a hot resume must not clobber active resume_armed/resume_guarded state,
 * and unblock must remain a no-op once device removal begins.
 */
static void bcm4377_resume_recovery_unblock_and_sleep_finish_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;
	struct hci_dev *hdev = bcm4377_test_init_resume_recovery(test, bcm4377);

	/* Exhausted guarded epoch entering suspend, then unwinding via sleep_finish. */
	bcm4377->resume_guarded = true;
	bcm4377->resume_armed = false;
	WRITE_ONCE(bcm4377->setup_retry_blocked, true);

	bcm4377_resume_recovery_stop(bcm4377);
	KUNIT_EXPECT_TRUE(test, bcm4377->resume_blocked);
	KUNIT_EXPECT_FALSE(test, bcm4377->resume_guarded);

	bcm4377_sleep_finish(&ctx->pdev->dev);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(bcm4377->setup_retry_blocked));
	KUNIT_EXPECT_FALSE(test, bcm4377->resume_blocked);
	KUNIT_EXPECT_FALSE(test, bcm4377->resume_guarded);

	bcm4377_hci_timeout(hdev);
	KUNIT_EXPECT_TRUE(test, test_bit(0, &bcm4377->reboot_reported));

	/* Hot resume followed by sleep_finish preserves resume_armed/resume_guarded. */
	bcm4377->resume_armed = true;
	bcm4377->resume_guarded = true;
	bcm4377_sleep_finish(&ctx->pdev->dev);
	KUNIT_EXPECT_FALSE(test, bcm4377->resume_blocked);
	KUNIT_EXPECT_TRUE(test, bcm4377->resume_armed);
	KUNIT_EXPECT_TRUE(test, bcm4377->resume_guarded);

	/* Removal keeps resume_blocked latched even if unblock is called. */
	WRITE_ONCE(bcm4377->removing, true);
	bcm4377_resume_recovery_stop(bcm4377);
	bcm4377_resume_recovery_unblock(bcm4377);
	KUNIT_EXPECT_TRUE(test, bcm4377->resume_blocked);
}

/*
 * Recreating a transfer ring after unacknowledged H2D frames must clear
 * ring->msgids (and any stale ring->events pointers) alongside bumping
 * ring->generation, so old unacked packets cannot exhaust message IDs.
 */
static void bcm4377_create_transfer_ring_resets_msgids_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;
	struct bcm4377_transfer_ring *ctrl = &bcm4377->control_h2d_ring;
	struct bcm4377_transfer_ring *ring = &bcm4377->hci_h2d_ring;
	struct bcm4377_kunit_ctrl_responder *resp;
	struct bcm4377_xfer_ring_entry *entry;
	struct completion stale_event;
	struct task_struct *task;
	size_t ctrl_slot, ring_slot;
	u8 payload[8];
	u16 expected_id;
	int ret;

	resp = kunit_kzalloc(test, sizeof(*resp), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, resp);

	ctrl->ring_id = BCM4377_XFER_RING_CONTROL;
	ctrl->doorbell = BCM4377_DOORBELL_CONTROL;
	ctrl->payload_size = BCM4377_CONTROL_MSG_SIZE;
	ctrl->allow_wait = true;
	ctrl->n_entries = 16;
	spin_lock_init(&ctrl->lock);
	ctrl_slot = sizeof(struct bcm4377_xfer_ring_entry) + ctrl->payload_size;
	ctrl->ring = kunit_kzalloc(test, ctrl->n_entries * ctrl_slot, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctrl->ring);
	ctrl->events = kunit_kcalloc(test, ctrl->n_entries, sizeof(*ctrl->events),
				     GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctrl->events);

	ring->ring_id = BCM4377_XFER_RING_HCI_H2D;
	ring->doorbell = BCM4377_DOORBELL_HCI_H2D;
	ring->payload_size = 16;
	ring->n_entries = 4;
	ring->sync = true;
	spin_lock_init(&ring->lock);
	ring_slot = sizeof(struct bcm4377_xfer_ring_entry) + ring->payload_size;
	ring->ring = kunit_kzalloc(test, ring->n_entries * ring_slot, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ring->ring);
	ring->events = kunit_kcalloc(test, ring->n_entries, sizeof(*ring->events),
				     GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ring->events);
	init_completion(&stale_event);
	memset(payload, 0xa5, sizeof(payload));

	/* Exhaust all msgids as if prior packets went unacknowledged before reset. */
	KUNIT_ASSERT_EQ(test, bcm4377_enqueue(bcm4377, ring, payload, sizeof(payload), false), 0);
	KUNIT_ASSERT_EQ(test, bcm4377_enqueue(bcm4377, ring, payload, sizeof(payload), false), 0);
	KUNIT_ASSERT_EQ(test, bcm4377_enqueue(bcm4377, ring, payload, sizeof(payload), false), 0);
	/* Advance tail without ACKs so the fourth slot has room but exhausts msgids. */
	bcm4377->ring_state->xfer_ring_tail[ring->ring_id] = cpu_to_le16(1);
	KUNIT_ASSERT_EQ(test, bcm4377_enqueue(bcm4377, ring, payload, sizeof(payload), false), 0);
	bcm4377->ring_state->xfer_ring_tail[ring->ring_id] = cpu_to_le16(2);
	KUNIT_EXPECT_EQ(test, bcm4377_enqueue(bcm4377, ring, payload, sizeof(payload), false),
			-EINVAL);
	ring->events[0] = &stale_event;

	resp->bcm4377 = bcm4377;
	resp->fail_create_xfer_ring_id = U16_MAX;
	task = kthread_run(bcm4377_kunit_ctrl_responder_fn, resp,
			   "bcm4377-kunit-msgids");
	KUNIT_ASSERT_FALSE(test, IS_ERR(task));
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, bcm4377_kunit_stop_kthread,
						  task),
			0);

	ret = bcm4377_create_transfer_ring(bcm4377, ring);
	kunit_release_action(test, bcm4377_kunit_stop_kthread, task);

	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_TRUE(test, ring->enabled);
	KUNIT_EXPECT_EQ(test, ring->generation, 1);
	KUNIT_EXPECT_TRUE(test, bitmap_empty(ring->msgids, ring->n_entries));
	KUNIT_EXPECT_NULL(test, ring->events[0]);

	/* A late ACK from the previous generation is ignored cleanly. */
	bcm4377_handle_ack(bcm4377, ring, 0);
	KUNIT_EXPECT_TRUE(test, bitmap_empty(ring->msgids, ring->n_entries));

	/* Fresh enqueue succeeds immediately with the new generation and msgid 0. */
	KUNIT_ASSERT_EQ(test, bcm4377_enqueue(bcm4377, ring, payload, sizeof(payload), false), 0);
	entry = ring->ring;
	expected_id = FIELD_PREP(BCM4377_MSGID_GENERATION, 1) |
		      FIELD_PREP(BCM4377_MSGID_ID, 0);
	KUNIT_EXPECT_EQ(test, le16_to_cpu(entry->id), expected_id);
}

struct bcm4377_kunit_close_sync {
	struct hci_dev *hdev;
	atomic_t started;
	atomic_t done;
	struct completion finished;
	int ret;
};

static int bcm4377_kunit_close_fn(void *data)
{
	struct bcm4377_kunit_close_sync *sync = data;

	atomic_set(&sync->started, 1);
	sync->ret = bcm4377_hci_close(sync->hdev);
	atomic_set(&sync->done, 1);
	complete(&sync->finished);
	return 0;
}

/*
 * When bcm4377_hci_close() runs with needs_reset set, disabling transfer rings
 * must synchronize with ring->lock so an in-flight bcm4377_handle_event() in
 * IRQ context finishes before ring->enabled turns false.
 */
static void bcm4377_hci_close_needs_reset_locks_rings_test(struct kunit *test)
{
	struct bcm4377_test_ctx *ctx = test->priv;
	struct bcm4377_data *bcm4377 = ctx->bcm4377;
	struct hci_dev *hdev = bcm4377_test_attach_hci(test, bcm4377);
	struct bcm4377_kunit_close_sync sync = {
		.hdev = hdev,
		.started = ATOMIC_INIT(0),
		.done = ATOMIC_INIT(0),
	};
	struct task_struct *task;
	unsigned long flags;
	u64 deadline;
	bool started_under_lock = false;
	bool still_enabled = true;
	bool finished_early = false;

	spin_lock_init(&bcm4377->resume_lock);
	spin_lock_init(&bcm4377->acl_d2h_ring.lock);
	spin_lock_init(&bcm4377->acl_h2d_ring.lock);
	spin_lock_init(&bcm4377->sco_d2h_ring.lock);
	spin_lock_init(&bcm4377->sco_h2d_ring.lock);
	spin_lock_init(&bcm4377->hci_d2h_ring.lock);
	spin_lock_init(&bcm4377->hci_h2d_ring.lock);

	bcm4377->acl_d2h_ring.enabled = true;
	bcm4377->acl_h2d_ring.enabled = true;
	bcm4377->sco_d2h_ring.enabled = true;
	bcm4377->sco_h2d_ring.enabled = true;
	bcm4377->hci_d2h_ring.enabled = true;
	bcm4377->hci_h2d_ring.enabled = true;
	bcm4377->sco_event_ring.enabled = true;
	bcm4377->sco_ack_ring.enabled = true;
	bcm4377->hci_acl_event_ring.enabled = true;
	bcm4377->hci_acl_ack_ring.enabled = true;
	bcm4377->needs_reset = true;

	if (num_online_cpus() >= 2) {
		init_completion(&sync.finished);
		task = kthread_create(bcm4377_kunit_close_fn, &sync,
				      "bcm4377-close-lock");
		KUNIT_ASSERT_FALSE(test, IS_ERR(task));
		get_task_struct(task);

		spin_lock_irqsave(&bcm4377->hci_d2h_ring.lock, flags);
		wake_up_process(task);
		deadline = ktime_get_mono_fast_ns() + 200 * NSEC_PER_MSEC;
		while (!atomic_read(&sync.started) &&
		       ktime_get_mono_fast_ns() < deadline)
			cpu_relax();
		started_under_lock = atomic_read(&sync.started);
		if (started_under_lock) {
			deadline = ktime_get_mono_fast_ns() + 2 * NSEC_PER_MSEC;
			while (ktime_get_mono_fast_ns() < deadline)
				cpu_relax();
		}
		still_enabled = READ_ONCE(bcm4377->hci_d2h_ring.enabled);
		finished_early = atomic_read(&sync.done);
		spin_unlock_irqrestore(&bcm4377->hci_d2h_ring.lock, flags);

		KUNIT_EXPECT_NE(test,
				wait_for_completion_timeout(&sync.finished, HZ),
				0UL);
		kthread_stop_put(task);
		KUNIT_EXPECT_TRUE(test, started_under_lock);
		KUNIT_EXPECT_TRUE(test, still_enabled);
		KUNIT_EXPECT_FALSE(test, finished_early);
		KUNIT_EXPECT_EQ(test, sync.ret, 0);
	} else {
		KUNIT_EXPECT_EQ(test, bcm4377_hci_close(hdev), 0);
	}

	KUNIT_EXPECT_FALSE(test, bcm4377->acl_d2h_ring.enabled);
	KUNIT_EXPECT_FALSE(test, bcm4377->acl_h2d_ring.enabled);
	KUNIT_EXPECT_FALSE(test, bcm4377->sco_d2h_ring.enabled);
	KUNIT_EXPECT_FALSE(test, bcm4377->sco_h2d_ring.enabled);
	KUNIT_EXPECT_FALSE(test, bcm4377->hci_d2h_ring.enabled);
	KUNIT_EXPECT_FALSE(test, bcm4377->hci_h2d_ring.enabled);
	KUNIT_EXPECT_FALSE(test, bcm4377->sco_event_ring.enabled);
	KUNIT_EXPECT_FALSE(test, bcm4377->sco_ack_ring.enabled);
	KUNIT_EXPECT_FALSE(test, bcm4377->hci_acl_event_ring.enabled);
	KUNIT_EXPECT_FALSE(test, bcm4377->hci_acl_ack_ring.enabled);
}

/* A device that is gone must fail the probe, which takes only a negative value as failure. */
static void bcm4377_init_cfg_absent_device_test(struct kunit *test)
{
	static const struct bcm4377_hw hw = { .has_bar0_core2_window2 = true };
	struct bcm4377_test_ctx *ctx = test->priv;

	ctx->bcm4377->hw = &hw;
	ctx->pdev->error_state = pci_channel_io_perm_failure;
	KUNIT_EXPECT_EQ(test, bcm4377_init_cfg(ctx->bcm4377), -ENODEV);
}

static struct kunit_case bcm4377_test_cases[] = {
	KUNIT_CASE(bcm4377_enqueue_uses_host_head_test),
	KUNIT_CASE(bcm4377_footer_event_len_test),
	KUNIT_CASE(bcm4377_fixup_codecs_v2_bcm4388_test),
	KUNIT_CASE(bcm4377_fixup_codecs_v2_multi_vendor_test),
	KUNIT_CASE(bcm4377_fixup_codecs_v2_ignored_test),
	KUNIT_CASE(bcm4377_mmio_ready_test),
	KUNIT_CASE(bcm4377_resume_absent_skips_bar0_test),
	KUNIT_CASE(bcm4377_resume_mmio_disabled_skips_bar0_test),
	KUNIT_CASE(bcm4377_read_rom_ready_guards_bar2_test),
	KUNIT_CASE(bcm4377_read_rom_ready_cold_rom_test),
	KUNIT_CASE(bcm4377_clamp_acl_mtu_test),
	KUNIT_CASE(bcm4377_handle_event_disabled_ring_test),
	KUNIT_CASE(bcm4377_create_transfer_ring_enqueue_error_test),
	KUNIT_CASE(bcm4377_hci_open_rings_d2h_fail_unwind_test),
	KUNIT_CASE(bcm4377_restore_noirq_blocks_irq_test),
	KUNIT_CASE(bcm4377_restore_blocks_irq_and_clears_state_test),
	KUNIT_CASE(bcm4377_power_lost_after_open_test),
	KUNIT_CASE(bcm4377_power_lost_serializes_open_test),
	KUNIT_CASE(bcm4377_open_reset_lock_contention_test),
	KUNIT_CASE(bcm4377_open_reset_removing_test),
	KUNIT_CASE(bcm4377_resume_power_lost_unblocks_timeout_test),
	KUNIT_CASE(bcm4377_resume_recovery_unblock_and_sleep_finish_test),
	KUNIT_CASE(bcm4377_create_transfer_ring_resets_msgids_test),
	KUNIT_CASE(bcm4377_hci_close_needs_reset_locks_rings_test),
	KUNIT_CASE(bcm4377_init_cfg_absent_device_test),
	{}
};

static struct kunit_suite bcm4377_test_suite = {
	.name = "hci_bcm4377",
	.init = bcm4377_test_init,
	.test_cases = bcm4377_test_cases,
};

kunit_test_suite(bcm4377_test_suite);
