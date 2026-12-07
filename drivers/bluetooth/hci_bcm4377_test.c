// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit tests for the hci_bcm4377 ring bookkeeping. Built as part of
 * hci_bcm4377.c, so the tests reach its static helpers. They run without
 * the radio: BAR0 and the shared ring state are plain kernel memory.
 */
#include <kunit/test.h>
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
	{}
};

static struct kunit_suite bcm4377_test_suite = {
	.name = "hci_bcm4377",
	.init = bcm4377_test_init,
	.test_cases = bcm4377_test_cases,
};

kunit_test_suite(bcm4377_test_suite);
