// SPDX-License-Identifier: GPL-2.0-only
#include <kunit/test.h>
#include <linux/etherdevice.h>
#include <linux/pci.h>
#include <net/sch_generic.h>

#include "mt7932.h"

static const u8 mt_tx_held_test_mac[ETH_ALEN] = { 0x02, 1, 2, 3, 4, 5 };

static void mt_tx_held_test_free_netdev(void *data)
{
	free_netdev(data);
}

/*
 * The device's last reference frees it. With CONFIG_DEBUG_KOBJECT_RELEASE
 * that happens after the test, so the memory must not be KUnit-managed.
 */
static void mt_tx_held_test_release(struct device *dev)
{
	kfree(to_pci_dev(dev));
}

static void mt_tx_held_test_put_device(void *data)
{
	put_device(data);
}

/* A connected station with a full-size TX0 ring and host memory for it. */
static struct mt7932 *mt_tx_held_test_init(struct kunit *test)
{
	struct mt7932 *m;
	u8 *bar;

	m = kunit_kzalloc(test, sizeof(*m), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, m);
	/* TX_FREE logs through &m->pdev->dev, also with dynamic debug enabled. */
	m->pdev = kzalloc(sizeof(*m->pdev), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, m->pdev);
	device_initialize(&m->pdev->dev);
	m->pdev->dev.release = mt_tx_held_test_release;
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, mt_tx_held_test_put_device,
						  &m->pdev->dev),
			0);
	KUNIT_ASSERT_EQ(test, dev_set_name(&m->pdev->dev, "mt7932-tx-held-test"), 0);
	m->netdev = alloc_etherdev(sizeof(m));
	KUNIT_ASSERT_NOT_NULL(test, m->netdev);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, mt_tx_held_test_free_netdev,
						  m->netdev),
			0);
	*(struct mt7932 **)netdev_priv(m->netdev) = m;
	/* Waking an unregistered netdev schedules its qdisc. */
	rcu_assign_pointer(netdev_get_tx_queue(m->netdev, 0)->qdisc, &noop_qdisc);
	eth_hw_addr_set(m->netdev, mt_tx_held_test_mac);
	spin_lock_init(&m->data_lock);
	spin_lock_init(&m->response_lock);

	bar = kunit_kzalloc(test, 64, GFP_KERNEL);
	m->tx[0].desc = kunit_kcalloc(test, ARRAY_SIZE(m->data_live),
				      sizeof(*m->tx[0].desc), GFP_KERNEL);
	/* Only the first MT7932_TX_HELD_MAX + 1 slots are ever used. */
	m->data_payloads = kunit_kzalloc(test, (MT7932_TX_HELD_MAX + 1) * 4096,
					 GFP_KERNEL);
	m->data_headers = kunit_kzalloc(test, (MT7932_TX_HELD_MAX + 1) * 64,
					GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, bar);
	KUNIT_ASSERT_NOT_NULL(test, m->tx[0].desc);
	KUNIT_ASSERT_NOT_NULL(test, m->data_payloads);
	KUNIT_ASSERT_NOT_NULL(test, m->data_headers);
	m->bar = (__force void __iomem *)bar;
	m->tx[0].count = ARRAY_SIZE(m->data_live);
	m->data_ready = true;
	m->rf_ready = true;
	m->connected = true;
	m->peer_valid = true;
	m->peer_wtbl = 1;
	return m;
}

static struct sk_buff *mt_tx_held_test_frame(struct kunit *test)
{
	struct sk_buff *skb;
	u8 *hdr;

	skb = alloc_skb(ETH_HLEN + 64, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, skb);
	hdr = skb_put_zero(skb, ETH_HLEN + 64);
	memcpy(hdr, "\x02\x0a\x0b\x0c\x0d\x0e", ETH_ALEN);
	memcpy(hdr + ETH_ALEN, mt_tx_held_test_mac, ETH_ALEN);
	put_unaligned_be16(ETH_P_IP, hdr + 12);
	return skb;
}

/* A version 0 TX_FREE report returning one token. */
static void mt_tx_held_test_free(struct mt7932 *m, u16 token)
{
	u8 packet[10] = {};

	put_unaligned_le16(sizeof(packet), packet);
	put_unaligned_le16(1, packet + 2);
	put_unaligned_le16(token, packet + 8);
	mt_data_complete(m, packet, sizeof(packet));
}

/*
 * Sending raises data_held, the frame that reaches the cap stops the queue,
 * TX_FREE lowers it and wakes the queue, and a repeated token is ignored.
 */
static void mt_tx_held_cap_test(struct kunit *test)
{
	struct mt7932 *m = mt_tx_held_test_init(test);
	struct sk_buff *skb;
	unsigned int i;

	for (i = 0; i < MT7932_TX_HELD_MAX; i++) {
		KUNIT_ASSERT_FALSE(test, netif_queue_stopped(m->netdev));
		KUNIT_ASSERT_EQ(test, mt_net_xmit(mt_tx_held_test_frame(test), m->netdev),
				NETDEV_TX_OK);
		KUNIT_ASSERT_EQ(test, m->data_held, i + 1);
	}
	KUNIT_EXPECT_EQ(test, m->tx[0].queued, MT7932_TX_HELD_MAX);
	KUNIT_EXPECT_TRUE(test, netif_queue_stopped(m->netdev));

	/* The ring has room, but the firmware already holds the cap. */
	skb = mt_tx_held_test_frame(test);
	KUNIT_EXPECT_EQ(test, mt_net_xmit(skb, m->netdev), NETDEV_TX_BUSY);
	kfree_skb(skb);
	KUNIT_EXPECT_EQ(test, m->data_held, MT7932_TX_HELD_MAX);
	KUNIT_EXPECT_EQ(test, m->tx[0].queued, MT7932_TX_HELD_MAX);

	mt_tx_held_test_free(m, 0);
	KUNIT_EXPECT_EQ(test, m->data_held, MT7932_TX_HELD_MAX - 1);
	KUNIT_EXPECT_FALSE(test, netif_queue_stopped(m->netdev));

	/* A token that was already returned does not lower the count again. */
	mt_tx_held_test_free(m, 0);
	KUNIT_EXPECT_EQ(test, m->data_held, MT7932_TX_HELD_MAX - 1);
	/* Neither does a token that was never handed to the firmware. */
	mt_tx_held_test_free(m, MT7932_TX_HELD_MAX + 1);
	KUNIT_EXPECT_EQ(test, m->data_held, MT7932_TX_HELD_MAX - 1);

	/* The freed credit admits exactly one more frame. */
	KUNIT_EXPECT_EQ(test, mt_net_xmit(mt_tx_held_test_frame(test), m->netdev),
			NETDEV_TX_OK);
	KUNIT_EXPECT_EQ(test, m->data_held, MT7932_TX_HELD_MAX);
	KUNIT_EXPECT_TRUE(test, netif_queue_stopped(m->netdev));
}

static struct kunit_case mt_tx_held_test_cases[] = {
	KUNIT_CASE(mt_tx_held_cap_test),
	{}
};

static struct kunit_suite mt_tx_held_test_suite = {
	.name = "mt7932-tx-held",
	.test_cases = mt_tx_held_test_cases,
};

kunit_test_suite(mt_tx_held_test_suite);
