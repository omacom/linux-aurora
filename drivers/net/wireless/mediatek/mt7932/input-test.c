// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the validation of firmware input: RX descriptors and
 * command replies. The firmware and the device are treated as untrusted.
 */
#include <kunit/test.h>

#include "mt7932.h"

#define RX_HEADER 24
#define RX_ETHERNET 14
#define RX_PAYLOAD 40
#define RX_SIZE (RX_HEADER + RX_ETHERNET + RX_PAYLOAD)

/* A translated (Ethernet) unicast data frame on channel 36 for WTBL 5. */
static void rx_build(u8 *packet, u32 extra_w1)
{
	memset(packet, 0, RX_SIZE);
	put_unaligned_le32(RX_SIZE | (2U << 27), packet);
	put_unaligned_le32(5 | extra_w1, packet + 4);
	put_unaligned_le32(BIT(13), packet + 8);
	put_unaligned_le32((36U << 8) | (1U << 16), packet + 12);
	memset(packet + RX_HEADER, 0xa5, RX_ETHERNET + RX_PAYLOAD);
	put_unaligned_be16(ETH_P_IP, packet + RX_HEADER + 12);
}

static u32 rx_cipher(unsigned int mode)
{
	return mode << MT7932_RXD1_SEC_MODE_SHIFT;
}

static void mt7932_rx_decrypted_test(struct kunit *test)
{
	struct mt7932_rx_frame frame;
	u8 packet[RX_SIZE];

	rx_build(packet, rx_cipher(4));
	KUNIT_ASSERT_EQ(test, mt7932_rx_frame(packet, sizeof(packet), &frame), 0);
	KUNIT_EXPECT_TRUE(test, frame.translated);
	KUNIT_EXPECT_EQ(test, frame.sec_mode, 4);
	KUNIT_EXPECT_EQ(test, frame.wtbl, 5);
	KUNIT_EXPECT_EQ(test, frame.length, (size_t)(RX_ETHERNET + RX_PAYLOAD));
	KUNIT_EXPECT_TRUE(test, mt7932_rx_protection_ok(&frame, false));
	KUNIT_EXPECT_TRUE(test, mt7932_rx_protection_ok(&frame, true));
}

/* A plaintext frame on a protected connection is never delivered. */
static void mt7932_rx_plaintext_test(struct kunit *test)
{
	struct mt7932_rx_frame frame;
	u8 packet[RX_SIZE];

	rx_build(packet, 0);
	KUNIT_ASSERT_EQ(test, mt7932_rx_frame(packet, sizeof(packet), &frame), 0);
	KUNIT_EXPECT_EQ(test, frame.sec_mode, 0);
	KUNIT_EXPECT_FALSE(test, mt7932_rx_protection_ok(&frame, false));
	/* An open connection has nothing to decrypt. */
	KUNIT_EXPECT_TRUE(test, mt7932_rx_protection_ok(&frame, true));
}

/* Decrypted with the wrong cipher or key length: refused on WPA2. */
static void mt7932_rx_mismatch_test(struct kunit *test)
{
	struct mt7932_rx_frame frame;
	u8 packet[RX_SIZE];

	rx_build(packet, rx_cipher(4) | MT7932_RXD1_CIPHER_LEN_MISMATCH);
	KUNIT_ASSERT_EQ(test, mt7932_rx_frame(packet, sizeof(packet), &frame), 0);
	KUNIT_EXPECT_TRUE(test, frame.cipher_mismatch);
	KUNIT_EXPECT_FALSE(test, mt7932_rx_protection_ok(&frame, false));
	/* A translated frame with a cipher mismatch is rejected by the parser. */
	rx_build(packet, rx_cipher(4) | MT7932_RXD1_CIPHER_MISMATCH);
	KUNIT_EXPECT_EQ(test, mt7932_rx_frame(packet, sizeof(packet), &frame), -EBADMSG);
}

/* ICV, TKIP MIC and FCS errors are rejected before any field is used. */
static void mt7932_rx_integrity_test(struct kunit *test)
{
	struct mt7932_rx_frame frame;
	u8 packet[RX_SIZE];
	unsigned int bit;

	for (bit = 25; bit <= 27; bit++) {
		rx_build(packet, rx_cipher(4) | BIT(bit));
		KUNIT_EXPECT_EQ(test, mt7932_rx_frame(packet, sizeof(packet), &frame),
				-EBADMSG);
	}
}

/* Short buffers and length fields beyond the buffer never parse. */
static void mt7932_rx_short_test(struct kunit *test)
{
	struct mt7932_rx_frame frame;
	u8 packet[RX_SIZE], *copy;
	size_t cut;

	rx_build(packet, rx_cipher(4));
	for (cut = 0; cut < RX_HEADER + RX_ETHERNET; cut++) {
		/* An exact-size copy lets KASAN catch any read past the end. */
		copy = kmemdup(packet, cut, GFP_KERNEL);
		KUNIT_ASSERT_TRUE(test, copy || !cut);
		if (cut >= 4)
			put_unaligned_le32(cut | (2U << 27), copy);
		KUNIT_EXPECT_LT_MSG(test, mt7932_rx_frame(copy, cut, &frame), 0,
				    "length %zu", cut);
		kfree(copy);
	}
	/* The descriptor claims more than the DMA buffer holds. */
	copy = kmemdup(packet, RX_SIZE - 1, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, copy);
	KUNIT_EXPECT_EQ(test, mt7932_rx_frame(copy, RX_SIZE - 1, &frame), -EMSGSIZE);
	kfree(copy);
	/* Optional groups (3 and 5) that do not fit. */
	rx_build(packet, rx_cipher(4) | BIT(13) | BIT(15));
	put_unaligned_le32((RX_HEADER + 20) | (2U << 27), packet);
	KUNIT_EXPECT_EQ(test, mt7932_rx_frame(packet, RX_HEADER + 20, &frame), -EMSGSIZE);
}

static void event_build(u8 *packet, u8 eid, u8 seq, u8 option)
{
	memset(packet, 0, 64);
	put_unaligned_le32(64 | (7U << 27), packet);
	put_unaligned_le16(40, packet + 24);
	packet[28] = eid;
	packet[29] = seq;
	packet[30] = option;
}

/* Only the event that answers a command completes it. */
static void mt7932_event_reply_test(struct kunit *test)
{
	struct mt7932_event event;
	u8 packet[64];
	int eid = mt7932_reply_eid(0xed, true);

	event_build(packet, 0xed, 9, 0);
	KUNIT_ASSERT_EQ(test, mt7932_event_parse(packet, sizeof(packet), &event), 0);
	KUNIT_EXPECT_TRUE(test, mt7932_event_matches(&event, 9, eid));
	/* Another sequence, the no-reply option bit, or nothing waiting. */
	KUNIT_EXPECT_FALSE(test, mt7932_event_matches(&event, 10, eid));
	event.option = 4;
	KUNIT_EXPECT_FALSE(test, mt7932_event_matches(&event, 9, eid));
	event.option = 0;
	KUNIT_EXPECT_FALSE(test, mt7932_event_matches(&event, 0, eid));
	/* An unrelated event that happens to carry the waiting sequence. */
	event_build(packet, 0x99, 9, 0);
	KUNIT_ASSERT_EQ(test, mt7932_event_parse(packet, sizeof(packet), &event), 0);
	KUNIT_EXPECT_FALSE(test, mt7932_event_matches(&event, 9, eid));
	KUNIT_EXPECT_FALSE(test, mt7932_event_matches(&event, 9, mt7932_reply_eid(0x8a, true)));
	KUNIT_EXPECT_FALSE(test, mt7932_event_matches(&event, 9, mt7932_reply_eid(0x03, false)));
	/* The ROM's patch semaphore answers with its own event only. */
	KUNIT_EXPECT_FALSE(test, mt7932_event_matches(&event, 9, mt7932_reply_eid(0x10, false)));
	event_build(packet, 0x04, 9, 0);
	KUNIT_ASSERT_EQ(test, mt7932_event_parse(packet, sizeof(packet), &event), 0);
	KUNIT_EXPECT_TRUE(test, mt7932_event_matches(&event, 9, mt7932_reply_eid(0x10, false)));
	event_build(packet, 0x01, 9, 0);
	KUNIT_ASSERT_EQ(test, mt7932_event_parse(packet, sizeof(packet), &event), 0);
	KUNIT_EXPECT_FALSE(test, mt7932_event_matches(&event, 9, mt7932_reply_eid(0x10, false)));
}

static void mt7932_event_reply_eid_test(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, mt7932_reply_eid(0xed, false), 0xed);
	KUNIT_EXPECT_EQ(test, mt7932_reply_eid(0xed, true), 0xed);
	KUNIT_EXPECT_EQ(test, mt7932_reply_eid(0x8a, true), 0xec);
	KUNIT_EXPECT_EQ(test, mt7932_reply_eid(0xbf, true), 0xbf);
	KUNIT_EXPECT_EQ(test, mt7932_reply_eid(0x03, false), 0x02);
	KUNIT_EXPECT_EQ(test, mt7932_reply_eid(0x01, false), 0x01);
	KUNIT_EXPECT_EQ(test, mt7932_reply_eid(0x05, false), 0x01);
	KUNIT_EXPECT_EQ(test, mt7932_reply_eid(0x10, false), 0x04);
	KUNIT_EXPECT_EQ(test, mt7932_reply_eid(0x50, false), -1);
}

static struct mt7932_rx_frame rx_qos_frame(void)
{
	return (struct mt7932_rx_frame) {
		.translated = true,
		.group4 = true,
		.unicast = true,
		.frame_control = IEEE80211_FTYPE_DATA | IEEE80211_STYPE_QOS_DATA,
		.sequence_control = 0x1230,
		.qos_control = 3,
		.sec_mode = 4,
	};
}

static void mt7932_rx_reject_preserves_sequence_test(struct kunit *test)
{
	struct mt7932_duplicate cache[17] = {}, before[17];
	struct mt7932_rx_frame frame = rx_qos_frame();

	KUNIT_ASSERT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_ACCEPT);
	memcpy(before, cache, sizeof(cache));
	frame.sequence_control += 0x10;
	frame.sec_mode = 0;
	KUNIT_EXPECT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_UNPROTECTED);
	KUNIT_EXPECT_MEMEQ(test, cache, before, sizeof(cache));
	frame.sec_mode = 4;
	frame.cipher_mismatch = true;
	KUNIT_EXPECT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_UNPROTECTED);
	KUNIT_EXPECT_MEMEQ(test, cache, before, sizeof(cache));
}

static void mt7932_rx_decrypted_retry_test(struct kunit *test)
{
	struct mt7932_duplicate cache[17] = {};
	struct mt7932_rx_frame frame = rx_qos_frame();

	frame.sec_mode = 0;
	KUNIT_ASSERT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_UNPROTECTED);
	frame.sec_mode = 4;
	frame.frame_control |= IEEE80211_FCTL_RETRY;
	KUNIT_EXPECT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_ACCEPT);
	KUNIT_EXPECT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_DUPLICATE);
}

static void mt7932_rx_retry_amsdu_test(struct kunit *test)
{
	struct mt7932_duplicate cache[17] = {};
	struct mt7932_rx_frame frame = rx_qos_frame();

	/* The rejected first copy must not suppress the decrypted aggregate. */
	frame.amsdu = 3;
	frame.sec_mode = 0;
	KUNIT_ASSERT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_UNPROTECTED);
	frame.sec_mode = 4;
	frame.frame_control |= IEEE80211_FCTL_RETRY;
	KUNIT_EXPECT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_ACCEPT);
	frame.amsdu = 2;
	KUNIT_EXPECT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_ACCEPT);
	frame.amsdu = 1;
	KUNIT_EXPECT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_ACCEPT);
	/* A second retry of the completed aggregate is still suppressed. */
	frame.amsdu = 3;
	KUNIT_EXPECT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_DUPLICATE);
	frame.amsdu = 2;
	KUNIT_EXPECT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_DUPLICATE);
	frame.amsdu = 1;
	KUNIT_EXPECT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_DUPLICATE);
}

static void mt7932_rx_sequence_domains_test(struct kunit *test)
{
	struct mt7932_duplicate cache[17] = {};
	struct mt7932_rx_frame frame = rx_qos_frame();

	KUNIT_ASSERT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_ACCEPT);
	/* Same sequence without Retry is a new frame, including after wrap. */
	KUNIT_EXPECT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_ACCEPT);
	frame.frame_control |= IEEE80211_FCTL_RETRY;
	frame.qos_control = 4;
	KUNIT_EXPECT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_ACCEPT);
	frame.qos_control = 3;
	KUNIT_EXPECT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_DUPLICATE);
	frame.sequence_control = 0xfff0;
	KUNIT_EXPECT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_ACCEPT);
	frame.sequence_control = 0;
	KUNIT_EXPECT_EQ(test, mt7932_rx_filter(cache, &frame, false), MT7932_RX_ACCEPT);
}

static void mt7932_rx_open_duplicate_test(struct kunit *test)
{
	struct mt7932_duplicate cache[17] = {};
	struct mt7932_rx_frame frame = rx_qos_frame();

	frame.sec_mode = 0;
	KUNIT_EXPECT_EQ(test, mt7932_rx_filter(cache, &frame, true), MT7932_RX_ACCEPT);
	frame.frame_control |= IEEE80211_FCTL_RETRY;
	KUNIT_EXPECT_EQ(test, mt7932_rx_filter(cache, &frame, true), MT7932_RX_DUPLICATE);
}

/* Only a complete channel switch element announces that the AP is leaving. */
static void mt7932_rx_switch_announced_test(struct kunit *test)
{
	static const struct {
		u8 ies[8];
		size_t length;
		bool announced;
	} cases[] = {
		{ {}, 0, false },
		{ { WLAN_EID_SSID, 0 }, 2, false },
		{ { WLAN_EID_CHANNEL_SWITCH, 3, 1, 100, 5 }, 5, true },
		{ { WLAN_EID_CHANNEL_SWITCH, 2, 1, 100 }, 4, false },
		{ { WLAN_EID_EXT_CHANSWITCH_ANN, 4, 1, 121, 100, 5 }, 6, true },
		{ { WLAN_EID_EXT_CHANSWITCH_ANN, 3, 1, 121, 100 }, 5, false },
		{ { WLAN_EID_SSID, 0, WLAN_EID_CHANNEL_SWITCH, 3, 0, 36, 1 }, 7, true },
	};
	u8 beacon[36 + 8] = {};
	struct mt7932_rx_frame frame = {
		.data = beacon,
		.frame_control = IEEE80211_STYPE_BEACON,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		memcpy(beacon + 36, cases[i].ies, cases[i].length);
		frame.length = 36 + cases[i].length;
		KUNIT_ASSERT_TRUE_MSG(test, mt7932_rx_beacon(&frame), "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, mt7932_rx_switch_announced(&frame),
				    cases[i].announced, "case %u", i);
	}
}

struct mt_idle_rx_test {
	struct mt7932 m;
	struct ieee80211_supported_band band;
	struct ieee80211_channel channel;
	struct pci_dev pdev;
	unsigned int wakes;
};

static void mt_idle_rx_wake(struct mt7932 *m)
{
	struct mt_idle_rx_test *ctx = container_of(m, struct mt_idle_rx_test, m);

	ctx->wakes++;
}

static void mt_idle_rx_free(void *data)
{
	struct mt7932 *m = data;

	free_netdev(m->netdev);
	wiphy_free(m->wiphy);
}

static void mt7932_idle_rx_test(struct kunit *test)
{
	static const struct cfg80211_ops ops = {};
	const u8 mac[ETH_ALEN] = { 2, 3, 4, 5, 6, 7 };
	u8 packet[RX_HEADER + 16 + ETH_HLEN + MT7932_MAGIC_LEN] = {};
	u8 *eth = packet + RX_HEADER + 16;
	struct mt7932_event loss = { .packet = packet, .length = 53 };
	struct mt_idle_rx_test *ctx;
	struct mt7932 *m;
	unsigned long flags;
	int i;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	m = &ctx->m;
	m->pdev = &ctx->pdev;
	m->wiphy = wiphy_new(&ops, 0);
	KUNIT_ASSERT_NOT_NULL(test, m->wiphy);
	m->netdev = alloc_etherdev(sizeof(m));
	if (!m->netdev) {
		wiphy_free(m->wiphy);
		KUNIT_FAIL(test, "alloc_etherdev failed");
		return;
	}
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, mt_idle_rx_free, m), 0);
	ctx->channel.center_freq = 5180;
	ctx->channel.band = NL80211_BAND_5GHZ;
	ctx->band.channels = &ctx->channel;
	ctx->band.n_channels = 1;
	m->wiphy->bands[NL80211_BAND_5GHZ] = &ctx->band;
	spin_lock_init(&m->response_lock);
	spin_lock_init(&m->data_lock);
	init_completion(&m->disconnect_done);
	m->data_ready = true;
	m->rf_ready = true;
	m->connected = true;
	m->peer_valid = true;
	m->peer_wtbl = 5;
	m->tx[0].count = 512;
	m->idle.requested = true;
	m->idle.filtering = true;
	m->idle.match_enabled = true;
	m->idle_test_wake = mt_idle_rx_wake;
	memcpy(m->mac, mac, ETH_ALEN);
	netif_stop_queue(m->netdev);
	mt_data_clean(m);
	KUNIT_EXPECT_TRUE(test, netif_queue_stopped(m->netdev));
	m->bss_active = true;
	packet[37] = 1;
	packet[38] = 3;
	spin_lock_irqsave(&m->response_lock, flags);
	mt_bss_presence(m, &loss);
	spin_unlock_irqrestore(&m->response_lock, flags);
	KUNIT_EXPECT_TRUE(test, netif_queue_stopped(m->netdev));

	/* Translated QoS retry with group 4. Only the final subframe matches. */
	put_unaligned_le32(sizeof(packet) | (2U << 27), packet);
	put_unaligned_le32(5 | BIT(14) | rx_cipher(4), packet + 4);
	put_unaligned_le32(BIT(13) | 2, packet + 8);
	put_unaligned_le32((36U << 8) | BIT(16), packet + 12);
	put_unaligned_le16(0x0888, packet + RX_HEADER);
	put_unaligned_be16(MT7932_ETH_P_WOL, eth + 12);
	memset(eth + ETH_HLEN, 0xff, ETH_ALEN);
	for (i = 1; i <= 16; i++)
		memcpy(eth + ETH_HLEN + i * ETH_ALEN, mac, ETH_ALEN);
	mt_packet_receive(m, packet, sizeof(packet));
	put_unaligned_le32(BIT(13), packet + 8);
	put_unaligned_le32(6 | BIT(14) | rx_cipher(4), packet + 4);
	mt_packet_receive(m, packet, sizeof(packet));
	put_unaligned_le32(5 | BIT(14), packet + 4);
	mt_packet_receive(m, packet, sizeof(packet));
	put_unaligned_le32(5 | BIT(14) | rx_cipher(4) | MT7932_RXD1_CIPHER_LEN_MISMATCH,
			   packet + 4);
	mt_packet_receive(m, packet, sizeof(packet));
	KUNIT_EXPECT_EQ(test, m->rx_wrong_peer, 1);
	KUNIT_EXPECT_EQ(test, m->rx_unprotected, 2);
	KUNIT_EXPECT_EQ(test, m->idle.rx_validated, 0);
	KUNIT_EXPECT_EQ(test, ctx->wakes, 0);

	put_unaligned_le32(5 | BIT(14) | rx_cipher(4), packet + 4);
	eth[ETH_HLEN] = 0;
	packet[16] = 3;
	mt_packet_receive(m, packet, sizeof(packet));
	packet[16] = 2;
	mt_packet_receive(m, packet, sizeof(packet));
	KUNIT_EXPECT_EQ(test, ctx->wakes, 0);
	eth[ETH_HLEN] = 0xff;
	packet[16] = 1;
	mt_packet_receive(m, packet, sizeof(packet));
	mt_packet_receive(m, packet, sizeof(packet));
	KUNIT_EXPECT_EQ(test, m->rx_duplicate, 1);
	KUNIT_EXPECT_EQ(test, m->idle.rx_validated, 3);
	KUNIT_EXPECT_EQ(test, m->station_rx_packets, 3);
	KUNIT_EXPECT_EQ(test, m->rx_ethernet, 0);
	KUNIT_EXPECT_EQ(test, ctx->wakes, 1);
	KUNIT_EXPECT_EQ(test, m->idle.pm_wakeup_calls, 1);

	/* A fresh sequence still passes RX, without a second wake. */
	put_unaligned_le16(16, packet + RX_HEADER + 8);
	mt_packet_receive(m, packet, sizeof(packet));
	KUNIT_EXPECT_EQ(test, m->idle.rx_validated, 4);
	KUNIT_EXPECT_EQ(test, ctx->wakes, 1);
	put_unaligned_le32(0x44, packet + 40);
	spin_lock_irqsave(&m->response_lock, flags);
	mt_link_event(m, &loss);
	spin_unlock_irqrestore(&m->response_lock, flags);
	KUNIT_EXPECT_FALSE(test, m->idle.match_enabled);
	KUNIT_EXPECT_TRUE(test, m->idle_disconnect);
	KUNIT_EXPECT_TRUE(test, mt7932_s2idle_report(&m->idle));
	KUNIT_EXPECT_FALSE(test, mt7932_s2idle_report(&m->idle));
}

struct mt_6g_rx_test {
	struct mt7932 m;
	struct ieee80211_supported_band band;
	struct ieee80211_channel channel;
	struct pci_dev pdev;
	atomic_t disconnects;
	atomic_t powers;
};

static void mt_6g_rx_disconnect_work(struct work_struct *work)
{
	struct mt7932 *m = container_of(work, struct mt7932, disconnect_work);
	struct mt_6g_rx_test *ctx = container_of(m, struct mt_6g_rx_test, m);

	atomic_inc(&ctx->disconnects);
}

static void mt_6g_rx_power_work(struct work_struct *work)
{
	struct mt7932 *m = container_of(work, struct mt7932, power_work);
	struct mt_6g_rx_test *ctx = container_of(m, struct mt_6g_rx_test, m);

	atomic_inc(&ctx->powers);
}

static void mt_6g_rx_free(void *data)
{
	struct mt7932 *m = data;

	cancel_work_sync(&m->disconnect_work);
	cancel_work_sync(&m->power_work);
	free_netdev(m->netdev);
	wiphy_free(m->wiphy);
}

static size_t rx_build_6g_beacon(u8 *packet, size_t size, const u8 bssid[ETH_ALEN],
				 const u8 *ies, size_t ies_len)
{
	static const u8 tim_ie[] = { WLAN_EID_TIM, 4, 0, 1, 0, 0 };
	size_t hdr_len = RX_HEADER + 8; /* base RXD + group 3 (rxv + rcpi) */
	size_t frame_len = 36 + sizeof(tim_ie) + ies_len;
	size_t total = hdr_len + frame_len;
	u8 *frame = packet + hdr_len;

	if (total > size)
		return 0;
	memset(packet, 0, total);
	put_unaligned_le32(total | (2U << 27), packet);
	put_unaligned_le32(BIT(13), packet + 4); /* group 3 */
	put_unaligned_le32(182U << 8, packet + 12); /* 6 GHz channel 5 */
	put_unaligned_le32(120, packet + RX_HEADER + 4); /* RCPI -> -50 dBm */
	put_unaligned_le16(IEEE80211_FTYPE_MGMT | IEEE80211_STYPE_BEACON, frame);
	memcpy(frame + 16, bssid, ETH_ALEN);
	put_unaligned_le16(100, frame + 32); /* beacon interval */
	memcpy(frame + 36, tim_ie, sizeof(tim_ie));
	memcpy(frame + 36 + sizeof(tim_ie), ies, ies_len);
	return total;
}

/*
 * A 6 GHz home-AP beacon whose operating parameters changed ends the
 * connection cleanly: disconnect tracking resets for the new teardown,
 * and CQM/TIM power-save work do not run on the disconnecting link.
 */
static void mt7932_rx_6g_ap_change_disconnect_test(struct kunit *test)
{
	static const struct cfg80211_ops ops = {};
	static const u8 bssid[ETH_ALEN] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
	/* HE operation + default-client PSD TPE at -1 dBm/MHz (channel 5 LPI). */
	static const u8 lpi_ies[] = {
		255, 12, 36, 0, 0, 2, 0, 0, 0, 5, 2, 7, 0, 6, 195, 2, 24, 254,
	};
	u8 changed_ies[sizeof(lpi_ies)];
	u8 packet[128];
	struct mt_6g_rx_test *ctx;
	struct mt7932 *m;
	size_t len;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	m = &ctx->m;
	m->pdev = &ctx->pdev;
	m->wiphy = wiphy_new(&ops, 0);
	KUNIT_ASSERT_NOT_NULL(test, m->wiphy);
	m->netdev = alloc_etherdev(sizeof(m));
	if (!m->netdev) {
		wiphy_free(m->wiphy);
		KUNIT_FAIL(test, "alloc_etherdev failed");
		return;
	}
	INIT_WORK(&m->disconnect_work, mt_6g_rx_disconnect_work);
	INIT_WORK(&m->power_work, mt_6g_rx_power_work);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, mt_6g_rx_free, m), 0);

	ctx->channel.center_freq = 5975;
	ctx->channel.band = NL80211_BAND_6GHZ;
	ctx->channel.hw_value = 5;
	ctx->band.channels = &ctx->channel;
	ctx->band.n_channels = 1;
	m->wiphy->bands[NL80211_BAND_6GHZ] = &ctx->band;
	spin_lock_init(&m->response_lock);
	spin_lock_init(&m->data_lock);
	init_completion(&m->disconnect_done);
	m->rf_ready = true;
	m->antenna_mask = 1;
	m->connected = true;
	m->connect_channel = 5;
	memcpy(m->connect_bssid, bssid, ETH_ALEN);
	KUNIT_ASSERT_EQ(test,
			mt7932_6g_ap_parse(&m->six_ap, lpi_ies, sizeof(lpi_ies), 5, 0),
			0);
	m->six_ap_valid = true;
	netif_carrier_on(m->netdev);
	netif_start_queue(m->netdev);

	/* An unchanged 6 GHz home beacon keeps the link and runs CQM and TIM. */
	len = rx_build_6g_beacon(packet, sizeof(packet), bssid,
				 lpi_ies, sizeof(lpi_ies));
	KUNIT_ASSERT_GT(test, len, (size_t)0);
	mt_packet_receive(m, packet, len);
	flush_work(&m->disconnect_work);
	flush_work(&m->power_work);
	KUNIT_EXPECT_TRUE(test, m->connected);
	KUNIT_EXPECT_FALSE(test, m->disconnecting);
	KUNIT_EXPECT_TRUE(test, m->six_ap_valid);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->disconnects), 0);
	KUNIT_EXPECT_EQ(test, m->cqm_samples, 1U);
	KUNIT_EXPECT_TRUE(test, m->power_tim);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->powers), 1);

	/*
	 * A beacon changing 6 GHz parameters triggers host disconnect and must
	 * reset disconnect completion state without running CQM or power_work.
	 */
	m->cqm_samples = 0;
	m->power_tim = false;
	atomic_set(&ctx->powers, 0);
	m->disconnect_seen = true;
	m->disconnect_event_received = true;
	complete(&m->disconnect_done);
	memcpy(changed_ies, lpi_ies, sizeof(lpi_ies));
	changed_ies[10] = 2 | 16; /* LPI -> VLP */
	len = rx_build_6g_beacon(packet, sizeof(packet), bssid,
				 changed_ies, sizeof(changed_ies));
	KUNIT_ASSERT_GT(test, len, (size_t)0);
	mt_packet_receive(m, packet, len);
	flush_work(&m->disconnect_work);
	flush_work(&m->power_work);
	KUNIT_EXPECT_FALSE(test, m->connected);
	KUNIT_EXPECT_TRUE(test, m->disconnecting);
	KUNIT_EXPECT_FALSE(test, m->six_ap_valid);
	KUNIT_EXPECT_TRUE(test, m->disconnect_local);
	KUNIT_EXPECT_EQ(test, m->disconnect_reason, WLAN_REASON_DEAUTH_LEAVING);
	KUNIT_EXPECT_FALSE(test, m->disconnect_seen);
	KUNIT_EXPECT_FALSE(test, m->disconnect_event_received);
	KUNIT_EXPECT_FALSE(test, completion_done(&m->disconnect_done));
	KUNIT_EXPECT_FALSE(test, netif_carrier_ok(m->netdev));
	KUNIT_EXPECT_TRUE(test, netif_queue_stopped(m->netdev));
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->disconnects), 1);
	KUNIT_EXPECT_EQ(test, m->cqm_samples, 0U);
	KUNIT_EXPECT_FALSE(test, m->power_tim);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->powers), 0);
}

static struct kunit_case mt7932_input_test_cases[] = {
	KUNIT_CASE(mt7932_idle_rx_test),
	KUNIT_CASE(mt7932_rx_6g_ap_change_disconnect_test),
	KUNIT_CASE(mt7932_rx_decrypted_test),
	KUNIT_CASE(mt7932_rx_plaintext_test),
	KUNIT_CASE(mt7932_rx_mismatch_test),
	KUNIT_CASE(mt7932_rx_integrity_test),
	KUNIT_CASE(mt7932_rx_short_test),
	KUNIT_CASE(mt7932_event_reply_test),
	KUNIT_CASE(mt7932_event_reply_eid_test),
	KUNIT_CASE(mt7932_rx_reject_preserves_sequence_test),
	KUNIT_CASE(mt7932_rx_decrypted_retry_test),
	KUNIT_CASE(mt7932_rx_retry_amsdu_test),
	KUNIT_CASE(mt7932_rx_sequence_domains_test),
	KUNIT_CASE(mt7932_rx_open_duplicate_test),
	KUNIT_CASE(mt7932_rx_switch_announced_test),
	{}
};

static struct kunit_suite mt7932_input_test_suite = {
	.name = "mt7932-input",
	.test_cases = mt7932_input_test_cases,
};

kunit_test_suite(mt7932_input_test_suite);
