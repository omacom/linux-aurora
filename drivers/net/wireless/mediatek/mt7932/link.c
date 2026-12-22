// SPDX-License-Identifier: GPL-2.0-only
#include "mt7932.h"

static int mt_peer_reserve(struct mt7932 *m);
static int mt_association_calibration(struct mt7932 *m);
static void mt_peer_release(struct mt7932 *m);
static int mt_retire_connection(struct mt7932 *m);
static bool mt_open_request(const struct cfg80211_connect_params *p);

/* RX/event lock held. Decode the native layout, then let cfg80211 validate
 * every occupied subchannel against the effective regulatory restrictions.
 */
static bool mt_channel_event(struct mt7932 *m, const u8 *body, size_t length)
{
	struct cfg80211_chan_def def = {};
	u8 center, bw;

	if (length < 20 ||
	    get_unaligned_le32(body + 12) !=
	    mt7932_channel_band(m->connect_band, m->connect_channel) ||
	    body[17] != m->connect_channel ||
	    !mt7932_channel_layout(m->connect_band, body[17], body[16], body[19],
				   MT7932_MAX_5G_BW, &center, &bw))
		return false;
	def.chan = ieee80211_get_channel(m->wiphy,
					 ieee80211_channel_to_frequency(body[17], m->connect_band));
	def.width = bw == 2 ? NL80211_CHAN_WIDTH_80 : bw == 1 ?
		NL80211_CHAN_WIDTH_40 : NL80211_CHAN_WIDTH_20;
	def.center_freq1 = ieee80211_channel_to_frequency(center, m->connect_band);
	if (!def.chan || !cfg80211_chandef_valid(&def) ||
	    !cfg80211_chandef_usable(m->wiphy, &def, IEEE80211_CHAN_DISABLED))
		return false;
	if (m->connect_center && (m->connect_center != center || m->connect_chandef.width != def.width))
		return false;
	m->connect_center = center;
	m->connect_chandef = def;
	return true;
}

/* iwd keeps its reassociation mark for the life of a connection made by one,
 * and meanwhile drops any disconnect that isn't from the AP. Nothing else would
 * tell it the connection has gone, so report these as from the AP. iwd ignores
 * the report of a disconnect it asked for either way.
 *
 * This works around iwd, not cfg80211. As of iwd 3.12, netdev_reassociate()
 * sets in_reassoc and only netdev_associate_event() clears it, on
 * NL80211_CMD_ASSOCIATE, which cfg80211 never sends for a driver that reports
 * through cfg80211_connect_done(). Every nl80211 listener sees the changed
 * flag, and wpa_supplicant treats a disconnect from the AP differently from a
 * local one. Drop roam_landed once iwd clears in_reassoc on a successful
 * connect event.
 */
void mt_report_disconnected(struct mt7932 *m, u16 reason, bool local, gfp_t gfp)
{
	cfg80211_disconnected(m->netdev, reason, NULL, 0,
			      mt7932_disconnect_local(local, READ_ONCE(m->roam_landed)),
			      gfp);
}

/* Preserve teardown ownership and its reason while workers are fenced. */
void mt_queue_disconnect_locked(struct mt7932 *m)
{
	lockdep_assert_held(&m->response_lock);
	m->idle.match_enabled = false;
	if (m->idle.requested)
		m->idle_disconnect = true;
	else
		schedule_work(&m->disconnect_work);
}

void mt_rf_fail_locked(struct mt7932 *m, int error)
{
	bool first = !m->link_failed;
	bool data_ready = smp_load_acquire(&m->data_ready);

	lockdep_assert_held(&m->response_lock);
	if (m->stopping)
		return;
	if (error >= 0)
		error = -EIO;
	m->idle.match_enabled = false;
	WRITE_ONCE(m->rf_ready, false);
	m->six_ap_valid = false;
	WRITE_ONCE(m->link_failed, true);
	if (!m->cal_state.error)
		m->cal_state.error = error;
	m->cal_state.active = false;
	complete_all(&m->cal_response);
	if (first)
		dev_err(&m->pdev->dev,
			"RF_FAILED: %d; host RF admission closed, ownership retained until checked reset\n",
			error);
	if (!m->interface_registered)
		return;

	/* Join a TX completion that may have passed its earlier wake check. */
	if (data_ready)
		spin_lock(&m->data_lock);
	netif_carrier_off(m->netdev);
	netif_stop_queue(m->netdev);
#if IS_ENABLED(CONFIG_MT7932_AWDL)
	if (m->awdl.netdev) {
		netif_carrier_off(m->awdl.netdev);
		netif_stop_queue(m->awdl.netdev);
	}
#endif
	if (data_ready)
		spin_unlock(&m->data_lock);
	if (m->connecting) {
		if (!m->connect_error)
			m->connect_error = error;
		complete_all(&m->assoc_start);
		complete_all(&m->assoc_done);
		complete_all(&m->discovery_done);
		if (m->connect_held) {
			m->connect_held = false;
			schedule_work(&m->connect_work);
		}
	} else if (m->connected) {
		/* Hardware ownership is uncertain: report failure, retain the peer.
		 * A connect worker still publishing the connection reports this
		 * after it, so that cfg80211 sees the two in order. A move that
		 * mt_connect() has just started leaves it to that: its admission
		 * check sees link_failed and reports the end of the connection,
		 * after joining any such worker.
		 */
		m->connected = false;
		m->disconnecting = true;
		if (m->connect_publishing && !m->roam_moving)
			m->connect_lost = true;
		else if (m->idle.requested)
			m->idle_rf_loss = true;
		else if (!m->roam_moving)
			mt_report_disconnected(m, WLAN_REASON_UNSPECIFIED, true, GFP_ATOMIC);
	}
	mt_scan_start_held_locked(m, true);
	if (m->scan_request) {
		m->scan_aborted = true;
		schedule_work(&m->scan_finish_work);
	}
}

/*
 * One owned station and firmware handshake; no host key fabrication.
 *
 * The infrastructure connection takes its station and WTBL indices from one
 * index space, as it did before AWDL, so none of its WTBL entries reuses one
 * of its station indices; the firmware refuses such a connect with -EINVAL.
 * Each index is still recorded in its own allocator, so AWDL peers keep
 * their per-table release.
 */
static int mt_peer_reserve(struct mt7932 *m)
{
	unsigned long station = m->station_alloc, wtbl = m->wtbl_alloc;
	unsigned long used = station | wtbl;
	unsigned int i, id;

	for (i = 0; i < ARRAY_SIZE(m->peer_ids.station); i++) {
		id = find_first_zero_bit(&used, 15);
		if (id >= 15)
			return -ENOSPC;
		__set_bit(id, &used);
		__set_bit(id, &station);
		m->peer_ids.station[i] = id;
	}
	for (i = 0; i < ARRAY_SIZE(m->peer_ids.wtbl); i++) {
		id = find_first_zero_bit(&used, 14);
		if (id >= 14)
			return -ENOSPC;
		__set_bit(id, &used);
		__set_bit(id, &wtbl);
		m->peer_ids.wtbl[i] = id;
	}
	m->station_alloc = station;
	m->wtbl_alloc = wtbl;
	return 0;
}

/* response_lock held by the sole RX event consumer. Never wait here. */
void mt_link_event(struct mt7932 *m, const struct mt7932_event *event)
{
	const u8 *body;
	size_t length;
	u32 selector;

	if (event->length < 48 || !m->netdev)
		return;
	selector = get_unaligned_le32(event->packet + 40);
	body = event->packet + 48;
	length = event->length - 48;
	dev_dbg(&m->pdev->dev, "LINK_EVENT: selector=%02x length=%zu\n", selector, length);
	if (selector == 0x44) {
		if (length < 5 || (!m->connecting && !m->connected && !m->disconnecting))
			return;
		dev_dbg(&m->pdev->dev, "DISCONNECT_EVENT: metadata=%u deferred=%u reason-index=%u\n",
			body[0], body[3], body[4]);
		if (m->disconnect_seen)
			return;
		/* body3 suppresses stock platform notification; it does not promise
		 * another EE44. Latch logical termination for either value, but keep
		 * every independent queue/token/DMA retirement fence below.
		 */
		m->disconnect_event_received = true;
		m->disconnect_seen = true;
		complete(&m->disconnect_done);
		if (m->connected) {
			m->connected = false;
			m->disconnecting = true;
			m->disconnect_local = false;
			m->disconnect_reason = WLAN_REASON_UNSPECIFIED;
			netif_carrier_off(m->netdev);
			netif_stop_queue(m->netdev);
			mt_queue_disconnect_locked(m);
		}
		if (m->connecting) {
			m->disconnecting = true;
			if (!m->connect_error)
				m->connect_error = -ECONNRESET;
			complete(&m->assoc_start);
			complete(&m->assoc_done);
			complete(&m->discovery_done);
		}
		return;
	}
	/* A terminal event/cancellation must exclude late old-peer publication
	 * while the connect worker is still alive to report and retire it.
	 */
	if (!m->connecting || m->disconnecting || m->connect_error)
		return;
	switch (selector) {
	case 0x5e: {
		int ret = -EINVAL;
		u32 count = length >= 4 ? get_unaligned_le32(body) : 0;

		if (length >= 4 && count <= 512 && count <= length - 4)
			ret = mt7932_assoc_capabilities(m->assoc_request_ies,
					sizeof(m->assoc_request_ies), body + 4, count,
					m->connect_open);
		if (ret >= 0 && m->band2.ht_cap.ht_supported &&
		    !mt7932_assoc_phy_valid(m->wiphy->bands[m->connect_band],
					   m->assoc_request_ies, ret))
			ret = -EPROTO;
		if (ret < 0) {
			m->connect_error = -EPROTO;
			complete(&m->assoc_start);
			complete(&m->assoc_done);
		} else {
			const struct element *ht;
			const struct element *he = cfg80211_find_ext_elem(
				WLAN_EID_EXT_HE_CAPABILITY, m->assoc_request_ies, ret);

			m->assoc_request_ie_len = ret;
			m->assoc_request_seen = true;
			ht = cfg80211_find_elem(WLAN_EID_HT_CAPABILITY,
						m->assoc_request_ies, ret);
			if (ht)
				dev_dbg(&m->pdev->dev,
					"ASSOC_HT_CAPABILITIES: epoch=%u cap=%04x ampdu=%02x mcs=%02x/%02x\n",
					m->connection_generation, get_unaligned_le16(ht->data),
					ht->data[2], ht->data[3], ht->data[4]);
			/* Generated station request, not the AP's capability or a
			 * rate-control setting. Bounds were checked by the exporter.
			 */
			if (he)
				dev_dbg(&m->pdev->dev,
					"ASSOC_HE_CAPABILITIES: epoch=%u rx-map=%04x tx-map=%04x\n",
					m->connection_generation,
					get_unaligned_le16(he->data + 18),
					get_unaligned_le16(he->data + 20));
		}
		break;
	}
	case 0x4d:
		if (length >= 20)
			dev_dbg(&m->pdev->dev, "ASSOC_START: band=%u width=%u channel=%u extension=%u\n",
				get_unaligned_le32(body + 12), body[16], body[17], body[19]);
		if (!mt_channel_event(m, body, length)) {
			m->connect_error = -EPROTO;
			complete(&m->assoc_done);
		}
		complete(&m->assoc_start);
		break;
	case 0x40:
		if (length >= 52)
			dev_dbg(&m->pdev->dev,
				"ASSOC_REPORT: status=%u band=%u channel=%u bss=%u bmc=%u station=%u peer=%u cipher=%08x\n",
				get_unaligned_le16(body), body[11], body[12], body[16], body[17],
				body[20], body[21], get_unaligned_le32(body + 48));
		/* OPEN reports retain cipher as numeric metadata only; it neither
		 * installs a key nor changes the immutable requested security mode.
		 */
		if (length >= 52 && get_unaligned_le16(body)) {
			m->connect_error = -ECONNREFUSED;
			complete(&m->assoc_start);
			complete(&m->assoc_done);
			break;
		}
		if (!mt7932_assoc_resources(body, length, &m->peer_ids, m->connect_band,
					    m->connect_channel, m->connect_open)) {
			m->connect_error = -EPROTO;
			complete(&m->assoc_start);
			complete(&m->assoc_done);
			break;
		}
		m->peer_wtbl = body[21];
		m->peer_valid = true;
		/* HOST decoder confirms the RSN suite namespace, not request enum10. */
		m->event_cipher = get_unaligned_le32(body + 48);
		dev_dbg(&m->pdev->dev, "ASSOCIATED: peer=%u station=%u cipher-raw=%u\n",
			m->peer_wtbl, body[20], m->event_cipher);
		break;
	case 0x42:
		if (length >= 2)
			dev_dbg(&m->pdev->dev, "CONNECT_REPORT: status=%u peer-owned=%u\n",
				get_unaligned_le16(body), m->peer_valid);
		if (length < 2 || get_unaligned_le16(body) || !m->peer_valid)
			m->connect_error = -ECONNREFUSED;
		complete(&m->assoc_done);
		break;
	}
}

static int mt_association_calibration(struct mt7932 *m)
{
	const struct firmware *oca;
	struct mt7932_cal_piece pieces[2];
	unsigned int input_tag;
	const char *phase = "OCA2 plan";
	int ret;

	ret = mt_request_input(m, &oca, "mediatek/mt7932/oca2.bin");
	if (ret)
		return ret;
	ret = mt7932_cal_association(oca->data, oca->size, m->connect_band,
				     m->connect_center, pieces, &input_tag);
	if (ret < 0)
		mt_cal_input_error(m, ret, input_tag, "association plan");
	if (ret == 2) {
		phase = "D6 command/completion";
		ret = mt_cal_procedure(m, pieces, 2, 1, 0);
	}
	release_firmware(oca);
	if (ret)
		dev_err(&m->pdev->dev, "ASSOCIATION_CALIBRATION_FAILED: phase=%s error=%d\n", phase, ret);
	return ret;
}

/* command_mutex and response_lock held; all old DMA/readers already retired. */
static void mt_peer_release(struct mt7932 *m)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(m->peer_ids.station); i++)
		__clear_bit(m->peer_ids.station[i], &m->station_alloc);
	for (i = 0; i < ARRAY_SIZE(m->peer_ids.wtbl); i++)
		__clear_bit(m->peer_ids.wtbl[i], &m->wtbl_alloc);
	memset(&m->peer_ids, 0, sizeof(m->peer_ids));
	memset(m->duplicates, 0, sizeof(m->duplicates));
	memzero_explicit(m->connect_pmk, sizeof(m->connect_pmk));
	memzero_explicit(m->connect_sae_pwd, sizeof(m->connect_sae_pwd));
	m->connect_sae_pwd_length = 0;
	m->connect_pmk_valid = false;
	m->peer_valid = false;
	m->peer_wtbl = 0;
	m->event_cipher = 0;
	m->six_ap_valid = false;
	m->connect_pmf = false;
	/* Restore the installed VLP policy after a class/TPE connection. This
	 * runs only after peer/DMA retirement; scans and joins stay fenced.
	 */
	if (m->six_class_dirty && !m->reg_pending && !m->stopping) {
		m->reg_generation++;
		WRITE_ONCE(m->reg_pending, true);
		if (!m->idle.requested)
			schedule_work(&m->startup_work);
	}
}

/* No lifecycle/command lock held on entry. RX/IRQ and TX-free processing stay
 * alive throughout. EE44 and queue removal are NOT a DMA fence.
 */
static int mt_retire_connection(struct mt7932 *m)
{
	u8 body[24] = {}, queue[32];
	unsigned long flags, deadline;
	unsigned int i;
	bool drained, event_received;
	int irq, ret = 0;

	if (READ_ONCE(m->stopping))
		return -ESHUTDOWN;
	/* A move keeps the carrier, or NetworkManager would restart DHCP and the
	 * address could change under open connections. Its failure drops it.
	 */
	if (!READ_ONCE(m->roam_moving))
		netif_carrier_off(m->netdev);
	netif_tx_disable(m->netdev);
	/* ndo_start_xmit rechecks the closed admission gate under data_lock.
	 * The queue may have stopped in the middle of a burst; hand the device
	 * what it already holds so that the drain below can complete.
	 */
	spin_lock_irqsave(&m->data_lock, flags);
	mt_data_kick_locked(m);
	spin_unlock_irqrestore(&m->data_lock, flags);
	flush_work(&m->cal_work);
	mutex_lock(&m->command_mutex);
	spin_lock_irqsave(&m->response_lock, flags);
	drained = m->disconnect_seen;
	event_received = m->disconnect_event_received;
	if (!drained)
		reinit_completion(&m->disconnect_done);
	spin_unlock_irqrestore(&m->response_lock, flags);
	if (!drained) {
		put_unaligned_le64(8, body); /* version, not an IEEE reason */
		put_unaligned_le16(1, body + 8);
		body[10] = 8;
		memcpy(body + 13, m->connect_bssid, 6);
		put_unaligned_le16(30, body + 20);
		if (!event_received)
			ret = mt_request_ext(m, 0xea, 0x42, true, true, false, body, sizeof(body));
		if (!ret && !wait_for_completion_timeout(&m->disconnect_done, msecs_to_jiffies(10000)))
			ret = -ETIMEDOUT;
	}
	if (!ret) {
		mt7932_peer_queue(queue, m->peer_ids.station[0], false);
		ret = mt_request(m, 0x6b, true, true, false, queue, sizeof(queue));
	}
	if (!ret) {
		memset(queue, 0, sizeof(queue));
		put_unaligned_le16(15, queue); /* owned BSS0 queue bitmap */
		queue[2] = 1;
		queue[14] = 1;
		ret = mt_request(m, 0x6b, true, true, false, queue, sizeof(queue));
	}
	deadline = jiffies + msecs_to_jiffies(5000);
	while (!ret) {
		spin_lock_irqsave(&m->data_lock, flags);
		mt_data_clean_locked(m);
		drained = !m->tx[0].queued;
		for (i = 0; i < ARRAY_SIZE(m->data_live); i++)
			drained &= !m->data_live[i] && !m->data_token[i];
		spin_unlock_irqrestore(&m->data_lock, flags);
		mt_tx_clean(&m->tx[17]);
		if (drained && !m->tx[17].queued)
			break;
		if (time_after_eq(jiffies, deadline)) {
			ret = -ETIMEDOUT;
			break;
		}
		usleep_range(1000, 2000);
	}
	mutex_unlock(&m->command_mutex);
	/* Join already queued event consumers, without excluding future IRQs or
	 * claiming this is a firmware generation fence. Single-flight firmware
	 * lifecycle ordering remains necessary for asynchronous EE events.
	 */
	irq = pci_irq_vector(m->pdev, 0);
	if (irq > 0)
		synchronize_irq(irq);
	flush_work(&m->cal_work);
	mutex_lock(&m->command_mutex);
	spin_lock_irqsave(&m->response_lock, flags);
	if (!ret && (m->cal_state.active || m->cal_state.error || m->cal_request_count || m->waiting))
		ret = -EPROTO;
	if (!ret) {
		mt_peer_release(m);
	} else {
		m->link_failed = true; /* uncertain ownership: recovery required */
		mt_request_recovery_locked(m, "the firmware didn't confirm the connection's end");
	}
	spin_unlock_irqrestore(&m->response_lock, flags);
	mutex_unlock(&m->command_mutex);
	dev_dbg(&m->pdev->dev, "CONNECTION_RETIRED: status=%d%s\n", ret,
		ret ? "; recovery required, DMA ownership retained" :
		      "; old TX drained, six IDs released");
	return ret;
}

static struct cfg80211_bss *mt_connect_get_bss(struct mt7932 *m,
					       struct ieee80211_channel *channel,
					       const u8 *bssid)
{
	enum ieee80211_privacy privacy = m->connect_open ?
		IEEE80211_PRIVACY_OFF : IEEE80211_PRIVACY_ON;
	struct cfg80211_bss *bss;

	bss = cfg80211_get_bss(m->wiphy, channel, bssid, m->connect_ssid,
			       m->connect_ssid_length, IEEE80211_BSS_TYPE_ESS, privacy);
	if (bss && !mt7932_bss_heard(bss->channel->flags, bss->ts_boottime,
				     m->connect_heard_since)) {
		cfg80211_put_bss(m->wiphy, bss);
		return NULL;
	}
	return bss;
}

/* Hints affect preference, not admission. Only real cfg80211 scan entries
 * supply channel/BSSID and the reference passed to connect_done(). A radar or
 * no-IR entry not heard during this attempt is not returned, so the connect
 * worker listens for it again through mt_connect_discover().
 */
struct cfg80211_bss *mt_connect_find_bss(struct mt7932 *m)
{
	const u8 *bssid = is_valid_ether_addr(m->connect_bssid_req) ? m->connect_bssid_req : NULL;
	struct cfg80211_bss *bss;

	bss = mt_connect_get_bss(m, m->connect_channel_req ?: m->connect_channel_hint,
				 bssid ?: (is_valid_ether_addr(m->connect_bssid_hint) ?
					   m->connect_bssid_hint : NULL));
	if (!bss && (m->connect_channel_hint || is_valid_ether_addr(m->connect_bssid_hint)))
		bss = mt_connect_get_bss(m, m->connect_channel_req, bssid);
	return bss;
}

/* command_mutex held. Select an admitted scan candidate and own six IDs. */
static int mt_connect_prepare(struct mt7932 *m, bool *peer_owned)
{
	unsigned long flags;
	int ret;

	if (!mt_rf_allowed(m) || READ_ONCE(m->connect_error))
		return -ECANCELED;
	if (!m->connect_bss) {
		dev_dbg(&m->pdev->dev, "CONNECT_DISCOVERY: refreshing missing scan candidate\n");
		ret = mt_connect_discover(m);
		if (ret)
			return ret;
	}
	if (!mt7932_connect_band_allowed(m->connect_bss->channel->band, m->connect_akm,
					 m->connect_mfp, m->connect_sae_pwe) ||
	    (m->connect_bss->channel->band == NL80211_BAND_6GHZ && !m->six_power_valid))
		return -EOPNOTSUPP;
	if (m->connect_akm == WLAN_AKM_SUITE_PSK ||
	    m->connect_akm == WLAN_AKM_SUITE_PSK_SHA256) {
		const struct cfg80211_bss_ies *ies;

		rcu_read_lock();
		ies = rcu_dereference(m->connect_bss->ies);
		ret = ies ? mt7932_connect_admit(ies->data, ies->len,
						 m->connect_akm, m->connect_mfp,
						 &m->connect_pmf) :
			    -EINVAL;
		rcu_read_unlock();
		if (ret)
			return ret;
	}
	/* A station joins an AP it has heard on a radar or no-IR channel during
	 * this attempt (mt_connect_find_bss): the AP owns radar detection.
	 * Leaving on its switch announcement is in RX. 6 GHz keeps its no-IR
	 * rule, which its power class depends on.
	 */
	if ((m->connect_bss->channel->flags & (IEEE80211_CHAN_DISABLED |
					       IEEE80211_CHAN_NO_20MHZ)) ||
	    (m->connect_bss->channel->band == NL80211_BAND_6GHZ &&
	     (m->connect_bss->channel->flags & IEEE80211_CHAN_NO_IR))) {
		return -EINVAL;
	}
	spin_lock_irqsave(&m->response_lock, flags);
	ret = m->connect_error ?: mt_peer_reserve(m);
	if (!ret) {
		*peer_owned = true;
		m->connect_channel = m->connect_bss->channel->hw_value;
		m->connect_band = m->connect_bss->channel->band;
		memcpy(m->connect_bssid, m->connect_bss->bssid, ETH_ALEN);
	}
	spin_unlock_irqrestore(&m->response_lock, flags);
	return ret;
}

/* command_mutex held on entry and return. Use the ordinary teardown fences
 * for both a cold OWE session and a failed authentication attempt.
 */
static int mt_owe_retire_attempt(struct mt7932 *m, bool *submitted,
				 bool *peer_owned, bool *retirement_attempted)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&m->response_lock, flags);
	m->disconnecting = true;
	spin_unlock_irqrestore(&m->response_lock, flags);
	*submitted = true;
	mutex_unlock(&m->command_mutex);
	*retirement_attempted = true;
	ret = mt_retire_connection(m);
	mutex_lock(&m->command_mutex);
	if (ret)
		return ret;

	*submitted = false;
	*peer_owned = false;
	*retirement_attempted = false;
	spin_lock_irqsave(&m->response_lock, flags);
	if (m->connect_cancelled) {
		ret = -ECANCELED;
	} else if (m->link_failed || !mt_rf_allowed(m)) {
		ret = -EIO;
	} else {
		m->owe_cold_prepared = true;
		m->connect_error = 0;
		m->disconnecting = false;
		m->disconnect_seen = false;
		m->disconnect_event_received = false;
		reinit_completion(&m->assoc_start);
		reinit_completion(&m->assoc_done);
		reinit_completion(&m->disconnect_done);
		m->assoc_request_ie_len = 0;
		m->assoc_request_seen = false;
		m->connect_center = 0;
		memset(&m->connect_chandef, 0, sizeof(m->connect_chandef));
		m->connection_generation++;
	}
	spin_unlock_irqrestore(&m->response_lock, flags);
	return ret;
}

/* command_mutex held on entry and return. D7 calibration remains serviceable
 * while waiting for association events. A retry has one ten-second deadline.
 */
static int mt_connect_attempt(struct mt7932 *m, bool *submitted,
			      bool *peer_owned, bool *auth_submitted, bool retry)
{
	u8 *body, mac[8] = {}, queue[32];
	const u16 length = m->join_length;
	unsigned long deadline, timeout;
	int ret;

	ret = mt_connect_prepare(m, peer_owned);
	if (ret)
		return ret;
	body = kzalloc(length, GFP_KERNEL);
	ret = body ? 0 : -ENOMEM;
	if (ret)
		goto out;
	/* Keep policy value 2 and listen interval 20 for all security arms.
	 * SAE is qualified with the same policy after correcting key_cipher.
	 */
	if (m->connect_sae_pwd_length && !m->connect_pmk_valid) {
		ret = mt7932_sae_pmk(m->connect_pmk, m->connect_sae_pwd,
				     m->connect_sae_pwd_length, m->connect_ssid,
				     m->connect_ssid_length);
		if (ret)
			goto free;
	}
	ret = mt7932_connect_body(body, length, m->connect_ssid, m->connect_ssid_length,
				  m->connect_open || m->connect_owe ? NULL : m->connect_pmk,
				  m->connect_bssid, m->connect_band, m->connect_channel,
				  20, 2, &m->peer_ids, m->connect_open,
				  m->connect_sae_pwd_length ? m->connect_sae_pwd : NULL,
				  m->connect_sae_pwd_length, m->connect_owe);
	if (ret < 0)
		goto free;
	if (m->connect_akm == WLAN_AKM_SUITE_PSK ||
	    m->connect_akm == WLAN_AKM_SUITE_PSK_SHA256) {
		ret = mt7932_connect_psk_akm(body, length, m->connect_akm);
		if (ret)
			goto free;
	}
	if (m->connect_band == NL80211_BAND_6GHZ) {
		const struct cfg80211_bss_ies *ies;
		struct mt7932_6g_ap ap;

		rcu_read_lock();
		ies = rcu_dereference(m->connect_bss->ies);
		ret = ies ? mt7932_6g_connect_ap(&ap, ies->data, ies->len,
						 m->connect_channel,
						 m->connect_bss->channel->flags,
						 m->six_legacy_channels) :
			    -EINVAL;
		rcu_read_unlock();
		if (ret < 0)
			goto free;
		if (ret == 1) {
			m->six_legacy_assoc = true;
			ret = 0;
			goto identity;
		}
		ret = mt_6g_connect_policy(m, &ap);
		if (ret)
			goto free;
		spin_lock_irq(&m->response_lock);
		m->six_ap = ap;
		m->six_ap_valid = true;
		spin_unlock_irq(&m->response_lock);
	}
identity:
	/* Reprogram the same on-air station identity for either attempt. */
	memcpy(mac + 2, m->mac, ETH_ALEN);
	*submitted = true;
	ret = mt_request(m, 0xb8, true, true, false, mac, sizeof(mac));
	ret = ret ?: READ_ONCE(m->connect_error);
	if (!ret)
		ret = mt_request(m, 9, true, true, false, NULL, 0);
	if (!ret)
		ret = mt_power_init(m);
	ret = ret ?: READ_ONCE(m->connect_error);
	if (!ret)
		ret = mt_request_ext(m, 0xea, 0x40, true, true, false, body, length);
free:
	kfree_sensitive(body);
	memzero_explicit(m->connect_pmk, sizeof(m->connect_pmk));
	memzero_explicit(m->connect_sae_pwd, sizeof(m->connect_sae_pwd));
	m->connect_sae_pwd_length = 0;
	m->connect_pmk_valid = false;
	if (ret)
		goto out;
	dev_dbg(&m->pdev->dev,
		"CONNECT_SUBMITTED: channel=%u AKM=%08x MFP=%u admitted-PMF=%u\n",
		m->connect_channel, m->connect_akm, m->connect_mfp,
		m->connect_pmf);
	*auth_submitted = true;
	deadline = jiffies + msecs_to_jiffies(10000);
	/* Genuine D7 requests must remain serviceable during asynchronous waits. */
	mutex_unlock(&m->command_mutex);
	timeout = msecs_to_jiffies(retry ? 10000 : 5000);
	ret = wait_for_completion_timeout(&m->assoc_start, timeout) ? 0 : -ETIMEDOUT;
	mutex_lock(&m->command_mutex);
	if (ret) {
		ret = -ETIMEDOUT;
		goto out;
	}
	ret = READ_ONCE(m->connect_error);
	if (ret)
		goto out;
	ret = mt_association_calibration(m);
	ret = ret ?: READ_ONCE(m->connect_error);
	if (ret)
		goto out;
	dev_dbg(&m->pdev->dev, "ASSOCIATION_CALIBRATED: primary=%u center=%u\n",
		m->connect_channel, m->connect_center);
	if (retry && time_after_eq(jiffies, deadline)) {
		ret = -ETIMEDOUT;
		goto out;
	}
	mt7932_peer_queue(queue, m->peer_ids.station[0], true);
	ret = mt_request(m, 0x6b, true, true, false, queue, sizeof(queue));
	if (!ret && m->connect_band == NL80211_BAND_6GHZ &&
	    m->six_legacy_assoc) {
		unsigned int i;

		for (i = 0; !ret && i < 2; i++)
			ret = mt_request(m, 0x5d, true, true, false, m->six_assoc_power[i], 1020);
	}
	if (ret)
		goto out;
	if (retry && time_after_eq(jiffies, deadline)) {
		ret = -ETIMEDOUT;
		goto out;
	}
	mutex_unlock(&m->command_mutex);
	timeout = retry ? max_t(long, 1, deadline - jiffies) : msecs_to_jiffies(10000);
	if (!wait_for_completion_timeout(&m->assoc_done, timeout))
		ret = -ETIMEDOUT;
	else
		ret = READ_ONCE(m->connect_error);
	mutex_lock(&m->command_mutex);
out:
	return ret ?: READ_ONCE(m->connect_error);
}

/*
 * Once the request has gone to the AP, a timeout, a refusal or a reset while
 * the firmware is still healthy is how the AP answered, not a driver or
 * firmware fault. cfg80211 hands it to the supplicant, which retries, and
 * mac80211 reports the same outcomes at info level. Keep the error level for
 * failures that need recovery or point at the firmware.
 */
static bool mt_connect_failed_at_peer(struct mt7932 *m, bool auth_submitted,
				      int ret)
{
	return auth_submitted && !READ_ONCE(m->link_failed) &&
		(ret == -ETIMEDOUT || ret == -ECONNREFUSED || ret == -ECONNRESET);
}

void mt_connect_work(struct work_struct *work)
{
	struct mt7932 *m = container_of(work, struct mt7932, connect_work);
	struct cfg80211_connect_resp_params response = {};
	struct mt7932_connect_report outcome;
	unsigned long flags;
	bool submitted = false, peer_owned = false, cancelled, retry = false;
	bool retirement_attempted = false, auth_submitted = false, roam;
	u16 reason;
	int ret;

	mutex_lock(&m->command_mutex);
	/* A fresh firmware session needs the same typed cleanup as a retired
	 * OWE connection. Reserve temporary live IDs rather than inventing a
	 * peer identity, and perform this once before the first OWE request.
	 */
	if (m->connect_owe && !m->owe_cold_prepared) {
		ret = mt_connect_prepare(m, &peer_owned);
		if (ret)
			goto report;
		ret = mt_owe_retire_attempt(m, &submitted, &peer_owned,
					    &retirement_attempted);
		if (ret)
			goto report;
	}
	ret = mt_connect_attempt(m, &submitted, &peer_owned, &auth_submitted, false);
	/* The first OWE authentication can stall after a firmware load. Retry
	 * once, only after the normal typed disconnect, queue retirement and
	 * DMA/reader fences have released the old peer. Cancellation and an
	 * uncertain firmware owner must never be turned into another attempt.
	 */
	spin_lock_irqsave(&m->response_lock, flags);
	if (m->connect_owe && auth_submitted &&
	    (ret == -ETIMEDOUT || ret == -ECONNREFUSED || ret == -ECONNRESET) &&
	    !m->connect_cancelled &&
	    !m->link_failed && mt_rf_allowed(m)) {
		m->disconnecting = true;
		retry = true;
	}
	spin_unlock_irqrestore(&m->response_lock, flags);
	if (retry) {
		dev_dbg(&m->pdev->dev, "OWE_RETRY: first attempt failed: %d\n", ret);
		mt_transport_snapshot(m);
		ret = mt_owe_retire_attempt(m, &submitted, &peer_owned,
					    &retirement_attempted);
		if (!ret)
			ret = mt_connect_attempt(m, &submitted, &peer_owned,
						 &auth_submitted, true);
	}
report:
	ret = ret ?: READ_ONCE(m->connect_error);
	if (!ret && !mt_rf_allowed(m))
		ret = -EIO;
	if (!ret && (m->connect_open || m->band2.ht_cap.ht_supported) &&
	    !m->assoc_request_seen)
		ret = -EPROTO;
	if (ret && !READ_ONCE(m->stopping))
		mt_transport_snapshot(m);
	memzero_explicit(m->connect_pmk, sizeof(m->connect_pmk));
	memzero_explicit(m->connect_sae_pwd, sizeof(m->connect_sae_pwd));
	m->connect_sae_pwd_length = 0;
	m->connect_pmk_valid = false;
	if (ret) {
		spin_lock_irqsave(&m->response_lock, flags);
		m->disconnecting = true;
		spin_unlock_irqrestore(&m->response_lock, flags);
		mutex_unlock(&m->command_mutex);
		if (submitted && !retirement_attempted && !READ_ONCE(m->stopping)) {
			mt_retire_connection(m);
		} else if (peer_owned && !submitted && !retirement_attempted) {
			mutex_lock(&m->command_mutex);
			spin_lock_irqsave(&m->response_lock, flags);
			mt_peer_release(m);
			spin_unlock_irqrestore(&m->response_lock, flags);
			mutex_unlock(&m->command_mutex);
		}
		mutex_lock(&m->command_mutex);
	}
	/* Serialize the final outcome with cancellation. In particular, a late
	 * firmware success must not publish carrier/authorization after .deauth.
	 * The connect result, the port authorization and the disconnect that
	 * follows a failed or cancelled move are reported after response_lock is
	 * dropped, since cfg80211_connect_done() may sleep. Only the connect_lost
	 * report below calls cfg80211_disconnected() under the lock, with
	 * GFP_ATOMIC, as the RF failure path, the disconnect worker and a move
	 * that mt_connect() refuses do; that call only queues an event.
	 * command_mutex keeps the disconnect worker, which retires the
	 * connection before reporting its end, behind them; an RF failure in
	 * the meantime leaves its report to this worker.
	 */
	spin_lock_irqsave(&m->response_lock, flags);
	if (!ret && (m->connect_error || !mt_rf_allowed(m))) {
		ret = m->connect_error ?: -EIO;
		spin_unlock_irqrestore(&m->response_lock, flags);
		goto report;
	}
	/* No AP status was received on a timeout. Let cfg80211 report it as such. */
	response.status = ret == -ETIMEDOUT ? -1 :
		ret ? WLAN_STATUS_UNSPECIFIED_FAILURE : WLAN_STATUS_SUCCESS;
	response.timeout_reason = NL80211_TIMEOUT_UNSPECIFIED;
	response.links[0].bss = m->connect_bss;
	response.links[0].bssid = m->connect_bssid;
	if (m->assoc_request_seen) {
		response.req_ie = m->assoc_request_ies;
		response.req_ie_len = m->assoc_request_ie_len;
	}
	m->connect_bss = NULL; /* cfg80211 consumes this reference. */
	m->connecting = false;
	if (!ret) {
		const struct cfg80211_bss_ies *ies;
		const struct element *tim;

		rcu_read_lock();
		ies = rcu_dereference(response.links[0].bss->beacon_ies);
		tim = ies ? cfg80211_find_elem(WLAN_EID_TIM, ies->data, ies->len) : NULL;
		m->power_tim = tim && tim->datalen >= 4;
		rcu_read_unlock();
		spin_lock(&m->data_lock);
		m->station_tx_bytes = m->station_rx_bytes = 0;
		m->station_tx_packets = m->station_rx_packets = 0;
		m->station_connected = jiffies;
		m->station_beacon_tu = response.links[0].bss->beacon_interval;
		m->station_signal_valid = false;
		m->station_rx_rate_valid = false;
		spin_unlock(&m->data_lock);
		mt_cqm_reset(m);
	}
	m->connected = !ret;
	m->disconnecting = false;
	roam = m->roam_moving;
	cancelled = m->connect_cancelled;
	reason = m->disconnect_reason;
	outcome = mt7932_connect_report(roam, cancelled, ret, reason);
	WRITE_ONCE(m->roam_moving, false);
	WRITE_ONCE(m->roam_landed, outcome.landed);
	if (roam && ret) {
		netif_carrier_off(m->netdev);
		mt_reg_apply_deferred_locked(m);
	}
	m->connect_publishing = true;
	if (!ret) {
		if (!m->idle.requested)
			schedule_work(&m->power_work);
		if (READ_ONCE(m->data_ready)) {
			netif_carrier_on(m->netdev);
			netif_wake_queue(m->netdev);
		}
	}
	spin_unlock_irqrestore(&m->response_lock, flags);

	if (outcome.result)
		cfg80211_connect_done(m->netdev, &response, GFP_KERNEL);
	else if (response.links[0].bss)
		cfg80211_put_bss(m->wiphy, response.links[0].bss);
	if (outcome.disconnect)
		mt_report_disconnected(m, outcome.reason, true, GFP_KERNEL);
	if (!ret && !m->connect_open)
		cfg80211_port_authorized(m->netdev, m->connect_bssid, NULL, 0, GFP_KERNEL);

	spin_lock_irqsave(&m->response_lock, flags);
	m->connect_publishing = false;
	if (m->connect_lost) {
		m->connect_lost = false;
		mt_report_disconnected(m, WLAN_REASON_UNSPECIFIED, true, GFP_ATOMIC);
	}
	spin_unlock_irqrestore(&m->response_lock, flags);
	if (!ret && m->connect_open)
		dev_dbg(&m->pdev->dev,
			"OPEN_CONNECTED: owned peer, firmware completion; Ethernet=%u\n",
			READ_ONCE(m->data_ready));
	else if (!ret)
		dev_dbg(&m->pdev->dev,
			"FIRMWARE_AUTHORIZED: handshake complete; Ethernet=%u\n",
			READ_ONCE(m->data_ready));
	else if (cancelled)
		dev_dbg(&m->pdev->dev, "CONNECT_CANCELLED: %d\n", ret);
	else if (mt_connect_failed_at_peer(m, auth_submitted, ret))
		dev_info(&m->pdev->dev, "CONNECT_FAILED: %d; recovery-required=0\n",
			 ret);
	else
		dev_err(&m->pdev->dev, "CONNECT_FAILED: %d; recovery-required=%u\n",
			ret, READ_ONCE(m->link_failed));
	mutex_unlock(&m->command_mutex);
}

/* Narrow ordinary OPEN policy. Firmware generates association capabilities;
 * only the documented iwd common-capability declaration is accepted here.
 * The standard supplicant's Ethernet EAPOL control-port declaration is allowed;
 * nl80211 control-port transport and key/802.1X offloads are not implemented.
 */
static bool mt_open_request(const struct cfg80211_connect_params *p)
{
	return !p->privacy && !p->crypto.wpa_versions &&
		!p->crypto.n_ciphers_pairwise && !p->crypto.cipher_group &&
		!p->crypto.n_akm_suites && !p->crypto.psk &&
		!p->key && !p->key_len && !p->crypto.sae_pwd && !p->crypto.sae_pwd_len &&
		p->mfp == NL80211_MFP_NO && mt7932_open_ies(p->ie, p->ie_len) && !p->want_1x &&
		!p->fils_erp_username && !p->fils_erp_username_len &&
		!p->fils_erp_realm && !p->fils_erp_realm_len &&
		!p->fils_erp_rrk && !p->fils_erp_rrk_len &&
		!p->crypto.control_port_over_nl80211 &&
		p->crypto.control_port_ethertype == cpu_to_be16(ETH_P_PAE) &&
		(p->auth_type == NL80211_AUTHTYPE_OPEN_SYSTEM ||
		 p->auth_type == NL80211_AUTHTYPE_AUTOMATIC);
}

int mt_connect(struct wiphy *wiphy, struct net_device *netdev,
		      struct cfg80211_connect_params *params)
{
	struct mt7932 *m = mt_from_wiphy(wiphy);
	unsigned long flags;
	bool open = mt_open_request(params), roam, hold;
	int auth, ret = 0;

	if (netdev == m->netdev)
		mt_retry_missing_policy(m);
	/* A beacon of the scan that found this AP may have changed the channel
	 * rules. The pass that applies them takes a second or two, and iwd gives
	 * up after one refused connect: take it now and start it after the pass.
	 * The worker checks again, so nothing is sent under the old rules. A move
	 * to another AP isn't held; the pass ends the old connection anyway.
	 */
	spin_lock_irqsave(&m->response_lock, flags);
	hold = !params->prev_bssid && mt_rf_settling(m);
	spin_unlock_irqrestore(&m->response_lock, flags);
	if ((!hold && (!mt_rf_allowed(m) || !m->bss_active)) || netdev != m->netdev) {
		if (netdev == m->netdev && params->prev_bssid)
			mt_disconnect(wiphy, netdev, WLAN_REASON_DEAUTH_LEAVING);
		dev_info_ratelimited(&m->pdev->dev, "CONNECT_REFUSED: %d; rf=%u bss=%u\n",
				     -EAGAIN, mt_rf_allowed(m), m->bss_active);
		return -EAGAIN;
	}
	dev_dbg(&m->pdev->dev,
		"CONNECT_REQUEST: WPA=%u pairwise-count=%d group=%08x AKM-count=%d PMK-present=%u MFP=%u IE-bytes=%zu\n",
		params->crypto.wpa_versions, params->crypto.n_ciphers_pairwise,
		params->crypto.cipher_group, params->crypto.n_akm_suites,
		!!params->crypto.psk, params->mfp, params->ie_len);
	auth = open ? 0 : mt7932_connect_auth(params);
	if (!params->ssid_len || params->ssid_len > 32 ||
	    (params->bssid && !is_valid_ether_addr(params->bssid)))
		ret = -EINVAL;
	else if (auth < 0)
		ret = auth;
	/* The driver can't reassociate. Honour iwd's roam by leaving the current
	 * AP and joining the requested one: the worker reports the end of this
	 * move through the connect result, so cfg80211 and iwd see one roam. A
	 * roam we can't start still ends the connection, or cfg80211 and iwd
	 * would disagree about it.
	 */
	spin_lock_irqsave(&m->response_lock, flags);
	if (m->idle.requested) {
		spin_unlock_irqrestore(&m->response_lock, flags);
		return -EBUSY;
	}
	roam = params->prev_bssid && m->connected;
	if (roam && !ret)
		WRITE_ONCE(m->roam_moving, true);
	/* The link went first and cfg80211 hasn't processed its end: joining now
	 * would be overtaken by that report, and iwd would miss the connection.
	 */
	if (params->prev_bssid && !m->connected && !ret)
		ret = -EBUSY;
	spin_unlock_irqrestore(&m->response_lock, flags);
	/* Leaving the old AP waits for a scan in progress to finish
	 * (mt_scan_quiesce(), about 7 s at most). A scan that is still running
	 * after that makes the admission check below refuse the join, so the
	 * move ends as a disconnect and iwd connects again.
	 */
	if (roam) {
		dev_info(&m->pdev->dev, "ROAM_MOVE: %d; from %pM to %pM\n", ret,
			 params->prev_bssid, params->bssid ?: params->bssid_hint);
		mt_disconnect(wiphy, netdev, WLAN_REASON_DEAUTH_LEAVING);
	}
	if (ret)
		return ret;
	if (!hold)
		mt_scan_settle_retired(m);
	mutex_lock(&m->command_mutex);
	spin_lock_irqsave(&m->response_lock, flags);
	/* The pass may have started, or ended, since. */
	hold = !params->prev_bssid && mt_rf_settling(m);
	if (m->idle.requested || (!hold && !mt_rf_allowed(m)) || m->link_failed ||
	    m->connecting || m->connected || m->disconnecting || m->scan_held ||
	    m->scan_request || (!hold && m->retired_scan_seq)) {
		ret = m->link_failed ? -EIO : -EBUSY;
		dev_info_ratelimited(&m->pdev->dev,
				     "CONNECT_REFUSED: %d; rf=%u connecting=%u connected=%u disconnecting=%u scan=%u retired=%u\n",
				     ret, mt_rf_allowed(m), m->connecting, m->connected, m->disconnecting,
				     !!m->scan_request, !!m->retired_scan_seq);
		goto unlock;
	}
	reinit_completion(&m->assoc_start);
	m->disconnect_seen = false;
	m->disconnect_event_received = false;
	reinit_completion(&m->assoc_done);
	reinit_completion(&m->disconnect_done);
	m->connect_channel_req = params->channel;
	m->connect_channel_hint = params->channel_hint;
	eth_zero_addr(m->connect_bssid_req);
	eth_zero_addr(m->connect_bssid_hint);
	if (params->bssid)
		ether_addr_copy(m->connect_bssid_req, params->bssid);
	if (params->bssid_hint)
		ether_addr_copy(m->connect_bssid_hint, params->bssid_hint);
	ether_addr_copy(m->connect_bssid, m->connect_bssid_req);
	memcpy(m->connect_ssid, params->ssid, params->ssid_len);
	m->connect_ssid_length = params->ssid_len;
	m->connect_open = open;
	m->connect_owe = auth == WLAN_AKM_SUITE_OWE;
	m->connect_akm = auth;
	m->connect_mfp = params->mfp;
	m->connect_pmf = false;
	m->six_ap_valid = false;
	m->six_legacy_assoc = false;
	m->connect_sae_pwe = params->crypto.sae_pwe;
	memzero_explicit(m->connect_pmk, sizeof(m->connect_pmk));
	memzero_explicit(m->connect_sae_pwd, sizeof(m->connect_sae_pwd));
	m->connect_sae_pwd_length = 0;
	m->connect_pmk_valid = false;
	if (auth == WLAN_AKM_SUITE_SAE) {
		m->connect_sae_pwd_length = params->crypto.sae_pwd_len;
		memcpy(m->connect_sae_pwd, params->crypto.sae_pwd,
		       m->connect_sae_pwd_length);
	}
	/* Transition requests may already carry a PMK; pure SAE needs derivation. */
	if (!open && params->crypto.psk) {
		memcpy(m->connect_pmk, params->crypto.psk, 32);
		m->connect_pmk_valid = true;
	}
	m->connect_error = 0;
	m->assoc_request_ie_len = 0;
	m->assoc_request_seen = false;
	m->connect_center = 0;
	memset(&m->connect_chandef, 0, sizeof(m->connect_chandef));
	m->connection_generation++;
	m->connect_cancelled = false;
	m->peer_valid = false;
	m->connect_heard_since = ktime_get_boottime_ns();
	m->connecting = true;
	m->connect_held = hold;
unlock:
	if (ret && roam) {
		/* mt_disconnect() does nothing once the host is stopping, so the
		 * old connection may still be marked here. Clear it, or
		 * mt_stop_host() would report its end a second time.
		 */
		m->connected = false;
		WRITE_ONCE(m->roam_moving, false);
		netif_carrier_off(m->netdev);
		cfg80211_disconnected(m->netdev, WLAN_REASON_DEAUTH_LEAVING, NULL, 0, true,
				      GFP_ATOMIC);
		mt_reg_apply_deferred_locked(m);
	}
	spin_unlock_irqrestore(&m->response_lock, flags);
	if (!ret && !hold) {
		m->connect_bss = mt_connect_find_bss(m);
		schedule_work(&m->connect_work);
	} else if (!ret) {
		dev_dbg(&m->pdev->dev, "CONNECT_HELD: until the regulatory pass ends\n");
	}
	mutex_unlock(&m->command_mutex);
	return ret;
}

void mt_disconnect_work(struct work_struct *work)
{
	struct mt7932 *m = container_of(work, struct mt7932, disconnect_work);
	u16 reason = READ_ONCE(m->disconnect_reason);
	bool local = READ_ONCE(m->disconnect_local);
	unsigned long flags;
	int ret = mt_scan_quiesce(m);

	if (!ret) {
		ret = mt_retire_connection(m);
	} else {
		WRITE_ONCE(m->link_failed, true);
		mt_request_recovery(m, "a scan didn't end before the connection did");
	}

	/* Clear admission and queue its terminal event before a new connect can
	 * start; both paths are serialized by response_lock.
	 */
	spin_lock_irqsave(&m->response_lock, flags);
	m->disconnecting = false;
	/* A roam reports its end through the connect that follows. A deferred
	 * regulatory pass would close RF admission under it, so the connect
	 * worker applies that once the move has failed, and a move that lands
	 * keeps it for the end of the new connection.
	 */
	if (!m->roam_moving) {
		mt_report_disconnected(m, reason, local, GFP_ATOMIC);
		mt_reg_apply_deferred_locked(m);
	}
	spin_unlock_irqrestore(&m->response_lock, flags);
	dev_dbg(&m->pdev->dev, "DISCONNECTED: teardown=%d local=%u\n", ret, local);
}

/*
 * response_lock held, connected. The host ends the connection: the worker asks the
 * firmware to leave the AP and reports the end once the firmware has let go of it.
 */
static void mt_end_connection_locked(struct mt7932 *m, u16 reason, bool local)
{
	m->connected = false;
	m->disconnecting = true;
	m->disconnect_seen = false;
	m->disconnect_event_received = false;
	m->disconnect_local = local;
	m->disconnect_reason = reason;
	if (!m->roam_moving)
		netif_carrier_off(m->netdev);
	netif_stop_queue(m->netdev);
	reinit_completion(&m->disconnect_done);
	mt_queue_disconnect_locked(m);
}

/*
 * response_lock held. The firmware doesn't end a connection whose AP it lost, so
 * the host does. Left alone, the station would stay associated in name and pass
 * nothing until user space gave up on it. A frame from the AP within the beacon
 * loss span of its beacon interval shows the AP is still there, and keeps the
 * link. The end is reported as from the AP, like the firmware's own disconnect,
 * with the reason mac80211 gives a lost connection, so that the supplicant tries
 * the same AP again first.
 */
void mt_beacon_timeout_event(struct mt7932 *m, const struct mt7932_event *event)
{
	const u8 *body = event->packet + 36;
	bool rx_recent = false;

	if (event->length < 36 + MT7932_BEACON_TIMEOUT_LENGTH || !m->netdev)
		return;
	/* BSS 0 is the station's. */
	if (body[0] || !m->connected || m->disconnecting || m->stopping)
		return;
	/* Pairs with the release that publishes the data path and its lock. */
	if (smp_load_acquire(&m->data_ready)) {
		unsigned long span;

		spin_lock(&m->data_lock);
		span = msecs_to_jiffies(mt7932_beacon_loss_ms(m->station_beacon_tu));
		rx_recent = m->station_rx_packets && span &&
			    time_before(jiffies, m->station_rx_time + span);
		spin_unlock(&m->data_lock);
	}
	if (rx_recent) {
		dev_dbg(&m->pdev->dev, "beacon timeout %u: the AP was just heard from, link kept\n",
			body[1]);
		return;
	}
	dev_info(&m->pdev->dev, "connection lost: the firmware lost the AP (reason %u, deauthentication %u)\n",
		 body[1], get_unaligned_le16(body + 2));
	mt_end_connection_locked(m, WLAN_REASON_DISASSOC_DUE_TO_INACTIVITY, false);
}

static int mt_leave(struct mt7932 *m, u16 reason, bool pass)
{
	unsigned long flags;

	spin_lock_irqsave(&m->response_lock, flags);
	/* A held connect waits for this very pass. */
	if (m->stopping || (pass && m->connect_held)) {
		spin_unlock_irqrestore(&m->response_lock, flags);
		return 0;
	}
	if (m->connecting) {
		m->disconnecting = true;
		if (!m->connect_error)
			m->connect_error = -ECANCELED;
		m->connect_cancelled = true;
		m->disconnect_reason = reason;
		complete(&m->assoc_start);
		complete(&m->assoc_done);
		complete(&m->discovery_done);
		if (m->connect_held) {
			m->connect_held = false;
			schedule_work(&m->connect_work);
		}
	} else if (m->connected) {
		mt_end_connection_locked(m, reason, true);
	}
	spin_unlock_irqrestore(&m->response_lock, flags);
	/* iwd may issue its next connect as soon as this command is ACKed.
	 * Both workers finish through queued cfg80211 notifications, never by
	 * taking the wiphy mutex held by this callback. Drain them without any
	 * command/response lock so the ACK cannot release a still-owned epoch.
	 */
	flush_work(&m->connect_work);
	flush_work(&m->disconnect_work);
	return 0;
}

int mt_disconnect(struct wiphy *wiphy, struct net_device *netdev, u16 reason)
{
	struct mt7932 *m = mt_from_wiphy(wiphy);

	if (netdev != m->netdev)
		return -ENODEV;
	return mt_leave(m, reason, false);
}

/* The regulatory pass ends a connection, or an attempt already under way. */
void mt_disconnect_for_pass(struct mt7932 *m)
{
	mt_leave(m, WLAN_REASON_DEAUTH_LEAVING, true);
}

/* iwd uses DEAUTHENTICATE to cancel an accepted fullmac connect before its
 * association event. Do not advertise softmac auth/assoc or fabricate an RX
 * deauth frame; retire that same firmware owner via the disconnect lifecycle.
 */
int mt_deauth(struct wiphy *wiphy, struct net_device *netdev,
		     struct cfg80211_deauth_request *request)
{
	struct mt7932 *m = mt_from_wiphy(wiphy);
	unsigned long flags;
	bool matches;

	if (request->ie_len || request->local_state_change)
		return -EOPNOTSUPP;
	spin_lock_irqsave(&m->response_lock, flags);
	matches = netdev == m->netdev && (m->connecting || m->connected) &&
		ether_addr_equal(request->bssid, m->connect_bssid);
	spin_unlock_irqrestore(&m->response_lock, flags);
	if (!matches)
		return -ENOTCONN;
	return mt_disconnect(wiphy, netdev, request->reason_code);
}

int mt_change_interface(struct wiphy *wiphy, struct net_device *netdev,
			       enum nl80211_iftype type, struct vif_params *params)
{
	return type == NL80211_IFTYPE_STATION ? 0 : -EOPNOTSUPP;
}
