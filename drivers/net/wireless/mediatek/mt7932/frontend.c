// SPDX-License-Identifier: GPL-2.0-only
#include <kunit/static_stub.h>
#include "mt7932.h"

static void mt_scan_timeout_work(struct work_struct *work);
static int mt_scan_submit_next(struct mt7932 *m);
static int mt_scan_admit(struct mt7932 *m);
static int mt_set_bss(struct mt7932 *m, bool active);
static int mt_net_stop(struct net_device *netdev);
static void mt_cal_work(struct work_struct *work);

/* Standard cfg80211 scan and station interface. */
struct mt7932 *mt_from_wiphy(struct wiphy *wiphy)
{
	return *(struct mt7932 **)wiphy_priv(wiphy);
}

void mt_scan_complete(struct cfg80211_scan_request *request,
		      struct cfg80211_scan_info *info)
{
	KUNIT_STATIC_STUB_REDIRECT(mt_scan_complete, request, info);
	cfg80211_scan_done(request, info);
}

/* A pass closes RF between two batches, often because of a beacon this very
 * scan received. Run the scan again after it: iwd takes an aborted scan as one
 * that found nothing.
 */
static bool mt_scan_hold(struct mt7932 *m)
{
	unsigned long flags;
	bool hold;

	spin_lock_irqsave(&m->response_lock, flags);
	hold = m->scan_request && m->scan_finished && !m->scan_aborted &&
	       !m->scan_held && mt_rf_settling(m);
	if (hold) {
		m->scan_held = m->scan_request;
		m->scan_request = NULL;
	}
	spin_unlock_irqrestore(&m->response_lock, flags);
	if (hold)
		dev_dbg(&m->pdev->dev, "SCAN_HELD: seq=%u until the regulatory pass ends\n",
			m->scan_seq);
	return hold;
}

void mt_scan_finish_work(struct work_struct *work)
{
	struct mt7932 *m = container_of(work, struct mt7932, scan_finish_work);
	struct cfg80211_scan_request *request;
	struct cfg80211_scan_info info = {};
	unsigned long flags;
	u8 cancel[4] = {};
	int ret;

	/* Retire the old timer before allowing another request to take ownership. */
	cancel_delayed_work_sync(&m->scan_timeout_work);
	mutex_lock(&m->command_mutex);
	if (mt_scan_hold(m)) {
		mutex_unlock(&m->command_mutex);
		return;
	}
	spin_lock_irqsave(&m->response_lock, flags);
	request = m->scan_request;
	info.aborted = m->scan_aborted || m->reg_pending || m->stopping;
	cancel[0] = m->scan_seq;
	spin_unlock_irqrestore(&m->response_lock, flags);
	if (request && !info.aborted) {
		ret = mt_scan_submit_next(m);
		if (!ret || (ret == -ECANCELED && mt_scan_hold(m))) {
			mutex_unlock(&m->command_mutex);
			return;
		}
		if (ret < 0)
			info.aborted = true;
	}
	cancel_delayed_work(&m->scan_timeout_work);
	spin_lock_irqsave(&m->response_lock, flags);
	/* A terminal failure may have followed the worker's earlier snapshot. */
	info.aborted |= m->scan_aborted || !mt_rf_allowed(m);
	cancel[0] = m->scan_seq;
	if (request && info.aborted && !m->scan_finished)
		m->retired_scan_seq = m->scan_seq;
	m->scan_request = NULL;
	spin_unlock_irqrestore(&m->response_lock, flags);
	if (request && info.aborted && !READ_ONCE(m->stopping))
		mt_transport_snapshot(m);
	if (request && info.aborted && !READ_ONCE(m->stopping) && READ_ONCE(m->retired_scan_seq)) {
		ret = mt_request(m, 0x1b, true, true, false, cancel, sizeof(cancel));
		if (ret) {
			WRITE_ONCE(m->link_failed, true);
			dev_err(&m->pdev->dev, "SCAN_RETIREMENT_FAILED: %d; recovery required\n", ret);
			mt_request_recovery(m, "a cancelled scan couldn't be retired");
		}
	}
	mutex_unlock(&m->command_mutex);
	if (request) {
		dev_dbg(&m->pdev->dev, "SCAN_FINISHED: seq=%u aborted=%u received-BSS=%llu\n",
			cancel[0], info.aborted, m->beacons);
		mt_scan_complete(request, &info);
	}
}

static void mt_scan_timeout_work(struct work_struct *work)
{
	struct mt7932 *m = container_of(to_delayed_work(work), struct mt7932, scan_timeout_work);
	unsigned long flags;

	spin_lock_irqsave(&m->response_lock, flags);
	if (!m->stopping && m->scan_request && !m->scan_finished) {
		m->scan_aborted = true;
		schedule_work(&m->scan_finish_work);
	}
	spin_unlock_irqrestore(&m->response_lock, flags);
}

/* Called under response_lock; scan payload sequence differs from MCU sequence. */
void mt_scan_event(struct mt7932 *m, const struct mt7932_event *event)
{
	if (m->stopping)
		return;
	/* Abort completes userspace locally, not by an invented cancel ACK.
	 * Keep the sequence reserved until the old scan's own done event arrives.
	 */
	if (event->length >= 37 && m->retired_scan_seq &&
	    event->packet[36] == m->retired_scan_seq) {
		m->retired_scan_seq = 0;
		complete(&m->scan_done);
		if (m->reg_pending) {
			m->reg_generation++;
			if (!m->idle.requested)
				schedule_work(&m->startup_work);
		}
		return;
	}
	if (event->length >= 37 && m->discovering && event->packet[36] == m->scan_seq) {
		m->discovery_finished = true;
		complete(&m->discovery_done);
		return;
	}
	if (event->length < 37 || !m->scan_request || event->packet[36] != m->scan_seq)
		return;
	m->scan_finished = true;
	complete(&m->scan_done);
	schedule_work(&m->scan_finish_work);
}

/* response_lock held. The completion work submits the first batch, or reports
 * the aborted scan: the firmware owns nothing of it yet.
 */
void mt_scan_start_held_locked(struct mt7932 *m, bool abort)
{
	lockdep_assert_held(&m->response_lock);
	if (!m->scan_held || m->scan_request)
		return;
	m->scan_request = m->scan_held;
	m->scan_held = NULL;
	m->scan_band = 0;
	m->scan_batch = 0;
	m->scan_cursor = 0;
	m->scan_home_channel = m->connected ? m->connect_channel : 0;
	m->scan_home_band = m->connect_band;
	m->scan_finished = true;
	m->scan_aborted = abort;
	if (abort)
		complete(&m->scan_done);
	schedule_work(&m->scan_finish_work);
}

void mt_abort_scan(struct wiphy *wiphy, struct wireless_dev *wdev)
{
	struct mt7932 *m = mt_from_wiphy(wiphy);
	unsigned long flags;

	if (wdev != &m->wdev)
		return;
	spin_lock_irqsave(&m->response_lock, flags);
	if (!m->stopping)
		mt_scan_start_held_locked(m, true);
	spin_unlock_irqrestore(&m->response_lock, flags);
	mt_abort_active_scan(m);
}

/* A regulatory pass ends only the scan the firmware is running. */
void mt_abort_active_scan(struct mt7932 *m)
{
	unsigned long flags;

	spin_lock_irqsave(&m->response_lock, flags);
	if (!m->stopping && m->scan_request) {
		m->scan_aborted = true;
		schedule_work(&m->scan_finish_work);
	}
	spin_unlock_irqrestore(&m->response_lock, flags);
}

/* Wait at most @timeout in total for a cancelled scan to retire. Callers
 * may hold RTNL, so this never waits longer than asked. A stopping driver
 * completes scan_done for good, which would turn the wait into a spin.
 */
static void mt_scan_retire_wait(struct mt7932 *m, unsigned long timeout)
{
	unsigned long deadline = jiffies + timeout;
	long left;

	mt_abort_scan(m->wiphy, &m->wdev);
	flush_work(&m->scan_finish_work);
	while (READ_ONCE(m->retired_scan_seq) && !READ_ONCE(m->stopping)) {
		left = (long)(deadline - jiffies);
		if (left <= 0 || !wait_for_completion_timeout(&m->scan_done, left))
			break;
	}
}

/* No lock held. A supplicant cancels its scan just before it connects, and
 * the firmware ends the cancelled batch a moment later. Wait for that end,
 * bounded, instead of refusing the connect: wpa_supplicant answers a refused
 * connect by skipping the BSS for 10 s. A scan that is still running belongs
 * to its requester and is left alone.
 */
void mt_scan_settle_retired(struct mt7932 *m)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(2000);
	long left;

	while (READ_ONCE(m->retired_scan_seq) && !READ_ONCE(m->scan_request) &&
	       !READ_ONCE(m->stopping)) {
		left = (long)(deadline - jiffies);
		if (left <= 0 || !wait_for_completion_timeout(&m->scan_done, left))
			break;
	}
}

/* No command/response lock held. The caller closes new scan admission first.
 * Natural EID0d completion fences the scan; a local cancel alone does not.
 * The batch awaited here may already have been followed by the next one,
 * which the abort then cancels: give the firmware time to end that one too,
 * rather than declaring the link unrecoverable while its cancel is in flight.
 */
int mt_scan_quiesce(struct mt7932 *m)
{
	if (READ_ONCE(m->scan_request) || READ_ONCE(m->retired_scan_seq))
		wait_for_completion_timeout(&m->scan_done, msecs_to_jiffies(5000));
	mt_scan_retire_wait(m, msecs_to_jiffies(2000));
	return READ_ONCE(m->retired_scan_seq) ? -EBUSY : 0;
}

/* command_mutex held: one RF-band/type batch at a time, with matching EID0d
 * completion before the next batch. A request without SSIDs is passive;
 * active requests must also listen passively on NO_IR channels.
 */
static int mt_scan_submit_next(struct mt7932 *m)
{
	struct cfg80211_scan_request *request = m->scan_request;
	u8 body[0x4d4], channels[MT7932_SCAN_CHANNELS];
	unsigned int count = 0, i;
	unsigned long flags;
	bool passive = false;
	u8 seq;
	int ret;

	/* 2/5/6 GHz active/passive pairs. Never put a NO_IR
	 * channel in a firmware request which can emit probe requests.
	 */
	while (!count && m->scan_batch <= 6) {
		if (!m->scan_cursor && ++m->scan_batch > 6)
			break;
		m->scan_band = (m->scan_batch + 1) / 2;
		passive = !(m->scan_batch & 1);
		for (i = m->scan_cursor; i < request->n_channels; i++) {
			struct ieee80211_channel *channel = request->channels[i];
			bool radar = channel->flags & IEEE80211_CHAN_RADAR;
			bool listen = mt7932_scan_listen(request, channel,
						     m->six_legacy_channels);

			/* While associated, a passive dwell on a radar channel
			 * only delays the home channel.
			 */
			if (mt7932_channel_band(channel->band, channel->hw_value) != m->scan_band ||
			    listen != passive || (radar && m->scan_home_channel))
				continue;
			/* Closed by a pass since the scan was asked for. */
			if (channel->flags & (IEEE80211_CHAN_DISABLED | IEEE80211_CHAN_NO_20MHZ))
				continue;
			if (count == ARRAY_SIZE(channels))
				break;
			channels[count++] = channel->hw_value;
		}
		m->scan_cursor = i == request->n_channels ? 0 : i;
	}
	if (!count)
		return 1;
	seq = m->scan_seq % 127 + 1;
	ret = mt7932_scan_body(body, sizeof(body), seq,
			       m->scan_band == 1 ? NL80211_BAND_2GHZ :
			       m->scan_band == 2 ? NL80211_BAND_5GHZ : NL80211_BAND_6GHZ,
			       channels, count);
	if (ret >= 0 && passive) {
		if (m->scan_home_channel)
			mt7932_scan_passive(body);
		else
			mt7932_scan_disconnected_passive(body);
	}
	if (ret >= 0)
		ret = mt7932_scan_home(body, m->scan_home_band, m->scan_home_channel);
	if (ret >= 0)
		ret = mt7932_scan_options(body, NULL, 0, request->ie, request->ie_len);
	for (i = 0; ret >= 0 && !passive && i < request->n_ssids; i++)
		ret = mt7932_scan_ssid_slot(body, request->ssids[i].ssid,
					    request->ssids[i].ssid_len);
	if (ret < 0)
		return ret;
	spin_lock_irqsave(&m->response_lock, flags);
	if (m->scan_aborted || !mt_rf_allowed(m) || m->disconnecting ||
	    (m->scan_home_channel && !m->connected)) {
		spin_unlock_irqrestore(&m->response_lock, flags);
		return -ECANCELED;
	}
	m->scan_seq = seq;
	m->scan_finished = false;
	reinit_completion(&m->scan_done);
	spin_unlock_irqrestore(&m->response_lock, flags);
	schedule_delayed_work(&m->scan_timeout_work, msecs_to_jiffies(60000));
	ret = mt_request(m, 3, true, true, false, body, sizeof(body));
	if (ret < 0) {
		/*
		 * Unwaited mt_request() only fails before ringing the doorbell
		 * (or once stopping), so the firmware never owns this batch.
		 */
		spin_lock_irqsave(&m->response_lock, flags);
		m->scan_finished = true;
		complete(&m->scan_done);
		spin_unlock_irqrestore(&m->response_lock, flags);
	} else {
		dev_dbg(&m->pdev->dev, "SCAN_SUBMITTED: seq=%u band=%u channels=%u passive=%u\n",
			m->scan_seq, m->scan_band, count, passive);
	}
	return ret;
}

/* Internal, disconnected discovery shares the firmware scan owner, but never
 * invents a cfg80211_scan_request or completes a userspace scan. The connect
 * epoch is already admitted, so external scans/connects remain excluded.
 * command_mutex is held on entry/exit; RX can run during all bounded waits.
 */
int mt_connect_discover(struct mt7932 *m)
{
	u8 body[0x4d4], channels[MT7932_SCAN_CHANNELS], cancel[4] = {};
	unsigned long flags, timeout;
	unsigned int attempt, band, i, count;
	u8 seq;
	int ret = 0;

	m->connect_heard_since = ktime_get_boottime_ns();
	/* A short directed probe can miss a just-restarted AP. One bounded
	 * passive fallback obtains real beacons, without treating a stale
	 * userspace candidate as evidence or relaxing association admission.
	 */
	for (attempt = 0; attempt < 12; attempt++) {
		struct ieee80211_supported_band *sband;
		bool passive = attempt >= 6;

		band = 1 + (attempt / 2) % 3;
		passive |= band == 3 && !m->six_legacy_channels;
		sband = band == 1 ? &m->band2 : band == 2 ? &m->band5 : &m->band6;
		if (band == 3 && m->connect_akm != WLAN_AKM_SUITE_SAE &&
		    m->connect_akm != WLAN_AKM_SUITE_OWE)
			continue;
		count = 0;
		for (i = (attempt % 2) * MT7932_SCAN_CHANNELS;
		     i < sband->n_channels && i < (attempt % 2 + 1) * MT7932_SCAN_CHANNELS; i++) {
			struct ieee80211_channel *channel = &sband->channels[i];

			if (m->connect_channel_req && channel != m->connect_channel_req)
				continue;
			if (channel->flags & (IEEE80211_CHAN_DISABLED | IEEE80211_CHAN_NO_20MHZ))
				continue;
			/* Probes are forbidden on radar channels: leave them to the
			 * passive attempts, so the rest of the band keeps probing.
			 */
			if (!passive && (channel->flags & IEEE80211_CHAN_RADAR))
				continue;
			passive |= !!(channel->flags & IEEE80211_CHAN_NO_IR);
			passive |= band == 3 &&
				   !(m->six_legacy_channels &
				     BIT_ULL((channel->hw_value - 1) / 4));
			if (count < ARRAY_SIZE(channels))
				channels[count++] = channel->hw_value;
		}
		if (!count)
			continue;
		seq = m->scan_seq % 127 + 1;
		ret = mt7932_scan_body(body, sizeof(body), seq,
				       sband->band, channels, count);
		if (ret >= 0) {
			/* NO_IR forbids probes, not listening. A missing candidate in
			 * the world domain still needs discovery; the connect worker
			 * independently rechecks permission before association.
			 */
			if (passive)
				mt7932_scan_disconnected_passive(body);
			ret = mt7932_scan_options(body, passive ? NULL : m->connect_ssid,
						  passive ? 0 : m->connect_ssid_length, NULL, 0);
		}
		if (ret < 0)
			return ret;
		spin_lock_irqsave(&m->response_lock, flags);
		if (m->connect_cancelled || m->connect_error || !mt_rf_allowed(m)) {
			spin_unlock_irqrestore(&m->response_lock, flags);
			return -ECANCELED;
		}
		reinit_completion(&m->discovery_done);
		m->scan_seq = seq;
		m->discovering = true;
		m->discovery_finished = false;
		spin_unlock_irqrestore(&m->response_lock, flags);
		ret = mt_request(m, 3, true, true, false, body, sizeof(body));
		dev_dbg(&m->pdev->dev, "CONNECT_DISCOVERY_SCAN: seq=%u band=%u channels=%u passive=%u status=%d\n",
			m->scan_seq, band, count, passive, ret);
		if (ret < 0) {
			spin_lock_irqsave(&m->response_lock, flags);
			m->discovering = false;
			m->discovery_finished = true;
			if (m->connect_cancelled)
				ret = -ECANCELED;
			spin_unlock_irqrestore(&m->response_lock, flags);
			return ret;
		}
		timeout = msecs_to_jiffies(mt7932_scan_discovery_timeout(body));
		mutex_unlock(&m->command_mutex);
		if (!wait_for_completion_timeout(&m->discovery_done, timeout))
			ret = -ETIMEDOUT;
		mutex_lock(&m->command_mutex);
		/* Cancellation wakes the waiter, but is not a firmware completion.
		 * Keep ownership closed unless the matching terminal event arrives.
		 */
		if (!READ_ONCE(m->discovery_finished)) {
			cancel[0] = m->scan_seq;
			reinit_completion(&m->discovery_done);
			mt_request(m, 0x1b, true, true, false, cancel, sizeof(cancel));
			mutex_unlock(&m->command_mutex);
			wait_for_completion_timeout(&m->discovery_done, msecs_to_jiffies(1000));
			mutex_lock(&m->command_mutex);
		}
		spin_lock_irqsave(&m->response_lock, flags);
		if (!m->discovery_finished) {
			m->link_failed = true;
			mt_request_recovery_locked(m, "the firmware didn't end a discovery scan");
			ret = ret ?: -ETIMEDOUT;
		}
		m->discovering = false;
		if (m->connect_cancelled)
			ret = -ECANCELED;
		spin_unlock_irqrestore(&m->response_lock, flags);
		if (ret)
			return ret;
		m->connect_bss = mt_connect_find_bss(m);
		if (m->connect_bss)
			return 0;
	}
	return -ENOENT;
}

/* response_lock held. EBUSY means a real scan can later complete, not merely
 * that RF is unavailable. iwd waits for that completion before retrying.
 */
static int mt_scan_admit(struct mt7932 *m)
{
	if (m->link_failed || m->retired_scan_seq)
		return -EIO;
	if (m->idle.requested || !mt_rf_allowed(m) || !m->bss_active ||
	    m->connecting || m->disconnecting)
		return -EAGAIN;
	if (m->scan_request || m->scan_held)
		return -EBUSY;
	return 0;
}

int mt_scan(struct wiphy *wiphy, struct cfg80211_scan_request *request)
{
	struct mt7932 *m = mt_from_wiphy(wiphy);
	unsigned long flags;
	unsigned int i;
	int ret;

	if (request->wdev != &m->wdev)
		return -ENODEV;
	mt_retry_missing_policy(m);
	dev_dbg(&m->pdev->dev,
		"SCAN_REQUEST: channels=%u ssids=%d ies=%zu flags=%08x duration=%u/%u\n",
		request->n_channels, request->n_ssids, request->ie_len, request->flags,
		request->duration, request->duration_mandatory);
	/* cfg80211 lists each advertised channel at most once. */
	if (request->n_channels > MT7932_CHANNELS)
		return -EOPNOTSUPP;
	if (!request->n_channels || request->ie_len > 600 ||
	    request->duration_mandatory ||
	    (request->flags & ~(NL80211_SCAN_FLAG_FLUSH | NL80211_SCAN_FLAG_COLOCATED_6GHZ)) ||
	    request->n_ssids > MT7932_SCAN_SSIDS)
		return -EOPNOTSUPP;
	for (i = 0; i < request->n_ssids; i++)
		if (request->ssids[i].ssid_len > 32)
			return -EOPNOTSUPP;
	for (i = 0; i < request->n_channels; i++) {
		struct ieee80211_channel *channel = request->channels[i];

		if (!mt7932_channel_band(channel->band, channel->hw_value) ||
		    (channel->band != NL80211_BAND_2GHZ &&
		     channel->band != NL80211_BAND_5GHZ && channel->band != NL80211_BAND_6GHZ) ||
		    channel->flags & (IEEE80211_CHAN_DISABLED | IEEE80211_CHAN_NO_20MHZ))
			return -EINVAL;
	}
	mutex_lock(&m->command_mutex);
	spin_lock_irqsave(&m->response_lock, flags);
	if (mt_rf_settling(m) && !m->connecting && !m->disconnecting) {
		/* iwd gives up on a refused scan and doesn't try again. */
		ret = m->scan_request || m->scan_held ? -EBUSY : 0;
		if (!ret)
			m->scan_held = request;
		spin_unlock_irqrestore(&m->response_lock, flags);
		goto out;
	}
	ret = mt_scan_admit(m);
	if (ret) {
		spin_unlock_irqrestore(&m->response_lock, flags);
		goto out;
	}
	m->scan_band = 0;
	m->scan_batch = 0;
	m->scan_cursor = 0;
	m->scan_home_channel = m->connected ? m->connect_channel : 0;
	m->scan_home_band = m->connect_band;
	m->scan_request = request;
	m->scan_finished = true;
	m->scan_aborted = false;
	spin_unlock_irqrestore(&m->response_lock, flags);
	ret = mt_scan_submit_next(m);
	if (ret < 0) {
		spin_lock_irqsave(&m->response_lock, flags);
		m->scan_request = NULL;
		spin_unlock_irqrestore(&m->response_lock, flags);
		cancel_delayed_work(&m->scan_timeout_work);
	} else {
		/* Nothing eligible to submit: complete the request. */
		if (ret)
			schedule_work(&m->scan_finish_work);
		ret = 0;
	}
out:
	mutex_unlock(&m->command_mutex);
	return ret;
}

/* command_mutex held; host interface existence is independent of RF policy. */
static int mt_set_bss(struct mt7932 *m, bool active)
{
	u8 body[12] = {0,1,0,0,0,0,0,0,0,0,0xff,1};
	int ret;

	body[1] = active;
	if (active)
		memcpy(body + 4, m->mac, 6);
	ret = mt_request(m, 0x11, true, true, false, body, sizeof(body));
	if (!ret)
		m->bss_active = active;
	return ret;
}

int mt_net_open(struct net_device *netdev)
{
	struct mt7932 *m = *(struct mt7932 **)netdev_priv(netdev);
	unsigned long flags;
	int ret = 0;

	mutex_lock(&m->command_mutex);
	mt_retry_missing_policy(m);
	spin_lock_irqsave(&m->response_lock, flags);
	if (m->stopping)
		ret = -ESHUTDOWN;
	else if (m->link_failed || m->cal_state.error)
		ret = m->cal_state.error ?: -EIO;
	spin_unlock_irqrestore(&m->response_lock, flags);
	if (ret) {
		mutex_unlock(&m->command_mutex);
		return ret;
	}
	if (READ_ONCE(m->rf_ready))
		ret = mt_set_bss(m, true);
	spin_lock_irqsave(&m->response_lock, flags);
	if (!ret && (m->stopping || m->link_failed || m->cal_state.error))
		ret = m->cal_state.error ?: (m->stopping ? -ESHUTDOWN : -EIO);
	if (!ret)
		WRITE_ONCE(m->interface_up, true);
	spin_unlock_irqrestore(&m->response_lock, flags);
	mutex_unlock(&m->command_mutex);
	netif_carrier_off(netdev);
	netif_stop_queue(netdev);
	return ret;
}

static int mt_net_stop(struct net_device *netdev)
{
	struct mt7932 *m = *(struct mt7932 **)netdev_priv(netdev);
	WRITE_ONCE(m->interface_up, false);
	if (READ_ONCE(m->stopping)) {
		netif_carrier_off(netdev);
		netif_stop_queue(netdev);
		return 0;
	}

	mt_disconnect(m->wiphy, netdev, WLAN_REASON_DEAUTH_LEAVING);
	flush_work(&m->connect_work);
	flush_work(&m->disconnect_work);
	mt_abort_scan(m->wiphy, &m->wdev);
	flush_work(&m->scan_finish_work);
	mutex_lock(&m->command_mutex);
	if (m->bss_active)
		mt_set_bss(m, false);
	mutex_unlock(&m->command_mutex);
	netif_carrier_off(netdev);
	netif_stop_queue(netdev);
	return 0;
}

static int mt_set_mac_address(struct net_device *netdev, void *address)
{
	struct mt7932 *m = *(struct mt7932 **)netdev_priv(netdev);
	unsigned long flags;
	int ret;

	/* No live-MAC change: the next BSS activation and connect commands use
	 * this address together. A failed retirement must not change identity.
	 * NetworkManager takes the interface down before changing the address,
	 * which cancels any scan; let that scan retire instead of failing.
	 */
	if (!netif_running(netdev))
		mt_scan_retire_wait(m, msecs_to_jiffies(2000));
	mutex_lock(&m->command_mutex);
	spin_lock_irqsave(&m->response_lock, flags);
	if (m->stopping || m->link_failed || m->bss_active || m->connecting ||
	    m->connected || m->disconnecting || m->peer_valid ||
	    m->scan_request || m->scan_held || m->retired_scan_seq || m->discovering) {
		dev_dbg(&m->pdev->dev,
			"address change refused: bss=%u connecting=%u connected=%u peer=%u scan=%u retired=%u\n",
			m->bss_active, m->connecting, m->connected, m->peer_valid,
			!!m->scan_request, m->retired_scan_seq);
		ret = -EBUSY;
	} else {
		ret = eth_mac_addr(netdev, address);
		if (!ret)
			ether_addr_copy(m->mac, netdev->dev_addr);
	}
	spin_unlock_irqrestore(&m->response_lock, flags);
	mutex_unlock(&m->command_mutex);
	return ret;
}

static const struct net_device_ops mt_net_ops = {
	.ndo_open = mt_net_open, .ndo_stop = mt_net_stop, .ndo_start_xmit = mt_net_xmit,
	.ndo_set_mac_address = mt_set_mac_address,
};

static void mt_cal_work(struct work_struct *work)
{
	struct mt7932 *m = container_of(work, struct mt7932, cal_work);
	const struct firmware *oca;
	struct mt7932_cal_piece pieces[7];
	u8 request[16];
	unsigned long flags;
	unsigned int count, input_tag;
	int ret;

	mutex_lock(&m->command_mutex);
	/* Stopped for a sleep, the requests wait for the restart. */
	if (!READ_ONCE(m->rf_ready) || READ_ONCE(m->hif_suspended) ||
	    READ_ONCE(m->idle.requested))
		goto unlock;
	ret = mt_request_input(m, &oca, "mediatek/mt7932/oca2.bin");
	if (ret)
		goto fail;
	for (;;) {
		spin_lock_irqsave(&m->response_lock, flags);
		count = m->idle.requested ? 0 : m->cal_request_count;
		if (count) {
			memcpy(request, m->cal_requests[m->cal_request_head], 16);
			m->cal_request_head = (m->cal_request_head + 1) % ARRAY_SIZE(m->cal_requests);
			m->cal_request_count--;
		}
		spin_unlock_irqrestore(&m->response_lock, flags);
		if (!count)
			break;
		ret = mt7932_cal_requested(oca->data, oca->size, request, sizeof(request),
					  m->smart_version, m->module_byte, pieces, &input_tag);
		if (ret < 0) {
			mt_cal_input_error(m, ret, input_tag, "runtime D7 plan");
			break;
		}
		ret = mt_cal_procedure(m, pieces, ret,
				       mt7932_cal_request_replies(request),
				       m->preload_version);
		if (ret)
			break;
		dev_dbg(&m->pdev->dev, "D7_CALIBRATION_COMPLETE: channel=%u\n",
			get_unaligned_le32(request + 12));
	}
	release_firmware(oca);
	if (!ret)
		goto unlock;
fail:
	spin_lock_irqsave(&m->response_lock, flags);
	mt_rf_fail_locked(m, ret);
	spin_unlock_irqrestore(&m->response_lock, flags);
	dev_err(&m->pdev->dev, "D7_CALIBRATION_FAILED: %d; mediatek/mt7932/oca2.bin RF operations stopped\n", ret);
unlock:
	mutex_unlock(&m->command_mutex);
}

int mt_register_interface(struct mt7932 *m)
{
	struct net_device *netdev;
	int ret;

	netdev = alloc_etherdev(sizeof(m));
	if (!netdev)
		return -ENOMEM;
	*(struct mt7932 **)netdev_priv(netdev) = m;
	m->wdev.wiphy = m->wiphy;
	m->wdev.iftype = NL80211_IFTYPE_STATION;
	m->wdev.netdev = netdev;
	netdev->ieee80211_ptr = &m->wdev;
	netdev->netdev_ops = &mt_net_ops;
	netdev->ethtool_ops = &mt_ethtool_ops;
	netdev->min_mtu = ETH_MIN_MTU;
	netdev->max_mtu = ETH_DATA_LEN;
	SET_NETDEV_DEV(netdev, &m->pdev->dev);
	eth_hw_addr_set(netdev, m->mac);
	ether_addr_copy(netdev->perm_addr, m->wiphy->perm_addr);
	strscpy(netdev->name, "wlan%d", IFNAMSIZ);
	netif_carrier_off(netdev);
	INIT_WORK(&m->scan_finish_work, mt_scan_finish_work);
	INIT_WORK(&m->cal_work, mt_cal_work);
	INIT_WORK(&m->connect_work, mt_connect_work);
	INIT_WORK(&m->disconnect_work, mt_disconnect_work);
	INIT_WORK(&m->power_work, mt_power_work);
	INIT_WORK(&m->wow_work, mt_wow_work);
	init_completion(&m->assoc_start);
	init_completion(&m->assoc_done);
	init_completion(&m->disconnect_done);
	init_completion(&m->discovery_done);
	init_completion(&m->scan_done);
	m->station_alloc = BIT(0) | BIT(19);
	m->wtbl_alloc = BIT(0) | BIT(19);
	m->wmm_alloc = BIT(0);
	INIT_DELAYED_WORK(&m->scan_timeout_work, mt_scan_timeout_work);
	m->netdev = netdev;
	ret = register_netdev(netdev);
	if (ret) {
		m->netdev = NULL;
		free_netdev(netdev);
		return ret;
	}
	dev_dbg(&m->pdev->dev, "CFG80211_INTERFACE_READY: %s, RF awaits country policy\n",
		netdev->name);
	return 0;
}

int mt_enable_scan(struct mt7932 *m)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&m->response_lock, flags);
	ret = m->cal_state.error ?: ((m->stopping || m->link_failed) ? -EIO : 0);
	spin_unlock_irqrestore(&m->response_lock, flags);
	if (ret)
		return ret;
	ret = mt_data_prepare(m);

	if (ret)
		return ret;
	spin_lock_irqsave(&m->response_lock, flags);
	ret = m->cal_state.error ?: ((m->stopping || m->link_failed) ? -EIO : 0);
	spin_unlock_irqrestore(&m->response_lock, flags);
	if (ret)
		return ret;
	if (READ_ONCE(m->interface_up)) {
		ret = mt_set_bss(m, true);
		if (ret)
			return ret;
	}
	if (IS_ENABLED(CONFIG_MT7932_AWDL) && READ_ONCE(m->awdl.interface_up)) {
		ret = mt_awdl_activate(m);
		if (ret)
			return ret;
	}
	/* An RX calibration failure must win over late startup publication. */
	spin_lock_irqsave(&m->response_lock, flags);
	if (m->stopping || m->link_failed || m->cal_state.error) {
		ret = m->cal_state.error ?: -EIO;
		spin_unlock_irqrestore(&m->response_lock, flags);
		return ret;
	}
	WRITE_ONCE(m->rf_ready, true);
	dev_dbg(&m->pdev->dev, "CFG80211_SCAN_READY: %s, carrier off until WPA2 authorization\n",
		m->netdev->name);
	schedule_work(&m->cal_work);
	spin_unlock_irqrestore(&m->response_lock, flags);
	return 0;
}

void mt_packet_receive(struct mt7932 *m, const u8 *packet, size_t length)
{
	struct mt7932_rx_frame frame;
	struct cfg80211_inform_bss data = {};
	struct cfg80211_bss *bss;
	struct ieee80211_channel *channel;
	bool leaving = false;
	int ret = mt7932_rx_frame(packet, length, &frame);

	if (ret) {
		unsigned long flags;

		spin_lock_irqsave(&m->response_lock, flags);
		if (ret == -EBADMSG)
			m->rx_integrity++;
		else if (ret == -EOPNOTSUPP)
			m->rx_unsupported++;
		else if (ret != -ENOMSG)
			m->rx_malformed++;
		spin_unlock_irqrestore(&m->response_lock, flags);
		return;
	}
	if (!READ_ONCE(m->rf_ready))
		return;
	channel = ieee80211_get_channel(m->wiphy,
					ieee80211_channel_to_frequency(frame.channel, frame.band));
	if (!channel || (channel->flags & IEEE80211_CHAN_DISABLED))
		return;
	if (IS_ENABLED(CONFIG_MT7932_AWDL) && frame.bss == MT7932_AWDL_BSS_INDEX) {
		mt_awdl_receive(m, &frame);
		return;
	}
	if (frame.translated) {
		if (frame.bss)
			return;
		mt_data_receive(m, &frame);
		return;
	}
	if (!frame.signal_valid || !mt7932_rx_beacon(&frame))
		return;
	if ((frame.frame_control & 0xfc) == IEEE80211_STYPE_BEACON) {
		const struct element *tim = cfg80211_find_elem(WLAN_EID_TIM,
				frame.data + 36, frame.length - 36);
		unsigned long flags;

		/* A station on a radar channel must stop transmitting when its AP
		 * announces a switch away; the firmware's CSA handling is unknown.
		 */
		leaving = (channel->flags & IEEE80211_CHAN_RADAR) &&
			  mt7932_rx_switch_announced(&frame);
		spin_lock_irqsave(&m->response_lock, flags);
		if (leaving && m->connecting && !m->disconnecting && !m->stopping &&
		    !m->connect_error && frame.channel == m->connect_channel &&
		    ether_addr_equal(frame.data + 16, m->connect_bssid)) {
			/* The connect worker owns teardown: fail its attempt and wake it. */
			m->connect_error = -ECONNRESET;
			complete(&m->assoc_start);
			complete(&m->assoc_done);
			complete(&m->discovery_done);
			dev_info(&m->pdev->dev, "RADAR_CHANNEL_SWITCH: AP announced a switch; abandoning the join on channel %u\n",
				 m->connect_channel);
		} else if (m->connected && !m->disconnecting && !m->stopping &&
		    frame.channel == m->connect_channel &&
		    ether_addr_equal(frame.data + 16, m->connect_bssid)) {
			m->home_beacons++;
			if (frame.band == NL80211_BAND_6GHZ &&
			    m->six_ap_valid) {
				struct mt7932_6g_ap ap;

				if (mt7932_6g_ap_parse(&ap, frame.data + 36,
						       frame.length - 36,
						       frame.channel,
						       channel->flags) ||
				    memcmp(&ap, &m->six_ap, sizeof(ap))) {
					m->connected = false;
					m->disconnecting = true;
					m->disconnect_seen = false;
					m->disconnect_event_received = false;
					m->six_ap_valid = false;
					m->disconnect_local = true;
					m->disconnect_reason =
						WLAN_REASON_DEAUTH_LEAVING;
					netif_carrier_off(m->netdev);
					netif_stop_queue(m->netdev);
					reinit_completion(&m->disconnect_done);
					mt_queue_disconnect_locked(m);
				}
			}
			if (m->connected) {
				if (!m->idle.requested)
					mt_cqm_signal(m, mt7932_rx_signal(&frame,
									  m->antenna_mask));
				if (leaving) {
					m->connected = false;
					m->disconnecting = true;
					m->disconnect_seen = false;
					m->disconnect_event_received = false;
					m->disconnect_local = true;
					m->disconnect_reason = WLAN_REASON_DISASSOC_STA_HAS_LEFT;
					netif_carrier_off(m->netdev);
					netif_stop_queue(m->netdev);
					reinit_completion(&m->disconnect_done);
					mt_queue_disconnect_locked(m);
					dev_info(&m->pdev->dev,
						 "RADAR_CHANNEL_SWITCH: AP announced a switch; leaving channel %u\n",
						 m->connect_channel);
				} else if (tim && tim->datalen >= 4 && !m->power_tim) {
					m->power_tim = true;
					if (!m->idle.requested)
						schedule_work(&m->power_work);
				}
			}
		}
		spin_unlock_irqrestore(&m->response_lock, flags);
	}
	if (READ_ONCE(m->idle.requested))
		return;
	/* An AP leaving a radar channel is no candidate there: forget it, or
	 * userspace rejoins it on that channel and then avoids its BSSID after
	 * the failure, even once the AP is heard on its new channel.
	 */
	if (leaving) {
		bss = cfg80211_get_bss(m->wiphy, channel, frame.data + 16, NULL, 0,
				       IEEE80211_BSS_TYPE_ANY, IEEE80211_PRIVACY_ANY);
		if (bss) {
			cfg80211_unlink_bss(m->wiphy, bss);
			cfg80211_put_bss(m->wiphy, bss);
		}
		return;
	}
	data.chan = channel;
	data.signal = mt7932_rx_signal(&frame, m->antenna_mask) * 100;
	data.boottime_ns = ktime_get_boottime_ns();
	bss = cfg80211_inform_bss_frame_data(m->wiphy, &data,
					     (struct ieee80211_mgmt *)frame.data,
					     frame.length, GFP_ATOMIC);
	if (bss) {
		m->beacons++;
		dev_dbg_ratelimited(&m->pdev->dev, "BSS_RECEIVED: channel=%u\n",
				    frame.channel);
		cfg80211_put_bss(m->wiphy, bss);
	}
}
