// SPDX-License-Identifier: GPL-2.0-only
/*
 * Wake-on-WLAN for a deep sleep. The firmware keeps the association while the
 * host sleeps and wakes it through the radio's GPIO, which the SMC turns into
 * an AP wake. Nothing in-band can wake the SoC from S2R.
 */
#include <linux/soc/apple/sleep.h>
#include <linux/suspend.h>

#include "mt7932.h"
#include "wow.h"

#ifdef CONFIG_PM
const struct wiphy_wowlan_support mt_wowlan_support = {
	.flags = WIPHY_WOWLAN_MAGIC_PKT | WIPHY_WOWLAN_DISCONNECT,
};

/* response_lock held. */
static bool mt_wow_associated_locked(struct mt7932 *m)
{
	return m->connected && m->peer_valid && !m->connecting && !m->disconnecting &&
	       !m->link_failed && !m->stopping && m->rf_ready;
}

/*
 * cfg80211 calls this before the device's own suspend. Returning 1 makes it
 * leave the network and call again without a configuration.
 */
int mt_wow_suspend(struct wiphy *wiphy, struct cfg80211_wowlan *wow)
{
	struct mt7932 *m = mt_from_wiphy(wiphy);
	u8 detect = mt7932_wow_detect(wow);
	unsigned long flags;
	bool associated;

	WRITE_ONCE(m->wow_detect, 0);
	if (!wow)
		return 0;
	if (pm_suspend_target_state == PM_SUSPEND_TO_IDLE && pm_suspend_no_platform()) {
		if (detect != MT7932_WOW_DETECT_MAGIC || wow->any ||
		    wow->gtk_rekey_failure || wow->eap_identity_req ||
		    wow->four_way_handshake || wow->rfkill_release || wow->n_patterns ||
		    wow->patterns || wow->tcp || wow->nd_config ||
		    !pci_dev_msi_enabled(m->pdev))
			return 1;
		spin_lock_irqsave(&m->response_lock, flags);
		associated = mt_wow_associated_locked(m) && !test_bit(0, &m->recovery);
		if (associated) {
			m->wow_report = false;
			m->idle.matched = false;
			m->idle.noirq_drain = 0;
			m->idle.irq_thread = 0;
			m->idle.rx_validated = 0;
			m->idle.match_hits = 0;
			m->idle.pm_wakeup_calls = 0;
			WRITE_ONCE(m->idle.requested, true);
		}
		spin_unlock_irqrestore(&m->response_lock, flags);
		return associated ? 0 : 1;
	}
	/* Only S2R hands the radio to the firmware. */
	if (!detect || pm_suspend_target_state != PM_SUSPEND_MEM || pm_suspend_no_platform())
		return 1;
	spin_lock_irqsave(&m->response_lock, flags);
	associated = mt_wow_associated_locked(m);
	spin_unlock_irqrestore(&m->response_lock, flags);
	if (!associated)
		return 1;
	WRITE_ONCE(m->wow_detect, detect);
	return 0;
}

int mt_wow_resume(struct wiphy *wiphy)
{
	struct cfg80211_wowlan_wakeup wakeup = {
		.magic_pkt = true,
		.pattern_idx = -1,
	};
	struct mt7932 *m = mt_from_wiphy(wiphy);
	unsigned long flags;
	bool report;

	WRITE_ONCE(m->wow_detect, 0);
	/* A sibling may have aborted suspend before our PCI callback. */
	mt_idle_reopen(m);
	spin_lock_irqsave(&m->response_lock, flags);
	report = mt7932_s2idle_report(&m->idle);
	spin_unlock_irqrestore(&m->response_lock, flags);
	if (report)
		cfg80211_report_wowlan_wakeup(&m->wdev, &wakeup, GFP_KERNEL);
	return 0;
}

/*
 * command_mutex held, before the host interface stops. The firmware takes the
 * commands from the ring before it answers the stop.
 */
void mt_wow_arm(struct mt7932 *m)
{
	u8 detect = READ_ONCE(m->wow_detect);
	u8 body[MT7932_WOW_CTRL_LENGTH];
	unsigned long flags;
	bool associated;
	int ret = 0;

	lockdep_assert_held(&m->command_mutex);
	WRITE_ONCE(m->wow_detect, 0);
	if (!detect)
		return;
	spin_lock_irqsave(&m->response_lock, flags);
	associated = mt_wow_associated_locked(m);
	m->wow_report = false;
	m->wow_reason = MT7932_WOW_REASON_NONE;
	spin_unlock_irqrestore(&m->response_lock, flags);
	if (!associated) {
		dev_dbg(&m->pdev->dev, "not associated at the sleep: Wi-Fi wake not armed\n");
		return;
	}
	/* Whatever reached the firmware is undone at the wake. */
	m->wow_armed = true;
	if (detect & MT7932_WOW_DETECT_MAGIC) {
		mt7932_wow_magic(body, m->mac);
		ret = mt_request(m, MT7932_CID_WOW_CONFIG, true, true, false, body,
				 MT7932_WOW_MAGIC_LENGTH);
	}
	if (!ret)
		ret = mt_power_submit(m, MT7932_WOW_POWER_MODE);
	if (!ret) {
		mt7932_suspend_mode(body, true);
		ret = mt_request(m, MT7932_CID_SUSPEND_MODE, true, true, false, body,
				 MT7932_SUSPEND_MODE_LENGTH);
	}
	if (!ret) {
		mt7932_wow_ctrl(body, true, detect);
		ret = mt_request(m, MT7932_CID_WOW_CTRL, true, true, false, body,
				 MT7932_WOW_CTRL_LENGTH);
	}
	if (ret) {
		dev_err(&m->pdev->dev, "Wi-Fi wake not armed: %d\n", ret);
		return;
	}
	spin_lock_irqsave(&m->response_lock, flags);
	m->wow_report = true;
	spin_unlock_irqrestore(&m->response_lock, flags);
	apple_sleep_radio_wake_set(APPLE_SLEEP_RADIO_WAKE_WIFI, true);
	dev_dbg(&m->pdev->dev, "Wi-Fi wake armed:%s%s, staying associated\n",
		detect & MT7932_WOW_DETECT_MAGIC ? " magic packet" : "",
		detect & MT7932_WOW_DETECT_DISCONNECT ? " disconnect" : "");
}

/*
 * command_mutex held, once the host interface runs again. A command that
 * cannot be queued leaves the firmware filtering, so the caller resets it.
 */
int mt_wow_disarm(struct mt7932 *m)
{
	u8 body[MT7932_WOW_CTRL_LENGTH];
	int ret;

	lockdep_assert_held(&m->command_mutex);
	if (!m->wow_armed)
		return 0;
	m->wow_armed = false;
	apple_sleep_radio_wake_set(APPLE_SLEEP_RADIO_WAKE_WIFI, false);
	mt7932_suspend_mode(body, false);
	ret = mt_request(m, MT7932_CID_SUSPEND_MODE, true, true, false, body,
			 MT7932_SUSPEND_MODE_LENGTH);
	if (!ret) {
		mt7932_wow_ctrl(body, false, 0);
		ret = mt_request(m, MT7932_CID_WOW_CTRL, true, true, false, body,
				 MT7932_WOW_CTRL_LENGTH);
	}
	if (!ret) {
		mt7932_wow_clear(body);
		ret = mt_request(m, MT7932_CID_WOW_CONFIG, true, true, false, body,
				 MT7932_WOW_CLEAR_LENGTH);
	}
	/* The sleep's profile stays until power_work submits the requested one. */
	m->power_applied_valid = false;
	if (ret)
		dev_err(&m->pdev->dev, "Wi-Fi wake not stopped: %d\n", ret);
	return ret;
}

/* response_lock held. The firmware reports why it woke the host. */
void mt_wow_reason_event(struct mt7932 *m, const struct mt7932_event *event)
{
	int reason = event->length < 36 ? -EINVAL :
		     mt7932_wow_reason(event->packet + 36, event->length - 36);

	if (reason < 0) {
		dev_dbg(&m->pdev->dev, "short wake reason event: %zu bytes\n", event->length);
		return;
	}
	if (!m->wow_report)
		return;
	m->wow_report = false;
	m->wow_reason = reason;
	schedule_work(&m->wow_work);
}

void mt_wow_work(struct work_struct *work)
{
	struct mt7932 *m = container_of(work, struct mt7932, wow_work);
	struct cfg80211_wowlan_wakeup wakeup;
	unsigned long flags;
	u8 reason;

	spin_lock_irqsave(&m->response_lock, flags);
	reason = m->wow_reason;
	spin_unlock_irqrestore(&m->response_lock, flags);
	if (!mt7932_wow_wakeup(reason, &wakeup)) {
		dev_dbg(&m->pdev->dev, "Wi-Fi did not wake the host\n");
		cfg80211_report_wowlan_wakeup(&m->wdev, NULL, GFP_KERNEL);
		return;
	}
	dev_info(&m->pdev->dev, "woken by Wi-Fi: firmware reason %u%s\n", reason,
		 wakeup.magic_pkt ? " (magic packet)" :
		 wakeup.disconnect ? " (disconnect)" : "");
	cfg80211_report_wowlan_wakeup(&m->wdev, &wakeup, GFP_KERNEL);
}
#else
void mt_wow_arm(struct mt7932 *m)
{
}

int mt_wow_disarm(struct mt7932 *m)
{
	return 0;
}

void mt_wow_reason_event(struct mt7932 *m, const struct mt7932_event *event)
{
}

void mt_wow_work(struct work_struct *work)
{
}
#endif
