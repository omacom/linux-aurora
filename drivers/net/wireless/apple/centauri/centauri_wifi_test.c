// SPDX-License-Identifier: GPL-2.0-only
/* Included by centauri_wifi.c to exercise the statistics reply handler. */
#include <kunit/test.h>
#include <linux/if_arp.h>

/* A reply to command 0xb0001 carrying one TLV of @length bytes. */
static void centauri_stats_reply(struct centauri_wifi *wifi, u8 *packet,
				 u16 size, u16 tag, u16 length)
{
	memset(packet, 0, size);
	put_unaligned_le16(tag, packet + 24);
	put_unaligned_le16(length, packet + 26);
	record_stats_reply(wifi, packet, size, 0);
}

static void centauri_station_stats_len_test(struct kunit *test)
{
	struct centauri_wifi *wifi = kunit_kzalloc(test, sizeof(*wifi), GFP_KERNEL);
	u8 *packet = kunit_kzalloc(test, BUFFER_SIZE, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, wifi);
	KUNIT_ASSERT_NOT_NULL(test, packet);

	centauri_stats_reply(wifi, packet, 28 + 752, 0xf928, 752);
	KUNIT_ASSERT_TRUE(test, wifi->station_stats_valid);
	KUNIT_EXPECT_EQ(test, wifi->station_stats_len, 752);

	/* A later reply with another record leaves the counters as they were. */
	centauri_stats_reply(wifi, packet, 28, 0xf921, U16_MAX);
	KUNIT_EXPECT_EQ(test, wifi->stats_length, U16_MAX);
	KUNIT_EXPECT_TRUE(test, wifi->station_stats_valid);
	KUNIT_EXPECT_EQ(test, wifi->station_stats_len, 752);
	KUNIT_EXPECT_LE(test, wifi->station_stats_len, sizeof(wifi->station_stats));

	centauri_stats_reply(wifi, packet, 28 + 888, 0xf928, 888);
	KUNIT_EXPECT_EQ(test, wifi->station_stats_len, 888);

	/* An unsupported counter record length is not recorded. */
	centauri_stats_reply(wifi, packet, 28 + 900, 0xf928, 900);
	KUNIT_EXPECT_EQ(test, wifi->station_stats_len, 888);
}

static void centauri_connect_state_guards_test(struct kunit *test)
{
	struct centauri_wifi *wifi = kunit_kzalloc(test, sizeof(*wifi), GFP_KERNEL);
	struct wiphy *wiphy = kunit_kzalloc(test, sizeof(*wiphy) + sizeof(wifi), GFP_KERNEL);
	struct cfg80211_connect_params params = {
		.ssid = "test",
		.ssid_len = 4,
		.auth_type = NL80211_AUTHTYPE_OPEN_SYSTEM,
	};

	KUNIT_ASSERT_NOT_NULL(test, wifi);
	KUNIT_ASSERT_NOT_NULL(test, wiphy);
	mutex_init(&wifi->lock);
	*(struct centauri_wifi **)wiphy_priv(wiphy) = wifi;

	wifi->configured = true;
	wifi->connected = true;
	KUNIT_EXPECT_EQ(test, wifi_connect(wiphy, NULL, &params), -EALREADY);

	wifi->connected = false;
	wifi->disconnect_pending = true;
	KUNIT_EXPECT_EQ(test, wifi_connect(wiphy, NULL, &params), -EBUSY);
	KUNIT_EXPECT_EQ(test, wifi_scan(wiphy, NULL), -EBUSY);

	wifi->disconnect_pending = false;
	wifi->connecting = true;
	KUNIT_EXPECT_EQ(test, wifi_connect(wiphy, NULL, &params), -EBUSY);

	wifi->connecting = false;
	wifi->configured = false;
	KUNIT_EXPECT_EQ(test, wifi_connect(wiphy, NULL, &params), -EBUSY);

	wifi->stopping = true;
	KUNIT_EXPECT_EQ(test, wifi_connect(wiphy, NULL, &params), -ENODEV);
}

struct centauri_pm_fixture {
	struct centauri *c;
	struct centauri_wifi *wifi;
	struct net_device *netdev;
	u32 *bar;
	u8 *context;
};

static void centauri_pm_fixture_free_netdev(void *data)
{
	free_netdev(data);
}

static struct centauri_pm_fixture *centauri_pm_fixture_alloc(struct kunit *test)
{
	struct centauri_pm_fixture *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->c = kunit_kzalloc(test, sizeof(*f->c), GFP_KERNEL);
	f->wifi = kunit_kzalloc(test, sizeof(*f->wifi), GFP_KERNEL);
	f->bar = kunit_kzalloc(test, SZ_8K, GFP_KERNEL);
	f->context = kunit_kzalloc(test, SZ_4K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, f->c);
	KUNIT_ASSERT_NOT_NULL(test, f->wifi);
	KUNIT_ASSERT_NOT_NULL(test, f->bar);
	KUNIT_ASSERT_NOT_NULL(test, f->context);

	f->netdev = alloc_etherdev(sizeof(struct centauri_wifi *));
	KUNIT_ASSERT_NOT_NULL(test, f->netdev);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, centauri_pm_fixture_free_netdev,
						  f->netdev),
			0);

	mutex_init(&f->c->boot_lock);
	spin_lock_init(&f->c->recover_lock);
	f->c->warm_reset = true;
	f->c->pm_sleeping = true;
	f->c->wifi = f->wifi;

	f->wifi->control = f->c;
	f->wifi->netdev = f->netdev;
	f->wifi->a.bar = (void __iomem *)f->bar;
	f->wifi->a.context = f->context;
	mutex_init(&f->wifi->lock);
	mutex_init(&f->wifi->fwlog_lock);
	INIT_WORK(&f->wifi->scan_work, scan_worker);
	INIT_WORK(&f->wifi->connect_work, connect_worker);
	INIT_DELAYED_WORK(&f->wifi->link_work, link_worker);
	return f;
}

static void centauri_suspend_precheck_unwedged_test(struct kunit *test)
{
	struct centauri_pm_fixture *f = centauri_pm_fixture_alloc(test);

	/* Halted Alpha fails with -EIO without wedging transport_paused. */
	f->wifi->configured = true;
	f->bar[2] = 0;
	f->bar[3] = 2;
	KUNIT_EXPECT_EQ(test, centauri_wifi_suspend_alpha(f->c), -EIO);
	KUNIT_EXPECT_FALSE(test, f->wifi->transport_paused);
	KUNIT_EXPECT_FALSE(test, f->wifi->host_sleep_sent);
	KUNIT_EXPECT_FALSE(test, f->wifi->transport_sleep_sent);
	KUNIT_EXPECT_FALSE(test, f->wifi->pm_failed);
	KUNIT_EXPECT_TRUE(test, f->c->recover_deferred);
	KUNIT_EXPECT_TRUE(test, centauri_wifi_stalled(f->c));

	/* Unconfigured station with healthy Alpha fails with -EIO and no recovery. */
	f->c->recover_deferred = false;
	f->wifi->configured = false;
	f->bar[2] = 2;
	f->bar[3] = 2;
	KUNIT_EXPECT_EQ(test, centauri_wifi_suspend_alpha(f->c), -EIO);
	KUNIT_EXPECT_FALSE(test, f->wifi->transport_paused);
	KUNIT_EXPECT_FALSE(test, f->c->recover_deferred);
}

static void centauri_suspend_host_power_fail_unwind_test(struct kunit *test)
{
	struct centauri_pm_fixture *f = centauri_pm_fixture_alloc(test);

	f->wifi->configured = true;
	f->bar[2] = 2;
	f->bar[3] = 2;
	/* Command ring full: alpha_host_power(true) returns -ENOSPC immediately. */
	put_unaligned_le16(1, f->context + 2);

	KUNIT_EXPECT_EQ(test, centauri_wifi_suspend_alpha(f->c), -ENOSPC);
	KUNIT_EXPECT_FALSE(test, f->wifi->host_sleep_sent);
	KUNIT_EXPECT_FALSE(test, f->wifi->transport_sleep_sent);
	KUNIT_EXPECT_FALSE(test, f->wifi->transport_paused);
	KUNIT_EXPECT_FALSE(test, f->wifi->pm_failed);
	KUNIT_EXPECT_TRUE(test, f->c->recover_deferred);
	KUNIT_EXPECT_TRUE(test, centauri_wifi_stalled(f->c));
}

static void centauri_suspend_transport_posted_timeout_test(struct kunit *test)
{
	struct centauri_pm_fixture *f = centauri_pm_fixture_alloc(test);
	bool posted = true;

	f->wifi->configured = true;
	f->bar[2] = 2;
	f->bar[3] = 0;

	/* Pre-post IPC stage failure leaves posted false and does not write BAR. */
	mutex_lock(&f->wifi->lock);
	KUNIT_EXPECT_EQ(test, alpha_transport_state(f->wifi, true, &posted), -EIO);
	KUNIT_EXPECT_FALSE(test, posted);
	KUNIT_EXPECT_EQ(test, f->bar[0x1024 / 4], 0U);

	/*
	 * Healthy Alpha/IPC with no sleep ack posts 3, times out with posted=true,
	 * and alpha_resume_locked() writes the inverse wake (0) before unpausing.
	 */
	f->bar[3] = 2;
	f->wifi->transport_paused = true;
	KUNIT_EXPECT_EQ(test, alpha_transport_state(f->wifi, true, &posted),
			-ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, posted);
	KUNIT_EXPECT_EQ(test, f->bar[0x1024 / 4], 3U);

	f->wifi->transport_sleep_sent = true;
	KUNIT_EXPECT_EQ(test, alpha_resume_locked(f->wifi), 0);
	mutex_unlock(&f->wifi->lock);

	KUNIT_EXPECT_EQ(test, f->bar[0x1024 / 4], 0U);
	KUNIT_EXPECT_FALSE(test, f->wifi->transport_sleep_sent);
	KUNIT_EXPECT_FALSE(test, f->wifi->transport_paused);
}

static void centauri_resume_failure_recovery_test(struct kunit *test)
{
	struct centauri_pm_fixture *f = centauri_pm_fixture_alloc(test);

	f->wifi->configured = true;
	f->wifi->transport_paused = true;
	f->wifi->host_sleep_sent = true;
	f->wifi->transport_sleep_sent = true;
	f->bar[2] = 0;
	f->bar[3] = 0;

	/* Cleanly sleeping transport is not treated as stalled yet. */
	KUNIT_EXPECT_FALSE(test, centauri_wifi_stalled(f->c));

	/* Failed wake fences rings, marks pm_failed, and arms recovery. */
	KUNIT_EXPECT_EQ(test, centauri_wifi_resume(f->c), -EIO);
	KUNIT_EXPECT_TRUE(test, f->wifi->transport_paused);
	KUNIT_EXPECT_TRUE(test, f->wifi->pm_failed);
	KUNIT_EXPECT_TRUE(test, f->c->recover_deferred);
	KUNIT_EXPECT_TRUE(test, centauri_wifi_stalled(f->c));
	KUNIT_EXPECT_EQ(test, centauri_wifi_suspend_alpha(f->c), -EBUSY);

	WRITE_ONCE(f->wifi->stopping, true);
	KUNIT_EXPECT_FALSE(test, centauri_wifi_stalled(f->c));
}

struct centauri_test_scan_state {
	struct centauri_wifi *wifi;
	struct completion started;
	bool aborted;
};

static struct centauri_test_scan_state *centauri_test_scan_ctx;

static void centauri_test_scan_worker(struct work_struct *work)
{
	struct centauri_test_scan_state *st = centauri_test_scan_ctx;
	unsigned long deadline = jiffies + msecs_to_jiffies(2000);

	complete(&st->started);
	while (!READ_ONCE(st->wifi->scan_abort) && time_before(jiffies, deadline))
		usleep_range(500, 1000);
	mutex_lock(&st->wifi->lock);
	st->aborted = READ_ONCE(st->wifi->scan_abort);
	st->wifi->scan_request = NULL;
	mutex_unlock(&st->wifi->lock);
}

static void centauri_suspend_cancels_active_scan_test(struct kunit *test)
{
	struct centauri_pm_fixture *f = centauri_pm_fixture_alloc(test);
	struct centauri_test_scan_state st = {
		.wifi = f->wifi,
	};
	struct cfg80211_scan_request dummy_req = {};

	init_completion(&st.started);
	centauri_test_scan_ctx = &st;
	INIT_WORK(&f->wifi->scan_work, centauri_test_scan_worker);
	f->wifi->configured = true;
	f->wifi->scan_request = &dummy_req;
	f->bar[2] = 0;
	f->bar[3] = 2;

	schedule_work(&f->wifi->scan_work);
	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&st.started, msecs_to_jiffies(2000)),
			0UL);

	/* Suspend aborts the scan and proceeds to the stage check (-EIO, not -EBUSY). */
	KUNIT_EXPECT_EQ(test, centauri_wifi_suspend_alpha(f->c), -EIO);
	WRITE_ONCE(f->wifi->scan_abort, true);
	cancel_work_sync(&f->wifi->scan_work);
	centauri_test_scan_ctx = NULL;

	KUNIT_EXPECT_TRUE(test, st.aborted);
	KUNIT_EXPECT_NULL(test, f->wifi->scan_request);
	KUNIT_EXPECT_FALSE(test, f->wifi->transport_paused);
}

static void centauri_connect_roam_state_test(struct kunit *test)
{
	struct centauri_wifi *wifi = kunit_kzalloc(test, sizeof(*wifi), GFP_KERNEL);
	struct wiphy *wiphy = kunit_kzalloc(test, sizeof(*wiphy) + sizeof(wifi), GFP_KERNEL);
	static const u8 prev_bssid[ETH_ALEN] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x01 };
	struct cfg80211_connect_params params = {
		.ssid = "test",
		.ssid_len = 4,
		.prev_bssid = prev_bssid,
		.auth_type = NL80211_AUTHTYPE_OPEN_SYSTEM,
	};
	bool leave = false;

	KUNIT_ASSERT_NOT_NULL(test, wifi);
	KUNIT_ASSERT_NOT_NULL(test, wiphy);
	mutex_init(&wifi->lock);
	*(struct centauri_wifi **)wiphy_priv(wiphy) = wifi;

	/* Ordinary connect while connected still returns -EALREADY. */
	KUNIT_EXPECT_EQ(test, connect_state_check(false, true, false, true,
						  false, false, false, &leave),
			-EALREADY);
	KUNIT_EXPECT_FALSE(test, leave);

	/* Roam (prev_bssid) while connected leaves the old AP first. */
	KUNIT_EXPECT_EQ(test, connect_state_check(false, true, false, true,
						  false, false, true, &leave),
			0);
	KUNIT_EXPECT_TRUE(test, leave);

	/* Roam after an async disconnect cleared connected returns -EBUSY. */
	wifi->configured = true;
	wifi->connected = false;
	KUNIT_EXPECT_EQ(test, wifi_connect(wiphy, NULL, &params), -EBUSY);

	/* Failed roam must report cfg80211_disconnected so wdev->connected clears. */
	KUNIT_EXPECT_TRUE(test, connect_needs_disconnect(true,
							 WLAN_STATUS_UNSPECIFIED_FAILURE));
	KUNIT_EXPECT_FALSE(test, connect_needs_disconnect(true,
							  WLAN_STATUS_SUCCESS));
	KUNIT_EXPECT_FALSE(test, connect_needs_disconnect(false,
							  WLAN_STATUS_UNSPECIFIED_FAILURE));
}

struct centauri_mac_fake {
	int stop_ret;
	int cfg_rets[2];
	unsigned int stop_calls;
	unsigned int cfg_calls;
	u8 last_addr[ETH_ALEN];
};

static struct centauri_mac_fake centauri_mac_fake_ctx;

static int centauri_mac_fake_stop(struct centauri_wifi *wifi)
{
	centauri_mac_fake_ctx.stop_calls++;
	return centauri_mac_fake_ctx.stop_ret;
}

static int centauri_mac_fake_configure(struct centauri_wifi *wifi,
				       const u8 *address)
{
	unsigned int idx = centauri_mac_fake_ctx.cfg_calls++;

	memcpy(centauri_mac_fake_ctx.last_addr, address, ETH_ALEN);
	return idx < ARRAY_SIZE(centauri_mac_fake_ctx.cfg_rets) ?
		centauri_mac_fake_ctx.cfg_rets[idx] : -EINVAL;
}

static void centauri_set_mac_state_test(struct kunit *test)
{
	static const u8 old_mac[ETH_ALEN] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
	static const u8 new_mac[ETH_ALEN] = { 0x02, 0xaa, 0xbb, 0xcc, 0xdd, 0xee };
	struct centauri_wifi *wifi = kunit_kzalloc(test, sizeof(*wifi), GFP_KERNEL);
	struct net_device *netdev;
	struct sockaddr addr = { .sa_family = ARPHRD_ETHER };
	int restore;

	KUNIT_ASSERT_NOT_NULL(test, wifi);
	mutex_init(&wifi->lock);
	netdev = alloc_etherdev(sizeof(wifi));
	KUNIT_ASSERT_NOT_NULL(test, netdev);
	*(struct centauri_wifi **)netdev_priv(netdev) = wifi;
	dev_addr_set(netdev, old_mac);
	memcpy(addr.sa_data, new_mac, ETH_ALEN);

	/* Paused transport must reject MAC change without clearing configured. */
	wifi->configured = true;
	wifi->transport_paused = true;
	KUNIT_EXPECT_EQ(test, net_set_mac_address(netdev, &addr), -EBUSY);
	KUNIT_EXPECT_TRUE(test, wifi->configured);
	wifi->transport_paused = false;

	/* Firmware refusal on stop leaves station configured; no restore issued. */
	centauri_mac_fake_ctx = (struct centauri_mac_fake) {
		.stop_ret = -EREMOTEIO,
	};
	KUNIT_EXPECT_EQ(test,
			station_change_mac(wifi, new_mac, old_mac, &restore,
					   centauri_mac_fake_stop,
					   centauri_mac_fake_configure),
			-EREMOTEIO);
	KUNIT_EXPECT_TRUE(test, wifi->configured);
	KUNIT_EXPECT_EQ(test, restore, 0);
	KUNIT_EXPECT_EQ(test, centauri_mac_fake_ctx.stop_calls, 1U);
	KUNIT_EXPECT_EQ(test, centauri_mac_fake_ctx.cfg_calls, 0U);

	/* Transport fault on stop clears configured and skips doomed restore. */
	centauri_mac_fake_ctx = (struct centauri_mac_fake) {
		.stop_ret = -EIO,
	};
	KUNIT_EXPECT_EQ(test,
			station_change_mac(wifi, new_mac, old_mac, &restore,
					   centauri_mac_fake_stop,
					   centauri_mac_fake_configure),
			-EIO);
	KUNIT_EXPECT_FALSE(test, wifi->configured);
	KUNIT_EXPECT_EQ(test, restore, 0);
	KUNIT_EXPECT_EQ(test, centauri_mac_fake_ctx.stop_calls, 1U);
	KUNIT_EXPECT_EQ(test, centauri_mac_fake_ctx.cfg_calls, 0U);

	/* Refusal on configure restores old MAC directly without second stop. */
	wifi->configured = true;
	centauri_mac_fake_ctx = (struct centauri_mac_fake) {
		.stop_ret = 0,
		.cfg_rets = { -EREMOTEIO, 0 },
	};
	KUNIT_EXPECT_EQ(test,
			station_change_mac(wifi, new_mac, old_mac, &restore,
					   centauri_mac_fake_stop,
					   centauri_mac_fake_configure),
			-EREMOTEIO);
	KUNIT_EXPECT_TRUE(test, wifi->configured);
	KUNIT_EXPECT_EQ(test, restore, 0);
	KUNIT_EXPECT_EQ(test, centauri_mac_fake_ctx.stop_calls, 1U);
	KUNIT_EXPECT_EQ(test, centauri_mac_fake_ctx.cfg_calls, 2U);
	KUNIT_EXPECT_MEMEQ(test, centauri_mac_fake_ctx.last_addr, old_mac, ETH_ALEN);

	/* Transport fault on configure skips restore and leaves configured false. */
	centauri_mac_fake_ctx = (struct centauri_mac_fake) {
		.stop_ret = 0,
		.cfg_rets = { -EIO, 0 },
	};
	KUNIT_EXPECT_EQ(test,
			station_change_mac(wifi, new_mac, old_mac, &restore,
					   centauri_mac_fake_stop,
					   centauri_mac_fake_configure),
			-EIO);
	KUNIT_EXPECT_FALSE(test, wifi->configured);
	KUNIT_EXPECT_EQ(test, restore, 0);
	KUNIT_EXPECT_EQ(test, centauri_mac_fake_ctx.stop_calls, 1U);
	KUNIT_EXPECT_EQ(test, centauri_mac_fake_ctx.cfg_calls, 1U);

	/* Success stops once, configures new MAC, and keeps configured true. */
	wifi->configured = true;
	centauri_mac_fake_ctx = (struct centauri_mac_fake) {
		.stop_ret = 0,
		.cfg_rets = { 0, 0 },
	};
	KUNIT_EXPECT_EQ(test,
			station_change_mac(wifi, new_mac, old_mac, &restore,
					   centauri_mac_fake_stop,
					   centauri_mac_fake_configure),
			0);
	KUNIT_EXPECT_TRUE(test, wifi->configured);
	KUNIT_EXPECT_EQ(test, restore, 0);
	KUNIT_EXPECT_EQ(test, centauri_mac_fake_ctx.stop_calls, 1U);
	KUNIT_EXPECT_EQ(test, centauri_mac_fake_ctx.cfg_calls, 1U);
	KUNIT_EXPECT_MEMEQ(test, centauri_mac_fake_ctx.last_addr, new_mac, ETH_ALEN);

	free_netdev(netdev);
}

static void centauri_deauth_request_check_test(struct kunit *test)
{
	static const u8 ap_bssid[ETH_ALEN] = { 0x74, 0xf9, 0x2c, 0x74, 0xf3, 0xde };
	static const u8 other_bssid[ETH_ALEN] = { 0x68, 0xd7, 0x9a, 0x42, 0x95, 0xac };
	struct cfg80211_deauth_request req = {
		.bssid = ap_bssid,
		.reason_code = WLAN_REASON_DEAUTH_LEAVING,
	};

	KUNIT_EXPECT_EQ(test, deauth_request_check(true, true, false, ap_bssid, &req), 0);
	KUNIT_EXPECT_EQ(test, deauth_request_check(true, false, true, ap_bssid, &req), 0);
	KUNIT_EXPECT_EQ(test, deauth_request_check(true, false, false, ap_bssid, &req),
			-ENOTCONN);
	KUNIT_EXPECT_EQ(test, deauth_request_check(true, true, false, other_bssid, &req),
			-ENOTCONN);
	KUNIT_EXPECT_EQ(test, deauth_request_check(false, true, false, ap_bssid, &req),
			-ENODEV);
	req.ie_len = 4;
	KUNIT_EXPECT_EQ(test, deauth_request_check(true, true, false, ap_bssid, &req),
			-EOPNOTSUPP);
	req.ie_len = 0;
	req.local_state_change = true;
	KUNIT_EXPECT_EQ(test, deauth_request_check(true, true, false, ap_bssid, &req),
			-EOPNOTSUPP);
}

#define CQM_LOW NL80211_CQM_RSSI_THRESHOLD_EVENT_LOW
#define CQM_HIGH NL80211_CQM_RSSI_THRESHOLD_EVENT_HIGH

static void centauri_cqm_rssi_test(struct kunit *test)
{
	s32 last = 0;

	/* No threshold, or no reading: no event. */
	KUNIT_EXPECT_EQ(test, cqm_rssi_event(0, 4, &last, -80), -1);
	KUNIT_EXPECT_EQ(test, cqm_rssi_event(-70, 4, &last, 0), -1);
	KUNIT_EXPECT_EQ(test, last, 0);

	/* The first reading reports its side of the threshold. */
	KUNIT_EXPECT_EQ(test, cqm_rssi_event(-70, 4, &last, -50), CQM_HIGH);
	KUNIT_EXPECT_EQ(test, last, -50);
	/* Still above, within or past the hysteresis: nothing new below it. */
	KUNIT_EXPECT_EQ(test, cqm_rssi_event(-70, 4, &last, -52), -1);
	KUNIT_EXPECT_EQ(test, cqm_rssi_event(-70, 4, &last, -69), -1);
	/* On the threshold: no event. */
	KUNIT_EXPECT_EQ(test, cqm_rssi_event(-70, 4, &last, -70), -1);
	/* Below it, far from the last event: LOW. */
	KUNIT_EXPECT_EQ(test, cqm_rssi_event(-70, 4, &last, -72), CQM_LOW);
	KUNIT_EXPECT_EQ(test, last, -72);
	/* Further down by no more than the hysteresis: no repeat. */
	KUNIT_EXPECT_EQ(test, cqm_rssi_event(-70, 4, &last, -76), -1);
	/* Further down by more than it: LOW again, as mac80211 sends. */
	KUNIT_EXPECT_EQ(test, cqm_rssi_event(-70, 4, &last, -77), CQM_LOW);
	KUNIT_EXPECT_EQ(test, last, -77);
	/* Back above, but within the hysteresis of the last event: none. */
	KUNIT_EXPECT_EQ(test, cqm_rssi_event(-70, 10, &last, -69), -1);
	/* Back above by more than it: HIGH. */
	KUNIT_EXPECT_EQ(test, cqm_rssi_event(-70, 4, &last, -60), CQM_HIGH);
	KUNIT_EXPECT_EQ(test, last, -60);

	/* A huge hysteresis does not wrap. */
	last = -80;
	KUNIT_EXPECT_EQ(test, cqm_rssi_event(-70, U32_MAX, &last, -10), -1);
	KUNIT_EXPECT_EQ(test, cqm_rssi_event(-70, U32_MAX, &last, -100), -1);
}

static struct kunit_case centauri_wifi_cases[] = {
	KUNIT_CASE(centauri_station_stats_len_test),
	KUNIT_CASE(centauri_connect_state_guards_test),
	KUNIT_CASE(centauri_connect_roam_state_test),
	KUNIT_CASE(centauri_deauth_request_check_test),
	KUNIT_CASE(centauri_suspend_precheck_unwedged_test),
	KUNIT_CASE(centauri_suspend_host_power_fail_unwind_test),
	KUNIT_CASE(centauri_suspend_transport_posted_timeout_test),
	KUNIT_CASE(centauri_resume_failure_recovery_test),
	KUNIT_CASE(centauri_suspend_cancels_active_scan_test),
	KUNIT_CASE(centauri_set_mac_state_test),
	KUNIT_CASE(centauri_cqm_rssi_test),
	{}
};

static struct kunit_suite centauri_wifi_suite = {
	.name = "apple-centauri-wifi",
	.test_cases = centauri_wifi_cases,
};

kunit_test_suite(centauri_wifi_suite);
