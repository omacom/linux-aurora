// SPDX-License-Identifier: GPL-2.0-only
/* Included by centauri_wifi.c to exercise the connect request checks. */
#include <kunit/test.h>
#include <linux/if_arp.h>

struct connect_case {
	const char *name;
	enum nl80211_auth_type auth_type;
	bool privacy;
	bool key;
	bool wpa;
	bool akm;
	bool cipher;
	bool group;
	bool sae_pwd;
	bool rsn;
	int expected;
};

static const struct connect_case connect_cases[] = {
	{ "open system", NL80211_AUTHTYPE_OPEN_SYSTEM, .expected = 1 },
	{ "automatic", NL80211_AUTHTYPE_AUTOMATIC, .expected = 1 },
	{ "shared key", NL80211_AUTHTYPE_SHARED_KEY, .expected = -EINVAL },
	{ "shared key with ciphers", NL80211_AUTHTYPE_SHARED_KEY,
	  .cipher = true, .group = true, .expected = -EINVAL },
	{ "sae authentication without security", NL80211_AUTHTYPE_SAE,
	  .expected = -EINVAL },
	{ "fast transition without security", NL80211_AUTHTYPE_FT,
	  .expected = -EINVAL },
	{ "privacy without ciphers", NL80211_AUTHTYPE_OPEN_SYSTEM,
	  .privacy = true, .expected = -EINVAL },
	{ "privacy, automatic", NL80211_AUTHTYPE_AUTOMATIC,
	  .privacy = true, .expected = -EINVAL },
	{ "key", NL80211_AUTHTYPE_OPEN_SYSTEM, .key = true,
	  .expected = -EINVAL },
	{ "key with ciphers", NL80211_AUTHTYPE_OPEN_SYSTEM, .privacy = true,
	  .key = true, .cipher = true, .expected = -EINVAL },
	{ "wpa versions", NL80211_AUTHTYPE_OPEN_SYSTEM, .wpa = true,
	  .expected = 0 },
	{ "akm", NL80211_AUTHTYPE_OPEN_SYSTEM, .akm = true, .expected = 0 },
	{ "pairwise cipher", NL80211_AUTHTYPE_OPEN_SYSTEM, .cipher = true,
	  .expected = 0 },
	{ "group cipher", NL80211_AUTHTYPE_AUTOMATIC, .group = true,
	  .expected = 0 },
	{ "sae password", NL80211_AUTHTYPE_SAE, .sae_pwd = true,
	  .expected = 0 },
	{ "rsn element", NL80211_AUTHTYPE_OPEN_SYSTEM, .rsn = true,
	  .expected = 0 },
	{ "wpa2 request", NL80211_AUTHTYPE_OPEN_SYSTEM, .privacy = true,
	  .wpa = true, .akm = true, .cipher = true, .group = true,
	  .rsn = true, .expected = 0 },
};

static void connect_case_desc(const struct connect_case *c, char *desc)
{
	strscpy(desc, c->name, KUNIT_PARAM_DESC_SIZE);
}

KUNIT_ARRAY_PARAM(connect_case, connect_cases, connect_case_desc);

static void connect_classify_test(struct kunit *test)
{
	const struct connect_case *c = test->param_value;
	static const u8 rsn_ie[] = { WLAN_EID_RSN, 2, 1, 0 };
	static const u8 key_byte;
	struct cfg80211_connect_params params = {
		.auth_type = c->auth_type,
		.privacy = c->privacy,
	};

	if (c->key) {
		params.key = &key_byte;
		params.key_len = 5;
	}
	if (c->wpa)
		params.crypto.wpa_versions = NL80211_WPA_VERSION_2;
	if (c->akm) {
		params.crypto.n_akm_suites = 1;
		params.crypto.akm_suites[0] = WLAN_AKM_SUITE_PSK;
	}
	if (c->cipher) {
		params.crypto.n_ciphers_pairwise = 1;
		params.crypto.ciphers_pairwise[0] = WLAN_CIPHER_SUITE_CCMP;
	}
	if (c->group)
		params.crypto.cipher_group = WLAN_CIPHER_SUITE_CCMP;
	if (c->sae_pwd) {
		params.crypto.sae_pwd = rsn_ie;
		params.crypto.sae_pwd_len = 8;
	}
	if (c->rsn) {
		params.ie = rsn_ie;
		params.ie_len = sizeof(rsn_ie);
	}
	KUNIT_EXPECT_EQ(test, connect_classify(&params), c->expected);
}

static void connect_band_test(struct kunit *test)
{
	/* A network without security has no SAE and no MFPC. */
	KUNIT_EXPECT_FALSE(test, connect_band_allowed(NL80211_BAND_6GHZ,
						      false, false));
	KUNIT_EXPECT_FALSE(test, connect_band_allowed(NL80211_BAND_6GHZ,
						      false, true));
	KUNIT_EXPECT_FALSE(test, connect_band_allowed(NL80211_BAND_6GHZ,
						      true, false));
	KUNIT_EXPECT_TRUE(test, connect_band_allowed(NL80211_BAND_6GHZ,
						     true, true));
	KUNIT_EXPECT_TRUE(test, connect_band_allowed(NL80211_BAND_5GHZ,
						     false, false));
	KUNIT_EXPECT_TRUE(test, connect_band_allowed(NL80211_BAND_2GHZ,
						     false, false));
}

static void connect_roam_state_test(struct kunit *test)
{
	bool leave = false;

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

	/* Roam while connected with an active scan still enters leave_first so scan is canceled. */
	KUNIT_EXPECT_EQ(test, connect_state_check(false, true, false, true,
						  true, false, true, &leave),
			0);
	KUNIT_EXPECT_TRUE(test, leave);

	/* Roam after async disconnect beat us returns -EBUSY so cfg80211 processes disconnect. */
	KUNIT_EXPECT_EQ(test, connect_state_check(false, true, false, false,
						  false, false, true, &leave),
			-EBUSY);
	KUNIT_EXPECT_FALSE(test, leave);

	/* Stopping or busy states reject roam cleanly. */
	KUNIT_EXPECT_EQ(test, connect_state_check(true, true, false, true,
						  false, false, true, &leave),
			-ENODEV);
	KUNIT_EXPECT_EQ(test, connect_state_check(false, true, true, true,
						  false, false, true, &leave),
			-EBUSY);
	KUNIT_EXPECT_EQ(test, connect_state_check(false, true, false, true,
						  false, true, true, &leave),
			-EBUSY);

	/* Failed roam must report cfg80211_disconnected so wdev->connected clears. */
	KUNIT_EXPECT_TRUE(test, connect_needs_disconnect(true,
							 WLAN_STATUS_UNSPECIFIED_FAILURE));
	KUNIT_EXPECT_FALSE(test, connect_needs_disconnect(true,
							  WLAN_STATUS_SUCCESS));
	KUNIT_EXPECT_FALSE(test, connect_needs_disconnect(false,
							  WLAN_STATUS_UNSPECIFIED_FAILURE));
}

struct centauri_t6050_mac_fake {
	int stop_ret;
	int cfg_rets[2];
	unsigned int stop_calls;
	unsigned int cfg_calls;
	u8 last_addr[ETH_ALEN];
};

static struct centauri_t6050_mac_fake t6050_mac_fake_ctx;

static int t6050_mac_fake_stop(struct centauri_t6050_wifi *wifi)
{
	t6050_mac_fake_ctx.stop_calls++;
	return t6050_mac_fake_ctx.stop_ret;
}

static int t6050_mac_fake_configure(struct centauri_t6050_wifi *wifi,
				    const u8 *address)
{
	unsigned int idx = t6050_mac_fake_ctx.cfg_calls++;

	memcpy(t6050_mac_fake_ctx.last_addr, address, ETH_ALEN);
	return idx < ARRAY_SIZE(t6050_mac_fake_ctx.cfg_rets) ?
		t6050_mac_fake_ctx.cfg_rets[idx] : -EINVAL;
}

static void set_mac_state_test(struct kunit *test)
{
	static const u8 old_mac[ETH_ALEN] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
	static const u8 new_mac[ETH_ALEN] = { 0x02, 0xaa, 0xbb, 0xcc, 0xdd, 0xee };
	struct centauri_t6050_wifi *wifi = kunit_kzalloc(test, sizeof(*wifi), GFP_KERNEL);
	struct net_device *netdev;
	struct sockaddr addr = { .sa_family = ARPHRD_ETHER };
	int restore;

	KUNIT_ASSERT_NOT_NULL(test, wifi);
	mutex_init(&wifi->lock);
	netdev = alloc_etherdev(sizeof(wifi));
	KUNIT_ASSERT_NOT_NULL(test, netdev);
	*(struct centauri_t6050_wifi **)netdev_priv(netdev) = wifi;
	dev_addr_set(netdev, old_mac);
	memcpy(addr.sa_data, new_mac, ETH_ALEN);

	/* Sleep/pause guards reject MAC change without clearing configured. */
	wifi->configured = true;
	wifi->transport_paused = true;
	KUNIT_EXPECT_EQ(test, net_set_mac_address(netdev, &addr), -EBUSY);
	KUNIT_EXPECT_TRUE(test, wifi->configured);
	wifi->transport_paused = false;

	wifi->host_sleep_sent = true;
	KUNIT_EXPECT_EQ(test, net_set_mac_address(netdev, &addr), -EBUSY);
	KUNIT_EXPECT_TRUE(test, wifi->configured);
	wifi->host_sleep_sent = false;

	wifi->pm_prepared = true;
	KUNIT_EXPECT_EQ(test, net_set_mac_address(netdev, &addr), -EBUSY);
	KUNIT_EXPECT_TRUE(test, wifi->configured);
	wifi->pm_prepared = false;

	wifi->command_failed = true;
	KUNIT_EXPECT_EQ(test, net_set_mac_address(netdev, &addr), -EIO);
	KUNIT_EXPECT_TRUE(test, wifi->configured);
	wifi->command_failed = false;

	/* Firmware refusal on stop leaves station configured; no restore issued. */
	t6050_mac_fake_ctx = (struct centauri_t6050_mac_fake) {
		.stop_ret = -EREMOTEIO,
	};
	KUNIT_EXPECT_EQ(test,
			station_change_mac(wifi, new_mac, old_mac, &restore,
					   t6050_mac_fake_stop,
					   t6050_mac_fake_configure),
			-EREMOTEIO);
	KUNIT_EXPECT_TRUE(test, wifi->configured);
	KUNIT_EXPECT_EQ(test, restore, 0);
	KUNIT_EXPECT_EQ(test, t6050_mac_fake_ctx.stop_calls, 1U);
	KUNIT_EXPECT_EQ(test, t6050_mac_fake_ctx.cfg_calls, 0U);

	/* Transport fault on stop clears configured and skips doomed restore. */
	t6050_mac_fake_ctx = (struct centauri_t6050_mac_fake) {
		.stop_ret = -EIO,
	};
	KUNIT_EXPECT_EQ(test,
			station_change_mac(wifi, new_mac, old_mac, &restore,
					   t6050_mac_fake_stop,
					   t6050_mac_fake_configure),
			-EIO);
	KUNIT_EXPECT_FALSE(test, wifi->configured);
	KUNIT_EXPECT_EQ(test, restore, 0);
	KUNIT_EXPECT_EQ(test, t6050_mac_fake_ctx.stop_calls, 1U);
	KUNIT_EXPECT_EQ(test, t6050_mac_fake_ctx.cfg_calls, 0U);

	/* Refusal on configure restores old MAC directly without second stop. */
	wifi->configured = true;
	t6050_mac_fake_ctx = (struct centauri_t6050_mac_fake) {
		.stop_ret = 0,
		.cfg_rets = { -EREMOTEIO, 0 },
	};
	KUNIT_EXPECT_EQ(test,
			station_change_mac(wifi, new_mac, old_mac, &restore,
					   t6050_mac_fake_stop,
					   t6050_mac_fake_configure),
			-EREMOTEIO);
	KUNIT_EXPECT_TRUE(test, wifi->configured);
	KUNIT_EXPECT_EQ(test, restore, 0);
	KUNIT_EXPECT_EQ(test, t6050_mac_fake_ctx.stop_calls, 1U);
	KUNIT_EXPECT_EQ(test, t6050_mac_fake_ctx.cfg_calls, 2U);
	KUNIT_EXPECT_MEMEQ(test, t6050_mac_fake_ctx.last_addr, old_mac, ETH_ALEN);

	/* Transport fault on configure skips restore and leaves configured false. */
	t6050_mac_fake_ctx = (struct centauri_t6050_mac_fake) {
		.stop_ret = 0,
		.cfg_rets = { -ETIMEDOUT, 0 },
	};
	KUNIT_EXPECT_EQ(test,
			station_change_mac(wifi, new_mac, old_mac, &restore,
					   t6050_mac_fake_stop,
					   t6050_mac_fake_configure),
			-ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, wifi->configured);
	KUNIT_EXPECT_EQ(test, restore, 0);
	KUNIT_EXPECT_EQ(test, t6050_mac_fake_ctx.stop_calls, 1U);
	KUNIT_EXPECT_EQ(test, t6050_mac_fake_ctx.cfg_calls, 1U);

	/* Success stops once, configures new MAC, and keeps configured true. */
	wifi->configured = true;
	t6050_mac_fake_ctx = (struct centauri_t6050_mac_fake) {
		.stop_ret = 0,
		.cfg_rets = { 0, 0 },
	};
	KUNIT_EXPECT_EQ(test,
			station_change_mac(wifi, new_mac, old_mac, &restore,
					   t6050_mac_fake_stop,
					   t6050_mac_fake_configure),
			0);
	KUNIT_EXPECT_TRUE(test, wifi->configured);
	KUNIT_EXPECT_EQ(test, restore, 0);
	KUNIT_EXPECT_EQ(test, t6050_mac_fake_ctx.stop_calls, 1U);
	KUNIT_EXPECT_EQ(test, t6050_mac_fake_ctx.cfg_calls, 1U);
	KUNIT_EXPECT_MEMEQ(test, t6050_mac_fake_ctx.last_addr, new_mac, ETH_ALEN);

	free_netdev(netdev);
}

static atomic_t s2idle_test_work_runs;

static void s2idle_test_work(struct work_struct *work)
{
	atomic_inc(&s2idle_test_work_runs);
}

static void rx_poll_recheck_test(struct kunit *test)
{
	/* Clean drain followed by new RX or TX completions must reschedule NAPI. */
	KUNIT_EXPECT_TRUE(test, rx_poll_recheck_needed(false, false, false, false, false,
						       true, true, false, false));
	KUNIT_EXPECT_TRUE(test, rx_poll_recheck_needed(false, false, false, false, false,
						       false, false, true, true));
	KUNIT_EXPECT_TRUE(test, rx_poll_recheck_needed(false, false, false, false, false,
						       true, true, true, true));

	/* Idle rings after clean drain stay complete. */
	KUNIT_EXPECT_FALSE(test, rx_poll_recheck_needed(false, false, false, false, false,
							true, false, true, false));

	/* Early-stopped drains (bad descriptor / full post ring) must not spin NAPI. */
	KUNIT_EXPECT_FALSE(test, rx_poll_recheck_needed(false, false, false, false, false,
							false, true, false, false));
	KUNIT_EXPECT_FALSE(test, rx_poll_recheck_needed(false, false, false, false, false,
							false, false, false, true));

	/* Paused, stopping, sleeping, or faulted transport must never reschedule. */
	KUNIT_EXPECT_FALSE(test, rx_poll_recheck_needed(true, false, false, false, false,
							true, true, true, true));
	KUNIT_EXPECT_FALSE(test, rx_poll_recheck_needed(false, true, false, false, false,
							true, true, true, true));
	KUNIT_EXPECT_FALSE(test, rx_poll_recheck_needed(false, false, true, false, false,
							true, true, true, true));
	KUNIT_EXPECT_FALSE(test, rx_poll_recheck_needed(false, false, false, true, false,
							true, true, true, true));
	KUNIT_EXPECT_FALSE(test, rx_poll_recheck_needed(false, false, false, false, true,
							true, true, true, true));
}

static void s2idle_resume_kick_test(struct kunit *test)
{
	struct centauri_t6050 c = {};
	struct centauri_t6050_wifi *wifi;

	KUNIT_EXPECT_TRUE(test, s2idle_resume_can_kick(true, false, false, false, false, false));
	KUNIT_EXPECT_FALSE(test, s2idle_resume_can_kick(false, false, false, false, false, false));
	KUNIT_EXPECT_FALSE(test, s2idle_resume_can_kick(true, true, false, false, false, false));
	KUNIT_EXPECT_FALSE(test, s2idle_resume_can_kick(true, false, true, false, false, false));
	KUNIT_EXPECT_FALSE(test, s2idle_resume_can_kick(true, false, false, true, false, false));
	KUNIT_EXPECT_FALSE(test, s2idle_resume_can_kick(true, false, false, false, true, false));
	KUNIT_EXPECT_FALSE(test, s2idle_resume_can_kick(true, false, false, false, false, true));

	/* NULL c->wifi is a safe no-op. */
	centauri_t6050_wifi_s2idle_resume(&c);

	wifi = kunit_kzalloc(test, sizeof(*wifi), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, wifi);
	mutex_init(&wifi->lock);
	INIT_WORK(&wifi->link_work, s2idle_test_work);
	c.wifi = wifi;

	/* Live configured Wi-Fi invalidates stale RSSI and schedules link_work. */
	atomic_set(&s2idle_test_work_runs, 0);
	wifi->configured = true;
	wifi->station_signal_valid = true;
	centauri_t6050_wifi_s2idle_resume(&c);
	flush_work(&wifi->link_work);
	KUNIT_EXPECT_FALSE(test, wifi->station_signal_valid);
	KUNIT_EXPECT_EQ(test, atomic_read(&s2idle_test_work_runs), 1);

	/* Paused or faulted state must stay quiesced across s2idle resume. */
	atomic_set(&s2idle_test_work_runs, 0);
	wifi->data_paused = true;
	wifi->station_signal_valid = true;
	centauri_t6050_wifi_s2idle_resume(&c);
	flush_work(&wifi->link_work);
	KUNIT_EXPECT_TRUE(test, wifi->station_signal_valid);
	KUNIT_EXPECT_EQ(test, atomic_read(&s2idle_test_work_runs), 0);

	wifi->data_paused = false;
	wifi->command_failed = true;
	centauri_t6050_wifi_s2idle_resume(&c);
	flush_work(&wifi->link_work);
	KUNIT_EXPECT_TRUE(test, wifi->station_signal_valid);
	KUNIT_EXPECT_EQ(test, atomic_read(&s2idle_test_work_runs), 0);
}

static void deauth_request_check_test(struct kunit *test)
{
	static const u8 ap_bssid[ETH_ALEN] = { 0x74, 0xf9, 0x2c, 0x74, 0xf3, 0xde };
	static const u8 other_bssid[ETH_ALEN] = { 0x68, 0xd7, 0x9a, 0x42, 0x95, 0xac };
	struct cfg80211_deauth_request req = {
		.bssid = ap_bssid,
		.reason_code = WLAN_REASON_DEAUTH_LEAVING,
	};

	/* Matching BSSID cancels an in-flight connect or tears down an active link. */
	KUNIT_EXPECT_EQ(test, deauth_request_check(true, true, false, ap_bssid, &req), 0);
	KUNIT_EXPECT_EQ(test, deauth_request_check(true, false, true, ap_bssid, &req), 0);

	/* Idle station or mismatched BSSID returns -ENOTCONN. */
	KUNIT_EXPECT_EQ(test, deauth_request_check(true, false, false, ap_bssid, &req),
			-ENOTCONN);
	KUNIT_EXPECT_EQ(test, deauth_request_check(true, true, false, other_bssid, &req),
			-ENOTCONN);

	/* Wrong netdev returns -ENODEV. */
	KUNIT_EXPECT_EQ(test, deauth_request_check(false, true, false, ap_bssid, &req),
			-ENODEV);

	/* Unsupported IEs and local_state_change are rejected with -EOPNOTSUPP. */
	req.ie_len = 4;
	KUNIT_EXPECT_EQ(test, deauth_request_check(true, true, false, ap_bssid, &req),
			-EOPNOTSUPP);
	req.ie_len = 0;
	req.local_state_change = true;
	KUNIT_EXPECT_EQ(test, deauth_request_check(true, true, false, ap_bssid, &req),
			-EOPNOTSUPP);
}

static struct kunit_case centauri_t6050_wifi_test_cases[] = {
	KUNIT_CASE_PARAM(connect_classify_test, connect_case_gen_params),
	KUNIT_CASE(connect_band_test),
	KUNIT_CASE(connect_roam_state_test),
	KUNIT_CASE(deauth_request_check_test),
	KUNIT_CASE(rx_poll_recheck_test),
	KUNIT_CASE(s2idle_resume_kick_test),
	KUNIT_CASE(set_mac_state_test),
	{}
};

static struct kunit_suite centauri_t6050_wifi_test_suite = {
	.name = "centauri_t6050_wifi",
	.test_cases = centauri_t6050_wifi_test_cases,
};

kunit_test_suite(centauri_t6050_wifi_test_suite);
