// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/etherdevice.h>
#include <linux/ethtool.h>
#include <linux/ieee80211.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/rtnetlink.h>
#include <linux/seq_file.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <net/cfg80211.h>
#include <net/regulatory.h>
#include <net/sock.h>
#include "centauri_t6050.h"

#define CR_BASE 0x100000
#define TR_BASE 0x400000
#define RING_SPAN 0x20000
#define TX_BUFFER 0x600000
#define BUFFER_SIZE 2048
#define REPLY_SIZE (BUFFER_SIZE - 24)
/* The band plan: 2.4 GHz 1-14, 5 GHz 36-64, 100-144 and 149-177, 6 GHz 1-233. */
#define CEN_CHANNELS (14 + 28 + 59)

#define DATA_RX_BUFFER SZ_16M
#define DATA_TX_BUFFER (SZ_16M + SZ_8M)
#define DATA_RX_SLOTS 2048
#define DATA_TX_SLOTS 2048
/*
 * Frames waiting for a ring slot, and frames the firmware holds until it
 * reports them sent. Both queues are first-in first-out and shared by every
 * flow, so what does not fit waits in the qdisc instead, where it is
 * scheduled per flow. 512 frames are about 25 ms at ~240 Mbit/s; the ring
 * itself holds 2047 (about 100 ms).
 */
#define DATA_TX_QUEUE_LIMIT 128
#define DATA_TX_INFLIGHT_MAX 512
/*
 * TCP sizes its bursts, its small-queue budget and (BBR) the extra
 * congestion window it allows for them at 1 ms of its pacing rate (shift
 * 10). Aggregation on a shared Wi-Fi channel wants more: mac80211 sets 8 ms
 * (shift 7) on every socket it transmits for, and so does this driver.
 */
#define DATA_TX_PACING_SHIFT 7
/*
 * The MSI vectors data_ring_open() gives the data rings: TX ring 25 and its
 * completion ring 76 signal on one, the RX rings 12, 14 and 15 on the other.
 */
#define DATA_TX_VECTOR 3
#define DATA_RX_VECTOR 8

static_assert(DATA_TX_BUFFER >=
	      CEN_ALPHA_SCRATCH_OFFSET + CEN_ALPHA_SCRATCH_SIZE);
static_assert(DATA_RX_BUFFER >=
	      CEN_ALPHA_SCRATCH_OFFSET + CEN_ALPHA_SCRATCH_SIZE);
static_assert(DATA_RX_BUFFER + DATA_RX_SLOTS * 4096 <= DATA_TX_BUFFER);
static_assert(DATA_TX_BUFFER + DATA_TX_SLOTS * BUFFER_SIZE <=
	      CEN_ALPHA_WINDOW_SIZE);

static bool host_setup = true;
module_param(host_setup, bool, 0644);
MODULE_PARM_DESC(host_setup,
		 "Before a join, tell the firmware the host is awake (command 6) and apply the reference TX defaults (commands 43 and 52); 1 = on (default)");

/* What the firmware statistics said for the current association. */
struct centauri_t6050_station_stats {
	bool session_valid;
	unsigned long session;
	unsigned long counters_at, beacon_at, tx_info_at, phy_dump_at;
	unsigned long noise_at;
	u32 tx_retrans, tx_retrans_base, tx_fail, tx_fail_base;
	bool tx_retrans_valid, tx_retrans_base_valid;
	bool tx_fail_valid, tx_fail_base_valid;
	u32 chip_tx_rate_kbps, rx_rate_kbps;
	bool chip_tx_rate_valid, rx_rate_valid;
	u32 beacon_rx, beacon_rx_base;
	bool beacon_valid, beacon_base_valid;
	struct rate_info tx_rate;
	bool tx_rate_valid;
	s8 chain_signal[2];
	u8 chains;
	s8 noise, phy_noise;
	bool noise_valid, phy_noise_valid;
};

/* A command reply is separate from the uncorrelated disconnect event. */
struct centauri_wifi_disconnect_receipt {
	bool seen, stopping_skip, submitted, replied, waited;
	u16 status;
	u32 reply_command;
	int command_error, error;
};

/*
 * One data direction's frames since start, for the power save guard. A window
 * counted under another ps_gen (gen) starts over.
 */
struct centauri_wifi_ps_window {
	unsigned long start, last_unicast;
	unsigned int frames, gen;
};

struct centauri_t6050_wifi {
	struct centauri_t6050 *control;
	struct cen_alpha_resources a;
	struct wiphy *wiphy;
	struct wireless_dev wdev;
	struct net_device *netdev;
	struct work_struct scan_work;
	struct work_struct connect_work;
	struct work_struct link_work;
	bool irq_ready;
	struct cfg80211_scan_request *scan_request;
	/* Serializes firmware commands and the control and event rings. */
	struct mutex lock;

	u16 main_head, command_head, sequence;
	u32 rx_seen[5];
	u16 rx_next[5], rx_head[5];
	u16 reply_sequence, reply_status, reply_capture;
	u32 reply_command, channels_seen, scans_done, beacons_seen;
	bool reply_valid, registered, configured;
	u8 *reply_buffer;
	size_t reply_capacity, reply_size;
	bool stopping, command_failed, stage_fault_logged;
	bool tx_paused, transport_paused, host_sleep_sent, transport_sleep_sent;
	bool regulatory_deferred;
	u8 country_deferred[3];
	bool host_events_fallback_logged;
	bool scan_abort, connect_abort;
	u8 scan_sequence;
	bool connecting, connected, connect_event, disconnect_event;
	bool disconnect_pending, connect_open, roam_moving;
	/* PM callbacks and the normal disconnect producer serialize on lock. */
	bool pm_prepared, pm_wowlan_armed;
	struct centauri_wifi_disconnect_receipt pm_disconnect;
	u16 connect_status, scan_status, disconnect_status;
	struct ieee80211_channel *connect_channel;
	u8 bssid[ETH_ALEN], connect_payload[1024], request_ie[256];
	u8 ssid[IEEE80211_MAX_SSID_LEN];
	size_t connect_size, request_ie_size, ssid_len;
	/*
	 * The data rings run outside wifi->lock, so that a frame never waits
	 * for a firmware command: frames go out from net_transmit() and come
	 * in from rx_napi, whose poll also takes the TX completions.
	 *
	 * Lock order: wifi->lock, then data_tx_lock or data_rx_lock. The two
	 * data locks never nest, and wifi->lock is never taken under either.
	 * data_tx_queue.lock nests inside data_tx_lock, which nests inside the
	 * stack's TX queue lock (net_transmit()). Hard interrupts take
	 * none of them; process context takes the data locks with bottom
	 * halves off.
	 *
	 * data_rx_lock: RX post ring 12, RX completion ring 15 and data_rx_*.
	 * data_tx_lock: TX ring 25, TX completion ring 76, data_tx_queue and
	 * the other data_tx_* fields.
	 */
	spinlock_t data_rx_lock, data_tx_lock;
	/*
	 * Set while no data path may touch the rings (see data_quiesce()).
	 * Written under wifi->lock.
	 */
	bool data_paused;
	/* rx_napi is enabled: the poll owns RX, not the link worker. */
	bool rx_napi_on;
	/*
	 * The Linux interrupts of DATA_TX_VECTOR and DATA_RX_VECTOR, or 0.
	 * Set before irq_ready and not changed after it.
	 */
	int data_irq[2];
	/* Ring 25 or 76 moved and the TX doorbell is still owed. */
	bool data_tx_doorbell;
	u32 data_rx_received, data_rx_reposted, data_rx_bad;
	struct sk_buff_head data_tx_queue;
	u16 data_tx_length[DATA_TX_SLOTS];
	bool data_tx_busy[DATA_TX_SLOTS];
	u32 data_tx_submitted, data_tx_completed, data_tx_failed;
	u32 data_tx_coalesced, data_tx_bad;
	u32 data_tx_capped, data_tx_cap_bypassed;
	unsigned long data_tx_completed_at;
	s8 station_signal;
	bool station_signal_valid;
	unsigned long station_signal_at, connected_at;
	struct net_device_stats station_start;
	/*
	 * The firmware's statistics (command 0xb0001), for the station and
	 * survey dumps. A query the firmware refuses is not sent again
	 * (stats_off, by statistics bit); none is sent after the firmware
	 * took one and gave no reply (stats_absent).
	 */
	bool command_probe, stats_absent;
	u64 stats_off, stats_off_slice2, stats_bad_logged;
	u8 stats_reply[REPLY_SIZE];
	struct centauri_t6050_station_stats st;
	u32 data_rings_open;
	bool data_failed;
	/* Sent once per firmware boot, before the first join (host_setup). */
	bool host_awake_sent;
	u8 tx_defaults_applied;
	struct ieee80211_supported_band bands[3];
	struct ieee80211_channel channels[CEN_CHANNELS];
	/* The station's HE and EHT capabilities per band: 2.4, 5 and 6 GHz. */
	struct ieee80211_sband_iftype_data iftype_data[3];
	/* The firmware's own reports, read at bring-up (system commands 19 and 8). */
	u8 hw_channels[REPLY_SIZE], system_caps[REPLY_SIZE];
	struct debugfs_blob_wrapper hw_channels_blob, system_caps_blob;
	u8 link_status[REPLY_SIZE];
	/* The ESS whose 6 GHz BSSes are not reported: see join_avoid_6ghz(). */
	bool avoid_valid;
	u8 avoid_ssid[IEEE80211_MAX_SSID_LEN];
	size_t avoid_ssid_len;
	unsigned long avoid_until;
	/* Drains the data RX ring into GRO and reaps the TX completions. */
	struct napi_struct rx_napi;
	/*
	 * Power save as cfg80211 last set it (command 7), and whether ps_work
	 * holds it off for a burst of traffic. Written under wifi->lock.
	 */
	bool ps_user, ps_suppressed;
	/* Activity flags published by ps_note() for ps_worker(). */
	atomic_t ps_pending;
	/*
	 * Changes, under wifi->lock, whenever cfg80211 changes power save or a
	 * connect ends: a hold ps_work started (ps_hold_gen), or frames a
	 * window counted, under another value are stale.
	 */
	unsigned int ps_gen, ps_hold_gen;
	/* Frames seen in the current window, under data_rx_lock and data_tx_lock. */
	struct centauri_wifi_ps_window ps_rx, ps_tx;
	/* Last traffic sample and the current hold deadline, under wifi->lock. */
	unsigned long ps_frames, ps_sampled_at, ps_until;
	bool ps_long_hold; /* Only volume holds allow rate-based renewal. */
	struct delayed_work ps_work;
};

static int query_link_status(struct centauri_t6050_wifi *wifi);
static int wifi_roam_disconnect(struct wiphy *wiphy, struct net_device *netdev);
static int roam_leave_locked(struct centauri_t6050_wifi *wifi,
			     struct net_device *netdev);

static const u32 rx_buffer[5] = { 0, 0, 0x620000, 0x680000, 0x700000 };
static const u16 ring_size[5] = { 0, 64, 192, 96, 192 };
static const struct {
	enum nl80211_band band;
	u8 first, last, step;
} band_plan[] = {
	{ NL80211_BAND_2GHZ, 1, 14, 1 },    { NL80211_BAND_5GHZ, 36, 64, 4 },
	{ NL80211_BAND_5GHZ, 100, 144, 4 }, { NL80211_BAND_5GHZ, 149, 177, 4 },
	{ NL80211_BAND_6GHZ, 1, 233, 4 },
};
static struct ieee80211_rate rates[] = {
	{ .bitrate = 10 },  { .bitrate = 20 },	{ .bitrate = 55 },
	{ .bitrate = 110 }, { .bitrate = 60 },	{ .bitrate = 90 },
	{ .bitrate = 120 }, { .bitrate = 180 }, { .bitrate = 240 },
	{ .bitrate = 360 }, { .bitrate = 480 }, { .bitrate = 540 },
};

static const u32 akm_suites[] = { WLAN_AKM_SUITE_PSK, WLAN_AKM_SUITE_SAE };

static const u32 cipher_suites[] = {
	WLAN_CIPHER_SUITE_CCMP,
	WLAN_CIPHER_SUITE_AES_CMAC,
};

/* The firmware's band numbers: 0 is 2.4 GHz, 1 is 5 GHz, 2 is 6 GHz. */
static int firmware_band(enum nl80211_band band)
{
	switch (band) {
	case NL80211_BAND_2GHZ:
		return 0;
	case NL80211_BAND_5GHZ:
		return 1;
	case NL80211_BAND_6GHZ:
		return 2;
	default:
		return -EOPNOTSUPP;
	}
}

static u16 index_read(struct centauri_t6050_wifi *wifi, unsigned int array,
		      unsigned int index)
{
	return le16_to_cpu(READ_ONCE(*(
		__le16 *)(wifi->a.context + wifi->a.index[array] + 2 * index)));
}

static void index_write(struct centauri_t6050_wifi *wifi, unsigned int array,
			unsigned int index, u16 value)
{
	WRITE_ONCE(
		*(__le16 *)(wifi->a.context + wifi->a.index[array] + 2 * index),
		cpu_to_le16(value));
}

static void completions(struct centauri_t6050_wifi *wifi)
{
	unsigned int vector;

	for (vector = 0; vector <= 4; vector++)
		index_write(wifi, 2, vector, index_read(wifi, 0, vector));
	dma_wmb();
}

static int alpha_message(struct centauri_t6050_wifi *wifi, const void *message,
			 size_t size)
{
	u16 head = wifi->main_head;
	u8 *descriptor;
	unsigned long deadline = jiffies + msecs_to_jiffies(2000);

	if (head >= 15 || size > 512)
		return -ENOSPC;
	memcpy(wifi->a.messages + (head + 1) * 512, message, size);
	descriptor = wifi->a.context + wifi->a.mtr + 16 * head;
	put_unaligned_le32(1 | (size << 8), descriptor);
	put_unaligned_le64(wifi->a.messages_dma + (head + 1) * 512,
			   descriptor + 4);
	put_unaligned_le32(head + 1, descriptor + 12);
	index_write(wifi, 3, 0, head + 1);
	if (head)
		index_write(wifi, 3, 8, head + 1);
	dma_wmb();
	wifi->main_head++;
	writel(1, wifi->a.bar + 0x1004);
	do {
		if (readl(wifi->a.bar + 8) != 2)
			return -EIO;
		if (index_read(wifi, 1, 0) >= head + 1) {
			dma_rmb();
			completions(wifi);
			return 0;
		}
		usleep_range(100, 200);
	} while (time_before(jiffies, deadline));
	return -ETIMEDOUT;
}

static int open_pair(struct centauri_t6050_wifi *wifi, u16 id)
{
	u8 cr[0x2c] = { 2 }, tr[0x34] = { 1 };
	int ret;

	put_unaligned_le32(id | (id << 16), cr + 4);
	put_unaligned_le64(wifi->a.window_dma + CR_BASE + (id - 1) * RING_SPAN,
			   cr + 8);
	put_unaligned_le16(1024, cr + 0x10);
	put_unaligned_le16(0xffff, cr + 0x12);
	ret = alpha_message(wifi, cr, sizeof(cr));
	if (ret)
		return ret;
	put_unaligned_le32(id | (id << 16), tr + 4);
	put_unaligned_le64(wifi->a.window_dma + TR_BASE + (id - 1) * RING_SPAN,
			   tr + 8);
	put_unaligned_le64(~0ULL, tr + 0x10);
	put_unaligned_le16(ring_size[id], tr + 0x18);
	put_unaligned_le16(id, tr + 0x1a);
	put_unaligned_le16(id, tr + 0x1c);
	put_unaligned_le16(0x40, tr + 0x1e);
	put_unaligned_le16(2, tr + 0x24);
	return alpha_message(wifi, tr, sizeof(tr));
}

/* Whether a BSS of this SSID on channel is one of those not reported. */
static bool avoided(struct centauri_t6050_wifi *wifi,
		    const struct ieee80211_channel *channel, const u8 *ssid,
		    size_t ssid_len)
{
	if (!wifi->avoid_valid)
		return false;
	if (time_after(jiffies, wifi->avoid_until)) {
		wifi->avoid_valid = false;
		return false;
	}
	return channel->band == NL80211_BAND_6GHZ &&
	       ssid_len == wifi->avoid_ssid_len &&
	       !memcmp(ssid, wifi->avoid_ssid, ssid_len);
}

/*
 * The skip-th entry of the avoided network's 6 GHz BSSes that may go, and how
 * many there are. An entry may not go when its set holds @keep, or a BSS of
 * @cur_ssid: the network being joined or used, when that is not the avoided
 * one.
 */
struct avoid_find {
	struct centauri_t6050_wifi *wifi;
	const u8 *keep, *cur_ssid;
	size_t cur_ssid_len;
	unsigned int skip, count;
	u8 bssid[ETH_ALEN];
	struct ieee80211_channel *channel;
};

/* Whether @bss is one to keep. Under cfg80211's BSS lock. */
static bool avoid_keep_bss(const struct avoid_find *find,
			   struct cfg80211_bss *bss)
{
	const struct element *ssid;
	bool same;

	if (find->keep && ether_addr_equal(bss->bssid, find->keep))
		return true;
	if (!find->cur_ssid)
		return false;
	rcu_read_lock();
	ssid = ieee80211_bss_get_elem(bss, WLAN_EID_SSID);
	same = ssid && ssid->datalen == find->cur_ssid_len &&
	       !memcmp(ssid->data, find->cur_ssid, find->cur_ssid_len);
	rcu_read_unlock();
	return same;
}

/*
 * Whether @bss's set holds a BSS to keep: the beacon's own BSS and those of
 * its multiple-BSSID element, which cfg80211 unlinks together.
 */
static bool avoid_keep_set(const struct avoid_find *find,
			   struct cfg80211_bss *bss)
{
	struct cfg80211_bss *set = bss->transmitted_bss ?: bss, *member;

	if (avoid_keep_bss(find, set))
		return true;
	list_for_each_entry(member, &set->nontrans_list, nontrans_list)
		if (avoid_keep_bss(find, member))
			return true;
	return false;
}

/* Called for every BSS entry, under cfg80211's BSS lock. */
static void avoid_find_one(struct wiphy *wiphy, struct cfg80211_bss *bss,
			   void *data)
{
	struct avoid_find *find = data;
	const struct element *ssid;
	bool same;

	rcu_read_lock();
	ssid = ieee80211_bss_get_elem(bss, WLAN_EID_SSID);
	same = ssid && avoided(find->wifi, bss->channel, ssid->data,
			       ssid->datalen);
	rcu_read_unlock();
	if (!same || avoid_keep_set(find, bss))
		return;
	if (find->count++ == find->skip) {
		ether_addr_copy(find->bssid, bss->bssid);
		find->channel = bss->channel;
	}
}

/*
 * Unlink the avoided network's 6 GHz BSSes but @keep. cfg80211 keeps the
 * networks one beacon describes, its own and those of its multiple-BSSID
 * element, as one set, and unlinking any of them unlinks the set. So an
 * entry whose set holds @keep, or a BSS of the network being joined or used
 * (unless that is the avoided one), stays, and the others go with their
 * sets. The iterator may not unlink, so each pass looks up one entry and
 * unlinks it; one that cfg80211 does not return or unlink is passed over,
 * with one more walk to find the entry after it. Each entry the first walk
 * found gets one pass.
 *
 * This runs after every 6 GHz beacon while the window is open: one walk of
 * the whole BSS list under cfg80211's BSS lock, with bottom halves off, plus
 * one more walk for each entry it unlinks or passes over.
 */
static void avoid_unlink(struct centauri_t6050_wifi *wifi, const u8 *keep)
{
	struct avoid_find find = { .wifi = wifi, .keep = keep };
	struct cfg80211_bss *bss;
	unsigned int passes, count;

	if ((wifi->connecting || wifi->connected) && wifi->ssid_len &&
	    !(wifi->ssid_len == wifi->avoid_ssid_len &&
	      !memcmp(wifi->ssid, wifi->avoid_ssid, wifi->ssid_len))) {
		find.cur_ssid = wifi->ssid;
		find.cur_ssid_len = wifi->ssid_len;
	}
	cfg80211_bss_iter(wifi->wiphy, NULL, avoid_find_one, &find);
	for (passes = find.count; passes && find.skip < find.count; passes--) {
		count = find.count;
		bss = cfg80211_get_bss(wifi->wiphy, find.channel, find.bssid,
				       wifi->avoid_ssid, wifi->avoid_ssid_len,
				       IEEE80211_BSS_TYPE_ANY,
				       IEEE80211_PRIVACY_ANY);
		if (bss) {
			cfg80211_unlink_bss(wifi->wiphy, bss);
			cfg80211_put_bss(wifi->wiphy, bss);
		}
		find.count = 0;
		cfg80211_bss_iter(wifi->wiphy, NULL, avoid_find_one, &find);
		if (find.count < count)
			continue;
		/* Not unlinked: pass it over and look up the entry after it. */
		find.skip++;
		find.count = 0;
		cfg80211_bss_iter(wifi->wiphy, NULL, avoid_find_one, &find);
	}
}

static void report_beacon(struct centauri_t6050_wifi *wifi, const u8 *payload,
			  size_t size)
{
	const u8 *frame, *ie, *end;
	struct ieee80211_channel *channel;
	struct cfg80211_bss *bss;
	u16 frame_size;
	int number = 0, frequency, signal;
	enum nl80211_band band = NL80211_BAND_2GHZ;

	if (!wifi->registered || size < 0x60 + 36)
		return;

	frame_size = size - 0x60;
	frame = payload + 0x60;
	if (!ieee80211_is_beacon(*(__le16 *)frame) &&
	    !ieee80211_is_probe_resp(*(__le16 *)frame))
		return;
	end = frame + frame_size;
	for (ie = frame + 36; ie + 2 <= end && ie + 2 + ie[1] <= end;
	     ie += 2 + ie[1]) {
		if ((ie[0] == WLAN_EID_DS_PARAMS ||
		     ie[0] == WLAN_EID_HT_OPERATION) &&
		    ie[1]) {
			number = ie[2];
			band = number <= 14 ? NL80211_BAND_2GHZ :
					      NL80211_BAND_5GHZ;
		} else if (ie[0] == WLAN_EID_EXTENSION && ie[1] > 1 &&
			   ie[2] == WLAN_EID_EXT_HE_OPERATION &&
			   ie[1] - 1 >= sizeof(struct ieee80211_he_operation) &&
			   ie[1] >= ieee80211_he_oper_size(ie + 3)) {
			/* 6 GHz beacons carry neither: the HE operation names the channel. */
			const struct ieee80211_he_6ghz_oper *oper =
				ieee80211_he_6ghz_oper((const void *)(ie + 3));

			if (oper && !number) {
				number = oper->primary;
				band = NL80211_BAND_6GHZ;
			}
		}
	}
	if (!number)
		return;
	frequency = ieee80211_channel_to_frequency(number, band);
	channel = ieee80211_get_channel(wifi->wiphy, frequency);
	if (!channel || channel->flags & IEEE80211_CHAN_DISABLED)
		return;
	signal = max_t(s8, payload[0x16], payload[0x17]);
	if (signal >= 0 || signal < -127)
		signal = -95;
	bss = cfg80211_inform_bss_frame(wifi->wiphy, channel,
					(struct ieee80211_mgmt *)frame,
					frame_size, signal * 100, GFP_KERNEL);
	if (bss) {
		wifi->beacons_seen++;
		cfg80211_put_bss(wifi->wiphy, bss);
		if (channel->band == NL80211_BAND_6GHZ && wifi->avoid_valid)
			avoid_unlink(wifi, wifi->connecting || wifi->connected ?
						   wifi->bssid : NULL);
	}
}

static void post_receive(struct centauri_t6050_wifi *wifi, unsigned int ring,
			 u16 slot)
{
	u8 *descriptor =
		wifi->a.window + TR_BASE + (ring - 1) * RING_SPAN + slot * 16;
	u32 offset = rx_buffer[ring] + slot * BUFFER_SIZE;

	memset(wifi->a.window + offset, 0, BUFFER_SIZE);
	put_unaligned_le32(1 | (BUFFER_SIZE << 8), descriptor);
	put_unaligned_le64(wifi->a.window_dma + offset, descriptor + 4);
	put_unaligned_le32(slot + 1, descriptor + 12);
}

static bool data_rx_frame(const u8 *packet, unsigned int capacity,
			  unsigned int length, u32 footer, unsigned int *offset,
			  unsigned int *frame_length)
{
	unsigned int padding = (footer >> 12) & 15;

	if (!(footer & BIT(7)))
		return false;
	if (length < padding + ETH_HLEN || length > capacity)
		return false;
	if (footer & BIT(24)) {
		if (capacity < 4)
			return false;
		*offset = get_unaligned_le16(packet + 2);
	} else {
		*offset = padding;
	}
	*frame_length = length - padding;
	return *offset <= capacity && *frame_length <= capacity - *offset;
}

/*
 * Whether a data path may touch the rings of @bit in data_rings_open: the
 * transport is up and nothing is taking it down. Called with the ring's data
 * lock held, so that data_quiesce() waits for the caller. A data interrupt
 * does not wake the link worker, so when the firmware has stopped while
 * nothing took the transport down, wake it here to report the fault.
 */
static bool data_ready(struct centauri_t6050_wifi *wifi, unsigned int bit)
{
	if (READ_ONCE(wifi->data_paused) || READ_ONCE(wifi->stopping) ||
	    READ_ONCE(wifi->transport_paused) ||
	    READ_ONCE(wifi->host_sleep_sent) ||
	    !(READ_ONCE(wifi->data_rings_open) & BIT(bit)))
		return false;
	if (readl(wifi->a.bar + 8) == 2)
		return true;
	if (!READ_ONCE(wifi->command_failed))
		schedule_work(&wifi->link_work);
	return false;
}

static void ps_note(struct centauri_t6050_wifi *wifi,
		    struct centauri_wifi_ps_window *window, unsigned int frames,
		    bool unicast);

/*
 * Take up to @budget frames off the data RX completion ring and post their
 * buffers back. With @napi the frames go to @frames for GRO; without (the
 * interface is down) they are dropped. Caller holds data_rx_lock.
 */
static int data_rx_collect(struct centauri_t6050_wifi *wifi,
			   struct napi_struct *napi, int budget,
			   struct sk_buff_head *frames, bool *drained)
{
	u16 head, tail, post;
	int processed = 0;
	bool deliver, stopped_early = false, unicast = false;

	if (drained)
		*drained = false;
	lockdep_assert_held(&wifi->data_rx_lock);
	if (budget <= 0 || !data_ready(wifi, 4))
		return 0;
	head = index_read(wifi, 0, 207);
	tail = index_read(wifi, 2, 207);
	post = index_read(wifi, 3, 12);
	if (head >= DATA_RX_SLOTS || tail >= DATA_RX_SLOTS ||
	    post >= DATA_RX_SLOTS) {
		wifi->data_rx_bad++;
		return 0;
	}
	deliver = napi && READ_ONCE(wifi->connected) &&
		  netif_running(wifi->netdev);
	dma_rmb();
	while (tail != head && processed < budget) {
		u8 *completion = wifi->a.window + 0x240000 + tail * 32;
		u32 header = get_unaligned_le32(completion);
		u32 info = get_unaligned_le32(completion + 4);
		u16 cookie = info & 0xffff, length = info >> 16;
		u16 next = (post + 1) % DATA_RX_SLOTS;
		u8 *packet, *descriptor;
		u32 buffer;

		if ((header >> 16) != 12 || !cookie ||
		    cookie > (DATA_RX_SLOTS - 1) || length > 4096 ||
		    get_unaligned_le32(completion + 8)) {
			wifi->data_rx_bad++;
			stopped_early = true;
			break;
		}

		if (next == index_read(wifi, 1, 12)) {
			stopped_early = true;
			break;
		}
		buffer = DATA_RX_BUFFER + (cookie - 1) * 4096;
		packet = wifi->a.window + buffer;

		wifi->data_rx_received++;
		if (deliver) {
			u32 footer = get_unaligned_le32(completion + 12);
			unsigned int offset, frame_length;
			struct sk_buff *skb = NULL;

			if (data_rx_frame(packet, 4096, length, footer, &offset,
					  &frame_length))
				skb = napi_alloc_skb(napi, frame_length);
			if (skb) {
				skb_put_data(skb, packet + offset,
					     frame_length);
				skb->protocol =
					eth_type_trans(skb, wifi->netdev);
				if (skb->pkt_type == PACKET_HOST)
					unicast = true;
				skb->ip_summed = CHECKSUM_NONE;
				wifi->netdev->stats.rx_packets++;
				wifi->netdev->stats.rx_bytes += frame_length;
				__skb_queue_tail(frames, skb);
			} else {
				wifi->netdev->stats.rx_dropped++;
			}
		} else {
			wifi->netdev->stats.rx_dropped++;
		}
		descriptor = wifi->a.window + 0x520000 + post * 16;
		put_unaligned_le32(1 | (4096 << 8), descriptor);
		put_unaligned_le64(wifi->a.window_dma + buffer, descriptor + 4);
		put_unaligned_le32(cookie, descriptor + 12);
		wifi->data_rx_reposted++;
		tail = (tail + 1) % DATA_RX_SLOTS;
		post = next;
		processed++;
	}
	if (processed) {
		dma_wmb();
		index_write(wifi, 2, 207, tail);
		index_write(wifi, 3, 12, post);
		dma_wmb();
		writel(1, wifi->a.bar + 0x1050);
	}
	if (drained && !stopped_early && tail == head)
		*drained = true;
	if (napi && processed)
		ps_note(wifi, &wifi->ps_rx, processed, unicast);
	return processed;
}

/* Whether the data RX completion ring holds frames; a hint, without a lock. */
static bool data_rx_pending(struct centauri_t6050_wifi *wifi)
{
	return (READ_ONCE(wifi->data_rings_open) & BIT(4)) &&
	       index_read(wifi, 0, 207) != index_read(wifi, 2, 207);
}

/* Whether the data TX completion ring holds entries; a hint, without a lock. */
static bool data_tx_pending(struct centauri_t6050_wifi *wifi)
{
	return (READ_ONCE(wifi->data_rings_open) & BIT(5)) &&
	       index_read(wifi, 0, 192) != index_read(wifi, 2, 192);
}

static bool data_tx_completion_span(u16 cookie, u16 wire_count, u8 flags,
				    unsigned int *first, u16 *count)
{
	bool counted = (flags & BIT(0)) || (flags & 0x0e) == 8;

	if (!cookie || cookie > DATA_TX_SLOTS || counted != !!wire_count ||
	    wire_count >= DATA_TX_SLOTS)
		return false;
	*count = counted ? wire_count : 1;
	*first = (cookie + DATA_TX_SLOTS - *count) % DATA_TX_SLOTS;
	return true;
}

/*
 * Whether a TX path may post frames now: not once a disconnect event is in,
 * even before the link worker takes the link down. The next connect clears
 * the event.
 */
static bool data_tx_open(struct centauri_t6050_wifi *wifi)
{
	return READ_ONCE(wifi->connected) && !READ_ONCE(wifi->stopping) &&
	       !READ_ONCE(wifi->tx_paused) &&
	       !READ_ONCE(wifi->command_failed) &&
	       !READ_ONCE(wifi->disconnect_event) &&
	       netif_running(wifi->netdev);
}

/*
 * Ring the TX doorbell if a ring moved since the last one. Caller holds
 * data_tx_lock and has seen the transport take it (data_ready()).
 */
static void data_tx_ring(struct centauri_t6050_wifi *wifi)
{
	lockdep_assert_held(&wifi->data_tx_lock);
	if (!wifi->data_tx_doorbell)
		return;
	wifi->data_tx_doorbell = false;
	dma_wmb();
	writel(1, wifi->a.bar + 0x1030);
}

/*
 * Ring a doorbell a TX batch still owes. One owed while the transport cannot
 * take it (a fault, a stop, a pause) is dropped. Caller holds data_tx_lock.
 */
static void data_tx_doorbell(struct centauri_t6050_wifi *wifi)
{
	if (wifi->data_tx_doorbell &&
	    (READ_ONCE(wifi->command_failed) || !data_ready(wifi, 5)))
		wifi->data_tx_doorbell = false;
	data_tx_ring(wifi);
}

/*
 * Reap the TX completions, then post the queued frames that fit. With @defer
 * the doorbell waits for the next run, which the stack promises when it says
 * more frames follow (netdev_xmit_more()). Caller holds data_tx_lock. Every
 * step is a memory or MMIO access; nothing here sleeps.
 */
static void data_tx_run(struct centauri_t6050_wifi *wifi, bool defer,
			bool *drained)
{
	u16 head, tail, post;
	unsigned int budget = DATA_TX_SLOTS;
	bool posted = false, completed = false, stopped_early = false;

	if (drained)
		*drained = false;
	lockdep_assert_held(&wifi->data_tx_lock);
	if (READ_ONCE(wifi->command_failed) || !data_ready(wifi, 5))
		return;
	head = index_read(wifi, 0, 192);
	tail = index_read(wifi, 2, 192);
	post = index_read(wifi, 3, 25);
	if (head >= 2048 || tail >= 2048 || post >= DATA_TX_SLOTS)
		return;
	dma_rmb();
	while (tail != head && budget--) {
		u8 *entry = wifi->a.window + 0x200000 + tail * 32;
		u16 ring = get_unaligned_le32(entry) >> 16;
		u16 cookie = get_unaligned_le16(entry + 4);
		u16 count = get_unaligned_le16(entry + 9);
		u8 status = entry[12];

		if (ring == 25) {
			unsigned int first, i;

			if (!data_tx_completion_span(cookie, count, entry[1],
						     &first, &count)) {
				wifi->data_tx_bad++;
				stopped_early = true;
				break;
			}
			for (i = 0; i < count; i++)
				if (!wifi->data_tx_busy[(first + i) %
							DATA_TX_SLOTS])
					break;
			if (i != count) {
				wifi->data_tx_bad++;
				stopped_early = true;
				break;
			}
			if (count > 1)
				wifi->data_tx_coalesced++;
			wifi->data_tx_completed_at = jiffies;
			for (i = 0; i < count; i++) {
				unsigned int slot = (first + i) % DATA_TX_SLOTS;

				wifi->data_tx_completed++;
				if (status == 0 || status == 0x83) {
					wifi->netdev->stats.tx_packets++;
					wifi->netdev->stats.tx_bytes +=
						wifi->data_tx_length[slot];
				} else {
					wifi->data_tx_failed++;
					wifi->netdev->stats.tx_errors++;
				}
				wifi->data_tx_busy[slot] = false;
			}
		}
		tail = (tail + 1) % 2048;
		completed = true;
	}
	if (completed)
		index_write(wifi, 2, 192, tail);
	if (drained && !stopped_early && tail == head)
		*drained = true;
	budget = DATA_TX_SLOTS - 1;
	while (data_tx_open(wifi) && budget--) {
		u16 next = (post + 1) % DATA_TX_SLOTS;
		u32 buffer = DATA_TX_BUFFER + post * BUFFER_SIZE;
		u8 *descriptor = wifi->a.window + 0x540000 + post * 32;
		struct sk_buff *skb;
		u64 metadata = 6ULL << 27;
		u32 inflight = wifi->data_tx_submitted - wifi->data_tx_completed;

		if (wifi->data_tx_busy[post] || next == index_read(wifi, 1, 25))
			break;
		/*
		 * Keep at most DATA_TX_INFLIGHT_MAX frames with the firmware. A
		 * completion that never comes would hold its frame's place for
		 * good, so the cap gives way once no completion has arrived for
		 * half a second (beacon reports keep the link worker, and with
		 * it this path, running).
		 */
		if (inflight >= DATA_TX_INFLIGHT_MAX &&
		    !skb_queue_empty(&wifi->data_tx_queue)) {
			if (time_before(jiffies,
					wifi->data_tx_completed_at + HZ / 2)) {
				wifi->data_tx_capped++;
				break;
			}
			if (!wifi->data_tx_cap_bypassed++)
				dev_warn(&wifi->control->pdev->dev,
					 "Wi-Fi TX: no completion for %u in-flight frames; posting past the cap\n",
					 inflight);
		}
		skb = skb_dequeue(&wifi->data_tx_queue);
		if (!skb)
			break;

		if (skb_copy_bits(skb, 0, wifi->a.window + buffer, skb->len)) {
			wifi->netdev->stats.tx_dropped++;
			dev_kfree_skb_any(skb);
			continue;
		}
		memset(descriptor, 0, 32);
		put_unaligned_le32(3 | (skb->len << 8), descriptor);
		put_unaligned_le64(wifi->a.window_dma + buffer, descriptor + 4);
		put_unaligned_le16(post + 1, descriptor + 12);

		metadata |= 4ULL << 15;
		put_unaligned_le64(metadata, descriptor + 16);
		put_unaligned_le64(2000000, descriptor + 24);
		if (wifi->data_tx_submitted == wifi->data_tx_completed)
			wifi->data_tx_completed_at = jiffies;
		wifi->data_tx_length[post] = skb->len;
		wifi->data_tx_busy[post] = true;
		wifi->data_tx_submitted++;
		dev_consume_skb_any(skb);
		post = next;
		posted = true;
	}
	if (posted || completed) {
		dma_wmb();
		if (posted)
			index_write(wifi, 3, 25, post);
		wifi->data_tx_doorbell = true;
	}
	if (!defer)
		data_tx_ring(wifi);
	/* Under data_tx_lock, so net_transmit() cannot stop it after this. */
	if (data_tx_open(wifi) &&
	    skb_queue_len(&wifi->data_tx_queue) < DATA_TX_QUEUE_LIMIT)
		netif_wake_queue(wifi->netdev);
}

/*
 * A request and reply may never fill a window. Count unicast traffic in
 * both directions within PS_WINDOW as a short exchange in either order.
 * A one-way keepalive or group discovery alone cannot renew a hold this way.
 */
#define PS_WINDOW (HZ / 4)
#define PS_BUSY_FRAMES 64
#define PS_IDLE_FRAMES 32
#define PS_IDLE_TIME (2 * HZ)
#define PS_SAMPLE (HZ / 2)

#define PS_EXCHANGE_TIME msecs_to_jiffies(100)
#define PS_EXCHANGE BIT(0)
#define PS_BURST BIT(1)

static int ps_activity(struct centauri_wifi_ps_window *window,
		       const struct centauri_wifi_ps_window *other, unsigned int gen,
		       unsigned long now, unsigned int frames, bool unicast)
{
	bool exchange = false;

	if (unicast) {
		unsigned long last;

		/*
		 * Each direction owns its timestamp. A simultaneous unrelated
		 * packet can be missed; this hint never nests the ring locks.
		 */
		WRITE_ONCE(window->last_unicast, now);
		last = READ_ONCE(other->last_unicast);
		exchange = last && now - last <= PS_WINDOW;
	}
	if (window->gen != gen || time_after(now, window->start + PS_WINDOW)) {
		window->start = now;
		window->frames = 0;
		window->gen = gen;
	}
	window->frames += frames;
	if (window->frames < PS_BUSY_FRAMES)
		return exchange ? PS_EXCHANGE : 0;
	window->frames = 0;
	return PS_BURST;
}

/* Caller holds that direction's lock. */
static void ps_note(struct centauri_t6050_wifi *wifi,
		    struct centauri_wifi_ps_window *window, unsigned int frames,
		    bool unicast)
{
	struct centauri_wifi_ps_window *other =
		window == &wifi->ps_tx ? &wifi->ps_rx : &wifi->ps_tx;
	int activity;

	if (!READ_ONCE(wifi->ps_user))
		return;
	activity = ps_activity(window, other, READ_ONCE(wifi->ps_gen), jiffies,
			       frames, unicast);
	if (!activity || (atomic_read(&wifi->ps_pending) & activity))
		return;
	/* Publish before checking the hold, paired with ps_end_hold(). */
	if (atomic_fetch_or(activity, &wifi->ps_pending))
		return;
	if (!READ_ONCE(wifi->ps_suppressed))
		mod_delayed_work(system_percpu_wq, &wifi->ps_work, 0);
}

/*
 * A power save change or disconnect invalidates pending activity, frame
 * counts and the current hold. Drain both data paths under their locks
 * before clearing the activity flags. Caller holds wifi->lock.
 */
static void ps_invalidate(struct centauri_t6050_wifi *wifi)
{
	WRITE_ONCE(wifi->ps_gen, wifi->ps_gen + 1);
	spin_lock_bh(&wifi->data_tx_lock);
	wifi->ps_tx.frames = 0;
	WRITE_ONCE(wifi->ps_tx.last_unicast, 0);
	spin_unlock_bh(&wifi->data_tx_lock);
	spin_lock_bh(&wifi->data_rx_lock);
	wifi->ps_rx.frames = 0;
	WRITE_ONCE(wifi->ps_rx.last_unicast, 0);
	spin_unlock_bh(&wifi->data_rx_lock);
	atomic_set(&wifi->ps_pending, 0);
}

static bool rx_poll_recheck_needed(bool data_paused, bool stopping,
				   bool transport_paused, bool host_sleep_sent,
				   bool command_failed, bool rx_drained,
				   bool rx_pending, bool tx_drained,
				   bool tx_pending)
{
	if (data_paused || stopping || transport_paused ||
	    host_sleep_sent || command_failed)
		return false;
	return (rx_drained && rx_pending) || (tx_drained && tx_pending);
}

static int rx_poll(struct napi_struct *napi, int budget)
{
	struct centauri_t6050_wifi *wifi =
		container_of(napi, struct centauri_t6050_wifi, rx_napi);
	struct sk_buff_head frames;
	struct sk_buff *skb;
	bool rx_drained = false, tx_drained = false;
	int done;

	/*
	 * Budget 0 is netpoll, possibly with interrupts off over a holder of
	 * the lock: reap TX only if the lock is free, and leave RX alone.
	 */
	if (!budget) {
		if (spin_trylock(&wifi->data_tx_lock)) {
			data_tx_run(wifi, false, NULL);
			spin_unlock(&wifi->data_tx_lock);
		}
		return 0;
	}
	/* NAPI runs with bottom halves off: the plain lock calls suffice. */
	spin_lock(&wifi->data_tx_lock);
	data_tx_run(wifi, false, &tx_drained);
	spin_unlock(&wifi->data_tx_lock);

	__skb_queue_head_init(&frames);
	spin_lock(&wifi->data_rx_lock);
	done = data_rx_collect(wifi, napi, budget, &frames, &rx_drained);
	spin_unlock(&wifi->data_rx_lock);
	/*
	 * Outside the lock: a frame's delivery may transmit (a TCP ACK), which
	 * takes data_tx_lock.
	 */
	while ((skb = __skb_dequeue(&frames)))
		napi_gro_receive(napi, skb);
	if (done < budget && napi_complete_done(napi, done) &&
	    rx_poll_recheck_needed(READ_ONCE(wifi->data_paused),
				   READ_ONCE(wifi->stopping),
				   READ_ONCE(wifi->transport_paused),
				   READ_ONCE(wifi->host_sleep_sent),
				   READ_ONCE(wifi->command_failed),
				   rx_drained, data_rx_pending(wifi),
				   tx_drained, data_tx_pending(wifi)))
		napi_schedule(napi);
	return done;
}

static void data_rx_schedule(struct centauri_t6050_wifi *wifi)
{
	local_bh_disable();
	napi_schedule(&wifi->rx_napi);
	local_bh_enable();
}

/*
 * Service the data rings from process context, with or without wifi->lock:
 * the link worker and the command waits. TX runs here as well as in the
 * fast paths, so that the in-flight cap can give way while nothing is sent.
 * While the interface is down (no rx_napi), received frames are dropped here
 * and their buffers go back to the firmware.
 */
static void data_kick(struct centauri_t6050_wifi *wifi)
{
	struct sk_buff_head none;

	spin_lock_bh(&wifi->data_tx_lock);
	data_tx_run(wifi, false, NULL);
	spin_unlock_bh(&wifi->data_tx_lock);

	if (READ_ONCE(wifi->rx_napi_on)) {
		if (data_rx_pending(wifi))
			data_rx_schedule(wifi);
		return;
	}
	__skb_queue_head_init(&none);
	spin_lock_bh(&wifi->data_rx_lock);
	data_rx_collect(wifi, NULL, DATA_RX_SLOTS - 1, &none, NULL);
	spin_unlock_bh(&wifi->data_rx_lock);
}

/*
 * Stop every data path from touching the rings: a path that checked
 * data_ready() before the flag was set finishes under its lock first. A TX
 * doorbell still owed rings before the flag closes the transport to it.
 * Caller holds wifi->lock.
 */
static void data_quiesce(struct centauri_t6050_wifi *wifi)
{
	spin_lock_bh(&wifi->data_tx_lock);
	data_tx_doorbell(wifi);
	WRITE_ONCE(wifi->data_paused, true);
	spin_unlock_bh(&wifi->data_tx_lock);
	spin_lock_bh(&wifi->data_rx_lock);
	spin_unlock_bh(&wifi->data_rx_lock);
}

/* Undo data_quiesce(). Caller holds wifi->lock. */
static void data_unquiesce(struct centauri_t6050_wifi *wifi)
{
	WRITE_ONCE(wifi->data_paused, false);
	if (READ_ONCE(wifi->rx_napi_on))
		data_rx_schedule(wifi);
}

/*
 * Stop the queue and drop the frames waiting for a TX slot, in one critical
 * section, so that a TX batch that saw the link open cannot wake the queue
 * after this. A registration that failed before the netdev exists has no
 * queue to stop and no frame to drop.
 */
static void data_tx_flush(struct centauri_t6050_wifi *wifi)
{
	if (!wifi->netdev)
		return;
	spin_lock_bh(&wifi->data_tx_lock);
	netif_stop_queue(wifi->netdev);
	skb_queue_purge(&wifi->data_tx_queue);
	spin_unlock_bh(&wifi->data_tx_lock);
}

/*
 * The RX path counts under data_rx_lock and the TX path under data_tx_lock:
 * read each direction's packets and bytes under its own lock, so that both
 * come from the same point.
 */
static void data_counters_read(struct centauri_t6050_wifi *wifi,
			       struct net_device_stats *counters)
{
	const struct net_device_stats *live = &wifi->netdev->stats;

	spin_lock_bh(&wifi->data_rx_lock);
	counters->rx_packets = live->rx_packets;
	counters->rx_bytes = live->rx_bytes;
	spin_unlock_bh(&wifi->data_rx_lock);
	spin_lock_bh(&wifi->data_tx_lock);
	counters->tx_packets = live->tx_packets;
	counters->tx_bytes = live->tx_bytes;
	spin_unlock_bh(&wifi->data_tx_lock);
}

/* The interface status reply: 8 fixed bytes, then TLVs. */
static bool link_signal_read(const u8 *packet, size_t size, s8 *signal)
{
	size_t pos = 8;

	while (pos <= size && size - pos >= 4) {
		u16 tag = get_unaligned_le16(packet + pos);
		u16 length = get_unaligned_le16(packet + pos + 2);

		if (length > size - pos - 4)
			return false;
		if (tag == 268 && length >= 115) {
			*signal = (s8)packet[pos + 5];
			return *signal != 0;
		}
		pos += 4 + length;
	}
	return false;
}

static void drain(struct centauri_t6050_wifi *wifi)
{
	unsigned int ring;
	bool posted = false;

	for (ring = 2; ring <= 4; ring++) {
		unsigned int budget = ring_size[ring];

		while (budget--) {
			u16 slot = wifi->rx_next[ring], size, status, sequence;
			u32 command, wire_command;
			u8 *descriptor = wifi->a.window + TR_BASE +
					 (ring - 1) * RING_SPAN + slot * 16;
			u8 *packet = wifi->a.window + rx_buffer[ring] +
				     slot * BUFFER_SIZE;

			if (!(READ_ONCE(descriptor[15]) & 4))
				break;
			dma_rmb();
			size = get_unaligned_le16(packet + 0x10);
			status = get_unaligned_le16(packet + 0xe);
			sequence = get_unaligned_le16(packet + 0x12);
			wire_command = get_unaligned_le32(packet + 0x14);
			command = wire_command & ~BIT(30);
			wifi->rx_seen[ring]++;
			WRITE_ONCE(wifi->rx_next[ring],
				   (slot + 1) % ring_size[ring]);
			if (size < 24 || size > BUFFER_SIZE)
				goto refill;
			if (ring == 4) {
				report_beacon(wifi, packet + 24, size - 24);
			} else if (command & BIT(31)) {
				if (command == 0x80000030)
					wifi->channels_seen++;
				if (command == 0x80000005) {
					wifi->scans_done++;
					wifi->scan_status = status;
				}
				if (command == 0x80000000 && wifi->connecting) {
					wifi->connect_event = true;
					wifi->connect_status = status;
				}
				if (command == 0x80000003 ||
				    command == 0x80000004) {
					/*
					 * Whoever drains it, the link worker
					 * takes the link down: a data
					 * interrupt does not wake it.
					 */
					bool wake = wifi->connected &&
						    !wifi->disconnect_event &&
						    !READ_ONCE(wifi->stopping);

					/*
					 * Under the TX lock: a running TX
					 * batch ends before the event closes
					 * the ring to the next one.
					 */
					spin_lock_bh(&wifi->data_tx_lock);
					WRITE_ONCE(wifi->disconnect_event, true);
					spin_unlock_bh(&wifi->data_tx_lock);
					wifi->disconnect_status = status;
					if (wake)
						schedule_work(&wifi->link_work);
				}
				if (command == 0x80000004)
					wifi->disconnect_pending = false;

			} else if (sequence == wifi->reply_capture) {
				/*
				 * Only the command being waited for: a late
				 * reply to an abandoned statistics query must
				 * not hide the completion of the next command.
				 */
				wifi->reply_valid = true;
				wifi->reply_sequence = sequence;
				wifi->reply_status = status;

				wifi->reply_command = wire_command;
				if (wifi->reply_buffer) {
					wifi->reply_size = size - 24;
					memcpy(wifi->reply_buffer, packet + 24,
					       min(wifi->reply_size,
						   wifi->reply_capacity));
				}
			}
refill:
			post_receive(wifi, ring, wifi->rx_head[ring]);
			wifi->rx_head[ring] =
				(wifi->rx_head[ring] + 1) % ring_size[ring];
			dma_wmb();
			index_write(wifi, 3, ring, wifi->rx_head[ring]);
			posted = true;
		}
	}
	completions(wifi);
	if (posted)
		writel(1, wifi->a.bar + 0x1004);
	data_kick(wifi);
}

/*
 * Close TX for good: under the TX lock, so a running TX batch ends before the
 * queue stops. Caller holds wifi->lock.
 */
static void data_tx_fail(struct centauri_t6050_wifi *wifi)
{
	spin_lock_bh(&wifi->data_tx_lock);
	WRITE_ONCE(wifi->command_failed, true);
	if (wifi->netdev)
		netif_stop_queue(wifi->netdev);
	/* No doorbell after the fault, not even one a batch still owes. */
	wifi->data_tx_doorbell = false;
	spin_unlock_bh(&wifi->data_tx_lock);
}

/* Caller holds wifi->lock. Unknown completion keeps DMA payloads owned. */
static void command_fault(struct centauri_t6050_wifi *wifi)
{
	data_tx_fail(wifi);
	wifi->configured = false;
	wifi->data_failed = true;
	if (smp_load_acquire(&wifi->irq_ready))
		schedule_work(&wifi->link_work);
}

static bool command_payload_consumed(struct centauri_t6050_wifi *wifi, u16 slot)
{
	if (slot >= ring_size[1] ||
	    index_read(wifi, 1, 1) != (slot + 1) % ring_size[1])
		return false;
	dma_rmb();
	return true;
}

/*
 * Send one command and wait for its reply. With a reply buffer, the reply's
 * payload is copied there (up to *reply_size bytes) and *reply_size becomes
 * the payload's length. If supplied, submitted records descriptor publication
 * and the doorbell, including commands that subsequently fail.
 */
static int command_reply(struct centauri_t6050_wifi *wifi, u32 id,
			 const void *payload, size_t size, void *reply,
			 size_t *reply_size, bool *submitted)
{
	u16 slot = wifi->command_head, sequence;
	int ret;
	u32 stage;
	u8 *packet, *descriptor;
	unsigned long deadline = jiffies + msecs_to_jiffies(1500);
	unsigned long probe_deadline = jiffies + msecs_to_jiffies(500);

	if (submitted)
		*submitted = false;
	/* The PCI link can go down after the host-sleep command. */
	if (wifi->host_sleep_sent)
		return -EHOSTDOWN;
	sequence = ++wifi->sequence;
	if (wifi->command_failed)
		return -EIO;
	if (size > BUFFER_SIZE - 24)
		return -EMSGSIZE;
	if ((slot + 1) % ring_size[1] == index_read(wifi, 1, 1)) {
		if (!wifi->pm_prepared)
			centauri_t6050_fault_report(wifi->control,
						    "command ring full");
		return -ENOSPC;
	}
	packet = wifi->a.window + TX_BUFFER + slot * BUFFER_SIZE;
	memset(packet, 0, 24 + size);
	put_unaligned_le16(24 + size, packet + 0x10);
	put_unaligned_le16(sequence, packet + 0x12);
	put_unaligned_le32(id, packet + 0x14);
	if (size)
		memcpy(packet + 24, payload, size);
	descriptor = wifi->a.window + TR_BASE + slot * 16;
	put_unaligned_le32(1 | ((24 + size) << 8), descriptor);
	put_unaligned_le64(wifi->a.window_dma + TX_BUFFER + slot * BUFFER_SIZE,
			   descriptor + 4);
	put_unaligned_le32(slot + 1, descriptor + 12);
	dma_wmb();
	wifi->command_head = (slot + 1) % ring_size[1];
	/* Publishing the producer index may transfer ownership before the doorbell. */
	if (submitted)
		*submitted = true;
	index_write(wifi, 3, 1, wifi->command_head);
	wifi->reply_valid = false;
	wifi->reply_buffer = reply;
	wifi->reply_capacity = reply ? *reply_size : 0;
	wifi->reply_capture = sequence;
	wifi->reply_size = 0;
	dma_wmb();
	writel(1, wifi->a.bar + 0x1004);
	do {
		if (READ_ONCE(wifi->stopping) ||
		    READ_ONCE(wifi->control->removing)) {
			command_fault(wifi);
			ret = -ECANCELED;
			goto out;
		}
		drain(wifi);
		stage = readl(wifi->a.bar + 8);
		if (stage != 2) {
			dev_err(&wifi->control->pdev->dev,
				"Wi-Fi command %#x lost transport: stage=%#x sequence=%u rx=%u\n",
				id, stage, sequence, wifi->rx_seen[2]);
			command_fault(wifi);
			if (!wifi->pm_prepared)
				centauri_t6050_fault_report(wifi->control,
							    "command: Alpha stage");
			ret = -EIO;
			goto out;
		}

		if (wifi->reply_valid && wifi->reply_sequence == sequence &&
		    (wifi->reply_command & ~BIT(30)) == id) {
			ret = 0;
			if (wifi->reply_status) {
				dev_dbg(&wifi->control->pdev->dev,
					"Wi-Fi command %#x: firmware status %u\n",
					id, wifi->reply_status);
				ret = -EREMOTEIO;
			}
			if (reply)
				*reply_size = wifi->reply_size;
			goto out;
		}
		/*
		 * An optional query (command_probe) the firmware consumed but
		 * did not answer within 500 ms: the firmware is alive and its
		 * payload buffer is free again. One it still holds gets the
		 * full deadline.
		 */
		if (wifi->command_probe &&
		    time_after(jiffies, probe_deadline) &&
		    command_payload_consumed(wifi, slot)) {
			ret = -ENODATA;
			goto out;
		}
		usleep_range(500, 1000);
	} while (time_before(jiffies, deadline));
	dev_err(&wifi->control->pdev->dev,
		"Wi-Fi command %#x timed out (rx=%u)\n", id, wifi->rx_seen[2]);
	command_fault(wifi);
	if (!wifi->pm_prepared)
		centauri_t6050_fault_report(wifi->control, "command timeout");
	ret = -ETIMEDOUT;
out:
	wifi->reply_buffer = NULL;
	return ret;
}

static int command(struct centauri_t6050_wifi *wifi, u32 id, const void *payload,
		   size_t size)
{
	return command_reply(wifi, id, payload, size, NULL, NULL, NULL);
}

/* Caller holds wifi->lock; ret is what command() returned for the request. */
static void command_refused(struct centauri_t6050_wifi *wifi, const char *what,
			    int ret)
{
	if (ret == -EREMOTEIO)
		dev_warn(&wifi->control->pdev->dev,
			 "Wi-Fi %s refused: firmware status %u\n", what,
			 wifi->reply_status);
	else
		dev_warn(&wifi->control->pdev->dev, "Wi-Fi %s failed: %d\n",
			 what, ret);
}

static int station_configure(struct centauri_t6050_wifi *wifi, const u8 *address)
{
	u8 start[5 + 4 + 3 * ETH_ALEN] = { 0, 0x0b, 0, 0, 0 };
	size_t start_size = 5;
	int ret;

	ret = command(wifi, 1, address, ETH_ALEN);
	if (!ret)
		ret = command(wifi, 2, start, start_size);
	return ret;
}

/*
 * The firmware owns the radio's channel list and capabilities: system
 * commands 19 (the channels the hardware supports) and 8 (the system
 * capabilities) report them once the interface is configured. Kept as
 * read, in debugfs.
 */
static void firmware_report(struct centauri_t6050_wifi *wifi, u32 id, u8 *buffer,
			    struct debugfs_blob_wrapper *blob)
{
	size_t size = REPLY_SIZE;
	int ret;

	ret = command_reply(wifi, id, NULL, 0, buffer, &size, NULL);
	if (ret) {
		command_refused(wifi, id == 19 ? "channel list" : "capabilities",
				ret);
		size = 0;
	} else if (size > REPLY_SIZE) {
		dev_warn(&wifi->control->pdev->dev,
			 "Wi-Fi command %u reply of %zu bytes truncated\n", id,
			 size);
		size = REPLY_SIZE;
	}
	blob->data = buffer;
	blob->size = size;
}

/*
 * The channel list: a count, then one 4-byte entry per channel the current
 * country allows at each width: the channel number (the center channel for
 * 40-160 MHz), then the band in bits 0-1, the width (20 << n MHz) in bits 2-3
 * and the flags in bits 4-7, then two bytes this driver does not use (a
 * width mask and, on 6 GHz, power-mode bits). Scan requests take the same
 * band and flag bits.
 */
#define CHANNEL_PASSIVE BIT(4)
#define CHANNEL_RADAR BIT(6)

static const u8 *channel_entry(const u8 *list, size_t size, int band,
			       unsigned int width, unsigned int number)
{
	unsigned int count = size ? list[0] : 0, i, span = 2 * (1 << width) - 2;

	if (1 + 4 * count > size)
		count = size ? (size - 1) / 4 : 0;
	for (i = 0; i < count; i++) {
		const u8 *entry = list + 1 + 4 * i;

		if ((entry[1] & 3) != band || ((entry[1] >> 2) & 3) != width)
			continue;
		if (number + span >= entry[0] && number <= entry[0] + span)
			return entry;
	}
	return NULL;
}

/*
 * The firmware's list decides which channels exist and how: a band-plan
 * channel it leaves out is disabled, its flags mark the rest, and a width no
 * entry covers is not used. Applied over what cfg80211's regulatory domain
 * set, after every change of it (the notifier) and at bring-up.
 */
static void channels_apply(struct centauri_t6050_wifi *wifi)
{
	const u8 *list = wifi->hw_channels;
	size_t size = wifi->hw_channels_blob.size;
	unsigned int counted[3] = {}, i;

	if (!size)
		return;
	for (i = 0; i < CEN_CHANNELS; i++) {
		struct ieee80211_channel *channel = &wifi->channels[i];
		int band = firmware_band(channel->band);
		const u8 *entry = channel_entry(list, size, band, 0,
						channel->hw_value);

		if (!entry) {
			channel->flags |= IEEE80211_CHAN_DISABLED;
			continue;
		}
		if (entry[1] & CHANNEL_PASSIVE)
			channel->flags |= IEEE80211_CHAN_NO_IR;
		if (entry[1] & CHANNEL_RADAR)
			channel->flags |= IEEE80211_CHAN_RADAR;
		if (!channel_entry(list, size, band, 1, channel->hw_value))
			channel->flags |= IEEE80211_CHAN_NO_HT40;
		if (!channel_entry(list, size, band, 2, channel->hw_value))
			channel->flags |= IEEE80211_CHAN_NO_80MHZ;
		/* 320 MHz spans two 160 MHz channels: none without 160. */
		if (!channel_entry(list, size, band, 3, channel->hw_value))
			channel->flags |= IEEE80211_CHAN_NO_160MHZ |
					  IEEE80211_CHAN_NO_320MHZ;
		if (!(channel->flags & IEEE80211_CHAN_DISABLED))
			counted[band]++;
	}
	dev_info(&wifi->control->pdev->dev,
		 "Wi-Fi firmware channels: 2.4 GHz %u, 5 GHz %u, 6 GHz %u (%u entries)\n",
		 counted[0], counted[1], counted[2], list[0]);
}

static void country_set(struct centauri_t6050_wifi *wifi, const u8 country[3])
{
	int ret = command(wifi, 9, country, 3);

	if (ret)
		dev_err(&wifi->control->pdev->dev,
			"firmware country update failed: %d\n", ret);
	else
		firmware_report(wifi, 19, wifi->hw_channels,
				&wifi->hw_channels_blob);
}

/*
 * The size of the PPE thresholds of an EHT capabilities element whose MCS map
 * field holds @mcs bytes, or -1 when the element is not exactly the size its
 * fields give.
 */
static int eht_elem_ppe_size(const u8 *elem, unsigned int mcs)
{
	const struct ieee80211_eht_cap_elem_fixed *fixed =
		(const void *)(elem + 3);
	unsigned int len = elem[1] - 1, ppe = 0;

	if (len < sizeof(*fixed) + mcs)
		return -1;
	if (fixed->phy_cap_info[5] & IEEE80211_EHT_PHY_CAP5_PPE_THRESHOLD_PRESENT) {
		if (len < sizeof(*fixed) + mcs + 2)
			return -1;
		ppe = ieee80211_eht_ppe_size(get_unaligned_le16(elem + 3 +
								sizeof(*fixed) +
								mcs),
					     fixed->phy_cap_info);
	}
	return len == sizeof(*fixed) + mcs + ppe ? ppe : -1;
}

/*
 * Read an EHT capabilities element against the HE capabilities it came with.
 * The size of its MCS map field follows the 5 and 6 GHz channel widths (80,
 * 160 and 320 MHz, or a 20 MHz-only map without any). Without a 5 or 6 GHz
 * width it follows 40 MHz on 2.4 GHz instead, when HE lists that, whose map
 * has the layout of the 80 MHz one. Only an element of exactly the size its
 * fields give, with widths that build on each other and with spatial streams
 * both ways in its base MCS range, is taken. Returns the size of the MCS map field, or 0 when
 * the element is not usable.
 */
static unsigned int eht_caps_from_elem(const struct ieee80211_he_cap_elem *he,
				       const u8 *elem,
				       struct ieee80211_sta_eht_cap *eht)
{
	const struct ieee80211_eht_cap_elem_fixed *fixed =
		(const void *)(elem + 3);
	const u8 *map = elem + 3 + sizeof(*fixed);
	struct ieee80211_he_cap_elem he_5ghz = *he;
	unsigned int mcs;
	u8 width;
	int ppe;

	he_5ghz.phy_cap_info[0] &=
		~(IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_IN_2G |
		  IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_RU_MAPPING_IN_2G);
	width = he_5ghz.phy_cap_info[0];
	if ((width & IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_160MHZ_IN_5G &&
	     !(width & IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_80MHZ_IN_5G)) ||
	    (fixed->phy_cap_info[0] & IEEE80211_EHT_PHY_CAP0_320MHZ_IN_6GHZ &&
	     !(width & IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_160MHZ_IN_5G)))
		return 0;
	mcs = ieee80211_eht_mcs_nss_size(&he_5ghz, fixed, false);
	/* No 5 or 6 GHz width: 40 MHz on 2.4 GHz picks the 80 MHz layout. */
	if (mcs == 4 &&
	    he->phy_cap_info[0] & IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_IN_2G)
		mcs = 3;
	ppe = eht_elem_ppe_size(elem, mcs);
	/* MCS 0-7 in the 20 MHz-only map, MCS 0-9 in the others. */
	if (ppe < 0 || ppe > sizeof(eht->eht_ppe_thres) ||
	    !(map[0] & IEEE80211_EHT_MCS_NSS_RX) ||
	    !(map[0] & IEEE80211_EHT_MCS_NSS_TX))
		return 0;

	memset(eht, 0, sizeof(*eht));
	eht->has_eht = true;
	eht->eht_cap_elem = *fixed;
	memcpy(&eht->eht_mcs_nss_supp, map, mcs);
	memcpy(eht->eht_ppe_thres, map + mcs, ppe);
	return mcs;
}

/*
 * Fit the firmware's EHT capabilities to band @band (0 for 2.4 GHz, 1 for 5,
 * 2 for 6): 160 MHz only where the band's HE capabilities list it, the MCS
 * maps of the widths left, the 6 GHz duplicate mode on 6 GHz only and the
 * maximum MPDU length on 2.4 GHz only (5 and 6 GHz take it from VHT and HE).
 * No band gets 320 MHz: the channel list (channels_apply()) describes widths
 * up to 160 MHz, so it cannot say which 6 GHz channels take 320 MHz. A band
 * whose map layout the element does not carry (20 MHz only against a wider
 * one) gets no EHT.
 */
static void eht_band_caps(struct ieee80211_sband_iftype_data *data,
			  const struct ieee80211_sta_eht_cap *base,
			  unsigned int base_mcs, unsigned int band)
{
	struct ieee80211_sta_eht_cap *eht = &data->eht_cap;
	u8 *phy = eht->eht_cap_elem.phy_cap_info;
	bool narrow, base_narrow = base_mcs == 4;
	unsigned int mcs;

	*eht = *base;
	phy[0] &= ~IEEE80211_EHT_PHY_CAP0_320MHZ_IN_6GHZ;
	phy[1] &= ~IEEE80211_EHT_PHY_CAP1_BEAMFORMEE_SS_320MHZ_MASK;
	phy[2] &= ~IEEE80211_EHT_PHY_CAP2_SOUNDING_DIM_320MHZ_MASK;
	phy[3] &= ~IEEE80211_EHT_PHY_CAP3_SOUNDING_DIM_320MHZ_MASK;
	phy[6] &= ~IEEE80211_EHT_PHY_CAP6_MCS15_SUPP_320MHZ;
	phy[7] &= ~(IEEE80211_EHT_PHY_CAP7_NON_OFDMA_UL_MU_MIMO_320MHZ |
		    IEEE80211_EHT_PHY_CAP7_MU_BEAMFORMER_320MHZ);
	if (band != 2)
		phy[6] &= ~IEEE80211_EHT_PHY_CAP6_EHT_DUP_6GHZ_SUPP;
	if (band != 0)
		eht->eht_cap_elem.mac_cap_info[0] &=
			~IEEE80211_EHT_MAC_CAP0_MAX_MPDU_LEN_MASK;
	if (!(data->he_cap.he_cap_elem.phy_cap_info[0] &
	      IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_160MHZ_IN_5G)) {
		phy[1] &= ~IEEE80211_EHT_PHY_CAP1_BEAMFORMEE_SS_160MHZ_MASK;
		phy[2] &= ~IEEE80211_EHT_PHY_CAP2_SOUNDING_DIM_160MHZ_MASK;
		phy[6] &= ~IEEE80211_EHT_PHY_CAP6_MCS15_SUPP_160MHZ;
		phy[7] &= ~(IEEE80211_EHT_PHY_CAP7_NON_OFDMA_UL_MU_MIMO_160MHZ |
			    IEEE80211_EHT_PHY_CAP7_MU_BEAMFORMER_160MHZ);
	}
	mcs = ieee80211_eht_mcs_nss_size(&data->he_cap.he_cap_elem,
					 &eht->eht_cap_elem, false);
	narrow = mcs == 4;
	if (narrow != base_narrow || mcs > base_mcs) {
		memset(eht, 0, sizeof(*eht));
		return;
	}
	memset((u8 *)&eht->eht_mcs_nss_supp + mcs, 0,
	       sizeof(eht->eht_mcs_nss_supp) - mcs);
}

/*
 * The station's HT, VHT, HE and EHT capabilities as the firmware reports them
 * (system command 8): the HT element at offset 87 of TLV 262, the VHT element
 * (TLV 0xbf) and the HE and EHT capabilities elements (TLV 0xff each). HT
 * applies to 2.4 and 5 GHz, VHT to 5 GHz and HE to all three bands, without
 * 40 MHz on 2.4 GHz where the firmware does not list it and without 160 MHz
 * there. EHT follows HE, without 320 MHz. The 6 GHz band capabilities come
 * from the VHT element. A band keeps what it has when its element is
 * missing; without HE, 6 GHz is not registered and EHT is ignored.
 */
static bool band_caps_from_firmware(struct centauri_t6050_wifi *wifi)
{
	const u8 *caps = wifi->system_caps;
	const u8 *ht_elem = NULL, *vht_elem = NULL, *he_elem = NULL;
	const u8 *eht_elem = NULL;
	size_t size = wifi->system_caps_blob.size, pos = 0, mcs, ppe;
	struct ieee80211_sta_he_cap base_he = {};
	struct ieee80211_sta_eht_cap base_eht = {};
	unsigned int band, eht_mcs = 0;
	u32 vht_cap = 0;
	u8 ampdu_density = 0;

	while (pos + 4 <= size) {
		u16 tag = get_unaligned_le16(caps + pos);
		u16 length = get_unaligned_le16(caps + pos + 2);
		const u8 *value = caps + pos + 4;

		if (length > size - pos - 4)
			break;
		if (tag == 262 &&
		    length >= 87 + 2 + sizeof(struct ieee80211_ht_cap) &&
		    value[87] == WLAN_EID_HT_CAPABILITY &&
		    value[88] == sizeof(struct ieee80211_ht_cap))
			ht_elem = value + 87;
		if (tag == WLAN_EID_VHT_CAPABILITY &&
		    length >= 2 + sizeof(struct ieee80211_vht_cap) &&
		    value[0] == WLAN_EID_VHT_CAPABILITY &&
		    value[1] == sizeof(struct ieee80211_vht_cap))
			vht_elem = value;
		if (tag == WLAN_EID_EXTENSION && length >= 3 + 6 + 11 + 4 &&
		    value[0] == WLAN_EID_EXTENSION && value[1] == length - 2 &&
		    value[2] == WLAN_EID_EXT_HE_CAPABILITY &&
		    ieee80211_he_capa_size_ok(value + 3, value[1] - 1))
			he_elem = value;
		if (tag == WLAN_EID_EXTENSION &&
		    length >= 3 + sizeof(struct ieee80211_eht_cap_elem_fixed) &&
		    value[0] == WLAN_EID_EXTENSION && value[1] == length - 2 &&
		    value[2] == WLAN_EID_EXT_EHT_CAPABILITY)
			eht_elem = value;
		pos += 4 + length;
	}

	if (ht_elem) {
		const struct ieee80211_ht_cap *ht =
			(const struct ieee80211_ht_cap *)(ht_elem + 2);
		struct ieee80211_sta_ht_cap ht_cap = {
			.ht_supported = true,
			.cap = le16_to_cpu(ht->cap_info),
			.ampdu_factor = ht->ampdu_params_info &
					IEEE80211_HT_AMPDU_PARM_FACTOR,
			.ampdu_density = FIELD_GET(IEEE80211_HT_AMPDU_PARM_DENSITY,
						   ht->ampdu_params_info),
			.mcs = ht->mcs,
		};

		wifi->bands[0].ht_cap = ht_cap;
		wifi->bands[1].ht_cap = ht_cap;
		ampdu_density = ht_cap.ampdu_density;
	}

	if (vht_elem) {
		struct ieee80211_sta_vht_cap *vht = &wifi->bands[1].vht_cap;

		vht_cap = get_unaligned_le32(vht_elem + 2);
		vht->vht_supported = true;
		vht->cap = vht_cap;
		memcpy(&vht->vht_mcs, vht_elem + 6, sizeof(vht->vht_mcs));
	}

	if (!he_elem)
		return false;

	/*
	 * The MCS maps follow the fixed fields: 80 MHz always, 160 and 80+80
	 * only when the width set lists them (ieee80211_he_capa_size_ok()
	 * checked the length). A map the element leaves out is unsupported.
	 */
	memcpy(&base_he.he_cap_elem, he_elem + 3, sizeof(base_he.he_cap_elem));
	memset(&base_he.he_mcs_nss_supp, 0xff, sizeof(base_he.he_mcs_nss_supp));
	mcs = ieee80211_he_mcs_nss_size(&base_he.he_cap_elem);
	memcpy(&base_he.he_mcs_nss_supp,
	       he_elem + 3 + sizeof(base_he.he_cap_elem), mcs);
	ppe = he_elem[1] - 1 - sizeof(base_he.he_cap_elem) - mcs;
	if (base_he.he_cap_elem.phy_cap_info[6] &
	    IEEE80211_HE_PHY_CAP6_PPE_THRESHOLD_PRESENT)
		memcpy(base_he.ppe_thres,
		       he_elem + 3 + sizeof(base_he.he_cap_elem) + mcs,
		       min(ppe, sizeof(base_he.ppe_thres)));
	base_he.has_he = true;
	if (eht_elem)
		eht_mcs = eht_caps_from_elem(&base_he.he_cap_elem, eht_elem,
					     &base_eht);

	for (band = 0; band < ARRAY_SIZE(wifi->iftype_data); band++) {
		struct ieee80211_sband_iftype_data *data =
			&wifi->iftype_data[band];
		struct ieee80211_he_mcs_nss_supp *he_mcs =
			&data->he_cap.he_mcs_nss_supp;

		memset(data, 0, sizeof(*data));
		data->types_mask = BIT(NL80211_IFTYPE_STATION);
		data->he_cap = base_he;
		if (band == 0) {
			u8 *phy = data->he_cap.he_cap_elem.phy_cap_info;

			/* Nothing wider than 40 MHz exists on 2.4 GHz. */
			phy[0] &= IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_IN_2G |
				  IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_RU_MAPPING_IN_2G;
			phy[1] &= ~IEEE80211_HE_PHY_CAP1_PREAMBLE_PUNC_RX_MASK;
			phy[4] &= ~IEEE80211_HE_PHY_CAP4_BEAMFORMEE_MAX_STS_ABOVE_80MHZ_MASK;
			phy[5] &= ~IEEE80211_HE_PHY_CAP5_BEAMFORMEE_NUM_SND_DIM_ABOVE_80MHZ_MASK;
			phy[8] &= ~(IEEE80211_HE_PHY_CAP8_20MHZ_IN_160MHZ_HE_PPDU |
				    IEEE80211_HE_PHY_CAP8_80MHZ_IN_160MHZ_HE_PPDU);
			he_mcs->rx_mcs_160 = cpu_to_le16(0xffff);
			he_mcs->tx_mcs_160 = cpu_to_le16(0xffff);
			he_mcs->rx_mcs_80p80 = cpu_to_le16(0xffff);
			he_mcs->tx_mcs_80p80 = cpu_to_le16(0xffff);
		} else {
			data->he_cap.he_cap_elem.phy_cap_info[0] &=
				~(IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_IN_2G |
				  IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_RU_MAPPING_IN_2G);
		}
		if (band == 2)
			data->he_6ghz_capa.capa = cpu_to_le16(
				u16_encode_bits(ampdu_density,
						IEEE80211_HE_6GHZ_CAP_MIN_MPDU_START) |
				u16_encode_bits(u32_get_bits(vht_cap,
							     IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_MASK),
						IEEE80211_HE_6GHZ_CAP_MAX_AMPDU_LEN_EXP) |
				u16_encode_bits(vht_cap & IEEE80211_VHT_CAP_MAX_MPDU_MASK,
						IEEE80211_HE_6GHZ_CAP_MAX_MPDU_LEN) |
				u16_encode_bits(WLAN_HT_CAP_SM_PS_DISABLED,
						IEEE80211_HE_6GHZ_CAP_SM_PS) |
				(vht_cap & IEEE80211_VHT_CAP_RX_ANTENNA_PATTERN ?
					 IEEE80211_HE_6GHZ_CAP_RX_ANTPAT_CONS : 0) |
				(vht_cap & IEEE80211_VHT_CAP_TX_ANTENNA_PATTERN ?
					 IEEE80211_HE_6GHZ_CAP_TX_ANTPAT_CONS : 0));
		if (eht_mcs)
			eht_band_caps(data, &base_eht, eht_mcs, band);
		_ieee80211_set_sband_iftype_data(&wifi->bands[band], data, 1);
	}
	return true;
}

static void firmware_reports(struct centauri_t6050_wifi *wifi)
{
	firmware_report(wifi, 19, wifi->hw_channels, &wifi->hw_channels_blob);
	firmware_report(wifi, 8, wifi->system_caps, &wifi->system_caps_blob);
	dev_info(&wifi->control->pdev->dev,
		 "Wi-Fi firmware channel list: %lu bytes, capabilities: %lu bytes\n",
		 wifi->hw_channels_blob.size, wifi->system_caps_blob.size);
}

/* The band plan, with the firmware's legacy rates (CCK on 2.4 GHz only). */
static void bands_init(struct centauri_t6050_wifi *wifi)
{
	unsigned int i, n = 0, c;

	for (i = 0; i < ARRAY_SIZE(band_plan); i++) {
		enum nl80211_band band = band_plan[i].band;
		struct ieee80211_supported_band *sband =
			&wifi->bands[firmware_band(band)];

		if (!sband->channels)
			sband->channels = wifi->channels + n;
		for (c = band_plan[i].first; c <= band_plan[i].last;
		     c += band_plan[i].step) {
			wifi->channels[n].band = band;
			wifi->channels[n].hw_value = c;
			wifi->channels[n].center_freq =
				ieee80211_channel_to_frequency(c, band);
			sband->n_channels++;
			n++;
		}
		sband->band = band;
		sband->bitrates = band == NL80211_BAND_2GHZ ? rates : rates + 4;
		sband->n_bitrates = band == NL80211_BAND_2GHZ ?
					    ARRAY_SIZE(rates) :
					    ARRAY_SIZE(rates) - 4;
	}
	wifi->wiphy->bands[NL80211_BAND_2GHZ] = &wifi->bands[0];
	wifi->wiphy->bands[NL80211_BAND_5GHZ] = &wifi->bands[1];
	if (band_caps_from_firmware(wifi)) {
		wifi->wiphy->bands[NL80211_BAND_6GHZ] = &wifi->bands[2];
	} else {
		dev_warn(&wifi->control->pdev->dev,
			 "Wi-Fi: no HE capabilities from the firmware; no 6 GHz band\n");
	}
}

static bool fw_version_read(const u8 *payload, size_t size, char *out,
			    size_t out_size);

static int radio_start(struct centauri_t6050_wifi *wifi)
{
	unsigned int ring, slot;
	size_t size;
	int ret;

	for (ring = 1; ring <= 4; ring++) {
		ret = open_pair(wifi, ring);
		if (ret)
			return ret;
	}
	for (ring = 2; ring <= 4; ring++) {
		for (slot = 0; slot < ring_size[ring] - 1; slot++)
			post_receive(wifi, ring, slot);
		wifi->rx_head[ring] = ring_size[ring] - 1;
		dma_wmb();
		index_write(wifi, 3, ring, ring_size[ring] - 1);
	}
	dma_wmb();
	writel(1, wifi->a.bar + 0x1004);
	msleep(400);
	size = sizeof(wifi->stats_reply);
	ret = command_reply(wifi, 0, NULL, 0, wifi->stats_reply, &size, NULL);
	if (!ret) {
		if (fw_version_read(wifi->stats_reply,
				    min(size, sizeof(wifi->stats_reply)),
				    wifi->wiphy->fw_version,
				    sizeof(wifi->wiphy->fw_version)))
			dev_info(&wifi->control->pdev->dev,
				 "Wi-Fi firmware %s\n", wifi->wiphy->fw_version);
		ret = station_configure(wifi, wifi->netdev->dev_addr);
	}
	if (ret)
		return ret;
	msleep(1000);
	firmware_reports(wifi);
	wifi->configured = !wifi->command_failed;
	return wifi->configured ? 0 : -EIO;
}

#define CEN_SCAN_CHANNELS_MAX 59
/*
 * The scan header's dwell fields, in ms: the least and the most time on an
 * active channel, then the time on a passive one. An AP that answers no probe
 * request is heard only by its beacon, one every 102.4 ms on most networks,
 * so an active channel may take as long as a passive one.
 */
#define SCAN_ACTIVE_MIN_MS 40
#define SCAN_LISTEN_MS 110

static bool scan_transport_stopped(struct centauri_t6050_wifi *wifi)
{
	u32 stage;

	if (READ_ONCE(wifi->stopping) || wifi->command_failed ||
	    wifi->host_sleep_sent)
		return true;
	stage = readl(wifi->a.bar + 8);
	if (stage != 2) {
		if (!wifi->stage_fault_logged) {
			wifi->stage_fault_logged = true;
			dev_err(&wifi->control->pdev->dev,
				"Wi-Fi Alpha firmware stopped during scan: stage=%#x\n",
				stage);
		}
		if (!wifi->pm_prepared)
			centauri_t6050_fault_report(wifi->control,
						    "scan: Alpha stage");
		return true;
	}
	return false;
}

static int scan_stop_chunk(struct centauri_t6050_wifi *wifi, u32 done)
{
	unsigned long deadline;
	int ret;

	lockdep_assert_held(&wifi->lock);
	if (scan_transport_stopped(wifi))
		return -EIO;
	ret = command(wifi, 65537, NULL, 0);
	if (wifi->scans_done != done)
		return 0;
	if (ret == -EREMOTEIO && wifi->reply_status == 342)
		return 0;
	if (ret)
		return ret;
	deadline = jiffies + msecs_to_jiffies(1000);
	do {
		if (scan_transport_stopped(wifi))
			return -EIO;
		drain(wifi);
		if (wifi->scans_done != done)
			return 0;
		mutex_unlock(&wifi->lock);
		usleep_range(1000, 2000);
		mutex_lock(&wifi->lock);
	} while (time_before(jiffies, deadline));
	if (scan_transport_stopped(wifi))
		return -EIO;
	drain(wifi);
	return wifi->scans_done != done ? 0 : -ETIMEDOUT;
}

static int scan_profile27(struct centauri_t6050_wifi *wifi)
{
	struct cfg80211_scan_request *request = wifi->scan_request;
	u8 scan[14 + 5 + 4 * CEN_SCAN_CHANNELS_MAX + 9 + 4 + 2 + 32];
	unsigned int next = 0;

	if (!request || !request->n_channels || request->n_ssids > 1)
		return -EINVAL;
	while (next < request->n_channels) {
		u8 channels[1 + 4 * CEN_SCAN_CHANNELS_MAX] = {};
		u8 options[5] = { 0, 0, 1, 0, 0 };
		unsigned int count = 0;
		u32 done = wifi->scans_done;
		size_t size = 14;
		unsigned long deadline;
		int ret;

		if (scan_transport_stopped(wifi))
			return -EIO;
		if (READ_ONCE(wifi->scan_abort))
			return -ECANCELED;
		memset(scan, 0, sizeof(scan));
		scan[0] = (++wifi->scan_sequence) & 0x1f;
		scan[3] = 0x80;
		scan[5] = 2;
		scan[7] = 0x10;

		put_unaligned_le16(SCAN_ACTIVE_MIN_MS, scan + 8);
		put_unaligned_le16(SCAN_LISTEN_MS, scan + 10);
		put_unaligned_le16(SCAN_LISTEN_MS, scan + 12);
		while (next < request->n_channels &&
		       count < CEN_SCAN_CHANNELS_MAX) {
			struct ieee80211_channel *channel =
				request->channels[next++];
			unsigned int number;
			int band;

			if (channel->flags & IEEE80211_CHAN_DISABLED)
				continue;
			band = firmware_band(channel->band);
			if (band < 0)
				return band;
			number = ieee80211_frequency_to_channel(
				channel->center_freq);
			if (!number || number > 255)
				return -EINVAL;
			channels[1 + 4 * count] = number;
			channels[2 + 4 * count] = band;
			/* Flagged as in the firmware's channel list: listen only. */
			if (channel->flags &
			    (IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_RADAR))
				channels[2 + 4 * count] |= CHANNEL_PASSIVE;
			if (channel->flags & IEEE80211_CHAN_RADAR)
				channels[2 + 4 * count] |= CHANNEL_RADAR;
			count++;
		}
		if (!count)
			continue;
		channels[0] = count;
		put_unaligned_le16(260, scan + size);
		put_unaligned_le16(1 + 4 * count, scan + size + 2);
		memcpy(scan + size + 4, channels, 1 + 4 * count);
		size += 5 + 4 * count;
		put_unaligned_le16(357, scan + size);
		put_unaligned_le16(sizeof(options), scan + size + 2);
		memcpy(scan + size + 4, options, sizeof(options));
		size += 4 + sizeof(options);
		if (request->n_ssids) {
			const struct cfg80211_ssid *ssid = &request->ssids[0];

			if (ssid->ssid_len > 32)
				return -EINVAL;

			scan[2] = !!ssid->ssid_len;
			put_unaligned_le16(258, scan + size);
			put_unaligned_le16(2 + ssid->ssid_len, scan + size + 2);
			scan[size + 4] = ssid->ssid_len ? 5 : 4;
			scan[size + 5] = ssid->ssid_len;
			memcpy(scan + size + 6, ssid->ssid, ssid->ssid_len);
			size += 6 + ssid->ssid_len;
		}
		ret = command(wifi, 65551, scan, size);
		if (ret) {
			command_refused(wifi, "scan", ret);
			return ret;
		}
		deadline = jiffies +
			   msecs_to_jiffies(max(8000U, count * 220 + 2000));
		do {
			if (scan_transport_stopped(wifi))
				return -EIO;
			drain(wifi);
			if (wifi->scans_done != done)
				break;
			if (READ_ONCE(wifi->scan_abort)) {
				ret = scan_stop_chunk(wifi, done);
				return ret == -EIO ? -EIO : -ECANCELED;
			}
			mutex_unlock(&wifi->lock);
			usleep_range(1000, 2000);
			mutex_lock(&wifi->lock);
		} while (time_before(jiffies, deadline));
		if (wifi->scans_done == done) {
			if (scan_transport_stopped(wifi))
				return -EIO;
			drain(wifi);
		}
		if (wifi->scans_done == done) {
			dev_warn(&wifi->control->pdev->dev,
				 "Wi-Fi scan of %u channels: no completion event\n",
				 count);
			ret = scan_stop_chunk(wifi, done);
			return ret == -EIO ? -EIO : -ETIMEDOUT;
		}
		if (wifi->scan_status)
			dev_warn(&wifi->control->pdev->dev,
				 "Wi-Fi scan of %u channels ended with firmware status %u\n",
				 count, wifi->scan_status);
		if (READ_ONCE(wifi->scan_abort))
			return -ECANCELED;
	}
	return 0;
}

static void scan_worker(struct work_struct *work)
{
	struct centauri_t6050_wifi *wifi =
		container_of(work, struct centauri_t6050_wifi, scan_work);
	struct cfg80211_scan_info info = {};
	struct cfg80211_scan_request *request;
	int ret = 0;

	mutex_lock(&wifi->lock);
	if (READ_ONCE(wifi->scan_abort) || READ_ONCE(wifi->stopping)) {
		ret = -ECANCELED;
		goto completed;
	}
	{
		ret = scan_profile27(wifi);
		goto completed;
	}
completed:
	info.aborted = !!ret || READ_ONCE(wifi->scan_abort) ||
		       READ_ONCE(wifi->stopping);
	request = wifi->scan_request;
	wifi->scan_request = NULL;
	mutex_unlock(&wifi->lock);
	if (request)
		cfg80211_scan_done(request, &info);
}

static int wifi_scan(struct wiphy *wiphy, struct cfg80211_scan_request *request)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);
	int ret = 0;

	mutex_lock(&wifi->lock);
	if (READ_ONCE(wifi->stopping))
		ret = -ENODEV;
	else if (wifi->command_failed)
		ret = -EIO;
	else if (!wifi->configured)
		ret = -ENETDOWN;
	else if (wifi->scan_request || wifi->connecting ||
		 wifi->disconnect_pending)
		ret = -EBUSY;
	else {
		WRITE_ONCE(wifi->scan_abort, false);
		wifi->scan_request = request;
		schedule_work(&wifi->scan_work);
	}
	mutex_unlock(&wifi->lock);
	return ret;
}

static void wifi_abort_scan(struct wiphy *wiphy, struct wireless_dev *wdev)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);

	if (wdev == &wifi->wdev)
		WRITE_ONCE(wifi->scan_abort, true);
}

static void cancel_scan(struct centauri_t6050_wifi *wifi)
{
	struct cfg80211_scan_info info = { .aborted = true };
	struct cfg80211_scan_request *request;

	WRITE_ONCE(wifi->scan_abort, true);
	cancel_work_sync(&wifi->scan_work);
	mutex_lock(&wifi->lock);
	request = wifi->scan_request;
	wifi->scan_request = NULL;
	mutex_unlock(&wifi->lock);

	if (request)
		cfg80211_scan_done(request, &info);
}

static bool connect_needs_disconnect(bool roam_moving, u16 status)
{
	return roam_moving && status != WLAN_STATUS_SUCCESS;
}

static int connect_state_check(bool stopping, bool configured, bool connecting,
			       bool connected, bool scan_pending,
			       bool disconnect_pending, bool roam,
			       bool *leave_first)
{
	*leave_first = false;
	if (stopping)
		return -ENODEV;
	if (connected) {
		if (!roam)
			return -EALREADY;
		if (!configured || connecting || disconnect_pending)
			return -EBUSY;
		*leave_first = true;
		return 0;
	}
	if (roam)
		return -EBUSY;
	if (!configured || connecting || scan_pending || disconnect_pending)
		return -EBUSY;
	return 0;
}

static void cancel_connect_locked(struct centauri_t6050_wifi *wifi)
{
	bool roam;

	if (!wifi->connecting)
		return;
	roam = wifi->roam_moving;
	WRITE_ONCE(wifi->connecting, false);
	wifi->roam_moving = false;
	WRITE_ONCE(wifi->connected, false);
	memzero_explicit(wifi->connect_payload, sizeof(wifi->connect_payload));
	cfg80211_connect_timeout(wifi->netdev, wifi->bssid, wifi->request_ie,
				 wifi->request_ie_size, GFP_KERNEL,
				 NL80211_TIMEOUT_UNSPECIFIED);
	if (connect_needs_disconnect(roam, WLAN_STATUS_UNSPECIFIED_FAILURE)) {
		netif_carrier_off(wifi->netdev);
		cfg80211_disconnected(wifi->netdev, WLAN_REASON_DEAUTH_LEAVING,
				      NULL, 0, true, GFP_KERNEL);
	}
}

static int rsn_caps_offset(const u8 *body, size_t size)
{
	size_t offset = 6;
	u16 count;
	unsigned int i;

	for (i = 0; i < 2; i++) {
		if (offset + 2 > size)
			return -EINVAL;
		count = get_unaligned_le16(body + offset);
		offset += 2 + 4 * count;
		if (offset > size)
			return -EINVAL;
	}
	return offset + 2 <= size ? offset : -EINVAL;
}

/* The offset of the AKM list (its count) in an RSN element's body. */
static int rsn_akm_offset(const u8 *body, size_t size)
{
	size_t offset;
	u16 count;

	if (size < 8 || get_unaligned_le16(body) != 1)
		return -EINVAL;
	count = get_unaligned_le16(body + 6);
	offset = 8 + 4 * count;
	if (!count || offset + 2 > size)
		return -EINVAL;
	count = get_unaligned_le16(body + offset);
	if (!count || offset + 2 + 4 * count > size)
		return -EINVAL;
	return offset;
}

static bool rsn_lists_akm(const u8 *body, size_t size, u32 akm)
{
	int offset = rsn_akm_offset(body, size);
	unsigned int i;

	if (offset < 0)
		return false;
	for (i = 0; i < get_unaligned_le16(body + offset); i++)
		if (get_unaligned_be32(body + offset + 2 + 4 * i) == akm)
			return true;
	return false;
}

/*
 * The station's RSN element with akm as its only AKM. The firmware runs the
 * handshake and builds the association request from this element, so it names
 * the AKM of the connect command whatever the client's element listed.
 */
static int select_rsn(const u8 *body, size_t size, u32 akm, u8 *selected)
{
	size_t tail;
	int offset;

	offset = rsn_akm_offset(body, size);
	if (offset < 0)
		return offset;
	tail = offset + 2 + 4 * get_unaligned_le16(body + offset);
	if (tail + 2 > size)
		return -EINVAL;
	if (get_unaligned_be32(body + 2) != WLAN_CIPHER_SUITE_CCMP ||
	    get_unaligned_le16(body + 6) != 1 ||
	    get_unaligned_be32(body + 8) != WLAN_CIPHER_SUITE_CCMP)
		return -EOPNOTSUPP;
	/* A PMKID names a PMKSA of the AKM the client chose, not of another. */
	if (!rsn_lists_akm(body, size, akm) && tail + 4 <= size &&
	    get_unaligned_le16(body + tail + 2))
		return -EOPNOTSUPP;
	memcpy(selected, body, offset);
	put_unaligned_le16(1, selected + offset);
	put_unaligned_be32(akm, selected + offset + 2);
	memcpy(selected + offset + 6, body + tail, size - tail);
	return offset + 6 + size - tail;
}

/*
 * The connect command carries one authentication and AKM pair, in the bytes
 * at 0x46 and 0x47, and the pairwise cipher in the 16 bits at 0x48:
 * WPA2-Personal is open authentication with AKM 4 and the PMK at 0x4c,
 * WPA3-Personal is SAE authentication with AKM 8 and the password in TLV 313,
 * which the firmware runs SAE from; both use CCMP (4). A network without
 * security is open authentication with AKM 0 and cipher 0, with no key, no
 * RSN element TLV and no TLV 316 (the security roaming groups).
 */
#define CONNECT_AUTH_OPEN 0
#define CONNECT_AUTH_SAE 3
#define CONNECT_AKM_NONE 0
#define CONNECT_AKM_PSK 4
#define CONNECT_AKM_SAE 8
#define CONNECT_CIPHER_NONE 0
#define CONNECT_CIPHER_CCMP 4

/*
 * Classify a connect request: 1 for a network without security, 0 for a
 * request that asks for security, -EINVAL for a request that contradicts
 * itself. A network without security is an allow-list: open-system or
 * automatic authentication and nothing else, no privacy, no key, no WPA
 * versions, ciphers, AKMs, passphrase or RSN element. Static WEP (privacy,
 * a key or shared key authentication) is never rewritten as open.
 */
static int connect_classify(const struct cfg80211_connect_params *params)
{
	const struct cfg80211_crypto_settings *crypto = &params->crypto;
	bool security = crypto->wpa_versions || crypto->cipher_group ||
			crypto->n_ciphers_pairwise || crypto->n_akm_suites ||
			crypto->psk || crypto->sae_pwd_len ||
			cfg80211_find_ie(WLAN_EID_RSN, params->ie,
					 params->ie_len);
	bool key = params->key || params->key_len;

	if (key || params->auth_type == NL80211_AUTHTYPE_SHARED_KEY)
		return -EINVAL;
	if (security)
		return 0;
	if (params->privacy ||
	    (params->auth_type != NL80211_AUTHTYPE_OPEN_SYSTEM &&
	     params->auth_type != NL80211_AUTHTYPE_AUTOMATIC))
		return -EINVAL;
	return 1;
}

/*
 * 6 GHz admits WPA3-Personal only with management frame protection, so never
 * a network without security (@sae is false for it).
 */
static bool connect_band_allowed(enum nl80211_band band, bool sae, bool mfpc)
{
	return band != NL80211_BAND_6GHZ || (sae && mfpc);
}

/* The AKMs the connect command can name, in order of preference. */
static const u32 connect_akms[] = { WLAN_AKM_SUITE_SAE, WLAN_AKM_SUITE_PSK };

/* Whether the request offers akm and supplies its credential. */
static bool akm_usable(const struct cfg80211_crypto_settings *crypto, u32 akm)
{
	unsigned int i;

	for (i = 0; i < crypto->n_akm_suites; i++)
		if (crypto->akm_suites[i] == akm)
			return akm == WLAN_AKM_SUITE_SAE ? crypto->sae_pwd_len :
							   !!crypto->psk;
	return false;
}

/*
 * The AKM to connect with. A client that leaves the handshake to the driver
 * offers every AKM its profile allows (wpa_supplicant: the one it selected,
 * then the others) with the credentials it holds, and its RSN element (own)
 * names the one it selected. That one is used when its credential came with
 * the request. Otherwise the client selected an AKM that cannot be run for
 * it: SAE without a password (wpa_supplicant with a 64-digit PSK on a
 * WPA2/WPA3 transition network), or one the connect command has no code for
 * (PSK-SHA256). Then another offered AKM with a credential is used if the
 * target's RSN element (target, when the kernel holds its scan entry) offers
 * it as well; SAE needs management frame protection.
 */
static u32 connect_akm(const struct cfg80211_crypto_settings *crypto,
		       const u8 *own, size_t own_size, const u8 *target,
		       size_t target_size, bool mfpc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(connect_akms); i++)
		if (akm_usable(crypto, connect_akms[i]) &&
		    rsn_lists_akm(own, own_size, connect_akms[i]))
			return connect_akms[i];
	for (i = 0; i < ARRAY_SIZE(connect_akms); i++) {
		if (!akm_usable(crypto, connect_akms[i]))
			continue;
		if (connect_akms[i] == WLAN_AKM_SUITE_SAE && !mfpc)
			continue;
		if (!target_size ||
		    rsn_lists_akm(target, target_size, connect_akms[i]))
			return connect_akms[i];
	}
	return 0;
}

/* The target's RSN element, when the kernel holds its scan entry. */
static size_t target_rsn(struct wiphy *wiphy,
			 const struct cfg80211_connect_params *params, u8 *body)
{
	const struct element *element;
	struct cfg80211_bss *bss;
	size_t size = 0;

	bss = cfg80211_get_bss(wiphy, params->channel ?: params->channel_hint,
			       params->bssid ?: params->bssid_hint, params->ssid,
			       params->ssid_len, IEEE80211_BSS_TYPE_ESS,
			       IEEE80211_PRIVACY_ON);
	if (!bss)
		return 0;
	rcu_read_lock();
	element = ieee80211_bss_get_elem(bss, WLAN_EID_RSN);
	if (element) {
		size = element->datalen;
		memcpy(body, element->data, size);
	}
	rcu_read_unlock();
	cfg80211_put_bss(wiphy, bss);
	return size;
}

static void append_tlv(u8 *payload, size_t *size, u16 tag, const void *data,
		       u16 length)
{
	put_unaligned_le16(tag, payload + *size);
	put_unaligned_le16(length, payload + *size + 2);
	memcpy(payload + *size + 4, data, length);
	*size += 4 + length;
}

/*
 * The connect request names its target: nl80211 clients pass the BSSID and
 * channel they chose from their own scan results. The kernel's scan entry for
 * it may already be gone (a client's flushed scan expires every BSS its last
 * channel subset did not see), so the entry is looked up only when the
 * request names no target.
 */
static int wifi_connect(struct wiphy *wiphy, struct net_device *netdev,
			struct cfg80211_connect_params *params)
{
	static const u8 mld_defaults[14] = {
		1,    0,    1,	  0xff, 0xff, 0xff, 0xff,
		0xff, 0xff, 0xff, 0xff, 3,    0,    0,
	};

	/* TLV 304: the join mode, 5 for every join. */
	static const u8 join_mode = 5;
	/* TLV 316: no security roaming groups. */
	static const u8 roaming;
	static const __le32 connection_timeouts[] = {
		cpu_to_le32(260),   cpu_to_le32(6000), cpu_to_le32(2000),
		cpu_to_le32(15000), cpu_to_le32(300),
	};
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);
	const u8 *bssid = params->bssid ?: params->bssid_hint;
	struct ieee80211_channel *channel =
		params->channel ?: params->channel_hint;
	struct cfg80211_bss *bss;
	struct device *dev = wifi->control ? &wifi->control->pdev->dev : NULL;
	const u8 *rsn = NULL;
	u8 rsn_body[255], target[255], ssid[35];
	u8 *payload = wifi->connect_payload;
	size_t size = 130, rsn_size = 0, rsn_prefix, rsn_tail;
	int ret = 0, offset, band;
	bool sae = false, mfpc = false, open = false;
	bool roam = !!params->prev_bssid, leave_first = false;
	bool abort_roam = false;
	u8 password[2 + SAE_PASSWORD_MAX_LEN];
	u32 akm = 0;

	ret = connect_classify(params);
	if (ret < 0) {
		if (dev)
			dev_dbg(dev, "connect refused: contradictory request, privacy %d, auth type %d, key %zu bytes\n",
				params->privacy, params->auth_type,
				(size_t)params->key_len);
		goto validate_done;
	}
	open = ret;
	ret = 0;
	if (!params->ssid_len || params->ssid_len > 32 ||
	    params->ie_len > sizeof(wifi->request_ie) ||
	    (!open &&
	     (params->crypto.sae_pwd_len > SAE_PASSWORD_MAX_LEN ||
	      params->crypto.n_ciphers_pairwise != 1 ||
	      params->crypto.ciphers_pairwise[0] != WLAN_CIPHER_SUITE_CCMP ||
	      params->crypto.cipher_group != WLAN_CIPHER_SUITE_CCMP))) {
		if (dev)
			dev_dbg(dev, "connect refused: privacy %d, %d pairwise ciphers, first %08x, group %08x, %d AKMs, auth type %d, %zu bytes of elements\n",
				params->privacy, params->crypto.n_ciphers_pairwise,
				params->crypto.ciphers_pairwise[0],
				params->crypto.cipher_group,
				params->crypto.n_akm_suites, params->auth_type,
				params->ie_len);
		ret = -EOPNOTSUPP;
		goto validate_done;
	}
	if (open)
		goto validate_done;
	rsn = cfg80211_find_ie(WLAN_EID_RSN, params->ie, params->ie_len);
	if (!rsn) {
		if (dev)
			dev_dbg(dev, "connect refused: no RSN element\n");
		ret = -EINVAL;
		goto validate_done;
	}
	/*
	 * The station's own RSN element carries its management frame
	 * protection to the firmware; bit 7 of its capabilities is MFPC.
	 */
	offset = rsn_caps_offset(rsn + 2, rsn[1]);
	if (offset < 0) {
		if (dev)
			dev_dbg(dev, "connect refused: RSN element %*ph\n",
				rsn[1], rsn + 2);
		ret = -EINVAL;
		goto validate_done;
	}
	mfpc = get_unaligned_le16(rsn + 2 + offset) & BIT(7);
	akm = connect_akm(&params->crypto, rsn + 2, rsn[1], target,
			  target_rsn(wiphy, params, target), mfpc);
	ret = akm ? select_rsn(rsn + 2, rsn[1], akm, rsn_body) : -EOPNOTSUPP;
	if (ret < 0) {
		if (dev)
			dev_dbg(dev, "connect refused (%d): AKM %08x of %d offered (%08x %08x ...), PMK %d, SAE password %d, RSN element %*ph\n",
				ret, akm, params->crypto.n_akm_suites,
				params->crypto.akm_suites[0],
				params->crypto.akm_suites[1],
				!!params->crypto.psk, !!params->crypto.sae_pwd_len,
				rsn[1], rsn + 2);
		goto validate_done;
	}
	rsn_size = ret;
	sae = akm == WLAN_AKM_SUITE_SAE;
	ret = 0;
validate_done:
	if (ret < 0) {
		/*
		 * A roam request that cannot be admitted still tears down the
		 * current link so cfg80211 and iwd agree the station left.
		 */
		if (roam) {
			mutex_lock(&wifi->lock);
			abort_roam = wifi->connected && !READ_ONCE(wifi->stopping);
			mutex_unlock(&wifi->lock);
			if (abort_roam)
				wifi_roam_disconnect(wiphy, netdev);
		}
		return ret;
	}
	mutex_lock(&wifi->lock);
	ret = connect_state_check(READ_ONCE(wifi->stopping), wifi->configured,
				  wifi->connecting, wifi->connected,
				  !!wifi->scan_request,
				  wifi->disconnect_pending, roam, &leave_first);
	if (ret < 0) {
		abort_roam = roam && wifi->connected && !READ_ONCE(wifi->stopping);
		if (dev)
			dev_info_ratelimited(dev,
					     "Wi-Fi connect refused (%d): configured=%d connecting=%d connected=%d scan=%d disconnect_pending=%d prev_bssid=%d\n",
					     ret, wifi->configured,
					     wifi->connecting, wifi->connected,
					     !!wifi->scan_request,
					     wifi->disconnect_pending, roam);
		goto out;
	}
	/*
	 * The firmware cannot reassociate in place. Honor a roam (prev_bssid)
	 * by leaving the current AP first and joining the requested BSS while
	 * keeping carrier up; connect_worker reports the move via the connect
	 * result (and disconnects on failure) so cfg80211 and iwd stay in sync.
	 */
	if (leave_first) {
		mutex_unlock(&wifi->lock);
		if (dev)
			dev_info(dev, "Wi-Fi roam: leaving %pM for %pM\n",
				 params->prev_bssid, bssid);
		cancel_scan(wifi);
		cancel_work_sync(&wifi->link_work);
		mutex_lock(&wifi->lock);
		ret = connect_state_check(READ_ONCE(wifi->stopping),
					  wifi->configured, wifi->connecting,
					  wifi->connected, !!wifi->scan_request,
					  wifi->disconnect_pending, true,
					  &leave_first);
		if (ret < 0) {
			abort_roam = wifi->connected && !READ_ONCE(wifi->stopping);
			if (dev)
				dev_info_ratelimited(dev,
						     "Wi-Fi roam refused (%d): configured=%d connecting=%d connected=%d scan=%d disconnect_pending=%d\n",
						     ret, wifi->configured,
						     wifi->connecting,
						     wifi->connected,
						     !!wifi->scan_request,
						     wifi->disconnect_pending);
			goto out;
		}
	}

	if (bssid && channel) {
		memcpy(wifi->bssid, bssid, ETH_ALEN);
	} else {
		bss = cfg80211_get_bss(wiphy, channel, bssid, params->ssid,
				       params->ssid_len, IEEE80211_BSS_TYPE_ESS,
				       open ? IEEE80211_PRIVACY_OFF :
					      IEEE80211_PRIVACY_ON);
		if (!bss) {
			ret = -ENOENT;
			abort_roam = leave_first;
			goto out;
		}
		memcpy(wifi->bssid, bss->bssid, ETH_ALEN);
		channel = bss->channel;
		cfg80211_put_bss(wiphy, bss);
	}
	ret = firmware_band(channel->band);
	if (ret < 0) {
		abort_roam = leave_first;
		goto out;
	}
	band = ret;
	ret = 0;
	if (!connect_band_allowed(channel->band, sae, mfpc)) {
		if (dev)
			dev_dbg(dev, "connect refused: 6 GHz with AKM %08x, MFPC %d\n",
				akm, mfpc);
		ret = -EOPNOTSUPP;
		abort_roam = leave_first;
		goto out;
	}
	if (leave_first) {
		ret = roam_leave_locked(wifi, netdev);
		if (ret < 0 || READ_ONCE(wifi->stopping)) {
			wifi->disconnect_pending = false;
			netif_carrier_off(netdev);
			cfg80211_disconnected(netdev, WLAN_REASON_DEAUTH_LEAVING,
					      NULL, 0, true, GFP_KERNEL);
			if (!ret)
				ret = -ENODEV;
			goto out;
		}
	}
	wifi->connect_channel = channel;
	memcpy(wifi->ssid, params->ssid, params->ssid_len);
	wifi->ssid_len = params->ssid_len;
	memset(payload, 0, sizeof(wifi->connect_payload));
	payload[0] = 1;
	memcpy(payload + 1, wifi->bssid, ETH_ALEN);
	payload[7] = ieee80211_frequency_to_channel(channel->center_freq);

	payload[8] = band;
	if (open) {
		payload[0x46] = CONNECT_AUTH_OPEN;
		payload[0x47] = CONNECT_AKM_NONE;
		put_unaligned_le16(CONNECT_CIPHER_NONE, payload + 0x48);
	} else {
		payload[0x46] = sae ? CONNECT_AUTH_SAE : CONNECT_AUTH_OPEN;
		payload[0x47] = sae ? CONNECT_AKM_SAE : CONNECT_AKM_PSK;
		put_unaligned_le16(CONNECT_CIPHER_CCMP, payload + 0x48);
	}
	if (!open && !sae) {
		put_unaligned_le16(32, payload + 0x4a);
		memcpy(payload + 0x4c, params->crypto.psk, 32);
	}

	append_tlv(payload, &size, 304, &join_mode, 1);
	append_tlv(payload, &size, 63763, connection_timeouts,
		   sizeof(connection_timeouts));
	ssid[0] = 1;
	ssid[1] = 4;
	ssid[2] = params->ssid_len;
	memcpy(ssid + 3, params->ssid, params->ssid_len);
	append_tlv(payload, &size, 342, ssid, 3 + params->ssid_len);
	if (!open)
		append_tlv(payload, &size, WLAN_EID_RSN, rsn_body, rsn_size);
	if (sae) {
		put_unaligned_le16(params->crypto.sae_pwd_len, password);
		memcpy(password + 2, params->crypto.sae_pwd,
		       params->crypto.sae_pwd_len);
		append_tlv(payload, &size, 313, password,
			   2 + params->crypto.sae_pwd_len);
		memzero_explicit(password, sizeof(password));
	}

	if (!open)
		append_tlv(payload, &size, 316, &roaming, 1);
	append_tlv(payload, &size, 376, mld_defaults, sizeof(mld_defaults));
	wifi->connect_size = size;
	wifi->connect_open = open;

	if (open) {
		dev_dbg(dev, "join without security on %u MHz\n",
			channel->center_freq);
		memcpy(wifi->request_ie, params->ie, params->ie_len);
		wifi->request_ie_size = params->ie_len;
	} else {
		rsn_prefix = rsn - params->ie;
		rsn_tail = rsn_prefix + 2 + rsn[1];
		memcpy(wifi->request_ie, params->ie, rsn_prefix);
		wifi->request_ie[rsn_prefix] = WLAN_EID_RSN;
		wifi->request_ie[rsn_prefix + 1] = rsn_size;
		memcpy(wifi->request_ie + rsn_prefix + 2, rsn_body, rsn_size);
		memcpy(wifi->request_ie + rsn_prefix + 2 + rsn_size,
		       params->ie + rsn_tail, params->ie_len - rsn_tail);
		wifi->request_ie_size = params->ie_len - rsn[1] + rsn_size;
	}
	WRITE_ONCE(wifi->connect_abort, false);
	WRITE_ONCE(wifi->connecting, true);
	wifi->roam_moving = leave_first;
	wifi->connect_status = 0;
	wifi->connect_event = false;
	WRITE_ONCE(wifi->disconnect_event, false);
	schedule_work(&wifi->connect_work);
out:
	mutex_unlock(&wifi->lock);
	if (abort_roam)
		wifi_roam_disconnect(wiphy, netdev);
	return ret;
}

/*
 * cfg80211 records a connection against a BSS entry. When the client's scans
 * have expired the target's, inform one from the request until its beacons
 * (reported on ring 4 once associated) replace the elements.
 */
static struct cfg80211_bss *connected_bss(struct centauri_t6050_wifi *wifi)
{
	struct cfg80211_bss *bss;
	u8 ie[2 + IEEE80211_MAX_SSID_LEN];

	bss = cfg80211_get_bss(wifi->wiphy, wifi->connect_channel, wifi->bssid,
			       NULL, 0, IEEE80211_BSS_TYPE_ESS,
			       IEEE80211_PRIVACY_ANY);
	if (bss)
		return bss;
	ie[0] = WLAN_EID_SSID;
	ie[1] = wifi->ssid_len;
	memcpy(ie + 2, wifi->ssid, wifi->ssid_len);
	return cfg80211_inform_bss(wifi->wiphy, wifi->connect_channel,
				   CFG80211_BSS_FTYPE_UNKNOWN, wifi->bssid, 0,
				   WLAN_CAPABILITY_ESS |
					   (wifi->connect_open ?
						    0 :
						    WLAN_CAPABILITY_PRIVACY),
				   100, ie, 2 + wifi->ssid_len, -95 * 100,
				   GFP_KERNEL);
}

/*
 * Without the host power state the firmware treats the host as asleep, powers
 * the PHYs down and traps. Called with wifi->lock held.
 */
static void host_setup_commands(struct centauri_t6050_wifi *wifi)
{
	static const u8 awake[3] = {};
	static const u8 control_profile[] = { 0x54, 1, 10, 0, 0, 8, 0, 0,
					      0xff, 0xff, 0xff, 0xff, 1, 1 };
	struct device *dev = &wifi->control->pdev->dev;
	u8 lifetime[20] = {};
	int ret, i;

	if (!host_setup)
		return;
	if (!wifi->host_awake_sent) {
		ret = command(wifi, 6, awake, sizeof(awake));
		dev_dbg(dev, "host power state awake: rc=%d status=%u\n", ret,
			wifi->reply_status);
		wifi->host_awake_sent = !ret;
	}
	if (!(wifi->tx_defaults_applied & BIT(0))) {
		for (i = 0; i < 4; i++)
			put_unaligned_le32(2000000, lifetime + 4 + 4 * i);
		ret = command(wifi, 43, lifetime, sizeof(lifetime));
		if (!ret)
			wifi->tx_defaults_applied |= BIT(0);
		dev_dbg(dev, "TX packet lifetime defaults: rc=%d\n", ret);
	}
	if (!(wifi->tx_defaults_applied & BIT(1))) {
		ret = command(wifi, 52, control_profile, sizeof(control_profile));
		if (!ret)
			wifi->tx_defaults_applied |= BIT(1);
		dev_dbg(dev, "TX control profile defaults: rc=%d\n", ret);
	}
}

/*
 * The status of a failed join, from the firmware's AciWifiErrorCodeEnum (its
 * names are in the enum table of the firmware image's "_wcl" section): 1-99
 * is the 802.11 reason code of a deauthentication, 100-299 is 100 plus the
 * 802.11 status code of the AP's authentication or association response, and
 * from 300 on the firmware's own: among them the step that got no answer
 * (Timeout...), or that it gave up for a poor link (BadRfConditions...).
 */
#define JOIN_STATUS_AP 100
#define JOIN_STATUS_INTERNAL 300
#define JOIN_TIMEOUT_PROBE 305
#define JOIN_TIMEOUT_AUTH 306
#define JOIN_TIMEOUT_ASSOC 308
#define JOIN_BAD_RF_PROBE 352
#define JOIN_BAD_RF_AUTH 353
#define JOIN_BAD_RF_ASSOC 355

/* The step a join stopped at without an answer from the AP, or -1. */
static int join_timeout(u16 status)
{
	switch (status) {
	case JOIN_TIMEOUT_PROBE:
	case JOIN_BAD_RF_PROBE:
		return NL80211_TIMEOUT_SCAN;
	case JOIN_TIMEOUT_AUTH:
	case JOIN_BAD_RF_AUTH:
		return NL80211_TIMEOUT_AUTH;
	case JOIN_TIMEOUT_ASSOC:
	case JOIN_BAD_RF_ASSOC:
		return NL80211_TIMEOUT_ASSOC;
	}
	return -1;
}

/*
 * A client that picks the BSS itself (wpa_supplicant) ranks the 6 GHz BSSes
 * of a network first and tries them one after the other. Where the firmware
 * fails those joins, typically because the APs do not hear the station as
 * well as it hears them, the client gives up on the network after four
 * failures and never gets to its BSSes on the other bands. So when a 6 GHz
 * join fails and the network has a BSS on another band, its 6 GHz BSSes are
 * kept out of the scan results for a while: the client's next scan then
 * offers the other bands. A successful 6 GHz join ends that at once.
 */
#define AVOID_SECONDS 120

struct avoid_band {
	struct centauri_t6050_wifi *wifi;
	bool other_band;
};

/* Called for every BSS entry, under cfg80211's BSS lock. */
static void avoid_other_band(struct wiphy *wiphy, struct cfg80211_bss *bss,
			     void *data)
{
	struct avoid_band *band = data;
	struct centauri_t6050_wifi *wifi = band->wifi;
	const struct element *ssid;

	if (band->other_band || bss->channel->band == NL80211_BAND_6GHZ)
		return;
	rcu_read_lock();
	ssid = ieee80211_bss_get_elem(bss, WLAN_EID_SSID);
	band->other_band = ssid && ssid->datalen == wifi->ssid_len &&
			   !memcmp(ssid->data, wifi->ssid, wifi->ssid_len);
	rcu_read_unlock();
}

/* The 6 GHz join to wifi->bssid failed. Called with wifi->lock held. */
static void join_avoid_6ghz(struct centauri_t6050_wifi *wifi)
{
	struct avoid_band band = { .wifi = wifi };

	cfg80211_bss_iter(wifi->wiphy, NULL, avoid_other_band, &band);
	if (!band.other_band)
		return;
	memcpy(wifi->avoid_ssid, wifi->ssid, wifi->ssid_len);
	wifi->avoid_ssid_len = wifi->ssid_len;
	wifi->avoid_until = jiffies + AVOID_SECONDS * HZ;
	wifi->avoid_valid = true;
	dev_info(&wifi->control->pdev->dev,
		 "6 GHz join to %pM failed: not reporting this network's 6 GHz BSSes for %u s\n",
		 wifi->bssid, AVOID_SECONDS);
	avoid_unlink(wifi, NULL);
}

static void connect_worker(struct work_struct *work)
{
	struct centauri_t6050_wifi *wifi =
		container_of(work, struct centauri_t6050_wifi, connect_work);
	unsigned long deadline;
	u16 slot, status;
	int ret, timeout = -1;

	mutex_lock(&wifi->lock);
	if (READ_ONCE(wifi->connect_abort) || READ_ONCE(wifi->stopping)) {
		cancel_connect_locked(wifi);
		mutex_unlock(&wifi->lock);
		return;
	}
	host_setup_commands(wifi);
	drain(wifi);
	wifi->connect_event = false;
	WRITE_ONCE(wifi->disconnect_event, false);
	slot = wifi->command_head;
	ret = command(wifi, 131072, wifi->connect_payload, wifi->connect_size);
	memzero_explicit(wifi->connect_payload, sizeof(wifi->connect_payload));
	deadline = jiffies + msecs_to_jiffies(15000);
	while (!ret && !wifi->connect_event &&
	       !READ_ONCE(wifi->connect_abort) && !READ_ONCE(wifi->stopping) &&
	       time_before(jiffies, deadline)) {
		u32 stage;

		drain(wifi);

		if (wifi->disconnect_event)
			ret = -ENOTCONN;
		stage = readl(wifi->a.bar + 8);
		if (stage != 2) {
			if (!READ_ONCE(wifi->stopping) &&
			    !wifi->host_sleep_sent && !wifi->command_failed) {
				if (!wifi->stage_fault_logged) {
					wifi->stage_fault_logged = true;
					dev_err(&wifi->control->pdev->dev,
						"Wi-Fi Alpha firmware stopped during connect: stage=%#x\n",
						stage);
				}
				if (!wifi->pm_prepared)
					centauri_t6050_fault_report(wifi->control,
								    "connect: Alpha stage");
			}
			ret = -EIO;
		}
		usleep_range(1000, 2000);
	}
	if (READ_ONCE(wifi->connect_abort) || READ_ONCE(wifi->stopping))
		ret = -ECANCELED;
	else if (!ret && !wifi->connect_event)
		ret = -ETIMEDOUT;
	if (ret == -ENOTCONN)
		dev_warn(&wifi->control->pdev->dev,
			 "Wi-Fi connect to %pM: disconnect event, firmware status %u\n",
			 wifi->bssid, wifi->disconnect_status);
	else if (ret == -ETIMEDOUT)
		dev_warn(&wifi->control->pdev->dev,
			 "Wi-Fi connect to %pM: no connect event\n",
			 wifi->bssid);
	else if (ret && ret != -ECANCELED)
		command_refused(wifi, "connect", ret);
	else if (!ret && wifi->connect_status)
		dev_warn(&wifi->control->pdev->dev,
			 "Wi-Fi connect to %pM failed: firmware status %u\n",
			 wifi->bssid, wifi->connect_status);
	status = WLAN_STATUS_UNSPECIFIED_FAILURE;
	if (!ret && !wifi->connect_status) {
		status = WLAN_STATUS_SUCCESS;
	} else if (!ret) {
		/* The AP's own status code, or the step it did not answer. */
		if (wifi->connect_status > JOIN_STATUS_AP &&
		    wifi->connect_status < JOIN_STATUS_INTERNAL)
			status = wifi->connect_status - JOIN_STATUS_AP;
		timeout = join_timeout(wifi->connect_status);
	}
	/* The firmware failed the join, or never said how it ended. */
	if (wifi->connect_channel->band == NL80211_BAND_6GHZ &&
	    ((!ret && wifi->connect_status) || ret == -ETIMEDOUT ||
	     ret == -ENOTCONN))
		join_avoid_6ghz(wifi);
	bool roam = wifi->roam_moving;

	/*
	 * The station counters start before the data paths see the link, so
	 * that no frame counted after the publish lands in the baseline.
	 */
	if (status == WLAN_STATUS_SUCCESS)
		data_counters_read(wifi, &wifi->station_start);
	ps_invalidate(wifi);
	WRITE_ONCE(wifi->connected, status == WLAN_STATUS_SUCCESS);
	/* Order connected visible before clearing connecting for wifi_deauth(). */
	smp_wmb();
	WRITE_ONCE(wifi->connecting, false);
	wifi->roam_moving = false;
	wifi->station_signal_valid = false;
	if (wifi->connected) {
		if (wifi->connect_channel->band == NL80211_BAND_6GHZ)
			wifi->avoid_valid = false;
		wifi->connected_at = jiffies;
		wifi->station_signal_at = jiffies - HZ;
	}

	if (command_payload_consumed(wifi, slot))
		memzero_explicit(wifi->a.window + TX_BUFFER +
					 slot * BUFFER_SIZE,
				 BUFFER_SIZE);

	if (ret == -ECANCELED || ret == -ETIMEDOUT || timeout >= 0)
		cfg80211_connect_timeout(wifi->netdev, wifi->bssid,
					 wifi->request_ie,
					 wifi->request_ie_size, GFP_KERNEL,
					 timeout >= 0 ? timeout :
					 NL80211_TIMEOUT_UNSPECIFIED);
	else
		cfg80211_connect_bss(wifi->netdev, wifi->bssid,
				     status == WLAN_STATUS_SUCCESS ?
					     connected_bss(wifi) :
					     NULL,
				     wifi->request_ie, wifi->request_ie_size,
				     NULL, 0, status, GFP_KERNEL,
				     NL80211_TIMEOUT_UNSPECIFIED);
	if (connect_needs_disconnect(roam, status)) {
		netif_carrier_off(wifi->netdev);
		cfg80211_disconnected(wifi->netdev, WLAN_REASON_DEAUTH_LEAVING,
				      NULL, 0, true, GFP_KERNEL);
	}
	if (status == WLAN_STATUS_SUCCESS && !READ_ONCE(wifi->stopping)) {
		/*
		 * An autonomous band change leaves cfg80211 on the old BSS
		 * and can stop broadcast reception, including ARP requests.
		 * Leave roaming to the host, as on the other Centauri parts.
		 */
		int err = command(wifi, 0x20016, NULL, 0);

		if (err)
			command_refused(wifi, "disable autonomous roaming", err);

		/* The firmware ran the handshake; without security there is none. */
		if (!wifi->connect_open)
			cfg80211_port_authorized(wifi->netdev, wifi->bssid,
						 NULL, 0, GFP_KERNEL);
		netif_carrier_on(wifi->netdev);
		if (wifi->data_rings_open & BIT(5))
			netif_wake_queue(wifi->netdev);
		schedule_work(&wifi->link_work);
		/* A restore the firmware refused while the link was down. */
		if (wifi->ps_suppressed)
			mod_delayed_work(system_percpu_wq, &wifi->ps_work, 0);
	}
	mutex_unlock(&wifi->lock);
}

/*
 * Whether a control, event or scan ring holds a message the link worker has
 * not taken: a hint, read without wifi->lock.
 */
static bool control_pending(struct centauri_t6050_wifi *wifi)
{
	unsigned int ring;

	for (ring = 2; ring <= 4; ring++) {
		u16 slot = READ_ONCE(wifi->rx_next[ring]);
		const u8 *descriptor = wifi->a.window + TR_BASE +
				       (ring - 1) * RING_SPAN + slot * 16;

		if (READ_ONCE(descriptor[15]) & 4)
			return true;
	}
	return false;
}

irqreturn_t centauri_t6050_alpha_irq(int irq, void *data)
{
	struct centauri_t6050 *c = data;
	struct centauri_t6050_wifi *wifi = smp_load_acquire(&c->wifi);
	bool data_only;

	/* Pairs with the release in register: data_irq[] is set before. */
	if (!wifi || !smp_load_acquire(&wifi->irq_ready) ||
	    READ_ONCE(wifi->stopping) || READ_ONCE(wifi->transport_paused))
		return IRQ_HANDLED;
	if (READ_ONCE(c->alpha_irq_wake))
		pm_wakeup_hard_event(&c->pdev->dev);
	/*
	 * The data vectors go straight to rx_napi, whose poll takes both the
	 * TX completions and the RX ring. The link worker runs for every
	 * other vector, for a control message seen on a data vector, and
	 * whenever rx_napi cannot take the data rings.
	 */
	data_only = irq == wifi->data_irq[0] || irq == wifi->data_irq[1];
	if (READ_ONCE(wifi->rx_napi_on) && !READ_ONCE(wifi->data_paused))
		napi_schedule(&wifi->rx_napi);
	else
		data_only = false;
	if (!data_only || control_pending(wifi))
		schedule_work(&wifi->link_work);
	return IRQ_HANDLED;
}

static void link_worker(struct work_struct *work)
{
	struct centauri_t6050_wifi *wifi =
		container_of(work, struct centauri_t6050_wifi, link_work);
	bool disconnected, was_connected;
	u32 stage;

	mutex_lock(&wifi->lock);
	if (READ_ONCE(wifi->transport_paused)) {
		mutex_unlock(&wifi->lock);
		return;
	}
	was_connected = wifi->connected;
	/*
	 * Drain only while Alpha runs: with the firmware stopped, the data
	 * paths in drain() find it so (data_ready()) and wake this worker
	 * again, without end while no fault closes the transport.
	 */
	stage = readl(wifi->a.bar + 8);
	if (stage == 2) {
		drain(wifi);
		wifi->stage_fault_logged = false;
	} else if (!READ_ONCE(wifi->stopping) && !wifi->host_sleep_sent &&
		   !wifi->command_failed) {
		if (!wifi->stage_fault_logged) {
			wifi->stage_fault_logged = true;
			dev_err(&wifi->control->pdev->dev,
				"Wi-Fi Alpha firmware stopped: stage=%#x\n", stage);
		}
		if (!wifi->pm_prepared)
			centauri_t6050_fault_report(wifi->control,
						    "link: Alpha stage");
	}
	disconnected = wifi->command_failed || wifi->disconnect_event ||
		       READ_ONCE(wifi->stopping) || stage != 2;
	if (disconnected)
		WRITE_ONCE(wifi->connected, false);
	if (disconnected && was_connected) {
		netif_stop_queue(wifi->netdev);
		data_tx_flush(wifi);
		netif_carrier_off(wifi->netdev);
		cfg80211_disconnected(wifi->netdev, WLAN_REASON_UNSPECIFIED,
				      NULL, 0, false, GFP_KERNEL);
	}
	mutex_unlock(&wifi->lock);
}

static int wait_disconnect(struct centauri_t6050_wifi *wifi)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(5000);

	while (wifi->disconnect_pending) {
		u32 stage;

		drain(wifi);
		if (READ_ONCE(wifi->stopping))
			return -EIO;
		stage = readl(wifi->a.bar + 8);
		if (stage != 2) {
			if (!wifi->host_sleep_sent && !wifi->command_failed) {
				if (!wifi->stage_fault_logged) {
					wifi->stage_fault_logged = true;
					dev_err(&wifi->control->pdev->dev,
						"Wi-Fi Alpha firmware stopped during disconnect: stage=%#x\n",
						stage);
				}
				if (!wifi->pm_prepared)
					centauri_t6050_fault_report(wifi->control,
								    "disconnect: Alpha stage");
			}
			return -EIO;
		}
		if (!wifi->disconnect_pending)
			break;
		if (time_after_eq(jiffies, deadline))
			return -ETIMEDOUT;
		usleep_range(500, 1000);
	}
	return 0;
}

static bool data_tx_in_flight(struct centauri_t6050_wifi *wifi)
{
	bool busy = false;
	unsigned int i;

	spin_lock_bh(&wifi->data_tx_lock);
	for (i = 0; i < DATA_TX_SLOTS && !busy; i++)
		busy = wifi->data_tx_busy[i];
	spin_unlock_bh(&wifi->data_tx_lock);
	return busy;
}

static void drain_tx_in_flight(struct centauri_t6050_wifi *wifi)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(100);

	lockdep_assert_held(&wifi->lock);
	while (data_tx_in_flight(wifi) && time_before(jiffies, deadline)) {
		drain(wifi);
		if (!data_tx_in_flight(wifi) || wifi->command_failed ||
		    READ_ONCE(wifi->stopping) || readl(wifi->a.bar + 8) != 2)
			break;
		usleep_range(500, 1000);
	}
	if (data_tx_in_flight(wifi))
		drain(wifi);
}

/*
 * Leave the current AP in firmware without dropping netdev carrier or emitting
 * cfg80211_disconnected(): wifi_connect() immediately follows with a join to
 * the roam target and connect_worker() reports the move (or disconnects on
 * failure). Caller holds wifi->lock.
 */
static int roam_leave_locked(struct centauri_t6050_wifi *wifi,
			     struct net_device *netdev)
{
	u8 payload[16] = {};
	bool submitted = false, replied;
	u16 status = 0;
	int ret;

	put_unaligned_le16(WLAN_REASON_DEAUTH_LEAVING, payload);
	put_unaligned_le16(328, payload + 8);
	put_unaligned_le16(4, payload + 10);
	put_unaligned_le32(10, payload + 12);
	if (READ_ONCE(wifi->stopping))
		return -ENODEV;
	wifi->disconnect_pending = true;
	ret = command_reply(wifi, 131073, payload, sizeof(payload), NULL, NULL,
			    &submitted);
	replied = submitted && (!ret || ret == -EREMOTEIO);
	if (replied)
		status = wifi->reply_status;
	if (!ret && wifi->disconnect_pending && (wifi->reply_command & BIT(30)))
		ret = wait_disconnect(wifi);
	else if (ret != -EIO && ret != -ETIMEDOUT)
		wifi->disconnect_pending = false;

	WRITE_ONCE(wifi->connected, false);
	ps_invalidate(wifi);
	netif_stop_queue(netdev);
	data_tx_flush(wifi);
	if (!READ_ONCE(wifi->stopping))
		drain_tx_in_flight(wifi);
	return ret == -EREMOTEIO && status == 326 ? 0 : ret;
}

static int wifi_disconnect(struct wiphy *wiphy, struct net_device *netdev,
			   u16 reason)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);
	struct centauri_wifi_disconnect_receipt receipt = { .seen = true };
	u8 payload[16] = {};
	bool connected;
	int ret;

	WRITE_ONCE(wifi->connect_abort, true);
	cancel_scan(wifi);
	cancel_work_sync(&wifi->connect_work);
	mutex_lock(&wifi->lock);
	cancel_connect_locked(wifi);
	put_unaligned_le16(reason, payload);
	put_unaligned_le16(328, payload + 8);
	put_unaligned_le16(4, payload + 10);

	put_unaligned_le32(10, payload + 12);
	receipt.stopping_skip = READ_ONCE(wifi->stopping);
	wifi->disconnect_pending = !receipt.stopping_skip;
	ret = receipt.stopping_skip ? 0 :
		command_reply(wifi, 131073, payload, sizeof(payload), NULL, NULL,
			      &receipt.submitted);
	receipt.command_error = ret;
	receipt.replied = receipt.submitted && (!ret || ret == -EREMOTEIO);
	if (receipt.replied) {
		receipt.status = wifi->reply_status;
		receipt.reply_command = wifi->reply_command;
	}
	if (!ret && wifi->disconnect_pending && (wifi->reply_command & BIT(30))) {
		receipt.waited = true;
		ret = wait_disconnect(wifi);
	} else if (ret != -EIO && ret != -ETIMEDOUT) {
		wifi->disconnect_pending = false;
	}
	receipt.error = ret == -EREMOTEIO && receipt.status == 326 ? 0 : ret;
	/* Preserve the first failure, including its original command evidence. */
	if (wifi->pm_prepared && !wifi->pm_disconnect.error)
		wifi->pm_disconnect = receipt;

	connected = wifi->connected;
	WRITE_ONCE(wifi->connected, false);
	netif_stop_queue(netdev);
	data_tx_flush(wifi);
	if (!READ_ONCE(wifi->stopping))
		drain_tx_in_flight(wifi);
	netif_carrier_off(netdev);
	if (connected)
		cfg80211_disconnected(netdev, reason, NULL, 0, true,
				      GFP_KERNEL);
	mutex_unlock(&wifi->lock);
	cancel_work_sync(&wifi->link_work);
	return receipt.error;
}

static int deauth_request_check(bool same_netdev, bool connecting,
				bool connected, const u8 *cur_bssid,
				const struct cfg80211_deauth_request *request)
{
	if (!same_netdev)
		return -ENODEV;
	if (request->ie_len || request->local_state_change)
		return -EOPNOTSUPP;
	if ((!connecting && !connected) ||
	    !ether_addr_equal(request->bssid, cur_bssid))
		return -ENOTCONN;
	return 0;
}

/*
 * iwd cancels an in-flight FullMAC NL80211_CMD_CONNECT with
 * NL80211_CMD_DEAUTHENTICATE before the association event arrives. Route a
 * matching cancel or teardown through wifi_disconnect() without advertising
 * softmac auth/assoc.
 */
static int wifi_deauth(struct wiphy *wiphy, struct net_device *netdev,
		       struct cfg80211_deauth_request *request)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);
	bool connecting;
	int ret;

	/*
	 * Called under wiphy_lock, which also serializes wifi_connect() writes
	 * to wifi->bssid. Avoid taking wifi->lock here: connect_worker() holds
	 * it while polling the firmware join, so wifi_disconnect() must set
	 * connect_abort first.
	 */
	connecting = READ_ONCE(wifi->connecting);
	/* Pairs with smp_wmb() in connect_worker() before clearing connecting. */
	smp_rmb();
	ret = deauth_request_check(netdev == wifi->netdev, connecting,
				   READ_ONCE(wifi->connected), wifi->bssid,
				   request);
	if (ret == -ENOTCONN && ether_addr_equal(request->bssid, wifi->bssid)) {
		/*
		 * connect_worker() and link_worker() clear connecting/connected
		 * before queuing their terminal cfg80211 notifications. Flush
		 * both so cfg80211_mlme_deauth() drains any pending failure or
		 * disconnect event before an immediate reconnect can race it.
		 */
		flush_work(&wifi->connect_work);
		flush_work(&wifi->link_work);
		return -ENOTCONN;
	}
	if (ret)
		return ret;
	return wifi_disconnect(wiphy, netdev, request->reason_code);
}

static int wifi_roam_disconnect(struct wiphy *wiphy, struct net_device *netdev)
{
	return wifi_disconnect(wiphy, netdev, WLAN_REASON_DEAUTH_LEAVING);
}

/* Control PM callbacks hold the bound control instance alive. */
void centauri_t6050_wifi_pm_prepare(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;

	if (!wifi)
		return;
	mutex_lock(&wifi->lock);
	wifi->pm_disconnect = (struct centauri_wifi_disconnect_receipt) {};
	wifi->pm_wowlan_armed = false;
	wifi->pm_prepared = true;
	mutex_unlock(&wifi->lock);
}

int centauri_t6050_wifi_pm_error(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;
	int ret = 0;

	if (!wifi)
		return 0;
	mutex_lock(&wifi->lock);
	if (wifi->pm_prepared)
		ret = wifi->pm_disconnect.error;
	mutex_unlock(&wifi->lock);
	return ret;
}

bool centauri_t6050_wifi_pm_disconnected(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;
	bool disconnected = false;

	if (!wifi)
		return false;
	mutex_lock(&wifi->lock);
	if (wifi->pm_prepared)
		disconnected = wifi->pm_disconnect.seen;
	mutex_unlock(&wifi->lock);
	return disconnected;
}

bool centauri_t6050_wifi_wowlan_armed(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;
	bool armed;

	if (!wifi)
		return false;
	mutex_lock(&wifi->lock);
	armed = wifi->pm_wowlan_armed;
	mutex_unlock(&wifi->lock);
	return armed;
}

bool centauri_t6050_wifi_stalled(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;
	bool stalled = false;

	if (!wifi)
		return false;
	mutex_lock(&wifi->lock);
	if (!READ_ONCE(wifi->stopping) && !READ_ONCE(wifi->transport_paused) &&
	    !wifi->host_sleep_sent && !wifi->pm_prepared)
		stalled = wifi->command_failed ||
			  readl(wifi->a.bar + 8) != 2 ||
			  (wifi->command_head + 1) % ring_size[1] ==
				  index_read(wifi, 1, 1);
	mutex_unlock(&wifi->lock);
	return stalled;
}

void centauri_t6050_wifi_mark_failed(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;

	if (!wifi)
		return;
	mutex_lock(&wifi->lock);
	WRITE_ONCE(wifi->stopping, true);
	data_tx_fail(wifi);
	data_quiesce(wifi);
	mutex_unlock(&wifi->lock);
}

void centauri_t6050_wifi_pm_complete(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;

	if (!wifi)
		return;
	mutex_lock(&wifi->lock);
	/* Keep the receipt until the next prepare; it is not a sleep proof. */
	wifi->pm_wowlan_armed = false;
	wifi->pm_prepared = false;
	mutex_unlock(&wifi->lock);
}

#ifdef CONFIG_PM
/*
 * Keep the STA association alive across firmware sleep when userspace arms
 * generic WoWLAN ("any"), without advertising magic-packet or disconnect wake
 * triggers that are not programmed into the firmware.
 */
static const struct wiphy_wowlan_support centauri_t6050_wowlan_support = {
	.flags = WIPHY_WOWLAN_ANY,
};
#endif

static u32 alpha_sleep_status(struct centauri_t6050_wifi *wifi)
{
	return le32_to_cpu(READ_ONCE(*(__le32 *)(wifi->a.context + 0x70)));
}

static int alpha_transport_state(struct centauri_t6050_wifi *wifi, bool asleep)
{
	u32 status;
	int ret;

	lockdep_assert_held(&wifi->lock);
	if (readl(wifi->a.bar + 8) != 2 || readl(wifi->a.bar + 0xc) != 2)
		return -EIO;
	dma_wmb();
	writel(asleep ? 3 : 0, wifi->a.bar + 0x1024);
	ret = read_poll_timeout(alpha_sleep_status, status,
				(asleep ? status == 3 : status <= 1) ||
				readl(wifi->a.bar + 8) != 2,
				100, 2000000, false, wifi);
	dma_rmb();
	if (readl(wifi->a.bar + 8) != 2)
		ret = -EIO;
	dev_dbg(&wifi->control->pdev->dev,
		"Alpha ACIPC host %s: ret=%d status=%u exec=%u ipc=%u\n",
		asleep ? "sleep" : "wake", ret, status,
		readl(wifi->a.bar + 8), readl(wifi->a.bar + 0xc));
	return ret;
}

#define CEN_HOST_EVENTS_LEGACY	85
#define CEN_HOST_EVENTS_FULL	91

static int alpha_host_power_send(struct centauri_t6050_wifi *wifi, bool asleep,
				 u8 event_count)
{
	static const u8 sleep_events[] = { 24, 26, 27, 15, 51, 8, 9, 10, 84 };
	u8 payload[3 + 5 + 4 + 1 + CEN_HOST_EVENTS_FULL] = {};
	u8 events[1 + CEN_HOST_EVENTS_FULL] = {};
	u8 sleep_option = 1;
	u16 state = 0;
	u8 hint = 0;
	size_t size = 3;
	unsigned int i;
	int ret;

	lockdep_assert_held(&wifi->lock);
	if (readl(wifi->a.bar + 8) != 2)
		return -EIO;
	if (asleep) {
		state = wifi->connected ? 1 : 3;
		hint = state;
		put_unaligned_le16(state, payload);
		payload[2] = hint;
		append_tlv(payload, &size, 303, &sleep_option, sizeof(sleep_option));
		events[0] = ARRAY_SIZE(sleep_events);
		memcpy(events + 1, sleep_events, sizeof(sleep_events));
	} else {
		events[0] = event_count;
		for (i = 0; i < event_count; i++)
			events[i + 1] = i;
	}
	append_tlv(payload, &size, 280, events, 1 + event_count);
	ret = command(wifi, 6, payload, size);
	dev_dbg(&wifi->control->pdev->dev,
		"Alpha firmware host %s (connected=%d state=%u events=%u tlv280=%u): ret=%d status=%u exec=%u\n",
		asleep ? "sleep" : "awake", wifi->connected, state,
		events[0], 1 + event_count, ret, wifi->reply_status,
		readl(wifi->a.bar + 8));
	return ret;
}

static int alpha_host_power(struct centauri_t6050_wifi *wifi, bool asleep)
{
	u16 full_status;
	int ret;

	if (asleep)
		return alpha_host_power_send(wifi, true, CEN_HOST_EVENTS_LEGACY);

	ret = alpha_host_power_send(wifi, false, CEN_HOST_EVENTS_FULL);
	if (ret == -EREMOTEIO && readl(wifi->a.bar + 8) == 2) {
		full_status = wifi->reply_status;
		ret = alpha_host_power_send(wifi, false, CEN_HOST_EVENTS_LEGACY);
		if (!ret && !wifi->host_events_fallback_logged) {
			wifi->host_events_fallback_logged = true;
			dev_info(&wifi->control->pdev->dev,
				 "Alpha host wake fell back from %u to %u events (status=%u)\n",
				 CEN_HOST_EVENTS_FULL, CEN_HOST_EVENTS_LEGACY,
				 full_status);
		}
	}
	return ret;
}

static int alpha_resume_locked(struct centauri_t6050_wifi *wifi)
{
	int ret;

	ASSERT_RTNL();
	lockdep_assert_held(&wifi->lock);
	if (wifi->transport_sleep_sent) {
		ret = alpha_transport_state(wifi, false);
		if (ret)
			return ret;
		wifi->transport_sleep_sent = false;
	}
	if (wifi->host_sleep_sent) {
		/* Under the mutex, only the wake command can pass the gate. */
		wifi->host_sleep_sent = false;
		ret = alpha_host_power(wifi, false);
		if (ret) {
			wifi->host_sleep_sent = true;
			return ret;
		}
	}
	if (wifi->regulatory_deferred) {
		if (wifi->configured && wifi->country_deferred[0])
			country_set(wifi, wifi->country_deferred);
		memset(wifi->country_deferred, 0, sizeof(wifi->country_deferred));
		wifi->regulatory_deferred = false;
		channels_apply(wifi);
		if (wifi->command_failed)
			return -EIO;
	}
	WRITE_ONCE(wifi->transport_paused, false);
	WRITE_ONCE(wifi->tx_paused, false);
	data_unquiesce(wifi);
	wifi->station_signal_valid = false;
	if (wifi->connected && !READ_ONCE(wifi->stopping)) {
		if (!wifi->disconnect_event && netif_running(wifi->netdev) &&
		    (wifi->data_rings_open & BIT(5)))
			netif_wake_queue(wifi->netdev);
		schedule_work(&wifi->link_work);
	}
	return 0;
}

static void ps_end_hold(struct centauri_t6050_wifi *wifi)
{
	WRITE_ONCE(wifi->ps_suppressed, false);
	/*
	 * Pair with atomic_fetch_or() in ps_note(). Either it sees the hold
	 * end or we see activity that arrived during the restore.
	 */
	smp_mb();
	if (atomic_read(&wifi->ps_pending))
		mod_delayed_work(system_percpu_wq, &wifi->ps_work, 0);
}

/*
 * Match mac80211's default dynamic PS timeout for sparse exchanges. Only a
 * volume burst starts the longer hold. Keep its rate-based renewal, but
 * never let a lone exchange renew it for another two seconds.
 */
static unsigned long ps_delay(struct centauri_t6050_wifi *wifi, unsigned long now,
			      unsigned long frames, int activity)
{
	unsigned long elapsed = now - wifi->ps_sampled_at;
	unsigned long age;

	if (!wifi->ps_suppressed) {
		wifi->ps_long_hold = false;
		wifi->ps_until = now;
	}
	if ((activity & PS_BURST) ||
	    (wifi->ps_long_hold && elapsed &&
	     (frames - wifi->ps_frames) * HZ >= PS_IDLE_FRAMES * elapsed)) {
		wifi->ps_long_hold = true;
		wifi->ps_until = now + PS_IDLE_TIME;
	} else if (activity & PS_EXCHANGE) {
		/* Include time spent waiting for the worker or the mutex. */
		age = min(now - READ_ONCE(wifi->ps_rx.last_unicast),
			  now - READ_ONCE(wifi->ps_tx.last_unicast));
		if (age < PS_EXCHANGE_TIME &&
		    time_after(now + PS_EXCHANGE_TIME - age, wifi->ps_until)) {
			wifi->ps_long_hold = false;
			wifi->ps_until = now + PS_EXCHANGE_TIME - age;
		}
	}
	if (time_before(now, wifi->ps_until))
		return min(PS_SAMPLE, wifi->ps_until - now);
	return 0;
}

/*
 * Sample active holds until expiry. Retry a refused restore at the next
 * sample or association. Suspend cancels the worker and ps_restart() picks
 * up pending activity and active holds on resume or a failed suspend.
 */
static void ps_worker(struct work_struct *work)
{
	struct centauri_t6050_wifi *wifi =
		container_of(to_delayed_work(work), struct centauri_t6050_wifi,
			     ps_work);
	struct net_device_stats counters;
	unsigned long frames, now, delay = 0;
	int activity, ret;
	u8 mode;

	mutex_lock(&wifi->lock);
	data_counters_read(wifi, &counters);
	frames = counters.rx_packets + counters.tx_packets;
	activity = atomic_xchg(&wifi->ps_pending, 0);
	now = jiffies;
	if (READ_ONCE(wifi->stopping) || wifi->command_failed ||
	    !wifi->configured || READ_ONCE(wifi->tx_paused) ||
	    READ_ONCE(wifi->transport_paused) || wifi->host_sleep_sent)
		goto out;
	if (wifi->ps_user && wifi->connected &&
	    (!wifi->ps_suppressed || wifi->ps_hold_gen == wifi->ps_gen))
		delay = ps_delay(wifi, now, frames, activity);
	if (!wifi->ps_suppressed) {
		mode = 3;
		if (!delay || command(wifi, 7, &mode, sizeof(mode)))
			goto out;
		WRITE_ONCE(wifi->ps_suppressed, true);
		wifi->ps_hold_gen = wifi->ps_gen;
	} else if (!delay) {
		mode = 0;
		ret = wifi->ps_user ? command(wifi, 7, &mode, sizeof(mode)) : 0;
		if (!ret || wifi->command_failed || READ_ONCE(wifi->stopping))
			ps_end_hold(wifi);
		else if (wifi->connected)
			delay = PS_SAMPLE;
	}
	wifi->ps_frames = frames;
	wifi->ps_sampled_at = now;
	if (delay) {
		unsigned long spent = jiffies - now;

		schedule_delayed_work(&wifi->ps_work, delay - min(delay, spent));
	}
out:
	mutex_unlock(&wifi->lock);
}

static void ps_restart(struct centauri_t6050_wifi *wifi)
{
	/* An aborted suspend can cancel the worker before it takes pending activity. */
	if (READ_ONCE(wifi->ps_suppressed) || atomic_read(&wifi->ps_pending))
		schedule_delayed_work(&wifi->ps_work, 0);
}

static int alpha_suspend(struct centauri_t6050 *c,
			 struct centauri_t6050_wifi *wifi)
{
	unsigned int i;
	int ret;

	mutex_lock(&wifi->lock);
	if (!wifi->configured || wifi->command_failed || READ_ONCE(wifi->stopping) ||
	    readl(wifi->a.bar + 8) != 2 || readl(wifi->a.bar + 0xc) != 2) {
		mutex_unlock(&wifi->lock);
		return -EIO;
	}
	WRITE_ONCE(wifi->tx_paused, true);
	mutex_unlock(&wifi->lock);

	netif_tx_disable(wifi->netdev);
	cancel_scan(wifi);
	cancel_work_sync(&wifi->connect_work);
	/* tx_paused keeps a late ps_work away from the firmware. */
	cancel_delayed_work_sync(&wifi->ps_work);

	mutex_lock(&wifi->lock);
	if (!wifi->configured || wifi->command_failed || READ_ONCE(wifi->stopping) ||
	    readl(wifi->a.bar + 8) != 2 || readl(wifi->a.bar + 0xc) != 2) {
		WRITE_ONCE(wifi->tx_paused, false);
		mutex_unlock(&wifi->lock);
		return -EIO;
	}
	drain_tx_in_flight(wifi);
	if (data_tx_in_flight(wifi) || wifi->command_failed ||
	    READ_ONCE(wifi->stopping) || readl(wifi->a.bar + 8) != 2) {
		ret = data_tx_in_flight(wifi) ? -EBUSY : -EIO;
		dev_warn(&c->pdev->dev,
			 "Alpha TX drain did not settle before sleep (%d); falling back to warm-reset sleep\n",
			 ret);
		goto out_unpause;
	}
	/* From here on only this thread talks to the firmware. */
	data_quiesce(wifi);
	ret = alpha_host_power(wifi, true);
	if (ret)
		goto out_unpause;
	wifi->host_sleep_sent = true;
	WRITE_ONCE(wifi->transport_paused, true);
	mutex_unlock(&wifi->lock);

	for (i = 0; i < c->alpha_irqs.count; i++)
		synchronize_irq(pci_irq_vector(c->alpha_irqs.pdev, i));
	cancel_work_sync(&wifi->link_work);
	/*
	 * A burst the data paths saw before data_quiesce() is stale after
	 * resume; ps_restart() starts ps_work again for a hold.
	 */
	cancel_delayed_work_sync(&wifi->ps_work);
	atomic_set(&wifi->ps_pending, 0);

	/* Match the regulatory notifier's lock order for suspend unwind. */
	rtnl_lock();
	/*
	 * The interrupts are quiet, so nothing schedules rx_napi any more:
	 * let a poll still running finish before the transport sleeps. Under
	 * RTNL the interface cannot go up or down, and a disabled NAPI would
	 * never look idle, so rx_napi_on decides.
	 */
	if (READ_ONCE(wifi->rx_napi_on))
		napi_synchronize(&wifi->rx_napi);
	mutex_lock(&wifi->lock);
	ret = alpha_transport_state(wifi, true);
	if (!ret) {
		/* Both rings are quiesced. Jiffies do not count time asleep. */
		wifi->ps_rx.last_unicast = 0;
		wifi->ps_tx.last_unicast = 0;
		wifi->transport_sleep_sent = true;
		mutex_unlock(&wifi->lock);
		rtnl_unlock();
		return 0;
	}
	if (alpha_resume_locked(wifi)) {
		dev_warn(&c->pdev->dev,
			 "Alpha host wake failed during suspend unwind\n");
		WRITE_ONCE(wifi->stopping, true);
		wifi->command_failed = true;
	}
	mutex_unlock(&wifi->lock);
	rtnl_unlock();
	return ret;

out_unpause:
	WRITE_ONCE(wifi->tx_paused, false);
	data_unquiesce(wifi);
	/* Not after a command fault in the sleep commands above. */
	if (data_tx_open(wifi) && (wifi->data_rings_open & BIT(5)))
		netif_wake_queue(wifi->netdev);
	mutex_unlock(&wifi->lock);
	return ret;
}

int centauri_t6050_wifi_suspend(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;
	int ret;

	if (!wifi)
		return 0;
	ret = alpha_suspend(c, wifi);
	if (ret)
		ps_restart(wifi);
	return ret;
}

int centauri_t6050_wifi_resume(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;
	int ret;

	if (!wifi)
		return 0;
	rtnl_lock();
	mutex_lock(&wifi->lock);
	ret = alpha_resume_locked(wifi);
	mutex_unlock(&wifi->lock);
	rtnl_unlock();
	if (!ret)
		ps_restart(wifi);
	return ret;
}

static bool s2idle_resume_can_kick(bool configured, bool stopping,
				   bool command_failed, bool transport_paused,
				   bool data_paused, bool host_sleep_sent)
{
	return configured && !stopping && !command_failed &&
	       !transport_paused && !data_paused && !host_sleep_sent;
}

void centauri_t6050_wifi_s2idle_resume(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;

	if (!wifi)
		return;
	mutex_lock(&wifi->lock);
	wifi->pm_wowlan_armed = false;
	if (!s2idle_resume_can_kick(wifi->configured,
				    READ_ONCE(wifi->stopping),
				    READ_ONCE(wifi->command_failed),
				    READ_ONCE(wifi->transport_paused),
				    READ_ONCE(wifi->data_paused),
				    wifi->host_sleep_sent)) {
		mutex_unlock(&wifi->lock);
		return;
	}
	if (wifi->scan_request)
		wifi->station_signal_at = jiffies - HZ;
	else
		wifi->station_signal_valid = false;
	if (READ_ONCE(wifi->rx_napi_on))
		data_rx_schedule(wifi);
	if (wifi->connected && !wifi->disconnect_event &&
	    !READ_ONCE(wifi->tx_paused) && wifi->netdev &&
	    netif_running(wifi->netdev) && (wifi->data_rings_open & BIT(5)))
		netif_wake_queue(wifi->netdev);
	schedule_work(&wifi->link_work);
	mutex_unlock(&wifi->lock);
}

static int wifi_suspend(struct wiphy *wiphy, struct cfg80211_wowlan *wowlan)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);
	int ret = 0;

	mutex_lock(&wifi->lock);
	if (wowlan) {
		ret = (wowlan->any && wifi->connected && !wifi->connecting &&
		       !wifi->disconnect_pending && !wifi->command_failed &&
		       !READ_ONCE(wifi->stopping)) ? 0 : 1;
		wifi->pm_wowlan_armed = !ret;
		mutex_unlock(&wifi->lock);
		return ret;
	}
	wifi->pm_wowlan_armed = false;
	/* cfg80211 already called normal leave; do not send another command. */
	if (wifi->pm_prepared)
		ret = wifi->pm_disconnect.error;
	mutex_unlock(&wifi->lock);
	return ret;
}

static int wifi_resume(struct wiphy *wiphy)
{
	/* Control owns recovery and fresh registration; old Wi-Fi state may be gone. */
	(void)wiphy;
	return 0;
}

static int wifi_power_mgmt(struct wiphy *wiphy, struct net_device *netdev,
			   bool enabled, int timeout)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);
	u8 mode = enabled ? 0 : 3;
	int ret;

	mutex_lock(&wifi->lock);
	/* Under the mutex: once stopping, no command and no fault from one. */
	if (!wifi->configured || READ_ONCE(wifi->stopping))
		ret = -ENETDOWN;
	else if (enabled && wifi->ps_suppressed)
		/* ps_worker() turns it on once the traffic stops. */
		ret = 0;
	else
		ret = command(wifi, 7, &mode, sizeof(mode));
	if (!ret) {
		bool changed = wifi->ps_user != enabled;

		WRITE_ONCE(wifi->ps_user, enabled);
		if (!enabled)
			WRITE_ONCE(wifi->ps_suppressed, false);
		if (changed)
			ps_invalidate(wifi);
	}
	mutex_unlock(&wifi->lock);
	return ret;
}

static void wifi_regulatory(struct wiphy *wiphy,
			    struct regulatory_request *request)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);
	u8 country[3] = { request->alpha2[0], request->alpha2[1], 1 };
	bool named = country[0] >= 'A' && country[0] <= 'Z' &&
		     country[1] >= 'A' && country[1] <= 'Z';

	mutex_lock(&wifi->lock);
	if (wifi->host_sleep_sent) {
		/* Keep the last named country across cfg80211's world updates. */
		if (named)
			memcpy(wifi->country_deferred, country, sizeof(country));
		wifi->regulatory_deferred = true;
	} else {
		if (wifi->configured && !READ_ONCE(wifi->stopping) &&
		    !wifi->command_failed && named &&
		    readl(wifi->a.bar + 8) == 2)
			country_set(wifi, country);
		/* cfg80211 has just recomputed the channel flags. */
		channels_apply(wifi);
	}
	mutex_unlock(&wifi->lock);
}

/*
 * The firmware's statistics: command 0xb0001 takes a bit mask of the
 * reports wanted and TLV 363 (an interface value, a slice and a scope), and
 * answers with one TLV per report. The layouts are those of the shared
 * transport N1 driver (../centauri_wifi.c).
 */
enum {
	STATS_CHIP_COUNTERS = 1, /* TLV 0xf901 */
	STATS_STA_INFO = 7, /* TLV 0xf908 */
	STATS_FRAMES = 19, /* TLV 0xf915 */
	STATS_TX_REPORT = 29, /* TLV 0xf920 */
	STATS_PHY_DUMP = 32, /* TLV 0xf923 */
};

struct cen_tlv_hdr {
	__le16 tag;
	__le16 length;
} __packed;

struct cen_sta_info_report {
	u8 reserved[2];
	s8 noise_dbm;
} __packed;
static_assert(sizeof(struct cen_sta_info_report) == 3);

struct cen_chip_sta_counters {
	__le32 reserved0[2];
	__le32 tx_retrans;
	__le32 tx_fail_retry;
	__le32 tx_fail_drop;
	__le32 reserved1[4];
	__le32 tx_rate_kbps;
	__le32 reserved2[34];
	__le32 rx_rate_kbps;
} __packed;
static_assert(offsetof(struct cen_chip_sta_counters, tx_retrans) == 0x08);
static_assert(offsetof(struct cen_chip_sta_counters, tx_rate_kbps) == 0x24);
static_assert(offsetof(struct cen_chip_sta_counters, rx_rate_kbps) == 0xb0);

struct cen_tx_power_record {
	u8 reserved0[14];
	u8 flags[2];
	u8 power_qdbm;
	u8 preamble;
	u8 reserved1[2];
	u8 mcs;
	u8 nss_minus1;
	u8 reserved2[2];
	u8 bw;
	u8 reserved3[2];
	u8 gi;
} __packed;
static_assert(sizeof(struct cen_tx_power_record) == 28);

struct cen_beacon_stats_report {
	__le32 reserved[79];
	__le32 rx_beacons;
} __packed;
static_assert(sizeof(struct cen_beacon_stats_report) == 0x140);

struct cen_phy_dump_record {
	__le32 reserved0[2];
	__le32 noise_chain[2];
	__le32 reserved1[2];
	__le32 rssi_chain[2];
	__le32 reserved2;
	__le32 valid;
} __packed;
static_assert(sizeof(struct cen_phy_dump_record) == 40);

#define CEN_PHY_DUMP_RECORDS_PER_CORE 10

struct cen_fw_version_hdr {
	__le32 reserved;
	__le16 api_major;
	__le16 api_minor;
} __packed;

/* The TLV with this tag, or NULL; its length fits inside the reply. */
static const void *cen_find_tlv(const u8 *payload, size_t size, u16 wanted_tag,
				u16 *out_len)
{
	size_t pos = 0;

	while (pos + sizeof(struct cen_tlv_hdr) <= size) {
		u16 tag = get_unaligned_le16(payload + pos);
		u16 length = get_unaligned_le16(payload + pos + 2);

		if (length > size - pos - sizeof(struct cen_tlv_hdr))
			break;
		if (tag == wanted_tag) {
			*out_len = length;
			return payload + pos + sizeof(struct cen_tlv_hdr);
		}
		pos += sizeof(struct cen_tlv_hdr) + length;
	}
	return NULL;
}

static bool sta_info_noise_read(const u8 *payload, size_t size, s8 *noise)
{
	const struct cen_sta_info_report *rep;
	u16 length;

	rep = cen_find_tlv(payload, size, 0xf908, &length);
	if (!rep || length < sizeof(*rep))
		return false;
	if (rep->noise_dbm < -120 || rep->noise_dbm > -40)
		return false;
	*noise = rep->noise_dbm;
	return true;
}

static bool chip_sta_counters_read(const u8 *payload, size_t size, u32 *retrans,
				   u32 *tx_fail, bool *tx_fail_valid,
				   u32 *tx_rate_kbps, u32 *rx_rate_kbps)
{
	const struct cen_chip_sta_counters *cnt;
	u16 length;

	*tx_fail = 0;
	*tx_fail_valid = false;
	*tx_rate_kbps = 0;
	*rx_rate_kbps = 0;
	cnt = cen_find_tlv(payload, size, 0xf901, &length);
	if (!cnt ||
	    length < offsetofend(struct cen_chip_sta_counters, tx_retrans))
		return false;
	*retrans = get_unaligned_le32(&cnt->tx_retrans);
	if (length >= offsetofend(struct cen_chip_sta_counters, tx_fail_drop)) {
		*tx_fail = get_unaligned_le32(&cnt->tx_fail_retry) +
			   get_unaligned_le32(&cnt->tx_fail_drop);
		*tx_fail_valid = true;
	}
	if (length >= offsetofend(struct cen_chip_sta_counters, tx_rate_kbps))
		*tx_rate_kbps = get_unaligned_le32(&cnt->tx_rate_kbps);
	if (length >= offsetofend(struct cen_chip_sta_counters, rx_rate_kbps))
		*rx_rate_kbps = get_unaligned_le32(&cnt->rx_rate_kbps);
	return true;
}

/*
 * The TX report: ten records, one per rate class. The rate is that of the
 * highest PHY mode in use among the first five.
 */
static bool tx_rate_read(const u8 *payload, size_t size, struct rate_info *rate)
{
	static const u8 preamble_mode[13] = {
		0, 1, 2, 3, 4, 5, 5, 5, 5, 4, 4, 6, 6,
	};
	static const u16 legacy_rates[16] = {
		[0] = 10,  [1] = 20,   [2] = 55,   [3] = 110,
		[8] = 480, [9] = 240,  [10] = 120, [11] = 60,
		[12] = 540, [13] = 360, [14] = 180, [15] = 90,
	};
	static const u8 bw_map[4] = {
		RATE_INFO_BW_20,
		RATE_INFO_BW_40,
		RATE_INFO_BW_80,
		RATE_INFO_BW_160,
	};
	const u8 *v;
	size_t stride;
	int best_mode = -1;
	unsigned int i;
	u16 length;

	v = cen_find_tlv(payload, size, 0xf920, &length);
	if (!v || (length != 280 && length != 320))
		return false;
	stride = length / 10;

	for (i = 0; i < 5; i++) {
		const struct cen_tx_power_record *rec =
			(const void *)(v + i * stride);
		u8 pre = rec->preamble;
		u8 raw_mcs = rec->mcs;
		u8 nss = rec->nss_minus1 + 1;
		u8 hw_bw = rec->bw;
		u8 hw_gi = rec->gi;
		struct rate_info cand = {};
		u8 mode;

		if (!(rec->flags[0] | rec->flags[1] | rec->power_qdbm | pre |
		      raw_mcs | rec->nss_minus1 | hw_bw | hw_gi))
			continue;
		if (pre >= ARRAY_SIZE(preamble_mode))
			continue;
		mode = preamble_mode[pre];
		if ((int)mode <= best_mode)
			continue;
		if (mode <= 2) {
			if (raw_mcs >= ARRAY_SIZE(legacy_rates) ||
			    !legacy_rates[raw_mcs])
				continue;
			cand.legacy = legacy_rates[raw_mcs];
		} else if (hw_bw >= ARRAY_SIZE(bw_map)) {
			continue;
		} else if (mode == 3) {
			if (hw_bw > 1)
				continue;
			if (raw_mcs <= 7 && nss >= 1 && nss <= 4)
				cand.mcs = (nss - 1) * 8 + raw_mcs;
			else if (raw_mcs <= 31)
				cand.mcs = raw_mcs;
			else
				continue;
			cand.bw = bw_map[hw_bw];
			cand.flags = RATE_INFO_FLAGS_MCS;
			if (hw_gi)
				cand.flags |= RATE_INFO_FLAGS_SHORT_GI;
		} else if (mode == 4) {
			if (raw_mcs > 11 || nss < 1 || nss > 4)
				continue;
			cand.bw = bw_map[hw_bw];
			cand.flags = RATE_INFO_FLAGS_VHT_MCS;
			cand.mcs = raw_mcs;
			cand.nss = nss;
			if (hw_gi)
				cand.flags |= RATE_INFO_FLAGS_SHORT_GI;
		} else if (mode == 5) {
			if (raw_mcs > 11 || nss < 1 || nss > 4 ||
			    hw_gi > NL80211_RATE_INFO_HE_GI_3_2)
				continue;
			cand.bw = bw_map[hw_bw];
			cand.flags = RATE_INFO_FLAGS_HE_MCS;
			cand.mcs = raw_mcs;
			cand.nss = nss;
			cand.he_gi = hw_gi;
		} else {
			if (raw_mcs > 13 || nss < 1 || nss > 4 ||
			    hw_gi > NL80211_RATE_INFO_EHT_GI_3_2)
				continue;
			cand.bw = bw_map[hw_bw];
			cand.flags = RATE_INFO_FLAGS_EHT_MCS;
			cand.mcs = raw_mcs;
			cand.nss = nss;
			cand.eht_gi = hw_gi;
		}
		best_mode = mode;
		*rate = cand;
	}
	return best_mode >= 0;
}

static bool beacon_stats_read(const u8 *payload, size_t size, u32 *rx_beacons)
{
	const struct cen_beacon_stats_report *bcn;
	u16 length;

	bcn = cen_find_tlv(payload, size, 0xf915, &length);
	if (!bcn || length < sizeof(*bcn))
		return false;

	*rx_beacons = get_unaligned_le32(&bcn->rx_beacons);
	return true;
}

/* One core's average of its valid records, as -dBm in half-dB steps. */
static bool phy_dump_average(u64 sum, u32 count, int floor, int ceiling,
			     s8 *out)
{
	s64 val;

	if (!count)
		return false;
	val = -(s64)div_u64(sum, count * 2);
	if (val < floor || val > ceiling)
		return false;
	*out = val;
	return true;
}

/*
 * The PHY dump: ten records per core, core 0 for 2.4 GHz and core 1 for
 * 5 and 6 GHz, each with the noise and RSSI of both chains.
 */
static bool phy_dump_read(const u8 *payload, size_t size, u8 fw_band,
			  s8 chain_rssi[2], u8 *chains, s8 *noise,
			  bool *noise_valid)
{
	const struct cen_phy_dump_record *records;
	unsigned int core;
	u16 length;

	*chains = 0;
	*noise_valid = false;
	records = cen_find_tlv(payload, size, 0xf923, &length);
	if (!records ||
	    length < 2 * CEN_PHY_DUMP_RECORDS_PER_CORE * sizeof(*records))
		return false;

	core = fw_band == 0 ? 0 : 1;
	for (;;) {
		const struct cen_phy_dump_record *base =
			records + core * CEN_PHY_DUMP_RECORDS_PER_CORE;
		u64 rsum[2] = {}, nsum[2] = {};
		u32 rcnt[2] = {}, ncnt[2] = {};
		s32 ntotal = 0;
		u32 nvalid = 0;
		unsigned int i, c;
		s8 val;

		for (i = 0; i < CEN_PHY_DUMP_RECORDS_PER_CORE; i++) {
			const struct cen_phy_dump_record *rec = &base[i];

			if (!get_unaligned_le32(&rec->valid))
				continue;
			for (c = 0; c < 2; c++) {
				u32 n = get_unaligned_le32(&rec->noise_chain[c]);
				u32 r = get_unaligned_le32(&rec->rssi_chain[c]);

				if (n) {
					nsum[c] += n;
					ncnt[c]++;
				}
				if (r) {
					rsum[c] += r;
					rcnt[c]++;
				}
			}
		}
		for (c = 0; c < 2; c++) {
			if (phy_dump_average(rsum[c], rcnt[c], -120, -1, &val)) {
				chain_rssi[c] = val;
				*chains |= BIT(c);
			}
			if (phy_dump_average(nsum[c], ncnt[c], -120, -40,
					     &val)) {
				ntotal += val;
				nvalid++;
			}
		}
		if (nvalid) {
			*noise = ntotal / (s32)nvalid;
			*noise_valid = true;
		}
		if (*chains || *noise_valid || !core)
			break;
		core = 0;
	}
	return *chains || *noise_valid;
}

/* The reply to system command 0: a version header, then a version string. */
static bool fw_version_read(const u8 *payload, size_t size, char *out,
			    size_t out_size)
{
	const struct cen_fw_version_hdr *hdr = (const void *)payload;
	u16 api_major, api_minor;
	size_t i, len = 0;
	char fw[40];

	if (!out_size || size < sizeof(*hdr))
		return false;
	api_major = get_unaligned_le16(&hdr->api_major);
	api_minor = get_unaligned_le16(&hdr->api_minor);
	if (size > sizeof(*hdr)) {
		size_t max_len =
			min_t(size_t, size - sizeof(*hdr), sizeof(fw) - 1);

		for (i = 0; i < max_len && payload[sizeof(*hdr) + i]; i++) {
			u8 c = payload[sizeof(*hdr) + i];

			if (c < 0x20 || c > 0x7e)
				continue;
			if (!len && c == ' ')
				continue;
			fw[len++] = c;
		}
		while (len && fw[len - 1] == ' ')
			len--;
	}
	fw[len] = '\0';
	if (len) {
		strscpy(out, fw, out_size);
		return true;
	}
	if (!api_major && !api_minor)
		return false;
	snprintf(out, out_size, "api %u.%u", api_major, api_minor);
	return true;
}

/* Caller holds wifi->lock. Statistics start again with each association. */
static void stats_session(struct centauri_t6050_wifi *wifi)
{
	struct centauri_t6050_station_stats *st = &wifi->st;
	unsigned long stale = jiffies - HZ;

	if (st->session_valid && st->session == wifi->connected_at)
		return;
	memset(st, 0, sizeof(*st));
	st->session_valid = true;
	st->session = wifi->connected_at;
	st->counters_at = stale;
	st->beacon_at = stale;
	st->tx_info_at = stale;
	st->phy_dump_at = stale;
	st->noise_at = stale;
}

static void stats_unusable(struct centauri_t6050_wifi *wifi, unsigned int bit,
			   size_t size)
{
	if (wifi->stats_bad_logged & BIT_ULL(bit))
		return;
	wifi->stats_bad_logged |= BIT_ULL(bit);
	dev_info(&wifi->control->pdev->dev,
		 "Wi-Fi statistics %u: no usable report in a %zu-byte reply\n",
		 bit, size);
}

/*
 * Caller holds wifi->lock. Ask the firmware for one statistics report; on
 * success *size is the reply's length within stats_reply. The query is
 * optional: a refusal stops this report, a query the firmware takes but
 * does not answer stops them all, and neither faults the interface.
 */
static int stats_query(struct centauri_t6050_wifi *wifi, unsigned int bit,
		       u8 scope, u64 slice, size_t *size)
{
	u8 payload[22] = {};
	int ret;

	u64 *off = slice == 2 ? &wifi->stats_off_slice2 : &wifi->stats_off;

	if (wifi->stats_absent || (*off & BIT_ULL(bit)))
		return -EOPNOTSUPP;
	if (!wifi->configured || wifi->scan_request || wifi->command_failed ||
	    wifi->host_sleep_sent || READ_ONCE(wifi->transport_paused))
		return -EBUSY;
	put_unaligned_le64(BIT_ULL(bit), payload);
	payload[8] = 1;
	put_unaligned_le16(363, payload + 9);
	put_unaligned_le16(9, payload + 11);
	put_unaligned_le64(slice, payload + 13);
	payload[21] = scope;
	*size = sizeof(wifi->stats_reply);
	wifi->command_probe = true;
	ret = command_reply(wifi, 0xb0001, payload, sizeof(payload),
			    wifi->stats_reply, size, NULL);
	wifi->command_probe = false;
	if (!ret) {
		*size = min(*size, sizeof(wifi->stats_reply));
	} else if (ret == -EREMOTEIO) {
		*off |= BIT_ULL(bit);
		dev_info(&wifi->control->pdev->dev,
			 "Wi-Fi statistics %u slice %llu: firmware status %u; not queried again\n",
			 bit, slice, wifi->reply_status);
	} else if (ret == -ENODATA) {
		wifi->stats_absent = true;
		dev_info(&wifi->control->pdev->dev,
			 "Wi-Fi statistics: no reply to command 0xb0001; not queried again\n");
	}
	return ret;
}

static void query_sta_counters(struct centauri_t6050_wifi *wifi)
{
	struct centauri_t6050_station_stats *st = &wifi->st;
	u32 retrans, tx_fail, tx_rate_kbps, rx_rate_kbps;
	bool tx_fail_valid;
	size_t size;

	st->tx_retrans_valid = false;
	st->tx_fail_valid = false;
	st->rx_rate_valid = false;
	st->chip_tx_rate_valid = false;
	st->counters_at = jiffies;
	if (stats_query(wifi, STATS_CHIP_COUNTERS, 2, 0, &size))
		return;
	if (!chip_sta_counters_read(wifi->stats_reply, size, &retrans,
				    &tx_fail, &tx_fail_valid, &tx_rate_kbps,
				    &rx_rate_kbps)) {
		stats_unusable(wifi, STATS_CHIP_COUNTERS, size);
		return;
	}
	if (!st->tx_retrans_base_valid) {
		st->tx_retrans_base = retrans;
		st->tx_retrans_base_valid = true;
	}
	st->tx_retrans = retrans;
	st->tx_retrans_valid = true;
	if (tx_fail_valid) {
		if (!st->tx_fail_base_valid) {
			st->tx_fail_base = tx_fail;
			st->tx_fail_base_valid = true;
		}
		st->tx_fail = tx_fail;
		st->tx_fail_valid = true;
	}
	if (tx_rate_kbps >= 1000 && tx_rate_kbps <= 6500000) {
		st->chip_tx_rate_kbps = tx_rate_kbps;
		st->chip_tx_rate_valid = true;
	}
	if (rx_rate_kbps >= 1000 && rx_rate_kbps <= 6500000) {
		st->rx_rate_kbps = rx_rate_kbps;
		st->rx_rate_valid = true;
	}
}

/* The TX report of the band's slice: 1 for 2.4 GHz, else 2, then 1. */
static void query_tx_rate(struct centauri_t6050_wifi *wifi, int fw_band)
{
	struct centauri_t6050_station_stats *st = &wifi->st;
	struct rate_info rate = {};
	u64 slice = fw_band == 0 ? 1 : 2;
	size_t size;
	int ret;

	st->tx_rate_valid = false;
	st->tx_info_at = jiffies;
	for (;;) {
		ret = stats_query(wifi, STATS_TX_REPORT, 1, slice, &size);
		/* A refused slice 2 still leaves slice 1, as in the reference. */
		if (ret && (slice == 1 || (ret != -EREMOTEIO && ret != -EOPNOTSUPP)))
			return;
		if (!ret && tx_rate_read(wifi->stats_reply, size, &rate)) {
			st->tx_rate = rate;
			st->tx_rate_valid = true;
			return;
		}
		if (slice == 1)
			break;
		slice = 1;
	}
}

static void query_beacon_stats(struct centauri_t6050_wifi *wifi)
{
	struct centauri_t6050_station_stats *st = &wifi->st;
	u32 rx_beacons;
	size_t size;

	st->beacon_valid = false;
	st->beacon_at = jiffies;
	if (stats_query(wifi, STATS_FRAMES, 0, 0, &size))
		return;
	if (!beacon_stats_read(wifi->stats_reply, size, &rx_beacons)) {
		stats_unusable(wifi, STATS_FRAMES, size);
		return;
	}
	if (!st->beacon_base_valid) {
		st->beacon_rx_base = rx_beacons;
		st->beacon_base_valid = true;
	}
	st->beacon_rx = rx_beacons;
	st->beacon_valid = true;
}

static void query_phy_dump(struct centauri_t6050_wifi *wifi, int fw_band)
{
	struct centauri_t6050_station_stats *st = &wifi->st;
	s8 chain_rssi[2] = {}, noise = 0;
	bool noise_valid;
	u8 chains;
	size_t size;

	st->chains = 0;
	st->phy_noise_valid = false;
	st->phy_dump_at = jiffies;
	if (stats_query(wifi, STATS_PHY_DUMP, 0, 0, &size))
		return;
	if (!phy_dump_read(wifi->stats_reply, size, fw_band, chain_rssi,
			   &chains, &noise, &noise_valid)) {
		stats_unusable(wifi, STATS_PHY_DUMP, size);
		return;
	}
	st->chain_signal[0] = chain_rssi[0];
	st->chain_signal[1] = chain_rssi[1];
	st->chains = chains;
	st->phy_noise = noise;
	st->phy_noise_valid = noise_valid;
}

static void query_sta_noise(struct centauri_t6050_wifi *wifi)
{
	struct centauri_t6050_station_stats *st = &wifi->st;
	size_t size;
	s8 noise;

	st->noise_valid = false;
	st->noise_at = jiffies;
	if (stats_query(wifi, STATS_STA_INFO, 2, 0, &size))
		return;
	if (!sta_info_noise_read(wifi->stats_reply, size, &noise)) {
		stats_unusable(wifi, STATS_STA_INFO, size);
		return;
	}
	st->noise = noise;
	st->noise_valid = true;
}

static bool stats_refresh_due(struct centauri_t6050_wifi *wifi, unsigned long at)
{
	return !wifi->scan_request && !READ_ONCE(wifi->transport_paused) &&
	       time_after_eq(jiffies, at + HZ);
}

/* Caller holds wifi->lock: each report is read at most once a second. */
static void fill_station_stats(struct centauri_t6050_wifi *wifi,
			       struct station_info *sinfo)
{
	struct centauri_t6050_station_stats *st = &wifi->st;
	int fw_band = wifi->connect_channel ?
			      firmware_band(wifi->connect_channel->band) :
			      -ENOENT;

	stats_session(wifi);
	if (stats_refresh_due(wifi, st->counters_at))
		query_sta_counters(wifi);
	if (stats_refresh_due(wifi, st->beacon_at))
		query_beacon_stats(wifi);
	if (fw_band >= 0 && stats_refresh_due(wifi, st->tx_info_at))
		query_tx_rate(wifi, fw_band);
	if (fw_band >= 0 && stats_refresh_due(wifi, st->phy_dump_at))
		query_phy_dump(wifi, fw_band);

	if (st->tx_fail_valid && st->tx_fail_base_valid) {
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_TX_FAILED);
		sinfo->tx_failed = st->tx_fail - st->tx_fail_base;
	}
	if (st->tx_retrans_valid && st->tx_retrans_base_valid) {
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_TX_RETRIES);
		sinfo->tx_retries = st->tx_retrans - st->tx_retrans_base;
	}
	if (st->beacon_valid && st->beacon_base_valid) {
		/*
		 * Received beacons only: the firmware counts missed beacons,
		 * while cfg80211's beacon loss counts loss events.
		 */
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_BEACON_RX);
		sinfo->rx_beacon = st->beacon_rx - st->beacon_rx_base;
	}
	if (st->tx_rate_valid) {
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_TX_BITRATE);
		sinfo->txrate = st->tx_rate;
	} else if (st->chip_tx_rate_valid) {
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_TX_BITRATE);
		sinfo->txrate = (struct rate_info){
			.legacy = DIV_ROUND_CLOSEST(st->chip_tx_rate_kbps, 100),
		};
	}
	if (st->rx_rate_valid) {
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_RX_BITRATE);
		sinfo->rxrate = (struct rate_info){
			.legacy = DIV_ROUND_CLOSEST(st->rx_rate_kbps, 100),
		};
	}
	if (st->chains) {
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_CHAIN_SIGNAL);
		sinfo->chains = st->chains;
		sinfo->chain_signal[0] = st->chain_signal[0];
		sinfo->chain_signal[1] = st->chain_signal[1];
	}
}

static void fill_station(struct centauri_t6050_wifi *wifi, struct station_info *sinfo)
{
	struct net_device_stats now;

	if (stats_refresh_due(wifi, wifi->station_signal_at)) {
		wifi->station_signal_valid = false;
		wifi->station_signal_at = jiffies;
		query_link_status(wifi);
	}
	sinfo->filled |= BIT_ULL(NL80211_STA_INFO_CONNECTED_TIME) |
			 BIT_ULL(NL80211_STA_INFO_RX_BYTES64) |
			 BIT_ULL(NL80211_STA_INFO_TX_BYTES64) |
			 BIT_ULL(NL80211_STA_INFO_RX_PACKETS) |
			 BIT_ULL(NL80211_STA_INFO_TX_PACKETS);
	sinfo->connected_time = (jiffies - wifi->connected_at) / HZ;
	data_counters_read(wifi, &now);
	sinfo->rx_bytes = now.rx_bytes - wifi->station_start.rx_bytes;
	sinfo->tx_bytes = now.tx_bytes - wifi->station_start.tx_bytes;
	sinfo->rx_packets = now.rx_packets - wifi->station_start.rx_packets;
	sinfo->tx_packets = now.tx_packets - wifi->station_start.tx_packets;
	if (wifi->station_signal_valid) {
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_SIGNAL);
		sinfo->signal = wifi->station_signal;
	}
	fill_station_stats(wifi, sinfo);
}

static int wifi_get_station(struct wiphy *wiphy, struct wireless_dev *wdev,
			    const u8 *mac, struct station_info *sinfo)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);
	int ret = 0;

	mutex_lock(&wifi->lock);
	if (wdev != &wifi->wdev || !wifi->connected ||
	    READ_ONCE(wifi->stopping) || !ether_addr_equal(mac, wifi->bssid))
		ret = -ENOENT;
	else
		fill_station(wifi, sinfo);
	mutex_unlock(&wifi->lock);
	return ret;
}

static int wifi_dump_station(struct wiphy *wiphy, struct wireless_dev *wdev,
			     int index, u8 *mac, struct station_info *sinfo)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);
	int ret = 0;

	mutex_lock(&wifi->lock);
	if (index || wdev != &wifi->wdev || !wifi->connected ||
	    READ_ONCE(wifi->stopping))
		ret = -ENOENT;
	else {
		ether_addr_copy(mac, wifi->bssid);
		fill_station(wifi, sinfo);
	}
	mutex_unlock(&wifi->lock);
	return ret;
}

/*
 * The operating channel only, and only its noise. The CCA report (TLV
 * 0xf903) is not used: its per-read deltas are inconsistent (one second
 * with power save on: primary tx +30.9 ms, summed busy +40.0 ms, awake
 * time +5.0 ms), so no time base it carries is known to give a valid
 * busy or tx time.
 */
static int wifi_dump_survey(struct wiphy *wiphy, struct net_device *netdev,
			    int idx, struct survey_info *survey)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);
	struct centauri_t6050_station_stats *st = &wifi->st;
	struct ieee80211_channel *chan;
	int fw_band, ret = 0;

	if (idx)
		return -ENOENT;
	mutex_lock(&wifi->lock);
	chan = wifi->connect_channel;
	fw_band = chan ? firmware_band(chan->band) : -ENOENT;
	if (netdev != wifi->netdev || !wifi->connected ||
	    READ_ONCE(wifi->stopping) || fw_band < 0) {
		ret = -ENOENT;
		goto out;
	}
	stats_session(wifi);
	if (stats_refresh_due(wifi, st->noise_at))
		query_sta_noise(wifi);
	if (!st->noise_valid && stats_refresh_due(wifi, st->phy_dump_at))
		query_phy_dump(wifi, fw_band);
	survey->channel = chan;
	survey->filled = SURVEY_INFO_IN_USE;
	if (st->noise_valid) {
		survey->filled |= SURVEY_INFO_NOISE_DBM;
		survey->noise = st->noise;
	} else if (st->phy_noise_valid) {
		survey->filled |= SURVEY_INFO_NOISE_DBM;
		survey->noise = st->phy_noise;
	}
out:
	mutex_unlock(&wifi->lock);
	return ret;
}

static const struct cfg80211_ops wifi_ops = {
	.suspend = wifi_suspend,
	.resume = wifi_resume,
	.scan = wifi_scan,
	.abort_scan = wifi_abort_scan,
	.connect = wifi_connect,
	.disconnect = wifi_disconnect,
	.deauth = wifi_deauth,
	.set_power_mgmt = wifi_power_mgmt,
	.get_station = wifi_get_station,
	.dump_station = wifi_dump_station,
	.dump_survey = wifi_dump_survey,
};

static int data_start(struct centauri_t6050_wifi *wifi);

static int net_open(struct net_device *netdev)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)netdev_priv(netdev);
	int ret;

	netif_carrier_off(netdev);
	netif_stop_queue(netdev);
	napi_enable(&wifi->rx_napi);
	WRITE_ONCE(wifi->rx_napi_on, true);
	mutex_lock(&wifi->lock);
	ret = wifi->configured ? data_start(wifi) : -ENETDOWN;
	mutex_unlock(&wifi->lock);
	if (ret) {
		WRITE_ONCE(wifi->rx_napi_on, false);
		napi_disable(&wifi->rx_napi);
		return ret;
	}
	/* Frames that arrived while the interface was down. */
	data_rx_schedule(wifi);
	return 0;
}

static int net_stop(struct net_device *netdev)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)netdev_priv(netdev);

	cancel_scan(wifi);
	netif_stop_queue(netdev);
	data_tx_flush(wifi);
	/* The link worker drops what arrives from now on. */
	WRITE_ONCE(wifi->rx_napi_on, false);
	napi_disable(&wifi->rx_napi);
	/* A poll cut short by the disable can leave frames: repost them. */
	data_kick(wifi);
	return 0;
}

/*
 * Take data_tx_lock from the transmit path. The stack calls it with bottom
 * halves off. Netpoll can call it with interrupts off, on a CPU whose process
 * context holds the lock (spin_lock_bh): never spin there.
 */
static bool data_tx_lock_xmit(struct centauri_t6050_wifi *wifi)
{
	if (unlikely(irqs_disabled()))
		return spin_trylock(&wifi->data_tx_lock);
	spin_lock(&wifi->data_tx_lock);
	return true;
}

static netdev_tx_t net_transmit(struct sk_buff *skb, struct net_device *netdev)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)netdev_priv(netdev);
	bool more = netdev_xmit_more();

	if (READ_ONCE(wifi->stopping) || !READ_ONCE(wifi->connected) ||
	    skb->len < ETH_HLEN || skb->len > BUFFER_SIZE)
		goto drop;
	if (READ_ONCE(wifi->tx_paused)) {
		netif_stop_queue(netdev);
		return NETDEV_TX_BUSY;
	}
	if (!data_tx_lock_xmit(wifi))
		return NETDEV_TX_BUSY;
	/* A command fault sets command_failed under this lock: no enqueue after it. */
	if (!READ_ONCE(wifi->connected) || READ_ONCE(wifi->command_failed)) {
		spin_unlock(&wifi->data_tx_lock);
		goto drop;
	}
	if (skb_queue_len(&wifi->data_tx_queue) >= DATA_TX_QUEUE_LIMIT) {
		netif_stop_queue(netdev);
		/* The stack retries later: ring for what is already posted. */
		data_tx_doorbell(wifi);
		spin_unlock(&wifi->data_tx_lock);
		return NETDEV_TX_BUSY;
	}
	sk_pacing_shift_update(skb->sk, DATA_TX_PACING_SHIFT);
	/*
	 * Behind the frames already waiting, then post what fits: the frame
	 * stays queued only while the ring or the in-flight cap is full, and
	 * the completions that free a place post it. One doorbell covers a
	 * batch: the stack says when more frames follow.
	 */
	skb_queue_tail(&wifi->data_tx_queue, skb);
	ps_note(wifi, &wifi->ps_tx, 1, !is_multicast_ether_addr(skb->data));
	data_tx_run(wifi, more, NULL);
	if (skb_queue_len(&wifi->data_tx_queue) >= DATA_TX_QUEUE_LIMIT) {
		netif_stop_queue(netdev);
		/* No frame follows a stopped queue. */
		data_tx_doorbell(wifi);
	}
	spin_unlock(&wifi->data_tx_lock);
	return NETDEV_TX_OK;

drop:
	netdev->stats.tx_dropped++;
	dev_kfree_skb_any(skb);
	/* The last frame of a batch still owes the doorbell of those before. */
	if (!more && data_tx_lock_xmit(wifi)) {
		data_tx_doorbell(wifi);
		spin_unlock(&wifi->data_tx_lock);
	}
	return NETDEV_TX_OK;
}

static bool mac_change_transport_fault(int ret)
{
	return ret == -EIO || ret == -ETIMEDOUT || ret == -ENOSPC ||
	       ret == -ECANCELED;
}

static int station_stop(struct centauri_t6050_wifi *wifi)
{
	const u8 stop[5] = {};

	return command(wifi, 3, stop, sizeof(stop));
}

static int station_change_mac(struct centauri_t6050_wifi *wifi,
			      const u8 *new_addr, const u8 *old_addr,
			      int *restore_ret,
			      int (*stop_fn)(struct centauri_t6050_wifi *),
			      int (*configure_fn)(struct centauri_t6050_wifi *,
						  const u8 *))
{
	int ret;

	*restore_ret = 0;
	ret = stop_fn(wifi);
	if (ret) {
		if (mac_change_transport_fault(ret))
			wifi->configured = false;
		return ret;
	}

	wifi->configured = false;
	ret = configure_fn(wifi, new_addr);
	if (!ret) {
		wifi->configured = true;
		return 0;
	}

	/*
	 * The station interface is already stopped. Only restore the prior MAC
	 * when the transport is still alive; a transport fault already queued
	 * recovery and a second command would only hammer the stopped ring.
	 */
	if (!mac_change_transport_fault(ret)) {
		*restore_ret = configure_fn(wifi, old_addr);
		if (!*restore_ret)
			wifi->configured = true;
	}
	return ret;
}

static int net_set_mac_address(struct net_device *netdev, void *data)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)netdev_priv(netdev);
	struct sockaddr *address = data;
	int ret, restore = 0;

	ret = eth_prepare_mac_addr_change(netdev, data);
	if (ret)
		return ret;
	mutex_lock(&wifi->lock);
	if (READ_ONCE(wifi->stopping)) {
		ret = -ENODEV;
		goto out;
	}
	if (wifi->command_failed) {
		ret = -EIO;
		goto out;
	}
	if (!wifi->configured) {
		ret = -ENETDOWN;
		goto out;
	}
	if (READ_ONCE(wifi->transport_paused) || wifi->host_sleep_sent ||
	    wifi->pm_prepared || wifi->connecting || wifi->connected ||
	    wifi->scan_request || wifi->disconnect_pending) {
		ret = -EBUSY;
		goto out;
	}
	if (ether_addr_equal(netdev->dev_addr, address->sa_data))
		goto out;

	ret = station_change_mac(wifi, (const u8 *)address->sa_data,
				 netdev->dev_addr, &restore, station_stop,
				 station_configure);
	if (!ret)
		eth_commit_mac_addr_change(netdev, data);
	else if (restore)
		dev_err(&wifi->control->pdev->dev,
			"Wi-Fi MAC restore failed: %d (change: %d)\n",
			restore, ret);
out:
	mutex_unlock(&wifi->lock);
	return ret;
}

static const struct ethtool_ops centauri_ethtool_ops = {
	.get_drvinfo = cfg80211_get_drvinfo,
};

static const struct net_device_ops net_ops = {
	.ndo_open = net_open,
	.ndo_stop = net_stop,
	.ndo_start_xmit = net_transmit,
	.ndo_validate_addr = eth_validate_addr,
	.ndo_set_mac_address = net_set_mac_address,
};

static int data_ring_open(struct centauri_t6050_wifi *wifi, unsigned int id)
{
	u8 message[0x34 + 10] = { 0 };
	unsigned int vector, offset, size, bit, doorbell, irq;
	bool transfer = false;
	spinlock_t *lock; /* the data lock that guards ring id */
	int ret;

	lockdep_assert_held(&wifi->lock);
	if (wifi->data_failed)
		return -EIO;
	if (id == 76) {
		vector = 192;
		offset = 0x200000;
		size = 2048;
		bit = 0;
		doorbell = 18;
		irq = DATA_TX_VECTOR;
	} else if (id == 14) {
		vector = 206;
		offset = 0x220000;
		size = 256;
		bit = 1;
		doorbell = 11;
		irq = DATA_RX_VECTOR;
	} else if (id == 15) {
		vector = 207;
		offset = 0x240000;
		size = DATA_RX_SLOTS;
		bit = 2;
		doorbell = 11;
		irq = DATA_RX_VECTOR;
	} else if (id == 24 || id == 25 || id == 12) {
		transfer = true;
		vector = id;
		offset = id == 12 ? 0x520000 : id == 24 ? 0x500000 : 0x540000;
		size = id == 12 ? DATA_RX_SLOTS : DATA_TX_SLOTS;
		bit = id == 12 ? 4 : id == 24 ? 3 : 5;
		doorbell = id == 12 ? 11 : 18;
		irq = id == 12 ? DATA_RX_VECTOR : DATA_TX_VECTOR;
	} else {
		return -EINVAL;
	}
	if (readl(wifi->a.bar + 8) != 2) {
		ret = -EIO;
		goto out;
	}
	if (wifi->data_rings_open & BIT(bit))
		return 0;
	if (wifi->connecting || wifi->scan_request) {
		ret = -EBUSY;
		goto out;
	}
	memset(wifi->a.window + offset, 0, size * 32);
	index_write(wifi, transfer ? 1 : 0, vector, 0);
	index_write(wifi, transfer ? 3 : 2, vector, 0);
	message[0] = transfer ? 1 : 2;
	message[2] = transfer && id == 12 ? 0 : 4;
	put_unaligned_le16(id, message + 4);
	put_unaligned_le16(vector, message + 6);
	put_unaligned_le64(wifi->a.window_dma + offset, message + 8);
	if (transfer) {
		put_unaligned_le64(~0ULL, message + 0x10);
		put_unaligned_le16(size, message + 0x18);
		put_unaligned_le16(id == 12 ? 12 : 76, message + 0x1a);
		put_unaligned_le16(doorbell, message + 0x1c);
		put_unaligned_le16(id == 12 ? 0x220 : 0, message + 0x1e);
		put_unaligned_le32(16, message + 0x20);
		put_unaligned_le16(irq, message + 0x24);
	} else {
		put_unaligned_le16(size, message + 0x10);
		put_unaligned_le16(id == 15 ? 12 : 0xffff, message + 0x12);
		put_unaligned_le16(doorbell, message + 0x14);
		put_unaligned_le32(1, message + 0x18);
		put_unaligned_le16(irq, message + 0x1c);
	}

	ret = alpha_message(wifi, message, (transfer ? 0x34 : 0x2c) + 10);
	if (!ret && readl(wifi->a.bar + 8) != 2)
		ret = -EIO;
	if (ret) {
		wifi->data_failed = true;
		goto out;
	}
	if (transfer && id == 12) {
		unsigned int slot;

		for (slot = 0; slot < size - 1; slot++) {
			u8 *descriptor = wifi->a.window + offset + slot * 16;
			u32 buffer = DATA_RX_BUFFER + slot * 4096;

			memset(wifi->a.window + buffer, 0, 4096);
			put_unaligned_le32(1 | (4096 << 8), descriptor);
			put_unaligned_le64(wifi->a.window_dma + buffer,
					   descriptor + 4);
			put_unaligned_le32(slot + 1, descriptor + 12);
		}
		dma_wmb();
		index_write(wifi, 3, vector, size - 1);
		dma_wmb();
		writel(1, wifi->a.bar + 0x1050);
	}
	/*
	 * Publish the ring to the data paths only now, under their lock, so
	 * that they never see it before it is set up.
	 */
	lock = bit == 2 || bit == 4 ? &wifi->data_rx_lock : &wifi->data_tx_lock;
	spin_lock_bh(lock);
	WRITE_ONCE(wifi->data_rings_open, wifi->data_rings_open | BIT(bit));
	spin_unlock_bh(lock);
out:
	return ret;
}

static int data_start(struct centauri_t6050_wifi *wifi)
{
	static const unsigned int rings[] = { 76, 15, 12, 25 };
	int ret;

	for (unsigned int i = 0; i < ARRAY_SIZE(rings); i++) {
		ret = data_ring_open(wifi, rings[i]);
		if (ret)
			return ret;
	}
	return 0;
}

static int query_link_status(struct centauri_t6050_wifi *wifi)
{
	size_t size = sizeof(wifi->link_status);
	int ret;

	if (!wifi->configured)
		return -ENETDOWN;
	ret = command_reply(wifi, 20, NULL, 0, wifi->link_status, &size, NULL);
	if (!ret)
		wifi->station_signal_valid =
			link_signal_read(wifi->link_status,
					 min(size, sizeof(wifi->link_status)),
					 &wifi->station_signal);
	wifi->station_signal_at = jiffies;
	return ret;
}

static int data_stats_show(struct seq_file *m, void *unused)
{
	struct centauri_t6050_wifi *wifi = m->private;
	u32 rx[3], tx[9];

	spin_lock_bh(&wifi->data_rx_lock);
	rx[0] = wifi->data_rx_received;
	rx[1] = wifi->data_rx_reposted;
	rx[2] = wifi->data_rx_bad;
	spin_unlock_bh(&wifi->data_rx_lock);
	spin_lock_bh(&wifi->data_tx_lock);
	tx[0] = wifi->data_tx_submitted;
	tx[1] = wifi->data_tx_completed;
	tx[2] = wifi->data_tx_submitted - wifi->data_tx_completed;
	tx[3] = wifi->data_tx_failed;
	tx[4] = wifi->data_tx_bad;
	tx[5] = wifi->data_tx_coalesced;
	tx[6] = skb_queue_len(&wifi->data_tx_queue);
	tx[7] = wifi->data_tx_capped;
	tx[8] = wifi->data_tx_cap_bypassed;
	spin_unlock_bh(&wifi->data_tx_lock);
	seq_printf(m,
		   "rx received %u reposted %u bad %u\n"
		   "tx submitted %u completed %u in_flight %u failed %u bad %u coalesced %u\n"
		   "tx queued %u capped %u cap_bypassed %u\n",
		   rx[0], rx[1], rx[2], tx[0], tx[1], tx[2], tx[3], tx[4],
		   tx[5], tx[6], tx[7], tx[8]);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(data_stats);

int centauri_t6050_wifi_register(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi;
	u8 address[ETH_ALEN];
	int ret;

	wifi = kzalloc_obj(*wifi);
	if (!wifi)
		return -ENOMEM;
	wifi->control = c;
	mutex_init(&wifi->lock);
	spin_lock_init(&wifi->data_rx_lock);
	spin_lock_init(&wifi->data_tx_lock);
	skb_queue_head_init(&wifi->data_tx_queue);
	INIT_WORK(&wifi->scan_work, scan_worker);
	INIT_WORK(&wifi->connect_work, connect_worker);
	INIT_WORK(&wifi->link_work, link_worker);
	INIT_DELAYED_WORK(&wifi->ps_work, ps_worker);
	smp_store_release(&c->wifi, wifi);
	ret = centauri_t6050_alpha_resources(c, &wifi->a);
	if (ret)
		goto failed;
	wifi->wiphy = wiphy_new(&wifi_ops, sizeof(struct centauri_t6050_wifi *));
	wifi->netdev = alloc_etherdev(sizeof(struct centauri_t6050_wifi *));
	if (!wifi->wiphy || !wifi->netdev) {
		ret = -ENOMEM;
		goto failed;
	}
	*(struct centauri_t6050_wifi **)wiphy_priv(wifi->wiphy) = wifi;
	*(struct centauri_t6050_wifi **)netdev_priv(wifi->netdev) = wifi;
	netif_napi_add(wifi->netdev, &wifi->rx_napi, rx_poll);
	set_wiphy_dev(wifi->wiphy, &c->pdev->dev);
	wifi->wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION);
	wifi->wiphy->max_scan_ssids = 1;
	/*
	 * cfg80211 refuses a scan whose IEs exceed this. wpa_supplicant 2.11
	 * adds 15 bytes to every scan (Extended Capabilities and an empty
	 * Mesh ID); 512, wl1251's limit for the same reason, leaves room for
	 * optional ones such as WPS or Interworking. The scan command has no
	 * known field for IEs (only channels, options and SSID), so
	 * scan_profile27() drops them.
	 */
	wifi->wiphy->max_scan_ie_len = 512;
	/*
	 * The firmware lists the 6 GHz channels as passive, so each takes the
	 * full listen time: cfg80211 scans 6 GHz after the other bands instead,
	 * on the preferred scanning channels and those the 2.4/5 GHz APs report.
	 */
	wifi->wiphy->flags |= WIPHY_FLAG_SPLIT_SCAN_6GHZ;
	/*
	 * An AP serving several networks on one radio, the rule at 6 GHz,
	 * beacons one of them and describes the others in a multiple-BSSID
	 * element. cfg80211 makes scan entries for those nontransmitted BSSes
	 * only with this set; the firmware joins any of them by its BSSID.
	 */
	wifi->wiphy->support_mbssid = true;
	wifi->wiphy->signal_type = CFG80211_SIGNAL_TYPE_MBM;
	wifi->wiphy->reg_notifier = wifi_regulatory;
	wifi->wiphy->cipher_suites = cipher_suites;
	wifi->wiphy->n_cipher_suites = ARRAY_SIZE(cipher_suites);
	wifi->wiphy->akm_suites = akm_suites;
	wifi->wiphy->n_akm_suites = ARRAY_SIZE(akm_suites);
	/*
	 * A connect request may list every AKM the client's profile allows:
	 * with the default of two, wpa_supplicant leaves out PSK, and its
	 * PMK, when it selected PSK-SHA256 on a profile that also allows SAE.
	 */
	wifi->wiphy->max_num_akm_suites = CFG80211_MAX_NUM_AKM_SUITES;
	wiphy_ext_feature_set(wifi->wiphy,
			      NL80211_EXT_FEATURE_4WAY_HANDSHAKE_STA_PSK);
	wiphy_ext_feature_set(wifi->wiphy, NL80211_EXT_FEATURE_SAE_OFFLOAD);
#ifdef CONFIG_PM
	wifi->wiphy->wowlan = &centauri_t6050_wowlan_support;
	device_wakeup_enable(&c->pdev->dev);
#endif

	ret = eth_platform_get_mac_address(&wifi->a.pdev->dev, address);
	if (!ret) {
		eth_hw_addr_set(wifi->netdev, address);
		ether_addr_copy(wifi->wiphy->perm_addr, address);
	} else if (ret == -EPROBE_DEFER) {
		goto failed;
	} else {
		eth_hw_addr_random(wifi->netdev);
		dev_warn(
			&wifi->a.pdev->dev,
			"No valid factory MAC property; using a random address\n");
	}
	/* The bands come from the firmware's reports: start the radio first. */
	ret = radio_start(wifi);
	if (ret) {
		if (ret == -EIO || ret == -ETIMEDOUT)
			c->boot_hw_failed = true;
		dev_err(&c->pdev->dev,
			"Wi-Fi ring/interface setup failed: %d\n", ret);
		goto failed;
	}
	bands_init(wifi);
	ret = wiphy_register(wifi->wiphy);
	if (ret)
		goto failed;
	wifi->registered = true;
	debugfs_create_blob("hw_channels", 0400, wifi->wiphy->debugfsdir,
			    &wifi->hw_channels_blob);
	debugfs_create_blob("system_caps", 0400, wifi->wiphy->debugfsdir,
			    &wifi->system_caps_blob);
	debugfs_create_file("data_stats", 0400, wifi->wiphy->debugfsdir, wifi,
			    &data_stats_fops);
	rtnl_lock();
	channels_apply(wifi);
	rtnl_unlock();
	wifi->wdev.wiphy = wifi->wiphy;
	wifi->wdev.iftype = NL80211_IFTYPE_STATION;
	wifi->wdev.netdev = wifi->netdev;
	wifi->netdev->ieee80211_ptr = &wifi->wdev;
	wifi->netdev->netdev_ops = &net_ops;
	wifi->netdev->ethtool_ops = &centauri_ethtool_ops;
	SET_NETDEV_DEV(wifi->netdev, &c->pdev->dev);
	strscpy(wifi->netdev->name, "wlan%d", IFNAMSIZ);
	wifi->netdev->max_mtu = ETH_DATA_LEN;
	/*
	 * TX copies each frame into its ring slot with skb_copy_bits(), which
	 * reads paged data as well as linear, so paged frames need no
	 * linearizing first. No segmentation offload: a slot holds one frame
	 * of at most BUFFER_SIZE bytes.
	 */
	wifi->netdev->hw_features = NETIF_F_SG;
	wifi->netdev->features = NETIF_F_SG;

	ret = register_netdev(wifi->netdev);
	if (ret)
		goto failed;
	if (c->alpha_irqs.count > DATA_RX_VECTOR) {
		wifi->data_irq[0] = pci_irq_vector(c->alpha_irqs.pdev,
						   DATA_TX_VECTOR);
		wifi->data_irq[1] = pci_irq_vector(c->alpha_irqs.pdev,
						   DATA_RX_VECTOR);
	}
	smp_store_release(&wifi->irq_ready, true);
	schedule_work(&wifi->link_work);

	return 0;
failed:
	centauri_t6050_wifi_unregister(c);
	return ret;
}

void centauri_t6050_wifi_unregister(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;

	if (!wifi)
		return;
	WRITE_ONCE(wifi->stopping, true);
	WRITE_ONCE(wifi->connect_abort, true);
	WRITE_ONCE(wifi->scan_abort, true);
	smp_store_release(&c->wifi, NULL);

	for (unsigned int i = 0; i < c->alpha_irqs.count; i++)
		synchronize_irq(pci_irq_vector(c->alpha_irqs.pdev, i));
	if (wifi->netdev && wifi->netdev->reg_state == NETREG_REGISTERED)
		netif_tx_disable(wifi->netdev);

	cancel_scan(wifi);
	cancel_work_sync(&wifi->connect_work);
	cancel_work_sync(&wifi->link_work);
	mutex_lock(&wifi->lock);
	cancel_connect_locked(wifi);
	/* stopping already closes data_ready(); wait out a path past it. */
	data_quiesce(wifi);
	mutex_unlock(&wifi->lock);
	data_tx_flush(wifi);
	if (wifi->netdev && wifi->netdev->reg_state == NETREG_REGISTERED)
		unregister_netdev(wifi->netdev);
	if (wifi->registered)
		wiphy_unregister(wifi->wiphy);
	/*
	 * The netdev and wiphy callbacks are gone, and the data paths and the
	 * interrupt are closed: nothing is left to queue these (a command
	 * fault queues the link worker). Stopping ends a run without queuing
	 * either again; ps_work goes first, as its commands can fault.
	 */
	cancel_delayed_work_sync(&wifi->ps_work);
	cancel_work_sync(&wifi->link_work);
	if (wifi->wiphy)
		wiphy_free(wifi->wiphy);
	if (wifi->netdev)
		free_netdev(wifi->netdev);
	memzero_explicit(wifi, sizeof(*wifi));
	kfree(wifi);
}

#if IS_ENABLED(CONFIG_APPLE_CENTAURI_T6050_KUNIT_TEST)
#include "centauri_wifi_test.c"
#endif
