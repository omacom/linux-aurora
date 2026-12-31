#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Run the brcmfmac load-adaptive nap against observing stubs.

The production nap sampler, power-save, interface up/down and resume code is
compiled with stubbed firmware, locks and delayed work. The cases check that
an interface cycle keeps the nap armed and rewrites it, that no sampler write
runs during teardown or after power save changed, that the sampler never
holds its lock across cancel_delayed_work_sync(), and that resume writes the
nap again when the firmware may have lost it.
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / 'drivers/net/wireless/broadcom/brcm80211/brcmfmac'


def function(source, name):
    match = re.search(r'^(?:static\s+)?(?:void|int|s32)\s+' + name +
                      r'\([^;]*?\)\s*\{', source, re.M)
    if not match:
        raise ValueError('Missing function ' + name)
    end = source.index('{', match.start()) + 1
    depth = 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[match.start():end] + '\n'


def define(source, name):
    match = re.search(r'^#define\s+' + name + r'\s+(\S+)', source, re.M)
    if not match:
        raise ValueError('Missing define ' + name)
    return f'#define {name} {match.group(1)}\n'


PREFIX = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
typedef int32_t s32; typedef uint8_t u8; typedef uint32_t u32; typedef uint64_t u64;
static u64 div64_ul(u64 a, unsigned long b) { return a / b; }
#define HZ 100
#define container_of(p,t,m) ((t *)((char *)(p)-offsetof(t,m)))
#define min_t(t,a,b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))
#define brcmf_dbg(...) ((void)0)
#define bphy_err(...) ((void)drvr)
#define GFP_KERNEL 0
#define PM_OFF 0
#define PM_FAST 2
#define BRCMF_FW_BUSY 16
#define BRCMF_FW_UNSUPPORTED 23
#define BRCMF_C_UP 2
#define BRCMF_C_DOWN 3
#define BRCMF_C_GET_DTIMPRD 79
#define BRCMF_C_GET_PM 85
#define BRCMF_C_SET_PM 86
#define NL80211_IFTYPE_STATION 2
#define NL80211_IFTYPE_AP 3
#define NL80211_IFTYPE_P2P_CLIENT 8
#define BRCMF_FEAT_WOWL_ARP_ND 1
#define BRCMF_E_PFN_NET_FOUND 71
#define BRCMF_VIF_STATUS_CONNECTED 1
#define BRCMF_VIF_STATUS_READY 2
#define BRCMF_VIF_STATUS_CONNECTING 5
#define WLAN_STATUS_AUTH_TIMEOUT 16
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); abort(); } } while (0)
#include <stdlib.h>

struct mutex { int held; };
static void mutex_init(struct mutex *m) { m->held = 0; }
static void mutex_lock(struct mutex *m) { CHECK(!m->held); m->held = 1; }
static void mutex_unlock(struct mutex *m) { CHECK(m->held); m->held = 0; }

struct work_struct { void (*fn)(struct work_struct *); };
struct delayed_work { struct work_struct work; int pending; unsigned long delay; };
static struct delayed_work *to_delayed_work(struct work_struct *w)
{ return container_of(w, struct delayed_work, work); }
static void *system_power_efficient_wq;
static unsigned long jiffies = 1000;
static unsigned long msecs_to_jiffies(unsigned long ms) { return ms / 10; }
static int queue_delayed_work(void *wq, struct delayed_work *dw, unsigned long d)
{ (void)wq; if (dw->pending) return 0; dw->pending = 1; dw->delay = d; return 1; }
static struct mutex *nap_lock;
static int cancels;
static bool cancel_delayed_work_sync(struct delayed_work *dw)
{ int was = dw->pending; CHECK(!nap_lock->held); dw->pending = 0; cancels++; return was; }

struct net_device_stats { unsigned long rx_packets, tx_packets; };
struct wireless_dev { int iftype; };
struct completion { bool done; };
struct brcmf_cfg80211_vif {
	struct wireless_dev wdev;
	unsigned long sme_state;
	struct completion join_cancel_done;
	bool join_canceling, join_reset;
};
struct brcmf_pub;
struct net_device { struct net_device_stats stats; void *priv; struct wireless_dev *ieee80211_ptr; };
struct brcmf_if { struct brcmf_pub *drvr; struct brcmf_cfg80211_vif *vif; struct net_device *ndev; int bsscfgidx; };
struct brcmf_ps_nap { struct delayed_work work; struct mutex lock; unsigned long frames;
		      unsigned long stamp; u32 applied_ret_ms; u32 applied_bcn_ret_ms;
		      u8 applied_dtim; u8 idle_ticks; bool dtim_unsupported;
		      bool dtim_prd_valid; bool armed; bool up; };
struct wiphy { struct brcmf_cfg80211_info *cfg; };
struct brcmf_cfg80211_wowl { bool active, lpas, nd_enabled; int pre_pmmode; };
struct brcmf_cfg80211_info { struct wiphy *wiphy; struct brcmf_pub *pub; bool pwr_save;
	bool suspended, radio_downed; struct mutex usr_sync; struct brcmf_cfg80211_wowl wowl;
	struct brcmf_ps_nap ps_nap; };
enum brcmf_bus_state { BRCMF_BUS_DOWN, BRCMF_BUS_UP };
struct brcmf_bus { enum brcmf_bus_state state; bool dark_held; };
struct brcmf_pub { struct brcmf_cfg80211_info *config; struct brcmf_if *iflist[2]; struct brcmf_bus *bus_if; };

static struct brcmf_cfg80211_info *wiphy_to_cfg(struct wiphy *w) { return w->cfg; }
static void *netdev_priv(struct net_device *n) { return n->priv; }
static struct net_device *cfg_to_ndev(struct brcmf_cfg80211_info *c) { return c->pub->iflist[0]->ndev; }
static struct brcmf_if *brcmf_get_ifp(struct brcmf_pub *p, int i) { return p->iflist[i]; }
static bool test_bit(int n, const unsigned long *bits) { return *bits & (1UL << n); }
static bool test_and_clear_bit(int n, unsigned long *bits)
{
	bool old = test_bit(n, bits);
	*bits &= ~(1UL << n);
	return old;
}
static bool check_vif_up(struct brcmf_cfg80211_vif *v)
{ return test_bit(BRCMF_VIF_STATUS_READY, &v->sme_state); }

/* Firmware model. */
static int fw_pm = -1, fw_pm2 = 200, fw_dtim = 1, fw_bcn_ret = 50, fw_rxchain = -1;
static int fw_writes, fw_dtim_queries, fw_fail, fw_dtim_fail, fw_dtim_fwerr, fw_dtim_prd_fail, fw_bcn_ret_fail, fw_bad;
static u32 fw_ap_dtim_prd = 1;
static bool in_teardown;
static s32 brcmf_fil_iovar_int_get(struct brcmf_if *ifp, const char *name, s32 *v)
{
	(void)ifp;
	if (!strcmp(name, "rxchain_pwrsave_enable")) {
		*v = fw_rxchain < 0 ? 0 : fw_rxchain;
		return 0;
	}
	return -ENOTSUP;
}
static s32 brcmf_fil_iovar_int_set(struct brcmf_if *ifp, const char *name, u32 v)
{
	(void)ifp;
	if (in_teardown)
		fw_bad++;
	if (!strcmp(name, "bcn_li_bcn")) {
		if (fw_dtim_fail)
			return fw_dtim_fail;
		return 0;
	}
	if (!strcmp(name, "bcn_li_dtim")) {
		if (fw_dtim_fail)
			return fw_dtim_fail;
		fw_dtim = v;
		return 0;
	}
	if (!strcmp(name, "pm2_bcn_sleep_ret")) {
		if (fw_bcn_ret_fail)
			return fw_bcn_ret_fail;
		fw_bcn_ret = v;
		return 0;
	}
	if (!strcmp(name, "rxchain_pwrsave_enable")) {
		fw_rxchain = v;
		return 0;
	}
	if (strcmp(name, "pm2_sleep_ret"))
		return 0;
	if (fw_fail)
		return -5;
	fw_pm2 = v; fw_writes++;
	return 0;
}
static s32 brcmf_fil_iovar_int_set_fwerr(struct brcmf_if *ifp, const char *name,
					 u32 v, s32 *fwerr)
{
	s32 err = brcmf_fil_iovar_int_set(ifp, name, v);

	if (fwerr)
		*fwerr = err == -EBADE ? fw_dtim_fwerr : 0;
	return err;
}
static s32 brcmf_fil_cmd_int_set(struct brcmf_if *ifp, u32 cmd, u32 v)
{ (void)ifp; if (cmd == BRCMF_C_SET_PM) fw_pm = v; return 0; }
static s32 brcmf_fil_cmd_int_get(struct brcmf_if *ifp, u32 cmd, u32 *v)
{
	(void)ifp;
	if (cmd == BRCMF_C_GET_DTIMPRD) {
		fw_dtim_queries++;
		if (fw_dtim_prd_fail)
			return fw_dtim_prd_fail;
		*v = fw_ap_dtim_prd;
		return 0;
	}
	CHECK(cmd == BRCMF_C_GET_PM);
	*v = fw_pm;
	return 0;
}

static int ups, downs;
static struct brcmf_ps_nap *nap_seen;
static void run_work(struct delayed_work *dw);
static s32 __brcmf_cfg80211_up(struct brcmf_if *ifp)
{ ifp->vif->sme_state |= 1UL << BRCMF_VIF_STATUS_READY; ups++; return 0; }
static s32 __brcmf_cfg80211_down(struct brcmf_if *ifp)
{
	/* The sampler must be idle before the teardown touches the firmware. */
	CHECK(!nap_seen->work.pending);
	in_teardown = true;
	/* A stale sampler instance firing now must not write. */
	nap_seen->work.work.fn(&nap_seen->work.work);
	CHECK(!nap_seen->work.pending);
	ifp->vif->sme_state &= ~(1UL << BRCMF_VIF_STATUS_READY);
	in_teardown = false;
	downs++;
	return 0;
}

/* Resume stubs. */
static void reinit_completion(struct completion *c) { c->done = false; }
static bool brcmf_join_canceling(struct brcmf_cfg80211_vif *v) { return v->join_canceling; }
static void brcmf_set_join_canceling(struct brcmf_cfg80211_vif *v, bool b)
{ v->join_canceling = b; }
struct cfg80211_connect_resp_params { int status; };
static void cfg80211_connect_done(struct net_device *n, struct cfg80211_connect_resp_params *r, int g)
{ (void)n; (void)r; (void)g; CHECK(false); }
static void cfg80211_report_wowlan_wakeup(void *w, void *r, int g) { (void)w; (void)r; (void)g; }
static int lpas_restores;
static int brcmf_restore_lpas(struct brcmf_cfg80211_info *c, struct brcmf_if *i)
{ (void)c; (void)i; lpas_restores++; fw_pm2 = 200; return 0; }
static void brcmf_report_wowl_wakeind(struct wiphy *w, struct brcmf_if *i) { (void)w; (void)i; }
static void brcmf_config_wowl_pattern(struct brcmf_if *i, const char *o, void *a, int b, void *c, int d)
{ (void)i; (void)o; (void)a; (void)b; (void)c; (void)d; }
static bool brcmf_feat_is_enabled(struct brcmf_if *i, int f) { (void)i; (void)f; return true; }
static void brcmf_configure_arp_nd_offload(struct brcmf_if *i, bool e) { (void)i; (void)e; }
static void brcmf_bus_wowl_config(void *b, bool e) { (void)b; (void)e; }
static int brcmf_cfg80211_sched_scan_stop(struct wiphy *w, struct net_device *n, int r) { (void)w; (void)n; (void)r; return 0; }
static void brcmf_fweh_unregister(struct brcmf_pub *p, int e) { (void)p; (void)e; }
static void brcmf_fweh_register(struct brcmf_pub *p, int e, void *f) { (void)p; (void)e; (void)f; }
static int brcmf_notify_sched_scan_results_stub;
#define brcmf_notify_sched_scan_results (&brcmf_notify_sched_scan_results_stub)
static int brcmf_cfg80211_update_country(struct brcmf_cfg80211_info *c) { (void)c; return 0; }
'''

MAIN = r'''
static void run_work(struct delayed_work *dw)
{
	if (!dw->pending)
		return;
	dw->pending = 0;
	jiffies += dw->delay;
	dw->work.fn(&dw->work);
}

static struct brcmf_cfg80211_vif vif;
static struct wireless_dev wdev = { NL80211_IFTYPE_STATION };
static struct net_device ndev;
static struct brcmf_if ifp;
static struct brcmf_bus bus_if;
static struct brcmf_pub pub;
static struct brcmf_cfg80211_info cfg;
static struct wiphy wiphy;

static void setup(void)
{
	memset(&cfg, 0, sizeof(cfg)); memset(&vif, 0, sizeof(vif)); memset(&ndev, 0, sizeof(ndev));
	memset(&bus_if, 0, sizeof(bus_if));
	bus_if.state = BRCMF_BUS_UP;
	vif.wdev = wdev;
	ndev.priv = &ifp; ndev.ieee80211_ptr = &vif.wdev;
	ifp = (struct brcmf_if){ &pub, &vif, &ndev, 0 };
	pub = (struct brcmf_pub){ &cfg, { &ifp, NULL }, &bus_if };
	wiphy.cfg = &cfg; cfg.wiphy = &wiphy; cfg.pub = &pub;
	cfg.ps_nap.work.work.fn = brcmf_ps_nap_work;
	mutex_init(&cfg.ps_nap.lock); mutex_init(&cfg.usr_sync);
	nap_lock = &cfg.ps_nap.lock; nap_seen = &cfg.ps_nap;
	fw_pm = -1; fw_pm2 = 200; fw_dtim = 1; fw_bcn_ret = 50; fw_rxchain = -1;
	fw_writes = 0; fw_dtim_queries = 0; fw_fail = 0; fw_dtim_fail = 0;
	fw_dtim_fwerr = 0; fw_dtim_prd_fail = 0; fw_bcn_ret_fail = 0; fw_bad = 0; fw_ap_dtim_prd = 1;
	CHECK(brcmf_cfg80211_up(&ndev) == 0);
}

static void traffic(unsigned long frames) { ndev.stats.rx_packets += frames; }

int main(void)
{
	/* Power save on, no timeout: the nap is written and the sampler runs. */
	setup();
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, true, -1) == 0);
	CHECK(fw_pm == PM_FAST && fw_pm2 == BRCMF_PS_NAP_TIMEOUT_MS);
	CHECK(cfg.ps_nap.armed && cfg.ps_nap.work.pending);
	traffic(1000); run_work(&cfg.ps_nap.work);
	CHECK(fw_pm2 == BRCMF_PS_MAX_TIMEOUT_MS && cfg.ps_nap.applied_ret_ms == BRCMF_PS_MAX_TIMEOUT_MS);

	/* ip link down/up without a new SET_POWER: the nap comes back. */
	CHECK(brcmf_cfg80211_down(&ndev) == 0);
	CHECK(fw_bad == 0 && !cfg.ps_nap.work.pending && cfg.ps_nap.armed && !cfg.ps_nap.up);
	fw_pm2 = 200;			/* whatever the firmware holds now */
	CHECK(brcmf_cfg80211_up(&ndev) == 0);
	CHECK(fw_pm2 == BRCMF_PS_NAP_TIMEOUT_MS && cfg.ps_nap.applied_ret_ms == BRCMF_PS_NAP_TIMEOUT_MS && cfg.ps_nap.work.pending);
	traffic(1000); run_work(&cfg.ps_nap.work);
	CHECK(fw_pm2 == BRCMF_PS_MAX_TIMEOUT_MS);	/* sampler alive after the cycle */
	traffic(2); run_work(&cfg.ps_nap.work);
	CHECK(fw_pm2 == BRCMF_PS_NAP_TIMEOUT_MS);

	/* A failed rewrite on up is retried by the next idle sample. */
	CHECK(brcmf_cfg80211_down(&ndev) == 0);
	fw_pm2 = 200; fw_fail = 1;
	CHECK(brcmf_cfg80211_up(&ndev) == 0);
	CHECK(fw_pm2 == 200 && cfg.ps_nap.applied_ret_ms == 0);
	fw_fail = 0; traffic(2); run_work(&cfg.ps_nap.work);
	CHECK(fw_pm2 == BRCMF_PS_NAP_TIMEOUT_MS && cfg.ps_nap.applied_ret_ms == BRCMF_PS_NAP_TIMEOUT_MS);

	/* Power save off: a sampler instance still in flight writes nothing. */
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, false, -1) == 0);
	CHECK(fw_pm == PM_OFF && !cfg.ps_nap.armed && !cfg.ps_nap.work.pending);
	fw_writes = 0;
	brcmf_ps_nap_work(&cfg.ps_nap.work.work);
	CHECK(fw_writes == 0 && !cfg.ps_nap.work.pending);
	/* ... and an interface cycle does not bring the nap back. */
	CHECK(brcmf_cfg80211_down(&ndev) == 0);
	CHECK(brcmf_cfg80211_up(&ndev) == 0);
	CHECK(fw_writes == 0 && !cfg.ps_nap.work.pending);

	/* A user timeout is passed through and survives a cycle unchanged. */
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, true, 500) == 0);
	CHECK(fw_pm2 == 500 && !cfg.ps_nap.armed);
	CHECK(brcmf_cfg80211_down(&ndev) == 0);
	CHECK(brcmf_cfg80211_up(&ndev) == 0);
	CHECK(fw_pm2 == 500 && !cfg.ps_nap.work.pending);

	/* SET_POWER while going down (vif still ready, sampler stopped):
	 * armed, but the sampler only starts with the next up. */
	setup();
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, true, -1) == 0);
	brcmf_ps_nap_stop(&cfg, false);
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, true, -1) == 0);
	CHECK(cfg.ps_nap.armed && !cfg.ps_nap.work.pending);
	CHECK(brcmf_cfg80211_up(&ndev) == 0);
	CHECK(cfg.ps_nap.work.pending && fw_pm2 == BRCMF_PS_NAP_TIMEOUT_MS);

	/* Resume (non-LPAS and LPAS) rewrites the nap the firmware may have lost. */
	for (int lpas = 0; lpas < 2; lpas++) {
		setup();
		CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, true, -1) == 0);
		cancel_delayed_work_sync(&cfg.ps_nap.work);	/* suspend */
		cfg.suspended = true;
		cfg.wowl.active = true; cfg.wowl.lpas = lpas;
		fw_pm2 = 200;					/* firmware reset default */
		CHECK(brcmf_cfg80211_resume(&wiphy) == 0);
		CHECK(fw_pm2 == BRCMF_PS_NAP_TIMEOUT_MS && cfg.ps_nap.applied_ret_ms == BRCMF_PS_NAP_TIMEOUT_MS);
		CHECK(cfg.ps_nap.work.pending && !cfg.suspended);
		CHECK(lpas_restores == lpas);
	}

	/* Resume with the interface down does not start the sampler. */
	setup();
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, true, -1) == 0);
	CHECK(brcmf_cfg80211_down(&ndev) == 0);
	fw_writes = 0;
	CHECK(brcmf_cfg80211_resume(&wiphy) == 0);
	CHECK(fw_writes == 0 && !cfg.ps_nap.work.pending);

	/* Deep idle DTIM skip queries GET_DTIMPRD once on entry (0/sec steady state)
	 * and restores DTIM + clears rxchain PS across down -> power_save off -> up. */
	setup();
	vif.sme_state |= 1UL << BRCMF_VIF_STATUS_CONNECTED;
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, true, -1) == 0);
	CHECK(fw_rxchain == 1);
	for (int i = 0; i < BRCMF_PS_NAP_IDLE_TICKS; i++)
		run_work(&cfg.ps_nap.work);
	CHECK(fw_pm2 == BRCMF_PS_NAP_DEEP_TIMEOUT_MS && fw_dtim == BRCMF_PS_NAP_IDLE_DTIM);
	CHECK(fw_bcn_ret == BRCMF_PS_NAP_BCN_RET_MS && fw_dtim_queries == 1);
	/* Additional steady-state idle ticks perform zero GET_DTIMPRD ioctls. */
	run_work(&cfg.ps_nap.work);
	run_work(&cfg.ps_nap.work);
	CHECK(fw_dtim_queries == 1);
	/* down -> power_save off while down -> up clears DTIM skip and rxchain PS. */
	CHECK(brcmf_cfg80211_down(&ndev) == 0);
	CHECK(fw_dtim == 1 && fw_bcn_ret == BRCMF_PS_NAP_BCN_RET_DEFAULT_MS);
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, false, -1) == 0);
	CHECK(brcmf_cfg80211_up(&ndev) == 0);
	CHECK(fw_rxchain == 0 && fw_dtim == 1 && fw_bcn_ret == BRCMF_PS_NAP_BCN_RET_DEFAULT_MS);

	/* AP with dtim_prd >= 3 still lowers pm2_bcn_sleep_ret to 10 ms in deep idle. */
	setup();
	vif.sme_state |= 1UL << BRCMF_VIF_STATUS_CONNECTED;
	fw_ap_dtim_prd = 3;
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, true, -1) == 0);
	for (int i = 0; i < BRCMF_PS_NAP_IDLE_TICKS; i++)
		run_work(&cfg.ps_nap.work);
	CHECK(fw_dtim == 1 && fw_bcn_ret == BRCMF_PS_NAP_BCN_RET_MS && fw_dtim_queries == 1);
	run_work(&cfg.ps_nap.work);
	CHECK(fw_dtim_queries == 1);

	/* Disconnected STA never issues GET_DTIMPRD in deep idle. */
	setup();
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, true, -1) == 0);
	for (int i = 0; i < BRCMF_PS_NAP_IDLE_TICKS + 1; i++)
		run_work(&cfg.ps_nap.work);
	CHECK(fw_dtim_queries == 0 && fw_dtim == 1);

	/* Non-STA interface does not arm ps_nap or enable rxchain PS. */
	setup();
	vif.wdev.iftype = NL80211_IFTYPE_AP;
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, true, -1) == 0);
	CHECK(!cfg.ps_nap.armed && fw_rxchain == 0);

	/* Transient -EIO restoring DTIM on down is retried on up after power_save off. */
	setup();
	vif.sme_state |= 1UL << BRCMF_VIF_STATUS_CONNECTED;
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, true, -1) == 0);
	for (int i = 0; i < BRCMF_PS_NAP_IDLE_TICKS; i++)
		run_work(&cfg.ps_nap.work);
	CHECK(fw_dtim == BRCMF_PS_NAP_IDLE_DTIM && fw_bcn_ret == BRCMF_PS_NAP_BCN_RET_MS);
	fw_dtim_fail = -EIO;
	CHECK(brcmf_cfg80211_down(&ndev) == 0);
	CHECK(!cfg.ps_nap.dtim_unsupported && cfg.ps_nap.applied_dtim == BRCMF_PS_NAP_IDLE_DTIM);
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, false, -1) == 0);
	fw_dtim_fail = 0;
	CHECK(brcmf_cfg80211_up(&ndev) == 0);
	CHECK(fw_dtim == 1 && fw_bcn_ret == BRCMF_PS_NAP_BCN_RET_DEFAULT_MS);
	CHECK(cfg.ps_nap.applied_dtim == 1 &&
	      cfg.ps_nap.applied_bcn_ret_ms == BRCMF_PS_NAP_BCN_RET_DEFAULT_MS);

	/* Transient firmware BUSY (-EBADE + -BRCMF_FW_BUSY) on DTIM 3 -> 1 restore
	 * must not latch dtim_unsupported and must retry on the next restore. */
	setup();
	vif.sme_state |= 1UL << BRCMF_VIF_STATUS_CONNECTED;
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, true, -1) == 0);
	for (int i = 0; i < BRCMF_PS_NAP_IDLE_TICKS; i++)
		run_work(&cfg.ps_nap.work);
	CHECK(fw_dtim == BRCMF_PS_NAP_IDLE_DTIM && fw_bcn_ret == BRCMF_PS_NAP_BCN_RET_MS);
	fw_dtim_fail = -EBADE;
	fw_dtim_fwerr = -BRCMF_FW_BUSY;
	CHECK(brcmf_cfg80211_down(&ndev) == 0);
	CHECK(!cfg.ps_nap.dtim_unsupported && cfg.ps_nap.applied_dtim == BRCMF_PS_NAP_IDLE_DTIM);
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, false, -1) == 0);
	fw_dtim_fail = 0;
	fw_dtim_fwerr = 0;
	CHECK(brcmf_cfg80211_up(&ndev) == 0);
	CHECK(fw_dtim == 1 && fw_bcn_ret == BRCMF_PS_NAP_BCN_RET_DEFAULT_MS);
	CHECK(!cfg.ps_nap.dtim_unsupported && cfg.ps_nap.applied_dtim == 1);

	/* Confirmed firmware UNSUPPORTED (-EBADE + -BRCMF_FW_UNSUPPORTED) latches
	 * dtim_unsupported so no further DTIM writes are attempted. */
	setup();
	vif.sme_state |= 1UL << BRCMF_VIF_STATUS_CONNECTED;
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, true, -1) == 0);
	fw_dtim_fail = -EBADE;
	fw_dtim_fwerr = -BRCMF_FW_UNSUPPORTED;
	for (int i = 0; i < BRCMF_PS_NAP_IDLE_TICKS; i++)
		run_work(&cfg.ps_nap.work);
	CHECK(cfg.ps_nap.dtim_unsupported && fw_dtim == 1);

	/* Failed pm2_bcn_sleep_ret write is not cached and retries on next idle tick. */
	setup();
	vif.sme_state |= 1UL << BRCMF_VIF_STATUS_CONNECTED;
	fw_ap_dtim_prd = 3;
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, true, -1) == 0);
	fw_bcn_ret_fail = -EIO;
	for (int i = 0; i < BRCMF_PS_NAP_IDLE_TICKS; i++)
		run_work(&cfg.ps_nap.work);
	CHECK(fw_dtim == 1 && fw_bcn_ret == BRCMF_PS_NAP_BCN_RET_DEFAULT_MS);
	CHECK(cfg.ps_nap.applied_bcn_ret_ms == BRCMF_PS_NAP_BCN_RET_DEFAULT_MS);
	fw_bcn_ret_fail = 0;
	run_work(&cfg.ps_nap.work);
	CHECK(fw_bcn_ret == BRCMF_PS_NAP_BCN_RET_MS &&
	      cfg.ps_nap.applied_bcn_ret_ms == BRCMF_PS_NAP_BCN_RET_MS);

	/* Firmware roam while CONNECTED invalidates cached AP DTIM and re-caps listen interval. */
	setup();
	vif.sme_state |= 1UL << BRCMF_VIF_STATUS_CONNECTED;
	fw_ap_dtim_prd = 1;
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, true, -1) == 0);
	for (int i = 0; i < BRCMF_PS_NAP_IDLE_TICKS; i++)
		run_work(&cfg.ps_nap.work);
	CHECK(fw_dtim == BRCMF_PS_NAP_IDLE_DTIM && fw_dtim_queries == 1);
	fw_ap_dtim_prd = 3;
	brcmf_ps_nap_roamed(&cfg);
	run_work(&cfg.ps_nap.work);
	CHECK(fw_dtim_queries == 2 && fw_dtim == 1 && fw_bcn_ret == BRCMF_PS_NAP_BCN_RET_MS);

	/* Transient GET_DTIMPRD -EIO after roam must not mark dtim_prd_valid so next tick retries. */
	setup();
	vif.sme_state |= 1UL << BRCMF_VIF_STATUS_CONNECTED;
	fw_ap_dtim_prd = 1;
	CHECK(brcmf_cfg80211_set_power_mgmt(&wiphy, &ndev, true, -1) == 0);
	for (int i = 0; i < BRCMF_PS_NAP_IDLE_TICKS; i++)
		run_work(&cfg.ps_nap.work);
	CHECK(fw_dtim == BRCMF_PS_NAP_IDLE_DTIM && fw_dtim_queries == 1);
	brcmf_ps_nap_roamed(&cfg);
	fw_dtim_prd_fail = -EIO;
	run_work(&cfg.ps_nap.work);
	CHECK(fw_dtim_queries == 2 && fw_dtim == 1 && !cfg.ps_nap.dtim_prd_valid);
	fw_dtim_prd_fail = 0;
	run_work(&cfg.ps_nap.work);
	CHECK(fw_dtim_queries == 3 && fw_dtim == BRCMF_PS_NAP_IDLE_DTIM && cfg.ps_nap.dtim_prd_valid);

	CHECK(fw_bad == 0 && !cfg.ps_nap.lock.held);
	printf("brcmf ps nap: all cases passed (%d up, %d down, %d cancels)\n", ups, downs, cancels);
	return 0;
}
'''

MUTATIONS = {
    # Old behaviour: down forgets the nap, so up never rewrites it.
    'down-disarms': ('\telse\n\t\tcfg->ps_nap.up = false;',
                     '\telse\n\t\tcfg->ps_nap.up = false, cfg->ps_nap.armed = false;'),
    # The sampler keeps writing after power save changed.
    'work-unlocked-gate': ('if (!cfg->ps_nap.armed || !cfg->ps_nap.up || !ifp ||',
                           'if (!ifp ||'),
    # Resume restarts the sampler without rewriting the firmware.
    'resume-no-write': ('\tbrcmf_ps_nap_resync(cfg, ifp);\n\tmutex_unlock(&cfg->ps_nap.lock);\n\tbrcmf_cfg80211_update_country',
                        '\tif (cfg->ps_nap.armed && cfg->ps_nap.up) brcmf_ps_nap_start(cfg);\n\tmutex_unlock(&cfg->ps_nap.lock);\n\tbrcmf_cfg80211_update_country'),
    # Cancel after the teardown, as the first version did.
    'stop-after-teardown': ('\tif (ifp->bsscfgidx == 0)\n\t\tbrcmf_ps_nap_stop(cfg, false);\n\n\tmutex_lock(&cfg->usr_sync);\n\terr = __brcmf_cfg80211_down(ifp);\n\tmutex_unlock(&cfg->usr_sync);\n',
                            '\tmutex_lock(&cfg->usr_sync);\n\terr = __brcmf_cfg80211_down(ifp);\n\tmutex_unlock(&cfg->usr_sync);\n\tif (ifp->bsscfgidx == 0)\n\t\tbrcmf_ps_nap_stop(cfg, false);\n'),
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path)
    parser.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = parser.parse_args()

    source = (DRIVER / 'cfg80211.c').read_text()
    defines = ''.join(define(source, n) for n in (
        'BRCMF_PS_MAX_TIMEOUT_MS', 'BRCMF_PS_NAP_TIMEOUT_MS',
        'BRCMF_PS_NAP_BUSY_FPS', 'BRCMF_PS_NAP_BULK_FPS',
        'BRCMF_PS_NAP_IDLE_TICKS', 'BRCMF_PS_NAP_IDLE_DTIM',
        'BRCMF_PS_NAP_IDLE_FPS', 'BRCMF_PS_NAP_BUSY_TIMEOUT_MS',
        'BRCMF_PS_NAP_DEEP_TIMEOUT_MS', 'BRCMF_PS_NAP_BCN_RET_MS',
        'BRCMF_PS_NAP_BCN_RET_DEFAULT_MS', 'BRCMF_PS_NAP_SAMPLE_MS'))
    names = ['brcmf_ps_nap_set_dtim', 'brcmf_ps_nap_roamed', 'brcmf_ps_nap_start',
             'brcmf_ps_nap_resync', 'brcmf_ps_nap_stop',
             'brcmf_ps_nap_work', 'brcmf_set_rxchain_pwrsave',
             'brcmf_cfg80211_set_power_mgmt',
             'brcmf_cfg80211_resume', 'brcmf_cfg80211_up', 'brcmf_cfg80211_down']
    body = ''.join(function(source, n) for n in names)
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        if body.count(old) != 1:
            raise SystemExit(f'mutation {args.mutation} does not apply')
        body = body.replace(old, new)
    code = PREFIX + defines + body + MAIN

    def run(out):
        out.mkdir(parents=True, exist_ok=True)
        src = out / 'ps-nap.c'
        src.write_text(code)
        exe = out / 'ps-nap'
        subprocess.run(['clang', '-std=gnu11', '-O1', '-g', '-Wall', '-Wno-unused-function',
                        '-Wno-unused-variable', '-fsanitize=address,undefined',
                        '-fno-sanitize-recover=all', str(src), '-o', str(exe)], check=True)
        result = subprocess.run([str(exe)], capture_output=True, text=True)
        receipt = {'exit': result.returncode, 'stdout': result.stdout, 'stderr': result.stderr,
                   'limits': 'Observing host stubs, single-threaded; no firmware, workqueue or wiphy lock proof.'}
        (out / 'results.json').write_text(json.dumps(receipt, indent=2) + '\n')
        print(json.dumps(receipt))
        return result.returncode

    if args.out:
        raise SystemExit(run(args.out))
    with tempfile.TemporaryDirectory(prefix='brcmf-ps-nap-') as temp:
        raise SystemExit(run(Path(temp)))


if __name__ == '__main__':
    main()
