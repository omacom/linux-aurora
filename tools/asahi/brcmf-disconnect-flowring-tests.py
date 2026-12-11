#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Run production brcmfmac disconnect/carrier/flowring-create code against observing stubs."""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / 'drivers/net/wireless/broadcom/brcm80211/brcmfmac'


def function(source, name):
    match = re.search(
        r'^(?:static\s+)?(?:void|bool|int|s32|u32)\s+' + name + r'\([^;]*?\)\s*\{',
        source, re.M)
    if not match:
        raise ValueError('Missing function ' + name)
    end = source.index('{', match.start()) + 1
    depth = 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[match.start():end] + '\n'


PREFIX = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int32_t s32;
typedef uint16_t __le16;
typedef uint32_t __le32;
typedef uint64_t dma_addr_t;
typedef unsigned long ulong;

#define BIT(n) (1UL << (n))
#define ETH_ALEN 6
#define GFP_KERNEL 0
#define cpu_to_le16(x) (x)
#define cpu_to_le32(x) (x)
#define brcmf_dbg(...) ((void)0)
#define bphy_err(drvr, ...) ((void)(drvr))
#define spin_lock_irqsave(l, f) ((void)(l), (f) = 0)
#define spin_unlock_irqrestore(l, f) ((void)(l), (void)(f))
#define atomic_set(p, v) (*(p) = (v))

#define BRCMF_MAX_IFS 4
#define BRCMF_FLOWRING_INVALID_ID 0xffffffffU
#define BRCMF_H2D_TXFLOWRING_MAX_ITEM 512
#define BRCMF_H2D_TXFLOWRING_ITEMSIZE 48
#define BRCMF_H2D_MSGRING_CONTROL_SUBMIT 0
#define BRCMF_H2D_MSGRING_FLOWRING_IDSTART 2
#define MSGBUF_TYPE_FLOW_RING_CREATE 0x11
#define BRCMF_C_DISASSOC 52
#define BRCMF_BTCOEX_ENABLED 1
#define BRCMF_PROFILE_FWSUP_NONE 0

enum brcmf_bus_state { BRCMF_BUS_DOWN, BRCMF_BUS_UP };
enum nl80211_iftype {
	NL80211_IFTYPE_STATION = 2,
	NL80211_IFTYPE_AP = 3,
	NL80211_IFTYPE_P2P_CLIENT = 8,
	NL80211_IFTYPE_P2P_DEVICE = 10,
};
enum {
	BRCMF_VIF_STATUS_READY = 0,
	BRCMF_VIF_STATUS_CONNECTING = 1,
	BRCMF_VIF_STATUS_CONNECTED = 2,
	BRCMF_VIF_STATUS_EAP_SUCCESS = 4,
	BRCMF_VIF_STATUS_ASSOC_SUCCESS = 5,
	BRCMF_SCAN_STATUS_SUPPRESS = 1,
};
/* STOP_REASONS */

struct net_device {
	bool carrier;
	bool stopped;
	void *priv;
};
struct wiphy { struct brcmf_cfg80211_info *cfg; };
struct wireless_dev {
	struct wiphy *wiphy;
	struct net_device *netdev;
	int iftype;
};
struct brcmf_cfg80211_profile {
	u8 bssid[ETH_ALEN];
	int use_fwsup;
};
struct brcmf_if;
struct brcmf_cfg80211_vif {
	struct brcmf_if *ifp;
	struct wireless_dev wdev;
	struct brcmf_cfg80211_profile profile;
	unsigned long sme_state;
};
struct brcmf_bus {
	enum brcmf_bus_state state;
	struct brcmf_pub *drvr;
	void *dev;
};
struct brcmf_pub {
	struct brcmf_bus *bus_if;
	struct brcmf_if *iflist[BRCMF_MAX_IFS];
};
struct brcmf_if {
	struct brcmf_pub *drvr;
	struct brcmf_cfg80211_vif *vif;
	struct net_device *ndev;
	int bsscfgidx;
	unsigned int netif_stop;
	int netif_stop_lock;
};
struct brcmf_cfg80211_info {
	struct brcmf_pub *pub;
	unsigned long scan_status;
};
struct brcmf_scb_val_le {
	__le32 val;
	u8 ea[ETH_ALEN];
};
struct brcmf_commonring {
	int outstanding_tx;
	bool locked;
	void *buf_addr;
};
struct msgbuf_common_hdr {
	u8 msgtype;
	u8 ifidx;
	u8 flags;
	u8 rsvd0;
	__le32 request_id;
};
struct msgbuf_buf_addr {
	__le32 low_addr;
	__le32 high_addr;
};
struct msgbuf_tx_flowring_create_req {
	struct msgbuf_common_hdr msg;
	u8 da[ETH_ALEN];
	u8 sa[ETH_ALEN];
	u8 tid;
	u8 if_flags;
	__le16 flow_ring_id;
	u8 tc;
	u8 priority;
	__le16 int_vector;
	__le16 max_items;
	__le16 len_item;
	struct msgbuf_buf_addr flow_ring_addr;
};
struct brcmf_msgbuf_work_item {
	u32 flowid;
	int ifidx;
	u8 sa[ETH_ALEN];
	u8 da[ETH_ALEN];
};
struct brcmf_msgbuf {
	struct brcmf_pub *drvr;
	struct brcmf_commonring *commonrings[1];
	struct brcmf_commonring *flowrings[4];
	dma_addr_t flowring_dma_handle[4];
	void *flow;
};

static struct brcmf_bus bus;
static struct brcmf_pub pub;
static struct brcmf_cfg80211_info cfg;
static struct wiphy wiphy;
static struct net_device ndev[2];
static struct brcmf_if ifp[2];
static struct brcmf_cfg80211_vif vif[2];
static struct brcmf_commonring ctrl_ring;
static struct brcmf_commonring flow_rings[4];
static struct brcmf_msgbuf msgbuf;
static struct msgbuf_tx_flowring_create_req last_req;

static unsigned int disassoc_calls, disconnected_calls, dma_allocs, flowring_deletes;
static unsigned int ring_writes, carrier_off_before_disassoc;
static bool vif_up = true;

static inline bool test_and_clear_bit(int bit, unsigned long *p)
{
	bool was = (*p & BIT(bit)) != 0;
	*p &= ~BIT(bit);
	return was;
}
static inline void clear_bit(int bit, unsigned long *p) { *p &= ~BIT(bit); }
static inline struct brcmf_cfg80211_info *wiphy_to_cfg(struct wiphy *w) { return w->cfg; }
static inline void *netdev_priv(struct net_device *d) { return d->priv; }
static inline bool check_vif_up(struct brcmf_cfg80211_vif *v) { (void)v; return vif_up; }
static inline bool netif_carrier_ok(const struct net_device *d) { return d->carrier; }
static inline void brcmf_bus_update_link_active(struct brcmf_pub *drvr) { (void)drvr; }
static inline void netif_carrier_on(struct net_device *d) { d->carrier = true; }
static inline void netif_carrier_off(struct net_device *d) { d->carrier = false; }
static inline void netif_stop_queue(struct net_device *d) { d->stopped = true; }
static inline void netif_wake_queue(struct net_device *d) { d->stopped = false; }

static struct brcmf_if *brcmf_get_ifp(struct brcmf_pub *d, int ifidx)
{
	if (ifidx < 0 || ifidx >= BRCMF_MAX_IFS)
		return NULL;
	return d->iflist[ifidx];
}
static s32 brcmf_fil_cmd_data_set(struct brcmf_if *i, u32 cmd, void *data, u32 len)
{
	(void)data; (void)len;
	assert(cmd == BRCMF_C_DISASSOC);
	disassoc_calls++;
	if (i->ndev && !i->ndev->carrier && (i->netif_stop & BRCMF_NETIF_STOP_REASON_DISCONNECTED))
		carrier_off_before_disassoc++;
	return 0;
}
static void cfg80211_disconnected(struct net_device *d, u16 reason, const u8 *ie,
				  size_t ie_len, bool locally_generated, int gfp)
{
	(void)d; (void)reason; (void)ie; (void)ie_len; (void)locally_generated; (void)gfp;
	disconnected_calls++;
}
static void brcmf_btcoex_set_mode(struct brcmf_cfg80211_vif *v, int m, u16 d)
{
	(void)v; (void)m; (void)d;
}
static void brcmf_set_pmk(struct brcmf_if *i, u8 *p, u16 l) { (void)i; (void)p; (void)l; }
static void *dma_alloc_coherent(void *dev, size_t sz, dma_addr_t *h, int gfp)
{
	(void)dev; (void)sz; (void)gfp;
	dma_allocs++;
	*h = 0xbf688000ULL;
	return (void *)0x1000;
}
static void brcmf_commonring_config(struct brcmf_commonring *r, u16 max, u16 sz, void *buf)
{
	(void)max; (void)sz;
	r->buf_addr = buf;
}
static void brcmf_commonring_lock(struct brcmf_commonring *r) { r->locked = true; }
static void brcmf_commonring_unlock(struct brcmf_commonring *r) { r->locked = false; }
static void *brcmf_commonring_reserve_for_write(struct brcmf_commonring *r)
{
	assert(r->locked);
	return &last_req;
}
static int brcmf_commonring_write_complete(struct brcmf_commonring *r)
{
	assert(r->locked);
	ring_writes++;
	return 0;
}
static u8 brcmf_flowring_tid(void *f, u16 flowid) { (void)f; (void)flowid; return 0; }
static void brcmf_msgbuf_flowring_delete(struct brcmf_msgbuf *m, u16 flowid)
{
	(void)m; (void)flowid;
	flowring_deletes++;
}
static void brcmf_msgbuf_remove_flowring(struct brcmf_msgbuf *m, u16 flowid)
{
	brcmf_msgbuf_flowring_delete(m, flowid);
}
"""

MAIN = r"""
static void reset_state(void)
{
	memset(&bus, 0, sizeof(bus));
	memset(&pub, 0, sizeof(pub));
	memset(&cfg, 0, sizeof(cfg));
	memset(&wiphy, 0, sizeof(wiphy));
	memset(ndev, 0, sizeof(ndev));
	memset(ifp, 0, sizeof(ifp));
	memset(vif, 0, sizeof(vif));
	memset(&ctrl_ring, 0, sizeof(ctrl_ring));
	memset(flow_rings, 0, sizeof(flow_rings));
	memset(&msgbuf, 0, sizeof(msgbuf));
	memset(&last_req, 0, sizeof(last_req));

	bus.state = BRCMF_BUS_UP;
	bus.drvr = &pub;
	pub.bus_if = &bus;
	cfg.pub = &pub;
	wiphy.cfg = &cfg;
	msgbuf.drvr = &pub;
	msgbuf.commonrings[0] = &ctrl_ring;
	for (int i = 0; i < 4; i++)
		msgbuf.flowrings[i] = &flow_rings[i];

	for (int i = 0; i < 2; i++) {
		ndev[i].priv = &ifp[i];
		ndev[i].carrier = true;
		ifp[i].drvr = &pub;
		ifp[i].ndev = &ndev[i];
		ifp[i].vif = &vif[i];
		vif[i].ifp = &ifp[i];
		vif[i].wdev.wiphy = &wiphy;
		vif[i].wdev.netdev = &ndev[i];
		vif[i].wdev.iftype = NL80211_IFTYPE_STATION;
		vif[i].sme_state = BIT(BRCMF_VIF_STATUS_READY) | BIT(BRCMF_VIF_STATUS_CONNECTED);
		pub.iflist[i] = &ifp[i];
	}
	disassoc_calls = disconnected_calls = dma_allocs = flowring_deletes = 0;
	ring_writes = carrier_off_before_disassoc = 0;
	vif_up = true;
}

int main(void)
{
	unsigned int cases = 0;

	/* 1. Host disconnect drops carrier and stops TX before DISASSOC; wake keeps queue stopped. */
	reset_state();
	assert(brcmf_cfg80211_disconnect(&wiphy, &ndev[0], 3) == 0);
	assert(!ndev[0].carrier && ndev[0].stopped);
	assert(ifp[0].netif_stop == BRCMF_NETIF_STOP_REASON_DISCONNECTED);
	assert(disassoc_calls == 1 && carrier_off_before_disassoc == 1 && disconnected_calls == 1);
	brcmf_bus_change_state(&bus, BRCMF_BUS_DOWN);
	assert(ifp[0].netif_stop == (BRCMF_NETIF_STOP_REASON_DISCONNECTED | BRCMF_NETIF_STOP_REASON_BUS));
	brcmf_bus_change_state(&bus, BRCMF_BUS_UP);
	assert(ifp[0].netif_stop == BRCMF_NETIF_STOP_REASON_DISCONNECTED && ndev[0].stopped);
	cases++;

	/* 2. Suspend wowl==NULL link_down drops carrier before DISASSOC for STA and P2P_CLIENT. */
	for (int t = 0; t < 2; t++) {
		reset_state();
		vif[0].wdev.iftype = t ? NL80211_IFTYPE_P2P_CLIENT : NL80211_IFTYPE_STATION;
		assert(brcmf_link_down(&vif[0], 1, true));
		assert(!ndev[0].carrier && ndev[0].stopped);
		assert(ifp[0].netif_stop == BRCMF_NETIF_STOP_REASON_DISCONNECTED);
		assert(disassoc_calls == 1 && carrier_off_before_disassoc == 1);
		brcmf_bus_change_state(&bus, BRCMF_BUS_DOWN);
		brcmf_bus_change_state(&bus, BRCMF_BUS_UP);
		assert(ndev[0].stopped);
		cases++;
	}

	/* 3. Non-STA/P2P_CLIENT link_down does not touch a missing netdev (e.g. P2P_DEVICE). */
	reset_state();
	vif[1].wdev.iftype = NL80211_IFTYPE_P2P_DEVICE;
	vif[1].wdev.netdev = NULL;
	ifp[1].ndev = NULL;
	assert(brcmf_link_down(&vif[1], 1, true));
	assert(disassoc_calls == 1 && disconnected_calls == 0);
	cases++;

	/* 4. Stale flowring create queued before carrier drop is discarded without DMA or FW req. */
	reset_state();
	assert(brcmf_cfg80211_disconnect(&wiphy, &ndev[0], 3) == 0);
	struct brcmf_msgbuf_work_item work = { .flowid = 1, .ifidx = 0 };
	assert(brcmf_msgbuf_flowring_create_worker(&msgbuf, &work) == BRCMF_FLOWRING_INVALID_ID);
	assert(dma_allocs == 0 && ring_writes == 0 && flowring_deletes == 1);
	cases++;

	/* 5. Missing interface or netdev also drops stale flowring create cleanly. */
	reset_state();
	pub.iflist[1] = NULL;
	struct brcmf_msgbuf_work_item missing = { .flowid = 2, .ifidx = 1 };
	assert(brcmf_msgbuf_flowring_create_worker(&msgbuf, &missing) == BRCMF_FLOWRING_INVALID_ID);
	assert(dma_allocs == 0 && ring_writes == 0 && flowring_deletes == 1);
	cases++;

	/* 6. Connected interface creates its flowring normally. */
	reset_state();
	struct brcmf_msgbuf_work_item live = { .flowid = 1, .ifidx = 0 };
	assert(brcmf_msgbuf_flowring_create_worker(&msgbuf, &live) == 1);
	assert(dma_allocs == 1 && ring_writes == 1 && flowring_deletes == 0);
	assert(last_req.msg.msgtype == MSGBUF_TYPE_FLOW_RING_CREATE);
	cases++;

	printf("%u disconnect carrier and flowring create controls passed\n", cases);
	return 0;
}
"""


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path)
    parser.add_argument('--mutation', choices=[
        'drop-disconnect-carrier',
        'drop-link-down-carrier',
        'drop-worker-carrier-guard',
    ])
    args = parser.parse_args()

    core_h = (DRIVER / 'core.h').read_text()
    reasons = re.search(r'enum brcmf_netif_stop_reason\s*\{[^}]+\};', core_h).group(0)
    sources = {name: (DRIVER / name).read_text()
               for name in ('core.c', 'cfg80211.c', 'msgbuf.c')}
    groups = {
        'core.c': ['brcmf_txflowblock_if', 'brcmf_net_setcarrier', 'brcmf_bus_change_state'],
        'cfg80211.c': ['brcmf_link_down', 'brcmf_cfg80211_disconnect'],
        'msgbuf.c': ['brcmf_msgbuf_flowring_create_worker'],
    }
    body = ''.join(function(sources[g], fn) for g, fns in groups.items() for fn in fns)
    if args.mutation == 'drop-disconnect-carrier':
        body = body.replace('\tbrcmf_net_setcarrier(ifp, false);\n\tcfg80211_disconnected(',
                            '\tcfg80211_disconnected(', 1)
    elif args.mutation == 'drop-link-down-carrier':
        body = body.replace('\t\t\tbrcmf_net_setcarrier(vif->ifp, false);\n', '', 1)
    elif args.mutation == 'drop-worker-carrier-guard':
        body = body.replace('if (!ifp || !ifp->ndev || !netif_carrier_ok(ifp->ndev))',
                            'if (false)', 1)

    code = PREFIX.replace('/* STOP_REASONS */', reasons) + body + MAIN

    def run(out):
        out.mkdir(parents=True, exist_ok=True)
        src = out / 'controls.c'
        src.write_text(code)
        exe = out / 'controls'
        subprocess.run(['clang', '-std=gnu11', '-O1', '-g', '-fsanitize=address,undefined',
                        '-fno-sanitize-recover=all', str(src), '-o', str(exe)], check=True)
        res = subprocess.run([str(exe)], capture_output=True, text=True)
        receipt = {'exit': res.returncode, 'stdout': res.stdout, 'stderr': res.stderr,
                   'limits': 'Observing host stubs; no firmware, kernel TX locking or hardware timing proof.'}
        (out / 'results.json').write_text(json.dumps(receipt, indent=2) + '\n')
        print(json.dumps(receipt))
        return res.returncode

    if args.out:
        raise SystemExit(run(args.out))
    with tempfile.TemporaryDirectory(prefix='brcmf-disconnect-') as tmp:
        raise SystemExit(run(Path(tmp)))


if __name__ == '__main__':
    main()
