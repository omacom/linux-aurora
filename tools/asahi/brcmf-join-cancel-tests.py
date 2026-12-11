#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Run brcmfmac's replacement-join cancellation against scripted firmware events."""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
CFG = ROOT / 'drivers/net/wireless/broadcom/brcm80211/brcmfmac/cfg80211.c'


def function(source, name):
    match = re.search(r'^(?:static\s+)?(?:void|int|s32|bool)\s+' + name +
                      r'\([^;]*?\)\s*\{', source, re.M)
    if not match:
        raise ValueError('Missing function ' + name)
    end = source.index('{', match.start()) + 1
    depth = 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[match.start():end] + '\n'


PREFIX = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
typedef uint8_t u8; typedef uint32_t __le32;
#define BIT(n) (1UL << (n))
#define ETH_ALEN 6
#define cpu_to_le32(x) (x)
#define smp_load_acquire(p) (*(p))
#define smp_store_release(p, v) (*(p) = (v))
#define smp_mb() __sync_synchronize()
#define brcmf_dbg(...) ((void)0)
#define GFP_KERNEL 0
#define WLAN_REASON_DEAUTH_LEAVING 3
#define WLAN_STATUS_AUTH_TIMEOUT 16
#define BRCMF_C_DISASSOC 52
enum { BRCMF_C_GET_PM = 85, BRCMF_C_DOWN = 3, BRCMF_C_UP = 2, BRCMF_C_SET_PM = 86 };
typedef uint32_t u32;
#define BRCMF_JOIN_CANCEL_TIMEOUT 1000
enum { BRCMF_VIF_STATUS_READY, BRCMF_VIF_STATUS_CONNECTING, BRCMF_VIF_STATUS_CONNECTED,
       BRCMF_VIF_STATUS_EAP_SUCCESS, BRCMF_VIF_STATUS_ASSOC_SUCCESS };
struct completion { bool done; };
struct brcmf_cfg80211_profile { u8 bssid[ETH_ALEN]; };
struct brcmf_cfg80211_vif { unsigned long sme_state; struct brcmf_cfg80211_profile profile;
 struct completion join_cancel_done; bool join_canceling, join_reset; };
struct brcmf_pub { int unused; };
struct net_device { int unused; };
struct brcmf_if { struct brcmf_cfg80211_vif *vif; struct net_device *ndev; struct brcmf_pub *drvr; };
struct brcmf_scb_val_le { __le32 val; u8 ea[ETH_ALEN]; };
struct cfg80211_connect_resp_params { int status; };
static bool test_bit(int i, unsigned long *p) { return *p & BIT(i); }
static void set_bit(int i, unsigned long *p) { *p |= BIT(i); }
static void clear_bit(int i, unsigned long *p) { *p &= ~BIT(i); }
static bool test_and_clear_bit(int i, unsigned long *p) { bool o = test_bit(i, p); clear_bit(i, p); return o; }
static void reinit_completion(struct completion *c) { c->done = false; }

/* Scripted firmware: what the event path does while the DISASSOC is outstanding. */
enum fw { FW_TERMINAL, FW_SILENT, FW_ENDED_NORMALLY, FW_CONNECTED_NORMALLY };
static enum fw fw;
static unsigned disassocs, connect_failures, resets, queued;
static struct brcmf_if *cur;
static int brcmf_fil_cmd_data_set(struct brcmf_if *ifp, int cmd, void *d, int len)
{
 (void)d; (void)len; assert(cmd == BRCMF_C_DISASSOC); disassocs++;
 struct brcmf_cfg80211_vif *v = ifp->vif;
 switch (fw) {
 case FW_TERMINAL:
  /* brcmf_notify_connect_status(): sees join_canceling, signals the waiter. */
  assert(v->join_canceling); v->join_cancel_done.done = true; break;
 case FW_SILENT: break;
 case FW_ENDED_NORMALLY:
  /* The old join's last event was handled just before the flag: it failed. */
  clear_bit(BRCMF_VIF_STATUS_CONNECTING, &v->sme_state); break;
 case FW_CONNECTED_NORMALLY:
  clear_bit(BRCMF_VIF_STATUS_CONNECTING, &v->sme_state);
  set_bit(BRCMF_VIF_STATUS_CONNECTED, &v->sme_state); break;
 }
 return 0;
}
/* Station reset: DOWN ends the firmware join. */
static unsigned pm_now = 2;
static int brcmf_fil_cmd_int_get(struct brcmf_if *ifp, int cmd, u32 *v)
{ (void)ifp; assert(cmd == BRCMF_C_GET_PM); *v = pm_now; return 0; }
static int brcmf_fil_cmd_int_set(struct brcmf_if *ifp, int cmd, u32 v)
{
 /* Old-join events are ignored throughout the reset. */
 assert(ifp->vif->join_canceling);
 if (cmd == BRCMF_C_DOWN) resets++;
 if (cmd == BRCMF_C_SET_PM) assert(v == pm_now);
 return 0;
}
/* Firmware events still queued for the event worker (a late event of the old join). */
static bool brcmf_fweh_idle(struct brcmf_pub *d) { (void)d; return !queued; }
static unsigned long wait_for_completion_timeout(struct completion *c, unsigned long t)
{ (void)t; return c->done; }
static void cfg80211_connect_done(struct net_device *n, struct cfg80211_connect_resp_params *r, int g)
{ (void)n; (void)g; assert(r->status == WLAN_STATUS_AUTH_TIMEOUT); connect_failures++; }
'''

MAIN = r'''
static struct brcmf_cfg80211_vif vif;
static struct net_device nd;
static struct brcmf_pub pub;
static struct brcmf_if ifp = { &vif, &nd, &pub };
static void reset(unsigned long state, bool canceling)
{
 memset(&vif, 0, sizeof(vif)); vif.sme_state = state | BIT(BRCMF_VIF_STATUS_READY);
 vif.join_canceling = canceling; disassocs = connect_failures = resets = queued = 0;
}
#define CONNECTING BIT(BRCMF_VIF_STATUS_CONNECTING)
int main(void)
{
 unsigned cases = 0;
 /* A pending join: one DISASSOC, its terminal event, the replacement may join. */
 reset(CONNECTING, false); fw = FW_TERMINAL;
 assert(brcmf_cancel_pending_join(&ifp) == 0);
 assert(disassocs == 1 && !vif.join_canceling && !test_bit(BRCMF_VIF_STATUS_CONNECTING, &vif.sme_state));
 cases++;
 /* The old join ended before the cancel was armed: nothing to cancel, nothing sent. */
 reset(0, false); fw = FW_SILENT;
 assert(brcmf_cancel_pending_join(&ifp) == 0);
 assert(disassocs == 0 && !vif.join_canceling && connect_failures == 0);
 cases++;
 /* It ended through the normal path between the test and the flag: no wedge, no extra failure. */
 reset(CONNECTING, false); fw = FW_ENDED_NORMALLY;
 assert(brcmf_cancel_pending_join(&ifp) == 0);
 assert(!vif.join_canceling && connect_failures == 0);
 cases++;
 /* Same race, but the old join connected: the link stays, the replacement is refused once. */
 reset(CONNECTING, false); fw = FW_CONNECTED_NORMALLY;
 assert(brcmf_cancel_pending_join(&ifp) == -EBUSY);
 assert(!vif.join_canceling && test_bit(BRCMF_VIF_STATUS_CONNECTED, &vif.sme_state));
 cases++;
 /* Silent firmware: the first cancel fails the old request once and keeps ignoring its events. */
 reset(CONNECTING, false); fw = FW_SILENT;
 assert(brcmf_cancel_pending_join(&ifp) == -EBUSY);
 assert(vif.join_canceling && connect_failures == 1 && disassocs == 1);
 assert(!test_bit(BRCMF_VIF_STATUS_CONNECTING, &vif.sme_state));
 /* The next connect cancels again; still silent: the station is reset, the flag kept, still refused. */
 assert(brcmf_cancel_pending_join(&ifp) == -EBUSY);
 assert(vif.join_canceling && vif.join_reset && disassocs == 2 && resets == 1 && connect_failures == 1);
 /* A late old-join event is still queued: no replacement yet, and no further firmware commands. */
 queued = 1;
 assert(brcmf_cancel_pending_join(&ifp) == -EBUSY);
 assert(vif.join_canceling && vif.join_reset && disassocs == 2 && resets == 1);
 /* The queue drained (the event was ignored under the flag): the replacement is admitted. */
 queued = 0;
 assert(brcmf_cancel_pending_join(&ifp) == 0);
 assert(!vif.join_canceling && !vif.join_reset && disassocs == 2 && resets == 1);
 assert(!test_bit(BRCMF_VIF_STATUS_CONNECTING, &vif.sme_state));
 cases++;
 /* A retry that gets the terminal event also ends the cancel. */
 reset(0, true); fw = FW_TERMINAL;
 assert(brcmf_cancel_pending_join(&ifp) == 0);
 assert(!vif.join_canceling && disassocs == 1);
 cases++;
 printf("%u join cancellation controls passed\n", cases);
 return 0;
}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path)
    parser.add_argument('--mutation', choices=['no-recheck', 'skip-retry-disassoc', 'retry-wedge',
                                              'no-barrier-arm', 'admit-unfenced', 'no-reset'])
    args = parser.parse_args()
    source = CFG.read_text()
    body = ''.join(function(source, name) for name in
                   ('brcmf_join_canceling', 'brcmf_set_join_canceling', 'brcmf_station_reset',
                    'brcmf_cancel_pending_join'))
    if args.mutation == 'no-recheck':
        # The timeout path no longer sees a join that ended through the normal path.
        body = body.replace('if (!retry &&\n\t\t    !test_bit(BRCMF_VIF_STATUS_CONNECTING, &vif->sme_state))\n\t\t\tgoto ended;\n', '')
    elif args.mutation == 'skip-retry-disassoc':
        # The pre-fix retry: wait again without asking the firmware again.
        body = body.replace('\terr = brcmf_fil_cmd_data_set(ifp, BRCMF_C_DISASSOC, &scb, sizeof(scb));',
                            '\terr = retry ? 0 : brcmf_fil_cmd_data_set(ifp, BRCMF_C_DISASSOC, &scb, sizeof(scb));')
    elif args.mutation == 'retry-wedge':
        # The pre-fix timeout: every retry returns -EBUSY.
        body = body.replace('\t\tif (!retry) {\n\t\t\t/* Fail the old host request once',
                            '\t\tif (true) {\n\t\t\t/* Fail the old host request once')
    elif args.mutation == 'no-barrier-arm':
        # Cancel even when the join already ended before the flag was armed.
        body = body.replace('\tif (!retry && !test_bit(BRCMF_VIF_STATUS_CONNECTING, &vif->sme_state))\n\t\tgoto ended;\n', '')
    elif args.mutation == 'admit-unfenced':
        # Admit after the reset without waiting for queued events.
        body = body.replace('\t\tif (!brcmf_fweh_idle(ifp->drvr))\n\t\t\treturn -EBUSY;\n', '')
    elif args.mutation == 'no-reset':
        # The d3b50118 behaviour: a second silent cancel admits at once.
        body = body.replace('\t\tif (!brcmf_station_reset(ifp))\n\t\t\tvif->join_reset = true;\n\t\treturn -EBUSY;\n',
                            '\t\tgoto cancelled;\n')
    code = PREFIX + body + MAIN

    def run(out):
        out.mkdir(parents=True, exist_ok=True)
        src = out / 'join-cancel.c'
        src.write_text(code)
        exe = out / 'join-cancel'
        subprocess.run(['clang', '-std=gnu11', '-O1', '-g', '-fsanitize=address,undefined',
                        '-fno-sanitize-recover=all', str(src), '-o', str(exe)], check=True)
        result = subprocess.run([str(exe)], capture_output=True, text=True)
        receipt = {'exit': result.returncode, 'stdout': result.stdout, 'stderr': result.stderr,
                   'limits': 'Scripted firmware events, one thread; no firmware timing or lock-order proof.'}
        (out / 'results.json').write_text(json.dumps(receipt, indent=2) + '\n')
        print(json.dumps(receipt))
        return result.returncode

    if args.out:
        raise SystemExit(run(args.out))
    with tempfile.TemporaryDirectory(prefix='brcmf-join-cancel-') as temp:
        raise SystemExit(run(Path(temp)))


if __name__ == '__main__':
    main()
