#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Run production regulatory/PCIe PM and TX worker code against observing stubs."""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / 'drivers/net/wireless/broadcom/brcm80211/brcmfmac'


def function(source, name):
    match = re.search(r'^(?:static\s+)?(?:void|int|bool|s32|irqreturn_t)\s+' + name +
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
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
typedef int32_t s32; typedef uint32_t u32; typedef uint8_t u8; typedef uint32_t __le32;
typedef int irqreturn_t;
enum { IRQ_NONE, IRQ_HANDLED, IRQ_WAKE_THREAD };
#define le32_to_cpu(x) (x)
#define BIT(n) (1U << (n))
#define container_of(p,t,m) ((t *)((char *)(p)-offsetof(t,m)))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x,v) ((x)=(v))
#define smp_load_acquire(p) (*(p))
#define brcmf_dbg(...) ((void)0)
#define bphy_err(...) ((void)drvr)
#define bphy_info_once(d, ...) ((void)(d))
#define brcmf_info(...) ((void)0)
#define brcmf_err(...) ((void)0)
#define __brcmf_err(...) ((void)0)
#define dev_info(d, ...) ((void)(d))
#define spin_lock_irqsave(l,f) ((void)(l),(f)=0)
#define spin_unlock_irqrestore(l,f) ((void)(l),(void)(f))
struct mutex { int dummy; };
#define mutex_lock(m) ((void)(m))
#define mutex_unlock(m) ((void)(m))
#define BRCMF_PCIE_L1_HOLD_S2IDLE BIT(0)
#define BRCMF_PCIE_L1_HOLD_UNASSOC BIT(1)
#define BRCMF_PCIE_L1_HOLD_ALL (BRCMF_PCIE_L1_HOLD_S2IDLE | BRCMF_PCIE_L1_HOLD_UNASSOC)
#define BRCMF_MAX_IFS 4
#define BRCMF_H2D_HOST_D3_INFORM 3
#define BRCMF_H2D_HOST_D0_INFORM 0
#define BRCMF_PCIE_MBDATA_TIMEOUT 1
#define BCMA_CORE_PCIE2 1
#define BRCMFMAC_PCIE_STATE_UP 1
#define BRCMFMAC_PCIE_STATE_DOWN 0
#define wait_event_timeout(q,c,t) ((void)(c))
enum brcmf_bus_state { BRCMF_BUS_DOWN, BRCMF_BUS_UP };
/* STOP_REASONS */
struct net_device { bool stopped; unsigned drains, wakes; };
struct brcmf_pub;
struct completion { bool done; };
struct wireless_dev { int iftype; };
struct brcmf_cfg80211_vif { unsigned long sme_state; struct wireless_dev wdev; struct brcmf_cfg80211_vif *next;
 struct completion link_down; struct completion join_cancel_done; bool join_canceling, join_reset; };
struct brcmf_if { struct brcmf_cfg80211_vif *vif; struct brcmf_pub *drvr; struct net_device *ndev;
 unsigned netif_stop; int netif_stop_lock, bsscfgidx; };
struct device { void *data; };
struct pci_dev { struct device dev; int irq; bool state_saved; unsigned short device; };
struct work_struct { bool queued, on_freezable_wq; };
struct brcmf_pciedev_info { bool mbdata_completed, irq_ready, ready, timer, sleep_reset_blocked, setup_complete;
 bool setup_failed, reset_wanted, in_irq;
 bool wowl_irq, wowl_enabled, irq_wake_enabled, wowl_sleeping, fwseed, s2idle_d0;
 struct mutex l1_hold_lock;
 struct work_struct l1_hold_work;
 u8 l1_hold_mask;
 bool link_active;
 bool irq_allocated, unmasked, d3_suspended, resume_failed, have_msi, wowl_deep, wowl_deep_hot;
 int state, setup_wait, mbdata_resp_wait; struct { u32 ramsize; } *ci; struct pci_dev *pdev;
 struct { u32 tcm_base_address; } shared;
 struct { int intmask, mailboxmask, mailboxint, int_d2h_db, int_fn0; } *reginfo; };
struct pcie_priv { struct brcmf_pciedev_info *devinfo; };
struct brcmf_bus { enum brcmf_bus_state state; struct brcmf_pub *drvr; bool wowl_transport, wowl_wake;
 bool wowl_s2idle_only, wowl_deep_relay, dark_held;
 struct { struct pcie_priv *pcie; } bus_priv; };
struct brcmf_proto { void *pd; };
struct brcmf_pub { struct brcmf_bus *bus_if; struct brcmf_if *iflist[BRCMF_MAX_IFS];
 struct brcmf_proto *proto; };
struct brcmf_cfg80211_info { struct brcmf_pub *pub;
 bool suspended, country_pending, force_band_setup; char country_alpha2[2];
unsigned long scan_status; struct wiphy *wiphy;
struct {struct brcmf_cfg80211_vif *first;} vif_list;
struct {bool active, nd_enabled, lpas; int pre_pmmode;} wowl;
bool radio_downed;
struct {int work, lock;} ps_nap; };
struct ieee80211_supported_band { int band; };
struct wiphy {
 struct brcmf_cfg80211_info *cfg;
 struct ieee80211_supported_band *bands[4];
 u32 available_antennas_rx, available_antennas_tx;
};
struct regulatory_request { char alpha2[2]; int initiator; };
struct brcmf_fil_country_le { char alpha2[2]; __le32 rev; char ccode[4]; };
struct brcmf_msgbuf_work_item { struct brcmf_msgbuf_work_item *next; };
struct brcmf_msgbuf { struct brcmf_pub *drvr; bool tx_suspended;
 struct work_struct flowring_work, txflow_work; void *txflow_wq;
 unsigned long flow_map[1]; unsigned max_flowrings;
 struct brcmf_msgbuf_work_item *pending; };
#define for_each_set_bit(i,p,n) for ((i)=0;(i)<(n);(i)++) if ((*(p)&BIT(i)))
#define clear_bit(i,p) (*(p)&=~BIT(i))
static struct brcmf_bus bus;
static struct brcmf_pub pub;
static struct brcmf_proto proto;
static struct brcmf_msgbuf msgbuf;
static struct net_device ndev[2];
static struct brcmf_if ifp[2];
static struct brcmf_cfg80211_info cfg;
static struct wiphy wiphy;
static struct device device;
static struct pci_dev pdev;
static struct brcmf_pciedev_info devinfo;
static struct pcie_priv pcie;
static unsigned country_gets, sets, bands, txflows, creates, cancels, removes, probes;
static int failure, translation, d0_error, probe_error;
static u32 retain;
static bool ack;
static char applied[2];
static void netif_stop_queue(struct net_device *n) { n->stopped=true; }
static void netif_wake_queue(struct net_device *n) {
 assert(bus.state==BRCMF_BUS_UP); assert(devinfo.ready && devinfo.irq_ready);
 n->stopped=false; n->wakes++;
}
static void netif_tx_disable(struct net_device *n) {
 assert(bus.state==BRCMF_BUS_UP); assert(ifp[n-ndev].netif_stop & BRCMF_NETIF_STOP_REASON_BUS);
 n->stopped=true; n->drains++;
}
static void *dev_get_drvdata(struct device *d) {return d->data;}
static struct brcmf_cfg80211_info *wiphy_to_cfg(struct wiphy *w) {return w->cfg;}
static struct brcmf_if *brcmf_get_ifp(struct brcmf_pub *p,int i) {return p->iflist[i];}
static void can_command(void) {assert(!cfg.suspended && bus.state==BRCMF_BUS_UP);}
static int brcmf_fil_iovar_data_get(struct brcmf_if *i,const char *s,void *v,size_t n) {
 (void)i;(void)s;(void)n;can_command();country_gets++;memset(v,0,sizeof(struct brcmf_fil_country_le));return failure==1?-EIO:0;
}
static int brcmf_fil_iovar_data_set(struct brcmf_if *i,const char *s,void *v,size_t n) {
 (void)i;(void)s;(void)n;can_command();sets++;memcpy(applied,v,2);return failure==2?-EIO:0;
}
static int brcmf_translate_country_code(struct brcmf_pub *p,char *a,struct brcmf_fil_country_le *c) {
 (void)p;memcpy(c->alpha2,a,2);return translation;
}
/* Firmware GETs copy their input into the request and only reply on success. */
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define cfg_to_wiphy(c) ((c)->wiphy)
#define brcmf_dbg_hex_dump(...) ((void)0)
#define BRCMF_HE_CMD_ENABLE 1
#define BRCMF_HE_CMD_DEFCAP 2
#define NL80211_BAND_2GHZ 0
#define NL80211_BAND_6GHZ 3
struct brcmf_he_defcap { u8 mac_cap[6], phy_cap[11]; };
static bool he_reply, ht_reply, queried_6g;
static unsigned he_updates, ht_updates, dirty_requests;
static int brcmf_fil_xtlv_int8_get(struct brcmf_if *i,const char *s,int id,u8 *v) {
 assert(id==BRCMF_HE_CMD_ENABLE);
 if (*v) dirty_requests++;
 if (!he_reply) return -EIO;
 *v=1;
 return 0;
}
static int brcmf_fil_xtlv_data_get(struct brcmf_if *i,const char *s,int id,void *data,size_t n) {
 const u8 *v=data;
 assert(id==BRCMF_HE_CMD_DEFCAP);
 for (size_t j=0;j<n;j++) if (v[j]) dirty_requests++;
 return -EIO;
}
static int brcmf_fil_iovar_int_get(struct brcmf_if *i,const char *s,u32 *v) {
 if (*v) dirty_requests++;
 if (strcmp(s,"nmode") || !ht_reply) return -EIO;
 *v=1;
 return 0;
}
#define brcmf_get_bwcap(i,cap,has_6g) (queried_6g=(has_6g))
#define brcmf_update_ht_cap(b,...) (ht_updates+=((b)->band==NL80211_BAND_2GHZ))
#define brcmf_update_he_cap(b,...) (he_updates+=((b)->band==NL80211_BAND_6GHZ))
#define brcmf_update_vht_cap(...) abort()
static int brcmf_construct_chaninfo(struct brcmf_cfg80211_info *c,u32 *cap) {
 (void)c;can_command();bands++;return failure==3?-EIO:0;
}
static struct brcmf_msgbuf_work_item *brcmf_msgbuf_dequeue_work(struct brcmf_msgbuf *m) {
 struct brcmf_msgbuf_work_item *w=m->pending;if(w)m->pending=w->next;return w;
}
static void brcmf_msgbuf_flowring_create_worker(struct brcmf_msgbuf *m,struct brcmf_msgbuf_work_item *w) {
 (void)w;assert(!m->tx_suspended && devinfo.state==BRCMFMAC_PCIE_STATE_UP);creates++;
}
static void brcmf_msgbuf_txflow(struct brcmf_msgbuf *m,u32 i) {
 (void)i;assert(!m->tx_suspended && devinfo.state==BRCMFMAC_PCIE_STATE_UP);txflows++;
}
#define kfree free
static int freezable_wq_sentinel;
static void *system_freezable_wq = &freezable_wq_sentinel;
static bool wq_frozen;
static unsigned l1_hold_cancels;
static int aspm_at_pci_save;
static bool schedule_work(struct work_struct *w) {w->queued=true;w->on_freezable_wq=false;return true;}
static bool queue_work(void *q,struct work_struct *w) {w->queued=true;w->on_freezable_wq=(q==system_freezable_wq);return true;}
static bool flush_work(struct work_struct *w) {assert(!(wq_frozen && w->queued && w->on_freezable_wq));w->queued=false;return true;}
#define dev_warn_ratelimited(dev, ...) ((void)(dev))
static void cancel_work_sync(struct work_struct *w) {
 if (w == &devinfo.l1_hold_work) {
  w->queued = false;
  l1_hold_cancels++;
  return;
 }
 assert(msgbuf.tx_suspended);w->queued=false;cancels++;
}
static void brcmf_pcie_fwcon_timer(struct brcmf_pciedev_info *d,bool on) {d->timer=on;}
#define PM_SUSPEND_TO_IDLE 1
#define PM_SUSPEND_ON 0
#define BRCM_PCIE_4378_DEVICE_ID 0x4425
#define PCIE_LINK_STATE_L1 BIT(1)
static int pm_suspend_target_state = PM_SUSPEND_TO_IDLE;
static bool wakeup_enabled = true;
static bool device_may_wakeup(struct device *d) {(void)d;return wakeup_enabled;}
static int wake_error, save_error, aspm_disable_error;
static unsigned d3_informs, d0_informs, aspm_disables, aspm_restores;
static int aspm_suppressed_mask;
static int pcie_aspm_sleep_disable(struct pci_dev *p, int state) {
 assert(p == &pdev);
 if (aspm_disable_error) return aspm_disable_error;
 aspm_disables++; aspm_suppressed_mask |= state; return 0;
}
static void pcie_aspm_sleep_restore(struct pci_dev *p, int state) {
 assert(p == &pdev);
 aspm_restores++; aspm_suppressed_mask &= ~state;
}
static bool device_present, sleep_owned, relayed;
static unsigned wake_refs, hard_wakes;
static int enable_irq_wake(int irq) {
 assert(irq==pdev.irq && !wake_refs);
 if(!wake_error)wake_refs++;
 return wake_error;
}
static void disable_irq_wake(int irq) {
 assert(irq==pdev.irq && wake_refs==1);wake_refs--;
}
static void pm_wakeup_hard_event(struct device *dev) {
 assert(dev==&pdev.dev && wake_refs==1);hard_wakes++;
}
static void brcmf_pcie_poll_mb_data(struct brcmf_pciedev_info *d) {abort();}
static void brcmf_proto_msgbuf_rx_trigger(struct device *dev) {abort();}
static void brcmf_pcie_bus_console_read(struct brcmf_pciedev_info *d,bool err) {
 assert(device_present);
}
static int pci_save_state(struct pci_dev *p) {
 /* PCI saves the header before a capability save can fail. */
 p->state_saved=true;
 aspm_at_pci_save=aspm_suppressed_mask;
 return save_error;
}
static int irq_depth; static unsigned kicks, sync_irqs, bar_reads, resumed_calls;
static unsigned bar_writes, reset_allows, reset_requests;
static int last_resumed_err;
static u32 tcm_shared;
/* The SMC relays the radio's wake in this (firmware) sleep. */
static bool apple_sleep_radio_wake_relayed(void) {return relayed;}
#define APPLE_SLEEP_RADIO_WAKE_WIFI (1U << 0)
static void apple_sleep_radio_wake_set(unsigned int mask, bool armed) {(void)mask; (void)armed;}
/* The last word of the dongle's RAM: the shared area's address, if the firmware kept it. */
static u32 brcmf_pcie_read_ram32(struct brcmf_pciedev_info *d,u32 off) {
 assert(device_present && off==d->ci->ramsize-4);return tcm_shared;}
static void disable_irq(int irq) {(void)irq;irq_depth++;}
static void enable_irq(int irq) {
 (void)irq;assert(irq_depth>0);
 assert(device_present || devinfo.d3_suspended);
 assert(!wake_refs && !devinfo.wowl_sleeping && !devinfo.s2idle_d0);
 irq_depth--;
}
static void synchronize_irq(int irq) {
 (void)irq;assert(devinfo.d3_suspended || !devinfo.irq_ready);sync_irqs++;
}
static void irq_wake_thread(int irq,void *id) {(void)irq;(void)id;kicks++;}
/* The function stayed in D0 with its link up: no handler may run during the restore. */
static void pci_restore_state(struct pci_dev *p) {
 assert(device_present && irq_depth==1 && devinfo.d3_suspended);
 p->state_saved=false;
}
static bool pci_device_is_present(struct pci_dev *p) {
 assert(p==&pdev);
 assert(devinfo.d3_suspended);
 return device_present;
}
static int brcmf_pcie_pm_leave_D3(struct device *dev);
static int brcmf_pcie_send_mb_data(struct brcmf_pciedev_info *d,int mb) {
 if(mb==BRCMF_H2D_HOST_D3_INFORM) {d3_informs++;
  assert(ndev[0].stopped && ndev[1].stopped && ndev[0].drains && ndev[1].drains);
  assert(msgbuf.tx_suspended && cancels==2);d->mbdata_completed=ack;
 } else {d0_informs++;assert(d->state==BRCMFMAC_PCIE_STATE_UP);return d0_error;}
 return 0;
}
static u32 brcmf_pcie_read_pcie32(struct brcmf_pciedev_info *d,int r) {(void)d;(void)r;assert(device_present);bar_reads++;return retain;}
static void brcmf_pcie_write_pcie32(struct brcmf_pciedev_info *d,int r,u32 v) {
 assert(device_present);
 if(r==d->reginfo->mailboxint) {
  assert(d->in_irq && v==retain);bar_writes++;return;
 }
 assert(r==d->reginfo->mailboxmask);
 assert(!v || d->irq_ready || d->wowl_sleeping);
 d->unmasked=!!v;bar_writes++;
}
static void brcmf_pcie_select_core(struct brcmf_pciedev_info *d,int c) {(void)d;(void)c;}
static void brcmf_pcie_hostready(struct brcmf_pciedev_info *d) {assert(d->irq_ready);d->ready=true;}
static void brcmf_chip_detach(void *c) {(void)c;}
static void brcmf_pcie_remove(struct pci_dev *p) {(void)p;removes++;}
static int brcmf_pcie_probe(struct pci_dev *p,void *id) {(void)p;(void)id;probes++;return probe_error;}
/* Not a J713 sleep unless explicitly enabled: the radio sleep hooks do nothing. */
static bool apple_radio_sleep_owned(struct device *d) {(void)d;return sleep_owned;}
static int apple_radio_sleep_endpoint_prepare(struct device *d,void (*finish)(struct device *)) {(void)d;(void)finish;return 0;}
static int apple_radio_sleep_endpoint_suspended(struct device *d) {(void)d;return 0;}
static int apple_radio_sleep_endpoint_resume(struct device *d) {(void)d;return 0;}
static void apple_radio_sleep_endpoint_resumed(struct device *d,int r) {(void)d;resumed_calls++;last_resumed_err=r;}
/* Only a sleep that owns the radio gets to this callback. */
static void brcmf_pcie_sleep_finish(struct device *d) {(void)d;abort();}
static void brcmf_bus_cancel_reset_work(struct brcmf_bus *b) {(void)b;}
static void brcmf_bus_allow_reset_work(struct brcmf_bus *b) {(void)b;reset_allows++;}
static void brcmf_bus_schedule_reset(struct brcmf_bus *b) {(void)b;reset_requests++;}
static bool pm_dark_wake(void) {return false;}
static int brcmf_pcie_pm_leave_D3(struct device *dev);
'''

CALLBACK_STUBS = r'''
#define BRCMF_FEAT_WOWL_ARP_ND 1
#define BRCMF_FEAT_PNO 2
#define NL80211_IFTYPE_STATION 2
#define NL80211_IFTYPE_AP 3
enum { BRCMF_C_GET_PM, BRCMF_C_DOWN, BRCMF_C_UP, BRCMF_C_SET_PM };
#define BRCMF_E_PFN_NET_FOUND 1
#define BRCMF_SCAN_STATUS_BUSY 1
#define BRCMF_VIF_STATUS_READY 2
#define BRCMF_VIF_STATUS_CONNECTED 3
#define WLAN_REASON_UNSPECIFIED 1
#define test_bit(i,p) ((*(p)&BIT(i))!=0)
#define BRCMF_VIF_STATUS_CONNECTING 5
#define WLAN_STATUS_AUTH_TIMEOUT 16
static bool test_and_clear_bit(int i, unsigned long *p) {bool o=test_bit(i,p);*p&=~BIT(i);return o;}
struct cfg80211_connect_resp_params {int status;};
static unsigned connect_failures;
static void cfg80211_connect_done(struct net_device *n,struct cfg80211_connect_resp_params *r,int g) {(void)n;(void)g;assert(r->status==WLAN_STATUS_AUTH_TIMEOUT);connect_failures++;}
static void reinit_completion(struct completion *c) {c->done=false;}
static bool brcmf_join_canceling(struct brcmf_cfg80211_vif *v) {return v->join_canceling;}
static void brcmf_set_join_canceling(struct brcmf_cfg80211_vif *v,bool b) {v->join_canceling=b;}
#define list_for_each_entry(v,h,m) for ((v)=(h)->first;(v);(v)=(v)->next)
struct cfg80211_wowlan {bool any, magic_pkt;};
#define BRCMF_FEAT_WOWL 3
#define BRCMF_FEAT_LPAS 4
#define GFP_KERNEL 0
static unsigned lpas_restores, wake_reports;
static void cfg80211_report_wowlan_wakeup(struct wireless_dev *w,void *i,int g) {(void)w;(void)i;(void)g;wake_reports++;}
static int brcmf_configure_lpas(struct brcmf_cfg80211_info *c,struct brcmf_if *i,struct cfg80211_wowlan *w) {(void)c;(void)i;(void)w;can_command();return 0;}
static int brcmf_restore_lpas(struct brcmf_cfg80211_info *c,struct brcmf_if *i) {
 (void)i;assert(bus.state==BRCMF_BUS_UP);lpas_restores++;c->wowl.lpas=c->wowl.active=false;return failure==4?-EIO:0;
}
static bool vif_up;
static struct net_device *cfg_to_ndev(struct brcmf_cfg80211_info *c) {return c->pub->iflist[0]->ndev;}
static struct brcmf_if *netdev_priv(struct net_device *n) {return &ifp[n-ndev];}
static bool check_vif_up(struct brcmf_cfg80211_vif *v) {(void)v;return vif_up;}
static unsigned feats;
static bool brcmf_feat_is_enabled(struct brcmf_if *i,int f) {(void)i;return feats&BIT(f);}
static void brcmf_report_wowl_wakeind(struct wiphy *w,struct brcmf_if *i) {(void)w;(void)i;can_command();}
static void brcmf_fil_iovar_int_set(struct brcmf_if *i,const char *s,int n) {(void)i;(void)s;(void)n;can_command();}
static void brcmf_config_wowl_pattern(struct brcmf_if *i,const char *s,void *p,int n,void *q,int t) {(void)i;(void)s;(void)p;(void)n;(void)q;(void)t;can_command();}
static void brcmf_configure_arp_nd_offload(struct brcmf_if *i,bool b) {(void)i;(void)b;can_command();}
static int reinit_step, fail_step, configured_pm;
static int observe_reinit(struct brcmf_if *ifp_arg, int cmd) {
 assert(ifp_arg == &ifp[0] && bus.state == BRCMF_BUS_UP);
 assert(devinfo.ready && devinfo.irq_ready && cfg.suspended);
 assert(cmd == reinit_step);
 return ++reinit_step == fail_step ? -EIO : 0;
}
static unsigned radio_up_get_pm, radio_up_calls, radio_up_set_pm;
static bool radio_fail_get_pm, radio_fail_up;
static bool is_station_reinit(void) {
 return ifp[0].vif && ifp[0].vif->wdev.iftype == NL80211_IFTYPE_STATION &&
  test_bit(BRCMF_VIF_STATUS_READY, &ifp[0].vif->sme_state);
}
static int brcmf_fil_cmd_int_get(struct brcmf_if *i, int cmd, u32 *value) {
 *value = configured_pm;
 if (cfg.suspended && cmd == BRCMF_C_GET_PM && (!is_station_reinit() || radio_fail_get_pm)) {
  assert(i == &ifp[0] && bus.state == BRCMF_BUS_UP && devinfo.ready && devinfo.irq_ready);
  radio_up_get_pm++;
  return radio_fail_get_pm ? -EIO : 0;
 }
 return observe_reinit(i, cmd);
}
static unsigned suspend_downs;
static int brcmf_fil_cmd_int_set(struct brcmf_if *i, int cmd, int value) {
 if (cfg.wowl.active) {
  can_command();
  return 0;
 }
 if (!cfg.suspended && cmd == BRCMF_C_DOWN) {
  can_command();
  assert(value == 1);
  suspend_downs++;
  return 0;
 }
 if (cfg.suspended && (!is_station_reinit() || radio_fail_get_pm || radio_fail_up)) {
  assert(i == &ifp[0] && bus.state == BRCMF_BUS_UP && devinfo.ready && devinfo.irq_ready);
  if (cmd == BRCMF_C_UP) {
   assert(value == 1);
   radio_up_calls++;
   return radio_fail_up ? -EIO : 0;
  }
  if (cmd == BRCMF_C_SET_PM) {
   assert(value == configured_pm);
   radio_up_set_pm++;
   return 0;
  }
 }
 assert(value == (cmd == BRCMF_C_SET_PM ? configured_pm : 1));
 return observe_reinit(i, cmd);
}
static void brcmf_cfg80211_sched_scan_stop(struct wiphy *w,struct net_device *n,int i) {(void)w;(void)n;(void)i;can_command();}
static void brcmf_fweh_unregister(struct brcmf_pub *p,int e) {(void)p;(void)e;}
#define brcmf_fweh_register(p,e,f) ((void)(p),(void)(e))
static void brcmf_abort_scanning(struct brcmf_cfg80211_info *c) {(void)c;can_command();}
static unsigned wowl_offs;
static void brcmf_bus_wowl_config(struct brcmf_bus *b,bool e) {(void)b;if(!e)wowl_offs++;}
/* A DISASSOC goes out for a connected vif; the firmware's link down event completes its link_down. */
static unsigned link_downs, link_waits;
static bool brcmf_link_down(struct brcmf_cfg80211_vif *v,int r,bool b) {bool sent=v->sme_state&BIT(BRCMF_VIF_STATUS_CONNECTED);(void)r;(void)b;can_command();link_downs++;if(sent)v->link_down.done=true;return sent;}
static unsigned long msecs_to_jiffies(unsigned int m) {return m;}
static unsigned long wait_for_completion_timeout(struct completion *c,unsigned long t) {assert(t==500);link_waits++;return c->done;}
static void brcmf_delay(int t) {(void)t;}
static void brcmf_set_mpc(struct brcmf_if *i,int v) {(void)i;(void)v;can_command();}
static unsigned wowl_configs;
static int brcmf_configure_wowl(struct brcmf_cfg80211_info *c,struct brcmf_if *i,struct cfg80211_wowlan *w) {(void)c;(void)i;(void)w;can_command();wowl_configs++;return 0;}
static void brcmf_keepalive_start(struct brcmf_if *i,int n) {(void)i;(void)n;can_command();}
/* The nap sampler itself is covered by brcmf-ps-nap-tests.py. */
#define cancel_delayed_work_sync(w) ((void)(w))
#define mutex_lock(m) ((void)(m))
#define mutex_unlock(m) ((void)(m))
static void brcmf_ps_nap_resync(struct brcmf_cfg80211_info *c,struct brcmf_if *i) {(void)c;(void)i;}
'''

MAIN = r'''
static void reset(void) {
 memset(&bus,0,sizeof(bus));memset(&pub,0,sizeof(pub));memset(ndev,0,sizeof(ndev));
 memset(ifp,0,sizeof(ifp));memset(&cfg,0,sizeof(cfg));memset(&msgbuf,0,sizeof(msgbuf));
 memset(&devinfo,0,sizeof(devinfo));
 bus.state=BRCMF_BUS_UP;bus.drvr=&pub;bus.bus_priv.pcie=&pcie;pcie.devinfo=&devinfo;
 pub.bus_if=&bus;pub.proto=&proto;proto.pd=&msgbuf;msgbuf.drvr=&pub;msgbuf.max_flowrings=4;
 for(int i=0;i<2;i++){ifp[i].drvr=&pub;ifp[i].ndev=&ndev[i];pub.iflist[i]=&ifp[i];}
 cfg.pub=&pub;cfg.wiphy=&wiphy;wiphy.cfg=&cfg;vif_up=true;device.data=&bus;devinfo.pdev=&pdev;
 static typeof(*devinfo.reginfo) regs={.int_d2h_db=1,.int_fn0=2,.mailboxmask=4,.mailboxint=8};
 assert(!wake_refs);hard_wakes=0;
 devinfo.reginfo=&regs;bar_writes=reset_allows=reset_requests=0;
 devinfo.state=BRCMFMAC_PCIE_STATE_UP;devinfo.irq_ready=devinfo.ready=devinfo.timer=true;
 devinfo.setup_complete=true;
 devinfo.irq_allocated=devinfo.unmasked=devinfo.have_msi=true;irq_depth=0;kicks=0;pdev.device=0;
 sync_irqs=bar_reads=resumed_calls=0;last_resumed_err=0;device_present=true;sleep_owned=false;
 static typeof(*devinfo.ci) chip={.ramsize=0x1000};devinfo.ci=&chip;
 devinfo.shared.tcm_base_address=0x800;tcm_shared=0;relayed=false;
 country_gets=sets=bands=txflows=creates=cancels=removes=probes=0;
 failure=translation=d0_error=probe_error=wake_error=save_error=aspm_disable_error=0;
 ack=true;retain=1;d3_informs=d0_informs=aspm_disables=aspm_restores=0;aspm_suppressed_mask=0;aspm_at_pci_save=0;
 wq_frozen=false;l1_hold_cancels=0;
 pm_suspend_target_state=PM_SUSPEND_TO_IDLE;feats=0;wakeup_enabled=true;
 suspend_downs=radio_up_get_pm=radio_up_calls=radio_up_set_pm=0;
 radio_fail_get_pm=radio_fail_up=false;
}
static void hint(const char *a) {
 struct regulatory_request r={.alpha2={a[0],a[1]}};brcmf_cfg80211_reg_notifier(&wiphy,&r);
}
int main(void) {
 unsigned cases=0;
 /* Failed mode reads must not enable HT, HE or a 6 GHz bandwidth query. */
 for(int ht=0;ht<2;ht++)for(int he=0;he<2;he++) {
  struct ieee80211_supported_band legacy={.band=NL80211_BAND_2GHZ};
  struct ieee80211_supported_band band={.band=NL80211_BAND_6GHZ};
  reset();ht_reply=ht;he_reply=he;ht_updates=he_updates=dirty_requests=0;
  wiphy.bands[legacy.band]=&legacy;
  wiphy.bands[band.band]=&band;
  assert(!brcmf_setup_wiphybands(&cfg));
  assert(queried_6g==he && he_updates==he && ht_updates==ht);
  assert(!dirty_requests);
  assert(wiphy.available_antennas_rx==1 && wiphy.available_antennas_tx==1);
  wiphy.bands[legacy.band]=wiphy.bands[band.band]=NULL;
  cases++;
 }
 he_reply=ht_reply=false;
 /* Non-WoW station resume reinitializes wireless state while preserving PM. */
 for (int fail = 0; fail <= 4; fail++) {
  struct brcmf_cfg80211_vif vif = {
   .sme_state = BIT(BRCMF_VIF_STATUS_READY),
   .wdev.iftype = NL80211_IFTYPE_STATION,
  };
  reset();
  ifp[0].vif = &vif;
  reinit_step = 0;
  fail_step = fail;
  configured_pm = 2;
  cfg.suspended = true;
  assert(brcmf_cfg80211_resume(&wiphy) == (fail ? -EIO : 0));
  assert(reinit_step == (fail ? fail : 4) && !cfg.suspended);
  cases++;
 }
 /*
  * The reinit's DOWN ends a pending or cancelled join: its host request fails once, and
  * the join stays fenced (flag set, reset recorded) for the next connect to release.
  */
 for (int state = 0; state < 3; state++) {
  struct brcmf_cfg80211_vif vif = {
   .sme_state = BIT(BRCMF_VIF_STATUS_READY) | (state == 1 ? BIT(BRCMF_VIF_STATUS_CONNECTING) : 0),
   .wdev.iftype = NL80211_IFTYPE_STATION,
   .join_canceling = state == 2,
  };
  reset();
  ifp[0].vif = &vif;
  reinit_step = fail_step = 0;
  configured_pm = 2;
  connect_failures = 0;
  cfg.suspended = true;
  assert(brcmf_cfg80211_resume(&wiphy) == 0);
  assert(connect_failures == (state == 1));
  assert(vif.join_canceling == (state != 0) && vif.join_reset == (state != 0));
  assert(!test_bit(BRCMF_VIF_STATUS_CONNECTING, &vif.sme_state));
  cases++;
 }
 /*
  * A DOWN that fails ends no join: a pending join is not fenced and keeps its events,
  * and a join already being cancelled stays fenced.
  */
 for (int state = 1; state < 3; state++) {
  struct brcmf_cfg80211_vif vif = {
   .sme_state = BIT(BRCMF_VIF_STATUS_READY) | (state == 1 ? BIT(BRCMF_VIF_STATUS_CONNECTING) : 0),
   .wdev.iftype = NL80211_IFTYPE_STATION,
   .join_canceling = state == 2,
  };
  reset();
  ifp[0].vif = &vif;
  reinit_step = 0;
  fail_step = 2;
  configured_pm = 2;
  connect_failures = 0;
  cfg.suspended = true;
  assert(brcmf_cfg80211_resume(&wiphy) == -EIO);
  assert(reinit_step == 2 && !cfg.suspended && connect_failures == 0);
  assert(vif.join_canceling == (state == 2) && !vif.join_reset);
  assert(test_bit(BRCMF_VIF_STATUS_CONNECTING, &vif.sme_state) == (state == 1));
  cases++;
 }
 /* Non-station or not-ready VIF skips non-WoW resume reinitialization. */
 for (int ap = 0; ap < 2; ap++) {
  struct brcmf_cfg80211_vif vif = {
   .sme_state = ap ? BIT(BRCMF_VIF_STATUS_READY) : 0,
   .wdev.iftype = ap ? NL80211_IFTYPE_AP : NL80211_IFTYPE_STATION,
  };
  reset();
  ifp[0].vif = &vif;
  reinit_step = fail_step = 0;
  cfg.suspended = true;
  assert(!brcmf_cfg80211_resume(&wiphy) && !reinit_step && !cfg.suspended);
  cases++;
 }
for(int up=0;up<2;up++)for(int fail=0;fail<2;fail++) {
 reset();vif_up=up;
 assert(!brcmf_cfg80211_suspend(&wiphy,NULL) && cfg.suspended);
 assert(!brcmf_pcie_pm_enter_D3(&device));hint("AU");hint("GB");
 assert(!country_gets && cfg.country_pending);
 assert(!brcmf_pcie_pm_leave_D3(&device));failure=fail;
  /* A regulatory error keeps its retry and existing diagnostics; it must
   * not make cfg80211 shut down every interface from the PM callback. */
  assert(!brcmf_cfg80211_resume(&wiphy));
 assert(!cfg.suspended && cfg.country_pending==!!fail && country_gets==1);
 if(!fail)assert(!memcmp(applied,"GB",2));cases++;
}
 for(int sleep=0;sleep<2;sleep++)for(int down=0;down<2;down++) {
  reset();cfg.suspended=sleep;bus.state=down?BRCMF_BUS_DOWN:BRCMF_BUS_UP;
  hint("AU");hint("GB");hint("00");hint("9X");
  if(sleep || down) {
   assert(!country_gets && !sets && !bands && cfg.country_pending);
   assert(!memcmp(cfg.country_alpha2,"GB",2));
   cfg.suspended=false;bus.state=BRCMF_BUS_UP;
   assert(!brcmf_cfg80211_update_country(&cfg));
   assert(country_gets==1 && sets==1 && bands==1 && !memcmp(applied,"GB",2));
  } else assert(country_gets==2 && sets==2 && bands==2);
  assert(!cfg.country_pending);unsigned before=country_gets;
  assert(!brcmf_cfg80211_update_country(&cfg) && country_gets==before);cases++;
 }
 for(int fail=1;fail<=3;fail++) {
  reset();cfg.force_band_setup=true;failure=fail;hint("AU");
  assert(cfg.country_pending && cfg.force_band_setup);
  failure=0;assert(!brcmf_cfg80211_update_country(&cfg));
  assert(!cfg.country_pending && !cfg.force_band_setup);cases++;
 }
 reset();translation=-EAGAIN;hint("AU");assert(!sets && !cfg.country_pending);
 cfg.force_band_setup=true;hint("AU");assert(sets==1 && bands==1);cases++;
 reset();translation=-EINVAL;hint("AU");assert(!sets && cfg.country_pending);cases++;
 for(unsigned stopped=0;stopped<8;stopped++) {
  reset();ifp[1].netif_stop=stopped;ndev[1].stopped=!!stopped;
  assert(!brcmf_pcie_pm_enter_D3(&device));
  assert(bus.state==BRCMF_BUS_DOWN && msgbuf.tx_suspended && !devinfo.timer);
  assert(devinfo.state==BRCMFMAC_PCIE_STATE_DOWN);
  /* Simulate completion work arriving after cancellation. It must retain
   * both pending ring creation and the TX bitmap without touching PCIe. */
  msgbuf.pending=calloc(1,sizeof(*msgbuf.pending));msgbuf.flow_map[0]=BIT(1)|BIT(3);
  brcmf_msgbuf_flowring_worker(&msgbuf.flowring_work);
  brcmf_msgbuf_txflow_worker(&msgbuf.txflow_work);
  assert(msgbuf.pending && !creates && !txflows && msgbuf.flow_map[0]==10);
  brcmf_txflowblock_if(&ifp[0],BRCMF_NETIF_STOP_REASON_FLOW,false);
  assert(ndev[0].stopped);
  devinfo.irq_ready=devinfo.ready=false;
  assert(!brcmf_pcie_pm_leave_D3(&device));
  assert(bus.state==BRCMF_BUS_UP && !msgbuf.tx_suspended && devinfo.timer);
  assert(!ndev[0].stopped && ndev[1].stopped==!!stopped && ifp[1].netif_stop==stopped);
  assert(msgbuf.flowring_work.queued && msgbuf.txflow_work.queued);
  brcmf_msgbuf_flowring_worker(&msgbuf.flowring_work);
  brcmf_msgbuf_txflow_worker(&msgbuf.txflow_work);
  assert(!msgbuf.pending && creates==1 && txflows==2 && !msgbuf.flow_map[0]);cases++;
 }
 /* An LPAS resume restores firmware policy and still leaves the suspended
  * state, so a country hint deferred across the sleep is applied. */
 for(int fail=0;fail<2;fail++) {
  reset();lpas_restores=wake_reports=0;static struct brcmf_cfg80211_vif lv;ifp[0].vif=&lv;assert(!brcmf_pcie_pm_enter_D3(&device));
  cfg.suspended=cfg.wowl.active=cfg.wowl.lpas=true;hint("GB");assert(!country_gets && cfg.country_pending);
  assert(!brcmf_pcie_pm_leave_D3(&device));failure=fail?4:0;
  assert(brcmf_cfg80211_resume(&wiphy)==(fail?-EIO:0));
  assert(lpas_restores==1 && wake_reports==1 && !cfg.suspended && !cfg.wowl.active);
  assert(!cfg.country_pending && country_gets==1 && !memcmp(applied,"GB",2));cases++;
 }
 /* WoWLAN in s2idle keeps the firmware awake: no D3 inform, the function
  * stays in D0 with its MSI wake-armed, and the resume is a hot one. */
 for(int fail=0;fail<2;fail++) {
  reset();devinfo.wowl_irq=devinfo.wowl_enabled=true;wake_error=fail?-EINVAL:0;
  int ret=brcmf_pcie_pm_enter_D3(&device);
  assert(!d3_informs && devinfo.state==BRCMFMAC_PCIE_STATE_UP);
  if(fail) {
   assert(ret==-EINVAL && !devinfo.wowl_sleeping && !devinfo.irq_wake_enabled);
   assert(bus.state==BRCMF_BUS_UP && !msgbuf.tx_suspended && devinfo.timer);
   assert(devinfo.irq_ready && devinfo.unmasked);cases++;continue;
  }
  assert(!ret && devinfo.wowl_sleeping && devinfo.irq_wake_enabled && pdev.state_saved);
  assert(bus.state==BRCMF_BUS_DOWN && msgbuf.tx_suspended && !devinfo.timer && ndev[0].stopped);
  /* No ring servicing across the sleep, but the wake interrupt stays unmasked. */
  assert(!devinfo.irq_ready && devinfo.unmasked);
  assert(!brcmf_pcie_pm_leave_D3(&device));
  assert(!devinfo.wowl_sleeping && !devinfo.irq_wake_enabled && !pdev.state_saved && devinfo.irq_ready);
  assert(devinfo.unmasked && !irq_depth && kicks==1);
  assert(bus.state==BRCMF_BUS_UP && !msgbuf.tx_suspended && devinfo.timer && !ndev[0].stopped);
  assert(!d0_informs && !removes && !probes);cases++;
 }
 /* A wake before suspend_device_irqs() must still abort suspend. */
 reset();devinfo.wowl_irq=devinfo.wowl_enabled=true;
 assert(!brcmf_pcie_pm_enter_D3(&device));
 assert(brcmf_pcie_quick_check_isr(0,&devinfo)==IRQ_WAKE_THREAD);
 assert(brcmf_pcie_isr_thread(0,&devinfo)==IRQ_HANDLED);
 assert(hard_wakes==1 && !devinfo.unmasked && !devinfo.irq_ready);
 assert(!brcmf_pcie_pm_leave_D3(&device));
 assert(!irq_depth && !wake_refs && devinfo.unmasked && devinfo.irq_ready);
 assert(!devinfo.d3_suspended && !devinfo.wowl_sleeping && kicks==1);cases++;
 /* A partial PCI save must not survive a failed wake-enabled suspend. */
 reset();devinfo.wowl_irq=devinfo.wowl_enabled=true;save_error=-ENOMEM;
 assert(brcmf_pcie_pm_enter_D3(&device)==-ENOMEM);
 assert(!pdev.state_saved && !devinfo.wowl_sleeping && !devinfo.irq_wake_enabled);
 assert(bus.state==BRCMF_BUS_UP && !msgbuf.tx_suspended && devinfo.timer);
 assert(devinfo.irq_ready && devinfo.unmasked && !ndev[0].stopped);cases++;
 /* Apple firmware in s2idle without WoWLAN stays in D0: no D3 inform, the
  * PCI state is saved so PCI PM keeps the power state, TX is fenced as for
  * D3, and the resume neither informs D0 nor reprobes. */
 for(int fail=0;fail<2;fail++) {
  reset();devinfo.fwseed=true;save_error=fail?-EINVAL:0;
  int ret=brcmf_pcie_pm_enter_D3(&device);
  assert(!d3_informs && devinfo.state==BRCMFMAC_PCIE_STATE_UP && !devinfo.wowl_sleeping);
  if(fail) {
   assert(ret==-EINVAL && !devinfo.s2idle_d0 && !pdev.state_saved);
   assert(bus.state==BRCMF_BUS_UP && !msgbuf.tx_suspended && devinfo.timer);
   assert(devinfo.irq_ready && devinfo.unmasked);cases++;continue;
  }
  assert(!ret && devinfo.s2idle_d0 && pdev.state_saved && !devinfo.irq_wake_enabled);
  assert(bus.state==BRCMF_BUS_DOWN && msgbuf.tx_suspended && !devinfo.timer && ndev[0].stopped);
  /* No ring servicing and the dongle masked across the sleep. */
  assert(!devinfo.irq_ready && !devinfo.unmasked);
  assert(!brcmf_pcie_pm_leave_D3(&device));
  assert(!devinfo.s2idle_d0 && !pdev.state_saved && devinfo.irq_ready);
  assert(devinfo.unmasked && !irq_depth && kicks==1);
  assert(bus.state==BRCMF_BUS_UP && !msgbuf.tx_suspended && devinfo.timer && !ndev[0].stopped);
  assert(msgbuf.flowring_work.queued && msgbuf.txflow_work.queued);
  assert(!d0_informs && !removes && !probes);cases++;
 }
 /* WoWLAN over an in-band MSI only wakes from s2idle: a deeper target
  * refuses WoWLAN like the other refusals (scan state cleared, return 1,
  * nothing configured) so cfg80211 leaves every interface and suspends
  * again without it; s2idle, and a bus with a real wake line, keep it. */
 for(int relay=0;relay<2;relay++)for(int only=0;only<2;only++)for(int deep=0;deep<2;deep++) {
  static struct cfg80211_wowlan magic={.magic_pkt=true};
  reset();vif_up=true;wowl_offs=wowl_configs=0;cancels=0;bus.wowl_s2idle_only=only;feats=BIT(BRCMF_FEAT_WOWL);
  bus.wowl_deep_relay=relay;
  cfg.scan_status=BIT(BRCMF_SCAN_STATUS_BUSY);
  pm_suspend_target_state=deep?PM_SUSPEND_ON:PM_SUSPEND_TO_IDLE;
  int ret=brcmf_cfg80211_suspend(&wiphy,&magic);
  assert(!cfg.scan_status);
  if(only&&deep&&!relay) {
   assert(ret==1 && !cfg.suspended && !wowl_offs && !wowl_configs);
   assert(!brcmf_cfg80211_suspend(&wiphy,NULL) && cfg.suspended && wowl_offs==1 && !wowl_configs);
  } else assert(!ret && cfg.suspended && !wowl_offs && wowl_configs==1);
  cases++;
 }
 /* Outside s2idle (hibernation) Apple firmware still gets the D3 handshake. */
 reset();devinfo.fwseed=true;pm_suspend_target_state=PM_SUSPEND_ON;
 assert(!brcmf_pcie_pm_enter_D3(&device) && d3_informs==1 && !devinfo.s2idle_d0);
 assert(devinfo.state==BRCMFMAC_PCIE_STATE_DOWN && !pdev.state_saved);cases++;
 reset();ack=false;assert(brcmf_pcie_pm_enter_D3(&device)==-EIO);
 assert(bus.state==BRCMF_BUS_UP && !msgbuf.tx_suspended && devinfo.timer && !ndev[0].stopped);cases++;
 for(int cold=0;cold<2;cold++)for(int fail=0;fail<2;fail++) {
  reset();assert(!brcmf_pcie_pm_enter_D3(&device));retain=!cold;d0_error=cold?0:-EIO;
  probe_error=fail?-EIO:0;assert(brcmf_pcie_pm_leave_D3(&device)==probe_error);
  assert(removes==1 && probes==1 && ndev[0].stopped && msgbuf.tx_suspended);cases++;
 }
 /* A suspend without WoWLAN takes every ready interface down, and waits for the
  * firmware's link down only where a DISASSOC went out. */
 {
  static struct brcmf_cfg80211_vif conn,idle,off;
  reset();link_downs=link_waits=0;
  conn.sme_state=BIT(BRCMF_VIF_STATUS_READY)|BIT(BRCMF_VIF_STATUS_CONNECTED);
  idle.sme_state=BIT(BRCMF_VIF_STATUS_READY);off.sme_state=0;
  cfg.vif_list.first=&conn;conn.next=&idle;idle.next=&off;
  assert(!brcmf_cfg80211_suspend(&wiphy,NULL) && cfg.suspended);
  assert(link_downs==2 && link_waits==1 && conn.link_down.done && !off.link_down.done);cases++;
 }
 /* BCM4378 (Apple M1) suppresses ASPM L1 from prepare() through complete()
  * on s2idle and while unassociated, restoring full runtime ASPM once
  * associated and awake, while leaving other chips and non-s2idle sleeps untouched. */
 for(int fail=0;fail<2;fail++) {
  reset();devinfo.fwseed=true;pdev.device=BRCM_PCIE_4378_DEVICE_ID;
  aspm_disable_error=fail?-EIO:0;
  int ret=brcmf_pcie_pm_prepare(&device);
  if(fail) {
   assert(ret==-EIO && !devinfo.l1_hold_mask && !aspm_suppressed_mask);
   brcmf_pcie_pm_complete(&device);
   assert(!aspm_restores);cases++;continue;
  }
  assert(!ret && devinfo.l1_hold_mask==BRCMF_PCIE_L1_HOLD_S2IDLE && aspm_disables==1);
  assert(aspm_suppressed_mask==PCIE_LINK_STATE_L1);
  brcmf_pcie_pm_complete(&device);
  assert(!devinfo.l1_hold_mask && aspm_restores==1 && !aspm_suppressed_mask);
  brcmf_pcie_pm_complete(&device);
  assert(aspm_restores==1);cases++;
 }
 for(int mode=0;mode<3;mode++) {
  reset();
  devinfo.fwseed=(mode!=0);
  pdev.device=(mode==1)?0x4433:BRCM_PCIE_4378_DEVICE_ID;
  pm_suspend_target_state=(mode==2)?PM_SUSPEND_ON:PM_SUSPEND_TO_IDLE;
  assert(!brcmf_pcie_pm_prepare(&device));
  assert(!devinfo.l1_hold_mask && !aspm_disables && !aspm_suppressed_mask);
  brcmf_pcie_pm_complete(&device);
  assert(!aspm_restores);cases++;
 }
 /* Unassociated BCM4378 suppresses ASPM L1 and restores it on association;
  * overlapping s2idle holds keep L1 suppressed until both reasons clear. */
 {
  reset();devinfo.fwseed=true;pdev.device=BRCM_PCIE_4378_DEVICE_ID;
  brcmf_pcie_set_link_active(&device, false);
  assert(devinfo.l1_hold_work.queued && !devinfo.link_active);
  devinfo.l1_hold_work.queued=false;
  brcmf_pcie_l1_hold_work(&devinfo.l1_hold_work);
  assert(devinfo.l1_hold_mask==BRCMF_PCIE_L1_HOLD_UNASSOC && aspm_disables==1 && aspm_suppressed_mask==PCIE_LINK_STATE_L1);
  /* s2idle prepare while unassociated adds S2IDLE without double-disabling. */
  assert(!brcmf_pcie_pm_prepare(&device));
  assert(devinfo.l1_hold_mask==BRCMF_PCIE_L1_HOLD_ALL && aspm_disables==1);
  /* s2idle complete drops S2IDLE but keeps L1 suppressed while still unassociated. */
  brcmf_pcie_pm_complete(&device);
  assert(devinfo.l1_hold_mask==BRCMF_PCIE_L1_HOLD_UNASSOC && !aspm_restores && aspm_suppressed_mask==PCIE_LINK_STATE_L1);
  /* Associating clears UNASSOC and restores L1. */
  brcmf_pcie_set_link_active(&device, true);
  assert(devinfo.l1_hold_work.queued && devinfo.link_active);
  devinfo.l1_hold_work.queued=false;
  brcmf_pcie_l1_hold_work(&devinfo.l1_hold_work);
  assert(!devinfo.l1_hold_mask && aspm_restores==1 && !aspm_suppressed_mask);
  cases++;
 }
 /* Non-BCM4378 and non-fwseed chips ignore link-active L1 holds. */
 for(int mode=0;mode<2;mode++) {
  reset();
  devinfo.fwseed=(mode!=0);
  pdev.device=(mode==1)?0x4433:BRCM_PCIE_4378_DEVICE_ID;
  brcmf_pcie_set_link_active(&device, false);
  assert(!devinfo.l1_hold_work.queued && !devinfo.l1_hold_mask && !aspm_disables);
  cases++;
 }
 /* Queuing l1_hold_work during suspend (e.g. non-WoWLAN disassociation after
  * freezable workqueues are frozen) must not wait on a frozen workqueue, and
  * enter_D3 must synchronously apply the UNASSOC hold before pci_save_state(). */
 {
  reset();devinfo.fwseed=true;pdev.device=BRCM_PCIE_4378_DEVICE_ID;
  devinfo.link_active=true;
  wq_frozen=true;
  brcmf_pcie_set_link_active(&device, false);
  assert(devinfo.l1_hold_work.queued && !devinfo.l1_hold_work.on_freezable_wq);
  assert(!brcmf_pcie_pm_enter_D3(&device) && devinfo.s2idle_d0);
  assert(!devinfo.l1_hold_work.queued && l1_hold_cancels==1);
  assert(devinfo.l1_hold_mask==BRCMF_PCIE_L1_HOLD_UNASSOC);
  assert(aspm_at_pci_save==PCIE_LINK_STATE_L1 && aspm_suppressed_mask==PCIE_LINK_STATE_L1);
  assert(!brcmf_pcie_pm_leave_D3(&device));
  assert(devinfo.l1_hold_mask==BRCMF_PCIE_L1_HOLD_UNASSOC && aspm_suppressed_mask==PCIE_LINK_STATE_L1);
  wq_frozen=false;
  cases++;
 }
 /* D3 suspend sets d3_suspended, drains in-flight IRQs, masks the dongle,
  * and short-circuits quick_check_isr without touching BAR0; hot resume
  * clears d3_suspended before re-enabling interrupts. */
 reset();
 assert(!brcmf_pcie_pm_enter_D3(&device));
 assert(devinfo.d3_suspended && sync_irqs==1 && !devinfo.irq_ready && !devinfo.unmasked);
 assert(brcmf_pcie_quick_check_isr(0,&devinfo)==IRQ_NONE && bar_reads==0);
 assert(!brcmf_pcie_pm_leave_D3(&device));
 assert(!devinfo.d3_suspended && devinfo.irq_ready && devinfo.unmasked && bar_reads==1);
 assert(brcmf_pcie_quick_check_isr(0,&devinfo)==IRQ_WAKE_THREAD && bar_reads==2);cases++;
 /* An absent PCIe endpoint on D3 resume returns -ENODEV without touching
  * BAR0, notifies radio sleep with -ENODEV, and keeps d3_suspended set so
  * spurious MSIs do not read BAR0. */
 reset();
 assert(!brcmf_pcie_pm_enter_D3(&device));
 device_present=false;
 assert(brcmf_pcie_pm_leave_D3(&device)==-ENODEV);
 assert(bar_reads==0 && devinfo.state==BRCMFMAC_PCIE_STATE_DOWN);
 assert(devinfo.d3_suspended && resumed_calls==1 && last_resumed_err==-ENODEV);
 assert(!removes && !probes);
 assert(brcmf_pcie_quick_check_isr(0,&devinfo)==IRQ_NONE && bar_reads==0);cases++;
 /* An owned-sleep -EUCLEAN early return (no reprobe) keeps d3_suspended set
  * so subsequent MSIs do not read BAR0. */
 reset();
 assert(!brcmf_pcie_pm_enter_D3(&device));
 sleep_owned=true;retain=0;
 assert(brcmf_pcie_pm_leave_D3(&device)==-EUCLEAN);
 assert(devinfo.d3_suspended && resumed_calls==1 && last_resumed_err==-EUCLEAN);
 assert(!removes && !probes && bar_reads==1);
 assert(brcmf_pcie_quick_check_isr(0,&devinfo)==IRQ_NONE && bar_reads==1);cases++;
 /* Before the driver's resume, a replayed WoWLAN MSI or a spurious
  * shared IRQ on plain D0 must leave the missing endpoint alone. */
 for(int wowl=0;wowl<2;wowl++) {
  reset();devinfo.fwseed=true;devinfo.have_msi=wowl;
  devinfo.wowl_irq=devinfo.wowl_enabled=wowl;
  assert(!brcmf_pcie_pm_enter_D3(&device));
  assert(!brcmf_pcie_pm_suspend_noirq(&device));
  unsigned writes=bar_writes;
  device_present=false;
  assert(brcmf_pcie_quick_check_isr(0,&devinfo)==IRQ_NONE);
  assert(brcmf_pcie_isr_thread(0,&devinfo)==IRQ_NONE);
  assert(!bar_reads && bar_writes==writes && !hard_wakes && !irq_depth);
  assert(wake_refs==wowl && !devinfo.in_irq);
  assert(brcmf_pcie_pm_leave_D3(&device)==-ENODEV);
  assert(!wake_refs && !irq_depth && devinfo.d3_suspended);
  assert(!bar_reads && bar_writes==writes && !kicks);cases++;
 }
 /* A lost WoWLAN endpoint must not be unmasked or kicked on resume. */
 reset();devinfo.wowl_irq=devinfo.wowl_enabled=true;
 assert(!brcmf_pcie_pm_enter_D3(&device) && devinfo.irq_wake_enabled);
 assert(!brcmf_pcie_pm_suspend_noirq(&device));
 device_present=false;
 assert(brcmf_pcie_pm_leave_D3(&device)==-ENODEV);
 assert(!devinfo.wowl_sleeping && !devinfo.irq_wake_enabled && !irq_depth);
 assert(devinfo.state==BRCMFMAC_PCIE_STATE_DOWN && devinfo.d3_suspended);
 assert(!kicks && !devinfo.irq_ready && !devinfo.timer && !removes && !probes);
 assert(bus.state==BRCMF_BUS_DOWN && msgbuf.tx_suspended && ndev[0].stopped);
 assert(resumed_calls==1 && last_resumed_err==-ENODEV);
 assert(brcmf_pcie_quick_check_isr(0,&devinfo)==IRQ_NONE && !bar_reads);cases++;
 /* An absent PCIe endpoint on s2idle_d0 resume returns -ENODEV without
  * touching BAR0, notifies radio sleep with -ENODEV, and keeps d3_suspended
  * so spurious MSIs do not read BAR0. */
 reset();devinfo.fwseed=true;
 assert(!brcmf_pcie_pm_enter_D3(&device) && devinfo.s2idle_d0);
 assert(!brcmf_pcie_pm_suspend_noirq(&device));
 device_present=false;
 assert(brcmf_pcie_pm_leave_D3(&device)==-ENODEV);
 assert(!devinfo.s2idle_d0 && bar_reads==0 && !irq_depth);
 assert(devinfo.state==BRCMFMAC_PCIE_STATE_DOWN && devinfo.d3_suspended);
 assert(resumed_calls==1 && last_resumed_err==-ENODEV);
 assert(!removes && !probes && !devinfo.irq_ready && !kicks);
 assert(brcmf_pcie_quick_check_isr(0,&devinfo)==IRQ_NONE && bar_reads==0);cases++;
 /* An intact WoWLAN resume still permits the next ordinary D0 sleep. */
 reset();devinfo.fwseed=true;devinfo.wowl_irq=true;
 for(int wowl=1;wowl>=0;wowl--) {
  devinfo.wowl_enabled=wowl;
  assert(!brcmf_pcie_pm_prepare(&device));
  assert(!brcmf_pcie_pm_enter_D3(&device));
  assert(!brcmf_pcie_pm_suspend_noirq(&device));
  assert(brcmf_pcie_quick_check_isr(0,&devinfo)==IRQ_NONE);
  assert(!brcmf_pcie_pm_leave_D3(&device));
  assert(!irq_depth && !wake_refs && !hard_wakes);
  brcmf_pcie_pm_complete(&device);
  assert(!devinfo.sleep_reset_blocked && !devinfo.d3_suspended);
  assert(devinfo.state==BRCMFMAC_PCIE_STATE_UP && devinfo.irq_ready);
  assert(bus.state==BRCMF_BUS_UP && !msgbuf.tx_suspended && !ndev[0].stopped);
 }
 assert(reset_allows==2 && kicks==2);
 assert(brcmf_pcie_quick_check_isr(0,&devinfo)==IRQ_WAKE_THREAD);cases++;
 /* Losing a D0 endpoint leaves the same binding in place. Clear WoWLAN
  * as wiphy resume does, then run another sleep cycle with or without the
  * link back: system suspend must succeed, cfg80211 must refuse WoWLAN
  * without issuing firmware commands, and the dead binding must never touch
  * BARs, validate stale rings, restart TX, or drop the reset block. */
 for(int present=0;present<2;present++)for(int wowl=1;wowl>=0;wowl--) {
  static struct cfg80211_wowlan magic={.magic_pkt=true};
  reset();devinfo.fwseed=true;pdev.device=BRCM_PCIE_4378_DEVICE_ID;
  devinfo.wowl_irq=true;devinfo.wowl_deep_hot=true;devinfo.wowl_enabled=wowl;
  assert(!brcmf_pcie_pm_prepare(&device));
  assert(!brcmf_pcie_pm_enter_D3(&device));
  assert(!brcmf_pcie_pm_suspend_noirq(&device));
  device_present=false;
  assert(brcmf_pcie_pm_leave_D3(&device)==-ENODEV);
  assert(devinfo.resume_failed);
  devinfo.wowl_enabled=false;
  devinfo.reset_wanted=true;
  unsigned writes=bar_writes;
  unsigned disables=aspm_disables;
  brcmf_pcie_pm_complete(&device);
  device_present=present;retain=1;relayed=true;pm_suspend_target_state=PM_SUSPEND_ON;
  bus.wowl_deep_relay=true;wowl_offs=wowl_configs=0;feats=BIT(BRCMF_FEAT_WOWL);
  assert(!brcmf_pcie_pm_prepare(&device));
  assert(!bus.wowl_deep_relay && aspm_disables==disables);
  assert(brcmf_cfg80211_suspend(&wiphy,&magic)==1 && !cfg.suspended && wowl_offs==1 && !wowl_configs);
  assert(!brcmf_cfg80211_suspend(&wiphy,NULL) && cfg.suspended && wowl_offs==2 && !wowl_configs);
  assert(!brcmf_pcie_pm_enter_D3(&device));
  assert(!brcmf_pcie_pm_suspend_noirq(&device));
  assert(!brcmf_pcie_pm_leave_D3(&device));
  brcmf_pcie_pm_complete(&device);
  assert(bus.state==BRCMF_BUS_DOWN && msgbuf.tx_suspended && ndev[0].stopped);
  assert(!ndev[0].wakes && !devinfo.timer && !kicks);
  assert(ndev[1].stopped && !ndev[1].wakes && !d0_informs && !d3_informs);
  assert(devinfo.state==BRCMFMAC_PCIE_STATE_DOWN && devinfo.d3_suspended && devinfo.resume_failed);
  assert(!devinfo.irq_ready && !devinfo.irq_wake_enabled && !irq_depth);
  assert(brcmf_pcie_quick_check_isr(0,&devinfo)==IRQ_NONE);
  assert(!bar_reads && bar_writes==writes && !removes && !probes);
  assert(devinfo.sleep_reset_blocked && !reset_allows && !reset_requests);
  /* Managed radio-retention still rejects a dead endpoint on enter/leave. */
  sleep_owned=true;resumed_calls=0;last_resumed_err=0;
  assert(brcmf_pcie_pm_enter_D3(&device)==-ENODEV);
  assert(brcmf_pcie_pm_leave_D3(&device)==-ENODEV && resumed_calls==1 && last_resumed_err==-ENODEV);
  assert(!bar_reads && bar_writes==writes);cases++;
 }
 /* If the radio rail was cut during s2idle (intmask reads 0 or 0xffffffff
  * after pci_restore_state), s2idle_d0 resume falls through to cold reprobe
  * instead of attempting hot wowl_wake; owned-sleep returns -EUCLEAN with
  * d3_suspended armed. */
 for(int allones=0;allones<2;allones++)for(int fail=0;fail<2;fail++) {
  reset();devinfo.fwseed=true;
  assert(!brcmf_pcie_pm_enter_D3(&device) && devinfo.s2idle_d0);
  retain=allones?0xffffffffU:0;probe_error=fail?-EIO:0;
  assert(brcmf_pcie_pm_leave_D3(&device)==probe_error);
  assert(!devinfo.s2idle_d0 && !pdev.state_saved && !irq_depth && bar_reads==1);
  assert(devinfo.state==BRCMFMAC_PCIE_STATE_DOWN && devinfo.d3_suspended);
  assert(removes==1 && probes==1 && !devinfo.irq_ready && !kicks);
  assert(ndev[0].stopped && msgbuf.tx_suspended);cases++;
 }
 reset();devinfo.fwseed=true;
 assert(!brcmf_pcie_pm_enter_D3(&device) && devinfo.s2idle_d0);
 sleep_owned=true;retain=0;
 assert(brcmf_pcie_pm_leave_D3(&device)==-EUCLEAN);
 assert(!devinfo.s2idle_d0 && devinfo.d3_suspended && bar_reads==1);
 assert(resumed_calls==1 && last_resumed_err==-EUCLEAN && !removes && !probes);
 assert(brcmf_pcie_quick_check_isr(0,&devinfo)==IRQ_NONE && bar_reads==1);cases++;
 /* WoWLAN in a firmware sleep the platform relays the wake for: prepare() decides it
  * from the DT wake source, the DT hot-resume property, device_may_wakeup() and the
  * platform; complete() forgets it. */
 for(int relay=0;relay<2;relay++)for(int deep=0;deep<2;deep++)for(int irq=0;irq<2;irq++)
 for(int hot=0;hot<2;hot++) {
  reset();relayed=relay;devinfo.wowl_irq=irq;devinfo.wowl_deep_hot=hot;
  pm_suspend_target_state=deep?PM_SUSPEND_ON:PM_SUSPEND_TO_IDLE;
  assert(!brcmf_pcie_pm_prepare(&device));
  assert(bus.wowl_deep_relay==(relay&&deep&&irq&&hot));
  brcmf_pcie_pm_complete(&device);assert(!bus.wowl_deep_relay && !devinfo.wowl_deep);cases++;
 }
 /* Not relayed: an armed MSI wake still refuses a deeper sleep. */
 reset();devinfo.wowl_irq=devinfo.wowl_enabled=true;pm_suspend_target_state=PM_SUSPEND_ON;
 assert(brcmf_pcie_pm_enter_D3(&device)==-EOPNOTSUPP && !d3_informs);cases++;
 /* Relayed: the D3 handshake (no MSI wake arming); back hot when the firmware kept its
  * interrupt mask, reprobed when it didn't, whatever the RAM word reads; reported once. */
 for(int kept=0;kept<2;kept++) {
  reset();devinfo.wowl_irq=devinfo.wowl_enabled=true;pm_suspend_target_state=PM_SUSPEND_ON;
  bus.wowl_deep_relay=true;
  assert(!brcmf_pcie_pm_enter_D3(&device));
  assert(d3_informs==1 && devinfo.wowl_deep && !devinfo.wowl_sleeping && !devinfo.irq_wake_enabled);
  assert(devinfo.state==BRCMFMAC_PCIE_STATE_DOWN && !pdev.state_saved);
  retain=kept;tcm_shared=0x800;
  assert(!brcmf_pcie_pm_leave_D3(&device));
  assert(!devinfo.wowl_deep);
  if(kept) assert(d0_informs==1 && !removes && !probes && devinfo.irq_ready && devinfo.ready &&
                  bus.state==BRCMF_BUS_UP && !devinfo.d3_suspended);
  else assert(!d0_informs && removes==1 && probes==1);
  cases++;
 }
 /* An ordinary deep sleep never trusts the RAM word: a cleared mask is a reprobe. */
 reset();pm_suspend_target_state=PM_SUSPEND_ON;assert(!brcmf_pcie_pm_enter_D3(&device));
 retain=0;tcm_shared=0x800;assert(!brcmf_pcie_pm_leave_D3(&device) && removes==1 && probes==1);cases++;
 /* Two consecutive firmware suspends with device_may_wakeup() preserved across
  * resume (matching apple_pcie_suspend()/resume() restoring PME wake policy):
  * the second suspend must still see wowl_deep_relay and configure WoWLAN. */
 {
  static struct cfg80211_wowlan magic={.magic_pkt=true};
  reset();vif_up=true;devinfo.wowl_irq=true;devinfo.wowl_deep_hot=true;wakeup_enabled=true;relayed=true;
  bus.wowl_s2idle_only=true;feats=BIT(BRCMF_FEAT_WOWL);
  pm_suspend_target_state=PM_SUSPEND_ON;
  for(int cycle=0;cycle<2;cycle++) {
   wowl_configs=0;cancels=0;
   assert(!brcmf_pcie_pm_prepare(&device) && bus.wowl_deep_relay);
   assert(!brcmf_cfg80211_suspend(&wiphy,&magic) && cfg.suspended && wowl_configs==1);
   devinfo.wowl_enabled=true;
   assert(!brcmf_pcie_pm_enter_D3(&device) && devinfo.wowl_deep);
   assert(wakeup_enabled);
   assert(!brcmf_pcie_pm_leave_D3(&device));
   brcmf_pcie_pm_complete(&device);
   assert(!brcmf_cfg80211_resume(&wiphy) && !cfg.suspended);
   devinfo.wowl_enabled=false;
  }
  assert(wakeup_enabled);
  cases++;
 }
 /* Non-WoWLAN s2idle on an AP-mode primary interface brings the radio back up on resume. */
 {
  struct brcmf_cfg80211_vif vif = {
   .sme_state = BIT(BRCMF_VIF_STATUS_READY),
   .wdev.iftype = NL80211_IFTYPE_AP,
  };
  reset();
  ifp[0].vif = &vif;
  cfg.vif_list.first = &vif;
  configured_pm = 2;
  pm_suspend_target_state = PM_SUSPEND_TO_IDLE;
  assert(!brcmf_cfg80211_suspend(&wiphy, NULL) && cfg.suspended &&
         suspend_downs == 1 && cfg.radio_downed);
  assert(!brcmf_cfg80211_resume(&wiphy) && !cfg.suspended && !cfg.radio_downed &&
         radio_up_get_pm == 1 && radio_up_calls == 1 && radio_up_set_pm == 1);
  cases++;
 }
 /* Failed GET_PM on non-WoWLAN AP resume still brings radio UP and clears radio_downed. */
 {
  struct brcmf_cfg80211_vif vif = {
   .sme_state = BIT(BRCMF_VIF_STATUS_READY),
   .wdev.iftype = NL80211_IFTYPE_AP,
  };
  reset();
  ifp[0].vif = &vif;
  cfg.vif_list.first = &vif;
  pm_suspend_target_state = PM_SUSPEND_TO_IDLE;
  assert(!brcmf_cfg80211_suspend(&wiphy, NULL) && cfg.suspended &&
         suspend_downs == 1 && cfg.radio_downed);
  radio_fail_get_pm = true;
  assert(brcmf_cfg80211_resume(&wiphy) == -EIO && !cfg.suspended && !cfg.radio_downed &&
         radio_up_get_pm == 1 && radio_up_calls == 1 && radio_up_set_pm == 0);
  cases++;
 }
 /* Failed UP on non-WoWLAN AP resume keeps radio_downed set and skips SET_PM. */
 {
  struct brcmf_cfg80211_vif vif = {
   .sme_state = BIT(BRCMF_VIF_STATUS_READY),
   .wdev.iftype = NL80211_IFTYPE_AP,
  };
  reset();
  ifp[0].vif = &vif;
  cfg.vif_list.first = &vif;
  pm_suspend_target_state = PM_SUSPEND_TO_IDLE;
  assert(!brcmf_cfg80211_suspend(&wiphy, NULL) && cfg.suspended &&
         suspend_downs == 1 && cfg.radio_downed);
  radio_fail_up = true;
  assert(brcmf_cfg80211_resume(&wiphy) == -EIO && !cfg.suspended && cfg.radio_downed &&
         radio_up_get_pm == 1 && radio_up_calls == 1 && radio_up_set_pm == 0);
  cases++;
 }
 /* Failed GET_PM on ready-station resume after suspend DOWN still brings radio UP. */
 {
  struct brcmf_cfg80211_vif vif = {
   .sme_state = BIT(BRCMF_VIF_STATUS_READY),
   .wdev.iftype = NL80211_IFTYPE_STATION,
  };
  reset();
  ifp[0].vif = &vif;
  cfg.vif_list.first = &vif;
  pm_suspend_target_state = PM_SUSPEND_TO_IDLE;
  assert(!brcmf_cfg80211_suspend(&wiphy, NULL) && cfg.suspended &&
         suspend_downs == 1 && cfg.radio_downed);
  radio_fail_get_pm = true;
  assert(brcmf_cfg80211_resume(&wiphy) == -EIO && !cfg.suspended && !cfg.radio_downed &&
         radio_up_get_pm == 1 && radio_up_calls == 1 && radio_up_set_pm == 0);
  cases++;
 }
 printf("%u regulatory, TX queue, worker retention and PCIe PM controls passed\n",cases);
 return 0;
}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path)
    parser.add_argument('--mutation', choices=['country-gate', 'queue-reasons', 'worker-gate',
                                              'resume-order', 'tx-drain', 'lpas-resume',
                                              's2idle-d3', 'wowl-s2idle-only', 'restore-pm',
                                              'resume-join', 'down-error-fence',
                                              'd0-quiesce', 'd0-restore-irq', 'd0-kick',
                                              's2idle-l1-prepare', 's2idle-l1-complete',
                                              'unassoc-l1-hold', 'unassoc-l1-release',
                                              'unassoc-l1-suspend-freeze', 'unassoc-l1-d3-sync',
                                              'lost-link-prepare', 'lost-link-enter',
                                              'lost-link-leave', 'lost-link-reset',
                                              'bus-down-suspend',
                                              'd0-early-wowl', 'd0-early-plain',
                                              'd3-absent-bar0', 'd3-isr-guard', 'd3-euclean-clear',
                                              's2idle-d0-absent-bar0', 's2idle-d0-cold-reprobe',
                                              's2idle-d0-allones-reprobe', 'wowl-deep-relay',
                                              'wowl-deep-msi', 'wowl-deep-report', 'wowl-deep-arm'])
    args = parser.parse_args()
    sources = {name: (DRIVER / (name + '.c')).read_text()
               for name in ('cfg80211', 'core', 'pcie', 'msgbuf')}
    ops = re.search(r'static const struct dev_pm_ops brcmf_pciedrvr_pm = \{(.*?)\};',
                    sources['pcie'], re.S)[1]
    assert re.search(r'\.suspend_noirq\s*=\s*brcmf_pcie_pm_suspend_noirq,', ops)
    reasons = (DRIVER / 'core.h').read_text()
    reasons = re.search(r'enum brcmf_netif_stop_reason \{.*?\};', reasons, re.S)[0]
    groups = {
        'cfg80211': ['brcmf_setup_wiphybands', 'brcmf_cfg80211_update_country',
                     'brcmf_cfg80211_reg_notifier', 'brcmf_cfg80211_suspend',
                     'brcmf_cfg80211_resume'],
        'core': ['brcmf_txflowblock_if', 'brcmf_bus_change_state'],
        'msgbuf': ['brcmf_msgbuf_flowring_worker', 'brcmf_msgbuf_txflow_worker',
                   'brcmf_msgbuf_suspend', 'brcmf_msgbuf_resume'],
        'pcie': ['brcmf_pcie_intr_disable', 'brcmf_pcie_intr_unmask',
                 'brcmf_pcie_intr_enable', 'brcmf_pcie_intr_quiesce',
                 'brcmf_pcie_quick_check_isr', 'brcmf_pcie_isr_thread',
                 'brcmf_pcie_disable_irq_wake', 'brcmf_pcie_unblock_reset',
                 'brcmf_pcie_pm_suspend_noirq',
                 'brcmf_pcie_l1_hold_update', 'brcmf_pcie_l1_hold_sync',
                 'brcmf_pcie_l1_hold_work', 'brcmf_pcie_set_link_active',
                 'brcmf_pcie_reprobe', 'brcmf_pcie_wowl_wake', 'brcmf_pcie_wowl_sleep',
                 'brcmf_pcie_s2idle_sleep', 'brcmf_pcie_pm_prepare', 'brcmf_pcie_pm_complete',
                 'brcmf_pcie_wowl_deep_report', 'brcmf_pcie_pm_enter_D3', 'brcmf_pcie_pm_leave_D3'],
    }
    body = ''.join(function(sources[group], name)
                   for group, names in groups.items() for name in names)
    if args.mutation == 'country-gate':
        body = body.replace('!cfg->country_pending || cfg->suspended ||\n\t    drvr->bus_if->state != BRCMF_BUS_UP',
                            '!cfg->country_pending')
    elif args.mutation == 'queue-reasons':
        body = body.replace('if (!ifp->netif_stop)\n\t\t\tnetif_wake_queue',
                            'if (true)\n\t\t\tnetif_wake_queue')
    elif args.mutation == 'worker-gate':
        body = body.replace('if (READ_ONCE(msgbuf->tx_suspended))', 'if (false)')
    elif args.mutation == 'resume-order':
        body = body.replace('brcmf_pcie_intr_enable(devinfo);',
                            'brcmf_bus_change_state(bus, BRCMF_BUS_UP);\n\t\tbrcmf_pcie_intr_enable(devinfo);')
    elif args.mutation == 'lpas-resume':
        body = body.replace('err = brcmf_restore_lpas(cfg, ifp);\n\t\t\tgoto out;',
                            'return brcmf_restore_lpas(cfg, ifp);')
    elif args.mutation == 'restore-pm':
        body = body.replace('BRCMF_C_SET_PM, pm_mode)', 'BRCMF_C_SET_PM, 0)')
    elif args.mutation == 'resume-join':
        body = body.replace('\t\t\tifp->vif->join_reset = true;\n', '')
    elif args.mutation == 'down-error-fence':
        body = body.replace('\t\t\tif (!was_canceling)\n\t\t\t\tbrcmf_set_join_canceling(ifp->vif, false);\n', '')
    elif args.mutation == 's2idle-d3':
        body = body.replace('if (devinfo->fwseed && pm_suspend_target_state == PM_SUSPEND_TO_IDLE)',
                            'if (false)')
    elif args.mutation == 'wowl-s2idle-only':
        body = body.replace('if (wowl && cfg->pub->bus_if->wowl_s2idle_only &&\n\t    !cfg->pub->bus_if->wowl_deep_relay &&\n\t    pm_suspend_target_state != PM_SUSPEND_TO_IDLE)',
                            'if (false)')
    elif args.mutation == 'wowl-deep-relay':
        body = body.replace('\t    !cfg->pub->bus_if->wowl_deep_relay &&\n', '')
    elif args.mutation == 'wowl-deep-msi':
        body = body.replace('if (devinfo->wowl_irq && devinfo->wowl_enabled &&\n\t    pm_suspend_target_state == PM_SUSPEND_TO_IDLE)',
                            'if (devinfo->wowl_irq && devinfo->wowl_enabled)')
    elif args.mutation == 'wowl-deep-arm':
        body = body.replace('devinfo->wowl_irq && devinfo->wowl_deep_hot &&', 'devinfo->wowl_irq &&')
    elif args.mutation == 'wowl-deep-report':
        body = body.replace('\tdevinfo->wowl_deep = false;\n\tshared', '\tshared')
    elif args.mutation == 'd0-quiesce':
        body = body.replace('\t/* Nothing touches the rings until brcmf_pcie_wowl_wake() at resume. */\n'
                            '\tbrcmf_pcie_intr_quiesce(devinfo);\n', '')
    elif args.mutation == 'd0-restore-irq':
        body = body.replace('\t\tdisable_irq(devinfo->pdev->irq);\n', '')
        body = body.replace('\t\tenable_irq(devinfo->pdev->irq);\n', '')
    elif args.mutation == 'd0-kick':
        body = body.replace('irq_wake_thread(devinfo->pdev->irq, devinfo);', ';')
    elif args.mutation == 's2idle-l1-prepare':
        body = body.replace('return brcmf_pcie_l1_hold_update(devinfo, BRCMF_PCIE_L1_HOLD_S2IDLE,\n\t\t\t\t\t true);',
                            'return 0;')
    elif args.mutation == 's2idle-l1-complete':
        body = body.replace('brcmf_pcie_l1_hold_update(devinfo, BRCMF_PCIE_L1_HOLD_S2IDLE, false);', ';')
    elif args.mutation == 'unassoc-l1-hold':
        body = body.replace('schedule_work(&devinfo->l1_hold_work);', ';')
    elif args.mutation == 'unassoc-l1-release':
        body = body.replace('else if (old && !next)', 'else if (false)')
    elif args.mutation == 'unassoc-l1-suspend-freeze':
        body = body.replace('schedule_work(&devinfo->l1_hold_work);',
                            'queue_work(system_freezable_wq, &devinfo->l1_hold_work);')
        body = body.replace('\tcancel_work_sync(&devinfo->l1_hold_work);\n'
                            '\tbrcmf_pcie_l1_hold_sync(devinfo);\n',
                            '\tflush_work(&devinfo->l1_hold_work);\n')
    elif args.mutation == 'unassoc-l1-d3-sync':
        body = body.replace('\tcancel_work_sync(&devinfo->l1_hold_work);\n'
                            '\tbrcmf_pcie_l1_hold_sync(devinfo);\n', '')
    elif args.mutation == 'tx-drain':
        body = body.replace('netif_tx_disable(ifp->ndev);', '(void)ifp;')
    elif args.mutation == 'lost-link-prepare':
        body = body.replace(
            'if (READ_ONCE(devinfo->d3_suspended)) {\n'
            '\t\tbus->wowl_deep_relay = false;\n'
            '\t\treturn 0;\n'
            '\t}', '')
    elif args.mutation == 'lost-link-enter':
        body = body.replace(
            'if (READ_ONCE(devinfo->d3_suspended))\n'
            '\t\treturn apple_radio_sleep_owned(dev) ? -ENODEV : 0;', '')
    elif args.mutation == 'lost-link-leave':
        body = body.replace('if (devinfo->resume_failed) {', 'if (false) {')
    elif args.mutation == 'lost-link-reset':
        body = body.replace('if (READ_ONCE(devinfo->d3_suspended))\n\t\treturn;', '')
    elif args.mutation == 'bus-down-suspend':
        body = body.replace('if (cfg->pub->bus_if->state != BRCMF_BUS_UP) {', 'if (false) {')
    elif args.mutation in ('d0-early-wowl', 'd0-early-plain'):
        keep = 's2idle_d0' if args.mutation == 'd0-early-wowl' else 'wowl_sleeping'
        body = body.replace('if (devinfo->wowl_sleeping || devinfo->s2idle_d0)',
                            'if (devinfo->' + keep + ')', 1)
    elif args.mutation == 'd3-absent-bar0':
        body = body.replace(
            'if (!pci_device_is_present(devinfo->pdev)) {\n'
            '\t\tbrcmf_err(bus, "PCIe device absent on resume',
            'if (false) {\n'
            '\t\tbrcmf_err(bus, "PCIe device absent on resume')
    elif args.mutation == 'd3-isr-guard':
        body = body.replace('if (READ_ONCE(devinfo->d3_suspended))', 'if (false)', 1)
    elif args.mutation == 'd3-euclean-clear':
        body = body.replace('\t\tWRITE_ONCE(devinfo->d3_suspended, false);\n'
                            '\t\tbrcmf_pcie_intr_enable(devinfo);',
                            '\t\tbrcmf_pcie_intr_enable(devinfo);')
        body = body.replace('\t/* Check if device is still up',
                            '\tWRITE_ONCE(devinfo->d3_suspended, false);\n'
                            '\t/* Check if device is still up')
    elif args.mutation == 's2idle-d0-absent-bar0':
        body = body.replace(
            'if (!pci_device_is_present(devinfo->pdev)) {\n'
            '\t\t\tbrcmf_err(bus, "PCIe device absent on s2idle resume',
            'if (false) {\n'
            '\t\t\tbrcmf_err(bus, "PCIe device absent on s2idle resume')
    elif args.mutation == 's2idle-d0-cold-reprobe':
        body = body.replace('if (!intmask || intmask == 0xffffffff)', 'if (false)')
    elif args.mutation == 's2idle-d0-allones-reprobe':
        body = body.replace('if (!intmask || intmask == 0xffffffff)', 'if (!intmask)')
    code = PREFIX.replace('/* STOP_REASONS */', reasons) + CALLBACK_STUBS + body + MAIN

    def run(out):
        out.mkdir(parents=True, exist_ok=True)
        source = out / 'controls.c'
        source.write_text(code)
        exe = out / 'controls'
        subprocess.run(['clang', '-std=gnu11', '-O1', '-g', '-fsanitize=address,undefined',
                        '-fno-sanitize-recover=all', '-ftrivial-auto-var-init=pattern',
                        str(source), '-o', str(exe)], check=True)
        result = subprocess.run([str(exe)], capture_output=True, text=True)
        receipt = {'exit': result.returncode, 'stdout': result.stdout, 'stderr': result.stderr,
                   'limits': 'Observing host stubs; no firmware, kernel TX locking or hardware timing proof.'}
        (out / 'results.json').write_text(json.dumps(receipt, indent=2) + '\n')
        print(json.dumps(receipt))
        return result.returncode

    if args.out:
        raise SystemExit(run(args.out))
    with tempfile.TemporaryDirectory(prefix='brcmf-suspend-') as temp:
        raise SystemExit(run(Path(temp)))


if __name__ == '__main__':
    main()
