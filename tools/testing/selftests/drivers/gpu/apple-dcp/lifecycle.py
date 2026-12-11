# SPDX-License-Identifier: GPL-2.0-only
# Copyright 2026 Ryan Murray
"""Actual disconnect authority, DWC3 teardown and firmware resource admission."""
from pathlib import Path
import re
from common import block, apple_function, atc_set_mode_prototypes, internal_inline, atc_mux_without_pm, source_defines, ATC_POST_TUNABLE, tipd_pm_header, firmware_lineage, atc_restore_helpers, atc_cio_helpers, atc_cfg_helpers

def reconnect(root):
    source = (root / 'drivers/gpu/drm/apple/dcp.c').read_text()
    defines = '\n'.join(line for line in source.splitlines()
                        if line.startswith('#define DPTX_RECONNECT_'))
    production = '\n'.join(block(source, marker) for marker in (
        'static void dcp_queue_typec_reconnect_locked(',
        'static void dcp_typec_reconnect_work('))
    return r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <errno.h>
typedef uint32_t u32;
struct work_struct { int unused; };
struct delayed_work { struct work_struct work; bool pending; unsigned long delay; };
struct dcp_fabric_session { unsigned id; };
struct apple_dcp {
 int hpd_mutex; void *dev; bool crashed, external, typec_cable_connected;
 struct { bool external_processor; } hw;
 bool typec_follow_retiring, external_error, sessionless, tunnel, t8132;
 bool typec_reconnect_recovery;
 u32 typec_reconnect_generation, typec_reconnect_tries;
 struct dcp_fabric_session typec_reconnect_session;
 struct delayed_work typec_reconnect_wq;
};
struct lock_guard { int *lock; bool run; };
static struct lock_guard take_lock(int *lock)
{ assert(!*lock); *lock = 1; return (struct lock_guard){lock, true}; }
static void drop_lock(struct lock_guard *g) { assert(*g->lock); *g->lock = 0; }
#define scoped_guard(kind, lock) \
 for (struct lock_guard g __attribute__((cleanup(drop_lock))) = take_lock(lock); \
      g.run; g.run = false)
#define lockdep_assert_held(lock) assert(*(lock))
#define READ_ONCE(x) (x)
#define container_of(p, type, member) ((type *)((char *)(p) - offsetof(type, member)))
#define to_delayed_work(p) container_of(p, struct delayed_work, work)
#define delayed_work_pending(w) ((w)->pending)
#define msecs_to_jiffies(x) (x)
#define system_freezable_wq 0
#define dcp_typec_sessionless(d) ((d)->sessionless)
#define dcpext_scanout_terminal(d) false
#define dcp_is_t8132_ext(d) ((d)->t8132)
#define dcp_t8132_ext_hw(d) ((d)->t8132)
#define dcp_uses_t6020_tunnel_flow(d) ((d)->tunnel)
#define dev_warn(...) ((void)0)
static unsigned calls, errors, kicks, tiles;
static bool replace, stale;
static int connect_result;
#define dev_err(...) ((void)++errors)
#define dcp_announce_kick(d) ((void)++kicks)
static struct dcp_fabric_session dcp_session_locked(struct apple_dcp *d)
{ assert(d->hpd_mutex); return (struct dcp_fabric_session){1}; }
static bool dcp_session_valid_locked(struct apple_dcp *d,
                                    struct dcp_fabric_session s, bool cable)
{ assert(d->hpd_mutex && cable); return !stale && s.id == 1; }
static void mod_delayed_work(int queue, struct delayed_work *w, unsigned long delay)
{ (void)queue; w->pending = true; w->delay = delay; }
static void dcp_queue_typec_reconnect_locked(struct apple_dcp *, unsigned long);
static int dcp_dptx_connect(struct apple_dcp *d, unsigned port)
{
 assert(!d->hpd_mutex && port == 0); calls++;
 if (replace) {
  replace = false;
  scoped_guard(mutex, &d->hpd_mutex) { dcp_queue_typec_reconnect_locked(d, 0); }
 }
 return connect_result;
}
static int dcp_dptx_connect_raw(struct apple_dcp *d, unsigned port, void *unused,
                              struct dcp_fabric_session *s, bool cable, bool recovery,
                              bool *released_low)
{ assert(!released_low && !unused && s->id == 1 && cable && !recovery); return dcp_dptx_connect(d, port); }
static int dcp_dptx_connect_tile(struct apple_dcp *d)
{ assert(!d->hpd_mutex); tiles++; return 0; }
''' + defines + '\n' + production + r'''
static void request(struct apple_dcp *d)
{
 scoped_guard(mutex, &d->hpd_mutex) { dcp_queue_typec_reconnect_locked(d, 0); }
}
static void run(struct apple_dcp *d)
{
 assert(d->typec_reconnect_wq.pending);
 d->typec_reconnect_wq.pending = false;
 dcp_typec_reconnect_work(&d->typec_reconnect_wq.work);
 assert(!d->hpd_mutex);
}
int main(void)
{
 for (unsigned sessionless = 0; sessionless < 2; sessionless++) {
  for (unsigned flow = 0; flow < 3; flow++) {
   struct apple_dcp d = {.sessionless = sessionless, .tunnel = flow == 1,
                        .t8132 = flow == 2, .typec_cable_connected = true};
   unsigned limit = flow ? 1 : DPTX_RECONNECT_RETRIES;
   calls = errors = kicks = tiles = 0;
   connect_result = -ETIMEDOUT;
   request(&d);
   for (unsigned n = 1; n <= limit; n++) {
    run(&d);
    assert(d.typec_reconnect_tries == n);
    assert(d.typec_reconnect_wq.pending == (n < limit));
    if (n < limit) assert(d.typec_reconnect_wq.delay == DPTX_RECONNECT_DELAY);
   }
   assert(calls == limit && errors == 1);
   request(&d);
   assert(d.typec_reconnect_tries == 0);

   /* A dispatched old worker must not adopt a replacement already pending. */
   dcp_typec_reconnect_work(&d.typec_reconnect_wq.work);
   assert(calls == limit && d.typec_reconnect_tries == 0);
   assert(d.typec_reconnect_wq.pending && d.typec_reconnect_wq.delay == 0);

   /* Replace the request during connect without changing its fabric session. */
   replace = true;
   run(&d);
   assert(calls == limit + 1 && errors == 1 && d.typec_reconnect_tries == 0);
   assert(d.typec_reconnect_wq.pending && d.typec_reconnect_wq.delay == 0);
   for (unsigned n = 0; n < limit; n++) run(&d);
   assert(calls == 2 * limit + 1 && errors == 2);

   /* Success issues the same calls and leaves a newer request untouched. */
   request(&d);
   connect_result = 0;
   unsigned before = calls, before_tiles = tiles;
   run(&d);
   assert(calls == before + 1 && tiles == before_tiles + !sessionless);
   assert(!d.typec_reconnect_wq.pending && d.typec_reconnect_tries == 0);
   assert(errors == 2 && kicks == 0);
   request(&d);
   replace = true;
   run(&d);
   assert(d.typec_reconnect_wq.pending && d.typec_reconnect_wq.delay == 0);
   assert(d.typec_reconnect_tries == 0 && errors == 2);
   run(&d);
   assert(!d.typec_reconnect_wq.pending);

   if (!sessionless) {
    request(&d);
    stale = true;
    before = calls;
    run(&d);
    assert(calls == before && errors == 2);
    stale = false;
   }
   /* A crashed external processor skips Type-C DPTX connect without retrying. */
   d.crashed = true;
   d.hw.external_processor = true;
   request(&d);
   before = calls;
   run(&d);
   assert(calls == before && !d.typec_reconnect_wq.pending);
   d.crashed = false;
   d.hw.external_processor = false;
   printf("PASS: sessionless=%u flow=%u budget, overlap, pending, success\n",
          sessionless, flow);
  }
 }
 return 0;
}
'''


def disconnect(root):
    # Copyright 2026 Ryan Murray

    r = root

    def function(file, name):
        s = (r / file).read_text()
        m = re.search(r'^[\w* \t]+\b' + name + r'\([^;{}]*\)\s*\{', s, re.M)
        assert m, name
        pos = m.end()
        depth = 1
        while depth:
            depth += (s[pos] == '{') - (s[pos] == '}')
            pos += 1
        return s[m.start():pos]

    pm = tipd_pm_header(r)
    core = 'drivers/usb/typec/tipd/core.c'
    dcp = 'drivers/gpu/drm/apple/dcp.c'
    # The retry of a change that a mux with transient timeouts held up
    held = [n for n in ('cd321x_mux_held', 'cd321x_mux_set', 'cd321x_mux_still_held',
                        'cd321x_retry_held_mux', 'cd321x_update_done')
            if re.search(r'^static \w+ ' + n + r'\(', (r / core).read_text(), re.M)]
    # How a failed change is reported, separate so that KUnit can count it
    reports = [n for n in ('cd321x_mux_failed', 'cd321x_mux_gave_up')
               if re.search(r'^VISIBLE_IF_KUNIT \w+ ' + n + r'\(', (r / core).read_text(), re.M)]
    # Whether a partner identity has been received, when the update checks that
    late = [n for n in ('cd321x_identity_known',)
            if re.search(r'^static \w+ ' + n + r'\(', (r / core).read_text(), re.M)]
    # The DPTX withdrawal of an external stop, separate so that KUnit can stub it
    withdraw = [n for n in ('dcp_external_withdraw_dptx_locked',)
                if re.search(r'^static \w+ ' + n + r'\(', (r / dcp).read_text(), re.M)]
    # The DisplayPort hotplug decisions live in cd321x-dp.h when present.
    dp_header = r / 'drivers/usb/typec/tipd/cd321x-dp.h'
    dp = ''
    if dp_header.exists():
        dp = '\n'.join(l for l in dp_header.read_text().splitlines()
                       if not l.startswith('#include'))
        dp = r'''
#ifndef BIT
#define BIT(n) (1U << (n))
#endif
#define CD321X_DATA_STATUS_HPD_IRQ (1U << 9)
#ifndef DP_STATUS_IRQ_HPD
#define DP_STATUS_IRQ_HPD BIT(8)
#endif
#define trace_cd321x_dp_hotplug(...) ((void)0)
''' + dp + '\n'
    notify = (('drivers/usb/typec/tipd/core.c', 'cd321x_dp_notify'),) if dp else ()
    connect_helpers = ()
    if 'static int __dcp_dptx_connect_oob(' in (r / dcp).read_text():
        connect_helpers = (('drivers/gpu/drm/apple/dcp-fabric-effects.h', 'dcp_fabric_drop_only'),
                           (dcp, 'dcp_sink_irq_kept_locked'), (dcp, '__dcp_dptx_connect_oob'))
    funcs = '\n'.join(function(f, n) for f, n in notify + (
        ('drivers/gpu/drm/apple/iomfb.c', 'iomfb_pause_presentation'),
        (dcp, 'dcp_external_report_disconnected'),
        (dcp, 'dcp_external_publish_generation'),
        *((dcp, n) for n in withdraw),
        (dcp, 'dcp_external_stop_locked'),
        (dcp, 'dcp_external_disconnect'),
        (dcp, 'dcp_external_stop_work'),
        (dcp, 'dcp_external_hotplug'),
        (dcp, 'dcp_external_link_locked'),
        *connect_helpers,
        (dcp, 'dcp_dptx_connect_oob'),
        (core, 'cd321x_retry_revalidation'),
        *((core, n) for n in reports),
        *((core, n) for n in held),
        *((core, n) for n in ('cd321x_uses_dp_sid', 'cd321x_dp_hpd',
                              'cd321x_dp_sid_replay', 'cd321x_dp_release_first')),
        *((core, n) for n in late),
        (core, 'cd321x_update_work')))
    prefix = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stddef.h>
#include <string.h>
#include <errno.h>
typedef uint32_t u32; typedef uint64_t u64;
#define guard(x) fake_guard
#define fake_guard(x) ((void)(x))
#define scoped_guard(x,y) for (int once = ((void)(y), 1); once; once = 0)
#define lockdep_assert_held(x) ((void)(x))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x,v) ((x) = (v))
#define container_of(p,t,m) ((t *)((char *)(p) - offsetof(t,m)))
#define to_delayed_work(w) container_of(w,struct delayed_work,work)
#define msecs_to_jiffies(x) (x)
#define IS_REACHABLE(x) 1
#define CONFIG_DRM 1
#define IS_ERR(x) false
#define PTR_ERR(x) (-EINVAL)
#define dev_warn(...) ((void)0)
#define dev_err(...) ((void)0)
#define CD321X_DEBOUNCE_DELAY_MS 500
#define TPS_STATUS_PLUG_PRESENT (1U << 0)
#define TPS_STATUS_PLUG_UPSIDE_DOWN (1U << 1)
#define TPS_DATA_STATUS_USB2_CONNECTION (1U << 0)
#define TPS_DATA_STATUS_USB3_CONNECTION (1U << 1)
#define TPS_DATA_STATUS_TBT_CONNECTION (1U << 2)
#define TPS_DATA_STATUS_DP_CONNECTION (1U << 3)
#define TPS_DATA_STATUS_DP_PIN_ASSIGNMENT_MASK (3U << 4)
#define TPS_DATA_STATUS_USB_DATA_ROLE (1U << 6)
#define CD321X_DATA_STATUS_USB4_CONNECTION (1U << 7)
#define CD321X_DATA_STATUS_HPD_LEVEL (1U << 8)
#define TPS_POWER_STATUS_PWROPMODE(x) (x)
#define TPS_STATUS_TO_UPSIDE_DOWN(x) ((x)&TPS_STATUS_PLUG_UPSIDE_DOWN)
#define TPS_STATUS_TO_TYPEC_PORTROLE(x) 0
#define TPS_STATUS_TO_TYPEC_VCONN(x) 0
#define TPS_STATUS_TO_TYPEC_DATAROLE(x) 0
#define TYPEC_STATE_SAFE 0
#define TYPEC_STATE_USB 1
#define TYPEC_THUNDERBOLT_SWITCH_OFF 0
#define TYPEC_ACCESSORY_NONE 0
#define DCP_HOTPLUG_NOTIFY 1
struct work_struct { bool pending; };
struct delayed_work { struct work_struct work; };
static int system_freezable_wq, system_dfl_wq;
#define DCP_SWAP_WATCHDOG_MS 1000
#define DCP_EXTERNAL_STOP_RETRIES 3
static int schedule_work(struct work_struct *w) { w->pending = true; return 1; }
static void cancel_work_sync(struct work_struct *w) { w->pending = false; }
static void cancel_delayed_work_sync(struct delayed_work *w) { w->work.pending = false; }
#define cancel_delayed_work cancel_delayed_work_sync
static void mod_delayed_work(int q, struct delayed_work *w, int t)
{ (void)q; (void)t; w->work.pending = true; }
struct apple_connector { bool connected, edid_invalidation_pending; };
struct dcp_announce { int ends; };
struct apple_dcp {
 bool typec_work_enabled;
 int external_lock, hpd_mutex;
 int relink_lock, relink;
 struct { int lock; bool presentation_paused; } iomfb;
 struct { bool connected; void *service; } dptxport[1];
 struct apple_connector *connector;
 struct delayed_work typec_reconnect_wq, placeholder_edid_wq, typec_dropped_wq;
 struct work_struct external_stop_work;
 bool external_running, external_stopped, external_power_attempted;
 unsigned int afk_power_gen;
 bool external_stop_deferred; unsigned int external_stop_retries;
 struct delayed_work external_stop_retry_wq;
 bool external_cable, typec_cable_connected, typec_crtc_off, pipe_enabled_h17p;
 int typec_iomfb_hpd_ready;
 bool external_physically_absent, external_prepared, placeholder_retried;
 int typec_reconnect_tries;
 bool external_hotplug_pending, external_hotplug_connected, quiescing;
 u64 external_generation, external_rx_generation, external_crtc_generation;
 u64 external_stop_generation, typec_generation;
 int external_error, mode_state; void *avep;
 struct dcp_announce announce;
 /* T6030 external processors only; an H17P display is never one. */
 bool external_native; int external_retries; struct delayed_work external_retry_wq;
 /* A display a J714s firmware 27 sleep released; never set here. */
 bool sleep_v27_torn;
};
#define atomic_set(p, v) (*(p) = (v))
struct platform_device { struct apple_dcp *data; };
static struct apple_dcp *platform_get_drvdata(struct platform_device *p) { return p->data; }
static int raw_error, raw_links;
static int dcp_dptx_connect_raw(struct apple_dcp *d, u32 port, bool *waiting)
{ assert(port == 0); *waiting = false; raw_links++;
 if (!raw_error) d->dptxport[0].connected = true;
 return raw_error; }
static bool dcp_is_typec_output(struct apple_dcp *d) { (void)d; return true; }
static int __attribute__((unused)) dcp_ext_idle_wake(struct apple_dcp *d) { (void)d; return 0; }
static void __attribute__((unused)) dcp_ext_idle_kick(struct apple_dcp *d) { (void)d; }
static int __attribute__((unused)) dcp_fabric_pmp_assert(struct apple_dcp *d, const char *why) { (void)d; (void)why; return 0; }
static void __attribute__((unused)) dcp_fabric_pmp_idle(struct apple_dcp *d) { (void)d; }
static void __attribute__((unused)) dcp_fabric_pmp_crtc_off(struct apple_dcp *d, bool stop_confirmed) { (void)d; (void)stop_confirmed; }
static int __attribute__((unused)) dcp_dptx_connect(struct apple_dcp *d, u32 port) { (void)d; (void)port; return 0; }
#define DPTX_RECONNECT_DELAY 500
static int settle_error, power_error, hpd_error, release_error;
static int settles, powers, releases, detaches, notices;
static bool dcp_is_external_h17p(struct apple_dcp *d) { (void)d; return true; }
static unsigned dcp_mode_hotplug(int *mode, bool connected, bool *sink)
{ (void)mode; if (sink) *sink = connected; return 1; }
static void dcp_handle_hotplug_actions(struct apple_dcp *d, unsigned act)
{ (void)d; notices += !!act; }
static int iomfb_queue_settle(struct apple_dcp *d, int t)
{ (void)d; (void)t; settles++; return settle_error; }
static int iomfb_external_power_h17p(struct apple_dcp *d, bool on)
{ (void)d; assert(!on); powers++; return power_error; }
static bool dptx_service_available(void *p) { (void)p; return true; }
static int dptxport_set_hpd(void *p, bool on)
{ (void)p; assert(!on); return hpd_error; }
static int dptxport_release_display(void *p)
{ (void)p; releases++; return release_error; }
static void av_service_disconnect(struct apple_dcp *d) { (void)d; }
static void dpavservep_detach(struct apple_dcp *d) { (void)d; detaches++; }
static void dcp_firmware_metadata_hotplug(struct apple_dcp *d, bool c) { (void)d; (void)c; }
static void dcp_firmware_metadata_connection(struct apple_dcp *d, u64 g, bool c)
{ (void)d; (void)g; (void)c; }
static void dcp_firmware_metadata_announced(struct apple_dcp *d) { (void)d; }
static void dcp_180hz_notify(struct apple_dcp *d) { (void)d; }
static void dcp_announce_end(struct dcp_announce *a) { a->ends++; }
static int dcp_external_disconnect(struct apple_dcp *, bool);
static struct apple_dcp display;
/* Only a non-retained Type-C stop rearms IOMFB HPD; an H17P display is retained. */
static void __attribute__((unused)) reinit_completion(int *c)
{ assert(c != &display.typec_iomfb_hpd_ready); *c = 0; }
static void drm_connector_oob_hotplug_event(void *node, int status)
{ assert(node); if (!status) dcp_external_disconnect(&display, true); }
enum drm_connector_status { connector_status_disconnected, connector_status_connected,
 connector_status_unknown };
'''
    shim = r'''
enum usb_role { USB_ROLE_NONE, USB_ROLE_HOST, USB_ROLE_DEVICE };
enum typec_pwr_opmode { TYPEC_PWR_MODE_USB, TYPEC_PWR_MODE_PD };
enum typec_orientation { TYPEC_ORIENTATION_NONE, TYPEC_ORIENTATION_NORMAL, TYPEC_ORIENTATION_REVERSE };
struct usb_pd_identity { int id; };
static void * __attribute__((unused)) memchr_inv(const void *p, int c, size_t n)
{ const unsigned char *b = p; for (size_t i = 0; i < n; i++) if (b[i] != (unsigned char)c) return (void *)(b + i); return NULL; }
struct typec_mux_state { void *alt, *data; int mode; };
struct typec_thunderbolt_switch_data { int state; };
struct typec_partner_desc { bool usb_pd; int accessory; struct usb_pd_identity *identity; };
struct cd321x_status { u32 status, data_status, status_changed, data_status_changed, pwr_status;
 struct usb_pd_identity partner_identity;
 bool dp_sid_event,dp_sid_hpd_low,dp_sid_irq;
 struct { u32 status_rx,configure,mode_data; } dp_sid_status; };
struct tps6598x { void *partner, *dev, *port, *psy; int lock; u32 data_status; enum usb_role *role_sw;
 void *partner_altmode_dp; bool no_hpd_synthesis; };
struct cd321x { struct tps6598x tps; struct cd321x_status update_status;
 struct cd321x_pm_state pm; struct delayed_work update_work, resume_work;
 struct typec_mux_state state; bool state_valid, display_route_active, cur_partner_is_pd;
 /* A wake's first port state, applied without the debounce until a retry clears it */
 bool sleep_plug, wake_apply;
 bool dp_irq_hpd, dp_sink_reported,dp_sid_valid;
 u32 dp_status,dp_conf; void *port_altmode_dp;
 struct usb_pd_identity cur_partner_identity; void *connector_fwnode, *tbt_switch, *mux; };
/* The disconnect/transaction fixtures use the native H17 machine. */
#define device_is_compatible(dev, name) (!strcmp((name), "apple,sn201202x"))
#define of_machine_is_compatible(name) (!strcmp((name), "apple,t8140"))
/* The J700 ports' DT, as in t8140-j700.dts */
#define device_property_read_bool(dev, name) (!strcmp((name), "apple,no-dp-sid-update"))
#define le32_to_cpu(v) (v)
#define cpu_to_le32(v) (v)
#ifndef DP_STATUS_HPD_STATE
#define DP_STATUS_HPD_STATE (1U << 7)
#endif
struct typec_displayport_data { u32 status,conf; };
#define VISIBLE_IF_KUNIT static
#define KUNIT_STATIC_STUB_REDIRECT(...) ((void)0)
/* No mux here declares its timeouts transient: every failure is budgeted. */
static bool typec_mux_timeout_transient(void *m) { (void)m; return false; }
#define dev_dbg(...) ((void)0)
#define dev_info(...) ((void)0)
static int tbt_error, role_error, safe_error, mode_error;
static int tbts, roles, safes;
static enum usb_role usb_role_switch_get_role(enum usb_role *r) { return *r; }
static int usb_role_switch_set_role(enum usb_role *r, enum usb_role n)
{ roles++; if (role_error) return role_error; *r = n; return 0; }
static int typec_thunderbolt_switch_set(void *p, void *s)
{ (void)p; (void)s; tbts++; return tbt_error; }
static int typec_set_mode(void *p, int s)
{ (void)p; assert(s == TYPEC_STATE_SAFE); safes++; return safe_error; }
static int cd321x_typec_update_mode(struct tps6598x *t, struct cd321x_status *s, bool *busy)
{ (void)t; (void)s; *busy = mode_error == -EBUSY; return mode_error; }
/* SAFE through the driver's own mux handle is the same SAFE request. */
static int __attribute__((unused)) typec_mux_set(void *m, struct typec_mux_state *s)
{ (void)m; return typec_set_mode(NULL, s->mode); }
static int typec_mux_begin(void *m, struct typec_mux_state *s) { (void)m;(void)s;return 0; }
static bool typec_mux_safe_after_role(void *m) { (void)m;return false; }
static int typec_mux_apply(void *m) { struct typec_mux_state s={.mode=TYPEC_STATE_SAFE};return typec_mux_set(m,&s); }
static void typec_mux_abort(void *m) { (void)m; }
static int typec_mux_end(void *m) { (void)m;return 0; }
static void typec_unregister_partner(void *p) { (void)p; }
static void *typec_register_partner(void *p, struct typec_partner_desc *d)
{ (void)p; (void)d; return (void *)1; }
static void typec_partner_set_identity(void *p) { (void)p; }
#ifndef USB_TYPEC_DP_SID
#define USB_TYPEC_DP_SID 0xff01
#endif
#ifndef USB_TYPEC_DP_MODE
#define USB_TYPEC_DP_MODE 1
#endif
struct typec_altmode_desc { unsigned short svid; unsigned char mode; u32 vdo; bool mode_selection; };
/* The partner DP altmode the firmware entered: registered and dropped in pairs. */
static int partner_altmodes;
static void *typec_partner_register_altmode(void *p, const struct typec_altmode_desc *d)
{ assert(p && d->svid == USB_TYPEC_DP_SID); partner_altmodes++; return &partner_altmodes; }
static void typec_altmode_update_active(void *a, bool active) { assert(a); (void)active; }
static void __attribute__((unused)) typec_unregister_altmode(void *a)
{ if (a == &partner_altmodes) { assert(partner_altmodes > 0); partner_altmodes--; } }
#define typec_set_pwr_opmode(...) ((void)0)
#define typec_set_pwr_role(...) ((void)0)
#define typec_set_vconn_role(...) ((void)0)
#define typec_set_orientation(...) ((void)0)
#define typec_set_data_role(...) ((void)0)
#define power_supply_changed(...) ((void)0)
/* J714s only (tipd_boot_power_on()): this fixture's machine never keeps the boot power state. */
static void __attribute__((unused)) tipd_boot_host_started(struct tps6598x *t, enum usb_role r)
{ (void)t; (void)r; }
static void __attribute__((unused)) tipd_boot_order_done(struct tps6598x *t) { (void)t; }
static void __attribute__((unused)) cd321x_macos_boot_detach(struct cd321x *c) { (void)c; }
static void __attribute__((unused)) cd321x_drop_partner_pd(struct cd321x *c) { (void)c; }
static void __attribute__((unused)) cd321x_sync_partner_pd(struct cd321x *c, const struct cd321x_status *s, bool pd)
{ (void)c; (void)s; (void)pd; }
'''
    tests = r'''
static int failures, checks;
#define CHECK(x) do { checks++; if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); failures++; } } while (0)
static struct apple_connector sink;
static enum usb_role role;
static struct cd321x port;
static void init(void)
{
 memset(&display,0,sizeof(display)); memset(&sink,0,sizeof(sink)); memset(&port,0,sizeof(port));
 /* The J700 ports' DT, as in t8140-j700.dts */
 port.tps.no_hpd_synthesis = true;
 sink.connected = true; display.connector = &sink; display.external_prepared = true;
 raw_error = raw_links = 0;
 display.external_running = display.external_power_attempted = true;
 display.external_cable = display.typec_cable_connected = true;
 display.dptxport[0].connected = display.pipe_enabled_h17p = true;
 display.external_generation = display.external_rx_generation = display.external_crtc_generation = 7;
 display.typec_generation = 4;
 port.tps.partner = (void *)1; port.tps.role_sw = &role; role = USB_ROLE_HOST;
 port.pm.phase = CD321X_PM_RUNNING; port.state_valid = true; port.state.mode = 2;
 port.wake_apply = true;
 port.display_route_active = true; port.connector_fwnode = (void *)1;
 settle_error = power_error = hpd_error = release_error = 0;
 tbt_error = role_error = safe_error = mode_error = 0;
 settles = powers = releases = detaches = notices = tbts = roles = safes = 0;
}
static void callback(bool connected)
{
 if (!dcp_external_hotplug(&display,connected))
  dcp_mode_hotplug(&display.mode_state,connected,&sink.connected);
}
int main(void)
{
 /* Unplug at each fallible transition with failing DCP power teardown. */
 for (int which = 0; which < 3; which++) {
  init(); power_error = -ETIMEDOUT;
  if (which == 0) tbt_error = -ETIMEDOUT;
  if (which == 1) role_error = -EIO;
  if (which == 2) safe_error = -ETIMEDOUT;
  cd321x_update_work(&port.update_work.work);
  CHECK(!sink.connected); CHECK(!display.external_cable);
  CHECK(display.external_error == -ETIMEDOUT);
  CHECK(display.dptxport[0].connected && display.pipe_enabled_h17p);
  CHECK(!display.external_stopped && !display.typec_crtc_off);
  CHECK(port.display_route_active && !port.state_valid && !port.wake_apply);
  CHECK(port.pm.phase == CD321X_PM_REVALIDATE && port.pm.attempts_left == CD321X_RESUME_ATTEMPTS);
  CHECK(notices > 0 && releases == 0);
  callback(true); CHECK(!sink.connected);
  printf("case transition-%d complete\n",which);
 }
 /* A rejected/nonowner port cannot disconnect the shared owner's sink. */
 for (int which = 0; which < 3; which++) {
  init(); port.display_route_active = false;
  if (which == 0) tbt_error = -EIO;
  if (which == 1) role_error = -EIO;
  if (which == 2) safe_error = -EIO;
  cd321x_update_work(&port.update_work.work);
  CHECK(sink.connected && display.external_cable && !notices);
 }
 init(); port.display_route_active = false; role = USB_ROLE_NONE;
 port.update_status.status = TPS_STATUS_PLUG_PRESENT;
 port.update_status.data_status = TPS_DATA_STATUS_DP_CONNECTION | CD321X_DATA_STATUS_HPD_LEVEL;
 mode_error = -EBUSY; cd321x_update_work(&port.update_work.work);
 CHECK(sink.connected && !notices && !port.display_route_active);
 /* Two ports share the connector: busy-port unplug leaves its owner live. */
 init();
 struct cd321x second = port;
 enum usb_role second_role = USB_ROLE_NONE;
 second.tps.role_sw = &second_role; second.display_route_active = false;
 second.update_status.status = TPS_STATUS_PLUG_PRESENT;
 second.update_status.data_status = TPS_DATA_STATUS_DP_CONNECTION | CD321X_DATA_STATUS_HPD_LEVEL;
 mode_error = -EBUSY; cd321x_update_work(&second.update_work.work);
 CHECK(!second.display_route_active && sink.connected && !notices);
 second.update_status.status = second.update_status.data_status = 0;
 tbt_error = -EIO; cd321x_update_work(&second.update_work.work);
 CHECK(port.display_route_active && sink.connected && !notices);
 power_error = -EIO; cd321x_update_work(&port.update_work.work);
 CHECK(!sink.connected && port.display_route_active);
 CHECK(display.dptxport[0].connected && display.pipe_enabled_h17p);
 /* Revalidation is bounded even though the failed hardware remains owned. */
 init(); tbt_error = -EIO;
 cd321x_update_work(&port.update_work.work);
 for (int i = 0; i < CD321X_RESUME_ATTEMPTS; i++) {
  CHECK(cd321x_pm_begin_read(&port.pm)); cd321x_pm_snapshot_ready(&port.pm);
  cd321x_update_work(&port.update_work.work);
 }
 CHECK(port.pm.phase == CD321X_PM_STALE && !port.pm.attempts_left);
 CHECK(!sink.connected && port.display_route_active);
 /* Stop failure stages preserve all state whose shutdown was not acked. */
 for (int which = 0; which < 4; which++) {
  init();
  if (which == 0) settle_error = -EIO;
  if (which == 1) power_error = -EIO;
  if (which == 2) hpd_error = -EIO;
  if (which == 3) release_error = -EIO;
  CHECK(dcp_external_disconnect(&display,true) == -EIO);
  CHECK(!sink.connected && !display.typec_cable_connected);
  CHECK(display.external_generation == 8 && display.external_rx_generation == 8);
  CHECK(display.external_error == -EIO && display.dptxport[0].connected);
  CHECK(!display.external_stopped && !display.typec_crtc_off);
  CHECK(display.pipe_enabled_h17p == (which < 2));
  callback(true); CHECK(!sink.connected);
 }
 /* An existing error returns before pause: late RX still cannot resurrect. */
 init(); display.external_error = -EIO;
 CHECK(dcp_external_disconnect(&display,true) == -EIO);
 CHECK(!display.iomfb.presentation_paused);
 callback(true); CHECK(!sink.connected);
 CHECK(display.dptxport[0].connected && display.pipe_enabled_h17p);
 /* A queued callback from the old sink cannot be replayed after unplug. */
 init(); display.external_error = -EIO;
 display.iomfb.presentation_paused = true; callback(true);
 CHECK(display.external_hotplug_pending);
 CHECK(dcp_external_disconnect(&display,true) == -EIO);
 iomfb_pause_presentation(&display,false); CHECK(!sink.connected);
 /* An old stop generation cannot touch a later session. */
 init(); display.external_stop_generation = 6;
 dcp_external_stop_work(&display.external_stop_work);
 CHECK(sink.connected && settles == 0 && powers == 0 && releases == 0);
 CHECK(dcp_external_stop_locked(&display,6) == 0 && sink.connected);
 /* Same-cable CRTC off remains distinct from physical absence. */
 init(); CHECK(dcp_external_disconnect(&display,false) == 0);
 CHECK(display.external_cable && display.typec_cable_connected);
 CHECK(display.external_generation == 7);
 /* Genuine discovery and the paused DPMS generation gate still work. */
 init(); sink.connected = false; callback(true); CHECK(sink.connected);
 init(); sink.connected = false; display.iomfb.presentation_paused = true;
 display.external_power_attempted = false; callback(true); CHECK(sink.connected);
 init(); sink.connected = false; display.iomfb.presentation_paused = true;
 display.external_stopped = true; display.external_rx_generation = 8;
 callback(true); CHECK(sink.connected);
 init(); sink.connected = false; display.iomfb.presentation_paused = true;
 display.external_stopped = true; callback(true); CHECK(!sink.connected);
 init(); sink.connected = false; display.iomfb.presentation_paused = true;
 display.external_error = -EIO; callback(true); CHECK(!sink.connected);
 /* Fresh firmware discovery precedes OOB: no second RX is required. */
 init(); sink.connected = false;
 display.external_cable = display.typec_cable_connected = false;
 display.external_generation = display.external_rx_generation = 37;
 display.external_power_attempted = false; display.external_stopped = true;
 display.dptxport[0].connected = false;
 callback(true); CHECK(sink.connected); CHECK(!display.external_physically_absent);
 struct platform_device device = { .data = &display };
 CHECK(dcp_dptx_connect_oob(&device,0) == 0);
 CHECK(raw_links == 1 && sink.connected);
 CHECK(display.external_generation == 38);
 /* Initially paused discovery keeps the original pending-replay behavior. */
 init(); sink.connected = false; display.external_cable = false;
 display.external_power_attempted = false; display.iomfb.presentation_paused = true;
 callback(true); CHECK(display.external_hotplug_pending); CHECK(!sink.connected);
 CHECK(dcp_dptx_connect_oob(&device,0) == 0 && raw_links == 1);
 iomfb_pause_presentation(&display,false); CHECK(sink.connected);
 /* Physical absence consumes late RX and clears an already queued replay. */
 init(); display.iomfb.presentation_paused = true; callback(true);
 CHECK(display.external_hotplug_pending);
 CHECK(dcp_external_disconnect(&display,true) == 0);
 CHECK(display.external_physically_absent && !display.external_hotplug_pending);
 callback(true); CHECK(!sink.connected && !display.external_hotplug_pending);
 /* A real next OOB connect removes the tombstone and permits discovery. */
 CHECK(dcp_dptx_connect_oob(&device,0) == 0);
 CHECK(!display.external_physically_absent && display.external_cable);
 CHECK(display.external_generation == 9 && raw_links == 1);
 callback(true); CHECK(sink.connected);
 /* Same-cable DPMS does not create a physical-absence tombstone. */
 init(); CHECK(dcp_external_disconnect(&display,false) == 0);
 CHECK(!display.external_physically_absent && display.external_cable);
 sink.connected = false; callback(true); CHECK(!sink.connected);
 CHECK(display.external_hotplug_pending);
 iomfb_pause_presentation(&display,false); CHECK(sink.connected);
 /* A failed hardware stop remains owned, even after a real OOB reconnect. */
 init(); display.external_error = -EIO;
 CHECK(dcp_external_disconnect(&display,true) == -EIO);
 CHECK(display.external_physically_absent); callback(true); CHECK(!sink.connected);
 CHECK(dcp_dptx_connect_oob(&device,0) == -EIO);
 CHECK(!display.external_physically_absent && display.external_error == -EIO);
 CHECK(raw_links == 0 && display.dptxport[0].connected && display.pipe_enabled_h17p);
 /* Successful physical teardown may release ownership normally. */
 init(); CHECK(dcp_external_disconnect(&display,true) == 0);
 CHECK(!sink.connected && !display.dptxport[0].connected);
 CHECK(display.external_stopped && display.typec_crtc_off && !display.pipe_enabled_h17p);
 printf("%d assertions, %d failures\n", checks, failures); return !!failures;
}
'''
    # The mode update also tells whether a mux held it up.
    if re.search(r'bool \*display_busy,\s*bool \*held\)', (r / core).read_text()):
        old = ('static int cd321x_typec_update_mode(struct tps6598x *t, struct cd321x_status *s, bool *busy)\n'
               '{ (void)t; (void)s; *busy = mode_error == -EBUSY; return mode_error; }')
        assert shim.count(old) == 1
        shim = shim.replace(old, 'static int cd321x_typec_update_mode(struct tps6598x *t, struct cd321x_status *s, bool *busy,\n'
                            ' bool *held)\n'
                            '{ (void)t; (void)s; *busy = mode_error == -EBUSY; *held = false; return mode_error; }')
    # Reconnect sessions (TB binding cookies/generations): the raw connect
    # checks a session, and the Type-C retry goes through
    # dcp_queue_typec_reconnect().  An H17P external link is sessionless.
    if SESSION_RAW.search((r / dcp).read_text()):
        old = ('static int dcp_dptx_connect_raw(struct apple_dcp *d, u32 port, bool *waiting)\n'
               '{ assert(port == 0); *waiting = false; raw_links++;')
        assert prefix.count(old) == 1
        session = (r / 'drivers/gpu/drm/apple/dcp-fabric-session.h').read_text()
        prefix = prefix.replace(old, block(session, 'struct dcp_fabric_session {') + ';\n'
            'static int dcp_dptx_connect_raw(struct apple_dcp *d, u32 port, bool *waiting,\n'
            ' const struct dcp_fabric_session *session, bool cable, bool recovery, bool *released_low)\n'
            '{ assert(port == 0); assert(!session && !cable && !recovery && !released_low); *waiting = false; raw_links++;')
        prefix += ('/* Only a Type-C (non-H17P) output queues the session reconnect. */\n'
                   'static void __attribute__((unused)) dcp_queue_typec_reconnect(struct apple_dcp *d, unsigned long delay)\n'
                   '{ (void)d; (void)delay; assert(!"Type-C session reconnect for H17P"); }\n')
    # Shared out-of-band connect also contains the legacy relink branch.
    # These scenarios are native H17P: reaching that branch is a test failure.
    if 'dcp_typec_attach_locked(dcp)' in funcs:
        prefix += r"""
static void dcp_typec_attach_locked(struct apple_dcp *d)
{ (void)d; assert(!"legacy Type-C attachment in an H17P scenario"); }
static int dcp_dptx_connect_attached(struct apple_dcp *d, u32 port)
{ (void)d; (void)port; assert(!"legacy Type-C connect in an H17P scenario"); return -EINVAL; }
static void dcp_relink_attach(int *s, u64 generation)
{ (void)s; (void)generation; assert(!"legacy relink in an H17P scenario"); }
static void __attribute__((unused)) dcp_typec_cancel_dropped_probe_sync(struct apple_dcp *d)
{ (void)d; assert(!"legacy dropped-probe cancel in an H17P scenario"); }
static void __attribute__((unused)) dcp_typec_cancel_dropped_probe_locked(struct apple_dcp *d)
{ (void)d; assert(!"legacy dropped-probe cancel in an H17P scenario"); }
static void __attribute__((unused)) dcp_relink_link_up(int *s, u64 generation, unsigned long now)
{ (void)s; (void)generation; (void)now; assert(!"legacy relink timestamp in an H17P scenario"); }
"""
    # The desktop 26.6 (T6041) connect has its own path; an H17P display is
    # never on that firmware.
    if 'dcp_desktop_dptx_connect(' in funcs:
        old = ' struct dcp_announce announce;\n'
        assert prefix.count(old) == 1
        prefix = prefix.replace(old, old + ' int fw_compat; /* zero: not the desktop 26.6 firmware */\n')
        prefix += ('#define DCP_FIRMWARE_V_26_6_DESKTOP 100\n'
                   'static int __attribute__((unused)) dcp_desktop_dptx_connect(struct apple_dcp *d, u32 port)\n'
                   '{ (void)d; (void)port; assert(!"desktop 26.6 connect in an H17P scenario"); return -EINVAL; }\n')
    # Let the real helper classify an occupied display on newer trees, where
    # -EBUSY means a transient mux/PHY failure rather than a taken pipeline.
    if re.search(r'cd321x_display_taken\(int ret\)', pm):
        assert shim.count('mode_error == -EBUSY') == 1
        assert tests.count('mode_error = -EBUSY;') == 2
        shim = shim.replace('mode_error == -EBUSY', 'cd321x_display_taken(mode_error)')
        tests = tests.replace('mode_error = -EBUSY;', 'mode_error = -ENOSPC;')
        busy = ' CHECK(sink.connected && !notices && !port.display_route_active);\n'
        assert tests.count(busy) == 1
        tests = tests.replace(busy, busy + r'''
 CHECK(roles == 1 && port.pm.phase == CD321X_PM_RUNNING);
 /* A transient busy mux must retry before switching the USB role. */
 init(); port.display_route_active = false; role = USB_ROLE_NONE;
 port.update_status.status = TPS_STATUS_PLUG_PRESENT;
 port.update_status.data_status = TPS_DATA_STATUS_DP_CONNECTION | CD321X_DATA_STATUS_HPD_LEVEL;
 mode_error = -EBUSY; cd321x_update_work(&port.update_work.work);
 CHECK(!roles && port.pm.phase == CD321X_PM_REVALIDATE);
 CHECK(sink.connected && !notices && !port.display_route_active);
''')
    # The J714s's macOS USBw after an attach is a port controller command, not part of these
    # display scenarios: the update calls it, and here it does nothing.
    if 'cd321x_macos_usbw(cd321x);' in funcs:
        shim += ('\nstruct cd321x;\n'
                 'static void cd321x_macos_usbw(struct cd321x *cd321x) { (void)cd321x; }\n')
    # Whether DisplayPort pin D joins the running USB 3 link (typec_mux_dp_joins_usb()) is the
    # scenario's choice: off in the display scenarios above, on in the ones added here.
    if 'cd321x_dp_joins_usb(cd321x, &st)' in funcs:
        shim += ('\nstruct cd321x; struct cd321x_status;\n'
                 'static bool joins;\n'
                 'static bool cd321x_dp_joins_usb(struct cd321x *cd321x,\n'
                 '                                const struct cd321x_status *st)\n'
                 '{ (void)cd321x; (void)st; return joins; }\n')
        end = ' printf("%d assertions, %d failures\\n", checks, failures); return !!failures;\n}\n'
        assert tests.count(end) == 1
        tests = tests.replace(end, r''' /*
  * Pin D comes to a connection that runs USB 3. Joined, the role is set only once, to the
  * host it already is; a provider that still fails the change gets the role stopped and the
  * update retried; without the mux's word the role stops first, as for any mode change.
  */
 for (int t = 0; t < 3; t++) {
  init(); port.display_route_active = false; joins = t < 2;
  port.tps.data_status = TPS_DATA_STATUS_USB2_CONNECTION | TPS_DATA_STATUS_USB3_CONNECTION;
  port.update_status.status = TPS_STATUS_PLUG_PRESENT;
  port.update_status.data_status = port.tps.data_status | TPS_DATA_STATUS_DP_CONNECTION;
  port.update_status.data_status_changed = TPS_DATA_STATUS_DP_CONNECTION;
  mode_error = t == 1 ? -EIO : 0;
  cd321x_update_work(&port.update_work.work);
  if (t == 0)
   CHECK(roles == 1 && role == USB_ROLE_HOST && port.pm.phase == CD321X_PM_RUNNING);
  else if (t == 1)
   CHECK(roles == 1 && role == USB_ROLE_NONE && port.pm.phase == CD321X_PM_REVALIDATE);
  else
   CHECK(roles == 2 && role == USB_ROLE_HOST && port.pm.phase == CD321X_PM_RUNNING);
 }
 joins = false;
''' + end)
    # How long a held mux has been retried is measured on the driver's clock.
    if 'jiffies_to_msecs(jiffies)' in funcs:
        shim += ('\nstatic unsigned long jiffies;\n'
                 'static unsigned jiffies_to_msecs(unsigned long t) { return t; }\n')
    source = prefix + pm + shim + dp + funcs + tests
    return source


SESSION_RAW = re.compile(r'dcp_dptx_connect_raw\([^)]*const struct dcp_fabric_session \*')

def bounce(root):
    """Fast dock replug: the sink vanishes while the DPTX link trains.

    The physical-disconnect fixture with the actual dcp_dptx_connect_raw()
    and a firmware model whose link configuration may never arrive and
    whose requests may fail, be refused or go unanswered.
    """
    unit = disconnect(root)
    dcp = (root / 'drivers/gpu/drm/apple/dcp.c').read_text()
    m = re.search(r'^static int dcp_dptx_connect_raw\(', dcp, re.M)
    assert m, 'dcp_dptx_connect_raw'
    raw = block(dcp, m.start())
    # Compact DPTX is the desktop 26.x wire; this scenario's endpoint is not.
    raw = raw.replace('READ_ONCE(dcp->dptxport[port].service->ep->compact)', 'false')

    def swap(old, new):
        nonlocal unit
        assert unit.count(old) == 1, old
        unit = unit.replace(old, new)

    swap(' struct { bool connected; void *service; } dptxport[1];',
         ' struct { bool connected, closed, tile_hint; void *service, *atcphy; int linkcfg_completion; u32 tunnel_drive_count, link_rate, pending_link_rate; } dptxport[1];\n'
         ' void *phy, *dev, *active_typec_route;\n'
         ' int dptx_die, dptx_phy, dptx_dfp_port, connector_type;\n'
         ' bool external, external_link_ready, crashed, rtkit_adopted, clamshell;\n'
         ' bool ext_idle_paused, ext272;' + ('' if '\n int fw_compat;' in unit else ' int fw_compat;') +
         ' struct { bool fw_14_7_endpoints; } hw;\n'
         ' struct { bool active; } split;\n'
         ' bool hdmi_hpd;')
    old_raw = unit[unit.index('static int dcp_dptx_connect_raw('):]
    old_raw = old_raw[:old_raw.index('return raw_error; }') + len('return raw_error; }')]
    sessions = bool(SESSION_RAW.search(dcp))
    swap(old_raw, 'static int dcp_dptx_connect_raw(struct apple_dcp *, u32, bool *' +
         (', const struct dcp_fabric_session *, bool, bool, bool *' if sessions else '') + ');')
    if 'release_timed_out' in raw:
        # The port remembers a release the firmware did not answer.
        swap(' void *service, *atcphy;', ' bool release_timed_out; void *service, *atcphy;')
    swap('static int dptxport_set_hpd(void *p, bool on)\n{ (void)p; assert(!on); return hpd_error; }',
         '/* The route powers a desktop 26.x PHY at connect: nothing to do for this scenario. */\n'
         'static int __attribute__((unused)) dcp_typec_phy_on(struct apple_dcp *d) { (void)d; return 0; }\n'
         'static bool fw_hpd, fw_display, link_trains;\n'
         'static int hpd_drops, connects, release_error_once, assert_error;\n'
         '/* A request that times out may still be carried out; a refused one is not. */\n'
         'static int dptxport_set_hpd(void *p, bool on)\n'
         '{ (void)p; if (on) { fw_hpd |= assert_error != -EINVAL; return assert_error; }\n'
         ' hpd_drops++; if (hpd_error) return hpd_error; fw_hpd = false; return 0; }')
    swap('static int dptxport_release_display(void *p)\n{ (void)p; releases++; return release_error; }',
         'static int dptxport_release_display(void *p)\n'
         '{ (void)p; releases++; if (release_error) return release_error;\n'
         ' if (release_error_once) { int r = release_error_once; release_error_once = 0; return r; }\n'
         ' fw_display = false; return 0; }')
    swap('int main(void)\n{', 'static int __attribute__((unused)) prior_main(void)\n{')
    firmware = r'''
typedef uint8_t u8;
#define dev_dbg(...) ((void)0)
#define dev_info(...) ((void)0)
#define DRM_MODE_CONNECTOR_DisplayPort 10
#define DCP_FIRMWARE_H17P 17
#define DCP_FIRMWARE_V_13_5 2
#define DPTX_CONNECT_TIMEOUT 2000
#define DPTX_TUNNEL_CONNECT_TIMEOUT 8000
static void mutex_lock(int *m) { (void)m; }
static void mutex_unlock(int *m) { (void)m; }
static bool dcp_is_usb4_output(struct apple_dcp *d) { (void)d; return false; }
static bool apple_dp_tunnel_t602x(void) { return false; }
/* The firmware configures the link only while a sink answers it. */
static unsigned long wait_for_completion_timeout(int *c, unsigned long t)
{ if (link_trains) *c = 1; return *c ? t : 0; }
static unsigned jiffies_to_msecs(unsigned long t) { return t; }
static void usleep_range(int a, int b) { (void)a; (void)b; }
static void av_service_connect(struct apple_dcp *d) { (void)d; }
static int validate_error, connect_error, request_error;
static int dptxport_validate_connection(void *s, int core, int atc, int die)
{ (void)s; (void)core; (void)atc; (void)die; return validate_error; }
static int dptxport_connect(void *s, int core, int atc, int die, bool typec)
{ (void)s; (void)core; (void)atc; (void)die; (void)typec; connects++; return connect_error; }
static int dptxport_request_display(void *s)
{ (void)s; fw_display |= request_error != -EINVAL; return request_error; }
static int dptxport_set_hpd_timeout(void *s, bool on, int t) { (void)t; return dptxport_set_hpd(s, on); }
/* The pre-split condition: neither a USB4 output nor a T602X tunnel machine here. */
static bool dcp_uses_t6020_tunnel_flow(struct apple_dcp *d) { return dcp_is_usb4_output(d) && apple_dp_tunnel_t602x(); }
/* This H17P fixture has no v27 native audio endpoint. */
static bool dcp_is_v27_external(const struct apple_dcp *d) { (void)d; return false; }
/* An H17P display is not a T6030 dcpext (dcp->external). */
#define smp_store_release(p, v) (*(p) = (v))
static bool iomfb_v14_7_external_ready(struct apple_dcp *d) { (void)d; assert(!"T6030 external processor in an H17P scenario"); return false; }
static int iomfb_v14_7_external_open(struct apple_dcp *d) { (void)d; assert(!"T6030 external processor in an H17P scenario"); return -ENODEV; }
'''
    tests = r'''
static struct platform_device device = { .data = &display };
/* The session the dock leaves behind after its plug-time route bounce. */
static void bounced(void)
{
 init(); display.phy = (void *)1; fw_hpd = fw_display = true;
 release_error_once = 0; link_trains = true;
 CHECK(dcp_external_disconnect(&display, true) == 0);
 CHECK(display.external_stopped && !display.dptxport[0].connected && !display.external_error);
 connects = hpd_drops = 0;
 validate_error = connect_error = request_error = assert_error = 0;
}
/* The failure stays latched across the unplug, and the next plug is refused. */
static void stays_latched(int error)
{
 int before;

 validate_error = connect_error = request_error = assert_error = 0;
 hpd_error = release_error = 0;
 CHECK(display.external_error == error);
 CHECK(dcp_external_disconnect(&display, true) == error);
 CHECK(display.external_error == error);
 before = connects; link_trains = true;
 CHECK(dcp_dptx_connect_oob(&device, 0) == error && connects == before);
}
int main(void)
{
 /* The route comes back while the sink no longer answers: withdrawn, not latched. */
 bounced(); link_trains = false;
 CHECK(dcp_dptx_connect_oob(&device, 0) == -ETIMEDOUT);
 CHECK(!display.external_error && !display.dptxport[0].connected);
 CHECK(!fw_hpd && !fw_display && hpd_drops == 1);
 /* tipd's own OOB connect after the mux tries again rather than refusing. */
 CHECK(dcp_dptx_connect_oob(&device, 0) == -ETIMEDOUT && connects == 2);
 /* The unplug's teardown (OOB disconnect, then SAFE) succeeds. */
 CHECK(dcp_external_disconnect(&display, true) == 0 && !display.external_error);
 /* The next plug connects: the display recovers without a reboot. */
 display.dptxport[0].tunnel_drive_count = 4;
 display.dptxport[0].link_rate = 0x82;
 display.dptxport[0].pending_link_rate = 0x82;
 link_trains = true;
 CHECK(dcp_dptx_connect_oob(&device, 0) == 0);
 CHECK(display.dptxport[0].connected && fw_hpd && fw_display && connects == 3);
 CHECK(display.dptxport[0].tunnel_drive_count == 0);
 CHECK(display.dptxport[0].link_rate == 0);
 CHECK(display.dptxport[0].pending_link_rate == 0);
 printf("case withdrawn-link complete\n");

 /*
  * The firmware does not acknowledge the withdrawal: HPD low or the release
  * times out, or HPD low gets an incomplete reply.  The session stays held.
  */
 for (int which = 0; which < 3; which++) {
  bounced(); link_trains = false;
  if (which == 0) hpd_error = -ETIMEDOUT;
  if (which == 1) release_error_once = -ETIMEDOUT;
  if (which == 2) hpd_error = -EPROTO;
  CHECK(dcp_dptx_connect_oob(&device, 0) == -ETIMEDOUT);
  CHECK(display.external_error == -ETIMEDOUT && display.dptxport[0].connected);
  stays_latched(-ETIMEDOUT);
 }
 printf("case unacknowledged-withdrawal complete\n");

 /*
  * A request goes unanswered, so the firmware may still carry it out, with
  * its cleanup failing as well or not, on a session that never powered its
  * pipe or that stopped it before.  A port no longer marked connected is no
  * proof that the firmware let go of it: the failure stays latched.
  */
 for (int fault = 0; fault < 4; fault++)
  for (int cleanup = 0; cleanup < 2; cleanup++)
   for (int stopped = 0; stopped < 2; stopped++) {
    bounced();
    if (!stopped)
     display.external_power_attempted = display.external_stopped = false;
    if (fault == 0) validate_error = -ETIMEDOUT;
    if (fault == 1) connect_error = -ETIMEDOUT;
    if (fault == 2) request_error = -ETIMEDOUT;
    if (fault == 3) assert_error = -ETIMEDOUT;
    if (cleanup) release_error = -ETIMEDOUT;
    CHECK(dcp_dptx_connect_oob(&device, 0) == -ETIMEDOUT);
    stays_latched(-ETIMEDOUT);
   }
 printf("case unanswered-request complete\n");

 /* A request the firmware refuses is latched as before, released display or not. */
 for (int fault = 0; fault < 2; fault++) {
  bounced();
  if (fault == 0) request_error = -EINVAL;
  if (fault == 1) assert_error = -EINVAL;
  CHECK(dcp_dptx_connect_oob(&device, 0) == -EINVAL);
  CHECK(!display.dptxport[0].connected);
  stays_latched(-EINVAL);
 }
 printf("case refused-request complete\n");

 /* A live failure (powered pipe never acknowledged off) still holds everything. */
 init(); display.phy = (void *)1; power_error = -ETIMEDOUT; connects = 0;
 CHECK(dcp_external_disconnect(&display, true) == -ETIMEDOUT);
 power_error = 0;
 CHECK(dcp_external_disconnect(&display, true) == -ETIMEDOUT);
 CHECK(display.external_error == -ETIMEDOUT && display.pipe_enabled_h17p);
 CHECK(dcp_dptx_connect_oob(&device, 0) == -ETIMEDOUT && connects == 0);
 printf("case live-failure complete\n");

 printf("%d assertions, %d failures\n", checks, failures); return !!failures;
}
'''
    if sessions:
        # Not a T8122 dcpext (fw_compat UNKNOWN); the session checks are real.
        firmware += ('#define DCP_FIRMWARE_V_14_7_TEMPLATE 4\n' + internal_inline(root, 'dcp_ext_dptx_607') +
                     'struct dcp_fabric_session;\n'
                     'static bool dcp_session_valid_locked(struct apple_dcp *d, struct dcp_fabric_session s, bool cable);\n'
                     'static bool __attribute__((unused)) dcp_hdmi_port_attached(struct apple_dcp *d)\n'
                     '{ (void)d; assert(!"T6030 external HDMI port in an H17P scenario"); return false; }\n' +
                     apple_function(root, 'dcp_connect_session_valid_locked') +
                     apple_function(root, 'dcp_connect_session_valid') +
                     '/* Never reached: the H17P external link passes no session. */\n'
                     'static bool dcp_session_valid_locked(struct apple_dcp *d, struct dcp_fabric_session s, bool cable)\n'
                     '{ (void)d; (void)s; (void)cable; assert(!"session check for a sessionless link"); return false; }\n')
    if 'dcp_is_t8132_ext(' in raw:
        # An H17P display is not a T8132 dcpext: no compact teardown answers to wait for.
        swap(' struct { bool active; } split;',
             ' struct { bool active; } split;\n struct apple_dcp_afkep *dptxep; bool t8132_release_late;')
        firmware += ('struct apple_dcp_afkep;\nstruct dcp_fabric_session;\n'
                     'static bool dcp_is_t8132_ext(const struct apple_dcp *d) { (void)d; return false; }\n'
                     'static bool dcp_t8132_ext_hw(const struct apple_dcp *d) { (void)d; return false; }\n'
                     'static bool afk_compact_orphans_pending(struct apple_dcp_afkep *ep)\n'
                     '{ (void)ep; assert(!"T8132 dcpext teardown in an H17P scenario"); return false; }\n'
                     'static int dcp_t8132_wait_teardown_answers(struct apple_dcp *d, u32 port,\n'
                     '\tconst struct dcp_fabric_session *s, bool cable, bool recovery)\n'
                     '{ (void)d; (void)port; (void)s; (void)cable; (void)recovery;\n'
                     '  assert(!"T8132 dcpext teardown in an H17P scenario"); return -ENODEV; }\n')
    if 'static unsigned long jiffies;' not in unit:
        firmware += '\nstatic unsigned long jiffies;\n'
    if 'dcp_dptx_wait_linkcfg(' in raw:
        # Only T6050 watches the tunnel: this H17P link waits as before.
        firmware += ('#define DCP_LINKCFG_POLL_MS 50\n'
                     '#ifndef min_t\n#define min_t(t, a, b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))\n#endif\n'
                     '#ifndef max_t\n#define max_t(t, a, b) ((t)(a) > (t)(b) ? (t)(a) : (t)(b))\n#endif\n'
                     '#ifndef msecs_to_jiffies\n#define msecs_to_jiffies(x) (x)\n#endif\n'
                     'static bool dcp_watches_tunnel_withdrawal(void) { return false; }\n'
                     'static bool dcp_tb_tunnel_withdrawn(struct apple_dcp *d, u32 port)\n'
                     '{ (void)d; (void)port; assert(!"tunnel watch in an H17P scenario"); return false; }\n' +
                     apple_function(root, 'dcp_dptx_wait_linkcfg'))
    if 'dcp_connect_admitted_locked(' in raw:
        # The session checks before each DPTX call; no tunnel binding here.
        firmware += apple_function(root, 'dcp_connect_admitted_locked')
    if 'dcp_dptx_gate_open(' in raw:
        # No Thunderbolt tunnel here: the gate lets every call through.
        swap(' struct { bool active; } split;',
             ' struct { bool active; } split;\n void *dptx_gate_task;')
        firmware += ('#define dcp_dptx_gate_open(...) ((void)0)\n'
                     '#define dcp_dptx_gate_arm(...) ((void)0)\n'
                     '#define dcp_dptx_gate_disarm(...) ((void)0)\n'
                     '#define dcp_dptx_gate_close(...) ((void)0)\n'
                     '#define dcp_connect_admitted(d, s, c, r) dcp_connect_session_valid(d, s, c, r)\n')
    if 'dcp_dptx_release_locked(' in raw:
        # A failed connect releases its display as a detach does: not a T8132 dcpext here.
        swap(' struct { bool connected, closed, tile_hint;',
             ' struct { bool connected, release_owed, closed, tile_hint;')
        firmware += ('static bool dcp_t8132_port_held_locked(struct apple_dcp *d) { (void)d; return false; }\n'
                     '/* dcp_dptx_release_locked() for this display: an H17P external, no tunnel. */\n'
                     'static int dcp_dptx_release_locked(struct apple_dcp *d, u32 port)\n'
                     '{ int r; if (!dptx_service_available(&d->dptxport[port]) ||\n'
                     '  !(d->dptxport[port].connected || d->dptxport[port].release_owed)) return 0;\n'
                     '  r = dptxport_release_display(d->dptxport[port].service); if (r) return r;\n'
                     '  d->dptxport[port].connected = d->dptxport[port].release_owed = false; return 0; }\n')
    if 'dcp_assert_hpd_before_link_wait(' in raw:
        # The HPD assertion before the link wait, as the driver has it. This scenario is a
        # Type-C H17P link, so the fixed-HDMI branch is not taken.
        swap(' bool hdmi_hpd;',
             ' int fixed_connector_type; void *hdmi_hpd;')
        firmware += ('static int __attribute__((unused)) gpiod_get_value_cansleep(void *gpio)\n'
                     '{ (void)gpio; assert(!"fixed HDMI GPIO in a Type-C scenario"); return 0; }\n'
                     '#ifndef DRM_MODE_CONNECTOR_HDMIA\n#define DRM_MODE_CONNECTOR_HDMIA 11\n#endif\n' +
                     apple_function(root, 'dcp_assert_hpd_before_link_wait'))
    # unless the update work already needed the clock
    clock = 'static unsigned jiffies_to_msecs(unsigned long t) { return t; }\n'
    if clock in unit:
        firmware = firmware.replace(clock, '')
    return unit + firmware + raw + '\n' + tests


def poweroff_replug(root):
    """An old disconnect's CRTC-off must not release a replacement link."""
    poweroff = apple_function(root, 'dcp_poweroff')
    assert poweroff, 'dcp_poweroff'
    crtc_poweroff = apple_function(root, 'dcp_crtc_poweroff') or ''
    keep_dptx = apple_function(root, 'dcp_typec_keep_dptx_on_dpms') or ''
    panel_predicate = apple_function(root, 'dcp_h17g_panel') or ''
    claim = apple_function(root, 'dcp_typec_claim')
    assert claim and 'dcp->crtc_unplugs = dcp->typec_unplugs;' in claim
    iomfb = (root / 'drivers/gpu/drm/apple/iomfb.c').read_text()
    modeset = block(iomfb, iomfb.index('static int dcp_crtc_modeset('))
    assert 'dcp_typec_claim(dcp);' in modeset

    return r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <errno.h>
typedef uint32_t u32; typedef uint64_t u64;
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define guard(x) fake_guard
#define fake_guard(x) ((void)(x))
#define scoped_guard(x, y) for (int once = ((void)(y), 1); once; once = 0)
#define dev_dbg(...) ((void)0)
#ifndef dev_info
#define dev_info(...) ((void)0)
#endif
#define dev_warn(...) ((void)0)
#define dev_err(...) ((void)0)
struct delayed_work { bool pending; };
struct completion { int done; };
struct apple_connector { bool connected; };
struct dptx_port { bool enabled, connected, available; void *service; };
#define DCP_FIRMWARE_H17P 1
#define DCP_FIRMWARE_V_27_0 2
#define DCP_IOMFB_METHODS_H17G 7
#define DRM_MODE_CONNECTOR_eDP 14
struct apple_dcp {
 int fw_compat, connector_type;
 struct { int iomfb_method_profile; } hw;
 void *dev, *avep, *hdmi_hpd;
 int external_lock, hpd_mutex;
 struct delayed_work typec_reconnect_wq, placeholder_edid_wq, typec_dropped_wq, swap_watchdog_wq;
 struct completion typec_iomfb_hpd_ready;
 struct dptx_port dptxport[2];
 struct apple_connector *connector;
 struct { bool active; } split;
 bool external_h17p, external_stop_deferred, soft_dpms, typec_output, usb4_output;
 bool typec_cable_connected, typec_crtc_off, external_native, ext_relinking;
 bool t6041_dpms, dpms_stop_ok, t6041_ext_idle;
 /* The fixed-HDMI standby hold; these Type-C cases never take it. */
 bool hdmi_off_ready, hdmi_crtc_off;
 int hdmi_off_lock;
 void *active_typec_route;
 u64 external_crtc_generation, typec_unplugs, crtc_unplugs;
};
struct platform_device { struct apple_dcp *data; };
static struct apple_dcp *platform_get_drvdata(struct platform_device *p) { return p->data; }
static int poweroffs, dpms_offs, hpd_drops, disconnects, retries, av_disconnects;
static void cancel_delayed_work_sync(struct delayed_work *w) { w->pending = false; }
static void cancel_delayed_work(struct delayed_work *w) { w->pending = false; }
static bool dcp_is_external_h17p(struct apple_dcp *d) { return d->external_h17p; }
static int dcp_external_stop_locked(struct apple_dcp *d, u64 generation)
{ (void)d; (void)generation; return 0; }
static void dcp_external_crtc_released(struct apple_dcp *d) { (void)d; }
/* No HDCP channel here, as dcp-hdcp-drv.h is without CONFIG_DRM_APPLE_HDCP. */
static void dcp_hdcp_quiesce(struct apple_dcp *d) { (void)d; }
static bool dcp_uses_soft_dpms(struct apple_dcp *d) { return d->soft_dpms; }
/* The lid-closed hand-over has its own test on hardware; no panel pipe with a Type-C route here. */
static void dcp_clamshell_crtc(struct apple_dcp *d, bool on) { (void)d; (void)on; }
/* No resume from disk in this control. */
static bool dcp_hib_gated(const struct apple_dcp *d) { (void)d; return false; }
static bool dcp_t6041_dpms_capable(struct apple_dcp *d) { return d->t6041_dpms; }
/* The T8140 display power cycle has its own test on hardware; here it only has to be reached. */
static void iomfb_v27_idle_cache_cancel(struct apple_dcp *d) { (void)d; }
static void iomfb_edr_wind_down_v27(struct apple_dcp *d) { (void)d; }
static bool dcp_dpms_power_off(struct apple_dcp *d) { dpms_offs++; return d->dpms_stop_ok; }
static bool __attribute__((unused)) dcp_has_panel(struct apple_dcp *d) { return !d->typec_output; }
static void __attribute__((unused)) iomfb_blank_h17p(struct apple_dcp *d)
{ (void)d; assert(!"unexpected internal-panel blank in external-link test"); }
static int dcp_backlight_dpms(struct apple_dcp *d, bool on)
{ (void)d; (void)on; return 0; }
static void av_service_disconnect(struct apple_dcp *d)
{ (void)d; av_disconnects++; }
static bool dcp_is_typec_output(struct apple_dcp *d) { return d->typec_output; }
static bool dcp_is_usb4_output(struct apple_dcp *d) { return d->usb4_output; }
static bool dcp_typec_fw_unplug_wait(struct apple_dcp *d) { (void)d; return false; }
/*
 * A present the firmware took and has not completed: its watchdog is kept
 * for a display that went (iomfb_present_lost()); the power-off of a live
 * output stops it.
 */
static bool present_in_flight;
static int watchdog_keeps;
static bool iomfb_present_lost(struct apple_dcp *d, bool poweroff)
{
	assert(poweroff);
	if (!present_in_flight) {
		d->swap_watchdog_wq.pending = false;
		return false;
	}
	d->swap_watchdog_wq.pending = true;
	watchdog_keeps++;
	return true;
}
static bool _dcp_poweroff(struct apple_dcp *d, bool pipe_unplugged) { (void)d; (void)pipe_unplugged; poweroffs++; return true; }
static void dcp_fabric_pmp_crtc_off(struct apple_dcp *d, bool stop_confirmed) { (void)d; (void)stop_confirmed; }
static void reinit_completion(struct completion *c) { c->done = 0; }
static bool dptx_service_available(struct dptx_port *p) { return p->available; }
static int dptxport_set_hpd(void *service, bool on)
{ (void)service; assert(!on); hpd_drops++; return 0; }
static int dcp_dptx_disconnect(struct apple_dcp *d, u32 port)
{ disconnects++; d->dptxport[port].connected = false; return 0; }
static void dcp_external_retry(struct apple_dcp *d, const char *why, int error, int delay)
{ (void)d; (void)why; (void)error; (void)delay; retries++; }
static int idle_kicks;
static void dcp_ext_idle_kick(struct apple_dcp *d)
{
 assert(!d->dptxport[0].connected && disconnects == 1);
 idle_kicks++;
}
static int gpiod_get_value_cansleep(void *gpio) { return *(int *)gpio; }
static void disconnected_hpd_event(struct apple_connector *connector) { (void)connector; }
/* The CRTC turned off, under hpd_mutex, for a display still attached. */
static void dcp_typec_crtc_turned_off(struct apple_dcp *d)
{ if (d->typec_cable_connected) d->typec_crtc_off = true; }
/* The T8142 external-display hold is tested on hardware; here it only has to be reached. */
static void dcp_ext_release(struct apple_dcp *d) { (void)d; }
''' + panel_predicate + '\n' + keep_dptx + '\n' + crtc_poweroff + '\n' + poweroff + r'''
static struct apple_dcp dcp;
static struct apple_connector connector;
static struct platform_device pdev = { .data = &dcp };
static void init(u64 released, u64 claimed)
{
 dcp = (struct apple_dcp){
  .typec_output = true, .typec_cable_connected = true,
  .typec_unplugs = released, .crtc_unplugs = claimed,
  .connector = &connector,
 };
 dcp.dptxport[0].available = dcp.dptxport[0].connected = true;
 dcp.typec_reconnect_wq.pending = true;
 connector.connected = true;
 poweroffs = dpms_offs = hpd_drops = disconnects = retries = av_disconnects = 0;
 present_in_flight = false; watchdog_keeps = idle_kicks = 0;
}
int main(void)
{
 /* M1/M2: the old sink left and a replacement link is already starting. */
 init(4, 3); dcp_poweroff(&pdev);
 assert(poweroffs == 1 && av_disconnects == 0);
 assert(hpd_drops == 0 && disconnects == 0 && retries == 0);
 assert(dcp.dptxport[0].connected && dcp.typec_reconnect_wq.pending);
 assert(!dcp.typec_crtc_off);

 /* Ordinary DPMS of the session the CRTC owns still releases that link. */
 init(4, 4); dcp_poweroff(&pdev);
 assert(poweroffs == 1 && hpd_drops == 1 && disconnects == 1);
 assert(!dcp.dptxport[0].connected && !dcp.typec_reconnect_wq.pending);
 assert(dcp.typec_crtc_off);

 /* A successful replacement modeset refreshes the token before later DPMS. */
 init(5, 4); dcp.crtc_unplugs = dcp.typec_unplugs; dcp_poweroff(&pdev);
 assert(poweroffs == 1 && hpd_drops == 1 && disconnects == 1);
 assert(!dcp.swap_watchdog_wq.pending && !watchdog_keeps);

 /* The display went with a present in flight: power-off keeps its watchdog. */
 init(4, 3); dcp.swap_watchdog_wq.pending = true; present_in_flight = true;
 dcp_poweroff(&pdev);
 assert(poweroffs == 1 && watchdog_keeps == 1 && dcp.swap_watchdog_wq.pending);
 /* DPMS of the display still attached stops it, a present in flight or not. */
 init(4, 4); dcp.swap_watchdog_wq.pending = true; present_in_flight = true;
 dcp_poweroff(&pdev);
 assert(!watchdog_keeps && !dcp.swap_watchdog_wq.pending);

 /* Firmware 27 direct Type-C DP keeps its DPTX session across DPMS off. */
 init(4, 4); dcp.fw_compat = DCP_FIRMWARE_V_27_0; dcp_poweroff(&pdev);
 assert(poweroffs == 1 && hpd_drops == 0 && disconnects == 0);
 assert(dcp.dptxport[0].connected && !dcp.typec_reconnect_wq.pending);
 assert(!dcp.typec_crtc_off);

 /* Firmware 27 USB4 tunnels still release DPTX on DPMS off. */
 init(4, 4); dcp.fw_compat = DCP_FIRMWARE_V_27_0; dcp.usb4_output = true; dcp_poweroff(&pdev);
 assert(poweroffs == 1 && hpd_drops == 1 && disconnects == 1);
 assert(!dcp.dptxport[0].connected && !dcp.typec_reconnect_wq.pending);
 assert(dcp.typec_crtc_off);

 /* T604x non-soft-DPMS internal panel routes through dcp_dpms_power_off(). */
 init(0, 0); dcp.typec_output = false; dcp.t6041_dpms = true; dcp.dpms_stop_ok = true;
 dcp_poweroff(&pdev);
 assert(dpms_offs == 1 && poweroffs == 0);

 /* When dcp_dpms_power_off() is suppressed or unwinds, fall back to _dcp_poweroff(). */
 init(0, 0); dcp.typec_output = false; dcp.t6041_dpms = true; dcp.dpms_stop_ok = false;
 dcp_poweroff(&pdev);
 assert(dpms_offs == 1 && poweroffs == 1);
 /* An HDMI unplug can precede CRTC shutdown. Rearm idle only after
  * releasing DPTX, with a confirmed low HPD and runtime idle enabled. */
 for (int enabled = 0; enabled <= 1; enabled++) {
  for (int hpd = -1; hpd <= 1; hpd++) {
   init(0, 0);
   dcp.typec_output = false;
   dcp.hdmi_hpd = &hpd;
   dcp.t6041_ext_idle = enabled;
   dcp_poweroff(&pdev);
   assert(poweroffs == 1 && disconnects == (hpd == 0));
   assert(idle_kicks == (enabled && hpd == 0));
  }
 }
 puts("stale CRTC power-off ownership passed");
 return 0;
}
'''

def dropped(root):
    """A dock leaves during the first mode set, and the next swap is dropped.

    The physical-disconnect fixture with tipd's actual update and retry work
    and the actual external stop, against an IOMFB queue that a dropped
    present keeps busy until the swap watchdog retires it, or until the
    transaction timeout declares the coprocessor crashed.  Time is the
    queue's own clock, advanced by the waits of the stop and of tipd.
    """
    unit = disconnect(root)
    dcp = (root / 'drivers/gpu/drm/apple/dcp.c').read_text()
    extra = block(dcp, dcp.index('static int dcp_external_start_locked('))
    # Without a retry of its own, a deferred stop of a CRTC that is off waits.
    retry = 'static void dcp_external_stop_retry('
    extra += '\n' + (block(dcp, dcp.index(retry)) if retry in dcp else
                      retry + 'struct work_struct *work) { (void)work; }')

    def swap(old, new):
        nonlocal unit
        assert unit.count(old) == 1, old
        unit = unit.replace(old, new)

    swap('static int iomfb_queue_settle(struct apple_dcp *d, int t)\n'
         '{ (void)d; (void)t; settles++; return settle_error; }',
         '/* Milliseconds since the firmware accepted the dropped present. */\n'
         'static int now, retire_at, crash_at, after_power_error;\n'
         'static bool pending, crashed, powered;\n'
         'static int iomfb_queue_settle(struct apple_dcp *d, int t)\n'
         '{ (void)d; settles++; if (settle_error) return settle_error;\n'
         ' if (powered) { powered = false; if (after_power_error) return after_power_error; }\n'
         ' if (pending && retire_at >= 0 && now + t >= retire_at) {\n'
         '  if (now < retire_at) now = retire_at;\n'
         '  pending = false;\n'
         ' }\n'
         ' if (pending && now + t >= crash_at) { if (now < crash_at) now = crash_at; crashed = true; }\n'
         ' if (crashed) return -EIO;\n'
         ' if (pending) { now += t; return -ETIMEDOUT; }\n'
         ' return 0; }')
    swap('static int iomfb_external_power_h17p(struct apple_dcp *d, bool on)\n'
         '{ (void)d; assert(!on); powers++; return power_error; }',
         'static int iomfb_external_power_h17p(struct apple_dcp *d, bool on)\n'
         '{ (void)d; if (on) { power_ons++; return 0; }\n'
         ' assert(!pending); powers++; powered = !power_error; return power_error; }')
    swap('static int settle_error,', 'static int power_ons, settle_error,')
    # The H17P branch of dcp_typec_route_prepare(), which quiesce-before-safe
    # runs for real inside typec_mux_set().
    swap('static int typec_set_mode(void *p, int s)\n'
         '{ (void)p; assert(s == TYPEC_STATE_SAFE); safes++; return safe_error; }',
         'static int phy_safes;\n'
         'static int typec_set_mode(void *p, int s)\n'
         '{ int r; (void)p; assert(s == TYPEC_STATE_SAFE); safes++;\n'
         ' if (display.external_error) return display.external_error;\n'
         ' if (display.external_cable || !display.external_stopped || display.dptxport[0].connected) {\n'
         '  r = dcp_external_disconnect(&display, true); if (r) return r; }\n'
         ' phy_safes++; return 0; }')
    swap('int main(void)\n{', 'static int __attribute__((unused)) prior_main(void)\n{')
    tests = r'''
static struct platform_device device = { .data = &display };
/* The dock has left; the firmware accepted a present it will not complete. */
static void left(int retire)
{
 init(); now = 0; retire_at = retire; crash_at = 10000; after_power_error = 0;
 pending = true; crashed = powered = false; phy_safes = power_ons = 0;
}
/* tipd's revalidation of the cable after its debounce, as resume_work. */
static bool revalidate(void)
{
 now += CD321X_DEBOUNCE_DELAY_MS;
 if (!cd321x_pm_begin_read(&port.pm)) return false;
 cd321x_pm_snapshot_ready(&port.pm); cd321x_update_work(&port.update_work.work);
 return true;
}
/* Nothing of the session has been released, and nothing was sent. */
static void owned(void)
{
 CHECK(!display.external_stopped && display.dptxport[0].connected);
 CHECK(display.pipe_enabled_h17p && !display.typec_crtc_off);
 CHECK(display.iomfb.presentation_paused && !display.external_running);
 CHECK(powers == 0 && releases == 0 && phy_safes == 0);
}
int main(void)
{
 /*
  * The capture: tipd's out-of-band disconnect and then its SAFE stop the
  * session while the dropped present is in flight.  Each settle times out
  * after 500 ms, before the power-off is sent: not latched.  The watchdog
  * retires the present, and tipd's next revalidation stops the session and
  * reaches the PHY.
  */
 left(1500);
 cd321x_update_work(&port.update_work.work);
 CHECK(safes == 1 && settles == 2 && now == 1000);
 CHECK(!display.external_error && !display.external_cable && !sink.connected);
 owned();
 CHECK(port.pm.phase == CD321X_PM_REVALIDATE && !port.state_valid);
 CHECK(revalidate());
 CHECK(safes == 2 && phy_safes == 1 && powers == 1 && releases == 1);
 CHECK(!display.external_error && display.external_stopped);
 CHECK(!display.dptxport[0].connected && !display.pipe_enabled_h17p && display.typec_crtc_off);
 CHECK(port.state_valid && port.pm.phase == CD321X_PM_RUNNING);
 /* The next plug connects. */
 CHECK(dcp_dptx_connect_oob(&device, 0) == 0);
 CHECK(display.dptxport[0].connected && display.external_cable && !display.external_error);
 printf("case captured complete\n");

 /* The watchdog retires the present during the retry's settle. */
 left(1900);
 cd321x_update_work(&port.update_work.work);
 CHECK(!display.external_error); owned();
 CHECK(revalidate() && phy_safes == 1 && display.external_stopped && now == 1900);
 printf("case retired-during-retry complete\n");

 /*
  * Nothing retires the present.  The stop is retried within tipd's budget
  * and the session stays owned throughout; once the transaction timeout
  * declares the coprocessor crashed, the stop latches and the next plug is
  * refused: the protected case.
  */
 left(-1);
 cd321x_update_work(&port.update_work.work);
 while (revalidate())
  ;
 CHECK(safes == 1 + CD321X_RESUME_ATTEMPTS && port.pm.phase == CD321X_PM_STALE);
 CHECK(!display.external_error); owned();
 now = 12000;
 CHECK(cd321x_pm_event(&port.pm) && revalidate());
 CHECK(display.external_error == -EIO); owned();
 CHECK(dcp_dptx_connect_oob(&device, 0) == -EIO && raw_links == 0);
 printf("case never-retired complete\n");

 /* A settle after the power-off was sent still latches and holds. */
 left(0); pending = false; after_power_error = -ETIMEDOUT;
 cd321x_update_work(&port.update_work.work);
 CHECK(powers == 1 && display.external_error == -ETIMEDOUT);
 CHECK(display.dptxport[0].connected && display.pipe_enabled_h17p && !display.external_stopped);
 CHECK(revalidate() && phy_safes == 0 && powers == 1 && releases == 0);
 printf("case after-power-off complete\n");

 /* A crashed or stopped queue is no proof that DMA stopped: latched. */
 left(1000); settle_error = -EIO;
 cd321x_update_work(&port.update_work.work);
 CHECK(display.external_error == -EIO); settle_error = 0;
 CHECK(revalidate() && phy_safes == 0 && powers == 0);
 printf("case crashed-queue complete\n");

 /* The same deferral for a CRTC switched off on the same cable. */
 left(1000);
 CHECK(dcp_external_disconnect(&display, false) == -ETIMEDOUT);
 CHECK(!display.external_error && display.external_cable); owned();
 now = 1000;
 CHECK(dcp_external_disconnect(&display, false) == 0 && display.external_stopped && powers == 1);
 printf("case crtc-off complete\n");

 /* Nothing else retries a CRTC that is off: the stop retries itself, bounded. */
 left(1000);
 CHECK(dcp_external_disconnect(&display, false) == -ETIMEDOUT);
 CHECK(display.external_stop_deferred && display.external_stop_retry_wq.work.pending);
 now = 1000; display.external_stop_retry_wq.work.pending = false;
 dcp_external_stop_retry(&display.external_stop_retry_wq.work);
 CHECK(display.external_stopped && !display.external_stop_deferred && powers == 1);
 CHECK(!display.external_stop_retry_wq.work.pending && !display.external_stop_retries);
 left(-1); crash_at = 1 << 30;
 for (int i = 0; i <= DCP_EXTERNAL_STOP_RETRIES; i++) {
  display.external_stop_retry_wq.work.pending = false;
  dcp_external_stop_retry(&display.external_stop_retry_wq.work);
  if (!i) CHECK(dcp_external_disconnect(&display, false) == -ETIMEDOUT);
 }
 CHECK(!display.external_stop_retry_wq.work.pending && !display.external_error); owned();
 printf("case stop-retry complete\n");

 /*
  * The CRTC is enabled again on the same cable before any stop went
  * through: the pipe was never powered off, so it is resumed, not powered
  * on a second time.
  */
 left(1000);
 CHECK(dcp_external_disconnect(&display, false) == -ETIMEDOUT); owned();
 CHECK(dcp_external_start_locked(&display) == 0);
 CHECK(power_ons == 0 && powers == 0 && display.external_running);
 CHECK(!display.iomfb.presentation_paused && !display.external_stop_deferred);
 CHECK(display.pipe_enabled_h17p && display.dptxport[0].connected);
 /* Once the cable is gone, the deferred session is not resumed. */
 left(1000);
 CHECK(dcp_external_disconnect(&display, true) == -ETIMEDOUT);
 CHECK(dcp_external_start_locked(&display) == -ENODEV && power_ons == 0); owned();
 printf("case enable-after-deferral complete\n");

 printf("%d assertions, %d failures\n", checks, failures); return !!failures;
}
'''
    return unit + extra + '\n' + tests

def teardown(root):

    files = {n: (root / f).read_text() for n, f in {
        'atc': 'drivers/phy/apple/atc.c',
        'dp': 'drivers/phy/apple/atc-j700-dp.h',
        'tunnel': 'drivers/phy/apple/atc-tunnel.h',
        'phy': 'drivers/phy/phy-core.c',
        'core': 'drivers/usb/dwc3/core.c',
        'apple': 'drivers/usb/dwc3/dwc3-apple.c',
        'state': 'drivers/usb/dwc3/dwc3-apple-state.h',
    }.items()}


    def fn(n, name):
        s = files[n]
        normalized = n == 'atc' and name == 'atcphy_mux_set' and 'static int atcphy_mux_set_locked(' in s
        if normalized:
            return atc_mux_without_pm(s)
        m = re.search(r'^(?:static [^\n]*\b|(?:int|void) )' + name + r'\([^;{}]*\)\s*\{', s, re.M)
        assert m, (n, name)
        result = block(s, m.start())
        if n == 'atc' and name == 'atcphy_usb3_set_mode':
            result = atc_set_mode_prototypes(s) + result
        return result

    decls = []
    for name in ('atcphy_generation', 'atcphy_lane_mode', 'atcphy_pipehandler_state', 'atcphy_mode', 'atcphy_dp_link_rate'):
        decls.append(block(files['atc'], files['atc'].index('enum ' + name + ' {')) + ';')
    for name in ('atcphy_mode_configuration', 'atcphy_hw', 'atcphy_dp_link_rate_configuration'):
        decls.append(block(files['atc'], files['atc'].index('struct ' + name + ' {')) + ';')
    decls.append(block(files['state'], files['state'].index('enum dwc3_apple_state {')) + ';')
    # The glue's PM sleep epoch, for its syscore helper, role switch and the model struct.
    phase = 'enum dwc3_apple_sleep_phase {'
    phase_src = files['state'] if phase in files['state'] else files['apple']
    decls.append(block(phase_src, phase_src.index(phase)) + ';' if phase in phase_src
                 else 'enum dwc3_apple_sleep_phase { DWC3_APPLE_SLEEP_IDLE, DWC3_APPLE_SLEEP_PREPARING };')
    role = 'static inline enum dwc3_apple_state dwc3_apple_state_for_role('
    if role in files['state']:
        decls.append(block(files['state'], files['state'].index(role)))
    start = files['atc'].index('static const struct {\n\tconst struct atcphy_mode_configuration normal;')
    end = files['atc'].index('\n};', start) + 3
    decls.append(files['atc'][start:end])
    start = files['atc'].index('static const struct atcphy_dp_link_rate_configuration dp_lr_config[]')
    end = files['atc'].index('\n};', start) + 3
    decls.append(files['atc'][start:end])

    names = {
        'atc': ('atcphy_pipehandler_lock_timeout', 'atcphy_pipehandler_lock', 'atcphy_pipehandler_lock_live', 'atcphy_pipehandler_unlock',
                'atcphy_pipehandler_check', 'atcphy_pipehandler_set_mux',
                'atcphy_clear_nonselected_phy_reset',
                'atcphy_configure_pipehandler_usb3_host_t8103',
                'atcphy_configure_pipehandler_usb3_host_t8122',
                'atcphy_configure_pipehandler_usb3', 'atcphy_configure_pipehandler_usb4',
                'atcphy_enable_dummy_phy', 'atcphy_pipe_live', 'atcphy_needs_dummy_phy', 'atcphy_configure_pipehandler_dummy',
                'atcphy_configure_pipehandler', 'atcphy_park_live_t8103_pipehandler',
                'atcphy_park_pipehandler',
                'atcphy_get_mode_config', 'atcphy_dp_configure',
                'j700_field_update', 'j700_aux_disable', 'atcphy_disable_dp_aux',
                'atcphy_power_off', 'atcphy_power_on', *ATC_POST_TUNABLE, 'atcphy_configure', 'atcphy_forget_common_state', 'atcphy_restore_after_pd_off',
                'atcphy_usb2_init', 'atcphy_usb3_power_off',
                'atcphy_usb3_route', 'atcphy_usb3_set_mode', 'atcphy_usb2_power_off',
                '_atcphy_dwc3_reset_assert', 'atcphy_dwc3_reset_assert', 'atcphy_mux_set'),
        'phy': ('phy_init', 'phy_exit', 'phy_reset', 'phy_power_on', 'phy_power_off'),
        'core': ('dwc3_phy_power_on', 'dwc3_phy_power_off', 'dwc3_phy_exit', 'dwc3_core_exit'),
        'apple': ('dwc3_apple_syscore', 'dwc3_apple_host_before_core_init', 'dwc3_apple_core_stop', 'dwc3_apple_core_init', 'dwc3_apple_core_start',
                  'dwc3_apple_init', 'dwc3_apple_exit', 'dwc3_usb_role_switch_set'),
    }
    names['core'] = ('dwc3_phy_power_on', 'dwc3_phy_power_off', 'dwc3_phy_exit',
                     'dwc3_core_exit_after_phy_power_off', 'dwc3_core_exit',
                     'dwc3_core_remove_common', 'dwc3_core_remove', 'dwc3_core_remove_no_shutdown')
    names['atc'] += ('atcphy_dwc3_reset_deassert',)
    if atc_restore_helpers(files['atc']):
        # A USB2-only PHY is brought back as at probe after its domain was off.
        at = names['atc'].index('atcphy_restore_after_pd_off')
        names['atc'] = names['atc'][:at] + ('atcphy_setup_pipehandler',) + names['atc'][at:]
    names['atc'] = tuple(name for name in names['atc'] if name not in ('atcphy_get_mode_config', 'j700_field_update'))
    names = {n: tuple(name for name in group if re.search(r'^(?:static [^\n]*\b|(?:int|void) )' + name + r'\(', files[n], re.M))
             for n, group in names.items()}
    context = (fn('atc', 'core_read32') + '\n' + fn('atc', 'atcphy_get_mode_config') + '\n' + fn('atc', 'j700_field_update') + '\n' + files['dp'][files['dp'].index('/* Masks are the union'):files['dp'].index('/* Retry only the idle operations')])
    functions = atc_cio_helpers(files['atc']) + atc_cfg_helpers(files['atc']) + '\n\n'.join(fn(n, name) for n, group in names.items() for name in group)
    definitions = []
    lines = iter((files['atc'] + '\n' + files['tunnel']).splitlines())
    for line in lines:
        if not line.startswith('#define '):
            continue
        definition = [line]
        while definition[-1].endswith('\\'):
            definition.append(next(lines))
        definitions.append('\n'.join(definition))
    definitions = '\n'.join(definitions)
    here = Path(__file__).resolve().parent
    fallback = '' if 'dwc3_core_remove_no_shutdown' in names['core'] else '#define dwc3_core_remove_no_shutdown dwc3_core_remove\n'
    unit = ((here / 'dwc3/prefix.c').read_text() + '\n' + definitions + '\n' +
            '\n'.join(decls) + '\n' + (here / 'dwc3/mocks.c').read_text() + '\n' +
            context + '\n' + functions + '\n' + fallback + (here / 'dwc3/cases.c').read_text())
    return unit

def profile(root):

    base = root / "drivers/gpu/drm/apple"
    source = (base / "dcp.c").read_text()


    def block(marker):
        start = source.index(marker)
        opening = source.index("{", start)
        end, depth = opening + 1, 1
        while depth:
            depth += (source[end] == "{") - (source[end] == "}")
            end += 1
        return source[start:end]


    clock = source[source.index("static const struct resource t8140_firmware_clock"):
                   source.index("static const struct apple_dcp_hw_data apple_dcp_hw_t8140 =")]
    profiles = clock + "\n" + "\n".join(block(marker) + ";" for marker in (
        "static const struct apple_dcp_hw_data apple_dcp_hw_t8140 =",
        "static const struct apple_dcp_hw_data apple_dcp_hw_t8140_external =",
        "static const struct apple_dcp_hw_data apple_dcp_hw_t8140_dcpext_v27 =",
    ))
    admission = block("static int dcp_get_disp_regs(")
    headers = "\n".join(line for name in ("dcp-external-bw.h", "dcp-link.h")
                        for line in (base / name).read_text().splitlines()
                        if not line.startswith("#include"))
    # Header inline helpers this unit does not call are unused, as in a header.
    headers = headers.replace("static inline ", "static inline __attribute__((unused)) ")
    prefix = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
typedef uint32_t u32; typedef uint64_t u64;
typedef uint32_t __le32; typedef uint64_t __le64;
/* dcp-link.h also carries the T6030 14.7 DCPLink transport encoders. */
typedef uint8_t u8; typedef uint16_t u16;
#define le64_to_cpu(v) (v)
#define BIT_ULL(n) (1ULL << (n))
#define GENMASK_ULL(h, l) ((~0ULL >> (63 - (h))) & (~0ULL << (l)))
#define FIELD_GET(m, v) ((__typeof__(m))(((v) & (m)) >> __builtin_ctzll(m)))
#define FIELD_PREP(m, v) (((__typeof__(m))(v) << __builtin_ctzll(m)) & (m))
#define check_add_overflow(a, b, d) __builtin_add_overflow(a, b, d)
#define is_power_of_2(n) ((n) != 0 && (((n) & ((n) - 1)) == 0))
#define U16_MAX UINT16_MAX
#define __packed __attribute__((packed))
#undef static_assert
#define static_assert(condition, ...) _Static_assert(condition, "wire layout")
#define le32_to_cpu(v) (v)
#define cpu_to_le32(v) (v)
#define cpu_to_le64(v) (v)
#define IORESOURCE_MEM 1
#define MAX_DISP_REGISTERS 7
/* Model only the disp-N resource names that this fixture provides. */
static int format_disp_name(char *out, size_t size, const char *format, int index)
{
    assert(!strcmp(format, "disp-%d"));
    assert(index >= 0 && index < MAX_DISP_REGISTERS);
    return snprintf(out, size, "disp-%d", (u8)index);
}
#define snprintf format_disp_name
#define DCP_FIRMWARE_H17P 3
#define DCP_FIRMWARE_V_27_0 4
#define DCP_IOMFB_METHODS_H17P_EXTERNAL 2
#define DCP_V27_VARIANT_H17P 1
#define DCP_V27_VARIANT_NONE 2
#define DPTX_ENDPOINT_V2 0x2c
#define DPAVSERV_ENDPOINT_V2 0x2a
#define DEFINE_RES_MEM(s,n) { .start=(s), .end=(s)+(n)-1 }
#define resource_size(r) ((r)->end-(r)->start+1)
struct resource { u64 start,end; };
struct device_node { bool named; unsigned count; };
struct device { struct device_node *of_node; };
struct platform_device { struct device dev; int num_resources; struct resource resources[10]; };
#define to_platform_device(d) ((struct platform_device *)(d))
/* Resource-profile tests carry, but never dereference, the sleep layout. */
static const unsigned dcp_s2r_t8140;
static const unsigned dcp_s2r_t8140_ext;
struct apple_dcp_hw_data {
    const void *s2r_layout;
    unsigned num_dptx_ports; bool adopt_live_session;
    u8 dptx_endpoint, dpavserv_endpoint;
    bool dptx_controller;
    int iomfb_method_profile,firmware_compat,v27_variant;
    const struct resource *firmware_clock;
    u32 firmware_display_windows,firmware_scratch,firmware_request;
    bool s2r,s2r_ext,s2r_no_secure_port,sink_metadata_edid,fw27_no_clock_ids,ext_failsafe,external_processor,supports_interchange,surface_element_geometry;
};
struct apple_dcp {
    struct device *dev; struct apple_dcp_hw_data hw;
    struct resource *disp_registers[10],disp_bw_scratch_res,disp_bw_doorbell_res;
    u32 disp_bw_scratch_index,disp_bw_scratch_offset,disp_bw_doorbell_index,nr_disp_registers;
    u64 disp_firmware_base[MAX_DISP_REGISTERS];
};
#define IS_ALIGNED(x, a) (((x) & ((a) - 1)) == 0)
#define U64_MAX UINT64_MAX
static bool of_property_present(struct device_node *n,const char *name)
{ return !strcmp(name,"reg-names") && n->named; }
/* Firmware-physical windows follow the pmgr scratch lookup, which fails here. */
static int of_property_count_u64_elems(struct device_node *n,const char *name)
{ (void)n;(void)name;assert(!"firmware-physical-regs outside the T8140 profiles");return -EINVAL; }
static int of_property_read_u64_array(struct device_node *n,const char *name,u64 *v,unsigned count)
{ (void)n;(void)name;(void)v;(void)count;assert(!"firmware-physical-regs outside the T8140 profiles");return -EINVAL; }
static int of_property_count_strings(struct device_node *n,const char *name)
{ assert(!strcmp(name,"reg-names"));return n->count+1; }
static int of_property_read_string_index(struct device_node *n,const char *name,int i,const char **v)
{
    static const char *names[]={"coproc","disp-0","disp-1","disp-2","disp-3","disp-4","disp-5"};
    assert(!strcmp(name,"reg-names"));if(i<0 || (unsigned)i>n->count)return -EINVAL;
    *v=names[i];return 0;
}
static struct resource *platform_get_resource(struct platform_device *p,int type,int i)
{ assert(type==IORESOURCE_MEM);return i>=1 && i<p->num_resources?&p->resources[i-1]:NULL; }
static struct resource *platform_get_resource_byname(struct platform_device *p,int type,const char *name)
{ int i=-1;assert(sscanf(name,"disp-%d",&i)==1);return platform_get_resource(p,type,i+1); }
static int dcp_get_bw_scratch_reg(struct apple_dcp *p,u32 count) { (void)p;(void)count;return -ENOENT; }
static int dcp_get_bw_doorbell_reg(struct apple_dcp *p,u32 count) { (void)p;(void)count;return -ENOENT; }
'''
    tests = r'''
static struct platform_device provider;
static struct device_node node;
static struct apple_dcp d;
static void reset(bool external,bool named)
{
    node=(struct device_node){.named=named,.count=5};
    provider=(struct platform_device){.dev.of_node=&node,.num_resources=6};
    for(unsigned i=0;i<5;i++)provider.resources[i]=(struct resource)DEFINE_RES_MEM(0x1000ULL*i,0x1000);
    provider.resources[4]=t8140_firmware_clock;
    d=(struct apple_dcp){.dev=&provider.dev,.hw=external?apple_dcp_hw_t8140_external:apple_dcp_hw_t8140};
}
int main(void)
{
    const u32 fw[]={26,6,2},unknown[]={0,0,0};
    assert(apple_dcp_external_bw_valid(0xbc000,0x28000,0x70000));
    assert(!apple_dcp_external_bw_valid(0xbc000,0x28002,0x70000));
    struct apple_dcp_h17p_clock_request clock={.clock_id=APPLE_DCP_H17P_CLOCK_ID_154};u64 rate;
    assert(!apple_dcp_h17p_clock_rate(&clock,123,456,&rate) && rate==123);
    assert(apple_dcp_external_firmware_supported(fw,3,fw,3));
    assert(!apple_dcp_external_firmware_supported(NULL,3,fw,3));
    assert(!apple_dcp_external_firmware_supported(fw,3,NULL,3));
    assert(!apple_dcp_external_firmware_supported(unknown,3,fw,3));
    assert(apple_dcp_hw_t8140.num_dptx_ports==0 && apple_dcp_hw_t8140.adopt_live_session);
    assert(apple_dcp_hw_t8140.firmware_display_windows==5);
    assert(apple_dcp_hw_t8140.firmware_scratch==0x20000 && apple_dcp_hw_t8140.firmware_request==0x68000);
    assert(apple_dcp_hw_t8140_external.num_dptx_ports==1 && !apple_dcp_hw_t8140_external.adopt_live_session);
    assert(apple_dcp_hw_t8140_external.firmware_display_windows==4);
    assert(apple_dcp_hw_t8140_external.firmware_scratch==0x28000 && apple_dcp_hw_t8140_external.firmware_request==0x70000);
    assert(apple_dcp_hw_t8140_dcpext_v27.external_processor && apple_dcp_hw_t8140_dcpext_v27.num_dptx_ports==1 && apple_dcp_hw_t8140_dcpext_v27.adopt_live_session);
    assert(apple_dcp_hw_t8140_dcpext_v27.firmware_display_windows==4);
    assert(apple_dcp_hw_t8140_dcpext_v27.dptx_endpoint == DPTX_ENDPOINT_V2);
    assert(apple_dcp_hw_t8140_dcpext_v27.dpavserv_endpoint == DPAVSERV_ENDPOINT_V2);
    assert(apple_dcp_hw_t8140_dcpext_v27.dptx_controller);
    assert(apple_dcp_hw_t8140_dcpext_v27.firmware_scratch==0x28000 && apple_dcp_hw_t8140_dcpext_v27.firmware_request==0x70000);
    for(unsigned named=0;named<2;named++) {
        reset(true,named);assert(dcp_get_disp_regs(&d)==0);
        assert(d.nr_disp_registers==5 && d.disp_bw_scratch_index==4);
        assert(d.disp_bw_scratch_res.start+d.disp_bw_scratch_offset==0x302828000ULL);
        assert(d.disp_bw_doorbell_res.start==0x302870000ULL && resource_size(&d.disp_bw_doorbell_res)==4);
        struct apple_dcp_h17p_rt_bw_request request={0};struct apple_dcp_h17p_rt_bw_reply reply;
        assert(!apple_dcp_h17p_rt_bw_encode_reply(&request,&reply,d.disp_bw_scratch_res.start+d.disp_bw_scratch_offset,d.disp_bw_doorbell_res.start));
        assert(reply.config.scratch==0x302828000ULL && reply.config.clock_request==0x302870000ULL && !reply.status);
        request.config_null=1;assert(apple_dcp_h17p_rt_bw_encode_reply(&request,&reply,0,0)==-EINVAL);
        reset(true,named);d.hw=apple_dcp_hw_t8140_dcpext_v27;assert(dcp_get_disp_regs(&d)==0);
        assert(d.nr_disp_registers==5 && d.disp_bw_scratch_index==4);
        assert(d.disp_bw_scratch_res.start+d.disp_bw_scratch_offset==0x302828000ULL);
        assert(d.disp_bw_doorbell_res.start==0x302870000ULL && resource_size(&d.disp_bw_doorbell_res)==4);
        reset(true,named);d.hw=apple_dcp_hw_t8140_dcpext_v27;provider.resources[4].start+=4;assert(dcp_get_disp_regs(&d)==-EINVAL);
        reset(true,named);d.hw=apple_dcp_hw_t8140_dcpext_v27;node.count=4;provider.num_resources=5;assert(dcp_get_disp_regs(&d)==-EINVAL);
        reset(false,named);assert(dcp_get_disp_regs(&d)==0 && d.nr_disp_registers==6);
        assert(d.disp_bw_scratch_offset==0x20000 && d.disp_bw_doorbell_res.start==0x302868000ULL);
        reset(true,named);provider.resources[4].start+=4;assert(dcp_get_disp_regs(&d)==-EINVAL);
        reset(true,named);provider.resources[4].end-=4;assert(dcp_get_disp_regs(&d)==-EINVAL);
        reset(true,named);node.count=4;provider.num_resources=5;assert(dcp_get_disp_regs(&d)==-EINVAL);
        reset(true,named);d.hw.firmware_scratch=0xbc000;assert(dcp_get_disp_regs(&d)==-EINVAL);
        reset(true,named);d.hw.firmware_request=0xbc000;assert(dcp_get_disp_regs(&d)==-EINVAL);
        reset(true,named);d.hw.firmware_display_windows=0;assert(dcp_get_disp_regs(&d)==-EINVAL);
    }
    puts("PASS: actual internal/external profiles, resource admission and D003 bandwidth reply");
}
'''
    return prefix + headers + "\n" + profiles + admission + tests

def firmware(root):

    source = (root / "drivers/gpu/drm/apple/iomfb_h17p.c").read_text()
    body = source[source.index("struct dcp_h17p_provider_request {"):
                  source.index("static bool trampoline_luma_span_h17p")]
    prefix = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint32_t __le32;
#define __packed __attribute__((packed))
#undef static_assert
#define static_assert(cond) _Static_assert(cond, "")
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define sizeof_field(t, f) sizeof(((t *)0)->f)
#define le32_to_cpu(x) (x)
#define cpu_to_le32(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define DCP_IOMFB_METHODS_H17G 1
#define DCP_IOMFB_METHODS_H17P_EXTERNAL 2
#define trace_iomfb_callback(d, t, n) ((void)(d), (void)(t))
#define dev_err(...) ((void)0)
#define dev_warn_once(...) ((void)0)
#define dev_info_once(...) ((void)0)
struct device_node { bool internal, external, present; int length; };
struct device { struct device_node *of_node; };
struct apple_dcp { struct { int iomfb_method_profile; } hw; struct device *dev; bool crashed; };
static bool j700 = true;
static bool of_machine_is_compatible(const char *name)
{
	assert(!strcmp(name, "apple,j700"));
	return j700;
}
static bool of_device_is_compatible(struct device_node *n, const char *name)
{
	return (!strcmp(name, "apple,t8140-dcp") && n->internal) ||
	       (!strcmp(name, "apple,t8140-dcpext") && n->external);
}
static bool of_property_present(struct device_node *n, const char *name)
{
	(void)name;
	return n->present;
}
static int of_property_count_u8_elems(struct device_node *n, const char *name)
{
	(void)name;
	return n->present ? n->length : -EINVAL;
}
static int of_property_read_u8_array(struct device_node *n, const char *name, void *p, unsigned int len)
{
	(void)n; (void)name;
	memset(p, 0x5a, len);
	return 0;
}
static const void *memchr_inv(const void *p, int value, size_t size)
{
	const u8 *b = p;
	for (size_t i = 0; i < size; i++)
		if (b[i] != value)
			return b + i;
	return NULL;
}
'''
    suffix = r'''
int main(void)
{
	struct device_node node = { .external = true };
	struct device dev = { .of_node = &node };
	struct apple_dcp dcp = { .dev = &dev, .hw.iomfb_method_profile = 2 };
	struct dcp_h17p_provider_request req = { .scope = { 'V', 'O', 'R', 'P' }, .capacity = 0xc00 };
	struct dcp_h17p_provider_reply reply;
	unsigned int cases = 0;
	for (unsigned int i = 0; i < ARRAY_SIZE(provider_properties); i++) {
		memset(&reply, 0xff, sizeof(reply));
		strcpy(req.name, provider_properties[i].name);
		assert(trampoline_provider_property_h17p(&dcp, 400, &reply, &req));
		assert(!dcp.crashed && reply.length == provider_properties[i].length);
		if (reply.length)
			assert(!memcmp(reply.data, provider_properties[i].legacy_data, reply.length));
		cases++;
	}
	strcpy(req.name, "power-lut-data-x");
	j700 = false;
	assert(!trampoline_provider_property_h17p(&dcp, 400, &reply, &req) && dcp.crashed);
	j700 = true; dcp.crashed = false; dcp.hw.iomfb_method_profile = 3;
	assert(!trampoline_provider_property_h17p(&dcp, 400, &reply, &req) && dcp.crashed);
	node.external = false; node.internal = true; dcp.crashed = false;
	assert(trampoline_provider_property_h17p(&dcp, 400, &reply, &req) && !dcp.crashed);
	node.internal = false; node.external = true; node.present = true; node.length = 3;
	dcp.hw.iomfb_method_profile = 2; dcp.crashed = false;
	assert(!trampoline_provider_property_h17p(&dcp, 400, &reply, &req) && dcp.crashed);
	node.length = 4; dcp.crashed = false;
	assert(trampoline_provider_property_h17p(&dcp, 400, &reply, &req) && !dcp.crashed);
	assert(reply.length == 4 && reply.data[0] == 0x5a);
	strcpy(req.name, "unqualified-property");
	assert(!trampoline_provider_property_h17p(&dcp, 400, &reply, &req));
	printf("PASS %u provider payloads and scope/length rejection cases\n", cases);
	return 0;
}
'''
    return prefix + body + suffix

def readiness(root):

    dcp = (root / 'drivers/gpu/drm/apple/dcp.c').read_text()
    drm = (root / 'drivers/gpu/drm/apple/apple_drv.c').read_text()


    def function(source, marker):
        start = source.index(marker)
        opening = source.index('{', start)
        end, depth = opening + 1, 1
        while depth:
            depth += (source[end] == '{') - (source[end] == '}')
            end += 1
        return source[start:end]


    # This slice is the production probe's publication boundary, including its
    # failure exits and prepared-before-component_add ordering, not a copied model.
    # The T8122 dcpext wrapper moved the pipe's probe into dcp_platform_probe_pipe().
    probe = function(dcp, 'static int dcp_platform_probe_pipe(' if 'static int dcp_platform_probe_pipe(' in dcp
                     else 'static int dcp_platform_probe(')
    publish_marker = '\tif (dcp_is_retained_external(dcp)) {' if 'dcp_is_retained_external(dcp)' in probe else '\tif (dcp->hw.iomfb_method_profile ==\n\t    DCP_IOMFB_METHODS_H17P_EXTERNAL) {'
    publish = probe[probe.rindex(publish_marker):]
    # Which processor must come up before the boot framebuffer is taken over.
    header = root / 'drivers/gpu/drm/apple/apple_boot_display.h'
    boot_display = ''
    if header.exists():
        text = header.read_text()
        boot_display = text[text.index('enum apple_boot_display_class {'):text.rindex('#endif')]
    production = '\n'.join((
        function(dcp, 'bool dcp_h17p_external_supported('),
        function(dcp, 'bool dcp_h17p_external_v27(') if 'bool dcp_h17p_external_v27(' in dcp else '',
        function(dcp, 'bool dcp_h17p_external_ready('),
        # A failed T8122 dcpext stays bound without a pipeline; none fails here.
        apple_function(root, 'dcp_ext_unusable'),
        function(drm, 'static bool apple_dcp_usable('),
        function(drm, 'static int add_dcp_components('),
        boot_display,
        # The processors start concurrently: this work queue mock runs each
        # start when it is queued, on whichever queue the driver names, and
        # flush_work() has nothing left to wait for.
        ('#include <stddef.h>\n'
         'static void (*queued_start_fn)(struct work_struct *);\n'
         '#define INIT_WORK_ONSTACK(w, f) ((void)(w), queued_start_fn = (f))\n'
         'static bool queue_start_work(struct work_struct *work)\n'
         '{ queued_start_fn(work); return true; }\n'
         '#define queue_work(wq, w) queue_start_work(w)\n'
         '#define flush_work(w) ((void)(w))\n'
         '#define destroy_work_on_stack(w) ((void)(w))\n'
         '#ifndef container_of\n'
         '#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))\n'
         '#endif\n'
         + function(drm, 'struct apple_dcp_start_work {') + ';\n'
         + function(drm, 'static void apple_dcp_start_fn('))
        if 'static void apple_dcp_start_fn(' in drm else '',
        function(drm, 'static int apple_drm_init_dcp('),
        'static int publish_provider(struct platform_device *pdev, struct apple_dcp *dcp)\n'
        '{\n\tstruct device *dev = &pdev->dev;\n\tint ret;\n'
        # Type-C route registration, earlier in probe, succeeded here.
        + ('\tbool routes_failed = false;\n' if 'routes_failed' in publish else '') + publish,
    ))
    prefix = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
typedef uint32_t u32;
typedef uint64_t u64;
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define IS_ENABLED(x) 0
#define MAX_COPROCESSORS 4
#define DL_FLAG_AUTOREMOVE_SUPPLIER 0
#define DCP_IOMFB_METHODS_H17P_EXTERNAL 2
#define dev_warn(...) ((void)0)
#define dev_err(...) ((void)0)
#define max(a, b) ((a) > (b) ? (a) : (b))
#define DRM_MODE_CONNECTOR_DisplayPort 10
#define DRM_MODE_CONNECTOR_HDMIA 11
#define DRM_MODE_CONNECTOR_eDP 14
#define DRM_MODE_CONNECTOR_USB 20
#define component_compare_of 0
#define apple_dcp_id_tbl 0
static int dcp_comp_ops;
struct device_node { bool available, external, phys; unsigned int index; u32 firmware[3], compat[3]; int firmware_cells, compat_cells; };
struct device { struct device_node *of_node; void *data; };
struct platform_device { struct device dev; bool bound, registered; };
/* The native T6030 14.7 backend is never selected in these scenarios. */
enum dcp_firmware_version { DCP_FIRMWARE_UNKNOWN, DCP_FIRMWARE_V_14_7, DCP_FIRMWARE_V_14_7_TEMPLATE, DCP_FIRMWARE_V_26_6 };
struct work_struct { int unused; };
struct apple_dcp {
    bool external_prepared, quiescing, crashed, external_native, ext_dead;
    enum dcp_firmware_version fw_compat;
    struct { int iomfb_method_profile; unsigned int ready_timeout_ms; } hw;
    struct work_struct external_audio_work;
};
/* This readiness fixture has no AV owner or native audio initializer. */
static void av_audiosrv_quiesce(struct apple_dcp *d)
{ assert(!d->external_native); }
static void disable_work_sync(struct work_struct *work)
{ (void)work; assert(!"native audio work in a J700 readiness scenario"); }
static void __attribute__((unused)) iomfb_v14_7_remove(struct apple_dcp *d)
{ (void)d; assert(!"14.7 backend on a non-14.7 DCP"); }
/* Nor the J613 26.6 backend. */
static void __attribute__((unused)) iomfb_v26_6_unbind(struct apple_dcp *d)
{ (void)d; assert(!"26.6 backend on a non-26.6 DCP"); }
/* No node here is a T6030 dcpext, so no native external processor. */
struct device_node;
static bool __attribute__((unused)) dcp_t6030_ext_native(const struct device_node *n)
{ (void)n; assert(!"T6030 dcpext in a J700 scenario"); return false; }
static int __attribute__((unused)) iomfb_v14_7_external_prepare(struct apple_dcp *d)
{ (void)d; assert(!"T6030 external processor in a J700 scenario"); return -ENODEV; }
/* Nor a T6041 dcpext. */
static bool __attribute__((unused)) dcp_t6041_ext_enabled(void)
{ assert(!"T6041 dcpext in a J700 scenario"); return false; }
/* Nor a T8132 processor of either backend. */
static bool __attribute__((unused)) apple_t8132_firmware_path(void)
{ assert(!"T8132 DCP in a J700 scenario"); return false; }
static bool __attribute__((unused)) apple_t8132_dcp_m4_ready(const struct device_node *n)
{ (void)n; assert(!"T8132 DCP in a J700 scenario"); return false; }
static bool __attribute__((unused)) apple_t8132_dcpext_m4_ready(const struct device_node *n)
{ (void)n; assert(!"T8132 dcpext in a J700 scenario"); return false; }
static bool __attribute__((unused)) apple_t8132_dcpext_v27_2(const struct device_node *n)
{ (void)n; assert(!"T8132 dcpext in a J700 scenario"); return false; }
static bool __attribute__((unused)) apple_t8132_dcp_v27_2(const struct device_node *n)
{ (void)n; assert(!"T8132 DCP in a J700 scenario"); return false; }
static void __attribute__((unused)) iomfb_v14_7_external_refuse(struct apple_dcp *d, const char *why)
{ (void)d; (void)why; assert(!"T6030 external processor in a J700 scenario"); }
struct drm_device { int unused; };
struct drm_encoder { int unused; };
/* Not a J713: production registers no T8132 external outputs and returns 0. */
static int __attribute__((unused)) t8132_ext_drm_init(struct drm_device *drm) { (void)drm; return 0; }
struct apple_drm_private { struct drm_device drm; };
struct component_match { bool includes[2]; };
static struct device_node nodes[2];
static struct platform_device devices[2];
static struct apple_dcp dcps[2];
static struct apple_drm_private priv;
static struct device master = { .data = &priv };
static struct component_match matches;
static bool machine_supported, absent_external;
static unsigned int references, released, node_puts, probes[2], bind_attempts, disables;
static unsigned int start_report_flushes;
static int preflight_error, external_probe_error, bind_result;
static void apple_drm_flush_start_reports(struct drm_device *drm)
{
    assert(drm == &priv.drm);
    start_report_flushes++;
}
/* The J700 readiness scenarios do not have a J713 panel. */
#ifndef iomfb_is_m4
static bool iomfb_is_m4(struct apple_dcp *dcp) { (void)dcp; return false; }
#endif
static void try_bind(void);
/* The board must not enter into admission: any call fails the test. */
static __attribute__((unused)) bool of_machine_is_compatible(const char *s)
{ (void)s; assert(false); return machine_supported; }
static int of_property_read_variable_u32_array(struct device_node *n,const char *s,u32 *v,int min,int max)
{
    assert(min==3 && max==3);
    bool fw=!strcmp(s,"apple,firmware-version");
    assert(fw || !strcmp(s,"apple,firmware-compat"));
    int count=fw?n->firmware_cells:n->compat_cells;
    if(count!=3) return -EINVAL;
    memcpy(v,fw?n->firmware:n->compat,3*sizeof(*v)); return count;
}
static bool of_device_is_available(struct device_node *n) { return n->available; }
static bool of_device_is_compatible(struct device_node *n, const char *s)
{
    return n->external && (!strcmp(s, "apple,t8140-dcpext") || !strcmp(s, "apple,dcpext"));
}
static bool of_property_present(struct device_node *n, const char *s)
{
    if (!strcmp(s, "hdmi-hpd-gpios"))
        return false; /* No pipeline here has a fixed HDMI output. */
    assert(!strcmp(s, "phys")); return n->phys;
}
#define for_each_matching_node(np, table) \
    for (unsigned int node_i = 0; node_i < 2 && ((np) = &nodes[node_i]); node_i++)
#define for_each_endpoint_of_node(np, endpoint) \
    for ((endpoint) = NULL; (endpoint) != NULL; (endpoint) = NULL)
static struct device_node *of_graph_get_remote_port_parent(struct device_node *n)
{ return n; }
static void of_node_put(struct device_node *n) { (void)n; node_puts++; }
static struct platform_device *of_find_device_by_node(struct device_node *n)
{
    if (n->external && absent_external)
        return NULL;
    references++;
    return &devices[n->index];
}
static void *platform_get_drvdata(struct platform_device *p) { return p->dev.data; }
static void *dev_get_drvdata(struct device *d) { return d->data; }
static void put_device(struct device *d) { (void)d; released++; }
/* Deliberately provided: using this during synchronous bind is a regression. */
#define device_is_bound(dev) (devices[(dev)->of_node->index].bound)
static void drm_of_component_match_add(struct device *d, struct component_match **m,
                                       int compare, struct device_node *n)
{ (void)d; (void)compare; *m = &matches; matches.includes[n->index] = true; }
static void device_link_add(struct device *a, struct device *b, int flags)
{ (void)a; (void)b; (void)flags; }
static int apple_probe_per_dcp(struct device *d, struct drm_device *drm,
                              struct platform_device *p, int index, bool external,
                              struct drm_encoder **encoder, u32 *mask)
{
    (void)d; (void)drm; (void)index; (void)encoder; (void)mask;
    assert(external == p->dev.of_node->external);
    probes[p->dev.of_node->index]++;
    return external ? external_probe_error : 0;
}
static int apple_probe_typec_ports(struct drm_device *d, struct platform_device **p,
                                  u32 *masks, int count)
{ (void)d; (void)p; (void)masks; (void)count; return 0; }
/* The internal processor drives the panel; the J700 dcpext is Type-C. */
static int start_error[2], ready_error[2], starts[2], waits[2];
static int dcp_get_connector_type(struct platform_device *p)
{ return p->dev.of_node->external ? DRM_MODE_CONNECTOR_USB : DRM_MODE_CONNECTOR_eDP; }
static int dcp_start(struct platform_device *p)
{ starts[p->dev.of_node->index]++; return start_error[p->dev.of_node->index]; }
static int dcp_wait_ready(struct platform_device *p, u64 timeout)
{ (void)timeout; waits[p->dev.of_node->index]++; return ready_error[p->dev.of_node->index]; }
static u64 get_jiffies_64(void) { return 0; }
static u64 msecs_to_jiffies(unsigned int ms) { return ms; }
static bool time_after_eq64(u64 a, u64 b) { return a >= b; }
static int dcp_comp_bind(struct device *d, void *master_data, void *data)
{ (void)d; (void)master_data; (void)data; return preflight_error; }
#define scnprintf snprintf
struct dcp_method_entry { int dummy; };
enum { DCP_V27_VARIANT_H17P = 1 };
static const struct dcp_method_entry h17p_v27_methods_stub = { 1 };
static const struct dcp_method_entry *iomfb_v27_variant_methods(const char *compat, int variant)
{
    return (variant == DCP_V27_VARIANT_H17P && !strcmp(compat, "27.2.0")) ?
        &h17p_v27_methods_stub : NULL;
}
static bool iomfb_v27_missing_method(const struct dcp_method_entry *m, unsigned int *missing)
{
    *missing = m ? 0 : 1;
    return !m;
}
static bool dcp_is_retained_external(struct apple_dcp *dcp)
{
    return dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_H17P_EXTERNAL;
}
static void dcp_disable_typec_work(struct apple_dcp *d, bool quiesce)
{ disables++; d->quiescing = quiesce; }
static int component_add(struct device *d, const void *ops)
{
    (void)ops;
    struct platform_device *p = &devices[d->of_node->index];
    assert(!p->bound);
    p->registered = true;
    try_bind(); /* Linux component_add may bind the master before probe returns. */
    return 0;
}
'''
    suffix = r'''
static void try_bind(void)
{
    for (unsigned int i = 0; i < 2; i++)
        if (matches.includes[i] && !devices[i].registered)
            return;
    bind_attempts++;
    bind_result = apple_drm_init_dcp(&master);
}
static void initial(bool supported_firmware)
{
    memset(nodes, 0, sizeof(nodes));
    memset(devices, 0, sizeof(devices));
    memset(dcps, 0, sizeof(dcps));
    memset(&matches, 0, sizeof(matches));
    memset(probes, 0, sizeof(probes));
    memset(start_error, 0, sizeof(start_error));
    memset(ready_error, 0, sizeof(ready_error));
    memset(starts, 0, sizeof(starts));
    memset(waits, 0, sizeof(waits));
    for (unsigned int i = 0; i < 2; i++) {
        nodes[i] = (struct device_node){ .available = true, .external = i == 1, .index = i };
        devices[i].dev = (struct device){ .of_node = &nodes[i], .data = &dcps[i] };
    }
    dcps[1].hw.iomfb_method_profile = DCP_IOMFB_METHODS_H17P_EXTERNAL;
    devices[0].registered = devices[0].bound = true;
    machine_supported = true;
    nodes[1].firmware_cells=nodes[1].compat_cells=3;
    if(supported_firmware) {
        u32 version[]={26,6,2};
        memcpy(nodes[1].firmware,version,sizeof(version));
        memcpy(nodes[1].compat,version,sizeof(version));
    }
    absent_external = false;
    references = released = node_puts = bind_attempts = disables = 0;
    start_report_flushes = 0;
    preflight_error = external_probe_error = bind_result = 0;
}
static int match_providers(void)
{
    struct component_match *match = NULL;
    return add_dcp_components(&master, &match);
}
int main(void)
{
    assert(apple_dcp_external_bw_valid(0xbc000,0x28000,0x70000));
    assert(apple_dcp_external_clock_window(0x302800000ULL,0xbc000,0x302800000ULL,0xbc000));
    /* No command line state: the exact firmware selects the external profile. */
    initial(true); assert(dcp_h17p_external_supported(&nodes[1]));
    /* The board does not: the same node and firmware on any machine. */
    machine_supported=false;
    assert(dcp_h17p_external_supported(&nodes[1]));
    for(unsigned i=0;i<3;i++) {
        initial(true); nodes[1].firmware[i]++;
        assert(!dcp_h17p_external_supported(&nodes[1]) && match_providers()==1);
        initial(true); nodes[1].compat[i]++;
        assert(!dcp_h17p_external_supported(&nodes[1]) && match_providers()==1);
    }
    for(int count=-1;count<=5;count++) if(count!=3) {
        initial(true); nodes[1].firmware_cells=count;
        assert(!dcp_h17p_external_supported(&nodes[1]));
        initial(true); nodes[1].compat_cells=count;
        assert(!dcp_h17p_external_supported(&nodes[1]));
    }

    /* Unknown external firmware preserves the normal internal provider. */
    initial(false);
    assert(match_providers() == 1 && matches.includes[0] && !matches.includes[1]);
    assert(!dcp_h17p_external_ready(&nodes[1]) && references == 0);
    try_bind();
    assert(bind_attempts == 1 && bind_result == 0 && probes[0] == 1 && !probes[1]);
    assert(start_report_flushes == 1);

    /* Firmware 27.2.0 with a complete H17P table is admitted; 27.3.0 without one is rejected. */
    initial(false);
    {
        u32 v27_2[] = {27, 2, 0};
        memcpy(nodes[1].firmware, v27_2, sizeof(v27_2));
        memcpy(nodes[1].compat, v27_2, sizeof(v27_2));
    }
    assert(dcp_h17p_external_v27(&nodes[1]) && match_providers() == 2 && matches.includes[1]);
    initial(false);
    {
        u32 v27_3[] = {27, 3, 0};
        memcpy(nodes[1].firmware, v27_3, sizeof(v27_3));
        memcpy(nodes[1].compat, v27_3, sizeof(v27_3));
    }
    assert(!dcp_h17p_external_v27(&nodes[1]) && match_providers() == 1 && !matches.includes[1]);

    /* Delayed external provider remains in the match; the master must wait. */
    initial(true);
    assert(match_providers() == 2 && matches.includes[1]);
    try_bind();
    assert(bind_attempts == 0 && !probes[0] && !probes[1]);
    assert(start_report_flushes == 0);
    /* Last provider is prepared, but driver core bound is still false here. */
    assert(publish_provider(&devices[1], &dcps[1]) == 0);
    assert(dcps[1].external_prepared && !devices[1].bound);
    assert(bind_attempts == 1 && bind_result == 0 && probes[0] == 1 && probes[1] == 1);
    assert(start_report_flushes == 1);
    devices[1].bound = true;

    /* Permanent preflight failure cannot silently drop a requested provider. */
    initial(true);
    assert(match_providers() == 2);
    preflight_error = -EIO;
    assert(publish_provider(&devices[1], &dcps[1]) == -EIO);
    assert(!devices[1].registered && !dcps[1].external_prepared && disables == 1);
    try_bind();
    assert(matches.includes[1] && bind_attempts == 0 && !probes[0]);

    /* An unavailable DT node is excluded; a matched but absent device is fatal. */
    initial(true);
    nodes[1].available = false;
    assert(!apple_dcp_usable(&nodes[1]) && match_providers() == 1);
    initial(true);
    absent_external = true;
    assert(match_providers() == 2);
    assert(apple_drm_init_dcp(&master) == -ENODEV && !probes[1]);

    /* Readiness rejects every unavailable provider state and releases lookup refs. */
    for (unsigned int state = 0; state < 4; state++) {
        initial(true);
        dcps[1].external_prepared = true;
        if (state == 0) devices[1].dev.data = NULL;
        if (state == 1) dcps[1].external_prepared = false;
        if (state == 2) dcps[1].quiescing = true;
        if (state == 3) dcps[1].crashed = true;
        assert(!dcp_h17p_external_ready(&nodes[1]));
        assert(references == 1 && released == 1);
        assert(apple_drm_init_dcp(&master) == -ENODEV && !probes[1]);
    }
    initial(true);
    dcps[1].external_prepared = true;
    external_probe_error = -EIO;
    assert(apple_drm_init_dcp(&master) == -EIO);
    assert(probes[1] == 1 && node_puts == 1);

    /* The panel's processor must come up before the boot framebuffer goes. */
    for (unsigned int failure = 0; failure < 2; failure++) {
        initial(true);
        dcps[1].external_prepared = true;
        if (failure) start_error[0] = -EIO; else ready_error[0] = -ETIMEDOUT;
        assert(apple_drm_init_dcp(&master) == -ENODEV);
        assert(start_report_flushes == 0);
        /* A processor that did not start is not waited for. */
        assert(starts[0] == 1 && waits[0] == (int)!failure && waits[1] == 1);
    }
    /* A failed external processor alone leaves the panel's take-over alone. */
    initial(true);
    dcps[1].external_prepared = true;
    ready_error[1] = -ETIMEDOUT;
    assert(apple_drm_init_dcp(&master) == 0);
    assert(start_report_flushes == 1);
    initial(true);
    dcps[1].external_prepared = true;
    start_error[1] = -EIO;
    assert(apple_drm_init_dcp(&master) == 0 && waits[1] == 0);
    assert(start_report_flushes == 1);
    puts("PASS: automatic hardware/firmware matching, delayed/preflight-failed providers, synchronous publication, readiness rejection, boot framebuffer kept without the panel processor");
    return 0;
}
'''

    header = (root / 'drivers/gpu/drm/apple/dcp-external-bw.h').read_text().replace('#include <linux/types.h>', '')
    return prefix + header + production + suffix

def vrr(root):

    source = (root / 'drivers/gpu/drm/apple/dcp.c').read_text()
    start = source.index('int dcp_crtc_atomic_check(')
    opening = source.index('{', start)
    end, depth = opening + 1, 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    check = source[start:end]
    prefix = r"""
#undef NDEBUG
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <errno.h>
#define DCP_IOMFB_METHODS_H17P_EXTERNAL 2
#define READ_ONCE(x) (x)
#define dev_dbg(...) ((void)0)
#ifndef dev_info
#define dev_info(...) ((void)0)
#endif
struct apple_connector { bool connected; };
/* The native T6030 14.7 backend is never selected in these scenarios. */
enum dcp_firmware_version { DCP_FIRMWARE_UNKNOWN, DCP_FIRMWARE_V_12_3, DCP_FIRMWARE_V_13_5,
    DCP_FIRMWARE_V_14_7, DCP_FIRMWARE_V_14_7_TEMPLATE, DCP_FIRMWARE_V_26_6,
    DCP_FIRMWARE_V_26_6_DESKTOP, DCP_FIRMWARE_V_27_0 };
struct apple_dcp {
    bool crashed, external, external_native, quiescing, main_display, panel, iomfb_template_pq;
    bool vrr_enabled, vrr_failed, fw27_vrr_live;
    int peer_check; /* what the firmware 27 paired-timing check answers */
    unsigned int nr_typec_routes;
    enum dcp_firmware_version fw_compat;
    struct { int iomfb_method_profile; } hw;
    struct { bool valid; } mode_state;
    struct apple_connector *connector;
    void *dev;
};
struct platform_device { struct apple_dcp *data; };
struct drm_crtc { struct platform_device *dcp; void *primary; };
struct drm_display_mode { int unused; };
struct drm_crtc_state { bool enable, vrr_enabled, modeset, mode_changed, color_mgmt_changed; struct drm_display_mode mode; void *ctm, *degamma_lut, *gamma_lut; unsigned plane_mask; };
/* mainline 7.2 renamed struct drm_atomic_state to struct drm_atomic_commit */
struct drm_atomic_commit { struct drm_crtc_state crtc, old_crtc; bool no_old_crtc; };
#define to_apple_crtc(x) (x)
#define platform_get_drvdata(x) ((x)->data)
static struct drm_crtc_state *drm_atomic_get_new_crtc_state(
    struct drm_atomic_commit *s, struct drm_crtc *c)
{ (void)c; return &s->crtc; }
/* Count comparisons against the old CRTC state. */
static unsigned int old_state_lookups;
static struct drm_crtc_state * __attribute__((unused)) drm_atomic_get_old_crtc_state(
    struct drm_atomic_commit *s, struct drm_crtc *c)
{ (void)c; old_state_lookups++; return s->no_old_crtc ? NULL : &s->old_crtc; }
static bool drm_atomic_crtc_needs_modeset(struct drm_crtc_state *s)
{ return s->modeset; }
static int __attribute__((unused)) iomfb_v14_7_atomic_check(struct apple_dcp *d,
    struct drm_crtc *c, struct drm_atomic_commit *s)
{ (void)d; (void)c; (void)s; assert(!"14.7 backend on a non-14.7 DCP"); return -EINVAL; }
static int __attribute__((unused)) iomfb_v26_6_atomic_check(struct apple_dcp *d,
    struct drm_crtc *c, struct drm_atomic_commit *s)
{ (void)d; (void)c; (void)s; assert(!"26.6 backend on a non-26.6 DCP"); return -EINVAL; }
/* These commits carry no HDR metadata: an SDR signal is always accepted. */
static int dcp_crtc_check_hdr(struct apple_dcp *d, struct drm_crtc *c,
    struct drm_atomic_commit *s)
{ (void)d; (void)c; (void)s; return 0; }
static bool iomfb_is_m4(struct apple_dcp *d) { (void)d; return false; }
static bool __attribute__((unused)) dcp_notch_mode_known(struct apple_dcp *d,
    const struct drm_display_mode *m) { (void)d; (void)m; assert(false); return false; }
static bool dcp_has_panel(struct apple_dcp *d) { return d->panel; }
/* The panels that take VRR_ENABLED live, as production decides. */
VRR_LIVE_HELPERS/* The firmware 27 paired-timing check (dcp-peer-runtime-v27.inc) runs on firmware 27 only. */
static unsigned int peer_checks;
static int dcp_peer_check_v27(struct apple_dcp *d, struct drm_atomic_commit *s,
    struct drm_crtc_state *c)
{ (void)s; (void)c; assert(d->fw_compat == DCP_FIRMWARE_V_27_0); peer_checks++; return d->peer_check; }
static int iomfb_m4_error(struct apple_dcp *d) { (void)d; assert(false); return -ENODEV; }
static bool iomfb_m4_has_ctm(struct apple_dcp *d) { (void)d; assert(false); return false; }
static int iomfb_m4_get_mode(struct apple_dcp *d,struct drm_display_mode *m)
{ (void)d; (void)m; assert(false); return -ENODEV; }
static unsigned drm_plane_mask(void *p) { (void)p; assert(false); return 0; }
static bool __attribute__((unused)) drm_mode_equal(const struct drm_display_mode *a,const struct drm_display_mode *b)
{ (void)a; (void)b; assert(false); return false; }
/* These commits change no colour management, so no gamma table is sized. */
static int __attribute__((unused)) drm_color_lut_size(const void *blob)
{ (void)blob; assert(!"gamma LUT without a colour-management change"); return 0; }
static unsigned int __attribute__((unused)) dcp_gamma_lut_size(struct platform_device *p)
{ (void)p; assert(!"gamma LUT without a colour-management change"); return 0; }
/* Route-follow is for Type-C displays; this DCP has no Type-C routes. */
static bool __attribute__((unused)) typec_follow_crtc = true;
static const struct drm_display_mode * __attribute__((unused))
dcp_crtc_phys_mode(const struct drm_crtc_state *s) { return &s->mode; }
static int __attribute__((unused)) dcp_typec_follow_check(struct apple_dcp *d, struct drm_crtc *c,
    struct drm_atomic_commit *s, const struct drm_display_mode *m)
{ (void)d; (void)c; (void)s; (void)m; assert(!"route-follow without Type-C routes"); return -EINVAL; }
""" + apple_function(root, 'dcp_typec_follows_crtc')
    prefix = prefix.replace('VRR_LIVE_HELPERS', internal_inline(root, 'dcp_fw_vrr_live') +
                            internal_inline(root, 'dcp_vrr_live') +
                            internal_inline(root, 'dcp_vrr_reselects'), 1)
    suffix = r"""
int main(void)
{
    struct apple_connector connector = { .connected = true };
    struct apple_dcp dcp = { .connector = &connector };
    struct platform_device pdev = { .data = &dcp };
    struct drm_crtc crtc = { .dcp = &pdev };
    struct drm_atomic_commit state = {0};
    unsigned int cases = 0;
    /* Check initial modesets, plane-only commits and link recovery states. */
    for (unsigned int profile = 0; profile < 3; profile++)
    for (unsigned int valid = 0; valid < 2; valid++)
    for (unsigned int modeset = 0; modeset < 2; modeset++)
    for (unsigned int link = 0; link < 3; link++)
    for (unsigned int vrr = 0; vrr < 2; vrr++) {
        dcp.hw.iomfb_method_profile = profile;
        dcp.mode_state.valid = valid;
        state.crtc.modeset = modeset;
        state.crtc.enable = true;
        state.crtc.vrr_enabled = vrr;
        dcp.connector = link == 2 ? NULL : &connector;
        connector.connected = link == 1;
        int expected = profile == DCP_IOMFB_METHODS_H17P_EXTERNAL && vrr ? -EINVAL : 0;
        int actual = dcp_crtc_atomic_check(&crtc, &state);
        if (actual != expected) {
            fprintf(stderr, "profile=%u valid=%u modeset=%u link=%u vrr=%u: got %d expected %d\n",
                    profile, valid, modeset, link, vrr, actual, expected);
            return 1;
        }
        cases++;
    }
    /* No other firmware turns a VRR change into a mode set. */
    assert(!old_state_lookups && !state.crtc.mode_changed && !peer_checks);
DESKTOP_VRR
FW27_VRR    dcp.crashed = true;
    state.crtc.vrr_enabled = false;
    assert(dcp_crtc_atomic_check(&crtc, &state) == -EINVAL);
    printf("PASS: %u production atomic VRR admission cases and crashed-device rejection\n", cases);
    return 0;
}
"""
    # Desktop 26.6 takes VRR_ENABLED live on the panel (main display), with
    # the next frame: compositors toggle it in plain page flips, so there a
    # VRR_ENABLED change must never become a mode set.  The external
    # processors ignore a live minimum rate and still apply it with a mode set.
    desktop = r"""    dcp.fw_compat = DCP_FIRMWARE_V_26_6_DESKTOP;
    dcp.iomfb_template_pq = true;
    dcp.vrr_enabled = true;
    dcp.hw.iomfb_method_profile = 0;
    dcp.mode_state.valid = true;
    dcp.connector = &connector;
    connector.connected = true;
    state.crtc.modeset = false;
    for (unsigned int panel = 0; panel < 2; panel++)
    for (unsigned int enable = 0; enable < 2; enable++)
    for (unsigned int old_vrr = 0; old_vrr < 3; old_vrr++)
    for (unsigned int vrr = 0; vrr < 2; vrr++) {
        dcp.main_display = panel;
        dcp.panel = panel;
        state.crtc.enable = enable;
        state.crtc.vrr_enabled = vrr;
        state.crtc.mode_changed = false;
        state.no_old_crtc = old_vrr == 2;
        state.old_crtc.vrr_enabled = old_vrr == 1;
        assert(dcp_crtc_atomic_check(&crtc, &state) == 0);
        bool expected = !panel && enable && old_vrr != 2 && (old_vrr == 1) != vrr;
        if (state.crtc.mode_changed != expected) {
            fprintf(stderr, "desktop panel=%u enable=%u old_vrr=%u vrr=%u: mode_changed=%d expected %d\n",
                    panel, enable, old_vrr, vrr, state.crtc.mode_changed, expected);
            return 1;
        }
        cases++;
    }
    /* Adopted desktop 26.6 panel boot mode starts fixed (!dcp.vrr_enabled):
     * enabling VRR_ENABLED triggers one modeset to arm adaptive sync unless vrr_failed. */
    {
        dcp.main_display = true;
        dcp.panel = true;
        dcp.vrr_enabled = false;
        dcp.vrr_failed = false;
        state.crtc.enable = true;
        state.no_old_crtc = false;
        state.old_crtc.vrr_enabled = false;
        state.crtc.vrr_enabled = true;
        state.crtc.mode_changed = false;
        assert(dcp_crtc_atomic_check(&crtc, &state) == 0 && state.crtc.mode_changed);
        dcp.vrr_failed = true;
        state.crtc.mode_changed = false;
        assert(dcp_crtc_atomic_check(&crtc, &state) == 0 && !state.crtc.mode_changed);
        cases += 2;
    }
    /* The firmware 13.5 panel takes VRR_ENABLED live as well, and sets the
     * mode of every enable: a VRR_ENABLED change alone is never a mode set
     * there, armed or not (GDM enables VRR in its mode set, then Niri turns
     * it off in a page flip that does not allow one).  Its externals still
     * apply VRR_ENABLED with a mode set. */
    dcp.fw_compat = DCP_FIRMWARE_V_13_5;
    for (unsigned int panel = 0; panel < 2; panel++)
    for (unsigned int armed = 0; armed < 2; armed++)
    for (unsigned int failed = 0; failed < 2; failed++)
    for (unsigned int enable = 0; enable < 2; enable++)
    for (unsigned int old_vrr = 0; old_vrr < 3; old_vrr++)
    for (unsigned int vrr = 0; vrr < 2; vrr++) {
        dcp.main_display = panel;
        dcp.panel = panel;
        dcp.vrr_enabled = armed;
        dcp.vrr_failed = failed;
        state.crtc.enable = enable;
        state.crtc.vrr_enabled = vrr;
        state.crtc.mode_changed = false;
        state.no_old_crtc = old_vrr == 2;
        state.old_crtc.vrr_enabled = old_vrr == 1;
        assert(dcp_crtc_atomic_check(&crtc, &state) == 0);
        bool expected = !panel && enable && old_vrr != 2 && (old_vrr == 1) != vrr;
        if (state.crtc.mode_changed != expected) {
            fprintf(stderr, "13.5 panel=%u armed=%u failed=%u enable=%u old_vrr=%u vrr=%u: mode_changed=%d expected %d\n",
                    panel, armed, failed, enable, old_vrr, vrr, state.crtc.mode_changed, expected);
            return 1;
        }
        cases++;
    }
    dcp.main_display = false;
    dcp.panel = false;
    dcp.vrr_enabled = false;
    dcp.vrr_failed = false;
    dcp.iomfb_template_pq = false;
    dcp.fw_compat = DCP_FIRMWARE_UNKNOWN;
"""
    # An opted-in panel needs a mode set for the first enable on an
    # inherited fixed mode. Later toggles and failed panels stay live.
    # External outputs reselect with the frame. Check the peer in every case.
    fw27 = r"""    dcp.fw_compat = DCP_FIRMWARE_V_27_0;
    dcp.iomfb_template_pq = true;
    dcp.hw.iomfb_method_profile = 0;
    dcp.mode_state.valid = true;
    dcp.connector = &connector;
    connector.connected = true;
    state.crtc.modeset = false;
    for (unsigned int panel = 0; panel < 2; panel++)
    for (unsigned int opted_in = 0; opted_in < 2; opted_in++)
    for (unsigned int armed = 0; armed < 2; armed++)
    for (unsigned int failed = 0; failed < 2; failed++)
    for (unsigned int enable = 0; enable < 2; enable++)
    for (unsigned int old_vrr = 0; old_vrr < 3; old_vrr++)
    for (unsigned int vrr = 0; vrr < 2; vrr++)
    for (unsigned int refuse = 0; refuse < 2; refuse++) {
        dcp.main_display = panel;
        dcp.panel = panel;
        dcp.fw27_vrr_live = opted_in;
        dcp.vrr_enabled = armed;
        dcp.vrr_failed = failed;
        dcp.peer_check = refuse ? -EINVAL : 0;
        state.crtc.enable = enable;
        state.crtc.vrr_enabled = vrr;
        state.crtc.mode_changed = false;
        state.no_old_crtc = old_vrr == 2;
        state.old_crtc.vrr_enabled = old_vrr == 1;
        unsigned int checks = peer_checks;
        int actual = dcp_crtc_atomic_check(&crtc, &state);
        bool expected = panel && opted_in && enable && !armed && !failed &&
                        old_vrr == 0 && vrr;
        if (actual != (refuse ? -EINVAL : 0) || peer_checks != checks + 1 ||
            state.crtc.mode_changed != expected) {
            fprintf(stderr, "fw27 panel=%u opt_in=%u armed=%u failed=%u enable=%u old_vrr=%u vrr=%u refuse=%u: got %d mode_changed=%d expected %d\n",
                    panel, opted_in, armed, failed, enable, old_vrr, vrr, refuse,
                    actual, state.crtc.mode_changed, expected);
            return 1;
        }
        cases++;
    }
    dcp.main_display = false;
    dcp.panel = false;
    dcp.fw27_vrr_live = false;
    dcp.vrr_enabled = false;
    dcp.vrr_failed = false;
    dcp.peer_check = 0;
    dcp.fw_compat = DCP_FIRMWARE_UNKNOWN;
    /* Template-driven 12.3/13.5/14.7_tpl DCPs program VRR inside iomfb_modeset(). */
    const enum dcp_firmware_version tpl_fws[] = {
        DCP_FIRMWARE_V_12_3, DCP_FIRMWARE_V_13_5, DCP_FIRMWARE_V_14_7_TEMPLATE
    };
    dcp.iomfb_template_pq = true;
    for (unsigned int i = 0; i < 3; i++) {
        dcp.fw_compat = tpl_fws[i];
        state.crtc.enable = true;
        state.crtc.vrr_enabled = true;
        state.crtc.mode_changed = false;
        state.no_old_crtc = false;
        state.old_crtc.vrr_enabled = false;
        assert(dcp_crtc_atomic_check(&crtc, &state) == 0 && state.crtc.mode_changed);
        state.crtc.mode_changed = false;
        state.old_crtc.vrr_enabled = true;
        assert(dcp_crtc_atomic_check(&crtc, &state) == 0 && !state.crtc.mode_changed);
        cases += 2;
    }
    dcp.iomfb_template_pq = false;
    dcp.fw_compat = DCP_FIRMWARE_UNKNOWN;
"""
    return prefix + check + suffix.replace('DESKTOP_VRR', desktop, 1).replace('FW27_VRR', fw27, 1)


def power_reply(root):
    """Actual external power callback validation with host completion/refcount mocks."""
    source = (root / 'drivers/gpu/drm/apple/iomfb_h17p.c').read_text()
    production = block(source, 'struct dcp_external_power_cookie {') + ';\n'
    production += block(source, 'static void iomfb_external_power_complete(')
    production += block(source, 'static bool iomfb_external_reply_size(')
    prefix = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
/* Darwin has no EREMOTEIO; this synthetic status is never passed to libc. */
#ifndef EREMOTEIO
#define EREMOTEIO 121
#endif
typedef uint32_t u32; typedef uint64_t u64;
#define WRITE_ONCE(p,v) ((p)=(v))
#define container_of(p,t,m) ((t *)((char *)(p)-offsetof(t,m)))
struct completion { bool done; };
struct kref { unsigned count; };
struct dcp_wait_cookie { struct kref refcount; struct completion done; u32 status; };
struct dcp_packet_header { char tag[4]; u32 in_len,out_len; };
struct dcp_set_power_state_req_h17p { u64 unklong; u32 unkint; unsigned char null,padding[3]; } __attribute__((packed));
struct dcp_set_power_state_resp { u32 unknown,ret; } __attribute__((packed));
struct apple_dcp { int unused; };
static unsigned released;
static u64 get_unaligned_le64(const void *p) { u64 v; memcpy(&v,p,sizeof(v)); return v; }
static void complete(struct completion *c) { assert(!c->done); c->done=true; }
static void release_wait_cookie(struct kref *r) { assert(!r->count); released++; }
static void kref_put(struct kref *r,void (*release)(struct kref *))
{ assert(r->count); if (!--r->count) release(r); }
"""
    controls = r"""
int main(void)
{
    struct apple_dcp d={};
    struct { struct dcp_packet_header h; struct dcp_set_power_state_req_h17p q; unsigned char reply[8]; } packet={};
    for(unsigned on=0;on<2;on++) {
        const u64 replies[]={0,1,0x123400000000ULL};
        for(unsigned i=0;i<3;i++) {
            packet.h.in_len=sizeof(packet.q);packet.h.out_len=sizeof(packet.reply);memcpy(packet.reply,&replies[i],sizeof(packet.reply));
            struct dcp_external_power_cookie c={.on=on,.wait.refcount.count=2};
            assert(iomfb_external_reply_size(&packet.reply,sizeof(packet.q),sizeof(packet.reply)));
            iomfb_external_power_complete(&d,&packet.reply,&c);
            assert(c.wait.done.done && c.wait.refcount.count==1);
            assert((int)c.wait.status==(replies[i]==on?0:-EREMOTEIO));
            kref_put(&c.wait.refcount,release_wait_cookie);
        }
    }
    for(unsigned fault=0;fault<3;fault++) {
        packet.h.in_len=sizeof(packet.q);packet.h.out_len=sizeof(packet.reply);
        void *out=&packet.reply;
        if(fault==0) out=NULL;
        if(fault==1) packet.h.in_len--;
        if(fault==2) packet.h.out_len--;
        struct dcp_external_power_cookie c={.wait.refcount.count=2};
        assert(!iomfb_external_reply_size(out,sizeof(packet.q),sizeof(packet.reply)));
        iomfb_external_power_complete(&d,out,&c);
        assert(c.wait.done.done && c.wait.refcount.count==1 && (int)c.wait.status==-EPROTO);
        kref_put(&c.wait.refcount,release_wait_cookie);
    }
    assert(released==9);
    puts("PASS: actual exact ON/OFF echoes, nonzero status and null/truncated reply rejection preserve callback completion and references");
}
"""
    return prefix + production + controls


def dispatcher(root):
    source = (root / "drivers/gpu/drm/apple/iomfb.c").read_text()
    start = source.index("static bool dcp_external_zero_reply(")
    end = source.index("static void dcpep_handle_ack(", start)
    prefix = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x,v) ((x)=(v))
#define DCP_FIRMWARE_H17P 1
#define DCP_FIRMWARE_V_26_6_DESKTOP 5
#define DCP_FIRMWARE_V_27_0 6
#define DCP_IOMFB_METHODS_H17P_EXTERNAL 2
#define DCP_IOMFB_METHODS_H17G 3
#define DCP_MAX_CALL_DEPTH 8
#define IOMFB_MAX_CB 600
#define DCP_PACKET_ALIGNMENT 64
#define ALIGN(n, a) (((n) + (a) - 1) & ~((a) - 1))
#define dcp_trace_panel_setter(...) ((void)0)
#define dev_err(...) ((void)dev)
#define dev_info(...) ((void)dev)
#define dev_warn(...) ((void)dev)
enum dcp_context_id { DCP_CONTEXT_CB = 0, DCP_CONTEXT_ASYNC = 3 };
struct device_node { bool external; };
struct device { struct device_node *of_node; };
struct dcp_packet_header { char tag[4]; u32 in_len, out_len; };
struct dcp_channel { unsigned depth; void *output[8]; unsigned end[8]; u8 *cb_shadow; void *cb_reply[8]; u32 cb_reply_len[8]; bool command[8]; };
#define DCP_CB_AREA 0x8000
#define DCP_CB_TAIL 0x2000
#define DCP_CB_FRAME_SIZE (DCP_CB_AREA + DCP_CB_TAIL)
/* Each call depth has a private record and its tail. */
static struct dcp_channel *dcp_shadowed(struct dcp_channel *ch)
{ static u8 buf[DCP_MAX_CALL_DEPTH * DCP_CB_FRAME_SIZE]; if (!ch->cb_shadow) ch->cb_shadow = buf; return ch; }
struct apple_dcp {
    struct { int iomfb_method_profile; } hw;
    struct device *dev;
    int fw_compat;
    bool crashed;
    bool (**cb_handlers)(struct apple_dcp *, int, void *, void *);
    unsigned long unknown_callbacks[16];
    int start_done;
    struct {bool modeset_active,modeset_callback_error;} *desktop;
    struct dcp_channel channel;
};
static bool machine;
static unsigned acks, case_tag;
static struct dcp_channel *dcp_get_channel(struct apple_dcp *d, enum dcp_context_id c)
{ (void)c; return dcp_shadowed(&d->channel); }
static int dcp_parse_tag(char *p) { (void)p; return case_tag; }
/* Neither the board nor the node decides the D134 reply any more. */
static __attribute__((unused)) bool of_machine_is_compatible(const char *n)
{ (void)n; return machine; }
static __attribute__((unused)) bool of_device_is_compatible(struct device_node *n, const char *s)
{ (void)s; return n->external; }
static bool iomfb_check_callback_h17p(struct apple_dcp *d, int t, u32 i, u32 o)
{ (void)d; (void)t; (void)i; (void)o; return true; }
/* Only handled callbacks are size-checked; this fixture registers none. */
static bool iomfb_v27_callback_size_valid(unsigned t, u32 i, u32 o)
{ (void)t; (void)i; (void)o; assert(false); return false; }
static bool iomfb_uses_queue(struct apple_dcp *d) { (void)d; return false; }
static bool test_and_set_bit(int t, unsigned long *b) { (void)t; (void)b; return false; }
static void complete(int *p) { *p = 1; }
static u8 dcp_push_depth(unsigned *d) { return (*d)++; }
/* As dcp_ack(): pop the callback frame and write its reply back once. */
static void dcp_ack(struct apple_dcp *d, enum dcp_context_id c)
{
    struct dcp_channel *ch = &d->channel; unsigned k;
    (void)c; acks++; k = --ch->depth;
    if (ch->cb_reply[k]) memcpy(ch->cb_reply[k], ch->output[k], ch->cb_reply_len[k]);
    ch->cb_reply[k] = 0;
}
"""
    suffix = r"""
int main(void)
{
    struct device_node node;
    struct device dev = { &node };
    bool (*handlers[IOMFB_MAX_CB])(struct apple_dcp *, int, void *, void *) = {};
    unsigned cases = 0;
    for (unsigned scope = 0; scope < 8; scope++)
    for (unsigned tag = 133; tag <= 135; tag++)
    for (unsigned context = 0; context < 8; context++)
    for (unsigned in = 0; in <= 8; in++)
    for (unsigned out = 0; out <= 8; out++) {
        struct apple_dcp d = {
            .dev = &dev, .fw_compat = 1,
            .cb_handlers = handlers, .hw.iomfb_method_profile = 2,
        };
        union { uint64_t align; unsigned char data[64]; } packet;
        struct dcp_packet_header *h = (void *)packet.data;
        memset(&packet, 0xa5, sizeof(packet));
        h->in_len = in; h->out_len = out;
        machine = scope & 1; node.external = scope & 2;
        if (!(scope & 4))
            d.hw.iomfb_method_profile = 0;
        case_tag = tag; acks = 0;
        dcpep_handle_cb(&d, context, h, sizeof(*h) + in + out, 0);
        /* Only the H17P external method profile (scope bit 2) decides. */
        bool accepted = (scope & 4) && tag == 134 && context == 3 && !in && out == 4;
        if (scope & 4) {
            assert(acks == accepted && d.crashed != accepted);
            for (unsigned i = 0; i < out; i++)
                assert(packet.data[sizeof(*h) + in + i] == (accepted ? 0 : 0xa5));
        } else {
            assert(acks == 1 && !d.crashed); /* Existing legacy behavior. */
        }
        assert(packet.data[sizeof(*h) + in + out] == 0xa5);
        cases++;
    }
    return cases != 15552;
}
"""

    desktop = (root / "drivers/gpu/drm/apple/iomfb_v26_6_desktop.c").read_text()
    checker = block(desktop, 'static bool iomfb_check_callback_exact_v26_6_desktop(')
    alias = '\n#define iomfb_check_callback_v26_6_desktop iomfb_check_callback_exact_v26_6_desktop\n'
    return prefix + checker + alias + source[start:end] + suffix
