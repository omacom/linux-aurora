#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""An unplugged Type-C display gives its CRTC back; one whose link is made anew keeps it."""
from pathlib import Path
import re
import subprocess
import tempfile
import sys

APPLE = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/apple'
src = {f: (APPLE / f).read_text()
       for f in ('apple_drv.c', 'dcp.c', 'dcp-fabric.c', 'dcp-relink.h', 'dcp-fabric-effects.h', 'iomfb.c')}


def function(f, name):
    """The definition of @name in @f, from its return type to its closing brace."""
    m = re.search(r'^(?:\w[\w \t*]*[ \t*])' + name + r'\([^;{]*\)\n\{.*?^\}\n', src[f], re.M | re.S)
    assert m, f'{name} not found in {f}'
    return m.group(0).replace('VISIBLE_IF_KUNIT ', '')


def mutate(f, old, new):
    assert src[f].count(old) == 1, (f, old)
    src[f] = src[f].replace(old, new)


if '--release-on-relink' in sys.argv:
    mutate('dcp.c', 'return dcp_dptx_drop_oob(pdev, port, false);',
           'return dcp_dptx_drop_oob(pdev, port, true);')
if '--keep-on-unplug' in sys.argv:
    mutate('dcp.c', 'return dcp_dptx_drop_oob(pdev, port, true);',
           'return dcp_dptx_drop_oob(pdev, port, false);')
if '--release-on-sleep' in sys.argv:
    mutate('dcp-fabric.c', '\t\tif (READ_ONCE(dcp_fabric_sleeping))\n', '\t\tif (false)\n')
if '--release-at-prepare' in sys.argv:
    mutate('dcp-fabric.c', '\t\tif (READ_ONCE(dcp_fabric_sleeping))\n',
           '\t\tif (pm_suspend_target_state != PM_SUSPEND_ON)\n')
if '--keep-after-sleep' in sys.argv:
    mutate('dcp-fabric.c', 'WRITE_ONCE(dcp_fabric_sleeping, false);', '')
if '--keep-on-safe' in sys.argv:
    # The call in the port's SAFE state: the first of the fabric's unplug calls.
    src['dcp-fabric.c'] = src['dcp-fabric.c'].replace('dcp_dptx_unplug_oob(', 'dcp_dptx_disconnect_oob(', 1)
if '--ignore-replug' in sys.argv:
    mutate('iomfb.c', "\t      READ_ONCE(dcp->typec_cable_connected)) && conn->state)",
           "\t      false) && conn->state)")

# Who ends a display (its CRTC is released) and who only its link. A new caller has to choose.
ENDS = {'apple_connector_oob_hotplug', 'dcp_typec_unplug', 'dcp_typec_route_prepare', 'dcp_typec_route_apply',
        'dcp_hybrid_work', 'dcp_tb_release_locked', 'dcp_typec_pipeline_changed'}
KEEPS = {'dcp_dptx_sink_irq', 'dcp_sink_irq_drop', 'dcp_link_recovery_work', 'dcp_typec_relink_work',
         'dcp_typec_move_starved_locked', 'dcp_typec_move_off_hybrid_locked',
         'dcp_rebalance_deactivate', 'dcp_tb_release_locked', 'dcp_typec_route_unregister',
         'dcp_fabric_sleep_release', 'dcp_fabric_hdmi_sleep_release', 'dcp_typec_test_link',
         'dcp_typec_clamshell_move'}
for f, text in src.items():
    starts = [(m.start(), m.group(1))
              for m in re.finditer(r'^\w[\w \t*]*?\b(\w+)\([^;{}]*\)\n\{', text, re.M)]
    for m in re.finditer(r'\bdcp_dptx_(unplug|disconnect)_oob\((?!struct)', text):
        if '*' in text[text.rfind('\n', 0, m.start()):m.start()]:
            continue        # a comment
        caller = [name for at, name in starts if at < m.start()][-1]
        caller = caller.replace('dcp_external_sink_irq', 'dcp_dptx_sink_irq')
        if caller not in (ENDS if m.group(1) == 'unplug' else KEEPS):
            print(f'FAIL line {text.count(chr(10), 0, m.start()) + 1} of {f}: {caller}() calls {m.group(0)}...)',
                  file=sys.stderr)
            sys.exit(1)

# The port drivers' notifiers take tunnels down at PREPARE: this one has to come first.
if not re.search(r'dcp_fabric_pm_nb = \{\s*\.notifier_call = dcp_fabric_pm_notify,\s*\.priority = INT_MAX,',
                 src['dcp-fabric.c']):
    print('FAIL line 0: dcp_fabric_pm_nb does not come first', file=sys.stderr)
    sys.exit(1)

# The sink IRQ handler was renamed; take the one this tree has.
sink_irq = 'dcp_dptx_sink_irq' if 'int dcp_dptx_sink_irq(' in src['dcp.c'] else 'dcp_external_sink_irq'
drop = [function('dcp.c', n) for n in ('dcp_dptx_drop_oob', 'dcp_dptx_disconnect_oob',
                                       'dcp_dptx_unplug_oob') if re.search(r'\b' + n + r'\(struct', src['dcp.c'])]
relink = re.sub(r'^#include.*\n', '', src['dcp-relink.h'], flags=re.M)

pre = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
typedef uint32_t u32;
typedef uint64_t u64;
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define guard(kind) (void)
#define scoped_guard(kind, lock) for (int once_ = ((void)(lock), 1); once_; once_ = 0)
#define spin_lock_irqsave(l, f) ((void)(l), (f) = 0)
#define spin_unlock_irqrestore(l, f) ((void)(l), (void)(f))
#define lockdep_assert_held(l) ((void)(l))
#define mutex_lock(l) ((void)(l))
#define mutex_unlock(l) ((void)(l))
#define time_before(a, b) ((long)((a) - (b)) < 0)
#define msecs_to_jiffies(ms) (ms)
#define jiffies 1000UL
#define dev_dbg(dev, ...) ((void)(dev))
#define dev_info(dev, ...) ((void)(dev))
#define dev_warn(dev, ...) ((void)(dev))
#define dev_err(dev, ...) ((void)(dev))
#define drm_dbg_kms(dev, ...) ((void)(dev))
#define atomic_read(v) (*(v))
#define atomic_set(v, n) (*(v) = (n))
#define reinit_completion(c) ((void)(c))
#define cancel_delayed_work(w) ((void)(w))
#define cancel_delayed_work_sync(w) ((void)(w))
#define VISIBLE_IF_KUNIT
#define KUNIT_STATIC_STUB_REDIRECT(...) ((void)0)
#define DCP_FIRMWARE_V_26_6_DESKTOP 266
#define DCP_FIRMWARE_V_27_0 270
#define DCP_TB_STICKY_MS 1
#define DPTX_RECONNECT_DELAY 1
enum { PM_SUSPEND_ON, PM_SUSPEND_TO_IDLE, PM_SUSPEND_MEM };
static int pm_suspend_target_state = PM_SUSPEND_ON;
enum { PM_HIBERNATION_PREPARE = 1, PM_POST_HIBERNATION, PM_SUSPEND_PREPARE, PM_POST_SUSPEND,
       PM_RESTORE_PREPARE, PM_POST_RESTORE };
#define NOTIFY_DONE 0
struct notifier_block { int unused; };
static bool dcp_fabric_sleeping;

struct device { int unused; };
struct apple_dcp;
struct platform_device { struct device dev; struct apple_dcp *dcp; };
struct work_struct { bool pending; };
struct delayed_work { struct work_struct work; };
struct mutex { int unused; };
struct drm_device { struct mutex master_mutex; void *master; };
struct drm_modeset_acquire_ctx { int unused; };
struct drm_crtc { int unused; };
struct drm_connector_state { struct drm_crtc *crtc; };
struct drm_connector {
	struct { int id; } base;
	const char *name;
	struct drm_device *dev;
	struct drm_connector_state *state;
};
struct drm_encoder { int unused; };
struct drm_mode_set { struct drm_crtc *crtc; };
enum drm_connector_status {
	connector_status_connected = 1, connector_status_disconnected, connector_status_unknown,
};
struct apple_connector {
	struct drm_connector base;
	bool connected, edid_invalidation_pending;
	struct platform_device *dcp;
	struct drm_encoder *port_encoder;
	struct work_struct hotplug_wq, bl_sync_wq, release_crtc_wq;
};
#define to_apple_connector(c) container_of(c, struct apple_connector, base)
struct apple_epic_service { int unused; };
struct dptx_port {
	struct apple_epic_service *service;
	bool enabled, connected, tile_hint;
	int linkcfg_completion;
};
''' + relink + r'''
struct apple_dcp {
	struct device *dev;
	struct platform_device *pdev;
	unsigned int fw_compat;
	struct apple_connector *connector, *typec_connector;
	struct dptx_port dptxport[2];
	struct mutex hpd_mutex, tb_lock;
	int relink_lock;
	struct dcp_relink_state relink;
	bool typec_cable_connected, typec_crtc_off, external_native, main_display;
	bool placeholder_retried, ext_backlight, dptx_tunnel, sleep_v27_torn, active;
	bool desktop_external, ext272_pipe_off;
	bool typec_reconnect_recovery, typec_work_enabled, typec_unplug_pending;
	u64 typec_generation, external_retries, tb_generation;
	u32 typec_unplugs, typec_reconnect_tries, link_recovery_tries;
	int modesets_done, link_recovery_snap, typec_iomfb_hpd_ready, mode_state;
	void *avep, *hdmi_hpd, *tb_dpin_ctx, *tb_dpin_set_active;
	void *dptxep;
	struct { bool ext_pipe_off; } *desktop;
	struct delayed_work typec_relink_wq, typec_dropped_wq, link_recovery_wq, typec_reconnect_wq;
	struct delayed_work placeholder_edid_wq, external_retry_wq;
};
#define to_delayed_work(w) container_of(w, struct delayed_work, work)
#define to_platform_device(d) container_of(d, struct platform_device, dev)
static struct apple_dcp *platform_get_drvdata(struct platform_device *p) { return p->dcp; }

static struct drm_device drm;
static struct drm_crtc crtc;
static struct drm_connector_state state;
static struct platform_device pdev;
static struct drm_encoder encoder;
static struct apple_epic_service service;
static struct apple_connector con, other;
static struct apple_dcp dcp;
static int releases, hotplugs, detaches, connects;

static void (*during_wait)(void);
static bool locks_busy;
static void apple_connector_release_crtc(struct work_struct *work);
/* The worker runs whenever the caller waits, unless another commit has the modeset locks. */
static void run_worker(void)
{
	if (locks_busy || !con.release_crtc_wq.pending)
		return;
	con.release_crtc_wq.pending = false;
	apple_connector_release_crtc(&con.release_crtc_wq);
}
static void wait_point(void)
{
	void (*cb)(void) = during_wait;

	run_worker();
	during_wait = NULL;
	if (cb)
		cb();
	run_worker();
}
static void msleep(unsigned int ms) { (void)ms; wait_point(); }
static void schedule_work(struct work_struct *w) { w->pending = true; }

#define DRM_MODESET_LOCK_ALL_BEGIN(dev, ctx, flags, ret) do { (void)(dev); (void)&(ctx); ret = 0;
#define DRM_MODESET_LOCK_ALL_END(dev, ctx, ret) } while (0)
static int drm_atomic_helper_set_config(struct drm_mode_set *s, struct drm_modeset_acquire_ctx *ctx)
{
	(void)ctx;
	assert(s->crtc == &crtc);
	state.crtc = NULL;
	releases++;
	return 0;
}
static void dcp_notify_hotplug(struct apple_connector *c) { (void)c; hotplugs++; }

static bool dcp_is_typec_output(struct apple_dcp *d) { (void)d; return true; }
static bool dcp_is_retained_external(struct apple_dcp *d) { (void)d; return false; }
static inline void dcp_fabric_pmp_idle(struct apple_dcp *d) { (void)d; }
static bool dcp_is_t8132_ext(struct apple_dcp *d) { (void)d; return false; }
static bool dcp_sink_metadata(struct apple_dcp *d) { (void)d; return false; }
static void dcp_desktop_metadata_new_sink(struct apple_dcp *d) { (void)d; }
static void dcp_mode_invalidate(void *s) { (void)s; }
static void dcp_firmware_metadata_connection(struct apple_dcp *d, u64 g, bool on)
{ (void)d; (void)g; (void)on; }
static void iomfb_m4_ext_relink_lost(struct apple_dcp *d) { (void)d; }
static void dcp_t8132_hpd_low(struct apple_dcp *d, u32 p) { (void)d; (void)p; }
static void complete(int *done) { (*done)++; }
static void afk_late_replies_wake(void *ep) { (void)ep; }
static void iomfb_present_lost(struct apple_dcp *d, bool rearm) { (void)d; (void)rearm; }
static bool dcp_t8132_tunnel_gone(struct apple_dcp *d, u32 p)
{ (void)d; (void)p; return false; }
static void dcp_t8132_dptx_teardown_log(struct apple_dcp *d, u32 p, const char *op, int ret)
{ (void)d; (void)p; (void)op; (void)ret; }
static int dcp_peer_unplug_v27(struct apple_dcp *d) { (void)d; return 0; }
static void av_service_disconnect(struct apple_dcp *d) { (void)d; }
static int dcp_desktop_dptx_disconnect_oob(struct apple_dcp *d, u32 p) { (void)d; (void)p; return 0; }
static int dcp_external_disconnect(struct apple_dcp *d, bool p) { (void)d; (void)p; return 0; }
static bool dptx_service_available(struct dptx_port *p) { return p->service; }
static int dptxport_set_hpd(struct apple_epic_service *s, bool on) { (void)s; (void)on; wait_point(); return 0; }
static int dptxport_sink_irq(struct apple_epic_service *s) { (void)s; return -EOPNOTSUPP; }
static int dcp_dptx_disconnect(struct apple_dcp *d, u32 p)
{
	wait_point();
	d->dptxport[p].connected = false;
	detaches++;
	return 0;
}
static void dcp_queue_typec_reconnect(struct apple_dcp *d, unsigned long t) { (void)d; (void)t; }
static void dcp_typec_cancel_dropped_probe_sync(struct apple_dcp *d)
{
	d->typec_dropped_wq.work.pending = false;
	dcp_relink_probe_cancel(&d->relink, true);
}
/* The link is up; the firmware reports the sink a little later. */
static int dcp_dptx_connect(struct apple_dcp *d, u32 p)
{
	d->dptxport[p].connected = true;
	connects++;
	wait_point();
	if (d->typec_cable_connected)
		con.connected = true;
	return 0;
}
static int dcp_dptx_disconnect_oob(struct platform_device *pdev, u32 port);
static int dcp_dptx_unplug_oob(struct platform_device *pdev, u32 port);
static int dcp_dptx_connect_oob(struct platform_device *pdev, u32 port);
static void dcp_retrain_oob(struct apple_connector *c) { (void)c; }

/* Thunderbolt */
struct apple_dcp_typec_route { struct apple_dcp *dcp; u64 tunnel_generation; };
struct apple_dcp_typec_port {
	struct apple_dcp_typec_route *slots[2], *tb_last[2];
	unsigned long tb_last_until[2];
	bool hpd;
};
static struct apple_dcp_typec_route **dcp_tb_slot(struct apple_dcp_typec_port *p, unsigned int n)
{ return &p->slots[n]; }
static int dcp_tb_split_teardown_locked(struct apple_dcp_typec_port *p, bool f) { (void)p; (void)f; return 0; }
static void dcp_tb_events_retire(struct apple_dcp *d) { (void)d; }
static int dcp_typec_route_deactivate(struct apple_dcp_typec_route *r)
{
	r->dcp->connector = NULL;
	con.dcp = NULL;
	return 0;
}
static bool of_machine_is_compatible(const char *s) { (void)s; return false; }
static unsigned int dcp_fabric_dpin_slot(unsigned int n) { return n; }
static void dcp_tb_clear_owner_locked(struct apple_dcp_typec_port *p, struct apple_dcp_typec_route **s)
{ (void)p; *s = NULL; }
static int gpiod_get_value_cansleep(void *g) { (void)g; return 0; }
static void dcp_typec_pipeline_freed(void) { }
'''

body = ''
for f, name in (('apple_drv.c', 'apple_connector_queue_release_crtc'),
                ('iomfb.c', 'dcp_release_crtc'),
                ('iomfb.c', 'apple_connector_release_crtc'),
                ('dcp.c', 'disconnected_hpd_event')):
    body += function(f, name) + '\n'
body += function('dcp-fabric-effects.h', 'dcp_fabric_unplug_pending')
body += '\n'.join(drop) + '\n'
for f, name in (('dcp.c', 'dcp_typec_attach_locked'), ('dcp.c', 'dcp_dptx_connect_attached')):
    body += function(f, name) + '\n'
body += r'''
/* dcp_dptx_connect_oob() for a Type-C output. */
static int dcp_dptx_connect_oob(struct platform_device *p, u32 port)
{
	dcp_typec_attach_locked(p->dcp);
	dcp_relink_attach(&p->dcp->relink, p->dcp->typec_generation);
	return dcp_dptx_connect_attached(p->dcp, port);
}
'''
effects = src['dcp-fabric-effects.h']
body += function('dcp-fabric-effects.h', 'dcp_fabric_drop_only')
body += effects[effects.index('struct dcp_fabric_sink_irq_ops {'):effects.index('};', effects.index('struct dcp_fabric_sink_irq_ops {')) + 2]
body += function('dcp-fabric-effects.h', 'dcp_fabric_run_sink_irq')
body += r'''
static int __dcp_dptx_connect_oob(struct apple_dcp *d, u32 port, const u64 *dropped)
{
	if (!d->typec_work_enabled || !dcp_fabric_drop_only(*dropped, d->typec_generation))
		return 0;
	return dcp_dptx_connect_oob(d->pdev, port);
}
static void dcp_external_retry(struct apple_dcp *d, const char *why, int err, int delay)
{ (void)d; (void)why; (void)err; (void)delay; }
'''
dcp_src = src['dcp.c']
body += dcp_src[dcp_src.index('static int dcp_sink_irq_forward('):
                dcp_src.index('};', dcp_src.index('static const struct dcp_fabric_sink_irq_ops dcp_sink_irq_ops')) + 2]
for f, name in (('dcp.c', sink_irq), ('dcp.c', 'dcp_link_recovery_work'),
                ('dcp.c', 'dcp_typec_relink_work'),
                ('dcp-fabric.c', 'dcp_fabric_pm_notify'),
                ('dcp-fabric.c', 'dcp_tb_release_locked'),
                ('apple_drv.c', 'apple_connector_oob_hotplug')):
    body += function(f, name) + '\n'
# One translation unit: the exported ones are static here.
body = re.sub(r'^(int|void) (?=\w+\()', r'static \1 ', body, flags=re.M)
if len(drop) < 3:
    body += 'static int __attribute__((unused)) dcp_dptx_unplug_oob(struct platform_device *p, u32 port) ' \
            '{ return dcp_dptx_disconnect_oob(p, port); }\n'

main = r'''
static void unlock(void) { locks_busy = false; }
static void reset(void)
{
	releases = hotplugs = detaches = connects = 0;
	drm.master = NULL;
	during_wait = NULL;
	locks_busy = false;
	pm_suspend_target_state = PM_SUSPEND_ON;
	dcp_fabric_sleeping = false;
	state.crtc = &crtc;
	con = (struct apple_connector){
		.base = { .name = "DP-1", .dev = &drm, .state = &state },
		.connected = true, .dcp = &pdev, .port_encoder = &encoder,
	};
	dcp = (struct apple_dcp){
		.dev = &pdev.dev, .pdev = &pdev, .connector = &con, .typec_connector = &con,
		.dptxport = {{ .service = &service, .enabled = true, .connected = true }},
		.typec_cable_connected = true, .typec_work_enabled = true, .typec_generation = 7, .external_native = true,
		.relink = { .generation = 7, .active = true, .enabled = true },
	};
	pdev.dcp = &dcp;
}
static void unplug(void) { apple_connector_oob_hotplug(&con.base, connector_status_disconnected); }
static void replug(void) { apple_connector_oob_hotplug(&con.base, connector_status_connected); }
/* The display is back and shows its mode: it kept the CRTC, and no hotplug was needed for it. */
static bool kept(void)
{
	run_worker();
	return !releases && !hotplugs && state.crtc == &crtc && con.connected &&
	       dcp.typec_cable_connected && detaches == 1 && connects == 1;
}
static bool released(void)
{
	run_worker();
	return releases == 1 && hotplugs == 1 && !state.crtc;
}

static int failed;
#define check(what, cond) do { \
	if (!(cond)) { \
		fprintf(stderr, "FAIL line %d: %s\n", __LINE__, what); \
		failed = 1; \
	} \
} while (0)

int main(void)
{
	struct apple_dcp_typec_route route = { .dcp = &dcp };
	struct apple_dcp_typec_port port = { .hpd = true };

	reset(); unplug();
	check("an unplug gives the CRTC back and tells userspace", released());
	reset(); drm.master = &drm; unplug(); run_worker();
	check("with a DRM master the unplug leaves the CRTC to it",
	      !releases && !hotplugs && state.crtc == &crtc);
	reset(); con.port_encoder = NULL; unplug(); run_worker();
	check("a connector that is no Type-C port's keeps it", !releases && state.crtc);
	reset(); locks_busy = true; unplug(); during_wait = unlock; replug();
	check("a replug before the worker got the modeset locks keeps it", kept());

	reset(); locks_busy = true; unplug(); con.connected = true; unlock(); run_worker();
	check("a display reported again before the worker got the modeset locks keeps it",
	      !releases && state.crtc);
	reset(); locks_busy = true; unplug(); dcp.connector = &other; dcp.typec_cable_connected = true;
	unlock();
	check("an unplug whose pipeline drives another port by then gives it back", released());

	/* The cable stays, and the worker runs while the recovery waits. */
	reset(); dcp_typec_relink_work(&dcp.typec_relink_wq.work);
	check("a relink keeps it", kept());
	reset(); dcp_link_recovery_work(&dcp.link_recovery_wq.work);
	check("a link recovery keeps it", kept());
	reset(); SINK_IRQ(&dcp);
	check("a sink IRQ the firmware did not take keeps it", kept());

	reset(); during_wait = unplug; dcp_typec_relink_work(&dcp.typec_relink_wq.work);
	check("an unplug while the relink waits gives it back",
	      released() && !dcp.typec_cable_connected && !connects);

	reset(); port.slots[0] = &route;
	check("a Thunderbolt display's tunnel that goes gives it back",
	      !dcp_tb_release_locked(&port, 0) && released());
	/* A port that is powered off for the sleep: before the target state is set. */
	reset(); port.slots[0] = &route; dcp_fabric_pm_notify(NULL, PM_SUSPEND_PREPARE, NULL);
	check("one taken down at a system sleep's PREPARE keeps it",
	      !dcp_tb_release_locked(&port, 0) && !con.release_crtc_wq.pending && !releases);
	/* A router that sleeps in place: from its device's suspend. */
	reset(); port.slots[0] = &route; dcp_fabric_pm_notify(NULL, PM_SUSPEND_PREPARE, NULL);
	pm_suspend_target_state = PM_SUSPEND_MEM;
	check("one taken down for a system sleep keeps it",
	      !dcp_tb_release_locked(&port, 0) && !con.release_crtc_wq.pending && !releases);
	reset(); port.slots[0] = &route; dcp_fabric_pm_notify(NULL, PM_SUSPEND_PREPARE, NULL);
	dcp_fabric_pm_notify(NULL, PM_POST_SUSPEND, NULL);
	check("one that goes after the sleep gives it back",
	      !dcp_tb_release_locked(&port, 0) && released());
	return failed;
}
'''.replace('SINK_IRQ', sink_irq)

with tempfile.TemporaryDirectory() as t:
    p = Path(t) / 'release.c'
    p.write_text(pre + body + main)
    subprocess.run(['clang', '-std=gnu11', '-Wall', '-Werror',
                    '-Wno-unused-function', '-Wno-unused-variable',
                    '-fsanitize=address,undefined',
                    str(p), '-o', str(p.with_suffix(''))], check=True)
    result = subprocess.run([str(p.with_suffix(''))])
    if result.returncode:
        sys.exit(1)
print('PASS Type-C CRTC release: unplug, DRM master, replug before the worker, relink, link recovery, sink IRQ, unplug during a relink, tunnel, tunnel sleep')
