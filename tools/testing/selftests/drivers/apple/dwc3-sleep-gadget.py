#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Check how dwc3-apple takes a device role off its host for suspend-to-idle.

Builds the production sleep works, dwc3_apple_pm_prepare(), the gadget helpers,
the role switch and dwc3_apple_exit() against host mocks. Verifies:
- Post-freezer gadget suspend in dwc3_apple_pm_prepare() catches late soft-connects
  or binds arriving after the pre-freezer worker finishes.
- A dwc3_gadget_suspend() failure propagates out of prepare() (refusing sleep
  without setting sleep_gadget_off) and never leaves the gadget down on wake.
- The reconnect after wake runs under gadget->dev + connect_mutex while the sleep
  epoch still defers role changes and refuses a new sleep.
"""
from pathlib import Path
import re
import resource
import subprocess
import sys
import tempfile


def function(source, name):
    # The definition, not a forward declaration.
    match = re.search(r"^(?:static |int |void )[^;(\n]*\b" + name + r"\([^;{]*\)\n\{", source, re.M)
    assert match, name
    brace = source.index("{", match.start())
    depth, end = 1, brace + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[match.start():end] + "\n"


def block(source, start):
    text = source[source.index(start):]
    return text[:text.index("};") + 2] + "\n"


PREAMBLE = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#define IS_ENABLED(x) 1
#define lockdep_assert_held(l) assert(*(l))
#define dev_dbg(...) ((void)0)
#define dev_err(...) ((void)0)
static unsigned warns;
#define dev_warn(...) ((void)warns++)
#define READ_ONCE(x) (x)
#define container_of(p, type, member) ((type *)((char *)(p) - __builtin_offsetof(type, member)))
#define spin_lock_irqsave(l, f) ((void)(f = 0), (void)(l))
#define spin_unlock_irqrestore(l, f) ((void)(f), (void)(l))
#define DWC3_APPLE_SLEEP_STOP_PREPARE_MS 1000
/* The glue mutex: held is 1, and taking it twice or dropping it unheld asserts. */
static int *mutex_take(int *l) { assert(!*l); *l = 1; return l; }
static void mutex_drop(int **l) { assert(**l); **l = 0; }
static void mutex_lock(int *l) { assert(!*l); *l = 1; }
static void mutex_unlock(int *l) { assert(*l); *l = 0; }
#define CAT2(a, b) a##b
#define CAT(a, b) CAT2(a, b)
#define guard(t) guard_##t
#define guard_mutex(l) int *__attribute__((cleanup(mutex_drop))) CAT(_g, __LINE__) = mutex_take(l)
#define scoped_guard(t, l) \
    for (int *__attribute__((cleanup(mutex_drop))) _sg = mutex_take(l), *_once = _sg; _once; _once = NULL)
enum usb_role { USB_ROLE_NONE, USB_ROLE_HOST, USB_ROLE_DEVICE };
struct device { int locked; void *drvdata; void *platform_data; };
struct usb_gadget { struct device dev; bool connected; bool deactivated; bool freed; };
struct work_struct { int pending; };
struct delayed_work { struct work_struct work; };
struct usb_role_switch { void *data; };
struct completion { int done; };
typedef uint32_t u32;
enum dwc3_err_state { DWC3_ERR_NONE, DWC3_ERR_RECOVERY, DWC3_ERR_UNRECOVERABLE };
#define DWC3_ERR_RECOVERY_MAX 3
struct dwc3 {
    struct device *dev;
    struct usb_gadget *gadget;
    void *gadget_driver;
    bool dis_u3_susphy_quirk;
    bool softconnect;
    bool pullups_connected;
    bool gadget_suspended;
    int lock;
    int connect_mutex;
    int irq_gadget;
    enum dwc3_err_state err_state;
    u32 err_recovery_count;
    struct work_struct err_recovery_work;
};
'''

MOCKS = r'''
struct dwc3_apple {
    struct dwc3 dwc;
    struct device *dev;
    void *usb2_phy;
    enum dwc3_apple_state state, sleep_role, sleep_state;
    enum dwc3_apple_sleep_phase sleep_phase;
    enum usb_role sleep_tunnel_role;
    int lock, sleep_pm_lock;
    int sleep_stop_ret;
    long long sleep_stop_start, sleep_stop_end;
    struct completion sleep_stop_done;
    bool sleep_deep, core_active, core_exit_pending, reset_pending, shutting_down, sleep_dead;
    bool sleep_role_pending, sleep_stopped, sleep_stay_stopped, sleep_tunnel, sleep_in_place, sleep_restart, fixed_hub;
    bool host_only, dt_dis_u3_susphy, sleep_ddr, sleep_phy_pending, sleep_phy_wait, ss_retry;
    bool sleep_gadget_off, sleep_syscore, sleep_t6050, ss_diag_only, sleep_hibernate;
    unsigned sleep_guid;
    struct work_struct sleep_tunnel_work, sleep_stop_work;
    struct delayed_work sleep_start_work, hub_check;
};
static struct dwc3_apple A;
static int dwc3_apple_exit(struct dwc3_apple *appledwc);
static struct usb_gadget G;
static struct device dev;
static unsigned suspends, resumes, gadget_exits, stops, starts, inits, finishes;
static int suspend_err;
static bool hw_pullup_on;
static enum usb_role role_in_resume = (enum usb_role)-1;
static int dwc3_usb_role_switch_set(struct usb_role_switch *sw, enum usb_role role);
static struct usb_role_switch sw = { &A };
static void *usb_role_switch_get_drvdata(struct usb_role_switch *s) { return s->data; }
static void *dev_get_drvdata(struct device *d) { return d->drvdata; }
static struct dwc3_apple *to_dwc3_apple(void *p) { return (struct dwc3_apple *)p; }
static void flush_work(struct work_struct *w) { (void)w; }
static void cancel_delayed_work_sync(struct delayed_work *w) { (void)w; }
static struct delayed_work *to_delayed_work(struct work_struct *w)
{ return container_of(w, struct delayed_work, work); }
static unsigned long msecs_to_jiffies(unsigned ms) { return ms; }
static unsigned long wait_for_completion_timeout(struct completion *c, unsigned long t)
{ (void)c; return t; }
static long long ktime_ms_delta(long long a, long long b) { return a - b; }
static void dev_pm_syscore_device(struct device *d, bool on) { (void)d; (void)on; }
static void device_lock(struct device *d) { assert(!A.lock && !d->locked); d->locked = 1; }
static void device_unlock(struct device *d) { assert(d->locked); d->locked = 0; }
static void synchronize_irq(int irq) { (void)irq; }
static struct dwc3 *gadget_to_dwc(struct usb_gadget *g) { return g->dev.platform_data; }
static void pm_runtime_barrier(struct device *d) { (void)d; }
static bool pm_runtime_suspended(struct device *d) { (void)d; return false; }
static int pm_runtime_get_sync(struct device *d) { (void)d; return 1; }
static void pm_runtime_put(struct device *d) { (void)d; }
static void pm_runtime_set_suspended(struct device *d) { (void)d; }
static int dwc3_gadget_soft_disconnect(struct dwc3 *d)
{
    assert(d->connect_mutex && !A.lock);
    if (d->gadget == A.dwc.gadget && A.sleep_phase == DWC3_APPLE_SLEEP_PREPARING && !d->gadget_suspended) {
        assert(!d->gadget->freed && d->gadget->dev.locked);
        suspends++;
    }
    if (suspend_err)
        return suspend_err;
    d->pullups_connected = false;
    hw_pullup_on = false;
    return 0;
}
static int dwc3_gadget_soft_connect(struct dwc3 *d)
{
    assert(d->connect_mutex && !A.lock);
    if (A.sleep_phase == DWC3_APPLE_SLEEP_FINISHING) {
        assert(!d->gadget->freed && d->gadget->dev.locked);
        if (role_in_resume != (enum usb_role)-1) {
            assert(!dwc3_usb_role_switch_set(&sw, role_in_resume));
            assert(!d->gadget->freed && A.state == DWC3_APPLE_DEVICE && A.sleep_role_pending);
        }
        resumes++;
    }
    d->pullups_connected = true;
    hw_pullup_on = true;
    return 0;
}
static void dwc3_disconnect_gadget_sleepable(struct dwc3 *d) { (void)d; }
static int dwc3_gadget_pullup(struct usb_gadget *g, int is_on);
static int dwc3_gadget_suspend(struct dwc3 *d);
static int dwc3_gadget_resume(struct dwc3 *d);
static int udc_connect(struct usb_gadget *g)
{
    int ret;

    if (g->connected)
        return 0;
    if (g->deactivated) {
        g->connected = true;
        return 0;
    }
    ret = dwc3_gadget_pullup(g, 1);
    if (!ret)
        g->connected = true;
    return ret;
}
static int udc_disconnect(struct usb_gadget *g)
{
    int ret;

    if (!g->connected)
        return 0;
    if (g->deactivated) {
        g->connected = false;
        return 0;
    }
    ret = dwc3_gadget_pullup(g, 0);
    if (!ret)
        g->connected = false;
    return ret;
}
static int udc_deactivate(struct usb_gadget *g)
{
    int ret = 0;

    if (g->deactivated)
        return 0;
    if (g->connected) {
        ret = udc_disconnect(g);
        if (ret)
            return ret;
        g->connected = true;
    }
    g->deactivated = true;
    return 0;
}
static int udc_activate(struct usb_gadget *g)
{
    int ret = 0;

    if (!g->deactivated)
        return 0;
    g->deactivated = false;
    if (g->connected) {
        g->connected = false;
        ret = udc_connect(g);
    }
    return ret;
}
static void dwc3_gadget_exit(struct dwc3 *d) { assert(A.lock); d->gadget->freed = true; gadget_exits++; }
static void dwc3_host_exit(struct dwc3 *d) { (void)d; }
static void apple_sleep_usb_slp_ddr(bool on) { (void)on; }
static int dwc3_apple_core_stop(struct dwc3_apple *a) { a->core_active = false; return 0; }
static int dwc3_apple_init(struct dwc3_apple *a, enum dwc3_apple_state s)
{ inits++; a->state = s; a->core_active = true; return 0; }
static void dwc3_apple_check_hub_later(struct dwc3_apple *a) { (void)a; }
static void dwc3_apple_syscore(struct dwc3_apple *a, bool on) { (void)a; (void)on; }
static void dwc3_apple_sleep_finish(struct dwc3_apple *a, bool kept)
{ assert(a->lock); (void)kept; finishes++; }
static int dwc3_apple_sleep_start(struct dwc3_apple *a) { (void)a; starts++; return 0; }
static int dwc3_apple_sleep_stop(struct dwc3_apple *a)
{ stops++; a->sleep_stopped = true; return dwc3_apple_exit(a); }
static void dwc3_apple_sleep_take_role(struct dwc3_apple *a)
{
    a->sleep_role_pending = a->sleep_stopped = false;
    a->state = a->sleep_role; a->core_active = a->state != DWC3_APPLE_NO_CABLE;
}
static int dwc3_apple_recover(struct dwc3_apple *a) { (void)a; assert(0); return 0; }
static void dwc3_apple_tunnel_done(struct dwc3_apple *a) { (void)a; assert(0); }
static int dwc3_apple_sleep_kept(struct dwc3_apple *a, bool *k)
{ (void)a; *k = true; return 0; }
static bool s2idle_stop;
static bool dwc3_apple_host_has_devices(struct dwc3_apple *a) { (void)a; return false; }
static bool dwc3_apple_tunnel_keep(struct dwc3_apple *a) { (void)a; return false; }
#define APPLE_T6050_USB_SLEEP_RESULT 0
static int dwc3_apple_t6050_sleep(struct dwc3_apple *a, int step) { (void)a; (void)step; return 0; }
static bool dwc3_apple_t6050_prepare(struct dwc3_apple *a) { (void)a; return false; }
static bool dwc3_apple_ss_seen(struct dwc3_apple *a) { (void)a; return false; }
static int apple_atcphy_sleep_prepare(void *p) { (void)p; return -EOPNOTSUPP; }
static int apple_t6040_atcphy_sleep_prepare(void *p) { (void)p; return -EOPNOTSUPP; }
static void dwc3_apple_restart_begin(struct dwc3_apple *a) { (void)a; assert(0); }
static unsigned long dwc3_apple_hub_wake_ports(struct dwc3_apple *a) { (void)a; return 0; }
static void apple_sleep_usb_set_wake_ports(unsigned long m) { (void)m; }
static unsigned dwc3_readl(struct dwc3 *d, int r) { (void)d; (void)r; return 0; }
static void dwc3_writel(struct dwc3 *d, int r, unsigned v) { (void)d; (void)r; (void)v; }
#define DWC3_GUID 0
#define DWC3_APPLE_SLEEP_GUID 0
'''

TESTS = r'''
static void device_role(bool connected)
{
    memset(&A, 0, sizeof(A)); memset(&G, 0, sizeof(G));
    memset(&dev, 0, sizeof(dev));
    dev.drvdata = &A;
    G.dev.platform_data = &A.dwc;
    A.dev = &dev; A.dwc.dev = &dev; A.dwc.gadget = &G; A.dwc.gadget_driver = &G;
    A.state = DWC3_APPLE_DEVICE; A.core_active = true;
    G.connected = connected;
    A.dwc.softconnect = connected;
    A.dwc.pullups_connected = connected;
    hw_pullup_on = connected;
    suspends = resumes = gadget_exits = stops = starts = inits = finishes = warns = 0;
    suspend_err = 0;
    role_in_resume = (enum usb_role)-1;
}
static int prepare(bool deep, void (*before_freezer)(void))
{
    A.sleep_phase = DWC3_APPLE_SLEEP_PREPARING; A.sleep_deep = deep;
    A.sleep_stop_ret = dwc3_apple_sleep_prepare_work(&A);
    if (before_freezer)
        before_freezer();
    return dwc3_apple_pm_prepare(&dev);
}
static void finish(void)
{
    A.sleep_phase = DWC3_APPLE_SLEEP_FINISHING;
    dwc3_apple_sleep_start_work(&A.sleep_start_work.work);
    assert(A.sleep_phase == DWC3_APPLE_SLEEP_IDLE && !A.lock && !G.dev.locked &&
           !A.dwc.connect_mutex);
}
static void late_soft_connect(void)
{
    /* Simulates a userspace UDC soft-connect / bind arriving before freeze_processes(). */
    A.dwc.gadget_driver = &G;
    G.connected = true;
    A.dwc.softconnect = true;
    A.dwc.pullups_connected = true;
    hw_pullup_on = true;
}
int main(void)
{
    printf("TAP version 13\n1..11\n");
    /* Off the bus for suspend-to-idle, back on before the epoch ends. */
    for (int round = 0; round < 3; round++) {
        if (!round) device_role(true);
        assert(!prepare(false, NULL) && suspends == (unsigned)round + 1 &&
               A.sleep_gadget_off && !hw_pullup_on);
        finish();
        assert(resumes == (unsigned)round + 1 && !A.sleep_gadget_off &&
               hw_pullup_on && !gadget_exits);
    }
    puts("ok 1 - back-to-back suspend-to-idle suspends and resumes gadget before IDLE");
    /* A role change during the resume is deferred, then applied before IDLE. */
    device_role(true); role_in_resume = USB_ROLE_NONE;
    assert(!prepare(false, NULL) && suspends == 1);
    finish();
    assert(resumes == 1 && gadget_exits == 1 && stops == 1 && !A.sleep_role_pending);
    assert(A.state == DWC3_APPLE_NO_CABLE);
    /* One deferred before the wake takes the gadget down: nothing to resume. */
    device_role(true);
    assert(!prepare(false, NULL) && A.sleep_gadget_off);
    assert(!dwc3_usb_role_switch_set(&sw, USB_ROLE_HOST) && A.sleep_role_pending && !gadget_exits);
    finish();
    assert(!resumes && gadget_exits == 1 && !A.sleep_gadget_off && A.state == DWC3_APPLE_HOST);
    puts("ok 2 - role changes around the resume never free the gadget under it");
    /* Deep sleeps, hosts, unbound or soft-disconnected gadgets are left alone. */
    for (int c = 0; c < 3; c++) {
        device_role(c != 2);
        if (c == 0) A.state = DWC3_APPLE_HOST;
        if (c == 1) A.dwc.gadget_driver = NULL;
        assert(!prepare(false, NULL) && !A.sleep_gadget_off); finish();
        assert(!suspends && !resumes && G.connected == (c != 2));
    }
    device_role(true);
    assert(!prepare(true, NULL) && !suspends && stops == 1);
    puts("ok 3 - only a connected gadget leaves its host, and only for suspend-to-idle");
    /* Teardown before preparation: no suspend. */
    device_role(true); A.shutting_down = true;
    assert(prepare(false, NULL) == -ESHUTDOWN && !suspends && !A.sleep_gadget_off);
    /* Teardown after preparation: no resume, and the flag goes with the role. */
    device_role(true);
    assert(!prepare(false, NULL) && A.sleep_gadget_off && A.dwc.gadget_suspended);
    A.lock = 1; assert(!dwc3_apple_exit(&A)); A.lock = 0;
    assert(!A.sleep_gadget_off && !A.dwc.gadget_suspended && gadget_exits == 1);
    finish();
    assert(!resumes);
    puts("ok 4 - shutdown and a role exit drop the pending resume");
    /* Retained deep-sleep finish still runs dwc3_apple_sleep_finish() before IDLE. */
    device_role(false);
    A.state = DWC3_APPLE_HOST; A.sleep_in_place = true;
    finish();
    assert(finishes == 1 && !resumes && !suspends);
    puts("ok 5 - retained deep-sleep finish path stays intact");
    /* Disconnect timeout refuses sleep (converting -EAGAIN to -EBUSY) with pullups restored. */
    device_role(true);
    suspend_err = -EAGAIN;
    assert(prepare(false, NULL) == -EBUSY);
    assert(suspends == 1 && !A.sleep_gadget_off && !A.dwc.gadget_suspended && hw_pullup_on);
    assert(A.sleep_phase == DWC3_APPLE_SLEEP_PREPARING);
    finish();
    assert(!resumes && hw_pullup_on);
    puts("ok 6 - gadget suspend error refuses sleep with pullups restored and no stale reconnect");
    /* Late soft-connect / bind between worker and freezer is still suspended post-freezer. */
    device_role(false);
    A.dwc.gadget_driver = NULL;
    assert(!prepare(false, late_soft_connect));
    assert(suspends == 1 && !hw_pullup_on && A.sleep_gadget_off);
    finish();
    assert(resumes == 1 && hw_pullup_on && !A.sleep_gadget_off);
    puts("ok 7 - late pre-freezer soft-connect/bind is suspended in post-freezer prepare");
    /* Pending err_recovery_work running during suspend must not reconnect, yet resume restores. */
    device_role(true);
    assert(!prepare(false, NULL) && suspends == 1 && !hw_pullup_on &&
           A.dwc.softconnect && A.dwc.gadget_suspended);
    A.dwc.err_state = DWC3_ERR_RECOVERY;
    dwc3_err_recovery_work(&A.dwc.err_recovery_work);
    assert(!hw_pullup_on && A.dwc.softconnect && A.dwc.gadget_suspended &&
           A.dwc.err_state == DWC3_ERR_NONE);
    finish();
    assert(resumes == 1 && hw_pullup_on && A.dwc.softconnect && !A.dwc.gadget_suspended);
    /* Outside suspend, err_recovery_work still reconnects when softconnect is set. */
    hw_pullup_on = false;
    A.dwc.err_state = DWC3_ERR_RECOVERY;
    dwc3_err_recovery_work(&A.dwc.err_recovery_work);
    assert(hw_pullup_on && A.dwc.err_state == DWC3_ERR_NONE);
    puts("ok 8 - pending err_recovery_work stays off during suspend and reconnects after wake");
    /* Thawed UDC deactivate -> activate -> deactivate before finish leaves pullups off. */
    device_role(true);
    assert(!prepare(false, NULL) && suspends == 1 && !hw_pullup_on &&
           !A.dwc.pullups_connected && A.dwc.softconnect && A.dwc.gadget_suspended);
    assert(!udc_deactivate(&G));
    assert(G.deactivated && G.connected && !A.dwc.softconnect && !hw_pullup_on);
    assert(!udc_activate(&G));
    assert(!G.deactivated && G.connected && A.dwc.softconnect &&
           !hw_pullup_on && !A.dwc.pullups_connected);
    assert(!udc_deactivate(&G));
    assert(G.deactivated && G.connected && !A.dwc.softconnect && !hw_pullup_on);
    finish();
    assert(!resumes && !hw_pullup_on && !A.dwc.pullups_connected &&
           !A.dwc.softconnect && !A.dwc.gadget_suspended);
    assert(!udc_activate(&G));
    assert(!G.deactivated && G.connected && A.dwc.softconnect &&
           hw_pullup_on && A.dwc.pullups_connected);
    puts("ok 9 - deferred pullup returns 0 so deactivate-activate-deactivate stays off across wake");
    /* Thawed UDC deactivate -> activate before finish defers pullup and reconnects on finish. */
    device_role(true);
    assert(!prepare(false, NULL) && suspends == 1 && !hw_pullup_on && A.dwc.gadget_suspended);
    assert(!udc_deactivate(&G) && !A.dwc.softconnect);
    assert(!udc_activate(&G) && G.connected && A.dwc.softconnect && !hw_pullup_on);
    finish();
    assert(resumes == 1 && hw_pullup_on && A.dwc.pullups_connected &&
           A.dwc.softconnect && !A.dwc.gadget_suspended);
    puts("ok 10 - deferred pullup from deactivate-activate reconnects on finish");
    /* Unbinding the gadget driver before finish still clears gadget_suspended for a later bind. */
    device_role(true);
    assert(!prepare(false, NULL) && A.sleep_gadget_off && A.dwc.gadget_suspended);
    assert(!udc_disconnect(&G));
    A.dwc.gadget_driver = NULL;
    finish();
    assert(!resumes && !hw_pullup_on && !A.sleep_gadget_off && !A.dwc.gadget_suspended);
    A.dwc.gadget_driver = &G;
    assert(!udc_connect(&G) && G.connected && hw_pullup_on && A.dwc.pullups_connected);
    puts("ok 11 - unbinding before finish still clears gadget_suspended for a subsequent bind");
    return 0;
}
'''


def run(directory, name, program, expect_failure=False):
    path = directory / (name + ".c")
    binary = directory / name
    path.write_text(program)
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Werror", "-Wno-unused-function",
                    "-Wno-unused-variable", str(path), "-o", str(binary)], check=True)
    result = subprocess.run([str(binary)], capture_output=True, text=True)
    if expect_failure:
        assert result.returncode != 0, name + " negative control passed"
        print("# " + name + ": rejected as expected")
        return
    sys.stdout.write(result.stdout)
    assert result.returncode == 0, result.stderr


def main():
    root = Path(__file__).resolve().parents[5]
    path = root / "drivers/usb/dwc3/dwc3-apple.c"
    if not path.exists():
        print("# SKIP: requires matching kernel source tree")
        return 4
    apple = path.read_text()
    gadget = (root / "drivers/usb/dwc3/gadget.c").read_text()
    states = (root / "drivers/usb/dwc3/dwc3-apple-state.h").read_text()
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    program = PREAMBLE + block(states, "enum dwc3_apple_state {")
    program += block(states, "enum dwc3_apple_sleep_phase {")
    program += function(states, "dwc3_apple_state_for_role") + MOCKS
    for name in ["dwc3_gadget_pullup", "dwc3_err_recovery_work",
                 "dwc3_gadget_suspend", "dwc3_gadget_resume"]:
        program += function(gadget, name)
    for name in ["dwc3_apple_exit", "dwc3_usb_role_switch_set", "dwc3_apple_sleep_gadget",
                 "dwc3_apple_sleep_gadget_off", "dwc3_apple_sleep_gadget_back",
                 "dwc3_apple_sleep_prepare_work", "dwc3_apple_sleep_role",
                 "dwc3_apple_sleep_idle", "dwc3_apple_sleep_start_work",
                 "dwc3_apple_pm_prepare"]:
        program += function(apple, name)
    program += TESTS
    mutants = {
        "idle-before-resume": ("\t\tif (!gadget)\n\t\t\tdwc3_apple_sleep_idle(appledwc, finish, kept);",
                               "\t\tdwc3_apple_sleep_idle(appledwc, finish, kept);"),
        "no-role-after-resume": ("\t\t/* A role change requested during the connect. */\n"
                                 "\t\tif (!ret)\n\t\t\tret = dwc3_apple_sleep_role(appledwc);",
                                 "\t\t(void)0;"),
        "exit-keeps-flag": ("\t\tappledwc->sleep_gadget_off = false;\n\t\tdwc3_gadget_exit",
                            "\t\tdwc3_gadget_exit"),
        "suspend-unconnected": ("\tif (gadget->connected && appledwc->dwc.gadget_driver) {",
                                "\tif (appledwc->dwc.gadget_driver) {"),
        "ignore-suspend-err": ("\tif (ret)\n\t\treturn ret;\n\tif (!off)",
                               "\t(void)ret;\n\tif (!off)"),
        "skip-post-freezer-off": ("\tif (!appledwc->sleep_deep) {\n\t\tstruct usb_gadget *gadget;",
                                  "\tif (0 && !appledwc->sleep_deep) {\n\t\tstruct usb_gadget *gadget;"),
        "err-recovery-ignores-suspended": ("\tif (dwc->softconnect && !dwc->gadget_suspended) {",
                                           "\tif (dwc->softconnect) {"),
        "pullup-returns-rpm-status": ("\telse if (!dwc->gadget_suspended)\n\t\tret = dwc3_gadget_soft_connect(dwc);\n\telse\n\t\tret = 0;",
                                      "\telse if (!dwc->gadget_suspended)\n\t\tret = dwc3_gadget_soft_connect(dwc);"),
        "no-apple-suspend-gate": ("\t\t\tappledwc->dwc.gadget_suspended = true;\n", ""),
        "skip-clear-suspended-on-unbind": ("!appledwc->core_active || !appledwc->dwc.gadget)",
                                           "!appledwc->core_active || !appledwc->dwc.gadget_driver)"),
    }
    with tempfile.TemporaryDirectory(prefix="dwc3-sleep-gadget-") as directory:
        directory = Path(directory)
        run(directory, "dwc3-sleep-gadget", program)
        for name, (old, new) in mutants.items():
            assert program.count(old) == 1, name
            run(directory, "negative-" + name, program.replace(old, new), expect_failure=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
