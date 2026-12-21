#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Run production MTP PM and magicmouse suspend/resume callbacks without a device.

Checks notification order, suspend rollback, resume-error handling, that
no actuator request is sent while the transport is suspended, the actuator
mode asserted on resume and the multitouch enable work held across sleep. The old transport must compile and fail at runtime.
"""
import argparse
import os
import re
from pathlib import Path
import resource
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
TRANSPORT = 'drivers/hid/dockchannel-hid/dockchannel-hid.c'


def function(source, name):
    match = re.search(r'static (?:int|void|bool) ' + re.escape(name) + r'\([^;]*?\)\n\{', source)
    if not match:
        raise ValueError(name)
    return source[match.start():source.index('\n}', match.end())+2]


PREFIX = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#define MAX_INTERFACES 16
#define PMSG_SUSPEND 1
#define HID_HAPTIC_MODE_DEVICE 0
#define HID_HAPTIC_MODE_HOST 1
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x,v) ((x) = (v))
#define FF_MAX_EFFECTS 4
typedef unsigned u32;
typedef unsigned short u16;
typedef unsigned char u8;
#define HID_HP_WAVEFORMPRESS 2
#define HID_HP_WAVEFORMRELEASE 3
#define APPLE_HP_WAVEFORMDEEPCLICK 4
#define HID_USAGE 0xffff
#define HID_TYPE_USBMOUSE 1
#define BUS_SPI 2
#define min(a,b) ((a) < (b) ? (a) : (b))
#define min_t(t,a,b) min(a,b)
#define guard(type) (void)
#define scoped_guard(type, lock) for (int _once = ((void)(lock), 1); _once; _once = 0)
#define spin_lock_irqsave(lock, flags) ((void)(lock), (flags) = 0)
#define spin_unlock_irqrestore(lock, flags) ((void)(lock), (void)(flags))
#define hid_warn(...) (warnings++)
#define hid_dbg(...) ((void)0)
#define dev_err(...) ((void)0)
static unsigned warnings;
struct hid_haptic_device { int mode; void *wq; int auto_trigger_mutex; };
struct delayed_work { bool pending; unsigned queued; };
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
struct work_struct { unsigned cancels, queued; bool pending; };
struct magicmouse_click_work { struct work_struct press, release; };
/* The old-mouse negative control uses a single pair. */
#define haptic_press_work clicks[0].press
#define haptic_release_work clicks[0].release
struct hid_device;
struct input_dev { struct hid_device *data; };
enum magicmouse_click_level {
    MAGICMOUSE_CLICK_LIGHT = 0,
    MAGICMOUSE_CLICK_MEDIUM = 1,
    MAGICMOUSE_CLICK_FIRM = 2,
};
struct effect_job { int effect_type, lock; struct work_struct work;
    struct hid_device *taptic_hdev; enum magicmouse_click_level level;
    u8 strength, softness; bool use_fw; };
struct ff_effect { int id; struct { struct { u16 hid_usage, intensity; } haptic; } u; };
struct magicmouse_force_sample { u32 max_pressure, second_pressure; u8 active_fingers; };
struct magicmouse_force_state { u32 filt_max, filt_top2; bool button_down, deep_down, collective; };
enum magicmouse_click_event {
    MAGICMOUSE_CLICK_NONE = 0, MAGICMOUSE_CLICK_PRESS, MAGICMOUSE_CLICK_RELEASE,
    MAGICMOUSE_CLICK_DEEP_PRESS, MAGICMOUSE_CLICK_DEEP_RELEASE,
};
static void magicmouse_force_reset(struct magicmouse_force_state *st) {
    memset(st, 0, sizeof(*st));
}
static enum magicmouse_click_event magicmouse_haptic_force_step(
    struct magicmouse_force_state *st, const struct magicmouse_force_sample *s,
    u16 p, u16 r, u16 dp, u16 dr) {
    (void)dp; (void)dr;
    if (st->button_down && s->max_pressure <= r) {
        st->button_down = false;
        return MAGICMOUSE_CLICK_RELEASE;
    }
    if (!st->button_down && s->active_fingers && s->max_pressure >= p) {
        st->button_down = true;
        return MAGICMOUSE_CLICK_PRESS;
    }
    return MAGICMOUSE_CLICK_NONE;
}
struct magicmouse_haptic_motion { u32 press_boost_permille; u32 stationary_pressure; };
struct magicmouse_sc { struct hid_haptic_device *haptics; bool haptic_button_down, haptic_deep_down, haptic_suspended;
    struct magicmouse_force_state haptic_force;
    int haptic_lock;
    struct magicmouse_haptic_motion haptic_motion;
    struct { bool read; u8 len, body[63]; } fw_click[2];
    struct magicmouse_click_work clicks[2], *active_click;
    struct work_struct haptic_deep_work, haptic_deep_release_work, haptic_mode_work;
    struct effect_job *haptic_effects; struct hid_device *hdev;
    struct delayed_work work; bool work_held; };
typedef int pm_message_t;
#define MAGICMOUSE_PRESS_THRESHOLD_DEFAULT 100
#define MAGICMOUSE_RELEASE_THRESHOLD_DEFAULT 40
#define MAGICMOUSE_DEEP_THRESHOLD_DEFAULT 200
#define MAGICMOUSE_DEEP_RELEASE_THRESHOLD_DEFAULT 150
static bool haptic_press;
static __attribute__((unused)) enum magicmouse_click_level haptic_click_level = MAGICMOUSE_CLICK_MEDIUM;
static unsigned haptic_press_threshold=100, haptic_release_threshold=40;
static unsigned haptic_deep_threshold=200, haptic_deep_release_threshold=150;
static __attribute__((unused)) bool haptic_press_threshold_set, haptic_release_threshold_set;
static __attribute__((unused)) bool haptic_deep_threshold_set, haptic_deep_release_threshold_set;
static u16 magicmouse_haptic_threshold(unsigned configured, bool explicit, enum magicmouse_click_level level) {
    (void)explicit; (void)level; return configured;
}
static void magicmouse_haptic_motion_reset(struct magicmouse_haptic_motion *state) {
    memset(state, 0, sizeof(*state));
}
static void magicmouse_haptic_motion_reanchor(struct magicmouse_haptic_motion *state) {
    state->press_boost_permille = 0;
}
static u32 magicmouse_haptic_effective_press_threshold(u16 press_thr, const struct magicmouse_haptic_motion *state) {
    if (!press_thr || !state || !state->press_boost_permille)
        return press_thr;
    return (u32)(((unsigned long long)press_thr * (1000ULL + state->press_boost_permille) + 500ULL) / 1000ULL);
}
static bool magicmouse_haptic_should_press(u32 pressure, u16 press_thr, const struct magicmouse_haptic_motion *state) {
    if (pressure >= magicmouse_haptic_effective_press_threshold(press_thr, state))
        return true;
    return press_thr && state && state->stationary_pressure >= press_thr;
}
static u16 magicmouse_haptic_motion_press_threshold(u16 press_thr, const struct magicmouse_haptic_motion *state) {
    (void)state; return press_thr;
}
static void cancel_work_sync(struct work_struct *w) { w->cancels++; w->pending = false; }
static bool work_pending(struct work_struct *w) { return w->pending; }
static bool queue_work(void *q, struct work_struct *w) {
    (void)q;
    if (w->pending)
        return false;
    w->pending = true;
    w->queued++;
    return true;
}
static void flush_workqueue(void *q) { (void)q; }
static unsigned long msecs_to_jiffies(unsigned m) { return m; }
static bool cancel_delayed_work_sync(struct delayed_work *w) { bool p = w->pending; w->pending = false; return p; }
static bool schedule_delayed_work(struct delayed_work *w, unsigned long d) { w->queued++; w->pending = true; return true; }
struct hid_device { struct magicmouse_sc *data; int id, type, bus; };
static struct hid_device *input_get_drvdata(struct input_dev *d) { return d->data; }
struct dchid_iface { struct hid_device *hid; };
struct dockchannel_hid { struct dchid_iface *ifaces[MAX_INTERFACES]; bool suspended, host_asleep, use_rx_ring, ring_resync, ring_resynced; };
struct device { struct dockchannel_hid *data; };
static struct dockchannel_hid *transport;
static unsigned suspends[16], resumes[16], key_releases, palm_resets;
static int suspend_error_at = -1, resume_error_at = -1;
static void *dev_get_drvdata(struct device *d) { return d->data; }
#define HOST_STATE_SLEEP 1
#define HOST_STATE_AWAKE 2
#define dev_warn(...) ((void)0)
/* Not a firmware-driven suspend: the host state is never set here. */
static bool pm_suspend_via_firmware(void) { return false; }
static int dchid_host_state(struct dockchannel_hid *d, int state) { (void)d; (void)state; assert(0); return 0; }
/* Sent only with the host state, in a firmware-driven suspend. */
static void dchid_send_sleep_reports(struct dockchannel_hid *d) { (void)d; assert(0); }
static void *hid_get_drvdata(struct hid_device *d) { return d->data; }
static void magicmouse_force_key(struct magicmouse_sc *m, bool down) {
    assert(!down); key_releases++;
}
static void magicmouse_mtp_reset_palms(struct magicmouse_sc *m) {
    (void)m; palm_resets++;
}
/* The transport refuses requests (-EBUSY) while it is suspended: never send one then. */
static struct hid_device *actuator;
static unsigned switches; static u32 switched_to; static int switch_error;
static struct hid_device *magicmouse_get_actuator(struct magicmouse_sc *m) { (void)m; return actuator; }
static int apple_taptic_switch_modes(struct hid_device *a, u32 mode) {
    assert(a && !transport->suspended);
    switches++; switched_to = mode; return switch_error;
}
static bool magicmouse_effect_is_deep(struct ff_effect *e) { return e->u.haptic.hid_usage == APPLE_HP_WAVEFORMDEEPCLICK; }
static int hid_driver_suspend(struct hid_device *h, int state) {
    assert(state == PMSG_SUSPEND && !transport->suspended);
    suspends[h->id]++;
    if (h->id != suspend_error_at)
        magicmouse_suspend(h, state);
    return h->id == suspend_error_at ? -EBUSY : 0;
}
'''
WAVEFORM = r'''
static void magicmouse_haptic_waveform(struct magicmouse_sc *m, struct hid_device *a,
                                       u16 usage, u8 *strength, u8 *softness) {
    assert(!transport->suspended);
    *strength = *softness = 100;
}
static bool magicmouse_haptic_waveform_level(struct magicmouse_sc *m, struct hid_device *a,
                                             u16 usage, enum magicmouse_click_level level,
                                             u8 *strength, u8 *softness) {
    (void)level;
    magicmouse_haptic_waveform(m, a, usage, strength, softness);
    return true;
}
'''
# Older sources used by --old-mouse predate the firmware waveform helper.
LEGACY_WAVEFORM = r'''
static u8 magicmouse_haptic_strength(struct hid_device *h, bool deep) { (void)h; (void)deep; return 100; }
static u8 magicmouse_haptic_softness(struct hid_device *h, bool deep) { (void)h; (void)deep; return 100; }
'''
MIDDLE = r'''
static int hid_driver_resume(struct hid_device *h) {
    assert(!transport->suspended);
    resumes[h->id]++;
    magicmouse_resume(h);
    return h->id == resume_error_at ? -EIO : 0;
}
'''
CASES = r'''
int main(void) {
    struct hid_haptic_device hap = {.mode = HID_HAPTIC_MODE_HOST, .wq = &hap};
    struct magicmouse_sc m = {.haptics = &hap, .haptic_button_down = true, .haptic_deep_down = true,
        .haptic_force = {.button_down = true, .deep_down = true, .filt_max = 200},
        .haptic_motion = {.press_boost_permille = 2500}};
    struct hid_device h0 = {.data = &m, .id = 0}, h4 = {.id = 4}, h8 = {.id = 8};
    struct effect_job effects[FF_MAX_EFFECTS] = {0};
    actuator = &h0;
    struct dchid_iface i0 = {.hid = &h0}, i4 = {.hid = &h4}, i8 = {.hid = &h8}, empty = {0};
    struct dockchannel_hid t = {.ifaces = {[0] = &i0, [3] = &empty, [4] = &i4, [8] = &i8}};
    struct device d = {.data = &t}; transport = &t;
    assert(!dockchannel_hid_suspend(&d) && t.suspended);
    /* Suspend stops the click workers; nothing is sent until resume. */
    assert(m.haptic_suspended && m.haptic_press_work.cancels == 1 && m.haptic_deep_release_work.cancels == 1);
    assert(!dockchannel_hid_resume(&d) && !t.suspended && !m.haptic_suspended);
    /* A cached host mode is not trusted: device mode is asserted once the transport is up. */
    assert(hap.mode == HID_HAPTIC_MODE_DEVICE && switches == 1 && switched_to == HID_HAPTIC_MODE_DEVICE);
    assert(!m.haptic_button_down && !m.haptic_deep_down && !m.haptic_force.button_down &&
           !m.haptic_force.deep_down && !m.haptic_force.filt_max &&
           !m.haptic_motion.press_boost_permille && key_releases == 1);
    assert(suspends[0] == 1 && resumes[0] == 1 && resumes[8] == 1);
    /* A later HID failure rolls back only the drivers that suspended. */
    suspend_error_at = 4;
    assert(dockchannel_hid_suspend(&d) == -EBUSY && !t.suspended);
    assert(resumes[0] == 2 && resumes[4] == 1 && suspends[8] == 1);
    suspend_error_at = 0;
    assert(dockchannel_hid_suspend(&d) == -EBUSY && !t.suspended);
    assert(resumes[0] == 2 && suspends[4] == 2);
    suspend_error_at = -1;
    assert(!dockchannel_hid_suspend(&d) && t.suspended);
    /* One failed resume cannot keep the other interfaces suspended. */
    resume_error_at = 4;
    assert(dockchannel_hid_resume(&d) == -EIO && !t.suspended);
    assert(resumes[0] == 3 && resumes[4] == 2 && resumes[8] == 2);
    resume_error_at = -1;
    for (unsigned n = 0; n < 3; n++) {
        hap.mode = HID_HAPTIC_MODE_HOST;
        assert(!dockchannel_hid_suspend(&d));
        assert(!dockchannel_hid_resume(&d));
        assert(hap.mode == HID_HAPTIC_MODE_DEVICE);
    }
    /* Host clicks wanted: host mode is taken again on resume. */
    haptic_press = true; switches = 0;
    assert(!dockchannel_hid_suspend(&d) && !dockchannel_hid_resume(&d));
    assert(switches == 1 && switched_to == HID_HAPTIC_MODE_HOST && hap.mode == HID_HAPTIC_MODE_HOST);
    haptic_press = false;
    /* Pending multitouch enable work is held across sleep and re-queued once. */
    m.work.pending = true; m.work.queued = 0;
    assert(!dockchannel_hid_suspend(&d) && !m.work.pending && m.work_held);
    assert(!dockchannel_hid_resume(&d) && m.work.pending && !m.work_held && m.work.queued == 1);
    m.work.pending = false;
    assert(!dockchannel_hid_suspend(&d) && !m.work_held);
    assert(!dockchannel_hid_resume(&d) && !m.work.pending && m.work.queued == 1);
    /* A report after the cancel must not leave work to replay after resume. */
    m.haptic_effects = effects;
    struct input_dev input = {.data = &h0};
    haptic_press = true; m.haptic_button_down = false; m.haptic_force.button_down = false;
    assert(!dockchannel_hid_suspend(&d) && t.suspended);
    unsigned queued = m.haptic_press_work.queued;
    HAPTIC_CLICK_CALL(&m, haptic_press_threshold, false);
    assert(m.haptic_press_work.queued == queued && !m.haptic_button_down && !m.haptic_force.button_down);
    assert(!apple_taptic_playback(&input, 0, 1) && !effects[0].work.queued);
    for (unsigned i=0; i<FF_MAX_EFFECTS; i++) assert(effects[i].work.cancels);
    struct ff_effect effect = {.id=0, .u.haptic={.hid_usage=HID_HP_WAVEFORMPRESS,.intensity=50}};
    switches=0;
    assert(apple_upload_effects(&input, &effect, NULL) == -EBUSY && !switches);
    effects[0].effect_type=HID_HP_WAVEFORMPRESS; hap.mode=HID_HAPTIC_MODE_HOST;
    assert(!apple_taptic_erase(&input,0) && !effects[0].effect_type && !switches);
    assert(!dockchannel_hid_resume(&d) && !m.haptic_suspended);
    /* Erasing the last FF effect while awake must keep HOST mode if haptic_press is on. */
    haptic_press = true; hap.mode = HID_HAPTIC_MODE_HOST; switches = 0;
    effects[0].effect_type = HID_HP_WAVEFORMPRESS;
    assert(!apple_taptic_erase(&input, 0) && !effects[0].effect_type);
    assert(hap.mode == HID_HAPTIC_MODE_HOST && !switches);
    haptic_press = false;
    /* Default device mode adds no I/O; loaded FF effects still request host. */
    haptic_press=false; hap.mode=HID_HAPTIC_MODE_DEVICE; switches=0;
    assert(!dockchannel_hid_suspend(&d) && !dockchannel_hid_resume(&d) && !switches);
    effects[0].effect_type=HID_HP_WAVEFORMPRESS;
    assert(!dockchannel_hid_suspend(&d) && !dockchannel_hid_resume(&d));
    assert(switches == 1 && switched_to == HID_HAPTIC_MODE_HOST && hap.mode == HID_HAPTIC_MODE_HOST);
    effects[0].effect_type=0;
    /* Failed restores preserve the cache value needed for a later retry. */
    switch_error=-EIO; haptic_press=true;
    assert(!dockchannel_hid_suspend(&d) && !dockchannel_hid_resume(&d));
    assert(hap.mode == HID_HAPTIC_MODE_DEVICE && haptic_press);
    haptic_press=false; hap.mode=HID_HAPTIC_MODE_HOST;
    assert(!dockchannel_hid_suspend(&d) && !dockchannel_hid_resume(&d));
    assert(hap.mode == HID_HAPTIC_MODE_HOST);
    switch_error=-EOPNOTSUPP; haptic_press=true; unsigned warned=warnings;
    assert(!dockchannel_hid_suspend(&d) && !dockchannel_hid_resume(&d));
    assert(hap.mode == HID_HAPTIC_MODE_DEVICE && warnings == warned);
    switch_error=0;
    assert(!magicmouse_reset_resume(&h0) && !m.haptic_suspended && hap.mode == HID_HAPTIC_MODE_HOST);
    ASSERT_PALM_RESET();
    assert(!magicmouse_suspend(&h4,PMSG_SUSPEND) && !magicmouse_resume(&h4));
#ifdef CHECK_DOUBLE_CLICK
    /* First press executing, first release stuck behind it. */
    struct magicmouse_force_sample down = { .max_pressure = 150, .active_fingers = 1 };
    struct magicmouse_force_sample up = {0};
    haptic_press = true;
    assert(magicmouse_haptic_click(&m, &down, false));
    assert(m.clicks[0].press.pending);
    m.clicks[0].press.pending = false;
    assert(!magicmouse_haptic_click(&m, &up, false));
    assert(m.clicks[0].release.pending);
    assert(magicmouse_haptic_click(&m, &down, false));
    assert(!magicmouse_haptic_click(&m, &up, false));
    assert(m.clicks[1].press.pending && m.clicks[1].release.pending);

    /* A full queue still reports the button. Freeing a slot mid-click
     * must not leave a lone release. The next press can reuse the slot. */
    assert(magicmouse_haptic_click(&m, &down, false));
    assert(!m.clicks[0].press.pending);
    m.clicks[0].release.pending = false;
    assert(!magicmouse_haptic_click(&m, &up, false));
    assert(!m.clicks[0].release.pending);
    assert(magicmouse_haptic_click(&m, &down, false));
    assert(m.clicks[0].press.pending);
    magicmouse_haptic_suspend(&m);
    for (unsigned i = 0; i < ARRAY_SIZE(m.clicks); i++)
        assert(!m.clicks[i].press.pending && !m.clicks[i].release.pending);
    magicmouse_haptic_resume(&m);
    assert(!m.active_click && !m.haptic_force.button_down);
#endif
    puts("MTP PM: HID notifications, rollback, all-interface resume, no request while suspended, haptic mode on resume and held enable work passed");
}
'''


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out')
    p.add_argument('--old-transport')
    p.add_argument('--old-mouse', help='negative control: production mouse source at this revision')
    args = p.parse_args()
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    source = ((ROOT / TRANSPORT).read_text() if not args.old_transport else subprocess.check_output(
        ['git', 'show', args.old_transport + ':' + TRANSPORT], cwd=ROOT, text=True))
    mouse = ((ROOT / 'drivers/hid/hid-magicmouse.c').read_text() if not args.old_mouse else
             subprocess.check_output(['git', 'show', args.old_mouse + ':drivers/hid/hid-magicmouse.c'], cwd=ROOT, text=True))
    with tempfile.TemporaryDirectory(prefix='mtp-pm-') as tmp:
        out = Path(args.out or tmp)
        out.mkdir(parents=True, exist_ok=True)
        c, exe = out/'mtp-pm.c', out/'mtp-pm'
        haptics = '\n'.join(function(mouse, name) for name in (
            'magicmouse_haptic_effects_loaded', 'magicmouse_haptic_click',
            'magicmouse_haptic_suspend', 'magicmouse_haptic_resume', 'magicmouse_switch_mode',
            'apple_upload_effects', 'apple_taptic_playback', 'apple_taptic_erase')) + '\n'
        if 'magicmouse_queue_press(' in mouse:
            haptics = (function(mouse, 'magicmouse_queue_press') + '\n' +
                       function(mouse, 'magicmouse_queue_release') + '\n' +
                       function(mouse, 'magicmouse_cancel_clicks') + '\n' + haptics)
        waveform = (WAVEFORM if ('static void magicmouse_haptic_waveform(' in mouse or
                                 'magicmouse_haptic_waveform_level(' in mouse)
                    else LEGACY_WAVEFORM)
        if 'magicmouse_mtp_reset_palms(' in mouse:
            palm_assert = '#define ASSERT_PALM_RESET() assert(palm_resets >= 2)\n'
        else:
            palm_assert = '#define ASSERT_PALM_RESET() ((void)0)\n'
        if 'magicmouse_haptic_force_step(' in mouse:
            click_call = (palm_assert + '#define CHECK_DOUBLE_CLICK\n' +
                          '#define HAPTIC_CLICK_CALL(m, p, b) do { '
                          'struct magicmouse_force_sample _s = {(p), 0, 1}; '
                          'assert(!magicmouse_haptic_click((m), &_s, (b))); } while (0)\n')
            cases = CASES.replace('.haptic_button_down = true, .haptic_deep_down = true,\n',
                                  '.haptic_button_down = false, .haptic_deep_down = false,\n')
        else:
            click_call = (palm_assert +
                          '#define HAPTIC_CLICK_CALL(m, p, b) assert(!magicmouse_haptic_click((m), (p), (b)))\n')
            cases = CASES.replace('.haptic_force = {.button_down = true, .deep_down = true, .filt_max = 200}',
                                  '.haptic_force = {0}')
        c.write_text(PREFIX.replace('static int hid_driver_suspend', click_call + waveform + haptics +
                                    function(mouse, 'magicmouse_suspend') +
                                    '\nstatic int hid_driver_suspend', 1) +
                     function(mouse, 'magicmouse_resume') + function(mouse, 'magicmouse_reset_resume') + MIDDLE +
                     function(source, 'dockchannel_hid_suspend') + '\n' +
                     function(source, 'dockchannel_hid_resume') + cases)
        subprocess.run([os.environ.get('CC', 'cc'), '-std=c11', '-Wall', '-Wextra',
                        '-Wno-unused-parameter', '-Wno-unused-function',
                        str(c), '-o', str(exe)], check=True)
        r = subprocess.run([str(exe)], capture_output=True, text=True)
        (out/'run.log').write_text(r.stdout+r.stderr)
        if args.old_transport or args.old_mouse:
            if r.returncode != -6 or 'Assertion' not in r.stderr:
                raise SystemExit('negative control did not fail its runtime assertion')
            print('MTP PM: negative control compiled and failed a runtime assertion')
        elif r.returncode:
            raise SystemExit(r.stdout+r.stderr)
        else:
            print(r.stdout, end='')


if __name__ == '__main__':
    main()
