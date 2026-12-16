#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Run the AOP microphone capture_active and ownership logic against host mocks.

Extracts the activity slot, the gate slot, aop_capture_gate(),
aop_capture_activity_set(), aop_capture_activity_drop(),
aop_capture_privacy_cover(), capture_active_show() and
capture_privacy_indicator_show() verbatim from
sound/soc/apple/aop-capture-owner.h, mocks the capture privacy core
(capture_privacy_acquire/cover/release) and checks, for a client that opens
the PCM directly (raw ALSA, no sound server):

- an admission the kernel covers reads active 1, owner "kernel", and wakes
  capture_active pollers once;
- an admission the core admits uncovered by the kernel (internal panel off,
  another display lit: COVER_DESKTOP) reads active 1 and owner "none", and
  wakes both; its release restores "kernel";
- a cover change while capturing (cover_changed) flips the owner and wakes
  only its pollers;
- a refusal (no display lit, or not confirmed in time) reads 0, wakes nobody
  and holds no handle; the drivers only ever see -ENODEV or -ETIMEDOUT;
- a second admission of the same gate is refused (-EBUSY) and wakes nobody;
- a release reads 0, wakes pollers and gives the handle back;
- a missing route admits capture without a handle, keeps owner "none" and
  reports activity until the release, for both microphones;
- a routed microphone reads "none" while the core makes no claim for its
  display (mode 0, or no display driver), and "kernel" again once it does;
- after the microphone device unbinds, the slot is gone and its display
  reference is put.

--no-notify, --activate-on-refusal, --always-kernel, --stale-revoke,
--drop-cancel-first and --no-detach-pcm are mutants the tests must catch.
"""
import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HEADER = ROOT / 'sound/soc/apple/aop-capture-owner.h'

NOTIFY = '\t\tsysfs_notify(&pcm->kobj, NULL, "capture_active");\n'
GATE = '\t\tif (IS_ERR(h))\n\t\t\treturn '
OWNER = 'return sysfs_emit(buf, desktop ? "none\\n" : "kernel\\n");'

STALE = '/* No revoke of it can come any more; drop one still queued. */\n\t\t\tWRITE_ONCE(slot->revoked, false);'
DROP_CANCEL = '\tcancel_work_sync(&slot->revoke);\n\tguard(mutex)(&aop_capture_gate_lock);\n\t*slot = (struct aop_capture_gate_slot){};'
DETACH_CLEAR = '\t\tif (had_pcm)\n\t\t\tWRITE_ONCE(slot->pcm, NULL);'


def extract_fn(src: str, name: str) -> str:
    idx = src.index(name + '(')
    start = src.rfind('\n', 0, idx) + 1
    brace = src.index('{', idx)
    depth = 0
    for pos in range(brace, len(src)):
        if src[pos] == '{':
            depth += 1
        elif src[pos] == '}':
            depth -= 1
            if depth == 0:
                return src[start:pos + 1]
    raise AssertionError(f'unterminated {name}')


def extract_struct(src: str, name: str) -> str:
    start = src.index(f'struct {name} {{')
    return src[start:src.index('};', start) + 2]


PRELUDE = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/types.h>

struct kobject { int notified, owner_notified; };
struct device_node { int refs; };
struct device { struct kobject kobj; int refs; struct device_node *of_node; };
struct device_attribute { int unused; };
struct work_struct { int initialized; int queued; };
struct snd_pcm { int dummy; };
struct fwnode_handle;
enum capture_privacy_kind { CAPTURE_PRIVACY_CAMERA = 1, CAPTURE_PRIVACY_MIC = 2, CAPTURE_PRIVACY_MIC_RAW = 4 };
enum capture_privacy_cover { CAPTURE_PRIVACY_COVER_NONE, CAPTURE_PRIVACY_COVER_KERNEL, CAPTURE_PRIVACY_COVER_DESKTOP };
struct capture_privacy_consumer_ops {
	void (*revoke)(void *data);
	void (*cover_changed)(void *data, enum capture_privacy_cover cover);
};
struct capture_privacy_handle { int held; void (*revoke)(void *data); void *data; };

static int aop_capture_owner_lock, aop_capture_gate_lock;
static int gate_lock_depth;
static int *_lock_enter(int *lock) { if (lock == &aop_capture_gate_lock) gate_lock_depth++; return lock; }
static void _lock_cleanup(int **lockp) { if (*lockp == &aop_capture_gate_lock) gate_lock_depth--; }
#define _GUARD_VAR(line) _guard_##line
#define _GUARD_NAME(line) _GUARD_VAR(line)
#define guard(type) int *_GUARD_NAME(__LINE__) __attribute__((cleanup(_lock_cleanup))) = _lock_enter
#define scoped_guard(type, lock) \
	for (int *_g __attribute__((cleanup(_lock_cleanup))) = _lock_enter(lock), _once = 1; \
	     _once; _once = 0)
#define sysfs_emit sprintf
#define sysfs_notify(kobj, dir, attr) \
	(strcmp(attr, "capture_active") ? (kobj)->owner_notified++ : (kobj)->notified++)
#define INIT_WORK(w, fn) do { (w)->initialized = 1; (w)->queued = 0; (void)(fn); } while (0)
static int revoke_works;
static int cancel_calls;
static void (*on_cancel_work)(struct work_struct *w);
static void schedule_work(struct work_struct *w)
{
	assert(w->initialized);
	w->queued = 1;
	revoke_works++;
}
static void cancel_work_sync(struct work_struct *w)
{
	assert(gate_lock_depth == 0);
	assert(w->initialized);
	cancel_calls++;
	if (on_cancel_work)
		on_cancel_work(w);
	w->queued = 0;
}
#define WRITE_ONCE(x, v) ((x) = (v))
#define READ_ONCE(x) (x)
#define IS_ERR(p) ((uintptr_t)(p) >= (uintptr_t)-4095)
#define PTR_ERR(p) ((long)(intptr_t)(p))
#define ERR_PTR(e) ((void *)(intptr_t)(e))

static void aop_capture_revoke_work(struct work_struct *work) { (void)work; }
static struct device *get_device(struct device *dev) { if (dev) dev->refs++; return dev; }
static void put_device(struct device *dev) { if (dev) dev->refs--; }

/* The gate property: present on a gated board, a phandle to the display. */
static bool wired = true;
static struct device_node display;
static bool of_property_present(const struct device_node *np, const char *prop)
{
	(void)np; (void)prop;
	return wired;
}
static struct device_node *of_parse_phandle(const struct device_node *np, const char *prop, int i)
{
	(void)np; (void)prop; (void)i;
	display.refs++;
	return &display;
}
static void of_node_put(struct device_node *np) { if (np) np->refs--; }
static struct fwnode_handle *of_fwnode_handle(struct device_node *np) { return (void *)np; }
static struct device_node *of_node_get(struct device_node *np) { if (np) np->refs++; return np; }
/* Whether the core claims the display: mode 1/2 and a display driver that can show the indicator. */
static bool claims = true;
static bool capture_privacy_claims(struct fwnode_handle *fw, enum capture_privacy_kind kind)
{
	assert(kind == CAPTURE_PRIVACY_MIC);
	return fw && claims;
}

/* The capture privacy core: refuses with @answer, else admits with @cover. */
static int answer;
static enum capture_privacy_cover cover = CAPTURE_PRIVACY_COVER_KERNEL;
static struct capture_privacy_handle handles[4];
static int held;
static bool revoke_on_release;
static struct capture_privacy_handle *
capture_privacy_acquire(struct device *dev, struct fwnode_handle *fw, enum capture_privacy_kind kind,
			const struct capture_privacy_consumer_ops *ops, void *data)
{
	(void)dev; (void)fw; (void)kind;
	assert(ops->cover_changed);
	if (answer)
		return ERR_PTR(answer);
	for (unsigned int i = 0; i < 4; i++)
		if (!handles[i].held) {
			handles[i].held = 1;
			handles[i].revoke = ops->revoke;
			handles[i].data = data;
			held++;
			return &handles[i];
		}
	assert(0);
	return NULL;
}
static enum capture_privacy_cover capture_privacy_cover(struct capture_privacy_handle *h)
{
	assert(h && h->held);
	return cover;
}
static void capture_privacy_release(struct capture_privacy_handle *h)
{
	if (!h)
		return;
	assert(h->held);
	/* Simulate a display cp_revoke() landing just before release takes panel->ctl. */
	if (revoke_on_release && h->revoke) {
		revoke_on_release = false;
		h->revoke(h->data);
	}
	h->held = 0;
	h->revoke = NULL;
	h->data = NULL;
	held--;
}
'''

MAIN = r'''
static const char *show(struct device *pcm)
{
	static char buf[8];

	capture_active_show(pcm, NULL, buf);
	return buf;
}

static const char *owner(struct device *pcm)
{
	static char buf[8];

	capture_privacy_indicator_show(pcm, NULL, buf);
	return buf;
}

#define HQ "apple,hpai-indicator"
#define LP "apple,lpai-indicator"
#define MIC CAPTURE_PRIVACY_MIC

static struct device *closing_mic;
static int closing_acquire_ret;
static void check_closing_refuses_acquire(struct work_struct *w)
{
	(void)w;
	closing_acquire_ret = aop_capture_gate(closing_mic, HQ, MIC, true);
}

int main(void)
{
	struct device mic = {}, hq = {}, lp = {};
	struct snd_pcm pcm_hq = {};

	aop_capture_activity[0] = (struct aop_capture_activity){ .mic = &mic, .prop = HQ,
		.pcm = get_device(&hq), .display = of_parse_phandle(mic.of_node, HQ, 0) };
	aop_capture_activity[1] = (struct aop_capture_activity){ .mic = &mic, .prop = LP,
		.pcm = get_device(&lp), .display = of_parse_phandle(mic.of_node, LP, 0) };
	assert(!strcmp(show(&hq), "0\n"));
	assert(!strcmp(owner(&hq), "kernel\n"));
	/* Mode 0 or no display driver: the core makes no claim, the files read "none". */
	claims = false;
	assert(!strcmp(owner(&hq), "none\n") && !strcmp(owner(&lp), "none\n"));
	claims = true;
	assert(!strcmp(owner(&hq), "kernel\n"));

	/* Raw ALSA, internal panel off, external monitor lit: admitted, the desktop's. */
	cover = CAPTURE_PRIVACY_COVER_DESKTOP;
	assert(aop_capture_gate(&mic, HQ, MIC, true) == 0 && held == 1);
	assert(!strcmp(show(&hq), "1\n") && hq.kobj.notified == 1);
	assert(!strcmp(owner(&hq), "none\n") && hq.kobj.owner_notified == 1);
	assert(!strcmp(show(&lp), "0\n") && lp.kobj.notified == 0);
	assert(!strcmp(owner(&lp), "kernel\n") && lp.kobj.owner_notified == 0);
	/* The panel relit: the core moves the cover to the kernel. */
	aop_capture_privacy_cover(&aop_capture_gates[0], CAPTURE_PRIVACY_COVER_KERNEL);
	assert(!strcmp(owner(&hq), "kernel\n") && hq.kobj.owner_notified == 2);
	assert(!strcmp(show(&hq), "1\n") && hq.kobj.notified == 1);
	/* And dark again. */
	aop_capture_privacy_cover(&aop_capture_gates[0], CAPTURE_PRIVACY_COVER_DESKTOP);
	assert(!strcmp(owner(&hq), "none\n") && hq.kobj.owner_notified == 3);
	/* Its release gives the device back to the kernel's indicator. */
	assert(aop_capture_gate(&mic, HQ, MIC, false) == 0 && held == 0);
	assert(!strcmp(show(&hq), "0\n") && hq.kobj.notified == 2);
	assert(!strcmp(owner(&hq), "kernel\n") && hq.kobj.owner_notified == 4);

	/* Panel lit: the indicator is confirmed, the kernel owns it. */
	cover = CAPTURE_PRIVACY_COVER_KERNEL;
	assert(aop_capture_gate(&mic, HQ, MIC, true) == 0 && held == 1);
	assert(!strcmp(show(&hq), "1\n") && hq.kobj.notified == 3);
	assert(!strcmp(owner(&hq), "kernel\n") && hq.kobj.owner_notified == 4);
	/* A second admission of the same gate is refused and wakes nobody. */
	assert(aop_capture_gate(&mic, HQ, MIC, true) == -EBUSY && held == 1);
	assert(hq.kobj.notified == 3);

	/* No display lit: refused, nothing changes, no handle held. */
	answer = -ENODEV;
	assert(aop_capture_gate(&mic, LP, MIC, true) == -ENODEV && held == 1);
	assert(!strcmp(show(&lp), "0\n") && lp.kobj.notified == 0);
	/* Not confirmed in time: the drivers see -ETIMEDOUT. */
	answer = -ETIMEDOUT;
	assert(aop_capture_gate(&mic, LP, MIC, true) == -ETIMEDOUT && held == 1);
	assert(!strcmp(show(&lp), "0\n") && lp.kobj.notified == 0);
	/* Any other refusal reads as no indicator. */
	answer = -EPERM;
	assert(aop_capture_gate(&mic, LP, MIC, true) == -ENODEV && held == 1);
	assert(!strcmp(show(&lp), "0\n") && lp.kobj.notified == 0);
	/* Releasing a refused gate is a no-op. */
	answer = 0;
	assert(aop_capture_gate(&mic, LP, MIC, false) == 0 && lp.kobj.notified == 0);

	/* The release of the admitted stream. */
	assert(aop_capture_gate(&mic, HQ, MIC, false) == 0 && held == 0);
	assert(!strcmp(show(&hq), "0\n") && hq.kobj.notified == 4);

	/* Missing routes delegate both indicators to the desktop: activity only, no handle. */
	wired = false;
	aop_capture_activity[0].no_indicator_route = true;
	aop_capture_activity[1].no_indicator_route = true;
	assert(!strcmp(owner(&hq), "none\n") && !strcmp(owner(&lp), "none\n"));
	assert(aop_capture_gate(&mic, HQ, MIC, true) == 0 && held == 0);
	assert(aop_capture_gate(&mic, LP, MIC, true) == 0 && held == 0);
	assert(!strcmp(show(&hq), "1\n") && hq.kobj.notified == 5);
	assert(!strcmp(show(&lp), "1\n") && lp.kobj.notified == 1);
	assert(!strcmp(owner(&hq), "none\n") && hq.kobj.owner_notified == 4);
	assert(!strcmp(owner(&lp), "none\n") && lp.kobj.owner_notified == 0);
	assert(aop_capture_gate(&mic, HQ, MIC, false) == 0 && held == 0);
	assert(aop_capture_gate(&mic, LP, MIC, false) == 0 && held == 0);
	assert(!strcmp(show(&hq), "0\n") && hq.kobj.notified == 6);
	assert(!strcmp(show(&lp), "0\n") && lp.kobj.notified == 2);
	assert(!strcmp(owner(&hq), "none\n") && !strcmp(owner(&lp), "none\n"));
	wired = true;
	aop_capture_activity[0].no_indicator_route = false;
	aop_capture_activity[1].no_indicator_route = false;

	/* A revoke still queued when its admission ends must not stop the next stream. */
	assert(aop_capture_gate(&mic, HQ, MIC, true) == 0 && held == 1);
	aop_capture_privacy_revoke(&aop_capture_gates[0]);
	assert(revoke_works == 1 && aop_capture_gates[0].revoked);
	assert(aop_capture_gate(&mic, HQ, MIC, false) == 0 && held == 0);
	assert(!aop_capture_gates[0].revoked);
	hq.kobj.notified = 6;

	/* The microphone device unbinds: its slot is gone. */
	aop_capture_activity_drop(&aop_capture_activity[0]);
	assert(aop_capture_gate(&mic, HQ, MIC, true) == 0);
	assert(!strcmp(show(&hq), "0\n") && hq.kobj.notified == 6);
	assert(aop_capture_gate(&mic, HQ, MIC, false) == 0 && held == 0);

	aop_capture_activity_drop(&aop_capture_activity[1]);
	assert(hq.refs == 0 && lp.refs == 0 && display.refs == 0);

	/*
	 * Card disconnect detaches slot->pcm and drains queued revoke work before ALSA
	 * frees the PCM, while keeping the privacy handle held until firmware stops.
	 */
	aop_capture_gate_pcm(&mic, HQ, &pcm_hq);
	assert(aop_capture_gates[0].pcm == &pcm_hq);
	assert(aop_capture_gate(&mic, HQ, MIC, true) == 0 && held == 1);
	aop_capture_privacy_revoke(&aop_capture_gates[0]);
	assert(aop_capture_gates[0].revoke.queued == 1);
	aop_capture_gate_detach_pcm(&aop_capture_gates[0]);
	assert(aop_capture_gates[0].pcm == NULL);
	assert(aop_capture_gates[0].revoke.queued == 0);
	assert(held == 1 && aop_capture_gates[0].h != NULL);
	/* Idempotent when called again on card free. */
	int prev_cancels = cancel_calls;
	aop_capture_gate_detach_pcm(&aop_capture_gates[0]);
	assert(cancel_calls == prev_cancels);

	/*
	 * Unbind drop must release slot->h BEFORE cancelling revoke work so a revoke
	 * arriving right before release is drained before *slot is zeroed, and any
	 * concurrent acquisition while closing is refused with -ENODEV.
	 */
	revoke_on_release = true;
	closing_mic = &mic;
	closing_acquire_ret = 0;
	on_cancel_work = check_closing_refuses_acquire;
	aop_capture_gate_drop(&aop_capture_gates[0]);
	on_cancel_work = NULL;
	assert(!revoke_on_release);
	assert(closing_acquire_ret == -ENODEV);
	assert(held == 0);
	assert(aop_capture_gates[0].mic == NULL);
	assert(aop_capture_gates[0].h == NULL);
	assert(aop_capture_gates[0].revoke.queued == 0);
	assert(gate_lock_depth == 0);
	puts("PASS: capture_active, ownership and unbind teardown follow admission, cover, detach and release");
	return 0;
}
'''


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--out', type=Path)
    ap.add_argument('--no-notify', action='store_true')
    ap.add_argument('--activate-on-refusal', action='store_true')
    ap.add_argument('--always-kernel', action='store_true')
    ap.add_argument('--stale-revoke', action='store_true')
    ap.add_argument('--drop-cancel-first', action='store_true')
    ap.add_argument('--no-detach-pcm', action='store_true')
    args = ap.parse_args()

    src = HEADER.read_text()
    parts = [extract_struct(src, 'aop_capture_activity'),
             '#define AOP_CAPTURE_ACTIVITY_SLOTS 2',
             'static struct aop_capture_activity aop_capture_activity[AOP_CAPTURE_ACTIVITY_SLOTS];',
             extract_struct(src, 'aop_capture_gate_slot'),
             '#define AOP_CAPTURE_GATE_SLOTS 2',
             'static struct aop_capture_gate_slot aop_capture_gates[AOP_CAPTURE_GATE_SLOTS];',
             extract_fn(src, 'capture_active_show'),
             extract_fn(src, 'capture_privacy_indicator_show'),
             extract_fn(src, 'aop_capture_activity_drop'),
             extract_fn(src, 'aop_capture_activity_set'),
             extract_fn(src, 'aop_capture_privacy_cover'),
             extract_fn(src, 'aop_capture_privacy_revoke'),
             'static const struct capture_privacy_consumer_ops aop_capture_privacy_ops = {\n'
             '\t.revoke = aop_capture_privacy_revoke,\n'
             '\t.cover_changed = aop_capture_privacy_cover,\n};',
             extract_fn(src, 'aop_capture_gate_slot'),
             extract_fn(src, 'aop_capture_gate'),
             extract_fn(src, 'aop_capture_gate_pcm'),
             extract_fn(src, 'aop_capture_gate_detach_pcm'),
             extract_fn(src, 'aop_capture_gate_drop')]
    code = '\n\n'.join(parts)
    assert all(code.count(x) == 1 for x in (NOTIFY, GATE, OWNER, STALE, DROP_CANCEL, DETACH_CLEAR))
    if args.no_notify:
        code = code.replace(NOTIFY, '')
    if args.activate_on_refusal:
        code = code.replace(GATE, '\t\tif (IS_ERR(h) && (aop_capture_activity_set(mic, prop, on, false), 1))\n\t\t\treturn ')
    if args.stale_revoke:
        code = code.replace(STALE, '')
    if args.always_kernel:
        code = code.replace(OWNER, 'return sysfs_emit(buf, desktop && 0 ? "none\\n" : "kernel\\n");')
    if args.drop_cancel_first:
        code = code.replace(
            extract_fn(src, 'aop_capture_gate_drop'),
            'static void aop_capture_gate_drop(void *data)\n{\n'
            '\tstruct aop_capture_gate_slot *slot = data;\n\n'
            '\tcancel_work_sync(&slot->revoke);\n'
            '\tscoped_guard(mutex, &aop_capture_gate_lock) {\n'
            '\t\tcapture_privacy_release(slot->h);\n'
            '\t\tassert(!slot->revoke.queued);\n'
            '\t\t*slot = (struct aop_capture_gate_slot){};\n'
            '\t}\n}'
        )
    if args.no_detach_pcm:
        code = code.replace(DETACH_CLEAR, '')

    with tempfile.TemporaryDirectory() as tmp:
        work = args.out or Path(tmp)
        work.mkdir(parents=True, exist_ok=True)
        c = work / 'aop-capture-activity.c'
        exe = work / 'aop-capture-activity'
        c.write_text(PRELUDE + code + MAIN)
        subprocess.run(['cc', '-std=gnu11', '-Wall', '-Werror', '-Wno-unused-function',
                        '-o', str(exe), str(c)], check=True)
        return subprocess.run([str(exe)]).returncode


if __name__ == '__main__':
    sys.exit(main())
