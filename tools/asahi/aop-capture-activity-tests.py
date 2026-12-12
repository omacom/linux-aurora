#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Run the AOP microphone capture_active and ownership logic against host mocks.

Extracts the activity slot, aop_capture_gate(), aop_capture_activity_set(),
aop_capture_activity_drop(), capture_active_show() and
capture_privacy_indicator_show() verbatim from
sound/soc/apple/aop-capture-owner.h and checks, for a client that opens the
PCM directly (raw ALSA, no sound server):

- an admission with the indicator confirmed (0) reads active 1, owner
  "kernel", and wakes capture_active pollers once;
- an admission with the internal panel off and another display lit
  (APPLE_DCP_CAPTURE_PANEL_OFF) is held (0 to the driver), reads active 1 and
  owner "none", and wakes both; its release restores "kernel";
- a refusal (no display lit) reads 0 and wakes nobody;
- a failed release keeps 1, a release reads 0 and wakes pollers;
- a missing route admits capture, keeps owner "none" and reports activity
  until confirmed release for both microphones;
- after the microphone device unbinds, the slot is gone.

--no-notify, --activate-on-refusal and --always-kernel are mutants the tests
must catch.
"""
import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HEADER = ROOT / 'sound/soc/apple/aop-capture-owner.h'

NOTIFY = '\t\tsysfs_notify(&pcm->kobj, NULL, "capture_active");\n'
GATE = '\tif (!ret)\n\t\taop_capture_activity_set(mic, prop, on, false);\n'
OWNER = 'return sysfs_emit(buf, desktop ? "none\\n" : "kernel\\n");'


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
#include <stdio.h>
#include <string.h>
#include <sys/types.h>

struct kobject { int notified, owner_notified; };
struct device { struct kobject kobj; int refs; };
struct device_attribute { int unused; };
enum apple_dcp_capture_kind { APPLE_DCP_CAPTURE_CAMERA, APPLE_DCP_CAPTURE_HQ_MIC, APPLE_DCP_CAPTURE_LP_MIC };

static int aop_capture_owner_lock;
#define guard(type) (void)
#define scoped_guard(type, lock) for (int _once = ((void)(lock), 1); _once; _once = 0)
#define sysfs_emit sprintf
#define sysfs_notify(kobj, dir, attr) \
	(strcmp(attr, "capture_active") ? (kobj)->owner_notified++ : (kobj)->notified++)
#define APPLE_DCP_CAPTURE_PANEL_OFF 2

static struct device *get_device(struct device *dev) { if (dev) dev->refs++; return dev; }
static void put_device(struct device *dev) { if (dev) dev->refs--; }

static int answer, gate_calls, capture_warnings;
static bool bypass;
#define pr_warn_once(...) do { capture_warnings = 1; } while (0)
static bool apple_capture_privacy_bypassed(void) { return bypass; }

static int apple_dcp_capture_gate_of(struct device *dev, const char *prop,
				     enum apple_dcp_capture_kind kind, bool on)
{
	(void)dev; (void)prop; (void)kind; (void)on;
	gate_calls++;
	return answer;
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

int main(void)
{
	struct device mic = {}, hq = {}, lp = {};

	aop_capture_activity[0] = (struct aop_capture_activity){ .mic = &mic, .prop = HQ, .pcm = &hq };
	aop_capture_activity[1] = (struct aop_capture_activity){ .mic = &mic, .prop = LP, .pcm = &lp };
	assert(!strcmp(show(&hq), "0\n"));

	assert(!strcmp(owner(&hq), "kernel\n"));

	/* Raw ALSA, internal panel off, external monitor lit: admitted and held. */
	answer = APPLE_DCP_CAPTURE_PANEL_OFF;
	assert(aop_capture_gate(&mic, HQ, APPLE_DCP_CAPTURE_HQ_MIC, true) == 0);
	assert(!strcmp(show(&hq), "1\n") && hq.kobj.notified == 1);
	assert(!strcmp(owner(&hq), "none\n") && hq.kobj.owner_notified == 1);
	assert(!strcmp(show(&lp), "0\n") && lp.kobj.notified == 0);
	assert(!strcmp(owner(&lp), "kernel\n") && lp.kobj.owner_notified == 0);
	/* Its release gives the device back to the kernel's indicator. */
	answer = 0;
	assert(aop_capture_gate(&mic, HQ, APPLE_DCP_CAPTURE_HQ_MIC, false) == 0);
	assert(!strcmp(show(&hq), "0\n") && hq.kobj.notified == 2);
	assert(!strcmp(owner(&hq), "kernel\n") && hq.kobj.owner_notified == 2);

	/* Panel lit: the indicator is confirmed, the kernel owns it. */
	assert(aop_capture_gate(&mic, HQ, APPLE_DCP_CAPTURE_HQ_MIC, true) == 0);
	assert(!strcmp(show(&hq), "1\n") && hq.kobj.notified == 3);
	assert(!strcmp(owner(&hq), "kernel\n") && hq.kobj.owner_notified == 2);
	/* A second admission of the same stream wakes nobody. */
	assert(aop_capture_gate(&mic, HQ, APPLE_DCP_CAPTURE_HQ_MIC, true) == 0);
	assert(hq.kobj.notified == 3);

	/* No display lit: refused, nothing changes. */
	answer = -ENODEV;
	assert(aop_capture_gate(&mic, LP, APPLE_DCP_CAPTURE_LP_MIC, true) == -ENODEV);
	assert(!strcmp(show(&lp), "0\n") && lp.kobj.notified == 0);

	/* A failed release keeps the indicator, so capture_active stays 1. */
	answer = -EIO;
	assert(aop_capture_gate(&mic, HQ, APPLE_DCP_CAPTURE_HQ_MIC, false) == -EIO);
	assert(!strcmp(show(&hq), "1\n") && hq.kobj.notified == 3);
	answer = 0;
	assert(aop_capture_gate(&mic, HQ, APPLE_DCP_CAPTURE_HQ_MIC, false) == 0);
	assert(!strcmp(show(&hq), "0\n") && hq.kobj.notified == 4);

	/* Missing routes delegate both indicators to the compositor. */
	aop_capture_activity[0].no_indicator_route = true;
	aop_capture_activity[1].no_indicator_route = true;
	assert(!strcmp(owner(&hq), "none\n") && !strcmp(owner(&lp), "none\n"));
	answer = 1;
	assert(aop_capture_gate(&mic, HQ, APPLE_DCP_CAPTURE_HQ_MIC, true) == 0);
	assert(aop_capture_gate(&mic, LP, APPLE_DCP_CAPTURE_LP_MIC, true) == 0);
	assert(!strcmp(show(&hq), "1\n") && hq.kobj.notified == 5);
	assert(!strcmp(show(&lp), "1\n") && lp.kobj.notified == 1);
	assert(!strcmp(owner(&hq), "none\n") && hq.kobj.owner_notified == 2);
	assert(!strcmp(owner(&lp), "none\n") && lp.kobj.owner_notified == 0);
	assert(aop_capture_gate(&mic, HQ, APPLE_DCP_CAPTURE_HQ_MIC, false) == 0);
	assert(aop_capture_gate(&mic, LP, APPLE_DCP_CAPTURE_LP_MIC, false) == 0);
	assert(!strcmp(show(&hq), "0\n") && hq.kobj.notified == 6);
	assert(!strcmp(show(&lp), "0\n") && lp.kobj.notified == 2);
	assert(!strcmp(owner(&hq), "none\n") && !strcmp(owner(&lp), "none\n"));

	/* The microphone device unbinds: its slot is gone. */
	aop_capture_activity_drop(&aop_capture_activity[0]);
	answer = 0;
	assert(aop_capture_gate(&mic, HQ, APPLE_DCP_CAPTURE_HQ_MIC, true) == 0);
	assert(!strcmp(show(&hq), "0\n") && hq.kobj.notified == 6);

	assert(hq.refs == 0 && lp.refs == 0);
	puts("PASS: capture_active and ownership follow admission and release, raw ALSA included");

	/* Simulate a new boot with both microphones gated and the test flag set. */
	hq = (struct device){};
	lp = (struct device){};
	aop_capture_activity[0] = (struct aop_capture_activity){ .mic = &mic, .prop = HQ, .pcm = &hq };
	aop_capture_activity[1] = (struct aop_capture_activity){ .mic = &mic, .prop = LP, .pcm = &lp };
	gate_calls = 0;
	bypass = true;
	answer = -ENODEV;
	assert(!strcmp(owner(&hq), "none\n") && !strcmp(owner(&lp), "none\n"));
	assert(aop_capture_gate(&mic, HQ, APPLE_DCP_CAPTURE_HQ_MIC, true) == 0);
	assert(aop_capture_gate(&mic, LP, APPLE_DCP_CAPTURE_LP_MIC, true) == 0);
	assert(capture_warnings == 1);
	assert(!strcmp(show(&hq), "1\n") && hq.kobj.notified == 1);
	assert(!strcmp(show(&lp), "1\n") && lp.kobj.notified == 1);
	assert(!strcmp(owner(&hq), "none\n") && !strcmp(owner(&lp), "none\n"));
	assert(aop_capture_gate(&mic, HQ, APPLE_DCP_CAPTURE_HQ_MIC, false) == 0);
	assert(!strcmp(show(&hq), "0\n") && !strcmp(show(&lp), "1\n"));
	assert(aop_capture_gate(&mic, LP, APPLE_DCP_CAPTURE_LP_MIC, false) == 0);
	assert(!strcmp(show(&lp), "0\n") && !strcmp(owner(&lp), "none\n"));
	assert(hq.kobj.notified == 2 && lp.kobj.notified == 2);
	assert(hq.kobj.owner_notified == 0 && lp.kobj.owner_notified == 0);
	assert(gate_calls == 0 && hq.refs == 0 && lp.refs == 0);
	puts("PASS: boot flag tracks both microphones without taking a display slot");
	return 0;
}
'''


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--out', type=Path)
    ap.add_argument('--no-notify', action='store_true')
    ap.add_argument('--activate-on-refusal', action='store_true')
    ap.add_argument('--always-kernel', action='store_true')
    args = ap.parse_args()

    src = HEADER.read_text()
    parts = [extract_struct(src, 'aop_capture_activity'),
             '#define AOP_CAPTURE_ACTIVITY_SLOTS 2',
             'static struct aop_capture_activity aop_capture_activity[AOP_CAPTURE_ACTIVITY_SLOTS];',
             extract_fn(src, 'capture_active_show'),
             extract_fn(src, 'capture_privacy_indicator_show'),
             extract_fn(src, 'aop_capture_activity_drop'),
             extract_fn(src, 'aop_capture_activity_set'),
             extract_fn(src, 'aop_capture_gate')]
    code = '\n\n'.join(parts)
    assert code.count(NOTIFY) == 1 and code.count(GATE) == 1 and code.count(OWNER) == 1
    if args.no_notify:
        code = code.replace(NOTIFY, '')
    if args.activate_on_refusal:
        code = code.replace(GATE, '\taop_capture_activity_set(mic, prop, on, false);\n')
    if args.always_kernel:
        code = code.replace(OWNER, 'return sysfs_emit(buf, desktop && 0 ? "none\\n" : "kernel\\n");')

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
