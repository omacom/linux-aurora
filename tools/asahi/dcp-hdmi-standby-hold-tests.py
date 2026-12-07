#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Replay the held HDMI unplug of a powered-off display in standby.

The held-unplug branch of dcpep_cb_hotplug() (drivers/gpu/drm/apple/
iomfb_template.c) and dcp_hdmi_off_unplug_work() (drivers/gpu/drm/apple/dcp.c)
are extracted unchanged and compiled under ASan and UBSan against a model of
delayed work on a millisecond clock, a scripted HPD line and a recorder for
disconnected_hpd_event(). Each case gives the firmware's hotplug callbacks and
the HPD level over time:

- one unplug, HPD low throughout: reported at the 3 s deadline;
- the same unplug reported again every 2 s with HPD low: still reported at
  3 s (a repeated callback must not move the deadline);
- a standby pulse (HPD low for 1 s, then high again with a replug callback):
  nothing reported;
- low, replug at 1 s, low again at 2.5 s: reported 3 s after the second
  unplug, not at the first one's deadline;
- the HPD read fails once at the deadline (-EIO), then reads low: reported at
  the retry 500 ms later;
- the HPD read fails at the deadline, then reads high: nothing reported;
- the hold ends (DPMS wake clears hdmi_crtc_off) before the deadline: nothing
  reported, and no check left pending.

--mutation NAME mutates the source; a failing case (FAIL line N, exit 1) is the kill:
  mod-delayed-work   requeue with mod_delayed_work() (each callback moves the deadline)
  no-replug-cancel   drop the cancel on a replug while held
  error-is-high      treat a failed HPD read as HPD high (the unplug is lost)
"""
import argparse
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
IOMFB = 'drivers/gpu/drm/apple/iomfb_template.c'
DCP = 'drivers/gpu/drm/apple/dcp.c'
INTERNAL = 'drivers/gpu/drm/apple/dcp-internal.h'


def define(src, name):
    m = re.search(rf'^#define {name}\s+(\d+)', src, re.M)
    if not m:
        sys.exit(f'{name} not found in {INTERNAL}')
    return m.group(1)


def hotplug_branch(src):
    start = src.index('\tif (!(*connected) && READ_ONCE(dcp->hdmi_crtc_off)) {')
    end_marker = '\t\tcancel_delayed_work(&dcp->hdmi_off_unplug_wq);\n'
    end = src.index(end_marker, start) + len(end_marker)
    return src[start:end]


def function(src, name):
    m = re.search(rf'^static void {name}\(struct work_struct \*work\)\n\{{\n.*?^\}}\n', src, re.M | re.S)
    if not m:
        sys.exit(f'{name}() not found in {DCP}')
    return m.group(0)


HARNESS = r'''
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef unsigned long long u64;
#define EIO 5
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define guard(t) guard_##t
#define guard_mutex(l) (void)(l)
#define dev_dbg(...) do { } while (0)
#define dev_info(...) do { } while (0)
#define msecs_to_jiffies(ms) ((long)(ms))
#define system_dfl_wq NULL

struct work_struct { int unused; };
struct delayed_work { struct work_struct work; bool pending; long due; };
struct mutex { int unused; };
struct apple_connector { int id; };
struct gpio_desc { int unused; };

struct apple_dcp {
	void *dev;
	bool hdmi_crtc_off;
	void *active_typec_route;
	struct gpio_desc *hdmi_hpd;
	struct apple_connector *fixed_connector;
	struct mutex hdmi_off_lock;
	struct delayed_work hdmi_off_unplug_wq;
	int mode_state, vblank_wq;
};

static long now;
static long reported = -1;
static int reports;
static int (*hpd_at)(long t);

static struct delayed_work *to_delayed_work(struct work_struct *w)
{
	return container_of(w, struct delayed_work, work);
}

static bool queue_delayed_work(void *wq, struct delayed_work *dw, long delay)
{
	(void)wq;
	if (dw->pending)
		return false;
	dw->pending = true;
	dw->due = now + delay;
	return true;
}

static bool mod_delayed_work(void *wq, struct delayed_work *dw, long delay)
{
	(void)wq;
	dw->pending = true;
	dw->due = now + delay;
	return true;
}

static bool cancel_delayed_work(struct delayed_work *dw)
{
	bool was = dw->pending;

	dw->pending = false;
	return was;
}

static int gpiod_get_value_cansleep(struct gpio_desc *d)
{
	(void)d;
	return hpd_at(now);
}

static void disconnected_hpd_event(struct apple_connector *c)
{
	(void)c;
	reports++;
	if (reported < 0)
		reported = now;
}

static void dcp_mode_invalidate(int *s) { (void)s; }
static void schedule_work(int *w) { (void)w; }

#define DCP_HDMI_OFF_UNPLUG_MS @UNPLUG@
#define DCP_HDMI_OFF_RETRY_MS @RETRY@

static void hotplug(struct apple_dcp *dcp, u64 *connected)
{
@BRANCH@
}

@WORKER@

/* Scripted HPD levels per case */
static int hpd_low(long t) { (void)t; return 0; }
static int hpd_pulse(long t) { return t >= 1000; }
static int hpd_low_high_low(long t) { return t >= 1000 && t < 2500; }
static int hpd_eio_then_low(long t) { return t >= 3000 && t < 3500 ? -EIO : 0; }
static int hpd_eio_then_high(long t) { return t >= 3000 && t < 3500 ? -EIO : 1; }

struct event { long t; int kind; }; /* 0 unplug cb, 1 replug cb, 2 hold end (DPMS wake) */

static int run(int line, const char *name, int (*hpd)(long), const struct event *ev, int nev,
	       long want, int want_reports)
{
	struct apple_connector hdmi = { 1 };
	struct gpio_desc gpio;
	struct apple_dcp dcp;
	int i = 0;

	memset(&dcp, 0, sizeof(dcp));
	dcp.hdmi_crtc_off = true;
	dcp.hdmi_hpd = &gpio;
	dcp.fixed_connector = &hdmi;
	hpd_at = hpd;
	reported = -1;
	reports = 0;
	for (now = 0; now <= 20000; now++) {
		for (; i < nev && ev[i].t == now; i++) {
			u64 c = ev[i].kind == 1;

			if (ev[i].kind == 2) {
				dcp.hdmi_crtc_off = false;
				cancel_delayed_work(&dcp.hdmi_off_unplug_wq);
			} else {
				hotplug(&dcp, &c);
			}
		}
		if (dcp.hdmi_off_unplug_wq.pending && dcp.hdmi_off_unplug_wq.due <= now) {
			dcp.hdmi_off_unplug_wq.pending = false;
			dcp_hdmi_off_unplug_work(&dcp.hdmi_off_unplug_wq.work);
		}
	}
	if (reported != want || reports != want_reports || dcp.hdmi_off_unplug_wq.pending) {
		printf("FAIL line %d: %s: reported at %ld ms (%d times), want %ld ms (%d), pending %d\n",
		       line, name, reported, reports, want, want_reports, dcp.hdmi_off_unplug_wq.pending);
		return 1;
	}
	printf("ok %s\n", name);
	return 0;
}

#define N(a) ((int)(sizeof(a) / sizeof((a)[0])))
#define RUN(...) run(__LINE__, __VA_ARGS__)

int main(void)
{
	static const struct event once[] = { { 0, 0 } };
	static const struct event repeated[] = { { 0, 0 }, { 2000, 0 }, { 4000, 0 }, { 6000, 0 },
						 { 8000, 0 }, { 10000, 0 } };
	static const struct event pulse[] = { { 0, 0 }, { 1000, 1 } };
	static const struct event twice[] = { { 0, 0 }, { 1000, 1 }, { 2500, 0 } };
	static const struct event wake[] = { { 0, 0 }, { 1500, 2 } };
	int fails = 0;

	fails += RUN("one unplug, HPD low", hpd_low, once, N(once), 3000, 1);
	fails += RUN("unplug repeated every 2 s, HPD low", hpd_low, repeated, N(repeated), 3000, 1);
	fails += RUN("standby pulse", hpd_pulse, pulse, N(pulse), -1, 0);
	fails += RUN("unplug, replug, unplug", hpd_low_high_low, twice, N(twice), 5500, 1);
	fails += RUN("HPD read fails, then low", hpd_eio_then_low, once, N(once), 3500, 1);
	fails += RUN("HPD read fails, then high", hpd_eio_then_high, once, N(once), -1, 0);
	fails += RUN("hold ends before the deadline", hpd_low, wake, N(wake), -1, 0);
	return fails ? 1 : 0;
}
'''

MUTATIONS = {
    'mod-delayed-work': (IOMFB, 'queue_delayed_work(system_dfl_wq, &dcp->hdmi_off_unplug_wq,',
                         'mod_delayed_work(system_dfl_wq, &dcp->hdmi_off_unplug_wq,'),
    'no-replug-cancel': (IOMFB, '\tif (*connected && READ_ONCE(dcp->hdmi_crtc_off))\n', '\tif (0)\n'),
    'error-is-high': (DCP, '\tif (hpd < 0) {', '\tif (hpd < 0 && 0) {'),
}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    ap.add_argument('--cc', default='cc')
    args = ap.parse_args()

    src = {p: (ROOT / p).read_text() for p in (IOMFB, DCP, INTERNAL)}
    branch = hotplug_branch(src[IOMFB])
    worker = function(src[DCP], 'dcp_hdmi_off_unplug_work')
    if args.mutation:
        path, old, new = MUTATIONS[args.mutation]
        target = branch if path == IOMFB else worker
        if old not in target:
            sys.exit(f'mutation {args.mutation}: pattern not found')
        if path == IOMFB:
            branch = branch.replace(old, new)
        else:
            worker = worker.replace(old, new)

    c = (HARNESS.replace('@UNPLUG@', define(src[INTERNAL], 'DCP_HDMI_OFF_UNPLUG_MS'))
                .replace('@RETRY@', define(src[INTERNAL], 'DCP_HDMI_OFF_RETRY_MS'))
                .replace('@BRANCH@', branch).replace('@WORKER@', worker))
    with tempfile.TemporaryDirectory() as d:
        cfile, exe = Path(d) / 'replay.c', Path(d) / 'replay'
        cfile.write_text(c)
        subprocess.run([args.cc, '-std=gnu11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function',
                        '-fsanitize=address,undefined', '-fno-sanitize-recover=all', '-g',
                        '-o', str(exe), str(cfile)], check=True)
        r = subprocess.run([str(exe)], capture_output=True, text=True)
    print(r.stdout, end='')
    sys.exit(r.returncode)


if __name__ == '__main__':
    main()
