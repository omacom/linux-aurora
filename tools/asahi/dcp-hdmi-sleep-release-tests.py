#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Run the actual fixed-HDMI sleep release and replug over their cases.

A firmware 27 external DCP refuses a deep sleep while a DPTX port is
connected. A display on a USB-C port is released before the sleep
(dcp_fabric_sleep_release()); one on the fixed HDMI output is released by
dcp_fabric_hdmi_sleep_release() (the link and HPD toward the firmware, under
the fabric lock), and dcp_v27_hdmi_replug() sets the output up and connects it
again from the HPD level at the sleep's end, because the HPD of an attached
HDMI display stays high and no edge comes.

The fixture builds both functions from drivers/gpu/drm/apple against a small
model and checks what is released, what is marked and what is connected again.

--mutation names a change to the production functions that the matrix must
kill.
"""
import argparse
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
FABRIC = "drivers/gpu/drm/apple/dcp-fabric.c"
V27 = "drivers/gpu/drm/apple/dcp-v27-sleep.inc"

MUTATIONS = {
    # Release a USB-C route's display here too (it is dcp_fabric_sleep_release()'s).
    "ignore-route": ("dcp->hdmi_hpd || dcp->active_typec_route ||", "dcp->hdmi_hpd ||"),
    # Release an output that drives no display.
    "ignore-connected": ("dcp->active_typec_route ||\n\t    !READ_ONCE(dcp->dptxport[0].connected))",
                         "dcp->active_typec_route)"),
    # Leave the output unmarked when the firmware refused the HPD low (the desktop was told
    # of the unplug already: nothing would connect the attached display again).
    "no-mark-on-error": ("\tWRITE_ONCE(dcp->sleep_v27_hdmi, true);\n\treturn ret ?: 1;",
                         "\tif (ret)\n\t\treturn ret;\n\tWRITE_ONCE(dcp->sleep_v27_hdmi, true);\n\treturn 1;"),
    # Leave the port connected after a refused HPD low: the reconnect skips a connected port.
    "no-release-on-refusal": ("\tif (ret && READ_ONCE(dcp->dptxport[0].connected)) {", "\tif (0) {"),
    # Release outside the fabric lock.
    "no-fabric-lock": ("\tguard(mutex)(&dcp_typec_fabric_lock);\n\tif (!dcp->fixed_phy", "\tif (!dcp->fixed_phy"),
    # Never connect the released display again.
    "no-reconnect": ("\tdcp_fixed_hdmi_reconnect(dcp, false);\n", ""),
    # Connect without setting the output (PHY, crossbar) up first.
    "no-reinit": ("\tdcp_fabric_hdmi_reinit(dcp, \"after its release for the sleep\");\n", ""),
    # Keep the mark after the replug (the next sleep skips the HPD check for nothing).
    "keep-mark": ("\tWRITE_ONCE(dcp->sleep_v27_hdmi, false);\n\tif (down)", "\tif (down)"),
    # Connect on a processor that stays down.
    "connect-when-down": ("\tif (down)\n\t\treturn true;\n", ""),
}

HARNESS = r'''
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
typedef int64_t s64;
typedef int64_t ktime_t;
typedef uint32_t u32;
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
static bool dcp_typec_fabric_lock;
static bool *lock_acquire(bool *held)
{
	if (*held)
		abort();
	*held = true;
	return held;
}
static void lock_release(bool **held) { **held = false; }
#define guard(kind) bool *__attribute__((cleanup(lock_release))) held_ = lock_acquire
static ktime_t now;
static ktime_t ktime_get(void) { return now; }
static s64 ktime_ms_delta(ktime_t a, ktime_t b) { return a - b; }
struct device { int unused; };
struct platform_device { struct device dev; };
struct phy { int unused; };
struct gpio_desc { int level; };
struct dptx_port { bool connected; };
static bool announced_disconnected;
struct apple_dcp_typec_route { int unused; };
struct apple_dcp {
	struct device *dev;
	struct platform_device pdev;
	struct phy *fixed_phy;
	struct gpio_desc *hdmi_hpd;
	struct apple_dcp_typec_route *active_typec_route;
	struct dptx_port dptxport[2];
	bool sleep_v27_hdmi;
};
static struct apple_dcp *the_dcp;
static struct platform_device *to_platform_device(struct device *dev) { (void)dev; return &the_dcp->pdev; }
#define dev_warn(dev, ...) ((void)(dev), printf(__VA_ARGS__))
static int disconnects, disconnect_ret, releases, release_ret, reinits, reconnects, order, reinit_at, reconnect_at;
static bool locked_at_disconnect, locked_at_release;
static int dcp_dptx_disconnect_oob(struct platform_device *pdev, u32 port)
{
	(void)pdev;
	disconnects++;
	locked_at_disconnect = dcp_typec_fabric_lock;
	now += 7;
	/* As dcp_dptx_drop_oob(): the desktop hears of it before the firmware's HPD low. */
	announced_disconnected = true;
	/* As dcp_dptx_drop_oob(): a refused HPD low returns before the port's release. */
	if (disconnect_ret)
		return disconnect_ret;
	the_dcp->dptxport[port].connected = false;
	return 0;
}
static int dcp_dptx_disconnect(struct apple_dcp *dcp, u32 port)
{
	releases++;
	locked_at_release = dcp_typec_fabric_lock;
	if (release_ret)
		return release_ret;
	dcp->dptxport[port].connected = false;
	return 0;
}
static void dcp_fabric_hdmi_reinit(struct apple_dcp *dcp, const char *why)
{
	(void)dcp; (void)why;
	reinits++;
	reinit_at = ++order;
}
static void dcp_fixed_hdmi_reconnect(struct apple_dcp *dcp, bool poweroff_unplugged)
{
	(void)poweroff_unplugged;
	reconnects++;
	reconnect_at = ++order;
	/* As dcp_dptx_connect_raw(): a port still connected is skipped, nothing announced. */
	if (dcp->dptxport[0].connected)
		return;
	if (dcp->hdmi_hpd->level) {
		dcp->dptxport[0].connected = true;
		announced_disconnected = false;
	}
}
@@FUNCS@@
int main(void)
{
	struct device dev;
	struct phy phy;
	struct gpio_desc hpd = { .level = 1 };
	struct apple_dcp_typec_route route;
	struct apple_dcp d;
	s64 ms[2];
	int fail = 0, ret;

#define RESET() do { d = (struct apple_dcp){ .dev = &dev, .fixed_phy = &phy, .hdmi_hpd = &hpd }; \
	d.dptxport[0].connected = true; hpd.level = 1; the_dcp = &d; disconnects = reinits = reconnects = 0; \
	disconnect_ret = release_ret = releases = 0; announced_disconnected = false; order = reinit_at = reconnect_at = 0; locked_at_disconnect = locked_at_release = false; \
	ms[0] = ms[1] = -1; } while (0)
#define CHECK(name, cond) do { if (!(cond)) { printf("FAIL line %d %s\n", __LINE__, name); fail++; } \
	else printf("ok %s\n", name); } while (0)

	/* An HDMI display on the fixed output: released under the lock, marked, timed. */
	RESET(); ret = dcp_fabric_hdmi_sleep_release(&d, ms);
	CHECK("hdmi display released", ret == 1 && disconnects == 1 && !d.dptxport[0].connected);
	CHECK("released under the fabric lock", locked_at_disconnect && !dcp_typec_fabric_lock);
	CHECK("release marked", d.sleep_v27_hdmi);
	CHECK("release timed", ms[0] == 7 && ms[1] == 0);
	/* A USB-C route on the pipeline: not this function's to release. */
	RESET(); d.active_typec_route = &route; ret = dcp_fabric_hdmi_sleep_release(&d, ms);
	CHECK("usb-c route left alone", ret == 0 && disconnects == 0 && !d.sleep_v27_hdmi && d.dptxport[0].connected);
	/* Nothing driven: nothing released. */
	RESET(); d.dptxport[0].connected = false; ret = dcp_fabric_hdmi_sleep_release(&d, ms);
	CHECK("no display, nothing released", ret == 0 && disconnects == 0 && !d.sleep_v27_hdmi);
	/* A dcpext with no fixed output, or no HDMI HPD. */
	RESET(); d.fixed_phy = NULL; ret = dcp_fabric_hdmi_sleep_release(&d, ms);
	CHECK("no fixed phy", ret == 0 && disconnects == 0 && !d.sleep_v27_hdmi);
	RESET(); d.hdmi_hpd = NULL; ret = dcp_fabric_hdmi_sleep_release(&d, ms);
	CHECK("no hdmi hpd", ret == 0 && disconnects == 0 && !d.sleep_v27_hdmi);
	/* The firmware refuses the HPD low: the error refuses the sleep, nothing marked. */
	RESET(); disconnect_ret = -16; ret = dcp_fabric_hdmi_sleep_release(&d, ms);
	CHECK("refused HPD low returned, port released, marked", ret == -16 && releases == 1 &&
	      !d.dptxport[0].connected && d.sleep_v27_hdmi);
	CHECK("port released under the fabric lock", locked_at_release);
	/* ... and the refusal's unwind connects the attached display again. */
	ret = dcp_v27_hdmi_replug(&d, false);
	CHECK("refused HPD low: display connected again", ret == 1 && reconnects == 1 &&
	      d.dptxport[0].connected && !announced_disconnected && !d.sleep_v27_hdmi);

	/* The port's release fails too: still marked, the error returned, nothing more forced. */
	RESET(); disconnect_ret = -16; release_ret = -5; ret = dcp_fabric_hdmi_sleep_release(&d, ms);
	CHECK("refused HPD low and release: error returned, marked", ret == -16 && releases == 1 &&
	      d.dptxport[0].connected && d.sleep_v27_hdmi);
	/* A released display is not released twice. */
	RESET(); dcp_fabric_hdmi_sleep_release(&d, ms);
	CHECK("accepted HPD low: no second release", releases == 0);

	/* The sleep's end: set up again, then connected from the HPD level, mark cleared. */
	RESET(); dcp_fabric_hdmi_sleep_release(&d, ms); ret = dcp_v27_hdmi_replug(&d, false);
	CHECK("replug reports the release", ret == 1);
	CHECK("output set up before the connect", reinits == 1 && reconnects == 1 && reinit_at < reconnect_at);
	CHECK("display connected again", d.dptxport[0].connected && !announced_disconnected);
	CHECK("mark cleared", !d.sleep_v27_hdmi);
	/* Unplugged during the sleep: still asked, the HPD decides (reported gone). */
	RESET(); dcp_fabric_hdmi_sleep_release(&d, ms); hpd.level = 0; ret = dcp_v27_hdmi_replug(&d, false);
	CHECK("unplugged in sleep: reconnect decides by HPD", ret == 1 && reconnects == 1 && !d.dptxport[0].connected);
	/* The processor stays down: nothing connected, mark cleared. */
	RESET(); dcp_fabric_hdmi_sleep_release(&d, ms); ret = dcp_v27_hdmi_replug(&d, true);
	CHECK("down: nothing connected", ret == 1 && reinits == 0 && reconnects == 0 && !d.sleep_v27_hdmi);
	/* Nothing released: the replug does nothing (a USB-C display's sleep end). */
	RESET(); ret = dcp_v27_hdmi_replug(&d, false);
	CHECK("no release, no replug", ret == 0 && reinits == 0 && reconnects == 0);
	/* A second replug after the first (wake after a refused attempt) does nothing. */
	RESET(); dcp_fabric_hdmi_sleep_release(&d, ms); dcp_v27_hdmi_replug(&d, false);
	ret = dcp_v27_hdmi_replug(&d, false);
	CHECK("replug once", ret == 0 && reconnects == 1);
	printf("%d failures\n", fail);
	return fail != 0;
}
'''


def extract(path, ret, name):
    src = (ROOT / path).read_text()
    m = re.search(r'^(?:static )?%s %s\(.*?^}\n' % (re.escape(ret), re.escape(name)), src, re.S | re.M)
    if not m:
        sys.exit(f"{name} not found in {path}")
    return m.group(0)


def run(mutation):
    funcs = (extract(FABRIC, "int", "dcp_fabric_hdmi_sleep_release") + "\n" +
             extract(V27, "bool", "dcp_v27_hdmi_replug"))
    if mutation:
        old, new = MUTATIONS[mutation]
        if funcs.count(old) != 1:
            sys.exit(f"mutation {mutation} does not apply exactly once")
        funcs = funcs.replace(old, new)
    with tempfile.TemporaryDirectory() as tmp:
        c = Path(tmp) / "t.c"
        exe = Path(tmp) / "t"
        c.write_text(HARNESS.replace("@@FUNCS@@", funcs))
        flags = ["-std=gnu11", "-Wall"] + ([] if mutation else ["-Werror"])
        subprocess.run([os.environ.get("CC", "cc"), *flags, "-o", exe, c], check=True)
        r = subprocess.run([exe], capture_output=True, text=True)
        return r.returncode != 0, r.stdout + r.stderr


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mutation", choices=sorted(MUTATIONS))
    a = ap.parse_args()
    bad, out = run(a.mutation)
    print(out, end="")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
