#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Verify idle-off external DCPs stay powered off during system shutdown."""

from __future__ import annotations

import argparse
import re
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DCP_C = ROOT / "drivers/gpu/drm/apple/dcp.c"
IOMFB_T = ROOT / "drivers/gpu/drm/apple/iomfb_template.c"

MUTATIONS: dict[str, tuple[str, str, str]] = {
    "wake-on-shutdown": (
        "dcp.c",
        "\treturn system_state == SYSTEM_RUNNING ||\n"
        "\t       (dcp->t6041_ext_idle && !dcp_hibernating());",
        "\treturn true;",
    ),
    "drop-ext-idle-domains-off": (
        "dcp.c",
        "\t       (dcp->dpms_powered_off || dcp->ext_idle_domains_off) &&",
        "\t       dcp->dpms_powered_off &&",
    ),
    "drop-s2r-fw-down-iomfb": (
        "iomfb_template.c",
        "\tif (READ_ONCE(dcp->crashed) || READ_ONCE(dcp->s2r_fw_down)) {",
        "\tif (READ_ONCE(dcp->crashed)) {",
    ),
}

HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

typedef uint32_t u32;
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define dev_info(dev, fmt, ...) do { (void)(dev); } while (0)
#define dev_warn(dev, fmt, ...) do { (void)(dev); } while (0)
#define msecs_to_jiffies(ms) (ms)
#define kzalloc_obj(x) calloc(1, sizeof(x))

#define DCP_FW_NAME(x) x##_test
#define DCP_FW_DESKTOP_26(v) 0
#define DCP_FW_H17(v) 0
#define DCP_POWER_OOB 0

enum system_states {
	SYSTEM_BOOTING,
	SYSTEM_SCHEDULING,
	SYSTEM_FREEING_INITMEM,
	SYSTEM_RUNNING,
	SYSTEM_HALT,
	SYSTEM_POWER_OFF,
	SYSTEM_RESTART,
	SYSTEM_SUSPEND,
};

static enum system_states system_state = SYSTEM_RUNNING;
static bool fake_hibernating;

struct device { int dummy; };
struct apple_rtkit { int id; };
struct completion { int done; };
struct kref { int ref; };

struct dcp_set_power_state_req_test { int dummy; };
struct dcp_wait_cookie {
	u32 status;
	struct completion done;
	struct kref refcount;
};

struct apple_dcp {
	struct device *dev;
	bool dpms_powered_off;
	bool ext_idle_domains_off;
	bool s2r_fw_down;
	bool crashed;
	bool t6041_ext_idle;
	bool retain_dma;
	bool quiescing;
	struct apple_rtkit *rtk;
};

static int free_calls;
static int retain_free_calls;
static int set_power_state_calls;

static bool dcp_hibernating(void) { return fake_hibernating; }
static void dcp_ext272_unbind_native(struct apple_dcp *dcp) { (void)dcp; }
static void apple_rtkit_free(struct apple_rtkit *rtk) { (void)rtk; free_calls++; }
static void apple_rtkit_free_retaining_buffers(struct apple_rtkit *rtk) { (void)rtk; retain_free_calls++; }
static void init_completion(struct completion *c) { c->done = 0; }
static void kref_init(struct kref *k) { k->ref = 1; }
static void kref_get(struct kref *k) { k->ref++; }
static void release_wait_cookie(struct kref *k) { (void)k; }
static void kref_put(struct kref *k, void (*rel)(struct kref *)) { if (--k->ref == 0) rel(k); }
static void complete_set_powerstate(struct apple_dcp *dcp, void *cookie) { (void)dcp; (void)cookie; }
static void dcp_set_power_state(struct apple_dcp *dcp, int mode, void *req,
				void (*cb)(struct apple_dcp *, void *), void *cookie)
{
	(void)dcp; (void)mode; (void)req; (void)cb; (void)cookie;
	set_power_state_calls++;
}
static unsigned long wait_for_completion_timeout(struct completion *c, unsigned long t)
{
	(void)c; (void)t;
	return 0;
}
static bool dcp_power_stop_confirmed(struct dcp_wait_cookie *c) { (void)c; return false; }
static void dcp_release_all_retained_framebuffers(struct apple_dcp *dcp) { (void)dcp; }
static bool dcp_indicator_scanout_held(struct apple_dcp *dcp) { (void)dcp; return false; }
static void dcp_indicator_swap_reset(struct apple_dcp *dcp) { (void)dcp; }

%s

int main(void)
{
	struct device dev = {};
	struct apple_rtkit rtk = { .id = 1 };
	struct apple_dcp dcp = { .dev = &dev };

	/* 1. Runtime unbind wakes idle-off external DCP and frees RTKit buffers. */
	system_state = SYSTEM_RUNNING;
	dcp.t6041_ext_idle = false;
	dcp.ext_idle_domains_off = true;
	dcp.s2r_fw_down = true;
	dcp.rtk = &rtk;
	assert(dcp_unbind_wakes_ext_idle(&dcp));
	assert(!dcp_shutdown_domains_off(&dcp));
	dcp_release_rtkit(&dcp);
	assert(free_calls == 1 && retain_free_calls == 0);

	/* 2. Shutdown keeps non-t6041 idle-off external DCP powered off and retains RTKit buffers. */
	free_calls = retain_free_calls = 0;
	system_state = SYSTEM_RESTART;
	dcp.t6041_ext_idle = false;
	dcp.dpms_powered_off = false;
	dcp.ext_idle_domains_off = true;
	dcp.s2r_fw_down = true;
	dcp.rtk = &rtk;
	assert(!dcp_unbind_wakes_ext_idle(&dcp));
	assert(dcp_shutdown_domains_off(&dcp));
	dcp_release_rtkit(&dcp);
	assert(free_calls == 0 && retain_free_calls == 1);

	/* 3. t6041_ext_idle still wakes on non-hibernation shutdown, skips on hibernation. */
	dcp.t6041_ext_idle = true;
	fake_hibernating = false;
	assert(dcp_unbind_wakes_ext_idle(&dcp));
	fake_hibernating = true;
	assert(!dcp_unbind_wakes_ext_idle(&dcp));

	/* 4. iomfb_shutdown skips 1s set_power_state wait when s2r_fw_down is set (even if !crashed). */
	set_power_state_calls = 0;
	dcp.crashed = false;
	dcp.s2r_fw_down = true;
	iomfb_shutdown_test(&dcp);
	assert(set_power_state_calls == 0);

	/* 5. Live DCP still sends scanout stop and frees RTKit buffers. */
	free_calls = retain_free_calls = set_power_state_calls = 0;
	dcp.crashed = false;
	dcp.s2r_fw_down = false;
	dcp.ext_idle_domains_off = false;
	dcp.dpms_powered_off = false;
	dcp.rtk = &rtk;
	iomfb_shutdown_test(&dcp);
	assert(set_power_state_calls == 1);
	assert(!dcp_shutdown_domains_off(&dcp));
	dcp_release_rtkit(&dcp);
	assert(free_calls == 1 && retain_free_calls == 0);

	return 0;
}
"""


def function(source: str, sig_re: str) -> str:
    match = re.search(sig_re, source, re.M)
    assert match, f"missing function matching {sig_re}"
    depth = 0
    for idx in range(match.start(), len(source)):
        if source[idx] == "{":
            depth += 1
        elif source[idx] == "}":
            depth -= 1
            if depth == 0:
                return source[match.start() : idx + 1]
    raise AssertionError(f"unterminated function {sig_re}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mutation", choices=sorted(MUTATIONS))
    args = parser.parse_args()

    dcp_src = DCP_C.read_text()
    iomfb_src = IOMFB_T.read_text()

    if args.mutation:
        fname, old, new = MUTATIONS[args.mutation]
        if fname == "dcp.c":
            assert old in dcp_src, f"mutation target missing in dcp.c: {args.mutation}"
            dcp_src = dcp_src.replace(old, new, 1)
        else:
            assert old in iomfb_src, f"mutation target missing in iomfb_template.c: {args.mutation}"
            iomfb_src = iomfb_src.replace(old, new, 1)

    extracted = "\n\n".join([
        function(dcp_src, r"^static bool dcp_shutdown_domains_off\([^\n]*\n\{"),
        function(dcp_src, r"^static bool dcp_unbind_wakes_ext_idle\([^\n]*\n\{"),
        function(dcp_src, r"^static void dcp_release_rtkit\([^\n]*\n\{"),
        function(iomfb_src, r"^void DCP_FW_NAME\(iomfb_shutdown\)\([^\n]*\n\{"),
    ])

    with tempfile.TemporaryDirectory(prefix="dcp-shutdown-idle-") as d:
        c_path = Path(d) / "test.c"
        bin_path = Path(d) / "test"
        c_path.write_text(HARNESS % extracted)
        cc_cmd = ["cc", "-Wall", "-Wextra", "-Werror", "-O2"]
        if args.mutation:
            cc_cmd.extend(["-Wno-unused-function", "-Wno-unused-parameter"])
        cc_cmd.extend([str(c_path), "-o", str(bin_path)])
        subprocess.run(cc_cmd, check=True)
        rc = subprocess.run([str(bin_path)]).returncode
        if rc != 0:
            return rc if rc > 0 else 1

    print("PASS dcp-shutdown-idle: idle-off external DCP stays off at shutdown, no dark DART detach, no 1s IOMFB timeout")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
