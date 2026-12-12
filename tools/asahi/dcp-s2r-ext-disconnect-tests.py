#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Run the real dcp_s2r_ext_disconnect() link-withdrawal path against mocks.

dcp_s2r_ext_suspend() stops an external DCP firmware cold across deep sleep.
Retained-external (H17P/ext26) pipes still use dcp_external_disconnect(),
whereas non-retained firmware-27 external pipes (e.g. T8112/T8103/T8132-v27
dcpext) have no retained epoch: they must give HPD-low the firmware-27
withdrawal timeout, still call dcp_dptx_disconnect() if HPD-low fails, restore
typec_crtc_off on failure, and never latch dcp->external_error so later
suspends can retry cleanly. A Type-C pipe also rearms typec_iomfb_hpd_ready
before HPD goes low: dcp_poweron() waits on it after the wake.

--mutation names a production-code defect that the test matrix must kill.
"""
import argparse
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DCP = "drivers/gpu/drm/apple/dcp.c"

MUTATIONS = {
    "ignore-release-hold": (
        "\t\t\tif (dcp_t8132_port_held_locked(dcp))\n\t\t\t\treturn -EBUSY;\n",
        "",
    ),
    "skip-owed-release": (
        "\t\t\tif (dcp->dptxport[0].release_owed) {",
        "\t\t\tif (false && dcp->dptxport[0].release_owed) {",
    ),
    # Old bug: route every s2r_ext pipe through dcp_external_disconnect().
    "always-external": (
        "\tret = dcp_s2r_ext_disconnect(dcp);\n",
        "\tret = dcp_external_disconnect(dcp, false);\n",
    ),
    # Cap firmware-27 HPD-low wait at 1 s instead of DCP_V27_EXT_WITHDRAW_MS.
    "short-timeout": (
        "DCP_V27_EXT_WITHDRAW_MS : MSEC_PER_SEC;",
        "MSEC_PER_SEC : MSEC_PER_SEC;",
    ),
    # Give up before calling dcp_dptx_disconnect() when HPD-low times out.
    "abort-on-hpd-err": (
        "\tif (hpd_ret)\n\t\tdev_warn(",
        "\tif (hpd_ret)\n\t\treturn hpd_ret;\n\tif (0)\n\t\tdev_warn(",
    ),
    # Leave typec_crtc_off set when sleep withdrawal fails.
    "no-restore-crtc-off": (
        "\tif (set_crtc_off)\n\t\tWRITE_ONCE(dcp->typec_crtc_off, prev_crtc_off);\n",
        "\tif (0 && set_crtc_off)\n\t\tWRITE_ONCE(dcp->typec_crtc_off, prev_crtc_off);\n",
    ),
    # Leave the hotplug completion signaled from before the sleep.
    "no-hpd-rearm": (
        "\t\treinit_completion(&dcp->typec_iomfb_hpd_ready);\n\t\tprev_crtc_off =",
        "\t\tprev_crtc_off =",
    ),
    # Bypass retained-external routing for H17P.
    "skip-retained": (
        "\tbool set_crtc_off = false;\n\tbool prev_crtc_off = false;\n\tint ret;\n\n\tif (dcp_is_retained_external(dcp))\n\t\treturn dcp_external_disconnect(dcp, false);\n",
        "\tbool set_crtc_off = false;\n\tbool prev_crtc_off = false;\n\tint ret;\n",
    ),
    # Ignore tiled split port 1 during sleep link withdrawal.
    "skip-split": (
        "\tif (READ_ONCE(dcp->split.active)) {\n\t\tret = dcp_s2r_ext_withdraw_port(dcp, 1);\n",
        "\tif (0 && READ_ONCE(dcp->split.active)) {\n\t\tret = dcp_s2r_ext_withdraw_port(dcp, 1);\n",
    ),
}


def block(text, start):
    opening = text.index("{", start)
    depth = 0
    for end in range(opening, len(text)):
        depth += text[end] == "{"
        depth -= text[end] == "}"
        if not depth:
            return text[start:end + 1]
    raise AssertionError("unbalanced production block")


def function(text, name):
    match = re.search(r"\n((?:static )?[^\n;]*\b" + name + r"\([^;{}]*\)\n)\{", text)
    assert match, name
    return block(text, match.start(1))


HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint32_t u32;
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define MSEC_PER_SEC 1000U
#define DCP_FIRMWARE_V_27_0 27
#define DCP_FIRMWARE_H17P 17
#define dev_warn(...) ((void)0)
static int *mutex_enter(int *lock)
{
	assert(!*lock);
	*lock = 1;
	return lock;
}
static void mutex_exit(int **lock) { **lock = 0; }
#define scoped_guard(kind, lock) \
	for (bool once = true; once;) \
		for (int *held __attribute__((cleanup(mutex_exit))) = mutex_enter(lock); \
		     once; once = false)

struct device { int unused; };
struct completion { bool done; };
struct apple_epic_service { u32 port; };
struct dptx_port {
	struct apple_epic_service *service;
	bool connected;
	bool release_owed;
};
struct apple_dcp {
	struct device *dev;
	int fw_compat;
	int hpd_mutex;
	void *avep;
	struct { bool active; } split;
	struct dptx_port dptxport[2];
	bool retained_external;
	bool typec_output;
	bool t8132_fw27;
	bool release_pending;
	bool typec_cable_connected;
	bool typec_crtc_off;
	struct completion typec_iomfb_hpd_ready;
	bool external_stopped;
	int external_error;
};

static struct apple_dcp *active_dcp;
static char trace[128];
static size_t trace_len;
static unsigned int last_hpd_ms[2];
static int external_disconnect_ret;
static int hpd_ret_for_port[2];
static int disconnect_ret_for_port[2];
static bool hpd_saw_crtc_off[2];
static bool hpd_saw_ready[2];

static void note(const char *s)
{
	size_t n = strlen(s);
	assert(trace_len + n < sizeof(trace));
	memcpy(trace + trace_len, s, n);
	trace_len += n;
	trace[trace_len] = 0;
}

static void reset_mocks(struct apple_dcp *dcp)
{
	active_dcp = dcp;
	trace_len = 0;
	trace[0] = 0;
	memset(last_hpd_ms, 0, sizeof(last_hpd_ms));
	memset(hpd_ret_for_port, 0, sizeof(hpd_ret_for_port));
	memset(disconnect_ret_for_port, 0, sizeof(disconnect_ret_for_port));
	memset(hpd_saw_crtc_off, 0, sizeof(hpd_saw_crtc_off));
	memset(hpd_saw_ready, 0, sizeof(hpd_saw_ready));
	external_disconnect_ret = 0;
}

static void reinit_completion(struct completion *c) { c->done = false; }
static bool dcp_is_retained_external(struct apple_dcp *dcp) { return dcp->retained_external; }
static bool dcp_is_typec_output(struct apple_dcp *dcp) { return dcp->typec_output; }
static bool dcp_t8132_fw27(struct apple_dcp *dcp) { return dcp->t8132_fw27; }
static bool dcp_t8132_port_held_locked(struct apple_dcp *dcp)
{
	assert(dcp->hpd_mutex);
	return dcp->release_pending;
}
static void dcp_t8132_settle_locked(struct apple_dcp *dcp) { assert(dcp->hpd_mutex); }
static int dcp_dptx_release_locked(struct apple_dcp *dcp, u32 port)
{
	assert(dcp->hpd_mutex);
	note("R");
	dcp->dptxport[port].release_owed = false;
	return 0;
}
static bool dptx_service_available(struct dptx_port *p) { return p->service != NULL; }
static void av_service_disconnect(struct apple_dcp *dcp) { (void)dcp; note("A"); }

static int dcp_external_disconnect(struct apple_dcp *dcp, bool physical)
{
	assert(!physical);
	note("E");
	if (external_disconnect_ret)
		dcp->external_error = external_disconnect_ret;
	else
		dcp->external_stopped = true;
	return external_disconnect_ret;
}

static int dptxport_set_hpd_timeout(struct apple_epic_service *service, bool hpd,
				    unsigned int timeout_ms)
{
	char buf[8];

	assert(!hpd);
	assert(active_dcp->hpd_mutex == 0);
	last_hpd_ms[service->port] = timeout_ms;
	hpd_saw_crtc_off[service->port] = active_dcp->typec_crtc_off;
	hpd_saw_ready[service->port] = active_dcp->typec_iomfb_hpd_ready.done;
	snprintf(buf, sizeof(buf), "H%u", service->port);
	note(buf);
	return hpd_ret_for_port[service->port];
}

static int dcp_dptx_disconnect(struct apple_dcp *dcp, u32 port)
{
	char buf[8];

	assert(dcp->hpd_mutex == 0);
	snprintf(buf, sizeof(buf), "D%u", port);
	note(buf);
	if (!disconnect_ret_for_port[port])
		dcp->dptxport[port].connected = false;
	return disconnect_ret_for_port[port];
}
"""

TESTS = r"""
static int suspend_disconnect_call(struct apple_dcp *dcp)
{
	int ret;
__SUSPEND_CALL__
	return ret;
}

int main(void)
{
	struct device dev = {0};
	struct apple_epic_service svc0 = { .port = 0 };
	struct apple_epic_service svc1 = { .port = 1 };
	int av_tok = 1;

	/* 1. Retained-external (H17P) still uses dcp_external_disconnect(). */
	{
		struct apple_dcp dcp = {
			.dev = &dev,
			.fw_compat = DCP_FIRMWARE_H17P,
			.retained_external = true,
			.typec_output = true,
			.typec_cable_connected = true,
			.typec_iomfb_hpd_ready = { .done = true },
			.dptxport = { { .service = &svc0, .connected = true } },
		};
		reset_mocks(&dcp);
		assert(suspend_disconnect_call(&dcp) == 0);
		assert(strcmp(trace, "E") == 0);
		assert(dcp.typec_iomfb_hpd_ready.done);
		assert(dcp.external_stopped);
		assert(dcp.external_error == 0);

		reset_mocks(&dcp);
		external_disconnect_ret = -ETIMEDOUT;
		assert(suspend_disconnect_call(&dcp) == -ETIMEDOUT);
		assert(strcmp(trace, "E") == 0);
		assert(dcp.external_error == -ETIMEDOUT);
	}

	/*
	 * 2. Non-retained fw 27.2 Type-C: 15 s HPD-low timeout, typec_crtc_off set and
	 * typec_iomfb_hpd_ready rearmed first.
	 */
	{
		struct apple_dcp dcp = {
			.dev = &dev,
			.fw_compat = DCP_FIRMWARE_V_27_0,
			.avep = &av_tok,
			.typec_output = true,
			.typec_cable_connected = true,
			.typec_iomfb_hpd_ready = { .done = true },
			.dptxport = { { .service = &svc0, .connected = true } },
		};
		reset_mocks(&dcp);
		assert(suspend_disconnect_call(&dcp) == 0);
		assert(strcmp(trace, "AH0D0") == 0);
		assert(last_hpd_ms[0] == 15000U);
		assert(hpd_saw_crtc_off[0]);
		assert(!hpd_saw_ready[0]);
		assert(dcp.typec_crtc_off);
		assert(!dcp.typec_iomfb_hpd_ready.done);
		assert(!dcp.dptxport[0].connected);
		assert(!dcp.external_stopped);
		assert(dcp.external_error == 0);
	}

	/* 3. HPD-low timeout still releases the display and lets sleep succeed. */
	{
		struct apple_dcp dcp = {
			.dev = &dev,
			.fw_compat = DCP_FIRMWARE_V_27_0,
			.typec_output = true,
			.typec_cable_connected = true,
			.dptxport = { { .service = &svc0, .connected = true } },
		};
		reset_mocks(&dcp);
		hpd_ret_for_port[0] = -ETIMEDOUT;
		assert(suspend_disconnect_call(&dcp) == 0);
		assert(strcmp(trace, "H0D0") == 0);
		assert(last_hpd_ms[0] == 15000U);
		assert(!dcp.dptxport[0].connected);
		assert(dcp.external_error == 0);
	}

	/* 4. Release failure refuses sleep without latching external_error; retry works. */
	{
		struct apple_dcp dcp = {
			.dev = &dev,
			.fw_compat = DCP_FIRMWARE_V_27_0,
			.typec_output = true,
			.typec_cable_connected = true,
			.typec_crtc_off = false,
			.dptxport = { { .service = &svc0, .connected = true } },
		};
		reset_mocks(&dcp);
		hpd_ret_for_port[0] = -ETIMEDOUT;
		disconnect_ret_for_port[0] = -ETIMEDOUT;
		assert(suspend_disconnect_call(&dcp) == -ETIMEDOUT);
		assert(strcmp(trace, "H0D0") == 0);
		assert(dcp.external_error == 0);
		assert(!dcp.external_stopped);
		assert(!dcp.typec_crtc_off);
		assert(dcp.dptxport[0].connected);

		/* Cycle 2 retries cleanly instead of being wedged for the rest of the boot. */
		reset_mocks(&dcp);
		assert(suspend_disconnect_call(&dcp) == 0);
		assert(strcmp(trace, "H0D0") == 0);
		assert(!dcp.dptxport[0].connected);
		assert(dcp.typec_crtc_off);
	}

	/* 5. Tiled split withdraws port 1 before port 0. */
	{
		struct apple_dcp dcp = {
			.dev = &dev,
			.fw_compat = DCP_FIRMWARE_V_27_0,
			.split = { .active = true },
			.typec_output = true,
			.typec_cable_connected = true,
			.typec_iomfb_hpd_ready = { .done = true },
			.dptxport = {
				{ .service = &svc0, .connected = true },
				{ .service = &svc1, .connected = true },
			},
		};
		reset_mocks(&dcp);
		assert(suspend_disconnect_call(&dcp) == 0);
		assert(strcmp(trace, "H1D1H0D0") == 0);
		assert(last_hpd_ms[1] == 15000U && last_hpd_ms[0] == 15000U);
		assert(!hpd_saw_ready[1] && !hpd_saw_ready[0]);
		assert(!dcp.dptxport[0].connected && !dcp.dptxport[1].connected);
	}

	/* 6. Idle external DCP (no display attached): no DPTX calls, no state mutation. */
	{
		struct apple_dcp dcp = {
			.dev = &dev,
			.fw_compat = DCP_FIRMWARE_V_27_0,
			.typec_output = true,
			.typec_cable_connected = false,
		};
		reset_mocks(&dcp);
		assert(suspend_disconnect_call(&dcp) == 0);
		assert(strcmp(trace, "") == 0);
		assert(!dcp.typec_crtc_off);
		assert(!dcp.external_stopped);
	}

	/* 7. Non-Type-C output withdraws link without touching the Type-C state. */
	{
		struct apple_dcp dcp = {
			.dev = &dev,
			.fw_compat = DCP_FIRMWARE_V_27_0,
			.typec_output = false,
			.typec_cable_connected = false,
			.typec_iomfb_hpd_ready = { .done = true },
			.dptxport = { { .service = &svc0, .connected = true } },
		};
		reset_mocks(&dcp);
		assert(suspend_disconnect_call(&dcp) == 0);
		assert(strcmp(trace, "H0D0") == 0);
		assert(!dcp.typec_crtc_off);
		assert(dcp.typec_iomfb_hpd_ready.done);
		assert(!dcp.dptxport[0].connected);
	}

	/* T8132 must keep firmware running if a release reply is pending. */
	{
		struct apple_dcp dcp = {
			.dev = &dev,
			.fw_compat = DCP_FIRMWARE_V_27_0,
			.t8132_fw27 = true,
			.release_pending = true,
			.dptxport = { { .service = &svc0 } },
		};
		reset_mocks(&dcp);
		assert(suspend_disconnect_call(&dcp) == -EBUSY);
		assert(strcmp(trace, "") == 0);

		/* A refused release is owed even when HPD is already low. */
		dcp.release_pending = false;
		dcp.dptxport[0].release_owed = true;
		assert(suspend_disconnect_call(&dcp) == 0);
		assert(strcmp(trace, "R") == 0);
		assert(!dcp.dptxport[0].release_owed);
	}

	return 0;
}
"""


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mutation", choices=sorted(MUTATIONS))
    args = parser.parse_args()

    source = (ROOT / DCP).read_text()
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        assert source.count(old) == 1, f"mutation {args.mutation!r} did not match once"
        source = source.replace(old, new, 1)

    define = re.search(r"^#define DCP_V27_EXT_WITHDRAW_MS\t\d+$", source, re.M)
    assert define, "missing DCP_V27_EXT_WITHDRAW_MS"

    suspend = function(source, "dcp_s2r_ext_suspend")
    call = re.search(r"^\tret = dcp_(?:s2r_ext|external)_disconnect\([^\n]+\);$", suspend, re.M)
    assert call, "missing disconnect call in dcp_s2r_ext_suspend"

    code = "\n".join([
        HARNESS,
        define.group(0),
        function(source, "dcp_s2r_ext_withdraw_port"),
        function(source, "dcp_s2r_ext_disconnect"),
        TESTS.replace("__SUSPEND_CALL__", call.group(0)),
    ])

    with tempfile.TemporaryDirectory() as directory:
        c_path = Path(directory) / "s2r_ext_disconnect.c"
        exe_path = c_path.with_suffix("")
        c_path.write_text(code)
        subprocess.run(
            ["clang", "-std=gnu11", "-Wall", "-Werror", "-Wno-unused-function",
             "-fsanitize=address,undefined", str(c_path), "-o", str(exe_path)],
            check=True,
        )
        result = subprocess.run([str(exe_path)])
        if result.returncode:
            sys.exit(1)

    print("PASS dcp_s2r_ext_disconnect: retained-external preserved; fw27 15 s HPD-low, "
          "release after HPD error, no external_error latch, crtc_off restore, "
          "hotplug wait rearmed, split port order")


if __name__ == "__main__":
    main()
