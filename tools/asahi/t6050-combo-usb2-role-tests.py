#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host regression tests for T6050 combo PHY USB2 role switching after quiesce.

Compiles the real combo_restart_quiesced_usb(), combo_usb2_start(),
combo_usb2_mode(), and combo_reset_deassert() bodies extracted from
drivers/phy/apple/atc-t6050-combo.h against a lightweight state stub.
"""

import argparse
from pathlib import Path
import resource
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sleep_test_utils import function  # noqa: E402

resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
ROOT = Path(__file__).resolve().parents[2]
COMBO = ROOT / "drivers/phy/apple/atc-t6050-combo.h"

HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stddef.h>
#include <string.h>

typedef uint32_t u32;
#define BIT(n) (1U << (n))
#define container_of(ptr, type, member) \
	((type *)((char *)(ptr) - offsetof(type, member)))
#define lockdep_assert_held(x) ((void)(x))
#define guard(kind) int _guard_unused __attribute__((unused)) = (int)(uintptr_t)
#define dev_err(...) ((void)0)

enum phy_mode {
	PHY_MODE_INVALID = 0,
	PHY_MODE_USB_HOST,
	PHY_MODE_USB_DEVICE,
	PHY_MODE_DP,
};

enum typec_orientation {
	TYPEC_ORIENTATION_NONE = 0,
	TYPEC_ORIENTATION_NORMAL,
	TYPEC_ORIENTATION_REVERSE,
};

enum combo_mode {
	COMBO_SAFE = 0,
	COMBO_USB,
	COMBO_CIO,
	COMBO_DP2,
	COMBO_DP4,
};

struct reset_controller_dev { int dummy; };
struct phy { void *drvdata; };
static inline void *phy_get_drvdata(struct phy *phy) { return phy->drvdata; }

struct t6050_dp {
	int lock;
	void *dev;
	void *banks[45];
	void *usb2_host;
	int usb_platform;
	int usb_io;
	struct reset_controller_dev reset;
	enum combo_mode combo_mode;
	enum typec_orientation orientation;
	bool faulted;
	bool s2idle_frozen;
	bool controller_active;
	bool pipe_active;
	bool usb_prepared;
	bool cio_prepared;
	bool enabled;
	bool usb2_active;
	bool usb2_device;
	bool aon_kept;
};

static int g_stop_calls;
static int g_start_calls;
static enum combo_mode g_last_start_mode;
static bool g_start_saw_device;
static int g_stop_ret;
static int g_start_ret;
static int g_usb2_host_run_calls;
static int g_usb2_host_run_ret;
static int g_tunable_calls;
static int g_sig_calls;
static int g_pipe_mask_calls;

static int combo_stop(struct t6050_dp *dp, bool keep_aon)
{
	(void)keep_aon;
	g_stop_calls++;
	if (g_stop_ret) {
		dp->faulted = true;
		return g_stop_ret;
	}
	dp->usb_prepared = false;
	dp->cio_prepared = false;
	dp->usb2_active = false;
	dp->combo_mode = COMBO_SAFE;
	return 0;
}

static int combo_start(struct t6050_dp *dp, enum combo_mode mode)
{
	g_start_calls++;
	g_last_start_mode = mode;
	g_start_saw_device = dp->usb2_device;
	if (g_start_ret) {
		dp->faulted = true;
		return g_start_ret;
	}
	dp->usb2_active = true;
	if (mode == COMBO_USB)
		dp->usb_prepared = true;
	else if (mode == COMBO_CIO)
		dp->cio_prepared = true;
	else
		dp->enabled = true;
	dp->combo_mode = mode;
	return 0;
}

#define APPLE_T6050_USB_RUN(plat, seq) ({ \
	(void)(plat); \
	g_usb2_host_run_calls++; \
	g_usb2_host_run_ret; \
})

static void apple_tunable_apply(void *bank, void *tunable)
{
	(void)bank;
	(void)tunable;
	g_tunable_calls++;
}

static void combo_usb2_signature(struct t6050_dp *dp)
{
	(void)dp;
	g_sig_calls++;
}

static void apple_t6050_usb_mask(int *io, unsigned int bank, u32 off, u32 mask, u32 val)
{
	(void)io;
	(void)bank;
	(void)off;
	(void)mask;
	(void)val;
	g_pipe_mask_calls++;
}

/* ACTUAL_COMBO_FUNCTIONS */

static void reset_env(struct t6050_dp *dp, struct phy *phy)
{
	memset(dp, 0, sizeof(*dp));
	phy->drvdata = dp;
	g_stop_calls = 0;
	g_start_calls = 0;
	g_last_start_mode = COMBO_SAFE;
	g_start_saw_device = false;
	g_stop_ret = 0;
	g_start_ret = 0;
	g_usb2_host_run_calls = 0;
	g_usb2_host_run_ret = 0;
	g_tunable_calls = 0;
	g_sig_calls = 0;
	g_pipe_mask_calls = 0;
}

/* 1. Same-plug host -> gadget switch after host power-off quiesced COMBO_USB. */
static void test_same_plug_host_to_gadget_after_quiesce(void)
{
	struct t6050_dp dp;
	struct phy phy;
	reset_env(&dp, &phy);

	dp.combo_mode = COMBO_USB;
	dp.orientation = TYPEC_ORIENTATION_NORMAL;
	dp.usb_prepared = false;
	dp.usb2_active = false;
	dp.usb2_device = false;

	int ret = combo_usb2_mode(&phy, PHY_MODE_USB_DEVICE, 0);
	assert(ret == 0);
	assert(g_stop_calls == 1);
	assert(g_start_calls == 1);
	assert(g_last_start_mode == COMBO_USB);
	assert(g_start_saw_device == true);
	assert(dp.usb_prepared == true);
	assert(dp.usb2_active == true);
	assert(dp.usb2_device == true);
	assert(g_usb2_host_run_calls == 0);

	/* Subsequent reset_control_deassert() must not restart COMBO_USB again. */
	ret = combo_reset_deassert(&dp.reset, 0);
	assert(ret == 0);
	assert(g_stop_calls == 1);
	assert(g_start_calls == 1);
	assert(dp.controller_active == true);
	assert(g_pipe_mask_calls == 3);
	printf("PASS: same_plug_host_to_gadget_after_quiesce\n");
}

/* 2. Host refused-sleep recovery via combo_reset_deassert() still works. */
static void test_host_refused_sleep_reset_deassert(void)
{
	struct t6050_dp dp;
	struct phy phy;
	reset_env(&dp, &phy);

	dp.combo_mode = COMBO_USB;
	dp.orientation = TYPEC_ORIENTATION_REVERSE;
	dp.usb_prepared = false;
	dp.usb2_active = false;
	dp.usb2_device = false;

	int ret = combo_reset_deassert(&dp.reset, 0);
	assert(ret == 0);
	assert(g_stop_calls == 1);
	assert(g_start_calls == 1);
	assert(g_last_start_mode == COMBO_USB);
	assert(g_start_saw_device == false);
	assert(dp.usb_prepared == true);
	assert(dp.usb2_active == true);
	assert(dp.controller_active == true);
	printf("PASS: host_refused_sleep_reset_deassert\n");
}

/* 3. Real sleep (COMBO_SAFE) stays -ENOLINK and restores usb2_device. */
static void test_combo_safe_enolink_restores_usb2_device(void)
{
	struct t6050_dp dp;
	struct phy phy;
	reset_env(&dp, &phy);

	dp.combo_mode = COMBO_SAFE;
	dp.orientation = TYPEC_ORIENTATION_NORMAL;
	dp.usb2_device = false;

	int ret = combo_usb2_mode(&phy, PHY_MODE_USB_DEVICE, 0);
	assert(ret == -ENOLINK);
	assert(g_stop_calls == 0);
	assert(g_start_calls == 0);
	assert(dp.usb2_device == false);
	printf("PASS: combo_safe_enolink_restores_usb2_device\n");
}

/* 4. Unplugged, s2idle_frozen, and quiesced DP2 must never restart. */
static void test_guarded_states_never_restart(void)
{
	struct t6050_dp dp;
	struct phy phy;

	/* Unplugged */
	reset_env(&dp, &phy);
	dp.combo_mode = COMBO_USB;
	dp.orientation = TYPEC_ORIENTATION_NONE;
	assert(combo_usb2_mode(&phy, PHY_MODE_USB_DEVICE, 0) == -ENOLINK);
	assert(g_stop_calls == 0 && g_start_calls == 0 && dp.usb2_device == false);

	/* s2idle_frozen */
	reset_env(&dp, &phy);
	dp.combo_mode = COMBO_USB;
	dp.orientation = TYPEC_ORIENTATION_NORMAL;
	dp.s2idle_frozen = true;
	assert(combo_usb2_mode(&phy, PHY_MODE_USB_DEVICE, 0) == -ENOLINK);
	assert(g_stop_calls == 0 && g_start_calls == 0 && dp.usb2_device == false);

	/* Quiesced DP2 (must not disturb DisplayPort without DCP retrain) */
	reset_env(&dp, &phy);
	dp.combo_mode = COMBO_DP2;
	dp.orientation = TYPEC_ORIENTATION_NORMAL;
	dp.enabled = false;
	assert(combo_usb2_mode(&phy, PHY_MODE_USB_DEVICE, 0) == -ENOLINK);
	assert(g_stop_calls == 0 && g_start_calls == 0 && dp.usb2_device == false);
	printf("PASS: guarded_states_never_restart\n");
}

/* 5. Restart failure maps errors cleanly and rolls back usb2_device. */
static void test_restart_failure_rollback(void)
{
	struct t6050_dp dp;
	struct phy phy;

	reset_env(&dp, &phy);
	dp.combo_mode = COMBO_USB;
	dp.orientation = TYPEC_ORIENTATION_NORMAL;
	g_start_ret = -ETIMEDOUT;
	assert(combo_usb2_mode(&phy, PHY_MODE_USB_DEVICE, 0) == -EIO);
	assert(dp.usb2_device == false);

	reset_env(&dp, &phy);
	dp.combo_mode = COMBO_USB;
	dp.orientation = TYPEC_ORIENTATION_NORMAL;
	g_start_ret = -ENOLINK;
	assert(combo_usb2_mode(&phy, PHY_MODE_USB_DEVICE, 0) == -ENOLINK);
	assert(dp.usb2_device == false);
	printf("PASS: restart_failure_rollback\n");
}

/* 6. Active PHY live host <-> device switch updates signature in place. */
static void test_active_phy_live_role_switch(void)
{
	struct t6050_dp dp;
	struct phy phy;
	reset_env(&dp, &phy);

	dp.combo_mode = COMBO_USB;
	dp.orientation = TYPEC_ORIENTATION_NORMAL;
	dp.usb_prepared = true;
	dp.usb2_active = true;
	dp.usb2_device = false;

	assert(combo_usb2_mode(&phy, PHY_MODE_USB_DEVICE, 0) == 0);
	assert(g_stop_calls == 0 && g_start_calls == 0);
	assert(g_tunable_calls == 0 && g_sig_calls == 1);
	assert(dp.usb2_device == true);

	assert(combo_usb2_mode(&phy, PHY_MODE_USB_HOST, 0) == 0);
	assert(g_stop_calls == 0 && g_start_calls == 0);
	assert(g_tunable_calls == 1 && g_sig_calls == 2);
	assert(dp.usb2_device == false);
	printf("PASS: active_phy_live_role_switch\n");
}

int main(void)
{
	test_same_plug_host_to_gadget_after_quiesce();
	test_host_refused_sleep_reset_deassert();
	test_combo_safe_enolink_restores_usb2_device();
	test_guarded_states_never_restart();
	test_restart_failure_rollback();
	test_active_phy_live_role_switch();
	printf("ALL 6 T6050 COMBO USB2 ROLE TESTS PASSED\n");
	return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--mutation",
        choices=(
            "drop-usb2-mode-restart",
            "drop-reset-restart",
            "drop-device-rollback",
            "restart-dp2",
        ),
    )
    args = parser.parse_args()

    src = COMBO.read_text()
    fn_restart = function(src, "combo_restart_quiesced_usb")
    fn_usb2_start = function(src, "combo_usb2_start")
    fn_usb2_mode = function(src, "combo_usb2_mode")
    fn_reset = function(src, "combo_reset_deassert")

    if args.mutation == "drop-usb2-mode-restart":
        old = "ret = combo_restart_quiesced_usb(dp);"
        assert fn_usb2_mode.count(old) == 1
        fn_usb2_mode = fn_usb2_mode.replace(old, "ret = 0;")
    elif args.mutation == "drop-reset-restart":
        old = "ret = combo_restart_quiesced_usb(dp);"
        assert fn_reset.count(old) == 1
        fn_reset = fn_reset.replace(old, "ret = 0;")
    elif args.mutation == "drop-device-rollback":
        old = "dp->usb2_device = prev_device;"
        assert fn_usb2_mode.count(old) >= 2
        fn_usb2_mode = fn_usb2_mode.replace(old, "(void)prev_device;")
    elif args.mutation == "restart-dp2":
        old = "dp->combo_mode != COMBO_USB ||"
        assert fn_restart.count(old) == 1
        fn_restart = fn_restart.replace(old, "")

    fns = "\n\n".join((fn_usb2_start, fn_restart, fn_usb2_mode, fn_reset))
    code = HARNESS.replace("/* ACTUAL_COMBO_FUNCTIONS */", fns)

    with tempfile.TemporaryDirectory(prefix="t6050-combo-role-") as tmp:
        c_path = Path(tmp) / "test.c"
        exe_path = Path(tmp) / "test"
        c_path.write_text(code)
        subprocess.run(
            [
                "cc",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-Wno-unused-parameter",
                str(c_path),
                "-o",
                str(exe_path),
            ],
            check=True,
        )
        res = subprocess.run([str(exe_path)])
        return res.returncode


if __name__ == "__main__":
    sys.exit(main())
