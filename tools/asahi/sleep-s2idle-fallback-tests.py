#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise deep-refused -> s2idle fallback with actual suspend/ACIO/PCIe-C bodies."""
import argparse
from pathlib import Path
import re
import resource
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sleep_test_utils import function  # noqa: E402

resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mutation", choices=(
        "drop-fallback",
        "drop-no-platform",
        "fallback-any-error",
        "drop-precheck-priority",
    ))
    args = parser.parse_args()

    suspend = (ROOT / "kernel/power/suspend.c").read_text()
    pcie = (ROOT / "drivers/pci/controller/pcie-apple.c").read_text()
    acio = (ROOT / "drivers/thunderbolt/apple.c").read_text()
    dcp = (ROOT / "drivers/gpu/drm/apple/dcp.c").read_text()
    combo = (ROOT / "drivers/phy/apple/atc-t6050-combo.h").read_text()

    # Check notifier priority in production apple.c: pre-check > CD321x (100) > ACIO (40).
    prio_m = re.search(
        r"acio->pm_notifier_check\.priority\s*=\s*(\d+);", acio
    )
    assert prio_m, "pm_notifier_check.priority not found"
    check_prio = int(prio_m.group(1))
    assert check_prio > 100, f"pre-check priority {check_prio} must exceed CD321x (100)"

    # Every Apple PM_SUSPEND_PREPARE notifier checking pm_suspend_default_s2idle()
    # must also respect pm_suspend_no_platform() for freeze and s2idle fallback.
    for name, body in (
        ("apple_pcie_neo_pm_notify", function(pcie, "apple_pcie_neo_pm_notify")),
        ("dcp_s2r_pm_notify", function(dcp, "dcp_s2r_pm_notify")),
        ("combo_pm_notify", function(combo, "combo_pm_notify")),
        ("apple_cio_t6050_sleep", function(acio, "apple_cio_t6050_sleep")),
    ):
        assert "pm_suspend_no_platform()" in body, f"{name} ignores pm_suspend_no_platform()"

    pcie_fns = "\n".join(
        function(pcie, name)
        for name in (
            "apple_pcie_tunnel_other_driver",
            "apple_pcie_tunnel_check_removable",
            "apple_pcie_tunnel_can_remove_orderly",
        )
    )
    acio_fns = "\n".join(
        function(acio, name)
        for name in (
            "apple_cio_sleep_removes_domains",
            "apple_cio_check_pcie_sleep",
            "apple_cio_pm_check_notify",
        )
    )
    enter_fn = function(suspend, "enter_state")

    if args.mutation == "drop-fallback":
        old = "if (error && state == PM_SUSPEND_MEM && pm_suspend_fallback_s2idle()) {"
        assert enter_fn.count(old) == 1
        enter_fn = enter_fn.replace(old, "if (false) {")
    elif args.mutation == "drop-no-platform":
        old = "\t\tpm_set_suspend_no_platform();\n\t\terror = suspend_prepare(state);"
        assert enter_fn.count(old) == 1
        enter_fn = enter_fn.replace(old, "\t\terror = suspend_prepare(state);")
    elif args.mutation == "fallback-any-error":
        old = "if (error && state == PM_SUSPEND_MEM && pm_suspend_fallback_s2idle()) {"
        assert enter_fn.count(old) == 1
        enter_fn = enter_fn.replace(old, "if (error && state == PM_SUSPEND_MEM) {")
    elif args.mutation == "drop-precheck-priority":
        check_prio = 20

    fixture = Path(__file__).with_suffix(".c").read_text()
    code = (
        fixture
        .replace("/* ACTUAL_PCIE_FUNCTIONS */", pcie_fns)
        .replace("/* ACTUAL_ACIO_FUNCTIONS */", acio_fns)
        .replace("/* ACTUAL_ENTER_STATE */", enter_fn)
    )
    with tempfile.TemporaryDirectory(prefix="s2idle-fallback-") as tmp:
        c, exe = Path(tmp) / "test.c", Path(tmp) / "test"
        c.write_text(code)
        subprocess.run(
            [
                "cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                "-Wno-unused-function", "-Wno-unused-parameter",
                "-DEXPORT_SYMBOL_GPL(sym)=",
                f"-DCHECK_PRIORITY={check_prio}",
                str(c), "-o", str(exe),
            ],
            check=True,
        )
        run = subprocess.run([str(exe)])
        return run.returncode


if __name__ == "__main__":
    sys.exit(main())
