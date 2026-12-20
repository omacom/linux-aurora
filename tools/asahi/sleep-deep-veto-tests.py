#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Build and run a deep sleep that a driver vetoes before it starts: "mem" goes to s2idle."""
from pathlib import Path
import argparse
import re
import resource
import subprocess
import sys
import tempfile

# python3 -I, as run-host-tests.py runs it, leaves this directory off sys.path.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from sleep_test_utils import function, structure  # noqa: E402

MUTATIONS = {
    # The PM core takes deep sleep whatever the platform says.
    "core-ignores-veto": ("pm_suspend", "state = PM_SUSPEND_TO_IDLE;", ";"),
    # Only the sleep driver's own check counts, no driver's veto.
    "drivers-ignored": ("apple_sleep_deep_vetoed", "veto->vetoes(veto->dev)", "false"),
    # SoCs that require apple_sep skip the pre-freeze deep veto while unbound.
    "enclave-missing-ignored": ("sleep_enclave_missing_for", "!bound", "false"),
    # Cold hibernation restore leaves stale enclave_bound set until async rebind.
    "cold-restore-keeps-enclave": ("sep_pm_notify", "apple_sleep_enclave_bound(false);", ";"),
    # A port whose PCIe functions can't be removed doesn't say so.
    "acio-silent": ("apple_cio_deep_vetoed", "return ret;", "return false;"),
}

parser = argparse.ArgumentParser()
parser.add_argument("--mutation", choices=sorted(MUTATIONS))
args = parser.parse_args()

resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
root = Path(__file__).resolve().parents[2]
sleep = (root / "drivers/soc/apple/sleep.c").read_text()
sleep_t6040 = (root / "drivers/soc/apple/sleep-t6040.h").read_text()
pm_shim = (root / "drivers/soc/apple/pm_shim.c").read_text()
core = (root / "kernel/power/suspend.c").read_text()
acio = (root / "drivers/thunderbolt/apple.c").read_text()

functions = {name: function(core, name) for name in ("pm_suspend",)}
functions |= {
    name: function(sleep, name)
    for name in (
        "sleep_apcie_ports_orphaned",
        "apple_sleep_apcie_ports_owned",
        "sleep_enclave_missing_for",
        "sleep_enclave_missing",
        "apple_sleep_enclave_bound",
        "apple_sleep_deep_veto_drop",
        "devm_apple_sleep_deep_veto",
        "apple_sleep_deep_vetoed",
    )
}
functions |= {
    name: function(pm_shim, name)
    for name in (
        "sep_pm_notify",
        "sep_pm_register",
        "sep_pm_unregister",
    )
}
functions["apple_cio_deep_vetoed"] = function(acio, "apple_cio_deep_vetoed")

if args.mutation:
    name, old, new = MUTATIONS[args.mutation]
    assert functions[name].count(old) == 1, args.mutation
    functions[name] = functions[name].replace(old, new)

# Both of the sleep driver's tables answer the PM core.
for table in ("apple_sleep_ops", "apple_sleep_early_ops"):
    body = re.search(
        r"^static const struct platform_suspend_ops " + table + r" = \{(.*?)^\};",
        sleep,
        re.M | re.S,
    )
    assert body and ".deep_vetoed = apple_sleep_deep_vetoed," in body[1], table

# Only a port that a deep sleep takes down, and whose own driver stops it, asks.
assert re.search(
    r"if \(acio->hw->sleep_removes_domains && !acio->hw->strict_power_cycle\) \{\s*"
    r"ret = devm_apple_sleep_deep_veto\(dev, apple_cio_deep_vetoed\);",
    function(acio, "apple_cio_probe"),
)

# T6040 requires apple_sep for deep sleep.
t6040_soc = re.search(
    r"^static const struct apple_sleep_soc t6040_sleep_soc = \{(.*?)^\};",
    sleep_t6040,
    re.M | re.S,
)
assert t6040_soc and ".require_enclave = true," in t6040_soc[1], "t6040_sleep_soc"

fixture = Path(__file__).with_suffix(".c").read_text()
actual = structure(sleep, "apple_sleep_deep_veto") + "".join(functions.values())
with tempfile.TemporaryDirectory(prefix="sleep-deep-veto-") as tmp:
    c, exe = Path(tmp) / "test.c", Path(tmp) / "test"
    c.write_text(fixture.replace("/* ACTUAL_FUNCTIONS */", actual))
    subprocess.run(
        ["cc", "-std=gnu11", "-Wall", "-Werror", str(c), "-o", str(exe)],
        check=True,
    )
    # A failed check prints its line; the exit status says it failed.
    sys.exit(1 if subprocess.run([str(exe)]).returncode else 0)
