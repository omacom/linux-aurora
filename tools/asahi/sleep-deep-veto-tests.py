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

# What a GP PCIe SoC's probe logs, then records, when a table is missing.
GP_WARNED = 'deep sleep becomes s2idle\\n");'
GP_UNSET = GP_WARNED + "\n\t\ts->gp_pcie_undescribed = true;"

MUTATIONS = {
    # The PM core takes deep sleep whatever the platform says.
    "core-ignores-veto": ("pm_suspend", "state = PM_SUSPEND_TO_IDLE;", ";"),
    # Only the sleep driver's own check counts, no driver's veto.
    "drivers-ignored": ("apple_sleep_driver_vetoes_deep", "veto->vetoes(veto->dev)", "false"),
    # The M4 Max's sleep driver asks only for the enclave, not the driver list.
    "t6041-drivers-ignored": (
        "t6041_sleep_deep_vetoed",
        "t6041_sleep && apple_sleep_driver_vetoes_deep(t6041_sleep->dev)",
        "false",
    ),
    # The M4 Max's sleep driver takes deep sleep without the enclave.
    "t6041-enclave-ignored": ("t6041_sleep_deep_vetoed", "!apple_sleep_enclave_is_bound()", "false"),
    # SoCs that require apple_sep skip the pre-freeze deep veto while unbound.
    "enclave-missing-ignored": ("sleep_enclave_missing_for", "!bound", "false"),
    # SoCs whose gate list names the SEP skip the pre-freeze veto while it is unbound.
    "sep-gate-ignored": ("sleep_enclave_missing", "s->sep_gated", "false"),
    # Cold hibernation restore leaves stale enclave_bound set until async rebind.
    "cold-restore-keeps-enclave": ("sep_pm_notify", "apple_sleep_enclave_bound(false);", ";"),
    # A gate on any node counts as the SEP's, so every SoC with a gate list falls back.
    "gates-sep-any-node": ("apple_sleep_gates_sep", 'np && of_node_name_eq(np, "sep")', "np"),
    # The gate's node reference is kept after the check.
    "gates-sep-leaks": ("apple_sleep_gates_sep", "of_node_put(np);", ";"),
    # Probe never records that the gate list names the SEP: the fallback never runs.
    "sep-gated-unset": ("apple_sleep_probe", "s->sep_gated = apple_sleep_gates_sep(s->soc);", ""),
    # A failed M1 PMP recovery is known before tasks freeze.
    "pmp-error-ignored": ("t8103_pmp_sleep_error", "READ_ONCE(p->error)", "0"),
    "pmp-stopped-ignored": ("t8103_pmp_sleep_error", "? 0 : -EIO", "? 0 : 0"),
    # A port whose PCIe functions can't be removed doesn't say so.
    "acio-silent": ("apple_cio_deep_vetoed", "return ret;", "return false;"),
    # No GP PCIe tables: only .begin refuses, after the freeze, and the whole sleep fails.
    "gp-tables-ignored": (
        "apple_sleep_deep_vetoed", "if (s->gp_pcie_undescribed) {", "if (false) {"
    ),
    # The M3 Max's probe no longer records missing GP PCIe tables.
    "t6031-gp-unset": ("t6031_gp_map", GP_UNSET, GP_WARNED),
    # The M3 Pro's probe no longer records missing GP PCIe tables.
    "t6030-gp-unset": ("t6030_gp_map", GP_UNSET, GP_WARNED),
}

parser = argparse.ArgumentParser()
parser.add_argument("--mutation", choices=sorted(MUTATIONS))
args = parser.parse_args()

resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
root = Path(__file__).resolve().parents[2]
sleep = (root / "drivers/soc/apple/sleep.c").read_text()
sleep_t6040 = (root / "drivers/soc/apple/sleep-t6040.h").read_text()
sleep_t8103 = (root / "drivers/soc/apple/sleep-t8103.h").read_text()
sleep_t6030 = (root / "drivers/soc/apple/sleep-t6030.h").read_text()
sleep_t6031 = (root / "drivers/soc/apple/sleep-t6031.h").read_text()
pm_shim = (root / "drivers/soc/apple/pm_shim.c").read_text()
core = (root / "kernel/power/suspend.c").read_text()
acio = (root / "drivers/thunderbolt/apple.c").read_text()
pmp = (root / "drivers/soc/apple/pmp-t8103.c").read_text()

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
        "apple_sleep_enclave_is_bound",
        "apple_sleep_driver_vetoes_deep",
        "apple_sleep_deep_vetoed",
        "apple_sleep_gates_sep",
    )
}
t6041 = (root / "drivers/soc/apple/t6041-sleep.c").read_text()
functions |= {
    name: function(pm_shim, name)
    for name in (
        "sep_pm_notify",
        "sep_pm_register",
        "sep_pm_unregister",
    )
}
functions["apple_cio_deep_vetoed"] = function(acio, "apple_cio_deep_vetoed")
functions["t6041_sleep_deep_vetoed"] = function(t6041, "t6041_sleep_deep_vetoed")
for name in ("t8103_pmp_sleep_error", "t8103_pmp_deep_vetoed"):
    functions[name] = function(pmp, name)

assert "devm_apple_sleep_deep_veto(dev, t8103_pmp_deep_vetoed)" in function(pmp, "t8103_pmp_probe")
# Read for what they must contain, not built.
static = {
    "apple_sleep_probe": function(sleep, "apple_sleep_probe"),
    "t6030_gp_map": function(sleep_t6030, "t6030_gp_map"),
    "t6031_gp_map": function(sleep_t6031, "t6031_gp_map"),
}

if args.mutation:
    name, old, new = MUTATIONS[args.mutation]
    target = static if name in static else functions
    assert target[name].count(old) == 1, args.mutation
    target[name] = target[name].replace(old, new)


def check(ok, what):
    """A failed source check, reported the way the built test reports one."""
    if not ok:
        print(f"FAIL line {sys._getframe(1).f_lineno}: {what}")
        sys.exit(1)


# Probe records once whether the SoC's gate list names the SEP; the veto reads only that.
check(
    "s->sep_gated = apple_sleep_gates_sep(s->soc);" in static["apple_sleep_probe"],
    "apple_sleep_probe() doesn't set sep_gated",
)

# Each GP PCIe SoC records at probe that a table is missing: the veto reads only that.
for name in ("t6030_gp_map", "t6031_gp_map"):
    after = static[name].partition(GP_WARNED)[2]
    check(
        re.match(r"\s*s->gp_pcie_undescribed = true;", after),
        f"{name}() doesn't record missing GP PCIe tables",
    )

# T8103 (M1) is covered through its gate list, not require_enclave.
t8103_gates = re.search(
    r"^static const struct apple_sleep_gate_coproc t8103_gate_coprocs\[\] = \{(.*?)^\};",
    sleep_t8103,
    re.M | re.S,
)
check(t8103_gates and '.compatible = "apple,sep"' in t8103_gates[1], "T8103 gate list lost the SEP")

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

# The M4 Max's sleep driver answers the PM core through its own check.
t6041_ops = re.search(
    r"^static const struct platform_suspend_ops t6041_sleep_ops = \{(.*?)^\};", t6041, re.M | re.S
)
assert t6041_ops and ".deep_vetoed = t6041_sleep_deep_vetoed," in t6041_ops[1], "t6041_sleep_ops"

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
