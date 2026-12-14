#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Build and run T6041 sleep APCIe auto-PM wake tests against a register model."""
import argparse
from pathlib import Path
import re
import resource
import subprocess
import sys
import tempfile

# python3 -I, as run-host-tests.py runs it, leaves this directory off sys.path.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from sleep_test_utils import function  # noqa: E402

GP_PARENT = """\
		if (s->ps_apcie[T6041_APCIE_GP] &&
		    FIELD_GET(PS_TARGET, readl(s->ps_apcie[T6041_APCIE_GP])) == 0xf &&
		    t6041_ps_clear_auto(s->ps_apcie[T6041_APCIE_GP]))
			late |= s->gp_up;
"""
GP_CHILD = """\
		if (ps_sys_gp) {
			sys_gp_pre = readl(ps_sys_gp);
			if (FIELD_GET(PS_TARGET, sys_gp_pre) == 0xf &&
			    (sys_gp_pre & PS_AUTO_ENABLE)) {
				sys_gp_was_auto = true;
				if (t6041_ps_clear_auto(ps_sys_gp))
					late |= s->gp_up;
			}
		}
"""

MUTATIONS = {
    "no-save-wake": (
        "\tt6041_apcie_wake_auto(s);\n",
        "",
    ),
    "no-clk-wake": (
        "if (s->gp_saved && s->gp_up) {",
        "if (false && s->gp_saved && s->gp_up) {",
    ),
    "no-clear-poll": (
        "\tif (target)\n"
        "\t\treturn t6041_poll_until_us(reg, val, FIELD_GET(PS_ACTUAL, val) == target, 5000);\n",
        "\t(void)target;\n",
    ),
    "wrong-order": (
        "\tfor (i = 0; i < T6041_APCIE_PS_COUNT; i++) {",
        "\tfor (i = T6041_APCIE_PS_COUNT; i-- > 0;) {",
    ),
    "wake-gp-order": (GP_PARENT + GP_CHILD, GP_CHILD + GP_PARENT),
    "forget-auto": ("\t\t\t__set_bit(i, s->ps_auto_pending);\n", ""),
}


def extract_enum(source: str) -> str:
    m = re.search(r"^enum t6041_apcie_ps \{.*?^\};", source, re.M | re.S)
    assert m, "missing enum t6041_apcie_ps"
    return m.group(0) + "\n"


def extract_table(source: str, pattern: str, label: str) -> str:
    m = re.search(pattern, source, re.M)
    assert m, f"missing {label}"
    return m.group(0) + "\n"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mutation", choices=sorted(MUTATIONS), help="apply one negative-control mutation")
    parser.add_argument("--ref", help="read drivers/soc/apple/t6041-sleep.c from a git revision")
    args = parser.parse_args()

    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    root = Path(__file__).resolve().parents[2]
    if args.ref:
        src = subprocess.check_output(
            ["git", "-C", str(root), "show", f"{args.ref}:drivers/soc/apple/t6041-sleep.c"],
            text=True,
        )
    else:
        src = (root / "drivers/soc/apple/t6041-sleep.c").read_text()

    if args.mutation:
        target, replacement = MUTATIONS[args.mutation]
        if src.count(target) != 1:
            print(f"FAIL: mutation target {args.mutation} not found", file=sys.stderr)
            return 2
        src = src.replace(target, replacement, 1)

    actual = [
        extract_table(src, r"^static const u32 t6041_pmc_vote_off\[[^\n]+$", "t6041_pmc_vote_off"),
        extract_table(src, r"^static const u16 t6041_clk_mux\[[^\n]+$", "t6041_clk_mux"),
    ]
    for name in ("t6041_ps_clear_auto", "t6041_apcie_wake_auto"):
        if re.search(rf"(?m)^[\w *\t]+\b{name}\s*\(", src):
            actual.append(function(src, name))
    for name in ("t6041_gp_ports_stop", "t6041_save", "t6041_gp_pcie_clk"):
        actual.append(function(src, name))

    # The historical APCIe negative control predates the memory preparation step.
    if not args.ref or "t6041_prepare_commit(" in src:
        actual.append("#define TEST_MEMORY_PREPARE")
        for name in ("t6041_prepare_memory", "t6041_prepare_commit", "t6041_ps_restore"):
            actual.append(function(src, name))

    fixture = Path(__file__).with_suffix(".c").read_text()
    code = fixture.replace("/* ACTUAL_ENUM */", extract_enum(src))
    code = code.replace("/* ACTUAL_FUNCTIONS */", "\n".join(actual))

    with tempfile.TemporaryDirectory(prefix="t6041-apcie-auto-") as tmp:
        c_path, exe_path = Path(tmp) / "test.c", Path(tmp) / "test"
        c_path.write_text(code)
        cc_cmd = ["cc", "-std=gnu11", "-Wall", "-Werror"]
        if args.mutation:
            cc_cmd.append("-Wno-unused-function")
        cc_cmd += [str(c_path), "-o", str(exe_path)]
        comp = subprocess.run(cc_cmd, text=True, capture_output=True)
        if comp.returncode != 0:
            sys.stderr.write(comp.stdout + comp.stderr)
            return 2
        run = subprocess.run([str(exe_path)])
        if run.returncode != 0:
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
