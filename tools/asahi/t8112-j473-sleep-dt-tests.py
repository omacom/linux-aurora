#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Verify J473 (Mac mini M2) sleep wake-reason and USB-PD SSPS wiring in compiled DTBs."""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
BOARDS = ("t8112-j473", "t8112-j473-fw27")

# Exact J473 27.2 ADT /arm-io/smc/iop-smc-nub/smc-pmu event_name-bitN table.
J473_WAKE_REASONS = (0, 10, 12, 13, 16, 40, 41, 42, 43, 48)
J473_WAKE_REASON_NAMES = (
    "pwrbtn", "enet", "codec", "wifibt", "usb3",
    "USB-C_plug", "USB2_plug", "USB2_wake", "aupo", "rtc",
)
# Base T8112 SoC wake sources (no laptop MTP sources 229, 231, 248).
T8112_BASE_WAKE_ENABLE = (
    14, 26, 27, 44, 51, 53, 54, 58, 69, 73, 81, 86, 147, 154, 155, 156, 157,
)


def fdtget(dtb, node, prop, kind="s"):
    result = subprocess.run(["fdtget", "-t", kind, str(dtb), node, prop],
                            capture_output=True, text=True)
    if result.returncode != 0:
        raise AssertionError(f"{dtb.name}: {node}/{prop}: {result.stderr.strip()}")
    return result.stdout.split()


def has_prop(dtb, node, prop):
    result = subprocess.run(["fdtget", "-p", str(dtb), node],
                            capture_output=True, text=True)
    if result.returncode != 0:
        raise AssertionError(f"{dtb.name}: {node}: {result.stderr.strip()}")
    return prop in result.stdout.splitlines()


def symbol(dtb, name):
    path, = fdtget(dtb, "/__symbols__", name)
    return path


def compile_dtb(tree, output, dtc, board, mutation):
    source = tree / "arch/arm64/boot/dts/apple" / f"{board}.dts"
    suffix = f"-{mutation}" if mutation else ""
    dtb = output / f"{board}{suffix}.dtb"
    text = subprocess.check_output([
        "cpp", "-nostdinc", "-undef", "-D__DTS__",
        "-I", str(tree / "scripts/dtc/include-prefixes"),
        "-x", "assembler-with-cpp", str(source),
    ]).decode("utf-8")

    if mutation == "drop-wake-reasons":
        text += "\n&smc { /delete-property/ apple,wake-reasons; /delete-property/ apple,wake-reason-names; };\n"
    elif mutation == "drop-sleep-ssps":
        text += "\n&hpm0 { /delete-property/ apple,sleep-ssps; };\n"
    elif mutation == "wrong-wake-bit":
        text += "\n&smc { apple,wake-reasons = <0 8 9 12 13 22 40 41 42 43 44 45 48>; };\n"
    elif mutation == "drop-sleep-tested":
        text += "\n&sleep { /delete-property/ apple,sleep-tested; };\n"
    elif mutation == "drop-pcie-axi2af":
        text += '\n&pcie0 { reg-names = "config", "rc", "port0", "port1", "port2", "port3"; };\n'
    elif mutation == "drop-pmp-dart-dapf":
        text += '\n&pmp_dart { /delete-property/ apple,dapf-ranges; /delete-property/ apple,dapf-ctrl; };\n'

    subprocess.run([dtc, "-@", "-q", "-I", "dts", "-O", "dtb", "-o", str(dtb)],
                   input=text.encode("utf-8"), check=True)
    return dtb


def check_dtb(dtb):
    smc = symbol(dtb, "smc")
    reasons = tuple(int(word) for word in fdtget(dtb, smc, "apple,wake-reasons", "u"))
    names = tuple(fdtget(dtb, smc, "apple,wake-reason-names", "s"))
    if reasons != J473_WAKE_REASONS:
        raise AssertionError(f"{dtb.name}: {smc}/apple,wake-reasons={reasons}, expected {J473_WAKE_REASONS}")
    if names != J473_WAKE_REASON_NAMES:
        raise AssertionError(f"{dtb.name}: {smc}/apple,wake-reason-names={names}, expected {J473_WAKE_REASON_NAMES}")
    if len(reasons) != len(names):
        raise AssertionError(f"{dtb.name}: wake-reasons and wake-reason-names length mismatch")

    for label in ("hpm0", "hpm1"):
        hpm = symbol(dtb, label)
        if not has_prop(dtb, hpm, "apple,sleep-ssps"):
            raise AssertionError(f"{dtb.name}: {hpm} ({label}) missing apple,sleep-ssps")

    sleep = symbol(dtb, "sleep")
    wake_en = tuple(int(word) for word in fdtget(dtb, sleep, "apple,wake-enable", "u"))
    if wake_en != T8112_BASE_WAKE_ENABLE:
        raise AssertionError(f"{dtb.name}: {sleep}/apple,wake-enable={wake_en}, expected {T8112_BASE_WAKE_ENABLE}")
    if not has_prop(dtb, sleep, "apple,sleep-tested"):
        raise AssertionError(f"{dtb.name}: {sleep} missing apple,sleep-tested")

    pcie0 = symbol(dtb, "pcie0")
    pcie_regs = tuple(fdtget(dtb, pcie0, "reg-names", "s"))
    if "axi2af" not in pcie_regs:
        raise AssertionError(f"{dtb.name}: {pcie0}/reg-names={pcie_regs} missing axi2af")

    pmp_dart = symbol(dtb, "pmp_dart")
    pmp_regs = tuple(fdtget(dtb, pmp_dart, "reg-names", "s"))
    if pmp_regs != ("dart", "dapf"):
        raise AssertionError(f"{dtb.name}: {pmp_dart}/reg-names={pmp_regs}, expected ('dart', 'dapf')")
    dapf_ranges = fdtget(dtb, pmp_dart, "apple,dapf-ranges", "u")
    if len(dapf_ranges) != 64:
        raise AssertionError(f"{dtb.name}: {pmp_dart}/apple,dapf-ranges has {len(dapf_ranges)} u32 cells, expected 64 (16 64-bit pairs)")
    dapf_ctrl = tuple(int(word) for word in fdtget(dtb, pmp_dart, "apple,dapf-ctrl", "u"))
    if dapf_ctrl != (0x31,) * 16:
        raise AssertionError(f"{dtb.name}: {pmp_dart}/apple,dapf-ctrl={dapf_ctrl}, expected 16x 0x31")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tree", type=Path, default=ROOT)
    parser.add_argument("--dtc", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument(
        "--mutation",
        choices=("drop-wake-reasons", "drop-sleep-ssps", "wrong-wake-bit",
                 "drop-sleep-tested", "drop-pcie-axi2af", "drop-pmp-dart-dapf"),
    )
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    tree = args.tree.resolve()

    try:
        for board in BOARDS:
            dtb = compile_dtb(tree, args.output, args.dtc, board, args.mutation)
            check_dtb(dtb)
            print(f"{board}: SMC wake reasons (10 bits) and hpm0/hpm1 apple,sleep-ssps PASS", flush=True)
    except AssertionError as exc:
        print(f"Assertion failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
