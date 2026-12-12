#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Verify shared T6000 J314s/J316s sleep wiring in compiled DTBs."""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
BOARDS = ("t6000-j314s", "t6000-j316s")
SKIP_PINS = (114, 115, 119)
HPM_LABELS = ("hpm0", "hpm1", "hpm2", "hpm5")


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

    if mutation == "drop-sleep-status":
        text += '\n&sleep { status = "disabled"; };\n'
    elif mutation == "drop-pinctrl-skip":
        text += "\n&sleep { /delete-property/ apple,pinctrl-skip-pins; };\n"
    elif mutation == "drop-hpm-ssps":
        text += "\n&hpm5 { /delete-property/ apple,sleep-ssps; };\n"

    subprocess.run([dtc, "-@", "-q", "-I", "dts", "-O", "dtb", "-o", str(dtb)],
                   input=text.encode("utf-8"), check=True)
    return dtb


def check_dtb(dtb):
    sleep = symbol(dtb, "sleep")
    status, = fdtget(dtb, sleep, "status", "s")
    if status != "okay":
        raise AssertionError(f"{dtb.name}: {sleep}/status={status}, expected okay")
    skip = tuple(int(w) for w in fdtget(dtb, sleep, "apple,pinctrl-skip-pins", "u"))
    if skip != SKIP_PINS:
        raise AssertionError(f"{dtb.name}: {sleep}/apple,pinctrl-skip-pins={skip}, expected {SKIP_PINS}")

    smc = symbol(dtb, "smc")
    pmvc = tuple(int(w) for w in fdtget(dtb, smc, "apple,sleep-pmvc", "u"))
    if pmvc != (0x100,):
        raise AssertionError(f"{dtb.name}: {smc}/apple,sleep-pmvc={pmvc}, expected (0x100,)")
    low_pins = tuple(int(w) for w in fdtget(dtb, smc, "apple,sleep-low-pins", "u"))
    if low_pins != (26,):
        raise AssertionError(f"{dtb.name}: {smc}/apple,sleep-low-pins={low_pins}, expected (26,)")

    pmp = symbol(dtb, "pmp")
    sram_keep = tuple(int(w) for w in fdtget(dtb, pmp, "apple,sram-keep", "u"))
    if sram_keep != (0x0, 0x100000):
        raise AssertionError(f"{dtb.name}: {pmp}/apple,sram-keep={sram_keep}, expected (0x0, 0x100000)")

    for label in HPM_LABELS:
        hpm = symbol(dtb, label)
        if not has_prop(dtb, hpm, "apple,sleep-ssps"):
            raise AssertionError(f"{dtb.name}: {hpm} ({label}) missing apple,sleep-ssps")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tree", type=Path, default=ROOT)
    parser.add_argument("--dtc", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument(
        "--mutation",
        choices=("drop-sleep-status", "drop-pinctrl-skip", "drop-hpm-ssps"),
    )
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    tree = args.tree.resolve()

    try:
        for board in BOARDS:
            dtb = compile_dtb(tree, args.output, args.dtc, board, args.mutation)
            check_dtb(dtb)
            print(f"{board}: shared sleep/SMC/PMP/HPM wiring PASS", flush=True)
    except AssertionError as exc:
        print(f"Assertion failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
