#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Verify shared T6000 J314s/J316s sleep wiring in compiled DTBs."""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
BOARDS = ("t6000-j314s", "t6000-j316s")
EDAC_BOARDS = ("t6000-j314s", "t6000-j316s", "t6001-j316c", "t6002-j375d")
SKIP_PINS = (114, 115, 119)
HPM_LABELS = ("hpm0", "hpm1", "hpm2", "hpm5")
PMGR_CLKMUX_SOURCE = 19
PMGR_CLKMUX_EVENT_LOGS = ((19, 19, 0x35400), (19, 19, 0x68000))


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
    elif mutation == "drop-edac-wake-latched":
        text += "\n&soc_events { /delete-property/ apple,wake-latched-sources; };\n"
    elif mutation == "drop-edac-event-logs":
        text += "\n&soc_events { /delete-property/ apple,event-logs; };\n"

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


def check_soc_events(dtb, label, expected_triples):
    node = symbol(dtb, label)
    wake_latched = tuple(int(w) for w in fdtget(dtb, node, "apple,wake-latched-sources", "u"))
    if wake_latched != (PMGR_CLKMUX_SOURCE,):
        raise AssertionError(
            f"{dtb.name}: {node}/apple,wake-latched-sources={wake_latched}, expected ({PMGR_CLKMUX_SOURCE},)"
        )
    words = [int(w) for w in fdtget(dtb, node, "apple,event-logs", "u")]
    if len(words) != expected_triples * 3:
        raise AssertionError(
            f"{dtb.name}: {node}/apple,event-logs has {len(words)} cells, expected {expected_triples * 3}"
        )
    regs = [int(w) for w in fdtget(dtb, node, "reg", "u")]
    nregs = len(regs) // 4
    triples = [tuple(words[i:i + 3]) for i in range(0, len(words), 3)]
    for line, ridx, off in triples:
        if ridx >= nregs:
            raise AssertionError(f"{dtb.name}: {node} event-log reg {ridx} >= {nregs}")
        if off & 3:
            raise AssertionError(f"{dtb.name}: {node} event-log offset {off:#x} unaligned")
        rsize = (regs[4 * ridx + 2] << 32) | regs[4 * ridx + 3]
        if off + 4 > rsize:
            raise AssertionError(
                f"{dtb.name}: {node} event-log <{line} {ridx} {off:#x}> exceeds reg size {rsize:#x}"
            )
    s19 = tuple(t for t in triples if t[0] == PMGR_CLKMUX_SOURCE)
    if s19 != PMGR_CLKMUX_EVENT_LOGS:
        raise AssertionError(
            f"{dtb.name}: {node} source {PMGR_CLKMUX_SOURCE} logs={s19}, expected {PMGR_CLKMUX_EVENT_LOGS}"
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tree", type=Path, default=ROOT)
    parser.add_argument("--dtc", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument(
        "--mutation",
        choices=(
            "drop-sleep-status",
            "drop-pinctrl-skip",
            "drop-hpm-ssps",
            "drop-edac-wake-latched",
            "drop-edac-event-logs",
        ),
    )
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    tree = args.tree.resolve()

    try:
        for board in BOARDS:
            dtb = compile_dtb(tree, args.output, args.dtc, board, args.mutation)
            check_dtb(dtb)
            check_soc_events(dtb, "soc_events", 32)
            print(f"{board}: shared sleep/SMC/PMP/HPM/EDAC wiring PASS", flush=True)
        for board in EDAC_BOARDS:
            if board in BOARDS:
                continue
            dtb = compile_dtb(tree, args.output, args.dtc, board, args.mutation)
            check_soc_events(dtb, "soc_events", 32)
            if board.startswith("t6002-"):
                check_soc_events(dtb, "soc_events_die1", 30)
            print(f"{board}: EDAC event-log/wake-latched wiring PASS", flush=True)
    except AssertionError as exc:
        print(f"Assertion failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
