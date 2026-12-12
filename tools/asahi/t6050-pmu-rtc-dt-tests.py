#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Verify T6050 Abbey PMU RTC owns the alarm IRQ exclusively across shared boards."""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
BOARDS = (
    "t6050-j714c",
    "t6050-j714s",
    "t6050-j716c",
    "t6050-j716s",
    "t6050-j775d",
    "t6050-j873s",
    "t6050-k114c",
    "t6050-k114s",
    "t6050-k116c",
    "t6050-k116s",
)
IRQ_TYPE_EDGE_RISING = 1
PMU_RTC_IRQ = (2, IRQ_TYPE_EDGE_RISING)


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

    if mutation == "smc-alarm-overlap":
        text += (
            "\n&smc_rtc {\n"
            "\tinterrupts-extended = <&nub_spmi0 2 1>;\n"
            "\twakeup-source;\n"
            "};\n"
        )
    elif mutation == "drop-pmu-irq":
        text += "\n&pmu_rtc { /delete-property/ interrupts; };\n"
    elif mutation == "drop-rtc-aliases":
        text += "\n/ { aliases { /delete-property/ rtc1; }; };\n"

    subprocess.run([dtc, "-@", "-q", "-I", "dts", "-O", "dtb", "-o", str(dtb)],
                   input=text.encode("utf-8"), check=True)
    return dtb


def check_dtb(dtb):
    smc_rtc = symbol(dtb, "smc_rtc")
    pmu_rtc = symbol(dtb, "pmu_rtc")
    nub_spmi0 = symbol(dtb, "nub_spmi0")

    rtc0, = fdtget(dtb, "/aliases", "rtc0")
    rtc1, = fdtget(dtb, "/aliases", "rtc1")
    if rtc0 != smc_rtc:
        raise AssertionError(f"{dtb.name}: /aliases/rtc0={rtc0}, expected {smc_rtc}")
    if rtc1 != pmu_rtc:
        raise AssertionError(f"{dtb.name}: /aliases/rtc1={rtc1}, expected {pmu_rtc}")

    smc_cells = tuple(fdtget(dtb, smc_rtc, "nvmem-cell-names"))
    if smc_cells != ("rtc_offset",):
        raise AssertionError(
            f"{dtb.name}: {smc_rtc}/nvmem-cell-names={smc_cells}, expected ('rtc_offset',)"
        )
    for forbidden in ("interrupts", "interrupts-extended", "wakeup-source"):
        if has_prop(dtb, smc_rtc, forbidden):
            raise AssertionError(
                f"{dtb.name}: {smc_rtc} must not claim {forbidden} when pmu_rtc owns the alarm"
            )

    pmu_compat = tuple(fdtget(dtb, pmu_rtc, "compatible"))
    if pmu_compat != ("apple,t6050-pmu-rtc", "apple,t6041-pmu-rtc"):
        raise AssertionError(f"{dtb.name}: {pmu_rtc}/compatible={pmu_compat}")
    pmu_cells = tuple(fdtget(dtb, pmu_rtc, "nvmem-cell-names"))
    if pmu_cells != ("rtc_offset",):
        raise AssertionError(f"{dtb.name}: {pmu_rtc}/nvmem-cell-names={pmu_cells}")
    if not has_prop(dtb, pmu_rtc, "wakeup-source"):
        raise AssertionError(f"{dtb.name}: {pmu_rtc} missing wakeup-source")

    spmi_phandle, = (int(w) for w in fdtget(dtb, nub_spmi0, "phandle", "u"))
    irq_parent, = (int(w) for w in fdtget(dtb, pmu_rtc, "interrupt-parent", "u"))
    if irq_parent != spmi_phandle:
        raise AssertionError(
            f"{dtb.name}: {pmu_rtc}/interrupt-parent={irq_parent}, expected nub_spmi0 ({spmi_phandle})"
        )
    irqs = tuple(int(w) for w in fdtget(dtb, pmu_rtc, "interrupts", "u"))
    if irqs != PMU_RTC_IRQ:
        raise AssertionError(
            f"{dtb.name}: {pmu_rtc}/interrupts={irqs}, expected {PMU_RTC_IRQ}"
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tree", type=Path, default=ROOT)
    parser.add_argument("--dtc", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument(
        "--mutation",
        choices=("smc-alarm-overlap", "drop-pmu-irq", "drop-rtc-aliases"),
    )
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    tree = args.tree.resolve()

    try:
        for board in BOARDS:
            dtb = compile_dtb(tree, args.output, args.dtc, board, args.mutation)
            check_dtb(dtb)
            print(f"{board}: rtc0=smc_rtc (offset only), rtc1=pmu_rtc (IRQ 2) PASS", flush=True)
    except AssertionError as exc:
        print(f"Assertion failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
