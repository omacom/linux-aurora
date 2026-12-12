#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Verify AVE MCTF DART stream wiring across T6030, T604x, T8122, and T8132 compiled DTBs."""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]

# (board, ave_label, dart0_label, dart1_label, expected_mctf_sid)
# expected_mctf_sid is None where MCTF shares encoder stream 0 (T8122/T6030:
# attaching stream 15 on dart_ave0 faults at 0x27f100000 on H.264 and MCTF).
# - T6040 (J616s, J773s) & T6041 (J616c): stream 0 + stream 12
# - T8132 (J713, J604, J773): stream 0 + stream 15
# - T8122 (J615, J613, J504) & T6030 (J516s, J514s): stream 0 only
CASES = (
    ("t6040-j616s", "ave", "ave0_dart0", "ave0_dart1", 12),
    ("t6040-j614s", "ave", "ave0_dart0", "ave0_dart1", 12),
    ("t6040-j773s", "ave", "ave0_dart0", "ave0_dart1", 12),
    ("t6041-j616c", "ave", "ave0_dart0", "ave0_dart1", 12),
    ("t6041-j616c", "ave1", "ave1_dart0", "ave1_dart1", 12),
    ("t8122-j615", "ave", "dart_ave0", "dart_ave1", None),
    ("t8122-j613", "ave", "dart_ave0", "dart_ave1", None),
    ("t8122-j504", "ave", "dart_ave0", "dart_ave1", None),
    ("t6030-j516s", "ave", "dart_ave0", "dart_ave1", None),
    ("t8132-j713", "ave", "dart_ave0", "dart_ave1", 15),
    ("t8132-j604", "ave", "dart_ave0", "dart_ave1", 15),
    ("t8132-j773g", "ave", "dart_ave0", "dart_ave1", 15),
)


def fdtget(dtb, node, prop, kind="u"):
    result = subprocess.run(["fdtget", "-t", kind, str(dtb), node, prop],
                            capture_output=True, text=True)
    if result.returncode != 0:
        raise AssertionError(f"{dtb.name}: {node}/{prop}: {result.stderr.strip()}")
    return result.stdout.split()


def symbol(dtb, name):
    path, = fdtget(dtb, "/__symbols__", name, "s")
    return path


def phandle(dtb, label):
    node = symbol(dtb, label)
    val, = fdtget(dtb, node, "phandle", "u")
    return int(val)


def compile_dtb(tree, output, dtc, board, mutation):
    source = tree / "arch/arm64/boot/dts/apple" / f"{board}.dts"
    suffix = f"-{mutation}" if mutation else ""
    dtb = output / f"{board}{suffix}.dtb"
    if dtb.exists():
        return dtb

    text = subprocess.check_output([
        "cpp", "-nostdinc", "-undef", "-D__DTS__",
        "-I", str(tree / "scripts/dtc/include-prefixes"),
        "-x", "assembler-with-cpp", str(source),
    ]).decode("utf-8")

    if mutation == "drop-t6040-sid12" and board == "t6040-j616s":
        text += "\n&ave { iommus = <&ave0_dart0 0>, <&ave0_dart1 0>; };\n"
    elif mutation == "add-t8122-sid15" and board == "t8122-j615":
        text += "\n&ave { iommus = <&dart_ave0 0>, <&dart_ave0 15>, <&dart_ave1 0>, <&dart_ave1 15>; };\n"
    elif mutation == "wrong-t8132-sid12" and board == "t8132-j713":
        text += "\n&ave { iommus = <&dart_ave0 0>, <&dart_ave0 12>, <&dart_ave1 0>, <&dart_ave1 12>; };\n"

    subprocess.run([dtc, "-@", "-q", "-I", "dts", "-O", "dtb", "-o", str(dtb)],
                   input=text.encode("utf-8"), check=True)
    return dtb


def check_case(dtb, ave_label, dart0_label, dart1_label, mctf_sid):
    ave = symbol(dtb, ave_label)
    d0 = phandle(dtb, dart0_label)
    d1 = phandle(dtb, dart1_label)
    iommus = tuple(int(w) for w in fdtget(dtb, ave, "iommus", "u"))
    if mctf_sid is None:
        expected = (d0, 0, d1, 0)
        desc = f"{dart0_label} 0, {dart1_label} 0"
    else:
        expected = (d0, 0, d0, mctf_sid, d1, 0, d1, mctf_sid)
        desc = f"{dart0_label} 0/{mctf_sid}, {dart1_label} 0/{mctf_sid}"
    if iommus != expected:
        raise AssertionError(
            f"{dtb.name}: {ave}/iommus={iommus}, expected {expected} ({desc})"
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tree", type=Path, default=ROOT)
    parser.add_argument("--dtc", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument(
        "--mutation",
        choices=("drop-t6040-sid12", "add-t8122-sid15", "wrong-t8132-sid12"),
    )
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    tree = args.tree.resolve()

    try:
        for board, ave_label, dart0_label, dart1_label, mctf_sid in CASES:
            dtb = compile_dtb(tree, args.output, args.dtc, board, args.mutation)
            check_case(dtb, ave_label, dart0_label, dart1_label, mctf_sid)
            streams = "0" if mctf_sid is None else f"0,{mctf_sid}"
            print(
                f"{board} ({ave_label}): {dart0_label}/{dart1_label} streams {streams} PASS",
                flush=True,
            )
    except AssertionError as exc:
        print(f"Assertion failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
