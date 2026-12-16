#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Verify T8103 standalone CLPC DT wiring, J313 SMC notice, and binding enum."""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
ALL_BOARDS = ("t8103-j313", "t8103-j274", "t8103-j293", "t8103-j456", "t8103-j457")
OTHER_BOARDS = ("t8103-j274", "t8103-j293", "t8103-j456", "t8103-j457")
BINDING = "Documentation/devicetree/bindings/soc/apple/apple,clpc.yaml"
FORBIDDEN_STATIC_PROPS = (
    "apple,low-power-frequency-max-mhz",
    "apple,low-power-mw",
    "apple,high-power-mode",
    "apple,low-power-gpu-cap",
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


def has_node(dtb, node):
    result = subprocess.run(["fdtget", "-l", str(dtb), node],
                            capture_output=True, text=True)
    return result.returncode == 0


def symbol(dtb, name):
    path, = fdtget(dtb, "/__symbols__", name)
    return path


def phandle(dtb, node):
    val, = fdtget(dtb, node, "phandle", "u")
    return int(val)


def compile_dtb(tree, output, dtc, board, mutation):
    source = tree / "arch/arm64/boot/dts/apple" / f"{board}.dts"
    suffix = f"-{mutation}" if mutation else ""
    dtb = output / f"{board}{suffix}.dtb"
    text = subprocess.check_output([
        "cpp", "-nostdinc", "-undef", "-D__DTS__",
        "-I", str(tree / "scripts/dtc/include-prefixes"),
        "-x", "assembler-with-cpp", str(source),
    ]).decode("utf-8")

    if mutation == "drop-clpc-compat":
        text += '\n&clpc { compatible = "apple,clpc"; };\n'
    elif mutation == "drop-generic-compat":
        text += '\n&clpc { compatible = "apple,t8103-clpc"; };\n'
    elif mutation == "drop-smc":
        text += "\n&clpc { /delete-property/ apple,smc; };\n"
    elif mutation == "wrong-power-key":
        text += '\n&clpc { apple,power-key-id = "PMVC"; };\n'
    elif mutation == "hardcode-lpm-mhz" and board == "t8103-j313":
        text += "\n&clpc { apple,low-power-frequency-max-mhz = <1950>; };\n"
    elif mutation == "drop-j313-notice" and board == "t8103-j313":
        text += "\n&clpc { /delete-property/ apple,low-power-smc-notice; };\n"
    elif mutation == "spill-other-board" and board == "t8103-j293":
        text += "\n&clpc { apple,low-power-smc-notice; };\n"

    subprocess.run([dtc, "-@", "-q", "-I", "dts", "-O", "dtb", "-o", str(dtb)],
                   input=text.encode("utf-8"), check=True)
    return dtb


def check_binding(tree):
    text = (tree / BINDING).read_text(encoding="utf-8")
    compat_lines = [line.strip()[2:] for line in text.splitlines()
                    if line.strip().startswith("- apple,t") and line.strip().endswith("-clpc")]
    if "apple,t8103-clpc" not in compat_lines:
        raise AssertionError(f"{BINDING}: missing apple,t8103-clpc compatible")
    if compat_lines != sorted(compat_lines):
        raise AssertionError(f"{BINDING}: compatible enum not sorted: {compat_lines}")


def check_board(dtb, board):
    if not has_node(dtb, "/performance-controller"):
        raise AssertionError(f"{board}: missing /performance-controller node")

    clpc_path = symbol(dtb, "clpc")
    if clpc_path != "/performance-controller":
        raise AssertionError(f"{board}: clpc symbol = {clpc_path}, expected /performance-controller")

    compat = fdtget(dtb, clpc_path, "compatible", "s")
    if compat != ["apple,t8103-clpc", "apple,clpc"]:
        raise AssertionError(f"{board}: compatible = {compat}, expected ['apple,t8103-clpc', 'apple,clpc']")

    smc_path = symbol(dtb, "smc")
    smc_ph = phandle(dtb, smc_path)
    got_smc, = [int(x) for x in fdtget(dtb, clpc_path, "apple,smc", "u")]
    if got_smc != smc_ph:
        raise AssertionError(f"{board}: apple,smc phandle {got_smc} != {smc_ph} ({smc_path})")

    key, = fdtget(dtb, clpc_path, "apple,power-key-id", "s")
    if key != "PHPC":
        raise AssertionError(f"{board}: apple,power-key-id = {key!r}, expected 'PHPC'")

    for prop in FORBIDDEN_STATIC_PROPS:
        if has_prop(dtb, clpc_path, prop):
            raise AssertionError(f"{board}: unexpected static property {prop}")

    has_notice = has_prop(dtb, clpc_path, "apple,low-power-smc-notice")
    if board == "t8103-j313":
        if not has_notice:
            raise AssertionError(f"{board}: missing apple,low-power-smc-notice")
    elif has_notice:
        raise AssertionError(f"{board}: unexpected apple,low-power-smc-notice on untested board")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path,
                        help="Directory for compiled temporary DTBs")
    parser.add_argument("--dtc", default="dtc", help="Path to dtc binary")
    parser.add_argument(
        "--mutation",
        choices=(
            "drop-clpc-compat",
            "drop-generic-compat",
            "drop-smc",
            "wrong-power-key",
            "hardcode-lpm-mhz",
            "drop-j313-notice",
            "spill-other-board",
        ),
        help="Inject a single broken DT mutation (negative control)",
    )
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    check_binding(ROOT)
    for board in ALL_BOARDS:
        dtb = compile_dtb(ROOT, args.out, args.dtc, board, args.mutation)
        check_board(dtb, board)

    print(f"PASS: T8103 standalone CLPC DT checks ({len(ALL_BOARDS)} boards)")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except AssertionError as exc:
        print(f"Assertion failed: {exc}", file=sys.stderr)
        sys.exit(1)
