#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Verify T8103 isp_dart0 DAPF register window, binding, and per-board status."""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
ALL_BOARDS = ("t8103-j274", "t8103-j293", "t8103-j313", "t8103-j456", "t8103-j457")
CAMERA_BOARDS = {"t8103-j293", "t8103-j313", "t8103-j456", "t8103-j457"}
BINDING = "Documentation/devicetree/bindings/iommu/apple,dart.yaml"

EXPECTED_ISP_DART0_REG = (
    0x2, 0x2c0e8000, 0x0, 0x4000,
    0x2, 0x2c0ec000, 0x0, 0x4000,
)
EXPECTED_ISP_DART1_REG = (0x2, 0x2c0f4000, 0x0, 0x4000)
EXPECTED_ISP_DART2_REG = (0x2, 0x2c0fc000, 0x0, 0x4000)
EXPECTED_ISP_DART_IRQ = (0, 251, 4)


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


def is_enabled(dtb, node):
    if not has_prop(dtb, node, "status"):
        return True
    status, = fdtget(dtb, node, "status")
    return status == "okay"


def phandle(dtb, node):
    val, = (int(w) for w in fdtget(dtb, node, "phandle", "u"))
    return val


def compile_dtb(tree, output, dtc, board, mutation):
    source = tree / "arch/arm64/boot/dts/apple" / f"{board}.dts"
    suffix = f"-{mutation}" if mutation else ""
    dtb = output / f"{board}{suffix}.dtb"
    text = subprocess.check_output([
        "cpp", "-nostdinc", "-undef", "-D__DTS__",
        "-I", str(tree / "scripts/dtc/include-prefixes"),
        "-x", "assembler-with-cpp", str(source),
    ]).decode("utf-8")

    if mutation == "drop-dapf-reg":
        text += (
            "\n&isp_dart0 {\n"
            "\treg = <0x2 0x2c0e8000 0x0 0x4000>;\n"
            "\t/delete-property/ reg-names;\n"
            "};\n"
        )
    elif mutation == "drop-reg-names":
        text += "\n&isp_dart0 { /delete-property/ reg-names; };\n"
    elif mutation == "wrong-reg-names":
        text += '\n&isp_dart0 { reg-names = "dapf", "dart"; };\n'
    elif mutation == "wrong-dapf-addr":
        text += (
            "\n&isp_dart0 {\n"
            "\treg = <0x2 0x2c0e8000 0x0 0x4000>,\n"
            "\t      <0x2 0x2c0f0000 0x0 0x4000>;\n"
            "};\n"
        )
    elif mutation == "enable-j274" and board == "t8103-j274":
        text += '\n&isp_dart0 { status = "okay"; };\n'
    elif mutation == "add-dapf-ranges":
        text += (
            "\n&isp_dart0 {\n"
            "\tapple,dapf-ranges = /bits/ 64 <0x23b704000 0x23b704063>;\n"
            "};\n"
        )

    subprocess.run([dtc, "-@", "-q", "-I", "dts", "-O", "dtb", "-o", str(dtb)],
                   input=text.encode("utf-8"), check=True)
    return dtb


def check_binding(tree):
    text = (tree / BINDING).read_text(encoding="utf-8")
    if "- apple,t8103-dart" not in text:
        raise AssertionError(f"{BINDING}: missing apple,t8103-dart")
    if "- const: dart" not in text:
        raise AssertionError(f"{BINDING}: missing const dart reg-name")
    if "enum: [dapf," not in text:
        raise AssertionError(f"{BINDING}: missing dapf reg-name")


def check_board(dtb, board):
    isp_dart0 = symbol(dtb, "isp_dart0")
    isp_dart1 = symbol(dtb, "isp_dart1")
    isp_dart2 = symbol(dtb, "isp_dart2")
    isp = symbol(dtb, "isp")
    ps_isp_sys = symbol(dtb, "ps_isp_sys")
    aic = symbol(dtb, "aic")

    if isp_dart0 != "/soc/iommu@22c0e8000":
        raise AssertionError(f"{board}: isp_dart0={isp_dart0}")

    compat = fdtget(dtb, isp_dart0, "compatible", "s")
    if compat != ["apple,t8103-dart"]:
        raise AssertionError(f"{board}: isp_dart0 compatible={compat}")

    reg0 = tuple(int(w) for w in fdtget(dtb, isp_dart0, "reg", "u"))
    if reg0 != EXPECTED_ISP_DART0_REG:
        raise AssertionError(
            f"{board}: isp_dart0 reg={reg0}, expected {EXPECTED_ISP_DART0_REG}"
        )

    if not has_prop(dtb, isp_dart0, "reg-names"):
        raise AssertionError(f"{board}: isp_dart0 missing reg-names")
    reg_names = fdtget(dtb, isp_dart0, "reg-names", "s")
    if reg_names != ["dart", "dapf"]:
        raise AssertionError(f"{board}: isp_dart0 reg-names={reg_names}")

    # T8020-layout DART saves bootloader-programmed DAPF entries at probe;
    # static apple,dapf-ranges must stay absent.
    if has_prop(dtb, isp_dart0, "apple,dapf-ranges"):
        raise AssertionError(f"{board}: isp_dart0 unexpectedly sets apple,dapf-ranges")

    cells = tuple(int(w) for w in fdtget(dtb, isp_dart0, "#iommu-cells", "u"))
    if cells != (1,):
        raise AssertionError(f"{board}: isp_dart0 #iommu-cells={cells}")

    irq_parent = tuple(int(w) for w in fdtget(dtb, isp_dart0, "interrupt-parent", "u"))
    if irq_parent != (phandle(dtb, aic),):
        raise AssertionError(f"{board}: isp_dart0 interrupt-parent={irq_parent}")

    irqs = tuple(int(w) for w in fdtget(dtb, isp_dart0, "interrupts", "u"))
    if irqs != EXPECTED_ISP_DART_IRQ:
        raise AssertionError(f"{board}: isp_dart0 interrupts={irqs}")

    pds = tuple(int(w) for w in fdtget(dtb, isp_dart0, "power-domains", "u"))
    if pds != (phandle(dtb, ps_isp_sys),):
        raise AssertionError(f"{board}: isp_dart0 power-domains={pds}")

    want_enabled = board in CAMERA_BOARDS
    if is_enabled(dtb, isp_dart0) != want_enabled:
        raise AssertionError(
            f"{board}: isp_dart0 enabled={is_enabled(dtb, isp_dart0)}, "
            f"expected {want_enabled}"
        )

    # isp_dart1 and isp_dart2 keep their single DART register windows.
    for name, node, expected_reg in (
        ("isp_dart1", isp_dart1, EXPECTED_ISP_DART1_REG),
        ("isp_dart2", isp_dart2, EXPECTED_ISP_DART2_REG),
    ):
        reg = tuple(int(w) for w in fdtget(dtb, node, "reg", "u"))
        if reg != expected_reg:
            raise AssertionError(f"{board}: {name} reg={reg}, expected {expected_reg}")
        if has_prop(dtb, node, "reg-names"):
            raise AssertionError(f"{board}: {name} unexpectedly defines reg-names")
        if is_enabled(dtb, node) != want_enabled:
            raise AssertionError(
                f"{board}: {name} enabled={is_enabled(dtb, node)}, expected {want_enabled}"
            )

    iommus = tuple(int(w) for w in fdtget(dtb, isp, "iommus", "u"))
    expected_iommus = (
        phandle(dtb, isp_dart0), 0,
        phandle(dtb, isp_dart1), 0,
        phandle(dtb, isp_dart2), 0,
    )
    if iommus != expected_iommus:
        raise AssertionError(f"{board}: isp iommus={iommus}, expected {expected_iommus}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tree", type=Path, default=ROOT)
    parser.add_argument("--dtc", default="dtc", help="Path to dtc binary")
    parser.add_argument("--output", required=True, type=Path,
                        help="Directory for compiled temporary DTBs")
    parser.add_argument(
        "--mutation",
        choices=(
            "drop-dapf-reg",
            "drop-reg-names",
            "wrong-reg-names",
            "wrong-dapf-addr",
            "enable-j274",
            "add-dapf-ranges",
        ),
        help="Inject a single broken DT mutation (negative control)",
    )
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    tree = args.tree.resolve()

    check_binding(tree)
    for board in ALL_BOARDS:
        dtb = compile_dtb(tree, args.output, args.dtc, board, args.mutation)
        check_board(dtb, board)

    print(f"PASS: T8103 isp_dart0 DAPF DT checks ({len(ALL_BOARDS)} boards)")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except AssertionError as exc:
        print(f"Assertion failed: {exc}", file=sys.stderr)
        sys.exit(1)
