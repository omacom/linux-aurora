#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Verify T6040/T6041 serial0 holds an enabled PMGR chain through ps_uart0 -> ps_uart_p -> ps_sio.

With SIO runtime PM active, ps_sio_cpu releases its vote on ps_uart_p whenever
SIO idles. If serial0 lacks power-domains = <&ps_uart0> or ps_uart0 stays
disabled, opening or suspending ttySAC0 touches unpowered UART0 MMIO and raises
an asynchronous SError.
"""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
BOARDS = (
    "t6040-j614s",
    "t6040-j616s",
    "t6040-j616s-tether",
    "t6040-j773s",
    "t6041-j575c",
    "t6041-j614c",
    "t6041-j616c",
)
EXPECTED_REG = (0x4, 0x29200000, 0x0, 0x4000)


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

    if mutation == "drop-serial0-pd" and board.startswith("t6041-"):
        text += "\n&serial0 { /delete-property/ power-domains; };\n"
    elif mutation == "disable-ps-uart0" and board.startswith("t6041-"):
        text += '\n&ps_uart0 { status = "disabled"; };\n'

    subprocess.run([dtc, "-@", "-q", "-I", "dts", "-O", "dtb", "-o", str(dtb)],
                   input=text.encode("utf-8"), check=True)
    return dtb


def check_dtb(dtb):
    serial0 = symbol(dtb, "serial0")
    ps_uart0 = symbol(dtb, "ps_uart0")
    ps_uart_p = symbol(dtb, "ps_uart_p")
    ps_sio = symbol(dtb, "ps_sio")

    if not is_enabled(dtb, serial0):
        raise AssertionError(f"{dtb.name}: {serial0} is disabled")

    reg = tuple(int(w) for w in fdtget(dtb, serial0, "reg", "u"))
    if reg != EXPECTED_REG:
        raise AssertionError(f"{dtb.name}: {serial0}/reg={reg}, expected {EXPECTED_REG}")

    if not has_prop(dtb, serial0, "power-domains"):
        raise AssertionError(f"{dtb.name}: {serial0} missing power-domains")
    serial_pds = tuple(int(w) for w in fdtget(dtb, serial0, "power-domains", "u"))
    uart0_ph = phandle(dtb, ps_uart0)
    if uart0_ph not in serial_pds:
        raise AssertionError(
            f"{dtb.name}: {serial0}/power-domains={serial_pds}, expected ps_uart0 ({uart0_ph})"
        )

    for name, node in (("ps_uart0", ps_uart0), ("ps_uart_p", ps_uart_p), ("ps_sio", ps_sio)):
        if not is_enabled(dtb, node):
            raise AssertionError(f"{dtb.name}: {name} ({node}) is disabled")

    uart0_parents = tuple(int(w) for w in fdtget(dtb, ps_uart0, "power-domains", "u"))
    uart_p_ph = phandle(dtb, ps_uart_p)
    if uart_p_ph not in uart0_parents:
        raise AssertionError(
            f"{dtb.name}: {ps_uart0}/power-domains={uart0_parents}, expected ps_uart_p ({uart_p_ph})"
        )

    uart_p_parents = tuple(int(w) for w in fdtget(dtb, ps_uart_p, "power-domains", "u"))
    sio_ph = phandle(dtb, ps_sio)
    if sio_ph not in uart_p_parents:
        raise AssertionError(
            f"{dtb.name}: {ps_uart_p}/power-domains={uart_p_parents}, expected ps_sio ({sio_ph})"
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tree", type=Path, default=ROOT)
    parser.add_argument("--dtc", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument(
        "--mutation",
        choices=("drop-serial0-pd", "disable-ps-uart0"),
    )
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    tree = args.tree.resolve()

    try:
        for board in BOARDS:
            dtb = compile_dtb(tree, args.output, args.dtc, board, args.mutation)
            check_dtb(dtb)
            print(f"{board}: serial0 -> ps_uart0 -> ps_uart_p -> ps_sio PASS", flush=True)
    except AssertionError as exc:
        print(f"Assertion failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
