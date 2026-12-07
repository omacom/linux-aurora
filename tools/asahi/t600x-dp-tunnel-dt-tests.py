#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Verify T600x J314/J316 dual-stream DP IN mux wiring against production fabric helpers."""

import argparse
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
T600X_LAPTOPS = (
    "t6000-j314s",
    "t6000-j316s",
    "t6001-j314c",
    "t6001-j316c",
)
T602X_LAPTOPS = (
    "t6020-j414s",
    "t6021-j416c",
)
T600X_DESKTOP = "t6001-j375c"
TYPEC_PORTS = (0, 1, 2)


def fdtget(dtb, node, prop, kind="s"):
    result = subprocess.run(["fdtget", "-t", kind, str(dtb), node, prop],
                            capture_output=True, text=True)
    if result.returncode != 0:
        raise AssertionError(f"{dtb.name}: {node}/{prop}: {result.stderr.strip()}")
    return result.stdout.split()


def fdtget_subnodes(dtb, node):
    result = subprocess.run(["fdtget", "-l", str(dtb), node],
                            capture_output=True, text=True)
    if result.returncode != 0:
        raise AssertionError(f"{dtb.name}: {node}: {result.stderr.strip()}")
    return result.stdout.split()


def symbol(dtb, name):
    path, = fdtget(dtb, "/__symbols__", name)
    return path


def extract_c_function(source, name):
    match = re.search(
        r'^(?:static[^\n;{}()]*\n)?[^\n;{}]*\b' + name + r'\([^;]*?\)\n\{',
        source, re.M | re.S,
    )
    if not match:
        raise AssertionError(f"production function not found: {name}")
    pos = source.index('{', match.start()) + 1
    depth = 1
    while depth:
        depth += (source[pos] == '{') - (source[pos] == '}')
        pos += 1
    return source[match.start():pos] + '\n'


def build_fabric_verifier(output):
    tunnel_h = (ROOT / "include/linux/soc/apple/dp-tunnel.h").read_text()
    core_h = (ROOT / "drivers/gpu/drm/apple/dcp-fabric-core.h").read_text()
    core_c = (ROOT / "drivers/gpu/drm/apple/dcp-fabric-core.c").read_text()

    enum_def = re.search(r'enum dcp_fabric_wiring \{.*?\n\};', core_h, re.S).group()
    funcs = "\n".join([
        extract_c_function(tunnel_h, "apple_dp_tunnel_wiring_dual"),
        extract_c_function(core_c, "dcp_fabric_wiring"),
        extract_c_function(core_c, "dcp_fabric_t6020_flow"),
        extract_c_function(core_c, "dcp_fabric_ordered_dual_stream"),
        extract_c_function(core_c, "dcp_fabric_port_crtc_mask"),
    ])

    harness = f"""
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

typedef uint32_t u32;
#define EXPORT_SYMBOL_GPL(x)

{enum_def}
{funcs}

int main(int argc, char **argv)
{{
\tif (argc != 7)
\t\treturn 2;
\tbool dpin0 = atoi(argv[1]) != 0;
\tbool dpin1 = atoi(argv[2]) != 0;
\tbool legacy = atoi(argv[3]) != 0;
\tunsigned int endpoints = (unsigned int)atoi(argv[4]);
\tbool soc_t6020 = atoi(argv[5]) != 0;
\tbool expect_dual = atoi(argv[6]) != 0;

\tenum dcp_fabric_wiring wiring = dcp_fabric_wiring(dpin0, dpin1, legacy, endpoints);
\tbool dual = apple_dp_tunnel_wiring_dual(endpoints, dpin0, dpin1, legacy);
\tbool flow = dcp_fabric_t6020_flow(true, soc_t6020, dual);
\tbool ordered = dcp_fabric_ordered_dual_stream(dual, false);

\tif (expect_dual) {{
\t\tif (wiring != DCP_FABRIC_DUAL_NAMED || !dual || !ordered) {{
\t\t\tfprintf(stderr, "expected DUAL_NAMED: wiring=%d dual=%d ordered=%d\\n",
\t\t\t\twiring, dual, ordered);
\t\t\treturn 1;
\t\t}}
\t\t/* Secondary connector pins to Type-C-only CRTC (bit 1), skipping hybrid (bit 0). */
\t\tu32 sec_mask = 0;
\t\tsec_mask = dcp_fabric_port_crtc_mask(true, ordered, false, sec_mask, 1u << 0);
\t\tsec_mask = dcp_fabric_port_crtc_mask(true, ordered, true, sec_mask, 1u << 1);
\t\tif (sec_mask != (1u << 1)) {{
\t\t\tfprintf(stderr, "unexpected secondary CRTC mask: %#x\\n", sec_mask);
\t\t\treturn 1;
\t\t}}
\t}} else {{
\t\tif (wiring != DCP_FABRIC_SINGLE_STREAM || dual || ordered) {{
\t\t\tfprintf(stderr, "expected SINGLE_STREAM: wiring=%d dual=%d ordered=%d\\n",
\t\t\t\twiring, dual, ordered);
\t\t\treturn 1;
\t\t}}
\t}}
\tif (flow != (soc_t6020 && expect_dual)) {{
\t\tfprintf(stderr, "unexpected t6020_flow=%d (soc_t6020=%d expect_dual=%d)\\n",
\t\t\tflow, soc_t6020, expect_dual);
\t\treturn 1;
\t}}
\treturn 0;
}}
"""
    src = output / "fabric_verifier.c"
    exe = output / "fabric_verifier"
    src.write_text(harness)
    subprocess.run([
        "cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
        "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
        str(src), "-o", str(exe),
    ], check=True)
    return exe


def compile_dtb(tree, output, dtc, board, mutation):
    source = tree / "arch/arm64/boot/dts/apple" / f"{board}.dts"
    suffix = f"-{mutation}" if mutation else ""
    dtb = output / f"{board}{suffix}.dtb"
    text = subprocess.check_output([
        "cpp", "-nostdinc", "-undef", "-D__DTS__",
        "-I", str(tree / "scripts/dtc/include-prefixes"),
        "-x", "assembler-with-cpp", str(source),
    ]).decode("utf-8")

    if mutation and board in T600X_LAPTOPS:
        if mutation == "drop-dpin-controls":
            text += (
                "\n&dcpext0 {\n"
                "\tmux-controls = <&atcphy3_xbar 0>, <&atcphy0_xbar 0>,\n"
                "\t\t       <&atcphy1_xbar 0>, <&atcphy2_xbar 0>;\n"
                "\tmux-control-names = \"dp-xbar\", \"typec0\", \"typec1\", \"typec2\";\n"
                "};\n"
                "&dcpext1 {\n"
                "\tmux-controls = <&atcphy0_xbar 0>, <&atcphy1_xbar 0>,\n"
                "\t\t       <&atcphy2_xbar 0>;\n"
                "\tmux-control-names = \"typec0\", \"typec1\", \"typec2\";\n"
                "};\n"
            )
        elif mutation == "drop-dpin1":
            text += (
                "\n&dcpext1 {\n"
                "\tmux-controls = <&atcphy0_xbar 0>, <&atcphy1_xbar 0>,\n"
                "\t\t       <&atcphy2_xbar 0>,\n"
                "\t\t       <&atcphy0_xbar 1>, <&atcphy1_xbar 1>,\n"
                "\t\t       <&atcphy2_xbar 1>;\n"
                "\tmux-control-names = \"typec0\", \"typec1\", \"typec2\",\n"
                "\t\t\t    \"typec0-dpin0\", \"typec1-dpin0\", \"typec2-dpin0\";\n"
                "};\n"
            )
        elif mutation == "wrong-dpin-cell":
            text += (
                "\n&dcpext0 {\n"
                "\tmux-controls = <&atcphy3_xbar 0>, <&atcphy0_xbar 0>,\n"
                "\t\t       <&atcphy1_xbar 0>, <&atcphy2_xbar 0>,\n"
                "\t\t       <&atcphy0_xbar 1>, <&atcphy1_xbar 1>,\n"
                "\t\t       <&atcphy2_xbar 1>,\n"
                "\t\t       <&atcphy0_xbar 1>, <&atcphy1_xbar 2>,\n"
                "\t\t       <&atcphy2_xbar 2>;\n"
                "\tmux-control-names = \"dp-xbar\", \"typec0\", \"typec1\", \"typec2\",\n"
                "\t\t\t    \"typec0-dpin0\", \"typec1-dpin0\", \"typec2-dpin0\",\n"
                "\t\t\t    \"typec0-dpin1\", \"typec1-dpin1\", \"typec2-dpin1\";\n"
                "};\n"
            )
        else:
            raise AssertionError(f"unknown mutation: {mutation}")

    subprocess.run(
        [dtc, "-@", "-q", "-I", "dts", "-O", "dtb", "-o", str(dtb)],
        input=text.encode("utf-8"),
        check=True,
    )
    return dtb


def parse_mux_map(dtb, dcp_path):
    names = fdtget(dtb, dcp_path, "mux-control-names", "s")
    raw = [int(w, 16) for w in fdtget(dtb, dcp_path, "mux-controls", "x")]
    if len(raw) != 2 * len(names):
        raise AssertionError(f"{dtb.name}: {dcp_path}: mux-controls length mismatch")
    return {
        names[i]: (raw[2 * i], raw[2 * i + 1])
        for i in range(len(names))
    }


def verify_dual_board(dtb, verifier, soc_t6020):
    dcpext0 = symbol(dtb, "dcpext0")
    dcpext1 = symbol(dtb, "dcpext1")
    mux_maps = {
        "dcpext0": parse_mux_map(dtb, dcpext0),
        "dcpext1": parse_mux_map(dtb, dcpext1),
    }

    for port in TYPEC_PORTS:
        xbar_path = symbol(dtb, f"atcphy{port}_xbar")
        xbar_phandle = int(fdtget(dtb, xbar_path, "phandle", "x")[0], 16)
        typec_path = symbol(dtb, f"typec{port}")
        endpoints = fdtget_subnodes(dtb, f"{typec_path}/ports/port@3")
        ep_count = sum(1 for e in endpoints if e.startswith("endpoint"))
        if (not soc_t6020 and ep_count != 2) or ep_count < 2:
            raise AssertionError(
                f"{dtb.name}: typec{port}/ports/port@3 unexpected endpoint count {ep_count}"
            )

        for dcp_name, mmap in mux_maps.items():
            primary_name = f"typec{port}"
            dpin0_name = f"typec{port}-dpin0"
            dpin1_name = f"typec{port}-dpin1"

            if mmap.get(primary_name) != (xbar_phandle, 0):
                raise AssertionError(
                    f"{dtb.name}: {dcp_name}: {primary_name} expected ({xbar_phandle:#x}, 0), "
                    f"got {mmap.get(primary_name)}"
                )
            has_dpin0 = mmap.get(dpin0_name) == (xbar_phandle, 1)
            has_dpin1 = mmap.get(dpin1_name) == (xbar_phandle, 2)
            has_legacy = f"typec{port}-usb4" in mmap

            if dpin0_name in mmap and not has_dpin0:
                raise AssertionError(
                    f"{dtb.name}: {dcp_name}: {dpin0_name} points at wrong crossbar/cell "
                    f"{mmap[dpin0_name]} (expected ({xbar_phandle:#x}, 1))"
                )
            if dpin1_name in mmap and not has_dpin1:
                raise AssertionError(
                    f"{dtb.name}: {dcp_name}: {dpin1_name} points at wrong crossbar/cell "
                    f"{mmap[dpin1_name]} (expected ({xbar_phandle:#x}, 2))"
                )

            run = subprocess.run([
                str(verifier),
                str(int(has_dpin0)),
                str(int(has_dpin1)),
                str(int(has_legacy)),
                str(ep_count),
                str(int(soc_t6020)),
                "1",
            ], capture_output=True, text=True)
            if run.returncode != 0:
                raise AssertionError(
                    f"{dtb.name}: {dcp_name} port typec{port}: {run.stderr.strip()}"
                )


def verify_single_desktop(dtb, verifier):
    dcpext1 = symbol(dtb, "dcpext1")
    mmap = parse_mux_map(dtb, dcpext1)
    typec0 = symbol(dtb, "typec0")
    endpoints = fdtget_subnodes(dtb, f"{typec0}/ports/port@3")
    ep_count = sum(1 for e in endpoints if e.startswith("endpoint"))
    has_dpin0 = "typec0-dpin0" in mmap
    has_dpin1 = "typec0-dpin1" in mmap
    has_legacy = "typec0-usb4" in mmap
    run = subprocess.run([
        str(verifier),
        str(int(has_dpin0)),
        str(int(has_dpin1)),
        str(int(has_legacy)),
        str(ep_count),
        "0",
        "0",
    ], capture_output=True, text=True)
    if run.returncode != 0:
        raise AssertionError(f"{dtb.name}: desktop check failed: {run.stderr.strip()}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dtc", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument(
        "--mutation",
        choices=("drop-dpin-controls", "drop-dpin1", "wrong-dpin-cell"),
    )
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    verifier = build_fabric_verifier(args.output)

    for board in T600X_LAPTOPS:
        dtb = compile_dtb(ROOT, args.output, args.dtc, board, args.mutation)
        verify_dual_board(dtb, verifier, soc_t6020=False)
        print(f"{board}: dual-stream DP IN 0/1 mux controls verified (t6020_flow=0)", flush=True)

    for board in T602X_LAPTOPS:
        dtb = compile_dtb(ROOT, args.output, args.dtc, board, None)
        verify_dual_board(dtb, verifier, soc_t6020=True)
        print(f"{board}: dual-stream DP IN 0/1 mux controls verified (t6020_flow=1)", flush=True)

    desktop_dtb = compile_dtb(ROOT, args.output, args.dtc, T600X_DESKTOP, None)
    verify_single_desktop(desktop_dtb, verifier)
    print(f"{T600X_DESKTOP}: single-stream desktop wiring preserved", flush=True)


if __name__ == "__main__":
    try:
        main()
    except AssertionError as exc:
        print(f"Assertion failed: {exc}", file=sys.stderr)
        raise SystemExit(1)
