#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check compiled AOP microphone indicator routes against the board policy.

Every laptop routes its built-in camera to the built-in panel's indicator
(apple,camera-indicator on every ISP node, enabled or left to the boot
loader), and marks the cameras with a hardware in-use light
(apple,camera-privacy-led: every laptop but the MacBook Neo and the PROLED
MacBook Pros), which the kernel then gates only on request. Every AOP laptop
gates its
microphone array on the built-in panel's indicator
(apple,hpai-indicator), and its low-power microphone (apple,lpai-indicator)
wherever that capture PCM exists: on every AOP generation that has one, and
on any node that describes the low-power microphone's ring (its DART stream,
`iommus`). Checked on compiled DTBs, including inherited properties on board
variants.
"""

import argparse
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
DTS = "arch/arm64/boot/dts/apple"
AUDIO = re.compile(r"apple,t\d+-aop-audio")
ISP = re.compile(r"\"apple,t\d+-isp\"")
# Laptops whose camera has no hardware in-use light: the panel indicator is its only one.
NO_CAMERA_LIGHT = ("t8140-j700", "t6050-k114c", "t6050-k114s", "t6050-k116c", "t6050-k116s")
# AOP generations without a low-power capture PCM: no lpai gate to describe.
NO_LPAI = ("apple,t6050-aop-audio", "apple,t8142-aop-audio", "apple,t8152-aop-audio")
def boards(tree):
    text = (tree / DTS / "Makefile").read_text(encoding="utf-8")
    return sorted(set(re.findall(r"^dtb-\$\(CONFIG_ARCH_APPLE\)\s*\+=\s*(\S+)\.dtb", text, re.M)))


def compile_dtb(tree, output, dtc, board, mutation):
    source = tree / DTS / f"{board}.dts"
    text = subprocess.check_output([
        "cpp", "-nostdinc", "-undef", "-D__DTS__",
        "-I", str(tree / "scripts/dtc/include-prefixes"),
        "-x", "assembler-with-cpp", str(source),
    ]).decode("utf-8")
    if mutation == "drop-hpai" and board == "t6050-k114s":
        text += "\n&aop_audio { /delete-property/ apple,hpai-indicator; };\n"
    elif mutation == "drop-lpai" and board == "t8140-j700":
        text += "\n&aop_audio { /delete-property/ apple,lpai-indicator; };\n"
    elif mutation == "ungated-lp-ring" and board == "t6050-k114s":
        text += "\n&aop_audio { iommus = <&aop_dart 9>; /delete-property/ apple,lpai-indicator; };\n"
    elif mutation == "drop-notch-hpai" and board == "t8132-j713":
        text += "\n&aop_audio { /delete-property/ apple,hpai-indicator; };\n"
    elif mutation == "drop-notch-camera" and board == "t8132-j713":
        text += "\n&isp { /delete-property/ apple,camera-indicator; };\n"
    elif mutation == "led-on-neo" and board == "t8140-j700":
        text += "\n&isp { apple,camera-privacy-led; };\n"
    elif mutation == "drop-notch-led" and board == "t8132-j713":
        text += "\n&isp { /delete-property/ apple,camera-privacy-led; };\n"
    dtb = output / f"{board}.dtb"
    subprocess.run([dtc, "-q", "-I", "dts", "-O", "dtb", "-o", str(dtb)],
                   input=text.encode("utf-8"), check=True)
    return subprocess.check_output([dtc, "-q", "-I", "dtb", "-O", "dts", str(dtb)]).decode("utf-8")


def nodes(dts):
    """(path, body) for every node, body without its child nodes."""
    stack, out = [], []
    bodies = []
    for line in dts.splitlines():
        s = line.strip()
        m = re.match(r"^([^\s{}]+)\s*\{$", s)
        if m:
            name = m.group(1)
            stack.append("" if name == "/" else name)
            bodies.append([])
        elif s == "};":
            path = "/".join(stack) or "/"
            out.append((path if path.startswith("/") else "/" + path, "\n".join(bodies.pop())))
            stack.pop()
        elif bodies:
            bodies[-1].append(s)
    return out


def prop(body, name):
    m = re.search(rf"^{re.escape(name)}(?:\s*=\s*(.*))?;$", body, re.M)
    return None if m is None else (m.group(1) or "")


def check(board, dts):
    found = nodes(dts)
    root = next(body for path, body in found if path == "/")
    if prop(root, "chassis-type") != '"laptop"':
        return None
    problems = []
    for path, body in found:
        # Whatever its status: the boot loader enables the ISP on some boards.
        if not ISP.search(prop(body, "compatible") or ""):
            continue
        if prop(body, "apple,camera-indicator") is None:
            problems.append(f"{board}: {path} lacks apple,camera-indicator (camera ungated)")
        light = prop(body, "apple,camera-privacy-led") is not None
        if board in NO_CAMERA_LIGHT and light:
            problems.append(f"{board}: {path} claims a camera light it does not have (camera ungated)")
        elif board not in NO_CAMERA_LIGHT and not light:
            problems.append(f"{board}: {path} lacks apple,camera-privacy-led (camera light not described)")
    audio = []
    for path, body in found:
        compatible = prop(body, "compatible") or ""
        status = prop(body, "status")
        if AUDIO.search(compatible) and status in (None, '"okay"', '"ok"'):
            audio.append((path, body, compatible))
    if not audio:
        return problems
    for path, body, compatible in audio:
        hpai = prop(body, "apple,hpai-indicator") is not None
        lpai = prop(body, "apple,lpai-indicator") is not None
        lp_pcm = prop(body, "iommus") is not None or not any(c in compatible for c in NO_LPAI)
        if not hpai:
            problems.append(f"{board}: {path} lacks apple,hpai-indicator (array ungated)")
        if not lpai and lp_pcm:
            problems.append(f"{board}: {path} lacks apple,lpai-indicator (low-power mic ungated)")
    return problems


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tree", type=Path, default=ROOT)
    parser.add_argument("--dtc", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--mutation", choices=("drop-hpai", "drop-lpai", "ungated-lp-ring", "drop-notch-hpai",
                                                  "drop-notch-camera", "led-on-neo", "drop-notch-led"))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    tree = args.tree.resolve()

    problems, checked = [], 0
    for board in boards(tree):
        result = check(board, compile_dtb(tree, args.output, args.dtc, board, args.mutation))
        if result is None:
            continue
        checked += 1
        problems += result
    if checked == 0:
        problems.append("no laptop board with AOP audio found")
    for p in problems:
        print(f"Assertion failed: {p}", file=sys.stderr)
    if problems:
        return 1
    print(f"{checked} laptop boards: all enabled cameras and AOP audio nodes match the indicator routing policy")
    return 0


if __name__ == "__main__":
    sys.exit(main())
