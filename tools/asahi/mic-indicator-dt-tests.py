#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check compiled AOP microphone indicator routes against the interim board policy.

Camera-light laptops delegate the on-screen microphone indicator to the
compositor. The other AOP laptops must keep the array route and the low-power
route where the capture PCM exists. Both classes are checked on compiled DTBs,
including inherited properties on board variants. A node that describes the
low-power microphone's ring (its DART stream, `iommus`) exposes that capture
PCM, so it needs the low-power route too.
"""

import argparse
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
DTS = "arch/arm64/boot/dts/apple"
AUDIO = re.compile(r"apple,t\d+-aop-audio")
# Board identities covered by the camera-light policy in Linux #5169.
DESKTOP_MIC_BOARDS = {
    "apple,j293", "apple,j313", "apple,j314c", "apple,j314s", "apple,j316c",
    "apple,j316s", "apple,j413", "apple,j414c", "apple,j414s", "apple,j415",
    "apple,j416c", "apple,j416s", "apple,j433", "apple,j434", "apple,j456",
    "apple,j457", "apple,j493", "apple,j504", "apple,j514c", "apple,j514m",
    "apple,j514s", "apple,j516c", "apple,j516m", "apple,j516s", "apple,j604",
    "apple,j613", "apple,j614c", "apple,j614s", "apple,j615", "apple,j616c",
    "apple,j616s", "apple,j623", "apple,j624", "apple,j704", "apple,j713",
    "apple,j714c", "apple,j714s", "apple,j715", "apple,j716c", "apple,j716s",
    "apple,j813", "apple,j815",
}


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
    elif mutation == "restore-led-hpai" and board == "t8132-j713":
        text += "\n&aop_audio { apple,hpai-indicator = <&dcp>; };\n"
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
    m = re.search(rf"^{re.escape(name)}(?:\s*=\s*(.*));$", body, re.M)
    return None if m is None else (m.group(1) or "")


def check(board, dts):
    found = nodes(dts)
    root = next(body for path, body in found if path == "/")
    if prop(root, "chassis-type") != '"laptop"':
        return None
    audio = []
    for path, body in found:
        compatible = prop(body, "compatible") or ""
        status = prop(body, "status")
        if AUDIO.search(compatible) and status in (None, '"okay"', '"ok"'):
            audio.append((path, body, compatible))
    if not audio:
        return None
    desktop = bool(DESKTOP_MIC_BOARDS.intersection(re.findall(r'"([^"]+)"',
                                                               prop(root, "compatible") or "")))
    problems = []
    for path, body, compatible in audio:
        hpai = prop(body, "apple,hpai-indicator") is not None
        lpai = prop(body, "apple,lpai-indicator") is not None
        if desktop:
            if hpai or lpai:
                problems.append(f"{board}: {path} still has a kernel microphone indicator route")
            continue
        if not hpai:
            problems.append(f"{board}: {path} lacks apple,hpai-indicator (array ungated)")
        if not lpai and prop(body, "iommus") is not None:
            problems.append(f"{board}: {path} lacks apple,lpai-indicator (low-power mic ungated)")
    return problems


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tree", type=Path, default=ROOT)
    parser.add_argument("--dtc", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--mutation", choices=("drop-hpai", "drop-lpai", "ungated-lp-ring", "restore-led-hpai"))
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
    print(f"{checked} laptop boards: all enabled AOP audio nodes match the indicator routing policy")
    return 0


if __name__ == "__main__":
    sys.exit(main())
