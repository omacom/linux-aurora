#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host tests verifying T6030 sleep quiesce register block enum mapping."""

import argparse
from collections import Counter
from pathlib import Path
import re
import sys

MUTATIONS = {
    "pcie-dart-offset": (
        '\tt6030.qblk[T6030_QBLK_PCIE_DART0] = t6030_map_phandle(s, "apple,pcie-darts", 0);\n'
        '\tt6030.qblk[T6030_QBLK_PCIE_DART1] = t6030_map_phandle(s, "apple,pcie-darts", 1);',
        '\tfor (i = 0; i < 2; i++)\n'
        '\t\tt6030.qblk[T6030_QBLK_PCIE_DART0 + i] =\n'
        '\t\t\tt6030_map_phandle(s, "apple,pcie-darts", i);',
    ),
}


def parse_qblk_enum(quiesce_text: str) -> list[str]:
    m = re.search(r"enum\s+t6030_qblk\s*\{(.*?)\};", quiesce_text, re.S)
    if not m:
        raise AssertionError("enum t6030_qblk not found in sleep-t6030-quiesce.h")
    names = []
    for raw in m.group(1).splitlines():
        line = raw.split("//", 1)[0].strip()
        if not line or line.startswith("/*") or line.startswith("*"):
            continue
        tok = line.rstrip(",").strip()
        if tok == "T6030_QBLK_COUNT":
            break
        if "=" in tok:
            raise AssertionError(f"unexpected explicit enumerator value: {tok}")
        names.append(tok)
    if not names:
        raise AssertionError("empty enum t6030_qblk")
    return names


def check_qblk_mapping(quiesce_text: str, sleep_text: str) -> list[str]:
    errors: list[str] = []
    enum_names = parse_qblk_enum(quiesce_text)
    enum_index = {name: idx for idx, name in enumerate(enum_names)}
    count = len(enum_names)

    writes: Counter[int] = Counter()

    # Check indexed loop assignments: for (i = 0; i < N; i++) t6030.qblk[BASE + i] = ...
    loop_re = re.compile(
        r"for\s*\(\s*i\s*=\s*0\s*;\s*i\s*<\s*(\d+)\s*;\s*i\+\+\s*\)\s*"
        r"t6030\.qblk\[\s*(T6030_QBLK_[A-Z0-9_]+)\s*\+\s*i\s*\]\s*=",
        re.S,
    )
    matched_spans = []
    for m in loop_re.finditer(sleep_text):
        matched_spans.append(m.span())
        bound = int(m.group(1))
        base = m.group(2)
        if base not in enum_index:
            errors.append(f"unknown qblk enum base in loop: {base}")
            continue
        start = enum_index[base]
        prefix = re.sub(r"0$", "", base)
        for offset in range(bound):
            slot = start + offset
            if slot >= count:
                errors.append(f"{base} + {offset} exceeds T6030_QBLK_COUNT ({count})")
                continue
            writes[slot] += 1
            expected = f"{prefix}{offset}"
            actual = enum_names[slot]
            if actual != expected:
                errors.append(
                    f"non-contiguous qblk loop {base} + {offset}: "
                    f"indexed {actual} (slot {slot}) instead of {expected}"
                )

    # Mask matched loop regions before scanning direct assignments
    masked = list(sleep_text)
    for lo, hi in matched_spans:
        for pos in range(lo, hi):
            masked[pos] = " "
    direct_text = "".join(masked)

    # Reject any remaining arithmetic inside t6030.qblk[...] writes
    for m in re.finditer(r"t6030\.qblk\[([^\]]+)\]\s*=", direct_text):
        expr = m.group(1).strip()
        if expr in enum_index:
            writes[enum_index[expr]] += 1
        else:
            errors.append(f"unsupported qblk write index expression: t6030.qblk[{expr}]")

    for idx, name in enumerate(enum_names):
        n = writes[idx]
        if n == 0:
            errors.append(f"unmapped qblk enum slot: {name} (index {idx})")
        elif n > 1:
            errors.append(f"qblk enum slot overwritten ({n} writes): {name} (index {idx})")

    # Verify every table entry in sleep-t6030-quiesce.h references a known mapped slot
    for ref in sorted(set(re.findall(r"\b(T6030_QBLK_[A-Z0-9_]+)\b", quiesce_text))):
        if ref == "T6030_QBLK_COUNT":
            continue
        if ref not in enum_index:
            errors.append(f"quiesce table references unknown qblk: {ref}")
        elif writes[enum_index[ref]] != 1:
            errors.append(f"quiesce table uses improperly mapped qblk: {ref}")

    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mutation", choices=sorted(MUTATIONS), help="run one negative control")
    args = parser.parse_args()

    repo = Path(__file__).resolve().parents[2]
    quiesce_text = (repo / "drivers/soc/apple/sleep-t6030-quiesce.h").read_text()
    sleep_text = (repo / "drivers/soc/apple/sleep-t6030.h").read_text()

    if args.mutation:
        target, replacement = MUTATIONS[args.mutation]
        if sleep_text.count(target) != 1:
            print(f"FAIL: mutation target {args.mutation} not found", file=sys.stderr)
            return 2
        sleep_text = sleep_text.replace(target, replacement, 1)

    errors = check_qblk_mapping(quiesce_text, sleep_text)
    if errors:
        for err in errors:
            print(f"AssertionError: {err}", file=sys.stderr)
        return 1

    print("PASS: all 13 T6030 qblk enum slots mapped uniquely and contiguously where indexed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
