#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Generate the MMIO scaler's polyphase filter table (apple-scaler-hw.c).

The engines programmed through MMIO (MSR hardware-version 10 to 22) take the
same kind of filter as MSR23: per axis, a symmetric kernel sampled at the
source pixels around each output position, 32 sub-pixel phases per pixel,
Q12 (4096 = 1.0). This table uses the kernels, ratio bins and quantisation of
msr23_filters.py (see there for the design), so both engine generations
filter alike; only the storage differs.

Each bin holds phases f = p/32, p = 0..16, of its 9-tap kernel, tap k at
x = k - 4 - f. The driver expands them into the engine's banks (see
asc_emit_axis() in apple-scaler-hw.c): 32 phase slots per tap, slot s
being f = s/32 for s < 16 and f = (s - 32)/32 otherwise; a negative phase is
the mirror image of the positive one (tap k of -f is tap 8 - k of f).
The MSR23 1:1 bin is not used: an MMIO axis at 1:1 runs no filter.

Ratios are src/dst in Q22, as in the engine's step registers; a step uses the
first bin whose ratio is at least the step.

Usage: mmio_filters.py              print the C initializer
       mmio_filters.py --check F    exit 1 unless source file F holds exactly this table
"""
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import msr23_filters as m  # noqa: E402


def table():
    out = []
    for kind, ratio in m.BINS:
        if kind == "one":
            continue
        q22 = ratio << 3 | (7 if kind == "up" else 0)
        h = m.kernel(kind, ratio)
        out.append((q22, [m.phase(h, p / m.PHASES) for p in range(17)]))
    return out


def emit():
    lines = []
    for ratio, phases in table():
        lines.append(f"\t{{ .ratio = 0x{ratio:x}, .phase = {{")
        for ph in phases:
            lines.append("\t\t{ " + ", ".join(str(v) for v in ph) + " },")
        lines.append("\t} },")
    return "\n".join(lines)


def parse(path):
    src = open(path).read()
    start = src.index("asc_filters[")
    body = src[start:src.index("};", start)]
    bins = re.findall(r"\.ratio = (0x[0-9a-f]+), \.phase = \{(.*?)\} \},", body, re.S)
    return [(int(r, 16), [[int(v) for v in re.findall(r"-?\d+", row)]
                          for row in re.findall(r"\{([^{}]*)\}", p)]) for r, p in bins]


def main():
    if len(sys.argv) == 3 and sys.argv[1] == "--check":
        sys.exit(0 if parse(sys.argv[2]) == table() else 1)
    print(emit())


if __name__ == "__main__":
    main()
