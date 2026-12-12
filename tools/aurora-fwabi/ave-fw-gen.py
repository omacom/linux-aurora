#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Generate the AVE firmware build keys from drivers/media/platform/apple/ave/ave-fw-facts.json.

Each fact entry (SoC, macOS build) gives the TEXT and DATA sizes iBoot
preloads and the TEXT CRC-32 that identifies the build. The generator
prints, per entry, the ave.h define and the ave-drv.c build row:

    #define AVE_FW_TEXT_CRC_<SOC>_<BUILD> 0x...
    { "<BUILD>", text_size, data_size, AVE_FW_TEXT_CRC_<SOC>_<BUILD> },

(the per-boot word offset, the row's fifth field, is driver policy and is
not part of the facts).

--check DIR compares every entry with the hand tables in DIR (ave.h and
ave-drv.c): the define must exist with the fact's CRC, and every build row
that names that define must carry the fact's sizes. Phase 1 of the move to
generated tables: the facts must equal what the driver carries today.

Usage: tools/aurora-fwabi/ave-fw-gen.py [--facts JSON] [--check DIR]
"""
import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
AVE = ROOT / 'drivers/media/platform/apple/ave'


def load(path):
    out = []
    facts = json.loads(Path(path).read_text())
    assert facts.get('kind') == 'ave', f"{path}: not an AVE facts file (kind {facts.get('kind')!r})"
    for e in facts['builds']:
        crc = int(e['text_crc'], 16)
        assert 0 < crc <= 0xffffffff, f"{e['soc']} {e['build']}: CRC out of range"
        out.append({'define': f"AVE_FW_TEXT_CRC_{e['soc'].upper()}_{e['build'].upper()}", 'build': e['build'],
                    'text': int(e['text_size'], 16), 'data': int(e['data_size'], 16), 'crc': crc})
    return out


def emit(b):
    return (f"#define {b['define']} {b['crc']:#010x}\n"
            f"\t{{ \"{b['build']}\", {b['text']:#x}, {b['data']:#x}, {b['define']} }},\n")


def check(builds, header, source):
    defines = {m[1]: int(m[2], 16) for m in re.finditer(r'#define\s+(AVE_FW_TEXT_CRC_\w+)\s+(0x[0-9a-fA-F]+)', header)}
    rows = re.findall(r'\{\s*"(\w+)",\s*(0x[0-9a-fA-F]+),\s*(0x[0-9a-fA-F]+),\s*(AVE_FW_TEXT_CRC_\w+)', source)
    for b in builds:
        assert b['define'] in defines, f"{b['define']}: not defined"
        assert defines[b['define']] == b['crc'], f"{b['define']}: {defines[b['define']]:#010x} != facts {b['crc']:#010x}"
        mine = [r for r in rows if r[3] == b['define']]
        for name, text, data, _ in mine:
            assert name == b['build'], f"{b['define']}: row names build {name}"
            assert (int(text, 16), int(data, 16)) == (b['text'], b['data']), \
                f"{b['define']}: row sizes ({text}, {data}) != facts ({b['text']:#x}, {b['data']:#x})"
        # A variant that names the define as its own .text_crc carries the sizes in its fields.
        var = 0
        for blk in re.finditer(r'struct ave_variant \w+ = \{(.*?)\n\};', source, re.S):
            if not re.search(rf'\.text_crc\s*=\s*{b["define"]}\s*,', blk[1]):
                continue
            t = re.search(r'\.fw_text_size\s*=\s*(0x[0-9a-fA-F]+)', blk[1])
            d = re.search(r'\.fw_data_size\s*=\s*(0x[0-9a-fA-F]+)', blk[1])
            if t and d and not re.search(r'\.builds\s*=', blk[1]):
                assert (int(t[1], 16), int(d[1], 16)) == (b['text'], b['data']), \
                    f"{b['define']}: variant sizes ({t[1]}, {d[1]}) != facts ({b['text']:#x}, {b['data']:#x})"
                var += 1
        print(f"{b['define']}: generated == hand (CRC, {len(mine)} build row(s), {var} variant(s))")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--facts', default=str(AVE / 'ave-fw-facts.json'))
    ap.add_argument('--check', metavar='DIR')
    a = ap.parse_args()
    builds = load(a.facts)
    if a.check:
        d = Path(a.check)
        check(builds, (d / 'ave.h').read_text(), (d / 'ave-drv.c').read_text())
    else:
        sys.stdout.write(''.join(emit(b) for b in builds))


if __name__ == '__main__':
    main()
