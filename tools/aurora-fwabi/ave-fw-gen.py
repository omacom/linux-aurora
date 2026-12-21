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
ave-drv.c). Each CRC must match and every entry must have a size match
in a build row or a fixed variant. Phase 1 of the move to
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


# These 13.5 variants predate the build-key naming convention. One uses
# a literal CRC, the other a define named for the encoder ABI.
FIXED_PRELOADS = {
    'AVE_FW_TEXT_CRC_T8112_22G74': 'ave_t8112',
    'AVE_FW_TEXT_CRC_T6022_22G74': 'ave_t6022',
}

# CRC zero in the shared build table selects by size. The actual CRC
# still selects the command layout and must match the define in ave.h.
SIZE_TABLES = {
    'AVE_FW_TEXT_CRC_T6040_25G83': 'ave_t6041_builds',
    'AVE_FW_TEXT_CRC_T6041_25G83': 'ave_t6041_builds',
}


def check(builds, header, source, *, emitted=False):
    header, source = (re.sub(r'/\*.*?\*/|//[^\n]*', ' ', s, flags=re.S) for s in (header, source))
    variants = dict(re.findall(r'struct ave_variant\s+(\w+)\s*=\s*\{(.*?)\n\};', source, re.S))
    tables = dict(re.findall(r'struct ave_fw_build\s+(\w+)\[\]\s*=\s*\{(.*?)\n\};', source, re.S))
    defines = {m[1]: int(m[2], 16) for m in re.finditer(r'#define\s+(AVE_FW_TEXT_CRC_\w+)\s+(0x[0-9a-fA-F]+)', header)}
    rows = re.findall(r'\{\s*"(\w+)",\s*(0x[0-9a-fA-F]+),\s*(0x[0-9a-fA-F]+),\s*(AVE_FW_TEXT_CRC_\w+)', source)
    for b in builds:
        key = b['define']
        mine = [r for r in rows if r[3] == key]
        crc = defines.get(key)
        # The generated output always uses a named build row. Only the
        # original hand tables need the alternative encodings below.
        fixed = None if emitted else FIXED_PRELOADS.get(key)
        if fixed:
            field = re.search(r'\.text_crc\s*=\s*(\w+)\s*,', variants.get(fixed, ''))
            assert field, f'{key}: missing {fixed} preload CRC'
            crc = int(field[1], 16) if field[1].startswith('0x') else defines.get(field[1])
        assert crc is not None, f'{key}: not defined'
        assert crc == b['crc'], f"{key}: {crc:#010x} != facts {b['crc']:#010x}"
        if not emitted and key in SIZE_TABLES:
            table = tables.get(SIZE_TABLES[key], '')
            sizes = re.findall(r'\{\s*"(\w+)",\s*(0x[\da-fA-F]+),\s*(0x[\da-fA-F]+),\s*0\s*[,}]', table)
            # A size-selected row and every explicit reference must each agree.
            selected = [(name, text, data, key) for name, text, data in sizes
                        if (name, int(text, 16), int(data, 16)) == (b['build'], b['text'], b['data'])]
            assert len(selected) == 1, f'{key}: expected one size-selected row in {SIZE_TABLES[key]}'
            mine.extend(selected)
        for name, text, data, _ in mine:
            assert name == b['build'], f"{b['define']}: row names build {name}"
            assert (int(text, 16), int(data, 16)) == (b['text'], b['data']), \
                f"{b['define']}: row sizes ({text}, {data}) != facts ({b['text']:#x}, {b['data']:#x})"
        # A variant that names the define as its own .text_crc carries the sizes in its fields.
        var = 0
        for name, block in variants.items():
            if name != fixed and not re.search(rf'\.text_crc\s*=\s*{key}\s*,', block):
                continue
            t = re.search(r'\.fw_text_size\s*=\s*(0x[0-9a-fA-F]+)', block)
            d = re.search(r'\.fw_data_size\s*=\s*(0x[0-9a-fA-F]+)', block)
            if t and d and not re.search(r'\.builds\s*=', block):
                assert (int(t[1], 16), int(d[1], 16)) == (b['text'], b['data']), \
                    f"{b['define']}: variant sizes ({t[1]}, {d[1]}) != facts ({b['text']:#x}, {b['data']:#x})"
                var += 1
        assert var or (mine and not fixed), f'{key}: no matching build row or fixed variant with both sizes'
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
