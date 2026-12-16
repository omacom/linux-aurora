#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Emit or check the MT7932 station request table, one row per distinct extended RAM image."""
import argparse
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DRIVER = 'drivers/net/wireless/mediatek/mt7932'
FACTS = Path(__file__).with_name('mt7932-join.json')


def generate(facts):
    images = {}
    for build in ('25G83', '26A428', '26B123', '26B131'):
        if build not in facts:
            raise ValueError(f'missing {build}')
    for build, row in sorted(facts.items()):
        size, crc, length = row['ram_bytes'], row['ram_crc32'], row['join_bytes']
        if not 36 <= size <= 0xffffffff or not re.fullmatch(r'0x[0-9a-f]{8}', crc):
            raise ValueError(f'{build} has an invalid RAM identity')
        if images.setdefault((size, crc), length) != length:
            raise ValueError(f'{build} conflicts with another length for the same image')
    base = facts['25G83']['join_bytes']
    extended = set(images.values()) - {base}
    if len(extended) != 1 or min(extended) != base + 12:
        raise ValueError('expected the base request and one 12-byte extension')
    defines = f'#define MT7932_JOIN_BASE {base}\n#define MT7932_JOIN_EXTENDED {min(extended)}'
    rows = [f'\t\t{{ {size}, {crc}, MT7932_JOIN_EXTENDED }},'
            for (size, crc), length in images.items() if length != base]
    return defines, '\n'.join(rows)


def check(facts, protocol, firmware):
    defines, rows = generate(facts)
    if '\n'.join(re.findall(r'^#define MT7932_JOIN_.*$', protocol, re.M)) != defines:
        raise ValueError('station request sizes differ')
    table = re.findall(r'\} formats\[\] = \{\n(.*?)\n\t\};', firmware, re.S)
    if table != [rows]:
        raise ValueError('station request image table differs')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    facts = json.loads(FACTS.read_text())
    driver = ROOT / DRIVER
    if args.check:
        check(facts, (driver / 'protocol.h').read_text(), (driver / 'firmware.h').read_text())
    else:
        print(*generate(facts), sep='\n')
