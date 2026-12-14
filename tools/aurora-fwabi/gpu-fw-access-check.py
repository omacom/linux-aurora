#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check driver offsets that only the GPU firmware uses against drivers/gpu/drm/asahi/gpu-fw-accesses.json.

The facts list, per macOS build and GPU firmware image, the firmware's own loads and stores in the object that holds
its recovery state and at the end of the hardware data. The macOS driver does not touch these words, or not all of
them, so only the firmware proves them. This check proves:

  RECOVERY  each recovery word of the G18 and M5 drivers is one the firmware accesses with the driver's width, and the
            recovery-info array starts where the firmware fills it; on G18 it ends at the firmware's entry index
  SNAPSHOT  the G14 27.2 recovery snapshot starts where the firmware fills it
  KSM       the hardware data's four completion descriptors start at the table offset, one stride apart: a pointer at
            +0 and, on G18, a u32 cursor the firmware loads and stores
  FIXED     the hardware-data fixed word is a u32 the firmware loads
  INSERT    the 27.3 hardware data is the 27.2 one with one u32 at M5_26C5035_HW_FORCED_IDLE_TIMEOUT: the firmware
            loads that word, and each other word at its 27.2 place, moved by 4 from there on

The M5 driver's hardware-data offsets are the M5 Pro's (image g17x): M5_HW_DATA_INSERT_LEN above the base M5's (g17g)
past M5_HW_DATA_INSERT.

Usage: tools/aurora-fwabi/gpu-fw-access-check.py
"""
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / 'drivers/gpu/drm/asahi'
FACTS = DRIVER / 'gpu-fw-accesses.json'
M5, G18, G14 = 'g17/fw/m5/initdata.rs', 'g18/fw/initdata.rs', 'g14_v27_2_abi.rs'
M5_IMAGES = ['26A428 g17g', '26A428 g17x', '26B123 g17g', '26B123 g17x', '26C5035 g17g', '26C5035 g17x']
G18_IMAGES = ['26A428 g18g', '26B123 g18g']
G14_IMAGES = ['26B123 g14g', '26B123 g14s', '26B123 g14c', '26B123 g14d']
B = 'G18G_26A428_STATUS_B_RECOVERY_'
# (file, constant, width, kinds the firmware must do, images)
RECOVERY = [(G18, B + n, w, k, G18_IMAGES) for n, w, k in (
    ('INFO', 4, 'i'), ('EMITTED', 4, 'ls'), ('SOURCE_COUNT', 4, 's'), ('COMMAND', 4, 's'), ('REASON', 4, 's'),
    ('DETAIL', 8, 's'), ('SLOT_MASK', 8, 's'), ('EPOCH', 8, 's'), ('STATE', 4, 'ls'), ('HOST', 4, 's'))]
RECOVERY += [(M5, 'M5_' + n, w, k, M5_IMAGES) for n, w, k in (
    ('RECOVERY_INFO', 4, 'i'), ('RECOVERY_SLOTS_WALKED', 4, 's'), ('RECOVERY_SLOT_WORD', 4, 's'),
    ('RECOVERY_REASON', 4, 's'), ('RECOVERY_DETAIL', 8, 's'), ('RECOVERY_SLOT_MASK', 8, 's'),
    ('RECOVERY_STATE', 4, 'ls'), ('HOST_RECOVERY', 4, 's'), ('PROGRESS', 4, 's'))]
RECOVERY += [(G14, 'RECOVERY_SNAPSHOT', 4, 'i', G14_IMAGES)]
STRIDE, TABLE = 'G17P_KSM_COMPLETION_DESCRIPTOR_STRIDE', 'KSM_COMPLETION_TABLE_OFFSET'
CURSOR, FIXED = 'G18G_26A428_KSM_COMPLETION_CURSOR', 'COMMON26_HW_FIXED_WORD_OFFSET'
IDLE, INSERT, INSERT_LEN = 'M5_26C5035_HW_FORCED_IDLE_TIMEOUT', 'M5_HW_DATA_INSERT', 'M5_HW_DATA_INSERT_LEN'
BINDINGS = sorted({(f, n) for f, n, *_ in RECOVERY} | {
    (G18, B + 'INFO_ENTRIES'), (G18, STRIDE), (M5, STRIDE), (G18, 'G18G_26A428_' + TABLE), (M5, 'COMMON26_' + TABLE),
    (G18, CURSOR), (M5, FIXED), (M5, IDLE)})


def load():
    return {f: (DRIVER / f).read_text() for f in (M5, G18, G14)}


def facts():
    doc = json.loads(FACTS.read_text())
    assert doc['kind'] == 'gpu-fw-accesses'
    return {name: {obj: {(int(o, 16), w): k for o, w, k in rows} for obj, rows in image.items()}
            for name, image in doc['images'].items()}


def check(sources, images):
    """(errors, words proven)"""
    errors, proven = [], 0

    def const(f, name):
        m = re.search(rf'\bconst {name}: \w+ = (0x[\da-fA-F_]+|\d+);', sources[f])
        assert m, f'{f}: no constant {name}'
        return int(m[1].replace('_', ''), 0)

    def has(what, image, obj, off, width, kinds):
        nonlocal proven
        got = images[image][obj].get((off, width), '')
        if all(k in got for k in kinds):
            proven += 1
        else:
            errors.append(f'{what}: the {image} firmware does not access {obj} +{off:#x} as {width} bytes ({kinds})')

    def insert(image):
        return const(M5, INSERT_LEN) if image.endswith('g17x') else 0

    for f, name, width, kinds, names in RECOVERY:
        for image in names:
            has(name, image, 'recovery', const(f, name), width, kinds)
            if kinds == 'i':        # {flags, target} entries: both words
                has(name, image, 'recovery', const(f, name) + 4, width, kinds)
    info, entries = const(G18, B + 'INFO'), const(G18, B + 'INFO_ENTRIES')
    if info + 8 * entries != const(G18, B + 'EMITTED'):
        errors.append(f'{B}INFO_ENTRIES: {entries} entries from {info:#x} do not end at the entry index')

    for f, table, names in ((G18, 'G18G_26A428_' + TABLE, G18_IMAGES), (M5, 'COMMON26_' + TABLE, M5_IMAGES)):
        for image in names:
            base = const(f, table) + insert(image) + (4 if image.startswith('26C5035') else 0)
            for k in range(4):
                at = base + k * const(f, STRIDE)
                has(STRIDE, image, 'hw_data', at, 8, 'l')
                has(CURSOR, image, 'hw_data', at + const(G18, CURSOR), 4, 'ls')
    for image in M5_IMAGES:
        has(FIXED, image, 'hw_data', const(M5, FIXED) + insert(image), 4, 'l')

    for gen in ('g17g', 'g17x'):
        old, new = (images[f'{b} {gen}']['hw_data'] for b in ('26B123', '26C5035'))
        at = const(M5, IDLE)
        if gen == 'g17g':
            at -= const(M5, INSERT_LEN)
        has(IDLE, f'26C5035 {gen}', 'hw_data', at, 4, 'l')
        moved = {(o + 4 if o >= at else o, w): k for (o, w), k in old.items()}
        for (o, w) in sorted(set(moved) ^ (set(new) - {(at, 4)})):
            errors.append(f'{IDLE}: the 26C5035 {gen} hardware data is not the 26B123 one with a u32 at {at:#x} '
                          f'(+{o:#x}, {w} bytes)')
    return errors, proven


def main():
    errors, proven = check(load(), facts())
    for e in errors:
        print(f'FAIL: {e}')
    if errors:
        return 1
    print(f'PASS: {proven} words are ones the GPU firmware uses there; {len(BINDINGS)} constants bound')
    return 0


if __name__ == '__main__':
    sys.exit(main())
