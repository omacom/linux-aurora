#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The InitData tables must have the shapes the macOS driver builds.

Control: tools/aurora-fwabi/gpu-initdata-shapes-check.py passes on this tree.
Each mutation changes one driver constant, in one file or in all three, or
one fact, and must make the check fail.

Usage: tools/aurora-fwabi/gpu-initdata-shapes-check-tests.py [--mutation NAME]
"""
import argparse
import importlib.util
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/gpu-initdata-shapes-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)
M5, G18, M26 = chk.FILES

# (file, constant, wrong value)
DRIVER_MUTATIONS = {
    'm5-channel-table': (M5, 'MAIN_CHANNEL_TABLE', '0x18'),
    'g18-channel-table': (G18, 'MAIN_CHANNEL_TABLE', '0x18'),
    'm26-channel-table': (M26, 'MAIN_CHANNEL_TABLE', '0x18'),
    'm5-entry-size': (M5, 'CHANNEL_ENTRY_SIZE', '0x28'),
    'g18-entry-size': (G18, 'CHANNEL_ENTRY_SIZE', '0x28'),
    'm26-entry-size': (M26, 'CHANNEL_ENTRY_SIZE', '0x28'),
    'm5-state-spacing': (M5, 'CHANNEL_STATE_SPACING', '0x8'),
    'g18-state-spacing': (G18, 'CHANNEL_STATE_SPACING', '0x8'),
    'm26-state-spacing': (M26, 'CHANNEL_STATE_SPACING', '0x8'),
    'state-stride': (G18, 'CHANNEL_STATE_STRIDE', '0x20'),
    'm5-slot-size': (M5, 'HW_REGISTER_MAP_ENTRY_SIZE', '0x20'),
    'g18-slot-size': (G18, 'HW_REGISTER_MAP_ENTRY_SIZE', '0x20'),
    'm26-slot-size': (M26, 'HW_REGISTER_MAP_ENTRY_SIZE', '0x20'),
    'g18-slots': (G18, 'G18G_26A428_HW_REGISTER_MAP_SLOTS', '53'),
    'm5-status-one': (M5, 'STATUS_BLOCK_ONE_OFFSET', '0x0'),
    'g18-status-one': (G18, 'STATUS_BLOCK_ONE_OFFSET', '0x0'),
    'm26-status-one': (M26, 'STATUS_BLOCK_ONE_OFFSET', '0x0'),
    'm5-main-size': (M5, 'MAIN_CONFIG_SIZE', '0x4c0'),
    'g18-main-size': (G18, 'MAIN_CONFIG_SIZE', '0x4c0'),
    'm26-main-size': (M26, 'MAIN_CONFIG_SIZE', '0x4c0'),
    'm26-control-ring': (M26, 'MAIN_CONTROL_RING', '0x480'),
    'm5-region-c-size': (M5, 'REGION_C_SIZE', '0xe00'),
    'g18-region-c-size': (G18, 'REGION_C_SIZE', '0xe00'),
    'm26-region-c-size': (M26, 'REGION_C_SIZE', '0xe00'),
    'm5-status-size': (M5, 'STATUS_BLOCK_SIZE', '0x10'),
    'g18-status-size': (G18, 'STATUS_BLOCK_SIZE', '0x10'),
    'm26-status-size': (M26, 'STATUS_BLOCK_SIZE', '0x10'),
    'g18-record-size': (G18, 'CONTROL_RECORD_SIZE', '0x80'),
    'm26-record-size': (M26, 'CONTROL_RECORD_SIZE', '0x80'),
    'ring-entries': (G18, 'CONTROL_RING_ENTRIES', '0x80'),
}
FACT_MUTATIONS = {
    'fact-entry': lambda s: s['channel_table'].__setitem__('entry', '0x28'),
    'fact-words': lambda s: s['channel_table']['words'].reverse(),
    'fact-slots': lambda s: s['builds'][-1].__setitem__('register_slots', 61),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(FACT_MUTATIONS | DRIVER_MUTATIONS))
    a = ap.parse_args()
    shapes, sizes = chk.facts()
    sources = chk.load()
    if a.mutation in FACT_MUTATIONS:
        FACT_MUTATIONS[a.mutation](shapes)
    if a.mutation in DRIVER_MUTATIONS:
        path, name, value = DRIVER_MUTATIONS[a.mutation]
        text, n = re.subn(rf'(const {name}: usize = )\w+;', rf'\g<1>{value};', sources[path])
        if n != 1 or text == sources[path]:
            raise SystemExit(f'mutation {a.mutation} did not apply')
        sources[path] = text
    errors, compared = chk.check(sources, shapes, sizes)
    print('\n'.join(errors))
    assert not errors, 'the InitData tables differ from the macOS driver'
    assert compared >= 204, f'only {compared} facts compared'
    print(f'PASS: {len(chk.BINDINGS)} constants bound, {compared} facts compared')
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except AssertionError as e:
        tb = e.__traceback__
        while tb.tb_next:
            tb = tb.tb_next
        print(f'FAIL line {tb.tb_lineno} ({Path(tb.tb_frame.f_code.co_filename).name}): {e}')
        sys.exit(1)
