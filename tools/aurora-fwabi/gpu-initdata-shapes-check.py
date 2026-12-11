#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the InitData tables that macOS fills in loops, in the three G17/G18 encoders, against
drivers/gpu/drm/asahi/gpu-initdata-shapes.json and the object sizes in gpu-fw-facts.json.

This check proves, for m5/initdata.rs, g18/fw/initdata.rs and g17/fw/m5/initdata.rs:

  CHANNELS   MAIN_CHANNEL_TABLE, CHANNEL_ENTRY_SIZE, CHANNEL_STATE_SPACING and the channel numbers; CHANNEL_STATE_STRIDE
             holds a ring's whole state
  REGISTERS  HW_REGISTER_MAP_OFFSET (m5 has no name for it), HW_REGISTER_MAP_ENTRY_SIZE and the slot counts
  STATUS     STATUS_BLOCK_ONE_OFFSET
  CONTROL    CONTROL_RECORD_SIZE times the records in the ring is the size of the ring
  SIZES      MAIN_CONFIG_SIZE, REGION_C_SIZE and STATUS_BLOCK_SIZE, which the driver rounds up, hold the whole object, and
             the control ring the driver puts behind the main configuration (MAIN_CONTROL_RING) starts where it ends

Usage: tools/aurora-fwabi/gpu-initdata-shapes-check.py
"""
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / 'drivers/gpu/drm/asahi'
M5, G18, M26 = 'm5/initdata.rs', 'g18/fw/initdata.rs', 'g17/fw/m5/initdata.rs'
FILES = (M5, G18, M26)
# The GPUs whose region C the 0x1000-byte REGION_C_SIZE is for; G17X has its own M5_REGION_C_ALLOCATION.
REGION_C_GPUS = ('G17G', 'G17P', 'G18G')
COMMON = ('MAIN_CHANNEL_TABLE', 'CHANNEL_ENTRY_SIZE', 'CHANNEL_STATE_SPACING', 'HW_REGISTER_MAP_ENTRY_SIZE',
          'STATUS_BLOCK_ONE_OFFSET')
# Not bound: the sizes this check only proves large enough (SIZES, CHANNEL_STATE_STRIDE).
BINDINGS = sorted([(f, n) for f in FILES for n in COMMON] + [(G18, 'CONTROL_RECORD_SIZE'), (G18, 'CONTROL_RING_ENTRIES'),
                                                             (M26, 'CONTROL_RECORD_SIZE')])
SLOTS = [(M5, 'HW_REGISTER_MAP_SLOTS', '25'), (G18, 'HW_REGISTER_MAP_SLOTS', '25'),
         (G18, 'G18G_26A428_HW_REGISTER_MAP_SLOTS', '26'), (M26, 'COMMON26_HW_REGISTER_MAP_SLOTS', '26')]


def const(text, name):
    m = re.search(rf'const {name}: usize = (\w+);', text)
    if not m:
        raise SystemExit(f'gpu-initdata-shapes-check: no constant {name}')
    return int(m[1], 0)


def check(sources, shapes, sizes):
    """(errors, number of facts compared)."""
    errors, compared = [], 0

    def need(ok, message):
        nonlocal compared
        compared += 1
        if not ok:
            errors.append(message)

    table, regs = shapes['channel_table'], shapes['register_map']
    index = sizes['allocation_index']
    objects = [(b['build'], g, {n: int(s, 16) for n, s in zip(index, v['allocation_sizes'])})
               for b in sizes['builds'] for g, v in b.get('chips', {}).items() if g[:3] in ('G17', 'G18')]
    state = [int(x, 16) for x in shapes['ring_state']]
    for path in FILES:
        src = sources[path]

        def equal(name, fact):
            need(const(src, name) == fact, f'{path} {name} is {const(src, name):#x}, macOS has {fact:#x}')

        equal('MAIN_CHANNEL_TABLE', int(table['offset'], 16))
        equal('CHANNEL_ENTRY_SIZE', int(table['entry'], 16))
        equal('CHANNEL_ENTRY_STATE_COUNT', len(table['words']) - 1)
        equal('WORK_CHANNEL_COUNT', table['work_channels'])
        equal('CONTROL_CHANNEL_INDEX', table['control'])
        equal('PARTIAL_CHANNEL_INDEX', table['partial'])
        for i, word in enumerate(state):
            need(i * const(src, 'CHANNEL_STATE_SPACING') == word, f'{path} CHANNEL_STATE_SPACING: state word {i} is at {word:#x}')
        if path != M5:
            equal('HW_REGISTER_MAP_OFFSET', int(regs['offset'], 16))
        equal('HW_REGISTER_MAP_ENTRY_SIZE', int(regs['entry'], 16))
        equal('STATUS_BLOCK_ONE_OFFSET', int(shapes['status_block_one'], 16))
        for build, gpu, size in objects:
            need(const(src, 'MAIN_CONTROL_RING') == size['MAIN_CONFIG'],
                 f'{path} MAIN_CONTROL_RING: the {build} {gpu} main configuration ends at {size["MAIN_CONFIG"]:#x}')
            need(const(src, 'MAIN_CONFIG_SIZE') > size['MAIN_CONFIG'],
                 f'{path} MAIN_CONFIG_SIZE: the {build} {gpu} object is {size["MAIN_CONFIG"]:#x} bytes')
            need(const(src, 'STATUS_BLOCK_SIZE') >= size['STATUS_A'],
                 f'{path} STATUS_BLOCK_SIZE: the {build} {gpu} object is {size["STATUS_A"]:#x} bytes')
            need(gpu not in REGION_C_GPUS or const(src, 'REGION_C_SIZE') >= size['REGION_C'],
                 f'{path} REGION_C_SIZE: the {build} {gpu} object is {size["REGION_C"]:#x} bytes')
            if path != M5:
                need(const(src, 'CONTROL_RECORD_SIZE') * shapes['control_ring_entries'] == size['CONTROL_RING'],
                     f'{path} CONTROL_RECORD_SIZE: the {build} {gpu} ring is {size["CONTROL_RING"]:#x} bytes')
    need(const(sources[G18], 'CONTROL_RING_ENTRIES') == shapes['control_ring_entries'], 'CONTROL_RING_ENTRIES differs from macOS')
    need(const(sources[G18], 'CHANNEL_STATE_STRIDE') >= state[-1] + state[1], 'CHANNEL_STATE_STRIDE does not hold a ring state')
    need([int(x, 16) for x in table['words']] == [0, 8, 16, 24], 'a channel table entry is not four addresses')
    for path, name, release in SLOTS:
        for b in shapes['builds']:
            if b['build'].startswith(release):
                need(const(sources[path], name) == b['register_slots'], f'{path} {name} differs from {b["build"]} {b["gpu"]}')
    return errors, compared


def load():
    return {p: re.sub(r'//[^\n]*', '', (DRIVER / p).read_text()) for p in FILES}


def facts():
    return [json.loads((DRIVER / f).read_text()) for f in ('gpu-initdata-shapes.json', 'gpu-fw-facts.json')]


def main():
    errors, compared = check(load(), *facts())
    for e in errors:
        print(f'FAIL: {e}')
    print(f'{"FAIL" if errors else "PASS"}: {compared} InitData table shapes and sizes against the macOS driver')
    return bool(errors)


if __name__ == '__main__':
    sys.exit(main())
