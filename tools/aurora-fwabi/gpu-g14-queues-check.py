#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the M1/M2 27.2 GPU driver's queue, ring and table constants against macOS.

drivers/gpu/drm/asahi/gpu-g14-queues.json holds what the macOS 27.2 GPU driver
and firmware do:

  data masters   the number of the vertex, fragment and compute queues
  rings          the place of the event, log, trace and statistics rings in
                 the channel list, after the main table's 13 channels
  event          the record kind and word that name a timed-out slot
  queue record   the bytes and count of the firmware's per-command records
  FwUtil         the bytes from the driver's table to the next field
  aux tables     the bytes of an auxiliary operating-point table

The auxiliary table's rows and voltage lanes are checked through its size: the
two leading words, then a frequency and, for each lane, two voltages per row
must fill it, which only one pair of row and lane counts does.

Usage: tools/aurora-fwabi/gpu-g14-queues-check.py [--root DIR]
"""
import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DIR = 'drivers/gpu/drm/asahi'
FACTS = f'{DIR}/gpu-g14-queues.json'
RUN, ABI = 'gpu/v27_2.rs', 'g14_v27_2_abi.rs'
FILES = (RUN, ABI)

BINDINGS = [(RUN, n) for n in ('TILER', 'FRAGMENT', 'COMPUTE', 'EVENT_RING', 'LOG_RINGS', 'TRACE_RING',
                               'STATISTICS_RING', 'QUEUE_RECORD_BYTES')]
BINDINGS += [(ABI, n) for n in ('TIMEOUT_SLOT_OFFSET', 'FWUTIL_TUNABLES_BYTES', 'AUX_PSTATE_ROWS', 'AUX_PSTATE_LANES')]


def const(text, name):
    """The integer of the one `const NAME: T = <integer>;`."""
    found = re.findall(rf'^\s*(?:pub\(crate\) )?const {name}: \w+ = (0x[0-9a-fA-F_]+|[0-9_]+);', text, re.M)
    if len(found) != 1:
        raise ValueError(f'{len(found)} plain definitions of {name}, not one')
    return int(found[0].replace('_', ''), 0)


def number(value):
    return int(value, 0) if isinstance(value, str) else value


def aux_bytes(rows, lanes):
    return 8 + 4 * rows + 2 * 4 * rows * lanes


def check(facts, texts):
    """(errors, number of comparisons)."""
    errors, n = [], 0

    def equal(path, name, want):
        nonlocal n
        n += 1
        try:
            have = const(texts[path], name)
        except ValueError as e:
            errors.append(f'{path}: {e}')
            return None
        if have != want:
            errors.append(f'{path}: {name} = {have:#x}, macOS: {want:#x}')
        return have

    for name, kind in (('TILER', 'vertex'), ('FRAGMENT', 'fragment'), ('COMPUTE', 'compute')):
        equal(RUN, name, facts['data_masters'][kind])
    for name, ring in (('EVENT_RING', 'event'), ('LOG_RINGS', 'log'), ('TRACE_RING', 'trace'),
                       ('STATISTICS_RING', 'statistics')):
        equal(RUN, name, facts['main_rings'] + facts['extra_rings'].index(ring))

    record = facts['queue_record']
    equal(RUN, 'QUEUE_RECORD_BYTES', number(record['bytes']))
    run = re.sub(r'//[^\n]*', '', texts[RUN])
    masks = re.findall(r'let index = \(\([^;]* >> 8\) & (\w+)\) as usize;\s*let at = QUEUE_RECORDS \+ index', run)
    n += 1
    if not masks or len(masks) != run.count('QUEUE_RECORDS +'):
        errors.append(f'{RUN}: not every record lookup masks its index the way this check reads')
    for mask in masks:
        n += 1
        if int(mask, 0) != record['count'] - 1:
            errors.append(f'{RUN}: a lookup masks the record index with {mask}, macOS has {record["count"]} records')

    event = facts['event']
    at, width = event['slot']
    equal(ABI, 'TIMEOUT_SLOT_OFFSET', number(at))
    n += 1
    if width != 4 or not re.search(rf'^\s*{event["timeout"]} => EventKind::Timeout,', texts[ABI], re.M):
        errors.append(f'{ABI}: event kind {event["timeout"]} is not the timeout record')

    # The driver's table: an enable word, then the fields macOS has from fabric_states on.
    util = facts['fwutil']
    start = number(util['fabric_states']) - 4
    equal(ABI, 'FWUTIL_TUNABLES_BYTES', number(util['next']) - start)
    n += 2
    if f'fwutil_tunables: Some({start:#x})' not in texts[ABI]:
        errors.append(f'{ABI}: the tunables do not start at Globals +{start:#x}')
    if not number(util['period']) < number(util['levels_at']) <= \
            number(util['next']) - util['levels'] * util['level_bytes']:
        errors.append(f'{FACTS}: the tunables\' levels do not fit before the next field')

    aux = {k: number(v) for k, v in facts['aux_tables'].items()}
    equal(ABI, 'AUX_PSTATES_CS', aux['cs'])
    equal(ABI, 'AUX_PSTATES_AFR', aux['afr'])
    size = aux['afr'] - aux['cs']
    fits = [(r, v) for r in range(1, 65) for v in range(1, 9) if aux_bytes(r, v) == size]
    n += 1
    if len(fits) != 1 or aux['next'] - aux['afr'] != size:
        errors.append(f'{FACTS}: the auxiliary tables do not give one row and lane count: {fits}')
    else:
        equal(ABI, 'AUX_PSTATE_ROWS', fits[0][0])
        equal(ABI, 'AUX_PSTATE_LANES', fits[0][1])
    return errors, n


def load(root):
    facts = json.loads((root / FACTS).read_text())
    return facts, {p: (root / DIR / p).read_text() for p in FILES}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', type=Path, default=ROOT)
    a = ap.parse_args()
    errors, n = check(*load(a.root))
    for e in errors:
        print('MISMATCH', e)
    print(f'{n} queue, ring and table comparisons with macOS 27.2')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
