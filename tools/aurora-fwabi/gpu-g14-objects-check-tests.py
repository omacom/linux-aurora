#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The G14 27.2 init-data object sizes and words must match the macOS driver's.

Control: tools/aurora-fwabi/gpu-g14-objects-check.py passes on this tree.
Each mutation changes one driver constant, layout member or fact, and must
make the check fail.

Usage: tools/aurora-fwabi/gpu-g14-objects-check-tests.py [--mutation NAME]
"""
import argparse
import importlib.util
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/gpu-g14-objects-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)
A, R, M = chk.ABI, chk.ROOT_RS, chk.INIT


def const(path, name, value):
    return path, rf'(const {name}: (?:usize|u32) = )\w+;', rf'\g<1>{value};'


def member(lname, old, new):
    """Replace `old` inside one Layout literal."""
    return A, rf'(const {lname}: Layout = Layout \{{\n(?:(?!^\}};).)*?){re.escape(old)}', rf'\g<1>{new}'


DRIVER_MUTATIONS = {
    'globals-bytes': const(A, 'GLOBALS_BYTES', '0xe50'),
    'power-bytes': const(A, 'POWER_RECORD_BYTES', '0x6a8'),
    'controller-const': const(R, 'CONTROLLER_BYTES', '0x6c40'),
    'controller-bytes': member('LAYOUT_G14X', 'controller_bytes: 0x9c68', 'controller_bytes: 0x9c60'),
    'record-bytes': member('LAYOUT_G14X', '(0x25c, 0x1248)', '(0x25c, 0x1048)'),
    'ring-records': const(R, 'RING_RECORDS', '128'),
    'trace-records': const(R, 'TRACE_RECORDS', '256'),
    'record-stride': const(M, 'RX_BYTES', '0x40'),
    'recovery-phase': const(A, 'RECOVERY_PHASE', '0x4c04'),
    'flush-ring': member('LAYOUT_G14X', 'flush_ring: 0x5168', 'flush_ring: 0x5170'),
    'power-word': const(A, 'POWER_AVERAGE_MW', '0x5dc'),
    'aux-table': const(A, 'AUX_PSTATES_AFR', '0x1cb0'),
    'aux-cap': const(A, 'AUX_PSTATE_CAP', '12'),
    'dpe-budgets': const(A, 'DPE_PPT_DC_BUDGETS', '0xb0'),
    'dpe-bytes': const(A, 'DPE_PPT_BYTES', '0x6d8'),
    'globals-shared': const(R, 'GLOBALS_SHARED1', '0xf0'),
    'controller-shared': const(R, 'CONTROLLER_SHARED3', '0x62b4'),
    'controller-run': member('LAYOUT_G14X', 'shift(0x62ac, 0x6c48, 0x3020)', 'shift(0x62ac, 0x6c48, 0x3018)'),
    'globals-run': member('LAYOUT_G14X', 'shift(0x78, 0xa14, 4)', 'shift(0x78, 0xa14, 2)'),
    'progress': (A, r'\(0x99c, 100\)', '(0x996, 100)'),
}
FACT_MUTATIONS = {
    'fact-size': lambda b: b['G14G']['sizes'].__setitem__('hardware', '0x2780'),
    'fact-field': lambda b: b['G14X']['objects']['control']['fields'].remove(['0x5190', 4]),
    'fact-array': lambda b: b['G14X']['objects']['hardware']['arrays'].remove(['0x1b6c', 4]),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(FACT_MUTATIONS | DRIVER_MUTATIONS))
    a = ap.parse_args()
    facts = json.loads(chk.FACTS.read_text())
    sources = chk.load()
    if a.mutation in FACT_MUTATIONS:
        FACT_MUTATIONS[a.mutation]({b['gpu']: b for b in facts['builds']})
    if a.mutation in DRIVER_MUTATIONS:
        path, pat, new = DRIVER_MUTATIONS[a.mutation]
        text, n = re.subn(pat, new, sources[path], count=1, flags=re.M | re.S)
        if n != 1 or text == sources[path]:
            raise SystemExit(f'mutation {a.mutation} did not apply')
        sources[path] = text
    errors, proven = chk.check(sources, facts)
    print('\n'.join(errors))
    assert not errors, 'the G14 27.2 objects differ from the macOS driver'
    assert proven >= 81, f'only {proven} sizes and words checked'
    assert {b['gpu'] for b in facts['builds']} == set(chk.FAMILIES), 'a G14 family has no facts'
    print(f'PASS: {len(chk.BINDINGS)} constants bound, {proven} sizes and words checked')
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
