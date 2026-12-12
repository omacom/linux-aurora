#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The M1/M2 27.2 queue, ring and table constants must match the macOS GPU driver's.

Control: tools/aurora-fwabi/gpu-g14-queues-check.py passes on this tree. Each
mutation changes one driver constant or one fact and must fail.

Usage: tools/aurora-fwabi/gpu-g14-queues-check-tests.py [--mutation NAME]
"""
import argparse
import importlib.util
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/gpu-g14-queues-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)


def value(path, name, new):
    def apply(facts, texts):
        texts[path], n = re.subn(rf'(const {name}: \w+ = )[^;]+;', rf'\g<1>{new};', texts[path], count=1)
        assert n == 1, f'stale mutation: no {name}'
    return apply


def swap(path, old, new):
    def apply(facts, texts):
        assert old in texts[path], f'stale mutation: {old}'
        texts[path] = texts[path].replace(old, new)
    return apply


def fact(key, sub, new):
    def apply(facts, texts):
        if sub is None:
            facts[key] = new
        else:
            facts[key][sub] = new
    return apply


MUTATIONS = {
    'tiler': value(chk.RUN, 'TILER', '1'),
    'fragment': value(chk.RUN, 'FRAGMENT', '0'),
    'compute': value(chk.RUN, 'COMPUTE', '3'),
    'event-ring': value(chk.RUN, 'EVENT_RING', '12'),
    'log-rings': value(chk.RUN, 'LOG_RINGS', '15'),
    'trace-ring': value(chk.RUN, 'TRACE_RING', '14'),
    'statistics-ring': value(chk.RUN, 'STATISTICS_RING', '17'),
    'record-bytes': value(chk.RUN, 'QUEUE_RECORD_BYTES', '0x60'),
    'record-mask-dispatch': swap(chk.RUN, '(stamps[dm] >> 8) & 0x7f', '(stamps[dm] >> 8) & 0xff'),
    'record-mask-render': swap(chk.RUN, '(job.expected_stamp >> 8) & 0x7f', '(job.expected_stamp >> 8) & 0xff'),
    'record-mask-none': swap(chk.RUN, 'let index = ((stamps[dm] >> 8) & 0x7f) as usize', 'let index = (stamps[dm] >> 8) as usize'),
    'record-count': fact('queue_record', 'count', 256),
    'timeout-slot': value(chk.ABI, 'TIMEOUT_SLOT_OFFSET', '0x10'),
    'timeout-kind': swap(chk.ABI, '4 => EventKind::Timeout,', '5 => EventKind::Timeout,'),
    'fwutil-bytes': value(chk.ABI, 'FWUTIL_TUNABLES_BYTES', '0x24'),
    'fwutil-place': swap(chk.ABI, 'fwutil_tunables: Some(0x9e4)', 'fwutil_tunables: Some(0x9e8)'),
    'fwutil-levels': fact('fwutil', 'levels', 5),
    'aux-rows': value(chk.ABI, 'AUX_PSTATE_ROWS', '15'),
    'aux-lanes': value(chk.ABI, 'AUX_PSTATE_LANES', '1'),
    'aux-place': value(chk.ABI, 'AUX_PSTATES_AFR', '0x1cb0'),
    'aux-next': fact('aux_tables', 'next', '0x1df0'),
    'ring-order': fact('extra_rings', None, ['log', 'event', 'trace', 'statistics']),
    'constant-gone': swap(chk.ABI, 'const TIMEOUT_SLOT_OFFSET:', 'const TIMEOUT_SLOT_AT:'),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    a = ap.parse_args()
    facts, texts = chk.load(ROOT)
    if a.mutation:
        try:
            MUTATIONS[a.mutation](facts, texts)
        except AssertionError as e:
            raise SystemExit(str(e))
    errors, n = chk.check(facts, texts)
    print('\n'.join(errors))
    assert not errors, 'a queue, ring or table constant differs from macOS'
    assert n == 21 and len(chk.BINDINGS) == 12, f'{n} comparisons, {len(chk.BINDINGS)} constants'
    print(f'PASS: {n} comparisons, {len(chk.BINDINGS)} constants')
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
