#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The G14 27.2 command layouts must match the commands the macOS driver builds.

Control: tools/aurora-fwabi/gpu-g14-commands-check.py passes on this tree.
Each mutation changes one driver constant, layout member or fact, and must
make the check fail.

Usage: tools/aurora-fwabi/gpu-g14-commands-check-tests.py [--mutation NAME]
"""
import argparse
import importlib.util
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/gpu-g14-commands-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)
A, R = chk.ABI, chk.RENDER


def const(path, name, value):
    return path, rf'(const {name}: (?:usize|u32|u64) = )\w+;', rf'\g<1>{value};'


def text(old, new):
    return A, re.escape(old), new


DRIVER_MUTATIONS = {
    'command-type': const(A, 'COMPUTE_COMMAND', '2'),
    'user-timestamps': const(A, 'COMPUTE_USER_TIMESTAMPS', '0x2fe'),
    'flush-stamps': const(A, 'COMPUTE_FLUSH_STAMPS', '0x2b6'),
    'sampler-heap': const(A, 'COMPUTE_SAMPLER_HEAP', '0x28c'),
    'sampler-count': const(A, 'COMPUTE_SAMPLER_COUNT', '0x290'),
    'sampler-max': const(A, 'COMPUTE_SAMPLER_MAX', '0x294'),
    'job-meta': text('job_meta: 0x298,', 'job_meta: 0x29c,'),
    'latch': text('latch: 0x334,', 'latch: 0x348,'),
    'g14x-tail': const(A, 'COMPUTE_G14X_TAIL', '0x570'),
    'job-parameters': const(A, 'COMPUTE_JOB_PARAMETERS1', '0x70'),
    'vertex-parameters': const(R, 'VERTEX_JOB_PARAMETERS1', '0x40'),
    'vertex-tiling': const(R, 'VERTEX_TILING', '0x3c0'),
    'fragment-parameters1': const(R, 'FRAGMENT_JOB_PARAMETERS1', '0x88'),
    'fragment-parameters2': const(R, 'FRAGMENT_JOB_PARAMETERS2', '0x3d0'),
    'cdm-config-word': const(A, 'JOB_PARAMETERS2_CDM_CONFIG', '0x62'),
    'helper-config': text('helper_config: 0x758,', 'helper_config: 0x75c,'),
    'list-offset': text('registers: Some(0x40),', 'registers: Some(0x38),'),
    'list-stride': const(A, 'REGISTER_WRITE_BYTES', '16'),
    'list-address': const(A, 'REGISTER_LIST_SELF', '0x708'),
    'list-count': const(A, 'REGISTER_LIST_COUNT', '0x70a'),
    'compute-register': const(A, 'USC_EXEC_BASE_CP', '0x10070'),
    'vertex-register': text('0x1c9c8, 0x1c041', '0x1c9c8, 0x1c049'),
    'fragment-order': text('0x15379, 0x15381', '0x15381, 0x15379'),
    'vertex-run': text('shift(0x45c, 0x648, 0x304)', 'shift(0x45c, 0x648, 0x300)'),
    'fragment-run': text('shift(0x4b8, 0x9b0, 0x2e8)', 'shift(0x4b8, 0x9b0, 0x2e0)'),
}
FACT_MUTATIONS = {
    'fact-field': lambda b: b['G14X']['compute']['fields'].remove(['0x82c', 4]),
    'fact-register': lambda b: b['G14X']['compute']['register_list']['registers'].remove('0x1a540'),
    'fact-type': lambda b: b['G14X']['compute'].__setitem__('type', 4),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(FACT_MUTATIONS | DRIVER_MUTATIONS))
    a = ap.parse_args()
    facts = json.loads(chk.FACTS.read_text())
    sources = chk.load()
    if a.mutation in FACT_MUTATIONS:
        FACT_MUTATIONS[a.mutation]({b['gpu']: b['commands'] for b in facts['builds']})
    if a.mutation in DRIVER_MUTATIONS:
        path, pat, new = DRIVER_MUTATIONS[a.mutation]
        text, n = re.subn(pat, new, sources[path], count=1, flags=re.M | re.S)
        if n != 1 or text == sources[path]:
            raise SystemExit(f'mutation {a.mutation} did not apply')
        sources[path] = text
    errors, compared = chk.check(sources, facts)
    print('\n'.join(errors))
    assert not errors, 'the G14 27.2 commands differ from the macOS driver'
    assert compared >= 304, f'only {compared} words compared'
    assert {b['gpu'] for b in facts['builds']} == set(chk.COMPUTE), 'a G14 family has no facts'
    print(f'PASS: {len(chk.BINDINGS)} constants bound, {compared} words compared')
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
