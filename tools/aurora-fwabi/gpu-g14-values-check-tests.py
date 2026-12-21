#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Values the M1/M2 27.2 GPU driver writes must match what macOS writes there.

Control: tools/aurora-fwabi/gpu-g14-values-check.py passes on this tree. Each
mutation changes one driver constant, one place it is written or one fact, and
must fail.

Usage: tools/aurora-fwabi/gpu-g14-values-check-tests.py [--mutation NAME]
"""
import argparse
import importlib.util
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/gpu-g14-values-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)


def value(path, name, new):
    def apply(facts, texts):
        texts[path], n = re.subn(rf'(const {name}: \w+ = )[^;]+;', rf'\g<1>{new};', texts[path], count=1)
        assert n == 1, f'stale mutation: no {name}'
    return apply


def swap(path, old, new):
    def apply(facts, texts):
        assert texts[path].count(old) == 1, f'stale mutation: {old}'
        texts[path] = texts[path].replace(old, new)
    return apply


def fact(obj, words):
    def apply(facts, texts):
        facts['objects'][obj]['words'] = words
    return apply


MUTATIONS = {
    'unk-38': value(chk.ABI, 'PARAMETERS_UNK_38', '0x8c61'),
    'unk-38-place': swap(chk.ABI, '(0x38, PARAMETERS_UNK_38)', '(0x40, PARAMETERS_UNK_38)'),
    'unk-58': value(chk.ABI, 'PARAMETERS_UNK_58', '0'),
    'parameters': value(chk.ABI, 'COMPUTE_JOB_PARAMETERS1', '0x70'),
    'alarm-enable': value(chk.RUN, 'ALARM_ENABLE', '0'),
    'alarm-place': swap(chk.RUN, '(0x2f34, ALARM_ENABLE)', '(0x2f38, ALARM_ENABLE)'),
    'grow-reply': value(chk.ABI, 'GROW_REPLY', '7'),
    'grow-size': swap(chk.ABI, 'record[..8].copy_from_slice(&[\n            GROW_REPLY',
                      'record[..7].copy_from_slice(&[\n            GROW_REPLY'),
    'user-buffer': value(chk.RENDER, 'SCENE_USER_BUFFER', '0x28'),
    'user-buffer-unk-20': value(chk.RENDER, 'SCENE_USER_BUFFER', '0x20'),
    'shared1': value(chk.RUN, 'SHARED1_BYTES', '0xa4'),
    'shared2': value(chk.RUN, 'SHARED2_BYTES', '0x518'),
    'samplers': value(chk.RENDER, 'FRAG_SAMPLERS13', '0x8a4'),
    'tail-start': value(chk.ABI, 'COMPUTE_TAIL_START', '0x1c0'),
    'fact-policy': fact('policy', [['0x2f34', 4, '0x0']]),
    'fact-scene': fact('scene', [['0x20', 8, None]]),
    'constant-gone': swap(chk.RUN, 'const ALARM_ENABLE:', 'const ALARM_ON:'),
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
    errors, n = chk.check(facts, texts, ROOT)
    print('\n'.join(errors))
    assert not errors, 'a value differs from macOS'
    assert n == 11 and len(chk.BINDINGS) == 9, f'{n} comparisons, {len(chk.BINDINGS)} constants'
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
