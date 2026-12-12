#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The ANE staged-loader image pins must equal the computed facts.

Control: tools/aurora-fwabi/ane-pin-check.py binds every pinned image of
ane_fw_validate.h to its facts row. Mutations run the check on a copy with
one change and must fail: a SHA-256 byte, a segment size, an __rtk_patch
address, the tunables address and the header's load command count changed in
the header, a size written as an expression, and the image's facts row
removed.

Usage: tools/aurora-fwabi/ane-pin-check-tests.py [--mutation NAME]
"""
import argparse
import importlib.util
import json
import re
import shutil
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/ane-pin-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)

H = Path(chk.HEADER)
F = Path(chk.FACTS)


def sha_byte(t):
    return t.replace('0xa9, 0xc4, 0xb7, 0x71', '0xa8, 0xc4, 0xb7, 0x71', 1)


def seg_size(t):
    return t.replace('{ 0x000000, 0x0c4000, 0x004000, 0x0c4000, "__TEXT" }',
                     '{ 0x000000, 0x0c8000, 0x004000, 0x0c4000, "__TEXT" }', 1)


def rtk(t):
    return t.replace('0xca9b3', '0xca9b4', 1)


def tunables(t):
    return t.replace('.tunables_vm = 0xccbb8', '.tunables_vm = 0xccbc0', 1)


def ncmds(t):
    return re.sub(r'(#define ANE_FW_NCMDS\s+)5', r'\g<1>6', t, count=1)


def expression(t):
    return t.replace('.size = 0x4c5b28,', '.size = 0x4c5b20 + 8,', 1)


def no_row(t):
    d = json.loads(t)
    d['images'] = [r for r in d['images'] if r['image'] != 't602x_ane0_fw_selene_rc4x']
    return json.dumps(d)


MUTATIONS = {'sha-byte': (H, sha_byte), 'seg-size': (H, seg_size), 'rtk': (H, rtk), 'tunables': (H, tunables),
             'ncmds': (H, ncmds), 'expression': (H, expression), 'no-row': (F, no_row)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    a = ap.parse_args()
    root = ROOT
    if a.mutation:
        root = Path(tempfile.mkdtemp(prefix='ane-pin-check-'))
        for rel in (H, F):
            (root / rel).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(ROOT / rel, root / rel)
        rel, fn = MUTATIONS[a.mutation]
        before = (root / rel).read_text()
        after = fn(before)
        assert after != before, f'mutation {a.mutation} did not apply'
        (root / rel).write_text(after)
    errors, bound = chk.check(root)
    print('\n'.join(errors))
    assert not errors, 'a pinned ANE image differs from its computed facts'
    assert set(bound) >= {'ane_fw_selene', 'ane_fw_bia'}, sorted(bound)
    print(f'PASS: {len(bound)} pinned ANE images equal their computed facts')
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
