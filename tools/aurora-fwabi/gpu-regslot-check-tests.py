#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The GPU 27.2 register tables must equal the computed slots.

Control: every binding of tools/aurora-fwabi/gpu-regslot-check.py finds its
table and its class, and they agree. Mutations run the check on a copy of the
files with one change and must fail: a window's size changed in a hand table,
a computed slot dropped from a hand table, a relative address that differs
from the offset, an extra SGX-relative window the class does not have, an
entry that is not an integer literal, a fact's offset moved, a physical
window's base or size changed, a physical slot the chip does not have, a
host-placed SGX window moved, and a chip fact's window moved.

Usage: tools/aurora-fwabi/gpu-regslot-check-tests.py [--mutation NAME]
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
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/gpu-regslot-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)

T8103 = Path(chk.ASAHI) / 'hw/t8103.rs'
T8112 = Path(chk.ASAHI) / 'hw/t8112.rs'
T602X = Path(chk.ASAHI) / 'hw/t602x.rs'
FACTS = Path(chk.FACTS)


def hand_size(t):
    return t.replace('reg(32, Sgx(0xd61000), 0x1000,', 'reg(32, Sgx(0xd61000), 0x2000,', 1)


def hand_drop(t):
    return re.sub(r'\n\s*reg\(38, Sgx\(0xd18000\)[^\n]*', '', t, count=1)


def hand_relative(t):
    return t.replace('reg(34, Sgx(0xd10000), 0x4000, 0xd10000,', 'reg(34, Sgx(0xd10000), 0x4000, 0,', 1)


def hand_extra(t):
    return t.replace('reg(18, Sgx(0xeac000), 0x4000, 0,', 'reg(18, Sgx(0xeac000), 0x4000, 0xeac000,', 1)


def hand_expression(t):
    return t.replace('reg(37, Sgx(0xe10000), 0x1000,', 'reg(37, Sgx(0xe00000 + 0x10000), 0x1000,', 1)


def fact_offset(t):
    d = json.loads(t)
    for slot in d['builds'][0]['classes']['G14G']['sgx_relative']:
        if slot[0] == 33:
            slot[1] = '0xe08000'
    return json.dumps(d, indent=2)


def phys_base(t):
    return t.replace('reg(8, Physical(0x27d050000),', 'reg(8, Physical(0x27d054000),', 1)


def phys_size(t):
    return t.replace('reg(1, Physical(0x23b2e8000), 0x1000,', 'reg(1, Physical(0x23b2e8000), 0x2000,', 1)


def phys_extra(t):
    return t.replace('reg(8, Physical(0x27d050000),', 'reg(6, Physical(0x23b000000), 0x1000, 0, None),\n        '
                     'reg(8, Physical(0x27d050000),', 1)


def host_move(t):
    return t.replace('reg(44, Sgx(0xe08000), 0x8000, 0,', 'reg(44, Sgx(0xe0c000), 0x8000, 0,', 1)


def fact_window(t):
    d = json.loads(t)
    for slot in d['builds'][0]['classes']['G14X']['chips']['t6020']['physical']:
        if slot[0] == 1:
            slot[1] = ['0x28e478000']
    return json.dumps(d, indent=2)


MUTATIONS = {'hand-size': (T8103, hand_size), 'hand-drop': (T8103, hand_drop),
             'hand-relative': (T602X, hand_relative), 'hand-extra': (T602X, hand_extra),
             'hand-expression': (T8103, hand_expression), 'fact-offset': (FACTS, fact_offset),
             'phys-base': (T8112, phys_base), 'phys-size': (T8103, phys_size), 'phys-extra': (T8112, phys_extra),
             'host-move': (T602X, host_move), 'fact-window': (FACTS, fact_window)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    a = ap.parse_args()
    root = ROOT
    if a.mutation:
        root = Path(tempfile.mkdtemp(prefix='gpu-regslot-check-'))
        for rel in {Path(chk.ASAHI) / f for f, *_ in chk.BINDINGS} | {FACTS}:
            (root / rel).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(ROOT / rel, root / rel)
        rel, fn = MUTATIONS[a.mutation]
        before = (root / rel).read_text()
        after = fn(before)
        assert after != before, f'mutation {a.mutation} did not apply'
        (root / rel).write_text(after)
    try:
        errors, notes, bound = chk.check(root, root / FACTS)
    except ValueError as e:
        errors, bound = [str(e)], 0
    print('\n'.join(errors))
    assert not errors, 'a register table differs from the facts'
    assert bound == len(chk.BINDINGS) >= 3
    print(f'PASS: {bound} register tables carry their class\'s and chip\'s computed slots')


if __name__ == '__main__':
    try:
        sys.exit(main())
    except AssertionError as e:
        tb = e.__traceback__
        while tb.tb_next:
            tb = tb.tb_next
        print(f'FAIL line {tb.tb_lineno} ({Path(tb.tb_frame.f_code.co_filename).name}): {e}')
        sys.exit(1)
