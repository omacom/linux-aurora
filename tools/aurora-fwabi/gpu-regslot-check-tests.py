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
host-placed SGX window moved, a mapped row dropped or left uninstalled, a
physical row with a relative offset, and a G14X MCC mask or bank mismatch.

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
T600X = Path(chk.ASAHI) / 'hw/t600x.rs'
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


def phys_g13x_temperature(t):
    return t.replace('reg(1, Physical(0x28e488000),', 'reg(1, Physical(0x28e494000),', 1)


def g13x_mcc_count(t):
    return t.replace('MCC_COUNT_T6000: usize = 4;', 'MCC_COUNT_T6000: usize = 8;', 1)


def phys_temperature(t):
    return t.replace('reg(1, Physical(0x28e478000),', 'reg(1, Physical(0x28e460000),', 1)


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


def phys_drop(t):
    return re.sub(r'\n\s*reg\(1, Physical\(0x28e460000\)[^\n]*', '', t, count=1)


def phys_relative(t):
    return t.replace('Physical(0x23b2c0000), 0x1000, 0,', 'Physical(0x23b2c0000), 0x1000, 0x1000,', 1)


def host_unmap(t):
    return t.replace('Sgx(0xeac000), 0x4000, 0, Some(0)', 'Sgx(0xeac000), 0x4000, 0, None', 1)


def sgx_unmap(t):
    return t.replace('Sgx(0), 0x20000, 0, Some(0)', 'Sgx(0), 0x20000, 0, None', 1)


def mcc_count(t):
    return t.replace('MCC_COUNT_T6020: usize = 4;', 'MCC_COUNT_T6020: usize = 3;', 1)


def mcc_mask(t):
    return t.replace('(1 << MCC_COUNT_T6020) - 1', '(1 << MCC_COUNT_T6020) - 2', 1)


def mcc_unbound(t):
    return t.replace('active_mccs: Some(ACTIVE_MCCS_V27_2_T6020)', 'active_mccs: None', 1)


def g14x_windows(t, kind, index, change):
    d = json.loads(t)
    for slot, bases, _ in d['builds'][0]['classes']['G14X']['chips']['t6020'][kind]:
        if slot == index:
            bases[:] = change(bases)
            break
    else:
        raise ValueError(f'no {kind} slot {index}')
    return json.dumps(d, indent=2)


def mcc_window(t):
    return g14x_windows(t, 'physical', 3, lambda bases: bases[:-1])


def mcc_duplicate(t):
    return g14x_windows(t, 'physical', 3, lambda bases: bases[:-1] + [bases[0]])


def host_extra_window(t):
    return g14x_windows(t, 'host_sgx', 18, lambda bases: bases + [hex(int(bases[0], 0) + 0x4000)])


def select_other(t):
    return t.replace('registers: REGISTERS_V27_2,', 'registers: &[],', 1)


def aic_drop(t):
    return re.sub(r'\n\s*reg\(0, Physical\([^\n]*', '', t, count=1)


def aic_move(t):
    return t.replace('reg(0, Physical(0x23b0c4000)', 'reg(0, Physical(0x23b0c8000)', 1)


def aic_size(t):
    return t.replace('reg(0, Physical(0x23b104000), 0x4000,', 'reg(0, Physical(0x23b104000), 0x8000,', 1)


def aic_install(t):
    return t.replace('Physical(0x23b0c4000), 0x4000, 0, None', 'Physical(0x23b0c4000), 0x4000, 0, Some(0)', 1)


def aic_unmap(t):
    return t.replace('Physical(0x28e106000), 0x4000, 0, Some(0)', 'Physical(0x28e106000), 0x4000, 0, None', 1)


def aic_extra(t):
    d = json.loads(t)
    physical = d['builds'][0]['classes']['G14G']['chips']['t8112']['physical']
    next(bases for slot, bases, _ in physical if slot == 0).append('0x23b0c8000')
    return json.dumps(d, indent=2)


def dual_die_missing(t):
    return t.replace('reg_dual(18, Sgx(0xeac000),', 'reg(18, Sgx(0xeac000),', 1)


def dual_die_stride(t):
    d = json.loads(t)
    physical = d['builds'][0]['classes']['G13X']['chips']['t6002']['physical']
    bases = next(b for slot, b, _ in physical if slot == 1)
    bases[1] = hex(int(bases[1], 0) + 0x4000)
    return json.dumps(d, indent=2)


MUTATIONS = {'hand-size': (T8103, hand_size), 'hand-drop': (T8103, hand_drop),
             'hand-relative': (T602X, hand_relative), 'hand-extra': (T602X, hand_extra),
             'hand-expression': (T8103, hand_expression), 'fact-offset': (FACTS, fact_offset),
             'phys-temperature': (T602X, phys_temperature),
             'phys-base': (T8112, phys_base), 'phys-g13x-temperature': (T600X, phys_g13x_temperature),
             'g13x-mcc-count': (T600X, g13x_mcc_count),
             'phys-size': (T8103, phys_size), 'phys-extra': (T8112, phys_extra),
             'host-move': (T602X, host_move), 'fact-window': (FACTS, fact_window),
             'phys-drop': (T602X, phys_drop), 'phys-relative': (T8112, phys_relative),
             'host-unmap': (T602X, host_unmap), 'sgx-unmap': (T8103, sgx_unmap),
             'mcc-count': (T602X, mcc_count), 'mcc-mask': (T602X, mcc_mask),
             'mcc-unbound': (T602X, mcc_unbound), 'mcc-window': (FACTS, mcc_window),
             'mcc-duplicate': (FACTS, mcc_duplicate), 'host-extra-window': (FACTS, host_extra_window),
             'g13g-select': (T8103, select_other), 'g14g-select': (T8112, select_other),
             'aic-drop': (T8103, aic_drop), 'aic-move': (T8112, aic_move), 'aic-size': (T8103, aic_size),
             'aic-install': (T8112, aic_install), 'aic-unmap': (T602X, aic_unmap), 'aic-extra': (FACTS, aic_extra),
             'dual-die-missing': (T602X, dual_die_missing), 'dual-die-stride': (FACTS, dual_die_stride)}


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
    assert bound == len(chk.BINDINGS) >= 8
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
