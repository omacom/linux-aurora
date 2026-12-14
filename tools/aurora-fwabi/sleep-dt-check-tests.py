#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The sleep power-state lists must equal the device tree.

Control: every binding of tools/aurora-fwabi/sleep-dt-check.py finds its list
and its PMGR instance and they are equal. Mutations run the check on a copy
of the files with one change and must fail: a word dropped from a list, a
power-controller added to the dtsi, a list word repeated, and two words
joined into one expression (the list must hold integer literals only), a
power-controller with a child node, and a node whose reg was renamed (every
power-controller must give a plain top-level reg). For the named power-state
words: a define whose value differs from its node (named-value), a define
moved to another PMGR instance's prefix (named-instance) and a define of a
complete binding with no node (named-missing). On M3 (T8122): a define whose
value differs from its node (m3-named-value) and a register value define that
is no longer listed as a value, so it is taken as a word with no node
(m3-value-word). M2 mutations change a controller value, an error window
or a bank, or substitute an expression for an integer literal. Clock tests
change the NCO resource, device match, register layout or channel count.

Usage: tools/aurora-fwabi/sleep-dt-check-tests.py [--mutation NAME]
"""
import argparse
import importlib.util
import re
import shutil
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/sleep-dt-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)

H = Path(chk.SOC) / 'sleep-t8112.h'
D = Path(chk.DTS) / 't8112-pmgr.dtsi'
H3 = Path(chk.SOC) / 'sleep-t8122.h'
PRO = Path(chk.SOC) / 'sleep-t6020.h'
M2, _, MAX = (Path(chk.DTS) / f for f in chk.M2_PERIPHERALS)
NCO = Path(chk.DTS) / chk.NCO_DTS
CLOCK = Path(chk.NCO_DRIVER)


def drop_word(t):
    return re.sub(r'(t8112_ps_all\[\] = \{\s*)0x100, ', r'\1', t, count=1)


def repeat_word(t):
    return re.sub(r'(t8112_ps_aon_all\[\] = \{\s*)0x58, ', r'\g<1>0x58, 0x58, ', t, count=1)


def expression(t):
    return re.sub(r'(t8112_ps_all\[\] = \{\s*0x100), ', r'\1 + ', t, count=1)


def add_node(t):
    return t.replace('&pmgr {', '&pmgr {\n\tps_fwabi_test: power-controller@4ff8 {\n\t\treg = <0x4ff8 4>;\n\t};', 1)


def child_node(t):
    return t.replace('&pmgr {', '&pmgr {\n\tps_fwabi_test: power-controller@4ff8 {\n\t\treg = <0x4ff8 4>;\n'
                     '\t\tsub {\n\t\t\tx;\n\t\t};\n\t};', 1)


def renamed_reg(t):
    return re.sub(r'(power-controller@100 \{[^{}]*?)\breg = ', r'\1vendor,saved-reg = ', t, count=1)


def named_value(t):
    return re.sub(r'(#define T8112_PS_GFX\s+)0x430', r'\g<1>0x438', t, count=1)


def named_instance(t):
    return re.sub(r'#define T8112_PS_SBR\b', '#define T8112_AON_SBR', t, count=1)


def named_missing(t):
    return re.sub(r'#define T8112_PS_GFX\b', '#define T8112_PS_GFX_FWABI', t, count=1)


def m3_named_value(t):
    return re.sub(r'(#define T8122_PS_GFX\s+)0x1e0', r'\g<1>0x1e8', t, count=1)


def m3_value_word(t):
    return re.sub(r'\bT8122_PS_AUTO_IDLE\b', 'T8122_PS_AUTO_IDLE_FWABI', t)


def change_define(name, value):
    return lambda t: re.sub(rf'(#define {name}[ \t]+)\S+', rf'\g<1>{value}', t, count=1)


def move_plane(t):
    return t.replace('<0x2 0x9c000 0x0 0xc000>', '<0x2 0x98000 0x0 0xc000>', 1)


def drop_bank(t):
    return t.replace('<0x2 0x7000000 0x0 0x1000000>', '<0x2 0x8000000 0x0 0x1000000>', 1)


MUTATIONS = {'m2-base': (H, change_define('T8112_MCC_PLANES_BASE', '0x200040000ULL')),
             'm2-stride': (H, change_define('T8112_MCC_PLANE_STRIDE', '0x40000 + 1')),
             'm2-count': (H, change_define('T8112_MCC_NPLANES', '3')),
             'm2-pro': (PRO, change_define('T6020_AMCC_PLANES', '3')),
             'm2-max': (PRO, change_define('T6021_AMCC_PLANES', '4')),
             'm2-spacing': (PRO, change_define('T6021_MCC_STRIDE', '0x800000ULL')),
             'm2-controller': (PRO, change_define('T6021_MCC3', '0x202000000ULL')),
             'm2-extra': (PRO, change_define('T6021_MCC_EXTRA', '3')),
             'm2-plane': (M2, move_plane), 'm2-bank': (MAX, drop_bank),
             'nco-count': (PRO, change_define('T6020_NCO_CHANS', '4')),
             'nco-bit': (PRO, change_define('T6020_NCO_CTRL_EN', 'BIT(30)')),
             'nco-step': (PRO, change_define('T6020_NCO_STRIDE', '0x4000 + 4')),
             'nco-enable': (CLOCK, change_define('CTRL_ENABLE', 'BIT(31) | BIT(0)')),
             'nco-reg': (CLOCK, change_define('REG_INC2', '16')),
             'nco-short': (NCO, lambda t: t.replace('0x8e03c000 0x0 0x14000', '0x8e03c000 0x0 0x10013')),
             'nco-node': (NCO, lambda t: t.replace('"apple,t6020-nco"', '"apple,other-nco"')),
             'nco-driver': (NCO, lambda t: t.replace('"apple,t8103-nco"', '"apple,other-nco"')),
             'm3-named-value': (H3, m3_named_value), 'm3-value-word': (H3, m3_value_word),
             'named-value': (H, named_value), 'named-instance': (H, named_instance),
             'named-missing': (H, named_missing), 'drop-word': (H, drop_word), 'repeat-word': (H, repeat_word), 'expression': (H, expression),
             'add-node': (D, add_node), 'child-node': (D, child_node), 'renamed-reg': (D, renamed_reg)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    a = ap.parse_args()
    root = ROOT
    if a.mutation:
        root = Path(tempfile.mkdtemp(prefix='sleep-dt-check-'))
        rels = {Path(chk.SOC) / h for h, *_ in chk.BINDINGS + chk.NAMED}
        rels |= {Path(chk.DTS) / b[2] for b in chk.BINDINGS + chk.NAMED}
        rels |= {Path(chk.DTS) / f for f in chk.M2_PERIPHERALS}
        rels |= {NCO, CLOCK}
        for rel in rels:
            (root / rel).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(ROOT / rel, root / rel)
        rel, fn = MUTATIONS[a.mutation]
        before = (root / rel).read_text()
        after = fn(before)
        if after == before:
            raise RuntimeError(f'mutation {a.mutation} did not apply')
        (root / rel).write_text(after)
    errors = chk.check(root)
    print('\n'.join(errors))
    assert not errors, 'a sleep profile differs from the device tree'
    assert len(chk.check_m2_geometry(root)[1]) == 8
    assert chk.nco_channels(0x10014, 20, 0x4000) == 5
    assert chk.nco_channels(0x10013, 20, 0x4000) == 4
    assert len(chk.BINDINGS) >= 3
    _, bound, _ = chk.named(root)
    t8112 = {n for h, n in bound if h == 'sleep-t8112.h'}
    assert len(t8112) >= 32 and len(bound) >= 78, f'named words bound: {len(t8112)} T8112, {len(bound)} total'
    t8122 = {n for h, n in bound if h == 'sleep-t8122.h'}
    t6030 = {n for h, n in bound if h == 'sleep-t6030.h'}
    assert len(t8122) >= 21 and len(t6030) >= 31, f'M3 named words bound: {len(t8122)} T8122, {len(t6030)} T6030'
    print(f'PASS: {len(chk.BINDINGS)} power-state lists equal their PMGR instance in the device tree, '
          f'{len(bound)} named power-state words equal their node')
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
