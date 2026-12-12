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
(m3-value-word).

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


MUTATIONS = {'m3-named-value': (H3, m3_named_value), 'm3-value-word': (H3, m3_value_word),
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
        for rel in rels:
            (root / rel).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(ROOT / rel, root / rel)
        rel, fn = MUTATIONS[a.mutation]
        before = (root / rel).read_text()
        after = fn(before)
        assert after != before, f'mutation {a.mutation} did not apply'
        (root / rel).write_text(after)
    errors = chk.check(root)
    print('\n'.join(errors))
    assert not errors, 'a power-state list differs from the device tree'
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
