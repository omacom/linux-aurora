#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The sleep power-state lists must equal the restore image's ADT.

Control: the ADT reader turns a synthetic pmgr1 ps-regs mask and a synthetic
pmgr2 devices table into the expected lists (no_ps entries, id-0 entries and
CPU core domains left out), and every binding of
tools/aurora-fwabi/sleep-adt-check.py equals sleep-adt.json. Mutations run
the check on a copy with one change and must fail: a word dropped from a
header list, a header word repeated, a word dropped from a board's ADT list,
and a bound board whose ADT names another PMGR; for the named words, a
define whose value differs from the ADT (named-define), a board whose ADT
word of that name moved (named-adt-word) and a named board missing from the
data (named-board); on T6030, the GPU block's AFR word moved (m3-gpu-word)
and the AFR define moved out of the T6030_PS_GPU_ prefix into the reg-0 one
(m3-gpu-prefix); a profile that reads its lists from the ADT given a table
back (adt-table) or without its .ps_adt (adt-flag), and a board of such a
profile whose ADT list is empty (adt-empty). The control also regenerates
into a copy: a payload of an unbound SoC is skipped, and a payload of a board
already in the data that no longer parses fails without writing; a payload
of an unbound SoC or without a target-type is reported as SKIP.

Usage: tools/aurora-fwabi/sleep-adt-check-tests.py [--mutation NAME]
"""
import argparse
import contextlib
import importlib.util
import io
import json
import re
import shutil
import struct
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/sleep-adt-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)


def prop(name, value):
    return name.encode().ljust(32, b'\0') + struct.pack('<I', len(value)) + value + b'\0' * (-len(value) % 4)


def node(props, kids=()):
    return struct.pack('<II', len(props), len(kids)) + b''.join(prop(k, v) for k, v in props) + b''.join(kids)


def adt(pmgr):
    return node([('name', b'device-tree\0'), ('target-type', b'J999\0')],
                [node([('name', b'arm-io\0')], [pmgr])])


def synthetic():
    regs = struct.pack('<3I', 0, 0x0, 0b1011) + struct.pack('<3I', 1, 0x100, 1 << 31) + struct.pack('<3I', 0, 0x4000, 1)
    lists = chk.ps_lists(adt(node([('name', b'pmgr\0'), ('compatible', b'pmgr1,t9999\0'), ('ps-regs', regs)])))
    assert lists == ('pmgr1,t9999', {0: [0x0, 0x8, 0x18, 0x4000], 1: [0x1f8]}), lists

    def dev(flags, word, ident, name):
        return struct.pack('<8I', flags, 0, 0, 0, word, 0, ident << 16, 0) + name.encode().ljust(16, b'\0')
    devices = b''.join([dev(0, 0x0, 1, 'ECPU_0'), dev(0, 0x160, 2, 'PCPU_3'), dev(0x10, 0x200, 3, 'GFX'),
                        dev(0, 0x460, 4, 'AUX0'), dev(8, 0x480, 5, 'MSG'), dev(0, 0x1000000, 6, 'DEBUG'),
                        dev(0, 0x1010100, 7, 'USB_AON'), dev(0, 0x0, 0, 'NOID'), dev(0x10, 0, 8, 'X-V')])
    pmgr2 = node([('name', b'pmgr-child\0'), ('compatible', b'pmgr2,t9999\0'), ('devices', devices)])
    lists = chk.ps_lists(adt(pmgr2))
    assert lists == ('pmgr2,t9999', {0: [0x460, 0x480], 1: [0x0, 0x10100]}), lists
    assert chk.board_name(adt(pmgr2)) == 'j999'
    def dev1(word, triple, name):
        return b'\0' * 10 + bytes([word, triple]) + b'\0' * 20 + name.encode().ljust(16, b'\0')
    regs = struct.pack('<3I', 0, 0x100, 0xff) + struct.pack('<3I', 44, 0x0, 1)
    pmgr = node([('name', b'pmgr\0'), ('compatible', b'pmgr1,t9999\0'), ('ps-regs', regs),
                 ('devices', dev1(3, 0, 'DISP0_BE') + dev1(0, 1, 'GFX') + dev1(1, 7, 'BAD') + dev1(2, 0, 'X'))])
    assert chk.ps_names(adt(pmgr), {'DISP0_BE', 'GFX', 'BAD'}) == {'DISP0_BE': [[0, 0x118]], 'GFX': [[44, 0]]}


def regenerate():
    """--from-adt reports what it leaves out and never lets a known board go stale."""
    tmp = Path(tempfile.mkdtemp(prefix='sleep-adt-gen-'))
    (tmp / chk.DATA).parent.mkdir(parents=True)
    shutil.copy(ROOT / chk.DATA, tmp / chk.DATA)
    for rel in {Path(chk.SOC) / h for h, *_ in chk.NAMED}:
        (tmp / rel).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(ROOT / rel, tmp / rel)
    before = (tmp / chk.DATA).read_text()

    def payload(target, pmgr):
        b = adt(pmgr).replace(b'J999\0', target.encode() + b'\0')
        f = tmp / f'{target}.bin'
        f.write_bytes(b)
        return str(f)
    other = payload('J998', node([('name', b'pmgr\0'), ('compatible', b'pmgr1,t9999\0'),
                                  ('ps-regs', struct.pack('<3I', 0, 0, 1))]))
    broken = payload('J804', node([('name', b'pmgr-child\0'), ('compatible', b'pmgr2,t8152\0'),
                                   ('devices', b'\0' * 47)]))
    nameless = tmp / 'nameless.bin'
    nameless.write_bytes(node([('name', b'device-tree\0')], [node([('name', b'arm-io\0')], [
        node([('name', b'pmgr\0'), ('compatible', b'pmgr1,t6030\0'), ('ps-regs', struct.pack('<3I', 0, 0, 1))])])]))
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        assert chk.from_adt([other, str(nameless)], 'TEST', tmp) == 0
    assert f'SKIP {other}: pmgr1,t9999 has no binding' in out.getvalue(), out.getvalue()
    assert f'SKIP {nameless}: no target-type' in out.getvalue(), out.getvalue()
    assert (tmp / chk.DATA).read_text() == before, 'an unbound SoC or a nameless board was written'
    assert chk.from_adt([broken], 'TEST', tmp) == 1, 'a known board that no longer parses was skipped'
    assert (tmp / chk.DATA).read_text() == before, 'the data was written despite a stale board'


def drop_word(t):
    return re.sub(r'(t6030_ps_all\[\] = \{\s*0x0, )0x8, ', r'\1', t, count=1)


def repeat_word(t):
    return re.sub(r'(t8152_ps_aon_all\[\] = \{\s*)0x0, ', r'\g<1>0x0, 0x0, ', t, count=1)


def adt_word(t):
    d = json.loads(t)
    d['boards']['j514s']['ps']['1'].remove('0xa0')
    return json.dumps(d)


def other_pmgr(t):
    d = json.loads(t)
    d['boards']['j804']['pmgr'] = 'pmgr1,t8152'
    return json.dumps(d)


def named_define(t):
    return re.sub(r'(#define T6020_PS_DISPEXT1_BE\s+)0x328', r'\g<1>0x330', t, count=1)


def named_east_word(t):
    # A word of a longer prefix (T6000_PS_EAST_: reg 2) is bound by that prefix, not T6000_PS_.
    return re.sub(r'(#define T6000_PS_EAST_SIO\s+)0x180', r'\g<1>0x188', t, count=1)


def named_gpu_reg(t):
    # A word on another reg (T6030_PS_GPU_AFR: AFR on reg 44, the T6030_PS_GPU_ prefix) is checked there.
    return re.sub(r'(#define T6030_PS_GPU_AFR\s+)0x100', r'\g<1>0x108', t, count=1)


def named_adt_word(t):
    d = json.loads(t)
    d['boards']['j475d']['names']['DISP0_BRC'] = [[2, '0x2d8']]
    return json.dumps(d)


def named_board(t):
    d = json.loads(t)
    del d['boards']['j180d']
    return json.dumps(d)


def m3_gpu_word(t):
    return re.sub(r'(#define T6030_PS_GPU_AFR\s+)0x100', r'\g<1>0x110', t, count=1)


def m3_gpu_prefix(t):
    return re.sub(r'\bT6030_PS_GPU_AFR\b(?!_)', 'T6030_PS_AFR', t)


def adt_table(t):
    return re.sub(r'(\t\.ps_adt = true,\n)', r'\1\t.ps_aon_all = SLEEP_WORDS(t8122_ps_all),\n', t, count=1)


def adt_flag(t):
    return re.sub(r'\t\.ps_adt = true,\n', '', t, count=1)


def adt_empty(t):
    d = json.loads(t)
    d['boards']['j433']['ps']['1'] = []
    return json.dumps(d)


MUTATIONS = {'m3-gpu-word': (Path(chk.SOC) / 'sleep-t6030.h', m3_gpu_word),
             'm3-gpu-prefix': (Path(chk.SOC) / 'sleep-t6030.h', m3_gpu_prefix),
             'named-define': (Path(chk.SOC) / 'sleep-t6020.h', named_define),
             'named-adt-word': (Path(chk.DATA), named_adt_word), 'named-board': (Path(chk.DATA), named_board),
             'drop-word': (Path(chk.SOC) / 'sleep-t6030.h', drop_word),
             'repeat-word': (Path(chk.SOC) / 'sleep-t8152.h', repeat_word),
             'adt-word': (Path(chk.DATA), adt_word), 'other-pmgr': (Path(chk.DATA), other_pmgr),
             'named-east-word': (Path(chk.SOC) / 'sleep-t6000.h', named_east_word),
             'named-gpu-reg': (Path(chk.SOC) / 'sleep-t6030.h', named_gpu_reg),
             'adt-table': (Path(chk.SOC) / 'sleep-t8122.h', adt_table),
             'adt-flag': (Path(chk.SOC) / 'sleep.c', adt_flag),
             'adt-empty': (Path(chk.DATA), adt_empty)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    a = ap.parse_args()
    synthetic()
    regenerate()
    root = ROOT
    if a.mutation:
        root = Path(tempfile.mkdtemp(prefix='sleep-adt-check-'))
        for rel in ({Path(chk.SOC) / h for h, *_ in chk.BINDINGS + chk.NAMED} |
                    {Path(chk.SOC) / h for h, *_ in chk.ADT_PROFILES} | {Path(chk.DATA)}):
            (root / rel).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(ROOT / rel, root / rel)
        rel, fn = MUTATIONS[a.mutation]
        before = (root / rel).read_text()
        after = fn(before)
        assert after != before, f'mutation {a.mutation} did not apply'
        (root / rel).write_text(after)
    errors, _, _ = chk.check(root)
    print('\n'.join(errors))
    assert not errors, 'a power-state list differs from the ADT'
    assert len(chk.BINDINGS) >= 4 and len(chk.ADT_PROFILES) >= 2
    _, bound = chk.named(root)
    assert len(bound) >= 107, f'named words bound: {len(bound)}'
    t6030 = {d for h, d in bound if h == 'sleep-t6030.h'}
    assert len(t6030) >= 33 and 'T6030_PS_GPU_AFR' in t6030, f'T6030 named words bound: {len(t6030)}'
    print(f'PASS: {len(chk.BINDINGS)} power-state lists and {len(bound)} named power-state words equal the ADT '
          f'of their boards, {len(chk.ADT_PROFILES)} profiles read theirs from the ADT')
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
