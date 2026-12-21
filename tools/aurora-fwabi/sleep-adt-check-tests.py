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
back (adt-table) or without its .ps_adt (adt-flag), and a profile with an
empty ADT list (adt-empty), missing board (adt-missing), wrong PMGR
(adt-pmgr), repeated word (adt-repeat) or new DTB without data (adt-new).
For the M5 and A18 Pro lists
(ADT_WORDS): a word dropped (words-drop), repeated (words-repeat) or moved off
the ADT's words (words-extra), a T6050 word dropped (t6050-drop), moved to
another block (t6050-block) or a no_ps word dropped (t6050-no-ps), a listed
word the ADT gives to a CPU core domain (t6050-core), an element
of another macro (t6050-macro), an ADT word added (words-adt), a known extra
word the ADT now has (words-known) and a board missing (words-board). The control also regenerates
into a copy: a payload of an unbound SoC is skipped, and a payload of a board
already in the data that no longer parses fails without writing; a payload
of an unbound SoC or without a target-type is reported as SKIP.
T6040 mutations drop a required define, move a SIO endpoint or change
the block of the FAB2_SOC word on one board.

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


def adt(pmgr, target='J999', extra=()):
    return node([('name', b'device-tree\0'), ('target-type', target.encode() + b'\0')],
                [node([('name', b'arm-io\0')], [pmgr]), *extra])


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

    def payload(target, pmgr, extra=()):
        b = adt(pmgr, target, extra)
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

    def grouped(compat, devices, wake=None):
        entries = b''.join(struct.pack('<8I', 0, 0, 0, 0, block << 24 | off, 0, 1 << 16, 0)
                           + name.encode().ljust(16, b'\0') for name, (block, off) in devices.items())
        props = [('name', b'pmgr\0'), ('compatible', compat), ('ps-groups', b'\0' * 12),
                 ('devices', entries)]
        if wake is not None:
            props.append(('ap-wake-sources', wake))
        return node(props)

    # A changed layout or missing name must leave the old file intact.
    partial = {'I2C0': (1, 0x10)}
    for target, compat in [('J514S', b'pmgr1,t6030\0'), ('J614S', b'pmgr1,t6041\0')]:
        assert chk.from_adt([payload(target, grouped(compat, partial))], 'TEST', tmp) == 1
        assert (tmp / chk.DATA).read_text() == before
    # A Max board shares the PMGR compatible but has a different sleep driver.
    words = {name: (bind[3], value) for h, _, name, value, bind in chk.named_defines(tmp)
             if h == 'sleep-t6040.h'}

    def source(i):
        return struct.pack('<I32s', i, b'Source')

    for bad in (None, b'', source(31)[:-1], source(31) * 2, source(270)):
        pmgr = grouped(b'pmgr1,t6041\0', words, bad)
        assert chk.from_adt([payload('J614S', pmgr)], 'TEST', tmp) == 1
        assert (tmp / chk.DATA).read_text() == before, 'invalid wake IDs replaced known data'
    def cpu(cluster, core, index, mask):
        return node([('name', f'cpu{index}\0'.encode()), ('cluster-id', struct.pack('<I', cluster)),
                     ('cluster-core-id', struct.pack('<I', core)), ('cpu-id', struct.pack('<I', index)),
                     ('reg', struct.pack('<I', cluster << 8 | core)),
                     ('function-enable_core', struct.pack('<III', 0, 0, mask))])

    def pro(children, ports):
        cpus = node([('name', b'cpus\0')], children)
        wake = source(269) + source(32) + source(31)
        pmgr = grouped(b'pmgr1,t6041\0', {**words, **ports}, wake)
        return payload('J614S', pmgr, [cpus])

    # Deliberately shuffled. Neither the child order nor equal cluster sizes are guaranteed.
    cores = [cpu(1, 0, 2, 4), cpu(0, 1, 1, 2), cpu(0, 0, 0, 1)]
    port = {'ATC0_COMMON': (0, 8), 'ATC0_CIO': (0, 16), 'ATC0_PCIE': (0, 24),
            'ATC0_CIO_PCIE': (0, 32), 'ATC0_CIO_USB': (0, 40), 'ATC0_USB': (3, 8)}
    for kids, ports in [(cores[1:2], port), (cores + [cpu(1, 1, 3, 4)], port),
                        (cores, {k: v for k, v in port.items() if k != 'ATC0_CIO_USB'}),
                        (cores, {}), (cores, {**port, 'ATC0_PCIE': (3, 24)}),
                        (cores, {**port, 'ATC0_PCIE': (0, 8)})]:
        assert chk.from_adt([pro(kids, ports)], 'TEST', tmp) == 1
        assert (tmp / chk.DATA).read_text() == before, 'invalid topology replaced known data'
    other = payload('J614C', grouped(b'pmgr1,t6041\0', words, source(31)))
    assert chk.from_adt([pro(cores, port), other], 'TEST', tmp) == 0
    got = json.loads((tmp / chk.DATA).read_text())['boards']
    expected = {k: [[b, hex(o)]] for k, (b, o) in words.items()}
    assert got['j614s'] == {'build': 'TEST', 'pmgr': 'pmgr1,t6041', 'names': expected,
                             'wake_ids': [31, 32, 269], 'cpu_slots': [2, 1], 'atc_words': [[40, 32, 16, 24, 8]]}
    mask = chk.t6040_wake_mask(got['j614s']['wake_ids'])
    # The test clears the last bit of word 0, the first of word 1 and the last valid bit.
    assert mask == [0x7fffffff, 0xfffffffe] + [0xffffffff] * 6 + [0x1fff]
    assert 'j614c' not in got


def split():
    """A pmgr1 with pmgr2-form devices: OS-managed, no_ps and core words apart."""
    def dev(flags, word, name):
        return struct.pack('<8I', flags, 0, 0, 0, word, 0, 1 << 16, 0) + name.encode().ljust(16, b'\0')
    devices = b''.join([dev(0x160000, 0x0, 'MCPU0_0'), dev(0x10, 0x0, 'X-V'), dev(0, 0x100, 'A'), dev(8, 0x108, 'B'),
                        dev(0x10, 0x110, 'C'), dev(0x10, 0x1000000, 'D'), dev(0, 0x100, 'A2')])
    props = [('name', b'pmgr\0'), ('compatible', b'pmgr1,t9999\0'), ('devices', devices)]
    got = chk.ps_words(adt(node(props + [('ps-groups', b'\0' * 12)])))
    assert got == {'cores': {0: [0]}, 'ps': {0: [0x100, 0x108]}, 'no_ps': {0: [0x110], 1: [0]}}, got
    assert chk.ps_names(adt(node(props + [('ps-groups', b'\0' * 12)])), {'A', 'D'}) == {
        'A': [[0, 0x100]], 'D': [[1, 0]]}
    assert chk.ps_words(adt(node(props + [('ps-groups', b''), ('ps-regs', b'')]))) is None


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


def t6040_slots(t):
    d = json.loads(t)
    d['boards']['j616s']['cpu_slots'][0] += 1
    return json.dumps(d)


def t6040_atc(t):
    d = json.loads(t)
    d['boards']['j614s']['atc_words'][3][0] += 8
    return json.dumps(d)


def t6040_wake_id(t):
    d = json.loads(t)
    d['boards']['j773s']['wake_ids'].pop()
    return json.dumps(d)


def t6040_wake_mask(t):
    return re.sub(r'(t6040_wake_mask\[AOP_WAKE_WORDS\] = \{\s*)0x\w+', r'\g<1>0', t, count=1)


def t6040_wake_width(t):
    return re.sub(r'(#define AOP_WAKE_WORDS\s+)9\b', r'\g<1>10', t, count=1)


def t6040_drop(t):
    return re.sub(r'^#define PS_ANS\b.*$', '', t, flags=re.M)


def t6040_sio(t):
    return re.sub(r'(#define PS_SIO_FIRST\s+)0x150', r'\g<1>0x158', t, count=1)


def t6040_block(t):
    d = json.loads(t)
    d['boards']['j773s']['names']['FAB2_SOC'][0][0] = 1
    return json.dumps(d)


def adt_table(t):
    return re.sub(r'(\t\.ps_adt = true,\n)', r'\1\t.ps_aon_all = SLEEP_WORDS(t8122_ps_all),\n', t, count=1)


def adt_flag(t):
    return re.sub(r'\t\.ps_adt = true,\n', '', t, count=1)


def adt_empty(t):
    d = json.loads(t)
    d['boards']['j433']['ps']['1'] = []
    return json.dumps(d)


def adt_missing(t):
    d = json.loads(t)
    del d['boards']['j623']
    return json.dumps(d)


def adt_pmgr(t):
    d = json.loads(t)
    d['boards']['j434']['pmgr'] = 'pmgr1,t8132'
    return json.dumps(d)


def adt_repeat(t):
    d = json.loads(t)
    words = d['boards']['j624']['ps']['0']
    words.append(f'0x{int(words[0], 16):08x}')
    return json.dumps(d)


def words_drop(t):
    return re.sub(r'(t8142_ps_all\[\] = \{[^}]*?)0x110, ', r'\1', t, count=1)


def words_repeat(t):
    return re.sub(r'(t8140_ps_aon_all\[\] = \{\s*)0x0, ', r'\g<1>0x0, 0x0, ', t, count=1)


def words_extra(t):
    return re.sub(r'(t8140_ps_aon_all\[\] = \{\s*)0x0, ', r'\g<1>0x0, 0x50, ', t, count=1)


def t6050_drop(t):
    return re.sub(r'\tT6050_W\(T6050_PS1, 0x00110\),[^\n]*\n', '', t, count=1)


def t6050_block(t):
    return re.sub(r'T6050_W\(T6050_PS_GPX, 0x00100\)', 'T6050_W(T6050_PS_GPX, 0x00180)', t, count=1)


def t6050_no_ps(t):
    return t.replace('\t{ SLEEP_REGION_WORD(T6050_PS0, 0x3b8), "DISPEXT3_GPL" },\n', '', 1)


def t6050_macro(t):
    return t.replace('T6050_W(T6050_PS_MEDIA, 0x00418)', 'T6050_X(T6050_PS_MEDIA, 0x00418)', 1)


def words_adt(t):
    d = json.loads(t)
    d['boards']['j813']['ps']['0'].append('0x7f8')
    return json.dumps(d)


def t6050_core(t):
    d = json.loads(t)
    b = d['boards']['j716s']
    b['cores'].setdefault('1', []).append(b['ps']['1'].pop(0))
    return json.dumps(d)


def words_known(t):
    d = json.loads(t)
    d['boards']['j700']['ps']['0'].append('0xc008')
    return json.dumps(d)


def words_board(t):
    d = json.loads(t)
    del d['boards']['j716c']
    return json.dumps(d)


def t6020_control():
    # An extra name at one location is an alias. Only the first page
    # and the four banks the profile saves contribute words.
    regs = b''.join(struct.pack('<3I', i, base, 0) for i, base in
                    [(0, 0x100), (1, 0), (2, 0x100), (44, 0), (2, 0x4000), (3, 0x100), (0, 0)])

    def dev(triple, word, name):
        return bytes(10) + bytes([word, triple]) + bytes(20) + name.encode().ljust(16, b'\0')

    def payload(devices):
        return adt(node([('name', b'pmgr\0'), ('ps-regs', regs), ('devices', devices)]))

    data = (dev(0, 1, 'AIC') + dev(0, 1, 'ALIAS') + dev(1, 1, 'AON') + dev(2, 1, 'EAST') +
            dev(3, 0, 'GPX') + dev(4, 0, 'ISP') + dev(5, 0, 'SOUTH') + dev(6, 0, 'ECPU0_0') +
            dev(0, 8, 'PMS_FPWM0') + dev(1, 0, 'VIRTUAL'))
    assert chk.t6020_locations(payload(data)) == {'0': ['0x108'], '1': ['0x8'], '2': ['0x108'], '44': ['0x0']}
    for bad in (data[:-1], data + dev(7, 0, 'INVALID'), dev(0, 1, 'ONLY')):
        try:
            chk.t6020_locations(payload(bad))
        except ValueError:
            continue
        raise AssertionError('accepted incomplete T602x devices')
    source = (ROOT / chk.SOC / chk.T6020_TABLES).read_text()
    rows = chk.t6020_table(source)
    assert sum(map(len, rows.values())) == 213
    assert rows == chk.t6020_table(source.replace('false', 'true'))


def t6020_row(replacement):
    return lambda t: t.replace('{ T6020_PS, false, 0x100 },', replacement, 1)


def t6020_adt(t):
    d = json.loads(t)
    d['boards']['j475c']['sleep_words']['44'].pop()
    return json.dumps(d)


def t6020_missing(t):
    d = json.loads(t)
    del d['boards']['j414s']['sleep_words']
    return json.dumps(d)


TABLE = Path(chk.SOC) / chk.T6020_TABLES
MUTATIONS = {'t6020-omit': (TABLE, t6020_row('')),
             't6020-duplicate': (TABLE, t6020_row('{ T6020_PS, false, 0x108 },')),
             't6020-offset': (TABLE, t6020_row('{ T6020_PS, false, 0x140 },')),
             't6020-block': (TABLE, t6020_row('{ T6020_PS_EAST, false, 0x100 },')),
             't6020-expression': (TABLE, t6020_row('{ T6020_PS, false, 0x100 + 8 },')),
             't6020-adt': (Path(chk.DATA), t6020_adt), 't6020-missing': (Path(chk.DATA), t6020_missing),
             'words-drop': (Path(chk.SOC) / 'sleep.c', words_drop),
             'words-repeat': (Path(chk.SOC) / 'sleep.c', words_repeat),
             'words-extra': (Path(chk.SOC) / 'sleep.c', words_extra),
             't6050-drop': (Path(chk.SOC) / 'sleep-t6050-common-power.inc', t6050_drop),
             't6050-block': (Path(chk.SOC) / 'sleep-t6050-common-power.inc', t6050_block),
             't6050-no-ps': (Path(chk.SOC) / 'sleep-t6050.h', t6050_no_ps),
             't6050-macro': (Path(chk.SOC) / 'sleep-t6050-tables.h', t6050_macro),
             'words-adt': (Path(chk.DATA), words_adt), 'words-known': (Path(chk.DATA), words_known),
             'words-board': (Path(chk.DATA), words_board), 't6050-core': (Path(chk.DATA), t6050_core),
             'm3-gpu-word': (Path(chk.SOC) / 'sleep-t6030.h', m3_gpu_word),
             'm3-gpu-prefix': (Path(chk.SOC) / 'sleep-t6030.h', m3_gpu_prefix),
             't6040-slots': (Path(chk.DATA), t6040_slots), 't6040-atc': (Path(chk.DATA), t6040_atc),
             't6040-first': (Path(chk.SOC) / 'sleep-t6040.h', lambda t: t.replace(
                 't6040_cpu_start_first_bit[] = { 0, 4, 10 }', 't6040_cpu_start_first_bit[] = { 0, 4, 8 }')),
             't6040-common': (Path(chk.SOC) / 'sleep-t6040.h', lambda t: t.replace(
                 't6040_atc_common[4] = { 0x390', 't6040_atc_common[4] = { 0x398')),
             't6040-row': (Path(chk.SOC) / 'sleep-t6040.h', lambda t: t.replace(
                 't6040_atc_words[4][5]', 't6040_atc_words[4][6]')),
             't6040-wake-id': (Path(chk.DATA), t6040_wake_id),
             't6040-wake-mask': (Path(chk.SOC) / 'sleep-t6040.h', t6040_wake_mask),
             't6040-wake-width': (Path(chk.SOC) / 'sleep-t6040.h', t6040_wake_width),
             't6040-drop': (Path(chk.SOC) / 'sleep-t6040.h', t6040_drop),
             't6040-sio': (Path(chk.SOC) / 'sleep-t6040.h', t6040_sio),
             't6040-block': (Path(chk.DATA), t6040_block),
             'named-define': (Path(chk.SOC) / 'sleep-t6020.h', named_define),
             'named-adt-word': (Path(chk.DATA), named_adt_word), 'named-board': (Path(chk.DATA), named_board),
             'drop-word': (Path(chk.SOC) / 'sleep-t6030.h', drop_word),
             'repeat-word': (Path(chk.SOC) / 'sleep-t8152.h', repeat_word),
             'adt-word': (Path(chk.DATA), adt_word), 'other-pmgr': (Path(chk.DATA), other_pmgr),
             'named-east-word': (Path(chk.SOC) / 'sleep-t6000.h', named_east_word),
             'named-gpu-reg': (Path(chk.SOC) / 'sleep-t6030.h', named_gpu_reg),
             'adt-table': (Path(chk.SOC) / 'sleep-t8122.h', adt_table),
             'adt-flag': (Path(chk.SOC) / 'sleep.c', adt_flag),
             'adt-new': (chk.DTBS, lambda t: t + 'dtb-$(CONFIG_ARCH_APPLE) += t8132-j999.dtb\n'),
             'adt-missing': (Path(chk.DATA), adt_missing),
             'adt-pmgr': (Path(chk.DATA), adt_pmgr),
             'adt-repeat': (Path(chk.DATA), adt_repeat),
             'adt-empty': (Path(chk.DATA), adt_empty)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    a = ap.parse_args()
    if not a.mutation:
        t6020_control()
    synthetic()
    split()
    regenerate()
    root = ROOT
    if a.mutation:
        root = Path(tempfile.mkdtemp(prefix='sleep-adt-check-'))
        for rel in ({Path(chk.SOC) / h for h, *_ in chk.BINDINGS + chk.NAMED} |
                    {Path(chk.SOC) / h for h, *_ in chk.ADT_PROFILES + chk.ADT_WORDS} |
                    {Path(chk.SOC) / h for h in ('sleep-t6050.h', 'sleep-t6050-common-power.inc', chk.T6020_TABLES)} |
                    {Path(chk.DATA), chk.DTBS}):
            (root / rel).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(ROOT / rel, root / rel)
        rel, fn = MUTATIONS[a.mutation]
        before = (root / rel).read_text()
        after = fn(before)
        if after == before:
            raise SystemExit(f'mutation {a.mutation} did not apply')
        (root / rel).write_text(after)
    errors, _, _ = chk.check(root)
    print('\n'.join(errors))
    assert not errors, 'a power-state list differs from the ADT'
    assert len(chk.BINDINGS) >= 4 and len(chk.ADT_WORDS) >= 6 and len(chk.ADT_PROFILES) >= 2
    _, bound = chk.named(root)
    assert {'T8152_PS_PMP', 'T8152_PS_AON_ATC0_USB', 'T8152_PS_AON_ATC0_USB_AON'} <= {d for _, d in bound}
    assert len(bound) >= 107, f'named words bound: {len(bound)}'
    t6030 = {d for h, d in bound if h == 'sleep-t6030.h'}
    assert len(t6030) >= 33 and 'T6030_PS_GPU_AFR' in t6030, f'T6030 named words bound: {len(t6030)}'
    t6040 = {d for h, d in bound if h == 'sleep-t6040.h'}
    assert len(t6040) == 13 and {'PS_SIO_FIRST', 'PS_SIO_LAST', 'PS_FAB2_SOC'} <= t6040, t6040
    print(f'PASS: {len(chk.BINDINGS) + len(chk.ADT_WORDS)} power-state lists and {len(bound)} named power-state words equal the ADT '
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
