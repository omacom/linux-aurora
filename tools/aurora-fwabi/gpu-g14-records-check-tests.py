#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The G14G 27.2 compute and render stream records must match what the macOS driver writes.

Control: tools/aurora-fwabi/gpu-g14-records-check.py passes on this tree.
Mutations prove each path is read: a changed StartCompute opcode, a changed
FinishCompute size, a misplaced StartCompute word, a misplaced FinishCompute
literal write, a facts cursor advance that moved, and a dropped facts field
must each fail; on the render side a changed Finalize opcode, a changed
StartFragment size, a changed FinalizeFragment size, a misplaced Start or
Finalize literal write and a dropped Finalize facts field must each fail;
so must a changed Timestamp start flag, stream end word, end word size and
render Timestamp word. G14X: a changed start shift, a moved G14X event slot,
a changed G14X StartCompute advance and a dropped G14X register-list field
must each fail.

Usage: tools/aurora-fwabi/gpu-g14-records-check-tests.py [--mutation NAME]
"""
import argparse
import copy
import importlib.util
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/gpu-g14-records-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)


def sub_const(text, name, value):
    new, n = re.subn(r'(const ' + name + r': (?:usize|u32) = )(?:0x[0-9a-fA-F_]+|\d+);', rf'\g<1>{value};', text)
    assert n == 1, name
    return new


def rec(facts, name, gpu='G14G'):
    return next(b for b in facts['builds'] if b['gpu'] == gpu)['records'][name]


FACT_MUTATIONS = {
    'fact-advance': lambda f: rec(f, 'timestamp').__setitem__('advance', '0x50'),
    'fact-field': lambda f: rec(f, 'start_compute').__setitem__(
        'fields', [x for x in rec(f, 'start_compute')['fields'] if x[0] != '0x158']),
    'render-fact-field': lambda f: rec(f, 'finalize_fragment').__setitem__(
        'fields', [x for x in rec(f, 'finalize_fragment')['fields'] if x[0] != '0x9c']),
    'g14x-advance': lambda f: rec(f, 'start_compute', 'G14X').__setitem__('advance', '0x170'),
    'g14x-registers': lambda f: rec(f, 'start_compute', 'G14X').__setitem__(
        'fields', [x for x in rec(f, 'start_compute', 'G14X')['fields'] if x[0] not in ('0x14', '0x8')]),
}
DRIVER_MUTATIONS = {
    'hand-opcode': lambda t: sub_const(t, 'START_COMPUTE', '13'),
    'hand-size': lambda t: sub_const(t, 'FINISH_COMPUTE_BYTES', '0x88'),
    'hand-field': lambda t: sub_const(t, 'START_SLOT', '0x32'),
    'hand-literal': lambda t: t.replace('put32(stream, finish + 0x5c,', 'put32(stream, finish + 0x5e,', 1),
    'render-start-bytes': lambda t: t.replace('start_bytes: 0x1b4,', 'start_bytes: 0x1b8,', 1),
    'render-size': lambda t: sub_const(t, 'FINALIZE_FRAGMENT_RECORD', '0xc0'),
    'hand-start-flag': lambda t: t.replace('const TIMESTAMP_START: u32 = 1 << 31;', 'const TIMESTAMP_START: u32 = 1 << 30;', 1),
    'hand-stream-end': lambda t: sub_const(t, 'STREAM_END', '0x4000_0003'),
    'hand-word-op': lambda t: sub_const(t, 'WORD_OP_BYTES', '8'),
    'g14x-shift': lambda t: t.replace('    start_shift: 8,', '    start_shift: 4,', 1),
    'g14x-slot': lambda t: sub_const(t, 'START_EVENT_SLOT_G14X', '0x174'),
}
RENDER_MUTATIONS = {
    'render-opcode': lambda t: t.replace('put32(s, fin, 6);', 'put32(s, fin, 9);', 1),
    'render-start-literal': lambda t: t.replace('put32(s, sf(0x60)?,', 'put32(s, sf(0x62)?,', 1),
    'render-literal': lambda t: t.replace('put64(s, fin + 0x8d,', 'put64(s, fin + 0x8e,', 1),
    'render-timestamp': lambda t: t.replace('if start { 0x8000_0003 } else { 3 }', 'if start { 0x8000_0004 } else { 3 }', 1),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(FACT_MUTATIONS | DRIVER_MUTATIONS | RENDER_MUTATIONS))
    a = ap.parse_args()
    facts = json.loads(chk.FACTS.read_text())
    text = chk.SOURCE.read_text()
    render = chk.RENDER_SOURCE.read_text()
    if a.mutation in FACT_MUTATIONS:
        facts = copy.deepcopy(facts)
        FACT_MUTATIONS[a.mutation](facts)
    if a.mutation in DRIVER_MUTATIONS:
        new = DRIVER_MUTATIONS[a.mutation](text)
        assert new != text, f'mutation {a.mutation} did not apply'
        text = new
    if a.mutation in RENDER_MUTATIONS:
        new = RENDER_MUTATIONS[a.mutation](render)
        assert new != render, f'mutation {a.mutation} did not apply'
        render = new
    errors = chk.check(text, facts, render)
    print('\n'.join(errors))
    assert not errors, 'the G14G stream records differ from the builder records'
    lits = chk.literal_writes(chk.fn_body(text, chk.ENCODER))
    assert len(lits) >= 18, f'only {len(lits)} literal writes parsed'
    rw = sum(len(chk.render_writes(chk.fn_body(render, r[0]), r[4])[1]) for r in chk.RENDER)
    assert rw >= 67, f'only {rw} render literal writes parsed'
    assert ('g14_v27_2_abi.rs', 'START_SEQUENCE') in chk.BINDINGS
    assert ('g14_v27_2_abi.rs', 'FINALIZE_FRAGMENT_RECORD') in chk.BINDINGS
    assert ('g14_v27_2_abi.rs', 'START_EVENT_SLOT_G14X') in chk.BINDINGS
    assert any(b['gpu'] == 'G14X' for b in facts['builds']), 'no G14X build in the facts'
    assert chk.start_shift(text) == 8, chk.start_shift(text)
    print(f'PASS: {len(chk.BINDINGS)} G14G/G14X stream constants bound, {len(lits)} compute and {rw} render literal writes checked')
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
