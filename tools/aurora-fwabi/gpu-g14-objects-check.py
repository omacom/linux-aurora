#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the G14 27.2 init-data objects the driver builds (drivers/gpu/drm/asahi/g14_v27_2_abi.rs, gpu/v27_2.rs and
m3/m3_init_26.rs) against drivers/gpu/drm/asahi/gpu-g14-objects.json.

The facts list, for the G14G and G14X macOS 27.2 GPU drivers, the allocation size of each init-data object and the
driver's direct accesses to five of them: [offset, width] (fields) and the base and element width of register-indexed
stores (arrays). For each family this check proves:

  SIZES     LAYOUT_G14G and LAYOUT_G14X hardware_bytes, controller_bytes, globals_bytes, control_bytes and the sizes in
            `records`, and GLOBALS_BYTES, CONTROLLER_BYTES and POWER_RECORD_BYTES, equal the allocation sizes
  RINGS     RING_RECORDS and TRACE_RECORDS records of RX_BYTES fill the event and trace rings; LOG_THREADS rings fill
            the log ring and, at LOG_PAYLOAD_BYTES, the log payload allocations
  WORDS     each constant in WORDS, at its place in the family's object, is a field or array the macOS driver accesses
            with that width
  LAYOUT    the control-object words of LAYOUT_G14G and LAYOUT_G14X are fields of that width
  PROGRESS  every GLOBALS_PROGRESS word, moved by the family's `globals` runs, is a 4-byte field
  DPE       the last 8-byte word the G14X driver reads of the DPE configuration ends at DPE_PPT_BYTES

Usage: tools/aurora-fwabi/gpu-g14-objects-check.py
"""
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / 'drivers/gpu/drm/asahi'
FACTS = DRIVER / 'gpu-g14-objects.json'
ABI, ROOT_RS, INIT = 'g14_v27_2_abi.rs', 'gpu/v27_2.rs', 'm3/m3_init_26.rs'
FAMILIES = {'G14G': 'LAYOUT_G14G', 'G14X': 'LAYOUT_G14X'}
# (file, constant, allocation, family)
SIZES = [(ABI, 'GLOBALS_BYTES', 'globals', 'G14G'), (ABI, 'POWER_RECORD_BYTES', 'power', 'G14G'),
         (ABI, 'POWER_RECORD_BYTES', 'power', 'G14X'), (ROOT_RS, 'CONTROLLER_BYTES', 'controller', 'G14G')]
LAYOUT_SIZES = [('hardware_bytes', 'hardware'), ('controller_bytes', 'controller'), ('globals_bytes', 'globals'),
                ('control_bytes', 'control')]
# Directory offset in Layout::records -> allocation.
RECORDS = {0x10: 'record_10', 0x254: 'record_254', 0x25c: 'record_25c', 0x264: 'record_264', 0x26c: 'record_26c'}
LAYOUT_WORDS = [('flush_ring', 0, 8), ('flush_ring', 8, 8), ('recovery_generation', 0, 8), ('recovery_phase', 0, 4),
                ('install_request', 0, 4)]
# (file, constant, object, base constants or Layout member of the constant, kind, width, families). The word is at the sum
# of the constant and its bases; 'runs' moves it by the family's runs of that object first.
WORDS = [
    (ABI, 'POWER_SEQUENCE', 'power', [], 'field', 4, ('G14G',)),
    (ABI, 'POWER_LIMIT_LOSS', 'power', [], 'field', 4, ('G14G',)),
    (ABI, 'POWER_AVERAGE_MW', 'power', [], 'field', 4, ('G14G',)),
    (ABI, 'AUX_PSTATE_TOP', 'hardware', ['AUX_PSTATES_CS'], 'field', 4, ('G14X',)),
    (ABI, 'AUX_PSTATE_TOP', 'hardware', ['AUX_PSTATES_AFR'], 'field', 4, ('G14X',)),
    (ABI, 'AUX_PSTATE_CAP', 'hardware', ['AUX_PSTATES_CS'], 'field', 4, ('G14X',)),
    (ABI, 'AUX_PSTATE_CAP', 'hardware', ['AUX_PSTATES_AFR'], 'field', 4, ('G14X',)),
    (ABI, 'AUX_PSTATE_FREQUENCY', 'hardware', ['AUX_PSTATES_CS'], 'array', 4, ('G14X',)),
    (ABI, 'AUX_PSTATE_FREQUENCY', 'hardware', ['AUX_PSTATES_AFR'], 'array', 4, ('G14X',)),
    (ABI, 'DPE_PPT_SHARED1', 'controller', ['dpe_ppt'], 'field', 4, ('G14X',)),
    (ABI, 'DPE_PPT_DC_BUDGETS', 'controller', ['dpe_ppt'], 'field', 8, ('G14X',)),
    (ABI, 'DPE_PPT_SHARED2', 'controller', ['dpe_ppt'], 'field', 8, ('G14X',)),
    (ROOT_RS, 'GLOBALS_SHARED1', 'globals', [], 'array', 4, ('G14G',)),
    (ROOT_RS, 'GLOBALS_SHARED2', 'globals', [], 'array', 8, ('G14G',)),
    (ROOT_RS, 'POWER_SHARED3', 'power', [], 'field', 4, ('G14G', 'G14X')),
    (ROOT_RS, 'CONTROLLER_SHARED3', 'controller', [], 'field', 4, ('G14G', 'G14X')),
]
BINDINGS = sorted({(f, s) for f, s, *_ in SIZES} | {(w[0], w[1]) for w in WORDS} |
                  {(ABI, s) for s in ('AUX_PSTATES_CS', 'AUX_PSTATES_AFR', 'RECOVERY_GENERATION', 'RECOVERY_PHASE',
                                      'DPE_PPT_BYTES')} |
                  {(ROOT_RS, s) for s in ('RING_RECORDS', 'TRACE_RECORDS')})


def num(text):
    return int(text.replace('_', ''), 0)


def const(sources, name):
    for path in (ABI, ROOT_RS, INIT):
        m = re.search(rf'^\s*(?:pub\(crate\) )?const {name}: (?:usize|u32) = (0x[0-9a-fA-F_]+|[0-9_]+);', sources[path],
                      re.M)
        if m:
            return num(m[1])
    raise SystemExit(f'gpu-g14-objects-check: no constant {name}')


def layout(sources, name):
    """The literal of a `const NAME: Layout`, one member per line, comments dropped."""
    m = re.search(rf'^pub\(crate\) const {name}: Layout = Layout \{{\n(.*?)^\}};', sources[ABI], re.M | re.S)
    if not m:
        raise SystemExit(f'gpu-g14-objects-check: no layout {name}')
    return re.sub(r'//[^\n]*', '', m[1])


def member(sources, body, name):
    m = re.search(rf'^    {name}: (.*?),\n(?=    \w|\Z)', body, re.M | re.S)
    if not m:
        raise SystemExit(f'gpu-g14-objects-check: no layout member {name}')
    v = m[1].strip()
    return v if not re.fullmatch(r'[0-9A-Z]\w*', v) or v == 'None' else (num(v) if v[0].isdigit() else const(sources, v))


def runs(sources, body, name):
    """The (start, end, delta) runs of a layout member: `&[shift(a, b, d), ..]`."""
    val = lambda t: num(t) if t[0].isdigit() else const(sources, t)
    return [tuple(val(x) for x in m) for m in
            re.findall(r'shift\((\w+), (\w+), (\w+)\)', member(sources, body, name))]


def relocate(rr, at):
    return next((at + d for a, b, d in rr if a <= at < b), None)


def progress(sources):
    m = re.search(r'const GLOBALS_PROGRESS: \[\(usize, u32\); (\d+)\] = \[(.*?)\];', sources[ABI], re.S)
    pairs = [num(x) for x in re.findall(r'\((0x[0-9a-fA-F]+),', m[2])]
    if len(pairs) != num(m[1]):
        raise SystemExit(f'gpu-g14-objects-check: parsed {len(pairs)} of {m[1]} GLOBALS_PROGRESS words')
    return pairs


def load():
    return {p: (DRIVER / p).read_text() for p in (ABI, ROOT_RS, INIT)}


def check(sources, facts):
    """(errors, words proven)."""
    errors, proven = [], 0
    fam = {b['gpu']: b for b in facts['builds']}

    def want(what, have, expect):
        nonlocal proven
        proven += 1
        if have != expect:
            errors.append(f'{what} is {have:#x}, the macOS driver has {expect:#x}')

    def word(what, gpu, obj, at, kind, width):
        nonlocal proven
        proven += 1
        o = fam[gpu]['objects'][obj]['fields' if kind == 'field' else 'arrays']
        if [f'{at:#x}', width] not in o:
            errors.append(f'{what}: {gpu} {obj} +{at:#x} is not a {width}-byte {kind} of the macOS driver')

    for path, name, obj, gpu in SIZES:
        want(f'{path} {name} ({gpu})', const(sources, name), int(fam[gpu]['sizes'][obj], 16))
    for gpu, lname in FAMILIES.items():
        body = layout(sources, lname)
        size = {k: int(v, 16) for k, v in fam[gpu]['sizes'].items()}
        for name, obj in LAYOUT_SIZES:
            want(f'{lname} {name}', member(sources, body, name), size[obj])
        records = {num(a): num(b) for a, b in re.findall(r'\((0x\w+), (0x\w+)\)', member(sources, body, 'records'))}
        if sorted(records) != sorted(RECORDS):
            errors.append(f'{lname} records are at {[hex(x) for x in records]}')
        for at, bytes_ in records.items():
            if at in RECORDS:
                want(f'{lname} record {at:#x}', bytes_, size[RECORDS[at]])
        rx, ring, threads = (const(sources, n) for n in ('RX_BYTES', 'RING_RECORDS', 'LOG_THREADS'))
        want(f'{gpu} event ring', ring * rx, size['event_ring'])
        want(f'{gpu} trace ring', const(sources, 'TRACE_RECORDS') * rx, size['trace_ring'])
        want(f'{gpu} log rings', threads * ring * rx, size['log_rings'])
        want(f'{gpu} log payloads', threads * ring * const(sources, 'LOG_PAYLOAD_BYTES'), size['log_payloads'])
        for name, extra, width in LAYOUT_WORDS:
            word(f'{lname} {name}', gpu, 'control', member(sources, body, name) + extra, 'field', width)
        for at in progress(sources):
            to = relocate(runs(sources, body, 'globals'), at)
            if to is None:
                errors.append(f'{lname} globals has no place for the GLOBALS_PROGRESS word {at:#x}')
            else:
                word(f'GLOBALS_PROGRESS {at:#x}', gpu, 'globals', to, 'field', 4)
        dpe = re.match(r'Some\(\((\w+), (\w+)\)\)', str(member(sources, body, 'dpe_ppt')))
        for path, name, obj, bases, kind, width, gpus in WORDS:
            if gpu not in gpus:
                continue
            at = const(sources, name)
            for b in bases:
                at += num(dpe[1]) if b == 'dpe_ppt' else const(sources, b)
            if name == 'CONTROLLER_SHARED3':
                at = relocate(runs(sources, body, 'controller'), at)
            word(f'{path} {name}', gpu, obj, at, kind, width)
        if dpe:
            base, end = num(dpe[1]), num(dpe[1]) + const(sources, 'DPE_PPT_BYTES')
            f = [(int(a, 16), w) for a, w in fam[gpu]['objects']['controller']['fields']]
            inside = [a + w for a, w in f if base <= a < end and w == 8]
            want(f'{ABI} DPE_PPT_BYTES', end - base, max(inside) - base)
    return errors, proven


def main():
    errors, proven = check(load(), json.loads(FACTS.read_text()))
    for e in errors:
        print(e)
    print(f'{"FAIL" if errors else "PASS"}: {proven} G14 27.2 object sizes and words against the macOS driver')
    return bool(errors)


if __name__ == '__main__':
    sys.exit(main())
