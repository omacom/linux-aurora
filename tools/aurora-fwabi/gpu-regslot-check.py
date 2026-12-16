#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the GPU firmware 27.2 register tables against the computed slots.

The 27.2 GPU firmware addresses its MMIO windows through a 60-slot register
table that the host fills (REGISTERS_V27_2* in drivers/gpu/drm/asahi/hw/).
gpu-regslot-facts.json records, per firmware build and GPU class, the windows
at fixed offsets into the GPU's SGX block (the same on every chip of the
class), and per chip the windows at fixed physical addresses and the SGX
windows the host places itself. Each binding below names a hand table and the
class and chip it must follow:

- every SGX-relative slot is in the hand table as Sgx(offset) with the
  computed size, and its relative address equals its offset;
- every hand Sgx entry with a non-zero relative address is such a slot;
- every fixed physical or host-placed SGX slot is in the table with a zero
  relative address. Installed slots must cover the computed window. The
  G13G/G14G software interrupt page must stay unmapped. Other uninstalled
  physical slots only describe the first base;
- each hardware configuration selects its checked table;
- for G14X the default active-MCC mask must cover the banks in slot 3.
  This does not establish which banks are active on a particular machine.

Usage: tools/aurora-fwabi/gpu-regslot-check.py [--root DIR] [--facts FILE]
"""
import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ASAHI = 'drivers/gpu/drm/asahi'
FACTS = f'{ASAHI}/gpu-regslot-facts.json'

# (file under drivers/gpu/drm/asahi, table constant, firmware build, GPU class, chip)
BINDINGS = [
    ('hw/t8103.rs', 'REGISTERS_V27_2', '26B123', 'G13G', 't8103'),
    ('hw/t600x.rs', 'REGISTERS_V27_2_T6000', '26B123', 'G13X', 't6000'),
    ('hw/t600x.rs', 'REGISTERS_V27_2_T6001', '26B123', 'G13X', 't6001'),
    ('hw/t600x.rs', 'REGISTERS_V27_2_T6002', '26B123', 'G13X', 't6002'),
    ('hw/t8112.rs', 'REGISTERS_V27_2', '26B123', 'G14G', 't8112'),
    ('hw/t602x.rs', 'REGISTERS_V27_2_T6020', '26B123', 'G14X', 't6020'),
    ('hw/t602x.rs', 'REGISTERS_V27_2_T6021', '26B123', 'G14X', 't6021'),
    ('hw/t602x.rs', 'REGISTERS_V27_2_T6022', '26B123', 'G14X', 't6022'),
]

# The base M1 and M2 describe slot 0 without mapping it. G14X installs it.
UNMAPPED_AIC = {'G13G', 'G14G'}

# The driver leaves these physical windows unmapped: MCache, streaming codec
# and ANE doorbells (die 0 and die 1).
UNMAPPED_PHYSICAL = {3, 8, 12, 13}

# Die-to-die physical stride for dual-die contiguous windows (`reg_dual`).
DIE_STRIDE = 0x20_0000_0000

INT = r'(?:0x[0-9a-fA-F_]+|\d[\d_]*)'
REG = re.compile(
    rf'(reg|reg_dual)\(\s*({INT})\s*,\s*(Sgx|Physical)\(\s*({INT})\s*\)\s*,\s*({INT})\s*,\s*({INT})\s*,'
    rf'\s*(None|Some\(\s*({INT})\s*\))\s*,?\s*\)')


def num(s):
    return int(s.replace('_', ''), 0)


def strip_comments(text):
    return re.sub(r'/\*.*?\*/|//[^\n]*', ' ', text, flags=re.S)


def table(text, name):
    """The reg(...) entries of `const NAME: &[RegisterV27_2] = { ... };`."""
    text = strip_comments(text)
    m = re.search(rf'const {re.escape(name)}: &\[RegisterV27_2\] = \{{', text)
    if not m:
        return None
    depth, i = 0, m.end() - 1
    for j in range(i, len(text)):
        if text[j] == '{':
            depth += 1
        elif text[j] == '}':
            depth -= 1
            if depth == 0:
                body = text[i + 1:j]
                break
    else:
        raise ValueError(f'{name}: unbalanced braces')
    inner = re.search(r'&\[(.*)\]', body, re.S)
    if not inner:
        raise ValueError(f'{name}: no entry list')
    entries = [e for e in re.split(r'(?<=\))\s*,\s*(?=(?:reg|reg_dual)\()', inner[1].strip().rstrip(',')) if e.strip()]
    rows = []
    for e in entries:
        r = REG.fullmatch(e.strip())
        if not r:
            raise ValueError(f'{name}: entry {e.strip()!r} is not reg/reg_dual(<int>, Sgx|Physical(<int>), <int>, <int>, ...)')
        rows.append((num(r[2]), r[3], num(r[4]), num(r[5]), num(r[6]), r[7] != 'None', r[1] == 'reg_dual'))
    return rows


def windows(path, where, entries, seen):
    out = {}
    for slot, bases, size in entries:
        if slot in out or slot in seen:
            raise ValueError(f'{path}: {where}: slot {slot} twice')
        if not bases:
            raise ValueError(f'{path}: {where}: slot {slot} has no window')
        out[slot] = ([int(b, 0) for b in bases], int(size, 0))
    return out


def load_facts(path):
    facts = json.loads(Path(path).read_text())
    if facts.get('kind') != 'gpu-regslots':
        raise ValueError(f'{path}: kind is not gpu-regslots')
    out = {}
    for b in facts['builds']:
        for cls, v in b['classes'].items():
            slots = {}
            for slot, off, size in v['sgx_relative']:
                if slot in slots:
                    raise ValueError(f'{path}: {b["build"]} {cls}: slot {slot} twice')
                slots[slot] = (int(off, 0), int(size, 0))
            chips = {}
            for chip, c in v.get('chips', {}).items():
                where = f'{b["build"]} {cls} {chip}'
                phys = windows(path, where, c.get('physical', []), slots)
                host = windows(path, where, c.get('host_sgx', []), {**slots, **phys})
                chips[chip] = (phys, host)
            out[(b['build'], cls)] = (slots, chips)
    return out


def check_config(text, chip, cls, table_name, physical):
    """Check the selected register table and the multi-cluster default MCC mask."""
    text = strip_comments(text)
    config = f'HWCONFIG_{chip.upper()}' if cls in ('G13X', 'G14X') else 'HWCONFIG'
    body = re.search(rf'\bconst {config}: [^;]*?\bv27_2:\s*Some\(HwConfigV27_2\s*\{{([^}}]*)\}}', text)
    if not body or not re.search(rf'\bregisters:\s*{table_name}\s*,', body[1]):
        raise ValueError(f'{config} does not select {table_name}')
    if cls in UNMAPPED_AIC:
        if 0 not in physical or len(physical[0][0]) != 1:
            raise ValueError('expected one physical AIC window in slot 0')
    if cls not in ('G13X', 'G14X'):
        return
    if 3 not in physical:
        raise ValueError('no physical MCache slot 3')
    bases, _ = physical[3]
    if len(set(bases)) != len(bases):
        raise ValueError('duplicate MCache window in slot 3')
    windows_per_mcc = 4 if cls == 'G13X' else 1
    if len(bases) % windows_per_mcc != 0:
        raise ValueError(f'slot 3 has {len(bases)} windows, not a multiple of {windows_per_mcc}')
    mccs = len(bases) // windows_per_mcc
    if len({b >> 24 for b in bases}) != mccs:
        raise ValueError(f'slot 3 does not cover {mccs} distinct MCC banks')
    active = re.search(r'\bactive_mccs:\s*Some\((\w+)\)\s*,', body[1])
    if not active:
        raise ValueError(f'{config} has no named active_mccs mask')
    mask = re.search(rf'\bconst {active[1]}: u64\s*=\s*\(1\s*<<\s*(\w+)\)\s*-\s*1\s*;', text)
    if not mask:
        raise ValueError(f'{active[1]} must set one low bit per MCC')
    count = re.search(rf'\bconst {mask[1]}: usize\s*=\s*({INT})\s*;', text)
    if not count or num(count[1]) != mccs:
        raise ValueError(f'{mask[1]} must equal the {mccs} default MCCs in slot 3')


def check(root, facts_path):
    facts = load_facts(facts_path)
    errors, notes, bound = [], [], 0
    for fname, const, build, cls, chip in BINDINGS:
        where = f'{ASAHI}/{fname}:{const}'
        text = (Path(root) / ASAHI / fname).read_text()
        rows = table(text, const)
        if rows is None:
            errors.append(f'{where}: table not found')
            continue
        if (build, cls) not in facts:
            errors.append(f'{where}: no facts for {build} {cls}')
            continue
        want, chips = facts[(build, cls)]
        if chip not in chips:
            errors.append(f'{where}: no facts for {build} {cls} {chip}')
            continue
        fixed = {s: ('Physical', w) for s, w in chips[chip][0].items()}
        fixed.update({s: ('Sgx', w) for s, w in chips[chip][1].items()})
        tag = f'{build} {cls} {chip}'
        try:
            check_config(text, chip, cls, const, chips[chip][0])
        except ValueError as e:
            errors.append(f'{where}: {tag}: {e}')
        seen = {}
        for slot, base, off, size, rel, installed, dual in rows:
            if slot in seen:
                errors.append(f'{where}: slot {slot} twice')
            if base == 'Physical' and rel != 0:
                errors.append(f'{where}: physical slot {slot} relative {rel:#x}, expected 0')
            seen[slot] = (base, off, size, rel, installed, dual)
        for slot, (off, size) in sorted(want.items()):
            got = seen.get(slot)
            if got is None:
                errors.append(f'{where}: slot {slot} (Sgx {off:#x} + {size:#x}) missing; {build} {cls} has it')
            elif got[:4] != ('Sgx', off, size, off):
                errors.append(f'{where}: slot {slot} is {got[0]}({got[1]:#x}) size {got[2]:#x} relative {got[3]:#x}; '
                              f'{build} {cls} has Sgx({off:#x}) size {size:#x} relative {off:#x}')
            elif not got[4]:
                errors.append(f'{where}: SGX slot {slot} is not installed')
            elif got[5]:
                errors.append(f'{where}: SGX-relative slot {slot} unexpectedly uses reg_dual')
        for slot, (kind, (bases, size)) in sorted(fixed.items()):
            got = seen.get(slot)
            if got is None:
                errors.append(f'{where}: slot {slot} ({kind} {bases[0]:#x} + {size:#x}) not in the table; {tag} has it')
                continue
            if slot == 0 and cls in UNMAPPED_AIC:
                if got != ('Physical', bases[0], size, 0, False, False):
                    errors.append(f'{where}: slot 0 must be unmapped Physical({bases[0]:#x}) size {size:#x}')
                continue
            base, off, gsize, rel, installed, dual = got
            if base != kind or off != bases[0] or (base == 'Sgx' and rel != 0):
                errors.append(f'{where}: slot {slot} is {base}({off:#x})' + (f' relative {rel:#x}' if base == 'Sgx' else '')
                              + f'; {tag} has {kind}({bases[0]:#x})' + (' relative 0' if kind == 'Sgx' else ''))
            elif gsize != size:
                msg = f'{where}: slot {slot} size {gsize:#x}; {tag} has {size:#x}'
                if installed:
                    errors.append(msg)
                else:
                    notes.append(msg + ' (not installed)')
            if not installed and not (kind == 'Physical' and slot in UNMAPPED_PHYSICAL):
                errors.append(f'{where}: {kind} slot {slot} is not installed')
            if dual:
                if len(bases) != 2 or bases[1] != bases[0] + DIE_STRIDE:
                    errors.append(f'{where}: slot {slot} uses reg_dual, but {chip} has bases {[hex(b) for b in bases]}')
            elif len(bases) > 1:
                report = errors if installed else notes
                report.append(f'{where}: slot {slot} has {len(bases)} windows on {chip}; the table carries the first')
        for slot, (base, off, size, rel, installed, _dual) in sorted(seen.items()):
            if slot in want or slot in fixed:
                continue
            if base == 'Sgx' and rel != 0:
                errors.append(f'{where}: slot {slot} Sgx({off:#x}) relative {rel:#x} is not an SGX-relative slot of {build} {cls}')
            else:
                errors.append(f'{where}: slot {slot} {base}({off:#x}) is not a slot of {tag}')
        bound += 1
    return errors, notes, bound


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', default=ROOT)
    ap.add_argument('--facts')
    a = ap.parse_args()
    facts = a.facts or Path(a.root) / FACTS
    try:
        errors, notes, bound = check(a.root, facts)
    except (OSError, ValueError, KeyError) as e:
        print(f'FAIL: {e}')
        return 1
    for n in notes:
        print(f'note: {n}')
    for e in errors:
        print(f'FAIL: {e}')
    print(f'{bound}/{len(BINDINGS)} register tables bound, {len(errors)} errors')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
