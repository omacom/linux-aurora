#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the sleep profiles' power-state lists against the device tree.

Some suspend-to-RAM profiles (drivers/soc/apple/sleep-t*.h) carry "every
power-state word" lists: the entry saves and lowers every PMGR domain, and
the wake restores them. Those lists are not captured from a running machine.
They are the reg offsets of the power-controller nodes that the SoC's pmgr
dtsi gives under one PMGR instance, and the dtsi comes from the restore
image's ADT. Each binding below names the list and the instance it must
equal, as a set with no duplicates.

The profiles also name single power-state words (#define T8112_PS_GFX 0x430).
Each NAMED binding takes every plain hex define with its prefix and binds it
to the power-controller labelled ps_<name> (lower case) under its PMGR
instance: the define must equal that node's reg. A define whose label is in
another instance, or whose value differs, is an error. A binding marked
complete must bind every define with its prefix; otherwise a define with no
such node is listed as unbound (it is not in the DT; sleep-adt-check.py
binds it to the restore-image ADT by name).
VALUES lists the few prefixed defines that are values written to a word
(T8122_PS_AUTO_IDLE), not word offsets; they are not bound.

Usage: tools/aurora-fwabi/sleep-dt-check.py [--root DIR]
"""
import argparse
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SOC = 'drivers/soc/apple'
DTS = 'arch/arm64/boot/dts/apple'

# (header under drivers/soc/apple, u32 array, pmgr dtsi, PMGR instance label in it)
BINDINGS = [
    ('sleep-t8112.h', 't8112_ps_all', 't8112-pmgr.dtsi', 'pmgr'),
    ('sleep-t8112.h', 't8112_ps_aon_all', 't8112-pmgr.dtsi', 'pmgr_mini'),
    ('sleep-t8122.h', 't8122_ps_all', 't8122-pmgr.dtsi', 'pmgr'),
]

# (header under drivers/soc/apple, define prefix, pmgr dtsi, PMGR instance label in it, complete)
NAMED = [
    ('sleep-t8112.h', 'T8112_PS_', 't8112-pmgr.dtsi', 'pmgr', True),
    ('sleep-t8112.h', 'T8112_AON_', 't8112-pmgr.dtsi', 'pmgr_mini', True),
    # t602x-pmgr.dtsi lists part of each PMGR instance; sleep-adt-check.py NAMED binds every word.
    ('sleep-t6020.h', 'T6020_PS_', 't602x-pmgr.dtsi', 'pmgr', False),
    ('sleep-t6020.h', 'T6020_PSE_', 't602x-pmgr.dtsi', 'pmgr_east', False),
    ('sleep-t6020.h', 'T6020_PSA_', 't602x-pmgr.dtsi', 'pmgr_mini', False),
    ('sleep-t6020.h', 'T6020_PSG_', 't602x-pmgr.dtsi', 'pmgr_gfx', True),
    ('sleep-t6020.h', 'T6021_PSS_', 't602x-pmgr.dtsi', 'pmgr_south', True),
    ('sleep-t8122.h', 'T8122_PS_', 't8122-pmgr.dtsi', 'pmgr', True),
    ('sleep-t8122.h', 'T8122_AON_', 't8122-pmgr.dtsi', 'pmgr_mini', True),
    ('sleep-t6030.h', 'T6030_PS_', 't6030-pmgr.dtsi', 'pmgr', False),
    ('sleep-t6030.h', 'T6030_AON_', 't6030-pmgr.dtsi', 'pmgr_mini', False),
]

# defines with a NAMED prefix that are values written to a word, not word offsets
VALUES = {'T8122_PS_AUTO_IDLE', 'T6030_PS_GPU_AFR_ON', 'T6030_PS_GPU_AFR_AUTO'}


def strip_comments(text):
    return re.sub(r'/\*.*?\*/|//[^\n]*', ' ', text, flags=re.S)


def array(text, name):
    m = re.search(rf'static const u32 {re.escape(name)}\[\]\s*=\s*\{{(.*?)\}};', strip_comments(text), re.S)
    if not m:
        return None
    # Only plain integer literals, one per element: anything else (an expression, a macro) would make the
    # literals read here differ from the compiled array.
    items = [x.strip() for x in m[1].split(',')]
    if items and items[-1] == '':
        items.pop()
    for x in items:
        if not re.fullmatch(r'(0[xX][0-9a-fA-F]+|[1-9]\d*|0)[uU]?', x):
            raise ValueError(f'{name}: element {x!r} is not an integer literal')
    return [int(x.rstrip('uU'), 0) for x in items]


def block(text, start):
    """The text between the '{' at start and its matching '}'."""
    depth = 0
    for i in range(start, len(text)):
        if text[i] == '{':
            depth += 1
        elif text[i] == '}':
            depth -= 1
            if depth == 0:
                return text[start + 1:i]
    raise ValueError('unbalanced braces')


def top_level(body):
    """A node body without its child nodes."""
    out, depth = [], 0
    for c in body:
        if c == '{':
            depth += 1
        elif c == '}':
            depth -= 1
        elif depth == 0:
            out.append(c)
    return ''.join(out)


def instances(text):
    """PMGR instance label -> power-controller reg offsets, from the &label { ... }; blocks of a pmgr dtsi.

    Every power-controller@ in a block must give its offset: a node without a plain top-level
    <offset size> reg, or with a unit address that is not its offset, is an error."""
    text = strip_comments(text)
    out = {}
    for m in re.finditer(r'^&(\w+)\s*\{', text, re.M):
        body = block(text, m.end() - 1)
        offs = out.setdefault(m[1], [])
        for n in re.finditer(r'power-controller@([0-9a-fA-F]+)\s*', body):
            if body[n.end():n.end() + 1] != '{':
                raise ValueError(f'power-controller@{n[1]}: no node body')
            props = top_level(block(body, n.end()))
            r = re.search(r'(?:^|[;\s])reg\s*=\s*<\s*(0x[0-9a-fA-F]+|\d+)\s+(0x[0-9a-fA-F]+|\d+)\s*>\s*;', props)
            if not r:
                raise ValueError(f'power-controller@{n[1]}: no plain <offset size> reg')
            unit, reg = int(n[1], 16), int(r[1], 0)
            if unit != reg:
                raise ValueError(f'power-controller@{n[1]}: unit address != reg {reg:#x}')
            offs.append(reg)
    return out


def labels(text):
    """power-controller label -> (PMGR instance label, reg offset), from the &label { ... }; and
    &DIE_NODE(label) { ... }; blocks of a pmgr dtsi (DIE_NODE(x) is die 0's x)."""
    text = strip_comments(text)
    out = {}
    for m in re.finditer(r'^&(?:DIE_NODE\((\w+)\)|(\w+))\s*\{', text, re.M):
        inst = m[1] or m[2]
        body = block(text, m.end() - 1)
        for n in re.finditer(r'(?:DIE_NODE\((\w+)\)|(\w+))\s*:\s*power-controller@([0-9a-fA-F]+)\s*', body):
            if body[n.end():n.end() + 1] != '{':
                raise ValueError(f'power-controller@{n[3]}: no node body')
            props = top_level(block(body, n.end()))
            r = re.search(r'(?:^|[;\s])reg\s*=\s*<\s*(0x[0-9a-fA-F]+|\d+)\s+(0x[0-9a-fA-F]+|\d+)\s*>\s*;', props)
            if not r:
                raise ValueError(f'power-controller@{n[3]}: no plain <offset size> reg')
            label = n[1] or n[2]
            if label in out:
                raise ValueError(f'{label}: labelled twice')
            out[label] = (inst, int(r[1], 0))
    return out


def defines(text, prefix):
    """name -> value of every '#define <prefix>NAME <hex>' line."""
    return {m[1]: int(m[2], 16) for m in
            re.finditer(rf'^#define ({re.escape(prefix)}[A-Z0-9_]+)[ \t]+(0x[0-9a-fA-F]+)[ \t]*$', text, re.M)}


def named(root):
    """(errors, bound (header, define) pairs, unbound (header, define) pairs) of the NAMED bindings."""
    errors, bound, unbound = [], set(), set()
    for header, prefix, dtsi, inst, complete in NAMED:
        try:
            nodes = labels((root / DTS / dtsi).read_text())
        except ValueError as e:
            errors.append(f'{dtsi}: {e}')
            continue
        defs = defines((root / SOC / header).read_text(), prefix)
        if not defs:
            errors.append(f'{header}: no {prefix}* defines')
        for name, value in sorted(defs.items()):
            if name in VALUES:
                continue
            label = 'ps_' + name[len(prefix):].lower()
            node = nodes.get(label)
            if node is None:
                if complete:
                    errors.append(f'{header}: {name}: no {label} in {dtsi}')
                unbound.add((header, name))
            elif node[0] != inst:
                errors.append(f'{header}: {name}: {label} is under &{node[0]}, not &{inst}')
            elif node[1] != value:
                errors.append(f'{header}: {name} = {value:#x}, {dtsi} {label} reg = {node[1]:#x}')
            else:
                bound.add((header, name))
    return errors, bound, unbound


def check(root):
    errors = []
    for header, name, dtsi, inst in BINDINGS:
        try:
            have = array((root / SOC / header).read_text(), name)
        except ValueError as e:
            errors.append(f'{header}: {e}')
            continue
        if have is None:
            errors.append(f'{header}: {name} not found')
            continue
        try:
            want = instances((root / DTS / dtsi).read_text()).get(inst)
        except ValueError as e:
            errors.append(f'{dtsi}: {e}')
            continue
        if not want:
            errors.append(f'{dtsi}: no power-controller nodes under &{inst}')
            continue
        if len(set(have)) != len(have):
            errors.append(f'{header}: {name} lists a word twice')
        missing, extra = sorted(set(want) - set(have)), sorted(set(have) - set(want))
        if missing or extra:
            errors.append(f'{header}: {name} != {dtsi} &{inst}: missing {[hex(x) for x in missing]}, '
                          f'not in the DT {[hex(x) for x in extra]}')
    errors += named(root)[0]
    return errors


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', type=Path, default=ROOT)
    a = ap.parse_args()
    errors = check(a.root)
    for e in errors:
        print('MISMATCH', e)
    _, bound, unbound = named(a.root)
    for header, name in sorted(unbound):
        print(f'UNBOUND {header}: {name} (no DT node)')
    print(f'{len(BINDINGS)} power-state lists and {len(bound)} named power-state words checked against the '
          f'device tree, {len(errors)} mismatches, {len(unbound)} named words not in the DT')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
