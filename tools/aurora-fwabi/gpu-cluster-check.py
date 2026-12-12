#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the init-data cluster layouts against drivers/gpu/drm/asahi/gpu-fw-facts.json.

The macOS GPU driver makes two shared allocations for the init data (the
facts' 'clusters'): 'shared' (hardware data, policy, data-master rings, main
configurations and control rings) and 'private' (ring states, status and
report objects). The facts list the objects of each in allocation order, by
allocation_index name, and the packing rule: every object starts at the next
'align' boundary and the total is rounded up to 'page'. With the per-build
allocation sizes (already proven by gpu-fw-gen.py) that fixes every offset.

This check proves:

  OFFSETS   hand-written offsets and sizes equal what the facts compute for
            the build and GPU they describe
  SETS      hand-written arrays hold exactly the computed offsets (the order
            is the driver's channel order, which the facts do not give)
  ORDERS    the driver's own shared_allocation_sizes() and
            private_allocation_sizes() list the same objects in the same
            order, with the same alignment and page

Usage: tools/aurora-fwabi/gpu-cluster-check.py [--facts JSON] [--source DIR]
"""
import argparse
import json
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ASAHI = ROOT / 'drivers/gpu/drm/asahi'
FACTS = ASAHI / 'gpu-fw-facts.json'
G18, M5, G17M5 = 'g18/fw/initdata.rs', 'm5/initdata.rs', 'g17/fw/m5/initdata.rs'
ALL = (G18, M5, G17M5)
# 25G83 (J700) runs the 25G76 interface; both GPUs of it must give the same value.
L266 = (('25G76', 'G17P'), ('25G76', 'G17G'))
L270 = (('26A428', 'G18G'),)
# The first entry of role 0's report set (status A) and of the rings, in their allocation.
P_STATE, P_STATUS_B, P_STATUS_A, P_BUFFER = 0, 13, 15, 22
S_RINGS, S_BLOCK_88, S_MAIN, S_CONTROL, S_MAIN_1 = 9, 8, 21, 22, 23


# (files, symbol, layouts, function of the layout l: l.s / l.p = offsets, l.st / l.pt = totals).
OFFSETS = [
    (ALL, 'MAIN_REPEATED_REGION_BUNDLE_OFFSET', L266, lambda l: l.s[S_BLOCK_88]),
    (ALL, 'MAIN_CONTROL_RING', L266 + L270, lambda l: l.s[S_CONTROL] - l.s[S_MAIN]),
    (ALL, 'PARTIAL_STATE_STATUS_A_OFFSET', L266 + L270, lambda l: l.p[P_BUFFER] - l.p[P_STATUS_A]),
    ((G18, M5), 'PRIMARY_STATUS_B_OBJECT_SIZE', L266, lambda l: l.p[P_STATUS_A] - l.p[P_STATUS_B]),
    ((G18,), 'PRIMARY_STATUS_B_STATE_GRID_OFFSET', L266, lambda l: l.p[P_STATUS_B] - l.p[P_STATE]),
    ((G18, M5), 'NATIVE_PRIMARY_MAIN_BUNDLE_OFFSET', L266, lambda l: l.s[S_MAIN]),
    ((G18, M5), 'NATIVE_SECONDARY_MAIN_BUNDLE_OFFSET', L266, lambda l: l.s[S_MAIN_1]),
    ((G18, M5), 'NATIVE_SHARED_CLUSTER_SIZE', L266, lambda l: l.st),
    ((G18, M5), 'M5_25G76_SHARED_PREFIX_SIZE', L266, lambda l: l.s[S_BLOCK_88]),
    ((G18, M5), 'M5_25G76_PRIVATE_CLUSTER_SIZE', L266, lambda l: l.pt),
    ((G18,), 'G18G_26A428_FWCTL_RING_OFFSET', L270, lambda l: l.fwctl[1]),
    ((G17M5,), 'COMMON26_FWCTL_RING_OFFSET', L270, lambda l: l.fwctl[1]),
]
# (files, array, layouts, the sorted values it must hold).
SETS = [
    (ALL, 'WORK_RING_BUNDLE_OFFSETS', L266, lambda l: l.s[S_RINGS:S_RINGS + 12]),
    (ALL, 'WORK_STATE_GRID_OFFSETS', L266 + L270, lambda l: [o - l.p[P_STATE] for o in l.p[P_STATE:P_STATUS_B]]),
]
# file: (page constant, constant of the BRN table size, constant prefix of the table indices).
ORDERS = {G18: ('KEXT_ALLOCATION_PAGE', 'KEXT_BRN_TABLE_SIZE', 'KX_'),
          M5: ('KEXT_ALLOCATION_PAGE', 'KEXT_BRN_TABLE_SIZE', 'KX_'),
          G17M5: ('ABI_ALLOCATION_PAGE', 'ABI_BRN_TABLE_SIZE', 'ALLOC_')}
BINDINGS = sorted({(f, s) for fs, s, *_ in OFFSETS for f in fs} | {(f, o[0]) for f, o in ORDERS.items()})


def roundup(v, a):
    return (v + a - 1) & ~(a - 1)


class Layout:
    """The cluster offsets of one build and GPU."""

    def __init__(self, facts, build, gpu):
        cl, index = facts['clusters'], facts['allocation_index']
        sizes = next(b for b in facts['builds'] if b['build'] == build)['chips'][gpu]['allocation_sizes']
        size = dict(zip(index, (int(s, 16) for s in sizes)), BRN_TABLE=int(cl['brn_table_size'], 16))
        align, page = int(cl['align'], 16), int(cl['page'], 16)

        def pack(names):
            out, at = [], 0
            for n in names:
                at = roundup(at, align)
                out.append(at)
                at += size[n]
            return out, roundup(at, page)
        self.s, self.st = pack(cl['shared'])
        self.p, self.pt = pack(cl['private'])
        self.fwctl, _ = pack(cl['fwctl'])


def strip(text):
    return re.sub(r'//[^\n]*', '', text)


def const(text, name):
    m = re.search(r'^\s*(?:pub\(crate\) )?const ' + name + r': usize = (0x[0-9a-fA-F_]+|\d[\d_]*);', text, re.M)
    return int(m[1].replace('_', ''), 0) if m else None


def array(text, name):
    m = re.search(r'^\s*(?:pub\(crate\) )?const ' + name + r': \[usize; \w+\] = \[([^\]]*)\];', text, re.M)
    return [int(x.replace('_', ''), 0) for x in m[1].replace('\n', ' ').split(',') if x.strip()] if m else None


def order(text, fn, prefix, brn):
    """The allocation_index names the Rust `const fn fn(table)` fills its array with, in order. None when absent."""
    m = re.search(r'\bconst fn ' + fn + r'\([^)]*\) -> \[usize; (\w+)\] \{\n(.*?)\n\}', text, re.S)
    if not m:
        return None
    env, lists = {}, {}

    def val(e):     # a sum of products of numbers, constants and loop variables
        def atom(a):
            return int(a) if a.isdigit() else env[a] if a in env else const(text, a)
        return sum(math.prod(atom(a.strip()) for a in term.split('*')) for term in e.split('+'))

    def item(e):
        x = re.fullmatch(r'table\[' + prefix + r'(\w+)\]', e)
        return 'BRN_TABLE' if e == brn else x[1] if x else f'?{e}'
    sizes = [None] * val(m[1])
    body = re.sub(r'let mut sizes = \[0usize; \w+\];', '', m[2])
    lines = re.findall(r'[^;{}]+;|while [^{]+\{|\}|\w+(?=\s*$)', body)

    def run(i, stop):
        while i < stop:
            l = ' '.join(lines[i].split())
            if x := re.fullmatch(r'while (\w+) (<=?) (\w+) \{', l):
                depth, j = 1, i + 1
                while depth:
                    depth += (lines[j].strip().endswith('{')) - (lines[j].strip() == '}')
                    j += 1
                top = val(x[3]) + (x[2] == '<=')
                while env[x[1]] < top:
                    run(i + 1, j - 1)
                i = j
                continue
            if x := re.fullmatch(r'let mut (\w+) = (\d+);', l):
                env[x[1]] = int(x[2])
            elif x := re.fullmatch(r'(\w+) \+= 1;', l):
                env[x[1]] += 1
            elif x := re.fullmatch(r'let (\w+) = \[(.*)\];', l):
                lists[x[1]] = [item(e.strip()) for e in x[2].split(',') if e.strip()]
            elif x := re.fullmatch(r'sizes\[([^\]]+)\] = (\w+)\[(\w+)\];', l):
                sizes[val(x[1])] = lists[x[2]][env[x[3]]] if x[2] in lists else item(f'{x[2]}[{x[3]}]')
            elif x := re.fullmatch(r'sizes\[([^\]]+)\] = (\w+);', l):
                sizes[val(x[1])] = item(x[2])
            elif l != 'sizes':
                raise SystemExit(f'gpu-cluster-check: {fn}: statement not understood: {l}')
            i += 1
    run(0, len(lines))
    return sizes


def check(facts, sources):
    """Errors for {file: Rust text}."""
    errs, cl = [], facts['clusters']
    sources = {f: strip(t) for f, t in sources.items()}
    layouts = {k: Layout(facts, *k) for k in sorted(set(L266 + L270))}
    for files, sym, keys, f in OFFSETS:
        for path in files:
            v = const(sources[path], sym)
            if v is None:
                errs.append(f'{path}: {sym}: not an integer usize constant')
            for k in keys if v is not None else ():
                if v != f(layouts[k]):
                    errs.append(f'{path}: {sym} = {v:#x}, but the {k[0]} {k[1]} allocations give {f(layouts[k]):#x}')
    for files, sym, keys, f in SETS:
        for path in files:
            v = array(sources[path], sym)
            if v is None:
                errs.append(f'{path}: {sym}: not an integer usize array')
            for k in keys if v is not None else ():
                if sorted(v) != sorted(f(layouts[k])):
                    errs.append(f'{path}: {sym} does not hold the {k[0]} {k[1]} offsets '
                                f'{[hex(o) for o in sorted(f(layouts[k]))]}')
    for path, (page, brn, prefix) in ORDERS.items():
        t = sources[path]
        if const(t, page) != int(cl['page'], 16):
            errs.append(f'{path}: {page} is not {cl["page"]}')
        if const(t, brn) != int(cl['brn_table_size'], 16):
            errs.append(f'{path}: {brn} is not {cl["brn_table_size"]}')
        m = re.search(r'round_up_usize\(offset \+ size, (0x[0-9a-f]+)\)', t)
        if not m or int(m[1], 16) != int(cl['align'], 16):
            errs.append(f'{path}: next_packed_allocation does not align to {cl["align"]}')
        for fn in ('shared', 'private'):
            got = order(t, f'{fn}_allocation_sizes', prefix, brn)
            if got is None:
                if (path, fn) != (M5, 'private'):
                    errs.append(f'{path}: {fn}_allocation_sizes not found')
            elif got != cl[fn]:
                errs.append(f'{path}: {fn}_allocation_sizes lists {got}, the facts {cl[fn]}')
    return errs


def load(source=ASAHI, facts=FACTS):
    return json.loads(Path(facts).read_text()), {f: (Path(source) / f).read_text() for f in ALL}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--facts', type=Path, default=FACTS)
    ap.add_argument('--source', type=Path, default=ASAHI)
    a = ap.parse_args()
    errs = check(*load(a.source, a.facts))
    for e in errs:
        print(f'FAIL: {e}')
    if errs:
        return 1
    print(f'PASS: {len(BINDINGS)} cluster constants in {len(ALL)} files match the computed init-data allocations')
    return 0


if __name__ == '__main__':
    sys.exit(main())
