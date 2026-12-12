#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""gpu-cluster-check.py passes on this tree, and each kind of drift fails.

Source mutations: a moved offset, a size, a changed work-ring offset, a
missing constant, another page, another alignment, two swapped entries of
the driver's allocation order, a dropped role-set entry and a loop that stops
one ring short. Fact mutations: two swapped objects, a changed object size,
another alignment and a non-empty BRN table.

Usage: tools/aurora-fwabi/gpu-cluster-check-tests.py [--mutation NAME]
"""
import argparse
import copy
import importlib.util
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/gpu-cluster-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)


def sub(path, old, new):
    def f(facts, src):
        if src[path].count(old) != 1:
            raise SystemExit(f'stale mutation: {path}: {old!r}')
        src[path] = src[path].replace(old, new)
    return f


def swap(name, i, j):
    def f(facts, src):
        l = facts['clusters'][name]
        if l[i] == l[j]:
            raise SystemExit('stale mutation: equal objects')
        l[i], l[j] = l[j], l[i]
    return f


def put(key, value):
    def f(facts, src):
        if facts['clusters'][key] == value:
            raise SystemExit(f'stale mutation: {key}')
        facts['clusters'][key] = value
    return f


def size(name):
    def f(facts, src):
        b = next(b for b in facts['builds'] if b['build'] == '25G76')
        b['chips']['G17P']['allocation_sizes'][facts['allocation_index'].index(name)] = '0x10000'
    return f


G18, M5, G17M5 = chk.G18, chk.M5, chk.G17M5
MUTATIONS = {
    'src-offset': sub(M5, 'NATIVE_SECONDARY_MAIN_BUNDLE_OFFSET: usize = 0x22a80', 'NATIVE_SECONDARY_MAIN_BUNDLE_OFFSET: usize = 0x22ac0'),
    'src-size': sub(G18, 'M5_25G76_PRIVATE_CLUSTER_SIZE: usize = 0x178000', 'M5_25G76_PRIVATE_CLUSTER_SIZE: usize = 0x17c000'),
    'src-fwctl': sub(G17M5, 'COMMON26_FWCTL_RING_OFFSET: usize = 0x40', 'COMMON26_FWCTL_RING_OFFSET: usize = 0x20'),
    'src-ring': sub(G17M5, '    0x10dc0, 0x16dc0,', '    0x10dc0, 0x16e00,'),
    'src-missing': sub(G18, 'const MAIN_CONTROL_RING: usize', 'const MAIN_CONTROL_RING_X: usize'),
    'src-page': sub(G17M5, 'ABI_ALLOCATION_PAGE: usize = 0x4000', 'ABI_ALLOCATION_PAGE: usize = 0x1000'),
    'src-align': sub(G18, 'round_up_usize(offset + size, 0x40)', 'round_up_usize(offset + size, 0x80)'),
    'src-order': sub(M5, 'sizes[3] = table[KX_BLOCK_E10]', 'sizes[3] = table[KX_BLOCK_68]'),
    'src-role-set': sub(G18, 'table[KX_BUFFER_79800], table[KX_RING_9000], table[KX_RING_4800],',
                        'table[KX_BUFFER_79800], table[KX_RING_4800], table[KX_RING_9000],'),
    'src-loop': sub(G17M5, 'while state <= WORK_CHANNEL_COUNT {\n        sizes[state]', 'while state < WORK_CHANNEL_COUNT {\n        sizes[state]'),
    'fact-order': swap('shared', 3, 4),
    'fact-role-set': swap('private', 21, 22),
    'fact-size': size('LOG_STATE'),
    'fact-align': put('align', '0x80'),
    'fact-brn': put('brn_table_size', '0x100'),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    a = ap.parse_args()
    facts, src = chk.load()
    facts = copy.deepcopy(facts)
    if a.mutation:
        MUTATIONS[a.mutation](facts, src)
    errs = chk.check(facts, src)
    print('\n'.join(errs))
    assert not errs, 'the cluster layout differs from the facts'
    print(f'PASS: {len(chk.BINDINGS)} constants')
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
