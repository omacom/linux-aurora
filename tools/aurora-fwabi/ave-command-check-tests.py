#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The macOS 27 AVE command layouts must match the commands the macOS driver builds.

Control: tools/aurora-fwabi/ave-command-check.py passes on this tree. Each
mutation changes one driver offset, size or fact, a build's
AVE_LAYOUT_26A428_FIELDS arguments or a store width in ave-writer.c, and
must fail.

Usage: tools/aurora-fwabi/ave-command-check-tests.py [--mutation NAME]
"""
import argparse
import importlib.util
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/ave-command-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)
MACRO = '#define AVE_LAYOUT_26A428_FIELDS'


def swap(old, new, nth=0):
    """Replace the nth `old` at or after the field list of the macOS 27 layouts."""
    def apply(facts, text):
        at = text.index(MACRO)
        for _ in range(nth + 1):
            at = text.find(old, at + 1)
            if at < 0:
                raise SystemExit(f'stale mutation: {old}')
        return text[:at] + new + text[at + len(old):]
    return apply


def drop(build, key, off):
    def apply(facts, text):
        w = facts['builds'][build][key]['words']
        keep = [x for x in w if x[0] != off]
        if len(keep) == len(w):
            raise SystemExit(f'stale mutation: no word {off}')
        facts['builds'][build][key]['words'] = keep
        return text
    return apply


def add(build, key, word):
    def apply(facts, text):
        facts['builds'][build][key]['words'].append(word)
        return text
    return apply


def shift(build, key, start, by):
    """Every word from `start` on moves: what a firmware that inserts a field does."""
    def apply(facts, text):
        for w in facts['builds'][build][key]['words']:
            if int(w[0], 16) >= start:
                w[0] = hex(int(w[0], 16) + by)
        return text
    return apply


def size(build, key, new):
    def apply(facts, text):
        facts['builds'][build][key]['size'] = new
        return text
    return apply


def width(build, key, off, w):
    def apply(facts, text):
        entry = facts['builds'][build][key]
        hit = [x for x in entry['words'] if x[0] == off]
        assert len(hit) == 1, f'no {off} in {build} {key}'
        hit[0][1:] = [w]
        return text
    return apply


# ave-writer.c changes: (old, new).
WRITER_MUTATIONS = {
    'store-wider': ('ave_put32(cmd, l->refs_count, p->refs);', 'ave_put64(cmd, l->refs_count, p->refs);'),
}


MUTATIONS = {
    'avc-start-bytes': swap('{ 0x3b40, 0x6df8 }', '{ 0x3b48, 0x6df8 }'),
    'hevc-start-bytes': swap('{ 0x13ee0, 0x78b8 }', '{ 0x13ee8, 0x78b8 }'),
    'avc-process-bytes': swap('{ 0x3b40, 0x6e08 }', '{ 0x3b40, 0x6df8 }'),
    'hevc-process-bytes': swap('{ 0x13ee0, 0x78c8 }', '{ 0x13ee0, 0x78b8 }'),
    'header': swap('.header = AVE_SURFACE(0x48,', '.header = AVE_SURFACE(0x40,'),
    'coded-count': swap('.slots_count = 0x918', '.slots_count = 0x90c'),
    'tile': swap('AVE_SURFACE(0x1e18,', 'AVE_SURFACE(0x1e3c,', 1),
    'bitrate': swap('.bitrate = 0x3618', '.bitrate = 0x3604'),
    'avc-profile': swap('.profile_idc = 0x3a98', '.profile_idc = 0x3a96'),
    'hevc-width': swap('.hevc_width = 0x66b8', '.hevc_width = 0x66ba'),
    'hevc-cq': swap('.hevc_cq_copy = 0xbefc', '.hevc_cq_copy = 0xbf02'),
    'picture-y': swap('.y = 0x57c0', '.y = 0x57bc'),
    'picture-slot': swap('.slot = 0x5f60', '.slot = 0x5f58'),
    'past-the-end': swap('.slot = 0x57b8', '.slot = 0x6df8'),
    'picture-block': swap('.first_frame = 0x1568', '.first_frame = 0x1570'),
    'word-gone': drop('26B123', 'HEVC Start', '0x66b8'),
    'start-moved': shift('26A428', 'AVC Start', 0x35e8, 0xc),
    'process-moved': shift('26B123', 'AVC Process', 0x57b8, 0xc),
    'fact-size': size('26A428', 'HEVC Start', '0x13ee4'),
    'open-found': add('26A428', 'AVC Start', ['0x3248', 4]),
    'layout-gone': swap('ave_layout_26b123 = {', 'ave_layout_26b124 = {'),
    'rate-copy-zero': swap('AVE_LAYOUT_26A428_FIELDS(0x320c, 0xce4, 0)', 'AVE_LAYOUT_26A428_FIELDS(0, 0, 0)'),
    'dyn-rc-off': swap('AVE_LAYOUT_26A428_FIELDS(0, 0, 1)', 'AVE_LAYOUT_26A428_FIELDS(0, 0, 0)'),
    'refs-count-narrow': width('26A428', 'AVC Start', '0x94', 1),
    'narrow-stale': width('26A428', 'AVC Start', '0x3234', 4),
    'open-past-end': swap('.codec = 0x3248', '.codec = 0x3b3f'),
    'dyn-rc-field': swap('.force_type = (dyn_rc) ? 0x29d8 : 0', '.force_type = (dyn_rc) ? 0x29dc : 0'),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(MUTATIONS | WRITER_MUTATIONS))
    args = ap.parse_args()
    facts = json.loads((ROOT / chk.FACTS).read_text())
    text = (ROOT / chk.LAYOUT).read_text()
    writer = (ROOT / chk.WRITER).read_text()
    if args.mutation in WRITER_MUTATIONS:
        old, new = WRITER_MUTATIONS[args.mutation]
        assert writer.count(old) == 1, f'mutation {args.mutation} did not apply'
        writer = writer.replace(old, new)
    elif args.mutation:
        text = MUTATIONS[args.mutation](facts, text)
    n = chk.check(facts, text, writer)
    assert n == 477, f'{n} sizes and offsets, not 477'
    print(f'PASS: {n} sizes and offsets')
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
