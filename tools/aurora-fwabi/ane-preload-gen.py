#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the H16 ANE preload identity rules against drivers/accel/ane/ane-h16-preload-facts.json.

Each fact entry (SoC, macOS build) is computed from the restore image: the
preload sizes, the TEXT range the bootloader fills (the environment
sections), the DATA patchbay block whose record values it fills, the DATA
range it rewrites (the tunables section) and the digest of TEXT || DATA with
those normalized to zero (ane_h16_preload_digest()). Default: print each
entry as the rule initializer. --check FILE compares every entry with the
rule of the same name in FILE (ane_h16_boot_data.h): every field and the
digest bytes must be equal.

Usage: tools/aurora-fwabi/ane-preload-gen.py [--facts JSON] [--check FILE]
"""
import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
# Sizes a rule takes when it names none (ane_h16_preload.h).
DEFAULT_TEXT, DEFAULT_DATA = 0xc0000, 0x2ac000
FIELDS = ('patchbay_start', 'patchbay_end', 'text_zero_start', 'text_zero_end', 'zero_start', 'zero_end',
          'text_size', 'data_size')


def load(path):
    facts = json.loads(Path(path).read_text())
    assert facts.get('kind') == 'ane-h16-preload', f"{path}: not an H16 preload facts file"
    out = []
    for e in facts['rules']:
        digest = bytes.fromhex(e['digest'])
        assert len(digest) == 32, f"{e['rule']}: digest is not 32 bytes"
        n = lambda x: int(x, 0)
        r = {'name': e['rule'], 'digest': digest,
             'patchbay_start': n(e['patchbay'][0]), 'patchbay_end': n(e['patchbay'][1]),
             'text_zero_start': n(e['text_zero'][0]), 'text_zero_end': n(e['text_zero'][1]),
             'zero_start': n(e['data_zero'][0]), 'zero_end': n(e['data_zero'][1]),
             'text_size': n(e['text_size']), 'data_size': n(e['data_size'])}
        assert r['patchbay_start'] + 8 < r['patchbay_end'] <= r['zero_start'] <= r['zero_end'] <= r['data_size'], \
            f"{r['name']}: DATA ranges out of order"
        assert r['text_zero_start'] <= r['text_zero_end'] <= r['text_size'], f"{r['name']}: TEXT range"
        out.append(r)
    return out


def emit(r):
    rows = [', '.join(f'0x{x:02x}' for x in r['digest'][i:i + 8]) for i in range(0, 32, 8)]
    body = [f"\t.{f} = {r[f]:#x}," for f in FIELDS
            if not (f == 'text_size' and r[f] == DEFAULT_TEXT or f == 'data_size' and r[f] == DEFAULT_DATA)]
    return '\n'.join([f"static const struct ane_h16_preload_rule {r['name']} = {{"] + body +
                     ['\t.digest = {'] + [f'\t\t{x},' for x in rows] + ['\t},', '};', ''])


def hand(src, name):
    """The fields of the rule initializer @name in @src."""
    m = re.search(rf'static const struct ane_h16_preload_rule {name} = \{{(.*?)\n\}};', src, re.S)
    assert m, f'{name}: no such rule'
    body = m[1]
    assert not re.search(r'\.cells\s*=', body), f'{name}: a computed rule names no cells'
    out = {}
    for f in FIELDS:
        v = re.search(rf'\.{f}\s*=\s*(0x[0-9a-fA-F]+|\d+)\s*,', body)
        out[f] = int(v[1], 0) if v else 0
    out['text_size'] = out['text_size'] or DEFAULT_TEXT
    out['data_size'] = out['data_size'] or DEFAULT_DATA
    d = re.search(r'\.digest\s*=\s*\{([^}]*)\}', body)
    assert d, f'{name}: no digest'
    out['digest'] = bytes(int(x, 16) for x in re.findall(r'0x([0-9a-fA-F]{2})', d[1]))
    return out


def check(rules, src):
    for r in rules:
        h = hand(src, r['name'])
        for f in FIELDS + ('digest',):
            show = lambda v: v.hex() if isinstance(v, bytes) else hex(v)
            assert h[f] == r[f], f"{r['name']}: {f} differs (driver {show(h[f])}, facts {show(r[f])})"
        print(f"{r['name']}: generated == hand (ranges, sizes, digest)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--facts', default=str(ROOT / 'drivers/accel/ane/ane-h16-preload-facts.json'))
    ap.add_argument('--check', metavar='FILE')
    a = ap.parse_args()
    rules = load(a.facts)
    if a.check:
        check(rules, Path(a.check).read_text())
    else:
        sys.stdout.write('\n'.join(emit(r) for r in rules))


if __name__ == '__main__':
    main()
