#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the ANE staged-loader image pins against the computed facts.

drivers/accel/ane/ane_fw_validate.h pins the ANE images a 13.5 boot stub
preloads (selene for T6020/T6021/T6022, bia for T8112): payload size and
SHA-256, the Mach-O header, both segments, the five __rtk_patch record
addresses and the ASC tunables block address. ane-legacy-facts.json holds
the same fields computed from the restore image. Each pinned struct must
equal the facts row of its image (the request_firmware() name) and build,
and the header's ANE_FW_NCMDS / ANE_FW_SIZEOF_CMDS / ANE_FW_FLAGS must equal
every pinned row.

Usage: tools/aurora-fwabi/ane-pin-check.py [--root DIR]
"""
import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HEADER = 'drivers/accel/ane/ane_fw_validate.h'
FACTS = 'drivers/accel/ane/ane-legacy-facts.json'

INT = r'(0[xX][0-9a-fA-F]+|[1-9]\d*|0)[uU]?'


def strip_comments(text):
    return re.sub(r'/\*.*?\*/|//[^\n]*', ' ', text, flags=re.S)


def ints(body):
    """Integer literals of a brace body, which must hold nothing else."""
    items = [x.strip() for x in body.split(',')]
    if items and items[-1] == '':
        items.pop()
    out = []
    for x in items:
        m = re.fullmatch(INT, x)
        if not m:
            raise ValueError(f'{x!r} is not an integer literal')
        out.append(int(m[1], 0))
    return out


def field(body, name):
    m = re.search(rf'\.{name}\s*=\s*', body)
    if not m:
        raise ValueError(f'no .{name}')
    rest = body[m.end():]
    if rest.startswith('{'):
        depth = 0
        for i, c in enumerate(rest):
            depth += c == '{'
            depth -= c == '}'
            if depth == 0:
                return rest[1:i]
        raise ValueError(f'.{name}: unbalanced braces')
    return rest.split(',', 1)[0].strip()


def pins(text):
    """name -> pinned image fields, from the 'static const struct ane_fw_image' definitions."""
    text = strip_comments(text)
    defs = dict(re.findall(r'^#define\s+(\w+)\s+"([^"]*)"', text, re.M))
    nums = {k: int(v, 0) for k, v in re.findall(rf'^#define\s+(ANE_FW_\w+)\s+{INT}\s*$', text, re.M)}
    out = {}
    for m in re.finditer(r'static const struct ane_fw_image (\w+)\s*=\s*\{', text):
        depth, i = 0, m.end() - 1
        for j in range(i, len(text)):
            depth += text[j] == '{'
            depth -= text[j] == '}'
            if depth == 0:
                break
        body = text[i + 1:j]
        name = field(body, 'name')
        path = defs.get(name, name.strip('"'))
        segs = []
        for s in re.finditer(r'\{([^{}]*)\}', field(body, 'segs')):
            *vals, label = [x.strip() for x in s[1].split(',')]
            segs.append([label.strip('"')] + ints(','.join(vals)))
        out[m[1]] = {'image': path.rsplit('/', 1)[-1].removesuffix('.macho'),
                     'sha256': bytes(ints(field(body, 'sha256'))).hex(),
                     'size': ints(field(body, 'size'))[0], 'segs': segs,
                     'rtk_patches': ints(field(body, 'rtk_vm')),
                     'tunables': ints(field(body, 'tunables_vm'))[0]}
    return out, nums


def row_values(r):
    return {'image': r['image'], 'sha256': r['sha256'], 'size': int(r['size'], 16),
            'segs': [[s[0]] + [int(x, 16) for x in s[1:]] for s in r['segs']],
            'rtk_patches': [int(x, 16) for x in r['rtk_patches']], 'tunables': int(r['tunables'], 16)}


def check(root):
    """(errors, {pinned struct: 'image build'})"""
    errors, bound = [], {}
    facts = json.loads((root / FACTS).read_text())
    if facts.get('kind') != 'ane-legacy':
        return [f'{FACTS}: kind is not ane-legacy'], bound
    try:
        have, nums = pins((root / HEADER).read_text())
    except ValueError as e:
        return [f'{HEADER}: {e}'], bound
    if not have:
        errors.append(f'{HEADER}: no pinned images')
    for name, pin in sorted(have.items()):
        rows = [r for r in facts['images'] if r['image'] == pin['image']]
        if not rows:
            errors.append(f'{name}: image {pin["image"]} has no facts row')
            continue
        match = [r for r in rows if row_values(r) == pin]
        if not match:
            r = rows[0]
            diff = [k for k, v in row_values(r).items() if pin[k] != v]
            errors.append(f'{name}: differs from {pin["image"]} {r["build"]} in {diff}')
            continue
        r = match[0]
        for key, want in (('ANE_FW_NCMDS', r['ncmds']), ('ANE_FW_SIZEOF_CMDS', int(r['sizeofcmds'], 16)),
                          ('ANE_FW_FLAGS', int(r['flags'], 16)), ('ANE_FW_NSEGS', len(r['segs'])),
                          ('ANE_FW_RTK_PATCHES', len(r['rtk_patches']))):
            if nums.get(key) != want:
                errors.append(f'{name}: {key} = {nums.get(key)}, {r["image"]} {r["build"]} has {want}')
        bound[name] = f'{r["image"]} {r["build"]}'
    return errors, bound


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', type=Path, default=ROOT)
    a = ap.parse_args()
    errors, bound = check(a.root)
    for e in errors:
        print('MISMATCH', e)
    for name, what in sorted(bound.items()):
        print(f'{name} = {what}')
    print(f'{len(bound)} pinned ANE images equal their computed facts, {len(errors)} mismatches')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
