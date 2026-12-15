#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the GPU firmware loaded-image sizes in drivers/gpu/drm/asahi against
drivers/gpu/drm/asahi/gpu-fw-images.json.

A GPU firmware image (one role of one GPU, per silicon revision member) is a
list of segments: offset from the first segment and size. The driver's view
of it follows from that list:

  text_size     the first segment's size
  data_size     from the second segment's start to the end of the last
                (every segment after TEXT lands in `fw-data`)
  segment VAs   UPPER + each segment's offset (g16 FwLayout segment_vas;
                m3 Layout vas holds the first two)

A firmware the boot loader loads as two roles back to back (primary then
secondary) has the sums of both roles' text and data sizes.

Each binding names a driver block, either a constant (`const NAME`/`static
NAME`) or the block whose `name:` field is the given string, the build and
the images it describes. A block's own fields are compared; fields it takes
from `..BASE` are resolved from BASE in the same file. A field the block does
not carry is not compared.

--list prints every block under drivers/gpu/drm/asahi that carries a
text_size, and whether a binding covers it.

Usage: tools/aurora-fwabi/gpu-image-check.py [--facts JSON] [--check DIR] [--list DIR]
"""
import argparse
import json
import re
import sys
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ASAHI = ROOT / 'drivers/gpu/drm/asahi'
UPPER = 0xfffffc0000000000

# (file under drivers/gpu/drm/asahi, block, build, ((image, role, member), ...)).
# block: a constant name, or '"<name field>"'. Members a000 and b000 of most
# images are equal; the member named is the one the driver's comment names.
G16G_B = (('g16g', 0, 'b000'),)
G16S_B = (('g16s', 0, 'b000'),)
G16C_B = (('g16c', 0, 'b000'),)
G15S_B = (('g15s', 0, 'b000'),)
G15C_B = (('g15c', 0, 'b000'),)
G15G_C = (('g15g', 0, 'c000'),)
G17S = (('g17x', 0, 'a010'), ('g17x', 1, 'a010'))
G17C = (('g17x', 0, 'a000'), ('g17x', 1, 'a000'))
G17D = (('g17x', 0, 'a020'), ('g17x', 1, 'a020'))
G17G_T8142 = (('g17g', 0, 'c000'), ('g17g', 1, 'c010'))
G17P_B100 = (('g17p', 0, 'b100'), ('g17p', 1, 'b100'))
BINDINGS = [
    # g16 classic loaded-image layouts (FwLayout).
    ('g16/hw.rs', 'FW_25G83', '25G83', G16G_B),
    ('g16/hw.rs', 'FW_26B123', '26B123', G16G_B),
    ('g16/hw.rs', '"26B123 G15S"', '26B123', G15S_B),
    ('g16/hw.rs', '"26B123 G15C"', '26B123', G15C_B),
    ('g16/hw.rs', '"26B123 G15G"', '26B123', G15G_C),
    # m3 runtime layouts.
    ('m3/m3_firmware.rs', 'T6030_LAYOUT', '23H124', G15S_B),
    ('m3/m3_firmware.rs', 'T8122_LAYOUT', '23J220', G15G_C),
    ('m3/m3_firmware.rs', 'T8122_LAYOUT_26', '25G83', G15G_C),
    # Qualified builds (FirmwareBuild). The 14.8.x builds (23J30, 23J220) equal 14.7's (23H124).
    ('g15/hw.rs', '"macOS 14.7-14.8.x stub firmware (iBoot-10151.140.19.700.2)"', '23H124', G15S_B),
    ('g15/hw.rs', '"T6030 B0 RTKit-2419.140.12 (maintained 14.x handoff)"', '23H124', G15S_B),
    ('g15/hw.rs', '"cd05 firmware (14.7 boot chain)"', '23H124', G15S_B),
    ('g15/hw.rs', '"4118 firmware (14.7 boot chain)"', '23H124', G15S_B),
    ('g15/hw.rs', '"macOS 14.x G15S b000 firmware (RTKit-2419.140.12, boot-filled normalized)"', '23H124', G15S_B),
    ('g15/hw/t6031.rs', '"macOS 14.7 stub firmware (iBoot-10151.140.19.700.2), J516C"', '23H124', G15C_B),
    ('g15/hw/t6031.rs', '"macOS 14.8 stub firmware, J516C"', '23J220', G15C_B),
    ('g15/hw/t6031.rs', '"T6031 stub firmware, TEXT 125f0497 (seen with iBoot-10151.140.19.700.2), measured on J516C and J514C"', '23H124', G15C_B),
    ('g15/hw/t6031.rs', '"macOS 14.x G15C b000 firmware (RTKit-2419.140.12, boot-filled normalized)"', '23H124',
     G15C_B),
    ('g15/hw/t6034.rs', '"T6034 RTKit 2419.140.12 (J514M and J516M)"', '23H124', G15C_B),
    ('g15/hw/t6034.rs', '"macOS 14.x G15C b000 firmware (RTKit-2419.140.12, boot-filled normalized)"', '23H124',
     G15C_B),
    ('g16/hw.rs', '"Apple GFX 25G83 (normalized loaded image, boot-filled ranges)"', '25G83', G16G_B),
    ('g16/hw.rs', '"Apple GFX 25G83 (normalized loaded image)"', '25G83', G16G_B),
    ('g16/hw.rs', '"Apple GFX 25G83 (normalized loaded image, 8-core J713)"', '25G83', G16G_B),
    ('g16/hw.rs', '"Apple GFX 25G83 (normalized loaded image, 10-core J713)"', '25G83', G16G_B),
    ('g16/hw.rs', '"Apple GFX 25G83 (normalized loaded image, J773g)"', '25G83', G16G_B),
    ('g16/hw.rs', '"Apple GFX 25G83 (build b000, iBoot-filled ranges zeroed)"', '25G83', G16G_B),
    ('g16/hw.rs', '"Apple GFX 26B123 (build b000, iBoot-filled ranges zeroed)"', '26B123', G16G_B),
    ('hw/t6040.rs', '"Apple GFX 25G83 for T6040 (build b000, iBoot-filled ranges zeroed)"', '25G83', G16S_B),
    ('hw/t6040.rs', '"Apple GFX 25G83 for T6040 (normalized loaded image)"', '25G83', G16S_B),
    ('hw/t6040.rs', '"Apple GFX 25G83 for T6040 (normalized loaded image, alternate J616s fill)"', '25G83', G16S_B),
    ('hw/t6040.rs', '"Apple GFX 25G83 for T6040 (normalized loaded image, second alternate J616s fill)"', '25G83',
     G16S_B),
    ('hw/t6040.rs', '"Apple GFX 25G83 for T6040 (normalized loaded image, third alternate J616s fill)"', '25G83',
     G16S_B),
    ('hw/t6040.rs', '"Apple GFX 26B123 for T6040 (build b000, iBoot-filled ranges zeroed)"', '26B123', G16S_B),
    ('hw/t6040.rs', '"Apple GFX 26B123 for T6040 (normalized loaded image)"', '26B123', G16S_B),
    ('hw/t6041.rs', '"Apple GFX 26B123 for T6041 (build b000, iBoot-filled ranges zeroed)"', '26B123', G16C_B),
    ('hw/t6041.rs', '"Apple GFX 26B123 for T6041 (normalized loaded image)"', '26B123', G16C_B),
    ('hw/t6041.rs', '"Apple GFX 26B123 for T6041 (normalized loaded image, 32-core J616C)"', '26B123', G16C_B),
    ('hw/t6041.rs', '"Apple GFX 25F84 for T6041 (normalized loaded image)"', '25F84', G16C_B),
    ('hw/t6041.rs', '"Apple GFX 25G83 for T6041 (normalized loaded image, 32-core J616C)"', '25G83', G16C_B),
    ('hw/t6041.rs', '"Apple GFX 25G83 for T6041 (normalized loaded image, 40-core J614C)"', '25G83', G16C_B),
    ('hw/t6041.rs', '"Apple GFX 25G83 for T6041 (normalized loaded image, 40-core J616C)"', '25G83', G16C_B),
    ('hw/t6041.rs', '"Apple GFX 25G83 for T6041 (normalized loaded image, 40-core J575C)"', '25G83', G16C_B),
    ('hw/t6041.rs', '"Apple GFX 25G83 for T6041 (normalized loaded image, 40-core J614C, iBoot 27.2)"', '25G83',
     G16C_B),
    ('hw/t6050.rs', '"26B8125 for T6050 G17S, primary then secondary"', '26B8125', G17S),
    ('hw/t6050.rs', '"26B123 for T6050 G17S, primary then secondary"', '26B123', G17S),
    ('hw/t6050.rs', '"26A428 for T6050 G17S, primary then secondary"', '26A428', G17S),
    ('hw/t6050.rs', '"26C5035r for T6050 G17C, primary then secondary"', '26C5035r', G17C),
    ('hw/t6050.rs', '"26B8125 for T6050 G17C, primary then secondary"', '26B8125', G17C),
    ('hw/t6050.rs', '"26B123 for T6050 G17C, primary then secondary"', '26B123', G17C),
    ('hw/t6050.rs', '"26A428 for T6050 G17C, primary then secondary"', '26A428', G17C),
    ('hw/t6050.rs', '"26B123 for T6050, primary then secondary"', '26B123', G17D),
    ('hw/t6050.rs', '"26A428 for T6050, primary then secondary"', '26A428', G17D),
    ('hw/t8142.rs', '"26A428 for T8142 G17G, primary then secondary"', '26A428', G17G_T8142),
    ('hw/t8142.rs', '"26B123 for T8142 G17G, primary then secondary"', '26B123', G17G_T8142),
    ('hw/t8140.rs', '"25G83 for T8140 G17P, primary then secondary"', '25G83', G17P_B100),
    ('hw/t8140.rs', '"26B123 for T8140 G17P, primary then secondary"', '26B123', G17P_B100),
]

# Blocks with a text_size that describe no firmware image (measurements, test fixtures).
IGNORE = {
    ('fwid.rs', '"pinned"'),
    ('g15/identity/lookup.rs', 'line 223'),
}


def num(v):
    return int(v.replace('_', ''), 16) if isinstance(v, str) else v


def load(path, *, report=False):
    facts = json.loads(Path(path).read_text())
    assert facts.get('kind') == 'gpu-images', f"{path}: not a GPU image facts file"
    images = {}
    for e in facts['images']:
        segs = [(num(o), num(s)) for o, s in e['segments']]
        assert segs and segs[0][0] == 0 and all(s for _, s in segs), f'{e}: bad segments'
        assert all(a[0] + a[1] <= b[0] for a, b in zip(segs, segs[1:])), f'{e}: overlapping segments'
        for build in e['builds']:
            for member in e['members']:
                key = (build, e['image'], e.get('role', 0), member)
                assert key not in images, f'{key}: listed twice'
                images[key] = segs
    # The headerless nub uses UUID + TEXT size. These are image facts,
    # independent of which boards the driver can start.
    seen, covered = set(), set()
    for group in facts['nub_identities']:
        image = group['image']
        for build in group['builds']:
            assert (build, image) not in covered, f'{build} {image}: duplicate nub group'
            covered.add((build, image))
            members = {tag for b, img, role, tag in images if (b, img, role) == (build, image, 0)}
            assert members and members == set(group['members']), f'{build} {image}: wrong nub members'
            for tag, row in group['members'].items():
                key = (build, image, 0, tag)
                size = images[key][0][1]
                assert num(row['text_size']) == size, f'{key}: wrong nub TEXT size'
                uid = row['uuid']
                assert str(uuid.UUID(uid)).upper() == uid, f'{key}: malformed UUID'
                assert (build, uid) not in seen, f'{key}: duplicate nub UUID'
                seen.add((build, uid))
                assert 0 < num(row['gkts']) < size, f'{key}: GKTS outside TEXT'
                assert re.fullmatch('[0-9a-f]{64}', row['text_sha256']), f'{key}: malformed TEXT digest'
    for image in ('g14d', 'g15d', 'g15c'):
        for build in ('26B123', '26B131'):
            assert (build, image) in covered, f'{build} {image}: missing nub identities'
    if report:
        print(f'{len(seen)} nub identities: primary members and TEXT sizes match image segments')
    return images


def expect(images, build, parts):
    """The driver fields a binding's images give: text_size, data_size and (one image) the VAs."""
    segs = []
    for image, role, member in parts:
        s = images.get((build, image, role, member))
        if s is None:
            return None, f'no facts for {build} {image} role {role} {member}'
        segs.append(s)
    want = {
        'text_size': sum(s[0][1] for s in segs),
        'data_size': sum(s[-1][0] + s[-1][1] - s[1][0] if len(s) > 1 else 0 for s in segs),
    }
    if len(segs) == 1:
        want['segment_vas'] = [UPPER + o for o, _ in segs[0]]
        want['vas'] = [UPPER + o for o, _ in segs[0][:2]]
    return want, None


def value(expr):
    expr = expr.strip()
    if re.fullmatch(r'UPPER(\s*\+\s*0x[0-9a-fA-F_]+)?', expr):
        m = re.search(r'0x[0-9a-fA-F_]+', expr)
        return UPPER + (num(m[0]) if m else 0)
    if re.fullmatch(r'0x[0-9a-fA-F_]+', expr):
        return num(expr)
    if re.fullmatch(r'\d[\d_]*', expr):
        return int(expr.replace('_', ''))
    if re.fullmatch(r'[A-Z]\w*\.\w+', expr):
        return None  # another constant's field: not a hand copy
    raise ValueError(f'cannot evaluate {expr!r}')


def close(src, i):
    """Index after the brace that closes the one at src[i]."""
    depth = 0
    for j in range(i, len(src)):
        depth += {'{': 1, '}': -1}.get(src[j], 0)
        if depth == 0:
            return j + 1
    raise ValueError('unbalanced braces')


def top(body):
    """The block body with nested {...} groups removed (its own fields only)."""
    out, depth = [], 0
    for c in body:
        if c == '{':
            depth += 1
        elif c == '}':
            depth -= 1
        elif depth == 0:
            out.append(c)
    return ''.join(out)


def block(src, locator):
    """The body of the block a locator names, or None."""
    if locator.startswith('"'):
        found = list(re.finditer(r'\bname:\s*' + re.escape(locator) + r'\s*,', src))
        if len(found) != 1:
            return None
        m = found[0]
        depth, i = 0, m.start()
        while i > 0:
            i -= 1
            if src[i] == '}':
                depth += 1
            elif src[i] == '{':
                if depth == 0:
                    break
                depth -= 1
    else:
        m = re.search(rf'\b(?:const|static) {re.escape(locator)}: [^=]+= [\w:]+ \{{', src)
        if not m:
            return None
        i = m.end() - 1
    return src[i + 1:close(src, i) - 1]


def fields(src, locator, seen=()):
    body = block(src, locator)
    if body is None:
        return None
    own = top(body)
    out = {}
    m = re.search(r'^\s*\.\.(\w+)\s*$', own, re.M)
    if m and m[1] not in seen:
        base = fields(src, m[1], seen + (locator,))
        if base is None:
            raise ValueError(f'{locator}: base {m[1]} not found')
        out.update(base)
    for name in ('text_size', 'data_size'):
        f = re.search(rf'^\s*{name}:\s*([^,\n]+),', own, re.M)
        if f and value(f[1]) is not None:
            out[name] = value(f[1])
        elif f:
            out.pop(name, None)
    for name in ('segment_vas', 'vas'):
        f = re.search(rf'^\s*{name}:\s*&?\[([^\]]*)\],', own, re.M)
        if f:
            out[name] = [value(x) for x in f[1].split(',') if x.strip()]
    return out


def check(images, root):
    errors, n = [], 0
    for path, locator, build, parts in BINDINGS:
        have = fields((root / path).read_text(), locator)
        if have is None:
            errors.append(f'{path}: {locator} not found')
            continue
        want, err = expect(images, build, parts)
        if err:
            errors.append(f'{path}: {locator}: {err}')
            continue
        compared = [k for k in have if k in want]
        if 'text_size' not in compared:
            errors.append(f'{path}: {locator}: no text_size')
            continue
        for k in compared:
            n += 1
            if have[k] != want[k]:
                show = (lambda v: [hex(x) for x in v]) if isinstance(want[k], list) else hex
                errors.append(f'{path}: {locator} {k} = {show(have[k])} != {build} image facts {show(want[k])}')
    return errors, n


def sites(root):
    """Every block with its own literal text_size: (path, locators, line of the text_size)."""
    out = []
    for p in sorted(root.rglob('*.rs')):
        src = p.read_text()
        # A size taken from another constant (LAYOUT.text_size) or computed is not a hand copy.
        for m in re.finditer(r'^\s*text_size:\s*(?:0x[0-9a-fA-F_]+|\d[\d_]*),', src, re.M):
            depth, i = 0, m.start()
            while i > 0:
                i -= 1
                if src[i] == '}':
                    depth += 1
                elif src[i] == '{':
                    if depth == 0:
                        break
                    depth -= 1
            body = src[i + 1:close(src, i) - 1]
            own = top(body)
            name = re.search(r'^\s*name:\s*("[^"]*")\s*,', own, re.M)
            head = re.search(r'\b(?:const|static) (\w+): [^=\n]+= [\w:]+ \{$', src[:i + 1].rsplit('\n', 1)[-1])
            locators = [x for x in (head and head[1], name and name[1]) if x] or \
                [f'line {src.count(chr(10), 0, m.start()) + 1}']
            line = src.count('\n', 0, m.start() + m[0].index('text_size')) + 1
            out.append((str(p.relative_to(root)), locators, line))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--facts', default=ASAHI / 'gpu-fw-images.json')
    ap.add_argument('--check', metavar='DIR')
    ap.add_argument('--list', metavar='DIR')
    a = ap.parse_args()
    images = load(a.facts, report=not a.list)
    if a.list:
        bound = {(p, l) for p, l, *_ in BINDINGS}
        unbound = 0
        for p, ls, _ in sites(Path(a.list)):
            state = 'bound' if any((p, l) in bound for l in ls) else \
                'ignored' if any((p, l) in IGNORE for l in ls) else 'UNBOUND'
            unbound += state == 'UNBOUND'
            print(f'{state:8} {p}: {ls[-1]}')
        return 1 if unbound else 0
    errors, n = check(images, Path(a.check or ASAHI))
    for e in errors:
        print('MISMATCH', e)
    print(f'{len(BINDINGS) - len({e.split(":")[1] for e in errors})}/{len(BINDINGS)} blocks, '
          f'{n} fields: driver image sizes {"differ from" if errors else "equal"} the image facts')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
