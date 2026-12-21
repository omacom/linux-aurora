#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the G17 table-model firmware structs against the builder facts.

The 25G83 and 26B123 init-data encoders in drivers/gpu/drm/asahi/g17/fw/initdata/
build some firmware objects as #[repr(C)] Rust structs, or as byte arrays filled
from a legacy struct. drivers/gpu/drm/asahi/gpu-initdata-fields.json lists, per
build and object, the fields the macOS builder stores, the array starts, and the
offsets it hands to a callee that fills them. This check computes each struct's
layout from its Rust definition (repr(C) or repr(C, packed); u8..u64, arrays,
nested structs) and proves:

  LAYOUTS      every scalar field of the struct, u8 included (the first element of
               each array: arrays are written in loops and the facts carry the
               array start; a u8 array is an opaque byte run and is not checked,
               since the driver uses it only to fill space up to the next field,
               whose offset is checked)
               is, in the build's object at the struct's base (HwData25G83 and
               AuxPerfTable in the G16X 25G83 hardware data; RegisterTable at +0x640
               of the 26A428 and 26B123 hardware data):
                 start      a builder field, array start or callee-filled offset
                 inside     (unk_* fields only) inside bytes the builder stores
                 callee     inside a struct- or array-typed field that starts at
                            a callee-filled offset
                 unwritten  listed: the driver writes zero and the builder never
                            stores there (fails if the facts start to cover it)
                 not built  listed with its reason (fails if a builder field
                            starts there)
               Any other field fails.
  PREFIX       RegionCPrefix::init copies the legacy region C below +0x38
               unmoved and the rest four bytes up, and writes three words. Every
               legacy (25G83, 25G76) region C scalar field must land on a field of
               the same size in each G18G build's region C, except the listed
               fields the G18G builder no longer stores; each written word must be
               a G18G builder field.

  OFFSETS      the hand-written offsets of v25g83.rs that name one field of the
               G16X 25G83 hardware data or power configuration are where that
               builder stores the field, or hands it to a callee.

  STARTUP      the 26B123 G16X hardware configuration ID and power-state
               fields, including which words differ after the chip overrides.
               The two limiter indices must agree with the relative performance
               tables. The check does not qualify the controller tuning.

Usage: tools/aurora-fwabi/gpu-struct-layout-check.py [--facts JSON] [--root DIR]
"""
import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
FACTS = 'drivers/gpu/drm/asahi/gpu-initdata-fields.json'
FW = 'drivers/gpu/drm/asahi/g17/fw'
V25G83 = 'g17/fw/initdata/v25g83.rs'
V26B123 = 'g17/fw/initdata/v26b123.rs'
STARTUP = 'g17/initdata/v26b123.rs'
SCALARS = {'u8': 1, 'u16': 2, 'u32': 4, 'u64': 8, 'i32': 4, 'i64': 8}

# (struct, source file under drivers/gpu/drm/asahi, build, GPU, object, base: int or (struct, field)).
LAYOUTS = [
    ('HwData25G83', V25G83, '25G83', 'G16X', 'hw_data', 0),
    ('AuxPerfTable', V25G83, '25G83', 'G16X', 'hw_data', ('HwData25G83', 'cs_perf')),
    ('AuxPerfTable', V25G83, '25G83', 'G16X', 'hw_data', ('HwData25G83', 'afr_perf')),
    # HwData26B123::init copies the table to +0x640; the G18G builder fills it in a loop (array starts)
    ('RegisterTable', V26B123, '26A428', 'G18G', 'hw_data', 0x640),
    ('RegisterTable', V26B123, '26B123', 'G18G', 'hw_data', 0x640),
]
# struct -> {field path: reason}; a path ends in '[0].' for array elements.
UNWRITTEN = {
    'HwData25G83': {'register_map[0].unk_24': 'RegisterMapEntry::unk_24, zero in every slot'},
    'RegisterTable': {'entries[0].unk_24': 'RegisterMapEntry::unk_24, zero in every slot'},
}
# struct -> {field path: reason}: no builder field starts there.
NOT_BUILT = {}
# (constant of v25g83.rs, object of the G16X 25G83 builder, width the driver writes, mode): 'field' = a builder
# field starts there and covers the width, 'callee' = the builder hands that address to a callee that fills it.
V25G83_OFFSETS = [
    ('QOS_POINTER', 'hw_data', 8, 'field'),
    ('COMPLETION_DESCRIPTORS', 'hw_data', 0, 'callee'),
    ('CONFIG_STATUS_POINTER', 'policy', 8, 'field'),
    ('AON_POINTER', 'policy', 8, 'field'),
    ('POWER_SCALE_OFFSET', 'policy', 4, 'field'),
    ('ENTROPY', 'policy', 4, 'field'),
    ('LEAKAGE_OFFSET', 'policy', 4, 'field'),
]

PREFIX_FN = 'init'
PREFIX_STRUCT = 'RegionCPrefix'
LEGACY = ('25G83', '25G76')
G18G = ('26A428', '26B123')
# legacy region C offset -> reason: legacy scalar fields the G18G builder no longer stores.
PREFIX_DROPPED = {
    0x26c: 'G18G stores one qword at +0x268 where the legacy builder stored +0x264 and +0x26c',
    0x4b4: 'G18G stores one qword at +0x4b0 where the legacy builder stored +0x4ac and +0x4b4',
}

BINDINGS = sorted({(f, s) for s, f, *_ in LAYOUTS} | {(V25G83, o[0]) for o in V25G83_OFFSETS} | {(V26B123, PREFIX_STRUCT)})


def int0(s):
    return int(s.replace('_', ''), 0)


class Layouts:
    """repr(C) layouts of the structs in the G17 firmware sources."""

    def __init__(self, text):
        self.consts = {}
        for m in re.finditer(r'const (\w+): usize = (0x[0-9a-fA-F_]+|\d[\d_]*);', text):
            self.consts.setdefault(m[1], int0(m[2]))
        self.structs, self.packed = {}, set()
        for m in re.finditer(r'#\[repr\(C(, packed)?\)\]\s*pub\(crate\) struct (\w+) \{(.*?)\n\}', text, re.S):
            if m[2] in self.structs:
                continue
            self.structs[m[2]] = re.findall(r'^\s*pub\(crate\) (\w+): ([^,\n]+),', m[3], re.M)
            if m[1]:
                self.packed.add(m[2])
        self.cache = {}

    def type(self, t):
        """(size, align) of a field type."""
        t = t.strip()
        if t in SCALARS:
            return SCALARS[t], SCALARS[t]
        a = re.fullmatch(r'\[(.+); (\w+)\]', t)
        if a:
            n = int0(a[2]) if a[2][0].isdigit() else self.consts[a[2]]
            size, align = self.type(a[1])
            return size * n, align
        if t in self.structs:
            size, align, _ = self.layout(t)
            return size, align
        raise KeyError(f'unknown field type {t}')

    def layout(self, name):
        """(size, align, [(field, type, offset, size)])."""
        if name not in self.cache:
            off, align, out = 0, 1, []
            for f, t in self.structs[name]:
                size, a = self.type(t)
                if name in self.packed:
                    a = 1
                off = -(-off // a) * a
                out.append((f, t.strip(), off, size))
                off += size
                align = max(align, a)
            self.cache[name] = (-(-off // align) * align, align, out)
        return self.cache[name]

    def offset(self, name, field):
        return next(o for f, _, o, _ in self.layout(name)[2] if f == field)

    def scalars(self, name, base=0, pre=''):
        """[(path, offset, width, group)]: each scalar field (first element of arrays); group is
        (offset, size) of the outermost struct- or array-typed field holding it, or None."""
        out = []
        for f, t, o, size in self.layout(name)[2]:
            inner, array = t, False
            while (a := re.fullmatch(r'\[(.+); (\w+)\]', inner)):
                inner, array = a[1].strip(), True
            if inner in self.structs:
                path = pre + f + ('[0].' if array else '.')
                out += [(p, q, w, (base + o, size)) for p, q, w, _ in self.scalars(inner, base + o, path)]
            elif inner in SCALARS and not (array and inner == 'u8'):
                out.append((pre + f, base + o, SCALARS[inner], (base + o, size) if array else None))
        return out


def layouts(root, own):
    """Layouts with names resolved in own's file first, then g17/fw/initdata.rs, then the other
    G17 firmware sources (the first definition of a name wins)."""
    asahi = root / 'drivers/gpu/drm/asahi'
    order = [asahi / own, asahi / 'g17/fw/initdata.rs']
    order += [p for p in sorted((root / FW).rglob('*.rs')) if p not in order]
    return Layouts('\n'.join(p.read_text() for p in order))


def fields(obj):
    return [(int(o, 16), z) for o, z in obj['fields']]


def starts(obj):
    s = {o for o, _ in fields(obj)}
    s |= {int(a[0], 16) if isinstance(a, list) else int(a, 16) for a in obj.get('arrays', [])}
    return s | {int(r, 16) for r in obj.get('refs', [])}


def covered(F, off, width):
    return all(any(o <= b < o + z for o, z in F) for b in range(off, off + width))


def find(facts, build, gpu):
    return next((x for x in facts['builds'] if (x['build'], x['gpu']) == (build, gpu)), None)


def check_layout(lay, facts, struct, build, gpu, objname, base, errs):
    b = find(facts, build, gpu)
    if b is None:
        return errs.append(f'{struct}: no {build} {gpu} build in the facts')
    obj = b['hw_objects'][objname]
    F, S, refs = fields(obj), starts(obj), {int(r, 16) for r in obj.get('refs', [])}
    if isinstance(base, tuple):
        base = lay.offset(*base)
    unw, nb = UNWRITTEN.get(struct, {}), NOT_BUILT.get(struct, {})
    where = f'{struct} at {objname}+{base:#x} ({build} {gpu})'
    n = 0
    for path, off, width, group in lay.scalars(struct, base):
        n += 1
        if path in unw:
            if covered(F, off, width) or off in S:
                errs.append(f'{where}: {path} +{off:#x} is listed as unwritten, but the builder now stores there')
        elif path in nb:
            if off in S:
                errs.append(f'{where}: {path} +{off:#x} is listed as not built, but a builder field starts there')
        elif off in S or any(z == 16 and off in (o, o + 8) and width <= 8 for o, z in F):
            pass
        elif path.rsplit('.', 1)[-1].startswith('unk_') and covered(F, off, width):
            pass
        elif group and group[0] in refs:
            pass
        else:
            errs.append(f'{where}: {path} +{off:#x} ({width} bytes) is not a field the builder stores')
    for path in list(unw) + list(nb):
        if path not in {p for p, _, _, _ in lay.scalars(struct, base)}:
            errs.append(f'{where}: listed field {path} is not in the struct')
    return n


def prefix_moves(text):
    """(copies [(dst, src_start, src_end)], words [offset]) of RegionCPrefix::init, or None."""
    m = re.search(r'impl ' + PREFIX_STRUCT + r' \{.*?\n\}', text, re.S)
    if not m:
        return None
    body = m.group(0)
    copies = [(int0(a or '0'), int0(c or '0'), int0(d)) for a, c, d in re.findall(
        r'self\.0\[(0x[0-9a-fA-F_]+)?\.\.(?:0x[0-9a-fA-F_]+)?\]\.copy_from_slice\(&old\[(0x[0-9a-fA-F_]+)?\.\.(0x[0-9a-fA-F_]+)\]\)',
        body)]
    words = [int0(a) for a in re.findall(r'self\.0\[(0x[0-9a-fA-F_]+)\.\.(?:0x[0-9a-fA-F_]+)\]\.copy_from_slice\(&\w+\.to_le_bytes\(\)\)', body)]
    words += [int0(a) for a in re.findall(r'self\.0\[(0x[0-9a-fA-F_]+)\.\.(?:0x[0-9a-fA-F_]+)\]\.copy_from_slice\(&\d+u32\.to_le_bytes\(\)\)', body)]
    return copies, sorted(set(words))


def check_prefix(text, facts, errs):
    moves = prefix_moves(text)
    if not moves or not moves[0] or not moves[1]:
        return errs.append(f'{PREFIX_STRUCT}::{PREFIX_FN}: copies or written words not found in {V26B123}')
    copies, words = moves
    builds = {b['build']: b for b in facts['builds'] if 'region_c' in b['hw_objects']}
    n = 0
    for old in LEGACY:
        src = fields(builds[old]['hw_objects']['region_c'])
        for new in G18G:
            dst = fields(builds[new]['hw_objects']['region_c'])
            for o, z in src:
                if z > 8:
                    continue
                to = next((d + o - a for d, a, e in copies if a <= o and o + z <= e), None)
                if to is None:
                    continue
                n += 1
                hit = (to, z) in dst
                if o in PREFIX_DROPPED:
                    if hit:
                        errs.append(f'{PREFIX_STRUCT}: legacy +{o:#x} is listed as dropped, but {new} stores it at +{to:#x}')
                elif not hit:
                    errs.append(f'{PREFIX_STRUCT}: {old} region C +{o:#x} ({z} bytes) moves to +{to:#x}, '
                                f'not a {new} builder field of that size')
            for w in words:
                if w not in {o for o, _ in dst}:
                    errs.append(f'{PREFIX_STRUCT}: writes +{w:#x}, not a {new} region C builder field')
    return n


def check_offsets(text, facts, errs):
    b = find(facts, '25G83', 'G16X')
    if b is None:
        return errs.append(f'{V25G83}: no 25G83 G16X build in the facts')
    for name, objname, width, mode in V25G83_OFFSETS:
        m = re.search(r'\bconst ' + name + r': usize = (0x[0-9a-fA-F_]+);', text)
        if not m:
            errs.append(f'{V25G83}: {name}: not an integer usize constant')
            continue
        off, obj = int0(m[1]), b['hw_objects'][objname]
        F = fields(obj)
        if mode == 'callee':
            ok = off in {int(r, 16) for r in obj['refs']}
        else:
            ok = off in {o for o, _ in F} and covered(F, off, width)
        if not ok:
            errs.append(f'{V25G83}: {name} = {off:#x} ({mode}) is not where the 25G83 G16X builder writes {objname}')


def startup_words(text, pattern, label):
    """Read one array of (offset, u32) pairs. Never skip an unparsed entry."""
    matches = re.findall(pattern, text, re.S)
    if len(matches) != 1:
        raise ValueError(f'{label}: expected one startup array, found {len(matches)}')
    words = {}
    pair = re.compile(r'\s*\(\s*(\w+)\s*,\s*(\w+)\s*\)\s*(?:,|$)')
    rest = matches[0].strip()
    while rest:
        m = pair.match(rest)
        if not m:
            raise ValueError(f'{label}: unrecognized startup entry')
        off = int0(m[1])
        if off in words or off % 4:
            raise ValueError(f'{label}: duplicate or unaligned offset {off:#x}')
        words[off] = m[2] if m[2] == 'max_power_mw' else int0(m[2])
        rest = rest[m.end():]
    return words


def check_startup(asahi, text, facts, errs):
    def source(src):
        return re.sub(r'//[^\n]*|/\*.*?\*/', '', src, flags=re.S)

    def require(src, call, label):
        if ''.join(src.split()).count(''.join(call.split())) != 1:
            errs.append(f'{label}: expected one use of {call}')

    def defaults(name, arg):
        body, = re.findall(rf'impl {name} \{{(.*?)\n\}}', text, re.S)
        require(body, f'override_words(&mut self.0, {arg})', name)
        return startup_words(body, r'for \(offset, value\) in \[(.*?)\]', name)

    try:
        if (facts['build'], facts['gpu']) != ('26B123', 'G16X'):
            raise ValueError('wrong build or GPU')
        text = source(text)
        init = source((asahi / STARTUP).read_text())
        require(init, 'overrides: soc.hardware_words,', STARTUP)
        require(init, 'state.init(max_power_mw, soc.power_state_words)', STARTUP)
        config = int0(facts['config_offset'])
        fields = facts['power_fields']
        offsets = [int0(o) for group in fields.values() for o in group]
        enable, target = map(int0, fields['target'][:2])
        variant = [int0(o) for o in facts['variant_fields']]
        hw = defaults('HardwareData', 'pointers.overrides')
        power = defaults('PowerState', 'overrides')
        if sorted(power) != sorted(offsets):
            errs.append('PowerState: startup offsets differ from G16X 26B123')
        if power.get(enable) != 1:
            errs.append(f'PowerState: target disabled at {enable:#x}')
        if [o for o, v in power.items() if v == 'max_power_mw'] != [target]:
            errs.append(f'PowerState: expected the power limit at {target:#x}')
        # The map includes the off state. The limiter names the highest two
        # logical indices in hundredths of a state.
        states = Layouts(source((asahi / 'g17/fw/initdata.rs').read_text())).consts['PERF_STATES']
        if states < 2:
            raise ValueError('expected at least two performance states')
        require(text, f'relative_words: Option<([u32; {states}], [u32; {states}])>', 'HardwareArgs')
        require(text, f'''for index in 0..{states} {{
            self.word32(0x19e4 + index * 4, relative_a[index]);
            self.word32(0x1a24 + index * 4, relative_b[index]);
        }}''', 'HardwareData')
        _, _, _, upper, lower = map(int0, fields['limiter'])
        for off, index in ((upper, states - 1), (lower, states - 2)):
            if power.get(off) != index * 100:
                errs.append(f'PowerState: expected limiter index {index} at {off:#x}')
        # HardwareData and PowerState supply the G16C defaults.
        for path, gpu, hw_slots, power_slots in [('hw/t6040.rs', 'g16s', [config], variant),
                                                 ('hw/t6041.rs', 'g16c', [], [])]:
            src = source((asahi / path).read_text())
            require(src, 'v26b123: Some(&CHIP_26B123)', path)
            chip, = re.findall(r'const CHIP_26B123: v26b123::Chip = v26b123::Chip \{(.*?)\n\};', src, re.S)
            overrides = startup_words(chip, r'hardware_words: &\[(.*?)\]', path)
            changes = startup_words(chip, r'power_state_words: &\[(.*?)\]', path)
            if (config not in hw or sorted(overrides) != hw_slots
                    or (hw | overrides).get(config) != facts['config_ids'][gpu]):
                errs.append(f'{path}: wrong G16X configuration ID or location at {config:#x}')
            if sorted(changes) != sorted(power_slots):
                errs.append(f'{path}: wrong G16X power-state override locations')
            for off, value in changes.items():
                if (off not in power or off in (enable, target, upper, lower)
                        or value in (power.get(off), 'max_power_mw')):
                    errs.append(f'{path}: invalid power-state override at {off:#x}')
    except (AttributeError, KeyError, TypeError, ValueError) as e:
        errs.append(f'G16X startup: {e}')


def check(root, facts):
    errs = []
    asahi = root / 'drivers/gpu/drm/asahi'
    n = 0
    for spec in LAYOUTS:
        n += check_layout(layouts(root, spec[1]), facts, spec[0], *spec[2:], errs) or 0
    check_offsets((asahi / V25G83).read_text(), facts, errs)
    text = (asahi / V26B123).read_text()
    check_startup(asahi, text, facts.get('g16x_startup', {}), errs)
    p = check_prefix(text, facts, errs) or 0
    return errs, n, p


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', type=Path, default=ROOT)
    ap.add_argument('--facts', type=Path)
    a = ap.parse_args()
    facts = json.loads((a.facts or a.root / FACTS).read_text())
    errs, n, p = check(a.root, facts)
    for e in errs:
        print(f'FAIL: {e}')
    if errs:
        return 1
    print(f'PASS: {n} scalar fields of {len(LAYOUTS)} struct placements match the builder objects; '
          f'{len(V25G83_OFFSETS)} v25g83 offsets and G16X 26B123 startup fields match; '
          f'{PREFIX_STRUCT}: {p} legacy region C field moves land on G18G builder fields')
    return 0


if __name__ == '__main__':
    sys.exit(main())
