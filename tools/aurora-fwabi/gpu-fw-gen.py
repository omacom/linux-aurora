#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Generate the GPU InitData interface tables from drivers/gpu/drm/asahi/gpu-fw-facts.json.

Each fact entry (firmware build, GPU) gives the InitData allocation
size table (indexed like the driver's ALLOC_* constants), the root version
word and the main secondary kind. A GPU whose InitData the kext builds from
fixed structures rather than an allocation table (`"model": "struct"`, the M3
G15 family) has only the root version word. A build may say "same_as"
another: its interface is unchanged.

Default: print, per entry, the Rust constants the driver would include:

    pub(crate) const FWABI_<GPU>_<BUILD>_ALLOCATION_SIZES: [usize; N] = [...];
    pub(crate) const FWABI_<GPU>_<BUILD>_VERSION_WORD: u64 = ...;
    pub(crate) const FWABI_<GPU>_<BUILD>_MAIN_SECONDARY_KIND: u32 = ...;

(a struct-model GPU gets the version word only).

--check DIR compares the facts with the hand-written tables under DIR
(drivers/gpu/drm/asahi): every binding below names a driver constant, array,
u16 version array, fixed-size struct or the `version` field of an InitData
`Layout` constant, and the fact it must equal. Phase 1 of
the move to generated tables: the facts must equal what the driver carries
today. --coverage prints which facts no driver table carries yet.

Usage: tools/aurora-fwabi/gpu-fw-gen.py [--facts JSON] [--check DIR] [--coverage]
"""
import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ASAHI = ROOT / 'drivers/gpu/drm/asahi'

# (file under drivers/gpu/drm/asahi, driver name, form, build, GPU, fact).
# fact: 'sizes' (whole table), 'word', 'kind', or an allocation index name.
BINDINGS = [
    ('g17/fw/m5/initdata.rs', 'ABI_ALLOCATION_SIZES_26B123', 'array', '26B123', 'G18G', 'sizes'),
    ('g18/fw/initdata.rs', 'KEXT_ALLOCATION_SIZES_26B123', 'array', '26B123', 'G18G', 'sizes'),
    ('g17/fw/m5/initdata.rs', 'ABI_ALLOCATION_SIZES_26B123_M5', 'array', '26B123', 'G17X', 'sizes'),
    ('g17/fw/m5/initdata.rs', 'COMMON26B123_INITDATA_VERSION_WORD', 'u64', '26B123', 'G18G', 'word'),
    # The G17G build takes the common interface (g17/fw/m5/initdata.rs RootProfile::J873G18G26B123).
    ('g17/fw/m5/initdata.rs', 'COMMON26B123_INITDATA_VERSION_WORD', 'u64', '26B123', 'G17G', 'word'),
    ('g18/fw/initdata.rs', 'G18G_26B123_INITDATA_VERSION_WORD', 'u64', '26B123', 'G18G', 'word'),
    ('g17/fw/m5/initdata.rs', 'M5_26B123_INITDATA_VERSION_WORD', 'u64', '26B123', 'G17X', 'word'),
    ('g17/fw/m5/initdata.rs', 'COMMON26_MAIN_SECONDARY_KIND', 'u32', '26B123', 'G18G', 'kind'),
    ('g17/fw/m5/initdata.rs', 'COMMON26_MAIN_SECONDARY_KIND', 'u32', '26B123', 'G17G', 'kind'),
    ('g17/fw/m5/initdata.rs', 'COMMON26_MAIN_SECONDARY_KIND', 'u32', '26B123', 'G17X', 'kind'),
    ('g17/fw/m5/initdata.rs', 'ABI_ALLOCATION_SIZES_26B123_G17P', 'array', '26B123', 'G17P', 'sizes'),
    ('g17/fw/m5/initdata.rs', 'G17P26B123_INITDATA_VERSION_WORD', 'u64', '26B123', 'G17P', 'word'),
    ('g17/fw/m5/initdata.rs', 'MAIN_SECONDARY_KIND_VALUE', 'u32', '26B123', 'G17P', 'kind'),
    ('g17/fw/initdata/v26b123.rs', 'INTERFACE_VERSION', 'u16x4', '26B123', 'G16X', 'word'),
    ('g17/fw/initdata/v26b123.rs', 'HardwareData', 'struct', '26B123', 'G16X', 'HW_DATA'),
    ('g17/fw/initdata/v26b123.rs', 'PowerConfig', 'struct', '26B123', 'G16X', 'POLICY'),
    ('g17/fw/initdata/v26b123.rs', 'MainConfig', 'struct', '26B123', 'G16X', 'MAIN_CONFIG'),
    ('g17/fw/initdata/v26b123.rs', 'PowerState', 'struct', '26B123', 'G16X', 'STATUS_CONFIG'),
    ('g17/fw/initdata/v26b123.rs', 'AonTable', 'struct', '26B123', 'G16X', 'AON_PTD'),
    # M3 (G15, struct model): the root version word of the 27.2 InitData layouts.
    ('g16/fw/initdata.rs', 'G15G_26B123', 'layout-version', '26B123', 'G15G', 'word'),
    ('g16/fw/initdata.rs', 'G15S_26B123', 'layout-version', '26B123', 'G15S', 'word'),
    # M4 (G16G, T8132, struct model): the root version word of the 27.2 InitData layout.
    ('g16/fw/initdata.rs', 'V26B123', 'layout-version', '26B123', 'G16G', 'word'),
    # 26.6 (25G76; 25G83 is the same interface): the T8132 layout J713 ran on 26.6.2.
    ('g16/fw/initdata.rs', 'V25G83', 'layout-version', '25G76', 'G16G', 'word'),
    # 26.6 (25G76; 25G83 is the same interface): J813 G17G, J700 G17P (RootProfile::J700G17P) and the
    # M4 Pro/Max G16X interface version (g17/fw/initdata.rs, v25g83).
    ('g17/fw/m5/initdata.rs', 'ABI_ALLOCATION_SIZES_25G76', 'array', '25G76', 'G17G', 'sizes'),
    ('g18/fw/initdata.rs', 'KEXT_ALLOCATION_SIZES_25G76', 'array', '25G76', 'G17G', 'sizes'),
    ('m5/initdata.rs', 'KEXT_ALLOCATION_SIZES_25G76', 'array', '25G76', 'G17G', 'sizes'),
    ('g17/fw/m5/initdata.rs', 'INITDATA_VERSION_WORD', 'u64', '25G76', 'G17P', 'word'),
    ('g18/fw/initdata.rs', 'INITDATA_VERSION_WORD', 'u64', '25G76', 'G17P', 'word'),
    ('m5/initdata.rs', 'INITDATA_VERSION_WORD', 'u64', '25G76', 'G17P', 'word'),
    ('g17/fw/m5/initdata.rs', 'MAIN_SECONDARY_KIND_VALUE', 'u32', '25G76', 'G17P', 'kind'),
    ('g18/fw/initdata.rs', 'MAIN_SECONDARY_KIND_VALUE', 'u32', '25G76', 'G17P', 'kind'),
    ('m5/initdata.rs', 'MAIN_SECONDARY_KIND_VALUE', 'u32', '25G76', 'G17P', 'kind'),
    ('g17/fw/initdata.rs', 'INTERFACE_VERSION', 'u16x4', '25G76', 'G16X', 'word'),
    # 27.0 (26A428): J873 G18G (the common 26 table) and J714 G17S (the M5 table, G17X facts).
    ('g17/fw/m5/initdata.rs', 'ABI_ALLOCATION_SIZES_26A428', 'array', '26A428', 'G18G', 'sizes'),
    ('g18/fw/initdata.rs', 'KEXT_ALLOCATION_SIZES_26A428', 'array', '26A428', 'G18G', 'sizes'),
    ('m5/initdata.rs', 'KEXT_ALLOCATION_SIZES_26A428', 'array', '26A428', 'G18G', 'sizes'),
    ('g17/fw/m5/initdata.rs', 'COMMON26_INITDATA_VERSION_WORD', 'u64', '26A428', 'G18G', 'word'),
    ('g18/fw/initdata.rs', 'G18G_26A428_INITDATA_VERSION_WORD', 'u64', '26A428', 'G18G', 'word'),
    ('m5/initdata.rs', 'G18G_26A428_INITDATA_VERSION_WORD', 'u64', '26A428', 'G18G', 'word'),
    ('g18/fw/initdata.rs', 'G18G_26A428_MAIN_SECONDARY_KIND', 'u32', '26A428', 'G18G', 'kind'),
    ('m5/initdata.rs', 'G18G_26A428_MAIN_SECONDARY_KIND', 'u32', '26A428', 'G18G', 'kind'),
    ('g17/fw/m5/initdata.rs', 'ABI_ALLOCATION_SIZES_26A428_M5', 'array', '26A428', 'G17X', 'sizes'),
    ('g17/fw/m5/initdata.rs', 'M5_INITDATA_VERSION_WORD', 'u64', '26A428', 'G17X', 'word'),
]

# Known, deliberate differences between a GPU's facts and the table the driver gives it.
NOTES = {
    ('26B123', 'G17G'): 'runs the common 26B123 table (G18G); its own POLICY is smaller (driver over-allocates)',
    ('26B123', 'G15C'): 'T6031/T6034 27.2 start not written yet (g16 t6031 LAYOUT has no InitData)',
    ('25G76', 'G17X'): 'no 26.x M5 path: T6050 shipped with 27.0',
    ('26A428', 'G16X'): 'the M4 Pro/Max paths are 26.6 (25G83) and 27.2 (26B123); no 27.0 path',
    ('26A428', 'G17G'): 'the J813 paths are 26.6 (25G76) and 27.2 (26B123, common table); no 27.0 path',
    ('26A428', 'G17P'): 'the T8140 paths are 26.6 (25G76) and 27.2 (26B123); no 27.0 path',
}


# The driver's shared graph encodes the entire common policy. Its extent
# comes from the common layout in the same build, even for a shorter image.
# (build, GPU) -> GPU supplying the common layout
SHARED_POLICY = {('26B123', 'G17P'): 'G18G'}


def driver_sizes(index, build, chips, gpu):
    """Resolve the driver's allocation table without changing the image facts."""
    sizes = chips[gpu]['sizes']
    common = SHARED_POLICY.get((build, gpu))
    if common is None:
        return sizes
    slot = index.index('POLICY')
    shared = chips.get(common, {}).get('sizes')
    if not sizes or not shared or slot >= min(len(sizes), len(shared)):
        raise ValueError(f'{build} {gpu}: missing POLICY size for {gpu} or {common}')
    if sizes[slot] > shared[slot]:
        raise ValueError(f'{build} {gpu}: POLICY exceeds the shared {common} layout')
    result = sizes.copy()
    result[slot] = shared[slot]
    return result


def num(v):
    return int(v.replace('_', ''), 16) if isinstance(v, str) else v


def load(path):
    facts = json.loads(Path(path).read_text())
    assert facts.get('kind') == 'gpu', f"{path}: not a GPU facts file (kind {facts.get('kind')!r})"
    index = facts['allocation_index']
    builds = {}
    for b in facts['builds']:
        if 'same_as' in b:
            continue
        chips = {}
        for gpu, e in b['chips'].items():
            if e.get('model') == 'struct':
                assert 'allocation_sizes' not in e, f'{gpu} {b["build"]}: struct model with an allocation table'
                chips[gpu] = {'sizes': None, 'word': num(e['version_word']), 'kind': None}
                continue
            sizes = [num(x) for x in e['allocation_sizes']]
            assert 0 < len(sizes) <= len(index), f'{gpu} {b["build"]}: {len(sizes)} sizes'
            chips[gpu] = {'sizes': sizes, 'word': num(e['version_word']), 'kind': e['main_secondary_kind']}
        builds[b['build']] = chips
    aliases = {}
    for b in facts['builds']:
        if 'same_as' in b:
            assert b['same_as'] in builds, f"{b['build']}: same_as unknown build {b['same_as']}"
            aliases[b['build']] = b['same_as']
    return index, builds, aliases


def emit(index, builds):
    out = []
    for build, chips in builds.items():
        for gpu, e in sorted(chips.items()):
            p = f'FWABI_{gpu}_{build}'
            sizes = driver_sizes(index, build, chips, gpu)
            if sizes is not None:
                body = ', '.join(f'{s:#06x}' for s in sizes)
                out.append(f"pub(crate) const {p}_ALLOCATION_SIZES: [usize; {len(sizes)}] = [{body}];")
            out.append(f"pub(crate) const {p}_VERSION_WORD: u64 = {e['word']:#018x};")
            if e['kind'] is not None:
                out.append(f"pub(crate) const {p}_MAIN_SECONDARY_KIND: u32 = {e['kind']:#x};")
    return '\n'.join(out) + '\n'


def driver_value(src, name, form):
    n = re.escape(name)
    if form == 'array':
        m = re.search(rf'const {n}: \[usize; (\d+)\] = \[([^\]]*)\];', src)
        return m and [num(x) for x in re.findall(r'0x[0-9a-fA-F_]+', m[2])]
    if form in ('u64', 'u32'):
        m = re.search(rf'const {n}: {form} = (0x[0-9a-fA-F_]+|\d+);', src)
        return m and (num(m[1]) if m[1].startswith('0x') else int(m[1]))
    if form == 'u16x4':
        m = re.search(rf'const {n}: \[u16; 4\] = \[([^\]]*)\];', src)
        if not m:
            return None
        w = [num(x) for x in re.findall(r'0x[0-9a-fA-F_]+', m[1])]
        return w[0] | w[1] << 16 | w[2] << 32 | w[3] << 48
    if form == 'struct':
        m = re.search(rf'static_assert!\(size_of::<{n}>\(\) == (0x[0-9a-fA-F_]+)\);', src) or \
            re.search(rf'struct {n}\(pub\(crate\) \[u8; (0x[0-9a-fA-F_]+)\]\);', src)
        return m and num(m[1])
    if form == 'layout-version':
        # The `version` field written in the Layout constant itself (not one it inherits).
        m = re.search(rf'const {n}: Layout = Layout \{{\n(.*?)\n\}};', src, re.S)
        v = m and re.findall(r'^    version: (0x[0-9a-fA-F_]+),$', m[1], re.M)
        return num(v[0]) if v and len(v) == 1 else None
    raise ValueError(form)


def check(index, builds, root):
    errors, used = [], set()
    for path, name, form, build, gpu, fact in BINDINGS:
        src = (root / path).read_text()
        have = driver_value(src, name, form)
        if have is None:
            errors.append(f'{path}: {name} not found')
            continue
        e = builds.get(build, {}).get(gpu)
        if e is None:
            errors.append(f'{path}: {name}: missing facts for {build} {gpu}')
            continue
        if fact != 'word' and e['sizes'] is None:
            errors.append(f'{path}: {name}: {build} {gpu} is a struct-model GPU, it has no {fact} fact')
            continue
        if fact == 'sizes':
            try:
                want = driver_sizes(index, build, builds[build], gpu)
            except ValueError as err:
                errors.append(f'{path}: {name}: {err}')
                continue
        else:
            want = e['sizes'][index.index(fact)] if fact in index else e[fact]
        used.add((build, gpu))
        if have != want:
            show = (lambda v: [hex(x) for x in v]) if isinstance(want, list) else hex
            errors.append(f'{path}: {name} = {show(have)} != facts {build} {gpu} {fact} {show(want)}')
    return errors, used


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--facts', default=ASAHI / 'gpu-fw-facts.json')
    ap.add_argument('--check', metavar='DIR')
    ap.add_argument('--coverage', action='store_true')
    a = ap.parse_args()
    index, builds, aliases = load(a.facts)
    if not a.check:
        try:
            sys.stdout.write(emit(index, builds))
        except ValueError as err:
            ap.error(str(err))
        return 0
    errors, used = check(index, builds, Path(a.check))
    for e in errors:
        print('MISMATCH', e)
    if a.coverage:
        for build, same in aliases.items():
            print(f'{build}: same interface as {same} (every GPU)')
        for build, chips in builds.items():
            for gpu in sorted(chips):
                state = 'checked' if (build, gpu) in used else 'NOT IN DRIVER'
                note = NOTES.get((build, gpu))
                common = SHARED_POLICY.get((build, gpu))
                if common:
                    note = f'uses the shared {common} POLICY extent'
                print(f'{build} {gpu}: {state}' + (f' ({note})' if note else ''))
    print(f'{len(BINDINGS) - len(errors)}/{len(BINDINGS)} bindings equal the facts')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
