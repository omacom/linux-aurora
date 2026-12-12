#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The G17 table-model firmware structs must match the builder facts.

Control: tools/aurora-fwabi/gpu-struct-layout-check.py passes on this tree.
Mutations prove each path is read: a HwData25G83 field moved by a padding
change, an AuxPerfTable field widened, a RegionCPrefix split moved, a written
RegionCPrefix word moved, a dropped builder field, a listed-dropped legacy
field the G18G builder stores again, and a listed-unwritten field the builder
starts to store must each fail; so must a dropped 26B123 register-table entry
offset, a moved power-configuration offset, a dropped power-configuration field
and a dropped completion-ring callee.

Usage: tools/aurora-fwabi/gpu-struct-layout-check-tests.py [--mutation NAME]
"""
import argparse
import importlib.util
import json
import shutil
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/gpu-struct-layout-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)

V25 = 'drivers/gpu/drm/asahi/' + chk.V25G83
V26 = 'drivers/gpu/drm/asahi/' + chk.V26B123
# name -> (file, old, new)
SOURCE_MUTATIONS = {
    'hand-padding': (V25, '    pub(crate) unk_e88: [u8; 8],', '    pub(crate) unk_e88: [u8; 0xc],'),
    'hand-aux': (V25, '    pub(crate) max_state: [u32; 2],', '    pub(crate) max_state: [u64; 2],'),
    # A u8 scalar is checked like any other scalar (only u8 arrays are opaque spacers).
    'hand-u8': (V25, '    pub(crate) unk_eec: [u8; 0x18],',
                '    pub(crate) unk_eec: u8,\n    pub(crate) unk_eed: [u8; 0x17],'),
    'hand-power-offset': (V25, 'const LEAKAGE_OFFSET: usize = 0x642c;', 'const LEAKAGE_OFFSET: usize = 0x6428;'),
    'hand-prefix-split': (V26, 'self.0[0x3c..].copy_from_slice(&old[0x38..0xffc]);',
                          'self.0[0x40..].copy_from_slice(&old[0x38..0xff8]);'),
    'hand-prefix-word': (V26, 'self.0[0x9dc..0x9e0].copy_from_slice(&50u32.to_le_bytes());',
                         'self.0[0x9de..0x9e2].copy_from_slice(&50u32.to_le_bytes());'),
}


def build(facts, name):
    # the G16X entry where a build has one: it is the one the 25G83 structs are checked against
    found = [b for b in facts['builds'] if b['build'] == name]
    return next((b for b in found if b['gpu'] == 'G16X'), found[0])


def drop(facts, name, obj, off):
    f = build(facts, name)['hw_objects'][obj]
    f['fields'] = [x for x in f['fields'] if int(x[0], 16) != off]


def add(facts, name, obj, off, size):
    build(facts, name)['hw_objects'][obj]['fields'].append([hex(off), size])


FACT_MUTATIONS = {
    'fact-field': lambda f: drop(f, '25G83', 'hw_data', 0xe90),
    'fact-power-field': lambda f: drop(f, '25G83', 'policy', 0x6318),
    'fact-callee': lambda f: build(f, '25G83')['hw_objects']['hw_data'].__setitem__('refs', []),
    'fact-dropped-stored': lambda f: add(f, '26B123', 'region_c', 0x270, 8),
    'fact-unwritten-stored': lambda f: add(f, '25G83', 'hw_data', 0x664, 4),
    'fact-register-entry': lambda f: build(f, '26B123')['hw_objects']['hw_data'].__setitem__(
        'arrays', [x for x in build(f, '26B123')['hw_objects']['hw_data']['arrays'] if x[0] != '0x654']),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(SOURCE_MUTATIONS | FACT_MUTATIONS))
    a = ap.parse_args()
    facts = json.loads((ROOT / chk.FACTS).read_text())
    root = ROOT
    tmp = None
    if a.mutation in FACT_MUTATIONS:
        FACT_MUTATIONS[a.mutation](facts)
    if a.mutation in SOURCE_MUTATIONS:
        rel, old, new = SOURCE_MUTATIONS[a.mutation]
        tmp = tempfile.TemporaryDirectory()
        root = Path(tmp.name)
        shutil.copytree(ROOT / chk.FW, root / chk.FW)
        path = root / rel
        text = path.read_text()
        assert text.count(old) == 1, f'mutation {a.mutation} did not apply'
        path.write_text(text.replace(old, new))
    errors, n, p = chk.check(root, facts)
    print('\n'.join(errors))
    assert not errors, 'the G17 firmware structs differ from the builder facts'
    assert n >= 104, f'only {n} struct fields checked'
    assert p >= 900, f'only {p} region C moves checked'
    assert (chk.V25G83, 'HwData25G83') in chk.BINDINGS and (chk.V26B123, 'RegionCPrefix') in chk.BINDINGS
    assert (chk.V25G83, 'AON_POINTER') in chk.BINDINGS
    assert (chk.V26B123, 'RegisterTable') in chk.BINDINGS
    print(f'PASS: {n} struct fields and {p} region C moves checked; {len(chk.BINDINGS)} structs bound')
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
