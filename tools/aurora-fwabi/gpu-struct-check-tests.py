#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The G17P/G18G init-data fields must match what the macOS builder writes.

Control: tools/aurora-fwabi/gpu-struct-check.py passes on this tree for the
J700G17P, J813G17G25G76, J873G18G26A428 and J873G18G26B123 facts, every root and main write
in the two encoders is classified, and the check proves the root sizes and
the deliberately zero root field. Mutations prove
each path is read: a moved driver offset (ROOT_STATUS_A), a field dropped from
the facts (the primary main mask), a facts store into the zero field, a
changed root size, a facts store that covers a NOT_BUILT write, a new
unclassified encoder write, and a driver write made in the wrong role (the
bundle views on the secondary), a dropped G18G secondary policy pointer and a
shrunk G18G root size and a dropped J813 primary main mask must each fail. Hardware data and region C: a dropped
chip-id field, a dropped callee-filled range (G18G relative ladder A), a
facts store into the zero firmware-state word, a dropped region C counter
field, a moved G18G perf offset and a new unclassified hardware-data write
must each fail. Status B and policy: a dropped status B access, a moved
recovery word, a wrong 26B123 policy band delta and a wrong 26B123 status
config band delta must each fail. A dropped FastDie mask field and a size
that no longer equals its allocation-table entry must fail. Copies: a
COMMON26_ copy in the G17 table-model builder that drifts from its proven
G18G_26A428_ value, one stored at another width, and one the g18 source sets
through a layout table but the copy stores at a width the facts do not prove
must each fail, as must a wrong or missing page-table level descriptor size.

Usage: tools/aurora-fwabi/gpu-struct-check-tests.py [--mutation NAME]
"""
import argparse
import copy
import importlib.util
import json
import re
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/gpu-struct-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)


def objects(facts, profile='J700G17P'):
    return next(b for b in facts['builds'] if b['profile'] == profile)['objects']


def drop(facts, key, off, profile='J700G17P'):
    objects(facts, profile)[key] = [f for f in objects(facts, profile)[key] if f[0] != off]


def hw(facts, obj, profile='J700G17P'):
    return next(b for b in facts['builds'] if b['profile'] == profile)['hw_objects'][obj]


def hw_drop(facts, obj, off, profile='J700G17P'):
    h = hw(facts, obj, profile)
    h['fields'] = [f for f in h['fields'] if f[0] != off]


def sub_const(text, name, value):
    new, n = re.subn(r'(const ' + name + r': usize = )0x[0-9a-fA-F_]+;', rf'\g<1>{value};', text)
    assert n == 1, name
    return new


FACT_MUTATIONS = {
    'fact-mask': lambda f: drop(f, 'main_primary', '0x3e0'),
    'fact-zero-field': lambda f: objects(f)['root_primary'].append(['0x10', 8]),
    'fact-not-built': lambda f: objects(f)['main_primary'].append(['0x4c0', 4]),
    'fact-g18g-policy': lambda f: drop(f, 'main_secondary', '0x481', 'J873G18G26B123'),
    'fact-j813-mask': lambda f: drop(f, 'main_primary', '0x3e0', 'J813G17G25G76'),
    'fact-status-access': lambda f: hw(f, 'status_b', 'J873G18G26A428')['access'].remove(['0x4ad0', 8, 'ls']),
    'fact-fastdie': lambda f: hw_drop(f, 'policy', '0x2310'),
    'fact-hw-chip': lambda f: hw_drop(f, 'hw_data', '0xe90'),
    'fact-hw-ref': lambda f: hw(f, 'hw_data', 'J873G18G26B123')['refs'].remove('0x19e4'),
    'fact-hw-state': lambda f: hw(f, 'hw_data')['fields'].append(['0x2630', 4]),
    'fact-region-c': lambda f: hw_drop(f, 'region_c', '0xe51'),
}
DRIVER_MUTATIONS = {
    'hand-offset': lambda t: sub_const(t, 'ROOT_STATUS_A', '0xa0'),
    'hand-root-size': lambda t: sub_const(t, 'ROOT_SIZE_SECONDARY', '0x0d0'),
    'hand-g18g-root-size': lambda t: sub_const(t, 'G18G_26A428_ROOT_SIZE', '0xc0'),
    'hand-level-size': lambda t: sub_const(t, 'UAT_LEVEL_DESC_SIZE', '0x18'),
    'hand-level-gone': lambda t: t.replace('const UAT_LEVEL_DESC_SIZE:', 'const UAT_LEVEL_DESC_BYTES:', 1),
    'hand-status-offset': lambda t: sub_const(t, 'G18G_26A428_STATUS_B_RECOVERY_HOST', '0x4af4'),
    'hand-band': lambda t: t.replace('band(0x2fb4, 0x6da0, 0x18, Evidence::KextProven)',
                                     'band(0x2fb4, 0x6da0, 0x10, Evidence::KextProven)', 1),
    'hand-status-config-band': lambda t: t.replace('band(0x5b4, 0x6d0, 8, Evidence::KextProven)',
                                                   'band(0x5b4, 0x6d0, 4, Evidence::KextProven)', 1),
    'hand-alloc': lambda t: sub_const(t, 'M5_25G76_STATUS_CONFIG_SIZE', '0x6b0'),
    'hand-hw-offset': lambda t: sub_const(t, 'G18G_26A428_HW_PERF_SCALE', '0x1966'),
    'hand-hw-new-write': lambda t: t.replace('    put_u32(out, HW_CHIP_ID_OFFSET, HW_CHIP_ID_T8140);\n',
                                             '    put_u32(out, HW_CHIP_ID_OFFSET, HW_CHIP_ID_T8140);\n'
                                             '    put_u32(out, G17P_SKSM_QID_CONFIG_2708_OFFSET, 0);\n', 1),
    'hand-new-write': lambda t: t.replace('    put_u64(out, MAIN_REPEATED_1, repeated);\n',
                                          '    put_u64(out, MAIN_REPEATED_1, repeated);\n'
                                          '    put_u64(out, MAIN_REPEATED_1 + 0x8, repeated);\n', 1),
}
# (file under drivers/gpu/drm/asahi, old text, new text): a copy that drifts from the proven value.
COPY_MUTATIONS = {
    'copy-m5': ('m5/initdata.rs', 'const MAIN_SECONDARY_KIND: usize = 0x300;', 'const MAIN_SECONDARY_KIND: usize = 0x304;'),
    'copy-g17': ('g17/fw/m5/initdata.rs', 'const MAIN_SECONDARY_KIND: usize = 0x300;', 'const MAIN_SECONDARY_KIND: usize = 0x308;'),
    # Same name and value, another field: the copy is stored at another width.
    'copy-use': ('m5/initdata.rs', 'put_u64(out, G18G_26A428_MAIN_SECONDARY_POLICY_PTR,',
                 'put_u32(out, G18G_26A428_MAIN_SECONDARY_POLICY_PTR,'),
    'copy-level-size': ('m5/initdata.rs', 'const UAT_LEVEL_DESC_SIZE: usize = 0x20;',
                        'const UAT_LEVEL_DESC_SIZE: usize = 0x28;'),
    # A COMMON26_ copy (COPY_ALIASES) that drifts, is stored at another width, or exceeds the proven width.
    'copy-alias': ('g17/fw/m5/initdata.rs', 'const COMMON26_HW_CHIP_ID_OFFSET: usize = 0xfb0;',
                   'const COMMON26_HW_CHIP_ID_OFFSET: usize = 0xfb4;'),
    'copy-alias-use': ('g17/fw/m5/initdata.rs', 'put_u32(g18, COMMON26_HW_CHIP_ID_OFFSET,',
                       'put_u64(g18, COMMON26_HW_CHIP_ID_OFFSET,'),
    'copy-alias-width': ('g17/fw/m5/initdata.rs', 'put_u32(status_config, COMMON26_STATUS_CONFIG_LINK_WORD,',
                         'put_u64(status_config, COMMON26_STATUS_CONFIG_LINK_WORD,'),
}
TABLE_MUTATIONS = {
    'table-wrong-role': lambda: chk.WRITES.__setitem__(
        next(i for i, w in enumerate(chk.WRITES) if w[1] == 'MAIN_BUNDLE_VIEWS'),
        ('main', 'MAIN_BUNDLE_VIEWS', 0, 5 * 8, chk.B, chk.ALL)),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(FACT_MUTATIONS | DRIVER_MUTATIONS | TABLE_MUTATIONS | COPY_MUTATIONS))
    a = ap.parse_args()
    facts = json.loads(chk.FACTS.read_text())
    text = chk.SOURCE.read_text()
    if a.mutation in FACT_MUTATIONS:
        facts = copy.deepcopy(facts)
        FACT_MUTATIONS[a.mutation](facts)
    if a.mutation in DRIVER_MUTATIONS:
        new = DRIVER_MUTATIONS[a.mutation](text)
        assert new != text, f'mutation {a.mutation} did not apply'
        text = new
    if a.mutation in TABLE_MUTATIONS:
        TABLE_MUTATIONS[a.mutation]()
    tmp = None
    if a.mutation in COPY_MUTATIONS:
        f, old, new = COPY_MUTATIONS[a.mutation]
        tmp = tempfile.TemporaryDirectory()
        for name in chk.COPY_FILES:
            dst = Path(tmp.name) / name
            dst.parent.mkdir(parents=True, exist_ok=True)
            src = (chk.COPIES_STEM / name).read_text()
            if name == f:
                assert src.count(old) == 1, f'mutation {a.mutation} did not apply'
                src = src.replace(old, new)
            dst.write_text(src)
        chk.COPIES_STEM = Path(tmp.name)
    errors, notes = chk.check(text, facts)
    print('\n'.join(errors))
    assert not errors, 'the G17P init-data layout differs from the builder fields'
    writes = chk.encoder_writes(text)
    assert ('ROOT_VERSION', 0) in writes and ('MAIN_REGION_VIEWS', 0x18) in writes, sorted(writes)
    assert ('G18G_26A428_MAIN_SECONDARY_POLICY_PTR', 0) in writes, sorted(writes)
    assert {b['profile'] for b in facts['builds']} >= {'J700G17P', 'J813G17G25G76', 'J873G18G26A428', 'J873G18G26B123'}
    assert ('g18/fw/initdata.rs', 'ROOT_ZERO_10') in chk.BINDINGS
    assert ('g18/fw/initdata.rs', 'ROOT_SIZE_SECONDARY') in chk.BINDINGS
    assert ('g18/fw/initdata.rs', 'G18G_26A428_HW_PERF_ROW_STRIDE') in chk.BINDINGS
    assert ('g18/fw/initdata.rs', 'HW_PERF_VOLTAGE_DELTA') in chk.BINDINGS
    assert ('g18/fw/initdata.rs', 'G17P_SKSM_QID_CONFIG_2700_OFFSET') not in chk.BINDINGS  # not built
    assert all('hw_objects' in b for b in facts['builds']), 'every build carries hardware-data facts'
    assert all('access' in b['hw_objects']['status_b'] for b in facts['builds'] if b['profile'] in chk.ALL), 'status B access facts'
    assert ('g18/fw/initdata.rs', 'G18G_26A428_STATUS_B_RECOVERY_EPOCH') in chk.BINDINGS
    assert chk.bands(text, 'G18G_26B123_POLICY_BANDS'), 'the 26B123 policy bands parse'
    assert chk.bands(text, 'G18G_26B123_STATUS_CONFIG_BANDS'), 'the 26B123 status config bands parse'
    assert ('g18/fw/initdata.rs', 'G18G_26A428_STATUS_CONFIG_LINK_PTR') in chk.BINDINGS
    assert ('g18/fw/initdata.rs', 'FASTDIE_LIVE_KI_DT') in chk.BINDINGS
    assert ('g18/fw/initdata.rs', 'M5_25G76_HW_DATA_SIZE') in chk.BINDINGS
    assert ('m5/initdata.rs', 'MAIN_SECONDARY_KIND') in chk.BINDINGS
    assert ('g17/fw/m5/initdata.rs', 'MAIN_SECONDARY_KIND') in chk.BINDINGS
    assert ('g17/fw/m5/initdata.rs', 'COMMON26_HW_CHIP_ID_OFFSET') in chk.BINDINGS
    assert ('g17/fw/m5/initdata.rs', 'COMMON26_STATUS_CONFIG_LINK_PTR') in chk.BINDINGS
    assert ('g17/fw/m5/initdata.rs', 'COMMON26_FWCTL_RING_OFFSET') not in chk.BINDINGS  # G18G twin not proven
    assert ('g17/fw/m5/initdata.rs', 'M5_POLICY_STATE_PTR') not in chk.BINDINGS  # another chip, no alias
    assert all((f, 'UAT_LEVEL_DESC_SIZE') in chk.BINDINGS for f in chk.COPY_FILES)
    assert len(chk.copies(text)) >= 84, f'only {len(chk.copies(text))} copies found'
    print(f'PASS: {len(writes)} classified encoder writes; {len(chk.BINDINGS)} G17P/G18G layout constants bound')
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
