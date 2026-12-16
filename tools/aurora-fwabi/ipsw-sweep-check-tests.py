#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The tree's firmware constants must equal what the stored IPSW sweep computed.

Control: the real tree passes against tools/aurora-fwabi/ipsw-sweep.json with
no failure; a changed loaded-image digest and a constant the sweep has not
seen are warnings, not failures. Mutations prove each leg is read: a DCP UUID
edited in the tree, a swept UUID, a changed CRC spelled 0X, a changed GPU
version word in parentheses, a version word the check cannot read, a DCP method the firmware lacks, a GPU
allocation size, a GPU version word and two display-gate PMP UUIDs swapped
between SoCs must each fail.

A firmware pin cannot land without its sweep row: a new AVE CRC, ANE code pin
or GPU digest with no row fails (CI runs this strict: warnings fail), and
every identity pin inventory.py lists must be one the check reads, so a pin
in a spelling the check misses fails instead of escaping the sweep.

Usage: tools/aurora-fwabi/ipsw-sweep-check-tests.py [--work DIR] [--mutation NAME]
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
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/ipsw-sweep-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)
spec = importlib.util.spec_from_file_location('inv', ROOT / 'tools/aurora-fwabi/inventory.py')
inv = importlib.util.module_from_spec(spec)
spec.loader.exec_module(inv)
SWEEP = json.loads((ROOT / 'tools/aurora-fwabi/ipsw-sweep.json').read_text())
DISPLAY = 'include/linux/soc/apple/display.h'


def swept_uuid(s):
    return next(e for e in s['identity'] if e['kind'] == 'uuid' and e['file'] == DISPLAY and e['verdict'] == 'MATCH')


def drop_method(s):
    t, builds = next((t, b) for t, b in s['tables'].items() if t.endswith('dcp_methods_27_2'))
    tag = chk.method_tables(ROOT, [t])[t][0]
    for b in builds:
        s['methods'][b].remove(tag)


def bump_sizes(s):
    for chips in s['gpu_abi'].values():
        for r in chips.values():
            r['sizes'][4] += 8


def bump_words(s):
    for chips in s['gpu_abi'].values():
        for r in chips.values():
            r['version_words'] = [w ^ 1 for w in r['version_words']]


SWEEP_MUTATIONS = {
    'swept-uuid': lambda s: swept_uuid(s).update(value='00000000-0000-0000-0000-000000000000'),
    'method': drop_method,
    'alloc-size': bump_sizes,
    'version-word': bump_words,
}
# Tree edits in another valid spelling: a changed value must still be read and compared, never dropped.
TREE_EDITS = {
    'crc-upper-0x': ('drivers/media/platform/apple/ave/ave.h',
                     '#define AVE_FW_TEXT_CRC_T6040_26B123 0x416564e5', '#define AVE_FW_TEXT_CRC_T6040_26B123 0X416564E4'),
    'crc-octal': ('drivers/media/platform/apple/ave/ave.h',
                  '#define AVE_FW_TEXT_CRC_T6040_26B123 0x416564e5', '#define AVE_FW_TEXT_CRC_T6040_26B123 010131262344'),
    'crc-bad-octal': ('drivers/media/platform/apple/ave/ave.h',
                      '#define AVE_FW_TEXT_CRC_T6040_26B123 0x416564e5', '#define AVE_FW_TEXT_CRC_T6040_26B123 089'),
    'word-parens': ('drivers/gpu/drm/asahi/g17/fw/m5/initdata.rs',
                    'COMMON26B123_INITDATA_VERSION_WORD: u64 = 0x0c8b_6339_83a0_04c0;',
                    'COMMON26B123_INITDATA_VERSION_WORD: u64 = (0x0c8b_6339_83a0_04c1);'),
    'word-comment': ('drivers/gpu/drm/asahi/g17/fw/m5/initdata.rs',
                     'COMMON26B123_INITDATA_VERSION_WORD: u64 = 0x0c8b_6339_83a0_04c0;',
                     'COMMON26B123_INITDATA_VERSION_WORD: u64 = 0x0c8b_6339_83a0_04c1 /* edited */;'),
    'word-unreadable': ('drivers/gpu/drm/asahi/g17/fw/m5/initdata.rs',
                        'COMMON26B123_INITDATA_VERSION_WORD: u64 = 0x0c8b_6339_83a0_04c0;',
                        'COMMON26B123_INITDATA_VERSION_WORD: u64 = 0x0c8b_6339_83a0_04c0 | 0;'),
}
# Two swept PMP UUIDs swapped between SoCs: each display-gate.c char array is its own constant, so this fails.
GATE_C = 'drivers/soc/apple/display-gate.c'
GATE_T8122 = 'gate_t8122_pmp_uuid_27_2[] __initconst = "C6CCB960-AC83-34A2-9493-C3131BD5AE4B"'
GATE_T6030 = 'gate_t6030_pmp_uuid_27_2[] __initconst = "5D66805B-E4AD-335E-BDC3-26828C682AAC"'
TREE_EDITS['gate-pmp-swap'] = (GATE_C, None, None)
AVE_H = 'drivers/media/platform/apple/ave/ave.h'
ANE_C = 'drivers/accel/ane/ane_fw_platform.c'
GPU_RS = 'drivers/gpu/drm/asahi/hw/t6040.rs'
GPU_NAME = 'Apple GFX 26B123 for T6040 (normalized loaded image)'
PIN32 = ', '.join(f'0x{b:02x}' for b in range(0xa0, 0xc0))


def new_gpu_build(text):
    """The 26B123 image again, renamed and with a different digest: a new admitted build."""
    m = re.search(r'\n(\s*)crate::fwid::FirmwareBuild \{\n\s*name: "' + re.escape(GPU_NAME) + r'",.*?\n\1\},\n', text, re.S)
    assert m, f'{GPU_NAME} block not found in {GPU_RS}'
    blk = m[0].replace(GPU_NAME, 'Apple GFX 99Z999 for T6040 (normalized loaded image)')
    blk = re.sub(r'(text_sha256: \[\s*0x)([0-9a-f]{2})', lambda x: x[1] + f'{int(x[2], 16) ^ 1:02x}', blk)
    return text[:m.end()] + blk.lstrip('\n') + text[m.end():]


# A new pin with no sweep row (the tree file gains it; the sweep is unchanged): must fail strict.
PIN_ADDS = {
    'unswept-ave-crc': (AVE_H, lambda t: t + '\n#define AVE_FW_TEXT_CRC_T9999_99Z999 0x12345678\n'),
    'unswept-ane-pin': (ANE_C, lambda t: t + f'\nstatic const u8 ane_t9999_code_99z999[] = {{\n\t{PIN32},\n}};\n'),
    'unswept-gpu-digest': (GPU_RS, new_gpu_build),
    # A spelling the check does not read (attribute before '='): must fail as an unread pin.
    'unread-ane-pin': (ANE_C, lambda t: t + f'\nstatic const u8 ane_t9999_code_99z999[] __maybe_unused = {{\n\t{PIN32},\n}};\n'),
}
# inventory.py rule -> the sweep kind that must read every pin the rule lists
PIN_RULES = {
    'DCP / PMP firmware image UUIDs': 'uuid',
    'AVE firmware build keys': 'ave-crc',
    'ANE code pins and preload windows': 'ane-pin',
    'GPU identity: qualified firmware builds': 'gpu-sha256',
}


def unread_pins(tree):
    """Identity pins inventory.py finds in the shipped sources that the sweep check does not read."""
    rules = [r for r in inv.RULES if r[0] in PIN_RULES]
    assert len(rules) == len(PIN_RULES), 'an inventory.py identity rule was renamed: update PIN_RULES'
    seen = {(k, f, re.sub(r'^Apple GFX ', '', n)) for k, f, n in chk.identity(tree)}
    out = []
    for rel, text in chk.files(tree):
        for area, which, path_re, line_re, *_ in rules:
            if which != 'linux' or not re.search(path_re, rel):
                continue
            for line in text.splitlines():
                for m in re.finditer(line_re, line):
                    sym = next(g for g in m.groups() if g is not None)
                    if (PIN_RULES[area], rel, sym) not in seen:
                        out.append(f'{rel} {sym} ({area})')
    return out


TREE_MUTATIONS = {'tree-uuid'} | set(TREE_EDITS) | set(PIN_ADDS)


def tree_with(work, rel, text):
    """A tree holding only @rel (with @text): every other swept constant is absent, which is not a failure."""
    d = Path(tempfile.mkdtemp(dir=work))
    (d / rel).parent.mkdir(parents=True)
    (d / rel).write_text(text)
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--work')
    ap.add_argument('--mutation', choices=sorted(set(SWEEP_MUTATIONS) | TREE_MUTATIONS))
    a = ap.parse_args()
    sweep, tree = copy.deepcopy(SWEEP), ROOT
    with tempfile.TemporaryDirectory(dir=a.work) as work:
        if a.mutation in SWEEP_MUTATIONS:
            SWEEP_MUTATIONS[a.mutation](sweep)
        elif a.mutation == 'tree-uuid':
            e = swept_uuid(sweep)
            text = (ROOT / DISPLAY).read_text()
            assert e['value'] in text
            tree = tree_with(work, DISPLAY, text.replace(e['value'], e['value'][:-1] + ('0' if e['value'][-1] != '0' else '1')))
        elif a.mutation == 'gate-pmp-swap':
            text = (ROOT / GATE_C).read_text()
            assert GATE_T8122 in text and GATE_T6030 in text, 'gate-pmp-swap: PMP UUID lines not as written'
            t8122, t6030 = GATE_T8122.split('"')[1], GATE_T6030.split('"')[1]
            text = text.replace(GATE_T8122, GATE_T8122.replace(t8122, t6030)).replace(
                GATE_T6030, GATE_T6030.replace(t6030, t8122))
            tree = tree_with(work, GATE_C, text)
        elif a.mutation in TREE_EDITS:
            rel, old, new = TREE_EDITS[a.mutation]
            text = (ROOT / rel).read_text()
            assert old in text, f'{a.mutation}: {old} not in {rel}'
            tree = tree_with(work, rel, text.replace(old, new))
        elif a.mutation in PIN_ADDS:
            rel, edit = PIN_ADDS[a.mutation]
            tree = tree_with(work, rel, edit((ROOT / rel).read_text()))
        fails, warns, n_id, n_tab, n_gpu = chk.check(tree, sweep)
        assert not fails, f'{len(fails)} failure(s), first: {fails[0]}'
        unread = unread_pins(tree)
        assert not unread, f'{len(unread)} firmware pin(s) the sweep check does not read, first: {unread[0]}'
        if a.mutation in PIN_ADDS:
            assert not warns, f'pin without a sweep row: {warns[0]}'
        if a.mutation:
            print('mutation survived')
            return 0
        assert n_id >= 80 and n_tab >= 8 and n_gpu >= 10, f'too little checked: {n_id} {n_tab} {n_gpu}'
        n_pins = sum(1 for rel, text in chk.files(tree) for r in inv.RULES if r[0] in PIN_RULES
                     and re.search(r[2], rel) for line in text.splitlines() for _ in re.finditer(r[3], line))
        assert n_pins >= 50, f'inventory cross-check saw only {n_pins} pins'
        assert not warns, f'warnings on the tree: {warns[0]}'
        # A loaded-image digest that changes is a warning (re-capture), not a failure.
        loaded = next(e for e in sweep['identity'] if e['verdict'].startswith('LOADED') and e['file'].endswith('.rs'))
        text = (ROOT / loaded['file']).read_text()
        old = ', '.join(f'0x{loaded["value"][i:i + 2]}' for i in range(0, 8, 2))
        assert old in text, 'loaded digest not found as written'
        t2 = tree_with(work, loaded['file'], text.replace(old, '0x00, 0x00, 0x00, 0x00', 1))
        f2, w2, _, _, _ = chk.check(t2, sweep)
        assert not f2 and any('loaded-image' in w for w in w2), 'changed loaded digest must warn, not fail'
        # A constant the sweep has not seen is a warning.
        text_new = (ROOT / DISPLAY).read_text() + '\n#define APPLE_T9999_DCP_99Z999_UUID "12345678-1234-1234-1234-123456789ABC"\n'
        t3 = tree_with(work, DISPLAY, text_new)
        f3, w3, _, _, _ = chk.check(t3, sweep)
        assert not f3 and any('not in the sweep' in w for w in w3), 'an unswept constant must warn'
        m5_rel = 'drivers/gpu/drm/asahi/g17/fw/m5/initdata.rs'
        # A different swept build can have the same raw table. Its smaller
        # policy cannot stand in for this driver's shared extent.
        name = 'ABI_ALLOCATION_SIZES_26B123_G17P'
        chips = sweep['gpu_abi']['26B123']
        slots = json.loads((ROOT / 'drivers/gpu/drm/asahi/gpu-fw-facts.json').read_text())['allocation_index']
        policy = slots.index('POLICY')
        common = chips['G18G']['sizes'][policy]
        for size in (chips['G17P']['sizes'][policy], common - 8, common + 8):
            sizes = chips['G17P']['sizes'].copy()
            sizes[policy] = size
            body = ', '.join(map(hex, sizes))
            edited = tree_with(work, m5_rel, f'const {name}: [usize; {len(sizes)}] = [{body}];')
            failures, *_ = chk.check(edited, sweep)
            assert any(name in f for f in failures), f'{name} accepted POLICY {size:#x}'
        # Unchanged values with valid inline comments or C11 octal spelling must pass cleanly.
        m5_old = 'COMMON26B123_INITDATA_VERSION_WORD: u64 = 0x0c8b_6339_83a0_04c0;'
        m5_text = (ROOT / m5_rel).read_text()
        assert m5_old in m5_text
        t4 = tree_with(
            work, m5_rel,
            m5_text.replace(
                m5_old,
                'COMMON26B123_INITDATA_VERSION_WORD: u64 = /* outer /* ; */ */ 0x0c8b_6339_83a0_04c0 /* unchanged */;',
            ),
        )
        f4, w4, _, _, n_gpu4 = chk.check(t4, sweep)
        assert not f4 and n_gpu4 >= 1 and not any('VERSION_WORD' in w or 'not readable' in w for w in w4), \
            f'unchanged Rust literal with comments must pass cleanly: {f4} {w4} n_gpu={n_gpu4}'
        ave_rel = 'drivers/media/platform/apple/ave/ave.h'
        ave_old = '#define AVE_FW_TEXT_CRC_T6040_26B123 0x416564e5'
        ave_text = (ROOT / ave_rel).read_text()
        assert ave_old in ave_text
        t5 = tree_with(work, ave_rel, ave_text.replace(ave_old, '#define AVE_FW_TEXT_CRC_T6040_26B123 010131262345U /* octal */'))
        f5, w5, n_id5, _, _ = chk.check(t5, sweep)
        assert not f5 and n_id5 >= 1 and not any('AVE_FW_TEXT_CRC' in w or 'not readable' in w for w in w5), \
            f'unchanged C11 octal literal must pass cleanly: {f5} {w5} n_id={n_id5}'
        # Invalid octal must fail cleanly as unreadable rather than raising ValueError.
        t6 = tree_with(work, ave_rel, ave_text.replace(ave_old, '#define AVE_FW_TEXT_CRC_T6040_26B123 089'))
        f6, _, _, _, _ = chk.check(t6, sweep)
        assert any('not readable' in f for f in f6), f'invalid C octal must report unreadable: {f6}'
    print(f'PASS: {n_id} identity constants, {n_tab} DCP method tables, {n_gpu} GPU ABI constants equal the '
          f'{len(sweep["builds"])}-build IPSW sweep; loaded-digest edit and new constant warn')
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
