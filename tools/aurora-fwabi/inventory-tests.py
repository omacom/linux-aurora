#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The inventory must see every generator binding and every rule must match.

Control: tools/aurora-fwabi/inventory.py over this tree marks every GPU
binding, every AVE facts entry and the DCP 27.2 table GENERATED, every
kernel rule finds at least one site, no PLANNED row lacks an owner, every rule names
its input (ipsw, kdk, live or none; live or none exactly for CANNOT), every
DRIVER_OWN name is a row no check proves, and no source line is
claimed by two rules (a site counted twice skews the coverage totals).
With a synthetic aura tree, aura_generated() takes the fw_versions rows whose
release aura's own check binds to a restore image, and none at all when that
check reports an error; aura_handoff_classes() makes a checked DCP pin or GPU
build row 'pin', drops comments, log text and profile names, makes switch
cases, comparisons and a release a profile merely admits 'gate', and makes no
row 'pin' when aura's check reports an error; a release named only in an aura
comment is no row. sweep_bound() takes an identity
constant only when the sweep computed exactly the tree's value from the build it
names (MATCH), never a LOADED digest or a value the sweep does not have.
"""
import importlib.util
import json
import subprocess
import sys
import tempfile
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('inv', ROOT / 'tools/aurora-fwabi/inventory.py')
inv = importlib.util.module_from_spec(spec)
spec.loader.exec_module(inv)


AURA_GEN = '''
import json, re
from pathlib import Path
FAIL = {fail}
def load(path):
    return json.loads(Path(path).read_text())
def rows(source):
    return re.findall(r'\\[(V\\w+)\\]\\s*=\\s*\\{{\\s*V\\w+\\s*,\\s*"([^"]+)"', source), [], []
def check(facts, source):
    return (['row differs'] if FAIL else []), 0, 0
'''


def aura_binding():
    for fail in (False, True):
        aura = Path(tempfile.mkdtemp(prefix='inv-aura-'))
        (aura / 'tools/fwabi').mkdir(parents=True)
        (aura / 'src').mkdir()
        (aura / 'tools/fwabi/aura_fw_gen.py').write_text(AURA_GEN.format(fail=fail))
        (aura / 'tools/fwabi/firmware-facts.json').write_text(json.dumps(
            {'os_releases': [{'release': '1.0', 'build': '1A1', 'iboot': 'iBoot-1'}]}))
        (aura / 'src/firmware.c').write_text('[V1_0] = {V1_0, "1.0"}, [V1_1] = {V1_1, "1.1"},\n')
        got = inv.aura_generated(aura)
        want = set() if fail else {('src/firmware.c', 'V1_0')}
        assert got == want, f'aura_generated with a {"failing" if fail else "passing"} check: {got}'


AURA_HANDOFF_GEN = r"""
import json, re
from pathlib import Path
DCP_SOURCES = ('src/kboot.c',)
GPU_DIGEST_SOURCE = 'src/kboot_gpu.c'
FAIL = {fail}
def load(path):
    return json.loads(Path(path).read_text())
def rows(source):
    return [], [], []
def check(facts, source):
    return [], 0, 0
def c_strip(src):
    return re.sub(r'/\*.*?\*/', lambda m: re.sub(r'[^\n]', ' ', m[0]), src, flags=re.S)
def literal_sites(text):
    return [(m.start(), m.end(), m[1]) for m in re.finditer(r'"([^"]*)"', text)]
def enclosing(masked, pos, open_, close):
    depth = 0
    for i in range(pos - 1, -1, -1):
        if masked[i] == close:
            depth += 1
        elif masked[i] == open_:
            if not depth:
                return i
            depth -= 1
    return -1
def pin_sites(source):
    return [(source.count('\n', 0, m.start()) + 1, m[1], {{'V27_2'}}, 'field')
            for m in re.finditer(r'\.uuid = "([0-9A-F-]{{36}})"', source)]
def dcp_check(facts, sources, vers):
    return (['pin differs'] if FAIL else []), 0, []
def gpu_digest_check(facts, source):
    return (['digest differs'] if FAIL else []), [(2, '26B123')]
"""

AURA_KBOOT = """static const struct r rows[] = {
    {.os_fw = V27_2, .uuid = "0C885956-0484-36CA-97D6-0255FA2D4F9E"},
    {.os_fw = V14_7, .any_uuid = true},
};
/* V13_5 in a comment */
static const struct p prof = {.name = "J613-25G83", .os_fw = V26_6_2};
int f(int v) { printf("26B123 log"); switch (v) { case V12_3_1: return 1; } return v >= V27_0; }
"""
AURA_KBOOT_GPU = """static const struct g t = {{
    {0xa4000, "26B123", 'S'}}};
"""


def aura_handoff():
    for fail in (False, True):
        aura = Path(tempfile.mkdtemp(prefix='inv-aura-handoff-'))
        (aura / 'tools/fwabi').mkdir(parents=True)
        (aura / 'src').mkdir()
        (aura / 'tools/fwabi/aura_fw_gen.py').write_text(AURA_HANDOFF_GEN.format(fail=fail))
        (aura / 'tools/fwabi/firmware-facts.json').write_text('{"os_releases": []}')
        (aura / 'src/firmware.c').write_text('[V1_0] = {V1_0, "1.0"},\n/* {V1_2, "1.2"} has no row */\n')
        (aura / 'src/kboot.c').write_text(AURA_KBOOT)
        (aura / 'src/kboot_gpu.c').write_text(AURA_KBOOT_GPU)
        got = inv.aura_handoff_classes(aura)
        pin = 'data' if fail else 'pin'
        want = {'src/kboot.c': {(2, 'V27_2'): pin, (3, 'V14_7'): 'gate', (6, 'V26_6_2'): 'gate',
                                (7, 'V12_3_1'): 'gate', (7, 'V27_0'): 'gate'},
                'src/kboot_gpu.c': {(2, '26B123'): pin}}
        assert got == want, f'aura_handoff_classes with a {"failing" if fail else "passing"} check: {got}'
        if not fail:
            subprocess.run(['git', 'init', '-q', str(aura)], check=True)
            subprocess.run(['git', '-C', str(aura), 'add', '-A'], check=True)
            seen = {r['symbol'] for r in inv.scan({'linux': ROOT, 'aura': aura}) if r['path'] == 'src/firmware.c'}
            assert seen == {'V1_0'}, f'aura firmware.c rows (a commented release must not count): {seen}'


def gate_fold():
    rel = lambda s, st: {'area': inv.AURA_OS_AREA, 'path': 'src/firmware.c', 'symbol': s, 'lines': [9],
                         'status': st, 'input': 'ipsw' if st == 'GENERATED' else 'live', 'note': 'x'}
    gate = lambda s: {'area': inv.AURA_HANDOFF_AREA, 'path': 'src/kboot.c', 'symbol': s, 'lines': [3],
                      'status': 'CANNOT', 'input': 'none', 'note': inv.AURA_GATE}
    rows = [rel('V12_3', 'GENERATED'), rel('V14_7', 'CANNOT'), gate('V12_3'), gate('V14_7'), gate('V9_9')]
    inv.fold_gates(rows)
    got = {(r['symbol'], r['status'], r['input']) for r in rows[2:]}
    want = {('V12_3', 'CANNOT', 'none'), ('V14_7', 'CANNOT', 'none'), ('V9_9', 'CANNOT', 'none')}
    assert got == want, f'a gate keeps CANNOT/none whatever its release: {got}'
    assert rows[2]['note'].endswith('GENERATED at src/firmware.c:9'), rows[2]['note']
    assert rows[3]['note'].endswith('CANNOT at src/firmware.c:9'), rows[3]['note']
    assert rows[4]['note'] == inv.AURA_GATE, 'a gate with no definition keeps its reason'


def sweep_binding():
    g = ('gpu-sha256', 'drivers/gpu/drm/asahi/hw/t1.rs', 'Apple GFX 1A1 for T1')
    u = ('uuid', 'drivers/gpu/drm/apple/d.h', 'D_UUID')
    sweep = {'identity': [{'kind': g[0], 'file': g[1], 'name': g[2], 'value': 'aa', 'verdict': 'MATCH'},
                          {'kind': u[0], 'file': u[1], 'name': u[2], 'value': 'U1', 'verdict': 'MATCH'}]}
    assert inv.sweep_bound(sweep, {g: {'aa'}, u: {'U1'}}) == {(g[1], '1A1 for T1'), (u[1], 'D_UUID')}
    assert inv.sweep_bound(sweep, {g: {'ab'}, u: {'U1', 'U2'}}) == set(), 'a value the sweep does not have was bound'
    sweep['identity'][0]['verdict'] = 'LOADED'
    assert inv.sweep_bound(sweep, {g: {'aa'}}) == set(), 'a LOADED digest was bound'


def main():
    aura_binding()
    sweep_binding()
    aura_handoff()
    gate_fold()
    rows = inv.scan({'linux': ROOT, 'aura': None})
    syms, _ = inv.generated()
    gen = {(r['path'], r['symbol']) for r in rows if r['status'] == 'GENERATED'}
    windows = {r['symbol'] for r in rows if r['area'] == 'PMP SRAM keep windows'}
    assert {'HW_CFG_T6041', 'HW_CFG_T8132', 'HW_CFG_T8112'} <= windows
    assert all(('drivers/soc/apple/pmp.rs', name) in gen for name in ('HW_CFG_T6041', 'HW_CFG_T8132', 'HW_CFG_T8140'))
    assert ('drivers/soc/apple/sleep-t6040.h', 't6040_wake_mask') in gen
    for name in ('t6040_cluster_first_bit', 't6040_cluster_slots', 't6040_cpu_start_first_bit',
                 'slots', 't6040_atc_common', 't6040_atc_words'):
        assert ('drivers/soc/apple/sleep-t6040.h', name) in gen
    nco = [r for r in rows if r['symbol'].startswith('T6020_NCO_')]
    assert ('drivers/soc/apple/sleep-t6020.h', 'T6020_NCO_CHANS') in gen
    assert len(nco) == 10 and sum(r['input'] == 'none' for r in nco) == 9
    missing = syms - gen
    assert not missing, f'generator bindings the inventory does not see: {sorted(missing)}'
    areas = {r['area'] for r in rows}
    empty = [a for a, which, *_ in inv.RULES if which == 'linux' and a not in areas]
    assert not empty, f'rules that match nothing: {empty}'
    assert all(r['note'] for r in rows if r['status'] in ('PLANNED', 'CANNOT'))
    bad = [a for a, _, _, _, status, _, source in inv.RULES
           if source not in ('ipsw', 'kdk', 'live', 'none') or (status == 'CANNOT') != (source in ('live', 'none'))]
    assert not bad, f'rules whose input is unknown or disagrees with CANNOT: {bad}'
    own = {(path, sym) for path, why in inv.DRIVER_OWN.items() for names in why.values() for sym in names}
    cannot = {(r['path'], r['symbol']) for r in rows if r['status'] == 'CANNOT' and r['input'] == 'none'}
    assert own <= cannot, f'DRIVER_OWN names that are no row, or that a check proves: {sorted(own - cannot)}'
    claims = defaultdict(set)
    for r in rows:
        for n in r['lines']:
            claims[(r['repo'], r['path'], n)].add(r['area'])
    twice = sorted((k, sorted(v)) for k, v in claims.items() if len(v) > 1)
    assert not twice, f'lines two rules count (each site belongs to one rule): {twice[:5]}'
    print(f'PASS: {len(rows)} inventory rows, {len(gen)} GENERATED, every kernel rule matches')
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except AssertionError as e:
        print(f'FAIL: {e}')
        sys.exit(1)
