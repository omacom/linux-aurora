#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check PMP profiles and exercise stale ranges, missing bindings and wrong facts."""
import argparse
import importlib.util
import json
import sys
from pathlib import Path

spec = importlib.util.spec_from_file_location('pmp', Path(__file__).with_name('pmp-window-check.py'))
pmp = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pmp)

EDITS = {
    'fixed-size': ('Some((0x3c000, 0x5c000))', 'Some((0x3c000, 0x5b000))'),
    'fixed-source': ('Some((0x3c000, 0x5c000)),\n    sram_backup_data: false',
                     'Some((0x3c000, 0x5c000)),\n    sram_backup_data: true'),
    'base-size': ('Some((0x3c000, 0x68000))', 'Some((0x3c000, 0x67000))'),
    'pro-start': ('Some((0x61000, 0x7d000))', 'Some((0x62000, 0x7d000))'),
    'pro-fixed': ('Some((0x61000, 0x7d000)),\n    sram_backup_data: true',
                  'Some((0x61000, 0x7d000)),\n    sram_backup_data: false'),
    'header': ('read32(SRAM_DATA_START)', 'read32(0x238)'),
    'ignore': ('offset = data;', 'offset = 0x61000;'),
    'bypass': ('self.sram_range(io)?', 'self.sram_backup'),
    'compatible': ('"apple,t6041-pmp-v2"), &HW_CFG_T6041', '"apple,t6041-pmp-v2"), &HW_CFG_DEFAULT'),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=[*EDITS, 'static-dt', 'dt-order', 'update', 'fixed-move', 'missing'])
    arg = ap.parse_args().mutation
    src, trees = pmp.sources(pmp.ROOT)
    facts = json.loads(pmp.FACTS.read_text())
    if arg in EDITS:
        old, new = EDITS[arg]
        if src.count(old) != 1:
            raise SystemExit(f'mutation {arg} did not apply')
        src = src.replace(old, new)
    elif arg == 'static-dt':
        trees['t6040.dtsi'] += '\n&pmp { apple,sram-keep = <0x61000 0x7d000>; };\n'
    elif arg == 'dt-order':
        old = '"apple,t8132-pmp-v2", "apple,t6000-pmp-v2"'
        if trees['t8132.dtsi'].count(old) != 1:
            raise SystemExit('DT mutation did not apply')
        trees['t8132.dtsi'] = trees['t8132.dtsi'].replace(old, '"apple,t6000-pmp-v2", "apple,t8132-pmp-v2"')
    elif arg == 'update':
        facts['builds']['26B131']['t8132'][1] = '0x67000'
    elif arg == 'fixed-move':
        for build in ('26B123', '26B131'):
            facts['builds'][build]['t8140'][0] = '0x3d000'
    elif arg == 'missing':
        del facts['builds']['26B123']['t6041']
    errors, bound = pmp.check(src, trees, facts)
    if arg == 'base-size' and bound != {'HW_CFG_T6041', 'HW_CFG_T8140'}:
        raise SystemExit('a size change must affect only the changed profile')
    assert not errors, '\n'.join(errors)
    assert bound == {'HW_CFG_T6041', 'HW_CFG_T8132', 'HW_CFG_T8140'}
    print(f'PASS: {len(bound)} PMP profiles checked against {len(pmp.BUILDS)} builds')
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
