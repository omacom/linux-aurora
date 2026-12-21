#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the PMP driver's sleep SRAM range against the firmware data windows.

The fallback stores the old offset and a size. Both M4 images move the
data start on 27.2. The driver has to read the start from the running
firmware when the loader supplies no range. A static DT range would take
precedence on both releases and leave one of them with the wrong start.
A fixed fallback is valid only when every checked image agrees on the range.
"""
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DRIVER = 'drivers/soc/apple/pmp.rs'
DTS = 'arch/arm64/boot/dts/apple'
FACTS = Path(__file__).with_name('pmp-windows.json')
# PMP compatible suffix -> DT file prefixes sharing that PMP
BINDINGS = {'t8132': ('t8132',), 't6041': ('t6040', 't6041', 't604x'), 't8140': ('t8140',)}
BUILDS = ('25G83', '26B123', '26B131')


def uncomment(text):
    return re.sub(r'/\*.*?\*/|//[^\n]*', lambda m: '\n' * m[0].count('\n'), text, flags=re.S)


def profiles(src):
    """Explicit backup ranges, including those outside the current bindings."""
    for m in re.finditer(r'^const (HW_CFG_T\d+): PmpHwConfig = PmpHwConfig \{(.*?)^\};', src, re.M | re.S):
        if re.search(r'\bsram_backup:\s*Some\b', m[2]):
            yield m[1], src.count('\n', 0, m.start()) + 1, m[2]


def sources(root):
    base = root / DTS
    return uncomment((root / DRIVER).read_text()), {
        f.name: uncomment(f.read_text()) for prefixes in BINDINGS.values()
        for prefix in prefixes for f in base.glob(prefix + '*.dts*')
        if f.suffix in ('.dts', '.dtsi')}


def check(src, trees, facts):
    errors, bound = [], set()
    if facts.get('kind') != 'pmp-sram-windows' or set(facts.get('builds', {})) != set(BUILDS):
        return ['incomplete PMP build set'], bound
    if any(set(row) != set(BINDINGS) for row in facts['builds'].values()):
        return ['incomplete PMP profile set'], bound
    compact = ''.join(src.split())
    for item in ('const SRAM_DATA_START: usize = 0x234;',
                 '(cfg.sram_backup, cfg.sram_backup_data)',
                 'if self.sram_backup_data {',
                 'let data = io.as_view().relaxed().read32(SRAM_DATA_START) as usize;',
                 'offset = data;',
                 'Ok(Some((offset, size)))',
                 'let Some((offset, size)) = self.sram_range(io)? else',
                 'Ok(Some(SramCopy { offset, words }))'):
        if compact.count(''.join(item.split())) != 1:
            errors.append(f'{DRIVER}: missing or ambiguous {item}')
    if errors:
        return errors, bound
    for soc, prefixes in BINDINGS.items():
        name = 'HW_CFG_' + soc.upper()
        compatible = f'"apple,{soc}-pmp-v2"'
        configs = [body for key, _, body in profiles(src) if key == name]
        if len(configs) != 1 or compact.count(f'DeviceId::new(c{compatible}),&{name})') != 1:
            errors.append(f'{name}: expected one profile for {compatible}')
            continue
        cfg = ''.join(configs[0].split())
        windows = [tuple(int(x, 0) for x in facts['builds'][build][soc]) for build in BUILDS]
        legacy, new, update = windows
        moving = 'sram_backup_data:true,' in cfg
        if (any(len(pair) != 2 or any(x <= 0 or x % 4096 for x in pair) for pair in windows)
                or new != update or legacy[1] != new[1]
                or new[0] != legacy[0] + (4096 if moving else 0)):
            errors.append(f'{name}: review the changed window layout')
            continue
        if (f'sram_backup:Some(({legacy[0]:#x},{legacy[1]:#x})),' not in cfg
                or not (moving or 'sram_backup_data:false,' in cfg)):
            errors.append(f'{name}: expected the legacy range and an explicit offset source')
            continue
        files = {k: v for k, v in trees.items() if k.startswith(prefixes)}
        if not any(re.search(r'\bcompatible\s*=\s*' + re.escape(compatible), s) for s in files.values()):
            errors.append(f'{name}: missing leading DT compatible {compatible}')
            continue
        stale = [k for k, v in files.items() if re.search(r'\bapple,sram-keep\s*=', v)]
        if stale:
            errors.append(f'{name}: a fixed DT range masks the checked fallback in {stale}')
            continue
        bound.add(name)
    return errors, bound


if __name__ == '__main__':
    errors, bound = check(*sources(ROOT), json.loads(FACTS.read_text()))
    for error in errors:
        print('MISMATCH', error)
    print(f'{len(bound)}/{len(BINDINGS)} PMP profiles match {len(BUILDS)} builds')
    sys.exit(bool(errors))
