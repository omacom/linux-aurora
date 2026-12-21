#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The driver offsets that only the GPU firmware uses must be where the firmware uses them.

Control: tools/aurora-fwabi/gpu-fw-access-check.py passes on this tree. Each mutation changes one driver constant or
one fact, and must make the check fail.

Usage: tools/aurora-fwabi/gpu-fw-access-check-tests.py [--mutation NAME]
"""
import argparse
import importlib.util
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/gpu-fw-access-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)
M5, G18, G14 = chk.M5, chk.G18, chk.G14

# (file, constant, wrong value)
DRIVER_MUTATIONS = {
    'g18-info': (G18, 'G18G_26A428_STATUS_B_RECOVERY_INFO', '0x4290'),
    'g18-entries': (G18, 'G18G_26A428_STATUS_B_RECOVERY_INFO_ENTRIES', '0x101'),
    'g18-emitted': (G18, 'G18G_26A428_STATUS_B_RECOVERY_EMITTED', '0x4a9c'),
    'g18-source-count': (G18, 'G18G_26A428_STATUS_B_RECOVERY_SOURCE_COUNT', '0x4abc'),
    'g18-slot-mask': (G18, 'G18G_26A428_STATUS_B_RECOVERY_SLOT_MASK', '0x4ac0'),
    'g18-stride': (G18, 'G17P_KSM_COMPLETION_DESCRIPTOR_STRIDE', '0x28'),
    'g18-cursor': (G18, 'G18G_26A428_KSM_COMPLETION_CURSOR', '0x18'),
    'm5-info': (M5, 'M5_RECOVERY_INFO', '0x4290'),
    'm5-slots-walked': (M5, 'M5_RECOVERY_SLOTS_WALKED', '0x4abc'),
    'm5-slot-mask': (M5, 'M5_RECOVERY_SLOT_MASK', '0x4ac0'),
    'm5-stride': (M5, 'G17P_KSM_COMPLETION_DESCRIPTOR_STRIDE', '0x28'),
    'm5-fixed-word': (M5, 'COMMON26_HW_FIXED_WORD_OFFSET', '0x271c'),
    'm5-forced-idle': (M5, 'M5_26C5035_HW_FORCED_IDLE_TIMEOUT', '0x2724'),
    'g14-snapshot': (G14, 'RECOVERY_SNAPSHOT', '0x42a0'),
}
FACT_MUTATIONS = {
    'fact-word': lambda f: f['26B123 g17x']['recovery'].pop((0x4aa0, 4)),
    'fact-width': lambda f: f['26B123 g18g']['recovery'].__setitem__((0x4ab8, 4), f['26B123 g18g']['recovery'].pop((0x4ab8, 8))),
    'fact-kind': lambda f: f['26B123 g14c']['recovery'].__setitem__((0x4298, 4), 'l'),
    'fact-new-word': lambda f: f['26C5035 g17g']['hw_data'].__setitem__((0x2840, 4), 'l'),
    'fact-old-word': lambda f: f['26B123 g17x']['hw_data'].__setitem__((0x2610, 4), 'l'),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(FACT_MUTATIONS | DRIVER_MUTATIONS))
    a = ap.parse_args()
    images, sources = chk.facts(), chk.load()
    if a.mutation in FACT_MUTATIONS:
        FACT_MUTATIONS[a.mutation](images)
    if a.mutation in DRIVER_MUTATIONS:
        path, name, value = DRIVER_MUTATIONS[a.mutation]
        sources[path], n = re.subn(rf'(\bconst {name}: \w+ = )\w+;', rf'\g<1>{value};', sources[path])
        if n != 1:
            raise SystemExit(f'mutation {a.mutation} did not apply')
    errors, proven = chk.check(sources, images)
    print('\n'.join(errors))
    assert not errors, 'the driver differs from what the GPU firmware uses'
    assert proven >= 162, f'only {proven} words checked'
    print(f'PASS: {proven} words are ones the GPU firmware uses there')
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
