#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The M5 Pro/Max InitData offsets must match the words the macOS driver uses.

Control: tools/aurora-fwabi/gpu-m5-layout-check.py passes on this tree.
Each mutation changes one driver offset, band or fact, and must make the
check fail.

Usage: tools/aurora-fwabi/gpu-m5-layout-check-tests.py [--mutation NAME]
"""
import argparse
import importlib.util
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/gpu-m5-layout-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)


def const(name, value):
    return rf'(const {name}: usize = )\w+;', rf'\g<1>{value};'


def band(old, new):
    return re.escape(f'band({old}, '), f'band({new}, '


DRIVER_MUTATIONS = {
    'aux-perf-state': const('M5_HW_AUX_PERF_STATE', '0x1ca8'),
    'core-slots': const('M5_HW_CORE_SLOTS', '0x10a8'),
    'enabled-cores': const('M5_HW_ENABLED_CORES', '0x2688'),
    'pause-timeout': const('M5_HW_PAUSE_TIMEOUT_US', '0x2720'),
    'kick-shared': const('M5_KICK_SHARED_POINTER', '0x27e4'),
    'maximum-power': const('M5_POLICY_MAXIMUM_POWER', '0xa10'),
    'policy-state': const('M5_POLICY_STATE_PTR', '0x8258'),
    'policy-aon-ptd': const('M5_POLICY_AON_PTD_PTR', '0x11a14'),
    'slot-word': const('M5_RECOVERY_SLOT_WORD', '0x4aa4'),
    'reason': const('M5_RECOVERY_REASON', '0x4ab0'),
    'detail': const('M5_RECOVERY_DETAIL', '0x4aac'),
    'recovery-state': const('M5_RECOVERY_STATE', '0x4adc'),
    'host-recovery': const('M5_HOST_RECOVERY', '0x4af4'),
    'progress': const('M5_PROGRESS', '0x4b08'),
    'history': const('M5_STATUS_CONFIG_HISTORY', '0x74c'),
    'history-generation': const('M5_STATUS_CONFIG_HISTORY_GENERATION', '0x750'),
    'link-word': const('M5_STATUS_CONFIG_LINK_WORD', '0x778'),
    'link-pointer': const('M5_STATUS_CONFIG_LINK_PTR', '0x77c'),
    'policy-first-delta': band('0x4910, 0x491c, 0x10', '0x4910, 0x491c, 0x14'),
    'policy-third-delta': band('0x49b8, 0x4a98, 0x18', '0x49b8, 0x4a98, 0x1a'),
    'policy-main-delta': band('0x4a98, 0x12668, 0x30', '0x4a98, 0x12668, 0x38'),
    'policy-tail-delta': band('0x12668, M5_POLICY_SIZE, 0x78', '0x12668, M5_POLICY_SIZE, 0x70'),
    'policy-gap': band('0x4910, 0x491c, 0x10', '0x4914, 0x491c, 0x10'),
    'status-first-delta': band('0x5dc, 0x608, 0x4', '0x5dc, 0x608, 0x8'),
    'status-second-delta': band('0x608, 0x638, 0x8', '0x608, 0x638, 0x6'),
    'status-third-delta': band('0x638, 0x664, 0xc', '0x638, 0x664, 0x10'),
    'status-tail-delta': band('0x664, M5_STATUS_CONFIG_SIZE, 0x10', '0x664, M5_STATUS_CONFIG_SIZE, 0xc'),
    'status-start': band('0x000, 0x5dc, 0', '0x008, 0x5dc, 0'),
    'policy-tail-size': band('0x12668, M5_POLICY_SIZE, 0x78', '0x12668, M5_STATUS_CONFIG_SIZE, 0x78'),
    'status-tail-size': band('0x664, M5_STATUS_CONFIG_SIZE, 0x10', '0x664, M5_POLICY_SIZE, 0x10'),
    'core-slots-shared': const('M5_HW_CORE_SLOTS', '0x268c'),
    'power-target-common-reason': const('M5PRO_STATUS_CONFIG_POWER_TARGET_REASON', '0x144'),
    'power-target-shared': const('M5PRO_STATUS_CONFIG_POWER_TARGET_ENABLE', '0x154'),
    'power-target-unaligned': const('M5PRO_STATUS_CONFIG_POWER_TARGET_MW', '0x156'),
}
FACT_MUTATIONS = {
    'fact-added-word': lambda b: b['26B123']['policy'].remove(['0x492c', 4]),
    'fact-old-word': lambda b: b['26A428']['hw_data'].remove(['0x268c', 4]),
    'fact-new-word': lambda b: b['26B123']['status_config'].remove(['0x788', 8]),
    'fact-width': lambda b: b['26B123']['status_b'][b['26B123']['status_b'].index(['0x4ab0', 8])].__setitem__(1, 4),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(FACT_MUTATIONS | DRIVER_MUTATIONS))
    a = ap.parse_args()
    facts = json.loads(chk.FACTS.read_text())
    text = chk.load()
    if a.mutation in FACT_MUTATIONS:
        FACT_MUTATIONS[a.mutation]({b['build']: b['objects'] for b in facts['builds']})
    if a.mutation in DRIVER_MUTATIONS:
        # The bands of a status config that another profile uses may begin alike: change those the check reads.
        pat, new = DRIVER_MUTATIONS[a.mutation]
        start = text.index('const M5_26B123_STATUS_CONFIG_BANDS') if a.mutation.startswith('status-') else 0
        tail, n = re.subn(pat, new, text[start:], count=1)
        if n != 1 or text[start:] == tail:
            raise SystemExit(f'mutation {a.mutation} did not apply')
        text = text[:start] + tail
    errors, compared = chk.check(text, facts)
    print('\n'.join(errors))
    assert not errors, 'the M5 Pro/Max InitData offsets differ from the macOS driver'
    assert compared >= 746, f'only {compared} words compared'
    print(f'PASS: {len(chk.BINDINGS)} constants bound, {compared} words compared')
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
