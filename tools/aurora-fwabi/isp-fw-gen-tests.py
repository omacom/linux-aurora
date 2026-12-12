#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for isp-fw-gen.py.

The control checks the driver in this tree against isp-fw-facts.json and
must pass. Each --mutation changes one input, a fact or a copy of the
driver, and must make the check fail.

Usage: tools/aurora-fwabi/isp-fw-gen-tests.py [--mutation NAME]
"""
import argparse
import copy
import importlib.util
import shutil
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('isp_fw_gen', HERE / 'isp-fw-gen.py')
gen = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gen)

FACT_MUTATIONS = {
    'fact-opcode': lambda f: f['opcodes'].update(CISP_CMD_CH_SET_FILE_LOAD='0x0112'),
    'fact-size': lambda f: next(r for r in f['set_file_load'] if r['release'] == '13.5').update(size=0x14),
    'fact-old-size': lambda f: next(r for r in f['set_file_load'] if r['release'] == '12.4').update(size=0x18),
}
# (file, old, new): one edit to a copy of the driver
SOURCE_MUTATIONS = {
    'driver-opcode': ('isp-cmd.h', '#define CISP_CMD_CH_SET_FILE_LOAD\t\t\t     0x0111',
                      '#define CISP_CMD_CH_SET_FILE_LOAD\t\t\t     0x0112'),
    'known-difference': ('isp-cmd.h', '0x3205', '0x3203'),
    'struct-size': ('isp-cmd.h', 'sizeof(struct cmd_ch_set_file_load64) == 0x18', 'sizeof(struct cmd_ch_set_file_load64) == 0x1c'),
    'switch-later': ('isp-cmd.c', 'fw_compat >= ISP_FIRMWARE_V_13_5', 'fw_compat >= ISP_FIRMWARE_V_14_7'),
    'version-map': ('isp-drv.c', 'ver[1] == 4 && ver[2] == 0)\n\t\t\treturn ISP_FIRMWARE_V_12_4',
                    'ver[1] == 4 && ver[2] == 0)\n\t\t\treturn ISP_FIRMWARE_V_13_5'),
}


def run(mutation):
    facts = gen.load(gen.ISP / 'isp-fw-facts.json')
    with tempfile.TemporaryDirectory() as t:
        d = Path(t)
        for f in ('isp-cmd.h', 'isp-cmd.c', 'isp-drv.c', 'isp-drv.h'):
            shutil.copy(gen.ISP / f, d / f)
        if mutation in FACT_MUTATIONS:
            facts = copy.deepcopy(facts)
            FACT_MUTATIONS[mutation](facts)
        elif mutation:
            f, old, new = SOURCE_MUTATIONS[mutation]
            text = (d / f).read_text()
            assert old in text, f'{mutation}: mutation did not apply'
            (d / f).write_text(text.replace(old, new, 1))
        errors, notes = gen.check(facts, d)
    assert not errors, errors
    assert len(facts['opcodes']) >= 90 and len(facts['set_file_load']) >= 7
    return len(facts['opcodes']), len(notes)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted({**FACT_MUTATIONS, **SOURCE_MUTATIONS}))
    a = ap.parse_args()
    ops, notes = run(a.mutation)
    print(f'PASS: isp-fw-gen checks {ops} opcodes and the set-file-load layout ({notes} releases not admitted)')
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
