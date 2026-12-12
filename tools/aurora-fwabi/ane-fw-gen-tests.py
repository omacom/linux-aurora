#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The ANE facts file must generate exactly the hand-written ANE build table.

Control: every entry of drivers/accel/ane/ane-fw-facts.json matches
ane_fw_platform.c (code pin, preload IOVAs and sizes, filled TEXT sections).
Mutations prove the check reads each field: a flipped pin byte, a dropped
env section, a wrong DATA size, a wrong TEXT IOVA, a flipped alt pin byte and
a dropped alt pin must each fail.

Usage: tools/aurora-fwabi/ane-fw-gen-tests.py [--work DIR] [--mutation NAME]
"""
import argparse
import importlib.util
import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('gen', ROOT / 'tools/aurora-fwabi/ane-fw-gen.py')
gen = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gen)

MUTATIONS = {
    'flip-pin': lambda e: e.update(code_pin=f"{int(e['code_pin'][:2], 16) ^ 1:02x}" + e['code_pin'][2:]),
    'drop-ce-env': lambda e: e.update(env=e['env'][1:]),
    'data-size': lambda e: e.update(data_size=hex(int(e['data_size'], 16) + 0x4000)),
    'text-dva': lambda e: e.update(text_dva=hex(int(e['text_dva'], 16) + 0x4000)),
    'flip-alt-pin': lambda e: 'alt' in e and e['alt'].update(
        code_pin=f"{int(e['alt']['code_pin'][:2], 16) ^ 1:02x}" + e['alt']['code_pin'][2:]),
    'drop-alt': lambda e: e.pop('alt', None),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--work')
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    a = ap.parse_args()
    facts = json.loads((ROOT / 'drivers/accel/ane/ane-fw-facts.json').read_text())
    assert facts['builds'], 'no facts'
    if a.mutation:
        for e in facts['builds']:
            MUTATIONS[a.mutation](e)
    with tempfile.TemporaryDirectory(dir=a.work) as d:
        p = Path(d) / 'facts.json'
        p.write_text(json.dumps(facts))
        builds = gen.load(p)
    src = (ROOT / 'drivers/accel/ane/ane_fw_platform.c').read_text()
    gen.check(builds, src)
    # The generated C carries the same pin bytes the hand table does.
    alts = 0
    for b in builds:
        text = gen.emit(b)
        assert f"static const u8 {b['name']}[]" in text
        h = gen.hand(text + '\nstruct ane_fw_platform x = {\n' + text.rsplit('};\n', 1)[1] + '\n};', b['name'])
        assert h['pin'] == b['pin']
        assert h['alt'] == b['alt']
        alts += bool(b['alt'])
    assert alts, 'no facts entry carries an alt pin'
    print(f'PASS: {len(builds)} generated ANE builds ({alts} with an alt pin) equal the hand table')


if __name__ == '__main__':
    try:
        sys.exit(main())
    except AssertionError as e:
        tb = e.__traceback__
        while tb.tb_next:
            tb = tb.tb_next
        print(f'FAIL line {tb.tb_lineno} ({Path(tb.tb_frame.f_code.co_filename).name}): {e}')
        sys.exit(1)
