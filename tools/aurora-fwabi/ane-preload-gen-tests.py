#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The H16 preload facts must equal the computed rules in ane_h16_boot_data.h.

Control: every entry of drivers/accel/ane/ane-h16-preload-facts.json matches
its rule (ranges, sizes, digest), and the emitted initializer parses back to
the same fields. Mutations prove the check reads each field: a flipped digest
byte, a TEXT range one byte short, a patchbay block one byte long and a moved
tunables range must each fail.

Usage: tools/aurora-fwabi/ane-preload-gen-tests.py [--work DIR] [--mutation NAME]
"""
import argparse
import importlib.util
import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('gen', ROOT / 'tools/aurora-fwabi/ane-preload-gen.py')
gen = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gen)


def bump(pair, i, d):
    pair[i] = hex(int(pair[i], 16) + d)


MUTATIONS = {
    'flip-digest': lambda e: e.update(digest=f"{int(e['digest'][:2], 16) ^ 1:02x}" + e['digest'][2:]),
    'text-zero-short': lambda e: bump(e['text_zero'], 1, -1),
    'patchbay-long': lambda e: bump(e['patchbay'], 1, 1),
    'data-zero-moved': lambda e: (bump(e['data_zero'], 0, 0x10), bump(e['data_zero'], 1, 0x10)),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--work')
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    a = ap.parse_args()
    facts = json.loads((ROOT / 'drivers/accel/ane/ane-h16-preload-facts.json').read_text())
    assert facts['rules'], 'no facts'
    if a.mutation:
        for e in facts['rules']:
            MUTATIONS[a.mutation](e)
    with tempfile.TemporaryDirectory(dir=a.work) as d:
        p = Path(d) / 'facts.json'
        p.write_text(json.dumps(facts))
        rules = gen.load(p)
    src = (ROOT / 'drivers/accel/ane/ane_h16_boot_data.h').read_text()
    gen.check(rules, src)
    for r in rules:
        back = gen.hand(gen.emit(r), r['name'])
        assert all(back[f] == r[f] for f in gen.FIELDS + ('digest',)), f"{r['name']}: emit does not parse back"
    print(f'PASS: {len(rules)} computed H16 preload rules equal the driver')


if __name__ == '__main__':
    try:
        sys.exit(main())
    except AssertionError as e:
        tb = e.__traceback__
        while tb.tb_next:
            tb = tb.tb_next
        print(f'FAIL line {tb.tb_lineno} ({Path(tb.tb_frame.f_code.co_filename).name}): {e}')
        sys.exit(1)
