#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The AVE facts file must generate exactly the hand-written AVE build keys.

Control: every entry of drivers/media/platform/apple/ave/ave-fw-facts.json
matches ave.h (the CRC define) and ave-drv.c (the build rows naming it), and
at least one entry is checked against a build row. Mutations prove the
check reads each field: a flipped CRC bit, a wrong TEXT size, a wrong DATA
size and a renamed build must each fail.

Usage: tools/aurora-fwabi/ave-fw-gen-tests.py [--work DIR] [--mutation NAME]
"""
import argparse
import importlib.util
import json
import re
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('gen', ROOT / 'tools/aurora-fwabi/ave-fw-gen.py')
gen = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gen)

MUTATIONS = {
    'flip-crc': lambda e: e.update(text_crc=hex(int(e['text_crc'], 16) ^ 1)),
    'text-size': lambda e: e.update(text_size=hex(int(e['text_size'], 16) + 0x4000)),
    'data-size': lambda e: e.update(data_size=hex(int(e['data_size'], 16) + 0x4000)),
    'rename-build': lambda e: e.update(build=e['build'] + 'X'),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--work')
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    a = ap.parse_args()
    facts = json.loads((gen.AVE / 'ave-fw-facts.json').read_text())
    assert facts['builds'], 'no facts'
    if a.mutation:
        for e in facts['builds']:
            MUTATIONS[a.mutation](e)
    with tempfile.TemporaryDirectory(dir=a.work) as d:
        p = Path(d) / 'facts.json'
        p.write_text(json.dumps(facts))
        builds = gen.load(p)
    header = (gen.AVE / 'ave.h').read_text()
    source = (gen.AVE / 'ave-drv.c').read_text()
    gen.check(builds, header, source)
    rows = sum(1 for b in builds if re.search(rf'\{{\s*"\w+",[^}}]*\b{b["define"]}\b', source))
    assert rows, 'no entry was checked against a build row'
    # The generated define and row parse back to the same facts.
    text = ''.join(gen.emit(b) for b in builds)
    gen.check(builds, text, text)
    print(f'PASS: {len(builds)} generated AVE build keys equal the hand tables ({rows} with build rows)')


if __name__ == '__main__':
    try:
        sys.exit(main())
    except AssertionError as e:
        tb = e.__traceback__
        while tb.tb_next:
            tb = tb.tb_next
        print(f'FAIL line {tb.tb_lineno} ({Path(tb.tb_frame.f_code.co_filename).name}): {e}')
        sys.exit(1)
