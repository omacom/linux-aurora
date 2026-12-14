#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The AVE facts file must generate exactly the hand-written AVE build keys.

Control: every entry of drivers/media/platform/apple/ave/ave-fw-facts.json
matches ave.h (the CRC define) and ave-drv.c (the build rows naming it), and
each entry binds a build row or a fixed preload. Mutations prove the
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


# Mutate the source as well as the facts. A correct CRC define by itself
# must not satisfy a missing or incomplete size binding.
SOURCE_EDITS = {
    'missing-row': (r'\{ "26B123", [^}]*AVE_FW_TEXT_CRC_T8112_26B123[^}]*\},', ''),
    'commented-row': (r'\{ "26B123", [^}]*AVE_FW_TEXT_CRC_T8112_26B123[^}]*\},', r'/* \g<0> */'),
    'literal-crc': (r'(struct ave_variant ave_t8112 = \{[^}]*\.text_crc = )0x\w+,', r'\g<1>0x1,'),
    'missing-size': (r'(struct ave_variant ave_t6022 = \{[^}]*)\.fw_text_size = 0x\w+,', r'\1'),
    'conflicting-crc': (r'(\{ "25G83", 0x128000, 0x128000, )0 \}', r'\1AVE_FW_TEXT_CRC_T6040_25G83 }'),
    'missing-zero': (r'(\{ "25G83", 0x14c000, 0x130000, )0,', r'\1AVE_FW_TEXT_CRC_T6041_25G83,'),
    'size-selected': (r'(\{ "25G83", 0x14c000, )0x12c000, 0,', r'\g<1>0x128000, 0,'),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--work')
    ap.add_argument('--mutation', choices=sorted(MUTATIONS.keys() | SOURCE_EDITS.keys()))
    a = ap.parse_args()
    facts = json.loads((gen.AVE / 'ave-fw-facts.json').read_text())
    assert facts['builds'], 'no facts'
    if a.mutation in MUTATIONS:
        for e in facts['builds']:
            MUTATIONS[a.mutation](e)
    with tempfile.TemporaryDirectory(dir=a.work) as d:
        p = Path(d) / 'facts.json'
        p.write_text(json.dumps(facts))
        builds = gen.load(p)
    header = (gen.AVE / 'ave.h').read_text()
    source = (gen.AVE / 'ave-drv.c').read_text()
    if a.mutation in SOURCE_EDITS:
        source, edits = re.subn(*SOURCE_EDITS[a.mutation], source)
        if edits != 1:
            raise RuntimeError(f'{a.mutation}: expected one edit, got {edits}')
    gen.check(builds, header, source)
    rows = sum(1 for b in builds if re.search(rf'\{{\s*"\w+",[^}}]*\b{b["define"]}\b', source))
    assert rows, 'no entry was checked against a build row'
    # The generated define and row parse back to the same facts.
    text = ''.join(gen.emit(b) for b in builds)
    gen.check(builds, text, text, emitted=True)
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
