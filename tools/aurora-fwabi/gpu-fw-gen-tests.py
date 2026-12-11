#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The GPU facts file must equal the hand-written GPU InitData tables.

Control: every binding of tools/aurora-fwabi/gpu-fw-gen.py finds its driver
constant under drivers/gpu/drm/asahi and equals the facts, each bound GPU of
each build is checked, and the generated Rust constants parse back to the
facts. Mutations prove the check reads each kind of fact: a changed policy
size, a flipped version-word bit, a changed secondary kind, a changed struct
size (G16X status config) and a dropped table entry must each fail.

Usage: tools/aurora-fwabi/gpu-fw-gen-tests.py [--work DIR] [--mutation NAME]
"""
import argparse
import importlib.util
import json
import re
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('gen', ROOT / 'tools/aurora-fwabi/gpu-fw-gen.py')
gen = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gen)


def chip(f, gpu):
    return f['builds'][0]['chips'][gpu]


MUTATIONS = {
    'policy-size': lambda f: chip(f, 'G18G')['allocation_sizes'].__setitem__(4, '0x7800'),
    'flip-word': lambda f: chip(f, 'G17X').update(version_word=hex(int(chip(f, 'G17X')['version_word'], 16) ^ 1 << 46)),
    'secondary-kind': lambda f: chip(f, 'G17G').update(main_secondary_kind=4),
    'struct-size': lambda f: chip(f, 'G16X')['allocation_sizes'].__setitem__(13, '0x6d0'),
    'drop-entry': lambda f: chip(f, 'G17X')['allocation_sizes'].pop(),
    # A G17P entry other than the allowed POLICY must still equal the fact.
    'g17p-region-c': lambda f: chip(f, 'G17P')['allocation_sizes'].__setitem__(22, '0xe80'),
    # The allowance covers over-allocation only: a fact above the driver's POLICY fails.
    'g17p-policy-under': lambda f: chip(f, 'G17P')['allocation_sizes'].__setitem__(4, '0x7868'),
    'flip-g15-word': lambda f: chip(f, 'G15S').update(version_word=hex(int(chip(f, 'G15S')['version_word'], 16) ^ 1 << 20)),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--work')
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    a = ap.parse_args()
    facts = json.loads((gen.ASAHI / 'gpu-fw-facts.json').read_text())
    if a.mutation:
        MUTATIONS[a.mutation](facts)
    work = Path(a.work or tempfile.mkdtemp(prefix='gpu-fw-gen-'))
    work.mkdir(parents=True, exist_ok=True)
    path = work / 'gpu-fw-facts.json'
    path.write_text(json.dumps(facts))
    index, builds, aliases = gen.load(path)
    errors, used = gen.check(index, builds, gen.ASAHI)
    print('\n'.join(errors))
    assert not errors, 'the facts differ from the driver tables'
    bound = {(b, g) for _, _, _, b, g, _ in gen.BINDINGS}
    assert used == bound, f'unchecked bindings: {bound - used}'
    assert {'G15G', 'G15S', 'G16X', 'G17G', 'G17P', 'G17X', 'G18G'} <= {g for _, g in used}, used
    # The generated constants carry the facts back unchanged.
    text = gen.emit(builds)
    for build, chips in builds.items():
        for gpu, e in chips.items():
            m = re.search(rf'FWABI_{gpu}_{build}_ALLOCATION_SIZES: \[usize; (\d+)\] = \[([^\]]*)\]', text)
            if e['sizes'] is None:
                assert not m and f'FWABI_{gpu}_{build}_MAIN_SECONDARY_KIND' not in text, (gpu, build)
            else:
                assert m and [int(x, 16) for x in m[2].split(', ')] == e['sizes'], (gpu, build)
            assert f"FWABI_{gpu}_{build}_VERSION_WORD: u64 = {e['word']:#018x};" in text, (gpu, build)
    assert aliases == {'26B131': '26B123', '26B7124': '26B123', '26B7131': '26B123', '25G83': '25G76'}, aliases
    print(f'PASS: {len(gen.BINDINGS)} driver bindings equal the GPU facts ({len(used)} build/GPU pairs)')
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
