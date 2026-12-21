#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The GPU image facts must equal every hand-written loaded-image size.

Control: every binding of tools/aurora-fwabi/gpu-image-check.py finds its
driver block under drivers/gpu/drm/asahi, its text_size, data_size and
segment VAs equal the image facts, and no block with a literal text_size is
left unbound. Mutations prove the check reads each path: a changed TEXT size
in the facts (g16 FwLayout and FirmwareBuild), a changed secondary-role
segment (two-role sum), a moved segment (segment VAs), a changed hand size
in a FirmwareBuild, a changed base layout that another layout inherits with
`..BASE`, and a new unbound FirmwareBuild must each fail.

Usage: tools/aurora-fwabi/gpu-image-check-tests.py [--work DIR] [--mutation NAME]
"""
import argparse
import importlib.util
import json
import shutil
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/gpu-image-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)


def entry(f, image, role, build, member):
    return next(e for e in f['images'] if e['image'] == image and e.get('role', 0) == role
                and build in e['builds'] and member in e['members'])


def edit(path, old, new):
    src = path.read_text()
    assert src.count(old) == 1, f'{path.name}: {old!r} found {src.count(old)} times'
    path.write_text(src.replace(old, new))


def nub(f, image):
    return next(g for g in f['nub_identities'] if g['image'] == image)


FACT_MUTATIONS = {
    'nub-text': lambda f: nub(f, 'g15d')['members']['a000'].update(text_size='0x60000'),
    'nub-member': lambda f: nub(f, 'g14d')['members'].pop('b000'),
    'nub-build': lambda f: nub(f, 'g15c')['builds'].remove('26B131'),
    'nub-uuid': lambda f: nub(f, 'g15c')['members']['a000'].update(
        uuid=nub(f, 'g15c')['members']['b000']['uuid']),
    'fact-text': lambda f: entry(f, 'g16g', 0, '26B123', 'b000')['segments'][0].__setitem__(1, '0x60000'),
    'fact-secondary': lambda f: entry(f, 'g17x', 1, '26B123', 'a010')['segments'][2].__setitem__(0, '0x10c000'),
    'fact-segment-va': lambda f: entry(f, 'g15g', 0, '26B123', 'c000')['segments'][2].__setitem__(0, '0x11c000'),
}
DRIVER_MUTATIONS = {
    'hand-size': lambda d: edit(d / 'hw/t6041.rs', 'text_size: 0x60000,\n        data_size',
                                'text_size: 0x5c000,\n        data_size'),
    'base-layout': lambda d: edit(d / 'g16/hw.rs', '    text_size: 0x64000,\n    data_size: 0xd8000,',
                                  '    text_size: 0x68000,\n    data_size: 0xd8000,'),
    'unbound-build': lambda d: (d / 'hw/t9999.rs').write_text(
        'const B: FirmwareBuild = FirmwareBuild {\n    name: "new build",\n    text_size: 0x64000,\n};\n'),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--work')
    ap.add_argument('--mutation', choices=sorted(FACT_MUTATIONS | DRIVER_MUTATIONS))
    a = ap.parse_args()
    work = Path(a.work or tempfile.mkdtemp(prefix='gpu-image-check-'))
    work.mkdir(parents=True, exist_ok=True)
    facts = json.loads((chk.ASAHI / 'gpu-fw-images.json').read_text())
    if a.mutation in FACT_MUTATIONS:
        FACT_MUTATIONS[a.mutation](facts)
    path = work / 'gpu-fw-images.json'
    path.write_text(json.dumps(facts))
    root = work / 'asahi'
    shutil.rmtree(root, ignore_errors=True)
    shutil.copytree(chk.ASAHI, root, ignore=lambda d, names: [
        n for n in names if not n.endswith('.rs') and not (Path(d) / n).is_dir()])
    if a.mutation in DRIVER_MUTATIONS:
        DRIVER_MUTATIONS[a.mutation](root)
    images = chk.load(path)
    errors, n = chk.check(images, root)
    print('\n'.join(errors))
    assert not errors, 'the image facts differ from the driver'
    bound = {(p, l) for p, l, *_ in chk.BINDINGS}
    unbound = [(p, ls) for p, ls, _ in chk.sites(root)
               if not any((p, l) in bound or (p, l) in chk.IGNORE for l in ls)]
    assert not unbound, f'blocks with a hand text_size and no binding: {unbound}'
    # Every family the driver pins is covered, including the two-role images.
    covered = {img for *_, parts in chk.BINDINGS for img, _, _ in parts}
    assert {'g15c', 'g15g', 'g15s', 'g16c', 'g16g', 'g16s', 'g17g', 'g17x'} <= covered, covered
    assert any(len(parts) == 2 for *_, parts in chk.BINDINGS)
    print(f'PASS: {len(chk.BINDINGS)} driver blocks ({n} fields) equal the GPU image facts; '
          'no hand-written image size is unbound')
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
