#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check single values the M1/M2 27.2 GPU driver writes against macOS, and its 13.5 layout constants.

drivers/gpu/drm/asahi/gpu-g14-values.json holds words the macOS 27.2 GPU driver
writes. Each driver constant in WORDS must be the value macOS writes at the
place the driver writes it, in an access of the same width.

LAYOUTS are constants that name a size or an offset of a 13.5 (G14) firmware
struct the 27.2 objects reuse. They must equal the layout gpu-ver-layout-check.py
computes from the Rust struct and proves against the macOS 13.5 accesses.
SCENE_USER_BUFFER must also be a place where the macOS 27.2 driver writes an
8-byte address into the scene.

Usage: tools/aurora-fwabi/gpu-g14-values-check.py [--root DIR]
"""
import argparse
import importlib.util
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DIR = 'drivers/gpu/drm/asahi'
FACTS = f'{DIR}/gpu-g14-values.json'
ABI, RUN, RENDER = 'g14_v27_2_abi.rs', 'gpu/v27_2.rs', 'g14_v27_2_render.rs'
FILES = (ABI, RUN, RENDER)

# (file, constant, object, offset in the object or a pattern for the one offset the driver writes it at, constant that
# holds the base of that offset or None, width of the write)
WORDS = [
    (ABI, 'PARAMETERS_UNK_38', 'compute_command', r'\((0x\w+), PARAMETERS_UNK_38\)', 'COMPUTE_JOB_PARAMETERS1', 8),
    (ABI, 'PARAMETERS_UNK_58', 'compute_command', r'\((0x\w+), PARAMETERS_UNK_58\)', 'COMPUTE_JOB_PARAMETERS1', 8),
    (RUN, 'ALARM_ENABLE', 'policy', r'\((0x\w+), ALARM_ENABLE\)', None, 4),
    (ABI, 'GROW_REPLY', 'grow_reply', 0, None, 4),
]
# (file, constant, module, struct, leaf field or None for the size, constant added to it or None)
LAYOUTS = [
    (RUN, 'SHARED1_BYTES', 'initdata', 'HwDataShared1', None, None),
    (RUN, 'SHARED2_BYTES', 'initdata', 'HwDataShared2', None, None),
    (RENDER, 'FRAG_SAMPLERS13', 'fragment', 'RunFragment', 'encoder_params.sampler_array', None),
    (ABI, 'COMPUTE_TAIL_START', 'compute', 'JobParameters1', None, 'COMPUTE_JOB_PARAMETERS1'),
    (RENDER, 'SCENE_USER_BUFFER', 'buffer', 'Scene', 'user_buffer', None),
]
BINDINGS = [(path, name) for path, name, *_ in WORDS + LAYOUTS]


def ver_layout():
    spec = importlib.util.spec_from_file_location('ver_layout', Path(__file__).with_name('gpu-ver-layout-check.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def const(text, name):
    """The integer of the one `const NAME: T = <integer>;`."""
    found = re.findall(rf'^\s*(?:pub\(crate\) )?const {name}: \w+ = (0x[0-9a-fA-F_]+|[0-9_]+);', text, re.M)
    if len(found) != 1:
        raise ValueError(f'{len(found)} plain definitions of {name}, not one')
    return int(found[0].replace('_', ''), 0)


def check(facts, texts, root):
    """(errors, number of comparisons)."""
    errors, n = [], 0
    objects = {k: {(int(o, 16), w): v for o, w, v in d['words']} for k, d in facts['objects'].items()}
    for path, name, obj, place, base, width in WORDS:
        n += 1
        try:
            if isinstance(place, str):
                found = re.findall(place, texts[path])
                if len(found) != 1:
                    raise ValueError(f'{name} is written at {len(found)} plain places, not one')
                place = int(found[0], 16)
            at = place + (const(texts[path], base) if base else 0)
            have = const(texts[path], name)
        except ValueError as e:
            errors.append(f'{path}: {e}')
            continue
        want = objects[obj].get((at, width))
        if want is None:
            errors.append(f'{path}: {name} goes to {obj} +{at:#x} ({width} bytes), where macOS writes no known value')
        elif have != int(want, 16):
            errors.append(f'{path}: {name} = {have:#x}, macOS writes {want} at {obj} +{at:#x}')
    # The whole reply: eight words, the last two the 64-bit halt count.
    m = re.search(r'record\[\.\.(\d+)\]\.copy_from_slice\(&\[\s*GROW_REPLY,', texts[ABI])
    n += 1
    if not m or 4 * int(m[1]) != int(facts['objects']['grow_reply']['size'], 16):
        errors.append(f'{ABI}: the growth reply is not {facts["objects"]["grow_reply"]["size"]} bytes that start with '
                      'GROW_REPLY')
    n += 1
    try:
        at = const(texts[RENDER], 'SCENE_USER_BUFFER')
        if (at, 8) not in objects['scene']:
            errors.append(f'{RENDER}: macOS writes no 8-byte word at SCENE_USER_BUFFER ({at:#x})')
    except ValueError as e:
        errors.append(f'{RENDER}: {e}')

    ver = ver_layout()
    gens, vers, _ = ver.agx_versions(root)
    model_of = ver.models(root, gens, vers)
    for path, name, mod, struct, field, plus in LAYOUTS:
        n += 1
        size, _, leaves = model_of(mod).layout(struct, 'G14', 'V13_5')
        want = size if field is None else next(o for o, _, p, _ in leaves if p == field)
        try:
            want += const(texts[path], plus) if plus else 0
            have = const(texts[path], name)
        except ValueError as e:
            errors.append(f'{path}: {e}')
            continue
        if have != want:
            errors.append(f'{path}: {name} = {have:#x}, the 13.5 {struct}{"." + field if field else ""} gives {want:#x}')
    return errors, n


def load(root):
    facts = json.loads((root / FACTS).read_text())
    assert facts.get('kind') == 'gpu-g14-values', 'not a gpu-g14-values facts file'
    return facts, {f: (root / DIR / f).read_text() for f in FILES}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', type=Path, default=ROOT)
    a = ap.parse_args()
    errors, n = check(*load(a.root), a.root)
    for e in errors:
        print(f'FAIL: {e}')
    if errors:
        return 1
    print(f'PASS: {n} comparisons, {len(BINDINGS)} constants')
    return 0


if __name__ == '__main__':
    sys.exit(main())
