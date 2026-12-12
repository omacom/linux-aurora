#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Generate the ANE firmware build table from drivers/accel/ane/ane-fw-facts.json.

Each fact entry (SoC, macOS build) gives what iBoot preloads (TEXT and DATA
sizes, TEXT IOVA; DATA follows TEXT), the TEXT sections the loader fills
(env) and the code pin (SHA-256 of TEXT with those sections zeroed). The
generator prints, per entry, the code-pin array and the platform fields:

    static const u8 ane_<soc>_code_<build>[] = { ... };
    .preload_dva = { TEXT, TEXT + text_size },
    .preload_size = { text_size, data_size },
    .text_code_pin = ane_<soc>_code_<build>,
    .text_env = { { off, len }, ... },

An entry may carry "alt": {"build", "also", "code_pin"}: a second build that
shares the preload and env layout but has its own code pin (a device-only
restore image). It becomes ane_<soc>_code_<alt build> and .text_code_pin_alt.

--check FILE compares every entry with the hand-written table in FILE
(ane_fw_platform.c): the pin bytes and the platform initializer that points
at the pin, including its alt pin. An alt pin in the driver that the facts do
not record fails the check. Phase 1 of the move to generated tables: the facts must equal
what the driver carries today before any table is replaced.

Usage: tools/aurora-fwabi/ane-fw-gen.py [--facts JSON] [--check FILE]
"""
import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def num(x):
    return int(x, 0) if isinstance(x, str) else x


def load(path):
    out = []
    facts = json.loads(Path(path).read_text())
    assert facts.get('kind') == 'ane', f"{path}: not an ANE facts file (kind {facts.get('kind')!r})"
    for e in facts['builds']:
        pin = bytes.fromhex(e['code_pin'])
        assert len(pin) == 32, f"{e['soc']} {e['build']}: code pin is not 32 bytes"
        text, data, dva = num(e['text_size']), num(e['data_size']), num(e['text_dva'])
        env = [(num(o), num(n)) for o, n in e['env']]
        for o, n in env:
            assert o + n <= text, f"{e['soc']} {e['build']}: env {o:#x}+{n:#x} past TEXT {text:#x}"
        alt = None
        if 'alt' in e:
            alt = {'name': f"ane_{e['soc']}_code_{e['alt']['build']}", 'pin': bytes.fromhex(e['alt']['code_pin'])}
            assert len(alt['pin']) == 32, f"{e['soc']} {e['alt']['build']}: alt code pin is not 32 bytes"
            assert alt['pin'] != pin, f"{e['soc']} {e['alt']['build']}: alt code pin equals the main pin"
        out.append({'name': f"ane_{e['soc']}_code_{e['build']}", 'pin': pin, 'text': text, 'data': data,
                    'dva': (dva, dva + text), 'env': env, 'alt': alt})
    return out


def pin_array(name, pin):
    rows = [', '.join(f'0x{x:02x}' for x in pin[i:i + 8]) for i in range(0, 32, 8)]
    return [f"static const u8 {name}[] = {{"] + [f'\t{r},' for r in rows] + ['};', '']


def emit(b):
    env = ', '.join(f'{{ {o:#x}, {n:#x} }}' for o, n in b['env'])
    alt = b['alt']
    return '\n'.join(pin_array(b['name'], b['pin']) + (pin_array(alt['name'], alt['pin']) if alt else []) +
                     [f"\t.preload_dva = {{ {b['dva'][0]:#x}, {b['dva'][1]:#x} }},",
                      f"\t.preload_size = {{ {b['text']:#x}, {b['data']:#x} }},",
                      f"\t.text_code_pin = {b['name']},"] +
                     ([f"\t.text_code_pin_alt = {alt['name']},"] if alt else []) +
                     [f'\t.text_env = {{ {env} }},', ''])


def pin_bytes(src, name):
    m = re.search(rf'static const u8 {name}\[\]\s*=\s*\{{([^}}]*)\}}', src)
    assert m, f'{name}: no such pin array'
    return bytes(int(x, 16) for x in re.findall(r'0x([0-9a-fA-F]{2})', m[1]))


def hand(src, name):
    """The pin bytes and the fields of the initializer whose text_code_pin is @name."""
    pin = pin_bytes(src, name)
    init = None
    for blk in re.finditer(r'struct ane_fw_platform \w+ = \{(.*?)\n\};', src, re.S):
        if re.search(rf'\.text_code_pin\s*=\s*{name}\s*,', blk[1]):
            init = blk[1]
    assert init, f'{name}: no platform uses it as text_code_pin'

    def pair(field):
        f = re.search(rf'\.{field}\s*=\s*\{{\s*(0x[0-9a-fA-F]+)\s*,\s*(0x[0-9a-fA-F]+)\s*\}}', init)
        assert f, f'{name}: no {field}'
        return int(f[1], 16), int(f[2], 16)

    env = re.search(r'\.text_env\s*=\s*\{((?:\s*\{[^{}]*\}\s*,?)*)\s*\}', init)
    assert env, f'{name}: no text_env'
    envs = [(int(o, 16), int(n, 16)) for o, n in re.findall(r'\{\s*(0x[0-9a-fA-F]+)\s*,\s*(0x[0-9a-fA-F]+)\s*\}', env[1])]
    alt = re.search(r'\.text_code_pin_alt\s*=\s*(\w+)\s*,', init)
    alt = {'name': alt[1], 'pin': pin_bytes(src, alt[1])} if alt else None
    return {'pin': pin, 'dva': pair('preload_dva'), 'size': pair('preload_size'), 'env': envs, 'alt': alt}


def check(builds, src):
    for b in builds:
        h = hand(src, b['name'])
        assert h['pin'] == b['pin'], f"{b['name']}: code pin differs"
        assert h['size'] == (b['text'], b['data']), f"{b['name']}: preload_size {h['size']} != facts"
        assert h['dva'] == b['dva'], f"{b['name']}: preload_dva {h['dva']} != facts"
        assert h['env'] == b['env'], f"{b['name']}: text_env {h['env']} != facts {b['env']}"
        assert (h['alt'] or {}).get('name') == (b['alt'] or {}).get('name'), \
            f"{b['name']}: text_code_pin_alt {h['alt'] and h['alt']['name']} != facts {b['alt'] and b['alt']['name']}"
        assert h['alt'] == b['alt'], f"{b['name']}: alt code pin {b['alt']['name']} differs"
        extra = f", alt {b['alt']['name']}" if b['alt'] else ''
        print(f"{b['name']}: generated == hand (pin, preload_dva, preload_size, text_env{extra})")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--facts', default=str(ROOT / 'drivers/accel/ane/ane-fw-facts.json'))
    ap.add_argument('--check', metavar='FILE')
    a = ap.parse_args()
    builds = load(a.facts)
    if a.check:
        check(builds, Path(a.check).read_text())
    else:
        sys.stdout.write('\n'.join(emit(b) for b in builds))


if __name__ == '__main__':
    main()
