#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the M5 Pro/Max InitData offsets in drivers/gpu/drm/asahi/g17/fw/m5/initdata.rs against
drivers/gpu/drm/asahi/gpu-m5-layout.json.

The facts list the words the macOS 27.0 (26A428) and 27.2 (26B123) GPU drivers for the M5 Pro and Max use in the HW data,
power policy, status B and status config objects. This check proves:

  WORDS  every offset in WORDS is a word of that width in 26A428, and in 26B123 where the driver's bands move it;
         no two constants of one object share or overlap a word. This includes the M5 Pro/Max power-target
         block (+0x150/+0x154/+0x16c); the common-interface block's reason word +0x144 is no word here
  BANDS  M5_26B123_POLICY_BANDS and M5_26B123_STATUS_CONFIG_BANDS are in order without gaps, each band ends after it
         starts, the last ends at the object's own size constant (SIZES, resolved through the 26A428 allocation size
         table), and they move every 26A428 word
         of the object to a 26B123 word of the same width; the other 26B123 words are those in ADDED.
         Both drivers leave policy 0x491c..0x49b8 alone, so that band's shift is not proven

Usage: tools/aurora-fwabi/gpu-m5-layout-check.py
"""
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / 'drivers/gpu/drm/asahi'
FACTS = DRIVER / 'gpu-m5-layout.json'
SOURCE = 'g17/fw/m5/initdata.rs'
BANDS = {'policy': 'M5_26B123_POLICY_BANDS', 'status_config': 'M5_26B123_STATUS_CONFIG_BANDS'}
# The size constant the last band of each object must end at (the 26A428 size, which the bands map from).
SIZES = {'policy': 'M5_POLICY_SIZE', 'status_config': 'M5_STATUS_CONFIG_SIZE'}
ALLOC_TABLE = 'ABI_ALLOCATION_SIZES_26A428_M5'
# The words 26B123 adds to the objects, at 26B123 offsets.
ADDED = {'policy': {(0x492c, 4)}, 'status_config': {(0x5d8, 4), (0x60c, 4), (0x670, 4)}}
# (constant, object, width)
WORDS = [('M5_HW_AUX_PERF_STATE', 'hw_data', 4), ('M5_HW_CORE_SLOTS', 'hw_data', 4), ('M5_HW_ENABLED_CORES', 'hw_data', 4),
         ('M5_HW_PAUSE_TIMEOUT_US', 'hw_data', 4), ('M5_KICK_SHARED_POINTER', 'hw_data', 8),
         ('M5_POLICY_MAXIMUM_POWER', 'policy', 4), ('M5_POLICY_STATE_PTR', 'policy', 8),
         ('M5_POLICY_AON_PTD_PTR', 'policy', 8),
         ('M5_RECOVERY_SLOT_WORD', 'status_b', 4), ('M5_RECOVERY_REASON', 'status_b', 4),
         ('M5_RECOVERY_DETAIL', 'status_b', 8), ('M5_RECOVERY_STATE', 'status_b', 4),
         ('M5_HOST_RECOVERY', 'status_b', 4), ('M5_PROGRESS', 'status_b', 4),
         ('M5_STATUS_CONFIG_HISTORY', 'status_config', 8), ('M5_STATUS_CONFIG_HISTORY_GENERATION', 'status_config', 4),
         ('M5_STATUS_CONFIG_LINK_WORD', 'status_config', 4), ('M5_STATUS_CONFIG_LINK_PTR', 'status_config', 8),
         ('M5PRO_STATUS_CONFIG_POWER_TARGET_ENABLE', 'status_config', 4),
         ('M5PRO_STATUS_CONFIG_POWER_TARGET_MW', 'status_config', 4),
         ('M5PRO_STATUS_CONFIG_POWER_TARGET_REASON', 'status_config', 4)]
BINDINGS = sorted((SOURCE, name) for name, *_ in WORDS)


def die(what):
    raise SystemExit(f'gpu-m5-layout-check: {what}')


def const(text, name):
    m = re.search(rf'const {name}: usize = (\w+);', text)
    return int(m[1], 0) if m else die(f'no constant {name}')


def size(text, name):
    """value of a size constant: a literal, or an entry of the 26A428 allocation size table (which
    gpu-fw-facts.json binds) indexed by an ALLOC_ constant."""
    m = re.search(rf'const {name}: usize =\s*(\w+)(?:\[(\w+)\])?;', text)
    if not m:
        die(f'no constant {name}')
    if m[2] is None:
        return int(m[1], 0)
    if m[1] != ALLOC_TABLE:
        die(f'{name} indexes {m[1]}, not {ALLOC_TABLE}')
    t = re.search(rf'const {ALLOC_TABLE}: \[usize; \d+\] = \[(.*?)\];', text, re.S)
    table = [int(x, 0) for x in re.findall(r'0x[0-9a-fA-F]+|\d+', t[1])] if t else die(f'no {ALLOC_TABLE}')
    return table[const(text, m[2])]


def bands(text, name):
    """([(start, end, delta)], name of the last band's end or None); a named end is resolved by size()."""
    m = re.search(rf'const {name}: &\[LayoutBand\] = &\[(.*?)\];', text, re.S)
    found = re.findall(r'band\((\w+), (\w+), (-?\w+), ', m[1]) if m else []
    if not found:
        die(f'no bands {name}')
    named = [e for _, e, _ in found if e[0].isalpha()]
    if named[:-1] or (named and found[-1][1] != named[-1]):
        die(f'{name}: only the last band may end at a named size')
    return ([(int(a, 0), size(text, e) if e[0].isalpha() else int(e, 0), int(d, 0)) for a, e, d in found],
            named[-1] if named else None)


def move(runs, at):
    return next((at + d for start, end, d in runs if start <= at < end), None)


def check(text, facts):
    """(errors, number of facts compared)."""
    errors, compared = [], 0
    words = {b['build']: {o: {(int(at, 16), w) for at, w in ff} for o, ff in b['objects'].items()}
             for b in facts['builds']}
    old, new = words['26A428'], words['26B123']
    ends = {}
    runs = {}
    for o, n in BANDS.items():
        runs[o], ends[o] = bands(text, n)

    def need(ok, message):
        nonlocal compared
        compared += 1
        if not ok:
            errors.append(message)

    for o, name in BANDS.items():
        joined = all(a[1] == b[0] for a, b in zip(runs[o], runs[o][1:]))
        need(runs[o][0][0] == 0 and joined, f'{name} has a gap or an overlap')
        need(all(start < end for start, end, _ in runs[o]), f'{name} has a band that ends before it starts')
        need(ends[o] == SIZES[o], f'{name} ends at {ends[o]}, not at the object size {SIZES[o]}')
        need(max(at + width for at, width in old[o]) <= runs[o][-1][1],
             f'{name}: a 26A428 word lies past the end of the last band')
        for at, width in sorted(old[o]):
            to = move(runs[o], at)
            need((to, width) in new[o], f'{name}: the 26A428 {width}-byte word {at:#x} is not a 26B123 word at '
                 f'{to:#x}' if to is not None else f'{name}: {at:#x} is in no band')
        added = new[o] - {(move(runs[o], at), width) for at, width in old[o]}
        need(added == ADDED[o], f'{name}: 26B123 words no 26A428 word moves to: {sorted(map(hex, dict(added)))}')
    spans = {}
    for name, o, width in WORDS:
        spans.setdefault(o, []).append((const(text, name), width, name))
    for o, s in spans.items():
        s.sort()
        for (a, w, n), (b, _, m) in zip(s, s[1:]):
            need(a + w <= b, f'{n} {a:#x} and {m} {b:#x} share a {o} word')
    for name, o, width in WORDS:
        at = const(text, name)
        need((at, width) in old[o], f'{name} {at:#x} is not a {width}-byte 26A428 {o} word')
        to = move(runs[o], at) if o in runs else at
        need((to, width) in new[o], f'{name} {at:#x}, {to and hex(to)} in 26B123, is not a {width}-byte {o} word there')
    return errors, compared


def load():
    return re.sub(r'//[^\n]*', '', (DRIVER / SOURCE).read_text())


def main():
    errors, compared = check(load(), json.loads(FACTS.read_text()))
    for e in errors:
        print(f'FAIL: {e}')
    print(f'{"FAIL" if errors else "PASS"}: {compared} M5 Pro/Max InitData words against the macOS driver')
    return bool(errors)


if __name__ == '__main__':
    sys.exit(main())
