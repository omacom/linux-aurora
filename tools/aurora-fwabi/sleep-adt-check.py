#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the sleep profiles' power-state lists against the restore image's ADT.

Some suspend-to-RAM profiles (drivers/soc/apple/sleep-t*.h) carry "every
power-state word" lists, which the entry saves and lowers and the wake
restores. sleep-dt-check.py binds the lists that equal a PMGR instance of the
pmgr dtsi. The lists here are instead the PS words that the board's ADT (the
DeviceTree.<board>ap.im4p of the restore image) marks as OS-managed:

  pmgr1 (/arm-io/pmgr): "ps-regs" holds (reg index, offset, mask) triples.
      Bit k of the mask marks the PS word at offset + 8 * k of that reg as
      present. The list for reg index r is every marked word, in ADT order.
  pmgr2 (/arm-io/pmgr-child): "devices" holds 48-byte entries:
      u32 flags, ..., u32 at +16 = (block << 24) | offset, u32 at +24 = id << 16,
      name at +32. The list for block b is every entry with flag 0x10 (no_ps)
      clear and a nonzero id, in ADT order, except the CPU core domains
      (ECPU_n, PCPU_n) that the CPU sleep path owns.

The profiles' named power-state words (#define T6020_PSE_DISP0_BE 0x290) are
bound the same way where the DT has no node for them: each NAMED binding
takes every plain hex define of a prefix and finds the pmgr1 "devices" entry
of that name (48 bytes: u32 flags, ..., u8 at +10 = word index, u8 at +11 =
ps-regs triple index, name at +32; the word is at the triple's offset + 8 *
index of the triple's reg). On every named board the define must equal a
word of that name in the binding's reg. ALIASES names the few defines whose
name is not the ADT's.

T8132 (both lists) and T8122 (its "ps-aon" list) carry no list: their driver
reads every word the running board's own ADT marks in /arm-io/pmgr "ps-regs" at
the probe (.ps_adt), and iBoot's tree leaves out what a board doesn't have.
ADT_PROFILES names those: their header must not carry the list, and every board
of that PMGR here must have a nonempty one.

sleep-adt.json holds those per-board lists (and, for boards of a NAMED
binding, the reg and word of each name the headers ask for) with the build
they were read from,
regenerated from the restore image with --from-adt (the pinned release first,
then a later build for boards it does not carry); the check needs no restore
image. Each binding names the
boards whose list must equal the header's, as a set with no duplicates. Other
boards of the same SoC that differ are printed as notes: the profile is
SoC-wide and those boards are not proven by it.

Usage:
  tools/aurora-fwabi/sleep-adt-check.py [--root DIR]
  tools/aurora-fwabi/sleep-adt-check.py --from-adt --build BUILD DeviceTree.bin...
      (DeviceTree.bin = the im4p payload, e.g. ipsw extract --dtree, then
      ipsw img4 im4p extract)
"""
import argparse
import importlib.util
import json
import re
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SOC = 'drivers/soc/apple'
DATA = 'tools/aurora-fwabi/sleep-adt.json'

_spec = importlib.util.spec_from_file_location('sleep_dt_check', Path(__file__).with_name('sleep-dt-check.py'))
_dt = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_dt)
array = _dt.array

# (header under drivers/soc/apple, u32 array, ADT pmgr compatible, reg index / block, boards)
BINDINGS = [
    ('sleep-t6030.h', 't6030_ps_all', 'pmgr1,t6030', 0, ('j514s', 'j516s')),
    ('sleep-t6030.h', 't6030_ps_aon_all', 'pmgr1,t6030', 1, ('j514s', 'j516s')),
    ('sleep-t8152.h', 't8152_ps_all', 'pmgr2,t8152', 0, ('j804', 'j833ct', 'j873g')),
    ('sleep-t8152.h', 't8152_ps_aon_all', 'pmgr2,t8152', 1, ('j804', 'j833ct', 'j873g')),
]

# (header under drivers/soc/apple, struct apple_sleep_soc, ADT pmgr compatible, reg indexes
# the driver reads from the running board's ADT)
ADT_PROFILES = [
    ('sleep.c', 't8132_sleep_soc', 'pmgr1,t8132', (0, 1)),
    ('sleep-t8122.h', 't8122_sleep_soc', 'pmgr1,t8122', (1,)),
]
# The profile field each reg index fills
FIELDS = {0: 'ps_all', 1: 'ps_aon_all'}

CPU_CORE = re.compile(r'[EP]CPU_\d+')

T6020_BOARDS = ('j414s', 'j416s', 'j474s')
T6021_BOARDS = ('j414c', 'j416c', 'j475c', 'j475d', 'j180d')
T602X_PMGR = ('pmgr1,t6020', 'pmgr1,t6021')
T6030_BOARDS = ('j514s', 'j516s')

# (header under drivers/soc/apple, define prefix, ADT pmgr compatibles, ps-regs reg index, boards)
T600X_BOARDS = ('j314s', 'j316s', 'j314c', 'j316c', 'j375c', 'j375d')
T600X_PMGR = ('pmgr1,t6000', 'pmgr1,t6001')

NAMED = [
    # M1 Pro/Max/Ultra: the plain words on reg 0, AON_<name> on reg 1, EAST_<name> on reg 2.
    ('sleep-t6000.h', 'T6000_PS_', T600X_PMGR, 0, T600X_BOARDS),
    ('sleep-t6000.h', 'T6000_PS_AON_', T600X_PMGR, 1, T600X_BOARDS),
    ('sleep-t6000.h', 'T6000_PS_EAST_', T600X_PMGR, 2, T600X_BOARDS),
    ('sleep-t6020.h', 'T6020_PS_', T602X_PMGR, 0, T6020_BOARDS + T6021_BOARDS),
    ('sleep-t6020.h', 'T6020_PSA_', T602X_PMGR, 1, T6020_BOARDS + T6021_BOARDS),
    ('sleep-t6020.h', 'T6020_PSE_', T602X_PMGR, 2, T6020_BOARDS + T6021_BOARDS),
    ('sleep-t6020.h', 'T6020_PSG_', T602X_PMGR, 44, T6020_BOARDS + T6021_BOARDS),
    ('sleep-t6020.h', 'T6021_PSS_', T602X_PMGR, 3, T6021_BOARDS),
    ('sleep-t6030.h', 'T6030_PS_', ('pmgr1,t6030',), 0, T6030_BOARDS),
    ('sleep-t6030.h', 'T6030_AON_', ('pmgr1,t6030',), 1, T6030_BOARDS),
    # the GPU power-state block (ps-regs reg 44): AFR
    ('sleep-t6030.h', 'T6030_PS_GPU_', ('pmgr1,t6030',), 44, T6030_BOARDS),
]

# define -> ADT device name, where the define does not carry the ADT's name
ALIASES = {
    'T6020_PSA_LAST': 'MTP_DMA',
    'T6020_PSE_APCIE_GPSHR': 'APCIE_GPSHR_SYS',
}


def adt_parse(b, o=0):
    """(props, children), next offset for the ADT node at o."""
    nprops, nkids = struct.unpack_from('<II', b, o)
    o += 8
    props = {}
    for _ in range(nprops):
        name = b[o:o + 32].split(b'\0')[0].decode()
        size = struct.unpack_from('<I', b, o + 32)[0] & 0x7fffffff
        o += 36
        props[name] = b[o:o + size]
        o += (size + 3) & ~3
    kids = []
    for _ in range(nkids):
        kid, o = adt_parse(b, o)
        kids.append(kid)
    return (props, kids), o


def adt_child(node, *path):
    for name in path:
        node = next((k for k in node[1] if k[0].get('name', b'').split(b'\0')[0].decode() == name), None)
        if node is None:
            return None
    return node


def ps_lists(adt):
    """ADT bytes -> (pmgr compatible, {reg index / block: [PS word offsets]})."""
    root, _ = adt_parse(adt)
    child = adt_child(root, 'arm-io', 'pmgr-child')
    if child and child[0].get('compatible', b'').startswith(b'pmgr2,'):
        props = child[0]
        dev = props['devices']
        if len(dev) % 48:
            raise ValueError(f'pmgr-child devices: {len(dev)} bytes is not a whole number of 48-byte entries')
        out = {}
        for i in range(0, len(dev), 48):
            flags, _, _, _, word, _, ident, _ = struct.unpack_from('<8I', dev, i)
            name = dev[i + 32:i + 48].split(b'\0')[0].decode()
            if flags & 0x10 or not ident or CPU_CORE.fullmatch(name):
                continue
            out.setdefault(word >> 24, []).append(word & 0xffffff)
    else:
        pmgr = adt_child(root, 'arm-io', 'pmgr')
        if not pmgr or 'ps-regs' not in pmgr[0]:
            raise ValueError('no /arm-io/pmgr ps-regs and no pmgr2 /arm-io/pmgr-child')
        props = pmgr[0]
        regs = props['ps-regs']
        if len(regs) % 12:
            raise ValueError(f'pmgr ps-regs: {len(regs)} bytes is not a whole number of triples')
        out = {}
        for i in range(0, len(regs), 12):
            reg, off, mask = struct.unpack_from('<3I', regs, i)
            out.setdefault(reg, []).extend(off + 8 * k for k in range(32) if mask >> k & 1)
    return props['compatible'].split(b'\0')[0].decode(), out


def ps_names(adt, names):
    """ADT bytes -> {name: [[reg, word offset], ...]} for the pmgr1 devices of these names."""
    root, _ = adt_parse(adt)
    pmgr = adt_child(root, 'arm-io', 'pmgr')
    if not pmgr or 'ps-regs' not in pmgr[0] or 'devices' not in pmgr[0]:
        raise ValueError('no /arm-io/pmgr ps-regs and devices')
    regs, dev = pmgr[0]['ps-regs'], pmgr[0]['devices']
    if len(regs) % 12 or len(dev) % 48:
        raise ValueError('pmgr ps-regs or devices: not whole entries')
    triples = [struct.unpack_from('<3I', regs, i) for i in range(0, len(regs), 12)]
    out = {}
    for i in range(0, len(dev), 48):
        name = dev[i + 32:i + 48].split(b'\0')[0].decode()
        if name not in names or dev[i + 11] >= len(triples):
            continue
        reg, off, _ = triples[dev[i + 11]]
        out.setdefault(name, []).append([reg, off + 8 * dev[i + 10]])
    return out


def named_defines(root):
    """(header, define, ADT name, value, binding) for every plain hex define of a NAMED prefix.
    A define belongs to the longest NAMED prefix of its header; sleep-dt-check.py VALUES
    (values written to a word, not word offsets) are skipped."""
    out = []
    for bind in NAMED:
        header, prefix = bind[0], bind[1]
        text = (root / SOC / header).read_text()
        longer = [b[1] for b in NAMED if b[0] == header and len(b[1]) > len(prefix) and b[1].startswith(prefix)]
        for m in re.finditer(rf'^#define ({re.escape(prefix)}([A-Z0-9_]+))[ \t]+(0x[0-9a-fA-F]+)[ \t]*$', text, re.M):
            if m[1] in _dt.VALUES or any(m[1].startswith(x) for x in longer):
                continue
            out.append((header, m[1], ALIASES.get(m[1], m[2]), int(m[3], 16), bind))
    return out


def board_name(adt):
    root, _ = adt_parse(adt)
    return root[0]['target-type'].split(b'\0')[0].decode().lower()


def from_adt(paths, build, root):
    """Write each board's lists from these DeviceTree payloads into DATA, tagged with build.
    Boards not in this run keep their entry, so a board new in a later build can be added.
    Every payload left out is reported. A payload for a board already in DATA that no longer
    reads as a bound PMGR is an error and nothing is written, so no entry goes stale silently."""
    socs = {c for _, _, c, _, _ in BINDINGS} | {c for _, _, c, _ in ADT_PROFILES}
    named = {}
    for _, _, name, _, bind in named_defines(root):
        for c in bind[2]:
            named.setdefault(c, set()).add(name)
    path = root / DATA
    boards = json.loads(path.read_text())['boards'] if path.exists() else {}
    n, stale = 0, []
    for p in paths:
        adt = Path(p).read_bytes()
        try:
            board = board_name(adt)
        except (ValueError, KeyError, struct.error):
            print(f'SKIP {p}: no target-type')
            continue
        try:
            compat, lists = ps_lists(adt)
            names = ({k: [[r, hex(o)] for r, o in v] for k, v in sorted(ps_names(adt, named[compat]).items())}
                     if compat in named else None)
        except (ValueError, KeyError, struct.error) as e:
            why = f'does not parse: {e}'
        else:
            why = None if compat in socs or compat in named else f'{compat} has no binding'
        if why:
            if board in boards:
                stale.append(f'{p}: board {board} is in {DATA} but its ADT {why}')
            else:
                print(f'SKIP {p}: {why}')
            continue
        entry = {'build': build, 'pmgr': compat}
        if compat in socs:
            entry['ps'] = {str(r): [hex(x) for x in v] for r, v in sorted(lists.items())}
        if compat in named:
            entry['names'] = names
        boards[board] = entry
        n += 1
    if stale:
        for s in stale:
            print('ERROR', s)
        print(f'{DATA} not written')
        return 1
    lines = [f' {json.dumps(k)}: {json.dumps(v)}' for k, v in sorted(boards.items())]
    path.write_text('{"boards": {\n%s\n}}\n' % ',\n'.join(lines))
    print(f'{n} boards from build {build} -> {DATA}')
    return 0


def check(root):
    data = json.loads((root / DATA).read_text())
    boards = data['boards']
    errors, notes, failed = [], [], set()
    for header, name, compat, reg, want_boards in BINDINGS:
        n_err = len(errors)
        try:
            have = array((root / SOC / header).read_text(), name)
        except ValueError as e:
            errors.append(f'{header}: {e}')
            failed.add(name)
            continue
        if have is None:
            errors.append(f'{header}: {name} not found')
            failed.add(name)
            continue
        if len(set(have)) != len(have):
            errors.append(f'{header}: {name} lists a word twice')
        for board in want_boards:
            b = boards.get(board)
            if not b or b['pmgr'] != compat or str(reg) not in b['ps']:
                errors.append(f'{name}: board {board} has no {compat} list {reg} in {DATA}')
                continue
            want = [int(x, 16) for x in b['ps'][str(reg)]]
            missing, extra = sorted(set(want) - set(have)), sorted(set(have) - set(want))
            if missing or extra:
                errors.append(f'{header}: {name} != {board} ADT {compat} list {reg}: missing '
                              f'{[hex(x) for x in missing]}, not in the ADT {[hex(x) for x in extra]}')
        for board, b in boards.items():
            if board in want_boards or b['pmgr'] != compat:
                continue
            want = {int(x, 16) for x in b['ps'].get(str(reg), [])}
            if want != set(have):
                notes.append(f'{name}: {board} differs: ADT only {sorted(hex(x) for x in want - set(have))}, '
                             f'list only {sorted(hex(x) for x in set(have) - want)}')
        if len(errors) != n_err:
            failed.add(name)
    errors += named(root, boards)[0]
    errors += check_adt_profiles(root, boards)
    return errors, notes, failed


def named(root, boards=None):
    """(errors, bound (header, define) pairs) of the NAMED bindings."""
    if boards is None:
        boards = json.loads((root / DATA).read_text())['boards']
    errors, bound = [], set()
    defs = named_defines(root)
    for bind in NAMED:
        if not any(d[4] is bind for d in defs):
            errors.append(f'{bind[0]}: no {bind[1]}* defines')
    for header, define, name, value, (_, _, compats, reg, want_boards) in defs:
        bad = []
        for board in want_boards:
            b = boards.get(board)
            if not b or b['pmgr'] not in compats or 'names' not in b:
                bad.append(f'board {board} has no {"/".join(compats)} names in {DATA}')
                continue
            words = [(r, int(o, 16)) for r, o in b['names'].get(name, [])]
            if (reg, value) not in words:
                bad.append(f'{board} ADT {name} = {[(r, hex(o)) for r, o in words]}, not reg {reg} {value:#x}')
        if bad:
            errors += [f'{header}: {define}: {x}' for x in bad]
        else:
            bound.add((header, define))
    return errors, bound


def profile(text, name):
    """The top level of `static const struct apple_sleep_soc <name> = { ... };`, or None."""
    text = _dt.strip_comments(text)
    m = re.search(rf'static const struct apple_sleep_soc {re.escape(name)}\s*=\s*\{{', text)
    return _dt.top_level(_dt.block(text, m.end() - 1)) if m else None


def check_adt_profiles(root, boards):
    """Each ADT_PROFILES profile reads its lists from the ADT, and every board has them."""
    errors = []
    for header, name, compat, regs in ADT_PROFILES:
        body = profile((root / SOC / header).read_text(), name)
        if body is None:
            errors.append(f'{header}: {name} not found')
            continue
        if not re.search(r'\.ps_adt\s*=\s*true\s*,', body):
            errors.append(f'{header}: {name} does not set .ps_adt')
        for reg in regs:
            if re.search(rf'\.{FIELDS[reg]}\s*=', body):
                errors.append(f'{header}: {name} carries .{FIELDS[reg]}, which the probe reads from the ADT')
        owners = sorted(b for b, v in boards.items() if v['pmgr'] == compat)
        if not owners:
            errors.append(f'{name}: no {compat} board in {DATA}')
        for board in owners:
            for reg in regs:
                if not boards[board]['ps'].get(str(reg)):
                    errors.append(f'{name}: board {board} ADT {compat} marks no word in list {reg}')
    return errors


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', type=Path, default=ROOT)
    ap.add_argument('--from-adt', action='store_true')
    ap.add_argument('--build')
    ap.add_argument('adt', nargs='*')
    a = ap.parse_args()
    if a.from_adt:
        if not a.build or not a.adt:
            ap.error('--from-adt needs --build and DeviceTree payloads')
        return from_adt(a.adt, a.build, a.root)
    errors, notes, failed = check(a.root)
    for n in notes:
        print('NOTE', n)
    for e in errors:
        print('MISMATCH', e)
    print(f'{len(BINDINGS) - len(failed)}/{len(BINDINGS)} power-state lists equal the ADT, '
          f'{len(named(a.root)[1])}/{len(named_defines(a.root))} named power-state words equal it')
    print(f'{len(ADT_PROFILES)} profiles read theirs from the running board\'s ADT')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
