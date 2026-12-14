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

  pmgr1 without "ps-regs" (T6040, T8140, T8142, T6050): "devices" is in the pmgr2
      form, "ps-groups" (12-byte entries) naming each block's reg. T6040
      binds only named offsets, with explicit PS_ names per block. For the
      other profiles each block's
      words are kept as "ps" (OS-managed), "no_ps" (flag 0x10) and "cores".
      ADT_WORDS lists them differently from the bindings above: every word a
      list carries must be in the ADT, and every OS-managed word of the ADT in
      the list. T6050's lists leave more out, so there every word of the ADT
      must be in the list or in the driver's own no_ps table. KNOWN and
      UNLISTED name the few exceptions with the reason.

T8132 (both lists) and T8122 (its "ps-aon" list) carry no list: their driver
reads every word the running board's own ADT marks in /arm-io/pmgr "ps-regs" at
the probe (.ps_adt), and iBoot's tree leaves out what a board doesn't have.
ADT_PROFILES names those: their header must not carry the list, and every board
built for the profile must have a nonempty list without duplicate words.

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
DTBS = Path(_dt.DTS) / 'Makefile'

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

CPU_CORE = re.compile(r'[EMP]CPU\d?_\d+')

T6050_BLOCKS = {'T6050_PS0': 0, 'T6050_PS1': 1, 'T6050_PS_AON': 2, 'T6050_PS_GPX': 3, 'T6050_PS_MEDIA': 4,
                'T6050_PS_GFX_AON': 5}

# (header under drivers/soc/apple, u32 array, ADT pmgr compatible, block (None: the words name their own),
# boards). A list with a block: ADT's OS-managed words <= list <= ADT's words.
# A list without one: list + t6050_no_ps == ADT's words except the cores.
ADT_WORDS = [
    ('sleep.c', 't8140_ps_all', 'pmgr1,t8140', 0, ('j700',)),
    ('sleep.c', 't8140_ps_aon_all', 'pmgr1,t8140', 1, ('j700',)),
    ('sleep.c', 't8142_ps_all', 'pmgr1,t8142', 0, ('j704', 'j813', 'j815')),
    ('sleep.c', 't8142_ps_aon_all', 'pmgr1,t8142', 1, ('j704', 'j813', 'j815')),
    ('sleep-t6050-tables.h', 't6050_ps_all', 'pmgr1,t6050', None, ('j714s', 'j716s')),
    ('sleep-t6050-tables.h', 't6050_j716c_ps_all', 'pmgr1,t6050', None, ('j714c', 'j716c')),
]
NO_PS = ('sleep-t6050.h', 't6050_no_ps')
# array -> words it may carry that the restore image's ADT has no device for
KNOWN = {
    # the Neural Engine's TDBASE and MPM words: T8142's ADT has them at the same place, and the power-gate polls
    # taken from macOS (t8140_ps_engine_polled) name them. Open question, linux#5253.
    't8140_ps_all': {(0, 0xc008), (0, 0xc010)},
    # ANE_SYS, which this ADT lists no device for, only for the words under it
    't6050_ps_all': {(1, 0x3a8)},
    't6050_j716c_ps_all': {(1, 0x3a8)},
}
# ADT words no T6050 list or no_ps table has: NUB_GFX_SRAM, outside the block's mapped words
UNLISTED = {(5, 0x4000)}

T6020_BOARDS = ('j414s', 'j416s', 'j474s')
T6021_BOARDS = ('j414c', 'j416c', 'j475c', 'j475d', 'j180d')
T602X_PMGR = ('pmgr1,t6020', 'pmgr1,t6021')
T6030_BOARDS = ('j514s', 'j516s')
T6040_BOARDS = ('j614s', 'j616s', 'j773s')
# T6040 shares the PS_ prefix across two blocks, state values and masks.
# Require each offset by name so a missing or changed define fails the check.
T6040_SOC = ('PS_FAB2_SOC',)
T6040_EAST = ('PS_SIO_FIRST', 'PS_SIO_LAST', 'PS_ANS', 'PS_APCIE_ST0', 'PS_APCIE_ST1',
              'PS_APCIE_SYS_ST0', 'PS_APCIE_SYS_ST1', 'PS_APCIE_PHY_SW', 'PS_DISP_FE',
              'PS_DISP_SYS', 'PS_APCIE_GP', 'PS_APCIE_SYS_GP')
GROUPED = [
    ('sleep-t6040.h', T6040_SOC, ('pmgr1,t6041',), 0, T6040_BOARDS),
    ('sleep-t6040.h', T6040_EAST, ('pmgr1,t6041',), 1, T6040_BOARDS),
]

# (header, define prefix or tuple of names, ADT pmgr compatibles, reg index or block, boards)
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
    # the block in place of the reg
    ('sleep-t8152.h', 'T8152_PS_', ('pmgr2,t8152',), 0, ('j804', 'j833ct', 'j873g')),
    ('sleep-t8152.h', 'T8152_PS_AON_', ('pmgr2,t8152',), 1, ('j804', 'j833ct', 'j873g')),
] + GROUPED

# define -> ADT device name, where the define does not carry the ADT's name
ALIASES = {
    'T6020_PSA_LAST': 'MTP_DMA',
    'T6020_PSE_APCIE_GPSHR': 'APCIE_GPSHR_SYS',
    'PS_SIO_FIRST': 'I2C0',
    'PS_SIO_LAST': 'UART6',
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


def devices2(props):
    """(flags, block, word offset, id, name) of each entry of a pmgr2-form "devices"."""
    dev = props['devices']
    if len(dev) % 48:
        raise ValueError(f'devices: {len(dev)} bytes is not a whole number of 48-byte entries')
    for i in range(0, len(dev), 48):
        flags, _, _, _, word, _, ident, _ = struct.unpack_from('<8I', dev, i)
        yield flags, word >> 24, word & 0xffffff, ident, dev[i + 32:i + 48].split(b'\0')[0].decode()


def ps_words(adt):
    """ADT bytes -> {'ps' / 'no_ps' / 'cores': {block: [PS word offsets]}} of a pmgr1 with pmgr2-form devices,
    or None. A no_ps entry at offset 0 of block 0 is a virtual device without a word."""
    root, _ = adt_parse(adt)
    pmgr = adt_child(root, 'arm-io', 'pmgr')
    if not pmgr or 'ps-regs' in pmgr[0] or 'ps-groups' not in pmgr[0]:
        return None
    out = {}
    for flags, block, off, ident, name in devices2(pmgr[0]):
        no_ps = flags & 0x10
        if no_ps and not (block or off):
            continue
        kind = 'cores' if CPU_CORE.fullmatch(name) else 'no_ps' if no_ps else 'ps'
        words = out.setdefault(kind, {}).setdefault(block, [])
        if off not in words:
            words.append(off)
    return out


def ps_lists(adt):
    """ADT bytes -> (pmgr compatible, {reg index / block: [PS word offsets]})."""
    root, _ = adt_parse(adt)
    child = adt_child(root, 'arm-io', 'pmgr-child')
    if child and child[0].get('compatible', b'').startswith(b'pmgr2,'):
        props = child[0]
        out = {}
        for flags, block, off, ident, name in devices2(props):
            if flags & 0x10 or not ident or CPU_CORE.fullmatch(name):
                continue
            out.setdefault(block, []).append(off)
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
    """ADT bytes -> {name: [[reg / block, word offset], ...]} for the PMGR devices of these names."""
    root, _ = adt_parse(adt)
    child = adt_child(root, 'arm-io', 'pmgr-child')
    pmgr = adt_child(root, 'arm-io', 'pmgr')
    if child and child[0].get('compatible', b'').startswith(b'pmgr2,'):
        devices = child[0]
    elif pmgr and 'ps-regs' not in pmgr[0] and 'ps-groups' in pmgr[0]:
        devices = pmgr[0]
    else:
        devices = None
    if devices is not None:
        out = {}
        for _, block, off, _, name in devices2(devices):
            if name in names:
                out.setdefault(name, []).append([block, off])
        return out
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
    """(header, define, ADT name, value, binding) for each plain hex define selected by NAMED.
    A define belongs to the longest NAMED prefix of its header; sleep-dt-check.py VALUES
    (values written to a word, not word offsets) are skipped."""
    out = []
    for bind in NAMED:
        header, prefix = bind[0], bind[1]
        text = (root / SOC / header).read_text()
        if isinstance(prefix, tuple):
            values = _dt.defines(_dt.strip_comments(text), 'PS_')
            for define in prefix:
                if define in values:
                    name = ALIASES.get(define, define.removeprefix('PS_'))
                    out.append((header, define, name, values[define], bind))
            continue
        longer = [p for h, p, *_ in NAMED if h == header and isinstance(p, str) and p != prefix and p.startswith(prefix)]
        for m in re.finditer(rf'^#define ({re.escape(prefix)}([A-Z0-9_]+))[ \t]+(0x[0-9a-fA-F]+)[ \t]*$', text, re.M):
            if m[1] in _dt.VALUES or any(m[1].startswith(x) for x in longer):
                continue
            out.append((header, m[1], ALIASES.get(m[1], m[2]), int(m[3], 16), bind))
    return out


def board_name(adt):
    root, _ = adt_parse(adt)
    return root[0]['target-type'].split(b'\0')[0].decode().lower()


# The T604x wake controller has eight full registers and 14 valid bits in
# the last one (WAKE_MAX_ID and WAKE_LAST_MASK in t6041-sleep.c). The ADT
# names enabled sources only, so its highest ID does not give the width.
T604X_WAKE_BITS = 8 * 32 + 14
T604X_WAKE_WORDS = (T604X_WAKE_BITS + 31) // 32


def t6040_wake_mask(ids):
    """Start with all implemented sources masked and clear each enabled bit."""
    if not isinstance(ids, list) or not ids:
        raise ValueError('missing AP wake IDs')
    mask = (1 << T604X_WAKE_BITS) - 1
    for i in ids:
        if type(i) is not int or not 0 <= i < T604X_WAKE_BITS or not (mask & (1 << i)):
            raise ValueError(f'invalid or repeated AP wake ID {i!r}')
        mask &= ~(1 << i)
    return [(mask >> (32 * w)) & 0xffffffff for w in range(T604X_WAKE_WORDS)]


def check_t6040_wake(root, boards):
    text = _dt.strip_comments((root / SOC / 'sleep-t6040.h').read_text())
    counts = re.findall(r'^#define[ \t]+AOP_WAKE_WORDS[ \t]+(.+?)\s*$', text, re.M)
    if counts != [str(T604X_WAKE_WORDS)]:
        return ['sleep-t6040.h: unexpected wake mask width (AOP_WAKE_WORDS)']
    try:
        have = array(text, 't6040_wake_mask', 'AOP_WAKE_WORDS')
    except ValueError as e:
        return [str(e)]
    errors = []
    for board in T6040_BOARDS:
        entry = boards.get(board, {})
        try:
            want = t6040_wake_mask(entry.get('wake_ids'))
        except ValueError as e:
            errors.append(f'{board}: {e}')
            continue
        if entry.get('pmgr') != 'pmgr1,t6041' or have != want:
            errors.append(f't6040_wake_mask differs from {board} ADT')
    return errors


# The hardware supplies locations. The driver chooses this column order
# to shut down children before their parents.
ATC_COLUMNS = ('CIO_USB', 'CIO_PCIE', 'CIO', 'PCIE', 'COMMON')
CPU_TABLES = ('t6040_cluster_first_bit', 't6040_cpu_start_first_bit', 't6040_cluster_slots', 'slots')


def cpu_slots(tree):
    """Full restore layout. A harvested live tree may leave holes in cpu-id."""
    cpus = adt_child(tree, 'cpus')
    if not cpus or not cpus[1]:
        raise ValueError('no CPU slots')
    records = []
    for props, _ in cpus[1]:
        cluster, core, cpu, reg = (struct.unpack('<I', props[k])[0] for k in
                                   ('cluster-id', 'cluster-core-id', 'cpu-id', 'reg'))
        mask = struct.unpack('<III', props['function-enable_core'])[2]
        if cpu >= 32 or mask != 1 << cpu or reg != (cluster << 8 | core):
            raise ValueError(f'inconsistent CPU start bit or register for CPU {cpu}')
        records.append((cluster, core, cpu))
    slots = []
    for index, (cluster, core, cpu) in enumerate(sorted(records)):
        if cluster == len(slots):
            slots.append(0)
        if cluster >= len(slots) or slots[cluster] != core or cpu != index:
            raise ValueError(f'non-contiguous restore CPU slots at CPU {cpu}')
        slots[cluster] += 1
    return slots


def atc_words(pmgr):
    """Each port has five managed words in the SOC bank. Ignore MiniPMGR."""
    ports = {}
    seen = set()
    for flags, block, offset, _, name in devices2(pmgr):
        m = re.fullmatch(r'ATC(\d+)_(\w+)', name)
        if not m or m[2] not in ATC_COLUMNS:
            continue
        row = ports.setdefault(int(m[1]), {})
        if flags & 0x10 or block or offset > 0xffff or offset in seen or m[2] in row:
            raise ValueError(f'invalid SOC word for {name}')
        seen.add(offset)
        row[m[2]] = offset
    if not ports or set(ports) != set(range(len(ports))):
        raise ValueError('missing SOC ATC ports')
    if any(set(row) != set(ATC_COLUMNS) for row in ports.values()):
        raise ValueError('incomplete SOC ATC port')
    return [[ports[i][col] for col in ATC_COLUMNS] for i in range(len(ports))]


def check_t6040_topology(root, boards):
    text = _dt.strip_comments((root / SOC / 'sleep-t6040.h').read_text())
    try:
        # The validity check has its own function-local slots array.
        valid = re.search(r'static bool t6040_sleep_cpu_valid\(u64 mpidr\)\s*\{', text)
        if not valid:
            return ['missing t6040_sleep_cpu_valid']
        body = _dt.block(text, valid.end() - 1)
        cpu = {k: array(body if k == 'slots' else text, k, ctype='u8') for k in CPU_TABLES}
        table = re.findall(
            r'static const u16 t6040_atc_words\[(\d+)\]\[(\d+)\]\s*=\s*\{(.*?)\};', text, re.S)
        if len(table) != 1:
            return ['expected one t6040_atc_words initializer']
        rows, cols, body = table[0]
        row = r'\s*\{([^{}]+)\}\s*,'
        if re.sub(row, '', body).strip() or cols != str(len(ATC_COLUMNS)):
            return ['invalid t6040_atc_words initializer or width']
        words = [_dt.literal_values(s, 't6040_atc_words') for s in re.findall(row, body)]
        if rows != str(len(words)) or any(len(r) != len(ATC_COLUMNS) for r in words):
            return ['unexpected t6040_atc_words row count']
        common = array(text, 't6040_atc_common', rows, ctype='u16')
    except ValueError as e:
        return [f'invalid T6040 CPU or ATC table: {e}']
    errors = []
    for board in T6040_BOARDS:
        entry = boards.get(board, {})
        slots, atc = entry.get('cpu_slots'), entry.get('atc_words')
        if (entry.get('pmgr') != 'pmgr1,t6041' or not isinstance(slots, list) or not slots or
                any(type(n) is not int or n <= 0 for n in slots) or not atc):
            errors.append(f'{board}: invalid CPU or ATC topology')
            continue
        starts = [sum(slots[:n]) for n in range(len(slots))]
        for name, have in cpu.items():
            if have != (starts if name.endswith('_first_bit') else slots):
                errors.append(f'{name} differs from {board} CPU slots')
        if words != atc or any(type(x) is not int for row in atc for x in row):
            errors.append(f't6040_atc_words differs from {board} ADT')
        elif common != [r[ATC_COLUMNS.index('COMMON')] for r in atc]:
            errors.append(f't6040_atc_common differs from {board} ADT')
    return errors


def from_adt(paths, build, root):
    """Write each board's lists from these DeviceTree payloads into DATA, tagged with build.
    Boards not in this run keep their entry, so a board new in a later build can be added.
    Every payload left out is reported. A payload for a board already in DATA that no longer
    reads as a bound PMGR is an error and nothing is written, so no entry goes stale silently."""
    words = {c for _, _, c, _, _ in ADT_WORDS}
    socs = {c for _, _, c, _, _ in BINDINGS} | {c for _, _, c, _ in ADT_PROFILES}
    named = {}
    # A grouped PMGR uses a different devices layout. The Max shares the
    # Pro compatible, so only import grouped names for the listed boards.
    for _, _, name, _, bind in named_defines(root):
        for c in bind[2]:
            for target in bind[4] if bind in GROUPED else (None,):
                named.setdefault((c, target), set()).add(name)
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
            split = ps_words(adt)
            if split:
                tree, _ = adt_parse(adt)
                pmgr = adt_child(tree, 'arm-io', 'pmgr')[0]
                compat = pmgr['compatible'].split(b'\0')[0].decode()
            else:
                compat, lists = ps_lists(adt)
            requested = named.get((compat, board if split else None))
            names = None
            if requested:
                found = ps_names(adt, requested)
                if split and requested - found.keys():
                    raise ValueError(f'missing PMGR devices {sorted(requested - found.keys())}')
                names = {k: [[r, hex(o)] for r, o in v] for k, v in sorted(found.items())}
        except (ValueError, KeyError, struct.error) as e:
            why = f'does not parse: {e}'
        else:
            why = None if compat in (words if split else socs) or names is not None else f'{compat} has no binding'
        if why:
            if board in boards:
                stale.append(f'{p}: board {board} is in {DATA} but its ADT {why}')
            else:
                print(f'SKIP {p}: {why}')
            continue
        entry = {'build': build, 'pmgr': compat}
        if split and compat in words:
            entry |= {k: {str(r): [hex(x) for x in v] for r, v in sorted(split.get(k, {}).items())}
                      for k in ('ps', 'no_ps', 'cores')}
        elif not split and compat in socs:
            entry['ps'] = {str(r): [hex(x) for x in v] for r, v in sorted(lists.items())}
        if names is not None:
            entry['names'] = names
        if board in T6040_BOARDS:
            try:
                if not split or not requested:
                    raise ValueError('missing grouped PMGR for wake sources')
                ids = sorted(i for i, _ in struct.iter_unpack('<I32s', pmgr['ap-wake-sources']))
                t6040_wake_mask(ids)
                entry['wake_ids'] = ids
                entry['cpu_slots'] = cpu_slots(tree)
                entry['atc_words'] = atc_words(pmgr)
            except (KeyError, ValueError, struct.error) as e:
                stale.append(f'{p}: {board}: {e}')
                continue
        if board in T6020_BOARDS + T6021_BOARDS:
            try:
                entry['sleep_words'] = t6020_locations(adt)
            except (ValueError, KeyError, struct.error) as e:
                stale.append(f'{p}: {board}: {e}')
                continue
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


T6020_TABLES = 'sleep-t6020-tables.h'
T6020_REGS = {'T6020_PS': 0, 'T6020_PS_AON': 1, 'T6020_PS_EAST': 2, 'T6020_PS_GFX': 44}


def t6020_locations(adt):
    """Device locations in the four banks the T6020 sleep table saves."""
    pmgr = adt_child(adt_parse(adt)[0], 'arm-io', 'pmgr')
    if not pmgr:
        raise ValueError('no T602x PMGR')
    devices, regs = pmgr[0]['devices'], pmgr[0]['ps-regs']
    if len(devices) % 48 or len(regs) % 12 or any(i >= len(regs) // 12 for i in devices[11::48]):
        raise ValueError('invalid T602x PMGR device or register index')
    names = {devices[i + 32:i + 48].split(b'\0')[0].decode() for i in range(0, len(devices), 48)}
    banks = {reg: set() for reg in T6020_REGS.values()}
    # This profile covers the first page of each bank. It excludes CPU
    # and CPM words, the PWM group and the AON zero placeholder.
    for name, locations in ps_names(adt, names).items():
        for reg, offset in locations:
            if reg not in banks or offset >= 0x4000:
                continue
            if reg == 0 and (offset < 0x100 or name.startswith('PMS_FPWM')):
                continue
            if reg == 1 and offset == 0:
                continue
            banks[reg].add(offset)
    if not all(banks.values()):
        raise ValueError('missing T602x sleep bank')
    return {str(k): [hex(x) for x in sorted(v)] for k, v in sorted(banks.items())}


def t6020_table(text):
    """Return bank offsets only. The off flag and operation order are runtime policy."""
    text = _dt.strip_comments(text)
    body, = re.findall(r'static\s+const\s+struct\s+t6020_ps_word\s+t6020_ps_words\[\]\s*=\s*\{(.*?)\};', text, re.S)
    words = {str(reg): [] for reg in T6020_REGS.values()}
    row = re.compile(r'\s*\{\s*(\w+)\s*,\s*(?:true|false)\s*,\s*(0x[0-9a-fA-F]+)\s*\}\s*,')
    pos = 0
    while body[pos:].strip():
        m = row.match(body, pos)
        if not m or m[1] not in T6020_REGS:
            raise ValueError(f'invalid bank or nonliteral row at {body[pos:].strip()[:60]!r}')
        words[str(T6020_REGS[m[1]])].append(int(m[2], 16))
        pos = m.end()
    for reg, offsets in words.items():
        if not offsets or len(set(offsets)) != len(offsets):
            raise ValueError(f'empty or repeated sleep words in register {reg}')
    return {k: [hex(x) for x in sorted(v)] for k, v in words.items()}


def check_t6020_table(root, boards):
    try:
        have = t6020_table((root / SOC / T6020_TABLES).read_text())
    except ValueError as e:
        return [f'{T6020_TABLES}: {e}']
    errors = []
    for board in T6020_BOARDS + T6021_BOARDS:
        entry = boards.get(board, {})
        expected = 'pmgr1,t6020' if board in T6020_BOARDS else 'pmgr1,t6021'
        if entry.get('pmgr') != expected or entry.get('sleep_words') != have:
            errors.append(f'{T6020_TABLES}: t6020_ps_words differs from {board} ADT')
    return errors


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
            if not b or b['pmgr'] != compat or str(reg) not in b.get('ps', {}):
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
    errors += check_adt_words(root, boards, failed)
    errors += named(root, boards)[0]
    errors += check_adt_profiles(root, boards)
    errors += check_t6020_table(root, boards)
    errors += check_t6040_wake(root, boards)
    errors += check_t6040_topology(root, boards)
    return errors, notes, failed


def block_words(root, header, name, table=r'static const u32 {}\[\]', macro='T6050_W'):
    """[(block, offset)] of a T6050 array (its #include expanded), or None. Any element that is not
    macro(block, offset) is an error, so none is left out of the comparison."""
    text = (root / SOC / header).read_text()
    text = re.sub(r'^#include "(sleep-[\w-]+\.inc)"$', lambda m: (root / SOC / m[1]).read_text(), text, flags=re.M)
    m = re.search(rf'{table.format(re.escape(name))}\s*=\s*\{{(.*?)\n\}};', _dt.strip_comments(text), re.S)
    if not m:
        return None
    one = rf'{macro}\(\s*(\w+)\s*,\s*(0x[0-9a-fA-F]+)\s*\)'
    if macro != 'T6050_W':
        one = rf'\{{\s*{one}\s*,\s*"\w+"\s*\}}'
    if re.sub(rf'{one}|[\s,]', '', m[1]):
        raise ValueError(f'{name}: an element is not {macro}(block, offset)')
    out = re.findall(one, m[1])
    if any(b not in T6050_BLOCKS for b, _ in out):
        raise ValueError(f'{name}: names a block that is not a power-state one')
    return [(T6050_BLOCKS[b], int(o, 16)) for b, o in out]


def check_adt_words(root, boards, failed):
    """errors of the ADT_WORDS lists; a failing list's name goes into failed."""
    errors = []
    for header, name, compat, block, want_boards in ADT_WORDS:
        bad = []
        try:
            no_ps = []
            if block is None:
                have = block_words(root, header, name)
                no_ps = block_words(root, *NO_PS, r'static const struct \{{ u32 word; const char \*name; \}} {}\[\]',
                                    'SLEEP_REGION_WORD')
            else:
                have = array((root / SOC / header).read_text(), name)
                have = have and [(block, x) for x in have]
            if not have or no_ps is None:
                raise ValueError(f'{name} or {NO_PS[1]} not found')
        except ValueError as e:
            errors.append(f'{header}: {e}')
            failed.add(name)
            continue
        if len(set(have)) != len(have):
            bad.append('lists a word twice')
        known = KNOWN.get(name, set())
        for board in want_boards:
            b = boards.get(board)
            if not b or b['pmgr'] != compat or 'no_ps' not in b:
                bad.append(f'board {board} has no {compat} words in {DATA}')
                continue
            adt = {k: {(int(r), int(x, 16)) for r, v in b[k].items() for x in v if block in (None, int(r))}
                   for k in ('ps', 'no_ps', 'cores')}
            cores, every = adt['cores'], adt['ps'] | adt['no_ps'] | adt['cores']
            need = adt['ps'] | adt['no_ps'] if block is None else adt['ps']
            missing = need - cores - set(have) - set(no_ps) - (UNLISTED if block is None else set())
            # T6050's lists and no_ps table leave the CPU core domains out
            extra = (set(have) | set(no_ps)) - (every - cores if block is None else every) - known
            gone = known & every
            if missing or extra or gone:
                def show(words):
                    return sorted(f'{r}:{x:#x}' for r, x in words)
                bad.append(f'!= {board} ADT: missing {show(missing)}, not in the ADT {show(extra)}, '
                           f'in the ADT after all {show(gone)}')
        errors += [f'{header}: {name} {x}' for x in bad]
        if bad:
            failed.add(name)
    return errors


def named(root, boards=None):
    """(errors, bound (header, define) pairs) of the NAMED bindings."""
    if boards is None:
        boards = json.loads((root / DATA).read_text())['boards']
    errors, bound = [], set()
    defs = named_defines(root)
    for bind in NAMED:
        found = {d[1] for d in defs if d[4] is bind}
        if isinstance(bind[1], tuple):
            for missing in sorted(set(bind[1]) - found):
                errors.append(f'{bind[0]}: {missing} needs a plain hex define')
        elif not found:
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
    # Use an independent board list so dropping a restore record cannot
    # silently drop its check. Firmware variants build the same board twice.
    targets = re.sub(r'#.*', '', (root / DTBS).read_text()).split()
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
        soc = compat.partition(',')[2]
        expected = {t.removesuffix('.dtb').split('-')[1] for t in targets
                    if t.startswith(soc + '-') and t.endswith('.dtb')}
        if not expected:
            errors.append(f'{name}: no {soc} board in {DTBS}')
        owners = {b for b, v in boards.items() if v.get('pmgr') == compat}
        for board in sorted(expected - owners):
            errors.append(f'{name}: board {board} has no {compat} record in {DATA}')
        # Keep checking restore boards even before their DTBs land.
        for board in sorted(owners):
            for reg in regs:
                where = f'{name}: board {board} ADT {compat} list {reg}'
                words = boards[board].get('ps', {}).get(str(reg))
                if not isinstance(words, list) or not words:
                    errors.append(f'{where} has no words')
                    continue
                if any(not isinstance(w, str) or not re.fullmatch(r'0[xX][0-9a-fA-F]+', w) for w in words):
                    errors.append(f'{where} has an invalid offset')
                    continue
                if len({int(w, 16) for w in words}) != len(words):
                    errors.append(f'{where} repeats a word')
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
    n = len(BINDINGS) + len(ADT_WORDS)
    print(f'{n - len(failed)}/{n} power-state lists match the ADT, '
          f'{len(named(a.root)[1])}/{len(named_defines(a.root))} named power-state words equal it')
    print(f'{len(ADT_PROFILES)} profiles read theirs from the running board\'s ADT')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
