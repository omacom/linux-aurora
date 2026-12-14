#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the G17P/G17G/G18G init-data layout in
drivers/gpu/drm/asahi/g18/fw/initdata.rs against
drivers/gpu/drm/asahi/gpu-initdata-fields.json.

The facts list, per build and object, the fields ([offset, size]) the macOS
GPU driver stores to when it builds the init data, and the driver profile
(RootProfile) that build is. For every profile with facts (J700G17P = 25G83,
J813G17G25G76 = 25G76, J873G18G26A428 = 26A428, J873G18G26B123 = 26B123)
this check proves:

  WRITES       every field the driver's root and main encoders write for that
               profile (the constant plus an addend, a width, the roles) lies
               wholly inside fields the macOS builder writes in that role's
               object
  UNWRITTEN    a field the driver deliberately leaves zero is one the builder
               never writes
  SIZES        each root size ends exactly at its role's last written field
               ('end'), or holds every written field ('covers': G18G roots
               are 0xc8 for both roles, which the firmware copies whole)
  LEVELS       the builder copies one block of 4 bytes and the page-table
               level descriptors to ROOT_PAGE_SIZE. The three descriptors
               the driver writes must fill it, rounded up to 8 bytes
  NOT_BUILT    fields the driver writes but the builder does not store to
               directly (written through computed addresses or measured at
               handoff), each with its reason; the check fails if the facts
               start to cover one (move it to WRITES)

Every put_u16/put_u32/put_u64(out, CONST[ + addend]) and out[CONST] in the two
encoders must be in WRITES or NOT_BUILT, so a new driver write cannot go
unchecked. --list also prints the fields the builder writes that the driver
does not.

The hardware-data object, region C, the primary status B, the G18G status
config and policy block (facts 'hw_objects': direct stores, register-indexed array starts, the
offsets the builder hands to a callee that fills them, and for status B every
load and store the driver makes) are checked per profile from HW:

  field        a builder field starts at the offset (sum of constants) and the
               write's width lies wholly inside fields the builder stores to
               (a ladder moved by whole entries can land on the next entry;
               the offset tables in the facts do not carry entry counts)
  inside       the width lies inside builder fields, no field starts there
  start        the offset is where the builder starts an array, hands the
               address to a filling callee, or starts a field (per-entry
               tables and ladders written in loops)
  access       the macOS driver loads or stores exactly there with that width
               (status B: shared with the firmware at run time)
  unwritten    the driver leaves it zero and the builder never stores to it
  not_built    the builder does not store it directly (reason given); fails
               if the facts start to cover it

Every constant an encoder in HW_ENCODERS passes as the offset of a
put_u16/put_u32/put_u64 into its object must appear in HW.

ALLOC: size constants that must equal an entry of a generated allocation table.

BANDS: the driver encodes the 26B123 policy block and status config at 26A428
offsets and moves them with G18G_26B123_POLICY_BANDS and
G18G_26B123_STATUS_CONFIG_BANDS. HW offsets for 26B123 are moved through the
bands before the check, and every 26A428 scalar builder field (up to 8 bytes)
below the last band's end must move onto a 26B123 builder field of the same
size. 16-byte vector stores are block clears and copies whose split the
compiler chooses, so they are not compared. Fields past the last band are
listed by --list.

COPIES: the M5 and G17 table-model builders (m5/initdata.rs,
g17/fw/m5/initdata.rs) keep their own copies of many of these constants.
Each usize constant there that has the name of a constant this check proves
must have the same value, so a copy that drifts fails here. A shared name
alone does not make it the same field: the copy must also be used the same
way as the proven constant (the same put_u16/32/64 widths and addends and
byte-index writes), so a constant that only reuses the name, for a field of
another width or position, fails too. Reads are not compared: a builder may
validate its output and another may not. A copy neither builder writes (a
size) is compared by value only. The G17 builder names the G18G 26A428
(common-interface) fields COMMON26_X: each is a copy of the proven
G18G_26A428_X (COPY_ALIASES). Where the g18 source sets the proven field
through a layout table instead of a put_u* call, the copy's stores must have
the width the facts prove for it.

Usage: tools/aurora-fwabi/gpu-struct-check.py [--facts JSON] [--source FILE] [--list]
"""
import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'drivers/gpu/drm/asahi/g18/fw/initdata.rs'
FACTS = ROOT / 'drivers/gpu/drm/asahi/gpu-initdata-fields.json'
ENCODERS = ('encode_root_for_profile', 'encode_main_config_for_profile')
P, S, B = ('primary',), ('secondary',), ('primary', 'secondary')
J700 = ('J700G17P',)
J813 = ('J813G17G25G76',)
G18G = ('J873G18G26A428', 'J873G18G26B123')
NOT_G18G = ('J700G17P', 'J813G17G25G76')
ALL = NOT_G18G + G18G

# (object, symbol, addend, width, roles, profiles): one driver write.
WRITES = [
    ('root', 'ROOT_VERSION', 0, 8, B, ALL),
    ('root', 'ROOT_REGION_A', 0, 8, B, ALL),
    ('root', 'ROOT_MAIN_CONFIG', 0, 8, B, ALL),
    ('root', 'ROOT_REGION_C', 0, 8, B, ALL),
    ('root', 'ROOT_INSTANCE_KIND', 0, 4, B, ALL),
    ('root', 'ROOT_CONSTANT_2C', 0, 4, B, ALL),
    ('root', 'ROOT_PAGE_SIZE', 0, 2, B, ALL),
    ('root', 'ROOT_PAGE_BITS', 0, 1, B, ALL),
    ('root', 'ROOT_LEVEL_COUNT', 0, 1, B, ALL),
    ('root', 'ROOT_LEVELS', 0, 3 * 0x20, B, ALL),       # three UAT level descriptors (UAT_LEVEL_DESC_SIZE)
    ('root', 'ROOT_STATUS_A', 0, 8, B, ALL),
    ('root', 'ROOT_STATUS_B', 0, 8, P, ALL),            # zero for the secondary
    ('root', 'ROOT_SECONDARY_EXTRA_0', 0, 8, S, ALL),
    ('root', 'ROOT_SECONDARY_EXTRA_1', 0, 8, S, ALL),
    ('main', 'MAIN_FIRMWARE_LOG_ENABLE', 0, 4, B, ALL),
    ('main', 'MAIN_HW_DATA', 0, 8, B, ALL),
    ('main', 'MAIN_REPEATED_0', 0, 8, B, ALL),
    ('main', 'MAIN_REPEATED_1', 0, 8, B, ALL),
    ('main', 'MAIN_BUNDLE_VIEWS', 0, 5 * 8, P, ALL),    # five unaligned views into the bundle
    ('main', 'MAIN_REGION_VIEWS', 0, 8, P, ALL),
    ('main', 'MAIN_REGION_VIEWS', 0x08, 8, B, ALL),
    ('main', 'MAIN_REGION_VIEWS', 0x10, 8, P, ALL),
    ('main', 'MAIN_REGION_VIEWS', 0x18, 8, B, ALL),
    ('main', 'MAIN_REGION_VIEWS', 0x20, 8, P, ALL),
    ('main', 'MAIN_PRIMARY_MASK', 0, 4, P, ALL),
    ('main', 'MAIN_SECONDARY_KIND', 0, 4, S, ALL),
    ('main', 'MAIN_SECONDARY_EXTRA_PTR', 0, 8, S, NOT_G18G),
    ('main', 'G18G_26A428_MAIN_SECONDARY_POLICY_PTR', 0, 8, S, G18G),
]
# (object, symbol, width, roles, profiles): left zero by the driver and never written by the builder.
UNWRITTEN = [('root', 'ROOT_ZERO_10', 8, B, ALL)]
# (role, symbol, mode, profiles): a root size.
SIZES = [
    ('primary', 'ROOT_SIZE_PRIMARY', 'end', NOT_G18G),
    ('secondary', 'ROOT_SIZE_SECONDARY', 'end', NOT_G18G),
    ('primary', 'G18G_26A428_ROOT_SIZE', 'covers', G18G),
    ('secondary', 'G18G_26A428_ROOT_SIZE', 'end', G18G),
]
# The page-table level descriptors of the root: (the copied block's start, the first descriptor, their count, the
# size of one).
LEVELS = ('ROOT_PAGE_SIZE', 'ROOT_LEVELS', 'UAT_LEVEL_COUNT', 'UAT_LEVEL_DESC_SIZE')
# (object, symbol, addend, width, roles, profiles, reason): driver writes the builder does not store to directly.
NOT_BUILT = [
    ('main', 'MAIN_CHANNEL_TABLE', 0, 0x20, B, ALL, 'channel-table entries are written per channel through a '
     'computed entry address, not by the builder\'s straight-line stores'),
    ('main', 'MAIN_CONTROL_RING', 0, 4, B, ALL, 'leading word of the device-control ring, staged at run time'),
    ('main', 'MAIN_PRIMARY_SCALAR_32C', 0, 4, P, J700, 'J700-only scalar measured at handoff; no direct builder store'),
    ('main', 'MAIN_PRIMARY_SCALAR_344', 0, 4, P, J700, 'J700-only scalar measured at handoff; no direct builder store'),
]
# encoder: the name of the object buffer it writes.
HW_ENCODERS = {'encode_hw_data': 'out', 'encode_g18g_26a428_hw_data': 'out', 'encode_primary_status_b': 'out',
               'encode_m5_25g76_primary_status_b': 'out', 'encode_g18g_26a428_primary_status_b': 'out',
               'encode_g18g_26a428_bundle_policy': 'policy'}
# (object, constants summed, width, mode, profiles[, reason]): hardware-data object and region C.
HW = [
    ('hw_data', ('HW_REGISTER_MAP_OFFSET',), 0x24, 'field', J700),   # first entry: phys, VA, size x2, +0x18, flag
    ('hw_data', ('HW_REGISTER_MAP_OFFSET',), 8, 'start', G18G),      # 60 entries, filled in a loop
    ('hw_data', ('HW_CHIP_ID_OFFSET',), 4, 'field', J700),
    ('hw_data', ('HW_PERF_GROUP_BASES[0]',), 4, 'field', J700),
    ('hw_data', ('HW_PERF_GROUP_BASES[0]', 'HW_PERF_VOLTAGE_DELTA'), 4, 'field', J700),
    ('hw_data', ('HW_PERF_GROUP_BASES[0]', 'HW_PERF_MEMORY_VOLTAGE_DELTA'), 4, 'field', J700),
    ('hw_data', ('HW_PERF_GROUP_BASES[1]',), 4, 'start', J700),
    ('hw_data', ('HW_PERF_FREQ_LADDER_B',), 4, 'field', J700),
    ('hw_data', ('HW_PERF_SCALE_LADDER_B',), 4, 'field', J700),
    ('hw_data', ('HW_PERF_RELATIVE_LADDER_A',), 4, 'start', J700),
    ('hw_data', ('HW_PERF_RELATIVE_LADDER_B',), 4, 'start', J700),
    ('hw_data', ('HW_PERF_INDEX_MAP_A',), 4, 'field', J700),
    ('hw_data', ('HW_PERF_INDEX_MAP_B',), 4, 'field', J700),
    ('hw_data', ('HW_ACCEPT_CHANNEL_COUNT',), 2, 'inside', J700),     # inside the builder's 8-byte copy at +0x258c
    ('hw_data', ('HW_ACCEPT_UNASSIGNED_TABLE',), 4, 'field', J700),
    ('hw_data', ('G17P_KSM_COMPLETION_TABLE_PREFIX_OFFSET',), 4, 'field', J700),
    ('hw_data', ('G17P_KSM_COMPLETION_TABLE_OFFSET',), 8, 'start', J700),
    ('hw_data', ('G17P_QOS_RESOURCE_LIVE_OFFSET',), 8, 'field', J700),
    ('hw_data', ('HW_FIRMWARE_STATE_OFFSET',), 4, 'unwritten', J700),
    ('hw_data', ('G17P_SKSM_QID_CONFIG_2700_OFFSET',), 8, 'not_built', J700,
     'a zero u64 over two packed 4-byte builder fields (+0x26fe, +0x2702); the value equals the zero fill'),
    ('hw_data', ('HW_DATA_TRANSPORT_SELECTOR_OFFSET',), 1, 'not_built', J700,
     'no direct builder store; the driver writes 0, the measured native value'),
    ('hw_data', ('G18G_26A428_HW_CHIP_ID_OFFSET',), 4, 'field', G18G),
    ('hw_data', ('G18G_26A428_HW_PERF_STATE_COUNT',), 4, 'field', G18G),
    ('hw_data', ('G18G_26A428_HW_2714_OFFSET',), 4, 'field', G18G),
    ('hw_data', ('G18G_26A428_HW_PERF_FREQUENCY',), 4, 'field', G18G),
    ('hw_data', ('G18G_26A428_HW_PERF_CORE_VOLTAGE',), 4, 'field', G18G),
    ('hw_data', ('G18G_26A428_HW_PERF_CORE_VOLTAGE', 'G18G_26A428_HW_PERF_ROW_STRIDE'), 4, 'field', G18G),
    ('hw_data', ('G18G_26A428_HW_PERF_SRAM_VOLTAGE',), 4, 'field', G18G),
    ('hw_data', ('G18G_26A428_HW_PERF_SCALE',), 4, 'field', G18G),
    ('hw_data', ('G18G_26A428_HW_PERF_RELATIVE_A',), 4, 'start', G18G),
    ('hw_data', ('G18G_26A428_HW_PERF_RELATIVE_B',), 4, 'start', G18G),
    ('hw_data', ('G18G_26A428_HW_PERF_INDEX_MAP',), 4, 'field', G18G),
    ('hw_data', ('G18G_26A428_KSM_COMPLETION_TABLE_OFFSET',), 8, 'start', G18G),
    ('hw_data', ('G18G_26A428_QOS_POINTER_OFFSET',), 8, 'field', G18G),
    ('region_c', ('REGION_C_GPU_CORE_PWR_ASSERT_COUNTER_OFFSET',), 4, 'field', J700),   # unaligned u32
    ('region_c', ('REGION_C_REQUIRED_OFFSET',), 1, 'unwritten', J700),
    ('status_b', ('PRIMARY_STATUS_B_FWCTL_STATE',), 8, 'access', J700 + J813),
    ('status_b', ('PRIMARY_STATUS_B_FWCTL_RING',), 8, 'access', J700 + J813),
    ('status_b', ('PRIMARY_STATUS_B_CONFIG_HEADER',), 4, 'access', J700 + J813),
    ('status_b', ('PRIMARY_STATUS_B_CONFIG_OFFSET',), 4, 'not_built', J700 + J813,
     'start of the configuration runs, copied as data; the builder has no direct store there'),
    ('status_b', ('G18G_26A428_STATUS_B_FWCTL_STATE',), 8, 'access', G18G),
    ('status_b', ('G18G_26A428_STATUS_B_FWCTL_RING',), 8, 'access', G18G),
    ('status_b', ('G18G_26A428_STATUS_B_CONFIG_HEADER',), 4, 'access', G18G),
    ('status_b', ('G18G_26A428_STATUS_B_LINK_WORD',), 4, 'access', G18G),
    ('status_b', ('G18G_26A428_STATUS_B_LINK_PTR',), 8, 'access', G18G),
    ('status_b', ('G18G_26A428_STATUS_B_RECOVERY_EPOCH',), 8, 'access', G18G),
    ('status_b', ('G18G_26A428_STATUS_B_RECOVERY_STATE',), 4, 'access', G18G),
    ('status_b', ('G18G_26A428_STATUS_B_RECOVERY_HOST',), 4, 'access', G18G),
    ('status_b', ('G18G_26A428_STATUS_B_RECOVERY_COMMAND',), 4, 'access', G18G),
    ('status_b', ('G18G_26A428_STATUS_B_RECOVERY_REASON',), 4, 'access', G18G),
    ('status_b', ('G18G_26A428_STATUS_B_RECOVERY_DETAIL',), 8, 'access', G18G),
    ('status_config', ('G18G_26A428_STATUS_CONFIG_LINK_WORD',), 4, 'access', G18G),
    ('status_config', ('G18G_26A428_STATUS_CONFIG_LINK_PTR',), 8, 'access', G18G),
    # FastDie controller: the power/policy block (GFX1 copies it) and the status config words it polls.
    ('policy', ('FASTDIE_OBJ_MASK',), 8, 'field', J700),
    ('policy', ('FASTDIE_OBJ_RELEASE_CC',), 4, 'field', J700),
    ('policy', ('FASTDIE_OBJ_KI_DT',), 4, 'field', J700),
    ('policy', ('FASTDIE_OBJ_KP',), 4, 'field', J700),
    ('policy', ('FASTDIE_OBJ_DELTA_CC',), 4, 'field', J700),
    ('policy', ('FASTDIE_OBJ_TARGET_CC',), 4, 'field', J700),
    ('policy', ('FASTDIE_OBJ_STATE',), 4, 'field', J700),
    ('status_config', ('FASTDIE_LIVE_UPDATE',), 4, 'field', J700),
    ('status_config', ('FASTDIE_LIVE_TARGET_CC',), 4, 'field', J700),
    ('status_config', ('FASTDIE_LIVE_RELEASE_CC',), 4, 'field', J700),
    ('status_config', ('FASTDIE_LIVE_KP',), 4, 'field', J700),
    ('status_config', ('FASTDIE_LIVE_KI_DT',), 4, 'field', J700),
    ('policy', ('G18G_26A428_POLICY_STATE_PTR',), 8, 'field', G18G),
    ('policy', ('G18G_26A428_POLICY_AON_PTD_PTR',), 8, 'field', G18G),
    ('policy', ('G18G_26A428_POLICY_BOOT_TIMESTAMP',), 8, 'field', G18G),
]
# (constant, generated allocation table, index constant): a size that must equal the table entry (the table
# is bound to the restore image by gpu-fw-gen.py).
ALLOC = [
    ('M5_25G76_HW_DATA_SIZE', 'KEXT_ALLOCATION_SIZES_25G76', 'KX_HW_DATA'),
    ('M5_25G76_STATUS_CONFIG_SIZE', 'KEXT_ALLOCATION_SIZES_25G76', 'KX_STATUS_CONFIG'),
    ('M5_25G76_AON_PTD_SIZE', 'KEXT_ALLOCATION_SIZES_25G76', 'KX_AON_PTD'),
    # the status config follows status B in the driver's allocation (25G83 shares the 25G76 interface)
    ('PRIMARY_STATUS_B_CONFIG_OFFSET', 'KEXT_ALLOCATION_SIZES_25G76', 'KX_STATUS_B'),
]
# (object, profile): (band table, profile whose offsets the driver encodes at).
BANDS = {('policy', 'J873G18G26B123'): ('G18G_26B123_POLICY_BANDS', 'J873G18G26A428'),
         ('status_config', 'J873G18G26B123'): ('G18G_26B123_STATUS_CONFIG_BANDS', 'J873G18G26A428')}
# The generated-inventory view: (file under drivers/gpu/drm/asahi, symbol) this check proves.
BINDINGS = sorted({('g18/fw/initdata.rs', w[1]) for w in WRITES + UNWRITTEN} |
                  {('g18/fw/initdata.rs', s[1]) for s in SIZES} |
                  {('g18/fw/initdata.rs', c) for h in HW if h[3] != 'not_built' for c in h[1] if '[' not in c} |
                  {('g18/fw/initdata.rs', a[0]) for a in ALLOC} |
                  {('g18/fw/initdata.rs', LEVELS[3])})
# Builders that keep their own copy of these constants (the M5 / G17 table-model initdata). A copy
# of a constant this check proves must equal it; COPIES_STEM is where the copies live.
COPY_FILES = ('m5/initdata.rs', 'g17/fw/m5/initdata.rs')
COPIES_STEM = ROOT / 'drivers/gpu/drm/asahi'
# file: (copy prefix, proven prefix). The G17 table-model builder names the G18G 26A428 (common-interface)
# fields COMMON26_*; a COMMON26_X there is a copy of the proven G18G_26A428_X.
COPY_ALIASES = {'g17/fw/m5/initdata.rs': ('COMMON26_', 'G18G_26A428_')}


def consts(text):
    """{name: value} of the integer `const NAME: usize = 0x..;` lines, and NAME[i] of `[usize; N] = [0x.., ..]`."""
    out = {m.group(1): int(m.group(2).replace('_', ''), 0) for m in
           re.finditer(r'^\s*(?:pub\(crate\) )?const (\w+): usize = (0x[0-9a-fA-F_]+|\d[\d_]*);', text, re.M)}
    for m in re.finditer(r'^\s*(?:pub\(crate\) )?const (\w+): \[usize; \d+\] = \[([0-9a-fA-Fx_,\s]+)\];', text, re.M):
        for i, v in enumerate(x.strip() for x in m.group(2).split(',') if x.strip()):
            out[f'{m.group(1)}[{i}]'] = int(v.replace('_', ''), 0)
    return out


def copies(text, stem=None):
    """[(file, symbol, copy value, value, proven symbol)]: each usize constant of COPY_FILES that shares its name
    with a proven constant of text (the g18 source), or whose COPY_ALIASES prefix maps it onto one."""
    stem = stem or COPIES_STEM
    c = consts(text)
    proven = {s for _, s in BINDINGS} & set(c)
    out = []
    for f in COPY_FILES:
        mine = consts((stem / f).read_text())
        out += [(f, s, mine[s], c[s], s) for s in sorted(proven & set(mine))]
        if f in COPY_ALIASES:
            cp, pp = COPY_ALIASES[f]
            out += [(f, s, mine[s], c[pp + s[len(cp):]], pp + s[len(cp):]) for s in sorted(mine)
                    if s.startswith(cp) and pp + s[len(cp):] in proven]
    return out


def uses(text, name):
    """How text writes the constant name: {(access, addend)} of its put_u* calls (access = put16..put64) and
    byte-index writes (byte)."""
    out = set()
    for m in re.finditer(r'\b(put)_u(16|32|64)\(\s*[\w.&]+,\s*' + re.escape(name) +
                         r'(?:\s*\+\s*(0x[0-9a-fA-F]+|\d+))?\s*[,)]', text):
        out.add((m.group(1) + m.group(2), int(m.group(3), 0) if m.group(3) else 0))
    if re.search(r'\[\s*' + re.escape(name) + r'\s*\]\s*=[^=]', text):
        out.add(('byte', 0))
    return out


def copy_use_errors(text, stem=None):
    """Errors for each copy (copies()) whose file uses it differently from text (the g18 source)."""
    stem = stem or COPIES_STEM
    errs = []
    for f, s, _, _, p in copies(text, stem):
        base, pbase = s.split('[')[0], p.split('[')[0]
        mine, proven = uses((stem / f).read_text(), base), uses(text, pbase)
        if mine and not proven:
            # the g18 source sets it through a layout table: compare with the width the facts prove
            proven = {(f'put{h[2] * 8}', 0) for h in HW if h[1] == (pbase,) and h[3] in ('field', 'access')
                      and h[2] in (2, 4, 8)}
        if mine != proven:
            errs.append(f'{f}: {base} is written as {sorted(mine)}, but the proven g18/fw/initdata.rs constant '
                        f'{pbase} as {sorted(proven)}: the shared name is not the same field')
    return errs


def fn_body(text, name):
    """The brace-balanced body of `fn name(`, or None."""
    m = re.search(r'\bfn ' + re.escape(name) + r'\s*\(', text)
    if not m:
        return None
    i = text.index('{', text.index(')', m.end()))
    depth = 0
    for j in range(i, len(text)):
        depth += {'{': 1, '}': -1}.get(text[j], 0)
        if depth == 0:
            return text[i:j + 1]
    return None


def encoder_writes(text):
    """(symbol, addend) of each constant-addressed write in the two encoders."""
    out = set()
    for name in ENCODERS:
        body = fn_body(text, name)
        if body is None:
            raise SystemExit(f'gpu-struct-check: {name} not found in {SOURCE.name}')
        for m in re.finditer(r'put_u(?:16|32|64)\(\s*out,\s*([A-Z][A-Z0-9_]+)(?:\s*\+\s*(0x[0-9a-fA-F]+))?\s*,', body):
            out.add((m.group(1), int(m.group(2), 16) if m.group(2) else 0))
        for m in re.finditer(r'\bout\[([A-Z][A-Z0-9_]+)\]\s*=', body):
            out.add((m.group(1), 0))
    return out


def covered(fields, start, width):
    """True when every byte of [start, start + width) is inside some field."""
    need = set(range(start, start + width))
    for o, z in fields:
        need -= set(range(o, o + z))
    return not need


def touched(fields, start, width):
    return any(o < start + width and start < o + z for o, z in fields)


def bands(text, name):
    """[(start, end, delta)] of `const NAME: &[LayoutBand] = &[band(start, end, delta, ..), ..];`, or None."""
    m = re.search(r'const ' + re.escape(name) + r': &\[LayoutBand\] = &\[(.*?)\];', text, re.S)
    if not m:
        return None
    return [(int(a, 0), int(b, 0), int(d, 0)) for a, b, d in
            re.findall(r'band\(\s*(0x[0-9a-fA-F]+|\d+),\s*(0x[0-9a-fA-F]+|\d+),\s*(-?0x[0-9a-fA-F]+|-?\d+),', m.group(1))]


def relocate(table, off):
    return next((off + d for a, b, d in table if a <= off < b), None)


def hw_encoder_symbols(text):
    """{encoder: constants passed as the offset of a put_u16/u32/u64 in that hardware-data encoder}."""
    out = {}
    for name, buf in HW_ENCODERS.items():
        body = fn_body(text, name)
        if body is None:
            raise SystemExit(f'gpu-struct-check: {name} not found in {SOURCE.name}')
        out[name] = set(re.findall(r'put_u(?:16|32|64)\(\s*' + buf + r',\s*([A-Z][A-Z0-9_]+)', body))
    return out


def check_hw(text, facts, c, errs, notes):
    """Check HW and BANDS against the facts' hw_objects; append to errs/notes."""
    tables = {}
    for (o, prof), (name, src) in BANDS.items():
        tables[(o, prof)] = bands(text, name)
        if not tables[(o, prof)]:
            errs.append(f'{name}: no band table in {SOURCE.name}')
            continue
        by = {b['profile']: b for b in facts['builds']}
        if prof not in by or src not in by:
            continue
        frm = [(int(a, 16), z) for a, z in by[src]['hw_objects'][o]['fields']]
        to = {(int(a, 16), z) for a, z in by[prof]['hw_objects'][o]['fields']}
        last = max(b for _, b, _ in tables[(o, prof)])
        for f, z in frm:
            if z > 8:
                continue
            r = relocate(tables[(o, prof)], f)
            if f >= last:
                notes.append(f'{o} {src} {f:#x}/{z} lies past the last {name} band ({last:#x})')
            elif r is None or (r, z) not in to:
                errs.append(f'{name}: the {src} {o} field {f:#x}/{z} moves to '
                            f'{"no band" if r is None else hex(r)}, not a {prof} builder field')
    for build in facts['builds']:
        prof, where = build['profile'], f'{build["build"]} {build["gpu"]}'
        hw = build.get('hw_objects')
        if prof not in ALL or hw is None:
            continue
        for o, syms, width, mode, profs, *why in HW:
            if prof not in profs:
                continue
            missing = [x for x in syms if x not in c]
            if missing:
                errs.append(f'{", ".join(missing)}: not an integer usize constant in {SOURCE.name}')
                continue
            if o not in hw:
                errs.append(f'facts {where} have no hw object {o}')
                continue
            v, name = sum(c[x] for x in syms), ' + '.join(syms)
            if tables.get((o, prof)):
                r = relocate(tables[(o, prof)], v)
                if r is None:
                    errs.append(f'{name} = {v:#x}: no {BANDS[(o, prof)][0]} band moves it ({prof})')
                    continue
                v, name = r, f'{name} (moved by {BANDS[(o, prof)][0]})'
            fields = [(int(a, 16), z) for a, z in hw[o]['fields']]
            starts = ({int(a, 16) for a, _ in hw[o]['arrays']} | {int(a, 16) for a in hw[o]['refs']} |
                      {a for a, _ in fields})
            access = {(int(a, 16), z) for a, z, _ in hw[o].get('access', [])}
            bad = {'field': lambda: not covered(fields, v, width) or v not in {a for a, _ in fields},
                   'access': lambda: (v, width) not in access,
                   'inside': lambda: not covered(fields, v, width),
                   'start': lambda: v not in starts,
                   'unwritten': lambda: touched(fields, v, width) or v in starts,
                   'not_built': lambda: covered(fields, v, width)}[mode]()
            if bad:
                errs.append({'field': f'{name} = {v:#x} ({width} bytes) is not a field the {where} builder writes '
                                      f'in {o} ({prof})',
                             'access': f'{name} = {v:#x} ({width} bytes): the {where} driver makes no {width}-byte '
                                       f'load or store there in {o} ({prof})',
                             'inside': f'{name} = {v:#x} ({width} bytes) is not inside fields the {where} builder '
                                       f'writes in {o} ({prof})',
                             'start': f'{name} = {v:#x} is not where the {where} builder starts an array, field or '
                                      f'callee-filled range in {o} ({prof})',
                             'unwritten': f'{name} = {v:#x} is left zero by the driver but the {where} builder '
                                          f'writes it ({o}, {prof})',
                             'not_built': f'{name} = {v:#x} is now a field the {where} builder writes ({o}, {prof}): '
                                          f'move it from not_built to field'}[mode])
    known = {x.split('[')[0] for h in HW for x in h[1]}
    for enc, syms in sorted(hw_encoder_symbols(text).items()):
        for sym in sorted(syms - known):
            errs.append(f'{sym}: a {enc} write offset this check does not classify (add it to HW)')


def check(text, facts):
    """(errors, notes)."""
    errs, notes = [], []
    c = consts(text)
    def val(sym):
        if sym not in c:
            errs.append(f'{sym}: not an integer usize constant in {SOURCE.name}')
        return c.get(sym)
    builds = [b for b in facts['builds'] if b['profile'] in ALL]
    if not builds:
        return ['no facts for any profile'], notes
    for build in builds:
        prof, where = build['profile'], f'{build["build"]} {build["gpu"]}'
        obj = {k: [(int(o, 16), z) for o, z in v] for k, v in build['objects'].items()}
        def fields(o, role):
            key = f'{o}_{role}'
            if key not in obj:
                errs.append(f'facts {where} have no object {key}')
                return []
            return obj[key]
        for o, sym, add, width, roles, profs in WRITES:
            v = val(sym) if prof in profs else None
            for role in roles if v is not None else ():
                if not covered(fields(o, role), v + add, width):
                    errs.append(f'{sym}{f" + {add:#x}" if add else ""} = {v + add:#x} ({width} bytes) is not a field '
                                f'the {where} builder writes in the {role} {o} ({prof})')
        for o, sym, width, roles, profs in UNWRITTEN:
            v = val(sym) if prof in profs else None
            for role in roles if v is not None else ():
                if touched(fields(o, role), v, width):
                    errs.append(f'{sym} = {v:#x} is left zero by the driver but the {where} builder writes it '
                                f'({role} {o}, {prof})')
        for role, sym, mode, profs in SIZES:
            v = val(sym) if prof in profs else None
            f = fields('root', role) if v is not None else []
            if f:
                last = max(o + z for o, z in f)
                if (mode == 'end' and v != last) or (mode == 'covers' and v < last):
                    errs.append(f'{sym} = {v:#x}, but the {where} {role} root ends at {last:#x} ({prof})')
        block, first, count, size = (val(s) for s in LEVELS)
        for role in B if None not in (block, first, count, size) else ():
            f = fields('root', role)
            end = block
            while any(o <= end < o + z for o, z in f):
                end = max(o + z for o, z in f if o <= end < o + z)
            if -(-(first + count * size) // 8) * 8 != end or size % 8:
                errs.append(f'UAT_LEVEL_DESC_SIZE = {size:#x}: {count} level descriptors at {first:#x} do not fill the '
                            f'block the {where} builder copies to {block:#x}..{end:#x} ({role} root, {prof})')
        for o, sym, add, width, roles, profs, why in NOT_BUILT:
            v = val(sym) if prof in profs else None
            for role in roles if v is not None else ():
                if covered(fields(o, role), v + add, width):
                    errs.append(f'{sym} = {v + add:#x} is now a field the {where} builder writes ({role} {o}, {prof}): '
                                f'move it from NOT_BUILT to WRITES')
        # builder fields the driver never writes for this profile (informational)
        for key, fl in sorted(obj.items()):
            o, role = key.rsplit('_', 1)
            mine = [(c[s] + a, w) for oo, s, a, w, rr, pp in WRITES + [n[:6] for n in NOT_BUILT]
                    if oo == o and role in rr and prof in pp and s in c]
            for f in fl:
                if not any(touched([f], s, w) for s, w in mine):
                    notes.append(f'{where} {key}: builder writes {f[0]:#x}/{f[1]}, the driver does not')
    known = {(w[1], w[2]) for w in WRITES} | {(n[1], n[2]) for n in NOT_BUILT}
    for sym, add in sorted(encoder_writes(text) - known):
        errs.append(f'{sym}{f" + {add:#x}" if add else ""}: an encoder write this check does not classify '
                    f'(add it to WRITES or NOT_BUILT)')
    check_hw(text, facts, c, errs, notes)
    for sym, table, index in ALLOC:
        key = f'{table}[{c.get(index)}]'
        if sym not in c or key not in c:
            errs.append(f'{sym} / {table}[{index}]: not found in {SOURCE.name}')
        elif c[sym] != c[key]:
            errs.append(f'{sym} = {c[sym]:#x}, but {table}[{index}] = {c[key]:#x}')
    errs += [f'{f}: {s} = {v:#x}, but the proven g18/fw/initdata.rs {p} is {w:#x}' for f, s, v, w, p in copies(text) if v != w]
    errs += copy_use_errors(text)
    return errs, notes


# The inventory view of the copies: each one is bound because it must equal a proven value.
BINDINGS = sorted(set(BINDINGS) | {(f, s) for f, s, _, _, _ in copies(SOURCE.read_text())})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--facts', type=Path, default=FACTS)
    ap.add_argument('--source', type=Path, default=SOURCE)
    ap.add_argument('--list', action='store_true', help='also print builder fields the driver does not write')
    a = ap.parse_args()
    text = a.source.read_text()
    errs, notes = check(text, json.loads(a.facts.read_text()))
    cp = copies(text)
    if a.list:
        print('\n'.join(notes))
    for e in errs:
        print(f'FAIL: {e}')
    if errs:
        return 1
    profs = sorted({b['profile'] for b in json.loads(a.facts.read_text())['builds']} & set(ALL))
    nb = sum(1 for h in HW if h[3] == 'not_built')
    print(f'PASS: {len(WRITES)} driver writes, {len(UNWRITTEN)} zero field and {len(SIZES)} root sizes match the '
          f'builder fields of {", ".join(profs)}; {len(NOT_BUILT)} writes not built directly (reasons listed); '
          f'hardware data, region C, status B, status config, policy: {len(HW) - nb} offsets bound, {nb} not built (reasons listed); '
          f'{len(cp)} copies in {", ".join(COPY_FILES)} equal the proven values and are written the same way')
    return 0


if __name__ == '__main__':
    sys.exit(main())
