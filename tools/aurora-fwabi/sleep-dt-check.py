#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check sleep power-state lists and M2 memory-controller windows against the device tree.

Some suspend-to-RAM profiles (drivers/soc/apple/sleep-t*.h) carry "every
power-state word" lists: the entry saves and lowers every PMGR domain, and
the wake restores them. Those lists are not captured from a running machine.
They are the reg offsets of the power-controller nodes that the SoC's pmgr
dtsi gives under one PMGR instance, and the dtsi comes from the restore
image's ADT. Each binding below names the list and the instance it must
equal, as a set with no duplicates.

The profiles also name single power-state words (#define T8112_PS_GFX 0x430).
Each NAMED binding takes every plain hex define with its prefix and binds it
to the power-controller labelled ps_<name> (lower case) under its PMGR
instance: the define must equal that node's reg. A define whose label is in
another instance, or whose value differs, is an error. A binding marked
complete must bind every define with its prefix; otherwise a define with no
such node is listed as unbound (it is not in the DT; sleep-adt-check.py
binds it to the restore-image ADT by name).
VALUES lists the few prefixed defines that are values written to a word
(T8122_PS_AUTO_IDLE), not word offsets; they are not bound.

Usage: tools/aurora-fwabi/sleep-dt-check.py [--root DIR]
"""
import argparse
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SOC = 'drivers/soc/apple'
DTS = 'arch/arm64/boot/dts/apple'

# (header under drivers/soc/apple, u32 array, pmgr dtsi, PMGR instance label in it)
BINDINGS = [
    ('sleep-t8112.h', 't8112_ps_all', 't8112-pmgr.dtsi', 'pmgr'),
    ('sleep-t8112.h', 't8112_ps_aon_all', 't8112-pmgr.dtsi', 'pmgr_mini'),
    ('sleep-t8122.h', 't8122_ps_all', 't8122-pmgr.dtsi', 'pmgr'),
]

# (header under drivers/soc/apple, define prefix, pmgr dtsi, PMGR instance label in it, complete)
NAMED = [
    ('sleep-t8112.h', 'T8112_PS_', 't8112-pmgr.dtsi', 'pmgr', True),
    ('sleep-t8112.h', 'T8112_AON_', 't8112-pmgr.dtsi', 'pmgr_mini', True),
    # t602x-pmgr.dtsi lists part of each PMGR instance; sleep-adt-check.py NAMED binds every word.
    ('sleep-t6020.h', 'T6020_PS_', 't602x-pmgr.dtsi', 'pmgr', False),
    ('sleep-t6020.h', 'T6020_PSE_', 't602x-pmgr.dtsi', 'pmgr_east', False),
    ('sleep-t6020.h', 'T6020_PSA_', 't602x-pmgr.dtsi', 'pmgr_mini', False),
    ('sleep-t6020.h', 'T6020_PSG_', 't602x-pmgr.dtsi', 'pmgr_gfx', True),
    ('sleep-t6020.h', 'T6021_PSS_', 't602x-pmgr.dtsi', 'pmgr_south', True),
    ('sleep-t8122.h', 'T8122_PS_', 't8122-pmgr.dtsi', 'pmgr', True),
    ('sleep-t8122.h', 'T8122_AON_', 't8122-pmgr.dtsi', 'pmgr_mini', True),
    ('sleep-t6030.h', 'T6030_PS_', 't6030-pmgr.dtsi', 'pmgr', False),
    ('sleep-t6030.h', 'T6030_AON_', 't6030-pmgr.dtsi', 'pmgr_mini', False),
]

# defines with a NAMED prefix that are values written to a word, not word offsets
VALUES = {'T8122_PS_AUTO_IDLE', 'T6030_PS_GPU_AFR_ON', 'T6030_PS_GPU_AFR_AUTO'}


def strip_comments(text):
    return re.sub(r'/\*.*?\*/|//[^\n]*', ' ', text, flags=re.S)


def array(text, name, bound='', ctype='u32'):
    decl = rf'static const {re.escape(ctype)} {re.escape(name)}\[{re.escape(bound)}\]'
    m = re.search(rf'{decl}\s*=\s*\{{(.*?)\}};', strip_comments(text), re.S)
    if not m:
        return None
    return literal_values(m[1], name)


def literal_values(body, name):
    # Only plain integer literals, one per element: anything else (an expression, a macro) would make the
    # literals read here differ from the compiled array.
    items = [x.strip() for x in body.split(',')]
    if items and items[-1] == '':
        items.pop()
    for x in items:
        if not re.fullmatch(r'(0[xX][0-9a-fA-F]+|[1-9]\d*|0)[uU]?', x):
            raise ValueError(f'{name}: element {x!r} is not an integer literal')
    return [int(x.rstrip('uU'), 0) for x in items]


def block(text, start):
    """The text between the '{' at start and its matching '}'."""
    depth = 0
    for i in range(start, len(text)):
        if text[i] == '{':
            depth += 1
        elif text[i] == '}':
            depth -= 1
            if depth == 0:
                return text[start + 1:i]
    raise ValueError('unbalanced braces')


def top_level(body):
    """A node body without its child nodes."""
    out, depth = [], 0
    for c in body:
        if c == '{':
            depth += 1
        elif c == '}':
            depth -= 1
        elif depth == 0:
            out.append(c)
    return ''.join(out)


def instances(text):
    """PMGR instance label -> power-controller reg offsets, from the &label { ... }; blocks of a pmgr dtsi.

    Every power-controller@ in a block must give its offset: a node without a plain top-level
    <offset size> reg, or with a unit address that is not its offset, is an error."""
    text = strip_comments(text)
    out = {}
    for m in re.finditer(r'^&(\w+)\s*\{', text, re.M):
        body = block(text, m.end() - 1)
        offs = out.setdefault(m[1], [])
        for n in re.finditer(r'power-controller@([0-9a-fA-F]+)\s*', body):
            if body[n.end():n.end() + 1] != '{':
                raise ValueError(f'power-controller@{n[1]}: no node body')
            props = top_level(block(body, n.end()))
            r = re.search(r'(?:^|[;\s])reg\s*=\s*<\s*(0x[0-9a-fA-F]+|\d+)\s+(0x[0-9a-fA-F]+|\d+)\s*>\s*;', props)
            if not r:
                raise ValueError(f'power-controller@{n[1]}: no plain <offset size> reg')
            unit, reg = int(n[1], 16), int(r[1], 0)
            if unit != reg:
                raise ValueError(f'power-controller@{n[1]}: unit address != reg {reg:#x}')
            offs.append(reg)
    return out


def labels(text):
    """power-controller label -> (PMGR instance label, reg offset), from the &label { ... }; and
    &DIE_NODE(label) { ... }; blocks of a pmgr dtsi (DIE_NODE(x) is die 0's x)."""
    text = strip_comments(text)
    out = {}
    for m in re.finditer(r'^&(?:DIE_NODE\((\w+)\)|(\w+))\s*\{', text, re.M):
        inst = m[1] or m[2]
        body = block(text, m.end() - 1)
        for n in re.finditer(r'(?:DIE_NODE\((\w+)\)|(\w+))\s*:\s*power-controller@([0-9a-fA-F]+)\s*', body):
            if body[n.end():n.end() + 1] != '{':
                raise ValueError(f'power-controller@{n[3]}: no node body')
            props = top_level(block(body, n.end()))
            r = re.search(r'(?:^|[;\s])reg\s*=\s*<\s*(0x[0-9a-fA-F]+|\d+)\s+(0x[0-9a-fA-F]+|\d+)\s*>\s*;', props)
            if not r:
                raise ValueError(f'power-controller@{n[3]}: no plain <offset size> reg')
            label = n[1] or n[2]
            if label in out:
                raise ValueError(f'{label}: labelled twice')
            out[label] = (inst, int(r[1], 0))
    return out


def defines(text, prefix):
    """name -> value of every '#define <prefix>NAME <hex>' line."""
    return {m[1]: int(m[2], 16) for m in
            re.finditer(rf'^#define ({re.escape(prefix)}[A-Z0-9_]+)[ \t]+(0x[0-9a-fA-F]+)[ \t]*$', text, re.M)}


def named(root):
    """(errors, bound (header, define) pairs, unbound (header, define) pairs) of the NAMED bindings."""
    errors, bound, unbound = [], set(), set()
    for header, prefix, dtsi, inst, complete in NAMED:
        try:
            nodes = labels((root / DTS / dtsi).read_text())
        except ValueError as e:
            errors.append(f'{dtsi}: {e}')
            continue
        defs = defines((root / SOC / header).read_text(), prefix)
        if not defs:
            errors.append(f'{header}: no {prefix}* defines')
        for name, value in sorted(defs.items()):
            if name in VALUES:
                continue
            label = 'ps_' + name[len(prefix):].lower()
            node = nodes.get(label)
            if node is None:
                if complete:
                    errors.append(f'{header}: {name}: no {label} in {dtsi}')
                unbound.add((header, name))
            elif node[0] != inst:
                errors.append(f'{header}: {name}: {label} is under &{node[0]}, not &{inst}')
            elif node[1] != value:
                errors.append(f'{header}: {name} = {value:#x}, {dtsi} {label} reg = {node[1]:#x}')
            else:
                bound.add((header, name))
    return errors, bound, unbound


M2_PERIPHERALS = ('t8112-peripherals.dtsi', 't6020-peripherals.dtsi', 't6021-peripherals.dtsi')


def node_properties(text, label):
    text = strip_comments(text)
    node, = re.finditer(rf'^\s*{label}:\s*[\w-]+@[0-9a-fA-F]+\s*\{{', text, re.M)
    return top_level(block(text, node.end() - 1))


def reg_windows(text, label):
    """Read one node's reg as literal address/size pairs with two cells each."""
    body = node_properties(text, label)
    reg, = re.findall(r'^\s*reg\s*=\s*([^;]+);', body, re.M)
    pairs = []
    for entry in reg.split(','):
        row = re.fullmatch(r'\s*<([^<>]*)>\s*', entry)
        cells = row[1].split() if row else []
        if len(cells) != 4 or not all(re.fullmatch(r'0x[0-9a-fA-F]+|0|[1-9]\d*', c) for c in cells):
            raise ValueError(f'{label}: expected four literal cells in {entry.strip()}')
        hi, lo, shi, slo = (int(x, 0) for x in cells)
        pair = (hi << 32) | lo, (shi << 32) | slo
        if max(hi, lo, shi, slo) >= 1 << 32 or not pair[1]:
            raise ValueError(f'{label}: invalid window {entry.strip()}')
        pairs.append(pair)
    return pairs


def m2_planes(mcc, errors):
    """M2 MCC reg[1] spans all planes. Each has the same error windows."""
    if len(mcc) < 2:
        raise ValueError('T8112: no MCC plane aperture')
    base, size = mcc[1]
    inside = sorted((a - base, n) for a, n in errors if base <= a < base + size)
    if not inside or inside[0][0] != 0:
        raise ValueError('T8112: no error window at the first plane')
    count = sum(n == inside[0][1] for _, n in inside)
    stride, rest = divmod(size, count)
    first = [(a, n) for a, n in inside if a < stride]
    if (count < 2 or rest or any(a + n > stride for a, n in first) or
            any(a + n > b for (a, n), (b, _) in zip(first, first[1:])) or
            inside != [(i * stride + a, n) for i in range(count) for a, n in first]):
        raise ValueError('T8112: inconsistent MCC plane windows')
    return base, stride, count


def m2_controllers(mcc, errors):
    """The Pro and Max share two control windows followed by one window per controller."""
    banks = mcc[2:]
    if not banks or len(set(mcc)) != len(mcc) or [w for w in errors if w in mcc] != banks:
        raise ValueError('MCC and error handler disagree on controller windows')
    base, stride = banks[0]
    if any(a != base + i * stride or n != stride for i, (a, n) in enumerate(banks)):
        raise ValueError('nonuniform MCC controller windows')
    return banks


def m2_geometry(root):
    def windows(path):
        text = (root / DTS / path).read_text()
        return reg_windows(text, 'm2_mcc'), reg_windows(text, 'm2_error_handler')

    base, stride, count = m2_planes(*windows(M2_PERIPHERALS[0]))
    pro, max_banks = (m2_controllers(*windows(p)) for p in M2_PERIPHERALS[1:])
    if len(pro) < 4 or len(max_banks) <= len(pro) or max_banks[:len(pro)] != pro:
        raise ValueError('T6021 must extend the T6020 MCC windows')
    return {
        'sleep-t8112.h': {'T8112_MCC_PLANES_BASE': base, 'T8112_MCC_PLANE_STRIDE': stride,
                          'T8112_MCC_NPLANES': count},
        'sleep-t6020.h': {'T6020_AMCC_PLANES': len(pro), 'T6021_AMCC_PLANES': len(max_banks),
                          'T6021_MCC3': max_banks[3][0], 'T6021_MCC_STRIDE': max_banks[3][1],
                          'T6021_MCC_EXTRA': len(max_banks) - len(pro)},
    }


def check_m2_geometry(root):
    errors, bound = [], set()
    try:
        want = m2_geometry(root)
    except ValueError as e:
        return [f'M2 sleep windows: {e}'], bound
    for header, symbols in want.items():
        text = strip_comments((root / SOC / header).read_text())
        for name, value in symbols.items():
            defs = re.findall(rf'^[ \t]*#[ \t]*define[ \t]+{name}\b(.*)$', text, re.M)
            m = re.fullmatch(r'\s+(0x[0-9a-fA-F]+|0|[1-9]\d*)(?:ULL)?\s*', defs[0]) if len(defs) == 1 else None
            if not m or int(m[1], 0) != value:
                errors.append(f'{header}: expected one {name} literal equal to {value:#x}')
            else:
                bound.add((header, name))
    return errors, bound


NCO_DRIVER = 'drivers/clk/clk-apple-nco.c'
NCO_DTS = 't602x-die0.dtsi'


def nco_define(text, name):
    """Require one definition, including the entire enable-bit expression."""
    defs = re.findall(rf'^[ \t]*#[ \t]*define[ \t]+{name}\b(.*)$', text, re.M)
    if len(defs) != 1:
        raise ValueError(f'expected one definition of {name}')
    value = defs[0].strip()
    if name.endswith('_COMPATIBLE'):
        if re.fullmatch(r'"[^"]+"', value):
            return value
    elif name in ('CTRL_ENABLE', 'T6020_NCO_CTRL_EN'):
        bit = re.fullmatch(r'BIT\((0|[1-9]\d?)\)', value)
        if bit and int(bit[1]) < 32:
            return 1 << int(bit[1])
    elif re.fullmatch(r'0x[0-9a-fA-F]+|0|[1-9]\d*', value):
        return int(value, 0)
    raise ValueError(f'unexpected {name} definition: {value}')


def nco_channels(size, span, stride):
    """As in applnco_probe, count the final channel as soon as its registers fit."""
    if not 0 < span <= stride or size < span:
        raise ValueError('invalid channel window')
    return (size - span) // stride + 1


def check_nco(root):
    """Check the sleep profile against the DT resource and the provider's register layout."""
    try:
        dt = (root / DTS / NCO_DTS).read_text()
        driver = strip_comments((root / NCO_DRIVER).read_text())
        sleep = strip_comments((root / SOC / 'sleep-t6020.h').read_text())
        (_, size), = reg_windows(dt, 'nco')
        compat, = re.findall(r'^\s*compatible\s*=\s*([^;]+);', node_properties(dt, 'nco'), re.M)
        names = re.split(r'\s*,\s*(?=")', compat.strip())
        if not all(re.fullmatch(r'"[^"]+"', n) for n in names):
            raise ValueError('expected a list of compatible strings')
        ids = re.findall(r'\.compatible\s*=\s*("[^"]+")', driver)
        if not set(names).intersection(ids):
            raise ValueError('clock driver does not match the NCO node')

        stride = nco_define(driver, 'NCO_CHANNEL_STRIDE')
        span = nco_define(driver, 'NCO_CHANNEL_REGSIZE')
        want = {'COMPATIBLE': names[0], 'CHANS': nco_channels(size, span, stride),
                'STRIDE': stride, 'REGSIZE': span, 'CTRL_EN': nco_define(driver, 'CTRL_ENABLE')}
        for reg in ('CTRL', 'DIV', 'INC1', 'INC2', 'ACCINIT'):
            want[reg] = nco_define(driver, 'REG_' + reg)
        for suffix, value in want.items():
            name = 'T6020_NCO_' + suffix
            if nco_define(sleep, name) != value:
                raise ValueError(f'{name} must equal {value}')
    except ValueError as e:
        return [f'M2 NCO: {e}']
    return []


def check(root):
    errors = []
    for header, name, dtsi, inst in BINDINGS:
        try:
            have = array((root / SOC / header).read_text(), name)
        except ValueError as e:
            errors.append(f'{header}: {e}')
            continue
        if have is None:
            errors.append(f'{header}: {name} not found')
            continue
        try:
            want = instances((root / DTS / dtsi).read_text()).get(inst)
        except ValueError as e:
            errors.append(f'{dtsi}: {e}')
            continue
        if not want:
            errors.append(f'{dtsi}: no power-controller nodes under &{inst}')
            continue
        if len(set(have)) != len(have):
            errors.append(f'{header}: {name} lists a word twice')
        missing, extra = sorted(set(want) - set(have)), sorted(set(have) - set(want))
        if missing or extra:
            errors.append(f'{header}: {name} != {dtsi} &{inst}: missing {[hex(x) for x in missing]}, '
                          f'not in the DT {[hex(x) for x in extra]}')
    errors += named(root)[0]
    errors += check_m2_geometry(root)[0]
    errors += check_nco(root)
    return errors


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', type=Path, default=ROOT)
    a = ap.parse_args()
    errors = check(a.root)
    for e in errors:
        print('MISMATCH', e)
    _, bound, unbound = named(a.root)
    for header, name in sorted(unbound):
        print(f'UNBOUND {header}: {name} (no DT node)')
    print(f'{len(check_m2_geometry(a.root)[1])} M2 memory-controller constants checked')
    print(f'{len(BINDINGS)} power-state lists and {len(bound)} named power-state words checked against the '
          f'device tree, {len(errors)} mismatches, {len(unbound)} named words not in the DT')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
