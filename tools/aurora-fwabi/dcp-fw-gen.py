#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Generate the DCP method size table from drivers/gpu/drm/apple/dcp-fw-facts.json.

The facts give, per firmware interface version, every host-to-firmware
method tag with its input and output payload sizes. The generator prints a
C table of them:

    static const struct dcp_method_shape dcp_v27_2_shapes[] = {
            { "A000", 0x.., 0x.. },
            ...
    };

--check FILE checks the driver's method table for that interface (in FILE,
e.g. iomfb_v27.c's dcp_methods_27_2) against the facts: every tag the
driver calls must be a method of that firmware interface. --all checks
every table in BINDINGS against its interface; a table in SHAPE_BASES (a
SoC's renumbering of another table) must also give each method the request
and reply sizes of the base table's tag for it. The pushed payload sizes are
dcp-push-sizes.py's check.

--labels checks the driver backend labels of version_utils.h
(DCP_FIRMWARE_V_<major>_<minor>...): dcp.c's power-off dispatch sends the
label to a backend source, that source has a table in BINDINGS whose
interface is in the facts, and the interface's release is the release the
label names. A label passes only if every step holds. A label whose backend
has no bound table (the DCPLink sessions) does not pass.

Usage: tools/aurora-fwabi/dcp-fw-gen.py [--facts JSON] [--interface 27.2]
       [--check FILE [--table dcp_methods_27_2] | --all | --labels]
"""
import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DCP = ROOT / 'drivers/gpu/drm/apple'

# Every driver method table and the firmware interface it speaks:
# (source in drivers/gpu/drm/apple, table, interface in dcp-fw-facts.json).
BINDINGS = [
    ('iomfb_v12_3.c', 'dcp_methods', '12.3'),
    ('iomfb_v13_3.c', 'dcp_methods', '13.5'),
    ('iomfb_v14_7_tpl.c', 'dcp_methods', '14.7'),
    ('iomfb_v26_6_desktop.c', 'dcp_methods', '26.6.2'),
    ('iomfb_h17p.c', 'dcp_methods', '26.6.2-h17p'),
    ('iomfb_v27.c', 'dcp_methods_27_0', '27.0'),
    ('iomfb_v27.c', 'dcp_methods_27_2', '27.2'),
    ('iomfb_v27.c', 'dcp_methods_27_2_h17p', '27.2-h17p'),
    ('iomfb_v27.c', 'dcp_methods_27_3', '27.3'),
]

# Tables that renumber another table for one SoC's interface:
# (source, table) -> (base table in the same source, base interface). Every
# method such a table names must have, in its interface, the request and reply
# sizes that the base table's tag for the same driver method has in the base
# interface, and the table must name every method the base table names.
SHAPE_BASES = {
    ('iomfb_v27.c', 'dcp_methods_27_2_h17p'): ('dcp_methods_27_2', '27.2'),
}


def load(path, interface):
    facts = json.loads(Path(path).read_text())
    assert facts.get('kind') == 'dcp', f"{path}: not a DCP facts file (kind {facts.get('kind')!r})"
    methods = facts['interfaces'][interface]['methods']
    out = {}
    for tag, size_in, size_out in methods:
        assert re.fullmatch(r'A\d{3}', tag), f'{tag}: not a method tag'
        assert tag not in out, f'{tag}: listed twice'
        out[tag] = (size_in, size_out)
    return out


def emit(methods, interface):
    name = 'dcp_v' + re.sub(r'[^0-9A-Za-z]', '_', interface) + '_shapes'
    # A method whose payload the scan could not bound (null sizes) has no shape.
    rows = ''.join(f'\t{{ "{t}", {i:#x}, {o:#x} }},\n' for t, (i, o) in sorted(methods.items())
                   if i is not None and o is not None)
    return f'static const struct dcp_method_shape {name}[] = {{\n{rows}}};\n'


def driver_tags(source, table):
    m = re.search(rf'{table}\[\w+\]\s*=\s*\{{(.*?)\n\}};', source, re.S)
    assert m, f'{table}: no such method table'
    return re.findall(r'IOMFB_METHOD\("(A\d{3})"', m[1])


def driver_entries(source, table):
    """{driver method: tag} of a method table."""
    m = re.search(rf'{table}\[\w+\]\s*=\s*\{{(.*?)\n\}};', source, re.S)
    assert m, f'{table}: no such method table'
    return {fn: tag for tag, fn in re.findall(r'IOMFB_METHOD\("(A\d{3})",\s*(\w+)\)', m[1])}


def check_shapes(methods, base_methods, source, table, base_table):
    """A renumbered table: each method's sizes equal those of the base table's tag for it."""
    mine, base = driver_entries(source, table), driver_entries(source, base_table)
    assert set(mine) == set(base), \
        f'{table}: methods differ from {base_table}: {sorted(set(mine) ^ set(base))}'
    bad = [f'{fn} {base[fn]}{base_methods.get(base[fn])} -> {tag}{methods.get(tag)}'
           for fn, tag in sorted(mine.items())
           if None in (methods.get(tag) or (None,)) or methods.get(tag) != base_methods.get(base[fn])]
    assert not bad, f'{table}: sizes differ from {base_table}: {"; ".join(bad)}'
    moved = sum(mine[fn] != base[fn] for fn in mine)
    print(f'{table}: all {len(mine)} methods have the sizes of their {base_table} tag ({moved} renumbered)')

def check(methods, source, table):
    used = driver_tags(source, table)
    assert used, f'{table}: no methods'
    missing = [t for t in used if t not in methods]
    assert not missing, f'{table}: tags not in the firmware interface: {", ".join(missing)}'
    print(f'{table}: all {len(used)} driver tags are methods of the firmware interface ({len(methods)} methods)')


def poweroff_calls(dcp_c):
    """Label -> the backend power-off calls of its case in dcp.c's _dcp_poweroff() switch."""
    m = re.search(r'\nstatic (?:void|bool) _dcp_poweroff\(.*?\n\tswitch \(dcp->fw_compat\) \{\n(.*?)\n\t\}\n', dcp_c, re.S)
    assert m, 'dcp.c: no _dcp_poweroff() switch on fw_compat'
    out = {}
    for labels, body in re.findall(r'((?:\tcase \w+:\n)+)(.*?)\t\tbreak;\n', m[1], re.S):
        calls = re.findall(r'\b(iomfb_(?:poweroff_\w+|\w+_poweroff))\(dcp\)', body)
        for label in re.findall(r'case (\w+):', labels):
            out[label] = calls
    return out


def backend_of(name, sources):
    """Sources (name -> text) that define the power-off function NAME: directly, through the IOMFB template
    (#define DCP_FW suffix gives iomfb_poweroff_<suffix>), or through a rename of the template's name."""
    hits = set()
    for src, text in sources.items():
        fw = re.search(r'^#define DCP_FW (\w+)$', text, re.M)
        renamed = re.findall(r'^#define (iomfb_\w+) (iomfb_\w+)$', text, re.M)
        if re.search(rf'^(?:void|bool) {name}\(struct apple_dcp \*dcp\)$', text, re.M):
            hits.add(src)
        elif fw and any(new == name and old == f'iomfb_poweroff_{fw[1]}' for old, new in renamed):
            hits.add(src)
        elif fw and name == f'iomfb_poweroff_{fw[1]}' and not any(old == name for old, _ in renamed):
            hits.add(src)
    return hits


def labels(facts, dcp_c, version_utils, sources):
    """(proven, refused): proven = [(label, source, table, interface)] for every backend label that passes the
    --labels rule; refused = {label: reason}."""
    names = re.findall(r'\b(DCP_FIRMWARE_V_\w+)\b\s*[,=]', version_utils)
    assert names, 'version_utils.h: no DCP_FIRMWARE_V_ labels'
    calls = poweroff_calls(dcp_c)
    proven, refused = [], {}
    for label in names:
        rel = re.match(r'DCP_FIRMWARE_V_(\d+)_(\d+)(?:_|$)', label)
        if not rel:
            refused[label] = 'the label names no release'
            continue
        rel = f'{rel[1]}.{rel[2]}'
        srcs = {s for c in calls.get(label, []) for s in backend_of(c, sources)}
        if len(srcs) != 1:
            refused[label] = f'power-off dispatch reaches {len(srcs)} backend sources'
            continue
        src = srcs.pop()
        bound = [(t, i) for s, t, i in BINDINGS if s == src]
        if not bound:
            refused[label] = f'{src} has no method table in BINDINGS'
            continue
        match = [(t, i) for t, i in bound if i in facts['interfaces'] and re.match(r'\d+\.\d+', i)[0] == rel]
        if not match:
            refused[label] = f'no table of {src} speaks a {rel} interface in the facts'
            continue
        table, interface = match[0]
        proven.append((label, src, table, interface))
    return proven, refused


def tree_labels(facts_path=None):
    """labels() on the tree."""
    facts = json.loads(Path(facts_path or DCP / 'dcp-fw-facts.json').read_text())
    sources = {p.name: p.read_text() for p in sorted(DCP.glob('iomfb*.c'))}
    return labels(facts, (DCP / 'dcp.c').read_text(), (DCP / 'version_utils.h').read_text(), sources)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--facts', default=str(DCP / 'dcp-fw-facts.json'))
    ap.add_argument('--interface', default='27.2')
    ap.add_argument('--check', metavar='FILE')
    ap.add_argument('--table', default='dcp_methods_27_2')
    ap.add_argument('--all', action='store_true', help='check every table in BINDINGS')
    ap.add_argument('--labels', action='store_true', help='check the backend labels of version_utils.h')
    a = ap.parse_args()
    if a.labels:
        proven, refused = tree_labels(a.facts)
        for label, src, table, interface in proven:
            print(f'{label}: {src} {table} speaks interface {interface}')
        for label, why in refused.items():
            print(f'{label}: not bound ({why})')
        return
    if a.all:
        for source, table, interface in BINDINGS:
            check(load(a.facts, interface), (DCP / source).read_text(), table)
            if (source, table) in SHAPE_BASES:
                base_table, base_interface = SHAPE_BASES[(source, table)]
                check_shapes(load(a.facts, interface), load(a.facts, base_interface),
                             (DCP / source).read_text(), table, base_table)
        return
    methods = load(a.facts, a.interface)
    if a.check:
        check(methods, Path(a.check).read_text(), a.table)
    else:
        sys.stdout.write(emit(methods, a.interface))


if __name__ == '__main__':
    main()
