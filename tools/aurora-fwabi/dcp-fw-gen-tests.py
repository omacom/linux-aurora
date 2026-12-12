#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The DCP facts file must cover every method each driver table calls.

Control: every driver method table (dcp_method_entry in drivers/gpu/drm/apple) is bound to
a firmware interface in dcp-fw-gen.py BINDINGS, every IOMFB_METHOD tag of it
is a method of that interface in drivers/gpu/drm/apple/dcp-fw-facts.json, and
the generated 27.2 shape table parses back to the facts. Mutations prove the
check reads the tags: dropping a method a driver table calls, or renumbering
every method by one, must fail. A renumbered table (SHAPE_BASES) must give
each method its base tag's sizes; shifting the sizes by one tag must fail.

The backend labels of version_utils.h that --labels binds (LABELS) must pass
its rule. Mutations prove it reads the dispatch and the facts: swapping the
12.3 and 13.5 backends in dcp.c's power-off switch, or dropping the 12.3
interface from the facts, must fail.

Usage: tools/aurora-fwabi/dcp-fw-gen-tests.py [--work DIR] [--mutation NAME]
"""
import argparse
import importlib.util
import json
import re
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('gen', ROOT / 'tools/aurora-fwabi/dcp-fw-gen.py')
gen = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gen)


def drop_used(methods, source, table):
    used = set(gen.driver_tags(source.read_text(), table))
    gone = sorted(used)[len(used) // 2]
    return [m for m in methods if m[0] != gone]


MUTATIONS = {
    'drop-used': drop_used,
    'renumber': lambda methods, source, table: [[f'A{int(t[1:]) + 1:03d}', i, o] for t, i, o in methods],
    # Same tags, each with its neighbour's sizes: only the shape check of a renumbered table sees it.
    'shape-shift': lambda methods, source, table: [[t, *methods[(n + 1) % len(methods)][1:]]
                                                   for n, (t, _, _) in enumerate(methods)]
                   if (source.name, table) in gen.SHAPE_BASES else methods,
}
# Mutations of the --labels inputs (dcp.c text or the facts), applied by themselves.
LABEL_MUTATIONS = ('label-swap', 'label-release')
# The backend labels --labels must prove; inventory.py marks them GENERATED.
LABELS = ('DCP_FIRMWARE_V_12_3', 'DCP_FIRMWARE_V_13_5', 'DCP_FIRMWARE_V_14_7_TEMPLATE',
          'DCP_FIRMWARE_V_26_6_DESKTOP', 'DCP_FIRMWARE_V_27_0')


def check_labels(facts, mutation):
    dcp_c = (gen.DCP / 'dcp.c').read_text()
    if mutation == 'label-swap':
        a, b = '\t\tiomfb_poweroff_v12_3(dcp);\n', '\t\tiomfb_poweroff_v13_3(dcp);\n'
        assert dcp_c.count(a) == 1 and dcp_c.count(b) == 1, 'label-swap: dispatch lines not found once'
        dcp_c = dcp_c.replace(a, '@@').replace(b, a).replace('@@', b)
    if mutation == 'label-release':
        facts = json.loads(json.dumps(facts))
        del facts['interfaces']['12.3']
    sources = {p.name: p.read_text() for p in sorted(gen.DCP.glob('iomfb*.c'))}
    proven, refused = gen.labels(facts, dcp_c, (gen.DCP / 'version_utils.h').read_text(), sources)
    got = {label for label, *_ in proven}
    missing = [x for x in LABELS if x not in got]
    assert not missing, f'backend labels not bound: {", ".join(f"{x} ({refused.get(x)})" for x in missing)}'
    return len(proven)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--work')
    ap.add_argument('--mutation', choices=sorted(MUTATIONS) + list(LABEL_MUTATIONS))
    a = ap.parse_args()
    facts = json.loads((gen.DCP / 'dcp-fw-facts.json').read_text())
    nlabels = check_labels(facts, a.mutation)
    if a.mutation in LABEL_MUTATIONS:
        return 0
    assert len(gen.BINDINGS) == len({(s, t) for s, t, _ in gen.BINDINGS}), 'a driver table is bound twice'
    # Every method table in the driver, in any source or header.
    found = {(p.name, t) for p in sorted(gen.DCP.iterdir()) if p.suffix in ('.c', '.h', '.inc')
             for t in re.findall(r'struct dcp_method_entry (\w+)\[', p.read_text())}
    unbound = found - {(s, t) for s, t, _ in gen.BINDINGS}
    assert not unbound, f'driver method tables without a firmware interface: {sorted(unbound)}'
    # Each binding's interface, mutated alone for a mutation run.
    for source, table, interface in gen.BINDINGS:
        f = json.loads(json.dumps(facts))
        iface = f['interfaces'][interface]
        if a.mutation:
            iface['methods'] = MUTATIONS[a.mutation](iface['methods'], gen.DCP / source, table)
        with tempfile.TemporaryDirectory(dir=a.work) as d:
            p = Path(d) / 'facts.json'
            p.write_text(json.dumps(f))
            methods = gen.load(p, interface)
        gen.check(methods, (gen.DCP / source).read_text(), table)
        if (source, table) in gen.SHAPE_BASES:
            base_table, base_interface = gen.SHAPE_BASES[(source, table)]
            gen.check_shapes(methods, gen.load(gen.DCP / 'dcp-fw-facts.json', base_interface),
                             (gen.DCP / source).read_text(), table, base_table)
    methods = gen.load(gen.DCP / 'dcp-fw-facts.json', '27.2')
    text = gen.emit(methods, '27.2')
    back = {t: (int(i, 16), int(o, 16)) for t, i, o in re.findall(r'\{ "(A\d{3})", (0x[0-9a-f]+), (0x[0-9a-f]+) \}', text)}
    assert back == methods, 'generated shape table does not parse back to the facts'
    print(f'PASS: {len(gen.BINDINGS)} driver tables are covered by their firmware interfaces; 27.2 round-trips; '
          f'{nlabels} backend labels bound')


if __name__ == '__main__':
    try:
        sys.exit(main())
    except AssertionError as e:
        tb = e.__traceback__
        while tb.tb_next:
            tb = tb.tb_next
        print(f'FAIL line {tb.tb_lineno} ({Path(tb.tb_frame.f_code.co_filename).name}): {e}')
        sys.exit(1)
