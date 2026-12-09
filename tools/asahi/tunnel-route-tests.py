#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host controls for display-engine clock eligibility at the DCP adapter.

The original fixture (tunnel-route/fixture.c) always runs. The T6031 fixture
(tunnel-route/t6031.c) adds the M3 Max multi-pipe scaffolding:

  --mode baseline  T6031 clocks sources {0, 2} only, as on 3572a9566.
  --mode target    T6031 clocks {0, 2, 4, 6} (RC-3), T6030 unchanged, and the
                   J514C/J516C HDMI dcpext0 asks for apple,typec-hybrid-first.

Both run the production DCP_FABRIC_SETTLING presence machine and the
typec_hybrid_first placement policy. Helpers Wave 3 adds are picked up
automatically when present (OPTIONAL) or with --extra-function FILE:NAME.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
FUNCTIONS = {
    'include/linux/soc/apple/dp-tunnel.h': ['apple_dp_tunnel_t6030_pclk',
                                            'apple_dp_tunnel_t8132_pclk'],
    'drivers/gpu/drm/apple/dcp-fabric-core.c': ['dcp_fabric_tunnel_clock_blocked'],
    'drivers/gpu/drm/apple/dcp-fabric.c': [
        'dcp_fabric_t603x', 'dcp_route_tunnel_clock_blocked',
        'dcp_fabric_snapshot_port', 'dcp_typec_tunnel_ctl'],
}
T6031_FUNCTIONS = {
    'include/linux/soc/apple/dp-tunnel.h': ['apple_dp_tunnel_t6030_pclk',
                                            'apple_dp_tunnel_t8132_pclk'],
    'drivers/gpu/drm/apple/dcp-fabric-core.c': [
        'dcp_fabric_tunnel_clock_blocked', 'dcp_fabric_presence_edge',
        'dcp_fabric_presence_sample', 'dcp_fabric_presence_expire',
        'dcp_fabric_available', 'dcp_fabric_score', 'dcp_fabric_fits',
        'dcp_fabric_tunnel_keeps_direct', 'dcp_fabric_tunnel_candidate'],
    'drivers/gpu/drm/apple/dcp-fabric.c': [
        'dcp_typec_hybrid_first', 'dcp_fabric_t603x', 'dcp_route_tunnel_clock_blocked',
        'dcp_fabric_snapshot_port', 'dcp_typec_tunnel_ctl'],
}
# T6031-aware helpers RC-3 may add; extracted when they exist.
OPTIONAL = {
    'include/linux/soc/apple/dp-tunnel.h': ['apple_dp_tunnel_t6031_pclk',
                                            'apple_dp_tunnel_t603x_pclk'],
    'drivers/gpu/drm/apple/dcp-fabric-core.c': ['dcp_fabric_t6031_pclk',
                                                'dcp_fabric_t603x_pclk'],
    'drivers/gpu/drm/apple/dcp-fabric.c': ['dcp_fabric_t6031', 'dcp_route_t6031'],
}
T6031_MUTATIONS = {
    'settling-skipped': ('presence->state = high ? DCP_FABRIC_PRESENT : DCP_FABRIC_SETTLING;',
                         'presence->state = high ? DCP_FABRIC_PRESENT : DCP_FABRIC_ABSENT;'),
    'early-expiry': ('time_before(now, presence->deadline)', 'false'),
    'hybrid-dt-ignored': ('READ_ONCE(typec_hybrid_first_dt)', 'false'),
    'hybrid-kept-back': ('!policy->hybrid_first &&', ''),
    'hdmi-lent-while-present': ('pipeline->presence == DCP_FABRIC_ABSENT',
                                'pipeline->presence != DCP_FABRIC_PRESENT'),
    't6031-not-t603x': ('of_machine_is_compatible("apple,t6031")',
                        'of_machine_is_compatible("apple,t6031-mutant")'),
}
# Each must make the fixture fail.
MUTATIONS = {
    'clock-ignored': ('& BIT(dpin)))', '& 0))'),
    'snapshot-ignores-yield': ('port->dp_wanted && !port->typec_yielded;', 'port->dp_wanted;'),
    'snapshot-two-slots': ('i < ARRAY_SIZE(port->slots); i++)\n\t\tport->core.owner[i]',
                           'i < 2; i++)\n\t\tport->core.owner[i]'),
}


def function(source, name):
    match = re.search(r'^(?:static\s+)?(?:inline\s+)?' +
                      r'(?:bool|int|void|u8|u64|unsigned int|struct (?:mux_control|dcp_fabric_route) \*)\s*' +
                      name + r'\([^;]*?\)\n\{', source, re.M | re.S)
    if not match:
        raise ValueError(name)
    pos = source.index('{', match.start()) + 1
    depth = 1
    while depth:
        depth += (source[pos] == '{') - (source[pos] == '}')
        pos += 1
    return source[match.start():pos] + '\n'


def extract(functions, optional=None, extra=()):
    """Production bodies, each file's in source order (callees first)."""
    found = []
    wanted = {path: list(names) for path, names in functions.items()}
    for path, names in (optional or {}).items():
        text = (ROOT / path).read_text()
        for name in names:
            if re.search(r'\b' + name + r'\(', text) and name not in wanted.get(path, []):
                wanted.setdefault(path, []).append(name)
    for item in extra:
        path, name = item.split(':')
        wanted.setdefault(path, []).append(name)
    for path, names in wanted.items():
        text = (ROOT / path).read_text()
        bodies = []
        for name in names:
            try:
                body = function(text, name)
            except ValueError:
                if name in (optional or {}).get(path, []):
                    continue
                raise
            bodies.append((text.index(body), name, body))
        found += [(name, body) for _, name, body in sorted(bodies)]
    return found


def build(out, name, text, defines=()):
    source = out / (name + '.c')
    source.write_text(text)
    binary = out / name
    subprocess.run(['cc', '-std=gnu11', '-Wall', '-Werror', '-Wno-unused-function'] +
                   ['-D' + d for d in defines] + [str(source), '-o', str(binary)], check=True)
    return subprocess.run([str(binary)], capture_output=True, text=True)


def core_header():
    header = (ROOT / 'drivers/gpu/drm/apple/dcp-fabric-core.h').read_text()
    return re.sub(r'^#include.*\n', '', header, flags=re.M)


def hybrid_first_dt():
    """J514C/J516C HDMI dcpext0 must ask for apple,typec-hybrid-first."""
    dts = ROOT / 'arch/arm64/boot/dts/apple'
    hdmi = (dts / 't603x-j514c-j516c-hdmi.dtsi').read_text()
    body = hdmi[hdmi.find('&dcpext0 {'):]
    return 'apple,typec-hybrid-first;' in body[:body.find('\n};')]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path)
    parser.add_argument('--mode', choices=('baseline', 'target'), default='baseline')
    parser.add_argument('--extra-function', action='append', default=[],
                        metavar='FILE:NAME', help='extra production body for the T6031 fixture')
    parser.add_argument('--root', type=Path, help='kernel tree (default: this one)')
    parser.add_argument('--no-hybrid-dt', action='store_true',
                        help='target: do not require apple,typec-hybrid-first in the J5x6C DT')
    args = parser.parse_args()
    global ROOT
    if args.root:
        ROOT = args.root.resolve()
    named = [(n, b) for n, b in extract(FUNCTIONS)]
    bodies = [b for _, b in named]
    header = core_header()
    with tempfile.TemporaryDirectory(prefix='tunnel-routes-') as temporary:
        out = args.out or Path(temporary)
        out.mkdir(parents=True, exist_ok=True)
        code = (ROOT / 'tools/asahi/tunnel-route/fixture.c').read_text().replace(
            '/* CORE_HEADER */', header).replace(
            '/* PRODUCTION_FUNCTIONS */', '\n'.join(bodies))

        for name, (old, new) in MUTATIONS.items():
            assert code.count(old) == 1, 'stale mutation: ' + name
            mutant = build(out, name, code.replace(old, new))
            assert mutant.returncode, 'mutation survived: ' + name
            print('PASS negative control:', name)
        run = build(out, 'production', code)
        print(run.stdout, end='')

        # T6031 multi-pipe scaffolding.
        t_named = extract(T6031_FUNCTIONS, OPTIONAL, args.extra_function)
        t_code = (ROOT / 'tools/asahi/tunnel-route/t6031.c').read_text().replace(
            '/* CORE_HEADER */', header).replace(
            '/* PRODUCTION_FUNCTIONS */', '\n'.join(b for _, b in t_named))
        target = ['T6031_TARGET=%d' % (args.mode == 'target')]
        t_run = build(out, 't6031', t_code, target)
        mutants = {}
        t_mutations = dict(T6031_MUTATIONS)
        if args.mode == 'target':
            t_mutations['dock-preference-skipped'] = (
                'if (!ordered && route == planned)', 'if (false && route == planned)')
        for name, (old, new) in t_mutations.items():
            if t_run.returncode:
                mutants[name] = 'not-evaluated'
                continue
            if old not in t_code:
                print('SKIP stale T6031 mutation:', name)
                mutants[name] = 'stale'
                continue
            mutant = build(out, 't6031-' + name, t_code.replace(old, new), target)
            assert mutant.returncode, 'T6031 mutation survived: ' + name
            mutants[name] = 'killed'
            print('PASS negative control (T6031):', name)
        assert t_run.returncode or sum(v == 'killed' for v in mutants.values()) >= 4, \
            'too few live T6031 mutations'
        print(t_run.stdout, end='')
        dt_ok = hybrid_first_dt()
        print('INFO J514C/J516C dcpext0 apple,typec-hybrid-first: %s' %
              ('present' if dt_ok else 'absent'))
        dt_fail = args.mode == 'target' and not args.no_hybrid_dt and not dt_ok
        if dt_fail:
            print('FAIL: target needs apple,typec-hybrid-first on the J5x6C HDMI dcpext0')
        receipt = {
            'mode': args.mode,
            'bodies': {name: hashlib.sha256(body.encode()).hexdigest() for name, body in named},
            't6031_bodies': {name: hashlib.sha256(body.encode()).hexdigest()
                             for name, body in t_named},
            'translation_sha256': hashlib.sha256(code.encode()).hexdigest(),
            't6031_translation_sha256': hashlib.sha256(t_code.encode()).hexdigest(),
            't6031_mutations': mutants, 'hybrid_first_dt': dt_ok,
            'exit': run.returncode, 'stdout': run.stdout, 'stderr': run.stderr,
            't6031_exit': t_run.returncode, 't6031_stdout': t_run.stdout,
        }
        (out / 'receipt.json').write_text(json.dumps(receipt, indent=2) + '\n')
        if run.returncode or t_run.returncode or dt_fail:
            raise SystemExit(1)


if __name__ == '__main__':
    main()
