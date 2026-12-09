#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Execute T6030 DCP callbacks and PHY clock functions on modeled registers."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import resource
import subprocess
ROOT = Path(__file__).resolve().parents[2]
FUNCTIONS = {
    'include/linux/soc/apple/dp-tunnel.h': [
        'apple_dp_tunnel_t6030_pclk', 'apple_dp_tunnel_t8132_pclk',
        'apple_dp_tunnel_pclks', 'apple_dp_tunnel_t8132_rate_ok'],
    'drivers/gpu/drm/apple/dcp-fabric-core.h': ['dcp_fabric_t6030_pclk'],
    'drivers/gpu/drm/apple/dcp-fabric-session.h': [
        'dcp_fabric_callback_valid', 'dcp_fabric_clock_refused'],
    'drivers/phy/apple/atc.c': [
        'apple_atc_tunnel_t8122_clock', 'apple_atc_tunnel_pclk', 'atc_t8122_tunnel_apb',
        'atc_t8122_tunnel_stop', 'atc_t8122_tunnel_pclk', 'atc_t8122_tunnel_start',
        'apple_atc_dp_tunnel_rate_source'],
    'drivers/gpu/drm/apple/dcp-fabric.c': [
        'dcp_fabric_t603x', 'dcp_phy_clocks_tunnel', 'dcp_phy_tunnel_rate',
        'dcp_route_clock_rate', 'dcp_tunnel_set_rate'],
}
OPTIONAL_FUNCTIONS = {
    'include/linux/soc/apple/dp-tunnel.h': [
        'apple_dp_tunnel_t6031_pclk', 'apple_dp_tunnel_t603x_pclk'],
    'drivers/gpu/drm/apple/dcp-fabric-core.h': [
        'dcp_fabric_t6031_pclk', 'dcp_fabric_t603x_pclk'],
}
CASES = ['dual-start', 'reverse-start', 'stop-second', 'same-rate',
         'stale-owner', 'same-source', 'retune-one', 'busy-mode', 'busy-pll',
         'invalid-source', 'invalid-rate', 'wrong-generation', 'failed-cleanup', 'failed-final-stop',
         'stale-ack', 'unflagged-ack']
CASES += ['fail-start-' + str(i) for i in range(4)]
CASES += ['t6050-dpin-clocks', 't6040-tunnel-clock', 't6031-sources', 't6031-dual-pipe-clocks']

def function(source, name):
    match = re.search(r'^(?:static\s+)?(?:inline\s+)?(?:unsigned\s+)?(?:int|void|bool)\s+' + name +
                      r'\([^;]*?\)\n\{', source, re.M | re.S)
    if not match:
        raise ValueError('Missing production function: ' + name)
    pos = source.index('{', match.start()) + 1
    level = 1
    while level:
        level += (source[pos] == '{') - (source[pos] == '}')
        pos += 1
    return source[match.start():pos] + '\n'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--mode', choices=['baseline', 'target'], default='baseline')
    parser.add_argument('--callback-ref')
    parser.add_argument('--pclk-function', type=Path)
    args = parser.parse_args()
    bodies = {}
    for path, names in FUNCTIONS.items():
        text = (ROOT / path).read_text()
        for name in names:
            bodies[name] = function(text, name)
        for opt_name in OPTIONAL_FUNCTIONS.get(path, ()):
            try:
                bodies[opt_name] = function(text, opt_name)
            except ValueError:
                pass
    if args.callback_ref:
        original = subprocess.check_output(
            ['git', 'show', args.callback_ref + ':drivers/gpu/drm/apple/dcp-fabric.c'],
            cwd=ROOT, text=True)
        bodies['dcp_tunnel_set_rate'] = function(original, 'dcp_tunnel_set_rate')
    if args.pclk_function:
        bodies['atc_t8122_tunnel_pclk'] = args.pclk_function.read_text()
    # The tunnel pixel clock gates (APPLE_DP_TUNNEL_PCLK*) are dp-tunnel.h's.
    lines = iter([line for path in ('include/linux/soc/apple/dp-tunnel.h',
                                    'drivers/phy/apple/atc.c')
                  for line in (ROOT / path).read_text().splitlines(keepends=True)
                  if not line.startswith('#define _LINUX_')])
    defines = []
    for line in lines:
        if line.startswith('#define'):
            definition = line
            while line.rstrip().endswith('\\'):
                line = next(lines)
                definition += line
            defines.append(definition)
    code = (ROOT / 'tools/asahi/t6030-clock/fixture.c').read_text().replace(
        '/* REGISTER_DEFINES */', ''.join(defines) + re.search(
            r'enum atcphy_generation \{.*?\n\};',
            (ROOT / 'drivers/phy/apple/atc.c').read_text(), re.S).group()).replace(
        '/* PRODUCTION_FUNCTIONS */', '\n'.join(bodies.values()))
    args.out.mkdir(parents=True, exist_ok=True)
    source = args.out / 'production.c'
    source.write_text(code)
    binary = args.out / 'production'
    cflags = ['cc', '-std=gnu11', '-g', '-Wall', '-Wextra', '-Werror',
              '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
              '-Wno-unused-parameter', '-Wno-unused-function']
    if args.mode == 'target':
        cflags.append('-DT6031_STRICT_TARGET=1')
    subprocess.run(cflags + [str(source), '-o', str(binary)], check=True)
    def no_core():
        resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    results = []
    for case in CASES:
        run = subprocess.run([str(binary), case], capture_output=True,
                             text=True, preexec_fn=no_core)
        results.append({'case': case, 'exit': run.returncode,
                        'stdout': run.stdout, 'stderr': run.stderr})
    receipt = {'production_bodies': {name: hashlib.sha256(body.encode()).hexdigest()
                                    for name, body in bodies.items()},
               'translation_sha256': hashlib.sha256(code.encode()).hexdigest(),
               'hardware_access': False, 'original_callback_ref': args.callback_ref,
               'pclk_function_override': str(args.pclk_function) if args.pclk_function else None,
               'results': results}
    (args.out / 'receipt.json').write_text(json.dumps(receipt, indent=2) + '\n')
    print(json.dumps(results, indent=2))
    if any(row['exit'] for row in results):
        raise SystemExit(1)
if __name__ == '__main__':
    main()
