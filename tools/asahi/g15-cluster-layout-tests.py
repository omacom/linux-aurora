#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Check the clustered tiling layout of the G15 encoder for two and four clusters.

ClusterLayout and ClusterLayout::new() are extracted unchanged from encode.rs, with the
PB heap and clustering buffer sizes from hw.rs. Geometry is a model of the three fields
the layout reads. The expected offsets are written out as numbers, so a change of any
region size fails here. No firmware, kernel build or device is used.
"""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
G15 = ROOT / 'drivers/gpu/drm/asahi/g15'

MUTATIONS = {
    'two-cluster-regions': ('num_clusters > 2', 'num_clusters > 4'),
    'm4-without-floor': ('m4_size.max(0x1c00)', 'm4_size'),
    'm1-without-scaling': ('align(blocks * 0x44, 128).max(0x4000)', '0x4000 + 0 * blocks'),
    'tail-pointers-for-two': ('num_clusters as u64 * geo.e * 8', '2 * geo.e * 8'),
    'pb-pages-for-two': ('0x10 * num_clusters as u64', '0x10 * 2'),
}

TESTS = r'''
#[cfg(test)]
mod cluster_layout_tests {
    use super::*;

    const BASE: u64 = 0x1000000;
    // 2560x1600 with 32x32 utiles: 80x50 tiles, E = (4 * 20) * (4 * 16).
    const SCREEN: Geometry = Geometry { tx: 80, ty: 50, e: 5120 };
    const SEGMENTS: u64 = 64 * 5 * 5120;

    #[test]
    fn two_clusters() {
        let l = ClusterLayout::new(&SCREEN, BASE, 2);
        assert_eq!(l.ct, BASE);
        assert_eq!(l.m2, BASE + SEGMENTS);
        assert_eq!(l.m3, l.m2 + 0xc00);
        assert_eq!(l.m4, l.m3 + 0xa00);
        assert_eq!(l.m1, l.m4 + 0x800);
        assert_eq!(l.bytes, SEGMENTS + 0x1e80);
        assert_eq!(l.tpc_bytes, 0x14000);
        assert_eq!(l.segment_control, 0x200440);
        assert_eq!(l.pb_pages, 0x3c);
    }

    #[test]
    fn four_clusters() {
        let l = ClusterLayout::new(&SCREEN, BASE, 4);
        assert_eq!(l.ct, BASE);
        assert_eq!(l.m2, BASE + SEGMENTS);
        assert_eq!(l.m3, l.m2 + 0x1180);
        assert_eq!(l.m4, l.m3 + 0x2800);
        assert_eq!(l.m1, l.m4 + 0x1c00);
        assert_eq!(l.bytes, SEGMENTS + 0x9580);
        assert_eq!(l.tpc_bytes, 0x28000);
        assert_eq!(l.segment_control, 0x280540);
        assert_eq!(l.pb_pages, 0x5c);
    }

    #[test]
    fn m1_grows_with_the_tiles() {
        // The largest render, 16384x16384, still uses the minimum.
        let g = Geometry { tx: 512, ty: 512, e: 262144 };
        let l = ClusterLayout::new(&g, 0, 4);
        assert_eq!(l.bytes - l.m1, 0x4000);
        // 1280x1280 tiles are 251 blocks of 0x44 bytes, rounded up to 128.
        let g = Geometry { tx: 1280, ty: 1280, e: 5120 };
        let l = ClusterLayout::new(&g, 0, 4);
        assert_eq!(l.bytes - l.m1, 0x4300);
    }

    #[test]
    fn clustering_buffer_limit() {
        let fits = |e, clusters| {
            ClusterLayout::new(&Geometry { tx: 48, ty: 272, e }, 0, clusters).bytes
                <= hw::client::CT_SIZE
        };
        // E is a multiple of 256. Four clusters need 0x7700 bytes more, so they stop one step
        // earlier; the engine then encodes the render without clustering.
        assert!(fits(12800, 4));
        assert!(!fits(13056, 4));
        assert!(fits(13056, 2));
        assert!(!fits(13312, 2));
    }
}
'''


def item(text, marker):
    start = text.index(marker)
    end = text.index('{', start) + 1
    depth = 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[start:end]


def program(mutation):
    encode = (G15 / 'encode.rs').read_text()
    hw = (G15 / 'hw.rs').read_text()
    body = item(encode, 'impl ClusterLayout {')
    if mutation:
        old, new = MUTATIONS[mutation]
        assert body.count(old) == 1, mutation
        body = body.replace(old, new)
    sizes = [re.search(rf'pub\(crate\) const {name}: u64 = [^;]+;', hw)[0]
             for name in ('PB_HEAP_SIZE', 'CT_SIZE')]
    return '\n'.join([
        '#![allow(dead_code)]',
        'mod hw { pub(crate) mod client {', *sizes, '} }',
        'pub(crate) struct Geometry { tx: u32, ty: u32, e: u64 }',
        item(encode, 'const fn div_round_up('), item(encode, 'const fn align('),
        item(encode, 'pub(crate) struct ClusterLayout {'), body, TESTS])


def run(mutation):
    with tempfile.TemporaryDirectory() as tmp:
        src, exe = Path(tmp) / 'layout.rs', Path(tmp) / 'layout'
        src.write_text(program(mutation))
        subprocess.run([os.environ.get('HOSTRUSTC', 'rustc'), '--edition=2021', '--test',
                        str(src), '-o', str(exe)], check=True)
        r = subprocess.run([str(exe)], capture_output=True, text=True, timeout=60)
    return {'exit': r.returncode, 'panicked': 'panicked at' in r.stdout + r.stderr,
            'output': r.stdout + r.stderr}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mutations', action='store_true')
    args = parser.parse_args()
    result = run(None)
    print(result['output'])
    if result['exit']:
        raise SystemExit(1)
    if args.mutations:
        killed = {}
        for name in MUTATIONS:
            r = run(name)
            killed[name] = r['exit'] == 101 and r['panicked']
        print(json.dumps(killed, indent=2))
        if not all(killed.values()):
            raise SystemExit('a mutation survived')


if __name__ == '__main__':
    main()
