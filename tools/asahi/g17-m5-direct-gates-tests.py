#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test for the G17 direct-publication gates of mixed render/compute contexts.

1. `Backend::compute_direct()` (`runtime.rs`) sends a compute command of a context that has
   rendered through the render registry only when it has a render prefix
   (`packet.order.wait_through[0]`) and active renders. The production gate is compiled on
   the host and evaluated with active and inactive render work.
2. `Backend::render_direct()` (`runtime/render/direct.rs`) gathers the lent pair's own
   dependencies and allocates the source holds before `Port::render`, computes the hazards
   under `Port::render`, and takes `Port::m5_outer` (which every M5 compute publisher needs)
   only after both, immediately before reserving the outer room for the publication.
"""
import argparse
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
G17 = ROOT / 'drivers/gpu/drm/asahi/g17'

GATE = 'if self.context.render_seen()'


def item(source, signature):
    assert source.count(signature) == 1, signature
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def ordered_ok(source, *parts):
    at = -1
    for part in parts:
        if source.count(part) != 1:
            return False
        idx = source.index(part)
        if idx <= at:
            return False
        at = idx
    return True


def render_gate(compute_direct):
    """The `render_seen` clause of compute_direct's fallback condition, as Rust."""
    match = re.search(r'\n        (?:let render_frontier = )?if (self\.context\.render_seen\(\).*?)\n        \{',
                      compute_direct, re.S)
    assert match, 'compute_direct has no render prefix gate'
    return match.group(1).strip()


def build_harness(mutation=None):
    runtime = (G17 / 'runtime.rs').read_text()
    direct = (G17 / 'runtime/render/direct.rs').read_text()
    compute_direct = item(runtime, 'fn compute_direct(')
    render_direct = item(direct, 'pub(in crate::g17::runtime) fn render_direct(')

    if mutation == 'blanket-render-seen':
        assert GATE in compute_direct
        compute_direct = compute_direct.replace(
            '&& packet.order.wait_through[0].is_some()', '', 1)
    elif mutation == 'ignore-render-prefix':
        assert GATE in compute_direct
        compute_direct = compute_direct.replace(
            'packet.order.wait_through[0].is_some()', 'packet.order.wait_through[1].is_some()', 1)
    elif mutation == 'outer-before-dependencies':
        old = 'let mut dependencies = pair.own_dependencies(self.owner, packet)?;'
        assert old in render_direct
        render_direct = render_direct.replace(old, '', 1)
        anchor = 'let target = if let Some(guard) = m5_outer.as_ref() {'
        render_direct = render_direct.replace(anchor, old + '\n            ' + anchor, 1)
    elif mutation == 'outer-before-hazards':
        old = 'let m5_outer = m5.then(|| port.m5_outer_lock());'
        assert old in render_direct
        render_direct = render_direct.replace(old, '', 1)
        anchor = 'let render = port.render_lock();'
        render_direct = render_direct.replace(anchor, anchor + '\n            ' + old, 1)
    elif mutation == 'holds-under-render-lock':
        old = 'let render = port.render_lock();'
        assert old in render_direct
        render_direct = render_direct.replace(old, '', 1)
        anchor = 'let own_frag_qid = pair.qids()[1];'
        render_direct = render_direct.replace(anchor, old + '\n            ' + anchor, 1)
    elif mutation == 'hazards-unlocked':
        old = 'let render = port.render_lock();'
        assert old in render_direct
        render_direct = render_direct.replace(old, '', 1)
        anchor = 'let target = if let Some(guard) = m5_outer.as_ref() {'
        render_direct = render_direct.replace(anchor, old + '\n            ' + anchor, 1)

    gate = render_gate(compute_direct)
    lock_order_ok = ordered_ok(
        render_direct,
        'let mut dependencies = pair.own_dependencies(self.owner, packet)?;',
        'dependencies.compute_count = loan.compute_count;',
        'let mut holds = KVec::with_capacity(qid_holds.len(), GFP_KERNEL)?;',
        'let render = port.render_lock();',
        'if !lease.is_current() {\n                return Err(EBUSY);',
        'self.admission.publication_barriers(',
        'let m5_outer = m5.then(|| port.m5_outer_lock());',
        'port.observe_m5_render_locked(guard, priority)?',
        'let mut host = DirectHost {',
        'pair.publish(',
    )

    return f'''
#![allow(dead_code, unused_parens)]
struct Context {{ render_seen: bool, active: u32 }}
impl Context {{
    fn render_seen(&self) -> bool {{ self.render_seen }}
    fn render_active(&self) -> u32 {{ self.active }}
}}
struct Order {{ wait_through: [Option<u64>; 2] }}
struct Packet {{ order: Order }}
struct Backend {{ context: Context }}

impl Backend {{
    /// The production clause: true sends the command to the device-mutex path.
    fn render_gate(&self, packet: &Packet) -> bool {{
        {gate}
    }}
}}

fn gate(render_seen: bool, active: u32, wait_through: [Option<u64>; 2]) -> bool {{
    Backend {{ context: Context {{ render_seen, active }} }}
        .render_gate(&Packet {{ order: Order {{ wait_through }} }})
}}

fn main() {{
    assert!({str(lock_order_ok).lower()},
            "render_direct must gather dependencies and holds before Port::render, hazards under it, then m5_outer");
    // A compute-only context never needs the render registry.
    assert!(!gate(false, 0, [None, None]));
    assert!(!gate(false, 0, [Some(3), Some(2)]));
    // A context that rendered: only a render prefix needs the device mutex.
    assert!(!gate(true, 1, [None, None]), "independent compute of a rendering context must stay direct");
    assert!(!gate(true, 1, [None, Some(7)]), "a compute-only prefix must stay direct");
    assert!(gate(true, 1, [Some(0), None]), "a render prefix of earlier ioctls must take the device mutex");
    assert!(gate(true, 1, [Some(5), Some(7)]), "a render prefix must take the device mutex");
    assert!(!gate(true, 0, [Some(5), None]));
    println!("PASS g17-m5-direct-gates-tests");
}}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=['blanket-render-seen', 'ignore-render-prefix',
                                               'outer-before-dependencies', 'outer-before-hazards',
                                               'holds-under-render-lock', 'hazards-unlocked'])
    args = parser.parse_args()
    src = build_harness(args.mutation)
    rustc = os.environ.get('HOSTRUSTC', 'rustc')
    with tempfile.TemporaryDirectory(prefix='g17-direct-gates-') as td:
        rs = Path(td) / 'test.rs'
        exe = Path(td) / 'test'
        rs.write_text(src)
        subprocess.run([rustc, '-O', '-o', str(exe), str(rs)], check=True)
        res = subprocess.run([str(exe)])
        sys.exit(res.returncode)


if __name__ == '__main__':
    main()
