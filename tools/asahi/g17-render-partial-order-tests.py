#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Which of a render's waits hold its tiling kick, per render pairs of a queue.

Runs the production `render_barriers()` through the arguments `Pair::publish()` gives it
(`queue/render.rs`), with the production pair count (`pairs::select_board()`,
`pairs::per_owner()`), for a board of each cluster count and for one without an M5 board.

`fragment_busy` drains only the fragment work of the pair a partial render runs on, and a pair's
fragment ring is pipelined: a fragment kick starts while its ring predecessor's last tiles still
run. A fragment wait for a render therefore also holds the tiling kick, on the render's own pair
as on another. With several pairs per queue a compute wait or a same-VM attachment overlap can
stand for a render of another pair while one of the queue's other pairs holds a render that has
not retired, and they hold it as well. With one pair per queue (A18 Pro, one- and two-cluster M5),
or while the other pairs are idle, they stay on the fragment kick, so that tiling overlaps them,
and without `fragment_busy` nothing is promoted.

Each `--mutation` widens or drops one of these promotions and must fail.
"""
from pathlib import Path
import argparse
import os
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi'
G17 = ROOT / 'g17'


def item(source, signature, attributes=False):
    """The item that starts at `signature`, through its closing brace."""
    assert source.count(signature) == 1, signature
    start = source.index(signature)
    if attributes:
        while source[source.rfind('\n', 0, start - 1) + 1:start].strip().startswith('#['):
            start = source.rfind('\n', 0, start - 1) + 1
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def statement(source, pattern):
    found = re.findall(r'^ *((?:pub\(crate\) )?' + pattern + r'[^;]*;)', source, re.M)
    assert len(found) == 1, (pattern, found)
    return found[0]


def fixture():
    render = (G17 / 'queue/render.rs').read_text()
    pairs = (G17 / 'pairs.rs').read_text()
    kick = (G17 / 'fw/kick.rs').read_text()
    pairs_max = statement((ROOT / 'hw/t8140.rs').read_text(), 'const RENDER_PAIRS_MAX: usize =')
    calls = re.findall(r'let mut barriers =\s+(render_barriers\([^;]*\));\n', item(render, 'pub(crate) fn publish('))
    assert len(calls) == 1
    call = calls[0]
    kicks = '\n'.join([
        statement(kick, 'const QID_MAX: u8 ='), statement(kick, 'const KICK_TIMESTAMP_BITS: u32 ='), statement(kick, 'const KICK_TIMESTAMP_MASK: u64 ='),
        '#[derive(Copy, Clone, Debug, PartialEq, Eq)]', statement(kick, r'struct KickTimestamp\(u64\)'),
        item(kick, 'pub(crate) struct KickDependency {', True),
        statement(kick, 'const KICK_TIMESTAMP_HALF: u64 ='),
        'impl KickTimestamp {', statement(kick, r'const ZERO: Self = Self\(0\)'),
        statement(kick, 'const FIRST: Self ='),
        item(kick, 'pub(crate) const fn is_later_than('), '}',
        item(kick, 'impl KickDependency {').replace('crate::g17::fw::kick::', '')])
    counts = '\n'.join([
        statement(pairs, 'const MULTI_PAIRS: u8 ='), statement(pairs, 'const COMPUTE_CHANNELS_MAX: usize ='),
        statement(pairs, 'static PAIRS:'), statement(pairs, 'static COMPUTE_CHANNELS:'),
        item(pairs, 'pub(crate) const fn pairs_for_clusters('),
        item(pairs, 'pub(crate) fn select_board('), item(pairs, 'pub(crate) fn per_owner(')])
    counts = counts.replace('crate::g17::fw::m5::initdata::Board', 'crate::Board')
    return r'''
#![allow(warnings)]
mod hw { pub(crate) mod t8140 { pub(crate) mod queues { ''' + pairs_max + r''' } } }
pub struct Board { clusters: u32 }
impl Board { fn compute_channels(&self) -> u8 { 1 } }
mod g17 {
    pub(crate) mod pairs {
        use core::sync::atomic::{AtomicU8, Ordering::Relaxed};
        use crate::hw::t8140::queues::RENDER_PAIRS_MAX;
''' + counts + r'''
    }
    pub(crate) mod hazard { ''' + statement((G17 / 'hazard.rs').read_text(), 'const PUBLICATION_BARRIERS: usize =') + r''' }
    pub(crate) mod fw {
        pub(crate) mod kick { ''' + statement(kick, 'const KICK_DEPENDENCIES: usize =') + ' ' + statement(
            kick, 'const KICK_BARRIERS_MAX: usize =') + r''' }
        pub(crate) mod m5 { pub(crate) mod compute {
        pub(crate) fn explicit_dependency(_: &crate::Board) -> u8 { 3 }
    } } }
}
const ENOSPC: i32 = -28;
type Result<T = ()> = std::result::Result<T, i32>;
''' + kicks + '\n' + statement(render, 'const RENDER_INPUT_SOURCES_MAX: usize =') + '\n' + '#[derive(Copy, Clone)]\n' + item(render, 'pub(crate) struct RenderDependencies {') + '\n' + item(
        render, 'impl RenderDependencies {') + '\n' + item(render, 'struct RenderBarriers {') + '\n' + item(
        render, 'fn render_barriers(') + r'''

struct Pass { fragment_barriers: bool, stage_prefixes: bool }
struct Variant { fragment_busy: bool }
struct Pair { variant: Variant, board: Option<&'static Board> }
impl Pair {
    /// The barriers of a published render: `qids` are its pair's tiling and fragment queues.
    fn publish(&self, pass: &Pass, dependencies: &RenderDependencies, own_tiling: KickDependency,
        qids: [u8; 2]) -> RenderBarriers {
        let m5 = self.board.is_some();
        ''' + call + r'''
    }
}

const TILING: u8 = 4;
const FRAGMENT: u8 = 5;
/// The queues a wait can name: the pair's own fragment queue, another pair's, and compute.
const OTHER_FRAGMENT: u8 = 7;
const OTHER_OWNER: u8 = 9;
const COMPUTE: u8 = 12;
const FRAGMENT_COMPUTE: u8 = 13;
fn kick(qid: u8) -> KickDependency { KickDependency::new(qid, KickTimestamp::FIRST).unwrap() }

/// The queue and class of every wait of the tiling kick, and the queues + classes the fragment kick waits for.
fn waits(pair: &Pair, pass: &Pass, dependencies: &RenderDependencies) -> (Vec<(u8, u8)>, Vec<(u8, u8)>) {
    let barriers = pair.publish(pass, dependencies, kick(TILING), [TILING, FRAGMENT]);
    assert_eq!(barriers.tiling_types[barriers.tiling_count], 1, "the implicit parent's class follows");
    ((0..barriers.tiling_count).map(|i| (barriers.tiling[i].qid(), barriers.tiling_types[i])).collect(),
        (0..barriers.fragment_count).map(|i| (barriers.fragment[i].qid(), barriers.fragment_types[i])).collect())
}

/// A render behind an earlier one of its own pair that also waits for compute: `compute` before
/// tiling, `fragment_compute` before its fragment work only.
fn indirect() -> RenderDependencies {
    let mut waits = RenderDependencies::EMPTY;
    waits.render[0] = kick(FRAGMENT);
    waits.render_count = 1;
    waits.compute[0] = kick(COMPUTE);
    waits.compute_count = 1;
    waits.fragment_compute[0] = kick(FRAGMENT_COMPUTE);
    waits.fragment_compute_count = 1;
    waits
}

fn main() {
    static BOARDS: [Board; 4] = [Board { clusters: 1 }, Board { clusters: 2 }, Board { clusters: 4 }, Board { clusters: 8 }];
    let staged = Pass { fragment_barriers: false, stage_prefixes: true };
    let barriered = Pass { fragment_barriers: true, stage_prefixes: false };
    // The A18 Pro has no M5 board: its count stays as it starts.
    for board in std::iter::once(None).chain(BOARDS.iter().map(Some)) {
        if let Some(board) = board { g17::pairs::select_board(board); }
        let clusters = board.map(|board| board.clusters);
        let several = clusters.is_some_and(|clusters| clusters >= 4);
        assert_eq!(g17::pairs::per_owner() > 1, several, "{clusters:?} clusters");
        let class = if board.is_some() { 3 } else { 2 };
        let pair = Pair { variant: Variant { fragment_busy: true }, board };
        let undrained = Pair { variant: Variant { fragment_busy: false }, board };
        let typed = board.is_some();
        for pass in [&staged, &barriered] {
            // A fragment-only compute wait.
            let mut dependencies = indirect();
            let (tiling, fragment) = waits(&pair, pass, &dependencies);
            assert_eq!(fragment, [(TILING, 1), (FRAGMENT, 2), (FRAGMENT_COMPUTE, class)],
                "the fragment kick keeps every wait with same-pair class 2");
            // Untyped kicks promote own-pair fragment deps to tiling; typed M5 kicks keep TA overlapping 3D.
            let mut expected = Vec::new();
            if !typed { expected.push((FRAGMENT, 2)); }
            expected.push((COMPUTE, class));
            if several { expected.push((FRAGMENT_COMPUTE, class)); }
            assert_eq!(tiling, expected, "fragment-only compute wait, {clusters:?} clusters");
            assert_eq!(waits(&undrained, pass, &dependencies).0, [(COMPUTE, class)]);
            // Same-pair + cross-owner attachment overlaps.
            dependencies.hazards[0] = kick(FRAGMENT);
            dependencies.hazards[1] = kick(OTHER_OWNER);
            dependencies.hazard_count = 2;
            let (tiling, fragment) = waits(&pair, pass, &dependencies);
            assert_eq!(fragment, [(TILING, 1), (FRAGMENT, 2), (FRAGMENT_COMPUTE, class), (FRAGMENT, 2), (OTHER_OWNER, 1)]);
            if several {
                if !typed { expected.push((FRAGMENT, 2)); }
                expected.push((OTHER_OWNER, 2));
            }
            assert_eq!(tiling, expected, "attachment overlap, {clusters:?} clusters");
            assert_eq!(waits(&undrained, pass, &dependencies).0, [(COMPUTE, class)]);
            // The queue's other pairs are idle: neither indirect wait can stand for a render there.
            dependencies.sibling_in_flight = false;
            let (tiling, fragment) = waits(&pair, pass, &dependencies);
            assert_eq!(fragment, [(TILING, 1), (FRAGMENT, 2), (FRAGMENT_COMPUTE, class), (FRAGMENT, 2), (OTHER_OWNER, 1)]);
            let idle_expected: Vec<(u8, u8)> = if !typed {
                vec![(FRAGMENT, 2), (COMPUTE, class)]
            } else {
                vec![(COMPUTE, class)]
            };
            assert_eq!(tiling, idle_expected, "idle other pairs, {clusters:?} clusters");
            dependencies.sibling_in_flight = true;
            // A fragment wait that names a render of another pair: every count promotes it.
            dependencies.render[1] = kick(OTHER_FRAGMENT);
            dependencies.render_count = 2;
            let (tiling, fragment) = waits(&pair, pass, &dependencies);
            assert_eq!(fragment, [(TILING, 1), (FRAGMENT, 2), (OTHER_FRAGMENT, 1), (FRAGMENT_COMPUTE, class), (FRAGMENT, 2), (OTHER_OWNER, 1)]);
            let pos = usize::from(!typed);
            expected.insert(pos, (OTHER_FRAGMENT, 2));
            assert_eq!(tiling, expected, "another pair's render, {clusters:?} clusters");
            assert_eq!(waits(&undrained, pass, &dependencies).0, [(COMPUTE, class)]);
            // And whatever the other pairs hold.
            dependencies.sibling_in_flight = false;
            let idle_other: Vec<(u8, u8)> = if !typed {
                vec![(FRAGMENT, 2), (OTHER_FRAGMENT, 2), (COMPUTE, class)]
            } else {
                vec![(OTHER_FRAGMENT, 2), (COMPUTE, class)]
            };
            assert_eq!(waits(&pair, pass, &dependencies).0, idle_other,
                "another pair's render beside idle other pairs, {clusters:?} clusters");
        }
    }
    println!("PASS g17-render-partial-order: tiling waits for every render a fragment wait names; one pair per queue, or idle other pairs, tile beside compute waits and attachment overlaps");
}
'''


RENDER_PROMOTION = 'if ordered_partial && (!typed_kicks || dependency.qid() != own_fragment_qid) {'
HAZARD_PROMOTION = 'if ordered_indirect && (!typed_kicks || hazard.qid() != own_fragment_qid) {'

# name -> [(old, new)], each applied exactly once.
MUTATIONS = {
    'every-count': [('ordered_partial && render_pairs > 1 && dependencies.sibling_in_flight;', 'ordered_partial;')],
    'sibling-only': [('ordered_partial && render_pairs > 1 && dependencies.sibling_in_flight;',
                      'ordered_partial && dependencies.sibling_in_flight;')],
    'compute-every-count': [('queue is busy.\n        if ordered_indirect {', 'queue is busy.\n        if ordered_partial {')],
    'hazard-every-count': [(HAZARD_PROMOTION, 'if ordered_partial && (!typed_kicks || hazard.qid() != own_fragment_qid) {')],
    'count-ignored': [('crate::g17::pairs::per_owner(),', '2,')],
    'idle-siblings-promoted': [('render_pairs > 1 && dependencies.sibling_in_flight;', 'render_pairs > 1;')],
    'no-count': [('ordered_partial && render_pairs > 1 && dependencies.sibling_in_flight;', 'false;')],
    'compute-dropped': [('queue is busy.\n        if ordered_indirect {', 'queue is busy.\n        if false {')],
    'hazard-dropped': [(HAZARD_PROMOTION, 'if false {')],
    'render-dropped': [(RENDER_PROMOTION, 'if false {')],
    'render-several-only': [(RENDER_PROMOTION, 'if ordered_indirect {')],
    'own-pair-promoted': [(RENDER_PROMOTION, 'if ordered_partial {')],
    'own-pair-untyped-dropped': [(RENDER_PROMOTION, 'if ordered_partial && dependency.qid() != own_fragment_qid {')],
    'own-pair-hazard-promoted': [(HAZARD_PROMOTION, 'if ordered_indirect {')],
    'undrained-promoted': [('            self.variant.fragment_busy,', '            true,')],
}

def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n', 1)[0])
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = ap.parse_args()
    code = fixture()
    for old, new in MUTATIONS.get(args.mutation, []):
        assert code.count(old) == 1, (args.mutation, code.count(old), old)
        code = code.replace(old, new)
    with tempfile.TemporaryDirectory(prefix='g17-render-partial-') as tmp:
        path = Path(tmp) / 'partial.rs'
        binary = path.with_suffix('')
        path.write_text(code)
        subprocess.run([os.environ.get('RUSTC', 'rustc'), '--edition=2021', str(path), '-o', str(binary)], check=True)
        # A killed mutant exits with the failed assertion in its output.
        result = subprocess.run([str(binary)])
        if result.returncode:
            raise SystemExit(result.returncode)


if __name__ == '__main__':
    main()
