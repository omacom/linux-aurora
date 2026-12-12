#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test: merging a submission's repeated timeline outputs changes no syncobj (linux#3200).

Compiles the real `SyncItem::coalesce_outputs()` and `coalesce_timeline_outputs()` from
`drivers/gpu/drm/asahi/file.rs`, with their KUnit cases, against a host model of a syncobj's
payload: an add_point() never lowers the chain's point (dma_fence_chain_init()), and a
replace_fence() drops the chain. Every sequence of up to five outputs on two syncobjs, with
and without a cumulative anchor, leaves both syncobjs with the payload that installing each
output in order leaves.

`--mutation merge-across-binary` merges timeline outputs across a binary output of the same
syncobj, as before the fix; the run must then fail.
"""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile

FILE = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi/file.rs'

HOST = r'''
use std::ops::{Deref, DerefMut};
type Result<T = (), E = ()> = core::result::Result<T, E>;
#[derive(Clone, Copy)] struct Flags;
const GFP_KERNEL: Flags = Flags;
const GFP_KERNEL_ACCOUNT: Flags = Flags;
const MAX_SYNCS_PER_SUBMISSION: usize = 4096;
struct KVec<T>(Vec<T>);
type KVVec<T> = KVec<T>;
impl<T> KVec<T> {
    fn new() -> Self { Self(Vec::new()) }
    fn with_capacity(n: usize, _: Flags) -> Result<Self> { Ok(Self(Vec::with_capacity(n))) }
    fn push(&mut self, v: T, _: Flags) -> Result { self.0.push(v); Ok(()) }
    fn retain(&mut self, f: impl FnMut(&mut T) -> bool) { self.0.retain_mut(f) }
}
impl<T> Deref for KVec<T> { type Target = [T]; fn deref(&self) -> &[T] { &self.0 } }
impl<T> DerefMut for KVec<T> { fn deref_mut(&mut self) -> &mut [T] { &mut self.0 } }
#[derive(Clone, Copy)] struct SyncObj(usize);
impl SyncObj { fn as_raw(&self) -> *const u8 { self.0 as *const u8 } }
#[derive(Clone, Copy)] struct SyncItem { syncobj: SyncObj, timeline_value: u64, timeline: bool }

/// What each syncobj holds: nothing, a plain fence, or a chain ending at a point.
#[derive(Clone, Copy, Debug, PartialEq)] enum Payload { Empty, Binary, Chain(u64) }
fn install(outputs: &[SyncItem]) -> [Payload; 2] {
    let mut objects = [Payload::Empty; 2];
    for sync in outputs {
        let payload = &mut objects[sync.syncobj.0 - 1];
        *payload = match *payload {
            Payload::Chain(point) if sync.timeline => Payload::Chain(point.max(sync.timeline_value)),
            _ if sync.timeline => Payload::Chain(sync.timeline_value),
            _ => Payload::Binary,
        };
    }
    objects
}

#[test]
fn every_short_output_list_leaves_the_same_payloads() {
    // Output `code`: the syncobj and a binary output or one of three points.
    let item = |code: usize| SyncItem {
        syncobj: SyncObj(1 + code / 4),
        timeline_value: (code % 4) as u64,
        timeline: code % 4 != 0,
    };
    for inputs in 0..2 {
        for len in 0..=5u32 {
            for mut list in 0..8usize.pow(len) {
                let mut outputs = KVec::new();
                for _ in 0..len {
                    outputs.push(item(list % 8), GFP_KERNEL).unwrap();
                    list /= 8;
                }
                // An input takes no part, whatever it names; and no output but the anchor may
                // name the anchor's syncobj.
                for anchor in (0..=len as usize).map(|at| (at < len as usize).then_some(at)) {
                    if anchor.is_some_and(|at| (0..len as usize).any(
                        |i| i != at && outputs[i].syncobj.0 == outputs[at].syncobj.0)
                        || !outputs[at].timeline) { continue; }
                    let mut syncs = KVec::new();
                    for _ in 0..inputs { syncs.push(item(7), GFP_KERNEL).unwrap(); }
                    for &sync in outputs.iter() { syncs.push(sync, GFP_KERNEL).unwrap(); }
                    let moved = SyncItem::coalesce_outputs(
                        &mut syncs, inputs, anchor.map(|at| at + inputs)).unwrap();
                    assert_eq!(install(&syncs[inputs..]), install(&outputs));
                    assert_eq!(moved.map(|at| syncs[at].syncobj.0),
                        anchor.map(|at| outputs[at].syncobj.0));
                }
            }
        }
    }
}
'''


def item(source, signature):
    """The item beginning at `signature`, through its matching closing brace."""
    assert source.count(signature) == 1, f'{signature!r}: {source.count(signature)} matches'
    start = source.index(signature)
    opening = source.index('{', start)
    depth, end = 1, opening + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=['merge-across-binary'])
    args = parser.parse_args()
    text = FILE.read_text()
    code = ('impl SyncItem {\n' + item(text, 'fn coalesce_outputs(') + '\n}\n'
            + item(text, 'fn coalesce_timeline_outputs(')
            + '\n#[cfg(test)]\n' + item(text, 'mod output_tests {'))
    if args.mutation:
        boundary = ' && a.2.is_some() && b.2.is_some()'
        assert code.count(boundary) == 1
        code = code.replace(boundary, '')
    with tempfile.TemporaryDirectory(prefix='g17-submit-outputs-') as tmp:
        source = Path(tmp) / 'outputs.rs'
        source.write_text(HOST + code)
        binary = Path(tmp) / 'outputs'
        subprocess.run([os.environ.get('RUSTC', 'rustc'), '--edition=2021', '--test', '-O', '-Awarnings',
                        str(source), '-o', str(binary)], check=True)
        run = subprocess.run([str(binary)], capture_output=True, text=True, timeout=120)
    print(run.stdout + run.stderr)
    sys.exit(run.returncode)


if __name__ == '__main__':
    main()
