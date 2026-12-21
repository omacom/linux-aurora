#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Exercise ChunkWork's enqueue guard and embedded WorkStateLease ownership.

The production ChunkWork, ChunkWorkRef, and WorkStateRef types and methods are
extracted from drivers/gpu/drm/asahi/g17/fence.rs and compiled against minimal
host std stubs. Verifies:
1. When command k of a chunk retires or drops before command k+1 attaches,
   ChunkWork keeps its embedded WorkStateLease alive until finish_enqueue()
   releases the initial enqueue guard.
2. External WorkStateRef borrows (e.g. stamps_owed Group / ParkedRing) keep the
   embedded WorkStateLease alive past member_done()/owner_done() and release it
   immediately when the last WorkStateRef drops.
3. Dropping ChunkWork without calling finish_enqueue() still drops its embedded
   WorkStateLease cleanly.
4. Queue::submit() passes WorkStateLease by value directly to ChunkWork::new()
   without allocating a separate Arc<WorkStateLease>.
"""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(os.environ.get(
    'G17_ROOT',
    Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi/g17',
))


def extract_block(source, signature):
    start = source.index(signature)
    opening = source.index('{', start)
    depth = 1
    end = opening + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def check_wiring(fence_src, queue_src):
    drop_impl = extract_block(fence_src, 'impl Drop for Outputs')
    assert 'for chunk in &self.chunks' in drop_impl, 'Outputs::drop missing chunk finish loop'
    assert 'chunk.finish_enqueue(self.result);' in drop_impl, 'Outputs::drop missing chunk.finish_enqueue'
    submit_fn = extract_block(queue_src, 'fn submit(')
    assert 'chunks.push(chunk.clone(), GFP_KERNEL)?;' in submit_fn, 'submit() must record each ChunkWork'
    assert 'outputs.publish_with_status(' in submit_fn and 'chunks,' in submit_fn, (
        'submit() must hand chunk guards to Outputs'
    )
    assert 'let lease = WorkStateLease::deferred(self.context.clone())?;' in submit_fn, (
        'submit() must pass WorkStateLease by value to ChunkWork::new()'
    )
    assert 'Arc::new(lease, GFP_KERNEL)' not in submit_fn, (
        'submit() must not allocate a separate Arc<WorkStateLease> for chunks'
    )


def build_fixture(fence_src, mutation=None):
    chunk_struct = extract_block(fence_src, 'pub(crate) struct ChunkWork {')
    chunk_ref_struct = extract_block(fence_src, 'pub(crate) struct ChunkWorkRef {')
    chunk_ref_clone = extract_block(fence_src, 'impl Clone for ChunkWorkRef {')
    chunk_ref_deref = extract_block(fence_src, 'impl Deref for ChunkWorkRef {')
    chunk_ref_drop = extract_block(fence_src, 'impl Drop for ChunkWorkRef {')
    work_ref_enum = '#[derive(Clone)]\n' + extract_block(fence_src, 'pub(crate) enum WorkStateRef {')
    work_ref_deref = extract_block(fence_src, 'impl Deref for WorkStateRef {')
    chunk_impl = extract_block(fence_src, 'impl ChunkWork {')
    chunk_drop = extract_block(fence_src, 'impl Drop for ChunkWork {')

    new_fn = extract_block(chunk_impl, 'pub(crate) fn new(')
    assert 'remaining: AtomicU32::new(1)' in new_fn, 'ChunkWork::new must start remaining at 1'
    assert 'owners: AtomicU32::new(1)' in new_fn, 'ChunkWork::new must start owners at 1'

    call_finish = True
    if mutation == 'no-guard':
        chunk_impl = chunk_impl.replace('remaining: AtomicU32::new(1)', 'remaining: AtomicU32::new(0)', 1)
        chunk_impl = chunk_impl.replace('owners: AtomicU32::new(1)', 'owners: AtomicU32::new(0)', 1)
    elif mutation == 'no-finish-enqueue':
        call_finish = False
    elif mutation == 'drop-while-borrowed':
        old = 'if prev == Self::CHUNK_HELD {'
        assert old in chunk_impl
        chunk_impl = chunk_impl.replace(old, 'if (prev & Self::CHUNK_HELD) != 0 {', 1)
    elif mutation == 'leak-last-borrow':
        old = 'if prev == 1 {'
        assert old in chunk_ref_drop
        chunk_ref_drop = chunk_ref_drop.replace(old, 'if false {', 1)
    elif mutation is not None:
        raise ValueError(f'unknown mutation {mutation!r}')

    parts = '\n\n'.join((
        chunk_struct,
        'unsafe impl Send for ChunkWork {}',
        'unsafe impl Sync for ChunkWork {}',
        chunk_ref_struct,
        chunk_ref_clone,
        chunk_ref_deref,
        chunk_ref_drop,
        work_ref_enum,
        work_ref_deref,
        chunk_impl,
        chunk_drop,
    ))
    parts = parts.replace('pub(crate) ', '')
    parts = parts.replace('Arc::new(\n', 'arc_new(\n')
    return f'''
#![allow(dead_code)]
use core::cell::UnsafeCell;
use core::mem::ManuallyDrop;
use core::ops::Deref;
use std::sync::Arc;
use std::sync::atomic::{{AtomicBool, AtomicU32, Ordering}};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Error(i32);
const ECANCELED: Error = Error(-125);
const ENOMEM: Error = Error(-12);
const EOVERFLOW: Error = Error(-75);
type Result<T = ()> = std::result::Result<T, Error>;
const GFP_KERNEL: u32 = 0;

fn arc_new<T>(v: T, _flags: u32) -> Result<Arc<T>> {{
    Ok(Arc::new(v))
}}

struct WorkStateLease {{
    id: u32,
    dropped: Arc<AtomicU32>,
}}
impl WorkStateLease {{
    fn new(id: u32, dropped: Arc<AtomicU32>) -> Self {{
        Self {{ id, dropped }}
    }}
}}
impl Drop for WorkStateLease {{
    fn drop(&mut self) {{
        self.dropped.fetch_add(1, Ordering::AcqRel);
    }}
}}

{parts}

fn finish(chunk: &ChunkWork, result: Result) {{
    if {str(call_finish).lower()} {{
        chunk.finish_enqueue(result);
    }}
}}

fn main() {{
    // 1. Command 0 retires cleanly before command 1 attaches.
    let dropped = Arc::new(AtomicU32::new(0));
    let chunk = ChunkWork::new(WorkStateLease::new(1, dropped.clone())).unwrap();
    chunk.attach();
    assert_eq!(chunk.work_state().unwrap().id, 1);
    chunk.member_done(Ok(()));
    chunk.owner_done();
    assert_eq!(dropped.load(Ordering::Acquire), 0, "lease dropped before command 1 attached (retire)");
    chunk.attach();
    assert_eq!(chunk.work_state().unwrap().id, 1, "command 1 got ECANCELED after command 0 retired");
    finish(&chunk, Ok(()));
    assert_eq!(dropped.load(Ordering::Acquire), 0, "lease dropped while command 1 still in flight");
    chunk.member_done(Ok(()));
    assert_eq!(dropped.load(Ordering::Acquire), 1, "lease must release immediately when command 1 retires");
    assert_eq!(chunk.work_state().err(), Some(ECANCELED));
    chunk.owner_done();
    assert_eq!(dropped.load(Ordering::Acquire), 1, "owner_done must not double-drop lease");
    assert_eq!(chunk.remaining.load(Ordering::Acquire), 0);
    assert_eq!(chunk.owners.load(Ordering::Acquire), 0);
    drop(chunk);
    assert_eq!(dropped.load(Ordering::Acquire), 1, "ChunkWork::drop must not double-drop lease");

    // 2. Command 0 is dropped (canceled) before command 1 attaches.
    let dropped = Arc::new(AtomicU32::new(0));
    let chunk = ChunkWork::new(WorkStateLease::new(2, dropped.clone())).unwrap();
    chunk.attach();
    chunk.member_done(Err(ECANCELED));
    chunk.owner_done();
    assert_eq!(dropped.load(Ordering::Acquire), 0, "lease dropped before command 1 attached (drop)");
    chunk.attach();
    assert!(chunk.work_state().is_ok(), "command 1 got ECANCELED after command 0 dropped");
    finish(&chunk, Err(ENOMEM));
    assert_eq!(dropped.load(Ordering::Acquire), 0, "errored chunk must keep lease until owner drops");
    chunk.member_done(Err(ECANCELED));
    assert_eq!(dropped.load(Ordering::Acquire), 0, "errored chunk must keep lease until owner_done");
    chunk.owner_done();
    assert_eq!(dropped.load(Ordering::Acquire), 1, "errored chunk must release lease once last owner drops");

    // 3. All members retired before finish_enqueue(Ok): finish_enqueue releases immediately.
    let dropped = Arc::new(AtomicU32::new(0));
    let chunk = ChunkWork::new(WorkStateLease::new(3, dropped.clone())).unwrap();
    chunk.attach();
    chunk.member_done(Ok(()));
    chunk.owner_done();
    finish(&chunk, Ok(()));
    assert_eq!(dropped.load(Ordering::Acquire), 1, "finish_enqueue(Ok) must release already-retired chunk");

    // 4. Unused chunk on enqueue error: finish_enqueue(Err) releases immediately.
    let dropped = Arc::new(AtomicU32::new(0));
    let chunk = ChunkWork::new(WorkStateLease::new(4, dropped.clone())).unwrap();
    finish(&chunk, Err(ENOMEM));
    assert_eq!(dropped.load(Ordering::Acquire), 1, "finish_enqueue(Err) must release unused chunk");

    // 5. External WorkStateRef borrow (stamps_owed / ParkedRing) outlives chunk release
    //    and drops embedded WorkStateLease immediately when the last borrow drops.
    let dropped = Arc::new(AtomicU32::new(0));
    let chunk = ChunkWork::new(WorkStateLease::new(5, dropped.clone())).unwrap();
    chunk.attach();
    let held = chunk.work_state().unwrap();
    assert_eq!(held.id, 5);
    finish(&chunk, Ok(()));
    chunk.member_done(Ok(()));
    chunk.owner_done();
    assert_eq!(dropped.load(Ordering::Acquire), 0, "lease dropped while external WorkStateRef still held");
    assert_eq!(chunk.work_state().err(), Some(ECANCELED), "new work_state() must fail after chunk release");
    let held2 = held.clone();
    assert_eq!(held2.id, 5);
    drop(held);
    assert_eq!(dropped.load(Ordering::Acquire), 0, "lease dropped while cloned WorkStateRef still held");
    drop(held2);
    assert_eq!(dropped.load(Ordering::Acquire), 1, "lease must drop immediately when last WorkStateRef drops");
    drop(chunk);
    assert_eq!(dropped.load(Ordering::Acquire), 1, "ChunkWork::drop must not double-drop after borrow drop");

    // 6. Dropping ChunkWork directly without finish_enqueue still drops embedded lease once.
    let dropped = Arc::new(AtomicU32::new(0));
    let chunk = ChunkWork::new(WorkStateLease::new(6, dropped.clone())).unwrap();
    drop(chunk);
    assert_eq!(dropped.load(Ordering::Acquire), 1, "ChunkWork::drop must drop un-released embedded lease");
}}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--mutation',
        choices=('no-guard', 'no-finish-enqueue', 'drop-while-borrowed', 'leak-last-borrow'),
    )
    args = parser.parse_args()

    fence_src = (ROOT / 'fence.rs').read_text()
    queue_src = (ROOT / 'queue/mod.rs').read_text()
    check_wiring(fence_src, queue_src)

    src = build_fixture(fence_src, args.mutation)
    with tempfile.TemporaryDirectory() as tmp:
        rs = Path(tmp) / 'test.rs'
        exe = Path(tmp) / 'test'
        rs.write_text(src)
        subprocess.run(['rustc', '--edition=2021', str(rs), '-o', str(exe)], check=True)
        rc = subprocess.run([str(exe)]).returncode
        if rc != 0:
            sys.exit(rc)
    print('PASS g17-chunk-work-guard-tests')


if __name__ == '__main__':
    main()
