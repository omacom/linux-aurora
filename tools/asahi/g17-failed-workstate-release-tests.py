#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test: failed unpublished/retired commands release WorkStateLease while retained in Queue::frontiers.

Production `ChunkWork`, `Submission` (`member_done`/`owner_done`), and `Member`
(`complete`/`release_owner`/`Drop`) are extracted from `drivers/gpu/drm/asahi/g17/fence.rs`,
and `Completion` wiring (`fail_unpublished`, `complete_with_compute`,
`release_after_retirement`, `fail_while_owned`) is verified in `completion.rs`.

When a command fails unpublished (e.g. compute channel EBUSY) or retires with an
error while `Queue::frontiers` still retains `Fences.owner: Arc<Completion>`,
`Completion` calls `member.release_owner()` so `WorkStateLease` is dropped as
soon as all members have finished and released hardware ownership — preventing
`WorkStates` exhaustion (`work_used=62/63`) and permanent `prepare_job()` deadlock.
Meanwhile, `fail_while_owned` must NOT call `release_owner()` until
`release_after_retirement()` runs, and an ordered `Publication` finishing after
`release_owner()` must not drop state prematurely while `remaining > 0`.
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
    assert source.count(signature) == 1, signature
    start = source.index(signature)
    opening = source.index('{', start)
    depth = 1
    end = opening + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def check_completion_wiring(completion_src, mutation=None):
    fail_unpub = extract_block(completion_src, 'pub(crate) fn fail_unpublished(')
    complete = extract_block(completion_src, 'fn complete_with_compute(')
    release_ret = extract_block(completion_src, 'pub(crate) fn release_after_retirement(')
    fail_owned = extract_block(completion_src, 'pub(crate) fn fail_while_owned(')
    if mutation == 'skip-fail-unpublished-release':
        fail_unpub = fail_unpub.replace('self.output.output().member.release_owner();\n', '')
    checks = [
        ('self.output.output().member.release_owner();' in fail_unpub,
         'fail_unpublished must release member hardware ownership'),
        ('self.output.output().member.release_owner();' in complete,
         'complete_with_compute must release member hardware ownership'),
        ('self.output.output().member.release_owner();' in release_ret,
         'release_after_retirement must release member hardware ownership'),
        ('release_owner' not in fail_owned,
         'fail_while_owned must keep hardware ownership until release_after_retirement'),
    ]
    for ok, msg in checks:
        if not ok:
            print(f'Assertion failed: {msg}', file=sys.stderr)
            sys.exit(1)


def build_fixture(fence_src, mutation=None):
    sub_impl = extract_block(fence_src, 'impl Submission')
    chunk_impl = extract_block(fence_src, 'impl ChunkWork')
    member_impl = extract_block(fence_src, 'impl Member')
    member_drop = extract_block(fence_src, 'impl Drop for Member')

    sub_owner_done = extract_block(sub_impl, 'fn owner_done(')
    sub_member_done = extract_block(sub_impl, 'fn member_done(')
    chunk_methods = '\n'.join(
        extract_block(chunk_impl, sig)
        for sig in (
            'fn attach(',
            'fn work_state(',
            'fn release(',
            'fn member_done(',
            'fn owner_done(',
            'pub(crate) fn finish_enqueue(',
        )
    )
    chunk_drop = extract_block(fence_src, 'impl Drop for ChunkWork {')
    member_complete = extract_block(member_impl, 'pub(crate) fn complete(')
    member_release = extract_block(member_impl, 'pub(crate) fn release_owner(')

    if mutation == 'skip-release-owner':
        member_release = 'pub(crate) fn release_owner(&self) {}'
    elif mutation == 'release-before-remaining-zero':
        sub_owner_done = sub_owner_done.replace(
            '&& self.remaining.load(Ordering::SeqCst) == 0', ''
        )
        chunk_methods = chunk_methods.replace(
            '&& self.remaining.load(Ordering::SeqCst) == 0', ''
        )
    elif mutation == 'skip-error-zero-owner-check':
        sub_member_done = sub_member_done.replace(
            'if error == 0 || self.owners.load(Ordering::SeqCst) == 0 {',
            'if error == 0 {',
        )
        chunk_methods = chunk_methods.replace(
            '&& (!self.error.load(Ordering::Acquire) || self.owners.load(Ordering::SeqCst) == 0)',
            '&& !self.error.load(Ordering::Acquire)',
        )
    elif mutation is not None:
        raise ValueError(f'unknown mutation {mutation!r}')

    chunk_methods = chunk_methods.replace('pub(crate) ', '')
    chunk_methods = chunk_methods.replace('Arc::clone(self)', 'self.clone()')
    chunk_drop = chunk_drop.replace('pub(crate) ', '')
    member_complete = member_complete.replace('pub(crate) ', '')
    member_release = member_release.replace('pub(crate) ', '')
    sub_member_done = sub_member_done.replace('super::trace::output(fence, error);', '')

    return f'''
#![allow(dead_code)]
use std::cell::UnsafeCell;
use std::mem::ManuallyDrop;
use std::sync::{{Arc, Mutex}};
use std::sync::atomic::{{AtomicBool, AtomicI32, AtomicU32, AtomicU8, Ordering}};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Error(i32);
impl Error {{
    fn to_errno(self) -> i32 {{ self.0 }}
}}
const ECANCELED: Error = Error(-125);
const EBUSY: Error = Error(-16);
const EIO: Error = Error(-5);
const EOVERFLOW: Error = Error(-75);
type Result<T = ()> = std::result::Result<T, Error>;

struct WorkStateLease(Arc<AtomicBool>);
impl Drop for WorkStateLease {{
    fn drop(&mut self) {{
        self.0.store(true, Ordering::Release);
    }}
}}
struct ChunkWorkRef {{
    chunk: Arc<ChunkWork>,
}}
enum WorkStateRef {{
    Chunk(ChunkWorkRef),
}}

struct ExportFence {{
    scoped: bool,
    waited: AtomicBool,
    compute_waited: AtomicBool,
    signalled: AtomicBool,
    error: AtomicI32,
}}
impl ExportFence {{
    fn new() -> Self {{
        Self {{
            scoped: false,
            waited: AtomicBool::new(false),
            compute_waited: AtomicBool::new(false),
            signalled: AtomicBool::new(false),
            error: AtomicI32::new(0),
        }}
    }}
}}

struct UserFence<T>(Arc<T>);
impl<T> Clone for UserFence<T> {{
    fn clone(&self) -> Self {{ Self(self.0.clone()) }}
}}
impl std::ops::Deref for UserFence<ExportFence> {{
    type Target = ExportFence;
    fn deref(&self) -> &Self::Target {{ &self.0 }}
}}

fn finish_exported(fence: &UserFence<ExportFence>, error: i32, _scoped: bool) {{
    fence.error.store(error, Ordering::Release);
    fence.signalled.store(true, Ordering::Release);
}}
fn unwaited(_: &AtomicBool) {{}}
fn compute_unwaited(_: &AtomicBool) {{}}

struct Submission {{
    work: Mutex<Option<Arc<WorkStateLease>>>,
    remaining: AtomicU8,
    owners: AtomicU8,
    error: AtomicI32,
    released: AtomicBool,
}}
impl Submission {{
    fn new(work: Arc<WorkStateLease>) -> Arc<Self> {{
        Arc::new(Self {{
            work: Mutex::new(Some(work)),
            remaining: AtomicU8::new(1),
            owners: AtomicU8::new(1),
            error: AtomicI32::new(0),
            released: AtomicBool::new(false),
        }})
    }}
    fn note_error(&self, error: Error) -> bool {{
        self.error.compare_exchange(0, error.to_errno(), Ordering::AcqRel, Ordering::Acquire).is_ok()
    }}
    fn release_state(&self) {{
        self.released.store(true, Ordering::Release);
        let old = self.work.lock().unwrap().take();
        drop(old);
    }}
    {sub_owner_done}
    {sub_member_done}
}}

struct ChunkWork {{
    work: UnsafeCell<ManuallyDrop<WorkStateLease>>,
    lease_state: AtomicU32,
    remaining: AtomicU32,
    owners: AtomicU32,
    error: AtomicBool,
}}
unsafe impl Send for ChunkWork {{}}
unsafe impl Sync for ChunkWork {{}}
impl ChunkWork {{
    const CHUNK_HELD: u32 = 1u32 << 31;
    const EXT_MASK: u32 = Self::CHUNK_HELD - 1;

    fn new(work: WorkStateLease) -> Arc<Self> {{
        Arc::new(Self {{
            work: UnsafeCell::new(ManuallyDrop::new(work)),
            lease_state: AtomicU32::new(Self::CHUNK_HELD),
            remaining: AtomicU32::new(1),
            owners: AtomicU32::new(1),
            error: AtomicBool::new(false),
        }})
    }}
    {chunk_methods}
}}
{chunk_drop}

#[derive(Clone)]
struct Aggregate(UserFence<ExportFence>, Arc<Submission>);
impl Aggregate {{
    fn new(work: Arc<WorkStateLease>) -> Self {{
        Self(UserFence(Arc::new(ExportFence::new())), Submission::new(work))
    }}
    fn source(&self) -> &Arc<Submission> {{ &self.1 }}
    fn member(&self, work: Option<Arc<ChunkWork>>) -> Member {{
        if let Some(chunk) = &work {{
            chunk.attach();
        }}
        self.source().remaining.fetch_add(1, Ordering::Relaxed);
        self.source().owners.fetch_add(1, Ordering::Relaxed);
        Member {{
            aggregate: self.clone(),
            work,
            complete: AtomicBool::new(false),
            owner_released: AtomicBool::new(false),
        }}
    }}
    fn finish_enqueue(&self, result: Result) {{
        self.source().member_done(&self.0, result);
        self.source().owner_done();
    }}
}}

struct Member {{
    aggregate: Aggregate,
    work: Option<Arc<ChunkWork>>,
    complete: AtomicBool,
    owner_released: AtomicBool,
}}
impl Member {{
    {member_complete}
    {member_release}
}}
{member_drop}

fn main() {{
    // 1. Single-command fail_unpublished(EBUSY) held in Queue::frontiers (Member NOT dropped):
    //    WorkStateLease must drop immediately when release_owner() runs.
    let mut frontier_retained = Vec::new();
    for _ in 0..100 {{
        let dropped = Arc::new(AtomicBool::new(false));
        let agg = Aggregate::new(Arc::new(WorkStateLease(dropped.clone())));
        let member = agg.member(None);
        agg.finish_enqueue(Ok(()));
        // Simulate Completion::fail_unpublished(EBUSY):
        member.complete(Err(EBUSY));
        member.release_owner();
        assert!(dropped.load(Ordering::Acquire),
            "fail_unpublished(EBUSY) leaked WorkStateLease while retained in Queue::frontiers");
        frontier_retained.push(member);
    }}
    drop(frontier_retained);

    // 2. fail_while_owned(EIO) must keep WorkStateLease pinned until release_after_retirement(),
    //    and then release it even while Queue::frontiers still retains Member.
    {{
        let dropped = Arc::new(AtomicBool::new(false));
        let agg = Aggregate::new(Arc::new(WorkStateLease(dropped.clone())));
        let member = agg.member(None);
        agg.finish_enqueue(Ok(()));
        // Simulate Completion::fail_while_owned(EIO) (no release_owner yet):
        member.complete(Err(EIO));
        assert!(!dropped.load(Ordering::Acquire),
            "fail_while_owned must keep WorkStateLease pinned until hardware retirement");
        // Simulate Completion::release_after_retirement():
        member.release_owner();
        assert!(dropped.load(Ordering::Acquire),
            "release_after_retirement must drop WorkStateLease even while retained in Queue::frontiers");
        // Double release_owner + drop must be idempotent.
        member.release_owner();
        drop(member);
    }}

    // 3. Deferred ordered Publication: release_owner() runs before Output::publish() calls complete(Err):
    //    must NOT release while remaining > 0, and MUST release as soon as complete(Err) runs.
    {{
        let dropped = Arc::new(AtomicBool::new(false));
        let agg = Aggregate::new(Arc::new(WorkStateLease(dropped.clone())));
        let member = agg.member(None);
        agg.finish_enqueue(Ok(()));
        // Hardware retired/failed first, but Ordered(Publication) is still pending behind predecessor:
        member.release_owner();
        assert!(!dropped.load(Ordering::Acquire),
            "release_owner must not drop Submission state while Ordered(Publication) still pending");
        member.complete(Err(EBUSY));
        assert!(dropped.load(Ordering::Acquire),
            "completing deferred Publication after release_owner must drop WorkStateLease immediately");
        drop(member);
    }}

    // 4. Multi-command ChunkWork: cmd0 fails unpublished, cmd1 still running, both retained in frontiers.
    {{
        let dropped = Arc::new(AtomicBool::new(false));
        let dummy = Arc::new(AtomicBool::new(false));
        let agg = Aggregate::new(Arc::new(WorkStateLease(dummy)));
        let chunk = ChunkWork::new(WorkStateLease(dropped.clone()));
        let m0 = agg.member(Some(chunk.clone()));
        let m1 = agg.member(Some(chunk.clone()));
        chunk.finish_enqueue(Ok(()));
        agg.finish_enqueue(Ok(()));
        // cmd0 fails unpublished:
        m0.complete(Err(EBUSY));
        m0.release_owner();
        assert!(!dropped.load(Ordering::Acquire),
            "ChunkWork must keep WorkStateLease alive while sibling cmd1 is still running");
        // cmd1 fails unpublished (ordered: release_owner then complete):
        m1.release_owner();
        assert!(!dropped.load(Ordering::Acquire),
            "ChunkWork must wait for cmd1 complete() when remaining > 0");
        m1.complete(Err(ECANCELED));
        assert!(dropped.load(Ordering::Acquire),
            "ChunkWork must drop WorkStateLease once all members completed and released ownership");
        drop((m0, m1));
    }}

    println!("PASS g17-failed-workstate-release-tests");
}}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--mutation',
        choices=(
            'skip-release-owner',
            'release-before-remaining-zero',
            'skip-error-zero-owner-check',
            'skip-fail-unpublished-release',
        ),
    )
    args = parser.parse_args()

    fence_src = (ROOT / 'fence.rs').read_text()
    completion_src = (ROOT / 'completion.rs').read_text()
    check_completion_wiring(
        completion_src,
        args.mutation if args.mutation == 'skip-fail-unpublished-release' else None,
    )
    if args.mutation == 'skip-fail-unpublished-release':
        return

    src = build_fixture(fence_src, args.mutation)
    with tempfile.TemporaryDirectory(prefix='g17-failed-workstate-') as tmp:
        rs = Path(tmp) / 'test.rs'
        exe = Path(tmp) / 'test'
        rs.write_text(src)
        subprocess.run(
            [os.environ.get('RUSTC', 'rustc'), '--edition=2021', str(rs), '-o', str(exe)],
            check=True,
        )
        rc = subprocess.run([str(exe)]).returncode
        if rc != 0:
            sys.exit(rc)


if __name__ == '__main__':
    main()
