#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host tests for G17 submit IOCTL lock and allocation slimming.

Compiles production `QueueSlot`/`StagedCmdbuf` (`file.rs`), `InlineVec` /
`InlineVecIntoIter` (`g17/fence.rs`), and `alloc_rt_scheduled_fence`
(`g17/job.rs`) against host std stubs, plus structural wiring checks across
`file.rs`, `g17/job.rs`, `g17/fence.rs`, and `g17/queue/mod.rs`:
1. `File::submit()` stages `cmdbuf` through `QueueSlot`'s dedicated spinlock
   without touching `queue.lock()` twice; `size == 0` takes zero locks;
   oversized/replaced buffers drop off-lock.
2. `RtScheduler` allocates `scheduled` fences on one single FIFO context with
   strictly increasing seqnos (zero per-command `dma_fence_context_alloc`),
   distinct from `rt.signaled`'s independent context, and signals FIFO on
   normal drain and teardown.
3. `InlineFences<4>` and `ReapedJobs` avoid heap allocation for small inline
   counts, spill cleanly to `GFP_KERNEL_ACCOUNT` `KVVec` past capacity, preserve
   exact order, handle spill OOM without losing existing elements, and drop
   every element exactly once on `clear()`, `Drop`, and early-stopped `IntoIter`.

  --mutation NAME   inject a regression and assert the test catches it
"""
import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ASAHI = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi'
G17 = ASAHI / 'g17'

MUTATIONS = {
    'file-double-mutex-lock': (
        'file',
        '        let mut cmdbuf = if guarded {\n'
        '            Some(StagedCmdbuf::copy_from_user(\n'
        '                &queue,\n'
        '                data.cmdbuf,\n'
        '                cmdbuf_size,\n'
        '            )?)\n',
        '        let mut cmdbuf = if guarded {\n'
        '            let _ = queue.lock();\n'
        '            Some(StagedCmdbuf::copy_from_user(\n'
        '                &queue,\n'
        '                data.cmdbuf,\n'
        '                cmdbuf_size,\n'
        '            )?)\n',
    ),
    'file-zero-size-locks': (
        'file',
        '            buf: if size == 0 {\n'
        '                KVVec::new()\n'
        '            } else {\n'
        '                queue.take_cmdbuf()\n'
        '            },\n',
        '            buf: queue.take_cmdbuf(),\n',
    ),
    'rt-scheduled-uses-independent': (
        'job',
        'fn alloc_rt_scheduled_fence(\n'
        '    fences: &FenceContexts,\n'
        ') -> Result<UserFence<super::fence::CompletionFence>> {\n'
        '    Ok(fences.new_fence(0, super::fence::CompletionFence)?.into())\n'
        '}\n',
        'fn alloc_rt_scheduled_fence(\n'
        '    fences: &FenceContexts,\n'
        ') -> Result<UserFence<super::fence::CompletionFence>> {\n'
        '    super::fence::independent(fences)\n'
        '}\n',
    ),
    'inline-always-spills': (
        'fence',
        '    pub(crate) fn with_capacity(cap: usize, flags: Flags) -> Result<Self> {\n'
        '        if cap <= N {\n',
        '    pub(crate) fn with_capacity(cap: usize, flags: Flags) -> Result<Self> {\n'
        '        if false {\n',
    ),
    'inline-skip-clear-drop': (
        'fence',
        '                if count != 0 {\n'
        '                    // SAFETY: `0..count` were initialized and `len` is now `0`.\n'
        '                    unsafe {\n'
        '                        core::ptr::drop_in_place(core::ptr::slice_from_raw_parts_mut(\n'
        '                            buf.as_mut_ptr().cast::<T>(),\n'
        '                            count,\n'
        '                        ));\n'
        '                    }\n'
        '                }\n',
        '                let _ = (buf, count);\n',
    ),
    'inline-iter-leaks-tail': (
        'fence',
        '            if start < end {\n'
        '                // SAFETY: Indices `start..end` are initialized and unyielded.\n'
        '                unsafe {\n'
        '                    core::ptr::drop_in_place(core::ptr::slice_from_raw_parts_mut(\n'
        '                        buf.as_mut_ptr().add(start).cast::<T>(),\n'
        '                        end - start,\n'
        '                    ));\n'
        '                }\n'
        '            }\n',
        '            let _ = (buf, start, end);\n',
    ),
    'queue-uses-kvvec-deps': (
        'queue_mod',
        '        let mut dependencies = InlineFences::with_capacity(\n',
        '        let mut dependencies = KVVec::with_capacity(\n',
    ),
    'reap-drops-on-oom': (
        'job',
        '                            Err(done) => {\n'
        '                                *slot = Some(done);\n'
        '                                break;\n'
        '                            }\n',
        '                            Err(_done) => {\n'
        '                                break;\n'
        '                            }\n',
    ),
}


def replace_once(text: str, old: str, new: str) -> str:
    assert text.count(old) == 1, f'{old!r}: {text.count(old)} matches, expected 1'
    return text.replace(old, new, 1)


def item(source: str, signature: str) -> str:
    assert source.count(signature) == 1, f'{signature!r}: {source.count(signature)} matches'
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def build_harness(src: dict) -> str:
    file_src = src['file']
    fence_src = src['fence']
    job_src = src['job']
    queue_src = src['queue_mod']

    # Structural checks on file.rs.
    submit_ioctl = item(file_src, '    pub(crate) fn submit(\n        device: &AsahiDrmDevice,')
    before_loop, _, after_loop = submit_ioctl.partition('let mut guard = loop {')
    assert after_loop, 'file.rs:submit missing admission loop'
    before_loop_code = '\n'.join(line.split('//')[0] for line in before_loop.splitlines())
    single_lock_submit_ok = (
        'queue.lock()' not in before_loop_code
        and 'StagedCmdbuf::copy_from_user(' in before_loop_code
        and 'drop(guard);\n        drop(cmdbuf);' in after_loop
    )

    # Structural checks on job.rs and queue/mod.rs.
    rt_new = item(job_src, '    fn new(backend: Arc<B>, engine: Engine, credits: u32) -> Result<Self>')
    sched_enq = item(job_src, '    pub(crate) fn enqueue(')
    rt_drop = item(job_src, 'impl<B: Backend> Drop for RtScheduler<B>')
    reap_fn = item(job_src, '    fn reap_completed(&mut self,')
    packet_struct = item(job_src, 'pub(crate) struct Packet {')
    rt_entry_struct = item(job_src, 'struct RtEntry {')
    queue_enq = item(queue_src, '    fn enqueue(')

    rt_timeline_wiring_ok = (
        'let signaled_uf = super::fence::independent(&fences)?;' in rt_new
        and 'match rt.next_scheduled_fence()' in sched_enq
        and 'super::fence::independent(&rt.fences)' not in sched_enq
        and 'for entry in pending.into_iter().flatten()' in rt_drop
    )
    inline_wiring_ok = (
        'inputs: InlineFences,' in packet_struct
        and 'dependencies: InlineFences,' in rt_entry_struct
        and 'const REAP_INLINE: usize = 4;' in job_src
        and 'type ReapedJobs<B> = InlineVec<ActiveJob<B>, REAP_INLINE>;' in job_src
        and 'reaped.push_or_return(done, GFP_NOWAIT)' in reap_fn
        and '*slot = Some(done);' in reap_fn
        and 'assert_send_sync::<WorkStateLease>();' in fence_src
        and 'if buf.capacity() > slot.capacity()' in file_src
        and 'let mut dependencies = InlineFences::with_capacity(' in queue_enq
        and 'let mut checked_inputs = InlineFences::with_capacity(' in queue_enq
        and 'GFP_KERNEL_ACCOUNT' in queue_enq
    )

    # Extract production InlineVec + InlineVecIntoIter from g17/fence.rs.
    inline_parts = '\n\n'.join((
        item(fence_src, 'pub(crate) enum InlineVec<T, const N: usize> {'),
        item(fence_src, 'impl<T, const N: usize> InlineVec<T, N> {'),
        item(fence_src, 'impl<T, const N: usize> Default for InlineVec<T, N> {'),
        item(fence_src, 'impl<T, const N: usize> Deref for InlineVec<T, N> {'),
        item(fence_src, 'impl<T, const N: usize> DerefMut for InlineVec<T, N> {'),
        item(fence_src, 'impl<T, const N: usize> Drop for InlineVec<T, N> {'),
        item(fence_src, 'pub(crate) enum InlineVecIntoIter<T, const N: usize> {'),
        item(fence_src, 'impl<T, const N: usize> Iterator for InlineVecIntoIter<T, N> {'),
        item(fence_src, 'impl<T, const N: usize> Drop for InlineVecIntoIter<T, N> {'),
        item(fence_src, 'impl<T, const N: usize> IntoIterator for InlineVec<T, N> {'),
    ))
    inline_parts = (
        inline_parts.replace('pub(crate) ', '')
        .replace('#[cfg(CONFIG_KUNIT = "y")]\n', '')
    )

    # Extract production QueueSlot cmdbuf methods & StagedCmdbuf from file.rs.
    take_cmdbuf = item(file_src, '    fn take_cmdbuf(&self) -> KVVec<u8> {')
    return_cmdbuf = item(file_src, '    fn return_cmdbuf(&self, mut buf: KVVec<u8>) {')
    staged_struct = item(file_src, "struct StagedCmdbuf<'a> {")
    staged_impl = item(file_src, "impl<'a> StagedCmdbuf<'a> {")
    staged_drop = item(file_src, "impl Drop for StagedCmdbuf<'_> {")

    # Extract production alloc_rt_scheduled_fence from g17/job.rs.
    alloc_rt_fn = item(job_src, 'fn alloc_rt_scheduled_fence(')
    alloc_rt_fn = (
        alloc_rt_fn.replace('super::fence::CompletionFence', 'CompletionFence')
        .replace('super::fence::independent', 'independent')
    )

    return f'''
#![allow(dead_code, unused_imports, unused_variables)]
use core::mem::MaybeUninit;
use core::ops::{{Deref, DerefMut}};
use std::cell::Cell;
use std::sync::atomic::{{AtomicU64, AtomicUsize, Ordering}};
use std::sync::{{Arc, Mutex, MutexGuard}};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Error(i32);
const ENOMEM: Error = Error(-12);
const EFAULT: Error = Error(-14);
type Result<T = ()> = std::result::Result<T, Error>;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Flags(u32);
const GFP_KERNEL: Flags = Flags(1);
const GFP_KERNEL_ACCOUNT: Flags = Flags(2);

thread_local! {{
    static KV_ALLOCS: Cell<usize> = const {{ Cell::new(0) }};
    static KV_LAST_FLAGS: Cell<u32> = const {{ Cell::new(0) }};
    static KV_FAIL_NEXT: Cell<bool> = const {{ Cell::new(false) }};
}}

struct KVVec<T> {{
    inner: Vec<T>,
}}

impl<T> KVVec<T> {{
    fn new() -> Self {{
        Self {{ inner: Vec::new() }}
    }}
    fn with_capacity(cap: usize, flags: Flags) -> Result<Self> {{
        if KV_FAIL_NEXT.with(|f| f.replace(false)) {{
            return Err(ENOMEM);
        }}
        if cap > 0 {{
            KV_ALLOCS.with(|c| c.set(c.get() + 1));
            KV_LAST_FLAGS.with(|f| f.set(flags.0));
        }}
        Ok(Self {{ inner: Vec::with_capacity(cap) }})
    }}
    fn reserve(&mut self, additional: usize, flags: Flags) -> Result {{
        if self.inner.capacity() - self.inner.len() < additional {{
            if KV_FAIL_NEXT.with(|f| f.replace(false)) {{
                return Err(ENOMEM);
            }}
            KV_ALLOCS.with(|c| c.set(c.get() + 1));
            KV_LAST_FLAGS.with(|f| f.set(flags.0));
            self.inner.reserve(additional);
        }}
        Ok(())
    }}
    fn push(&mut self, value: T, flags: Flags) -> Result {{
        self.reserve(1, flags)?;
        self.inner.push(value);
        Ok(())
    }}
    fn push_within_capacity(&mut self, value: T) -> std::result::Result<(), T> {{
        if self.inner.len() == self.inner.capacity() {{
            return Err(value);
        }}
        self.inner.push(value);
        Ok(())
    }}
    fn clear(&mut self) {{ self.inner.clear(); }}
    fn capacity(&self) -> usize {{ self.inner.capacity() }}
    fn as_slice(&self) -> &[T] {{ self.inner.as_slice() }}
    fn as_mut_slice(&mut self) -> &mut [T] {{ self.inner.as_mut_slice() }}
}}

impl<T> Default for KVVec<T> {{
    fn default() -> Self {{ Self::new() }}
}}

impl<T> IntoIterator for KVVec<T> {{
    type Item = T;
    type IntoIter = std::vec::IntoIter<T>;
    fn into_iter(self) -> Self::IntoIter {{ self.inner.into_iter() }}
}}

{inline_parts}

// --- QueueSlot & StagedCmdbuf harness (file.rs) ---
struct CountingSpinLock<T> {{
    inner: Mutex<T>,
    locks: AtomicUsize,
}}
impl<T> CountingSpinLock<T> {{
    fn new(v: T) -> Self {{
        Self {{ inner: Mutex::new(v), locks: AtomicUsize::new(0) }}
    }}
    fn lock(&self) -> MutexGuard<'_, T> {{
        self.locks.fetch_add(1, Ordering::Relaxed);
        self.inner.lock().unwrap()
    }}
    fn count(&self) -> usize {{ self.locks.load(Ordering::Relaxed) }}
    fn reset(&self) {{ self.locks.store(0, Ordering::Relaxed); }}
}}

struct QueueSlot {{
    cmdbuf: CountingSpinLock<KVVec<u8>>,
}}
impl QueueSlot {{
    const REUSE_CMDBUF_CAP: usize = 4096;
    fn new() -> Self {{
        Self {{ cmdbuf: CountingSpinLock::new(KVVec::new()) }}
    }}
{take_cmdbuf}
{return_cmdbuf}
}}

fn copy_cmdbuf_from_user(buf: &mut KVVec<u8>, addr: u64, size: usize) -> Result {{
    buf.clear();
    if addr == 0xDEAD {{
        return Err(EFAULT);
    }}
    for i in 0..size {{
        buf.push((i & 0xff) as u8, GFP_KERNEL_ACCOUNT)?;
    }}
    Ok(())
}}

{staged_struct}
{staged_impl}
{staged_drop}

// --- RtScheduler FIFO timeline harness (g17/job.rs) ---
static GLOBAL_CTX_ALLOCS: AtomicU64 = AtomicU64::new(0);
static NEXT_GLOBAL_CTX: AtomicU64 = AtomicU64::new(100);

fn dma_fence_context_alloc(count: u64) -> u64 {{
    GLOBAL_CTX_ALLOCS.fetch_add(1, Ordering::Relaxed);
    NEXT_GLOBAL_CTX.fetch_add(count, Ordering::Relaxed)
}}

struct CompletionFence;

#[derive(Clone, Debug)]
struct UserFence<T> {{
    context: u64,
    seqno: u64,
    _marker: core::marker::PhantomData<T>,
}}

struct FenceContexts {{
    start: u64,
    seqno: AtomicU64,
}}
impl FenceContexts {{
    fn new() -> Self {{
        Self {{
            start: dma_fence_context_alloc(1),
            seqno: AtomicU64::new(0),
        }}
    }}
    fn new_fence<T>(&self, context: u32, _inner: T) -> Result<UserFence<T>> {{
        assert_eq!(context, 0);
        let seqno = self.seqno.fetch_add(1, Ordering::Relaxed);
        Ok(UserFence {{
            context: self.start + u64::from(context),
            seqno,
            _marker: core::marker::PhantomData,
        }})
    }}
}}

fn independent(contexts: &FenceContexts) -> Result<UserFence<CompletionFence>> {{
    let mut f = contexts.new_fence(0, CompletionFence)?;
    f.context = dma_fence_context_alloc(1);
    Ok(f)
}}

{alloc_rt_fn}

fn test_structural_wiring() {{
    assert!(
        {str(single_lock_submit_ok).lower()},
        "file.rs: File::submit must stage cmdbuf without acquiring queue.lock() twice"
    );
    assert!(
        {str(rt_timeline_wiring_ok).lower()},
        "job.rs: RtScheduler must use single-context FIFO scheduled fences distinct from rt.signaled"
    );
    assert!(
        {str(inline_wiring_ok).lower()},
        "g17: Packet::inputs, RtEntry::dependencies, and ReapedJobs must use InlineFences/InlineVec"
    );
}}

fn test_cmdbuf_staging() {{
    let slot = QueueSlot::new();

    // 1. size == 0 takes ZERO locks and does zero allocations.
    KV_ALLOCS.with(|c| c.set(0));
    slot.cmdbuf.reset();
    {{
        let staged = StagedCmdbuf::copy_from_user(&slot, 0x1000, 0).unwrap();
        assert!(staged.as_slice().is_empty());
    }}
    assert_eq!(slot.cmdbuf.count(), 0, "size == 0 cmdbuf must not touch spinlock");
    assert_eq!(KV_ALLOCS.with(|c| c.get()), 0);

    // 2. First 640 B submit allocates once and returns to cache; second 640 B submit reuses with 0 allocs!
    {{
        let staged = StagedCmdbuf::copy_from_user(&slot, 0x1000, 640).unwrap();
        assert_eq!(staged.as_slice().len(), 640);
    }}
    assert!(slot.cmdbuf.lock().capacity() >= 640);
    KV_ALLOCS.with(|c| c.set(0));
    {{
        let staged = StagedCmdbuf::copy_from_user(&slot, 0x1000, 640).unwrap();
        assert_eq!(staged.as_slice().len(), 640);
    }}
    assert_eq!(KV_ALLOCS.with(|c| c.get()), 0, "cached cmdbuf must be reused without allocating");

    // 2b. Equal-capacity concurrent return must not swap out the cached buffer.
    {{
        let cached_ptr = slot.cmdbuf.lock().as_slice().as_ptr();
        let cap = slot.cmdbuf.lock().capacity();
        let mut equal_buf = KVVec::with_capacity(cap, GFP_KERNEL_ACCOUNT).unwrap();
        assert_eq!(equal_buf.capacity(), cap);
        equal_buf.push(0x42, GFP_KERNEL_ACCOUNT).unwrap();
        slot.return_cmdbuf(equal_buf);
        assert_eq!(
            slot.cmdbuf.lock().as_slice().as_ptr(),
            cached_ptr,
            "equal-capacity concurrent return must not swap cached buffer"
        );
    }}

    // 3. Failed copy_from_user still returns cached buffer on drop.
    assert_eq!(StagedCmdbuf::copy_from_user(&slot, 0xDEAD, 640).err(), Some(EFAULT));
    assert!(slot.cmdbuf.lock().capacity() >= 640, "buffer must be returned on copy error");

    // 4. Oversized (> 4096 B) buffer is NOT retained in cache.
    {{
        let staged = StagedCmdbuf::copy_from_user(&slot, 0x1000, 8192).unwrap();
        assert_eq!(staged.as_slice().len(), 8192);
    }}
    assert_eq!(slot.cmdbuf.lock().capacity(), 0, "oversized cmdbuf must be dropped, not cached");
}}

fn test_rt_scheduled_fifo_timeline() {{
    let fences = FenceContexts::new();
    let signaled = independent(&fences).unwrap();
    let ctx_allocs_before = GLOBAL_CTX_ALLOCS.load(Ordering::Relaxed);

    let mut prev_seq = 0u64;
    let mut shared_ctx = None;
    for _ in 0..16 {{
        let uf = alloc_rt_scheduled_fence(&fences).unwrap();
        assert_ne!(uf.context, signaled.context, "scheduled timeline must stay distinct from rt.signaled");
        if let Some(c) = shared_ctx {{
            assert_eq!(uf.context, c, "all RtScheduler scheduled fences must share one FIFO context");
        }} else {{
            shared_ctx = Some(uf.context);
        }}
        assert!(uf.seqno > prev_seq, "scheduled seqno must be strictly monotonic");
        prev_seq = uf.seqno;
    }}
    assert_eq!(
        GLOBAL_CTX_ALLOCS.load(Ordering::Relaxed),
        ctx_allocs_before,
        "alloc_rt_scheduled_fence must not call global dma_fence_context_alloc"
    );
}}

fn test_inline_vec_and_fences() {{
    struct Tracked {{
        id: usize,
        drops: Arc<AtomicUsize>,
    }}
    impl Tracked {{
        fn new(id: usize, drops: &Arc<AtomicUsize>) -> Self {{
            Self {{ id, drops: drops.clone() }}
        }}
    }}
    impl Drop for Tracked {{
        fn drop(&mut self) {{
            self.drops.fetch_add(1, Ordering::Relaxed);
        }}
    }}

    // 1. with_capacity(0..=4) stays inline with zero heap allocs.
    KV_ALLOCS.with(|c| c.set(0));
    let drops = Arc::new(AtomicUsize::new(0));
    let mut v: InlineVec<Tracked, 4> = InlineVec::with_capacity(4, GFP_KERNEL_ACCOUNT).unwrap();
    assert!(v.is_inline(), "cap <= 4 must stay inline");
    for i in 0..4 {{
        v.push(Tracked::new(i, &drops), GFP_KERNEL_ACCOUNT).unwrap();
    }}
    assert!(v.is_inline());
    assert_eq!(KV_ALLOCS.with(|c| c.get()), 0, "0..=4 pushes must do zero heap allocations");
    assert_eq!(v.len(), 4);
    for i in 0..4 {{
        assert_eq!(v[i].id, i);
    }}

    // 2. clear() drops all inline elements exactly once and remains inline.
    v.clear();
    assert_eq!(drops.load(Ordering::Relaxed), 4, "clear() must drop every inline element");
    assert!(v.is_empty());
    assert!(v.is_inline());

    // 3. Spill OOM at 5th push preserves existing 4 inline elements cleanly, and
    //    push_or_return returns the rejected value untouched without dropping it.
    for i in 10..14 {{
        v.push(Tracked::new(i, &drops), GFP_KERNEL_ACCOUNT).unwrap();
    }}
    KV_FAIL_NEXT.with(|f| f.set(true));
    let returned = v
        .push_or_return(Tracked::new(98, &drops), GFP_KERNEL_ACCOUNT)
        .unwrap_err();
    assert_eq!(returned.id, 98);
    assert_eq!(drops.load(Ordering::Relaxed), 4, "push_or_return OOM must not drop value");
    drop(returned);
    assert_eq!(drops.load(Ordering::Relaxed), 5);
    KV_FAIL_NEXT.with(|f| f.set(true));
    assert_eq!(v.push(Tracked::new(99, &drops), GFP_KERNEL_ACCOUNT), Err(ENOMEM));
    assert_eq!(drops.load(Ordering::Relaxed), 6, "rejected 5th element must drop once");
    assert!(v.is_inline());
    assert_eq!(v.len(), 4);
    for i in 0..4 {{
        assert_eq!(v[i].id, 10 + i);
    }}

    // 4. Pushing 5..64 spills with GFP_KERNEL_ACCOUNT and preserves exact order,
    //    and spilled push_or_return OOM returns value without dropping it.
    KV_ALLOCS.with(|c| c.set(0));
    for i in 14..74 {{
        v.push(Tracked::new(i, &drops), GFP_KERNEL_ACCOUNT).unwrap();
    }}
    assert!(!v.is_inline());
    assert!(KV_ALLOCS.with(|c| c.get()) >= 1);
    assert_eq!(KV_LAST_FLAGS.with(|f| f.get()), GFP_KERNEL_ACCOUNT.0);
    assert_eq!(v.len(), 64);
    for i in 0..64 {{
        assert_eq!(v[i].id, 10 + i);
    }}
    // Fill remaining spilled capacity, then force reserve OOM on push_or_return.
    let mut fill_count = 0usize;
    let spilled_cap = match &v {{
        InlineVec::Spill(vec) => vec.capacity(),
        InlineVec::Inline {{ .. }} => unreachable!(),
    }};
    while v.len() < spilled_cap {{
        v.push(Tracked::new(1000 + fill_count, &drops), GFP_KERNEL_ACCOUNT).unwrap();
        fill_count += 1;
    }}
    let drops_before_spill_oom = drops.load(Ordering::Relaxed);
    KV_FAIL_NEXT.with(|f| f.set(true));
    let ret2 = v
        .push_or_return(Tracked::new(9999, &drops), GFP_KERNEL_ACCOUNT)
        .unwrap_err();
    assert_eq!(ret2.id, 9999);
    assert_eq!(
        drops.load(Ordering::Relaxed),
        drops_before_spill_oom,
        "spilled push_or_return OOM must not drop value"
    );
    drop(ret2);
    let mut got = Vec::new();
    for item in v {{
        got.push(item.id);
    }}
    assert_eq!(&got[..64], &(10..74).collect::<Vec<_>>()[..]);
    assert_eq!(drops.load(Ordering::Relaxed), 7 + 64 + fill_count);

    // 5. Early-stopped IntoIterator drops remaining tail cleanly (both inline and spilled).
    let drops2 = Arc::new(AtomicUsize::new(0));
    let mut v2: InlineVec<Tracked, 4> = InlineVec::new();
    for i in 0..4 {{
        v2.push(Tracked::new(i, &drops2), GFP_KERNEL_ACCOUNT).unwrap();
    }}
    {{
        let mut it = v2.into_iter();
        assert_eq!(it.next().unwrap().id, 0);
        assert_eq!(drops2.load(Ordering::Relaxed), 1);
    }}
    assert_eq!(drops2.load(Ordering::Relaxed), 4, "inline IntoIter::drop must drop unyielded tail");

    let drops3 = Arc::new(AtomicUsize::new(0));
    let mut v3: InlineVec<Tracked, 4> = InlineVec::with_capacity(6, GFP_KERNEL_ACCOUNT).unwrap();
    assert!(!v3.is_inline());
    for i in 0..6 {{
        v3.push(Tracked::new(i, &drops3), GFP_KERNEL_ACCOUNT).unwrap();
    }}
    {{
        let mut it = v3.into_iter();
        assert_eq!(it.next().unwrap().id, 0);
        assert_eq!(it.next().unwrap().id, 1);
    }}
    assert_eq!(drops3.load(Ordering::Relaxed), 6, "spilled IntoIter::drop must drop unyielded tail");
}}

fn main() {{
    test_structural_wiring();
    test_cmdbuf_staging();
    test_rt_scheduled_fifo_timeline();
    test_inline_vec_and_fences();
    println!("PASS g17-submit-alloc-lock-slim-tests");
}}
'''


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=sorted(MUTATIONS), default=None)
    args = parser.parse_args()

    src = {
        'file': (ASAHI / 'file.rs').read_text(),
        'fence': (G17 / 'fence.rs').read_text(),
        'job': (G17 / 'job.rs').read_text(),
        'queue_mod': (G17 / 'queue/mod.rs').read_text(),
    }
    if args.mutation:
        key, old, new = MUTATIONS[args.mutation]
        src[key] = replace_once(src[key], old, new)

    code = build_harness(src)
    with tempfile.TemporaryDirectory(prefix='g17-submit-slim-') as tmp:
        rs = Path(tmp) / 'test.rs'
        exe = Path(tmp) / 'test'
        rs.write_text(code)
        rustc = os.environ.get('RUSTC', 'rustc')
        comp = subprocess.run(
            [rustc, '--edition=2021', '-O', str(rs), '-o', str(exe)],
            capture_output=True,
            text=True,
        )
        if comp.returncode != 0:
            sys.stderr.write(comp.stdout + comp.stderr)
            return 2
        run = subprocess.run([str(exe)], capture_output=True, text=True)
        sys.stdout.write(run.stdout)
        sys.stderr.write(run.stderr)
        return run.returncode


if __name__ == '__main__':
    raise SystemExit(main())
