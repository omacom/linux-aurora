// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Hardware completion fences and the aggregate fence of one submit ioctl.
//!
//! These fences can complete out of order, so each has an independent timeline.
//! Signalling belongs outside the device lock, after timestamp and VM-status writes.

use super::context::WorkStateLease;
use crate::file::SyncItem;
use core::cell::UnsafeCell;
use core::mem::{ManuallyDrop, MaybeUninit};
use core::ops::{Deref, DerefMut};
use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicU64, AtomicU8, AtomicUsize, Ordering};
use kernel::{
    alloc::Flags,
    bindings, c_str,
    dma_fence::{Fence, FenceContexts, FenceObject, FenceOps, RawDmaFence, UniqueFence, UserFence},
    new_mutex,
    prelude::*,
    str::CStr,
    sync::{Arc, Mutex},
};

/// Small-buffer-optimized vector storing up to `N` items inline without heap
/// allocation and spilling cleanly to [`KVVec`] on growth past `N`.
pub(crate) enum InlineVec<T, const N: usize> {
    Inline {
        buf: [MaybeUninit<T>; N],
        len: usize,
    },
    Spill(KVVec<T>),
}

/// Small fence buffer storing up to `N` [`Fence`] handles inline (default 4)
/// before spilling to a `GFP_KERNEL_ACCOUNT`-charged [`KVVec`].
pub(crate) type InlineFences<const N: usize = 4> = InlineVec<Fence, N>;

impl<T, const N: usize> InlineVec<T, N> {
    pub(crate) const fn new() -> Self {
        Self::Inline {
            buf: [const { MaybeUninit::uninit() }; N],
            len: 0,
        }
    }

    pub(crate) fn with_capacity(cap: usize, flags: Flags) -> Result<Self> {
        if cap <= N {
            Ok(Self::new())
        } else {
            Ok(Self::Spill(KVVec::with_capacity(cap, flags)?))
        }
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn is_inline(&self) -> bool {
        matches!(self, Self::Inline { .. })
    }

    pub(crate) fn as_slice(&self) -> &[T] {
        match self {
            Self::Inline { buf, len } => {
                // SAFETY: Indices `0..*len` are initialized and `*len <= N`.
                unsafe { core::slice::from_raw_parts(buf.as_ptr().cast::<T>(), *len) }
            }
            Self::Spill(vec) => vec.as_slice(),
        }
    }

    pub(crate) fn as_mut_slice(&mut self) -> &mut [T] {
        match self {
            Self::Inline { buf, len } => {
                // SAFETY: Indices `0..*len` are initialized and `*len <= N`.
                unsafe { core::slice::from_raw_parts_mut(buf.as_mut_ptr().cast::<T>(), *len) }
            }
            Self::Spill(vec) => vec.as_mut_slice(),
        }
    }

    pub(crate) fn push_or_return(
        &mut self,
        value: T,
        flags: Flags,
    ) -> core::result::Result<(), T> {
        match self {
            Self::Inline { buf, len } => {
                if *len < N {
                    buf[*len].write(value);
                    *len += 1;
                    return Ok(());
                }
                let new_cap = N.saturating_mul(2).max(N.saturating_add(1));
                let Ok(mut vec) = KVVec::with_capacity(new_cap, flags) else {
                    return Err(value);
                };
                let count = *len;
                // Zero `len` before moving elements out so no slot can be
                // dropped twice even if anything after this point were to unwind.
                *len = 0;
                for slot in &buf[..count] {
                    // SAFETY: `0..count` were initialized and ownership moves
                    // into `vec` exactly once.
                    let elem = unsafe { slot.assume_init_read() };
                    let pushed = vec.push_within_capacity(elem);
                    debug_assert!(pushed.is_ok());
                }
                let pushed = vec.push_within_capacity(value);
                debug_assert!(pushed.is_ok());
                *self = Self::Spill(vec);
                Ok(())
            }
            Self::Spill(vec) => {
                if vec.reserve(1, flags).is_err() {
                    return Err(value);
                }
                let pushed = vec.push_within_capacity(value);
                debug_assert!(pushed.is_ok());
                Ok(())
            }
        }
    }

    pub(crate) fn push(&mut self, value: T, flags: Flags) -> Result {
        self.push_or_return(value, flags).map_err(|_| ENOMEM)
    }

    pub(crate) fn clear(&mut self) {
        match self {
            Self::Inline { buf, len } => {
                let count = core::mem::replace(len, 0);
                if count != 0 {
                    // SAFETY: `0..count` were initialized and `len` is now `0`.
                    unsafe {
                        core::ptr::drop_in_place(core::ptr::slice_from_raw_parts_mut(
                            buf.as_mut_ptr().cast::<T>(),
                            count,
                        ));
                    }
                }
            }
            Self::Spill(vec) => vec.clear(),
        }
    }
}

impl<T, const N: usize> Default for InlineVec<T, N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T, const N: usize> Deref for InlineVec<T, N> {
    type Target = [T];

    fn deref(&self) -> &[T] {
        self.as_slice()
    }
}

impl<T, const N: usize> DerefMut for InlineVec<T, N> {
    fn deref_mut(&mut self) -> &mut [T] {
        self.as_mut_slice()
    }
}

impl<T, const N: usize> Drop for InlineVec<T, N> {
    fn drop(&mut self) {
        if let Self::Inline { .. } = self {
            self.clear();
        }
    }
}

pub(crate) enum InlineVecIntoIter<T, const N: usize> {
    Inline {
        buf: [MaybeUninit<T>; N],
        head: usize,
        len: usize,
    },
    Spill(<KVVec<T> as IntoIterator>::IntoIter),
}

impl<T, const N: usize> Iterator for InlineVecIntoIter<T, N> {
    type Item = T;

    fn next(&mut self) -> Option<T> {
        match self {
            Self::Inline { buf, head, len } => {
                if *head >= *len {
                    return None;
                }
                let idx = *head;
                *head += 1;
                // SAFETY: `idx < *len <= N`, initialized and yielded once.
                Some(unsafe { buf[idx].assume_init_read() })
            }
            Self::Spill(iter) => iter.next(),
        }
    }
}

impl<T, const N: usize> Drop for InlineVecIntoIter<T, N> {
    fn drop(&mut self) {
        if let Self::Inline { buf, head, len } = self {
            let start = *head;
            let end = *len;
            *head = end;
            if start < end {
                // SAFETY: Indices `start..end` are initialized and unyielded.
                unsafe {
                    core::ptr::drop_in_place(core::ptr::slice_from_raw_parts_mut(
                        buf.as_mut_ptr().add(start).cast::<T>(),
                        end - start,
                    ));
                }
            }
        }
    }
}

impl<T, const N: usize> IntoIterator for InlineVec<T, N> {
    type Item = T;
    type IntoIter = InlineVecIntoIter<T, N>;

    fn into_iter(mut self) -> Self::IntoIter {
        match &mut self {
            Self::Inline { buf, len } => {
                let count = core::mem::replace(len, 0);
                // SAFETY: `len` is now `0` so `Drop` of `self` drops nothing;
                // ownership of `0..count` transfers into `InlineVecIntoIter`.
                let out = unsafe { core::ptr::read(buf) };
                InlineVecIntoIter::Inline {
                    buf: out,
                    head: 0,
                    len: count,
                }
            }
            Self::Spill(vec) => {
                let vec = core::mem::take(vec);
                InlineVecIntoIter::Spill(vec.into_iter())
            }
        }
    }
}

pub(crate) struct CompletionFence;

unsafe extern "C" {
    fn asahi_g17_finish_fence(fence: *mut bindings::dma_fence, error: i32, scoped: bool) -> bool;
}

/// Sets `error` (if non-zero) and signals `fence` in one step under the fence's lock, unless it
/// has already signalled: its waiters saw that result, and `dma_fence_set_error()` must neither
/// follow nor race a signal. A scoped output drains the queue scopes it completes. Returns
/// whether this call signalled the fence.
fn finish_exported(fence: &dyn RawDmaFence, error: i32, scoped: bool) -> bool {
    // SAFETY: The borrowed fence remains owned throughout synchronous signaling.
    // Ready completion scopes are drained iteratively after its lock is released.
    unsafe { asahi_g17_finish_fence(fence.raw(), error, scoped) }
}

#[vtable]
impl FenceOps for CompletionFence {
    fn get_driver_name<'a>(self: &'a FenceObject<Self>) -> &'a CStr {
        c_str!("aurora")
    }

    fn get_timeline_name<'a>(self: &'a FenceObject<Self>) -> &'a CStr {
        c_str!("g17-submit")
    }
}

/// Give independently retired work a timeline that fence merging cannot subsume.
pub(crate) fn independent(contexts: &FenceContexts) -> Result<UserFence<CompletionFence>> {
    let fence = contexts.new_fence(0, CompletionFence)?;
    // SAFETY: The fence is unique and unpublished: there are no waiters, callbacks or
    // shared references. The DMA-fence allocator supplies a globally unique context.
    unsafe { (*fence.raw()).context = bindings::dma_fence_context_alloc(1) };
    Ok(fence.into())
}

/// An immutable failure fence allocated before the queue is exposed to ioctls.
/// Reusing it for rejected submissions cannot retain or subsume accepted work.
pub(crate) fn allocation_failure(contexts: &FenceContexts) -> Result<Fence> {
    let fence = independent(contexts)?;
    fence.set_error(ENOMEM);
    fence.signal();
    Ok(Fence::from_fence(&fence))
}

/// The existing aggregate-fence allocation owns the existing submission state.
/// Submission never owns this fence, so exported references cannot form a cycle.
pub(crate) struct ExportFence {
    source: Option<Arc<Submission>>,
    scoped: bool,
    compute_only: bool,
    /// A waiter enabled signalling on this ioctl output fence before it signalled ([`waiters`]).
    waited: AtomicBool,
    /// A host waiter enabled signalling on this unscoped pure-compute output fence.
    compute_waited: AtomicBool,
}
static EXPORT_OPS: AtomicUsize = AtomicUsize::new(0);

/// Output fences a waiter is waiting on: signalling enabled and not yet signalled.
static WAITERS: AtomicU32 = AtomicU32::new(0);
/// Waits begun on output fences, ever.
static WAITS: AtomicU64 = AtomicU64::new(0);
/// Pure-compute output fences a host waiter is blocked on now.
static COMPUTE_WAITERS: AtomicU32 = AtomicU32::new(0);
/// Host waits begun on pure-compute output fences, ever.
static COMPUTE_WAITS: AtomicU64 = AtomicU64::new(0);

/// The output fences a waiter is blocked on now, and the waits begun so far: the work a host
/// thread waits for, which the M5 performance effort follows ([`super::power::Effort`]).
pub(crate) fn waiters() -> (u32, u64) {
    (WAITERS.load(Ordering::Acquire), WAITS.load(Ordering::Acquire))
}

/// Pure-compute output fences a host thread is blocked on now, and total waits begun.
/// Scoped cumulative outputs count waits on their exported scope (excluding internal scope
/// chaining); unscoped outputs count waits directly on `ExportFence`.
pub(crate) fn compute_waiters() -> (u32, u64) {
    (
        COMPUTE_WAITERS.load(Ordering::Acquire),
        COMPUTE_WAITS.load(Ordering::Acquire),
    )
}

/// Called from fence `enable_signaling` (atomic, under `dma_fence->lock` with IRQs off) when a
/// host thread begins waiting on a pure-compute output fence.
#[no_mangle]
pub(super) extern "C" fn asahi_g17_note_compute_waiter() {
    COMPUTE_WAITERS.fetch_add(1, Ordering::AcqRel);
    COMPUTE_WAITS.fetch_add(1, Ordering::AcqRel);
    super::wake_for_compute_waiter();
}

/// Called once a previously waited pure-compute output fence signals or is released.
#[no_mangle]
pub(super) extern "C" fn asahi_g17_unnote_compute_waiter() {
    COMPUTE_WAITERS.fetch_sub(1, Ordering::AcqRel);
}

/// The first waiter on an unsignalled output fence (the fence core calls this once, under the
/// fence's lock).
fn waited(flag: &AtomicBool) {
    if !flag.swap(true, Ordering::AcqRel) {
        WAITERS.fetch_add(1, Ordering::AcqRel);
        WAITS.fetch_add(1, Ordering::AcqRel);
    }
}

/// The fence signalled or went away: a waiter on it no longer waits.
fn unwaited(flag: &AtomicBool) {
    if flag.swap(false, Ordering::AcqRel) {
        WAITERS.fetch_sub(1, Ordering::AcqRel);
    }
}

fn compute_waited(flag: &AtomicBool) {
    if !flag.swap(true, Ordering::AcqRel) {
        asahi_g17_note_compute_waiter();
    }
}

fn compute_unwaited(flag: &AtomicBool) {
    if flag.swap(false, Ordering::AcqRel) {
        asahi_g17_unnote_compute_waiter();
    }
}

impl Drop for ExportFence {
    fn drop(&mut self) {
        unwaited(&self.waited);
        compute_unwaited(&self.compute_waited);
    }
}

#[vtable]
impl FenceOps for ExportFence {
    fn get_driver_name<'a>(self: &'a FenceObject<Self>) -> &'a CStr {
        c_str!("aurora")
    }
    fn get_timeline_name<'a>(self: &'a FenceObject<Self>) -> &'a CStr {
        c_str!("g17-aggregate")
    }
    fn enable_signaling(self: &FenceObject<Self>) -> bool {
        waited(&self.waited);
        if self.compute_only && !self.scoped {
            compute_waited(&self.compute_waited);
        }
        true
    }
}

#[inline(never)]
fn export_fallback(contexts: &FenceContexts) -> Result<UniqueFence<ExportFence>> {
    let fence = contexts.new_fence(
        0,
        ExportFence {
            source: None,
            scoped: false,
            compute_only: false,
            waited: AtomicBool::new(false),
            compute_waited: AtomicBool::new(false),
        },
    )?;
    // SAFETY: Unique, initialized and still private. Only this constructor
    // publishes ExportFence objects; its payload is immutable after sharing.
    let ops = unsafe {
        (*fence.raw()).context = bindings::dma_fence_context_alloc(1);
        (*fence.raw()).ops as usize
    };
    let previous = EXPORT_OPS.load(Ordering::Acquire);
    if previous == 0 {
        match EXPORT_OPS.compare_exchange(0, ops, Ordering::AcqRel, Ordering::Acquire) {
            Ok(_) => {}
            Err(previous) if previous == ops => {}
            Err(_) => return Err(EIO),
        }
    } else if previous != ops {
        return Err(EIO);
    }
    Ok(fence)
}

/// Find the submission behind a leaf fence with the exact registered operations.
/// Those operations identify the repr(C) FenceObject payload, not its name.
///
/// # Safety
///
/// `raw` must be non-null and point to an initialized dma_fence. The caller
/// must retain a fence reference throughout this lookup.
pub(super) unsafe fn exported_source_raw(raw: *mut bindings::dma_fence) -> Option<Arc<Submission>> {
    let expected = EXPORT_OPS.load(Ordering::Acquire);
    if expected == 0 {
        return None;
    }
    // SAFETY: The caller owns a live fence reference. ExportFence has a unique
    // timeline callback and nontrivial payload drop. No cast precedes the exact
    // registered vtable check. FenceObject begins with its dma_fence.
    let object = unsafe {
        if (*raw).ops as usize != expected {
            return None;
        }
        &*(raw as *const FenceObject<ExportFence>)
    };
    object
        .source
        .as_ref()
        .filter(|source| source.firmware_source)
        .cloned()
}

/// Why the leaf fence `raw` is no firmware source: another driver's fence, or a submission of
/// this driver that recorded its reason ([`Submission::set_refusal`]). Diagnostics only.
///
/// # Safety
///
/// As for [`exported_source_raw`].
pub(super) unsafe fn exported_refusal_raw(raw: *mut bindings::dma_fence) -> super::sync_input::Refusal {
    let expected = EXPORT_OPS.load(Ordering::Acquire);
    // SAFETY: The caller owns a live fence reference; no cast precedes the exact vtable check.
    if expected == 0 || unsafe { (*raw).ops as usize } != expected {
        return super::sync_input::Refusal::Foreign;
    }
    // SAFETY: As in `exported_source_raw`: the registered operations identify the payload.
    let object = unsafe { &*(raw as *const FenceObject<ExportFence>) };
    object
        .source
        .as_ref()
        .map_or(super::sync_input::Refusal::Foreign, |source| source.refusal())
}

/// Immutable cross-QID kick metadata published once a compute or render source is committed in
/// firmware.
/// Consumers on the same VM read this without acquiring the global device mutex.
#[derive(Clone)]
pub(crate) struct PublishedSource {
    pub(crate) epoch: u64,
    pub(crate) published: u64,
    pub(crate) dependency: super::fw::kick::KickDependency,
    pub(crate) stamp_va: u64,
    pub(crate) execution_share: u64,
    pub(crate) readers: Arc<core::sync::atomic::AtomicU32>,
    /// The source is a render: `dependency` names its fragment kick on a render pair.
    pub(crate) render: bool,
}

struct State {
    work: Option<Arc<WorkStateLease>>,
    ready: Option<Fence>,
    /// Latest scheduled (publication) fence for compute commands of a multi-command firmware
    /// source; single-command sources keep their ready fence in `ready`.
    ready_compute: Option<Fence>,
    published: Option<PublishedSource>,
    /// Per-QID latest published sources for multi-command firmware sources once all
    /// `source_members` have published in `published_multi_epoch`.
    published_multi: KVec<PublishedSource>,
    published_multi_epoch: u64,
    published_multi_count: u8,
    /// Ordered host publications of member commands chained behind earlier timestamp writers on
    /// the producer queue. Cleared once every entry leaves pending (`upstream_released`).
    pending_pubs: KVec<Arc<super::completion::Publication>>,
    /// The completion fences of the host timestamp writers those publications wait for (their
    /// commands' inherited timestamp waits), cleared with `pending_pubs`. A query-reading
    /// consumer that converts this source while it is still pending waits for these on the
    /// host, never for the source's own completion.
    pending_timestamp_waits: KVec<Fence>,
    released: bool,
}

// One Member per parsed command, plus the enqueue guard. Exported references
// retain the allocation but do not contribute to either of these counters.
kernel::static_assert!(crate::file::MAX_COMMANDS_PER_SUBMISSION < u8::MAX as u32);

/// The initial member keeps the aggregate unsignalled until enqueue finishes.
#[pin_data]
pub(crate) struct Submission {
    #[pin]
    state: Mutex<State>,
    /// Immutable VM status of this submission, stored outside `state` so `same_vm()` is lock-free.
    vm_status: Option<Arc<super::status::VmStatus>>,
    remaining: AtomicU8,
    error: AtomicI32,
    /// Live Member objects, plus the enqueue guard, independently of signalling.
    owners: AtomicU8,
    firmware_source: bool,
    /// Total commands in a firmware source (`0` when `!firmware_source`, `1..=64` when eligible).
    source_members: u8,
    /// Whether this submission contains at least one render command.
    has_render: bool,
    /// Immutable `Context::execution_share_id()` of the producing queue (`0` when unshared).
    execution_share: u64,
    /// Members not yet cleanly retired under the device mutex; `retired` becomes true only when
    /// this drops to zero so a consumer never skips a still-running sibling member.
    unretired: AtomicU8,
    /// Set once every command in the ioctl has been enqueued and recorded its `ready` fence(s);
    /// single-command sources set this immediately.
    enqueued: AtomicBool,
    /// True while any member command may still sit behind an unfinished predecessor host
    /// timestamp publication (`state.pending_pubs`). Cleared monotonically once all predecessors
    /// release cleanly (`upstream_released`), so subsequent consumers convert without locking.
    pending_pub: AtomicBool,
    /// Set once `mark_enqueued()` has attached every member's `Ordered(Publication)`; while
    /// false alongside `pending_pub == true`, `has_pending_publication()` conservatively returns
    /// true.
    pubs_attached: AtomicBool,
    /// Set under the device mutex when the last member's successful retirement
    /// is queued, before its fence is signalled off-lock: a consumer published
    /// in between needs no wait on it.
    retired: AtomicBool,
    /// Non-zero encoded recovery epoch (`epoch.wrapping_add(1)`) while `state.published` (single)
    /// or `state.published_multi` (multi-member, complete) holds a live snapshot, or `0` when
    /// unpublished.
    published_epoch: AtomicU64,
    /// Set while `state.published_multi` holds any recorded member snapshot before or after
    /// `published_epoch` flips non-zero, so `clear_published()` avoids locking when empty.
    multi_published_any: AtomicBool,
    /// Whether the live single-command `PublishedSource` snapshot belongs to a render pair.
    published_render: AtomicBool,
    /// Packed `(qid << 56) | published_seq` written before `published_epoch` (Release), so
    /// `Backend::input_sources()` can collapse same-QID firmware wait barriers without locking
    /// `state` while retaining earlier submissions for error checking in `Sources::check()`.
    published_order: AtomicU64,
    /// Set atomically when a firmware kick depends on this source so replay/retirement
    /// observes consumers without scanning producer queues under the device mutex.
    firmware_consumer: AtomicBool,
    /// Why this submission is not a firmware source ([`super::sync_input::Refusal`]), set
    /// before its fence is exported; meaningless for a source.
    refusal: AtomicU8,
}

impl Submission {
    const PUBLISHED_SEQ_MASK: u64 = (1u64 << 56) - 1;

    fn encode_epoch(epoch: u64) -> u64 {
        epoch.wrapping_add(1)
    }
    fn encode_order(qid: u8, published: u64) -> u64 {
        if published == 0 || published > Self::PUBLISHED_SEQ_MASK {
            return 0;
        }
        (u64::from(qid) << 56) | published
    }
    fn with_work(work: Option<Arc<WorkStateLease>>, firmware_source: bool) -> Result<Arc<Self>> {
        let vm_status = work.as_ref().map(|work| work.status().clone());
        Self::with_work_and_status(work, vm_status, u8::from(firmware_source), false, 0, false)
    }
    fn with_work_and_status(
        work: Option<Arc<WorkStateLease>>,
        vm_status: Option<Arc<super::status::VmStatus>>,
        source_members: u8,
        has_render: bool,
        execution_share: u64,
        initial_pending_pub: bool,
    ) -> Result<Arc<Self>> {
        let firmware_source = source_members != 0;
        let initial_unretired = source_members;
        let initial_enqueued = source_members <= 1;
        let pending_pub = firmware_source && initial_pending_pub;
        // pin_init! rebinds each initialized field name to the field itself, so nothing after
        // `pending_pub:` below may read the local of that name.
        let attached = !pending_pub;
        Arc::pin_init(
            pin_init!(Self {
                state <- new_mutex!(
                    State {
                        work,
                        ready: None,
                        ready_compute: None,
                        published: None,
                        published_multi: KVec::new(),
                        published_multi_epoch: 0,
                        published_multi_count: 0,
                        pending_pubs: KVec::new(),
                        pending_timestamp_waits: KVec::new(),
                        released: false,
                    },
                    "G17 submission work state"
                ),
                vm_status,
                remaining: AtomicU8::new(1),
                error: AtomicI32::new(0),
                owners: AtomicU8::new(1),
                firmware_source,
                source_members,
                has_render,
                execution_share,
                unretired: AtomicU8::new(initial_unretired),
                enqueued: AtomicBool::new(initial_enqueued),
                pending_pub: AtomicBool::new(pending_pub),
                pubs_attached: AtomicBool::new(attached),
                retired: AtomicBool::new(false),
                published_epoch: AtomicU64::new(0),
                multi_published_any: AtomicBool::new(false),
                published_render: AtomicBool::new(false),
                published_order: AtomicU64::new(0),
                firmware_consumer: AtomicBool::new(false),
                refusal: AtomicU8::new(super::sync_input::Refusal::ProducerMulti.to_u8()),
            }),
            GFP_KERNEL,
        )
    }
    /// Whether a consumer with `consumer_share` may wait for this submission's render members in
    /// firmware: pure-compute sources enforce cross-context visibility directly, while render
    /// fragment kicks require producer and consumer to share one UAT execution context
    /// (`same_execution`).
    pub(super) fn render_execution_compatible(&self, consumer_share: u64) -> bool {
        !self.has_render || (self.execution_share != 0 && self.execution_share == consumer_share)
    }
    /// Whether producer and consumer share the same non-zero UAT execution context.
    pub(super) fn shares_execution(&self, consumer_share: u64) -> bool {
        self.execution_share != 0 && self.execution_share == consumer_share
    }
    /// Total command members covered by this firmware source (`0` when ineligible).
    pub(super) fn source_members(&self) -> u8 {
        self.source_members
    }
    /// Whether this firmware source spans more than one command.
    pub(super) fn is_multi_member(&self) -> bool {
        self.source_members > 1
    }
    /// Members of this firmware source not yet cleanly retired.
    pub(super) fn unretired_members(&self) -> u8 {
        self.unretired.load(Ordering::Acquire)
    }
    /// Whether the live single-command published snapshot came from a render pair.
    pub(super) fn is_published_render(&self) -> bool {
        self.published_render.load(Ordering::Relaxed)
    }
    /// Attaches an ordered host publication of a member command chained behind an earlier
    /// timestamp writer on the producer queue, before `mark_enqueued()` makes it visible, with
    /// the completion fences of the host timestamp writers it inherits (`timestamp_waits`).
    pub(super) fn add_pending_publication(
        &self,
        publication: Arc<super::completion::Publication>,
        timestamp_waits: &[Fence],
    ) -> Result {
        if !self.firmware_source {
            return Ok(());
        }
        let mut state = self.state.lock();
        if !state.released {
            state.pending_pubs.reserve(1, GFP_KERNEL)?;
            state.pending_timestamp_waits.reserve(timestamp_waits.len(), GFP_KERNEL)?;
            for fence in timestamp_waits {
                if !state.pending_timestamp_waits.iter().any(|known| known.raw() == fence.raw()) {
                    state
                        .pending_timestamp_waits
                        .push_within_capacity(fence.clone())
                        .map_err(|_| ENOMEM)?;
                }
            }
            state.pending_pubs.push_within_capacity(publication).map_err(|_| ENOMEM)?;
            self.pending_pub.store(true, Ordering::Release);
        }
        Ok(())
    }
    /// Stage C2 of the cross-queue `ProducerPending` lift: the still-pending member publications
    /// of this source, for a consumer on another queue to chain its own publication behind
    /// (`links`), and the completion fences of the host timestamp writers they wait for
    /// (`timestamp_waits`, unfiltered: the caller drops those already signalled without error).
    ///
    /// Returns `Ok(false)` once nothing is pending any more (clearing the state monotonically,
    /// as [`Self::has_pending_publication`] does) and `Err(EBUSY)` while enqueue may still be
    /// attaching publications, so the caller keeps its host wait. Only atomics of the
    /// publications are read under this submission's lock; no other lock is taken.
    pub(super) fn pending_publication_links(
        &self,
        links: &mut KVec<Arc<super::completion::Publication>>,
        timestamp_waits: &mut KVec<Fence>,
    ) -> Result<bool> {
        if !self.pending_pub.load(Ordering::Acquire) {
            return Ok(false);
        }
        if !self.pubs_attached.load(Ordering::Acquire) {
            return Err(EBUSY);
        }
        let state = self.state.lock();
        if !state.pending_pubs.iter().any(|p| p.pending_without_probe()) {
            drop(state);
            // A failure can start after the phase sample. Leave that source on its host fence
            // instead of returning a successful conversion without a link.
            return if self.has_pending_publication() { Err(EBUSY) } else { Ok(false) };
        }
        links.reserve(state.pending_pubs.len(), GFP_KERNEL)?;
        timestamp_waits.reserve(state.pending_timestamp_waits.len(), GFP_KERNEL)?;
        for publication in state.pending_pubs.iter().filter(|p| p.pending_without_probe()) {
            if !links.iter().any(|known| Arc::ptr_eq(known, publication)) {
                links.push_within_capacity(publication.clone()).map_err(|_| ENOMEM)?;
            }
        }
        for fence in state.pending_timestamp_waits.iter() {
            if !timestamp_waits.iter().any(|known| known.raw() == fence.raw()) {
                timestamp_waits.push_within_capacity(fence.clone()).map_err(|_| ENOMEM)?;
            }
        }
        Ok(true)
    }
    /// Whether any member command of this firmware source still sits behind an unfinished
    /// predecessor host timestamp publication. Dynamically re-checks attached `Publication`s and
    /// clears them monotonically once all predecessors settle cleanly (`upstream_released`), so
    /// subsequent consumers convert without locking. Failed predecessors never clear `pending`,
    /// preserving refusal and error propagation.
    pub(super) fn has_pending_publication(&self) -> bool {
        if !self.pending_pub.load(Ordering::Acquire) {
            return false;
        }
        if !self.pubs_attached.load(Ordering::Acquire) {
            return true;
        }
        let mut state = self.state.lock();
        if state.pending_pubs.iter().any(|p| p.pending_without_probe()) {
            return true;
        }
        state.pending_pubs.clear();
        state.pending_timestamp_waits.clear();
        self.pending_pub.store(false, Ordering::Release);
        false
    }
    /// Marks all commands of this submission enqueued so consumers may read `ready_fences()`
    /// and dynamically evaluate `has_pending_publication()`.
    pub(super) fn mark_enqueued(&self) {
        if self.pending_pub.load(Ordering::Acquire) {
            let mut state = self.state.lock();
            if state.pending_pubs.iter().all(|p| !p.pending_without_probe()) {
                state.pending_pubs.clear();
                state.pending_timestamp_waits.clear();
                self.pending_pub.store(false, Ordering::Release);
            }
        }
        self.pubs_attached.store(true, Ordering::Release);
        self.enqueued.store(true, Ordering::Release);
    }
    /// Records why this submission is not a firmware source, before its fence is exported.
    pub(super) fn set_refusal(&self, refusal: super::sync_input::Refusal) {
        self.refusal.store(refusal.to_u8(), Ordering::Relaxed);
    }
    /// Why this submission is not a firmware source.
    pub(super) fn refusal(&self) -> super::sync_input::Refusal {
        super::sync_input::Refusal::from_u8(self.refusal.load(Ordering::Relaxed))
    }
    pub(super) fn source_status(&self) -> Result<bool> {
        let complete =
            self.remaining.load(Ordering::Acquire) == 0 || self.retired.load(Ordering::Acquire);
        let error = self.error.load(Ordering::Acquire);
        if error != 0 {
            return Err(super::dependency::PRODUCER_FAILED);
        }
        Ok(complete)
    }
    pub(super) fn same_vm(&self, status: &Arc<super::status::VmStatus>) -> bool {
        self.vm_status
            .as_ref()
            .is_some_and(|vm| Arc::ptr_eq(vm, status))
    }
    /// All scheduled (publication) fences covering this source's non-inline engines, once the
    /// whole submission has finished enqueueing (`enqueued == true`). Returns `None` while
    /// enqueue is still in progress or when no non-inline ready fence was recorded.
    pub(super) fn ready_fences(&self) -> Option<[Option<Fence>; 2]> {
        if !self.firmware_source || !self.enqueued.load(Ordering::Acquire) {
            return None;
        }
        let state = self.state.lock();
        let pair = [state.ready.clone(), state.ready_compute.clone()];
        if pair[0].is_none() && pair[1].is_none() {
            return None;
        }
        Some(pair)
    }
    pub(super) fn set_published(&self, source: PublishedSource) {
        if !self.firmware_source {
            return;
        }
        if self.is_multi_member() {
            self.set_published_multi(source);
            return;
        }
        let tag = Self::encode_epoch(source.epoch);
        let order = Self::encode_order(source.dependency.qid(), source.published);
        let render = source.render;
        let mut state = self.state.lock();
        if state.work.is_some()
            && !state.released
            && self.error.load(Ordering::Acquire) == 0
            && !self.retired.load(Ordering::Acquire)
        {
            state.published = Some(source);
            self.published_render.store(render, Ordering::Relaxed);
            self.published_order.store(order, Ordering::Relaxed);
            self.published_epoch.store(tag, Ordering::Release);
        }
    }
    fn set_published_multi(&self, source: PublishedSource) {
        let tag = Self::encode_epoch(source.epoch);
        if tag == 0 {
            return;
        }
        let mut state = self.state.lock();
        if (state.work.is_none() && self.vm_status.is_none())
            || state.released
            || self.error.load(Ordering::Acquire) != 0
            || self.retired.load(Ordering::Acquire)
            || self.unretired.load(Ordering::Acquire) != self.source_members
        {
            return;
        }
        if state.published_multi_epoch != source.epoch {
            self.published_epoch.store(0, Ordering::Release);
            state.published_multi.clear();
            state.published_multi_count = 0;
            state.published_multi_epoch = source.epoch;
        }
        let qid = source.dependency.qid();
        if let Some(existing) = state
            .published_multi
            .iter_mut()
            .find(|entry| entry.dependency.qid() == qid)
        {
            let newer_ts = source
                .dependency
                .timestamp()
                .is_later_than(existing.dependency.timestamp());
            let older_ts = existing
                .dependency
                .timestamp()
                .is_later_than(source.dependency.timestamp());
            if newer_ts || (!older_ts && source.published > existing.published) {
                *existing = source;
            }
        } else if state.published_multi.push(source, GFP_KERNEL).is_err() {
            self.published_epoch.store(0, Ordering::Release);
            return;
        }
        self.multi_published_any.store(true, Ordering::Release);
        state.published_multi_count = state.published_multi_count.saturating_add(1);
        if state.published_multi_count >= self.source_members {
            if state.published_multi.len() == 1 {
                if let Some(only) = state.published_multi.iter().next() {
                    let order = Self::encode_order(only.dependency.qid(), only.published);
                    self.published_render.store(only.render, Ordering::Relaxed);
                    self.published_order.store(order, Ordering::Relaxed);
                }
            } else {
                self.published_render
                    .store(self.has_render, Ordering::Relaxed);
                self.published_order.store(0, Ordering::Relaxed);
            }
            self.published_epoch.store(tag, Ordering::Release);
        }
    }
    pub(super) fn clear_published(&self) {
        if self.published_epoch.swap(0, Ordering::AcqRel) == 0 {
            if self.is_multi_member() && self.multi_published_any.swap(false, Ordering::AcqRel) {
                let old_multi = {
                    let mut state = self.state.lock();
                    state.published_multi_count = 0;
                    state.published_multi_epoch = 0;
                    core::mem::take(&mut state.published_multi)
                };
                drop(old_multi);
            }
            return;
        }
        self.multi_published_any.store(false, Ordering::Release);
        let (old, old_multi) = {
            let mut state = self.state.lock();
            state.published_multi_count = 0;
            state.published_multi_epoch = 0;
            (
                state.published.take(),
                core::mem::take(&mut state.published_multi),
            )
        };
        drop(old);
        drop(old_multi);
    }
    pub(super) fn published_source(&self, epoch: u64) -> Option<PublishedSource> {
        if self.is_multi_member() || !self.has_published_epoch(epoch) {
            return None;
        }
        let state = self.state.lock();
        state
            .published
            .as_ref()
            .filter(|source| source.epoch == epoch)
            .cloned()
    }
    /// Copies the complete per-QID snapshot of a multi-command firmware source published in `epoch`
    /// into `out`. Returns `false` when incomplete, retired, errored, or epoch-mismatched so
    /// callers fall back to scanning active queues under the device mutex.
    pub(super) fn published_sources(&self, epoch: u64, out: &mut KVec<PublishedSource>) -> bool {
        out.clear();
        if !self.has_published_epoch(epoch) {
            return false;
        }
        let state = self.state.lock();
        if !self.is_multi_member() {
            let Some(source) = state.published.as_ref().filter(|s| s.epoch == epoch) else {
                return false;
            };
            return out.push(source.clone(), GFP_KERNEL).is_ok();
        }
        if state.published_multi_epoch != epoch
            || state.published_multi_count < self.source_members
            || state.published_multi.is_empty()
        {
            return false;
        }
        if out.reserve(state.published_multi.len(), GFP_KERNEL).is_err() {
            return false;
        }
        for source in state.published_multi.iter() {
            if out.push_within_capacity(source.clone()).is_err() {
                out.clear();
                return false;
            }
        }
        true
    }
    pub(super) fn has_published_epoch(&self, epoch: u64) -> bool {
        let tag = Self::encode_epoch(epoch);
        self.firmware_source && tag != 0 && self.published_epoch.load(Ordering::Acquire) == tag
    }
    /// Lock-free `(coalesce_key, published_seq)` for a healthy, currently published compute source.
    /// Returns `None` when unpublished, retired, errored, or out of packing range.
    pub(super) fn published_order_key(&self) -> Option<(u64, u64)> {
        if !self.firmware_source {
            return None;
        }
        let epoch_tag = self.published_epoch.load(Ordering::Acquire);
        if epoch_tag == 0 || epoch_tag > Self::PUBLISHED_SEQ_MASK {
            return None;
        }
        if self.error.load(Ordering::Acquire) != 0 || self.retired.load(Ordering::Acquire) {
            return None;
        }
        let order = self.published_order.load(Ordering::Relaxed);
        core::sync::atomic::fence(Ordering::Acquire);
        if self.published_epoch.load(Ordering::Relaxed) != epoch_tag {
            return None;
        }
        let seq = order & Self::PUBLISHED_SEQ_MASK;
        if seq == 0 {
            return None;
        }
        let qid = order >> 56;
        Some(((epoch_tag << 8) | qid, seq))
    }
    pub(super) fn published_order_key_for(&self, epoch: u64) -> Option<(u64, u64)> {
        let tag = Self::encode_epoch(epoch);
        if tag == 0 || tag > Self::PUBLISHED_SEQ_MASK {
            return None;
        }
        let (key, seq) = self.published_order_key()?;
        ((key >> 8) == tag).then_some((key, seq))
    }
    pub(super) fn note_firmware_consumer(&self) {
        self.firmware_consumer.store(true, Ordering::Release);
    }
    pub(super) fn has_firmware_consumer(&self) -> bool {
        self.firmware_consumer.load(Ordering::Acquire)
    }
    fn set_ready(&self, compute: bool, ready: Fence) {
        if !self.firmware_source {
            return;
        }
        let mut state = self.state.lock();
        if !state.released {
            if compute && self.is_multi_member() {
                state.ready_compute = Some(ready);
            } else {
                state.ready = Some(ready);
            }
        }
    }
    fn note_error(&self, error: Error) -> bool {
        self.clear_published();
        self.error
            .compare_exchange(0, error.to_errno(), Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
    }
    fn release_state(&self) {
        self.published_epoch.store(0, Ordering::Release);
        self.multi_published_any.store(false, Ordering::Release);
        let old = {
            let mut state = self.state.lock();
            state.released = true;
            state.published_multi_count = 0;
            state.published_multi_epoch = 0;
            (
                state.work.take(),
                state.ready.take(),
                state.ready_compute.take(),
                state.published.take(),
                core::mem::take(&mut state.published_multi),
                core::mem::take(&mut state.pending_pubs),
                core::mem::take(&mut state.pending_timestamp_waits),
            )
        };
        drop(old);
    }
    fn owner_done(&self) {
        // Every hardware owner retains its Completion/Member through exact
        // retirement or stop. Release once every hardware owner has released
        // and every member has completed (e.g. deferred ordered publications).
        if self.owners.fetch_sub(1, Ordering::SeqCst) == 1
            && self.remaining.load(Ordering::SeqCst) == 0
        {
            self.release_state();
        }
    }
    fn member_done(&self, fence: &UserFence<ExportFence>, result: Result) {
        if let Err(error) = result {
            self.note_error(error);
        }
        if self.remaining.fetch_sub(1, Ordering::SeqCst) == 1 {
            let error = self.error.load(Ordering::Acquire);
            if error == 0 || self.owners.load(Ordering::SeqCst) == 0 {
                self.release_state();
            }
            super::trace::output(fence, error);
            // An early completion path may already have signalled the fence: its waiters keep
            // the result they saw, even when this member was cancelled afterwards.
            finish_exported(fence, error, fence.scoped);
            unwaited(&fence.waited);
            compute_unwaited(&fence.compute_waited);
        }
    }
}

pub(crate) struct ChunkWork {
    /// Embedded lease owned directly by this `ChunkWork` allocation, avoiding a
    /// separate `Arc<WorkStateLease>` allocation per chunk.
    ///
    /// Live while `lease_state != 0`; dropped exactly once on the unique
    /// transition to `0` (`release()` when no external [`ChunkWorkRef`] exists,
    /// the last [`ChunkWorkRef::drop()`] after `release()`, or `ChunkWork::drop()`
    /// if `release()` never ran).
    work: UnsafeCell<ManuallyDrop<WorkStateLease>>,
    /// Bit 31 (`CHUNK_HELD`) is set while this chunk retains the lease; the
    /// lower 31 bits count live external [`ChunkWorkRef`] borrows.
    lease_state: AtomicU32,
    remaining: AtomicU32,
    owners: AtomicU32,
    error: AtomicBool,
}

// SAFETY: `ChunkWork` only exposes shared `&WorkStateLease` while
// `lease_state != 0` and drops `work` exclusively on the unique `-> 0`
// transition synchronized via `Ordering::AcqRel` (or in `&mut self` `Drop`).
// `WorkStateLease` is `Send + Sync` (asserted below).
const _: fn() = || {
    fn assert_send_sync<T: Send + Sync>() {}
    assert_send_sync::<WorkStateLease>();
};
unsafe impl Send for ChunkWork {}
unsafe impl Sync for ChunkWork {}

pub(crate) struct ChunkWorkRef {
    chunk: Arc<ChunkWork>,
}

impl Clone for ChunkWorkRef {
    fn clone(&self) -> Self {
        let prev = self.chunk.lease_state.fetch_add(1, Ordering::Relaxed);
        debug_assert!((prev & ChunkWork::EXT_MASK) > 0);
        debug_assert!((prev & ChunkWork::EXT_MASK) < ChunkWork::EXT_MASK);
        Self {
            chunk: self.chunk.clone(),
        }
    }
}

impl Deref for ChunkWorkRef {
    type Target = WorkStateLease;

    fn deref(&self) -> &WorkStateLease {
        // SAFETY: Holding `ChunkWorkRef` keeps `lease_state & EXT_MASK >= 1`,
        // so `self.chunk.work` stays initialized and immutable for `&self`.
        unsafe { &*self.chunk.work.get() }
    }
}

impl Drop for ChunkWorkRef {
    fn drop(&mut self) {
        let prev = self.chunk.lease_state.fetch_sub(1, Ordering::AcqRel);
        if prev == 1 {
            // SAFETY: `CHUNK_HELD` was already cleared and the last external
            // borrow just dropped (`lease_state` transitioned `1 -> 0`).
            // `Ordering::AcqRel` synchronizes with `release()` and prior borrows.
            unsafe { ManuallyDrop::drop(&mut *self.chunk.work.get()) };
        }
    }
}

/// Shared handle to a submission's or chunk's [`WorkStateLease`].
#[derive(Clone)]
pub(crate) enum WorkStateRef {
    Single(Arc<WorkStateLease>),
    Chunk(ChunkWorkRef),
}

impl Deref for WorkStateRef {
    type Target = WorkStateLease;

    fn deref(&self) -> &WorkStateLease {
        match self {
            Self::Single(lease) => lease,
            Self::Chunk(lease) => lease,
        }
    }
}

impl ChunkWork {
    const CHUNK_HELD: u32 = 1u32 << 31;
    const EXT_MASK: u32 = Self::CHUNK_HELD - 1;

    pub(crate) fn new(work: WorkStateLease) -> Result<Arc<Self>> {
        Ok(Arc::new(
            Self {
                work: UnsafeCell::new(ManuallyDrop::new(work)),
                lease_state: AtomicU32::new(Self::CHUNK_HELD),
                // Initial enqueue guard matching Submission's lifecycle so an
                // early-retiring or dropped member cannot release the work
                // state before later commands in the same chunk attach.
                remaining: AtomicU32::new(1),
                owners: AtomicU32::new(1),
                error: AtomicBool::new(false),
            },
            GFP_KERNEL,
        )?)
    }
    fn attach(&self) {
        self.remaining.fetch_add(1, Ordering::Relaxed);
        self.owners.fetch_add(1, Ordering::Relaxed);
    }
    fn work_state(self: &Arc<Self>) -> Result<WorkStateRef> {
        let mut cur = self.lease_state.load(Ordering::Acquire);
        loop {
            if (cur & Self::CHUNK_HELD) == 0 {
                return Err(ECANCELED);
            }
            if (cur & Self::EXT_MASK) == Self::EXT_MASK {
                return Err(EOVERFLOW);
            }
            match self.lease_state.compare_exchange_weak(
                cur,
                cur + 1,
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
                Ok(_) => {
                    return Ok(WorkStateRef::Chunk(ChunkWorkRef {
                        chunk: self.clone(),
                    }));
                }
                Err(actual) => cur = actual,
            }
        }
    }
    fn release(&self) {
        let prev = self
            .lease_state
            .fetch_and(!Self::CHUNK_HELD, Ordering::AcqRel);
        if prev == Self::CHUNK_HELD {
            // SAFETY: `prev` had `CHUNK_HELD` set and zero external borrows, so
            // `lease_state` just transitioned to `0`. `Ordering::AcqRel`
            // synchronizes with every prior `ChunkWorkRef` drop, and clearing
            // `CHUNK_HELD` prevents any new `work_state()` borrow.
            unsafe { ManuallyDrop::drop(&mut *self.work.get()) };
        }
    }
    fn member_done(&self, result: Result) {
        if result.is_err() {
            self.error.store(true, Ordering::Release);
        }
        if self.remaining.fetch_sub(1, Ordering::SeqCst) == 1
            && (!self.error.load(Ordering::Acquire) || self.owners.load(Ordering::SeqCst) == 0)
        {
            self.release();
        }
    }
    fn owner_done(&self) {
        if self.owners.fetch_sub(1, Ordering::SeqCst) == 1
            && self.remaining.load(Ordering::SeqCst) == 0
        {
            self.release();
        }
    }
    pub(crate) fn finish_enqueue(&self, result: Result) {
        self.member_done(result);
        self.owner_done();
    }
}

impl Drop for ChunkWork {
    fn drop(&mut self) {
        let state = self.lease_state.get_mut();
        if (*state & Self::CHUNK_HELD) != 0 {
            *state = 0;
            // SAFETY: `&mut self` guarantees exclusive access and `CHUNK_HELD`
            // was still set, so `self.work` has not been dropped.
            unsafe { ManuallyDrop::drop(self.work.get_mut()) };
        }
    }
}

#[derive(Clone)]
pub(crate) struct Aggregate(UserFence<ExportFence>);
impl Aggregate {
    /// Records why this ioctl's output fence is no firmware source (see
    /// [`super::sync_input::source_eligibility`]), before enqueue makes it reachable.
    pub(crate) fn note_source_refusal(&self, refusal: super::sync_input::Refusal) {
        self.source().set_refusal(refusal);
    }
    /// Attaches a member command's ordered host publication for dynamic `ProducerPending` checks,
    /// with the completion fences of the host timestamp writers it inherits.
    pub(crate) fn add_pending_publication(
        &self,
        publication: Arc<super::completion::Publication>,
        timestamp_waits: &[Fence],
    ) -> Result {
        self.source().add_pending_publication(publication, timestamp_waits)
    }
    /// Marks every command in this submission enqueued so consumers may read its `ready_fences()`.
    pub(crate) fn mark_source_enqueued(&self) {
        self.source().mark_enqueued();
    }
    fn source(&self) -> &Arc<Submission> {
        // Only Outputs::publish constructs Aggregate, after setting the payload.
        self.0
            .source
            .as_ref()
            .expect("published aggregate has submission state")
    }
    pub(crate) fn fence(&self) -> Fence {
        Fence::from_fence(&self.0)
    }
    pub(crate) fn member(&self) -> Member {
        self.member_inner(None)
    }
    pub(crate) fn member_with_work(&self, work: Arc<ChunkWork>) -> Member {
        work.attach();
        self.member_inner(Some(work))
    }
    fn member_inner(&self, work: Option<Arc<ChunkWork>>) -> Member {
        self.source().remaining.fetch_add(1, Ordering::Relaxed);
        self.source().owners.fetch_add(1, Ordering::Relaxed);
        Member {
            aggregate: self.clone(),
            work,
            complete: AtomicBool::new(false),
            owner_released: AtomicBool::new(false),
            retired: AtomicBool::new(false),
        }
    }
    fn finish_enqueue(&self, result: Result) {
        if let Err(error) = result {
            self.source()
                .error
                .store(error.to_errno(), Ordering::Release);
        }
        self.source().member_done(&self.0, result);
        self.source().owner_done();
    }
    #[cfg(CONFIG_KUNIT = "y")]
    pub(super) fn test_member(contexts: &FenceContexts) -> Result<Member> {
        let mut fence = export_fallback(contexts)?;
        fence.source = Some(Submission::with_work(None, false)?);
        let aggregate = Self(fence.into());
        let member = aggregate.member();
        aggregate.finish_enqueue(Ok(()));
        Ok(member)
    }
}

pub(crate) struct Member {
    aggregate: Aggregate,
    work: Option<Arc<ChunkWork>>,
    complete: AtomicBool,
    owner_released: AtomicBool,
    retired: AtomicBool,
}
impl Member {
    pub(super) fn needs_source_ready(&self) -> bool {
        self.aggregate.source().firmware_source
    }
    pub(crate) fn work_state(&self) -> Result<WorkStateRef> {
        if let Some(work) = &self.work {
            return work.work_state();
        }
        self.aggregate
            .source()
            .state
            .lock()
            .work
            .clone()
            .map(WorkStateRef::Single)
            .ok_or(ECANCELED)
    }
    pub(super) fn is_source(&self, source: &Arc<Submission>) -> bool {
        self.aggregate.source().firmware_source && Arc::ptr_eq(self.aggregate.source(), source)
    }
    pub(super) fn set_source_ready(&self, compute: bool, ready: Fence) {
        self.aggregate.source().set_ready(compute, ready);
    }
    pub(super) fn note_error(&self, error: Error) -> bool {
        self.aggregate.source().note_error(error)
    }
    pub(super) fn note_retired(&self) {
        let source = self.aggregate.source();
        if source.firmware_source && !self.retired.swap(true, Ordering::AcqRel) {
            if source.unretired.fetch_sub(1, Ordering::AcqRel) == 1 {
                source.retired.store(true, Ordering::Release);
                source.clear_published();
            } else if source.is_multi_member() {
                // Drop the multi-QID snapshot once any member retires so a consumer never
                // takes a reader loan on a queue that may now be released.
                source.clear_published();
            }
        }
    }
    pub(super) fn note_published(&self, published: PublishedSource) {
        self.aggregate.source().set_published(published);
    }
    pub(super) fn clear_published(&self) {
        self.aggregate.source().clear_published();
    }
    pub(super) fn has_firmware_consumer(&self) -> bool {
        self.aggregate.source().has_firmware_consumer()
    }
    pub(crate) fn complete(&self, result: Result) {
        if !self.complete.swap(true, Ordering::AcqRel) {
            if let Some(work) = &self.work {
                work.member_done(result);
            }
            self.aggregate
                .source()
                .member_done(&self.aggregate.0, result);
        }
    }
    /// Releases this member's hardware ownership of the submission's work-state
    /// lease once the command is no longer firmware-owned (unpublished failure,
    /// clean retirement, or drained retirement), without waiting for non-hardware
    /// holders such as `Queue::frontiers` to drop `Completion`.
    pub(crate) fn release_owner(&self) {
        if !self.owner_released.swap(true, Ordering::AcqRel) {
            if let Some(work) = &self.work {
                work.owner_done();
            }
            self.aggregate.source().owner_done();
        }
    }
}

// Each named test fence context needs its own lock class.
#[cfg(CONFIG_KUNIT = "y")]
macro_rules! test_contexts {
    ($name:literal) => {
        kernel::dma_fence::FenceContexts::new(
            1,
            kernel::c_str!($name),
            kernel::static_lock_class!(),
        )
        .unwrap()
    };
}
#[cfg(CONFIG_KUNIT = "y")]
pub(super) use test_contexts;

#[kunit_tests(asahi_g17_aggregate_promise)]
mod tests {
    use super::*;
    use kernel::sync::LockClassKey;
    static KEY: Pin<&LockClassKey> = kernel::static_lock_class!();

    fn contexts() -> FenceContexts {
        FenceContexts::new(1, c_str!("asahi_promise_test"), KEY).unwrap()
    }
    fn aggregate(contexts: &FenceContexts) -> Aggregate {
        let mut fence = export_fallback(contexts).unwrap();
        fence.source = Some(Submission::with_work(None, true).unwrap());
        Aggregate(fence.into())
    }

    #[test]
    fn exact_export_identity_recognizes_unpublished_source() {
        let contexts = contexts();
        let aggregate = aggregate(&contexts);
        let plain = independent(&contexts).unwrap();
        // SAFETY: Both references remain owned throughout the checked lookup.
        assert!(unsafe { exported_source_raw(plain.raw()) }.is_none());
        let source = unsafe { exported_source_raw(aggregate.0.raw()) }.unwrap();
        assert!(Arc::ptr_eq(&source, aggregate.source()));
        assert_eq!(source.source_status().unwrap(), false);
        aggregate.finish_enqueue(Ok(()));
        assert_eq!(source.source_status().unwrap(), true);
    }

    #[test]
    fn failed_export_releases_state_after_last_runtime_owner() {
        let contexts = contexts();
        let aggregate = aggregate(&contexts);
        let source = aggregate.source().clone();
        source.state.lock().ready = Some(Fence::from_fence(&independent(&contexts).unwrap()));
        let member = aggregate.member();
        aggregate.finish_enqueue(Ok(()));
        member.complete(Err(EIO));
        assert_eq!(
            super::super::job::fence_status(&aggregate.fence()),
            EIO.to_errno()
        );
        assert!(source.state.lock().ready.is_some());
        drop(member);
        // Keep both the exported fence and source state alive, as userspace can.
        assert!(source.state.lock().ready.is_none());
        assert_eq!(source.owners.load(Ordering::Acquire), 0);
    }

    #[test]
    fn actual_enqueue_error_wins_over_dropped_member_cancellation() {
        let aggregate = aggregate(&contexts());
        drop(aggregate.member());
        aggregate.finish_enqueue(Err(ENOMEM));
        assert_eq!(
            super::super::job::fence_status(&aggregate.fence()),
            ENOMEM.to_errno()
        );
    }

    #[test]
    fn rejected_private_fence_never_exports_source_state() {
        let fence = export_fallback(&contexts()).unwrap();
        fence.set_error(ENOMEM);
        fence.signal();
        // SAFETY: The unique fence owns its initialized allocation.
        assert!(unsafe { exported_source_raw(fence.raw()) }.is_none());
    }

    #[test]
    fn a_refusal_before_publication_leaves_the_outputs_untouched() {
        // Memory and capacity refusals before anything was published.
        assert!(untouched_refusal(false, &Err(ENOMEM)));
        assert!(untouched_refusal(false, &Err(ENOSPC)));
        // Not once published, not for other errors or success.
        assert!(!untouched_refusal(true, &Err(ENOMEM)));
        assert!(!untouched_refusal(true, &Err(ENOSPC)));
        assert!(!untouched_refusal(false, &Err(EIO)));
        assert!(!untouched_refusal(false, &Err(EINVAL)));
        assert!(!untouched_refusal(false, &Ok(())));
    }

    #[test]
    fn nothing_queued_and_restarted_leaves_outputs_untouched() {
        for error in [ERESTARTSYS, EAGAIN, ENOMEM, ENOSPC] {
            assert!(untouched(false, &Err(error)));
            assert!(!untouched(true, &Err(error)));
        }
        assert!(!untouched(false, &Err(EIO)));
        assert!(!untouched(false, &Err(EBUSY)));
        assert!(!untouched(false, &Ok(())));
    }

    #[test]
    fn enomem_and_enospc_after_publication_become_eio() {
        assert_eq!(submit_result(true, Err(ENOMEM)), Err(EIO));
        assert_eq!(submit_result(true, Err(ENOSPC)), Err(EIO));
        // A restart after publication would queue the published commands again.
        assert_eq!(submit_result(true, Err(ERESTARTSYS)), Err(EIO));
        assert_eq!(submit_result(true, Err(EAGAIN)), Err(EIO));
        // Before publication they keep their meaning: nothing changed.
        assert_eq!(submit_result(false, Err(ENOMEM)), Err(ENOMEM));
        assert_eq!(submit_result(false, Err(ENOSPC)), Err(ENOSPC));
        assert_eq!(submit_result(false, Err(ERESTARTSYS)), Err(ERESTARTSYS));
        assert_eq!(submit_result(false, Err(EAGAIN)), Err(EAGAIN));
        // Other results are never rewritten.
        assert_eq!(submit_result(true, Err(EINVAL)), Err(EINVAL));
        assert_eq!(submit_result(true, Ok(())), Ok(()));
    }

    #[test]
    fn maximum_submission_keeps_all_members_and_enqueue_guard() {
        let aggregate = aggregate(&contexts());
        let source = aggregate.source().clone();
        let mut members: [Option<Member>; crate::file::MAX_COMMANDS_PER_SUBMISSION as usize] =
            core::array::from_fn(|_| Some(aggregate.member()));
        assert_eq!(source.remaining.load(Ordering::Acquire), 65);
        assert_eq!(source.owners.load(Ordering::Acquire), 65);
        aggregate.finish_enqueue(Ok(()));
        for member in &members {
            assert_eq!(super::super::job::fence_status(&aggregate.fence()), 0);
            member.as_ref().unwrap().complete(Ok(()));
        }
        assert!(super::super::job::fence_status(&aggregate.fence()) > 0);
        assert_eq!(source.remaining.load(Ordering::Acquire), 0);
        for member in &mut members {
            drop(member.take());
        }
        assert_eq!(source.owners.load(Ordering::Acquire), 0);
    }

    #[test]
    fn published_export_coalesce_key_tracks_epoch_qid_and_invalidation() {
        use crate::g17::fw::kick::{KickDependency, KickTimestamp};
        use crate::g17::sync_input::{coalesce_source, Chain, Coalesce, Source, Sources};

        let contexts = contexts();
        let a = aggregate(&contexts);
        let b = aggregate(&contexts);
        let c = aggregate(&contexts);
        let readers = Arc::new(AtomicU32::new(0), GFP_KERNEL).unwrap();
        let dep_q5_1 = KickDependency::new(5, KickTimestamp::new(10).unwrap()).unwrap();
        let dep_q5_2 = KickDependency::new(5, KickTimestamp::new(11).unwrap()).unwrap();
        let dep_q6_1 = KickDependency::new(6, KickTimestamp::new(12).unwrap()).unwrap();

        // Unpublished submissions expose no coalesce key.
        assert_eq!(a.source().published_order_key(), None);

        // Simulate published snapshots (set_published requires state.work.is_some() in production;
        // test the atomic publication contract directly here without a GPU Context).
        let publish_direct = |sub: &Submission, epoch: u64, seq: u64, dep: KickDependency| {
            let tag = Submission::encode_epoch(epoch);
            let order = Submission::encode_order(dep.qid(), seq);
            sub.state.lock().published = Some(PublishedSource {
                epoch,
                published: seq,
                dependency: dep,
                stamp_va: 0x1000,
                execution_share: 1,
                readers: readers.clone(),
                render: false,
            });
            sub.published_order.store(order, Ordering::Relaxed);
            sub.published_epoch.store(tag, Ordering::Release);
        };

        publish_direct(a.source(), 7, 100, dep_q5_1);
        publish_direct(b.source(), 7, 101, dep_q5_2);
        publish_direct(c.source(), 7, 102, dep_q6_1);

        let (ka, sa) = a.source().published_order_key().unwrap();
        let (kb, sb) = b.source().published_order_key().unwrap();
        let (kc, sc) = c.source().published_order_key().unwrap();
        assert_eq!(ka, kb);
        assert!(sb > sa);
        assert_ne!(ka, kc);
        assert_eq!(a.source().published_order_key_for(7), Some((ka, sa)));
        assert_eq!(a.source().published_order_key_for(8), None);

        // Distinct-context ExportFences are all preserved by collect_coalesced() so
        // Backend::input_sources() retains error dependencies for every earlier export.
        let merged = super::super::sync_input::merge(&[a.fence(), b.fence(), c.fence()]).unwrap();
        let leaves = super::super::sync_input::collect_coalesced(&merged).unwrap();
        assert_eq!(leaves.len(), 3);

        // Coalescing two same-(epoch, qid) exports keeps only the newest wait source while
        // retaining the earlier submission in coalesced_errors (both arrival orders).
        let build_sources = |order: [&Aggregate; 3]| -> Arc<Sources> {
            let mut wait_sources: KVec<Source> = KVec::new();
            let mut keys: KVec<Option<(u64, u64)>> = KVec::new();
            let mut coalesced_errors: KVec<Arc<Submission>> = KVec::new();
            for agg in order {
                let sub = agg.source().clone();
                let key = sub.published_order_key_for(7);
                let _ = coalesce_source(
                    &mut wait_sources,
                    &mut keys,
                    &mut coalesced_errors,
                    sub,
                    key,
                )
                .unwrap();
            }
            assert_eq!(wait_sources.len(), 2);
            assert!(wait_sources.iter().any(|s| Arc::ptr_eq(&s.submission, b.source())));
            assert!(wait_sources.iter().any(|s| Arc::ptr_eq(&s.submission, c.source())));
            assert_eq!(coalesced_errors.len(), 1);
            assert!(Arc::ptr_eq(&coalesced_errors[0], a.source()));
            Sources::new(KVec::new(), wait_sources, coalesced_errors, KVec::new(), Chain::new()).unwrap()
        };
        let consumer_fwd = build_sources([&a, &b, &c]);
        let consumer_rev = build_sources([&b, &a, &c]);
        assert!(consumer_fwd.check().is_ok());
        assert!(consumer_rev.check().is_ok());

        // Duplicate leaf after coalescing is recognized cleanly without duplicating error entries.
        {
            let mut wait_sources: KVec<Source> = KVec::new();
            let mut keys: KVec<Option<(u64, u64)>> = KVec::new();
            let mut coalesced_errors: KVec<Arc<Submission>> = KVec::new();
            assert!(matches!(
                coalesce_source(
                    &mut wait_sources,
                    &mut keys,
                    &mut coalesced_errors,
                    b.source().clone(),
                    Some((kb, sb)),
                ),
                Ok(Coalesce::Insert)
            ));
            assert!(matches!(
                coalesce_source(
                    &mut wait_sources,
                    &mut keys,
                    &mut coalesced_errors,
                    a.source().clone(),
                    Some((ka, sa)),
                ),
                Ok(Coalesce::Coalesced)
            ));
            assert!(matches!(
                coalesce_source(
                    &mut wait_sources,
                    &mut keys,
                    &mut coalesced_errors,
                    a.source().clone(),
                    Some((ka, sa)),
                ),
                Ok(Coalesce::Duplicate)
            ));
            assert_eq!(coalesced_errors.len(), 1);
        }

        // Late error after collection: retained later export `b` (and `c`) complete cleanly,
        // while earlier coalesced export `a` fails later. Consumer check MUST observe the error.
        b.finish_enqueue(Ok(()));
        c.finish_enqueue(Ok(()));
        assert_eq!(b.source().source_status(), Ok(true));
        assert_eq!(c.source().source_status(), Ok(true));
        assert!(consumer_fwd.check().is_ok());
        assert!(consumer_rev.check().is_ok());

        a.finish_enqueue(Err(EIO));
        assert_eq!(a.source().published_order_key(), None);
        assert_eq!(
            consumer_fwd.check(),
            Err(crate::g17::dependency::PRODUCER_FAILED)
        );
        assert_eq!(
            consumer_rev.check(),
            Err(crate::g17::dependency::PRODUCER_FAILED)
        );

        b.source().clear_published();
        assert_eq!(b.source().published_order_key(), None);
    }

    #[test]
    fn lockless_fence_status_tracks_unsignaled_success_and_error() {
        let contexts = contexts();
        let ok_fence = independent(&contexts).unwrap();
        let ok_handle = Fence::from_fence(&ok_fence);
        assert_eq!(super::super::job::fence_status(&ok_handle), 0);
        ok_fence.signal();
        assert_eq!(super::super::job::fence_status(&ok_handle), 1);

        let err_fence = independent(&contexts).unwrap();
        let err_handle = Fence::from_fence(&err_fence);
        assert_eq!(super::super::job::fence_status(&err_handle), 0);
        err_fence.set_error(EIO);
        err_fence.signal();
        assert_eq!(super::super::job::fence_status(&err_handle), EIO.to_errno());
    }

    #[cfg(CONFIG_KUNIT = "y")]
    fn timeline_item(syncobj: kernel::drm::syncobj::SyncObj, point: u64) -> Result<SyncItem> {
        Ok(SyncItem {
            syncobj,
            fence: None,
            chain_fence: Some(kernel::dma_fence::FenceChain::new()?),
            timeline_value: point,
            cumulative: None,
            timeline: true,
        })
    }

    #[cfg(CONFIG_KUNIT = "y")]
    fn cumulative_item(syncobj: kernel::drm::syncobj::SyncObj, point: u64) -> SyncItem {
        SyncItem {
            syncobj,
            fence: None,
            chain_fence: None,
            timeline_value: point,
            cumulative: None,
            timeline: true,
        }
    }

    #[test]
    fn a_restart_before_the_first_command_leaves_outputs_untouched() -> Result {
        let contexts = contexts();
        let allocation_failure = allocation_failure(&contexts)?;
        // A binary syncobj with a completed fence, and timelines at point 1.
        let binary = kernel::drm::syncobj::SyncObj::new_kunit()?;
        let previous = independent(&contexts)?;
        binary.replace_fence(Some(&Fence::from_fence(&previous)));
        previous.signal();
        let timeline = kernel::drm::syncobj::SyncObj::new_kunit()?;
        let anchor = kernel::drm::syncobj::SyncObj::new_kunit()?;
        for syncobj in [&timeline, &anchor] {
            let point1 = independent(&contexts)?;
            syncobj.add_point(kernel::dma_fence::FenceChain::new()?, &Fence::from_fence(&point1), 1);
            point1.signal();
        }
        let cumulative = || -> Result<KVVec<SyncItem>> {
            let mut syncs = KVVec::with_capacity(3, GFP_KERNEL)?;
            syncs.push(cumulative_item(anchor.clone(), 2), GFP_KERNEL)?;
            syncs.push(timeline_item(timeline.clone(), 2)?, GFP_KERNEL)?;
            let bundle = super::super::sync_output::SignalBundle::new(&syncs, 0)?;
            syncs[0].cumulative = Some(bundle);
            Ok(syncs)
        };
        let mut syncs = KVVec::with_capacity(2, GFP_KERNEL)?;
        syncs.push(SyncItem { syncobj: binary.clone(), fence: None, chain_fence: None, timeline_value: 0,
            cumulative: None, timeline: false }, GFP_KERNEL)?;
        syncs.push(timeline_item(timeline.clone(), 2)?, GFP_KERNEL)?;
        // The submission's fence is prepared before the first command, whose compute provisioning
        // is interrupted: SUBMIT's install gate (queue/mod.rs) keeps the outputs as they were.
        for (syncs, error) in [(syncs, ERESTARTSYS), (cumulative()?, ERESTARTSYS), (cumulative()?, EAGAIN)] {
            let mut outputs = Outputs::new(&contexts, syncs, 0, &allocation_failure)?;
            let aggregate = outputs.publish_with(None, false, false)?;
            if !untouched(false, &Err(error)) {
                outputs.install();
            }
            let result = submit_result(outputs.published(), Err(error));
            assert_eq!(result, Err(error));
            outputs.set_result(result);
            drop(outputs);
            drop(aggregate);
        }
        let kept = binary.fence_get().unwrap();
        assert_eq!(kept.raw(), Fence::from_fence(&previous).raw());
        assert_eq!(timeline.fence_get().unwrap().chain_find_seqno(2).err(), Some(EINVAL));
        assert_eq!(anchor.fence_get().unwrap().chain_find_seqno(2).err(), Some(EINVAL));
        // The restarted SUBMIT publishes point 2 once, chained on point 1, without error.
        let mut retry = Outputs::new(&contexts, cumulative()?, 0, &allocation_failure)?;
        let aggregate = retry.publish_with(None, false, false)?;
        let member = aggregate.member();
        retry.install();
        retry.set_result(Ok(()));
        drop(retry);
        member.complete(Ok(()));
        drop(member);
        for syncobj in [&anchor, &timeline] {
            let point2 = syncobj.fence_get().unwrap().chain_find_seqno(2)?.unwrap();
            assert!(super::super::job::fence_status(&point2) > 0);
        }
        Ok(())
    }

    #[test]
    fn a_failed_admission_wait_fails_the_resolved_outputs() -> Result {
        let contexts = contexts();
        let allocation_failure = allocation_failure(&contexts)?;
        let binary = |syncobj: kernel::drm::syncobj::SyncObj| SyncItem {
            fence: None,
            syncobj,
            chain_fence: None,
            timeline_value: 0,
            cumulative: None,
            timeline: false,
        };
        let timeline = kernel::drm::syncobj::SyncObj::new_kunit()?;
        // A failed VM (EIO), or a destroyed queue or closed client (ENOENT): a binary output
        // carries the error, and a timeline output gets its point instead of a waiter waiting for
        // one that never comes.
        for (point, error) in [(1, EIO), (2, ENOENT)] {
            let out = kernel::drm::syncobj::SyncObj::new_kunit()?;
            let mut syncs = KVVec::with_capacity(2, GFP_KERNEL)?;
            syncs.push(binary(out.clone()), GFP_KERNEL)?;
            syncs.push(timeline_item(timeline.clone(), point)?, GFP_KERNEL)?;
            fail_unsubmitted(&contexts, syncs, 0, &allocation_failure, error);
            let fence = out.fence_get().unwrap();
            assert_eq!(super::super::job::fence_status(&fence), error.to_errno());
            let fence = timeline.fence_get().unwrap().chain_find_seqno(point)?.unwrap();
            assert!(super::super::job::fence_status(&fence) != 0);
        }
        // No fresh error fence to be had (its allocation fails): the queue's preallocated
        // failure fence still reaches both outputs.
        let out = kernel::drm::syncobj::SyncObj::new_kunit()?;
        let mut syncs = KVVec::with_capacity(2, GFP_KERNEL)?;
        syncs.push(binary(out.clone()), GFP_KERNEL)?;
        syncs.push(timeline_item(timeline.clone(), 3)?, GFP_KERNEL)?;
        fail_resolved(Err(ENOMEM), syncs, 0, &allocation_failure);
        assert_eq!(out.fence_get().unwrap().raw(), allocation_failure.raw());
        let fence = timeline.fence_get().unwrap().chain_find_seqno(3)?.unwrap();
        assert!(super::super::job::fence_status(&fence) != 0);
        // An interrupted wait, or one to retry, leaves the outputs for the restarted ioctl.
        for (point, error) in [(4, ERESTARTSYS), (5, EAGAIN)] {
            let out = kernel::drm::syncobj::SyncObj::new_kunit()?;
            let mut syncs = KVVec::with_capacity(2, GFP_KERNEL)?;
            syncs.push(binary(out.clone()), GFP_KERNEL)?;
            syncs.push(timeline_item(timeline.clone(), point)?, GFP_KERNEL)?;
            fail_unsubmitted(&contexts, syncs, 0, &allocation_failure, error);
            assert!(out.fence_get().is_none());
            assert_eq!(timeline.fence_get().unwrap().chain_find_seqno(point).err(), Some(EINVAL));
        }
        Ok(())
    }

    #[test]
    fn full_window_signal_leaves_timeline_untouched_for_restart() -> Result {
        unsafe extern "C" {
            fn asahi_g17_kunit_raise_sigterm();
            fn asahi_g17_kunit_clear_sigterm();
        }
        let contexts = contexts();
        let allocation_failure = allocation_failure(&contexts)?;
        let syncobj = kernel::drm::syncobj::SyncObj::new_kunit()?;
        let point1 = independent(&contexts)?;
        syncobj.add_point(
            kernel::dma_fence::FenceChain::new()?,
            &Fence::from_fence(&point1),
            1,
        );
        point1.signal();

        let mut window = super::super::context::TestOrderWindow::new_full()?;
        let mut syncs = KVVec::with_capacity(1, GFP_KERNEL)?;
        syncs.push(timeline_item(syncobj.clone(), 2)?, GFP_KERNEL)?;
        let mut outputs = Outputs::new(&contexts, syncs, 0, &allocation_failure)?;

        // SAFETY: Test-only KUnit helper raises SIGTERM on the current test kthread
        // and clears it immediately after `assign()` observes `-ERESTARTSYS`.
        unsafe { asahi_g17_kunit_raise_sigterm() };
        let wait_result = window.assign();
        // SAFETY: Always flush and disallow SIGTERM before leaving the test thread.
        unsafe { asahi_g17_kunit_clear_sigterm() };
        assert_eq!(wait_result, Err(ERESTARTSYS));

        outputs.set_result(Err(ERESTARTSYS));
        assert!(outputs.output_fence().is_none());
        drop(outputs);

        // A timeline waiter for point 2 must not observe an error fence after -ERESTARTSYS.
        let head = syncobj.fence_get().unwrap();
        assert_eq!(head.chain_find_seqno(2).err(), Some(EINVAL));
        let p1 = syncobj.fence_get().unwrap().chain_find_seqno(1)?.unwrap();
        assert!(super::super::job::fence_status(&p1) > 0);

        // Cumulative SignalBundle outputs must likewise stay untouched on -ERESTARTSYS.
        let anchor = kernel::drm::syncobj::SyncObj::new_kunit()?;
        let p1_anchor = independent(&contexts)?;
        anchor.add_point(
            kernel::dma_fence::FenceChain::new()?,
            &Fence::from_fence(&p1_anchor),
            1,
        );
        p1_anchor.signal();
        let mut cum_syncs = KVVec::with_capacity(2, GFP_KERNEL)?;
        cum_syncs.push(cumulative_item(anchor.clone(), 2), GFP_KERNEL)?;
        cum_syncs.push(timeline_item(syncobj.clone(), 2)?, GFP_KERNEL)?;
        let bundle = super::super::sync_output::SignalBundle::new(&cum_syncs, 0)?;
        cum_syncs[0].cumulative = Some(bundle);
        let mut cum_outputs = Outputs::new(&contexts, cum_syncs, 0, &allocation_failure)?;
        cum_outputs.set_result(Err(ERESTARTSYS));
        assert!(cum_outputs.output_fence().is_none());
        drop(cum_outputs);
        assert_eq!(anchor.fence_get().unwrap().chain_find_seqno(2).err(), Some(EINVAL));
        assert_eq!(syncobj.fence_get().unwrap().chain_find_seqno(2).err(), Some(EINVAL));

        // Simulate kernel ioctl restart once the oldest ordinal moves: point 2 is
        // published exactly once and a timeline waiter sees it transition pending -> done.
        assert!(window.leave_oldest());
        let restarted_ordinal = window.assign()?;
        assert_eq!(restarted_ordinal, super::super::context::ORDER_WINDOW);

        let mut restart_syncs = KVVec::with_capacity(1, GFP_KERNEL)?;
        restart_syncs.push(timeline_item(syncobj.clone(), 2)?, GFP_KERNEL)?;
        let mut restart_outputs = Outputs::new(&contexts, restart_syncs, 0, &allocation_failure)?;
        let aggregate = restart_outputs.publish_with(None, false, false)?;
        let member = aggregate.member();
        // Queue::submit() installs the outputs once the first command is queued.
        restart_outputs.install();
        let point2 = syncobj.fence_get().unwrap().chain_find_seqno(2)?.unwrap();
        assert_eq!(super::super::job::fence_status(&point2), 0);
        // SAFETY: `point2` owns a live dma_fence reference for this zero-timeout poll.
        assert_eq!(unsafe { bindings::dma_fence_wait_timeout(point2.raw(), false, 0) }, 0);

        restart_outputs.set_result(Ok(()));
        drop(restart_outputs);
        assert_eq!(super::super::job::fence_status(&point2), 0);
        member.complete(Ok(()));
        assert!(super::super::job::fence_status(&point2) > 0);
        // SAFETY: `point2` owns a live dma_fence reference for this zero-timeout poll.
        assert!(unsafe { bindings::dma_fence_wait_timeout(point2.raw(), false, 0) } > 0);
        drop(member);

        // Non-ERESTARTSYS failures (e.g. full-window timeout -> -EBUSY) still publish
        // an error fence.
        let mut fail_syncs = KVVec::with_capacity(1, GFP_KERNEL)?;
        fail_syncs.push(timeline_item(syncobj.clone(), 3)?, GFP_KERNEL)?;
        let mut fail_outputs = Outputs::new(&contexts, fail_syncs, 0, &allocation_failure)?;
        fail_outputs.set_result(Err(EBUSY));
        let fail_fence = fail_outputs.output_fence().unwrap();
        drop(fail_outputs);
        let point3 = syncobj.fence_get().unwrap().chain_find_seqno(3)?.unwrap();
        assert!(super::super::job::fence_status(&point3) > 0);
        assert_eq!(super::super::job::fence_status(&fail_fence), EBUSY.to_errno());
        Ok(())
    }

    #[test]
    fn unpublished_eagain_leaves_outputs_untouched_for_the_retry() -> Result {
        let contexts = contexts();
        let allocation_failure = allocation_failure(&contexts)?;
        let binary = kernel::drm::syncobj::SyncObj::new_kunit()?;
        let previous = independent(&contexts)?;
        binary.replace_fence(Some(&Fence::from_fence(&previous)));
        previous.signal();
        let timeline = kernel::drm::syncobj::SyncObj::new_kunit()?;
        let anchor = kernel::drm::syncobj::SyncObj::new_kunit()?;
        for syncobj in [&timeline, &anchor] {
            let point1 = independent(&contexts)?;
            syncobj.add_point(kernel::dma_fence::FenceChain::new()?, &Fence::from_fence(&point1), 1);
            point1.signal();
        }
        let binary_item = || SyncItem {
            syncobj: binary.clone(),
            fence: None,
            chain_fence: None,
            timeline_value: 0,
            cumulative: None,
            timeline: false,
        };
        let cumulative = |cumulative: &kernel::drm::syncobj::SyncObj,
                          timeline: &kernel::drm::syncobj::SyncObj|
         -> Result<KVVec<SyncItem>> {
            let mut syncs = KVVec::with_capacity(2, GFP_KERNEL)?;
            syncs.push(cumulative_item(cumulative.clone(), 2), GFP_KERNEL)?;
            syncs.push(timeline_item(timeline.clone(), 2)?, GFP_KERNEL)?;
            let bundle = super::super::sync_output::SignalBundle::new(&syncs, 0)?;
            syncs[0].cumulative = Some(bundle);
            Ok(syncs)
        };

        // A SUBMIT that published nothing returns EAGAIN: binary, timeline, and cumulative
        // outputs stay untouched for libdrm's retry.
        let mut syncs = KVVec::with_capacity(2, GFP_KERNEL)?;
        syncs.push(binary_item(), GFP_KERNEL)?;
        syncs.push(timeline_item(timeline.clone(), 2)?, GFP_KERNEL)?;
        let mut outputs = Outputs::new(&contexts, syncs, 0, &allocation_failure)?;
        outputs.set_result(Err(EAGAIN));
        assert!(outputs.output_fence().is_none());
        drop(outputs);
        let kept = binary.fence_get().unwrap();
        assert_eq!(kept.raw(), Fence::from_fence(&previous).raw());
        assert_eq!(timeline.fence_get().unwrap().chain_find_seqno(2).err(), Some(EINVAL));

        let mut outputs = Outputs::new(&contexts, cumulative(&anchor, &timeline)?, 0, &allocation_failure)?;
        outputs.set_result(Err(EAGAIN));
        assert!(outputs.output_fence().is_none());
        drop(outputs);
        assert_eq!(anchor.fence_get().unwrap().chain_find_seqno(2).err(), Some(EINVAL));
        assert_eq!(timeline.fence_get().unwrap().chain_find_seqno(2).err(), Some(EINVAL));

        // The retry publishes point 2 once, chained on point 1, without error.
        let mut retry = Outputs::new(&contexts, cumulative(&anchor, &timeline)?, 0, &allocation_failure)?;
        let aggregate = retry.publish_with(None, false, false)?;
        let member = aggregate.member();
        retry.install();
        retry.set_result(Ok(()));
        drop(retry);
        member.complete(Ok(()));
        drop(member);
        for syncobj in [&anchor, &timeline] {
            let point2 = syncobj.fence_get().unwrap().chain_find_seqno(2)?.unwrap();
            assert!(super::super::job::fence_status(&point2) > 0);
        }
        Ok(())
    }

    #[test]
    fn completion_fence_status_reports_pending_success_and_error() -> Result {
        unsafe extern "C" {
            fn asahi_g17_completion_fence_status(fence: *mut bindings::dma_fence) -> i32;
        }
        let contexts = contexts();
        let ok = independent(&contexts)?;
        // SAFETY: `ok` owns a live dma_fence throughout these status reads.
        assert_eq!(unsafe { asahi_g17_completion_fence_status(ok.raw()) }, 0);
        ok.signal();
        // SAFETY: As above.
        assert_eq!(unsafe { asahi_g17_completion_fence_status(ok.raw()) }, 1);

        let err = independent(&contexts)?;
        err.set_error(EIO);
        err.signal();
        // SAFETY: `err` owns a live dma_fence throughout this status read.
        assert_eq!(
            unsafe { asahi_g17_completion_fence_status(err.raw()) },
            EIO.to_errno()
        );
        Ok(())
    }

    #[test]
    fn cumulative_scope_skips_signaled_healthy_prior_but_retains_failed_prior() -> Result {
        unsafe extern "C" {
            fn asahi_g17_is_scope(fence: *mut bindings::dma_fence) -> bool;
            fn asahi_g17_scope_children(
                fence: *mut bindings::dma_fence,
                children: *mut *mut bindings::dma_fence,
            ) -> u32;
        }
        let binary_item = |syncobj: kernel::drm::syncobj::SyncObj| SyncItem {
            fence: None,
            syncobj,
            chain_fence: None,
            timeline_value: 0,
            cumulative: None,
            timeline: false,
        };
        let contexts = contexts();
        let anchor = kernel::drm::syncobj::SyncObj::new_kunit()?;
        let out = kernel::drm::syncobj::SyncObj::new_kunit()?;

        // First cumulative submit at point 1 -> signals healthy.
        let s1 = independent(&contexts)?;
        let items1 = [cumulative_item(anchor.clone(), 1), binary_item(out.clone())];
        let mut b1 = super::super::sync_output::SignalBundle::new(&items1, 0)?;
        b1.prepare(&Fence::from_fence(&s1), true)?;
        b1.commit();
        let scope1 = out.fence_get().unwrap();
        // SAFETY: `scope1` owns a live dma_fence reference.
        assert!(unsafe { asahi_g17_is_scope(scope1.raw()) });
        // SAFETY: `scope1.raw()` is a live dma_fence; `context` is immutable after init.
        let scope1_ctx = unsafe { (*scope1.raw()).context };
        s1.signal();
        assert!(super::super::job::fence_status(&scope1) > 0);

        // Second cumulative submit at point 2 after healthy prior: drops prior child
        // while keeping the prior scope's fence context.
        let s2 = independent(&contexts)?;
        let items2 = [cumulative_item(anchor.clone(), 2), binary_item(out.clone())];
        let mut b2 = super::super::sync_output::SignalBundle::new(&items2, 0)?;
        b2.prepare(&Fence::from_fence(&s2), true)?;
        b2.commit();
        let scope2 = out.fence_get().unwrap();
        // SAFETY: `scope2` owns a live dma_fence reference.
        assert!(unsafe { asahi_g17_is_scope(scope2.raw()) });
        // SAFETY: `scope2.raw()` is a live dma_fence; `context` is immutable after init.
        assert_eq!(unsafe { (*scope2.raw()).context }, scope1_ctx);
        let mut children = [core::ptr::null_mut(); 2];
        // SAFETY: `scope2` is a verified live scope fence; release returned child refs.
        let count = unsafe { asahi_g17_scope_children(scope2.raw(), children.as_mut_ptr()) };
        for child in children.into_iter().take(count as usize) {
            // SAFETY: Returned reference from `asahi_g17_scope_children`.
            unsafe { bindings::dma_fence_put(child) };
        }
        assert_eq!(count, 1);

        // Fail point 2 -> point 3 must retain the failed prior scope so error visibility
        // and propagation stay intact while point 3's own submission is still pending.
        s2.set_error(EIO);
        s2.signal();
        assert_eq!(super::super::job::fence_status(&scope2), EIO.to_errno());

        let s3 = independent(&contexts)?;
        let items3 = [cumulative_item(anchor.clone(), 3), binary_item(out.clone())];
        let mut b3 = super::super::sync_output::SignalBundle::new(&items3, 0)?;
        b3.prepare(&Fence::from_fence(&s3), true)?;
        b3.commit();
        let scope3 = out.fence_get().unwrap();
        // SAFETY: `scope3` owns a live dma_fence reference.
        assert!(unsafe { asahi_g17_is_scope(scope3.raw()) });
        // SAFETY: `scope3.raw()` is a live dma_fence; `context` is immutable after init.
        assert_eq!(unsafe { (*scope3.raw()).context }, scope1_ctx);
        let mut children = [core::ptr::null_mut(); 2];
        // SAFETY: `scope3` is a verified live scope fence; release returned child refs.
        let count = unsafe { asahi_g17_scope_children(scope3.raw(), children.as_mut_ptr()) };
        for child in children.into_iter().take(count as usize) {
            // SAFETY: Returned reference from `asahi_g17_scope_children`.
            unsafe { bindings::dma_fence_put(child) };
        }
        assert_eq!(count, 2);

        s3.signal();
        assert_eq!(super::super::job::fence_status(&scope3), EIO.to_errno());
        Ok(())
    }

    #[test]
    fn bound_cumulative_chain_short_circuits_and_foreign_chain_falls_back() -> Result {
        unsafe extern "C" {
            fn asahi_g17_scope_for_chain(fence: *mut bindings::dma_fence) -> *mut bindings::dma_fence;
        }
        let binary_item = |syncobj: kernel::drm::syncobj::SyncObj| SyncItem {
            fence: None,
            syncobj,
            chain_fence: None,
            timeline_value: 0,
            cumulative: None,
            timeline: false,
        };
        let contexts = contexts();
        let anchor = kernel::drm::syncobj::SyncObj::new_kunit()?;
        let out = kernel::drm::syncobj::SyncObj::new_kunit()?;

        // First cumulative submit on an empty anchor binds cleanly.
        let s1 = independent(&contexts)?;
        let items1 = [cumulative_item(anchor.clone(), 1), binary_item(out.clone())];
        let mut b1 = super::super::sync_output::SignalBundle::new(&items1, 0)?;
        b1.prepare(&Fence::from_fence(&s1), true)?;
        b1.commit();
        let chain1 = anchor.fence_get().unwrap();
        let scope1 = out.fence_get().unwrap();
        // SAFETY: `chain1` owns a live dma_fence reference.
        assert_eq!(unsafe { asahi_g17_scope_for_chain(chain1.raw()) }, scope1.raw());
        assert_eq!(super::super::job::fence_status(&chain1), 0);

        // Second cumulative submit while point 1 is still pending also binds and
        // collects both active leaves via the bound scope without walking the chain.
        let s2 = independent(&contexts)?;
        let items2 = [cumulative_item(anchor.clone(), 2), binary_item(out.clone())];
        let mut b2 = super::super::sync_output::SignalBundle::new(&items2, 0)?;
        b2.prepare(&Fence::from_fence(&s2), true)?;
        b2.commit();
        let chain2 = anchor.fence_get().unwrap();
        let scope2 = out.fence_get().unwrap();
        // SAFETY: `chain2` owns a live dma_fence reference.
        assert_eq!(unsafe { asahi_g17_scope_for_chain(chain2.raw()) }, scope2.raw());
        assert_eq!(super::super::job::fence_status(&chain2), 0);

        let leaves = super::super::sync_input::collect_coalesced(&chain2).unwrap();
        assert_eq!(leaves.len(), 2);

        // Propagated error from point 1 is visible through `chain2` and `scope2`.
        s1.set_error(EIO);
        s1.signal();
        assert_eq!(super::super::job::fence_status(&chain1), EIO.to_errno());
        assert_eq!(super::super::job::fence_status(&chain2), 0);
        s2.signal();
        assert_eq!(super::super::job::fence_status(&scope2), EIO.to_errno());
        let err_leaves = super::super::sync_input::collect_coalesced(&chain2).unwrap();
        assert!(err_leaves.iter().any(|leaf| leaf.status == EIO.to_errno()));

        // Signaled-stub initialized timeline (e.g. DRM_SYNCOBJ_CREATE_SIGNALED)
        // must still bind on submit 1 and preserve cumulative short-circuiting.
        let stub_anchor = kernel::drm::syncobj::SyncObj::new_kunit()?;
        let stub = independent(&contexts)?;
        stub.signal();
        stub_anchor.replace_fence(Some(&Fence::from_fence(&stub)));
        let stub_out = kernel::drm::syncobj::SyncObj::new_kunit()?;
        let s4 = independent(&contexts)?;
        let items4 = [cumulative_item(stub_anchor.clone(), 1), binary_item(stub_out.clone())];
        let mut b4 = super::super::sync_output::SignalBundle::new(&items4, 0)?;
        b4.prepare(&Fence::from_fence(&s4), true)?;
        b4.commit();
        let stub_chain1 = stub_anchor.fence_get().unwrap();
        let stub_scope1 = stub_out.fence_get().unwrap();
        // SAFETY: `stub_chain1` owns a live dma_fence reference.
        assert_eq!(
            unsafe { asahi_g17_scope_for_chain(stub_chain1.raw()) },
            stub_scope1.raw()
        );
        let s5 = independent(&contexts)?;
        let items5 = [cumulative_item(stub_anchor.clone(), 2), binary_item(stub_out.clone())];
        let mut b5 = super::super::sync_output::SignalBundle::new(&items5, 0)?;
        b5.prepare(&Fence::from_fence(&s5), true)?;
        b5.commit();
        let stub_chain2 = stub_anchor.fence_get().unwrap();
        let stub_scope2 = stub_out.fence_get().unwrap();
        // SAFETY: `stub_chain2` owns a live dma_fence reference.
        assert_eq!(
            unsafe { asahi_g17_scope_for_chain(stub_chain2.raw()) },
            stub_scope2.raw()
        );
        let stub_leaves = super::super::sync_input::collect_coalesced(&stub_chain2).unwrap();
        assert_eq!(stub_leaves.len(), 2);
        s4.signal();
        s5.signal();
        assert_eq!(super::super::job::fence_status(&stub_chain2), 1);

        // Foreign boundary: a pre-existing foreign fence must NOT bind as
        // chain-covering so standard chain unwrapping still walks the chain and
        // observes errors from the foreign boundary.
        let foreign_anchor = kernel::drm::syncobj::SyncObj::new_kunit()?;
        let foreign = independent(&contexts)?;
        foreign_anchor.add_point(
            kernel::dma_fence::FenceChain::new()?,
            &Fence::from_fence(&foreign),
            1,
        );
        let s3 = independent(&contexts)?;
        let items3 = [cumulative_item(foreign_anchor.clone(), 2)];
        let mut b3 = super::super::sync_output::SignalBundle::new(&items3, 0)?;
        b3.prepare(&Fence::from_fence(&s3), true)?;
        b3.commit();
        let foreign_chain = foreign_anchor.fence_get().unwrap();
        // SAFETY: `foreign_chain` owns a live dma_fence reference.
        assert!(unsafe { asahi_g17_scope_for_chain(foreign_chain.raw()) }.is_null());
        foreign.set_error(EIO);
        foreign.signal();
        s3.signal();
        let fleaves = super::super::sync_input::collect_coalesced(&foreign_chain).unwrap();
        assert!(fleaves.iter().any(|leaf| leaf.status == EIO.to_errno()));
        Ok(())
    }

    #[test]
    fn forked_timeline_chain_never_short_circuits_bound_scope() -> Result {
        unsafe extern "C" {
            fn asahi_g17_scope_for_chain(fence: *mut bindings::dma_fence) -> *mut bindings::dma_fence;
        }
        let binary_item = |syncobj: kernel::drm::syncobj::SyncObj| SyncItem {
            fence: None,
            syncobj,
            chain_fence: None,
            timeline_value: 0,
            cumulative: None,
            timeline: false,
        };
        let contexts = contexts();
        let anchor = kernel::drm::syncobj::SyncObj::new_kunit()?;
        let other = kernel::drm::syncobj::SyncObj::new_kunit()?;
        let out = kernel::drm::syncobj::SyncObj::new_kunit()?;

        // Step 1 & 2: two pending cumulative submits on `anchor@1` and `anchor@2`.
        let s1 = independent(&contexts)?;
        let items1 = [cumulative_item(anchor.clone(), 1)];
        let mut b1 = super::super::sync_output::SignalBundle::new(&items1, 0)?;
        b1.prepare(&Fence::from_fence(&s1), true)?;
        b1.commit();

        let s2 = independent(&contexts)?;
        let items2 = [cumulative_item(anchor.clone(), 2)];
        let mut b2 = super::super::sync_output::SignalBundle::new(&items2, 0)?;
        b2.prepare(&Fence::from_fence(&s2), true)?;
        b2.commit();
        let chain2 = anchor.fence_get().unwrap();

        // Step 3 & 4: fork `chain2` onto `other` (point-0 transfer) and insert
        // a foreign fence at `other@3`, inheriting `chain2`'s context.
        other.replace_fence(Some(&chain2));
        let foreign = independent(&contexts)?;
        other.add_point(
            kernel::dma_fence::FenceChain::new()?,
            &Fence::from_fence(&foreign),
            3,
        );
        let chain_other3 = other.fence_get().unwrap();
        // SAFETY: Both fences are owned live references; context/seqno are immutable.
        assert_eq!(unsafe { (*chain_other3.raw()).context }, unsafe {
            (*chain2.raw()).context
        });

        // Step 5: submit 3 exports the same `scope4` to `anchor@4` (cumulative)
        // and `other@4` (timeline), giving both chains identical (context, seqno).
        let s3 = independent(&contexts)?;
        let items3 = [
            cumulative_item(anchor.clone(), 4),
            timeline_item(other.clone(), 4)?,
            binary_item(out.clone()),
        ];
        let mut b3 = super::super::sync_output::SignalBundle::new(&items3, 0)?;
        b3.prepare(&Fence::from_fence(&s3), true)?;
        b3.commit();
        let chain4_anchor = anchor.fence_get().unwrap();
        let chain4_other = other.fence_get().unwrap();
        let scope4 = out.fence_get().unwrap();

        // SAFETY: Owned live references; context/seqno are immutable after init.
        assert_eq!(unsafe { (*chain4_other.raw()).context }, unsafe {
            (*chain4_anchor.raw()).context
        });
        // SAFETY: As above.
        assert_eq!(unsafe { (*chain4_other.raw()).seqno }, 4);
        // Anchor matches its bound cumulative scope; forked `other@4` must NOT.
        // SAFETY: Both chains are owned live references.
        assert_eq!(
            unsafe { asahi_g17_scope_for_chain(chain4_anchor.raw()) },
            scope4.raw()
        );
        // SAFETY: As above.
        assert!(unsafe { asahi_g17_scope_for_chain(chain4_other.raw()) }.is_null());

        let pending_leaves = super::super::sync_input::collect_coalesced(&chain4_other).unwrap();
        assert!(pending_leaves.iter().any(|leaf| leaf.fence == foreign.raw()));

        // Signal `s1..s3` cleanly while `foreign` stays pending: `other@4` must
        // stay unsignaled and still collect `foreign`.
        s1.signal();
        s2.signal();
        s3.signal();
        assert_eq!(super::super::job::fence_status(&scope4), 1);
        assert_eq!(super::super::job::fence_status(&chain4_other), 0);
        let still_pending = super::super::sync_input::collect_coalesced(&chain4_other).unwrap();
        assert_eq!(still_pending.len(), 1);
        assert_eq!(still_pending[0].fence, foreign.raw());
        assert_eq!(still_pending[0].status, 0);

        // Submit 4 on `other@5` while `foreign` is still pending must not
        // short-circuit past `foreign` even after `s4` completes cleanly.
        let out5 = kernel::drm::syncobj::SyncObj::new_kunit()?;
        let s4 = independent(&contexts)?;
        let items4 = [cumulative_item(other.clone(), 5), binary_item(out5.clone())];
        let mut b4 = super::super::sync_output::SignalBundle::new(&items4, 0)?;
        b4.prepare(&Fence::from_fence(&s4), true)?;
        b4.commit();
        let chain5_other = other.fence_get().unwrap();
        let scope5 = out5.fence_get().unwrap();
        // SAFETY: `chain5_other` owns a live dma_fence reference.
        assert!(unsafe { asahi_g17_scope_for_chain(chain5_other.raw()) }.is_null());
        s4.signal();
        assert_eq!(super::super::job::fence_status(&scope5), 0);
        let pending5 = super::super::sync_input::collect_coalesced(&chain5_other).unwrap();
        assert!(
            pending5
                .iter()
                .any(|leaf| leaf.fence == foreign.raw() && leaf.status == 0)
        );

        // Failing `foreign` with -EIO must propagate -EIO to `scope5` and
        // `other@5` rather than letting `scope5` signal cleanly.
        foreign.set_error(EIO);
        foreign.signal();
        // SAFETY: `scope5` owns a live dma_fence reference; all children are signaled.
        assert!(unsafe { bindings::dma_fence_wait_timeout(scope5.raw(), false, bindings::HZ as isize) } > 0);
        assert_eq!(super::super::job::fence_status(&scope5), EIO.to_errno());
        let err_leaves5 = super::super::sync_input::collect_coalesced(&chain5_other).unwrap();
        assert!(
            err_leaves5
                .iter()
                .any(|leaf| leaf.fence == scope5.raw() && leaf.status == EIO.to_errno())
        );
        Ok(())
    }

    #[test]
    fn inline_fences_inline_spill_clear_and_into_iter_ordering() -> Result {
        let contexts = contexts();
        let mut raw_ids = [core::ptr::null_mut(); 12];
        let mut handles: KVec<Fence> = KVec::with_capacity(12, GFP_KERNEL)?;
        for slot in &mut raw_ids {
            let uf = independent(&contexts)?;
            let f = Fence::from_fence(&uf);
            *slot = f.raw();
            uf.signal();
            handles.push(f, GFP_KERNEL)?;
        }

        // 0..=4 entries stay inline with zero spill allocation.
        let mut inline = InlineFences::<4>::with_capacity(4, GFP_KERNEL_ACCOUNT)?;
        assert!(inline.is_inline());
        for i in 0..4 {
            inline.push(handles[i].clone(), GFP_KERNEL_ACCOUNT)?;
        }
        assert!(inline.is_inline());
        assert_eq!(inline.len(), 4);
        for i in 0..4 {
            assert_eq!(inline[i].raw(), raw_ids[i]);
        }

        // Clearing an inline buffer resets length to 0 and keeps it inline.
        inline.clear();
        assert!(inline.is_empty());
        assert!(inline.is_inline());

        // Growing past 4 spills cleanly to KVVec while preserving exact order.
        for i in 0..12 {
            inline.push(handles[i].clone(), GFP_KERNEL_ACCOUNT)?;
            assert_eq!(inline.is_inline(), i < 4);
        }
        assert_eq!(inline.len(), 12);
        for i in 0..12 {
            assert_eq!(inline[i].raw(), raw_ids[i]);
        }
        let mut yielded = 0usize;
        for f in inline {
            assert_eq!(f.raw(), raw_ids[yielded]);
            yielded += 1;
        }
        assert_eq!(yielded, 12);

        // Pre-sized > 4 starts spilled; early-stopped IntoIterator drops the tail cleanly.
        let mut spilled = InlineFences::<4>::with_capacity(6, GFP_KERNEL_ACCOUNT)?;
        assert!(!spilled.is_inline());
        for i in 0..6 {
            spilled.push(handles[i].clone(), GFP_KERNEL_ACCOUNT)?;
        }
        let mut it = spilled.into_iter();
        assert_eq!(it.next().unwrap().raw(), raw_ids[0]);
        assert_eq!(it.next().unwrap().raw(), raw_ids[1]);
        drop(it);

        // Early-stopped inline IntoIterator drops remaining initialized elements.
        let drops = Arc::new(AtomicU32::new(0), GFP_KERNEL)?;
        struct CountDrop(u32, Arc<AtomicU32>);
        impl Drop for CountDrop {
            fn drop(&mut self) {
                self.1.fetch_add(1, Ordering::Relaxed);
            }
        }
        let mut vals = InlineVec::<CountDrop, 4>::new();
        for i in 0..3 {
            vals.push(CountDrop(i, drops.clone()), GFP_KERNEL)?;
        }
        {
            let mut it = vals.into_iter();
            assert_eq!(it.next().unwrap().0, 0);
            assert_eq!(drops.load(Ordering::Relaxed), 1);
        }
        assert_eq!(drops.load(Ordering::Relaxed), 3);
        Ok(())
    }
}
impl Drop for Member {
    fn drop(&mut self) {
        self.complete(Err(ECANCELED));
        self.release_owner();
    }
}

fn install(outputs: impl Iterator<Item = SyncItem>, fence: &Fence) {
    for mut sync in outputs {
        if let Some(chain) = sync.chain_fence.take() {
            sync.syncobj.add_point(chain, fence, sync.timeline_value);
        } else {
            sync.syncobj.replace_fence(Some(fence));
        }
    }
}

/// Whether a submission's outputs stay untouched: nothing of it was published, and it was
/// refused for memory (ENOMEM) or GPU capacity (ENOSPC)
/// (`DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED`).
pub(crate) fn untouched_refusal(published: bool, result: &Result) -> bool {
    !published && matches!(result, Err(error) if *error == ENOMEM || *error == ENOSPC)
}

/// Whether the ioctl returns `result` to be called again as it is: interrupted (ERESTARTSYS), or
/// to retry (EAGAIN). libdrm's drmIoctl() restarts both.
pub(crate) fn retried(result: &Result) -> bool {
    matches!(result, Err(error) if *error == ERESTARTSYS || *error == EAGAIN)
}

/// Whether a submission's outputs stay untouched: none of its commands was queued (`queued`
/// false), and it was refused ([`untouched_refusal`]) or is to be called again as it is
/// ([`retried`]). A compute command's SUBMIT-time provisioning can wait interruptibly before the
/// first command is queued; its fence in the outputs would carry an error for a submission the
/// restart then queues, and be the previous point a cumulative timeline chains on.
pub(crate) fn untouched(queued: bool, result: &Result) -> bool {
    !queued && (untouched_refusal(false, result) || retried(result))
}

/// Fails the resolved outputs of a submission its queue never took, with `error` (a terminal
/// wait error): every output gets a fence carrying it, as for any failure past that point. A
/// restart (ERESTARTSYS, EAGAIN) or a refusal (ENOMEM, ENOSPC) leaves them untouched.
pub(crate) fn fail_unsubmitted(
    contexts: &FenceContexts,
    syncs: KVVec<SyncItem>,
    input_count: usize,
    allocation_failure: &Fence,
    error: Error,
) {
    if untouched(false, &Err(error)) {
        return;
    }
    let fence = independent(contexts).map(|fence| {
        fence.set_error(error);
        fence.signal();
        Fence::from_fence(&fence)
    });
    fail_resolved(fence, syncs, input_count, allocation_failure);
}

/// Installs `fence` in every output, or the queue's preallocated `allocation_failure` if no fresh
/// one could be allocated: the error has to reach the outputs either way.
fn fail_resolved(
    fence: Result<Fence>,
    mut syncs: KVVec<SyncItem>,
    input_count: usize,
    allocation_failure: &Fence,
) {
    if input_count > syncs.len() {
        return;
    }
    let fence = fence.as_ref().unwrap_or(allocation_failure);
    match syncs.iter_mut().find_map(|sync| sync.cumulative.take()) {
        Some(mut bundle) => bundle.fail(fence),
        None => install(syncs.drain(input_count..), fence),
    }
}

/// The result a submission returns. ENOMEM and ENOSPC promise that nothing changed, and
/// ERESTARTSYS and EAGAIN have the ioctl called again as it is, so the same results after its
/// outputs were published are returned as EIO: the outputs carry the failure, and a restart would
/// queue the commands already queued a second time.
pub(crate) fn submit_result(published: bool, result: Result) -> Result {
    match result {
        Err(error) if published && (error == ENOMEM || error == ENOSPC || retried(&Err(error))) => {
            Err(EIO)
        }
        result => result,
    }
}

pub(crate) struct Outputs {
    fallback: Option<UniqueFence<ExportFence>>,
    syncs: KVVec<SyncItem>,
    input_count: usize,
    submission: Option<Aggregate>,
    chunks: KVec<Arc<ChunkWork>>,
    result: Result,
    cumulative: Option<super::sync_output::SignalBundle>,
    /// The submission's fence is in the outputs ([`Self::install`]).
    installed: bool,
}
impl Outputs {
    pub(crate) fn new(
        contexts: &FenceContexts,
        mut syncs: KVVec<SyncItem>,
        input_count: usize,
        allocation_failure: &Fence,
    ) -> Result<Self> {
        if input_count > syncs.len() {
            return Err(EINVAL);
        }
        let mut cumulative = syncs.iter_mut().find_map(|sync| sync.cumulative.take());
        let fallback = match export_fallback(contexts) {
            Ok(fence) => fence,
            Err(error) => {
                if untouched_refusal(false, &Err(error)) {
                    return Err(error);
                }
                if let Some(bundle) = &mut cumulative {
                    bundle.fail(allocation_failure);
                } else {
                    install(syncs.drain(input_count..), allocation_failure);
                }
                return Err(error);
            }
        };
        Ok(Self {
            fallback: Some(fallback),
            syncs,
            input_count,
            submission: None,
            chunks: KVec::new(),
            result: Err(ECANCELED),
            cumulative,
            installed: false,
        })
    }
    /// Whether the outputs carry this submission's fence already.
    pub(crate) fn published(&self) -> bool {
        self.installed
    }
    /// Stores the submission's fence, created by [`Self::publish`] or
    /// [`Self::publish_with_status`], in every output. Cannot fail.
    pub(crate) fn install(&mut self) {
        let Some(submission) = &self.submission else {
            return;
        };
        if self.installed {
            return;
        }
        self.installed = true;
        if let Some(bundle) = &mut self.cumulative {
            bundle.commit();
            self.syncs.truncate(self.input_count);
        } else {
            install(self.syncs.drain(self.input_count..), &submission.fence());
        }
    }
    pub(crate) fn inputs(&self) -> &[SyncItem] {
        &self.syncs[..self.input_count]
    }
    /// The fence installed, or about to be installed on error, in every output sync.
    pub(crate) fn output_fence(&self) -> Option<Fence> {
        if self.submission.is_none() && retried(&self.result) {
            return None;
        }
        self.submission
            .as_ref()
            .map(Aggregate::fence)
            .or_else(|| self.fallback.as_ref().map(|fence| Fence::from_fence(fence)))
    }
    pub(crate) fn publish(
        &mut self,
        work: Arc<WorkStateLease>,
        firmware_source: bool,
        compute_only: bool,
        execution_share: u64,
        initial_pending_pub: bool,
    ) -> Result<Aggregate> {
        let vm_status = work.status().clone();
        let source = Submission::with_work_and_status(
            Some(work),
            Some(vm_status),
            u8::from(firmware_source),
            !compute_only,
            execution_share,
            initial_pending_pub,
        )?;
        self.publish_source(source, compute_only)
    }
    pub(crate) fn publish_with_status(
        &mut self,
        vm_status: Arc<super::status::VmStatus>,
        chunks: KVec<Arc<ChunkWork>>,
        source_members: u8,
        compute_only: bool,
        execution_share: u64,
        initial_pending_pub: bool,
    ) -> Result<Aggregate> {
        self.chunks = chunks;
        let source = Submission::with_work_and_status(
            None,
            Some(vm_status),
            source_members,
            !compute_only,
            execution_share,
            initial_pending_pub,
        )?;
        self.publish_source(source, compute_only)
    }
    fn publish_with(
        &mut self,
        work: Option<Arc<WorkStateLease>>,
        firmware_source: bool,
        compute_only: bool,
    ) -> Result<Aggregate> {
        let source = Submission::with_work(work, firmware_source)?;
        self.publish_source(source, compute_only)
    }
    fn publish_source(&mut self, source: Arc<Submission>, compute_only: bool) -> Result<Aggregate> {
        let mut fence = self.fallback.take().ok_or(EINVAL)?;
        fence.source = Some(source);
        fence.scoped = self.cumulative.is_some();
        fence.compute_only = compute_only;
        let submission = Aggregate(fence.into());
        self.submission = Some(submission.clone());
        // Outputs get the fence only at `install()`, once the commands are queued.
        if let Some(bundle) = &mut self.cumulative {
            bundle.prepare(&submission.fence(), compute_only)?;
        }
        Ok(submission)
    }
    pub(crate) fn set_result(&mut self, result: Result) {
        self.result = result;
    }
}
impl Drop for Outputs {
    fn drop(&mut self) {
        for chunk in &self.chunks {
            chunk.finish_enqueue(self.result);
        }
        if self.submission.is_some() {
            if !self.installed && !untouched(false, &self.result) {
                self.install();
            }
            let Some(submission) = self.submission.take() else {
                return;
            };
            // A prepared cumulative signal that could not be committed falls back to the
            // submission's own fence; this does nothing once committed.
            if self.installed {
                if let Some(bundle) = &mut self.cumulative {
                    bundle.fail(&submission.fence());
                }
            }
            submission.finish_enqueue(self.result);
            return;
        }
        if let Some(fallback) = self.fallback.take() {
            // No work was accepted and no fence was published; leave output
            // syncobjs untouched so a restarted ioctl can publish them once.
            if retried(&self.result) {
                return;
            }
            if let Err(error) = self.result {
                fallback.set_error(error);
            }
            if untouched_refusal(false, &self.result) {
                // No output names the fallback: dropping the syncs leaves them as they were.
            } else if let Some(bundle) = &mut self.cumulative {
                bundle.fail(&Fence::from_fence(&fallback));
            } else {
                install(
                    self.syncs.drain(self.input_count..),
                    &Fence::from_fence(&fallback),
                );
            }
            super::trace::output(
                &fallback,
                self.result.as_ref().err().map_or(0, |error| error.to_errno()),
            );
            fallback.signal();
            unwaited(&fallback.waited);
            compute_unwaited(&fallback.compute_waited);
        }
    }
}
