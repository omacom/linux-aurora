// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Hardware completion fences and the aggregate fence of one submit ioctl.
//!
//! These fences can complete out of order, so each has an independent timeline.
//! Signalling belongs outside the device lock, after timestamp and VM-status writes.

use super::context::WorkStateLease;
use crate::file::SyncItem;
use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicU64, AtomicU8, AtomicUsize, Ordering};
use kernel::{
    bindings, c_str,
    dma_fence::{Fence, FenceContexts, FenceObject, FenceOps, RawDmaFence, UniqueFence, UserFence},
    new_mutex,
    prelude::*,
    str::CStr,
    sync::{Arc, Mutex},
};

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

/// Immutable cross-QID kick metadata published once a compute source is committed in firmware.
/// Consumers on the same VM read this without acquiring the global device mutex.
#[derive(Clone)]
pub(crate) struct PublishedSource {
    pub(crate) epoch: u64,
    pub(crate) published: u64,
    pub(crate) dependency: super::fw::kick::KickDependency,
    pub(crate) stamp_va: u64,
    pub(crate) execution_share: u64,
    pub(crate) readers: Arc<core::sync::atomic::AtomicU32>,
}

struct State {
    work: Option<Arc<WorkStateLease>>,
    ready: Option<Fence>,
    published: Option<PublishedSource>,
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
    /// Set under the device mutex when the only member's successful retirement
    /// is queued, before its fence is signalled off-lock: a consumer published
    /// in between needs no wait on it.
    retired: AtomicBool,
    /// Non-zero encoded recovery epoch (`epoch.wrapping_add(1)`) while `state.published` holds a
    /// live `PublishedSource` snapshot, or `0` when unpublished.
    published_epoch: AtomicU64,
    /// Packed `(qid << 56) | published_seq` written before `published_epoch` (Release), so
    /// `Backend::input_sources()` can collapse same-QID firmware wait barriers without locking
    /// `state` while retaining earlier submissions for error checking in `Sources::check()`.
    published_order: AtomicU64,
    /// Set atomically when a firmware kick depends on this source so replay/retirement
    /// observes consumers without scanning producer queues under the device mutex.
    firmware_consumer: AtomicBool,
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
        Self::with_work_and_status(work, vm_status, firmware_source)
    }
    fn with_work_and_status(
        work: Option<Arc<WorkStateLease>>,
        vm_status: Option<Arc<super::status::VmStatus>>,
        firmware_source: bool,
    ) -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                state <- new_mutex!(
                    State { work, ready: None, published: None },
                    "G17 submission work state"
                ),
                vm_status,
                remaining: AtomicU8::new(1),
                error: AtomicI32::new(0),
                owners: AtomicU8::new(1),
                firmware_source,
                retired: AtomicBool::new(false),
                published_epoch: AtomicU64::new(0),
                published_order: AtomicU64::new(0),
                firmware_consumer: AtomicBool::new(false),
            }),
            GFP_KERNEL,
        )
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
    pub(super) fn ready(&self) -> Option<Fence> {
        self.state.lock().ready.clone()
    }
    pub(super) fn set_published(&self, source: PublishedSource) {
        if !self.firmware_source {
            return;
        }
        let tag = Self::encode_epoch(source.epoch);
        let order = Self::encode_order(source.dependency.qid(), source.published);
        let mut state = self.state.lock();
        if state.work.is_some()
            && self.error.load(Ordering::Acquire) == 0
            && !self.retired.load(Ordering::Acquire)
        {
            state.published = Some(source);
            self.published_order.store(order, Ordering::Relaxed);
            self.published_epoch.store(tag, Ordering::Release);
        }
    }
    pub(super) fn clear_published(&self) {
        if self.published_epoch.swap(0, Ordering::AcqRel) == 0 {
            return;
        }
        let old = self.state.lock().published.take();
        drop(old);
    }
    pub(super) fn published_source(&self, epoch: u64) -> Option<PublishedSource> {
        if !self.has_published_epoch(epoch) {
            return None;
        }
        let state = self.state.lock();
        state
            .published
            .as_ref()
            .filter(|source| source.epoch == epoch)
            .cloned()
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
    fn set_ready(&self, ready: Fence) {
        if !self.firmware_source {
            return;
        }
        let mut state = self.state.lock();
        if state.work.is_some() && state.ready.is_none() {
            state.ready = Some(ready);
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
        let old = {
            let mut state = self.state.lock();
            (state.work.take(), state.ready.take(), state.published.take())
        };
        drop(old);
    }
    fn owner_done(&self) {
        // Every hardware owner retains its Completion/Member through exact
        // retirement or stop. Exported fence FDs must not retain failed pins.
        if self.owners.fetch_sub(1, Ordering::AcqRel) == 1 {
            self.release_state();
        }
    }
    fn member_done(&self, fence: &UserFence<ExportFence>, result: Result) {
        if let Err(error) = result {
            self.note_error(error);
        }
        if self.remaining.fetch_sub(1, Ordering::AcqRel) == 1 {
            let error = self.error.load(Ordering::Acquire);
            if error == 0 {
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

#[pin_data]
pub(crate) struct ChunkWork {
    #[pin]
    work: Mutex<Option<Arc<WorkStateLease>>>,
    remaining: AtomicU32,
    owners: AtomicU32,
    error: AtomicBool,
}
impl ChunkWork {
    pub(crate) fn new(work: Arc<WorkStateLease>) -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                work <- new_mutex!(Some(work), "G17 chunk work state"),
                // Initial enqueue guard matching Submission's lifecycle so an
                // early-retiring or dropped member cannot release the work
                // state before later commands in the same chunk attach.
                remaining: AtomicU32::new(1),
                owners: AtomicU32::new(1),
                error: AtomicBool::new(false),
            }),
            GFP_KERNEL,
        )
    }
    fn attach(&self) {
        self.remaining.fetch_add(1, Ordering::Relaxed);
        self.owners.fetch_add(1, Ordering::Relaxed);
    }
    fn work_state(&self) -> Result<Arc<WorkStateLease>> {
        self.work.lock().clone().ok_or(ECANCELED)
    }
    fn release(&self) {
        let old = self.work.lock().take();
        drop(old);
    }
    fn member_done(&self, result: Result) {
        if result.is_err() {
            self.error.store(true, Ordering::Release);
        }
        if self.remaining.fetch_sub(1, Ordering::AcqRel) == 1
            && !self.error.load(Ordering::Acquire)
        {
            self.release();
        }
    }
    fn owner_done(&self) {
        if self.owners.fetch_sub(1, Ordering::AcqRel) == 1 {
            self.release();
        }
    }
    pub(crate) fn finish_enqueue(&self, result: Result) {
        self.member_done(result);
        self.owner_done();
    }
}

#[derive(Clone)]
pub(crate) struct Aggregate(UserFence<ExportFence>);
impl Aggregate {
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
}
impl Member {
    pub(super) fn needs_source_ready(&self) -> bool {
        self.aggregate.source().firmware_source
    }
    pub(crate) fn work_state(&self) -> Result<Arc<WorkStateLease>> {
        if let Some(work) = &self.work {
            return work.work_state();
        }
        self.aggregate
            .source()
            .state
            .lock()
            .work
            .clone()
            .ok_or(ECANCELED)
    }
    pub(super) fn is_source(&self, source: &Arc<Submission>) -> bool {
        self.aggregate.source().firmware_source && Arc::ptr_eq(self.aggregate.source(), source)
    }
    pub(super) fn set_source_ready(&self, ready: Fence) {
        self.aggregate.source().set_ready(ready);
    }
    pub(super) fn note_error(&self, error: Error) -> bool {
        self.aggregate.source().note_error(error)
    }
    pub(super) fn note_retired(&self) {
        let source = self.aggregate.source();
        if source.firmware_source {
            source.retired.store(true, Ordering::Release);
            source.clear_published();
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
}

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
    fn enomem_and_enospc_after_publication_become_eio() {
        assert_eq!(submit_result(true, Err(ENOMEM)), Err(EIO));
        assert_eq!(submit_result(true, Err(ENOSPC)), Err(EIO));
        // Before publication they keep their meaning: nothing changed.
        assert_eq!(submit_result(false, Err(ENOMEM)), Err(ENOMEM));
        assert_eq!(submit_result(false, Err(ENOSPC)), Err(ENOSPC));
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
        use crate::g17::sync_input::{coalesce_source, Coalesce, Source, Sources};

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
            Sources::new(KVec::new(), wait_sources, coalesced_errors, KVec::new()).unwrap()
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
        b1.publish(&Fence::from_fence(&s1), true)?;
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
        b2.publish(&Fence::from_fence(&s2), true)?;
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
        b3.publish(&Fence::from_fence(&s3), true)?;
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
        b1.publish(&Fence::from_fence(&s1), true)?;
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
        b2.publish(&Fence::from_fence(&s2), true)?;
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
        b4.publish(&Fence::from_fence(&s4), true)?;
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
        b5.publish(&Fence::from_fence(&s5), true)?;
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
        b3.publish(&Fence::from_fence(&s3), true)?;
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
        b1.publish(&Fence::from_fence(&s1), true)?;

        let s2 = independent(&contexts)?;
        let items2 = [cumulative_item(anchor.clone(), 2)];
        let mut b2 = super::super::sync_output::SignalBundle::new(&items2, 0)?;
        b2.publish(&Fence::from_fence(&s2), true)?;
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
        b3.publish(&Fence::from_fence(&s3), true)?;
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
        b4.publish(&Fence::from_fence(&s4), true)?;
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
}
impl Drop for Member {
    fn drop(&mut self) {
        self.complete(Err(ECANCELED));
        if let Some(work) = &self.work {
            work.owner_done();
        }
        self.aggregate.source().owner_done();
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

/// The result a submission returns. ENOMEM and ENOSPC promise that nothing changed, so the same
/// failures after its outputs were published are returned as EIO: the outputs carry the failure.
pub(crate) fn submit_result(published: bool, result: Result) -> Result {
    match result {
        Err(error) if published && (error == ENOMEM || error == ENOSPC) => Err(EIO),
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
    pub(crate) fn inputs(&self) -> &[SyncItem] {
        &self.syncs[..self.input_count]
    }
    /// The fence installed, or about to be installed on error, in every output sync.
    pub(crate) fn output_fence(&self) -> Option<Fence> {
        if self.submission.is_none() && self.result == Err(ERESTARTSYS) {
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
    ) -> Result<Aggregate> {
        self.publish_with(Some(work), firmware_source, compute_only)
    }
    pub(crate) fn publish_with_status(
        &mut self,
        vm_status: Arc<super::status::VmStatus>,
        chunks: KVec<Arc<ChunkWork>>,
        compute_only: bool,
    ) -> Result<Aggregate> {
        self.chunks = chunks;
        let source = Submission::with_work_and_status(None, Some(vm_status), false)?;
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
        if let Some(bundle) = &mut self.cumulative {
            bundle.publish(&submission.fence(), compute_only)?;
            self.syncs.truncate(self.input_count);
        } else {
            install(self.syncs.drain(self.input_count..), &submission.fence());
        }
        self.installed = true;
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
        if let Some(submission) = self.submission.take() {
            if !untouched_refusal(self.installed, &self.result) {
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
            if self.result == Err(ERESTARTSYS) {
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
