// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Bounded input-fence components. Collection happens before the device mutex,
//! because polling a container's status can signal it and run callbacks.

use core::mem::MaybeUninit;
use kernel::{bindings, dma_fence::{Fence, RawDmaFence}, prelude::*};

#[repr(C)]
pub(crate) struct Leaf {
    pub(crate) fence: *mut bindings::dma_fence,
    pub(crate) status: i32,
}

unsafe extern "C" {
    fn asahi_g17_fence_status(fence: *mut bindings::dma_fence) -> i32;
    fn asahi_g17_collect_fences_coalesced(head: *mut bindings::dma_fence,
        out: *mut Leaf, capacity: usize) -> i32;
    fn asahi_g17_put_fence(fence: *mut bindings::dma_fence);
    fn asahi_g17_fence_order(a: *mut bindings::dma_fence, b: *mut bindings::dma_fence) -> i32;
    fn asahi_g17_merge_fences(fences: *const *mut bindings::dma_fence, count: usize)
        -> *mut bindings::dma_fence;
}

pub(crate) fn fence_status(fence: &Fence) -> i32 {
    // SAFETY: The owned fence keeps the raw DMA fence alive for this read.
    unsafe { asahi_g17_fence_status(fence.raw()) }
}

impl super::dependency::FenceOrder for Fence {
    fn order(&self, earlier: &Self) -> super::dependency::FenceOrdering {
        // SAFETY: Both fences are live references; the helper only reads them.
        match unsafe { asahi_g17_fence_order(self.raw(), earlier.raw()) } {
            1 => super::dependency::FenceOrdering::Later,
            0 => super::dependency::FenceOrdering::NotLater,
            _ => super::dependency::FenceOrdering::OtherContext,
        }
    }
}

/// One fence that signals once all of `fences` have (see `job::MERGED_DEPENDENCIES`).
pub(super) fn merge(fences: &[Fence]) -> Result<Fence> {
    // As many as the command waits for: no contiguous pages, charged to the caller.
    let mut raw = KVVec::with_capacity(fences.len(), GFP_KERNEL_ACCOUNT)?;
    for fence in fences {
        raw.push(fence.raw(), GFP_KERNEL_ACCOUNT)?;
    }
    // SAFETY: Every pointer is a live fence borrowed from `fences` for this call;
    // the helper only reads them and returns a new reference of its own.
    let merged = unsafe { asahi_g17_merge_fences(raw.as_ptr(), raw.len()) };
    if merged.is_null() {
        return Err(ENOMEM);
    }
    // SAFETY: The helper transferred ownership of that reference.
    Ok(unsafe { Fence::from_raw(merged) })
}

impl Drop for Leaf {
    fn drop(&mut self) {
        // SAFETY: Successful collection transfers exactly one owned reference.
        unsafe { asahi_g17_put_fence(self.fence) };
    }
}

const INLINE_LEAVES: usize = 4;

/// Owned collected leaves: stack-backed for the common <= 4-leaf case (zero heap allocation),
/// spilling to a `KVec` only when an input holds more distinct leaves.
pub(crate) enum Leaves {
    Inline {
        len: usize,
        items: [MaybeUninit<Leaf>; INLINE_LEAVES],
    },
    Heap(KVec<Leaf>),
}

impl core::ops::Deref for Leaves {
    type Target = [Leaf];

    fn deref(&self) -> &[Leaf] {
        match self {
            Self::Inline { len, items } => {
                // SAFETY: `items[..*len]` were initialized by the C collector.
                unsafe { core::slice::from_raw_parts(items.as_ptr().cast(), *len) }
            }
            Self::Heap(vec) => vec.as_slice(),
        }
    }
}

impl Drop for Leaves {
    fn drop(&mut self) {
        if let Self::Inline { len, items } = self {
            for slot in &mut items[..*len] {
                // SAFETY: Each slot in `0..*len` is initialized and dropped once here.
                unsafe { slot.assume_init_drop() };
            }
        }
    }
}

fn collect_with(
    input: &Fence,
    collector: unsafe extern "C" fn(*mut bindings::dma_fence, *mut Leaf, usize) -> i32,
) -> Option<Leaves> {
    let mut capacity = INLINE_LEAVES;
    let mut inline = [const { MaybeUninit::<Leaf>::uninit() }; INLINE_LEAVES];
    // SAFETY: `input` owns its fence; the C helper initializes `count` leaves or releases all on error.
    let count = unsafe { collector(input.raw(), inline.as_mut_ptr().cast(), capacity) };
    if count >= 0 {
        return Some(Leaves::Inline {
            len: count as usize,
            items: inline,
        });
    }
    if count != ENOSPC.to_errno() {
        return None;
    }
    capacity = 16;
    loop {
        let mut leaves = KVec::with_capacity(capacity, GFP_KERNEL).ok()?;
        // SAFETY: The input owns its fence. The C helper writes at most capacity
        // fully initialized records and releases every reference on failure.
        let count = unsafe { collector(input.raw(), leaves.as_mut_ptr(), capacity) };
        if count == ENOSPC.to_errno() && capacity < 128 {
            capacity = (capacity * 4).min(128);
            continue;
        }
        if count < 0 {
            return None;
        }
        // SAFETY: The helper returned this many initialized, owned records.
        unsafe { leaves.set_len(count as usize) };
        return Some(Leaves::Heap(leaves));
    }
}

/// The leaves of `input`, coalescing unsignalled non-error leaves sharing a `dma_fence` context
/// to their latest sequence number so deep timeline chains stay bounded by distinct contexts.
/// Distinct-context `ExportFence`s are all returned so `Backend::input_sources()` can coalesce
/// same-`(epoch, QID)` firmware waits while retaining earlier error dependencies separately.
/// Allocation, unsupported containers, or a large prefix retain normal waits.
pub(crate) fn collect_coalesced(input: &Fence) -> Option<Leaves> {
    collect_with(input, asahi_g17_collect_fences_coalesced)
}

/// A submission's input fences that had not signalled without error when it was accepted, as base
/// fences, each kept once ([`dedup`]). Every
/// command of the submission waits on all of them and consumes their status, so the commands
/// share one list: a copy each made a 64-command submission hold every input 64 times, for as
/// long as its commands stayed queued.
pub(crate) struct Inputs {
    fences: KVVec<Fence>,
    /// One fence for all of them, past [`super::job::MERGED_DEPENDENCIES`]: what each command's
    /// scheduler job waits on instead of every input.
    merged: Option<Fence>,
}

impl Inputs {
    /// `None` when there is nothing to wait for. Userspace sets the count, so the list is charged
    /// to the caller and needs no contiguous pages.
    pub(crate) fn new<'a>(inputs: impl IntoIterator<Item = &'a Fence>)
        -> Result<Option<kernel::sync::Arc<Self>>>
    {
        let mut fences = KVVec::new();
        for fence in inputs {
            // An input that already signalled without error orders nothing and has no status left
            // to consume. Keeping it would send a render through the scheduler thread instead of
            // inline publication: most compositor and client renders carry such buffer fences.
            if super::job::fence_status(fence) > 0 {
                continue;
            }
            // Keep a container's base fences (a timeline point's, an array's), so inputs that
            // share them hold each once. Where collection fails the input itself is kept.
            match collect_coalesced(fence) {
                Some(leaves) => {
                    for leaf in leaves.iter() {
                        // SAFETY: The leaf holds a reference while `leaves` lives, so the fence is
                        // valid; the new `Fence` takes a reference of its own.
                        fences.push(unsafe {
                            bindings::dma_fence_get(leaf.fence);
                            Fence::from_raw(leaf.fence)
                        }, GFP_KERNEL_ACCOUNT)?;
                    }
                }
                None => fences.push(fence.clone(), GFP_KERNEL_ACCOUNT)?,
            }
        }
        dedup(&mut fences);
        if fences.is_empty() {
            return Ok(None);
        }
        let merged = if fences.len() > super::job::MERGED_DEPENDENCIES {
            Some(merge(&fences)?)
        } else {
            None
        };
        Ok(Some(kernel::sync::Arc::new(Self { fences, merged }, GFP_KERNEL_ACCOUNT)?))
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn fences(&self) -> &[Fence] {
        &self.fences
    }

    /// The inputs as one command holds them.
    pub(crate) fn for_command(self: &kernel::sync::Arc<Self>) -> Result<CommandInputs> {
        Ok(CommandInputs(self.clone()))
    }
}

/// Keeps each fence once and, of the unsignalled healthy fences of one context, only the latest,
/// which signals after every earlier one (as [`collect_coalesced`] does within one input). A failed
/// fence is never folded into another, so every error is still consumed. Context 0 names no
/// timeline.
fn dedup(fences: &mut KVVec<Fence>) {
    use super::dependency::{FenceOrder, FenceOrdering};
    // SAFETY: Each fence is a live reference; a fence's context is fixed once it is published.
    let key = |fence: &Fence| (unsafe { (*fence.raw()).context }, fence.raw() as usize);
    fences.sort_unstable_by_key(key);
    let mut kept = 0;
    for index in 0..fences.len() {
        if kept > 0 {
            let (last, next) = (&fences[kept - 1], &fences[index]);
            let ((context, address), (last_context, last_address)) = (key(next), key(last));
            if address == last_address {
                continue;
            }
            if context != 0
                && context == last_context
                && super::job::fence_status(last) == 0
                && super::job::fence_status(next) == 0
            {
                if matches!(next.order(last), FenceOrdering::Later) {
                    fences.swap(kept - 1, index);
                }
                continue;
            }
        }
        fences.swap(kept, index);
        kept += 1;
    }
    fences.truncate(kept);
}

/// What one command of a submission waits on for the submission's `inputs` (the fences as
/// userspace passed them): the list the commands share, or, when its compute sources take some
/// of them over in firmware (`covered`), a list of its own with the rest. `None`: nothing to wait
/// for.
pub(crate) fn command_inputs<'a>(
    shared: Option<&kernel::sync::Arc<Inputs>>,
    inputs: impl Iterator<Item = &'a Fence> + Clone,
    covered: impl Fn(&Fence) -> bool,
) -> Result<Option<CommandInputs>> {
    let Some(shared) = shared else {
        return Ok(None);
    };
    if !inputs.clone().any(|fence| covered(fence)) {
        return Ok(Some(shared.for_command()?));
    }
    // Rare: the sources take over some inputs. Wait on the others only, in a list of its own.
    Inputs::new(inputs.filter(|fence| !covered(fence)))?.map(|own| own.for_command()).transpose()
}

/// One command's share of its submission's [`Inputs`].
pub(crate) struct CommandInputs(kernel::sync::Arc<Inputs>);

impl CommandInputs {
    /// Every input, for the status checks before publication.
    pub(crate) fn fences(&self) -> &[Fence] {
        &self.0.fences
    }

    /// What the command's scheduler job waits on for its inputs: each of a few, or one fence
    /// merged from many.
    pub(crate) fn dependencies(&self) -> &[Fence] {
        self.0.merged.as_ref().map_or(&self.0.fences[..], core::slice::from_ref)
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn shares_with(&self, other: &Self) -> bool {
        kernel::sync::Arc::ptr_eq(&self.0, &other.0)
    }
}


use super::fence::Submission;
use core::sync::atomic::{AtomicU32, Ordering};
use kernel::{new_mutex, sync::{Arc, Mutex}};

pub(super) struct Source {
    pub(super) submission: Arc<Submission>,
}

pub(super) enum Coalesce {
    Duplicate,
    Coalesced,
    Insert,
}

/// Deduplicates and coalesces `submission` into `(sources, source_keys, coalesced_errors)`.
///
/// Two healthy unsignalled published compute submissions on the same `(epoch, QID)` execute in
/// FIFO order on that QID, so firmware only needs a barrier on the latest publication ordinal.
/// Because an earlier submission can still fail independently after collection (for example via
/// its own producer failure, cancellation, or recovery interrupt) while the retained later
/// submission completes cleanly, every superseded earlier submission is retained in
/// `coalesced_errors` so [`Sources::check`] propagates its error to the consumer.
pub(super) fn coalesce_source(
    sources: &mut KVec<Source>,
    source_keys: &mut KVec<Option<(u64, u64)>>,
    coalesced_errors: &mut KVec<Arc<Submission>>,
    submission: Arc<Submission>,
    pub_key: Option<(u64, u64)>,
) -> Result<Coalesce> {
    if sources
        .iter()
        .any(|known| Arc::ptr_eq(&known.submission, &submission))
        || coalesced_errors
            .iter()
            .any(|known| Arc::ptr_eq(known, &submission))
    {
        return Ok(Coalesce::Duplicate);
    }
    if let Some((key, seq)) = pub_key {
        if let Some(pos) = source_keys
            .iter()
            .position(|existing| existing.is_some_and(|(k, _)| k == key))
        {
            if let Some((_, existing_seq)) = source_keys[pos] {
                let earlier = if seq > existing_seq {
                    source_keys[pos] = Some((key, seq));
                    core::mem::replace(&mut sources[pos].submission, submission)
                } else {
                    submission
                };
                coalesced_errors.push(earlier, GFP_KERNEL)?;
                return Ok(Coalesce::Coalesced);
            }
        }
    }
    if sources.len() == super::fw::kick::KICK_BARRIERS_MAX {
        return Err(ENOSPC);
    }
    sources.push(Source { submission }, GFP_KERNEL)?;
    source_keys.push(pub_key, GFP_KERNEL)?;
    Ok(Coalesce::Insert)
}

/// The counter is independent of a physical queue's allocation and survives
/// processor stop until the last consumer releases its binding loan.
pub(super) struct Hold(Arc<AtomicU32>);
impl Hold {
    pub(super) fn new(readers: &Arc<AtomicU32>) -> Result<Self> {
        readers.fetch_update(Ordering::AcqRel, Ordering::Acquire,
            |count| count.checked_add(1)).map_err(|_| EOVERFLOW)?;
        Ok(Self(readers.clone()))
    }
}
impl Drop for Hold {
    fn drop(&mut self) { self.0.fetch_sub(1, Ordering::AcqRel); }
}

/// Checks a physical queue's independent source-reader counter directly so lock-free
/// direct-path loans (`Hold::new`) are always observed by ownership, rearm, and share checks.
#[repr(transparent)]
pub(super) struct ReaderHint {
    possible: bool,
}
impl ReaderHint {
    pub(super) const fn new() -> Self {
        Self { possible: false }
    }
    pub(super) fn hold(&mut self, count: &Arc<AtomicU32>) -> Result<Hold> {
        let hold = Hold::new(count)?;
        self.possible = true;
        Ok(hold)
    }
    pub(super) fn has_readers(&self, count: &AtomicU32) -> bool {
        count.load(Ordering::Acquire) != 0
    }
    pub(super) fn reset_for_owner(&mut self, count: &AtomicU32) -> Result {
        if self.has_readers(count) { return Err(EBUSY); }
        self.possible = false;
        Ok(())
    }
}

#[pin_data]
pub(super) struct Sources {
    inputs: KVec<Fence>,
    publication_waits: KVec<Fence>,
    pub(super) sources: KVec<Source>,
    coalesced_errors: KVec<Arc<Submission>>,
    #[pin]
    holds: Mutex<KVec<Hold>>,
}
impl Sources {
    pub(super) fn new(
        inputs: KVec<Fence>,
        sources: KVec<Source>,
        coalesced_errors: KVec<Arc<Submission>>,
        publication_waits: KVec<Fence>,
    ) -> Result<Arc<Self>> {
        CONVERTED.fetch_add(1, Ordering::Relaxed);
        if !publication_waits.is_empty() { PENDING.fetch_add(1, Ordering::Relaxed); }
        Arc::pin_init(pin_init!(Self {
            inputs, sources, coalesced_errors, publication_waits,
            holds <- new_mutex!(KVec::new(), "G17 source binding loans"),
        }), GFP_KERNEL)
    }
    pub(super) fn contains_input(&self, input: &Fence) -> bool {
        self.inputs.iter().any(|fence| fence.raw() == input.raw())
    }
    pub(super) fn publication_waits(&self) -> &[Fence] { &self.publication_waits }
    pub(super) fn check(&self) -> Result {
        for source in &self.sources { source.submission.source_status()?; }
        for submission in &self.coalesced_errors { submission.source_status()?; }
        Ok(())
    }
    pub(super) fn set_holds(&self, holds: KVec<Hold>) {
        let old = core::mem::replace(&mut *self.holds.lock(), holds);
        drop(old);
    }
    pub(super) fn release(&self) { self.set_holds(KVec::new()); }
}


static CONVERTED: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
static PUBLISHED: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
static PENDING: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
pub(super) fn pending_count() -> u64 { PENDING.load(Ordering::Relaxed) }
pub(super) fn note_published() { PUBLISHED.fetch_add(1, Ordering::Relaxed); }
pub(super) fn counters() -> (u64, u64) {
    (CONVERTED.load(Ordering::Relaxed), PUBLISHED.load(Ordering::Relaxed))
}

/// A revalidated compute completion dependency for a direct work descriptor.
#[derive(Clone, Copy)]
pub(super) struct NativeWait {
    pub(super) sequence: u64,
    pub(super) dependency: super::fw::kick::KickDependency,
    pub(super) stamp_va: u64,
    pub(super) event_slot: u32,
}
impl NativeWait {
    pub(super) fn bytes(&self, consumer_stamp: u32, uuid: u64) -> [u8; 0x48] {
        let mut out = [0; 0x48];
        let timestamp = self.dependency.word() & ((1u64 << 40) - 1);
        for (offset, value) in [
            (0, 4u32),
            (0x14, u32::from(self.dependency.qid())),
            (0x18, super::fw::stamp_value(timestamp as u32)),
            (0x24, self.event_slot),
            (0x28, consumer_stamp),
            (0x34, 1),
        ] {
            out[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        }
        for (offset, value) in [(4, self.stamp_va), (0xc, timestamp), (0x2c, uuid)] {
            out[offset..offset + 8].copy_from_slice(&value.to_le_bytes());
        }
        out
    }
}

static NATIVE: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
pub(super) fn note_native(count: usize) { NATIVE.fetch_add(count as u64, Ordering::Relaxed); }
pub(super) fn native_count() -> u64 { NATIVE.load(Ordering::Relaxed) }

#[kunit_tests(asahi_g17_input_wait)]
mod tests {
    use super::*;
    use crate::g17::fw::kick::{KickDependency, KickTimestamp};

    #[test]
    fn completion_record_preserves_distinct_event_and_queue_domains() {
        let wait = NativeWait {
            sequence: 1,
            dependency: KickDependency::new(37,
                KickTimestamp::new(0x12_3456_789a).unwrap()).unwrap(),
            stamp_va: 0x1122_3344_5566_7788,
            event_slot: 7,
        };
        // Protocol fixture includes the unaligned stamp pointer, full 40-bit
        // timestamp, wrapped 24-bit stamp and independent legacy event slot.
        let expected: [u8; 0x48] = [
            4, 0, 0, 0, 0x88, 0x77, 0x66, 0x55,
            0x44, 0x33, 0x22, 0x11, 0x9a, 0x78, 0x56, 0x34,
            0x12, 0, 0, 0, 37, 0, 0, 0,
            0, 0x9a, 0x78, 0x56, 0, 0, 0, 0,
            0, 0, 0, 0, 7, 0, 0, 0,
            0, 0xcc, 0xbb, 0xaa, 8, 7, 6, 5,
            4, 3, 2, 1, 1, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0,
        ];
        assert_eq!(wait.bytes(0xaabb_cc00, 0x0102_0304_0506_0708), expected);
    }

    #[test]
    fn failed_loan_acquisition_never_wraps_or_releases_another_reader() {
        let readers = Arc::new(AtomicU32::new(u32::MAX - 1), GFP_KERNEL).unwrap();
        let last = Hold::new(&readers).unwrap();
        assert!(matches!(Hold::new(&readers), Err(error) if error == EOVERFLOW));
        assert_eq!(readers.load(Ordering::Acquire), u32::MAX);
        drop(last);
        assert_eq!(readers.load(Ordering::Acquire), u32::MAX - 1);
    }

    #[test]
    fn loan_outlives_original_queue_counter_reference() {
        let readers = Arc::new(AtomicU32::new(0), GFP_KERNEL).unwrap();
        let mut hint = ReaderHint::new();
        let first = hint.hold(&readers).unwrap();
        let second = hint.hold(&readers).unwrap();
        drop(readers);
        assert_eq!(second.0.load(Ordering::Acquire), 2);
        drop(first);
        assert_eq!(second.0.load(Ordering::Acquire), 1);
        drop(second);
    }

    #[test]
    fn reader_guard_tracks_partial_release_and_rearms_after_zero() {
        let readers = Arc::new(AtomicU32::new(0), GFP_KERNEL).unwrap();
        let mut hint = ReaderHint::new();
        assert!(!hint.has_readers(&readers));
        let first = hint.hold(&readers).unwrap();
        let second = hint.hold(&readers).unwrap();
        assert!(hint.has_readers(&readers));
        assert!(matches!(hint.reset_for_owner(&readers), Err(error) if error == EBUSY));
        drop(first);
        assert!(hint.has_readers(&readers));
        drop(second);
        assert!(!hint.has_readers(&readers));
        hint.reset_for_owner(&readers).unwrap();
        let next = hint.hold(&readers).unwrap();
        assert!(hint.has_readers(&readers));
        drop(next);
        assert!(!hint.has_readers(&readers));
    }
}

#[kernel::macros::kunit_tests(asahi_g17_inputs)]
mod inputs_tests {
    use super::*;
    use crate::g17::{
        fence::{independent, CompletionFence},
        job::MERGED_DEPENDENCIES,
    };
    use kernel::{c_str, dma_fence::FenceContexts, sync::LockClassKey};

    static KEY: Pin<&LockClassKey> = kernel::static_lock_class!();

    fn contexts() -> FenceContexts {
        FenceContexts::new(1, c_str!("asahi_inputs_test"), KEY).unwrap()
    }

    fn unsignalled(contexts: &FenceContexts, count: usize) -> KVec<Fence> {
        let mut fences = KVec::new();
        for _ in 0..count {
            let fence = Fence::from_fence(&independent(contexts).unwrap());
            fences.push(fence, GFP_KERNEL).unwrap();
        }
        fences
    }

    #[test]
    fn commands_of_one_submission_share_its_inputs() {
        let contexts = contexts();
        let fences = unsignalled(&contexts, 64);
        let inputs = Inputs::new(fences.iter()).unwrap().unwrap();
        let first = inputs.for_command().unwrap();
        let second = inputs.for_command().unwrap();
        // Every command still checks every input before publication.
        assert_eq!(first.fences().len(), 64);
        assert_eq!(second.fences().len(), 64);
        // But holds no copy of its own, and its scheduler job waits on one merged fence.
        assert!(first.shares_with(&second));
        assert!(first.dependencies().len() <= MERGED_DEPENDENCIES);
    }

    #[test]
    fn a_few_inputs_stay_separate_dependencies() {
        let contexts = contexts();
        let fences = unsignalled(&contexts, MERGED_DEPENDENCIES);
        let inputs = Inputs::new(fences.iter()).unwrap().unwrap();
        let command = inputs.for_command().unwrap();
        assert_eq!(command.dependencies().len(), MERGED_DEPENDENCIES);
        for (dependency, fence) in command.dependencies().iter().zip(fences.iter()) {
            assert_eq!(dependency.raw(), fence.raw());
        }
    }

    #[test]
    fn a_repeated_input_is_kept_once() {
        let contexts = contexts();
        let fence = Fence::from_fence(&independent(&contexts).unwrap());
        let inputs = Inputs::new(core::iter::repeat(&fence).take(100)).unwrap().unwrap();
        assert_eq!(inputs.fences().len(), 1);
        assert_eq!(inputs.fences()[0].raw(), fence.raw());
    }

    #[test]
    fn points_of_one_timeline_keep_the_latest() {
        let contexts = contexts();
        let earlier = Fence::from_fence(&contexts.new_fence(0, CompletionFence).unwrap());
        let later = Fence::from_fence(&contexts.new_fence(0, CompletionFence).unwrap());
        let other = Fence::from_fence(&independent(&contexts).unwrap());
        let inputs = Inputs::new([&later, &other, &earlier]).unwrap().unwrap();
        assert_eq!(inputs.fences().len(), 2);
        assert!(inputs.fences().iter().any(|fence| fence.raw() == later.raw()));
        assert!(inputs.fences().iter().any(|fence| fence.raw() == other.raw()));
    }

    #[test]
    fn a_container_is_kept_as_its_base_fences() {
        let contexts = contexts();
        let fences = unsignalled(&contexts, 2);
        let array = merge(&fences).unwrap();
        let inputs = Inputs::new([&array, &fences[0], &fences[1]]).unwrap().unwrap();
        assert_eq!(inputs.fences().len(), 2);
        for fence in fences.iter() {
            assert!(inputs.fences().iter().any(|kept| kept.raw() == fence.raw()));
        }
    }

    #[test]
    fn sources_cover_inputs_as_passed_not_their_base_fences() {
        let contexts = contexts();
        let fences = unsignalled(&contexts, 2);
        let container = merge(&fences).unwrap();
        let mut heads = KVec::new();
        heads.push(container.clone(), GFP_KERNEL).unwrap();
        let sources = Sources::new(heads, KVec::new(), KVec::new(), KVec::new()).unwrap();
        // The submission keeps the container's base fences, which the sources do not list.
        let inputs = Inputs::new(core::iter::once(&container)).unwrap().unwrap();
        assert!(inputs.fences().iter().all(|fence| !sources.contains_input(fence)));
        // Coverage is decided on the inputs as passed, so the command still waits on none.
        let covered = |fence: &Fence| sources.contains_input(fence);
        assert!(command_inputs(Some(&inputs), core::iter::once(&container), covered).unwrap().is_none());
        // With an input the sources leave, the command waits on that one only, in its own list.
        let other = Fence::from_fence(&independent(&contexts).unwrap());
        let both = Inputs::new([&container, &other]).unwrap().unwrap();
        let own = command_inputs(Some(&both), [&container, &other].into_iter(), covered)
            .unwrap()
            .unwrap();
        assert!(!own.shares_with(&both.for_command().unwrap()));
        assert_eq!(own.fences().len(), 1);
        assert_eq!(own.fences()[0].raw(), other.raw());
    }

    #[test]
    fn a_failed_point_is_never_folded_into_a_later_one() {
        let contexts = contexts();
        let failed: kernel::dma_fence::UserFence<CompletionFence> =
            contexts.new_fence(0, CompletionFence).unwrap().into();
        let later = Fence::from_fence(&contexts.new_fence(0, CompletionFence).unwrap());
        failed.set_error(EIO);
        failed.signal();
        let failed = Fence::from_fence(&failed);
        let inputs = Inputs::new([&later, &failed]).unwrap().unwrap();
        assert_eq!(inputs.fences().len(), 2);
    }

    #[test]
    fn signalled_inputs_are_left_out() {
        let contexts = contexts();
        let done = independent(&contexts).unwrap();
        done.signal();
        let done = Fence::from_fence(&done);
        assert!(Inputs::new(core::iter::once(&done)).unwrap().is_none());
        let failed = independent(&contexts).unwrap();
        failed.set_error(EIO);
        failed.signal();
        let failed = Fence::from_fence(&failed);
        // A failed input keeps its status for the command to consume.
        let inputs = Inputs::new([&done, &failed]).unwrap().unwrap();
        assert_eq!(inputs.fences().len(), 1);
        assert_eq!(inputs.fences()[0].raw(), failed.raw());
    }
}
