// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Bounded input-fence components. Collection happens before the device mutex,
//! because polling a container's status can signal it and run callbacks.

use core::mem::MaybeUninit;
use super::queue::budget::Budget;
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

/// Lock-free status read for a raw `dma_fence` pointer owned by a live [`Leaf`].
///
/// # Safety
///
/// `fence` must be non-null and remain owned/alive for the duration of this call.
pub(crate) unsafe fn fence_status_raw(fence: *mut bindings::dma_fence) -> i32 {
    // SAFETY: Per caller contract, `fence` is a live owned `dma_fence`.
    unsafe { asahi_g17_fence_status(fence) }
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

impl Leaf {
    /// Clones a live reference to this leaf's `dma_fence` so non-convertible leaves can remain
    /// as host scheduler dependencies alongside converted firmware sources.
    pub(crate) fn clone_fence(&self) -> Fence {
        // SAFETY: `self` owns a live reference to `self.fence`; taking another reference and
        // wrapping it in `Fence` transfers that new reference without invalidating `self`.
        unsafe {
            bindings::dma_fence_get(self.fence);
            Fence::from_raw(self.fence)
        }
    }
}

impl Drop for Leaf {
    fn drop(&mut self) {
        // SAFETY: Successful collection transfers exactly one owned reference.
        unsafe { asahi_g17_put_fence(self.fence) };
    }
}

const INLINE_LEAVES: usize = 8;

/// Owned collected leaves: stack-backed for the common <= 8-leaf case (zero heap allocation),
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

/// One input fence of a submission that had not signalled without error (`<= 0`) at submit entry,
/// paired with its pre-collected leaves ([`collect_coalesced`]).
pub(crate) struct CollectedInput {
    pub(crate) head: Fence,
    pub(crate) leaves: Option<Leaves>,
}

/// Pre-unwrapped input fences of one `ASAHI_SUBMIT` ioctl.
///
/// Unwrapping container fences (`dma_fence_chain`, `dma_fence_array`, `sync_scope`) once per
/// ioctl avoids re-walking the container tree on every command of a multi-command submission
/// (when building [`Inputs`], resolving per-command firmware sources, or building partial-coverage
/// [`CommandInputs`]).
///
/// Inputs already signalled without error (`status > 0`) at collection time are omitted:
/// `DMA_FENCE_FLAG_SIGNALED_BIT` is monotonic, so they never order work or carry an error.
/// Callers still read live status on each retained `head` and `leaf` so transitions to signalled
/// or failed mid-ioctl are observed immediately.
pub(crate) struct CollectedInputs {
    raw_count: usize,
    items: KVVec<CollectedInput>,
}

impl CollectedInputs {
    /// Collects and unwraps all not-yet-cleanly-signalled input fences of one submission.
    pub(crate) fn collect(inputs: &[crate::file::SyncItem]) -> Result<Self> {
        Self::from_fences(inputs.len(), inputs.iter().filter_map(|sync| sync.fence.as_ref()))
    }

    /// Collects and unwraps an iterator of input fences, recording `raw_count` for tracing.
    pub(crate) fn from_fences<'a>(
        raw_count: usize,
        fences: impl IntoIterator<Item = &'a Fence>,
    ) -> Result<Self> {
        let mut items = KVVec::new();
        for fence in fences {
            // An input that already signalled without error orders nothing and has no status left
            // to consume. Keeping it would send a render through the scheduler thread instead of
            // inline publication: most compositor and client renders carry such buffer fences.
            if super::job::fence_status(fence) > 0 {
                continue;
            }
            let leaves = collect_coalesced(fence);
            items.push(
                CollectedInput {
                    head: fence.clone(),
                    leaves,
                },
                GFP_KERNEL_ACCOUNT,
            )?;
        }
        Ok(Self { raw_count, items })
    }

    pub(crate) fn raw_count(&self) -> usize {
        self.raw_count
    }

    pub(crate) fn len(&self) -> usize {
        self.items.len()
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.items.is_empty()
    }

    pub(crate) fn iter(&self) -> core::slice::Iter<'_, CollectedInput> {
        self.items.iter()
    }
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
    /// One unit of the queue's budget per fence the list holds, given back when the list goes.
    _charge: Option<super::queue::budget::Charge>,
}

impl Inputs {
    /// Builds [`Inputs`] from pre-unwrapped [`CollectedInputs`] without re-walking container trees.
    pub(crate) fn from_collected(
        collected: &CollectedInputs,
        budget: Option<&kernel::sync::Arc<Budget>>,
    ) -> Result<Option<kernel::sync::Arc<Self>>> {
        Self::from_collected_filtered(collected, |_| true, budget)
    }

    /// Builds [`Inputs`] from the subset of pre-unwrapped [`CollectedInputs`] selected by `keep`.
    pub(crate) fn from_collected_filtered(
        collected: &CollectedInputs,
        mut keep: impl FnMut(&Fence) -> bool,
        budget: Option<&kernel::sync::Arc<Budget>>,
    ) -> Result<Option<kernel::sync::Arc<Self>>> {
        let mut fences = KVVec::new();
        for item in collected.iter() {
            if !keep(&item.head) {
                continue;
            }
            // Keep a container's base fences (a timeline point's, an array's), so inputs that
            // share them hold each once. Inspect base leaves directly rather than polling a
            // container head (a `dma_fence_array` without enabled signaling can signal cleanly on
            // poll without copying a child's error). Where collection failed the input itself is
            // kept unless it has since signalled cleanly.
            match &item.leaves {
                Some(leaves) => {
                    for leaf in leaves.iter() {
                        // Drop leaves that signalled cleanly since `CollectedInputs::collect()`.
                        // SAFETY: `leaf` owns a live `dma_fence` reference inside `collected`.
                        if leaf.status >= 0 && unsafe { fence_status_raw(leaf.fence) } > 0 {
                            continue;
                        }
                        fences.push(leaf.clone_fence(), GFP_KERNEL_ACCOUNT)?;
                    }
                }
                None => {
                    if super::job::fence_status(&item.head) > 0 {
                        continue;
                    }
                    fences.push(item.head.clone(), GFP_KERNEL_ACCOUNT)?;
                }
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
        let _charge =
            budget.map(|budget| budget.charge(fences.len() + usize::from(merged.is_some())));
        Ok(Some(kernel::sync::Arc::new(Self { fences, merged, _charge }, GFP_KERNEL_ACCOUNT)?))
    }

    /// `None` when there is nothing to wait for. Userspace sets the count, so the list is charged
    /// to the caller and needs no contiguous pages.
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn new<'a>(
        inputs: impl IntoIterator<Item = &'a Fence>,
        budget: Option<&kernel::sync::Arc<Budget>>,
    ) -> Result<Option<kernel::sync::Arc<Self>>> {
        let collected = CollectedInputs::from_fences(0, inputs)?;
        Self::from_collected(&collected, budget)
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
/// for. When the command has no firmware sources, borrow the shared list without scanning.
#[cfg(CONFIG_KUNIT = "y")]
pub(crate) fn command_inputs<'a>(
    shared: Option<&kernel::sync::Arc<Inputs>>,
    inputs: impl Iterator<Item = &'a Fence> + Clone,
    covered: Option<impl Fn(&Fence) -> bool>,
    budget: Option<&kernel::sync::Arc<Budget>>,
) -> Result<Option<CommandInputs>> {
    let Some(shared) = shared else {
        return Ok(None);
    };
    let Some(covered) = covered else {
        return shared.for_command().map(Some);
    };
    if !inputs.clone().any(|fence| covered(fence)) {
        return Ok(Some(shared.for_command()?));
    }
    // Rare: the sources take over some inputs. Wait on the others only, in a list of its own.
    Inputs::new(inputs.filter(|fence| !covered(fence)), budget)?
        .map(|own| own.for_command())
        .transpose()
}

/// [`command_inputs`] operating on pre-unwrapped [`CollectedInputs`] so partially covered
/// commands build their own input list without re-walking container fences.
pub(crate) fn command_inputs_collected(
    shared: Option<&kernel::sync::Arc<Inputs>>,
    collected: &CollectedInputs,
    covered: Option<impl Fn(&Fence) -> bool>,
    budget: Option<&kernel::sync::Arc<Budget>>,
) -> Result<Option<CommandInputs>> {
    let Some(shared) = shared else {
        return Ok(None);
    };
    let Some(covered) = covered else {
        return shared.for_command().map(Some);
    };
    if !collected.iter().any(|item| covered(&item.head)) {
        return Ok(Some(shared.for_command()?));
    }
    Inputs::from_collected_filtered(collected, |fence| !covered(fence), budget)?
        .map(|own| own.for_command())
        .transpose()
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

/// Converted sources still behind a pending host timestamp publication of their own queue
/// (Hop C Stage C2). The consumer converts them anyway and keeps the two host-side guarantees
/// that publication gave:
///
/// - `links`: the sources' pending publications. The consumer's own publication is chained
///   behind them, so its public fence signals only after their timestamp writers' host writes,
///   and their inherited failures reach it (`Publication::predecessor_done`).
/// - `timestamp_waits`: the completion fences of those timestamp writers. A consumer that reads
///   or resets queries on the GPU waits for them on the host (as a same-queue one does,
///   `queue::collect_timestamp_waits`), and every consumer inherits them for its own queue.
///
/// `submissions` names the chained sources, whose publication may still be pending when the
/// consumer is published.
pub(super) struct Chain {
    pub(super) links: KVec<Arc<super::completion::Publication>>,
    pub(super) timestamp_waits: KVec<Fence>,
    pub(super) submissions: KVec<Arc<Submission>>,
}

impl Chain {
    pub(super) const fn new() -> Self {
        Self { links: KVec::new(), timestamp_waits: KVec::new(), submissions: KVec::new() }
    }

    /// Chains `submission` if a publication of its queue is still pending: `Ok(true)` if so,
    /// `Ok(false)` if nothing is pending any more, an error if it cannot (the caller keeps its
    /// host wait).
    pub(super) fn add(&mut self, submission: &Arc<Submission>) -> Result<bool> {
        if self.submissions.iter().any(|known| Arc::ptr_eq(known, submission)) {
            return Ok(true);
        }
        self.submissions.reserve(1, GFP_KERNEL)?;
        if !submission.pending_publication_links(&mut self.links, &mut self.timestamp_waits)? {
            return Ok(false);
        }
        self.submissions.push_within_capacity(submission.clone()).map_err(|_| ENOMEM)?;
        CHAINED.fetch_add(1, Ordering::Relaxed);
        Ok(true)
    }
}

/// Whether a source that [`Submission::source_status`] reported `retired` needs nothing more
/// from a consumer. Retirement is set when the last member retires on the GPU, but a member
/// behind a pending host timestamp publication of its queue completes publicly only after that
/// publication: the consumer must still chain behind it ([`Chain`]).
pub(super) fn retired_source_complete(
    retired: bool,
    pending_publication: impl FnOnce() -> bool,
) -> bool {
    retired && !pending_publication()
}

#[pin_data]
pub(super) struct Sources {
    inputs: KVec<Fence>,
    publication_waits: KVec<Fence>,
    pub(super) sources: KVec<Source>,
    coalesced_errors: KVec<Arc<Submission>>,
    /// See [`Chain`]. The links go to the consumer's publication at enqueue
    /// ([`Self::take_links`]); nothing here retains them afterwards.
    #[pin]
    links: Mutex<KVec<Arc<super::completion::Publication>>>,
    chained_timestamp_waits: KVec<Fence>,
    chained: KVec<Arc<Submission>>,
    #[pin]
    holds: Mutex<KVec<Hold>>,
}
impl Sources {
    pub(super) fn new(
        inputs: KVec<Fence>,
        sources: KVec<Source>,
        coalesced_errors: KVec<Arc<Submission>>,
        publication_waits: KVec<Fence>,
        chain: Chain,
    ) -> Result<Arc<Self>> {
        CONVERTED.fetch_add(1, Ordering::Relaxed);
        if !publication_waits.is_empty() { PENDING.fetch_add(1, Ordering::Relaxed); }
        let Chain { links, timestamp_waits: chained_timestamp_waits, submissions: chained } = chain;
        Arc::pin_init(pin_init!(Self {
            inputs, sources, coalesced_errors, publication_waits,
            links <- new_mutex!(links, "G17 source publication links"),
            chained_timestamp_waits, chained,
            holds <- new_mutex!(KVec::new(), "G17 source binding loans"),
        }), GFP_KERNEL)
    }
    /// The pending publications the consumer's own publication must be chained behind. Taken
    /// once, by the consumer's enqueue.
    pub(super) fn take_links(&self) -> KVec<Arc<super::completion::Publication>> {
        core::mem::take(&mut *self.links.lock())
    }
    /// The completion fences of the host timestamp writers the chained sources wait for.
    pub(super) fn chained_timestamp_waits(&self) -> &[Fence] { &self.chained_timestamp_waits }
    /// Whether `submission` was converted behind a pending publication of its queue, so its
    /// publication may still be pending when the consumer is published (see [`Chain`]).
    pub(super) fn is_chained(&self, submission: &Arc<Submission>) -> bool {
        self.chained.iter().any(|known| Arc::ptr_eq(known, submission))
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
/// Sources converted behind a pending host publication of their queue ([`Chain`]).
static CHAINED: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
pub(super) fn pending_count() -> u64 { PENDING.load(Ordering::Relaxed) }
pub(super) fn chained_count() -> u64 { CHAINED.load(Ordering::Relaxed) }
pub(super) fn note_published() { PUBLISHED.fetch_add(1, Ordering::Relaxed); }
pub(super) fn counters() -> (u64, u64) {
    (CONVERTED.load(Ordering::Relaxed), PUBLISHED.load(Ordering::Relaxed))
}

/// Why an input of a compute command stayed a host (scheduler) wait instead of a firmware wait
/// on its producer's kick. Counted per refused command or input; diagnostics only, reported in
/// the capacity view as `fw_inputs_refused`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum Refusal {
    /// The waiting command is a render on a board or context without shared-execution render
    /// firmware input waits.
    ConsumerRender = 0,
    /// The waiting command writes timestamps the host publishes.
    ConsumerOutputs,
    /// The waiting command's own prefix holds unfinished render work, a pending publication or
    /// a failure of its queue.
    ConsumerPrefix,
    /// A leaf is not an output fence of this driver.
    Foreign,
    /// The producing ioctl carried more than one command.
    ProducerMulti,
    /// The producing command writes timestamps the host publishes.
    ProducerOutputs,
    /// The producing compute command did not declare a visible completion.
    ProducerNotVisible,
    /// The producing command waited behind a pending host publication of its own queue.
    ProducerPending,
    /// The producing command is a render on a board or context without shared-execution render
    /// sources.
    ProducerRender,
    /// The producer belongs to another VM.
    OtherVm,
    /// The producer or an input already failed.
    Failed,
    /// Collection or bookkeeping could not allocate, or a command named too many sources.
    Collect,
    /// A recovery is pending or the device crashed.
    Recovery,
    /// The producer has not been handed to its scheduler yet.
    Unscheduled,
}

impl Refusal {
    pub(crate) const COUNT: usize = Refusal::Unscheduled as usize + 1;
    pub(crate) const NAMES: [&'static str; Self::COUNT] = [
        "consumer_render", "consumer_outputs", "consumer_prefix", "foreign", "producer_multi",
        "producer_outputs", "producer_not_visible", "producer_pending", "producer_render",
        "other_vm", "failed", "collect", "recovery", "unscheduled",
    ];
    const ALL: [Self; Self::COUNT] = [
        Self::ConsumerRender, Self::ConsumerOutputs, Self::ConsumerPrefix, Self::Foreign,
        Self::ProducerMulti, Self::ProducerOutputs, Self::ProducerNotVisible,
        Self::ProducerPending, Self::ProducerRender, Self::OtherVm, Self::Failed, Self::Collect,
        Self::Recovery, Self::Unscheduled,
    ];
    /// The refusal stored as `value` by [`Refusal::to_u8`]; [`Refusal::Foreign`] otherwise.
    pub(crate) fn from_u8(value: u8) -> Self {
        Self::ALL.get(usize::from(value)).copied().unwrap_or(Self::Foreign)
    }
    pub(crate) const fn to_u8(self) -> u8 {
        self as u8
    }
}

static REFUSED: [core::sync::atomic::AtomicU64; Refusal::COUNT] =
    [const { core::sync::atomic::AtomicU64::new(0) }; Refusal::COUNT];
/// Render producers a compute consumer named in firmware.
static RENDER_SOURCES: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
/// Multi-command producers a compute consumer named in firmware.
static MULTI_SOURCES: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
/// Consumers that converted at least one firmware source while keeping another input on the host.
static PARTIAL: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);

pub(super) fn note_refusal(refusal: Refusal) {
    REFUSED[refusal as usize].fetch_add(1, Ordering::Relaxed);
}
/// [`note_refusal`] for an `Option`-returning collector: always `None`.
pub(super) fn refuse<T>(refusal: Refusal) -> Option<T> {
    note_refusal(refusal);
    None
}
pub(super) fn refusals() -> [u64; Refusal::COUNT] {
    core::array::from_fn(|index| REFUSED[index].load(Ordering::Relaxed))
}
pub(super) fn note_render_source() { RENDER_SOURCES.fetch_add(1, Ordering::Relaxed); }
pub(super) fn render_source_count() -> u64 { RENDER_SOURCES.load(Ordering::Relaxed) }
pub(super) fn note_multi_source() { MULTI_SOURCES.fetch_add(1, Ordering::Relaxed); }
pub(super) fn multi_source_count() -> u64 { MULTI_SOURCES.load(Ordering::Relaxed) }
pub(super) fn note_partial() { PARTIAL.fetch_add(1, Ordering::Relaxed); }
pub(super) fn partial_count() -> u64 { PARTIAL.load(Ordering::Relaxed) }

/// Whether the output fence of a one-command ioctl may be waited for in firmware by a compute
/// command of another queue of its VM (a firmware source), or why not.
///
/// - A command whose timestamps the host writes completes only after that publication: a
///   firmware wait on its kick would end before them.
/// - A command behind a pending host publication of its own queue may become visible to
///   consumers before its predecessors' timestamps.
/// - Where completion is reported before a weak compute tail's writes are visible
///   (`visible_required`), a compute command must end with the strong memory-scoped flush
///   (DRM_ASAHI_COMPUTE_VISIBLE_COMPLETION).
/// - A render's fragment kick may be waited for by another logical queue only where cross-context
///   cache visibility is guaranteed (shared UAT execution contexts or a memory-scope write-back
///   at fragment completion, `render_sources`). On M5 with per-VM `exec_share`, `render_sources`
///   is enabled only for queues participating in an execution share, and consumers further require
///   `same_execution` (matching non-zero `execution_share_id`).
pub(crate) fn source_eligibility(
    compute: bool,
    visible_completion: bool,
    has_outputs: bool,
    pending_publication: bool,
    visible_required: bool,
    render_sources: bool,
) -> core::result::Result<(), Refusal> {
    if has_outputs {
        return Err(Refusal::ProducerOutputs);
    }
    if pending_publication {
        return Err(Refusal::ProducerPending);
    }
    if compute {
        if visible_completion || !visible_required {
            Ok(())
        } else {
            Err(Refusal::ProducerNotVisible)
        }
    } else if render_sources {
        Ok(())
    } else {
        Err(Refusal::ProducerRender)
    }
}

/// Whether a submission's output fence (one or more commands) may be waited for in firmware by a
/// compute command of another queue of its VM, returning its member count or the first reason
/// it cannot.
///
/// An aggregate fence signals only once every command in the submission has completed, so every
/// member must individually satisfy [`source_eligibility`].
pub(crate) fn submission_source_eligibility<I>(
    commands: I,
    visible_required: bool,
    render_sources: bool,
) -> core::result::Result<u8, Refusal>
where
    I: IntoIterator<Item = (bool, bool, bool, bool)>,
{
    let mut count: usize = 0;
    for (compute, visible_completion, has_outputs, pending_publication) in commands {
        source_eligibility(
            compute,
            visible_completion,
            has_outputs,
            pending_publication,
            visible_required,
            render_sources,
        )?;
        count = count.checked_add(1).ok_or(Refusal::ProducerMulti)?;
    }
    if count == 0 {
        return Err(Refusal::ProducerMulti);
    }
    u8::try_from(count).map_err(|_| Refusal::ProducerMulti)
}

/// Whether a compute command's own queue prefix allows converting its input fences into firmware
/// waits: the ordering must have produced no host wait and no covered failure. Covered same-queue
/// renders ordered in firmware do not block conversion.
pub(crate) const fn consumer_prefix_allows_sources(
    has_host_waits: bool,
    has_covered_failure: bool,
) -> bool {
    !has_host_waits && !has_covered_failure
}

/// Whether any input of a command is still unsignalled: only then is a refusal to convert its
/// inputs worth counting.
pub(super) fn has_pending_input(inputs: &CollectedInputs) -> bool {
    inputs.iter().any(|item| match &item.leaves {
        Some(leaves) => leaves.iter().any(|leaf| {
            // SAFETY: `leaf` owns a live `dma_fence` reference inside `inputs`.
            leaf.status == 0 && unsafe { fence_status_raw(leaf.fence) } == 0
        }),
        None => fence_status(&item.head) == 0,
    })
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
    fn source_eligibility_keeps_compute_rules_and_gates_renders() {
        use super::{source_eligibility as eligible, Refusal};
        // Compute: unchanged from the single-command rule.
        assert_eq!(eligible(true, true, false, false, true, false), Ok(()));
        assert_eq!(eligible(true, false, false, false, false, false), Ok(()));
        assert_eq!(eligible(true, false, false, false, true, true), Err(Refusal::ProducerNotVisible));
        // Renders only where the board takes render sources.
        assert_eq!(eligible(false, false, false, false, true, true), Ok(()));
        assert_eq!(eligible(false, false, false, false, true, false), Err(Refusal::ProducerRender));
        // Host-published timestamps and pending publications refuse either engine.
        assert_eq!(eligible(false, false, true, false, true, true), Err(Refusal::ProducerOutputs));
        assert_eq!(eligible(true, true, false, true, true, true), Err(Refusal::ProducerPending));
        for value in 0..=Refusal::COUNT as u8 {
            let refusal = Refusal::from_u8(value);
            if usize::from(value) < Refusal::COUNT {
                assert_eq!(refusal.to_u8(), value);
            } else {
                assert_eq!(refusal, Refusal::Foreign);
            }
        }
        // Multi-command and mixed render+compute submissions.
        assert_eq!(
            super::submission_source_eligibility([(false, false, false, false); 2], true, true),
            Ok(2)
        );
        assert_eq!(
            super::submission_source_eligibility(
                [
                    (false, false, false, false),
                    (true, true, false, false),
                    (false, false, false, false),
                ],
                true,
                true,
            ),
            Ok(3)
        );
        assert_eq!(
            super::submission_source_eligibility(
                [(false, false, false, false), (true, false, false, false)],
                true,
                true,
            ),
            Err(Refusal::ProducerNotVisible)
        );
        assert_eq!(
            super::submission_source_eligibility(
                [(false, false, false, false), (false, false, true, false)],
                true,
                true,
            ),
            Err(Refusal::ProducerOutputs)
        );
        assert_eq!(
            super::submission_source_eligibility([(false, false, false, false); 2], true, false),
            Err(Refusal::ProducerRender)
        );
        assert_eq!(
            super::submission_source_eligibility(core::iter::empty(), true, true),
            Err(Refusal::ProducerMulti)
        );
        assert!(super::consumer_prefix_allows_sources(false, false));
        assert!(!super::consumer_prefix_allows_sources(true, false));
        assert!(!super::consumer_prefix_allows_sources(false, true));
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
        let inputs = Inputs::new(fences.iter(), None).unwrap().unwrap();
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
    fn a_submissions_inputs_are_charged_once_until_its_last_command_goes() {
        let contexts = contexts();
        let fences = unsignalled(&contexts, 64);
        let budget = crate::g17::queue::budget::Budget::new().unwrap();
        let inputs = Inputs::new(fences.iter(), Some(&budget)).unwrap().unwrap();
        // 64 fences and the merged one, however many commands share them.
        assert_eq!(budget.used(), 65);
        let first = inputs.for_command().unwrap();
        let second = inputs.for_command().unwrap();
        assert_eq!(budget.used(), 65);
        drop((inputs, first));
        assert_eq!(budget.used(), 65);
        drop(second);
        assert_eq!(budget.used(), 0);
    }

    #[test]
    fn a_few_inputs_stay_separate_dependencies() {
        let contexts = contexts();
        let fences = unsignalled(&contexts, MERGED_DEPENDENCIES);
        let inputs = Inputs::new(fences.iter(), None).unwrap().unwrap();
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
        let inputs = Inputs::new(core::iter::repeat(&fence).take(100), None).unwrap().unwrap();
        assert_eq!(inputs.fences().len(), 1);
        assert_eq!(inputs.fences()[0].raw(), fence.raw());
    }

    #[test]
    fn points_of_one_timeline_keep_the_latest() {
        let contexts = contexts();
        let earlier = Fence::from_fence(&contexts.new_fence(0, CompletionFence).unwrap());
        let later = Fence::from_fence(&contexts.new_fence(0, CompletionFence).unwrap());
        let other = Fence::from_fence(&independent(&contexts).unwrap());
        let inputs = Inputs::new([&later, &other, &earlier], None).unwrap().unwrap();
        assert_eq!(inputs.fences().len(), 2);
        assert!(inputs.fences().iter().any(|fence| fence.raw() == later.raw()));
        assert!(inputs.fences().iter().any(|fence| fence.raw() == other.raw()));
    }

    #[test]
    fn a_container_is_kept_as_its_base_fences() {
        let contexts = contexts();
        let fences = unsignalled(&contexts, 2);
        let array = merge(&fences).unwrap();
        let inputs = Inputs::new([&array, &fences[0], &fences[1]], None).unwrap().unwrap();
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
        let sources = Sources::new(heads, KVec::new(), KVec::new(), KVec::new(), Chain { links: KVec::new(), timestamp_waits: KVec::new(), submissions: KVec::new() }).unwrap();
        // The submission keeps the container's base fences, which the sources do not list.
        let inputs = Inputs::new(core::iter::once(&container), None).unwrap().unwrap();
        assert!(inputs.fences().iter().all(|fence| !sources.contains_input(fence)));
        // Coverage is decided on the inputs as passed, so the command still waits on none.
        let covered = |fence: &Fence| sources.contains_input(fence);
        assert!(command_inputs(Some(&inputs), core::iter::once(&container), Some(covered), None).unwrap().is_none());
        // With an input the sources leave, the command waits on that one only, in its own list.
        let other = Fence::from_fence(&independent(&contexts).unwrap());
        let both = Inputs::new([&container, &other], None).unwrap().unwrap();
        let own = command_inputs(Some(&both), [&container, &other].into_iter(), Some(covered), None)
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
        let inputs = Inputs::new([&later, &failed], None).unwrap().unwrap();
        assert_eq!(inputs.fences().len(), 2);
    }

    #[test]
    fn signalled_inputs_are_left_out() {
        let contexts = contexts();
        let done = independent(&contexts).unwrap();
        done.signal();
        let done = Fence::from_fence(&done);
        assert!(Inputs::new(core::iter::once(&done), None).unwrap().is_none());
        let failed = independent(&contexts).unwrap();
        failed.set_error(EIO);
        failed.signal();
        let failed = Fence::from_fence(&failed);
        // A failed input keeps its status for the command to consume.
        let inputs = Inputs::new([&done, &failed], None).unwrap().unwrap();
        assert_eq!(inputs.fences().len(), 1);
        assert_eq!(inputs.fences()[0].raw(), failed.raw());
    }

    #[test]
    fn collected_inputs_reuses_unwrapped_leaves_and_observes_mid_submit_transitions() {
        let contexts = contexts();
        let done = independent(&contexts).unwrap();
        done.signal();
        let done = Fence::from_fence(&done);

        let a_uf = independent(&contexts).unwrap();
        let b_uf = independent(&contexts).unwrap();
        let c_uf = independent(&contexts).unwrap();
        let a = Fence::from_fence(&a_uf);
        let b = Fence::from_fence(&b_uf);
        let c = Fence::from_fence(&c_uf);
        let container_ab = merge(&[a.clone(), b.clone()]).unwrap();

        // Collect once for a multi-command submit: already-signalled `done` is omitted, while
        // `container_ab` and `c` are unwrapped once.
        let collected = CollectedInputs::from_fences(3, [&done, &container_ab, &c]).unwrap();
        assert_eq!(collected.raw_count(), 3);
        assert_eq!(collected.len(), 2);
        assert!(has_pending_input(&collected));

        let shared = Inputs::from_collected(&collected, None).unwrap().unwrap();
        assert_eq!(shared.fences().len(), 3);

        // Command 1 has no firmware sources -> shares `shared` directly.
        let cmd1 = command_inputs_collected(
            Some(&shared),
            &collected,
            None::<fn(&Fence) -> bool>,
            None,
        )
        .unwrap()
        .unwrap();
        assert!(cmd1.shares_with(&shared.for_command().unwrap()));

        // Command 2 converts `container_ab` only -> waits on `c` only, without re-unwrapping.
        let mut heads = KVec::new();
        heads.push(container_ab.clone(), GFP_KERNEL).unwrap();
        let sources = Sources::new(heads, KVec::new(), KVec::new(), KVec::new(), Chain::new()).unwrap();
        let covered = |fence: &Fence| sources.contains_input(fence);
        let cmd2 = command_inputs_collected(Some(&shared), &collected, Some(covered), None)
            .unwrap()
            .unwrap();
        assert!(!cmd2.shares_with(&cmd1));
        assert_eq!(cmd2.fences().len(), 1);
        assert_eq!(cmd2.fences()[0].raw(), c.raw());

        // Mid-submit transition: `c` signals cleanly before Command 3.
        c_uf.signal();
        let cmd3 = command_inputs_collected(Some(&shared), &collected, Some(covered), None).unwrap();
        assert!(cmd3.is_none());

        // Mid-submit failure: `b` fails with EIO, `a` signals cleanly. An uncovered command built
        // from the same `CollectedInputs` drops clean `a` and retains failed `b`.
        a_uf.signal();
        b_uf.set_error(EIO);
        b_uf.signal();
        let after = Inputs::from_collected(&collected, None).unwrap().unwrap();
        assert_eq!(after.fences().len(), 1);
        assert_eq!(after.fences()[0].raw(), b.raw());
        assert_eq!(fence_status(&after.fences()[0]), EIO.to_errno());
        assert!(!has_pending_input(&collected));
    }
}
