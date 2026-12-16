// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Immutable submissions and the DRM scheduler boundary for independent engines.

use super::{
    command::Validated,
    completion::Completion,
    context::Context,
    fence::{InlineFences, InlineVec},
};
use crate::driver::AsahiDrmDevice;
use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU64, AtomicU8, Ordering};
use kernel::{
    bindings, c_str,
    cpumask::{Cpumask, CpumaskVar},
    dma_fence::{Fence, FenceContexts, RawDmaFence, UserFence},
    drm::sched,
    new_mutex,
    prelude::*,
    sync::{Arc, Mutex, UniqueArc},
    workqueue,
};

pub(super) const TIMEOUT_MS: kernel::time::Msecs = super::timeout::POLL_MS;
/// Each physical pair of a logical render queue holds `RENDER_DEPTH` commands
/// in its active ring, so a queue gets that many credits per pair it may hold
/// ([`Backend::render_pairs`]). A deeper scheduler would only park run_job in
/// admission until a retirement; the scheduler waits for the credit instead.
const RENDER_CREDITS: u32 = crate::hw::t8140::queues::RENDER_DEPTH as u32;
const COMPUTE_CREDITS: u32 = crate::hw::t8140::queues::COMPUTE_DEPTH as u32;
/// drm_sched deduplicates a job's dependencies by fence context with a scan of
/// all earlier ones per add. Completion fences each own a context, so a command
/// behind a long frontier (about 120 of them under Astro Bot) made every submit
/// quadratic, about 1 ms of CPU. Past this many, the scheduler waits on one
/// merged fence instead: the same wait, while status checks keep each fence.
pub(crate) const MERGED_DEPENDENCIES: usize = 8;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Engine {
    Render,
    Compute,
}

impl Engine {
    pub(crate) fn of(command: &Validated) -> Self {
        match command {
            Validated::Render { .. } => Self::Render,
            Validated::Compute { .. } => Self::Compute,
        }
    }

    pub(crate) fn index(self) -> usize {
        match self {
            Self::Render => 0,
            Self::Compute => 1,
        }
    }
}

/// Logical sequence numbers do not wrap with firmware timestamps. A zero barrier
/// includes preceding ioctls; the sentinel leaves only an explicit historical prefix.
#[derive(Clone, Copy)]
pub(crate) struct Order {
    pub(crate) sequence: u64,
    pub(crate) wait_through: [Option<u64>; 2],
    /// What a render's tiling half waits on: `wait_through` unless the command
    /// carries its own, never later, tiling prefixes.
    pub(crate) tiling_wait_through: [Option<u64>; 2],
}

impl Order {
    pub(crate) fn new(
        base: [u64; 2],
        preceding: [u16; 2],
        barriers: [u16; 2],
        prior: [u64; 2],
        engine: Engine,
    ) -> Result<Self> {
        let mut sequences = [0; 2];
        let mut wait_through = [None; 2];
        for index in 0..2 {
            // Earlier commands in this ioctl are not historical commands.
            if prior[index] > base[index] {
                return Err(EINVAL);
            }
            sequences[index] = base[index]
                .checked_add(u64::from(preceding[index]))
                .and_then(|value| value.checked_add(1))
                .ok_or(EOVERFLOW)?;
            if barriers[index] != u16::MAX {
                if barriers[index] > preceding[index] {
                    return Err(EINVAL);
                }
                wait_through[index] = Some(
                    base[index]
                        .checked_add(u64::from(barriers[index]))
                        .ok_or(EOVERFLOW)?,
                );
            }
            if prior[index] != 0 {
                wait_through[index] = Some(
                    wait_through[index].map_or(prior[index], |last| last.max(prior[index])),
                );
            }
        }
        Ok(Self {
            sequence: sequences[engine.index()],
            wait_through,
            tiling_wait_through: wait_through,
        })
    }

    /// Give the tiling half the narrower prefixes of `tiling`, which resolves the
    /// command's tail against the same ioctl position.
    pub(crate) fn narrow_tiling(&mut self, tiling: &Self) -> Result {
        for index in 0..2 {
            if tiling.wait_through[index].unwrap_or(0) > self.wait_through[index].unwrap_or(0) {
                return Err(EINVAL);
            }
        }
        self.tiling_wait_through = tiling.wait_through;
        Ok(())
    }

    pub(crate) fn contains(prefix: Option<u64>, sequence: u64) -> bool {
        sequence != 0 && prefix.is_some_and(|last| sequence <= last)
    }
}

pub(crate) struct Packet {
    pub(crate) id: u64,
    pub(crate) context: Arc<Context>,
    pub(crate) command: Validated,
    pub(crate) order: Order,
    pub(crate) completion: Arc<Completion>,
    pub(crate) footprint: Option<Arc<super::hazard::Footprint>>,
    /// A compute command's hold on its owner's spare compute backing.
    _claim: Option<super::context::ComputeClaim>,
    /// A render command's hold on its context's armed render pool.
    _render_claim: Option<super::freelist::RenderClaim>,
    /// Number of render passes in the submit ioctl that created this packet.
    pub(crate) batch_renders: u16,
    /// True if this render belongs to an independent multi-render burst in its
    /// submit ioctl and may spread across a two-pair owner's sibling render pair.
    pub(crate) independent_burst: bool,
    inputs: InlineFences,
    /// The submission's own input fences ([`super::sync_input::Inputs`]), unless compute sources
    /// take them over in firmware.
    shared_inputs: Option<super::sync_input::CommandInputs>,
    /// The other engine's producers this packet waits for in firmware, checked for failure
    /// through that engine's failure log instead of one fence each.
    producers: Option<Producers>,
    publication: AtomicU8,
    cancelled: AtomicBool,
    early: AtomicI32,
    backlog: AtomicBool,
    /// When the job's watchdog allowance ends (host ns, [`super::timeout::Allowance::end`]):
    /// zero under the default allowance, `u64::MAX` for a longer one not yet placed.
    allowance_end: AtomicU64,
    /// Its queue's budget units for this state ([`super::queue::budget`]).
    _charge: super::queue::budget::Charge,
    /// Another VM's watchdog took the rest of the allowance away
    /// ([`super::timeout::Verdict::forfeits`]).
    forfeited: AtomicBool,
    /// The publication of the command this job was first excused behind
    /// ([`super::timeout::Verdict::first_excuse`]); zero before that.
    first_excuse: AtomicU64,
    /// The command's place in the order both engines publish in
    /// ([`super::port::Port::next_publication`]), zero until it is published. The watchdog
    /// compares it with the newest publication that retired ([`super::timeout::overtaken`]).
    ordinal: AtomicU64,
}

impl Packet {
    #[expect(
        clippy::too_many_arguments,
        reason = "Packet captures the validated command, ordering, batch size, and fence inputs."
    )]
    pub(crate) fn new(
        id: u64,
        context: Arc<Context>,
        command: &mut Option<Validated>,
        order: Order,
        completion: Arc<Completion>,
        footprint: Option<Arc<super::hazard::Footprint>>,
        batch_renders: u16,
        independent_burst: bool,
        inputs: InlineFences,
        shared_inputs: Option<super::sync_input::CommandInputs>,
        producers: Option<Producers>,
        claim: Option<super::context::ComputeClaim>,
        render_claim: Option<super::freelist::RenderClaim>,
        charge: super::queue::budget::Charge,
    ) -> Result<Arc<Self>> {
        if command.is_none() {
            return Err(EINVAL);
        }
        // Allocated first and written in place from the queue's pending entry so the
        // validated command is moved directly into the packet rather than copied through
        // submit and enqueue frames.
        let packet = UniqueArc::new_uninit(GFP_KERNEL)?;
        let packet = packet.init_with(try_init!(Self {
            id,
            context,
            command: command.take().ok_or(EINVAL)?,
            order,
            completion,
            footprint,
            _claim: claim,
            _render_claim: render_claim,
            batch_renders,
            independent_burst,
            inputs,
            shared_inputs,
            producers,
            publication: AtomicU8::new(0),
            cancelled: AtomicBool::new(false),
            early: AtomicI32::new(0),
            backlog: AtomicBool::new(false),
            allowance_end: AtomicU64::new(0),
            _charge: charge,
            forfeited: AtomicBool::new(false),
            first_excuse: AtomicU64::new(0),
            ordinal: AtomicU64::new(0),
        }? Error))?;
        Ok(packet.into())
    }

    /// Its own watchdog still renews the job for the allowance its queue asked for at `now`
    /// ([`super::timeout::Head::excused`]).
    pub(crate) fn within_allowance(&self, now: u64) -> bool {
        !self.forfeited.load(Ordering::Relaxed) && now < self.allowance_end.load(Ordering::Relaxed)
    }

    /// Ends the job's allowance and every other renewal its own watchdog would grant it
    /// ([`super::timeout::Verdict::forfeits`]): its next expiry goes straight to the
    /// attribution. Returns whether the job had not lost them already.
    pub(crate) fn forfeit_allowance(&self) -> bool {
        !self.forfeited.swap(true, Ordering::Relaxed)
    }

    /// Whether another VM's watchdog took the job's allowance away.
    pub(crate) fn allowance_forfeited(&self) -> bool {
        self.forfeited.load(Ordering::Relaxed)
    }

    /// Records the command the job was first excused behind (`published`), once.
    pub(crate) fn note_first_excuse(&self, published: u64) {
        let _ = self.first_excuse.compare_exchange(0, published, Ordering::Relaxed,
            Ordering::Relaxed);
    }

    /// The command the job was first excused behind; zero if none.
    pub(crate) fn first_excuse(&self) -> u64 {
        self.first_excuse.load(Ordering::Relaxed)
    }

    pub(crate) fn engine(&self) -> Engine {
        Engine::of(&self.command)
    }

    /// Replay holds the device mutex. Its original inputs were satisfied before
    /// first publication; never sleep on a fence that needs event service here.
    pub(crate) fn check_replay_dependencies(&self) -> Result {
        for fence in self.inputs() {
            super::dependency::replay_status(fence_status(fence))?;
        }
        self.check_firmware_producers()?;
        self.completion.check_source_inputs()?;
        Ok(())
    }

    /// Scheduler dependency readiness includes failed fences. Consume the actual
    /// status before publication, and retain the references through that check.
    pub(crate) fn check_dependencies(&self) -> Result {
        let polls = if self.command.long_job() { 5 } else { 1 };
        let deadline = super::now_ns().saturating_add(u64::from(TIMEOUT_MS) * polls * 1_000_000);
        for fence in self.inputs() {
            loop {
                if self.cancel_requested() || self.completion.status().get() != 0 {
                    return Err(ECANCELED);
                }
                if fence_status(fence) != 0 { break; }
                if super::now_ns() >= deadline { return Err(ECANCELED); }
                // SAFETY: The retained fence owns the pointer throughout the bounded wait.
                let waited = unsafe {
                    bindings::dma_fence_wait_timeout(
                        fence.raw(),
                        true,
                        kernel::time::msecs_to_jiffies(10) as isize,
                    )
                };
                // An interrupted wait is not a producer failure.
                if waited < 0 {
                    return Err(Error::from_errno(waited as i32));
                }
                if waited > 0 { break; }
            }
            check_status(fence)?;
        }
        self.check_firmware_producers()?;
        self.completion.check_source_inputs()?;
        Ok(())
    }

    /// Producers this packet waits for in firmware (another engine's commands that
    /// were published, not complete, when it was scheduled). Checked before
    /// publication, and again at retirement: a producer that fails after this
    /// packet was published fails it too, although the firmware ran it.
    pub(crate) fn check_firmware_producers(&self) -> Result {
        match &self.producers {
            Some(producers) if producers.log.failed(producers.since, producers.prefix) => {
                Err(super::dependency::PRODUCER_FAILED)
            }
            _ => Ok(()),
        }
    }

    /// Dependency-bearing packets remain on the scheduler publication path.
    pub(crate) fn has_dependencies(&self) -> bool {
        self.inputs().next().is_some() || self.producers.is_some()
    }

    /// The fences checked on the host before publication: the command's own, then its
    /// submission's inputs.
    fn inputs(&self) -> impl Iterator<Item = &Fence> {
        let shared = self.shared_inputs.as_ref().map_or(&[][..], |inputs| inputs.fences());
        Iterator::chain(self.inputs.iter(), shared)
    }

    /// Host-waited inputs keep a packet on the scheduler publication path;
    /// already-published cross-engine firmware producers do not.
    pub(crate) fn has_host_dependencies(&self) -> bool {
        self.inputs().next().is_some()
    }

    /// True if any host-waited input fence has already signalled with an error.
    pub(crate) fn has_failed_input(&self) -> bool {
        self.inputs().any(|fence| fence_status(fence) < 0)
    }

    pub(crate) fn begin_publication(&self) -> bool {
        self.publication
            .compare_exchange(0, 1, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
    }
    /// Gives up a claim taken from the submitting ioctl before the job was
    /// pushed: nothing became visible, and the scheduler claims it again.
    pub(crate) fn abandon_publication(&self) {
        let _ = self
            .publication
            .compare_exchange(1, 0, Ordering::AcqRel, Ordering::Acquire);
    }
    pub(crate) fn mark_published(&self) {
        self.publication.store(2, Ordering::Release);
    }
    /// Records the command's publication ordinal; a replay records its new one.
    pub(crate) fn note_ordinal(&self, published: u64) {
        self.ordinal.store(published, Ordering::Relaxed);
    }
    /// The command's publication ordinal, zero before its first publication.
    pub(crate) fn ordinal(&self) -> u64 {
        self.ordinal.load(Ordering::Relaxed)
    }
    pub(crate) fn is_published(&self) -> bool {
        self.publication.load(Ordering::Acquire) == 2
    }
    /// A published group retired by firmware without executing is published
    /// again from the same packet. Publication state returns to "begun", and
    /// its admission hazard record drops the discarded fragment kick until it
    /// republishes or retires.
    pub(crate) fn reset_publication_for_replay(&self) {
        self.publication.store(1, Ordering::Release);
        self.completion.note_render_parked_for_replay();
    }
    pub(crate) fn cancel_requested(&self) -> bool {
        self.cancelled.load(Ordering::Acquire)
    }
    pub(crate) fn request_cancel(&self) -> bool {
        self.cancelled.store(true, Ordering::Release);
        self.completion.clear_source_published();
        self.publication
            .compare_exchange(0, 3, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
    }
    pub(crate) fn set_early_result(&self, result: Result) {
        self.early.store(
            result.map_or_else(|error| error.to_errno(), |()| 1),
            Ordering::Release,
        );
    }
    pub(crate) fn early_result(&self) -> Option<Result> {
        match self.early.load(Ordering::Acquire) {
            0 => None,
            1 => Some(Ok(())),
            error => Some(Err(Error::from_errno(error))),
        }
    }
    pub(crate) fn count_backlog(&self) {
        self.backlog.store(true, Ordering::Release);
    }
    pub(crate) fn take_backlog(&self) -> bool {
        self.backlog.swap(false, Ordering::AcqRel)
    }
}

/// The other engine's producers a packet waits for in firmware: every command of that engine
/// within `prefix` that had not finished when the packet was accepted. Any of them failing after
/// `since` failures had been noted in `log` fails the packet, as checking each one's fence did.
pub(crate) struct Producers {
    pub(crate) log: Arc<super::dependency::FailureLog>,
    pub(crate) since: u64,
    pub(crate) prefix: Option<u64>,
}

pub(crate) fn fence_status(fence: &Fence) -> i32 {
    super::sync_input::fence_status(fence)
}

/// Lockless status query for explicitly signalled G17 completion fences
/// (`CompletionFence`), which have no `ops->signaled` polling callback.
pub(crate) fn completion_fence_status(fence: &Fence) -> i32 {
    unsafe extern "C" {
        fn asahi_g17_completion_fence_status(fence: *mut bindings::dma_fence) -> i32;
    }
    // SAFETY: The owned fence keeps the live private completion fence alive for this read.
    unsafe { asahi_g17_completion_fence_status(fence.raw()) }
}

fn check_status(fence: &Fence) -> Result {
    let status = fence_status(fence);
    if status < 0 {
        Err(super::dependency::PRODUCER_FAILED)
    } else {
        Ok(())
    }
}

/// Minimal per-submit inline doorbell lifecycle for [`InlineDoorbellGuard`].
pub(crate) trait InlineDoorbellBackend {
    /// Per-submit inline doorbell coalescing state.
    type InlineDoorbell;
    fn begin_inline_doorbells(&self) -> Self::InlineDoorbell;
    /// Flush any deferred inline work doorbell recorded in `doorbells`.
    fn flush_inline_doorbell(&self, doorbells: &mut Self::InlineDoorbell) -> Result;
}

/// The backend retains visible packets through exact retirement or processor stop.
/// It performs all completion signalling after releasing the device mutex.
pub(crate) trait Backend: InlineDoorbellBackend + Send + Sync {
    /// Device detector retained by render completions after queue teardown.
    fn input_sources(&self, _inputs: &super::sync_input::CollectedInputs)
        -> Option<Arc<super::sync_input::Sources>> { None }
    /// Firmware input sources for a render consumer (same-execution M5 queues only).
    fn render_input_sources(&self, _inputs: &super::sync_input::CollectedInputs)
        -> Option<Arc<super::sync_input::Sources>> { None }

    fn feed(&self) -> Option<Arc<super::feed::Feed>> {
        None
    }

    /// The device accepts command submission (an M5 GPU before its queues take submission
    /// does not).
    fn supports_submission(&self) -> bool { true }
    /// Whether this backend's scheduler workers are kept on the most capable CPUs.
    fn creator_cluster_scheduling(&self) -> bool { false }
    /// Whether to keep compute input completion waits and wait on the host for other-engine
    /// prefix producers: without the G17D forms an M5 kick may start while its ring
    /// predecessor still runs.
    fn host_producer_waits(&self) -> bool { false }
    /// Whether a compute command may be waited for in firmware only when it declares that its
    /// writes are visible at completion (DRM_ASAHI_COMPUTE_VISIBLE_COMPLETION).
    fn firmware_sources_need_visible_completion(&self) -> bool { false }
    /// Whether a render-bearing ioctl's output fence may be waited for in firmware by a compute
    /// command of another queue of its VM: each render's fragment kick names the end of its pass.
    fn firmware_render_sources(&self) -> bool { false }
    /// Whether a render command of this queue may wait for other same-execution queues' kicks in
    /// firmware on its tiling kick (M5 Hop B).
    fn firmware_render_consumers(&self) -> bool { false }
    /// The reclaim-safe queue for the scheduler's timeout work, whose handler signals the
    /// fences of timed-out jobs.
    fn fence_queue(&self) -> Arc<workqueue::OwnedQueue>;
    /// Render pairs this logical queue may hold, fixed when it is created: its
    /// render scheduler's credits are fixed then too.
    fn render_pairs(&self) -> u32 { 1 }
    /// Commands each physical render pair of this queue holds in flight.
    fn render_depth(&self) -> u32 { RENDER_CREDITS }
    fn supports_engine(&self, _engine: Engine) -> bool { true }
    /// Device policy applied to a validated command before it is ordered (the M5 resource
    /// plan).
    fn prepare_command(&self, _command: &mut super::command::Validated) -> Result { Ok(()) }

    /// Validate compute sizing without reserving a physical channel. Queued
    /// commands may wait on a host signal submitted after this ioctl returns.
    fn ensure_compute(&self, command: &super::command::Validated) -> Result;
    /// Re-arm a vacated render pool in the client's SUBMIT ioctl before any command is queued,
    /// so cgroup/capacity refusals fail SUBMIT rather than publication. The returned claim keeps
    /// the pool armed until each render command holds its own ([`Self::claim_render`]).
    fn provision_render(&self) -> Result<Option<super::freelist::RenderClaim>> { Ok(None) }
    /// Per-command hold on the context's armed render pool ([`Self::provision_render`]).
    fn claim_render(&self) -> Option<super::freelist::RenderClaim> { None }
    fn render_scs_blocks(&self, pages: [u16; 2]) -> Result<usize> {
        if pages != [0; 2] { return Err(EINVAL); }
        Ok(super::fw::freelist::RENDER_BLOCKS)
    }
    /// Settle outstanding work of a terminal VM before an ioctl error is published.
    fn fail_vm(&self, error: Error);
    /// Called after both scheduler entities have cancelled their queued jobs.
    fn release_owner(&self);
    /// A fence to wait for before `publish`, signalled by the release of the capacity the
    /// packet lacks. Called again once it signals.
    fn prepare(&self, packet: &Arc<Packet>) -> Option<Fence>;
    fn publish(&self, packet: Arc<Packet>) -> Result<Fence>;
    /// `again`: the watchdog already gave up on `packet` once while it was published, and
    /// settling it then did not end it.
    fn timed_out(&self, packet: Arc<Packet>, again: bool) -> sched::Status;
    fn cancel(&self, packet: Arc<Packet>);
    /// Transfer a timeout to an outstanding off-lock graph transaction, if any, or decide it
    /// against other VMs' older work ([`super::timeout::decide`]). `renewals` and `excused`
    /// count the job's earlier [`super::timeout::Decision::Defer`] and
    /// [`super::timeout::Decision::Excuse`] results; the job is renewed on either.
    /// [`super::timeout::Decision::Retire`] only once its completion has been signalled.
    fn defer_timeout(&self, packet: &Arc<Packet>, renewals: u8, excused: u32)
        -> super::timeout::Decision;
    /// A long job of another queue is running beside `packet`.
    fn long_job_beside(&self, _packet: &Arc<Packet>) -> bool { false }
    /// A published job's deadline may be renewed while other work retires
    /// ([`super::timeout::renew_shared`]).
    fn renews_shared(&self) -> bool { true }
    /// The watchdog stopped renewing `packet`: it is failed as timed out next, if it is published.
    fn gave_up(&self, _packet: &Arc<Packet>, _why: &super::timeout::GaveUp) {}
    /// Return true only after taking publication ownership and recording its result.
    /// When `defer_doorbell` is true, an inline direct publication may defer its
    /// work doorbell into `doorbells` to coalesce with a following same-engine run.
    fn try_early(
        &self,
        packet: &Arc<Packet>,
        doorbells: &mut Self::InlineDoorbell,
        defer_doorbell: bool,
    ) -> bool;
    /// Non-blocking publication attempt for a queued packet whose dependencies have
    /// signalled. `None` leaves the packet to `prepare()` / `publish()`.
    /// When `defer_doorbell` is true, a direct publication may defer its work
    /// doorbell into `doorbells` to coalesce with a following ready queued packet.
    fn try_publish_queued(
        &self,
        _packet: &Arc<Packet>,
        _doorbells: &mut Self::InlineDoorbell,
        _defer_doorbell: bool,
    ) -> Option<Result> {
        None
    }
    /// Use the low-latency FIFO `RtScheduler` instead of `drm_sched` for this backend.
    fn use_rt_scheduler(&self) -> bool {
        false
    }
    fn count_backlog(&self, packet: &Packet);
}

/// RAII guard that guarantees any deferred inline work doorbell is rung on
/// every exit path (engine switch, non-inline command, early error, or loop end).
pub(crate) struct InlineDoorbellGuard<'a, B: InlineDoorbellBackend> {
    backend: &'a B,
    state: B::InlineDoorbell,
    error: Option<Error>,
}

impl<'a, B: InlineDoorbellBackend> InlineDoorbellGuard<'a, B> {
    pub(crate) fn new(backend: &'a B) -> Self {
        Self {
            backend,
            state: backend.begin_inline_doorbells(),
            error: None,
        }
    }

    pub(crate) fn state_mut(&mut self) -> &mut B::InlineDoorbell {
        &mut self.state
    }

    /// Per-engine first-and-last coalescing policy across an inline submit batch.
    ///
    /// The first command of each engine (`!started[engine]`) rings immediately so
    /// firmware wakes while the CPU publishes the rest of the batch; middle
    /// commands (`started[engine] && has_later_same_engine`) defer into that
    /// engine's trailing command ring.
    pub(crate) fn should_defer(
        started: [bool; 2],
        engine: Option<Engine>,
        has_later_same_engine: bool,
    ) -> bool {
        engine.is_some_and(|engine| started[engine.index()] && has_later_same_engine)
    }

    /// Flushes any pending doorbell immediately, latching the first error for [`Self::flush`].
    pub(crate) fn flush_now(&mut self) {
        if let Err(error) = self.backend.flush_inline_doorbell(&mut self.state) {
            if self.error.is_none() {
                self.error = Some(error);
            }
        }
    }

    /// Flushes any pending doorbell and returns any latched flush error.
    pub(crate) fn flush(&mut self) -> Result {
        self.flush_now();
        if let Some(error) = self.error.take() {
            return Err(error);
        }
        Ok(())
    }
}

impl<B: InlineDoorbellBackend> Drop for InlineDoorbellGuard<'_, B> {
    fn drop(&mut self) {
        self.flush_now();
    }
}

struct Job<B: Backend> {
    backend: Arc<B>,
    packet: Arc<Packet>,
    /// The watchdog allowance of the job ([`super::timeout::Allowance`]), in ms.
    allowance_ms: u32,
}

struct Timeout<B: Backend> {
    backend: Arc<B>,
    victim_renewals: u8,
    /// Polls excused behind other VMs' live work inside its allowance
    /// ([`super::timeout::Decision::Excuse`]).
    excused: u32,
    execution_renewals: u8,
    shared_renewals: u8,
    allowance: super::timeout::Allowance,
    /// Whether the watchdog already expired the job while it was published.
    published_expiry: PublishedExpiry,
    packet: Arc<Packet>,
}

/// Whether a job's watchdog already expired while it was published: then settling it did not
/// end it, and the next expiry is passed to [`Backend::timed_out`] as `again`.
#[derive(Default)]
struct PublishedExpiry(bool);

impl PublishedExpiry {
    /// An expiry of a job that was `published` before [`Backend::timed_out`] saw it; returns
    /// `again` for that call. A publication racing the call is read as unpublished, so it gets
    /// one more expiry of its own.
    fn expire(&mut self, published: bool) -> bool {
        let again = self.0;
        self.0 |= published;
        again
    }
}

impl<B: Backend> Timeout<B> {
    /// Attributes an expiry that no renewal of the job's own covered: deferred or excused
    /// behind other work, or given up. `renews_shared` and `since_retired` are the sharing
    /// inputs the renewals were decided on, for the log line.
    fn settle(&mut self, renews_shared: bool, since_retired: Option<u64>) -> bool {
        match self.backend.defer_timeout(&self.packet, self.victim_renewals, self.excused) {
            super::timeout::Decision::Defer => {
                self.victim_renewals = self.victim_renewals.saturating_add(1);
                true
            }
            super::timeout::Decision::Excuse => {
                self.excused = self.excused.saturating_add(1);
                true
            }
            // The backend retired the job on its completion record: its fence has signalled.
            super::timeout::Decision::Retire => true,
            decision @ (super::timeout::Decision::Own | super::timeout::Decision::Spare) => {
                // The sharing inputs are the ones the renewal above was decided on.
                self.backend.gave_up(&self.packet, &super::timeout::GaveUp::new(
                    &self.allowance, super::now_ns(), self.packet.command.long_job(),
                    self.execution_renewals, renews_shared, self.shared_renewals, since_retired,
                    self.victim_renewals, self.excused, decision,
                ));
                false
            }
        }
    }
}

impl<B: Backend> Drop for Job<B> {
    fn drop(&mut self) {
        // Entity teardown can free a queued job without invoking cancel.
        // Its independent fence may still order another engine. A claimed
        // publisher keeps responsibility for visible work and its VM pin.
        if self.packet.publication.load(Ordering::Acquire) == 0 {
            self.backend.cancel(self.packet.clone());
        }
    }
}

impl<B: Backend> sched::JobImpl for Job<B> {
    type TimeoutData = Timeout<B>;
    const MODULE: Option<&'static kernel::ThisModule> =
        Some(kernel::module::this_module::<crate::LocalModule>());

    fn timeout_data(&self) -> Timeout<B> {
        Timeout {
            backend: self.backend.clone(),
            victim_renewals: 0,
            excused: 0,
            execution_renewals: 0,
            shared_renewals: 0,
            allowance: super::timeout::Allowance::new(self.allowance_ms),
            published_expiry: PublishedExpiry::default(),
            packet: self.packet.clone(),
        }
    }

    fn false_timeout(job: &mut Timeout<B>, finished: bool) -> bool {
        if finished || job.packet.completion.take_replay_timeout() {
            return true;
        }
        // A job whose allowance another VM's watchdog took away gets no renewal of its own
        // left; only the attribution below decides between failing it and deferring it.
        if job.packet.allowance_forfeited() {
            let since_retired = super::recovery::since_retired(super::now_ns());
            return job.settle(true, since_retired);
        }
        // Within the allowance its queue asked for. Past it, the deferrals below still apply;
        // the shared renewals run alongside an allowance rather than after it.
        let placing = job.allowance.placing_after_wait(job.packet.is_published());
        let within = job.allowance.renew(job.packet.is_published(), super::now_ns());
        // Other VMs' watchdogs read the end to excuse work waiting behind this one.
        if let Some(end) = job.allowance.end() {
            job.packet.allowance_end.store(end, Ordering::Relaxed);
        }
        if within {
            super::timeout::count_allowance_poll(job.allowance.asked() && !placing,
                &mut job.shared_renewals);
            return true;
        }
        if super::timeout::renew_execution(
            job.packet.is_published(), job.packet.command.long_job(), &mut job.execution_renewals,
        ) {
            return true;
        }
        // Other work retiring means the GPU is shared, not hung. So does another long job
        // running beside a long job, though neither retires until it ends. M5 takes the
        // narrower rule: only work published after this job and retiring while it waits
        // (it is being overtaken, as lower-priority work is behind higher-priority work).
        let renews_shared = job.backend.renews_shared();
        let now = super::now_ns();
        let since_retired = super::recovery::since_retired(now);
        let shared = if renews_shared {
            super::timeout::retiring(since_retired)
                || (job.packet.command.long_job() && job.backend.long_job_beside(&job.packet))
        } else {
            let (newest, since_newest) = super::recovery::newest_retired(now);
            super::timeout::overtaken(job.packet.ordinal(), newest, since_newest)
        };
        if super::timeout::renew_shared(job.packet.is_published(), shared, &mut job.shared_renewals) {
            return true;
        }
        job.settle(true, since_retired)
    }

    fn prepare(job: &mut Self) -> Option<Fence> {
        super::trace::schedule(&job.packet, 5, 0);
        let wait = job.backend.prepare(&job.packet);
        super::trace::schedule(&job.packet, 6, i32::from(wait.is_some()));
        wait
    }
    fn run(job: &mut Self) -> Result<Option<Fence>> {
        super::trace::schedule(&job.packet, 3, 0);
        let result = job.backend.publish(job.packet.clone()).map(Some);
        super::trace::schedule(&job.packet, 4,
            result.as_ref().err().map_or(0, |error| error.to_errno()));
        result
    }
    fn timed_out(job: &mut Timeout<B>, finished: bool) -> sched::Status {
        // The scheduler retains the detached job throughout this callback. Keep
        // its parent callback intact while the driver settles the exact owner;
        // reinsertion also handles completion racing with timeout observation.
        if !finished {
            let again = job.published_expiry.expire(job.packet.is_published());
            job.backend.timed_out(job.packet.clone(), again);
        }
        sched::Status::NoHang
    }
    fn cancel(job: &mut Self) {
        job.backend.cancel(job.packet.clone());
    }
}

unsafe extern "C" {
    fn asahi_g17_rt_sub_create(
        name: *const kernel::ffi::c_char,
        cb: extern "C" fn(*mut core::ffi::c_void, bool) -> bool,
        wdog_cb: extern "C" fn(*mut core::ffi::c_void),
        ctx: *mut core::ffi::c_void,
    ) -> *mut core::ffi::c_void;
    fn asahi_g17_rt_sub_queue(sub: *mut core::ffi::c_void);
    fn asahi_g17_rt_sub_arm_cb(
        sub: *mut core::ffi::c_void,
        fence: *mut bindings::dma_fence,
    ) -> bool;
    fn asahi_g17_rt_sub_arm_wdog(sub: *mut core::ffi::c_void, timeout_ms: u32, reset: bool);
    fn asahi_g17_rt_sub_cancel_wdog(sub: *mut core::ffi::c_void);
    fn asahi_g17_rt_sub_destroy(sub: *mut core::ffi::c_void) -> *mut core::ffi::c_void;
}

/// Inline capacity for reaped active jobs dropped outside `RtInner::queue.lock()`.
const REAP_INLINE: usize = 4;

type ReapedJobs<B> = InlineVec<ActiveJob<B>, REAP_INLINE>;

struct RtEntry {
    packet: Arc<Packet>,
    dependencies: InlineFences,
    dep_index: usize,
    scheduled: UserFence<super::fence::CompletionFence>,
    allowance_ms: u32,
}

struct ActiveJob<B: Backend> {
    fence: Fence,
    timeout: Timeout<B>,
    deadline_ns: u64,
}

struct RtQueue<B: Backend> {
    entries: KVVec<Option<RtEntry>>,
    head: usize,
    active: KVVec<Option<ActiveJob<B>>>,
    active_head: usize,
    active_live: usize,
    wdog_slot: Option<usize>,
    wdog_fence: Option<Fence>,
    credits: usize,
}

impl<B: Backend> RtQueue<B> {
    fn reap_completed(&mut self, reaped: &mut ReapedJobs<B>) -> bool {
        let old_head = self.active_head;
        for slot in self.active.iter_mut().skip(self.active_head) {
            if let Some(job) = slot.as_ref() {
                if completion_fence_status(&job.fence) != 0 {
                    if let Some(done) = slot.take() {
                        match reaped.push_or_return(done, GFP_NOWAIT) {
                            Ok(()) => {
                                self.active_live = self.active_live.saturating_sub(1);
                            }
                            Err(done) => {
                                *slot = Some(done);
                                break;
                            }
                        }
                    }
                }
            }
        }
        while self.active_head < self.active.len()
            && self.wdog_slot != Some(self.active_head)
            && self.active[self.active_head].is_none()
        {
            self.active_head += 1;
        }
        let changed = self.active_head != old_head;
        if self.active_head >= self.active.len() && self.wdog_slot.is_none() {
            self.active.clear();
            self.active_head = 0;
        } else if self.active_head >= 64 && self.active_head * 2 >= self.active.len() {
            let shift = self.active_head;
            self.active.drain(..shift);
            self.active_head = 0;
            if let Some(slot) = &mut self.wdog_slot {
                *slot -= shift;
            }
        }
        if changed {
            if let Some(Some(job)) = self.active.get_mut(self.active_head) {
                if job.deadline_ns == 0 {
                    job.deadline_ns =
                        super::now_ns().saturating_add(u64::from(TIMEOUT_MS) * 1_000_000);
                }
            }
        }
        changed
    }

    fn oldest_active_fence(&self) -> Option<Fence> {
        if let Some(fence) = &self.wdog_fence {
            return Some(fence.clone());
        }
        self.active
            .iter()
            .skip(self.active_head)
            .find_map(|slot| slot.as_ref().map(|job| job.fence.clone()))
    }

    fn peek_next(
        &mut self,
        reaped: &mut ReapedJobs<B>,
        do_reap: bool,
    ) -> (DrainNext, usize, bool) {
        let mut head_changed = if do_reap {
            self.reap_completed(reaped)
        } else {
            false
        };
        while self.head < self.entries.len() && self.entries[self.head].is_none() {
            self.head += 1;
        }
        if self.head >= self.entries.len() {
            self.entries.clear();
            self.head = 0;
            return (DrainNext::Empty, self.active_live, head_changed);
        }
        if self.active_live >= self.credits {
            if !do_reap {
                head_changed |= self.reap_completed(reaped);
            }
            if self.active_live >= self.credits {
                let next = match self.oldest_active_fence() {
                    Some(dep) => DrainNext::Wait(dep),
                    None => DrainNext::Retry,
                };
                return (next, self.active_live, head_changed);
            }
        }
        let head = self.head;
        let entry = self.entries[head].as_mut().unwrap();
        while entry.dep_index < entry.dependencies.len() {
            let dep = &entry.dependencies[entry.dep_index];
            if fence_status(dep) != 0 {
                entry.dep_index += 1;
            } else {
                let dep = dep.clone();
                return (DrainNext::Wait(dep), self.active_live, head_changed);
            }
        }
        let packet = entry.packet.clone();
        let has_more_ready = self.active_live + 1 < self.credits
            && self
                .entries
                .get(head + 1)
                .and_then(Option::as_ref)
                .is_some_and(|next| {
                    next.dependencies[next.dep_index..]
                        .iter()
                        .all(|dep| fence_status(dep) != 0)
                });
        (
            DrainNext::Ready {
                packet,
                has_more_ready,
            },
            self.active_live,
            head_changed,
        )
    }
}

enum DrainNext {
    Empty,
    Retry,
    Wait(Fence),
    Ready {
        packet: Arc<Packet>,
        has_more_ready: bool,
    },
}

#[pin_data]
struct RtInner<B: Backend> {
    backend: Arc<B>,
    #[pin]
    queue: Mutex<RtQueue<B>>,
    sub: core::sync::atomic::AtomicPtr<core::ffi::c_void>,
}

extern "C" fn rt_sub_thunk<B: Backend>(ctx: *mut core::ffi::c_void, nonblocking: bool) -> bool {
    // SAFETY: `ctx` is an `Arc::into_raw` of `RtInner<B>` kept alive until
    // `asahi_g17_rt_sub_destroy` stops worker, watchdog, and inline drainers synchronously.
    let inner = core::mem::ManuallyDrop::new(unsafe { Arc::<RtInner<B>>::from_raw(ctx.cast()) });
    inner.drain(nonblocking)
}

extern "C" fn rt_sub_wdog_thunk<B: Backend>(ctx: *mut core::ffi::c_void) {
    // SAFETY: `ctx` is kept alive until `asahi_g17_rt_sub_destroy` joins `sub->wdog`.
    let inner = core::mem::ManuallyDrop::new(unsafe { Arc::<RtInner<B>>::from_raw(ctx.cast()) });
    inner.watchdog();
}

impl<B: Backend> RtInner<B> {
    fn make_timeout(&self, packet: &Arc<Packet>, allowance_ms: u32) -> Timeout<B> {
        Timeout {
            backend: self.backend.clone(),
            victim_renewals: 0,
            excused: 0,
            execution_renewals: 0,
            shared_renewals: 0,
            allowance: super::timeout::Allowance::new(allowance_ms),
            published_expiry: PublishedExpiry::default(),
            packet: packet.clone(),
        }
    }

    fn update_wdog(&self, sub: *mut core::ffi::c_void, active_live: usize, head_changed: bool) {
        if active_live == 0 {
            // SAFETY: `sub` is valid while `RtInner` is running.
            unsafe { asahi_g17_rt_sub_cancel_wdog(sub) };
        } else if head_changed {
            // SAFETY: `sub` is valid while `RtInner` is running.
            unsafe { asahi_g17_rt_sub_arm_wdog(sub, TIMEOUT_MS, true) };
        }
    }

    fn watchdog(&self) {
        let sub = self.sub.load(Ordering::Acquire);
        if sub.is_null() {
            return;
        }
        let mut reaped = ReapedJobs::new();
        let now = super::now_ns();
        let timeout_ns = u64::from(TIMEOUT_MS) * 1_000_000;
        let (slot_idx, mut head) = {
            let mut q = self.queue.lock();
            q.reap_completed(&mut reaped);
            if q.wdog_slot.is_some() {
                return;
            }
            let active_head = q.active_head;
            let mut early_delay_ms: Option<u32> = None;
            let mut found_idx: Option<usize> = None;
            for (idx, slot) in q.active.iter_mut().enumerate().skip(active_head) {
                if let Some(job) = slot.as_mut() {
                    if job.deadline_ns == 0 {
                        job.deadline_ns = now.saturating_add(timeout_ns);
                    }
                    if now < job.deadline_ns {
                        let rem = ((job.deadline_ns - now) / 1_000_000)
                            .max(1)
                            .min(u64::from(TIMEOUT_MS)) as u32;
                        early_delay_ms = Some(rem);
                    } else {
                        found_idx = Some(idx);
                    }
                    break;
                }
            }
            if let Some(rem_ms) = early_delay_ms {
                let reaped_any = !reaped.is_empty();
                drop(q);
                drop(reaped);
                // SAFETY: `sub` is live while `wdog` executes (`active_runs > 0`).
                unsafe { asahi_g17_rt_sub_arm_wdog(sub, rem_ms, true) };
                if reaped_any {
                    unsafe { asahi_g17_rt_sub_queue(sub) };
                }
                return;
            }
            let Some(idx) = found_idx else {
                let reaped_any = !reaped.is_empty();
                drop(q);
                drop(reaped);
                // SAFETY: `sub` is live while `wdog` executes (`active_runs > 0`).
                unsafe { asahi_g17_rt_sub_cancel_wdog(sub) };
                if reaped_any {
                    // SAFETY: `sub` is live while `wdog` executes (`active_runs > 0`).
                    unsafe { asahi_g17_rt_sub_queue(sub) };
                }
                return;
            };
            let job = q.active[idx].take().unwrap();
            q.wdog_slot = Some(idx);
            q.wdog_fence = Some(job.fence.clone());
            (idx, job)
        };
        let reaped_any = !reaped.is_empty();
        drop(reaped);

        let finished = completion_fence_status(&head.fence) != 0;
        if !finished && !<Job<B> as sched::JobImpl>::false_timeout(&mut head.timeout, false) {
            let _ = <Job<B> as sched::JobImpl>::timed_out(&mut head.timeout, false);
        }
        let done_now = completion_fence_status(&head.fence) != 0;

        let (next_delay_ms, wake_sub, drop_head) = {
            let mut q = self.queue.lock();
            let slot_idx = q.wdog_slot.take().unwrap_or(slot_idx);
            q.wdog_fence = None;
            let now_after = super::now_ns();
            let drop_head = if done_now {
                q.active_live = q.active_live.saturating_sub(1);
                while q.active_head < q.active.len() && q.active[q.active_head].is_none() {
                    q.active_head += 1;
                }
                if q.active_head >= q.active.len() {
                    q.active.clear();
                    q.active_head = 0;
                }
                Some(head)
            } else {
                head.deadline_ns = now_after.saturating_add(timeout_ns);
                q.active[slot_idx] = Some(head);
                q.active_head = q.active_head.min(slot_idx);
                None
            };
            let mut next_ms = None;
            if q.active_live > 0 {
                let active_head = q.active_head;
                if let Some(job) = q
                    .active
                    .iter_mut()
                    .skip(active_head)
                    .find_map(|s| s.as_mut())
                {
                    if job.deadline_ns == 0 {
                        job.deadline_ns = now_after.saturating_add(timeout_ns);
                    }
                    let rem = ((job.deadline_ns.saturating_sub(now_after)) / 1_000_000)
                        .max(1)
                        .min(u64::from(TIMEOUT_MS)) as u32;
                    next_ms = Some(rem);
                }
            }
            (next_ms, done_now || reaped_any, drop_head)
        };
        drop(drop_head);
        if let Some(delay_ms) = next_delay_ms {
            // SAFETY: `sub` is live while `wdog` executes.
            unsafe { asahi_g17_rt_sub_arm_wdog(sub, delay_ms, true) };
        }
        if wake_sub {
            // SAFETY: `sub` is live while `wdog` executes.
            unsafe { asahi_g17_rt_sub_queue(sub) };
        }
    }

    fn pop_published_locked(
        &self,
        q: &mut RtQueue<B>,
        mut hw_fence: Option<Fence>,
    ) -> (Option<RtEntry>, Option<Fence>, bool) {
        let head = q.head;
        let popped = q.entries.get_mut(head).and_then(Option::take);
        let mut arm = false;
        if let Some(ref e) = popped {
            if hw_fence.is_some() && q.active.reserve(1, GFP_KERNEL_ACCOUNT).is_ok() {
                if let Some(fence) = hw_fence.take() {
                    let was_empty = q.active_live == 0;
                    let timeout = self.make_timeout(&e.packet, e.allowance_ms);
                    let deadline_ns = if was_empty {
                        super::now_ns().saturating_add(u64::from(TIMEOUT_MS) * 1_000_000)
                    } else {
                        0
                    };
                    let pushed = q.active.push_within_capacity(Some(ActiveJob {
                        fence,
                        timeout,
                        deadline_ns,
                    }));
                    debug_assert!(pushed.is_ok());
                    q.active_live += 1;
                    arm = was_empty;
                }
            }
            q.head += 1;
            if q.head >= q.entries.len() {
                q.entries.clear();
                q.head = 0;
            }
        }
        (popped, hw_fence, arm)
    }

    fn drain(&self, nonblocking: bool) -> bool {
        let sub = self.sub.load(Ordering::Acquire);
        if sub.is_null() {
            return false;
        }
        // If still waiting on an armed dependency or capacity fence, return immediately.
        // SAFETY: `drain` is serialized by `sub->draining`.
        if unsafe { asahi_g17_rt_sub_arm_cb(sub, core::ptr::null_mut()) } {
            return false;
        }
        // Scoped guard ensures every deferred work doorbell flushes before
        // returning, parking on a fence callback, falling back to blocking
        // publish, or unwinding on error.
        let mut doorbells = InlineDoorbellGuard::new(&*self.backend);
        let mut reaped: ReapedJobs<B> = ReapedJobs::new();
        let mut drain_started = false;

        let (mut next, active_live, head_changed) = {
            let mut q = self.queue.lock();
            q.peek_next(&mut reaped, true)
        };
        if !reaped.is_empty() {
            reaped.clear();
        }
        self.update_wdog(sub, active_live, head_changed);

        loop {
            match next {
                DrainNext::Empty => {
                    doorbells.flush_now();
                    return false;
                }
                DrainNext::Retry => {
                    doorbells.flush_now();
                    drain_started = false;
                    let (n, live, changed) = {
                        let mut q = self.queue.lock();
                        q.peek_next(&mut reaped, true)
                    };
                    if !reaped.is_empty() {
                        reaped.clear();
                    }
                    self.update_wdog(sub, live, changed);
                    next = n;
                    continue;
                }
                DrainNext::Wait(dep) => {
                    doorbells.flush_now();
                    drain_started = false;
                    // SAFETY: `drain` is serialized by `sub->draining`.
                    if unsafe { asahi_g17_rt_sub_arm_cb(sub, dep.raw()) } {
                        return false;
                    }
                    let (n, live, changed) = {
                        let mut q = self.queue.lock();
                        q.peek_next(&mut reaped, true)
                    };
                    if !reaped.is_empty() {
                        reaped.clear();
                    }
                    self.update_wdog(sub, live, changed);
                    next = n;
                    continue;
                }
                DrainNext::Ready {
                    packet,
                    has_more_ready,
                } => {
                    // First ready packet in a drain burst rings immediately to wake
                    // firmware while the CPU encodes subsequent packets; middle
                    // ready packets defer and coalesce into the trailing ring.
                    let defer_doorbell = drain_started && has_more_ready;
                    super::trace::schedule(&packet, 3, 0);
                    if let Some(res) = self.backend.try_publish_queued(
                        &packet,
                        doorbells.state_mut(),
                        defer_doorbell,
                    ) {
                        super::trace::schedule(
                            &packet,
                            4,
                            res.as_ref().err().map_or(0, |error| error.to_errno()),
                        );
                        if res.is_ok() {
                            drain_started = true;
                        } else {
                            doorbells.flush_now();
                            drain_started = false;
                        }
                        let (entry, untracked_fence, arm_wdog, next_item, live, changed) = {
                            let mut q = self.queue.lock();
                            let (popped, dropped_fence, arm) = self.pop_published_locked(
                                &mut q,
                                res.is_ok().then(|| packet.completion.scheduler_fence()),
                            );
                            let (n, live, changed) = q.peek_next(&mut reaped, false);
                            (popped, dropped_fence, arm, n, live, changed)
                        };
                        drop(untracked_fence);
                        if !reaped.is_empty() {
                            reaped.clear();
                        }
                        if live == 0 {
                            self.update_wdog(sub, 0, changed);
                        } else if arm_wdog || changed {
                            // SAFETY: `sub` is live while `drain` executes.
                            unsafe { asahi_g17_rt_sub_arm_wdog(sub, TIMEOUT_MS, true) };
                        }
                        if let Some(entry) = entry {
                            if let Err(err) = res {
                                entry.scheduled.set_error(err);
                            }
                            entry.scheduled.signal();
                        }
                        next = next_item;
                        continue;
                    }
                    // Slow path: flush any deferred doorbell before prepare()/arm_cb/publish.
                    doorbells.flush_now();
                    drain_started = false;
                    super::trace::schedule(&packet, 5, 0);
                    let cap = self.backend.prepare(&packet);
                    super::trace::schedule(&packet, 6, i32::from(cap.is_some()));
                    if let Some(cap) = cap {
                        // SAFETY: `drain` is serialized by `sub->draining`.
                        if unsafe { asahi_g17_rt_sub_arm_cb(sub, cap.raw()) } {
                            return false;
                        }
                        let (n, live, changed) = {
                            let mut q = self.queue.lock();
                            q.peek_next(&mut reaped, true)
                        };
                        if !reaped.is_empty() {
                            reaped.clear();
                        }
                        self.update_wdog(sub, live, changed);
                        next = n;
                        continue;
                    }
                    if nonblocking {
                        return true;
                    }
                    let res = self.backend.publish(packet.clone());
                    super::trace::schedule(
                        &packet,
                        4,
                        res.as_ref().err().map_or(0, |error| error.to_errno()),
                    );
                    let (entry, untracked_fence, arm_wdog, next_item, live, changed) = {
                        let mut q = self.queue.lock();
                        let (popped, dropped_fence, arm) =
                            self.pop_published_locked(&mut q, res.as_ref().ok().cloned());
                        let (n, live, changed) = q.peek_next(&mut reaped, false);
                        (popped, dropped_fence, arm, n, live, changed)
                    };
                    drop(untracked_fence);
                    if !reaped.is_empty() {
                        reaped.clear();
                    }
                    if live == 0 {
                        self.update_wdog(sub, 0, changed);
                    } else if arm_wdog || changed {
                        // SAFETY: `sub` is live while `drain` executes.
                        unsafe { asahi_g17_rt_sub_arm_wdog(sub, TIMEOUT_MS, true) };
                    }
                    if let Some(entry) = entry {
                        if let Err(err) = res {
                            entry.scheduled.set_error(err);
                        }
                        entry.scheduled.signal();
                    }
                    next = next_item;
                }
            }
        }
    }
    #[inline(never)]
    fn record_inline_active(&self, packet: &Arc<Packet>, allowance_ms: u32) {
        let mut reaped = ReapedJobs::new();
        let arm_wdog = {
            let mut q = self.queue.lock();
            q.reap_completed(&mut reaped);
            if q.active.reserve(1, GFP_KERNEL_ACCOUNT).is_ok() {
                let was_empty = q.active_live == 0;
                let timeout = self.make_timeout(packet, allowance_ms);
                let deadline_ns = if was_empty {
                    super::now_ns().saturating_add(u64::from(TIMEOUT_MS) * 1_000_000)
                } else {
                    0
                };
                let pushed = q.active.push_within_capacity(Some(ActiveJob {
                    fence: packet.completion.scheduler_fence(),
                    timeout,
                    deadline_ns,
                }));
                debug_assert!(pushed.is_ok());
                q.active_live += 1;
                was_empty
            } else {
                false
            }
        };
        drop(reaped);
        if arm_wdog {
            let sub = self.sub.load(Ordering::Acquire);
            if !sub.is_null() {
                // SAFETY: `sub` is valid for the lifetime of `RtInner`.
                unsafe { asahi_g17_rt_sub_arm_wdog(sub, TIMEOUT_MS, true) };
            }
        }
    }
}

struct RtScheduler<B: Backend> {
    inner: Arc<RtInner<B>>,
    fences: FenceContexts,
    signaled: Fence,
}

/// Allocates the next `scheduled` fence on an `RtScheduler`'s single FIFO
/// timeline (`fences` context 0) with strictly increasing `seqno`, avoiding
/// global atomic `dma_fence_context_alloc(1)` per queued command.
fn alloc_rt_scheduled_fence(
    fences: &FenceContexts,
) -> Result<UserFence<super::fence::CompletionFence>> {
    Ok(fences.new_fence(0, super::fence::CompletionFence)?.into())
}

impl<B: Backend> RtScheduler<B> {
    /// Every entry is pushed to `rt.inner.queue.entries` in creation order and
    /// signaled strictly in FIFO order by serialized `RtInner::drain()` or
    /// `RtScheduler::drop()`. `rt.signaled` uses its own independent context.
    fn next_scheduled_fence(&self) -> Result<UserFence<super::fence::CompletionFence>> {
        alloc_rt_scheduled_fence(&self.fences)
    }
    fn new(backend: Arc<B>, engine: Engine, credits: u32) -> Result<Self> {
        let credits = credits.max(1) as usize;
        let fences =
            FenceContexts::new(1, c_str!("aurora_g17_rt_sched"), kernel::static_lock_class!())?;
        let signaled_uf = super::fence::independent(&fences)?;
        signaled_uf.signal();
        let signaled = Fence::from_fence(&signaled_uf);
        let active = KVVec::with_capacity(credits + 8, GFP_KERNEL)?;
        let inner = Arc::pin_init(
            pin_init!(RtInner {
                backend,
                queue <- new_mutex!(
                    RtQueue {
                        entries: KVVec::new(),
                        head: 0,
                        active,
                        active_head: 0,
                        active_live: 0,
                        wdog_slot: None,
                        wdog_fence: None,
                        credits,
                    },
                    "g17::RtScheduler::queue"
                ),
                sub: core::sync::atomic::AtomicPtr::new(core::ptr::null_mut()),
            }),
            GFP_KERNEL,
        )?;
        let name = match engine {
            Engine::Render => c_str!("aurora_g17_rt_r"),
            Engine::Compute => c_str!("aurora_g17_rt_c"),
        };
        let raw = Arc::into_raw(inner.clone()).cast_mut().cast();
        // SAFETY: `raw` is a valid Arc<RtInner<B>> reclaimed in Drop after destroy.
        let sub = unsafe {
            asahi_g17_rt_sub_create(
                name.as_char_ptr(),
                rt_sub_thunk::<B>,
                rt_sub_wdog_thunk::<B>,
                raw,
            )
        };
        if sub.is_null() {
            // SAFETY: creation failed, reclaim `raw`.
            drop(unsafe { Arc::<RtInner<B>>::from_raw(raw.cast()) });
            return Err(ENOMEM);
        }
        inner.sub.store(sub, Ordering::Release);
        Ok(Self {
            inner,
            fences,
            signaled,
        })
    }
}

impl<B: Backend> Drop for RtScheduler<B> {
    fn drop(&mut self) {
        let sub = self
            .inner
            .sub
            .swap(core::ptr::null_mut(), Ordering::AcqRel);
        if !sub.is_null() {
            // SAFETY: stops worker, watchdog, inline drainers, and fence callback synchronously.
            let raw = unsafe { asahi_g17_rt_sub_destroy(sub) };
            if !raw.is_null() {
                drop(unsafe { Arc::<RtInner<B>>::from_raw(raw.cast()) });
            }
        }
        let (pending, active) = {
            let mut q = self.inner.queue.lock();
            let pending = core::mem::take(&mut q.entries);
            let active = core::mem::take(&mut q.active);
            q.head = 0;
            q.active_head = 0;
            q.active_live = 0;
            q.wdog_slot = None;
            q.wdog_fence = None;
            (pending, active)
        };
        // Cancel, signal, and drop active jobs completely off `self.inner.queue.lock()`.
        for entry in pending.into_iter().flatten() {
            if entry.packet.publication.load(Ordering::Acquire) == 0 {
                self.inner.backend.cancel(entry.packet.clone());
            }
            entry.scheduled.set_error(ECANCELED);
            entry.scheduled.signal();
        }
        drop(active);
    }
}

pub(crate) struct Scheduler<B: Backend> {
    // Cancel entity jobs before dropping the scheduler's owning reference.
    entity: Option<sched::Entity<Job<B>>>,
    _scheduler: Option<sched::Scheduler<Job<B>>>,
    /// Staged `RtScheduler` entries accumulated while `rt_batch_active` is set
    /// during a multi-command `Queue::submit()`, flushed under one queue lock
    /// and one `asahi_g17_rt_sub_queue(sub)` wake. Declared before `rt` so any
    /// staged entries drop before `RtScheduler::drop()`.
    rt_batch: KVVec<RtEntry>,
    rt_batch_active: bool,
    rt_batch_budget: usize,
    rt_queue_reserved: usize,
    rt: Option<RtScheduler<B>>,
    backend: Arc<B>,
    allowance_ms: u32,
}

#[derive(Clone)]
pub(crate) struct Fences {
    pub(crate) ready: Fence,
    pub(crate) scheduled: Fence,
    pub(crate) completed: Fence,
    pub(crate) publication: Option<Arc<super::completion::Publication>>,
    /// Pending host-timestamp writer completion fences inherited through
    /// timestamp-free publication chaining. `None` for commands that write their
    /// own timestamps (covered by `completed`) or have no pending timestamp
    /// ancestors.
    pub(crate) timestamp_waits: Option<Arc<KVVec<Fence>>>,
    /// `(since, prefix)` of [`Producers`] when the command waits for the other engine's
    /// producers in firmware: what that engine's failure log must keep for it.
    pub(crate) producers: Option<(u64, Option<u64>)>,
    pub(crate) owner: Arc<Completion>,
    /// True when `Scheduler::enqueue()` already published this command inline
    /// before returning, so later cross-engine consumers can publish inline too
    /// without waiting for `scheduled` to signal through `drm_sched`.
    pub(crate) inline_published: bool,
}

impl super::dependency::Retention for Fences {
    fn retained(&self) -> bool {
        self.owner.retains_vm()
    }
}

impl Fences {
    /// The command has an ordered host publication, or writes host timestamps and so is ready
    /// only once it has completed and the host has written them (see `Scheduler::enqueue`).
    /// Only such a command can be a same-engine predecessor or host wait of a later one.
    pub(crate) fn publishes(&self) -> bool {
        self.publication.is_some() || self.ready.raw() == self.completed.raw()
    }

    /// Scheduler::enqueue always supplies our explicit completion fence here.
    /// It has no polling callback, so pending frontier checks need no lock.
    pub(crate) fn status(&self) -> i32 {
        completion_fence_status(&self.completed)
    }
}

/// Restricts an unbound high-priority G17 workqueue allocated in `rt_events.c` to `cpus`.
#[no_mangle]
extern "C" fn asahi_g17_wq_restrict(
    wq: *mut bindings::workqueue_struct,
    cpus: *const bindings::cpumask,
) -> kernel::ffi::c_int {
    // SAFETY: `wq` is an unbound high-priority workqueue and `cpus` is a valid cpumask.
    unsafe { bindings::workqueue_restrict(wq, cpus, false, true) }
}

/// Sets `cpus` to the possible CPUs of the highest capacity. Returns whether that is a strict,
/// non-empty subset of the possible CPUs: false where every CPU has the same capacity.
fn max_capacity_cpus(cpus: &mut Cpumask) -> bool {
    unsafe extern "C" {
        fn asahi_max_capacity_cpus(mask: *mut bindings::cpumask) -> bool;
    }
    // SAFETY: `cpus` is a valid, writable cpumask for the duration of the call.
    unsafe { asahi_max_capacity_cpus(cpus.as_raw()) }
}

impl<B: Backend> Scheduler<B> {
    /// `allowance_ms`: the watchdog allowance of each job ([`super::timeout::allowance_ms`]);
    /// the watchdog still polls every [`TIMEOUT_MS`].
    /// Allocates one shared high-priority unbound submission workqueue for a logical queue's
    /// render and compute schedulers. Each scheduler has a single `work_run_job` and
    /// `work_free_job` work item, so leaving the queue non-ordered keeps per-engine run order
    /// intact while preventing `work_free_job` or the other engine from head-of-line blocking
    /// a newly ready `work_run_job` wakeup.
    pub(crate) fn new_submit_queue(backend: &B) -> Result<Arc<workqueue::OwnedQueue>> {
        let queue = workqueue::OwnedQueue::new_unbound_reclaim(c_str!("aurora_g17_submit"), true)?;
        if backend.creator_cluster_scheduling() {
            // The run and free work stays on the most capable CPUs. Within them the queue's
            // affinity pods (the CPUs sharing a cache) keep it beside the submitter, as the event
            // work follows the submitter. Restricting to the creating CPU's cluster instead kept
            // a whole session's run and free work on the efficiency cores whenever the queue was
            // created there. Where every CPU has the same capacity the queue stays unrestricted.
            let mut cpus = CpumaskVar::new_zero(GFP_KERNEL)?;
            if max_capacity_cpus(&mut cpus) {
                queue.restrict(&cpus)?;
            }
        }
        Ok(Arc::new(queue, GFP_KERNEL)?)
    }

    pub(crate) fn new(
        dev: &AsahiDrmDevice,
        backend: Arc<B>,
        engine: Engine,
        allowance_ms: u32,
        submit_wq: Arc<workqueue::OwnedQueue>,
    ) -> Result<Self>
    {
        let (credits, name) = match engine {
            Engine::Render => (
                backend.render_depth().checked_mul(backend.render_pairs()).ok_or(EOVERFLOW)?,
                c_str!("aurora_g17_render"),
            ),
            Engine::Compute => (COMPUTE_CREDITS, c_str!("aurora_g17_compute")),
        };
        if backend.use_rt_scheduler() {
            let rt_credits = match engine {
                Engine::Render => credits,
                Engine::Compute => COMPUTE_CREDITS
                    .saturating_mul(u32::from(super::pairs::compute_channels_per_owner()).max(1)),
            };
            let rt = RtScheduler::new(backend.clone(), engine, rt_credits)?;
            return Ok(Self {
                entity: None,
                _scheduler: None,
                rt_batch: KVVec::new(),
                rt_batch_active: false,
                rt_batch_budget: 0,
                rt_queue_reserved: 0,
                rt: Some(rt),
                backend,
                allowance_ms,
            });
        }
        let device = dev.as_ref().as_ref();
        let scheduler = sched::Scheduler::new_with_queues(
            device, 1, credits, 0, TIMEOUT_MS, name, Some(submit_wq), Some(backend.fence_queue()),
        )?;
        let entity = sched::Entity::new(&scheduler, sched::Priority::Kernel)?;
        Ok(Self {
            entity: Some(entity),
            _scheduler: Some(scheduler),
            rt_batch: KVVec::new(),
            rt_batch_active: false,
            rt_batch_budget: 0,
            rt_queue_reserved: 0,
            rt: None,
            backend,
            allowance_ms,
        })
    }

    pub(crate) fn uses_rt_scheduler(&self) -> bool {
        self.rt.is_some()
    }

    /// Starts staging consecutive non-inline `RtScheduler` entries from a
    /// multi-command submit into `self.rt_batch`, avoiding per-entry
    /// `rt.inner.queue.lock()` and `asahi_g17_rt_sub_queue` wake bounce.
    pub(crate) fn begin_rt_batch(&mut self, count: usize) -> Result {
        if self.rt.is_none() || count <= 1 {
            return Ok(());
        }
        self.rt_batch.reserve(count, GFP_KERNEL)?;
        self.rt_batch_budget = count;
        self.rt_queue_reserved = 0;
        self.rt_batch_active = true;
        Ok(())
    }

    /// Pushes all staged `rt_batch` entries into `rt.inner.queue` in FIFO order
    /// under a single mutex acquisition, increments `backlog` for every entry
    /// before unlocking, and issues a single `asahi_g17_rt_sub_queue(sub)` wake.
    /// Infallible because `Scheduler::enqueue()` pre-reserves `q.entries` before
    /// allocating each staged entry's scheduled fence.
    pub(crate) fn flush_rt_batch(&mut self) {
        if self.rt_batch.is_empty() {
            return;
        }
        let Some(rt) = &self.rt else {
            self.rt_batch.clear();
            self.rt_queue_reserved = 0;
            return;
        };
        let count = self.rt_batch.len();
        {
            let mut q = rt.inner.queue.lock();
            if q.head >= q.entries.len() {
                q.entries.clear();
                q.head = 0;
            }
            for entry in self.rt_batch.drain_all() {
                self.backend.count_backlog(&entry.packet);
                let pushed = q.entries.push_within_capacity(Some(entry));
                debug_assert!(pushed.is_ok());
            }
        }
        self.rt_queue_reserved = self.rt_queue_reserved.saturating_sub(count);
        let sub = rt.inner.sub.load(Ordering::Acquire);
        if !sub.is_null() {
            // SAFETY: `sub` is valid for the lifetime of `rt`.
            unsafe { asahi_g17_rt_sub_queue(sub) };
        }
    }

    /// Ends an active submit batch and flushes any staged entries.
    pub(crate) fn end_rt_batch(&mut self) {
        self.rt_batch_active = false;
        self.flush_rt_batch();
        self.rt_batch_budget = 0;
        self.rt_queue_reserved = 0;
    }

    pub(crate) fn enqueue(
        &mut self,
        packet: Arc<Packet>,
        dependencies: InlineFences,
        early: bool,
        publication: Option<super::completion::PreparedPublication>,
        doorbells: &mut InlineDoorbellGuard<'_, B>,
        defer_doorbell: bool,
    ) -> Result<Fences> {
        let dependency_count = dependencies.len();
        super::trace::schedule(&packet, 0, dependency_count as i32);
        let completed = packet.completion.fence();
        let host_timestamps = packet.completion.has_timestamps();
        // Expose any ordered publication so later commands that overlap execution
        // with this command still order their completion and error propagation.
        let host_publication = packet.completion.publication();
        if self.allowance_ms > super::timeout::DEFAULT_ALLOWANCE_MS {
            packet.allowance_end.store(u64::MAX, Ordering::Relaxed);
        }
        if let Some(rt) = &self.rt {
            packet.completion.mark_accepted();
            if let Some(publication) = publication {
                publication.activate();
            }
            let inline = early
                && self.rt_batch.is_empty()
                && self
                    .backend
                    .try_early(&packet, doorbells.state_mut(), defer_doorbell);
            if !inline {
                // Wake firmware for any earlier deferred inline commands before
                // handing this non-inline job to the RT scheduler.
                doorbells.flush_now();
            }
            // Why a command was queued instead of published inline (phase 2):
            // 2 = waiting on dependencies, 3 = try_early() fell back,
            // 4 = deferred by per-submit inline render budget.
            let queued_reason = if dependency_count != 0 {
                2
            } else if early {
                3
            } else {
                4
            };
            super::trace::schedule(&packet, if inline { 1 } else { 2 }, queued_reason);
            let scheduled = if inline {
                if packet.is_published() {
                    rt.inner.record_inline_active(&packet, self.allowance_ms);
                }
                rt.signaled.clone()
            } else if self.rt_batch_active {
                if let Err(err) = self.rt_batch.reserve(1, GFP_KERNEL) {
                    let err: Error = err.into();
                    packet.completion.fail_unpublished(err);
                    return Err(err);
                }
                if self.rt_queue_reserved <= self.rt_batch.len() {
                    let need = self.rt_batch_budget.max(self.rt_batch.len() + 1);
                    let reserve_res = {
                        let mut q = rt.inner.queue.lock();
                        if q.head >= q.entries.len() {
                            q.entries.clear();
                            q.head = 0;
                        }
                        q.entries.reserve(need, GFP_KERNEL)
                    };
                    if let Err(err) = reserve_res {
                        let err: Error = err.into();
                        packet.completion.fail_unpublished(err);
                        return Err(err);
                    }
                    self.rt_queue_reserved = need;
                }
                let scheduled_uf = match rt.next_scheduled_fence() {
                    Ok(f) => f,
                    Err(err) => {
                        packet.completion.fail_unpublished(err);
                        return Err(err);
                    }
                };
                let scheduled_f = Fence::from_fence(&scheduled_uf);
                let ready_f = if host_timestamps {
                    completed.clone()
                } else {
                    scheduled_f.clone()
                };
                let entry = RtEntry {
                    packet: packet.clone(),
                    dependencies,
                    dep_index: 0,
                    scheduled: scheduled_uf,
                    allowance_ms: self.allowance_ms,
                };
                if packet.completion.needs_source_ready() {
                    packet
                        .completion
                        .set_source_ready(packet.engine() == Engine::Compute, ready_f);
                }
                let pushed = self.rt_batch.push_within_capacity(entry);
                debug_assert!(pushed.is_ok());
                scheduled_f
            } else {
                let scheduled_f = {
                    let mut q = rt.inner.queue.lock();
                    if q.head >= q.entries.len() {
                        q.entries.clear();
                        q.head = 0;
                    }
                    if let Err(err) = q.entries.reserve(1, GFP_KERNEL) {
                        drop(q);
                        let err: Error = err.into();
                        packet.completion.fail_unpublished(err);
                        return Err(err);
                    }
                    let scheduled_uf = match rt.next_scheduled_fence() {
                        Ok(f) => f,
                        Err(err) => {
                            drop(q);
                            packet.completion.fail_unpublished(err);
                            return Err(err);
                        }
                    };
                    let scheduled_f = Fence::from_fence(&scheduled_uf);
                    let ready_f = if host_timestamps {
                        completed.clone()
                    } else {
                        scheduled_f.clone()
                    };
                    let entry = RtEntry {
                        packet: packet.clone(),
                        dependencies,
                        dep_index: 0,
                        scheduled: scheduled_uf,
                        allowance_ms: self.allowance_ms,
                    };
                    if packet.completion.needs_source_ready() {
                        packet
                            .completion
                            .set_source_ready(packet.engine() == Engine::Compute, ready_f);
                    }
                    self.backend.count_backlog(&packet);
                    let pushed = q.entries.push_within_capacity(Some(entry));
                    debug_assert!(pushed.is_ok());
                    scheduled_f
                };
                let sub = rt.inner.sub.load(Ordering::Acquire);
                if !sub.is_null() {
                    // SAFETY: `sub` is valid for the lifetime of `rt`.
                    unsafe { asahi_g17_rt_sub_queue(sub) };
                }
                scheduled_f
            };
            let ready = if host_timestamps {
                completed.clone()
            } else {
                scheduled.clone()
            };
            return Ok(Fences {
                ready,
                scheduled,
                completed,
                publication: host_publication,
                timestamp_waits: None,
                producers: None,
                owner: packet.completion.clone(),
                inline_published: inline && packet.is_published(),
            });
        }
        let mut job = self.entity.as_mut().ok_or(EINVAL)?.new_job(
            1,
            Job {
                backend: self.backend.clone(),
                packet: packet.clone(),
                allowance_ms: self.allowance_ms,
            },
        )?;
        if dependencies.len() > MERGED_DEPENDENCIES {
            job.add_dependency(super::sync_input::merge(&dependencies)?)?;
        } else {
            for dependency in dependencies {
                job.add_dependency(dependency)?;
            }
        }
        let mut job = job.arm();
        packet.completion.mark_accepted();
        if let Some(publication) = publication {
            publication.activate();
        }
        let scheduled = job.fences().scheduled();
        let ready = if host_timestamps {
            completed.clone()
        } else {
            scheduled.clone()
        };
        // All fallible scheduler setup precedes early hardware publication. The
        // scheduler still owns watchdog, credits and cancellation after push.
        let inline = early
            && self
                .backend
                .try_early(&packet, doorbells.state_mut(), defer_doorbell);
        if !inline {
            // Wake firmware for any earlier deferred inline commands before
            // handing this non-inline job to drm_sched.
            doorbells.flush_now();
        }
        // Why a command was queued instead of published inline (phase 2).
        let queued_reason = if dependency_count != 0 {
            2
        } else if early {
            3
        } else {
            0
        };
        super::trace::schedule(&packet, if inline { 1 } else { 2 }, queued_reason);
        if !inline {
            if packet.completion.needs_source_ready() {
                packet
                    .completion
                    .set_source_ready(packet.engine() == Engine::Compute, ready.clone());
            }
            self.backend.count_backlog(&packet);
        }
        job.push();
        Ok(Fences {
            ready,
            scheduled,
            completed,
            publication: host_publication,
            timestamp_waits: None,
            producers: None,
            owner: packet.completion.clone(),
            inline_published: inline && packet.is_published(),
        })
    }
}

#[kernel::macros::kunit_tests(asahi_g17_job_expiry)]
mod tests {
    use super::{alloc_rt_scheduled_fence, fence_status, PublishedExpiry};
    use kernel::{
        c_str,
        dma_fence::{Fence, FenceContexts, RawDmaFence},
        prelude::*,
    };

    #[test]
    fn only_an_expiry_after_a_published_one_is_again() {
        let mut expiry = PublishedExpiry::default();
        // Expiries before publication (capacity or graph waits) are never again.
        assert!(!expiry.expire(false));
        assert!(!expiry.expire(false));
        // The first published expiry is the command's own; every later one is again.
        assert!(!expiry.expire(true));
        assert!(expiry.expire(true));
        assert!(expiry.expire(true));
        // Published at the read stays published: a later unpublished read cannot reset it.
        assert!(expiry.expire(false));
    }

    #[test]
    fn rt_scheduled_fences_share_monotonic_fifo_context_distinct_from_signaled() -> Result {
        let fences = FenceContexts::new(
            1,
            c_str!("aurora_g17_rt_sched_test"),
            kernel::static_lock_class!(),
        )?;
        let signaled_uf = super::super::fence::independent(&fences)?;
        signaled_uf.signal();
        let signaled = Fence::from_fence(&signaled_uf);
        // SAFETY: `signaled` owns a live dma_fence; `context` is immutable after init.
        let signaled_ctx = unsafe { (*signaled.raw()).context };

        let s1 = alloc_rt_scheduled_fence(&fences)?;
        let s2 = alloc_rt_scheduled_fence(&fences)?;
        let s3 = alloc_rt_scheduled_fence(&fences)?;
        let s4 = alloc_rt_scheduled_fence(&fences)?;

        let all = [&s1, &s2, &s3, &s4];
        // SAFETY: Each `UserFence` owns a live dma_fence; `context`/`seqno` are immutable.
        let ctx0 = unsafe { (*all[0].raw()).context };
        assert_ne!(ctx0, signaled_ctx);
        let mut prev_seq = 0u64;
        for uf in all {
            // SAFETY: As above.
            let (ctx, seq) = unsafe { ((*uf.raw()).context, (*uf.raw()).seqno) };
            assert_eq!(ctx, ctx0);
            assert!(seq > prev_seq);
            prev_seq = seq;
        }

        // Normal FIFO signaling (s1, s2) followed by error/drop teardown (s3, s4).
        let f1 = Fence::from_fence(&s1);
        let f2 = Fence::from_fence(&s2);
        let f3 = Fence::from_fence(&s3);
        let f4 = Fence::from_fence(&s4);
        assert_eq!(fence_status(&f1), 0);
        s1.signal();
        assert!(fence_status(&f1) > 0);
        assert_eq!(fence_status(&f2), 0);
        s2.signal();
        assert!(fence_status(&f2) > 0);

        s3.set_error(ECANCELED);
        s3.signal();
        s4.set_error(ECANCELED);
        s4.signal();
        assert_eq!(fence_status(&f3), ECANCELED.to_errno());
        assert_eq!(fence_status(&f4), ECANCELED.to_errno());
        Ok(())
    }
}
