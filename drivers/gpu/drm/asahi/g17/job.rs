// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Immutable submissions and the DRM scheduler boundary for independent engines.

use super::{command::Validated, completion::Completion, context::Context};
use crate::driver::AsahiDrmDevice;
use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU64, AtomicU8, Ordering};
use kernel::{
    bindings, c_str,
    cpu::CpuId,
    cpumask::Cpumask,
    workqueue,
    dma_fence::{Fence, RawDmaFence},
    drm::sched,
    prelude::*,
    sync::{Arc, UniqueArc},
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
    /// Number of render passes in the submit ioctl that created this packet.
    pub(crate) batch_renders: u16,
    inputs: KVVec<Fence>,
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
        inputs: KVVec<Fence>,
        shared_inputs: Option<super::sync_input::CommandInputs>,
        producers: Option<Producers>,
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
            batch_renders,
            inputs,
            shared_inputs,
            producers,
            publication: AtomicU8::new(0),
            cancelled: AtomicBool::new(false),
            early: AtomicI32::new(0),
            backlog: AtomicBool::new(false),
            allowance_end: AtomicU64::new(0),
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

/// The backend retains visible packets through exact retirement or processor stop.
/// It performs all completion signalling after releasing the device mutex.
pub(crate) trait Backend: Send + Sync {
    /// Device detector retained by render completions after queue teardown.
    fn input_sources(&self, _inputs: &[crate::file::SyncItem])
        -> Option<Arc<super::sync_input::Sources>> { None }
    /// Firmware input sources for a render consumer (same-execution M5 queues only).
    fn render_input_sources(&self, _inputs: &[crate::file::SyncItem])
        -> Option<Arc<super::sync_input::Sources>> { None }

    fn feed(&self) -> Option<Arc<super::feed::Feed>> {
        None
    }

    /// The device accepts command submission (an M5 GPU before its queues take submission
    /// does not).
    fn supports_submission(&self) -> bool { true }
    /// Whether this backend's scheduler workers run in their queue creator's cluster.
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
    fn try_early(&self, packet: &Arc<Packet>) -> bool;
    fn count_backlog(&self, packet: &Packet);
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

pub(crate) struct Scheduler<B: Backend> {
    // Cancel entity jobs before dropping the scheduler's owning reference.
    entity: sched::Entity<Job<B>>,
    _scheduler: sched::Scheduler<Job<B>>,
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
            // The run and free work stays in the creating CPU's cluster, as the event work
            // follows the submitter, instead of wherever an unbound worker last ran.
            let cluster = Cpumask::cluster_of(CpuId::current());
            // Without a cpu-map in the device tree each CPU is its own cluster: the queue then
            // stays unrestricted rather than tied to the one CPU that created it.
            if cluster.weight() > 1 {
                queue.restrict(cluster)?;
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
        let device = dev.as_ref().as_ref();
        let scheduler = sched::Scheduler::new_with_queues(
            device, 1, credits, 0, TIMEOUT_MS, name, Some(submit_wq), Some(backend.fence_queue()),
        )?;
        let entity = sched::Entity::new(&scheduler, sched::Priority::Kernel)?;
        Ok(Self {
            entity,
            _scheduler: scheduler,
            backend,
            allowance_ms,
        })
    }

    pub(crate) fn enqueue(
        &mut self,
        packet: Arc<Packet>,
        dependencies: KVVec<Fence>,
        early: bool,
        publication: Option<super::completion::PreparedPublication>,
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
        let mut job = self.entity.new_job(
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
        let inline = early && self.backend.try_early(&packet);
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
    use super::PublishedExpiry;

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
}
