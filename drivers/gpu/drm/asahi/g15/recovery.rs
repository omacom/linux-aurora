// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Hang detection, kills, the halt/resume handshake and fail-stop.
//!
//! The pure parts are in [`logic`] (host-tested); [`seams`] adapts the engine, register and VM
//! state they decide on.
//!
//! - Host deadline `g15_deadline_ms` (5000) from the oldest prefix's start or last progress
//!   (a firmware stamp moving on an engine where that prefix still has work), renewed at every
//!   retirement. At expiry with `HANG_PREEMPT`: arm the kill for the oldest prefix (compute
//!   divisor +0x1c while its computes are unfinished, else fragment +0x24).
//! - Compute deadline `g15_compute_deadline_ms` (1000: a compute may run for up to 1 s): the
//!   oldest prefix's first unfinished compute has its predecessors done, its FS wait reached,
//!   its record consumed and the work ring READ past it, with no progress: class 2 -> kill;
//!   class 0 -> fail-stop. Measured from the started compute: the total order never blames a
//!   job for another VM's older work.
//! - Kill: Globals divisor = 1, DEVCTL 0x13 posted without waiting; publication frozen; 2 s
//!   budget: (a) the prefix retires -> ETIMEDOUT, VM lost, later same-VM prefixes EIO; render
//!   allocators re-initialized only for a fragment kill; waited disarm before publishing
//!   anything; (b) an error event -> handshake, then disarm; (c) timeout -> fail-stop.
//! - Handshake on an error event or receipt fault: drop pending growth requests; wait up to
//!   200 x ~1-1.5 ms for Control+0x4590 = 1 while draining; write halted = 0, barrier,
//!   resume = 1; wait <= 500 ms for the firmware to clear resume; wait <= 1000 polls for a full
//!   drain, answering up to 4 further halts the same way. Then fail every published prefix
//!   (EIO on fault, ETIMEDOUT on timeout) and latch the VM error; if any had renders, set
//!   fs_resync and reinit so the next first TA waits on the FS stamp actually reached and an
//!   exclusive priming prefix rebuilds the render allocators. A firmware error with nothing
//!   published is answered and blames nobody.
//! - Fail-stop (latched until reboot, every VM EIO, published owners retained): publication
//!   error after a queue WRITE advanced; recovery off, RTKit crash, no halt, resume not
//!   consumed, not drained, more than 4 further halts, failed disarm; deadline without event
//!   and no effective kill; class-0 compute hang; unanswerable TA stall.
//!
//! # The poll pass (poll.rs)
//!
//! 1. Failed ([`Recovery::failed`]): nothing.
//! 2. Nothing published and [`Firmware::recovery_idle`]: nothing, no repoll.
//! 3. Drain and retire. For each retired oldest prefix, [`Firmware::retire_outcome`] gives its
//!    result (the kill outcome (a), or EIO for a doomed prefix); a receipt fault sets
//!    [`Recovery::receipt_fault`].
//! 4. [`Firmware::answer_growth`] (pools.rs).
//! 5. [`Firmware::check_hangs`]: waited disarm after an ended kill, progress, compute hang,
//!    host deadline, recovery or fail-stop. `Err` = fail-stop done (flights failed, VMs failed,
//!    pending drained): return it so `Shared::fail_stop` latches.
//! 6. Publish (frozen while [`Recovery::armed`]); repoll while anything is published or armed.

pub(crate) mod logic;
mod seams;

use kernel::{
    bindings, device,
    prelude::*,
    sync::Arc,
    time::{ClockSource, Monotonic},
};

use logic::{Failure, HangAction, HangInputs};

use super::fw::channels::{devctl, DevCtl, RING_SLOTS};
use super::fw::initdata::{control, globals};
use super::hw::{sizes, tuning};
use super::job::{Completions, Job, OwnerOf};
use super::{params, Firmware};

static_assert!(logic::COMPUTE_KILL == globals::COMPUTE_KILL);
static_assert!(logic::FRAGMENT_KILL == globals::FRAGMENT_KILL);
static_assert!(logic::COMPUTE_MONITOR == globals::COMPUTE_MONITOR);
static_assert!(logic::QUEUE_CAP == sizes::QUEUE_CAP);
static_assert!(logic::CHANNEL_SLOTS == RING_SLOTS);
static_assert!(logic::TA == super::channel::Channel::Ta as usize);
static_assert!(logic::FS == super::channel::Channel::Fs as usize);
static_assert!(logic::COMPUTE == super::channel::Channel::Compute as usize);

/// Monotonic time, ns.
pub(crate) fn now_ns() -> u64 {
    <Monotonic as ClockSource>::ktime_get() as u64
}

/// One recovery poll interval, 1-1.5 ms.
fn poll_sleep() {
    // SAFETY: Sleeping is allowed here: the poll work and the scheduler's run path hold only
    // the device mutex.
    unsafe { bindings::usleep_range_state(1000, 1500, bindings::TASK_UNINTERRUPTIBLE) };
}

/// Orders firmware-visible stores and loads: a full `dsb sy`, at least as strong as `wmb()`,
/// `mb()` and `smp_rmb()`.
fn barrier() {
    crate::mem::sync();
}

/// A result as logged: 0 or a negative errno.
fn errno(result: &Result) -> i32 {
    match result {
        Ok(()) => 0,
        Err(error) => error.to_errno(),
    }
}

/// Queues `job`'s completion once. Without memory for the deferred completion list, completes
/// `job` in place under the caller's device lock so signalling is never lost.
pub(crate) fn push_completion(done: &mut Completions, job: &Arc<Job>, result: Result) {
    if done.iter().any(|(queued, _)| Arc::ptr_eq(queued, job)) {
        return;
    }
    if done.push((job.clone(), result), GFP_KERNEL).is_err() {
        // Signalling must not be lost: complete in place, under the caller's device lock.
        pr_err!(
            "G15: no memory to queue completion for job {}; completing in place\n",
            job.id
        );
        job.complete(result);
    }
}

/// Hang and recovery state.
pub(crate) struct Recovery {
    /// Host deadline and compute no-progress deadline, monotonic ns; [`logic::EXPIRED`] (0)
    /// has passed; renewed by [`Firmware::renew_deadlines`].
    pub(crate) deadline_ns: u64,
    pub(crate) compute_deadline_ns: u64,
    /// An armed kill: the Globals divisor offset (0x1c compute, 0x24 fragment) and when it was
    /// armed. Publication is frozen while it is set (`Engine::frozen` mirrors it).
    pub(crate) armed: Option<(usize, u64)>,
    /// The prefix the kill was armed for retired: the disarm is pending.
    pub(crate) kill_ended: bool,
    /// After a recovered render abort: the next first TA waits on the FS stamp reached, and an
    /// exclusive priming prefix rebuilds the render allocators. The engine clears both when
    /// it publishes renders.
    pub(crate) fs_resync: bool,
    pub(crate) reinit: bool,
    /// Firmware error and fault events already answered.
    pub(crate) errors_seen: u32,
    pub(crate) faults_seen: u32,
    /// The retirement check of this poll pass saw a fault; set by the poll pass, consumed by
    /// [`Firmware::check_hangs`].
    pub(crate) receipt_fault: bool,
    /// The latched backend failure: nothing is accepted or published again.
    pub(crate) failed: Option<Error>,
    /// Statistics (debugfs keys `recoveries`, `hang_kills`).
    pub(crate) recoveries: u64,
    pub(crate) hang_kills: u64,
    /// Statistics (debugfs line `failstops ...`): fail-stops, and handshakes that ended
    /// because the firmware did not halt, did not consume resume, or did not drain.
    pub(crate) failstops: u64,
    pub(crate) halt_timeouts: u64,
    pub(crate) resume_timeouts: u64,
    pub(crate) drain_timeouts: u64,
    /// The last recovery answered a further halt: the firmware state after it is suspect, so a
    /// timeout of the next prefix blames nobody permanently. Cleared by any good retirement.
    pub(crate) probation: bool,
    /// Further halts answered by the current handshake.
    halts: u32,
    /// Statistics: prefixes failed as collateral under probation.
    pub(crate) collateral: u64,
}

impl Recovery {
    pub(crate) fn new() -> Self {
        Self {
            deadline_ns: logic::EXPIRED,
            compute_deadline_ns: logic::EXPIRED,
            armed: None,
            kill_ended: false,
            fs_resync: false,
            reinit: false,
            errors_seen: 0,
            faults_seen: 0,
            receipt_fault: false,
            failed: None,
            recoveries: 0,
            hang_kills: 0,
            failstops: 0,
            halt_timeouts: 0,
            resume_timeouts: 0,
            drain_timeouts: 0,
            probation: false,
            halts: 0,
            collateral: 0,
        }
    }

    /// The latched backend failure, if any.
    pub(crate) fn failed(&self) -> Option<Error> {
        self.failed
    }

    /// The poll must run again soon besides any published prefix: a kill is armed.
    pub(crate) fn needs_repoll(&self) -> bool {
        self.armed.is_some()
    }
}

impl Firmware {
    /// The GPU device, for logging.
    pub(crate) fn dev(&self) -> &device::Device {
        &self.pools.dev
    }

    /// Renews the host and compute deadlines from now: at the publication of a prefix with
    /// nothing in flight, at every retirement, and on progress.
    pub(crate) fn renew_deadlines(&mut self) {
        let (deadline, compute) = logic::renew(
            now_ns(),
            params::deadline_ms(),
            params::compute_deadline_ms(),
        );
        self.recovery.deadline_ns = deadline;
        self.recovery.compute_deadline_ns = compute;
    }

    /// Firmware error events arrived that recovery has not answered.
    fn new_errors(&self) -> bool {
        self.events.errors != self.recovery.errors_seen
    }

    /// Nothing for the poll pass to do when nothing is published: no kill armed (whose prefix
    /// ended) and no firmware error event to answer (the pass is skipped without a repoll).
    pub(crate) fn recovery_idle(&self) -> bool {
        self.recovery.armed.is_none() && !self.new_errors()
    }

    /// `(recoveries, hang_kills)` for `aurora-g15/stats`.
    pub(crate) fn recovery_counts(&self) -> (u64, u64) {
        (self.recovery.recoveries, self.recovery.hang_kills)
    }

    /// The result of the oldest published prefix, which just retired.
    /// Retired after an armed request (the first such retirement): the firmware ended it.
    /// Its job fails with ETIMEDOUT and its client's VM is lost, like a hang reset; later
    /// prefixes (same VM) may have been ended by the request too before it is restored: they
    /// fail with EIO. A compute request ends compute work only: the prefix's renders completed
    /// with their own receipts and the render allocators stay; only a fragment kill of a
    /// prefix with renders re-initializes them. Otherwise a doomed prefix fails with EIO.
    pub(crate) fn retire_outcome(&mut self) -> Result {
        let doomed = self.engine.flights.first().is_some_and(|f| f.doomed);
        let offset = match self.recovery.armed {
            Some((offset, _)) if !self.recovery.kill_ended => offset,
            _ => {
                if doomed {
                    if let Some(flight) = self.engine.flights.first() {
                        flight.job.vm.status.note_recovery_guilty();
                        for job in flight.group.iter() {
                            job.vm.status.note_recovery_guilty();
                        }
                    }
                    return Err(EIO);
                }
                return Ok(());
            }
        };
        self.recovery.kill_ended = true;
        self.recovery.probation = false;
        self.recovery.hang_kills += 1;
        if self.receipts(0).renders != 0 && offset == logic::FRAGMENT_KILL {
            // Aborted scene: PB state untrusted.
            self.recovery.reinit = true;
            self.pools.rebuild_swap_pending = true;
        }
        if let Some(flight) = self.engine.flights.first() {
            flight.job.vm.status.note_recovery_guilty();
            for job in flight.group.iter() {
                job.vm.status.note_recovery_guilty();
            }
        }
        for flight in self.engine.flights.iter_mut().skip(1) {
            flight.doomed = true;
        }
        let ctx = self.engine.flights.first().map_or(0, |f| f.job.slot());
        let owner = OwnerOf(self.engine.flights.first().map(|f| f.job.owner));
        let kind = if offset == logic::FRAGMENT_KILL {
            "fragment"
        } else {
            "compute"
        };
        dev_warn!(
            self.dev(),
            "hung submission of ctx {} ({}) ended by the firmware's {} request\n",
            ctx,
            owner,
            kind
        );
        Err(ETIMEDOUT)
    }

    /// The hang and recovery branches of the poll pass, after retirement and growth. `Err`
    /// means the backend fail-stopped here: published prefixes failed and retained, every VM
    /// failed, pending jobs failed; the caller latches [`crate::g15::Shared::fail_stop`] and
    /// publishes nothing.
    pub(crate) fn check_hangs(&mut self, done: &mut Completions) -> Result {
        if let Some(error) = self.recovery.failed {
            return Err(error);
        }
        let fault = core::mem::take(&mut self.recovery.receipt_fault);
        // The request's prefix ended: restore the divisor (and wait for its import) before
        // anything is published, unless a firmware error arrived meanwhile: the firmware may
        // have halted, and the recovery below answers it first, then restores the divisor.
        if self.recovery.kill_ended
            && !fault
            && self.transport_error().is_none()
            && !self.new_errors()
            && self.preempt_disarm().is_err()
        {
            // Not restored: fail below.
            self.recovery.deadline_ns = logic::EXPIRED;
        }
        let flight = !self.engine.flights.is_empty();
        if flight && self.recovery.armed.is_none() {
            self.progress();
        }
        let now = now_ns();
        let inputs = HangInputs {
            flight,
            armed: self.recovery.armed.is_some(),
            fault,
            transport: self.transport_error().is_some(),
            new_errors: self.new_errors(),
            compute_deadline_expired: logic::expired(now, self.recovery.compute_deadline_ns),
            deadline_expired: logic::expired(now, self.recovery.deadline_ns),
            class: tuning::COMPUTE_QUEUE_CLASS,
            recovery: params::recovery(),
            hang_preempt: tuning::HANG_PREEMPT,
        };
        let decision = logic::decide(&inputs, || self.compute_hang_now());
        if decision.compute_hang {
            self.report("compute hang");
        }
        let ctx = self.engine.flights.first().map_or(0, |f| f.job.slot());
        let owner = OwnerOf(self.engine.flights.first().map(|f| f.job.owner));
        if decision.class0_hang {
            dev_warn!(
                self.dev(),
                "class-0 compute hang of ctx {} ({}) (not preemptible): failing\n",
                ctx,
                owner
            );
            // Take the fail-stop branch.
            self.recovery.deadline_ns = logic::EXPIRED;
        }
        match decision.action {
            HangAction::Idle | HangAction::Wait => Ok(()),
            HangAction::ArmCompute => {
                // The started compute made no progress for its budget, with no firmware
                // event: ask the firmware to end it; publication stays frozen.
                dev_warn!(
                    self.dev(),
                    "compute of ctx {} ({}) made no progress for {} ms: asking the firmware to end it\n",
                    ctx,
                    owner,
                    params::compute_deadline_ms()
                );
                let _ = self.kill_arm(logic::COMPUTE_KILL);
                Ok(())
            }
            HangAction::ArmDeadline => {
                // Host deadline, no firmware event: let the firmware kill it.
                self.report("hung, requesting preemption");
                let offset = self.kill_offset_now();
                let _ = self.kill_arm(offset);
                Ok(())
            }
            HangAction::Fail { recover } => self.fail_or_recover(recover, fault, done),
        }
    }

    /// The failure branch: a firmware error event or a receipt fault with a live transport
    /// waits for the firmware's own halt and answers it; every published prefix fails with it.
    /// A hang in the render-only allocator rebuild prefix recovers like any render hang and
    /// re-primes. An armed request is restored after the resume, before
    /// anything is published; if it cannot be, the GPU stops. Anything else fail-stops.
    fn fail_or_recover(&mut self, recover: bool, fault: bool, done: &mut Completions) -> Result {
        let flight = !self.engine.flights.is_empty();
        let ctx = self.engine.flights.first().map_or(0, |f| f.job.slot());
        let owner = OwnerOf(self.engine.flights.first().map(|f| f.job.owner));
        self.report(if flight {
            "prefix FAILED"
        } else {
            "firmware error with no prefix published"
        });
        let render = (0..self.engine.flights.len()).any(|i| self.receipts(i).renders != 0);
        let probation = core::mem::take(&mut self.recovery.probation);
        if recover {
            let (mut error, mut recovered) = self.recover();
            if recovered && self.preempt_disarm().is_err() {
                recovered = false;
            }
            if recovered {
                let _ = self.drain_rings();
                if fault || self.saw_fault() {
                    error = EIO;
                }
                self.recovery.errors_seen = self.events.errors;
                self.recovery.faults_seen = self.events.faults;
                self.recovery.recoveries += 1;
                if render {
                    self.recovery.fs_resync = true;
                    self.recovery.reinit = true;
                    self.pools.rebuild_swap_pending = true;
                }
                // A timeout right after a recovery that answered a further halt is blamed on
                // the suspect firmware state, not on the client that happened to run next.
                let collateral = probation && error == ETIMEDOUT;
                if collateral {
                    self.recovery.collateral += 1;
                    for flight in self.engine.flights.iter() {
                        flight.job.mark_collateral();
                        for job in flight.group.iter() {
                            job.mark_collateral();
                        }
                    }
                } else {
                    // Latch recovery guilt under the engine lock before this same poll pass
                    // runs publish(), so pending jobs of the failing VM are never published
                    // before complete_all() records the sticky error after unlock.
                    for flight in self.engine.flights.iter() {
                        flight.job.vm.status.note_recovery_guilty();
                        for job in flight.group.iter() {
                            job.vm.status.note_recovery_guilty();
                        }
                    }
                }
                self.recovery.probation = self.recovery.halts != 0;
                dev_warn!(
                    self.dev(),
                    "recovered: ctx {} ({}) submission failed with {}{}\n",
                    ctx,
                    owner,
                    error.to_errno(),
                    if collateral {
                        " (collateral of the previous recovery: VM kept)"
                    } else {
                        ""
                    }
                );
                // The failing client's VM is lost; other clients continue.
                while !self.engine.flights.is_empty() {
                    self.retire_oldest(Err(error), done);
                }
                return Ok(());
            }
        }
        let error = if fault {
            EIO
        } else {
            self.transport_error().unwrap_or(ETIMEDOUT)
        };
        self.fail_stop(error, done);
        Err(error)
    }

    /// Stops the backend until reboot: restores an armed divisor if possible, latches the
    /// failure, fails and retains every published prefix, fails every live VM with EIO and
    /// fails the pending jobs (retaining those partly published). The caller returns the error
    /// so that [`crate::g15::Shared::fail_stop`] latches the device; a job the caller holds
    /// outside `engine.pending` (the job whose publication failed) is the caller's to fail and
    /// retain.
    pub(crate) fn fail_stop(&mut self, error: Error, done: &mut Completions) {
        let _ = self.preempt_disarm();
        if self.recovery.failed.is_none() {
            self.recovery.failed = Some(error);
            self.recovery.failstops += 1;
            dev_err!(
                self.dev(),
                "fail-stop: oldest published ctx {} ({})\n",
                self.engine.flights.first().map_or(0, |f| f.job.slot()),
                OwnerOf(self.engine.flights.first().map(|f| f.job.owner))
            );
        }
        // No recovery: every VM is lost, also those with no failed job.
        // Latch EIO before fail_flights() so OOM inline completion preserves EIO on the VM.
        self.fail_all_vms(EIO);
        // Published and uncertain: never release their owners.
        self.fail_flights(error, done);
        let pending = core::mem::take(&mut self.engine.pending);
        for job in pending.iter() {
            push_completion(done, job, Err(EIO));
            // A partly published job already ran commands: its owners stay retained.
            if self.job_partly_published(job) {
                self.retain(job);
            }
        }
    }

    /// Fails every published prefix: their jobs fail (each once) and, with every owner the
    /// firmware may still reference, are retained. The prefixes' storage is never released:
    /// the flights are leaked.
    pub(crate) fn fail_flights(&mut self, error: Error, done: &mut Completions) {
        let flights = core::mem::take(&mut self.engine.flights);
        self.engine.pmp_floor.report(false);
        for flight in flights.iter() {
            for job in Iterator::chain(core::iter::once(&flight.job), flight.group.iter()) {
                push_completion(done, job, Err(error));
                self.retain(job);
            }
        }
        core::mem::forget(flights);
    }

    /// Keeps `job` until reboot: its owners (VM mappings, storage) stay alive because the
    /// firmware may still reference them.
    pub(crate) fn retain(&mut self, job: &Arc<Job>) {
        if self
            .engine
            .retained
            .iter()
            .any(|kept| Arc::ptr_eq(kept, job))
        {
            return;
        }
        if self.engine.retained.push(job.clone(), GFP_KERNEL).is_err() {
            core::mem::forget(job.clone());
        }
    }

    /// The started-compute hang test on the oldest prefix.
    fn compute_hang_now(&self) -> bool {
        if self.engine.flights.is_empty() {
            return false;
        }
        match self.observe() {
            Ok(observed) => logic::compute_hang(&self.receipts(0), &self.tail(), &observed),
            Err(_) => false,
        }
    }

    /// The divisor the host deadline arms for the oldest prefix.
    fn kill_offset_now(&self) -> usize {
        let observed = self.observe().unwrap_or_default();
        logic::kill_offset(&self.receipts(0), &self.tail(), &observed)
    }

    /// Firmware DONE/READ reached the newest published ends, channels consumed, engines idle.
    fn drained(&mut self) -> bool {
        let tail = self.tail();
        match self.observe() {
            Ok(observed) if logic::queues_drained(&tail, &observed) => {
                matches!(self.engine_state(), Ok(state) if !state.busy)
            }
            _ => false,
        }
    }

    fn globals_w32(&self, offset: usize, value: u32) -> Result {
        self.init.globals.as_ref().ok_or(ENODEV)?.w32(offset, value)
    }

    fn control_r32(&self, offset: usize) -> Result<u32> {
        self.init.control.as_ref().ok_or(ENODEV)?.r32(offset)
    }

    fn control_w32(&self, offset: usize, value: u32) -> Result {
        self.init.control.as_ref().ok_or(ENODEV)?.w32(offset, value)
    }

    /// Writes a Globals divisor and waits for its import.
    pub(crate) fn preempt_set(&mut self, offset: usize, divisor: u32) -> Result {
        let ret = self.globals_w32(offset, divisor).and_then(|()| {
            barrier();
            self.devctl(&DevCtl::op(devctl::IMPORT_GLOBALS), true)
        });
        dev_info!(
            self.dev(),
            "preemption divisor Globals+{:#x}={}: {}\n",
            offset,
            divisor,
            errno(&ret)
        );
        ret
    }

    /// The class-2 compute profile: the unchanged-work compute monitor off (Globals +0x9b0 = 0,
    /// waited import) before the compute queue's first exposure (the periodic request +0x1c is
    /// 0 in the image). Called once by the backend start after the graphs are initialized.
    pub(crate) fn compute_monitor_off(&mut self) -> Result {
        if tuning::COMPUTE_QUEUE_CLASS == 2 {
            self.preempt_set(logic::COMPUTE_MONITOR, 0)
        } else {
            Ok(())
        }
    }

    /// Arms the hang request: divisor 1 at Globals `offset`, DEVCTL 0x13 posted without
    /// waiting (the firmware may halt before it consumes it), publication frozen until the
    /// outcome, whose budget is 2 s (none if the post failed).
    fn kill_arm(&mut self, offset: usize) -> Result {
        let ret = self.globals_w32(offset, 1).and_then(|()| {
            barrier();
            self.devctl(&DevCtl::op(devctl::IMPORT_GLOBALS), false)
        });
        let now = now_ns();
        self.recovery.armed = Some((offset, now));
        self.recovery.kill_ended = false;
        self.engine.frozen = true;
        self.recovery.deadline_ns = logic::kill_deadline(now, ret.is_ok());
        dev_info!(
            self.dev(),
            "hang request Globals+{:#x}=1: {}\n",
            offset,
            errno(&ret)
        );
        ret
    }

    /// Restores the armed divisor to 0 and waits for the import before anything is published
    /// again (an earlier arming record is consumed first). On failure the request stays armed
    /// and publication frozen.
    fn preempt_disarm(&mut self) -> Result {
        let Some((offset, _)) = self.recovery.armed else {
            return Ok(());
        };
        self.preempt_set(offset, 0)?;
        self.recovery.armed = None;
        self.recovery.kill_ended = false;
        self.engine.frozen = false;
        Ok(())
    }

    /// Logs the recovery handshake state: Control halt count, halted, resume and flag;
    /// HardwareData fault information; up to 16 pending records.
    fn recover_snapshot(&self, phase: &str) {
        let ctl = |offset| self.control_r32(offset).unwrap_or(0);
        let fault_info = |offset| {
            self.init
                .hwdata
                .as_ref()
                .and_then(|hw| hw.r32(self.cfg.layout.hwdata_view + offset).ok())
                .unwrap_or(0)
        };
        dev_info!(
            self.dev(),
            "recovery {}: halt_count={:#x} halted={} resume={} flag={:#x} faultinfo status={} do_not_halt={} did_not_halt={} total={}\n",
            phase,
            ctl(control::HALT_COUNT),
            ctl(control::HALTED),
            ctl(control::RESUME),
            ctl(control::FLAG),
            fault_info(0),
            fault_info(4),
            fault_info(8),
            fault_info(0x18)
        );
        let mut shown = 0;
        for i in 0..128 {
            if shown == 16 {
                break;
            }
            let info = ctl(control::PENDING + 8 * i);
            if info & 1 == 0 {
                continue;
            }
            shown += 1;
            dev_info!(
                self.dev(),
                "  pending[{}]: info {:#x} slot {} wait {:#x}\n",
                i,
                info,
                (info >> 4) & 0x7f,
                ctl(control::PENDING + 8 * i + 4)
            );
        }
    }

    /// Acknowledges a firmware halt: halted = 0, then resume = 1, ordered; nothing else. Then
    /// waits up to 500 polls for the firmware to clear resume. Returns whether it did, and
    /// the polls waited.
    fn acknowledge_halt(&mut self) -> Result<(bool, u32)> {
        self.control_w32(control::HALTED, 0)?;
        barrier();
        self.control_w32(control::RESUME, 1)?;
        barrier();
        let mut t = 0;
        while t < logic::RESUME_POLLS && self.control_r32(control::RESUME)? != 0 {
            poll_sleep();
            t += 1;
        }
        Ok((self.control_r32(control::RESUME)? == 0, t))
    }

    /// True if any unanswered type-0 fault event or non-zero firmware fault word was seen.
    fn saw_fault(&mut self) -> bool {
        self.events.faults != self.recovery.faults_seen
            || self.engine_state().is_ok_and(|state| state.fault != 0)
    }

    /// The firmware recovery handshake, with a published prefix active (or a firmware error
    /// with nothing published) and a firmware error event seen (or a receipt fault). Returns
    /// the error for the failed prefixes and whether the firmware halted, consumed the host's
    /// resume and drained; otherwise the caller fail-stops (no halt, transport failure, or a
    /// queue the firmware did not drain).
    fn recover(&mut self) -> (Error, bool) {
        // Growth requests of the failed epoch are never answered.
        self.events.grow.clear();
        barrier();
        let fault = self.engine_state().map_or(0, |state| state.fault);
        let last = self.events.last_error;
        let error = match logic::failure(fault, last.map(|e| e.kind)) {
            Failure::Fault => EIO,
            Failure::Timeout => ETIMEDOUT,
        };
        let mut saw_fault = error == EIO || self.saw_fault();
        let (kind, slot, raw) = last.map_or((0, -1, [0; 14]), |e| (e.kind, e.slot, e.raw));
        let what = if saw_fault { "fault" } else { "timeout" };
        dev_warn!(
            self.dev(),
            "GPU {}: event type {} slot {} raw {:08x?}; recovering\n",
            what,
            kind,
            slot,
            raw
        );
        self.recover_snapshot("error");
        let recovered = match self.handshake(&mut saw_fault) {
            Ok(recovered) => recovered,
            Err(e) => {
                dev_err!(
                    self.dev(),
                    "recovery: firmware state unavailable: {}\n",
                    e.to_errno()
                );
                false
            }
        };
        let error = if saw_fault { EIO } else { error };
        (error, recovered)
    }

    /// Deadline-bounded PB backing refill for the recovery drain so post-resume growth cannot
    /// stall permanently on reserve exhaustion while still honoring `deadline_ns`.
    fn refill_backing_until(&mut self, deadline_ns: u64) {
        let render = (0..self.engine.flights.len()).any(|i| self.receipts(i).renders != 0);
        if self.recovery.reinit && !render {
            return;
        }
        while self.pools.ledger.refill_due() && super::engine::now_ns() < deadline_ns {
            let result = (|| -> Result {
                let gem = self.pools.back_one_chunk()?;
                let i = self.pools.chunk_count() - 1;
                for flight in self.engine.flights.iter() {
                    flight.job.vm.map_chunk(i, gem.clone())?;
                }
                Ok(())
            })();
            match result {
                Ok(()) => {
                    self.pools.ledger.back_chunk();
                    self.pools.stats.refills += 1;
                }
                Err(e) => {
                    let backed = self.pools.backed_chunks();
                    if self.pools.chunk_count() > backed {
                        for flight in self.engine.flights.iter() {
                            flight.job.vm.unmap_heap_above(backed);
                        }
                        self.pools.truncate_chunks(backed);
                    }
                    dev_warn!(
                        self.dev(),
                        "PB heap: drain backing chunk {} failed: {} ({} of {} blocks posted)\n",
                        backed,
                        e.to_errno(),
                        self.pools.ledger.posted,
                        self.pools.ledger.backed
                    );
                    return;
                }
            }
        }
    }

    /// Bounded PB growth answer loop for the recovery drain: stops before posting once
    /// `deadline_ns` has elapsed, the firmware halted, the transport failed, or the DEVCTL ring
    /// has an unconsumed record, bounds every DEVCTL 7 wait and backing refill to `deadline_ns`,
    /// and returns `(acknowledged_replies, devctl_failed)`.
    fn answer_growth_drain(&mut self, deadline_ns: u64) -> (u64, bool) {
        let before = self.pools.stats.replies_ok;
        let mut devctl_failed = false;
        let mut waited = false;
        let queued = self.events.grow.len();
        for _ in 0..queued {
            if super::engine::now_ns() >= deadline_ns
                || self.transport_error().is_some()
                || self.init.halted().unwrap_or(true)
                || !self.channels.devctl_ready().unwrap_or(false)
            {
                break;
            }
            let Ok(request) = self.events.grow.remove(0) else {
                break;
            };
            let ok_before = self.pools.stats.replies_ok;
            let bad_before = self.pools.stats.bad;
            self.channels.devctl_deadline_ns = Some(deadline_ns);
            let answered = self.answer_one_growth_request(&request);
            self.channels.devctl_deadline_ns = None;
            match answered {
                Ok(true) => {
                    self.pools.stats.requests += 1;
                    // Stop answering further requests if DEVCTL 7 failed or timed out
                    // (admitted reply did not complete and was not rejected as bad).
                    if self.pools.stats.replies_ok == ok_before
                        && self.pools.stats.bad == bad_before
                    {
                        devctl_failed = true;
                        break;
                    }
                }
                Ok(false) => {
                    self.pools.stats.waits += 1;
                    if self.events.grow.insert_within_capacity(0, request).is_err() {
                        self.pools.stats.bad += 1;
                    }
                    waited = true;
                    self.refill_backing_until(deadline_ns);
                    break;
                }
                Err(e) => {
                    self.pools.stats.requests += 1;
                    self.pools.stats.bad += 1;
                    dev_err!(
                        self.dev(),
                        "PB growth request {} ctx {} not answered: {}\n",
                        request[super::fw::buffer::grow_request::COUNTER],
                        request[super::fw::buffer::grow_request::CONTEXT],
                        e.to_errno()
                    );
                }
            }
        }
        if !devctl_failed
            && !waited
            && super::engine::now_ns() < deadline_ns
            && self.transport_error().is_none()
            && !self.init.halted().unwrap_or(true)
        {
            self.refill_backing_until(deadline_ns);
        }
        (self.pools.stats.replies_ok.saturating_sub(before), devctl_failed)
    }

    /// The halt, resume and drain steps of [`Self::recover`].
    fn handshake(&mut self, saw_fault: &mut bool) -> Result<bool> {
        // The event precedes the halt publication: wait for the real halt.
        let mut t = 0;
        while t < logic::HALT_POLLS && self.control_r32(control::HALTED)? != 1 {
            let _ = self.drain_rings();
            if self.saw_fault() {
                *saw_fault = true;
            }
            poll_sleep();
            t += 1;
        }
        if self.saw_fault() {
            *saw_fault = true;
        }
        if self.control_r32(control::HALTED)? != 1 || self.transport_error().is_some() {
            dev_err!(self.dev(), "recovery: firmware did not halt ({} ms)\n", t);
            self.recovery.halt_timeouts += 1;
            return Ok(false);
        }
        self.recover_snapshot("halted");
        let (resumed, t) = self.acknowledge_halt()?;
        if !resumed || self.transport_error().is_some() {
            dev_err!(self.dev(), "recovery: resume not consumed ({} ms)\n", t);
            self.recovery.resume_timeouts += 1;
            return Ok(false);
        }
        // The firmware clears resume before finishing: wait for the queues to drain. Work of
        // the failed prefixes that runs after the resume can fail in turn (a compute that
        // waited on the aborted FS hitting a firmware compute timeout): its own halt is
        // answered the same way, a bounded number of times, and the drain continues.
        let mut halts = 0;
        self.recovery.halts = 0;
        let mut t = 0;
        let drain_budget_ns = logic::DRAIN_POLLS as u64 * 1_000_000;
        let mut drain_deadline = super::engine::now_ns().saturating_add(drain_budget_ns);
        let mut grown: u64 = 0;
        let mut grow_failed = false;
        while t < logic::DRAIN_POLLS
            && super::engine::now_ns() < drain_deadline
            && !self.drained()
        {
            let _ = self.drain_rings();
            if self.saw_fault() {
                *saw_fault = true;
            }
            let halted = self.control_r32(control::HALTED)? == 1;
            if halted
                && self.transport_error().is_none()
                && halts < logic::FURTHER_HALTS
            {
                halts += 1;
                self.recovery.halts = halts;
                self.recover_snapshot("halted again");
                if !self.acknowledge_halt()?.0 {
                    dev_err!(
                        self.dev(),
                        "recovery: resume after a further halt not consumed\n"
                    );
                    self.recovery.resume_timeouts += 1;
                    return Ok(false);
                }
                // Restart the drain wait, counting this poll.
                t = 1;
                grow_failed = false;
                drain_deadline = super::engine::now_ns().saturating_add(drain_budget_ns);
                continue;
            }
            // Renders of the failed prefixes that run after the resume can ask for PB growth;
            // the poll pass that normally answers is not running, and an unanswered request
            // leaves the TA waiting on the host with no firmware timeout (busy, no halt) until
            // the drain gives up. Requests from before the halt were dropped above (epoch gate),
            // so only post-resume ones are answered here while the firmware is running cleanly
            // and within the drain wall-clock budget.
            if !halted
                && !grow_failed
                && self.transport_error().is_none()
                && !self.events.grow.is_empty()
                && super::engine::now_ns() < drain_deadline
            {
                let (acked, failed) = self.answer_growth_drain(drain_deadline);
                grown += acked;
                if failed {
                    grow_failed = true;
                }
            }
            poll_sleep();
            t += 1;
        }
        if self.saw_fault() {
            *saw_fault = true;
        }
        self.recover_snapshot("resumed");
        if grown != 0 {
            dev_info!(
                self.dev(),
                "recovery: answered {} PB growth request(s) during the drain\n",
                grown
            );
        }
        self.report("recovery");
        if !self.drained()
            || self.control_r32(control::HALTED)? != 0
            || self.transport_error().is_some()
        {
            dev_err!(
                self.dev(),
                "recovery: failed prefix not drained ({} ms)\n",
                t
            );
            self.recovery.drain_timeouts += 1;
            return Ok(false);
        }
        Ok(true)
    }
}

#[kernel::macros::kunit_tests(asahi_g15_recovery)]
mod tests {
    use super::super::fence::Timeline;
    use super::logic::{compute_hang, Observed, Receipts, Tail, CHANNEL_SLOTS, COMPUTE};
    use kernel::{bindings, dma_fence::RawDmaFence, prelude::*};

    const C0: u32 = 0xc1000000;

    fn stamp(n: u32) -> u32 {
        C0 + (n << 8)
    }

    fn compute_prefix() -> (Receipts, Tail, Observed) {
        let mut f = Receipts {
            computes: 3,
            target: stamp(3),
            head: 15,
            c_start: 10,
            rec: [0, 0, 5],
            ..Default::default()
        };
        f.cstamp[..3].copy_from_slice(&[stamp(1), stamp(2), stamp(3)]);
        let t = Tail {
            target: stamp(6),
            head: 20,
            producer: [0, 0, 7],
            ..Default::default()
        };
        let o = Observed {
            compute_stamp: stamp(0),
            compute_read: 15,
            consumer: [0, 0, 7],
            ..Default::default()
        };
        (f, t, o)
    }

    #[test]
    fn compute_hang_pipelined_flights() {
        let (f, t, mut o) = compute_prefix();
        assert!(compute_hang(&f, &t, &o));
        o.consumer[COMPUTE] = 5;
        assert!(compute_hang(&f, &t, &o));
        o.consumer[COMPUTE] = 4;
        assert!(!compute_hang(&f, &t, &o));
        o.consumer[COMPUTE] = 8;
        assert!(!compute_hang(&f, &t, &o));
    }

    #[test]
    fn compute_hang_channel_wrap() {
        let (mut f, mut t, mut o) = compute_prefix();
        f.rec[COMPUTE] = 0;
        t.producer[COMPUTE] = 2;
        o.consumer[COMPUTE] = 2;
        assert!(compute_hang(&f, &t, &o));
        o.consumer[COMPUTE] = 0;
        assert!(compute_hang(&f, &t, &o));
        o.consumer[COMPUTE] = CHANNEL_SLOTS - 1;
        assert!(!compute_hang(&f, &t, &o));

        f.rec[COMPUTE] = CHANNEL_SLOTS - 1;
        t.producer[COMPUTE] = 1;
        o.consumer[COMPUTE] = CHANNEL_SLOTS - 2;
        assert!(!compute_hang(&f, &t, &o));
        o.consumer[COMPUTE] = 0;
        assert!(compute_hang(&f, &t, &o));
        o.consumer[COMPUTE] = 1;
        assert!(compute_hang(&f, &t, &o));
    }

    #[test]
    fn oom_in_place_completion_signals_timeline() {
        let Ok(timeline) = Timeline::new() else {
            panic!("timeline allocation failed");
        };
        let Ok(first) = timeline.next() else {
            panic!("first fence allocation failed");
        };
        let Ok(second) = timeline.next() else {
            panic!("second fence allocation failed");
        };
        let f1 = first.fence();
        let f2 = second.fence();

        // Simulate the second job completing in place under OOM while the first is still queued.
        second.signal(Err(EIO));
        // SAFETY: `f1` and `f2` own valid dma_fence references.
        assert_eq!(unsafe { bindings::dma_fence_get_status(f1.raw()) }, 0);
        // SAFETY: `f2` owns a valid dma_fence reference.
        assert_eq!(unsafe { bindings::dma_fence_get_status(f2.raw()) }, 0);

        // Once the first deferred job completes, both fences signal in order with their errors.
        first.signal(Err(ETIMEDOUT));
        // SAFETY: `f1` owns a valid dma_fence reference.
        assert_eq!(
            unsafe { bindings::dma_fence_get_status(f1.raw()) },
            ETIMEDOUT.to_errno()
        );
        // SAFETY: `f2` owns a valid dma_fence reference.
        assert_eq!(
            unsafe { bindings::dma_fence_get_status(f2.raw()) },
            EIO.to_errno()
        );
    }
}
