// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! System sleep: the firmware goes idle, its domain goes off, and it restarts warm.
//!
//! The firmware isn't initialized again. It keeps its rings and state in DRAM, so a restart is
//! the RTKit handshake and the end of the power-on transition. Publication stays closed from
//! before the idle until after the restart, and nothing is in flight across it: work that doesn't
//! finish in time refuses the sleep.
//!
//! Order, on both instances, is what macOS does on the chip whose [`super::Config`] sets
//! `sleep_restart`. Other chips refuse.
//!
//! Only a real wake restarts the firmware. A sleep refused after the firmware stopped leaves it
//! stopped and publication closed until the next real sleep, with the domain on so that everything
//! behind it stays reachable. That sleep then only has the domain left to lower.
//!
//! `.prepare` only drains and checks for quiet, and the sleep's commit makes the whole stop in C,
//! with interrupts off and every refusal behind it. A sleep refused before then finds the firmware
//! never stopped. Where the commit can't take the stop, `.prepare` refuses the sleep: a stop of its
//! own would leave the firmware stopped after any later refusal, until the next real sleep.

use super::{Firmware, Role, Shared};
use crate::mmu;
use core::sync::atomic::Ordering;
use kernel::{
    bindings, device,
    prelude::*,
    pr_warn_once,
    sync::Arc,
    time::{delay::fsleep, Delta},
    workqueue::{DelayedWork, Work},
};

/// Time work in flight gets to finish before the sleep is refused.
const DRAIN_NS: u64 = 3_000_000_000;
const DRAIN_TICK_MS: i64 = 2;
/// Match the existing maximum compute admission wait before declaring a late builder stalled.
const CANCEL_RETRY_NS: u64 = super::preparation::QUEUE_WAIT_NS;
const CANCEL_CHECK_MS: u32 = 20;

unsafe extern "C" {
    fn asahi_g17_pmp_request(dev: *mut core::ffi::c_void, enable: bool) -> core::ffi::c_int;
    fn asahi_g17_power_auto_off(dev: *mut core::ffi::c_void, saved: *mut u32) -> core::ffi::c_int;
    fn asahi_g17_power_lower(dev: *mut core::ffi::c_void) -> core::ffi::c_int;
    fn asahi_g17_power_word(
        dev: *mut core::ffi::c_void,
        val: *mut u32,
        active: *mut bool,
    ) -> core::ffi::c_int;
    fn asahi_g17_asc_reset(dev: *mut core::ffi::c_void) -> core::ffi::c_int;
    fn asahi_g17_power_raise(dev: *mut core::ffi::c_void, saved: u32) -> core::ffi::c_int;
    fn asahi_g17_power_auto_on(dev: *mut core::ffi::c_void, saved: u32) -> core::ffi::c_int;
    fn asahi_g17_commit_prepare(
        dev: *mut core::ffi::c_void,
        primary_rtk: *mut bindings::apple_rtkit,
        primary_mbox: *mut core::ffi::c_void,
        secondary_rtk: *mut bindings::apple_rtkit,
        secondary_mbox: *mut core::ffi::c_void,
        bridge: bool,
    ) -> *mut core::ffi::c_void;
    fn asahi_g17_commit_finish(commit: *mut core::ffi::c_void, saved: *mut u32) -> bool;
    fn asahi_g17_commit_stops_firmware() -> bool;
}

kernel::sync::global_lock! {
    // SAFETY: Module initialization initializes this lock before registering adapters.
    unsafe(uninit) static HANDED_OVER_POWER: Mutex<KVec<(usize, u32)>> = KVec::new();
}

/// # Safety
///
/// Called exactly once per module instance, before any device probes.
pub(super) unsafe fn init() {
    // SAFETY: The module initializer establishes the single-call ordering above.
    unsafe { HANDED_OVER_POWER.init() };
}

/// Before a probe boots the firmware. The device's first probe keeps the domain's word as the
/// boot loader left it; a later one finds the domain as the last unbind left it, off, and
/// brings it back with that word, as a wake does.
pub(super) fn power_for_probe(dev: &device::Device) -> Result {
    let raw = dev.as_raw().cast();
    let (mut word, mut active) = (0, false);
    // SAFETY: `dev` is the live GPU device and both pointers are writable.
    kernel::error::to_result(unsafe { asahi_g17_power_word(raw, &mut word, &mut active) })?;
    let key = dev.as_raw() as usize;
    let saved = {
        let mut handed_over = HANDED_OVER_POWER.lock();
        match handed_over.iter().find(|(k, _)| *k == key) {
            Some((_, saved)) => *saved,
            None => {
                handed_over.push((key, word), GFP_KERNEL)?;
                return Ok(());
            }
        }
    };
    if active {
        return Ok(());
    }
    dev_dbg!(dev, "GPU domain off before the boot: {:#x}\n", word);
    // SAFETY: `dev` is the live GPU device.
    kernel::error::to_result(unsafe { asahi_g17_power_raise(raw, saved) })?;
    // SAFETY: As above.
    kernel::error::to_result(unsafe { asahi_g17_power_auto_on(raw, saved) })?;
    // SAFETY: As above.
    let request = kernel::error::to_result(unsafe { asahi_g17_pmp_request(raw, true) });
    if let Err(error) = request {
        dev_warn!(dev, "PMP request for the GPU, true: {:?}\n", error);
    }
    Ok(())
}

impl Shared {
    /// After an unbind stopped the firmware and dropped its session: the domain goes off, so
    /// the next boot of the firmware starts from reset.
    pub(super) fn power_off_after_stop(&self) {
        // SAFETY: `dev` is the live GPU device.
        let reset = unsafe { asahi_g17_asc_reset(self.dev.as_raw().cast()) };
        if reset != 0 && reset != -(bindings::EOPNOTSUPP as i32) {
            dev_warn!(self.dev.as_ref(), "GPU coprocessor reset: {}\n", reset);
        }
        if reset == 0 {
            crate::boot_memory::put_back(self.dev.as_ref());
        }
        self.pmp_request(false);
        let _ = self.power_auto_off();
        let _ = self.power_lower();
    }
}

/// What `.complete` does after a sleep whose stop was left to the commit.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum AfterCommit {
    /// Refused before the commit: the firmware never stopped, so only publication reopens.
    Running,
    /// Stopped at the commit, or its power lost anyway: the firmware has to restart.
    Stopped,
}

fn after_commit(stopped: bool, real: bool) -> AfterCommit {
    if stopped || real {
        AfterCommit::Stopped
    } else {
        AfterCommit::Running
    }
}

/// What restarting the firmware and lowering or raising its domain touches, in the order [`up`]
/// uses it. The stop itself is the sleep's commit's.
pub(super) trait Hardware {
    fn has_secondary(&self) -> bool;
    /// The PMP's request for the GPU. It may use a device it's told is in use, so the request is
    /// only ever set with the domain on.
    fn request(&mut self, enable: bool);
    /// Core gating as it is while the firmware runs, or held for a domain about to go off.
    fn gating(&mut self, enable: bool) -> Result;
    /// The GPU-to-fabric bridge.
    fn bridge(&mut self, enable: bool) -> Result;
    /// Automatic power management off, keeping the word for the way back.
    fn auto_off(&mut self) -> Result;
    /// The domain off, waiting until it has settled.
    fn lower(&mut self) -> Result;
    /// The domain on, waiting until it is.
    fn raise(&mut self) -> Result;
    /// Automatic power management as it was.
    fn auto_on(&mut self) -> Result;
    /// Run bit on, RTKit handshake to AP on.
    fn restart(&mut self, role: Role) -> Result;
    /// Ends the power-on transition, on every instance.
    fn power_on_done(&mut self) -> Result;
}

/// Lowers the domain, with the firmware stopped.
fn lower_domain<H: Hardware>(hw: &mut H) {
    let _ = hw.auto_off();
    let _ = hw.bridge(false);
    let _ = hw.lower();
}

/// Brings the domain back for firmware that stays stopped after a refused sleep.
fn hold<H: Hardware>(hw: &mut H) -> Result {
    hw.raise()?;
    hw.auto_on()
}

/// Restarts the firmware. Any error loses the device: there is no other way back.
pub(super) fn up<H: Hardware>(hw: &mut H) -> Result {
    hw.raise()?;
    hw.bridge(true)?;
    hw.auto_on()?;
    hw.request(true);
    hw.gating(true)?;
    if hw.has_secondary() {
        hw.restart(Role::Secondary)?;
    }
    hw.restart(Role::Primary)?;
    hw.power_on_done()
}

impl Hardware for Firmware {
    fn has_secondary(&self) -> bool {
        self.secondary.is_some()
    }

    fn request(&mut self, enable: bool) {
        self.primary.state.shared.pmp_request(enable);
    }

    fn gating(&mut self, enable: bool) -> Result {
        // A target without the bridge (the M5): its core gating, written once at probe, is
        // lost when a real sleep powers the domain off. Written again before the run bit.
        if enable && !self.bridge.enabled {
            self.port.clear_m5_gating_cached();
            return self.bridge.regs.enable_g17_gating();
        }
        if !enable && !self.bridge.enabled {
            let _ = self.port.release_m5_gating();
        }
        self.bridge.set_gating(enable)
    }

    fn bridge(&mut self, enable: bool) -> Result {
        if let Some([first, second, gating]) = self.bridge.words() {
            dev_dbg!(
                self.primary.state.shared.dev.as_ref(),
                "GPU before bridge {}: {:#x} {:#x} gating {:#x}\n",
                if enable { "on" } else { "off" },
                first,
                second,
                gating
            );
        }
        self.bridge.set(enable)
    }

    fn auto_off(&mut self) -> Result {
        self.primary.state.shared.power_auto_off()
    }

    fn lower(&mut self) -> Result {
        self.primary.state.shared.power_lower()
    }

    fn raise(&mut self) -> Result {
        let result = self.primary.state.shared.power_raise();
        if result.is_err() {
            // The registers aren't reachable, so teardown can't clear the bridge.
            self.bridge.forget();
        }
        result
    }

    fn auto_on(&mut self) -> Result {
        self.primary.state.shared.power_auto_on()
    }

    fn restart(&mut self, role: Role) -> Result {
        let shared = self.primary.state.shared.clone();
        let coprocessor = self.coprocessor(role)?;
        let result = coprocessor.restart();
        if let (Err(_), Ok((control, status))) = (&result, coprocessor.cpu.state()) {
            dev_err!(
                shared.dev.as_ref(),
                "GPU firmware {:?}: control {:#x} status {:#x}\n",
                role,
                control,
                status
            );
        }
        result
    }

    fn power_on_done(&mut self) -> Result {
        if !self.variant.power_on_done {
            return Ok(());
        }
        self.primary.notify(super::MSG_POWER_ON_DONE)?;
        if let Some(secondary) = self.secondary.as_ref() {
            secondary.notify(super::MSG_POWER_ON_DONE)?;
        }
        Ok(())
    }
}

impl Firmware {
    /// Hands the sleep's commit what its stop needs. Nothing stops here.
    fn leave_for_commit(&mut self) -> Result<*mut core::ffi::c_void> {
        let shared = self.primary.state.shared.clone();
        let primary_rtk = self.primary.rtkit.with(|rtkit| rtkit.as_raw());
        let primary_mbox = self.primary.cpu.as_raw().cast();
        let (secondary_rtk, secondary_mbox) = match self.secondary.as_ref() {
            Some(secondary) => (
                secondary.rtkit.with(|rtkit| rtkit.as_raw()),
                secondary.cpu.as_raw().cast(),
            ),
            None => (core::ptr::null_mut(), core::ptr::null_mut()),
        };
        // SAFETY: `dev` is the live GPU device. The RTKit and mailbox pointers stay valid while
        // the firmware exists, and `.complete` frees the result before anything drops them.
        let commit = unsafe {
            asahi_g17_commit_prepare(
                shared.dev.as_raw().cast(),
                primary_rtk,
                primary_mbox,
                secondary_rtk,
                secondary_mbox,
                self.bridge.enabled,
            )
        };
        kernel::error::from_err_ptr(commit)
    }

    /// The books for both instances, which the commit stopped.
    fn stopped_at_commit(&mut self) {
        if let Some(secondary) = self.secondary.as_mut() {
            secondary.stopped_at_commit();
        }
        self.primary.stopped_at_commit();
    }

    fn coprocessor(&mut self, role: Role) -> Result<&mut super::Coprocessor> {
        match role {
            Role::Primary => Ok(&mut self.primary),
            Role::Secondary => self.secondary.as_mut().ok_or(ENODEV),
        }
    }
}

impl Shared {
    pub(super) fn sleeping(&self) -> bool {
        self.sleeping.load(Ordering::Acquire)
    }

    /// A PMP that doesn't answer in time only gets a warning: nothing better is left to do here.
    fn pmp_request(&self, enable: bool) {
        // SAFETY: `dev` is the live GPU device.
        let result = kernel::error::to_result(unsafe {
            asahi_g17_pmp_request(self.dev.as_raw().cast(), enable)
        });
        if let Err(error) = result {
            dev_warn!(self.dev.as_ref(), "PMP request for the GPU, {}: {:?}\n", enable, error);
        }
    }

    fn power_auto_off(&self) -> Result {
        let mut saved = 0;
        // SAFETY: `dev` is the live GPU device and `saved` is writable.
        let result = kernel::error::to_result(unsafe {
            asahi_g17_power_auto_off(self.dev.as_raw().cast(), &mut saved)
        });
        self.sleep_ps.store(saved, Ordering::Relaxed);
        result
    }

    fn power_lower(&self) -> Result {
        // SAFETY: `dev` is the live GPU device.
        let result =
            kernel::error::to_result(unsafe { asahi_g17_power_lower(self.dev.as_raw().cast()) });
        if let Err(error) = result {
            dev_warn!(self.dev.as_ref(), "GPU domain slow to go off: {:?}\n", error);
        }
        result
    }

    fn power_raise(&self) -> Result {
        let saved = self.sleep_ps.load(Ordering::Relaxed);
        // SAFETY: `dev` is the live GPU device.
        kernel::error::to_result(unsafe { asahi_g17_power_raise(self.dev.as_raw().cast(), saved) })
    }

    fn power_auto_on(&self) -> Result {
        let saved = self.sleep_ps.load(Ordering::Relaxed);
        // SAFETY: `dev` is the live GPU device.
        kernel::error::to_result(unsafe {
            asahi_g17_power_auto_on(self.dev.as_raw().cast(), saved)
        })
    }

    fn cancel_timer<const ID: u64>(self: &Arc<Self>, timer: &DelayedWork<Self, ID>) {
        // SAFETY: As in `disable_timer`: a pending callback owned one Arc that it can no longer
        // reclaim. Future enqueues stay possible and run into the sleeping check.
        let cancelled = unsafe {
            let work = Work::raw_get(DelayedWork::raw_as_work(timer));
            let delayed = kernel::container_of!(work, bindings::delayed_work, work);
            bindings::cancel_delayed_work_sync(delayed)
        };
        if cancelled {
            // SAFETY: See above.
            drop(unsafe { Arc::from_raw(Arc::as_ptr(self)) });
        }
    }

    /// With the sleeping flag set, joins whatever may be reading firmware state. The growth work
    /// isn't joined: it may be waiting on the closed gate, and can't publish while it is closed.
    fn join_event_workers(self: &Arc<Self>) {
        self.cancel_rescan();
        self.cancel_timer(&self.poll);
        self.cancel_timer(&self.idle);
        self.cancel_timer(&self.housekeeping_timer);
        // SAFETY: An initialized, pinned work field of this Shared.
        unsafe { bindings::flush_work(Work::raw_get(&self.work)) };
    }

    /// Waits for what's been published to retire. The event worker keeps running meanwhile, and
    /// its own idle check takes the power and effort holds down.
    fn wait_quiet(self: &Arc<Self>, deadline: u64) -> Result {
        loop {
            if self.crashed.load(Ordering::Acquire) {
                return Err(ENODEV);
            }
            let now = super::now_ns();
            {
                let mut state = self.state.lock();
                let firmware = (*state).as_deref_mut().ok_or(ENODEV)?;
                // Nothing else retries this with no render publication coming.
                if firmware.registration_power_release_pending {
                    let _ = firmware.release_registration_power();
                }
                if firmware.sleep_quiet(now)? {
                    let _ = firmware.port.release_m5_gating();
                    return Ok(());
                }
            }
            if now >= deadline {
                return Err(EBUSY);
            }
            self.queue_events();
            fsleep(Delta::from_millis(DRAIN_TICK_MS));
        }
    }

    fn sleep_cancel_reopenable(&self) -> bool {
        self.sleeping()
            && self.sleep_gate.load(Ordering::Acquire)
            && !self.crashed.load(Ordering::Acquire)
            && self.sleep_commit.load(Ordering::Acquire).is_null()
            && self.preparations.closed_and_recoverable()
    }

    /// Only used when the commit never stopped firmware. The gate must join the entire
    /// invalidated preparation epoch before new builders can publish into the same session.
    fn reopen_cancelled_sleep(self: &Arc<Self>) -> bool {
        if !self.sleep_cancel_reopenable() || !self.preparations.reopen() {
            return false;
        }
        self.sleep_cancel_deadline.store(0, Ordering::Release);
        // Clear ownership first: another PM prepare cannot pass sleeping() until the gate
        // flag is settled, and the retry worker makes no further state changes after that.
        self.sleep_gate.store(false, Ordering::Release);
        self.sleeping.store(false, Ordering::Release);
        self.queue_events();
        true
    }

    /// This poll only retries software admission. It never runs the normal poll or touches
    /// registers while asleep, even if the uncommitted session cannot be reopened.
    pub(super) fn sleep_cancel_poll(self: &Arc<Self>) {
        let deadline = self.sleep_cancel_deadline.load(Ordering::Acquire);
        if deadline == 0 {
            return;
        }
        if super::now_ns() >= deadline || !self.sleep_cancel_reopenable() {
            self.sleep_cancel_deadline.store(0, Ordering::Release);
            dev_warn!(self.dev.as_ref(), "GPU sleep cancellation could not reopen its session\n");
            return;
        }
        if !self.reopen_cancelled_sleep() {
            self.queue_poll_after(CANCEL_CHECK_MS);
        }
    }

    /// Undoes everything short of a stopped firmware. T6050 keeps an uncertain session owned:
    /// marking it lost here would let the runtime worker stop firmware before the commit.
    fn sleep_cancel(self: &Arc<Self>, commit_only: bool) {
        if commit_only {
            self.sleeping.store(true, Ordering::Release);
            self.join_event_workers();
            let drained = self
                .preparations
                .wait_drained_until(super::now_ns().saturating_add(DRAIN_NS));
            if drained.is_ok() && self.reopen_cancelled_sleep() {
                return;
            }
            if drained.is_err() && self.sleep_cancel_reopenable() {
                self.sleep_cancel_deadline.store(
                    super::now_ns().saturating_add(CANCEL_RETRY_NS),
                    Ordering::Release,
                );
                self.queue_poll_after(CANCEL_CHECK_MS);
            }
            dev_warn!(self.dev.as_ref(), "GPU sleep cancellation retains its session\n");
            return;
        }
        self.sleeping.store(false, Ordering::Release);
        self.sleep_gate.store(false, Ordering::Release);
        let drained = self
            .preparations
            .wait_drained_until(super::now_ns().saturating_add(DRAIN_NS));
        if (drained.is_err() || !self.preparations.reopen())
            && !self.crashed.load(Ordering::Acquire)
        {
            self.lose_device_quietly();
        }
        self.queue_events();
    }

    /// Keeps the firmware stopped after a sleep that never reached the hardware. False if there's
    /// no firmware to keep, or no domain to keep it in.
    fn sleep_hold(self: &Arc<Self>) -> bool {
        if self.crashed.load(Ordering::Acquire) {
            return false;
        }
        let mut state = self.state.lock();
        let Some(firmware) = (*state).as_deref_mut() else {
            return false;
        };
        if hold(firmware).is_err() {
            return false;
        }
        dev_warn!(
            self.dev.as_ref(),
            "sleep refused: GPU firmware stays stopped until a real sleep\n"
        );
        true
    }

    /// Leaves the stop to the commit, or refuses the sleep if the commit can't take it: a stop
    /// here would leave the firmware stopped after any later refusal, until the next real sleep.
    fn sleep_leave_for_commit(&self, firmware: &mut Firmware) -> Result {
        match firmware.leave_for_commit() {
            Ok(commit) => {
                self.sleep_commit.store(commit, Ordering::Release);
                dev_dbg!(self.dev.as_ref(), "GPU firmware left running for the sleep's commit\n");
                Ok(())
            }
            Err(error) => {
                dev_err!(
                    self.dev.as_ref(),
                    "no GPU stop at the commit ({:?}): refusing the sleep\n",
                    error
                );
                Err(EBUSY)
            }
        }
    }

    /// Whether the commit stopped the firmware, if the stop was left to it.
    fn sleep_commit_finish(&self) -> Option<bool> {
        let commit = self.sleep_commit.swap(core::ptr::null_mut(), Ordering::AcqRel);
        if commit.is_null() {
            return None;
        }
        let mut saved = self.sleep_ps.load(Ordering::Relaxed);
        // SAFETY: `commit` came from `asahi_g17_commit_prepare` and is finished only once.
        let stopped = unsafe { asahi_g17_commit_finish(commit, &mut saved) };
        self.sleep_ps.store(saved, Ordering::Relaxed);
        Some(stopped)
    }

    /// After the commit stopped the firmware: the books it left for each stopped instance.
    fn sleep_settle_commit(&self) {
        let mut state = self.state.lock();
        if let Some(firmware) = (*state).as_deref_mut() {
            firmware.stopped_at_commit();
        }
    }

    /// Closes publication, waits for quiet, and leaves the stop to the sleep's commit. A refusal
    /// changes nothing.
    fn sleep_down(self: &Arc<Self>, commit_only: bool) -> Result {
        if self.sleeping() {
            if commit_only {
                return Err(EBUSY);
            }
            let mut state = self.state.lock();
            if let Some(firmware) = (*state).as_deref_mut() {
                lower_domain(firmware);
            }
            return Ok(());
        }
        let deadline = super::now_ns().saturating_add(DRAIN_NS);
        self.sleep_gate.store(true, Ordering::Release);
        self.preparations.close();
        let result = self.preparations.wait_drained_until(deadline).map_err(|_| EBUSY)
            .and_then(|_| {
                if let Some(firmware) = (*self.state.lock()).as_deref_mut() {
                    let _ = firmware.port.release_m5_gating();
                }
                self.wait_quiet(deadline)
            })
            .and_then(|_| {
                self.sleeping.store(true, Ordering::Release);
                self.join_event_workers();
                let mut state = self.state.lock();
                let firmware = (*state).as_deref_mut().ok_or(ENODEV)?;
                if !firmware.sleep_quiet(super::now_ns())? {
                    return Err(EBUSY);
                }
                firmware.port.release_m5_gating()?;
                self.sleep_leave_for_commit(firmware)
            });
        match result {
            Ok(()) => Ok(()),
            Err(error) if !commit_only &&
                (error == ENODEV || self.crashed.load(Ordering::Acquire)) => {
                // Nothing to save: let the worker finish detaching what's left, and then the
                // domain only has to be off for the sleep.
                self.sleeping.store(false, Ordering::Release);
                self.queue_events();
                // SAFETY: An initialized, pinned work field of this Shared.
                unsafe { bindings::flush_work(Work::raw_get(&self.work)) };
                self.sleeping.store(true, Ordering::Release);
                self.join_event_workers();
                self.pmp_request(false);
                let _ = self.power_auto_off();
                let _ = self.power_lower();
                Ok(())
            }
            Err(error) => {
                self.sleep_cancel(commit_only);
                Err(error)
            }
        }
    }

    /// Restarts the firmware and reopens publication. A failure loses the device.
    fn sleep_up(self: &Arc<Self>) -> Result {
        let started = super::now_ns();
        let result = {
            let mut state = self.state.lock();
            match (*state).as_deref_mut() {
                Some(firmware) if !self.crashed.load(Ordering::Acquire) => {
                    let result = up(firmware);
                    if result.is_ok() {
                        // The cores lost power, so the next command on each pair installs it again.
                        firmware.queues.forget_render_registrations();
                        // So did every M5 compute queue's host-port configuration: it goes out
                        // again here, before publication reopens and so before any doorbell.
                        let (_, failed) = firmware
                            .queues
                            .restore_compute_port_configurations(&firmware.bridge.regs);
                        if failed != 0 {
                            dev_warn!(
                                self.dev.as_ref(),
                                "{} GPU compute queues not configured again after the wake\n",
                                failed
                            );
                        }
                        firmware.rings.invalidate_statistics();
                        firmware.port.statistics_epoch_bump();
                        firmware.port.clear_effort_and_busy();
                    }
                    result
                }
                _ => self
                    .power_raise()
                    .and_then(|_| self.power_auto_on())
                    .inspect(|_| self.pmp_request(true)),
            }
        };
        self.sleeping.store(false, Ordering::Release);
        self.sleep_gate.store(false, Ordering::Release);
        match result {
            Ok(()) => {
                if !self.crashed.load(Ordering::Acquire) {
                    dev_dbg!(
                        self.dev.as_ref(),
                        "GPU firmware back in {} us\n",
                        super::now_ns().saturating_sub(started) / 1000
                    );
                }
                self.preparations.reopen();
                self.queue_events();
                Ok(())
            }
            Err(error) => {
                dev_err!(self.dev.as_ref(), "GPU firmware did not come back: {:?}\n", error);
                self.lose_device_quietly();
                Err(error)
            }
        }
    }
}

impl super::Gpu {
    /// Called before any device suspends. Only a sleep that powers the SoC down gets here.
    pub(crate) fn sleep_prepare(&self) -> Result {
        // SAFETY: Reads the sleep driver's state: true where the commit stops the firmware.
        let commit_stop = unsafe { asahi_g17_commit_stops_firmware() };
        if !self.cfg.sleep_restart && !commit_stop {
            dev_warn!(
                self.shared.dev.as_ref(),
                "no firmware restart on this chip, refusing sleep\n"
            );
            return Err(EBUSY);
        }
        let result = self.shared.sleep_down(self.cfg.chip_id == 0x6050);
        if let Err(error) = result {
            dev_warn!(self.shared.dev.as_ref(), "GPU refused sleep: {:?}\n", error);
        }
        result
    }

    /// Called after every device resumed, whether or not the sleep reached the hardware.
    pub(crate) fn sleep_complete(&self) {
        if !self.shared.sleeping() {
            return;
        }
        // A restored image boots the firmware once every device resumed: the power and
        // performance controllers it asks for are only back then.
        if self.shared.hib_carried() {
            self.shared.hib_restore(self.cfg);
            return;
        }
        // SAFETY: Reads a global flag word.
        let real = unsafe { bindings::pm_resume_via_firmware() };
        if let Some(stopped) = self.shared.sleep_commit_finish() {
            if after_commit(stopped, real) == AfterCommit::Running {
                dev_info!(
                    self.shared.dev.as_ref(),
                    "sleep refused before the commit: GPU firmware never stopped\n"
                );
                self.shared.sleep_cancel(self.cfg.chip_id == 0x6050);
                return;
            }
            self.shared.sleep_settle_commit();
        }
        if self.cfg.chip_id == 0x6050 && !real {
            // With no physical wake, even an uncertain or stopped session stays owned.
            // Neither a refusal nor a missing commit receipt authorizes power or restart.
            return;
        }
        if !real && self.shared.sleep_hold() {
            return;
        }
        let _ = self.shared.sleep_up();
    }
}

impl Firmware {
    /// On the restored kernel, before the cold boot: the boot that loaded the image left the
    /// firmware halted, while the image holds the books of the firmware that ran when it was
    /// taken. Each mailbox goes off and each CPU is marked stopped, without a register write
    /// to the CPU.
    fn hib_forget_running(&mut self) {
        for role in [Role::Secondary, Role::Primary] {
            let Ok(coprocessor) = self.coprocessor(role) else {
                continue;
            };
            // SAFETY: Nothing runs on this instance; a cold boot follows.
            coprocessor
                .rtkit
                .with(|rtkit| unsafe { bindings::apple_rtkit_mailbox_off(rtkit.as_raw()) });
            coprocessor.stopped_at_commit();
        }
    }

    /// Boots the firmware cold on this session's objects, on a restored image. The boot that
    /// restored it handed the firmware's memory over afresh, so it gets everything a probe gives
    /// it: the host's translation memory as the image left it, new initialization data and a new
    /// port. Pre-image queues are not carried over. Where the SoC keeps the clients
    /// (`hib_keep_clients`), their VMs are, and each queue is built again on its VM before its
    /// next submission; elsewhere post-restore clients allocate both fresh.
    fn hib_cold_boot(&mut self, cfg: &'static super::Config, tables: &mmu::ReservedCopy) -> Result {
        let shared = self.primary.state.shared.clone();
        let dev = shared.dev.clone();
        let at = |step: &'static str| {
            let dev = dev.clone();
            move |e: &Error| dev_err!(dev.as_ref(), "GPU cold boot failed at {}: {:?}\n", step, e)
        };
        let drm = (*shared.drm.lock()).clone().ok_or(ENODEV)?;
        let t0 = super::now_ns();

        // Everything that can fail without the hardware first.
        let rings = super::channel::Rings::new(
            shared.variant.graph,
            shared.variant.telemetry_protocol,
            shared.max_pstate,
        ).inspect_err(at("rings"))?;
        let port = super::port::Port::new(
            self.port.take_demand(),
            shared.feed.clone(),
        ).inspect_err(at("port"))?;
        self.uat.restore_reserved(tables).inspect_err(at("tables"))?;
        let tables_ns = super::now_ns().saturating_sub(t0);


        // Work-ring cursors and outer-credit accounting in objects the rebuild
        // will keep must match a fresh probe before the firmware starts, or it
        // samples pre-image producers/consumers against a boot that starts at 0.
        self.init.reset_publication_to_probe().inspect_err(at("reset publication"))?;
        self.recovery = super::recovery::State::new();
        self.hold = super::power::Hold::new();
        self.registration_power_release_pending = false;
        // Nothing the firmware held before the image is in flight any more.
        self.finish_stopped_queues();
        // Pre-restore queues must not talk to the fresh firmware: their kick-ring
        // VAs would be written into table[qid]+8 by QueueConfig (command 0xf).
        // Vacate slots and free QIDs so post-restore clients allocate them fresh.
        self.queues.retire_for_cold_boot();
        // Dropping the retired pairs only returns their rings to the stock, where
        // written rings stay mapped in the kernel-lower window. Release that
        // storage locally (no firmware teardown command) so a new Queue::render
        // does not hit EBUSY on the occupied aliases.
        self.render_rings.release_for_cold_boot();
        let retire_ns = super::now_ns().saturating_sub(t0);

        if cfg.hib_keep_clients {
            // The clients' VMs are host memory the image held: they carry over. Their
            // contexts and queues do not; each queue is built again on its VM before
            // its next submission.
            self.uat.outlive_client_contexts();
        } else {
            // As a firmware restart does, pre-image clients are not carried over:
            // each sees a lost device and starts again, on new VMs.
            self.uat.outlive_client_vms();
        }
        // Physical render-ID claims from the pre-image session are not a
        // firmware release the new boot can honour. Wipe the namespace so a
        // new client can pin.
        self.render_ids.reset_to_probe();
        shared.renders.notify();

        shared.forget_port();
        // The earlier port and rings go once the firmware runs again: before its boot, the
        // translation tables they are mapped through aren't all in place.
        let _earlier = (
            core::mem::replace(&mut self.port, port),
            core::mem::replace(&mut self.rings, rings),
        );
        self.init.prepare_rebuild();

        // The firmware samples the kernel lower-root and the context table when
        // it starts. Clear the outlived clients' TTB slots, clean the table and
        // the handoff, and flush the GPU TLB before that boot, so it does not
        // snapshot a stale or empty slot.
        self.uat.reset_outlived_contexts();
        let contexts_ns = super::now_ns().saturating_sub(t0);

        self.direct_idle = super::power::DirectIdle::new();
        // The firmware starts at its own effort, as at probe.
        self.effort = super::power::Effort::new();
        shared.set_full_effort_published(false);
        for role in [Role::Secondary, Role::Primary] {
            if let Ok(coprocessor) = self.coprocessor(role) {
                coprocessor.rtkit.with(|rtkit| rtkit.reinit()).inspect_err(at("rtkit reinit"))?;
            }
        }

        // Do not wipe inventoried kernel-window objects here: a blanket
        // zero would clear pool backing, metrics, PB headers and other
        // objects that are still reused. Only the targeted firmware-visible
        // resets belong here: retire, publication cursors, and stamps.
        let rtkit_ns = super::now_ns().saturating_sub(t0);
        self.raise().inspect_err(at("raise"))?;
        self.bridge(true).inspect_err(at("bridge"))?;
        self.auto_on().inspect_err(at("auto on"))?;
        self.request(true);
        self.gating(true).inspect_err(at("gating"))?;
        self.primary.boot().inspect_err(at("boot"))?;

        if let Some(secondary) = self.secondary.as_mut() {
            secondary.boot()?;
        }
        self.uat.invalidate_reserved_tables();
        let merged = self.uat.merge_reserved(tables).inspect_err(at("merge"))?;
        // After the firmware starts it builds its kernel-window tables in the
        // reserved no-map l2-pagetables region (translation memory the image does
        // not hold). The rebuilt entries already match the freeze copy, so merge
        // reports nothing as restored, and live leaves sit in VA holes whose
        // drm_mm nodes were already freed. Unmap those leaves and TLBI before
        // init.build allocates new objects.
        self.uat.kernel_dynamic_holes(true).inspect_err(at("holes after merge"))?;
        dev_info!(
            shared.dev.as_ref(),
            "GPU tables after the cold boot: {:?}, application contexts were cleared before the firmware started\n",
            merged
        );
        let root_entries = match cfg.adopt_root_entries {
            true => Some(self.uat.adopt_firmware_root_entries().inspect_err(at("adopt"))?),
            false => None,
        };
        self.init.build(
            &drm,
            cfg,
            &self.uat,
            &self._render_global,
            &self._pm_metrics,
            shared.clusters,
            shared.active_cores,
            shared.variant,
        ).inspect_err(at("build"))?;
        if let Some(root_entries) = root_entries {
            self.uat.confirm_firmware_root_entries(root_entries).inspect_err(at("confirm"))?;
        }
        self.init.reseed_stamps().inspect_err(at("stamps"))?;

        let mailbox: *const super::Mailbox = &*self.primary.rtkit;
        self.port.attach(
            self.init.port_views(mailbox)?,
            self.bridge.regs.clone(),
            shared.variant.registration,
        ).inspect_err(at("attach"))?;

        self.uat.mirror_secondary_root().inspect_err(at("mirror"))?;
        if cfg.fabric_bridge {
            self.bridge.regs.enable_g17_gating()?;
        }
        let ack = shared.variant.init_ack;
        self.primary.init(self.init.root_va(Role::Primary)?, ack).inspect_err(at("init"))?;
        let boot_ns = super::now_ns().saturating_sub(t0);

        if ack == super::fw::variant::InitAck::Status {
            super::Gpu::wait_for_init_accepted(
                &drm,
                &self.init,
                &self.primary,
            ).inspect_err(at("accepted"))?;
        }
        let accepted_ns = super::now_ns().saturating_sub(t0);
        if let Some(secondary) = self.secondary.as_mut() {
            secondary.init(self.init.root_va(Role::Secondary)?, ack)?;
        }
        self.power_on_done().inspect_err(at("power on done"))?;

        if shared.variant.opening_record {
            super::Gpu::wait_for_opening(
                &drm,
                &self.init,
                &self.primary,
                self.secondary.as_ref(),
            ).inspect_err(at("opening"))?;
        }
        let opening_ns = super::now_ns().saturating_sub(t0);
        self.uat.activate_render_context(&self._render_global).inspect_err(at("render context"))?;

        shared
            .port
            .store(Arc::as_ptr(&self.port).cast_mut(), Ordering::Release);

        // Validation only: after init.build, holes should already be clean.
        let (cleared, first) = self
            .uat
            .kernel_dynamic_holes(true)
            .inspect_err(at("holes after init"))?;
        if cleared != 0 {
            pr_warn_once!(
                "asahi: untracked kernel-dynamic leaves remained after init data was rebuilt ({} at {:?})\n",
                cleared,
                first
            );
        }
        dev_info!(
            shared.dev.as_ref(),
            "GPU cold-boot steps: tables {} us, retire {} us, contexts {} us, rtkit {} us, firmware up {} us, init accepted {} us, opening {} us\n",
            tables_ns / 1000,
            retire_ns.saturating_sub(tables_ns) / 1000,
            contexts_ns.saturating_sub(retire_ns) / 1000,
            rtkit_ns.saturating_sub(contexts_ns) / 1000,
            boot_ns.saturating_sub(rtkit_ns) / 1000,
            accepted_ns.saturating_sub(boot_ns) / 1000,
            opening_ns.saturating_sub(accepted_ns) / 1000
        );
        Ok(())
    }
}

impl Shared {
    /// Whether the image carries what the firmware needs to boot again (from `.freeze` on).
    fn hib_carried(&self) -> bool {
        (*self.state.lock())
            .as_deref()
            .is_some_and(|firmware| firmware.hib.is_some())
    }

    /// Closes publication and waits for quiet; `tables` is filled at the last step before the
    /// image. The firmware stays running, idle: once a kernel started it, it doesn't start again
    /// before a reboot, and every hibernation goes on in this kernel after the image is taken.
    /// A refusal changes nothing; a device already lost has nothing to carry and doesn't refuse.
    fn hib_freeze(self: &Arc<Self>, tables: mmu::ReservedCopy) -> Result {
        if self.sleeping() {
            return Err(EBUSY);
        }
        let deadline = super::now_ns().saturating_add(DRAIN_NS);
        self.sleep_gate.store(true, Ordering::Release);
        self.preparations.close();
        let result = self
            .preparations
            .wait_drained_until(deadline)
            .map_err(|_| EBUSY)
            .and_then(|_| self.wait_quiet(deadline))
            .and_then(|_| {
                self.sleeping.store(true, Ordering::Release);
                self.join_event_workers();
                let mut state = self.state.lock();
                let firmware = (*state).as_deref_mut().ok_or(ENODEV)?;
                if !firmware.sleep_quiet(super::now_ns())? {
                    return Err(EBUSY);
                }
                firmware.hib = Some(tables);
                Ok(())
            });
        match result {
            Ok(()) => Ok(()),
            Err(error) => {
                let lost = error == ENODEV || self.crashed.load(Ordering::Acquire);
                self.sleep_cancel(false);
                if lost {
                    return Ok(());
                }
                Err(error)
            }
        }
    }

    /// The last step before the image: nothing maps, binds or runs on the GPU any more.
    fn hib_freeze_late(&self) {
        let mut state = self.state.lock();
        if let Some(firmware) = (*state).as_deref_mut() {
            if let Some(mut tables) = firmware.hib.take() {
                firmware.uat.save_reserved(&mut tables);
                firmware.hib = Some(tables);
            }
        }
    }

    /// The image is taken, written or not: the firmware never stopped, so publication reopens.
    fn hib_thaw(self: &Arc<Self>) {
        let carried = match (*self.state.lock()).as_deref_mut() {
            Some(firmware) => firmware.hib.take().is_some(),
            None => false,
        };
        if carried && self.sleeping() {
            self.sleep_cancel(false);
        }
    }

    /// On the restored kernel: boots the firmware cold and reopens publication. Any failure
    /// loses the device.
    fn hib_restore(self: &Arc<Self>, cfg: &'static super::Config) {
        if !self.sleeping() {
            return;
        }
        let started = super::now_ns();
        let result = match (*self.state.lock()).as_deref_mut() {
            Some(firmware) if !self.crashed.load(Ordering::Acquire) => match firmware.hib.take() {
                Some(tables) => {
                    firmware.hib_forget_running();
                    firmware.hib_cold_boot(cfg, &tables).inspect_err(|_| {
                        // Leave nothing running for a device that is lost. The domain stays as
                        // it is: the PMP runs, and reads the GPU's registers.
                        if let Some(secondary) = firmware.secondary.as_mut() {
                            secondary.stop();
                        }
                        firmware.primary.stop();
                    })
                }
                None => Err(ENODATA),
            },
            _ => Err(ENODEV),
        };
        self.sleeping.store(false, Ordering::Release);
        self.sleep_gate.store(false, Ordering::Release);
        match result {
            Ok(()) => {
                dev_info!(
                    self.dev.as_ref(),
                    "GPU firmware booted again after the hibernation in {} us\n",
                    super::now_ns().saturating_sub(started) / 1000
                );
                if !self.preparations.reopen() {
                    dev_err!(
                        self.dev.as_ref(),
                        "GPU publication did not reopen after the firmware reboot\n"
                    );
                }
                self.rearm_after_cold_boot();
            }
            Err(error) => {
                dev_err!(
                    self.dev.as_ref(),
                    "GPU firmware did not boot again after the hibernation: {:?}\n",
                    error
                );
                self.lose_device_quietly();
            }
        }
    }
}

impl super::Gpu {
    /// Whether the firmware boots again after a hibernation restore: on a chip whose firmware
    /// restarts after a sleep, where the stop isn't left to the sleep's last steps.
    fn hib_boots_again(&self) -> bool {
        // SAFETY: Reads the sleep driver's state: true where the commit stops the firmware.
        self.cfg.sleep_restart
            && !self.cfg.profile.is_m5()
            && !unsafe { asahi_g17_commit_stops_firmware() }
    }
}

impl crate::gpu::HibRestoreContain for super::Gpu {
    /// Mark the device lost before the runtime touches the firmware the resuming kernel's image
    /// describes, unless the image carries what boots it again. The boot loader reset the ASC,
    /// so that firmware is gone; a failed GPU restore then leaves the GPU unusable until reboot
    /// while the system stays alive -- never a mailbox poke, a warm restart or a page-table
    /// teardown against stale firmware state. Only a hibernation restore reaches here (a
    /// suspend resume and a hibernating kernel's own thaw do not).
    fn hib_restore_contain(&self) {
        if !self.shared.hib_carried() {
            self.shared.lose_device_quietly();
        }
    }

    fn hib_freeze(&self) -> Result {
        if !self.hib_boots_again() {
            return Ok(());
        }
        // Everything that can fail to allocate does so before the firmware stops.
        let tables = match (*self.shared.state.lock()).as_deref() {
            Some(firmware) => firmware.uat.reserved_copy(),
            None => return Ok(()),
        };
        let tables = match tables {
            Ok(tables) => tables,
            Err(error) => {
                dev_warn!(
                    self.shared.dev.as_ref(),
                    "GPU firmware will not boot again after the hibernation: {:?}\n",
                    error
                );
                return Ok(());
            }
        };
        let result = self.shared.hib_freeze(tables);
        if let Err(error) = result {
            dev_warn!(self.shared.dev.as_ref(), "GPU refused hibernation: {:?}\n", error);
        }
        result
    }

    fn hib_freeze_late(&self) {
        self.shared.hib_freeze_late();
    }

    fn hib_thaw(&self) {
        self.shared.hib_thaw();
    }
}

#[kernel::macros::kunit_tests(asahi_g17_sleep)]
mod tests {
    use super::*;

    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    enum Call {
        Request(bool),
        Gating(bool),
        Bridge(bool),
        AutoOff,
        Lower,
        Raise,
        AutoOn,
        Restart(Role),
        Done,
    }

    struct Fake {
        secondary: bool,
        fail: Option<Call>,
        calls: [Option<Call>; 14],
        count: usize,
    }

    impl Fake {
        fn new(secondary: bool, fail: Option<Call>) -> Self {
            Self { secondary, fail, calls: [None; 14], count: 0 }
        }

        fn note(&mut self, call: Call) -> Result {
            self.calls[self.count] = Some(call);
            self.count += 1;
            if self.fail == Some(call) { Err(EIO) } else { Ok(()) }
        }

        fn called(&self, expected: &[Call]) -> bool {
            self.count == expected.len()
                && expected.iter().zip(self.calls.iter()).all(|(a, b)| Some(*a) == *b)
        }
    }

    impl Hardware for Fake {
        fn has_secondary(&self) -> bool { self.secondary }
        fn request(&mut self, enable: bool) { let _ = self.note(Call::Request(enable)); }
        fn gating(&mut self, enable: bool) -> Result { self.note(Call::Gating(enable)) }
        fn bridge(&mut self, enable: bool) -> Result { self.note(Call::Bridge(enable)) }
        fn auto_off(&mut self) -> Result { self.note(Call::AutoOff) }
        fn lower(&mut self) -> Result { self.note(Call::Lower) }
        fn raise(&mut self) -> Result { self.note(Call::Raise) }
        fn auto_on(&mut self) -> Result { self.note(Call::AutoOn) }
        fn restart(&mut self, role: Role) -> Result { self.note(Call::Restart(role)) }
        fn power_on_done(&mut self) -> Result { self.note(Call::Done) }
    }

    use Role::{Primary as P, Secondary as S};

    #[test]
    fn up_restarts_the_secondary_first_and_ends_the_transition_last() {
        let mut hw = Fake::new(true, None);
        assert_eq!(up(&mut hw), Ok(()));
        assert!(hw.called(&[
            Call::Raise,
            Call::Bridge(true),
            Call::AutoOn,
            Call::Request(true),
            Call::Gating(true),
            Call::Restart(S),
            Call::Restart(P),
            Call::Done,
        ]));
    }

    #[test]
    fn a_single_instance_never_names_a_secondary() {
        let mut hw = Fake::new(false, None);
        assert_eq!(up(&mut hw), Ok(()));
        assert!(hw.called(&[
            Call::Raise,
            Call::Bridge(true),
            Call::AutoOn,
            Call::Request(true),
            Call::Gating(true),
            Call::Restart(P),
            Call::Done,
        ]));
    }

    #[test]
    fn a_refused_sleep_only_brings_the_domain_back() {
        let mut hw = Fake::new(true, None);
        assert_eq!(hold(&mut hw), Ok(()));
        assert!(hw.called(&[Call::Raise, Call::AutoOn]));
        let mut hw = Fake::new(true, Some(Call::Raise));
        assert_eq!(hold(&mut hw), Err(EIO));
        assert!(hw.called(&[Call::Raise]));
    }

    #[test]
    fn the_sleep_after_a_refusal_only_lowers_the_domain() {
        let mut hw = Fake::new(true, None);
        lower_domain(&mut hw);
        assert!(hw.called(&[Call::AutoOff, Call::Bridge(false), Call::Lower]));
    }

    #[test]
    fn up_stops_at_the_first_failure() {
        let mut hw = Fake::new(true, Some(Call::Restart(S)));
        assert_eq!(up(&mut hw), Err(EIO));
        assert!(hw.called(&[
            Call::Raise,
            Call::Bridge(true),
            Call::AutoOn,
            Call::Request(true),
            Call::Gating(true),
            Call::Restart(S),
        ]));
        // No domain, so no bridge and no request either.
        let mut hw = Fake::new(true, Some(Call::Raise));
        assert_eq!(up(&mut hw), Err(EIO));
        assert!(hw.called(&[Call::Raise]));
        // No bridge, so the PMP isn't told about the GPU.
        let mut hw = Fake::new(true, Some(Call::Bridge(true)));
        assert_eq!(up(&mut hw), Err(EIO));
        assert!(hw.called(&[Call::Raise, Call::Bridge(true)]));
    }

    #[test]
    fn a_stop_left_to_the_commit_is_undone_only_if_it_never_ran() {
        assert_eq!(after_commit(false, false), AfterCommit::Running);
        assert_eq!(after_commit(true, false), AfterCommit::Stopped);
        assert_eq!(after_commit(true, true), AfterCommit::Stopped);
        // No stop, but the power went anyway: the firmware has to restart.
        assert_eq!(after_commit(false, true), AfterCommit::Stopped);
    }

}
