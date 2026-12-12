// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! A microphone's admission through the display's privacy indicator,
//! shared by the AOP audio drivers.
//!
//! Copyright (C) 2026 The Aurora Silicon Contributors

use core::ffi::c_void;

use kernel::{
    device,
    prelude::*,
    sync::atomic::{
        Acquire,
        AtomicFlag,
        Release, //
    }, //
};

/// A microphone's admission through the display's privacy indicator.
///
/// A microphone that the device tree connects to a display may reach
/// userspace only once that display has presented its indicator: prepare
/// admits it, sleeping until the display confirms or refuses, and trigger
/// START refuses with EPERM a stream that was not admitted.  The hold ends
/// only after the firmware has stopped producing for the stream; when that
/// is uncertain, the indicator stays.  The next admission then first needs
/// the driver to confirm the stop, and only then drops the stale hold and
/// asks the display again rather than trusting it.  Without a connection in
/// the device tree, admission always succeeds and nothing is held.  While the
/// internal panel is off, the display admits and holds the stream when
/// another display is lit (the panel shows the indicator when it lights
/// again) and refuses it when none is.
///
/// Callers are serialized: ALSA runs one substream per PCM through prepare
/// and close, and the sleep paths run only with every stream suspended.
pub(crate) struct CaptureGate {
    name: &'static str,
    set: unsafe extern "C" fn(*mut c_void, bool) -> i32,
    /// The stream may run: the display confirmed, or there is no gate.
    admitted: AtomicFlag,
    /// The display holds this microphone's indicator for us.
    held: AtomicFlag,
}

/// The bridge's answer to a refused admission, as userspace sees it: no
/// display to show the indicator is a permission refusal, a display that did
/// not present in time is worth a retry.
fn refusal(ret: i32) -> Error {
    if ret == ENODEV.to_errno() {
        EPERM
    } else if ret == ETIMEDOUT.to_errno() {
        EBUSY
    } else {
        Error::from_errno(ret)
    }
}

impl CaptureGate {
    pub(crate) const fn new(
        name: &'static str,
        set: unsafe extern "C" fn(*mut c_void, bool) -> i32,
    ) -> Self {
        CaptureGate {
            name,
            set,
            admitted: AtomicFlag::new(false),
            held: AtomicFlag::new(false),
        }
    }

    /// Admission with the bridge call `set`; `stop` confirms the firmware
    /// stop that an earlier release could not.  `Err` carries the refusal.
    fn admit_by(
        &self,
        stop: impl FnOnce() -> bool,
        set: impl Fn(bool) -> i32,
    ) -> core::result::Result<(), i32> {
        if self.admitted.load(Acquire) {
            return Ok(());
        }
        // A failed stop kept the indicator.  It stays until the firmware has
        // stopped; the display may have gone and come back since, so then
        // drop the stale request and wait for a fresh present.
        if self.held.load(Acquire) {
            if !stop() {
                return Err(EBUSY.to_errno());
            }
            let ret = set(false);
            if ret < 0 {
                return Err(ret);
            }
            self.held.store(false, Release);
        }
        let ret = set(true);
        if ret < 0 {
            return Err(ret);
        }
        self.held.store(ret == 0, Release);
        self.admitted.store(true, Release);
        Ok(())
    }

    /// Release with the bridge call `set`. `Err` carries its failure.
    fn release_by(&self, stopped: bool, set: impl Fn(bool) -> i32) -> core::result::Result<(), i32> {
        self.admitted.store(false, Release);
        if !self.held.load(Acquire) || !stopped {
            return Ok(());
        }
        let ret = set(false);
        if ret < 0 {
            return Err(ret);
        }
        self.held.store(false, Release);
        Ok(())
    }

    /// Sleeps until the display has presented the indicator.  An absent
    /// display refuses with EPERM, a display that did not present in time
    /// with EBUSY.  `stop` stops the firmware's stream, returning whether it
    /// confirmed: it runs only while an unconfirmed stop keeps the indicator,
    /// and a failure refuses with EBUSY and keeps it.
    pub(crate) fn admit(&self, dev: &device::Device, stop: impl FnOnce() -> bool) -> Result<()> {
        // SAFETY: `dev` is the live AOP audio device; the bridge may sleep,
        // which every caller allows.
        let set = |on| unsafe { (self.set)(dev.as_raw().cast(), on) };
        self.admit_by(stop, set).map_err(|ret| {
            dev_warn!(dev, "{}: capture refused by the display indicator: {}\n", self.name, ret);
            refusal(ret)
        })
    }

    /// Admission at prepare: a refusal does not fail the stream.  The PCM
    /// stays usable, so a client that opens and sets it up while the panel is
    /// off keeps the device.  Trigger START refuses with EPERM until a later
    /// prepare (after the panel is back) gets the indicator presented.
    pub(crate) fn admit_at_prepare(&self, dev: &device::Device, stop: impl FnOnce() -> bool) -> bool {
        self.admit(dev, stop).is_ok()
    }

    pub(crate) fn admitted(&self) -> bool {
        self.admitted.load(Acquire)
    }

    /// Once the firmware no longer produces for the stream: the next stream
    /// is admitted again.  `stopped` false keeps the indicator.
    pub(crate) fn release(&self, dev: &device::Device, stopped: bool) {
        if !stopped && self.held.load(Acquire) {
            dev_err!(dev, "{}: stop unconfirmed, keeping the indicator\n", self.name);
        }
        // SAFETY: as in `admit`.
        let set = |on| unsafe { (self.set)(dev.as_raw().cast(), on) };
        if let Err(ret) = self.release_by(stopped, set) {
            dev_err!(dev, "{}: indicator release failed: {}\n", self.name, ret);
        }
    }
}

/// Run once, from snd-soc-aop: the other modules that build this file in set
/// `aop_capture_gate_shared`.
#[cfg(not(aop_capture_gate_shared))]
#[kunit_tests(snd_soc_apple_aop_capture_gate)]
mod capture_gate_tests {
    use super::*;
    use core::cell::RefCell;

    unsafe extern "C" fn unused(_: *mut c_void, _: bool) -> i32 {
        0
    }

    fn gate() -> CaptureGate {
        CaptureGate::new("test", unused)
    }

    /// A fake bridge: answers each call from `answers` in turn, records the calls.
    struct Bridge<'a> {
        calls: RefCell<KVec<bool>>,
        answers: &'a [i32],
    }

    impl<'a> Bridge<'a> {
        fn new(answers: &'a [i32]) -> Self {
            Bridge { calls: RefCell::new(KVec::new()), answers }
        }
        fn set(&self, on: bool) -> i32 {
            let mut calls = self.calls.borrow_mut();
            let ret = self.answers[calls.len()];
            calls.push(on, GFP_KERNEL).unwrap();
            ret
        }
        fn calls(&self) -> KVec<bool> {
            let mut out = KVec::new();
            for c in self.calls.borrow().iter() {
                out.push(*c, GFP_KERNEL).unwrap();
            }
            out
        }
    }

    #[test]
    fn confirmed_admission_holds_until_release() {
        let g = gate();
        let b = Bridge::new(&[0, 0]);
        assert_eq!(g.admit_by(|| true, |on| b.set(on)), Ok(()));
        assert!(g.admitted());
        // A second prepare does not ask again.
        assert_eq!(g.admit_by(|| true, |on| b.set(on)), Ok(()));
        assert_eq!(g.release_by(true, |on| b.set(on)), Ok(()));
        assert!(!g.admitted());
        assert_eq!(&b.calls()[..], &[true, false]);
    }

    #[test]
    fn ungated_board_admits_without_a_hold() {
        let g = gate();
        let b = Bridge::new(&[1]);
        assert_eq!(g.admit_by(|| true, |on| b.set(on)), Ok(()));
        assert!(g.admitted());
        assert_eq!(g.release_by(true, |on| b.set(on)), Ok(()));
        assert_eq!(&b.calls()[..], &[true]);
    }

    #[test]
    fn refused_admission_holds_nothing() {
        let g = gate();
        let answers = [ENODEV.to_errno(), ETIMEDOUT.to_errno()];
        let b = Bridge::new(&answers);
        assert_eq!(g.admit_by(|| true, |on| b.set(on)), Err(ENODEV.to_errno()));
        assert!(!g.admitted());
        assert_eq!(g.admit_by(|| true, |on| b.set(on)), Err(ETIMEDOUT.to_errno()));
        assert!(!g.admitted());
        assert_eq!(g.release_by(true, |on| b.set(on)), Ok(()));
        assert_eq!(&b.calls()[..], &[true, true]);
        assert_eq!(refusal(ENODEV.to_errno()), EPERM);
        assert_eq!(refusal(ETIMEDOUT.to_errno()), EBUSY);
        assert_eq!(refusal(EINTR.to_errno()), EINTR);
    }

    #[test]
    fn unconfirmed_stop_keeps_the_indicator_and_readmits_fresh() {
        let g = gate();
        let b = Bridge::new(&[0, 0, 0]);
        assert_eq!(g.admit_by(|| true, |on| b.set(on)), Ok(()));
        // The firmware did not confirm its stop: the indicator stays.
        assert_eq!(g.release_by(false, |on| b.set(on)), Ok(()));
        assert!(!g.admitted());
        assert_eq!(&b.calls()[..], &[true]);
        // Once the stop is confirmed, the next stream drops the stale
        // request and waits for a new present.
        assert_eq!(g.admit_by(|| true, |on| b.set(on)), Ok(()));
        assert_eq!(&b.calls()[..], &[true, false, true]);
    }

    #[test]
    fn still_unconfirmed_stop_refuses_and_keeps_the_indicator() {
        let g = gate();
        let b = Bridge::new(&[0, 0, 0]);
        assert_eq!(g.admit_by(|| true, |on| b.set(on)), Ok(()));
        assert_eq!(g.release_by(false, |on| b.set(on)), Ok(()));
        // The firmware still does not confirm: refuse, nothing released.
        assert_eq!(g.admit_by(|| false, |on| b.set(on)), Err(EBUSY.to_errno()));
        assert!(!g.admitted());
        assert_eq!(&b.calls()[..], &[true]);
        // A later confirmed stop releases, then asks the display again.
        assert_eq!(g.admit_by(|| true, |on| b.set(on)), Ok(()));
        assert_eq!(&b.calls()[..], &[true, false, true]);
    }

    #[test]
    fn stop_is_asked_only_for_a_stale_hold() {
        let g = gate();
        let b = Bridge::new(&[0, 0, 0]);
        let asked = core::cell::Cell::new(false);
        let stop = || {
            asked.set(true);
            true
        };
        assert_eq!(g.admit_by(stop, |on| b.set(on)), Ok(()));
        assert_eq!(g.release_by(true, |on| b.set(on)), Ok(()));
        assert_eq!(g.admit_by(stop, |on| b.set(on)), Ok(()));
        assert!(!asked.get());
        assert_eq!(&b.calls()[..], &[true, false, true]);
    }

    #[test]
    fn failed_release_keeps_the_hold() {
        let g = gate();
        let answers = [0, EIO.to_errno(), EIO.to_errno()];
        let b = Bridge::new(&answers);
        assert_eq!(g.admit_by(|| true, |on| b.set(on)), Ok(()));
        assert_eq!(g.release_by(true, |on| b.set(on)), Err(EIO.to_errno()));
        assert!(!g.admitted());
        // Still held: the next admission must clear it first, and fails with it.
        assert_eq!(g.admit_by(|| true, |on| b.set(on)), Err(EIO.to_errno()));
        assert!(!g.admitted());
        assert_eq!(&b.calls()[..], &[true, false, false]);
    }
}
