# SPDX-License-Identifier: MIT
"""Exercise the driver's registration and cancellation boundaries against scripted bus replies."""
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

APPLE = Path(__file__).resolve().parents[3] / 'drivers/soc/apple'


def item(source, start):
    """The text of the item starting with `start` in `source`, through its
    closing brace."""
    begin = source.index(start)
    opening = source.index('{', begin)
    depth, end = 1, opening + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[begin:end]


def registration_module():
    """registration.rs without its KUnit tests, as a module."""
    text = (APPLE / 'registration.rs').read_text()
    text = text[:text.index('#[kernel::macros::kunit_tests')]
    return 'mod registration {\n' + text + '\n}\n'


def method(source, name):
    """The text of method `name` in `source`, or '' if there is none."""
    match = re.search(r'\n    (pub\(crate\) )?fn ' + name + r'\b', source)
    if not match:
        return ''
    opening = source.index('{', match.end())
    depth, end = 1, opening + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[match.start():end]


PRELUDE = r'''
#![allow(dead_code, unused_variables, unused_imports)]
use std::cell::RefCell;
use std::ffi::CStr;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering::{Acquire, Relaxed, Release}};
// The kernel names the standard atomic swap operation xchg.
trait Exchange {
    fn xchg(&self, value: bool, order: std::sync::atomic::Ordering) -> bool;
}
impl Exchange for AtomicBool {
    fn xchg(&self, value: bool, order: std::sync::atomic::Ordering) -> bool {
        self.swap(value, order)
    }
}
macro_rules! dev_err_ratelimited { ($($args:tt)*) => {} }
macro_rules! dev_warn_ratelimited { ($($args:tt)*) => {} }
macro_rules! dev_info_ratelimited { ($($args:tt)*) => {} }

const LATE_ATTACH_DELAY_MS: u32 = 10_000;
const BRINGUP_PAUSE_STEP_MS: u32 = 100;
const BRINGUP_FRESH: u32 = registration::FRESH;
const BRINGUP_IDENTIFIED: u32 = registration::IDENTIFIED;
const BRINGUP_ESTABLISHED: u32 = registration::ESTABLISHED;

#[derive(Default)]
struct Mock {
    desktop: bool,
    publications: usize,
    unbound: bool,
    attempts: usize,
    replies: Vec<(&'static CStr, u32)>,
    stages: Vec<u32>,
    errors: Vec<u32>,
    cancel_after: Option<usize>,
    off: usize,
    credentials: usize,
    attach: Option<registration::AttachState>,
    clock_ms: u64,
    failures: usize,
    serial_timeout: bool,
    cancel_on_lift: bool,
    cancel_on_scope_close: bool,
    finished: usize,
}
thread_local! { static MOCK: RefCell<Mock> = RefCell::new(Mock::default()); }

mod shim {
    pub fn boottime_ns() -> u64 {
        // Zero is the driver's sentinel for a sensor that has never captured.
        super::MOCK.with(|m| (1 + m.borrow().clock_ms) * 1_000_000)
    }
}
mod kernel {
    pub mod time {
        pub struct Delta(pub i64);
        impl Delta {
            pub fn from_millis(ms: i64) -> Self { Delta(ms) }
        }
        pub mod delay {
            pub fn fsleep(d: super::Delta) {
                crate::MOCK.with(|m| m.borrow_mut().clock_ms += d.0 as u64);
            }
        }
    }
}

const ENROL_STATUS_SENSOR: u32 = 2;
mod bio {
    pub const TOKEN_LEN: usize = 32;
    pub enum VerifyOutcome { Failed(u32) }
    pub fn enrol_is_live(_: &(), _: u64) -> bool { super::live() }
}
fn live() -> bool {
    MOCK.with(|m| m.borrow().cancel_after.map_or(true, |n| m.borrow().attempts < n))
}
struct Lock<T>(RefCell<T>);
impl<T> Lock<T> {
    fn lock(&self) -> std::cell::RefMut<'_, T> { self.0.borrow_mut() }
}
mod sbio {
    pub const SBIO_STATUS_16: u16 = 0x16;
    pub struct UserId;
    impl UserId { pub fn new(_: u32) -> Option<Self> { Some(UserId) } }
    pub struct SbioOp(&'static super::CStr);
    impl SbioOp { pub fn name(&self) -> &'static super::CStr { self.0 } }
    pub fn sbio_register_sensor(_: &super::sensor::Identifier) -> SbioOp { SbioOp(c"REGISTER_SENSOR") }
    pub fn sbio_clear_state() -> SbioOp { SbioOp(c"CLEAR_STATE") }
    pub fn sbio_register_sensor_serial(_: &()) -> SbioOp { SbioOp(c"REGISTER_SERIAL") }
}
type KVec<T> = Vec<T>;
enum SbioOutcome { Ok(Vec<u8>), Other }
struct Status(u32);
impl Status { fn is_ok(&self) -> bool { self.0 == 0 } fn answered(&self) -> Option<u32> { Some(self.0) } }
struct Reply { status: Status, payload: Vec<u8> }

mod sensor {
    pub struct Identifier;
    pub type SensorSerial = ();
    pub fn session_nonce() -> Result<[u8; 32], ()> { Ok([1; 32]) }
    pub fn idle() -> Result<(), ()> { Ok(()) }
    pub fn power(on: bool) { assert!(!on); super::MOCK.with(|m| m.borrow_mut().off += 1); }
    pub fn is_bound() -> bool { super::MOCK.with(|m| !m.borrow().unbound) }
}
mod dt {
    pub fn no_biometric_sensor() -> bool { super::MOCK.with(|m| m.borrow().desktop) }
}
mod diag {
    pub fn touchid_absent() {}
    pub fn sensor_bind() -> u32 { 0 }
    pub fn sensor_brought_up(_: u32, _: bool) {}
    pub fn sensor_bringup_failed() { super::MOCK.with(|m| m.borrow_mut().failures += 1); }
    pub fn sensor_attach(state: super::registration::AttachState) {
        super::MOCK.with(|m| m.borrow_mut().attach = Some(state));
    }
}
struct PatchLoaded(());
mod profile { pub enum KeyStore { Sepos13 {} } }
struct Profile { nonce_session: bool, key_store: profile::KeyStore }
type SepData = Driver;
struct Driver {
    dev: (), profile: Profile, sensor_kept: AtomicBool, sensor_held: AtomicBool,
    templates_restored: AtomicBool, cold_restore_candidate: AtomicBool,
    device_view_synced: AtomicBool, shutting_down: AtomicBool,
    suspending: AtomicBool, bringup: AtomicU32,
    serial_unfinished: AtomicBool, key_touch_active: AtomicBool, match_scope_gen: AtomicU64, bio_open_gen: AtomicU64,
    bio_waiting_for_accessory: AtomicBool,
    stac_ready_uid: Lock<Option<[u8; 16]>>,
    match_context: Lock<Option<u8>>, bio_session: Lock<()>, capture_epoch: AtomicU64,
    enrol_frames_accepted: AtomicU32,
}
impl Driver {
    fn new(nonce: bool) -> Self {
        Self { dev: (), profile: Profile { nonce_session: nonce, key_store: profile::KeyStore::Sepos13 {} },
            sensor_kept: false.into(), sensor_held: true.into(), templates_restored: false.into(),
            cold_restore_candidate: true.into(), device_view_synced: false.into(),
            shutting_down: false.into(), suspending: false.into(), bringup: BRINGUP_ESTABLISHED.into(),
            serial_unfinished: false.into(), key_touch_active: false.into(), match_scope_gen: 1.into(), bio_open_gen: 1.into(),
            bio_waiting_for_accessory: false.into(),
            stac_ready_uid: Lock(RefCell::new(None)),
            match_context: Lock(RefCell::new(None)), bio_session: Lock(RefCell::new(())),
            capture_epoch: 1.into(), enrol_frames_accepted: 0.into() }
    }
    fn register_bio(&self) -> Result<(), ()> {
        // A first open may need the UID before registration returns.
        drop(self.stac_ready_uid.lock());
        MOCK.with(|m| m.borrow_mut().publications += 1);
        Ok(())
    }
    fn capture_live(&self) -> bool { live() }
    fn await_finger_lift(&self, _: &CStr) -> bool {
        MOCK.with(|m| {
            let mut m = m.borrow_mut();
            if m.cancel_on_lift { m.cancel_after = Some(m.attempts); }
        });
        true
    }
    fn end_match_scope(&self, _: &CStr) {
        self.match_context.lock().take();
        MOCK.with(|m| {
            let mut m = m.borrow_mut();
            if m.cancel_on_scope_close { m.cancel_after = Some(m.attempts); }
        });
    }
    fn finish_verify(&self, _: bio::VerifyOutcome, _: [u8; bio::TOKEN_LEN]) {
        MOCK.with(|m| m.borrow_mut().finished += 1);
    }
    fn finish_enrolment(&self, _: Result<[u8; 16], u32>) {
        MOCK.with(|m| m.borrow_mut().finished += 1);
    }
    fn forget_finger_lift(&self) {}
    fn complete_device_view_proof(&self) -> bool { true }
    fn refresh_match_credential(&self) { MOCK.with(|m| m.borrow_mut().credentials += 1); }
    fn sensor_trace(&self, _: &CStr) {}
    fn sensor_step_failed(&self, _: &CStr) {}
    fn log_identity_count(&self, _: &CStr) {}
    fn note_sensor_recoveries(&self) {}
    fn sensor_platform_identity() -> Result<(), ()> { Ok(()) }
    fn sensor_session_request(&self, _: u16, _: &CStr, _: &()) -> bool { true }
    fn sbio_call(&self, _: &sbio::SbioOp) -> SbioOutcome { SbioOutcome::Ok(vec![]) }
    fn read_serial_logged(&self) -> Option<()> {
        MOCK.with(|m| if m.borrow().serial_timeout && m.borrow().attempts == 1 { None } else { Some(()) })
    }
    fn sbio_transfer(&self, op: &sbio::SbioOp) -> Result<Reply, ()> {
        MOCK.with(|m| {
            let mut m = m.borrow_mut();
            let status = if op.name() == c"REGISTER_SERIAL" {
                m.errors.get(m.attempts - 1).copied().unwrap_or(0)
            } else { 0 };
            m.replies.push((op.name(), status));
            Ok(Reply { status: Status(status), payload: Vec::new() })
        })
    }
    fn sensor_nonce_session(&self, _: &[u8; 32]) -> bool { true }
    fn wake_sensor(&self, retry: &mut bool) -> Option<PatchLoaded> {
        MOCK.with(|m| {
            let mut m = m.borrow_mut();
            m.stages.push(self.bringup.load(Relaxed));
            m.attempts += 1;
        });
        self.register_sensor(&sensor::Identifier, retry).then_some(PatchLoaded(()))
    }
    fn bring_sensor_online(&self, retry: &mut bool) -> bool {
        let ok = self.wake_sensor(retry).is_some();
        self.device_view_synced.fetch_or(ok, Relaxed);
        self.templates_restored.fetch_or(ok, Relaxed);
        ok
    }
    fn complete_bringup(&self, _: PatchLoaded) -> bool { true }
'''

MAIN = r'''

}

fn reset(errors: &[u32], cancel_after: Option<usize>) {
    MOCK.with(|m| *m.borrow_mut() = Mock { errors: errors.to_vec(), cancel_after, ..Mock::default() });
}
fn main() {
    use registration::Outcome::*;
    // On a desktop, wait for both keybag provisioning and a ready
    // accessory. Neither a reconnect nor a repeated event republishes.
    for keyboard_first in [false, true] {
        reset(&[], None);
        MOCK.with(|m| {
            m.borrow_mut().desktop = true;
            m.borrow_mut().unbound = true;
        });
        let d = Driver::new(false);
        let connect = || {
            *d.stac_ready_uid.lock() = Some([1; 16]);
            d.publish_deferred_bio();
        };
        assert!(!d.bio_sensor_present());
        if keyboard_first { connect(); } else { d.publish_bio_after_keybag(); }
        MOCK.with(|m| assert_eq!(m.borrow().publications, 0));
        if keyboard_first { d.publish_bio_after_keybag(); } else { connect(); }
        assert!(d.bio_sensor_present());
        MOCK.with(|m| assert_eq!(m.borrow().publications, 1));
        *d.stac_ready_uid.lock() = None;
        assert!(!d.bio_sensor_present());
        connect();
        MOCK.with(|m| assert_eq!(m.borrow().publications, 1));
    }
    reset(&[], None);
    let laptop = Driver::new(false);
    laptop.publish_bio_after_keybag();
    assert!(laptop.bio_sensor_present());
    MOCK.with(|m| assert_eq!(m.borrow().publications, 1));

    for kind in [Bringup::Verify, Bringup::Enrol] {
        let run = |driver: &Driver| driver.register_for_capture(c"capture", kind, || driver.verify_wanted());
        reset(&[0x16, 0x16, 0], None);
        assert_eq!(run(&Driver::new(false)), Online(3));
        MOCK.with(|m| {
            let m = m.borrow();
            assert_eq!(m.replies, [(c"CLEAR_STATE",0),(c"REGISTER_SERIAL",0x16),
                (c"CLEAR_STATE",0),(c"REGISTER_SERIAL",0x16),(c"REGISTER_SERIAL",0)]);
            assert_eq!(m.stages, [BRINGUP_ESTABLISHED, BRINGUP_ESTABLISHED, BRINGUP_FRESH]);
            assert_eq!((m.failures, m.clock_ms, m.off), (2, 0, 0));
        });
        reset(&[], None);
        MOCK.with(|m| m.borrow_mut().serial_timeout = true);
        assert_eq!(run(&Driver::new(false)), Online(2));
        reset(&[0x16; 3], None);
        assert_eq!(run(&Driver::new(false)), GaveUp(3));
        reset(&[0x0001_0016], None);
        assert_eq!(run(&Driver::new(false)), GaveUp(1));
        reset(&[0x16, 0x27], None);
        assert_eq!(run(&Driver::new(false)), GaveUp(2));
        MOCK.with(|m| assert_eq!(m.borrow().off, 1));
        for (errors, after) in [(&[][..], 0), (&[][..], 1), (&[0x16][..], 1)] {
            reset(errors, Some(after));
            assert_eq!(run(&Driver::new(false)), Abandoned(after as u32));
            MOCK.with(|m| assert_eq!(m.borrow().off, usize::from(after > 0)));
        }
        reset(&[], None);
        let driver = Driver::new(false);
        driver.suspending.store(true, Relaxed);
        assert_eq!(run(&driver), Abandoned(0));
    }
    for verify in [true, false] {
        let start = |d: &Driver| if verify {
            d.prepare_verify_sensor([0; bio::TOKEN_LEN])
        } else {
            d.prepare_enrolment_sensor()
        };
        reset(&[0x16, 0x16], None);
        assert_eq!(start(&Driver::new(false)), Some(CaptureMode::Onboard));
        MOCK.with(|m| assert_eq!((m.borrow().attempts, m.borrow().finished), (3, 0)));
        reset(&[0x27], None);
        assert_eq!(start(&Driver::new(false)), None);
        MOCK.with(|m| assert_eq!((m.borrow().off, m.borrow().finished), (1, 1)));
        reset(&[], Some(1));
        assert_eq!(start(&Driver::new(false)), None);
        MOCK.with(|m| assert_eq!((m.borrow().off, m.borrow().finished), (1, 0)));

        // A keyboard can cover an absent or failed onboard sensor, but
        // must never revive a cancelled registration.
        let driver = Driver::new(false);
        reset(&[], None);
        MOCK.with(|m| m.borrow_mut().unbound = true);
        assert_eq!(start(&driver), None);
        MOCK.with(|m| assert_eq!((m.borrow().attempts, m.borrow().finished), (0, 1)));
        *driver.stac_ready_uid.lock() = Some([1; 16]);
        reset(&[], None);
        MOCK.with(|m| m.borrow_mut().unbound = true);
        assert!(!driver.attach_bringup());
        assert_eq!(start(&driver), Some(CaptureMode::AccessoryOnly));
        MOCK.with(|m| assert_eq!((m.borrow().attempts, m.borrow().off, m.borrow().credentials), (0, 0, 1)));
        reset(&[0x27], None);
        assert_eq!(start(&driver), Some(CaptureMode::AccessoryOnly));
        MOCK.with(|m| assert_eq!((m.borrow().off, m.borrow().finished), (1, 0)));
        reset(&[], Some(1));
        assert_eq!(start(&driver), None);
        MOCK.with(|m| assert_eq!((m.borrow().off, m.borrow().finished), (1, 0)));
        reset(&[], None);
        assert_eq!(start(&driver), Some(CaptureMode::Onboard));
    }
    let kept = Driver::new(false);
    kept.sensor_kept.store(true, Relaxed);
    *kept.match_context.lock() = Some(1);
    reset(&[], Some(0));
    assert_eq!(kept.prepare_enrolment_sensor(), None);
    assert!(kept.sensor_kept.load(Relaxed) && kept.match_context.lock().is_some());
    reset(&[], None);
    MOCK.with(|m| m.borrow_mut().cancel_on_lift = true);
    assert_eq!(kept.prepare_verify_sensor([0; bio::TOKEN_LEN]), None);
    assert!(kept.sensor_kept.load(Relaxed) && kept.match_context.lock().is_some());
    reset(&[], None);
    assert_eq!(kept.prepare_verify_sensor([0; bio::TOKEN_LEN]), Some(CaptureMode::Onboard));
    MOCK.with(|m| assert_eq!((m.borrow().attempts, m.borrow().off), (0, 0)));
    MOCK.with(|m| m.borrow_mut().cancel_on_scope_close = true);
    assert_eq!(kept.prepare_enrolment_sensor(), None);
    assert!(!kept.sensor_kept.load(Relaxed) && kept.match_context.lock().is_none());
    MOCK.with(|m| assert_eq!((m.borrow().attempts, m.borrow().off), (0, 1)));

    // Existing nonce-session verify recovery and spaced attach attempts.
    reset(&[1], None);
    let driver = Driver::new(true);
    assert_eq!(driver.register_for_capture(c"verify", Bringup::Verify, || true), Online(2));
    let enrol = || driver.register_for_capture(c"enrol", Bringup::Enrol, || true);
    reset(&[1], None);
    assert_eq!(enrol(), GaveUp(1));
    reset(&[], None);
    MOCK.with(|m| m.borrow_mut().serial_timeout = true);
    assert_eq!(enrol(), Online(2));
    reset(&[0x16], None);
    assert_eq!(enrol(), Online(2));
    reset(&[0x0001_0016], None);
    assert_eq!(enrol(), GaveUp(1));
    // An unfinished nonce session can resume on an exact 0x16 without another attempt.
    driver.serial_unfinished.store(true, Relaxed);
    reset(&[0x16], None);
    assert_eq!(enrol(), Online(1));
    for nonce in [false, true] {
        reset(&[1, 1], None);
        let driver = Driver::new(nonce);
        assert!(!driver.attach_bringup());
        MOCK.with(|m| assert_eq!((m.borrow().attempts, m.borrow().clock_ms), (3, 1500)));
        reset(&[1; 5], None);
        assert!(Driver::new(nonce).attach_bringup());
        MOCK.with(|m| assert_eq!((m.borrow().attempts, m.borrow().clock_ms), (5, 7500)));
    }
    // Cold proof starts after a failed attach and refreshes credentials even
    // when the request ends during the successful recovery.
    reset(&[0x16, 0], Some(2));
    Driver::new(false).retry_restore_proof();
    MOCK.with(|m| {
        let m = m.borrow();
        assert_eq!(m.stages, [BRINGUP_ESTABLISHED, BRINGUP_FRESH]);
        assert_eq!((m.off, m.credentials), (1, 1));
    });
    reset(&[], Some(0));
    Driver::new(false).retry_restore_proof();
    MOCK.with(|m| assert_eq!((m.borrow().attempts, m.borrow().off, m.borrow().credentials), (0, 0, 0)));
}
'''

class VerifyBringupTest(unittest.TestCase):
    def test_interactive_registration_and_attach(self):
        source = (APPLE / 'sbio.rs').read_text()
        methods = [method(source, name) for name in (
            'publish_bio_after_keybag', 'publish_deferred_bio', 'publish_bio_device',
            'bio_sensor_present', 'prepare_verify_sensor', 'prepare_enrolment_sensor', 'register_for_capture',
            'release_capture_sensor', 'retry_restore_proof',
            'register_sensor', 'authenticate_sensor', 'send_sensor_serial', 'sensor_enclave_step', 'attach_bringup',
            'bring_sensor_online_retrying', 'attach_bring_sensor_online',
            'attach_complete', 'bringup_may_continue', 'verify_wanted')]
        self.assertTrue(all(methods))
        adapters = (item(source, '#[derive(Debug, PartialEq, Eq)]\nenum CaptureMode {')
                    + '\n' + item(source, '#[derive(Clone, Copy, PartialEq, Eq)]\nenum Bringup {')
                    + '\n' + item(source, 'struct BringupAttempts<')
                    + '\n' + item(source, 'impl<W: Fn() -> bool> registration::Attempts')
                    + '\n' + item(source, 'struct SensorAuthentication<')
                    + '\n' + item(source, 'impl registration::Authentication for SensorAuthentication'))
        program = (PRELUDE + '\n'.join(methods) + MAIN
                   + registration_module() + adapters)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'test.rs').write_text(program)
            subprocess.run(['rustc', '--edition=2021', str(root / 'test.rs'),
                            '-o', str(root / 'test')], check=True)
            subprocess.run([str(root / 'test')], check=True)


if __name__ == '__main__':
    unittest.main()
