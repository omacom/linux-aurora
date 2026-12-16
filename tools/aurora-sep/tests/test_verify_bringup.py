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
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering::Relaxed};
macro_rules! dev_err_ratelimited { ($($args:tt)*) => {} }
macro_rules! dev_warn_ratelimited { ($($args:tt)*) => {} }
macro_rules! dev_info_ratelimited { ($($args:tt)*) => {} }
#[allow(unused_macros)]
macro_rules! dev_dbg { ($($args:tt)*) => {} }

const LATE_ATTACH_DELAY_MS: u32 = 10_000;
const BRINGUP_PAUSE_STEP_MS: u32 = 100;
const BRINGUP_FRESH: u32 = registration::FRESH;
const BRINGUP_IDENTIFIED: u32 = registration::IDENTIFIED;
const BRINGUP_ESTABLISHED: u32 = registration::ESTABLISHED;

#[derive(Default)]
struct Mock {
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
    pub fn is_bound() -> bool { true }
}
mod dt {
    pub fn no_biometric_sensor() -> bool { false }
}
mod diag {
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
            match_context: Lock(RefCell::new(None)), bio_session: Lock(RefCell::new(())),
            capture_epoch: 1.into(), enrol_frames_accepted: 0.into() }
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
        assert!(start(&Driver::new(false)));
        MOCK.with(|m| assert_eq!((m.borrow().attempts, m.borrow().finished), (3, 0)));
        reset(&[0x27], None);
        assert!(!start(&Driver::new(false)));
        MOCK.with(|m| assert_eq!((m.borrow().off, m.borrow().finished), (1, 1)));
        reset(&[], Some(1));
        assert!(!start(&Driver::new(false)));
        MOCK.with(|m| assert_eq!((m.borrow().off, m.borrow().finished), (1, 0)));
    }
    let kept = Driver::new(false);
    kept.sensor_kept.store(true, Relaxed);
    *kept.match_context.lock() = Some(1);
    reset(&[], Some(0));
    assert!(!kept.prepare_enrolment_sensor());
    assert!(kept.sensor_kept.load(Relaxed) && kept.match_context.lock().is_some());
    reset(&[], None);
    MOCK.with(|m| m.borrow_mut().cancel_on_lift = true);
    assert!(!kept.prepare_verify_sensor([0; bio::TOKEN_LEN]));
    assert!(kept.sensor_kept.load(Relaxed) && kept.match_context.lock().is_some());
    reset(&[], None);
    assert!(kept.prepare_verify_sensor([0; bio::TOKEN_LEN]));
    MOCK.with(|m| assert_eq!((m.borrow().attempts, m.borrow().off), (0, 0)));
    MOCK.with(|m| m.borrow_mut().cancel_on_scope_close = true);
    assert!(!kept.prepare_enrolment_sensor());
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
            'prepare_verify_sensor', 'prepare_enrolment_sensor', 'register_for_capture',
            'release_capture_sensor', 'retry_restore_proof',
            'register_sensor', 'authenticate_sensor', 'send_sensor_serial', 'sensor_enclave_step', 'attach_bringup',
            'bring_sensor_online_retrying', 'attach_bring_sensor_online',
            'attach_complete', 'bringup_may_continue', 'verify_wanted')]
        self.assertTrue(all(methods))
        adapters = (item(source, '#[derive(Clone, Copy, PartialEq, Eq)]\nenum Bringup {')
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

    def test_idle_and_settle_after_no_frame_or_lift_timeout(self):
        source = (APPLE / 'sbio.rs').read_text()
        methods = [method(source, name) for name in (
            'forget_finger_lift', 'idle_and_settle', 'await_finger_lift', 'await_sensor_state')]
        self.assertTrue(all(methods))
        post_enum = item(source, '#[derive(Clone, Copy, PartialEq, Eq, Debug)]\nenum PostCaptureSensor {')
        post_fn = item(source, 'fn post_capture_sensor(')
        prelude = r'''
#![allow(dead_code, unused_variables, unused_imports)]
use std::cell::RefCell;
use std::collections::VecDeque;
use std::ffi::CStr;
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
macro_rules! dev_warn_ratelimited { ($($args:tt)*) => {} }
macro_rules! dev_info_ratelimited { ($($args:tt)*) => {} }
#[allow(unused_macros)]
macro_rules! dev_dbg { ($($args:tt)*) => {} }

const LIFT_WAIT_MS: u32 = 60_000;
const LIFT_IRQ_WAIT_MS: u32 = 250;
const PATCH_POLL_MS: u32 = 20;
const PATCH_POLL_ATTEMPTS: u32 = 250;

#[derive(Default)]
struct State {
    clock_ms: u64,
    idles: usize,
    statuses: VecDeque<Result<sensor::Status, ()>>,
    state_after_idle: VecDeque<Result<sensor::Status, ()>>,
    guided: usize,
}
thread_local! { static STATE: RefCell<State> = RefCell::new(State::default()); }

struct Hex<'a>(&'a [u8]);
impl core::fmt::Display for Hex<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "hex")
    }
}
mod shim {
    pub fn boottime_ns() -> u64 {
        super::STATE.with(|s| (1 + s.borrow().clock_ms) * 1_000_000)
    }
}
mod kernel {
    pub mod time {
        pub struct Delta(pub i64);
        impl Delta { pub fn from_millis(ms: i64) -> Self { Delta(ms) } }
        pub mod delay {
            pub fn fsleep(d: super::Delta) {
                crate::STATE.with(|s| s.borrow_mut().clock_ms += d.0 as u64);
            }
        }
    }
}
mod bio {
    pub enum Guidance { Lift }
    pub fn capture_guide(_: &mut (), _: u64, _: Guidance) -> bool {
        super::STATE.with(|s| s.borrow_mut().guided += 1);
        true
    }
}
mod sensor {
    pub const STATUS_LEN: usize = 9;
    pub const STATE_IDLE: u8 = 0x00;
    pub const STATE_ARMED: u8 = 0x11;
    pub const STATE_READING: u8 = 0x13;
    #[derive(Clone, Copy)]
    pub struct Status { pub state: u8, pub raw: [u8; STATUS_LEN] }
    impl Status {
        pub fn new(state: u8) -> Self { Self { state, raw: [state; STATUS_LEN] } }
        pub fn finger_off(&self) -> bool { matches!(self.state, STATE_IDLE | STATE_ARMED) }
        pub fn available(&self) -> Option<u32> { None }
    }
    pub fn irq_available() -> bool { true }
    pub fn irq_arm() {}
    pub fn irq_wait(ms: u32) -> Result<(), ()> {
        super::STATE.with(|s| s.borrow_mut().clock_ms += u64::from(ms));
        Ok(())
    }
    pub fn read_capture(_: u32) -> Result<(), ()> { Ok(()) }
    pub fn idle() -> Result<(), ()> {
        super::STATE.with(|s| {
            let mut s = s.borrow_mut();
            s.idles += 1;
            let next = core::mem::take(&mut s.state_after_idle);
            if !next.is_empty() {
                s.statuses = next;
            }
        });
        Ok(())
    }
    pub fn status() -> Result<Status, ()> {
        super::STATE.with(|s| {
            let mut s = s.borrow_mut();
            s.statuses.pop_front().unwrap_or(Ok(Status::new(STATE_READING)))
        })
    }
}
struct Lock<T>(RefCell<T>);
impl<T> Lock<T> { fn lock(&self) -> std::cell::RefMut<'_, T> { self.0.borrow_mut() } }
struct Driver {
    dev: (),
    paused_at_ns: AtomicU64,
    bio_session: Lock<()>,
    capture_epoch: AtomicU64,
}
impl Driver {
    fn new(paused_at: u64) -> Self {
        Self { dev: (), paused_at_ns: AtomicU64::new(paused_at),
            bio_session: Lock(RefCell::new(())), capture_epoch: AtomicU64::new(1) }
    }
    fn capture_live(&self) -> bool { true }
    fn bio_wake(&self) {}
'''
        main = r'''
}

fn main() {
    use sensor::{Status, STATE_ARMED, STATE_IDLE, STATE_READING};

    // No-frame capture timeout selects IdleAndSettle rather than PauseAfterTouch.
    assert_eq!(post_capture_sensor(false, false, true), PostCaptureSensor::IdleAndSettle);
    assert_eq!(post_capture_sensor(false, false, false), PostCaptureSensor::PauseAfterTouch);
    assert_eq!(post_capture_sensor(true, false, true), PostCaptureSensor::Idle);
    assert_eq!(post_capture_sensor(false, true, true), PostCaptureSensor::Idle);

    // idle_and_settle clears paused_at_ns, sends IDLE, and polls until STATE_IDLE.
    STATE.with(|s| *s.borrow_mut() = State {
        state_after_idle: VecDeque::from([
            Ok(Status::new(STATE_ARMED)),
            Ok(Status::new(STATE_ARMED)),
            Ok(Status::new(STATE_IDLE)),
        ]),
        ..State::default()
    });
    let driver = Driver::new(12345);
    driver.idle_and_settle(c"verify");
    assert_eq!(driver.paused_at_ns.load(Relaxed), 0);
    STATE.with(|s| {
        let s = s.borrow();
        assert_eq!(s.idles, 1);
        assert_eq!(s.clock_ms, 40);
        assert!(s.statuses.is_empty());
    });

    // await_finger_lift hitting the 60 s lift deadline sends IDLE and waits
    // until STATE_IDLE before returning true for the next START_CAPTURE.
    STATE.with(|s| *s.borrow_mut() = State {
        state_after_idle: VecDeque::from([
            Ok(Status::new(STATE_READING)),
            Ok(Status::new(STATE_IDLE)),
        ]),
        ..State::default()
    });
    let held = Driver::new(1);
    assert!(held.await_finger_lift(c"verify"));
    assert_eq!(held.paused_at_ns.load(Relaxed), 0);
    STATE.with(|s| {
        let s = s.borrow();
        assert_eq!(s.idles, 1);
        assert!(s.statuses.is_empty(), "await_finger_lift returned before STATE_IDLE");
        assert_eq!(s.clock_ms, u64::from(LIFT_WAIT_MS) + u64::from(PATCH_POLL_MS));
    });

    // A sensor that never reports idle stops after PATCH_POLL_ATTEMPTS.
    STATE.with(|s| *s.borrow_mut() = State {
        state_after_idle: VecDeque::from(vec![Ok(Status::new(STATE_ARMED)); PATCH_POLL_ATTEMPTS as usize]),
        ..State::default()
    });
    let stuck = Driver::new(99);
    stuck.idle_and_settle(c"verify");
    assert_eq!(stuck.paused_at_ns.load(Relaxed), 0);
    STATE.with(|s| {
        let s = s.borrow();
        assert_eq!(s.idles, 1);
        assert_eq!(s.clock_ms, u64::from(PATCH_POLL_ATTEMPTS) * u64::from(PATCH_POLL_MS));
    });
}
'''
        program = prelude + '\n'.join(methods) + main + '\n' + post_enum + '\n' + post_fn + '\n'
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'test.rs').write_text(program)
            subprocess.run(['rustc', '--edition=2021', str(root / 'test.rs'),
                            '-o', str(root / 'test')], check=True)
            subprocess.run([str(root / 'test')], check=True)


if __name__ == '__main__':
    unittest.main()
