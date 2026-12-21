// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Apple AOP accelerometer and gyroscope driver
//!
//! The Always-On Processor reads the machine's inertial sensor and reports
//! acceleration and angular rate as two services, one fake-HID report per
//! sample. A service starts reporting once it has been sent the machine's
//! three calibration packets and a report interval.
//!
//! The reports run only while someone reads them: while a buffer is enabled,
//! or until direct reads go quiet for a short idle window. Calibration is sent
//! once per AOP boot (not on every start), and with nobody reading the reports
//! stay off, as macOS keeps them (its accel and gyro drivers sit at report
//! interval 0 on an idle desktop), so the AOP does not wake the application
//! processor 50 times a second per sensor.

use core::{
    ffi::{c_int, c_void},
    marker::PhantomPinned,
    ptr,
};

use kernel::{
    bindings, c_str,
    device::{self, Bound, Core},
    devres, module_platform_driver, new_delayed_work, new_mutex, new_spinlock, of, platform,
    prelude::*,
    soc::apple::aop::{EPICService, FakehidListener, FakehidRegistration, AOP},
    sync::{
        aref::ARef,
        atomic::{Atomic, Relaxed},
        Arc, Mutex, SpinLock,
    },
    time::{self, delay::fsleep, Delta, Instant, Monotonic},
    types::{ForeignOwnable, Opaque},
    workqueue::{self, impl_has_delayed_work, DelayedWork, Work, WorkItem},
};

/// The EPIC notification that writes a property of a sensor service.
const SUBTYPE_SET_PROPERTY: u16 = 4;
/// The report interval property, in microseconds. Zero stops the reports.
const PROP_INTERVAL: u32 = 0;
/// The properties macOS 27.2.1 sends an M5 (T8142) service around the report
/// interval: 0x3d = 2 after the calibration, and 0x16 = 1, 0x5c = 0 before
/// it; to stop, 0x16 = 0, 0x5c = 0 before the zero interval. Without them
/// an M5 service takes the calibration and the interval and never reports.
const PROP_MODE: u32 = 0x3d;
const MODE_ON: u32 = 2;
const PROP_BATCH: u32 = 0x16;
const PROP_RAW: u32 = 0x5c;

/// A property write: the property and its value.
type Write = (u32, u32);

/// The M5's companion properties before the interval of a start, and before
/// the zero interval of a stop.
const START_COMPANIONS: [Write; 3] = [(PROP_MODE, MODE_ON), (PROP_BATCH, 1), (PROP_RAW, 0)];
const STOP_COMPANIONS: [Write; 2] = [(PROP_BATCH, 0), (PROP_RAW, 0)];

/// Makes the writes of a start with `set`: the companion properties, then
/// the interval. A write that fails may still have been applied (a lost
/// reply), and those before it were, so on the first failure `undo` stops
/// the reports, best effort, and that error is returned.
fn start_or_undo<E>(
    companions: &[Write],
    interval: Write,
    mut set: impl FnMut(Write) -> Result<(), E>,
    undo: impl FnOnce(),
) -> Result<(), E> {
    let ret = companions
        .iter()
        .try_for_each(|&w| set(w))
        .and_then(|()| set(interval));
    if ret.is_err() {
        undo();
    }
    ret
}

/// How a service's reports are started, chosen by its compatible.
struct Protocol {
    /// The report interval, in microseconds.
    interval_us: u32,
    /// Send the companion properties around the interval.
    companions: bool,
}

/// Calibration, then the interval: 50 Hz.
static PROTOCOL_V1: Protocol = Protocol {
    interval_us: 20_000,
    companions: false,
};

/// The M5 (T8142) firmware: the companion properties, and 100 Hz, the
/// interval macOS sends (10000 us, from the AOP message trace).
static PROTOCOL_T8142: Protocol = Protocol {
    interval_us: 10_000,
    companions: true,
};
/// How long a direct read waits for the first report of a fresh start.
const FIRST_SAMPLE_MS: i64 = 200;
const FIRST_SAMPLE_POLL_MS: i64 = 5;
/// How long reports stay on after the last direct read without a buffer, so
/// multi-axis X/Y/Z reads and polling callers share one running stream instead
/// of starting and stopping the service on every sysfs read.
const DIRECT_IDLE_MS: i64 = 2_000;
/// The calibration properties of a service and the device tree properties the
/// bootloader fills them from. They are written in this order, before the
/// report interval.
const CALIBRATION: [(u32, &CStr); 3] = [
    (75, c_str!("apple,range-intrinsic-cal")),
    (76, c_str!("apple,nominal-extrinsic-cal")),
    (77, c_str!("apple,range-extrinsic-cal")),
];
/// A sample report is 22 bytes; X, Y and Z are signed little-endian 32-bit
/// values in 1/65536 of the sensor's unit (g or degrees per second), starting
/// at byte 6. The other bytes carry no sample.
const REPORT_LEN: usize = 22;
const XYZ_OFFSET: usize = 6;
/// The status a calibration write is answered with when the service already
/// holds a calibration from an earlier start in the same AOP boot, as after a
/// rebind or a resume. The firmware keeps that calibration, so the reports can
/// be started without it.
const STATUS_UNSUPPORTED: u32 = 0xe000_02c7;

/// What the status of a calibration write means for the start of the reports.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CalStatus {
    /// The firmware took the packet.
    Taken,
    /// The firmware holds a calibration from an earlier start.
    Held,
    /// Anything else: the reports are not started.
    Refused,
}

fn cal_status(status: u32) -> CalStatus {
    match status {
        0 => CalStatus::Taken,
        STATUS_UNSUPPORTED => CalStatus::Held,
        _ => CalStatus::Refused,
    }
}

/// What one of the two services measures.
struct Kind {
    name: &'static CStr,
    chan_type: u32,
    /// The size of one raw count in m/s^2 or rad/s, in billionths.
    scale_nano: i32,
    protocol: &'static Protocol,
}

impl Kind {
    /// The rate the reports are started at, in Hz.
    fn rate_hz(&self) -> i32 {
        (1_000_000 / self.protocol.interval_us) as i32
    }
}

/// 9.80665 / 65536 m/s^2 per count.
static ACCEL: Kind = Kind {
    name: c"aop-sensors-accel",
    chan_type: bindings::BINDINGS_IIO_ACCEL,
    scale_nano: 149_638,
    protocol: &PROTOCOL_V1,
};

static ACCEL_T8142: Kind = Kind {
    name: c"aop-sensors-accel",
    chan_type: bindings::BINDINGS_IIO_ACCEL,
    scale_nano: 149_638,
    protocol: &PROTOCOL_T8142,
};

/// pi / (180 * 65536) rad/s per count.
static GYRO: Kind = Kind {
    name: c"aop-sensors-gyro",
    chan_type: bindings::BINDINGS_IIO_ANGL_VEL,
    scale_nano: 266,
    protocol: &PROTOCOL_V1,
};

static GYRO_T8142: Kind = Kind {
    name: c"aop-sensors-gyro",
    chan_type: bindings::BINDINGS_IIO_ANGL_VEL,
    scale_nano: 266,
    protocol: &PROTOCOL_T8142,
};

/// Decodes a sample report into its X, Y and Z counts.
fn decode(report: &[u8]) -> Option<[i32; 3]> {
    if report.len() != REPORT_LEN {
        return None;
    }
    let axis = |i: usize| {
        let at = XYZ_OFFSET + 4 * i;
        i32::from_le_bytes([report[at], report[at + 1], report[at + 2], report[at + 3]])
    };
    Some([axis(0), axis(1), axis(2)])
}

fn le_u32(bytes: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(bytes.get(at..at + 4)?.try_into().ok()?))
}

/// Returns the packet for location 0 of a calibration property.
///
/// The property is a container: byte 3 is 1 and byte 2 counts the entries
/// that follow the 4-byte header. Each entry is a little-endian 32-bit
/// location and length, then that many bytes of packet.
fn location0_packet(prop: &[u8]) -> Option<&[u8]> {
    if prop.len() < 4 || prop[3] != 1 {
        return None;
    }
    let mut at = 4;
    for _ in 0..prop[2] {
        let location = le_u32(prop, at)?;
        let len = usize::try_from(le_u32(prop, at + 4)?).ok()?;
        let start = at + 8;
        let packet = prop.get(start..start.checked_add(len)?)?;
        if location == 0 {
            return Some(packet);
        }
        at = start + len;
    }
    None
}

/// What a stream state change requires from the service.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SyncAction {
    None,
    /// Enable reports; send calibration packets first when `calibrate` is true.
    Start {
        calibrate: bool,
    },
    Stop,
}

/// Outcome of checking the direct-read idle deadline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum IdleStep {
    /// No direct-read hold to expire.
    Ignore,
    /// More reads extended the deadline; re-arm the work for this many ms.
    RearmMs(u32),
    /// The deadline passed; stop the reports if nothing else wants them.
    Expire,
}

/// Who wants the reports of a service and whether calibration has already been
/// sent in this AOP boot.
struct Stream<T> {
    /// Calibration has been accepted or confirmed held in this AOP boot.
    calibrated: bool,
    /// A buffer is enabled.
    buffer_on: bool,
    /// Reports are held on for recent direct reads until this deadline.
    direct_until: Option<T>,
    /// A start for a direct read failed with this error; direct reads return
    /// it without another try until this deadline.
    failed_until: Option<(T, Error)>,
    /// Set across system sleep and after unbind: no reports.
    parked: bool,
    /// The reports are currently enabled (interval != 0).
    active: bool,
}

impl<T> Stream<T> {
    const fn new() -> Self {
        Self {
            calibrated: false,
            buffer_on: false,
            direct_until: None,
            failed_until: None,
            parked: false,
            active: false,
        }
    }

    fn want(&self) -> bool {
        !self.parked && (self.buffer_on || self.direct_until.is_some())
    }

    fn next_action(&self) -> SyncAction {
        match (self.want(), self.active) {
            (true, false) => SyncAction::Start {
                calibrate: !self.calibrated,
            },
            (false, true) => SyncAction::Stop,
            _ => SyncAction::None,
        }
    }

    /// Evaluates the direct-read idle deadline given the milliseconds left
    /// until it expires (`<= 0` once expired).
    fn check_idle(&mut self, remaining_ms: i64) -> IdleStep {
        if self.direct_until.is_none() {
            return IdleStep::Ignore;
        }
        if self.parked || self.buffer_on {
            self.direct_until = None;
            return IdleStep::Ignore;
        }
        if remaining_ms > 0 {
            IdleStep::RearmMs(remaining_ms.clamp(1, DIRECT_IDLE_MS) as u32)
        } else {
            self.direct_until = None;
            IdleStep::Expire
        }
    }

    /// Returns the error of a failed start for as long as direct reads back
    /// off from it, given the milliseconds left until they may try again
    /// (`<= 0` once they may).
    fn check_backoff(&mut self, remaining_ms: i64) -> Option<Error> {
        if remaining_ms <= 0 {
            self.failed_until = None;
        }
        self.failed_until.as_ref().map(|(_, e)| *e)
    }
}

/// Starts and stops the reports of one service.
#[pin_data]
struct Control {
    dev: ARef<device::Device>,
    aop: Arc<dyn AOP>,
    service: EPICService,
    packets: [KVec<u8>; 3],
    /// How the reports are started.
    protocol: &'static Protocol,
    /// Serializes starting and stopping the reports.
    #[pin]
    stream: Mutex<Stream<Instant<Monotonic>>>,
    /// Stops direct-read reports once reads go quiet.
    #[pin]
    idle_work: DelayedWork<Control>,
}

impl_has_delayed_work! {
    impl HasDelayedWork<Self> for Control { self.idle_work }
}

impl Control {
    fn new(
        dev: &device::Device,
        aop: Arc<dyn AOP>,
        service: EPICService,
        protocol: &'static Protocol,
    ) -> Result<Arc<Self>> {
        let node = dev.fwnode().ok_or(ENODEV)?;
        let mut packets = [KVec::new(), KVec::new(), KVec::new()];
        for ((property, name), packet) in CALIBRATION.iter().zip(packets.iter_mut()) {
            if !node.property_present(name) {
                dev_info!(dev, "no {:?} from the bootloader, sensor left off\n", name);
                return Err(ENODEV);
            }
            let len = node.property_count_elem::<u8>(name)?;
            let prop = node
                .property_read_array_vec::<u8>(name, len)?
                .required_by(dev)?;
            let Some(data) = location0_packet(&prop) else {
                dev_err!(dev, "{:?} holds no calibration for location 0\n", name);
                return Err(EINVAL);
            };
            // Finish allocating all three requests before the first transfer.
            *packet = Self::property_message(*property, data)?;
        }
        Arc::pin_init(
            pin_init!(Self {
                dev: dev.into(),
                aop,
                service,
                packets,
                protocol,
                stream <- new_mutex!(Stream::new()),
                idle_work <- new_delayed_work!("Control::idle_work"),
            }),
            GFP_KERNEL,
        )
    }

    fn property_message(prop: u32, value: &[u8]) -> Result<KVec<u8>> {
        let mut msg = KVec::with_capacity(8 + value.len(), GFP_KERNEL)?;
        msg.extend_from_slice(&0u32.to_le_bytes(), GFP_KERNEL)?;
        msg.extend_from_slice(&prop.to_le_bytes(), GFP_KERNEL)?;
        msg.extend_from_slice(value, GFP_KERNEL)?;
        Ok(msg)
    }

    /// Writes a property and returns the firmware's status.
    fn write(&self, prop: u32, value: &[u8]) -> Result<u32> {
        let msg = Self::property_message(prop, value)?;
        self.aop
            .epic_call(&self.service, SUBTYPE_SET_PROPERTY, &msg)
    }

    /// Direct reads back off after a failed start, so they log this at most
    /// once per `DIRECT_IDLE_MS`.
    fn refused(&self, prop: u32, status: u32) -> Error {
        dev_err!(
            self.dev,
            "property {} refused: status {:#x}\n",
            prop,
            status
        );
        EIO
    }

    fn set(&self, prop: u32, value: &[u8]) -> Result {
        match self.write(prop, value)? {
            0 => Ok(()),
            status => Err(self.refused(prop, status)),
        }
    }

    /// A rebind or a PM notification can forget the local flag while the
    /// firmware still holds calibration. Consult the controller first.
    fn calibrate(&self) -> Result {
        self.aop
            .calibrate_motion(&self.service, &mut || self.write_calibration())
    }

    fn write_calibration(&self) -> Result {
        let mut held = 0;
        for ((prop, _), packet) in CALIBRATION.iter().zip(self.packets.iter()) {
            let status = self
                .aop
                .epic_call(&self.service, SUBTYPE_SET_PROPERTY, packet)?;
            match cal_status(status) {
                CalStatus::Taken => {}
                CalStatus::Held => held += 1,
                CalStatus::Refused => return Err(self.refused(*prop, status)),
            }
        }
        if held > 0 {
            dev_dbg!(
                self.dev,
                "{} of {} calibration packets kept from an earlier start\n",
                held,
                CALIBRATION.len()
            );
        }
        Ok(())
    }

    /// The companion properties this service takes around the interval.
    fn companions(&self, writes: &'static [Write]) -> &'static [Write] {
        if self.protocol.companions {
            writes
        } else {
            &[]
        }
    }

    /// Starts the reports. A refused companion property leaves the service
    /// silent, so it fails the start like a refused interval; a failed start
    /// is undone (see start_or_undo()).
    fn start_reports(&self) -> Result {
        start_or_undo(
            self.companions(&START_COMPANIONS),
            (PROP_INTERVAL, self.protocol.interval_us),
            |(prop, value)| self.set(prop, &value.to_le_bytes()),
            || self.undo_start(),
        )
    }

    fn stop_reports(&self) -> Result {
        self.stop_companions();
        self.set(PROP_INTERVAL, &0u32.to_le_bytes())
    }

    /// Stops the reports after a failed start, best effort: the start's
    /// error is the one returned.
    fn undo_start(&self) {
        self.stop_companions();
        self.set_logged(PROP_INTERVAL, 0);
    }

    fn stop_companions(&self) {
        for &(prop, value) in self.companions(&STOP_COMPANIONS) {
            self.set_logged(prop, value);
        }
    }

    /// Writes a property on the way to a stop. Its status is only logged: a
    /// stop's zero interval, or a failed start's error, decides.
    fn set_logged(&self, prop: u32, value: u32) {
        match self.write(prop, &value.to_le_bytes()) {
            Ok(0) => {}
            Ok(status) => dev_dbg!(
                self.dev,
                "property {:#x} = {}: status {:#x}\n",
                prop,
                value,
                status
            ),
            Err(e) => dev_dbg!(self.dev, "property {:#x} = {}: {:?}\n", prop, value, e),
        }
    }

    /// Checks once at probe that the service accepts the calibration and the
    /// report interval, then leaves the reports off until someone reads them.
    fn probe_init(&self) -> Result {
        let mut s = self.stream.lock();
        self.calibrate()?;
        s.calibrated = true;
        self.start_reports()?;
        self.stop_reports()
    }

    /// Starts or stops the reports to match their users. The caller holds the
    /// stream lock.
    fn sync_locked(&self, s: &mut Stream<Instant<Monotonic>>) -> Result {
        match s.next_action() {
            SyncAction::Start { calibrate } => {
                if calibrate {
                    self.calibrate()?;
                    s.calibrated = true;
                }
                self.start_reports()?;
                s.active = true;
                Ok(())
            }
            SyncAction::Stop => {
                self.stop_reports()?;
                s.active = false;
                Ok(())
            }
            SyncAction::None => Ok(()),
        }
    }

    fn schedule_idle(self: &Arc<Self>, delay_ms: u32) {
        let _ =
            workqueue::system_dfl().enqueue_delayed(self.clone(), time::msecs_to_jiffies(delay_ms));
    }

    fn stop_idle_sync(self: &Arc<Self>, disable: bool) {
        // SAFETY: `idle_work` is initialized and pinned in this `Arc`. Both
        // helpers cancel pending work and join a running callback; the disable
        // variant also prevents any later requeue.
        let cancelled = unsafe {
            let work = Work::raw_get(DelayedWork::raw_as_work(ptr::addr_of!(self.idle_work)));
            let delayed = kernel::container_of!(work, bindings::delayed_work, work);
            if disable {
                bindings::disable_delayed_work_sync(delayed)
            } else {
                bindings::cancel_delayed_work_sync(delayed)
            }
        };
        if cancelled {
            // SAFETY: A cancelled pending callback owned exactly one `Arc`
            // transferred by `enqueue_delayed`.
            drop(unsafe { Arc::from_raw(Arc::as_ptr(self)) });
        }
    }

    fn set_buffer(&self, on: bool) -> Result {
        let mut s = self.stream.lock();
        s.buffer_on = on;
        if on {
            s.direct_until = None;
            s.failed_until = None;
        }
        let ret = self.sync_locked(&mut s);
        if on && ret.is_err() {
            // The IIO core does not call predisable after a failed enable.
            s.buffer_on = false;
        }
        ret
    }

    fn set_parked(self: &Arc<Self>, parked: bool, reset_cal: bool) -> Result {
        let ret = {
            let mut s = self.stream.lock();
            s.parked = parked;
            s.failed_until = None;
            if parked {
                s.direct_until = None;
            } else if reset_cal {
                s.calibrated = false;
                s.active = false;
            }
            self.sync_locked(&mut s)
        };
        if parked {
            self.stop_idle_sync(false);
        }
        ret
    }

    fn shutdown(self: &Arc<Self>) -> Result {
        let ret = {
            let mut s = self.stream.lock();
            s.parked = true;
            s.direct_until = None;
            s.failed_until = None;
            self.sync_locked(&mut s)
        };
        self.stop_idle_sync(true);
        ret
    }
}

impl WorkItem for Control {
    type Pointer = Arc<Control>;

    fn run(this: Arc<Control>) {
        let mut s = this.stream.lock();
        let Some(deadline) = s.direct_until else {
            return;
        };
        let remaining_ms = (deadline - Instant::<Monotonic>::now()).as_millis_ceil();
        match s.check_idle(remaining_ms) {
            IdleStep::Ignore => {}
            IdleStep::RearmMs(delay_ms) => this.schedule_idle(delay_ms),
            IdleStep::Expire => {
                if let Err(e) = this.sync_locked(&mut s) {
                    dev_warn!(this.dev, "reports not stopped after idle: {:?}\n", e);
                }
            }
        }
    }
}

/// The latest sample, read by the IIO callbacks.
#[derive(Clone, Copy, Default)]
struct Sample {
    xyz: [i32; 3],
    valid: bool,
}

/// One buffer scan: X, Y and Z, then the timestamp at the next 8-byte
/// boundary, where the IIO core expects it.
#[repr(C, align(8))]
struct Scan {
    xyz: [i32; 3],
    pad: u32,
    timestamp: i64,
}

/// The state shared by the report listener and the IIO device.
#[pin_data]
struct State {
    kind: &'static Kind,
    /// The IIO device, which outlives the report listener.
    iio: IioPtr,
    control: Arc<Control>,
    #[pin]
    sample: SpinLock<Sample>,
}

impl State {
    /// Returns the latest sample. Without a buffer the reports are started on
    /// demand and kept running until direct reads go quiet for
    /// `DIRECT_IDLE_MS`. A failed start is not tried again for as long; reads
    /// in between return its error.
    fn read_now(&self) -> Result<[i32; 3]> {
        let mut s = self.control.stream.lock();
        if s.parked {
            return Err(EBUSY);
        }
        if let Some((until, _)) = s.failed_until {
            let remaining_ms = (until - Instant::<Monotonic>::now()).as_millis_ceil();
            if let Some(e) = s.check_backoff(remaining_ms) {
                return Err(e);
            }
        }
        let started = !s.active;
        if started {
            // A sample from an earlier start may be stale.
            self.sample.lock().valid = false;
        }
        if !s.buffer_on {
            s.direct_until = Some(Instant::<Monotonic>::now() + Delta::from_millis(DIRECT_IDLE_MS));
        }
        if let Err(e) = self.control.sync_locked(&mut s) {
            s.direct_until = None;
            // Polling readers must not repeat a failing start at their rate.
            let until = Instant::<Monotonic>::now() + Delta::from_millis(DIRECT_IDLE_MS);
            s.failed_until = Some((until, e));
            return Err(e);
        }
        if started {
            let mut waited = 0;
            while waited < FIRST_SAMPLE_MS && !self.sample.lock().valid {
                fsleep(Delta::from_millis(FIRST_SAMPLE_POLL_MS));
                waited += FIRST_SAMPLE_POLL_MS;
            }
            if !s.buffer_on {
                s.direct_until =
                    Some(Instant::<Monotonic>::now() + Delta::from_millis(DIRECT_IDLE_MS));
            }
        }
        if !s.buffer_on {
            self.control.schedule_idle(DIRECT_IDLE_MS as u32);
        }
        let sample = *self.sample.lock();
        if sample.valid {
            Ok(sample.xyz)
        } else {
            Err(ENODATA)
        }
    }
}

struct IioPtr(*mut bindings::iio_dev);

// SAFETY: The IIO device may be used from any thread; the functions this
// driver calls on it from the listener are safe from any context.
unsafe impl Send for IioPtr {}
// SAFETY: See above.
unsafe impl Sync for IioPtr {}

impl FakehidListener for State {
    fn process_fakehid_report(&self, data: &[u8]) -> Result<()> {
        let xyz = decode(data).ok_or(EMSGSIZE)?;
        *self.sample.lock() = Sample { xyz, valid: true };
        // SAFETY: The listener is removed before the IIO device is freed.
        let timestamp = unsafe { bindings::iio_get_time_ns(self.iio.0) };
        let scan = Scan {
            xyz,
            pad: 0,
            timestamp,
        };
        // SAFETY: As above; `scan` holds the full scan of all three axes,
        // which is the only scan mask the device offers, followed by the
        // timestamp. The core copies what the enabled buffers take.
        unsafe { bindings::iio_push_to_buffers(self.iio.0, ptr::from_ref(&scan).cast()) };
        Ok(())
    }
}

/// The threaded half of the poll function.
///
/// The trigger never fires, so this never runs; it exists because the IRQ
/// core rejects a oneshot poll function without a threaded handler.
///
/// # Safety
///
/// The IIO core calls it with the device's `iio_poll_func`.
unsafe extern "C" fn motion_trigger_handler(
    _irq: core::ffi::c_int,
    p: *mut core::ffi::c_void,
) -> bindings::irqreturn_t {
    let pf = p.cast::<bindings::iio_poll_func>();
    // SAFETY: `p` is the poll function of a registered device that has a
    // current trigger while its buffer runs.
    unsafe { bindings::iio_trigger_notify_done((*(*pf).indio_dev).trig) };
    bindings::irqreturn_IRQ_HANDLED as bindings::irqreturn_t
}

/// The only scan the device offers: X, Y and Z.
static SCAN_MASKS: [usize; 2] = [0b111, 0];

/// The `read_raw` callback of both devices.
///
/// # Safety
///
/// The IIO core calls it with a device registered by [`MotionIio`], one of its
/// channels and valid result pointers.
unsafe extern "C" fn motion_read_raw(
    indio_dev: *mut bindings::iio_dev,
    chan: *const bindings::iio_chan_spec,
    val: *mut i32,
    val2: *mut i32,
    mask: isize,
) -> i32 {
    // SAFETY: The IIO core calls this with the device `MotionIio::new()`
    // registered, whose private data is the `Arc` stored there.
    let state = unsafe { Arc::<State>::borrow((*indio_dev).priv_.cast()) };
    // SAFETY: `chan` is one of the registered channels.
    let axis = unsafe { (*chan).address };
    let (int, frac, ret) = if mask == bindings::BINDINGS_IIO_CHAN_INFO_RAW as isize {
        let xyz = match state.read_now() {
            Ok(xyz) => xyz,
            Err(e) => return e.to_errno(),
        };
        let Some(&count) = xyz.get(axis) else {
            return EINVAL.to_errno();
        };
        (count, 0, bindings::IIO_VAL_INT)
    } else if mask == bindings::BINDINGS_IIO_CHAN_INFO_SCALE as isize {
        (0, state.kind.scale_nano, bindings::IIO_VAL_INT_PLUS_NANO)
    } else if mask == bindings::BINDINGS_IIO_CHAN_INFO_SAMP_FREQ as isize {
        (state.kind.rate_hz(), 0, bindings::IIO_VAL_INT)
    } else {
        return EINVAL.to_errno();
    };
    // SAFETY: `val` and `val2` point to the caller's result variables.
    unsafe {
        *val = int;
        *val2 = frac;
    }
    ret as i32
}

/// Starts the reports for an enabled buffer.
///
/// # Safety
///
/// The IIO core calls it with a device registered by [`MotionIio`].
unsafe extern "C" fn buffer_postenable(indio_dev: *mut bindings::iio_dev) -> c_int {
    // SAFETY: The private data is the `Arc<State>` stored by `MotionIio::new()`.
    let state = unsafe { Arc::<State>::borrow((*indio_dev).priv_.cast()) };
    match state.control.set_buffer(true) {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

/// Stops the reports when the buffer is disabled.
///
/// # Safety
///
/// As [`buffer_postenable`].
unsafe extern "C" fn buffer_predisable(indio_dev: *mut bindings::iio_dev) -> c_int {
    // SAFETY: As in `buffer_postenable()`.
    let state = unsafe { Arc::<State>::borrow((*indio_dev).priv_.cast()) };
    match state.control.set_buffer(false) {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

static BUFFER_OPS: bindings::iio_buffer_setup_ops = bindings::iio_buffer_setup_ops {
    preenable: None,
    postenable: Some(buffer_postenable),
    predisable: Some(buffer_predisable),
    postdisable: None,
    validate_scan_mask: None,
};

fn axis_channel(chan_type: u32, modifier: u32, index: i32) -> bindings::iio_chan_spec {
    let mut chan = bindings::iio_chan_spec {
        type_: chan_type,
        channel2: modifier as i32,
        address: index as usize,
        scan_index: index,
        __bindgen_anon_1: bindings::iio_chan_spec__bindgen_ty_1 {
            scan_type: bindings::iio_scan_type {
                __bindgen_anon_1: bindings::iio_scan_type__bindgen_ty_1 { sign: b's' },
                realbits: 32,
                storagebits: 32,
                ..Default::default()
            },
        },
        info_mask_separate: 1usize << bindings::BINDINGS_IIO_CHAN_INFO_RAW,
        info_mask_shared_by_type: (1usize << bindings::BINDINGS_IIO_CHAN_INFO_SCALE)
            | (1usize << bindings::BINDINGS_IIO_CHAN_INFO_SAMP_FREQ),
        ..Default::default()
    };
    chan.set_modified(1);
    chan
}

fn timestamp_channel(index: i32) -> bindings::iio_chan_spec {
    bindings::iio_chan_spec {
        type_: bindings::BINDINGS_IIO_TIMESTAMP,
        channel: -1,
        scan_index: index,
        __bindgen_anon_1: bindings::iio_chan_spec__bindgen_ty_1 {
            scan_type: bindings::iio_scan_type {
                __bindgen_anon_1: bindings::iio_scan_type__bindgen_ty_1 { sign: b's' },
                realbits: 64,
                storagebits: 64,
                ..Default::default()
            },
        },
        ..Default::default()
    }
}

struct Spec {
    channels: [bindings::iio_chan_spec; 4],
    info: bindings::iio_info,
    _p: PhantomPinned,
}

/// Owns the IIO device and what it points to.
///
/// It is handed to the platform device's resources right after the
/// allocation. Those are released in reverse order, so the IIO device is
/// freed after the trigger and the triggered buffer, whose release still
/// uses it, and after the driver's own data is gone.
struct IioAlloc {
    dev: *mut bindings::iio_dev,
    _spec: Pin<KBox<Spec>>,
}

impl Drop for IioAlloc {
    fn drop(&mut self) {
        // SAFETY: `self.dev` was allocated in `MotionIio::new()` with an
        // `Arc<State>` as its private data. `MotionIio` has unregistered it
        // and the resources registered after this one are released, so
        // nothing uses either after this.
        unsafe {
            drop(Arc::<State>::from_foreign((*self.dev).priv_.cast()));
            bindings::iio_device_free(self.dev);
        }
    }
}

// SAFETY: The IIO device may be freed from any thread, and the channel
// table is only read.
unsafe impl Send for IioAlloc {}

/// The IIO device of a service, with its buffer.
///
/// The device itself belongs to the platform device's resources, which are
/// released after the driver's data; this only takes it out of view again.
struct MotionIio {
    dev: *mut bindings::iio_dev,
    registered: bool,
}

impl MotionIio {
    /// Allocates the device and its buffer; [`MotionIio::register`] makes it
    /// visible.
    fn new(
        dev: &device::Device<Bound>,
        kind: &'static Kind,
        control: Arc<Control>,
    ) -> Result<(Self, Arc<State>)> {
        let spec = KBox::pin(
            Spec {
                channels: [
                    axis_channel(kind.chan_type, bindings::BINDINGS_IIO_MOD_X, 0),
                    axis_channel(kind.chan_type, bindings::BINDINGS_IIO_MOD_Y, 1),
                    axis_channel(kind.chan_type, bindings::BINDINGS_IIO_MOD_Z, 2),
                    timestamp_channel(3),
                ],
                info: bindings::iio_info {
                    read_raw: Some(motion_read_raw),
                    // The buffer fills from the AOP's reports, not from a
                    // trigger, so only the device's own trigger fits it.
                    validate_trigger: Some(bindings::iio_validate_own_trigger),
                    ..Default::default()
                },
                _p: PhantomPinned,
            },
            GFP_KERNEL,
        )?;
        // SAFETY: `dev` is a valid device.
        let indio_dev = unsafe { bindings::iio_device_alloc(dev.as_raw(), 0) };
        if indio_dev.is_null() {
            return Err(ENOMEM);
        }
        let state = match Arc::pin_init(
            pin_init!(State {
                kind,
                iio: IioPtr(indio_dev),
                control,
                sample <- new_spinlock!(Sample::default()),
            }),
            GFP_KERNEL,
        ) {
            Ok(state) => state,
            Err(e) => {
                // SAFETY: Allocated above and not registered.
                unsafe { bindings::iio_device_free(indio_dev) };
                return Err(e);
            }
        };
        // SAFETY: `indio_dev` was allocated above and is not registered yet;
        // `spec` is pinned and lives as long as the device.
        unsafe {
            (*indio_dev).priv_ = state.clone().into_foreign().cast();
            (*indio_dev).name = kind.name.as_char_ptr();
            (*indio_dev).channels = spec.channels.as_ptr();
            (*indio_dev).num_channels = spec.channels.len() as i32;
            (*indio_dev).info = &spec.info;
            (*indio_dev).modes = bindings::INDIO_DIRECT_MODE as i32;
            (*indio_dev).available_scan_masks = SCAN_MASKS.as_ptr();
        }
        // From here the device, its private data and `spec` are freed with
        // the resources of `dev`, also if this fails. It has to come before
        // the trigger and the buffer: resources are released in reverse
        // order, and the release of those two uses the IIO device.
        devres::register(
            dev,
            IioAlloc {
                dev: indio_dev,
                _spec: spec,
            },
            GFP_KERNEL,
        )?;
        let this = Self {
            dev: indio_dev,
            registered: false,
        };
        // The buffer fills as the AOP reports, so the trigger never fires.
        // It exists because userspace finds a buffered sensor through its
        // trigger: iio-sensor-proxy looks for "<name>-dev<id>" and does not
        // use a buffer without one.
        // SAFETY: `dev` is valid and `indio_dev` is allocated; the format
        // takes the device name and its id, both valid here.
        let module = kernel::module::this_module::<crate::LocalModule>();
        let trig = unsafe {
            bindings::__devm_iio_trigger_alloc(
                dev.as_raw(),
                module.as_ptr(),
                c"%s-dev%d".as_char_ptr(),
                kind.name.as_char_ptr(),
                bindings::iio_device_id(indio_dev),
            )
        };
        if trig.is_null() {
            return Err(ENOMEM);
        }
        // SAFETY: `trig` was allocated above; it is unregistered with the
        // platform device's resources, before the IIO device is freed. The
        // IIO device holds its own reference to it until then.
        let ret = unsafe { bindings::devm_iio_trigger_register(dev.as_raw(), trig) };
        if ret < 0 {
            return Err(Error::from_errno(ret));
        }
        // SAFETY: `indio_dev` is not registered yet; the reference taken
        // here is dropped when the IIO device is released.
        unsafe { (*indio_dev).trig = bindings::iio_trigger_get(trig) };
        // SAFETY: Both devices are valid. The buffer is released with the
        // platform device's resources, before the IIO device, which that
        // release reads the buffer and the poll function from. The poll
        // function only stamps the time and completes the trigger; the
        // report listener pushes the scans. The setup ops start the reports
        // for the buffer.
        let ret = unsafe {
            bindings::devm_iio_triggered_buffer_setup_ext(
                dev.as_raw(),
                indio_dev,
                Some(bindings::iio_pollfunc_store_time),
                Some(motion_trigger_handler),
                bindings::iio_buffer_direction_IIO_BUFFER_DIRECTION_IN,
                &BUFFER_OPS,
                ptr::null_mut(),
            )
        };
        if ret < 0 {
            return Err(Error::from_errno(ret));
        }
        Ok((this, state))
    }

    fn register(&mut self) -> Result {
        let module = kernel::module::this_module::<crate::LocalModule>();
        // SAFETY: `self.dev` is a fully set up, unregistered IIO device.
        let ret = unsafe { bindings::__iio_device_register(self.dev, module.as_ptr()) };
        if ret < 0 {
            return Err(Error::from_errno(ret));
        }
        self.registered = true;
        Ok(())
    }
}

impl Drop for MotionIio {
    fn drop(&mut self) {
        if self.registered {
            // SAFETY: `self.dev` was registered by `register()`. It is
            // freed with the platform device's resources, which outlive
            // this.
            unsafe { bindings::iio_device_unregister(self.dev) };
        }
    }
}

// SAFETY: The IIO core serializes registration and removal internally.
unsafe impl Send for MotionIio {}
// SAFETY: See above; `MotionIio` has no methods taking `&self`.
unsafe impl Sync for MotionIio {}

/// Stops the buffer's reports around system sleep, so that the AOP does not
/// wake the application processor 50 times a second, and starts them again
/// after if a buffer still wants them.
#[repr(C)]
struct PmHook {
    /// First, so that the callback finds the hook from it.
    nb: Opaque<bindings::notifier_block>,
    control: Arc<Control>,
    registered: Atomic<bool>,
}

/// The PM notifier callback.
///
/// # Safety
///
/// `nb` is the notifier block of a registered [`PmHook`].
unsafe extern "C" fn pm_event(
    nb: *mut bindings::notifier_block,
    action: usize,
    _data: *mut c_void,
) -> c_int {
    // SAFETY: `nb` is the first field of a registered `PmHook`.
    let hook = unsafe { &*nb.cast::<PmHook>() };
    let ret = match action as u32 {
        bindings::PM_SUSPEND_PREPARE
        | bindings::PM_HIBERNATION_PREPARE
        | bindings::PM_RESTORE_PREPARE => hook.control.set_parked(true, false),
        // A firmware sleep invalidates the local shortcut. The controller
        // still remembers the packets across a retained firmware session.
        bindings::PM_POST_SUSPEND => {
            // SAFETY: Reads the PM core's sleep-transition flag, which stays
            // set until the next suspend entry.
            let fw_sleep = unsafe { bindings::pm_suspend_via_firmware() };
            hook.control.set_parked(false, fw_sleep)
        }
        bindings::PM_POST_HIBERNATION | bindings::PM_POST_RESTORE => {
            hook.control.set_parked(false, true)
        }
        _ => return bindings::NOTIFY_DONE as c_int,
    };
    if let Err(e) = ret {
        dev_warn!(
            hook.control.dev,
            "reports not switched for sleep: {:?}\n",
            e
        );
    }
    bindings::NOTIFY_OK as c_int
}

/// # Safety
///
/// `nb` stays valid and pinned until [`pm_unregister`] is called on it.
#[cfg(CONFIG_PM_SLEEP)]
unsafe fn pm_register(nb: *mut bindings::notifier_block) -> c_int {
    // SAFETY: By the caller's contract.
    unsafe { bindings::register_pm_notifier(nb) }
}

/// # Safety
///
/// `nb` was registered by [`pm_register`].
#[cfg(CONFIG_PM_SLEEP)]
unsafe fn pm_unregister(nb: *mut bindings::notifier_block) {
    // SAFETY: By the caller's contract.
    unsafe { bindings::unregister_pm_notifier(nb) };
}

/// Without system sleep there is nothing to switch.
///
/// # Safety
///
/// None; the signature matches the one with system sleep.
#[cfg(not(CONFIG_PM_SLEEP))]
unsafe fn pm_register(_nb: *mut bindings::notifier_block) -> c_int {
    0
}

/// # Safety
///
/// None; the signature matches the one with system sleep.
#[cfg(not(CONFIG_PM_SLEEP))]
unsafe fn pm_unregister(_nb: *mut bindings::notifier_block) {}

// SAFETY: The notifier block is only touched by the PM core, which
// serializes registration, removal and the callbacks itself.
unsafe impl Send for PmHook {}
// SAFETY: See above; the other fields are `Sync`.
unsafe impl Sync for PmHook {}

impl PmHook {
    fn new(control: Arc<Control>) -> Result<Pin<KBox<Self>>> {
        let hook = KBox::pin(
            Self {
                nb: Opaque::new(bindings::notifier_block {
                    notifier_call: Some(pm_event),
                    next: ptr::null_mut(),
                    priority: 0,
                }),
                control,
                registered: Atomic::new(false),
            },
            GFP_KERNEL,
        )?;
        // SAFETY: The block is pinned inside the hook, which unregisters it
        // before it goes.
        let ret = unsafe { pm_register(hook.nb.get()) };
        if ret < 0 {
            return Err(Error::from_errno(ret));
        }
        hook.registered.store(true, Relaxed);
        Ok(hook)
    }

    /// Returns once no callback is running any more; repeated calls do
    /// nothing.
    fn unregister(&self) {
        if self.registered.xchg(false, Relaxed) {
            // SAFETY: `nb` was registered by `new()`.
            unsafe { pm_unregister(self.nb.get()) };
        }
    }
}

impl Drop for PmHook {
    fn drop(&mut self) {
        self.unregister();
    }
}

struct IIOAopMotionDriver {
    /// Fields are declared in teardown order: sleep handling first, then the
    /// subscription, which ends before the IIO device goes.
    pm: Pin<KBox<PmHook>>,
    listener: FakehidRegistration,
    control: Arc<Control>,
    _iio: MotionIio,
}

kernel::of_device_table!(
    OF_TABLE,
    &'static Kind,
    [
        (
            of::DeviceId::new(c_str!("apple,t6050-aop-accel")),
            &ACCEL_T8142
        ),
        (
            of::DeviceId::new(c_str!("apple,t6050-aop-gyro")),
            &GYRO_T8142
        ),
        (
            of::DeviceId::new(c_str!("apple,t8142-aop-accel")),
            &ACCEL_T8142
        ),
        (
            of::DeviceId::new(c_str!("apple,t8142-aop-gyro")),
            &GYRO_T8142
        ),
        (of::DeviceId::new(c_str!("apple,aop-accel")), &ACCEL),
        (of::DeviceId::new(c_str!("apple,aop-gyro")), &GYRO),
    ]
);

impl platform::Driver for IIOAopMotionDriver {
    type IdInfo = &'static Kind;
    type Data<'bound> = IIOAopMotionDriver;

    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);

    fn probe<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        let kind = *info.ok_or(ENODEV)?;
        let dev = pdev.as_ref();
        // SAFETY: This driver binds only to the service devices the AOP core
        // registers, and `pdev` is being probed.
        let aop = unsafe { <dyn AOP>::from_child(dev) }?;
        // SAFETY: `dev` is a valid device; the AOP core attached its service
        // record as the platform data of every service device it registers.
        let service = unsafe { (*dev.as_raw()).platform_data.cast::<EPICService>() };
        if service.is_null() {
            return Err(ENODEV);
        }
        // SAFETY: The record lives as long as the device it is attached to.
        let service = unsafe { *service };

        let control = Control::new(dev, aop.clone(), service, kind.protocol)?;
        let (mut iio, state) = MotionIio::new(dev, kind, control.clone())?;
        let listener = FakehidRegistration::new(aop, service, state)?;
        let pm = PmHook::new(control.clone())?;
        // Check once that the service takes the calibration and the interval,
        // then leave the reports off until someone reads them.
        control.probe_init()?;
        if let Err(e) = iio.register() {
            pm.unregister();
            let _ = control.shutdown();
            return Err(e);
        }
        Ok(IIOAopMotionDriver {
            pm,
            listener,
            control,
            _iio: iio,
        })
    }

    fn unbind(_dev: &platform::Device<Core<'_>>, this: Pin<&Self>) {
        this.pm.unregister();
        let _ = this.control.shutdown();
        this.listener.unregister();
    }
}

module_platform_driver! {
    type: IIOAopMotionDriver,
    name: "iio_aop_motion",
    description: "AOP accelerometer and gyroscope driver",
    license: "Dual MIT/GPL",
    alias: ["platform:iio_aop_motion"],
}

#[kunit_tests(iio_aop_motion)]
mod tests {
    use super::*;
    use kernel::{
        faux,
        soc::apple::aop::{ReportListener, SourceRing},
    };

    /// Stands in for the AOP core. The private data of the IIO device holds
    /// the last reference to it once the test has dropped its own, so it
    /// goes when that private data is freed, and notes that in `gone`.
    struct FakeAop {
        gone: Arc<Atomic<bool>>,
    }

    impl Drop for FakeAop {
        fn drop(&mut self) {
            self.gone.store(true, Relaxed);
        }
    }

    impl AOP for FakeAop {
        fn calibrate_motion(
            &self,
            _svc: &EPICService,
            write: &mut dyn FnMut() -> Result,
        ) -> Result {
            write()
        }
        fn epic_call(&self, _svc: &EPICService, _subtype: u16, _msg: &[u8]) -> Result<u32> {
            Ok(0)
        }
        fn epic_call_ret(
            &self,
            _svc: &EPICService,
            _subtype: u16,
            _msg: &[u8],
            _ret_len: usize,
        ) -> Result<(u32, KVec<u8>)> {
            Err(ENODEV)
        }
        fn add_fakehid_listener(
            &self,
            _svc: EPICService,
            _listener: Arc<dyn FakehidListener>,
        ) -> Result<()> {
            Err(ENODEV)
        }
        fn remove_fakehid_listener(&self, _svc: &EPICService) -> bool {
            false
        }
        fn add_report_listener(
            &self,
            _svc: EPICService,
            _subtype: u16,
            _listener: Arc<dyn ReportListener>,
        ) -> Result<()> {
            Err(ENODEV)
        }
        fn remove_report_listener(&self, _svc: &EPICService, _subtype: u16) -> bool {
            false
        }
        fn source_ring(
            &self,
            _dev: &device::Device<Bound>,
            _size: usize,
        ) -> Result<Arc<SourceRing>> {
            Err(ENODEV)
        }
        fn bound_ring(
            &self,
            _dev: &device::Device<Bound>,
            _size: usize,
            _bind: &mut dyn FnMut(u64, u64) -> Result<()>,
        ) -> Result<Arc<SourceRing>> {
            Err(ENODEV)
        }
        fn remove(&self) {}
    }

    /// A device resource registered after the IIO device is set up, so that
    /// it is released first: it notes whether the IIO device's private data
    /// was already freed when the release of the resources began.
    struct ReleaseStart {
        gone: Arc<Atomic<bool>>,
        ran: Arc<Atomic<bool>>,
        gone_before: Arc<Atomic<bool>>,
    }

    impl Drop for ReleaseStart {
        fn drop(&mut self) {
            self.gone_before.store(self.gone.load(Relaxed), Relaxed);
            self.ran.store(true, Relaxed);
        }
    }

    /// The IIO device and its private data stay until the resources of the
    /// parent device, among them the triggered buffer and the trigger, are
    /// released; dropping `MotionIio`, as a failed probe and an unbind do
    /// before that release, does not free them.
    #[test]
    fn iio_device_is_freed_with_the_device_resources() -> Result {
        let gone = Arc::new(Atomic::new(false), GFP_KERNEL)?;
        let ran = Arc::new(Atomic::new(false), GFP_KERNEL)?;
        let gone_before = Arc::new(Atomic::new(false), GFP_KERNEL)?;

        let reg = faux::Registration::new(c"iio-aop-motion-kunit", None)?;
        let fdev: &faux::Device<Bound> = reg.as_ref();
        let dev: &device::Device<Bound> = fdev.as_ref();
        let plain: &device::Device = dev;
        let aop: Arc<dyn AOP> = Arc::new(FakeAop { gone: gone.clone() }, GFP_KERNEL)?;
        let control = Arc::pin_init(
            pin_init!(Control {
                dev: plain.into(),
                aop,
                service: EPICService {
                    channel: 0,
                    endpoint: 0,
                },
                packets: [KVec::new(), KVec::new(), KVec::new()],
                protocol: ACCEL.protocol,
                stream <- new_mutex!(Stream::new()),
                idle_work <- new_delayed_work!("Control::idle_work"),
            }),
            GFP_KERNEL,
        )?;
        let (iio, state) = MotionIio::new(dev, &ACCEL, control.clone())?;
        // The test's own reference keeps the memory of the IIO device valid
        // whoever drops the allocation's reference, and whenever.
        let indio_dev = iio.dev;
        // SAFETY: `indio_dev` was just allocated and is live.
        unsafe { bindings::get_device(&raw mut (*indio_dev).dev) };
        let started = devres::register(
            dev,
            ReleaseStart {
                gone: gone.clone(),
                ran: ran.clone(),
                gone_before: gone_before.clone(),
            },
            GFP_KERNEL,
        );

        drop(state);
        drop(control);
        drop(iio);
        let gone_after_drop = gone.load(Relaxed);
        // Unbinds the device, which releases its resources.
        drop(reg);
        let gone_after_release = gone.load(Relaxed);
        // SAFETY: Drops the reference taken above.
        unsafe { bindings::put_device(&raw mut (*indio_dev).dev) };

        started?;
        assert!(!gone_after_drop);
        assert!(ran.load(Relaxed));
        assert!(!gone_before.load(Relaxed));
        assert!(gone_after_release);
        Ok(())
    }
}
