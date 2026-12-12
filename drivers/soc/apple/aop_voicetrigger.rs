// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! The AOP's voice trigger: a wake-word detector that runs on the always-on processor.
//!
//! The firmware announces it as the `aop-voicetrigger` service. Given a detection model, it
//! listens on the low-power microphone input and reports each detection; the host gets no audio,
//! only the report. This driver exposes it as `/dev/aop-voicetrigger`:
//!
//! - a write() of a whole model starts listening with it, and replaces the model if it already
//!   listens;
//! - read() returns one [`Event`] per detection, blocking until there is one;
//! - closing the last file stops listening.
//!
//! One process opens it at a time. While it listens, the device is a wake source: with its
//! `power/wakeup` enabled (the default), each detection is a wakeup event and the AOP keeps
//! listening through suspend-to-idle. See Documentation/ABI/testing/dev-aop-voicetrigger.
//!
//! The protocol, as the firmware speaks it on J414s (T6020) and as the host side of macOS 13.5
//! drives it (traced under the hypervisor):
//!
//! - The engine's state is a FourCC, read as property [`PROP_STATE`]: [`STATE_READY`] (no model),
//!   [`STATE_CONFIGURED`] and [`STATE_RUNNING`]. No report announces a change, so the host reads
//!   it until the state it waits for.
//! - [`SUBTYPE_CONFIGURE`], an EPIC command, hands the engine the model in a buffer it reads by
//!   address ([`ConfigureArgs`]); [`SUBTYPE_START`] starts it, [`SUBTYPE_RESET`] stops it and
//!   leaves it configured.
//! - The engine hears nothing until the audio service powers its input, the device
//!   [`AUDIO_DEV_VT_INPUT`] (distinct from the `'lpai'` capture PCM), as macOS does right after
//!   the start.
//! - Each detection sends a [`SUBTYPE_TRIGGER`] report ([`TriggerReport`]). The firmware sends a
//!   second report for a detection, with the same start sample, when the next one begins; only
//!   the first becomes an event.

use core::mem::{offset_of, size_of};
use kernel::{
    bindings, c_str,
    device::{Core, Device},
    dma::Coherent,
    error::to_result,
    fs::{file::flags::O_NONBLOCK, File, Kiocb},
    iov::{IovIterDest, IovIterSource},
    miscdevice::{MiscDevice, MiscDeviceOptions, MiscDeviceRegistration},
    module_platform_driver, new_mutex, new_poll_condvar, new_spinlock, new_work, platform,
    prelude::*,
    soc::apple::aop::{from_fourcc, EPICService, ReportListener, AOP},
    sync::{
        aref::ARef,
        atomic::{Acquire, Atomic, Relaxed, Release},
        poll::{PollCondVar, PollTable},
        Arc, Mutex, SpinLock,
    },
    time::{delay::fsleep, Delta, Instant, Monotonic},
    transmute::AsBytes,
    workqueue::{OwnedQueue, Work, WorkItem},
};

/// EPIC call: reads a property of the service; its argument is `{0, property}`.
const SUBTYPE_GET_PROPERTY: u16 = 0xa;
/// The engine's state, a FourCC.
const PROP_STATE: u32 = 1;
const STATE_CONFIGURED: u32 = from_fourcc(b"cnfg");
const STATE_RUNNING: u32 = from_fourcc(b"runn");
/// The state before the first configure; listed for the log.
const STATE_READY: u32 = from_fourcc(b"redy");

/// EPIC command: hands the engine a model ([`ConfigureArgs`]).
const SUBTYPE_CONFIGURE: u16 = 0x22;
/// EPIC call: starts the configured engine.
const SUBTYPE_START: u16 = 0x23;
/// EPIC call: stops the engine; it stays configured.
const SUBTYPE_RESET: u16 = 0x24;
/// Room for the replies to configure, start and reset (the start's is 228 bytes on T6020).
const REPLY_LEN: usize = 256;
/// The report of a detection.
const SUBTYPE_TRIGGER: u16 = 0xc5;

/// The buffer the engine is configured with. The engine builds its state in the same buffer:
/// with only the model's bytes it refuses the model (`kIOReturnNoResources`). macOS hands it
/// this size.
const MODEL_BUFFER_SIZE: usize = 0xa000;

/// How long the engine takes to reach a state, at most; it takes under 100 ms on T6020.
const STATE_WAIT_MS: i64 = 2000;
const STATE_POLL_MS: i64 = 20;

/// The audio service's wrapped call (EPIC subtype), and its call type that sets a device property.
const AUDIO_SUBTYPE_WRAPPED_CALL: u16 = 0x20;
const AUDIO_CALLTYPE_SET_PROP: u32 = 0xc300_0005;
/// The audio service's device that is the voice trigger's input.
const AUDIO_DEV_VT_INPUT: u32 = from_fourcc(b"lai ");
/// The device property that sets its power state.
const AUDIO_PROP_POWER_STATE: u32 = 202;
const AUDIO_POWER_RUNNING: u32 = from_fourcc(b"runn");
const AUDIO_POWER_OFF: u32 = from_fourcc(b"idle");

/// A detection is reported when the engine has heard the phrase out; a report about a detection
/// older than this is the late second report of one (see the module documentation).
const NEW_TRIGGER_MAX_AGE_SAMPLES: u64 = 2 * 16000;

/// Detections kept for read(); the oldest goes first when it fills.
const EVENT_QUEUE_LEN: usize = 16;

/// The arguments of [`SUBTYPE_CONFIGURE`]: the transfer the engine makes. It reads the model at
/// `tx_addr`; nothing goes the other way.
#[repr(C, packed)]
#[derive(Default)]
struct ConfigureArgs {
    retcode: u32,
    rx_addr: u64,
    tx_addr: u64,
    rx_len: u32,
    tx_len: u32,
}

// SAFETY: plain integers, no padding (packed).
unsafe impl AsBytes for ConfigureArgs {}

/// The command header announces the arguments after `retcode`.
const CONFIGURE_INLINE_LEN: u32 = (size_of::<ConfigureArgs>() - size_of::<u32>()) as u32;

/// The audio service's request that sets [`AUDIO_PROP_POWER_STATE`] of [`AUDIO_DEV_VT_INPUT`]. The
/// layout is the audio service's set-property call with its power request (as in the `aop_lpai`
/// driver): the device, a request sequence, the request time in the AOP's 24 MHz timebase, the
/// target state and the parameter (1 for an input).
#[repr(C, packed)]
#[derive(Default)]
struct InputPowerRequest {
    _zero0: u32,
    target: u32,
    calltype: u32,
    _zero1: [u32; 5],
    len: u32,
    _zero2: u32,
    dev_id: u32,
    prop: u32,
    len2: u32,
    // The power setting.
    set_dev_id: u32,
    sequence: u32,
    timestamp: u64,
    _zero3: u32,
    state: u32,
    param: u32,
    _zero4: [u32; 5],
}

// SAFETY: plain integers, no padding (packed).
unsafe impl AsBytes for InputPowerRequest {}

/// The power setting's length, from `set_dev_id` on.
const POWER_SETTING_LEN: u32 =
    (size_of::<InputPowerRequest>() - offset_of!(InputPowerRequest, set_dev_id)) as u32;
/// The call's length as the audio service counts it: the setting and the 48 bytes before it from
/// `len` on.
const POWER_CALL_LEN: u32 = POWER_SETTING_LEN + 0x30;

impl InputPowerRequest {
    fn new(state: u32, sequence: u32) -> Self {
        Self {
            target: u32::MAX,
            calltype: AUDIO_CALLTYPE_SET_PROP,
            len: POWER_CALL_LEN,
            dev_id: AUDIO_DEV_VT_INPUT,
            prop: AUDIO_PROP_POWER_STATE,
            len2: POWER_SETTING_LEN,
            set_dev_id: AUDIO_DEV_VT_INPUT,
            sequence,
            timestamp: aop_timestamp(),
            state,
            param: POWER_PARAM_INPUT,
            ..Default::default()
        }
    }
}

/// The power request's parameter for an input device.
const POWER_PARAM_INPUT: u32 = 1;
/// The AOP's timebase.
const AOP_TIMEBASE_HZ: u64 = 24_000_000;

/// Now, in the AOP's timebase.
fn aop_timestamp() -> u64 {
    // SAFETY: both helpers read the architected timer and take no arguments.
    let (counter, rate) = unsafe {
        (
            bindings::arch_timer_counter(),
            u64::from(bindings::arch_timer_rate()),
        )
    };
    if rate == 0 {
        return 0;
    }
    // In two parts, so that nothing overflows: the rate fits in 32 bits.
    let seconds = counter / rate;
    let remainder = (counter % rate) * AOP_TIMEBASE_HZ / rate;
    seconds
        .wrapping_mul(AOP_TIMEBASE_HZ)
        .wrapping_add(remainder)
}

/// Whether a request that failed with `e` may still have reached the firmware: EAGAIN (the AOP
/// is sleeping) and ENOMEM come before the request is in the AOP's ring, any other may come after.
fn may_have_reached(e: Error) -> bool {
    e != EAGAIN && e != ENOMEM
}

/// The fields of a [`SUBTYPE_TRIGGER`] report this driver reads (little endian).
struct TriggerReport;

impl TriggerReport {
    /// The trigger time, in microseconds of the AOP's clock (u64).
    const TIME_US: usize = 0;
    /// The first sample of the phrase, in the engine's 16 kHz input count (u64).
    const START_SAMPLE: usize = 8;
    /// Samples since the trigger (u64).
    const AGE_SAMPLES: usize = 16;
    /// The engine's score, an IEEE 754 single.
    const SCORE: usize = 40;
    const LEN: usize = 44;
}

fn le_u32(data: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([data[off], data[off + 1], data[off + 2], data[off + 3]])
}

fn le_u64(data: &[u8], off: usize) -> u64 {
    u64::from(le_u32(data, off)) | (u64::from(le_u32(data, off + 4)) << 32)
}

/// One detection, as read() returns it (little endian, 32 bytes).
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Event {
    /// CLOCK_BOOTTIME, in nanoseconds, when the report arrived.
    boottime_ns: u64,
    /// The trigger time on the AOP's clock, in microseconds.
    aop_time_us: u64,
    /// The first sample of the phrase, in the engine's 16 kHz input count.
    start_sample: u64,
    /// The engine's score, the bits of an IEEE 754 single.
    score: u32,
    /// Zero.
    reserved: u32,
}

// SAFETY: plain integers, no padding.
unsafe impl AsBytes for Event {}

const _: () = assert!(size_of::<Event>() == 32);

struct EventQueue {
    events: [Event; EVENT_QUEUE_LEN],
    head: usize,
    len: usize,
    /// The start sample of the last detection queued.
    last_start: Option<u64>,
    /// The device is unbound: readers stop waiting.
    gone: bool,
    /// Setting the engine up again after a resume failed: nothing listens. Reported once, by
    /// read() (EIO) and poll() (POLLERR); a new model clears it.
    failed: bool,
}

impl EventQueue {
    fn push(&mut self, ev: Event) {
        if self.len == EVENT_QUEUE_LEN {
            self.head = (self.head + 1) % EVENT_QUEUE_LEN;
            self.len -= 1;
        }
        self.events[(self.head + self.len) % EVENT_QUEUE_LEN] = ev;
        self.len += 1;
    }

    /// Puts `ev` back in front, as the next to read; a full queue drops it, as if it were the
    /// oldest.
    fn push_front(&mut self, ev: Event) {
        if self.len == EVENT_QUEUE_LEN {
            return;
        }
        self.head = (self.head + EVENT_QUEUE_LEN - 1) % EVENT_QUEUE_LEN;
        self.events[self.head] = ev;
        self.len += 1;
    }

    fn pop(&mut self) -> Option<Event> {
        if self.len == 0 {
            return None;
        }
        let ev = self.events[self.head];
        self.head = (self.head + 1) % EVENT_QUEUE_LEN;
        self.len -= 1;
        Some(ev)
    }
}

/// What the engine holds while it listens.
struct Engine {
    /// The buffer the engine was configured with. It stays until the engine is reset, or for
    /// good when a reset fails: the firmware may still read it.
    model: Option<Coherent<[u8]>>,
    listening: bool,
    /// The engine's input was asked to power on, and not since to power off.
    input_on: bool,
    /// The device unbound; nothing starts any more.
    gone: bool,
}

/// The shared state of the device, its open file and its report listener.
#[pin_data]
struct VoiceTrigger {
    dev: ARef<Device>,
    aop: Arc<dyn AOP>,
    service: EPICService,
    #[pin]
    engine: Mutex<Engine>,
    #[pin]
    queue: SpinLock<EventQueue>,
    #[pin]
    queue_cv: PollCondVar,
    /// A file is open.
    open: Atomic<bool>,
    /// The last power request's sequence number.
    power_sequence: Atomic<u32>,
    /// A resume asked for the engine to be set up again; a new model clears it.
    rearm_needed: Atomic<bool>,
    /// Sets the engine up again after a system resume.
    #[pin]
    resume_work: Work<VoiceTrigger>,
}

kernel::impl_has_work! {
    impl HasWork<VoiceTrigger> for VoiceTrigger { self.resume_work }
}

impl WorkItem for VoiceTrigger {
    type Pointer = Arc<VoiceTrigger>;

    fn run(vt: Arc<Self>) {
        let mut eng = vt.engine.lock();
        if !vt.rearm_needed.xchg(false, Relaxed) || eng.gone || !eng.listening {
            return;
        }
        // Suspend drains this work before the AOP sleeps, so no sleep begins while it runs.
        match vt.rearm(&mut eng) {
            Ok(()) => dev_dbg!(vt.dev, "listening again after a resume\n"),
            Err(e) => {
                dev_err!(vt.dev, "not listening after a resume: {:?}\n", e);
                vt.queue.lock().failed = true;
                vt.queue_cv.notify_all();
            }
        }
    }
}

impl VoiceTrigger {
    fn call(&self, subtype: u16, words: &[u32], ret_len: usize) -> Result<(u32, KVec<u8>)> {
        let mut msg = KVec::with_capacity(words.len() * 4, GFP_KERNEL)?;
        for w in words {
            msg.extend_from_slice(&w.to_le_bytes(), GFP_KERNEL)?;
        }
        self.aop
            .epic_call_ret(&self.service, subtype, &msg, ret_len)
    }

    fn state(&self) -> Result<u32> {
        let (retcode, reply) = self.call(SUBTYPE_GET_PROPERTY, &[0, PROP_STATE], 4)?;
        if retcode != 0 || reply.len() < 4 {
            dev_err!(self.dev, "state not read: retcode {:#x}\n", retcode);
            return Err(EIO);
        }
        Ok(le_u32(&reply, 0))
    }

    /// Reads the engine's state until it is `want`, for up to [`STATE_WAIT_MS`].
    fn wait_state(&self, want: u32) -> Result {
        let start = Instant::<Monotonic>::now();
        loop {
            let state = self.state()?;
            if state == want {
                return Ok(());
            }
            if start.elapsed() >= Delta::from_millis(STATE_WAIT_MS) {
                dev_err!(
                    self.dev,
                    "engine in state {:#010x}, not {:#010x}\n",
                    state,
                    want
                );
                return Err(ETIMEDOUT);
            }
            fsleep(Delta::from_millis(STATE_POLL_MS));
        }
    }

    /// Sends start or reset; both answer with a return code.
    fn control(&self, subtype: u16) -> Result {
        let (retcode, _) = self.call(subtype, &[0], REPLY_LEN)?;
        if retcode != 0 {
            dev_err!(self.dev, "call {:#x} refused: {:#x}\n", subtype, retcode);
            return Err(EIO);
        }
        Ok(())
    }

    /// Hands the engine `buf`. `Ok(false)`: the engine refused the model, and has no hold on
    /// the buffer. An error: the request may still reach the engine, which may then use it.
    fn configure(&self, buf: &Coherent<[u8]>) -> Result<bool> {
        let args = ConfigureArgs {
            tx_addr: buf.dma_address(),
            tx_len: buf.size() as u32,
            ..Default::default()
        };
        let (retcode, reply) = self.aop.epic_command(
            &self.service,
            SUBTYPE_CONFIGURE,
            args.as_bytes(),
            CONFIGURE_INLINE_LEN,
            REPLY_LEN,
        )?;
        // The reply starts with the engine's own result.
        let engine = if reply.len() >= 4 {
            le_u32(&reply, 0)
        } else {
            u32::MAX
        };
        if retcode != 0 || engine != 0 {
            dev_err!(
                self.dev,
                "model refused: retcode {:#x}, engine {:#x}\n",
                retcode,
                engine
            );
            return Ok(false);
        }
        Ok(true)
    }

    /// Sets the power state of the engine's input on the audio service.
    fn input_power(&self, state: u32) -> Result {
        let audio = self.aop.service(b"aop-audio").ok_or(ENODEV)?;
        let sequence = self.power_sequence.fetch_add(1, Relaxed).wrapping_add(1);
        let req = InputPowerRequest::new(state, sequence);
        let retcode = self
            .aop
            .epic_call(&audio, AUDIO_SUBTYPE_WRAPPED_CALL, req.as_bytes())?;
        if retcode != 0 {
            dev_err!(self.dev, "input power state not set: {:#x}\n", retcode);
            return Err(EIO);
        }
        Ok(())
    }

    /// Stops the engine and its input. On failure the model buffer is kept for good.
    ///
    /// Also after a `listen` that failed past configure: the engine may hold the buffer then.
    fn stop(&self, eng: &mut Engine) {
        // Unbinding stopped it last: past that the AOP may be gone.
        if eng.gone || (!eng.listening && eng.model.is_none() && !eng.input_on) {
            return;
        }
        eng.listening = false;
        let _ = self.aop.set_sleep_wake(&self.service, None);
        match self.input_power(AUDIO_POWER_OFF) {
            Ok(()) => eng.input_on = false,
            Err(e) => dev_warn!(self.dev, "input not powered off: {:?}\n", e),
        }
        match self
            .control(SUBTYPE_RESET)
            .and_then(|()| self.wait_state(STATE_CONFIGURED))
        {
            Ok(()) => drop(eng.model.take()),
            Err(e) => {
                dev_err!(
                    self.dev,
                    "engine not stopped ({:?}): its model buffer is kept\n",
                    e
                );
                if let Some(buf) = eng.model.take() {
                    core::mem::forget(buf);
                }
            }
        }
    }

    /// `model`, padded to the engine's buffer size.
    fn model_contents(model: &[u8]) -> Result<KVec<u8>> {
        if model.is_empty() {
            return Err(EINVAL);
        }
        if model.len() > MODEL_BUFFER_SIZE {
            return Err(EFBIG);
        }
        let mut contents = KVec::new();
        contents.extend_from_slice(model, GFP_KERNEL)?;
        contents.resize(MODEL_BUFFER_SIZE, 0, GFP_KERNEL)?;
        Ok(contents)
    }

    /// The new model's buffer, with the engine stopped and ready to be configured.
    fn prepare_configure(&self, contents: &[u8]) -> Result<Coherent<[u8]>> {
        let buf = self.aop.shared_buffer(contents)?;
        let state = self.state()?;
        if state == STATE_RUNNING {
            self.control(SUBTYPE_RESET)?;
            self.wait_state(STATE_CONFIGURED)?;
        } else if state != STATE_READY && state != STATE_CONFIGURED {
            dev_warn!(
                self.dev,
                "engine in state {:#010x} before configure\n",
                state
            );
        }
        Ok(buf)
    }

    /// Starts listening with `model`, replacing the one in use. On failure nothing listens.
    fn listen(&self, model: &[u8]) -> Result {
        let contents = match Self::model_contents(model) {
            Ok(contents) => contents,
            Err(e) => {
                self.stop(&mut self.engine.lock());
                return Err(e);
            }
        };
        let mut eng = self.engine.lock();
        // Unbinding sets `gone` under this lock before the AOP goes: past this check the AOP's
        // children are still bound.
        if eng.gone {
            return Err(ENODEV);
        }
        self.rearm_needed.store(false, Relaxed);
        self.queue.lock().failed = false;
        let buf = match self.prepare_configure(&contents) {
            Ok(buf) => buf,
            Err(e) => {
                self.stop(&mut eng);
                return Err(e);
            }
        };
        eng.listening = false;
        // The engine is stopped; from here it reads the new buffer.
        match self.configure(&buf) {
            Ok(true) => drop(eng.model.replace(buf)),
            Ok(false) => {
                // Refused; the input may still be powered for the model before.
                self.stop(&mut eng);
                return Err(EINVAL);
            }
            Err(e) => {
                if may_have_reached(e) {
                    // The engine may still take this buffer: it is never freed.
                    core::mem::forget(buf);
                }
                self.stop(&mut eng);
                return Err(e);
            }
        }
        if let Err(e) = self.start(&mut eng) {
            self.stop(&mut eng);
            return Err(e);
        }
        dev_info!(self.dev, "listening ({} byte model)\n", model.len());
        Ok(())
    }

    /// Starts the engine again with the model it holds: after a 110 s suspend-to-idle, J414s's
    /// engine reported nothing more until it was set up again. On failure nothing listens.
    fn rearm(&self, eng: &mut Engine) -> Result {
        let res = self.rearm_steps(eng);
        if res.is_err() {
            self.stop(eng);
        }
        res
    }

    fn rearm_steps(&self, eng: &mut Engine) -> Result {
        self.control(SUBTYPE_RESET)?;
        self.wait_state(STATE_CONFIGURED)?;
        let configured = match eng.model.as_ref() {
            Some(buf) => self.configure(buf),
            None => return Err(EINVAL),
        };
        match configured {
            Ok(true) => self.start(eng),
            Ok(false) => Err(EINVAL),
            Err(e) => {
                if may_have_reached(e) {
                    // The engine may still take this buffer: it is never freed.
                    if let Some(buf) = eng.model.take() {
                        core::mem::forget(buf);
                    }
                }
                Err(e)
            }
        }
    }

    /// Starts the configured engine, its input and its wakeups.
    fn start(&self, eng: &mut Engine) -> Result {
        self.wait_state(STATE_CONFIGURED)?;
        self.control(SUBTYPE_START)?;
        self.wait_state(STATE_RUNNING)?;
        eng.listening = true;
        eng.input_on = true;
        self.input_power(AUDIO_POWER_RUNNING)?;
        self.aop
            .set_sleep_wake(&self.service, Some(self.dev.clone()))
    }
}

impl ReportListener for VoiceTrigger {
    fn process_report(&self, _subtype: u16, data: &[u8]) -> Result<()> {
        if data.len() < TriggerReport::LEN {
            return Err(EMSGSIZE);
        }
        let start_sample = le_u64(data, TriggerReport::START_SAMPLE);
        if le_u64(data, TriggerReport::AGE_SAMPLES) >= NEW_TRIGGER_MAX_AGE_SAMPLES {
            return Ok(());
        }
        let ev = Event {
            // SAFETY: reads a clock; callable in any context.
            boottime_ns: unsafe { bindings::ktime_get_boot_fast_ns() },
            aop_time_us: le_u64(data, TriggerReport::TIME_US),
            start_sample,
            score: le_u32(data, TriggerReport::SCORE),
            reserved: 0,
        };
        {
            let mut q = self.queue.lock();
            if q.last_start == Some(start_sample) {
                return Ok(());
            }
            q.last_start = Some(start_sample);
            q.push(ev);
        }
        self.queue_cv.notify_all();
        // SAFETY: `dev` is a valid device. A hard event also ends a suspend-to-idle; it does
        // nothing unless the device may wake the system.
        unsafe { bindings::pm_wakeup_dev_event(self.dev.as_raw(), 0, true) };
        Ok(())
    }
}

/// An open `/dev/aop-voicetrigger`.
struct VtFile {
    vt: Arc<VoiceTrigger>,
}

#[vtable]
impl MiscDevice for VtFile {
    type Ptr = KBox<Self>;

    fn open(_file: &File, misc: &MiscDeviceRegistration<Self>) -> Result<KBox<Self>> {
        // SAFETY: Every registration of this type is the `misc` field of a `VtDriver`, which
        // outlives it.
        let drv = unsafe { &*kernel::container_of!(core::ptr::from_ref(misc), VtDriver, misc) };
        let file = KBox::new(VtFile { vt: drv.vt.clone() }, GFP_KERNEL)?;
        let vt = &file.vt;
        if vt.open.cmpxchg(false, true, Acquire).is_err() {
            return Err(EBUSY);
        }
        {
            let mut q = vt.queue.lock();
            q.head = 0;
            q.len = 0;
            q.last_start = None;
            q.failed = false;
        }
        Ok(file)
    }

    fn release(this: KBox<Self>, _file: &File) {
        let vt = &this.vt;
        {
            let mut eng = vt.engine.lock();
            vt.stop(&mut eng);
        }
        vt.open.store(false, Release);
    }

    fn read_iter(kiocb: Kiocb<'_, Self::Ptr>, iov: &mut IovIterDest<'_>) -> Result<usize> {
        let vt = &kiocb.file().vt;
        if iov.len() < size_of::<Event>() {
            return Err(EINVAL);
        }
        // SAFETY: the kiocb is valid for the call and names the open file.
        let nonblock = unsafe { (*(*kiocb.as_raw()).ki_filp).f_flags } & O_NONBLOCK != 0;
        let mut out = KVec::with_capacity(EVENT_QUEUE_LEN * size_of::<Event>(), GFP_KERNEL)?;
        {
            let mut q = vt.queue.lock();
            while q.len == 0 {
                if q.gone {
                    return Err(ENODEV);
                }
                if q.failed {
                    q.failed = false;
                    return Err(EIO);
                }
                if nonblock {
                    return Err(EAGAIN);
                }
                if vt.queue_cv.wait_interruptible(&mut q) {
                    return Err(ERESTARTSYS);
                }
            }
            while out.len() + size_of::<Event>() <= iov.len() {
                let Some(ev) = q.pop() else { break };
                // Within the capacity reserved above: no allocation under the lock.
                out.extend_from_slice(ev.as_bytes(), GFP_ATOMIC)?;
            }
        }
        // Only whole records count as read; the rest go back in front, to be read again.
        let copied = iov.copy_to_iter(&out) / size_of::<Event>() * size_of::<Event>();
        if copied < out.len() {
            let mut q = vt.queue.lock();
            for rec in out[copied..].chunks_exact(size_of::<Event>()).rev() {
                q.push_front(Event {
                    boottime_ns: le_u64(rec, 0),
                    aop_time_us: le_u64(rec, 8),
                    start_sample: le_u64(rec, 16),
                    score: le_u32(rec, 24),
                    reserved: le_u32(rec, 28),
                });
            }
            drop(q);
            vt.queue_cv.notify_all();
        }
        match copied {
            0 => Err(EFAULT),
            n => Ok(n),
        }
    }

    fn poll(file: &VtFile, f: &File, table: &PollTable<'_>) -> u32 {
        let vt = &file.vt;
        table.register_wait(f, &vt.queue_cv);
        let q = vt.queue.lock();
        if q.len > 0 {
            bindings::POLLIN | bindings::POLLRDNORM
        } else if q.gone {
            bindings::POLLERR | bindings::POLLHUP
        } else if q.failed {
            bindings::POLLERR
        } else {
            0
        }
    }

    fn write_iter(kiocb: Kiocb<'_, Self::Ptr>, iov: &mut IovIterSource<'_>) -> Result<usize> {
        let vt = &kiocb.file().vt;
        let len = iov.len();
        let model = (|| {
            if len > MODEL_BUFFER_SIZE {
                return Err(EFBIG);
            }
            let mut model = KVec::new();
            iov.copy_from_iter_vec(&mut model, GFP_KERNEL)?;
            if model.len() != len {
                return Err(EFAULT);
            }
            Ok(model)
        })();
        match model {
            // listen() stops the engine on its own errors.
            Ok(model) => vt.listen(&model).map(|()| len),
            Err(e) => {
                // On any error nothing listens: also when the model never reached the engine.
                vt.stop(&mut vt.engine.lock());
                Err(e)
            }
        }
    }
}

#[pin_data(PinnedDrop)]
struct VtDriver {
    /// Declared first so that it is dropped first: once deregistered, no open() can reach `vt`.
    #[pin]
    misc: MiscDeviceRegistration<VtFile>,
    /// Runs the resume work; dropped (waiting for it) before `vt`.
    resume_queue: OwnedQueue,
    vt: Arc<VoiceTrigger>,
}

#[pinned_drop]
impl PinnedDrop for VtDriver {
    fn drop(self: Pin<&mut Self>) {
        // The file may stay open past the unbind; it only finds the device gone.
        let vt = &self.vt;
        {
            let mut eng = vt.engine.lock();
            vt.stop(&mut eng);
            eng.gone = true;
        }
        vt.aop.remove_report_listener(&vt.service, SUBTYPE_TRIGGER);
        // SAFETY: `vt.dev` is a valid device, held by the reference.
        unsafe { bindings::device_init_wakeup(vt.dev.as_raw(), false) };
        vt.queue.lock().gone = true;
        vt.queue_cv.notify_all();
    }
}

/// # Safety
///
/// Called by the PM core with a bound voice trigger device.
unsafe extern "C" fn vt_resume(dev: *mut bindings::device) -> c_int {
    // SAFETY: by this function's contract, drvdata is the `VtDriver` probe made.
    let drv = unsafe { &*bindings::dev_get_drvdata(dev).cast::<VtDriver>() };
    // The AOP, the parent, has resumed. Its calls block, so the engine is set up off the resume
    // path; an item already queued is enough.
    drv.vt.rearm_needed.store(true, Relaxed);
    let _ = drv.resume_queue.enqueue(drv.vt.clone());
    0
}

/// # Safety
///
/// Called by the PM core with a bound voice trigger device.
unsafe extern "C" fn vt_suspend(dev: *mut bindings::device) -> c_int {
    // SAFETY: by this function's contract, drvdata is the `VtDriver` probe made.
    let drv = unsafe { &*bindings::dev_get_drvdata(dev).cast::<VtDriver>() };
    // A sleep does not begin while the engine is being set up after the last resume.
    drv.resume_queue.drain();
    0
}

static VT_PM_OPS: bindings::dev_pm_ops = bindings::dev_pm_ops {
    suspend: Some(vt_suspend),
    resume: Some(vt_resume),
    // SAFETY: all-zero is a valid `dev_pm_ops`: no callbacks.
    ..unsafe { core::mem::zeroed() }
};

impl platform::Driver for VtDriver {
    type IdInfo = ();
    type Data<'bound> = VtDriver;

    fn pm_ops() -> Option<&'static bindings::dev_pm_ops> {
        Some(&VT_PM_OPS)
    }

    fn probe<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        _info: Option<&'bound ()>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        let vt = (|| -> Result<Arc<VoiceTrigger>> {
            let dev = pdev.as_ref();
            // SAFETY: This binds only to the service device the AOP core registers, by its
            // name, and `pdev` is being probed.
            let aop = unsafe { <dyn AOP>::from_child(dev) }?;
            // The engine takes its model by command, which this firmware's EPIC does not carry.
            if !aop.has_epic_commands() {
                return Err(ENODEV);
            }
            // SAFETY: `dev` is valid; the AOP core attached the service record as the platform data
            // of every service device it registers.
            let service = unsafe { (*dev.as_raw()).platform_data.cast::<EPICService>() };
            if service.is_null() {
                return Err(ENODEV);
            }
            // SAFETY: The record lives as long as this device.
            let service = unsafe { *service };

            let vt = Arc::pin_init(
                pin_init!(VoiceTrigger {
                    dev: dev.into(),
                    aop: aop.clone(),
                    service,
                    engine <- new_mutex!(Engine {
                        model: None,
                        listening: false,
                        input_on: false,
                        gone: false,
                    }),
                    queue <- new_spinlock!(EventQueue {
                        events: [Event::default(); EVENT_QUEUE_LEN],
                        head: 0,
                        len: 0,
                        last_start: None,
                        gone: false,
                        failed: false,
                    }),
                    queue_cv <- new_poll_condvar!(),
                    open: Atomic::new(false),
                    power_sequence: Atomic::new(0),
                    rearm_needed: Atomic::new(false),
                    resume_work <- new_work!("VoiceTrigger::resume_work"),
                }),
                GFP_KERNEL,
            )?;
            match vt.state() {
                Ok(state) => dev_info!(dev, "engine state {:#010x}\n", state),
                Err(e) => dev_warn!(dev, "engine state not read: {:?}\n", e),
            }
            Ok(vt)
        })();

        try_pin_init!(VtDriver {
            vt: vt?,
            resume_queue: OwnedQueue::new_ordered(c_str!("aop_voicetrigger"))?,
            misc <- MiscDeviceRegistration::register(MiscDeviceOptions {
                name: c_str!("aop-voicetrigger"),
            }),
        })
        // Detections reach the file only once it exists; failing here drops the driver again
        // (PinnedDrop), which removes the listener if it was added.
        .pin_chain(|this| {
            let vt = &this.vt;
            vt.aop
                .add_report_listener(vt.service, SUBTYPE_TRIGGER, vt.clone())?;
            // A detection wakes the system by default, as on macOS; power/wakeup turns it off.
            // SAFETY: `vt.dev` is the valid device being probed.
            to_result(unsafe { bindings::device_init_wakeup(vt.dev.as_raw(), true) })
        })
    }
}

module_platform_driver! {
    type: VtDriver,
    name: "aop_voicetrigger",
    description: "Apple AOP voice trigger",
    license: "Dual MIT/GPL",
    alias: ["platform:aop_voicetrigger"],
}
