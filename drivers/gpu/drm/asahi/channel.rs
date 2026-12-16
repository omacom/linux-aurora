// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! GPU ring buffer channels
//!
//! The GPU firmware use a set of ring buffer channels to receive commands from the driver and send
//! it notifications and status messages.
//!
//! These ring buffers mostly follow uniform conventions, so they share the same base
//! implementation.

use crate::debug::*;
use crate::driver::{
    AsahiDevRef,
    AsahiDevice, //
};
use crate::fw::channels::*;
use crate::fw::initdata::{
    raw,
    ChannelRing, //
};
use crate::fw::types::*;
use crate::{
    buffer,
    event,
    gpu,
    mem,
    module_parameters,
    stats_raw::RawStatsSnapshot, //
};
use core::sync::atomic::Ordering;
use kernel::{
    c_str,
    prelude::*,
    sync::{
        Arc,
        SpinLock, //
    },
    time::{
        delay::fsleep,
        Delta,
        Instant,
        Monotonic, //
    },
};

pub(crate) use crate::fw::channels::PipeType;

#[derive(Default)]
struct PowerTransitionBatch {
    final_powered: Option<bool>,
}

impl PowerTransitionBatch {
    fn power_on(&mut self) {
        self.final_powered = Some(true);
    }

    fn power_off(&mut self) {
        self.final_powered = Some(false);
    }

    fn ends_powered_off(&self) -> bool {
        self.final_powered == Some(false)
    }
}

/// A receive (FW->driver) channel.
pub(crate) struct RxChannel<T: RxChannelState, U: Copy + Default>
where
    for<'a> <T as GpuStruct>::Raw<'a>: Debug + Default + Zeroable,
{
    ring: ChannelRing<T, U>,
    // FIXME: needs feature(generic_const_exprs)
    //rptr: [u32; T::SUB_CHANNELS],
    rptr: [u32; 6],
    count: u32,
}

impl<T: RxChannelState, U: Copy + Default> RxChannel<T, U>
where
    for<'a> <T as GpuStruct>::Raw<'a>: Debug + Default + Zeroable,
{
    /// Allocates a new receive channel with a given message count.
    pub(crate) fn new(alloc: &mut gpu::KernelAllocators, count: usize) -> Result<RxChannel<T, U>> {
        Ok(RxChannel {
            ring: ChannelRing {
                state: alloc.shared.new_default()?,
                ring: alloc.shared.array_empty(T::SUB_CHANNELS * count)?,
            },
            rptr: Default::default(),
            count: count as u32,
        })
    }

    /// Receives a message on the specified sub-channel index, optionally leaving in the ring
    /// buffer.
    ///
    /// Returns None if the channel is empty.
    fn get_or_peek(&mut self, index: usize, peek: bool) -> Option<U> {
        self.ring.state.with(|raw, _inner| {
            let wptr = T::wptr(raw, index);
            let rptr = &mut self.rptr[index];
            if wptr >= self.count {
                // The firmware writes this pointer. One outside the ring never equals our read
                // pointer, so the receive loops would spin on stale entries forever: treat the
                // channel as empty instead.
                kernel::pr_err_once!(
                    "RxChannel: firmware write pointer {} outside the {}-entry ring\n",
                    wptr,
                    self.count
                );
                None
            } else if wptr == *rptr {
                None
            } else {
                let off = self.count as usize * index;
                let msg = self.ring.ring[off + *rptr as usize];
                if !peek {
                    *rptr = (*rptr + 1) % self.count;
                    T::set_rptr(raw, index, *rptr);
                }
                Some(msg)
            }
        })
    }

    /// Receives a message on the specified sub-channel index, and dequeues it from the ring buffer.
    ///
    /// Returns None if the channel is empty.
    pub(crate) fn get(&mut self, index: usize) -> Option<U> {
        self.get_or_peek(index, false)
    }

    /// Peeks a message on the specified sub-channel index, leaving it in the ring buffer.
    ///
    /// Returns None if the channel is empty.
    pub(crate) fn peek(&mut self, index: usize) -> Option<U> {
        self.get_or_peek(index, true)
    }

    /// Resets host and shared ring cursors to 0 before a cold firmware restart.
    pub(crate) fn reset(&mut self) {
        self.rptr = Default::default();
        self.ring.state.with(|raw, _inner| T::reset(raw));
        mem::sync();
    }
}

/// A transmit (driver->FW) channel.
pub(crate) struct TxChannel<T: TxChannelState, U: Copy + Default>
where
    for<'a> <T as GpuStruct>::Raw<'a>: Debug + Default + Zeroable,
{
    ring: ChannelRing<T, U>,
    wptr: u32,
    count: u32,
}

impl<T: TxChannelState, U: Copy + Default> TxChannel<T, U>
where
    for<'a> <T as GpuStruct>::Raw<'a>: Debug + Default + Zeroable,
{
    /// Allocates a new cached transmit channel with a given message count.
    pub(crate) fn new(alloc: &mut gpu::KernelAllocators, count: usize) -> Result<TxChannel<T, U>> {
        Ok(TxChannel {
            ring: ChannelRing {
                state: alloc.shared.new_default()?,
                ring: alloc.private.array_empty(count)?,
            },
            wptr: 0,
            count: count as u32,
        })
    }

    /// Allocates a new uncached transmit channel with a given message count.
    pub(crate) fn new_uncached(
        alloc: &mut gpu::KernelAllocators,
        count: usize,
    ) -> Result<TxChannel<T, U>> {
        Ok(TxChannel {
            ring: ChannelRing {
                state: alloc.shared.new_default()?,
                ring: alloc.shared.array_empty(count)?,
            },
            wptr: 0,
            count: count as u32,
        })
    }

    /// Send a message to the ring, returning a cookie with the ring buffer position.
    ///
    /// This will poll/block if the ring is full, which we don't really expect to happen.
    pub(crate) fn put(&mut self, msg: &U) -> u32 {
        self.ring.state.with(|raw, _inner| {
            let next_wptr = (self.wptr + 1) % self.count;
            let mut rptr = T::rptr(raw);
            if next_wptr == rptr {
                pr_err!(
                    "TX ring buffer is full! Waiting... ({}, {})\n",
                    next_wptr,
                    rptr
                );
                // TODO: block properly on incoming messages?
                while next_wptr == rptr {
                    fsleep(Delta::from_millis(8));
                    rptr = T::rptr(raw);
                }
            }
            self.ring.ring[self.wptr as usize] = *msg;
            mem::sync();
            T::set_wptr(raw, next_wptr);
            self.wptr = next_wptr;
        });
        self.wptr
    }

    /// Wait for a previously submitted message to be popped off of the ring by the GPU firmware.
    ///
    /// This busy-loops, and is intended to be used for rare cases when we need to block for
    /// completion of a cache management or invalidation operation synchronously (which
    /// the firmware normally completes fast enough not to be worth sleeping for).
    /// If the poll takes longer than 10ms, this switches to sleeping between polls.
    pub(crate) fn wait_for(&mut self, wptr: u32, timeout_ms: i64) -> Result {
        const MAX_FAST_POLL: i64 = 10;
        let start = Instant::<Monotonic>::now();
        let timeout_ms = timeout_ms.max(1);
        let timeout_fast = Delta::from_millis(timeout_ms.min(MAX_FAST_POLL));
        let timeout_slow = Delta::from_millis(timeout_ms);
        self.ring.state.with(|raw, _inner| {
            while start.elapsed() < timeout_fast {
                if T::rptr(raw) == wptr {
                    return Ok(());
                }
                mem::sync();
            }
            while start.elapsed() < timeout_slow {
                if T::rptr(raw) == wptr {
                    return Ok(());
                }
                fsleep(Delta::from_millis(5));
                mem::sync();
            }
            Err(ETIMEDOUT)
        })
    }

    /// Resets host and shared ring cursors to 0 before a cold firmware restart.
    pub(crate) fn reset(&mut self) {
        self.wptr = 0;
        self.ring.state.with(|raw, _inner| T::reset(raw));
        mem::sync();
    }
}

/// Device Control channel for global device management commands.
#[versions(AGX)]
pub(crate) struct DeviceControlChannel {
    dev: AsahiDevRef,
    ch: TxChannel<ChannelState, DeviceControlMsg::ver>,
}

#[versions(AGX)]
impl DeviceControlChannel::ver {
    const COMMAND_TIMEOUT_MS: i64 = 1000;

    /// Allocate a new Device Control channel.
    pub(crate) fn new(
        dev: AsahiDevice,
        alloc: &mut gpu::KernelAllocators,
    ) -> Result<DeviceControlChannel::ver> {
        Ok(DeviceControlChannel::ver {
            dev: dev.clone(),
            ch: TxChannel::<ChannelState, DeviceControlMsg::ver>::new(alloc, 0x100)?,
        })
    }

    /// Returns the raw `ChannelRing` structure to pass to firmware.
    pub(crate) fn to_raw(&self) -> raw::ChannelRing<ChannelState, DeviceControlMsg::ver> {
        self.ch.ring.to_raw()
    }

    /// Submits a Device Control command.
    pub(crate) fn send(&mut self, msg: &DeviceControlMsg::ver) -> u32 {
        cls_dev_dbg!(DeviceControlCh, self.dev, "DeviceControl: {:?}\n", msg);
        self.ch.put(msg)
    }

    /// Waits for a previously submitted Device Control command to complete.
    pub(crate) fn wait_for(&mut self, wptr: u32) -> Result {
        self.ch.wait_for(wptr, Self::COMMAND_TIMEOUT_MS)
    }

    /// Resets channel pointers to 0 before a cold firmware restart.
    pub(crate) fn reset(&mut self) {
        self.ch.reset();
    }
}

/// Pipe channel to submit WorkQueue execution requests.
#[versions(AGX)]
pub(crate) struct PipeChannel {
    dev: AsahiDevRef,
    ch: TxChannel<ChannelState, PipeMsg::ver>,
}

#[versions(AGX)]
impl PipeChannel::ver {
    /// Allocate a new Pipe submission channel.
    pub(crate) fn new(
        dev: AsahiDevice,
        alloc: &mut gpu::KernelAllocators,
    ) -> Result<PipeChannel::ver> {
        Ok(PipeChannel::ver {
            dev: dev.clone(),
            ch: TxChannel::<ChannelState, PipeMsg::ver>::new(alloc, 0x100)?,
        })
    }

    /// Returns the raw `ChannelRing` structure to pass to firmware.
    pub(crate) fn to_raw(&self) -> raw::ChannelRing<ChannelState, PipeMsg::ver> {
        self.ch.ring.to_raw()
    }

    /// Submits a Pipe kick command to the firmware.
    pub(crate) fn send(&mut self, msg: &PipeMsg::ver) {
        cls_dev_dbg!(PipeCh, self.dev, "Pipe: {:?}\n", msg);
        self.ch.put(msg);
    }

    /// Resets channel pointers to 0 before a cold firmware restart.
    pub(crate) fn reset(&mut self) {
        self.ch.reset();
    }
}

/// Firmware Control channel, used for secure cache flush requests.
pub(crate) struct FwCtlChannel {
    dev: AsahiDevRef,
    ch: TxChannel<FwCtlChannelState, FwCtlMsg>,
}

impl FwCtlChannel {
    const COMMAND_TIMEOUT_MS: i64 = 1000;

    /// Allocate a new Firmware Control channel.
    pub(crate) fn new(dev: AsahiDevice, alloc: &mut gpu::KernelAllocators) -> Result<FwCtlChannel> {
        Ok(FwCtlChannel {
            dev: dev.clone(),
            ch: TxChannel::<FwCtlChannelState, FwCtlMsg>::new_uncached(alloc, 0x100)?,
        })
    }

    /// Returns the raw `ChannelRing` structure to pass to firmware.
    pub(crate) fn to_raw(&self) -> raw::ChannelRing<FwCtlChannelState, FwCtlMsg> {
        self.ch.ring.to_raw()
    }

    /// Submits a Firmware Control command to the firmware.
    pub(crate) fn send(&mut self, msg: &FwCtlMsg) -> u32 {
        cls_dev_dbg!(FwCtlCh, self.dev, "FwCtl: {:?}\n", msg);
        self.ch.put(msg)
    }

    /// Waits for a previously submitted Firmware Control command to complete.
    pub(crate) fn wait_for(&mut self, wptr: u32) -> Result {
        self.ch.wait_for(wptr, Self::COMMAND_TIMEOUT_MS)
    }

    /// Resets channel pointers to 0 before a cold firmware restart.
    pub(crate) fn reset(&mut self) {
        self.ch.reset();
    }
}

/// Event channel, used to notify the driver of command completions, GPU faults and errors, and
/// other events.
#[versions(AGX)]
pub(crate) struct EventChannel {
    dev: AsahiDevRef,
    ch: RxChannel<ChannelState, RawEventMsg>,
    ev_mgr: Arc<event::EventManager>,
    buf_mgr: buffer::BufferManager::ver,
    gpu: Option<Arc<dyn gpu::GpuManager>>,
}

#[versions(AGX)]
impl EventChannel::ver {
    /// Allocate a new Event channel.
    pub(crate) fn new(
        dev: AsahiDevice,
        alloc: &mut gpu::KernelAllocators,
        ev_mgr: Arc<event::EventManager>,
        buf_mgr: buffer::BufferManager::ver,
    ) -> Result<EventChannel::ver> {
        Ok(EventChannel::ver {
            dev: dev.clone(),
            ch: RxChannel::<ChannelState, RawEventMsg>::new(alloc, 0x100)?,
            ev_mgr,
            buf_mgr,
            gpu: None,
        })
    }

    /// Registers the managing `Gpu` instance that will handle events on this channel.
    pub(crate) fn set_manager(&mut self, gpu: Arc<dyn gpu::GpuManager>) {
        self.gpu = Some(gpu);
    }

    /// Returns the raw `ChannelRing` structure to pass to firmware.
    pub(crate) fn to_raw(&self) -> raw::ChannelRing<ChannelState, RawEventMsg> {
        self.ch.ring.to_raw()
    }

    /// Polls for new Event messages on this ring.
    pub(crate) fn poll(&mut self) {
        while let Some(msg) = self.ch.get(0) {
            // SAFETY: The raw view is always valid for all bit patterns.
            let tag = unsafe { msg.raw.0 };
            match tag {
                0..=EVENT_MAX => {
                    // SAFETY: Since we have checked the tag to be in range,
                    // accessing the enum view is valid.
                    let msg = unsafe { msg.msg };

                    cls_dev_dbg!(EventCh, self.dev, "Event: {:?}\n", msg);
                    match msg {
                        EventMsg::Fault => match self.gpu.as_ref() {
                            Some(gpu) => gpu.handle_fault(),
                            None => {
                                dev_crit!(
                                    self.dev.as_ref(),
                                    "EventChannel: No GPU manager available!\n"
                                )
                            }
                        },
                        EventMsg::Timeout {
                            counter,
                            unk_8,
                            event_slot,
                        } => match self.gpu.as_ref() {
                            Some(gpu) => gpu.handle_timeout(counter, event_slot, unk_8),
                            None => {
                                dev_crit!(
                                    self.dev.as_ref(),
                                    "EventChannel: No GPU manager available!\n"
                                )
                            }
                        },
                        EventMsg::Flag { firing, .. } => {
                            for (i, flags) in firing.iter().enumerate() {
                                for j in 0..32 {
                                    if flags & (1u32 << j) != 0 {
                                        self.ev_mgr.signal((i * 32 + j) as u32);
                                    }
                                }
                            }
                        }
                        EventMsg::GrowTVB {
                            vm_slot,
                            buffer_slot,
                            counter,
                        } => match self.gpu.as_ref() {
                            Some(gpu) => {
                                self.buf_mgr.grow(buffer_slot);
                                gpu.ack_grow(buffer_slot, vm_slot, counter);
                            }
                            None => {
                                dev_crit!(
                                    self.dev.as_ref(),
                                    "EventChannel: No GPU manager available!\n"
                                )
                            }
                        },
                        EventMsg::ChannelError {
                            error_type,
                            pipe_type,
                            event_slot,
                            event_value,
                        } => match self.gpu.as_ref() {
                            Some(gpu) => {
                                let error_type = match error_type {
                                    0 => ChannelErrorType::MemoryError,
                                    1 => ChannelErrorType::DMKill,
                                    2 => ChannelErrorType::Aborted,
                                    3 => ChannelErrorType::Unk3,
                                    a => ChannelErrorType::Unknown(a),
                                };
                                gpu.handle_channel_error(
                                    error_type,
                                    pipe_type,
                                    event_slot,
                                    event_value,
                                );
                            }
                            None => {
                                dev_crit!(
                                    self.dev.as_ref(),
                                    "EventChannel: No GPU manager available!\n"
                                )
                            }
                        },
                        msg => {
                            dev_crit!(self.dev.as_ref(), "Unknown event message: {:?}\n", msg);
                        }
                    }
                }
                _ => {
                    // SAFETY: The raw view is always valid for all bit patterns.
                    dev_warn!(self.dev.as_ref(), "Unknown event message: {:?}\n", unsafe {
                        msg.raw
                    });
                }
            }
        }
    }

    /// Resets channel pointers to 0 before a cold firmware restart.
    pub(crate) fn reset(&mut self) {
        self.ch.reset();
    }
}

/// Firmware Log channel. This one is pretty special, since it has 6 sub-channels (for different log
/// levels), and it also uses a side buffer to actually hold the log messages, only passing around
/// pointers in the main buffer.
pub(crate) struct FwLogChannel {
    dev: AsahiDevRef,
    ch: RxChannel<FwLogChannelState, RawFwLogMsg>,
    payload_buf: GpuArray<RawFwLogPayloadMsg>,
}

impl FwLogChannel {
    const RING_SIZE: usize = 0x100;
    const BUF_SIZE: usize = 0x100;

    /// Allocate a new Firmware Log channel.
    pub(crate) fn new(dev: AsahiDevice, alloc: &mut gpu::KernelAllocators) -> Result<FwLogChannel> {
        Ok(FwLogChannel {
            dev: dev.clone(),
            ch: RxChannel::<FwLogChannelState, RawFwLogMsg>::new(alloc, Self::RING_SIZE)?,
            payload_buf: alloc
                .shared
                .array_empty(Self::BUF_SIZE * FwLogChannelState::SUB_CHANNELS)?,
        })
    }

    /// Returns the raw `ChannelRing` structure to pass to firmware.
    pub(crate) fn to_raw(&self) -> raw::ChannelRing<FwLogChannelState, RawFwLogMsg> {
        self.ch.ring.to_raw()
    }

    /// Returns the GPU pointers to the firmware log payload buffer.
    pub(crate) fn get_buf(&self) -> GpuWeakPointer<[RawFwLogPayloadMsg]> {
        self.payload_buf.weak_pointer()
    }

    /// Polls for new log messages on all sub-rings.
    pub(crate) fn poll(&mut self) {
        for i in 0..=FwLogChannelState::SUB_CHANNELS - 1 {
            while let Some(msg) = self.ch.peek(i) {
                cls_dev_dbg!(FwLogCh, self.dev, "FwLog{}: {:?}\n", i, msg);
                if msg.msg_type != 2 {
                    dev_warn!(self.dev.as_ref(), "Unknown FWLog{} message: {:?}\n", i, msg);
                    self.ch.get(i);
                    continue;
                }
                if msg.msg_index.0 as usize >= Self::BUF_SIZE {
                    dev_warn!(
                        self.dev.as_ref(),
                        "FWLog{} message index out of bounds: {:?}\n",
                        i,
                        msg
                    );
                    self.ch.get(i);
                    continue;
                }
                let index = Self::BUF_SIZE * i + msg.msg_index.0 as usize;
                let payload = &self.payload_buf.as_slice()[index];
                if payload.msg_type != 3 {
                    dev_warn!(
                        self.dev.as_ref(),
                        "Unknown FWLog{} payload: {:?}\n",
                        i,
                        payload
                    );
                    self.ch.get(i);
                    continue;
                }
                let msg = if let Some(end) = payload.msg.iter().position(|&r| r == 0) {
                    CStr::from_bytes_with_nul(&(*payload.msg)[..end + 1])
                        .unwrap_or(c_str!("cstr_err"))
                } else {
                    dev_warn!(
                        self.dev.as_ref(),
                        "FWLog{} payload not NUL-terminated: {:?}\n",
                        i,
                        payload
                    );
                    self.ch.get(i);
                    continue;
                };
                match i {
                    0 => dev_dbg!(self.dev.as_ref(), "FWLog: {}\n", msg),
                    1 => dev_info!(self.dev.as_ref(), "FWLog: {}\n", msg),
                    2 => dev_notice!(self.dev.as_ref(), "FWLog: {}\n", msg),
                    3 => dev_warn!(self.dev.as_ref(), "FWLog: {}\n", msg),
                    4 => dev_err!(self.dev.as_ref(), "FWLog: {}\n", msg),
                    5 => dev_crit!(self.dev.as_ref(), "FWLog: {}\n", msg),
                    _ => (),
                };
                self.ch.get(i);
            }
        }
    }

    /// Resets channel pointers to 0 before a cold firmware restart.
    pub(crate) fn reset(&mut self) {
        self.ch.reset();
    }
}

pub(crate) struct KTraceChannel {
    dev: AsahiDevRef,
    ch: RxChannel<ChannelState, RawKTraceMsg>,
}

/// KTrace channel, used to receive detailed execution trace markers from the firmware.
/// We currently disable this in initdata, so no messages are expected here at this time.
impl KTraceChannel {
    /// Allocate a new KTrace channel.
    pub(crate) fn new(
        dev: AsahiDevice,
        alloc: &mut gpu::KernelAllocators,
    ) -> Result<KTraceChannel> {
        Ok(KTraceChannel {
            dev: dev.clone(),
            ch: RxChannel::<ChannelState, RawKTraceMsg>::new(alloc, 0x200)?,
        })
    }

    /// Returns the raw `ChannelRing` structure to pass to firmware.
    pub(crate) fn to_raw(&self) -> raw::ChannelRing<ChannelState, RawKTraceMsg> {
        self.ch.ring.to_raw()
    }

    /// Polls for new KTrace messages on this ring.
    pub(crate) fn poll(&mut self) {
        while let Some(msg) = self.ch.get(0) {
            cls_dev_dbg!(KTraceCh, self.dev, "KTrace: {:?}\n", msg);
        }
    }

    /// Resets channel pointers to 0 before a cold firmware restart.
    pub(crate) fn reset(&mut self) {
        self.ch.reset();
    }
}

/// Statistics channel, reporting power-related statistics to the driver.
/// Debug-logs the messages and, when the `stats_export` module parameter
/// is enabled, also updates the shared `StatsSnapshot` exported via
/// `/sys/class/drm/card*/device/agx_stats`.
#[versions(AGX)]
pub(crate) struct StatsChannel {
    dev: AsahiDevRef,
    ch: RxChannel<ChannelState, RawStatsMsg::ver>,
    snap: Arc<crate::stats::StatsSnapshot>,
    /// Last raw sample of every statistics kind, shared with the export
    /// through `crate::stats_raw`.
    raw: Arc<SpinLock<RawStatsSnapshot>>,
    /// Utilization-weighted `busy_ns` integration across `Utilization`
    /// windows. All stats timestamps run on the chip base clock
    /// (`HwConfig::base_clock_hz`, 24 MHz on every supported SoC), not
    /// nanoseconds.
    busy: crate::stats_busy::BusyIntegrator,
    gpu: Option<Arc<dyn gpu::GpuManager>>,
}

#[versions(AGX)]
impl StatsChannel::ver {
    /// Allocate a new Statistics channel.
    pub(crate) fn new(
        dev: AsahiDevice,
        alloc: &mut gpu::KernelAllocators,
        snap: Arc<crate::stats::StatsSnapshot>,
        raw: Arc<SpinLock<RawStatsSnapshot>>,
        ts_hz: u64,
    ) -> Result<StatsChannel::ver> {
        Ok(StatsChannel::ver {
            dev: dev.clone(),
            ch: RxChannel::<ChannelState, RawStatsMsg::ver>::new(alloc, 0x100)?,
            snap,
            raw,
            busy: crate::stats_busy::BusyIntegrator::new(ts_hz),
            gpu: None,
        })
    }

    /// Registers the manager that owns firmware objects retired by power events.
    pub(crate) fn set_manager(&mut self, gpu: Arc<dyn gpu::GpuManager>) {
        self.gpu = Some(gpu);
    }

    /// Returns the raw `ChannelRing` structure to pass to firmware.
    pub(crate) fn to_raw(&self) -> raw::ChannelRing<ChannelState, RawStatsMsg::ver> {
        self.ch.ring.to_raw()
    }

    /// Polls for new statistics messages on this ring.
    pub(crate) fn poll(&mut self) {
        let mut power = PowerTransitionBatch::default();

        while let Some(msg) = self.ch.get(0) {
            // SAFETY: The raw view is always valid for all bit patterns.
            let tag = unsafe { msg.raw.0 };
            match tag {
                0..=STATS_MAX::ver => {
                    // SAFETY: Since we have checked the tag to be in range,
                    // accessing the enum view is valid.
                    let msg = unsafe { msg.msg };
                    cls_dev_dbg!(StatsCh, self.dev, "Stats: {:?}\n", msg);
                    self.record_raw(&msg);

                    let export = module_parameters::stats_export.value() != 0;
                    match &msg {
                        StatsMsg::ver::Utilization {
                            timestamp,
                            util1,
                            util2,
                            util3,
                            util4,
                        } => {
                            let util = [*util1, *util2, *util3, *util4]
                                .into_iter()
                                .max()
                                .unwrap_or(0)
                                .min(100);
                            #[cfg(CONFIG_APPLE_PMP_REPORT)]
                            let (start, hz) = self.busy.window_clock(timestamp.0);
                            let busy = self.busy.utilization(timestamp.0, util);
                            // SAFETY: both inputs describe the same completed window.
                            #[cfg(CONFIG_APPLE_PMP_REPORT)]
                            unsafe {
                                kernel::bindings::apple_pmp_floor_gpu_account(
                                    start, timestamp.0, hz, busy, util,
                                )
                            };
                            if export {
                                self.snap.util1.store(*util1, Ordering::Relaxed);
                                self.snap.util2.store(*util2, Ordering::Relaxed);
                                self.snap.util3.store(*util3, Ordering::Relaxed);
                                self.snap.util4.store(*util4, Ordering::Relaxed);
                                if busy != 0 {
                                    self.snap.busy_ns.fetch_add(busy, Ordering::Relaxed);
                                }
                            }
                        }
                        StatsMsg::ver::PowerOn { .. } | StatsMsg::ver::PowerOff { .. } => {
                            if matches!(&msg, StatsMsg::ver::PowerOn { .. }) {
                                power.power_on();
                            } else {
                                power.power_off();
                            }
                            self.busy.power_changed();
                            // SAFETY: a power transition closes the previous window.
                            #[cfg(CONFIG_APPLE_PMP_REPORT)]
                            unsafe { kernel::bindings::apple_pmp_floor_gpu_account(0, 0, 0, 0, 0) };
                        }
                        _ => {}
                    }

                    if export {
                        match &msg {
                            StatsMsg::ver::PowerState { pstate, .. } => {
                                self.snap.pstate.store(*pstate, Ordering::Relaxed);
                            }
                            StatsMsg::ver::AvgPower { avg_power, .. } => {
                                self.snap.avg_power_mw.store(*avg_power, Ordering::Relaxed);
                            }
                            StatsMsg::ver::Temperature {
                                raw_value, scale, ..
                            } => {
                                self.snap
                                    .temperature_raw
                                    .store(*raw_value, Ordering::Relaxed);
                                self.snap.temperature_scale.store(*scale, Ordering::Relaxed);
                            }
                            _ => {}
                        }
                    }
                }
                _ => {
                    // SAFETY: The raw view is always valid for all bit patterns.
                    pr_warn!("Unknown stats message: {:?}\n", unsafe { msg.raw });
                }
            }
        }

        // Only the final transition in this batch is a release boundary. In
        // particular, an old PowerOff followed by PowerOn must not release
        // objects retired while the GPU is live again.
        if power.ends_powered_off() {
            match self.gpu.as_ref() {
                Some(gpu) => gpu.fw_power_off(),
                None => dev_crit!(
                    self.dev.as_ref(),
                    "StatsChannel: No GPU manager available!\n"
                ),
            }
        }
    }

    /// Record one statistics message in the raw per-device snapshot.
    ///
    /// The firmware words are stored exactly as they arrived: no unit is
    /// assumed, nothing is scaled and no metric is derived from them.
    fn record_raw(&mut self, msg: &StatsMsg::ver) {
        let stamp = crate::stats_raw::monotonic_ns();
        let mut snap = self.raw.lock();
        snap.note_message();
        match msg {
            StatsMsg::ver::Power { power, .. } => snap.set_power(power.0, stamp),
            StatsMsg::ver::PowerOn { off_time, .. } => snap.set_power_on(off_time.0, stamp),
            StatsMsg::ver::PowerOff { on_time, .. } => snap.set_power_off(on_time.0, stamp),
            StatsMsg::ver::Utilization {
                timestamp,
                util1,
                util2,
                util3,
                util4,
            } => snap.set_utilization(timestamp.0, [*util1, *util2, *util3, *util4], stamp),
            StatsMsg::ver::AvgPower {
                active_cs,
                unk2,
                unk3,
                unk4,
                avg_power,
            } => snap.set_avg_power(active_cs.0, [*unk2, *unk3, *unk4], *avg_power, stamp),
            StatsMsg::ver::Temperature {
                raw_value,
                scale,
                tmin,
                tmax,
                ..
            } => snap.set_temperature(*raw_value, *scale, *tmin, *tmax, stamp),
            StatsMsg::ver::PowerState {
                timestamp,
                last_busy_ts,
                active,
                poweroff,
                unk1,
                pstate,
                unk2,
                unk3,
            } => snap.set_power_state(
                timestamp.0,
                last_busy_ts.0,
                *active,
                *poweroff,
                *unk1,
                *pstate,
                *unk2,
                *unk3,
                stamp,
            ),
            StatsMsg::ver::FwBusy { timestamp, busy } => {
                snap.set_fw_busy(timestamp.0, *busy, stamp)
            }
            StatsMsg::ver::PState {
                ps_min,
                unk1,
                ps_max,
                unk2,
                ..
            } => snap.set_pstate(*ps_min, *unk1, *ps_max, *unk2, stamp),
            StatsMsg::ver::TempSensor {
                sensor_id,
                raw_value,
                scale,
                tmin,
                tmax,
                ..
            } => snap.set_temp_sensor(*sensor_id, *raw_value, *scale, *tmin, *tmax, stamp),
            // The remaining tags are not decoded by the driver.
            _ => {}
        }
    }

    /// Resets channel pointers to 0 before a cold firmware restart.
    pub(crate) fn reset(&mut self) {
        self.ch.reset();
    }
}

#[kunit_tests(asahi_agx_context_release)]
mod tests {
    use super::PowerTransitionBatch;

    #[test]
    fn power_off_is_release_boundary() {
        let mut batch = PowerTransitionBatch::default();
        batch.power_off();
        assert!(batch.ends_powered_off());
    }

    #[test]
    fn later_power_on_cancels_release() {
        let mut batch = PowerTransitionBatch::default();
        batch.power_off();
        batch.power_on();
        assert!(!batch.ends_powered_off());
    }

    #[test]
    fn final_power_off_wins() {
        let mut batch = PowerTransitionBatch::default();
        batch.power_on();
        batch.power_off();
        assert!(batch.ends_powered_off());
    }
}
