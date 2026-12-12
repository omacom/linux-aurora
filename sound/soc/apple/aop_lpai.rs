// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! The low-power microphone (`lpai`) of the PDM AOP audio firmware
//!
//! A capture-only PCM next to the high-power array, on the same card (device
//! 1, "LPMic", see Documentation/sound/soc/apple-microphones.rst).  The
//! low-power microphone is the always-available microphone the firmware runs
//! for listening.  It is a developer device, reached through ALSA behind its
//! own capture indicator; desktops never list it as an input.
//!
//! On T8112 and T6000 class firmware the samples come inline in the audio
//! service's own reports (EPIC report subtype 0xee).  Each report is a packet
//! with the absolute producer byte count at its end and the interleaved
//! samples of the span that ends there; the stream format (rate, channels,
//! bytes per channel) is the device's property 302.  There is no DMA engine
//! and no host ring the firmware writes: the driver copies every packet into
//! the ALSA buffer.  `runn` and `idle` power requests (property 202) start and
//! stop the producer, and property 200 reads the state back.
//!
//! T6041 firmware produces into a host ring instead.  The AP allocates it on
//! the audio node's own DART stream (the I/O buffer device's stream) and
//! hands its address and size to the firmware's I/O buffer device `adpx`
//! (property 300), once per AOP lifetime.  `lpai` property 301 is the stream
//! format and 302 the ring geometry (ring frames, frames per report); the
//! firmware's property-change reports (EPIC subtype 0x20, property 305) carry
//! the producer position in the same fields as the T8140 ring's.  The first
//! report after a start only sets the position, so audio from before the start
//! is never copied.
//!
//! T6050 firmware takes the ring the T8140 way: its I/O buffer device belongs
//! to the secure side, which Linux replaces by binding the ring over the AOP's
//! setup port ([`AOP::source_ring`]), on the audio node's DART stream.  The
//! properties and reports are T6041's.
//!
//! Samples the driver cannot deliver in order (a producer that lapped the
//! consumer, stepped back, or skipped ahead) are a capture overrun: the
//! stream stops with an xrun, as for any capture device that lost data, and
//! the application's prepare restarts it at the producer.
//!
//! Copyright (C) 2026 The Aurora Silicon Contributors
//!
//! Built into snd-soc-t8152-aop-audio as well (`--cfg aop_lpai_shared`), for
//! T6050; its KUnit suite runs from snd-soc-aop.

// The inline and T6041 constructors are snd-soc-aop's alone.
#![cfg_attr(aop_lpai_shared, allow(dead_code))]

use core::{ffi::c_void, mem, ptr, slice};

use crate::aop_mic as mic;
use kernel::{
    bindings,
    device,
    new_mutex,
    new_spinlock,
    prelude::*,
    soc::apple::aop::{from_fourcc, EPICService, ReportListener, SourceRing, AOP},
    sync::{
        aref::ARef,
        atomic::{Acquire, Atomic, AtomicFlag, Relaxed, Release},
        Arc,
        ArcBorrow,
        Mutex,
        SpinLock, //
    },
    types::ForeignOwnable,
    workqueue::{self, impl_has_work, new_work, Work, WorkItem},
};

// The display indicator gate and PCM owner of the module this is built into.
unsafe extern "C" {
    #[cfg_attr(not(aop_lpai_shared), link_name = "apple_aop_lpai_indicator_set")]
    #[cfg_attr(aop_lpai_shared, link_name = "apple_t8152_lpai_indicator_set")]
    fn lpai_indicator_set(dev: *mut c_void, on: bool) -> i32;
    #[cfg_attr(not(aop_lpai_shared), link_name = "apple_aop_lpai_pcm_owner")]
    #[cfg_attr(aop_lpai_shared, link_name = "apple_t8152_lpai_pcm_owner")]
    fn lpai_pcm_owner(dev: *mut c_void, pcm: *mut c_void) -> i32;
}

const EPIC_SUBTYPE_WRAPPED_CALL: u16 = 0x20;
/// The audio service's report that carries low-power microphone samples.
pub(crate) const EPIC_SUBTYPE_LPAI_SAMPLES: u16 = 0xee;
/// The T6041 firmware's property-change reports, which carry the ring producer position.
const EPIC_SUBTYPE_PROPERTY_CHANGE: u16 = 0x20;
const CALLTYPE_AUDIO_ATTACH_DEVICE: u32 = 0xc3000002;
const CALLTYPE_AUDIO_GET_PROP: u32 = 0xc3000004;
const CALLTYPE_AUDIO_SET_PROP: u32 = 0xc3000005;
const AUDIO_DEV_LPAI: u32 = from_fourcc(b"lpai");
/// The T6041 I/O buffer device: takes the host ring the low-power microphone produces into.
const AUDIO_DEV_IO_BUFFER: u32 = from_fourcc(b"adpx");
/// kIOReturnBusy from the firmware: the device is already attached.
const AUDIO_RET_BUSY: u32 = 0xe00002d5;

/// Property 200: the device's current power state (a FourCC).
const PROP_POWER_STATE: u32 = 200;
/// Property 202: a power request ([`PowerRequest`]).
const PROP_POWER_REQUEST: u32 = 202;
/// Property 302: the stream format of the inline samples ([`StreamFormat`]).
const PROP_STREAM_FORMAT: u32 = 302;
/// T6041: `adpx` property 300, the host ring ([`IoBufferBinding`]).
const PROP_IO_BUFFER: u32 = 300;
/// T6041: `lpai` property 301, the stream format (as the inline firmware's 302).
const PROP_RING_FORMAT: u32 = 301;
/// `lpai` property 300 of the ring firmware: the supported, enabled and
/// history channel masks.
// The T6050 constructor's (snd-soc-t8152-aop-audio).
#[cfg_attr(not(aop_lpai_shared), allow(dead_code))]
const PROP_CHANNEL_CONTROL: u32 = 300;
/// Three microphones: ADT /product/audio supportedChannels, enabledChannels
/// and historyChannels are all 7 on J616s and K114s.
#[cfg_attr(not(aop_lpai_shared), allow(dead_code))]
const CHANNEL_MASK: u32 = 7;
/// T6041: `lpai` property 302, the ring geometry: clock domain, a reserved
/// word, the ring's frames and the frames per producer report.
const PROP_RING_GEOMETRY: u32 = 302;
const GEOMETRY_RING_FRAMES: usize = 0x08;
const GEOMETRY_REPORT_FRAMES: usize = 0x10;
/// T6041: the stream status property whose changes report the producer.
const PROP_STREAM_STATUS: u32 = 305;
const POWER_STATE_RUN: u32 = from_fourcc(b"runn");
const POWER_STATE_IDLE: u32 = from_fourcc(b"idle");
/// The power request's parameter for an input device.
const POWER_PARAM_INPUT: u32 = 1;

/// Inline sample report: the outer packet carries the absolute, exclusive
/// producer byte count; the inner audio packet its kind, its total length
/// (header included) and then the samples.
const REPORT_PRODUCER_END: usize = 0x08;
const REPORT_INNER: usize = 0x14;
const INNER_KIND: usize = 0x04;
const INNER_PACKET_BYTES: usize = 0x1c;
const INNER_HEADER_BYTES: usize = 0x24;
/// Inner packet kind of a report that carries live samples (the others are
/// stream events, hardware errors and history records).
const INNER_KIND_SAMPLES: u32 = 1;

/// T6041 property-change report: an envelope magic, the property and the
/// length of its status, then the status words, among them the index of the
/// last completed frame and the ring's write cursor in bytes.
const CHANGE_MAGIC: usize = 0x24;
const CHANGE_PROPERTY: usize = 0x30;
const CHANGE_STATUS_BYTES: usize = 0x34;
const STATUS_LAST_FRAME: usize = 0x40;
const STATUS_RING_CURSOR: usize = 0x60;
const CHANGE_REPORT_MIN: usize = 0x68;
const PROPERTY_CHANGE_MAGIC: u32 = from_fourcc(b"pchg");
const STREAM_STATUS_BYTES: u32 = 48;

/// Firmware power requests carry a timestamp in the 24 MHz always-on
/// timebase; the architected counter may run at a different rate.
const AOP_TIMEBASE_HZ: u64 = 24_000_000;

/// The ALSA side: periods of 10 ms to 64 KiB (and never shorter than one
/// firmware report, see [`period_range`]), and a preallocated buffer that
/// holds several seconds of the largest format the firmware describes.
const PERIOD_MS_MIN: u32 = 10;
const PERIOD_BYTES_MAX: usize = 0x10000;
const BUFFER_BYTES_MAX: usize = 512 * 1024;
const PERIODS_MIN: u32 = 2;
/// T6041: the longest host ring the driver allocates, in seconds of the
/// ring's own format.  The firmware describes four seconds; the limit leaves
/// four times that, at any rate and channel count.
const RING_SECONDS_MAX: u64 = 16;
/// T6041: a ceiling on the ring whatever the format, above four seconds of
/// the fastest format the PCM offers ([`PERIOD_BYTES_MAX`] per
/// [`PERIOD_MS_MIN`]).
const RING_BYTES_MAX: usize = 64 << 20;

/// Warning classes, one message per class and driver instance.
const WARN_MALFORMED: usize = 0;
const WARN_LOST: usize = 1;
const WARN_BACKWARDS: usize = 2;
const WARN_CURSOR: usize = 3;
const WARN_COUNT: usize = 4;

fn le_u32(buf: &[u8], off: usize) -> Option<u32> {
    let b = buf.get(off..off.checked_add(4)?)?;
    Some(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}

fn le_u64(buf: &[u8], off: usize) -> Option<u64> {
    let b = buf.get(off..off.checked_add(8)?)?;
    Some(u64::from_le_bytes([
        b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
    ]))
}

fn aop_counter_ticks(counter: u64, frequency: u64) -> Result<u64> {
    if frequency == 0 || frequency > u64::from(u32::MAX) {
        return Err(EINVAL);
    }
    let seconds = counter / frequency;
    let remainder = (counter % frequency) * AOP_TIMEBASE_HZ / frequency;
    seconds
        .checked_mul(AOP_TIMEBASE_HZ)
        .and_then(|ticks| ticks.checked_add(remainder))
        .ok_or(EOVERFLOW)
}

fn aop_timestamp() -> Result<u64> {
    // SAFETY: both helpers read the architected timer and take no arguments.
    let (counter, rate) = unsafe { (bindings::arch_timer_counter(), bindings::arch_timer_rate()) };
    aop_counter_ticks(counter, u64::from(rate))
}

#[repr(C, packed(4))]
#[derive(Clone, Copy, Default)]
struct AudioAttachDevice {
    _zero0: u32,
    unk0: u32,
    calltype: u32,
    _zero1: [u8; 16],
    _cookie: u32,
    len: u64,
    dev_id: u32,
    _zero2: u32,
}

impl AudioAttachDevice {
    fn new(dev_id: u32) -> Self {
        Self {
            unk0: 0xffffffff,
            calltype: CALLTYPE_AUDIO_ATTACH_DEVICE,
            len: 0x2c,
            dev_id,
            ..Self::default()
        }
    }
}

/// `lpai` property 300 ([`PROP_CHANNEL_CONTROL`]).
#[cfg_attr(not(aop_lpai_shared), allow(dead_code))]
#[repr(C, packed(4))]
#[derive(Clone, Copy, Default)]
struct ChannelControl {
    supported: u32,
    enabled: u32,
    history: u32,
}

/// What a ring firmware describes of its ring, see [`LpaiCapture::ring_layout`].
struct RingLayout {
    format: StreamFormat,
    frames: u64,
    quantum: u64,
    ring_bytes: usize,
    report_bytes: usize,
}

/// T6041 `adpx` property 300: the ring's first IOVA and its length.
#[repr(C, packed(4))]
#[derive(Clone, Copy, Default)]
struct IoBufferBinding {
    iova: u64,
    bytes: u64,
}

#[repr(C, packed(4))]
#[derive(Clone, Copy, Default)]
struct AudioGetDeviceProp {
    _zero0: u32,
    unk0: u32,
    calltype: u32,
    _zero1: [u8; 16],
    _pad0: u32,
    len: u64,
    dev_id: u32,
    modifier: u32,
    /// As the T8140 driver sends it.
    unk6: u32,
}

impl AudioGetDeviceProp {
    fn new(dev_id: u32, modifier: u32) -> Self {
        Self {
            unk0: 0xffffffff,
            calltype: CALLTYPE_AUDIO_GET_PROP,
            len: 0x30,
            dev_id,
            modifier,
            unk6: 1,
            ..Self::default()
        }
    }
}

#[repr(C, packed(4))]
#[derive(Clone, Copy, Default)]
struct AudioSetDeviceProp<T: Copy + Default> {
    _zero0: u32,
    unk0: u32,
    calltype: u32,
    _zero1: [u8; 16],
    _pad0: u32,
    len: u64,
    dev_id: u32,
    modifier: u32,
    len2: u32,
    data: T,
}

impl<T: Copy + Default> AudioSetDeviceProp<T> {
    fn new(dev_id: u32, modifier: u32, data: T) -> Self {
        Self {
            unk0: 0xffffffff,
            calltype: CALLTYPE_AUDIO_SET_PROP,
            len: mem::size_of::<T>() as u64 + 0x30,
            dev_id,
            modifier,
            len2: mem::size_of::<T>() as u32,
            data,
            ..Self::default()
        }
    }
}

/// Property 202: the device, a per-device request sequence, the request time
/// in the 24 MHz timebase, the target state FourCC and the parameter (1 for
/// an input device).
#[repr(C, packed(4))]
#[derive(Clone, Copy, Default)]
struct PowerRequest {
    dev_id: u32,
    sequence: u32,
    timestamp: u64,
    _zero0: u32,
    state: u32,
    param: u32,
    _zero1: [u8; 20],
}

static_assert!(mem::size_of::<PowerRequest>() == 48);

/// The stream format property (302 of the inline-sample firmware, 301 of the
/// T6041 one): a non-zero sample-format selector, the rate, the channels per
/// frame and the bytes per channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct StreamFormat {
    pub(crate) rate: u32,
    pub(crate) channels: u32,
    /// The bytes each sample takes in a frame.
    pub(crate) bytes_per_channel: u32,
    /// The significant bits of a sample, most-significant aligned.
    pub(crate) valid_bits: u32,
}

/// The T6041 stream format (`lpai` property 301) gives the sample's valid
/// bytes; the ring holds every sample in a 4-byte container, most-significant
/// aligned (24 valid bits over a zero low byte), so a frame is four bytes per
/// channel.  The ring geometry and the producer cursor are checked against
/// that frame size.
const RING_CONTAINER_BYTES: u32 = 4;

impl StreamFormat {
    /// Decodes the inline firmware's 16-byte property, whose last word is the
    /// sample size; `None` for a format this driver cannot present.
    pub(crate) fn parse(prop: &[u8]) -> Option<Self> {
        let bytes = le_u32(prop, 0xc)?;
        Self::new(prop, bytes, bytes)
    }

    /// Decodes the T6041 property, whose last word is the valid bytes of a
    /// sample in its 4-byte container.
    pub(crate) fn parse_ring(prop: &[u8]) -> Option<Self> {
        let valid = le_u32(prop, 0xc)?;
        Self::new(prop, RING_CONTAINER_BYTES, valid)
    }

    fn new(prop: &[u8], bytes: u32, valid: u32) -> Option<Self> {
        let selector = le_u32(prop, 0x0)?;
        let fmt = Self {
            rate: le_u32(prop, 0x4)?,
            channels: le_u32(prop, 0x8)?,
            bytes_per_channel: bytes,
            valid_bits: valid.checked_mul(8)?,
        };
        if selector == 0
            || fmt.rate == 0
            || fmt.channels == 0
            || fmt.channels > 8
            || valid == 0
            || valid > bytes
        {
            return None;
        }
        fmt.alsa_format()?;
        // The PCM's period range must exist for the format.
        fmt.period_bytes_min()?;
        Some(fmt)
    }

    pub(crate) fn frame_bytes(&self) -> usize {
        (self.channels * self.bytes_per_channel) as usize
    }

    /// The bytes of the shortest period, [`PERIOD_MS_MIN`] of whole frames;
    /// `None` when that is no frame at all or more than the longest period
    /// ([`PERIOD_BYTES_MAX`]), so that the PCM would have no valid period.
    fn period_bytes_min(&self) -> Option<usize> {
        let frames = u64::from(self.rate).checked_mul(u64::from(PERIOD_MS_MIN))? / 1000;
        let frame = self.channels.checked_mul(self.bytes_per_channel)?;
        let bytes = frames.checked_mul(u64::from(frame))?;
        usize::try_from(bytes)
            .ok()
            .filter(|b| (1..=PERIOD_BYTES_MAX).contains(b))
    }

    /// Signed little-endian PCM of the container width.
    fn alsa_format(&self) -> Option<u64> {
        match self.bytes_per_channel {
            2 => Some(bindings::BINDINGS_SNDRV_PCM_FMTBIT_S16_LE),
            4 => Some(bindings::BINDINGS_SNDRV_PCM_FMTBIT_S32_LE),
            _ => None,
        }
    }
}

/// A valid inline sample report: the absolute byte range it covers and where
/// its samples sit in the report.
#[derive(Debug, PartialEq, Eq)]
pub(crate) struct SampleSpan {
    pub(crate) start: u64,
    pub(crate) end: u64,
    pub(crate) offset: usize,
    pub(crate) len: usize,
}

#[derive(Debug, PartialEq, Eq)]
pub(crate) enum ReportError {
    /// Not a sample packet (another kind): not an error.
    NotSamples,
    Malformed,
}

/// Checks every length before it is used: the inner packet must fit the
/// report, the samples must be whole frames and lie within the producer
/// count.
pub(crate) fn parse_sample_report(
    report: &[u8],
    frame_bytes: usize,
) -> core::result::Result<SampleSpan, ReportError> {
    let end = le_u64(report, REPORT_PRODUCER_END).ok_or(ReportError::Malformed)?;
    let kind = le_u32(report, REPORT_INNER + INNER_KIND).ok_or(ReportError::Malformed)?;
    let packet = le_u32(report, REPORT_INNER + INNER_PACKET_BYTES).ok_or(ReportError::Malformed)?;
    if kind != INNER_KIND_SAMPLES {
        return Err(ReportError::NotSamples);
    }
    let packet = packet as usize;
    if packet < INNER_HEADER_BYTES || packet > report.len() - REPORT_INNER {
        return Err(ReportError::Malformed);
    }
    let len = packet - INNER_HEADER_BYTES;
    if frame_bytes == 0 || len % frame_bytes != 0 || len as u64 > end {
        return Err(ReportError::Malformed);
    }
    Ok(SampleSpan {
        start: end - len as u64,
        end,
        offset: REPORT_INNER + INNER_HEADER_BYTES,
        len,
    })
}

/// A T6041 producer report: the absolute producer byte count and the ring's
/// write cursor, `None` unless it is a well-formed stream-status change.
pub(crate) fn parse_ring_report(report: &[u8], frame_bytes: usize) -> Option<(u64, u64)> {
    if report.len() < CHANGE_REPORT_MIN
        || le_u32(report, CHANGE_MAGIC)? != PROPERTY_CHANGE_MAGIC
        || le_u32(report, CHANGE_PROPERTY)? != PROP_STREAM_STATUS
        || le_u32(report, CHANGE_STATUS_BYTES)? != STREAM_STATUS_BYTES
    {
        return None;
    }
    let absolute = le_u64(report, STATUS_LAST_FRAME)?
        .checked_add(1)?
        .checked_mul(frame_bytes as u64)?;
    Some((absolute, le_u64(report, STATUS_RING_CURSOR)?))
}

/// What the consumer at `copied` does with a ring producer position.
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum RingStep {
    /// The first report after a start: take the position without copying.
    Start,
    /// The producer stepped back or lapped the consumer: samples are lost.
    Lost,
    Copy(usize),
}

/// The bytes of a host ring of `frames` frames of `format` that reports its
/// producer every `quantum` frames; `None` for a geometry the driver does not
/// take: an empty ring, one longer than [`RING_SECONDS_MAX`] of the format or
/// larger than [`RING_BYTES_MAX`], or a report interval that is zero or more
/// than half the ring.
pub(crate) fn ring_geometry(format: &StreamFormat, frames: u64, quantum: u64) -> Option<usize> {
    let frames_max = u64::from(format.rate).checked_mul(RING_SECONDS_MAX)?;
    let frame_bytes = u64::try_from(format.frame_bytes()).ok()?;
    let bytes = usize::try_from(frames.checked_mul(frame_bytes)?).ok()?;
    if bytes == 0
        || frames > frames_max
        || bytes > RING_BYTES_MAX
        || quantum == 0
        || quantum > frames / 2
    {
        return None;
    }
    Some(bytes)
}

/// The PCM's period range in bytes, `(min, max)`, for `format` when the
/// firmware hands the samples over `report_bytes` at a time (0: in reports of
/// any size, the inline stream).  A period is at least [`PERIOD_MS_MIN`] of
/// frames and at least one report: the producer moves a whole report at once,
/// so a buffer of [`PERIODS_MIN`] periods always has room for the next report
/// while the application reads the last one.  A shorter buffer could never
/// take a report and would overrun on every one.  `None` when no buffer of
/// [`PERIODS_MIN`] periods fits [`BUFFER_BYTES_MAX`].
pub(crate) fn period_range(format: &StreamFormat, report_bytes: usize) -> Option<(usize, usize)> {
    let min = format.period_bytes_min()?.max(report_bytes);
    if min.checked_mul(PERIODS_MIN as usize)? > BUFFER_BYTES_MAX {
        return None;
    }
    Some((min, PERIOD_BYTES_MAX.max(min)))
}

/// A step of a full ALSA buffer or more is lost too: copying it would wrap
/// the buffer over what was just copied, and the pointer would advance by
/// less than the producer did.
pub(crate) fn ring_step(
    copied: Option<u64>,
    absolute: u64,
    ring_bytes: usize,
    buffer_bytes: usize,
) -> RingStep {
    match copied {
        None => RingStep::Start,
        Some(c)
            if absolute >= c
                && absolute - c < ring_bytes as u64
                && absolute - c < buffer_bytes as u64 =>
        {
            RingStep::Copy((absolute - c) as usize)
        }
        Some(_) => RingStep::Lost,
    }
}

/// What a sample span means for a consumer at `copied`.
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum Continuity {
    /// Copy the span from `skip` bytes in (already copied).
    Copy { skip: usize },
    /// The span starts after what was copied: the samples between are lost.
    Gap,
    /// The whole span is older than what was copied.
    Stale,
}

pub(crate) fn continuity(copied: Option<u64>, span: &SampleSpan) -> Continuity {
    match copied {
        None => Continuity::Copy { skip: 0 },
        Some(c) if span.end <= c => Continuity::Stale,
        Some(c) if span.start > c => Continuity::Gap,
        Some(c) => Continuity::Copy {
            skip: (c - span.start) as usize,
        },
    }
}

/// Copies `src` into the ALSA ring buffer at `hw_ptr`, wrapping; returns the
/// new pointer.
///
/// # Safety
///
/// `dma_area` must point to `buffer_bytes` writable bytes, `hw_ptr` must be
/// below `buffer_bytes`, and the buffer must stay mapped for the call.
unsafe fn copy_into(dma_area: *mut u8, buffer_bytes: usize, hw_ptr: usize, src: &[u8]) -> usize {
    let mut dst = hw_ptr;
    let mut left = src;
    while !left.is_empty() {
        let n = left.len().min(buffer_bytes - dst);
        // SAFETY: dst + n <= buffer_bytes by the caller's contract.
        unsafe { ptr::copy_nonoverlapping(left.as_ptr(), dma_area.add(dst), n) };
        left = &left[n..];
        dst = (dst + n) % buffer_bytes;
    }
    dst
}

struct StreamState {
    substream: *mut bindings::snd_pcm_substream,
    /// Absolute producer byte count already copied into the ALSA buffer.
    copied: Option<u64>,
    hw_ptr_bytes: usize,
    period_acc: usize,
    period_bytes: usize,
    buffer_bytes: usize,
}

// SAFETY: the substream pointer is only dereferenced under the spinlock that
// holds this state, while ALSA keeps the substream alive: open sets it and
// close clears it under the same lock.
unsafe impl Send for StreamState {}

/// Where the samples come from.
enum Source {
    /// In the sample reports themselves.
    Inline,
    /// In a host ring of `ring_bytes` the firmware produces into,
    /// `report_bytes` at a time.
    Ring { ring: Arc<SourceRing>, ring_bytes: usize, report_bytes: usize },
}

/// The low-power microphone capture of one AOP audio device.
#[pin_data]
pub(crate) struct LpaiCapture {
    dev: ARef<device::Device>,
    adata: Arc<dyn AOP>,
    service: EPICService,
    format: StreamFormat,
    /// The PCM's period range in bytes, see [`period_range`].
    periods: (usize, usize),
    source: Source,
    /// The report subtype the listener takes.
    subtype: u16,
    /// The power request's device field: `lpai` on the inline firmware, 0 on T6041.
    power_dev_id: u32,
    sequence: Atomic<u32>,
    /// The PCM holds `runn`.
    powered: AtomicFlag,
    indicator_held: AtomicFlag,
    stop_pending: AtomicFlag,
    #[pin]
    stop_work: Work<Self>,
    /// Closes work submission before detach flushes it.
    #[pin]
    stop_enabled: SpinLock<bool>,
    /// The stream is triggered (set and cleared under the ALSA stream lock,
    /// read by the report path).
    running: AtomicFlag,
    /// Stored with release after the frames before it are in the ALSA
    /// buffer, loaded with acquire by the pointer callback.
    hw_ptr_frames: Atomic<u32>,
    warnings: [AtomicFlag; WARN_COUNT],
    /// Serializes indicator ownership and the firmware power commands.
    #[pin]
    power: Mutex<()>,
    #[pin]
    stream: SpinLock<StreamState>,
}

impl_has_work! {
    impl HasWork<Self> for LpaiCapture { self.stop_work }
}

impl WorkItem for LpaiCapture {
    type Pointer = Arc<Self>;

    fn run(this: Arc<Self>) {
        let _power = this.power.lock();
        if this.stop_pending.load(Acquire) {
            if let Err(err) = this.stop_gated_capture() {
                dev_err!(this.dev, "lpai: indicator held after stop failed: {:?}\n", err);
            }
        }
    }
}

impl LpaiCapture {
    fn wrapped_call<T>(&self, data: &T) -> Result<u32> {
        // SAFETY: T is a plain packed firmware record.
        let bytes =
            unsafe { slice::from_raw_parts(ptr::from_ref(data).cast::<u8>(), mem::size_of::<T>()) };
        self.adata
            .epic_call(&self.service, EPIC_SUBTYPE_WRAPPED_CALL, bytes)
    }

    /// Reads property `modifier` of `lpai`; the reply is the property length
    /// followed by its bytes, returned without the length.
    fn get_prop(
        adata: &Arc<dyn AOP>,
        service: &EPICService,
        dev: &device::Device,
        modifier: u32,
        len: usize,
    ) -> Result<KVec<u8>> {
        let req = AudioGetDeviceProp::new(AUDIO_DEV_LPAI, modifier);
        // SAFETY: the request is a plain packed firmware record.
        let bytes = unsafe {
            slice::from_raw_parts(ptr::from_ref(&req).cast::<u8>(), mem::size_of_val(&req))
        };
        let (retcode, ret) =
            adata.epic_call_ret(service, EPIC_SUBTYPE_WRAPPED_CALL, bytes, 4 + len)?;
        if retcode != 0 {
            dev_err!(dev, "lpai property {} refused: {:#x}\n", modifier, retcode);
            return Err(EIO);
        }
        if ret.len() < 4 + len || le_u32(&ret, 0) != Some(len as u32) {
            dev_err!(dev, "lpai property {}: unexpected reply\n", modifier);
            return Err(EIO);
        }
        let mut out = KVec::with_capacity(len, GFP_KERNEL)?;
        out.extend_from_slice(&ret[4..4 + len], GFP_KERNEL)?;
        Ok(out)
    }

    /// Reads the stream format and registers the sample listener.  `lpai` is
    /// already attached and its channel control set (the high-power array's
    /// setup needs both).  A firmware without the inline stream yields
    /// `Ok(None)`: the card then has only the array.
    pub(crate) fn new_inline(
        dev: &ARef<device::Device>,
        adata: &Arc<dyn AOP>,
        service: EPICService,
    ) -> Result<Option<Arc<Self>>> {
        let prop = match Self::get_prop(adata, &service, dev, PROP_STREAM_FORMAT, 16) {
            Ok(p) => p,
            Err(_) => return Ok(None),
        };
        let Some(format) = StreamFormat::parse(&prop) else {
            dev_warn!(dev, "lpai: unsupported stream format, no low-power PCM\n");
            return Ok(None);
        };
        dev_dbg!(
            dev,
            "lpai: {} Hz, {} channels, {} bytes per channel\n",
            format.rate,
            format.channels,
            format.bytes_per_channel
        );
        Self::register(dev, adata, service, format, Source::Inline, EPIC_SUBTYPE_LPAI_SAMPLES, AUDIO_DEV_LPAI)
            .map(Some)
    }

    /// Reads a ring firmware's ring geometry (302) and stream format (301).
    /// The geometry is read before the ring is bound so the ring has exactly
    /// the size the firmware describes (frames times frame bytes); a ring
    /// beyond [`ring_geometry`]'s limits is refused before anything is
    /// allocated.  A format or report size the PCM cannot carry yields
    /// `Ok(None)`.
    fn ring_layout(
        dev: &ARef<device::Device>,
        adata: &Arc<dyn AOP>,
        service: &EPICService,
    ) -> Result<Option<RingLayout>> {
        let geo = Self::get_prop(adata, service, dev, PROP_RING_GEOMETRY, 24)?;
        let prop = Self::get_prop(adata, service, dev, PROP_RING_FORMAT, 16)?;
        let Some(format) = StreamFormat::parse_ring(&prop) else {
            dev_warn!(
                dev,
                "lpai: unsupported stream format ({} Hz, {} channels, {} bytes), no low-power PCM\n",
                le_u32(&prop, 0x4).unwrap_or(0),
                le_u32(&prop, 0x8).unwrap_or(0),
                le_u32(&prop, 0xc).unwrap_or(0)
            );
            return Ok(None);
        };
        let frames = le_u64(&geo, GEOMETRY_RING_FRAMES).ok_or(EIO)?;
        let quantum = le_u64(&geo, GEOMETRY_REPORT_FRAMES).ok_or(EIO)?;
        let Some(ring_bytes) = ring_geometry(&format, frames, quantum) else {
            dev_err!(dev, "invalid lpai ring geometry: {} frames, {} per report\n", frames, quantum);
            return Err(EIO);
        };
        // A report is at most half the ring, which `ring_geometry` bounds.
        let report_bytes = quantum as usize * format.frame_bytes();
        if period_range(&format, report_bytes).is_none() {
            dev_warn!(
                dev,
                "lpai: reports of {} bytes do not fit the PCM buffer, no low-power PCM\n",
                report_bytes
            );
            return Ok(None);
        }
        Ok(Some(RingLayout { format, frames, quantum, ring_bytes, report_bytes }))
    }

    /// T6041: binds the host ring and registers the producer listener.  `lpai`
    /// is already attached with its channel masks set.  The ring is allocated
    /// on `bus`, the audio node, whose DART stream is the I/O buffer device's;
    /// a node without one yields `Ok(None)`.  The ring is sized by
    /// [`Self::ring_layout`].
    pub(crate) fn new_ring(
        bus: &device::Device<device::Bound>,
        dev: &ARef<device::Device>,
        adata: &Arc<dyn AOP>,
        service: EPICService,
        has_iommu: bool,
    ) -> Result<Option<Arc<Self>>> {
        if !has_iommu {
            return Ok(None);
        }
        let attach = AudioAttachDevice::new(AUDIO_DEV_IO_BUFFER);
        // SAFETY: the request is a plain packed firmware record.
        let bytes = unsafe {
            slice::from_raw_parts(ptr::from_ref(&attach).cast::<u8>(), mem::size_of_val(&attach))
        };
        match adata.epic_call(&service, EPIC_SUBTYPE_WRAPPED_CALL, bytes)? {
            0 | AUDIO_RET_BUSY => {}
            ret => {
                dev_err!(dev, "unable to attach the lpai I/O buffer: {:#x}\n", ret);
                return Err(EIO);
            }
        }
        let Some(RingLayout { format, frames, quantum, ring_bytes, report_bytes }) =
            Self::ring_layout(dev, adata, &service)?
        else {
            return Ok(None);
        };
        let ring = adata.bound_ring(bus, ring_bytes, &mut |iova, len| {
            let req = AudioSetDeviceProp::new(
                AUDIO_DEV_IO_BUFFER,
                PROP_IO_BUFFER,
                IoBufferBinding { iova, bytes: len },
            );
            // SAFETY: the request is a plain packed firmware record.
            let bytes = unsafe {
                slice::from_raw_parts(ptr::from_ref(&req).cast::<u8>(), mem::size_of_val(&req))
            };
            match adata.epic_call(&service, EPIC_SUBTYPE_WRAPPED_CALL, bytes)? {
                0 => Ok(()),
                ret => {
                    dev_err!(dev, "lpai ring binding refused: {:#x}\n", ret);
                    Err(EIO)
                }
            }
        })?;
        dev_dbg!(
            dev,
            "lpai: {} Hz, {} channels, ring {} frames, {} per report\n",
            format.rate,
            format.channels,
            frames,
            quantum
        );
        Self::register(
            dev,
            adata,
            service,
            format,
            Source::Ring { ring, ring_bytes, report_bytes },
            EPIC_SUBTYPE_PROPERTY_CHANGE,
            0,
        )
        .map(Some)
    }

    /// T6050: attaches `lpai`, sets its channel masks, binds the host ring over
    /// the AOP's setup port ([`AOP::source_ring`], once per AOP lifetime) and
    /// registers the producer listener.  The ring is allocated on `bus`, the
    /// audio node, whose DART stream the firmware produces into.  Fails with
    /// `ENODEV` on firmware without a setup port or whose setup port does not
    /// announce the source endpoint.
    #[cfg_attr(not(aop_lpai_shared), allow(dead_code))]
    pub(crate) fn new_setup_ring(
        bus: &device::Device<device::Bound>,
        dev: &ARef<device::Device>,
        adata: &Arc<dyn AOP>,
        service: EPICService,
    ) -> Result<Option<Arc<Self>>> {
        let attach = AudioAttachDevice::new(AUDIO_DEV_LPAI);
        // SAFETY: the request is a plain packed firmware record.
        let bytes = unsafe {
            slice::from_raw_parts(ptr::from_ref(&attach).cast::<u8>(), mem::size_of_val(&attach))
        };
        match adata.epic_call(&service, EPIC_SUBTYPE_WRAPPED_CALL, bytes)? {
            0 | AUDIO_RET_BUSY => {}
            ret => {
                dev_err!(dev, "unable to attach lpai: {:#x}\n", ret);
                return Err(EIO);
            }
        }
        let masks = AudioSetDeviceProp::new(
            AUDIO_DEV_LPAI,
            PROP_CHANNEL_CONTROL,
            ChannelControl {
                supported: CHANNEL_MASK,
                enabled: CHANNEL_MASK,
                history: CHANNEL_MASK,
            },
        );
        // SAFETY: the request is a plain packed firmware record.
        let bytes = unsafe {
            slice::from_raw_parts(ptr::from_ref(&masks).cast::<u8>(), mem::size_of_val(&masks))
        };
        match adata.epic_call(&service, EPIC_SUBTYPE_WRAPPED_CALL, bytes)? {
            0 => {}
            ret => {
                dev_err!(dev, "lpai channel masks refused: {:#x}\n", ret);
                return Err(EIO);
            }
        }
        let Some(RingLayout { format, frames, quantum, ring_bytes, report_bytes }) =
            Self::ring_layout(dev, adata, &service)?
        else {
            return Ok(None);
        };
        let ring = adata.source_ring(bus, ring_bytes).map_err(|e| {
            // An endpoint the setup port did not announce: not this firmware's ring.
            if e == ENXIO { ENODEV } else { e }
        })?;
        dev_dbg!(
            dev,
            "lpai: {} Hz, {} channels, setup-port ring {} frames, {} per report\n",
            format.rate,
            format.channels,
            frames,
            quantum
        );
        Self::register(
            dev,
            adata,
            service,
            format,
            Source::Ring { ring, ring_bytes, report_bytes },
            EPIC_SUBTYPE_PROPERTY_CHANGE,
            0,
        )
        .map(Some)
    }

    fn register(
        dev: &ARef<device::Device>,
        adata: &Arc<dyn AOP>,
        service: EPICService,
        format: StreamFormat,
        source: Source,
        subtype: u16,
        power_dev_id: u32,
    ) -> Result<Arc<Self>> {
        // The inline reports have no fixed size; `StreamFormat::parse` only
        // yields formats with a period range, and `new_ring` checked its own.
        let report_bytes = match &source {
            Source::Inline => 0,
            Source::Ring { report_bytes, .. } => *report_bytes,
        };
        let periods = period_range(&format, report_bytes).ok_or(EINVAL)?;
        let this = Arc::pin_init(
            try_pin_init!(Self {
                dev: dev.clone(),
                adata: adata.clone(),
                service,
                format,
                periods,
                source,
                subtype,
                power_dev_id,
                sequence: Atomic::new(0),
                powered: AtomicFlag::new(false),
                indicator_held: AtomicFlag::new(false),
                stop_pending: AtomicFlag::new(false),
                stop_work <- new_work!("LpaiCapture::stop_work"),
                stop_enabled <- new_spinlock!(true),
                running: AtomicFlag::new(false),
                hw_ptr_frames: Atomic::new(0),
                warnings: [const { AtomicFlag::new(false) }; WARN_COUNT],
                power <- new_mutex!(()),
                stream <- new_spinlock!(StreamState {
                    substream: ptr::null_mut(),
                    copied: None,
                    hw_ptr_bytes: 0,
                    period_acc: 0,
                    period_bytes: 0,
                    buffer_bytes: 0,
                }),
            }),
            GFP_KERNEL,
        )?;
        let listener: Arc<dyn ReportListener> = this.clone();
        adata.add_report_listener(service, subtype, listener)?;
        Ok(this)
    }

    /// Stops report delivery; returns once no report callback runs.
    pub(crate) fn detach(&self) {
        *self.stop_enabled.lock() = false;
        self.running.store(false, Relaxed);
        self.adata.remove_report_listener(&self.service, self.subtype);
        // SAFETY: self owns the work item. New submissions are disabled.
        unsafe { bindings::flush_work(Work::raw_get(&self.stop_work)) };
        let _power = self.power.lock();
        if let Err(err) = self.stop_gated_capture() {
            dev_err!(self.dev, "lpai: indicator held after detach stop failed: {:?}\n", err);
        }
    }

    // Caller holds power. A refused idle keeps ownership and blocks restarts.
    fn stop_gated_capture(&self) -> Result<()> {
        if !self.indicator_held.load(Relaxed) {
            self.stop_pending.store(false, Release);
            return Ok(());
        }
        self.powered.store(false, Release);
        // A final reader of the old running flag may still be copying a report.
        drop(self.stream.lock());
        self.set_power(POWER_STATE_IDLE)?;
        // SAFETY: self owns the device reference, and power serializes the lease.
        let ret = unsafe { lpai_indicator_set(self.dev.as_raw().cast(), false) };
        if ret < 0 {
            return Err(Error::from_errno(ret));
        }
        self.indicator_held.store(false, Release);
        self.stop_pending.store(false, Release);
        Ok(())
    }

    fn set_power(&self, state: u32) -> Result<()> {
        let sequence = self.sequence.fetch_add(1, Relaxed).wrapping_add(1);
        let req = PowerRequest {
            dev_id: self.power_dev_id,
            sequence,
            timestamp: aop_timestamp()?,
            state,
            param: POWER_PARAM_INPUT,
            ..PowerRequest::default()
        };
        let ret = self.wrapped_call(&AudioSetDeviceProp::new(
            AUDIO_DEV_LPAI,
            PROP_POWER_REQUEST,
            req,
        ))?;
        if ret != 0 {
            dev_err!(self.dev, "lpai power request {:#x} refused: {:#x}\n", state, ret);
            return Err(EIO);
        }
        let now = Self::get_prop(&self.adata, &self.service, &self.dev, PROP_POWER_STATE, 4)?;
        let now = le_u32(&now, 0).ok_or(EIO)?;
        if now != state {
            dev_err!(self.dev, "lpai power state {:#x} after requesting {:#x}\n", now, state);
            return Err(EIO);
        }
        Ok(())
    }

    fn warn_once(&self, class: usize) -> bool {
        !self.warnings[class].xchg(true, Relaxed)
    }

    /// A system sleep, once the PCM is suspended: waits for the stop its
    /// suspend queued, so the firmware has idled the microphone and the
    /// indicator is released before the sleep.
    #[cfg_attr(not(aop_lpai_shared), allow(dead_code))]
    pub(crate) fn sleep_stop(&self) {
        // SAFETY: self owns the work item, which holds a reference while queued.
        unsafe { bindings::flush_work(Work::raw_get(&self.stop_work)) };
    }

    /// Creates the capture PCM `device` of `card` for this microphone and
    /// returns it; it lives as long as the card.
    pub(crate) fn new_pcm(
        self: &Arc<Self>,
        card: *mut bindings::snd_card,
        device: i32,
    ) -> Result<*mut bindings::snd_pcm> {
        let mut pcm = ptr::null_mut();
        // SAFETY: `card` is a live, unregistered card; `pcm` receives the new PCM.
        let ret = unsafe {
            bindings::snd_pcm_new(card, mic::LPMIC_PCM_ID.as_ptr(), device, 0, 1, &mut pcm)
        };
        if ret < 0 {
            dev_err!(self.dev, "unable to allocate the low-power PCM\n");
            return Err(Error::from_errno(ret));
        }
        // SAFETY: `card` is not registered yet and `pcm` is live.
        let ret = unsafe { lpai_pcm_owner(self.dev.as_raw().cast(), pcm.cast()) };
        if ret < 0 {
            dev_warn!(self.dev, "lpai: indicator ownership not advertised: {}\n", ret);
        }
        // SAFETY: `pcm` was created above; the ops are static and the private
        // data is an `Arc` released by `pcm_free_private`.  A vmalloc buffer
        // needs no device.
        unsafe {
            bindings::snd_pcm_set_ops(pcm, bindings::SNDRV_PCM_STREAM_CAPTURE as i32, &PCM_OPS);
            (*pcm).private_data = self.clone().into_foreign().cast();
            (*pcm).private_free = Some(pcm_free_private);
            (*pcm).info_flags = 0;
            let name = mic::LPMIC_PCM_NAME.to_bytes_with_nul();
            let dst = &mut (*pcm).name;
            let n = name.len().min(dst.len());
            for (d, s) in dst.iter_mut().zip(name[..n].iter()) {
                *d = *s as _;
            }
            bindings::snd_pcm_set_managed_buffer_all(
                pcm,
                bindings::SNDRV_DMA_TYPE_VMALLOC as i32,
                ptr::null_mut(),
                BUFFER_BYTES_MAX,
                BUFFER_BYTES_MAX,
            );
        }
        // SAFETY: `card` is live and not registered yet.
        unsafe { mic::add_component(card, device, self.format.channels, self.format.rate)? };
        Ok(pcm)
    }

    fn hw(&self) -> bindings::snd_pcm_hardware {
        let (period_min, period_max) = self.periods;
        bindings::snd_pcm_hardware {
            info: bindings::SNDRV_PCM_INFO_MMAP
                | bindings::SNDRV_PCM_INFO_MMAP_VALID
                | bindings::SNDRV_PCM_INFO_INTERLEAVED
                | bindings::SNDRV_PCM_INFO_BLOCK_TRANSFER,
            formats: self.format.alsa_format().unwrap_or(0),
            subformats: 0,
            // SAFETY: a pure lookup.
            rates: unsafe { bindings::snd_pcm_rate_to_rate_bit(self.format.rate) },
            rate_min: self.format.rate,
            rate_max: self.format.rate,
            channels_min: self.format.channels,
            channels_max: self.format.channels,
            buffer_bytes_max: BUFFER_BYTES_MAX,
            period_bytes_min: period_min,
            period_bytes_max: period_max,
            periods_min: PERIODS_MIN,
            periods_max: (BUFFER_BYTES_MAX / period_min) as u32,
            fifo_size: 0,
        }
    }
}

impl LpaiCapture {
    /// Copies what a ring producer report announces.
    fn process_ring_report(&self, ring: &SourceRing, ring_bytes: usize, report: &[u8]) -> Result<()> {
        let frame = self.format.frame_bytes();
        let Some((absolute, cursor)) = parse_ring_report(report, frame) else {
            // Other property changes share the subtype.
            return Ok(());
        };
        if cursor != absolute % ring_bytes as u64 {
            if self.warn_once(WARN_CURSOR) {
                dev_warn!(self.dev, "inconsistent lpai report: {} bytes, cursor {:#x}\n", absolute, cursor);
            }
            return Ok(());
        }
        let mut st = self.stream.lock();
        if !self.running.load(Relaxed) || st.substream.is_null() || st.buffer_bytes == 0 {
            return Ok(());
        }
        let len = match ring_step(st.copied, absolute, ring_bytes, st.buffer_bytes) {
            RingStep::Start => {
                st.copied = Some(absolute);
                return Ok(());
            }
            RingStep::Lost => {
                let c = st.copied.unwrap_or(absolute);
                let class = if absolute < c { WARN_BACKWARDS } else { WARN_LOST };
                if self.warn_once(class) {
                    dev_warn!(
                        self.dev,
                        "lpai ring producer at {} with {} copied (ring {}, buffer {} bytes): overrun\n",
                        absolute,
                        c,
                        ring_bytes,
                        st.buffer_bytes
                    );
                }
                Self::overrun(&st);
                return Ok(());
            }
            RingStep::Copy(0) => return Ok(()),
            RingStep::Copy(len) => len,
        };
        let from = st.copied.unwrap_or(absolute);
        // SAFETY: as for the inline reports below.
        let dma_area = unsafe { (*(*st.substream).runtime).dma_area };
        let mut src = (from % ring_bytes as u64) as usize;
        let mut dst = st.hw_ptr_bytes;
        let mut left = len;
        while left > 0 {
            let n = left.min(ring_bytes - src).min(st.buffer_bytes - dst);
            // SAFETY: dst + n <= buffer_bytes, and the buffer stays mapped
            // while the substream is set in the stream state.
            let span = unsafe { slice::from_raw_parts_mut(dma_area.add(dst), n) };
            ring.read(src, span)?;
            src = (src + n) % ring_bytes;
            dst = (dst + n) % st.buffer_bytes;
            left -= n;
        }
        self.advance(&mut st, absolute, dst, len);
        Ok(())
    }

    /// Stops the stream with an xrun: the samples the producer announced
    /// cannot be delivered in order.  Called under the stream state lock,
    /// which the trigger callback (run under the ALSA stream lock) never
    /// takes: the order `snd_pcm_period_elapsed()` already uses here.
    fn overrun(st: &StreamState) {
        // SAFETY: the substream is valid while registered in the state.
        unsafe { bindings::snd_pcm_stop_xrun(st.substream) };
    }

    fn advance(&self, st: &mut StreamState, absolute: u64, new_ptr: usize, len: usize) {
        st.hw_ptr_bytes = new_ptr;
        st.copied = Some(absolute);
        st.period_acc += len;
        self.hw_ptr_frames
            .store((new_ptr / self.format.frame_bytes()) as u32, Release);
        if st.period_bytes != 0 && st.period_acc >= st.period_bytes {
            st.period_acc %= st.period_bytes;
            // SAFETY: the substream is valid while registered in the state.
            unsafe { bindings::snd_pcm_period_elapsed(st.substream) };
        }
    }
}

impl ReportListener for LpaiCapture {
    fn process_report(&self, _subtype: u16, report: &[u8]) -> Result<()> {
        if let Source::Ring { ring, ring_bytes, .. } = &self.source {
            return self.process_ring_report(ring, *ring_bytes, report);
        }
        let frame = self.format.frame_bytes();
        let span = match parse_sample_report(report, frame) {
            Ok(s) => s,
            Err(ReportError::NotSamples) => return Ok(()),
            Err(ReportError::Malformed) => {
                if self.warn_once(WARN_MALFORMED) {
                    dev_warn!(self.dev, "malformed lpai report ({} bytes)\n", report.len());
                }
                return Ok(());
            }
        };
        let mut st = self.stream.lock();
        if !self.running.load(Relaxed) || st.substream.is_null() || st.buffer_bytes == 0 {
            return Ok(());
        }
        let skip = match continuity(st.copied, &span) {
            Continuity::Stale => {
                if self.warn_once(WARN_BACKWARDS) {
                    dev_warn!(self.dev, "lpai producer moved backwards\n");
                }
                return Ok(());
            }
            Continuity::Gap => {
                if self.warn_once(WARN_LOST) {
                    dev_warn!(
                        self.dev,
                        "lpai report starts at {} with {} copied: overrun\n",
                        span.start,
                        st.copied.unwrap_or(0)
                    );
                }
                Self::overrun(&st);
                return Ok(());
            }
            Continuity::Copy { skip } => skip,
        };
        let samples = &report[span.offset + skip..span.offset + span.len];
        if samples.len() >= st.buffer_bytes {
            if self.warn_once(WARN_LOST) {
                dev_warn!(self.dev, "lpai report larger than the ALSA buffer: overrun\n");
            }
            Self::overrun(&st);
            return Ok(());
        }
        // SAFETY: the substream is registered in the stream state, which
        // close clears under this lock, so it is live; its runtime and buffer
        // exist between hw_params and hw_free, which bracket prepare (where
        // `buffer_bytes` was taken) and every triggered state.
        let dma_area = unsafe { (*(*st.substream).runtime).dma_area };
        // SAFETY: as above; `hw_ptr_bytes` stays below `buffer_bytes`.
        let new_ptr = unsafe { copy_into(dma_area, st.buffer_bytes, st.hw_ptr_bytes, samples) };
        self.advance(&mut st, span.end, new_ptr, samples.len());
        Ok(())
    }
}

/// # Safety
///
/// `substream` must be a live substream of a PCM made by
/// [`LpaiCapture::new_pcm`].
unsafe fn pcm_data<'a>(substream: *mut bindings::snd_pcm_substream) -> ArcBorrow<'a, LpaiCapture> {
    // SAFETY: by the caller's contract the private data is the PCM's `Arc`.
    unsafe { Arc::<LpaiCapture>::borrow((*substream).private_data.cast()) }
}

unsafe extern "C" fn pcm_open(substream: *mut bindings::snd_pcm_substream) -> i32 {
    // SAFETY: ALSA calls this op with a live substream of the PCM.
    let data = unsafe { pcm_data(substream) };
    // SAFETY: the runtime exists for the op's duration.
    unsafe { (*(*substream).runtime).hw = data.hw() };
    let width = data.format.bytes_per_channel * 8;
    if data.format.valid_bits < width {
        // SAFETY: as above; the constraint only describes the samples.
        let ret = unsafe {
            bindings::snd_pcm_hw_constraint_msbits(
                (*substream).runtime,
                0,
                width,
                data.format.valid_bits,
            )
        };
        if ret < 0 {
            return ret;
        }
    }
    data.running.store(false, Relaxed);
    let mut st = data.stream.lock();
    st.substream = substream;
    st.copied = None;
    st.hw_ptr_bytes = 0;
    st.period_acc = 0;
    st.buffer_bytes = 0;
    data.hw_ptr_frames.store(0, Release);
    0
}

unsafe extern "C" fn pcm_close(substream: *mut bindings::snd_pcm_substream) -> i32 {
    // SAFETY: ALSA calls this op with a live substream of the PCM.
    let data = unsafe { pcm_data(substream) };
    data.running.store(false, Relaxed);
    data.stream.lock().substream = ptr::null_mut();
    let _power = data.power.lock();
    if data.indicator_held.load(Relaxed) {
        return data.stop_gated_capture().map_or_else(|err| err.to_errno(), |()| 0);
    }
    if data.powered.xchg(false, Relaxed) {
        if let Err(e) = data.set_power(POWER_STATE_IDLE) {
            return e.to_errno();
        }
    }
    0
}

unsafe extern "C" fn pcm_prepare(substream: *mut bindings::snd_pcm_substream) -> i32 {
    // SAFETY: ALSA calls this op with a live substream of the PCM.
    let data = unsafe { pcm_data(substream) };
    {
        let mut st = data.stream.lock();
        // SAFETY: the runtime and its buffer exist between hw_params and
        // hw_free, which bracket prepare.
        let rt = unsafe { &*(*substream).runtime };
        st.buffer_bytes = rt.dma_bytes;
        st.period_bytes = rt.period_size as usize * data.format.frame_bytes();
        st.hw_ptr_bytes = 0;
        st.period_acc = 0;
        st.copied = None;
        data.hw_ptr_frames.store(0, Release);
    }
    let _power = data.power.lock();
    if !*data.stop_enabled.lock() {
        return ENODEV.to_errno();
    }
    if data.stop_pending.load(Acquire) || !data.powered.load(Acquire) {
        if let Err(err) = data.stop_gated_capture() {
            return err.to_errno();
        }

        // SAFETY: the PCM holds the live device and this is a sleepable ALSA op.
        let gate = unsafe { lpai_indicator_set(data.dev.as_raw().cast(), true) };
        if gate < 0 {
            // The stream stays set up, so a client that prepares it while the
            // panel is off keeps the device: trigger START refuses it (EPERM)
            // until a prepare after the panel is back gets the present.
            dev_warn!(data.dev, "lpai: capture refused by display indicator: {}\n", gate);
            return 0;
        }
        data.indicator_held.store(gate == 0, Release);

        if let Err(err) = data.set_power(POWER_STATE_RUN) {
            if gate == 0 {
                let _ = data.stop_gated_capture();
            } else {
                let _ = data.set_power(POWER_STATE_IDLE);
            }
            return err.to_errno();
        }
        data.powered.store(true, Release);
    }
    0
}

/// Called with the ALSA stream lock held. Firmware power changes may sleep.
unsafe extern "C" fn pcm_trigger(substream: *mut bindings::snd_pcm_substream, cmd: i32) -> i32 {
    // SAFETY: ALSA calls this op with a live substream of the PCM.
    let data = unsafe { pcm_data(substream) };
    match cmd as u32 {
        bindings::SNDRV_PCM_TRIGGER_START | bindings::SNDRV_PCM_TRIGGER_RESUME => {
            let enabled = data.stop_enabled.lock();
            if !*enabled || data.stop_pending.load(Acquire) || !data.powered.load(Acquire) {
                return EPERM.to_errno();
            }
            data.running.store(true, Relaxed);
            0
        }
        bindings::SNDRV_PCM_TRIGGER_STOP | bindings::SNDRV_PCM_TRIGGER_SUSPEND => {
            data.running.store(false, Relaxed);
            let enabled = data.stop_enabled.lock();
            if *enabled && data.indicator_held.load(Acquire) {
                data.stop_pending.store(true, Release);
                let _ = workqueue::system_dfl().enqueue::<_, 0>(Arc::from(data));
            }
            0
        }
        _ => EINVAL.to_errno(),
    }
}

/// A report that saw the stream running holds the stream lock for its whole
/// copy, so taking the lock waits for it.
unsafe extern "C" fn pcm_sync_stop(substream: *mut bindings::snd_pcm_substream) -> i32 {
    // SAFETY: ALSA calls this op with a live substream of the PCM.
    let data = unsafe { pcm_data(substream) };
    drop(data.stream.lock());
    let _power = data.power.lock();
    data.stop_gated_capture().map_or_else(|err| err.to_errno(), |()| 0)
}

unsafe extern "C" fn pcm_hw_free(substream: *mut bindings::snd_pcm_substream) -> i32 {
    // SAFETY: ALSA has stopped the live substream before freeing its buffer.
    unsafe { pcm_sync_stop(substream) }
}

unsafe extern "C" fn pcm_pointer(
    substream: *mut bindings::snd_pcm_substream,
) -> bindings::snd_pcm_uframes_t {
    // SAFETY: ALSA calls this op with a live substream of the PCM.
    let data = unsafe { pcm_data(substream) };
    data.hw_ptr_frames.load(Acquire) as bindings::snd_pcm_uframes_t
}

unsafe extern "C" fn pcm_free_private(pcm: *mut bindings::snd_pcm) {
    // SAFETY: this is the `Arc` leaked into the PCM's private data in
    // `new_pcm`; ALSA calls this once, when the PCM goes away.
    unsafe { drop(Arc::<LpaiCapture>::from_foreign((*pcm).private_data.cast())) };
}

static PCM_OPS: bindings::snd_pcm_ops = bindings::snd_pcm_ops {
    open: Some(pcm_open),
    close: Some(pcm_close),
    prepare: Some(pcm_prepare),
    trigger: Some(pcm_trigger),
    pointer: Some(pcm_pointer),
    ioctl: None,
    hw_params: None,
    hw_free: Some(pcm_hw_free),
    sync_stop: Some(pcm_sync_stop),
    get_time_info: None,
    fill_silence: None,
    copy: None,
    page: None,
    mmap: None,
    ack: None,
};

#[cfg(not(aop_lpai_shared))]
#[kunit_tests(snd_soc_apple_aop_lpai)]
mod tests {
    use super::*;

    const FRAME: usize = 6;

    fn report(end: u64, kind: u32, packet: u32, extra: usize) -> KVec<u8> {
        let mut r = KVec::new();
        r.resize(REPORT_INNER + INNER_HEADER_BYTES + extra, 0, GFP_KERNEL)
            .unwrap();
        r[REPORT_PRODUCER_END..REPORT_PRODUCER_END + 8].copy_from_slice(&end.to_le_bytes());
        r[REPORT_INNER + INNER_KIND..REPORT_INNER + INNER_KIND + 4]
            .copy_from_slice(&kind.to_le_bytes());
        r[REPORT_INNER + INNER_PACKET_BYTES..REPORT_INNER + INNER_PACKET_BYTES + 4]
            .copy_from_slice(&packet.to_le_bytes());
        r
    }

    #[test]
    fn a_sample_report_covers_the_span_ending_at_the_producer_count() {
        let n = 10 * FRAME;
        let r = report(600, INNER_KIND_SAMPLES, (INNER_HEADER_BYTES + n) as u32, n);
        assert_eq!(
            parse_sample_report(&r, FRAME),
            Ok(SampleSpan {
                start: 540,
                end: 600,
                offset: REPORT_INNER + INNER_HEADER_BYTES,
                len: n
            })
        );
    }

    #[test]
    fn bad_lengths_and_other_kinds_are_rejected() {
        let n = 4 * FRAME;
        let other = report(600, 2, (INNER_HEADER_BYTES + n) as u32, n);
        assert_eq!(parse_sample_report(&other, FRAME), Err(ReportError::NotSamples));
        let long = report(600, INNER_KIND_SAMPLES, (INNER_HEADER_BYTES + n + 6) as u32, n);
        assert_eq!(parse_sample_report(&long, FRAME), Err(ReportError::Malformed));
        let partial = report(600, INNER_KIND_SAMPLES, (INNER_HEADER_BYTES + n - 1) as u32, n);
        assert_eq!(parse_sample_report(&partial, FRAME), Err(ReportError::Malformed));
        let short_hdr = report(600, INNER_KIND_SAMPLES, 8, n);
        assert_eq!(parse_sample_report(&short_hdr, FRAME), Err(ReportError::Malformed));
        let beyond = report(6, INNER_KIND_SAMPLES, (INNER_HEADER_BYTES + n) as u32, n);
        assert_eq!(parse_sample_report(&beyond, FRAME), Err(ReportError::Malformed));
        assert_eq!(parse_sample_report(&[0u8; 8], FRAME), Err(ReportError::Malformed));
    }

    #[test]
    fn continuity_follows_the_absolute_byte_count() {
        let span = |start, end| SampleSpan { start, end, offset: 0, len: (end - start) as usize };
        assert_eq!(continuity(None, &span(60, 120)), Continuity::Copy { skip: 0 });
        assert_eq!(continuity(Some(60), &span(60, 120)), Continuity::Copy { skip: 0 });
        assert_eq!(continuity(Some(30), &span(60, 120)), Continuity::Gap);
        assert_eq!(continuity(Some(90), &span(60, 120)), Continuity::Copy { skip: 30 });
        assert_eq!(continuity(Some(120), &span(60, 120)), Continuity::Stale);
    }

    #[test]
    fn the_stream_format_is_taken_from_the_property() {
        let mut p = [0u8; 16];
        p[0..4].copy_from_slice(&1u32.to_le_bytes());
        p[4..8].copy_from_slice(&16000u32.to_le_bytes());
        p[8..12].copy_from_slice(&3u32.to_le_bytes());
        p[12..16].copy_from_slice(&2u32.to_le_bytes());
        let f = StreamFormat::parse(&p).unwrap();
        assert_eq!((f.frame_bytes(), f.valid_bits), (6, 16));
        assert_eq!(f.alsa_format(), Some(bindings::BINDINGS_SNDRV_PCM_FMTBIT_S16_LE));
        // T6041: three valid bytes in each 4-byte container.
        p[12..16].copy_from_slice(&3u32.to_le_bytes());
        let r = StreamFormat::parse_ring(&p).unwrap();
        assert_eq!((r.frame_bytes(), r.valid_bits), (12, 24));
        assert_eq!(r.alsa_format(), Some(bindings::BINDINGS_SNDRV_PCM_FMTBIT_S32_LE));
        assert!(StreamFormat::parse(&p).is_none());
        p[12..16].copy_from_slice(&5u32.to_le_bytes());
        assert!(StreamFormat::parse_ring(&p).is_none());
        p[12..16].copy_from_slice(&2u32.to_le_bytes());
        p[0..4].copy_from_slice(&0u32.to_le_bytes());
        assert!(StreamFormat::parse(&p).is_none());
    }

    fn format(rate: u32, channels: u32, bytes: u32) -> [u8; 16] {
        let mut p = [0u8; 16];
        p[0..4].copy_from_slice(&1u32.to_le_bytes());
        p[4..8].copy_from_slice(&rate.to_le_bytes());
        p[8..12].copy_from_slice(&channels.to_le_bytes());
        p[12..16].copy_from_slice(&bytes.to_le_bytes());
        p
    }

    #[test]
    fn a_format_without_a_valid_period_range_is_refused() {
        let f = StreamFormat::parse(&format(16000, 3, 2)).unwrap();
        assert_eq!(f.period_bytes_min(), Some(160 * 6));
        let f = StreamFormat::parse_ring(&format(16000, 3, 3)).unwrap();
        assert_eq!(f.period_bytes_min(), Some(160 * 12));
        let f = StreamFormat::parse(&format(48000, 8, 4)).unwrap();
        assert_eq!(f.period_bytes_min(), Some(480 * 32));
        // The shortest period holds no frame.
        assert!(StreamFormat::parse(&format(50, 3, 2)).is_none());
        assert!(StreamFormat::parse_ring(&format(50, 3, 3)).is_none());
        assert!(StreamFormat::parse(&format(99, 1, 2)).is_none());
        assert!(StreamFormat::parse(&format(100, 1, 2)).is_some());
        // The shortest period is longer than the longest.
        assert!(StreamFormat::parse(&format(u32::MAX, 3, 2)).is_none());
        assert!(StreamFormat::parse_ring(&format(u32::MAX, 8, 3)).is_none());
        assert!(StreamFormat::parse(&format(0x2000_0000, 3, 2)).is_none());
        // Every period range the PCM offers is non-empty and in the buffer.
        for rate in [100, 8000, 16000, 44100, 48000, 96000, 192000] {
            for channels in 1..=8 {
                for bytes in [2, 4] {
                    if let Some(f) = StreamFormat::parse(&format(rate, channels, bytes)) {
                        let min = f.period_bytes_min().unwrap();
                        assert!(min >= f.frame_bytes() && min <= PERIOD_BYTES_MAX);
                        assert!(BUFFER_BYTES_MAX / min >= PERIODS_MIN as usize);
                    }
                }
            }
        }
    }

    #[test]
    fn the_ring_geometry_is_bounded_by_its_format() {
        // T6041: four seconds of 16 kHz, three 4-byte channels, 0.2 s reports.
        let f = StreamFormat::parse_ring(&format(16000, 3, 4)).unwrap();
        assert_eq!(ring_geometry(&f, 64000, 3200), Some(768000));
        assert_eq!(ring_geometry(&f, 64000, 32000), Some(768000));
        assert_eq!(ring_geometry(&f, 64000, 32001), None);
        assert_eq!(ring_geometry(&f, 64000, 0), None);
        assert_eq!(ring_geometry(&f, 0, 0), None);
        // Longer rings of the same format, up to the time limit.
        assert_eq!(ring_geometry(&f, 16000 * 16, 3200), Some(16000 * 16 * 12));
        assert_eq!(ring_geometry(&f, 16000 * 16 + 1, 3200), None);
        assert_eq!(ring_geometry(&f, 1 << 28, 3200), None);
        assert_eq!(ring_geometry(&f, u64::from(u32::MAX) / 12, 3200), None);
        assert_eq!(ring_geometry(&f, u64::MAX, 3200), None);
        // Four seconds of other channel counts and rates are taken.
        for rate in [8000, 16000, 24000, 32000, 44100, 48000, 96000, 192000] {
            for channels in 1..=8 {
                for bytes in [2, 3, 4] {
                    if let Some(f) = StreamFormat::parse_ring(&format(rate, channels, bytes)) {
                        let frames = u64::from(rate) * 4;
                        assert_eq!(
                            ring_geometry(&f, frames, frames / 20),
                            Some(frames as usize * f.frame_bytes())
                        );
                    }
                }
            }
        }
        // The byte ceiling holds near the fastest format the PCM offers.
        let f = StreamFormat::parse_ring(&format(204800, 8, 4)).unwrap();
        assert!(ring_geometry(&f, 204800 * 10, 3200).is_some());
        assert_eq!(ring_geometry(&f, 204800 * 12, 3200), None);
        // 10 ms of 204900 Hz is 2049 frames, a period above PERIOD_BYTES_MAX.
        assert!(StreamFormat::parse_ring(&format(204900, 8, 4)).is_none());
    }

    #[test]
    fn a_period_holds_at_least_one_report() {
        // Inline reports: 10 ms to 64 KiB.
        let f = StreamFormat::parse(&format(16000, 3, 2)).unwrap();
        assert_eq!(period_range(&f, 0), Some((960, PERIOD_BYTES_MAX)));
        // T6041: 0.2 s reports of 16 kHz, three 4-byte channels.  A 20 ms
        // (3840-byte) buffer is refused; two reports is the shortest.
        let f = StreamFormat::parse_ring(&format(16000, 3, 4)).unwrap();
        let (min, max) = period_range(&f, 3200 * 12).unwrap();
        assert_eq!((min, max), (38400, PERIOD_BYTES_MAX));
        assert!(min * PERIODS_MIN as usize > 3840);
        // Reports shorter than 10 ms leave the 10 ms floor.
        assert_eq!(period_range(&f, 120), Some((1920, PERIOD_BYTES_MAX)));
        // A report above the longest period becomes the only period size.
        assert_eq!(period_range(&f, 0x18000), Some((0x18000, 0x18000)));
        // Two reports must fit the buffer.
        let half = BUFFER_BYTES_MAX / 2;
        assert_eq!(period_range(&f, half), Some((half, half)));
        assert_eq!(period_range(&f, BUFFER_BYTES_MAX / 2 + 1), None);
        // Every geometry `ring_geometry` takes has a non-empty period range
        // or is refused here, never a range the buffer cannot hold.
        for quantum in [1, 160, 3200, 6400, 21845, 21846, 32000] {
            if let Some((min, max)) = period_range(&f, quantum * 12) {
                assert!(min <= max && min >= quantum * 12);
                assert!(min * PERIODS_MIN as usize <= BUFFER_BYTES_MAX);
            }
        }
    }

    fn change(last_frame: u64, cursor: u64, property: u32) -> [u8; CHANGE_REPORT_MIN] {
        let mut r = [0u8; CHANGE_REPORT_MIN];
        r[CHANGE_MAGIC..CHANGE_MAGIC + 4].copy_from_slice(&PROPERTY_CHANGE_MAGIC.to_le_bytes());
        r[CHANGE_PROPERTY..CHANGE_PROPERTY + 4].copy_from_slice(&property.to_le_bytes());
        r[CHANGE_STATUS_BYTES..CHANGE_STATUS_BYTES + 4]
            .copy_from_slice(&STREAM_STATUS_BYTES.to_le_bytes());
        r[STATUS_LAST_FRAME..STATUS_LAST_FRAME + 8].copy_from_slice(&last_frame.to_le_bytes());
        r[STATUS_RING_CURSOR..STATUS_RING_CURSOR + 8].copy_from_slice(&cursor.to_le_bytes());
        r
    }

    #[test]
    fn a_ring_report_gives_the_producer_after_the_last_completed_frame() {
        let r = change(3199, 38400, PROP_STREAM_STATUS);
        assert_eq!(parse_ring_report(&r, 12), Some((38400, 38400)));
        assert_eq!(parse_ring_report(&change(3199, 38400, 304), 12), None);
        assert_eq!(parse_ring_report(&r[..CHANGE_REPORT_MIN - 1], 12), None);
        assert_eq!(parse_ring_report(&change(u64::MAX, 0, PROP_STREAM_STATUS), 12), None);
    }

    #[test]
    fn the_ring_consumer_starts_at_the_producer_and_reports_loss() {
        const BUF: usize = 1 << 20;
        assert_eq!(ring_step(None, 38400, 768000, BUF), RingStep::Start);
        assert_eq!(ring_step(Some(38400), 76800, 768000, BUF), RingStep::Copy(38400));
        assert_eq!(ring_step(Some(76800), 38400, 768000, BUF), RingStep::Lost);
        assert_eq!(ring_step(Some(0), 768000, 768000, BUF), RingStep::Lost);
        assert_eq!(ring_step(Some(0), 767988, 768000, BUF), RingStep::Copy(767988));
    }

    #[test]
    fn a_step_of_a_full_alsa_buffer_is_lost() {
        // A 20 ms buffer at 16 kHz mono S16 is 640 bytes.
        assert_eq!(ring_step(Some(0), 639, 768000, 640), RingStep::Copy(639));
        assert_eq!(ring_step(Some(0), 640, 768000, 640), RingStep::Lost);
        assert_eq!(ring_step(Some(1000), 38400, 768000, 640), RingStep::Lost);
    }

    #[test]
    fn the_power_timestamp_counts_the_24_mhz_timebase() {
        assert_eq!(aop_counter_ticks(24_000_000, 24_000_000), Ok(24_000_000));
        assert_eq!(aop_counter_ticks(1_000_000_000, 1_000_000_000), Ok(24_000_000));
        assert!(aop_counter_ticks(1, 0).is_err());
    }
}
