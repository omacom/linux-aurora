// SPDX-License-Identifier: GPL-2.0-only OR MIT
#![recursion_limit = "2048"]

//! Apple AOP driver
//!
//! Copyright (C) The Asahi Linux Contributors

use core::{
    arch::asm,
    cmp,
    marker::Unpin,
    mem,
    ptr::{self, NonNull},
    slice,
    sync::atomic::{AtomicI32, AtomicU64, Ordering as CoreOrd}, //
};

use kernel::{
    bindings,
    c_str,
    device,
    device::{Bound, Core},
    dma::{
        Coherent,
        Device,
        DmaMask, //
    },
    error::{
        from_err_ptr,
        to_result, //
    },
    firmware::Firmware,
    fmt,
    io::{
        io_project,
        Io,
        IoBase,
        IoSysMap,
        Mmio,
        Region, //
    },
    module_platform_driver,
    new_condvar,
    new_mutex,
    of,
    platform,
    prelude::*,
    soc::apple::aop::{
        from_fourcc,
        EPICService,
        FakehidListener,
        MotionCalibration,
        ReportListener,
        SourceRing,
        AOP, //
    },
    soc::apple::mailbox,
    soc::apple::rtkit::{
        self,
        ASC_CPU_CONTROL, //
    },
    str::{
        BStr,
        CString, //
    },
    sync::{
        aref::ARef,
        atomic::{
            Acquire,
            Atomic,
            Relaxed,
            Release, //
        },
        Arc,
        ArcBorrow,
        CondVar,
        CondVarTimeoutResult,
        Mutex,
        MutexGuard, //
    },
    time::{
        msecs_to_jiffies,
        Jiffies, //
    },
    types::{
        ForeignOwnable,
        ScopeGuard, //
    },
    workqueue::{
        impl_has_work,
        new_work,
        OwnedQueue,
        Work,
        WorkItem, //
    }, //
};

const AOP_MAX_CALLS: usize = 8;
const AOP_MMIO_SIZE: usize = 0x1e0000;
const ASC_MMIO_SIZE: usize = 0x4000;
const BOOTARGS_OFFSET: usize = 0x22c;
const BOOTARGS_SIZE: usize = 0x230;
/// The largest firmware segment the bootloader reserves in DRAM (T6040).
const FW_REGION_MAX_SIZE: u64 = 0x10_0000;
/// The DART page size the firmware segments are mapped with.
const FW_REGION_PAGE: u64 = 0x4000;
const AFK_ENDPOINT_START: u8 = 0x20;
const AFK_ENDPOINT_COUNT: u8 = 0x11;
const AFK_OPC_GET_BUF: u64 = 0x89;
const AFK_OPC_INIT: u64 = 0x80;
const AFK_OPC_INIT_RX: u64 = 0x8b;
const AFK_OPC_INIT_TX: u64 = 0x8a;
const AFK_OPC_INIT_UNK: u64 = 0x8c;
const AFK_OPC_SEND: u64 = 0xa2;
const AFK_OPC_START_ACK: u64 = 0x86;
const AFK_OPC_SHUTDOWN_ACK: u64 = 0xc1;
const AFK_OPC_SLEEP_ACK: u64 = 0x87;
const AFK_OPC_RECV: u64 = 0x85;
const AFK_MSG_GET_BUF_ACK: u64 = 0xa1 << 48;
const AFK_MSG_INIT: u64 = AFK_OPC_INIT << 48;
const AFK_MSG_INIT_ACK: u64 = 0xa0 << 48;
const AFK_MSG_START: u64 = 0xa3 << 48;
const AFK_MSG_SHUTDOWN: u64 = 0xc0 << 48;
/// Stops an endpoint for a system sleep. It keeps its rings, and `AFK_MSG_START`
/// brings it back.
const AFK_MSG_SLEEP: u64 = 0xa4 << 48;
const AFK_RB_BLOCK_STEP: usize = 0x40;
const EPIC_TYPE_NOTIFY: u32 = 0;
const EPIC_CATEGORY_REPORT: u8 = 0x00;
const EPIC_CATEGORY_NOTIFY: u8 = 0x10;
const EPIC_CATEGORY_REPLY: u8 = 0x20;
/// A request whose arguments describe a transfer the firmware makes itself,
/// such as a buffer it reads by address.
const EPIC_CATEGORY_COMMAND: u8 = 0x30;
/// Set in the subtype of a reply that answers with the request's own subtype:
/// the reply to 0x22 is 0xa2.
const EPIC_SUBTYPE_REPLY_BIT: u16 = 0x80;
const EPIC_SUBTYPE_STD_SERVICE: u16 = 0xc0;
const EPIC_SUBTYPE_FAKEHID_REPORT: u16 = 0xc4;
/// The T8132 firmware sends its gyroscope and accelerometer samples with
/// these report subtypes; they carry the same payload as a fake-HID report.
const EPIC_SUBTYPE_GYRO_REPORT: u16 = 0xc1;
const EPIC_SUBTYPE_ACCEL_REPORT: u16 = 0xc2;
const EPIC_SUBTYPE_RETCODE: u16 = 0x84;
const EPIC_SUBTYPE_RETCODE_PAYLOAD: u16 = 0xa0;
const EPIC_SUBTYPE_STRING: u16 = 0x8a;
/// Replies to the client-open (25) and client-close (26) commands. As with
/// the other replies, the subtype is the request's with bit 7 set, and the
/// body starts with the return code.
const EPIC_SUBTYPE_CLIENT_OPEN_REPLY: u16 = 0x99;
const EPIC_SUBTYPE_CLIENT_CLOSE_REPLY: u16 = 0x9a;
const QE_MAGIC1: u32 = from_fourcc(b" POI");
const QE_MAGIC2: u32 = from_fourcc(b" POA");
/// Bound on the wait for the reply to an EPIC call. The firmware can stop
/// answering, and a caller must not be left in D state forever.
const EPIC_CALL_TIMEOUT_MS: u32 = 5000;
/// Bound on the wait for the shutdown acknowledgments of all endpoints
/// together, so that a firmware that stopped answering costs one timeout.
const AFK_SHUTDOWN_TIMEOUT_MS: u32 = 5000;
/// Bound on the answer to each stop or start around a system sleep.
const AFK_SLEEP_TIMEOUT_MS: u32 = 1000;

// The T8140 AOP boots through a second mailbox, its "setup port", besides the
// RTKit one. Its management endpoint runs a HELLO / endpoint map / power
// handshake, after which five service endpoints each request a host-to-AOP
// message page and an AOP-to-host reply window, which the host hands out of
// an arena it maps through the setup mailbox's own DART stream. Messages are
// a 64-bit word plus the endpoint number.
const SETUP_PAGE: usize = 0x4000;
/// Five message pages plus the reply windows: the endpoints request either
/// 0x400 or 0x1000 16-byte reply entries, one or four pages, and the five of
/// them take eight pages in total.
const SETUP_ARENA_PAGES: usize = 13;
const SETUP_MGMT_EP: u8 = 0;
/// Management message types, in bits 52..60 of the word.
const SETUP_TYPE_HELLO: u64 = 1;
const SETUP_TYPE_HELLO_REPLY: u64 = 2;
const SETUP_TYPE_UNK3: u64 = 3;
const SETUP_TYPE_UNK3_REPLY: u64 = 4;
const SETUP_TYPE_PWR_ACK: u64 = 7;
const SETUP_TYPE_EPMAP: u64 = 8;
const SETUP_TYPE_AP_PWR: u64 = 0xb;
const SETUP_HELLO_VERSION: u64 = 0xc000c;
const SETUP_EPMAP_LAST: u64 = 1 << 51;
const SETUP_AP_PWR_INIT: u64 = 0x220;
const SETUP_AP_PWR_ON: u64 = 0x20;
/// A service endpoint's buffer request: the type in bits 56..64, the number
/// of reply entries in the low 32 bits.
const SETUP_BUFFER_REQUEST: u64 = 0x12;
const SETUP_BUFFER_REQUEST_ACK: u64 = SETUP_BUFFER_REQUEST << 56;
const SETUP_BUFFER_ENTRY_SIZE: usize = 16;
/// The service endpoints that request buffers; boot completes once all of
/// them have theirs.
const SETUP_ENDPOINTS: [u8; 5] = [0x20, 0x21, 0x23, 0x30, 0x32];
/// Service endpoints a setup port may announce in its EPMAP.
const SETUP_MAX_ENDPOINTS: usize = 16;
const SETUP_BOOT_TIMEOUT_MS: u32 = 15000;
/// How long the AP power request waits for the last endpoint map fragment.
const SETUP_MAP_TIMEOUT_MS: u32 = 1000;
// A request to a service endpoint: the payload goes into the endpoint's
// message page, (3 << 60) | length announces it, the firmware answers with a
// result word after writing a status byte at the start of the reply window,
// and 4 << 60 releases the request.
const SETUP_REQUEST_TYPE: u64 = 3 << 60;
const SETUP_REQUEST_DONE: u64 = 4 << 60;
/// The result word of a completed request.
const SETUP_REPLY_READY: u64 = 0x2000000000000001;
/// The result word the ALS calibration is answered with instead.
const SETUP_REPLY_READY_ALT: u64 = 0x2000000000000004;
const SETUP_REPLY_TIMEOUT_MS: u32 = 5000;
/// The ambient light sensor's setup-port endpoint. The firmware does not
/// start the sensor until its calibration has been sent here.
const SETUP_ALS_EP: u8 = 0x21;
/// The low-power microphone's setup-port endpoint, which takes the source
/// ring binding: a 24-byte request of this operation code, the ring's IOVA
/// and its size.
const SETUP_SOURCE_EP: u8 = 0x20;
const SETUP_SET_SOURCE_BUFFER: u64 = 0x6b80_3ce4_92bd_9547;
/// The calibration is an 80-byte message: a 64-bit operation code, a 64-bit
/// body length of 56, and 64 bytes of calibration data sent unchanged (the
/// last eight lie beyond the stated body length).
const ALS_CALIBRATION_LEN: usize = 80;
const ALS_CALIBRATION_OPERATION: u64 = 0x0746_b8d6_6515_2e31;
const ALS_CALIBRATION_BODY_LEN: u64 = 56;
/// The VD6286's calibration blob and the message that carries it (see `als_calibration_message`).
const ALS_SENSOR_BLOB_LEN: usize = 193;
const ALS_SENSOR_MESSAGE_LEN: usize = 216;

mod aop_ring;
mod aop_services;

/// Index into the AFK endpoint tables for RTKit endpoint `ep`, if it is one
/// of the endpoints this driver drives.
/// Iterates over `list`, or over every AFK endpoint if `list` is empty.
struct AfkOrder<'a> {
    list: &'a [u8],
    next: usize,
}

impl<'a> AfkOrder<'a> {
    fn new(list: &'a [u8]) -> AfkOrder<'a> {
        AfkOrder { list, next: 0 }
    }
}

impl Iterator for AfkOrder<'_> {
    type Item = u8;

    fn next(&mut self) -> Option<u8> {
        let at = self.next;
        self.next += 1;
        if self.list.is_empty() {
            (at < AFK_ENDPOINT_COUNT as usize).then(|| AFK_ENDPOINT_START + at as u8)
        } else {
            self.list.get(at).copied()
        }
    }
}

fn afk_endpoint_index(ep: u8) -> Option<usize> {
    ep.checked_sub(AFK_ENDPOINT_START)
        .filter(|i| *i < AFK_ENDPOINT_COUNT)
        .map(usize::from)
}

/// Reads the little-endian `u16` at `off`; `b` must hold it.
fn le_u16(b: &[u8], off: usize) -> u16 {
    u16::from_le_bytes([b[off], b[off + 1]])
}

/// Reads the little-endian `u32` at `off`; `b` must hold it.
fn le_u32(b: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}

/// Reads the little-endian `u64` at `off`; `b` must hold it.
fn le_u64(b: &[u8], off: usize) -> u64 {
    u64::from(le_u32(b, off)) | u64::from(le_u32(b, off + 4)) << 32
}

/// The calibration file as the message the firmware takes on the ALS endpoint. T8140's file is
/// that 80-byte message already. The 14-inch M5 Max's sensor takes the 193-byte blob its
/// firmware keeps for the VD6286 in a longer one: the operation code, the blob's length, the
/// blob and zeros, 216 bytes in all. Returns the message and its length.
fn als_calibration_message(data: &[u8]) -> Option<([u8; ALS_SENSOR_MESSAGE_LEN], usize)> {
    let mut message = [0u8; ALS_SENSOR_MESSAGE_LEN];
    if data.len() == ALS_CALIBRATION_LEN
        && le_u64(data, 0) == ALS_CALIBRATION_OPERATION
        && le_u64(data, 8) == ALS_CALIBRATION_BODY_LEN
    {
        message[..ALS_CALIBRATION_LEN].copy_from_slice(data);
        Some((message, ALS_CALIBRATION_LEN))
    } else if data.len() == ALS_SENSOR_BLOB_LEN {
        message[..8].copy_from_slice(&ALS_CALIBRATION_OPERATION.to_le_bytes());
        message[8..16].copy_from_slice(&(ALS_SENSOR_BLOB_LEN as u64).to_le_bytes());
        message[16..16 + ALS_SENSOR_BLOB_LEN].copy_from_slice(data);
        Some((message, ALS_SENSOR_MESSAGE_LEN))
    } else {
        None
    }
}

#[inline(always)]
fn mem_sync() {
    // SAFETY: a full-system barrier touches no memory or registers of ours.
    unsafe {
        asm!("dsb sy");
    }
}

#[repr(C, packed)]
#[derive(Clone, Copy, Default)]
struct QEHeader {
    magic: u32,
    size: u32,
    channel: u32,
    ty: u32,
}

/// The size of a ring entry header.
const QEH_SIZE: usize = mem::size_of::<QEHeader>();

impl QEHeader {
    fn from_bytes(b: &[u8; QEH_SIZE]) -> QEHeader {
        QEHeader {
            magic: le_u32(b, 0),
            size: le_u32(b, 4),
            channel: le_u32(b, 8),
            ty: le_u32(b, 12),
        }
    }

    fn to_bytes(self) -> [u8; QEH_SIZE] {
        let mut b = [0; QEH_SIZE];
        b[0..4].copy_from_slice(&{ self.magic }.to_le_bytes());
        b[4..8].copy_from_slice(&{ self.size }.to_le_bytes());
        b[8..12].copy_from_slice(&{ self.channel }.to_le_bytes());
        b[12..16].copy_from_slice(&{ self.ty }.to_le_bytes());
        b
    }
}

#[repr(C, packed)]
#[derive(Clone, Copy, Default)]
struct EPICHeader {
    version: u8,
    seq: u16,
    _pad0: u8,
    _unk0: u32,
    timestamp: u64,
    // Subheader
    length: u32,
    sub_version: u8,
    category: u8,
    subtype: u16,
    tag: u16,
    _unk1: u16,
    _pad1: u64,
    inline_len: u32,
}

/// The EPIC header of the T8140 firmware (sub-header version 4): the
/// sub-header carries a timestamp ahead of the tag, and the reply capacity
/// of a call goes into `inline_len`. Same size as the version 2 header.
#[repr(C, packed)]
#[derive(Clone, Copy, Default)]
struct EPICHeaderV4 {
    version: u8,
    seq: u16,
    _pad0: u8,
    _unk0: u32,
    timestamp: u64,
    // Subheader
    length: u32,
    sub_version: u8,
    category: u8,
    subtype: u16,
    sub_timestamp: u64,
    tag: u16,
    _unk1: u16,
    inline_len: u32,
}

const _: () = assert!(mem::size_of::<EPICHeaderV4>() == mem::size_of::<EPICHeader>());

/// The EPIC header fields that message dispatch needs.
struct EPICHeaderFields {
    category: u8,
    subtype: u16,
    tag: u16,
}

impl EPICHeaderFields {
    /// Splits `msg` into its decoded header and its payload, or returns `None`
    /// when `msg` is too short to hold a header. The sub-header version in the
    /// message selects the layout; both layouts share the leading fields.
    fn decode(msg: &[u8]) -> Option<(EPICHeaderFields, &[u8])> {
        if msg.len() < mem::size_of::<EPICHeader>() {
            return None;
        }
        let (hdr, data) = msg.split_at(mem::size_of::<EPICHeader>());
        let tag_offset = if hdr[mem::offset_of!(EPICHeader, sub_version)] >= 4 {
            mem::offset_of!(EPICHeaderV4, tag)
        } else {
            mem::offset_of!(EPICHeader, tag)
        };
        let fields = EPICHeaderFields {
            category: hdr[mem::offset_of!(EPICHeader, category)],
            subtype: le_u16(hdr, mem::offset_of!(EPICHeader, subtype)),
            tag: le_u16(hdr, tag_offset),
        };
        Some((fields, data))
    }
}

/// A service announcement (report subtype [`EPIC_SUBTYPE_STD_SERVICE`]):
/// a NUL-padded 32-byte service name followed by the channel the service
/// answers on. Its trailing 8 bytes are not used here.
const EPIC_ANNOUNCE_NAME_LEN: usize = 32;
const EPIC_ANNOUNCE_CHANNEL_OFFSET: usize = 32;
const EPIC_ANNOUNCE_LEN: usize = 44;

#[pin_data]
struct FutureValue<T> {
    #[pin]
    val: Mutex<Option<T>>,
    #[pin]
    completion: CondVar,
}

impl<T: Unpin> FutureValue<T> {
    fn pin_init() -> impl PinInit<FutureValue<T>> {
        pin_init!(
            FutureValue {
                val <- new_mutex!(None),
                completion <- new_condvar!()
            }
        )
    }
    fn complete(&self, val: T) {
        *self.val.lock() = Some(val);
        self.completion.notify_all();
    }
    /// Waits at most `timeout_ms` for the value; `None` if it did not arrive.
    ///
    /// The wait is uninterruptible: a firmware transaction must not be
    /// abandoned because the calling task has a signal pending, or its reply
    /// would arrive for a call that no longer exists.
    fn wait_timeout(&self, timeout_ms: u32) -> Option<T> {
        self.wait_jiffies(msecs_to_jiffies(timeout_ms)).0
    }
    /// Like `wait_timeout`, but takes the budget in jiffies and also returns
    /// what is left of it, so that several waits can share one deadline.
    fn wait_jiffies(&self, mut left: Jiffies) -> (Option<T>, Jiffies) {
        let mut ret_guard = self.val.lock();
        while ret_guard.is_none() {
            match self.completion.wait_timeout(&mut ret_guard, left) {
                CondVarTimeoutResult::Timeout => {
                    left = 0;
                    break;
                }
                CondVarTimeoutResult::Woken { jiffies }
                | CondVarTimeoutResult::Signal { jiffies } => left = jiffies,
            }
        }
        (ret_guard.take(), left)
    }
    fn reset(&self) {
        *self.val.lock() = None;
    }
}

struct AFKRingBuffer {
    offset: usize,
    block_size: usize,
    buf_size: usize,
}

struct CallResult {
    retcode: u32,
    extra_data: Option<KVec<u8>>,
}

/// An EPIC call in flight on an endpoint. The slot index plus one is the tag
/// the firmware echoes in the reply.
enum CallSlot {
    /// The caller waits for the reply; the buffer receives the reply payload.
    Pending(Arc<FutureValue<CallResult>>, Option<KVec<u8>>),
    /// The caller gave up waiting. The slot stays reserved, so that its tag is
    /// not handed to a later call that the late reply would then complete,
    /// until that reply arrives and is dropped.
    Abandoned,
}

struct AFKEndpoint {
    index: u8,
    /// The AFK handshake was started; only such endpoints are shut down.
    started: bool,
    iomem: Option<Coherent<[u8]>>,
    txbuf: Option<AFKRingBuffer>,
    rxbuf: Option<AFKRingBuffer>,
    seq: u16,
    calls: [Option<CallSlot>; AOP_MAX_CALLS],
    /// For each slot in `calls`, the subtype its call's own reply carries
    /// (the request's subtype with [`EPIC_SUBTYPE_REPLY_BIT`] set), besides
    /// the generic return codes. None on version 4 firmware.
    reply_subtypes: [Option<u16>; AOP_MAX_CALLS],
    /// Messages this endpoint could not handle, for throttling their logging.
    dropped: u32,
}

impl AFKEndpoint {
    fn new(index: u8) -> AFKEndpoint {
        AFKEndpoint {
            index,
            started: false,
            iomem: None,
            txbuf: None,
            rxbuf: None,
            seq: 0,
            calls: [const { None }; AOP_MAX_CALLS],
            reply_subtypes: [None; AOP_MAX_CALLS],
            dropped: 0,
        }
    }

    fn start(&self, rtkit: Pin<&mut rtkit::RtKit<AopData>>) -> Result<()> {
        rtkit.send_message(self.index, AFK_MSG_INIT)
    }

    fn stop(&self, rtkit: Pin<&mut rtkit::RtKit<AopData>>) -> Result<()> {
        rtkit.send_message(self.index, AFK_MSG_SHUTDOWN)
    }

    fn recv_message(
        &mut self,
        client: ArcBorrow<'_, AopData>,
        rtkit: Pin<&mut rtkit::RtKit<AopData>>,
        msg: u64,
    ) -> Result<()> {
        let opc = msg >> 48;
        match opc {
            AFK_OPC_INIT => {
                rtkit.send_message(self.index, AFK_MSG_INIT_ACK)?;
            }
            AFK_OPC_GET_BUF => {
                self.recv_get_buf(client.dev.clone(), rtkit, msg)?;
            }
            AFK_OPC_INIT_UNK => {} // no-op
            AFK_OPC_START_ACK | AFK_OPC_SLEEP_ACK => client.sleep_answered(self.index),
            AFK_OPC_INIT_RX => {
                if self.rxbuf.is_some() {
                    dev_err!(
                        client.dev,
                        "Got InitRX message with existing rxbuf at endpoint {}",
                        self.index
                    );
                    return Err(EIO);
                }
                self.rxbuf = Some(self.parse_ring_buf(msg)?);
                if self.txbuf.is_some() {
                    rtkit.send_message(self.index, AFK_MSG_START)?;
                }
            }
            AFK_OPC_INIT_TX => {
                if self.txbuf.is_some() {
                    dev_err!(
                        client.dev,
                        "Got InitTX message with existing txbuf at endpoint {}",
                        self.index
                    );
                    return Err(EIO);
                }
                self.txbuf = Some(self.parse_ring_buf(msg)?);
                if self.rxbuf.is_some() {
                    rtkit.send_message(self.index, AFK_MSG_START)?;
                }
            }
            AFK_OPC_RECV => {
                self.recv_rb(client)?;
            }
            AFK_OPC_SHUTDOWN_ACK => {
                client.shutdown_complete(self.index);
            }
            _ => dev_err!(
                client.dev,
                "AFK endpoint {} got unknown message {}",
                self.index,
                msg
            ),
        }
        Ok(())
    }

    /// Decodes an InitRX/InitTX message: a ring of `size` bytes at `offset`
    /// in the shared buffer, laid out as three header blocks (buffer size,
    /// read pointer, write pointer) followed by `buf_size` bytes of entries.
    fn parse_ring_buf(&self, msg: u64) -> Result<AFKRingBuffer> {
        let msg = msg as usize;
        let size = ((msg >> 16) & 0xFFFF) * AFK_RB_BLOCK_STEP;
        let offset = ((msg >> 32) & 0xFFFF) * AFK_RB_BLOCK_STEP;
        let iomem_size = self.iomem.as_ref().ok_or(ENXIO)?.size();
        let buf_size = self.iomem_read32(offset)? as usize;
        let block_size = size.checked_sub(buf_size).ok_or(EIO)? / 3;
        let end = offset.checked_add(size).ok_or(EIO)?;
        if end > iomem_size || buf_size == 0 || block_size == 0 || !block_size.is_power_of_two() {
            return Err(EIO);
        }
        Ok(AFKRingBuffer {
            offset,
            block_size,
            buf_size,
        })
    }

    /// Returns a pointer to `len` bytes at `off` in the shared buffer after
    /// checking that they lie inside it.
    fn iomem_ptr(&self, off: usize, len: usize) -> Result<*mut u8> {
        let iomem = self.iomem.as_ref().ok_or(ENXIO)?;
        let end = off.checked_add(len).ok_or(EIO)?;
        if end > iomem.size() {
            return Err(EIO);
        }
        // SAFETY: `off + len` does not exceed the size of the allocation, so
        // the offset pointer stays inside it.
        Ok(unsafe { iomem.as_mut_ptr().cast::<u8>().add(off) })
    }

    /// Writes one of the ring's pointer words. The firmware polls the word
    /// concurrently, so the write is volatile.
    fn iomem_write32(&mut self, off: usize, data: u32) -> Result<()> {
        if off % mem::align_of::<u32>() != 0 {
            return Err(EIO);
        }
        let ptr = self.iomem_ptr(off, mem::size_of::<u32>())?;
        // SAFETY: `ptr` is valid for four bytes and aligned for a `u32`. A
        // volatile write is the kernel's WRITE_ONCE() for a word the device
        // reads at any time.
        unsafe { ptr.cast::<u32>().write_volatile(data.to_le()) };
        Ok(())
    }

    /// Reads one of the ring's pointer words. The firmware updates the word
    /// concurrently, so the read is volatile.
    fn iomem_read32(&self, off: usize) -> Result<u32> {
        if off % mem::align_of::<u32>() != 0 {
            return Err(EIO);
        }
        let ptr = self.iomem_ptr(off, mem::size_of::<u32>())?;
        // SAFETY: `ptr` is valid for four bytes and aligned for a `u32`. A
        // volatile read is the kernel's READ_ONCE() for a word the device
        // writes at any time.
        Ok(u32::from_le(unsafe { ptr.cast::<u32>().read_volatile() }))
    }

    /// Copies a ring entry out of the shared buffer. Callers only read
    /// entries between the read and the write pointer, which the firmware
    /// has finished writing and does not touch again until the read pointer
    /// passes them.
    fn memcpy_from_iomem(&self, off: usize, target: &mut [u8]) -> Result<()> {
        let src = self.iomem_ptr(off, target.len())?;
        // SAFETY: `src` is valid for `target.len()` bytes, `target` is a
        // distinct allocation, and by the ring protocol (see above) the device
        // does not write the entry while it is copied.
        unsafe { ptr::copy_nonoverlapping(src, target.as_mut_ptr(), target.len()) };
        Ok(())
    }

    /// Copies a ring entry into the shared buffer. Callers only write between
    /// the write and the read pointer, which the firmware does not read until
    /// the write pointer is advanced past the entry.
    fn memcpy_to_iomem(&mut self, off: usize, src: &[u8]) -> Result<()> {
        let dst = self.iomem_ptr(off, src.len())?;
        // SAFETY: `dst` is valid for `src.len()` bytes, `src` is a distinct
        // allocation, and by the ring protocol (see above) the device does
        // not access the entry while it is written.
        unsafe { ptr::copy_nonoverlapping(src.as_ptr(), dst, src.len()) };
        Ok(())
    }

    fn recv_get_buf(
        &mut self,
        dev: ARef<device::Device>,
        rtkit: Pin<&mut rtkit::RtKit<AopData>>,
        msg: u64,
    ) -> Result<()> {
        let size = ((msg & 0xFFFF0000) >> 16) as usize * AFK_RB_BLOCK_STEP;
        if self.iomem.is_some() {
            dev_err!(
                dev,
                "Got GetBuf message with existing buffer on endpoint {}",
                self.index
            );
            return Err(EIO);
        }
        // SAFETY: This runs from the RTKit receive worker. The RTKit handle
        // is dropped by `AopData::remove()`, which runs from unbind or from a
        // failed probe while the device is still bound, and no callback runs
        // once that drop has returned. So the device is bound for as long as
        // this callback runs.
        let bound_dev = unsafe { dev.as_bound() };
        let iomem = Coherent::<u8>::zeroed_slice(bound_dev, size, GFP_KERNEL)?;
        let iova = iomem.dma_address();
        // Own the buffer before its address leaves the host: should the
        // doorbell fail after the firmware has seen the message, the buffer
        // must not go back to the allocator while the firmware uses it.
        self.iomem = Some(iomem);
        rtkit.send_message(self.index, AFK_MSG_GET_BUF_ACK | iova)?;
        Ok(())
    }

    fn recv_rb(&mut self, client: ArcBorrow<'_, AopData>) -> Result<()> {
        let (buf_offset, block_size, buf_size) = match self.rxbuf.as_ref() {
            Some(b) => (b.offset, b.block_size, b.buf_size),
            None => {
                dev_err!(
                    client.dev,
                    "Got Recv message with no rxbuf at endpoint {}",
                    self.index
                );
                return Err(EIO);
            }
        };
        let mut rptr = self.iomem_read32(buf_offset + block_size)? as usize;
        let mut wptr = self.iomem_read32(buf_offset + block_size * 2)? as usize;
        mem_sync();
        let base = buf_offset + block_size * 3;
        let mut msg_buf = KVec::new();
        let ring = match aop_ring::Ring::new(buf_size, block_size) {
            Ok(ring) => ring,
            Err(e) => {
                dev_err!(
                    client.dev,
                    "Invalid ring on ep {}: size {:#x} block {:#x}",
                    self.index,
                    buf_size,
                    block_size
                );
                return Err(e);
            }
        };
        // Entries the producer adds while this pass runs beyond one ring's
        // worth are left for the doorbell that announces them.
        let mut budget = ring.capacity();
        loop {
            if ring.check_ptr(rptr).is_err() || ring.check_ptr(wptr).is_err() {
                dev_err!(
                    client.dev,
                    "Ring pointers out of range on ep {}: rptr {:#x} wptr {:#x}",
                    self.index,
                    rptr,
                    wptr
                );
                return Err(EIO);
            }
            if wptr == rptr || budget == 0 {
                break;
            }
            budget -= 1;
            let mut last = QEHeader::default();
            let read = ring.read_entry(rptr, |ptr| {
                let mut qeh_bytes = [0; QEH_SIZE];
                self.memcpy_from_iomem(base + ptr, &mut qeh_bytes)?;
                last = QEHeader::from_bytes(&qeh_bytes);
                Ok(last)
            });
            let Ok((qeh, entry, next)) = read else {
                let (magic, size) = (last.magic, last.size);
                dev_err!(
                    client.dev,
                    "Invalid entry on ep {} at {:#x}: magic {:x} size {:#x}",
                    self.index,
                    rptr,
                    magic,
                    size
                );
                return Err(EIO);
            };
            msg_buf.resize(qeh.size as usize, 0, GFP_KERNEL)?;
            self.memcpy_from_iomem(base + entry + QEH_SIZE, &mut msg_buf)?;
            // A message the endpoint cannot handle is skipped. The ring
            // position is still good, and not advancing past the entry would
            // read it again on every doorbell and stall the endpoint for good.
            match EPICHeaderFields::decode(&msg_buf) {
                None => {
                    self.drop_message(&client.dev, fmt!("short message ({} bytes)", msg_buf.len()))
                }
                Some((header, msg)) => {
                    if let Err(e) = self.handle_ipc(client, &qeh, &header, msg) {
                        let channel = qeh.channel;
                        self.drop_message(
                            &client.dev,
                            fmt!(
                                "category {:#x} subtype {:#x} tag {} on channel {}: {:?}",
                                header.category,
                                header.subtype,
                                header.tag,
                                channel,
                                e
                            ),
                        );
                    }
                }
            }
            rptr = next;
            mem_sync();
            self.iomem_write32(buf_offset + block_size, rptr as u32)?;
            wptr = self.iomem_read32(buf_offset + block_size * 2)? as usize;
            mem_sync();
        }
        Ok(())
    }
    /// A reply with no matching call on a session restored from hibernation is
    /// a leftover firmware completion for a request that is not in this
    /// kernel. Drop it without a warning. Any other unmatched reply — including
    /// one on a fresh post-restore session — is still an error.
    fn stale_reply_result(hib_frozen: bool, hibernate_restored: bool) -> Result<()> {
        if hib_frozen && hibernate_restored {
            Ok(())
        } else {
            Err(ENOENT)
        }
    }

    fn stale_reply_after_restore(client: ArcBorrow<'_, AopData>) -> Result<()> {
        // SAFETY: only reads a flag the PM core keeps until the next snapshot.
        Self::stale_reply_result(client.hib_frozen.load(Acquire), unsafe {
            bindings::pm_hibernate_is_restored()
        })
    }

    /// Counts a message the endpoint could not handle and logs it. The log
    /// is throttled to the powers of two of the count, so that a stream of
    /// such messages cannot flood it.
    fn drop_message(&mut self, dev: &device::Device, why: fmt::Arguments<'_>) {
        self.dropped = self.dropped.saturating_add(1);
        if self.dropped.is_power_of_two() {
            dev_warn!(
                dev,
                "Endpoint {:#04x} dropped a message: {} ({} so far)",
                self.index,
                why,
                self.dropped
            );
        }
    }
    /// Dispatches one message. An error means the message was not handled;
    /// the caller logs it and skips the message.
    fn handle_ipc(
        &mut self,
        client: ArcBorrow<'_, AopData>,
        qhdr: &QEHeader,
        ehdr: &EPICHeaderFields,
        data: &[u8],
    ) -> Result<()> {
        let subtype = ehdr.subtype;
        if ehdr.category == EPIC_CATEGORY_REPORT {
            if subtype == EPIC_SUBTYPE_STD_SERVICE {
                if data.len() < EPIC_ANNOUNCE_LEN {
                    return Err(EMSGSIZE);
                }
                let name = &data[..EPIC_ANNOUNCE_NAME_LEN];
                let name = &name[..name.iter().position(|x| *x == 0).unwrap_or(name.len())];
                let chan = le_u32(data, EPIC_ANNOUNCE_CHANNEL_OFFSET);
                return Into::<Arc<_>>::into(client).register_service(self, chan, name);
            } else if subtype == EPIC_SUBTYPE_FAKEHID_REPORT
                || subtype == EPIC_SUBTYPE_GYRO_REPORT
                || subtype == EPIC_SUBTYPE_ACCEL_REPORT
            {
                return client.process_fakehid_report(self, qhdr.channel, data);
            } else if client.process_report(self, qhdr.channel, subtype, data)? {
                return Ok(());
            }
            // A report nobody listens for.
            return Err(ENOENT);
        } else if ehdr.category == EPIC_CATEGORY_REPLY {
            // A reply in its call's own subtype names that call by its tag.
            let own_reply = (ehdr.tag as usize)
                .checked_sub(1)
                .filter(|&slot| slot < self.calls.len() && self.calls[slot].is_some())
                .is_some_and(|slot| self.reply_subtypes[slot] == Some(subtype));
            if subtype == EPIC_SUBTYPE_RETCODE_PAYLOAD
                || subtype == EPIC_SUBTYPE_RETCODE
                || subtype == EPIC_SUBTYPE_STRING
                || subtype == EPIC_SUBTYPE_CLIENT_OPEN_REPLY
                || subtype == EPIC_SUBTYPE_CLIENT_CLOSE_REPLY
                || own_reply
            {
                if data.len() < mem::size_of::<u32>() {
                    return Err(EMSGSIZE);
                }
                let retcode = le_u32(data, 0);
                let tag = ehdr.tag as usize;
                let slot = match tag.checked_sub(1) {
                    Some(slot) if slot < self.calls.len() && self.calls[slot].is_some() => slot,
                    // The version 4 firmware does not echo the tag. Calls on
                    // such an endpoint are serialized, and none is started
                    // while an abandoned one is outstanding, so at most one
                    // slot is in use and the reply belongs to it.
                    _ if client.epic_v4 => {
                        match self.calls.iter().position(|c| c.is_some()) {
                            Some(slot) => slot,
                            None => return Self::stale_reply_after_restore(client),
                        }
                    }
                    _ if tag == 0 || tag > self.calls.len() => return Err(EINVAL),
                    _ => return Self::stale_reply_after_restore(client),
                };
                let tag = slot + 1;
                let (future, ret) = match self.calls[slot].take() {
                    Some(CallSlot::Pending(future, ret)) => (future, ret),
                    Some(CallSlot::Abandoned) => {
                        // The late reply to a call that timed out; its slot
                        // is free again.
                        if Self::stale_reply_after_restore(client).is_err() {
                            dev_warn!(
                                client.dev,
                                "Late reply for tag {} on endpoint {}",
                                tag,
                                self.index
                            );
                        }
                        return Ok(());
                    }
                    None => return Self::stale_reply_after_restore(client),
                };
                let extra_data = ret.map(|mut ret| {
                    let len = cmp::min(data.len() - 4, ret.len());
                    ret[..len].copy_from_slice(&data[4..(len + 4)]);
                    ret.truncate(len);
                    ret
                });
                future.complete(CallResult {
                    retcode,
                    extra_data,
                });

                return Ok(());
            }
            return Err(EINVAL);
        }
        Err(EINVAL)
    }
    /// Writes one entry into the transmit ring and returns the doorbell
    /// message that announces it. Nothing is visible to the firmware until
    /// that message is sent.
    fn write_entry(
        &mut self,
        client: &AopData,
        channel: u32,
        ty: u32,
        header: &[u8],
        data: &[u8],
    ) -> Result<u64> {
        let (buf_offset, block_size, buf_size) = match self.txbuf.as_ref() {
            Some(b) => (b.offset, b.block_size, b.buf_size),
            None => {
                dev_err!(
                    client.dev,
                    "Attempting to send message with no txbuf at endpoint {}",
                    self.index
                );
                return Err(EIO);
            }
        };
        let base = buf_offset + block_size * 3;
        mem_sync();
        let rptr = self.iomem_read32(buf_offset + block_size)? as usize;
        let wptr = self.iomem_read32(buf_offset + block_size * 2)? as usize;
        let ring = aop_ring::Ring::new(buf_size, block_size)?;
        if ring.check_ptr(rptr).is_err() || ring.check_ptr(wptr).is_err() {
            dev_err!(
                client.dev,
                "Tx ring pointers out of range at endpoint {}: rptr {:#x} wptr {:#x}",
                self.index,
                rptr,
                wptr
            );
            return Err(EIO);
        }
        let payload_len = header.len().checked_add(data.len()).ok_or(EIO)?;
        let Ok((entry, next)) = ring.write_entry(rptr, wptr, payload_len) else {
            dev_err!(client.dev, "Tx buffer full at endpoint {}", self.index);
            return Err(EIO);
        };
        let qeh = QEHeader {
            magic: QE_MAGIC1,
            size: u32::try_from(payload_len).map_err(|_| EIO)?,
            channel,
            ty,
        };
        let qeh_bytes = qeh.to_bytes();
        if entry != wptr {
            self.memcpy_to_iomem(base + wptr, &qeh_bytes)?;
        }
        self.memcpy_to_iomem(base + entry, &qeh_bytes)?;
        self.memcpy_to_iomem(base + entry + QEH_SIZE, header)?;
        self.memcpy_to_iomem(base + entry + QEH_SIZE + header.len(), data)?;
        mem_sync();
        self.iomem_write32(buf_offset + block_size * 2, next as u32)?;
        Ok(next as u64 | (AFK_OPC_SEND << 48))
    }
    fn epic_notify(
        &mut self,
        client: &AopData,
        rtkit: Pin<&mut rtkit::RtKit<AopData>>,
        channel: u32,
        subtype: u16,
        data: &[u8],
        ret: Option<KVec<u8>>,
    ) -> Result<Arc<FutureValue<CallResult>>> {
        self.epic_send(
            client,
            rtkit,
            channel,
            EPIC_CATEGORY_NOTIFY,
            subtype,
            0,
            data,
            ret,
        )
    }
    /// Sends a command: the request names its arguments' length in
    /// `inline_len` and the reply comes back as the subtype with
    /// [`EPIC_SUBTYPE_REPLY_BIT`] set. Only the version 2 header is
    /// known to carry a command.
    #[allow(clippy::too_many_arguments)]
    fn epic_command(
        &mut self,
        client: &AopData,
        rtkit: Pin<&mut rtkit::RtKit<AopData>>,
        channel: u32,
        subtype: u16,
        inline_len: u32,
        data: &[u8],
        ret: KVec<u8>,
    ) -> Result<Arc<FutureValue<CallResult>>> {
        if client.epic_v4 {
            return Err(EOPNOTSUPP);
        }
        self.epic_send(
            client,
            rtkit,
            channel,
            EPIC_CATEGORY_COMMAND,
            subtype,
            inline_len,
            data,
            Some(ret),
        )
    }
    #[allow(clippy::too_many_arguments)]
    fn epic_send(
        &mut self,
        client: &AopData,
        rtkit: Pin<&mut rtkit::RtKit<AopData>>,
        channel: u32,
        category: u8,
        subtype: u16,
        inline_len: u32,
        data: &[u8],
        ret: Option<KVec<u8>>,
    ) -> Result<Arc<FutureValue<CallResult>>> {
        // A crashed firmware takes no more messages and answers none. Refuse the call before it
        // reserves a tag: a tag reserved now is never released, and once they are all gone every
        // caller would see "too many inflight calls" instead of the crash.
        if client.crashed.load(Acquire) {
            return Err(ENODEV);
        }
        if client.epic_v4
            && self
                .calls
                .iter()
                .any(|c| matches!(c, Some(CallSlot::Abandoned)))
        {
            // Replies carry no tag here: until the reply to the abandoned call
            // has arrived, a new call's reply could not be told from it.
            dev_dbg!(
                client.dev,
                "Endpoint {:#04x} waits for a late reply, call refused",
                self.index
            );
            return Err(EIO);
        }
        let Some(slot) = self.calls.iter().position(|c| c.is_none()) else {
            dev_err!(
                client.dev,
                "Too many inflight calls on endpoint {}",
                self.index
            );
            return Err(EIO);
        };
        // Besides the generic return codes, a service may answer with the
        // request's own subtype and bit 7 set (the voice trigger's start,
        // 0x23, with 0xa3; its configure command, 0x22, with 0xa2). The
        // version 4 firmware echoes no tag to match such a reply by.
        self.reply_subtypes[slot] = (!client.epic_v4).then_some(subtype | EPIC_SUBTYPE_REPLY_BIT);
        let call = Arc::pin_init(FutureValue::pin_init(), GFP_KERNEL)?;
        let tag = (slot + 1) as u16;
        let hdr_v2 = EPICHeader {
            version: 2,
            seq: self.seq,
            length: data.len() as u32,
            sub_version: 2,
            category,
            subtype,
            tag,
            inline_len,
            ..EPICHeader::default()
        };
        // The version 4 firmware wants the reply capacity advertised; a
        // property read is answered even with zero, other calls may not be.
        let hdr_v4 = EPICHeaderV4 {
            version: 2,
            seq: self.seq,
            length: data.len() as u32,
            sub_version: 4,
            category,
            subtype,
            tag,
            inline_len: ret.as_ref().map_or(0, |ret| ret.len() as u32),
            ..EPICHeaderV4::default()
        };
        // SAFETY: Both headers are packed plain-data structs that outlive the
        // slice, which covers exactly the bytes of the one selected.
        let hdr_bytes = unsafe {
            if client.epic_v4 {
                slice::from_raw_parts(
                    ptr::from_ref(&hdr_v4).cast::<u8>(),
                    mem::size_of::<EPICHeaderV4>(),
                )
            } else {
                slice::from_raw_parts(
                    ptr::from_ref(&hdr_v2).cast::<u8>(),
                    mem::size_of::<EPICHeader>(),
                )
            }
        };
        let doorbell = self.write_entry(client, channel, EPIC_TYPE_NOTIFY, hdr_bytes, data)?;
        self.seq = self.seq.wrapping_add(1);
        self.calls[slot] = Some(CallSlot::Pending(call.clone(), ret));
        if let Err(e) = rtkit.send_message(self.index, doorbell) {
            // The entry is in the ring and the next doorbell delivers it, so
            // its reply still arrives; keep the tag reserved until it does.
            self.calls[slot] = Some(CallSlot::Abandoned);
            return Err(e);
        }
        Ok(call)
    }
    /// Gives up on `call`: its slot stays reserved until the reply arrives.
    fn abandon_call(&mut self, call: &Arc<FutureValue<CallResult>>) {
        for slot in self.calls.iter_mut() {
            if let Some(CallSlot::Pending(pending, _)) = slot {
                if Arc::ptr_eq(pending, call) {
                    *slot = Some(CallSlot::Abandoned);
                    return;
                }
            }
        }
    }
}

struct ListenerEntry {
    svc: EPICService,
    listener: Arc<dyn FakehidListener>,
}

struct ReportListenerEntry {
    svc: EPICService,
    subtype: u16,
    listener: Arc<dyn ReportListener>,
}

/// The source ring and whether the firmware is known to have taken it.
struct SourceRingBinding {
    ring: Arc<SourceRing>,
    /// The bind request completed. Until then the firmware may or may not
    /// hold the ring, so it is neither freed nor bound again.
    confirmed: bool,
}

/// One of the setup port's service endpoints, once it has its buffers: a
/// host-to-AOP message page and an AOP-to-host reply window in the arena.
#[derive(Clone, Copy)]
struct SetupEndpoint {
    ep: u8,
    tx_iova: u64,
    rx_iova: u64,
    /// A request is outstanding; the endpoint takes one at a time.
    busy: bool,
    /// The outstanding request timed out. The endpoint stays busy until the
    /// reply arrives, so that it cannot be taken for a later request's.
    abandoned: bool,
    /// The last word received on the endpoint that was not a buffer request.
    reply: Option<u64>,
}

struct SetupState {
    /// `None` until the port is opened and again once it is closed.
    mbox: Option<mailbox::Mailbox<SetupPortCallback>>,
    arena: Option<Coherent<[u8]>>,
    /// The next unassigned page of the arena.
    next_page: usize,
    endpoints: [Option<SetupEndpoint>; SETUP_MAX_ENDPOINTS],
    /// The service endpoints that must get buffers: T8140's fixed set, or
    /// those the EPMAP announces.
    expected: [u8; SETUP_MAX_ENDPOINTS],
    expected_count: usize,
    epmap_endpoints: bool,
    /// Boot also waits for the system endpoints (below 0x20) it maps.
    wait_system: bool,
    map_done: bool,
    ap_ready: bool,
    power_sent: bool,
    /// The protocol broke down; waiters give up instead of timing out.
    failed: bool,
}

impl SetupState {
    fn new(epmap_endpoints: bool, wait_system: bool) -> SetupState {
        let mut expected = [0; SETUP_MAX_ENDPOINTS];
        let mut expected_count = 0;
        if !epmap_endpoints {
            expected[..SETUP_ENDPOINTS.len()].copy_from_slice(&SETUP_ENDPOINTS);
            expected_count = SETUP_ENDPOINTS.len();
        }
        SetupState {
            mbox: None,
            arena: None,
            next_page: 0,
            endpoints: [None; SETUP_MAX_ENDPOINTS],
            expected,
            expected_count,
            epmap_endpoints,
            wait_system,
            map_done: false,
            ap_ready: false,
            power_sent: false,
            failed: false,
        }
    }

    fn endpoint_mut(&mut self, ep: u8) -> Option<&mut SetupEndpoint> {
        self.endpoints.iter_mut().flatten().find(|e| e.ep == ep)
    }

    fn endpoint_count(&self) -> usize {
        self.endpoints.iter().flatten().count()
    }

    fn arena_iova(&self) -> Result<u64> {
        Ok(self.arena.as_ref().ok_or(ENXIO)?.dma_address())
    }

    /// Returns a pointer to `len` bytes at `off` in the arena after checking
    /// that they lie inside it.
    fn arena_ptr(&self, off: usize, len: usize) -> Result<*mut u8> {
        let arena = self.arena.as_ref().ok_or(ENXIO)?;
        let end = off.checked_add(len).ok_or(EINVAL)?;
        if end > arena.size() {
            return Err(EINVAL);
        }
        // SAFETY: `off + len` does not exceed the size of the allocation, so
        // the offset pointer stays inside it.
        Ok(unsafe { arena.as_mut_ptr().cast::<u8>().add(off) })
    }

    /// The offset of an endpoint buffer in the arena.
    fn arena_offset(&self, iova: u64) -> Result<usize> {
        let off = iova.checked_sub(self.arena_iova()?).ok_or(EINVAL)?;
        usize::try_from(off).map_err(|_| EINVAL)
    }

    /// Boot is complete once the AP power state is on and every service
    /// endpoint has its buffers. A system endpoint that never asks for one
    /// is not waited for unless `wait_system` is set.
    fn ready(&self) -> bool {
        self.ap_ready
            && self.expected_count != 0
            && self.expected[..self.expected_count]
                .iter()
                .zip(self.endpoints.iter())
                .all(|(ep, slot)| {
                    slot.is_some() || (!self.wait_system && *ep < AFK_ENDPOINT_START)
                })
    }

    /// Sends one word to a setup-port endpoint. Callers run in process
    /// context, so the send may sleep for room in the mailbox FIFO.
    fn send(&self, ep: u8, word: u64) -> Result<()> {
        let mbox = self.mbox.as_ref().ok_or(ENXIO)?;
        mbox.send(
            mailbox::Message {
                msg0: word,
                msg1: u32::from(ep),
            },
            false,
        )
    }

    /// The word that hands a buffer to the firmware:
    /// (5 << 60) | (host_to_aop << 54) | (pages << 48) | (iova >> 4).
    fn shared_descriptor(iova: u64, pages: usize, host_to_aop: bool) -> u64 {
        (5u64 << 60) | (u64::from(host_to_aop) << 54) | ((pages as u64) << 48) | (iova >> 4)
    }
}

struct SetupPortCallback;

impl mailbox::MailCallback for SetupPortCallback {
    type Data = Arc<AopData>;

    /// Runs in hard IRQ context: hands the message to the ordered setup
    /// queue, which is all that may be done here. A message that cannot be
    /// queued is lost, and the protocol state with it.
    fn recv_message(data: <Self::Data as ForeignOwnable>::Borrowed<'_>, msg: mailbox::Message) {
        let queued = SetupRxWork::new(data.into(), msg).map(|work| {
            if let Some(queue) = data.setup_queue.as_ref() {
                queue.enqueue(work);
            }
        });
        if queued.is_err() {
            data.setup_lost.store(true, Release);
            data.setup_cv.notify_all();
        }
    }
}

/// One received setup-port message on its way to the setup queue.
#[pin_data]
struct SetupRxWork {
    data: Arc<AopData>,
    msg: mailbox::Message,
    #[pin]
    work: Work<SetupRxWork>,
}

impl_has_work! {
    impl HasWork<Self, 0> for SetupRxWork { self.work }
}

impl SetupRxWork {
    /// Allocates atomically: the caller is the mailbox interrupt handler.
    fn new(data: Arc<AopData>, msg: mailbox::Message) -> Result<Pin<KBox<Self>>> {
        KBox::pin_init(
            pin_init!(SetupRxWork {
                data,
                msg,
                work <- new_work!("SetupRxWork::work"),
            }),
            GFP_ATOMIC,
        )
    }
}

impl WorkItem for SetupRxWork {
    type Pointer = Pin<KBox<SetupRxWork>>;

    fn run(this: Pin<KBox<SetupRxWork>>) {
        this.data.setup_receive(this.msg);
    }
}

/// A service platform device registered by this driver. It is unregistered
/// explicitly by [`AopData::remove`]; nothing else touches the pointer.
struct ChildDevice(NonNull<bindings::platform_device>);

// SAFETY: The only operation on the pointer is `platform_device_unregister()`,
// which may be called from any thread.
unsafe impl Send for ChildDevice {}

/// A driver override that no driver matches: keeps a service device from
/// binding again once its transport is gone but it has to stay registered.
const RETIRED_DRIVER_OVERRIDE: &CStr = c_str!("apple-aop-retired");

/// Set once a shutdown could not be confirmed. The firmware may still be
/// running on the retained buffers, so the device is not brought up again
/// before a reboot.
static RETIRED: Atomic<bool> = Atomic::new(false);

/// Set by unbind when the ASC CPU run bit reads 0: the co-processor was
/// halted underneath this instance, as the boot loader stages it on every
/// boot, including the one that resumes a hibernation image. A halted CPU
/// neither answers nor DMAs, so the teardown sends nothing and frees
/// everything, and the next probe starts the staged firmware as at boot.
static HALTED_AT_UNBIND: Atomic<bool> = Atomic::new(false);

/// Set by unbind with [`HALTED_AT_UNBIND`], cleared once the next probe set
/// the run bit: that probe starts firmware staged by a boot other than the one
/// this kernel was started on, so it maps that boot's firmware regions
/// ([`AopData::remap_fw_regions_cold`]).
static COLD_REPROBE: Atomic<bool> = Atomic::new(false);

/// Bound both the cold-resume scratch array and the saved set. The T8132
/// AOP's memory-region list has 18 entries including MMIO windows. Round
/// up to the next power of two, keeping the scratch array below 1 KiB.
const FW_SET_MAX: usize = 32;

/// Number of regions mapped in the default domain, or -1 to use the
/// original device tree until the first successful cold remap.
static FW_CUR_LEN: AtomicI32 = AtomicI32::new(-1);
static FW_CUR: [[AtomicU64; 3]; FW_SET_MAX] =
    [const { [const { AtomicU64::new(0) }; 3] }; FW_SET_MAX];

impl ChildDevice {
    /// Keeps the child from binding to any driver again; it stays registered.
    fn retire(&self) {
        // SAFETY: The device is registered, so its embedded `struct device` is
        // valid, and the override string is NUL-terminated.
        let ret = unsafe {
            bindings::__device_set_driver_override(
                ptr::addr_of_mut!((*self.0.as_ptr()).dev),
                RETIRED_DRIVER_OVERRIDE.as_char_ptr(),
                RETIRED_DRIVER_OVERRIDE.to_bytes().len(),
            )
        };
        // Only an allocation failure; the device is unbound either way and
        // the retired flag keeps the parent from coming back.
        let _ = ret;
    }

    /// Unbinds the child's driver while the child stays registered.
    fn release_driver(&self) {
        // SAFETY: The pointer came from a successful
        // `platform_device_register_full()` and the device is still
        // registered, so its embedded `struct device` is valid.
        unsafe { bindings::device_release_driver(ptr::addr_of_mut!((*self.0.as_ptr()).dev)) };
    }

    fn unregister(self) {
        // SAFETY: The pointer came from a successful
        // `platform_device_register_full()` and is unregistered exactly once,
        // here, because this consumes `self`.
        unsafe { bindings::platform_device_unregister(self.0.as_ptr()) };
    }
}

#[pin_data]
struct AopData {
    dev: ARef<device::Device>,
    /// The firmware speaks EPIC with version 4 sub-headers.
    epic_v4: bool,
    /// Runs the service registrations one at a time; drained on removal.
    registration_queue: OwnedQueue,
    /// The services that have a device, registered or queued. Taken to queue
    /// a registration and by the start of removal, so that nothing is queued
    /// once the queue drains. Never held across a drain.
    #[pin]
    registration_gate: Mutex<aop_services::Claims>,
    motion: Arc<Mutex<MotionCalibration>>,
    /// Set once by the first teardown; later teardowns return at once.
    removing: Atomic<bool>,
    /// Set when the transport starts closing; no call is started after it.
    transport_closing: Atomic<bool>,
    /// Set by `aop_freeze` before a hibernation snapshot (and reinforced by
    /// `aop_restore`), cleared by `aop_thaw`. Carried into the restored image
    /// so stale-reply suppression applies only to the pre-hibernation session,
    /// not to a freshly reprobed `AopData` after restore.
    hib_frozen: Atomic<bool>,
    /// The co-processor was started; only then is there anything to shut
    /// down and to retain.
    cpu_started: Atomic<bool>,
    /// Shut the co-processor down on removal, and if that cannot be
    /// confirmed, retain everything it may still DMA to.
    quiesce_on_unbind: bool,
    /// The endpoints that have to start; empty means all advertised ones.
    required_endpoints: &'static [u8],
    /// Runs the setup-port messages in order; only on firmware with a setup
    /// port.
    setup_queue: Option<OwnedQueue>,
    /// A setup-port message could not be queued from the interrupt handler.
    setup_lost: Atomic<bool>,
    #[pin]
    setup: Mutex<SetupState>,
    /// Signalled after every setup-port message.
    #[pin]
    setup_cv: CondVar,
    #[pin]
    rtkit: Mutex<Option<rtkit::RtKit<AopData>>>,
    #[pin]
    endpoints: [Mutex<AFKEndpoint>; AFK_ENDPOINT_COUNT as usize],
    /// Serializes EPIC calls per endpoint so callers queue for their turn,
    /// keeping version 4 tagless replies unambiguous, preventing concurrent
    /// overlapping service requests on shared endpoints (such as audio), and
    /// letting `sleep_enter()` drain in-flight calls on every hardware model.
    #[pin]
    call_turn: [Mutex<()>; AFK_ENDPOINT_COUNT as usize],
    #[pin]
    ep_shutdown: [FutureValue<()>; AFK_ENDPOINT_COUNT as usize],
    /// Answers to the stop and start of each endpoint around a system sleep.
    #[pin]
    ep_sleep: [FutureValue<()>; AFK_ENDPOINT_COUNT as usize],
    /// The order endpoints stop for a system sleep and start after it, from
    /// the device tree where it gives one. Empty means all started ones in
    /// endpoint order.
    sleep_endpoints: KVec<u8>,
    wake_endpoints: KVec<u8>,
    /// [`AopHwConfig::s2r_notice`]
    s2r_notice: u8,
    /// No call starts until the system has resumed.
    sleeping: Atomic<bool>,
    /// RTKit reported the firmware crashed. Nothing restarts it short of a reboot.
    crashed: Atomic<bool>,
    /// The endpoints stopped for this sleep, by index.
    sleep_stopped: Atomic<u32>,
    /// The firmware was told the AP is going to sleep.
    ap_idle: Atomic<bool>,
    #[pin]
    hid_listeners: Mutex<KVec<ListenerEntry>>,
    #[pin]
    report_listeners: Mutex<KVec<ReportListenerEntry>>,
    #[pin]
    source_ring: Mutex<Option<SourceRingBinding>>,
    /// The endpoint of the service that wakes the system, and the device
    /// whose `power/wakeup` decides whether it does ([`AOP::set_sleep_wake`]).
    #[pin]
    sleep_wake: Mutex<Option<(u8, ARef<device::Device>)>>,
    #[pin]
    subdevices: Mutex<KVec<ChildDevice>>,
}

#[pin_data]
struct AopServiceRegisterWork {
    name: &'static CStr,
    data: Arc<AopData>,
    service: EPICService,
    #[pin]
    work: Work<AopServiceRegisterWork>,
}

impl_has_work! {
    impl HasWork<Self, 0> for AopServiceRegisterWork { self.work }
}

impl AopServiceRegisterWork {
    fn new(
        name: &'static CStr,
        data: Arc<AopData>,
        service: EPICService,
    ) -> Result<Pin<KBox<Self>>> {
        KBox::pin_init(
            pin_init!(AopServiceRegisterWork {
                name, data, service,
                work <- new_work!("AopServiceRegisterWork::work"),
            }),
            GFP_KERNEL,
        )
    }
}

impl WorkItem for AopServiceRegisterWork {
    type Pointer = Pin<KBox<AopServiceRegisterWork>>;

    fn run(this: Pin<KBox<AopServiceRegisterWork>>) {
        // Held until the device has been registered: the registration takes
        // its own reference on the node only then.
        let fwnode = this
            .data
            .dev
            .fwnode()
            .and_then(|x| x.get_child_by_name(this.name));
        let info = bindings::platform_device_info {
            parent: this.data.dev.as_raw(),
            name: this.name.as_char_ptr(),
            id: bindings::PLATFORM_DEVID_AUTO,
            res: ptr::null_mut(),
            num_res: 0,
            data: ptr::from_ref(&this.service).cast(),
            size_data: mem::size_of::<EPICService>(),
            dma_mask: 0,
            fwnode: fwnode
                .as_ref()
                .map(|x| x.as_raw())
                .unwrap_or(ptr::null_mut()),
            swnode: ptr::null_mut(),
            properties: ptr::null_mut(),
            of_node_reused: false,
        };
        // The slot is reserved before the device exists, so that a device
        // that was registered is always tracked and gets unregistered. The
        // child's probe runs inside the registration and calls back into the
        // transport, but nothing on that path takes this lock.
        let mut subdevices = this.data.subdevices.lock();
        if subdevices.reserve(1, GFP_KERNEL).is_err() {
            drop(subdevices);
            dev_err!(
                this.data.dev,
                "Failed to allocate the device slot for service {:?}",
                this.name
            );
            this.data.registration_gate.lock().release(this.service);
            return;
        }
        // SAFETY: `info` is a valid, fully initialized `platform_device_info`
        // whose pointers outlive the call.
        let pdev = unsafe { from_err_ptr(bindings::platform_device_register_full(&info)) };
        drop(fwnode);
        match pdev.and_then(|pdev| NonNull::new(pdev).ok_or(EINVAL)) {
            Err(e) => {
                drop(subdevices);
                dev_err!(
                    this.data.dev,
                    "Failed to create device for service {:?}: {:?}",
                    this.name,
                    e
                );
                this.data.registration_gate.lock().release(this.service);
            }
            Ok(pdev) => {
                if let Err(child) = subdevices.push_within_capacity(ChildDevice(pdev)) {
                    // Cannot happen after the reservation above; never leave
                    // a registered device untracked.
                    child.0.unregister();
                }
            }
        }
    }
}

impl AopData {
    /// The order the device tree gives in `name` for the endpoints around a
    /// system sleep, or `default` where it gives none. A list naming anything
    /// but an AFK endpoint, or one twice, is not used.
    fn endpoint_order(dev: &device::Device, name: &CStr, default: &[u8]) -> Result<KVec<u8>> {
        let mut order = KVec::new();
        let listed = dev.fwnode().and_then(|node| {
            let len = node.property_count_elem::<u32>(name).ok()?;
            node.property_read_array_vec::<u32>(name, len)
                .ok()?
                .optional()
        });
        if let Some(listed) = listed {
            let mut seen = 0u32;
            let distinct = listed.iter().all(|&ep| {
                let index = u8::try_from(ep).ok().and_then(afk_endpoint_index);
                index.is_some_and(|index| {
                    let first = seen & (1 << index) == 0;
                    seen |= 1 << index;
                    first
                })
            });
            if distinct {
                for &ep in listed.iter() {
                    order.push(ep as u8, GFP_KERNEL)?;
                }
                return Ok(order);
            }
            dev_warn!(
                dev,
                "{}: not a list of distinct endpoints; not used\n",
                name
            );
        }
        order.extend_from_slice(default, GFP_KERNEL)?;
        Ok(order)
    }
    fn new(
        dev: &platform::Device<Core<'_>>,
        cfg: &AopHwConfig,
        setup_port: bool,
    ) -> Result<Arc<AopData>> {
        let sleep_endpoints = Self::endpoint_order(
            dev.as_ref(),
            c_str!("apple,sleep-endpoints"),
            cfg.sleep_endpoints,
        )?;
        let wake_endpoints = Self::endpoint_order(
            dev.as_ref(),
            c_str!("apple,wake-endpoints"),
            cfg.wake_endpoints,
        )?;
        let registration_queue = OwnedQueue::new_ordered(c_str!("apple-aop"))?;
        let setup_queue = if setup_port {
            Some(OwnedQueue::new_ordered(c_str!("apple-aop-setup"))?)
        } else {
            None
        };
        let claims = aop_services::Claims::new()?;
        let motion =
            MotionCalibration::for_controller(dev.resource_by_index(1).ok_or(EINVAL)?.start())?;
        Arc::pin_init(
            pin_init!(
                AopData {
                    dev: dev.as_ref().into(),
                    epic_v4: cfg.epic_v4,
                    registration_queue,
                    registration_gate <- new_mutex!(claims),
                    motion,
                    removing: Atomic::new(false),
                    transport_closing: Atomic::new(false),
                    hib_frozen: Atomic::new(false),
                    cpu_started: Atomic::new(false),
                    quiesce_on_unbind: cfg.quiesce_on_unbind,
                    required_endpoints: cfg.required_endpoints,
                    setup_queue,
                    setup_lost: Atomic::new(false),
                    setup <- new_mutex!(SetupState::new(
                        cfg.setup_epmap_endpoints,
                        cfg.setup_wait_system_endpoints
                    )),
                    setup_cv <- new_condvar!(),
                    rtkit <- new_mutex!(None),
                    endpoints <- pin_init::pin_init_array_from_fn(|i| {
                        new_mutex!(AFKEndpoint::new(AFK_ENDPOINT_START + i as u8))
                    }),
                    call_turn <- pin_init::pin_init_array_from_fn(|_| new_mutex!(())),
                    ep_shutdown <- pin_init::pin_init_array_from_fn(|_| FutureValue::pin_init()),
                    ep_sleep <- pin_init::pin_init_array_from_fn(|_| FutureValue::pin_init()),
                    sleep_endpoints,
                    s2r_notice: cfg.s2r_notice,
                    wake_endpoints,
                    sleeping: Atomic::new(false),
                    crashed: Atomic::new(false),
                    sleep_stopped: Atomic::new(0),
                    ap_idle: Atomic::new(false),
                    hid_listeners <- new_mutex!(KVec::new()),
                    report_listeners <- new_mutex!(KVec::new()),
                    source_ring <- new_mutex!(None),
                    sleep_wake <- new_mutex!(None),
                    subdevices <- new_mutex!(KVec::new()),
                }
            ),
            GFP_KERNEL,
        )
    }
    fn start(&self) -> Result<()> {
        self.wake()?;
        self.start_afk()
    }
    /// Runs the RTKit handshake up to AP power on.
    fn wake(&self) -> Result<()> {
        let mut guard = self.rtkit.lock();
        let mut rtk = guard.as_mut().as_pin_mut().ok_or(ENODEV)?;
        rtk.as_mut().wake().inspect_err(|e| {
            dev_err!(self.dev, "RTKit wake failed ({:?})", e);
        })
    }
    /// Starts the AFK handshake on every advertised endpoint. An endpoint
    /// the match data does not require may fail to start; it is skipped.
    fn start_afk(&self) -> Result<()> {
        for ep in 0..AFK_ENDPOINT_COUNT as usize {
            let rtk_ep_num = AFK_ENDPOINT_START + ep as u8;
            let mut guard = self.rtkit.lock();
            let mut rtk = guard.as_mut().as_pin_mut().ok_or(ENODEV)?;
            if !rtk.as_mut().has_endpoint(rtk_ep_num) {
                continue;
            }
            let required =
                self.required_endpoints.is_empty() || self.required_endpoints.contains(&rtk_ep_num);
            let started = rtk
                .as_mut()
                .start_endpoint(rtk_ep_num)
                .map_err(|e| (e, "RTKit endpoint start"))
                .and_then(|()| {
                    let mut ep_guard = self.endpoints[ep].lock();
                    let mut init = ep_guard.start(rtk.as_mut());
                    if init == Err(ETIMEDOUT) {
                        // The mailbox stayed full for the whole send timeout,
                        // so the request was never written and a resend is
                        // safe. The send already waits on the mailbox's
                        // send-empty interrupt, and the firmware sends no
                        // other event when it reads its inbound FIFO again.
                        // Seen on a J616s warm boot with a slow firmware
                        // start (#547); why the FIFO stays full after the
                        // power handshake is open (#2344). Resend once,
                        // logged, then fail the endpoint.
                        dev_warn!(
                            self.dev,
                            "Endpoint {:#04x}: AFK init not sent (mailbox full); retrying",
                            rtk_ep_num
                        );
                        init = ep_guard.start(rtk.as_mut());
                    }
                    init.map_err(|e| (e, "AFK init"))?;
                    ep_guard.started = true;
                    Ok(())
                });
            match started {
                Ok(()) => {}
                Err((e, step)) if !required => {
                    dev_warn!(
                        self.dev,
                        "Endpoint {:#04x} did not start ({}: {:?}); skipping it",
                        rtk_ep_num,
                        step,
                        e
                    );
                }
                Err((e, step)) => {
                    dev_err!(
                        self.dev,
                        "Endpoint {:#04x} did not start ({}: {:?})",
                        rtk_ep_num,
                        step,
                        e
                    );
                    return Err(e);
                }
            }
        }
        Ok(())
    }
    fn register_service(
        self: Arc<Self>,
        ep: &mut AFKEndpoint,
        channel: u32,
        name: &[u8],
    ) -> Result<()> {
        let svc = EPICService {
            channel,
            endpoint: ep.index,
        };
        // The child's probe calls back into the transport, so it runs from a
        // work item with the endpoint lock dropped. The gate orders queueing
        // it against removal, which drains the queue after setting the flag.
        let mut claims = self.registration_gate.lock();
        if self.removing.load(Acquire) {
            return Ok(());
        }
        let dev_name = match claims.claim(svc, name) {
            Ok(Some(dev_name)) => dev_name,
            Ok(None) => return Ok(()),
            Err(e) => {
                // Counted and logged as the endpoint's other dropped
                // messages are, with what the firmware announced.
                ep.drop_message(
                    &self.dev,
                    fmt!(
                        "service \"{}\" on channel {}: {:?} (its name or channel has a device)",
                        BStr::from_bytes(name),
                        channel,
                        e
                    ),
                );
                return Ok(());
            }
        };
        match AopServiceRegisterWork::new(dev_name, self.clone(), svc) {
            Ok(work) => {
                self.registration_queue.enqueue(work);
                Ok(())
            }
            Err(e) => {
                claims.release(svc);
                Err(e)
            }
        }
    }

    /// Hands a report to its listener; `Ok(false)` when there is none.
    fn process_report(&self, ep: &AFKEndpoint, ch: u32, subtype: u16, data: &[u8]) -> Result<bool> {
        let guard = self.report_listeners.lock();
        for entry in &*guard {
            if entry.svc.endpoint == ep.index && entry.svc.channel == ch && entry.subtype == subtype
            {
                entry.listener.process_report(subtype, data)?;
                return Ok(true);
            }
        }
        Ok(false)
    }

    fn process_fakehid_report(&self, ep: &AFKEndpoint, ch: u32, data: &[u8]) -> Result<()> {
        let guard = self.hid_listeners.lock();
        for entry in &*guard {
            if entry.svc.endpoint == ep.index && entry.svc.channel == ch {
                return entry.listener.process_fakehid_report(data);
            }
        }
        Ok(())
    }

    /// Stops the endpoints and shuts the firmware down for good (until the
    /// boot loader stages it again), without tearing the instance down: no
    /// call starts after it, and the firmware writes nothing more.
    fn quiesce_for_image(&self) {
        if !self.cpu_started.load(Acquire) || self.crashed.load(Acquire) {
            return;
        }
        self.transport_closing.store(true, Release);
        // Any call in progress finishes first; new ones see the flag.
        for turn in &self.call_turn {
            drop(turn.lock());
        }
        if let Err(e) = self.stop() {
            dev_warn!(self.dev, "endpoints not stopped before the image ({:?})\n", e);
        }
        // Out of the lock: the shutdown drains the receive worker, which takes it.
        let rtkit = self.rtkit.lock().take();
        if let Some(mut rtkit) = rtkit {
            match Pin::new(&mut rtkit).shutdown() {
                Ok(()) => dev_info!(self.dev, "firmware shut down before the image is restored\n"),
                Err(e) => dev_warn!(
                    self.dev,
                    "firmware shutdown before the image unconfirmed ({:?})\n",
                    e
                ),
            }
            self.rtkit.lock().as_mut().set(Some(rtkit));
        }
        self.crashed.store(true, Release);
    }

    fn shutdown_complete(&self, endpoint: u8) {
        if let Some(index) = afk_endpoint_index(endpoint) {
            self.ep_shutdown[index].complete(());
        }
    }

    /// Shuts down every started endpoint. All the shutdown requests go out
    /// first, then the acknowledgments are collected against one deadline:
    /// a firmware that stopped answering costs one timeout, not one per
    /// endpoint. Returns the first error but still tries the rest.
    fn stop(&self) -> Result<()> {
        let mut ret = Ok(());
        let mut sent = 0u32;
        let mut mailbox_stuck = false;
        for ep in 0..AFK_ENDPOINT_COUNT as usize {
            let mut guard = self.rtkit.lock();
            let mut rtk = guard.as_mut().as_pin_mut().ok_or(ENODEV)?;
            let mut ep_guard = self.endpoints[ep].lock();
            if !ep_guard.started {
                continue;
            }
            // Whatever happens below, the endpoint is not started again.
            ep_guard.started = false;
            self.ep_shutdown[ep].reset();
            // Once a request found the mailbox full for the whole send
            // timeout, the firmware is not reading it; do not wait again for
            // every remaining endpoint.
            if mailbox_stuck {
                ret = ret.and(Err(ETIMEDOUT));
                continue;
            }
            match ep_guard.stop(rtk.as_mut()) {
                Ok(()) => sent |= 1 << ep,
                Err(e) => {
                    dev_warn!(
                        self.dev,
                        "Endpoint {:#04x}: shutdown not sent ({:?})",
                        AFK_ENDPOINT_START + ep as u8,
                        e
                    );
                    mailbox_stuck = e == ETIMEDOUT;
                    ret = ret.and(Err(e));
                }
            }
        }
        let mut left = msecs_to_jiffies(AFK_SHUTDOWN_TIMEOUT_MS);
        let mut missing = 0u32;
        for ep in 0..AFK_ENDPOINT_COUNT as usize {
            if sent & (1 << ep) == 0 {
                continue;
            }
            let (acked, rest) = self.ep_shutdown[ep].wait_jiffies(left);
            left = rest;
            if acked.is_none() {
                missing |= 1 << ep;
            }
        }
        if missing != 0 {
            dev_warn!(
                self.dev,
                "Endpoints did not acknowledge their shutdown within {} ms (mask {:#x}, bit 0 = endpoint {:#04x})",
                AFK_SHUTDOWN_TIMEOUT_MS,
                missing,
                AFK_ENDPOINT_START
            );
            ret = ret.and(Err(ETIMEDOUT));
        }
        ret
    }

    fn sleep_answered(&self, endpoint: u8) {
        if let Some(index) = afk_endpoint_index(endpoint) {
            self.ep_sleep[index].complete(());
        }
    }

    /// Sends `msg` to one endpoint and waits for its answer.
    fn sleep_switch(&self, endpoint: u8, msg: u64) -> Result<()> {
        let index = afk_endpoint_index(endpoint).ok_or(EINVAL)?;
        self.ep_sleep[index].reset();
        {
            let mut guard = self.rtkit.lock();
            let rtk = guard.as_mut().as_pin_mut().ok_or(ENODEV)?;
            rtk.send_message(endpoint, msg)?;
        }
        self.ep_sleep[index]
            .wait_timeout(AFK_SLEEP_TIMEOUT_MS)
            .ok_or(ETIMEDOUT)
    }

    /// Tells the firmware about the AP's power state. Waits with the RTKit lock
    /// dropped, as the answer shares a worker with messages that take it.
    fn ap_power(&self, on: bool) -> Result<()> {
        let rtk = (*self.rtkit.lock())
            .as_ref()
            .map(|rtk| rtk.as_raw())
            .ok_or(ENODEV)?;
        // SAFETY: the handle lives until removal, which holds the device lock
        // that system sleep also runs under.
        to_result(unsafe { bindings::apple_rtkit_ap_power(rtk, on) })
    }

    /// A crashed firmware hears nothing more, so it's left out of every sleep from then on,
    /// rather than refusing them all.
    fn crashed_skip(&self) -> bool {
        self.crashed.load(Acquire)
    }

    /// Puts back what `sleep_enter` did, in the order the firmware expects.
    fn sleep_undo(&self) {
        if self.crashed_skip() {
            self.sleep_stopped.store(0, Relaxed);
            self.ap_idle.store(false, Relaxed);
            self.sleeping.store(false, Release);
            return;
        }
        let stopped = self.sleep_stopped.xchg(0, Relaxed);
        let was_idle = self.ap_idle.load(Relaxed);
        if self.ap_idle.xchg(false, Relaxed) {
            if let Err(e) = self.ap_power(true) {
                dev_err!(self.dev, "Wake notice not answered ({:?})", e);
            }
        }
        let order = AfkOrder::new(&self.wake_endpoints);
        for endpoint in order {
            let Some(index) = afk_endpoint_index(endpoint) else {
                continue;
            };
            if stopped & (1 << index) == 0 {
                continue;
            }
            if let Err(e) = self.sleep_switch(endpoint, AFK_MSG_START) {
                dev_err!(self.dev, "Endpoint {:#04x} did not restart ({:?})", endpoint, e);
            }
        }
        self.sleeping.store(false, Release);
        if was_idle {
            dev_dbg!(self.dev, "AP on notice sent and endpoints restarted after a sleep\n");
        }
    }

    /// The AOP keeps running through a firmware-driven suspend or suspend-to-idle.
    /// It stops its endpoints and hears the AP's power state, then the reverse after
    /// a wake, with no firmware restart. `to_idle`: the sleep is suspend-to-idle,
    /// the only one in which a wake source's endpoint keeps running.
    fn sleep_enter(&self, to_idle: bool) -> Result<()> {
        if !self.cpu_started.load(Acquire) {
            return Ok(());
        }
        if self.crashed_skip() {
            dev_warn!(self.dev, "firmware crashed: sleeping without it\n");
            self.sleeping.store(true, Release);
            return Ok(());
        }
        self.sleeping.store(true, Release);
        // Any call in progress finishes first; new ones see `sleeping`.
        for turn in &self.call_turn {
            drop(turn.lock());
        }

        let mut result = Ok(());
        let notice = self.s2r_notice;
        // In suspend-to-idle a wake source's endpoint keeps running, and the
        // firmware is not told the AP is idle: on J414s (T6020) a running
        // endpoint crashed the firmware after that notice. In a firmware-driven
        // suspend the AOP did not hear on J414s, so the endpoint stops as usual.
        let wake_endpoint = self
            .sleep_wake
            .lock()
            .as_ref()
            .filter(|_| to_idle)
            .and_then(|(endpoint, dev)| {
                // SAFETY: `dev` is a valid device, held by the reference.
                unsafe { bindings::device_may_wakeup(dev.as_raw()) }.then_some(*endpoint)
            });
        if let Some(endpoint) = wake_endpoint {
            dev_info!(
                self.dev,
                "Endpoint {:#04x} keeps running as a wake source; no AP idle notice\n",
                endpoint
            );
        }
        // An empty order is every endpoint: without the stops, the loop doesn't run.
        let stops = AfkOrder::new(&self.sleep_endpoints)
            .take_while(|_| notice & AOP_S2R_ENDPOINTS != 0);
        for endpoint in stops {
            let Some(index) = afk_endpoint_index(endpoint) else {
                continue;
            };
            if !self.endpoints[index].lock().started || wake_endpoint == Some(endpoint) {
                continue;
            }
            result = self.sleep_switch(endpoint, AFK_MSG_SLEEP).inspect_err(|e| {
                dev_err!(self.dev, "Endpoint {:#04x} did not stop ({:?})", endpoint, e);
            });
            if result.is_err() {
                break;
            }
            self.sleep_stopped
                .store(self.sleep_stopped.load(Relaxed) | (1 << index), Relaxed);
        }
        if result.is_ok() && notice & AOP_S2R_AP_IDLE != 0 && wake_endpoint.is_none() {
            // Set first: a notice without an answer may still have been taken.
            self.ap_idle.store(true, Relaxed);
            result = self.ap_power(false).inspect_err(|e| {
                dev_err!(self.dev, "Sleep notice not answered ({:?})", e);
            });
        }
        if result.is_err() {
            self.sleep_undo();
        } else {
            dev_dbg!(self.dev, "Endpoints stopped and AP idle notice answered for a sleep\n");
        }
        result
    }

    fn bootargs_has_ed0p(
        aop_mmio: &Mmio<'_, Region<AOP_MMIO_SIZE>>,
        word_access: bool,
    ) -> Result<bool> {
        let offset = aop_mmio.read32(BOOTARGS_OFFSET) as usize;
        let size = aop_mmio.read32(BOOTARGS_SIZE) as usize;
        if offset > aop_mmio.size() || size > aop_mmio.size() - offset {
            return Err(EINVAL);
        }
        let start = if word_access { offset & !3 } else { offset };
        let end = if word_access {
            (offset + size).checked_add(3).ok_or(EINVAL)? & !3
        } else {
            offset + size
        };
        if end > aop_mmio.size() || (word_access && size == 0) {
            return Err(EINVAL);
        }
        let mut bytes = KVec::<u8>::from_elem(0, end - start, GFP_KERNEL)?;
        let aop_io_array: Mmio<'_, [u8; AOP_MMIO_SIZE]> = aop_mmio.try_cast()?;
        let bootargs = io_project!(aop_io_array, [try: offset .. offset+size]);
        if word_access {
            for (i, chunk) in bytes.chunks_exact_mut(4).enumerate() {
                chunk.copy_from_slice(&aop_mmio.try_read32(start + i * 4)?.to_le_bytes());
            }
        } else {
            bootargs.copy_to_slice(&mut bytes);
        }
        let ed0p_key = from_fourcc(b"ED0p");
        let mut seen = false;
        let first = offset - start;
        let arg_bytes = &bytes[first..first + size];
        let mut idx = 0;
        while idx < size {
            if size - idx < 8 {
                return Err(EINVAL);
            }
            let key = u32::from_le_bytes(arg_bytes[idx..idx + 4].try_into().unwrap());
            let len = u32::from_le_bytes(arg_bytes[idx + 4..idx + 8].try_into().unwrap()) as usize;
            idx += 8;
            if len > size - idx {
                return Err(EINVAL);
            }
            if key == ed0p_key {
                if seen || len != mem::size_of::<u64>() {
                    return Err(EINVAL);
                }
                seen = true;
            }
            idx += len;
        }
        Ok(seen)
    }

    fn patch_bootargs(
        &self,
        aop_mmio: &Mmio<'_, Region<AOP_MMIO_SIZE>>,
        patches: &[(u32, Option<u64>)],
        word_access: bool,
    ) -> Result<()> {
        let offset = aop_mmio.read32(BOOTARGS_OFFSET) as usize;
        let size = aop_mmio.read32(BOOTARGS_SIZE) as usize;
        if offset > aop_mmio.size() || size > aop_mmio.size() - offset {
            return Err(EINVAL);
        }
        let start = if word_access { offset & !3 } else { offset };
        let end = if word_access {
            (offset + size).checked_add(3).ok_or(EINVAL)? & !3
        } else {
            offset + size
        };
        if end > aop_mmio.size() || (word_access && size == 0) {
            return Err(EINVAL);
        }
        let mut bytes = KVec::<u8>::from_elem(0, end - start, GFP_KERNEL)?;
        let aop_io_array: Mmio<'_, [u8; AOP_MMIO_SIZE]> = aop_mmio.try_cast()?;
        let bootargs = io_project!(aop_io_array, [try: offset .. offset+size]);
        if word_access {
            for (i, chunk) in bytes.chunks_exact_mut(4).enumerate() {
                chunk.copy_from_slice(&aop_mmio.try_read32(start + i * 4)?.to_le_bytes());
            }
        } else {
            bootargs.copy_to_slice(&mut bytes);
        }
        let ed0p_key = from_fourcc(b"ED0p");
        let need_ed0p = patches.iter().any(|&(k, v)| k == ed0p_key && v.is_some());
        let mut seen_ed0p = false;
        let first = offset - start;
        let arg_bytes = &mut bytes[first..first + size];
        let mut idx = 0;
        while idx < size {
            if size - idx < 8 {
                return Err(EINVAL);
            }
            let key = u32::from_le_bytes(arg_bytes[idx..idx + 4].try_into().unwrap());
            let len = u32::from_le_bytes(arg_bytes[idx + 4..idx + 8].try_into().unwrap()) as usize;
            idx += 8;
            if len > size - idx {
                return Err(EINVAL);
            }
            for (k, v) in patches.iter() {
                if *k != key {
                    continue;
                }
                // `None` keeps the value the firmware image carries (including
                // an unused `ED0p` entry on firmware without `__EDATA`).
                let Some(v) = v else {
                    break;
                };
                if key == ed0p_key {
                    if seen_ed0p || len != mem::size_of::<u64>() {
                        return Err(EINVAL);
                    }
                    seen_ed0p = true;
                }
                if len > mem::size_of::<u64>() {
                    return Err(EINVAL);
                }
                arg_bytes[idx..idx + len].copy_from_slice(&v.to_le_bytes()[..len]);
                break;
            }
            idx += len;
        }
        if need_ed0p && !seen_ed0p {
            return Err(EINVAL);
        }
        if word_access {
            for (i, chunk) in bytes.chunks_exact(4).enumerate() {
                let address = start + i * 4;
                let value = u32::from_le_bytes(chunk.try_into().unwrap());
                if aop_mmio.try_read32(address)? == value {
                    continue;
                }
                aop_mmio.try_write32(value, address)?;
                if aop_mmio.try_read32(address)? != value {
                    return Err(EIO);
                }
            }
        } else {
            bootargs.copy_from_slice(arg_bytes);
        }
        Ok(())
    }

    /// The physical address, IOVA and size of the `idx`-th `memory-region` of
    /// `np`. The IOVA comes from the region's `iommu-addresses` entry for
    /// `np`.
    fn fw_region(np: *mut bindings::device_node, idx: c_int) -> Result<(u64, u64, u64)> {
        // SAFETY: `np` is a valid node and the name is NUL-terminated.
        let region =
            unsafe { bindings::of_parse_phandle(np, c_str!("memory-region").as_char_ptr(), idx) };
        if region.is_null() {
            return Err(EINVAL);
        }
        // SAFETY: of_parse_phandle() returned a reference on `region`.
        let _put = ScopeGuard::new(|| unsafe { bindings::of_node_put(region) });
        let mut res = mem::MaybeUninit::<bindings::resource>::zeroed();
        // SAFETY: `region` is a valid node and `res` is writable storage for
        // one resource.
        if unsafe { bindings::of_address_to_resource(region, 0, res.as_mut_ptr()) } != 0 {
            return Err(EINVAL);
        }
        // SAFETY: of_address_to_resource() succeeded and filled it in.
        let res = unsafe { res.assume_init() };
        if res.end < res.start {
            return Err(EINVAL);
        }
        let phys = res.start;
        let size = res.end - res.start + 1;

        let mut len: c_int = 0;
        // SAFETY: `region` is a valid node and the name is NUL-terminated.
        let prop = unsafe {
            bindings::of_get_property(region, c_str!("iommu-addresses").as_char_ptr(), &mut len)
        }
        .cast::<u32>();
        let len = usize::try_from(len).map_err(|_| EINVAL)?;
        if prop.is_null() || len == 0 || len % mem::size_of::<u32>() != 0 {
            return Err(ENOENT);
        }
        let cells = len / mem::size_of::<u32>();
        // SAFETY: `np` is a valid node.
        let own = unsafe { (*np).phandle };
        let mut found = None;
        let mut pos = 0;
        // Each entry is an owner phandle and an address and size in the
        // owner's DMA address space.
        while pos < cells {
            // SAFETY: `pos` is below `cells`, inside the property.
            let phandle = u32::from_be(unsafe { prop.add(pos).read_unaligned() });
            pos += 1;
            if own != 0 && phandle == own {
                let mut iova: bindings::phys_addr_t = 0;
                let mut length: usize = 0;
                // SAFETY: `cells - pos` cells are left in the property, which
                // bounds the tuple.
                let next = unsafe {
                    bindings::of_translate_dma_region_checked(
                        np,
                        prop.add(pos),
                        cells - pos,
                        &mut iova,
                        &mut length,
                    )
                };
                if next.is_null() || found.is_some() {
                    return Err(EINVAL);
                }
                found = Some((iova as u64, length as u64));
                // SAFETY: `next` points into the same property, past `pos`.
                pos = usize::try_from(unsafe { next.offset_from(prop) }).map_err(|_| EINVAL)?;
            } else {
                // Another device's entry: skip it by its owner's cell count.
                // SAFETY: A lookup; the reference is dropped right below.
                let owner = unsafe { bindings::of_find_node_by_phandle(phandle) };
                if owner.is_null() {
                    return Err(EINVAL);
                }
                // SAFETY: `owner` is a valid node reference.
                let n = unsafe { bindings::of_dma_region_cells(owner) };
                // SAFETY: The reference taken by of_find_node_by_phandle().
                unsafe { bindings::of_node_put(owner) };
                let n = usize::try_from(n).map_err(|_| EINVAL)?;
                if n > cells - pos {
                    return Err(EINVAL);
                }
                pos += n;
            }
        }
        let (iova, length) = found.ok_or(ENOENT)?;
        if length != size {
            return Err(EINVAL);
        }
        Ok((phys, iova, size))
    }

    /// Whether the bootloader reserved any firmware `memory-region` for `dev`.
    fn has_fw_regions(dev: &device::Device) -> bool {
        // SAFETY: `dev` is a live device being probed.
        let np = unsafe { (*dev.as_raw()).of_node };
        // SAFETY: `np` is the device's node, valid while it is bound.
        !np.is_null() && unsafe { bindings::of_reserved_mem_region_count(np) } > 0
    }

    /// Checks the firmware segments the AOP runs from DRAM (T6040). The
    /// bootloader reserves them and lists them in `memory-region`, and each
    /// one's `iommu-addresses` gives the IOVA the firmware uses for it. The
    /// IOMMU core maps them in the default domain when the device is added
    /// (one to one when the IOVA is the physical address, translated
    /// otherwise), so they are only checked here. Every page has to be mapped
    /// where the DT says, with the external code (`__ETEXT`) at `ec0p`.
    /// When the firmware bootargs declare `ED0p` (`allow_ed0p`), macOS 27
    /// firmware may also supply one translated `__EDATA` segment after
    /// `__ETEXT`, while `__OS_LOG` remains identity-mapped.
    ///
    /// Nothing is stored: [`Self::fw_set_load`] returns the device tree's set
    /// until a resume from disk replaced it, so only
    /// [`Self::remap_fw_regions_cold`] records a set. Normal probe must
    /// remain independent of the cold-resume limit [`FW_SET_MAX`].
    fn check_fw_regions(
        dev: &device::Device,
        ec0p: u64,
        allow_ed0p: bool,
    ) -> Result<Option<(u64, u64)>> {
        let set = Self::fw_set_load(dev)?;
        let domain = Self::fw_domain(dev)?;
        Self::check_fw_set(dev, Some(domain), ec0p, allow_ed0p, &set)
    }

    /// The device's translated IOMMU domain, which the firmware segments are
    /// mapped in.
    fn fw_domain(dev: &device::Device) -> Result<*mut bindings::iommu_domain> {
        // SAFETY: `dev` is a live device being probed.
        let domain = unsafe { bindings::iommu_get_domain_for_dev(dev.as_raw()) };
        let ty = if domain.is_null() {
            bindings::IOMMU_DOMAIN_BLOCKED
        } else {
            // SAFETY: `domain` is the non-null domain returned above.
            unsafe { (*domain).type_ }
        };
        if ty == bindings::IOMMU_DOMAIN_IDENTITY || ty == bindings::IOMMU_DOMAIN_BLOCKED {
            dev_err!(dev, "No translated IOMMU domain for the firmware");
            return Err(ENODEV);
        }
        Ok(domain)
    }

    /// The device's node and its number of firmware memory-regions.
    fn fw_node(dev: &device::Device) -> Result<(*mut bindings::device_node, c_int)> {
        // SAFETY: `dev` is a live device being probed.
        let np = unsafe { (*dev.as_raw()).of_node };
        if np.is_null() {
            return Err(ENODEV);
        }
        // SAFETY: `np` is the device's node, valid while it is bound.
        let count = unsafe { bindings::of_reserved_mem_region_count(np) };
        if count <= 0 {
            dev_err!(dev, "No firmware memory-region from the bootloader");
            return Err(ENOENT);
        }
        Ok((np, count))
    }

    /// The firmware regions the default domain maps now: the device tree's,
    /// until a resume from disk replaced them with those of the boot that
    /// resumed.
    fn fw_set_load(dev: &device::Device) -> Result<KVec<(u64, u64, u64)>> {
        let mut set = KVec::new();
        let len = FW_CUR_LEN.load(CoreOrd::Acquire);
        if len >= 0 {
            for r in FW_CUR.iter().take(len as usize) {
                set.push(
                    (
                        r[0].load(CoreOrd::Relaxed),
                        r[1].load(CoreOrd::Relaxed),
                        r[2].load(CoreOrd::Relaxed),
                    ),
                    GFP_KERNEL,
                )?;
            }
            return Ok(set);
        }
        let (np, count) = Self::fw_node(dev)?;
        for idx in 0..count {
            let region = Self::fw_region(np, idx).inspect_err(|e| {
                dev_err!(dev, "Invalid firmware memory-region {} ({:?})", idx, e);
            })?;
            set.push(region, GFP_KERNEL)?;
        }
        Ok(set)
    }

    fn fw_set_store(set: &[(u64, u64, u64)]) -> Result<()> {
        if set.len() > FW_SET_MAX {
            return Err(E2BIG);
        }
        for (slot, r) in FW_CUR.iter().zip(set.iter()) {
            slot[0].store(r.0, CoreOrd::Relaxed);
            slot[1].store(r.1, CoreOrd::Relaxed);
            slot[2].store(r.2, CoreOrd::Relaxed);
        }
        FW_CUR_LEN.store(set.len() as i32, CoreOrd::Release);
        Ok(())
    }

    /// The layout rules of a set of firmware regions, and with `domain`
    /// that every page is mapped where the set says.
    fn check_fw_set(
        dev: &device::Device,
        domain: Option<*mut bindings::iommu_domain>,
        ec0p: u64,
        allow_ed0p: bool,
        set: &[(u64, u64, u64)],
    ) -> Result<Option<(u64, u64)>> {
        let mut etext = false;
        let mut etext_end = 0;
        let mut external_data = None;
        for (idx, &(phys, iova, size)) in set.iter().enumerate() {
            if phys % FW_REGION_PAGE != 0
                || size == 0
                || size % FW_REGION_PAGE != 0
                || size > FW_REGION_MAX_SIZE
                || iova % FW_REGION_PAGE != 0
                || iova.checked_add(size).is_none()
                || phys.checked_add(size).is_none()
            {
                dev_err!(dev, "Invalid firmware memory-region {}", idx);
                return Err(EINVAL);
            }
            if iova == ec0p {
                if etext {
                    dev_err!(dev, "Two firmware memory-regions at EC0p {:#x}", ec0p);
                    return Err(EINVAL);
                }
                etext = true;
                etext_end = iova + size;
            } else if iova != phys {
                if !allow_ed0p {
                    dev_err!(
                        dev,
                        "Firmware memory-region {} is translated without ED0p ({:#x} != {:#x})",
                        idx,
                        iova,
                        phys
                    );
                    return Err(EINVAL);
                }
                if external_data.replace((iova, size)).is_some() {
                    dev_err!(dev, "Multiple translated external data regions");
                    return Err(EINVAL);
                }
            }
            let Some(domain) = domain else {
                continue;
            };
            let mut off = 0;
            while off < size {
                // SAFETY: `domain` is the device's domain, live while it is
                // bound.
                let back = unsafe { bindings::iommu_iova_to_phys(domain, iova + off) };
                if back != phys + off {
                    dev_err!(
                        dev,
                        "Firmware memory-region {} is not mapped at IOVA {:#x}",
                        idx,
                        iova + off
                    );
                    return Err(EIO);
                }
                off += FW_REGION_PAGE;
            }
        }
        if !etext {
            dev_err!(dev, "No firmware memory-region at EC0p {:#x}", ec0p);
            return Err(ENOENT);
        }
        if let Some((iova, size)) = external_data {
            if iova < etext_end {
                dev_err!(
                    dev,
                    "External data region precedes or overlaps the external code"
                );
                return Err(EINVAL);
            }
            if domain.is_some() {
                dev_info!(
                    dev,
                    "Validated external data region at IOVA {:#x}, size {:#x}",
                    iova,
                    size
                );
            }
        }
        Ok(external_data)
    }

    /// The firmware segments after a resume from disk. The boot that resumed
    /// the image staged the firmware anew and placed some of its DRAM
    /// segments elsewhere than the boot this kernel was started on (the
    /// `__OS_LOG` moves on every boot). Their places come from the device tree
    /// of the running boot, which the boot loader leaves at a fixed address:
    /// the previous set's mappings this boot does not have are removed, this
    /// boot's are mapped (at the IOVA its device tree gives), checked as at
    /// boot, and become the current set. Without that device tree the current
    /// set is only checked, as before.
    fn remap_fw_regions_cold(
        dev: &device::Device,
        ec0p: u64,
        allow_ed0p: bool,
    ) -> Result<Option<(u64, u64)>> {
        let (np, _) = Self::fw_node(dev)?;
        let prev = Self::fw_set_load(dev)?;
        let domain = Self::fw_domain(dev)?;
        let mut raw = [bindings::aura_fw_region {
            phys: 0,
            iova: 0,
            size: 0,
        }; FW_SET_MAX];
        let n = if cfg!(CONFIG_APPLE_AURA_HIBERNATE) {
            // SAFETY: `np` is the device's node and `raw` has room for
            // `FW_SET_MAX` entries.
            unsafe {
                bindings::aura_hibernate_boot_fw_regions(np, raw.as_mut_ptr(), FW_SET_MAX as u32)
            }
        } else {
            -(bindings::ENODEV as c_int)
        };
        if n == -(bindings::ENODEV as c_int) {
            dev_warn!(
                dev,
                "resume from disk: no device tree of this boot; checking the current firmware regions"
            );
            return Self::check_fw_regions(dev, ec0p, allow_ed0p);
        }
        if n < 0 {
            dev_err!(
                dev,
                "This boot's firmware memory-regions are not available ({}); the firmware cannot be mapped",
                n
            );
            return Err(Error::from_errno(n));
        }
        let mut boot = KVec::new();
        for r in &raw[..n as usize] {
            boot.push((r.phys, r.iova, r.size), GFP_KERNEL)?;
        }
        // The layout first: nothing is mapped for a set that breaks it.
        Self::check_fw_set(dev, None, ec0p, allow_ed0p, &boot)?;
        // Mapped like the IOMMU core maps a direct region of this device.
        // SAFETY: `np` is a valid node.
        let coherent = unsafe { bindings::of_dma_is_coherent(np) };
        let mut prot = (bindings::IOMMU_READ | bindings::IOMMU_WRITE) as c_int;
        if coherent {
            prot |= bindings::IOMMU_CACHE as c_int;
        }
        // The previous set's regions that this boot moved: unmap only pages
        // that still map the old physical range, never anything else at that
        // IOVA. Repeating it after a partial failure is harmless.
        for &(phys, iova, size) in prev.iter() {
            if boot.iter().any(|r| *r == (phys, iova, size)) {
                continue;
            }
            let mut off = 0;
            while off < size {
                // SAFETY: `domain` is the device's domain, live while it is
                // bound.
                let back = unsafe { bindings::iommu_iova_to_phys(domain, iova + off) };
                if back == phys + off {
                    // SAFETY: As above; the page was mapped for this region.
                    let done = unsafe {
                        bindings::iommu_unmap(
                            domain,
                            (iova + off) as usize,
                            FW_REGION_PAGE as usize,
                        )
                    };
                    if done != FW_REGION_PAGE as usize {
                        dev_err!(dev, "Could not unmap IOVA {:#x} of the old boot", iova + off);
                        return Err(EIO);
                    }
                }
                off += FW_REGION_PAGE;
            }
        }
        // This boot's regions: map what is missing, refuse what is taken.
        let mut moved = 0;
        for (idx, &(phys, iova, size)) in boot.iter().enumerate() {
            let mut off = 0;
            let mut mapped = 0;
            while off < size {
                // SAFETY: `domain` is the device's domain, live while it is
                // bound.
                let back = unsafe { bindings::iommu_iova_to_phys(domain, iova + off) };
                if back != phys + off {
                    if back != 0 {
                        dev_err!(
                            dev,
                            "IOVA {:#x} for this boot's firmware region {} is in use ({:#x})",
                            iova + off,
                            idx,
                            back
                        );
                        return Err(EBUSY);
                    }
                    // SAFETY: As above; the IOVA page is free and the physical
                    // page is this boot's firmware segment, which Linux does
                    // not own (checked by the helper).
                    let err = unsafe {
                        bindings::iommu_map(
                            domain,
                            (iova + off) as usize,
                            phys + off,
                            FW_REGION_PAGE as usize,
                            prot,
                            bindings::GFP_KERNEL,
                        )
                    };
                    if err != 0 {
                        dev_err!(dev, "Could not map IOVA {:#x} ({})", iova + off, err);
                        return Err(Error::from_errno(err));
                    }
                    mapped += 1;
                }
                off += FW_REGION_PAGE;
            }
            if mapped != 0 {
                moved += 1;
            }
        }
        let external_data = Self::check_fw_set(dev, Some(domain), ec0p, allow_ed0p, &boot)?;
        Self::fw_set_store(&boot)?;
        dev_info!(
            dev,
            "resume from disk: {} firmware regions of this boot mapped, {} of them moved\n",
            boot.len(),
            moved
        );
        Ok(external_data)
    }

    /// Leaks every allocation the firmware may still access. Called when the
    /// shutdown could not be confirmed; the memory is lost until reboot.
    fn retain_dma_buffers(&self) {
        for endpoint in &self.endpoints {
            if let Some(buffer) = endpoint.lock().iomem.take() {
                mem::forget(buffer);
            }
        }
        if let Some(arena) = self.setup.lock().arena.take() {
            mem::forget(arena);
        }
        if let Some(binding) = self.source_ring.lock().take() {
            mem::forget(binding);
        }
    }
}

impl AopData {
    /// Takes the endpoint's turn: the guard is held until the reply or the
    /// timeout, serializing calls on the endpoint and letting `sleep_enter()`
    /// drain in-flight calls on all firmware versions.
    fn take_call_turn(&self, ep_idx: usize) -> MutexGuard<'_, ()> {
        self.call_turn[ep_idx].lock()
    }

    /// Waits a bounded time for the reply to `call` on endpoint `ep_idx`.
    fn wait_call(
        &self,
        ep_idx: usize,
        svc: &EPICService,
        subtype: u16,
        call: Arc<FutureValue<CallResult>>,
    ) -> Result<CallResult> {
        if let Some(res) = call.wait_timeout(EPIC_CALL_TIMEOUT_MS) {
            return Ok(res);
        }
        self.endpoints[ep_idx].lock().abandon_call(&call);
        dev_err!(
            self.dev,
            "EPIC call {:#x} on channel {} timed out after {} ms{}",
            subtype,
            svc.channel,
            EPIC_CALL_TIMEOUT_MS,
            if self.epic_v4 {
                "; the endpoint takes no call until the reply arrives"
            } else {
                ""
            }
        );
        Err(ETIMEDOUT)
    }
}

impl AOP for AopData {
    fn calibrate_motion(&self, svc: &EPICService, write: &mut dyn FnMut() -> Result) -> Result {
        if self.transport_closing.load(Acquire) {
            return Err(ENODEV);
        }
        if self.sleeping.load(Acquire) {
            return Err(EAGAIN);
        }
        self.motion.lock().calibrate(self, svc, write)
    }

    fn epic_call(&self, svc: &EPICService, subtype: u16, msg_bytes: &[u8]) -> Result<u32> {
        if self.transport_closing.load(Acquire) {
            return Err(ENODEV);
        }
        if self.sleeping.load(Acquire) {
            return Err(EAGAIN);
        }
        let ep_idx = afk_endpoint_index(svc.endpoint).ok_or(EINVAL)?;
        let _turn = self.take_call_turn(ep_idx);
        // The sleep's drain may have passed this endpoint since the check above.
        if self.sleeping.load(Acquire) {
            return Err(EAGAIN);
        }
        let call = {
            let mut rtk_guard = self.rtkit.lock();
            let mut rtk = rtk_guard.as_mut().as_pin_mut().ok_or(ENODEV)?;
            let mut ep_guard = self.endpoints[ep_idx].lock();
            ep_guard.epic_notify(self, rtk.as_mut(), svc.channel, subtype, msg_bytes, None)?
        };
        Ok(self.wait_call(ep_idx, svc, subtype, call)?.retcode)
    }
    fn epic_call_ret(
        &self,
        svc: &EPICService,
        subtype: u16,
        msg_bytes: &[u8],
        ret_len: usize,
    ) -> Result<(u32, KVec<u8>)> {
        if self.transport_closing.load(Acquire) {
            return Err(ENODEV);
        }
        if self.sleeping.load(Acquire) {
            return Err(EAGAIN);
        }
        let ep_idx = afk_endpoint_index(svc.endpoint).ok_or(EINVAL)?;
        let _turn = self.take_call_turn(ep_idx);
        // The sleep's drain may have passed this endpoint since the check above.
        if self.sleeping.load(Acquire) {
            return Err(EAGAIN);
        }
        let call = {
            let mut rtk_guard = self.rtkit.lock();
            let mut rtk = rtk_guard.as_mut().as_pin_mut().ok_or(ENODEV)?;
            let mut ep_guard = self.endpoints[ep_idx].lock();
            let mut ret_buf = KVec::new();
            ret_buf.resize(ret_len, 0, GFP_KERNEL)?;
            ep_guard.epic_notify(
                self,
                rtk.as_mut(),
                svc.channel,
                subtype,
                msg_bytes,
                Some(ret_buf),
            )?
        };
        let res = self.wait_call(ep_idx, svc, subtype, call)?;
        Ok((res.retcode, res.extra_data.ok_or(EIO)?))
    }
    fn add_fakehid_listener(
        &self,
        svc: EPICService,
        listener: Arc<dyn FakehidListener>,
    ) -> Result<()> {
        let mut guard = self.hid_listeners.lock();
        if self.removing.load(Acquire) {
            return Err(ENODEV);
        }
        if guard.iter().any(|entry| entry.svc == svc) {
            return Err(EBUSY);
        }
        Ok(guard.push(ListenerEntry { svc, listener }, GFP_KERNEL)?)
    }
    fn remove_fakehid_listener(&self, svc: &EPICService) -> bool {
        let mut guard = self.hid_listeners.lock();
        for i in 0..guard.len() {
            if guard[i].svc == *svc {
                guard.swap_remove(i);
                return true;
            }
        }
        false
    }
    fn add_report_listener(
        &self,
        svc: EPICService,
        subtype: u16,
        listener: Arc<dyn ReportListener>,
    ) -> Result<()> {
        let mut guard = self.report_listeners.lock();
        if self.removing.load(Acquire) {
            return Err(ENODEV);
        }
        if guard
            .iter()
            .any(|entry| entry.svc == svc && entry.subtype == subtype)
        {
            return Err(EBUSY);
        }
        Ok(guard.push(
            ReportListenerEntry {
                svc,
                subtype,
                listener,
            },
            GFP_KERNEL,
        )?)
    }
    fn remove_report_listener(&self, svc: &EPICService, subtype: u16) -> bool {
        let mut guard = self.report_listeners.lock();
        for i in 0..guard.len() {
            if guard[i].svc == *svc && guard[i].subtype == subtype {
                guard.swap_remove(i);
                return true;
            }
        }
        false
    }
    fn source_ring(&self, dev: &device::Device<Bound>, size: usize) -> Result<Arc<SourceRing>> {
        if self.setup_queue.is_none() {
            return Err(ENODEV);
        }
        self.bound_ring(dev, size, &mut |iova, size| self.setup_bind_source(iova, size))
    }
    fn bound_ring(
        &self,
        dev: &device::Device<Bound>,
        size: usize,
        bind: &mut dyn FnMut(u64, u64) -> Result<()>,
    ) -> Result<Arc<SourceRing>> {
        if self.transport_closing.load(Acquire) {
            return Err(ENODEV);
        }
        let mut guard = self.source_ring.lock();
        if let Some(binding) = guard.as_ref() {
            if !binding.confirmed {
                return Err(EIO);
            }
            if binding.ring.size() < size {
                return Err(EBUSY);
            }
            return Ok(binding.ring.clone());
        }
        let buf = Coherent::<u8>::zeroed_slice(dev, size, GFP_KERNEL)?;
        let ring = Arc::new(SourceRing::new(buf), GFP_KERNEL)?;
        let iova = ring.iova;
        // The binding is recorded before the firmware learns the address:
        // whatever the request's outcome, the ring is kept and not bound
        // again, since even a timeout may mean the firmware took it.
        *guard = Some(SourceRingBinding {
            ring: ring.clone(),
            confirmed: false,
        });
        bind(iova, size as u64)?;
        if let Some(binding) = &mut *guard {
            binding.confirmed = true;
        }
        Ok(ring)
    }
    fn epic_command(
        &self,
        svc: &EPICService,
        subtype: u16,
        msg_bytes: &[u8],
        inline_len: u32,
        ret_len: usize,
    ) -> Result<(u32, KVec<u8>)> {
        if self.transport_closing.load(Acquire) {
            return Err(ENODEV);
        }
        if self.sleeping.load(Acquire) {
            return Err(EAGAIN);
        }
        let ep_idx = afk_endpoint_index(svc.endpoint).ok_or(EINVAL)?;
        let _turn = self.take_call_turn(ep_idx);
        // The sleep's drain may have passed this endpoint since the check above.
        if self.sleeping.load(Acquire) {
            return Err(EAGAIN);
        }
        let call = {
            let mut rtk_guard = self.rtkit.lock();
            let mut rtk = rtk_guard.as_mut().as_pin_mut().ok_or(ENODEV)?;
            let mut ep_guard = self.endpoints[ep_idx].lock();
            let mut ret_buf = KVec::new();
            ret_buf.resize(ret_len, 0, GFP_KERNEL)?;
            ep_guard.epic_command(
                self,
                rtk.as_mut(),
                svc.channel,
                subtype,
                inline_len,
                msg_bytes,
                ret_buf,
            )?
        };
        let res = self.wait_call(ep_idx, svc, subtype, call)?;
        Ok((res.retcode, res.extra_data.ok_or(EIO)?))
    }
    fn shared_buffer(&self, contents: &[u8]) -> Result<Coherent<[u8]>> {
        if self.transport_closing.load(Acquire) {
            return Err(ENODEV);
        }
        // SAFETY: The callers are the drivers of this device's service
        // children, while they are bound. `remove()` unregisters the children
        // before this device unbinds, so it is bound during the call.
        let bound = unsafe { self.dev.as_bound() };
        Coherent::<u8>::from_slice(bound, contents, GFP_KERNEL)
    }
    fn has_epic_commands(&self) -> bool {
        !self.epic_v4
    }
    fn service(&self, name: &[u8]) -> Option<EPICService> {
        self.registration_gate.lock().service(name)
    }
    fn set_sleep_wake(&self, svc: &EPICService, dev: Option<ARef<device::Device>>) -> Result {
        let mut guard = self.sleep_wake.lock();
        let other = guard
            .as_ref()
            .is_some_and(|(endpoint, _)| *endpoint != svc.endpoint);
        match dev {
            Some(_) if other => Err(EBUSY),
            Some(dev) => {
                *guard = Some((svc.endpoint, dev));
                Ok(())
            }
            None if other => Ok(()),
            None => {
                *guard = None;
                Ok(())
            }
        }
    }
    /// Takes the AOP down: from unbind, from a failed probe, or as a fallback
    /// from Drop. Only the first call does anything.
    fn remove(&self) {
        {
            let _gate = self.registration_gate.lock();
            if self.removing.xchg(true, Acquire) {
                return;
            }
        }
        // No registration is queued after this point, so once the queue is
        // empty the list of children is complete.
        self.registration_queue.drain();
        let halted = HALTED_AT_UNBIND.xchg(false, Acquire) && self.cpu_started.load(Acquire);
        if halted {
            // Nobody answers: the children's unbind calls fail at once
            // instead of each waiting for a reply.
            self.transport_closing.store(true, Release);
            dev_info!(
                self.dev,
                "co-processor halted underneath (resume from disk): releasing the old session without a shutdown\n"
            );
        }
        // Unbind the children while the transport still works, so that their
        // unbind can talk to their services. Then drop any listener a child
        // left behind: no report may reach a driver that is going away.
        let children = mem::take(&mut *self.subdevices.lock());
        for child in &children {
            child.release_driver();
        }
        self.hid_listeners.lock().clear();
        self.report_listeners.lock().clear();
        self.sleep_wake.lock().take();
        self.transport_closing.store(true, Release);
        if !halted {
            if let Err(e) = self.stop() {
                dev_err!(self.dev, "Failed to stop AOP {:?}", e);
            }
        }
        // Take the handle out of the shared state before dropping it: the
        // drop waits for the RTKit receive worker, which takes the same lock.
        // After it, no callback runs and the device may be unbound.
        let rtkit = self.rtkit.lock().take();
        let mut quiesced = true;
        if let Some(mut rtkit) = rtkit {
            if self.quiesce_on_unbind && self.cpu_started.load(Acquire) && !halted {
                // The co-processor DMAs into the shared buffers until it has
                // acknowledged the shutdown. If it does not, nothing it may
                // still write to can be freed.
                if let Err(e) = Pin::new(&mut rtkit).shutdown() {
                    dev_err!(
                        self.dev,
                        "AOP shutdown unconfirmed ({:?}); retaining its buffers until reboot",
                        e
                    );
                    rtkit.retain_shared_buffers_on_drop();
                    quiesced = false;
                }
            }
            drop(rtkit);
        }
        // Close the setup port: dropping the mailbox stops its interrupt, and
        // draining the queue finishes the messages that were already taken.
        // Neither may happen under the setup lock, which the queue's work
        // takes. The arena is freed while the device is still bound.
        let setup_mbox = self.setup.lock().mbox.take();
        drop(setup_mbox);
        if let Some(queue) = self.setup_queue.as_ref() {
            queue.drain();
        }
        if !quiesced {
            // The children stay registered: their IOMMU domains hold the
            // mappings the firmware may still use. Keep them from binding
            // again, and this device from probing again, until a reboot.
            self.retain_dma_buffers();
            for child in &children {
                child.retire();
            }
            RETIRED.store(true, Release);
            dev_err!(
                self.dev,
                "keeping {} unbound service devices and their DMA mappings",
                children.len()
            );
            return;
        }
        let arena = self.setup.lock().arena.take();
        drop(arena);
        // The ring is DMA of the audio child; free it while the child is
        // still registered and keeps its IOMMU domain.
        let source = self.source_ring.lock().take();
        drop(source);
        for child in children {
            child.unregister();
        }
    }
}

impl AopData {
    /// Opens the setup port: the mailbox and the arena its endpoints get
    /// their buffers from. Done before the co-processor runs, since its
    /// first message has to be answered.
    fn setup_open(this: &Arc<AopData>, dev: &device::Device) -> Result<()> {
        let mbox =
            mailbox::Mailbox::<SetupPortCallback>::new_byname(dev, c_str!("setup"), this.clone())?;
        // The arena is DMA of the mailbox provider's device: its node carries
        // the DART stream the firmware reaches the setup buffers through.
        let mbox_dev = mbox.device();
        // SAFETY: `mbox_dev` is a valid device and nothing of ours has DMA in
        // flight on it yet.
        unsafe {
            to_result(bindings::dma_set_mask_and_coherent(
                mbox_dev.as_raw(),
                DmaMask::new::<42>().value(),
            ))?;
        }
        // SAFETY: Getting the mailbox added a device link from this device to
        // the provider, so the provider stays bound for as long as this device
        // is, and the arena is freed by `remove()` while this device is bound.
        let bound = unsafe { mbox_dev.as_bound() };
        let arena =
            Coherent::<u8>::zeroed_slice(bound, SETUP_ARENA_PAGES * SETUP_PAGE, GFP_KERNEL)?;
        let mut st = this.setup.lock();
        st.arena = Some(arena);
        st.mbox = Some(mbox);
        Ok(())
    }

    /// Handles one received setup-port message, in order, on the setup queue.
    fn setup_receive(&self, msg: mailbox::Message) {
        let mut st = self.setup.lock();
        if st.mbox.is_none() {
            return;
        }
        if self.setup_lost.load(Acquire) {
            st.failed = true;
        } else {
            let ep = (msg.msg1 & 0xff) as u8;
            if let Err(e) = self.setup_handle(&mut st, ep, msg.msg0) {
                dev_err!(
                    self.dev,
                    "setup port: protocol error on endpoint {:#x}, message {:#x}: {:?}",
                    ep,
                    msg.msg0,
                    e
                );
                st.failed = true;
            }
        }
        drop(st);
        self.setup_cv.notify_all();
    }

    fn setup_handle(&self, st: &mut SetupState, ep: u8, word: u64) -> Result<()> {
        if ep == SETUP_MGMT_EP {
            return match (word >> 52) & 0xff {
                SETUP_TYPE_HELLO => {
                    if word & 0xffff_ffff != SETUP_HELLO_VERSION {
                        dev_warn!(
                            self.dev,
                            "setup port: HELLO version {:#x}",
                            word & 0xffff_ffff
                        );
                    }
                    st.send(
                        SETUP_MGMT_EP,
                        (SETUP_TYPE_HELLO_REPLY << 52) | SETUP_HELLO_VERSION,
                    )
                }
                SETUP_TYPE_EPMAP => {
                    // Each fragment of the endpoint map is acknowledged by
                    // echoing it.
                    st.send(SETUP_MGMT_EP, word)?;
                    if st.epmap_endpoints {
                        // RTKit layout: a 32-endpoint bitmap, its base in
                        // bits 32..34. Endpoint 0 is this management one.
                        let base = ((word >> 32) & 7) as u8 * 32;
                        dev_dbg!(self.dev, "setup port: EPMAP {:#x}\n", word);
                        for bit in 0..32u8 {
                            let ep = base + bit;
                            if word & (1 << bit) != 0 && ep != SETUP_MGMT_EP
                                && !st.expected[..st.expected_count].contains(&ep)
                            {
                                if st.expected_count == SETUP_MAX_ENDPOINTS {
                                    return Err(ENOSPC);
                                }
                                st.expected[st.expected_count] = ep;
                                st.expected_count += 1;
                            }
                        }
                    }
                    if word & SETUP_EPMAP_LAST != 0 {
                        st.map_done = true;
                    }
                    Ok(())
                }
                SETUP_TYPE_AP_PWR => {
                    st.ap_ready = (word & 0xffff) == SETUP_AP_PWR_ON;
                    Ok(())
                }
                SETUP_TYPE_UNK3 => st.send(SETUP_MGMT_EP, SETUP_TYPE_UNK3_REPLY << 52),
                SETUP_TYPE_PWR_ACK => Ok(()),
                ty => {
                    dev_warn!(
                        self.dev,
                        "setup port: ignoring management message type {:#x} ({:#x})",
                        ty,
                        word
                    );
                    Ok(())
                }
            };
        }
        if word >> 56 == SETUP_BUFFER_REQUEST {
            return self.setup_endpoint_request(st, ep, word);
        }
        if let Some(endpoint) = st.endpoint_mut(ep) {
            if endpoint.abandoned {
                // The late reply to a request that timed out; the endpoint
                // takes requests again.
                dev_warn!(
                    self.dev,
                    "setup port: late reply {:#x} on endpoint {:#x}",
                    word,
                    ep
                );
                endpoint.abandoned = false;
                endpoint.busy = false;
                return Ok(());
            }
            endpoint.reply = Some(word);
            return Ok(());
        }
        dev_warn!(
            self.dev,
            "setup port: ignoring message {:#x} on endpoint {:#x}",
            word,
            ep
        );
        Ok(())
    }

    /// Answers a service endpoint's buffer request with one message page
    /// and a reply window of the requested number of entries, both taken
    /// from the arena.
    fn setup_endpoint_request(&self, st: &mut SetupState, ep: u8, word: u64) -> Result<()> {
        let requested = (word & 0xffff_ffff) as usize;
        let slot = st.expected[..st.expected_count]
            .iter()
            .position(|e| *e == ep)
            .ok_or(EINVAL)?;
        if st.endpoints[slot].is_some() || (requested != 0x400 && requested != 0x1000) {
            return Err(EINVAL);
        }
        let rx_pages = (requested * SETUP_BUFFER_ENTRY_SIZE).div_ceil(SETUP_PAGE);
        if st.next_page + 1 + rx_pages > SETUP_ARENA_PAGES {
            return Err(ENOMEM);
        }
        let base = st.arena_iova()?;
        let tx_iova = base + (st.next_page * SETUP_PAGE) as u64;
        let rx_iova = tx_iova + SETUP_PAGE as u64;
        st.next_page += 1 + rx_pages;
        st.send(ep, SETUP_BUFFER_REQUEST_ACK)?;
        st.send(ep, SetupState::shared_descriptor(tx_iova, 1, true))?;
        st.send(ep, SetupState::shared_descriptor(rx_iova, rx_pages, false))?;
        st.endpoints[slot] = Some(SetupEndpoint {
            ep,
            tx_iova,
            rx_iova,
            busy: false,
            abandoned: false,
            reply: None,
        });
        dev_dbg!(
            self.dev,
            "setup port: endpoint {:#x} tx {:#x} rx {:#x} ({} pages)",
            ep,
            tx_iova,
            rx_iova,
            rx_pages
        );
        Ok(())
    }

    /// Waits, in TASK_UNINTERRUPTIBLE and for at most `timeout_ms`, until
    /// `done` holds for the setup state. Fails at once when the setup port
    /// has failed. Spurious wakeups continue the wait with the time left.
    fn setup_wait(
        &self,
        st: &mut MutexGuard<'_, SetupState>,
        timeout_ms: u32,
        done: impl Fn(&SetupState) -> bool,
    ) -> Result<()> {
        let mut left = msecs_to_jiffies(timeout_ms);
        loop {
            if done(st) {
                return Ok(());
            }
            if st.failed || self.setup_lost.load(Acquire) {
                return Err(EIO);
            }
            match self.setup_cv.wait_timeout(st, left) {
                CondVarTimeoutResult::Timeout => {
                    return if done(st) { Ok(()) } else { Err(ETIMEDOUT) };
                }
                CondVarTimeoutResult::Woken { jiffies }
                | CondVarTimeoutResult::Signal { jiffies } => left = jiffies,
            }
        }
    }

    /// Sends `payload` as a request on setup-port endpoint `ep`, waits for
    /// the firmware's result word, and returns the status byte the firmware
    /// wrote to the reply window if the result is one of `accepted`. An
    /// endpoint takes one request at a time (EBUSY otherwise). After a
    /// timeout the endpoint stays busy until the late reply arrives.
    fn setup_request(&self, ep: u8, payload: &[u8], accepted: &[u64]) -> Result<u8> {
        if payload.len() > SETUP_PAGE {
            return Err(EMSGSIZE);
        }
        let mut st = self.setup.lock();
        let endpoint = st.endpoint_mut(ep).ok_or(ENXIO)?;
        if endpoint.busy {
            return Err(EBUSY);
        }
        endpoint.busy = true;
        endpoint.reply = None;
        let (tx_iova, rx_iova) = (endpoint.tx_iova, endpoint.rx_iova);
        let ret = self.setup_request_locked(&mut st, ep, tx_iova, rx_iova, payload, accepted);
        if let Some(endpoint) = st.endpoint_mut(ep) {
            if ret == Err(ETIMEDOUT) {
                endpoint.abandoned = true;
            } else {
                endpoint.busy = false;
            }
        }
        ret
    }

    fn setup_request_locked(
        &self,
        st: &mut MutexGuard<'_, SetupState>,
        ep: u8,
        tx_iova: u64,
        rx_iova: u64,
        payload: &[u8],
        accepted: &[u64],
    ) -> Result<u8> {
        let tx_off = st.arena_offset(tx_iova)?;
        let rx_off = st.arena_offset(rx_iova)?;
        let tx = st.arena_ptr(tx_off, payload.len())?;
        // SAFETY: `tx` is valid for `payload.len()` bytes of the arena, and
        // the message page is the host's until the request word below is
        // sent; the endpoint is busy, so nothing else writes it.
        unsafe { ptr::copy_nonoverlapping(payload.as_ptr(), tx, payload.len()) };
        mem_sync();
        st.send(ep, SETUP_REQUEST_TYPE | payload.len() as u64)?;
        let replied = |st: &SetupState| {
            st.endpoints
                .iter()
                .flatten()
                .any(|e| e.ep == ep && e.reply.is_some())
        };
        if let Err(e) = self.setup_wait(st, SETUP_REPLY_TIMEOUT_MS, replied) {
            dev_err!(
                self.dev,
                "setup port: no reply to the request on endpoint {:#x}: {:?}",
                ep,
                e
            );
            return Err(e);
        }
        let reply = st
            .endpoint_mut(ep)
            .and_then(|e| e.reply.take())
            .ok_or(EIO)?;
        if !accepted.contains(&reply) {
            dev_err!(
                self.dev,
                "setup port: request on endpoint {:#x} answered with {:#x}",
                ep,
                reply
            );
            return Err(EIO);
        }
        mem_sync();
        let rx = st.arena_ptr(rx_off, 1)?;
        // SAFETY: `rx` is valid for one byte of the arena. The firmware wrote
        // the status before it sent the reply and does not touch the window
        // again until the next request.
        let status = unsafe { rx.read_volatile() };
        st.send(ep, SETUP_REQUEST_DONE)?;
        Ok(status)
    }

    /// Binds the source ring to the firmware: one bind per boot.
    fn setup_bind_source(&self, iova: u64, size: u64) -> Result<()> {
        let mut req = [0u8; 24];
        req[..8].copy_from_slice(&SETUP_SET_SOURCE_BUFFER.to_le_bytes());
        req[8..16].copy_from_slice(&iova.to_le_bytes());
        req[16..].copy_from_slice(&size.to_le_bytes());
        let status = self.setup_request(SETUP_SOURCE_EP, &req, &[SETUP_REPLY_READY])?;
        if status != 0 {
            dev_err!(self.dev, "source ring bind rejected (status {:#x})", status);
            return Err(EIO);
        }
        Ok(())
    }

    /// Sends the ambient light sensor its calibration, named by the ALS
    /// node's firmware-name, before the AFK endpoints start. Without it the
    /// sensor answers property reads and accepts its reporting interval but
    /// never reports; the trusted side does not start it. A missing file is
    /// not an error: the AOP's other services work without it.
    ///
    /// Only firmware that asks for the ALS endpoint's setup buffer takes its
    /// calibration this way: T8140's fixed endpoint set includes it, and where
    /// the EPMAP is read it has to be among the endpoints announced. Elsewhere
    /// the ALS driver sends the sensor its calibration as a property.
    fn setup_als_calibration(&self) -> Result<()> {
        {
            let st = self.setup.lock();
            if !st.expected[..st.expected_count].contains(&SETUP_ALS_EP) {
                return Ok(());
            }
        }
        let Some(name) = self
            .dev
            .fwnode()
            .and_then(|node| node.get_child_by_name(c_str!("als")))
            .and_then(|als| {
                als.property_read::<CString>(c_str!("firmware-name"))
                    .optional()
            })
        else {
            dev_info!(
                self.dev,
                "no ALS calibration named in the device tree; the sensor stays off"
            );
            return Ok(());
        };
        let calibration = match Firmware::request_nowarn(&name, &self.dev) {
            Ok(calibration) => calibration,
            Err(e) => {
                dev_warn!(
                    self.dev,
                    "ALS calibration {:?} not available ({:?}); the sensor stays off",
                    &*name,
                    e
                );
                return Ok(());
            }
        };
        let Some((message, message_len)) = als_calibration_message(calibration.data()) else {
            dev_err!(
                self.dev,
                "ALS calibration {:?} is neither an {}-byte calibration message nor a {}-byte sensor blob",
                &*name,
                ALS_CALIBRATION_LEN,
                ALS_SENSOR_BLOB_LEN
            );
            return Err(EINVAL);
        };
        let status = self.setup_request(
            SETUP_ALS_EP,
            &message[..message_len],
            &[SETUP_REPLY_READY, SETUP_REPLY_READY_ALT],
        )?;
        if status != 0 {
            dev_err!(self.dev, "ALS calibration rejected (status {:#x})", status);
            return Err(EIO);
        }
        Ok(())
    }

    /// After the RTKit side has reached AP power on: requests the setup
    /// port's AP power state and waits for it and for the five endpoint
    /// buffers.
    fn setup_finish_boot(&self) -> Result<()> {
        let mut st = self.setup.lock();
        // The firmware sends the endpoint map right after HELLO, normally
        // before RTKit reaches AP power on, but on some boots its last
        // fragment arrives a few milliseconds later. Request AP power only
        // once the map is complete, and warn only if it never completes.
        if !st.map_done
            && self
                .setup_wait(&mut st, SETUP_MAP_TIMEOUT_MS, |s| s.map_done)
                .is_err()
        {
            dev_warn!(
                self.dev,
                "setup port: endpoint map incomplete before the AP power request"
            );
        }
        if !st.power_sent {
            st.send(SETUP_MGMT_EP, (SETUP_TYPE_AP_PWR << 52) | SETUP_AP_PWR_INIT)?;
            st.power_sent = true;
        }
        if let Err(e) = self.setup_wait(&mut st, SETUP_BOOT_TIMEOUT_MS, SetupState::ready) {
            dev_err!(
                self.dev,
                "setup port: boot incomplete (AP power on: {}, endpoints: {}/{}): {:?}",
                st.ap_ready,
                st.endpoint_count(),
                st.expected_count,
                e
            );
            return Err(e);
        }
        Ok(())
    }
}

struct NoBuffer;
impl rtkit::Buffer for NoBuffer {
    fn iova(&self) -> Result<usize> {
        unreachable!()
    }
    fn buf(&mut self) -> Result<IoSysMap<'_, Region>> {
        unreachable!()
    }
}

#[vtable]
impl rtkit::Operations for AopData {
    type Data = Arc<AopData>;
    type Buffer = NoBuffer;

    fn recv_message(data: <Self::Data as ForeignOwnable>::Borrowed<'_>, ep: u8, msg: u64) {
        let Some(index) = afk_endpoint_index(ep) else {
            dev_warn!(
                data.dev,
                "Message {:#x} on unexpected endpoint {:#04x}",
                msg,
                ep
            );
            return;
        };
        let mut guard = data.rtkit.lock();
        let Some(mut rtk) = guard.as_mut().as_pin_mut() else {
            return;
        };
        let mut ep_guard = data.endpoints[index].lock();
        let ret = ep_guard.recv_message(data, rtk.as_mut(), msg);
        if let Err(e) = ret {
            dev_err!(data.dev, "Failed to handle rtkit message, error: {:?}", e);
        }
    }

    fn crashed(data: <Self::Data as ForeignOwnable>::Borrowed<'_>, _crashlog: Option<&[u8]>) {
        data.crashed.store(true, Release);
        dev_err!(data.dev, "AOP firmware crashed");
    }
}

/// The driver data of the AOP. Children reach the `Arc` through
/// `AOP::from_child()`, which relies on this being `repr(transparent)` over
/// it.
#[repr(transparent)]
struct AopDriver(Arc<dyn AOP>);

struct AopHwConfig {
    ec0p: u64,
    /// The `nCal` boot argument, or `None` to keep the firmware's own value.
    ncal: Option<u64>,
    alig: u64,
    aopt: u64,
    /// Complete the firmware's boot arguments before starting it.
    patch_bootargs: bool,
    /// The firmware speaks EPIC with version 4 sub-headers.
    epic_v4: bool,
    /// The firmware boots through a second, "setup", mailbox as well.
    setup_port: bool,
    /// The order endpoints stop for a system sleep where the device tree
    /// gives none (`apple,sleep-endpoints`); empty means endpoint order.
    sleep_endpoints: &'static [u8],
    /// The order they start after one (`apple,wake-endpoints`).
    wake_endpoints: &'static [u8],
    /// Its service endpoints are the ones its EPMAP announces, not T8140's.
    setup_epmap_endpoints: bool,
    /// Its boot waits for the system endpoints the EPMAP names as well.
    setup_wait_system_endpoints: bool,
    /// Shut the co-processor down on unbind and retain its buffers if the
    /// shutdown cannot be confirmed.
    quiesce_on_unbind: bool,
    /// The endpoints that have to start; empty means all advertised ones.
    required_endpoints: &'static [u8],
    /// The firmware runs segments from DRAM, which the bootloader reserves
    /// and lists in `memory-region`; check their IOMMU mappings before
    /// starting it (T6040). Other SoCs check them when the bootloader lists
    /// them (`AopData::has_fw_regions`), as it does for the macOS 27.2
    /// firmware on T8112.
    fw_regions: bool,
    bootargs_word_access: bool,
    /// Halt the co-processor again when its start fails (T6040).
    halt_on_failed_start: bool,
    /// The configuration to start with when the bootloader reserved no
    /// firmware `memory-region` for a `fw_regions` block: the segments iBoot
    /// left in DRAM are then neither reserved nor mapped, so it runs as its
    /// fallback compatible's block did (T8122: `apple,t6020-aop`).
    without_fw_regions: Option<&'static AopHwConfig>,
    /// What it hears for a firmware-driven sleep: bit 0 its endpoints stop
    /// ([`AOP_S2R_ENDPOINTS`]), bit 1 the AP's idle notice
    /// ([`AOP_S2R_AP_IDLE`]).
    s2r_notice: u8,
}

/// [`AopHwConfig::s2r_notice`]: the endpoints stop and start around a sleep.
const AOP_S2R_ENDPOINTS: u8 = 1 << 0;
/// [`AopHwConfig::s2r_notice`]: the AP's idle and on notices around a sleep.
const AOP_S2R_AP_IDLE: u8 = 1 << 1;

impl AopHwConfig {
    /// The configuration to start the block with, given whether the
    /// bootloader reserved its firmware regions.
    fn for_regions(&'static self, has_fw_regions: bool) -> &'static AopHwConfig {
        match self.without_fw_regions {
            Some(alt) if self.fw_regions && !has_fw_regions => alt,
            _ => self,
        }
    }
}

/// T8103 (M1) with the 13.5 firmware: no firmware regions in DRAM.
const HW_CFG_T8103_DIRECT: AopHwConfig = AopHwConfig {
    ec0p: 0x020000,
    ncal: Some(0),
    aopt: 1,
    alig: 128,
    patch_bootargs: true,
    epic_v4: false,
    setup_port: false,
    sleep_endpoints: &[],
    wake_endpoints: &[],
    setup_epmap_endpoints: false,
    setup_wait_system_endpoints: true,
    quiesce_on_unbind: false,
    required_endpoints: &[],
    fw_regions: false,
    bootargs_word_access: false,
    halt_on_failed_start: false,
    without_fw_regions: None,
    s2r_notice: AOP_S2R_ENDPOINTS | AOP_S2R_AP_IDLE,
};
/// T8103 (M1): from firmware 27 on, the AOP runs its external code and data
/// from DRAM, which the bootloader reserves in `memory-region`, and stops
/// before its RTKit HELLO unless they are mapped and ED0p is written. A boot
/// with no regions reserved (firmware 13.5) starts it as before.
const HW_CFG_T8103: AopHwConfig = AopHwConfig {
    fw_regions: true,
    without_fw_regions: Some(&HW_CFG_T8103_DIRECT),
    ..HW_CFG_T8103_DIRECT
};
/// `nCal` keeps the firmware's own value, as on T6040: the J413 image carries 1,
/// and with 0 the firmware never announces its accelerometer and gyroscope.
const HW_CFG_T8112: AopHwConfig = AopHwConfig {
    ec0p: 0x020000,
    ncal: None,
    aopt: 0,
    alig: 128,
    patch_bootargs: true,
    epic_v4: false,
    setup_port: false,
    sleep_endpoints: &[],
    wake_endpoints: &[],
    setup_epmap_endpoints: false,
    setup_wait_system_endpoints: true,
    quiesce_on_unbind: false,
    required_endpoints: &[],
    fw_regions: false,
    bootargs_word_access: false,
    halt_on_failed_start: false,
    without_fw_regions: None,
    s2r_notice: AOP_S2R_ENDPOINTS | AOP_S2R_AP_IDLE,
};
/// `nCal` keeps the firmware's own value, as on T8112.
///
/// The sleep and wake lists are the twelve AFK endpoints the traced profiles name; the order
/// is untraced on this SoC.
const HW_CFG_T6000: AopHwConfig = AopHwConfig {
    ec0p: 0x020000,
    ncal: None,
    aopt: 0,
    alig: 64,
    patch_bootargs: true,
    epic_v4: false,
    setup_port: false,
    sleep_endpoints: &[0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x2b],
    wake_endpoints: &[0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x2b],
    setup_epmap_endpoints: false,
    setup_wait_system_endpoints: true,
    quiesce_on_unbind: false,
    required_endpoints: &[],
    fw_regions: false,
    bootargs_word_access: false,
    halt_on_failed_start: false,
    without_fw_regions: None,
    s2r_notice: AOP_S2R_ENDPOINTS | AOP_S2R_AP_IDLE,
};
const HW_CFG_T6020: AopHwConfig = AopHwConfig {
    ec0p: 0x0100_00000000,
    ncal: Some(0),
    aopt: 0,
    alig: 64,
    patch_bootargs: true,
    epic_v4: false,
    setup_port: false,
    sleep_endpoints: &[],
    wake_endpoints: &[],
    setup_epmap_endpoints: false,
    setup_wait_system_endpoints: true,
    quiesce_on_unbind: false,
    required_endpoints: &[],
    fw_regions: false,
    bootargs_word_access: false,
    halt_on_failed_start: false,
    without_fw_regions: None,
    s2r_notice: AOP_S2R_ENDPOINTS | AOP_S2R_AP_IDLE,
};
/// T6040 (J616s): the firmware's external code and log live in DRAM, mapped
/// through the reserved regions the bootloader describes; the RTKit firmware
/// is shut down on unbind. `nCal` keeps the firmware's own default of 1:
/// with 0 the accelerometer and gyroscope services accept their calibration
/// and report interval but never send a report.
const HW_CFG_T6040: AopHwConfig = AopHwConfig {
    ec0p: 0x0100_00000000,
    ncal: Some(1),
    aopt: 0,
    alig: 64,
    patch_bootargs: true,
    epic_v4: false,
    setup_port: false,
    sleep_endpoints: &[],
    wake_endpoints: &[],
    setup_epmap_endpoints: false,
    setup_wait_system_endpoints: true,
    quiesce_on_unbind: true,
    required_endpoints: &[],
    fw_regions: true,
    bootargs_word_access: true,
    halt_on_failed_start: true,
    without_fw_regions: None,
    s2r_notice: AOP_S2R_ENDPOINTS | AOP_S2R_AP_IDLE,
};
/// T6040 (J616s) and T6041 (J616C) AFK sleep and wake order, as macOS 26.6.2
/// uses it on the J616C (trace, 8 Nov 2026: sleep to these endpoints in this
/// order, then the AP idle notice). T6040 already used that order under the
/// shared t604x compatible `apple,t6041-aop`. HW_CFG_T6040 itself stays empty
/// so SoCs that copy it do not inherit a T604x-only sequence.
const HW_CFG_T6040_AFK: AopHwConfig = AopHwConfig {
    sleep_endpoints: &[0x2b, 0x2a, 0x24, 0x20, 0x27, 0x26, 0x28, 0x25, 0x21, 0x29, 0x23, 0x22],
    wake_endpoints: &[0x22, 0x23, 0x29, 0x21, 0x25, 0x28, 0x26, 0x27, 0x20, 0x24, 0x2a, 0x2b],
    ..HW_CFG_T6040
};
/// T8132 (J713): as T6040. The bootloader hands the AOP over the same way, with
/// the DART's DAPF programmed and its windows reserved alongside the firmware
/// segments.
const HW_CFG_T8132: AopHwConfig = HW_CFG_T6040;
/// M3-family AOP without SoC-specific sleep endpoints (T6030 and T6031): as
/// T6040. iBoot leaves the AOP halted with its external code, data and log in
/// DRAM, which the bootloader reserves in `memory-region`; the 27.2 firmware
/// reads its `__EDATA` base from `ED0p`. A bootloader that reserves none leaves
/// it to start as `apple,t6020-aop`, as before.
const HW_CFG_T6030: AopHwConfig = AopHwConfig {
    without_fw_regions: Some(&HW_CFG_T6020),
    ..HW_CFG_T6040
};
/// T8122 fallback when the bootloader supplies no firmware `memory-region`:
/// keeps the T6020 boot path while still stopping the T8122 sleep endpoints.
const HW_CFG_T8122_NO_FW_REGIONS: AopHwConfig = AopHwConfig {
    sleep_endpoints: &[0x2b, 0x2a, 0x25, 0x27, 0x20, 0x23, 0x29, 0x24, 0x21, 0x28, 0x26, 0x22],
    ..HW_CFG_T6020
};
/// T8122 (M3): as `HW_CFG_T6030`, plus T8122's twelve deep-sleep AFK endpoints.
const HW_CFG_T8122: AopHwConfig = AopHwConfig {
    sleep_endpoints: &[0x2b, 0x2a, 0x25, 0x27, 0x20, 0x23, 0x29, 0x24, 0x21, 0x28, 0x26, 0x22],
    without_fw_regions: Some(&HW_CFG_T8122_NO_FW_REGIONS),
    ..HW_CFG_T6040
};
/// T8140: the firmware is started with the boot arguments the bootloader
/// left, boots through the setup port and speaks EPIC version 4. Of the
/// advertised AFK endpoints, the application map is 0x20 misc, 0x21
/// aop-audio, 0x22 aop-voicetrigger, 0x23 als and 0x2b aop-audprov; the rest
/// are started if they will.
const HW_CFG_T8140: AopHwConfig = AopHwConfig {
    ec0p: 0,
    ncal: Some(0),
    aopt: 0,
    alig: 0,
    patch_bootargs: false,
    epic_v4: true,
    setup_port: true,
    sleep_endpoints: &[0x2b, 0x23, 0x22, 0x20, 0x21],
    wake_endpoints: &[0x20, 0x21, 0x22, 0x2b, 0x23],
    setup_epmap_endpoints: false,
    setup_wait_system_endpoints: true,
    quiesce_on_unbind: true,
    required_endpoints: &[0x20, 0x21, 0x22, 0x23, 0x2b],
    fw_regions: false,
    bootargs_word_access: false,
    halt_on_failed_start: false,
    without_fw_regions: None,
    s2r_notice: AOP_S2R_ENDPOINTS | AOP_S2R_AP_IDLE,
};
/// T8152: like T8140, but the setup port (mailbox 1 of the AOP bank, and the
/// ADT aop-exclave-mailbox) is not reachable from the AP: both bus-error.
const HW_CFG_T8152: AopHwConfig = AopHwConfig {
    ec0p: 0,
    ncal: None,
    aopt: 0,
    alig: 0,
    patch_bootargs: false,
    epic_v4: true,
    setup_port: false,
    sleep_endpoints: &[],
    wake_endpoints: &[],
    setup_epmap_endpoints: false,
    setup_wait_system_endpoints: true,
    quiesce_on_unbind: true,
    required_endpoints: &[],
    fw_regions: false,
    bootargs_word_access: false,
    halt_on_failed_start: false,
    without_fw_regions: None,
    s2r_notice: AOP_S2R_ENDPOINTS | AOP_S2R_AP_IDLE,
};

/// T8142 (M5): booted through a setup port as on T8140, at the ADT's
/// aop-exclave-mailbox (0x3d067c000, AOP ASC + 0x4007c000, untranslated),
/// whose EPMAP names the service endpoints (0x4, 0x20, 0x23 and 0x32 on the
/// MacBook Air J813, not T8140's set). EPIC and AFK as on T8152; the
/// firmware runs with the boot arguments iBoot left.
const HW_CFG_T8142: AopHwConfig = AopHwConfig {
    ec0p: 0,
    ncal: None,
    aopt: 0,
    alig: 0,
    patch_bootargs: false,
    epic_v4: true,
    setup_port: true,
    sleep_endpoints: &[],
    wake_endpoints: &[],
    setup_epmap_endpoints: true,
    setup_wait_system_endpoints: true,
    quiesce_on_unbind: true,
    required_endpoints: &[],
    fw_regions: false,
    bootargs_word_access: false,
    halt_on_failed_start: false,
    without_fw_regions: None,
    s2r_notice: AOP_S2R_ENDPOINTS | AOP_S2R_AP_IDLE,
};
/// T6050 (M5 Pro and Max): booted as T8142, through the setup port at
/// AOP ASC + 0x4007c000. Its EPMAP also names system endpoint 4, which never
/// asks for a buffer, so boot doesn't wait for it.
const HW_CFG_T6050: AopHwConfig = AopHwConfig {
    setup_wait_system_endpoints: false,
    ..HW_CFG_T8142
};

/// The data of a bound AOP device.
///
/// # Safety
///
/// `dev` is an AOP device between the end of probe and the start of removal.
unsafe fn aop_from_dev<'a>(dev: *mut bindings::device) -> &'a AopData {
    // SAFETY: by the caller's contract, drvdata is the `AopDriver` probe set.
    let driver = unsafe { &*bindings::dev_get_drvdata(dev).cast::<AopDriver>() };
    let data: *const dyn AOP = &*driver.0;
    // SAFETY: probe made this `Arc<dyn AOP>` from an `Arc<AopData>`.
    unsafe { &*data.cast::<AopData>() }
}

fn should_sleep_enter(via_firmware: bool, no_platform: bool) -> bool {
    via_firmware || no_platform
}

/// # Safety
///
/// Called by the PM core with a bound AOP device.
unsafe extern "C" fn aop_suspend_late(dev: *mut bindings::device) -> c_int {
    // SAFETY: these helpers only read PM flags.
    let via_fw = unsafe { bindings::pm_suspend_via_firmware() };
    // SAFETY: these helpers only read PM flags.
    let no_platform = unsafe { bindings::pm_suspend_no_platform() };
    if !should_sleep_enter(via_fw, no_platform) {
        return 0;
    }
    // SAFETY: by this function's contract.
    match unsafe { aop_from_dev(dev) }.sleep_enter(!via_fw) {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

/// # Safety
///
/// Called by the PM core with a bound AOP device.
unsafe extern "C" fn aop_resume(dev: *mut bindings::device) -> c_int {
    // SAFETY: by this function's contract.
    unsafe { aop_from_dev(dev) }.sleep_undo();
    0
}

/// Before taking a hibernation snapshot, mark this session as frozen so that
/// if it is later resumed from disk, leftover replies arriving on the restored
/// session before reprobe are dropped without warnings, whereas a newly
/// reprobed session starts with `hib_frozen` clear.
///
/// The kernel that loads a hibernation image started this co-processor for
/// its own boot, and its buffers are about to be overwritten by the image:
/// shut the firmware down first, so that it stops writing into them. It
/// cannot be started again before a reboot (it does not answer a new boot
/// handshake), which the restored kernel finds out from the run bit.
///
/// # Safety
///
/// Called by the PM core with a bound AOP device.
unsafe extern "C" fn aop_freeze(dev: *mut bindings::device) -> c_int {
    // SAFETY: by this function's contract.
    let data = unsafe { aop_from_dev(dev) };
    // SAFETY: only reads a flag.
    if !unsafe { bindings::apple_rtkit_hib_restoring() } {
        data.hib_frozen.store(true, Release);
        return 0;
    }
    data.quiesce_for_image();
    0
}

/// After the hibernation snapshot is taken (or if hibernation is aborted),
/// this kernel continues running its live session: clear the freeze mark so
/// unmatched replies are reported as errors again.
///
/// # Safety
///
/// Called by the PM core with a bound AOP device.
unsafe extern "C" fn aop_thaw(dev: *mut bindings::device) -> c_int {
    // SAFETY: by this function's contract.
    unsafe { aop_from_dev(dev) }
        .hib_frozen
        .store(false, Release);
    0
}

/// A resume from disk is a cold boot: the boot loader staged the co-processor
/// anew and left it halted. The session this kernel holds is gone, but
/// nothing tells its clients: every call they make waits for a reply that
/// never comes, and the mailbox keeps the doorbells, which the firmware the
/// next probe starts would take as its own first messages. So the transport
/// closes here, before any client runs, and the device is probed again once
/// the tasks are thawed: the unbind finds the run bit clear and drops the old
/// session without a shutdown, the probe starts the firmware as at boot and
/// registers the services again, each of which sets itself up from scratch.
/// A co-processor that runs was started by the kernel that loaded the image,
/// for its own session: it stays off until a reboot.
///
/// # Safety
///
/// Called by the PM core with a bound AOP device.
unsafe extern "C" fn aop_restore(dev: *mut bindings::device) -> c_int {
    // SAFETY: only reads a flag.
    if !unsafe { bindings::pm_hibernate_is_restored() } {
        return 0;
    }
    // SAFETY: by this function's contract.
    let data = unsafe { aop_from_dev(dev) };
    data.hib_frozen.store(true, Release);
    if !data.cpu_started.load(Acquire) || data.removing.load(Acquire) {
        return 0;
    }
    data.transport_closing.store(true, Release);
    // SAFETY: the PM core runs this callback on a bound device, under its
    // device lock.
    let bound = unsafe { device::Device::<Bound>::from_raw(dev) };
    let Ok(pdev) = <&platform::Device<Bound>>::try_from(bound) else {
        return 0;
    };
    if !asc_cpu_halted(pdev) {
        data.crashed.store(true, Release);
        dev_warn!(
            data.dev,
            "resume from disk: the co-processor runs a session of the kernel that loaded the image; it stays off until a reboot\n"
        );
        return 0;
    }
    let queued = if cfg!(CONFIG_APPLE_AURA_HIBERNATE) {
        // SAFETY: `dev` is a live device; the helper holds a reference until
        // its work ran.
        to_result(unsafe { bindings::aura_hibernate_reprobe_after_thaw(dev) })
    } else {
        Err(EOPNOTSUPP)
    };
    match queued {
        Ok(()) => dev_info!(
            data.dev,
            "resume from disk: co-processor halted (cold boot), restarting it once tasks are thawed\n"
        ),
        Err(e) => dev_warn!(
            data.dev,
            "resume from disk: co-processor halted (cold boot), calls refused; restart not queued ({:?})\n",
            e
        ),
    }
    0
}

static AOP_PM_OPS: bindings::dev_pm_ops = bindings::dev_pm_ops {
    suspend_late: Some(aop_suspend_late),
    resume: Some(aop_resume),
    freeze: Some(aop_freeze),
    thaw: Some(aop_thaw),
    restore: Some(aop_restore),
    // SAFETY: all-zero is a valid `dev_pm_ops`: no callbacks.
    ..unsafe { core::mem::zeroed() }
};

kernel::of_device_table!(
    OF_TABLE,
    <AopDriver as platform::Driver>::IdInfo,
    [
        (of::DeviceId::new(c_str!("apple,t8103-aop")), &HW_CFG_T8103),
        (of::DeviceId::new(c_str!("apple,t8112-aop")), &HW_CFG_T8112),
        (of::DeviceId::new(c_str!("apple,t6000-aop")), &HW_CFG_T6000),
        (of::DeviceId::new(c_str!("apple,t8122-aop")), &HW_CFG_T8122),
        (of::DeviceId::new(c_str!("apple,t6030-aop")), &HW_CFG_T6030),
        (of::DeviceId::new(c_str!("apple,t6031-aop")), &HW_CFG_T6030),
        (of::DeviceId::new(c_str!("apple,t6020-aop")), &HW_CFG_T6020),
        (of::DeviceId::new(c_str!("apple,t8140-aop")), &HW_CFG_T8140),
        (of::DeviceId::new(c_str!("apple,t6040-aop")), &HW_CFG_T6040_AFK),
        (of::DeviceId::new(c_str!("apple,t6041-aop")), &HW_CFG_T6040_AFK),
        (of::DeviceId::new(c_str!("apple,t8132-aop")), &HW_CFG_T8132),
        (of::DeviceId::new(c_str!("apple,t6050-aop")), &HW_CFG_T6050),
        (of::DeviceId::new(c_str!("apple,t8142-aop")), &HW_CFG_T8142),
        (of::DeviceId::new(c_str!("apple,t8152-aop")), &HW_CFG_T8152),
    ]
);

impl platform::Driver for AopDriver {
    type IdInfo = &'static AopHwConfig;
    type Data<'bound> = AopDriver;

    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);

    fn pm_ops() -> Option<&'static bindings::dev_pm_ops> {
        Some(&AOP_PM_OPS)
    }

    fn probe<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        // Do not start AOP firmware in a restore kernel while a resume-from-disk attempt
        // is pending: firmware started by the loading boot cannot be restarted until reboot.
        // SAFETY: Only reads a global hibernation state flag.
        if unsafe { bindings::pm_hibernate_resume_pending() } {
            return Err(EPROBE_DEFER);
        }
        let matched: &'static AopHwConfig = info.ok_or(ENODEV)?;

        // OF lists all children. Its fwnode iterator lists only available
        // ones. Do not start the coprocessor when the board has explicitly
        // disabled every service. A tree without any service descriptions
        // still gets normal firmware discovery.
        let dev = pdev.as_ref();
        if dev.of_node().is_some_and(|n| n.children().next().is_some())
            && dev.fwnode().is_some_and(|n| n.children().next().is_none())
        {
            return Err(ENODEV);
        }

        let cfg = matched.for_regions(AopData::has_fw_regions(pdev.as_ref()));
        if !core::ptr::eq(cfg, matched) {
            dev_info!(
                pdev.as_ref(),
                "No firmware memory-region from the bootloader: starting with the fallback compatible's configuration"
            );
        }
        if RETIRED.load(Acquire) {
            dev_err!(
                pdev.as_ref(),
                "an earlier instance could not be shut down; reboot before probing again"
            );
            return Err(ENODEV);
        }
        // SAFETY: nothing of this device has DMA in flight before probe.
        unsafe { pdev.dma_set_mask_and_coherent(DmaMask::new::<42>())? };
        let aop_req = pdev.io_request_by_index(0).ok_or(EINVAL)?;
        let aop_mmio = aop_req.iomap_sized::<AOP_MMIO_SIZE>()?;
        let asc_req = pdev.io_request_by_index(1).ok_or(EINVAL)?;
        let asc_mmio = asc_req.iomap_sized::<ASC_MMIO_SIZE>()?;
        let asc_mmio = asc_mmio.as_view().relaxed();
        let aop_mmio = aop_mmio.as_view();
        let ed0p = if cfg.fw_regions || AopData::has_fw_regions(pdev.as_ref()) {
            // Before anything is written to the AOP: no mapping, no start.
            let allow_ed0p = cfg.patch_bootargs
                && AopData::bootargs_has_ed0p(&aop_mmio, cfg.bootargs_word_access)?;
            let regions = if COLD_REPROBE.load(Acquire) {
                // Remapping is only safe while the firmware does not run.
                if asc_mmio.read(ASC_CPU_CONTROL).cpu_run() != 0 {
                    dev_err!(
                        pdev.as_ref(),
                        "resume from disk: the co-processor runs, its firmware regions are left alone"
                    );
                    return Err(EBUSY);
                }
                AopData::remap_fw_regions_cold(pdev.as_ref(), cfg.ec0p, allow_ed0p)?
            } else {
                AopData::check_fw_regions(pdev.as_ref(), cfg.ec0p, allow_ed0p)?
            };
            regions.map(|(iova, _)| iova)
        } else {
            None
        };
        // The setup-port boot opens the mailbox named "setup"; a device tree
        // that gives the AOP no such mailbox gets the boot without it.
        let setup_port = cfg.setup_port
            && pdev.as_ref().fwnode().is_some_and(|node| {
                node.property_match_string(c_str!("mbox-names"), c_str!("setup"))
                    .is_ok()
            });
        let data = AopData::new(pdev, cfg, setup_port)?;
        // Whatever fails below leaves the AOP running and its children
        // registering; the same teardown as unbind's cleans that up.
        let probe_guard = ScopeGuard::new_with_data(data.clone(), |data| data.remove());
        if cfg.patch_bootargs {
            data.patch_bootargs(
                &aop_mmio,
                &[
                    (from_fourcc(b"EC0p"), Some(cfg.ec0p)),
                    (from_fourcc(b"ED0p"), ed0p),
                    (from_fourcc(b"nCal"), cfg.ncal),
                    (from_fourcc(b"alig"), Some(cfg.alig)),
                    (from_fourcc(b"AOPt"), Some(cfg.aopt)),
                ],
                cfg.bootargs_word_access,
            )?;
        }
        // The T8142 AOP places its own crashlog buffer in its firmware-mapped
        // DART slot and asks for it on endpoint 1 with that IOVA; take it as
        // the firmware's instead of refusing the request.
        let rtkit = if cfg.setup_epmap_endpoints {
            rtkit::RtKit::<AopData>::new_with_firmware_crashlog(pdev.as_ref(), None, 0, data.clone())?
        } else {
            rtkit::RtKit::<AopData>::new(pdev.as_ref(), None, 0, data.clone())?
        };
        data.rtkit.lock().as_mut().set(Some(rtkit));
        if setup_port {
            AopData::setup_open(&data, pdev.as_ref())?;
        }
        let halted = asc_mmio.read(ASC_CPU_CONTROL).cpu_run() == 0;
        data.motion.lock().starting(halted);
        asc_mmio.update(ASC_CPU_CONTROL, |r| r.with_const_cpu_run::<1>());
        data.cpu_started.store(true, Release);
        // The firmware runs from here on: a later unbind sees it running and
        // the next probe is an ordinary one, whatever happens below.
        COLD_REPROBE.store(false, Release);
        let started = if setup_port {
            // The RTKit handshake up to AP power on comes first, then the
            // setup port's own power state and endpoint buffers, and only
            // then the AFK endpoints.
            data.wake()
                .and_then(|()| data.setup_finish_boot())
                .and_then(|()| {
                    // Before any client reaches the ALS service: a failure
                    // here costs the sensor, not the AOP.
                    if let Err(e) = data.setup_als_calibration() {
                        dev_warn!(pdev.as_ref(), "ALS calibration failed ({:?})", e);
                    }
                    data.start_afk()
                })
        } else {
            data.start()
        };
        if let Err(e) = started {
            if cfg.halt_on_failed_start {
                // The same teardown as the probe guard's (which then does
                // nothing), then back to the halted state the bootloader
                // left.
                data.remove();
                data.motion.lock().paused();
                asc_mmio.update(ASC_CPU_CONTROL, |r| r.with_const_cpu_run::<0>());
                dev_err!(
                    pdev.as_ref(),
                    "Failed to start the AOP ({:?}), halted it again",
                    e
                );
            }
            return Err(e);
        }
        probe_guard.dismiss();
        let data = data as Arc<dyn AOP>;
        Ok(Self(data))
    }

    fn unbind(dev: &platform::Device<Core<'_>>, this: Pin<&Self>) {
        let data: *const dyn AOP = &*this.0;
        // SAFETY: probe made this `Arc<dyn AOP>` from an `Arc<AopData>`.
        let data = unsafe { &*data.cast::<AopData>() };
        // Run bit clear on a co-processor this instance started: the boot
        // that resumed an image staged it anew.
        let halted = data.cpu_started.load(Acquire) && asc_cpu_halted(dev);
        HALTED_AT_UNBIND.store(halted, Release);
        if halted {
            COLD_REPROBE.store(true, Release);
        }
        // The device is still bound here, which the DMA allocations the
        // teardown frees require. Drop only repeats it as a no-op.
        this.0.remove();
    }
}

/// Reads the ASC CPU run bit. Probe sets it; only the boot loader clears it
/// (the co-processor is staged halted at every boot, including the one that
/// resumes a hibernation image). A failure to read it counts as running,
/// which keeps the full shutdown.
fn asc_cpu_halted(pdev: &platform::Device<Bound>) -> bool {
    let Some(req) = pdev.io_request_by_index(1) else {
        return false;
    };
    let Ok(asc) = req.iomap_sized::<ASC_MMIO_SIZE>() else {
        return false;
    };
    asc.as_view().relaxed().read(ASC_CPU_CONTROL).cpu_run() == 0
}

impl Drop for AopDriver {
    fn drop(&mut self) {
        self.0.remove();
    }
}

// SAFETY: the wrapped `Arc<dyn AOP>` is `Send + Sync` (the trait requires
// both), so the handle may move to the thread that unbinds the device.
unsafe impl Send for AopDriver {}

module_platform_driver! {
    type: AopDriver,
    name: "apple_aop",
    description: "AOP driver",
    license: "Dual MIT/GPL",
}

#[kunit_tests(apple_aop_s2idle)]
mod tests {
    use super::*;

    #[test]
    fn test_should_sleep_enter() {
        assert!(should_sleep_enter(true, false));
        assert!(should_sleep_enter(false, true));
        assert!(should_sleep_enter(true, true));
        assert!(!should_sleep_enter(false, false));
    }

    #[test]
    fn test_stale_reply_restore_scope() {
        // Normal boot: unmatched reply is an error.
        assert_eq!(AFKEndpoint::stale_reply_result(false, false), Err(ENOENT));
        // Hibernating kernel between freeze and thaw: still an error.
        assert_eq!(AFKEndpoint::stale_reply_result(true, false), Err(ENOENT));
        // Restored pre-hibernation session: leftover reply silently dropped.
        assert_eq!(AFKEndpoint::stale_reply_result(true, true), Ok(()));
        // Freshly reprobed session after restore while sticky flag stays set: error.
        assert_eq!(AFKEndpoint::stale_reply_result(false, true), Err(ENOENT));
    }
}
