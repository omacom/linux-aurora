// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! The G14 root for GPU firmware 27.2, the boot compute job that starts the firmware's command
//! service, and the command pool the 27.2 compute runtime (`crate::g14_v27_2`) publishes from.
//!
//! The root is built on the records of a 13.5 G14 manager, made with
//! [`GraphProfile::G14V27_2`]: its hardware data supplies the calibrated values, and its
//! kernel UAT, allocators and buffer-manager control pages are shared. The firmware never sees
//! that manager's own root.

use super::*;
use kernel::device;
use crate::g14_v27_2_abi::{self, EventKind, GrowRequest, QueueError};
use crate::g17::fw::m5::initdata as abi;
use crate::hw::RegisterBaseV27_2;
use crate::m3::m3_init_26 as directory26;

/// Kick message for the compute submission ring the root uses (group 2, compute).
pub(crate) const COMPUTE_KICK: u64 = MSG_TX_DOORBELL | (4 * PRIORITY_GROUP + COMPUTE) as u64;
/// Kick message for the device-control ring.
pub(crate) const DEVICE_CONTROL_KICK: u64 = MSG_FWCTL | DOORBELL_DEVCTRL;

/// Data master of the root's queue, and its priority group: the legacy G14 priority row 2.
const COMPUTE: usize = 2;
const PRIORITY_GROUP: usize = 2;
const PRIORITY_ROW: usize = 2;
/// The submission descriptor the queue publishes on (three per group).
const RENDER_GROUP: usize = 0;
pub(crate) const TILER: usize = 0;
pub(crate) const FRAGMENT: usize = 1;
const SUBMISSION_RING: usize = 3 * PRIORITY_GROUP + COMPUTE;
/// Firmware event, log, trace and statistics rings in the 34-entry channel list.
const EVENT_RING: usize = 13;
const LOG_RINGS: usize = 14;
const TRACE_RING: usize = 15;
const STATISTICS_RING: usize = 16;
/// Ring geometries: the trace ring has 512 records of 0x48 bytes, the others 256.
const TRACE_RECORDS: u32 = 512;
const RING_RECORDS: u32 = 256;
pub(crate) use crate::g14_v27_2_abi::{stopped_tiler, RECOVERY_SNAPSHOT_ENTRIES};
/// Queue capacity at position block +0x50 (16 x the 0x50 channels).
const QUEUE_CAPACITY: u32 = 0x500;
/// Offset of the firmware's per-command records in a queue (the queue header's +0x18 names
/// them): 128 records of 0x58 bytes, one per stamp sequence (stamp value bits 14:8).
const QUEUE_RECORDS: usize = 0x90;
const QUEUE_RECORD_BYTES: usize = 0x58;
/// Globals offsets of the 13.5 shared power tables (HwDataShared1 and HwDataShared2): the 27.2
/// Globals carries them at these places, laid out field for field as in the 13.5 InitData.
const GLOBALS_SHARED1: usize = 0xec;
const GLOBALS_SHARED2: usize = 0x1b4;
const SHARED1_BYTES: usize = 0xa8;
const SHARED2_BYTES: usize = 0x510;
/// Offsets of the 13.5 HwDataShared3 in the 27.2 power and controller records.
const POWER_SHARED3: usize = 0x4f0;
const CONTROLLER_SHARED3: usize = 0x62ac;
const CONTROLLER_BYTES: usize = 0x6c48;
const _: () = {
    assert!(core::mem::size_of::<fw::initdata::raw::HwDataShared1>() == SHARED1_BYTES);
    assert!(core::mem::size_of::<fw::initdata::raw::HwDataShared2>() == SHARED2_BYTES);
    assert!(GLOBALS_SHARED1 + SHARED1_BYTES <= GLOBALS_SHARED2);
    assert!(GLOBALS_SHARED2 + SHARED2_BYTES <= g14_v27_2_abi::GLOBALS_BYTES);
    // The offsets put_shared1/put_shared2/put_curve write.
    use core::mem::offset_of;
    use fw::initdata::raw::{HwDataShared1 as S1, HwDataShared2 as S2, HwDataShared2Curve as C,
                            HwDataShared2G14 as G};
    assert!(offset_of!(S1, unk_44) == 0x40 && offset_of!(S1, unk_a4) == 0xa0 && offset_of!(S1, unk_a8) == 0xa4);
    assert!(offset_of!(S2, unk_28) == 0x28 && offset_of!(S2, g14) == 0x38 && offset_of!(S2, unk_500) == 0x500);
    assert!(offset_of!(G, unk_14) == 0x14 && offset_of!(G, unk_18) == 0x18);
    assert!(offset_of!(G, curve1) == 0x38 && offset_of!(G, curve2) == 0x280);
    assert!(offset_of!(C, t1) == 8 && offset_of!(C, t2) == 0x28 && offset_of!(C, t3) == 0x48);
    assert!(core::mem::size_of::<C>() == 0x248);
    // The 13.5 HwDataB words copied at the chip id's distance land where the 27.2 block has
    // them (power sample period +0xff4, fragment count +0x10a4).
    use fw::initdata::raw::{HwDataBG14V13_5 as B13, HwDataBG14V27_2 as B27};
    assert!(offset_of!(B13, power_sample_period) + offset_of!(B27, chip_id) - offset_of!(B13, chip_id) == 0xff4);
    assert!(offset_of!(B13, num_frags) + offset_of!(B27, chip_id) - offset_of!(B13, chip_id) == 0x10a4);
    use fw::initdata::raw::HwDataShared3 as S3;
    assert!(core::mem::size_of::<S3>() == 0x50 && offset_of!(S3, table) == 0xc && offset_of!(S3, unk_4c) == 0x4c);
    assert!(POWER_SHARED3 + core::mem::size_of::<S3>() <= 0x6a0);
    assert!(CONTROLLER_SHARED3 + offset_of!(S3, table) == 0x62b8);
    assert!(CONTROLLER_SHARED3 + core::mem::size_of::<S3>() <= CONTROLLER_BYTES);
};

/// Board facts the root needs, read from the device tree at probe.
pub(crate) struct BoardV27_2 {
    /// The SGX register window (`reg` "sgx").
    pub(crate) sgx: u64,
    pub(crate) sgx_size: u64,
    /// Bytes of the firmware's crash copy buffer (`apple,coredump-copy-buffer`).
    pub(crate) copy_bytes: u32,
    /// The SoC's 27.2 register table and memory caches.
    pub(crate) chip: &'static hw::HwConfigV27_2,
    /// The family's record layout.
    pub(crate) layout: &'static g14_v27_2_abi::Layout,
    /// ID register +0x18 (G14X engine counts, G13 engine base nibbles).
    pub(crate) id_unk18: u32,
    /// ID register +0x1c (G13 engine multiplier nibbles).
    pub(crate) id_clusters: u32,
}

/// Firmware-visible facts of the root's queue that every compute command names.
#[derive(Copy, Clone)]
pub(crate) struct QueueInfo {
    pub(crate) queue: u64,
    pub(crate) slot: u32,
    pub(crate) stamp: u64,
    pub(crate) fw_stamp: u64,
    pub(crate) compute_state: u64,
}

/// One compute command, as the 26.x submission front end hands it over.
pub(crate) struct ComputeJob {
    pub(crate) context: u32,
    pub(crate) sequence: u64,
    pub(crate) cdm_base: u64,
    pub(crate) cdm_end: u64,
    pub(crate) usc_base: u64,
    /// VA of the preemption buffer in the same context (13.5 layout: buffer 1 at +0,
    /// buffers 2 to 5 at +compute_preempt1_size + 8n).
    pub(crate) preempt: u64,
    /// Firmware VAs of the user start and end timestamps, or 0.
    pub(crate) timestamps: [u64; 2],
    /// The helper program (scratch and stack setup), or zero.
    pub(crate) helper: crate::m3::agx_uapi::UapiHelperProgram,
    /// The sampler heap and its sampler count, or zero.
    pub(crate) sampler_heap: u64,
    pub(crate) sampler_count: u32,
}

fn put32(b: &mut [u8], at: usize, v: u32) {
    b[at..at + 4].copy_from_slice(&v.to_le_bytes());
}

/// The 13.5 HwDataShared1, field for field.
fn put_shared1(b: &mut [u8], at: usize, s: &fw::initdata::raw::HwDataShared1) {
    for (i, v) in s.table.iter().enumerate() {
        put32(b, at + 4 * i, *v as u32);
    }
    b[at + 0x40..at + 0xa0].copy_from_slice(&(*s.unk_44)[..]);
    put32(b, at + 0xa0, s.unk_a4);
    put32(b, at + 0xa4, s.unk_a8);
}

/// The 13.5 HwDataShared2 curve, field for field.
fn put_curve(b: &mut [u8], at: usize, c: &fw::initdata::raw::HwDataShared2Curve) {
    put32(b, at, c.unk_0);
    put32(b, at + 4, c.unk_4);
    for (i, v) in c.t1.iter().enumerate() {
        b[at + 8 + 2 * i..at + 10 + 2 * i].copy_from_slice(&v.to_le_bytes());
    }
    for (i, v) in c.t2.iter().enumerate() {
        b[at + 0x28 + 2 * i..at + 0x2a + 2 * i].copy_from_slice(&v.to_le_bytes());
    }
    for (row, values) in c.t3.iter().enumerate() {
        for (i, v) in values.iter().enumerate() {
            put32(b, at + 0x48 + 0x40 * row + 4 * i, *v as u32);
        }
    }
}

/// The 13.5 HwDataShared3, field for field.
fn put_shared3(b: &mut [u8], at: usize, s: &fw::initdata::raw::HwDataShared3) {
    for (i, v) in [s.unk_0, s.unk_4, s.unk_8].into_iter().enumerate() {
        put32(b, at + 4 * i, v);
    }
    for (i, v) in s.table.iter().enumerate() {
        put32(b, at + 0xc + 4 * i, *v);
    }
    put32(b, at + 0x4c, s.unk_4c);
}

/// The 13.5 HwDataShared2, field for field (G14 curves included).
fn put_shared2(b: &mut [u8], at: usize, s: &fw::initdata::raw::HwDataShared2) {
    for (i, v) in s.table.iter().enumerate() {
        put32(b, at + 4 * i, *v as u32);
    }
    b[at + 0x28..at + 0x38].copy_from_slice(&(*s.unk_28)[..]);
    for (i, v) in s.g14.unk_0.iter().enumerate() {
        put32(b, at + 0x38 + 4 * i, *v);
    }
    put32(b, at + 0x4c, s.g14.unk_14);
    for (i, v) in s.g14.unk_18.iter().enumerate() {
        put32(b, at + 0x50 + 4 * i, *v);
    }
    put_curve(b, at + 0x70, &s.g14.curve1);
    put_curve(b, at + 0x2b8, &s.g14.curve2);
    for (i, v) in [s.unk_500, s.unk_504, s.unk_508, s.unk_50c].into_iter().enumerate() {
        put32(b, at + 0x500 + 4 * i, v);
    }
}

/// Writes an auxiliary operating-point table at `at`: the highest index as both index and cap,
/// the frequencies in MHz, and each voltage lane with its SRAM voltage (at least the SRAM
/// floor), as the 13.5 auxiliary tables hold them.
fn put_aux_pstates(hw: &mut [u8], at: usize, states: &[crate::hw::PState], min_sram_uv: u32) -> Result {
    use g14_v27_2_abi::{
        AUX_PSTATE_BYTES, AUX_PSTATE_CAP, AUX_PSTATE_FREQUENCY, AUX_PSTATE_LANES, AUX_PSTATE_ROWS,
        AUX_PSTATE_SRAM_VOLTAGE, AUX_PSTATE_TOP, AUX_PSTATE_VOLTAGE,
    };
    if states.is_empty() || states.len() > AUX_PSTATE_ROWS || at + AUX_PSTATE_BYTES > hw.len() {
        return Err(EINVAL);
    }
    let top = u32::try_from(states.len() - 1)?;
    put32(hw, at + AUX_PSTATE_TOP, top);
    put32(hw, at + AUX_PSTATE_CAP, top);
    for (row, state) in states.iter().enumerate() {
        if state.volt_mv.len() > AUX_PSTATE_LANES {
            return Err(EINVAL);
        }
        put32(hw, at + AUX_PSTATE_FREQUENCY + 4 * row, state.freq_hz / 1_000_000);
        for (lane, &mv) in state.volt_mv.iter().enumerate() {
            let cell = 4 * (AUX_PSTATE_LANES * row + lane);
            put32(hw, at + AUX_PSTATE_VOLTAGE + cell, mv);
            put32(hw, at + AUX_PSTATE_SRAM_VOLTAGE + cell, mv.max(min_sram_uv / 1000));
        }
    }
    Ok(())
}

/// Sets up a firmware queue's scheduler context: no previous slot, one reference and the
/// family's set-up marker.
fn init_scheduler_context(ctx: &mut [u8], layout: &g14_v27_2_abi::Layout) {
    ctx[..2].copy_from_slice(&u16::MAX.to_le_bytes());
    ctx[5] = 1;
    ctx[layout.scheduler_marker] = 0xff;
}

/// Writes a kernel-owned firmware queue's header at the family's offsets: the positions,
/// pointers, stamps, first command slot and scheduler context (`pointers`, in that order), the
/// priority row and the all-ones sentinels.
fn put_queue_header(q: &mut [u8], layout: &g14_v27_2_abi::Layout, pointers: [u64; 5],
                    priority: usize) {
    let [positions, commands, stamps, first, scheduler] = pointers;
    for (offset, value) in [(0, positions), (8, commands), (0x10, stamps), (0x18, first),
                            (layout.queue_scheduler, scheduler)] {
        put64(q, offset, value);
    }
    for &offset in layout.queue_sentinels {
        put32(q, offset, u32::MAX);
    }
    let row = crate::fw::workqueue::raw::PRIORITY[priority];
    put32(q, 0x30, row.0);
    put32(q, 0x34, row.1);
    put64(q, 0x38, row.2.0);
    put32(q, 0x40, row.3);
    put32(q, 0x44, row.4);
}

fn put64(b: &mut [u8], at: usize, v: u64) {
    b[at..at + 8].copy_from_slice(&v.to_le_bytes());
}

/// Encodes a type-3 compute command and its start/finish stream in the family's layout
/// (`g14_v27_2_abi::encode_compute`: on G14G the 13.5 G14 job parameters inside the 27.2
/// wrapper, on G14X a register list). Both buffers must be zeroed.
#[allow(clippy::too_many_arguments)]
fn encode_compute(
    layout: &g14_v27_2_abi::ComputeLayout, cmd: &mut [u8], cmd_va: u64, stream: &mut [u8],
    stream_va: u64, tracking: u64, timestamps: u64, preempt1: u64, q: &QueueInfo,
    stamp_value: u32, job: &ComputeJob,
) -> Result {
    let command = g14_v27_2_abi::ComputeCommand {
        cmd_va, stream_va, tracking, timestamps,
        queue: q.queue, slot: q.slot, stamp: q.stamp, fw_stamp: q.fw_stamp,
        compute_state: q.compute_state, stamp_value,
        context: job.context, sequence: job.sequence, cdm_base: job.cdm_base,
        cdm_end: job.cdm_end, usc_base: job.usc_base, preempt: job.preempt, preempt1,
        user_timestamps: job.timestamps, helper_binary: job.helper.binary,
        helper_data: job.helper.data, helper_config: job.helper.config,
        sampler_heap: job.sampler_heap, sampler_count: job.sampler_count,
    };
    if g14_v27_2_abi::encode_compute(layout, cmd, stream, &command) {
        Ok(())
    } else {
        Err(EINVAL)
    }
}

/// Allocates `bytes` of command buffers for `layout`'s family: firmware read-write and GPU
/// read-only where the GPU fetches the register lists the commands carry
/// ([`g14_v27_2_abi::Layout::commands_read_by_gpu`]), firmware-private otherwise.
fn command_buffers(alloc: &mut KernelAllocators, layout: &g14_v27_2_abi::Layout, bytes: usize)
    -> Result<fw::types::GpuArray<u8>> {
    // Pool command buffers are rewritten by the host on slot reuse, so they must stay
    // ASC-uncached (`alloc.shared` / `alloc.gpu`) rather than ASC-cached `alloc.private` /
    // `alloc.gpu_ro`.
    if layout.commands_read_by_gpu() {
        alloc.gpu.array_empty::<u8>(bytes)
    } else {
        alloc.shared.array_empty::<u8>(bytes)
    }
}

/// A persistent firmware queue with a separate scheduler context and stamp slot per data master.
struct DmQueue {
    queue: fw::types::GpuArray<u8>,
    positions: fw::types::GpuArray<u8>,
    pointers: fw::types::GpuArray<u8>,
    event: event::Event,
    announced: core::sync::atomic::AtomicBool,
    _scheduler: fw::types::GpuArray<u8>,
    _stamps: fw::types::GpuArray<u8>,
}

impl DmQueue {
    fn new(alloc: &mut KernelAllocators, event: event::Event, priority: usize,
           layout: &g14_v27_2_abi::Layout) -> Result<Self> {
        let mut queue = alloc.private.array_empty::<u8>(0x2cc0)?;
        let mut positions = alloc.shared.array_empty::<u8>(0x2860)?;
        // Host rewrites pointer ring slots on wrap; keep ASC-uncached and CPU-WC.
        let pointers = alloc.shared.array_empty::<u8>(0x2860)?;
        let mut scheduler = alloc.private.array_empty::<u8>(0x40)?;
        let mut queue_stamps = alloc.shared.array_empty::<u8>(0x18)?;
        let queue_stamps_va = queue_stamps.gpu_va().get();
        put64(queue_stamps.as_mut_slice(), 8, queue_stamps_va);
        init_scheduler_context(scheduler.as_mut_slice(), layout);
        let queue_va = queue.gpu_va().get();
        put_queue_header(queue.as_mut_slice(), layout,
                         [positions.gpu_va().get(), pointers.gpu_va().get(), queue_stamps_va,
                          queue_va + 0x90, scheduler.gpu_va().get()], priority);
        let q = queue.as_slice();
        crate::pgtable::clean_poc(q.as_ptr(), q.len());
        put32(positions.as_mut_slice(), 0x50, QUEUE_CAPACITY);
        for mapping in [&positions, &pointers, &scheduler, &queue_stamps] {
            crate::pgtable::clean_poc(mapping.as_slice().as_ptr(), mapping.as_slice().len());
        }
        Ok(Self { queue, positions, pointers, event,
            announced: core::sync::atomic::AtomicBool::new(false),
            _scheduler: scheduler, _stamps: queue_stamps })
    }

    fn info(&self, engine_state: u64) -> QueueInfo {
        QueueInfo {
            queue: self.queue.gpu_va().get(),
            slot: self.event.slot(),
            stamp: u64::from(self.event.stamp_pointer()),
            fw_stamp: u64::from(self.event.fw_stamp_pointer()),
            compute_state: engine_state,
        }
    }
}

/// A prepared submission has written only unowned ring entries. Publishing its cursors is
/// infallible, so a pair can be staged before either of its queues becomes firmware-visible.
pub(crate) struct Submission<'a> {
    head: &'a core::sync::atomic::AtomicU32,
    positions: &'a [u8],
    target: u32,
    producer: &'a core::sync::atomic::AtomicU32,
    indices: &'a [u8],
    next: u32,
    announced: Option<&'a core::sync::atomic::AtomicBool>,
}

impl Submission<'_> {
    pub(crate) fn target(&self) -> u32 { self.target }

    pub(crate) fn publish(self) {
        self.head.store(self.target, Ordering::Release);
        crate::pgtable::clean_poc(self.positions.as_ptr(), 0x60);
        crate::pgtable::poc_barrier();
        self.producer.store(self.next, Ordering::Release);
        crate::pgtable::clean_poc(self.indices.as_ptr(), 0x30);
        crate::pgtable::poc_barrier();
        if let Some(announced) = self.announced {
            announced.store(true, Ordering::Release);
        }
    }
}

/// The kernel-owned boot dispatch must retire before clients use the compute queue.
struct BootJob {
    queue: fw::types::GpuArray<u8>,
    positions: fw::types::GpuArray<u8>,
    pointers: fw::types::GpuArray<u8>,
    command: fw::types::GpuArray<u8>,
    stream: fw::types::GpuArray<u8>,
    tracking: fw::types::GpuArray<u8>,
    timestamps: fw::types::GpuArray<u8>,
    event: event::Event,
    expected_stamp: u32,
    _owners: KVec<fw::types::GpuArray<u8>>,
    /// The job's buffers in context 0: mapping before backing.
    _client: (mmu::KernelMapping, gem::ObjectRef),
    client_va: u64,
    preempt1: u64,
    layout: &'static g14_v27_2_abi::Layout,
}

impl BootJob {
    fn new(alloc: &mut KernelAllocators, event: event::Event, uat: &mmu::Uat, dev: &AsahiDevice,
           cfg: &'static hw::HwConfig, layout: &'static g14_v27_2_abi::Layout) -> Result<Self> {
        let mut queue = alloc.private.array_empty::<u8>(0x2cc0)?;
        let mut positions = alloc.shared.array_empty::<u8>(0x2860)?;
        // Host rewrites pointer ring slots on wrap; keep ASC-uncached and CPU-WC.
        let pointers = alloc.shared.array_empty::<u8>(0x2860)?;
        let mut scheduler = alloc.private.array_empty::<u8>(0x40)?;
        let mut queue_stamps = alloc.shared.array_empty::<u8>(0x18)?;
        let command = command_buffers(alloc, layout, layout.compute.command_buffer_bytes())?;
        let stream = alloc.private.array_empty::<u8>(STREAM_STRIDE)?;
        // A command-buffer tracking slot (0x100 stride, 0xc8 bytes kept by the firmware)
        // whose first word names its own cleared retirement cursor.
        let mut tracking = alloc.private.array_empty::<u8>(0x100)?;
        let cursor = alloc.shared.array_empty::<u8>(0x90)?;
        put64(tracking.as_mut_slice(), 0, cursor.gpu_va().get());
        crate::pgtable::clean_poc(tracking.as_slice().as_ptr(), 0x100);

        let queue_stamps_va = queue_stamps.gpu_va().get();
        put64(queue_stamps.as_mut_slice(), 8, queue_stamps_va);
        init_scheduler_context(scheduler.as_mut_slice(), layout);
        let queue_va = queue.gpu_va().get();
        put_queue_header(queue.as_mut_slice(), layout,
                         [positions.gpu_va().get(), pointers.gpu_va().get(), queue_stamps_va,
                          queue_va + 0x90, scheduler.gpu_va().get()], PRIORITY_ROW);
        let q = queue.as_slice();
        crate::pgtable::clean_poc(q.as_ptr(), q.len());
        put32(positions.as_mut_slice(), 0x50, QUEUE_CAPACITY);

        // The job's preemption buffer and control stream live in context 0 at a client VA.
        let preempt1 = cfg.compute_preempt1_size;
        let client_va = IOVA_KERN_GPU_BUFMGR_LOW + 0x10_0000;
        let mut object = gem::new_kernel_object(dev, preempt1 + 0x4000)?;
        let size = object.size();
        {
            use kernel::io::Io;
            let map = object.vmap()?;
            for off in (0..size).step_by(8) { map.try_write64(0, off)?; }
            // CDM control stream: one Stream Terminate block (block type 2 in bits 31:29).
            map.try_write32(0x4000_0000, preempt1 + 0x2000)?;
            crate::pgtable::clean_poc(map.addr.cast(), size);
        }
        let mapping = object.map_at(uat.kernel_lower_vm(), client_va, mmu::PROT_GPU_SHARED_RW, false)?;
        let timestamps = alloc.shared.array_empty::<u8>(0x80)?;

        let mut owners = KVec::new();
        for owner in [&positions, &queue_stamps, &pointers, &scheduler, &cursor, &timestamps] {
            crate::pgtable::clean_poc(owner.as_slice().as_ptr(), owner.as_slice().len());
        }
        for owner in [queue_stamps, scheduler, cursor] {
            owners.push(owner, GFP_KERNEL)?;
        }
        let expected_stamp = event.current_noncoherent().next().raw();
        Ok(Self { queue, positions, pointers, command, stream, tracking, timestamps, event,
                  expected_stamp, _owners: owners, _client: (mapping, object),
                  client_va, preempt1: preempt1 as u64, layout })
    }

    fn info(&self, compute_state: u64) -> QueueInfo {
        QueueInfo {
            queue: self.queue.gpu_va().get(),
            slot: self.event.slot(),
            stamp: u64::from(self.event.stamp_pointer()),
            fw_stamp: u64::from(self.event.fw_stamp_pointer()),
            compute_state,
        }
    }

    /// Encodes the boot command and names it at queue position 0.
    fn encode(&mut self, q: &QueueInfo) -> Result {
        let cdm = self.client_va + self.preempt1 + 0x2000;
        let job = ComputeJob {
            context: 0, sequence: 0, cdm_base: cdm, cdm_end: cdm + 8,
            usc_base: 0x11_0000_0000, preempt: self.client_va, timestamps: [0; 2],
            helper: crate::m3::agx_uapi::UapiHelperProgram { binary: 0, config: 0, data: 0 },
            sampler_heap: 0, sampler_count: 0,
        };
        let (cmd_va, stream_va) = (self.command.gpu_va().get(), self.stream.gpu_va().get());
        let layout = self.layout;
        encode_compute(&layout.compute, self.command.as_mut_slice(), cmd_va,
                       self.stream.as_mut_slice(), stream_va, self.tracking.gpu_va().get(),
                       self.timestamps.gpu_va().get(), self.preempt1, q, self.expected_stamp,
                       &job)?;
        crate::pgtable::clean_poc(self.stream.as_slice().as_ptr(), self.stream.as_slice().len());
        crate::pgtable::clean_poc(self.command.as_slice().as_ptr(), self.command.as_slice().len());
        put64(self.pointers.as_mut_slice(), 0, cmd_va);
        crate::pgtable::clean_poc(self.pointers.as_slice().as_ptr(), 8);
        crate::pgtable::poc_barrier();
        Ok(())
    }
}

/// Command slots for client compute work. They are allocated with the root, before the
/// firmware window's tables are mirrored, so every slot lies in a table the firmware already
/// translates. Slots are reused in order.
pub(crate) const POOL_SLOTS: usize = 48;

const COMMAND_STRIDE: usize = 0x1000;
const STREAM_STRIDE: usize = 0x400;
const CURSOR_STRIDE: usize = 0x80;
// Every family's compute command fits a pool slot and the boot job's buffer, and its stream a
// stream slot.
const _: () = {
    use g14_v27_2_abi::{LAYOUT_G14G, LAYOUT_G14X};
    assert!(LAYOUT_G14G.compute.command_buffer_bytes() <= COMMAND_STRIDE);
    assert!(LAYOUT_G14X.compute.command_buffer_bytes() <= COMMAND_STRIDE);
    assert!(LAYOUT_G14G.compute.stream_bytes() <= STREAM_STRIDE);
    assert!(LAYOUT_G14X.compute.stream_bytes() <= STREAM_STRIDE);
};

pub(crate) struct CommandPool {
    /// Two command buffers per slot, used in turn (`g14_v27_2_abi::pool_command`).
    commands: fw::types::GpuArray<u8>,
    /// Which of its two command buffers each slot last published, one bit per slot.
    published: u64,
    streams: fw::types::GpuArray<u8>,
    tracking: fw::types::GpuArray<u8>,
    cursors: fw::types::GpuArray<u8>,
    stamps: fw::types::GpuArray<u8>,
    preempt1: u64,
    layout: &'static g14_v27_2_abi::Layout,
}

impl CommandPool {
    pub(crate) fn new(alloc: &mut KernelAllocators, cfg: &'static hw::HwConfig,
                      layout: &'static g14_v27_2_abi::Layout) -> Result<Self> {
        let commands = command_buffers(alloc, layout, 2 * POOL_SLOTS * COMMAND_STRIDE)?;
        // Double-buffer streams, tracking (Notifier), cursors (Threshold), and stamps alongside
        // commands in ASC-uncached, CPU-WC `alloc.shared`: host rewrites them on slot reuse,
        // and firmware may still read retired slot records after clearing `in_list` (+0x94).
        let streams = alloc.shared.array_empty::<u8>(2 * POOL_SLOTS * STREAM_STRIDE)?;
        let mut tracking = alloc.shared.array_empty::<u8>(2 * POOL_SLOTS * 0x100)?;
        // One 128-byte Firestorm cache line per retirement cursor.
        let cursors = alloc.shared.array_empty::<u8>(2 * POOL_SLOTS * CURSOR_STRIDE)?;
        let stamps = alloc.shared.array_empty::<u8>(2 * POOL_SLOTS * 0x80)?;
        let base = cursors.gpu_va().get();
        for (i, chunk) in tracking.as_mut_slice().chunks_mut(0x100).enumerate() {
            put64(chunk, 0, base + (CURSOR_STRIDE * i) as u64);
        }
        crate::pgtable::clean_poc(commands.as_slice().as_ptr(), commands.as_slice().len());
        crate::pgtable::clean_poc(streams.as_slice().as_ptr(), streams.as_slice().len());
        crate::pgtable::clean_poc(tracking.as_slice().as_ptr(), tracking.as_slice().len());
        crate::pgtable::clean_poc(cursors.as_slice().as_ptr(), cursors.as_slice().len());
        crate::pgtable::clean_poc(stamps.as_slice().as_ptr(), stamps.as_slice().len());
        crate::pgtable::poc_barrier();
        Ok(Self { commands, published: 0, streams, tracking, cursors, stamps,
                  preempt1: cfg.compute_preempt1_size as u64, layout })
    }

    /// Builds slot `i` for `job` and returns the command's firmware VA.
    pub(crate) fn encode(&mut self, i: usize, q: &QueueInfo, stamp_value: u32, job: &ComputeJob) -> Result<u64> {
        let (preempt1, layout) = (self.preempt1, self.layout);
        self.encode_with(i, job.context, job.sequence, stamp_value, |cmd, stream, common| {
            encode_compute(&layout.compute, cmd, common.cmd_va, stream, common.stream_va,
                           common.tracking, common.timestamps, preempt1, q, stamp_value, job)
        })
    }

    pub(crate) fn encode_with(
        &mut self, i: usize, context: u32, sequence: u64, stamp_value: u32,
        encode: impl FnOnce(&mut [u8], &mut [u8], crate::g14_v27_2_render::Common) -> Result,
    ) -> Result<u64> {
        if i >= POOL_SLOTS { return Err(EINVAL); }
        // The firmware may read a retired command's JobMeta after it has unlinked the slot
        // (for the stamp stores it still has queued), so the slot's next command goes to its
        // other buffer. A buffer is rewritten only after the slot has been retired and
        // unlinked once more, which the firmware does in a later pass. Encoding always
        // takes the spare; `published` moves it only once the firmware can see the command,
        // so a publication that fails leaves the last published buffer alone.
        let c = g14_v27_2_abi::pool_command(i, g14_v27_2_abi::spare_buffer(self.published, i));
        let cmd_va = self.commands.gpu_va().get() + (c * COMMAND_STRIDE) as u64;
        let stream_va = self.streams.gpu_va().get() + (c * STREAM_STRIDE) as u64;
        let tracking_va = self.tracking.gpu_va().get() + (c * 0x100) as u64;
        let timestamps_va = self.stamps.gpu_va().get() + (c * 0x80) as u64;
        let cursor = &mut self.cursors.as_mut_slice()[c * CURSOR_STRIDE..(c + 1) * CURSOR_STRIDE];
        cursor.fill(0);
        crate::pgtable::clean_poc(cursor.as_ptr(), cursor.len());
        let tracking = &mut self.tracking.as_mut_slice()[c * 0x100..(c + 1) * 0x100];
        tracking[8..].fill(0);
        crate::pgtable::clean_poc(tracking.as_ptr(), tracking.len());
        let stamps = &mut self.stamps.as_mut_slice()[c * 0x80..(c + 1) * 0x80];
        stamps.fill(0);
        crate::pgtable::clean_poc(stamps.as_ptr(), stamps.len());
        let cmd = &mut self.commands.as_mut_slice()[c * COMMAND_STRIDE..(c + 1) * COMMAND_STRIDE];
        cmd.fill(0);
        let stream = &mut self.streams.as_mut_slice()[c * STREAM_STRIDE..(c + 1) * STREAM_STRIDE];
        stream.fill(0);
        encode(cmd, stream, crate::g14_v27_2_render::Common {
            cmd_va, stream_va, tracking: tracking_va, timestamps: timestamps_va,
            context, sequence, stamp_value,
        })?;
        crate::pgtable::clean_poc(stream.as_ptr(), stream.len());
        crate::pgtable::clean_poc(cmd.as_ptr(), cmd.len());
        crate::pgtable::poc_barrier();
        Ok(cmd_va)
    }

    /// Slot `i`'s command, encoded in its spare buffer, is now visible to the firmware: the
    /// next encode of the slot takes the other buffer.
    pub(crate) fn mark_published(&mut self, i: usize) {
        if i < POOL_SLOTS { self.published ^= 1 << i; }
    }

    /// Retirement: advance slot `i`'s cursor to the value the firmware recorded at
    /// tracking +0xc, so its retirement scan unlinks the slot from the queue's list.
    ///
    /// The firmware records +0xc in its post-processing, which can run after the queue's
    /// retired position has advanced. Until then +0xc reads 0 (the slot is cleared for each
    /// use) and nothing is written: the cursor would stay behind and the firmware would keep
    /// the slot linked for good. Returns whether the cursor was advanced; the caller retries a
    /// slot that returned `false` on the firmware's next notification.
    pub(crate) fn retire(&self, i: usize) -> Result<bool> {
        if i >= POOL_SLOTS { return Err(EINVAL); }
        let p = g14_v27_2_abi::pool_command(i, g14_v27_2_abi::published_buffer(self.published, i));
        crate::pgtable::clean_invalidate_poc(self.tracking.as_slice()[p * 0x100..].as_ptr(), 0x100);
        crate::pgtable::poc_barrier();
        let expected = self.tracking.shared_index(p * 0x100 + 0xc)?.load(Ordering::Acquire);
        if expected == 0 { return Ok(false); }
        self.cursors.shared_index(p * CURSOR_STRIDE)?.store(expected, Ordering::Release);
        crate::pgtable::clean_poc(self.cursors.as_slice()[p * CURSOR_STRIDE..].as_ptr(), CURSOR_STRIDE);
        crate::pgtable::poc_barrier();
        Ok(true)
    }

    /// Slot `i`'s record count (+0xc), its retirement cursor and whether the firmware still
    /// holds it in the queue's tracking list (+0x94), for a stall report.
    pub(crate) fn describe(&self, i: usize) -> Result<(u32, u32, u32)> {
        if i >= POOL_SLOTS { return Err(EINVAL); }
        let p = g14_v27_2_abi::pool_command(i, g14_v27_2_abi::published_buffer(self.published, i));
        crate::pgtable::clean_invalidate_poc(self.tracking.as_slice()[p * 0x100..].as_ptr(), 0x100);
        crate::pgtable::clean_invalidate_poc(self.cursors.as_slice()[p * CURSOR_STRIDE..].as_ptr(), CURSOR_STRIDE);
        crate::pgtable::poc_barrier();
        Ok((self.tracking.shared_index(p * 0x100 + 0xc)?.load(Ordering::Acquire),
            self.cursors.shared_index(p * CURSOR_STRIDE)?.load(Ordering::Acquire),
            self.tracking.shared_index(p * 0x100 + 0x94)?.load(Ordering::Acquire)))
    }

    /// Whether the firmware still holds slot `i` in the queue's tracking list (+0x94).
    pub(crate) fn registered(&self, i: usize) -> Result<bool> {
        if i >= POOL_SLOTS { return Err(EINVAL); }
        let p = g14_v27_2_abi::pool_command(i, g14_v27_2_abi::published_buffer(self.published, i));
        crate::pgtable::clean_invalidate_poc(self.tracking.as_slice()[p * 0x100..].as_ptr(), 0x100);
        crate::pgtable::poc_barrier();
        Ok(self.tracking.shared_index(p * 0x100 + 0x94)?.load(Ordering::Acquire) != 0)
    }
}

pub(crate) enum FirmwareEvent {
    /// Kind 0: the firmware stopped on a GPU fault and halted for recovery.
    Fault,
    /// Kind 4: the firmware stopped work and halted for recovery: a command its progress check
    /// stopped or a GPU page fault. `slot` is the completion stamp slot of the command it
    /// attributed the stop to, -1 for none.
    Timeout { slot: i32 },
    Grow(GrowRequest),
    ChannelError,
    Notification,
}

pub(crate) struct ControlReply<'a> {
    state: &'a fw::types::GpuArray<u8>,
    ring: &'a fw::types::GpuArray<u8>,
    cursor: u32,
}

impl ControlReply<'_> {
    pub(crate) fn grow(self, request: GrowRequest, granted: bool) -> Result {
        let record = request.reply(granted);
        let at = self.cursor as usize * core::mem::size_of_val(&record);
        for (index, word) in record.into_iter().enumerate() {
            self.ring.shared_index(at + index * 4)?.store(word, Ordering::Relaxed);
        }
        crate::pgtable::clean_poc(self.ring.as_slice()[at..].as_ptr(), core::mem::size_of_val(&record));
        crate::pgtable::poc_barrier();
        self.state.shared_index(0x20)?.store((self.cursor + 1) % RING_RECORDS, Ordering::Release);
        crate::pgtable::clean_poc(self.state.as_slice().as_ptr(), 0x30);
        crate::pgtable::poc_barrier();
        Ok(())
    }
}

/// The firmware 27.2 root and every record it names.
pub(crate) struct RootV27_2 {
    graph: Arc<GpuManagerG14V13_5>,
    layout: &'static g14_v27_2_abi::Layout,
    boot: BootJob,
    compute_state: u64,
    /// The compute engine record (directory +0x264) among `_owners`.
    compute_record: usize,
    /// The TA and 3D engine records (directory +0x254, +0x25c) and the recovery record
    /// (directory +0x26c) among `_owners`.
    render_records: [usize; 3],
    render_states: [u64; 2],
    render_queues: [DmQueue; 2],
    channels: KVec<fw::types::GpuArray<u8>>,
    _owners: KVec<fw::types::GpuArray<u8>>,
    _register_mappings: KVec<mmu::KernelMapping>,
    /// The power and thermal controller (directory `Layout::controller_pointer`), which the
    /// firmware's power thread writes back to memory at every tick (`perf_snapshot`).
    controller: fw::types::GpuArray<u8>,
    _directory: fw::types::GpuArray<u8>,
    boot_page: fw::types::GpuArray<u8>,
    globals: fw::types::GpuArray<u8>,
    status: fw::types::GpuArray<u8>,
    control: fw::types::GpuArray<u8>,
    power: fw::types::GpuArray<u8>,
    extra: fw::types::GpuArray<u8>,
    log_payloads: fw::types::GpuArray<u8>,
}

impl fw::types::GpuStruct for RootV27_2 {
    type Raw<'a> = fw::initdata::raw::InitDataG14V27_2<'a>;
}

impl GpuManagerG14V13_5 {
    /// The kernel UAT these records live in.
    pub(crate) fn kernel_uat(&self) -> &mmu::Uat {
        &self.uat
    }

    /// The firmware timestamp aperture that timestamp buffers are bound in.
    pub(crate) fn timestamp_range(&self) -> Range<u64> {
        self.timestamp_range.clone()
    }
}

/// Validated ring and queue positions ready for [`RootV27_2::stage_work`] to populate.
struct StagedRing<'a> {
    head: &'a core::sync::atomic::AtomicU32,
    old: u32,
    capacity: u32,
    target: u32,
    first: bool,
    producer: &'a core::sync::atomic::AtomicU32,
    indices: &'a fw::types::GpuArray<u8>,
    ring: &'a fw::types::GpuArray<u8>,
    w: u32,
    next: u32,
}

impl RootV27_2 {
    fn word(a: &fw::types::GpuArray<u8>, at: usize) -> Result<u32> {
        Ok(a.shared_index(at)?.load(Ordering::Acquire))
    }

    /// Fetches a firmware-written word through the CPU-cached mapping.
    fn firmware_word(a: &fw::types::GpuArray<u8>, at: usize) -> Result<u32> {
        let word = a.shared_index(at)?;
        crate::pgtable::clean_invalidate_poc(core::ptr::from_ref(word).cast(), 4);
        crate::pgtable::poc_barrier();
        Ok(word.load(Ordering::Acquire))
    }

    /// The queue's identity for client commands, and the stamp value it last reached.
    pub(crate) fn queue(&self) -> (QueueInfo, event::EventValue) {
        (self.boot.info(self.compute_state), self.boot.event.current_noncoherent())
    }

    /// The queue's capacity (position block +0x50).
    pub(crate) fn capacity(&self) -> Result<u32> {
        Self::word(&self.boot.positions, 0x50)
    }

    /// The queue head and the firmware's retired position, which it advances in order.
    pub(crate) fn progress(&self) -> Result<(u32, u32)> {
        let positions = self.boot.positions.as_slice();
        crate::pgtable::clean_invalidate_poc(positions.as_ptr(), 0x60);
        crate::pgtable::poc_barrier();
        Ok((Self::word(&self.boot.positions, 0x40)?, Self::word(&self.boot.positions, 0)?))
    }

    pub(crate) fn render_queue(&self, dm: usize) -> (QueueInfo, event::EventValue) {
        let queue = &self.render_queues[dm];
        (queue.info(self.render_states[dm]), queue.event.current_noncoherent())
    }

    /// Whether the render queue's retired position reached `target`, stamp or not: a command
    /// the firmware stopped for recovery leaves the queue without writing its stamp.
    pub(crate) fn render_retired(&self, dm: usize, target: u32) -> Result<bool> {
        let queue = &self.render_queues[dm];
        let positions = &queue.positions;
        crate::pgtable::clean_invalidate_poc(positions.as_slice().as_ptr(), 0x60);
        crate::pgtable::poc_barrier();
        let retired = Self::word(positions, 0)?;
        let head = Self::word(positions, 0x40)?;
        let capacity = Self::word(positions, 0x50)?;
        g14_v27_2_abi::render_cursor_reached(capacity, head, retired, target).map_err(|_| EIO)
    }

    pub(crate) fn render_done(&self, dm: usize, target: u32, stamp: event::EventValue) -> Result<bool> {
        Ok(self.render_retired(dm, target)?
            && self.render_queues[dm].event.current_noncoherent() >= stamp)
    }

    fn log_queue(
        dev: &device::Device, name: &str, positions: &fw::types::GpuArray<u8>,
        queue: &fw::types::GpuArray<u8>, stamp: &event::Event,
    ) {
        crate::pgtable::clean_invalidate_poc(positions.as_slice().as_ptr(), 0x60);
        crate::pgtable::clean_invalidate_poc(queue.as_slice().as_ptr(), 0x90);
        crate::pgtable::poc_barrier();
        dev_err!(dev, "GPU: {} queue head={:?} fetched={:?} retired={:?} scheduler={:?} stamp={:#x}\n",
            name, Self::word(positions, 0x40), Self::word(positions, 0x30),
            Self::word(positions, 0), Self::word(queue, 0x74), stamp.current_noncoherent().raw());
    }

    /// The non-zero words of `a` in `from..to` as the firmware left them (invalidated first),
    /// as (offset, value): at most `max` of them, and how many there were. Logging only.
    fn nonzero_words(a: &fw::types::GpuArray<u8>, from: usize, to: usize, max: usize)
        -> (KVec<(usize, u32)>, usize) {
        let to = to.min(a.len()) & !3;
        let mut words = KVec::new();
        let mut count = 0;
        if from >= to {
            return (words, 0);
        }
        crate::pgtable::clean_invalidate_poc(a.as_slice()[from..].as_ptr(), to - from);
        crate::pgtable::poc_barrier();
        for at in (from..to).step_by(4) {
            match Self::word(a, at) {
                Ok(0) | Err(_) => {}
                Ok(value) => {
                    count += 1;
                    if words.len() < max {
                        let _ = words.push((at, value), GFP_KERNEL);
                    }
                }
            }
        }
        (words, count)
    }

    /// For a failed boot job only, to show where it stopped: the submission ring (consumer,
    /// target, producer); the queue's positions (retired +0x0, fetched +0x30, head +0x40,
    /// capacity +0x50) and header; the stamp; the event and statistics rings; and the non-zero
    /// words in the command, its stream, its tracking record and retirement cursor, the
    /// scheduler context and the timestamps.
    pub(crate) fn log_boot_job(&self, dev: &device::Device) {
        let job = &self.boot;
        let prefix = "GPU firmware 27.2: boot job:";
        let submission = &self.channels[2 * SUBMISSION_RING];
        let (submission, _) = Self::nonzero_words(submission, 0, 0x30, 12);
        dev_err!(dev, "{} submission ring (consumer +0, target +0x10, producer +0x20) {:x?}\n",
                 prefix, &submission[..]);
        let (positions, _) = Self::nonzero_words(&job.positions, 0, 0x60, 24);
        dev_err!(dev, "{} positions {:x?}\n", prefix, &positions[..]);
        let (header, _) = Self::nonzero_words(&job.queue, 0, 0x90, 36);
        dev_err!(dev, "{} queue header {:x?}\n", prefix, &header[..]);
        dev_err!(dev, "{} stamp {:#x}, expected {:#x}, event slot {}\n", prefix,
                 job.event.current_noncoherent().raw(), job.expected_stamp, job.event.slot());
        let events = &self.channels[2 * EVENT_RING];
        let (read, write) = (Self::word(events, 0), Self::word(events, 0x20));
        dev_err!(dev, "{} event ring read {:?} write {:?}\n", prefix, read, write);
        if let (Ok(read), Ok(write)) = (read, write) {
            let ring = &self.channels[2 * EVENT_RING + 1];
            let mut index = read;
            while index != write && index < RING_RECORDS && (index + RING_RECORDS - read) % RING_RECORDS < 4 {
                let at = index as usize * directory26::RX_BYTES;
                let (record, _) = Self::nonzero_words(ring, at, at + directory26::RX_BYTES, 18);
                dev_err!(dev, "{} event record {} {:x?}\n", prefix, index, &record[..]);
                index = (index + 1) % RING_RECORDS;
            }
        }
        let statistics = &self.channels[2 * STATISTICS_RING];
        if let Ok(producer) = Self::word(statistics, 0x20) {
            let records = (producer as usize).clamp(1, 4);
            let (stats, count) = Self::nonzero_words(&self.channels[2 * STATISTICS_RING + 1], 0,
                                                     records * directory26::RX_BYTES, 72);
            dev_err!(dev, "{} statistics producer {}, records 0..{} ({} non-zero words) {:x?}\n",
                     prefix, producer, records, count, &stats[..]);
        }
        for (name, array) in [("command", &job.command), ("stream", &job.stream),
                              ("tracking", &job.tracking), ("timestamps", &job.timestamps)] {
            let (words, count) = Self::nonzero_words(array, 0, array.len(), 96);
            dev_err!(dev, "{} {} ({} non-zero words) {:x?}\n", prefix, name, count, &words[..]);
        }
        for (name, owner) in ["queue stamps", "scheduler context", "retirement cursor"]
            .into_iter().zip(job._owners.iter())
        {
            let (words, count) = Self::nonzero_words(owner, 0, owner.len(), 40);
            dev_err!(dev, "{} {} ({} non-zero words) {:x?}\n", prefix, name, count, &words[..]);
        }
    }

    pub(crate) fn log_timeout(&self, dev: &device::Device) {
        Self::log_queue(dev, "compute", &self.boot.positions, &self.boot.queue, &self.boot.event);
        for (name, queue) in ["tiler", "fragment"].into_iter().zip(&self.render_queues) {
            Self::log_queue(dev, name, &queue.positions, &queue.queue, &queue.event);
        }
        let (generation, phase) = (self.halt_count(), self.recovery_phase());
        let (snapshot, entries) = self.recovery_snapshot();
        dev_err!(dev, "GPU: recovery generation={:?} phase={:?} snapshot ({} entries) {:x?}\n",
                 generation, phase, entries, &snapshot[..entries.min(snapshot.len())]);
        self.log_perf(dev);
    }

    /// One word of `a` as the firmware last wrote it back to memory.
    fn fresh_word(a: &fw::types::GpuArray<u8>, at: usize) -> Result<u32> {
        let word = a.as_slice().get(at..at + 4).ok_or(EINVAL)?;
        crate::pgtable::clean_invalidate_poc(word.as_ptr(), word.len());
        crate::pgtable::poc_barrier();
        Self::word(a, at)
    }

    /// The firmware's last operating-point decision (`g14_v27_2_abi::PERF_WORDS`, in the
    /// family's controller layout) and the power record's sequence count, limit loss and
    /// average power, from memory only. The power tick keeps the sequence odd while it updates
    /// the controller: a read that saw it odd or changed is retried, and after the last try the
    /// result says it may mix two ticks (`false`).
    fn perf_snapshot(&self)
        -> Result<([u32; g14_v27_2_abi::PERF_WORDS.len()], [u32; 3], bool)> {
        use g14_v27_2_abi::{PERF_WORDS, POWER_AVERAGE_MW, POWER_LIMIT_LOSS, POWER_SEQUENCE};
        const TRIES: usize = 4;
        let mut words = [0; PERF_WORDS.len()];
        let mut power = [0; 3];
        for _ in 0..TRIES {
            let before = Self::fresh_word(&self.power, POWER_SEQUENCE)?;
            for (word, value) in PERF_WORDS.iter().zip(words.iter_mut()) {
                let at = self.layout.controller_at(word.offset).ok_or(EINVAL)?;
                *value = Self::fresh_word(&self.controller, at)?;
            }
            power = [before, Self::fresh_word(&self.power, POWER_LIMIT_LOSS)?,
                     Self::fresh_word(&self.power, POWER_AVERAGE_MW)?];
            if before & 1 == 0 && Self::fresh_word(&self.power, POWER_SEQUENCE)? == before {
                return Ok((words, power, true));
            }
        }
        Ok((words, power, false))
    }

    /// Logs the firmware's last operating-point decision (`perf_snapshot`), from memory only.
    fn log_perf(&self, dev: &device::Device) {
        use g14_v27_2_abi::{perf_index, perf_reason};
        const MODE: usize = perf_index("mode");
        const FLOOR: usize = perf_index("floor");
        const CEILING: usize = perf_index("ceiling");
        const STATE: usize = perf_index("state");
        const UTIL_REASON: usize = perf_index("util_reason");
        const UTIL_VALUE: usize = perf_index("util_value");
        const CAP_REASON: usize = perf_index("cap_reason");
        const CAP_VALUE: usize = perf_index("cap_value");
        const REASON: usize = perf_index("reason");
        const TARGET: usize = perf_index("target");
        const CS_STATE: usize = perf_index("cs_state");
        const POWER_MW: usize = perf_index("power_mw");
        const POWER_CAP: usize = perf_index("power_cap");
        const PPM_CAP: usize = perf_index("ppm_cap");
        const PTD_CAP: usize = perf_index("ptd_cap");
        const GOVERNOR_PI: usize = perf_index("governor_pi");
        const GOVERNOR: usize = perf_index("governor");
        const BUSY_PCT: usize = perf_index("busy_pct");
        let (w, power, settled) = match self.perf_snapshot() {
            Ok(snapshot) => snapshot,
            Err(err) => {
                dev_err!(dev, "GPU perf: controller not readable ({:?})\n", err);
                return;
            }
        };
        dev_err!(dev,
            "GPU perf: state {} cs {} mode {} floor {} ceiling {} target {} ({} {}) util {} ({} {}) cap {} ({} {}) governor {} pi {:#x} busy {}% power {} mW avg {} mW caps power {} ppm {} ptd {} loss {}% seq {}{}\n",
            w[STATE], w[CS_STATE], w[MODE], w[FLOOR], w[CEILING], w[TARGET], w[REASON],
            perf_reason(w[REASON]), w[UTIL_VALUE], w[UTIL_REASON], perf_reason(w[UTIL_REASON]),
            w[CAP_VALUE], w[CAP_REASON], perf_reason(w[CAP_REASON]), w[GOVERNOR],
            w[GOVERNOR_PI], w[BUSY_PCT], w[POWER_MW], power[2], w[POWER_CAP], w[PPM_CAP],
            w[PTD_CAP], power[1] as i32, power[0], if settled { "" } else { " (mid-tick)" });
    }

    /// For a recovery that stopped a render, what the firmware left in host memory (no MMIO):
    /// - each render queue's per-command record for the pair's stamp sequence (queue +0x90 +
    ///   0x58 * ((stamp >> 8) & 0x7f); +0x30 the microsequence position, +0x44 the kick slot,
    ///   +0x45 the completion flags), with its host stamp and its firmware stamp: the fragment
    ///   queue's own barrier (type 4) waits until the tiler's firmware stamp reaches the TA's
    ///   value (checked in the firmware's queue scan), which the firmware writes only when a
    ///   command ends normally;
    /// - the TA and 3D engine records (directory +0x254: active kick slots at +0x4 + 0x18 * slot,
    ///   stop words from +0x614; +0x25c: kick slots at +0x8 + 0x30 * slot, stop words from
    ///   +0xc40), and the recovery record (directory +0x26c: +0x0 state, +0x20..+0x2c the
    ///   attribution {valid, kick slot, flag, data master}, +0x40 the reason).
    pub(crate) fn log_render_recovery(&self, dev: &device::Device, stamps: [u32; 2]) {
        for (dm, name) in [(TILER, "tiler"), (FRAGMENT, "fragment")] {
            let queue = &self.render_queues[dm];
            let index = ((stamps[dm] >> 8) & 0x7f) as usize;
            let at = QUEUE_RECORDS + index * QUEUE_RECORD_BYTES;
            let (record, _) = Self::nonzero_words(&queue.queue, at, at + QUEUE_RECORD_BYTES, 22);
            dev_err!(dev, "GPU: render recovery: {} queue record {} {:x?}; stamp {:#x}, firmware \
                           stamp {:#x}, awaited {:#x}\n",
                     name, index, &record[..], queue.event.current_noncoherent().raw(),
                     queue.event.current_fw_noncoherent().raw(), stamps[dm]);
        }
        let [ta, three_d, recovery] = self.render_records;
        for (name, owner, from, to) in [
            ("TA kick slots", ta, 0, 0x614), ("TA stop words", ta, 0x614, usize::MAX),
            ("3D kick slots", three_d, 0, 0xc40), ("3D stop words", three_d, 0xc40, usize::MAX),
            ("recovery record", recovery, 0, usize::MAX),
        ] {
            if let Some(record) = self._owners.get(owner) {
                let (words, count) = Self::nonzero_words(record, from, to, 32);
                dev_err!(dev, "GPU: render recovery: {} ({} non-zero words) {:x?}\n", name, count,
                         &words[..]);
            }
        }
    }

    /// The first valid recovery snapshot entries, {flags, target} in hex, and how many valid
    /// entries there are in all (the first invalid entry ends the snapshot). Logging only.
    pub(crate) fn recovery_snapshot(&self) -> ([(u32, u32); 4], usize) {
        let mut first = [(0, 0); 4];
        let mut entries = 0;
        for i in 0..RECOVERY_SNAPSHOT_ENTRIES {
            match self.recovery_entry(i) {
                Ok((flags, target)) if flags & 1 != 0 => {
                    if let Some(slot) = first.get_mut(entries) { *slot = (flags, target); }
                    entries += 1;
                }
                _ => break,
            }
        }
        (first, entries)
    }

    pub(crate) fn render_kick(dm: usize) -> u64 {
        MSG_TX_DOORBELL | (4 * RENDER_GROUP + dm) as u64
    }

    pub(crate) fn render_queue_announced(&self, dm: usize) -> bool {
        self.render_queues[dm].announced.load(Ordering::Acquire)
    }

    /// Checks that both render submission rings and queues have room before preparing a scene
    /// (one TA entry, plus the barrier and run entry on the fragment queue).
    pub(crate) fn check_render(&self) -> Result {
        for (dm, count) in [(TILER, 1), (FRAGMENT, 2)] {
            let queue = &self.render_queues[dm];
            self.check_work(&queue.positions, &queue.pointers, Some(&queue.announced),
                            RENDER_GROUP, dm, count)?;
        }
        Ok(())
    }

    /// Checks that the compute submission ring and queue have room for one command.
    pub(crate) fn check_compute(&self) -> Result {
        self.check_work(&self.boot.positions, &self.boot.pointers, None,
                        PRIORITY_GROUP, COMPUTE, 1)?;
        Ok(())
    }

    pub(crate) fn stage_render(&self, dm: usize, commands: &[u64]) -> Result<Submission<'_>> {
        let queue = self.render_queues.get(dm).ok_or(EINVAL)?;
        self.stage_work(&queue.positions, &queue.pointers, queue.info(0),
                        Some(&queue.announced), RENDER_GROUP, dm, commands)
    }

    pub(crate) fn stage_compute(&self, command: u64) -> Result<Submission<'_>> {
        self.stage_work(&self.boot.positions, &self.boot.pointers, self.boot.info(self.compute_state),
                        None, PRIORITY_GROUP, COMPUTE, &[command])
    }

    fn check_work<'a>(
        &'a self, positions: &'a fw::types::GpuArray<u8>, pointers: &fw::types::GpuArray<u8>,
        announced: Option<&'a core::sync::atomic::AtomicBool>,
        group: usize, dm: usize, count: u32,
    ) -> Result<StagedRing<'a>> {
        let ring_index = 3 * group + dm;
        let indices = &self.channels[2 * ring_index];
        let ring = &self.channels[2 * ring_index + 1];
        crate::pgtable::clean_invalidate_poc(positions.as_slice().as_ptr(), 0x60);
        crate::pgtable::clean_invalidate_poc(indices.as_slice().as_ptr(), 0x30);
        crate::pgtable::poc_barrier();

        let head = positions.shared_index(0x40)?;
        let old = head.load(Ordering::Acquire);
        let capacity = Self::word(positions, 0x50)?;
        let retired = Self::word(positions, 0)?;
        let first = announced.is_some_and(|first| !first.load(Ordering::Acquire));
        if capacity as usize > pointers.len() / 8 || (first && old != retired) {
            return Err(EIO);
        }
        let target = g14_v27_2_abi::queue_head(capacity, old, retired, count).map_err(|error| {
            match error {
                QueueError::Geometry => EIO,
                QueueError::Full => EBUSY,
            }
        })?;

        let producer = indices.shared_index(0x20)?;
        let w = producer.load(Ordering::Acquire);
        let r = Self::word(indices, 0)?;
        if w >= RING_RECORDS || r >= RING_RECORDS { return Err(EIO); }
        let next = (w + 1) % RING_RECORDS;
        if next == r { return Err(EBUSY); }
        Ok(StagedRing { head, old, capacity, target, first, producer, indices, ring, w, next })
    }

    #[allow(clippy::too_many_arguments)]
    fn stage_work<'a>(
        &'a self, positions: &'a fw::types::GpuArray<u8>, pointers: &fw::types::GpuArray<u8>,
        queue: QueueInfo, announced: Option<&'a core::sync::atomic::AtomicBool>,
        group: usize, dm: usize, commands: &[u64],
    ) -> Result<Submission<'a>> {
        let count = u32::try_from(commands.len()).map_err(|_| EINVAL)?;
        let staged = self.check_work(positions, pointers, announced, group, dm, count)?;
        let slot = u8::try_from(queue.slot).map_err(|_| EINVAL)?;
        let entry = crate::m3::submission_entry(
            dm as u32, queue.queue, u16::try_from(staged.target).map_err(|_| EINVAL)?,
            slot, staged.first,
        ).map_err(|_| EINVAL)?;
        let base = staged.w as usize * entry.len();
        for (index, &command) in commands.iter().enumerate() {
            let at = ((staged.old as usize + index) % staged.capacity as usize) * 8;
            pointers.shared_index(at)?.store(command as u32, Ordering::Relaxed);
            pointers.shared_index(at + 4)?.store((command >> 32) as u32, Ordering::Relaxed);
            crate::pgtable::clean_poc(pointers.as_slice()[at..].as_ptr(), 8);
        }
        for (index, word) in entry.chunks_exact(4).enumerate() {
            staged.ring.shared_index(base + 4 * index)?.store(
                u32::from_le_bytes([word[0], word[1], word[2], word[3]]), Ordering::Relaxed);
        }
        crate::pgtable::clean_poc(staged.ring.as_slice()[base..].as_ptr(), entry.len());
        crate::pgtable::poc_barrier();
        Ok(Submission { head: staged.head, positions: positions.as_slice(), target: staged.target,
            producer: staged.producer, indices: staged.indices.as_slice(), next: staged.next,
            announced })
    }

    /// Publishes the boot job, whose command and ring entry the root already holds. The GPU
    /// must be held powered (`operating_point`: the Fender state, nonzero index, no request
    /// pending) and the command service installed.
    pub(crate) fn publish_boot_job(&self, operating_point: u32) -> Result {
        let job = &self.boot;
        let index = operating_point & 0xf;
        if operating_point & 0x10 != 0 || index == 0 || index > self.graph.dyncfg.pwr.perf_max_pstate
            || self.idle_progress()? != [1; 3]
            || self.idle_acknowledgement()? != Self::word(&self.globals, self.layout.idle_generation)?
            || !self.commands_installed()? {
            return Err(EAGAIN);
        }
        let indices = &self.channels[2 * SUBMISSION_RING];
        crate::pgtable::clean_invalidate_poc(indices.as_slice().as_ptr(), 0x30);
        crate::pgtable::clean_invalidate_poc(job.positions.as_slice().as_ptr(), 0x60);
        crate::pgtable::poc_barrier();
        let producer = indices.shared_index(0x20)?;
        let head = job.positions.shared_index(0x40)?;
        if !self.initialized()? || producer.load(Ordering::Acquire) != 0
            || head.load(Ordering::Acquire) != 0 {
            return Err(EAGAIN);
        }
        crate::pgtable::poc_barrier();
        head.store(1, Ordering::Release);
        crate::pgtable::clean_poc(job.positions.as_slice()[0x40..].as_ptr(), 4);
        crate::pgtable::poc_barrier();
        producer.store(1, Ordering::Release);
        crate::pgtable::clean_poc(indices.as_slice()[0x20..].as_ptr(), 4);
        crate::pgtable::poc_barrier();
        Ok(())
    }

    /// Whether the boot job has retired: ring consumed, queue read and retired, stamp reached.
    pub(crate) fn boot_job_complete(&self) -> Result<bool> {
        self.drain()?;
        let job = &self.boot;
        crate::pgtable::clean_invalidate_poc(job.positions.as_slice().as_ptr(), 0x60);
        crate::pgtable::poc_barrier();
        Ok(Self::firmware_word(&self.channels[2 * SUBMISSION_RING], 0)? == 1
            && Self::word(&job.positions, 0x30)? == 1
            && Self::word(&job.positions, 0)? == 1
            && job.event.current_noncoherent().raw() == job.expected_stamp)
    }

    /// For a failed boot job: what the firmware left in host memory for the boot command (no
    /// MMIO), to show where its dispatch stopped.
    /// - The queue's record for the job's stamp sequence, which the firmware's queue scan fills
    ///   and the dispatch advances: +0x0 1 once dispatched, +0x4 flags (bit 23 sequence
    ///   accepted, bit 22 pre-processing done, the event slot in bits 20:14), +0x10 the command
    ///   | data master | priority, +0x20 the queue position, +0x28 the stream VA and +0x30 the
    ///   microsequence position the interpreter saved when it last yielded (the stream VA plus
    ///   the operation's offset, on G14X: 0 StartCompute, 0x174 and 0x1c4 the Timestamps, 0x1c0
    ///   the wait for the CDM, 0x210 FinishCompute, 0x294 the end), +0x44 the kick slot (0xff
    ///   none) and +0x45 its completion flags.
    /// - The compute engine record's non-zero words: StartCompute stores {+0x0 0, +0xc 1, +0x10
    ///   queue} at 0x20 * kick slot and FinishCompute clears them; the post-processing callback
    ///   counts commands at +0x804; +0x808 + 0x18 * kick slot stops the slot.
    pub(crate) fn log_dispatch_state(&self, dev: &device::Device) {
        let job = &self.boot;
        let index = ((job.expected_stamp >> 8) & 0x7f) as usize;
        let at = QUEUE_RECORDS + index * QUEUE_RECORD_BYTES;
        let (record, _) = Self::nonzero_words(&job.queue, at, at + QUEUE_RECORD_BYTES, 22);
        dev_err!(dev, "GPU firmware 27.2: boot job: queue record {} (stream {:#x}) {:x?}\n",
                 index, job.stream.gpu_va().get(), &record[..]);
        if let Some(engine) = self._owners.get(self.compute_record) {
            let (words, count) = Self::nonzero_words(engine, 0, engine.len(), 32);
            dev_err!(dev, "GPU firmware 27.2: boot job: compute engine record ({} non-zero words) \
                           {:x?}\n", count, &words[..]);
        }
    }

    /// The record at the head of the event ring: its cursor, its raw kind word and its decoding.
    pub(crate) fn peek_event(&self) -> Result<Option<(u32, u32, FirmwareEvent)>> {
        use crate::m3::m3_channel_format::RECEIVE_BYTES;
        let state = &self.channels[2 * EVENT_RING];
        let ring = &self.channels[2 * EVENT_RING + 1];
        crate::pgtable::clean_invalidate_poc(state.as_slice().as_ptr(), 0x30);
        crate::pgtable::poc_barrier();
        let (read, write) = (Self::word(state, 0)?, Self::word(state, 0x20)?);
        if read >= RING_RECORDS || write >= RING_RECORDS { return Err(EIO); }
        if read == write { return Ok(None); }
        let at = read as usize * RECEIVE_BYTES;
        crate::pgtable::clean_invalidate_poc(ring.as_slice()[at..].as_ptr(), RECEIVE_BYTES);
        crate::pgtable::poc_barrier();
        let word = |offset| Self::word(ring, at + offset);
        let kind = word(0)?;
        let event = match g14_v27_2_abi::event_kind(kind) {
            EventKind::Grow => FirmwareEvent::Grow(GrowRequest::decode([
                word(4)?, word(8)?, word(0x0c)?, word(0x10)?, word(0x14)?, word(0x18)?,
            ])),
            EventKind::Fault => FirmwareEvent::Fault,
            EventKind::Timeout => FirmwareEvent::Timeout {
                slot: word(g14_v27_2_abi::TIMEOUT_SLOT_OFFSET)? as i32,
            },
            EventKind::ChannelError => FirmwareEvent::ChannelError,
            EventKind::Notification => FirmwareEvent::Notification,
        };
        Ok(Some((read, kind, event)))
    }

    /// Validates a byte range of the control object before it is sliced or cache-maintained.
    fn control_range(control: &fw::types::GpuArray<u8>, from: usize, bytes: usize) -> Result {
        match from.checked_add(bytes) {
            Some(end) if end <= control.as_slice().len() && from % 4 == 0 => Ok(()),
            _ => Err(EINVAL),
        }
    }

    /// Reads control words from `from` into `out`.
    pub(crate) fn control_snapshot(&self, from: usize, out: &mut [u32]) -> Result {
        Self::control_range(&self.control, from, out.len() * 4)?;
        let at = self.control.as_slice()[from..].as_ptr();
        crate::pgtable::clean_invalidate_poc(at, out.len() * 4);
        crate::pgtable::poc_barrier();
        for (i, w) in out.iter_mut().enumerate() {
            *w = Self::word(&self.control, from + 4 * i)?;
        }
        Ok(())
    }

    /// Writes one control word and makes it visible to the firmware.
    pub(crate) fn control_store(&self, at: usize, value: u32) -> Result {
        Self::control_range(&self.control, at, 4)?;
        self.control.shared_index(at)?.store(value, Ordering::Release);
        crate::pgtable::clean_poc(self.control.as_slice()[at..].as_ptr(), 4);
        crate::pgtable::poc_barrier();
        Ok(())
    }

    pub(crate) fn consume_event(&self, cursor: u32) -> Result {
        let state = &self.channels[2 * EVENT_RING];
        state.shared_index(0)?.store((cursor + 1) % RING_RECORDS, Ordering::Release);
        crate::pgtable::clean_poc(state.as_slice().as_ptr(), 0x30);
        crate::pgtable::poc_barrier();
        Ok(())
    }

    /// The recovery phase. The firmware publishes 1 after it reported a fault or a command
    /// timeout and stopped every queue; it runs nothing until the host's answers.
    pub(crate) fn recovery_phase(&self) -> Result<u32> {
        let mut word = [0u32];
        self.control_snapshot(self.layout.recovery_phase, &mut word)?;
        Ok(word[0])
    }

    /// Answers a recovery phase (2 at phase 1, 0 at phase 3).
    pub(crate) fn answer_recovery(&self, phase: u32) -> Result {
        self.control_store(self.layout.recovery_phase, phase)
    }

    /// Snapshot entry `i` of the stopped work: (flags, target). Bit 0 of flags marks a valid
    /// entry; the first invalid one ends the snapshot.
    pub(crate) fn recovery_entry(&self, i: usize) -> Result<(u32, u32)> {
        if i >= RECOVERY_SNAPSHOT_ENTRIES { return Err(EINVAL); }
        let mut words = [0u32; 2];
        self.control_snapshot(self.layout.recovery_snapshot + 8 * i, &mut words)?;
        Ok((words[0], words[1]))
    }

    /// The recovery generation (u64). Growth requests carry the value current when sent.
    pub(crate) fn halt_count(&self) -> Result<u64> {
        let offset = self.layout.recovery_generation;
        Self::control_range(&self.control, offset, 8)?;
        crate::pgtable::clean_invalidate_poc(self.control.as_slice()[offset..].as_ptr(), 8);
        crate::pgtable::poc_barrier();
        Ok(u64::from(Self::word(&self.control, offset)?)
            | (u64::from(Self::word(&self.control, offset + 4)?) << 32))
    }

    pub(crate) fn reserve_control_reply(&self) -> Result<Option<ControlReply<'_>>> {
        let state = &self.channels[2 * crate::m3::DEVICE_CONTROL];
        crate::pgtable::clean_invalidate_poc(state.as_slice().as_ptr(), 0x30);
        crate::pgtable::poc_barrier();
        let write = Self::word(state, 0x20)?;
        let consumers = [Self::word(state, 0)?, Self::word(state, 0x10)?];
        if write >= RING_RECORDS || consumers.iter().any(|&cursor| cursor >= RING_RECORDS) {
            return Err(EIO);
        }
        let next = (write + 1) % RING_RECORDS;
        if consumers.contains(&next) { return Ok(None); }
        Ok(Some(ControlReply { state, ring: &self.channels[2 * crate::m3::DEVICE_CONTROL + 1],
            cursor: write }))
    }

    /// Drain the telemetry rings. The event ring is consumed separately after servicing each event.
    pub(crate) fn drain(&self) -> Result {
        let consume = |state: &fw::types::GpuArray<u8>, base: usize, records: u32| -> Result {
            crate::pgtable::clean_invalidate_poc(state.as_slice()[base..].as_ptr(), 0x30);
            crate::pgtable::poc_barrier();
            let write = Self::word(state, base + 0x20)?;
            let read = state.shared_index(base)?;
            if write < records && read.load(Ordering::Acquire) != write {
                read.store(write, Ordering::Release);
                crate::pgtable::clean_poc(state.as_slice()[base..].as_ptr(), 4);
                crate::pgtable::poc_barrier();
            }
            Ok(())
        };
        consume(&self.channels[2 * STATISTICS_RING], 0, RING_RECORDS)?;
        // One log ring per log thread, state blocks 0x30 apart.
        for thread in 0..directory26::LOG_THREADS {
            consume(&self.channels[2 * LOG_RINGS], thread * 0x30, RING_RECORDS)?;
        }
        consume(&self.channels[2 * TRACE_RING], 0, TRACE_RECORDS)
    }

    /// Shared status +0x14: the firmware sets it to 1 once it has initialized.
    pub(crate) fn initialized(&self) -> Result<bool> {
        Ok(Self::firmware_word(&self.status, 0x14)? == 1)
    }

    /// Shared status +0x10: nonzero while the firmware reports itself running.
    pub(crate) fn firmware_running(&self) -> Result<u32> {
        Self::firmware_word(&self.status, 0x10)
    }

    /// Whether the machine's DT/ADT supplied the GPU power-controller tuning parameters.
    pub(crate) fn has_pwr_controller(&self) -> bool {
        self.graph.dyncfg.pwr.pwr_controller_from_dt
    }

    /// The board's top performance state: the root starts every Globals performance ceiling
    /// there.
    pub(crate) fn top_pstate(&self) -> u32 {
        self.graph.dyncfg.pwr.perf_max_pstate
    }

    /// Sets every Globals performance ceiling (`g14_v27_2_abi::GLOBALS_PERF_CEILINGS`) to
    /// `state`, in the hundredths of a state the root wrote them in. The firmware's arbiter
    /// reads them from memory at its next decision.
    pub(crate) fn set_perf_ceiling(&self, state: u32) -> Result {
        let value = state.min(self.top_pstate()).checked_mul(100).ok_or(EINVAL)?;
        let mut words = [0; g14_v27_2_abi::GLOBALS_PERF_CEILINGS.len()];
        for (word, offset) in words.iter_mut().zip(g14_v27_2_abi::GLOBALS_PERF_CEILINGS) {
            *word = self.layout.globals_at(offset).ok_or(EINVAL)?;
            self.globals.shared_index(*word)?;
        }
        for at in words {
            self.globals.shared_index(at)?.store(value, Ordering::Release);
            crate::pgtable::clean_poc(self.globals.as_slice()[at..].as_ptr(), 4);
        }
        crate::pgtable::poc_barrier();
        Ok(())
    }

    /// Whether the firmware has installed its command handlers: it clears the installation
    /// request (G14G +0x4c24), which the root sets, once powered initialization has copied
    /// them. Engine entries may be published only after that.
    pub(crate) fn commands_installed(&self) -> Result<bool> {
        Ok(Self::firmware_word(&self.control, self.layout.install_request)? == 0)
    }

    pub(crate) fn idle_acknowledgement(&self) -> Result<u32> {
        Self::firmware_word(&self.control, self.layout.idle_acknowledgement)
    }

    /// The shared status record's eight words (+0x10 running, +0x14 initialized).
    pub(crate) fn status_words(&self) -> Result<[u32; 8]> {
        let mut words = [0; 8];
        for (i, word) in words.iter_mut().enumerate() {
            *word = Self::firmware_word(&self.status, i * 4)?;
        }
        Ok(words)
    }

    /// The producer indices of the log rings, the statistics ring and the trace ring, which
    /// advance while the firmware runs.
    pub(crate) fn ring_producers(&self) -> Result<([u32; directory26::LOG_THREADS], u32, u32)> {
        let mut log = [0; directory26::LOG_THREADS];
        for (thread, word) in log.iter_mut().enumerate() {
            *word = Self::firmware_word(&self.channels[2 * LOG_RINGS], thread * 0x30 + 0x20)?;
        }
        Ok((log, Self::firmware_word(&self.channels[2 * STATISTICS_RING], 0x20)?,
            Self::firmware_word(&self.channels[2 * TRACE_RING], 0x20)?))
    }

    /// Passes the newest `count` records of each firmware log thread to `line` (thread, sequence
    /// number, text), oldest first. The ring keeps records in place after the host consumes them.
    /// A record names its payload slot at +0x8; a payload holds its sequence number at +0x4 and
    /// NUL-terminated text from +0x10, as G16 27.2 reads them. `EOPNOTSUPP` where the family's
    /// root leaves the firmware log off ([`g14_v27_2_abi::Layout::firmware_log`]).
    pub(crate) fn recent_log(&self, count: u32, mut line: impl FnMut(usize, u32, &str)) -> Result {
        const TEXT: usize = 0x10;
        if !self.layout.firmware_log {
            return Err(EOPNOTSUPP);
        }
        let records = &self.channels[2 * LOG_RINGS + 1];
        for thread in 0..directory26::LOG_THREADS {
            let producer = Self::firmware_word(&self.channels[2 * LOG_RINGS], thread * 0x30 + 0x20)?;
            if producer >= RING_RECORDS { continue; }
            for back in (1..=count.min(RING_RECORDS)).rev() {
                let index = (producer + RING_RECORDS - back) % RING_RECORDS;
                let record = (thread * RING_RECORDS as usize + index as usize) * directory26::RX_BYTES;
                // The firmware sets a record's kind (+0x0) when it writes one.
                if Self::firmware_word(records, record)? == 0 { continue; }
                let slot = Self::firmware_word(records, record + 8)? % RING_RECORDS;
                let payload = (thread * RING_RECORDS as usize + slot as usize)
                    * directory26::LOG_PAYLOAD_BYTES;
                let sequence = Self::firmware_word(&self.log_payloads, payload + 4)?;
                let mut text = [0u8; directory26::LOG_PAYLOAD_BYTES - TEXT];
                for (i, bytes) in text.chunks_exact_mut(4).enumerate() {
                    bytes.copy_from_slice(
                        &Self::firmware_word(&self.log_payloads, payload + TEXT + i * 4)?.to_le_bytes());
                }
                let len = text.iter().position(|&b| b == 0).unwrap_or(text.len());
                match core::str::from_utf8(&text[..len]) {
                    Ok(message) if !message.trim().is_empty() => {
                        line(thread, sequence, message.trim_end());
                    }
                    Ok(_) => {}
                    Err(_) => line(thread, sequence, "(not text)"),
                }
            }
        }
        Ok(())
    }

    /// For a failed startup's log line: the device-control consumer, target and producer, the
    /// firmware's idle acknowledgement, the host idle-policy generation and the
    /// handler-installation request, read without draining.
    pub(crate) fn startup_words(&self) -> Result<([u32; 3], u32, u32, u32)> {
        let ring = &self.channels[2 * crate::m3::DEVICE_CONTROL];
        Ok(([Self::firmware_word(ring, 0)?, Self::firmware_word(ring, 0x10)?, Self::firmware_word(ring, 0x20)?],
            self.idle_acknowledgement()?, Self::firmware_word(&self.globals, self.layout.idle_generation)?,
            Self::firmware_word(&self.control, self.layout.install_request)?))
    }

    /// Device-control ring consumer, target and producer.
    pub(crate) fn idle_progress(&self) -> Result<[u32; 3]> {
        self.drain()?;
        let ring = &self.channels[2 * crate::m3::DEVICE_CONTROL];
        crate::pgtable::clean_invalidate_poc(ring.as_slice().as_ptr(), 0x30);
        crate::pgtable::poc_barrier();
        Ok([Self::word(ring, 0)?, Self::word(ring, 0x10)?, Self::word(ring, 0x20)?])
    }

    /// Publishes an idle action and its acknowledged generation on an idle control channel.
    pub(crate) fn publish_idle_policy(&self, allow_off: bool) -> Result<(u32, u32)> {
        let host = self.globals.shared_index(self.layout.idle_generation)?;
        let firmware = self.idle_acknowledgement()?;
        let state = &self.channels[2 * crate::m3::DEVICE_CONTROL];
        let producer = state.shared_index(0x20)?;
        if !self.initialized()? { return Err(EAGAIN); }
        let cursor = crate::m3::idle_cursor(self.idle_progress()?).map_err(|_| EBUSY)?;
        let action = crate::m3::Action::Idle { enabled: allow_off };
        let generation = action.generation(host.load(Ordering::Acquire), firmware).map_err(|_| EOVERFLOW)?;
        let mut record = [0; crate::m3::CONTROL_BYTES];
        action.encode(&mut record).map_err(|_| EINVAL)?;
        let ring = &self.channels[2 * crate::m3::DEVICE_CONTROL + 1];
        let at = cursor as usize * record.len();
        for (i, word) in record.chunks_exact(4).enumerate() {
            ring.shared_index(at + i * 4)?.store(
                u32::from_le_bytes([word[0], word[1], word[2], word[3]]), Ordering::Relaxed);
        }
        crate::pgtable::clean_poc(ring.as_slice()[at..].as_ptr(), record.len());
        host.store(generation, Ordering::Release);
        crate::pgtable::clean_poc(self.globals.as_slice()[self.layout.idle_generation..].as_ptr(), 4);
        crate::pgtable::poc_barrier();
        let next = (cursor + 1) % RING_RECORDS;
        producer.store(next, Ordering::Release);
        crate::pgtable::clean_poc(state.as_slice()[0x20..].as_ptr(), 4);
        crate::pgtable::poc_barrier();
        Ok((next, generation))
    }

    /// Builds the root, the boot job and every record they name.
    pub(crate) fn build(graph: &Arc<GpuManagerG14V13_5>, board: &BoardV27_2) -> Result<fw::types::GpuObject<Self>> {
        let cfg = graph.cfg;
        let layout = board.layout;
        let g13 = cfg.gpu_gen == hw::GpuGen::G13;
        let pwr = &graph.dyncfg.pwr;
        let states = &pwr.perf_states;
        let id = &graph.dyncfg.id;
        // Inputs the controller below is built from, all from the DT and the ID registers. The
        // G13/G14G layout holds a 64-bit packed core mask; G14X holds the 128-bit
        // CORE_MASKS_G14X value.
        let core_masks = id.core_masks.as_slice();
        let active: u32 = core_masks.iter().map(|mask| mask.count_ones()).sum();
        let wide_mask = id.core_masks_packed.iter().enumerate()
            .try_fold(0u128, |mask, (i, &word)| (i < 4).then(|| mask | (u128::from(word) << (32 * i))));
        if core_masks.is_empty() || core_masks.len() != id.num_clusters as usize
            || active != id.total_active_cores
            || wide_mask.map(u128::count_ones) != Some(active)
            || (!layout.wide_core_mask && wide_mask.is_some_and(|m| m > u64::MAX as u128)) {
            return Err(EINVAL);
        }
        if (!g13 && !pwr.power_zones.is_empty()) || pwr.power_zones.len() > 5
            || pwr.max_power_mw == 0 || pwr.max_power_mw > i32::MAX as u32
            || states.last().map(|s| s.pwr_mw) != Some(pwr.max_power_mw)
            || pwr.power_sample_period == 0
            || (pwr.pwr_controller_from_dt && pwr.pwr_filter_time_constant == 0)
            || pwr.ppm_filter_time_constant_ms < pwr.power_sample_period
            || pwr.avg_power_filter_tc_ms < pwr.power_sample_period
            || pwr.avg_power_target_filter_tc == 0
            || !(2..=abi::COMMON26_HW_PERF_ROWS).contains(&states.len())
            || states.windows(2).any(|s| s[1].pwr_mw <= s[0].pwr_mw || s[1].freq_hz <= s[0].freq_hz)
            || pwr.perf_base_pstate == 0 || pwr.perf_base_pstate as usize >= states.len()
            || id.total_active_cores == 0
            || states.iter().any(|s| s.volt_mv.is_empty() || s.volt_mv.len() > abi::COMMON26_HW_PERF_LANES)
            || (!g13 && cfg.shared3_tab.len() != 16)
            || board.copy_bytes == 0 || board.sgx_size < 0xe14000 {
            return Err(EINVAL);
        }
        // Alarm sensors: the chip's fast-die selection per die, inside its sensor inventory (the
        // 13.5 fast_sensor_mask_alt; a selection outside it is refused).
        let sensors = cfg.fast_sensor_mask;
        let inventory = cfg.fast_sensor_mask_alt;
        if !g14_v27_2_abi::sensor_masks_valid(
            sensors,
            inventory,
            layout.sensor_entries,
            layout.die1_words.is_some(),
        ) {
            return Err(EINVAL);
        }
        // The SRAM voltage of each operating point and voltage lane: published by the loader
        // from the ADT on G14 (one perf-states-sram table per perf-state table, the lanes in
        // order), or derived from apple,min-sram-microvolt on G13 where the ADT has none.
        let sram_table = Self::sram_table(states.len())?;
        if !g13 && sram_table.is_none() {
            return Err(EINVAL);
        }
        let min_sram_mv = pwr.min_sram_microvolt / 1000;
        if sram_table.is_none() && min_sram_mv == 0 {
            return Err(EINVAL);
        }

        let mut alloc = graph.alloc();
        graph.event_manager.sync_initial_stamps();
        let mut boot = BootJob::new(&mut alloc, graph.event_manager.try_get_polled()?,
                                    graph.kernel_uat(), &graph.dev, cfg, layout)?;
        let kick_masks = layout.wide_core_mask.then(|| g14_v27_2_abi::g14x_kick_masks(board.id_unk18));
        if kick_masks.is_some_and(|masks| masks.contains(&0)) {
            dev_err!((*graph.dev).as_ref(), "GPU: no engines in ID register +0x18 ({:#x})\n",
                     board.id_unk18);
            return Err(EINVAL);
        }
        // The 0x60-byte root child and the eight-byte temperature generation occupy
        // consecutive, 64-byte-aligned shared suballocations.
        let extra = alloc.shared.array_empty::<u8>(0x80 + 8)?;

        // The thirteen TX descriptors and four RX rings. Keep all ring entries in ASC-uncached,
        // CPU-WC `alloc.shared`: host rewrites TX ring slots on wrap, so ASC-cached `alloc.private`
        // can serve stale entries from a prior wrap.
        let mut channels = KVec::new();
        let mut addresses = [0; 34];
        for (index, address) in addresses.iter_mut().enumerate() {
            let size = directory26::allocation(index).map_err(|_| EINVAL)?.size;
            let owner = alloc.shared.array_empty::<u8>(size)?;
            *address = owner.gpu_va().get();
            channels.push(owner, GFP_KERNEL)?;
        }
        {
            // The boot job's entry is pending at index 0 of its empty ring.
            let slot = u8::try_from(boot.event.slot()).map_err(|_| EINVAL)?;
            let entry = crate::m3::submission_entry(COMPUTE as u32, boot.queue.gpu_va().get(), 1, slot, true)
                .map_err(|_| EINVAL)?;
            let ring = channels[2 * SUBMISSION_RING + 1].as_mut_slice();
            ring[..entry.len()].copy_from_slice(&entry);
            crate::pgtable::clean_poc(ring.as_ptr(), ring.len());
        }


        let mut directory = alloc.private.array_empty::<u8>(0x4c8)?;
        let bytes = directory.as_mut_slice();
        directory26::write_channels(bytes, &addresses).map_err(|_| EINVAL)?;
        let base = &graph.initdata.runtime_pointers;

        // Hardware data: the 27.2 inline block.
        use fw::initdata::raw::HwDataBG14V27_2 as Hw;
        use crate::m3::m3_mmio_26::{write_record, RECORD_BYTES, TABLE_OFFSET};
        let mut hardware = alloc.private.array_empty::<u8>(layout.hardware_bytes)?;
        let hw = hardware.as_mut_slice();
        let mode = |slot: usize| if board.chip.writable & (1 << slot) != 0 { 2 } else { 0 };
        for slot in 0..60 {
            write_record(&mut hw[TABLE_OFFSET + RECORD_BYTES * slot..], 0, 0, 0, 0, 0, mode(slot))
                .map_err(|_| EINVAL)?;
        }
        let mut register_mappings = KVec::new();
        let mut io_va = IOVA_KERN_MMIO_RANGE.start;
        for reg in board.chip.registers {
            let physical = match reg.base {
                RegisterBaseV27_2::Physical(pa) => pa,
                RegisterBaseV27_2::Sgx(offset) => board.sgx + offset,
            };
            let Some(va_offset) = reg.install else { continue; };
            let win = g14_v27_2_abi::register_window_layout(
                physical,
                reg.size,
                reg.die_stride,
                mmu::UAT_PGMSK,
            )
            .ok_or(EINVAL)?;
            let writable = mode(reg.slot) == 2;
            let prot = if writable { mmu::PROT_FW_MMIO_RW } else { mmu::PROT_FW_MMIO_RO };
            let page_start = physical - win.subpage as u64;
            let va = match va_offset {
                0 => io_va,
                offset => IOVA_KERN_MMIO_RANGE.start + offset,
            };
            let page = graph.uat.kernel_vm().map_io(
                graph.dev.as_ref().as_ref(), va, page_start as usize, win.range_span, prot,
            )?;
            if page.translate_offset(win.subpage)? != physical
                || page.translate_offset(win.subpage + reg.size as usize - 1)?
                    != physical + u64::from(reg.size) - 1
            {
                return Err(EINVAL);
            }
            let first_iova = page.iova() + win.subpage as u64;
            register_mappings.push(page, GFP_KERNEL)?;
            if let Some(physical2) = win.second_physical {
                let va2 = va.checked_add(win.range_span as u64).ok_or(EOVERFLOW)?;
                let page2 = graph.uat.kernel_vm().map_io(
                    graph.dev.as_ref().as_ref(), va2, physical2 as usize, win.range_span, prot,
                )?;
                if page2.iova() != va2
                    || page2.translate_offset(0)? != physical2
                    || page2.translate_offset(reg.size as usize - 1)?
                        != physical2 + u64::from(reg.size) - 1
                {
                    return Err(EINVAL);
                }
                register_mappings.push(page2, GFP_KERNEL)?;
            }
            write_record(
                &mut hw[TABLE_OFFSET + RECORD_BYTES * reg.slot..],
                physical,
                first_iova,
                win.total_size,
                win.range_size,
                reg.relative,
                mode(reg.slot),
            )
            .map_err(|_| EINVAL)?;
            if va_offset == 0 {
                io_va = io_va.checked_add(win.total_span as u64).ok_or(EOVERFLOW)?;
            }
        }
        // The Fender SRAM the hardware block names (sgx_sram_ptr), in a mapping of its own,
        // apart from its register-table slot.
        if let Some((offset, size)) = layout.sram {
            if offset + size as u64 > board.sgx_size || ((offset as usize | size) & mmu::UAT_PGMSK) != 0 {
                return Err(EINVAL);
            }
            let page = graph.uat.kernel_vm().map_io(
                graph.dev.as_ref().as_ref(), io_va, (board.sgx + offset) as usize, size,
                mmu::PROT_FW_MMIO_RW,
            )?;
            if page.translate_offset(0)? != board.sgx + offset
                || page.translate_offset(size - 1)? != board.sgx + offset + size as u64 - 1 {
                return Err(EINVAL);
            }
            put64(hw, core::mem::offset_of!(Hw, sgx_sram_ptr), page.iova());
            register_mappings.push(page, GFP_KERNEL)?;
        }
        const _: () = assert!(core::mem::offset_of!(Hw, sgx_sram_ptr) == 0xfa0);
        const _: () = assert!(core::mem::offset_of!(Hw, coredump_copy_buffer_size) + 8 <= 0xfc0);
        const _: () = assert!(core::mem::offset_of!(Hw, chip_id) + 16 <= 0xfc0);
        let dump = core::mem::offset_of!(Hw, coredump_copy_buffer_size);
        put64(hw, dump, u64::from(board.copy_bytes));
        base.hwdata_b.with(|old, _| {
            for (offset, value) in [
                (0x00, old.unk_8.0), (0x08, old.unk_18.0),
                (0x10, 0x11_00000000), (0x18, 0x11_00000000),
                (0x20, 0x6f_ffff8000), (0x28, IOVA_G14_V27_2_TIMESTAMP_RANGE.start),
                (0x10cc, old.uat_ttb_base.0),
            ] {
                put64(hw, offset, value);
            }
            // T602x B1 parts run the B0 firmware configuration, as the 13.5 G14X data has it.
            let rev_id = if layout.wide_core_mask && old.gpu_rev_id == hw::GpuRevisionID::B1 as u32 {
                hw::GpuRevisionID::B0 as u32
            } else {
                old.gpu_rev_id
            };
            for (offset, value) in [(0x10d4, old.gpu_core_id), (0x10d8, rev_id),
                                    (0x10dc, id.total_active_cores), (0x10e0, old.max_pstate)] {
                put32(hw, offset, value);
            }
            let chip = core::mem::offset_of!(Hw, chip_id);
            for (i, word) in [old.chip_id, old.unk_454, old.unk_458, old.unk_45c].into_iter().enumerate() {
                put32(hw, chip + 4 * i, word);
            }
            use core::mem::offset_of;
            type Old = fw::initdata::raw::HwDataBG14V13_5;
            let shift = chip - offset_of!(Old, chip_id);
            if g13 {
                // Multi-cluster G13X carries non-zero unk_4e0/unk_534 in its 13.5 HwDataB; on
                // T8103 (G13G) both are zero.
                put64(hw, offset_of!(Old, unk_4e0) + shift, old.unk_4e0.0);
                put32(hw, offset_of!(Old, unk_534) + shift, old.unk_534);
            } else {
                // From the power sample period to the fragment count, the 27.2 block keeps the 13.5
                // HwDataB words in order, at the chip id's distance: the firmware's power sampling
                // period, the cache-flush and feature enables and the fragment count.
                for (at, value) in [
                    (offset_of!(Old, power_sample_period), old.power_sample_period),
                    (offset_of!(Old, unk_49c), old.unk_49c), (offset_of!(Old, unk_4a0), old.unk_4a0),
                    (offset_of!(Old, unk_4a4), old.unk_4a4), (offset_of!(Old, unk_4c0), old.unk_4c0),
                    (offset_of!(Old, unk_4f0), old.unk_4f0), (offset_of!(Old, unk_4f4), old.unk_4f4),
                    (offset_of!(Old, unk_504), old.unk_504), (offset_of!(Old, unk_524), old.unk_524),
                    (offset_of!(Old, unk_534), old.unk_534), (offset_of!(Old, num_frags), old.num_frags),
                ] {
                    put32(hw, at + shift, value);
                }
                put64(hw, offset_of!(Old, unk_4e0) + shift, old.unk_4e0.0);
            }
        });
        if g13 {
            // Inline words for G13 (T8103/T600x) firmware 27.2: derived from the 13.5
            // configuration and the chip's register capabilities (no CRE on G13).
            let g13_masks = g14_v27_2_abi::g13_kick_masks(board.id_unk18, board.id_clusters);
            let [ta_mask, frag_mask, comp_mask] = if g13_masks.contains(&0) {
                [3, 7, 7]
            } else {
                g13_masks
            };
            for (at, v) in [
                // Sleep/wake handler and RTKit power callback enables matching G14.
                (0xfc0, 1u32), (0xfc4, 1), (0xfd8, 1), (0xfdc, 1), (0xfe4, 1), (0xfec, 24000),
                (0xff0, 1), (0xff4, pwr.power_sample_period), (0xffc, 1), (0x1000, 1), (0x1004, 1),
                (0x1020, 0x1f), (0x1050, 1), (0x1054, 1), (0x1068, 0x31), (0x1088, 1),
                (0x10a4, id.num_frags * id.num_clusters),
                (0x2664, cfg.max_num_gps), (0x2668, ta_mask), (0x266c, frag_mask), (0x2670, comp_mask),
                (0x2684, id.total_active_cores),
                (0x268c, 1), (0x26a8, 0xe_0000),
                (0x26b0, 1), (0x26b4, 1), (0x26b8, 0), (0x26c0, 1), (0x26c4, 1),
                (0x277c, 0x1_0000), (0x2780, 0x1_0000),
            ] {
                put32(hw, at, v);
            }
            put64(hw, 0x10a8, board.chip.active_mccs.unwrap_or(1));
            let g13_core_mask = if core_masks.len() > 1 {
                wide_mask.unwrap_or(0) as u64
            } else {
                0
            };
            put64(hw, 0x267c, g13_core_mask);
            hw[0x26d0..0x2700].fill(0xff);
        } else {
            // G14G offsets, mapped to the family's block.
            let at = |offset: usize| layout.hardware_at(offset).ok_or(EINVAL);
            // Inline words the stock host producer fixes for a gpu,t8112 node without model-slow.
            // +0x277e (G14X +0x2786) enables shader-core progress monitoring so long compute
            // dispatches are not falsely flagged as stalled, matching G16 26B123 MAIN +0x277e.
            for (offset, value) in [(0xfc8usize, 0u32), (0xfd8, 1), (0xfec, 24000), (0xff0, 1),
                                    (0xffc, 1), (0x2724, 1), (0x2754, 1), (0x277e, 1),
                                    (0xfc4, 1), (0xfdc, 1), (0xfe0, 0), (0x1028, 0),
                                    (0x109c, 0), (0x1064, 0), (0x2728, 0)] {
                put32(hw, at(offset)?, value);
            }
            // Per-engine kick masks. The firmware gives an engine a kick slot only for bits set
            // here, so an engine whose mask is left zero is never scheduled. On G14G the tiler
            // takes one bit per cluster and the fragment and compute engines one bit per
            // configured core; on G14X the engine counts come from ID +0x18.
            let masks = kick_masks.unwrap_or([
                g14_v27_2_abi::engine_mask(id.num_clusters),
                g14_v27_2_abi::engine_mask(id.total_active_cores),
                g14_v27_2_abi::engine_mask(id.total_active_cores),
            ]);
            for (offset, mask) in [0x2668, 0x266c, 0x2670].into_iter().zip(masks) {
                put32(hw, at(offset)?, mask);
            }
            // Firmware-managed operating points and CRE, and event-assisted operating-point
            // completion where the family enables it.
            for offset in [0xfc0, 0x26b8] {
                put32(hw, at(offset)?, 1);
            }
            // Event-assisted operating-point completion, set only where the family sets it
            // (`Layout::assisted_completion`): the 13.5 word copied to +0x1054 (unk_4f4, 1) would
            // otherwise turn it on. Set, the firmware takes its host-assisted power-up path
            // (SGX +0x5958 and the GPC host interrupt enables), which G14X leaves off.
            put32(hw, at(0x1054)?, u32::from(layout.assisted_completion));
            for &(offset, value) in layout.hardware_words {
                put32(hw, offset, value);
            }
            // The CS and AFR operating points, for GPUs with those clock domains. The firmware
            // caps its first operating-point request at the CS table's cap: left zero, it asks
            // for none and the clusters never power up.
            if let Some(csafr) = pwr.csafr.as_ref() {
                for (table, states) in [(g14_v27_2_abi::AUX_PSTATES_CS, &csafr.perf_states_cs),
                                        (g14_v27_2_abi::AUX_PSTATES_AFR, &csafr.perf_states_afr)] {
                    put_aux_pstates(hw, at(table)?, states, csafr.min_sram_microvolt)?;
                }
            }
            // The memory caches the MCW uses: the firmware programs MCW +0x8 from this word
            // when it powers the GPU up, so a zero leaves the MCW without memory caches.
            if let Some(mask) = board.chip.active_mccs {
                put64(hw, at(0x10a8)?, mask);
            }
            // The core mask at +0x267c: G14G one cluster's 64-bit mask, G14X the 128-bit
            // CORE_MASKS_G14X value. The active core count follows it.
            match wide_mask.filter(|_| layout.wide_core_mask) {
                Some(mask) => {
                    put64(hw, 0x267c, mask as u64);
                    put64(hw, 0x2684, (mask >> 64) as u64);
                }
                None => put64(hw, 0x267c, u64::from(core_masks[0])),
            }
            put32(hw, at(0x2684)?, id.total_active_cores);
        }
        // Operating points, in the 13.5 HwDataB order the 27.2 block keeps: power above the
        // lowest state and frequency above the base state as f32 percentages, MHz, the per-lane
        // core and SRAM voltages, the chip's SRAM power coefficient per state and the identity
        // state index map.
        let top = states.len() - 1;
        if old_max_pstate(base)? as usize != top { return Err(EINVAL); }
        let baseline = states[0].pwr_mw;
        let span = crate::float::F32::from(states[top].pwr_mw - baseline);
        for (i, state) in states.iter().enumerate() {
            let percentage = crate::float::F32::from(state.pwr_mw - baseline) * crate::f32!(100.0) / span;
            put32(hw, abi::COMMON26_HW_PERF_RELATIVE_A + i * 4, percentage.to_bits());
        }
        let base_idx = pwr.perf_base_pstate as usize;
        let base_hz = states[base_idx].freq_hz;
        let span = crate::float::F32::from(states[top].freq_hz - base_hz);
        for (i, state) in states.iter().enumerate().skip(base_idx + 1) {
            let relative = crate::float::F32::from(state.freq_hz - base_hz) * crate::f32!(100.0) / span;
            put32(hw, abi::COMMON26_HW_PERF_RELATIVE_B + 4 * i, relative.to_bits());
        }
        // Voltage lanes: one per DT voltage (one per perf-state table: T6020 has two rails),
        // the lanes past them repeating the first, as the 13.5 initdata.rs fills them.
        for (i, state) in states.iter().enumerate() {
            let rails = state.volt_mv.as_slice();
            let sram = |rail: usize| -> Result<u32> {
                let mv = rails[rail];
                match sram_table.as_ref() {
                    Some((table, tables)) if rail < *tables => {
                        let at = (rail * states.len() + i) * 8;
                        let (freq, voltage) = table.get(at..at + 8).ok_or(EINVAL)?.split_at(4);
                        let value = u32::from_le_bytes(voltage.try_into().map_err(|_| EINVAL)?);
                        if u32::from_le_bytes(freq.try_into().map_err(|_| EINVAL)?) != state.freq_hz
                            || value < mv || value == 0 {
                            return Err(EINVAL);
                        }
                        Ok(value)
                    }
                    // A rail without its own table: the 13.5 rule.
                    Some(_) if min_sram_mv == 0 => Err(EINVAL),
                    _ => Ok(mv.max(min_sram_mv)),
                }
            };
            let mhz = state.freq_hz / 1_000_000;
            put32(hw, abi::COMMON26_HW_PERF_FREQUENCY + i * 4, mhz);
            put32(hw, abi::COMMON26_HW_PERF_SCALE + i * 4, cfg.sram_k.to_bits());
            let sram_lanes = if g13 && sram_table.is_none() {
                1
            } else {
                abi::COMMON26_HW_PERF_LANES
            };
            for lane in 0..abi::COMMON26_HW_PERF_LANES {
                let rail = if lane < rails.len() { lane } else { 0 };
                let row = i * abi::COMMON26_HW_PERF_ROW_STRIDE + lane * 4;
                put32(hw, abi::COMMON26_HW_PERF_CORE_VOLTAGE + row, rails[rail]);
                if lane < sram_lanes {
                    put32(hw, abi::COMMON26_HW_PERF_SRAM_VOLTAGE + row, sram(rail)?);
                }
            }
        }
        for index in 0..abi::COMMON26_HW_PERF_ROWS {
            put32(hw, abi::COMMON26_HW_PERF_INDEX_MAP + index * 4, index as u32);
        }
        crate::pgtable::clean_poc(hw.as_ptr(), hw.len());
        put64(bytes, 0, hardware.gpu_va().get());
        channels.push(hardware, GFP_KERNEL)?;

        // The directory's other records; the last is the power controller (G14G +0x485).
        let mut owners = KVec::new();
        let mut controller = None;
        let mut compute_state = 0;
        let mut compute_record = None;
        let mut render_records = [None; 3];
        let mut render_states = [0; 2];
        let mut records = KVec::new();
        records.extend_from_slice(&layout.records, GFP_KERNEL)?;
        records.push((layout.controller_pointer, layout.controller_bytes), GFP_KERNEL)?;
        for (offset, size) in records {
            let mut owner = alloc.private.array_empty::<u8>(size)?;
            if offset == layout.controller_pointer {
                Self::controller(owner.as_mut_slice(), graph, &extra, layout)?;
            }
            let address = owner.gpu_va().get();
            put64(bytes, offset, address);
            if offset == 0x10 {
                put64(bytes, 8, address);
            }
            if offset == 0x254 { render_states[TILER] = address; }
            if offset == 0x25c { render_states[FRAGMENT] = address; }
            if offset == 0x264 {
                // The compute engine state the start and finish records name.
                compute_state = address;
            }
            if offset == layout.controller_pointer {
                controller = Some(owner);
            } else {
                if offset == 0x264 {
                    compute_record = Some(owners.len());
                }
                for (index, record) in [0x254, 0x25c, 0x26c].into_iter().enumerate() {
                    if offset == record {
                        render_records[index] = Some(owners.len());
                    }
                }
                owners.push(owner, GFP_KERNEL)?;
            }
        }
        let controller = controller.ok_or(EINVAL)?;
        let compute_record = compute_record.ok_or(EINVAL)?;
        let render_records = [render_records[0].ok_or(EINVAL)?, render_records[1].ok_or(EINVAL)?,
                              render_records[2].ok_or(EINVAL)?];
        let ids = alloc.private.array_empty::<u8>(layout.ids_bytes)?;
        put64(bytes, 0x2c8, ids.gpu_va().get());
        if layout.pb_descriptor {
            // The parameter-buffer descriptor page ([`g14_v27_2_abi::Layout::pb_descriptor`]):
            // one zeroed GPU page that the GPU reads and writes and the firmware names, at one
            // address for both.
            let page = alloc.gpu.alloc_generic::<u8>(mmu::UAT_PGSZ, mmu::UAT_PGSZ, None)?;
            let descriptor = fw::types::GpuArray::empty(page, mmu::UAT_PGSZ)?;
            crate::pgtable::clean_poc(descriptor.as_slice().as_ptr(), descriptor.len());
            for slot in [0x2d0, 0x2d8] {
                put64(bytes, slot, descriptor.gpu_va().get());
            }
            owners.push(descriptor, GFP_KERNEL)?;
        } else {
            for (slot, offset) in [(0x2d0, 0x1000), (0x2d8, 0x1300)] {
                put64(bytes, slot, ids.gpu_va().get() + offset);
            }
        }
        owners.push(ids, GFP_KERNEL)?;
        let low = base.buffer_mgr_ctl_low_mapping.as_ref().ok_or(EINVAL)?;
        let high = base.buffer_mgr_ctl_high_mapping.as_ref().ok_or(EINVAL)?;
        if low.translate_offset(0)? != high.translate_offset(0)? { return Err(EINVAL); }
        // The legacy graph zeroed this shared backing through a CPU-cached GEM mapping.
        // Both directory aliases must see those zeros before the parameter manager starts.
        let buffer_control = base.buffer_mgr_ctl.gem.vmap::<0>()?;
        crate::pgtable::clean_poc(buffer_control.addr.cast(), base.buffer_mgr_ctl.size());
        put64(bytes, 0x2e0, low.iova());
        put64(bytes, 0x2e8, high.iova());
        bytes[layout.directory_marker] = 0xff;
        // Firmware log records reach the log rings only while +0x250 is set
        // (`Layout::firmware_log`).
        if layout.firmware_log {
            put32(bytes, 0x250, 1);
        }
        let log_payloads = alloc.shared.array_empty::<u8>(
            directory26::LOG_THREADS * RING_RECORDS as usize * directory26::LOG_PAYLOAD_BYTES)?;
        put64(bytes, 0x200, log_payloads.gpu_va().get());
        crate::pgtable::clean_poc(bytes.as_ptr(), bytes.len());

        let status = alloc.shared.array_empty::<u8>(0x20)?;
        let boot_page = {
            let page = alloc.shared_ro.alloc_generic::<u8>(mmu::UAT_PGSZ, mmu::UAT_PGSZ, None)?;
            fw::types::GpuArray::empty(page, mmu::UAT_PGSZ)?
        };
        let mut globals = alloc.shared_ro.array_empty::<u8>(layout.globals_bytes)?;
        {
            let data = globals.as_mut_slice();
            let at = |offset: usize| layout.globals_at(offset).ok_or(EINVAL);
            // The 13.5 GlobalsSub unk_54/unk_56/unk_58 (0xffff on T8103 and T8112).
            for (offset, value) in [(0x58, cfg.global_unk_54), (0x5a, 0x28), (0x5c, 0xffff)] {
                let offset = at(offset)?;
                data[offset..offset + 2].copy_from_slice(&value.to_le_bytes());
            }
            put32(data, at(0x6e)?, 1);
            let ceiling = pwr.perf_max_pstate * 100;
            if g13 {
                for (at, value) in [
                    (0x30, 1u32), (0x38, 1), (0x40, 120),
                    (0x60, 0x1_0000), (0x64, 0x1_0000), (0x68, 0x3_0000),
                    (0x84, pwr.max_power_mw), (0x88, ceiling), (0x8c, ceiling), (0x98, ceiling),
                    (0x128, u32::MAX), (0x18c, cfg.shared1_a4),
                    (0x7ec, 1), (0x7f0, 1), (0x7f4, 100), (0x7f8, 100),
                    (0x990, 400_000), (0x9a4, 1), (0x9d0, 1), (0x9d8, 50),
                    (0xe08, 250), (0xe2c, 1),
                ] {
                    put32(data, at, value);
                }
                data[0xec..0x128].fill(0xff);
                base.hwdata_a.with(|a, _| {
                    put_shared2(data, GLOBALS_SHARED2, &a.hws2);
                });
            } else {
                for (offset, value) in [(0x84, pwr.max_power_mw), (0x88, ceiling), (0x8c, ceiling),
                                        (0x98, ceiling)] {
                    put32(data, at(offset)?, value);
                }
                // The shared power tables the 13.5 InitData built from the chip configuration and
                // the DT operating points (the G14 curves scale with each state's frequency and
                // voltage). Left zero, the firmware runs the upper states without them; G14X
                // keeps them in the controller's DPE peak-power configuration, below.
                if layout.globals_shared_tables {
                    base.hwdata_a.with(|a, _| {
                        put_shared1(data, GLOBALS_SHARED1, &a.hws1);
                        put_shared2(data, GLOBALS_SHARED2, &a.hws2);
                    });
                }
                // The DPE peak-power configuration the controller holds, mirrored from its
                // byte 4 on (`Layout::dpe_ppt`).
                if let Some((_, mirror)) = layout.dpe_ppt {
                    let image = Self::dpe_ppt(base)?;
                    data.get_mut(mirror + g14_v27_2_abi::DPE_PPT_SHARED1..mirror + image.len())
                        .ok_or(EINVAL)?
                        .copy_from_slice(&image[g14_v27_2_abi::DPE_PPT_SHARED1..]);
                }
                // The fabric performance-state monitor's tunables, from the chip's table.
                if let (Some(at), Some(table)) = (layout.fwutil_tunables, cfg.global_tab) {
                    let tunables = g14_v27_2_abi::fwutil_tunables(table).ok_or(EINVAL)?;
                    data.get_mut(at..at + tunables.len()).ok_or(EINVAL)?.copy_from_slice(&tunables);
                }
            }
            // The firmware's progress checks and compute watchdog, as M3 and M4 27.2 set them.
            // Shared across G13 and G14 so G13 keeps the same 100-poll TA interval (0x99c).
            // A word without a known place in the family's Globals stays zero.
            for (offset, value) in g14_v27_2_abi::GLOBALS_PROGRESS {
                if let Some(offset) = layout.globals_at(offset) {
                    put32(data, offset, value);
                }
            }
            crate::pgtable::clean_poc(data.as_ptr(), data.len());
        }
        let mut control = alloc.shared.array_empty::<u8>(layout.control_bytes)?;
        {
            // One shared backing: 0x20 bytes of indices, followed at +0x40 by 256 cache-flush
            // requests. An empty ring still needs both VAs.
            let flush = alloc.shared.array_empty::<u8>(0x40 + 256 * 0x18)?;
            let state = flush.gpu_va().get();
            directory26::write_flush_ring(control.as_mut_slice(), layout.flush_ring, state,
                                          state + 0x40).map_err(|_| EINVAL)?;
            // Request command-handler installation during powered initialization.
            put32(control.as_mut_slice(), layout.install_request, 1);
            owners.push(flush, GFP_KERNEL)?;
        }
        // Keep one allocation of the GPU read-write range alive from boot so its first L2
        // table is present in the initial mirror; subsequent L2 tables are mirrored dynamically.
        owners.push(alloc.gpu.array_empty::<u8>(0x4000)?, GFP_KERNEL)?;
        let mut power = alloc.shared.array_empty::<u8>(g14_v27_2_abi::POWER_RECORD_BYTES)?;
        {
            let data = power.as_mut_slice();
            if g13 {
                let period = pwr.power_sample_period;
                let dt = crate::float::F32::from(period) / crate::f32!(1000.0);
                let zone = pwr.power_zones.first();
                for (at, value) in [
                    (0x0c, 0u32),
                    (0x10, pwr.avg_power_filter_tc_ms / period),
                    (0x14, (pwr.avg_power_ki_only * dt).to_bits()),
                    (0x18, pwr.avg_power_kp.to_bits()),
                    (0x1c, pwr.avg_power_min_duty_cycle),
                    (0x20, pwr.avg_power_target_filter_tc),
                    (0x24, zone.map_or(0, |z| z.target)),
                    (0x28, zone.map_or(0, |z| z.target.saturating_sub(z.target_offset))),
                    (0x2c, zone.map_or(0, |z| z.filter_tc)),
                    (0xc8, cfg.da.unk_8cc),
                    (0xcc, 8000),
                    (0xd0, cfg.da.unk_87c as u32),
                    (0xd8, pwr.fast_die0_proportional_gain.to_bits()),
                    (0xdc, (pwr.fast_die0_integral_gain * dt).to_bits()),
                    (0xf0, 9900), (0xf4, 200),
                    (0x108, crate::f32!(100.0).to_bits()), (0x10c, crate::f32!(400.0).to_bits()),
                    (0x110, 200),
                    (0x12c, pwr.max_power_mw),
                    (0x130, pwr.ppm_kp.to_bits()),
                    (0x134, (pwr.ppm_ki * dt).to_bits()),
                    (0x5e0, 1), (0x5e4, 0x1b),
                    (0x624, crate::f32!(15.0).to_bits()), (0x628, crate::f32!(5.0).to_bits()),
                    (0x62c, 32), (0x630, pwr.perf_max_pstate * 100), (0x640, 500), (0x68c, 1),
                ] {
                    put32(data, at, value);
                }
            } else {
                // Cold mirrors of the controller's power and temperature-loop values.
                let gains = base.hwdata_a.with(|a, _| (a.ppm_kp.to_bits(), a.ppm_ki_dt.to_bits()));
                for (at, value) in [(0x12c, pwr.max_power_mw), (0x130, gains.0), (0x134, gains.1)] {
                    put32(data, at, value);
                }
                // The average-power filter and the third shared power table, as the 13.5 Globals
                // carries them (built from the DT power values and the chip configuration).
                graph.initdata.globals.with(|g, _| {
                    for (at, value) in [
                        (0x10, g.avg_power_filter_tc_periods), (0x14, g.avg_power_ki_dt.to_bits()),
                        (0x18, g.avg_power_kp.to_bits()), (0x1c, g.avg_power_min_duty_cycle),
                        (0x20, g.avg_power_target_filter_tc),
                    ] {
                        put32(data, at, value);
                    }
                    put_shared3(data, POWER_SHARED3, &g.hws3);
                });
                let initial = controller.as_slice();
                for (dst, src) in [(0xc8, 0x22d4), (0xcc, 0x2280), (0xd0, 0x2284),
                                   (0xd4, 0x22cc), (0xd8, 0x22b4), (0xdc, 0x22a4)] {
                    let src = layout.controller_at(src).ok_or(EINVAL)?;
                    data[dst..dst + 4].copy_from_slice(&initial[src..src + 4]);
                }
            }
            crate::pgtable::clean_poc(data.as_ptr(), data.len());
        }

        let render_queues = [
            DmQueue::new(&mut alloc, graph.event_manager.try_get_polled()?, RENDER_GROUP, layout)?,
            DmQueue::new(&mut alloc, graph.event_manager.try_get_polled()?, RENDER_GROUP, layout)?,
        ];
        boot.encode(&boot.info(compute_state))?;
        let (page_size, page_bits, levels, descriptors) = graph.initdata.with(|r, _|
            (r.uat_page_size, r.uat_page_bits, r.uat_num_levels, r.uat_level_info));
        let root = alloc.shared_ro.alloc_generic::<Self>(mmu::UAT_PGSZ, mmu::UAT_PGSZ, None)?;
        core::mem::drop(alloc);
        let root = fw::types::GpuObject::<Self>::new_init_prealloc(root,
            |_| try_init!(Self {
                graph: graph.clone(), layout, boot, compute_state, compute_record, render_records,
                render_states,
                render_queues, channels, _owners: owners,
                _register_mappings: register_mappings, controller, _directory: directory,
                boot_page, globals, status, control, power, extra, log_payloads,
            }),
            |owners, _| {
                try_init!(fw::initdata::raw::InitDataG14V27_2 {
                    ver_info: fw::types::Array::new(core::array::from_fn(|i| (layout.firmware_word >> (16 * i)) as u16)),
                    unk_buf: owners.boot_page.gpu_pointer(),
                    unk_8: 0,
                    unk_c: 0,
                    runtime_pointers: owners._directory.gpu_pointer(),
                    globals: owners.globals.gpu_pointer(),
                    role: 0,
                    host_mapped_fw_allocations: 1,
                    uat_page_size: page_size,
                    uat_page_bits: page_bits,
                    uat_num_levels: levels,
                    uat_level_info: descriptors,
                    __pad0: Default::default(),
                    status_record: owners.status.gpu_pointer(),
                    control: owners.control.gpu_pointer(),
                    power: owners.power.gpu_pointer(),
                    extra: owners.extra.gpu_pointer(),
                })
            },
        )?;
        root.with(|r, _| crate::pgtable::clean_poc(core::ptr::from_ref(r).cast(), core::mem::size_of_val(r)));
        // Publish all initialized and zero-filled children before the coprocessor starts.
        // Cleaning only the root pointers leaves dirty CPU lines hiding their contents.
        for owner in [&root.control, &root.status, &root.boot_page, &root.extra] {
            crate::pgtable::clean_poc(owner.as_slice().as_ptr(), owner.as_slice().len());
        }
        for owner in Iterator::chain(root.channels.iter(), root._owners.iter()) {
            crate::pgtable::clean_poc(owner.as_slice().as_ptr(), owner.as_slice().len());
        }
        crate::pgtable::poc_barrier();
        Ok(root)
    }

    /// The loader's `adt-perf-states-sram` table under `/chosen/aurora-gpu-resources/sgx`
    /// (frequency and SRAM millivolts per state), if present, and how many perf-state tables it
    /// holds: the ADT carries one per voltage rail back to back (T6020: two).
    fn sram_table(states: usize) -> Result<Option<(KVec<u8>, usize)>> {
        let chosen = kernel::of::chosen().ok_or(ENODEV)?;
        let is = |name: Option<KVec<u8>>, want: &[u8]| {
            name.as_deref().is_some_and(|n| n.strip_suffix(b"\0").unwrap_or(n) == want)
        };
        for parent in chosen.children() {
            if !is(parent.get_opt_property::<KVec<u8>>(c"name")?, b"aurora-gpu-resources") { continue; }
            for child in parent.children() {
                if is(child.get_opt_property::<KVec<u8>>(c"name")?, b"sgx") {
                    let Some(table) = child.get_opt_property::<KVec<u8>>(c"adt-perf-states-sram")? else {
                        return Ok(None);
                    };
                    let row = states * 8;
                    if table.is_empty() || table.len() % row != 0
                        || table.len() / row > abi::COMMON26_HW_PERF_LANES {
                        return Err(EINVAL);
                    }
                    let tables = table.len() / row;
                    return Ok(Some((table, tables)));
                }
            }
        }
        Ok(None)
    }

    /// The DPE peak-power configuration ([`g14_v27_2_abi::DPE_PPT_BYTES`]): a zero word, then the
    /// 13.5 hardware data A's HwDataShared1, the DC-condition budgets (half of each curve-2 Imax
    /// budget, as the 13.5 G14X data fills unk_hws2) and HwDataShared2, all built from the chip
    /// configuration and the DT operating points.
    fn dpe_ppt(base: &fw::initdata::RuntimePointersG14V13_5) -> Result<KVec<u8>> {
        use g14_v27_2_abi::{dpe_dc_cond_budgets, DPE_PPT_DC_BUDGETS, DPE_PPT_SHARED1, DPE_PPT_SHARED2};
        let mut image = KVec::from_elem(0u8, g14_v27_2_abi::DPE_PPT_BYTES, GFP_KERNEL)?;
        base.hwdata_a.with(|a, _| {
            put_shared1(&mut image, DPE_PPT_SHARED1, &a.hws1);
            let budgets = dpe_dc_cond_budgets(&(*a.hws2.g14.curve2.t1)[..]);
            for (i, budget) in budgets.iter().enumerate() {
                let at = DPE_PPT_DC_BUDGETS + 2 * i;
                image[at..at + 2].copy_from_slice(&budget.to_le_bytes());
            }
            put_shared2(&mut image, DPE_PPT_SHARED2, &a.hws2);
        });
        Ok(image)
    }

    /// The power and thermal controller (directory +0x485 on G14G): the 13.5 calibrated values
    /// of the hardware data A, moved to the 27.2 layout.
    fn controller(policy: &mut [u8], graph: &GpuManagerG14V13_5, extra: &fw::types::GpuArray<u8>,
                  layout: &g14_v27_2_abi::Layout) -> Result {
        let cfg = graph.cfg;
        let (sensors, inventory) = (cfg.fast_sensor_mask, cfg.fast_sensor_mask_alt);
        if policy.len() != layout.controller_bytes {
            return Err(EINVAL);
        }
        // The controller is written in the G14G layout and moved to the family's: every word
        // the G14G writer sets lies in a run the layout maps.
        let mut g14g = KVec::from_elem(0u8, CONTROLLER_BYTES, GFP_KERNEL)?;
        Self::controller_g14g(&mut g14g, graph, extra, sensors[0], inventory[0])?;
        for run in layout.controller {
            let to = run.start + run.delta..run.end + run.delta;
            policy.get_mut(to).ok_or(EINVAL)?
                .copy_from_slice(g14g.get(run.start..run.end).ok_or(EINVAL)?);
        }
        // The DPE peak-power configuration the firmware programs the GPU's DPE from at every
        // power-up, where the family's controller holds it.
        if let Some((at, _)) = layout.dpe_ppt {
            let image = Self::dpe_ppt(&graph.initdata.runtime_pointers)?;
            policy.get_mut(at..at + image.len()).ok_or(EINVAL)?.copy_from_slice(&image);
        }
        // Per-sensor corrections from the chip's coefficient tables (13.5 unk_coef_a/unk_coef_b,
        // one row per cluster), indexed by fast-die sensor id (die 1 from 64). G13 carries no
        // per-sensor coefficient tables; on chips that do, a sensor without a coefficient refuses.
        let (coef_a, coef_b) = (cfg.unk_coef_a, cfg.unk_coef_b);
        if !coef_a.is_empty() && !coef_b.is_empty() {
            let [a1, a2, b1, b2] = layout.coefficients;
            let per_cluster = (cfg.max_num_cores as usize).next_power_of_two();
            for (at, coef) in [(a1, coef_a), (a2, coef_a), (b1, coef_b), (b2, coef_b)] {
                for sid in 0..layout.sensor_entries.min(128) {
                    if sensors[sid / 64] & (1u64 << (sid % 64)) == 0 {
                        continue;
                    }
                    let value = g14_v27_2_abi::sensor_coefficient(coef, sid, per_cluster)
                        .ok_or(EINVAL)?;
                    put32(policy, at + 4 * sid, value.to_bits());
                }
            }
        } else if cfg.gpu_gen != hw::GpuGen::G13 {
            return Err(EINVAL);
        }
        // The second die's fast-die mask, alarm mask and sensor inventory.
        if let Some([mask, alarm, present]) = layout.die1_words {
            put64(policy, mask, sensors[1]);
            put64(policy, alarm, sensors[1]);
            put64(policy, present, inventory[1]);
        }
        crate::pgtable::clean_poc(policy.as_ptr(), policy.len());
        Ok(())
    }

    /// The controller in the G14G layout: `sensors` is the fast-die sensor selection,
    /// `inventory` the chip's sensor inventory (the 13.5 fast_sensor_mask_alt).
    fn controller_g14g(policy: &mut [u8], graph: &GpuManagerG14V13_5, extra: &fw::types::GpuArray<u8>,
                       sensors: u64, inventory: u64) -> Result {
        let pwr = &graph.dyncfg.pwr;
        let cfg = graph.cfg;
        let base = &graph.initdata.runtime_pointers;
        let max_state = (pwr.perf_states.len() as u32 - 1) * 100;
        for offset in [0x222c, 0x2880] {
            put32(policy, offset, max_state);
        }
        let generation = extra.gpu_va().get() + 0x80;
        if generation & 0x3f != 0 || extra.as_slice()[0x80..] != [0; 8] {
            return Err(EINVAL);
        }
        put64(policy, 0x3b98, generation);
        // Secure metrology sensor set, and the fast-die release temperature, mask and gains.
        put64(policy, 0x3ba0, inventory);
        let (release, mask, integral, proportional) = base.hwdata_a.with(|old, _|
            (old.fast_die0_release_temp_cc, old.fast_die0_sensor_mask.0,
             old.fast_die0_ki_dt.to_bits(), old.fast_die0_kp.to_bits()));
        for (source, value, width) in [(0x2270, u64::from(release), 4), (0x2268, mask, 8),
                                       (0x2294, u64::from(integral), 4), (0x22a4, u64::from(proportional), 4)] {
            let at = abi::relocate_by_bands(abi::COMMON26_POLICY_BANDS, source).ok_or(EINVAL)?;
            policy.get_mut(at..at + width).ok_or(EINVAL)?.copy_from_slice(&value.to_le_bytes()[..width]);
        }
        // Thermal thresholds, then the SoC-hot alarm selection: the chip's values, as the 13.5
        // InitData writes them (HwDataA unk_8cc, unk_87c and unk_e24).
        for (at, value) in [(0x22d4, cfg.da.unk_8cc), (0x2284, cfg.da.unk_87c as u32),
                            (0x2f30, cfg.da.unk_e24)] {
            put32(policy, at, value);
        }
        // Controller constants the 13.5 InitData also sets (unk_880, unk_894 = 1.0, unk_e28).
        const FILTER_STAGES: u32 = 4;
        const ALARM_ENABLE: u32 = 1;
        for (at, value) in [(0x2288, FILTER_STAGES), (0x229c, crate::f32!(1.0).to_bits()),
                            (0x2f34, ALARM_ENABLE)] {
            put32(policy, at, value);
        }
        // The per-sensor coefficient tables are written by `controller`, in the family's layout.
        put64(policy, 0x2f28, sensors);
        put32(policy, 0x3ba8, 1);
        // Keep the controller's per-state table and the words that control its use
        // together, as in the power record.
        base.hwdata_a.with(|a, _| put_shared3(policy, CONTROLLER_SHARED3, &a.hws3));
        // Warm-restart operands: base operating point and wake flags.
        for (at, value) in [
            (0x9c, 1),
            (0xa0, 1),
            (0xa4, pwr.perf_base_pstate),
            (0xa8, 1),
        ] {
            put32(policy, at, value);
        }
        for (source, bits) in [
            (4, pwr.pwr_sample_period_aic_clks),
            (8, pwr.pwr_sample_period_aic_clks),
            // Two initial state sources; the current state at +0x38 belongs to the firmware.
            (0x2c, pwr.perf_base_pstate),
            (0x30, pwr.perf_base_pstate),
            (0x9f0, pwr.pwr_min_duty_cycle),
            (0xb5c, pwr.perf_integral_gain.to_bits()),
            (0xb60, pwr.perf_integral_gain2.to_bits()),
            (0xb6c, pwr.perf_proportional_gain.to_bits()),
            (0xb70, pwr.perf_proportional_gain2.to_bits()),
        ] {
            let target = abi::relocate_by_bands(abi::COMMON26_POLICY_BANDS, source).ok_or(EINVAL)?;
            policy.get_mut(target..target + 4).ok_or(EINVAL)?.copy_from_slice(&bits.to_le_bytes());
        }
        // The calibrated values of the 13.5 producer; only the layout and the peak length unit
        // differ. No power zones.
        if pwr.pwr_controller_from_dt {
            // Power controller (reason 1): populated only when the machine's DT/ADT supplied
            // the tuning parameters, so long power-off replays (deep sleep or idle-off) keep
            // the limiter calibrated without falling back to built-in coefficients.
            let pwr_fields = base.hwdata_a.with(|a, _| [
                (0x9c8, a.unk_64c),
                (0x9d4, a.pwr_filter_a_neg.to_bits()),
                (0x9dc, a.pwr_filter_a.to_bits()),
                (0x9e4, a.pwr_integral_gain.to_bits()),
                (0x9ec, a.pwr_integral_min_clamp.to_bits()),
                (0x9f0, a.max_power_1.to_bits()),
                (0x9f4, a.pwr_proportional_gain.to_bits()),
                (0x9fc, a.pwr_pstate_related_k.to_bits()),
                (0xa04, max_state),
                (0xa08, a.max_pstate_scaled_2),
                (0xa14, a.max_power_2),
            ]);
            for (at, value) in pwr_fields {
                put32(policy, at, value);
            }
        }
        let samples = pwr.ppm_filter_time_constant_ms / pwr.power_sample_period;
        let fields = base.hwdata_a.with(|a, _| [
            (0x50, 100), (0xa80, a.ppm_filter_tc_periods_x4),
            (0xa8c, a.ppm_filter_a_neg.to_bits()), (0xa94, a.ppm_filter_a.to_bits()),
            (0xa9c, a.ppm_ki_dt.to_bits()), (0xaa8, a.unk_6fc.to_bits()),
            (0xaac, a.ppm_kp.to_bits()), (0xab8, a.pwr_min_duty_cycle),
            (0xabc, a.max_pstate_scaled_4), (0xacc, a.max_power_3),
            (0xad8, samples), (0x2200, a.unk_6fc.to_bits()),
            (0xa48, max_state),
            (0xb38, a.perf_tgt_utilization), (0xb40, a.perf_boost_min_util),
            (0xb44, a.perf_boost_ce_step), (0xb48, a.perf_reset_iters),
            (0xb4c, 1), (0xb50, a.unk_774), (0xb54, a.unk_778),
            (0xb58, a.perf_filter_drop_threshold),
            (0xb5c, a.perf_filter_a_neg.to_bits()), (0xb60, a.perf_filter_a2_neg.to_bits()),
            (0xb64, a.perf_filter_a.to_bits()), (0xb68, a.perf_filter_a2.to_bits()),
            (0xb74, a.perf_integral_min_clamp.to_bits()), (0xb78, a.unk_79c.to_bits()),
            (0xb84, a.boost_state_unk_k.to_bits()), (0xb88, a.base_pstate_scaled_2),
            (0xb8c, a.max_pstate_scaled_5), (0xb90, a.base_pstate_scaled_3),
            (0xb9c, a.perf_tgt_utilization_2), (0xbd0, a.base_pstate_scaled_4),
            (0x2204, a.pwr_min_duty_cycle_2.to_bits()), (0x2208, a.max_pstate_scaled_6.to_bits()),
            (0x220c, pwr.max_freq_mhz),
            (0x22b0, a.unk_8a8.to_bits()), (0x22c0, a.pwr_min_duty_cycle_4),
            (0x22c4, a.max_pstate_scaled_8), (0x22c8, a.max_pstate_scaled_9),
            (0x2308, a.max_pstate_scaled_10),
            (0x28e8, 0), (0x28f0, a.max_power_4),
            (0x28f4, a.max_power_5), (0x28f8, a.max_power_6),
            (0x2904, a.avg_power_target_filter_a_neg.to_bits()),
            (0x2908, a.avg_power_target_filter_a.to_bits()),
            (0x29f0, a.avg_power_filter_a_neg.to_bits()),
            (0x29f8, a.avg_power_filter_a.to_bits()),
            (0x2a00, a.avg_power_ki_dt.to_bits()), (0x2a10, a.avg_power_kp.to_bits()),
            (0x2a0c, a.unk_d20.to_bits()), (0x2a1c, a.avg_power_min_duty_cycle),
            (0x2a20, a.max_pstate_scaled_12), (0x2a2c, a.max_power_7.to_bits()),
            (0x2a30, a.max_power_8),
            (0x2b80, a.unk_e10_0.gpu_se_filter_a_neg.to_bits()),
            (0x2b84, a.unk_e10_0.gpu_se_filter_1_a_neg.to_bits()),
            (0x2b88, a.unk_e10_0.gpu_se_filter_a.to_bits()),
            (0x2b8c, a.unk_e10_0.gpu_se_filter_1_a.to_bits()),
            (0x2b90, a.unk_e10_0.gpu_se_ki_dt.to_bits()),
            (0x2b94, a.unk_e10_0.gpu_se_ki_1_dt.to_bits()),
            (0x2b9c, a.unk_e10_0.unk_7c.to_bits()),
            (0x2ba0, a.unk_e10_0.gpu_se_kp.to_bits()),
            (0x2ba4, a.unk_e10_0.gpu_se_kp_1.to_bits()),
            (0x2bac, a.unk_e10_0.unk_8c), (0x2bb0, a.unk_e10_0.max_pstate_scaled_1),
            (0x2c10, a.unk_e10_0.unk_3c), (0x2c14, a.unk_e10_0.unk_38),
            (0x2c28, a.unk_e10_0.gpu_se_reset_criteria),
            (0x6ac8, 1),
        ]);
        for (at, value) in fields {
            put32(policy, at, value);
        }
        put64(policy, 0xae0, u64::from(samples) * u64::from(pwr.pwr_sample_period_aic_clks));
        Ok(())
    }
}

/// The 13.5 hardware data's highest operating-point index.
fn old_max_pstate(base: &fw::initdata::RuntimePointersG14V13_5) -> Result<u32> {
    Ok(base.hwdata_b.with(|old, _| old.max_pstate))
}

impl GpuManagerG14V13_5 {
    pub(crate) fn new_render_buffer(&self, ualloc: Arc<Mutex<alloc::DefaultAllocator>>,
        ualloc_priv: Arc<Mutex<alloc::DefaultAllocator>>) -> Result<buffer::BufferG14V13_5> {
        let mut alloc = self.alloc();
        buffer::BufferG14V13_5::new(
            self, &mut alloc, ualloc, ualloc_priv, &self.buffer_mgr,
            buffer::ParameterListPlacement::KernelGpu,
        )
    }
}
