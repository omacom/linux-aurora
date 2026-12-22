// SPDX-License-Identifier: GPL-2.0-only OR MIT
#![recursion_limit = "2048"]

//! Apple PMP driver
//!
//! The Rust owner of the PMP RTKit session. It is linked into the pmp module
//! together with the retained J713 power-vote bridge and read-only telemetry.
//!
//! Copyright (C) The Asahi Linux Contributors

use core::mem;
use core::sync::atomic::{fence, AtomicBool, AtomicI32, AtomicPtr, Ordering};

mod pmp_alloc;
mod pmp_bootargs;
mod pmp_power;
use pmp_alloc::AllocBudget;
use pmp_power::Command;

use kernel::{
    bindings,
    device::{
        self,
        Core, //
    },
    dma::{
        Coherent,
        CoherentBox,
        Device as _,
        DmaMask, //
    },
    error::to_result,
    io::{
        mem::DevresIoMem,
        Io,
        IoBackend,
        IoBase,
        IoSysMap,
        Mmio,
        MmioBackend,
        Region, //
    },
    kvec,
    module_platform_driver,
    new_condvar,
    new_mutex,
    of,
    platform,
    prelude::*,
    soc::apple::rtkit::{
        self,
        ASC_CPU_CONTROL, //
    },
    str::CString,
    sync::{
        aref::ARef,
        Arc,
        CondVar,
        CondVarTimeoutResult,
        Mutex, //
    },
    transmute::{
        AsBytes,
        FromBytes, //
    },
    types::ForeignOwnable, //
};

const PMP_MIN_MMIO_SIZE: usize = 0x80000;
const ASC_MMIO_SIZE: usize = 0x4000;
const BOOTARGS_UUID: usize = 0x204;
const BOOTARGS_UUID_MAGIC: u32 = 0x6469_7575; // "uuid"
const BOOTARGS_UUID_VERSION: u32 = 5;
const BOOTARGS_OFFSET: usize = 0x22c;
const BOOTARGS_SIZE: usize = 0x230;
const ASC_CPU_CONTROL_OFFSET: usize = 0x44;
/// The RTKit header word holding the SRAM offset of the firmware's data segment.
const SRAM_DATA_START: usize = 0x234;
/// How long the PMP's start waits for the firmware to acknowledge IOP power on by itself before
/// asking for it. On the M4 Mac mini (J773g) the 27.2 image's whole RTKit start, from its CPU
/// starting to its acknowledgment and the AP going on, takes 1.3 ms; this is 15 times that.
const PMP_SELF_ACK_MS: u32 = 20;
const PMP_ENDPOINT: u8 = pmp_power::ENDPOINT;
const OPC_GET_IOVA_TABLE: u64 = 0x10;
const OPC_MALLOC: u64 = 0x12;
const OPC_FREE: u64 = 0x14;
const OPC_SET_BUF: u64 = 0x30;
const OPC_REGISTER_IOREG: u64 = 0x32;
const OPC_SET_IOREG: u64 = 0x34;
const OPC_UPDATE_IOREG: u64 = 0x36;
const OPC_CONFIRM_IOREG: u64 = 0x37;
const OPC_ACK_MASK: u64 = 0x1;
const OPC_SHIFT: u32 = 48;
const MALLOC_SIZE_MASK: u64 = pmp_alloc::MALLOC_SIZE_MAX;
const MSG_IOVA_MASK: u64 = 0xFFFFFFFFFFFF;
const SET_IOREG_INDEX_MASK: u64 = 0xFFFF;
const PIO_VM_BASE: u64 = 0xc0000000;
const IOVA_TABLE_MAX_ENTRIES: usize = pmp_alloc::IOVA_TABLE_MAX_ENTRIES;

const fn from_fourcc(b: &[u8; 4]) -> u32 {
    b[3] as u32 | (b[2] as u32) << 8 | (b[1] as u32) << 16 | (b[0] as u32) << 24
}

/// Boot arguments set from an optional property when it is present; the
/// firmware's default for each is 0.
const OPTIONAL_BOOTARGS: [(&[u8; 4], &CStr); 5] = [
    (b"DCAP", c"apple,dram-capacity"),
    (b"DCHD", c"apple,dram-channel-disable"),
    (b"PMC_", c"apple,pmc"),
    (b"PMCX", c"apple,pmc-msg-disabled"),
    (b"CVAR", c"apple,soc-chip-variant"),
];

struct PmpAllocation {
    addr: u64,
    alloc: Coherent<[u8]>,
}

#[repr(C)]
struct IovaTableEntry {
    _host_addr: u64,
    _pio_base: u64,
    _size: u64,
}

const _: () =
    assert!(mem::size_of::<IovaTableEntry>() == 24 && mem::align_of::<IovaTableEntry>() == 8);

// SAFETY: `IovaTableEntry` is `#[repr(C)]` with three `u64` fields, so it contains
// no padding bytes and every byte representation is valid.
unsafe impl AsBytes for IovaTableEntry {}
// SAFETY: `IovaTableEntry` is `#[repr(C)]` with three `u64` fields, so any initialized
// 24-byte sequence is a valid value.
unsafe impl FromBytes for IovaTableEntry {}

/// A range of the firmware's SRAM as it was when the firmware stopped.
struct SramCopy {
    offset: usize,
    words: KVVec<u32>,
}

struct IoregEntry {
    /// Firmware's own index (word 0x48 of REGISTER_IOREG buffer), used by UPDATE_IOREG.
    firmware_id: u32,
    len: u32,
}

struct PmpState {
    iova_table: Option<Coherent<[IovaTableEntry]>>,
    allocs: KVec<PmpAllocation>,
    /// The number and total size of `allocs`.
    alloc_budget: AllocBudget,
    value_buf: Option<u64>,
    ioreg_entries: KVec<IoregEntry>,
    /// Held from a system sleep's start until its end.
    sram: Option<SramCopy>,
}

impl PmpState {
    fn new() -> Result<PmpState> {
        Ok(PmpState {
            iova_table: None,
            allocs: KVec::with_capacity(10, GFP_KERNEL)?,
            alloc_budget: AllocBudget::new(),
            value_buf: None,
            ioreg_entries: KVec::with_capacity(340, GFP_KERNEL)?,
            sram: None,
        })
    }
    fn find_alloc(&self, addr: u64) -> Option<usize> {
        // Due to how pmp manages memory, iterating in reverse will
        // usually result in us getting the right one on the first try
        for (i, e) in self.allocs.iter().enumerate().rev() {
            if e.addr == addr {
                return Some(i);
            }
        }
        None
    }
    fn get_buf(&mut self, addr: u64) -> Option<&mut Coherent<[u8]>> {
        let idx = self.find_alloc(addr)?;
        Some(&mut self.allocs[idx].alloc)
    }
}

#[pin_data]
struct PmpData {
    dev: ARef<device::Device>,
    pmp_mmio: DevresIoMem<PMP_MIN_MMIO_SIZE>,
    asc_mmio: DevresIoMem<ASC_MMIO_SIZE>,
    #[pin]
    rtkit: Mutex<Option<rtkit::RtKit<PmpData>>>,
    #[pin]
    state: Mutex<PmpState>,
    #[pin]
    power_command: Mutex<Command>,
    #[pin]
    power_reply: CondVar,
    /// The C power-vote bridge, published once and retained until reboot.
    display: AtomicPtr<bindings::apple_pmp_display>,
    /// The first failure seen before or after the bridge was published.
    display_error: AtomicI32,
    /// Immutable per-SoC firmware contract from OF match data.
    cfg: &'static PmpHwConfig,
    /// Effective SRAM backup range (DT `apple,sram-keep` override or `cfg.sram_backup`).
    sram_backup: Option<(usize, usize)>,
    /// Effective header-derived SRAM offset flag (false when DT `apple,sram-keep` overrides).
    sram_backup_data: bool,
    /// Whether `apple,pio-ranges` have already been mapped into this device's IOMMU domain.
    pio_mapped: AtomicBool,
    /// Set under `self.rtkit` while `apple_rtkit_reinit()` drains old RX callbacks.
    rtkit_draining: AtomicBool,
}

impl PmpData {
    fn new(dev: &platform::Device<Core<'_>>, cfg: &'static PmpHwConfig) -> Result<Arc<PmpData>> {
        let pmp_req = dev.io_request_by_name(c"pmp").ok_or(EINVAL)?;
        let pmp_mmio = pmp_req.iomap_sized::<PMP_MIN_MMIO_SIZE>()?.into_devres()?;
        let asc_req = dev.io_request_by_name(c"asc").ok_or(EINVAL)?;
        let asc_mmio = asc_req.iomap_sized::<ASC_MMIO_SIZE>()?.into_devres()?;
        // The SRAM range kept over a sleep: prefer the DT property (`apple,sram-keep`, where
        // the boot loader supplies the exact offset and size from ADT segment-ranges) when
        // present, otherwise fall back to the SoC's config.
        let node = dev.as_ref().fwnode().ok_or(EIO)?;
        let prop_name = c"apple,sram-keep";
        let (sram_backup, sram_backup_data) = if node.property_present(prop_name) {
            let v = node
                .property_read_array_vec::<u32>(prop_name, 2)?
                .required_by(dev.as_ref())?;
            (Some((v[0] as usize, v[1] as usize)), false)
        } else {
            (cfg.sram_backup, cfg.sram_backup_data)
        };
        Arc::pin_init(
            try_pin_init!(
                PmpData {
                    dev: dev.as_ref().into(),
                    rtkit <- new_mutex!(None),
                    state <- new_mutex!(PmpState::new()?),
                    power_command <- new_mutex!(Command::Idle),
                    power_reply <- new_condvar!(),
                    pmp_mmio,
                    asc_mmio,
                    display: AtomicPtr::new(core::ptr::null_mut()),
                    display_error: AtomicI32::new(0),
                    cfg,
                    sram_backup,
                    sram_backup_data,
                    pio_mapped: AtomicBool::new(false),
                    rtkit_draining: AtomicBool::new(false),
                }
            ),
            GFP_KERNEL,
        )
    }

    /// Build the SRAM boot-argument patch list from the device-tree node, as
    /// `probe()` does. Re-derivable on a hibernation restore (the DT is static).
    fn build_patches(&self) -> Result<KVec<(u32, u32)>> {
        let node = self.dev.fwnode().ok_or(EIO)?;
        let dvid = node
            .property_read(c"apple,dram-vendor-id")
            .required_by(&self.dev)?;
        let bdid = node.property_read(c"apple,board-id").required_by(&self.dev)?;
        let mut patches = KVec::with_capacity(9, GFP_KERNEL)?;
        patches.push((from_fourcc(b"BDID"), bdid), GFP_KERNEL)?;
        patches.push((from_fourcc(b"DVID"), dvid), GFP_KERNEL)?;
        for (tag, prop) in OPTIONAL_BOOTARGS.iter() {
            if let Some(v) = node.property_read::<u32>(prop).optional() {
                patches.push((from_fourcc(tag), v), GFP_KERNEL)?;
            }
        }
        if let Some(v) = node.property_read::<u32>(c"apple,pmc-pmgr").optional() {
            patches.push((from_fourcc(b"PMCV"), v & 1), GFP_KERNEL)?;
            patches.push((from_fourcc(b"PMCB"), (v >> 3) & 1), GFP_KERNEL)?;
        }
        Ok(patches)
    }

    /// Re-run the PMP bring-up after a hibernation restore. The boot loader
    /// cold-restarts the PMP (image resident in PMS_SRAM, ASC CPU halted), and
    /// nothing replays the probe-time sequence, so the firmware stays down:
    /// "no PMP within 20000ms" / cpufreq "PMP not running after 30s". The
    /// retained `PmpData` Arc, both `DevresIoMem` mappings and the C power-vote
    /// bridge all stay; only the volatile session and firmware are rebuilt.
    /// The decision between a halted (reinit + boot) and a live (adopt) firmware
    /// follows the ASC CPU run bit, as the NVMe ANS restore does.
    fn restore(&self) -> Result<()> {
        // Reached from a PM notifier, not the bound probe context, so access the
        // retained mappings revocably (the device is still bound during resume).
        // try_access() holds an RCU read-side lock while its guard lives: keep each
        // guard to the MMIO accesses, never across a mutex, an allocation or the
        // sleeping RTKit handshake.
        let cpu_running = {
            let asc = self.asc_mmio.try_access().ok_or(ENODEV)?;
            asc.as_view().relaxed().read(ASC_CPU_CONTROL).cpu_run() != 0
        };
        dev_dbg!(self.dev, "PMP restore: ASC CPU_RUN={}\n", cpu_running as u32);
        let rtk_raw = {
            let mut guard = self.rtkit.lock();
            let rtk = guard.as_mut().as_pin_mut().ok_or(ENODEV)?;
            if rtk.is_crashed() {
                dev_err!(self.dev, "PMP restore: session crashed, unrecoverable\n");
                return Err(EIO);
            }
            if cpu_running {
                // The firmware never stopped (an aborted hibernation, or a
                // restore failure in the boot kernel): nothing to rebuild.
                dev_dbg!(self.dev, "PMP restore: firmware still running, left as is\n");
                return Ok(());
            }
            // Reject replies from in-flight old-session RX callbacks once
            // `apple_rtkit_reinit()` stops the mailbox.
            self.rtkit_draining.store(true, Ordering::Relaxed);
            rtk.as_raw()
        };
        // Halted firmware: detach the stale session without holding `self.rtkit`,
        // since `apple_rtkit_reinit()` drains in-flight receive callbacks that
        // acquire `self.rtkit`.
        // SAFETY: `apple_pmp_restore()` holds `pmp_lock`, preventing `teardown()`
        // from calling `stop_rtkit()` and dropping `RtKit` during this restore.
        to_result(unsafe { bindings::apple_rtkit_reinit(rtk_raw) })?;
        // `apple_rtkit_reinit()` synchronously flushed the old RX workqueue and
        // restarted the mailbox for the new session before returning.
        {
            let _guard = self.rtkit.lock();
            self.rtkit_draining.store(false, Ordering::Relaxed);
        }
        // The runtime handshake on the PMP endpoint fails against the state
        // left from before the hibernation, so clear it first.
        *self.state.lock() = PmpState::new()?;
        *self.power_command.lock() = Command::Idle;
        // Re-patch the SRAM boot args (the cold-restarted firmware re-reads them).
        let patches = self.build_patches()?;
        self.patch_bootargs_revocable(&patches, self.cfg.check_bootargs_uuid)?;
        // Release the ASC CPU and drive the wake/boot handshake, as probe does.
        {
            let asc = self.asc_mmio.try_access().ok_or(ENODEV)?;
            asc.as_view()
                .relaxed()
                .update(ASC_CPU_CONTROL, |r| r.with_const_cpu_run::<1>());
        }
        self.start()?;
        dev_dbg!(self.dev, "PMP restore: firmware and endpoint back\n");
        Ok(())
    }

    fn stop_rtkit(&self) {
        // Take the handle out in its own statement so the `MutexGuard` drops
        // before `apple_rtkit_free_retaining_buffers()` drains any in-flight
        // `recv_message()` callback (avoiding deadlock on `self.rtkit`).
        let rtk = self.rtkit.lock().take();
        if let Some(mut rtk) = rtk {
            // The PMP CPU was started and stays running on retained buffers, so
            // persist retirement in built-in pmp-report before releasing the
            // mailbox RX cookie (surviving modular apple-pmp unload/reload).
            // SAFETY: built-in atomic retirement flag with release ordering.
            unsafe { bindings::apple_pmp_report_mark_retired() };
            rtk.retain_shared_buffers_on_drop();
            drop(rtk);
        }
        // Retain host-allocated DMA buffers until reboot so live firmware cannot
        // DMA into freed RAM.
        let mut state = self.state.lock();
        if let Some(table) = state.iova_table.take() {
            mem::forget(table);
        }
        let allocs = mem::take(&mut state.allocs);
        mem::forget(allocs);
    }

    fn teardown(&self, err: Error) {
        self.fail_display(err);
        // Unregister the C power/sleep bridge before freeing `RtKit` so no C
        // caller can pass a freed `*mut apple_rtkit` handle.
        // SAFETY: `apple_pmp_unregister` is idempotent and serializes against C callers.
        unsafe { bindings::apple_pmp_unregister(core::ptr::from_ref(self).cast()) };
        self.stop_rtkit();
        // Tear down telemetry children, hwmon, delayed work, and RCU readers
        // before `PmpData` drops and revokes `pmp_mmio`/`asc_mmio`.
        // SAFETY: `self.dev` is still live and `apple_pmp_telemetry_unregister` is idempotent.
        unsafe { bindings::apple_pmp_telemetry_unregister(self.dev.as_raw()) };
    }
    fn start(&self) -> Result<()> {
        let mut guard = self.rtkit.lock();
        let mut rtk = guard.as_mut().as_pin_mut().ok_or(ENODEV)?;
        // Some T8132 PMP images acknowledge IOP power on by themselves once they have reported in,
        // and answer no request for it after that (macOS 27.2; macOS sends it none). Others wait
        // to be asked. Only SoCs with `self_ack_start` wait for a self-acknowledgment first.
        if self.cfg.self_ack_start {
            rtk.as_mut().boot_or_wake(PMP_SELF_ACK_MS)?;
        } else {
            rtk.as_mut().wake()?;
        }
        rtk.start_endpoint(PMP_ENDPOINT)
    }
    fn bootargs_region(
        &self,
        pmp_mmio: &Mmio<'_, Region<PMP_MIN_MMIO_SIZE>>,
        check_uuid: bool,
    ) -> Result<(usize, usize)> {
        let io = pmp_mmio.as_view().relaxed();
        if check_uuid {
            let magic = io.read32(BOOTARGS_UUID);
            let version = io.read32(BOOTARGS_UUID + 4);
            if magic != BOOTARGS_UUID_MAGIC || version != BOOTARGS_UUID_VERSION {
                dev_err!(
                    self.dev,
                    "no boot argument header (uuid {:#x}, version {})\n",
                    magic,
                    version
                );
                return Err(ENODEV);
            }
        }
        let offset = io.read32(BOOTARGS_OFFSET) as usize;
        let size = io.read32(BOOTARGS_SIZE) as usize;
        if !pmp_bootargs::region_valid(offset, size, io.size()) {
            return Err(EINVAL);
        }
        Ok((offset, size))
    }
    fn patch_bootargs_with_buf(
        pmp_mmio: &Mmio<'_, Region<PMP_MIN_MMIO_SIZE>>,
        offset: usize,
        arg_bytes: &mut [u8],
        patches: &[(u32, u32)],
    ) -> Result<()> {
        let io = pmp_mmio.as_view().relaxed();
        for (idx, byte) in arg_bytes.iter_mut().enumerate() {
            *byte = io.try_read8(offset + idx)?;
        }
        if !pmp_bootargs::patch(arg_bytes, patches) {
            return Err(EINVAL);
        }
        for (idx, byte) in arg_bytes.iter().enumerate() {
            io.try_write8(*byte, offset + idx)?;
        }
        Ok(())
    }
    fn patch_bootargs(
        &self,
        pmp_mmio: &Mmio<'_, Region<PMP_MIN_MMIO_SIZE>>,
        patches: &[(u32, u32)],
        check_uuid: bool,
    ) -> Result<()> {
        let (offset, size) = self.bootargs_region(pmp_mmio, check_uuid)?;
        let mut arg_bytes = kvec![0u8; size]?;
        Self::patch_bootargs_with_buf(pmp_mmio, offset, &mut arg_bytes, patches)
    }
    /// Patch SRAM boot arguments from a revocable mapping without allocating
    /// under `try_access()`'s RCU read-side critical section.
    fn patch_bootargs_revocable(
        &self,
        patches: &[(u32, u32)],
        check_uuid: bool,
    ) -> Result<()> {
        let (offset, size) = {
            let pmp = self.pmp_mmio.try_access().ok_or(ENODEV)?;
            self.bootargs_region(&pmp.as_view(), check_uuid)?
        };
        let mut arg_bytes = kvec![0u8; size]?;
        let pmp = self.pmp_mmio.try_access().ok_or(ENODEV)?;
        let view = pmp.as_view();
        if self.bootargs_region(&view, check_uuid)? != (offset, size) {
            return Err(EINVAL);
        }
        Self::patch_bootargs_with_buf(&view, offset, &mut arg_bytes, patches)
    }
    /// Unmap previously mapped PIO ranges during error rollback.
    ///
    /// # Safety
    /// `domain` must be a valid non-null IOMMU domain attached to this device,
    /// and every entry in `entries` must describe a live mapping created in it.
    unsafe fn unmap_pio_entries(domain: *mut bindings::iommu_domain, entries: &[IovaTableEntry]) {
        for entry in entries {
            // SAFETY: caller guarantees `domain` is valid and `entry` is mapped in it.
            unsafe {
                bindings::iommu_unmap(domain, entry._pio_base as usize, entry._size as usize);
            }
        }
    }
    fn get_iova_table(&self) -> Result<u64> {
        let mut state = self.state.lock();
        if state.iova_table.is_some() {
            dev_err!(self.dev, "Asked for iova table with existing buffer");
            return Err(EIO);
        }
        let node = self.dev.fwnode().ok_or(EIO)?;
        let mut pio_base = PIO_VM_BASE;
        let prop_name = c"apple,pio-ranges";
        if !node.property_present(prop_name) {
            return Ok((OPC_GET_IOVA_TABLE | OPC_ACK_MASK) << OPC_SHIFT);
        }
        let n_elems = node.property_count_elem::<u64>(prop_name)?;
        let Some(n_entries) = pmp_alloc::iova_table_entries(n_elems) else {
            dev_err!(
                self.dev,
                "Invalid apple,pio-ranges element count: {} (max {} entries)\n",
                n_elems,
                IOVA_TABLE_MAX_ENTRIES
            );
            return Err(EINVAL);
        };
        if n_entries == 0 {
            return Ok((OPC_GET_IOVA_TABLE | OPC_ACK_MASK) << OPC_SHIFT);
        }
        let ranges = node
            .property_read_array_vec::<u64>(prop_name, n_entries * 2)?
            .required_by(&self.dev)?;
        // SAFETY: `get_iova_table()` only runs from an RTKit `recv_message()`
        // callback, and `probe()` error teardown, `PmpDriver::unbind()`, and
        // `PmpDriver::drop()` call `teardown()` -> `stop_rtkit()` (which runs
        // `apple_rtkit_free_retaining_buffers()` to drain callbacks) before
        // device unbind completes.
        let bound_dev = unsafe { self.dev.as_bound() };
        let mut table = CoherentBox::<[IovaTableEntry]>::zeroed_slice(
            bound_dev,
            IOVA_TABLE_MAX_ENTRIES,
            GFP_KERNEL,
        )?;

        let already_mapped = self.pio_mapped.load(Ordering::Acquire);
        // SAFETY: `self.dev.as_raw()` is a live bound `struct device *`.
        let domain = unsafe { bindings::iommu_get_domain_for_dev(self.dev.as_raw()) };
        if domain.is_null() {
            dev_err!(self.dev, "No IOMMU domain available for PMP PIO ranges\n");
            return Err(ENODEV);
        }
        let prot = (bindings::IOMMU_READ | bindings::IOMMU_WRITE | bindings::IOMMU_MMIO) as i32;
        for i in 0..n_entries {
            let host_addr = ranges[i * 2];
            let size = ranges[i * 2 + 1];
            let next_base = pmp_alloc::pio_entry_next_base(pio_base, size);
            let iova = usize::try_from(pio_base).ok();
            let map_size = usize::try_from(size).ok();
            let (Some(next_base), Some(iova), Some(map_size)) = (next_base, iova, map_size) else {
                if !already_mapped {
                    // SAFETY: `domain` is the bound device's domain and `table[..i]`
                    // were mapped in it above.
                    unsafe { Self::unmap_pio_entries(domain, &table[..i]) };
                }
                dev_err!(
                    self.dev,
                    "Invalid PMP PIO range {}: base={:#x} size={:#x}\n",
                    i,
                    pio_base,
                    size
                );
                return Err(EINVAL);
            };
            if !already_mapped {
                // SAFETY: `domain` is non-null for the bound device and `iova`/`map_size` are checked.
                let err = unsafe {
                    bindings::iommu_map(
                        domain,
                        iova,
                        host_addr,
                        map_size,
                        prot,
                        bindings::GFP_KERNEL,
                    )
                };
                if err != 0 {
                    // SAFETY: `domain` is the bound device's domain and `table[..i]`
                    // were mapped in it above.
                    unsafe { Self::unmap_pio_entries(domain, &table[..i]) };
                    return Err(Error::from_errno(err));
                }
            }
            table[i] = IovaTableEntry {
                _host_addr: host_addr,
                _pio_base: pio_base,
                _size: size,
            };
            pio_base = next_base;
        }
        if !already_mapped {
            self.pio_mapped.store(true, Ordering::Release);
        }
        let table: Coherent<[IovaTableEntry]> = table.into();
        let msg = (OPC_GET_IOVA_TABLE | OPC_ACK_MASK) << OPC_SHIFT | table.dma_address();
        state.iova_table = Some(table);
        Ok(msg)
    }
    fn malloc(&self, size: u64) -> Result<u64> {
        // SAFETY: `malloc()` only runs from an RTKit `recv_message()` callback,
        // and `probe()` error teardown, `PmpDriver::unbind()`, and
        // `PmpDriver::drop()` call `teardown()` -> `stop_rtkit()` before device
        // unbind completes.
        let bound_dev = unsafe { self.dev.as_bound() };
        let mut state = self.state.lock();
        if !state.alloc_budget.claim(size) {
            dev_err!(
                self.dev,
                "Refusing a {} byte allocation: {} held\n",
                size,
                state.allocs.len()
            );
            return Err(ENOMEM);
        }
        let iomem = match Coherent::<u8>::zeroed_slice(bound_dev, size as usize, GFP_KERNEL) {
            Ok(iomem) => iomem,
            Err(e) => {
                state.alloc_budget.release(size);
                return Err(e);
            }
        };
        let addr = iomem.dma_address();
        let msg = (OPC_MALLOC | OPC_ACK_MASK) << OPC_SHIFT | addr;
        if let Err(e) = state.allocs.push(
            PmpAllocation {
                addr: addr,
                alloc: iomem,
            },
            GFP_KERNEL,
        ) {
            state.alloc_budget.release(size);
            return Err(e.into());
        }
        Ok(msg)
    }
    fn free(&self, addr: u64) -> Result<u64> {
        let mut state = self.state.lock();
        if let Some(idx) = state.find_alloc(addr) {
            let freed = state.allocs.swap_remove(idx);
            state.alloc_budget.release(freed.alloc.size() as u64);
        } else {
            dev_err!(
                self.dev,
                "Attempted to free memory that was not allocated {}",
                addr
            );
            return Err(EIO);
        }
        let msg = (OPC_FREE | OPC_ACK_MASK) << OPC_SHIFT;
        Ok(msg)
    }
    fn set_buf(&self, addr: u64) -> Result<u64> {
        let mut state = self.state.lock();
        if state.value_buf.is_some() {
            dev_err!(self.dev, "Setting a buffer when one exists");
            return Err(EIO);
        }
        let ptr_buf = if let Some(s) = state.get_buf(addr) {
            s
        } else {
            dev_err!(self.dev, "Unable to find buffer");
            return Err(EIO);
        };
        if ptr_buf.size() < mem::size_of::<u64>() {
            dev_err!(self.dev, "Buffer too small");
            return Err(EIO);
        }
        // SAFETY: Firmware finished writing `ptr_buf` before sending `OPC_SET_BUF`
        // and waits for our acknowledgment before reusing it; `size >= 8` is checked above.
        let ptr_bytes: [u8; 8] = unsafe { ptr_buf.as_ref() }[..8]
            .try_into()
            .map_err(|_| EIO)?;
        let ptr = u64::from_le_bytes(ptr_bytes);
        state.value_buf = Some(ptr);
        let msg = (OPC_SET_BUF | OPC_ACK_MASK) << OPC_SHIFT;
        Ok(msg)
    }
    fn register_ioreg(&self, addr: u64) -> Result<u64> {
        let mut state = self.state.lock();
        if !pmp_alloc::ioreg_fits(state.ioreg_entries.len()) {
            dev_err!(
                self.dev,
                "Refusing register {}: no index left\n",
                state.ioreg_entries.len() + 1
            );
            return Err(ENOSPC);
        }
        let msg_buf = if let Some(s) = state.get_buf(addr) {
            s
        } else {
            dev_err!(self.dev, "Unable to find buffer");
            return Err(EIO);
        };
        if msg_buf.size() < 0x44 {
            dev_err!(self.dev, "Buffer too small");
            return Err(EIO);
        }
        // SAFETY: Firmware wrote the registration descriptor into `msg_buf` before
        // sending `OPC_REGISTER_IOREG` and waits for our reply before modifying it.
        let hdr = unsafe { msg_buf.as_ref() };
        let size_bytes: [u8; 4] = hdr[0x40..0x44].try_into().map_err(|_| EIO)?;
        let mut size = u32::from_le_bytes(size_bytes);
        let id = if hdr.len() >= 0x4c {
            let id_bytes: [u8; 4] = hdr[0x48..0x4c].try_into().map_err(|_| EIO)?;
            u32::from_le_bytes(id_bytes)
        } else {
            u32::MAX
        };
        if size == 0 {
            let mut name_vec = KVec::with_capacity(0x31, GFP_KERNEL)?;
            name_vec.extend_from_slice(&hdr[0..0x30], GFP_KERNEL)?;
            name_vec.push(0, GFP_KERNEL)?;
            let name_str = CStr::from_bytes_until_nul(&name_vec).map_err(|_| EINVAL)?;
            let name_str = CString::try_from_fmt(fmt!("apple,tunable-{name_str}"))?;
            let node = self.dev.fwnode().ok_or(EIO)?;
            let Some(val_buf_addr) = state.value_buf else {
                dev_err!(self.dev, "Value buf not set");
                return Err(EIO);
            };
            let val_buf = if let Some(s) = state.get_buf(val_buf_addr) {
                s
            } else {
                dev_err!(self.dev, "Unable to find value buffer");
                return Err(EIO);
            };
            if node.property_present(&name_str) {
                let len = node.property_count_elem::<u8>(&name_str)?;
                if len > val_buf.len() {
                    // Answered as missing, which the firmware tolerates.
                    dev_warn!(
                        self.dev,
                        "property {:?} ({} bytes) does not fit the firmware buffer ({} bytes)\n",
                        name_str,
                        len,
                        val_buf.len()
                    );
                } else {
                    let len_u32 = u32::try_from(len).map_err(|_| EOVERFLOW)?;
                    let data = node
                        .property_read_array_vec::<u8>(&name_str, len)?
                        .required_by(&self.dev)?;
                    // SAFETY: Firmware waits for our reply before reading `val_buf`, and
                    // `len <= val_buf.len()` is checked above.
                    unsafe {
                        val_buf.as_mut()[0..len].copy_from_slice(&data);
                    }
                    size = len_u32;
                }
            } else {
                // Not every boot loader provides every tunable the firmware
                // asks for, and the firmware starts without them.
                dev_dbg!(self.dev, "unknown property {:?}", name_str);
            }
        }
        state.ioreg_entries.push(
            IoregEntry {
                firmware_id: id,
                len: size,
            },
            GFP_KERNEL,
        )?;
        let index = if self.cfg.register_ack_index {
            state.ioreg_entries.len() as u64
        } else {
            0
        };
        let msg =
            (OPC_REGISTER_IOREG | OPC_ACK_MASK) << OPC_SHIFT | (index << 32) | u64::from(size);
        Ok(msg)
    }
    fn set_ioreg(&self, index: u64) -> Result<u64> {
        let len = u64::from(
            self.state
                .lock()
                .ioreg_entries
                .get(index as usize)
                .ok_or(EIO)?
                .len,
        );
        let msg = (OPC_SET_IOREG | OPC_ACK_MASK) << OPC_SHIFT | len;
        Ok(msg)
    }
    fn fail_display(&self, error: Error) {
        // Publish failure before looking up either lazily registered consumer.
        // Pair with the post-registration fence below: registration cannot miss
        // the error while this path also misses the newly published provider.
        let _ = self.display_error.compare_exchange(
            0,
            error.to_errno(),
            Ordering::SeqCst,
            Ordering::SeqCst,
        );
        fence(Ordering::SeqCst);
        // SAFETY: a published telemetry provider is retained by this PMP device.
        unsafe { bindings::apple_pmp_telemetry_stop(self.dev.as_raw()) };
        *self.power_command.lock() = Command::Failed;
        self.power_reply.notify_all();
        // SAFETY: NULL is accepted, and a published bridge is never freed in this epoch.
        unsafe {
            bindings::apple_pmp_display_fail(
                self.display.load(Ordering::SeqCst),
                self.display_error.load(Ordering::SeqCst),
            )
        };
    }
    fn fail_restore(&self, error: Error) {
        self.fail_display(error);
        // SAFETY: `self.dev.as_raw()` is a live `struct device *` for the lifetime of `PmpData`.
        unsafe { bindings::apple_pmp_report_mark_crashed(self.dev.as_raw()) };
    }
    /// The handle, to wait on the firmware with the lock free: its messages take that lock.
    fn rtkit_handle(&self) -> Result<*mut bindings::apple_rtkit> {
        let mut guard = self.rtkit.lock();
        let rtk = guard.as_mut().as_pin_mut().ok_or(ENODEV)?;
        Ok(rtk.as_raw())
    }
    /// The ASC's CPU control register.
    fn asc_cpu_control(&self) -> Result<*mut kernel::ffi::c_void> {
        // SAFETY: the PM core only calls a bound device.
        let bound_dev = unsafe { self.dev.as_bound() };
        let asc_mmio = self.asc_mmio.access(bound_dev)?.as_view();
        Ok(MmioBackend::as_ptr(asc_mmio)
            .cast::<u8>()
            .wrapping_add(ASC_CPU_CONTROL_OFFSET)
            .cast())
    }
    /// The SRAM range a system sleep keeps: with [`PmpHwConfig::sram_backup_data`], the
    /// firmware's data segment, at the offset its header gives ([`SRAM_DATA_START`]) and on one
    /// of its 4 KiB pages. An image whose header names no such segment is refused.
    fn sram_range(
        &self,
        io: &Mmio<'_, Region<PMP_MIN_MMIO_SIZE>>,
    ) -> Result<Option<(usize, usize)>> {
        let Some((mut offset, size)) = self.sram_backup else {
            return Ok(None);
        };
        if self.sram_backup_data {
            let data = io.as_view().relaxed().read32(SRAM_DATA_START) as usize;
            if data == 0 || data % 0x1000 != 0 {
                dev_err!(self.dev, "firmware data segment at {:#x}\n", data);
                return Err(EINVAL);
            }
            offset = data;
        }
        if !pmp_bootargs::word_range_valid(offset, size, io.size()) {
            dev_err!(
                self.dev,
                "SRAM range {:#x}+{:#x} outside the SRAM\n",
                offset,
                size
            );
            return Err(EINVAL);
        }
        Ok(Some((offset, size)))
    }
    /// Room for what SRAM needs kept, taken first so that running out refuses a sleep cleanly.
    fn sram_alloc(&self, io: &Mmio<'_, Region<PMP_MIN_MMIO_SIZE>>) -> Result<Option<SramCopy>> {
        let Some((offset, size)) = self.sram_range(io)? else {
            return Ok(None);
        };
        let mut words = KVVec::new();
        words.resize(size / 4, 0u32, GFP_KERNEL)?;
        Ok(Some(SramCopy { offset, words }))
    }
    /// Stops the firmware for a system sleep, then keeps what its restart needs from SRAM.
    fn sleep(&self) -> Result {
        // SAFETY: the PM core only calls a bound device.
        let bound_dev = unsafe { self.dev.as_bound() };
        let pmp_mmio = self.pmp_mmio.access(bound_dev)?.as_view();
        let io = pmp_mmio.as_view().relaxed();
        let mut copy = self.sram_alloc(&pmp_mmio)?;
        let rtk = self.rtkit_handle()?;
        let control = self.asc_cpu_control()?;
        // SAFETY: the handle stays valid until unbind, which can't run during a system sleep,
        // and `control` is inside the ASC mapping held by `self`.
        if let Err(error) = to_result(unsafe { bindings::apple_rtkit_sleep_stop(rtk, control) }) {
            // SAFETY: as above.
            if to_result(unsafe { bindings::apple_rtkit_sleep_return(rtk, control) }).is_err() {
                self.fail_display(error);
            }
            return Err(error);
        }
        if let Some(copy) = copy.as_mut() {
            for (idx, word) in copy.words.iter_mut().enumerate() {
                // The range was checked against the mapping when it was allocated.
                *word = io.try_read32(copy.offset + idx * 4).unwrap_or(0);
            }
        }
        self.state.lock().sram = copy;
        Ok(())
    }
    /// For a stop at the commit: the RTKit handle, the CPU control and the SRAM copy's room,
    /// whose buffer stays where it is once moved into the state.
    fn sleep_prepare(&self, stop: &mut bindings::apple_pmp_commit_stop) -> Result {
        // SAFETY: the PM core only calls a bound device.
        let bound_dev = unsafe { self.dev.as_bound() };
        let pmp_mmio = self.pmp_mmio.access(bound_dev)?.as_view();
        let mut copy = self.sram_alloc(&pmp_mmio)?;
        stop.rtk = self.rtkit_handle()?;
        stop.control = if self.cfg.commit_cpu_down {
            self.asc_cpu_control()?
        } else {
            core::ptr::null_mut()
        };
        stop.sram = core::ptr::null_mut();
        stop.words = core::ptr::null_mut();
        stop.count = 0;
        if let Some(copy) = copy.as_mut() {
            stop.sram = MmioBackend::as_ptr(pmp_mmio)
                .cast::<u8>()
                .wrapping_add(copy.offset)
                .cast();
            stop.words = copy.words.as_mut_ptr();
            stop.count = copy.words.len();
        }
        self.state.lock().sram = copy;
        Ok(())
    }
    /// Writes SRAM back after a sleep that took its power, while the firmware is stopped.
    fn sram_restore(&self) -> Result {
        let Some(copy) = self.state.lock().sram.take() else {
            return Ok(());
        };
        // SAFETY: the PM core only calls a bound device.
        let bound_dev = unsafe { self.dev.as_bound() };
        let pmp_mmio = self.pmp_mmio.access(bound_dev)?.as_view();
        let io = pmp_mmio.as_view().relaxed();
        for (idx, word) in copy.words.iter().enumerate() {
            io.try_write32(*word, copy.offset + idx * 4)?;
        }
        // The firmware mustn't start ahead of writes still on their way.
        let _ = io.try_read32(copy.offset);
        dev_dbg!(self.dev, "SRAM restored: {} bytes\n", copy.words.len() * 4);
        Ok(())
    }
    /// Brings the firmware back after a system sleep. It keeps its endpoints and everything the
    /// host gave it, so nothing here repeats what it asked for at probe.
    fn wake(&self) -> Result {
        self.sram_restore()?;
        let rtk = self.rtkit_handle()?;
        let control = self.asc_cpu_control()?;
        // SAFETY: the handle stays valid until unbind, which can't run during a system sleep,
        // and `control` is inside the ASC mapping held by `self`.
        to_result(unsafe { bindings::apple_rtkit_sleep_return(rtk, control) })
    }
    /// CONFIRM_IOREG's value for an UPDATE_IOREG: the length of the entry the firmware names by
    /// its own index, as registered. macOS 27.2 answers so on the M4 Mac mini (J773g), 8 for each
    /// of the four entries that image updates. An index that names no registered entry, which
    /// macOS doesn't see, gets 0, the answer this driver gave before.
    fn confirm_ioreg_value(&self, id: u64) -> u64 {
        let state = self.state.lock();
        let found = state
            .ioreg_entries
            .iter()
            .find(|e| u64::from(e.firmware_id) == id)
            .map(|e| e.len);
        drop(state);
        match found {
            Some(len) => u64::from(len),
            None => {
                dev_warn!(
                    self.dev,
                    "UPDATE_IOREG {:#x} names no registered entry\n",
                    id
                );
                0
            }
        }
    }
    fn recv_message(&self, ep: u8, msg: u64) -> Result<()> {
        if ep != PMP_ENDPOINT {
            return Err(EPROTO);
        }
        if pmp_power::is_power_reply(ep, msg) {
            let mut state = self.power_command.lock();
            state.reply(msg);
            if *state == Command::Failed {
                dev_err!(
                    self.dev,
                    "Unexpected PMP device-state reply {:#018x}; power commands disabled",
                    msg
                );
                drop(state);
                self.fail_display(EPROTO);
            } else {
                self.power_reply.notify_all();
            }
            return Ok(());
        }
        let opc = (msg >> OPC_SHIFT) & 0xFF;
        let reply = match opc {
            OPC_GET_IOVA_TABLE => self.get_iova_table()?,
            OPC_MALLOC => self.malloc(msg & MALLOC_SIZE_MASK)?,
            OPC_FREE => self.free(msg & MSG_IOVA_MASK)?,
            OPC_SET_BUF => self.set_buf(msg & MSG_IOVA_MASK)?,
            OPC_REGISTER_IOREG => self.register_ioreg(msg & MSG_IOVA_MASK)?,
            OPC_SET_IOREG => self.set_ioreg(msg & SET_IOREG_INDEX_MASK)?,
            // Firmware waits for this confirmation before publishing reports.
            // Do not echo the registry index or add a generic ACK bit.
            OPC_UPDATE_IOREG => {
                let value = if self.cfg.confirm_ioreg_len {
                    self.confirm_ioreg_value(msg & SET_IOREG_INDEX_MASK)
                } else {
                    0
                };
                OPC_CONFIRM_IOREG << OPC_SHIFT | value
            }
            _ => {
                dev_err!(self.dev, "Got unknown message {}", msg);
                return Err(EIO);
            }
        };
        let mut rtk_guard = self.rtkit.lock();
        if self.rtkit_draining.load(Ordering::Relaxed) {
            return Ok(());
        }
        let rtk = rtk_guard.as_mut().as_pin_mut().ok_or(ENODEV)?;
        rtk.send_message(PMP_ENDPOINT, reply)?;
        Ok(())
    }
}

/// Send a whitelisted PMP display power vote through the serialized C bridge.
///
/// # Safety
/// `cookie` must be the live foreign `Arc<PmpData>` pointer registered via
/// `apple_pmp_display_register()`.
unsafe extern "C" fn display_send(cookie: *const kernel::ffi::c_void, word: u64) -> i32 {
    // SAFETY: the C bridge holds this Arc's foreign reference until reboot.
    let _data = unsafe { Arc::<PmpData>::borrow(cookie.cast_mut()) };
    // Use the shared, serialized PMP command path for all power consumers.
    // It validates supplier readiness and consumes the exact untagged reply.
    match word {
        // SAFETY: `apple_pmp_set_device_power()` serializes requests internally.
        0x0020f50100000000 => unsafe { bindings::apple_pmp_set_device_power(0x0f, 5, 1) },
        // SAFETY: `apple_pmp_set_device_power()` serializes requests internally.
        0x0020f80100000000 => unsafe { bindings::apple_pmp_set_device_power(0x0f, 8, 1) },
        // DISP released while its DCP has powered the display domains down.
        // SAFETY: `apple_pmp_set_device_power()` serializes requests internally.
        0x0020f80000000000 => unsafe { bindings::apple_pmp_set_device_power(0x0f, 8, 0) },
        _ => EINVAL.to_errno(),
    }
}

/// Private bridge entry: resolve typed data only after the PMP provider has bound.
///
/// # Safety
/// `raw` is a live, fully bound device with its device lock held by the caller.
#[kernel::macros::export]
unsafe extern "C" fn apple_pmp_display_bound_owner(
    raw: *mut bindings::device,
) -> *mut bindings::apple_pmp_display {
    // SAFETY: guaranteed by the C caller under the supplier device lock.
    let dev = unsafe { device::Device::<device::Normal>::from_raw(raw) };
    let ptr = dev.get_drvdata::<PmpDriver>();
    if ptr.is_null() {
        return core::ptr::null_mut();
    }
    // SAFETY: the checked PMP driver stored this pinned PmpDriver, and the
    // device lock excludes unbind for the entire read-only borrow.
    let driver = unsafe { &*ptr };
    let data = &driver.0;
    let existing = data.display.load(Ordering::Acquire);
    if !existing.is_null() {
        return existing;
    }
    let cookie = data.clone().into_foreign();
    // SAFETY: callback borrows this Arc; registration validates identity and sends nothing.
    let display = unsafe { bindings::apple_pmp_display_register(raw, cookie, Some(display_send)) };
    if display.is_null() {
        // SAFETY: registration did not take ownership of the foreign reference.
        drop(unsafe { Arc::<PmpData>::from_foreign(cookie) });
    } else {
        data.display.store(display, Ordering::SeqCst);
        let error = data.display_error.load(Ordering::SeqCst);
        if error != 0 {
            // SAFETY: the bridge is now retained and must inherit earlier failures.
            unsafe { bindings::apple_pmp_display_fail(display, error) };
        }
    }
    display
}

// SAFETY: All interior mutable fields of `PmpData` are protected by `Mutex` or
// atomics, and the retained `apple_pmp_display` pointer is synchronized by the C bridge.
unsafe impl Send for PmpData {}
// SAFETY: All interior mutable fields of `PmpData` are protected by `Mutex` or
// atomics, and the retained `apple_pmp_display` pointer is synchronized by the C bridge.
unsafe impl Sync for PmpData {}

/// Send a power request while the C bridge serializes the untagged reply stream.
/// A lost reply disables further requests until the PMP session is recreated.
///
/// # Safety
/// `data` must point to the live PmpData registered by PmpDriver.
#[export]
pub unsafe extern "C" fn apple_pmp_send_power_command(
    data: *const core::ffi::c_void,
    command: u8,
    device_id: u16,
    enabled: u32,
) -> i32 {
    // SAFETY: The C bridge serializes calls against unregister in Drop.
    let data = unsafe { &*data.cast::<PmpData>() };
    let message = pmp_power::MARKER
        | (u64::from(command) << pmp_power::SHIFT)
        | (u64::from(device_id) << 40)
        | (u64::from(enabled) << 32);
    {
        let mut state = data.power_command.lock();
        if !state.begin(command) {
            return EIO.to_errno();
        }
    }
    let sent = {
        let mut guard = data.rtkit.lock();
        if data.rtkit_draining.load(Ordering::Relaxed) {
            Err(ENODEV)
        } else {
            match guard.as_mut().as_pin_mut() {
                Some(rtk) => rtk.send_message(PMP_ENDPOINT, message),
                None => Err(ENODEV),
            }
        }
    };
    let mut state = data.power_command.lock();
    if let Err(error) = sent {
        *state = Command::Failed;
        drop(state);
        data.fail_display(error);
        return error.to_errno();
    }
    let mut remaining = kernel::time::msecs_to_jiffies(1000);
    while matches!(*state, Command::Pending(_)) {
        match data.power_reply.wait_timeout(&mut state, remaining) {
            CondVarTimeoutResult::Woken { jiffies } => remaining = jiffies,
            CondVarTimeoutResult::Timeout | CondVarTimeoutResult::Signal { .. } => {
                // A reply may have arrived while the waiter reacquired its
                // mutex. Consume it if complete; otherwise never reuse the
                // untagged stream after an ambiguous wait.
                if *state != Command::Complete {
                    *state = Command::Failed;
                    dev_err!(
                        data.dev,
                        "PMP device-power request {:#018x} did not complete",
                        message
                    );
                    drop(state);
                    data.fail_display(ETIMEDOUT);
                    return ETIMEDOUT.to_errno();
                }
            }
        }
    }
    if *state != Command::Complete {
        drop(state);
        data.fail_display(EIO);
        return EIO.to_errno();
    }
    *state = Command::Idle;
    dev_dbg!(
        data.dev,
        "PMP device={} enabled={} acknowledged",
        device_id,
        enabled
    );
    0
}

/// Stops the firmware for a system sleep.
///
/// # Safety
/// `data` must point to the live PmpData registered by PmpDriver.
#[export]
pub unsafe extern "C" fn apple_pmp_sleep(data: *const core::ffi::c_void) -> i32 {
    // SAFETY: The C bridge serializes calls against unregister in Drop.
    let data = unsafe { &*data.cast::<PmpData>() };
    match data.sleep() {
        Ok(()) => 0,
        Err(error) => error.to_errno(),
    }
}

/// Takes what the sleep's last step needs to stop the firmware with interrupts off, and the room
/// for the SRAM it keeps. Nothing is stopped here.
///
/// # Safety
/// `data` must point to the live PmpData registered by PmpDriver, and `stop` to writable memory.
#[export]
pub unsafe extern "C" fn apple_pmp_sleep_prepare(
    data: *const core::ffi::c_void,
    stop: *mut bindings::apple_pmp_commit_stop,
) -> i32 {
    // SAFETY: The C bridge serializes calls against unregister in Drop.
    let data = unsafe { &*data.cast::<PmpData>() };
    // SAFETY: The caller passes a valid pointer.
    let stop = unsafe { &mut *stop };
    match data.sleep_prepare(stop) {
        Ok(()) => 0,
        Err(error) => error.to_errno(),
    }
}

/// Brings the firmware back after a system sleep. A firmware that doesn't come back disables
/// further power commands.
///
/// # Safety
/// `data` must point to the live PmpData registered by PmpDriver.
#[export]
pub unsafe extern "C" fn apple_pmp_wake(data: *const core::ffi::c_void) -> i32 {
    // SAFETY: The C bridge serializes calls against unregister in Drop.
    let data = unsafe { &*data.cast::<PmpData>() };
    match data.wake() {
        Ok(()) => 0,
        Err(error) => {
            data.fail_display(error);
            error.to_errno()
        }
    }
}

/// Rebuild the PMP firmware session after a resume from disk (PM_POST_HIBERNATION).
/// The C power-vote bridge calls this with the retained `PmpData` pointer; the
/// bridge, the Arc and the MMIO mappings all stay — only the firmware session is
/// rebuilt. Returns 0 on success or a negative errno. A failure is logged and the
/// PMP stays down (cpufreq keeps its fallback clamp) rather than aborting resume.
///
/// # Safety
/// `data` must be the live `PmpData` pointer the bridge was registered with, and
/// the caller must serialize against unregister in `Drop`.
#[export]
pub unsafe extern "C" fn apple_pmp_restore(data: *const core::ffi::c_void) -> i32 {
    // SAFETY: `PmpDriver` retains the `Arc<PmpData>` and `pmp_lock` excludes
    // `apple_pmp_unregister()` and subsequent destruction.
    let data = unsafe { &*data.cast::<PmpData>() };
    match data.restore() {
        Ok(()) => 0,
        Err(e) => {
            data.fail_restore(e);
            dev_err!(data.dev, "PMP restore failed: {:?}\n", e);
            e.to_errno()
        }
    }
}

/// Fail closed when hibernation prerequisites (such as DART restoration) fail
/// before restarting the PMP firmware.
///
/// # Safety
/// `data` must be the live `PmpData` pointer the bridge was registered with, and
/// the caller must serialize against unregister in `Drop`.
#[export]
pub unsafe extern "C" fn apple_pmp_fail_restore(data: *const core::ffi::c_void, errno: i32) {
    // SAFETY: `PmpDriver` retains the `Arc<PmpData>` and `pmp_lock` excludes
    // `apple_pmp_unregister()` and subsequent destruction.
    let data = unsafe { &*data.cast::<PmpData>() };
    let err = if errno < 0 {
        Error::from_errno(errno)
    } else {
        EIO
    };
    data.fail_restore(err);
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
impl rtkit::Operations for PmpData {
    type Data = Arc<PmpData>;
    type Buffer = NoBuffer;

    fn recv_message(data: <Self::Data as ForeignOwnable>::Borrowed<'_>, ep: u8, msg: u64) {
        let ret = data.recv_message(ep, msg);
        if let Err(e) = ret {
            // Only the retained J713 bridge latches a message it cannot
            // handle as fatal. Other boards log it and keep power commands.
            // SAFETY: read-only board identity check.
            if unsafe { bindings::apple_pmp_display_retained_board() } {
                data.fail_display(e);
            }
            dev_err!(
                data.dev,
                "Failed to handle rtkit message (ep {:#x}, msg {:#018x}), error: {:?}",
                ep,
                msg,
                e
            );
        }
    }

    fn crashed(data: <Self::Data as ForeignOwnable>::Borrowed<'_>, _crashlog: Option<&[u8]>) {
        // SAFETY: only sets a flag, from any context.
        unsafe { bindings::apple_pmp_firmware_crashed() };
        data.fail_display(EIO);
        // SAFETY: `data.dev.as_raw()` is a live `struct device *` for the lifetime of `PmpData`.
        unsafe { bindings::apple_pmp_report_mark_crashed(data.dev.as_raw()) };
        dev_err!(data.dev, "PMP firmware crashed");
    }
}

#[allow(dead_code)]
struct PmpDriver(Arc<PmpData>);

/// Per-SoC configuration.
struct PmpHwConfig {
    /// DMA mask to set before the firmware allocates anything, or `None` to
    /// keep the default.
    dma_mask: Option<DmaMask>,
    /// Check the firmware's `uuid` header before trusting the boot argument
    /// block it points to.
    check_bootargs_uuid: bool,
    /// When the firmware needs system endpoint 7 (CoreAnalytics) started
    /// and given its buffer before it acknowledges the IOP power state.
    coreanalytics: Ep7,
    /// The range of the firmware's SRAM, as (offset, size) in bytes, that a system sleep keeps
    /// and writes back. `None` where no sleep has been traced.
    sram_backup: Option<(usize, usize)>,
    /// The range kept is the firmware's data segment: its offset comes from the firmware's
    /// header ([`SRAM_DATA_START`]), and `sram_backup` gives its size.
    sram_backup_data: bool,
    /// Wait briefly for the firmware to acknowledge IOP power on by itself before sending
    /// SET_IOP_PWR_STATE.
    self_ack_start: bool,
    /// Answer UPDATE_IOREG with the registered entry's length instead of 0.
    confirm_ioreg_len: bool,
    /// Put the entry's count in bits 47:32 of the REGISTER_IOREG acknowledgment. macOS 27.2
    /// leaves them 0 on T6030.
    register_ack_index: bool,
    /// At the commit, wait for the CPU status to show the firmware's CPU down after the idle
    /// pair. On T6030 macOS waits for nothing there: after the IOP's acknowledgment it turns
    /// the mailbox's receive off and reads the mailbox's first word once.
    commit_cpu_down: bool,
}

/// Whether a PMP firmware needs endpoint 7 to finish its RTKit boot.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Ep7 {
    /// Never started.
    No,
    /// Only on T8132 boards with a retained, qualified PMP session.
    RetainedBoard,
    /// On every board with this SoC.
    Always,
}

const HW_CFG_DEFAULT: PmpHwConfig = PmpHwConfig {
    dma_mask: None,
    check_bootargs_uuid: false,
    coreanalytics: Ep7::No,
    sram_backup: None,
    sram_backup_data: false,
    self_ack_start: false,
    confirm_ioreg_len: false,
    register_ack_index: true,
    commit_cpu_down: true,
};

/// T8140: the DART translates 42 bits and its DMA window starts at 1 TiB.
const HW_CFG_T8140: PmpHwConfig = PmpHwConfig {
    dma_mask: Some(DmaMask::new::<42>()),
    sram_backup: Some((0x3c000, 0x5c000)),
    sram_backup_data: false,
    ..HW_CFG_DEFAULT
};

/// T6041: the DART window starts at 1 TiB; the boot argument header is
/// version 5. The firmware advertises endpoint 7 and does not acknowledge
/// the IOP power state (-ETIME) until it is started and has its buffer.
const HW_CFG_T6041: PmpHwConfig = PmpHwConfig {
    dma_mask: Some(DmaMask::new::<42>()),
    check_bootargs_uuid: true,
    coreanalytics: Ep7::Always,
    // 26.6.2 firmware (J616C): __DATA at 0x500761000, 0x7d000 bytes; the 27.2 firmware has it at
    // 0x62000, so its offset comes from the SRAM header (word 0x234), as on the T8132. Kept
    // across a real sleep.
    sram_backup: Some((0x61000, 0x7d000)),
    sram_backup_data: true,
    ..HW_CFG_DEFAULT
};

/// T8142: the DART window starts at 1 TiB as on T8140. Its registry-v2
/// firmware starts endpoint 7 and takes its 8 KiB buffer before it
/// acknowledges the IOP power state.
const HW_CFG_T8142: PmpHwConfig = PmpHwConfig {
    dma_mask: Some(DmaMask::new::<42>()),
    coreanalytics: Ep7::Always,
    ..HW_CFG_DEFAULT
};

/// T6050: the DART window starts at 1 TiB (ADT dart-pmp0 vm-base) and spans
/// 64 GiB, as on T8142. Its firmware never readies endpoint 7 (-ETIME).
/// Prefer the boot loader's `apple,sram-keep`. Otherwise read the data offset
/// from the SRAM header and keep the 0x9b000 bytes reported by the 27.2 ADT
/// `segment-ranges`. This covers the older, one-page smaller segment as well.
const HW_CFG_T6050: PmpHwConfig = PmpHwConfig {
    dma_mask: Some(DmaMask::new::<42>()),
    sram_backup: Some((0, 0x9b000)),
    sram_backup_data: true,
    ..HW_CFG_DEFAULT
};

/// T8152 (M6): the PMP shares `dart-sbr` on stream 6 (42-bit DMA window via
/// `apple,dma-range`, keeping firmware-owned slot 16 untouched) and uses the
/// ASCWrap v8 post-office mailbox. Its firmware header carries the version 5
/// `uuid` boot-argument table and needs endpoint 7 (CoreAnalytics) started and
/// given its 8 KiB buffer before acknowledging IOP power on.
const HW_CFG_T8152: PmpHwConfig = PmpHwConfig {
    dma_mask: Some(DmaMask::new::<42>()),
    check_bootargs_uuid: true,
    coreanalytics: Ep7::Always,
    ..HW_CFG_DEFAULT
};

/// T8112 (M2): the sleep engine reloads `__TEXT` from DRAM at the wake, and only `__DATA`
/// (the ADT's second segment: 0x2f000+0x46000 on 26.x, 0x37000+0x44000 on 27.2 per ADT
/// `segment-ranges` and SRAM header word 0x234) has to be kept. When the boot loader supplies
/// `apple,sram-keep`, both offset and size come from the DT instead.
const HW_CFG_T8112: PmpHwConfig = PmpHwConfig {
    sram_backup: Some((0x2f000, 0x46000)),
    sram_backup_data: true,
    confirm_ioreg_len: true,
    ..HW_CFG_DEFAULT
};

/// T6020 (M2 Pro): over a sleep only `__DATA` is kept, as on T8112 and T8132: the ADT's
/// second segment on J414s (27.2), 0xa4000 bytes at offset 0x58000, its offset read from the
/// SRAM header (word 0x234). When the boot loader supplies `apple,sram-keep`, both offset and
/// size come from the DT instead. This firmware stops in suspend_late (pmp-export.c).
const HW_CFG_T6020: PmpHwConfig = PmpHwConfig {
    sram_backup: Some((0x58000, 0xa4000)),
    sram_backup_data: true,
    ..HW_CFG_DEFAULT
};

/// T8122: the sleep engine reloads `__TEXT` from DRAM at the wake, and only `__DATA`
/// (the ADT's second segment, offset 0x36000, size 0x47000) has to be kept. When the
/// boot loader supplies `apple,sram-keep`, both offset and size come from the DT instead.
const HW_CFG_T8122: PmpHwConfig = PmpHwConfig {
    sram_backup: Some((0x36000, 0x47000)),
    ..HW_CFG_DEFAULT
};

/// T8132: over a sleep only the ADT's second segment (0x68000 bytes, starting at 0x3c000 on
/// 26.6.2/25G83 and 0x3d000 on 27.2/26B123 per ADT `segment-ranges` and SRAM header word 0x234)
/// needs to be kept. When the boot loader supplies `apple,sram-keep`, both offset and size come
/// from the DT instead of this fallback.
const HW_CFG_T8132: PmpHwConfig = PmpHwConfig {
    coreanalytics: Ep7::RetainedBoard,
    sram_backup: Some((0x3c000, 0x68000)),
    sram_backup_data: true,
    self_ack_start: true,
    confirm_ioreg_len: true,
    ..HW_CFG_DEFAULT
};

/// T6030 (J516S, macOS 27.2 image 5D66805B): the DART window starts at 1 TiB (ADT dart-pmp
/// vm-base, 64 GiB), and macOS answers the firmware's allocations from it. As macOS does, the host
/// sends no SET_IOP_PWR_STATE at the start: the firmware acknowledges IOP power on by itself. It
/// answers UPDATE_IOREG with 8, the registered entry's length, and REGISTER_IOREG with the length
/// alone. The image has endpoints 1 to 4 and 0x20, no endpoint 7. Over a sleep the sleep engine
/// reloads `__TEXT`, while `PMS_SRAM` loses power, so Linux keeps and restores `__DATA` (0x66000
/// bytes starting at header word 0x234, 0x3a000 on 27.2/26B123 per ADT `segment-ranges`, unless
/// the DT supplies `apple,sram-keep`). At the commit macOS sends the idle pair, turns the
/// mailbox's receive off and goes on: no wait on the CPU status.
const HW_CFG_T6030: PmpHwConfig = PmpHwConfig {
    dma_mask: Some(DmaMask::new::<42>()),
    sram_backup: Some((0x3a000, 0x66000)),
    sram_backup_data: true,
    self_ack_start: true,
    confirm_ioreg_len: true,
    register_ack_index: false,
    commit_cpu_down: false,
    ..HW_CFG_DEFAULT
};

const HW_CFG_T6031: PmpHwConfig = PmpHwConfig {
    sram_backup: Some((0x58000, 0xa2000)),
    ..HW_CFG_T6030
};

impl Drop for PmpDriver {
    fn drop(&mut self) {
        self.0.teardown(ENODEV);
    }
}

kernel::of_device_table!(
    OF_TABLE,
    <PmpDriver as platform::Driver>::IdInfo,
    [
        (of::DeviceId::new(c"apple,t8112-pmp-v2"), &HW_CFG_T8112),
        (of::DeviceId::new(c"apple,t8122-pmp-v2"), &HW_CFG_T8122),
        (of::DeviceId::new(c"apple,t8132-pmp-v2"), &HW_CFG_T8132),
        (of::DeviceId::new(c"apple,t8140-pmp-v2"), &HW_CFG_T8140),
        (of::DeviceId::new(c"apple,t8142-pmp-v2"), &HW_CFG_T8142),
        (of::DeviceId::new(c"apple,t8152-pmp-v2"), &HW_CFG_T8152),
        (of::DeviceId::new(c"apple,t6041-pmp-v2"), &HW_CFG_T6041),
        (of::DeviceId::new(c"apple,t6050-pmp-v2"), &HW_CFG_T6050),
        (of::DeviceId::new(c"apple,t6030-pmp-v2"), &HW_CFG_T6030),
        (of::DeviceId::new(c"apple,t6031-pmp-v2"), &HW_CFG_T6031),
        (of::DeviceId::new(c"apple,t6020-pmp-v2"), &HW_CFG_T6020),
        (of::DeviceId::new(c"apple,t6000-pmp-v2"), &HW_CFG_DEFAULT),
    ]
);

impl platform::Driver for PmpDriver {
    type IdInfo = &'static PmpHwConfig;
    type Data<'bound> = PmpDriver;

    fn suppress_bind_attrs() -> bool {
        // Retained J713 power votes have no teardown path, and an unbound PMP that registered
        // with the sleep driver still runs.
        // SAFETY: read-only machine identity and device tree checks.
        unsafe { bindings::apple_pmp_keep_bound() }
    }

    fn pm_ops() -> Option<&'static bindings::dev_pm_ops> {
        // SAFETY: a static in `pmp-export.c`, never written.
        Some(unsafe { &*core::ptr::addr_of!(bindings::apple_pmp_pm_ops) })
    }

    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);

    fn probe<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        // SAFETY: read-only acquire load of built-in atomic retirement flag.
        if unsafe { bindings::apple_pmp_report_is_retired() } {
            dev_err!(
                pdev.as_ref(),
                "PMP firmware still running from earlier instance; reboot to reprobe\n"
            );
            return Err(ENODEV);
        }
        let dev: ARef<device::Device> = pdev.as_ref().into();
        let cfg = *info.ok_or(ENODEV)?;
        if let Some(mask) = cfg.dma_mask {
            // SAFETY: No DMA allocations or mappings exist for this device
            // yet.
            unsafe { pdev.dma_set_mask_and_coherent(mask)? };
        }
        let data = PmpData::new(pdev, cfg)?;
        let pmp_mmio = data.pmp_mmio.access(pdev.as_ref())?.as_view();
        let asc_mmio = data.asc_mmio.access(pdev.as_ref())?.as_view();
        // Independently detect an already-running PMP CPU from hardware before
        // touching SRAM boot arguments, even if the module was reloaded.
        if asc_mmio.relaxed().read(ASC_CPU_CONTROL).cpu_run() != 0 {
            dev_err!(dev, "PMP CPU is already running; reboot to reprobe\n");
            return Err(ENODEV);
        }
        // The firmware's own header describes what a sleep keeps; refuse an image it doesn't.
        data.sram_range(&pmp_mmio)?;
        let patches = data.build_patches()?;
        data.patch_bootargs(&pmp_mmio, &patches, cfg.check_bootargs_uuid)?;
        // EP7 is a startup dependency on every T6041 PMP, and on the
        // retained, qualified PMP session among the T8132 boards.
        let needs_coreanalytics = match cfg.coreanalytics {
            Ep7::No => false,
            Ep7::Always => true,
            // SAFETY: the predicate only reads machine compatibility.
            Ep7::RetainedBoard => unsafe { bindings::apple_pmp_telemetry_retained_board() },
        };
        let rtkit = if needs_coreanalytics {
            rtkit::RtKit::<PmpData>::new_with_coreanalytics(&dev, None, 0, data.clone())?
        } else {
            rtkit::RtKit::<PmpData>::new(&dev, None, 0, data.clone())?
        };
        data.rtkit.lock().as_mut().set(Some(rtkit));
        let start_res = (|| -> Result {
            asc_mmio
                .relaxed()
                .update(ASC_CPU_CONTROL, |r| r.with_const_cpu_run::<1>());
            data.start()?;
            // SAFETY: the PMP owner retains both Devres mappings; managed child
            // teardown and provider cleanup precede device mapping revocation.
            to_result(unsafe {
                bindings::apple_pmp_telemetry_register(
                    dev.as_raw(),
                    MmioBackend::as_ptr(pmp_mmio).cast(),
                    pmp_mmio.size(),
                    MmioBackend::as_ptr(asc_mmio).cast(),
                )
            })?;
            fence(Ordering::SeqCst);
            if data.display_error.load(Ordering::SeqCst) != 0 {
                // SAFETY: registration returned the live managed provider.
                unsafe { bindings::apple_pmp_telemetry_stop(dev.as_raw()) };
            }
            dev_info!(dev, "PMP firmware and endpoint ready");
            // SAFETY: PmpDriver retains this Arc and unregisters it before dropping it.
            let ret =
                unsafe { bindings::apple_pmp_register(dev.as_raw(), Arc::as_ptr(&data).cast()) };
            if ret != 0 {
                return Err(Error::from_errno(ret));
            }
            Ok(())
        })();
        if let Err(err) = start_res {
            data.teardown(err);
            return Err(err);
        }
        Ok(PmpDriver(data))
    }

    fn unbind<'bound>(_dev: &'bound platform::Device<Core<'_>>, this: Pin<&Self::Data<'bound>>) {
        this.0.teardown(ENODEV);
    }
}

module_platform_driver! {
    type: PmpDriver,
    name: "apple_pmp",
    description: "Apple Power Management Processor",
    license: "Dual MIT/GPL",
}
