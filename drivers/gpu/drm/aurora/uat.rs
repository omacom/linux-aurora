// SPDX-License-Identifier: GPL-2.0-only

//! 16 KiB 3-level ARM64/Apple UAT page tables, PPL V2/V3 handoff,
//! PublishedRoots L1[2] adoption, dual-ASC mirroring, and coalesced TLBI.

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use kernel::alloc::kvec::PushError;
use kernel::bindings;
use kernel::prelude::*;
use kernel::sync::{new_mutex, new_spinlock_irq, Mutex, SpinLockIrq};
use kernel::uapi;

use crate::chip::{ChipSpec, UatMode, MAX_ASIDS, PAGE_SHIFT, PAGE_SIZE};
use crate::shim::{self, ReservedRegion};

pub(crate) const PT_ENTRIES: usize = PAGE_SIZE / 8; // 2048
pub(crate) const L1_SHIFT: u32 = 36;
pub(crate) const L2_SHIFT: u32 = 25;
pub(crate) const L3_SHIFT: u32 = 14;
/// Every supported part has a 42-bit input and output address space: 64 L1 entries.
pub(crate) const UAT_OAS_BITS: u32 = 42;
pub(crate) const L1_ENTRIES: usize = 64;

/// Check a single reserved-memory extent against 16 KiB UAT page alignment and
/// the chip's output address space (`1u64 << uat_oas`), returning its exclusive end.
pub(crate) fn validate_reserved_region_oas(start: u64, size: u64, uat_oas: u32) -> Result<u64> {
    let limit = 1u64.checked_shl(uat_oas).ok_or(EINVAL)?;
    if size == 0 || (start & ((PAGE_SIZE as u64) - 1)) != 0 {
        return Err(EINVAL);
    }
    let end = start.checked_add(size).ok_or(EOVERFLOW)?;
    if end > limit {
        return Err(EINVAL);
    }
    Ok(end)
}

fn check_and_record_extent(
    ranges: &mut KVec<(u64, u64)>,
    start: u64,
    size: u64,
    uat_oas: u32,
) -> Result<bool> {
    let end = validate_reserved_region_oas(start, size, uat_oas)?;
    if ranges.iter().any(|&(s, e)| s == start && e == end) {
        kernel::pr_warn_once!(
            "drm_aurora: duplicate DT memory-region ({:#x}+{:#x}); skipping alias\n",
            start, size,
        );
        return Ok(false);
    }
    if ranges.iter().any(|&(s, e)| {
        let overlaps = start < e && s < end;
        let nested = (s <= start && end <= e) || (start <= s && e <= end);
        overlaps && !nested
    }) {
        return Err(EINVAL);
    }
    ranges.push((start, end), GFP_KERNEL)?;
    Ok(true)
}

/// Check that every reserved-memory extent fits within `1u64 << uat_oas` and no two extents
/// partially overlap. Identical `(start, size)` duplicates are accepted once, and full nested
/// containment (such as sub-regions inside an enclosing `fw-data` segment) is allowed.
#[cfg(CONFIG_KUNIT = "y")]
pub(crate) fn validate_reserved_extents(extents: &[(u64, u64)], uat_oas: u32) -> Result {
    let mut ranges = KVec::<(u64, u64)>::with_capacity(extents.len(), GFP_KERNEL)?;
    for &(start, size) in extents {
        let _ = check_and_record_extent(&mut ranges, start, size, uat_oas)?;
    }
    Ok(())
}

fn validate_dt_reserved_regions(dev: *mut bindings::device, uat_oas: u32) -> Result {
    let count = ReservedRegion::count(dev);
    if count == 0 {
        return Ok(());
    }
    let mut ranges = KVec::<(u64, u64)>::with_capacity(count, GFP_KERNEL)?;
    for idx in 0..count {
        let Some((start, size)) = ReservedRegion::bounds_at(dev, idx)? else {
            continue;
        };
        if let Err(err) = check_and_record_extent(&mut ranges, start, size, uat_oas) {
            if !dev.is_null() {
                // SAFETY: `dev` is a live platform device pointer during `Uat::new`.
                let d: &kernel::device::Device = unsafe { kernel::device::Device::from_raw(dev) };
                dev_err!(
                    d, "DT memory-region[{}] ({:#x}+{:#x}) invalid for {}-bit UAT OAS ({:?})\n",
                    idx, start, size, uat_oas, err,
                );
            }
            return Err(err);
        }
    }
    Ok(())
}

/* Exact Apple UAT PTE bitfields */
pub(crate) const PTE_VALID: u64 = 1 << 0;
pub(crate) const PTE_TABLE: u64 = 1 << 1;
pub(crate) const PTE_PAGE: u64 = 1 << 1;
pub(crate) const PTE_ADDR_MASK: u64 = 0x0000_ffff_ffff_c000;

const PTE_ATTR_CACHED: u64 = 0 << 2; // Full GPU L2 + SLC write-back caching
const PTE_ATTR_DEV: u64 = 1 << 2; // Device MMIO
const PTE_ATTR_UNCACHED: u64 = 2 << 2; // Coherent uncached shared

const PTE_AP_FW_GPU: u64 = 0 << 6;
const PTE_AP_FW: u64 = 1 << 6;
const PTE_AP_GPU: u64 = 2 << 6;

const PTE_AF: u64 = 1 << 10;
pub(crate) const PTE_NG: u64 = 1 << 11;
const PTE_PXN: u64 = 1 << 53;
const PTE_UXN: u64 = 1 << 54;
const PTE_GPU_ACCESS: u64 = 1 << 55;

/* Verified Apple UAT firmware & GPU leaf attributes */
pub(crate) const PTE_FW_MMIO_RW: u64 =
    PTE_VALID | PTE_PAGE | PTE_AP_FW | PTE_ATTR_DEV | PTE_AF | PTE_UXN | PTE_GPU_ACCESS;
pub(crate) const PTE_FW_MMIO_RO: u64 =
    PTE_VALID | PTE_PAGE | PTE_AP_FW | PTE_ATTR_DEV | PTE_AF | PTE_GPU_ACCESS;
pub(crate) const PTE_FW_CACHED_RW: u64 =
    PTE_VALID | PTE_PAGE | PTE_AP_FW | PTE_ATTR_CACHED | PTE_AF | PTE_UXN | PTE_GPU_ACCESS;
pub(crate) const PTE_FW_SHARED_RW: u64 =
    PTE_VALID | PTE_PAGE | PTE_AP_FW | PTE_ATTR_UNCACHED | PTE_AF | PTE_UXN | PTE_GPU_ACCESS;
pub(crate) const PTE_GPU_FW_SHARED_RW: u64 = PTE_VALID
    | PTE_PAGE
    | PTE_AP_FW_GPU
    | PTE_ATTR_UNCACHED
    | PTE_AF
    | PTE_PXN
    | PTE_UXN
    | PTE_GPU_ACCESS;
pub(crate) const PTE_GPU_SHARED_RW: u64 = PTE_VALID
    | PTE_PAGE
    | PTE_AP_GPU
    | PTE_ATTR_UNCACHED
    | PTE_AF
    | PTE_NG
    | PTE_UXN
    | PTE_GPU_ACCESS;
pub(crate) const PTE_GPU_SHARED_RO: u64 =
    PTE_VALID | PTE_PAGE | PTE_AP_GPU | PTE_ATTR_UNCACHED | PTE_AF | PTE_NG | PTE_GPU_ACCESS;

/// Encode a user-VM 16 KiB UAT leaf PTE with exact Apple AP/PXN/UXN + SLC cache policy.
#[inline]
pub(crate) fn encode_user_pte(phys: u64, prot: u32) -> u64 {
    let memattr = if (prot & uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_CACHED) != 0 {
        PTE_ATTR_CACHED
    } else {
        PTE_ATTR_UNCACHED
    };
    let can_read = (prot & uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_READ) != 0;
    let can_write = (prot & uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_WRITE) != 0;

    /* Apple UAT AP_GPU encoding: RW=(uxn=1,pxn=0), RO=(uxn=0,pxn=0), WO=(uxn=0,pxn=1) */
    let high = match (can_read, can_write) {
        (true, true) => PTE_UXN | PTE_GPU_ACCESS,
        (true, false) => PTE_GPU_ACCESS,
        (false, true) => PTE_PXN | PTE_GPU_ACCESS,
        (false, false) => PTE_PXN | PTE_UXN | PTE_GPU_ACCESS,
    };

    (phys & PTE_ADDR_MASK) | PTE_VALID | PTE_PAGE | PTE_AP_GPU | memattr | PTE_AF | PTE_NG | high
}

/// Convert an `AP_GPU` leaf PTE into native `AP_FW_GPU` (`AP = 0`, `PXN = read`, `UXN = write`)
/// for parts with `CHIP_F_NATIVE_GPU_PERMS` (stock `Prot::native_gpu`, pgtable.rs:444-455).
/// Firmware (`AP_FW`) and already-native (`AP_FW_GPU`) leaves are returned unchanged.
#[inline]
pub(crate) const fn to_native_gpu_pte(pte: u64) -> u64 {
    if (pte & (3 << 6)) != PTE_AP_GPU {
        return pte;
    }
    /* Native read is !PXN, native write is UXN ^ PXN. */
    let flip_write = if pte & PTE_PXN != 0 { PTE_UXN } else { 0 };
    (pte & !PTE_AP_GPU) ^ PTE_PXN ^ flip_write
}

#[inline]
pub(crate) const fn encode_fw_pte(phys: u64, attrs: u64) -> u64 {
    (phys & PTE_ADDR_MASK) | attrs
}

/* =========================================================================
 * PPL Handoff & TTBAT Hardware Layouts
 * ========================================================================= */

const PPL_MAGIC_V2: u64 = 0x4b1d_0000_0000_0002;
const PPL_MAGIC_V3: u64 = 0x4b1d_0000_0000_0003;

#[repr(C)]
pub(crate) struct TtbatEntry {
    pub(crate) ttb0: u64,
    pub(crate) ttb1: u64,
}

#[repr(C)]
struct UatFlushInfo {
    state: u64,
    addr: u64,
    size: u64,
}

#[repr(C)]
pub(crate) struct UatHandoff {
    magic_ap: u64,
    magic_fw: u64,
    lock_ap: u8,
    lock_fw: u8,
    pad0: [u8; 2],
    turn: u32,
    cur_slot: u32,
    pad1: u32,
    flush: [UatFlushInfo; MAX_ASIDS + 1],
    unk2: u8,
    pad2: [u8; 7],
    unk3: u64,
}

/* =========================================================================
 * 3-Level 16 KiB ARM64/Apple UAT Page Table (Per-VM Owned, Zero Global Lock)
 * ========================================================================= */

struct L2Entry {
    cpu: *mut u64,
    dma: u64,
    borrowed: bool,
    l3_cpu: KVec<*mut u64>,
    l3_dma: KVec<u64>,
    l3_mapped: KVec<u16>,
}

pub(crate) struct PgTable {
    dev: *mut bindings::device,
    pub(crate) l1_count: usize,
    pub(crate) l1_cpu: *mut u64,
    pub(crate) l1_dma: u64,
    pub(crate) borrowed_l1: bool,
    pub(crate) l1_is_wb: bool,
    pub(crate) clean_tables: bool,
    /// Store GPU-only leaves (`AP_GPU`) in native `AP = 0` (`PXN = read`, `UXN = write`) form.
    pub(crate) native_gpu: bool,
    /// While set (`aurora_vm_bind` enabled), counter ticks spent in leaf cleans add up in
    /// `clean_ticks`.
    pub(crate) trace_clean: bool,
    pub(crate) clean_ticks: u64,
    pub(crate) accounted: bool,
    pub(crate) pt_pages: usize,
    l2: KVec<Option<L2Entry>>,
    freed_pt: KVec<(*mut u8, u64)>,
    /// Emptied tables kept for reuse (`keep_spare`): every entry zero, cleaned, and invalidated
    /// from the TLB since they were unlinked.
    spare: KVec<(*mut u8, u64)>,
    /// The constant tables (`ConstL3`) of `MAP_ZERO` and `MAP_SCRATCH`, made on first use.
    const_l3: [Option<ConstL3>; 2],
}

/// An L3 table every entry of which is one user leaf, `MAP_ZERO`'s or `MAP_SCRATCH`'s. A sparse
/// op links it from every whole 32 MiB slot it covers (`write_const`), so that such a slot costs
/// one L2 entry instead of 2048 leaves and their cleans. Filled and cleaned once, never written
/// again, never freed before its `PgTable`. A slot that links one has a null `l3_cpu`, its
/// `l3_dma`, and 2048 mapped entries; `get_l3` gives it a table of its own, holding the same
/// leaves, before anything writes or clears part of it.
#[derive(Clone, Copy)]
struct ConstL3 {
    cpu: *mut u64,
    dma: u64,
    pte: u64,
}

/// `PgTable::const_l3` index of `MAP_ZERO`'s table.
pub(crate) const CONST_ZERO: usize = 0;
/// `PgTable::const_l3` index of `MAP_SCRATCH`'s table.
pub(crate) const CONST_SCRATCH: usize = 1;

/// Emptied tables a client VM keeps for reuse: one 1 GiB range's L3 tables, so that mapping and
/// unmapping a range again allocates, zeroes and cleans no table.
const SPARE_TABLES: usize = 32;

// SAFETY: `PgTable` is always accessed exclusively under its owning VM or kernel-PT mutex.
unsafe impl Send for PgTable {}

impl PgTable {
    pub(crate) fn new(dev: *mut bindings::device) -> Result<Self> {
        Self::new_inner(dev, false)
    }

    /// A client VM's tables: every table page is charged to the caller's memory cgroup.
    pub(crate) fn new_user(dev: *mut bindings::device) -> Result<Self> {
        Self::new_inner(dev, true)
    }

    fn new_inner(dev: *mut bindings::device, accounted: bool) -> Result<Self> {
        let l1_count = L1_ENTRIES;
        let gfp = if accounted {
            GFP_KERNEL_ACCOUNT
        } else {
            GFP_KERNEL
        };
        let mut l2 = KVec::with_capacity(l1_count, gfp)?;
        for _ in 0..l1_count {
            l2.push(None, gfp)?;
        }
        let spare = if accounted {
            KVec::with_capacity(SPARE_TABLES, gfp)?
        } else {
            KVec::new()
        };
        let (l1_cpu, l1_dma) = if accounted {
            shim::pt_alloc(dev).ok_or(ENOMEM)?
        } else {
            shim::dma_alloc(dev, PAGE_SIZE).ok_or(ENOMEM)?
        };
        shim::clean_range(l1_cpu, PAGE_SIZE);

        Ok(Self {
            dev,
            l1_count,
            l1_cpu: l1_cpu.cast::<u64>(),
            l1_dma,
            borrowed_l1: false,
            l1_is_wb: true,
            clean_tables: true,
            native_gpu: false,
            trace_clean: false,
            clean_ticks: 0,
            accounted,
            pt_pages: 1,
            l2,
            freed_pt: KVec::new(),
            spare,
            const_l3: [None; 2],
        })
    }

    /// The constant table slot `(tbl, dma)` links, if it links one.
    fn const_of(consts: &[Option<ConstL3>; 2], tbl: *mut u64, dma: u64) -> Option<ConstL3> {
        if !tbl.is_null() || dma == 0 {
            return None;
        }
        consts.iter().flatten().find(|c| c.dma == dma).copied()
    }

    /// A table page whose every entry is `pte`, written back to memory.
    fn alloc_filled_pt_page(&mut self, pte: u64) -> Result<(*mut u8, u64)> {
        let (cpu, dma) = self.alloc_pt_page()?;
        let tbl = cpu.cast::<u64>();
        for j in 0..PT_ENTRIES {
            // SAFETY: `j < PT_ENTRIES` and `tbl` is a valid L3 page.
            unsafe { core::ptr::write_volatile(tbl.add(j), pte) };
        }
        shim::clean_range(cpu, PAGE_SIZE);
        Ok((cpu, dma))
    }

    /// A zeroed table page, written back to memory: a spare one, or a new one.
    fn alloc_pt_page(&mut self) -> Result<(*mut u8, u64)> {
        let pair = match self.spare.pop() {
            Some(pair) => pair,
            None => {
                let (cpu, dma) = if self.accounted {
                    shim::pt_alloc(self.dev).ok_or(ENOMEM)?
                } else {
                    shim::dma_alloc(self.dev, PAGE_SIZE).ok_or(ENOMEM)?
                };
                if self.clean_tables {
                    shim::clean_range(cpu, PAGE_SIZE);
                }
                (cpu, dma)
            }
        };
        self.pt_pages += 1;
        Ok(pair)
    }

    /// Keep emptied tables from `freed` (`take_freed_pt`) for reuse, once the caller invalidated
    /// the TLB since they were unlinked, up to `SPARE_TABLES` on a client VM. Returns the rest,
    /// to free. Never allocates.
    pub(crate) fn keep_spare(&mut self, mut freed: KVec<(*mut u8, u64)>) -> KVec<(*mut u8, u64)> {
        if !self.accounted {
            return freed;
        }
        while self.spare.len() < SPARE_TABLES {
            let Some(pair) = freed.pop() else {
                break;
            };
            if let Err(PushError(pair)) = self.spare.push_within_capacity(pair) {
                /* Unreachable: a client VM's table reserves the room. `pair` came from
                 * `freed`, which has room for it again. */
                let _ = freed.push_within_capacity(pair);
                break;
            }
        }
        freed
    }

    /// Allocation flags for this table's bookkeeping: a client VM's is charged to the caller's
    /// memory cgroup, like its table pages.
    fn gfp(&self) -> kernel::alloc::Flags {
        if self.accounted {
            GFP_KERNEL_ACCOUNT
        } else {
            GFP_KERNEL
        }
    }

    /// The per-L2 index of its L3 tables (CPU and DMA addresses, mapped-entry counts).
    #[allow(clippy::type_complexity)]
    fn alloc_l3_index(&self) -> Result<(KVec<*mut u64>, KVec<u64>, KVec<u16>)> {
        let gfp = self.gfp();
        let mut l3_cpu = KVec::new();
        let mut l3_dma = KVec::new();
        let mut l3_mapped = KVec::new();
        l3_cpu.resize(PT_ENTRIES, core::ptr::null_mut(), gfp)?;
        l3_dma.resize(PT_ENTRIES, 0, gfp)?;
        l3_mapped.resize(PT_ENTRIES, 0, gfp)?;
        Ok((l3_cpu, l3_dma, l3_mapped))
    }

    /// Take deferred empty L3 pages to free strictly AFTER TLBI completes.
    pub(crate) fn take_freed_pt(&mut self) -> KVec<(*mut u8, u64)> {
        core::mem::take(&mut self.freed_pt)
    }

    pub(crate) fn free_pt_pages(dev: *mut bindings::device, pages: KVec<(*mut u8, u64)>) {
        for (cpu, dma) in pages {
            if !cpu.is_null() {
                shim::dma_free(dev, PAGE_SIZE, cpu, dma);
            }
        }
    }

    pub(crate) fn adopt_l1(&mut self, cpu: *mut u64, dma: u64, is_wb: bool) {
        if !self.borrowed_l1 && !self.l1_cpu.is_null() {
            shim::dma_free(self.dev, PAGE_SIZE, self.l1_cpu.cast::<u8>(), self.l1_dma);
            self.pt_pages = self.pt_pages.saturating_sub(1);
        }
        self.l1_cpu = cpu;
        self.l1_dma = dma;
        self.borrowed_l1 = true;
        self.l1_is_wb = is_wb;
    }

    pub(crate) fn adopt_l2(
        &mut self,
        idx: usize,
        cpu: *mut u64,
        dma: u64,
        migrate: bool,
    ) -> Result {
        if idx >= self.l1_count {
            return Err(EINVAL);
        }
        let (mut l3_cpu, mut l3_dma, mut l3_mapped) = self.alloc_l3_index()?;

        if let Some(old) = self.l2[idx].take() {
            if migrate && !old.cpu.is_null() && old.cpu != cpu {
                for j in 0..PT_ENTRIES {
                    // SAFETY: both `old.cpu` and `cpu` are 16 KiB L2 tables.
                    let e = unsafe { core::ptr::read_volatile(old.cpu.add(j)) };
                    if e != 0 {
                        // SAFETY: `cpu` is a valid 16 KiB L2 table.
                        unsafe { core::ptr::write_volatile(cpu.add(j), e) };
                    }
                }
            }
            l3_cpu = old.l3_cpu;
            l3_dma = old.l3_dma;
            l3_mapped = old.l3_mapped;
            if !old.borrowed && !old.cpu.is_null() && old.cpu != cpu {
                shim::dma_free(self.dev, PAGE_SIZE, old.cpu.cast::<u8>(), old.dma);
                self.pt_pages = self.pt_pages.saturating_sub(1);
            }
        }

        self.l2[idx] = Some(L2Entry {
            cpu,
            dma,
            borrowed: true,
            l3_cpu,
            l3_dma,
            l3_mapped,
        });
        shim::clean_range(cpu.cast::<u8>(), PAGE_SIZE);
        Ok(())
    }

    pub(crate) fn prealloc_l2(&mut self, idx: usize) -> Result<u64> {
        if idx >= self.l1_count {
            return Err(EINVAL);
        }
        if let Some(ref e) = self.l2[idx] {
            return Ok(e.dma);
        }
        let (l3_cpu, l3_dma, l3_mapped) = self.alloc_l3_index()?;
        let (cpu, dma) = self.alloc_pt_page()?;
        let pte = (dma & PTE_ADDR_MASK) | PTE_VALID | PTE_TABLE;
        // SAFETY: `idx < self.l1_count` and `l1_cpu` is a valid L1 table.
        unsafe { core::ptr::write_volatile(self.l1_cpu.add(idx), pte) };
        if self.clean_tables {
            // SAFETY: `l1_cpu.add(idx)` is inside the L1 page.
            shim::clean_range(unsafe { self.l1_cpu.add(idx).cast::<u8>() }, 8);
        }
        self.l2[idx] = Some(L2Entry {
            cpu: cpu.cast::<u64>(),
            dma,
            borrowed: false,
            l3_cpu,
            l3_dma,
            l3_mapped,
        });
        Ok(dma)
    }

    fn get_l3(&mut self, l1: usize, l2_idx: usize, create: bool) -> Result<*mut u64> {
        if l1 >= self.l1_count || l2_idx >= PT_ENTRIES {
            return Err(EINVAL);
        }
        if self.l2[l1].is_none() {
            if !create {
                return Ok(core::ptr::null_mut());
            }
            self.prealloc_l2(l1)?;
        }
        let entry = self.l2[l1].as_ref().ok_or(ENOMEM)?;
        if entry.l3_cpu[l2_idx].is_null() {
            if !create {
                return Ok(core::ptr::null_mut());
            }
            /* A slot that links a constant table gets its own copy, at the point of coherency
             * before it replaces the shared one. */
            let shared = Self::const_of(&self.const_l3, entry.l3_cpu[l2_idx], entry.l3_dma[l2_idx]);
            let (cpu, dma) = match shared {
                Some(c) => self.alloc_filled_pt_page(c.pte)?,
                None => self.alloc_pt_page()?,
            };
            let entry = self.l2[l1].as_mut().ok_or(ENOMEM)?;
            let pte = (dma & PTE_ADDR_MASK) | PTE_VALID | PTE_TABLE;
            // SAFETY: `l2_idx < PT_ENTRIES` and `entry.cpu` is a valid L2 page.
            unsafe { core::ptr::write_volatile(entry.cpu.add(l2_idx), pte) };
            if self.clean_tables {
                // SAFETY: inside the L2 page.
                shim::clean_range(unsafe { entry.cpu.add(l2_idx).cast::<u8>() }, 8);
            }
            entry.l3_cpu[l2_idx] = cpu.cast::<u64>();
            entry.l3_dma[l2_idx] = dma;
            entry.l3_mapped[l2_idx] = if shared.is_some() {
                PT_ENTRIES as u16
            } else {
                0
            };
        }
        Ok(self.l2[l1].as_ref().ok_or(ENOMEM)?.l3_cpu[l2_idx])
    }

    /// Allocate every L2/L3 table `[va, va + size)` needs, so that a following `write_user`
    /// over that range cannot fail. Stops with `EINTR` when a fatal signal is pending. Writes
    /// no leaf entry: on error, tables allocated so far stay linked and empty until
    /// `reclaim_empty` frees them.
    pub(crate) fn prepare(&mut self, va: u64, size: u64) -> Result {
        self.prepare_slots(va, size, true)
    }

    /// `prepare`, giving the 32 MiB slots `[va, va + size)` covers whole an L3 table only with
    /// `whole`.
    fn prepare_slots(&mut self, va: u64, size: u64, whole: bool) -> Result {
        let mask = (PAGE_SIZE as u64) - 1;
        let end = va.checked_add(size).ok_or(EINVAL)?;
        if size == 0 || (va & mask) != 0 || (size & mask) != 0 {
            return Err(EINVAL);
        }
        let slot = 1u64 << L2_SHIFT;
        let mut cur = va;
        while cur < end {
            if cur != va && shim::cond_resched_or_fatal() {
                return Err(EINTR);
            }
            let l1 = ((cur >> L1_SHIFT) as usize) & (self.l1_count - 1);
            let l2 = ((cur >> L2_SHIFT) as usize) & (PT_ENTRIES - 1);
            let start = cur & !(slot - 1);
            if whole || start < va || end - start < slot {
                self.get_l3(l1, l2, true)?;
            } else {
                self.prealloc_l2(l1)?;
            }
            cur = start + slot;
        }
        Ok(())
    }

    #[inline]
    fn store_pte(&self, pte: u64) -> u64 {
        if self.native_gpu {
            to_native_gpu_pte(pte)
        } else {
            pte
        }
    }

    /// `prepare` for a `MAP_ZERO` or `MAP_SCRATCH` op, whose every leaf is `pte` (`write_const`):
    /// constant table `kind` (made and filled on first use), the L2 tables of the range, and an
    /// L3 table of its own for each slot the range covers only in part. A whole slot needs none.
    pub(crate) fn prepare_const(&mut self, va: u64, size: u64, kind: usize, pte: u64) -> Result {
        let pte = self.store_pte(pte);
        match self.const_l3.get(kind).ok_or(EINVAL)? {
            /* One leaf per kind, for the life of the table. */
            Some(c) if c.pte != pte => return Err(EINVAL),
            Some(_) => {}
            None => {
                let (cpu, dma) = self.alloc_filled_pt_page(pte)?;
                let cpu = cpu.cast::<u64>();
                self.const_l3[kind] = Some(ConstL3 { cpu, dma, pte });
            }
        }
        self.prepare_slots(va, size, false)
    }

    /// Before a `VM_BIND` batch clears `[va, va + size)` (`clear_range`, which clears part of a
    /// slot only in a table of the slot's own): each slot the range covers only in part gets a
    /// table of its own if it links a constant table, or, with `own_empty`, if it has none (an
    /// earlier op of the batch may link one there). At most two slots; whole ones need nothing.
    pub(crate) fn prepare_clear(&mut self, va: u64, size: u64, own_empty: bool) -> Result {
        let mask = (PAGE_SIZE as u64) - 1;
        let end = va.checked_add(size).ok_or(EINVAL)?;
        if size == 0 || (va & mask) != 0 || (size & mask) != 0 {
            return Err(EINVAL);
        }
        let slot = 1u64 << L2_SHIFT;
        let first = va & !(slot - 1);
        let last = (end - 1) & !(slot - 1);
        for start in [first, last] {
            /* A whole slot needs nothing. When `last` is `first`, the second pass finds a table. */
            if start >= va && end - start >= slot {
                continue;
            }
            let l1 = ((start >> L1_SHIFT) as usize) & (self.l1_count - 1);
            let l2 = ((start >> L2_SHIFT) as usize) & (PT_ENTRIES - 1);
            let needs = match self.l2[l1].as_ref() {
                None => own_empty,
                Some(e) => {
                    e.l3_cpu[l2].is_null()
                        && (own_empty
                            || Self::const_of(&self.const_l3, e.l3_cpu[l2], e.l3_dma[l2]).is_some())
                }
            };
            if needs {
                self.get_l3(l1, l2, true)?;
            }
        }
        Ok(())
    }

    /// Write user leaf entries over `[va, va + size)`, which `prepare` has covered. `phys`
    /// gives the physical address of page `i`, asked for in increasing order. Never fails and
    /// never stops on a signal, so a range is either written completely or, if `prepare` failed,
    /// not at all.
    pub(crate) fn write_user(
        &mut self,
        va: u64,
        size: u64,
        prot: u32,
        mut phys: impl FnMut(usize) -> u64,
    ) {
        self.write_leaves(va, size, None, |i| encode_user_pte(phys(i), prot));
    }

    /// Map every page of `[va, va + size)`, which `prepare_const` covered, to the leaf of
    /// constant table `kind`: a whole slot without a table of its own links the constant table
    /// (one L2 entry), any other slot gets the leaf written into its table, as `write_user`
    /// writes it. Never fails and never stops on a signal.
    pub(crate) fn write_const(&mut self, va: u64, size: u64, kind: usize) {
        let Some(c) = self.const_l3.get(kind).copied().flatten() else {
            kernel::pr_warn_once!("drm_aurora: constant page-table write without its table\n");
            return;
        };
        self.write_leaves(va, size, Some(c), |_| c.pte);
    }

    /// Write leaf entries `pte(i)` over `[va, va + size)`, which `prepare` has covered: each L3
    /// table's run of entries at once, cleaned once without a barrier (the caller's barrier and
    /// TLB invalidation follow). With `link`, a whole slot without a table of its own links that
    /// constant table instead, its L2 entries cleaned once per L2 table. Never fails and never
    /// stops on a signal.
    fn write_leaves(
        &mut self,
        va: u64,
        size: u64,
        link: Option<ConstL3>,
        mut pte: impl FnMut(usize) -> u64,
    ) {
        let total_pages = (size / (PAGE_SIZE as u64)) as usize;
        let mut idx = 0usize;
        /* The L2 entries linked and not yet cleaned: L2 table, first and last index. */
        let mut linked: Option<(usize, usize, usize)> = None;
        while idx < total_pages {
            if idx != 0 {
                shim::cond_resched();
            }
            let cur = va + (idx as u64) * (PAGE_SIZE as u64);
            let l1 = ((cur >> L1_SHIFT) as usize) & (self.l1_count - 1);
            let l2 = ((cur >> L2_SHIFT) as usize) & (PT_ENTRIES - 1);
            let l3 = ((cur >> L3_SHIFT) as usize) & (PT_ENTRIES - 1);
            let run = (PT_ENTRIES - l3).min(total_pages - idx);
            if let (Some(c), Some(entry)) = (link, self.l2[l1].as_mut()) {
                if run == PT_ENTRIES && entry.l3_cpu[l2].is_null() {
                    if entry.l3_dma[l2] != c.dma {
                        let desc = (c.dma & PTE_ADDR_MASK) | PTE_VALID | PTE_TABLE;
                        // SAFETY: `l2 < PT_ENTRIES` and `entry.cpu` is a valid L2 page.
                        unsafe { core::ptr::write_volatile(entry.cpu.add(l2), desc) };
                        entry.l3_dma[l2] = c.dma;
                        entry.l3_mapped[l2] = PT_ENTRIES as u16;
                        linked = match linked {
                            Some((t, lo, _)) if t == l1 => Some((t, lo, l2)),
                            other => {
                                self.clean_l2_entries(other);
                                Some((l1, l2, l2))
                            }
                        };
                    }
                    idx += run;
                    continue;
                }
            }
            let tbl = match self.l2[l1].as_ref() {
                Some(entry) => entry.l3_cpu[l2],
                None => core::ptr::null_mut(),
            };
            if tbl.is_null() {
                /* `prepare` allocated every table of the range. */
                kernel::pr_warn_once!("drm_aurora: page-table write over an unprepared range\n");
                idx += run;
                continue;
            }
            let mut newly_mapped = 0u16;
            for j in 0..run {
                let pte = self.store_pte(pte(idx + j));
                // SAFETY: `l3 + j < PT_ENTRIES` and `tbl` is a valid L3 page.
                let old = unsafe { core::ptr::read_volatile(tbl.add(l3 + j)) };
                // SAFETY: `l3 + j < PT_ENTRIES` and `tbl` is a valid L3 page.
                unsafe { core::ptr::write_volatile(tbl.add(l3 + j), pte) };
                if (old & PTE_VALID) == 0 {
                    newly_mapped += 1;
                }
            }
            if let Some(ref mut entry) = self.l2[l1] {
                entry.l3_mapped[l2] = entry.l3_mapped[l2].saturating_add(newly_mapped);
            }
            if self.clean_tables {
                // SAFETY: `[l3 .. l3 + run)` lies within the L3 page.
                self.clean_leaves(unsafe { tbl.add(l3).cast::<u8>() }, run * 8);
            }
            idx += run;
        }
        self.clean_l2_entries(linked);
    }

    /// Clean L2 entries `lo..=hi` of L2 table `l1`, `(l1, lo, hi)`, without a barrier.
    fn clean_l2_entries(&self, run: Option<(usize, usize, usize)>) {
        let Some((l1, lo, hi)) = run else {
            return;
        };
        if let (true, Some(entry)) = (self.clean_tables, self.l2[l1].as_ref()) {
            // SAFETY: `lo <= hi < PT_ENTRIES`: entries `lo..=hi` lie within the L2 page.
            shim::clean_range_nodsb(unsafe { entry.cpu.add(lo).cast::<u8>() }, (hi - lo + 1) * 8);
        }
    }

    /// Clean `len` bytes of leaf entries without a barrier, adding the time to `clean_ticks`
    /// while `trace_clean` is set.
    #[inline]
    fn clean_leaves(&mut self, addr: *const u8, len: usize) {
        if !self.trace_clean {
            shim::clean_range_nodsb(addr, len);
            return;
        }
        let t0 = shim::timer_counter();
        shim::clean_range_nodsb(addr, len);
        self.clean_ticks = self
            .clean_ticks
            .wrapping_add(shim::timer_counter().wrapping_sub(t0));
    }

    /// `prepare` then `write_user` for page list `pages`.
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn map_user_pages(&mut self, va: u64, pages: &[u64], prot: u32) -> Result {
        let mask = (PAGE_SIZE as u64) - 1;
        if pages.is_empty() || pages.iter().any(|&pa| (pa & mask) != 0) {
            return Err(EINVAL);
        }
        let size = (pages.len() as u64) * (PAGE_SIZE as u64);
        self.prepare(va, size)?;
        self.write_user(va, size, prot, |i| pages[i]);
        Ok(())
    }

    /// `prepare` then `write_user` for a physically contiguous range, or for one page repeated
    /// over the whole range (`single_page`).
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn map_user_range(
        &mut self,
        va: u64,
        phys: u64,
        size: u64,
        prot: u32,
        single_page: bool,
    ) -> Result {
        if (phys & ((PAGE_SIZE as u64) - 1)) != 0 {
            return Err(EINVAL);
        }
        self.prepare(va, size)?;
        self.write_user(va, size, prot, |i| {
            if single_page {
                phys
            } else {
                phys + (i as u64) * (PAGE_SIZE as u64)
            }
        });
        Ok(())
    }

    /// `map_fw_pages` for the physically contiguous range at `phys`.
    pub(crate) fn map_fw_range(&mut self, va: u64, phys: u64, size: u64, attrs: u64) -> Result {
        let mask = (PAGE_SIZE as u64) - 1;
        if size == 0 || (va & mask) != 0 || (size & mask) != 0 {
            return Err(EINVAL);
        }
        if let Err(e) = self.prepare(va, size) {
            self.reclaim_empty(va, size);
            return Err(e);
        }
        self.write_leaves(va, size, None, |i| {
            encode_fw_pte(phys + (i as u64) * (PAGE_SIZE as u64), attrs)
        });
        shim::dsb_sy();
        Ok(())
    }

    /// Map page list `pages` at `va` with `attrs`: every table the range needs allocated first
    /// (`prepare`), then each L3 table's run of entries written at once and cleaned once, and one
    /// barrier, as VM_BIND writes a range (`write_user`) and as stock maps a list of segments,
    /// with at most one point-of-coherency clean per leaf-table slice and a single `dsb sy` at
    /// the end (`map_segments`, pgtable.rs:1269-1271). It used to clean each entry with a full
    /// barrier of its own: 7808 barriers for a Classic render pair. On error nothing is mapped;
    /// tables left empty are queued on `freed_pt`.
    pub(crate) fn map_fw_pages(&mut self, va: u64, pages: &[u64], attrs: u64) -> Result {
        self.map_fw_pages_with(va, pages, |_| attrs)
    }

    /// Map page list `pages` at `va` with per-page attributes from `attr_for(page_index)`.
    pub(crate) fn map_fw_pages_with(
        &mut self,
        va: u64,
        pages: &[u64],
        mut attr_for: impl FnMut(usize) -> u64,
    ) -> Result {
        let mask = (PAGE_SIZE as u64) - 1;
        if pages.is_empty() || (va & mask) != 0 {
            return Err(EINVAL);
        }
        let size = (pages.len() as u64)
            .checked_mul(PAGE_SIZE as u64)
            .ok_or(EINVAL)?;
        if let Err(e) = self.prepare(va, size) {
            self.reclaim_empty(va, size);
            return Err(e);
        }
        self.write_leaves(va, size, None, |i| encode_fw_pte(pages[i], attr_for(i)));
        shim::dsb_sy();
        Ok(())
    }

    /// Clear the leaf entries of `[va, va + size)` and queue L3 tables left empty on
    /// `freed_pt` (freed by the caller after its TLB invalidation). Returns the number of
    /// entries cleared. Never fails and never stops on a signal.
    pub(crate) fn unmap_range(&mut self, va: u64, size: u64) -> u64 {
        let n = self.clear_range(va, size);
        self.reclaim_empty(va, size);
        n
    }

    /// Rewrite the valid user leaves of `[va, va + size)` with `prot`, keeping the pages they map,
    /// as stock's `reprot_pages` (pgtable.rs:1338-1360) does for the uncached downgrade of a
    /// GPU-cached leaf before it is unmapped. Each L3 table's run is cleaned once, without a
    /// barrier: the caller's TLB invalidation brings one. Returns the leaves rewritten. Never fails
    /// and never stops on a signal.
    pub(crate) fn reprot_user(&mut self, va: u64, size: u64, prot: u32) -> u64 {
        let mask = (PAGE_SIZE as u64) - 1;
        if size == 0 || (va & mask) != 0 || (size & mask) != 0 {
            return 0;
        }
        let total_pages = (size / (PAGE_SIZE as u64)) as usize;
        let mut idx = 0usize;
        let mut rewritten = 0u64;
        while idx < total_pages {
            if idx != 0 {
                shim::cond_resched();
            }
            let cur = va + (idx as u64) * (PAGE_SIZE as u64);
            let l1 = ((cur >> L1_SHIFT) as usize) & (self.l1_count - 1);
            let l2 = ((cur >> L2_SHIFT) as usize) & (PT_ENTRIES - 1);
            let l3 = ((cur >> L3_SHIFT) as usize) & (PT_ENTRIES - 1);
            let run = (PT_ENTRIES - l3).min(total_pages - idx);
            idx += run;
            let tbl = match self.l2[l1].as_ref() {
                Some(entry) => entry.l3_cpu[l2],
                None => core::ptr::null_mut(),
            };
            if tbl.is_null() {
                continue;
            }
            let mut any = false;
            for j in 0..run {
                // SAFETY: `l3 + j < PT_ENTRIES` and `tbl` is a valid L3 page.
                let old = unsafe { core::ptr::read_volatile(tbl.add(l3 + j)) };
                if (old & PTE_VALID) != 0 {
                    let pte = self.store_pte(encode_user_pte(old & PTE_ADDR_MASK, prot));
                    // SAFETY: `l3 + j < PT_ENTRIES` and `tbl` is a valid L3 page.
                    unsafe { core::ptr::write_volatile(tbl.add(l3 + j), pte) };
                    rewritten += 1;
                    any = true;
                }
            }
            if any && self.clean_tables {
                // SAFETY: `[l3 .. l3 + run)` lies within the L3 page.
                self.clean_leaves(unsafe { tbl.add(l3).cast::<u8>() }, run * 8);
            }
        }
        rewritten
    }

    /// `unmap_range` without freeing empty tables: within a VM_BIND batch a later op may
    /// write into a table an earlier one emptied (`bind_batch` reclaims once at the end).
    pub(crate) fn clear_range(&mut self, va: u64, size: u64) -> u64 {
        let mask = (PAGE_SIZE as u64) - 1;
        if size == 0 || (va & mask) != 0 || (size & mask) != 0 {
            return 0;
        }
        let total_pages = (size / (PAGE_SIZE as u64)) as usize;
        let mut idx = 0usize;
        let mut unmapped = 0u64;
        while idx < total_pages {
            if idx != 0 {
                shim::cond_resched();
            }
            let cur = va + (idx as u64) * (PAGE_SIZE as u64);
            let l1 = ((cur >> L1_SHIFT) as usize) & (self.l1_count - 1);
            let l2 = ((cur >> L2_SHIFT) as usize) & (PT_ENTRIES - 1);
            let l3 = ((cur >> L3_SHIFT) as usize) & (PT_ENTRIES - 1);
            let run = (PT_ENTRIES - l3).min(total_pages - idx);
            idx += run;
            let Some(entry) = self.l2[l1].as_mut() else {
                continue;
            };
            let tbl = entry.l3_cpu[l2];
            if tbl.is_null() {
                if entry.l3_dma[l2] == 0 {
                    continue;
                }
                /* The slot links a constant table: a whole one drops the link. `prepare_clear`
                 * gave a slot cleared in part a table of its own. */
                if run != PT_ENTRIES {
                    kernel::pr_warn_once!("drm_aurora: partial clear of a constant slot\n");
                    continue;
                }
                // SAFETY: `l2 < PT_ENTRIES` and `entry.cpu` is a valid L2 page.
                unsafe { core::ptr::write_volatile(entry.cpu.add(l2), 0) };
                if self.clean_tables {
                    // SAFETY: inside the L2 page.
                    shim::clean_range_nodsb(unsafe { entry.cpu.add(l2).cast::<u8>() }, 8);
                }
                entry.l3_dma[l2] = 0;
                unmapped += u64::from(entry.l3_mapped[l2]);
                entry.l3_mapped[l2] = 0;
                continue;
            }
            if entry.l3_mapped[l2] == 0 {
                continue;
            }
            let mut cleared = 0u16;
            for j in 0..run {
                // SAFETY: `l3 + j < PT_ENTRIES` and `tbl` is a valid L3 page.
                let old = unsafe { core::ptr::read_volatile(tbl.add(l3 + j)) };
                if (old & PTE_VALID) != 0 {
                    // SAFETY: `l3 + j < PT_ENTRIES` and `tbl` is a valid L3 page.
                    unsafe { core::ptr::write_volatile(tbl.add(l3 + j), 0) };
                    cleared += 1;
                }
            }
            if cleared != 0 {
                entry.l3_mapped[l2] = entry.l3_mapped[l2].saturating_sub(cleared);
                unmapped += u64::from(cleared);
                if self.clean_tables {
                    // SAFETY: `[l3 .. l3 + run)` lies within the L3 page.
                    self.clean_leaves(unsafe { tbl.add(l3).cast::<u8>() }, run * 8);
                }
            }
        }
        unmapped
    }

    /// Unlink the owned L3 tables of `[va, va + size)` that map nothing and queue them on
    /// `freed_pt`. A table stays linked if the list cannot grow.
    pub(crate) fn reclaim_empty(&mut self, va: u64, size: u64) {
        let Some(end) = va.checked_add(size) else {
            return;
        };
        let gfp = self.gfp();
        let mut cur = va;
        while cur < end {
            let l1 = ((cur >> L1_SHIFT) as usize) & (self.l1_count - 1);
            let l2 = ((cur >> L2_SHIFT) as usize) & (PT_ENTRIES - 1);
            cur = (cur | ((1u64 << L2_SHIFT) - 1)) + 1;
            let Some(entry) = self.l2[l1].as_mut() else {
                continue;
            };
            let tbl = entry.l3_cpu[l2];
            if tbl.is_null() || entry.l3_mapped[l2] != 0 {
                continue;
            }
            if self
                .freed_pt
                .push((tbl.cast::<u8>(), entry.l3_dma[l2]), gfp)
                .is_err()
            {
                continue;
            }
            // SAFETY: `l2 < PT_ENTRIES` and `entry.cpu` is a valid L2 page.
            unsafe { core::ptr::write_volatile(entry.cpu.add(l2), 0) };
            if self.clean_tables {
                // SAFETY: inside the L2 page.
                shim::clean_range_nodsb(unsafe { entry.cpu.add(l2).cast::<u8>() }, 8);
            }
            entry.l3_cpu[l2] = core::ptr::null_mut();
            entry.l3_dma[l2] = 0;
            self.pt_pages = self.pt_pages.saturating_sub(1);
        }
    }

    /// DMA address of the L3 table that maps `va`, 0 for none.
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn l3_dma_of(&self, va: u64) -> u64 {
        let l1 = ((va >> L1_SHIFT) as usize) & (self.l1_count - 1);
        let l2 = ((va >> L2_SHIFT) as usize) & (PT_ENTRIES - 1);
        self.l2[l1].as_ref().map_or(0, |e| e.l3_dma[l2])
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn lookup(&self, va: u64) -> u64 {
        let l1 = ((va >> L1_SHIFT) as usize) & (self.l1_count - 1);
        let l2 = ((va >> L2_SHIFT) as usize) & (PT_ENTRIES - 1);
        let l3 = ((va >> L3_SHIFT) as usize) & (PT_ENTRIES - 1);
        let Some(ref entry) = self.l2[l1] else {
            return 0;
        };
        let tbl = entry.l3_cpu[l2];
        if tbl.is_null() {
            return Self::const_of(&self.const_l3, tbl, entry.l3_dma[l2]).map_or(0, |c| c.pte);
        }
        // SAFETY: `l3 < PT_ENTRIES` and `tbl` is a valid L3 page.
        unsafe { core::ptr::read_volatile(tbl.add(l3)) }
    }

    pub(crate) fn clean_all(&self) {
        for entry in self.l2.iter().flatten() {
            for &tbl in entry.l3_cpu.iter() {
                if !tbl.is_null() {
                    shim::clean_range(tbl.cast::<u8>(), PAGE_SIZE);
                }
            }
            if !entry.cpu.is_null() {
                shim::clean_range(entry.cpu.cast::<u8>(), PAGE_SIZE);
            }
        }
        if !self.l1_cpu.is_null() {
            shim::clean_range(self.l1_cpu.cast::<u8>(), PAGE_SIZE);
        }
    }

    pub(crate) fn l2_dma(&self, idx: usize) -> u64 {
        self.l2
            .get(idx)
            .and_then(|o| o.as_ref())
            .map_or(0, |e| e.dma)
    }
}

impl Drop for PgTable {
    fn drop(&mut self) {
        let pending = core::mem::take(&mut self.freed_pt);
        Self::free_pt_pages(self.dev, pending);
        let spare = core::mem::take(&mut self.spare);
        Self::free_pt_pages(self.dev, spare);
        /* Slots that link a constant table have a null `l3_cpu`: freed once, here. */
        for c in self.const_l3.iter_mut().filter_map(Option::take) {
            shim::dma_free(self.dev, PAGE_SIZE, c.cpu.cast::<u8>(), c.dma);
        }
        for slot in self.l2.iter_mut() {
            if let Some(entry) = slot.take() {
                for (i, &tbl) in entry.l3_cpu.iter().enumerate() {
                    if !tbl.is_null() {
                        shim::dma_free(self.dev, PAGE_SIZE, tbl.cast::<u8>(), entry.l3_dma[i]);
                    }
                }
                if !entry.borrowed && !entry.cpu.is_null() {
                    shim::dma_free(self.dev, PAGE_SIZE, entry.cpu.cast::<u8>(), entry.dma);
                }
            }
        }
        if !self.borrowed_l1 && !self.l1_cpu.is_null() {
            shim::dma_free(self.dev, PAGE_SIZE, self.l1_cpu.cast::<u8>(), self.l1_dma);
        }
    }
}

/* =========================================================================
 * UAT Controller (TTBAT, PPL Handoff, PublishedRoots Adoption, Coalesced TLBI)
 * ========================================================================= */

/// The reuse generation an ASID takes after `generation`: on M5 (`m5`) it wraps from 255 to 1,
/// never 0, which M5's context token reserves for none; elsewhere it wraps to 0 (stock
/// mmu.rs:4490-4499).
pub(crate) const fn next_asid_generation(generation: u8, m5: bool) -> u8 {
    match generation.checked_add(1) {
        Some(next) => next,
        None if m5 => 1,
        None => 0,
    }
}

/// The ASID a VM gets (`Uat::alloc_asid`), among the `free` ones: the one given back longest
/// ago (`returns`, by a counter; 0 for never) whose control-ring fence firmware's progress
/// `witnessed` meets; if none does, the one with the oldest fence. One a firmware-visible record
/// still `names` (a pooled graph's queue record) waits as if its fence were never met. The flag
/// says whether the fence was met. This is stock's `pick_returned` with its held contexts
/// (mmu.rs:5196-5222, `effective_fences`, mmu.rs:2347-2357), as `new_execution_context` takes
/// a G17 application context (mmu.rs:4428-4470), and as our QoS IDs are taken
/// (`SksmQos::acquire_id`).
pub(crate) fn pick_asid(
    free: u64,
    returns: &[u64; MAX_ASIDS],
    fences: &[u64; MAX_ASIDS],
    names: u64,
    witnessed: u64,
) -> Option<(usize, bool)> {
    /* (id, return) of the best met candidate; (id, fence, return) of the best waiting one. */
    let mut met: Option<(usize, u64)> = None;
    let mut waiting: Option<(usize, u64, u64)> = None;
    for (id, (&ret, &fence)) in returns.iter().zip(fences.iter()).enumerate() {
        if free & (1u64 << id) == 0 {
            continue;
        }
        let fence = if names & (1u64 << id) != 0 {
            u64::MAX
        } else {
            fence
        };
        if fence <= witnessed {
            if met.is_none_or(|(_, r)| ret < r) {
                met = Some((id, ret));
            }
        } else if waiting.is_none_or(|(_, f, r)| (fence, ret) < (f, r)) {
            waiting = Some((id, fence, ret));
        }
    }
    met.map(|(id, _)| (id, true))
        .or(waiting.map(|(id, _, _)| (id, false)))
}

/// The binding generation Classic firmware is given for incarnation `incarnation` of an ASID's
/// root: never 0 once bound, wrapping from 255 to 1 (stock `binding_wire_generation`,
/// mmu.rs:278-285).
pub(crate) const fn binding_wire_generation(incarnation: u64) -> u8 {
    if incarnation == 0 {
        0
    } else {
        (1 + (incarnation - 1) % 255) as u8
    }
}

/// The incarnation an ASID's root takes after `previous` when a VM other than its last owner takes
/// it: the next one, except on M4 (`hold_unpublished`), where one no command reached firmware with
/// (`published`) is kept, so bind churn never wraps the wire generation back to one firmware last
/// saw for another root (stock `Vm::bind`, mmu.rs:4350-4361).
pub(crate) const fn next_binding_incarnation(
    previous: u64,
    published: bool,
    hold_unpublished: bool,
) -> u64 {
    if hold_unpublished && previous != 0 && !published {
        previous
    } else {
        previous.saturating_add(1)
    }
}

struct AsidState {
    bitmap: u64,
    /// Each ASID's reuse generation, bumped whenever a VM takes it (stock `context_generations`,
    /// mmu.rs:4490-4499).
    generations: [u8; MAX_ASIDS],
    /// When each ASID was given back, by `clock` (0: never), and the control-ring fence its
    /// last user left (`pick_asid`).
    returns: [u64; MAX_ASIDS],
    fences: [u64; MAX_ASIDS],
    clock: u64,
    /// Each ASID's root incarnation (stock `binding_generations`, mmu.rs:4350-4377), and the
    /// `Vm::uid` of the VM that last took it (0: none).
    incarnations: [u64; MAX_ASIDS],
    owners: [u64; MAX_ASIDS],
}

#[pin_data(PinnedDrop)]
pub(crate) struct Uat {
    dev: *mut bindings::device,
    spec: &'static ChipSpec,
    _mem_ttbs: Option<ReservedRegion>,
    _mem_handoff: Option<ReservedRegion>,
    _mem_pagetables: Option<ReservedRegion>,
    _mem_l2_pagetables: Option<ReservedRegion>,
    _mem_shared_l2: Option<ReservedRegion>,
    pub(crate) dt_uat: [u8; 4],
    ttbat_cpu: *mut TtbatEntry,
    ttbat_dma: u64,
    ttbat_from_dt: bool,
    ttbat_is_wb: bool,
    handoff_cpu: *mut UatHandoff,
    handoff_dma: u64,
    handoff_from_dt: bool,
    handoff_is_wb: bool,
    secondary_l1_cpu: *mut u64,
    pagetables_phys: u64,
    pagetables_size: u64,
    pagetables_cpu: *mut u8,
    pagetables_wb: bool,
    l2_pagetables_phys: u64,
    l2_pagetables_size: u64,
    l2_pagetables_cpu: *mut u8,
    l2_pagetables_wb: bool,
    pub(crate) zero_page_cpu: *mut u8,
    pub(crate) zero_page_dma: u64,
    pub(crate) scratch_page_cpu: *mut u8,
    pub(crate) scratch_page_dma: u64,
    /// Optional `memremap` pointer from `post_wake_adopt_published_roots()`, unmapped on drop.
    adopted_l2_remap: AtomicU64,
    /// AP-side IRQ-disabling spinlock serializing Dekker `ppl_lock`..`ppl_unlock` across CPUs
    /// and hard-IRQ `while_gpu_powered()` callers.
    #[pin]
    ppl_ap_lock: SpinLockIrq<()>,
    #[pin]
    asids: SpinLockIrq<AsidState>,
    #[pin]
    pub(crate) kernel_pt: Mutex<PgTable>,
    #[pin]
    pub(crate) kernel_lower_pt: Mutex<PgTable>,
    pub(crate) tlbi_count: AtomicU64,
    /// One bit per ASID: a command naming its root's current incarnation went to firmware
    /// (`mark_binding_published`; stock `binding_published`).
    binding_published: AtomicU64,
    /// Number of live `Vm` instances attached to this UAT (for Stage A quiescence checks).
    live_vms: AtomicU32,
    /// Sticky latch set if any `Vm::drop` had to retain an address space after failed detach.
    address_space_leaked: AtomicBool,
}

// SAFETY: Interior pointers are synchronized by `asids`, `kernel_pt`, `kernel_lower_pt`, or PPL lock.
unsafe impl Send for Uat {}
// SAFETY: Shared access uses fine-grained leaf locks and atomics.
unsafe impl Sync for Uat {}

impl Uat {
    #[inline]
    pub(crate) fn note_vm_created(&self) {
        self.live_vms.fetch_add(1, Ordering::AcqRel);
    }

    #[inline]
    pub(crate) fn note_vm_dropped(&self) {
        self.live_vms.fetch_sub(1, Ordering::AcqRel);
    }

    #[inline]
    pub(crate) fn live_vms(&self) -> u32 {
        self.live_vms.load(Ordering::Acquire)
    }

    #[inline]
    pub(crate) fn note_address_space_leaked(&self) {
        self.address_space_leaked.store(true, Ordering::Release);
    }

    #[inline]
    pub(crate) fn address_space_leaked(&self) -> bool {
        self.address_space_leaked.load(Ordering::Acquire)
    }

    pub(crate) fn new(
        dev: *mut bindings::device,
        spec: &'static ChipSpec,
    ) -> Result<kernel::sync::Arc<Self>> {
        validate_dt_reserved_regions(dev, UAT_OAS_BITS)?;
        let mem_ttbs = ReservedRegion::map(dev, c"ttbs");
        let mem_handoff = ReservedRegion::map(dev, c"handoff");
        let mem_pagetables = ReservedRegion::map(dev, c"pagetables");
        let mem_l2_pagetables = ReservedRegion::map(dev, c"l2-pagetables");
        let mem_shared_l2 = ReservedRegion::map(dev, c"shared-l2");
        let dt_uat = [
            u8::from(mem_ttbs.is_some()),
            u8::from(mem_handoff.is_some()),
            u8::from(mem_pagetables.is_some()),
            u8::from(mem_shared_l2.is_some()),
        ];

        let mut bitmap = 0u64;
        for i in 0..MAX_ASIDS {
            if (i as u32) < spec.first_user_asid || (i as u32) > spec.last_user_asid {
                bitmap |= 1u64 << i;
            }
        }

        struct DmaPageGuard {
            dev: *mut bindings::device,
            cpu: *mut u8,
            dma: u64,
            owned: bool,
        }
        impl Drop for DmaPageGuard {
            fn drop(&mut self) {
                if self.owned && !self.cpu.is_null() {
                    shim::dma_free(self.dev, PAGE_SIZE, self.cpu, self.dma);
                }
            }
        }

        let (ttbat_cpu, ttbat_dma, ttbat_from_dt, ttbat_is_wb, ttbat_guard) =
            if let Some(ref r) = mem_ttbs {
                (
                    r.cpu.cast::<TtbatEntry>(),
                    r.phys,
                    true,
                    r.is_wb,
                    DmaPageGuard {
                        dev,
                        cpu: core::ptr::null_mut(),
                        dma: 0,
                        owned: false,
                    },
                )
            } else {
                let (c, d) = shim::dma_alloc(dev, PAGE_SIZE).ok_or(ENOMEM)?;
                (
                    c.cast::<TtbatEntry>(),
                    d,
                    false,
                    true,
                    DmaPageGuard {
                        dev,
                        cpu: c,
                        dma: d,
                        owned: true,
                    },
                )
            };

        let (handoff_cpu, handoff_dma, handoff_from_dt, handoff_is_wb, handoff_guard) =
            if let Some(ref r) = mem_handoff {
                (
                    r.cpu.cast::<UatHandoff>(),
                    r.phys,
                    true,
                    r.is_wb,
                    DmaPageGuard {
                        dev,
                        cpu: core::ptr::null_mut(),
                        dma: 0,
                        owned: false,
                    },
                )
            } else {
                let (c, d) = shim::dma_alloc(dev, PAGE_SIZE).ok_or(ENOMEM)?;
                (
                    c.cast::<UatHandoff>(),
                    d,
                    false,
                    true,
                    DmaPageGuard {
                        dev,
                        cpu: c,
                        dma: d,
                        owned: true,
                    },
                )
            };

        let (zero_page_cpu, zero_page_dma) = shim::dma_alloc(dev, PAGE_SIZE).ok_or(ENOMEM)?;
        let zero_guard = DmaPageGuard {
            dev,
            cpu: zero_page_cpu,
            dma: zero_page_dma,
            owned: true,
        };
        let (scratch_page_cpu, scratch_page_dma) = shim::dma_alloc(dev, PAGE_SIZE).ok_or(ENOMEM)?;
        let scratch_guard = DmaPageGuard {
            dev,
            cpu: scratch_page_cpu,
            dma: scratch_page_dma,
            owned: true,
        };

        let mut kpt = PgTable::new(dev)?;
        let mut klpt = PgTable::new(dev)?;
        klpt.native_gpu = spec.has_flag(crate::chip::CHIP_F_NATIVE_GPU_PERMS);
        /* Firmware samples these kernel-lower links at startup: compact render and tables,
         * plus the canonical queue arena on M5. */
        for &l2 in spec.klpt_prealloc_l2 {
            klpt.prealloc_l2(l2)?;
        }
        let merged = spec.has_flag(crate::chip::CHIP_F_UAT_MERGED_ROOTS);
        let mut secondary_l1_cpu = core::ptr::null_mut();

        if let Some(ref pt) = mem_pagetables {
            kpt.adopt_l1(pt.cpu.cast::<u64>(), pt.phys, pt.is_wb);
            let clear_start = match spec.uat_mode {
                _ if merged => kpt.l1_count,
                UatMode::PublishedRoots => 3,
                _ => 2,
            };
            for i in clear_start..kpt.l1_count {
                // SAFETY: `i < kpt.l1_count` inside L1 page.
                unsafe { core::ptr::write_volatile(kpt.l1_cpu.add(i), 0) };
                // SAFETY: inside L1 page.
                shim::clean_range(unsafe { kpt.l1_cpu.add(i).cast::<u8>() }, 8);
            }
            if spec.secondary_root_offset != 0
                && pt.size >= spec.secondary_root_offset + (PAGE_SIZE as u64)
            {
                // SAFETY: bounds checked against `pt.size`.
                secondary_l1_cpu = unsafe {
                    pt.cpu
                        .add(spec.secondary_root_offset as usize)
                        .cast::<u64>()
                };
                for i in clear_start..kpt.l1_count {
                    // SAFETY: inside secondary L1 page.
                    unsafe { core::ptr::write_volatile(secondary_l1_cpu.add(i), 0) };
                    // SAFETY: inside secondary L1 page.
                    shim::clean_range(unsafe { secondary_l1_cpu.add(i).cast::<u8>() }, 8);
                }
            }
        }

        if let Some(ref sl2) = mem_shared_l2 {
            if kpt.l1_count > 2 {
                shim::zero_region(sl2.cpu, PAGE_SIZE, sl2.is_wb);
                kpt.adopt_l2(2, sl2.cpu.cast::<u64>(), sl2.phys, false)?;
                let pte = (sl2.phys & PTE_ADDR_MASK) | PTE_VALID | PTE_TABLE;
                // SAFETY: `l1_count > 2`.
                unsafe { core::ptr::write_volatile(kpt.l1_cpu.add(2), pte) };
                shim::clean_range(sl2.cpu, PAGE_SIZE);
                // SAFETY: inside L1 page.
                shim::clean_range(unsafe { kpt.l1_cpu.add(2).cast::<u8>() }, 8);
            }
        } else if spec.uat_mode != UatMode::PublishedRoots && kpt.l1_count > 2 {
            kpt.prealloc_l2(2)?;
        }

        if spec.uat_mode == UatMode::PublishedRoots && handoff_from_dt && !handoff_cpu.is_null() {
            let h = handoff_cpu;
            let init_slot = spec.handoff_init_slot;
            let init_unk2 = spec.handoff_init_unk2;
            // SAFETY: `handoff_cpu` maps the DT `handoff` reserved region (>= PAGE_SIZE).
            unsafe {
                core::ptr::write_volatile(&raw mut (*h).magic_ap, PPL_MAGIC_V2.to_le());
                core::ptr::write_volatile(&raw mut (*h).cur_slot, init_slot.to_le());
                core::ptr::write_volatile(&raw mut (*h).unk2, init_unk2);
                core::ptr::write_volatile(&raw mut (*h).unk3, 0);
                shim::zero_region(
                    (&raw mut (*h).flush).cast::<u8>(),
                    core::mem::size_of::<[UatFlushInfo; MAX_ASIDS + 1]>(),
                    handoff_is_wb,
                );
                shim::clean_range(h.cast::<u8>(), core::mem::size_of::<UatHandoff>());
                shim::dsb_sy();
            }
        }

        shim::zero_region(
            ttbat_cpu.cast::<u8>(),
            MAX_ASIDS * core::mem::size_of::<TtbatEntry>(),
            !ttbat_from_dt || ttbat_is_wb,
        );
        if spec.uat_mode != UatMode::PplHandoff || !handoff_from_dt {
            // SAFETY: `ttbat_cpu` holds `MAX_ASIDS` entries.
            unsafe {
                core::ptr::write_volatile(
                    &raw mut (*ttbat_cpu).ttb0,
                    (klpt.l1_dma | PTE_VALID).to_le(),
                );
                core::ptr::write_volatile(
                    &raw mut (*ttbat_cpu).ttb1,
                    (kpt.l1_dma | PTE_VALID).to_le(),
                );
                if spec.uat_mode == UatMode::PublishedRoots {
                    let e1 = ttbat_cpu.add(1);
                    core::ptr::write_volatile(
                        &raw mut (*e1).ttb0,
                        (klpt.l1_dma | PTE_VALID | (1u64 << 48)).to_le(),
                    );
                    core::ptr::write_volatile(
                        &raw mut (*e1).ttb1,
                        (kpt.l1_dma | PTE_VALID | (1u64 << 48)).to_le(),
                    );
                }
            }
        }
        shim::clean_range(ttbat_cpu.cast::<u8>(), PAGE_SIZE);
        shim::tlbi_vmalle1os();

        let region = |r: &ReservedRegion| (r.phys, r.size, r.cpu, r.is_wb);
        let (pt_phys, pt_size, pt_cpu, pt_wb) =
            mem_pagetables.as_ref().map(region).unwrap_or_default();
        let (l2_phys, l2_size, l2_cpu, l2_wb) =
            mem_l2_pagetables.as_ref().map(region).unwrap_or_default();

        let uat = kernel::sync::Arc::pin_init(
            pin_init!(Self {
                dev,
                spec,
                _mem_ttbs: mem_ttbs,
                _mem_handoff: mem_handoff,
                _mem_pagetables: mem_pagetables,
                _mem_l2_pagetables: mem_l2_pagetables,
                _mem_shared_l2: mem_shared_l2,
                dt_uat,
                ttbat_cpu,
                ttbat_dma,
                ttbat_from_dt,
                ttbat_is_wb,
                handoff_cpu,
                handoff_dma,
                handoff_from_dt,
                handoff_is_wb,
                secondary_l1_cpu,
                pagetables_phys: pt_phys,
                pagetables_size: pt_size,
                pagetables_cpu: pt_cpu,
                pagetables_wb: pt_wb,
                l2_pagetables_phys: l2_phys,
                l2_pagetables_size: l2_size,
                l2_pagetables_cpu: l2_cpu,
                l2_pagetables_wb: l2_wb,
                zero_page_cpu,
                zero_page_dma,
                scratch_page_cpu,
                scratch_page_dma,
                adopted_l2_remap: AtomicU64::new(0),
                ppl_ap_lock <- new_spinlock_irq!(()),
                asids <- new_spinlock_irq!(AsidState {
                    bitmap,
                    generations: [0; MAX_ASIDS],
                    returns: [0; MAX_ASIDS],
                    fences: [0; MAX_ASIDS],
                    clock: 0,
                    incarnations: [0; MAX_ASIDS],
                    owners: [0; MAX_ASIDS],
                }),
                kernel_pt <- new_mutex!(kpt),
                kernel_lower_pt <- new_mutex!(klpt),
                tlbi_count: AtomicU64::new(0),
                binding_published: AtomicU64::new(0),
                live_vms: AtomicU32::new(0),
                address_space_leaked: AtomicBool::new(false),
            }),
            GFP_KERNEL,
        )?;
        core::mem::forget(ttbat_guard);
        core::mem::forget(handoff_guard);
        core::mem::forget(zero_guard);
        core::mem::forget(scratch_guard);
        Ok(uat)
    }

    pub(crate) fn map_kernel_fw_range(
        &self,
        va_rel: u64,
        phys: u64,
        size: u64,
        attrs: u64,
    ) -> Result {
        self.kernel_pt
            .lock()
            .map_fw_range(va_rel, phys, size, attrs)
    }

    pub(crate) fn map_kernel_fw_pages(&self, va_rel: u64, pages: &[u64], attrs: u64) -> Result {
        self.kernel_pt.lock().map_fw_pages(va_rel, pages, attrs)
    }

    pub(crate) fn map_kernel_fw_pages_with(
        &self,
        va_rel: u64,
        pages: &[u64],
        attr_for: impl FnMut(usize) -> u64,
    ) -> Result {
        self.kernel_pt
            .lock()
            .map_fw_pages_with(va_rel, pages, attr_for)
    }

    pub(crate) fn unmap_kernel_fw_range(&self, va_rel: u64, size: u64) {
        let freed = {
            let mut kpt = self.kernel_pt.lock();
            let _ = kpt.unmap_range(va_rel, size);
            shim::dsb_sy();
            kpt.take_freed_pt()
        };
        if !freed.is_empty() {
            self.tlbi_all();
            PgTable::free_pt_pages(self.dev, freed);
        }
    }

    pub(crate) fn map_lower_fw_range(&self, va: u64, phys: u64, size: u64, attrs: u64) -> Result {
        self.kernel_lower_pt
            .lock()
            .map_fw_range(va, phys, size, attrs)
    }

    pub(crate) fn map_lower_fw_pages(&self, va: u64, pages: &[u64], attrs: u64) -> Result {
        self.kernel_lower_pt.lock().map_fw_pages(va, pages, attrs)
    }

    pub(crate) fn unmap_lower_fw_range(&self, va: u64, size: u64) {
        self.unmap_lower_fw_ranges(&[(va, size)]);
    }

    /// Unmap several lower-table ranges under one lock and one TLBI, freeing emptied tables
    /// only after the invalidation.
    pub(crate) fn unmap_lower_fw_ranges(&self, ranges: &[(u64, u64)]) {
        let freed = {
            let mut klpt = self.kernel_lower_pt.lock();
            for &(va, size) in ranges {
                if va != 0 && size != 0 {
                    let _ = klpt.unmap_range(va, size);
                }
            }
            shim::dsb_sy();
            klpt.take_freed_pt()
        };
        self.tlbi_all();
        PgTable::free_pt_pages(self.dev, freed);
    }

    fn ppl_magic(&self) -> u64 {
        let prop = self
            .spec
            .classic
            .and_then(|c| c.handoff.as_ref())
            .map_or(c"apple,g16-handoff-version", |h| h.property);
        if crate::abi::read_handoff_version(self.dev, prop).is_some_and(|ver| ver >= 2) {
            return PPL_MAGIC_V3;
        }
        if self.spec.has_flag(crate::chip::CHIP_F_PPL_MAGIC_V3) {
            PPL_MAGIC_V3
        } else {
            PPL_MAGIC_V2
        }
    }

    /// Run `f` under both AP-side IRQ-disabling spinlock (`ppl_ap_lock`) and firmware Dekker
    /// mutual exclusion (`ppl_lock_locked`..`ppl_unlock_locked`). Serializes concurrent AP task
    /// callers (`alloc_asid`/`free_asid`) and hard-IRQ callers (`while_gpu_powered`).
    fn with_ppl_lock<T>(&self, f: impl FnOnce() -> T) -> Option<T> {
        let _irq = self.ppl_ap_lock.lock();
        if !self.ppl_lock_locked() {
            return None;
        }
        let r = f();
        self.ppl_unlock_locked();
        Some(r)
    }

    fn ppl_lock_locked(&self) -> bool {
        if !self.handoff_from_dt || self.handoff_cpu.is_null() {
            return true;
        }
        let h = self.handoff_cpu;
        // SAFETY: `handoff_cpu` is a valid mapped handoff structure.
        unsafe {
            core::ptr::write_volatile(&raw mut (*h).lock_ap, 1);
            if self.handoff_is_wb {
                shim::clean_range((&raw const (*h).lock_ap).cast::<u8>(), 64);
            }
            shim::dsb_sy();
            for _ in 0..200_000 {
                if self.handoff_is_wb {
                    shim::flush_inval_range((&raw const (*h).lock_fw).cast::<u8>(), 64);
                }
                if core::ptr::read_volatile(&raw const (*h).lock_fw) == 0 {
                    shim::dsb_sy();
                    return true;
                }
                if u32::from_le(core::ptr::read_volatile(&raw const (*h).turn)) != 0 {
                    core::ptr::write_volatile(&raw mut (*h).lock_ap, 0);
                    if self.handoff_is_wb {
                        shim::clean_range((&raw const (*h).lock_ap).cast::<u8>(), 64);
                    }
                    shim::dsb_sy();
                    let mut spins = 0u32;
                    while u32::from_le(core::ptr::read_volatile(&raw const (*h).turn)) != 0 {
                        if self.handoff_is_wb {
                            shim::flush_inval_range((&raw const (*h).turn).cast::<u8>(), 64);
                        }
                        spins += 1;
                        if spins > 200_000 {
                            return false;
                        }
                        core::hint::spin_loop();
                    }
                    core::ptr::write_volatile(&raw mut (*h).lock_ap, 1);
                    if self.handoff_is_wb {
                        shim::clean_range((&raw const (*h).lock_ap).cast::<u8>(), 64);
                    }
                    shim::dsb_sy();
                }
                core::hint::spin_loop();
            }
            core::ptr::write_volatile(&raw mut (*h).lock_ap, 0);
            if self.handoff_is_wb {
                shim::clean_range((&raw const (*h).lock_ap).cast::<u8>(), 64);
            }
        }
        false
    }

    fn ppl_unlock_locked(&self) {
        if !self.handoff_from_dt || self.handoff_cpu.is_null() {
            return;
        }
        let h = self.handoff_cpu;
        // SAFETY: `handoff_cpu` is a valid mapped handoff structure.
        unsafe {
            shim::dsb_sy();
            core::ptr::write_volatile(&raw mut (*h).turn, 1u32.to_le());
            core::ptr::write_volatile(&raw mut (*h).lock_ap, 0);
            if self.handoff_is_wb {
                shim::clean_range((&raw const (*h).lock_ap).cast::<u8>(), 64);
            }
            shim::dsb_sy();
        }
    }

    /// Run `f` with the GPU held powered, or return `None` while the firmware has it powered
    /// down (or the handoff lock cannot be taken). A firmware that powers the GPU off while idle
    /// changes its power only under the PPL handoff lock and records the result in the handoff
    /// byte at `powered` before releasing it, so holding the lock across that byte and `f` keeps
    /// the GPU up for `f` (stock g16/boot.rs:530-547 `while_powered`). Reading a GPU register
    /// while it is down takes an SError.
    pub(crate) fn while_gpu_powered<T>(&self, powered: usize, f: impl FnOnce() -> T) -> Option<T> {
        if self.handoff_cpu.is_null() {
            return None;
        }
        self.with_ppl_lock(|| {
            let p = self.handoff_cpu.cast::<u8>();
            if self.handoff_is_wb {
                // SAFETY: the handoff mapping is at least a page long.
                shim::flush_inval_range(unsafe { p.add(powered & !63) }, 64);
            }
            // SAFETY: as above.
            let on = unsafe { core::ptr::read_volatile(p.add(powered)) } != 0;
            on.then(f)
        })
        .flatten()
    }

    /// Classic 27.2 pre-RUN PPL V3 + L1[2] + TTBAT[0] publication.
    pub(crate) fn pre_run_ppl_bootstrap(&self) {
        let kpt = self.kernel_pt.lock();
        let klpt = self.kernel_lower_pt.lock();
        kpt.clean_all();
        klpt.clean_all();

        if self.handoff_from_dt && !self.handoff_cpu.is_null() {
            let h = self.handoff_cpu;
            let magic = self.ppl_magic();
            // SAFETY: `handoff_cpu` is valid for writes.
            unsafe {
                core::ptr::write_volatile(&raw mut (*h).magic_fw, 0);
                core::ptr::write_volatile(&raw mut (*h).magic_ap, magic.to_le());
                core::ptr::write_volatile(&raw mut (*h).lock_ap, 0);
                core::ptr::write_volatile(&raw mut (*h).lock_fw, 0);
                core::ptr::write_volatile(&raw mut (*h).turn, 0);
                core::ptr::write_volatile(&raw mut (*h).cur_slot, 0xffffu32.to_le());
                core::ptr::write_volatile(&raw mut (*h).unk2, 1);
                shim::zero_region(
                    (&raw mut (*h).flush).cast::<u8>(),
                    core::mem::size_of::<[UatFlushInfo; MAX_ASIDS + 1]>(),
                    self.handoff_is_wb,
                );
                core::ptr::write_volatile(&raw mut (*h).unk3, 0);
                if self.handoff_is_wb {
                    shim::clean_range(h.cast::<u8>(), core::mem::size_of::<UatHandoff>());
                }
                shim::dsb_sy();
            }
        }

        let l2_dma = kpt.l2_dma(2);
        if kpt.l1_count > 2 && l2_dma != 0 {
            let pte = (l2_dma & PTE_ADDR_MASK) | PTE_VALID | PTE_TABLE;
            // SAFETY: `l1_count > 2`.
            unsafe { core::ptr::write_volatile(kpt.l1_cpu.add(2), pte) };
            shim::clean_range(kpt.l1_cpu.cast::<u8>(), PAGE_SIZE);
        }

        // SAFETY: `ttbat_cpu` is valid for slot 0.
        unsafe {
            core::ptr::write_volatile(
                &raw mut (*self.ttbat_cpu).ttb0,
                (klpt.l1_dma | PTE_VALID).to_le(),
            );
            core::ptr::write_volatile(
                &raw mut (*self.ttbat_cpu).ttb1,
                (kpt.l1_dma | PTE_VALID).to_le(),
            );
        }
        shim::clean_range(self.ttbat_cpu.cast::<u8>(), PAGE_SIZE);
        shim::tlbi_vmalle1os();
    }

    pub(crate) fn await_ppl_magic(&self) -> Result<(u64, [u64; 3])> {
        if !self.handoff_from_dt || self.handoff_cpu.is_null() {
            return Ok((0, [0; 3]));
        }
        let h = self.handoff_cpu;
        let magic = self.ppl_magic();
        let mut fw_magic = 0u64;

        for _ in 0..2000 {
            if self.handoff_is_wb {
                // SAFETY: inside handoff page.
                shim::flush_inval_range(unsafe { (&raw const (*h).magic_fw).cast::<u8>() }, 64);
            }
            // SAFETY: valid handoff struct.
            fw_magic = u64::from_le(unsafe { core::ptr::read_volatile(&raw const (*h).magic_fw) });
            if fw_magic == PPL_MAGIC_V2 || fw_magic == PPL_MAGIC_V3 {
                if fw_magic != magic {
                    // SAFETY: valid handoff struct.
                    unsafe { core::ptr::write_volatile(&raw mut (*h).magic_ap, fw_magic.to_le()) };
                    if self.handoff_is_wb {
                        // SAFETY: inside handoff page.
                        shim::clean_range(unsafe { (&raw const (*h).magic_ap).cast::<u8>() }, 64);
                    }
                    shim::dsb_sy();
                }
                let kpt = self.kernel_pt.lock();
                if kpt.l1_is_wb {
                    shim::flush_inval_range(kpt.l1_cpu.cast::<u8>(), 24);
                }
                // SAFETY: `l1_count >= 3` on 42-bit / 39-bit UAT.
                let r = unsafe {
                    [
                        core::ptr::read_volatile(kpt.l1_cpu),
                        core::ptr::read_volatile(kpt.l1_cpu.add(1)),
                        core::ptr::read_volatile(kpt.l1_cpu.add(2)),
                    ]
                };
                return Ok((fw_magic, r));
            }
            kernel::time::delay::fsleep(kernel::time::Delta::from_micros(500));
        }
        let _ = fw_magic;
        Err(ETIMEDOUT)
    }

    /// PublishedRoots post-wake adoption of firmware's L1[2] L2 table + dual-ASC mirror.
    pub(crate) fn post_wake_adopt_published_roots(&self) -> Result<([u64; 3], u64)> {
        let mut kpt = self.kernel_pt.lock();
        if !self.pagetables_cpu.is_null() && self.pagetables_wb {
            shim::flush_inval_range(self.pagetables_cpu, self.pagetables_size as usize);
        } else if kpt.l1_is_wb {
            shim::flush_inval_range(kpt.l1_cpu.cast::<u8>(), PAGE_SIZE);
        }
        if !self.l2_pagetables_cpu.is_null() && self.l2_pagetables_wb {
            shim::flush_inval_range(self.l2_pagetables_cpu, self.l2_pagetables_size as usize);
        }

        // SAFETY: `l1_count >= 3`.
        let roots = unsafe {
            [
                core::ptr::read_volatile(kpt.l1_cpu),
                core::ptr::read_volatile(kpt.l1_cpu.add(1)),
                core::ptr::read_volatile(kpt.l1_cpu.add(2)),
            ]
        };

        if kpt.l1_count > 2 && (roots[2] & (PTE_VALID | PTE_TABLE)) == (PTE_VALID | PTE_TABLE) {
            let fw_l2_pa = roots[2] & PTE_ADDR_MASK;
            let mut new_remap: *mut u8 = core::ptr::null_mut();
            let offset = |base: u64, size: u64| {
                (base != 0 && fw_l2_pa >= base && fw_l2_pa + PAGE_SIZE as u64 <= base + size)
                    .then(|| (fw_l2_pa - base) as usize)
            };
            let fw_l2_cpu = if let Some(off) = offset(self.pagetables_phys, self.pagetables_size) {
                self.pagetables_cpu.wrapping_add(off).cast::<u64>()
            } else if let Some(off) = offset(self.l2_pagetables_phys, self.l2_pagetables_size) {
                self.l2_pagetables_cpu.wrapping_add(off).cast::<u64>()
            } else {
                let mapped = shim::memremap(fw_l2_pa, PAGE_SIZE, self.pagetables_wb);
                if mapped.is_null() {
                    return Err(ENOMEM);
                }
                new_remap = mapped;
                mapped.cast::<u64>()
            };
            if let Err(e) = kpt.adopt_l2(2, fw_l2_cpu, fw_l2_pa, true) {
                if !new_remap.is_null() {
                    shim::mem_unmap(new_remap, self.pagetables_wb);
                }
                return Err(e);
            }
            if !new_remap.is_null() {
                let prev = self
                    .adopted_l2_remap
                    .swap(new_remap as usize as u64, Ordering::AcqRel)
                    as usize as *mut u8;
                if !prev.is_null() {
                    shim::mem_unmap(prev, self.pagetables_wb);
                }
            }
        }

        if !self.spec.has_flag(crate::chip::CHIP_F_UAT_MERGED_ROOTS) {
            for i in 3..kpt.l1_count {
                // SAFETY: inside L1 page.
                unsafe { core::ptr::write_volatile(kpt.l1_cpu.add(i), 0) };
            }
            shim::clean_range(kpt.l1_cpu.cast::<u8>(), PAGE_SIZE);
        }
        let fw_l2 = kpt.l2_dma(2);
        drop(kpt);
        self.sync_and_mirror();
        Ok((roots, fw_l2))
    }

    pub(crate) fn sync_and_mirror(&self) {
        /* Every write to the kernel and lower tables cleaned its own entries as it was made
         * (`PgTable` writers: `write_leaves`, `clear_range`, `reclaim_empty`, `get_l3`,
         * `prealloc_l2`, `adopt_l2`, a new table in `alloc_pt_page`), as stock cleans only the
         * slices `map_segments` wrote (pgtable.rs:1269-1271): no table page is cleaned whole here.
         * The barrier in the clean below and in the invalidation orders those cleans first. */
        let kpt = self.kernel_pt.lock();

        if !self.secondary_l1_cpu.is_null() && !kpt.l1_cpu.is_null() {
            for i in 2..kpt.l1_count {
                // SAFETY: both primary and secondary L1 tables have `l1_count` entries.
                unsafe {
                    let e = core::ptr::read_volatile(kpt.l1_cpu.add(i));
                    core::ptr::write_volatile(self.secondary_l1_cpu.add(i), e);
                }
            }
            shim::clean_range(self.secondary_l1_cpu.cast::<u8>(), PAGE_SIZE);
        }
        shim::clean_range(self.ttbat_cpu.cast::<u8>(), PAGE_SIZE);
        shim::tlbi_vmalle1os();
    }

    /// Take a free ASID for the page tables at `ttb0_dma` of the VM `owner` (`Vm::uid`): the one
    /// given back longest ago that firmware's control-ring progress `witnessed` is past, and that no
    /// firmware-visible record still `names` (`pick_asid`). Returns it, its new reuse generation,
    /// which an M5 context token carries and so is never 0 there: it wraps from 255 to 1, where it
    /// wraps to 0 elsewhere (stock mmu.rs:4490-4499), and the binding generation of its root
    /// (`binding_wire_generation`), a new incarnation when another VM had it last (stock
    /// `Vm::bind`, mmu.rs:4342-4377).
    pub(crate) fn alloc_asid(
        &self,
        ttb0_dma: u64,
        witnessed: u64,
        names: u64,
        owner: u64,
    ) -> Result<(u32, u8, u8)> {
        let (slot, generation) = {
            let mut g = self.asids.lock();
            let Some((free, _)) = pick_asid(!g.bitmap, &g.returns, &g.fences, names, witnessed)
            else {
                return Err(ENOSPC);
            };
            g.bitmap |= 1u64 << free;
            let generation = next_asid_generation(
                g.generations[free],
                self.spec.has_flag(crate::chip::CHIP_F_NONZERO_ASID_GEN),
            );
            g.generations[free] = generation;
            (free, generation)
        };

        let ttb1_val = if self.spec.uat_mode == UatMode::PublishedRoots {
            let kpt_dma = self.kernel_pt.lock().l1_dma;
            kpt_dma | PTE_VALID | ((slot as u64) << 48)
        } else {
            0
        };

        let use_ppl = self.spec.uat_mode == UatMode::PplHandoff && self.handoff_from_dt;
        let write_ttbat = || {
            // SAFETY: `slot < MAX_ASIDS` and `ttbat_cpu` holds `MAX_ASIDS` entries.
            unsafe {
                let e = self.ttbat_cpu.add(slot);
                core::ptr::write_volatile(
                    &raw mut (*e).ttb0,
                    (ttb0_dma | PTE_VALID | ((slot as u64) << 48)).to_le(),
                );
                core::ptr::write_volatile(&raw mut (*e).ttb1, ttb1_val.to_le());
                shim::clean_range(e.cast::<u8>(), core::mem::size_of::<TtbatEntry>());
                shim::dsb_sy();
            }
        };
        if use_ppl {
            if self.with_ppl_lock(write_ttbat).is_none() {
                self.asids.lock().bitmap &= !(1u64 << slot);
                return Err(ETIMEDOUT);
            }
        } else {
            write_ttbat();
        }
        self.tlbi_asid(slot as u32);
        let binding = {
            let mut g = self.asids.lock();
            if g.owners[slot] != owner {
                let bit = 1u64 << slot;
                let published =
                    self.binding_published.fetch_and(!bit, Ordering::Relaxed) & bit != 0;
                g.incarnations[slot] = next_binding_incarnation(
                    g.incarnations[slot],
                    published,
                    self.spec.has_flag(crate::chip::CHIP_F_INC_PER_BINDING),
                );
                g.owners[slot] = owner;
            }
            binding_wire_generation(g.incarnations[slot])
        };
        Ok((slot as u32, generation, binding))
    }

    /// A command naming `asid`'s root goes to firmware: its incarnation is published, and the
    /// next VM to take the ASID gets a new one (stock `Vm::mark_binding_published`,
    /// mmu.rs:3537-3552).
    pub(crate) fn mark_binding_published(&self, asid: u32) {
        let bit = 1u64 << (asid as usize % MAX_ASIDS);
        if self.binding_published.load(Ordering::Relaxed) & bit == 0 {
            self.binding_published.fetch_or(bit, Ordering::Relaxed);
        }
    }

    /// Detach `asid` from its page tables and make it reusable, last in line (`pick_asid`),
    /// fenced by `fence`, the control-ring progress firmware must show before it is handed out
    /// again where another is free (`Firmware::control_fence`). Returns false if the firmware
    /// handoff lock could not be taken: the TTBAT entry then still points at the page tables,
    /// which the caller must keep, and the ASID stays allocated so it is never reused.
    #[must_use]
    pub(crate) fn free_asid(&self, asid: u32, fence: u64) -> bool {
        if asid < self.spec.first_user_asid || asid > self.spec.last_user_asid {
            return true;
        }
        let slot = asid as usize;
        let use_ppl = self.spec.uat_mode == UatMode::PplHandoff && self.handoff_from_dt;
        let clear_ttbat = || {
            // SAFETY: `slot < MAX_ASIDS`.
            unsafe {
                let e = self.ttbat_cpu.add(slot);
                core::ptr::write_volatile(&raw mut (*e).ttb0, 0);
                core::ptr::write_volatile(&raw mut (*e).ttb1, 0);
                shim::clean_range(e.cast::<u8>(), core::mem::size_of::<TtbatEntry>());
                shim::dsb_sy();
            }
        };
        if use_ppl {
            if self.with_ppl_lock(clear_ttbat).is_none() {
                /* Do not modify TTBAT or recycle this ASID without the firmware handoff lock. */
                return false;
            }
        } else {
            clear_ttbat();
        }
        {
            let mut g = self.asids.lock();
            g.clock += 1;
            let clock = g.clock;
            if let Some(r) = g.returns.get_mut(slot) {
                *r = clock;
            }
            if let Some(f) = g.fences.get_mut(slot) {
                *f = fence;
            }
            g.bitmap &= !(1u64 << slot);
        }
        self.tlbi_asid(asid);
        true
    }

    #[inline]
    pub(crate) fn tlbi_all(&self) {
        self.tlbi_count.fetch_add(1, Ordering::Relaxed);
        shim::tlbi_vmalle1os();
    }

    #[inline]
    pub(crate) fn tlbi_asid(&self, asid: u32) {
        self.tlbi_count.fetch_add(1, Ordering::Relaxed);
        shim::tlbi_aside1os(asid);
    }

    pub(crate) fn tlbi_range(&self, asid: u32, va: u64, size: u64) {
        self.tlbi_count.fetch_add(1, Ordering::Relaxed);
        if self.spec.has_flag(crate::chip::CHIP_F_PAGE_TLBI) {
            /* One `tlbi vae1os` per page, the whole ASID past 2048 pages (stock mem.rs
             * `tlbi_pages`, `PAGE_TLBI_MAX_PAGES`). */
            let first = va >> PAGE_SHIFT;
            let end = (va + size + (PAGE_SIZE as u64 - 1)) >> PAGE_SHIFT;
            if end - first > 2048 {
                shim::tlbi_aside1os(asid);
            } else {
                shim::tlbi_pages(asid, va, size);
            }
            return;
        }
        let pages = size >> PAGE_SHIFT;
        if pages >= 2048 {
            shim::tlbi_aside1os(asid);
            return;
        }
        shim::tlbi_rvae1os_range(asid, va, size);
    }
}

#[pinned_drop]
impl PinnedDrop for Uat {
    fn drop(self: Pin<&mut Self>) {
        let remap = self.adopted_l2_remap.swap(0, Ordering::AcqRel) as usize as *mut u8;
        if !remap.is_null() {
            shim::mem_unmap(remap, self.pagetables_wb);
        }
        shim::dma_free(
            self.dev,
            PAGE_SIZE,
            self.scratch_page_cpu,
            self.scratch_page_dma,
        );
        shim::dma_free(self.dev, PAGE_SIZE, self.zero_page_cpu, self.zero_page_dma);
        if !self.handoff_from_dt {
            shim::dma_free(
                self.dev,
                PAGE_SIZE,
                self.handoff_cpu.cast::<u8>(),
                self.handoff_dma,
            );
        }
        if !self.ttbat_from_dt {
            shim::dma_free(
                self.dev,
                PAGE_SIZE,
                self.ttbat_cpu.cast::<u8>(),
                self.ttbat_dma,
            );
        }
    }
}
