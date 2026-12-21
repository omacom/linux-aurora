// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! GPU UAT (MMU) management
//!
//! AGX GPUs use an MMU called the UAT, which is largely compatible with the ARM64 page table
//! format. This module manages the global MMU structures, including a shared handoff structure
//! that is used to coordinate VM management operations with the firmware, the TTBAT which points
//! to currently active GPU VM contexts, as well as the individual `Vm` operations to map and
//! unmap buffer objects into a single user or kernel address space.
//!
//! The actual page table management is in the `pt` module.
//!
//! G17 firmware does not take part in the handoff protocol. Instead, each of its two coprocessor
//! instances publishes the top-level entries it owns into its own kernel root while it boots, and
//! TTBAT contexts other than a VM's bind slot may name a VM's root. See [`UatFirmware`].

use core::fmt::Debug;
use core::mem::{size_of, ManuallyDrop};
use core::num::NonZeroUsize;
use core::ops::Range;
use core::sync::atomic::{
    fence,
    AtomicBool,
    AtomicU32,
    AtomicU64,
    AtomicU8,
    Ordering, //
};

use kernel::{
    addr::{
        PhysicalAddr, //
    },
    c_str,
    device::{
        self, //
        Bound,
    },
    dma::DmaAddress,
    drm::{
        gpuvm::{
            self,
            GpuVaAlloc,
            GpuVaFlag,
            GpuVaFlags,
            OpMap,
            OpMapRequest,
            OpMapped,
            OpRemap,
            OpRemapped,
            OpUnmap,
            OpUnmapped, //
        },
        mm,
        Registered, //
    },
    error::Result,
    io::{
        self,
        ResourceSize, //
    },
    new_mutex,
    prelude::*,
    // scatterlist::SGTable,
    static_lock_class,
    sync::{
        aref::ARef,
        lock::{
            mutex::MutexBackend,
            Guard, //
        },
        Arc,
        Mutex, //
    },
    time::{
        delay::fsleep,
        Delta,
        Instant,
        Monotonic, //
    }, //
};

use crate::debug::*;
use crate::module_parameters;
use crate::no_debug;
use crate::{
    driver::{
        self,
        AsahiDrmDevice,
        AsahiDrmDriver, //
    },
    fw,
    gem,
    mem,
    pgtable,
    slotalloc,
    util::RangeExt, //
};

// KernelMapping protection types
pub(crate) use crate::pgtable::Prot;
pub(crate) use pgtable::prot::*;

#[cfg(any(CONFIG_DRM_ASAHI_UAT_ADOPTION, CONFIG_DRM_ASAHI_G16))]
extern "C" {
    fn asahi_copy_gpu_read_once(dst: *mut u8, src: *const u8, len: usize);
}
pub(crate) use pgtable::{
    UatPageTable,
    UAT_PGBIT,
    UAT_PGMSK,
    UAT_PGSZ,
    UAT_TOP_LEVEL_SHIFT, //
};

const DEBUG_CLASS: DebugFlags = DebugFlags::Mmu;

mod bind;
mod layout;

mod lifetime;
#[cfg(CONFIG_DRM_ASAHI_M5)]
mod m5_context;
mod ppl;
#[cfg(CONFIG_DRM_ASAHI_M3_T8122)]
mod m3;
mod residency;
mod shared;
mod sparse_tile;
mod table;
#[cfg(CONFIG_DRM_ASAHI_G18)]
mod t8152;
pub(crate) use bind::PreparedUserBindBatch;
pub(crate) use lifetime::{RenderPoolMappings, VmJobGuard};
#[cfg(CONFIG_DRM_ASAHI_G18)]
pub(crate) use t8152::{validate_t8152_reserved_region, G18ExecutionContext};
/// The module-1134 name of the job guard G18 holds while a job uses a VM.
#[cfg(CONFIG_DRM_ASAHI_G18)]
pub(crate) type T8140VmJobGuard = VmJobGuard;
#[cfg(CONFIG_DRM_ASAHI_M5)]
pub(crate) use m5_context::M5ExecutionContext;
pub(crate) use residency::{
    evict_idle, idle_vm_reclaim_feature, init as residency_init, Gate as ResidencyGate, VmShrinker,
};

/// PPL magic number for the handoff region
const PPL_MAGIC: u64 = 0x4b1d000000000002;
/// The handoff magic of GPU firmware 27.2.
///
/// The G18G GFX firmware of macOS 27.2 (RTKit 3514.41.1) writes it to the
/// handoff's firmware magic while it maps the handoff region during its own
/// boot, whether or not a peer exists. It is not a PPL handshake reply (that
/// is [`PPL_MAGIC`]); 3514.0.15 writes nothing.
///
/// On G13G/G14G the same word is the 27.2 handshake: the host announces it in
/// the AP magic and the firmware answers with it (see `FirmwareWindow`).
#[cfg(any(CONFIG_DRM_ASAHI_G18, CONFIG_DRM_ASAHI_G14_V27_2))]
const FW_BOOT_MAGIC_V3: u64 = 0x4b1d000000000003;

/// Number of supported context entries in the TTBAT
const UAT_NUM_CTX: usize = 64;

/// Application contexts owned by independent logical queues. Contexts 0..4
/// and 63 remain reserved for the firmware and device-global resources.
const EXECUTION_CONTEXT_MASK: u64 = ((1u64 << 63) - 1) & !((1u64 << 5) - 1);
/// Maximum simultaneously retained logical queue contexts.
pub(crate) const MAX_EXECUTION_CONTEXTS: u32 = EXECUTION_CONTEXT_MASK.count_ones();
/// First context available for users
const UAT_USER_CTX_START: usize = 1;
/// Number of available user contexts
const UAT_USER_CTX: usize = UAT_NUM_CTX - UAT_USER_CTX_START;

/// Lower/user base VA
pub(crate) const IOVA_USER_BASE: u64 = UAT_PGSZ as u64;

/// Top-level page table entry of the upper half that holds the driver-managed kernel VA range.
const IOVA_KERN_TOP_LEVEL_INDEX: u64 = 2;

/// TTBAT context that starts out as an alias of the kernel context (with its own ASID) with
/// [`UatFirmware::PublishedRoots`].
const KERNEL_ALIAS_CTX: usize = 1;

/// How the GPU firmware shares UAT management with the driver.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) enum UatFirmware {
    /// One coprocessor that publishes its magic number in the handoff region, arbitrates the
    /// handoff lock with the driver, and acknowledges cache flush requests (G13/G14).
    Handoff,
    /// One or two coprocessor instances that never touch the handoff region (G17).
    ///
    /// Each instance has its own kernel root and writes the top-level entries below and including
    /// the driver-managed kernel window into it while it boots: the lower ones are private to the
    /// instance, and the kernel window entry points at a table that the bootloader reserved. The
    /// primary instance uses the `pagetables` root, a secondary one (A18 Pro) the root at
    /// `secondary_root_offset` in the same region; a single-instance firmware (M4 Pro) has none.
    /// TTBAT context 1 starts as an alias of the kernel context.
    PublishedRoots {
        /// Offset of the secondary instance's kernel root in the `pagetables` region.
        secondary_root_offset: Option<u64>,
    },
    /// Two coprocessor instances that never touch the handoff region and publish their roots like
    /// [`UatFirmware::PublishedRoots`], without the context-1 kernel alias (T8152/G18G, 26A428).
    ///
    /// A live firmware peer in the handoff region is refused, and the high roots are prepared,
    /// confirmed and mirrored by `mmu::t8152`.
    #[cfg(CONFIG_DRM_ASAHI_G18)]
    NoPeerRoots {
        /// Offset of the secondary instance's kernel root in the `pagetables` region.
        secondary_root_offset: u64,
    },
}

impl UatFirmware {
    /// Whether this is the T8152 no-peer firmware.
    #[inline(always)]
    const fn is_no_peer(&self) -> bool {
        #[cfg(CONFIG_DRM_ASAHI_G18)]
        if let UatFirmware::NoPeerRoots { .. } = self {
            return true;
        }
        false
    }
}

/// UAT policy of a SoC where it differs from the A18 Pro's.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) struct UatQuirks {
    /// The firmware builds its root and kernel-window tables in the no-map `pagetables` and
    /// `l2-pagetables` regions: reach tables there through a write-back mapping instead of
    /// `struct page`.
    ///
    /// Temporary: once the boot loader adds these regions to `/memory`, as m1n1 does, the
    /// regions lose `no-map` and this path goes away.
    pub(crate) reserved_tables: bool,
    // The following settings keep a SoC on the only policy it was tested with. Each one is
    // a candidate for the A18 Pro's value once a test on that SoC shows it is not needed.
    /// Write back every page-table and context-table change: the GPU table walker is not
    /// assumed to snoop the CPU caches.
    pub(crate) clean_tables: bool,
    /// Invalidate ranges one page at a time, never with range TLBI operations.
    pub(crate) page_tlbi: bool,
    /// Take the handoff lock around context-table edits. Where the firmware leaves its half of
    /// the handoff page alone, its lock bytes are not initialized and are never taken.
    pub(crate) handoff_lock: bool,
    /// Handoff "current slot" written at initialization.
    pub(crate) handoff_slot: u32,
    /// Handoff byte after the flush records written at initialization. It is 1 on T6050, where
    /// it also turns the legacy flush protocol off.
    pub(crate) handoff_unk2: u8,
    /// Store GPU-only mappings of client and kernel-lower tables as AP 0 with the access in
    /// PXN (read) and UXN (write), the form the firmware itself uses, instead of AP 2.
    pub(crate) native_gpu_permissions: bool,
    /// Keep the shared pool window and the client-private window at their original split
    /// (`hw::t8140::dynamic::LOWER`, `CLIENT_LOWER`) instead of the A18 Pro's
    /// (`WIDE_LOWER`, `WIDE_CLIENT_LOWER`), which holds the render pools of every execution
    /// context at once. The M4 Max uses the wider pool window too: with 40 cores its compute
    /// pools outgrow the largest free range of the narrow one. The M4 Pro could too.
    pub(crate) narrow_pool_window: bool,
}

impl UatQuirks {
    /// The A18 Pro and earlier policy.
    pub(crate) const DEFAULT: UatQuirks = UatQuirks {
        reserved_tables: false,
        clean_tables: false,
        page_tlbi: false,
        handoff_lock: true,
        handoff_slot: 0,
        handoff_unk2: 0,
        native_gpu_permissions: false,
        narrow_pool_window: false,
    };
}

const TTBR_VALID: u64 = 0x1; // BIT(0)
const TTBR_ASID_SHIFT: usize = 48;

/// M4's nonzero wire incarnation of a host-owned root installation.
const fn binding_wire_generation(incarnation: u64) -> u8 {
    if incarnation == 0 {
        0
    } else {
        (1 + (incarnation - 1) % 255) as u8
    }
}

/// Upper word of an application TTBAT slot naming the upper `root`, if there is one.
const fn application_ttb1(root: Option<PhysicalAddr>, asid: usize) -> u64 {
    match root {
        Some(root) => tagged_root(root, asid),
        None => 0,
    }
}

/// UAT address space geometry of a given SoC.
#[derive(Debug, Copy, Clone)]
pub(crate) struct UatGeometry {
    /// Input address bits translated by each page table root.
    pub(crate) ias: u32,
    /// Output (physical) address bits.
    pub(crate) oas: u32,
}

impl UatGeometry {
    /// Lower/user top VA
    const fn user_top(&self) -> u64 {
        1 << self.ias
    }

    /// Lower/user VA range
    pub(crate) const fn user_range(&self) -> Range<u64> {
        IOVA_USER_BASE..self.user_top()
    }

    /// Address of a special dummy page?
    pub(crate) const fn unk_page(&self) -> u64 {
        self.user_top() - 2 * UAT_PGSZ as u64
    }

    /// User VA range excluding the unk page
    pub(crate) const fn user_usable_range(&self) -> Range<u64> {
        IOVA_USER_BASE..self.unk_page()
    }

    /// Upper/kernel base VA
    const fn upper_base(&self) -> u64 {
        !(self.user_top() - 1)
    }

    /// Driver-managed kernel VA range
    pub(crate) const fn kernel_range(&self) -> Range<u64> {
        let start = self.upper_base() + (IOVA_KERN_TOP_LEVEL_INDEX << UAT_TOP_LEVEL_SHIFT);
        start..(start + (1 << UAT_TOP_LEVEL_SHIFT))
    }
}

/// A pre-allocated memory region for UAT management
struct UatRegion {
    base: PhysicalAddr,
    map: io::mem::Mem,
}

/// SAFETY: It's safe to share UAT region records across threads.
unsafe impl Send for UatRegion {}
/// SAFETY: It's safe to share UAT region records across threads.
unsafe impl Sync for UatRegion {}

/// Handoff region flush info structure
#[repr(C)]
struct FlushInfo {
    state: AtomicU64,
    addr: AtomicU64,
    size: AtomicU64,
}

/// UAT Handoff region layout
#[repr(C)]
struct Handoff {
    magic_ap: AtomicU64,
    magic_fw: AtomicU64,

    lock_ap: AtomicU8,
    lock_fw: AtomicU8,
    // Implicit padding: 2 bytes
    turn: AtomicU32,
    cur_slot: AtomicU32,
    // Implicit padding: 4 bytes
    flush: [FlushInfo; UAT_NUM_CTX + 1],

    unk2: AtomicU8,
    // Implicit padding: 7 bytes
    unk3: AtomicU64,
}

const HANDOFF_SIZE: usize = size_of::<Handoff>();

/// The no-map regions holding page tables, in [`pgtable::ReservedTables`] order. The first holds
/// the roots the firmware builds while it boots; the second is the table beneath the kernel
/// window, whose entries name the host's own tables.
const RESERVED_TABLES: [&CStr; 2] = [c"pagetables", c"l2-pagetables"];

/// The reserved table the host maps the kernel window's objects beneath.
const KERNEL_WINDOW_TABLE: usize = 1;

/// A copy of the translation memory a hibernation image does not hold: the context table and
/// the reserved tables. Allocated before the firmware stops, filled at the last step before the
/// image ([`Uat::save_reserved`]).
pub(crate) struct ReservedCopy {
    ttbs: KVVec<u8>,
    tables: KVec<KVVec<u8>>,
    /// Saved linear-mapped `pagetables` root page for `UatFirmware::Handoff` (G13/G14),
    /// where `self.inner.reserved` is `None`.
    kernel_root: Option<KVVec<u8>>,
}

/// Entries of one reserved table after a cold boot, compared with the copy.
#[derive(Debug, Default, Clone, Copy)]
pub(crate) struct ReservedMerge {
    /// Entries the firmware wrote where the copy has none.
    pub(crate) added: u32,
    /// Entries of the copy the boot did not keep, written back.
    pub(crate) restored: u32,
    /// Entries the boot set to another value than the copy.
    pub(crate) conflicts: u32,
}

/// One VM slot in the TTBAT
#[repr(C)]
struct SlotTTBS {
    ttb0: AtomicU64,
    ttb1: AtomicU64,
}

const SLOTS_SIZE: usize = UAT_NUM_CTX * size_of::<SlotTTBS>();

// We need at least page 0 (ttb0)
const PAGETABLES_SIZE: usize = UAT_PGSZ;

/// Lock-free visibility of the mapping epoch. Writers run under the GPUVM
/// exec lock; nested mutations keep cached validation unavailable until the
/// outermost mutation has finished its leaf writes and invalidations.
struct MappingEpoch {
    visible: AtomicU64,
    pending: AtomicU64,
    writers: AtomicU32,
}

impl MappingEpoch {
    fn new() -> Self {
        Self {
            visible: AtomicU64::new(0),
            pending: AtomicU64::new(0),
            writers: AtomicU32::new(0),
        }
    }
    fn snapshot(&self) -> Option<u64> {
        let value = self.visible.load(Ordering::Acquire);
        (value != u64::MAX).then_some(value)
    }
}

#[must_use = "retain until the mapping mutation and its invalidations finish"]
struct MappingMutation(Option<Arc<MappingEpoch>>);

impl Drop for MappingMutation {
    fn drop(&mut self) {
        if let Some(epoch) = self.0.as_ref() {
            if epoch.writers.fetch_sub(1, Ordering::Relaxed) == 1 {
                epoch
                    .visible
                    .store(epoch.pending.load(Ordering::Relaxed), Ordering::Release);
            }
        }
    }
}

/// Both GPUVM guards hold the VM reservation. Even a concurrent deferred BO
/// cleanup must acquire it before destroying an unlinked BO (RESV_PROTECTED).
trait UnmapBatch {
    fn inner(&mut self) -> &mut VmInner;

    fn with_deferred_tlbi(&mut self, unmap: impl FnOnce(&mut Self) -> Result) -> Result {
        // Keep cached mapping proofs unavailable until the final barrier, even
        // when a later callback fails after earlier GPUVAs have been removed.
        let _mutation = self.inner().mapping_addition();
        self.inner().deferred_tlbi = Some(KVec::new());
        let result = unmap(self);
        self.inner().flush_deferred_tlbi();
        result
    }
}

impl UnmapBatch for gpuvm::GpuVmInnerGuard<'_, VmInner> {
    fn inner(&mut self) -> &mut VmInner {
        self
    }
}

impl UnmapBatch for gpuvm::UniqueRefGpuVm<VmInner> {
    fn inner(&mut self) -> &mut VmInner {
        self.data()
    }
}

/// The most bytes of the client-private window one VM has had mapped at a time.
static CLIENT_PRIVATE_HIGH_WATER: AtomicU64 = AtomicU64::new(0);

/// See [`CLIENT_PRIVATE_HIGH_WATER`] (diagnostics).
pub(crate) fn client_private_high_water() -> u64 {
    CLIENT_PRIVATE_HIGH_WATER.load(Ordering::Relaxed)
}

/// Where client-private aliases are placed: [`layout::CLIENT_PRIVATE_RANGE`] on M5,
/// outside every Mesa window; the SoC's arena next to the shared pool window otherwise.
fn client_private_range(m5: bool, narrow_pool_window: bool) -> Range<u64> {
    if m5 {
        layout::CLIENT_PRIVATE_RANGE
    } else if narrow_pool_window {
        crate::hw::t8140::dynamic::CLIENT_LOWER
    } else {
        crate::hw::t8140::dynamic::WIDE_CLIENT_LOWER
    }
}

/// The shared window of canonical lower objects (render and compute pools and the small
/// mappings of hardware queues) next to [`client_private_range`].
fn pool_window(m5: bool, narrow_pool_window: bool) -> Range<u64> {
    if m5 {
        layout::CANONICAL_RANGE
    } else if narrow_pool_window {
        crate::hw::t8140::dynamic::LOWER
    } else {
        crate::hw::t8140::dynamic::WIDE_LOWER
    }
}

/// Inner data for a Vm instance.
struct VmInner {
    dev: driver::AsahiDevRef,
    is_kernel: bool,
    va_range: Range<u64>,
    page_table: UatPageTable,
    mapping_epoch: Option<Arc<MappingEpoch>>,
    bind_sequence: Arc<AtomicU64>,
    epoch: Option<u64>,
    mm: mm::Allocator<(), KernelMappingInner>,
    uat_inner: Arc<UatInner>,
    binding: Arc<Mutex<VmBinding>>,
    id: u64,
    /// Per-VM sparse tiles (DRM_ASAHI_BIND_SPARSE_TILE): [read-only zero,
    /// writable sink], allocated on first use.
    sparse_tiles: [Option<Arc<sparse_tile::SparseTile>>; 2],
    /// Firmware-visible shared L2 window mirrored dynamically on kernel mappings.
    #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
    firmware_window: Option<FirmwareWindow>,
    /// Accumulated TLB invalidation ranges deferred while the VM reservation is held.
    deferred_tlbi: Option<KVec<(u64, u64)>>,
}

/// Maximum number of merged ranges before a user-only flush invalidates whole ASIDs.
const DEFERRED_TLBI_MAX_RANGES: usize = 64;

/// Sorts `ranges` by address and merges overlapping or touching ones in place.
fn merge_tlbi_ranges(ranges: &mut KVec<(u64, u64)>) {
    ranges.sort_unstable_by_key(|&(iova, _)| iova);
    let mut len = 0;
    for i in 0..ranges.len() {
        let (iova, size) = ranges[i];
        if len > 0 {
            let (start, merged) = ranges[len - 1];
            let end = start.saturating_add(merged);
            if iova <= end {
                ranges[len - 1].1 = end.max(iova.saturating_add(size)) - start;
                continue;
            }
        }
        ranges[len] = (iova, size);
        len += 1;
    }
    ranges.truncate(len);
}

/// GPUVA filled from a kernel sparse tile instead of its GEM's first page.
pub(crate) const GPUVA_SPARSE_TILE: u32 = kernel::bindings::drm_gpuva_flags_DRM_GPUVA_USERBITS;

/// Whether a GPUVA carries [`GPUVA_SPARSE_TILE`].
fn is_sparse_tile(flags: GpuVaFlags) -> bool {
    u32::from(flags) & GPUVA_SPARSE_TILE != 0
}

/// GPUVA bound with `DRM_ASAHI_BIND_CACHED`: its leaves are GPU-cached, so
/// dropping them takes the uncached downgrade first.
pub(crate) const GPUVA_CACHED: u32 = kernel::bindings::drm_gpuva_flags_DRM_GPUVA_USERBITS << 1;

/// Exec-locked access to the [`VmInner`] of a GPUVM.
///
/// `GpuVm::exec_lock()` returns a `GpuVmExec`; this guard gives direct access to the driver data
/// it protects.
struct VmExecGuard(gpuvm::GpuVmExec<VmInner>);

impl core::ops::Deref for VmExecGuard {
    type Target = VmInner;

    fn deref(&self) -> &VmInner {
        self.0.unique_gpuvm.data_ref()
    }
}

impl core::ops::DerefMut for VmExecGuard {
    fn deref_mut(&mut self) -> &mut VmInner {
        self.0.unique_gpuvm.data()
    }
}

impl VmExecGuard {
    /// Mark the exact retained logical mapping after page-table restoration.
    fn set_invalidated(&mut self, addr: u64, range: u64, invalidated: bool) -> Result {
        self.0.set_invalidated(addr, range, invalidated)
    }
}

/// [`Vm::has_hole`] over one allocator: the gaps between its reservations, guards included.
/// A range the allocator cannot answer for counts as having a hole.
fn mm_has_hole<A: mm::AllocInner<T>, T>(
    alloc: &mm::Allocator<A, T>,
    size: u64,
    alignment: u64,
    range: Range<u64>,
) -> bool {
    let mut cursor = range.start;
    while cursor < range.end {
        let Ok(next) = alloc.first_overlap(cursor..range.end) else {
            return true;
        };
        let hole_end = next.as_ref().map_or(range.end, |node| node.start);
        let start = cursor.checked_next_multiple_of(alignment.max(1));
        if start.and_then(|start| start.checked_add(size)).is_some_and(|end| end <= hole_end) {
            return true;
        }
        match next {
            // The node overlaps `cursor..`, so its end is past `cursor`.
            Some(node) => cursor = node.end,
            None => return false,
        }
    }
    false
}

/// Take the exec lock of a VM's GPUVM.
fn lock_vm(
    gpuvm: &gpuvm::GpuVm<VmInner>,
    obj: Option<&gem::Object>,
    interruptible: bool,
) -> Result<VmExecGuard> {
    // SAFETY: As in the rest of this file, the `UniqueRefGpuVm` returned by `GpuVm::new()` is not
    // retained, so the exec lock is the only way to reach the VM's data.
    Ok(VmExecGuard(unsafe { gpuvm.exec_lock(obj, interruptible)? }))
}

#[cfg(any(CONFIG_DRM_ASAHI_UAT_ADOPTION, CONFIG_DRM_ASAHI_G16))]
pub(crate) struct VmReadGuard<'a>(gpuvm::GpuVmInnerGuard<'a, VmInner>);

#[cfg(any(CONFIG_DRM_ASAHI_UAT_ADOPTION, CONFIG_DRM_ASAHI_G16))]
impl VmReadGuard<'_> {
    #[cfg(CONFIG_DRM_ASAHI_G16)]
    pub(crate) fn epoch(&self) -> Option<u64> {
        self.0.epoch
    }

    #[cfg(any(
        CONFIG_DRM_ASAHI_G15,
        CONFIG_DRM_ASAHI_G16,
        CONFIG_DRM_ASAHI_M3_T8122,
        CONFIG_DRM_ASAHI_G14_V27_2,
    ))]
    pub(crate) fn covers_range(&mut self, address: u64, size: u64, read: bool, write: bool) -> bool {
        Vm::covers_range_locked(&mut self.0, address, size, read, write)
    }

    pub(crate) fn read_user(&mut self, va: u64, buf: &mut [u8]) -> Result {
        Vm::read_user_locked(&mut self.0, va, buf)
    }

    #[cfg(CONFIG_DRM_ASAHI_G16)]
    pub(crate) fn read_user_u32_batch(&mut self, vas: &[u64], out: &mut [u32]) -> Result {
        Vm::read_user_u32_batch_locked(&mut self.0, vas, out)
    }
}

/// Slot binding-related inner data for a Vm instance.
struct VmBinding {
    active_users: usize,
    binding: Option<slotalloc::Guard<SlotInner>>,
    bind_token: Option<slotalloc::SlotToken>,
    /// Nonzero M4 wire incarnation of the root currently owning this slot.
    generation: u8,
    ttb: u64,
}

/// Data associated with a VM <=> BO pairing
#[pin_data]
struct VmBoData {
    /// Highest sequence assigned to a GPUVA linked to this VM/BO pair.
    ///
    /// Map steps update this monotonically under the VM reservation before
    /// linking the GPUVA. Remap pieces keep their original sequence.
    newest_bind: AtomicU64,
    #[pin]
    segments: Mutex<Option<SgSegments>>,
}

/// Copied DMA addresses and the lease covering every alias of this VM/BO association.
/// The lease is dropped only after all aliases have been unmapped and invalidated.
struct SgSegments {
    segments: KVVec<(DmaAddress, ResourceSize)>,
    seek_index: pgtable::SegmentSeekIndex,
    _lease: kernel::drm::gem::shmem::SGLease<gem::AsahiObject>,
}

impl SgSegments {
    fn iter(&self) -> core::slice::Iter<'_, (DmaAddress, ResourceSize)> {
        self.segments.iter()
    }

    fn slice_for_offset(&mut self, offset: usize) -> (&[(DmaAddress, ResourceSize)], usize) {
        let (start, local) =
            self.seek_index
                .locate(&self.segments, offset, |&(dma_address, dma_len)| {
                    usize::try_from(dma_len)
                        .ok()
                        .map(|len| (dma_address as PhysicalAddr, len))
                });
        (&self.segments[start..], local)
    }
}

/// Kernel memory one GPUVA takes: the node that records one mapping in a VM.
const GPUVA_BYTES: u64 = size_of::<gpuvm::GpuVa<VmInner>>() as u64;

/// Preallocated resources needed to execute a VM operation.
///
/// VM operations may require allocating new GPUVA objects to track mappings.
/// To avoid allocation failures during the operation, preallocate the
/// maximum number of GPUVAs that might be needed. They are charged to the
/// memory cgroup of the task that asks for the operation and, in a VM charged
/// to a client, to that client's memory limit: a GPUVA lasts as long as the
/// mapping it records.
struct VmOpResources {
    /// Preallocated GPUVA objects for remap operations.
    ///
    /// Partial unmap requests or map requests overlapping existing mappings
    /// will trigger a remap call, which needs to register up to three VA
    /// objects (one for the new mapping, and two for the previous and next
    /// mappings).
    preallocated_gpuvas: [Option<GpuVaAlloc<VmInner>>; 3],
    /// Preallocated charge for the new mapping inserted by `sm_step_map`, taken
    /// before the operation starts so that the map step cannot fail on memory
    /// limits after modifying page tables. A recorded mapping keeps its charge
    /// in its [`VmGpuVa`]; an unused charge goes back with this.
    ///
    /// Kept separate from `split_charge` so a map strictly inside an existing
    /// mapping cannot have its remap step consume the new mapping's charge.
    gpuva_charge: Option<crate::memacct::Usage>,
    /// Preallocated charge for a deferred hole-punch unmap split, reserved before
    /// accepting the unmap into quarantine so `drain_mappings()` cannot fail with
    /// `ENOMEM` and quarantined splits cannot bypass limits.
    split_charge: Option<crate::memacct::Usage>,
}

impl VmOpResources {
    /// Three preallocated GPUVAs plus one charge for a new mapping, charged to `client` if the
    /// VM has one. Fails with ENOMEM before anything changes if the client's or the device's
    /// limit refuses it.
    fn with_gpuvas(client: Option<&Arc<crate::memacct::Client>>) -> Result<Self> {
        Self::with_gpuvas_on(&crate::memacct::LEDGER, client)
    }

    fn with_gpuvas_on(
        ledger: &'static crate::memacct::Ledger,
        client: Option<&Arc<crate::memacct::Client>>,
    ) -> Result<Self> {
        let gpuva_charge = client
            .map(|client| {
                let mut usage = crate::memacct::Usage::new(ledger, client.clone());
                usage.try_add(GPUVA_BYTES)?;
                Ok::<_, Error>(usage)
            })
            .transpose()?;
        Ok(Self {
            preallocated_gpuvas: [
                Some(GpuVaAlloc::<VmInner>::new(GFP_KERNEL_ACCOUNT)?),
                Some(GpuVaAlloc::<VmInner>::new(GFP_KERNEL_ACCOUNT)?),
                Some(GpuVaAlloc::<VmInner>::new(GFP_KERNEL_ACCOUNT)?),
            ],
            gpuva_charge,
            split_charge: None,
        })
    }

    /// No GPUVAs, for operations that only remove whole mappings.
    fn without_gpuvas() -> Self {
        Self {
            preallocated_gpuvas: [None, None, None],
            gpuva_charge: None,
            split_charge: None,
        }
    }

    /// Resources for unmapping a range.
    ///
    /// An unmap splits at most the two mappings that straddle its ends. Each split takes two
    /// GPUVAs before it knows which pieces survive and returns the unused one, so cutting the tail
    /// of one mapping and the head of the next needs three GPUVAs at the second split.
    ///
    /// No memory-limit charge is reserved here: whole-mapping and truncating unmaps never
    /// increase the node count and always succeed at the limit; an immediate hole-punch split
    /// checks limits in `sm_step_remap` before changing any page table, while a deferred
    /// hole-punch unmap reserves `split_charge` before acceptance via `reserve_split_charge()`.
    fn for_unmap() -> Result<Self> {
        Ok(Self {
            preallocated_gpuvas: [
                Some(GpuVaAlloc::<VmInner>::new(GFP_KERNEL_ACCOUNT)?),
                Some(GpuVaAlloc::<VmInner>::new(GFP_KERNEL_ACCOUNT)?),
                Some(GpuVaAlloc::<VmInner>::new(GFP_KERNEL_ACCOUNT)?),
            ],
            gpuva_charge: None,
            split_charge: None,
        })
    }

    /// Reserves one GPUVA charge for a deferred hole-punch unmap before it is accepted into
    /// quarantine, failing with `ENOMEM` if the client or device limit refuses it. Idempotent.
    pub(super) fn reserve_split_charge(
        &mut self,
        client: Option<&Arc<crate::memacct::Client>>,
    ) -> Result {
        self.reserve_split_charge_on(&crate::memacct::LEDGER, client)
    }

    fn reserve_split_charge_on(
        &mut self,
        ledger: &'static crate::memacct::Ledger,
        client: Option<&Arc<crate::memacct::Client>>,
    ) -> Result {
        if self.split_charge.is_some() {
            return Ok(());
        }
        self.split_charge = client
            .map(|client| {
                let mut usage = crate::memacct::Usage::new(ledger, client.clone());
                usage.try_add(GPUVA_BYTES)?;
                Ok::<_, Error>(usage)
            })
            .transpose()?;
        Ok(())
    }
}

struct StepContext<'ctx> {
    dev: Option<&'ctx device::Device<Bound>>,
    prot: Prot,

    /// Preallocated resources that can be used when executing the request.
    resources: &'ctx mut VmOpResources,

    /// Sequence assigned by the successful map for its related metadata.
    bind_sequence: u64,
}

impl<'ctx> StepContext<'ctx> {
    fn new(
        dev: Option<&'ctx device::Device<Bound>>,
        prot: Prot,
        resources: &'ctx mut VmOpResources,
    ) -> Result<StepContext<'ctx>> {
        Ok(Self {
            dev,
            prot,
            resources,
            bind_sequence: 0,
        })
    }

    /// Finds one of our pre-allocated VAs.
    fn preallocated_gpuva(&mut self) -> Result<GpuVaAlloc<VmInner>> {
        self.resources
            .preallocated_gpuvas
            .iter_mut()
            .find_map(|f| f.take())
            .ok_or(EINVAL)
    }

    /// Takes the preallocated charge for the mapping `sm_step_map` is about to record.
    fn preallocated_charge(&mut self) -> Option<crate::memacct::Usage> {
        self.resources.gpuva_charge.take()
    }

    /// Takes the preallocated split charge reserved for a deferred hole-punch unmap.
    fn preallocated_split_charge(&mut self) -> Option<crate::memacct::Usage> {
        self.resources.split_charge.take()
    }

    /// Returns an unused GPUVA object to the preallocated pool.
    /// If the pool is already full, the unused allocation is simply dropped.
    fn return_preallocated_gpuva(&mut self, gpuva: GpuVaAlloc<VmInner>) {
        if let Some(slot) = self
            .resources
            .preallocated_gpuvas
            .iter_mut()
            .find(|slot| slot.is_none())
        {
            *slot = Some(gpuva);
        }
    }
}

/// Per-mapping metadata that survives backing eviction and GPUVA splits.
struct VmGpuVa {
    prot: Option<Prot>,
    bind_sequence: u64,
    /// The GPUVA's charge against the VM's client, given back with the GPUVA.
    _charge: Option<crate::memacct::Usage>,
}

impl Clone for VmGpuVa {
    /// Copies the mapping metadata for a snapshot (`next_private_mapping`). The live GPUVA in
    /// the tree keeps the memory charge, so the snapshot carries none.
    fn clone(&self) -> Self {
        Self {
            prot: self.prot,
            bind_sequence: self.bind_sequence,
            _charge: None,
        }
    }
}

impl gpuvm::DriverGpuVm for VmInner {
    type Driver = AsahiDrmDriver;
    type Object = gem::Object;
    type VaData = VmGpuVa;
    type VmBoData = VmBoData;
    type SmContext<'ctx>
        = StepContext<'ctx>
    where
        Self: 'ctx;

    /// Create a new mapping.
    fn sm_step_map<'op, 'ctx>(
        &mut self,
        op: OpMap<'op, Self>,
        ctx: &mut Self::SmContext<'ctx>,
    ) -> Result<OpMapped<'op, Self>, Error> {
        let bind_sequence = self.bind_sequence.fetch_update(
            Ordering::AcqRel,
            Ordering::Acquire,
            |value| value.checked_add(1),
        ).map_err(|_| EOVERFLOW)? + 1;
        let _mutation = self.mapping_addition();
        let (map_addr, map_length) = (op.addr(), op.length() as usize);
        let mut left = op.length() as usize;
        let offset = op.gem_offset() as usize;

        let one_page = op.flags().contains(gpuvm::GpuVaFlag::REPEAT);

        if ctx.dev.is_none() {
            return Err(ENODEV);
        }
        // A live leaf in the range belongs to another mapping, such as a kernel alias in a
        // driver window: refuse before writing anything, so the rollback below never clears
        // that mapping's leaves.
        self.page_table
            .ensure_unmapped(map_addr..map_addr + map_length as u64)?;
        // T8152 (module 1134): GPUVM cannot see driver-owned KernelMappings, and G18 places
        // driver aliases in user VMs outside the VM_CREATE kernel range. Preflight the full
        // object range in the authoritative page table (EBUSY on any populated leaf) and
        // allocate every intermediate table before the first scatterlist leaf is written.
        if self.uat_inner.firmware.is_no_peer() {
            self.page_table
                .prepare_map(map_addr..map_addr.checked_add(map_length as u64).ok_or(EOVERFLOW)?)?;
        }
        if is_sparse_tile(op.flags()) {
            // Kernel tile fill: the GEM only anchors the GPUVA.
            let result = if one_page {
                self.map_sparse_tile(map_addr..map_addr + left as u64, ctx.prot)
            } else {
                Err(EINVAL)
            };
            if let Err(error) = result {
                self.rollback_failed_map(map_addr, map_length as u64);
                return Err(error);
            }
            left = 0;
        }
        // Bind preparation retained the table's backing before taking the VM reservation.
        // Never acquire the object reservation from inside the GPUVM map callback.
        let mut segments = op.vm_bo().data().segments.lock();
        let sgt = (*segments).as_mut().ok_or(EFAULT)?;
        if left > 0 {
            mod_dev_dbg!(
                self.dev,
                "MMU: map_segments: {:#x}+{:#x} [OP={}]\n",
                map_addr,
                left,
                one_page
            );
            let (slice, local_offset) = sgt.slice_for_offset(offset);
            if let Err(error) = self.page_table.map_segments(
                map_addr..(map_addr + left as u64),
                slice
                    .iter()
                    .map(|&(dma_address, dma_len)| (dma_address as PhysicalAddr, dma_len as usize)),
                local_offset,
                ctx.prot,
                one_page,
            ) {
                self.rollback_failed_map(map_addr, map_length as u64);
                return Err(error);
            }
        }

        drop(segments);
        let gpuva = match ctx.preallocated_gpuva() {
            Ok(gpuva) => gpuva,
            Err(error) => {
                self.rollback_failed_map(map_addr, map_length as u64);
                return Err(error);
            }
        };
        op.vm_bo()
            .data()
            .newest_bind
            .fetch_max(bind_sequence, Ordering::Relaxed);
        let op = op.insert(
            gpuva,
            VmGpuVa {
                prot: Some(ctx.prot),
                bind_sequence,
                _charge: ctx.preallocated_charge(),
            },
        );
        ctx.bind_sequence = bind_sequence;

        self.tlbi_contexts_naming_root(map_addr, map_length);
        Ok(op)
    }

    /// Unmap existing mapping.
    fn sm_step_unmap<'op, 'ctx>(
        &mut self,
        op: OpUnmap<'op, Self>,
        _ctx: &mut Self::SmContext<'ctx>,
    ) -> Result<OpUnmapped<'op, Self>, Error> {
        self.unmap_gpuva(op.va())?;

        let (op_unmapped, _va_removed) = op.remove();

        Ok(op_unmapped)
    }

    /// Truncate or split exisiting mapping.
    fn sm_step_remap<'op, 'ctx>(
        &mut self,
        op: OpRemap<'op, Self>,
        ctx: &mut Self::SmContext<'ctx>,
    ) -> Result<OpRemapped<'op, Self>, Error> {
        let orig_prot = op.va_to_unmap().data().prot.ok_or(EINVAL)?;
        let orig_bind_sequence = op.va_to_unmap().data().bind_sequence;
        let orig_invalidated = op.va_to_unmap().flags().contains(GpuVaFlag::INVALIDATED);
        let has_prev = op.prev().is_some();
        let has_next = op.next().is_some();

        // Only unmap the hole between prev/next, if they exist
        let unmap_start = if let Some(op) = op.prev() {
            op.addr() + op.length()
        } else {
            op.va_to_unmap().addr()
        };

        let unmap_end = if let Some(op) = op.next() {
            op.addr()
        } else {
            op.va_to_unmap().addr() + op.va_to_unmap().length()
        };

        mod_dev_dbg!(
            self.dev,
            "MMU: unmap for remap: {:#x}..{:#x} (from {:#x}:{:#x})\n",
            unmap_start,
            unmap_end,
            op.va_to_unmap().addr(),
            op.va_to_unmap().addr() + op.va_to_unmap().length()
        );

        let unmap_range = unmap_end - unmap_start;

        // GPUVM must be able to record the surviving pieces once their hole is gone from the page
        // tables, so take the allocations first. `remap()` takes one for each side and hands back
        // the one for a side that does not survive.
        let prev_gpuva = ctx.preallocated_gpuva()?;
        let next_gpuva = match ctx.preallocated_gpuva() {
            Ok(gpuva) => gpuva,
            Err(error) => {
                ctx.return_preallocated_gpuva(prev_gpuva);
                return Err(error);
            }
        };

        // Splitting one mapping into two adds a net GPUVA node. Such a mapping strictly
        // contains the operation's range, so it is the sole overlapping GPUVA and no page
        // tables have changed yet: use a split charge already reserved when a quarantined
        // unmap was accepted, or check memory limits here before unmapping anything.
        let extra_charge = if has_prev && has_next {
            match op.va_to_unmap().data()._charge.as_ref() {
                Some(charge) => match ctx.preallocated_split_charge() {
                    Some(preallocated) => Some(preallocated),
                    None => match charge.try_fork(GPUVA_BYTES) {
                        Ok(forked) => Some(forked),
                        Err(error) => {
                            ctx.return_preallocated_gpuva(prev_gpuva);
                            ctx.return_preallocated_gpuva(next_gpuva);
                            return Err(error);
                        }
                    },
                },
                None => None,
            }
        } else {
            None
        };

        let _mutation = self.mapping_mutation();
        if orig_invalidated {
            self.page_table
                .discard_partial_map(unmap_start..unmap_end)?;
        } else {
            // A cached (DRM_ASAHI_BIND_CACHED) VA drops the hole's GPU-cached
            // leaves through the uncached downgrade before unmapping;
            // surviving pieces keep `orig_prot`.
            if orig_prot.is_gpu_cached() {
                if let Err(err) = self
                    .page_table
                    .reprot_pages(unmap_start..unmap_end, orig_prot.as_uncached())
                {
                    dev_err!(
                        self.dev.as_ref(),
                        "MMU: cached downgrade {:#x}:{:#x} failed: {:?}\n",
                        unmap_start,
                        unmap_end,
                        err
                    );
                    return Err(err);
                }
                if let Some(asid) = self.slot() {
                    mem::sync();
                    self.tlbi_range(asid as u8, unmap_start, unmap_range as usize);
                    mem::sync();
                }
                mem::sync();
                self.tlbi_contexts_naming_root(unmap_start, unmap_range as usize);
            }
            self.page_table.unmap_pages(unmap_start..unmap_end)?;
        }

        self.invalidate_or_defer(unmap_start, unmap_range);

        // One surviving piece inherits the removed node's charge (net zero once
        // `remap_ret.unmapped_va` drops below); if both pieces survive, the second
        // takes the extra charge admitted above.
        let inherited_charge = (has_prev || has_next)
            .then(|| {
                op.va_to_unmap()
                    .data()
                    ._charge
                    .as_ref()
                    .map(crate::memacct::Usage::transfer_copy)
            })
            .flatten();
        let (prev_charge, next_charge) = match (has_prev, has_next) {
            (true, true) => (inherited_charge, extra_charge),
            (true, false) => (inherited_charge, None),
            (false, true) => (None, inherited_charge),
            (false, false) => (None, None),
        };
        let (op_remapped, remap_ret) = op.remap(
            [prev_gpuva, next_gpuva],
            VmGpuVa {
                prot: Some(orig_prot),
                bind_sequence: orig_bind_sequence,
                _charge: prev_charge,
            },
            VmGpuVa {
                prot: Some(orig_prot),
                bind_sequence: orig_bind_sequence,
                _charge: next_charge,
            },
        );

        if let Some(unused_va) = remap_ret.unused_va {
            ctx.return_preallocated_gpuva(unused_va);
        }
        drop(remap_ret.unmapped_va);

        Ok(op_remapped)
    }
}

impl VmInner {
    /// Fill `range` from the kernel sparse tile for `prot`: the global zero
    /// tile for read-only fills, this VM's own sink for writable ones (never
    /// shared, so discarded writes cannot be read by another VM). The caller
    /// holds the mapping mutation guard.
    fn map_sparse_tile(&mut self, range: Range<u64>, prot: Prot) -> Result {
        let tile = self.sparse_tile(prot)?;
        self.page_table.map_tiled(range, &tile, prot)
    }

    /// The sparse tile [`Self::map_sparse_tile`] uses for `prot`, allocated if this VM has none.
    fn sparse_tile(&mut self, prot: Prot) -> Result<Arc<sparse_tile::SparseTile>> {
        let kind = usize::from(prot != PROT_GPU_SHARED_RO);
        if let Some(tile) = &self.sparse_tiles[kind] {
            return Ok(tile.clone());
        }
        let tile = sparse_tile::SparseTile::new()?;
        // Before any leaf names it, so that a GPU that does not snoop reads the zeroes.
        tile.clean_poc();
        self.sparse_tiles[kind] = Some(tile.clone());
        Ok(tile)
    }

    /// Remove hardware leaves for one complete user GPUVA without allocating.
    fn unmap_gpuva(&mut self, va: &gpuvm::GpuVa<Self>) -> Result {
        mod_dev_dbg!(
            self.dev,
            "MMU: unmap: {:#x}:{:#x}\n",
            va.addr(),
            va.length()
        );

        let _mutation = self.mapping_mutation();
        if va.flags().contains(GpuVaFlag::INVALIDATED) {
            self.page_table
                .discard_partial_map(va.addr()..(va.addr() + va.length()))?;
        } else {
            // A cached (DRM_ASAHI_BIND_CACHED) VA drops its GPU-cached leaves
            // through the uncached downgrade before they are unmapped — the
            // same teardown `remap_uncached_only` gives kernel mappings.
            if u32::from(va.flags()) & GPUVA_CACHED != 0 {
                let prot = va.data().prot.unwrap_or(PROT_GPU_SHARED_RW);
                let va_end = va.addr() + va.length();
                if let Err(err) = self
                    .page_table
                    .reprot_pages(va.addr()..va_end, prot.as_uncached())
                {
                    dev_err!(
                        self.dev.as_ref(),
                        "MMU: cached downgrade {:#x}:{:#x} failed: {:?}\n",
                        va.addr(),
                        va_end,
                        err
                    );
                    return Err(err);
                }
                if let Some(asid) = self.slot() {
                    mem::sync();
                    self.tlbi_range(asid as u8, va.addr(), va.length() as usize);
                    mem::sync();
                }
                mem::sync();
                self.tlbi_contexts_naming_root(va.addr(), va.length() as usize);
            }
            self.page_table
                .unmap_pages(va.addr()..(va.addr() + va.length()))?;
        }

        self.invalidate_or_defer(va.addr(), va.length());

        Ok(())
    }

    /// A failed map has no GPUVA owner to retain its backing or remove its leaves.
    /// GPUVM has already split or removed overlaps throughout this operation's range.
    fn rollback_failed_map(&mut self, addr: u64, size: u64) {
        // Include the current segment: map_pages can fail after writing some of its leaves.
        // The checked GPUVM operation supplies an aligned range without overflow.
        let result = self.page_table.discard_partial_map(addr..addr + size);
        self.finish_failed_map(addr, size as usize);
        if let Err(error) = result {
            dev_err!(
                self.dev.as_ref(),
                "Could not discard failed mapping: {:?}\n",
                error
            );
        }
    }

    /// Complete discarded stores and invalidate both the legacy bound slot and
    /// every M4/G17 context naming this root. Call only after releasing PPL.
    fn finish_failed_map(&self, addr: u64, size: usize) {
        if self.uat_inner.firmware == UatFirmware::Handoff {
            if let Some(asid) = self.slot() {
                mem::sync();
                self.tlbi_range(asid as u8, addr, size);
                mem::sync();
            }
        }
        self.tlbi_contexts_naming_root(addr, size);
    }

    /// Record a TLB invalidation range for batched flushing, or issue it immediately.
    fn invalidate_or_defer(&mut self, iova: u64, size: u64) {
        if let Some(ref mut ranges) = self.deferred_tlbi {
            if ranges.push((iova, size), GFP_KERNEL).is_ok() {
                return;
            }
        }
        if let Some(asid) = self.slot() {
            mem::sync();
            self.tlbi_range(asid as u8, iova, size as usize);
            mem::sync();
        }
        self.tlbi_contexts_naming_root(iova, size as usize);
    }

    /// Flush all TLB invalidation ranges accumulated under the VM reservation. Above
    /// [`DEFERRED_TLBI_MAX_RANGES`] merged ranges, none of them in the upper half (whose leaves
    /// may be global), each ASID is invalidated whole instead, as arm64 does above
    /// `MAX_DVM_OPS`.
    fn flush_deferred_tlbi(&mut self) {
        let mut ranges = match self.deferred_tlbi.take() {
            Some(r) => r,
            None => return,
        };
        if ranges.is_empty() {
            return;
        }
        merge_tlbi_ranges(&mut ranges);
        let whole = ranges.len() > DEFERRED_TLBI_MAX_RANGES
            && ranges.last().is_some_and(|&(iova, size)| {
                !mem::may_be_global(iova.saturating_add(size).saturating_sub(1) as usize)
            });
        let slot = self.slot();
        if let Some(asid) = slot {
            mem::sync();
            if whole {
                mem::tlbi_asid(asid as u8);
            } else {
                for &(iova, size) in ranges.iter() {
                    self.tlbi_range(asid as u8, iova, size as usize);
                }
            }
            mem::sync();
        }
        let contexts = match self.uat_inner.firmware {
            UatFirmware::Handoff if !self.uat_inner.m4_adopted => {
                mem::sync();
                return;
            }
            _ => self
                .uat_inner
                .lock()
                .contexts_naming_root(self.ttb(), self.uat_inner.m4_adopted),
        };
        mem::sync();
        if contexts != 0 {
            let no_peer = self.uat_inner.firmware.is_no_peer();
            for ctx in 0..UAT_NUM_CTX {
                if contexts & (1 << ctx) != 0 {
                    if whole {
                        if slot != Some(ctx as u32) {
                            mem::tlbi_asid(ctx as u8);
                        }
                        continue;
                    }
                    for &(iova, size) in ranges.iter() {
                        if no_peer {
                            mem::tlbi_range(ctx as u8, iova as usize, size as usize);
                        } else {
                            mem::tlbi_range_or_asid(ctx as u8, iova as usize, size as usize);
                        }
                    }
                }
            }
            mem::sync();
        }
    }

    /// A mutation that only maps addresses nothing maps yet: GPUVM runs the unmap and remap
    /// steps for any overlap first, and those are full mutations. Every range a cached proof
    /// covers stays mapped, so the epoch keeps its value and the proofs stay valid; cached
    /// validation still pauses until the leaf writes finish.
    fn mapping_addition(&mut self) -> MappingMutation {
        let state = self.mapping_epoch.clone();
        if let Some(state) = state.as_ref() {
            state.writers.fetch_add(1, Ordering::Relaxed);
            state.visible.swap(u64::MAX, Ordering::AcqRel);
        }
        MappingMutation(state)
    }

    fn mapping_mutation(&mut self) -> MappingMutation {
        let state = self.mapping_epoch.clone();
        if let Some(state) = state.as_ref() {
            state.writers.fetch_add(1, Ordering::Relaxed);
            state.visible.swap(u64::MAX, Ordering::AcqRel);
            self.epoch = self.epoch.and_then(|epoch| epoch.checked_add(1));
            state
                .pending
                .store(self.epoch.unwrap_or(u64::MAX), Ordering::Relaxed);
        }
        MappingMutation(state)
    }

    /// Returns the slot index, if this VM is bound.
    fn slot(&self) -> Option<u32> {
        if self.is_kernel {
            // The GFX ASC does not care about the ASID. Pick an arbitrary one.
            // TODO: This needs to be a persistently reserved ASID once we integrate
            // with the ARM64 kernel ASID machinery to avoid overlap.
            Some(0)
        } else {
            // We don't check whether we lost the slot, which could cause unnecessary
            // invalidations against another Vm. However, this situation should be very
            // rare (e.g. a Vm lost its slot, which means 63 other Vms bound in the
            // interim, and then it gets killed / drops its mappings without doing any
            // final rendering). Anything doing active maps/unmaps is probably also
            // rendering and therefore likely bound.
            self.binding
                .lock()
                .bind_token
                .as_ref()
                .map(|token| token.last_slot() + UAT_USER_CTX_START as u32)
        }
    }

    /// Returns the translation table base for this Vm
    fn ttb(&self) -> u64 {
        self.page_table.ttb()
    }

    /// Invalidate a VA range of this Vm's address space in the TLB of one ASID.
    fn tlbi_range(&self, asid: u8, iova: u64, size: usize) {
        match self.uat_inner.firmware {
            UatFirmware::Handoff => mem::tlbi_range(asid, iova as usize, size),
            UatFirmware::PublishedRoots { .. } => {
                mem::tlbi_range_or_asid(asid, iova as usize, size)
            }
            // T8152: the per-page range encoding module 1134 issues.
            #[cfg(CONFIG_DRM_ASAHI_G18)]
            UatFirmware::NoPeerRoots { .. } => mem::tlbi_range(asid, iova as usize, size),
        }
    }

    /// Invalidate a VA range in every TTBAT context that names this Vm's root as its lower half.
    ///
    /// With [`UatFirmware::PublishedRoots`], contexts other than a Vm's bind slot name its root
    /// (the kernel lower root sits in contexts 0 and 1 and has no slot at all), so a mapping
    /// change must reach all of them. Adopted M4 roots also remain in the TTBAT after a bind
    /// lease is dropped, until the slot is reassigned or the root is destroyed. Include those
    /// contexts before allowing an unmapped object's backing to be released.
    fn tlbi_contexts_naming_root(&self, iova: u64, size: usize) {
        if self.uat_inner.firmware == UatFirmware::Handoff && !self.uat_inner.m4_adopted {
            mem::sync();
            return;
        }

        let contexts = self
            .uat_inner
            .lock()
            .contexts_naming_root(self.ttb(), self.uat_inner.m4_adopted);
        self.tlbi_context_mask(iova, size, contexts);
    }

    /// Invalidate a VA range in every TTBAT context that names this Vm's root in either half: a
    /// kernel upper mapping reaches the firmware contexts and every execution context, a kernel
    /// lower one the contexts that still name the kernel lower root.
    fn tlbi_contexts_naming_root_in_either_half(&self, iova: u64, size: usize) {
        if self.uat_inner.firmware == UatFirmware::Handoff {
            return;
        }

        let contexts = self
            .uat_inner
            .lock()
            .contexts_naming_root_in_either_half(self.ttb());
        self.tlbi_context_mask(iova, size, contexts);
    }

    fn tlbi_context_mask(&self, iova: u64, size: usize, contexts: u64) {
        // Complete new leaves even if no context currently names this root:
        // a later context can publish it without repeating the map operation.
        // DMB orders accesses but does not complete stores before TLBI; the
        // GPU uses outer-shareable invalidation and the barrier covers it.
        mem::sync();
        if contexts == 0 {
            return;
        }
        let no_peer = self.uat_inner.firmware.is_no_peer();
        for ctx in 0..UAT_NUM_CTX {
            if contexts & (1 << ctx) != 0 {
                if no_peer {
                    mem::tlbi_range(ctx as u8, iova as usize, size);
                } else {
                    mem::tlbi_range_or_asid(ctx as u8, iova as usize, size);
                }
            }
        }
        mem::sync();
    }

    /// Map an `mm::Node` representing an mapping in VA space.
    fn map_node(&mut self, node: &mm::Node<(), KernelMappingInner>, prot: Prot) -> Result {
        let end = node
            .start()
            .checked_add(node.mapped_size as u64)
            .ok_or(EOVERFLOW)?;
        let _mutation = self.mapping_mutation();
        // Allocate detached RAM tables before excluding the firmware. The shadow L2 is not
        // the reserved shared-L2; only final leaf stores below already linked L3s are live.
        self.page_table.prepare_driver_map(node.start()..end)?;
        let uat_inner = self.uat_inner.clone();
        let handoff = uat_inner.lock_m4_upper(self.is_kernel)?;
        // Refuse a range holding another mapping's leaves before writing anything: the
        // discard below clears the whole range.
        if let Err(error) = self.page_table.ensure_unmapped(node.start()..end) {
            drop(handoff);
            return Err(error);
        }
        let result = self.map_node_prepared(node, prot);
        #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
        let result = result.and_then(|()| self.sync_firmware_window(node.start()..end));
        let discard = if result.is_err() {
            // Rollback still changes live leaves and must remain under the PPL lease.
            self.page_table.discard_partial_map(node.start()..end)
        } else {
            Ok(())
        };
        // The M4 handoff guard owns UatShared's mutex. Invalidation follows its release.
        drop(handoff);
        if result.is_err() {
            self.finish_failed_map(node.start(), node.mapped_size);
        } else {
            self.tlbi_contexts_naming_root(node.start(), node.mapped_size);
        }
        if let Err(error) = discard {
            if self.uat_inner.m4_adopted {
                // The caller retains its node and backing when this latch is set.
                self.uat_inner.failed.store(true, Ordering::Release);
            }
            dev_err!(
                self.dev.as_ref(),
                "Could not discard failed kernel mapping: {:?}\n",
                error
            );
        }
        result
    }

    /// Install only into the empty range reserved by `map_node`.
    fn map_node_prepared(&mut self, node: &mm::Node<(), KernelMappingInner>, prot: Prot) -> Result {
        let iova = node.start();
        let mut segments = node
            .bo
            .as_ref()
            .ok_or(EINVAL)?
            .get()?
            .data()
            .segments
            .lock();

        if let Some(segments) = &mut *segments {
            if node.mapped_size > 0 {
                mod_dev_dbg!(
                    self.dev,
                    "MMU: map_node_prepared: {:#x}+{:#x}\n",
                    iova,
                    node.mapped_size
                );
                let (slice, local_offset) = segments.slice_for_offset(node.offset);
                self.page_table.map_segments(
                    iova..(iova + node.mapped_size as u64),
                    slice.iter().map(|&(dma_address, dma_len)| {
                        (dma_address as PhysicalAddr, dma_len as usize)
                    }),
                    local_offset,
                    prot,
                    false,
                )?;
            }
        }

        // The caller invalidates negative translations after releasing its PPL lease.
        Ok(())
    }

    /// Mirrors any newly allocated kernel-window L2 tables covering `range` into the attached
    /// firmware `shared_l2` page before the mapping is returned to callers.
    #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
    fn sync_firmware_window(&mut self, range: Range<u64>) -> Result {
        if !self.is_kernel {
            return Ok(());
        }
        let shadow_root = self.page_table.ttb();
        let kernel_range = self.va_range.clone();
        if let Some(window) = self.firmware_window.as_mut() {
            window.sync_range(shadow_root, kernel_range, range)?;
        }
        Ok(())
    }
}

/// Shared reference to a virtual memory address space ([`Vm`]).
#[derive(Clone)]
pub(crate) struct Vm {
    device_binding: Arc<crate::binding::Gate>,
    dev: ARef<device::Device>,
    id: u64,
    /// The range reserved for kernel-managed objects at creation.
    #[cfg_attr(not(any(CONFIG_DRM_ASAHI_M5, CONFIG_DRM_ASAHI_G18)), allow(dead_code))]
    kernel_range: Range<u64>,
    mapping_epoch: Option<Arc<MappingEpoch>>,
    /// Created by an M5 GPU's UAT ([`Uat::is_m5`]).
    m5: bool,
    bind_sequence: Arc<AtomicU64>,
    lifetime: Option<Arc<lifetime::VmLifetime>>,
    residency: Option<Arc<residency::Gate>>,
    shared_bindings: Option<Arc<shared::SharedBindings>>,
    status: Option<Arc<crate::g17::status::VmStatus>>,
    /// The memory accounting of the client that created this VM, which kernel memory sized
    /// by that client's requests is charged to. `None` for kernel VMs.
    memory: Option<Arc<crate::memacct::Client>>,
    gpuvm: ARef<gpuvm::GpuVm<VmInner>>,
    dummy_obj: ARef<gem::Object>,
    binding: Arc<Mutex<VmBinding>>,
    /// Bytes of the client-private window ([`Vm::client_private_range`]) this VM has mapped.
    private_bytes: Arc<AtomicU64>,
    /// [`UatQuirks::narrow_pool_window`].
    narrow_pool_window: bool,
    /// The UAT this VM was created on, the same one [`VmInner`] holds. Kept here so that
    /// [`Vm::mark_binding_published`] reaches it without the VM reservation.
    uat_inner: Arc<UatInner>,
    /// [`UatInner::client_epoch`] when this VM was created.
    firmware_epoch: u32,
}
no_debug!(Vm);

/// An application TTBAT identity retained by a logical queue and its jobs.
/// The root lease is dropped before the VM, so no page table can be freed
/// while an active context still names it. Installed firmware queues retain
/// this object through replacement retirement or processor stop; a consumed
/// closed-scheduler release may return its root identity while keeping storage.
pub(crate) struct ExecutionContext {
    root: ExecutionRoot,
    vm: Vm,
}

/// One published command's claim on its context's hardware identity, held
/// until the command retires exactly.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ContextPin {
    pub(crate) id: u8,
    pub(crate) generation: u64,
}

struct ExecutionRoot {
    released: AtomicBool,
    inner: Arc<UatInner>,
    id: u8,
    generation: u8,
    /// [`UatInner::firmware_epoch`] when this root was published. A later
    /// rebuild of the firmware has already cleared the slot.
    epoch: u32,
    low: u64,
    high: u64,
}

impl ExecutionContext {
    /// The firmware was booted afresh after this context was published: its slot was cleared
    /// before that boot and may have a new owner.
    pub(crate) fn outlived_firmware(&self) -> bool {
        self.root.inner.firmware_epoch.load(Ordering::Acquire) != self.root.epoch
    }
    pub(crate) fn id(&self) -> u32 {
        self.root.id.into()
    }
    pub(crate) fn generation(&self) -> u8 {
        self.root.generation
    }
    /// Claim the context's hardware identity for one published command until
    /// it retires exactly.
    pub(crate) fn pin(&self) -> Result<ContextPin> {
        Ok(ContextPin {
            id: self.root.id,
            generation: self.root.generation.into(),
        })
    }

    pub(crate) fn unpin(&self, _pin: ContextPin) {}

    pub(crate) fn vm(&self) -> &Vm {
        &self.vm
    }

    /// Called only after the closed scheduler's release was consumed and all
    /// its commands retired. Installed storage may outlive this root lease.
    pub(crate) fn release(&self) {
        self.root.release();
    }

    /// Takes a hold on this context's identity for a firmware-visible record that names
    /// it. `fence` reports the firmware progress to wait for once the last hold drops.
    pub(crate) fn hold(&self, fence: fn() -> u64) -> Result<Arc<ContextHold>> {
        let hold = Arc::new(
            ContextHold {
                inner: self.root.inner.clone(),
                id: self.root.id,
                seen: AtomicBool::new(false),
                fence,
            },
            GFP_KERNEL,
        )?;
        self.root.inner.lock().context_holds[usize::from(self.root.id)] += 1;
        Ok(hold)
    }

    pub(crate) fn is_current(&self) -> bool {
        let inner = self.root.inner.lock();
        if self.root.released.load(Ordering::Acquire) {
            return false;
        }
        let roots = &inner.ttbs()[usize::from(self.root.id)];
        roots.ttb0.load(Ordering::Acquire) == self.root.low
            && roots.ttb1.load(Ordering::Acquire) == self.root.high
    }
}

impl ExecutionRoot {
    fn release(&self) {
        if self.released.swap(true, Ordering::AcqRel) {
            return;
        }
        let id = usize::from(self.id);
        // The firmware was rebuilt after this root was published: the context
        // table was already cleared. Do not touch a slot a new client may own.
        if self.inner.firmware_epoch.load(Ordering::Acquire) != self.epoch {
            return;
        }
        let release = {
            let inner = self.inner.lock();
            if self.inner.firmware_epoch.load(Ordering::Acquire) != self.epoch {
                return;
            }
            inner.handoff_lock();
            let roots = &inner.ttbs()[id];
            let low = roots.ttb0.load(Ordering::Acquire);
            let high = roots.ttb1.load(Ordering::Acquire);
            let owned = low == self.low && high == self.high;
            if owned {
                roots.ttb0.store(0, Ordering::Release);
                roots.ttb1.store(0, Ordering::Release);
                inner.publish_slot(id);
            }
            inner.handoff_unlock();
            owned || (low == 0 && high == 0)
        };
        if release {
            mem::sync();
            mem::tlbi_asid(self.id);
            mem::sync();
            let mut inner = self.inner.lock();
            inner.context_clock += 1;
            inner.context_returns[id] = inner.context_clock;
            inner.execution_contexts &= !(1u64 << id);
        } else {
            pr_err!(
                "MMU: application context {} changed owners while leased\n",
                id
            );
        }
    }
}

impl Drop for ExecutionRoot {
    fn drop(&mut self) {
        self.release();
    }
}

/// A firmware-visible record (a queue record, a work list keyed by context) that names an
/// application context. The TTBAT root goes with [`ExecutionContext::release`], but while a
/// hold remains the identity is handed to a new owner only if no other context is free.
/// Once the firmware saw the identity, the last hold fences it: it is reused only after the
/// firmware shows the progress the hold's fence source reported when it dropped.
pub(crate) struct ContextHold {
    inner: Arc<UatInner>,
    id: u8,
    seen: AtomicBool,
    fence: fn() -> u64,
}

impl ContextHold {
    /// The firmware may have seen the identity.
    pub(crate) fn mark_seen(&self) {
        self.seen.store(true, Ordering::Release);
    }
}

impl Drop for ContextHold {
    fn drop(&mut self) {
        let fence = if self.seen.load(Ordering::Acquire) { (self.fence)() } else { 0 };
        let id = usize::from(self.id);
        let mut inner = self.inner.lock();
        inner.context_holds[id] = inner.context_holds[id].saturating_sub(1);
        inner.context_fences[id] = inner.context_fences[id].max(fence);
        if inner.context_holds[id] == 0 && inner.execution_contexts & (1u64 << id) == 0 {
            inner.context_clock += 1;
            inner.context_returns[id] = inner.context_clock;
        }
    }
}

/// Slot data for a [`Vm`] slot (nothing, we only care about the indices).
pub(crate) struct SlotInner();

impl slotalloc::SlotItem for SlotInner {
    type Data = ();
}

/// Represents a single user of a binding of a [`Vm`] to a slot.
///
/// The number of users is counted, and the slot will be freed when it drops to 0.
#[derive(Debug)]
pub(crate) struct VmBind(Vm, u32);

impl VmBind {
    /// Returns the slot that this `Vm` is bound to.
    pub(crate) fn slot(&self) -> u32 {
        self.1
    }

    /// Stable firmware wire incarnation for this active root lease; zero is unbound.
    pub(crate) fn generation(&self) -> u8 {
        self.0.binding.lock().generation
    }
}

impl Drop for VmBind {
    fn drop(&mut self) {
        let mut binding = self.0.binding.lock();

        assert_ne!(binding.active_users, 0);
        binding.active_users -= 1;
        mod_pr_debug!(
            "MMU: slot {} active users {}\n",
            self.1,
            binding.active_users
        );
        if binding.active_users == 0 {
            binding.binding = None;
        }
    }
}

impl Clone for VmBind {
    fn clone(&self) -> VmBind {
        let mut binding = self.0.binding.lock();

        binding.active_users += 1;
        mod_pr_debug!(
            "MMU: slot {} active users {}\n",
            self.1,
            binding.active_users
        );
        VmBind(self.0.clone(), self.1)
    }
}

/// A mapping BO reference released under the immediate-mode GPUVA lock.
/// Retain the owner until deferred cleanup completes, including its final BO.
struct MappingBo {
    bo: Option<ARef<gpuvm::GpuVmBo<VmInner>>>,
    owner: ARef<gpuvm::GpuVm<VmInner>>,
}
impl MappingBo {
    fn new(bo: ARef<gpuvm::GpuVmBo<VmInner>>, owner: ARef<gpuvm::GpuVm<VmInner>>) -> Self {
        Self {
            bo: Some(bo),
            owner,
        }
    }
    fn get(&self) -> Result<&gpuvm::GpuVmBo<VmInner>> {
        self.bo.as_deref().ok_or(EINVAL)
    }
}
impl Drop for MappingBo {
    fn drop(&mut self) {
        let Some(bo) = self.bo.take() else {
            return;
        };
        let raw = ARef::into_raw(bo);
        // SAFETY: GpuVmBo is repr(C) with drm_gpuvm_bo first. into_raw
        // transfers one live reference. Every Vm here uses IMMEDIATE_MODE;
        // deferred put selects its GPUVA lock and retains cleanup ownership.
        unsafe {
            kernel::bindings::drm_gpuvm_bo_put_deferred(
                raw.as_ptr().cast::<kernel::bindings::drm_gpuvm_bo>(),
            )
        };
        self.owner.deferred_cleanup();
    }
}

/// Inner data required for an object mapping into a [`Vm`].
pub(crate) struct KernelMappingInner {
    // Drop order matters:
    // - Deferred-put the GpuVmBo under its immediate-mode GPUVA lock
    // - Drop the GEM BO next, since BO free can take the resv lock itself
    // - Drop the owner GpuVm last, since that again can take resv locks when the refcount drops to 0
    bo: Option<MappingBo>,
    _gem: Option<gem::KernelMappingPin>,
    owner: ARef<gpuvm::GpuVm<VmInner>>,
    uat_inner: Arc<UatInner>,
    prot: Prot,
    offset: usize,
    mapped_size: usize,
    /// The owning VM's count of client-private bytes, for a mapping placed in that window.
    private: Option<Arc<AtomicU64>>,
}

/// A kernel CPU mapping of a timestamp buffer's GEM backing. Dropping it takes the object's
/// reservation lock, so it must not be dropped where fence producers run.
pub(crate) struct TimestampVmap(kernel::drm::gem::shmem::VMapOwned<gem::AsahiObject>);

impl TimestampVmap {
    pub(crate) fn new(gem: &gem::Object) -> Result<Self> {
        Ok(Self(gem.owned_vmap::<0>()?))
    }

    fn size(&self) -> usize {
        use kernel::drm::gem::BaseObject;
        self.0.owner().size()
    }

    /// Reads the naturally aligned timestamp at byte `offset` of the GEM object.
    pub(crate) fn read(&self, offset: usize) -> Option<u64> {
        let end = offset.checked_add(size_of::<u64>())?;
        if end > self.size() || offset % size_of::<u64>() != 0 {
            return None;
        }
        // SAFETY: The complete aligned extent was checked above, inside this pinned vmap.
        let source = unsafe { &*self.0.addr.cast::<u8>().add(offset).cast::<AtomicU64>() };
        Some(u64::from_le(source.load(Ordering::Acquire)))
    }

    /// Writes a timestamp at byte `offset` of the GEM object. Aligned results use a complete
    /// atomic store; byte stores support unaligned destinations without creating mutable
    /// aliases. An unaligned complete timestamp is not atomic. Out-of-range offsets are refused
    /// when the destination is prepared, and ignored here.
    pub(crate) fn write(&self, offset: usize, value: u64) {
        if offset
            .checked_add(size_of::<u64>())
            .is_none_or(|end| end > self.size())
        {
            return;
        }
        // Completion runs in task context. Bindings of the same BO share this lock,
        // so aligned u64 and overlapping unaligned byte stores never race in Rust.
        let _guard = self.0.owner().timestamp_lock.lock();
        let base = self.0.addr.cast::<u8>();
        // SAFETY: The complete extent was checked above, inside this pinned vmap.
        let pointer = unsafe { base.add(offset) };
        if pointer as usize % core::mem::align_of::<AtomicU64>() == 0 {
            // SAFETY: All eight bytes were checked above; the vmap pins the backing.
            // A naturally aligned query result becomes available in one complete store.
            let destination = unsafe { &*pointer.cast::<AtomicU64>() };
            destination.store(value.to_le(), Ordering::Relaxed);
        } else {
            for (index, byte) in value.to_le_bytes().into_iter().enumerate() {
                // SAFETY: The complete eight-byte extent was checked above. The owned
                // vmap pins its backing; byte atomics permit unaligned and overlapping
                // timestamp destinations without mutable slice aliases.
                let destination = unsafe { &*base.add(offset + index).cast::<AtomicU8>() };
                destination.store(byte, Ordering::Relaxed);
            }
        }
        // A CPU-retired query can be consumed by a later GPU command. WRITEBACK
        // objects use a cacheable vmap, while GPU mappings need not snoop that cache.
        // Publish the bytes before signalling the completion fence or queue frontier.
        if self.0.owner().is_writeback() {
            crate::pgtable::clean_poc(pointer, size_of::<u64>());
        }
        crate::pgtable::poc_barrier();
    }
}

/// An object mapping into a [`Vm`], which reserves the address range from use by other mappings.
pub(crate) struct KernelMapping(ManuallyDrop<mm::Node<(), KernelMappingInner>>);

impl KernelMapping {
    /// Returns the IOVA base of this mapping
    pub(crate) fn iova(&self) -> u64 {
        self.0.start()
    }

    /// Returns the size of this mapping in bytes
    pub(crate) fn size(&self) -> usize {
        self.0.mapped_size
    }

    /// Returns the IOVA base of this mapping
    pub(crate) fn iova_range(&self) -> Range<u64> {
        self.0.start()..(self.0.start() + self.0.mapped_size as u64)
    }

    /// Whether the UAT tracks which TTBAT contexts name each root (published roots), so that
    /// [`Self::publish_to_contexts`] reaches every context that can walk this mapping. Under the
    /// handoff the caller keeps its own invalidation.
    pub(crate) fn tracks_contexts(&self) -> bool {
        self.0.uat_inner.firmware != UatFirmware::Handoff
    }

    /// Publishes this mapping's page-table updates to every TTBAT context whose lower or upper
    /// half names the owner's root. Call once the mapping set is complete, before work naming it
    /// becomes visible.
    pub(crate) fn publish_to_contexts(&self) {
        self.0
            .owner
            .lock_inner()
            .tlbi_contexts_naming_root_in_either_half(self.iova(), self.size());
    }

    /// Resolves a byte in this retained mapping without creating page tables.
    pub(crate) fn translate_offset(&self, offset: usize) -> Result<u64> {
        if offset >= self.size() {
            return Err(EINVAL);
        }
        let address = self.iova().checked_add(offset as u64).ok_or(EOVERFLOW)?;
        self.0.owner.lock_inner().page_table.translate_iova(address)
    }

    /// The GEM object offset of the timestamp at `offset` in this mapping, whose complete
    /// extent lies inside both the mapping and the object.
    pub(crate) fn timestamp_offset(&self, offset: usize) -> Result<usize> {
        use kernel::drm::gem::BaseObject;
        let gem = self.0._gem.as_ref().ok_or(EINVAL)?;
        if offset.checked_add(size_of::<u64>()).ok_or(EOVERFLOW)? > self.size() {
            return Err(ERANGE);
        }
        let start = self.0.offset.checked_add(offset).ok_or(EOVERFLOW)?;
        let end = start.checked_add(size_of::<u64>()).ok_or(EOVERFLOW)?;
        if end > gem.size() {
            return Err(ERANGE);
        }
        Ok(start)
    }

    /// A kernel CPU mapping of this mapping's GEM backing, for timestamp writes.
    pub(crate) fn timestamp_vmap(&self) -> Result<TimestampVmap> {
        TimestampVmap::new(self.0._gem.as_ref().ok_or(EINVAL)?)
    }

    /// Gives a fresh kernel mapping a firmware-cached prefix, preserving its tail.
    /// The result includes whether any page-table entry may have changed; after
    /// mutation the caller must retain the mapping until processor stop even if
    /// the readback fails. The original protection is retained for teardown.
    ///
    /// # Safety
    /// The mapping must be unpublished. After mutation it must not be unmapped
    /// while a firmware instance can retain a cached translation or contents.
    pub(crate) unsafe fn set_fw_cached_prefix(&self, prefix: usize) -> (Result<[u64; 2]>, bool) {
        const MAX_PAGES: usize = 32;
        const ATTRIBUTE_SHIFT: u32 = 2;
        const ATTRIBUTE_MASK: u64 = 7;
        const UNCACHED: u64 = 2;
        const CACHE_ATTRIBUTE_CHANGE: u64 = UNCACHED << ATTRIBUTE_SHIFT;
        let mut mutated = false;
        let result = (|| {
            if self.0.uat_inner.firmware == UatFirmware::Handoff
                || self.0.uat_inner.firmware.is_no_peer()
                || prefix == 0
                || prefix > self.size()
                || (prefix | self.size()) & UAT_PGMSK != 0
                || self.size() > MAX_PAGES * UAT_PGSZ
            {
                return Err(EINVAL);
            }
            let mut owner = lock_vm(&self.0.owner, None, false)?;
            if !owner.is_kernel {
                return Err(EINVAL);
            }
            let pages = self.size() / UAT_PGSZ;
            let cached_pages = prefix / UAT_PGSZ;
            let mut before = [0; MAX_PAGES];
            for (index, value) in before[..pages].iter_mut().enumerate() {
                *value = owner
                    .page_table
                    .leaf_entry(self.iova() + (index * UAT_PGSZ) as u64)?;
                if (*value >> ATTRIBUTE_SHIFT) & ATTRIBUTE_MASK != UNCACHED {
                    return Err(EINVAL);
                }
            }
            let _mutation = owner.mapping_mutation();
            mutated = true;
            // The prefix keeps the mapping's own access and changes only its cache attribute.
            owner.page_table.reprot_pages(
                self.iova()..self.iova() + prefix as u64,
                self.0.prot.as_cached(),
            )?;
            mem::sync();
            mem::tlbi_all();
            mem::sync();
            let mut after = [0; MAX_PAGES];
            for (index, value) in after[..pages].iter_mut().enumerate() {
                *value = owner
                    .page_table
                    .leaf_entry(self.iova() + (index * UAT_PGSZ) as u64)?;
                let change = if index < cached_pages {
                    CACHE_ATTRIBUTE_CHANGE
                } else {
                    0
                };
                if before[index] ^ *value != change {
                    return Err(EFAULT);
                }
            }
            Ok([after[0], after[cached_pages.min(pages - 1)]])
        })();
        (result, mutated)
    }

    /// Downgrade this mapping's PTEs to uncached, without a firmware cache flush (T8152).
    #[cfg(CONFIG_DRM_ASAHI_G18)]
    fn remap_uncached_only(&mut self) {
        let mut owner = self.0.owner.lock_inner();
        let prot = self.0.prot.as_uncached();
        let _mutation = owner.mapping_mutation();
        if owner
            .page_table
            .reprot_pages(self.iova_range(), prot)
            .is_err()
        {
            dev_err!(
                owner.dev.as_ref(),
                "MMU: remap {:#x}:{:#x} failed\n",
                self.iova(),
                self.size()
            );
        }
        mem::sync();
    }

    /// Remap a cached mapping as uncached, then synchronously flush that range of VAs from the
    /// coprocessor cache. This is required to safely unmap cached/private mappings.
    fn remap_uncached_and_flush(&mut self) -> Result {
        let mut owner = self.0.owner.lock_inner();

        mod_dev_dbg!(
            owner.dev,
            "MMU: remap as uncached {:#x}:{:#x}\n",
            self.iova(),
            self.size()
        );

        // Remap in-place as uncached.
        // Do not try to unmap the guard page (-1)
        let prot = self.0.prot.as_uncached();
        let _mutation = owner.mapping_mutation();
        let remap = owner.page_table.reprot_pages(self.iova_range(), prot);
        mem::sync();
        remap?;

        // A user VM that has never held a slot cannot have cached ASC accesses.
        let Some(slot) = owner.slot() else {
            return Ok(());
        };

        let dev = owner.dev.clone();
        let pages = self.size() >> UAT_PGBIT;
        dispatch_handoff_flush(
            dev.registration_guard(),
            || {
                let flush_slot = if owner.is_kernel {
                    // If this is a kernel mapping, always flush on index 64
                    UAT_NUM_CTX as u32
                } else {
                    // Otherwise, check if this slot is the active one, otherwise return
                    // Also check that we actually own this slot
                    let ttb = owner.ttb() | TTBR_VALID | u64::from(slot) << TTBR_ASID_SHIFT;

                    let uat_inner = self.0.uat_inner.lock();
                    uat_inner.handoff_lock();
                    let cur_slot = uat_inner.handoff().current_slot();
                    let ttb_cur = uat_inner.ttbs()[slot as usize].ttb0.load(Ordering::Relaxed);
                    uat_inner.handoff_unlock();
                    if cur_slot == Some(slot) && ttb_cur == ttb {
                        slot
                    } else {
                        // A context switch already flushed this VM's cache.
                        return Ok(None);
                    }
                };

                // FIXME: There is a race here, though it'll probably never happen in practice.
                // In theory, it's possible for the ASC to finish using our slot, whatever command
                // it was processing to complete, the slot to be lost to another context, and the
                // ASC to begin using it again with a different page table, thus faulting when it
                // gets a flush request here. In practice, the chance of this happening is probably
                // vanishingly small, as all 62 other slots would have to be recycled or in use
                // before that slot can be reused, and the ASC using user contexts at all is very
                // rare.

                // Still, the locking around UAT/Handoff/TTBs should probably be redesigned to
                // better model the interactions with the firmware and avoid these races.
                // Possibly TTB changes should be tied to slot locks:

                // Flush:
                //  - Can early check handoff here (no need to lock).
                //      If user slot and it doesn't match the active ASC slot,
                //      we can elide the flush as the ASC guarantees it flushes
                //      TLBs/caches when it switches context. We just need a
                //      barrier to ensure ordering.
                //  - Lock TTB slot
                //      - If user ctx:
                //          - Lock handoff AP-side
                //              - Lock handoff dekker
                //                  - Check TTB & handoff cur ctx
                //      - Perform flush if necessary
                //          - This implies taking the fwring lock
                //
                // TTB change:
                //  - lock TTB slot
                //      - lock handoff AP-side
                //          - lock handoff dekker
                //              change TTB

                // A truncated range would leave some of the backing cached.
                let page_count = u16::try_from(pages).map_err(|_| EOVERFLOW)?;
                let flush = self.0.uat_inner.lock_flush(flush_slot);
                flush.begin_flush(self.iova(), self.size() as u64)?;
                Ok(Some((flush_slot, page_count, flush)))
            },
            |guard, (flush_slot, page_count, _)| {
                let cmd = fw::channels::FwCtlMsg {
                    addr: fw::types::U64(self.iova()),
                    unk_8: 0,
                    slot: *flush_slot,
                    page_count: *page_count,
                    unk_12: 2, // ?
                };

                guard.registration_data_with(|data| data.gpu.manager().ok_or(ENODEV)?.fwctl(cmd))
            },
            |(_, _, flush)| flush.end_flush(),
        )
    }
}
no_debug!(KernelMapping);

/// Return success only if the mapping can be unmapped. An inactive slot needs no
/// command, but loss of registration gives no evidence that the ASC has stopped.
fn dispatch_handoff_flush<G, F, B, C, E>(
    guard: Option<G>,
    begin_flush: B,
    fwctl: C,
    end_flush: E,
) -> Result
where
    B: FnOnce() -> Result<Option<F>>,
    C: FnOnce(&G, &F) -> Result,
    E: FnOnce(F) -> Result,
{
    let guard = guard.ok_or(ENODEV)?;
    let Some(flush) = begin_flush()? else {
        return Ok(());
    };

    // Check the slot even after a transport error and keep the registration
    // guard until the slot lock has been released.
    let sent = fwctl(&guard, &flush);
    let completed = end_flush(flush);
    drop(guard);
    sent.and(completed)
}

impl Drop for KernelMapping {
    fn drop(&mut self) {
        // An ASC-cached M4 mapping has no qualified cache-flush teardown. Even an unexpected
        // failed construction must retain its complete node/backing instead of invoking the
        // unrelated G13/G14 FwCtl protocol.
        if self.0.uat_inner.m4_adopted && self.0.prot.is_cached_noncoherent() {
            self.0.uat_inner.failed.store(true, Ordering::Release);
            pr_err!(
                "MMU: retaining cached M4 mapping {:#x}+{:#x} until reboot\n",
                self.iova(),
                self.size()
            );
            return;
        }

        // This is the main unmap function for UAT mappings.
        // The sequence of operations here is finicky, due to the interaction
        // between cached GFX ASC mappings and the page tables. These mappings
        // always have to be flushed from the cache before being unmapped.

        // For uncached mappings, just unmapping and flushing the TLB is sufficient.

        // For cached mappings, this is the required sequence:
        // 1. Remap it as uncached
        // 2. Flush the TLB range
        // 3. If kernel VA mapping OR user VA mapping and handoff.current_slot() == slot:
        //    a. Take a lock for this slot
        //    b. Write the flush range to the right context slot in handoff area
        //    c. Issue a cache invalidation request via FwCtl queue
        //    d. Poll for completion via queue
        //    e. Check for completion flag in the handoff area
        //    f. Drop the lock
        // 4. Unmap
        // 5. Flush the TLB range again

        // Firmware that does not use the handoff protocol cannot be asked to flush its cache.
        // Such firmware only caches kernel mappings that live until its coprocessors stop.
        if self.0.prot.is_cached_noncoherent() && self.0.uat_inner.firmware == UatFirmware::Handoff
        {
            mod_pr_debug!(
                "MMU: remap as uncached {:#x}:{:#x}\n",
                self.iova(),
                self.size()
            );
            if let Err(error) = self.remap_uncached_and_flush() {
                // Unbind and failed probe can both leave the ASC running without
                // a DRM registration. Keep the ManuallyDrop node, its VA, VM
                // and GEM pin together until reboot if invalidation is uncertain.
                pr_err!(
                    "MMU: retaining cached handoff mapping {:#x}+{:#x} until reboot ({:?})\n",
                    self.iova(),
                    self.size(),
                    error
                );
                return;
            }
        }
        // T8152 (module 1134): downgrade the PTEs to uncached before the unmap. The firmware
        // cache flush is never armed for this firmware, so no flush request follows.
        #[cfg(CONFIG_DRM_ASAHI_G18)]
        if self.0.prot.is_cached_noncoherent() && self.0.uat_inner.firmware.is_no_peer() {
            self.remap_uncached_only();
        }

        // Only VM page tables/binding state are touched here. The shared
        // reservation is sufficient and avoids fallible exec allocation in Drop.
        let mut owner = self.0.owner.lock_inner();
        mod_dev_dbg!(
            owner.dev,
            "MMU: unmap {:#x}:{:#x}\n",
            self.iova(),
            self.size()
        );

        let upper_handoff = match self.0.uat_inner.lock_m4_upper(owner.is_kernel) {
            Ok(guard) => guard,
            Err(error) => {
                dev_err!(
                    owner.dev.as_ref(),
                    "MMU: retaining M4 mapping after PPL failure: {:?}\n",
                    error
                );
                return;
            }
        };
        let _mutation = owner.mapping_mutation();
        let unmap_err = owner.page_table.unmap_pages(self.iova_range()).err();
        if unmap_err.is_some() {
            if self.0.uat_inner.m4_adopted {
                self.0.uat_inner.failed.store(true, Ordering::Release);
                dev_err!(
                    owner.dev.as_ref(),
                    "MMU: retaining M4 mapping after partial unmap failure\n"
                );
                return;
            }
            dev_err!(
                owner.dev.as_ref(),
                "MMU: unmap {:#x}:{:#x} failed\n",
                self.iova(),
                self.size()
            );
        }
        // Invariant: never free a drm_mm node while its leaves are still live.
        // A leftover leaf on a hole is a silent prepare_map EBUSY. If unmap
        // could not clear them, keep the VA reserved (no firmware command).
        let live = owner.page_table.first_live_leaf(self.iova_range()).ok().flatten();

        drop(upper_handoff);

        if let Some(asid) = owner.slot() {
            mem::sync();
            owner.tlbi_range(asid as u8, self.iova(), self.size());
            mod_dev_dbg!(
                owner.dev,
                "MMU: flush range: asid={:#x} start={:#x} len={:#x}\n",
                asid,
                self.iova(),
                self.size()
            );
            mem::sync();
        }

        // The range returns to the VA allocator once this mapping is gone, so no context that
        // names this root may keep a stale translation for it.
        owner.tlbi_contexts_naming_root(self.iova(), self.size());
        drop(_mutation);
        drop(owner);
        // A live leaf remains after unmap: keep the drm_mm node.
        if live.is_some() {
            return;
        }
        if let Some(private) = self.0.private.as_ref() {
            private.fetch_sub(self.0.mapped_size as u64, Ordering::Relaxed);
        }
        // SAFETY: Every normal path reaches this exactly once, after all GPUVM locks have
        // been released. Uncertain handoff or M4 paths and a live leaf after
        // unmap return earlier and retain the node and its pins.
        unsafe { ManuallyDrop::drop(&mut self.0) };
    }
}

/// Shared UAT global data structures
struct UatShared {
    kernel_ttb1: u64,
    execution_contexts: u64,
    context_generations: [u8; UAT_NUM_CTX],
    /// When each application context was last returned, on `context_clock`. Allocation
    /// takes the free context returned longest ago, as the VM slot allocator does.
    context_returns: [u64; UAT_NUM_CTX],
    /// Firmware progress each returned context waits for before it may name a new owner.
    context_fences: [u64; UAT_NUM_CTX],
    /// Firmware-visible records still naming each context (see [`ContextHold`]).
    context_holds: [u32; UAT_NUM_CTX],
    context_clock: u64,
    /// Allocations that had to take a context still held or waiting for its fence.
    context_fence_overruns: u64,
    /// Firmware-observed incarnations of application roots installed by the VM slot allocator.
    binding_generations: [u64; UAT_NUM_CTX],
    binding_published: [bool; UAT_NUM_CTX],
    /// Expected lower words of user roots owned by the VM slot allocator. Replaced only by
    /// successful host publications, never learned by accepting observed hardware words.
    owned_user_roots: [u64; UAT_NUM_CTX],
    /// Kernel root of the secondary firmware instance, if there is one.
    secondary_ttb1: Option<PhysicalAddr>,
    map_kernel_to_user: bool,
    /// Empty upper root of the application contexts of an adopted M4 handoff, which exposes the
    /// firmware upper root only in context 0. With no upper root at all, soft faults do not
    /// drop a shader access to an upper address, and the firmware never finishes recovering
    /// from a write there.
    user_upper: Option<UatPageTable>,
    handoff_rgn: UatRegion,
    ttbs_rgn: UatRegion,
    clean_poc: bool,
    quirks: UatQuirks,
}

impl UatShared {
    /// Upper root of the application contexts.
    fn application_upper(&self) -> Option<PhysicalAddr> {
        if self.map_kernel_to_user {
            return Some(self.kernel_ttb1);
        }
        self.user_upper.as_ref().map(UatPageTable::ttb)
    }

    /// Context fences with every held context waiting indefinitely.
    fn effective_fences(&self) -> [u64; UAT_NUM_CTX] {
        let mut fences = self.context_fences;
        for (fence, holds) in fences.iter_mut().zip(self.context_holds) {
            if holds != 0 {
                *fence = u64::MAX;
            }
        }
        fences
    }

    /// Takes the handoff lock, where this SoC uses it.
    fn handoff_lock(&self) {
        if self.quirks.handoff_lock {
            self.handoff().lock();
        }
    }

    /// Releases the handoff lock taken by [`Self::handoff_lock`].
    fn handoff_unlock(&self) {
        if self.quirks.handoff_lock {
            self.handoff().unlock();
        }
    }

    /// Writes back context-table slot `idx` after it changed, where the UAT
    /// walker does not snoop the CPU caches (either an adopted UAT or a SoC
    /// with `quirks.clean_tables`).
    fn publish_slot(&self, idx: usize) {
        if self.clean_poc || self.quirks.clean_tables {
            let slot = core::ptr::from_ref(&self.ttbs()[idx]).cast::<u8>();
            pgtable::clean_poc(slot, size_of::<SlotTTBS>());
            pgtable::poc_barrier();
        }
    }

    /// Returns the handoff region area
    fn handoff(&self) -> &Handoff {
        // SAFETY: pointer is non-null per the type invariant
        unsafe { self.handoff_rgn.map.ptr().cast::<Handoff>().as_ref() }.unwrap()
    }

    /// Returns the TTBAT area
    fn ttbs(&self) -> &[SlotTTBS; UAT_NUM_CTX] {
        // SAFETY: pointer is non-null per the type invariant
        unsafe {
            self.ttbs_rgn
                .map
                .ptr()
                .cast::<[SlotTTBS; UAT_NUM_CTX]>()
                .as_ref()
        }
        .unwrap()
    }

    /// Returns the mask of TTBAT contexts whose lower half is the root `ttb`.
    fn contexts_naming_root(&self, ttb: u64, adopted: bool) -> u64 {
        self.ttbs()
            .iter()
            .enumerate()
            .filter(|(ctx, slot)| {
                let expected = tagged_root(ttb, *ctx);
                let _ = adopted; // Context 0 is naturally untagged; user contexts carry their ASID.
                slot.ttb0.load(Ordering::Acquire) == expected
            })
            .fold(0, |mask, (ctx, _)| mask | (1 << ctx))
    }

    /// Returns the mask of TTBAT contexts naming the root `ttb` in their lower or upper half.
    fn contexts_naming_root_in_either_half(&self, ttb: u64) -> u64 {
        self.ttbs()
            .iter()
            .enumerate()
            .filter(|(ctx, slot)| {
                let expected = tagged_root(ttb, *ctx);
                slot.ttb0.load(Ordering::Acquire) == expected
                    || slot.ttb1.load(Ordering::Acquire) == expected
            })
            .fold(0, |mask, (ctx, _)| mask | (1 << ctx))
    }
}

/// Returns the TTBAT value naming root `ttb` in context `ctx`.
const fn tagged_root(ttb: u64, ctx: usize) -> u64 {
    ttb | TTBR_VALID | (ctx as u64) << TTBR_ASID_SHIFT
}

// SAFETY: Nothing here is unsafe to send across threads.
unsafe impl Send for UatShared {}

/// Inner data for the top-level UAT instance.
#[pin_data]
struct UatInner {
    firmware: UatFirmware,
    /// The stopped J713 handoff: bounded full-barrier PPL and no firmware upper root in users.
    m4_adopted: bool,
    /// An uncertain mapping/root is retained; future M4 allocation and publication fail.
    failed: AtomicBool,
    /// Moves on when the firmware boots afresh knowing none of the clients' address spaces:
    /// the VMs created before then run nothing any more ([`Vm::outlived_firmware`]).
    firmware_epoch: AtomicU32,
    /// Moves on when the clients' address spaces are lost to a firmware boot. A boot that keeps
    /// them moves only [`Self::firmware_epoch`]: their VMs stay, their contexts are published
    /// again ([`ExecutionContext::outlived_firmware`]).
    client_epoch: AtomicU32,
    /// Clean page tables to the point of coherency for a walker that does not snoop the CPU
    /// caches: [`Uat::new_adopted`], and [`UatQuirks::clean_tables`] otherwise.
    clean_poc: bool,
    /// This SoC's UAT policy.
    quirks: UatQuirks,
    /// No-map reserved regions holding firmware tables (`UatQuirks::reserved_tables`).
    reserved: Option<Arc<pgtable::ReservedTables>>,
    #[pin]
    shared: Mutex<UatShared>,
    #[pin]
    handoff_flush: [Mutex<HandoffFlush>; UAT_NUM_CTX + 1],
}

/// A transport owns the sole host-side PPL mutex before touching AP interest.
struct M4Transport<'a> {
    shared: Guard<'a, UatShared, MutexBackend>,
    start: Instant<Monotonic>,
    failed: &'a AtomicBool,
}

impl ppl::Memory for M4Transport<'_> {
    fn firmware_interested(&self) -> bool {
        self.shared.handoff().lock_fw.load(Ordering::Relaxed) != 0
    }
    fn firmware_turn(&self) -> bool {
        self.shared.handoff().turn.load(Ordering::Relaxed) != 0
    }
    fn ap_interest(&self, interested: bool) {
        self.shared
            .handoff()
            .lock_ap
            .store(u8::from(interested), Ordering::Relaxed);
    }
    fn give_firmware_turn(&self) {
        self.shared.handoff().turn.store(1, Ordering::Relaxed);
    }
    fn barrier(&self) {
        mem::sync();
    }
    fn expired(&self) -> bool {
        self.start.elapsed() > Delta::from_millis(100)
    }
    fn relax(&self) {
        core::hint::spin_loop();
    }
    fn fail(&self) {
        self.failed.store(true, Ordering::Release);
    }
}

/// Every AP firmware transaction owns the same mutex, including G16 Window operations.
/// M4 drops its protocol guard before its transport releases the host mutex. The legacy
/// handoff path keeps the preexisting protocol and lock ordering for other generations.
#[must_use = "retain the guard until protected table mutations have completed"]
enum HandoffGuard<'a> {
    M4(ppl::Guard<M4Transport<'a>>),
    Legacy(Guard<'a, UatShared, MutexBackend>),
}

impl HandoffGuard<'_> {
    fn shared_mut(&mut self) -> &mut UatShared {
        match self {
            Self::M4(guard) => &mut guard.memory_mut().shared,
            Self::Legacy(shared) => shared,
        }
    }
}

impl Drop for HandoffGuard<'_> {
    fn drop(&mut self) {
        if let Self::Legacy(shared) = self {
            shared.handoff_unlock();
        }
    }
}

/// Opaque host-and-firmware lease for G16 window transactions. No caller may
/// independently manipulate the AP-interest or turn words.
#[cfg(CONFIG_DRM_ASAHI_G16)]
#[must_use = "retain the guard throughout the reserved-table window transaction"]
pub(crate) struct M4HandoffGuard<'a> {
    _transaction: HandoffGuard<'a>,
}

impl UatInner {
    /// Take the lock on the shared data and return the guard.
    fn lock(&self) -> Guard<'_, UatShared, MutexBackend> {
        self.shared.lock()
    }

    fn check_m4(&self) -> Result {
        if self.m4_adopted && self.failed.load(Ordering::Acquire) {
            Err(EIO)
        } else {
            Ok(())
        }
    }

    /// Serialize AP callers before taking the firmware exclusion. Timeouts withdraw
    /// AP interest while still holding the mutex and latch M4 failure before releasing it.
    fn lock_handoff(&self) -> Result<HandoffGuard<'_>> {
        self.check_m4()?;
        let shared = self.lock();
        self.check_m4()?;
        if !self.m4_adopted {
            shared.handoff_lock();
            return Ok(HandoffGuard::Legacy(shared));
        }
        let transport = M4Transport {
            shared,
            start: Instant::<Monotonic>::now(),
            failed: &self.failed,
        };
        match ppl::Guard::acquire(transport) {
            Ok(guard) => Ok(HandoffGuard::M4(guard)),
            Err(()) => Err(ETIMEDOUT),
        }
    }

    /// No leaf is changed on a failed acquisition. Uncertain mappings retain their backing.
    fn lock_m4_upper(&self, upper: bool) -> Result<Option<HandoffGuard<'_>>> {
        if upper && self.m4_adopted {
            self.lock_handoff().map(Some)
        } else {
            Ok(None)
        }
    }

    /// Take a lock on a handoff flush slot and return the guard.
    fn lock_flush(&self, slot: u32) -> Guard<'_, HandoffFlush, MutexBackend> {
        self.handoff_flush[slot as usize].lock()
    }
}

/// Top-level UAT manager object
pub(crate) struct Uat {
    dev: driver::AsahiDevRef,
    geometry: UatGeometry,

    inner: Arc<UatInner>,
    slots: slotalloc::SlotAllocator<SlotInner>,

    kernel_vm: Vm,
    kernel_lower_vm: Vm,
    /// The GPU behind this UAT runs the M5 firmware's protocol ([`Uat::is_m5`]).
    m5: bool,
}

impl Handoff {
    /// Lock the handoff region from firmware access
    fn lock(&self) {
        self.lock_ap.store(1, Ordering::Relaxed);
        fence(Ordering::SeqCst);

        while self.lock_fw.load(Ordering::Relaxed) != 0 {
            if self.turn.load(Ordering::Relaxed) != 0 {
                self.lock_ap.store(0, Ordering::Relaxed);
                while self.turn.load(Ordering::Relaxed) != 0 {
                    core::hint::spin_loop()
                }
                self.lock_ap.store(1, Ordering::Relaxed);
                fence(Ordering::SeqCst);
            }
        }
        fence(Ordering::Acquire);
    }

    /// Unlock the handoff region, allowing firmware access
    fn unlock(&self) {
        self.turn.store(1, Ordering::Relaxed);
        self.lock_ap.store(0, Ordering::Release);
    }

    /// Returns the current Vm slot mapped by the firmware for lower/unprivileged access, if any.
    fn current_slot(&self) -> Option<u32> {
        let slot = self.cur_slot.load(Ordering::Relaxed);
        if slot == 0 || slot == u32::MAX {
            None
        } else {
            Some(slot)
        }
    }

    /// Initialize the handoff region
    fn init(&self, firmware: UatFirmware, slot: u32, unk2: u8) -> Result {
        #[cfg(CONFIG_DRM_ASAHI_G18)]
        if firmware.is_no_peer()
            && (!matches!(self.magic_fw.load(Ordering::Acquire), 0 | FW_BOOT_MAGIC_V3)
                || self.lock_fw.load(Ordering::Acquire) != 0)
        {
            pr_err!("T8152 handoff: unexpected firmware peer; refusing no-peer mode\n");
            return Err(ENODEV);
        }
        self.magic_ap.store(PPL_MAGIC, Ordering::Relaxed);
        self.cur_slot.store(slot, Ordering::Relaxed);
        self.unk2.store(unk2, Ordering::Relaxed);
        self.unk3.store(0, Ordering::Relaxed);
        fence(Ordering::SeqCst);

        if firmware == UatFirmware::Handoff {
            self.wait_for_firmware()?;
        }

        for i in 0..=UAT_NUM_CTX {
            self.flush[i].state.store(0, Ordering::Relaxed);
            self.flush[i].addr.store(0, Ordering::Relaxed);
            self.flush[i].size.store(0, Ordering::Relaxed);
        }
        fence(Ordering::SeqCst);
        Ok(())
    }

    /// Wait for the firmware to publish its half of the handoff region.
    fn wait_for_firmware(&self) -> Result {
        let start = Instant::<Monotonic>::now();
        const TIMEOUT: Delta = Delta::from_millis(1000);

        self.lock();
        while start.elapsed() < TIMEOUT {
            if self.magic_fw.load(Ordering::Relaxed) == PPL_MAGIC {
                break;
            } else {
                self.unlock();
                fsleep(Delta::from_millis(10));
                self.lock();
            }
        }

        if self.magic_fw.load(Ordering::Relaxed) != PPL_MAGIC {
            self.unlock();
            pr_err!("Handoff: Failed to initialize (firmware not running?)\n");
            return Err(EIO);
        }

        self.unlock();
        Ok(())
    }
}

/// Represents a single flush info slot in the handoff region.
///
/// # Invariants
/// The pointer is valid and there is no aliasing HandoffFlush instance.
struct HandoffFlush(*const FlushInfo);

// SAFETY: These pointers are safe to send across threads.
unsafe impl Send for HandoffFlush {}

impl HandoffFlush {
    /// Set up a flush operation for the coprocessor
    fn begin_flush(&self, start: u64, size: u64) -> Result {
        // SAFETY: Per the type invariant, this is safe
        let flush = unsafe { self.0.as_ref().unwrap() };

        // A late completion must never acknowledge a different range.
        if flush.state.load(Ordering::Relaxed) != 0 {
            return Err(EBUSY);
        }
        flush.addr.store(start, Ordering::Relaxed);
        flush.size.store(size, Ordering::Relaxed);
        flush.state.store(1, Ordering::Relaxed);
        Ok(())
    }

    /// Only an acknowledged flush makes the slot reusable.
    fn end_flush(&self) -> Result {
        // SAFETY: Per the type invariant, this is safe
        let flush = unsafe { self.0.as_ref().unwrap() };
        if flush.state.load(Ordering::Relaxed) != 2 {
            return Err(EIO);
        }
        flush.state.store(0, Ordering::Relaxed);
        Ok(())
    }
}

/// Copies the DMA segments of `gem`, whose device mapping a caller's lease already admitted.
fn prefetch_sgt_segments(dev: &device::Device<Bound>, gem: &gem::Object) -> Result<SgSegments> {
    let sgt = crate::gem::mapped_sg_table(gem, dev)?;

    let mut segments = KVVec::with_capacity(sgt.iter().size_hint().0, GFP_KERNEL)?;
    for sgt_entry in sgt.iter() {
        segments.push((sgt_entry.dma_address(), sgt_entry.dma_len()), GFP_KERNEL)?;
    }

    Ok(SgSegments {
        segments,
        seek_index: pgtable::SegmentSeekIndex::new(),
        _lease: sgt.into_lease(),
    })
}

/// Reuse cached segments without allocating another copy for each bind. The bind lease was
/// acquired before BO locking: its getter synchronized with any earlier reclaim under resv,
/// and its extra count excludes new eviction until preparation/commit finishes.
fn prepare_sgt_segments(
    dev: &device::Device<Bound>,
    gem: &gem::Object,
    bo: &gpuvm::GpuVmBo<VmInner>,
    _bind_lease: &kernel::drm::gem::shmem::SGLease<gem::AsahiObject>,
) -> Result {
    let needs_segments = bo.data().segments.lock().is_none();
    if needs_segments {
        // Never enter the object reservation while holding the BO mutex.
        let prefetched = prefetch_sgt_segments(dev, gem)?;
        let mut segments = bo.data().segments.lock();
        if segments.is_none() {
            segments.replace(prefetched);
        }
    }
    Ok(())
}

impl Vm {
    /// Create a new virtual memory address space
    fn new(
        dev: driver::AsahiDevice,
        uat_inner: Arc<UatInner>,
        kernel_range: Range<u64>,
        geometry: UatGeometry,
        ttb: Option<PhysicalAddr>,
        id: u64,
    ) -> Result<Vm> {
        let dummy_obj = gem::new_kernel_object(&dev, UAT_PGSZ)?;
        let is_kernel = ttb.is_some();
        let narrow_pool_window = uat_inner.quirks.narrow_pool_window;
        let firmware_epoch = uat_inner.client_epoch.load(Ordering::Acquire);

        let page_table = if let Some(ttb) = ttb {
            UatPageTable::new_with_ttb(
                ttb,
                geometry.kernel_range(),
                geometry.ias,
                geometry.oas,
                uat_inner.firmware != UatFirmware::Handoff,
                uat_inner.reserved.clone(),
            )?
        } else {
            UatPageTable::new(geometry.ias, geometry.oas)?
                .with_native_gpu(uat_inner.quirks.native_gpu_permissions)
        };
        let page_table = {
            let mut page_table = page_table;
            if uat_inner.clean_poc {
                page_table.enable_clean_poc()?;
            }
            page_table
        };

        let (va_range, gpuvm_range) = if is_kernel {
            (geometry.kernel_range(), kernel_range.clone())
        } else {
            let mut range = geometry.user_range();
            if uat_inner.firmware != UatFirmware::Handoff {
                range.start = 0;
            }
            (range, geometry.user_usable_range())
        };

        let mm = mm::Allocator::new(va_range.start, va_range.range(), ())?;

        let binding = Arc::pin_init(
            new_mutex!(
                VmBinding {
                    binding: None,
                    bind_token: None,
                    generation: 0,
                    active_users: 0,
                    ttb: page_table.ttb(),
                },
                "VmBinding",
            ),
            GFP_KERNEL,
        )?;

        let mapping_epoch = if uat_inner.firmware != UatFirmware::Handoff || uat_inner.m4_adopted {
            Some(Arc::new(MappingEpoch::new(), GFP_KERNEL)?)
        } else {
            None
        };
        let bind_sequence = Arc::new(AtomicU64::new(0), GFP_KERNEL)?;
        let unique_gpuvm = gpuvm::GpuVm::new::<Error, _>(
            c"Aurora::GpuVm",
            &dev,
            &*dummy_obj.gem,
            gpuvm_range,
            kernel_range.clone(),
            VmInner {
                dev: dev.clone(),
                is_kernel,
                va_range: va_range.clone(),
                page_table,
                mapping_epoch: mapping_epoch.clone(),
                bind_sequence: bind_sequence.clone(),
                epoch: mapping_epoch.is_some().then_some(0),
                mm,
                uat_inner: uat_inner.clone(),
                binding: binding.clone(),
                id,
                sparse_tiles: [None, None],
                #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
                firmware_window: None,
                deferred_tlbi: None,
            },
        )?;
        let gpuvm = ARef::from(&*unique_gpuvm);

        let device_binding = crate::binding::lookup(&dev)?;
        Ok(Vm {
            device_binding,
            dev: dev.as_ref().as_ref().into(),
            id,
            kernel_range,
            gpuvm,
            mapping_epoch,
            m5: false,
            bind_sequence,
            lifetime: None,
            residency: None,
            shared_bindings: None,
            status: None,
            memory: None,
            dummy_obj: dummy_obj.gem.clone(),
            binding,
            private_bytes: Arc::new(AtomicU64::new(0), GFP_KERNEL)?,
            narrow_pool_window,
            uat_inner,
            firmware_epoch,
        })
    }

    /// The range reserved for kernel-managed objects when this VM was created.
    #[cfg_attr(not(any(CONFIG_DRM_ASAHI_M5, CONFIG_DRM_ASAHI_G18)), allow(dead_code))]
    pub(crate) fn kernel_range(&self) -> Range<u64> {
        self.kernel_range.clone()
    }

    /// Where this client VM's private aliases are placed.
    pub(crate) fn client_private_range(&self) -> Range<u64> {
        client_private_range(self.m5, self.narrow_pool_window)
    }

    /// Attach a status before sharing a newly created user VM with queues.
    pub(crate) fn with_status(mut self) -> Result<Self> {
        self.status = Some(Arc::pin_init(
            crate::g17::status::VmStatus::new(),
            GFP_KERNEL,
        )?);
        self.lifetime = Some(lifetime::VmLifetime::new()?);
        self.residency = Some(residency::Gate::new()?);
        self.shared_bindings = Some(shared::SharedBindings::new()?);
        Ok(self)
    }

    /// Attach a status and job lifetime tracking before sharing a newly created user VM with
    /// queues, without the G17 shared-object footprints and idle
    /// residency reclaim of [`Self::with_status`]. Used by G15, whose user objects stay pinned.
    #[cfg(any(CONFIG_DRM_ASAHI_UAT_ADOPTION, CONFIG_DRM_ASAHI_G16))]
    pub(crate) fn with_tracked_status(mut self) -> Result<Self> {
        self.status = Some(Arc::pin_init(
            crate::g17::status::VmStatus::new(),
            GFP_KERNEL,
        )?);
        self.lifetime = Some(lifetime::VmLifetime::new()?);
        Ok(self)
    }

    /// The identifier this VM was created with (G15 keeps per-VM state keyed by it; G17 timeout
    /// attribution compares and logs VMs by it).
    pub(crate) fn id(&self) -> u64 {
        self.id
    }

    /// True when `self` and `other` refer to the same VM instance.
    pub(crate) fn same_as(&self, other: &Vm) -> bool {
        Arc::ptr_eq(&self.binding, &other.binding)
    }

    /// Created by an M5 GPU's UAT ([`Uat::is_m5`]).
    pub(crate) fn is_m5(&self) -> bool {
        self.m5
    }

    /// Copies `buf.len()` bytes of GPU-readable memory at `va` of this VM into `buf`, for admission
    /// checks of streams the GPU will execute (G15 stream gates).
    ///
    /// Every page must be mapped GPU-readable and be RAM; otherwise EFAULT. The lines are cleaned
    /// and invalidated to the point of coherency first (never only invalidated: CPU-written lines
    /// may be dirty), so the copy sees what the GPU or a write-combined CPU view stored. The
    /// mappings cannot change during the copy (VM reservation lock).
    #[cfg(any(CONFIG_DRM_ASAHI_UAT_ADOPTION, CONFIG_DRM_ASAHI_G16))]
    pub(crate) fn read_user(&self, va: u64, buf: &mut [u8]) -> Result {
        self.read_lock()?.read_user(va, buf)
    }

    #[cfg(any(CONFIG_DRM_ASAHI_UAT_ADOPTION, CONFIG_DRM_ASAHI_G16))]
    pub(crate) fn read_lock(&self) -> Result<VmReadGuard<'_>> {
        // Every mapping change holds the VM reservation, so read-only page-table walks and
        // user-memory copies need only that reservation. The full exec lock would allocate a
        // `drm_gpuvm_exec` context and lock every external BO, making each submit O(external BOs).
        Ok(VmReadGuard(self.gpuvm.lock_inner()))
    }

    #[cfg(any(CONFIG_DRM_ASAHI_UAT_ADOPTION, CONFIG_DRM_ASAHI_G16))]
    fn read_user_locked(inner: &mut VmInner, va: u64, buf: &mut [u8]) -> Result {
        let mut done = 0usize;
        while done < buf.len() {
            let address = va.checked_add(done as u64).ok_or(EFAULT)?;
            let page = address & !(UAT_PGMSK as u64);
            let within = (address - page) as usize;
            let count = (buf.len() - done).min(UAT_PGSZ - within);
            if page < inner.va_range.start || page >= inner.va_range.end {
                return Err(EFAULT);
            }
            let leaf = inner.page_table.leaf_entry(page).map_err(|_| EFAULT)?;
            if !Prot::from_pte(leaf).allows_gpu(true, false) {
                return Err(EFAULT);
            }
            let phys = inner.page_table.leaf_phys(leaf);
            // SAFETY: `phys` is checked to be a RAM page; it stays mapped (and its backing pinned)
            // while the VM reservation lock is held, and is only read here.
            let ram = unsafe { kernel::page::Page::borrow_phys(&phys) }.ok_or(EFAULT)?;
            let target = &mut buf[done..done + count];
            ram.with_pointer_into_page(within, count, |p| {
                pgtable::clean_invalidate_poc(p, count);
                pgtable::poc_barrier();
                // SAFETY: The source is in the mapped page, and the private destination holds
                // `count` bytes. The helper permits concurrent writes to the source.
                unsafe { asahi_copy_gpu_read_once(target.as_mut_ptr(), p, count) };
                Ok(())
            })?;
            done += count;
        }
        Ok(())
    }

    /// Reads one 4-byte little-endian word from each GPU VA in `vas` under the held VM
    /// reservation lock, cleaning and invalidating only the minimal cache line(s) covering each
    /// 4-byte word and coalescing to a single `poc_barrier()` per chunk of up to 64 words.
    #[cfg(CONFIG_DRM_ASAHI_G16)]
    fn read_user_u32_batch_locked(inner: &mut VmInner, vas: &[u64], out: &mut [u32]) -> Result {
        const MAX_BATCH: usize = 64;
        if vas.len() != out.len() {
            return Err(EINVAL);
        }
        if vas.is_empty() {
            return Ok(());
        }
        let line_mask = (pgtable::dcache_line_size() as u64).saturating_sub(1);
        let page_mask = UAT_PGMSK as u64;
        for (va_chunk, out_chunk) in vas.chunks(MAX_BATCH).zip(out.chunks_mut(MAX_BATCH)) {
            let mut phys_addrs = [0u64; MAX_BATCH];
            let mut cached_page: Option<(u64, PhysicalAddr)> = None;
            // A later walk can fail. Complete any issued maintenance while the VM
            // reservation is still held, including on those error paths.
            let mut need_barrier = kernel::types::ScopeGuard::new_with_data(false, |issued| {
                if issued {
                    pgtable::poc_barrier();
                }
            });
            for (i, &va) in va_chunk.iter().enumerate() {
                let _ = va.checked_add(4).ok_or(EFAULT)?;
                let page = va & !page_mask;
                let within = (va - page) as usize;
                if within + 4 > UAT_PGSZ {
                    phys_addrs[i] = u64::MAX;
                    continue;
                }
                let phys = match cached_page {
                    Some((cached_va, cached_phys)) if cached_va == page => cached_phys,
                    _ => {
                        if page < inner.va_range.start || page >= inner.va_range.end {
                            return Err(EFAULT);
                        }
                        let leaf = inner.page_table.leaf_entry(page).map_err(|_| EFAULT)?;
                        if !Prot::from_pte(leaf).allows_gpu(true, false) {
                            return Err(EFAULT);
                        }
                        let phys = inner.page_table.leaf_phys(leaf);
                        // SAFETY: The VM reservation pins the backing through both passes.
                        unsafe { kernel::page::Page::borrow_phys(&phys) }.ok_or(EFAULT)?;
                        cached_page = Some((page, phys));
                        phys
                    }
                };
                let phys_byte = phys | (within as u64);
                let line0 = phys_byte & !line_mask;
                let line1 = (phys_byte + 3) & !line_mask;
                let already_cleaned = line0 == line1
                    && phys_addrs[..i].iter().any(|&prev| {
                        prev != u64::MAX
                            && ((prev & !line_mask) == line0 || ((prev + 3) & !line_mask) == line0)
                    });
                if !already_cleaned {
                    // SAFETY: Both the cache hit and miss yield a checked, pinned RAM page.
                    let ram = unsafe { kernel::page::Page::borrow_phys_unchecked(&phys) };
                    ram.with_pointer_into_page(within, 4, |p| {
                        pgtable::clean_invalidate_poc(p, 4);
                        Ok(())
                    })?;
                    *need_barrier = true;
                }
                phys_addrs[i] = phys_byte;
            }
            drop(need_barrier);
            for (i, &phys_byte) in phys_addrs[..va_chunk.len()].iter().enumerate() {
                let mut bytes = [0u8; 4];
                if phys_byte == u64::MAX {
                    Self::read_user_locked(inner, va_chunk[i], &mut bytes)?;
                } else {
                    let phys = phys_byte & !page_mask;
                    let within = (phys_byte & page_mask) as usize;
                    // SAFETY: Each non-sentinel entry records a checked RAM page and offset.
                    // The VM reservation still pins that page.
                    let ram = unsafe { kernel::page::Page::borrow_phys_unchecked(&phys) };
                    ram.with_pointer_into_page(within, 4, |p| {
                        // SAFETY: Both pointers cover four bytes and the destination is private.
                        // The helper permits concurrent writes to the mapped source.
                        unsafe { asahi_copy_gpu_read_once(bytes.as_mut_ptr(), p, 4) };
                        Ok(())
                    })?;
                }
                out_chunk[i] = u32::from_le_bytes(bytes);
            }
        }
        Ok(())
    }

    /// Status shared by every queue using this VM, if enabled by its GPU.
    /// Charges kernel memory sized by this VM's client to `client` ([`Self::memory_client`]),
    /// starting with the VM's page tables.
    pub(crate) fn with_memory_client(mut self, client: Arc<crate::memacct::Client>) -> Self {
        self.gpuvm.lock_inner().page_table.charge_to(crate::memacct::Usage::new(
            &crate::memacct::LEDGER,
            client.clone(),
        ));
        self.memory = Some(client);
        self
    }

    /// The memory accounting of the client that created this VM, if it is a client VM.
    pub(crate) fn memory_client(&self) -> Option<&Arc<crate::memacct::Client>> {
        self.memory.as_ref()
    }

    pub(crate) fn status(&self) -> Option<&Arc<crate::g17::status::VmStatus>> {
        self.status.as_ref()
    }

    fn covers_range_locked(
        inner: &mut VmInner,
        address: u64,
        size: u64,
        read: bool,
        write: bool,
    ) -> bool {
        if size == 0 {
            return false;
        }
        let Some(end) = address.checked_add(size) else {
            return false;
        };
        let mask = UAT_PGMSK as u64;
        let start = address & !mask;
        let end = if end & mask == 0 {
            end
        } else {
            let Some(end) = (end | mask).checked_add(1) else {
                return false;
            };
            end
        };
        if start < inner.va_range.start || end > inner.va_range.end {
            return false;
        }
        inner
            .page_table
            .covers_range(start..end, read, write)
            .unwrap_or(false)
    }

    pub(crate) fn covers_range(&self, address: u64, size: u64, read: bool, write: bool) -> bool {
        let mut inner = self.gpuvm.lock_inner();
        Self::covers_range_locked(&mut inner, address, size, read, write)
    }

    /// Checks all writable sparse blocks and their guard coverage under one
    /// GPUVM lock. A fully mapped guard is not a valid sparse allocation.
    pub(crate) fn covers_sparse_blocks_with_guards(
        &self,
        addresses: &[u64],
        block_size: u64,
        stride: u64,
    ) -> bool {
        if stride <= block_size {
            return false;
        }
        let mut inner = self.gpuvm.lock_inner();
        addresses.iter().all(|&address| {
            let Some(guard) = address.checked_add(block_size) else {
                return false;
            };
            Self::covers_range_locked(&mut inner, address, block_size, true, true)
                && !Self::covers_range_locked(&mut inner, guard, stride - block_size, false, false)
        })
    }

    /// Checks all exact request tuples under one hold of the VM reservation. Access bit0
    /// requests reading and bit1 writing. The epoch names this same snapshot.
    pub(crate) fn covers_ranges_batch(&self, ranges: &[(u64, u64, u8)]) -> (bool, Option<u64>) {
        // Every mapping change holds the VM reservation, so readers need only that one. The full
        // exec lock would also lock every external BO, making each submit O(external BOs).
        let mut inner = self.gpuvm.lock_inner();
        let epoch = inner.epoch;
        let covered = ranges.iter().all(|&(address, size, access)| {
            Self::covers_range_locked(&mut inner, address, size, access & 1 != 0, access & 2 != 0)
        });
        (covered, epoch)
    }

    /// Whether `range` has an unreserved hole for `size` bytes at `alignment`, so a caller can
    /// refuse before it populates backing that placement would refuse. Advisory: a concurrent
    /// placement can take the hole first, and the insertion still decides.
    pub(crate) fn has_hole(&self, size: u64, alignment: u64, range: Range<u64>) -> bool {
        // Every mapping change holds the VM reservation (see `covers_ranges_batch`).
        let inner = self.gpuvm.lock_inner();
        mm_has_hole(&inner.mm, size, alignment, range)
    }

    /// Returns None while a leaf mutation is in progress or after epoch overflow.
    pub(crate) fn mapping_validation_epoch(&self) -> Option<u64> {
        self.mapping_epoch.as_ref()?.snapshot()
    }

    fn current_bind_sequence(&self) -> u64 {
        self.bind_sequence.load(Ordering::Acquire)
    }

    /// Get the translation table base for this Vm
    fn ttb(&self) -> u64 {
        self.binding.lock().ttb
    }

    /// Map a GEM object (using its `SGTable`) into this Vm at a free address in a given range.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn map_in_range(
        &self,
        gem: &gem::Object,
        object_range: Range<usize>,
        alignment: u64,
        range: Range<u64>,
        prot: Prot,
        guard: bool,
    ) -> Result<KernelMapping> {
        self.map_in_range_with_guard_size(
            gem,
            object_range,
            alignment,
            range,
            prot,
            if guard { UAT_PGSZ } else { 0 },
        )
    }

    /// Reserves a whole-page unmapped guard without adding it to the mapped backing.
    pub(crate) fn map_in_range_with_guard_size(
        &self,
        gem: &gem::Object,
        object_range: Range<usize>,
        alignment: u64,
        range: Range<u64>,
        prot: Prot,
        guard_size: usize,
    ) -> Result<KernelMapping> {
        self.map_in_range_with_mode(
            gem,
            object_range,
            alignment,
            range,
            prot,
            guard_size,
            mm::InsertMode::Best,
        )
    }

    /// Lowest-address placement for a monotonic search across several VMs.
    pub(crate) fn map_in_range_lowest(
        &self,
        gem: &gem::Object,
        object_range: Range<usize>,
        alignment: u64,
        range: Range<u64>,
        prot: Prot,
        guard_size: usize,
    ) -> Result<KernelMapping> {
        self.map_in_range_with_mode(
            gem,
            object_range,
            alignment,
            range,
            prot,
            guard_size,
            mm::InsertMode::Low,
        )
    }

    /// Highest-address placement, packing from the top of `range` downward.
    pub(crate) fn map_in_range_highest(
        &self,
        gem: &gem::Object,
        object_range: Range<usize>,
        alignment: u64,
        range: Range<u64>,
        prot: Prot,
        guard_size: usize,
    ) -> Result<KernelMapping> {
        self.map_in_range_with_mode(
            gem,
            object_range,
            alignment,
            range,
            prot,
            guard_size,
            mm::InsertMode::High,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn map_in_range_with_mode(
        &self,
        gem: &gem::Object,
        object_range: Range<usize>,
        alignment: u64,
        range: Range<u64>,
        prot: Prot,
        guard_size: usize,
        mode: mm::InsertMode,
    ) -> Result<KernelMapping> {
        use kernel::drm::gem::BaseObject;
        if guard_size % UAT_PGSZ != 0 {
            return Err(EINVAL);
        }
        let size = object_range
            .end
            .checked_sub(object_range.start)
            .ok_or(EINVAL)?;
        if size == 0 || object_range.end > gem.size() {
            return Err(EINVAL);
        }
        let reserved_size = size.checked_add(guard_size).ok_or(EOVERFLOW)?;
        let _residency = self.enter_residency_metadata()?;
        // End the bound-device lease before entering firmware/GPUVM waits.
        let (_bind_lease, vm_bo) = {
            let binding = self.device_binding.enter()?;
            let dev = binding.device();
            let lease = crate::gem::held_sg_table(gem, dev)?.into_lease();
            let bo = self.gpuvm.obtain(
                gem,
                pin_init!(VmBoData {
                    newest_bind: AtomicU64::new(0),
                    segments <- new_mutex!(None),
                }),
            )?;
            prepare_sgt_segments(dev, gem, &bo, &lease)?;
            (lease, bo)
        };

        let size = object_range.range();
        // SAFETY: Vm construction does not retain its initial UniqueRefGpuVm;
        // every subsequent access to VM data is serialized by the exec lock.
        let mut vm_exec = unsafe {
            self.gpuvm.exec_lock_vm(/*Some(gem)*/ None, false)?
        };
        let inner = vm_exec.unique_gpuvm.data();

        let mut vm_bo = Some(MappingBo::new(vm_bo, self.gpuvm.clone()));
        let uat_inner = inner.uat_inner.clone();
        // A failed reservation drops its payload while exec still owns GEM
        // reservations. Attach BO/GEM references only after success, since
        // their destructors may acquire the same reservation locks.
        let result = inner.mm.insert_node_in_range(
            KernelMappingInner {
                owner: self.gpuvm.clone(),
                uat_inner,
                prot,
                bo: None,
                _gem: None,
                offset: object_range.start,
                mapped_size: size,
                private: (range == self.client_private_range())
                    .then(|| self.private_bytes.clone()),
            },
            reserved_size as u64,
            alignment,
            0,
            range.start,
            range.end,
            mode,
        );
        let mut node = match result {
            Ok(node) => node,
            Err(error) => {
                drop(vm_exec);
                return Err(error);
            }
        };
        {
            let payload = node.as_mut().inner_mut();
            payload.bo = vm_bo.take();
            payload._gem = Some(gem::KernelMappingPin::new(gem));
        }

        let ret = inner.map_node(&node, prot);
        // Drop the exec_lock first, so that if map_node failed the
        // KernelMappingInner destructur does not deadlock.
        let retain = ret.is_err()
            && inner.uat_inner.m4_adopted
            && inner.uat_inner.failed.load(Ordering::Acquire);
        core::mem::drop(vm_exec);
        if retain {
            core::mem::forget(node);
            return Err(ret.err().unwrap_or(EIO));
        }
        ret?;
        if let Some(private) = node.private.as_ref() {
            let used = private.fetch_add(size as u64, Ordering::Relaxed) + size as u64;
            CLIENT_PRIVATE_HIGH_WATER.fetch_max(used, Ordering::Relaxed);
        }
        Ok(KernelMapping(ManuallyDrop::new(node)))
    }

    /// Map a GEM object into this Vm at a specific address.
    #[allow(clippy::too_many_arguments)]
    #[inline(never)]
    pub(crate) fn map_at(
        &self,
        addr: u64,
        size: usize,
        gem: &gem::Object,
        prot: Prot,
        guard: bool,
    ) -> Result<KernelMapping> {
        self.map_at_with_guard_size(addr, size, gem, prot, if guard { UAT_PGSZ } else { 0 })
    }

    /// Map a GEM object into this Vm at a specific address, followed by an unmapped guard of
    /// `guard_size` bytes (a multiple of the page size).
    #[inline(never)]
    pub(crate) fn map_at_with_guard_size(
        &self,
        addr: u64,
        size: usize,
        gem: &gem::Object,
        prot: Prot,
        guard_size: usize,
    ) -> Result<KernelMapping> {
        if guard_size & UAT_PGMSK != 0 {
            return Err(EINVAL);
        }
        let reserved_size = size.checked_add(guard_size).ok_or(EOVERFLOW)?;
        let _residency = self.enter_residency_metadata()?;
        // End the bound-device lease before entering firmware/GPUVM waits.
        let (_bind_lease, vm_bo) = {
            let binding = self.device_binding.enter()?;
            let dev = binding.device();
            let lease = crate::gem::held_sg_table(gem, dev)?.into_lease();
            let bo = self.gpuvm.obtain(
                gem,
                pin_init!(VmBoData {
                    newest_bind: AtomicU64::new(0),
                    segments <- new_mutex!(None),
                }),
            )?;
            prepare_sgt_segments(dev, gem, &bo, &lease)?;
            (lease, bo)
        };

        // SAFETY: no other UniqRefGpuVm exists so `GpuVm::exec_lock()` is safe
        let mut vm_exec = unsafe {
            self.gpuvm
                .exec_lock_vm(/*Some(&gem)*/ None, false)
                .inspect_err(|_| {
                    dev_err!(self.dev, "map_at(): Failed to exec_lock gpuvm\n");
                })?
        };
        let inner = vm_exec.unique_gpuvm.data();

        let mut vm_bo = Some(MappingBo::new(vm_bo, self.gpuvm.clone()));
        let uat_inner = inner.uat_inner.clone();
        // Keep reservation-locking destructors out of the allocator payload
        // until reservation succeeds.
        let result = inner.mm.reserve_node(
            KernelMappingInner {
                owner: self.gpuvm.clone(),
                uat_inner,
                prot,
                bo: None,
                _gem: None,
                offset: 0,
                mapped_size: size,
                private: None,
            },
            addr,
            reserved_size as u64,
            0,
        );
        let mut node = match result {
            Ok(node) => node,
            Err(error) => {
                drop(vm_exec);
                return Err(error);
            }
        };
        {
            let payload = node.as_mut().inner_mut();
            payload.bo = vm_bo.take();
            payload._gem = Some(gem::KernelMappingPin::new(gem));
        }

        let ret = inner.map_node(&node, prot);
        // Drop the exec_lock first, so that if map_node failed the
        // KernelMappingInner destructur does not deadlock.
        let retain = ret.is_err()
            && inner.uat_inner.m4_adopted
            && inner.uat_inner.failed.load(Ordering::Acquire);
        core::mem::drop(vm_exec);
        if retain {
            core::mem::forget(node);
            return Err(ret.err().unwrap_or(EIO));
        }
        ret?;
        Ok(KernelMapping(ManuallyDrop::new(node)))
    }

    /// Maps each `(addr, size, gem, prot)` of `maps` as [`Self::map_at`] without a guard does,
    /// under one residency entry, one device-binding lease and one exec lock. On failure the
    /// mappings made so far are dropped after the exec lock is released.
    #[cfg(any(CONFIG_DRM_ASAHI_G15, CONFIG_DRM_ASAHI_G16))]
    pub(crate) fn map_at_many(
        &self,
        maps: &[(u64, usize, &gem::Object, Prot)],
    ) -> Result<KVec<KernelMapping>> {
        let _residency = self.enter_residency_metadata()?;
        let mut leases = KVec::with_capacity(maps.len(), GFP_KERNEL)?;
        let mut bos = KVec::with_capacity(maps.len(), GFP_KERNEL)?;
        {
            // End the bound-device lease before entering firmware/GPUVM waits.
            let binding = self.device_binding.enter()?;
            let dev = binding.device();
            for &(_, _, gem, _) in maps {
                let lease = crate::gem::held_sg_table(gem, dev)?.into_lease();
                let bo = self.gpuvm.obtain(
                    gem,
                    pin_init!(VmBoData {
                        newest_bind: AtomicU64::new(0),
                        segments <- new_mutex!(None),
                    }),
                )?;
                // Owned with its deferred cleanup from here: an error drains it after the
                // binding ends (`bos` outlives this scope) and while the GPUVM is still held.
                bos.push(MappingBo::new(bo, self.gpuvm.clone()), GFP_KERNEL)?;
                prepare_sgt_segments(dev, gem, bos[bos.len() - 1].get()?, &lease)?;
                leases.push(lease, GFP_KERNEL)?;
            }
        }

        let mut mappings = KVec::with_capacity(maps.len(), GFP_KERNEL)?;
        // Declared before the exec lock: every reservation-locking destructor runs after it.
        let mut bos = bos.into_iter();
        let mut spare_bo = None;
        let mut failed_node = None;
        // SAFETY: no other UniqRefGpuVm exists so `GpuVm::exec_lock()` is safe
        let mut vm_exec = unsafe {
            self.gpuvm.exec_lock_vm(None, false).inspect_err(|_| {
                dev_err!(self.dev, "map_at_many(): Failed to exec_lock gpuvm\n");
            })?
        };
        let inner = vm_exec.unique_gpuvm.data();
        let mut ret = Ok(());
        for (&(addr, size, gem, prot), bo) in maps.iter().zip(&mut bos) {
            let mut vm_bo = Some(bo);
            let uat_inner = inner.uat_inner.clone();
            let result = inner.mm.reserve_node(
                KernelMappingInner {
                    owner: self.gpuvm.clone(),
                    uat_inner,
                    prot,
                    bo: None,
                    _gem: None,
                    offset: 0,
                    mapped_size: size,
                    private: None,
                },
                addr,
                size as u64,
                0,
            );
            let mut node = match result {
                Ok(node) => node,
                Err(error) => {
                    spare_bo = vm_bo;
                    ret = Err(error);
                    break;
                }
            };
            {
                let payload = node.as_mut().inner_mut();
                payload.bo = vm_bo.take();
                payload._gem = Some(gem::KernelMappingPin::new(gem));
            }
            if let Err(error) = inner.map_node(&node, prot) {
                if inner.uat_inner.m4_adopted && inner.uat_inner.failed.load(Ordering::Acquire) {
                    core::mem::forget(node);
                } else {
                    failed_node = Some(node);
                }
                ret = Err(error);
                break;
            }
            // One slot per entry of `maps` is reserved: this cannot fail.
            let _ = mappings.push_within_capacity(KernelMapping(ManuallyDrop::new(node)));
        }
        core::mem::drop(vm_exec);
        drop((spare_bo, failed_node));
        ret?;
        Ok(mappings)
    }

    /// Map a range of a GEM object into this Vm using GPUVM.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn bind_object<'drm>(
        &self,
        device: &'drm AsahiDrmDevice<Registered>,
        gem: &gem::Object,
        addr: u64,
        size: u64,
        offset: u64,
        prot: Prot,
        single_page: bool,
    ) -> Result {
        let _residency = self.enter_residency_metadata()?;
        gem::validate_vm_binding(gem, self)?;
        self.wait_for_user_map_admission()?;
        // Pin and copy backing before taking BO or DMA reservation locks.
        let dev: &device::Device<device::Bound> = device.as_ref().as_ref();
        let _bind_lease = crate::gem::held_user_sg_table(gem, dev, prot)?.into_lease();
        let vm_bo = self
            .gpuvm
            .obtain(gem, pin_init!(VmBoData {
                newest_bind: AtomicU64::new(0),
                segments <- new_mutex!(None),
            }))?;
        prepare_sgt_segments(dev, gem, &vm_bo, &_bind_lease)?;

        let mut resources = VmOpResources::with_gpuvas(self.memory_client())?;

        // Mapping needs a complete context
        let mut ctx = StepContext::new(Some(device.as_ref().as_ref()), prot, &mut resources)?;

        // SAFETY: Vm construction does not retain its initial UniqueRefGpuVm;
        // every subsequent access to VM data is serialized by the exec lock.
        let mut vm_exec = unsafe {
            self.gpuvm.exec_lock_vm(/*Some(&gem)*/ None, false)?
        };
        let inner = vm_exec.unique_gpuvm.data();

        // Preallocate the page tables, to fail early if we ENOMEM
        inner.page_table.alloc_pages(addr..(addr + size))?;

        if (addr | size | offset) & (UAT_PGMSK as u64) != 0 {
            dev_err!(
                inner.dev.as_ref(),
                "MMU: Map step {:#x} [{:#x}] -> {:#x} is not page-aligned\n",
                offset,
                size,
                addr
            );
            return Err(EINVAL);
        }

        let (flags, gem_range) = if single_page {
            ((GpuVaFlag::REPEAT).into(), UAT_PGSZ as u32)
        } else if prot.is_gpu_cached() {
            (GpuVaFlags::from(GPUVA_CACHED), 0u32)
        } else {
            (GpuVaFlags::empty(), 0u32)
        };
        let _gem_range = 0u32;

        mod_dev_dbg!(
            inner.dev,
            "MMU: sm_map: {:#x} [{:#x}] -> {:#x}\n",
            offset,
            size,
            addr
        );
        let _commit = self.mapping_commit()?;

        let req = OpMapRequest {
            addr,
            range: size,
            gem_offset: offset,
            gem_range,
            vm_bo: &vm_bo,
            context: &mut ctx,
            flags,
        };
        vm_exec.unique_gpuvm.sm_map(req)
    }

    /// Spend the binding generation only for an incarnation exposed to firmware.
    ///
    /// G16 publishes jobs inside a `SignallingGuard` section, so this must not take the VM
    /// reservation: a thread holding it may wait for a fence that this publication signals.
    pub(crate) fn mark_binding_published(&self) -> Result {
        let uat = &self.uat_inner;
        let binding = self.binding.lock();
        let slot = binding.binding.as_ref().ok_or(EIO)?.slot() as usize + UAT_USER_CTX_START;
        let mut shared = uat.lock();
        if shared.owned_user_roots[slot] != tagged_root(binding.ttb, slot)
            || shared.ttbs()[slot].ttb0.load(Ordering::Acquire) != shared.owned_user_roots[slot]
        {
            return Err(EIO);
        }
        shared.binding_published[slot] = true;
        Ok(())
    }

    /// Add a direct MMIO mapping to this Vm at a free address.
    pub(crate) fn map_io(
        &self,
        dev: &device::Device,
        iova: u64,
        phys: usize,
        size: usize,
        prot: Prot,
    ) -> Result<KernelMapping> {
        // SAFETY: Vm construction does not retain its initial UniqueRefGpuVm;
        // every subsequent access to VM data is serialized by the exec lock.
        let mut vm_exec = unsafe { self.gpuvm.exec_lock_vm(None, false)? };

        if (iova as usize | phys | size) & UAT_PGMSK != 0 {
            dev_err!(
                dev,
                "MMU: KernelMapping {:#x}:{:#x} -> {:#x} is not page-aligned\n",
                phys,
                size,
                iova
            );
            return Err(EINVAL);
        }

        crate::debug! {
            dev_info!(dev, "MMU: IO map: {:#x}:{:#x} -> {:#x}\n", phys, size, iova);
        }

        let inner = vm_exec.unique_gpuvm.data();
        let uat_inner = inner.uat_inner.clone();
        let node = inner.mm.reserve_node(
            KernelMappingInner {
                owner: self.gpuvm.clone(),
                uat_inner,
                prot,
                bo: None,
                _gem: None,
                offset: 0,
                mapped_size: size,
                private: None,
            },
            iova,
            size as u64,
            0,
        )?;

        let end = iova.checked_add(size as u64).ok_or(EOVERFLOW)?;
        inner.page_table.prepare_map(iova..end)?;
        let transaction_uat = inner.uat_inner.clone();
        let handoff = transaction_uat.lock_m4_upper(inner.is_kernel)?;
        let mutation = inner.mapping_mutation();
        // As for kernel mappings: refuse another mapping's leaves before the discard below
        // could clear them.
        if let Err(error) = inner.page_table.ensure_unmapped(iova..end) {
            drop(mutation);
            drop(handoff);
            return Err(error);
        }
        let ret = inner
            .page_table
            .map_pages(iova..end, phys as PhysicalAddr, prot, false);
        #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
        let ret = ret.and_then(|()| inner.sync_firmware_window(iova..end));
        let discard = if ret.is_err() {
            inner.page_table.discard_partial_map(iova..end)
        } else {
            Ok(())
        };
        drop(handoff);
        if ret.is_err() {
            inner.finish_failed_map(iova, size);
        } else {
            inner.tlbi_contexts_naming_root(iova, size);
        }
        let retain = discard.is_err() && inner.uat_inner.m4_adopted;
        if retain {
            inner.uat_inner.failed.store(true, Ordering::Release);
        }
        drop(mutation);
        drop(vm_exec);
        if retain {
            core::mem::forget(node);
            return Err(ret.err().unwrap_or(EIO));
        }
        ret?;
        Ok(KernelMapping(ManuallyDrop::new(node)))
    }

    /// Whether this VM's firmware qualifies cached user binds
    /// (`DRM_ASAHI_BIND_CACHED`). On G17 (`PublishedRoots`: T6040/M4 Pro,
    /// T6050/M5) and G18/T8152 (`is_no_peer`), GPU-only (`AP_GPU`) cached
    /// leaves are downgraded to uncached + TLB-invalidated before unmap.
    pub(crate) fn cached_user_binds(&self) -> bool {
        // An adopted VM carries no qualified teardown for cached mappings at
        // all (the Drop path retains them), so the flag stays refused there.
        (self.uat_inner.firmware.is_no_peer()
            || matches!(self.uat_inner.firmware, UatFirmware::PublishedRoots { .. }))
            && !self.uat_inner.m4_adopted
    }

    /// Unmap everything in an address range.
    pub(crate) fn unmap_range<'drm>(
        &self,
        dev: Option<&'drm device::Device<Bound>>,
        iova: u64,
        size: u64,
    ) -> Result {
        if self.defer_unmap(iova, size)? {
            return Ok(());
        }
        self.unmap_range_commit(dev, iova, size, true)
    }

    fn unmap_prepared_locked(
        &self,
        inner: &mut gpuvm::GpuVmInnerGuard<'_, VmInner>,
        unmap: &mut bind::PreparedUserUnmap,
    ) -> Result {
        let mut ctx = StepContext::new(None, Prot::default(), &mut unmap.resources)?;
        // SAFETY: step_unmap/step_remap modify this VM's translations and
        // immediate GPUVA metadata only, using the retained split nodes. They
        // do not access external BO backing and defer all BO reference puts.
        let result = unsafe { inner.sm_unmap_inner(unmap.iova, unmap.size, &mut ctx) };
        if result.is_ok() {
            self.untrack_shared_range(unmap.iova, unmap.size);
        }
        result
    }

    fn unmap_range_commit<'drm>(
        &self,
        dev: Option<&'drm device::Device<Bound>>,
        iova: u64,
        size: u64,
        user: bool,
    ) -> Result {
        let _residency = self.enter_retirement_residency();
        let mut resources = VmOpResources::for_unmap()?;
        let mut ctx = StepContext::new(dev, Prot::default(), &mut resources)?;

        // SAFETY: Vm construction does not retain its initial UniqueRefGpuVm;
        // every subsequent access to VM data is serialized by the exec lock.
        let mut vm_exec = unsafe { self.gpuvm.exec_lock_vm(None, false)? };

        mod_dev_dbg!(self.dev, "MMU: sm_unmap: {:#x}:{:#x}\n", iova, size);
        let _commit = if user {
            match self.mapping_commit() {
                Ok(guard) => guard,
                Err(error) => {
                    drop(vm_exec);
                    if self.defer_unmap(iova, size)? {
                        return Ok(());
                    }
                    return Err(error);
                }
            }
        } else {
            None
        };
        vm_exec.unique_gpuvm.sm_unmap(iova, size, &mut ctx)?;
        self.untrack_shared_range(iova, size);
        Ok(())
    }

    fn drop_mappings_now(&self, gem: &gem::Object) -> Result {
        let _residency = self.enter_retirement_residency();
        // Removing whole mappings only does unmaps, so no preallocated VAs
        let mut resources = VmOpResources::without_gpuvas();
        let mut ctx = StepContext::new(None, Prot::default(), &mut resources)?;

        // SAFETY: See `lock_vm()`.
        let mut vm_exec = match unsafe { self.gpuvm.exec_lock_vm(None, false) } {
            Err(error) if error == ENOMEM => return self.drop_mappings_low_memory(gem),
            result => result?,
        };

        if let Some(bo) = vm_exec.unique_gpuvm.find_bo(gem) {
            mod_dev_dbg!(self.dev, "MMU: bo_unmap\n");
            let result = vm_exec
                .unique_gpuvm
                .with_deferred_tlbi(|vm| vm.bo_unmap(&mut ctx, &bo));
            if result.is_ok() {
                // The close callback or deferred object list retains this GEM,
                // so clearing its candidate cannot release its final reference.
                self.untrack_shared_object(gem);
            }
            mod_dev_dbg!(self.dev, "MMU: bo_unmap done\n");
            // GpuVmBo::dec_ref() queues the BO on gpuvm->bo_defer via
            // drm_gpuvm_bo_put_deferred(). Always release VM reservations
            // before dropping the BO and draining deferred cleanup so the
            // GEM object and its memacct charge are released immediately on
            // GEM_CLOSE.
            core::mem::drop(vm_exec);
            core::mem::drop(bo);
            self.bo_deferred_cleanup();
            if result == Err(ENOMEM) {
                return self.drop_mappings_low_memory(gem);
            }
            result?;
        }
        Ok(())
    }

    fn drop_mappings_before(&self, gem: &gem::Object, sequence: u64) -> Result {
        let _residency = self.enter_retirement_residency();
        // Removing whole mappings only does unmaps, so no preallocated VAs
        // are needed for the indexed path.
        let mut resources = VmOpResources::without_gpuvas();
        let mut ctx = StepContext::new(None, Prot::default(), &mut resources)?;

        // The BO's newest sequence is checked under the same lock as binds. If
        // it is not newer than the close, every mapping belongs to that close
        // and the per-object list is safe and substantially cheaper to walk.
        // SAFETY: See `lock_vm()`.
        let mut vm_exec = match unsafe { self.gpuvm.exec_lock_vm(None, false) } {
            Err(error) if error == ENOMEM => {
                return self.drop_mappings_filtered(gem, sequence);
            }
            result => result?,
        };
        let Some(bo) = vm_exec.unique_gpuvm.find_bo(gem) else {
            return Ok(());
        };
        if bo.data().newest_bind.load(Ordering::Relaxed) > sequence {
            drop(vm_exec);
            drop(bo);
            return self.drop_mappings_filtered(gem, sequence);
        }

        mod_dev_dbg!(self.dev, "MMU: deferred bo_unmap\n");
        let result = vm_exec
            .unique_gpuvm
            .with_deferred_tlbi(|vm| vm.bo_unmap(&mut ctx, &bo));
        if result.is_ok() {
            self.untrack_shared_object_before(gem, sequence);
        }
        drop(vm_exec);
        drop(bo);
        self.bo_deferred_cleanup();
        if result == Err(ENOMEM) {
            return self.drop_mappings_filtered(gem, sequence);
        }
        result
    }

    /// A newer binding shares the BO list, so select the closed generation by
    /// walking the VM without allocating. This is also the ENOMEM fallback.
    fn drop_mappings_filtered(&self, gem: &gem::Object, sequence: u64) -> Result {
        let mut inner = self.gpuvm.lock_inner();
        let result = inner.with_deferred_tlbi(|inner| {
            inner.unmap_object_where(
                gem,
                |va| va.data().bind_sequence <= sequence,
                VmInner::unmap_gpuva,
            )
        });
        if result.is_ok() {
            self.untrack_shared_object_before(gem, sequence);
        }
        drop(inner);
        self.bo_deferred_cleanup();
        result
    }

    /// Preserve the indexed fast path normally; memory pressure must not lose
    /// accepted object cleanup just because an exec or operation list failed.
    fn drop_mappings_low_memory(&self, gem: &gem::Object) -> Result {
        let mut inner = self.gpuvm.lock_inner();
        let result =
            inner.with_deferred_tlbi(|inner| inner.unmap_object(gem, VmInner::unmap_gpuva));
        if result.is_ok() {
            self.untrack_shared_object(gem);
        }
        drop(inner);
        self.bo_deferred_cleanup();
        result
    }

    pub(crate) fn translate_iova(&self, address: u64) -> Result<u64> {
        // SAFETY: See `lock_vm()`. A page-table read needs only the VM's own reservation, not
        // every external object's: G18 translates each page of a job's mappings on every
        // submission, and locking all external objects made each translation cost O(external
        // objects).
        let mut vm_exec = unsafe { self.gpuvm.exec_lock_vm(None, false)? };
        vm_exec.unique_gpuvm.data().page_table.translate_iova(address)
    }

    /// [`Self::translate_iova`] of `address + k * UAT_PGSZ` for each `k` below
    /// `bytes.div_ceil(UAT_PGSZ)`, under one lock and one page-table walk.
    pub(crate) fn translate_pages(&self, address: u64, bytes: usize) -> Result<KVec<u64>> {
        let offset = address & UAT_PGMSK as u64;
        let start = address - offset;
        let pages = bytes.div_ceil(UAT_PGSZ);
        let end = start.checked_add((pages as u64) << UAT_PGBIT).ok_or(EINVAL)?;
        let mut physical = KVec::from_elem(0u64, pages, GFP_KERNEL)?;
        if pages == 0 {
            return Ok(physical);
        }
        {
            // SAFETY: See `lock_vm()`, and `translate_iova()` for why the VM's reservation
            // suffices.
            let mut vm_exec = unsafe { self.gpuvm.exec_lock_vm(None, false)? };
            vm_exec
                .unique_gpuvm
                .data()
                .page_table
                .translate_pages(start..end, &mut physical)?;
        }
        for frame in physical.iter_mut() {
            *frame |= offset;
        }
        Ok(physical)
    }

    /// [`Self::translate_iova`] for each of `addresses`, under one lock.
    pub(crate) fn translate_each(&self, addresses: &[u64]) -> Result<KVec<u64>> {
        let mut physical = KVec::with_capacity(addresses.len(), GFP_KERNEL)?;
        // SAFETY: As in `translate_pages()`.
        let mut vm_exec = unsafe { self.gpuvm.exec_lock_vm(None, false)? };
        let page_table = &mut vm_exec.unique_gpuvm.data().page_table;
        for &address in addresses {
            physical.push(page_table.translate_iova(address)?, GFP_KERNEL)?;
        }
        Ok(physical)
    }

    /// Returns the dummy GEM object used to hold the shared DMA reservation locks
    pub(crate) fn get_resv_obj(&self) -> ARef<gem::Object> {
        self.dummy_obj.clone()
    }

    /// Check whether an object is external to this GpuVm
    pub(crate) fn is_extobj(&self, gem: &gem::Object) -> bool {
        self.gpuvm.is_extobj(gem)
    }

    /// Perform deferred cleanup for this GpuVm
    pub(crate) fn bo_deferred_cleanup(&self) {
        self.gpuvm.deferred_cleanup()
    }
}

impl Drop for VmInner {
    fn drop(&mut self) {
        let mut binding = self.binding.lock();
        assert_eq!(binding.active_users, 0);

        mod_pr_debug!(
            "VmInner::Drop [{}]: bind_token={:?}\n",
            self.id,
            binding.bind_token
        );

        // Make sure this VM is not mapped to a TTB if it was
        if let Some(token) = binding.bind_token.take() {
            let idx = (token.last_slot() as usize) + UAT_USER_CTX_START;
            let ttb = self.ttb() | TTBR_VALID | (idx as u64) << TTBR_ASID_SHIFT;

            let mut transaction = match self.uat_inner.lock_handoff() {
                Ok(guard) => guard,
                Err(_) => {
                    self.page_table.retain();
                    pr_err!(
                        "MMU: retaining M4 VM {} page tables after PPL failure\n",
                        self.id
                    );
                    return;
                }
            };
            let uat_inner = transaction.shared_mut();
            let handoff_cur = uat_inner.handoff().current_slot();
            let ttb_cur = uat_inner.ttbs()[idx].ttb0.load(Ordering::SeqCst);
            let inval = ttb_cur == ttb;
            if inval {
                if handoff_cur == Some(idx as u32) {
                    pr_err!(
                        "VmInner::drop owning slot {}, but it is currently in use by the ASC?\n",
                        idx
                    );
                }
                uat_inner.ttbs()[idx].ttb0.store(0, Ordering::SeqCst);
                uat_inner.ttbs()[idx].ttb1.store(0, Ordering::SeqCst);
                uat_inner.owned_user_roots[idx] = 0;
                uat_inner.publish_slot(idx);
            }
            drop(transaction);

            // In principle we dropped all the KernelMappings already, but we might as
            // well play it safe and invalidate the whole ASID.
            if inval {
                mod_pr_debug!(
                    "VmInner::Drop [{}]: need inval for ASID {:#x}\n",
                    self.id,
                    idx
                );
                mem::sync();
                mem::tlbi_asid(idx as u8);
                mem::sync();
            }
        }
    }
}

/// Physical regions of a UAT whose handoff the generation has already established itself
/// ([`Uat::new_adopted`]). None of them needs to be in the kernel linear map.
#[cfg(any(CONFIG_DRM_ASAHI_UAT_ADOPTION, CONFIG_DRM_ASAHI_G16))]
pub(crate) struct AdoptedRegions {
    /// The handoff region (PPL magic, lock and flush requests).
    pub(crate) handoff: Range<PhysicalAddr>,
    /// The TTBAT.
    pub(crate) ttbs: Range<PhysicalAddr>,
    /// The firmware kernel (upper) root, which every user context names as its upper half.
    pub(crate) kernel_root: PhysicalAddr,
}

impl Uat {
    /// Common AP and firmware exclusion for G16's reserved-table window. Acquire
    /// immutable root addresses before this guard, preserving binding -> UAT lock order.
    #[cfg(CONFIG_DRM_ASAHI_G16)]
    pub(crate) fn lock_m4_handoff(&self) -> Result<M4HandoffGuard<'_>> {
        if !self.inner.m4_adopted {
            return Err(EINVAL);
        }
        Ok(M4HandoffGuard {
            _transaction: self.inner.lock_handoff()?,
        })
    }

    #[cfg(any(CONFIG_DRM_ASAHI_UAT_ADOPTION, CONFIG_DRM_ASAHI_G16))]
    /// Map a region given by its physical range, write-combined.
    fn map_physical(
        range: &Range<PhysicalAddr>,
        min_size: usize,
        reserved_ram: bool,
    ) -> Result<UatRegion> {
        let size: usize = (range.end.checked_sub(range.start).ok_or(EINVAL)?).try_into()?;
        if size < min_size || range.start & (UAT_PGMSK as PhysicalAddr) != 0 {
            return Err(EINVAL);
        }
        // SAFETY: All-zero is a valid `struct resource` (no name, parent or children).
        let mut raw: kernel::bindings::resource = unsafe { core::mem::zeroed() };
        raw.start = range.start;
        raw.end = range.end - 1;
        raw.flags = kernel::bindings::IORESOURCE_MEM as usize;
        // SAFETY: `Resource` is a transparent wrapper around `Opaque<bindings::resource>`, and
        // `raw` describes a valid memory range.
        let res: io::resource::Resource =
            unsafe { core::mem::transmute(kernel::types::Opaque::new(raw)) };
        let flags = io::mem::MemFlag::WC;
        #[cfg(CONFIG_DRM_ASAHI_UAT_ADOPTION)]
        let flags = if reserved_ram {
            // G15 admits only whole reserved RAM pages or wholly non-RAM carveouts.
            if crate::g15::memory_mode(range.start, size as u64)?
                == kernel::bindings::MEMREMAP_WB as u32
            {
                io::mem::MemFlag::WB
            } else {
                flags
            }
        } else {
            flags
        };
        #[cfg(not(CONFIG_DRM_ASAHI_UAT_ADOPTION))]
        let _ = reserved_ram;
        // SAFETY: The UAT regions are only accessed through this mapping by the CPU;
        // the GPU reaches them through its own translation.
        let map = unsafe { io::mem::Mem::try_new(res, flags.into()) }?;
        Ok(UatRegion {
            base: range.start,
            map,
        })
    }

    #[cfg(any(CONFIG_DRM_ASAHI_UAT_ADOPTION, CONFIG_DRM_ASAHI_G16))]
    /// Creates a `Uat` for a handoff that the caller establishes itself (G15).
    ///
    /// This only maps the handoff and the TTBAT (write-combined); neither is written here. The
    /// caller performs the PPL magic exchange and installs TTBAT context 0 before any user `Vm` is
    /// bound, naming [`Self::kernel_lower_vm`] as its lower half and `regions.kernel_root` as its
    /// upper half. Bound user `Vm`s also name `regions.kernel_root` as their upper half.
    ///
    /// The firmware kernel root is not in the kernel linear map, so the driver cannot walk it.
    /// [`Self::kernel_vm`] instead manages the driver window (the kernel range) below a
    /// driver-owned shadow root that no context names: the caller links the window's second-level
    /// entries ([`Self::kernel_window_root`]) into the firmware's own table for that window after
    /// mapping and before the firmware uses the new addresses. Page tables are never freed on
    /// unmap, so linked entries stay valid.
    #[allow(dead_code)]
    pub(crate) fn new_adopted(
        dev: &driver::AsahiDrmDevice,
        geometry: UatGeometry,
        regions: &AdoptedRegions,
    ) -> Result<Self> {
        Self::new_adopted_inner(dev, geometry, regions, true, true)
    }

    /// Creates the same owned-RAM adopted UAT, choosing whether application contexts also
    /// name the firmware upper root. M4 qualifies only context 0 for firmware-upper access;
    /// its application contexts name an empty upper root. G15 preserves its existing shared
    /// upper.
    #[cfg(CONFIG_DRM_ASAHI_G16)]
    pub(crate) fn new_adopted_with_user_upper(
        dev: &driver::AsahiDrmDevice,
        geometry: UatGeometry,
        regions: &AdoptedRegions,
        map_kernel_to_user: bool,
    ) -> Result<Self> {
        Self::new_adopted_inner(dev, geometry, regions, map_kernel_to_user, false)
    }

    /// As [`Self::new_adopted_with_user_upper`], for regions that may be reserved System RAM:
    /// each is mapped write-back when it is RAM and write-combined when it is a carveout, as
    /// [`Self::new_adopted`] does. The M3 boot loaders leave the handoff and TTBAT regions in
    /// the kernel's memory map as reserved RAM, which a write-combined mapping is refused for.
    #[cfg(CONFIG_DRM_ASAHI_M3_T8122)]
    pub(crate) fn new_adopted_ram_with_user_upper(
        dev: &driver::AsahiDrmDevice,
        geometry: UatGeometry,
        regions: &AdoptedRegions,
        map_kernel_to_user: bool,
    ) -> Result<Self> {
        Self::new_adopted_inner(dev, geometry, regions, map_kernel_to_user, true)
    }

    #[cfg(any(CONFIG_DRM_ASAHI_UAT_ADOPTION, CONFIG_DRM_ASAHI_G16))]
    fn new_adopted_inner(
        dev: &driver::AsahiDrmDevice,
        geometry: UatGeometry,
        regions: &AdoptedRegions,
        map_kernel_to_user: bool,
        reserved_ram: bool,
    ) -> Result<Self> {
        let handoff_rgn = Self::map_physical(&regions.handoff, HANDOFF_SIZE, reserved_ram)?;
        let ttbs_rgn = Self::map_physical(&regions.ttbs, SLOTS_SIZE, reserved_ram)?;

        // SAFETY: The Handoff struct layout matches the firmware's view of memory at this
        // address, and the region is at least large enough per the check above.
        let handoff = unsafe { &handoff_rgn.map.ptr().cast::<Handoff>().as_ref().unwrap() };

        // Only the M4 backend gives its contexts the empty root: the M3 runtime, whose regions
        // may be reserved RAM, has not been tested with one.
        let user_upper = if map_kernel_to_user || reserved_ram {
            None
        } else {
            let mut root = UatPageTable::new(geometry.ias, geometry.oas)?;
            root.enable_clean_poc()?;
            Some(root)
        };

        let inner = Arc::pin_init(
            try_pin_init!(UatInner {
                firmware: UatFirmware::Handoff,
                m4_adopted: !map_kernel_to_user,
                failed: AtomicBool::new(false),
                firmware_epoch: AtomicU32::new(0),
                client_epoch: AtomicU32::new(0),
                // The G15 UAT walker does not snoop the CPU caches.
                clean_poc: true,
                reserved: None,
                quirks: UatQuirks::DEFAULT,
                handoff_flush <- pin_init::pin_init_array_from_fn(|i| {
                    new_mutex!(HandoffFlush(&handoff.flush[i]), "handoff_flush")
                }),
                shared <- new_mutex!(
                    UatShared {
                        kernel_ttb1: regions.kernel_root,
                        execution_contexts: !EXECUTION_CONTEXT_MASK,
                        context_generations: [0; UAT_NUM_CTX],
                        context_returns: [0; UAT_NUM_CTX],
                        context_fences: [0; UAT_NUM_CTX],
                        context_holds: [0; UAT_NUM_CTX],
                        context_clock: 0,
                        context_fence_overruns: 0,
                        binding_generations: [0; UAT_NUM_CTX],
                        binding_published: [false; UAT_NUM_CTX],
                        owned_user_roots: [0; UAT_NUM_CTX],
                        secondary_ttb1: None,
                        map_kernel_to_user,
                        user_upper,
                        handoff_rgn,
                        ttbs_rgn,
                        clean_poc: true,
                        quirks: UatQuirks::DEFAULT,
                    },
                    "uat_shared"
                ),
            }),
            GFP_KERNEL,
        )?;

        // The shadow root is retained for the lifetime of the driver window it describes.
        let shadow = kernel::page::Page::alloc_page(GFP_KERNEL | __GFP_ZERO)?;
        let shadow_root = kernel::page::Page::into_phys(shadow);

        let kernel_lower_vm = Vm::new(
            dev.into(),
            inner.clone(),
            geometry.user_range(),
            geometry,
            None,
            1,
        )?;
        let kernel_vm = Vm::new(
            dev.into(),
            inner.clone(),
            geometry.kernel_range(),
            geometry,
            Some(shadow_root),
            0,
        )?;

        Ok(Self {
            dev: dev.into(),
            geometry,
            kernel_vm,
            kernel_lower_vm,
            m5: false,
            inner,
            slots: slotalloc::SlotAllocator::new(
                UAT_USER_CTX as u32,
                (),
                |_inner, _slot| Some(SlotInner()),
                c_str!("Uat::SlotAllocator"),
                static_lock_class!(),
                static_lock_class!(),
            )?,
        })
    }

    #[cfg(any(CONFIG_DRM_ASAHI_UAT_ADOPTION, CONFIG_DRM_ASAHI_G16))]
    /// Root of the kernel lower `Vm`, for TTBAT context 0 of an adopted handoff.
    pub(crate) fn kernel_lower_root(&self) -> PhysicalAddr {
        self.kernel_lower_vm.ttb()
    }

    #[cfg(any(CONFIG_DRM_ASAHI_UAT_ADOPTION, CONFIG_DRM_ASAHI_G16))]
    /// Root whose driver-window entry names the second-level table of [`Self::kernel_vm`]'s
    /// driver window. With [`Self::new_adopted`] this is the shadow root that no context names.
    pub(crate) fn kernel_window_root(&self) -> PhysicalAddr {
        self.kernel_vm.ttb()
    }

    /// Map a bootloader-preallocated memory region
    fn map_region(
        dev: &device::Device,
        name: &CStr,
        size: usize,
        cached: bool,
    ) -> Result<UatRegion> {
        let of_node = dev.of_node().ok_or(EINVAL)?;
        let res = of_node.reserved_mem_region_to_resource_byname(name)?;
        let base = res.start();
        let res_size = res.size().try_into()?;

        if size > res_size {
            dev_err!(
                dev,
                "Region {} is too small (expected {}, got {})\n",
                name,
                size,
                res_size
            );
            return Err(ENOMEM);
        }

        let flags = if cached {
            io::mem::MemFlag::WB
        } else {
            io::mem::MemFlag::WC
        };

        // SAFETY: The safety of this operation hinges on the correctness of
        // much of this file and also the `pgtable` module, so it is difficult
        // to prove in a single safety comment. Such is life with raw GPU
        // page table management...
        let map = unsafe { io::mem::Mem::try_new(res, flags.into()) }.inspect_err(|_| {
            dev_err!(dev, "Failed to remap {} mem resource\n", name);
        })?;

        Ok(UatRegion { base, map })
    }

    /// Returns a reference to the global kernel (upper half) `Vm`
    pub(crate) fn kernel_vm(&self) -> &Vm {
        &self.kernel_vm
    }

    /// Returns a reference to the local kernel (lower half) `Vm`
    pub(crate) fn kernel_lower_vm(&self) -> &Vm {
        &self.kernel_lower_vm
    }

    /// Links the kernel lower root's tables for each range, with no mappings. A published-roots
    /// firmware samples that root's top-level entries only when it starts.
    pub(crate) fn prepare_lower_tables(&self, ranges: &[Range<u64>]) -> Result {
        Self::prepare_tables(&self.kernel_lower_vm, ranges)
    }

    /// Links the kernel window's tables for each range, with no mappings, so they can be
    /// pre-populated before [`FirmwareWindow::mirror`] (and mirrored dynamically if a
    /// [`FirmwareWindow`] is already attached). Page tables are only freed with their VM, so
    /// linked leaf tables stay where their L2 descriptors name them.
    #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
    pub(crate) fn prepare_kernel_tables(&self, ranges: &[Range<u64>]) -> Result {
        Self::prepare_tables(&self.kernel_vm, ranges)
    }

    /// Attaches an installed [`FirmwareWindow`] to the kernel VM so every later mapping into
    /// the kernel window mirrors newly allocated L2 tables into `shared_l2` before returning.
    #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
    pub(crate) fn attach_firmware_window(&self, window: FirmwareWindow) {
        let mut inner = self.kernel_vm.gpuvm.lock_inner();
        // Retain any previously attached live window rather than unmapping firmware regions.
        if let Some(prev) = inner.firmware_window.replace(window) {
            core::mem::forget(prev);
        }
    }

    fn prepare_tables(vm: &Vm, ranges: &[Range<u64>]) -> Result {
        let mut inner = lock_vm(&vm.gpuvm, None, false)?;
        for range in ranges {
            inner.page_table.alloc_pages(range.clone())?;
            #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
            inner.sync_firmware_window(range.clone())?;
        }
        Ok(())
    }

    /// Installed descriptor and bind contexts rooted in this user VM. A graph
    /// constructor checks this before changing a retained pool's mappings.
    pub(crate) fn vm_context_mask(&self, vm: &Vm) -> Result<u64> {
        if !matches!(self.inner.firmware, UatFirmware::PublishedRoots { .. }) {
            return Err(EINVAL);
        }
        let root = {
            let owner = vm.gpuvm.lock_inner();
            if owner.is_kernel || !Arc::ptr_eq(&owner.uat_inner, &self.inner) {
                return Err(EINVAL);
            }
            owner.ttb()
        };
        Ok(self
            .inner
            .lock()
            .contexts_naming_root(root, self.inner.m4_adopted))
    }

    /// Publish a completed alias set before its descriptors become visible.
    /// Match actual roots, including independently allocated execution contexts.
    pub(crate) fn flush_vm_contexts(&self, vm: &Vm) -> Result<u64> {
        let contexts = self.vm_context_mask(vm)?;
        if contexts == 0 {
            return Err(ENOENT);
        }
        mem::sync();
        for context in 0..UAT_NUM_CTX {
            if contexts & (1u64 << context) != 0 {
                mem::tlbi_asid(context as u8);
            }
        }
        mem::sync();
        Ok(contexts)
    }

    /// Returns the base physical address of the TTBAT region.
    pub(crate) fn ttb_base(&self) -> u64 {
        let inner = self.inner.lock();

        inner.ttbs_rgn.base
    }

    /// Binds a `Vm` to a slot, preferring the last used one.
    pub(crate) fn bind(&self, vm: &Vm) -> Result<VmBind> {
        self.bind_inner(vm, true)
    }

    /// Binds a VM without waiting for another slot owner to retire.
    #[cfg(any(CONFIG_DRM_ASAHI_G15, CONFIG_DRM_ASAHI_G14_V27_2))]
    pub(crate) fn try_bind(&self, vm: &Vm) -> Result<VmBind> {
        self.bind_inner(vm, false)
    }

    fn bind_inner(&self, vm: &Vm, wait: bool) -> Result<VmBind> {
        // T8152 uses the module-1134 M5 execution-context leases (`mmu::t8152`); the slot
        // allocator would claim contexts the leases own.
        if self.inner.firmware.is_no_peer() {
            return Err(ENOTSUPP);
        }
        self.inner.check_m4()?;
        let mut binding = vm.binding.lock();
        self.inner.check_m4()?;

        if binding.binding.is_none() {
            assert_eq!(binding.active_users, 0);

            let isolation = module_parameters::robust_isolation.value() != 0;

            self.slots.set_limit(if isolation {
                NonZeroUsize::new(1)
            } else {
                None
            });

            let slot = if wait {
                self.slots.get(binding.bind_token)?
            } else {
                self.slots.try_get(binding.bind_token)?
            };
            if slot.changed() {
                mod_pr_debug!("Vm Bind [{}]: bind_token={:?}\n", vm.id, slot.token(),);
                let idx = (slot.slot() as usize) + UAT_USER_CTX_START;
                let ttb = binding.ttb | TTBR_VALID | (idx as u64) << TTBR_ASID_SHIFT;

                let mut transaction = self.inner.lock_handoff()?;
                let uat_inner = transaction.shared_mut();
                // On M4, empty bind/close churn must not wrap the wire generation
                // back to firmware's last observed identity for a different root.
                let previous = uat_inner.binding_generations[idx];
                let incarnation = if !self.inner.m4_adopted
                    || previous == 0
                    || uat_inner.binding_published[idx]
                {
                    previous.checked_add(1).ok_or(EOVERFLOW)?
                } else {
                    previous
                };

                let ttb1 = application_ttb1(uat_inner.application_upper(), idx);

                let ttbs = uat_inner.ttbs();
                if uat_inner.handoff().current_slot() == Some(idx as u32) {
                    pr_err!(
                        "Vm::bind to slot {}, but it is currently in use by the ASC?\n",
                        idx
                    );
                }
                ttbs[idx].ttb0.store(ttb, Ordering::Release);
                ttbs[idx].ttb1.store(ttb1, Ordering::Release);
                uat_inner.binding_generations[idx] = incarnation;
                uat_inner.binding_published[idx] = false;
                uat_inner.owned_user_roots[idx] = ttb;
                binding.generation = binding_wire_generation(incarnation);
                uat_inner.publish_slot(idx);
                drop(transaction);

                // Make sure all TLB entries from the previous owner of this ASID are gone
                mem::sync();
                mem::tlbi_asid(idx as u8);
                mem::sync();
            }

            binding.bind_token = Some(slot.token());
            binding.binding = Some(slot);
        }

        binding.active_users += 1;

        let slot = binding.binding.as_ref().unwrap().slot() + UAT_USER_CTX_START as u32;
        mod_pr_debug!("MMU: slot {} active users {}\n", slot, binding.active_users);
        Ok(VmBind(vm.clone(), slot))
    }

    /// Confirms the exact stopped-adopted M4 TTBAT contract. The same mutex serializes every
    /// host root installation/removal; firmware does not write these words. An unexpected
    /// observed root is an error, never a new ownership grant.
    #[cfg(CONFIG_DRM_ASAHI_G16)]
    pub(crate) fn check_adopted_bindings(&self) -> Result {
        self.inner.check_m4()?;
        // Binding locks precede the global UAT lock, as in bind().
        let lower = self.kernel_lower_vm.ttb() | TTBR_VALID;
        let inner = self.inner.lock();
        self.inner.check_m4()?;
        if self.inner.firmware != UatFirmware::Handoff || inner.map_kernel_to_user {
            return Err(EINVAL);
        }
        let ttbs = inner.ttbs();
        if ttbs[0].ttb0.load(Ordering::Acquire) != lower
            || ttbs[0].ttb1.load(Ordering::Acquire) != inner.kernel_ttb1 | TTBR_VALID
        {
            return Err(EIO);
        }
        for (index, table) in ttbs.iter().enumerate().skip(UAT_USER_CTX_START) {
            let lower = inner.owned_user_roots[index];
            let upper = if lower == 0 {
                0
            } else {
                application_ttb1(inner.application_upper(), index)
            };
            if table.ttb0.load(Ordering::Acquire) != lower
                || table.ttb1.load(Ordering::Acquire) != upper
            {
                return Err(EIO);
            }
        }
        Ok(())
    }

    /// Allocates a stable application context without changing the VM bind slot.
    /// Both roots and the generation remain unchanged for the lease's lifetime.
    ///
    /// The firmware keys work by context, and installed records may still name a returned
    /// context: a context is handed out again only once no [`ContextHold`] remains and the
    /// firmware showed progress `witnessed` past its fence, and among those the one returned
    /// longest ago is taken. Only when every free context still waits is the one with the
    /// oldest fence taken (counted as an overrun) rather than failing a live client.
    pub(crate) fn new_execution_context(
        &self,
        vm: &Vm,
        witnessed: u64,
    ) -> Result<Arc<ExecutionContext>> {
        // NoPeerRoots: T8152 publishes `t8152::G18ExecutionContext` leases (private empty upper
        // root) instead of kernel-root upper halves.
        if self.inner.firmware == UatFirmware::Handoff || self.inner.firmware.is_no_peer() {
            return Err(EINVAL);
        }
        {
            let owner = vm.gpuvm.lock_inner();
            if owner.is_kernel
                || !core::ptr::eq(Arc::as_ptr(&owner.uat_inner), Arc::as_ptr(&self.inner))
            {
                return Err(EINVAL);
            }
        }
        let (id, generation) = {
            let mut inner = self.inner.lock();
            let free = !inner.execution_contexts & EXECUTION_CONTEXT_MASK;
            if free == 0 {
                return Err(ENOSPC);
            }
            let fences = inner.effective_fences();
            let candidates = (0..UAT_NUM_CTX).filter(|&id| free & (1u64 << id) != 0);
            let id = match pick_returned(candidates, &inner.context_returns, &fences, witnessed) {
                Some((id, true)) => id,
                Some((id, false)) => {
                    inner.context_fence_overruns += 1;
                    id
                }
                None => return Err(ENOSPC),
            };
            inner.execution_contexts |= 1u64 << id;
            // On M5 a slot's reuse generation is never zero, which M5's context token reserves
            // for none: it wraps from 255 to 1. Slots reused past 255 times (reclaimed M5 queues)
            // would otherwise hand out zero.
            let generation = &mut inner.context_generations[id];
            *generation = if self.m5 {
                generation.checked_add(1).unwrap_or(1)
            } else {
                generation.wrapping_add(1)
            };
            (id, *generation)
        };
        let low = tagged_root(vm.ttb(), id);
        let high = tagged_root(self.kernel_vm.ttb(), id);
        // Allocate the complete host owner before either TTBAT half is published.
        // ExecutionRoot releases an empty claimed slot if allocation fails.
        let context = Arc::new(
            ExecutionContext {
                root: ExecutionRoot {
                    released: AtomicBool::new(false),
                    inner: self.inner.clone(),
                    id: id as u8,
                    generation,
                    epoch: self.inner.firmware_epoch.load(Ordering::Acquire),
                    low,
                    high,
                },
                vm: vm.clone(),
            },
            GFP_KERNEL,
        )?;
        {
            let inner = self.inner.lock();
            let roots = &inner.ttbs()[id];
            if roots.ttb0.load(Ordering::Acquire) != 0 || roots.ttb1.load(Ordering::Acquire) != 0 {
                return Err(EBUSY);
            }
            roots.ttb0.store(low, Ordering::Release);
            roots.ttb1.store(high, Ordering::Release);
            inner.publish_slot(id);
        }
        mem::sync();
        mem::tlbi_asid(id as u8);
        mem::sync();
        Ok(context)
    }

    /// Creates a new `Vm` linked to this UAT.
    pub(crate) fn new_vm(&self, id: u64, kernel_range: Range<u64>) -> Result<Vm> {
        self.inner.check_m4()?;
        let mut vm = Vm::new(
            self.dev.clone(),
            self.inner.clone(),
            kernel_range,
            self.geometry,
            None,
            id,
        )?;
        vm.m5 = self.m5;
        self.inner.check_m4()?;
        Ok(vm)
    }

    /// The GPU behind this UAT runs the M5 firmware's protocol.
    pub(crate) fn is_m5(&self) -> bool {
        self.m5
    }

    /// Marks a published-roots UAT as an M5 GPU's ([`Uat::is_m5`]).
    pub(crate) fn with_m5(mut self) -> Self {
        self.m5 = true;
        self
    }

    /// Keep dynamic objects outside the M5 boot graph, its unmapped sentinel,
    /// and the firmware register aperture. Client mappings have their own VA.
    pub(crate) fn kernel_dynamic_range(&self) -> Range<u64> {
        let mut range = self.geometry.kernel_range();
        if self.is_m5() {
            range.start += 0x2_0000_0000;
            range
        } else {
            crate::hw::t8140::dynamic::upper(range)
        }
    }

    /// After a cold-boot restore: zero kernel-dynamic leaves that drm_mm does not
    /// own. Freeze keeps those PTEs so the image is consistent; thaw never writes
    /// the reserved copy back, but `restore_reserved` / `merge_reserved` can leave
    /// a live leaf on a VA the allocator will later hand out, which `prepare_map`
    /// then refuses with a silent EBUSY. There is no separate boolean unseal on
    /// this path (`sleep_gate` / `preparations` already reopen in `hib_restore`).
    /// Walks kernel-dynamic holes. When `clear`, unmaps untracked leaves and
    /// issues a TLBI. After a reserved-table cold boot the firmware may rewrite
    /// those leaves from its pre-image view; dropping a `KernelMapping` before
    /// the boot is not enough. Never frees a drm_mm node here (holes only).
    pub(crate) fn kernel_dynamic_holes(&self, clear: bool) -> Result<(u32, Option<(u64, u64)>)> {
        let range = self.kernel_dynamic_range();
        let mut inner = lock_vm(&self.kernel_vm.gpuvm, None, false)?;
        let mut covered = KVec::new();
        let mut cursor = range.start;
        while cursor < range.end {
            match inner.mm.first_overlap(cursor..range.end) {
                Ok(Some(owned)) => {
                    let next = owned.end.max(cursor.saturating_add(1));
                    covered.push(owned, GFP_KERNEL)?;
                    cursor = next;
                }
                Ok(None) => break,
                Err(error) if error == EINVAL => break,
                Err(error) => return Err(error),
            }
        }
        let result = inner
            .page_table
            .clear_untracked_leaves(range, &covered, clear);
        drop(inner);
        let (cleared, first) = result?;
        if clear && cleared != 0 {
            mem::sync();
            mem::tlbi_all();
            mem::sync();
        }
        Ok((cleared, first))
    }


    /// Canonical lower objects are aliased into every owning client VM.
    /// Sparse VA reservation has no physical-memory cost.
    pub(crate) fn kernel_lower_dynamic_range(&self) -> Range<u64> {
        pool_window(self.is_m5(), self.inner.quirks.narrow_pool_window)
    }

    /// Where client VMs of this UAT place their private aliases ([`Vm::client_private_range`]).
    pub(crate) fn client_private_range(&self) -> Range<u64> {
        client_private_range(self.is_m5(), self.inner.quirks.narrow_pool_window)
    }

    /// The MMU's arenas an M5 client VM keeps from userspace binds, even while they
    /// hold nothing: the canonical arena its queues alias and the client-private one.
    /// The client VM also reserves the compact window (`BlockGeometry::M5_COMPACT`).
    pub(crate) fn m5_client_reserved_ranges(&self) -> [Range<u64>; 2] {
        [layout::CANONICAL_RANGE, layout::CLIENT_PRIVATE_RANGE]
    }

    /// Returns the address space geometry of this UAT.
    pub(crate) fn geometry(&self) -> UatGeometry {
        self.geometry
    }

    /// Adopts the top-level entries that the primary firmware instance published in the kernel
    /// root while booting ([`UatFirmware::PublishedRoots`]).
    ///
    /// The entries below the kernel window belong to the firmware, and the kernel window entry
    /// points at a table that the bootloader reserved, so the driver maps kernel objects beneath
    /// it and never frees it. Entries above the kernel window do not belong to anyone and are
    /// cleared. Must run after the primary instance booted and before anything is mapped into the
    /// kernel `Vm`.
    pub(crate) fn adopt_firmware_root_entries(&self) -> Result<[u64; 3]> {
        let owned = IOVA_KERN_TOP_LEVEL_INDEX as usize + 1;
        let mut snapshot = [0; 3];
        // SAFETY: The kernel root is the bootloader-reserved `pagetables` region, which outlives
        // this `Uat`.
        unsafe {
            pgtable::with_root_entries(
                self.inner.reserved.as_deref(),
                self.kernel_vm.ttb(),
                UAT_PGSZ / size_of::<u64>(),
                |ptes| {
                    for (value, pte) in snapshot.iter_mut().zip(ptes) {
                        *value = pte.load(Ordering::Relaxed);
                    }
                    for pte in &ptes[owned..] {
                        pte.store(0, Ordering::Relaxed);
                    }
                },
            )
        }?;

        mem::sync();
        mem::tlbi_all();
        mem::sync();
        Ok(snapshot)
    }

    /// Checks that allocation under the shared subtree did not replace a firmware-owned entry.
    pub(crate) fn confirm_firmware_root_entries(&self, snapshot: [u64; 3]) -> Result {
        // SAFETY: The root is a bootloader-reserved page retained for this UAT's lifetime.
        let matches = unsafe {
            pgtable::with_root_entries(
                self.inner.reserved.as_deref(),
                self.kernel_vm.ttb(),
                snapshot.len(),
                |ptes| {
                    ptes.iter()
                        .zip(snapshot)
                        .all(|(pte, expected)| pte.load(Ordering::Relaxed) == expected)
                },
            )
        }?;
        if !matches {
            return Err(EIO);
        }
        Ok(())
    }

    /// Copies the kernel root's top-level entries from the kernel window up into the root of the
    /// secondary firmware instance ([`UatFirmware::PublishedRoots`]), whose lower entries are
    /// private to that instance.
    pub(crate) fn mirror_secondary_root(&self) -> Result {
        let Some(secondary) = self.inner.lock().secondary_ttb1 else {
            // A single-instance firmware has no secondary root to mirror.
            return Ok(());
        };
        let count = UAT_PGSZ / size_of::<u64>();
        let first = IOVA_KERN_TOP_LEVEL_INDEX as usize;

        let reserved = self.inner.reserved.as_deref();
        // SAFETY: Both roots are in the bootloader-reserved `pagetables` region, which outlives
        // this `Uat`.
        unsafe {
            pgtable::with_root_entries(reserved, self.kernel_vm.ttb(), count, |primary| {
                pgtable::with_root_entries(reserved, secondary, count, |secondary| {
                    for (src, dst) in primary.iter().zip(secondary).skip(first) {
                        let pte = src.load(Ordering::Relaxed);
                        if pte != 0 && dst.load(Ordering::Relaxed) != pte {
                            dst.store(pte, Ordering::Relaxed);
                        }
                    }
                })
            })
        }??;

        mem::sync();
        mem::tlbi_all();
        mem::sync();
        Ok(())
    }

    /// Allocates the copy of the translation memory a hibernation image does not hold.
    pub(crate) fn reserved_copy(&self) -> Result<ReservedCopy> {
        let mut tables = KVec::new();
        if let Some(reserved) = self.inner.reserved.as_deref() {
            for map in reserved.regions() {
                tables.push(KVVec::from_elem(0u8, map.size(), GFP_KERNEL)?, GFP_KERNEL)?;
            }
        }
        let kernel_root = if self.inner.reserved.is_none() {
            Some(KVVec::from_elem(0u8, UAT_PGSZ, GFP_KERNEL)?)
        } else {
            None
        };
        Ok(ReservedCopy {
            ttbs: KVVec::from_elem(0u8, SLOTS_SIZE, GFP_KERNEL)?,
            tables,
            kernel_root,
        })
    }

    /// Copies the context table and the reserved tables, with the firmware stopped and nothing
    /// mapped or bound any more.
    pub(crate) fn save_reserved(&self, copy: &mut ReservedCopy) {
        let inner = self.inner.lock();
        let ttbs = inner.ttbs().as_ptr().cast::<u8>();
        pgtable::clean_invalidate_poc(ttbs, SLOTS_SIZE);
        pgtable::poc_barrier();
        // SAFETY: Both are `SLOTS_SIZE` bytes and don't overlap.
        unsafe { core::ptr::copy_nonoverlapping(ttbs, copy.ttbs.as_mut_ptr(), SLOTS_SIZE) };
        if let Some(reserved) = self.inner.reserved.as_deref() {
            for (map, buf) in reserved.regions().zip(copy.tables.iter_mut()) {
                let size = map.size().min(buf.len());
                pgtable::clean_invalidate_poc(map.ptr(), size);
                pgtable::poc_barrier();
                // SAFETY: Both are at least `size` bytes and don't overlap.
                unsafe { core::ptr::copy_nonoverlapping(map.ptr(), buf.as_mut_ptr(), size) };
            }
        }
        if let Some(buf) = copy.kernel_root.as_mut() {
            let count = UAT_PGSZ / size_of::<u64>();
            // SAFETY: `self.kernel_vm.ttb()` is the bootloader-reserved `pagetables` root
            // page in linear-mapped RAM when `self.inner.reserved` is `None`.
            let res = unsafe {
                pgtable::with_root_entries(None, self.kernel_vm.ttb(), count, |entries| {
                    pgtable::clean_invalidate_poc(entries.as_ptr().cast::<u8>(), UAT_PGSZ);
                    pgtable::poc_barrier();
                    for (index, entry) in entries.iter().enumerate() {
                        let val = entry.load(Ordering::Relaxed);
                        // SAFETY: `buf` is `UAT_PGSZ` bytes (`count` u64 entries).
                        buf.as_mut_ptr()
                            .cast::<u64>()
                            .add(index)
                            .write_unaligned(val);
                    }
                })
            };
            if res.is_err() {
                copy.kernel_root = None;
            }
        }
    }

    /// The firmware boots afresh and keeps none of the clients' address spaces: every VM
    /// created until now is lost to its client ([`Vm::outlived_firmware`]).
    pub(crate) fn outlive_client_vms(&self) {
        self.inner.client_epoch.fetch_add(1, Ordering::AcqRel);
        self.inner.firmware_epoch.fetch_add(1, Ordering::AcqRel);
    }

    /// Current firmware boot epoch for client contexts.
    pub(crate) fn firmware_epoch(&self) -> u32 {
        self.inner.firmware_epoch.load(Ordering::Acquire)
    }

    /// The firmware boots afresh and keeps the clients' address spaces: their VMs stay, but
    /// every context published until now names a slot the new boot does not know, and is
    /// published again through a new queue ([`ExecutionContext::outlived_firmware`]).
    pub(crate) fn outlive_client_contexts(&self) {
        self.inner.firmware_epoch.fetch_add(1, Ordering::AcqRel);
    }

    /// Before a cold boot on a restored image: the handoff starts afresh, the context table and
    /// the kernel window's table go back as the image left them, and contexts 0 and 1 name the
    /// kernel roots again, as [`Uat::new`] leaves them for a boot. On `UatFirmware::Handoff`
    /// backends without `reserved` regions, kernel-VA top-level entries
    /// (`IOVA_KERN_TOP_LEVEL_INDEX..`) are restored into the kernel root before unlocking the
    /// handoff, while firmware-owned lower entries stay as this boot handed them over.
    pub(crate) fn restore_reserved(&self, copy: &ReservedCopy) -> Result {
        if self.inner.reserved.is_none() && copy.kernel_root.is_none() {
            return Err(EINVAL);
        }
        let ttb0 = self.kernel_lower_vm.ttb();
        let ttb1 = self.kernel_vm.ttb();
        let inner = self.inner.lock();
        inner
            .handoff()
            .init(
                self.inner.firmware,
                self.inner.quirks.handoff_slot,
                self.inner.quirks.handoff_unk2,
            )?;
        let clean = self.inner.quirks.clean_tables;
        if clean {
            pgtable::clean_poc(core::ptr::from_ref(inner.handoff()).cast::<u8>(), HANDOFF_SIZE);
            pgtable::poc_barrier();
        }
        inner.handoff_lock();
        let ttbs = inner.ttbs();
        let saved = copy.ttbs.as_ptr().cast::<u64>();
        for (index, ctx) in ttbs.iter().enumerate() {
            // SAFETY: The copy holds `UAT_NUM_CTX` pairs of words.
            let (low, high) = unsafe {
                (saved.add(2 * index).read_unaligned(), saved.add(2 * index + 1).read_unaligned())
            };
            ctx.ttb0.store(low, Ordering::Relaxed);
            ctx.ttb1.store(high, Ordering::Relaxed);
        }
        ttbs[0].ttb0.store(ttb0 | TTBR_VALID, Ordering::SeqCst);
        ttbs[0].ttb1.store(ttb1 | TTBR_VALID, Ordering::SeqCst);
        if matches!(self.inner.firmware, UatFirmware::PublishedRoots { .. }) {
            let alias = &ttbs[KERNEL_ALIAS_CTX];
            alias.ttb0.store(tagged_root(ttb0, KERNEL_ALIAS_CTX), Ordering::SeqCst);
            alias.ttb1.store(tagged_root(ttb1, KERNEL_ALIAS_CTX), Ordering::SeqCst);
        }
        if clean {
            pgtable::clean_poc(ttbs.as_ptr().cast::<u8>(), SLOTS_SIZE);
            pgtable::poc_barrier();
        }
        let root_res = if let Some(buf) = copy.kernel_root.as_ref() {
            let count = UAT_PGSZ / size_of::<u64>();
            let first = IOVA_KERN_TOP_LEVEL_INDEX as usize;
            // SAFETY: `self.kernel_vm.ttb()` is the bootloader-reserved `pagetables` root
            // page in linear-mapped RAM (`self.inner.reserved` is `None`). Restored under
            // `handoff_lock()` before unlocking so firmware sees the kernel-VA L1 entries
            // `[first..]` already in place alongside its own lower entries `[..first]`.
            unsafe {
                pgtable::with_root_entries(None, self.kernel_vm.ttb(), count, |entries| {
                    for (offset, entry) in entries.iter().enumerate().skip(first) {
                        // SAFETY: `buf` is `UAT_PGSZ` bytes (`count` u64 entries).
                        let val = buf.as_ptr().cast::<u64>().add(offset).read_unaligned();
                        entry.store(val, Ordering::Relaxed);
                    }
                    pgtable::clean_poc(
                        entries[first..].as_ptr().cast::<u8>(),
                        (count - first) * size_of::<u64>(),
                    );
                    pgtable::poc_barrier();
                })
            }
        } else {
            Ok(())
        };
        inner.handoff_unlock();
        core::mem::drop(inner);
        root_res?;
        if let Some(reserved) = self.inner.reserved.as_deref() {
            if let (Some(map), Some(buf)) =
                (reserved.regions().nth(KERNEL_WINDOW_TABLE), copy.tables.get(KERNEL_WINDOW_TABLE))
            {
                let size = map.size().min(buf.len());
                // SAFETY: The firmware is stopped; both are at least `size` bytes and do not
                // overlap.
                unsafe { pgtable::copy_and_clean_poc(map.ptr(), buf.as_ptr(), size) };
                pgtable::poc_barrier();
                pr_info!("asahi: restored kernel-window tables ({} bytes)\n", size);
            }
        }
        mem::sync();
        mem::tlbi_all();
        mem::sync();
        Ok(())
    }

    /// After the cold boot built the firmware's tables: compares each reserved table with the
    /// copy, and writes back the kernel window's entries the boot did not keep. An entry the
    /// boot set to another value there is a conflict and fails the restore.
    pub(crate) fn merge_reserved(&self, copy: &ReservedCopy) -> Result<[ReservedMerge; 2]> {
        let mut result = [ReservedMerge::default(); 2];
        let Some(reserved) = self.inner.reserved.as_deref() else {
            return Ok(result);
        };
        for (index, (map, buf)) in reserved.regions().zip(copy.tables.iter()).enumerate() {
            let count = map.size().min(buf.len()) / size_of::<u64>();
            let window = index == KERNEL_WINDOW_TABLE;
            let merge = &mut result[index.min(1)];
            for entry in 0..count {
                // SAFETY: In bounds of both; table entries are only accessed as atomics.
                let (live, saved) = unsafe {
                    (
                        &*map.ptr().cast::<AtomicU64>().add(entry),
                        buf.as_ptr().cast::<u64>().add(entry).read_unaligned(),
                    )
                };
                let now = live.load(Ordering::Relaxed);
                if now == saved {
                    continue;
                }
                if saved == 0 {
                    merge.added += 1;
                } else if now == 0 {
                    merge.restored += 1;
                    if window {
                        live.store(saved, Ordering::Relaxed);
                    }
                } else {
                    merge.conflicts += 1;
                }
            }
            if window {
                pgtable::clean_poc(map.ptr(), count * size_of::<u64>());
                pgtable::poc_barrier();
            }
        }
        mem::sync();
        mem::tlbi_all();
        mem::sync();
        if result[KERNEL_WINDOW_TABLE].conflicts != 0 {
            return Err(EIO);
        }
        Ok(result)
    }


    /// After the clients' address spaces were declared lost: drop their context-table
    /// slots, write the table and the handoff back to the point of coherency, and
    /// invalidate the GPU TLB, so a new client's walk does not see a stale or uncached
    /// TTB.
    pub(crate) fn reset_outlived_contexts(&self) {
        let inner = self.inner.lock();
        inner.handoff_lock();
        let ttbs = inner.ttbs();
        for index in 0..UAT_NUM_CTX {
            if EXECUTION_CONTEXT_MASK & (1u64 << index) == 0 {
                continue;
            }
            ttbs[index].ttb0.store(0, Ordering::Release);
            ttbs[index].ttb1.store(0, Ordering::Release);
        }
        if inner.quirks.clean_tables || inner.clean_poc {
            pgtable::clean_poc(ttbs.as_ptr().cast::<u8>(), SLOTS_SIZE);
            pgtable::clean_poc(core::ptr::from_ref(inner.handoff()).cast::<u8>(), HANDOFF_SIZE);
            pgtable::poc_barrier();
        }
        inner.handoff_unlock();
        core::mem::drop(inner);
        let mut inner = self.inner.lock();
        inner.execution_contexts &= !EXECUTION_CONTEXT_MASK;
        core::mem::drop(inner);
        mem::sync();
        mem::tlbi_all();
        mem::sync();
    }


    /// Discards the CPU's cached lines of the no-map table regions after the firmware built its
    /// root there during boot (`UatQuirks::reserved_tables`; see `ReservedTables::invalidate`).
    pub(crate) fn invalidate_reserved_tables(&self) {
        if let Some(reserved) = self.inner.reserved.as_ref() {
            reserved.invalidate();
        }
    }

    /// Activates the device-global render root in context 1 after the boot records retire.
    /// Both contexts must still contain their original kernel roots.
    pub(crate) fn activate_render_context(&self, vm: &Vm) -> Result {
        let inner = self.inner.lock();
        inner.handoff_lock();
        let ttbs = inner.ttbs();
        let ready = [0, KERNEL_ALIAS_CTX].into_iter().all(|ctx| {
            ttbs[ctx].ttb0.load(Ordering::Acquire) == tagged_root(self.kernel_lower_vm.ttb(), ctx)
                && ttbs[ctx].ttb1.load(Ordering::Acquire) == tagged_root(self.kernel_vm.ttb(), ctx)
        });
        if !ready {
            inner.handoff_unlock();
            return Err(EIO);
        }
        ttbs[KERNEL_ALIAS_CTX]
            .ttb0
            .store(tagged_root(vm.ttb(), KERNEL_ALIAS_CTX), Ordering::Release);
        inner.publish_slot(KERNEL_ALIAS_CTX);
        inner.handoff_unlock();
        core::mem::drop(inner);
        mem::sync();
        mem::tlbi_asid(KERNEL_ALIAS_CTX as u8);
        mem::sync();
        Ok(())
    }

    /// Creates the reference-counted inner data for a new `Uat` instance.
    #[inline(never)]
    fn make_inner(
        dev: driver::AsahiDevice,
        firmware: UatFirmware,
        quirks: UatQuirks,
        reserved: Option<Arc<pgtable::ReservedTables>>,
    ) -> Result<Arc<UatInner>> {
        let handoff_rgn = Self::map_region(dev.as_ref().as_ref(), c"handoff", HANDOFF_SIZE, true)?;
        let ttbs_rgn = Self::map_region(dev.as_ref().as_ref(), c"ttbs", SLOTS_SIZE, true)?;

        // SAFETY: The Handoff struct layout matches the firmware's view of memory at this address,
        // and the region is at least large enough per the size specified above.
        let handoff = unsafe { &handoff_rgn.map.ptr().cast::<Handoff>().as_ref().unwrap() };

        dev_dbg!(dev.as_ref(), "MMU: Initializing kernel page table\n");
        let shared_quirks = quirks;

        Arc::pin_init(
            try_pin_init!(UatInner {
                firmware,
                m4_adopted: false,
                failed: AtomicBool::new(false),
                firmware_epoch: AtomicU32::new(0),
                client_epoch: AtomicU32::new(0),
                clean_poc: quirks.clean_tables,
                quirks,
                reserved,
                handoff_flush <- pin_init::pin_init_array_from_fn(|i| {
                    new_mutex!(HandoffFlush(&handoff.flush[i]), "handoff_flush")
                }),
                shared <- new_mutex!(
                    UatShared {
                        kernel_ttb1: 0,
                        // NoPeerRoots: contexts 3..63 are the M5 execution-context leases of
                        // `mmu::t8152`; 0..2 belong to the driver and the firmware.
                        execution_contexts: if firmware.is_no_peer() {
                            0b111
                        } else {
                            !EXECUTION_CONTEXT_MASK
                        },
                        context_generations: [0; UAT_NUM_CTX],
                        context_returns: [0; UAT_NUM_CTX],
                        context_fences: [0; UAT_NUM_CTX],
                        context_holds: [0; UAT_NUM_CTX],
                        context_clock: 0,
                        context_fence_overruns: 0,
                        binding_generations: [0; UAT_NUM_CTX],
                        binding_published: [false; UAT_NUM_CTX],
                        owned_user_roots: [0; UAT_NUM_CTX],
                        secondary_ttb1: None,
                        map_kernel_to_user: false,
                        user_upper: None,
                        handoff_rgn,
                        ttbs_rgn,
                        clean_poc: shared_quirks.clean_tables,
                        quirks: shared_quirks,
                    },
                    "uat_shared"
                ),
            }),
            GFP_KERNEL,
        )
    }

    /// Creates a new `Uat` instance for the given address space geometry and firmware.
    #[inline(never)]
    pub(crate) fn new(
        dev: driver::AsahiDevice,
        geometry: UatGeometry,
        map_kernel_to_user: bool,
        firmware: UatFirmware,
        quirks: UatQuirks,
    ) -> Result<Self> {
        dev_dbg!(dev.as_ref(), "MMU: Initializing...\n");

        mem::set_page_tlbi(quirks.page_tlbi);
        let of_node = dev.as_ref().as_ref().of_node().ok_or(EINVAL)?;
        let reserved = if quirks.reserved_tables {
            let mut tables = pgtable::ReservedTables::new();
            for name in RESERVED_TABLES {
                let res = of_node.reserved_mem_region_to_resource_byname(name)?;
                // SAFETY: The boot loader reserved these regions (no-map) for the firmware's
                // page tables; they stay reserved until reboot.
                unsafe { tables.add(res)? };
            }
            Some(Arc::new(tables, GFP_KERNEL)?)
        } else {
            None
        };

        let inner = Self::make_inner(dev.clone(), firmware, quirks, reserved)?;

        let res = of_node.reserved_mem_region_to_resource_byname(c_str!("pagetables"))?;
        let ttb1 = res.start();
        let ttb1size: usize = res.size().try_into()?;

        let (pagetables_size, secondary_ttb1) = match firmware {
            UatFirmware::Handoff => (PAGETABLES_SIZE, None),
            UatFirmware::PublishedRoots {
                secondary_root_offset: Some(offset),
            } => (offset as usize + UAT_PGSZ, Some(ttb1 + offset)),
            UatFirmware::PublishedRoots {
                secondary_root_offset: None,
            } => (UAT_PGSZ, None),
            #[cfg(CONFIG_DRM_ASAHI_G18)]
            UatFirmware::NoPeerRoots {
                secondary_root_offset,
            } => (
                secondary_root_offset as usize + UAT_PGSZ,
                Some(ttb1 + secondary_root_offset),
            ),
        };
        if ttb1size < pagetables_size {
            dev_err!(dev.as_ref(), "MMU: Pagetables region is too small\n");
            return Err(ENOMEM);
        }

        dev_dbg!(dev.as_ref(), "MMU: Creating kernel page tables\n");
        let kernel_lower_vm = Vm::new(
            dev.clone(),
            inner.clone(),
            geometry.user_range(),
            geometry,
            None,
            1,
        )?;
        let kernel_vm = Vm::new(
            dev.clone(),
            inner.clone(),
            geometry.kernel_range(),
            geometry,
            Some(ttb1),
            0,
        )?;

        dev_dbg!(dev.as_ref(), "MMU: Kernel page tables created\n");

        let ttb0 = kernel_lower_vm.ttb();

        let uat = Self {
            dev: dev.clone(),
            geometry,
            kernel_vm,
            kernel_lower_vm,
            m5: false,
            inner,
            slots: slotalloc::SlotAllocator::new(
                UAT_USER_CTX as u32,
                (),
                |_inner, _slot| Some(SlotInner()),
                c_str!("Uat::SlotAllocator"),
                static_lock_class!(),
                static_lock_class!(),
            )?,
        };

        let mut inner = uat.inner.lock();

        inner.map_kernel_to_user = map_kernel_to_user;
        inner.kernel_ttb1 = ttb1;
        inner.secondary_ttb1 = secondary_ttb1;

        inner.handoff().init(firmware, quirks.handoff_slot, quirks.handoff_unk2)?;
        if quirks.clean_tables {
            pgtable::clean_poc(
                core::ptr::from_ref(inner.handoff()).cast::<u8>(),
                HANDOFF_SIZE,
            );
            pgtable::poc_barrier();
        }

        dev_dbg!(dev.as_ref(), "MMU: Initializing TTBs\n");

        inner.handoff_lock();

        let ttbs = inner.ttbs();

        ttbs[0].ttb0.store(ttb0 | TTBR_VALID, Ordering::SeqCst);
        ttbs[0].ttb1.store(ttb1 | TTBR_VALID, Ordering::SeqCst);

        for ctx in &ttbs[1..] {
            ctx.ttb0.store(0, Ordering::Relaxed);
            ctx.ttb1.store(0, Ordering::Relaxed);
        }

        if matches!(firmware, UatFirmware::PublishedRoots { .. }) {
            let alias = &ttbs[KERNEL_ALIAS_CTX];
            alias
                .ttb0
                .store(tagged_root(ttb0, KERNEL_ALIAS_CTX), Ordering::SeqCst);
            alias
                .ttb1
                .store(tagged_root(ttb1, KERNEL_ALIAS_CTX), Ordering::SeqCst);
        }
        if quirks.clean_tables {
            pgtable::clean_poc(ttbs.as_ptr().cast::<u8>(), SLOTS_SIZE);
            pgtable::poc_barrier();
        }

        inner.handoff_unlock();

        core::mem::drop(inner);

        dev_dbg!(dev.as_ref(), "MMU: initialized\n");

        Ok(uat)
    }
}

impl Drop for Uat {
    fn drop(&mut self) {
        // Make sure we flush the TLBs
        mem::sync();
        mem::tlbi_all();
        mem::sync();
    }
}

impl Vm {
    /// The firmware this VM was created for is gone: firmware booted afresh knows none of the
    /// address spaces from before it, so nothing of this VM runs any more.
    pub(crate) fn outlived_firmware(&self) -> bool {
        self.uat_inner.client_epoch.load(Ordering::Acquire) != self.firmware_epoch
    }

    /// Current firmware boot epoch on the owning UAT for client contexts.
    pub(crate) fn current_firmware_epoch(&self) -> u32 {
        self.uat_inner.firmware_epoch.load(Ordering::Acquire)
    }

    /// Diagnostic reservation occupancy (including guards), not a placement promise.
    /// Removal can progress between queries; allocations are excluded by the VM lock.
    pub(crate) fn capacity(&self, range: Range<u64>) -> Result<(u64, u64)> {
        let inner = self.gpuvm.lock_inner();
        let mut next = range.start;
        let mut used = 0;
        let mut largest = 0;
        while next < range.end {
            let Some(node) = inner.mm.first_overlap(next..range.end)? else {
                largest = largest.max(range.end - next);
                break;
            };
            largest = largest.max(node.start.saturating_sub(next));
            let end = node.end.min(range.end);
            used += end - node.start.max(next);
            next = end;
        }
        Ok((used, largest))
    }
}
impl Uat {
    pub(crate) fn execution_contexts_used(&self) -> u32 {
        (self.inner.lock().execution_contexts & EXECUTION_CONTEXT_MASK).count_ones()
    }

    /// Free application contexts still held or waiting for firmware progress `witnessed`,
    /// and the allocations that had to take such a context.
    pub(crate) fn execution_contexts_fenced(&self, witnessed: u64) -> (u32, u64) {
        let inner = self.inner.lock();
        let free = !inner.execution_contexts & EXECUTION_CONTEXT_MASK;
        let fences = inner.effective_fences();
        let waiting = (0..UAT_NUM_CTX)
            .filter(|&id| free & (1u64 << id) != 0 && fences[id] > witnessed)
            .count() as u32;
        (waiting, inner.context_fence_overruns)
    }
}

/// Picks a returned identity for a new owner, shared by the finite firmware identity
/// spaces (application contexts here, the G17 QoS IDs): among `free`, the one returned
/// longest ago whose fence `witnessed` meets; if none does, the one with the oldest fence.
/// The flag says whether the fence was met. The slot allocator orders VM slots the same way.
pub(crate) fn pick_returned(
    free: impl Iterator<Item = usize>,
    returns: &[u64],
    fences: &[u64],
    witnessed: u64,
) -> Option<(usize, bool)> {
    let mut best: Option<usize> = None;
    let mut waiting: Option<usize> = None;
    for id in free {
        if fences[id] <= witnessed {
            if best.is_none_or(|best| returns[id] < returns[best]) {
                best = Some(id);
            }
        } else if waiting.is_none_or(|waiting| {
            (fences[id], returns[id]) < (fences[waiting], returns[waiting])
        }) {
            waiting = Some(id);
        }
    }
    best.map(|id| (id, true)).or(waiting.map(|id| (id, false)))
}

#[kernel::macros::kunit_tests(asahi_mmu_execution_context)]
mod execution_context_tests {
    use super::*;

    const FREE: u64 = EXECUTION_CONTEXT_MASK;

    fn pick(free: u64, returns: &[u64], fences: &[u64], witnessed: u64) -> (usize, bool) {
        let candidates = (0..UAT_NUM_CTX).filter(|&id| free & (1u64 << id) != 0);
        pick_returned(candidates, returns, fences, witnessed).unwrap()
    }

    #[test]
    fn a_returned_context_goes_to_the_back_of_the_line() {
        let mut returns = [0; UAT_NUM_CTX];
        let fences = [0; UAT_NUM_CTX];
        // Never-used contexts (return time 0) go first, lowest id among equals.
        assert_eq!(pick(FREE, &returns, &fences, 0), (5, true));
        // Context 5 was just returned: the next never-used one is taken instead.
        returns[5] = 1;
        assert_eq!(pick(FREE, &returns, &fences, 0), (6, true));
        // Every context returned once: the one returned longest ago wins.
        for (id, time) in returns.iter_mut().enumerate() {
            *time = 100 - id as u64;
        }
        assert_eq!(pick(FREE, &returns, &fences, 0), (62, true));
        assert_eq!(pick(FREE & !(1 << 62), &returns, &fences, 0), (61, true));
    }

    #[test]
    fn a_fenced_context_waits_for_firmware_progress() {
        let returns = [0; UAT_NUM_CTX];
        let mut fences = [0; UAT_NUM_CTX];
        let only = (1u64 << 7) | (1u64 << 9);
        fences[7] = 10;
        assert_eq!(pick(only, &returns, &fences, 9), (9, true));
        assert_eq!(pick(1 << 7, &returns, &fences, 10), (7, true));
        // Every free context waits: the oldest fence is taken and reported.
        fences[9] = 12;
        assert_eq!(pick(only, &returns, &fences, 9), (7, false));
        assert_eq!(pick(only, &returns, &fences, 11), (7, true));
        // A held context (fence u64::MAX) goes last.
        fences[7] = u64::MAX;
        assert_eq!(pick(only, &returns, &fences, 11), (9, false));
        assert!(pick_returned(core::iter::empty(), &returns, &fences, 0).is_none());
    }
}

/// Address bits covered by one second-level (L2) UAT table entry (2048 * 16 KiB = 32 MiB).
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const UAT_L2_SHIFT: usize = UAT_PGBIT + (UAT_PGBIT - 3);
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const _: () =
    assert!(UAT_L2_SHIFT == 25 && UAT_L2_SHIFT + (UAT_PGBIT - 3) == UAT_TOP_LEVEL_SHIFT);

/// The loader's UAT regions as GPU firmware 27.2 on G14 uses them. The driver mirrors its
/// kernel window into the firmware's shared second-level table and names its own trees in
/// TTBAT context 0 before the ASC starts.
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
pub(crate) struct FirmwareWindow {
    handoff: UatRegion,
    ttbs: UatRegion,
    tables: UatRegion,
    shared_l2: UatRegion,
    entries: KVec<u64>,
    lower_root: u64,
    pa_mask: u64,
}

#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
impl FirmwareWindow {
    /// Maps the four regions. Fails with `EBUSY` unless the handoff is idle and the shared
    /// table and context 0 are empty.
    pub(crate) fn reserve(dev: &device::Device, geometry: UatGeometry) -> Result<Self> {
        let handoff = Uat::map_region(dev, c"handoff", HANDOFF_SIZE, true)?;
        let ttbs = Uat::map_region(dev, c"ttbs", UAT_PGSZ, true)?;
        let tables = Uat::map_region(dev, c"pagetables", UAT_PGSZ, true)?;
        let shared_l2 = Uat::map_region(dev, c"shared-l2", UAT_PGSZ, true)?;
        let this = Self {
            handoff, ttbs, tables, shared_l2,
            entries: KVec::from_elem(0u64, UAT_PGSZ / 8, GFP_KERNEL)?,
            lower_root: 0,
            pa_mask: ((1u64 << geometry.oas) - 1) & !(UAT_PGMSK as u64),
        };
        let h = this.handoff();
        if h.magic_ap.load(Ordering::Acquire) != 0 || h.magic_fw.load(Ordering::Acquire) != 0
            || h.lock_ap.load(Ordering::Acquire) != 0 || h.lock_fw.load(Ordering::Acquire) != 0
            || !this.empty() {
            return Err(EBUSY);
        }
        Ok(this)
    }

    fn handoff(&self) -> &Handoff {
        // SAFETY: map_region checked the size of the handoff reservation; only its aligned
        // atomic fields are used.
        unsafe { &*self.handoff.map.ptr().cast::<Handoff>() }
    }

    fn shared_entries(region: &UatRegion) -> &[AtomicU64; UAT_PGSZ / 8] {
        // SAFETY: the shared-l2 reservation is one mapped 16 KiB table.
        unsafe { &*region.map.ptr().cast::<[AtomicU64; UAT_PGSZ / 8]>() }
    }

    fn shared(&self) -> &[AtomicU64; UAT_PGSZ / 8] {
        Self::shared_entries(&self.shared_l2)
    }

    fn context(&self) -> &SlotTTBS {
        // SAFETY: the TTBAT reservation holds at least one aligned slot.
        unsafe { &*self.ttbs.map.ptr().cast::<SlotTTBS>() }
    }

    fn empty(&self) -> bool {
        let context = self.context();
        self.shared().iter().all(|w| w.load(Ordering::Acquire) == 0)
            && context.ttb0.load(Ordering::Acquire) == 0 && context.ttb1.load(Ordering::Acquire) == 0
    }

    /// The regions to adopt the UAT from.
    pub(crate) fn regions(&self) -> AdoptedRegions {
        AdoptedRegions {
            handoff: self.handoff.base..self.handoff.base + UAT_PGSZ as PhysicalAddr,
            ttbs: self.ttbs.base..self.ttbs.base + UAT_PGSZ as PhysicalAddr,
            kernel_root: self.tables.base,
        }
    }

    /// Copies the kernel window's second-level entries from `uat` and writes all of its tables
    /// back. Call before [`Self::install`]; once attached to the kernel UAT, later kernel-window
    /// mappings mirror new L2 tables dynamically through [`Self::sync_range`].
    pub(crate) fn mirror(&mut self, uat: &Uat) -> Result {
        let mask = self.pa_mask;
        let root = uat.kernel_window_root();
        let entries = &mut self.entries;
        // SAFETY: the adopted UAT's driver-owned window root and its second level are live
        // RAM tables.
        unsafe {
            let upper = pgtable::with_root_entries(None, root, 3, |w| w[2].load(Ordering::Acquire))?;
            if upper & 3 != 3 { return Err(EINVAL); }
            pgtable::with_root_entries(None, upper & mask, entries.len(), |w| {
                for (entry, word) in entries.iter_mut().zip(w) {
                    *entry = word.load(Ordering::Acquire);
                }
            })?;
        }
        // The window's last 4 GiB is the MMIO range: its register mappings use one table.
        let first_io = (0xf_0000_0000u64 >> 25) as usize;
        if entries[first_io..].iter().filter(|w| **w != 0).count() != 1 { return Err(EINVAL); }
        for &w in entries.iter().filter(|w| **w != 0) {
            if w & 3 != 3 { return Err(EINVAL); }
            crate::g15::uat::clean_page(w & mask)?;
        }
        crate::g15::uat::clean_lower(uat)?;
        self.lower_root = uat.kernel_lower_root();
        Ok(())
    }

    /// Installs the mirrored window and names the driver's trees in context 0.
    pub(crate) fn install(&self) -> Result {
        if !self.empty() || self.lower_root == 0 { return Err(EBUSY); }
        for (word, value) in self.shared().iter().zip(self.entries.iter()) {
            if *value != 0 { word.store(*value, Ordering::Release); }
        }
        let context = self.context();
        context.ttb0.store(self.lower_root | TTBR_VALID, Ordering::Release);
        context.ttb1.store(self.tables.base | TTBR_VALID, Ordering::Release);
        pgtable::clean_poc(self.ttbs.map.ptr(), size_of::<SlotTTBS>());
        pgtable::clean_poc(self.shared_l2.map.ptr(), UAT_PGSZ);
        pgtable::poc_barrier();
        Ok(())
    }

    /// Announces the host to the firmware; call just before starting the ASC.
    pub(crate) fn announce(&self) {
        self.handoff().magic_ap.store(FW_BOOT_MAGIC_V3, Ordering::Release);
        fence(Ordering::SeqCst);
    }

    /// Whether the firmware has answered the announcement.
    pub(crate) fn answered(&self) -> bool {
        self.handoff().magic_fw.load(Ordering::Acquire) == FW_BOOT_MAGIC_V3
    }

    /// Whether the firmware still names the shared table and context 0 as installed.
    pub(crate) fn intact(&self) -> bool {
        // SAFETY: the firmware's kernel root is one mapped 16 KiB table.
        let root = unsafe { &*self.tables.map.ptr().cast::<[AtomicU64; 4]>() };
        let context = self.context();
        root[2].load(Ordering::Acquire) & self.pa_mask == self.shared_l2.base
            && context.ttb0.load(Ordering::Acquire) == self.lower_root | TTBR_VALID
            && context.ttb1.load(Ordering::Acquire) == self.tables.base | TTBR_VALID
    }

    /// Mirrors any newly allocated L2 entries covering `range` from the shadow kernel root
    /// `shadow_root` into `shared_l2`, and verifies that previously mirrored slots still match
    /// `shared_l2` so cleared or replaced firmware descriptors fail closed.
    ///
    /// Runs under the kernel VM's exclusive GPUVM lock. Every new L3 table is cleaned to the
    /// point of coherency and ordered with a full barrier before its descriptor is stored in
    /// `shared_l2`; modified `shared_l2` descriptors are then cleaned, ordered and TLB-flushed
    /// before the new mapping is returned to callers.
    pub(crate) fn sync_range(
        &mut self,
        shadow_root: PhysicalAddr,
        kernel_range: Range<u64>,
        range: Range<u64>,
    ) -> Result<bool> {
        if range.is_empty() {
            return Ok(false);
        }
        if range.start < kernel_range.start || range.end > kernel_range.end {
            return Err(EINVAL);
        }
        let first = ((range.start - kernel_range.start) >> UAT_L2_SHIFT) as usize;
        let last = (((range.end - 1) - kernel_range.start) >> UAT_L2_SHIFT) as usize;
        if last >= self.entries.len() {
            return Err(EINVAL);
        }
        if self.lower_root == 0 || !self.intact() {
            return Err(EIO);
        }
        let mask = self.pa_mask;
        // SAFETY: `shadow_root` is the live RAM shadow root owned by `kernel_vm` for the
        // duration of this call (serialized by the kernel VM's GPUVM lock).
        let upper = unsafe {
            pgtable::with_root_entries(
                None,
                shadow_root,
                IOVA_KERN_TOP_LEVEL_INDEX as usize + 1,
                |w| w[IOVA_KERN_TOP_LEVEL_INDEX as usize].load(Ordering::Acquire),
            )
        }?;
        if upper & !mask != 3 {
            return Err(EIO);
        }
        let shadow_l2 = upper & mask;
        let shared = Self::shared_entries(&self.shared_l2);
        let entries = &mut self.entries;
        // SAFETY: `shadow_l2` is the live RAM second-level table of `kernel_vm`, which is
        // never freed while the VM is alive.
        let dirty = unsafe {
            pgtable::with_root_entries(
                None,
                shadow_l2,
                last + 1,
                |shadow| -> Result<Option<(usize, usize)>> {
                    let mut span: Option<(usize, usize)> = None;
                    // Phase 1: validate every covered L2 slot (including confirming
                    // previously mirrored slots still match `shared_l2`) and clean every
                    // new L3 page before publishing any descriptor into `shared_l2`.
                    for idx in first..=last {
                        let e = shadow[idx].load(Ordering::Acquire);
                        if e & !mask != 3 {
                            return Err(EIO);
                        }
                        let prev = entries[idx];
                        let cur_shared = shared[idx].load(Ordering::Acquire);
                        if e == prev {
                            if cur_shared != e {
                                return Err(EIO);
                            }
                            continue;
                        }
                        if prev != 0 || cur_shared != 0 {
                            return Err(EIO);
                        }
                        crate::g15::uat::clean_page(e & mask)?;
                        span = Some(match span {
                            Some((lo, _)) => (lo, idx),
                            None => (idx, idx),
                        });
                    }
                    let Some((dirty_first, dirty_last)) = span else {
                        return Ok(None);
                    };
                    // Complete PoC cleaning of every new L3 page before `shared_l2` names it.
                    pgtable::poc_barrier();
                    // Phase 2: publish the validated new L2 descriptors into `shared_l2`.
                    for idx in dirty_first..=dirty_last {
                        if entries[idx] == 0 {
                            let e = shadow[idx].load(Ordering::Acquire);
                            shared[idx].store(e, Ordering::Release);
                            entries[idx] = e;
                        }
                    }
                    Ok(Some((dirty_first, dirty_last)))
                },
            )
        }??;
        if let Some((dirty_first, dirty_last)) = dirty {
            let count = dirty_last - dirty_first + 1;
            pgtable::clean_poc(
                core::ptr::from_ref(&shared[dirty_first]).cast::<u8>(),
                count * size_of::<u64>(),
            );
            pgtable::poc_barrier();
            let span_start = kernel_range.start + ((dirty_first as u64) << UAT_L2_SHIFT);
            let span_len = count << UAT_L2_SHIFT;
            mem::sync();
            mem::tlbi_range(0, span_start as usize, span_len);
            mem::sync();
            return Ok(true);
        }
        Ok(false)
    }
}

#[kernel::macros::kunit_tests(asahi_gpuva_charge)]
mod gpuva_charge_tests {
    use super::*;
    use crate::memacct::{
        Client,
        Ledger,
        Limits, //
    };

    static GPUVA_TABLES: Ledger = Ledger::new();

    #[test]
    fn preallocated_gpuvas_are_charged_to_the_vms_client() -> Result {
        assert!(GPUVA_BYTES as usize >= size_of::<VmGpuVa>());
        GPUVA_TABLES.set_limits(Limits { device: 0, client: 0 });
        let client = Client::new()?;
        let mut resources = VmOpResources::with_gpuvas_on(&GPUVA_TABLES, Some(&client))?;
        assert_eq!(
            (client.committed(), client.resident()),
            (GPUVA_BYTES, GPUVA_BYTES)
        );
        {
            let mut ctx = StepContext::new(None, Prot::default(), &mut resources)?;
            // A recorded mapping keeps its charge with its metadata.
            let kept = VmGpuVa {
                prot: None,
                bind_sequence: 0,
                _charge: ctx.preallocated_charge(),
            };
            drop(ctx);
            drop(resources);
            assert_eq!(
                (client.committed(), client.resident()),
                (GPUVA_BYTES, GPUVA_BYTES)
            );
            // Cloning metadata for a mapping snapshot carries no charge.
            let snapshot = kept.clone();
            drop(snapshot);
            assert_eq!(
                (client.committed(), client.resident()),
                (GPUVA_BYTES, GPUVA_BYTES)
            );
            // Removing the mapping gives the charge back.
            drop(kept);
        }
        assert_eq!((client.committed(), client.resident()), (0, 0));
        assert_eq!(GPUVA_TABLES.user_committed.load(Ordering::Relaxed), 0);
        assert_eq!(GPUVA_TABLES.user_resident.load(Ordering::Relaxed), 0);
        // A VM charged to no client takes no charge.
        let unaccounted = VmOpResources::with_gpuvas_on(&GPUVA_TABLES, None)?;
        assert!(unaccounted.gpuva_charge.is_none());
        Ok(())
    }

    static GPUVA_REFUSE: Ledger = Ledger::new();

    #[test]
    fn a_gpuva_past_the_client_limit_is_refused() -> Result {
        GPUVA_REFUSE.set_limits(Limits {
            device: 0,
            client: GPUVA_BYTES,
        });
        let client = Client::new()?;
        let first = VmOpResources::with_gpuvas_on(&GPUVA_REFUSE, Some(&client))?;
        assert_eq!(
            (client.committed(), client.resident()),
            (GPUVA_BYTES, GPUVA_BYTES)
        );
        assert_eq!(
            VmOpResources::with_gpuvas_on(&GPUVA_REFUSE, Some(&client)).err(),
            Some(ENOMEM)
        );
        assert_eq!(
            (client.committed(), client.resident()),
            (GPUVA_BYTES, GPUVA_BYTES)
        );
        assert_eq!(GPUVA_REFUSE.user_committed.load(Ordering::Relaxed), GPUVA_BYTES);
        assert_eq!(GPUVA_REFUSE.user_resident.load(Ordering::Relaxed), GPUVA_BYTES);
        assert_eq!(GPUVA_REFUSE.refused.load(Ordering::Relaxed), 1);
        drop(first);
        assert_eq!((client.committed(), client.resident()), (0, 0));
        assert_eq!(GPUVA_REFUSE.user_committed.load(Ordering::Relaxed), 0);
        assert_eq!(GPUVA_REFUSE.user_resident.load(Ordering::Relaxed), 0);
        Ok(())
    }

    static GPUVA_UNMAP: Ledger = Ledger::new();

    #[test]
    fn unmap_and_truncating_remap_succeed_at_the_client_limit() -> Result {
        GPUVA_UNMAP.set_limits(Limits {
            device: 0,
            client: GPUVA_BYTES,
        });
        let client = Client::new()?;
        let mut resources = VmOpResources::with_gpuvas_on(&GPUVA_UNMAP, Some(&client))?;
        let orig = resources.gpuva_charge.take().ok_or(EINVAL)?;
        drop(resources);

        // Unmap preparation takes no charge and succeeds at the exact client limit.
        let unmap = VmOpResources::for_unmap()?;
        assert!(unmap.gpuva_charge.is_none());
        drop(unmap);
        assert_eq!(
            (client.committed(), client.resident()),
            (GPUVA_BYTES, GPUVA_BYTES)
        );
        assert_eq!(GPUVA_UNMAP.refused.load(Ordering::Relaxed), 0);

        // Truncating remap hands the removed node's charge to the surviving piece (net zero).
        let transferred = orig.transfer_copy();
        drop(orig);
        assert_eq!(
            (client.committed(), client.resident()),
            (GPUVA_BYTES, GPUVA_BYTES)
        );
        assert_eq!(GPUVA_UNMAP.user_committed.load(Ordering::Relaxed), GPUVA_BYTES);
        assert_eq!(GPUVA_UNMAP.user_resident.load(Ordering::Relaxed), GPUVA_BYTES);
        assert_eq!(GPUVA_UNMAP.refused.load(Ordering::Relaxed), 0);

        // Splitting one mapping into two (net +1 node) refuses past the client limit.
        assert_eq!(transferred.try_fork(GPUVA_BYTES).err(), Some(ENOMEM));
        assert_eq!(
            (client.committed(), client.resident()),
            (GPUVA_BYTES, GPUVA_BYTES)
        );
        assert_eq!(GPUVA_UNMAP.user_committed.load(Ordering::Relaxed), GPUVA_BYTES);
        assert_eq!(GPUVA_UNMAP.refused.load(Ordering::Relaxed), 1);

        // A deferred hole-punch unmap reserves its split charge before acceptance: refused
        // with ENOMEM at the limit, admitted once headroom exists, idempotent on retry, and
        // returned cleanly if unused at drain time.
        let mut unmap_res = VmOpResources::for_unmap()?;
        assert_eq!(
            unmap_res
                .reserve_split_charge_on(&GPUVA_UNMAP, Some(&client))
                .err(),
            Some(ENOMEM)
        );
        assert_eq!(
            (client.committed(), client.resident()),
            (GPUVA_BYTES, GPUVA_BYTES)
        );
        assert_eq!(GPUVA_UNMAP.refused.load(Ordering::Relaxed), 2);

        // Once headroom exists, reserving the deferred split charge fills split_charge only
        // (never gpuva_charge), is idempotent, and drops cleanly if unused.
        GPUVA_UNMAP.set_limits(Limits {
            device: 0,
            client: 3 * GPUVA_BYTES,
        });
        unmap_res.reserve_split_charge_on(&GPUVA_UNMAP, Some(&client))?;
        unmap_res.reserve_split_charge_on(&GPUVA_UNMAP, Some(&client))?;
        assert_eq!(
            (client.committed(), client.resident()),
            (2 * GPUVA_BYTES, 2 * GPUVA_BYTES)
        );
        {
            let mut ctx = StepContext::new(None, Prot::default(), &mut unmap_res)?;
            assert!(ctx.preallocated_charge().is_none());
            let split = ctx.preallocated_split_charge();
            assert!(split.is_some());
            assert!(ctx.preallocated_split_charge().is_none());
            drop(split);
        }
        drop(unmap_res);
        assert_eq!(
            (client.committed(), client.resident()),
            (GPUVA_BYTES, GPUVA_BYTES)
        );

        // A map strictly inside an existing charged mapping runs remap before map on the same
        // StepContext: preallocated_split_charge() must be None so remap forks its own split
        // charge instead of stealing gpuva_charge from sm_step_map(), leaving all 3 nodes charged.
        let mut map_res = VmOpResources::with_gpuvas_on(&GPUVA_UNMAP, Some(&client))?;
        assert_eq!(
            (client.committed(), client.resident()),
            (2 * GPUVA_BYTES, 2 * GPUVA_BYTES)
        );
        let (extra, map_charge) = {
            let mut ctx = StepContext::new(None, Prot::default(), &mut map_res)?;
            assert!(ctx.preallocated_split_charge().is_none());
            let extra = transferred.try_fork(GPUVA_BYTES)?;
            let map_charge = ctx.preallocated_charge();
            assert!(map_charge.is_some());
            (extra, map_charge)
        };
        assert_eq!(
            (client.committed(), client.resident()),
            (3 * GPUVA_BYTES, 3 * GPUVA_BYTES)
        );
        drop((map_res, map_charge, extra, transferred));
        assert_eq!((client.committed(), client.resident()), (0, 0));
        assert_eq!(GPUVA_UNMAP.user_committed.load(Ordering::Relaxed), 0);
        assert_eq!(GPUVA_UNMAP.user_resident.load(Ordering::Relaxed), 0);
        Ok(())
    }
}

#[kernel::macros::kunit_tests(asahi_mmu_flush_teardown)]
mod flush_teardown_tests {
    use super::*;

    #[test]
    fn unregistered_teardown_refuses_unmap_without_arming_slot() {
        let info = FlushInfo {
            state: AtomicU64::new(0),
            addr: AtomicU64::new(0),
            size: AtomicU64::new(0),
        };
        let handoff_flush = HandoffFlush(core::ptr::from_ref(&info));
        let begin_calls = AtomicU32::new(0);
        let fwctl_calls = AtomicU32::new(0);
        let end_calls = AtomicU32::new(0);

        let result = dispatch_handoff_flush::<u32, _, _, _, _>(
            None,
            || {
                begin_calls.fetch_add(1, Ordering::Relaxed);
                handoff_flush.begin_flush(0x1000_0000, 0x4000)?;
                Ok(Some((UAT_NUM_CTX as u32, handoff_flush)))
            },
            |_, _| {
                fwctl_calls.fetch_add(1, Ordering::Relaxed);
                Ok(())
            },
            |(_, flush)| {
                end_calls.fetch_add(1, Ordering::Relaxed);
                flush.end_flush()
            },
        );

        assert_eq!(result, Err(ENODEV));
        assert_eq!(begin_calls.load(Ordering::Relaxed), 0);
        assert_eq!(fwctl_calls.load(Ordering::Relaxed), 0);
        assert_eq!(end_calls.load(Ordering::Relaxed), 0);
        assert_eq!(info.state.load(Ordering::Relaxed), 0);
        assert_eq!(info.addr.load(Ordering::Relaxed), 0);
        assert_eq!(info.size.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn registered_flush_runs_begin_fwctl_end_in_order() {
        let info = FlushInfo {
            state: AtomicU64::new(0),
            addr: AtomicU64::new(0),
            size: AtomicU64::new(0),
        };
        let handoff_flush = HandoffFlush(core::ptr::from_ref(&info));
        let step = AtomicU32::new(0);
        let events = [AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0)];

        let result = dispatch_handoff_flush(
            Some(0x5au32),
            || {
                let idx = step.fetch_add(1, Ordering::Relaxed) as usize;
                events[idx].store(1, Ordering::Relaxed);
                handoff_flush.begin_flush(0x2000_0000, 0x8000)?;
                assert_eq!(info.state.load(Ordering::Relaxed), 1);
                assert_eq!(info.addr.load(Ordering::Relaxed), 0x2000_0000);
                assert_eq!(info.size.load(Ordering::Relaxed), 0x8000);
                Ok(Some((UAT_NUM_CTX as u32, handoff_flush)))
            },
            |guard, (slot, _)| {
                let idx = step.fetch_add(1, Ordering::Relaxed) as usize;
                events[idx].store(2, Ordering::Relaxed);
                assert_eq!(*guard, 0x5a);
                assert_eq!(*slot, UAT_NUM_CTX as u32);
                assert_eq!(info.state.load(Ordering::Relaxed), 1);
                info.state.store(2, Ordering::Relaxed);
                Ok(())
            },
            |(_, flush)| {
                let idx = step.fetch_add(1, Ordering::Relaxed) as usize;
                events[idx].store(3, Ordering::Relaxed);
                assert_eq!(info.state.load(Ordering::Relaxed), 2);
                flush.end_flush()?;
                assert_eq!(info.state.load(Ordering::Relaxed), 0);
                Ok(())
            },
        );

        assert_eq!(result, Ok(()));
        assert_eq!(step.load(Ordering::Relaxed), 3);
        assert_eq!(
            [
                events[0].load(Ordering::Relaxed),
                events[1].load(Ordering::Relaxed),
                events[2].load(Ordering::Relaxed),
            ],
            [1, 2, 3]
        );
        assert_eq!(info.state.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn registered_inactive_slot_skips_fwctl_and_end_flush() {
        let begin_calls = AtomicU32::new(0);
        let fwctl_calls = AtomicU32::new(0);
        let end_calls = AtomicU32::new(0);

        let result = dispatch_handoff_flush(
            Some(0x5au32),
            || -> Result<Option<()>> {
                begin_calls.fetch_add(1, Ordering::Relaxed);
                Ok(None)
            },
            |_, _| {
                fwctl_calls.fetch_add(1, Ordering::Relaxed);
                Ok(())
            },
            |_| {
                end_calls.fetch_add(1, Ordering::Relaxed);
                Ok(())
            },
        );

        assert_eq!(result, Ok(()));
        assert_eq!(begin_calls.load(Ordering::Relaxed), 1);
        assert_eq!(fwctl_calls.load(Ordering::Relaxed), 0);
        assert_eq!(end_calls.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn incomplete_flush_refuses_unmap_and_slot_reuse() {
        let info = FlushInfo {
            state: AtomicU64::new(0),
            addr: AtomicU64::new(0),
            size: AtomicU64::new(0),
        };
        let slot = HandoffFlush(core::ptr::from_ref(&info));
        let result = dispatch_handoff_flush(
            Some(()),
            || {
                slot.begin_flush(0x1000_0000, 0x4000)?;
                Ok(Some(&slot))
            },
            |_, _| Ok(()),
            HandoffFlush::end_flush,
        );

        assert_eq!(result, Err(EIO));
        assert_eq!(slot.begin_flush(0x2000_0000, 0x8000), Err(EBUSY));
        assert_eq!(info.addr.load(Ordering::Relaxed), 0x1000_0000);
        assert_eq!(info.size.load(Ordering::Relaxed), 0x4000);
    }

    #[test]
    fn transport_error_refuses_unmap_even_with_ack() {
        let info = FlushInfo {
            state: AtomicU64::new(0),
            addr: AtomicU64::new(0),
            size: AtomicU64::new(0),
        };
        let slot = HandoffFlush(core::ptr::from_ref(&info));
        let result = dispatch_handoff_flush(
            Some(()),
            || {
                slot.begin_flush(0x1000_0000, 0x4000)?;
                Ok(Some(slot))
            },
            |_, _| {
                info.state.store(2, Ordering::Relaxed);
                Err(ENODEV)
            },
            |slot| slot.end_flush(),
        );

        assert_eq!(result, Err(ENODEV));
        assert_eq!(info.state.load(Ordering::Relaxed), 0);
    }
}

#[kernel::macros::kunit_tests(asahi_mmu_has_hole)]
mod has_hole_tests {
    use super::*;

    const PG: u64 = UAT_PGSZ as u64;

    /// The probe answers exactly what an insertion into the same allocator would.
    #[test]
    fn has_hole_matches_insertion() {
        let base = 0x1000_0000u64;
        let mut alloc = mm::Allocator::<(), ()>::new(base, 64 * PG, ()).unwrap();
        // Reserve pages [3, 5), [10, 11), [16, 40) and [41, 64): holes of 3, 5, 5 and 1 pages.
        let mut held = KVec::new();
        for (start, pages) in [(3u64, 2u64), (10, 1), (16, 24), (41, 23)] {
            let (from, to) = (base + start * PG, base + (start + pages) * PG);
            let node = alloc
                .insert_node_in_range((), pages * PG, 0, 0, from, to, mm::InsertMode::Low)
                .unwrap();
            held.push(node, GFP_KERNEL).unwrap();
        }
        let ranges = [
            base..base + 64 * PG,
            base + 11 * PG..base + 64 * PG,
            base + 6 * PG..base + 9 * PG,
        ];
        for range in ranges {
            for pages in 1..=7u64 {
                for alignment in [0, PG, 2 * PG, 4 * PG] {
                    let probed = mm_has_hole(&alloc, pages * PG, alignment, range.clone());
                    let inserted = alloc.insert_node_in_range(
                        (), pages * PG, alignment, 0, range.start, range.end, mm::InsertMode::Best,
                    ).is_ok();
                    assert_eq!(probed, inserted);
                }
            }
        }
        drop(held);
        assert!(mm_has_hole(&alloc, 64 * PG, 0, base..base + 64 * PG));
        assert!(!mm_has_hole(&alloc, 65 * PG, 0, base..base + 64 * PG));
    }
}
