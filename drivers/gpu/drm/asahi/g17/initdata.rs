// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Allocates, initializes and retains the graph shared by the two firmware instances.
//!
//! The owner is installed in the firmware session before construction starts. Even if an
//! allocation fails, the session stops both coprocessors before releasing any published memory.

use super::{
    fw::initdata as abi,
    object::{CpuMap, KernelObject, Placement},
    Config, Role,
};
use crate::{driver::AsahiDrmDevice, hw::t8140, mmu};
use core::ops::Range;
use core::sync::atomic::{fence, AtomicU32, AtomicU64, Ordering};
use kernel::{c_str, prelude::*, sync::Arc};
use t8140::{kernel_window as high, low};

mod v25g83;
mod v26b123;
mod m5;
mod work_pair;
pub(crate) mod outer_credit;
pub(crate) use outer_credit::{OuterClaim, OuterScope};

const EVENT_RING_RECHECK: u32 = 256;

const INDEX_SIZE: usize = 0x10000;
const CONTEXT_SIZE: usize = 0x20000;
const REGION_A_SIZE: usize = core::mem::size_of::<abi::RegionA>();
const REGION_C_SIZE: usize = 0x1000;

const COMPUTE_CONTROL_BLOCKS: u32 = 25;
const COMPUTE_CONTROL_CURSOR: u32 = 0x18;

/// A borrowed completion slot. Read the identity before requesting its timestamps;
/// unrelated QIDs need only the control word. Each access is an aligned live load.
pub(crate) struct ComputeCompletion<'a> {
    object: &'a KernelObject,
    offset: usize,
}

/// Records in the compute completion ring that the host scans.
pub(super) const COMPUTE_COMPLETION_SLOTS: usize = {
    let slots = abi::COMPLETION_RING_SIZE / 0x40;
    if slots < 0x800 {
        slots
    } else {
        0x800
    }
};

/// Timestamp bits of a completion record's start and end words.
const COMPLETION_TIME_MASK: u64 = 0x003f_ffff_ffff_ffff;

/// What one completion-ring slot gave a scan.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CompletionFold {
    /// No new observation of a pending request; the scan continues.
    Passed,
    /// Every request now has an observation.
    Done,
    /// A pending request's record whose payload the firmware is still writing.
    Incomplete,
}

impl ComputeCompletion<'_> {
    pub(crate) fn read(&self, word: usize) -> Result<u64> {
        if word >= 8 {
            return Err(EINVAL);
        }
        // The scanner bounds offset to a 0x40-byte slot in the completion ring.
        Ok(self
            .object
            .dword(self.offset + word * 8)?
            .load(Ordering::Relaxed))
    }
}

/// The device-wide compute pool's installation, prepared without the device mutex. Its identity
/// tells which client VMs were readied for it; it belongs to this installation, not to any one
/// physical queue or client VM.
///
/// The pool's control names a page list, a run list and blocks at fixed lower addresses. Only
/// client VMs ever mapped them, read-write in every VM that ran compute, so one client could
/// rewrite what every compute queue allocates from. On the A18 Pro neither the firmware nor the
/// GPU used them there: the control's counters never moved. Nothing maps or backs them now.
pub(super) struct ComputeShared {
    id: u64,
}

impl ComputeShared {
    pub(super) fn new() -> Result<Self> {
        Ok(Self {
            id: u64::from(super::ids::OBJECTS.object()?),
        })
    }
}

/// A device-global scheduler, retained independently of whichever physical queue first
/// needed it. Its generation reservation precedes later graph allocation failures. Only the
/// firmware reads and writes it, and it sits in the upper half every execution context
/// includes, so it is firmware-only.
pub(super) struct ComputeScheduler {
    object: KernelObject,
}

impl ComputeScheduler {
    pub(super) fn new(alloc: &super::object::Allocator<'_>) -> Result<Self> {
        let mut object = alloc.kernel(
            mmu::UAT_PGSZ,
            mmu::UAT_PGSZ as u64,
            mmu::PROT_FW_SHARED_RW,
            CpuMap::WriteCombined,
        )?;
        object.initialize::<super::fw::context::Scheduler>(0, |state| {
            state.init();
            Ok(())
        })?;
        fence(Ordering::SeqCst);
        // Scheduler creation reserves a generation even when only its address is used by work.
        super::ids::OBJECTS.object()?;
        Ok(Self { object })
    }
}

/// Checked views used only within one publication call. Every fallible operation completes
/// before either member of a paired render publication is copied into shared memory.
struct WorkPublication<'a> {
    published: Option<&'a AtomicU64>,
    record: &'a super::fw::channels::WorkSlot,
    destination: *mut u8,
    producer: &'a AtomicU32,
    next: u32,
}

impl WorkPublication<'_> {
    fn copy_record(&self) {
        // SAFETY: work_publication checked the complete destination range. The record is a
        // fully initialized padding-free ABI value, and the device mutex owns publication.
        unsafe {
            core::ptr::copy_nonoverlapping(
                core::ptr::from_ref(self.record).cast::<u8>(),
                self.destination,
                core::mem::size_of_val(self.record),
            );
        }
    }

    fn commit(self) -> u32 {
        self.copy_record();
        fence(Ordering::SeqCst);
        self.producer.store(self.next, Ordering::Relaxed);
        if let Some(published) = self.published { published.fetch_add(1, Ordering::Release); }
        fence(Ordering::SeqCst);
        self.next
    }
}

/// Session-long storage and mappings. Aliases are released before their backing objects.
pub(super) struct InitData {
    m5: bool,
    v26b123: bool,
    /// The lowest effort that keeps work above the base performance state
    /// ([`active_effort`]); zero on M5, which has no such table.
    active_effort: u32,
    coarse_base_opp: bool,
    /// The M5 firmware build's layout, where [`Self::m5`].
    graph: &'static super::fw::m5::initdata::Graph,
    /// Power-policy layout of the M5 firmware build.
    m5_policy: &'static crate::g17::fw::m5::initdata::M5PolicyMap,
    /// Status-config layout of the M5 firmware build.
    m5_status_config: &'static crate::g17::fw::m5::initdata::M5StatusConfigMap,
    outer_credits: Option<Arc<outer_credit::Credits>>,
    // Live publication uses interior writes under the device mutex. This owner is Send but not
    // Sync, so safe host code cannot issue those writes concurrently through shared references.
    _single_publisher: core::marker::PhantomData<core::cell::Cell<()>>,
    aliases: KVec<mmu::KernelMapping>,
    objects: KVec<KernelObject>,
    /// The log buffers published to each [`Role`], for reading back what the firmware wrote.
    fw_log_objects: [Option<usize>; 2],
    roots: usize,
    cluster: usize,
    bundle: usize,
    region_c: usize,
    region_c_shift: usize,
    qos: usize,
    pb: usize,
    page_pool: usize,
    /// The G17P compute objects: the global state page and the boot free
    /// list's control and state. M5 has none of them, and its build leaves
    /// these `None`, so an unset handle can never name another object.
    compute_global: Option<usize>,
    boot_control: Option<usize>,
    boot_state: Option<usize>,
    metrics_fw_va: u64,
    /// Client VA of the parameter-buffer metrics object (`Config::pm_metrics`).
    pm_metrics_va: u64,
    /// `Config::recovery_slot_keys`.
    recovery_slot_keys: Option<u64>,
    /// Primary status A and status B in the cluster.
    status_a: usize,
    status_b: usize,
    /// Separately allocated views; `None` when they are packed into the bundle.
    views: Option<[usize; 5]>,
    compute_shared: Option<ComputeShared>,
    compute_scheduler: Option<ComputeScheduler>,
    compute_active: core::cell::Cell<bool>,
    event_ring_checked: [core::cell::Cell<(u64, u64, u32)>; 2],
    /// M5: the submission-history geometry (period, slot count) read under the firmware's
    /// generation, with that generation.
    history_geometry: core::cell::Cell<Option<(u32, u64, u64)>>,
    /// Completion-ring objects; a family sets only the rings it has.
    completion_rings: [Option<usize>; 4],
    stamps: [usize; 2],
    /// The G17P render page and run lists (client aliases). M5 has none.
    render_pages: Option<usize>,
    render_runs: Option<usize>,
    render_blocks: core::ops::Range<usize>,
    reuse: Reuse,
}

/// What an earlier build mapped, for a rebuild to fill again in the same order: a firmware
/// booted again on the same session finds every object at the address it had, and every alias
/// a client address space holds of one stays valid. Both lists are kept last-first.
struct Reuse {
    active: bool,
    objects: KVec<KernelObject>,
    aliases: KVec<mmu::KernelMapping>,
}

impl Reuse {
    const fn new() -> Self {
        Self { active: false, objects: KVec::new(), aliases: KVec::new() }
    }

    /// The next object of the earlier build, emptied, if this build reuses one. It has to be
    /// the one this step asks for.
    fn object(
        &mut self,
        matches: impl FnOnce(&KernelObject) -> bool,
    ) -> Result<Option<KernelObject>> {
        self.object_as(matches, false)
    }

    /// [`Self::object`], keeping its contents when `keep`: firmware-owned counters the host's
    /// queues go on from.
    fn object_as(
        &mut self,
        matches: impl FnOnce(&KernelObject) -> bool,
        keep: bool,
    ) -> Result<Option<KernelObject>> {
        if !self.active {
            return Ok(None);
        }
        let mut object = self.objects.pop().ok_or(EINVAL)?;
        if !matches(&object) {
            return Err(EINVAL);
        }
        if !keep {
            object.bytes_mut().fill(0);
        }
        Ok(Some(object))
    }

    /// The next alias of the earlier build, if this build reuses one.
    fn alias(
        &mut self,
        matches: impl FnOnce(&mmu::KernelMapping) -> bool,
    ) -> Result<Option<mmu::KernelMapping>> {
        if !self.active {
            return Ok(None);
        }
        let alias = self.aliases.pop().ok_or(EINVAL)?;
        if !matches(&alias) {
            return Err(EINVAL);
        }
        Ok(Some(alias))
    }
}

/// Placement inputs shared by the build steps.
struct BuildEnv<'a> {
    dev: &'a AsahiDrmDevice,
    vm: &'a mmu::Vm,
    lower: &'a mmu::Vm,
    render: &'a mmu::Vm,
    base: u64,
    dynamic: Range<u64>,
    /// GPU clusters, as the GPU reports them.
    clusters: u32,
    reuse: core::cell::RefCell<Reuse>,
}

impl BuildEnv<'_> {
    /// [`Self::fixed`] for a page of firmware-owned counters: a rebuild keeps what the earlier
    /// firmware wrote there. The host's queues go on from those values (their stamps cover what
    /// they published), and a firmware booted again seeds each queue from them.
    fn fixed_kept(
        &self,
        offset: u64,
        size: usize,
        prot: mmu::Prot,
        cpu: CpuMap,
    ) -> Result<KernelObject> {
        let va = self.base + offset;
        if let Some(object) =
            self.reuse.borrow_mut().object_as(|o| o.gpu_va() == va && o.size() == size, true)?
        {
            return Ok(object);
        }
        self.fixed(offset, size, prot, cpu)
    }

    /// An object at a fixed offset of the kernel window.
    fn fixed(
        &self,
        offset: u64,
        size: usize,
        prot: mmu::Prot,
        cpu: CpuMap,
    ) -> Result<KernelObject> {
        let va = self.base + offset;
        if let Some(object) =
            self.reuse.borrow_mut().object(|o| o.gpu_va() == va && o.size() == size)?
        {
            return Ok(object);
        }
        KernelObject::new(
            self.dev,
            self.vm,
            Placement::At(va),
            size,
            prot,
            cpu,
        )
    }

    /// An object placed in the dynamic part of the kernel window.
    fn dynamic(
        &self,
        size: usize,
        align: u64,
        prot: mmu::Prot,
        cpu: CpuMap,
    ) -> Result<KernelObject> {
        if let Some(object) = self.reuse.borrow_mut().object(|o| {
            self.dynamic.contains(&o.gpu_va()) && o.size() == size
        })? {
            return Ok(object);
        }
        KernelObject::new(
            self.dev,
            self.vm,
            Placement::In(self.dynamic.clone(), align),
            size,
            prot,
            cpu,
        )
    }

    /// Backing whose mappings the build installs as aliases.
    fn backing(&self, size: usize, cpu: CpuMap) -> Result<KernelObject> {
        if let Some(object) =
            self.reuse.borrow_mut().object(|o| o.gpu_va() == 0 && o.size() == size)?
        {
            return Ok(object);
        }
        KernelObject::backing(self.dev, size, cpu)
    }

    /// An object at a fixed address of the kernel's lower address space.
    fn lower_at(&self, va: u64, size: usize, prot: mmu::Prot, cpu: CpuMap) -> Result<KernelObject> {
        if let Some(object) =
            self.reuse.borrow_mut().object(|o| o.gpu_va() == va && o.size() == size)?
        {
            return Ok(object);
        }
        KernelObject::new(self.dev, self.lower, Placement::At(va), size, prot, cpu)
    }

    /// The earlier build's alias at `va`, if this build reuses one.
    fn reused_alias(
        &self,
        matches: impl FnOnce(&mmu::KernelMapping) -> bool,
    ) -> Result<Option<mmu::KernelMapping>> {
        self.reuse.borrow_mut().alias(matches)
    }
}

/// Object indices the firmware-object initialization needs from the table step.
struct DescriptorTables {
    pb: usize,
    page_pool: usize,
    fwctl: usize,
}

/// Object indices and ring addresses the firmware-object initialization needs from the bundle step.
struct BundleObjects {
    zero: usize,
    completion_rings: [abi::CompletionRing; 2],
    region_a: usize,
    qos: usize,
}

impl InitData {
    /// Empty construction state, retained even if graph construction fails.
    pub(super) fn new() -> Self {
        Self {
            m5: false,
            v26b123: false,
            active_effort: 0,
            coarse_base_opp: false,
            graph: &super::fw::m5::initdata::M5_GRAPH,
            m5_policy: &crate::g17::fw::m5::initdata::M5_26A428_POLICY,
            m5_status_config: &crate::g17::fw::m5::initdata::M5_26A428_STATUS_CONFIG,
            outer_credits: None,
            _single_publisher: core::marker::PhantomData,
            aliases: KVec::new(),
            objects: KVec::new(),
            fw_log_objects: [None; 2],
            roots: 0,
            cluster: 0,
            bundle: 0,
            region_c: 0,
            region_c_shift: 0,
            qos: 0,
            pb: 0,
            page_pool: 0,
            compute_global: None,
            boot_control: None,
            boot_state: None,
            metrics_fw_va: 0,
            pm_metrics_va: 0,
            recovery_slot_keys: None,
            status_a: abi::private::PRIMARY_STATUS_A,
            status_b: abi::private::STATUS_B,
            views: None,
            compute_shared: None,
            compute_scheduler: None,
            compute_active: core::cell::Cell::new(false),
            event_ring_checked: [const { core::cell::Cell::new((0, 0, 0)) }; 2],
            history_geometry: core::cell::Cell::new(None),
            completion_rings: [None; 4],
            stamps: [0; 2],
            render_pages: None,
            render_runs: None,
            render_blocks: 0..0,
            reuse: Reuse::new(),
        }
    }

    /// Empties the graph for [`Self::build`] to fill again on the same objects and aliases, for
    /// firmware booted again on this session. The compute backing and scheduler stay, and the
    /// rebuild publishes them again.
    pub(super) fn prepare_rebuild(&mut self) {
        let mut next = Self::new();
        let mut objects = core::mem::replace(&mut self.objects, KVec::new());
        let mut aliases = core::mem::replace(&mut self.aliases, KVec::new());
        objects.reverse();
        aliases.reverse();
        next.reuse = Reuse { active: true, objects, aliases };
        next.compute_shared = self.compute_shared.take();
        next.compute_scheduler = self.compute_scheduler.take();
        *self = next;
    }

    /// Addresses the rebuild keeps and later publishes again. Other kernel-window
    /// objects can be cleared before a firmware cold boot.

    pub(super) fn pm_metrics_va(&self) -> u64 {
        self.pm_metrics_va
    }

    pub(super) fn metrics_fw_va(&self) -> Result<u64> {
        if self.metrics_fw_va == 0 {
            return Err(EIO);
        }
        Ok(self.metrics_fw_va)
    }

    /// Names the M5 renders' metrics object to the firmware through a kernel-window alias.
    pub(super) fn bind_m5_metrics(&mut self, uat: &mmu::Uat, metrics: &KernelObject) -> Result {
        if !self.m5 || self.metrics_fw_va != 0 {
            return Err(EINVAL);
        }
        let alias = metrics.alias_in(uat.kernel_vm(), uat.kernel_dynamic_range(),
            mmu::UAT_PGSZ as u64, mmu::PROT_FW_SHARED_RW)?;
        self.metrics_fw_va = alias.iova();
        self.aliases.push(alias, GFP_KERNEL)?;
        if super::J813_FORMS.load(Ordering::Relaxed) {
            // The J813's firmware touches a render's metrics in context 0 (the kernel lower VM)
            // at the client's compact-window address. Every client VM maps its metrics entry at
            // the window's start plus the entry's offset (MetricsLease::map_client), so map the
            // whole backing at the window's start here.
            let start = super::buffer::compact::window().start;
            let alias = metrics.alias_in(uat.kernel_lower_vm(),
                start..start + metrics.size() as u64, mmu::UAT_PGSZ as u64,
                mmu::PROT_GPU_SHARED_RW)?;
            if alias.iova() != start {
                return Err(EINVAL);
            }
            self.aliases.push(alias, GFP_KERNEL)?;
        }
        Ok(())
    }

    pub(super) fn pb_descriptor_table(&self) -> Result<&KernelObject> {
        self.object(self.pb)
    }

    pub(super) fn page_pool_descriptor_table(&self) -> Result<&KernelObject> {
        self.object(self.page_pool)
    }

    pub(super) fn stamp_addresses(&self, qid: u8) -> Result<[u64; 2]> {
        if qid > super::fw::kick::QID_MAX {
            return Err(EINVAL);
        }
        let offset = u64::from(qid) * core::mem::size_of::<u32>() as u64;
        Ok([
            self.object(self.stamps[0])?.gpu_va() + offset,
            self.object(self.stamps[1])?.gpu_va() + offset,
        ])
    }

    /// After the firmware boots afresh, every QID's completion stamps move one sequence step
    /// (`1 << 8`) past anything the earlier firmware wrote, as the firmware's own restart does.
    /// Work-ring cursors, ring slots and the firmware recovery word in kept
    /// cluster/bundle objects, set back to the values a fresh probe leaves
    /// after allocation (zeros) so a cold boot does not sample pre-image
    /// producers or a leftover recovery flag. Outer-credit accounting is
    /// dropped; `build` installs a new one.
    pub(super) fn reset_publication_to_probe(&mut self) -> Result {
        use super::fw::{channels, queue::DataMaster, queue::Policy};
        if self.objects.is_empty() || self.cluster >= self.objects.len()
            || self.bundle >= self.objects.len()
        {
            return Ok(());
        }
        if let Some(word) = self
            .object(self.cluster)
            .ok()
            .and_then(|object| object.word(self.recovery_state_offset()).ok())
        {
            word.store(0, Ordering::Relaxed);
        }
        for role in [Role::Primary, Role::Secondary] {
            for priority in 0..Policy::PRIORITIES {
                for engine in [DataMaster::Compute, DataMaster::Tiling, DataMaster::Fragment] {
                    let Some(channel) = channels::work_ring_index(priority, engine) else {
                        continue;
                    };
                    let base = self.state_offset(role) + abi::work_state_offset(channel);
                    if let Ok(state) = self.object(self.cluster) {
                        for offset in [
                            abi::ChannelState::CONSUMER,
                            abi::ChannelState::UNK_10,
                            abi::ChannelState::PRODUCER,
                        ] {
                            if let Ok(word) = state.word(base + offset) {
                                word.store(0, Ordering::Relaxed);
                            }
                        }
                    }
                }
            }
        }
        for priority in 0..Policy::PRIORITIES {
            for engine in [DataMaster::Compute, DataMaster::Tiling, DataMaster::Fragment] {
                let Some(channel) = channels::work_ring_index(priority, engine) else {
                    continue;
                };
                let offset = self.work_ring_offset(channel);
                let bytes = channels::WORK_RING_SLOTS as usize
                    * core::mem::size_of::<channels::WorkSlot>();
                if let Ok(bundle) = self.object_mut(self.bundle) {
                    let memory = bundle.bytes_mut();
                    if offset.checked_add(bytes).is_some_and(|end| end <= memory.len()) {
                        memory[offset..offset + bytes].fill(0);
                    }
                }
            }
        }
        self.outer_credits = None;
        Ok(())
    }

    pub(super) fn reseed_stamps(&mut self) -> Result {
        for index in self.stamps {
            {
                let page = self.object(index)?;
                for qid in 0..=usize::from(super::fw::kick::QID_MAX) {
                    // Single 32-bit accesses: the page isn't cacheable,
                    // so no atomic read-modify-write.
                    let word = page.word(qid * core::mem::size_of::<u32>())?;
                    word.store(
                        word.load(Ordering::Relaxed).wrapping_add(1 << 8),
                        Ordering::Relaxed,
                    );
                }
            }
            // These pages also hold firmware-owned descriptor state that a
            // fresh boot finds clear. Keep only the stamp words, as the
            // firmware's own restart does, and clear the rest.
            let stamp_bytes =
                (usize::from(super::fw::kick::QID_MAX) + 1) * core::mem::size_of::<u32>();
            let bytes = self.object_mut(index)?.bytes_mut();
            if bytes.len() > stamp_bytes {
                bytes[stamp_bytes..].fill(0);
            }
        }
        fence(Ordering::SeqCst);
        Ok(())
    }

    /// The caller reads both engine lanes before its acquire fence. Page A is the completed
    /// GPU-maintenance witness; page B stays under firmware ownership.
    pub(super) fn stamp(&self, qid: u8) -> Result<&AtomicU32> {
        if qid > super::fw::kick::QID_MAX {
            return Err(EINVAL);
        }
        self.object(self.stamps[0])?
            .word(usize::from(qid) * core::mem::size_of::<u32>())
    }

    /// Initialize a fresh physical compute QID's row before exposing its queue. An installed
    /// or rebound queue keeps the row's firmware-owned counters and must never call this again.
    /// Called for a fresh row or after its free-list release was consumed. The row has the
    /// family's format: a G17P block row, or the M5 pool's descriptor.
    pub(super) fn install_compute_pool(&self, descriptor: super::freelist::PoolDescriptor) -> Result {
        use super::freelist::PoolDescriptor;
        let slot = match descriptor {
            PoolDescriptor::Neo { slot, .. } | PoolDescriptor::M5 { slot, .. } => slot,
        };
        if slot == 0 || slot > u16::from(super::fw::kick::QID_MAX) + 1 {
            return Err(EINVAL);
        }
        match descriptor {
            PoolDescriptor::Neo { slot, page_list, blocks } if !self.m5 =>
                self.initialize_compute_pool_blocks(slot, page_list, blocks),
            PoolDescriptor::M5 { slot, words } if self.m5 => self.set_m5_uma(slot, words),
            _ => Err(EINVAL),
        }
    }

    fn initialize_compute_pool_blocks(&self, slot: u16, page_list_va: u64, blocks: usize) -> Result {
        let entry = abi::PagePoolDescriptor::compute_blocks(page_list_va, blocks);
        let size = core::mem::size_of::<abi::PagePoolDescriptor>();
        let offset = usize::from(slot) * size;
        let object = self.object(self.page_pool)?;
        let pointer = object.pointer(offset, size)?;
        let page_list = object.dword(offset)?;
        let counters =
            object.dword(offset + core::mem::offset_of!(abi::PagePoolDescriptor, counters))?;
        let count =
            object.dword(offset + core::mem::offset_of!(abi::PagePoolDescriptor, page_count))?;
        // SAFETY: the whole fresh row was bounds checked, this is a fresh QID or its release
        // was consumed, and the device mutex excludes another host publisher. No other row is touched.
        unsafe {
            pointer.write_bytes(0, size);
        }
        page_list.store(entry.page_list, Ordering::Relaxed);
        counters.store(entry.counters, Ordering::Relaxed);
        count.store(entry.page_count, Ordering::Relaxed);
        fence(Ordering::SeqCst);
        Ok(())
    }

    /// One M5 page-pool row: the pool's eight descriptor words at its 64-byte slot.
    fn set_m5_uma(&self, slot: u16, words: [u64; 8]) -> Result {
        let object = self.object(self.page_pool)?;
        if super::fw::m5::pool::j813_pools() {
            // The J813's rows are the descriptor's first four words, 0x20 apart.
            const ROW: usize = super::fw::m5::pool::J813_ROW_WORDS * 8;
            let offset = usize::from(slot) * ROW;
            object.pointer(offset, ROW)?;
            for (index, word) in words.into_iter().take(ROW / 8).enumerate() {
                object.dword(offset + index * 8)?.store(word, Ordering::Relaxed);
            }
            fence(Ordering::SeqCst);
            return Ok(());
        }
        let offset = usize::from(slot) * core::mem::size_of::<[u64; 8]>();
        // Check the full row before the first store.
        object.pointer(offset, core::mem::size_of::<[u64; 8]>())?;
        for (index, word) in words.into_iter().enumerate() {
            object.dword(offset + index * 8)?.store(word, Ordering::Relaxed);
        }
        fence(Ordering::SeqCst);
        Ok(())
    }

    /// Whether a stopped session can prove its GPU engines retired, so that its pages may be
    /// freed. M5 has no engine-retirement witness yet.
    pub(super) fn has_engine_retirement_witness(&self) -> bool {
        !self.m5
    }

    /// The statistics record tags the family's firmware emits.
    pub(super) fn statistics_types(&self) -> u64 {
        if self.m5 || self.v26b123 {
            super::fw::m5::STATISTICS_TYPES
        } else {
            u64::from(super::fw::channels::STATISTICS_TYPES)
        }
    }

    /// A scheduler-state release record in the family's opcode.
    pub(super) fn scheduler_release(&self, page_va: u64, id: [u8; 4]) -> super::fw::channels::SchedulerStateRelease {
        let mut record = super::fw::channels::SchedulerStateRelease::new(page_va, id);
        if self.m5 || self.v26b123 {
            record.opcode = super::fw::m5::queue::SCHEDULER_RELEASE_OPCODE;
        }
        record
    }

    /// Whether a control record of `opcode` holds the GPU powered until the firmware drains
    /// it, by the family's rule.
    pub(super) fn control_asserts_gpu_power(&self, opcode: super::fw::channels::DeviceControlOp) -> bool {
        if self.m5 {
            super::fw::m5::power::asserts_gpu_power(opcode as u32)
        } else {
            opcode.asserts_gpu_power()
        }
    }

    pub(super) fn qos(&self) -> Result<&KernelObject> {
        self.object(self.qos)
    }

    pub(super) fn has_compute_scheduler(&self) -> bool {
        self.compute_scheduler.is_some()
    }

    /// Only the reserved singleton builder may install a scheduler. Retain it before building
    /// the first descriptor graph so later construction failure does not allocate it again.
    pub(super) fn install_compute_scheduler(&mut self, scheduler: ComputeScheduler) -> Result {
        if self.compute_scheduler.is_some() {
            return Err(EBUSY);
        }
        self.compute_scheduler = Some(scheduler);
        Ok(())
    }

    pub(super) fn has_compute_shared(&self) -> bool {
        self.compute_shared.is_some()
    }

    /// Whether this firmware's InitData has the objects the device-wide compute aperture and
    /// scheduler serve: the boot free list's control and state. An M5 build has none, whatever
    /// its compute program.
    pub(super) fn hosts_compute_aperture(&self) -> bool {
        self.boot_control.is_some() && self.boot_state.is_some()
    }

    /// Install the pool in `prepared` once while holding the device mutex, taking it only once
    /// the install succeeded: a failed install leaves it prepared. A competing preparer may
    /// have installed its own first; the redundant one then stays in `prepared`.
    pub(super) fn install_compute_shared(&mut self, prepared: &mut Option<ComputeShared>) -> Result {
        if self.compute_shared.is_some() {
            return Ok(());
        }
        if prepared.is_none() {
            return Err(EIO);
        }
        self.publish_compute_shared()?;
        self.compute_shared = prepared.take();
        Ok(())
    }

    /// After a rebuild: the compute backing and scheduler kept from before, published again.
    fn republish_compute(&mut self) -> Result {
        if self.compute_shared.is_some() {
            self.publish_compute_shared()?;
        }
        if let Some(scheduler) = self.compute_scheduler.as_mut() {
            scheduler.object.bytes_mut().fill(0);
            scheduler.object.initialize::<super::fw::context::Scheduler>(0, |state| {
                state.init();
                Ok(())
            })?;
            fence(Ordering::SeqCst);
        }
        Ok(())
    }

    fn publish_compute_shared(&mut self) -> Result {
        let boot_control = self.boot_control.ok_or(ENODEV)?;
        let boot_state = self.boot_state.ok_or(ENODEV)?;
        let state_va = self.object(boot_state)?.gpu_va();
        let mut control = abi::FreeListControl::new(&abi::FreeListArgs {
            buffer_slot: u32::MAX,
            class: abi::FreeListClass::Two,
            page_list_va: low::COMPUTE_POOL_PAGE_LIST,
            run_list_va: low::COMPUTE_POOL_RUN_LIST,
            blocks: COMPUTE_CONTROL_BLOCKS,
            state_va,
        });
        control.run_cursor = COMPUTE_CONTROL_CURSOR;
        self.object_mut(boot_control)?.bytes_mut().fill(0);
        self.object_mut(boot_control)?.write(0, control)?;
        self.object_mut(boot_state)?.bytes_mut().fill(0);
        fence(Ordering::SeqCst);
        Ok(())
    }

    /// Whether `vm` was readied for the installed compute pool. M5 has no shared
    /// pool: its compute queues need only their own pools, so every VM is ready.
    pub(super) fn compute_vm_cached(&self, vm: &mmu::Vm) -> bool {
        self.m5
            || self
                .compute_shared
                .as_ref()
                .is_some_and(|shared| vm.compute_pool_mappings_match(shared.id))
    }

    /// Readies `vm` for the installed compute pool. Nothing of the pool is mapped into it, and
    /// neither are the completion rings: the host retires every client's compute work on the
    /// rings' records, so no client may write them. The firmware fills them through its own
    /// aliases; on the A18 Pro every compute command still retired on its record.
    pub(super) fn cache_compute_vm(&self, vm: &mmu::Vm) -> Result {
        let shared = self.compute_shared.as_ref().ok_or(EIO)?;
        if vm.compute_pool_mappings_match(shared.id) {
            return Ok(());
        }
        vm.clear_compute_pool_mappings();
        vm.install_compute_pool_mappings(shared.id, KVec::new())
    }

    /// The descriptor-table views remain immutable for the firmware session.
    pub(super) fn validate_descriptor_views(&self) -> Result {
        let values = [
            low::PB_DESCRIPTORS,
            self.object(self.pb)?.gpu_va(),
            low::PAGE_POOL_DESCRIPTORS,
            self.object(self.page_pool)?.gpu_va(),
        ];
        let base = self.main_config_offset(Role::Primary)
            + core::mem::offset_of!(abi::MainConfig, pb_descriptors_low_va);
        let bundle = self.object(self.bundle)?;
        let mut changed = false;
        for (index, value) in values.into_iter().enumerate() {
            changed |= bundle.dword(base + index * 8)?.load(Ordering::Relaxed) != value;
        }
        fence(Ordering::SeqCst);
        if changed {
            Err(EIO)
        } else {
            Ok(())
        }
    }

    pub(super) fn activate_compute(&self) -> Result {
        self.validate_descriptor_views()?;
        if self.compute_active.get() {
            return Ok(());
        }
        let scheduler = self.compute_scheduler.as_ref().ok_or(EIO)?.object.gpu_va();
        let object = self.object(self.compute_global.ok_or(ENODEV)?)?;
        let state = object
            .pointer(0, core::mem::size_of::<abi::ComputeGlobalState>())?
            .cast::<abi::ComputeGlobalState>();
        // SAFETY: The complete typed view is in the retained page-aligned object. InitData is
        // not Sync and its caller holds the sole publication mutex. Each named field is
        // naturally aligned and written individually; no reference aliases firmware state.
        unsafe {
            core::ptr::addr_of_mut!((*state).unk_0).write_volatile(0xff);
            core::ptr::addr_of_mut!((*state).unk_8).write_volatile(0xff);
            core::ptr::addr_of_mut!((*state).unk_10).write_volatile(0x0f01);
            core::ptr::addr_of_mut!((*state).unk_18).write_volatile(0x0f01);
            core::ptr::addr_of_mut!((*state).unk_408).write_volatile(2);
            core::ptr::addr_of_mut!((*state).unk_40c).write_volatile(2);
            core::ptr::addr_of_mut!((*state).unk_604).write_volatile(4);
            core::ptr::addr_of_mut!((*state).scheduler_va).write_volatile(scheduler);
            core::ptr::addr_of_mut!((*state).unk_c04).write_volatile(0x1000);
            core::ptr::addr_of_mut!((*state).unk_e00).write_volatile(7);
            core::ptr::addr_of_mut!((*state).unk_e08).write_volatile(0x0000_0001_0e22_618a);
            core::ptr::addr_of_mut!((*state).unk_e20).write_volatile(4);
            core::ptr::addr_of_mut!((*state).unk_e28).write_volatile(4);
        }
        self.compute_active.set(true);
        Ok(())
    }

    /// The domain outer-ring waiters sleep on: unposted claims returned, or firmware
    /// consumption seen by `poll_outer_progress`. Register only after dropping the device
    /// mutex; a successful claim allocates no waiter fence. ENODEV off M5.
    pub(crate) fn outer_available(&self) -> Result<Arc<super::availability::Availability>> {
        Ok(self.outer_credits.as_ref().ok_or(ENODEV)?.available())
    }

    /// M5 TA, fragment and compute share the compute outer ring per priority.
    /// The caller must hold `Port::m5_outer`; the physical queue claim prevents
    /// reassignment while this credit lives.
    pub(crate) fn reserve_outer(&self, priority: u8, count: u32) -> Result<OuterClaim> {
        if !self.m5 { return Err(EINVAL); }
        let cursors = self.work_cursors(priority, super::fw::queue::DataMaster::Compute)?;
        self.outer_credits.as_ref().ok_or(EIO)?.reserve(priority, count, cursors)
    }

    /// Hold the device mutex for this scope, including its Drop, and serialize entry
    /// and Drop under `Port::m5_outer` via `Port::outer_scope`. The result borrows
    /// only the claim, allowing the caller to publish through Firmware.
    pub(crate) fn outer_scope<'a>(&self, claim: &'a mut OuterClaim) -> Result<OuterScope<'a>> {
        self.outer_credits.as_ref().ok_or(EINVAL)?.scope(claim)
    }

    pub(crate) fn outer_waiting(&self) -> bool {
        self.outer_credits.as_ref().is_some_and(|credits| credits.waiting())
    }

    /// Return a notification for off-lock dispatch only on consumer progress.
    /// Call while actual outer waiters exist; firmware may consume a config
    /// without generating a GPU completion IRQ, so those waiters need polling.
    pub(crate) fn poll_outer_progress(&self) -> Result<Option<Arc<super::availability::Availability>>> {
        let Some(credits) = self.outer_credits.as_ref().filter(|credits| credits.waiting()) else {
            return Ok(None);
        };
        let mut progressed = false;
        for priority in 0..4 {
            progressed |= credits.progressed(priority,
                self.work_cursors(priority, super::fw::queue::DataMaster::Compute)?)?;
        }
        Ok(progressed.then(|| credits.available()))
    }

    fn outer_capacity(&self, priority: u8, cursors: [u32; 3]) -> Result<u32> {
        match &self.outer_credits {
            Some(credits) => credits.capacity(priority, cursors),
            None => outer_credit::free(cursors),
        }
    }

    /// The sole host publisher holds the device mutex through the following
    /// inner and outer publication. Firmware consumers can only free capacity;
    /// neither this check nor waiting for room reserves or limits other queues.
    /// `priority` selects the engine's ring of that priority class. On M5, tiling,
    /// fragment and compute share the compute ring, whose unclaimed credits this checks.
    pub(super) fn work_ready(
        &self,
        priority: u8,
        engine: super::fw::queue::DataMaster,
    ) -> Result<bool> {
        use super::fw::queue::DataMaster;
        if self.m5 {
            let needed = if engine == DataMaster::Compute { 1 } else { 2 };
            return Ok(self.outer_capacity(priority,
                self.work_cursors(priority, DataMaster::Compute)?)? >= needed);
        }
        let [consumer, consumer_b, producer] = self.work_cursors(priority, engine)?;
        let next = (producer + 1) % super::fw::channels::WORK_RING_SLOTS;
        Ok(next != consumer && next != consumer_b)
    }

    /// M5 compute: the shared ring's cursors when it has room for one record, as
    /// [`Self::work_ready`] judges it. The same critical section may publish against them
    /// ([`Self::publish_work_at`]): the firmware's consumers only advance, and the producer
    /// is the device mutex holder's.
    pub(super) fn m5_compute_room(&self, priority: u8) -> Result<Option<[u32; 3]>> {
        use super::fw::queue::DataMaster;
        if !self.m5 {
            return Err(EINVAL);
        }
        let cursors = self.work_cursors(priority, DataMaster::Compute)?;
        Ok((self.outer_capacity(priority, cursors)? >= 1).then_some(cursors))
    }

    /// M5 render: the shared ring's cursors when it has room for a pair, as
    /// [`Self::work_ready`] judges it, for the pair's publication in the same hold
    /// ([`Self::m5_work_pair`]).
    pub(super) fn m5_render_room(&self, priority: u8) -> Result<Option<[u32; 3]>> {
        use super::fw::queue::DataMaster;
        if !self.m5 {
            return Err(EINVAL);
        }
        let cursors = self.work_cursors(priority, DataMaster::Compute)?;
        Ok((self.outer_capacity(priority, cursors)? >= 2).then_some(cursors))
    }

    /// `cursors`: an M5 compute room check's sample ([`Self::m5_compute_room`]), else read here.
    fn work_publication<'a>(
        &'a self,
        priority: u8,
        record: &'a super::fw::channels::WorkSlot,
        cursors: Option<[u32; 3]>,
    ) -> Result<WorkPublication<'a>> {
        use super::fw::{channels, queue::DataMaster};
        let engine = match record.data_master {
            0 => DataMaster::Tiling,
            1 => DataMaster::Fragment,
            // M5 compute is a shared-ring submission on the compute ring, published here
            // under the device mutex; the classic compute path reserves through the port.
            2 if self.m5 => DataMaster::Compute,
            _ => return Err(EINVAL),
        };
        let channel = channels::work_ring_index(priority, engine).ok_or(EINVAL)?;
        let [consumer, consumer_b, producer] = match cursors {
            Some(cursors) if self.m5 && engine == DataMaster::Compute => cursors,
            Some(_) => return Err(EINVAL),
            None => self.work_cursors(priority, engine)?,
        };
        if self.m5 && engine == DataMaster::Compute
            && self.outer_capacity(priority, [consumer, consumer_b, producer])? < 1 {
            return Err(EBUSY);
        }
        let next = (producer + 1) % channels::WORK_RING_SLOTS;
        if next == consumer || next == consumer_b {
            return Err(EINVAL);
        }
        let destination = self.object(self.bundle)?.pointer(
            self.work_ring_offset(channel) + producer as usize * core::mem::size_of_val(record),
            core::mem::size_of_val(record),
        )?;
        let producer = self.object(self.cluster)?.word(
            self.state_offset(Role::Primary)
                + abi::work_state_offset(channel)
                + abi::ChannelState::PRODUCER,
        )?;
        let published = if self.m5 && engine == DataMaster::Compute {
            self.outer_credits.as_ref().map(|credits| credits.counter(priority)).transpose()?
        } else { None };
        Ok(WorkPublication {
            published,
            record,
            destination,
            producer,
            next,
        })
    }

    /// The host producer of the shared M5 ring alone (the last of [`Self::work_cursors`]).
    pub(super) fn work_producer(&self, priority: u8) -> Result<u32> {
        use super::fw::{channels, queue::DataMaster};
        let channel = channels::work_ring_index(priority, DataMaster::Compute).ok_or(EINVAL)?;
        let producer = self
            .object(self.cluster)?
            .word(self.state_offset(Role::Primary) + abi::work_state_offset(channel)
                + abi::ChannelState::PRODUCER)?
            .load(Ordering::Relaxed);
        if producer >= channels::WORK_RING_SLOTS {
            return Err(EINVAL);
        }
        Ok(producer)
    }

    /// Two firmware consumers and the host producer, sampled in that order.
    pub(super) fn work_cursors(
        &self,
        priority: u8,
        engine: super::fw::queue::DataMaster,
    ) -> Result<[u32; 3]> {
        use super::fw::channels;
        let channel = channels::work_ring_index(priority, engine).ok_or(EINVAL)?;
        let base = self.state_offset(Role::Primary) + abi::work_state_offset(channel);
        let state = self.object(self.cluster)?;
        let mut values = [0; 3];
        for (value, offset) in values.iter_mut().zip([
            abi::ChannelState::CONSUMER,
            abi::ChannelState::UNK_10,
            abi::ChannelState::PRODUCER,
        ]) {
            *value = state.word(base + offset)?.load(Ordering::Relaxed);
        }
        if values
            .iter()
            .any(|&value| value >= channels::WORK_RING_SLOTS)
        {
            return Err(EINVAL);
        }
        Ok(values)
    }

    /// Publishes an M5 compute record on the shared compute ring under the device mutex,
    /// against the cursors of a room check made earlier under the same
    /// hold of the device mutex ([`Self::m5_compute_room`]), or a fresh read for None.
    pub(super) fn publish_work_at(
        &self,
        priority: u8,
        record: &super::fw::channels::WorkSlot,
        cursors: Option<[u32; 3]>,
    ) -> Result<u32> {
        Ok(self.work_publication(priority, record, cursors)?.commit())
    }

    /// Reserve both common-ring slots before touching either host port. The
    /// returned views retain the graph borrow until the pair is published.
    /// `cursors`: a room check's sample from the same hold ([`Self::m5_render_room`]),
    /// else read here.
    pub(super) fn m5_work_pair(
        &self,
        priority: u8,
        fragment: &super::fw::channels::WorkSlot,
        tiling: &super::fw::channels::WorkSlot,
        cursors: Option<[u32; 3]>,
    ) -> Result<work_pair::Publication<'_>> {
        use super::fw::{channels, queue::DataMaster};
        if !self.m5
            || !matches!(fragment.data_master, 1 | 2)
            || !matches!(tiling.data_master, 0 | 2)
        {
            return Err(EINVAL);
        }
        let cursors = match cursors {
            Some(cursors) => cursors,
            None => self.work_cursors(priority, DataMaster::Compute)?,
        };
        if self.outer_capacity(priority, cursors)? < 2 { return Err(EBUSY); }
        let window = work_pair::Window::new(cursors)?;
        let channel = channels::work_ring_index(priority, DataMaster::Compute).ok_or(EINVAL)?;
        let bundle = self.object(self.bundle)?;
        let destinations = [window.start, window.next[0]].map(|index| {
            bundle.pointer(self.work_ring_offset(channel)
                + index as usize * size_of::<channels::WorkSlot>(), size_of::<channels::WorkSlot>())
        });
        let [fragment_destination, tiling_destination] = destinations;
        let destinations = [fragment_destination?, tiling_destination?];
        let producer = self.object(self.cluster)?.word(self.state_offset(Role::Primary)
            + abi::work_state_offset(channel) + abi::ChannelState::PRODUCER)?;
        let copy = |slot: &channels::WorkSlot| channels::WorkSlot::new(
            DataMaster::Compute, slot.queue_va, slot.qid, slot.items_end, slot.first != 0,
        );
        let records = [copy(fragment)?, copy(tiling)?];
        // SAFETY: Complete, distinct slots were checked in the retained bundle;
        // the device's single publisher holds its mutex across this borrow.
        let published = self.outer_credits.as_ref().map(|credits| credits.counter(priority)).transpose()?;
        Ok(unsafe { work_pair::Publication::new(records, destinations, producer, window, published) })
    }

    /// Validate both destinations before exposing fragment, then tiling. The accounting token
    /// is committed after copying fragment; late tiling state is published before its slot.
    /// Deferred pairs retain both slot bodies without exposing either producer.
    pub(super) fn publish_work_pair(
        &self,
        priority: u8,
        fragment: &super::fw::channels::WorkSlot,
        tiling: &super::fw::channels::WorkSlot,
        deferred: bool,
        commit_accounting: impl FnOnce() -> Result,
        publish_late_tiling: impl FnOnce(),
    ) -> Result<[u32; 2]> {
        use super::fw::queue::DataMaster;
        if fragment.data_master != DataMaster::Fragment as u32
            || tiling.data_master != DataMaster::Tiling as u32
        {
            return Err(EINVAL);
        }
        if self.m5 {
            let pair = self.m5_work_pair(priority, fragment, tiling, None)?;
            pair.prepare();
            commit_accounting()?;
            publish_late_tiling();
            return Ok(if deferred { pair.next() } else { pair.publish() });
        }
        let fragment = self.work_publication(priority, fragment, None)?;
        let tiling = self.work_publication(priority, tiling, None)?;
        fragment.copy_record();
        commit_accounting()?;
        fence(Ordering::SeqCst);
        if !deferred {
            fragment.producer.store(fragment.next, Ordering::Relaxed);
        }
        publish_late_tiling();
        tiling.copy_record();
        fence(Ordering::SeqCst);
        if !deferred {
            tiling.producer.store(tiling.next, Ordering::Relaxed);
        }
        fence(Ordering::SeqCst);
        Ok([fragment.next, tiling.next])
    }

    fn retained_work_publication<'a>(
        &'a self,
        priority: u8,
        record: &'a super::fw::channels::WorkSlot,
        next: u32,
    ) -> Result<WorkPublication<'a>> {
        use super::fw::{channels, queue::DataMaster};
        let engine = match record.data_master {
            0 => DataMaster::Tiling,
            1 => DataMaster::Fragment,
            _ => return Err(EINVAL),
        };
        let channel = channels::work_ring_index(priority, engine).ok_or(EINVAL)?;
        let producer = self.object(self.cluster)?.word(
            self.state_offset(Role::Primary)
                + abi::work_state_offset(channel)
                + abi::ChannelState::PRODUCER,
        )?;
        let current = producer.load(Ordering::Relaxed);
        if current >= channels::WORK_RING_SLOTS || next != (current + 1) % channels::WORK_RING_SLOTS
        {
            return Err(EBUSY);
        }
        let destination = self.object(self.bundle)?.pointer(
            self.work_ring_offset(channel) + current as usize * core::mem::size_of_val(record),
            core::mem::size_of_val(record),
        )?;
        Ok(WorkPublication {
            published: None,
            record,
            destination,
            producer,
            next,
        })
    }

    /// Release a retained pair after its control transaction. Revalidate the original producer
    /// witnesses before either copy; both bodies precede the fragment and tiling publications.
    /// `cursors`: M5, as for [`Self::m5_work_pair`].
    pub(super) fn publish_retained_work_pair(
        &self,
        priority: u8,
        fragment: &super::fw::channels::WorkSlot,
        tiling: &super::fw::channels::WorkSlot,
        next: [u32; 2],
        cursors: Option<[u32; 3]>,
    ) -> Result {
        use super::fw::queue::DataMaster;
        if self.m5 {
            let pair = self.m5_work_pair(priority, fragment, tiling, cursors)?;
            if pair.next() != next { return Err(EBUSY); }
            pair.publish();
            return Ok(());
        }
        if fragment.data_master != DataMaster::Fragment as u32
            || tiling.data_master != DataMaster::Tiling as u32
        {
            return Err(EINVAL);
        }
        let fragment = self.retained_work_publication(priority, fragment, next[0])?;
        let tiling = self.retained_work_publication(priority, tiling, next[1])?;
        fragment.copy_record();
        tiling.copy_record();
        fence(Ordering::SeqCst);
        fragment.producer.store(fragment.next, Ordering::Relaxed);
        fence(Ordering::SeqCst);
        tiling.producer.store(tiling.next, Ordering::Relaxed);
        fence(Ordering::SeqCst);
        Ok(())
    }

    /// Raw views of the memory publishers share without the device mutex: every work ring,
    /// the completion stamps, the QoS table and the recovery state word. They stay valid for
    /// this session.
    pub(super) fn port_views(&self, mailbox: *const super::Mailbox) -> Result<super::port::Views> {
        use super::fw::{
            channels,
            queue::{DataMaster, Policy},
        };
        let ring_of = |priority: u8, engine: DataMaster| -> Result<super::port::RingView> {
            let channel = channels::work_ring_index(priority, engine).ok_or(EINVAL)?;
            let base = self.state_offset(Role::Primary) + abi::work_state_offset(channel);
            let state = self.object(self.cluster)?;
            let word =
                |offset: usize| -> Result<*const AtomicU32> { Ok(state.word(base + offset)?) };
            Ok(super::port::RingView {
                slots: self.object(self.bundle)?.pointer(
                    self.work_ring_offset(channel),
                    channels::WORK_RING_SLOTS as usize * core::mem::size_of::<channels::WorkSlot>(),
                )?,
                consumers: [
                    word(abi::ChannelState::CONSUMER)?,
                    word(abi::ChannelState::UNK_10)?,
                ],
                producer: word(abi::ChannelState::PRODUCER)?,
            })
        };
        let rings =
            |engine: DataMaster| -> Result<[super::port::RingView; Policy::PRIORITIES as usize]> {
                let mut views = [ring_of(0, engine)?; Policy::PRIORITIES as usize];
                for (priority, view) in views.iter_mut().enumerate().skip(1) {
                    *view = ring_of(priority as u8, engine)?;
                }
                Ok(views)
            };
        Ok(super::port::Views {
            compute: rings(DataMaster::Compute)?,
            tiling: rings(DataMaster::Tiling)?,
            fragment: rings(DataMaster::Fragment)?,
            stamps: self.object(self.stamps[0])?.word(0)?,
            qos: self
                .qos()?
                .pointer(0, core::mem::size_of::<super::fw::qos::Qos>())?,
            // The word recovery_state() reads: the status block moves with the firmware build.
            recovery: self.object(self.cluster)?.word(self.recovery_state_offset())?,
            mailbox,
            m5_credits: self.outer_credits.clone(),
            m5_history: self.m5_history_view()?,
        })
    }

    /// Snapshot the shared compute completion ring once per service transaction. The queue
    /// scanner latches exact identities; firmware retains sole ownership of these slots.
    /// Folds the compute completion records the firmware appended since `start`, in ring
    /// order. `seen` holds every slot's control word as of the previous pass over it: the
    /// first slot still holding it is where the firmware writes next, and the pass ends there
    /// instead of reading the rest of the ring. A pass also ends once `record` has found every
    /// request, or at a requested record whose payload is still being written, which the next
    /// pass reads again. Returns the slot the next pass starts at.
    pub(super) fn fold_compute_completions(
        &self,
        start: usize,
        seen: &mut [u64],
        mut record: impl FnMut(ComputeCompletion<'_>) -> Result<CompletionFold>,
    ) -> Result<usize> {
        let object = self.object(self.completion_rings[0].ok_or(EINVAL)?)?;
        if seen.len() != COMPUTE_COMPLETION_SLOTS {
            return Err(EINVAL);
        }
        fence(Ordering::Acquire);
        let completion = |slot: usize| ComputeCompletion {
            object,
            offset: slot * 0x40,
        };
        super::queue::compute::retirement::walk_completions(
            start,
            seen,
            |slot| completion(slot).read(0),
            |slot| record(completion(slot)),
        )
    }

    /// Folds every slot of the compute completion ring and records its control word in
    /// `seen`. For a pass that stopped before a record the firmware must already have
    /// written. Returns the slot after the newest record (latest end timestamp), where the
    /// firmware writes next.
    pub(super) fn resync_compute_completions(
        &self,
        seen: &mut [u64],
        mut record: impl FnMut(ComputeCompletion<'_>) -> Result,
    ) -> Result<usize> {
        let object = self.object(self.completion_rings[0].ok_or(EINVAL)?)?;
        if seen.len() != COMPUTE_COMPLETION_SLOTS {
            return Err(EINVAL);
        }
        fence(Ordering::Acquire);
        let mut newest = None;
        for (slot, seen_control) in seen.iter_mut().enumerate() {
            let completion = ComputeCompletion {
                object,
                offset: slot * 0x40,
            };
            let control = completion.read(0)?;
            *seen_control = control;
            if control != 0 {
                let end = completion.read(5)? & COMPLETION_TIME_MASK;
                if newest.is_none_or(|(_, latest)| end > latest) {
                    newest = Some((slot, end));
                }
            }
            record(completion)?;
        }
        Ok(newest.map_or(0, |(slot, _)| (slot + 1) % COMPUTE_COMPLETION_SLOTS))
    }

    fn object(&self, index: usize) -> Result<&KernelObject> {
        self.objects.get(index).ok_or(EINVAL)
    }



    fn object_mut(&mut self, index: usize) -> Result<&mut KernelObject> {
        self.objects.get_mut(index).ok_or(EINVAL)
    }

    fn add(&mut self, object: KernelObject) -> Result<usize> {
        let index = self.objects.len();
        self.objects.push(object, GFP_KERNEL)?;
        Ok(index)
    }

    fn alias(&mut self, index: usize, vm: &mmu::Vm, va: u64, prot: mmu::Prot) -> Result {
        let alias = self.object_mut(index)?.map_alias(vm, va, prot)?;
        self.aliases.push(alias, GFP_KERNEL)?;
        Ok(())
    }

    /// [`Self::alias`] for a build step, which takes the earlier build's alias on a rebuild.
    fn alias_in_build(
        &mut self,
        env: &BuildEnv<'_>,
        index: usize,
        vm: &mmu::Vm,
        va: u64,
        prot: mmu::Prot,
    ) -> Result {
        let alias = match env.reused_alias(|a| a.iova() == va)? {
            Some(alias) => alias,
            None => self.object_mut(index)?.map_alias(vm, va, prot)?,
        };
        self.aliases.push(alias, GFP_KERNEL)?;
        Ok(())
    }

    /// Constructs the graph after the firmware has published the high-root entries.
    #[expect(
        clippy::too_many_arguments,
        reason = "The firmware graph builder keeps its independent input objects explicit."
    )]
    pub(super) fn build(
        &mut self,
        dev: &AsahiDrmDevice,
        cfg: &Config,
        uat: &mmu::Uat,
        render: &mmu::Vm,
        metrics: &KernelObject,
        clusters: u32,
        active_cores: u32,
        variant: &super::fw::Variant,
    ) -> Result {
        self.pm_metrics_va = cfg.pm_metrics()?.va;
        self.v26b123 = variant.v26b123;
        self.recovery_slot_keys = cfg.recovery_slot_keys;
        let range = uat.geometry().kernel_range();
        let env = BuildEnv {
            dev,
            vm: uat.kernel_vm(),
            lower: uat.kernel_lower_vm(),
            render,
            base: range.start,
            dynamic: t8140::dynamic::upper(range.clone()),
            clusters,
            reuse: core::cell::RefCell::new(core::mem::replace(&mut self.reuse, Reuse::new())),
        };
        let rebuild = env.reuse.borrow().active;
        self.build_graph(&env, dev, cfg, metrics, active_cores, variant)?;
        let left = env.reuse.into_inner();
        if !left.objects.is_empty() || !left.aliases.is_empty() {
            return Err(EINVAL);
        }
        if rebuild {
            self.republish_compute()?;
        }
        Ok(())
    }

    fn build_graph(
        &mut self,
        env: &BuildEnv<'_>,
        dev: &AsahiDrmDevice,
        cfg: &Config,
        metrics: &KernelObject,
        active_cores: u32,
        variant: &super::fw::Variant,
    ) -> Result {
        let clusters = env.clusters;
        if variant.graph == super::fw::variant::InitGraph::V25G83 {
            return self.build_25g83(env, cfg, metrics, active_cores, variant);
        }
        (self.active_effort, self.coarse_base_opp) =
            active_effort(&Self::opps(dev, cfg.opps, clusters)?, cfg.perf()?)?;
        self.map_register_windows(env, cfg.windows)?;
        let tables = self.build_descriptor_tables(env, abi::private::SIZE)?;
        self.build_render_free_lists(env)?;
        let first_block = self.build_render_pool(env)?;
        self.build_compute_pools(env, first_block)?;
        let bundle = self.build_bundle(env, cfg, metrics)?;
        self.initialize_firmware_objects(env, cfg, &tables, &bundle)
    }

    fn map_register_windows(
        &mut self,
        env: &BuildEnv<'_>,
        windows: &[abi::RegisterWindow],
    ) -> Result {
        for window in windows {
            for instance in 0..window.instances {
                let (phys, va, size) = window.mapping(instance).ok_or(EINVAL)?;
                if let Some(alias) = env.reused_alias(|a| a.iova() == va)? {
                    self.aliases.push(alias, GFP_KERNEL)?;
                    continue;
                }
                self.aliases.push(
                    env.vm.map_io(
                        env.dev.as_ref().as_ref(),
                        va,
                        phys.try_into()?,
                        size.try_into()?,
                        mmu::PROT_FW_MMIO_RW,
                    ).inspect_err(|e| {
                        dev_err!(env.dev.as_ref(), "G17 MMIO map {:#x} failed: {:?}\n", va, e)
                    })?,
                    GFP_KERNEL,
                )?;
            }
        }
        Ok(())
    }

    /// The private cluster, zero page and the three descriptor tables with their low aliases.
    fn build_descriptor_tables(
        &mut self,
        env: &BuildEnv<'_>,
        cluster_size: usize,
    ) -> Result<DescriptorTables> {
        use mmu::{
            PROT_FW_PRIV_RW as FP, PROT_FW_SHARED_RW as FS, PROT_GPU_FW_SHARED_RW as GFS,
            PROT_GPU_SHARED_RW as GS,
        };
        use CpuMap::{WriteBack as WB, WriteCombined as WC};
        self.cluster = self.add(env.fixed(high::PRIVATE_CLUSTER, cluster_size, FS, WC)?)?;
        self.compute_global = Some(self.add(env.fixed(high::ZERO_PAGE, mmu::UAT_PGSZ, FP, WC)?)?);
        let pb = self.add(env.fixed(high::PB_DESCRIPTORS, mmu::UAT_PGSZ, FS, WC)?)?;
        self.object_mut(pb)?
            .initialize::<abi::PbDescriptorTable>(0, |table| {
                table.init();
                Ok(())
            })?;
        let page_pool =
            self.add(env.fixed(high::PAGE_POOL_DESCRIPTORS, mmu::UAT_PGSZ, FS, WC)?)?;
        self.object_mut(page_pool)?
            .initialize::<abi::PagePoolDescriptorTable>(0, |table| {
                table.init(low::RENDER_PAGE_LIST, low::COMPUTE_POOL_PAGE_LIST);
                Ok(())
            })?;
        self.pb = pb;
        self.page_pool = page_pool;
        self.alias_in_build(env, pb, env.lower, low::PB_DESCRIPTORS, GS)?;
        self.alias_in_build(env, page_pool, env.lower, low::PAGE_POOL_DESCRIPTORS, GS)?;
        let index = self.add(env.fixed(high::INDEX, INDEX_SIZE, GFS, WB)?)?;
        self.object_mut(index)?
            .initialize::<abi::IndexTable>(0, |table| {
                table.init();
                Ok(())
            })?;
        self.alias_in_build(env, index, env.lower, low::INDEX, GFS)?;
        let fwctl = self.add(env.fixed(high::FWCTL, abi::FWCTL_SIZE, FS, WB)?)?;
        Ok(DescriptorTables {
            pb,
            page_pool,
            fwctl,
        })
    }

    /// Render and boot free-list controls, descriptor pages and the two queue contexts.
    ///
    /// All of them sit in the upper half, which every execution context includes, and only the
    /// firmware reads and writes them: they are firmware-only. The descriptor pages hold the
    /// completion stamps the host takes as proof that a render's cache maintenance finished,
    /// and the boot free list's control becomes the device-wide compute pool's.
    fn build_render_free_lists(&mut self, env: &BuildEnv<'_>) -> Result {
        use mmu::{PROT_FW_PRIV_RW as FP, PROT_FW_SHARED_RW as FS};
        use CpuMap::WriteCombined as WC;
        for (offset, state, class, initial) in [
            (
                high::RENDER_FREE_LIST,
                high::RENDER_FREE_LIST_STATE,
                abi::FreeListClass::One,
                abi::FreeListState::RENDER,
            ),
            (
                high::BOOT_FREE_LIST,
                high::BOOT_FREE_LIST_STATE,
                abi::FreeListClass::Two,
                abi::FreeListState::BOOT,
            ),
        ] {
            let control = self.add(env.fixed(offset, mmu::UAT_PGSZ, FP, WC)?)?;
            self.object_mut(control)?.write(
                0,
                abi::FreeListControl::new(&abi::FreeListArgs {
                    buffer_slot: 0,
                    class,
                    page_list_va: low::RENDER_PAGE_LIST,
                    run_list_va: low::RENDER_RUN_LIST,
                    blocks: low::RENDER_BLOCKS_INITIAL,
                    state_va: env.base + state,
                }),
            )?;
            let state = self.add(env.fixed(state, mmu::UAT_PGSZ, FS, WC)?)?;
            self.object_mut(state)?.write(0, initial)?;
            if class == abi::FreeListClass::Two {
                self.boot_control = Some(control);
                self.boot_state = Some(state);
            }
        }
        self.stamps[0] = self.add(env.fixed_kept(
            high::DESCRIPTOR_PAGE_A, mmu::UAT_PGSZ, FS, WC)?)?;
        self.stamps[1] = self.add(env.fixed_kept(
            high::DESCRIPTOR_PAGE_B, mmu::UAT_PGSZ, FP, WC)?)?;
        self.add(env.fixed(high::TA_CONTEXT, CONTEXT_SIZE, FS, WC)?)?;
        self.add(env.fixed(high::FRAGMENT_CONTEXT, CONTEXT_SIZE, FS, WC)?)?;
        Ok(())
    }

    /// Render page list, run list and blocks aliased into the render-global root; returns
    /// the index of the first block.
    fn build_render_pool(&mut self, env: &BuildEnv<'_>) -> Result<usize> {
        use mmu::PROT_GPU_SHARED_RW as GS;
        use CpuMap::WriteBack as WB;
        let pages = self.add(env.backing(low::RENDER_PAGE_LIST_SIZE, WB)?)?;
        self.object_mut(pages)?
            .initialize::<[u64; low::RENDER_PAGE_LIST_SIZE / 8]>(0, |list| {
                abi::fill_page_list(
                    list,
                    (0..low::RENDER_BLOCKS_INITIAL as usize).map(low::render_block),
                )
            })?;
        let runs = self.add(env.backing(low::RENDER_RUN_LIST_SIZE, WB)?)?;
        let first_block = self.objects.len();
        for _ in 0..low::RENDER_BLOCKS_ALLOCATED {
            self.add(env.backing(abi::FREE_LIST_BLOCK_SIZE, WB)?)?;
        }
        self.render_pages = Some(pages);
        self.render_runs = Some(runs);
        self.render_blocks = first_block..self.objects.len();
        self.alias_in_build(env, pages, env.render, low::RENDER_PAGE_LIST, GS)?;
        self.alias_in_build(env, runs, env.render, low::RENDER_RUN_LIST, GS)?;
        for block in 0..low::RENDER_BLOCKS_MAPPED {
            self.alias_in_build(
                env,
                first_block + block,
                env.render,
                low::render_block(block),
                GS,
            )?;
        }
        Ok(first_block)
    }

    /// Compute free-list controls and states, zero blocks, run list and the compute page
    /// list inside the render blocks.
    ///
    /// The controls and states sit in the upper half, which every execution context includes,
    /// and only the firmware reads and writes them: they are firmware-only, as the render free
    /// list's are.
    fn build_compute_pools(&mut self, env: &BuildEnv<'_>, first_block: usize) -> Result {
        use mmu::{PROT_FW_SHARED_RW as FS, PROT_GPU_FW_SHARED_RW as GFS};
        use CpuMap::{WriteBack as WB, WriteCombined as WC};
        let compute = self.add(env.fixed(high::COMPUTE_FREE_LIST, mmu::UAT_PGSZ, FS, WC)?)?;
        self.object_mut(compute)?.write(
            0,
            abi::FreeListControl::new(&abi::FreeListArgs {
                buffer_slot: 0,
                class: abi::FreeListClass::One,
                page_list_va: low::COMPUTE_PAGE_LIST,
                run_list_va: low::COMPUTE_RUN_LIST,
                blocks: low::COMPUTE_BLOCKS,
                state_va: env.base + high::COMPUTE_FREE_LIST_STATE,
            }),
        )?;
        let compute_state = self.add(env.backing(mmu::UAT_PGSZ, WB)?)?;
        self.object_mut(compute_state)?
            .write(0, abi::FreeListState::COMPUTE)?;
        let compute_runs =
            self.add(env.lower_at(low::COMPUTE_RUN_LIST, mmu::UAT_PGSZ, GFS, WC)?)?;
        self.object_mut(compute_runs)?
            .initialize::<[abi::FreeListRunSlot; mmu::UAT_PGSZ / 0x40]>(0, |list| {
                abi::fill_run_list(list, low::COMPUTE_FREE_LIST_BLOCKS)
            })?;
        let ready =
            self.add(env.fixed(high::COMPUTE_READY_FREE_LIST, mmu::UAT_PGSZ, FS, WC)?)?;
        self.object_mut(ready)?.write(
            0,
            abi::FreeListControl::new(&abi::FreeListArgs {
                buffer_slot: 1,
                class: abi::FreeListClass::One,
                page_list_va: low::COMPUTE_POOL_PAGE_LIST,
                run_list_va: low::COMPUTE_POOL_RUN_LIST,
                blocks: low::COMPUTE_READY_BLOCKS,
                state_va: env.base + high::COMPUTE_READY_FREE_LIST_STATE,
            }),
        )?;
        for state in [high::COMPUTE_READY_FREE_LIST_STATE, high::COMPUTE_STATE] {
            let obj = self.add(env.fixed(state, mmu::UAT_PGSZ, FS, WC)?)?;
            self.object_mut(obj)?
                .write(0, abi::FreeListState::COMPUTE)?;
        }
        self.object_mut(first_block + low::COMPUTE_PAGE_LIST_BLOCK)?
            .initialize::<[u64; abi::FREE_LIST_BLOCK_SIZE / 8]>(0, |list| {
                abi::fill_page_list(list, low::COMPUTE_FREE_LIST_BLOCKS)
            })?;
        fence(Ordering::SeqCst);
        Ok(())
    }

    /// The bundle with its zero page and completion rings, the QoS table, the metrics alias,
    /// the roots and regions A and C.
    fn build_bundle(
        &mut self,
        env: &BuildEnv<'_>,
        cfg: &Config,
        metrics: &KernelObject,
    ) -> Result<BundleObjects> {
        use mmu::{
            PROT_FW_PRIV_RW as FP, PROT_FW_SHARED_RW as FS, PROT_GPU_FW_SHARED_RW as GFS,
            PROT_GPU_SHARED_RW as GS,
        };
        use CpuMap::{WriteBack as WB, WriteCombined as WC};
        self.bundle = self.add(env.fixed(high::BUNDLE, abi::bundle::SIZE, FP, WC)?)?;
        let zero = self.add(env.fixed(
            high::BUNDLE + abi::bundle::ZERO_PAGE as u64,
            mmu::UAT_PGSZ,
            GFS,
            WC,
        )?)?;
        let mut completion_rings = [abi::CompletionRing {
            low_va: 0,
            high_va: 0,
        }; 2];
        for (slot, completion_ring) in completion_rings.iter_mut().enumerate() {
            let offset = high::BUNDLE + abi::bundle::COMPLETION_RINGS[slot] as u64;
            let ring = self.add(env.fixed(offset, abi::COMPLETION_RING_SIZE, FP, WB)?)?;
            self.completion_rings[slot] = Some(ring);
            self.alias_in_build(env, ring, env.lower, low::COMPLETION_RINGS[slot], GS)?;
            *completion_ring = abi::CompletionRing {
                low_va: low::COMPLETION_RINGS[slot],
                high_va: env.base + offset,
            };
        }
        let qos = self.add(env.dynamic(abi::QOS_SIZE, mmu::UAT_PGSZ as u64, FS, WC)?)?;
        self.qos = qos;
        fence(Ordering::SeqCst);
        let metrics_alias = match env.reused_alias(|a| env.dynamic.contains(&a.iova()))? {
            Some(alias) => alias,
            None => metrics.alias_in(
                env.vm,
                env.dynamic.clone(),
                cfg.pm_metrics()?.size as u64,
                GFS,
            )?,
        };
        self.metrics_fw_va = metrics_alias.iova();
        self.aliases.push(metrics_alias, GFP_KERNEL)?;
        fence(Ordering::SeqCst);
        self.roots = self.add(env.dynamic(
            abi::ROOTS_SIZE,
            abi::SECONDARY_ROOT_OFFSET as u64,
            mmu::PROT_FW_SHARED_RO,
            WB,
        )?)?;
        let region_a = self.add(env.dynamic(
            REGION_A_SIZE,
            mmu::UAT_PGSZ as u64,
            mmu::PROT_FW_SHARED_RO,
            WB,
        )?)?;
        self.region_c = self.add(env.dynamic(REGION_C_SIZE, mmu::UAT_PGSZ as u64, FS, WB)?)?;
        Ok(BundleObjects {
            zero,
            completion_rings,
            region_a,
            qos,
        })
    }

    /// Writes every firmware object the host builds from constants and addresses, then the
    /// opening control-ring state for both roles.
    fn initialize_firmware_objects(
        &mut self,
        env: &BuildEnv<'_>,
        cfg: &Config,
        tables: &DescriptorTables,
        bundle: &BundleObjects,
    ) -> Result {
        let base = env.base;
        let opps = Self::opps(env.dev, cfg.opps, env.clusters)?;
        let hw_args = abi::HwDataArgs {
            chip_id: cfg.chip_id,
            windows: cfg.windows,
            reserved_slots: cfg.reserved_slots,
            opps: &opps,
            perf: cfg.perf()?,
            completion_rings: bundle.completion_rings,
            qos_va: self.object(bundle.qos)?.gpu_va(),
        };
        self.object_mut(self.bundle)?
            .initialize::<abi::HwData>(abi::bundle::HW_DATA, |hw| hw.init(&hw_args))?;
        self.object_mut(self.region_c)?
            .initialize::<abi::RegionC>(0, |region| {
                region.init(cfg.region_c()?);
                Ok(())
            })?;
        self.object_mut(self.cluster)?
            .write(abi::private::PRIMARY_STATUS_A, abi::StatusBlock::new())?;
        self.object_mut(self.cluster)?
            .write(abi::private::SECONDARY_STATUS_A, abi::StatusBlock::new())?;
        let fwctl_va = self.object(tables.fwctl)?.gpu_va();
        self.object_mut(self.cluster)?
            .initialize::<abi::PrimaryStatusB>(abi::private::STATUS_B, |status| {
                status.init(fwctl_va);
                Ok(())
            })?;
        self.object_mut(self.cluster)?
            .initialize::<abi::SecondaryConfig>(
                abi::private::SECONDARY_STATE + abi::private::STATUS_B,
                |config| {
                    config.init();
                    Ok(())
                },
            )?;
        self.object_mut(self.bundle)?
            .initialize::<abi::PowerConfig>(abi::bundle::POWER_CONFIG, |power| {
                power.init();
                Ok(())
            })?;
        let secondary_status = base
            + high::PRIVATE_CLUSTER
            + (abi::private::SECONDARY_STATE + abi::private::SECONDARY_STATUS) as u64;
        self.object_mut(self.bundle)?
            .initialize::<abi::HwDataAux>(abi::bundle::AUX, |aux| {
                aux.init(secondary_status);
                Ok(())
            })?;
        self.object_mut(self.bundle)?
            .initialize::<abi::PowerConfigHead>(abi::bundle::POWER_CONFIG_COPY, |power| {
                power.init();
                Ok(())
            })?;
        let views = abi::PrimaryViews {
            zero_page_va: self.object(bundle.zero)?.gpu_va(),
            pb_descriptors_va: self.object(tables.pb)?.gpu_va(),
            page_pool_descriptors_va: self.object(tables.page_pool)?.gpu_va(),
        };
        for role in [Role::Primary, Role::Secondary] {
            let slot = role as usize;
            let main_offset = abi::bundle::MAIN_CONFIG[slot];
            let main_va = base + high::BUNDLE + main_offset as u64;
            let state_va = base + high::PRIVATE_CLUSTER + self.state_offset(role) as u64;
            let status_va = base + high::PRIVATE_CLUSTER + self.status_offset(role) as u64;
            let args = abi::MainConfigArgs {
                bundle_va: base + high::BUNDLE,
                main_config_va: main_va,
                state_grid_va: state_va,
                status_a_va: status_va,
                pb_descriptors_low_va: low::PB_DESCRIPTORS,
                page_pool_descriptors_low_va: low::PAGE_POOL_DESCRIPTORS,
            };
            self.object_mut(self.bundle)?
                .initialize::<abi::MainConfig>(main_offset, |main| {
                    match role {
                        Role::Primary => main.init_primary(&args, &views),
                        Role::Secondary => main.init_secondary(&args),
                    };
                    Ok(())
                })?;
            let abi_role = match role {
                Role::Primary => abi::Role::Primary,
                Role::Secondary => abi::Role::Secondary,
            };
            self.object_mut(self.bundle)?.write(
                main_offset + abi::MainConfig::CONTROL_RING,
                abi::OpeningRecord::new(abi_role),
            )?;
            let root = abi::RootArgs {
                region_a_va: self.object(bundle.region_a)?.gpu_va(),
                region_c_va: self.object(self.region_c)?.gpu_va(),
                main_config_va: main_va,
                status_a_va: status_va,
                ias: cfg.uat_ias,
                oas: cfg.uat_oas,
            };
            match role {
                Role::Primary => self.object_mut(self.roots)?.write(
                    0,
                    abi::Root::primary(&root, state_va + abi::private::STATUS_B as u64),
                )?,
                Role::Secondary => self.object_mut(self.roots)?.write(
                    abi::SECONDARY_ROOT_OFFSET,
                    abi::SecondaryRoot::new(
                        &root,
                        base + high::PRIVATE_CLUSTER
                            + (abi::private::STATUS_B + abi::PrimaryStatusB::POWER_STATE) as u64,
                        state_va + abi::private::STATUS_B as u64,
                    ),
                )?,
            }
        }
        for role in [Role::Primary, Role::Secondary] {
            for (offset, value) in [
                (0, 0),
                (0x10, 0),
                (abi::ChannelState::PRODUCER, abi::OPENING_PRODUCER),
            ] {
                self.object(self.cluster)?
                    .word(self.state_offset(role) + abi::CONTROL_STATE_OFFSET + offset)?
                    .store(value, Ordering::Relaxed);
            }
        }
        fence(Ordering::SeqCst);
        Ok(())
    }

    /// Retained fixed aliases for an ordinary client VM. The final block of the render-global
    /// pool overlaps completion mappings in a client root and is deliberately not installed.
    pub(super) fn user_aliases(
        &mut self,
        vm: &mmu::Vm,
        metrics: &KernelObject,
    ) -> Result<KVec<mmu::KernelMapping>> {
        let mut mappings = KVec::with_capacity(24, GFP_KERNEL)?;
        mappings.push(
            self.object_mut(self.render_pages.ok_or(EINVAL)?)?.map_alias(
                vm,
                low::RENDER_PAGE_LIST,
                mmu::PROT_GPU_SHARED_RW,
            )?,
            GFP_KERNEL,
        )?;
        mappings.push(
            self.object_mut(self.render_runs.ok_or(EINVAL)?)?.map_alias(
                vm,
                low::RENDER_RUN_LIST,
                mmu::PROT_GPU_SHARED_RW,
            )?,
            GFP_KERNEL,
        )?;
        for (block, index) in self.render_blocks.clone().take(21).enumerate() {
            mappings.push(
                self.object_mut(index)?.map_alias(
                    vm,
                    low::render_block(block),
                    mmu::PROT_GPU_SHARED_RW,
                )?,
                GFP_KERNEL,
            )?;
        }
        mappings.push(
            metrics.map_alias(vm, self.pm_metrics_va, mmu::PROT_GPU_FW_SHARED_RW)?,
            GFP_KERNEL,
        )?;
        Ok(mappings)
    }

    pub(super) fn is_m5(&self) -> bool {
        self.m5
    }

    pub(super) fn uses_base_for_light_work(&self) -> bool {
        !self.m5 && self.coarse_base_opp
    }

    /// The effort value the firmware is given for a requested `effort`. The firmware takes the
    /// effort as a floor for its performance state, as a fraction of the top state's frequency
    /// (16.16); without one, its own controller raises the state for work that queues up behind
    /// the running command and otherwise lets it fall to the base state.
    ///
    /// M5 publishes none while paced work streams, and publishes the full effort while either a
    /// host thread waits for submitted work (`waited`), waits on a pure-compute syncobj
    /// (`compute_waited`, which `sync_scope.c` notes separately from `ExportFence::waited`), or a
    /// client has kept the GPU running without going idle for longer than the effort hold
    /// (`bound`, [`super::power::BusyRuns`]): pipelined compute and render loops that keep the GPU
    /// continuously busy without blocking on an unsignalled fence, or submit-and-wait compute
    /// loops using scoped syncobj waits, would otherwise fall to the base performance state.
    ///
    /// The other G17 SoCs publish the full effort while `bound` or while a host thread is waiting
    /// on a pure-compute submission (`compute_waited`): a submit-and-wait loop queues nothing
    /// behind its command, so the firmware alone keeps it at the bottom state however busy the GPU
    /// is, and a compute burst resuming after a CPU gap longer than the 2 ms firmware idle-off
    /// delay would otherwise run at [`active_effort`] for 16 ms before `BusyRuns::bound` fires.
    /// Other work streams with the lowest effort that keeps it above the base performance state
    /// ([`active_effort`]), leaving the rest to the firmware: work that the firmware let fall to
    /// the base state stalled the GPU under concurrent load (a firmware recovery with no fault),
    /// and a full effort on every submission held the top state whatever the load. A generic
    /// render waiter doesn't tell paced work from a submit-and-wait loop, because paced work has
    /// one too (the compositor, or the next frame's fence); pure-compute waiters exclude paced
    /// render compositors.
    ///
    /// A large jump from the base OPP can hold the GPU at a much higher clock
    /// for light compositing. Let firmware choose the frequency for this work
    /// while keeping the requested effort for bound work and compute waiters.
    pub(super) fn submission_effort(
        &self,
        effort: u32,
        waited: bool,
        bound: bool,
        compute_waited: bool,
    ) -> u32 {
        if self.m5 {
            return if waited || bound || compute_waited { effort } else { 0 };
        }
        if bound || compute_waited {
            effort
        } else if self.uses_base_for_light_work() {
            0
        } else {
            effort.min(self.active_effort)
        }
    }

    /// Writes the effort input in firmware order, then cleans its cache line to coherency.
    pub(super) fn publish_effort(&self, effort: u32) -> Result {
        let region = self.object(self.region_c)?;
        let (effort_offset, override_offset) = if self.m5 {
            (super::fw::m5::power::EFFORT, super::fw::m5::power::EFFORT_OVERRIDE)
        } else {
            (
                abi::RegionC::EFFORT + self.region_c_shift,
                abi::RegionC::UNK_E8 + self.region_c_shift,
            )
        };
        let override_word = region.word(override_offset)?;
        let effort_word = region.word(effort_offset)?;
        let line = region.pointer(effort_offset, 4)?;
        override_word.store(0, Ordering::Relaxed);
        effort_word.store(effort, Ordering::Relaxed);
        // SAFETY: line points into the retained kernel mapping; cleaning this host-owned cache
        // line and the following system barrier publish the two naturally aligned stores.
        unsafe {
            core::arch::asm!("dc cvac, {line}", "dsb sy", line = in(reg) line,
            options(nostack, preserves_flags))
        };
        Ok(())
    }

    pub(super) fn effort(&self) -> Result<u32> {
        Ok(self
            .object(self.region_c)?
            .word(if self.m5 {
                super::fw::m5::power::EFFORT
            } else {
                abi::RegionC::EFFORT + self.region_c_shift
            })?
            .load(Ordering::Relaxed))
    }

    /// The GPU's operating points: `count` of them, each with one voltage cell for the whole
    /// GPU or one per cluster.
    pub(super) fn opps(
        dev: &AsahiDrmDevice,
        count: usize,
        clusters: u32,
    ) -> Result<KVec<abi::Opp>> {
        let opps = Self::opp_table(dev, c_str!("operating-points-v2"))?;
        if opps.len() != count {
            return Err(EINVAL);
        }
        let cells = opps.first().map_or(0, |opp| opp.cells);
        if cells != 1 && u32::try_from(cells) != Ok(clusters) {
            dev_err!(
                dev.as_ref(),
                "GPU operating points have {} voltage cells, expected 1 or {}\n",
                cells,
                clusters
            );
            return Err(EINVAL);
        }
        Ok(opps)
    }

    /// The operating points of the table that the GPU node's property `name` names; all have
    /// the same number of voltage cells.
    fn opp_table(dev: &AsahiDrmDevice, name: &kernel::str::CStr) -> Result<KVec<abi::Opp>> {
        let node = dev.as_ref().as_ref().of_node().ok_or(EIO)?;
        let table = node.parse_phandle(name, 0).ok_or(EIO)?;
        let mut opps = KVec::new();
        for opp in table.children() {
            // One cell for the whole GPU, or one per cluster.
            let cells: KVec<u32> = opp.get_property(c_str!("opp-microvolt"))?;
            if cells.is_empty() || cells.len() > abi::OPP_CELLS {
                return Err(EINVAL);
            }
            let mut volt_uv = [0; abi::OPP_CELLS];
            volt_uv[..cells.len()].copy_from_slice(&cells);
            opps.push(
                abi::Opp {
                    freq_hz: opp.get_property(c_str!("opp-hz"))?,
                    volt_uv,
                    cells: cells.len(),
                },
                GFP_KERNEL,
            )?;
        }
        if opps.iter().any(|opp| opp.cells != opps[0].cells) {
            return Err(EINVAL);
        }
        Ok(opps)
    }

    fn main_config_offset(&self, role: Role) -> usize {
        if self.m5 { self.graph.shared.main_config[role as usize] }
        else { abi::bundle::MAIN_CONFIG[role as usize] }
    }

    fn work_ring_offset(&self, channel: usize) -> usize {
        if self.m5 { self.graph.work_ring_offsets[channel] }
        else { abi::work_ring_offset(channel) }
    }

    fn state_offset(&self, role: Role) -> usize {
        if self.m5 { return self.graph.state_grids[role as usize]; }
        match role {
            Role::Primary => abi::private::PRIMARY_STATE,
            Role::Secondary => abi::private::SECONDARY_STATE,
        }
    }

    fn status_offset(&self, role: Role) -> usize {
        if self.m5 { return self.graph.private.roles[role as usize].status_a; }
        match role {
            Role::Primary => self.status_a,
            Role::Secondary => abi::private::SECONDARY_STATUS_A,
        }
    }

    /// Recheck the host-authored event pointer pair after a bounded number of drains.
    /// The device mutex serializes the cache and all event consumption.
    pub(super) fn validate_event_ring(&self, role: Role) -> Result {
        let status = self.object(self.cluster)?.gpu_va() + self.status_offset(role) as u64;
        let expected = (
            status + abi::status::EVENT_STATE,
            status + abi::status::EVENT_RING,
        );
        let cache = &self.event_ring_checked[role as usize];
        let checked = cache.get();
        if checked.2 != 0 && (checked.0, checked.1) == expected {
            cache.set((checked.0, checked.1, checked.2 - 1));
            return Ok(());
        }
        let offset = self.main_config_offset(role)
            + core::mem::offset_of!(abi::MainConfig, channels)
            + abi::EVENT_CHANNEL * size_of::<abi::ChannelEntry>();
        let bundle = self.object(self.bundle)?;
        let actual = (
            bundle.dword(offset)?.load(Ordering::Relaxed),
            bundle
                .dword(offset + size_of::<u64>())?
                .load(Ordering::Relaxed),
        );
        if actual != expected {
            cache.set((0, 0, 0));
            return Err(EINVAL);
        }
        cache.set((actual.0, actual.1, EVENT_RING_RECHECK));
        Ok(())
    }

    /// Whether a firmware that acknowledges in status A accepted the graph (`+0x14` = 1).
    pub(super) fn init_accepted(&self) -> Result<bool> {
        Ok(self
            .status_word(Role::Primary, 0x14)?
            .load(Ordering::Acquire)
            == 1)
    }

    pub(super) fn status_word(&self, role: Role, offset: usize) -> Result<&AtomicU32> {
        self.object(self.cluster)?
            .word(self.status_offset(role).checked_add(offset).ok_or(EINVAL)?)
    }

    pub(super) fn status_read_words<const N: usize>(
        &self,
        role: Role,
        offset: usize,
    ) -> Result<[u32; N]> {
        self.object(self.cluster)?
            .read_words(self.status_offset(role).checked_add(offset).ok_or(EINVAL)?)
    }

    pub(super) fn control_counters(&self) -> Result<[u32; 3]> {
        let state = self.object(self.cluster)?;
        let mut counters = [0; 3];
        fence(Ordering::Acquire);
        for (counter, offset) in counters.iter_mut().zip([
            abi::ChannelState::CONSUMER,
            abi::ChannelState::UNK_10,
            abi::ChannelState::PRODUCER,
        ]) {
            *counter = state
                .word(self.state_offset(Role::Primary) + abi::CONTROL_STATE_OFFSET + offset)?
                .load(Ordering::Relaxed);
        }
        Ok(counters)
    }

    pub(super) fn control_consumer(&self) -> Result<&AtomicU32> {
        self.object(self.cluster)?
            .word(self.state_offset(Role::Primary) + abi::CONTROL_STATE_OFFSET + abi::ChannelState::CONSUMER)
    }

    pub(super) fn control_producer(&self) -> Result<&AtomicU32> {
        self.object(self.cluster)?
            .word(self.state_offset(Role::Primary) + abi::CONTROL_STATE_OFFSET + abi::ChannelState::PRODUCER)
    }

    /// Publishes a control record under the device lock. All checked views are acquired before
    /// the first write; record and packed power tally precede the aligned producer store.
    pub(super) fn publish_control(
        &self,
        slot: u32,
        record: &[u8; 64],
        asserts_power: bool,
        next: u32,
    ) -> Result {
        let ring_base = if self.m5 {
            self.graph.shared.control_ring[0]
        } else { self.main_config_offset(Role::Primary) + abi::MainConfig::CONTROL_RING };
        let offset = ring_base + (slot as usize).checked_mul(record.len()).ok_or(EINVAL)?;
        let ring = self.object(self.bundle)?.pointer(offset, record.len())?;
        let power = self
            .object(self.region_c)?
            .pointer(if self.m5 {
                self.graph.power_assert_tally
            } else {
                abi::RegionC::POWER_ASSERT_TALLY + self.region_c_shift
            }, 4)?;
        let producer = self.control_producer()?;
        // SAFETY: The checked pointers remain valid for the lifetime of this non-Sync owner.
        // Firmware only reads records after the producer store and the device mutex serializes
        // host publishers. The unaligned power word uses the interface's four-byte copy access.
        unsafe {
            core::ptr::copy_nonoverlapping(record.as_ptr(), ring, record.len());
            if asserts_power {
                let mut tally = [0u8; 4];
                core::ptr::copy_nonoverlapping(power, tally.as_mut_ptr(), 4);
                let value = u32::from_le_bytes(tally).wrapping_add(1).to_le_bytes();
                core::ptr::copy_nonoverlapping(value.as_ptr(), power, 4);
            }
        }
        fence(Ordering::SeqCst);
        producer.store(next, Ordering::Relaxed);
        fence(Ordering::SeqCst);
        Ok(())
    }

    pub(super) fn root_va(&self, role: Role) -> Result<u64> {
        Ok(self.object(self.roots)?.gpu_va() + role as u64 * abi::SECONDARY_ROOT_OFFSET as u64)
    }

    pub(super) fn opening_retired(&self, role: Role) -> Result<bool> {
        for offset in [0, 0x10, abi::ChannelState::PRODUCER] {
            if self
                .object(self.cluster)?
                .word(self.state_offset(role) + abi::CONTROL_STATE_OFFSET + offset)?
                .load(Ordering::SeqCst)
                != abi::OPENING_PRODUCER
            {
                return Ok(false);
            }
        }
        Ok(true)
    }
}

impl InitData {
    /// The M5 firmware's progress word ([`super::fw::m5::initdata::M5_PROGRESS`]); ENODEV on
    /// other firmware.
    pub(super) fn m5_progress(&self) -> Result<u32> {
        use super::fw::m5::initdata as m;
        if !self.m5 {
            return Err(ENODEV);
        }
        fence(Ordering::Acquire);
        Ok(self
            .object(self.cluster)?
            .word(self.graph.private.status_b + m::M5_PROGRESS)?
            .load(Ordering::Relaxed))
    }

    fn recovery_state_offset(&self) -> usize {
        if self.m5 {
            self.graph.private.status_b
                + super::fw::m5::initdata::M5_RECOVERY_STATE
        } else { self.status_b + abi::PrimaryStatusB::RECOVERY_STATE }
    }

    /// Validate the serialized view before reading its retained host mapping.
    fn recovery_view_words<const N: usize>(&self, view: usize, offset: usize) -> Result<[u32; N]> {
        let bundle = self.object(self.bundle)?;
        let extent = if self.m5 {
            *self.graph.bundle_view_extents.get(view).ok_or(EINVAL)?
        } else {
            *abi::recovery::VIEW_EXTENTS.get(view).ok_or(EINVAL)?
        };
        // Separately allocated views live at offset 0 of their own object.
        let (object, base) = match self.views {
            Some(views) => (self.object(*views.get(view).ok_or(EINVAL)?)?, 0),
            None if self.m5 => (
                bundle,
                *self.graph.bundle_view_offsets.get(view).ok_or(EINVAL)?,
            ),
            None => (bundle, *abi::bundle::VIEWS.get(view).ok_or(EINVAL)?),
        };
        let end = offset
            .checked_add(N.checked_mul(size_of::<u32>()).ok_or(EOVERFLOW)?)
            .ok_or(EOVERFLOW)?;
        if end > extent {
            return Err(EINVAL);
        }
        let pointer_at = self.main_config_offset(Role::Primary)
            + core::mem::offset_of!(abi::MainConfig, view_va) + view * size_of::<u64>();
        fence(Ordering::Acquire);
        let pointer = bundle.read_words::<2>(pointer_at)?;
        let actual = u64::from(pointer[0]) | u64::from(pointer[1]) << 32;
        if actual != object.gpu_va().checked_add(base as u64).ok_or(EOVERFLOW)? {
            return Err(EINVAL);
        }
        object.read_words(base + offset)
    }
}

impl InitData {
    /// The M5 firmware's recovery record, read in recovery state 1 like the slot mask.
    fn m5_recovery_record(&self) -> Result<super::recovery::Record> {
        use super::fw::m5::initdata as m5;
        let base = self.graph.private.status_b;
        let object = self.object(self.cluster)?;
        let word = |offset: usize| -> Result<u32> {
            Ok(object.word(base + offset)?.load(Ordering::Relaxed))
        };
        fence(Ordering::Acquire);
        Ok(super::recovery::Record {
            reason: word(m5::M5_RECOVERY_REASON)?,
            slots_walked: word(m5::M5_RECOVERY_SLOTS_WALKED)?,
            slot_word: word(m5::M5_RECOVERY_SLOT_WORD)?,
            detail: object.dword(base + m5::M5_RECOVERY_DETAIL)?.load(Ordering::Relaxed),
        })
    }
}

impl super::recovery::Memory for InitData {
    fn is_m5(&self) -> bool {
        self.m5
    }
    fn fault_sources(&self) -> Result<super::recovery::Sources> {
        let mask_offset = if self.m5 {
            self.graph.private.status_b
                + super::fw::m5::initdata::M5_RECOVERY_SLOT_MASK
        } else {
            self.status_b + abi::PrimaryStatusB::RECOVERY_SLOT_MASK
        };
        let mask = self
            .object(self.cluster)?
            .dword(mask_offset)?
            .load(Ordering::Relaxed);
        // M5's slot-identity storage is not available through this mapping.
        // Keep firmware's explicit blame when attribution evidence is missing,
        // while still allowing the recovery handshake to complete. Its firmware's
        // recovery record names the cause in the log only: it does not steer
        // blame, since the M5 reasons are not yet proven to mean what G17P's do.
        if self.m5 {
            let mut sources = super::recovery::Sources::sample(mask as u32, |_| None);
            sources.record = self.m5_recovery_record().ok();
            return Ok(sources);
        }
        let mut sources = super::recovery::Sources::sample(mask as u32, |slot| {
            // Progress is independently available even when this firmware's key
            // address is unknown. Zero keeps ownership unknown and cannot override
            // firmware blame, but preserves the progress evidence for diagnostics.
            let key = super::recovery::slot_key(slot, self.recovery_slot_keys).unwrap_or(0);
            let monitor = self
                .recovery_view_words::<6>(
                    abi::recovery::PROGRESS_VIEW,
                    abi::recovery::PROGRESS_START + slot * abi::recovery::PROGRESS_STRIDE,
                )
                .ok()
                .map(|words| words[0])?;
            Some((key, monitor))
        });
        sources.reason = self
            .recovery_view_words::<1>(abi::recovery::REPORT_VIEW, abi::recovery::REASON)
            .ok()
            .map(|words| words[0]);
        Ok(sources)
    }

    fn recovery_state(&self) -> Result<u32> {
        fence(Ordering::Acquire);
        Ok(self
            .object(self.cluster)?
            .word(self.recovery_state_offset())?
            .load(Ordering::Relaxed))
    }

    fn host_recovery(&self) -> Result<u32> {
        Ok(self
            .object(self.cluster)?
            .word(if self.m5 {
                self.graph.private.status_b
                    + super::fw::m5::initdata::M5_HOST_RECOVERY
            } else {
                self.status_b + abi::PrimaryStatusB::HOST_RECOVERY
            })?
            .load(Ordering::Relaxed))
    }

    fn transition(&self, expected: u32, next: u32) -> Result {
        // A restarted firmware may lay its submission history out anew.
        self.history_geometry.set(None);
        let state = self
            .object(self.cluster)?
            .word(self.recovery_state_offset())?;
        fence(Ordering::Acquire);
        if state.load(Ordering::Relaxed) != expected {
            return Err(EBUSY);
        }
        fence(Ordering::SeqCst);
        state.store(next, Ordering::Relaxed);
        fence(Ordering::SeqCst);
        Ok(())
    }

    fn clear_timestamps(&self) -> Result {
        // The per-QID timestamp table is view 4; separately allocated views live at offset 0 of
        // their own object.
        let (table, offset) = match self.views {
            Some(views) => (self.object(*views.get(4).ok_or(EINVAL)?)?, 0),
            None if self.m5 => (
                self.object(self.bundle)?,
                self.graph.bundle_view_offsets[4],
            ),
            None => (self.object(self.bundle)?, abi::bundle::VIEWS[4]),
        };
        // Validate the complete table before publishing its first live word.
        const ENTRIES: usize = 128;
        const STRIDE: usize = 0x10;
        table.pointer(offset, ENTRIES * STRIDE)?;
        for qid in 0..ENTRIES {
            table
                .word(offset + qid * STRIDE)?
                .store(0, Ordering::Relaxed);
            table
                .dword(offset + qid * STRIDE + 8)?
                .store(0, Ordering::Relaxed);
        }
        fence(Ordering::SeqCst);
        Ok(())
    }

    fn entry(&self, index: usize) -> Result<(u32, u32)> {
        if index >= super::recovery::RECOVERY_RECORDS {
            return Err(EINVAL);
        }
        let cluster = self.object(self.cluster)?;
        let base = if self.m5 {
            self.graph.private.status_b
                + super::fw::m5::initdata::M5_RECOVERY_INFO
        } else {
            self.status_b + abi::PrimaryStatusB::RECOVERY_INFO
        };
        let offset = base + index * core::mem::size_of::<abi::RecoveryInfoEntry>();
        fence(Ordering::Acquire);
        let flags = cluster
            .word(offset + core::mem::offset_of!(abi::RecoveryInfoEntry, flags))?
            .load(Ordering::Relaxed);
        let stamp = cluster
            .word(offset + core::mem::offset_of!(abi::RecoveryInfoEntry, stamp))?
            .load(Ordering::Relaxed);
        Ok((flags, stamp))
    }

    fn wait_tick(&self) {
        kernel::time::delay::fsleep(kernel::time::Delta::from_millis(1));
    }
}

/// M5 thermal governor inputs and the host power budget it publishes.
impl InitData {
    /// M5 only: the live host GPU power budget word of Region C.
    pub(super) fn m5_power_budget(&self) -> Result<u32> {
        if !self.m5 { return Err(EINVAL); }
        Ok(self.object(self.region_c)?.word(super::thermal::REGION_C_POWER_BUDGET)?.load(Ordering::Relaxed))
    }

    /// M5 only: the GPU's current power draw in mW, as the firmware's power controller reports it
    /// (integer word of the shared power-policy block).
    pub(super) fn m5_gpu_power_mw(&self) -> Result<u32> {
        // The power word's place is the M5 Pro build's.
        if !self.m5 || self.graph.is_common26() { return Err(EINVAL); }
        Ok(self.object(self.bundle)?
            .word(self.graph.shared.policy + super::thermal::POLICY_GPU_POWER)?
            .load(Ordering::Relaxed))
    }

    /// M5 only: whether the firmware's emergency clamp is active, from its primary performance
    /// limiter in the shared power-policy block.
    pub(super) fn m5_firmware_clamped(&self) -> Result<bool> {
        if !self.m5 { return Err(EINVAL); }
        let block = self.object(self.bundle)?;
        let base = self.graph.shared.policy;
        let mask = block.word(base + super::thermal::POLICY_LIMITER_MASK)?.load(Ordering::Relaxed);
        let limit = block.word(base + super::thermal::POLICY_LIMITER_LIMIT)?.load(Ordering::Relaxed);
        Ok(super::thermal::is_emergency_clamp(mask, limit))
    }

    /// M5 only: publishes the host GPU power budget like the effort input.
    pub(super) fn publish_m5_power_budget(&self, budget_mw: u32) -> Result {
        if !self.m5 { return Err(EINVAL); }
        let region = self.object(self.region_c)?;
        let offset = super::thermal::REGION_C_POWER_BUDGET;
        let word = region.word(offset)?;
        let line = region.pointer(offset, 4)?;
        word.store(budget_mw, Ordering::Relaxed);
        // SAFETY: line points into the retained kernel mapping; cleaning this host-owned cache
        // line and the following system barrier publish the naturally aligned store.
        unsafe {
            core::arch::asm!("dc cvac, {line}", "dsb sy", line = in(reg) line,
            options(nostack, preserves_flags))
        };
        Ok(())
    }
}

/// The lowest effort that keeps work above the base performance state, from the performance
/// table the firmware is given: the frequency of the first state above the base as a fraction
/// of the top state's (16.16, rounded up). The base state is the one the table's B curve gives
/// no relative performance (on T6040 the boot loader's `apple,perf-base-pstate`); the firmware
/// powers the GPU up in it. The second result reports a jump of at least 50%
/// from the base to the next state, as on tables with no intermediate rung
/// between 338 and 618 MHz.
pub(super) fn active_effort(opps: &[abi::Opp], perf: &abi::PerfConfig) -> Result<(u32, bool)> {
    let base = perf.relative_b.iter().skip(1).take_while(|&&value| value == 0).count();
    let frequency = |state: usize| -> Result<u64> {
        let index = usize::from(*perf.states_a.get(state).ok_or(EINVAL)?);
        Ok(opps.get(index).ok_or(EINVAL)?.freq_hz)
    };
    let (active, top) = (frequency(base + 1)?, frequency(perf.states_a.len() - 1)?);
    if active == 0 || active > top {
        return Err(EINVAL);
    }
    let effort = (active * u64::from(super::power::FULL_EFFORT)).div_ceil(top);
    let base_frequency = frequency(base)?;
    let coarse_base_opp = base_frequency != 0
        && active.saturating_sub(base_frequency) >= base_frequency.div_ceil(2);
    Ok((u32::try_from(effort).map_err(|_| EINVAL)?, coarse_base_opp))
}

#[kernel::macros::kunit_tests(asahi_g17_active_effort)]
mod active_effort_tests {
    use super::*;

    fn opp(mhz: u64) -> abi::Opp {
        abi::Opp { freq_hz: mhz * 1_000_000, volt_uv: [0; abi::OPP_CELLS], cells: 1 }
    }

    #[test]
    fn floor_is_the_first_state_above_the_base_as_a_fraction_of_the_top() {
        // A T8140's operating points in performance-state order.
        let opps = [0, 338, 492, 618, 796, 928, 952, 1056, 1053, 1170, 1152, 1278, 1204, 1338,
            1326, 1470].map(opp);
        // State 2 (492 MHz) of 1470 MHz, rounded up: the firmware never picks state 1 for it.
        assert_eq!(active_effort(&opps, &t8140::PERF), Ok((0x55af, false)));
    }

    #[test]
    fn a_large_base_to_active_gap_keeps_light_work_at_base() {
        let opps = [0, 338, 618, 700, 796, 928, 952, 1056, 1053, 1170, 1152, 1278, 1204, 1338,
            1326, 1470].map(opp);
        assert!(active_effort(&opps, &t8140::PERF).unwrap().1);
    }

    #[test]
    fn a_table_without_a_frequency_above_the_base_is_refused() {
        let opps = [0u64; 16].map(opp);
        assert_eq!(active_effort(&opps, &t8140::PERF), Err(EINVAL));
    }
}
