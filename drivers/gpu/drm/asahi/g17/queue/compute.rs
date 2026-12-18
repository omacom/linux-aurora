// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Retained physical compute queues. Logical ownership and command retirement never free an
//! installed graph; the device retains it until both firmware processors have stopped.

pub(crate) mod exit;
mod activation;
mod configuration;
pub(crate) mod reserve;
pub(crate) mod retirement;

use crate::g17::{
    channel::Rings,
    context::Context,
    fw::{
        channels::ControlRecord,
        compute::{ComputeProgram, OperandState, COMPUTE_DESCRIPTOR_SIZE},
        m5::initdata::Board,
        queue::*,
        variant::PointerLayout,
    },
    object::{Allocator, CpuMap, Family, KernelObject, Pool, PooledObject},
};
use crate::mmu;
use core::sync::atomic::{fence, Ordering};
use kernel::{prelude::*, sync::Arc};
use retirement::{Cursors, RECORD_SLOTS};

use crate::g17::now_ns;

/// Descriptor slots per queue. A kick's descriptor is rewritten when the kick `DESCRIPTORS`
/// slots later is published; with `IN_FLIGHT` kicks outstanding at most, that kick has
/// completed by then.
const DESCRIPTORS: usize = crate::hw::t8140::queues::COMPUTE_DEPTH;
// Descriptors and cached records are reused by slot, so both must outlast the in-flight window.
const _: () =
    assert!(retirement::IN_FLIGHT <= DESCRIPTORS && retirement::IN_FLIGHT <= RECORD_SLOTS);
const GRAPH_SIZE: usize = 0x8000;
const CONTEXT_SIZE: usize = 0x20000;
const RECORD_STRIDE: usize = 0x1000;
const NATIVE_WAIT_OFFSET: usize = 0x900;
const NATIVE_WAIT_STRIDE: usize = 0x60;
// A submission can name every physical compute channel. Keep the complete
// wait list inside its own cached slot, including the last retained slot.
const CACHED_RECORD_STRIDE: usize = (NATIVE_WAIT_OFFSET
    + crate::g17::kick::COMPUTE_CHANNELS * NATIVE_WAIT_STRIDE)
    .next_power_of_two();
const CONFIG: usize = 0;
const ANNOUNCE: usize = 0x800;
const PREDECESSOR: usize = 0x400;
const POINTERS: usize = 0x100;
/// Producer/consumer words live on their own page after the graph. The whole
/// graph stays uncached because both the firmware and host write the queue
/// record (on owner rebinds) and item ring.
const CURSORS: usize = GRAPH_SIZE;
const ITEMS: usize = 0x4000;
const STAMP: usize = 0x300;

#[repr(C)]
struct GraphLayout {
    queue: QueueRecord,
    unk_c0: [u8; 0x40],
    pointers: PointerBlock,
    unk_180: [u8; 0x80],
    jobs: JobListHead,
    unk_210: [u8; 0x3df0],
    items: [u64; ITEM_RING_ENTRIES as usize],
    unk_6800: [u8; 0x1800],
}
// SAFETY: The layout contains only integer storage and integer atomics, all valid when zeroed.
unsafe impl Zeroable for GraphLayout {}
static_assert!(core::mem::size_of::<GraphLayout>() == GRAPH_SIZE);
static_assert!(core::mem::offset_of!(GraphLayout, pointers) == POINTERS);
static_assert!(core::mem::offset_of!(GraphLayout, items) == ITEMS);

/// Aliases are destroyed before the logical root they name. Superseded bindings remain owned
/// until the first exact successful publication under their replacement has retired.
/// Backing of a vacated pool and descriptor ring, freed or returned to its owner outside the
/// device mutex. Field order drops each client alias before the storage it names.
pub(crate) struct Vacated {
    _alias: Option<mmu::KernelMapping>,
    pages: Option<crate::g17::freelist::Pages>,
    _descriptors: Option<mmu::KernelMapping>,
    ring: Option<DescriptorRing>,
    /// The ring, when the firmware may still store through it: the caller parks it.
    park: Option<ParkedRing>,
    /// A spare kit freed with the rest.
    _kit: Option<Kit>,
    /// The owner whose backing the pages and ring are, which they go back to while it has
    /// compute commands ([`reserve`]).
    owner: Option<u64>,
    /// The owner's spares, which the pages and ring return to when this is dropped.
    returns: Option<Arc<reserve::Reserve>>,
}

impl Drop for Vacated {
    fn drop(&mut self) {
        let Some(reserve) = self.returns.take() else { return };
        // The pages and ring map at the same client addresses again: their views go first.
        self.drop_aliases();
        reserve.give_back(self.pages.take(), self.ring.take());
    }
}

impl Vacated {
    /// Spare backing to free off the device mutex.
    pub(crate) fn spares(pages: Option<crate::g17::freelist::Pages>, ring: Option<DescriptorRing>,
        kit: Option<Kit>) -> Self {
        Self { _alias: None, pages, _descriptors: None, ring, park: None, _kit: kit, owner: None, returns: None }
    }
    /// A parked ring the firmware is done with, to be dropped off-lock like any vacated backing.
    pub(crate) fn parked(ring: ParkedRing) -> Self {
        Self { _alias: None, pages: None, _descriptors: None, ring: None, park: Some(ring), _kit: None, owner: None,
            returns: None }
    }
    pub(crate) fn take_park(&mut self) -> Option<ParkedRing> {
        self.park.take()
    }
    /// The owner the pages and ring go back to.
    pub(crate) fn returns_to(&self) -> Option<u64> {
        self.owner
    }
    /// Returns the pages and ring to `reserve`, their owner's, when this is dropped.
    pub(crate) fn return_to(&mut self, reserve: Arc<reserve::Reserve>) {
        self.returns = Some(reserve);
    }
    /// Whether dropping this frees pool pages or a ring, rather than returning them to their
    /// owner or freeing only client views.
    pub(crate) fn frees_backing(&self) -> bool {
        self.returns.is_none() && (self.pages.is_some() || self.ring.is_some())
    }
    /// Drops the client views of the backing now.
    pub(crate) fn drop_aliases(&mut self) {
        drop(self._alias.take());
        drop(self._descriptors.take());
    }
}

/// Vacated descriptor rings kept out of the pool at once, at most (`ParkedRing`): 16 MiB.
pub(crate) const MAX_PARKED: usize = 32;

/// The firmware may still store a stamp through a vacated ring: kicks were published into it
/// (`newest`), and the queue's `stamp` does not cover the newest (or cannot be read), or the
/// stamps of the newest kick's work-state node are not due (`stores_due`; None without a node).
///
/// The firmware stores an ioctl's stamps through each kick's own descriptor only once its node
/// drained and no older node of its context is live (`WorkStateLease::stamps_due`), and every
/// descriptor's stamp_va names the queue's one stamp word: a later kick can move the word past an
/// older kick whose store is still to come. Stamps of a context come due in node order.
fn stamp_owed(stamp: Option<u32>, newest: Option<u64>, stores_due: Option<bool>) -> bool {
    newest.is_some_and(|kick| {
        !stamp.is_some_and(|stamp| retirement::stamp_covers(stamp, kick)) || stores_due == Some(false)
    })
}

/// As `stamp_owed`, or kicks were published into the ring while the device holds work retired
/// without its stamps (`withheld`): the firmware flushes the stamps it withheld behind such work
/// only when it drains it, and the kick's own stamp and node may look settled before that
/// (2026-11-24, m4.184 and m4.185: the crash stored a withheld stamp through a vacated ring
/// that the pool had reused zero-filled, 5-16 ms after the vacancy, 60-140 ms after a render
/// watchdog gave up).
fn ring_owed(stamp: Option<u32>, newest: Option<u64>, stores_due: Option<bool>, withheld: bool) -> bool {
    stamp_owed(stamp, newest, stores_due) || (newest.is_some() && withheld)
}

/// Whether a killed compute queue's pool and ring may be recycled and released (`FreeListRelease`).
///
/// On M5 `settle_exit` already waits for the full-queue retirement witness before reaching
/// `Phase::Released`. On Neo (`!m5`), `ContextKill` acknowledgment arrives before the firmware
/// finishes dropping every internal reference to unretired kicks on that pool: releasing the
/// pool immediately while kicks remained owed crashed the firmware (`NULL + 8` on the released
/// pool slot). Recycle only once every kick's stamp and pool counter actually settled, or once
/// a GPU restart has completed after the kill (`recovery_closed && restarted()`, matching
/// `render::Pair::guilty_killed`). `restarted` is evaluated only with `recovery_closed` so the
/// kill's first sighting is recorded at a settled generation.
fn killed_pool_settled(
    m5: bool,
    owed: bool,
    counters_settled: bool,
    recovery_closed: bool,
    restarted: impl FnOnce() -> bool,
) -> bool {
    m5 || (!owed && counters_settled) || (recovery_closed && restarted())
}

/// A vacated descriptor ring the firmware may still store through. It stays mapped and keeps
/// its content (the pool zero-fills an object only when it reuses it) until `releasable`. No
/// VM has a view of it: the owner's client alias went at the vacancy, and the queue rearms a
/// fresh ring for its next owner.
///
/// The late completion of an owed kick runs in the context that published it, so the ring also
/// keeps that context's firmware pages (scheduler page, work storage, execution identity and
/// QoS row), as a parked render pair keeps its scheduler page. The queue gives them up at its
/// next owner's bind, and the newest kick's lease goes once its stamps come due. (On m4.197,
/// 2026-11-27, the firmware's completion path cleaned 0x68 bytes of an unmapped kernel object
/// 24 ms after a ring was parked.) The pages are kernel-only, as the ring is, and go with it.
pub(crate) struct ParkedRing {
    _ring: DescriptorRing,
    _owner: Option<crate::g17::context::FirmwarePages>,
    qid: u8,
    newest_kick: u64,
    work: Option<WorkStateRef>,
}

impl ParkedRing {
    pub(crate) fn qid(&self) -> u8 {
        self.qid
    }
    /// Whether the firmware is done with it, given its QID's queue `stamp` now (None without a
    /// queue for the QID any more: nothing reads that word then, and only the node and the
    /// device decide) and whether the device still holds work retired without its stamps. A
    /// node whose stamps came due is let go: a held node counts as live ahead of every newer node
    /// of its context.
    pub(crate) fn releasable(&mut self, stamp: Option<Option<u32>>, withheld: bool) -> bool {
        let due = self.work.as_ref().map(|work| work.stamps_due().unwrap_or(false));
        if due == Some(true) {
            self.work = None;
        }
        match stamp {
            Some(stamp) => !ring_owed(stamp, Some(self.newest_kick), due, withheld),
            None => due != Some(false) && !withheld,
        }
    }
}

pub(crate) struct Binding {
    _kick_alias: mmu::KernelMapping,
    /// Client alias of the USC pool pages; dropped when the pool is vacated and
    /// recreated when an owner binds a re-armed pool (it pins the backing).
    pool_alias: Option<mmu::KernelMapping>,
    /// Client alias of the descriptor ring; dropped with the ring when the queue
    /// is vacated and recreated when an owner binds a re-armed queue.
    descriptors: Option<mmu::KernelMapping>,
    preempt: mmu::KernelMapping,
    usage: mmu::KernelMapping,
    operand: mmu::KernelMapping,
    _queue_context: Option<mmu::KernelMapping>,
    context: Arc<Context>,
}

/// Descriptor ring of one compute QID with its kernel-VM alias. Built without
/// the device mutex; installed into a vacant graph before an owner binds.
pub(crate) struct DescriptorRing {
    // Drop the GPU alias before the retained storage returns to its pool.
    low: mmu::KernelMapping,
    object: PooledObject,
}

impl DescriptorRing {
    /// Both firmware and host write compute descriptors: the firmware updates
    /// an accounting word near the end of each descriptor (`+0xfac` on M5),
    /// and the host rewrites each slot every 32 kicks. M5 keeps them uncached
    /// against the dirty-line writeback hazard of linux#3170, while retaining
    /// their VA and fence in the pool. G17P maps them firmware-cached, as it
    /// does render descriptors: the host rewrites a slot only after the kick
    /// that last used it retired (at most `DESCRIPTORS` kicks are in flight),
    /// by when that kick's accounting store is in memory. The hardware reads
    /// the same pages through an uncached canonical low alias; the kernel
    /// mapping, in the upper half every execution context includes, is
    /// firmware-only.
    pub(crate) fn new(alloc: &Allocator<'_>, objects: &Arc<Pool>) -> Result<Self> {
        let size = DESCRIPTORS * COMPUTE_DESCRIPTOR_SIZE;
        let object = objects.allocate(
            alloc,
            Family::Descriptor,
            size,
            if alloc.uat.is_m5() { 0 } else { size },
            mmu::PROT_FW_SHARED_RW,
            CpuMap::WriteCombined,
        )?;
        let low = object.alias_in_highest(
            alloc.uat.kernel_lower_vm(),
            alloc.uat.kernel_lower_dynamic_range(),
            mmu::UAT_PGSZ as u64,
            mmu::PROT_GPU_SHARED_RW,
        )?;
        Ok(Self { low, object })
    }

    /// Clears the ring for its owner's next queue, as the pool clears a reused object. The caller
    /// has seen the firmware consume the release of the queue that held it.
    pub(crate) fn clear(&mut self) {
        self.object.bytes_mut().fill(0);
        fence(Ordering::SeqCst);
    }
}

/// Firmware-shared storage of one compute QID, separate from its common kick ring.
/// `ring` is `None` while the queue is vacant (idle, no owner, pool given back).
struct Graph {
    m5: bool,
    ring: Option<DescriptorRing>,
    preempt: KernelObject,
    usage: KernelObject,
    operand: KernelObject,
    support: KernelObject,
    m5_timestamps: Option<Arc<KernelObject>>,
    graph: KernelObject,
    context_low: Option<KernelObject>,
    context_high: Option<KernelObject>,
    /// Announcements, which stay uncached for the firmware.
    records: KernelObject,
    /// Configuration, predecessor and completion-wait records at the same
    /// offsets, which the firmware reads through a cached mapping.
    cached_records: PooledObject,
    record_ends: [Option<u32>; RECORD_SLOTS],
    reclaimed: u32,
    /// Host words of the pointer block in this firmware build.
    pointers: PointerLayout,
    /// Layout of the operand-state buffer for the GPU's cores.
    operand_state: &'static OperandState,
    /// The M5 board, whose part selects the M5 descriptor words.
    board: Option<&'static Board>,
    program: ComputeProgram,
    /// The firmware takes MCache tables in compute kick entries.
    mcache: bool,
    /// Number of MCache ranges written into each non-M5 descriptor slot by its
    /// previous publication, so `write_in_place` clears only shrinking tails.
    mcache_slots: [u8; DESCRIPTORS],
}

/// The firmware-shared objects of one compute QID but its descriptor ring, allocated before a
/// QID is reserved for them. None names an owner yet.
pub(crate) struct GraphObjects {
    preempt: KernelObject,
    usage: KernelObject,
    operand: KernelObject,
    support: KernelObject,
    m5_timestamps: Option<Arc<KernelObject>>,
    graph: KernelObject,
    context_low: Option<KernelObject>,
    context_high: Option<KernelObject>,
    records: KernelObject,
    cached_records: PooledObject,
}

impl GraphObjects {
    fn new(
        alloc: &Allocator<'_>,
        objects: &Arc<Pool>,
        operand_state: &'static OperandState,
        m5: bool,
    ) -> Result<Self> {
        let page = mmu::UAT_PGSZ as u64;
        // The kernel's mappings of the queue's records sit in the upper half, which every
        // execution context includes: only the firmware reaches them there. The GPU reaches the
        // preemption buffer and usage page through the aliases a binding maps into its VM.
        let prot = mmu::PROT_FW_SHARED_RW;
        // The kernel lower VM is context 0's alone.
        let lower = mmu::PROT_GPU_FW_SHARED_RW;
        let cpu = CpuMap::WriteCombined;
        let preempt = alloc.kernel(0x4000, page, prot, cpu)?;
        let usage = alloc.kernel(mmu::UAT_PGSZ, page, prot, cpu)?;
        let operand = alloc.lower(operand_state.size, page, lower, cpu)?;
        // The support page holds the completion stamp the host retires commands on: it is
        // firmware-only, as the queue's records are.
        let mut support = alloc.kernel(if m5 { mmu::UAT_PGSZ } else { 0xc000 }, page, prot, cpu)?;
        if !m5 {
            let support_va = support.gpu_va();
            support.write(0, support_va + page)?;
            support.write(0x100, support_va + page + 4)?;
            support.write(0x110, 0x50u32)?;
            support.write(mmu::UAT_PGSZ + 4, 1u32)?;
        }
        // Keep the compute graph uncached: the firmware writes runtime state
        // into the queue record while the host rewrites its owner fields on
        // rebind (`Graph::set_owner`) and wraps the item ring. Firmware-cached
        // G17 mappings are non-coherent with host writes and have no targeted
        // flush (only a scheduler release flushes the firmware data cache), so
        // dirty firmware lines would revert host updates. An installed
        // compute graph lives until firmware stop and does not need the reuse
        // pool.
        let graph = alloc.kernel(GRAPH_SIZE + mmu::UAT_PGSZ, page, prot, cpu)?;
        let (context_low, context_high) = if m5 { (None, None) } else {
            (Some(alloc.lower(CONTEXT_SIZE, page, lower, cpu)?),
             Some(alloc.kernel(CONTEXT_SIZE, page, prot, cpu)?))
        };
        let records = alloc.kernel(RECORD_SLOTS * RECORD_STRIDE, page, prot, cpu)?;
        let m5_timestamps = if m5 {
            Some(Arc::new(alloc.kernel(RECORD_SLOTS * 16, page, mmu::PROT_GPU_FW_SHARED_RW, cpu)?,
                GFP_KERNEL)?)
        } else { None };
        let cached_records = objects.allocate(
            alloc,
            Family::QueueConfig,
            RECORD_SLOTS * CACHED_RECORD_STRIDE,
            RECORD_SLOTS * CACHED_RECORD_STRIDE,
            prot,
            cpu,
        )?;
        Ok(Self {
            preempt, usage, operand, support, m5_timestamps, graph, context_low, context_high,
            records, cached_records,
        })
    }
}

impl Graph {
    /// Writes `context`'s queue record into `objects`: stores only.
    fn initialize(graph: &mut KernelObject, context: &Context, pointers: PointerLayout, m5: bool) -> Result {
        let graph_va = graph.gpu_va();
        graph.initialize::<GraphLayout>(0, |view| {
            view.pointers = PointerBlock::new(&pointers)?;
            view.jobs = JobListHead::new(graph_va + 0x200);
            Ok(())
        })?;
        graph.initialize::<PointerBlock>(CURSORS, |view| {
            *view = PointerBlock::new(&pointers)?;
            Ok(())
        })?;
        let record = QueueRecordArgs {
            pointers_va: graph_va + CURSORS as u64,
            items_va: graph_va + ITEMS as u64,
            job_list_va: context.work_head_va(),
            scheduler_va: context.scheduler_va(),
            owner_pid: context.owner_pid(),
            policy: context.policy(),
        };
        // One queue record, the firmware's own: the M5 record is shorter than the G17P one the
        // layout's slot holds, and the zeroed layout leaves the rest of the slot zero.
        if m5 {
            graph.write(0, crate::g17::fw::m5::queue::QueueRecord::new(&record)?)?;
        } else {
            graph.write(0, QueueRecord::new(&record))?;
        }
        Ok(())
    }

    fn new(
        objects: GraphObjects,
        ring: DescriptorRing,
        pointers: PointerLayout,
        operand_state: &'static OperandState,
        board: Option<&'static Board>,
        program: ComputeProgram,
        m5: bool,
        mcache: bool,
    ) -> Self {
        let GraphObjects {
            preempt, usage, operand, support, m5_timestamps, graph, context_low, context_high,
            records, cached_records,
        } = objects;
        Self {
            m5,
            ring: Some(ring),
            preempt,
            usage,
            operand,
            support,
            m5_timestamps,
            graph,
            context_low,
            context_high,
            records,
            cached_records,
            record_ends: [None; RECORD_SLOTS],
            reclaimed: 0,
            pointers,
            operand_state,
            board,
            program,
            mcache,
            mcache_slots: [0; DESCRIPTORS],
        }
    }

    /// All fallible mapping work finishes before replacing a physical queue's logical owner.
    fn bind(
        &mut self,
        context: Arc<Context>,
        kick_alias: mmu::KernelMapping,
        pool_alias: Option<mmu::KernelMapping>,
    ) -> Result<Binding> {
        Self::map_binding(
            self.m5, self.ring.as_ref().ok_or(EAGAIN)?, &self.preempt, &self.usage,
            &self.operand, self.context_low.as_ref(), context, kick_alias, pool_alias,
        )
    }

    fn map_binding(
        m5: bool, ring: &DescriptorRing, preempt: &KernelObject, usage: &KernelObject,
        operand: &KernelObject, context_low: Option<&KernelObject>, context: Arc<Context>,
        kick_alias: mmu::KernelMapping, pool_alias: Option<mmu::KernelMapping>,
    ) -> Result<Binding> {
        if !context.is_current() {
            return Err(EFAULT);
        }
        let vm = context.vm();
        let descriptors = ring.object.map_alias(vm, ring.low.iova(), mmu::PROT_GPU_SHARED_RO)?;
        let prot = if m5 { mmu::PROT_GPU_SHARED_RW } else { mmu::PROT_GPU_FW_SHARED_RW };
        let page = mmu::UAT_PGSZ as u64;
        let private = vm.client_private_range();
        let preempt = preempt
            .alias_in(vm, private.clone(), page, prot)?;
        let usage = usage.alias_in(vm, private.clone(), page, prot)?;
        let operand = operand
            .alias_in(vm, private.clone(), page, prot)?;
        let queue_context = context_low
            .map(|context| context.alias_in(vm, private.clone(), page, prot)).transpose()?;
        Ok(Binding {
            _kick_alias: kick_alias,
            pool_alias,
            descriptors: Some(descriptors),
            preempt,
            usage,
            operand,
            _queue_context: queue_context,
            context,
        })
    }

    /// Caller has excluded publication and proved the retained graph idle.
    fn set_owner(&mut self, context: &Context) -> Result {
        if self.m5 {
            let pointer = self.graph.pointer(0,
                core::mem::size_of::<crate::g17::fw::m5::queue::QueueRecord>())?
                .cast::<crate::g17::fw::m5::queue::QueueRecord>();
            // SAFETY: The checked packed record stays mapped. The device mutex
            // and idle witness exclude access by another owner during this update.
            unsafe {
                (*pointer).set_compute_owner(
                    context.work_head_va(),
                    context.scheduler_va(),
                    context.owner_pid(),
                    context.policy(),
                )
            }?;
            fence(Ordering::Release);
            return Ok(());
        }
        let pointer = self
            .graph
            .pointer(0, core::mem::size_of::<QueueRecord>())?
            .cast::<QueueRecord>();
        // SAFETY: The checked record is in the retained mapping, has byte alignment and consists
        // only of integer storage. The device mutex and idle witness exclude simultaneous access.
        unsafe {
            (*pointer).set_compute_owner(
                context.work_head_va(),
                context.scheduler_va(),
                context.owner_pid(),
                context.policy(),
            )
        };
        fence(Ordering::Release);
        Ok(())
    }

    fn cursors(&self) -> Result<Cursors> {
        Ok(Cursors {
            producer: self
                .graph
                .word(CURSORS + self.pointers.producer)?
                .load(Ordering::Relaxed),
            consumer: self.graph.word(CURSORS)?.load(Ordering::Relaxed),
            count: self.graph.word(CURSORS + 0x60)?.load(Ordering::Relaxed),
        })
    }
    fn stamp(&self) -> Result<u32> {
        fence(Ordering::Acquire);
        Ok(self.support.word(STAMP)?.load(Ordering::Relaxed))
    }
    /// EAGAIN while the queue is vacant: the owner must re-arm it first.
    fn descriptor_vas(&self, slot: u8) -> Result<(u64, u64)> {
        let ring = self.ring.as_ref().ok_or(EAGAIN)?;
        let offset = (usize::from(slot) % DESCRIPTORS * COMPUTE_DESCRIPTOR_SIZE) as u64;
        Ok((ring.object.gpu_va() + offset, ring.low.iova() + offset))
    }
    fn descriptor_alias(&self, vm: &mmu::Vm) -> Result<mmu::KernelMapping> {
        let ring = self.ring.as_ref().ok_or(EAGAIN)?;
        ring.object
            .map_alias(vm, ring.low.iova(), mmu::PROT_GPU_SHARED_RO)
    }
    /// Detaches the descriptor ring of an idle vacant queue; the caller frees it
    /// off-lock. The job list and the context item only name consumed
    /// descriptors at this point.
    /// Clears the client-visible state the last owner's work left (preemption
    /// buffer, usage page, operand state) before another VM is given views of
    /// it. The caller proved the queue idle.
    fn clear_client_state(&mut self) {
        self.preempt.bytes_mut().fill(0);
        self.usage.bytes_mut().fill(0);
        self.operand.bytes_mut().fill(0);
        fence(Ordering::SeqCst);
    }
    fn vacate_ring(&mut self) -> Option<DescriptorRing> {
        self.mcache_slots = [0; DESCRIPTORS];
        self.ring.take()
    }
    fn rearm_ring(&mut self, ring: DescriptorRing) -> Option<DescriptorRing> {
        self.mcache_slots = [0; DESCRIPTORS];
        self.ring.replace(ring)
    }
    /// `cursors`: this publication's snapshot (M5), else a fresh read.
    fn ensure_record_slot(&self, slot: usize, cursors: Option<Cursors>) -> Result {
        if let Some(end) = *self.record_ends.get(slot).ok_or(EINVAL)? {
            let cursors = match cursors {
                Some(cursors) => cursors,
                None => self.cursors()?,
            };
            if !cursors.consumed(end, cursors.count)? {
                return Err(EAGAIN);
            }
        }
        Ok(())
    }

    /// A killed queue's ring restarts empty at the firmware's consumer cursor: every
    /// item slot is cleared and the host producer is set to the consumer. Only
    /// valid after the firmware acknowledged the kill and no command is pending.
    fn reset_items(&mut self) -> Result {
        let cursors = self.cursors()?;
        if cursors.count != ITEM_RING_ENTRIES || cursors.consumer >= cursors.count {
            return Err(EIO);
        }
        for index in 0..ITEM_RING_ENTRIES as usize {
            self.graph
                .dword(ITEMS + index * 8)?
                .store(0, Ordering::Relaxed);
        }
        fence(Ordering::SeqCst);
        self.graph
            .word(CURSORS + self.pointers.producer)?
            .store(cursors.consumer, Ordering::Relaxed);
        self.reclaimed = cursors.consumer;
        fence(Ordering::SeqCst);
        Ok(())
    }
    /// Reclaim only consumed item pointers, with individual aligned stores and a release fence.
    /// This leaves records still named by firmware untouched across arbitrarily many wraps.
    fn recycle(&mut self, cursors: Cursors) -> Result {
        if cursors.count != ITEM_RING_ENTRIES {
            return Err(EIO);
        }
        if cursors.consumer >= cursors.count || self.reclaimed >= cursors.count {
            return Err(ERANGE);
        }
        let done = cursors.consumer;
        while self.reclaimed != done {
            self.graph
                .dword(ITEMS + self.reclaimed as usize * 8)?
                .store(0, Ordering::Relaxed);
            self.reclaimed = (self.reclaimed + 1) % cursors.count;
        }
        fence(Ordering::SeqCst);
        Ok(())
    }
}

use crate::g17::{
    completion::Deferred, fence::WorkStateRef,
    freelist::{ComputeCapacity, ComputePool, PoolDescriptor}, job::Packet, kick, qos,
    recovery, status::VmStatus,
};
use retirement::{Batch, Observation, Recordless, Ticket, IN_FLIGHT};

struct Fifo<T> {
    // On the heap: inline, two windows of IN_FLIGHT entries made Queue's construction frames
    // too large for the kernel stack.
    entries: KVec<Option<T>>,
    head: usize,
    len: usize,
}
impl<T> Fifo<T> {
    fn new() -> Result<Self> {
        let mut entries = KVec::with_capacity(IN_FLIGHT, GFP_KERNEL)?;
        for _ in 0..IN_FLIGHT {
            entries.push_within_capacity(None).map_err(|_| ENOMEM)?;
        }
        Ok(Self {
            entries,
            head: 0,
            len: 0,
        })
    }
    fn front(&self) -> Option<&T> {
        self.entries[self.head].as_ref()
    }
    /// The entry `index` places behind the front.
    fn get(&self, index: usize) -> Option<&T> {
        if index >= self.len {
            return None;
        }
        self.entries[(self.head + index) % IN_FLIGHT].as_ref()
    }
    fn get_mut(&mut self, index: usize) -> Option<&mut T> {
        if index >= self.len {
            return None;
        }
        self.entries[(self.head + index) % IN_FLIGHT].as_mut()
    }
    fn back(&self) -> Option<&T> {
        if self.len == 0 {
            None
        } else {
            self.entries[(self.head + self.len - 1) % IN_FLIGHT].as_ref()
        }
    }
    fn back_mut(&mut self) -> Option<&mut T> {
        if self.len == 0 {
            None
        } else {
            self.entries[(self.head + self.len - 1) % IN_FLIGHT].as_mut()
        }
    }
    fn push(&mut self, value: T) -> core::result::Result<(), T> {
        if self.len == IN_FLIGHT {
            return Err(value);
        }
        self.entries[(self.head + self.len) % IN_FLIGHT] = Some(value);
        self.len += 1;
        Ok(())
    }
    fn pop(&mut self) -> Option<T> {
        if self.len == 0 {
            return None;
        }
        let value = self.entries[self.head].take();
        self.head = (self.head + 1) % IN_FLIGHT;
        self.len -= 1;
        value
    }
    fn pop_back(&mut self) -> Option<T> {
        if self.len == 0 {
            return None;
        }
        self.len -= 1;
        self.entries[(self.head + self.len) % IN_FLIGHT].take()
    }
    fn iter(&self) -> impl Iterator<Item = &T> {
        Iterator::chain(
            self.entries[self.head..].iter(),
            self.entries[..self.head].iter(),
        )
        .take(self.len)
        .filter_map(Option::as_ref)
    }
    fn iter_mut(&mut self) -> impl Iterator<Item = &mut T> {
        let (before, after) = self.entries.split_at_mut(self.head);
        Iterator::chain(after.iter_mut(), before.iter_mut())
            .take(self.len)
            .filter_map(Option::as_mut)
    }
}

struct Active {
    packet: Arc<Packet>,
    published: u64,
    work: WorkStateRef,
    ticket: Option<Ticket>,
    observed: Option<Observation>,
    /// Host time the completion record was first observed.
    observed_at: Option<u64>,
    failure_deferred: bool,
    qos_pending: bool,
    /// Spared because it came back unexecuted after a recovery ([`Queue::classify_unexecuted`]),
    /// not by the recovery's own attribution, or a replay of spared work, which runs again from
    /// the start. A later fault report on the queue makes it guilty.
    spared_as_dropped: bool,
    /// The command retired on its completion record without a completion stamp and its client
    /// has its result, but the firmware may still store the stamp through its descriptor: the
    /// descriptor stays held, and the command in the queue, until the stamp covers it. Also set
    /// for a command that retired behind such commands: it leaves the queue after them.
    stamps_owed: bool,
}
struct Previous<B = Binding, C = Arc<Context>> {
    binding: Option<B>,
    context: C,
    publication: Option<(u64, u64)>,
    /// The queue moved to another VM. The previous owner's views were unmapped at the move,
    /// so a rollback leaves the queue detached instead of restoring them.
    moved: bool,
}
impl<B, C> Previous<B, C> {
    /// The exact drain witness covers the replacement publication even when
    /// its public fence failed. An unpublished replacement still needs rollback.
    fn retire_witnessed(previous: &mut Option<Self>) {
        if previous.as_ref().is_some_and(|p| p.publication.is_some()) {
            drop(previous.take());
        }
    }
}

/// Per-queue addresses of the bound owner, read under the publication preflight.
struct BindingAddresses {
    preempt: u64,
    operand: u64,
    usage: u64,
}

#[derive(Copy, Clone, PartialEq, Eq)]
struct ConfigIdentity {
    scheduler: u64,
    qos: u8,
    context: u32,
}

/// Everything a fresh compute queue needs but its pool pages and descriptor ring: the pool's
/// control and state, the kick ring and the graph's objects. Allocated before a QID is reserved
/// for it; [`Queue::new_channel`] binds it to one with stores only. Device memory: an installed
/// queue keeps it until processor stop, past its first owner.
pub(crate) struct Kit {
    pool: crate::g17::freelist::PoolObjects,
    kick: kick::ComputeRing,
    graph: GraphObjects,
}

impl Kit {
    pub(crate) fn new(
        alloc: &Allocator<'_>,
        objects: &Arc<Pool>,
        operand_state: &'static OperandState,
        m5: bool,
    ) -> Result<Self> {
        Ok(Self {
            pool: crate::g17::freelist::PoolObjects::new(alloc)?,
            kick: kick::ComputeRing::new(alloc)?,
            graph: GraphObjects::new(alloc, objects, operand_state, m5)?,
        })
    }
}

/// The page-pool row of a fresh queue's pool at QID `qid`, installed before the queue is built.
pub(crate) fn pool_descriptor(pages: &crate::g17::freelist::Pages, qid: u8) -> Result<PoolDescriptor> {
    pages.descriptor(ComputePool::slot(qid))
}

/// Installed graph and its exact logical owner. A released idle graph may change owners only
/// after a retirement witness. Failed work retains its pointers independently of fence state.
/// USC pool backing of a retained queue. A release is published only for an idle
/// queue without an owner; the backing is dropped once the firmware consumed it.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum PoolPhase {
    Populated,
    ReleaseSent(u32),
    Vacant,
}

/// Builder ownership of one physical release transaction. The preparation
/// lease pins this registry until abort/commit; owner close may remove lookups.
#[derive(Clone, Copy)]
pub(crate) struct Growth {
    qid: u8,
    phase: PoolPhase,
}

/// See [`Queue::admission_state`]. Its fields are read only through `Debug`, by the report.
#[derive(Debug)]
#[allow(dead_code)]
pub(crate) struct AdmissionState {
    installed: bool,
    m5_install_end: Option<u32>,
    consumer: Option<u32>,
    configuration: bool,
    ordinal: u32,
    quarantined: bool,
    awaiting_witness: bool,
}

pub(crate) struct Queue {
    owner: Option<u64>,
    /// Per-owner channel index (0 for primary, 1..COMPUTE_CHANNELS_MAX for M5 siblings).
    channel_index: u8,
    /// Whether this queue currently holds a `Context::note_compute_binding(true)` count.
    binding_noted: bool,
    /// Consecutive retired kicks of the bound owner whose firmware execution record ran at least
    /// [`crate::g17::pairs::SIBLING_EXECUTION_NS`] ([`crate::g17::pairs::heavy_run`]); zero for a
    /// new owner.
    heavy_run: u8,
    /// Scheduler/work pages of an exited last owner whose context was dropped;
    /// the installed queue record still names them until the next owner binds.
    retained_owner: Option<crate::g17::context::FirmwarePages>,
    pool_phase: PoolPhase,
    release_sent_ns: Option<u64>,
    growing: bool,
    /// What the growth in progress must provide.
    growth: Option<ComputeCapacity>,
    /// A killed queue was recycled: its pool/ring must be vacated and re-armed
    /// fresh before any owner binds it (set by `recycle_killed`, cleared by `rearm`).
    needs_fresh_backing: bool,
    /// Monotonic time the last owner released this queue (vacate order).
    released_at: u64,
    /// Monotonic time the watchdog quarantined this queue, zero otherwise.
    timed_out_at: u64,
    /// Monotonic generation of this queue's compute free-list registration.
    /// Starts at 1 and advances whenever a `FreeListRelease` is published so
    /// the next publication re-registers the slot with a fresh generation.
    free_list_generation: u64,
    /// `None` after an exited owner was detached; a new owner binds afresh.
    binding: Option<Binding>,
    previous: Option<Previous>,
    /// This binding has never crossed the successor visibility boundary.
    unpublished_binding: bool,
    kick: kick::Queue,
    pool: ComputePool,
    graph: Graph,
    active: Fifo<Active>,
    replays: Fifo<Arc<Packet>>,
    /// Sequence and completion fence of failed commands whose
    /// `Deferred::Retired(_, Err(_))` fence signal has not yet run outside the
    /// device mutex; keeps consumers from bypassing them in the same event pass
    /// without pinning `Packet`/`Context`/VM memory.
    pending_failed: KVec<(u64, kernel::dma_fence::Fence)>,
    replay_retirement: bool,
    replay_error: Option<Error>,
    /// The newest kick published into the current descriptor ring, and its ioctl's work-state
    /// node: until both are settled the firmware may still store through the ring (`ring_owed`).
    /// The lease goes at the first retirement pass that finds its stamps due.
    newest_kick: Option<u64>,
    newest_work: Option<WorkStateRef>,
    replay_prepared: bool,
    /// Since when the replay front waits for its render consumers (see compute_replay).
    consumer_wait_since: Option<u64>,
    exit: Option<exit::Transaction>,
    /// Since when the kill of this failed queue's context waits for other contexts' compute,
    /// and whether that wait was reported.
    kill_wait: Option<(u64, bool)>,
    installed: bool,
    /// The owner re-arming this vacant queue: only it builds the fresh backing, so concurrent
    /// waiters do not each build a pool for the same queue.
    rearm_for: Option<u64>,
    /// The owner whose compute backing (pool pages, descriptor ring) this queue holds: it goes
    /// back to that owner when the queue gives it back. None once the owner closed.
    backing_owner: Option<u64>,
    configuration: Option<configuration::Configuration>,
    m5_install: Option<u32>,
    /// Bit `p` set once a work slot of priority class `p` named this queue.
    outer_started: u8,
    published_config: Option<ConfigIdentity>,
    /// Last configuration record the firmware consumed, and its recovery
    /// epoch. A command repeats the record only when it differs.
    config_cache: Option<(QueueConfig, u64)>,
    ordinal: u32,
    submitted: u32,
    /// The stamp of the newest command the firmware reported failed ([`Self::note_fault`]),
    /// while it is newer than the stored stamp.
    fault_stamp: Option<u32>,
    /// A channel error of this queue waits for the firmware to consume its acknowledgement: the
    /// queue keeps its owner and backing until then.
    channel_error: bool,
    /// The firmware this queue was installed on is gone.
    outlived: bool,
    /// Prepared packets of the bound owner about to publish (see [`Self::claim`]).
    claims: u32,
    last_published: u64,
    last_end: u64,
    released: bool,
    retirement_ready: bool,
    quarantined: bool,
    retired_by_teardown: bool,
    retire_pending: bool,
    awaiting_witness: bool,
    spared_quarantine: bool,
    spared_deferred: bool,
    terminal: Option<(Arc<VmStatus>, Error)>,
    quarantine_error: Option<Error>,
    failure_status_pending: bool,
    retirement_proved: bool,
    source_readers: Arc<core::sync::atomic::AtomicU32>,
    source_hint: crate::g17::sync_input::ReaderHint,
}

impl Queue {
    /// The firmware booted cold: this pre-restore queue is dead. It must not
    /// message the fresh firmware or be handed to a new client.
    pub(crate) fn retire_for_cold_boot(&mut self) {
        self.outlived = true;
        self.forget_firmware();
    }


    /// The firmware booted cold and knows nothing of this queue: its next command
    /// installs it again, as the first one did.
    pub(crate) fn forget_firmware(&mut self) {
        self.installed = false;
        self.ordinal = 0;
        self.outer_started = 0;
        self.published_config = None;
        self.config_cache = None;
        self.m5_install = None;
    }

    /// The caller reserves a QID first, cancels it on construction failure, and retains every
    /// successfully installed queue until processor stop. Shared VM apertures precede this call.
    #[expect(
        clippy::too_many_arguments,
        reason = "A sibling compute queue takes the same physical graph inputs plus its channel \
                  identity."
    )]
    pub(crate) fn new_channel(
        backing: &mut Option<(Kit, crate::g17::freelist::Pages, DescriptorRing)>,
        id: kick::Id,
        owner: u64,
        context: Arc<Context>,
        pointers: PointerLayout,
        operand_state: &'static OperandState,
        board: Option<&'static Board>,
        program: ComputeProgram,
        m5: bool,
        mcache: bool,
        channel_index: u8,
        install_row: impl FnOnce(PoolDescriptor) -> Result,
    ) -> Result<KBox<Self>> {
        let (kit, pages, ring) = backing.as_mut().ok_or(ENOSPC)?;
        if id.engine() != DataMaster::Compute { return Err(EINVAL); }
        let boxed = KBox::<Self>::new_uninit(GFP_KERNEL)?;
        let (active, replays) = (Fifo::new()?, Fifo::new()?);
        let pending_failed = KVec::with_capacity(IN_FLIGHT, GFP_KERNEL)?;
        let source_readers = Arc::new(core::sync::atomic::AtomicU32::new(0), GFP_KERNEL)?;
        ComputePool::prepare(&mut kit.pool, id.qid(), pages)?;
        Graph::initialize(&mut kit.graph.graph, &context, pointers, m5)?;
        let kick_alias = kit.kick.map_client(context.vm())?;
        let pool_alias = Some(pages.map_client(context.vm())?);
        let binding = Graph::map_binding(
            m5, ring, &kit.graph.preempt, &kit.graph.usage, &kit.graph.operand,
            kit.graph.context_low.as_ref(), context.clone(), kick_alias, pool_alias,
        )?;
        // Until the row is visible a failure returns the original backing to
        // its owner. Every remaining step is an infallible ownership transfer.
        install_row(pool_descriptor(pages, id.qid())?)?;
        let (kit, pages, ring) = backing.take().expect("borrowed fresh backing");
        let pool = ComputePool::bind(kit.pool, id.qid(), pages, context.vm().id());
        let kick = kick::Queue::compute(kit.kick, id);
        let graph = Graph::new(kit.graph, ring, pointers, operand_state, board, program, m5, mcache);
        context.mark_published();
        context.note_compute_binding(true);
        crate::g17::trace::bind(crate::g17::trace::COMPUTE, kick.id().qid(), context.id(), 0);
        Ok(boxed.write(Self {
            owner: Some(owner),
            channel_index,
            binding_noted: true,
            heavy_run: 0,
            retained_owner: None,
            pool_phase: PoolPhase::Populated,
            release_sent_ns: None,
            growing: false,
            growth: None,
            needs_fresh_backing: false,
            released_at: 0,
            timed_out_at: 0,
            free_list_generation: 1,
            binding: Some(binding),
            previous: None,
            unpublished_binding: true,
            kick,
            pool,
            graph,
            active,
            replays,
            pending_failed,
            replay_retirement: false,
            replay_error: None,
            newest_kick: None,
            newest_work: None,
            replay_prepared: false,
            consumer_wait_since: None,
            exit: None,
            kill_wait: None,
            installed: false,
            rearm_for: None,
            backing_owner: Some(owner),
            configuration: None,
            m5_install: None,
            outer_started: 0,
            published_config: None,
            config_cache: None,
            ordinal: 0,
            submitted: 0,
            fault_stamp: None,
            channel_error: false,
            outlived: false,
            claims: 0,
            last_published: 0,
            last_end: 0,
            released: false,
            retirement_ready: false,
            quarantined: false,
            retired_by_teardown: false,
            retire_pending: false,
            awaiting_witness: false,
            spared_quarantine: false,
            spared_deferred: false,
            terminal: None,
            quarantine_error: None,
            failure_status_pending: false,
            retirement_proved: false,
            source_readers,
            source_hint: crate::g17::sync_input::ReaderHint::new(),
        }))
    }
    /// The firmware failed the command whose completion stamp is `stamp`. It writes a
    /// zero-duration completion record for it, which quarantines the queue, but stores no
    /// stamp: without this the quarantine would wait for its retirement witness forever and
    /// keep the queue's backing. Commands published after the failed one still need their own
    /// stamp or record.
    pub(crate) fn note_fault(&mut self, stamp: u32) {
        if self
            .fault_stamp
            .is_none_or(|old| retirement::stamp_newer(stamp, old))
        {
            self.fault_stamp = Some(stamp);
        }
        // The report can arrive after the queue's unexecuted commands were spared as dropped by
        // a recovery, or while replays of spared work run: the failed command is among them.
        // They are guilty, as without the recovery: the VM fails, and the queue is neither
        // replayed nor returned to service.
        let mut guilty = None;
        for active in self.active.iter_mut().filter(|active| active.spared_as_dropped) {
            active.spared_as_dropped = false;
            if !active.packet.completion.signalled() {
                active.packet.completion.classify(recovery::Class::Guilty);
                guilty.get_or_insert_with(|| active.packet.completion.status().clone());
            }
        }
        if let Some(status) = guilty {
            self.spared_quarantine = false;
            if self.terminal.is_none() {
                self.terminal = Some((status, ENODATA));
            }
        }
    }

    /// The firmware failed a command of this quarantined queue, and the queue still waits for
    /// its retirement witness: commands published after the failed one, which the firmware
    /// never runs, or the failed command itself, whose ring entry it does not consume (a ray
    /// traversal's, on Neo). Only a kill of the queue's context gives them back.
    pub(crate) fn fault_pending(&self) -> bool {
        self.fault_stamp.is_some()
            && self.quarantined
            && self.awaiting_witness
            && self.exit.is_none()
    }

    /// The stamp that proves retirement: the stored one, or a newer reported fault's.
    fn witness_stamp(&self) -> Result<u32> {
        let stored = self.graph.stamp()?;
        Ok(match self.fault_stamp {
            Some(fault) if retirement::stamp_newer(fault, stored) => fault,
            _ => stored,
        })
    }

    pub(crate) fn qid(&self) -> u8 {
        self.kick.id().qid()
    }
    /// The queue record the firmware runs this queue from.
    pub(crate) fn queue_record_va(&self) -> u64 {
        self.graph.graph.gpu_va()
    }
    pub(crate) fn set_channel_error(&mut self, pending: bool) {
        self.channel_error = pending;
    }
    pub(crate) fn owner(&self) -> Option<u64> {
        self.owner
    }
    pub(crate) fn channel_index(&self) -> u8 {
        self.channel_index
    }
    pub(crate) fn is_primary(&self) -> bool {
        self.channel_index == 0
    }
    pub(crate) fn active_len(&self) -> usize {
        self.active.len
    }
    pub(crate) fn has_replays(&self) -> bool {
        self.replays.len != 0
    }
    pub(crate) fn configuring(&self) -> bool {
        self.configuration.is_some()
    }
    pub(crate) fn has_ring(&self) -> bool {
        self.graph.ring.is_some()
    }
    /// The bound owner's recent kicks on this channel ran sustained heavy work
    /// ([`crate::g17::pairs::sustained`]).
    pub(crate) fn sustained(&self) -> bool {
        crate::g17::pairs::sustained(self.heavy_run)
    }
    fn clear_binding_note(&mut self) {
        if self.binding_noted {
            if let Some(binding) = &self.binding {
                binding.context.note_compute_binding(false);
            }
            self.binding_noted = false;
        }
    }
    fn clear_owner(&mut self, stamp_released_at: bool) {
        self.clear_binding_note();
        self.owner = None;
        self.channel_index = 0;
        self.heavy_run = 0;
        self.pending_failed.clear();
        if stamp_released_at {
            self.released_at = now_ns();
        }
    }
    /// The bound owner's context; `None` once an exited owner was detached.
    pub(crate) fn context(&self) -> Option<&Arc<Context>> {
        self.binding.as_ref().map(|binding| &binding.context)
    }
    /// The first command after an owner change away from `context` has been
    /// published and not retired: the queue still runs that scheduler's state.
    pub(crate) fn switching_from(&self, context: &Arc<Context>) -> bool {
        self.previous.as_ref().is_some_and(|previous| {
            previous.publication.is_some() && Arc::ptr_eq(&previous.context, context)
        })
    }
    /// The context these queue records were bound to before an owner change
    /// whose first command is not published yet.
    pub(crate) fn pending_switch_from(&self) -> Option<&Arc<Context>> {
        self.previous
            .as_ref()
            .filter(|previous| previous.publication.is_none())
            .map(|previous| &previous.context)
    }
    /// Quarantined commands and unsettled kills still retain the scheduler until their witness.
    pub(crate) fn idle_for_context(&self, context: &Arc<Context>) -> bool {
        !self
            .context()
            .is_some_and(|bound| Arc::ptr_eq(bound, context))
            || (self.active.len == 0
                && self.replays.len == 0
                && self.configuration.is_none()
                && self.exit.is_none())
    }
    pub(crate) fn in_flight(&self) -> bool {
        (self.active.len != 0 || self.configuration.is_some()) && !self.quarantined
    }
    /// Per-queue consumer wait (see compute_replay).
    pub(crate) fn consumer_wait(&mut self, now: u64) -> u64 {
        now.saturating_sub(*self.consumer_wait_since.get_or_insert(now))
    }
    pub(crate) fn clear_consumer_wait(&mut self) {
        self.consumer_wait_since = None;
    }
    /// Cold M5 installation publishes one configuration before the first kick.
    /// A prepared claim prevents reassignment while these credits are owned.
    pub(crate) fn outer_slots(&self) -> u32 {
        if self.graph.m5 && self.m5_install.is_none() { 2 } else { 1 }
    }
    /// The oldest command is a published long job (ray traversal or AS build) whose
    /// completion record the driver has not seen yet.
    pub(crate) fn long_job_running(&self) -> bool {
        !self.quarantined
            && self.active.front().is_some_and(|active| {
                active.observed.is_none()
                    && active.packet.is_published()
                    && active.packet.command.long_job()
            })
    }
    /// Quarantines without a pending witness no longer describe live pipe order. Spared work
    /// whose fences still wait (`spared_deferred`) does, whether or not every entry holds a
    /// ticket: it holds the GPU until the firmware drains it or this queue's watchdog settles it
    /// ([`Self::timeout`]), so other VMs' watchdogs see it as a failed blocker and defer to it
    /// within their bounded renewals instead of failing their own work at once. Commands that
    /// already retired and only hold their descriptors (`Active::stamps_owed`) are not the head.
    pub(crate) fn timeout_head(&self) -> Option<crate::g17::timeout::Head> {
        if self.quarantined && !self.awaiting_witness && !self.spared_deferred {
            return None;
        }
        let head = self.active.iter().find(|active| !active.stamps_owed);
        head.map(|active| crate::g17::timeout::Head {
            vm: active.packet.context.vm().id(),
            published: active.published,
            // An M5 completion record can precede the command's writes: only the stamp
            // proves it finished.
            finished: if self.graph.m5 {
                active.ticket.as_ref().is_some_and(|ticket| self.graph.stamp()
                    .is_ok_and(|stamp| retirement::stamp_covers(stamp, ticket.kick)))
            } else {
                active.observed.is_some()
            },
            failed: self.quarantined,
            excused: active.packet.within_allowance(crate::g17::now_ns()),
            kill_pending: self.quarantined && active.packet.context.kill_pending(),
        })
    }

    /// Takes the rest of its allowance from the command at [`Self::timeout_head`] if that is
    /// `head` ([`crate::g17::timeout::Verdict::forfeits`]). Returns whether it lost one. The
    /// whole head is compared, so a command whose allowance ended since the verdict (its
    /// `excused` changed) keeps nothing to lose and is skipped.
    pub(crate) fn forfeit_head(&self, head: crate::g17::timeout::Head) -> bool {
        if self.timeout_head() != Some(head) {
            return false;
        }
        self.active
            .iter()
            .find(|active| !active.stamps_owed)
            .is_some_and(|active| active.packet.forfeit_allowance())
    }

    pub(crate) fn can_classify_timeout(&self, packet: &Arc<Packet>) -> bool {
        !self.quarantined && self.owns_packet(packet)
    }

    pub(crate) fn oldest_spared(&self) -> Option<bool> {
        self.active
            .front()
            .map(|a| a.packet.completion.spared() && a.packet.completion.replay_count() == 0)
    }
    pub(crate) fn visit_owners(&self, visit: &mut dyn FnMut(&Arc<VmStatus>)) {
        for active in self.active.iter() {
            visit(active.packet.completion.status());
        }
    }
    /// The context ID (UAT slot) of every in-flight packet.
    pub(crate) fn visit_contexts(&self, visit: &mut dyn FnMut(u32)) {
        for active in self.active.iter() {
            visit(active.packet.context.id());
        }
    }
    /// A recovery record names this queue and the completion stamp of the
    /// command it interrupted, `kick << 8` like the queue's stamp. Without a
    /// stamp match the oldest published command is marked.
    pub(crate) fn note_interrupted(&self, stamp: u32) -> recovery::Interrupted {
        let sequence = stamp >> 8;
        if let Some(active) = self.active.iter().find(|active| {
            active
                .ticket
                .is_some_and(|ticket| (ticket.kick as u32) & 0xff_ffff == sequence)
        }) {
            active.packet.completion.note_interrupted();
            return recovery::Interrupted::Exact;
        }
        match self.active.iter().find(|active| active.ticket.is_some()) {
            Some(active) => {
                active.packet.completion.note_interrupted();
                recovery::Interrupted::Oldest
            }
            None => recovery::Interrupted::None,
        }
    }
    pub(crate) fn classify(&self, class: &dyn Fn(&Arc<VmStatus>) -> recovery::Class) {
        for active in self.active.iter() {
            active
                .packet
                .completion
                .classify(class(active.packet.completion.status()));
        }
    }
    fn qos_owner(&self) -> qos::Owner {
        qos::Owner {
            qid: self.qid(),
            // Accounting completes only for bound owners; a detached queue has no
            // pending work and never reaches this.
            qos: self
                .binding
                .as_ref()
                .map_or(0, |binding| binding.context.qos_id()),
            data_master: DataMaster::Compute as u8,
        }
    }
    /// A completion hint can require a second visibility/recordless pass even
    /// when firmware has no more events to send. Do not poll idle or failed queues.
    pub(crate) fn retirement_polling(&self) -> bool {
        self.configuration.is_some()
            || (!self.quarantined
                && (self.retire_pending
                    || (!self.graph.m5
                        && self.active.front().is_some_and(|a| a.observed.is_some()))))
    }

    /// A release has no completion event: keep observing the control consumer
    /// until its witness lets the idle physical queue be re-armed.
    pub(crate) fn pool_release_pending(&self) -> bool {
        matches!(self.pool_phase, PoolPhase::ReleaseSent(_))
    }

    pub(crate) fn pool_release_stalled(&self, now: u64) -> bool {
        self.pool_release_pending()
            && crate::g17::timeout::background_stalled(self.release_sent_ns, now)
    }

    /// A closed owner can still retain its last commands or their completion
    /// stamps. Admission may wait for retirement, without treating that close
    /// as permission to reuse any firmware-owned backing.
    pub(crate) fn release_settling(&self) -> bool {
        // release_owner keeps the old owner while its last commands retire.
        // Waiting only once owner is None misses precisely that interval.
        release_pending(
            self.released,
            self.quarantined,
            self.active.len,
            self.retire_pending,
        )
    }

    fn selected(&self, masks: Option<[u64; 2]>) -> bool {
        self.retired_by_teardown
            || self.retire_pending
            || self.active.front().is_some_and(|a| a.observed.is_some())
            || masks.is_none_or(|m| m[self.qid() as usize / 64] & (1 << (self.qid() % 64)) != 0)
    }

    pub(crate) fn needs_scan_retire(&self, masks: Option<[u64; 2]>) -> bool {
        self.configuration.is_some() || (!self.quarantined && self.selected(masks))
    }

    pub(crate) fn has_terminal(&self) -> bool {
        self.terminal.is_some()
    }

    pub(crate) fn awaiting_witness(&self) -> bool {
        self.awaiting_witness
    }
    /// Stage every unlatched exact identity before the device's single shared-ring scan,
    /// whichever queues the scan's batch retires.
    pub(crate) fn request_observations(&self, batch: &mut Batch) -> Result<bool> {
        if self.quarantined {
            return Ok(false);
        }
        batch.stage_frontier(self.qid(), self.kick.timestamp().get())?;
        let mut requested = false;
        let mut stamp = None;
        for active in self.active.iter() {
            let Some(ticket) = active.ticket else {
                break;
            };
            if active.observed.is_none() {
                let stamp = match stamp {
                    Some(stamp) => stamp,
                    None => *stamp.insert(self.graph.stamp()?),
                };
                batch.request(&ticket, retirement::stamp_covers(stamp, ticket.kick))?;
                requested = true;
            }
        }
        Ok(requested)
    }
    pub(crate) fn latch_observations(&mut self, batch: &mut Batch) -> Result {
        if self.quarantined {
            return Ok(());
        }
        for active in self.active.iter_mut() {
            let Some(ticket) = active.ticket else {
                break;
            };
            if active.observed.is_none() {
                active.observed = batch.take(&ticket)?;
                if active.observed.is_some() {
                    active.observed_at = Some(now_ns());
                }
            }
        }
        Ok(())
    }
    fn front_finished(&self) -> bool {
        self.active.front().is_some_and(|active| {
            if self.graph.m5 {
                // M5 never retires on completion record alone (`record_aged && !m5`):
                // only poll when the completion stamp already covers the front kick
                // while its completion record or ring consumer cursor lags behind.
                active.ticket.is_some_and(|ticket| {
                    self.graph
                        .stamp()
                        .is_ok_and(|stamp| retirement::stamp_covers(stamp, ticket.kick))
                })
            } else {
                active.observed.is_some()
                    || active.ticket.is_some_and(|ticket| {
                        self.graph
                            .cursors()
                            .and_then(|c| c.consumed(ticket.item_producer, ticket.item_count))
                            .unwrap_or(false)
                    })
            }
        })
    }
    fn valid_ticket(&self, active: &Active, ticket: &Ticket) -> Result {
        if ticket.qid != self.qid()
            || ticket.descriptor == 0
            || ticket.item_count == 0
            || ticket.work_node != active.work.node_va()?
            || self.submitted == 0
            || self.owner != Some(ticket.owner)
            || active.packet.order.sequence != ticket.submission
            || active.packet.context.id() != ticket.context_id
            || self
                .binding
                .as_ref()
                .is_none_or(|binding| active.packet.context.id() != binding.context.id())
        {
            return Err(EIO);
        }
        Ok(())
    }

    /// Return VM identity for queue-local failure fanout. Deferred callbacks are collected under
    /// the mutex and invoked afterwards; failed packets stay retained until their witness.
    pub(crate) fn quarantine(
        &mut self,
        error: Error,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result<Option<Arc<VmStatus>>> {
        if !self.quarantined {
            self.quarantined = true;
            self.quarantine_error = Some(error);
            self.failure_status_pending = true;
            self.retirement_proved = false;
            self.retired_by_teardown = false;
            let all_spared =
                self.active.len != 0 && self.active.iter().all(|a| a.packet.completion.spared());
            self.spared_quarantine = all_spared && error == ENODATA;
            self.spared_deferred = self.spared_quarantine;
        }
        let error = self.quarantine_error.ok_or(EIO)?;
        let mut terminal = None;
        for active in self.active.iter_mut() {
            if !self.spared_deferred && !active.failure_deferred {
                defer(Deferred::FailedOwned(
                    active.packet.completion.clone(),
                    error,
                ))?;
                active.failure_deferred = true;
            }
            if self.failure_status_pending
                && !active.packet.completion.spared()
                && terminal.is_none()
            {
                terminal = Some(active.packet.completion.status().clone());
            }
        }
        self.failure_status_pending = false;
        self.awaiting_witness =
            self.active.len != 0 && self.active.iter().all(|a| a.ticket.is_some());
        // Spared work waits for its retirement witness to replay or fail. An entry without a
        // ticket never gives one (release_witnessed() validates every ticket), and an
        // unpublished entry's own watchdog does nothing, so nothing would bound that wait. Fail
        // it now instead: ENODATA, which stays out of the VM status.
        if self.spared_deferred && !self.awaiting_witness {
            for active in self.active.iter_mut() {
                if !active.failure_deferred {
                    defer(Deferred::FailedOwned(active.packet.completion.clone(), ENODATA))?;
                    active.failure_deferred = true;
                }
            }
            self.spared_deferred = false;
        }
        Ok(terminal)
    }

    /// Poll only the ordered prefix; the next pass may recheck a finished front on another QID's
    /// event. A final identity-less scan allows recordless retirement without the one-pass grace.
    /// Commands that retired without their stamp keep their place and descriptors until it
    /// covers them; the pass steps past them to the commands behind.
    pub(crate) fn retire(
        &mut self,
        masks: Option<[u64; 2]>,
        epoch: u64,
        recovery_state: u32,
        mut complete_qos: impl FnMut(qos::Owner) -> Result,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result {
        if recovery_state == 0 { self.retire_configuration(epoch)?; }
        if self.stores_due() == Some(true) {
            self.newest_work = None;
        }
        if self.quarantined || !self.selected(masks) {
            return Ok(());
        }
        let finished_before = self.retire_pending;
        self.retire_pending = false;
        let mut oldest = true;
        // How many retired commands at the front, still owed their stamp, this pass stepped past.
        let mut at = 0;
        while let Some(front) = self.active.get(at) {
            let mut restart = None;
            let mut crossed = false;
            let result = (|| {
                let ticket = front.ticket.ok_or(EIO)?;
                self.valid_ticket(front, &ticket)?;
                if recovery_state != 0 {
                    return Err(EAGAIN);
                }
                if front.stamps_owed {
                    // Already reported: only the descriptor waits for the stamp.
                    let stamp = self.graph.stamp()?;
                    return if retirement::stamp_covers(stamp, ticket.kick) {
                        Ok(Some(([0; 2], false)))
                    } else {
                        Err(EAGAIN)
                    };
                }
                let recordless = if epoch != ticket.epoch {
                    if at != 0 {
                        // Only its stamp retires it now, and that covers the commands ahead.
                        return Err(EAGAIN);
                    }
                    crossed = true;
                    Recordless::CrossedRecovery
                } else if masks.is_none() || (finished_before && oldest) {
                    Recordless::Allowed
                } else {
                    Recordless::NotYet
                };
                let next_end = self
                    .active
                    .iter()
                    .skip(at + 1)
                    .find_map(|a| a.observed.map(|o| o.timestamps[1]));
                let stamp = self.graph.stamp()?;
                let record_aged = !retirement::stamp_covers(stamp, ticket.kick)
                    && match retirement::stamp_wait(front.observed_at, now_ns(), || {
                        // A node that cannot be read keeps the bound from the record.
                        front.work.drained().unwrap_or(true)
                    }) {
                        retirement::StampWait::Waiting => false,
                        retirement::StampWait::Restart(now) => {
                            restart = Some(now);
                            false
                        }
                        retirement::StampWait::Aged => true,
                    };
                let timestamps = retirement::poll(
                    &ticket,
                    front.observed,
                    self.graph.cursors()?,
                    stamp,
                    recordless,
                    self.last_end,
                    next_end,
                    record_aged && !self.graph.m5,
                )?;
                let stampless = !retirement::stamp_covers(stamp, ticket.kick);
                if timestamps.is_some() && stampless {
                    retirement::note_stampless(self.qid(), ticket.kick);
                }
                // After a rebind the first publication retires first, and stays the oldest
                // command until its stamp covers it.
                let first = self
                    .active
                    .front()
                    .and_then(|first| Some((first.packet.order.sequence, first.ticket?.epoch)));
                if timestamps.is_some()
                    && self.previous.as_ref().is_some_and(|p| p.publication != first)
                {
                    return Err(EIO);
                }
                Ok(timestamps.map(|timestamps| (timestamps, stampless)))
            })();
            oldest = false;
            let owed = front.stamps_owed;
            match result {
                Ok(Some(_)) if owed && at == 0 => {
                    // The stamp now covers the held command: release its descriptor.
                    self.submitted = self.submitted.checked_sub(1).ok_or(EIO)?;
                    self.active.pop().ok_or(EIO)?;
                    drop(self.previous.take());
                    self.retirement_ready = self.active.len == 0;
                    if self.released && self.retirement_ready {
                        self.clear_owner(true);
                    }
                }
                // It was reported when it retired: step past it.
                Ok(Some(_)) | Err(EAGAIN) if owed => at += 1,
                Ok(Some((timestamps, stampless))) => {
                    let submitted = self.submitted.checked_sub(1).ok_or(EIO)?;
                    if front.qos_pending {
                        complete_qos(self.qos_owner())?;
                        self.active.get_mut(at).ok_or(EIO)?.qos_pending = false;
                    }
                    let front = self.active.get(at).ok_or(EIO)?;
                    // Only an exact execution record measures the kick: a recordless retirement
                    // carries a synthesized envelope.
                    let execution = front.observed.map(|record| record.timestamps);
                    if let Some(ticket) = front.ticket {
                        crate::g17::recovery::note_retired(front.published);
                        crate::g17::trace::complete(
                            crate::g17::trace::COMPUTE,
                            ticket.qid,
                            ticket.ordinal,
                            &front.packet,
                            [timestamps[0], timestamps[1]],
                        );
                    }
                    self.retire_pending = true;
                    let packet = front.packet.clone();
                    let completion = packet.completion.clone();
                    let observed = front.observed.map(|record| record.timestamps);
                    let producers = packet.check_firmware_producers();
                    let failed = producers.is_err();
                    defer(match producers {
                        Ok(()) if self.graph.m5 => Deferred::RetiredCompute(
                            completion,
                            [timestamps[0], timestamps[1], 0, 0],
                            observed,
                        ),
                        Ok(()) => Deferred::Retired(completion, Ok([timestamps[0], timestamps[1], 0, 0])),
                        Err(error) => Deferred::Retired(completion, Err(error)),
                    })?;
                    if failed {
                        self.note_pending_failed(&packet);
                    }
                    self.retire_pending = false;
                    if let Some([start, end]) = execution {
                        self.heavy_run = crate::g17::pairs::heavy_run(self.heavy_run, start, end);
                    }
                    if stampless || at != 0 {
                        // A completion record is no witness that the firmware is done with the
                        // descriptor: it can still store the stamp through it. Keep the command
                        // (and its descriptor) until the stamp covers it, as well as one that
                        // retired behind it, and go on with the next command.
                        let _ = submitted;
                        let front = self.active.get_mut(at).ok_or(EIO)?;
                        front.stamps_owed = true;
                        if front.observed.is_some() {
                            self.last_end = self.last_end.max(timestamps[1]);
                        }
                        at += 1;
                        continue;
                    }
                    self.submitted = submitted;
                    let active = self.active.pop().ok_or(EIO)?;
                    if active.observed.is_some() {
                        self.last_end = self.last_end.max(timestamps[1]);
                    }
                    drop(self.previous.take());
                    self.retirement_ready = self.active.len == 0;
                    if self.released && self.retirement_ready {
                        self.clear_owner(true);
                    }
                }
                Ok(None) | Err(EAGAIN) => {
                    if restart.is_some() {
                        self.active.get_mut(at).ok_or(EIO)?.observed_at = restart;
                    }
                    self.retire_pending = self.front_finished();
                    break;
                }
                Err(error) => {
                    if error == ENODATA {
                        self.classify_unexecuted(crossed);
                    }
                    self.terminal = self.quarantine(error, defer)?.map(|status| (status, error));
                    return Ok(());
                }
            }
        }
        if at != 0 {
            // Owed stamps come without a completion event: keep polling for them.
            self.retire_pending = self.front_finished();
        }
        Ok(())
    }

    /// The front command came back unexecuted (ENODATA from [`retirement::poll`]), and every
    /// later command of the queue is ordered behind it, so none of them ran either. After a
    /// recovery (`crossed`) the recovery dropped them: they cannot have faulted the GPU and are
    /// spared, as the render groups a restart drops are, so they fail or replay without
    /// poisoning their VM. Without a recovery in between, or once the firmware reported a fault
    /// on this queue ([`Self::note_fault`]), the zero-duration record is the firmware's report
    /// of the queue's own failed command: the work is guilty and fails its VM as before. Work a
    /// recovery already classified keeps its class.
    fn classify_unexecuted(&mut self, crossed: bool) {
        let dropped = crossed && self.fault_stamp.is_none();
        for active in self.active.iter_mut() {
            let completion = &active.packet.completion;
            // A command whose stamp is owed ran and has its result.
            if active.stamps_owed
                || completion.spared()
                || completion.guilty()
                || completion.forfeited()
            {
                continue;
            }
            if dropped {
                completion.classify(recovery::Class::Spared);
                active.spared_as_dropped = true;
            } else {
                completion.classify(recovery::Class::Guilty);
            }
        }
    }

    /// Exact terminal witness releases command pins, not installed graph ownership. Spared
    /// zero-duration work can return its queue to service after settling its accounting.
    pub(crate) fn release_witnessed(
        &mut self,
        recovery_state: u32,
        mut complete_qos: impl FnMut(qos::Owner) -> Result,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result {
        self.release_witnessed_inner(recovery_state, false, &mut complete_qos, defer)
    }

    pub(crate) fn prepare_replays(
        &mut self,
        recovery_state: u32,
        complete_qos: impl FnMut(qos::Owner) -> Result,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result {
        self.release_witnessed_inner(recovery_state, true, complete_qos, defer)
    }

    fn release_witnessed_inner(
        &mut self,
        recovery_state: u32,
        replay: bool,
        mut complete_qos: impl FnMut(qos::Owner) -> Result,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result {
        if !self.awaiting_witness || recovery_state != 0 {
            return Ok(());
        }
        if !self.retirement_proved {
            for active in self.active.iter() {
                self.valid_ticket(active, &active.ticket.ok_or(EIO)?)?;
            }
            let newest = self.active.back().and_then(|a| a.ticket).ok_or(EIO)?;
            if !retirement::quarantined_retired(
                &newest,
                self.graph.cursors()?,
                self.witness_stamp()?,
                self.active.len as u32,
                self.submitted,
            )? {
                return Ok(());
            }
            let unexecuted = if self.graph.m5 {
                // M5 command words stay zero even for executed commands. The
                // front needs its exact zero-duration ring record; a later
                // command, chained to its predecessor by the kick parent, must
                // not show a record with a real duration. A render consumer of
                // this work (firmware dependency) is checked by the replay pass:
                // it republishes only while every render of the owner is parked
                // or idle and none executed since recovery.
                self.active.iter().enumerate().all(|(index, active)| {
                    !active.packet.completion.signalled()
                        && match active.observed {
                            // Only reached for spared work quarantined after a
                            // recovery: every retained command crossed it.
                            Some(record) => {
                                record.timestamps[0] != 0 && retirement::unexecuted(record, true)
                            }
                            None => index != 0,
                        }
                })
            } else {
                !self
                    .active
                    .iter()
                    .any(|active| active.packet.completion.has_firmware_consumer())
                    && self.active.iter().all(|active| {
                        active
                            .packet
                            .completion
                            .replay_witness_words()
                            .is_some_and(|words| words[0] == words[1])
                    })
            };
            let candidate = self.spared_deferred
                && self.spared_quarantine
                && !self.released
                && self.owner == Some(newest.owner)
                && unexecuted;
            if candidate && !replay {
                return Ok(());
            }
            self.replay_retirement = candidate;
            self.retirement_proved = true;
        }
        while let Some(front) = self.active.front() {
            if front.qos_pending {
                complete_qos(self.qos_owner())?;
                self.active.iter_mut().next().ok_or(EIO)?.qos_pending = false;
            }
            let front = self.active.front().ok_or(EIO)?;
            let packet = front.packet.clone();
            let completion = packet.completion.clone();
            if self.replay_retirement {
                self.replays.push(packet).map_err(|_| EIO)?;
            } else if self.spared_deferred {
                self.note_pending_failed(&packet);
                defer(Deferred::Retired(completion, Err(ENODATA)))?;
            } else {
                defer(Deferred::Release(completion))?;
            }
            drop(self.active.pop());
        }
        self.awaiting_witness = false;
        self.fault_stamp = None;
        self.retirement_proved = false;
        self.replay_retirement = false;
        self.spared_deferred = false;
        // The stamp and fully consumed ring proved the replacement retired.
        // Keeping its predecessor only on the fault path prevents recycling
        // forever: neither another retirement nor an exit kill can release it.
        Previous::retire_witnessed(&mut self.previous);
        if self.spared_quarantine {
            self.spared_quarantine = false;
            self.quarantine_error = None;
            self.timed_out_at = 0;
            self.submitted = 0;
            self.kick.clear_parent_after_recovery();
            self.quarantined = false;
            self.retire_pending = false;
            self.retirement_ready = true;
            if self.released {
                self.clear_owner(true);
            }
        }
        Ok(())
    }

    /// Both FIFOs are bounded by IN_FLIGHT. Count all retained commands of
    /// queues which this pass can release, replay or quarantine on failure.
    pub(crate) fn replay_commands(&self) -> usize {
        if self.awaiting_witness || self.replays.len != 0 {
            self.active.len + self.replays.len
        } else {
            0
        }
    }

    pub(crate) fn replay_front(&self) -> Option<Arc<Packet>> {
        self.replays.front().cloned()
    }

    /// The oldest parked compute command precedes a consumer waiting through `through`.
    pub(crate) fn replay_through(&self, through: Option<u64>) -> bool {
        self.replays
            .front()
            .is_some_and(|packet| crate::g17::job::Order::contains(through, packet.order.sequence))
    }

    /// Record a failed compute command's sequence and completion fence while its
    /// `Deferred::Retired` signal is still queued, so same-pass consumers defer
    /// until the error status is visible on its fence without retaining `Packet`
    /// or `Context`.
    pub(crate) fn note_pending_failed(&mut self, packet: &Packet) {
        let mut i = 0;
        while i < self.pending_failed.len() {
            if crate::g17::job::fence_status(&self.pending_failed[i].1) != 0 {
                self.pending_failed.swap_remove(i);
            } else {
                i += 1;
            }
        }
        let _ = self.pending_failed.push(
            (packet.order.sequence, packet.completion.fence()),
            GFP_KERNEL,
        );
    }

    /// Drop the witnessed owner only after either publication retained it or
    /// the off-lock completion collector accepted its terminal result.
    pub(crate) fn finish_replay(&mut self, packet: &Arc<Packet>) -> Result {
        if !self
            .replays
            .front()
            .is_some_and(|front| Arc::ptr_eq(front, packet))
        {
            return Err(EIO);
        }
        drop(self.replays.pop());
        self.replay_prepared = false;
        if self.replays.len == 0 {
            self.replay_error = None;
        }
        Ok(())
    }

    pub(crate) fn prepare_replay(&mut self, packet: &Arc<Packet>) -> Result {
        if !self
            .replays
            .front()
            .is_some_and(|front| Arc::ptr_eq(front, packet))
        {
            return Err(EIO);
        }
        if let Some(error) = self.replay_error {
            return Err(error);
        }
        if !self.replay_prepared {
            if !packet.completion.begin_replay() {
                return Err(EAGAIN);
            }
            packet.completion.reset_for_replay()?;
            self.replay_prepared = true;
        }
        Ok(())
    }

    pub(crate) fn fail_replays(&mut self, error: Error) {
        if self.replay_error.is_none() {
            self.replay_error = Some(error);
        }
    }

    /// Caller already stopped both processors. No firmware owner can access retained mappings.
    pub(crate) fn stopped(&mut self, defer: &mut impl FnMut(Deferred) -> Result) -> Result {
        if let Some(configuration) = self.configuration.take() { configuration.release(); }
        self.pending_failed.clear();
        while let Some(packet) = self.replays.front() {
            defer(Deferred::Retired(packet.completion.clone(), Err(EIO)))?;
            drop(self.replays.pop());
        }
        while let Some(active) = self.active.front() {
            defer(Deferred::Retired(
                active.packet.completion.clone(),
                Err(EIO),
            ))?;
            drop(self.active.pop());
        }
        Ok(())
    }
}

/// Validate the complete unpublished item budget before changing descriptors,
/// work counts or queue producers. Leave one item empty across ring wrap.
fn item_capacity(cursors: Cursors, entry_signal: bool) -> Result {
    if cursors.count != ITEM_RING_ENTRIES {
        return Err(EIO);
    }
    if cursors.producer >= cursors.count || cursors.consumer >= cursors.count {
        return Err(ERANGE);
    }
    let free = (cursors.consumer + cursors.count - cursors.producer - 1) % cursors.count;
    if free < if entry_signal { 4 } else { 3 } {
        let _ = crate::g17::capacity::refused(crate::g17::capacity::Site::ComputeItems);
        return Err(EAGAIN);
    }
    Ok(())
}

/// Retained commands are capacity, not a failed VM. Nothing has been written
/// when this check runs, so the outer publisher can wait for retirement under
/// its original admission deadline, just as it does for a full firmware ring.
fn retained_capacity(
    quarantined: bool,
    released: bool,
    active: usize,
    replays: usize,
    replay_front: bool,
) -> Result {
    if quarantined || released {
        return Err(EBUSY);
    }
    if active >= IN_FLIGHT || (replays != 0 && !replay_front) {
        return Err(EAGAIN);
    }
    Ok(())
}

/// Logical close promises a future healthy handoff, not immediate reuse.
/// Exact retirement still owns the transition.
fn release_pending(released: bool, quarantined: bool, active: usize, retiring: bool) -> bool {
    released && !quarantined && (active != 0 || retiring)
}

#[kunit_tests(asahi_g17_compute_parked_rings)]
mod parked_ring_tests {
    use super::{ring_owed, stamp_owed};

    #[test]
    fn a_ring_is_owed_until_its_stamp_covers_the_newest_kick() {
        let due = Some(true);
        // Nothing published; kicks 0x4e..=0x50 not stamped; covered, also by a newer stamp; an
        // unreadable stamp keeps it.
        assert!(!stamp_owed(Some(0), None, None));
        assert!(stamp_owed(Some(0x4d00), Some(0x50), due));
        assert!(!stamp_owed(Some(0x5000), Some(0x50), due));
        assert!(!stamp_owed(Some(0x5100), Some(0x50), due));
        assert!(stamp_owed(None, Some(0x50), due));
    }

    #[test]
    fn a_ring_is_owed_while_its_newest_kicks_stamps_are_withheld() {
        // 2026-11-24 05:05 UTC (m4.184): q70 vacated its ring with the stamp at its newest kick
        // 681 (0x2a9); the firmware stored a withheld stamp through slot 1 of the reused ring.
        assert!(stamp_owed(Some(0x2a900), Some(0x2a9), Some(false)));
        assert!(!stamp_owed(Some(0x2a900), Some(0x2a9), Some(true)));
    }

    #[test]
    fn a_ring_is_owed_while_the_device_holds_owed_stamps() {
        // 2026-11-24 16:01 UTC (m4.185): q114 vacated with its stamp at its newest kick 440
        // (0x1b8) and that kick's node stamps due; kick 439's stamp came through the reused ring
        // 5 ms later, 62 ms after a render watchdog give-up left a render's stamps owed.
        assert!(ring_owed(Some(0x1b800), Some(0x1b8), Some(true), true));
        assert!(!ring_owed(Some(0x1b800), Some(0x1b8), Some(true), false));
        // Nothing published into the ring: nothing to store through it.
        assert!(!ring_owed(Some(0x1b800), None, None, true));
    }
}

#[kunit_tests(asahi_g17_compute_admission)]
mod admission_tests {
    use super::*;

    #[test]
    fn complete_native_wait_list_fits_every_cached_slot() {
        let waits = crate::g17::kick::COMPUTE_CHANNELS;
        for slot in 0..RECORD_SLOTS {
            for index in 0..waits {
                let start = record_start(
                    slot,
                    NATIVE_WAIT_OFFSET + index * NATIVE_WAIT_STRIDE,
                    NATIVE_WAIT_STRIDE,
                    CACHED_RECORD_STRIDE,
                )
                .unwrap();
                assert!(start >= slot * CACHED_RECORD_STRIDE);
                assert!(start + NATIVE_WAIT_STRIDE <= (slot + 1) * CACHED_RECORD_STRIDE);
            }
        }
    }

    #[test]
    fn record_window_cannot_overwrite_the_next_slot() {
        // The nineteenth wait used to cross the old slot boundary silently.
        let offset = NATIVE_WAIT_OFFSET + 18 * NATIVE_WAIT_STRIDE;
        assert_eq!(
            record_start(0, offset, NATIVE_WAIT_STRIDE, RECORD_STRIDE),
            Err(EINVAL)
        );
        assert!(record_start(0, offset, NATIVE_WAIT_STRIDE, CACHED_RECORD_STRIDE).is_ok());
        assert_eq!(
            record_start(RECORD_SLOTS, 0, 1, CACHED_RECORD_STRIDE),
            Err(EINVAL)
        );
        assert_eq!(
            record_start(0, usize::MAX, 1, CACHED_RECORD_STRIDE),
            Err(EINVAL)
        );
        assert_eq!(
            record_start(0, CACHED_RECORD_STRIDE, 1, CACHED_RECORD_STRIDE),
            Err(EINVAL)
        );
        assert_eq!(
            record_start(0, CACHED_RECORD_STRIDE - 1, 1, CACHED_RECORD_STRIDE),
            Ok(CACHED_RECORD_STRIDE - 1)
        );
    }

    #[test]
    fn retained_ring_pressure_waits_without_discarding_work() {
        let mut active = Fifo::new().unwrap();
        for sequence in 0..IN_FLIGHT {
            active.push(sequence).unwrap();
        }
        assert_eq!(
            retained_capacity(false, false, active.len, 0, false),
            Err(EAGAIN)
        );
        assert_eq!(active.front(), Some(&0));
        assert_eq!(active.len, IN_FLIGHT);
        assert_eq!(active.pop(), Some(0));
        assert_eq!(
            retained_capacity(false, false, active.len, 0, false),
            Ok(())
        );
        assert_eq!(active.front(), Some(&1));
    }

    #[test]
    fn replay_front_and_terminal_ownership_remain_distinct() {
        assert_eq!(retained_capacity(false, false, 0, 1, false), Err(EAGAIN));
        assert_eq!(retained_capacity(false, false, 0, 1, true), Ok(()));
        assert_eq!(
            retained_capacity(false, false, IN_FLIGHT, 1, true),
            Err(EAGAIN)
        );
        for (quarantined, released) in [(true, false), (false, true), (true, true)] {
            assert_eq!(
                retained_capacity(quarantined, released, 0, 1, true),
                Err(EBUSY)
            );
        }
    }

    #[test]
    fn killed_compute_pool_waits_for_drain_or_post_kill_restart() {
        // M5 already proved full-queue retirement in settle_exit.
        assert!(killed_pool_settled(true, true, false, false, || false));
        // Neo: clean drain (no owed stamps, completed == submitted) recycles without a restart.
        assert!(killed_pool_settled(false, false, true, false, || false));
        // Neo: owed stamp or unsettled counters hold the pool until a post-kill restart completes.
        assert!(!killed_pool_settled(false, true, true, true, || false));
        assert!(!killed_pool_settled(false, false, false, true, || false));
        assert!(killed_pool_settled(false, true, false, true, || true));
        // Never evaluate `restarted` while a restart is still in progress.
        let mut probed = false;
        assert!(!killed_pool_settled(false, true, false, false, || {
            probed = true;
            true
        }));
        assert!(!probed);
    }

    #[test]
    fn item_refusal_is_retryable_and_preserves_the_empty_slot() {
        let n = ITEM_RING_ENTRIES;
        assert_eq!(
            item_capacity(
                Cursors {
                    producer: 0,
                    consumer: 4,
                    count: n
                },
                false
            ),
            Ok(())
        );
        assert_eq!(
            item_capacity(
                Cursors {
                    producer: 0,
                    consumer: 4,
                    count: n
                },
                true
            ),
            Err(EAGAIN)
        );
        assert_eq!(
            item_capacity(
                Cursors {
                    producer: n - 2,
                    consumer: 2,
                    count: n
                },
                false
            ),
            Ok(())
        );
        assert_eq!(
            item_capacity(
                Cursors {
                    producer: n - 2,
                    consumer: 2,
                    count: n
                },
                true
            ),
            Err(EAGAIN)
        );
        assert_eq!(
            item_capacity(
                Cursors {
                    producer: 10,
                    consumer: 10,
                    count: n
                },
                true
            ),
            Ok(())
        );
    }

    #[test]
    fn bad_item_cursors_are_not_backpressure() {
        let n = ITEM_RING_ENTRIES;
        assert_eq!(
            item_capacity(
                Cursors {
                    producer: 0,
                    consumer: 0,
                    count: 0
                },
                false
            ),
            Err(EIO)
        );
        assert_eq!(
            item_capacity(
                Cursors {
                    producer: n,
                    consumer: 0,
                    count: n
                },
                false
            ),
            Err(ERANGE)
        );
        assert_eq!(
            item_capacity(
                Cursors {
                    producer: 0,
                    consumer: n,
                    count: n
                },
                true
            ),
            Err(ERANGE)
        );
    }

    #[test]
    fn closed_owner_waits_for_its_last_command() {
        assert!(release_pending(true, false, 1, false));
        assert!(release_pending(true, false, 0, true));
        assert!(!release_pending(true, false, 0, false));
    }

    #[test]
    fn live_or_quarantined_owners_do_not_promise_capacity() {
        assert!(!release_pending(false, false, 1, true));
        assert!(!release_pending(true, true, 1, true));
    }
}

impl Queue {
    pub(crate) fn matches(&self, owner: u64, qid: u8, context: &Arc<Context>) -> Result<bool> {
        if self.owner != Some(owner) {
            return Ok(false);
        }
        if self.released
            || self.quarantined
            || self.qid() != qid
            || !self
                .binding
                .as_ref()
                .is_some_and(|binding| Arc::ptr_eq(&binding.context, context))
            || !context.is_current()
        {
            return Err(EIO);
        }
        Ok(true)
    }
    pub(crate) fn reusable(&self) -> bool {
        if self.growing || self.channel_error {
            return false;
        }
        self.installed
            && self.configuration.is_none()
            // A pool release in flight must be witnessed before any successor.
            && !matches!(self.pool_phase, PoolPhase::ReleaseSent(_))
            // A recycled killed queue is offered only once its backing is vacant (re-arm path).
            && (!self.needs_fresh_backing || self.pool_phase == PoolPhase::Vacant)
            // An issued kill still names this graph even if its commands retire
            // before the acknowledgement. It cannot acquire a successor owner.
            && self.exit.is_none()
            && self.owner.is_none()
            && self.released
            && self.retirement_ready
            && !self.quarantined
            && self.active.len == 0
            && self.replays.len == 0
            && self.previous.is_none()
            // Borrow acquisition is serialized by the device mutex. Avoid
            // touching the separate loan counter for an otherwise busy queue.
            && !self.source_hint.has_readers(&self.source_readers)
            // A successor of the same VM would take this pool without a release while the
            // firmware still walks the killed context's queues (see `vacate_candidate`).
            && !self.kill_unfinished()
    }
    /// The context this queue's record names has a kill published that the firmware has not
    /// finished, whether its owner is still bound or exited and left only its pages.
    fn kill_unfinished(&self) -> bool {
        self.context().is_some_and(|context| context.kill_unfinished())
            || self.retained_owner.as_ref().is_some_and(|pages| pages.kill_unfinished())
    }
    pub(crate) fn bind_owner(&mut self, owner: u64, context: Arc<Context>) -> Result {
        self.bind_owner_channel(owner, context, 0)
    }
    /// The owner whose compute backing this queue holds.
    pub(crate) fn backing_owner(&self) -> Option<u64> {
        self.backing_owner
    }
    /// Only the provisioning owner can retain the charged pages and ring across a rebind.
    pub(crate) fn backing_free_for(&self, owner: u64) -> bool {
        self.backing_owner == Some(owner)
    }
    /// Whether the pool pages this queue holds, given back or not, serve `required`.
    pub(crate) fn backing_fits(&self, required: ComputeCapacity) -> bool {
        self.pool.fits_capacity(required)
    }
    /// `owner` closed: its backing here is no longer kept for it. Its pages stay charged to the
    /// closed client's memory cgroup until the queue is vacated: once idle, at the latest after
    /// `COMPUTE_WARM_EXPIRY_NS` (runtime.rs), sooner past the warm cap or while the lower range
    /// is short.
    pub(crate) fn untag_backing(&mut self, owner: u64) {
        if self.backing_owner == Some(owner) {
            self.backing_owner = None;
        }
    }
    /// Takes the backing of a queue that was never published, before the queue is dropped, so
    /// that it goes back to its owner.
    pub(crate) fn take_backing(&mut self) -> Vacated {
        let binding = self.binding.as_mut();
        let (alias, descriptors) = match binding {
            Some(binding) => (binding.pool_alias.take(), binding.descriptors.take()),
            None => (None, None),
        };
        Vacated {
            _alias: alias,
            pages: self.pool.take_pages(),
            _descriptors: descriptors,
            ring: self.graph.vacate_ring(),
            park: None,
            _kit: None,
            owner: self.backing_owner.take(),
            returns: None,
        }
    }
    /// Binds a reusable physical queue with its own dedicated compute pool as an additional
    /// compute channel of `owner`.
    pub(crate) fn bind_sibling(
        &mut self,
        owner: u64,
        context: Arc<Context>,
        channel_index: u8,
    ) -> Result {
        if !self.graph.m5 || self.pool_phase != PoolPhase::Populated || self.graph.ring.is_none() {
            return Err(EBUSY);
        }
        self.bind_owner_channel(owner, context, channel_index)
    }
    fn bind_owner_channel(
        &mut self,
        owner: u64,
        context: Arc<Context>,
        channel_index: u8,
    ) -> Result {
        if !self.reusable() || !self.backing_free_for(owner) {
            return Err(EBUSY);
        }
        self.source_hint.reset_for_owner(&self.source_readers)?;
        if !context.is_current() {
            return Err(EFAULT);
        }
        let old = self.binding.as_ref().map(|binding| binding.context.clone());
        let same_vm = old
            .as_ref()
            .is_some_and(|old| Arc::ptr_eq(old.status(), context.status()) && old.is_current());
        if same_vm {
            let binding = self.binding.as_mut().ok_or(EIO)?;
            if binding.pool_alias.is_none() {
                // The same VM takes back a re-armed pool: alias the new backing.
                binding.pool_alias = Some(self.pool.map_client(context.vm())?);
            }
            if binding.descriptors.is_none() {
                binding.descriptors = Some(self.graph.descriptor_alias(context.vm())?);
            }
            self.graph.set_owner(&context)?;
            binding.context = context.clone();
            self.previous = Some(Previous {
                binding: None,
                context: old.ok_or(EIO)?,
                publication: None,
                moved: false,
            });
        } else {
            // Another VM: the pool must be fresh backing (EPERM otherwise). The queue's state
            // pages belong to one VM at a time. The previous owner's views (kick ring,
            // preemption, usage and operand state, descriptors, queue context) are unmapped
            // first, so its GPU work can no longer read or write what the new owner's work
            // leaves there; then the pages are cleared and mapped into the new VM. The queue
            // is idle (`reusable`) and the previous owner's pool release was consumed (fresh
            // backing), so the firmware no longer uses those views. The previous context,
            // whose scheduler state the queue may still run until the new owner's first
            // command, stays in `Previous`.
            if !self.pool.serves(context.vm()) {
                return Err(EPERM);
            }
            drop(self.binding.take());
            let moved = (|| -> Result<Binding> {
                self.graph.clear_client_state();
                self.kick.clear_ring()?;
                let kick_alias = self.kick.map_client(context.vm())?;
                let pool_alias = self.pool.map_client(context.vm())?;
                self.graph.bind(context.clone(), kick_alias, Some(pool_alias))
            })();
            let binding = match moved {
                Ok(binding) => binding,
                Err(error) => {
                    // Left detached: the record still names the previous owner's pages.
                    if let Some(old) = old.as_ref() {
                        self.retained_owner = Some(old.retain_firmware_pages());
                    }
                    self.needs_fresh_backing = true;
                    return Err(error);
                }
            };
            self.graph.set_owner(&context)?;
            self.binding = Some(binding);
            // A detached queue (exited owner already dropped) has nothing to supersede;
            // the new owner's record fields replace the retained pages' references.
            self.previous = old.map(|old| Previous {
                binding: None,
                context: old,
                publication: None,
                moved: true,
            });
            self.retained_owner = None;
        }
        context.mark_published();
        self.clear_binding_note();
        context.note_compute_binding(true);
        self.binding_noted = true;
        crate::g17::trace::bind(
            crate::g17::trace::COMPUTE,
            self.qid(),
            context.id(),
            if same_vm { 2 } else { 1 },
        );
        self.owner = Some(owner);
        self.channel_index = channel_index;
        self.heavy_run = 0;
        self.rearm_for = None;
        self.unpublished_binding = true;
        self.released = false;
        self.retirement_ready = false;
        self.retired_by_teardown = false;
        Ok(())
    }
    /// True allows the registry to cancel the never-published QID and drop this graph. An
    /// installed graph remains retained even after the logical owner exits without work.
    pub(crate) fn release_owner(&mut self) -> Result<bool> {
        self.clear_binding_note();
        if !self.installed && self.active.len == 0 && !self.quarantined && self.previous.is_none() {
            self.clear_owner(false);
            return Ok(true);
        }
        self.released = true;
        if self.active.len == 0 && !self.quarantined && self.configuration.is_none() {
            if let Some(previous) = self.previous.as_ref().filter(|p| p.publication.is_none()) {
                if let Err(error) = self.graph.set_owner(&previous.context) {
                    self.quarantined = true;
                    self.retired_by_teardown = true;
                    return Err(error);
                }
                let mut previous = self.previous.take().ok_or(EIO)?;
                if previous.moved {
                    // The record names the previous owner again, whose views went at the
                    // move: the queue is left detached, as for an exited owner.
                    self.binding = None;
                    self.retained_owner = Some(previous.context.retain_firmware_pages());
                    self.needs_fresh_backing = true;
                } else if let Some(binding) = previous.binding.take() {
                    self.binding = Some(binding);
                } else {
                    self.binding.as_mut().ok_or(EIO)?.context = previous.context;
                }
                self.retirement_ready = true;
            }
            // Rebinding an already detached queue has no Previous. If its
            // first command is rejected or cancelled before publication, the
            // empty active FIFO is still the original idle witness. No future
            // completion can turn retirement_ready back on for this owner.
            if self.previous.is_none() {
                self.retirement_ready = true;
            }
            if self.retirement_ready {
                self.clear_owner(true);
            }
        }
        Ok(false)
    }
    /// The last owner's file and VM are gone: its execution root was released
    /// after the scheduler-state release and command retirement were witnessed
    /// (`Context::release_execution`), and this queue is idle without an owner.
    /// Drop the binding (every alias into that VM) and the context, keeping only
    /// the scheduler page and work storage the installed queue record names.
    /// The returned binding (aliases into the exited VM and the last reference
    /// to its context) is dropped by the caller after the device mutex is
    /// released: unmapping and VM teardown must not delay other clients.
    pub(crate) fn detach_exited_owner(&mut self) -> Option<Binding> {
        if !self.reusable() {
            return None;
        }
        if self.binding.as_ref()?.context.is_current() {
            return None;
        }
        let binding = self.binding.take()?;
        self.retained_owner = Some(binding.context.retain_firmware_pages());
        // The backing stays tied to the exited VM (`pool_serves` refuses every other VM). It
        // is given back only when another VM needs this queue (`require_fresh_backing` under
        // QID pressure), not at every owner exit: releasing and re-arming the pool of each
        // exited owner's idle queue left a later command retired without a completion stamp.
        Some(binding)
    }
    /// A recycled vacant sibling queue whose descriptor ring still awaits off-lock release
    /// before re-arming with fresh backing. A ring the firmware may still store through is
    /// parked as at a vacancy (`observe_vacancy`, with `withheld` and `park_room` as there).
    pub(crate) fn take_recycled_ring(&mut self, withheld: bool, park_room: bool) -> Option<Vacated> {
        if !self.recycled_pending()
            || self.pool_phase != PoolPhase::Vacant
            || self.graph.ring.is_none()
        {
            return None;
        }
        let owed = ring_owed(self.graph.stamp().ok(), self.newest_kick, self.stores_due(), withheld);
        if owed && !park_room {
            return None;
        }
        let descriptors = self
            .binding
            .as_mut()
            .and_then(|binding| binding.descriptors.take());
        let ring = self.graph.vacate_ring();
        let (ring, park) = self.park_if_owed(ring, owed);
        Some(Vacated {
            _alias: None,
            pages: None,
            _descriptors: descriptors,
            ring,
            park,
            _kit: None,
            owner: self.backing_owner.take(),
            returns: None,
        })
    }
    /// The ring that leaves this queue, parked when `owed`. Its kicks go with it: the next ring
    /// starts without any (`newest_kick`, `newest_work`).
    fn park_if_owed(&mut self, ring: Option<DescriptorRing>, owed: bool) -> (Option<DescriptorRing>, Option<ParkedRing>) {
        let newest_kick = self.newest_kick.take();
        let work = self.newest_work.take();
        match (ring, newest_kick) {
            (Some(ring), Some(newest_kick)) if owed => {
                // The owner whose kicks the ring holds: bound, or exited and retained.
                let owner = self.binding.as_ref()
                    .map(|binding| binding.context.retain_firmware_pages())
                    .or_else(|| self.retained_owner.clone());
                (None, Some(ParkedRing { _ring: ring, _owner: owner, qid: self.qid(), newest_kick, work }))
            }
            (ring, _) => (ring, None),
        }
    }
    /// An idle retained queue whose USC backing may be given back.
    ///
    /// Never while the context this queue's record names has a kill published that the firmware
    /// has not finished, whether its owner is still bound or exited and left only its pages. The
    /// firmware handles a kill after its publication and walks the context's queues meanwhile;
    /// an idle one is no exit candidate, so no kill marks it. When its FreeListRelease went out
    /// within about 2 ms of the kill, the M4 Pro firmware crashed in agx_scheduler handling the
    /// kill (2026-11-29 and the earlier crashes on that path).
    pub(crate) fn vacate_candidate(&self) -> bool {
        self.pool_phase == PoolPhase::Populated
            && self.pool.populated()
            && (self.reusable() || self.recycled_pending())
            && !self.source_hint.has_readers(&self.source_readers)
            && !self.kill_unfinished()
    }
    /// An open client's idle compute queue whose USC backing may be given back
    /// under lower-VA pressure or after prolonged idleness.
    ///
    /// Enforces the same kill-in-flight and channel-error/configuration guards
    /// as [`Self::reusable`] / [`Self::vacate_candidate`] so `share_idle()`
    /// never strips a queue whose channel-error acknowledgment or
    /// configuration is still in flight, and requires the owning context to
    /// have no compute commands queued (`!compute_claimed()`), so a submitting
    /// owner never loses its pool before publication and the released backing
    /// is freed rather than stashed in spares.
    pub(crate) fn shareable_vacate_candidate(&self) -> bool {
        self.shareable()
            && self.pool.populated()
            && !self.channel_error
            && self.configuration.is_none()
            && !self.needs_fresh_backing
            && !self.kill_unfinished()
            && !self.context().is_some_and(|context| context.compute_claimed())
    }
    /// A recycled killed queue still holding the backing its killed work used.
    pub(crate) fn recycled_pending(&self) -> bool {
        self.needs_fresh_backing
            && self.installed
            && self.exit.is_none()
            && self.owner.is_none()
            && !self.quarantined
            && self.active.len == 0
            && self.replays.len == 0
            && self.previous.is_none()
    }
    /// Recycled queues are vacated regardless of the warm cap.
    pub(crate) fn needs_fresh_backing(&self) -> bool {
        self.needs_fresh_backing
    }
    /// Whether this queue's pool backing may be bound for `vm`.
    pub(crate) fn pool_serves(&self, vm: &mmu::Vm) -> bool {
        self.pool.serves(vm)
    }
    /// Gives a released queue's backing back for fresh backing before reuse.
    pub(crate) fn require_fresh_backing(&mut self) {
        self.needs_fresh_backing = true;
    }
    /// A pool release is in flight, or a queue waits for one, that ends with a
    /// vacant queue ready for re-arming.
    pub(crate) fn vacancy_pending(&self) -> bool {
        !self.growing && (self.pool_release_pending()
            || (self.recycled_pending() && self.pool_phase == PoolPhase::Populated))
    }
    /// Records this queue's killed context as sighted at `generation` during a restart so that
    /// this restart counts for [`Self::recycle_killed`] once it resumes.
    pub(crate) fn note_kill_sighting(&self, generation: u64) {
        if self.exit.is_some() {
            if let Some(context) = self.context() {
                context.restarted_since_kill(context.kill_acknowledged(), generation);
            }
        }
    }
    /// The firmware acknowledged the kill of this queue's closed owner (`ContextKilled`)
    /// and every killed command was settled. The QID stays killed in the firmware
    /// until a queue configuration with its QoS update set binds it to a scheduler
    /// page other than the one the firmware has for it. A new owner's first
    /// publication carries such a configuration, but its command is retired
    /// unexecuted on the still-killed queue, with a zero-duration record.
    ///
    /// On Neo, if kicks remained owed or the compute pool's completed counter has not
    /// caught up to its submitted counter, the pool stays held until either those
    /// drain or a GPU restart completes after the kill (`killed_pool_settled`), so
    /// `FreeListRelease` cannot clear a slot the firmware still references.
    ///
    /// On M5 the queue is installed again instead: the next owner's first
    /// publication sends the configuration alone and waits until the firmware
    /// consumed it (`install_m5`), so the kill is cleared before any command. The
    /// USC pool and descriptor ring are vacated and re-armed fresh as before.
    pub(crate) fn recycle_killed(
        &mut self,
        generation: u64,
        recovery_closed: bool,
    ) -> Result<bool> {
        if self.configuration.is_some() || !self.installed
            || !self.exit.as_ref().is_some_and(|exit| exit.released())
            || self.active.len != 0
            || self.replays.len != 0
            || self.previous.is_some()
        {
            return Ok(false);
        }
        let owed = stamp_owed(self.graph.stamp().ok(), self.newest_kick, self.stores_due());
        if !killed_pool_settled(
            self.graph.m5,
            owed,
            self.pool.counters_settled(),
            recovery_closed,
            || {
                self.context().is_some_and(|context| {
                    context.restarted_since_kill(context.kill_acknowledged(), generation)
                })
            },
        ) {
            return Ok(false);
        }
        self.recycle_settled()?;
        if self.graph.m5 {
            // Start over as a fresh install: no published configuration and kick
            // count zero, so the next publication installs the queue first. Kick
            // timestamps keep counting, so its stamps stay ordered.
            self.m5_install = None;
            self.published_config = None;
            self.outer_started = 0;
            self.ordinal = 0;
        }
        Ok(true)
    }
    /// A quarantined queue whose owner closed and whose every retained command was
    /// already settled, by the exact retirement witness or by an acknowledged kill,
    /// holds no pending command: the firmware consumed its item ring exactly as after
    /// a kill. Neither `reusable` nor `exit_candidate` matches it, so without this it
    /// keeps its QID and USC pool backing until processor stop, and repeated client
    /// failures exhaust the compute pool VA range. Return it to service as
    /// `recycle_killed` does.
    pub(crate) fn recycle_quarantined_idle(&mut self) -> Result<bool> {
        if !self.installed
            || !self.quarantined
            || !self.released
            || self.growing
            || self.exit.is_some()
            || self.awaiting_witness
            || self.active.len != 0
            || self.replays.len != 0
            || self.previous.is_some()
        {
            return Ok(false);
        }
        self.recycle_settled()?;
        Ok(true)
    }
    fn recycle_settled(&mut self) -> Result {
        self.graph.reset_items()?;
        self.config_cache = None;
        self.exit = None;
        self.quarantined = false;
        self.quarantine_error = None;
        self.timed_out_at = 0;
        self.failure_status_pending = false;
        self.retired_by_teardown = false;
        self.spared_quarantine = false;
        self.spared_deferred = false;
        self.retire_pending = false;
        self.awaiting_witness = false;
        self.fault_stamp = None;
        self.retirement_proved = false;
        self.replay_retirement = false;
        self.replay_error = None;
        self.replay_prepared = false;
        self.submitted = 0;
        self.kick.clear_parent_after_recovery();
        self.clear_owner(true);
        self.released = true;
        self.retirement_ready = true;
        self.needs_fresh_backing = true;
        Ok(())
    }
    pub(crate) fn released_at(&self) -> u64 {
        self.released_at
    }
    pub(crate) fn pool_vacant(&self) -> bool {
        self.pool_phase == PoolPhase::Vacant
    }
    /// No other owner is re-arming this queue.
    pub(crate) fn rearm_open(&self, owner: u64) -> bool {
        self.rearm_for.is_none_or(|reserved| reserved == owner)
    }
    pub(crate) fn reserve_rearm(&mut self, owner: u64) {
        self.rearm_for = Some(owner);
    }
    pub(crate) fn release_rearm(&mut self, owner: u64) {
        if self.rearm_for == Some(owner) {
            self.rearm_for = None;
        }
    }
    /// Publishes the release of this idle queue's free list. The caller holds the
    /// device mutex and rings the control doorbell afterwards.
    pub(crate) fn vacate(&mut self, init: &crate::g17::initdata::InitData) -> Result {
        if !self.vacate_candidate() {
            return Err(EBUSY);
        }
        let record =
            ControlRecord::FreeListRelease(self.pool.release_record(self.free_list_generation));
        let cursor = Rings::publish_control(init, &record)?;
        self.free_list_generation = self.free_list_generation.wrapping_add(1).max(1);
        self.config_cache = None;
        self.pool_phase = PoolPhase::ReleaseSent(cursor);
        self.release_sent_ns = Some(crate::g17::now_ns());
        fence(Ordering::SeqCst);
        Ok(())
    }
    /// Detaches the USC backing once the firmware's control consumer passed the
    /// release. The caller frees the returned backing after releasing the
    /// device mutex.
    /// The stamps of `newest_work`'s node are due; an unreadable node counts as not due.
    fn stores_due(&self) -> Option<bool> {
        self.newest_work.as_ref().map(|work| work.stamps_due().unwrap_or(false))
    }
    /// A command of this queue retired without its stamp, which the firmware still owes.
    pub(crate) fn owes_stamps(&self) -> bool {
        self.active.iter().any(|active| active.stamps_owed)
    }
    pub(crate) fn stamp(&self) -> Option<u32> {
        self.graph.stamp().ok()
    }
    /// `withheld`: the device holds work retired without its stamps. A ring the firmware may
    /// still store through (`ring_owed`) comes back as `Vacated::take_park`, and needs a free
    /// parking place (`park_room`); without one the vacancy waits for the next pass.
    pub(crate) fn observe_vacancy(
        &mut self,
        consumer: u32,
        producer: u32,
        withheld: bool,
        park_room: bool,
    ) -> Result<Option<Vacated>> {
        if self.growing {
            return Ok(None);
        }
        let PoolPhase::ReleaseSent(cursor) = self.pool_phase else {
            return Ok(None);
        };
        if !crate::g17::freelist::control_consumed(consumer, producer, cursor)? {
            return Ok(None);
        }
        let owed = ring_owed(self.graph.stamp().ok(), self.newest_kick, self.stores_due(), withheld);
        if owed && !park_room {
            return Ok(None);
        }
        // The retained owner binding's client alias pins the backing: detach it
        // first (the owner has exited; `reusable()` proved no previous binding).
        let alias = self
            .binding
            .as_mut()
            .and_then(|binding| binding.pool_alias.take());
        let pages = self.pool.take_pages();
        let descriptors = self
            .binding
            .as_mut()
            .and_then(|binding| binding.descriptors.take());
        let ring = self.graph.vacate_ring();
        let (ring, park) = self.park_if_owed(ring, owed);
        self.pool_phase = PoolPhase::Vacant;
        self.release_sent_ns = None;
        Ok(Some(Vacated {
            _alias: alias,
            pages,
            _descriptors: descriptors,
            ring,
            park,
            _kit: None,
            owner: self.backing_owner.take(),
            returns: None,
        }))
    }
    /// Installs fresh backing into a vacant pool; returns the descriptor row data
    /// the caller writes before binding an owner, plus any previous sibling descriptor
    /// ring to drop off-lock.
    ///
    /// A sibling's previous ring the firmware may still store through is parked as at a vacancy
    /// (`observe_vacancy`, with `withheld` and `park_room` as there); without room the rearm
    /// waits (EAGAIN) rather than drop it.
    /// Takes `pages` and `ring` only on success: on failure the queue is unchanged and both stay
    /// with the caller, to go back to their owner.
    pub(crate) fn rearm(
        &mut self,
        owner: u64,
        pages: &mut Option<crate::g17::freelist::Pages>,
        ring: &mut Option<DescriptorRing>,
        withheld: bool,
        park_room: bool,
    ) -> Result<(PoolDescriptor, Option<Vacated>)> {
        if !self.can_rearm() {
            return Err(EAGAIN);
        }
        if ring.is_none() {
            return Err(EINVAL);
        }
        let owed = self.graph.ring.is_some()
            && ring_owed(self.graph.stamp().ok(), self.newest_kick, self.stores_due(), withheld);
        if owed && !park_room {
            return Err(EAGAIN);
        }
        self.pool.rearm(pages)?;
        let descriptors = self
            .binding
            .as_mut()
            .and_then(|binding| binding.descriptors.take());
        let old_ring = self.graph.rearm_ring(ring.take().ok_or(EINVAL)?);
        self.pool_phase = PoolPhase::Populated;
        self.release_sent_ns = None;
        self.needs_fresh_backing = false;
        let (old_ring, park) = self.park_if_owed(old_ring, owed);
        let vacated = (old_ring.is_some() || park.is_some() || descriptors.is_some()).then_some(Vacated {
            _alias: None,
            pages: None,
            _descriptors: descriptors,
            ring: old_ring,
            park,
            _kit: None,
            owner: self.backing_owner,
            returns: None,
        });
        self.backing_owner = Some(owner);
        Ok((self.pool.descriptor()?, vacated))
    }
    pub(crate) fn pool_fits(&self, required: ComputeCapacity) -> bool {
        !self.growing && self.pool_phase == PoolPhase::Populated && self.pool.fits_capacity(required)
    }

    /// Only a capacity increase waits for this queue's previously published work.
    /// Other queues and ordinary submissions keep their existing concurrency.
    pub(crate) fn begin_growth(
        &mut self,
        init: &crate::g17::initdata::InitData,
        required: ComputeCapacity,
    ) -> Result<bool> {
        if self.growing {
            return Err(EAGAIN);
        }
        if self.quarantined
            || self.released
            || self.exit.is_some()
            || self.active.len != 0
            || self.replays.len != 0
            || self.previous.is_some()
            || (self.installed && !self.retirement_ready)
            || self.pool_phase != PoolPhase::Populated
        {
            return Err(EAGAIN);
        }
        if self.installed {
            let record =
                ControlRecord::FreeListRelease(self.pool.release_record(self.free_list_generation));
            let cursor = Rings::publish_control(init, &record)?;
            self.free_list_generation = self.free_list_generation.wrapping_add(1).max(1);
            self.config_cache = None;
            self.pool_phase = PoolPhase::ReleaseSent(cursor);
            self.release_sent_ns = Some(crate::g17::now_ns());
        } else {
            self.pool_phase = PoolPhase::Vacant;
            self.release_sent_ns = None;
        }
        self.growing = true;
        self.growth = Some(required);
        Ok(self.installed)
    }

    pub(crate) fn finish_growth(
        &mut self,
        init: &crate::g17::initdata::InitData,
        pages: &mut Option<crate::g17::freelist::Pages>,
        alias: &mut Option<mmu::KernelMapping>,
    ) -> Result<Vacated> {
        // The fresh backing must provide what the growth was begun for.
        let target = self.growth.filter(|_| self.growing).ok_or(EAGAIN)?;
        if !pages.as_ref().ok_or(EINVAL)?.fits_capacity(target) {
            return Err(EAGAIN);
        }
        if let PoolPhase::ReleaseSent(cursor) = self.pool_phase {
            let consumer = init.control_consumer()?.load(Ordering::Acquire);
            let producer = init.control_producer()?.load(Ordering::Acquire);
            if !crate::g17::freelist::control_consumed(consumer, producer, cursor)? {
                return Err(EAGAIN);
            }
        }
        if alias.is_none() {
            return Err(EINVAL);
        }
        let fresh = pages.as_ref().ok_or(EINVAL)?;
        let binding = self.binding.as_mut().ok_or(EFAULT)?;
        // No ownership moves before every fallible descriptor/header operation.
        // The old release is consumed; no queue can use this row until commit.
        init.install_compute_pool(fresh.descriptor(self.pool.id())?)?;
        self.pool.replace_pages(pages)?;
        let old_alias = core::mem::replace(&mut binding.pool_alias, alias.take());
        self.pool_phase = PoolPhase::Populated;
        self.release_sent_ns = None;
        self.growing = false;
        self.growth = None;
        let owner = self.backing_owner;
        self.backing_owner = self.owner;
        Ok(Vacated {
            _alias: old_alias,
            pages: pages.take(),
            _descriptors: None,
            ring: None,
            park: None,
            _kit: None,
            owner,
            returns: None,
        })
    }

    pub(crate) fn growth_token(&self) -> Option<Growth> {
        self.growing.then_some(Growth {
            qid: self.qid(),
            phase: self.pool_phase,
        })
    }

    /// Transfer an abandoned builder's release back to the event worker. Do not
    /// revoke the published release or free backing here: vacancy still requires
    /// its exact control-consumer witness. A different transaction is untouched.
    pub(crate) fn abort_growth(&mut self, token: Growth) -> Result<Option<bool>> {
        if !self.growing || self.qid() != token.qid || self.pool_phase != token.phase {
            return Ok(None);
        }
        self.growing = false;
        self.growth = None;
        self.release_owner().map(Some)
    }

    /// Exact host identity remains valid even when several commands share an ioctl ID.
    pub(crate) fn owns_packet(&self, packet: &Arc<Packet>) -> bool {
        self.active
            .iter()
            .any(|active| Arc::ptr_eq(&active.packet, packet))
    }

    /// `packet` retired and its command only holds its descriptor (`Active::stamps_owed`).
    pub(crate) fn retired_held(&self, packet: &Arc<Packet>) -> bool {
        self.active
            .iter()
            .any(|active| active.stamps_owed && Arc::ptr_eq(&active.packet, packet))
    }

    /// The watchdog gave up on `packet`, the oldest command still to retire, and the firmware
    /// wrote its completion record: end its stamp wait, so that the next pass retires it on the
    /// record, its stamp owed, instead of the watchdog failing it. Not on M5, whose record can
    /// precede the command's writes.
    pub(crate) fn expire_stamp_wait(&mut self, packet: &Arc<Packet>) -> bool {
        if self.quarantined || self.graph.m5 {
            return false;
        }
        match self.active.iter_mut().find(|active| !active.stamps_owed) {
            Some(head) if Arc::ptr_eq(&head.packet, packet) && head.observed.is_some() => {
                head.observed_at = Some(retirement::STAMP_WAIT_EXPIRED);
                true
            }
            _ => false,
        }
    }

    /// A watchdog settles spared, deferred waiters without changing their VM status.
    /// Fully ticketed spared work can still return this queue after its drain witness.
    ///
    /// Spared, deferred work is work a recovery dropped before it ran (the quarantine's
    /// ENODATA) whose witness did not come before this queue's job watchdog expired: it fails
    /// with ENODATA too. ETIMEDOUT would reach the client as a lost device (`fail_while_owned`
    /// reports every error but ENODATA and ECANCELED), for work it never got to run.
    pub(crate) fn timeout(
        &mut self,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result<Option<Arc<VmStatus>>> {
        let fresh = !self.quarantined;
        let return_spared = self.active.len != 0
            && self
                .active
                .iter()
                .all(|active| active.packet.completion.spared() && active.ticket.is_some());
        if self.spared_deferred {
            for active in self.active.iter_mut() {
                if !active.failure_deferred {
                    defer(Deferred::FailedOwned(
                        active.packet.completion.clone(),
                        ENODATA,
                    ))?;
                    active.failure_deferred = true;
                }
            }
            self.spared_deferred = false;
        }
        let result = self.quarantine(ETIMEDOUT, defer);
        if fresh {
            self.spared_quarantine = return_spared;
            self.timed_out_at = now_ns().max(1);
        }
        result
    }

    pub(crate) fn cancel(
        &mut self,
        packet: &Arc<Packet>,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result<bool> {
        if !self.owns_packet(packet) {
            return Ok(false);
        }
        if self.quarantined {
            if self.spared_deferred {
                for active in self.active.iter_mut() {
                    if !active.failure_deferred {
                        defer(Deferred::FailedOwned(
                            active.packet.completion.clone(),
                            ECANCELED,
                        ))?;
                        active.failure_deferred = true;
                    }
                }
                self.spared_deferred = false;
            }
            return Ok(true);
        }
        self.released = true;
        self.retired_by_teardown = true;
        if let Some(active) = self
            .active
            .iter_mut()
            .find(|a| Arc::ptr_eq(&a.packet, packet))
        {
            if !active.failure_deferred {
                defer(Deferred::FailedOwned(
                    active.packet.completion.clone(),
                    ECANCELED,
                ))?;
                active.failure_deferred = true;
            }
        }
        Ok(true)
    }
    /// Firmware is halted and publication is closed while its target is copied.
    pub(crate) fn publish_recovery_target(&self) -> Result {
        let Some(target) = self.graph.pointers.recovery_target else {
            return Ok(());
        };
        let producer = self
            .graph
            .graph
            .word(CURSORS + self.graph.pointers.producer)?
            .load(Ordering::Relaxed);
        self.graph
            .graph
            .word(CURSORS + target)?
            .store(producer, Ordering::Relaxed);
        Ok(())
    }

    /// The newest covered kick of a QID subsumes its earlier prefix; later independent work
    /// must not become a dependency. Errors are observed before returning any firmware token.
    pub(crate) fn dependency(
        &self,
        owner: u64,
        status: &Arc<VmStatus>,
        through: Option<u64>,
        recovery_state: u32,
    ) -> Result<Option<crate::g17::fw::kick::KickDependency>> {
        self.dependency_checked(owner, status, through, recovery_state, false)
    }

    /// As [`Self::dependency`], additionally requiring every covered active kick to carry a
    /// visible completion (`DRM_ASAHI_COMPUTE_VISIBLE_COMPLETION`) when `require_visible` is set.
    /// A covered kick without visible completion returns `EAGAIN` so the consumer waits for it
    /// to retire on the host.
    pub(crate) fn dependency_checked(
        &self,
        owner: u64,
        status: &Arc<VmStatus>,
        through: Option<u64>,
        recovery_state: u32,
        require_visible: bool,
    ) -> Result<Option<crate::g17::fw::kick::KickDependency>> {
        if through.is_none() || self.owner != Some(owner) {
            return Ok(None);
        }
        // A covered compute command parked for replay (or failed with its
        // deferred fence signal still pending in this pass) has left `active`
        // without a replacement kick; ask the consumer to retry once it
        // republishes or its terminal fence status is visible.
        if self.replay_through(through)
            || self.pending_failed.iter().any(|(sequence, fence)| {
                crate::g17::job::Order::contains(through, *sequence)
                    && crate::g17::job::fence_status(fence) == 0
            })
        {
            return Err(EAGAIN);
        }
        let mut newest = None;
        for active in self
            .active
            .iter()
            .filter(|a| crate::g17::job::Order::contains(through, a.packet.order.sequence))
        {
            if require_visible {
                let visible = matches!(
                    &active.packet.command,
                    crate::g17::command::Validated::Compute { visible_completion: true, .. }
                );
                if !visible {
                    return Err(EAGAIN);
                }
            }
            newest = Some(active);
        }
        let Some(active) = newest else {
            return Ok(None);
        };
        if self.quarantined && self.spared_quarantine {
            return Err(ECANCELED);
        }
        if !Arc::ptr_eq(active.packet.completion.status(), status)
            || self.quarantined
            || recovery_state != 0
        {
            return Err(EIO);
        }
        let ticket = active.ticket.ok_or(EIO)?;
        let state = crate::g17::job::fence_status(&active.packet.completion.fence());
        if state < 0 {
            return Err(crate::g17::dependency::PRODUCER_FAILED);
        }
        if state > 0 {
            return Ok(None);
        }
        active.packet.completion.note_firmware_consumer();
        let kick = crate::g17::fw::kick::KickTimestamp::new(ticket.kick).ok_or(EIO)?;
        Ok(Some(
            crate::g17::fw::kick::KickDependency::new(self.qid(), kick).ok_or(EIO)?,
        ))
    }
}

/// Validate the individual slot before deriving an offset into its allocation.
/// Allocation-wide checks cannot detect a write into the following live slot.
fn record_start(slot: usize, offset: usize, window: usize, stride: usize) -> Result<usize> {
    if slot >= RECORD_SLOTS || offset > stride || window > stride - offset {
        return Err(EINVAL);
    }
    slot.checked_mul(stride)
        .and_then(|start| start.checked_add(offset))
        .ok_or(EINVAL)
}

impl Graph {
    fn record<T: Copy>(
        &mut self,
        slot: Option<usize>,
        offset: usize,
        window: usize,
        value: T,
    ) -> Result<u64> {
        self.record_ref(slot, offset, window, &value)
    }

    fn record_ref<T: Copy>(
        &mut self,
        slot: Option<usize>,
        offset: usize,
        window: usize,
        value: &T,
    ) -> Result<u64> {
        let (object, start) = if let Some(slot) = slot {
            let (object, stride): (&mut KernelObject, usize) = if offset == ANNOUNCE {
                (&mut self.records, RECORD_STRIDE)
            } else {
                (&mut self.cached_records, CACHED_RECORD_STRIDE)
            };
            (object, record_start(slot, offset, window, stride)?)
        } else {
            let start = record_start(0, offset, window, GRAPH_SIZE - 0x6800)?;
            (&mut self.graph, 0x6800 + start)
        };
        let len = core::mem::size_of::<T>();
        if len > window {
            return Err(EINVAL);
        }
        let pointer = object.pointer(start, window)?;
        // SAFETY: The checked record window is not named by any unconsumed item pointer. The
        // queue lock excludes other host publishers, and no Rust reference to it is formed.
        unsafe {
            core::ptr::copy_nonoverlapping(core::ptr::from_ref(value).cast::<u8>(), pointer, len);
            if window > len {
                pointer.add(len).write_bytes(0, window - len);
            }
        }
        fence(Ordering::SeqCst);
        Ok(object.gpu_va() + start as u64)
    }
    fn append(&self, expected: u32, address: u64, before_publish: impl FnOnce()) -> Result<u32> {
        self.append_to(self.cursors()?, expected, address, before_publish)
    }
    /// Appends against `cursors`: a fresh read, or an M5 publication's snapshot whose
    /// producer the publication advanced itself (see `publish_with_native_waits`).
    fn append_to(
        &self,
        cursors: Cursors,
        expected: u32,
        address: u64,
        before_publish: impl FnOnce(),
    ) -> Result<u32> {
        if cursors.producer != expected
            || cursors.count != ITEM_RING_ENTRIES
            || expected >= ITEM_RING_ENTRIES
        {
            return Err(EBUSY);
        }
        let next = (expected + 1) % ITEM_RING_ENTRIES;
        if next == cursors.consumer {
            return Err(EBUSY);
        }
        let slot = self.graph.dword(ITEMS + expected as usize * 8)?;
        let producer = self.graph.word(CURSORS + self.pointers.producer)?;
        if slot.load(Ordering::Relaxed) != 0 {
            return Err(EBUSY);
        }
        before_publish();
        slot.store(address, Ordering::Relaxed);
        fence(Ordering::SeqCst);
        producer.store(next, Ordering::Relaxed);
        Ok(next)
    }
}

/// Borrowed device operations used during one publication. Implementations borrow the initdata,
/// coprocessor and accounting fields separately from the Registry that owns physical queues.
pub(crate) trait Host {
    fn next_compute_publication(&mut self) -> Result<u64>;
    fn epoch(&self) -> Result<(u64, u32)>;
    fn prepare_compute_shared(&mut self) -> Result;
    fn qos_publish(
        &mut self,
        owner: qos::Owner,
        scheduler: u64,
        policy: crate::g17::fw::queue::Policy,
    ) -> Result<qos::Publication>;
    fn qos_cancel(&mut self, publication: qos::Publication) -> Result;
    fn publish_qid(&mut self, id: kick::Id) -> Result;
    fn register_queue(&mut self, queue: &crate::g17::fw::kick::KsmQueue) -> Result;
    fn publish_outer(&mut self, priority: u8, slot: &crate::g17::fw::channels::WorkSlot) -> Result;
    fn notify(&mut self, message: u64) -> Result;
    fn note_submission(&mut self) -> Result;
    fn submit_m5(&mut self, submission: &crate::g17::fw::m5::queue::HardwareSubmission) -> Result;
    fn configure_m5(&mut self, submission: &crate::g17::fw::m5::queue::HardwareSubmission) -> Result;
}

impl Queue {
    pub(crate) fn spared_pending(&self) -> bool {
        self.quarantined && self.spared_quarantine && self.awaiting_witness
    }

    /// Retains the packet before any potentially visible store. An error before publication
    /// rolls back its work count; every ambiguous error quarantines the graph and packet.
    pub(crate) fn publish(
        &mut self,
        packet: Arc<Packet>,
        dependencies: &[crate::g17::fw::kick::KickDependency],
        host: &mut impl Host,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result {
        self.publish_with_native_waits(packet, dependencies, &[], host, defer)
    }

    pub(in crate::g17) fn publish_with_native_waits(
        &mut self,
        packet: Arc<Packet>,
        dependencies: &[crate::g17::fw::kick::KickDependency],
        native: &[crate::g17::sync_input::NativeWait],
        host: &mut impl Host,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result {
        use crate::g17::fw::{
            channels::WorkSlot,
            compute::{ComputeArgs, ComputeDescriptor, COMPUTE_KICK_EVENT_MASK, COMPUTE_QOS_CLASS},
            kick::{KickArgs, KickQos},
        };
        let (epoch, addresses) = self.publication_preflight(&packet, host)?;
        let crate::g17::command::Validated::Compute {
            matrix_ops: requested_matrix_ops,
            cdm_auxiliary_allocation,
            plan,
            intersections,
            m5_scratch,
            scratch,
            usc_base,
            cdm_va,
            cdm_end_va,
            sampler_heap_va,
            sampler_count,
            attachments,
            ..
        } = &packet.command
        else {
            return Err(EINVAL);
        };
        let (intersection, m5_intersection) = match intersections.as_deref() {
            Some(tables) => (&tables.g17p, &tables.m5),
            None => (
                &crate::g17::fw::compute::IntersectionTables::NONE,
                &crate::g17::fw::m5::compute::IntersectionTables::NONE,
            ),
        };
        let m5_scratch = *m5_scratch;
        if !self.graph.m5 && (*requested_matrix_ops || *cdm_auxiliary_allocation != 0) { return Err(EINVAL); }
        if self.graph.m5 {
            // Validation refuses a sampler heap on M5, and M5 completion waits ride the
            // kick's dependencies (publish_compute_inputs).
            if *sampler_count != 0 || !native.is_empty() { return Err(EINVAL); }
            if plan.is_some_and(|plan| !self.pool.fits(Some(plan.geometry))) { return Err(EINVAL); }
            self.install_m5(&packet, host)?;
        }
        let work = packet.completion.work_state()?;
        let work_word = work.word();
        if work_word == u32::MAX {
            return Err(EINVAL);
        }
        let work_node = work.node_va()?;
        let kick_timestamp = self.kick.timestamp();
        let kick_parent = self.kick.parent();
        let qid = self.qid();
        let ordinal = self.ordinal.checked_add(1).ok_or(EOVERFLOW)?;
        let (descriptor_high, descriptor_low) =
            self.graph.descriptor_vas(kick_timestamp.slot() as u8)?;
        // The kick names the buffers the dispatch writes in an MCache table, which speeds up
        // fills. Render kicks name none (`render::Pair::publish`).
        let mcache_writes = if self.graph.mcache && !self.graph.m5 {
            attachments.as_slice()
        } else {
            &[][..]
        };
        let mcache_context: u8 = packet.context.id().try_into()?;
        let mcache = if self.graph.m5 {
            None
        } else {
            ComputeDescriptor::mcache_table(descriptor_low, mcache_writes.len())?
        };
        let first = self.ordinal == 0 && (self.graph.m5 || !self.installed);
        // The first prototype only waits on an installed consumer channel.
        // A retry without a published source falls back to completion on CPU.
        if first && !native.is_empty() {
            return Err(EAGAIN);
        }
        if native.len() > crate::g17::kick::COMPUTE_CHANNELS {
            return Err(EINVAL);
        }
        let entry_signal = first
            || dependencies
                .iter()
                .any(|dependency| dependency.qid() != qid);
        // On M5 one read of the item-ring cursors serves the whole publication: the producer is
        // the host's and only this publication moves it, and the consumer only advances, so the
        // snapshot is conservative for the room, record-slot and reclaim checks.
        let mut snapshot = None;
        if self.graph.m5 {
            // The configuration and its notification are the only items an M5 kick appends.
            let cursors = self.graph.cursors()?;
            if cursors.count != ITEM_RING_ENTRIES {
                return Err(EIO);
            }
            if cursors.producer >= cursors.count || cursors.consumer >= cursors.count {
                return Err(ERANGE);
            }
            let free = (cursors.consumer + cursors.count - cursors.producer - 1) % cursors.count;
            if free < 2 {
                return Err(ENOSPC);
            }
            snapshot = Some(cursors);
        } else {
            item_capacity(self.graph.cursors()?, entry_signal)?;
        }
        if !native.is_empty() {
            let cursors = self.graph.cursors()?;
            let free = (cursors.consumer + cursors.count - cursors.producer - 1) % cursors.count;
            if free < (if entry_signal { 4 } else { 3 }) + native.len() as u32 {
                return Err(EAGAIN);
            }
        }
        let record_slot = (self.graph.m5 || !first).then_some(self.ordinal as usize % RECORD_SLOTS);
        if let Some(slot) = record_slot {
            self.graph.ensure_record_slot(slot, snapshot)?;
        }
        let timestamp_va = if self.graph.m5 {
            packet.completion.bind_m5_compute_timestamps(
                self.graph.m5_timestamps.as_ref().ok_or(EINVAL)?,
                record_slot.ok_or(EINVAL)? * 16)?
        } else { packet.completion.compute_timestamp_va()? };
        let context_id: u16 = packet.context.id().try_into()?;
        let stamp_va = self.graph.support.gpu_va() + STAMP as u64;
        let aux_stamp_va = stamp_va + 8;
        let status_va = [
            self.graph.support.gpu_va() + 0x310,
            self.graph.support.gpu_va() + 0x318,
        ];
        let legacy_args = (!self.graph.m5).then(|| ComputeArgs {
            program: self.graph.program,
            intersection: *intersection,
            scratch: *scratch,
            usc_base: *usc_base,
            cdm_va: *cdm_va,
            cdm_end_va: *cdm_end_va,
            sampler_heap_va: *sampler_heap_va,
            sampler_count: *sampler_count,
            descriptor_va: descriptor_low,
            context_id,
            context_generation: packet.context.generation(),
            work_state: work_word,
            work_state_va: work_node,
            qid,
            kick_count: self.ordinal,
            kick: kick_timestamp,
            preempt_va: addresses.preempt,
            operand_state_va: addresses.operand,
            operand: self.graph.operand_state,
            usage_va: addresses.usage,
            usage_fw_va: self.graph.usage.gpu_va(),
            free_list_slot: u32::from(self.pool.id()),
            free_list_control_va: self.pool.control_va(),
            stamp_va,
            aux_stamp_va,
            status_va,
            timestamp_va,
        });
        let identity = ConfigIdentity {
            scheduler: packet.context.scheduler_va(),
            qos: packet.context.qos_id(),
            context: packet.context.id(),
        };
        let policy = packet.context.policy();
        let activation = activation::Publication::new(
            self.outer_started, policy.priority(), self.graph.m5);
        let cached = self
            .config_cache
            .and_then(|(config, at)| (at == epoch).then_some(config));
        let free_list_binding = FreeListBinding {
            va: self.pool.control_va(),
            generation: self.free_list_generation,
            slot: u32::from(self.pool.id()),
        };
        let steady_config = !first
            && !activation.refresh
            && self.published_config == Some(identity)
            && cached.as_ref().is_some_and(|c| {
                c.matches_steady_compute(
                    context_id,
                    &free_list_binding,
                    identity.scheduler,
                    policy,
                    identity.qos,
                    packet.context.owner_pid(),
                )
            });
        let built_config = if steady_config {
            None
        } else {
            Some(self.queue_config(
                &identity,
                first,
                activation.refresh,
                context_id,
                policy,
                &packet,
            )?)
        };
        let config_ref = built_config.as_ref().or(cached.as_ref()).ok_or(EIO)?;
        let send_config = self.graph.m5
            || first
            || (!steady_config && super::render::publication::required(cached, *config_ref));
        let matrix_ops = self.graph.m5 && *requested_matrix_ops;
        let m5_board = if self.graph.m5 { Some(self.graph.board.ok_or(EINVAL)?) } else { None };
        // Each physical QID owns a single preemption/operand/usage/status/stamp set: only take the
        // pipelined parent class once every earlier kick on this physical channel has retired.
        // On multi-channel boards (M5 Pro), concurrency comes strictly from independent kicks
        // running across distinct sibling QIDs because they carry no barrier on each other.
        let parent_retired = self.active.len == 0
            && self.replays.len == 0
            && !self.quarantined
            && !self.awaiting_witness;
        let parent_class = m5_board
            .map(|board| crate::g17::fw::m5::compute::parent_dependency(board, parent_retired));
        let multi_channel = m5_board.is_some_and(crate::g17::fw::m5::compute::multi_channel);
        let (m5_ordinal, m5_object_ids) = if multi_channel {
            packet.context.next_compute_identity()
        } else {
            (self.ordinal, 0x0000_0001_0000_0001)
        };
        let m5_args = m5_board.zip(parent_class).map(|(board, parent_class)| {
            let tuple = crate::g17::fw::m5::compute::kick_tuple(board, parent_class);
            crate::g17::fw::m5::compute::DescriptorArgs {
            registers: crate::g17::fw::m5::compute::RegisterArgs {
                matrix_ops,
                scratch: m5_scratch,
                intersection: *m5_intersection,
                auxiliary_allocation: *cdm_auxiliary_allocation,
                preempt_va: addresses.preempt, cdm_va: *cdm_va, operand_va: addresses.operand,
                usage_va: addresses.usage, free_list_slot: u32::from(self.pool.id()),
                context_id, work_state: work_word,
                object_ids: m5_object_ids,
                resource_policy: plan.map_or(
                    if board.g17p_regs() { 0x60_0040_0020 } else { 0xf5_0040_0020 },
                    |p| u64::from(p.pressure) << 32 | 0x0040_0020,
                ),
                preempt_state_offset: tuple.preempt_state_offset,
                // The board's core layout sizes the operand state, as on G17P.
                operand_region_bytes: self.graph.operand_state.bank_bytes(),
                operand_aux_offset: self.graph.operand_state.tail_offset(),
                operand_bytes: self.graph.operand_state.size, resource_control: plan.map_or(
                    // macOS 27.0 on the J813 runs every compute program with one secondary and
                    // one imageblock unit beside the primary one (0x0104054b).
                    if board.j813_forms() { 0x0104_054b } else { 0x54b }, |p| p.resource_flags),
                dispatch_control: crate::g17::fw::m5::compute::dispatch_control(board, tuple.dispatch_base),
                auxiliary_control: tuple.auxiliary_control,
                g17p_regs: board.g17p_regs(),
            },
            common26_tail: board.graph.is_common26(),
            descriptor_va: descriptor_low,
            // M5 Pro's descriptors carry the shared context ordinal as both submit_sequence and
            // completion_ordinal. The J813 forms carry the queue's ordinal one-based, never zero,
            // for their firmware cross waits (Board::firmware_cross_waits).
            submit_sequence: if board.completion_inputs() {
                u64::from(m5_ordinal)
            } else if board.j813_forms() {
                u64::from(m5_ordinal) + 1
            } else {
                0
            },
            work_state_va: work_node,
            cdm_end_va: *cdm_end_va, stamp_va: [stamp_va, aux_stamp_va],
            stamp_value: crate::g17::fw::stamp_value(kick_timestamp.get() as u32), qid: u32::from(qid),
            channel_index: if multi_channel { u32::from(self.channel_index) } else { 0 },
            kick_timestamp: kick_timestamp.get(),
            completion_ordinal: crate::g17::fw::m5::compute::completion_ordinal(board, m5_ordinal),
            status_va, timestamp_va: [timestamp_va, timestamp_va + 8],
            shared_control_va: self.pool.control_va(),
            event_metadata: crate::g17::fw::m5::compute::completion_forms(board).1,
            usage_fw_va: self.graph.usage.gpu_va(),
            completion_identity: crate::g17::fw::m5::compute::completion_forms(board).0,
        }});
        // Explicit dependencies take the board's class
        // ([`crate::g17::fw::m5::compute::explicit_dependency`]); the implicit parent, last,
        // takes its own ([`crate::g17::fw::m5::compute::parent_dependency`]).
        let mut m5_dependency_types = [0u8; crate::g17::fw::kick::KICK_DEPENDENCIES];
        let m5_dep_count = dependencies.len().checked_add(1).ok_or(EINVAL)?;
        if let (Some(board), Some(class)) = (m5_board, parent_class) {
            if m5_dep_count > m5_dependency_types.len() {
                return Err(EINVAL);
            }
            if !dependencies.is_empty() {
                m5_dependency_types[..dependencies.len()]
                    .fill(crate::g17::fw::m5::compute::explicit_dependency(board));
            }
            m5_dependency_types[dependencies.len()] = class;
        }
        let kick_args = KickArgs {
            qid,
            timestamp: kick_timestamp,
            parent: kick_parent,
            ancestor: None,
            barriers: dependencies,
            dependency_types: self.graph.m5.then_some(&m5_dependency_types[..dependencies.len() + 1]),
            descriptor_va: descriptor_high,
            queue_va: self.graph.graph.gpu_va(),
            qos: KickQos {
                slot: identity.qos,
                class: COMPUTE_QOS_CLASS,
            },
            mcache,
            event_mask: match m5_board {
                Some(board) => crate::g17::fw::m5::compute::kick_event_mask(board, identity.context)?,
                None => COMPUTE_KICK_EVENT_MASK,
            },
            register_arrays: if self.graph.m5 {
                let g17p_regs = m5_board.is_some_and(|board| board.g17p_regs());
                crate::g17::fw::m5::compute::bindings(descriptor_low, m5_scratch, matrix_ops, g17p_regs)?
            } else {
                ComputeDescriptor::register_bindings(descriptor_low, *scratch, self.graph.program)?
            },
            scs_enabled: if self.graph.m5 { m5_scratch.enabled() } else { scratch.enabled() },
            compute_matrix: matrix_ops,
            priority: policy.priority(),
        };
        let published = host.next_compute_publication()?;
        self.last_published = published;
        packet.note_ordinal(published);
        self.active
            .push(Active {
                packet: packet.clone(),
                published,
                work: work.clone(),
                ticket: None,
                observed: None,
                observed_at: None,
                failure_deferred: false,
                qos_pending: false,
                // A replay keeps its spared class: its own fault must still make it guilty.
                spared_as_dropped: packet.completion.spared(),
                stamps_owed: false,
            })
            .map_err(|_| EBUSY)?;
        self.retirement_ready = false;
        let mut visible = false;
        let mut accounted = false;
        let result = (|| -> Result {
            work.add_submitted_kicks(1)?;
            accounted = true;
            let slot = kick_timestamp.slot() % DESCRIPTORS;
            let object = &mut self.graph.ring.as_mut().ok_or(EAGAIN)?.object;
            let offset = slot * COMPUTE_DESCRIPTOR_SIZE;
            if let Some(m5_args) = &m5_args {
                object.edit::<crate::g17::fw::m5::compute::Descriptor>(offset,
                    |descriptor| descriptor.write_in_place(m5_args))?;
            } else {
                let args = legacy_args.as_ref().ok_or(EIO)?;
                let prev_mcache = usize::from(self.graph.mcache_slots[slot]);
                object.edit::<ComputeDescriptor>(offset, |descriptor| {
                    descriptor.write_in_place(args, mcache_writes, mcache_context, prev_mcache)
                })?;
                self.graph.mcache_slots[slot] = mcache_writes.len() as u8;
            }
            // From here the firmware may store through this descriptor (`ring_owed`).
            self.newest_kick = Some(kick_timestamp.get());
            self.newest_work = Some(work.clone());
            if !self.graph.m5 && first {
                self.graph.context_high.as_mut().ok_or(EINVAL)?.write(
                    0x200,
                    crate::g17::fw::compute::QueueContextItem::new(
                        descriptor_high,
                        self.graph.graph.gpu_va(),
                        qid,
                    ),
                )?;
            } else if !self.graph.m5 {
                // The retained context item remains at index one; only its descriptor changes.
                self.graph.context_high.as_mut().ok_or(EINVAL)?.write(0x210, descriptor_high)?;
                let cursors = self.graph.cursors()?;
                let _ = self.graph.recycle(cursors);
            }
            if let Some(cursors) = snapshot { self.graph.recycle(cursors)?; }
            let config_va = if send_config {
                Some(self.graph.record_ref(record_slot, CONFIG, 0xc0, config_ref)?)
            } else {
                None
            };
            let cursors = match snapshot { Some(cursors) => cursors, None => self.graph.cursors()? };
            let mut wait_vas = KVec::with_capacity(native.len(), GFP_KERNEL)?;
            for (index, wait) in native.iter().enumerate() {
                let record = wait.bytes(
                    crate::g17::fw::stamp_value(kick_timestamp.get() as u32),
                    packet.order.sequence,
                );
                let address = self.graph.record(
                    record_slot,
                    NATIVE_WAIT_OFFSET + index * NATIVE_WAIT_STRIDE,
                    NATIVE_WAIT_STRIDE,
                    record,
                )?;
                wait_vas.push(address, GFP_KERNEL)?;
            }
            let kick_ring_va = self.kick.low_va();
            let prepared_kick = self.kick.prepare_entry(&kick_args)?;
            let mut producer;
            if self.graph.m5 {
                let target = self.pool.reserve_submission()?;
                let qos = host.qos_publish(qos::Owner { qid, qos: identity.qos, data_master: 2 },
                    identity.scheduler, policy).or_else(|error| {
                        self.pool.cancel_unpublished(target)?;
                        Err(error)
                    })?;
                self.active.back_mut().ok_or(EIO)?.qos_pending = true;
                // `cursors` is this publication's snapshot: no second read of the ring.
                producer = self.graph.append_to(cursors, cursors.producer, config_va.ok_or(EINVAL)?,
                    || packet.mark_published())
                    .or_else(|error| {
                        self.pool.cancel_unpublished(target)?;
                        host.qos_cancel(qos)?;
                        self.active.back_mut().ok_or(EIO)?.qos_pending = false;
                        Err(error)
                    })?;
                visible = true;
                self.unpublished_binding = false;
                // The J813 (common 26A428) reads the descriptor from the item ring, after
                // the configuration, as macOS 27.0's compute ring has it.
                if crate::g17::J813_FORMS.load(Ordering::Relaxed) {
                    producer = self.graph.append(producer, descriptor_high, || {})?;
                }
                // This Active and its Packet pins now own all visible records.
                if let Some(configuration) = self.configuration.take() { configuration.release(); }
            } else if first {
                host.register_queue(&crate::g17::fw::kick::KsmQueue::new(
                    qid,
                    kick_ring_va,
                    DataMaster::Compute,
                    policy.priority(),
                )?)?;
                producer = self.graph.first_descriptor(descriptor_high)?;
                host.prepare_compute_shared()?;
                packet.mark_published();
                visible = true;
                self.unpublished_binding = false;
                let qos = host.qos_publish(
                    qos::Owner {
                        qid,
                        qos: identity.qos,
                        data_master: 2,
                    },
                    identity.scheduler,
                    policy,
                )?;
                self.active.back_mut().ok_or(EIO)?.qos_pending = true;
                let target = self.pool.reserve_submission().or_else(|error| {
                    host.qos_cancel(qos)?;
                    self.active.back_mut().ok_or(EIO)?.qos_pending = false;
                    Err(error)
                })?;
                producer = self
                    .graph
                    .append(producer, config_va.ok_or(EINVAL)?, || {})
                    .or_else(|error| {
                        self.pool.cancel_unpublished(target)?;
                        host.qos_cancel(qos)?;
                        self.active.back_mut().ok_or(EIO)?.qos_pending = false;
                        Err(error)
                    })?;
            } else {
                let target = self.pool.reserve_submission()?;
                producer = (|| -> Result<u32> {
                    let mut before_descriptor = cursors.producer;
                    for &wait in &wait_vas {
                        before_descriptor = self.graph.append(before_descriptor, wait, || {
                            packet.mark_published();
                            visible = true;
                        })?;
                    }
                    self.graph.append(before_descriptor, descriptor_high, || {
                        packet.mark_published();
                        visible = true;
                    })
                })()
                .or_else(|error| {
                    if !visible {
                        self.pool.cancel_unpublished(target)?;
                    }
                    Err(error)
                })?;
                visible = true;
                self.unpublished_binding = false;
                let qos = host.qos_publish(
                    qos::Owner {
                        qid,
                        qos: identity.qos,
                        data_master: 2,
                    },
                    identity.scheduler,
                    policy,
                )?;
                self.active.back_mut().ok_or(EIO)?.qos_pending = true;
                if let Some(config_va) = config_va {
                    producer = self
                        .graph
                        .append(producer, config_va, || {})
                        .or_else(|error| {
                            host.qos_cancel(qos)?;
                            self.active.back_mut().ok_or(EIO)?.qos_pending = false;
                            Err(error)
                        })?;
                }
            }
            if first {
                prepared_kick.prepare_compute_install()?;
            }
            prepared_kick.commit();
            self.submitted = self.submitted.checked_add(1).ok_or(EOVERFLOW)?;
            let announce_va = if self.graph.m5 && !crate::g17::J813_FORMS.load(Ordering::Relaxed) {
                let notification = crate::g17::fw::m5::queue::notification(qid, kick_timestamp)?;
                self.graph.record_ref(record_slot, ANNOUNCE, 0x40, &notification)?
            } else {
                let announce =
                    KickAnnounce::new(qid, DataMaster::Compute, kick_timestamp, policy.priority())?;
                self.graph.record_ref(record_slot, ANNOUNCE, 0x40, &announce)?
            };
            producer = match snapshot {
                // The snapshot's consumer only lags the firmware's, and the free-room check
                // above covered both M5 items; the producer is the one this publication set.
                Some(snapshot) => self.graph.append_to(Cursors { producer, ..snapshot }, producer,
                    announce_va, || {})?,
                None => self.graph.append(producer, announce_va, || {})?,
            };
            fence(Ordering::SeqCst);
            // Only the first kick installs a predecessor record. A later kick that names another
            // queue's kick depends on it through the kick entry alone.
            if first && !self.graph.m5 {
                let predecessor = KickPredecessor::new(qid, kick_parent)?;
                let predecessor_va =
                    self.graph
                        .record_ref(record_slot, PREDECESSOR, 0x400, &predecessor)?;
                producer = self.graph.append(producer, predecessor_va, || {})?;
            }
            if let Some(slot) = record_slot {
                self.graph.record_ends[slot] = Some(producer);
            }
            host.publish_qid(self.kick.id())?;
            host.publish_outer(
                policy.priority(),
                &WorkSlot::new(
                    DataMaster::Compute,
                    self.graph.graph.gpu_va(),
                    qid,
                    producer.try_into()?,
                    activation.first,
                )?,
            )?;
            let notify_activation = activation.first;
            self.outer_started = activation.next_started;
            self.installed = true;
            self.published_config = Some(identity);
            if send_config {
                if let Some(config) = built_config {
                    self.config_cache = Some((config, epoch));
                }
            }
            self.ordinal = ordinal;
            let (accepted, state) = host.epoch()?;
            if state != 0 || accepted != epoch {
                return Err(EIO);
            }
            let ticket = Ticket {
                owner: self.owner.ok_or(EIO)?,
                submission: packet.order.sequence,
                context_id: packet.context.id(),
                qid,
                descriptor: descriptor_high,
                work_node,
                kick: kick_timestamp.get(),
                ordinal,
                item_producer: producer,
                item_count: ITEM_RING_ENTRIES,
                epoch,
            };
            self.active.back_mut().ok_or(EIO)?.ticket = Some(ticket);
            if let Some(previous) = self.previous.as_mut() {
                if previous.publication.is_none() {
                    previous.publication = Some((packet.order.sequence, epoch));
                }
            }
            // Every publication rings its own pipe and priority class, as render
            // publication does: pipe 2 (compute) in bits 1:0, priority class in
            // bits 3:2. The generic work doorbell left the firmware to find the
            // ring itself and delayed dispatch.
            fence(Ordering::SeqCst);
            if self.graph.m5 {
                // macOS's order on this firmware: the host-port transaction, with core gating
                // held off across it (Host::submit_m5), then the work doorbell. Rung first, the
                // doorbell can be served before the advance lands; the firmware then finds
                // nothing new and goes idle, and the advance alone never wakes it, so the kick
                // never runs. Held gating is what lets the advance land first: without the
                // hold, gated cores did not take it.
                host.submit_m5(&crate::g17::fw::m5::queue::HardwareSubmission::compute(
                    qid, self.kick.low_va(), policy.priority(),
                    first || notify_activation)?)?;
            }
            host.notify((0x83 << 48) | 0x02 | u64::from(policy.priority()) << 2)?;
            if !packet.cancel_requested() {
                if let Some(dependency) =
                    crate::g17::fw::kick::KickDependency::new(qid, kick_timestamp)
                {
                    packet.completion.note_source_published(
                        crate::g17::fence::PublishedSource {
                            epoch,
                            published,
                            dependency,
                            stamp_va: self.graph.support.gpu_va() + STAMP as u64,
                            execution_share: packet.context.execution_share_id(),
                            readers: self.source_readers.clone(),
                            render: false,
                        },
                    );
                    if packet.cancel_requested() {
                        packet.completion.clear_source_published();
                    }
                }
            }
            crate::g17::trace::publish(crate::g17::trace::COMPUTE, qid, ordinal, &packet);
            host.note_submission()
        })();
        if let Err(error) = result {
            if !visible {
                if accounted {
                    if let Err(error) = work.cancel_unpublished_kicks(1) {
                        self.terminal =
                            self.quarantine(error, defer)?.map(|status| (status, error));
                        return Err(error);
                    }
                }
                drop(self.active.pop_back());
                return Err(error);
            }
            self.terminal = self.quarantine(error, defer)?.map(|status| (status, error));
            return Err(error);
        }
        Ok(())
    }

    /// The firmware consumes an empty channel installation before host-port
    /// configuration. EAGAIN leaves the packet unpublished and is retried by
    /// the common runtime with the device mutex released.
    fn retire_configuration(&mut self, epoch: u64) -> Result {
        let Some(configuration) = self.configuration.as_ref() else { return Ok(()); };
        if !configuration.consumed(self.graph.cursors()?, epoch) { return Ok(()); }
        self.configuration.take().ok_or(EIO)?.release();
        if self.ordinal == 0 && self.active.len == 0 && self.replays.len == 0 {
            self.retirement_ready = true;
            if self.released { self.clear_owner(false); }
        }
        Ok(())
    }

    /// The installation and health state a timed-out publication reports (diagnostics):
    /// whether the queue was installed, the item an M5 installation waits for the firmware to
    /// consume and how far it got, an outstanding configuration, and quarantine.
    pub(crate) fn admission_state(&self) -> AdmissionState {
        AdmissionState {
            installed: self.installed,
            m5_install_end: self.m5_install,
            consumer: self.graph.cursors().ok().map(|cursors| cursors.consumer),
            configuration: self.configuration.is_some(),
            ordinal: self.ordinal,
            quarantined: self.quarantined,
            awaiting_witness: self.awaiting_witness,
        }
    }

    fn install_m5(&mut self, packet: &Arc<Packet>, host: &mut impl Host) -> Result {
        // Installed, configuration released and a kick published: nothing to check, and no
        // reads of shared memory under the device mutex.
        if self.m5_install.is_some() && self.ordinal != 0 && self.configuration.is_none() {
            return Ok(());
        }
        let (epoch, state) = host.epoch()?;
        if state == 0 { self.retire_configuration(epoch)?; }
        if let Some(end) = self.m5_install {
            return if self.graph.cursors()?.consumer == end || self.ordinal != 0 { Ok(()) }
                else { Err(EAGAIN) };
        }
        let context = &packet.context;
        let policy = context.policy();
        let config = QueueConfig::new(&QueueConfigArgs {
            target: QueueConfigTarget::Compute, kick_ring_va: self.kick.low_va(),
            kick_ring_fw_va: self.kick.firmware_va(), qid: self.qid(), install: true,
            completion_seed: None, context_id: context.id().try_into()?,
            free_list: FreeListBinding { va: 0, generation: u64::MAX, slot: u32::MAX },
            scheduler_va: context.scheduler_va(), policy, qos_slot: context.qos_id(),
            qos_update: true, owner_pid: context.owner_pid(), context_update: false,
        })?;
        if self.configuration.is_some() { return Err(EBUSY); }
        // A queue reinstalled after a kill restarts at the firmware's consumer.
        let start = self.graph.cursors()?.producer;
        self.configuration = Some(configuration::Configuration::new(
            context, (start + 1) % ITEM_RING_ENTRIES, epoch)?);
        let result = (|| {
            let va = self.graph.record(None, CONFIG, 0xc0, config)?;
            let configuration = self.configuration.as_mut().ok_or(EIO)?;
            let producer = self.graph.append(start, va, || configuration.mark_visible())?;
            self.m5_install = Some(producer);
            self.installed = true;
            host.publish_qid(self.kick.id())?;
            host.publish_outer(policy.priority(), &crate::g17::fw::channels::WorkSlot::new(DataMaster::Compute,
                self.graph.graph.gpu_va(), self.qid(), producer.try_into()?, true)?)?;
            self.outer_started = 1 << policy.priority();
            // The queue's host-port configuration and validity go out before the installation's
            // doorbell, so that the queue is configured when the firmware acts on it. A
            // publication writes its host-port transaction after its doorbell, the work
            // notification that wakes gated cores (see the publication path); as we understand
            // it, that order matters for the advance the transaction ends with. The
            // installation's transaction has no advance: its ring holds no kick yet, and the first
            // publication configures the queue again with its kick. The configuration record is
            // already visible, so a failed host-port write must not keep the doorbell back: the
            // doorbell alone installs the queue, as it did before.
            if let Err(error) = crate::g17::fw::m5::queue::HardwareSubmission::configure_compute(
                self.qid(), self.kick.low_va(), policy.priority(),
            ).and_then(|submission| host.configure_m5(&submission)) {
                pr_warn!("asahi: G17: M5 queue {} installs without its host-port configuration: {:?}\n",
                    self.qid(), error);
            }
            host.notify((0x83 << 48) | 0x02 | u64::from(policy.priority()) << 2)?;
            Err(EAGAIN)
        })();
        if result.is_err() && self.configuration.as_ref().is_some_and(|owner| !owner.visible()) {
            self.configuration.take().ok_or(EIO)?.release();
        }
        result
    }

    /// Everything that must hold before a publication changes any state: a healthy device
    /// epoch, room in the active ring (or this packet at the replay front), the bound
    /// owner's current context and a clean completion status. Returns the epoch and the
    /// bound owner's per-queue addresses.
    fn publication_preflight(
        &self,
        packet: &Arc<Packet>,
        host: &mut impl Host,
    ) -> Result<(u64, BindingAddresses)> {
        let (epoch, state) = host.epoch()?;
        if state != 0 {
            return Err(EBUSY);
        }
        let replay_front = self
            .replays
            .front()
            .is_some_and(|front| Arc::ptr_eq(front, packet));
        retained_capacity(
            self.quarantined,
            self.released,
            self.active.len,
            self.replays.len,
            replay_front,
        )?;
        if !packet.context.is_current()
            || !self
                .binding
                .as_ref()
                .is_some_and(|binding| Arc::ptr_eq(&packet.context, &binding.context))
        {
            return Err(EFAULT);
        }
        let binding = self.binding.as_ref().ok_or(EFAULT)?;
        if packet.completion.status().get() != 0 {
            return Err(EIO);
        }
        Ok((
            epoch,
            BindingAddresses {
                preempt: binding.preempt.iova(),
                operand: binding.operand.iova(),
                usage: binding.usage.iova(),
            },
        ))
    }

    /// The queue configuration record for this publication: a fresh install on the first
    /// one, and QoS/context updates only when the identity changed since the last publication.
    fn queue_config(
        &self,
        identity: &ConfigIdentity,
        first: bool,
        priority_refresh: bool,
        context_id: u16,
        policy: crate::g17::fw::queue::Policy,
        packet: &Arc<Packet>,
    ) -> Result<QueueConfig> {
        QueueConfig::new(&QueueConfigArgs {
            target: QueueConfigTarget::Compute,
            kick_ring_va: self.kick.low_va(),
            kick_ring_fw_va: self.kick.firmware_va(),
            qid: self.qid(),
            // An existing M5 queue needs the firmware install/update path to
            // replace its private scheduling state when its class changes.
            // The ordinary binding fields below are still processed afterward;
            // no completion seed is supplied for a retained queue.
            install: (first && !self.graph.m5) || priority_refresh,
            completion_seed: (first && self.graph.m5).then_some(0),
            context_id,
            free_list: FreeListBinding {
                va: self.pool.control_va(),
                generation: self.free_list_generation,
                slot: u32::from(self.pool.id()),
            },
            scheduler_va: identity.scheduler,
            policy,
            qos_slot: identity.qos,
            qos_update: self
                .published_config
                .is_none_or(|p| p.scheduler != identity.scheduler || p.qos != identity.qos),
            owner_pid: packet.context.owner_pid(),
            context_update: self
                .published_config
                .is_none_or(|p| p.scheduler != identity.scheduler || p.context != identity.context),
        })
    }
}

impl Graph {
    /// The queue has never been installed. Retry staging replaces its initial three item slots;
    /// no firmware reader can name this graph until its first complete outer publication.
    fn first_descriptor(&self, address: u64) -> Result<u32> {
        let first = self.graph.dword(ITEMS)?;
        let second = self.graph.dword(ITEMS + 8)?;
        let third = self.graph.dword(ITEMS + 16)?;
        let producer = self.graph.word(CURSORS + self.pointers.producer)?;
        first.store(address, Ordering::Relaxed);
        second.store(0, Ordering::Relaxed);
        third.store(0, Ordering::Relaxed);
        producer.store(1, Ordering::Relaxed);
        Ok(1)
    }
}
impl Queue {
    pub(crate) fn take_terminal(&mut self) -> Option<(Arc<VmStatus>, Error)> {
        self.terminal.take()
    }
}

impl Queue {
    pub(crate) fn write_capacity(&self, f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
        write!(f, "compute_queue qid={} owned={} released={} reusable={} quarantined={} awaiting_witness={} previous={} exit={} growing={} pool={:?} active={} total={} ",
               self.qid(), u8::from(self.owner.is_some()), u8::from(self.released), u8::from(self.reusable()),
               u8::from(self.quarantined), u8::from(self.awaiting_witness), u8::from(self.previous.is_some()),
               u8::from(self.exit.is_some()), u8::from(self.growing), self.pool_phase, self.active.len, IN_FLIGHT)?;
        match self.graph.cursors() {
            Ok(cursors) if cursors.count != 0 => writeln!(
                f,
                "items_used={} items_total={}",
                cursors.producer.wrapping_sub(cursors.consumer) % cursors.count,
                cursors.count - 1
            ),
            _ => writeln!(f, "items_unavailable=1"),
        }?;
        writeln!(
            f,
            "compute_settling qid={} release={} pool_release={}",
            self.qid(),
            u8::from(self.release_settling()),
            u8::from(self.pool_release_pending())
        )?;
        if let Some(binding) = self.binding.as_ref() {
            binding
                .context
                .write_capacity(f, "compute", usize::from(self.qid()))?;
        }
        if let Some(previous) = self.previous.as_ref() {
            previous
                .context
                .write_capacity(f, "compute_previous", usize::from(self.qid()))?;
        }
        Ok(())
    }
}

#[kunit_tests(asahi_g17_fault_ownership)]
mod fault_ownership_tests {
    use super::*;
    use core::sync::atomic::AtomicUsize;

    struct Lease(Arc<AtomicUsize>);
    impl Lease {
        fn new(used: &Arc<AtomicUsize>) -> Self {
            used.fetch_add(1, Ordering::Relaxed);
            Self(used.clone())
        }
    }
    impl Drop for Lease {
        fn drop(&mut self) {
            self.0.fetch_sub(1, Ordering::Relaxed);
        }
    }

    // This tests the production predecessor ownership operation without firmware
    // storage. Runtime tests must separately establish its drain/kill witness.
    fn faulting_clients(publication: Option<(u64, u64)>) {
        let used = Arc::new(AtomicUsize::new(0), GFP_KERNEL).unwrap();
        for _ in 0..512 {
            let mut previous = Some(Previous {
                binding: Some(Lease::new(&used)),
                context: Lease::new(&used),
                publication,
                moved: false,
            });
            assert_eq!(used.load(Ordering::Relaxed), 2);
            Previous::retire_witnessed(&mut previous);
            assert_eq!(previous.is_none(), publication.is_some());
            if publication.is_none() {
                assert_eq!(used.load(Ordering::Relaxed), 2);
                // An unpublished replacement returns its original owner on close.
                drop(previous.take());
            }
            assert_eq!(used.load(Ordering::Relaxed), 0);
            Previous::retire_witnessed(&mut previous);
            assert_eq!(used.load(Ordering::Relaxed), 0);
        }
    }

    #[test]
    fn faulted_published_replacements_return_to_baseline() {
        faulting_clients(Some((1, 7)));
    }

    #[test]
    fn unpublished_replacements_survive_until_rollback() {
        faulting_clients(None);
    }

    #[test]
    fn same_vm_replacement_without_binding_returns_its_context() {
        let used = Arc::new(AtomicUsize::new(0), GFP_KERNEL).unwrap();
        let mut previous = Some(Previous::<Lease, Lease> {
            binding: None,
            context: Lease::new(&used),
            publication: Some((9, 3)),
            moved: false,
        });
        Previous::retire_witnessed(&mut previous);
        assert_eq!(used.load(Ordering::Relaxed), 0);
    }
}

impl Queue {
    /// Offer an open client's idle physical channel to another ready job.
    /// Logical queue/context ownership is unchanged. The existing binding is
    /// retained through the successor's exact replacement witness.
    pub(crate) fn share_idle(&mut self) -> Result<bool> {
        if !self.shareable() {
            return Ok(false);
        }
        self.release_owner()?;
        Ok(self.reusable())
    }

    /// Another owner could take this channel now: idle and released, shareable, or vacant.
    pub(crate) fn channel_free(&self) -> bool {
        self.reusable() || self.shareable() || self.can_rearm()
    }

    /// A pool replacement is in flight for this queue.
    pub(crate) fn growing(&self) -> bool {
        self.growing
    }

    /// The host-port configuration of an installed M5 queue as its kicks last sent it (its kick
    /// ring, at the priority class of its last publication), for a real wake to send again
    /// before any doorbell: the configuration and validity only, no advance. None where the next
    /// kick configures the queue anyway (it never kicked at any class, or was recycled since),
    /// and off M5.
    pub(crate) fn wake_configuration(
        &self,
    ) -> Result<Option<crate::g17::fw::m5::queue::HardwareSubmission>> {
        if !self.graph.m5 || !self.installed || self.outer_started == 0 {
            return Ok(None);
        }
        // On M5 a publication leaves exactly the bit of its own class (activation.rs).
        let priority = self.outer_started.trailing_zeros() as u8;
        crate::g17::fw::m5::queue::HardwareSubmission::configure_compute(
            self.qid(), self.kick.low_va(), priority,
        )
        .map(Some)
    }

    /// The queue's first command has been published: its identity and configuration exist.
    pub(crate) fn installed(&self) -> bool {
        self.installed
    }

    /// A packet of the bound owner passed prepare_job and will publish here.
    pub(crate) fn claim(&mut self) {
        self.claims = self.claims.saturating_add(1);
    }

    pub(crate) fn release_claim(&mut self) {
        self.claims = self.claims.saturating_sub(1);
    }

    /// An open client's idle channel that [`Self::share_idle`] can hand over.
    pub(crate) fn shareable(&self) -> bool {
        self.claims == 0
            && self.installed
            && self.owner.is_some()
            && self.retirement_ready
            && !self.growing
            && !self.quarantined
            && !self.awaiting_witness
            && self.exit.is_none()
            && self.active.len == 0
            && self.replays.len == 0
            && self.previous.is_none()
            && self.pool_phase == PoolPhase::Populated
            && !self.source_hint.has_readers(&self.source_readers)
    }

    /// Device publication order of this channel's newest command: lower is
    /// idle longer.
    pub(crate) fn last_published(&self) -> u64 {
        self.last_published
    }
}

impl Queue {
    pub(crate) fn can_rearm(&self) -> bool {
        self.pool_phase == PoolPhase::Vacant
            && (self.reusable() || self.recycled_pending())
            && !self.source_hint.has_readers(&self.source_readers)
    }
}

impl Queue {
    /// A failed first attempt has no future completion to undo its binding.
    /// Return the replaced aliases to the caller for off-lock destruction. The
    /// caller validates the current preparation epoch and cancels only a true
    /// result's never-published QID; installed rings and identities stay intact.
    pub(crate) fn rollback_unpublished(
        &mut self,
        owner: u64,
        context: &Arc<Context>,
    ) -> Result<(bool, Option<Binding>)> {
        if self.owner != Some(owner)
            || !self.unpublished_binding
            || self
                .binding
                .as_ref()
                .is_none_or(|binding| !Arc::ptr_eq(&binding.context, context))
            || self.growing
            || self.quarantined
            || self.awaiting_witness
            || self.exit.is_some()
            || self.active.len != 0
            || self.replays.len != 0
            || self.retire_pending
            || self.failure_status_pending
            || self.pool_phase != PoolPhase::Populated
            || self
                .previous
                .as_ref()
                .is_some_and(|previous| previous.publication.is_some())
        {
            return Ok((false, None));
        }
        self.clear_binding_note();
        if !self.installed {
            self.clear_owner(false);
            return Ok((true, None));
        }
        let mut retired = None;
        if let Some(previous) = self.previous.as_ref() {
            self.graph.set_owner(&previous.context)?;
        }
        if let Some(mut previous) = self.previous.take() {
            if previous.moved {
                // As in `release_owner`: left detached, the new owner's views returned.
                retired = self.binding.take();
                self.retained_owner = Some(previous.context.retain_firmware_pages());
                self.needs_fresh_backing = true;
            } else if let Some(binding) = previous.binding.take() {
                retired = self.binding.replace(binding);
            } else {
                self.binding.as_mut().ok_or(EIO)?.context = previous.context;
            }
        }
        self.unpublished_binding = false;
        self.retirement_ready = true;
        self.released = true;
        self.clear_owner(true);
        Ok((false, retired))
    }
}

impl Drop for Queue {
    fn drop(&mut self) {
        self.clear_binding_note();
    }
}

impl Queue {
    /// Number of active compute commands of `source` (in `status`'s VM) published in `epoch`.
    pub(crate) fn count_input_sources(
        &self,
        source: &Arc<crate::g17::fence::Submission>,
        status: &Arc<VmStatus>,
        epoch: u64,
    ) -> usize {
        if self.quarantined || self.replays.len != 0 {
            return 0;
        }
        self.active
            .iter()
            .filter(|active| {
                !active.stamps_owed
                    && active.ticket.is_some_and(|ticket| ticket.epoch == epoch)
                    && Arc::ptr_eq(active.packet.completion.status(), status)
                    && active.packet.completion.is_input_source(source)
            })
            .count()
    }

    pub(crate) fn source_dependency_counted(
        &mut self,
        source: &crate::g17::sync_input::Source,
        status: &Arc<VmStatus>,
        epoch: u64,
        consumer: &crate::g17::context::Context,
    ) -> Result<Option<(usize, SourceDependency)>> {
        let mut matched: usize = 0;
        let mut newest: Option<(u64, u64, bool)> = None;
        for active in self.active.iter() {
            if active.stamps_owed || !active.packet.completion.is_input_source(&source.submission) {
                continue;
            }
            if !Arc::ptr_eq(active.packet.completion.status(), status) {
                return Err(EINVAL);
            }
            if self.quarantined || self.replays.len != 0 {
                return Err(EAGAIN);
            }
            let ticket = active.ticket.ok_or(EAGAIN)?;
            if ticket.epoch != epoch {
                return Err(EAGAIN);
            }
            self.valid_ticket(active, &ticket)?;
            if active.packet.cancel_requested() {
                return Err(ECANCELED);
            }
            source.submission.source_status()?;
            matched += 1;
            if newest.is_none_or(|(published, _, _)| active.published > published) {
                newest = Some((
                    active.published,
                    ticket.kick,
                    active.packet.context.shares_execution(consumer),
                ));
            }
        }
        let Some((published, kick, same_execution)) = newest else {
            return Ok(None);
        };
        let dependency = crate::g17::fw::kick::KickDependency::new(
            self.qid(),
            crate::g17::fw::kick::KickTimestamp::new(kick).ok_or(EIO)?,
        )
        .ok_or(EIO)?;
        let hold = self.source_hint.hold(&self.source_readers)?;
        Ok(Some((
            matched,
            (
                published,
                dependency,
                self.graph.support.gpu_va() + STAMP as u64,
                u32::from(self.qid()),
                hold,
                same_execution,
            ),
        )))
    }

    /// Preparing a possible wait does not create a firmware consumer. Mark it
    /// only once the consumer's first item is visible, under the device mutex.
    pub(crate) fn note_input_consumer(&self, source: &crate::g17::sync_input::Source) {
        for active in self.active.iter() {
            if active.packet.completion.is_input_source(&source.submission) {
                active.packet.completion.note_firmware_consumer();
            }
        }
    }
}

/// Publication, dependency, stamp address, queue, the retained source hold and whether the
/// source shares the consumer's execution context.
pub(crate) type SourceDependency = (
    u64,
    crate::g17::fw::kick::KickDependency,
    u64,
    u32,
    crate::g17::sync_input::Hold,
    bool,
);
