// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Physical paired tiling and fragment queues and their retained command storage.

pub(in crate::g17) mod generation;
mod configuration;
pub(in crate::g17) mod m5_render_submission;
mod observation;
pub(crate) use observation::Observed;
mod dependencies;
mod memory;
pub(crate) mod parked;
pub(super) mod publication;
pub(crate) mod retirement;
mod warm;

use crate::g17::{
    buffer::{self, target},
    command::Validated,
    completion::Deferred,
    context::Context,
    freelist::RenderPool,
    fw::{
        channels::WorkSlot,
        kick::{KickDependency, KickTimestamp, RenderRegistration},
        queue::DataMaster,
        render as abi,
    },
    job::Packet,
    kick,
    object::{Allocator, Pool},
    qos, recovery,
    status::VmStatus,
};
use crate::{hw::t8140::queues, mmu};
pub(crate) use dependencies::Dependencies;
use kernel::{prelude::*, sync::Arc};
use retirement::{Ticket, Tracker};

/// Leave room for both stage prefixes, compute waits, attachment hazards and CrossPairOrder.
pub(crate) const RENDER_INPUT_SOURCES_MAX: usize = crate::g17::fw::kick::KICK_BARRIERS_MAX
    - (7 + 2 * crate::g17::pairs::COMPUTE_CHANNELS_MAX + crate::g17::hazard::PUBLICATION_BARRIERS);

/// Firmware dependencies of one render, kept by origin until the kick entries
/// are built: the covered earlier renders (their fragment completions) and the
/// covered compute completion. Which kick waits for the render prefix is the
/// command's choice (`RenderPass::fragment_barriers`); compute always orders
/// the tiling kick, since compute output may feed vertex work. A stage-prefix
/// command (`RenderPass::stage_prefixes`) also names the earlier renders its
/// tiling half waits for (`render_tiling`, whole-render completions) and, when
/// its fragment half waits on later compute work, that compute completion.
#[derive(Copy, Clone)]
pub(crate) struct RenderDependencies {
    pub(crate) render: [KickDependency; 2],
    pub(crate) render_count: usize,
    pub(crate) render_tiling: [KickDependency; 2],
    pub(crate) render_tiling_count: usize,
    pub(crate) tiling: [KickDependency; 2],
    pub(crate) tiling_count: usize,
    pub(crate) compute: [KickDependency; crate::g17::pairs::COMPUTE_CHANNELS_MAX],
    pub(crate) compute_count: usize,
    pub(crate) fragment_compute: [KickDependency; crate::g17::pairs::COMPUTE_CHANNELS_MAX],
    pub(crate) fragment_compute_count: usize,
    /// Fragment kicks of other pairs' overlapping same-VM renders.
    pub(crate) hazards: [KickDependency; crate::g17::hazard::PUBLICATION_BARRIERS],
    pub(crate) hazard_count: usize,
    /// Another pair of the owner may hold a render that has not retired, which a compute wait
    /// or an attachment overlap can stand for (`render_barriers`). Publication clears it when
    /// the owner's other pairs are idle.
    pub(crate) sibling_in_flight: bool,
    /// Cross-queue same-execution firmware input sources resolved onto the tiling kick (M5 Hop B).
    pub(crate) input_sources: [KickDependency; RENDER_INPUT_SOURCES_MAX],
    /// Whether each entry in `input_sources` is a render fragment kick (`true`) or compute kick.
    pub(crate) input_source_render: [bool; RENDER_INPUT_SOURCES_MAX],
    pub(crate) input_source_count: usize,
}

impl RenderDependencies {
    pub(crate) const EMPTY: Self = Self {
        render: [KickDependency::ZERO; 2],
        render_count: 0,
        render_tiling: [KickDependency::ZERO; 2],
        render_tiling_count: 0,
        tiling: [KickDependency::ZERO; 2],
        tiling_count: 0,
        compute: [KickDependency::ZERO; crate::g17::pairs::COMPUTE_CHANNELS_MAX],
        compute_count: 0,
        fragment_compute: [KickDependency::ZERO; crate::g17::pairs::COMPUTE_CHANNELS_MAX],
        fragment_compute_count: 0,
        hazards: [KickDependency::ZERO; crate::g17::hazard::PUBLICATION_BARRIERS],
        hazard_count: 0,
        sibling_in_flight: true,
        input_sources: [KickDependency::ZERO; RENDER_INPUT_SOURCES_MAX],
        input_source_render: [false; RENDER_INPUT_SOURCES_MAX],
        input_source_count: 0,
    };
    pub(crate) fn render(&self) -> &[KickDependency] {
        &self.render[..self.render_count]
    }
    /// Inserts one cross-queue input source dependency, coalescing same-QID waits to the later
    /// kick timestamp in modular 40-bit kick order.
    pub(crate) fn push_input_source(&mut self, dep: KickDependency, is_render: bool) -> Result {
        if let Some(slot) = (0..self.input_source_count)
            .find(|&i| self.input_sources[i].qid() == dep.qid())
        {
            if dep.timestamp().is_later_than(self.input_sources[slot].timestamp()) {
                self.input_sources[slot] = dep;
                self.input_source_render[slot] = is_render;
            }
            return Ok(());
        }
        if self.input_source_count >= RENDER_INPUT_SOURCES_MAX {
            return Err(ENOSPC);
        }
        self.input_sources[self.input_source_count] = dep;
        self.input_source_render[self.input_source_count] = is_render;
        self.input_source_count += 1;
        Ok(())
    }
}

#[derive(Copy, Clone)]
pub(crate) struct RenderAddresses {
    /// Tiling then fragment; each pair contains the primary and auxiliary stamp.
    pub(crate) stamps: [[u64; 2]; 2],
}

#[derive(Copy, Clone)]
pub(crate) struct PublicationLease {
    pub(crate) free_list_generation: u64,
    pub(crate) buffer_token: u64,
    /// Hardware context for which the M5 token was selected.
    pub(crate) buffer_context: Option<u32>,
}

/// Host services borrow the device-locked firmware state. Resource construction
/// and command geometry preparation do not borrow this interface.
pub(crate) trait Host {
    fn epoch(&self) -> Result<(u64, u32)>;
    /// The host's accepted recovery generation (no device access).
    fn generation(&self) -> u64;
    fn stamps(&self, qids: [u8; 2]) -> Result<[u32; 2]>;
    /// Publishes `owners` in order with one pass over the QoS table.
    fn qos_publish_pair(
        &mut self,
        owners: [qos::Owner; 2],
        scheduler: u64,
        policy: crate::g17::fw::queue::Policy,
    ) -> Result<[qos::Publication; 2]>;
    fn qos_cancel(&mut self, publication: qos::Publication) -> Result;
    fn install_pair(&mut self, registration: &Registration) -> Result;
    fn publish_qid(&mut self, id: kick::Id) -> Result;
    /// The next publication number, shared with compute (timeout ordering).
    fn next_publication(&mut self) -> Result<u64>;
    fn publish_outer_pair(
        &mut self,
        priority: u8,
        fragment: &crate::g17::fw::channels::WorkSlot,
        tiling: &crate::g17::fw::channels::WorkSlot,
        commit: impl FnOnce() -> Result,
        late_tiling: impl FnOnce(),
    ) -> Result<[u32; 2]>;
    /// Advances an installed M5 render pair directly through the host command
    /// port, then confirms the GPU stayed powered and `previous_published`
    /// still had not completed on hardware after the host-port write reached
    /// SGX. Returns `Ok(None)` when the host-only kick suffices (skipping the
    /// outer work ring and mailbox doorbell), or `Ok(Some(next))` after
    /// preparing the two reserved fallback outer work-ring slots (without
    /// repeating the host-port write) when hardware may have drained or
    /// power-gated mid-race.
    fn advance_host_only_pair(
        &mut self,
        _priority: u8,
        _fragment: &crate::g17::fw::channels::WorkSlot,
        _tiling: &crate::g17::fw::channels::WorkSlot,
        _previous_published: u64,
        _commit: impl FnOnce() -> Result,
    ) -> Result<Option<[u32; 2]>> {
        Err(EINVAL)
    }
    fn publish_configuration_pair(
        &mut self,
        priority: u8,
        fragment: &WorkSlot,
        tiling: &WorkSlot,
        prepare: impl FnOnce(),
    ) -> Result;
    fn activate_render_pool(&mut self, id: u16, generation: u64) -> Result;
    fn publish_retained_pair(
        &mut self,
        priority: u8,
        fragment: &WorkSlot,
        tiling: &WorkSlot,
        next: [u32; 2],
    ) -> Result;
    fn notify_render(&mut self, priority: u8) -> Result;
    /// Completes a host-only M5 render publication (submission-history
    /// accounting and publication-lock release, without ringing the mailbox
    /// doorbell).
    fn finish_host_only_pair(&mut self) -> Result {
        Ok(())
    }
    fn note_submission(&mut self) -> Result;
    fn complete_render(
        &mut self,
        owners: Option<[qos::Owner; 2]>,
        pool_id: u16,
        generation: u64,
        buffer_id: u8,
    ) -> Result;
    /// Serializes hazard-record state transitions (parking for replay, normal
    /// execution retirement) against direct render publication's barrier
    /// selection and commit.
    /// Records whether `slot` runs sustained heavy renders for sibling fan-out.
    fn note_render_sustained(&mut self, _slot: u8, _sustained: bool) {}
    fn with_render_lock(&self, f: impl FnOnce()) {
        f();
    }
}

struct Prepared {
    packet: Arc<Packet>,
    ordinal: u64,
    /// M5 kick register arrays and header flags, encoded with the commands.
    register_arrays: Option<[[Option<crate::g17::fw::kick::RegisterArrayBinding>; 4]; 2]>,
    kick_flags: Option<crate::g17::fw::kick::StageKickFlags>,
}
struct Active {
    /// Publication number, shared with compute (crate::g17::timeout).
    published: u64,
    /// Recovery epoch the group was published in ([`Host::epoch`]): a source lookup names its
    /// fragment kick only in that epoch.
    epoch: u64,
    qos_completed: bool,
    flist_completed: bool,
    outer_published: bool,
    generation: u64,
    packet: Arc<Packet>,
    /// Retains the group's work-state lease until completion stamps cover it
    /// (including across stampless `stamps_owed` retirement, matching compute).
    _work: crate::g17::fence::WorkStateRef,
    ticket: Ticket,
    kicks: [KickTimestamp; 2],
    context_update: bool,
    failed: bool,
    drained_result: Option<Result<[u64; 4]>>,
    /// First observation of this group retired and unlinked without execution.
    abandoned_since: Option<u64>,
    /// First observation of this group executed and consumed while its stamps lagged.
    stamp_wait_since: Option<u64>,
    /// The group retired on its pass record without completion stamps and its client has its
    /// result, but the firmware may still store the stamps through its descriptor: the
    /// descriptor slot stays held until stamps cover the group. Also set for a group that
    /// retired behind such groups: it leaves the pair after them.
    stamps_owed: bool,
    /// Whether `Context::note_render_kick()` recorded this active publication in the
    /// per-context single-pair render frontier cache.
    render_cache_recorded: bool,
}

/// A kick's dependency list as its ring entry now holds it, for a timeout report: each valid
/// word as `class:qid:timestamp`, with the named queue's completion stamp as it now reads.
impl kernel::fmt::Display for DependencyList<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        const TIMESTAMP_MASK: u64 = (1 << 40) - 1;
        let Some((control, words, types)) = self.entry else {
            return write!(f, "?");
        };
        write!(f, "control {:#x} [", control)?;
        let mut first = true;
        for (index, word) in words.iter().enumerate() {
            if control & (1 << index) == 0 {
                continue;
            }
            let qid = ((word >> 40) & 0x7f) as u8;
            if !first {
                write!(f, ", ")?;
            }
            first = false;
            write!(f, "{}:{}:{:#x}", (types >> (2 * index)) & 3, qid, word & TIMESTAMP_MASK)?;
            match (self.stamp_of)(qid) {
                Some(stamp) => write!(f, " stamp {:#x} (seq {:#x})", stamp, stamp >> 8)?,
                None => write!(f, " stamp ?")?,
            }
        }
        write!(f, "]")
    }
}

struct DependencyList<'a> {
    entry: Option<(u64, [u64; crate::g17::fw::kick::KICK_DEPENDENCIES], u64)>,
    stamp_of: &'a dyn Fn(u8) -> Option<u32>,
}

impl Drop for Active {
    fn drop(&mut self) {
        self.packet.context.dec_render_active_entry(
            self.render_cache_recorded
                .then_some(&self.packet.completion),
        );
    }
}

/// A render packet parked for replay after GPU recovery. Holds the context's
/// `render_active` count across `active -> replay -> republish/fail/drop` so
/// `compute_direct()` never mistakes a context with parked replay renders for
/// render-idle.
struct ParkedReplay {
    packet: Arc<Packet>,
}

static RENDER_REPLAY_PARKED: core::sync::atomic::AtomicU32 =
    core::sync::atomic::AtomicU32::new(0);

pub(crate) fn any_replay_parked() -> bool {
    RENDER_REPLAY_PARKED.load(core::sync::atomic::Ordering::Acquire) != 0
}

impl ParkedReplay {
    fn new(packet: Arc<Packet>) -> Self {
        RENDER_REPLAY_PARKED.fetch_add(1, core::sync::atomic::Ordering::AcqRel);
        packet.context.inc_render_active();
        Self { packet }
    }
}

impl Drop for ParkedReplay {
    fn drop(&mut self) {
        self.packet.context.dec_render_active();
        RENDER_REPLAY_PARKED.fetch_sub(1, core::sync::atomic::Ordering::AcqRel);
    }
}

/// A firmware-retired, unexecuted group must hold on two observations this far
/// apart before it is republished; a single sample may straddle an update.
const ABANDON_GRACE_NS: u64 = 2_000_000;

/// The firmware-specific host transaction; queue ownership remains shared.
pub(crate) enum Registration {
    Neo(RenderRegistration),
    M5(crate::g17::fw::m5::queue::HardwareSubmission),
}

/// A tiler heap growth the host makes before publishing a render, to this many blocks.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum HostGrowth {
    /// The pair is idle: the page list and the PB descriptor are rebuilt. The heap grows
    /// towards `target`, and the render fails if it stays below `required`.
    Idle { required: usize, target: usize },
    /// The pair has work in flight: blocks are only appended to the inventory,
    /// as for a firmware grow request. The render does not fail if the heap stays below
    /// `required`: firmware grow requests still serve it.
    Busy { required: usize, target: usize },
}

/// Installed kick backing remains owned even when this pair has no logical
/// owner. Commands retain their exact descriptor and allocation generations.
pub(crate) struct Pair {
    /// The firmware identity of an M5 render pool, pinned while this pair
    /// uses the pool. G17P pools have fixed identities and need no pin.
    pool_pin: Option<crate::g17::freelist::PoolPin>,
    /// A channel error of one of this pair's queues waits for the firmware to consume its
    /// acknowledgement: the pair keeps its owner and graph until then.
    channel_error: bool,
    /// The firmware this pair was installed on is gone.
    outlived: bool,
    kick_aliases: Option<[Option<mmu::KernelMapping>; 2]>,
    /// The read-only views of the two kick rings in the VM of the pair's contexts, installed with
    /// its first graph in that VM. They belong to the pair's time in that VM, not to the VM: they
    /// go before the pair runs a context of another VM, so its previous owner cannot read the
    /// new owner's kick entries. Dropped before `kicks`.
    client_kicks: [Option<mmu::KernelMapping>; 2],
    memory: KBox<memory::Memory>,
    kicks: [kick::Queue; 2],
    free_list: Arc<RenderPool>,
    pending_aliases: Option<KVec<mmu::KernelMapping>>,
    prepared: Option<Prepared>,
    active: Tracker<Active>,
    slot: u8,
    owner: Option<u64>,
    ordinal: u64,
    initial_packet: u64,
    graph_started: bool,
    clusters: u32,
    deflake: abi::Deflake,
    descriptor_flags: [u32; 2],
    variant: &'static crate::g17::fw::Variant,
    board: Option<&'static crate::g17::fw::m5::initdata::Board>,
    firmware_render_sources: bool,
    installed: [bool; 2],
    configs: [Option<crate::g17::fw::queue::QueueConfig>; 2],
    cursors: [u32; 2],
    recovery_generation: u64,
    /// Priority class of the pair's installed registration, if any. A pair
    /// rebound to an owner of another class is registered again.
    registered: Option<u8>,
    /// Bit `p` set once a work slot of priority class `p` named the pair.
    outer_started: u8,
    quarantined: bool,
    /// Its groups were released on the guilty proof after its context's kill
    /// (`Pair::guilty_killed`): the firmware may never consume the ring entries of the groups
    /// the kill unlinked, so the pair is released and detached on that proof
    /// (`counts_idle`, `Pair::can_keep`), never parked for reuse while those entries remain.
    guilty_released: bool,
    /// The recovery generation of the first restart that blamed this pair's spared work as
    /// collateral, until a group of it retires (`recovery::Queues::note_collateral`).
    collateral_at: Option<u64>,
    terminal: Option<(Arc<VmStatus>, Error)>,
    previous: Option<RetiredBinding>,
    displaced: Option<RetiredBinding>,
    context_update: bool,
    /// Retired, never-executed groups awaiting republication on this pair, in
    /// their original order. Nothing else is prepared on the pair before them.
    replay: Tracker<ParkedReplay>,
    /// Recovery generation of this pair's last executed retirement.
    executed_generation: Option<u64>,
    /// Consecutive retired renders running at least [`crate::g17::pairs::RENDER_SIBLING_EXECUTION_NS`].
    heavy_run: u8,
    /// When the oldest parked group was parked or the last one republished.
    replay_since: Option<u64>,
    /// Scheduler page of the context of the last published command: the
    /// scheduler the firmware last ran these queues for. Zero for a fresh graph.
    executed: u64,
    /// An owner change in flight: the previous scheduler page and the ordinal of
    /// the new owner's first command, until that command leaves the pair.
    switch: Option<(u64, u64)>,
    /// Completion values of the two kicks of the last publication, kept with the configuration
    /// cache: what each queue holds once that publication completed.
    published_completions: Option<[u64; 2]>,
    /// M5: the queues' firmware identity (logical context, scheduler page,
    /// owner) changed since the last configuration firmware consumed. Only
    /// this sets the M5 configuration's context and QoS update bits;
    /// `context_update` stays the host witness that retires `previous` and
    /// gates the completion seed. Cleared once a publication carried it.
    identity_update: bool,
    /// Owner of the identities named by an M5 cold-install configuration
    /// pair, until firmware consumed it or an Active took them over.
    configuration: Option<configuration::Configuration>,
    /// Hardware context named by the configurations firmware last took.
    configured_context: Option<u32>,
    /// QoS slot named by those configurations.
    configured_qos: Option<u8>,
    /// Failed attempts to settle this pair after the firmware drained it, and when the next
    /// attempt is due (host ns); see [`Pair::note_drain_failure`].
    drain_failures: u32,
    drain_retry_at: u64,
    /// Consumer kicks of other queues that name a fragment kick of this pair
    /// ([`crate::g17::sync_input::Hold`]). While any may still be unretired, the pair is neither
    /// detached, rebound to another owner nor parked: its queues keep their kick timestamps.
    source_readers: Arc<core::sync::atomic::AtomicU32>,
    source_hint: crate::g17::sync_input::ReaderHint,
}

/// First delay after a failed settlement of a drained pair; each further failure doubles it up
/// to [`DRAIN_RETRY_MAX_NS`].
const DRAIN_RETRY_MIN_NS: u64 = 1_000_000;
const DRAIN_RETRY_MAX_NS: u64 = 1_000_000_000;
/// After this many failed attempts (about 7 s) the pair is left out of service: its clients
/// already failed with the quarantine, and it is re-checked only every
/// [`DRAIN_PARKED_RETRY_NS`], silently.
pub(crate) const DRAIN_RETRY_LIMIT: u32 = 16;
const DRAIN_PARKED_RETRY_NS: u64 = 10_000_000_000;

/// The wait after the `failures`th consecutive failed settlement of a drained pair.
pub(crate) fn drain_retry_delay(failures: u32) -> u64 {
    if failures >= DRAIN_RETRY_LIMIT {
        DRAIN_PARKED_RETRY_NS
    } else {
        DRAIN_RETRY_MIN_NS
            .checked_shl(failures.saturating_sub(1))
            .unwrap_or(DRAIN_RETRY_MAX_NS)
            .min(DRAIN_RETRY_MAX_NS)
    }
}

impl Pair {
    #[inline(never)]
    #[expect(
        clippy::too_many_arguments,
        reason = "The packet constructor spells out the paired render firmware inputs."
    )]
    pub(crate) fn new(
        alloc: &Allocator<'_>,
        pool: &Arc<Pool>,
        rings: &Arc<kick::RenderRings>,
        ids: [kick::Id; 2],
        slot: u8,
        owner: u64,
        context: Arc<Context>,
        free_list: Arc<RenderPool>,
        metrics: buffer::MetricsLease,
        buffer_id: (u8, u64),
        pm_generation: u64,
        cluster_affinity: u32,
        first: &Arc<Packet>,
        clusters: u32,
        deflake: abi::Deflake,
        descriptor_flags: [u32; 2],
        variant: &'static crate::g17::fw::Variant,
        board: Option<&'static crate::g17::fw::m5::initdata::Board>,
        firmware_render_sources: bool,
    ) -> Result<KBox<Self>> {
        let pool_pin = free_list.pin_id()?;
        if alloc.uat.is_m5() {
            free_list.ensure_backing(alloc, context.vm(), context.vm())?;
        }
        if slot == 0
            || usize::from(slot) >= queues::RENDER_SLOTS
            || owner == 0
            || ids[0].engine() != DataMaster::Tiling
            || ids[1].engine() != DataMaster::Fragment
            || !Arc::ptr_eq(&context, &first.context)
            || !context.is_current()
        {
            return Err(EINVAL);
        }
        if let Err(error) = alloc.uat.vm_context_mask(context.vm()) {
            if error == ENOENT {
                context.status().record(error);
            }
            return Err(error);
        }
        let word = first.completion.work_state()?.word();
        if word == u32::MAX {
            return Err(EINVAL);
        }
        let layout =
            m5_render_submission::layout(&first.command, clusters, variant.programs, board)?;
        let storage = KBox::<Self>::new_uninit(GFP_KERNEL)?;
        let (tiling, ta_alias) = kick::Queue::render(alloc, ids[0], context.vm(), rings)?;
        let (fragment, fragment_alias) = kick::Queue::render(alloc, ids[1], context.vm(), rings)?;
        let depth = usize::from(crate::g17::pairs::render_depth_for_device(alloc.uat.is_m5()));
        let active = Tracker::with_capacity(depth)?;
        let replay = Tracker::with_capacity(depth)?;
        let (memory, aliases) = memory::Memory::new(
            alloc,
            pool,
            context,
            [ids[0].qid(), ids[1].qid()],
            &layout,
            metrics,
            buffer_id,
            pm_generation,
            cluster_affinity,
            0,
            word,
            variant,
            board,
            depth,
        )?;
        let source_readers = Arc::new(core::sync::atomic::AtomicU32::new(0), GFP_KERNEL)?;
        storage.write_init(kernel::try_init!(Self {
            pool_pin,
            kick_aliases: Some([ta_alias, fragment_alias]),
            client_kicks: [None, None],
            memory,
            kicks: [tiling, fragment],
            free_list,
            pending_aliases: Some(aliases),
            prepared: None,
            active,
            slot,
            owner: Some(owner),
            ordinal: 0,
            initial_packet: first.id,
            graph_started: false,
            clusters,
            deflake,
            descriptor_flags,
            variant,
            board,
            firmware_render_sources,
            installed: [false; 2],
            configs: [None; 2],
            cursors: [0; 2],
            recovery_generation: 0,
            registered: None,
            outer_started: 0,
            quarantined: false,
            guilty_released: false,
            collateral_at: None,
            terminal: None,
            previous: None,
            displaced: None,
            replay,
            executed_generation: None,
            heavy_run: 0,
            replay_since: None,
            context_update: true,
            executed: 0,
            switch: None,
            published_completions: None,
            identity_update: true,
            configuration: None,
            configured_context: None,
            configured_qos: None,
            drain_failures: 0,
            drain_retry_at: 0,
            channel_error: false,
            outlived: false,
            source_readers,
            source_hint: crate::g17::sync_input::ReaderHint::new(),
        }))
    }
    pub(crate) fn qids(&self) -> [u8; 2] {
        self.kicks.each_ref().map(|kick| kick.id().qid())
    }

    pub(crate) fn kick_ids(&self) -> [crate::g17::kick::Id; 2] {
        self.kicks.each_ref().map(crate::g17::kick::Queue::id)
    }

    /// The firmware booted cold: these pre-restore queues are dead.
    /// Alias mappings and kick-ring views are released locally; the firmware
    /// is already stopped, so no teardown command is sent. The rings themselves
    /// return to the stock on drop and are drained by
    /// [`crate::g17::kick::RenderRings::release_for_cold_boot`].
    pub(crate) fn retire_for_cold_boot(&mut self) {
        self.outlived = true;
        self.forget_firmware();
        self.kick_aliases = None;
        self.client_kicks = [None, None];
        self.pending_aliases = None;
    }

    /// The firmware booted cold and knows nothing of these queues: the next command
    /// installs both again, from the host's cursors.
    pub(crate) fn forget_firmware(&mut self) {
        self.registered = None;
        self.installed = [false; 2];
        self.graph_started = false;
        self.context_update = true;
        self.identity_update = true;
        self.configs = [None; 2];
        self.memory.manager.forget_firmware();
        self.outer_started = 0;
        self.executed = 0;
        self.executed_generation = None;
        self.switch = None;
        self.published_completions = None;
        self.configured_context = None;
        self.configured_qos = None;
    }
    /// The queue record the firmware runs physical queue `qid` of this pair from.
    pub(crate) fn queue_record_va(&self, qid: u8) -> Option<u64> {
        self.qids().contains(&qid).then(|| {
            self.memory.graph.queues.gpu_va()
                + u64::from(qid) * size_of::<crate::g17::fw::queue::QueueRecord>() as u64
        })
    }
    pub(crate) fn set_channel_error(&mut self, pending: bool) {
        self.channel_error = pending;
    }
    pub(crate) fn slot(&self) -> u8 {
        self.slot
    }
    pub(crate) fn owner(&self) -> Option<u64> {
        self.owner
    }
    pub(crate) fn context(&self) -> &Arc<Context> {
        &self.memory.context
    }
    pub(crate) fn pool(&self) -> &Arc<RenderPool> {
        &self.free_list
    }
    pub(crate) fn pool_id(&self) -> u64 {
        u64::from(self.memory.lifecycle[0].predecessor)
    }
    pub(crate) fn buffer_id(&self) -> u8 {
        self.memory.manager.buffer_id()
    }
    /// Whether the pair's M5 board takes the G17D forms.
    fn g17d_forms(&self) -> bool {
        self.board.is_some_and(|board| board.g17d_forms())
    }
    /// The parameter-buffer state an M5 PB token is bound to.
    pub(crate) fn m5_pb_state_va(&self) -> Option<u64> {
        self.memory.graph.is_m5().then(|| self.memory.manager.state_va())
    }
    pub(crate) fn manager(&mut self) -> &mut buffer::Manager {
        &mut self.memory.manager
    }
    pub(crate) fn in_flight(&self) -> bool {
        self.active.len() != 0 || self.replay.len() != 0 || self.configuration.is_some()
    }
    /// Configuration consumption, a replay or an abandonment grace period
    /// needs the worker to poll.
    pub(crate) fn replay_polling(&self) -> bool {
        self.configuration.is_some()
            || self.replay.len() != 0
            || self.active.iter().any(|a| a.abandoned_since.is_some())
    }
    pub(crate) fn replay_stalled(&self, now: u64) -> bool {
        self.replay.len() != 0 && crate::g17::timeout::background_stalled(self.replay_since, now)
    }
    pub(crate) fn replay_front(&self) -> Option<Arc<Packet>> {
        self.replay.front().map(|parked| parked.packet.clone())
    }
    pub(crate) fn finish_replay(&mut self, packet: &Arc<Packet>) -> Result {
        if !self
            .replay
            .front()
            .is_some_and(|front| Arc::ptr_eq(&front.packet, packet))
        {
            return Err(EIO);
        }
        self.replay.pop();
        // Progress: the expiry restarts for the next parked group, if any.
        self.replay_since = (self.replay.len() != 0).then(crate::g17::now_ns);
        Ok(())
    }
    pub(crate) fn published_in_flight(&self) -> bool {
        !self.quarantined && self.active.iter().any(|active| active.outer_published)
    }
    /// Moves with every render this pair publishes.
    pub(crate) fn published_ordinal(&self) -> u64 {
        self.ordinal
    }
    pub(crate) fn room(&self) -> bool {
        !self.quarantined && self.owner.is_some() && self.prepared.is_none() && self.active.room()
    }
    pub(crate) fn take_terminal(&mut self) -> Option<(Arc<VmStatus>, Error)> {
        self.terminal.take()
    }

    /// The registry owns this pair exclusively during potentially allocating
    /// preparation. No queue producer or shared submission counter changes.
    pub(crate) fn prepare(
        &mut self,
        alloc: &Allocator<'_>,
        packet: &Arc<Packet>,
        addresses: RenderAddresses,
        backlog: usize,
    ) -> Result {
        if !self.room()
            || self
                .replay
                .front()
                .is_some_and(|front| !Arc::ptr_eq(&front.packet, packet))
            || !Arc::ptr_eq(&self.memory.context, &packet.context)
            || !packet.context.is_current()
        {
            return Err(EBUSY);
        }
        let Validated::Render {
            pass,
            ray_query,
            resources: programs,
            plan,
            ..
        } = &packet.command
        else {
            return Err(EINVAL);
        };
        if packet.completion.status().get() != 0 {
            return Err(EIO);
        }
        // The TA mesh rendering buffer is bound only to kicks with an API task
        // (object) stage. Resolve it before any ordinal state is claimed so an
        // allocation failure fails this kick cleanly.
        let mesh_storage = if programs.as_ref().is_some_and(|p| p.uses_task()) {
            self.memory.mesh_storage_register(alloc)?
        } else {
            0
        };
        let ordinal = self.ordinal;
        ordinal.checked_add(1).ok_or(EOVERFLOW)?;
        self.memory.prefetch_descriptors(ordinal);
        let work = packet.completion.work_state()?;
        let node = work.node_va()?;
        let word = work.word();
        let layout =
            m5_render_submission::layout(&packet.command, self.clusters, self.variant.programs,
                self.board)?;
        let deflake_layout = self.deflake;
        self.memory.ensure_target(alloc, packet.context.vm(), &layout)?;
        let target = self.memory.target.prepare(ordinal, &layout)?;
        let scene = self.memory.manager.prepare_scene(ordinal)?;
        self.memory
            .generation(ordinal)?
            .prepare(ordinal, pass, deflake_layout.viewport)?;
        let finish = (|| -> Result<(
            Option<[[Option<crate::g17::fw::kick::RegisterArrayBinding>; 4]; 2]>,
            Option<crate::g17::fw::kick::StageKickFlags>,
        )> {
            let [deflake, ta_status, fragment_status, fragment_fw, auxiliary] =
                self.memory.generation(ordinal)?.addresses();
            let lifecycle = if ordinal != 0 || packet.id != self.initial_packet {
                let (fragment, tiling) =
                    crate::g17::ids::OBJECTS.render_pair(self.memory.lifecycle[0].predecessor)?;
                [tiling, fragment]
            } else {
                self.memory.lifecycle
            };
            let (scratch, metric) = self.memory.manager.scene_registers(scene)?;
            let timestamp_offset = self.memory.timestamp_offset(ordinal);
            let timestamp = self.memory.timestamps.gpu_va() + timestamp_offset as u64;
            let resources = abi::RenderResources {
                context_id: packet.context.id().try_into()?,
                // On M5 too: a directly owned execution root has one generation, which the
                // render tail token names.
                context_generation: packet.context.generation(),
                pb_slot: self.buffer_id().into(),
                free_list_slot: self.free_list.id().into(),
                free_list_control_va: self.free_list.control_va(),
                kick_record_va: node,
                pb_va: self.memory.manager.state_va(),
                scene_va: self.memory.manager.scene_va(scene)?,
                scene_end_va: self.memory.manager.trailer_va(),
                pm_scratch: scratch,
                pm_metric: metric,
                tilemap_va: target.tilemap,
                layermeta_va: target.layer,
                heapmeta_va: target.heap,
                tpc_va: self.memory.target.tpc_va(),
                tpc_size: layout.tpc_size as u64,
                gtp_va: self.memory.target.gtp_va(ordinal, &layout)?,
                deflake_va: deflake,
                ta_status_va: ta_status,
                mesh_storage,
                fragment_status_va: fragment_status,
                fragment_status_fw_va: fragment_fw,
                aux_fb_va: auxiliary,
                timestamp_va: timestamp,
                timestamp_window: packet.completion.window_vas(),
                ta_ids: lifecycle[0],
                fragment_ids: lifecycle[1],
                unk_2104: self.descriptor_flags[0],
                unk_210c: self.descriptor_flags[1],
            };
            let qids = self.qids();
            let args = abi::RenderArgs {
                pass,
                ray_query: ray_query
                    .as_deref()
                    .copied()
                    .unwrap_or(crate::g17::fw::render_rt::RayQueryStage::NONE_PAIR),
                resources: &resources,
                ordinal,
                ta_notify: ta_notify(ordinal, self.active.len(), packet.batch_renders, backlog),
                ta: abi::RenderStage {
                    qid: qids[0],
                    descriptor_va: self.memory.graph.descriptor_client(0, ordinal)?,
                    state_word: word,
                    stamp_va: addresses.stamps[0][0],
                    aux_stamp_va: addresses.stamps[0][1],
                },
                fragment: abi::RenderStage {
                    qid: qids[1],
                    descriptor_va: self.memory.graph.descriptor_client(1, ordinal)?,
                    state_word: word,
                    stamp_va: addresses.stamps[1][0],
                    aux_stamp_va: addresses.stamps[1][1],
                },
                programs: self.variant.programs,
                ta_mode_1: self.variant.ta_mode_1,
                clusters: self.clusters,
                deflake: deflake_layout,
            };
            self.memory.graph.claim(ordinal)?;
            let result = if self.memory.graph.is_m5() {
                self.memory
                    .write_m5_commands(
                        &args,
                        &layout,
                        programs.as_ref().and(*plan),
                        programs.as_ref().and_then(|p| p.stage_scs_ref()),
                        programs.as_ref().map_or(0, |p| p.mesh_class()),
                    )
                    .map(|(arrays, flags)| (Some(arrays), Some(flags)))
            } else {
                self.memory.write_descriptors(&args).map(|()| (None, None))
            };
            let (register_arrays, kick_flags) = match result {
                Ok(encoded) => encoded,
                Err(error) => {
                    self.memory.graph.release(ordinal)?;
                    self.memory.generation(ordinal)?.clear();
                    self.memory.target.cancel(ordinal);
                    return Err(error);
                }
            };
            self.memory.clear_timestamps(ordinal)?;
            self.memory.manager.claim_scene(ordinal, scene)?;
            Ok((register_arrays, kick_flags))
        })();
        let (register_arrays, kick_flags) = match finish {
            Ok(encoded) => encoded,
            Err(error) => {
                self.memory.mark_generation_auxiliary_dirty(ordinal);
                return Err(error);
            }
        };
        self.prepared = Some(Prepared {
            packet: packet.clone(),
            ordinal,
            register_arrays,
            kick_flags,
        });
        Ok(())
    }
}

/// Kick barriers of one render. The fragment kick always waits for its own tiling kick;
/// with the fragment-barriers flag the resolved prefix orders the fragment kick too and the
/// tiling kick preserves the TA prefix across physical pairs. Otherwise the render prefix
/// orders the tiling kick. A compute dependency always orders the tiling kick.
/// The completion classes name, for M5 kicks, what each barrier waits for:
/// 1 the tiling encoder, 2 a full channel or compute completion, 3 the
/// fragment encoder; the last class is the implicit parent's.
struct RenderBarriers {
    tiling: [KickDependency; crate::g17::fw::kick::KICK_BARRIERS_MAX],
    tiling_count: usize,
    fragment: [KickDependency;
        3 + crate::g17::pairs::COMPUTE_CHANNELS_MAX + crate::g17::hazard::PUBLICATION_BARRIERS],
    fragment_count: usize,
    tiling_types: [u8; crate::g17::fw::kick::KICK_DEPENDENCIES],
    fragment_types: [u8;
        4 + crate::g17::pairs::COMPUTE_CHANNELS_MAX + crate::g17::hazard::PUBLICATION_BARRIERS],
}

/// The last fragment kick published on any pair, and the last one of a render with an API task
/// stage. The next tiling kick may wait for one of them ([`CrossPairOrder`]).
static LAST_FRAGMENT: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
static LAST_TASK_FRAGMENT: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);

/// Which earlier fragment kick, published on any pair, a render's tiling kick waits for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CrossPairOrder {
    /// A render with an API task stage waits for the last fragment kick of such a render.
    TaskAfterTask,
    /// Every render waits for the last fragment kick of any render.
    All,
}

/// A pair holding a task-stage group failed or was quarantined, or the firmware dropped its groups: no
/// later task-stage render waits for the recorded fragment kick, which may not complete. The order
/// only sequences tiling and carries no data, so dropping it is always safe; the next task-stage
/// render may then overlap one still running elsewhere, once. Task-stage renders already published
/// behind that kick stay ordered behind it in the firmware until it completes or their own
/// watchdogs end them.
fn release_task_order() {
    LAST_TASK_FRAGMENT.store(0, core::sync::atomic::Ordering::Release);
}

/// Whether `packet` is a render with an API task stage.
fn packet_uses_task(packet: &Packet) -> bool {
    matches!(&packet.command, Validated::Render { resources: Some(programs), .. } if programs.uses_task())
}

impl CrossPairOrder {
    /// On the J813 macOS 27.0's TA kick for render n names render n - 1's 3D kick (see
    /// [`Pair::publish`]). Everywhere else a task-stage render's tiling kick waits for the
    /// previous task-stage render's fragment kick, so that two clients' task-stage tiling
    /// never runs at once.
    fn of(j813: bool) -> Self {
        if j813 { Self::All } else { Self::TaskAfterTask }
    }

    /// The fragment kick a tiling kick of a render with (`task`) or without an API task stage
    /// waits for, if any.
    fn source(self, task: bool) -> Option<&'static core::sync::atomic::AtomicU64> {
        match self {
            Self::All => Some(&LAST_FRAGMENT),
            Self::TaskAfterTask => task.then_some(&LAST_TASK_FRAGMENT),
        }
    }

    /// The dependency a tiling kick of the pair `qids` gets from the recorded fragment kick `last`:
    /// none without one, nor when it is the pair's own previous fragment kick (`qids[1]`), because
    /// a pair's tiling ring already runs its own kicks in order in the same VM slot, while another
    /// pair's fragment kick still orders cross-context tiling behind it.
    fn dependency(self, last: u64, qids: [u8; 2]) -> Option<KickDependency> {
        let _ = self;
        KickDependency::from_word(last)
            .filter(|d| d.word() != 0 && d.qid() != qids[0] && d.qid() != qids[1])
    }
}

fn render_barriers(
    fragment_stage: bool,
    stage_prefixes: bool,
    ordered_partial: bool,
    render_pairs: u8,
    dependencies: &RenderDependencies,
    own_tiling: KickDependency,
    compute_class: u8,
) -> RenderBarriers {
    let fragment_stage = fragment_stage || stage_prefixes;
    // Ordered partial rendering covers the renders the fragment barriers name, behind which the
    // tiling kick waits too. Only a queue of several pairs can reach such a render on another
    // pair through a compute wait, and only while one of its other pairs holds a render that has
    // not retired; with one pair per queue, or with the other pairs idle, the tiling kick keeps
    // overlapping compute waits and other queues' attachments.
    let ordered_indirect = ordered_partial && render_pairs > 1 && dependencies.sibling_in_flight;
    let mut tiling_barriers = [KickDependency::ZERO; crate::g17::fw::kick::KICK_BARRIERS_MAX];
    let mut tiling_count = 0;
    let mut fragment_barriers = [own_tiling;
        3 + crate::g17::pairs::COMPUTE_CHANNELS_MAX + crate::g17::hazard::PUBLICATION_BARRIERS];
    let mut fragment_count = 1;
    let mut tiling_types = [1; crate::g17::fw::kick::KICK_DEPENDENCIES];
    let mut fragment_types =
        [3; 4 + crate::g17::pairs::COMPUTE_CHANNELS_MAX + crate::g17::hazard::PUBLICATION_BARRIERS];
    fragment_types[0] = 1;
    for dependency in &dependencies.render_tiling[..dependencies.render_tiling_count] {
        tiling_barriers[tiling_count] = *dependency;
        tiling_types[tiling_count] = 2;
        tiling_count += 1;
    }
    for dependency in dependencies.render() {
        if fragment_stage {
            fragment_barriers[fragment_count] = *dependency;
            fragment_count += 1;
            // The fragment kick's own wait does not keep this render's fragment work behind
            // the dependency's. On another physical pair `fragment_busy` does not drain the
            // dependency before a tiler-heap overflow partial render. On this pair the fragment
            // ring is pipelined: a fragment kick starts while its ring predecessor's last tiles
            // still run (up to 96 us before the predecessor's end stamp on the J716c), so a
            // render that loads the tiles its predecessor stores read some of them too early.
            // Order the tiling kick behind the dependency's fragment completion wherever it runs.
            if ordered_partial {
                tiling_barriers[tiling_count] = *dependency;
                tiling_types[tiling_count] = 2;
                tiling_count += 1;
            }
        } else {
            tiling_barriers[tiling_count] = *dependency;
            // A full channel barrier uses the tiling encoder's class 2.
            // Class 3 belongs to the fragment encoder.
            tiling_types[tiling_count] = 2;
            tiling_count += 1;
        }
    }
    if fragment_stage {
        // The implicit parent covers only this physical ring. Preserve the logical
        // TA prefix when a predecessor was published on another pair, without
        // making this TA kick wait for that predecessor's fragment completion.
        for dependency in &dependencies.tiling[..dependencies.tiling_count] {
            if dependency.qid() != own_tiling.qid() {
                tiling_barriers[tiling_count] = *dependency;
                tiling_count += 1;
            }
        }
    }
    for compute in &dependencies.compute[..dependencies.compute_count] {
        tiling_barriers[tiling_count] = *compute;
        tiling_types[tiling_count] = compute_class;
        tiling_count += 1;
    }
    // Cross-queue same-execution firmware input sources (M5 Hop B) gate the tiling kick so both
    // vertex/tiling and fragment stages wait for every converted producer. Compute sources take
    // `compute_class` (completion class 1 on J714/J813); render fragment sources take class 2
    // (full channel barrier on J714, overridden to class 1 on J813).
    for idx in 0..dependencies.input_source_count {
        let dep = dependencies.input_sources[idx];
        let kind = if dependencies.input_source_render[idx] {
            2
        } else {
            compute_class
        };
        if let Some(slot) = (0..tiling_count).find(|&i| {
            tiling_barriers[i].qid() == dep.qid() && tiling_types[i] == kind
        }) {
            if dep.timestamp().is_later_than(tiling_barriers[slot].timestamp()) {
                tiling_barriers[slot] = dep;
                tiling_types[slot] = kind;
            }
            continue;
        }
        tiling_barriers[tiling_count] = dep;
        tiling_types[tiling_count] = kind;
        tiling_count += 1;
    }
    for compute in &dependencies.fragment_compute[..dependencies.fragment_compute_count] {
        fragment_barriers[fragment_count] = *compute;
        fragment_types[fragment_count] = compute_class;
        fragment_count += 1;
        // A fragment-only compute wait may transitively order an earlier render on another
        // pair (or write attachments read by a partial render), so promote it to tiling when
        // ordered partial rendering is advertised and another pair of the queue is busy.
        if ordered_indirect {
            tiling_barriers[tiling_count] = *compute;
            tiling_types[tiling_count] = compute_class;
            tiling_count += 1;
        }
    }
    // Only tile stores overlap: the tiling kick stays concurrent unless ordered partial
    // rendering is advertised and another pair of the queue is busy, where a tiler-heap overflow
    // partial render can touch the overlapping attachment before that pair's fragment pass
    // completes.
    for hazard in &dependencies.hazards[..dependencies.hazard_count] {
        fragment_barriers[fragment_count] = *hazard;
        fragment_count += 1;
        if ordered_indirect {
            tiling_barriers[tiling_count] = *hazard;
            tiling_types[tiling_count] = 2;
            tiling_count += 1;
        }
    }
    if stage_prefixes || ordered_partial {
        // Only identical words of the same class are interchangeable.
        let mut kept = 0;
        for read in 0..tiling_count {
            if (0..kept).any(|i| {
                tiling_barriers[i].word() == tiling_barriers[read].word()
                    && tiling_types[i] == tiling_types[read]
            }) {
                continue;
            }
            tiling_barriers[kept] = tiling_barriers[read];
            tiling_types[kept] = tiling_types[read];
            kept += 1;
        }
        tiling_count = kept;
        tiling_types[kept] = 1;
    }
    RenderBarriers {
        tiling: tiling_barriers,
        tiling_count,
        fragment: fragment_barriers,
        fragment_count,
        tiling_types,
        fragment_types,
    }
}

impl Pair {
    /// All descriptor bytes and retained allocations are ready before entry.
    /// The first inner producer establishes firmware ownership, including on
    /// later errors. Such failures retain the active packet for recovery.
    pub(crate) fn publish(
        &mut self,
        packet: Arc<Packet>,
        dependencies: &RenderDependencies,
        lease: PublicationLease,
        host: &mut impl Host,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result {
        use crate::g17::fw::{
            channels::WorkSlot,
            kick::{KickArgs, KickQos},
            queue::{
                FreeListBinding, QueueConfig, QueueConfigArgs, QueueConfigTarget, TilingBinding,
            },
        };
        use core::sync::atomic::{fence, Ordering};
        let (epoch, policy) = self.publication_preflight(&packet, host)?;
        let m5 = self.memory.graph.is_m5();
        let context_id = packet.context.id();
        let qos_slot = packet.context.qos_id();
        if m5 {
            if self.configured_context.is_some_and(|configured| configured != context_id)
                || self.configured_qos.is_some_and(|configured| configured != qos_slot)
            {
                self.identity_update = true;
            }
            if lease.buffer_context.is_some_and(|bound| bound != context_id) {
                return Err(EBUSY);
            }
        }
        self.graph_started = true;
        let ordinal = self.ordinal;
        let next_ordinal = ordinal.checked_add(1).ok_or(EOVERFLOW)?;
        let qids = self.qids();
        let kick_ids = self.kicks.each_ref().map(kick::Queue::id);
        // Command preparation assigns context channel state before publishing
        // producers. Pin identities before that assignment; warming never
        // enters this path and can still give its unused identities back.
        for id in kick_ids {
            host.publish_qid(id)?;
        }
        let kicks = self.kicks.each_ref().map(kick::Queue::timestamp);
        let parents = self.kicks.each_ref().map(kick::Queue::parent);
        let work = packet.completion.work_state()?;
        // A channel moves to this pair only after every publication made through it is
        // visible on both of its rings (the stamps cover ordinal + 1). Once the G17P queue
        // records carry a work slot, only that channel serves this graph.
        let required = self.memory.graph.work_slot;
        let work_slot = work.render_channel(self.slot, required, |old, published| {
            host.stamps(old).is_ok_and(|stamps| {
                stamps.into_iter().all(|stamp| retirement::stamp_covers(stamp, published))
            })
        })?;
        self.memory.bind_work_slot(ordinal, qids, work_slot)?;
        let payload = work.channel_payload(self.slot, ordinal)?;
        let stamps = host.stamps(qids)?;
        fence(Ordering::Acquire);
        let covered = stamps.map(|stamp| retirement::stamp_covers(stamp, ordinal));
        self.memory.completion_links(
            ordinal,
            kicks,
            payload,
            self.variant.fragment_busy && !covered[1],
        )?;
        let leads = match self.variant.lead_commands {
            true => {
                let init_manager = !self.memory.manager.initialized();
                self.memory.write_leads(ordinal, init_manager)?
            }
            false => [false; 2],
        };
        let context = &packet.context;
        let ring = 1u8 << policy.priority();
        let qos = context.qos_id();
        let qos_owners = [
            qos::Owner {
                qid: qids[0],
                qos,
                data_master: DataMaster::Tiling as u8,
            },
            qos::Owner {
                qid: qids[1],
                qos,
                data_master: DataMaster::Fragment as u8,
            },
        ];
        // The J813's (common 26A428) items carry configuration, descriptor and announcement in
        // one publication; macOS 27.0 never publishes a configuration alone there.
        let j813 = crate::g17::J813_FORMS.load(Ordering::Relaxed);
        let host_only_render_kicks =
            m5 && !j813 && self.board.is_some_and(|board| board.host_only_render_kicks);
        let cold_m5_config = m5 && !j813 && self.registered.is_none();
        if cold_m5_config && self.installed == [true; 2] {
            // The cold-install configuration pair must be consumed first.
            let cursors = self.memory.graph.cursors()?;
            if cursors.iter().zip(self.cursors).any(|(c, end)| c.read != end) {
                return Err(EBUSY);
            }
        }
        // M5 carries the identity update bits only on a changed identity.
        let identity_update = if m5 { self.identity_update } else { self.context_update };
        let cache = if self.recovery_generation == epoch {
            self.configs
        } else {
            [None; 2]
        };
        // A covered queue holds the completion value of its newest kick. When that kick is the
        // previous publication of this pair in this recovery epoch, the seed would reload the
        // value already held, so the configuration record is needed only for its identity.
        // Each record costs the firmware time before it starts the kick.
        let held = if cold_m5_config && self.installed != [true; 2] {
            None
        } else {
            self.published_completions
                .take()
                .filter(|_| self.recovery_generation == epoch)
        };
        let config_context_id: u16 = context.id().try_into()?;
        let free_list_binding = FreeListBinding {
            va: self.free_list.control_va(),
            generation: lease.free_list_generation,
            slot: self.free_list.id().into(),
        };
        let tiling_binding = TilingBinding {
            pb_va: self.memory.manager.state_va(),
            pb_token: lease.buffer_token,
            pb_slot: self.buffer_id().into(),
            fragment_qid: qids[1],
        };
        let parameter_manager = (m5 && !j813).then(|| u32::from(self.buffer_id()));
        let scheduler_va = context.scheduler_va();
        let owner_pid = context.owner_pid();
        let mut configs = [None; 2];
        let mut present = [false; 2];
        for stage in 0..2 {
            let need_install = !self.installed[stage];
            let completion_seed = (covered[stage]
                && (!m5 || need_install || self.context_update))
                .then(|| {
                    // The predecessor's timestamp with the stage's scratch payload: the
                    // previous pass's on fragment; with the G17D forms 0 on tiling, as the
                    // G17D's tiling queues are seeded (its fragment checks read the paired
                    // fragment queue's payload, not this one).
                    let tiling_zero = stage == 0 && m5 && self.g17d_forms();
                    kicks[stage].prev().completion_value(if tiling_zero {
                        0
                    } else {
                        payload.wrapping_sub(1)
                    })
                });
            let reload = kicks[stage]
                .prev()
                .completion_value(payload.wrapping_sub(1));
            let need_seed = completion_seed.is_some()
                && !(self.installed[stage] && held.is_some_and(|h| h[stage] == reload));
            let skip_steady = !cold_m5_config
                && !j813
                && !need_install
                && !identity_update
                && !need_seed
                && cache[stage].as_ref().is_some_and(|cached| {
                    cached.matches_steady_render_identity(
                        config_context_id,
                        &free_list_binding,
                        scheduler_va,
                        policy,
                        qos,
                        owner_pid,
                        (stage == 0).then_some((&tiling_binding, parameter_manager)),
                    )
                });
            if skip_steady {
                continue;
            }
            let args = QueueConfigArgs {
                target: if stage == 0 {
                    QueueConfigTarget::Tiling(Some(tiling_binding))
                } else {
                    QueueConfigTarget::Fragment
                },
                kick_ring_va: self.kicks[stage].low_va(),
                kick_ring_fw_va: self.kicks[stage].firmware_va(),
                qid: qids[stage],
                install: need_install,
                completion_seed,
                context_id: config_context_id,
                free_list: free_list_binding,
                scheduler_va,
                policy,
                qos_slot: qos,
                qos_update: identity_update,
                owner_pid,
                context_update: identity_update,
            };
            let config = if m5 {
                crate::g17::fw::m5::queue::config(
                    &args,
                    crate::g17::fw::m5::queue::ConfigProfile {
                        soft_fault_enabled: true,
                        extended: false,
                        // macOS 27.0's J813 TA configuration names the paired 3D queue at
                        // +0x82 (qid 1 beside pb_slot 0), not the parameter manager.
                        parameter_manager: if stage == 0 { parameter_manager } else { None },
                    },
                )?
            } else {
                QueueConfig::new(&args)?
            };
            if cold_m5_config && self.installed != [true; 2] {
                configs[stage] = Some(config);
                continue;
            }
            let mut check = config;
            if check.completion_seed_valid != 0
                && self.installed[stage]
                && held.is_some_and(|h| h[stage] == reload)
            {
                check.completion_seed_valid = 0;
                check.completion_seed = 0;
            }
            // macOS 27.0 sends a configuration with every J813 kick, so the firmware always
            // runs a kick under the context its own record names; leaving it out let a fragment
            // run under another client's (or no) context under parallel load.
            if j813 || publication::required(cache[stage], check) {
                present[stage] = true;
                configs[stage] = Some(config);
            }
        }
        if cold_m5_config && self.installed != [true; 2] {
            let cold = [configs[0].ok_or(EIO)?, configs[1].ok_or(EIO)?];
            return self.publish_m5_configuration(&packet, cold, kicks, policy, ring, host);
        }
        // An idle pair's next command starts from the rings' cursors; behind a command in
        // flight it starts from that command's windows, and only the producers are checked.
        let cursors = match self.active.front() {
            Some(_) => None,
            None => Some(self.memory.graph.cursors()?),
        };
        let producers = match cursors {
            Some(cursors) => cursors.map(|cursors| cursors.write),
            None => self.memory.graph.write_cursors()?,
        };
        if producers != self.cursors {
            return Err(EBUSY);
        }
        let queues = qids.map(|qid| self.memory.graph.queue_va(qid));
        let Validated::Render {
            pass, ray_query, resources, ..
        } = &packet.command
        else {
            return Err(EINVAL);
        };
        let ray_query = ray_query
            .as_deref()
            .unwrap_or(&crate::g17::fw::render_rt::RayQueryStage::NONE_PAIR);
        let task = resources.as_ref().is_some_and(|programs| programs.uses_task());
        let own_tiling = KickDependency::new(qids[0], kicks[0]).ok_or(EINVAL)?;
        let mut barriers = render_barriers(
            pass.fragment_barriers,
            pass.stage_prefixes,
            self.variant.fragment_busy,
            crate::g17::pairs::per_owner(),
            dependencies,
            own_tiling,
            self.board.map_or(2, crate::g17::fw::m5::compute::explicit_dependency),
        );
        // On the J813 a tiling kick also waits for the last fragment kick published, on any
        // pair, as macOS 27.0 orders them there: its TA kick for render n names render n - 1's
        // 3D kick (every such dependency in its captured queues). Without it a TA ran beside
        // another context's 3D, and that 3D fetched its own tile data (ISP parameter fetch,
        // requestor 0x9a) through the TA's VM slot, or slot 0, and faulted.
        // Everywhere else renders with an API task stage are ordered the same way among
        // themselves: eight clients' task-stage renders run at once started tiling, consumed
        // their kicks and never ended, and none of them was ever stamped.
        let order = CrossPairOrder::of(j813);
        let mut cross_pair_slot = None;
        if let Some(source) = order.source(task) {
            let last = order.dependency(source.load(core::sync::atomic::Ordering::Acquire), qids);
            if let Some(last) = last {
                if let Some(slot) =
                    (0..barriers.tiling_count).find(|&i| barriers.tiling[i].qid() == last.qid())
                {
                    if last.timestamp().is_later_than(barriers.tiling[slot].timestamp()) {
                        barriers.tiling[slot] = last;
                    }
                    cross_pair_slot = Some(slot);
                } else if barriers.tiling_count < barriers.tiling.len() {
                    cross_pair_slot = Some(barriers.tiling_count);
                    barriers.tiling[barriers.tiling_count] = last;
                    barriers.tiling_types[barriers.tiling_count] = 2;
                    barriers.tiling_count += 1;
                    barriers.tiling_types[barriers.tiling_count] = 1;
                }
            }
        }
        let tiling_barriers = &barriers.tiling[..barriers.tiling_count];
        // With the G17D forms a fragment kick with history also names its parent's
        // predecessor, in class 1, after the self-parent (classes [1, 3, 1] for a lone pass).
        let ancestor = if m5 && self.g17d_forms() {
            self.kicks[1].ancestor()
        } else {
            None
        };
        let mut fragment_types = [0u8;
            5 + crate::g17::pairs::COMPUTE_CHANNELS_MAX + crate::g17::hazard::PUBLICATION_BARRIERS];
        fragment_types[..barriers.fragment_count + 1]
            .copy_from_slice(&barriers.fragment_types[..barriers.fragment_count + 1]);
        if ancestor.is_some() {
            fragment_types[barriers.fragment_count + 1] = 1;
        }
        let fragment_typed = barriers.fragment_count + 1 + usize::from(ancestor.is_some());
        if m5 && j813 {
            // The J813 forms' firmware cross waits (Board::firmware_cross_waits): every TA and 3D
            // dependency, explicit or the self-parent, takes the completion class (1), as macOS
            // 27.0's own J813/J815 kicks do. The cross-client CrossPairOrder TA wait keeps class 2.
            barriers.tiling_types[..=barriers.tiling_count].fill(1);
            if let Some(slot) = cross_pair_slot {
                barriers.tiling_types[slot] = 2;
            }
            fragment_types[..fragment_typed].fill(1);
        }
        let barrier_types = [
            &barriers.tiling_types[..barriers.tiling_count + 1],
            &fragment_types[..fragment_typed],
        ];
        let prepared = self.prepared.as_ref().ok_or(EIO)?;
        let m5_kick = match (prepared.register_arrays, prepared.kick_flags) {
            (Some(arrays), Some(flags)) if m5 => Some((arrays, flags)),
            (None, None) if !m5 => None,
            _ => return Err(EIO),
        };
        let args = |stage: usize, barriers, arrays| KickArgs {
            qid: qids[stage],
            timestamp: kicks[stage],
            parent: parents[stage],
            ancestor: if stage == 1 { ancestor } else { None },
            barriers,
            dependency_types: m5.then_some(barrier_types[stage]),
            descriptor_va: self.memory.graph.descriptor_va(stage, ordinal),
            queue_va: queues[stage],
            qos: KickQos {
                slot: qos,
                class: if stage == 0 {
                    abi::TA_QOS_CLASS
                } else {
                    abi::FRAGMENT_QOS_CLASS
                },
            },
            // Render kicks name no MCache table, so kick-entry bit 58 stays
            // clear. The fragment attachments still order overlapping renders
            // through their footprints (`Job::footprint`). On the A18 Pro,
            // naming a pass's attachments made a 2048x2048 RGBA8 upload
            // rewritten back to back cost 335 us per pass instead of 237 us,
            // about 6 us per named MiB, while render rows that blend, resolve
            // or sample their targets did not move. Compute kicks keep naming
            // their write ranges (`ComputeDescriptor::write_mcache`), which
            // speeds up fills.
            mcache: None,
            // Common 26A428 and the host-only form use an empty tiling event mask.
            event_mask: if m5 && stage == 0 && !j813 && !host_only_render_kicks {
                [0, 0, 0, 1u64 << 62]
            } else {
                abi::RENDER_KICK_EVENT_MASK
            },
            register_arrays: arrays,
            scs_enabled: match m5_kick {
                Some((_, flags)) => flags.scratch[stage],
                None => ray_query[stage].scratch.enabled(),
            },
            compute_matrix: m5_kick.is_some_and(|(_, flags)| flags.matrix[stage]),
            priority: policy.priority(),
        };
        let ta_args = args(
            0,
            tiling_barriers,
            match m5_kick {
                Some((arrays, _)) => arrays[0],
                None => abi::TaDescriptor::register_bindings(
                    self.memory.graph.descriptor_client(0, ordinal)?,
                    ray_query[0].scratch.enabled(),
                    self.variant.programs,
                )?,
            },
        );
        let fragment_args = args(
            1,
            &barriers.fragment[..barriers.fragment_count],
            match m5_kick {
                Some((arrays, _)) => arrays[1],
                None => abi::FragmentDescriptor::register_bindings(
                    self.memory.graph.descriptor_client(1, ordinal)?,
                    ray_query[1].scratch.enabled(),
                    self.variant.programs,
                )?,
            },
        );
        let registration = if m5 {
            Registration::M5(crate::g17::fw::m5::queue::HardwareSubmission::new(
                (qids[1], self.kicks[1].low_va()),
                (qids[0], self.kicks[0].low_va()),
                policy.priority(),
                true,
            )?)
        } else {
            Registration::Neo(RenderRegistration::new(
                (qids[1], self.kicks[1].low_va()),
                (qids[0], self.kicks[0].low_va()),
                policy.priority(),
            )?)
        };
        let [tiling_kick, fragment_kick] = &mut self.kicks;
        let tiling_kick = tiling_kick.prepare_entry(&ta_args)?;
        let fragment_kick = fragment_kick.prepare_entry(&fragment_args)?;
        let memory = &mut *self.memory;
        // For a firmware that supports host-only kicks, an installed render
        // pair with work in flight can use the host-port kick alone without
        // writing another item-ring notification when no configuration or lead
        // command is needed. Keep the ordinary inner publication for the first
        // command, a drained restart, a rebind, and a class change.
        let sparse_inner = host_only_render_kicks
            && self.active.front().is_some()
            && self.previous.is_none()
            && self.registered == Some(policy.priority())
            && !self.context_update
            && !self.identity_update
            && !present.into_iter().any(|value| value)
            && !leads.into_iter().any(|value| value);
        // Capture the previous active pass's published ordinal before pushing
        // the new Active entry so the host-only kick path can verify hardware
        // fragment-stamp lag both immediately before and after submitting
        // through the host command port.
        let previous_published = sparse_inner
            .then(|| {
                self.active
                    .back()
                    .and_then(|back| back.ticket.ordinal.checked_add(1))
            })
            .flatten();
        let lanes = [
            publication::Lane::new(
                &memory.graph,
                0,
                ordinal,
                self.cursors[0],
                qids[0],
                policy.priority(),
                configs[0].as_ref(),
                kicks[0],
                leads[0],
                sparse_inner,
            )?,
            publication::Lane::new(
                &memory.graph,
                1,
                ordinal,
                self.cursors[1],
                qids[1],
                policy.priority(),
                configs[1].as_ref(),
                kicks[1],
                leads[1],
                sparse_inner,
            )?,
        ];
        let windows = [lanes[0].window, lanes[1].window];
        let previous = match (self.active.front(), cursors) {
            (Some(active), _) => active.ticket.windows.map(|window| {
                let target = window.target();
                retirement::Cursors {
                    done: target,
                    read: target,
                    write: target,
                }
            }),
            (None, Some(cursors)) => cursors,
            (None, None) => return Err(EIO),
        };
        let fragment_slot = WorkSlot::new(
            DataMaster::Fragment,
            queues[1],
            qids[1],
            windows[1].target().try_into()?,
            self.outer_started & ring == 0,
        )?;
        let tiling_slot = WorkSlot::new(
            DataMaster::Tiling,
            queues[0],
            qids[0],
            windows[0].target().try_into()?,
            self.outer_started & ring == 0,
        )?;
        // M5 graphs keep no G17P event and inner-producer words.
        let legacy_state = if m5 {
            None
        } else {
            let event_slot = memory.graph.support.word(abi::storage::EVENT_SLOTS + 4)?;
            let next_event = event_slot.load(Ordering::Relaxed).wrapping_add(1);
            let inner = memory.graph.support.word(0x28000)?;
            let next_inner = (next_ordinal as u32).wrapping_mul(2);
            Some((event_slot, next_event, inner, next_inner))
        };
        let flist_submission = self.free_list.prepare_submission(2)?;
        let pm_submission = memory.manager.prepare_submission()?;
        let published = host.next_publication()?;
        packet.note_ordinal(published);
        packet.context.inc_render_active();
        self.active
            .push(Active {
                published,
                epoch,
                qos_completed: false,
                flist_completed: false,
                outer_published: false,
                generation: lease.free_list_generation,
                packet: packet.clone(),
                _work: work.clone(),
                ticket: Ticket {
                    ordinal,
                    windows,
                    previous,
                },
                kicks,
                // On M5 the cold-install configuration may already have
                // cleared context_update: the first publication after a
                // rebind still retires an unpublished `previous`.
                context_update: self.context_update
                    || (m5 && self.previous.as_ref().is_some_and(|p| p.publication.is_none())),
                failed: false,
                drained_result: None,
                abandoned_since: None,
                stamp_wait_since: None,
                stamps_owed: false,
                render_cache_recorded: false,
            })
            .map_err(|_| EBUSY)?;
        self.prepared = None;
        packet.mark_published();
        work.channel_published(self.slot, qids, next_ordinal);
        // The Active now retains this Packet and its identity and QoS pins; it
        // replaces the configuration-only identity owner.
        if let Some(configuration) = self.configuration.take() {
            configuration.release();
        }
        // M5 fills both lanes now; the host-port transaction precedes either
        // producer, which publish_inner advances.
        if m5 {
            for lane in &lanes {
                lane.prepare();
            }
        } else {
            lanes[1].publish_prefix();
        }
        fragment_kick.commit();
        if !m5 {
            lanes[1].publish_kick();
        }
        tiling_kick.commit();
        let mut qos_publications = [None; 2];
        let result = (|| {
            let [fragment, tiling] = host.qos_publish_pair(
                [qos_owners[1], qos_owners[0]],
                context.scheduler_va(),
                policy,
            )?;
            qos_publications = [Some(tiling), Some(fragment)];
            // A class change happens only at a rebind, after the pair drained.
            if self.registered != Some(policy.priority()) {
                host.install_pair(&registration)?;
                self.registered = Some(policy.priority());
            }
            // When the previous active pass has not yet completed on hardware
            // (its fragment stamp still lags `previous_published`), attempt the
            // host-only command-port advance; `advance_host_only_pair` re-checks
            // SGX power and the fragment stamp after the MMIO write reaches SGX
            // and falls back to preparing the reserved outer slots if hardware
            // finished or gated during the window.
            let try_host_only = previous_published.filter(|&published| {
                host.stamps(qids).ok().is_some_and(|stamps| {
                    !retirement::stamp_covers(stamps[0], published)
                        && !retirement::stamp_covers(stamps[1], published)
                })
            });
            if let Some(published) = try_host_only {
                host.advance_host_only_pair(
                    policy.priority(),
                    &fragment_slot,
                    &tiling_slot,
                    published,
                    || {
                        work.add_submitted_kicks(2)?;
                        flist_submission.commit();
                        pm_submission.commit();
                        Ok(())
                    },
                )
            } else {
                host.publish_outer_pair(
                    policy.priority(),
                    &fragment_slot,
                    &tiling_slot,
                    || {
                        work.add_submitted_kicks(2)?;
                        flist_submission.commit();
                        pm_submission.commit();
                        Ok(())
                    },
                    || match legacy_state {
                        Some((event_slot, next_event, inner, next_inner)) => {
                            lanes[0].publish_tiling(event_slot, next_event, inner, next_inner)
                        }
                        None => {
                            lanes[1].publish_kick();
                            lanes[0].publish_kick();
                        }
                    },
                )
                .map(Some)
            }
        })();
        let outer_next = match result {
            Ok(next) => {
                if leads[0] {
                    self.memory.manager.mark_initialized();
                }
                next
            }
            Err(error) => {
                self.quarantined = true;
                self.memory.mark_auxiliary_dirty();
                if !packet.completion.spared() && self.terminal.is_none() {
                    self.terminal = Some((packet.completion.status().clone(), error));
                }
                self.active
                    .back()
                    .ok_or(EIO)?
                    .packet
                    .completion
                    .quarantine_render();
                for publication in qos_publications.into_iter().flatten() {
                    host.qos_cancel(publication)?;
                }
                self.active.back_mut().ok_or(EIO)?.qos_completed = true;
                self.quarantined = true;
                self.record_publication_failure(&packet, error, defer)?;
                return Err(error);
            }
        };
        self.ordinal = next_ordinal;
        let fragment = KickDependency::new(qids[1], kicks[1]);
        packet.context.note_render_kick(
            self.slot,
            epoch,
            packet.order.sequence,
            fragment,
            &packet.completion,
        );
        if let Some(active) = self.active.back_mut() {
            active.render_cache_recorded = true;
        }
        if let Some(fragment) = fragment {
            packet.completion.note_render_publication(fragment);
            LAST_FRAGMENT.store(fragment.word(), core::sync::atomic::Ordering::Release);
            if task {
                LAST_TASK_FRAGMENT.store(fragment.word(), core::sync::atomic::Ordering::Release);
            }
        }
        self.cursors = windows.map(|window| window.target());
        for stage in 0..2 {
            if let Some(config) = configs[stage] {
                self.configs[stage] = Some(config);
            }
        }
        self.recovery_generation = epoch;
        self.installed = [true; 2];
        self.published_completions = Some(kicks.map(|kick| kick.completion_value(payload)));
        if m5 {
            // Both configurations of this publication carried any update bits,
            // so firmware applies them before this kick.
            self.configured_context = Some(context_id);
            self.configured_qos = Some(qos_slot);
            self.identity_update = false;
        }
        self.outer_started |= ring;
        if let Some(previous) = self.previous.as_mut().filter(|p| p.publication.is_none()) {
            previous.publication = Some(ordinal);
        }
        let scheduler = packet.context.scheduler_va();
        if self.executed != 0 && self.executed != scheduler {
            self.switch = Some((self.executed, ordinal));
        }
        self.executed = scheduler;
        packet.context.mark_published();
        let outer = outer_next.map(|next| (&fragment_slot, &tiling_slot, next));
        self.announce_publication(
            host,
            outer,
            lease.free_list_generation,
            policy.priority(),
            &packet,
            defer,
        )?;
        // Publish a single-render firmware-source snapshot only after `announce_publication`
        // has exposed the retained pair and rung the doorbell (matching compute publication),
        // so a direct consumer never observes a kick before outer exposure or after an error.
        if (m5 || self.firmware_render_sources) && !packet.cancel_requested() {
            if let Some(fragment) = fragment {
                packet.completion.note_source_published(crate::g17::fence::PublishedSource {
                    epoch,
                    published,
                    dependency: fragment,
                    stamp_va: 0,
                    execution_share: packet.context.execution_share_id(),
                    readers: self.source_readers.clone(),
                    render: true,
                });
                if packet.cancel_requested() {
                    packet.completion.clear_source_published();
                }
            }
        }
        Ok(())
    }

    /// M5 cold install: the queues consume their initial configuration
    /// records, published as one configuration pair, before the first kick
    /// pair. Returns EBUSY so the command publishes once they are consumed.
    fn publish_m5_configuration(
        &mut self,
        packet: &Arc<Packet>,
        configs: [crate::g17::fw::queue::QueueConfig; 2],
        kicks: [KickTimestamp; 2],
        policy: crate::g17::fw::queue::Policy,
        ring: u8,
        host: &mut impl Host,
    ) -> Result {
        use crate::g17::fw::queue::ITEM_RING_ENTRIES;
        if self.configuration.is_some() {
            return Err(EBUSY);
        }
        let ordinal = self.ordinal;
        let qids = self.qids();
        let lanes = [
            publication::Lane::new(
                &self.memory.graph,
                0,
                ordinal,
                self.cursors[0],
                qids[0],
                policy.priority(),
                Some(&configs[0]),
                kicks[0],
                false,
                false,
            )?,
            publication::Lane::new(
                &self.memory.graph,
                1,
                ordinal,
                self.cursors[1],
                qids[1],
                policy.priority(),
                Some(&configs[1]),
                kicks[1],
                false,
                false,
            )?,
        ];
        let ends = self.cursors.map(|base| (base + 1) % ITEM_RING_ENTRIES);
        let slot = |stage: usize| -> Result<WorkSlot> {
            WorkSlot::new(
                DataMaster::Compute,
                self.memory.graph.queue_va(qids[stage]),
                qids[stage],
                ends[stage].try_into()?,
                true,
            )
        };
        let (tiling, fragment) = (slot(0)?, slot(1)?);
        self.configuration = Some(configuration::Configuration::new(
            &packet.context,
            ends,
            host.generation(),
        )?);
        let configuration = self.configuration.as_mut().ok_or(EIO)?;
        let configured =
            host.publish_configuration_pair(policy.priority(), &fragment, &tiling, || {
                // Ownership exists before either item producer can become visible.
                configuration.mark_visible();
                for lane in &lanes {
                    lane.publish_prefix();
                }
            });
        if let Err(error) = configured {
            if self.configuration.as_ref().is_some_and(|owner| !owner.visible()) {
                self.configuration.take().ok_or(EIO)?.release();
            }
            return Err(error);
        }
        self.cursors = ends;
        self.installed = [true; 2];
        self.configured_context = Some(packet.context.id());
        self.configured_qos = Some(packet.context.qos_id());
        self.configs = [Some(configs[0]), Some(configs[1])];
        self.context_update = false;
        self.identity_update = false;
        self.outer_started |= ring;
        packet.context.mark_published();
        host.notify_render(policy.priority())?;
        Err(EBUSY)
    }

    /// Everything that must hold before a publication changes any state: no alias work
    /// pending, a healthy device epoch, room in the active ring, this slot's packet, the
    /// prepared descriptors for this ordinal, a clean completion status and a registration
    /// class the pair can still take. Returns the epoch and the owner's policy.
    fn publication_preflight(
        &self,
        packet: &Arc<Packet>,
        host: &mut impl Host,
    ) -> Result<(u64, crate::g17::fw::queue::Policy)> {
        if self.pending_aliases.is_some() || self.kick_aliases.is_some() {
            return Err(EBUSY);
        }
        let (epoch, recovery_state) = host.epoch()?;
        if recovery_state != 0
            || self.quarantined
            || !self.active.room()
            || packet.completion.render_slot() != Some(self.slot)
        {
            return Err(EBUSY);
        }
        let prepared = self.prepared.as_ref().ok_or(EINVAL)?;
        if !Arc::ptr_eq(&prepared.packet, packet)
            || prepared.ordinal != self.ordinal
            || !self.memory.owns(self.ordinal)
            || !packet.context.is_current()
        {
            return Err(EIO);
        }
        if packet.completion.status().get() != 0 {
            return Err(EIO);
        }
        let policy = packet.context.policy();
        // A registration of another class can only follow a rebind, which
        // requires the pair to have drained.
        if self
            .registered
            .is_some_and(|class| class != policy.priority())
            && self.in_flight()
        {
            return Err(EIO);
        }
        Ok((epoch, policy))
    }

    /// Records a failed publication on the retained active entry: the terminal status
    /// (once), the deferred failure and the entry's failed flag.
    fn record_publication_failure(
        &mut self,
        packet: &Arc<Packet>,
        error: Error,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result {
        if !packet.completion.spared() && self.terminal.is_none() {
            self.terminal = Some((packet.completion.status().clone(), error));
        }
        defer(Deferred::FailedOwned(packet.completion.clone(), error))?;
        self.active.back_mut().ok_or(EIO)?.failed = true;
        Ok(())
    }

    /// Activates the pool lease and announces the retained pair to the firmware; a failure
    /// here quarantines the pair with the packet still retained for recovery.
    fn announce_publication(
        &mut self,
        host: &mut impl Host,
        outer: Option<(&WorkSlot, &WorkSlot, [u32; 2])>,
        free_list_generation: u64,
        priority: u8,
        packet: &Arc<Packet>,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result {
        let publish = (|| {
            host.activate_render_pool(self.free_list.id(), free_list_generation)?;
            if let Some((fragment_slot, tiling_slot, outer_next)) = outer {
                host.publish_retained_pair(priority, fragment_slot, tiling_slot, outer_next)?;
                self.active.back_mut().ok_or(EIO)?.outer_published = true;
                host.notify_render(priority)?;
            } else {
                self.active.back_mut().ok_or(EIO)?.outer_published = true;
                host.finish_host_only_pair()?;
            }
            crate::g17::trace::publish(
                crate::g17::trace::RENDER,
                self.qids()[1],
                self.ordinal as u32,
                packet,
            );
            host.note_submission()
        })();
        if let Err(error) = publish {
            self.quarantined = true;
            self.memory.mark_auxiliary_dirty();
            // The firmware may never run this kick, and its own watchdog will not end it.
            self.release_task_order_if_held();
            self.active
                .back()
                .ok_or(EIO)?
                .packet
                .completion
                .quarantine_render();
            self.record_publication_failure(packet, error, defer)?;
            return Err(error);
        }
        Ok(())
    }
}

struct Observer<'a, H> {
    memory: &'a memory::Memory,
    qids: [u8; 2],
    host: &'a mut H,
}
impl<H: Host> retirement::Memory for Observer<'_, H> {
    fn snapshot(&mut self, ordinal: u64) -> Result<retirement::Snapshot> {
        observation::snapshot(self.memory, ordinal)
    }

    fn stamps(&mut self) -> Result<[u32; 2]> {
        self.host.stamps(self.qids)
    }
    fn pass(&mut self, ordinal: u64) -> Result<[u64; 2]> {
        self.memory.pass(ordinal)
    }
    fn stage_timestamps(&mut self, ordinal: u64) -> Result<[u64; 4]> {
        self.memory.stage_timestamps(ordinal)
    }
}

impl Pair {
    fn qos_owners(&self) -> [qos::Owner; 2] {
        let qids = self.qids();
        let qos = self.context().qos_id();
        [
            qos::Owner {
                qid: qids[0],
                qos,
                data_master: DataMaster::Tiling as u8,
            },
            qos::Owner {
                qid: qids[1],
                qos,
                data_master: DataMaster::Fragment as u8,
            },
        ]
    }
    /// Bounded first-fault evidence while the recovery owner has firmware
    /// halted, before it acknowledges state 1. Never changes retirement.
    pub(crate) fn report_recovery(&self, stamps: Result<[u32; 2]>) {
        pr_warn!("G17: recovery render slot={} qids={:?} active={} prepared={} quarantined={} stamps={:?} freelist={:?}\n",
            self.slot, self.qids(), self.active.len(), self.prepared.is_some(),
            self.quarantined, stamps, self.free_list.counters());
        self.memory.manager.report_recovery();
        for active in self.active.iter().take(4) {
            if let Validated::Render { pass, .. } = &active.packet.command {
                pr_warn!("G17: recovery render geometry ordinal={} width={} height={} layers={} layout={:?}\n",
                    active.ticket.ordinal, pass.width, pass.height, pass.layers,
                    target::Layout::new(pass, self.clusters, self.variant.programs));
            }
            pr_warn!(
                "G17: recovery render ordinal={} published={} ctx={} seq={} snapshot={:?}\n",
                active.ticket.ordinal,
                active.outer_published,
                active.packet.context.id(),
                active.packet.order.sequence,
                observation::snapshot(&self.memory, active.ticket.ordinal)
            );
        }
    }

    /// Latches when the oldest unretired group executed and the firmware consumed its ring entries
    /// while `stamps` still lag it, and reports whether that has held for
    /// [`retirement::STAMP_FALLBACK_NS`] (`now`, host ns). The observation scan then retires it
    /// on its pass record instead of waiting for stamps no later event will move. Not on M5,
    /// whose pass record can precede the group's writes: as for M5 compute, only the stamps
    /// return the group's buffers.
    pub(crate) fn note_stamp_wait(
        &mut self,
        stamps: [u32; 2],
        state: u32,
        now: u64,
    ) -> Result<bool> {
        if self.quarantined || self.prepared.is_some() || state != 0 || self.memory.graph.is_m5() {
            return Ok(false);
        }
        let Some(front) = self.active.iter_mut().find(|active| !active.stamps_owed) else {
            return Ok(false);
        };
        if !front.outer_published {
            return Ok(false);
        }
        let published = front.ticket.ordinal.checked_add(1).ok_or(EOVERFLOW)?;
        if stamps
            .into_iter()
            .all(|stamp| retirement::stamp_covers(stamp, published))
        {
            front.stamp_wait_since = None;
            return Ok(false);
        }
        let snapshot = observation::snapshot(&self.memory, front.ticket.ordinal)?;
        if !retirement::observe(&front.ticket, snapshot).is_ok_and(|seen| seen.complete) {
            front.stamp_wait_since = None;
            return Ok(false);
        }
        let since = *front.stamp_wait_since.get_or_insert(now);
        Ok(Self::stamp_wait_expired(front, since, now))
    }

    /// Whether the front's stamp wait latched at `since` has run out by `now`. While other kicks
    /// of the group's ioctl still run, its stamps are not late: the wait restarts and the pair
    /// stays latched for the rescan.
    fn stamp_wait_expired(front: &mut Active, since: u64, now: u64) -> bool {
        let drained = || {
            // A node that cannot be read keeps the bound from the latch.
            front
                .packet
                .completion
                .work_state()
                .and_then(|work| work.drained())
                .unwrap_or(true)
        };
        match retirement::stamp_wait(since, now, drained) {
            retirement::StampWait::Waiting => false,
            retirement::StampWait::Restart(now) => {
                front.stamp_wait_since = Some(now);
                false
            }
            retirement::StampWait::Expired => true,
        }
    }

    /// Whether the oldest unretired group's stamp wait is latched: the observation scan rechecks
    /// the pair without a completion notification, which may never come for such a group.
    pub(crate) fn stamp_waiting(&self) -> bool {
        self.active
            .iter()
            .find(|active| !active.stamps_owed)
            .is_some_and(|front| front.stamp_wait_since.is_some())
    }

    /// The watchdog of `packet` expired while it is this pair's oldest group still to retire:
    /// if the firmware executed it and consumed its ring entries while the stamps lag, it
    /// retires on its pass record now instead of failing. Failing would give up on the stamps
    /// as well.
    pub(crate) fn expire_stamp_wait(
        &mut self,
        packet: &Arc<Packet>,
        stamps: [u32; 2],
        state: u32,
    ) -> Result<bool> {
        if !self
            .active
            .iter()
            .find(|active| !active.stamps_owed)
            .is_some_and(|front| Arc::ptr_eq(&front.packet, packet))
        {
            return Ok(false);
        }
        if !self.note_stamp_wait(stamps, state, crate::g17::now_ns())? && !self.stamp_waiting() {
            return Ok(false);
        }
        if let Some(front) = self.active.iter_mut().find(|active| !active.stamps_owed) {
            front.stamp_wait_since = Some(0);
        }
        Ok(true)
    }

    /// Evidence for a group whose watchdog expired: whether the firmware consumed its ring
    /// entries (the cursors), whether its halves ran (the pass record, which the tiler and
    /// fragment processing write), and whether its ioctl's work-state node drained, its outer
    /// work-ring entry was published, and its free-list completed. It separates work the
    /// firmware never picked up, work held behind another kick on the same work-state node,
    /// and work it started or finished without stamping, which the error alone does not say.
    /// The first few groups of a boot report; the rest would repeat them.
    pub(crate) fn report_timeout(
        &self,
        stamps: [u32; 2],
        state: u32,
        stamp_of: &dyn Fn(u8) -> Option<u32>,
    ) -> Option<u32> {
        /// Timeouts reported per boot: enough for every client of a parallel batch; the rest repeat them.
        const REPORTS: u32 = 8;
        static REPORTED: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
        let index = REPORTED.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
        if index >= REPORTS {
            return None;
        }
        let Some(front) = self.timeout_front() else {
            return None;
        };
        let ordinal = front.ticket.ordinal;
        // M5: tiling start and end, fragment start and end; which of them were written says
        // which half of the render stopped.
        let stages = self.memory.stage_timestamps(ordinal).unwrap_or_default();
        let Ok(snapshot) = observation::snapshot(&self.memory, ordinal) else {
            pr_warn!(
                "G17: render timeout slot {} ordinal {}: its graph could not be read\n",
                self.slot,
                ordinal
            );
            return None;
        };
        let work_state = match front
            .packet
            .completion
            .work_state()
            .and_then(|work| work.drained())
        {
            Ok(true) => "drained",
            Ok(false) => "pending",
            Err(_) => "unreadable",
        };
        pr_warn!(
            "G17: render timeout slot {} ordinal {} qids {:?}: stamps [{:#x}, {:#x}], recovery state {}, pass [{:#x}, {:#x}], stages [{:#x}, {:#x}, {:#x}, {:#x}], tiler {:?}, fragment {:?}, job list {}, work state {}, outer {}, flist {}\n",
            self.slot,
            ordinal,
            self.qids(),
            stamps[0],
            stamps[1],
            state,
            snapshot.pass[0],
            snapshot.pass[1],
            stages[0],
            stages[1],
            stages[2],
            stages[3],
            snapshot.cursors[0],
            snapshot.cursors[1],
            if snapshot.job_list_empty { "empty" } else { "not empty" },
            work_state,
            if front.outer_published { "published" } else { "unpublished" },
            if front.flist_completed { "done" } else { "pending" }
        );
        self.report_timeout_publication(front, stamp_of);
        Some(index)
    }

    /// The second line of a timeout report, and what a later sample repeats: what each kick
    /// was published to wait for, each named queue's completion stamp now, the completion
    /// links and configuration the pair published, and the ioctl's work-state node.
    fn report_timeout_publication(&self, front: &Active, stamp_of: &dyn Fn(u8) -> Option<u32>) {
        let ordinal = front.ticket.ordinal;
        let deps = |stage: usize| DependencyList {
            entry: self.kicks[stage].report_dependencies(front.kicks[stage]).ok(),
            stamp_of,
        };
        let links = self.memory.m5_link_words(ordinal).ok();
        let node = front
            .packet
            .completion
            .work_state()
            .ok()
            .map(|work| (work.progress().ok(), work.older_node()));
        // One line per kick and one for the rest: a long dependency list must not push the
        // links and the node past the printk record limit.
        for (stage, name) in [(0, "tiling"), (1, "fragment")] {
            pr_warn!(
                "G17: render timeout slot {} ordinal {} {} kick {:#x} waits {}\n",
                self.slot,
                ordinal,
                name,
                front.kicks[stage].get(),
                deps(stage)
            );
        }
        pr_warn!(
            "G17: render timeout slot {} ordinal {}: pair now: context update {}, identity update {}; links (hex) {:x?}; node {:?}\n",
            self.slot,
            ordinal,
            self.context_update,
            self.identity_update,
            links,
            node
        );
    }

    /// A later sample of a group a timeout report described: whether anything moved since.
    pub(crate) fn report_timeout_resample(
        &self,
        ordinal: u64,
        after_ms: u32,
        stamps: [u32; 2],
        stamp_of: &dyn Fn(u8) -> Option<u32>,
    ) {
        let Some(front) = self.timeout_front().filter(|front| front.ticket.ordinal == ordinal) else {
            pr_warn!(
                "G17: render timeout slot {} ordinal {} {} ms later: no longer the front\n",
                self.slot,
                ordinal,
                after_ms
            );
            return;
        };
        let stages = self.memory.stage_timestamps(ordinal).unwrap_or_default();
        let cursors = self.memory.graph.cursors().ok();
        pr_warn!(
            "G17: render timeout slot {} ordinal {} {} ms later: stamps [{:#x}, {:#x}], stages [{:#x}, {:#x}, {:#x}, {:#x}], cursors {:?}\n",
            self.slot,
            ordinal,
            after_ms,
            stamps[0],
            stamps[1],
            stages[0],
            stages[1],
            stages[2],
            stages[3],
            cursors
        );
        self.report_timeout_publication(front, stamp_of);
    }

    /// The group a timeout report describes: the oldest one not just owed its stamps (that one
    /// already finished on the GPU), else the front.
    fn timeout_front(&self) -> Option<&Active> {
        self.active
            .iter()
            .find(|active| !active.stamps_owed)
            .or_else(|| self.active.front())
    }

    /// Whether `packet`'s group is the one a timeout report describes ([`Self::timeout_front`]).
    pub(crate) fn front_is(&self, packet: &Arc<Packet>) -> bool {
        self.timeout_front()
            .is_some_and(|front| Arc::ptr_eq(&front.packet, packet))
    }

    /// The ordinal of that group, for a timeout report's later sample.
    pub(crate) fn front_ordinal(&self) -> Option<u64> {
        self.timeout_front().map(|front| front.ticket.ordinal)
    }

    fn selected(&self, masks: Option<[u64; 2]>) -> bool {
        masks.is_none_or(|masks| completion_noted(self.qids(), masks))
    }
    /// The oldest published group still running, for cross-VM timeout attribution
    /// (crate::g17::timeout). A quarantined pair's work holds the GPU until the firmware drains
    /// it, so it stays visible to other VMs' watchdogs, as compute does, marked as failed.
    /// Quarantined pairs whose groups all executed unstamped (`Self::executed_unstamped`) or
    /// that were parked out of service (`DRAIN_RETRY_LIMIT`) no longer hold the GPU, and groups
    /// that already retired (`Active::stamps_owed`) or were accounted drained are not the head.
    pub(crate) fn timeout_head(&self) -> Option<crate::g17::timeout::Head> {
        if self.quarantined
            && (self.drain_failures >= DRAIN_RETRY_LIMIT || self.executed_unstamped())
        {
            return None;
        }
        self.active
            .iter()
            .filter(|active| active.outer_published)
            .find(|active| !active.stamps_owed && active.drained_result.is_none())
            .map(|active| crate::g17::timeout::Head {
                vm: active.packet.context.vm().id(),
                published: active.published,
                finished: false,
                failed: self.quarantined,
                excused: active.packet.within_allowance(crate::g17::now_ns()),
                kill_pending: self.quarantined && active.packet.context.kill_pending(),
            })
    }

    pub(crate) fn contains_packet(&self, packet: &Arc<Packet>) -> bool {
        self.active
            .iter()
            .any(|active| Arc::ptr_eq(&active.packet, packet))
            || self
                .prepared
                .as_ref()
                .is_some_and(|prepared| Arc::ptr_eq(&prepared.packet, packet))
    }
    /// `packet` retired and its group only holds its descriptor (`Active::stamps_owed`).
    pub(crate) fn retired_held(&self, packet: &Arc<Packet>) -> bool {
        self.active
            .iter()
            .any(|active| active.stamps_owed && Arc::ptr_eq(&active.packet, packet))
    }
    pub(crate) fn replay_contains(&self, packet: &Arc<Packet>) -> bool {
        self.replay
            .iter()
            .any(|replay| Arc::ptr_eq(&replay.packet, packet))
    }
    pub(crate) fn take_deferred_timeout(&self) -> Option<(Arc<Packet>, Error)> {
        self.active.iter().find_map(|active| {
            active
                .packet
                .completion
                .take_deferred_timeout()
                .map(|error| (active.packet.clone(), error))
        })
    }

    pub(crate) fn oldest_packet(&self) -> Option<Arc<Packet>> {
        self.active
            .iter()
            .find(|active| !active.stamps_owed)
            .map(|active| active.packet.clone())
    }

    /// Oldest active group that has not already been marked blamed by an earlier recovery, falling
    /// back to the oldest active group when every retained group was already blamed.
    pub(crate) fn oldest_unblamed_packet(&self) -> Option<Arc<Packet>> {
        let index = oldest_unblamed_index(
            self.active
                .iter()
                .filter(|active| !active.stamps_owed)
                .map(|active| active.packet.completion.blamed()),
        )?;
        self.active
            .iter()
            .filter(|active| !active.stamps_owed)
            .nth(index)
            .map(|active| active.packet.clone())
    }
    /// Sample PM feedback only after this pair's exact retirement. A busy pair
    /// grows ahead of the render only by appending blocks to its inventory, as a
    /// firmware grow request does (`buffer::Manager::busy_target`), and otherwise
    /// keeps its current capacity and lets firmware request growth as needed.
    pub(crate) fn host_growth_target(&mut self, packet: &Packet) -> Result<Option<HostGrowth>> {
        let mut required =
            m5_render_submission::layout(&packet.command, self.clusters, self.variant.programs,
                self.board)?
                .tvb_blocks;
        // A mesh workgroup whose output is in flight when the tiler heap runs out loses part of
        // it, whether the firmware then grows the heap or partial-renders, and the tile-count
        // estimate does not see mesh output. Size the heap of a render with mesh shading ahead
        // of it, to the size its automatic growth reaches after one such render.
        if matches!(&packet.command, Validated::Render { pass, resources, .. }
            if pass.mesh_output || resources.as_ref().is_some_and(|p| p.uses_mesh()))
        {
            if let Some(floor) = self.memory.manager.mesh_floor() {
                required = required.max(floor);
            }
        }
        let now = crate::g17::now_ns();
        self.memory.manager.note_required(required, now);
        if self.in_flight() {
            if self.quarantined {
                return Ok(None);
            }
            let client = self.memory.context.vm().memory_client().cloned();
            return Ok(self
                .memory
                .manager
                .busy_target(required, now, client.as_ref())?
                .map(|target| HostGrowth::Busy { required, target }));
        }
        if !self.idle_for_context(self.context())? {
            return Err(EBUSY);
        }
        let feedback = if self.ordinal != 0 {
            self.memory.manager.automatic_target(now)?.unwrap_or(0)
        } else {
            0
        };
        // The estimate is an upper bound from the tile count, and the buffer's capacity was
        // fixed when it was created for this pair's first render. Grow as far as it goes, as the
        // firmware's own requests do (firmware_target), instead of failing the render with
        // ERANGE: a 16384x16384 no-attachment render after smaller ones lost the device
        // (dEQP-GLES31.functional.fbo.no_attachments.maximums.*).
        let required = required.min(self.memory.manager.max_blocks());
        let target = required.max(feedback).min(self.memory.manager.max_blocks());
        Ok((target > self.memory.manager.blocks())
            .then_some(HostGrowth::Idle { required, target }))
    }

    /// A quarantined pair, or a closed owner's pair that holds only groups whose stamps are
    /// owed (`Active::stamps_owed`): those already reported to their clients, and nothing but
    /// the stamps (or a kill of the context) releases their descriptors.
    pub(crate) fn needs_drain(&self) -> bool {
        self.quarantined || self.holds_only_owed_stamps()
    }

    fn holds_only_owed_stamps(&self) -> bool {
        self.owner.is_none()
            && self.prepared.is_none()
            && self.active.len() != 0
            && self.active.iter().all(|active| active.stamps_owed)
    }

    /// Work no other owner can bind this pair past: a quarantine, or a group whose stamps are
    /// owed. Only the firmware draining the pair (the stamps, or a kill of its context) or a
    /// processor stop ends either, so admission holds the slot from every other owner meanwhile.
    /// A group of this pair retired without its stamps, which the firmware still owes.
    pub(crate) fn owes_stamps(&self) -> bool {
        self.active.iter().any(|active| active.stamps_owed)
    }

    pub(crate) fn unreusable_work(&self) -> bool {
        self.quarantined || self.active.iter().any(|active| active.stamps_owed)
    }

    /// Whether a settlement attempt of this drained pair is due at `now`.
    pub(crate) fn drain_due(&self, now: u64) -> bool {
        now >= self.drain_retry_at
    }

    /// Host ns until the next settlement attempt, if one is waiting for its backoff.
    pub(crate) fn drain_delay(&self, now: u64) -> Option<u64> {
        (self.drain_failures != 0 && self.drain_retry_at > now).then(|| self.drain_retry_at - now)
    }

    /// Records a failed settlement at `now` and returns the number of consecutive failures.
    /// The next attempt waits `DRAIN_RETRY_MIN_NS << (failures - 1)`, at most
    /// `DRAIN_RETRY_MAX_NS`; from `DRAIN_RETRY_LIMIT` on, `DRAIN_PARKED_RETRY_NS`.
    pub(crate) fn note_drain_failure(&mut self, now: u64) -> u32 {
        self.drain_failures = self.drain_failures.saturating_add(1);
        self.drain_retry_at = now.saturating_add(drain_retry_delay(self.drain_failures));
        self.drain_failures
    }

    /// Consecutive failed settlements since the pair last settled.
    pub(crate) fn drain_failures(&self) -> u32 {
        self.drain_failures
    }

    /// One debugfs line for a pair that is quarantined or holds work: what keeps it.
    pub(crate) fn write_hold(&self, f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
        if !self.quarantined && self.active.len() == 0 && self.prepared.is_none() {
            return Ok(());
        }
        writeln!(
            f,
            "render_pair slot={} context={} owner={} quarantined={} active={} owed={} prepared={} ordinal={} freelist={:?} unstamped={} killed={} kill_published={} drain_failures={}",
            self.slot,
            self.context().id(),
            u8::from(self.owner.is_some()),
            u8::from(self.quarantined),
            self.active.len(),
            self.active.iter().filter(|active| active.stamps_owed).count(),
            u8::from(self.prepared.is_some()),
            self.ordinal,
            self.free_list.counters().ok(),
            u8::from(self.executed_unstamped()),
            u8::from(self.context_killed()),
            u8::from(self.context().kill_published()),
            self.drain_failures
        )
    }

    /// Bounded state of a pair whose settlement failed, for the log.
    pub(crate) fn report_drain(&self, host: &impl Host) {
        let stamps = host.stamps(self.qids());
        pr_warn!(
            "G17: drained render slot={} qids={:?} owner={} quarantined={} active={} prepared={} stamps={:?} freelist={:?} killed={} unstamped={}\n",
            self.slot,
            self.qids(),
            self.owner.is_some(),
            self.quarantined,
            self.active.len(),
            self.prepared.is_some(),
            stamps,
            self.free_list.counters(),
            self.context_killed(),
            self.executed_unstamped()
        );
        for active in self.active.iter().take(4) {
            pr_warn!(
                "G17: drained render slot={} ordinal={} owned={} published={} flist={} qos={} failed={} stamps_owed={} drained={:?}\n",
                self.slot,
                active.ticket.ordinal,
                self.memory.owns(active.ticket.ordinal),
                active.outer_published,
                active.flist_completed,
                active.qos_completed,
                active.failed,
                active.stamps_owed,
                active.drained_result.map(|result| result.err())
            );
        }
    }

    /// A restart before `generation` blamed this pair's spared work as collateral, and none of
    /// it retired since.
    pub(crate) fn collateral_before(&self, generation: u64) -> bool {
        self.collateral_at.is_some_and(|at| at < generation)
    }
    pub(crate) fn note_collateral(&mut self, generation: u64) {
        self.collateral_at.get_or_insert(generation);
    }
    pub(crate) fn oldest_spared(&self) -> Option<bool> {
        self.active
            .iter()
            .find(|active| !active.stamps_owed)
            .map(|active| active.packet.completion.spared())
    }
    /// A recovery record names one of this pair's queues and the completion
    /// stamp of the group it interrupted, `(ordinal + 1) << 8` like the pair's
    /// stamps. Without a stamp match the oldest published unretired group is marked.
    pub(crate) fn note_interrupted(&self, stamp: u32) -> recovery::Interrupted {
        let sequence = stamp >> 8;
        if let Some(active) = self
            .active
            .iter()
            .filter(|active| active.outer_published)
            .find(|active| record_sequence(active.ticket.ordinal) == sequence)
        {
            if active.stamps_owed {
                return recovery::Interrupted::None;
            }
            active.packet.completion.note_interrupted();
            return recovery::Interrupted::Exact;
        }
        match self
            .active
            .iter()
            .find(|active| active.outer_published && !active.stamps_owed)
        {
            Some(active) => {
                active.packet.completion.note_interrupted();
                recovery::Interrupted::Oldest
            }
            None => recovery::Interrupted::None,
        }
    }
    pub(crate) fn visit_owners(&self, visit: &mut dyn FnMut(&Arc<VmStatus>)) {
        for active in self.active.iter() {
            visit(active.packet.completion.status());
        }
    }
    /// The context ID (UAT slot) of every unretired in-flight packet.
    pub(crate) fn visit_contexts(&self, visit: &mut dyn FnMut(u32)) {
        for active in self.active.iter().filter(|active| !active.stamps_owed) {
            visit(active.packet.context.id());
        }
    }
    pub(crate) fn classify(&self, classify: &dyn Fn(&Arc<VmStatus>) -> recovery::Class) {
        for active in self.active.iter().filter(|active| !active.stamps_owed) {
            active
                .packet
                .completion
                .classify(classify(active.packet.completion.status()));
        }
    }
    /// A slot stamp must name unretired retained work before its execution markers are meaningful.
    pub(crate) fn pass_started(&self, stamp: u64) -> Option<bool> {
        const MASK: u64 = (1 << 40) - 1;
        let ordinal = self
            .active
            .iter()
            .filter(|active| !active.stamps_owed)
            .map(|active| active.ticket.ordinal)
            .find(|ordinal| ordinal.wrapping_add(1) & MASK == stamp & MASK)?;
        Some(observation::snapshot(&self.memory, ordinal).ok()?.pass[0] != 0)
    }

    /// The state of the oldest published unretired group that was not already discarded or blamed
    /// by an earlier recovery: started, unstarted (neither its tiler start nor its fragment end
    /// written, with the sequence recovery records name it by), or every such fresh group
    /// finished both stages.
    ///
    /// Groups an earlier recovery interrupted or blamed are skipped, matching [`Self::running`]: a
    /// restart drops started groups so their pass records stay half-written without anything
    /// running. When no fresh group exists at all, returns `None` so single-group repeat hangs keep
    /// their existing repeat-blame protection.
    pub(crate) fn front_untouched(&self) -> Option<Front> {
        front_untouched_from(
            self.active
                .iter()
                .filter(|active| active.outer_published && !active.stamps_owed)
                .map(|active| {
                    let prior = active.packet.completion.interrupted()
                        || active.packet.completion.blamed();
                    let pass = (!prior)
                        .then(|| observation::snapshot(&self.memory, active.ticket.ordinal).ok())
                        .flatten()
                        .map(|snapshot| snapshot.pass);
                    (prior, pass, record_sequence(active.ticket.ordinal))
                }),
        )
    }

    /// A published unretired group whose tiler started and whose fragment end is unwritten, with
    /// its pass record. Groups an earlier recovery listed or blamed are skipped: a restart drops
    /// started groups, so their records stay half-written without anything running. So is a
    /// record a restart that did not list the group left behind ([`runs`]).
    fn running(&self) -> Option<(&Active, [u64; 2])> {
        self.active
            .iter()
            .filter(|active| {
                active.outer_published
                    && !active.stamps_owed
                    && !active.packet.completion.interrupted()
                    && !active.packet.completion.blamed()
            })
            .find_map(|active| {
                let pass = observation::snapshot(&self.memory, active.ticket.ordinal).ok()?.pass;
                runs(pass, active.packet.completion.unlisted_start()).then_some((active, pass))
            })
    }

    /// A firmware restart listed none of this pair's commands: the firmware did not hold any of
    /// its groups in flight. Read while firmware is halted, before it resumes: each fresh group
    /// whose record reads its tiler start without a fragment end keeps that start as a leftover
    /// ([`runs`]). A group that runs again writes a new start.
    pub(crate) fn note_unlisted_restart(&self) {
        for active in self.active.iter().filter(|active| {
            active.outer_published
                && !active.stamps_owed
                && !active.packet.completion.interrupted()
                && !active.packet.completion.blamed()
        }) {
            if let Ok(snapshot) = observation::snapshot(&self.memory, active.ticket.ordinal) {
                if let Some(start) = unlisted_start(snapshot.pass) {
                    active.packet.completion.note_unlisted_start(start);
                }
            }
        }
    }

    /// The owner of the `running` group and its tiler start, read while firmware is halted.
    pub(crate) fn running_start(&self) -> Option<(&Arc<VmStatus>, u64)> {
        self.running().map(|(active, pass)| (active.packet.completion.status(), pass[0]))
    }

    /// Firmware is halted and all graph borrowers have joined before this copy.
    pub(crate) fn publish_recovery_targets(&self) -> Result {
        self.memory.graph.publish_recovery_targets()
    }

    pub(crate) fn resync(&mut self) {
        self.configs = [None; 2];
        self.published_completions = None;
        self.memory.mark_auxiliary_dirty();
        for kick in &mut self.kicks {
            kick.clear_parent_after_recovery();
        }
    }
    pub(crate) fn matches(&self, owner: u64, context: &Arc<Context>) -> Result<bool> {
        Ok(self.owner == Some(owner)
            && Arc::ptr_eq(self.context(), context)
            && context.is_current())
    }
    /// Releases the task-stage order ([`release_task_order`]) if this pair holds a task-stage group.
    fn release_task_order_if_held(&self) {
        if self.active.iter().any(|active| packet_uses_task(&active.packet)) {
            release_task_order();
        }
    }

    /// Classification controls VM poisoning. Every failed render fence settles,
    /// while command memory remains owned until paired retirement or stop.
    pub(crate) fn quarantine(
        &mut self,
        error: Error,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result {
        // A killed guilty pair released on its proof holds no groups and only waits for its
        // detach: quarantined again (another queue of its VM failed), it could never park.
        if self.guilty_released {
            return Ok(());
        }
        self.quarantined = true;
        self.memory.mark_auxiliary_dirty();
        // Its groups end here, without their own watchdogs: none of their fragment kicks may hold
        // the task-stage order of other clients.
        self.release_task_order_if_held();
        // Successors published after recovery can still fail behind its spared
        // head. Classify the whole failing group before any fence can settle.
        if self
            .active
            .iter()
            .any(|active| !active.stamps_owed && active.packet.completion.spared())
        {
            for active in self.active.iter().filter(|active| !active.stamps_owed) {
                active.packet.completion.classify(recovery::Class::Spared);
            }
        }
        for active in self.active.iter_mut() {
            active.packet.completion.quarantine_render();
            if active.stamps_owed {
                // Already reported to its client: only its descriptor is still held.
                active.failed = true;
                continue;
            }
            if !active.failed {
                defer(Deferred::FailedOwned(
                    active.packet.completion.clone(),
                    error,
                ))?;
                active.failed = true;
                if !active.packet.completion.spared() && self.terminal.is_none() {
                    self.terminal = Some((active.packet.completion.status().clone(), error));
                }
            }
        }
        Ok(())
    }
    pub(crate) fn retire(
        &mut self,
        masks: Option<[u64; 2]>,
        _epoch: u64,
        state: u32,
        host: &mut impl Host,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result<bool> {
        self.retire_front(masks, state, None, host, defer)
    }

    pub(crate) fn retire_observed(
        &mut self,
        observed: Observed,
        state: u32,
        host: &mut impl Host,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result<bool> {
        self.retire_front(None, state, Some(observed), host, defer)
    }

    /// The M5 cold-install configuration pair was consumed exactly: its
    /// identity owner is released.
    fn retire_configuration(&mut self, host: &impl Host) -> Result<bool> {
        let Some(configuration) = self.configuration.as_ref() else {
            return Ok(false);
        };
        if !configuration.consumed(self.memory.graph.cursors()?, host.generation()) {
            return Ok(false);
        }
        self.configuration.take().ok_or(EIO)?.release();
        Ok(true)
    }

    fn retire_front(
        &mut self,
        masks: Option<[u64; 2]>,
        state: u32,
        observed: Option<Observed>,
        host: &mut impl Host,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result<bool> {
        let configuration_retired = state == 0 && self.retire_configuration(host)?;
        let retired = self.retire_front_command(masks, state, observed, host, defer)?;
        Ok(retired || configuration_retired)
    }

    fn retire_front_command(
        &mut self,
        masks: Option<[u64; 2]>,
        state: u32,
        mut observed: Option<Observed>,
        host: &mut impl Host,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result<bool> {
        if self.quarantined || state != 0 || !self.selected(masks) {
            return Ok(false);
        }
        let qids = self.qids();
        let qos = self.qos_owners();
        let pool = self.free_list.id();
        let buffer = self.buffer_id();
        // Groups that retired without their stamps keep their place and descriptor slots until
        // stamps cover them; step past leading owed entries to retire the groups behind them.
        let mut at = 0;
        let (stampless, timestamps) = loop {
            let Some(front) = self.active.get_mut(at) else {
                return Ok(false);
            };
            if !front.outer_published {
                return Ok(false);
            }
            if !Arc::ptr_eq(&front.packet.context, &self.memory.context)
                || !self.memory.owns(front.ticket.ordinal)
            {
                return Err(EIO);
            }
            if at == 0 && observed.as_ref().is_some_and(|observed| observed.ticket != front.ticket)
            {
                return Err(EIO);
            }
            if front.stamps_owed {
                if at != 0 {
                    at += 1;
                    continue;
                }
                // Already reported: only the descriptor slot waits for the stamps.
                let mut observer = Observer {
                    memory: &self.memory,
                    qids,
                    host,
                };
                let result = retirement::poll(&mut front.ticket, &mut observer);
                let ordinal = front.ticket.ordinal;
                let context_update = front.context_update;
                match result {
                    Ok(retirement::Poll::Complete(_)) => {
                        self.memory.retire(ordinal)?;
                        self.active.pop().ok_or(EIO)?;
                        self.note_retirement(ordinal, context_update);
                        return Ok(true);
                    }
                    Ok(retirement::Poll::Pending) | Ok(retirement::Poll::Retry) => {
                        at += 1;
                        continue;
                    }
                    Err(error) => {
                        self.quarantine(error, defer)?;
                        return Ok(false);
                    }
                }
            }
            let stampless = front
                .stamp_wait_since
                .is_some_and(|since| Self::stamp_wait_expired(front, since, crate::g17::now_ns()));
            let mut observer = Observer {
                memory: &self.memory,
                qids,
                host,
            };
            let result = if let Some(observed) = observed.take().filter(|_| at == 0) {
                if stampless {
                    retirement::poll_stampless(&mut front.ticket, &mut observer)
                } else {
                    retirement::poll_observed(&mut front.ticket, &mut observer, observed.snapshot)
                }
            } else if stampless {
                retirement::poll_stampless(&mut front.ticket, &mut observer)
            } else {
                retirement::poll(&mut front.ticket, &mut observer)
            };
            match result {
                Ok(retirement::Poll::Complete(timestamps)) => break (stampless, timestamps),
                Ok(retirement::Poll::Pending) if at == 0 => {
                    return self.replay_abandoned(host, defer, true);
                }
                Ok(retirement::Poll::Pending) | Ok(retirement::Poll::Retry) => return Ok(false),
                Err(error) => {
                    self.quarantine(error, defer)?;
                    return Ok(false);
                }
            }
        };
        let front = self.active.get_mut(at).ok_or(EIO)?;
        let ordinal = front.ticket.ordinal;
        let context_update = front.context_update;
        if stampless {
            retirement::note_stampless(u16::from(self.slot), ordinal);
        }
        if !front.flist_completed {
            host.complete_render(
                (!front.qos_completed).then_some(qos),
                pool,
                front.generation,
                buffer,
            )?;
            front.qos_completed = true;
            front.flist_completed = true;
        }
        crate::g17::recovery::note_retired(front.published);
        let was_sustained = crate::g17::pairs::sustained(self.heavy_run);
        self.heavy_run = crate::g17::pairs::render_heavy_run(
            self.heavy_run,
            timestamps[0],
            timestamps[3],
        );
        let now_sustained = crate::g17::pairs::sustained(self.heavy_run);
        if now_sustained != was_sustained {
            host.note_render_sustained(self.slot, now_sustained);
        }
        crate::g17::trace::complete(
            crate::g17::trace::RENDER,
            qids[1],
            ordinal as u32,
            &front.packet,
            [timestamps[0], timestamps[3]],
        );
        host.with_render_lock(|| front.packet.completion.note_render_executed());
        defer(Deferred::Retired(
            front.packet.completion.clone(),
            front.packet.check_firmware_producers().map(|()| timestamps),
        ))?;
        if stampless || at != 0 {
            // The pass record is no witness that the firmware is done with the descriptor: it
            // can still store the completion stamps through it, and a reused slot names no
            // stamp target. Keep the slot until stamps cover the group, as well as one that
            // retired behind such groups so it leaves in order.
            front.stamp_wait_since = None;
            front.stamps_owed = true;
            // Work of this pair retires: a later blame on it is collateral again.
            self.collateral_at = None;
            self.executed_generation = Some(host.generation());
            return Ok(true);
        }
        self.memory.retire(ordinal)?;
        self.active.pop().ok_or(EIO)?;
        self.note_retirement(ordinal, context_update);
        // Work of this pair retires: a later blame on it is collateral again.
        self.collateral_at = None;
        self.executed_generation = Some(host.generation());
        Ok(true)
    }

    /// An executed group of this pair retired in `generation` or later.
    pub(crate) fn executed_since(&self, generation: u64) -> bool {
        self.executed_generation.is_some_and(|executed| executed >= generation)
    }
    /// Published work of this pair is still live: in flight and not parked.
    pub(crate) fn live_unparked(&self) -> bool {
        self.replay.len() == 0 && self.active.iter().any(|active| !active.stamps_owed)
    }
    /// The oldest parked group precedes a command waiting through `through`.
    pub(crate) fn replay_through(&self, through: Option<u64>) -> bool {
        self.replay.front().is_some_and(|parked| {
            crate::g17::job::Order::contains(through, parked.packet.order.sequence)
        })
    }

    /// Owner and oldest parked sequence when this pair holds replay work.
    pub(crate) fn replay_frontier(&self) -> Option<(u64, u64)> {
        Some((self.owner?, self.replay.front()?.packet.order.sequence))
    }

    /// Every retained group was retired and unlinked by firmware without
    /// executing (job list empty, stamps cover it, no recovery, fragment end
    /// never written): after another VM's recovery the firmware drops an
    /// innocent pair's queued groups this way (seen on 25G83 and 26A428).
    /// Nothing of them reached their attachments, so the same commands are
    /// published again, in order, instead of failing their owners. Only the
    /// whole set is replayed; a replayed prefix would run after a live
    /// successor. `grace` asks for the strict witness twice ABANDON_GRACE_NS
    /// apart (worker polling); the render timeout, long after publication,
    /// takes it once as its retirement does. A single sample can still
    /// straddle a firmware update of the fragment end record; the cost is
    /// that a group which did execute runs a second time (blending twice).
    fn replay_abandoned(
        &mut self,
        host: &mut impl Host,
        defer: &mut impl FnMut(Deferred) -> Result,
        grace: bool,
    ) -> Result<bool> {
        use retirement::Memory;
        if self.quarantined
            || self.active.front().is_none_or(|front| front.stamps_owed)
            || self.replay.len() != 0
        {
            return Ok(false);
        }
        if let Some(progressed) = self.settle_interrupted_front(host, defer, grace)? {
            return Ok(progressed);
        }
        use crate::g17::replay::{self, Decision, Group};
        let qids = self.qids();
        let memory = &self.memory;
        let mut failure = None;
        let groups = self.active.iter().map(|active| {
            let innocent =
                active.outer_published && !active.failed && !active.packet.completion.guilty();
            let blamed = active.packet.completion.blamed();
            let exhausted =
                active.packet.completion.replay_count() >= crate::g17::completion::MAX_REPLAYS;
            // decide() stops at the first group that is still live, an error included.
            let (abandoned, ran, lost) = if innocent && !blamed {
                (|| -> Result<(bool, bool, bool)> {
                    let mut observer = Observer {
                        memory,
                        qids,
                        host: &mut *host,
                    };
                    core::sync::atomic::fence(core::sync::atomic::Ordering::Acquire);
                    let snapshot = observer.snapshot(active.ticket.ordinal)?;
                    let stamps = observer.stamps()?;
                    let (_, state) = observer.host.epoch()?;
                    // A torn sample is no proof; a later poll or the timeout looks again.
                    let witness = |executed| {
                        matches!(
                            retirement::abandoned(
                                &active.ticket,
                                snapshot,
                                stamps,
                                state,
                                executed
                            ),
                            Ok(true)
                        )
                    };
                    let unexecuted = witness(false);
                    // Interrupted work is run again only if it never started, and work that
                    // another queue waited on never: the wait ended when firmware retired it.
                    let lost = (active.packet.completion.interrupted() && !snapshot.untouched())
                        || active.packet.completion.has_firmware_consumer();
                    Ok((
                        unexecuted && !lost,
                        !unexecuted && witness(true),
                        unexecuted && lost,
                    ))
                })()
                .unwrap_or_else(|error: Error| {
                    failure = Some(error);
                    (false, false, false)
                })
            } else {
                (false, false, false)
            };
            Group {
                innocent,
                blamed,
                abandoned,
                exhausted,
                ran,
                lost,
            }
        });
        let decision = replay::decide(groups);
        if let Some(error) = failure {
            return Err(error);
        }
        let now = crate::g17::now_ns();
        let front = self.active.front_mut().ok_or(EIO)?;
        match decision {
            Decision::Refuse => return Ok(false),
            Decision::Wait => {
                front.abandoned_since = None;
                return Ok(false);
            }
            Decision::Replay | Decision::Fail => {}
        }
        if grace {
            let Some(since) = front.abandoned_since else {
                front.abandoned_since = Some(now);
                return Ok(false);
            };
            if now.saturating_sub(since) < ABANDON_GRACE_NS {
                return Ok(false);
            }
        }
        // The firmware dropped these groups: their fragment kicks may not complete as published.
        self.release_task_order_if_held();
        if decision == Decision::Fail {
            return self.fail_dropped(host, defer);
        }
        // decide() lets only the front be exhausted. An exhausted front fails, and its
        // successors, which consume its output, fail with it rather than run without it.
        let mut failing = self.active.front().is_some_and(|front| {
            front.packet.completion.replay_count() >= crate::g17::completion::MAX_REPLAYS
        });
        if failing {
            pr_warn!(
                "G17: render slot {}: {} groups retired without execution; replay limit reached, failing them\n",
                self.slot,
                self.active.len()
            );
        } else if !grace || crate::debug::debug_enabled(crate::debug::DebugFlags::VerboseFaults) {
            pr_warn!(
                "G17: render slot {}: {} groups retired without execution; replaying\n",
                self.slot,
                self.active.len()
            );
        }
        let qos = self.qos_owners();
        let buffer = self.buffer_id();
        let pool = self.free_list.id();
        // Every group parked below shares this expiry (an early return keeps it).
        self.replay_since = Some(now);
        while let Some(front) = self.active.front_mut() {
            if !front.flist_completed {
                host.complete_render(
                    (!front.qos_completed).then_some(qos),
                    pool,
                    front.generation,
                    buffer,
                )?;
                front.flist_completed = true;
                front.qos_completed = true;
            }
            let ordinal = front.ticket.ordinal;
            let packet = front.packet.clone();
            failing = failing || !packet.completion.begin_replay();
            if failing {
                // decide() replays only innocent groups that never ran: like `fail_dropped`,
                // they fail without poisoning their VM. Restarts other VMs caused dropped them.
                packet.completion.classify(recovery::Class::Spared);
                defer(Deferred::Retired(packet.completion.clone(), Err(ENODATA)))?;
                self.memory.retire(ordinal)?;
                self.active.pop().ok_or(EIO)?;
                continue;
            }
            let parked = ParkedReplay::new(packet.clone());
            self.memory.retire(ordinal)?;
            self.active.pop().ok_or(EIO)?;
            host.with_render_lock(|| packet.reset_publication_for_replay());
            self.published_completions = None;
            self.replay.push(parked).map_err(|_| EIO)?;
        }
        Ok(true)
    }

    /// Firmware retired every group of the pair after a restart, but some were dropped
    /// unexecuted and cannot run again in order (see `replay::decide`). Every group fails now,
    /// the ones that ran too: they consumed output the dropped ones never wrote. The work is
    /// innocent, so it fails without poisoning its VM: its fences carry ENODATA, which stays out
    /// of the VM status, instead of waiting for the render timeout to fail it with ETIMEDOUT.
    fn fail_dropped(
        &mut self,
        host: &mut impl Host,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result<bool> {
        pr_warn!(
            "G17: render slot {}: a GPU recovery dropped groups that cannot run again in order; failing {} groups\n",
            self.slot,
            self.active.len()
        );
        let qos = self.qos_owners();
        let buffer = self.buffer_id();
        let pool = self.free_list.id();
        while let Some(front) = self.active.front_mut() {
            if !front.flist_completed {
                host.complete_render(
                    (!front.qos_completed).then_some(qos),
                    pool,
                    front.generation,
                    buffer,
                )?;
                front.flist_completed = true;
                front.qos_completed = true;
            }
            let ordinal = front.ticket.ordinal;
            let completion = front.packet.completion.clone();
            completion.classify(recovery::Class::Spared);
            defer(Deferred::Retired(completion, Err(ENODATA)))?;
            self.memory.retire(ordinal)?;
            self.active.pop().ok_or(EIO)?;
        }
        Ok(true)
    }

    /// A front group a restart interrupted after its tiler started, which firmware
    /// then retired without writing its fragment end, may have run partly. It is
    /// not replayed (blending or storage writes could apply twice) and fails now
    /// instead of waiting out the render timeout: its fence carries ECANCELED, and
    /// only a guilty VM is poisoned. Returns None when the front is not such a
    /// group.
    fn settle_interrupted_front(
        &mut self,
        host: &mut impl Host,
        defer: &mut impl FnMut(Deferred) -> Result,
        grace: bool,
    ) -> Result<Option<bool>> {
        use retirement::Memory;
        let qids = self.qids();
        let Some(front) = self.active.front() else {
            return Ok(None);
        };
        if !front.outer_published || front.failed || !front.packet.completion.interrupted() {
            return Ok(None);
        }
        let ordinal = front.ticket.ordinal;
        let ticket = front.ticket;
        let mut observer = Observer {
            memory: &self.memory,
            qids,
            host: &mut *host,
        };
        core::sync::atomic::fence(core::sync::atomic::Ordering::Acquire);
        let snapshot = observer.snapshot(ordinal)?;
        let stamps = observer.stamps()?;
        let (_, state) = observer.host.epoch()?;
        if snapshot.untouched()
            || !matches!(
                retirement::abandoned(&ticket, snapshot, stamps, state, false),
                Ok(true)
            )
        {
            return Ok(None);
        }
        let now = crate::g17::now_ns();
        let front = self.active.front_mut().ok_or(EIO)?;
        if grace {
            let Some(since) = front.abandoned_since else {
                front.abandoned_since = Some(now);
                return Ok(Some(false));
            };
            if now.saturating_sub(since) < ABANDON_GRACE_NS {
                return Ok(Some(false));
            }
        }
        if !front.flist_completed {
            let qos = self.qos_owners();
            let buffer = self.buffer_id();
            let pool = self.free_list.id();
            let front = self.active.front_mut().ok_or(EIO)?;
            host.complete_render(
                (!front.qos_completed).then_some(qos),
                pool,
                front.generation,
                buffer,
            )?;
            front.flist_completed = true;
            front.qos_completed = true;
        }
        pr_warn!(
            "G17: render slot {}: group {} was interrupted by a GPU recovery after it started; failing it\n",
            self.slot,
            ordinal
        );
        let packet = self.active.front().ok_or(EIO)?.packet.clone();
        defer(Deferred::Retired(packet.completion.clone(), Err(ECANCELED)))?;
        self.memory.retire(ordinal)?;
        self.active.pop().ok_or(EIO)?;
        Ok(Some(true))
    }

    /// The pending replay cannot proceed (closed owner, cancellation or a
    /// publication refusal). Its successors cannot run without it and fail with
    /// it. ECANCELED leaves the VM usable; any other error is the ordinary
    /// device-loss outcome the replay tried to avoid.
    pub(crate) fn fail_replay(
        &mut self,
        error: Error,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result {
        self.replay_since = None;
        // A descriptor prepared for the front and never published goes with it, or the pair
        // would take no work again.
        if let Some(front) = self.replay.front().map(|parked| parked.packet.clone()) {
            if self
                .prepared
                .as_ref()
                .is_some_and(|prepared| Arc::ptr_eq(&prepared.packet, &front))
            {
                self.discard_prepared(&front)?;
            }
        }
        while let Some(parked) = self.replay.pop() {
            if error == ENODATA && !parked.packet.completion.guilty() {
                parked.packet.completion.classify(recovery::Class::Spared);
            }
            defer(Deferred::Retired(parked.packet.completion.clone(), Err(error)))?;
        }
        Ok(())
    }

    /// The parked groups did not publish within the replay bound
    /// ([`crate::g17::timeout::background_stalled`], 10 s after they were parked). They are
    /// groups a restart dropped before they ran, which `replay::decide` parks only for innocent
    /// VMs: like `fail_dropped`'s, they fail with ENODATA without poisoning their VM, instead of
    /// the replay pass failing the whole device.
    pub(crate) fn fail_stalled_replay(
        &mut self,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result {
        pr_warn!(
            "G17: render slot {}: replay of {} parked groups stalled; failing them\n",
            self.slot,
            self.replay.len()
        );
        for parked in self.replay.iter() {
            if !parked.packet.completion.guilty() {
                parked.packet.completion.classify(recovery::Class::Spared);
            }
        }
        self.fail_replay(ENODATA, defer)
    }

    /// A closed preparation epoch invalidates only this unpublished descriptor.
    /// Its completion remains available for a retry under the next epoch.
    pub(crate) fn discard_prepared(&mut self, packet: &Arc<Packet>) -> Result {
        let Some(prepared) = self.prepared.as_ref() else {
            return Ok(());
        };
        if !Arc::ptr_eq(&prepared.packet, packet) {
            return Err(EBUSY);
        }
        self.memory.mark_generation_auxiliary_dirty(prepared.ordinal);
        self.memory.retire(prepared.ordinal)?;
        self.prepared = None;
        Ok(())
    }
}

impl Pair {
    /// Call before and again after servicing firmware events. FList completion
    /// counters are full-width, including beyond the low-word wrap boundary.
    pub(crate) fn firmware_drained(&self, host: &impl Host) -> Result<bool> {
        if self.prepared.is_some() || self.active.iter().any(|a| !a.outer_published) {
            return Ok(false);
        }
        let counters = self.free_list.counters()?;
        let stamps = host.stamps(self.qids())?;
        let (generation, state) = host.epoch()?;
        Ok(retirement::drained(self.ordinal, stamps, counters, state)
            || (state == 0 && self.executed_unstamped() && self.context_killed())
            || self.guilty_killed(generation, state))
    }

    /// The pair's groups of a guilty context may go although they never retired: the firmware
    /// finished the context's kill, and a GPU restart it raised after that has completed
    /// (`state` 0). The kill unlinks the context's work list, but a group that was running at
    /// the kill keeps running until a restart drops it, and only then is none of its memory
    /// reachable. The pair itself, its ring and the context's work list stay held until the
    /// context's scheduler release is consumed (detach, `release_killed_slots`).
    fn guilty_killed(&self, generation: u64, state: u32) -> bool {
        guilty_kill_done(self.guilty_unretired(), state, || {
            self.memory.context.restarted_since_kill(self.context_killed(), generation)
        })
    }

    /// The firmware acknowledged a kill of this pair's context (scheduler page): it no longer
    /// walks that context's work list, so the commands it never unlinked can be released.
    fn context_killed(&self) -> bool {
        crate::g17::queue::compute::exit::State::read(&self.memory.context)
            .is_ok_and(|state| state.killed != 0)
    }

    /// The pair's context may be killed although its commands were not retired: they all ran
    /// (`executed_unstamped`), so the kill leaves nothing queued for the firmware to run.
    /// Its memory stays until the kill is acknowledged.
    pub(crate) fn executed_for_kill(&self, context: &Arc<Context>) -> bool {
        Arc::ptr_eq(context, &self.memory.context) && self.executed_unstamped()
    }

    /// A kill of the pair's context releases it with work that never retired: its commands all
    /// ran unstamped (`executed_unstamped`), or a recovery found its VM guilty
    /// (`guilty_unretired`). Its memory stays until the kill is done (`firmware_drained`).
    pub(crate) fn releasable_by_kill(&self, context: &Arc<Context>) -> bool {
        self.executed_for_kill(context) || self.guilty_for_kill(context)
    }

    /// The pair's context may be killed although its queued groups did not run: a recovery
    /// found its VM guilty (`guilty_unretired`).
    pub(crate) fn guilty_for_kill(&self, context: &Arc<Context>) -> bool {
        Arc::ptr_eq(context, &self.memory.context) && self.guilty_unretired()
    }

    /// The pair's VM failed as its own and the pair is quarantined. Its status records the
    /// failure, so every later submission and publication of it is refused: a GPU recovery found
    /// it guilty, or the host watchdog failed its command. A bystander a recovery spared, or blamed
    /// only collaterally, keeps a clear status (`Completion::poisons`). Not on M5.
    pub(crate) fn failed_vm(&self) -> bool {
        !self.memory.graph.is_m5() && self.quarantined && self.memory.context.status().get() != 0
    }

    /// A closed owner's quarantined pair holding published work of a VM that a GPU recovery
    /// found guilty. Its started group hangs the GPU again after every restart, with its queued
    /// groups behind it, so its work never retires like other work: on 25G83 the host cannot
    /// take published groups back, and only a kill of the context unlinks them. Left alone,
    /// the restarts reach the storm limit and every client loses the device (11-19 19:12 UTC).
    ///
    /// It counts as soon as its owner closed, also when the kernel closed the queue on its
    /// client's behalf (`Firmware::close_failed_owners`). The restart that failed the VM
    /// cancels only the commands it lists: the firmware resumes the rest of the VM's queued
    /// work and runs it until something stops it (12-12 15:39 UTC: a dead process's compute
    /// for 71 s, starving other clients). Waiting for a later restart left that to any
    /// restart, and published the kill microseconds after that restart resumed, with the
    /// context's work still running and linked (the firmware crashed at PC 0x18d5c right after
    /// acknowledging it). Groups the kill unlinks before they ran are released only after a
    /// restart that follows the kill (`guilty_killed`), as those of every killed guilty pair:
    /// the pair, its memory and its context stay held until then, or until the firmware stops.
    /// Not on M5, which takes published work back through its recovery target.
    ///
    /// A VM that failed as its own without a recovery (the host watchdog failed its command,
    /// and no restart blamed it) counts as soon as its owner closed: no restart comes to free its
    /// work, and the kill is the only thing that takes it off the GPU. See [`kill_unretired`].
    fn guilty_unretired(&self) -> bool {
        let status = self.memory.context.status();
        kill_unretired(
            !self.memory.graph.is_m5()
                && self.quarantined
                && self.owner.is_none()
                && self.prepared.is_none()
                && self.active.len() != 0
                && self.active.iter().all(|active| active.outer_published),
            status.recovery_guilty(),
            status.get() != 0,
        )
    }

    /// Every command of this quarantined pair ran, its ring entries were consumed and its
    /// free-list blocks returned, yet the firmware never stores the stamp of the last one.
    /// On Neo this is the render work of a context whose compute command failed: it runs
    /// about a second after the failure, but its stamp never arrives and it stays linked in
    /// the firmware's job list, so neither the stamp proof nor the abandoned-group proof
    /// ever holds and the pair would stay quarantined, keeping its context, until the
    /// processors stop.
    ///
    /// A closed owner's pair that holds only groups whose stamps are owed counts too: they
    /// ran and were reported, and only the stamps they never got hold their descriptors.
    fn executed_unstamped(&self) -> bool {
        (self.quarantined || self.holds_only_owed_stamps())
            // Only for a closed owner: a live owner would go on publishing into a context
            // whose work list still links the unstamped node.
            && self.owner.is_none()
            && self.prepared.is_none()
            && self.active.len() != 0
            && self.free_list.counters().is_ok_and(|counters| counters[0] == counters[1])
            && self.active.iter().all(|active| {
                active.outer_published
                    && observation::snapshot(&self.memory, active.ticket.ordinal)
                        .is_ok_and(retirement::Snapshot::executed_and_consumed)
            })
    }

    /// Account one witnessed tracker, preserving all completion ownership.
    /// The caller services its pending FList release before accounting another
    /// tracker and invokes release_witnessed only after that control stage.
    pub(crate) fn account_drained(&mut self, host: &mut impl Host) -> Result<bool> {
        use retirement::Memory;
        if !self.firmware_drained(host)? {
            return Ok(false);
        }
        let qids = self.qids();
        let qos = self.qos_owners();
        let buffer = self.buffer_id();
        // Commands the firmware never unlinked are released only after it acknowledged the
        // kill of their context, on every path (see `firmware_drained`).
        let unstamped = self.executed_unstamped();
        let (generation, state) = host.epoch()?;
        let killed = (unstamped && self.context_killed()) || self.guilty_killed(generation, state);
        let Some(active) = self.active.iter_mut().find(|a| !a.flist_completed) else {
            return Ok(false);
        };
        let mut observer = Observer {
            memory: &self.memory,
            qids,
            host,
        };
        let result = match retirement::poll(&mut active.ticket, &mut observer)? {
            retirement::Poll::Complete(ticks) => Ok(ticks),
            // Its commands ran without a stamp (see `executed_unstamped`), or its guilty context
            // was killed (`guilty_killed`): they already failed with the quarantine, and the
            // client sees them cancelled.
            retirement::Poll::Pending | retirement::Poll::Retry if killed => {
                crate::g17::trace::teardown(2, u64::from(self.slot), active.ticket.ordinal, 0);
                Err(ECANCELED)
            }
            retirement::Poll::Pending | retirement::Poll::Retry => {
                core::sync::atomic::fence(core::sync::atomic::Ordering::Acquire);
                let snapshot = observer.snapshot(active.ticket.ordinal)?;
                let stamps = observer.stamps()?;
                let (_, state) = observer.host.epoch()?;
                if !retirement::abandoned(&active.ticket, snapshot, stamps, state, true)? {
                    return Ok(false);
                }
                Err(EIO)
            }
        };
        let ordinal = active.ticket.ordinal;
        let context_update = result.is_ok() && active.context_update;
        self.note_retirement(ordinal, context_update);
        let active = self
            .active
            .iter_mut()
            .find(|active| active.ticket.ordinal == ordinal)
            .ok_or(EIO)?;
        host.complete_render(
            (!active.qos_completed).then_some(qos),
            self.free_list.id(),
            active.generation,
            buffer,
        )?;
        active.qos_completed = true;
        active.flist_completed = true;
        active.drained_result = Some(result);
        Ok(true)
    }

    /// Fresh proof after asynchronous control publication is the ownership
    /// boundary. A refused deferred item leaves the precise owner available.
    /// Returns whether the proof held and released every group of the pair.
    pub(crate) fn release_witnessed(
        &mut self,
        host: &impl Host,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result<bool> {
        if self.active.iter().any(|a| !a.flist_completed) || !self.firmware_drained(host)? {
            return Ok(false);
        }
        let (generation, state) = host.epoch()?;
        let guilty = self.guilty_killed(generation, state);
        if guilty {
            pr_warn!("G17: render slot {}: {} groups of a killed guilty context released after a later restart (gen {})\n",
                self.slot, self.active.len(), generation);
        }
        while let Some(active) = self.active.front() {
            // A group retired on its pass record was reported then (`stamps_owed`): the pair-wide
            // proof above covers its stamps too (or the kill of its context), so only its
            // descriptor is released. It has no drained result of its own.
            let owed = active.stamps_owed;
            let ordinal = active.ticket.ordinal;
            let context_update = active.context_update;
            if !owed {
                let result = active.drained_result.ok_or(EIO)?;
                defer(Deferred::Drained(active.packet.completion.clone(), result))?;
            }
            self.memory.retire(ordinal)?;
            self.active.pop().ok_or(EIO)?;
            if owed {
                self.note_retirement(ordinal, context_update);
            }
        }
        self.quarantined = false;
        self.guilty_released |= guilty;
        self.drain_failures = 0;
        self.drain_retry_at = 0;
        self.resync();
        Ok(true)
    }

    /// While the firmware is halted for a restart: a finished kill of this pair's context
    /// counts as seen done at `generation`, the one before that restart, at the latest.
    pub(crate) fn note_kill_sighting(&self, generation: u64) {
        let context = &self.memory.context;
        if context.kill_published() {
            context.restarted_since_kill(self.context_killed(), generation);
        }
    }

    /// See the `guilty_released` field.
    pub(crate) fn guilty_released(&self) -> bool {
        self.guilty_released
    }

    /// The registry first polls the completed prefix through this exact Arc.
    /// With successors, source policy quarantines every remaining group. A
    /// single unexecuted group may use the strict ownership witness instead.
    pub(crate) fn fail_after_observation(
        &mut self,
        packet: &Arc<Packet>,
        error: Error,
        host: &mut impl Host,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result<bool> {
        use retirement::Memory;
        if !self
            .active
            .iter()
            .any(|a| !a.stamps_owed && Arc::ptr_eq(&a.packet, packet))
        {
            return Ok(false);
        }
        self.release_task_order_if_held();
        // Groups the firmware dropped unexecuted are published again, with their successors.
        if self.replay_abandoned(host, defer, false)? {
            return Ok(true);
        }
        // Fallback when a live or exhausted group prevents an ordered replay: a spared front group
        // the firmware retired without executing during another VM's recovery is retired on its
        // own even with successors queued, so the pair is not quarantined into a sticky EIO. It
        // fails with ECANCELED, which spared work never reports as device loss; consecutive
        // abandoned spared successors are retired the same way.
        let front_spared = self
            .active
            .front()
            .is_some_and(|a| Arc::ptr_eq(&a.packet, packet) && a.packet.completion.spared());
        if !self.quarantined && (self.active.len() == 1 || front_spared) {
            let mut retired = false;
            while let Some(active) = self.active.front() {
                let spared = active.packet.completion.spared();
                if retired && !spared {
                    break;
                }
                let mut observer = Observer {
                    memory: &self.memory,
                    qids: self.qids(),
                    host,
                };
                core::sync::atomic::fence(core::sync::atomic::Ordering::Acquire);
                let snapshot = observer.snapshot(active.ticket.ordinal)?;
                let stamps = observer.stamps()?;
                let (_, state) = observer.host.epoch()?;
                // A torn sample is no proof, as in replay_abandoned(): the group stays retained
                // (quarantined with the pair if nothing was retired) instead of the error
                // stopping the runtime for every client.
                if !active.outer_published
                    || !matches!(
                        retirement::abandoned(&active.ticket, snapshot, stamps, state, false),
                        Ok(true)
                    )
                {
                    break;
                }
                let qos = self.qos_owners();
                let buffer = self.buffer_id();
                let left = self.active.len() - 1;
                let active = self.active.front_mut().ok_or(EIO)?;
                if !active.flist_completed {
                    host.complete_render(
                        (!active.qos_completed).then_some(qos),
                        self.free_list.id(),
                        active.generation,
                        buffer,
                    )?;
                    active.flist_completed = true;
                    active.qos_completed = true;
                }
                if !active.failed && !spared {
                    active.packet.completion.status().record(EIO);
                    if self.terminal.is_none() {
                        self.terminal = Some((active.packet.completion.status().clone(), error));
                    }
                }
                pr_warn!(
                    "G17: render retired unexecuted after a recovery (ordinal {}, {} groups left)\n",
                    active.ticket.ordinal,
                    left
                );
                defer(Deferred::Retired(
                    active.packet.completion.clone(),
                    Err(if spared { ECANCELED } else { EIO }),
                ))?;
                let ordinal = active.ticket.ordinal;
                self.memory.retire(ordinal)?;
                self.active.pop().ok_or(EIO)?;
                retired = true;
                if !spared {
                    break;
                }
            }
            if retired {
                return Ok(true);
            }
        }
        self.quarantine(error, defer)?;
        Ok(true)
    }

    /// Both processors have stopped before the caller reaches this method.
    /// VM ownership settles before quarantined admission is rehabilitated.
    pub(crate) fn stopped(&mut self, defer: &mut impl FnMut(Deferred) -> Result) -> Result {
        if let Some(configuration) = self.configuration.take() {
            configuration.release();
        }
        if let Some(prepared) = self.prepared.as_ref() {
            defer(Deferred::Unpublished(
                prepared.packet.completion.clone(),
                EIO,
            ))?;
            self.memory.retire(prepared.ordinal)?;
            self.prepared = None;
        }
        while let Some(active) = self.active.front() {
            defer(Deferred::Drained(
                active.packet.completion.clone(),
                Err(EIO),
            ))?;
            let ordinal = active.ticket.ordinal;
            self.memory.retire(ordinal)?;
            self.active.pop().ok_or(EIO)?;
        }
        self.replay_since = None;
        while let Some(parked) = self.replay.pop() {
            defer(Deferred::Drained(parked.packet.completion.clone(), Err(EIO)))?;
        }
        if let Some(previous) = self.previous.as_mut() {
            previous.ready = true;
        }
        Ok(())
    }
}

impl Pair {
    /// Commit a cold graph only after the registry revalidates its preparation
    /// lease. The original PB row is restored on every later failure.
    pub(crate) fn finish_install(
        &mut self,
        alloc: &Allocator<'_>,
        descriptors: &crate::g17::object::KernelObject,
    ) -> Result {
        install_memory(
            alloc,
            descriptors,
            self.slot,
            &mut self.memory,
            &mut self.pending_aliases,
            &mut self.kick_aliases,
            &mut self.client_kicks,
        )
    }
}

/// Installs a graph's memory. The new kick ring views in `kick_aliases` go to `views`, the
/// pair's views in the graph's VM ([`Pair::client_kicks`]).
fn install_memory(
    alloc: &Allocator<'_>,
    descriptors: &crate::g17::object::KernelObject,
    slot: u8,
    memory: &mut memory::Memory,
    pending_aliases: &mut Option<KVec<mmu::KernelMapping>>,
    kick_aliases: &mut Option<[Option<mmu::KernelMapping>; 2]>,
    views: &mut [Option<mmu::KernelMapping>; 2],
) -> Result {
    use core::sync::atomic::{fence, Ordering};
    if pending_aliases.is_none() && kick_aliases.is_none() {
        return Ok(());
    }
    if !memory.context.is_current() || kick_aliases.is_none() {
        return Err(EIO);
    }
    let aliases = memory.take_persistent(pending_aliases.as_mut().ok_or(EIO)?)?;
    let context = memory.context.clone();
    let vm = context.vm();
    let pool_id = u64::from(memory.lifecycle[0].predecessor);
    let mut staged: Option<[u32; 4]> = None;
    let offset = usize::from(memory.manager.buffer_id()) * 16;
    let result: Result = (|| {
        vm.install_render_pool_mappings(slot, pool_id, memory.manager.blocks(), aliases)?;
        memory.installed_pool = Some(slot);
        alloc.uat.flush_vm_contexts(vm)?;
        let words = [
            descriptors.word(offset)?,
            descriptors.word(offset + 4)?,
            descriptors.word(offset + 8)?,
            descriptors.word(offset + 12)?,
        ];
        let previous = words.map(|word| word.load(Ordering::Relaxed));
        let pages = memory.manager.page_count()?;
        let next = crate::g17::fw::buffer::reload_descriptor(
            previous,
            memory.manager.page_list_va(),
            pages,
        );
        for (word, value) in words.into_iter().zip(next) {
            word.store(value, Ordering::Relaxed);
        }
        fence(Ordering::SeqCst);
        staged = Some(previous);
        for (view, alias) in views.iter_mut().zip(kick_aliases.take().ok_or(EIO)?) {
            if alias.is_some() {
                *view = alias;
            }
        }
        Ok(())
    })();
    if let Err(error) = result {
        if error == ENOENT {
            context.status().record(error);
        }
        if let Some(previous) = staged {
            for (index, value) in previous.into_iter().enumerate() {
                descriptors
                    .word(offset + index * 4)?
                    .store(value, Ordering::Relaxed);
            }
            fence(Ordering::SeqCst);
        }
        vm.clear_render_pool_mappings_if_owner(slot, pool_id);
        memory.installed_pool = None;
        return Err(error);
    }
    *pending_aliases = None;
    Ok(())
}

/// A binding prepared while the registry exclusively lends the idle pair.
/// Its frontier prevents a stale off-lock result from replacing another owner.
pub(crate) struct PreparedBinding {
    pool_pin: Option<crate::g17::freelist::PoolPin>,
    previous_context: Arc<Context>,
    previous_owner: Option<u64>,
    ordinal: u64,
    owner: u64,
    context: Arc<Context>,
    pool: Arc<RenderPool>,
    memory: Option<KBox<memory::Memory>>,
    aliases: Option<KVec<mmu::KernelMapping>>,
    kicks: Option<[Option<mmu::KernelMapping>; 2]>,
    initial_packet: u64,
}

impl PreparedBinding {
    /// The rebind failed before [`Pair::bind_owner`] handed anything to the firmware: a
    /// graph built for another context is unmapped at once when dropped
    /// (`memory::Memory::withdraw_exposure`). A same-context rebind keeps the installed graph
    /// and carries none.
    pub(crate) fn withdraw_exposure(&self) {
        if let Some(memory) = self.memory.as_ref() {
            memory.withdraw_exposure();
        }
    }
}

/// The registry retains displaced backing until this exact context's release
/// is acknowledged. A warm binding retains the old context without its graph.
pub(crate) struct RetiredBinding {
    /// Views of the kick rings in `context`'s VM that a pair parked after the VM's client
    /// closed it gave up (`Pair::park`). Only held: declared first, they drop before the
    /// memory and the context below.
    _client_kicks: [Option<mmu::KernelMapping>; 2],
    memory: Option<KBox<memory::Memory>>,
    context: Arc<Context>,
    pool: Arc<RenderPool>,
    buffer_id: u8,
    publication: Option<u64>,
    ready: bool,
    /// An M5 same-context pool rebind: the old pool stays until firmware
    /// acknowledged its release.
    wait_for_pool_release: bool,
}
impl RetiredBinding {
    pub(crate) fn wait_for_pool_release(&self) -> bool {
        self.wait_for_pool_release
    }
    pub(crate) fn context(&self) -> &Arc<Context> {
        &self.context
    }
    pub(crate) fn pool(&self) -> &Arc<RenderPool> {
        &self.pool
    }
    pub(crate) fn buffer_id(&self) -> Option<u8> {
        self.memory.as_ref().map(|_| self.buffer_id)
    }
}

impl Pair {
    fn note_retirement(&mut self, ordinal: u64, context_update: bool) {
        if !context_update {
            return;
        }
        self.context_update = false;
        self.identity_update = false;
        if let Some(previous) = self.previous.as_mut() {
            if previous
                .publication
                .is_some_and(|published| published <= ordinal)
            {
                previous.ready = true;
            }
        }
    }
    pub(crate) fn graph_started(&self) -> bool {
        self.graph_started
    }
    pub(crate) fn forget_registration(&mut self) {
        self.registered = None;
    }

    /// The scheduler page these queues last ran a command for, when the next
    /// publication for `context` changes the queues' owner.
    /// The steady state in which a command may publish without the device
    /// mutex: the graph is installed and registered at `priority`, it last ran
    /// `context`'s scheduler, and nothing is replayed, settled, aliased or
    /// switched on it.
    pub(crate) fn direct_ready(&self, context: &Context, priority: u8) -> bool {
        self.graph_started
            && self.installed == [true; 2]
            && self.registered == Some(priority)
            && priority < 8
            && self.outer_started & (1u8 << priority) != 0
            && self.executed == context.scheduler_va()
            && self.switch.is_none()
            && self.owner.is_some()
            && !self.quarantined
            && self.terminal.is_none()
            && self.pending_aliases.is_none()
            && self.kick_aliases.is_none()
            && self.prepared.is_none()
            && self.replay.len() == 0
            && self.displaced.is_none()
            && self.active.room()
    }
    /// The render prefix of `packet` on this pair, as the registry collects it
    /// for an owner whose only pair this is.
    pub(crate) fn own_dependencies(
        &self,
        owner: u64,
        packet: &Arc<Packet>,
    ) -> Result<RenderDependencies> {
        let mut dependencies = RenderDependencies::EMPTY;
        let mut frontier = crate::g17::dependency::Frontier::new();
        self.collect_dependencies(
            owner,
            packet.completion.status(),
            packet.order.wait_through[0],
            &mut frontier,
            false,
        )?;
        for dependency in frontier.as_slice() {
            *dependencies
                .render
                .get_mut(dependencies.render_count)
                .ok_or(EOVERFLOW)? = *dependency;
            dependencies.render_count += 1;
        }
        let staged =
            matches!(&packet.command, Validated::Render { pass, .. } if pass.stage_prefixes);
        if staged {
            let mut render_tiling = crate::g17::dependency::Frontier::new();
            self.collect_dependencies(
                owner,
                packet.completion.status(),
                packet.order.tiling_wait_through[0],
                &mut render_tiling,
                false,
            )?;
            for dependency in render_tiling.as_slice() {
                *dependencies
                    .render_tiling
                    .get_mut(dependencies.render_tiling_count)
                    .ok_or(EOVERFLOW)? = *dependency;
                dependencies.render_tiling_count += 1;
            }
        }
        if staged
            || (dependencies.render_count != 0
                && matches!(
                    &packet.command,
                    Validated::Render { pass, .. } if pass.fragment_barriers
                ))
        {
            let mut tiling = crate::g17::dependency::Frontier::new();
            self.collect_tiling_dependencies(
                owner,
                packet.completion.status(),
                packet.order.wait_through[0],
                &mut tiling,
            )?;
            for dependency in tiling.as_slice() {
                *dependencies
                    .tiling
                    .get_mut(dependencies.tiling_count)
                    .ok_or(EOVERFLOW)? = *dependency;
                dependencies.tiling_count += 1;
            }
        }
        Ok(dependencies)
    }
    pub(crate) fn owner_switch_from(&self, context: &Context) -> Option<u64> {
        (self.executed != 0 && self.executed != context.scheduler_va()).then_some(self.executed)
    }
    /// The previous scheduler page of an owner change whose first command has
    /// not left the pair yet.
    pub(crate) fn switch_in_flight(&self) -> Option<u64> {
        let (from, first) = self.switch?;
        (self.replay.len() != 0
            || self
                .active
                .iter()
                .any(|active| active.ticket.ordinal == first))
        .then_some(from)
    }
    pub(crate) fn take_retired_binding(&mut self) -> Option<RetiredBinding> {
        if self.displaced.is_some() {
            return self.displaced.take();
        }
        if self.previous.as_ref().is_some_and(|p| p.ready) {
            self.previous.take()
        } else {
            None
        }
    }
    pub(crate) fn idle_for_context(&self, context: &Arc<Context>) -> Result<bool> {
        if !Arc::ptr_eq(context, self.context()) {
            return Ok(true);
        }
        if self.prepared.is_some() || self.in_flight() || self.quarantined {
            return Ok(false);
        }
        if self.ordinal == 0 {
            return Ok(true);
        }
        core::sync::atomic::fence(core::sync::atomic::Ordering::Acquire);
        Ok(self
            .memory
            .graph
            .cursors()?
            .into_iter()
            .all(|c| c.done == c.read && c.read == c.write))
    }
    /// Idle, drained, and free of pending retirement or channel errors so a
    /// live owner's sibling can be detached or a closed owner's pair reused.
    pub(crate) fn detachable(&self) -> Result<bool> {
        let previous_ready = self
            .previous
            .as_ref()
            .is_none_or(|p| p.memory.is_none() && self.context_update && !p.ready);
        Ok(!self.channel_error
            && self.displaced.is_none()
            && previous_ready
            && self.no_source_readers()
            && self.idle_for_context(self.context())?)
    }
    /// No consumer kick of another queue may still name a fragment kick of this pair.
    pub(crate) fn no_source_readers(&self) -> bool {
        !self.source_hint.has_readers(&self.source_readers)
    }
    /// Number of active renders of `source` (in `status`'s VM) whose fragment kicks this pair
    /// published in `epoch` and still holds.
    pub(crate) fn count_input_sources(
        &self,
        source: &Arc<crate::g17::fence::Submission>,
        status: &Arc<VmStatus>,
        epoch: u64,
    ) -> usize {
        if self.quarantined || self.replay.len() != 0 {
            return 0;
        }
        self.active
            .iter()
            .filter(|active| {
                !active.stamps_owed
                    && active.epoch == epoch
                    && !active.failed
                    && Arc::ptr_eq(active.packet.completion.status(), status)
                    && active.packet.completion.is_input_source(source)
            })
            .count()
    }
    /// The newest fragment kick of all active renders of `source` on this pair, along with how
    /// many active members matched, for a compute consumer of the same VM. Takes one reader hold
    /// that keeps the pair's queues and their kick timestamps until the consumer retires. `None`
    /// if no member of `source` is on this pair. Errors across any matching member are observed
    /// before any hold is taken: another VM's render is refused, and a quarantined, replaying or
    /// failed pair, or a group of an earlier epoch, waits for the host (`EAGAIN`).
    pub(crate) fn source_dependency_counted(
        &mut self,
        source: &crate::g17::sync_input::Source,
        status: &Arc<VmStatus>,
        epoch: u64,
        consumer: &Context,
    ) -> Result<Option<(usize, crate::g17::queue::compute::SourceDependency)>> {
        let qid = self.qids()[1];
        let allow_render = self.memory.graph.is_m5() || self.firmware_render_sources;
        let mut matched: usize = 0;
        let mut newest: Option<(u64, KickTimestamp, bool)> = None;
        for active in self.active.iter() {
            if active.stamps_owed || !active.packet.completion.is_input_source(&source.submission) {
                continue;
            }
            if !Arc::ptr_eq(active.packet.completion.status(), status)
                || !allow_render
                || !active.packet.context.shares_execution(consumer)
            {
                return Err(EINVAL);
            }
            if self.quarantined || self.replay.len() != 0 || active.failed || active.epoch != epoch {
                return Err(EAGAIN);
            }
            if active.packet.cancel_requested() {
                return Err(ECANCELED);
            }
            source.submission.source_status()?;
            matched += 1;
            if newest.is_none_or(|(published, _, _)| active.published > published) {
                newest = Some((
                    active.published,
                    active.kicks[1],
                    active.packet.context.shares_execution(consumer),
                ));
            }
        }
        let Some((published, kick, same_execution)) = newest else {
            return Ok(None);
        };
        let dependency = KickDependency::new(qid, kick).ok_or(EIO)?;
        let hold = self.source_hint.hold(&self.source_readers)?;
        Ok(Some((
            matched,
            (
                published,
                dependency,
                0,
                u32::from(qid),
                hold,
                same_execution,
            ),
        )))
    }
    pub(crate) fn reusable(&self) -> Result<bool> {
        Ok(self.owner.is_none() && self.detachable()?)
    }
    /// An M5 pool may be replaced without changing the pair's live logical
    /// owner. Commands already using the pair must drain, and an earlier
    /// replacement must have retired, unless nothing was published since it:
    /// that binding never reached firmware and is superseded directly.
    pub(crate) fn bindable(&self, owner: u64, context: &Arc<Context>) -> Result<bool> {
        if self.memory.graph.is_m5()
            && self.owner == Some(owner)
            && Arc::ptr_eq(context, self.context())
        {
            return Ok(self.displaced.is_none()
                && self.previous_supersedable()
                && self.idle_for_context(context)?);
        }
        self.reusable()
    }
    /// No `previous`, or one that nothing has been published after: a warm
    /// (memoryless) replacement with no publication ordinal and not ready.
    fn previous_supersedable(&self) -> bool {
        self.previous.as_ref().is_none_or(|p| {
            p.memory.is_none() && p.publication.is_none() && !p.ready && self.context_update
        })
    }
    /// Logical close leaves the physical channel identity and backing retained.
    pub(crate) fn release_owner(&mut self) {
        self.owner = None;
        self.heavy_run = 0;
    }
    #[inline(never)]
    #[expect(
        clippy::too_many_arguments,
        reason = "Binding keeps the render owners and first packet explicit."
    )]
    pub(crate) fn prepare_bind(
        &mut self,
        alloc: &Allocator<'_>,
        pool: &Arc<Pool>,
        owner: u64,
        context: Arc<Context>,
        free_list: Arc<RenderPool>,
        metrics: Option<buffer::MetricsLease>,
        buffer_id: Option<(u8, u64)>,
        pm_generation: Option<u64>,
        cluster_affinity: u32,
        first: &Arc<Packet>,
    ) -> Result<PreparedBinding> {
        let pool_pin = free_list.pin_id()?;
        if alloc.uat.is_m5() {
            free_list.ensure_backing(alloc, context.vm(), context.vm())?;
        }
        if !self.bindable(owner, &context)?
            || owner == 0
            || !Arc::ptr_eq(&context, &first.context)
            || !context.is_current()
        {
            return Err(EBUSY);
        }
        alloc.uat.vm_context_mask(context.vm())?;
        // Only the same logical context (a pool rebind) keeps the graph: any
        // other context, even of the same VM, gets its own graph and queue
        // records, so a queue record is never retargeted in place.
        let keep_graph = Arc::ptr_eq(self.context(), &context);
        let (memory, aliases, kicks) = if keep_graph {
            if metrics.is_some() || buffer_id.is_some() || pm_generation.is_some()
                || self.memory.manager.cluster_affinity() != cluster_affinity
            {
                return Err(EINVAL);
            }
            (None, None, None)
        } else {
            let metrics = metrics.ok_or(EINVAL)?;
            let buffer_id = buffer_id.ok_or(EINVAL)?;
            let pm_generation = pm_generation.ok_or(EINVAL)?;
            let layout =
                m5_render_submission::layout(&first.command, self.clusters, self.variant.programs,
                    self.board)?;
            // A context of another VM gets the rings cleared before its VM is given its view,
            // so it cannot read the entries earlier owners' commands left, as for a parked pair.
            // The pair is bindable, hence idle: the firmware consumed every entry.
            let other_vm = self.context().vm().id() != context.vm().id();
            if other_vm {
                for kick in &mut self.kicks {
                    kick.clear_render_ring()?;
                }
            }
            let aliases = [
                self.kicks[0].prepare_client_alias(context.vm())?,
                self.kicks[1].prepare_client_alias(context.vm())?,
            ];
            // A view the VM already has is the one this pair holds for it.
            for (alias, view) in aliases.iter().zip(&self.client_kicks) {
                if alias.is_none() && (other_vm || view.is_none()) {
                    return Err(EFAULT);
                }
            }
            let (memory, persistent) = memory::Memory::new(
                alloc,
                pool,
                context.clone(),
                self.qids(),
                &layout,
                metrics,
                buffer_id,
                pm_generation,
                cluster_affinity,
                self.ordinal,
                first.completion.work_state()?.word(),
                self.variant,
                self.board,
                self.memory.depth(),
            )?;
            (Some(memory), Some(persistent), Some(aliases))
        };
        Ok(PreparedBinding {
            pool_pin,
            previous_context: self.context().clone(),
            previous_owner: self.owner,
            ordinal: self.ordinal,
            owner,
            context,
            pool: free_list,
            memory,
            aliases,
            kicks,
            initial_packet: first.id,
        })
    }
    pub(crate) fn bind_owner(
        &mut self,
        binding: &mut PreparedBinding,
        alloc: &Allocator<'_>,
        descriptors: &crate::g17::object::KernelObject,
    ) -> Result {
        if !self.bindable(binding.owner, &binding.context)?
            || binding.ordinal != self.ordinal
            || binding.previous_owner != self.owner
            || !Arc::ptr_eq(&binding.previous_context, self.context())
            || !binding.context.is_current()
        {
            return Err(EBUSY);
        }
        let foreign = binding.memory.is_some();
        let same_context = Arc::ptr_eq(self.context(), &binding.context);
        if let Some(memory) = binding.memory.as_mut() {
            // A VM holds one graph's pool mappings per slot. A new context of
            // the same VM gets its own graph: move the drained outgoing graph's
            // mappings out first, and back if the install fails.
            let same_vm = Arc::ptr_eq(self.context().status(), binding.context.status());
            let moved = if same_vm {
                self.memory.take_pool_mappings()
            } else {
                None
            };
            let mut views = [None, None];
            let installed = install_memory(
                alloc,
                descriptors,
                self.slot,
                memory,
                &mut binding.aliases,
                &mut binding.kicks,
                &mut views,
            );
            if let Err(error) = installed {
                if let Some((slot, mappings)) = moved {
                    self.memory.put_pool_mappings(slot, mappings)?;
                }
                return Err(error);
            }
            drop(moved);
            // The previous VM's views go before the new owner's first kick entry is written.
            if self.context().vm().id() != binding.context.vm().id() {
                drop(core::mem::replace(&mut self.client_kicks, views));
            } else {
                for (view, alias) in self.client_kicks.iter_mut().zip(views) {
                    if alias.is_some() {
                        *view = alias;
                    }
                }
            }
        } else if !self.memory.names_owner(self.qids(), &binding.context)? {
            // The same logical context keeps its queue records, which already
            // name it. They are never rewritten: a store could revert, or be
            // missed by, a firmware-cached line of a queue that ran before.
            return Err(EINVAL);
        }
        let wait_for_pool_release = self.memory.graph.is_m5()
            && same_context
            && !Arc::ptr_eq(&self.free_list, &binding.pool);
        let old_context = self.context().clone();
        let old_buffer = self.buffer_id();
        self.pool_pin = binding.pool_pin.take();
        let old_pool = core::mem::replace(&mut self.free_list, binding.pool.clone());
        let old_memory = binding
            .memory
            .take()
            .map(|memory| core::mem::replace(&mut self.memory, memory));
        let retired = RetiredBinding {
            _client_kicks: [None, None],
            memory: old_memory,
            context: old_context,
            pool: old_pool,
            buffer_id: old_buffer,
            publication: None,
            ready: foreign,
            wait_for_pool_release,
        };
        if foreign {
            self.displaced = Some(retired);
        } else if self.previous.is_none() {
            self.previous = Some(retired);
        }
        self.memory.context = binding.context.clone();
        // The pair is reused in place: the collateral mark of a previous owner, which may have
        // closed without retiring anything, must not make the next owner's first blame its second.
        let same_owner = self.owner == Some(binding.owner);
        self.collateral_at = rebound_collateral(self.collateral_at, same_owner);
        if !same_owner {
            self.heavy_run = 0;
        }
        self.owner = Some(binding.owner);
        self.initial_packet = binding.initial_packet;
        if foreign {
            self.graph_started = false;
        }
        self.context_update = true;
        if foreign || !same_context {
            self.identity_update = true;
        }
        if foreign {
            self.cursors = [0; 2];
            self.configs = [None; 2];
        }
        Ok(())
    }
}

/// Stride between periodic tiling-completion notifications once a deep
/// multi-pass render stream fills the upper half of a pair's active window.
pub(crate) const TA_NOTIFY_STRIDE: u64 = 4;

const _: () = assert!(queues::RENDER_DEPTH >= 2);
const _: () = assert!(TA_NOTIFY_STRIDE > 0);

/// Decides whether a tiling kick sets [`abi::TaDescriptor::first_kick`] to
/// request a firmware tiling-completion notification for a pair of capacity
/// `depth`.
///
/// - The first kick of a pair (`ordinal == 0`) and any kick to an idle pair
///   (`in_flight == 0`) always notify, preserving idle-pair depth-1 latency.
/// - Single-pass submissions (`batch_renders <= 1`) already complete their own
///   work-state node and raise a fragment completion event without stalling at
///   any queued depth (`d4`-`d64`), so queued kicks add no tiling IRQs.
/// - Small multi-pass frames that fit two frames in flight inside `depth`
///   (`batch_renders <= depth / 2` and `in_flight + backlog <= depth`, such as
///   16-pass frames at `RENDER_DEPTH == 32`) retire cleanly on each frame's
///   fragment completion without blocking on mid-frame slots. Note that
///   `backlog` is tracked per logical owner while `in_flight` is per pair.
/// - Larger multi-pass batches (`batch_renders > depth / 2`) or multi-pass
///   streams overflowing the active window (`batch_renders > 1` with
///   `in_flight + backlog > depth`) notify once the active ring reaches its
///   halfway mark (`in_flight >= depth / 2`), on every [`TA_NOTIFY_STRIDE`]-th
///   ordinal and on the kick that fills the window (`in_flight + 1 >= depth`)
///   so a 1-3-pass trickle refill near `depth` arms a tiling notification
///   ahead of `queue_poll()` (which remains the fallback for any edge case).
pub(crate) const fn ta_notify_for_depth(
    ordinal: u64,
    in_flight: usize,
    batch_renders: u16,
    backlog: usize,
    depth: usize,
) -> bool {
    if ordinal == 0 || in_flight == 0 {
        return true;
    }
    if batch_renders <= 1 || depth < 2 {
        return false;
    }
    let floor = depth / 2;
    let deep_batch =
        (batch_renders as usize) > floor || in_flight.saturating_add(backlog) > depth;
    deep_batch
        && in_flight >= floor
        && (ordinal % TA_NOTIFY_STRIDE == 0 || in_flight.saturating_add(1) >= depth)
}

/// Tiling-completion notification policy for [`queues::RENDER_DEPTH`].
pub(crate) const fn ta_notify(
    ordinal: u64,
    in_flight: usize,
    batch_renders: u16,
    backlog: usize,
) -> bool {
    ta_notify_for_depth(
        ordinal,
        in_flight,
        batch_renders,
        backlog,
        queues::RENDER_DEPTH as usize,
    )
}

/// Whether `masks`, the stamp notifications collected for a pair whose tiling and fragment
/// queues are `qids`, can mean a finished pass: the fragment queue's bit. A fragment kick starts
/// only after its fragment barrier saw the tiling stamp, and retirement still checks both stamps
/// in memory, so the tiling notification is not needed to retire.
pub(crate) fn completion_noted(qids: [u8; 2], masks: [u64; 2]) -> bool {
    let fragment = usize::from(qids[1]);
    masks[fragment / 64] & (1u64 << (fragment % 64)) != 0
}

#[kunit_tests(asahi_g17_render_cross_pair_order)]
mod cross_pair_order_tests {
    use super::{CrossPairOrder, LAST_FRAGMENT, LAST_TASK_FRAGMENT};
    use crate::g17::fw::kick::{KickDependency, KickTimestamp};

    fn is(source: Option<&'static core::sync::atomic::AtomicU64>,
        want: &'static core::sync::atomic::AtomicU64) -> bool {
        source.is_some_and(|source| core::ptr::eq(source, want))
    }

    fn word(qid: u8) -> u64 {
        KickDependency::new(qid, KickTimestamp::FIRST).map_or(0, |d| d.word())
    }

    #[test]
    fn the_j813_orders_every_render_and_elsewhere_only_task_stage_ones() {
        let j813 = CrossPairOrder::of(true);
        assert!(is(j813.source(false), &LAST_FRAGMENT));
        assert!(is(j813.source(true), &LAST_FRAGMENT));
        let other = CrossPairOrder::of(false);
        assert!(other.source(false).is_none());
        assert!(is(other.source(true), &LAST_TASK_FRAGMENT));
    }

    #[test]
    fn a_task_stage_render_waits_only_for_another_pairs_fragment_kick() {
        let order = CrossPairOrder::TaskAfterTask;
        assert!(order.dependency(word(9), [4, 5]).map(|d| d.word()) == Some(word(9)));
        // Its own pair's previous fragment kick: the tiling ring already orders it.
        assert!(order.dependency(word(5), [4, 5]).is_none());
        assert!(order.dependency(0, [4, 5]).is_none());
        // The J813 order also waits only for another pair's fragment kick, skipping its own pair
        // so same-context TA/3D can pipeline while preserving cross-context isolation.
        assert!(CrossPairOrder::All.dependency(word(9), [4, 5]).map(|d| d.word()) == Some(word(9)));
        assert!(CrossPairOrder::All.dependency(word(5), [4, 5]).is_none());
    }
}

#[kunit_tests(asahi_g17_render_ordered_partial)]
mod ordered_partial_tests {
    use super::{render_barriers, RenderDependencies};
    use crate::g17::fw::kick::{KickDependency, KickTimestamp};

    fn dep(qid: u8) -> KickDependency {
        KickDependency::new(qid, KickTimestamp::FIRST).unwrap()
    }

    #[test]
    fn tiling_waits_for_fragment_deps_on_either_pair() {
        let own_tiling = dep(4);
        let same_pair_frag = dep(5);
        let other_pair_frag = dep(7);

        let mut deps = RenderDependencies::EMPTY;
        deps.render[0] = same_pair_frag;
        deps.render_count = 1;
        // The pair's own fragment ring is pipelined: the tiling kick waits for a dependency
        // on it too, on a queue of one pair as of two.
        for pairs in [1, 2] {
            let b = render_barriers(false, true, true, pairs, &deps, own_tiling, 2);
            assert_eq!(b.tiling_count, 1);
            assert_eq!(b.tiling[0].word(), same_pair_frag.word());
            assert_eq!(b.tiling_types[0], 2);
            assert_eq!(b.tiling_types[1], 1);
            assert_eq!(b.fragment_count, 2);
            assert_eq!(b.fragment[1].word(), same_pair_frag.word());
        }

        deps.render[1] = other_pair_frag;
        deps.render_count = 2;
        let b = render_barriers(false, true, true, 2, &deps, own_tiling, 2);
        assert_eq!(b.tiling_count, 2);
        assert_eq!(b.tiling[0].word(), same_pair_frag.word());
        assert_eq!(b.tiling[1].word(), other_pair_frag.word());
        assert_eq!(b.tiling_types[..3], [2, 2, 1]);
        assert_eq!(b.fragment_count, 3);

        // When render_tiling already carries the cross-pair fragment dependency, dedup keeps one.
        deps.render_tiling[0] = other_pair_frag;
        deps.render_tiling_count = 1;
        let b = render_barriers(false, true, true, 2, &deps, own_tiling, 2);
        assert_eq!(b.tiling_count, 2);
        assert_eq!(b.tiling[0].word(), other_pair_frag.word());
        assert_eq!(b.tiling[1].word(), same_pair_frag.word());
        assert_eq!(b.tiling_types[..3], [2, 2, 1]);

        // Without ordered_partial (no fragment_busy), fragment-only deps stay off TA.
        deps.render_tiling_count = 0;
        let b = render_barriers(false, true, false, 2, &deps, own_tiling, 2);
        assert_eq!(b.tiling_count, 0);

        // Hazards and fragment_compute waits also promote to tiling under ordered_partial,
        // deduplicating against existing tiling barriers and staying off tiling without it.
        let haz = dep(9);
        let fcomp = dep(12);
        deps.hazards[0] = haz;
        deps.hazards[1] = other_pair_frag;
        deps.hazard_count = 2;
        deps.fragment_compute[0] = fcomp;
        deps.fragment_compute_count = 1;
        let b = render_barriers(false, true, true, 2, &deps, own_tiling, 3);
        assert_eq!(b.tiling_count, 4);
        assert_eq!(b.tiling[0].word(), same_pair_frag.word());
        assert_eq!(b.tiling[1].word(), other_pair_frag.word());
        assert_eq!(b.tiling[2].word(), fcomp.word());
        assert_eq!(b.tiling[3].word(), haz.word());
        assert_eq!(b.tiling_types[..5], [2, 2, 3, 2, 1]);

        let b_off = render_barriers(false, true, false, 2, &deps, own_tiling, 3);
        assert_eq!(b_off.tiling_count, 0);
    }

    #[test]
    fn a_one_pair_queue_tiles_beside_its_compute_waits_and_hazards() {
        let own_tiling = dep(4);
        let mut deps = RenderDependencies::EMPTY;
        deps.render[0] = dep(5);
        deps.render_count = 1;
        deps.fragment_compute[0] = dep(12);
        deps.fragment_compute_count = 1;
        deps.hazards[0] = dep(9);
        deps.hazard_count = 1;
        // It tiles behind the render it names alone.
        let one = render_barriers(false, true, true, 1, &deps, own_tiling, 3);
        assert_eq!(one.tiling_count, 1);
        assert_eq!(one.tiling[0].word(), dep(5).word());
        assert_eq!(one.tiling_types[..2], [2, 1]);
        // The fragment kick keeps every wait, and a queue of two pairs tiles behind all three.
        assert_eq!(one.fragment_count, 4);
        let two = render_barriers(false, true, true, 2, &deps, own_tiling, 3);
        assert_eq!(two.tiling_count, 3);
        assert_eq!(two.fragment_count, 4);
        // A named render on another pair is ordered whatever the count.
        deps.render[0] = dep(7);
        let one = render_barriers(false, true, true, 1, &deps, own_tiling, 3);
        assert_eq!(one.tiling_count, 1);
        assert_eq!(one.tiling[0].word(), dep(7).word());
        assert_eq!(one.tiling_types[0], 2);
    }

    #[test]
    fn a_two_pair_queue_with_idle_siblings_tiles_beside_its_compute_waits_and_hazards() {
        let own_tiling = dep(4);
        let mut deps = RenderDependencies::EMPTY;
        deps.render[0] = dep(5);
        deps.render_count = 1;
        deps.fragment_compute[0] = dep(12);
        deps.fragment_compute_count = 1;
        deps.hazards[0] = dep(9);
        deps.hazard_count = 1;
        deps.sibling_in_flight = false;
        // It tiles behind the render it names alone.
        let idle = render_barriers(false, true, true, 2, &deps, own_tiling, 3);
        assert_eq!(idle.tiling_count, 1);
        assert_eq!(idle.tiling[0].word(), dep(5).word());
        assert_eq!(idle.tiling_types[..2], [2, 1]);
        assert_eq!(idle.fragment_count, 4);
        // A render in flight on another pair of the queue holds tiling behind the other two too.
        deps.sibling_in_flight = true;
        let busy = render_barriers(false, true, true, 2, &deps, own_tiling, 3);
        assert_eq!(busy.tiling_count, 3);
        assert_eq!(busy.tiling[0].word(), dep(5).word());
        assert_eq!(busy.tiling[1].word(), dep(12).word());
        assert_eq!(busy.tiling[2].word(), dep(9).word());
        // A named render on another pair is ordered either way.
        deps.sibling_in_flight = false;
        deps.render[0] = dep(7);
        let named = render_barriers(false, true, true, 2, &deps, own_tiling, 3);
        assert_eq!(named.tiling_count, 1);
        assert_eq!(named.tiling[0].word(), dep(7).word());
        assert_eq!(named.tiling_types[0], 2);
    }

    #[test]
    fn max_sized_barriers_fit_kick_entry_with_and_without_ancestor() {
        let own_tiling = dep(4);
        let mut deps = RenderDependencies::EMPTY;
        let mut qid = 10u8;
        let mut next = || {
            let d = dep(qid);
            qid += 1;
            d
        };
        for i in 0..deps.render.len() {
            deps.render[i] = next();
        }
        deps.render_count = deps.render.len();
        for i in 0..deps.render_tiling.len() {
            deps.render_tiling[i] = next();
        }
        deps.render_tiling_count = deps.render_tiling.len();
        for i in 0..deps.tiling.len() {
            deps.tiling[i] = next();
        }
        deps.tiling_count = deps.tiling.len();
        for i in 0..deps.compute.len() {
            deps.compute[i] = next();
        }
        deps.compute_count = deps.compute.len();
        for i in 0..deps.fragment_compute.len() {
            deps.fragment_compute[i] = next();
        }
        deps.fragment_compute_count = deps.fragment_compute.len();
        for i in 0..deps.hazards.len() {
            deps.hazards[i] = next();
        }
        deps.hazard_count = deps.hazards.len();

        let b = render_barriers(false, true, true, 2, &deps, own_tiling, 3);
        // Reserve one slot for CrossPairOrder and one for the implicit self-parent.
        assert!(b.tiling_count < b.tiling.len());
        assert!(b.tiling_count + 2 <= 32);
        // Verify fragment_types assembly fits both without and with a G17D ancestor.
        let mut fragment_types = [0u8;
            5 + crate::g17::pairs::COMPUTE_CHANNELS_MAX + crate::g17::hazard::PUBLICATION_BARRIERS];
        fragment_types[..b.fragment_count + 1]
            .copy_from_slice(&b.fragment_types[..b.fragment_count + 1]);
        assert!(b.fragment_count + 1 <= 32);
        fragment_types[b.fragment_count + 1] = 1;
        assert_eq!(fragment_types[b.fragment_count + 1], 1);
        assert!(b.fragment_count + 2 <= 32);
    }
}

#[kunit_tests(asahi_g17_render_completion_noted)]
mod completion_noted_tests {
    use super::completion_noted;

    fn bit(qid: u8) -> [u64; 2] {
        let mut masks = [0; 2];
        masks[usize::from(qid) / 64] |= 1u64 << (qid % 64);
        masks
    }

    #[test]
    fn fragment_notification_alone_selects() {
        assert!(completion_noted([3, 4], bit(4)));
        assert!(completion_noted([70, 100], bit(100)));
    }

    #[test]
    fn tiling_notification_alone_does_not_select() {
        assert!(!completion_noted([3, 4], bit(3)));
        assert!(!completion_noted([70, 100], bit(70)));
        assert!(!completion_noted([3, 4], [0; 2]));
    }

    #[test]
    fn other_queues_do_not_select() {
        assert!(!completion_noted([3, 4], bit(5)));
        assert!(!completion_noted([3, 68], bit(4)));
        let mut both = bit(3);
        both[1] |= bit(68)[1];
        assert!(completion_noted([3, 68], both));
    }
}

/// A pair's collateral mark (`Pair::collateral_at`) when it is bound to an owner: kept for the
/// same owner (a pool rebind), dropped for a new one. Not at the owner's close: an exited
/// culprit's spared work stays published, and dropping its mark then would cost a restart.
pub(crate) fn rebound_collateral(mark: Option<u64>, same_owner: bool) -> Option<u64> {
    mark.filter(|_| same_owner)
}

/// See `Pair::guilty_unretired`: a closed owner's quarantined pair holding only published work
/// (`held`) counts for a kill when a recovery found its VM guilty (`recovery_guilty`), or when
/// its VM failed as its own (`failed`) with no recovery blaming it: the M4 Pro on 2026-11-29,
/// where the host watchdog failed a hung compute command, its owner closed, and nothing ever
/// killed it. Neither waits for a restart after the close.
fn kill_unretired(held: bool, recovery_guilty: bool, failed: bool) -> bool {
    held && (recovery_guilty || failed)
}

/// See `Pair::guilty_killed`: a guilty pair (`guilty`) goes only with no restart in progress
/// (`state` 0) and once `restarted` (`Context::restarted_since_kill`) holds. `restarted` is only
/// asked of a guilty pair with no restart in progress, so that its first sighting of the kill
/// is recorded at a settled generation.
fn guilty_kill_done(guilty: bool, state: u32, restarted: impl FnOnce() -> bool) -> bool {
    guilty && state == 0 && restarted()
}

#[kunit_tests(asahi_g17_render_guilty_kill)]
mod guilty_kill_tests {
    use super::{guilty_kill_done, kill_unretired};

    #[test]
    fn a_failed_vm_is_killable_at_its_close_without_a_restart() {
        // A recovery found the VM guilty: its closed owner's held work counts at once, with no
        // restart after the close (12-12 15:39 UTC: waiting for one let a dead process's compute
        // run for 71 s and put the kill right after a resumption).
        assert!(kill_unretired(true, true, true));
        // A VM the watchdog failed as its own, with no recovery: counts as well.
        assert!(kill_unretired(true, false, true));
        // A VM that did not fail: never.
        assert!(!kill_unretired(true, false, false));
        // A pair that is not a closed owner's held work: never, guilty or not.
        assert!(!kill_unretired(false, false, true));
        assert!(!kill_unretired(false, true, true));
    }

    #[test]
    fn a_guilty_pair_goes_only_after_its_kill_and_a_later_restart() {
        // Kill not acknowledged, or acknowledged with no restart since: held.
        assert!(!guilty_kill_done(true, 0, || false));
        // A restart in progress: held, and the kill's sighting is not recorded mid-restart.
        assert!(!guilty_kill_done(true, 1, || panic!("asked during a restart")));
        assert!(!guilty_kill_done(true, 3, || panic!("asked during a restart")));
        // Acknowledged, restarted since, restart complete: released.
        assert!(guilty_kill_done(true, 0, || true));
        // Not a guilty pair: this proof never applies.
        assert!(!guilty_kill_done(false, 0, || panic!("asked for an innocent pair")));
    }
}

#[kunit_tests(asahi_g17_render_drain_retry)]
mod drain_retry_tests {
    use super::{drain_retry_delay, DRAIN_RETRY_LIMIT};

    #[test]
    fn backoff_doubles_from_a_millisecond_to_a_second() {
        assert_eq!(drain_retry_delay(1), 1_000_000);
        assert_eq!(drain_retry_delay(2), 2_000_000);
        assert_eq!(drain_retry_delay(10), 512_000_000);
        assert_eq!(drain_retry_delay(11), 1_000_000_000);
        assert_eq!(drain_retry_delay(DRAIN_RETRY_LIMIT - 1), 1_000_000_000);
    }

    #[test]
    fn a_pair_left_out_of_service_is_checked_every_ten_seconds() {
        assert_eq!(drain_retry_delay(DRAIN_RETRY_LIMIT), 10_000_000_000);
        assert_eq!(drain_retry_delay(u32::MAX), 10_000_000_000);
    }

    #[test]
    fn the_limit_is_reached_within_ten_seconds() {
        let total: u64 = (1..DRAIN_RETRY_LIMIT).map(drain_retry_delay).sum();
        assert!(total < 10_000_000_000);
    }
}

#[kunit_tests(asahi_g17_render_ta_notify)]
mod ta_notify_tests {
    use super::{queues::RENDER_DEPTH, ta_notify, ta_notify_for_depth, TA_NOTIFY_STRIDE};

    #[test]
    fn cold_start_and_idle_pair_always_notify() {
        for batch in [0, 1, 16, 32, 64] {
            for in_flight in [0, 1, 16, usize::from(RENDER_DEPTH) - 1] {
                assert!(ta_notify(0, in_flight, batch, 0));
            }
            for ordinal in [0, 1, 2, 3, 4, 15, 31, 100, u64::MAX - 1] {
                assert!(ta_notify(ordinal, 0, batch, 0));
            }
        }
    }

    #[test]
    fn single_pass_streams_never_notify_while_busy() {
        let depth = usize::from(RENDER_DEPTH);
        for ordinal in 1..256 {
            for in_flight in 1..depth {
                for backlog in [0, 1, 16, 32, 64] {
                    assert!(!ta_notify(ordinal, in_flight, 1, backlog));
                }
            }
        }
    }

    #[test]
    fn sixteen_pass_frames_add_no_extra_notifications() {
        let depth = usize::from(RENDER_DEPTH);
        let frame_passes: u16 = 16;
        // Single 16-pass frame from cold start: only ordinal 0 notifies.
        let mut notified = 0;
        for pass in 0..usize::from(frame_passes) {
            if ta_notify(pass as u64, pass, frame_passes, 0) {
                notified += 1;
            }
        }
        assert_eq!(notified, 1);

        // Two 16-pass frames in flight (frame N already occupies 16 slots,
        // frame N+1 fills slots 16..31 with total active + backlog <= 32):
        // zero extra TA notifications across all 16 passes, even under fallback.
        for pass in 0..usize::from(frame_passes) {
            let ordinal = 16 + pass as u64;
            let in_flight = 16 + pass;
            let remaining = usize::from(frame_passes) - pass;
            assert!(in_flight + remaining <= depth);
            assert!(!ta_notify(ordinal, in_flight, frame_passes, 0));
            assert!(!ta_notify(ordinal, in_flight, frame_passes, remaining));
        }
    }

    #[test]
    fn deep_multi_pass_frames_notify_on_stride_and_window_fill() {
        let depth = usize::from(RENDER_DEPTH);
        let floor = depth / 2;
        for batch in [32u16, 48, 64] {
            // Below floor (in_flight 1..15): no premature notifications.
            for pass in 1..floor {
                assert!(!ta_notify(pass as u64, pass, batch, 0));
            }
            // Upper half (in_flight 16..31): stride + window-fill only.
            let mut count = 0;
            for pass in floor..depth {
                let want = (pass as u64) % TA_NOTIFY_STRIDE == 0 || pass + 1 == depth;
                let got = ta_notify(pass as u64, pass, batch, 0);
                assert_eq!(got, want);
                if got {
                    count += 1;
                }
            }
            // At depth=32, stride=4: passes 16, 20, 24, 28, and 31 notify (5 of 16).
            assert_eq!(count, 5);
        }
    }

    #[test]
    fn saturated_window_never_refills_without_an_armed_notification() {
        let depth = usize::from(RENDER_DEPTH);
        // Simulate 100-pass and 200-pass frames draining 1, 2, 3, 4, or 8 passes
        // per event wakeup while keeping the window saturated at `depth`.
        for retire in [1usize, 2, 3, 4, 8] {
            let mut ordinal = 32u64;
            for _ in 0..200 {
                let mut armed = false;
                for i in 0..retire {
                    let in_flight = depth - retire + i;
                    // Also cover the 8-pass tail chunk of a 200-pass frame while
                    // the next frame sits in backlog (`in_flight + backlog > depth`).
                    let batch = if ordinal % 200 >= 192 { 8 } else { 64 };
                    let backlog = 64;
                    if ta_notify(ordinal, in_flight, batch, backlog) {
                        armed = true;
                    }
                    ordinal += 1;
                }
                assert!(armed);
            }
        }
    }

    #[test]
    fn multi_ioctl_overflow_and_floor_oscillation_stay_live() {
        let depth = usize::from(RENDER_DEPTH);
        let floor = depth / 2;
        // Smaller multi-pass ioctls (e.g. 12 passes) that overflow RENDER_DEPTH
        // via backlog enable strided + window-fill notifications.
        assert!(!ta_notify(20, 20, 12, 0));
        assert!(ta_notify(20, 20, 12, 13));
        assert!(ta_notify(21, depth - 1, 12, 13));

        // Contiguous runs at or above floor notify within every TA_NOTIFY_STRIDE
        // kicks, and rapid oscillation around floor (15 <-> 16) continues to
        // deliver periodic notifications whenever a stride lands at/above floor.
        let mut contiguous_gap = 0u64;
        for step in 0..32u64 {
            let got = ta_notify(101 + step, floor, 64, 32);
            if got {
                contiguous_gap = 0;
            } else {
                contiguous_gap += 1;
                assert!(contiguous_gap < TA_NOTIFY_STRIDE);
            }
        }
        let mut oscillating_notifies = 0u32;
        for step in 0..64u64 {
            let in_flight = if step % 3 == 0 { floor - 1 } else { floor };
            let got = ta_notify(100 + step, in_flight, 64, 32);
            if in_flight < floor {
                assert!(!got);
            } else if got {
                oscillating_notifies += 1;
            }
        }
        assert!(oscillating_notifies >= 10);
    }

    #[test]
    fn non_power_of_two_depths_and_boundaries_are_safe() {
        for depth in [15usize, 24, 30] {
            let floor = depth / 2;
            assert!(ta_notify_for_depth(0, depth - 1, 1, 0, depth));
            assert!(ta_notify_for_depth(7, 0, 1, 0, depth));
            assert!(!ta_notify_for_depth(8, floor, 1, 64, depth));
            assert!(!ta_notify_for_depth(8, floor, floor as u16, 0, depth));
            assert!(ta_notify_for_depth(8, floor, floor as u16 + 1, 0, depth));
            assert!(ta_notify_for_depth(9, depth - 1, floor as u16 + 1, 0, depth));
        }
        // Degenerate depth and saturation boundaries never overflow.
        assert!(!ta_notify_for_depth(4, 1, 32, 32, 1));
        assert!(ta_notify_for_depth(u64::MAX - 3, usize::MAX, 64, usize::MAX, 32));
        assert!(!ta_notify_for_depth(u64::MAX, 1, 1, usize::MAX, 32));
    }
}

/// A group's pass record shows it running: its tiler start is written, its fragment end is not,
/// and the start is not the one a restart that did not list the group left behind (`unlisted`, 0
/// for none). On 25G83 such a leftover read as running through five restarts at a rate of one
/// per ~130 ms (2026-12-08 15:03 UTC, m4.266): the oldest "running" render, it was suspected
/// twice and its VM, the compositor's, was failed.
pub(crate) fn runs(pass: [u64; 2], unlisted: u64) -> bool {
    pass[0] != 0 && pass[1] == 0 && pass[0] != unlisted
}

/// The start a restart that did not list a group leaves as a leftover: its record's tiler start,
/// when its fragment end is unwritten.
pub(crate) fn unlisted_start(pass: [u64; 2]) -> Option<u64> {
    (pass[0] != 0 && pass[1] == 0).then_some(pass[0])
}

/// The state [`Pair::front_untouched`] reads for a pair's oldest fresh group.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum Front {
    /// Its tiler start or fragment end is written.
    Started,
    /// Neither is written; the group's sequence ([`record_sequence`]). On G17P both pass stamps
    /// are written when the vertex stage completes, so a group whose vertex stage hangs reads so.
    Unstarted(u32),
    /// Every fresh group finished both stages.
    Finished,
}

/// The sequence a recovery record's stamp names a group by (`stamp >> 8`): its ordinal plus one,
/// 24 bits, as [`Pair::note_interrupted`] matches it.
fn record_sequence(ordinal: u64) -> u32 {
    (ordinal.wrapping_add(1) as u32) & 0xff_ffff
}

/// Shared decision for [`Pair::front_untouched`]: skips groups already interrupted or blamed in an
/// earlier recovery, skips fresh groups that completed both tiler and fragment stages, and returns
/// the state of the oldest remaining fresh group, given as (prior, pass record, sequence).
/// Returns `None` when no fresh group exists or an observation snapshot is unavailable.
fn front_untouched_from(
    entries: impl IntoIterator<Item = (bool, Option<[u64; 2]>, u32)>,
) -> Option<Front> {
    let mut saw_fresh = false;
    for (prior, pass, sequence) in entries {
        if prior {
            continue;
        }
        let pass = pass?;
        saw_fresh = true;
        if pass[0] != 0 && pass[1] != 0 {
            continue;
        }
        return Some(if pass == [0, 0] { Front::Unstarted(sequence) } else { Front::Started });
    }
    saw_fresh.then_some(Front::Finished)
}

/// Shared index selector for [`Pair::oldest_unblamed_packet`].
fn oldest_unblamed_index(blamed: impl IntoIterator<Item = bool>) -> Option<usize> {
    let mut first = None;
    for (index, is_blamed) in blamed.into_iter().enumerate() {
        first.get_or_insert(index);
        if !is_blamed {
            return Some(index);
        }
    }
    first
}

#[kunit_tests(asahi_g17_render_front_untouched)]
mod front_untouched_tests {
    use super::*;

    #[test]
    fn skipped_prior_group_with_untouched_or_finished_successors_is_untouched() {
        // Bystander whose head group was discarded/blamed with a half-written pass record while
        // its queued successors never started.
        assert_eq!(
            front_untouched_from([(true, Some([100, 0]), 1), (false, Some([0, 0]), 2)]),
            Some(Front::Unstarted(2)),
        );
        // Successor already finished both tiler and fragment stages.
        assert_eq!(
            front_untouched_from([(true, Some([100, 0]), 1), (false, Some([200, 201]), 2)]),
            Some(Front::Finished),
        );
        // Finished fresh group followed by an untouched successor.
        assert_eq!(
            front_untouched_from([
                (true, Some([100, 0]), 1),
                (false, Some([200, 201]), 2),
                (false, Some([0, 0]), 3),
            ]),
            Some(Front::Unstarted(3)),
        );
    }

    #[test]
    fn started_fresh_successor_or_only_prior_group_is_not_untouched() {
        // Genuine multi-group hanger: group 0 was blamed, group 1 started and hung.
        assert_eq!(
            front_untouched_from([(true, Some([100, 0]), 1), (false, Some([200, 0]), 2)]),
            Some(Front::Started),
        );
        // Single-group hanger: only group is already interrupted/blamed -> preserve repeat blame.
        assert_eq!(front_untouched_from([(true, Some([100, 0]), 1)]), None);
        // Missing observation snapshot on a fresh group yields None.
        assert_eq!(front_untouched_from([(true, Some([100, 0]), 1), (false, None, 2)]), None);
        // Fresh queue without prior blame behaves identically to before.
        assert_eq!(front_untouched_from([(false, Some([0, 0]), 1)]), Some(Front::Unstarted(1)));
        assert_eq!(front_untouched_from([(false, Some([100, 0]), 1)]), Some(Front::Started));
        assert_eq!(front_untouched_from([(false, Some([100, 101]), 1)]), Some(Front::Finished));
        assert_eq!(front_untouched_from([]), None);
    }

    #[test]
    fn a_render_hung_in_its_vertex_stage_is_named_by_its_sequence() {
        // 2026-12-06 23:17:11 UTC (m4.255, run21): q36's ordinal 25325 finished both stages and
        // 25326 read [0, 0]. The firmware's guilty record named sequence 0x62ef = 25327, the
        // ordinal plus one: 25326, whose vertex stage had not completed.
        assert_eq!(record_sequence(25326), 0x62ef);
        assert_eq!(
            front_untouched_from([
                (false, Some([207391476540, 207391477654]), record_sequence(25325)),
                (false, Some([0, 0]), record_sequence(25326)),
                (false, Some([0, 0]), record_sequence(25327)),
            ]),
            Some(Front::Unstarted(0x62ef)),
        );
        // Sequences wrap at 24 bits, as recovery stamps do.
        assert_eq!(record_sequence(0xff_ffff), 0);
    }

    #[test]
    fn oldest_unblamed_advances_past_already_blamed_head() {
        assert_eq!(oldest_unblamed_index([]), None);
        assert_eq!(oldest_unblamed_index([false, false]), Some(0));
        assert_eq!(oldest_unblamed_index([true, false, false]), Some(1));
        assert_eq!(oldest_unblamed_index([true, true]), Some(0));
    }
}
