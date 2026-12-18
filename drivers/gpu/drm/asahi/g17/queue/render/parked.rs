// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Installed kick storage retained after a logical scheduler release is acknowledged.

use super::{install_memory, memory, Pair, RetiredBinding, Tracker};
use crate::g17::{
    buffer,
    context::Context,
    freelist::RenderPool,
    job::Packet,
    kick,
    object::{Allocator, KernelObject, Pool},
};
use crate::mmu;
use kernel::{prelude::*, sync::Arc};

/// The empty physical pair retains installed addresses and the last scheduler page,
/// without retaining that scheduler's execution context or client root. A prior
/// context awaiting an executed replacement keeps its separate retirement owner.
pub(crate) struct ParkedPair {
    /// The pair's views of the kick rings in `vm` ([`Pair::client_kicks`]), dropped before
    /// `kicks`.
    client_kicks: [Option<mmu::KernelMapping>; 2],
    kicks: Option<[kick::Queue; 2]>,
    _scheduler: Arc<crate::g17::context::SchedulerStorage>,
    ids: [kick::Id; 2],
    slot: u8,
    ordinal: u64,
    clusters: u32,
    deflake: crate::g17::fw::render::Deflake,
    descriptor_flags: [u32; 2],
    variant: &'static crate::g17::fw::Variant,
    board: Option<&'static crate::g17::fw::m5::initdata::Board>,
    firmware_render_sources: bool,
    installed: [bool; 2],
    recovery_generation: u64,
    registered: Option<u8>,
    outer_started: u8,
    previous: Option<RetiredBinding>,
    /// Scheduler page these queues last ran a command for. A pair parked
    /// without a consumed release (an unused warm pair taken for another
    /// owner) keeps it, so its next owner change still waits while that
    /// scheduler is released.
    executed: u64,
    /// The VM of the context that last ran on these rings.
    vm: u64,
    /// That VM's status, which tells when its client closed it ([`Self::take_closed_views`]).
    status: Option<Arc<crate::g17::status::VmStatus>>,
    /// The firmware this pair was installed on is gone.
    outlived: bool,
}

/// All new graph ownership stays separate from the installed kick storage until commit.
pub(crate) struct Prepared {
    pool_pin: Option<crate::g17::freelist::PoolPin>,
    memory: Option<KBox<memory::Memory>>,
    active: Option<Tracker<super::Active>>,
    replay: Option<Tracker<super::ParkedReplay>>,
    pool: Arc<RenderPool>,
    aliases: Option<KVec<mmu::KernelMapping>>,
    kicks: Option<[Option<mmu::KernelMapping>; 2]>,
    /// The new views of the kick rings, once installed.
    views: [Option<mmu::KernelMapping>; 2],
    ids: [kick::Id; 2],
    slot: u8,
    ordinal: u64,
    owner: u64,
    initial_packet: u64,
    installed: bool,
}

impl Pair {
    /// The current graph never entered command publication. Physical identities
    /// may have older users; parking retains their rings and retirement owners.
    pub(crate) fn can_yield_unused(&self) -> Result<bool> {
        Ok(!self.graph_started && self.can_park_backing(self.context())?)
    }

    /// The registry also checks the shared free-list release and scheduler-release witness.
    /// Drain displaced owners before this preflight; they have their own logical releases.
    pub(crate) fn can_park(&self, context: &Arc<Context>) -> Result<bool> {
        // A parked pair may be reclaimed, and its queues with it: not while a consumer kick of
        // another queue may still name one of its fragment kicks.
        Ok(self.owner.is_none() && self.no_source_readers() && self.can_park_backing(context)?)
    }

    fn can_park_backing(&self, context: &Arc<Context>) -> Result<bool> {
        Ok(self.backing_detachable(context) && self.idle_for_context(context)?)
    }

    /// A killed guilty pair whose groups went on the guilty proof (`guilty_released`) but whose
    /// rings the firmware has not consumed: the entries of the groups the kill unlinked may
    /// never be read. It cannot park, since a parked pair's rings go to the next owner with
    /// those entries naming freed descriptors, so `detach_context` keeps it, and its slot, out of
    /// service until the processors stop.
    pub(crate) fn can_keep(&self, context: &Arc<Context>) -> bool {
        self.guilty_released
            && self.owner.is_none()
            && self.prepared.is_none()
            && self.active.len() == 0
            && self.backing_detachable(context)
    }

    fn backing_detachable(&self, context: &Arc<Context>) -> bool {
        Arc::ptr_eq(context, self.context())
            && self
                .previous
                .as_ref()
                .is_none_or(|previous| previous.memory.is_none() && !previous.ready)
            && self.displaced.is_none()
            && self.pending_aliases.is_none()
            && self.kick_aliases.is_none()
    }

    /// The pair's two ring cursors (`done`, `read`, `write`), for the detach log line.
    pub(crate) fn ring_cursors(&self) -> Result<[crate::g17::queue::render::retirement::Cursors; 2]> {
        self.memory.graph.cursors()
    }

    /// Consumes the pair only after can_park and all collector capacity checks succeeded
    /// under the same device mutex. Moving these owners performs no firmware operation.
    pub(crate) fn park(self) -> (ParkedPair, RetiredBinding) {
        let context = self.memory.context.clone();
        let vm = context.vm().id();
        let status = context.vm().status().cloned();
        let scheduler = context.scheduler_owner();
        let buffer_id = self.buffer_id();
        // A pair parked after its VM's client closed it keeps no views there: they go with the
        // retired binding, whose context holds that VM anyway, and drop with it off the device
        // lock.
        let (client_kicks, retired_kicks) = if closed(status.as_ref()) {
            ([None, None], self.client_kicks)
        } else {
            (self.client_kicks, [None, None])
        };
        let parked = ParkedPair {
            ids: self.kicks.each_ref().map(|queue| queue.id()),
            client_kicks,
            kicks: Some(self.kicks),
            _scheduler: scheduler,
            slot: self.slot,
            ordinal: self.ordinal,
            clusters: self.clusters,
            deflake: self.deflake,
            descriptor_flags: self.descriptor_flags,
            variant: self.variant,
            board: self.board,
            firmware_render_sources: self.firmware_render_sources,
            installed: self.installed,
            recovery_generation: self.recovery_generation,
            registered: self.registered,
            outer_started: self.outer_started,
            previous: self.previous,
            executed: self.executed,
            vm,
            status,
            outlived: self.outlived,
        };
        let retired = RetiredBinding {
            _client_kicks: retired_kicks,
            memory: Some(self.memory),
            context,
            pool: self.free_list,
            buffer_id,
            publication: None,
            ready: true,
            wait_for_pool_release: false,
        };
        (parked, retired)
    }
}

/// The client of the VM with this status closed it: nothing runs there again.
fn closed(status: Option<&Arc<crate::g17::status::VmStatus>>) -> bool {
    status.is_some_and(|status| status.client_closed())
}

impl ParkedPair {

    pub(crate) fn kick_ids(&self) -> [crate::g17::kick::Id; 2] {
        self.ids
    }

    pub(crate) fn retire_for_cold_boot(&mut self) {
        self.outlived = true;
        self.forget_firmware();
        // Local release: drop client aliases first, then the rings so their
        // storage is in the stock before the post-retire drain unmaps it.
        self.client_kicks = [None, None];
        drop(self.kicks.take());
    }

    /// The firmware booted cold: the queues install again with the pair's next command.
    pub(crate) fn forget_firmware(&mut self) {
        self.registered = None;
        self.installed = [false; 2];
        self.outer_started = 0;
        self.executed = 0;
    }

    /// Removes the previous VM's views of both kick rings and clears the rings when the pair
    /// goes to a context of another VM than the one that last ran on it, so neither owner can
    /// read the entries the other's commands leave there. The pair is parked, so the firmware
    /// consumed every entry and no longer reads the rings through those views.
    pub(crate) fn clear_for_vm(&mut self, vm: &mmu::Vm) -> Result {
        if self.vm == vm.id() {
            return Ok(());
        }
        self.client_kicks = [None, None];
        for queue in self.kicks.as_mut().ok_or(EBUSY)?.iter_mut() {
            queue.clear_render_ring()?;
        }
        self.vm = vm.id();
        self.status = vm.status().cloned();
        Ok(())
    }

    /// Takes the pair's views of the kick rings once the client of the VM they are in has
    /// closed it, for the caller to drop off the device lock: each view holds that VM, whose
    /// page tables would otherwise stay alive for as long as the pair stays parked. A later
    /// context of the same VM gets new views, as one of another VM does.
    pub(crate) fn take_closed_views(&mut self) -> [Option<mmu::KernelMapping>; 2] {
        if closed(self.status.as_ref()) {
            core::mem::take(&mut self.client_kicks)
        } else {
            [None, None]
        }
    }

    /// The release of `scheduler` has been consumed: a later owner change no
    /// longer has to wait for it.
    pub(crate) fn release_consumed(&mut self, scheduler: u64) {
        if self.executed == scheduler {
            self.executed = 0;
        }
    }
    pub(crate) fn qids(&self) -> [u8; 2] {
        self.ids.map(kick::Id::qid)
    }

    #[inline(never)]
    #[expect(
        clippy::too_many_arguments,
        reason = "Preparation forwards the render binding inputs without changing their ownership."
    )]
    pub(crate) fn prepare(
        &self,
        alloc: &Allocator<'_>,
        pool: &Arc<Pool>,
        owner: u64,
        context: Arc<Context>,
        free_list: Arc<RenderPool>,
        metrics: buffer::MetricsLease,
        buffer_id: (u8, u64),
        pm_generation: u64,
        cluster_affinity: u32,
        first: &Arc<Packet>,
    ) -> Result<Prepared> {
        let pool_pin = free_list.pin_id()?;
        if alloc.uat.is_m5() {
            free_list.ensure_backing(alloc, context.vm(), context.vm())?;
        }
        if owner == 0 || !Arc::ptr_eq(&context, &first.context) || !context.is_current() {
            return Err(EINVAL);
        }
        let kicks = self.kicks.as_ref().ok_or(EBUSY)?;
        let word = first.completion.work_state()?.word();
        if word == u32::MAX {
            return Err(EINVAL);
        }
        alloc.uat.vm_context_mask(context.vm())?;
        let layout = super::m5_render_submission::layout(
            &first.command,
            self.clusters,
            self.variant.programs,
            self.board,
        )?;
        let aliases = [
            kicks[0].prepare_client_alias(context.vm())?,
            kicks[1].prepare_client_alias(context.vm())?,
        ];
        // A view the VM already has is the one this pair holds for it (`clear_for_vm` dropped
        // those of any other VM).
        for (alias, view) in aliases.iter().zip(&self.client_kicks) {
            if alias.is_none() && view.is_none() {
                return Err(EFAULT);
            }
        }
        let depth = usize::from(crate::g17::pairs::render_depth_for_device(alloc.uat.is_m5()));
        let active = Tracker::with_capacity(depth)?;
        let replay = Tracker::with_capacity(depth)?;
        let (memory, persistent) = memory::Memory::new(
            alloc,
            pool,
            context,
            self.qids(),
            &layout,
            metrics,
            buffer_id,
            pm_generation,
            cluster_affinity,
            self.ordinal,
            word,
            self.variant,
            self.board,
            depth,
        )?;
        Ok(Prepared {
            pool_pin,
            memory: Some(memory),
            active: Some(active),
            replay: Some(replay),
            pool: free_list,
            aliases: Some(persistent),
            kicks: Some(aliases),
            views: [None, None],
            ids: self.ids,
            slot: self.slot,
            ordinal: self.ordinal,
            owner,
            initial_packet: first.id,
            installed: false,
        })
    }

    fn matches(&self, prepared: &Prepared) -> bool {
        self.kicks.is_some()
            && self.ids == prepared.ids
            && self.slot == prepared.slot
            && self.ordinal == prepared.ordinal
            && prepared
                .memory
                .as_ref()
                .is_some_and(|memory| memory.context.is_current())
    }

    /// All fallible graph installation precedes taking the installed kicks. Keep the empty
    /// parked owner until the caller drops it off-lock, including its old scheduler page.
    pub(crate) fn commit(
        &mut self,
        prepared: &mut Option<Prepared>,
        storage: KBox<core::mem::MaybeUninit<Pair>>,
    ) -> Result<KBox<Pair>> {
        let candidate = prepared.as_ref().ok_or(EINVAL)?;
        if !candidate.installed || !self.matches(candidate) {
            return Err(EBUSY);
        }
        // A pair parks only without source readers: the next owner starts a fresh count.
        // Allocated before anything is taken out of the parked pair.
        let source_readers = Arc::new(core::sync::atomic::AtomicU32::new(0), GFP_KERNEL)?;
        let kicks = self.kicks.take().ok_or(EIO)?;
        // The candidate was validated above and cannot change through the exclusive borrow.
        let Some(prepared) = prepared.take() else {
            self.kicks = Some(kicks);
            return Err(EIO);
        };
        let mut next = prepared;
        let (Some(memory), Some(active), Some(replay)) =
            (next.memory.take(), next.active.take(), next.replay.take())
        else {
            self.kicks = Some(kicks);
            return Err(EIO);
        };
        // The new views, else the ones this pair already held in the same VM.
        let mut client_kicks = core::mem::take(&mut next.views);
        for (view, held) in client_kicks.iter_mut().zip(self.client_kicks.iter_mut()) {
            if view.is_none() {
                *view = held.take();
            }
        }
        storage.write_init(kernel::try_init!(Pair {
            pool_pin: next.pool_pin.take(),
            graph_started: false,
            kick_aliases: None,
            client_kicks,
            memory,
            kicks,
            free_list: next.pool.clone(),
            pending_aliases: None,
            prepared: None,
            active,
            slot: self.slot,
            owner: Some(next.owner),
            ordinal: self.ordinal,
            initial_packet: next.initial_packet,
            clusters: self.clusters,
            deflake: self.deflake,
            descriptor_flags: self.descriptor_flags,
            variant: self.variant,
            board: self.board,
            firmware_render_sources: self.firmware_render_sources,
            installed: self.installed,
            configs: [None; 2],
            cursors: [0; 2],
            recovery_generation: self.recovery_generation,
            registered: self.registered,
            outer_started: self.outer_started,
            quarantined: false,
            guilty_released: false,
            collateral_at: None,
            terminal: None,
            previous: self.previous.take(),
            displaced: None,
            replay,
            executed_generation: None,
            heavy_run: 0,
            replay_since: None,
            context_update: true,
            executed: self.executed,
            switch: None,
            published_completions: None,
            identity_update: true,
            configuration: None,
            configured_context: None,
            configured_qos: None,
            drain_failures: 0,
            drain_retry_at: 0,
            channel_error: false,
            outlived: self.outlived,
            source_readers,
            source_hint: crate::g17::sync_input::ReaderHint::new(),
        }))
    }
}

impl ParkedPair {
    pub(crate) fn forget_registration(&mut self) {
        self.registered = None;
    }
}

impl Prepared {
    /// The install failed before [`Self::finish_install`] handed anything to the firmware:
    /// the new graph is unmapped at once when dropped (`Memory::withdraw_exposure`).
    pub(crate) fn withdraw_exposure(&self) {
        if let Some(memory) = self.memory.as_ref() {
            memory.withdraw_exposure();
        }
    }

    /// Called after the registry revalidates its preparation epoch and parked pair identity.
    pub(crate) fn finish_install(
        &mut self,
        parked: &ParkedPair,
        alloc: &Allocator<'_>,
        descriptors: &KernelObject,
    ) -> Result {
        if !parked.matches(self) {
            return Err(EBUSY);
        }
        install_memory(
            alloc,
            descriptors,
            self.slot,
            self.memory.as_mut().ok_or(EIO)?,
            &mut self.aliases,
            &mut self.kicks,
            &mut self.views,
        )?;
        self.installed = true;
        Ok(())
    }
}
