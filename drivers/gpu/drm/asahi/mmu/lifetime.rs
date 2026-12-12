// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Keeps user mappings alive until accepted work has relinquished firmware ownership.
//!
//! The state lock is taken after GPUVM's exec lock when committing user mappings. Waiting for
//! that lock's commits never holds a GPUVM reservation. Draining takes no state lock while it
//! unmaps memory. Driver aliases retain only the inner GPUVM, so they create no cycle with Vm.

use super::*;
use kernel::{
    new_condvar,
    sync::{CondVar, CondVarTimeoutResult},
    time::msecs_to_jiffies,
};

const ADMISSION_WAIT_MS: u32 = 1000;

pub(super) struct DriverMappings {
    mappings: KVec<KernelMapping>,
    reserved: KVec<Range<u64>>,
    compute: Option<PoolMappings>,
    render: [Option<PoolMappings>; crate::hw::t8140::queues::RENDER_SLOTS],
}

struct PoolMappings {
    id: u64,
    blocks: usize,
    /// `blocks` when the pool was installed: what it holds beyond that is growth.
    installed: usize,
    mappings: KVec<KernelMapping>,
}

/// A graph's pool mappings moved out of a VM slot (see
/// Vm::take_render_pool_mappings). Dropping it unmaps them.
pub(crate) struct RenderPoolMappings(PoolMappings);

impl DriverMappings {
    fn ranges(&self) -> impl Iterator<Item = Range<u64>> + '_ {
        Iterator::chain(
            Iterator::chain(
                self.mappings.iter(),
                Iterator::chain(
                    self.compute.iter().flat_map(|pool| pool.mappings.iter()),
                    self.render
                        .iter()
                        .flatten()
                        .flat_map(|pool| pool.mappings.iter()),
                ),
            )
            .map(KernelMapping::iova_range),
            self.reserved.iter().cloned(),
        )
    }
}

struct ClosedObject {
    gem: ARef<gem::Object>,
    /// Highest binding sequence covered by the close or merged closes.
    bind_sequence: u64,
}

struct State {
    active: usize,
    /// Shared VM handle and residency lease retained while `active > 0`,
    /// cleared on the `1 -> 0` drop so no `Vm <-> VmLifetime` cycle exists when idle.
    active_vm: Option<Vm>,
    active_residency: Option<residency::Lease>,
    commits: usize,
    blocked: bool,
    quarantined: bool,
    quarantine_gen: u64,
    draining: bool,
    closed: bool,
    cleanup_failed: bool,
    close_ranges: Option<(Range<u64>, Range<u64>)>,
    unmaps: KVec<super::bind::PreparedUserUnmap>,
    objects: KVec<ClosedObject>,
}

#[pin_data]
pub(super) struct VmLifetime {
    #[pin]
    state: Mutex<State>,
    /// Lock-free mirror of `state.active != 0`, used to skip the active-VM fast path
    /// when idle instead of locking `state` twice.
    has_active: AtomicBool,
    /// Lock-free mirror of `state.closed`, set once in [`Vm::unmap_user_ranges`].
    closed: AtomicBool,
    #[pin]
    changed: CondVar,
    #[pin]
    driver: Mutex<Option<DriverMappings>>,
    #[pin]
    retained: Mutex<KVec<KernelMapping>>,
}

impl VmLifetime {
    pub(super) fn can_reclaim(&self) -> bool {
        self.state.try_lock().is_some_and(|state| {
            state.active == 0
                && state.commits == 0
                && !state.blocked
                && !state.quarantined
                && !state.draining
                && !state.closed
                && !state.cleanup_failed
        })
    }

    pub(super) fn new() -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                state <- new_mutex!(State { active:0, active_vm:None, active_residency:None,
                    commits:0, blocked:false, quarantined:false, quarantine_gen:0,
                    draining:false, closed:false, cleanup_failed:false, close_ranges:None,
                    unmaps:KVec::new(), objects:KVec::new() }, "VM job lifetime"),
                has_active: AtomicBool::new(false),
                closed: AtomicBool::new(false),
                changed <- new_condvar!("VM mapping admission"),
                driver <- new_mutex!(None, "VM driver mappings"),
                retained <- new_mutex!(KVec::new(), "VM retained mappings"),
            }),
            GFP_KERNEL,
        )
    }
}

/// Retains a VM's mappings through a command's exact retirement. An error fence is not
/// retirement: potentially visible work must retain its guard through quarantine or stop.
pub(crate) struct VmJobGuard {
    lifetime: Arc<VmLifetime>,
}

impl VmJobGuard {
    /// Blocks mapping commits until existing commits drain, before the error fence becomes visible.
    /// May sleep; callers must run in sleepable context. This runs in the crash callback with no
    /// timeout, so the mapping-commit window must never wait on the firmware.
    pub(crate) fn quarantine(&self) {
        let mut state = self.lifetime.state.lock();
        state.blocked = true;
        while state.commits != 0 {
            self.lifetime.changed.wait(&mut state);
        }
        if !state.quarantined {
            state.quarantine_gen = state.quarantine_gen.wrapping_add(1);
            state.quarantined = true;
        }
    }
}

pub(super) struct MappingCommit {
    lifetime: Arc<VmLifetime>,
}
impl Drop for MappingCommit {
    fn drop(&mut self) {
        let mut state = self.lifetime.state.lock();
        state.commits -= 1;
        if state.commits == 0 {
            self.lifetime.changed.notify_all();
        }
    }
}

impl Vm {
    /// Attaches aliases while constructing this VM, before exposing it to userspace.
    pub(crate) fn install_driver_mappings(
        &self,
        mappings: KVec<KernelMapping>,
        reserved: KVec<Range<u64>>,
    ) -> Result {
        let lifetime = self.lifetime.as_ref().ok_or(EINVAL)?;
        let mut driver = lifetime.driver.lock();
        if driver.is_some() {
            return Err(EBUSY);
        }
        *driver = Some(DriverMappings {
            mappings,
            reserved,
            compute: None,
            render: core::array::from_fn(|_| None),
        });
        Ok(())
    }

    /// Keeps fixed kernel aliases alive while accepted work can still reference them.
    pub(crate) fn retain_mapping(&self, mapping: KernelMapping) -> Result {
        let lifetime = self.lifetime.as_ref().ok_or(EINVAL)?;
        Ok(lifetime.retained.lock().push(mapping, GFP_KERNEL)?)
    }

    /// Move a drained graph's pool mappings for `slot` out of this VM
    /// (so another graph of the same VM can install there); `put` returns them
    /// if that install fails. Only the exact owner identity is taken.
    pub(crate) fn take_render_pool_mappings(&self, slot: u8, id: u64) -> Option<RenderPoolMappings> {
        if id == 0 {
            return None;
        }
        let lifetime = self.lifetime.as_ref()?;
        let mut driver = lifetime.driver.lock();
        Option::as_mut(&mut *driver)?
            .render
            .get_mut(usize::from(slot))?
            .take_if(|pool| pool.id == id)
            .map(RenderPoolMappings)
    }
    pub(crate) fn put_render_pool_mappings(&self, slot: u8, mappings: RenderPoolMappings) -> Result {
        let lifetime = self.lifetime.as_ref().ok_or(EINVAL)?;
        let mut driver = lifetime.driver.lock();
        let driver = Option::as_mut(&mut *driver).ok_or(EINVAL)?;
        let pool = driver.render.get_mut(usize::from(slot)).ok_or(EINVAL)?;
        if pool.is_some() {
            return Err(EBUSY);
        }
        *pool = Some(mappings.0);
        Ok(())
    }

    pub(crate) fn render_pool_tvb_blocks(&self, slot: u8, id: u64) -> Option<usize> {
        if id == 0 {
            return None;
        }
        self.lifetime
            .as_ref()?
            .driver
            .lock()
            .as_ref()?
            .render
            .get(usize::from(slot))?
            .as_ref()
            .filter(|pool| pool.id == id)
            .map(|pool| pool.blocks)
    }

    /// The render pools of this VM and the heap blocks they grew by after they were installed.
    pub(crate) fn render_pool_growth(&self) -> (usize, usize) {
        let Some(lifetime) = self.lifetime.as_ref() else {
            return (0, 0);
        };
        let driver = lifetime.driver.lock();
        driver.as_ref().map_or((0, 0), |driver| {
            driver.render.iter().flatten().fold((0, 0), |(pools, grown), pool| {
                (pools + 1, grown + pool.blocks.saturating_sub(pool.installed))
            })
        })
    }

    /// Retains a new generation after all references to a replaced pool retire.
    pub(crate) fn install_render_pool_mappings(
        &self,
        slot: u8,
        id: u64,
        blocks: usize,
        mappings: KVec<KernelMapping>,
    ) -> Result {
        if id == 0 {
            return Err(EINVAL);
        }
        let lifetime = self.lifetime.as_ref().ok_or(EINVAL)?;
        let mut driver = lifetime.driver.lock();
        let driver = Option::as_mut(&mut *driver).ok_or(EINVAL)?;
        let pool = driver.render.get_mut(usize::from(slot)).ok_or(EINVAL)?;
        if pool.is_some() {
            return Err(EBUSY);
        }
        *pool = Some(PoolMappings {
            id,
            blocks,
            installed: blocks,
            mappings,
        });
        Ok(())
    }

    /// Consumes aliases only after the exact cached owner and complete append
    /// capacity have been checked. Failed preparation retains its mappings for
    /// destruction after the caller releases the device mutex.
    pub(crate) fn append_render_pool_mappings_prepared(
        &self,
        slot: u8,
        id: u64,
        previous: usize,
        blocks: usize,
        mappings: &mut KVec<KernelMapping>,
    ) -> Result {
        if id == 0 || blocks <= previous || mappings.len() != blocks - previous {
            return Err(EINVAL);
        }
        let lifetime = self.lifetime.as_ref().ok_or(EINVAL)?;
        let mut driver = lifetime.driver.lock();
        let pool = Option::as_mut(&mut *driver)
            .and_then(|driver| driver.render.get_mut(usize::from(slot)))
            .and_then(Option::as_mut)
            .filter(|pool| pool.id == id)
            .ok_or(EINVAL)?;
        if pool.blocks != previous {
            return Err(EBUSY);
        }
        pool.mappings
            .len()
            .checked_add(mappings.len())
            .ok_or(EOVERFLOW)?;
        pool.mappings.reserve(mappings.len(), GFP_KERNEL)?;
        for mapping in mappings.drain_all() {
            pool.mappings.push(mapping, GFP_KERNEL)?;
        }
        pool.blocks = blocks;
        Ok(())
    }

    /// Moves the aliases of the last `blocks - kept` heap blocks of the exact
    /// cached owner into `out`, which the caller drops after its locks. The
    /// growth path appends one alias per added block, so these are the
    /// blocks a shrink removed. Nothing moves unless all of them fit in `out`.
    pub(crate) fn truncate_render_pool_mappings(
        &self,
        slot: u8,
        id: u64,
        blocks: usize,
        kept: usize,
        out: &mut KVec<KernelMapping>,
    ) -> Result {
        let count = blocks.checked_sub(kept).ok_or(EINVAL)?;
        if id == 0 || count == 0 || out.capacity() - out.len() < count {
            return Err(EINVAL);
        }
        let lifetime = self.lifetime.as_ref().ok_or(EINVAL)?;
        let mut driver = lifetime.driver.lock();
        let pool = Option::as_mut(&mut *driver)
            .and_then(|driver| driver.render.get_mut(usize::from(slot)))
            .and_then(Option::as_mut)
            .filter(|pool| pool.id == id)
            .ok_or(EINVAL)?;
        if pool.blocks != blocks || pool.mappings.len() < count {
            return Err(EBUSY);
        }
        for _ in 0..count {
            let mapping = pool.mappings.pop().ok_or(EIO)?;
            out.push_within_capacity(mapping).map_err(|_| EIO)?;
        }
        pool.blocks = kept;
        Ok(())
    }

    /// A delayed teardown must not remove a successor generation. Remove
    /// under the cache lock, then unmap after dropping that lock.
    pub(crate) fn clear_render_pool_mappings_if_owner(&self, slot: u8, id: u64) {
        if id == 0 {
            return;
        }
        let previous = self.lifetime.as_ref().and_then(|lifetime| {
            let mut driver = lifetime.driver.lock();
            Option::as_mut(&mut *driver)
                .and_then(|driver| driver.render.get_mut(usize::from(slot)))
                .filter(|pool| pool.as_ref().is_some_and(|pool| pool.id == id))
                .and_then(Option::take)
        });
        drop(previous);
    }

    pub(crate) fn compute_pool_mappings_match(&self, id: u64) -> bool {
        id != 0
            && self.lifetime.as_ref().is_some_and(|lifetime| {
                lifetime
                    .driver
                    .lock()
                    .as_ref()
                    .is_some_and(|driver| driver.compute.as_ref().is_some_and(|pool| pool.id == id))
            })
    }

    /// The device publication lock serializes first-use alias construction.
    /// Never replace a live generation; its jobs must retire before clearing.
    pub(crate) fn install_compute_pool_mappings(
        &self,
        id: u64,
        mappings: KVec<KernelMapping>,
    ) -> Result {
        if id == 0 {
            return Err(EINVAL);
        }
        let lifetime = self.lifetime.as_ref().ok_or(EINVAL)?;
        let mut driver = lifetime.driver.lock();
        let driver = Option::as_mut(&mut *driver).ok_or(EINVAL)?;
        if driver.compute.is_some() {
            return Err(EBUSY);
        }
        driver.compute = Some(PoolMappings {
            id,
            blocks: 0,
            installed: 0,
            mappings,
        });
        Ok(())
    }

    /// Called under the publication lock after all obsolete pool work retires.
    /// Drop outside the driver lock because mapping teardown acquires GPUVM locks.
    pub(crate) fn clear_compute_pool_mappings(&self) {
        let previous = self.lifetime.as_ref().and_then(|lifetime| {
            let mut driver = lifetime.driver.lock();
            Option::as_mut(&mut *driver).and_then(|driver| driver.compute.take())
        });
        drop(previous);
    }

    /// Whether the client's handle of this VM is gone ([`Self::unmap_user_ranges`] closed
    /// admission for good). Lock-free so callers holding spinlocks (such as G16's standby
    /// epoch lock) can test close state without sleeping.
    pub(crate) fn is_closed(&self) -> bool {
        self.lifetime
            .as_ref()
            .is_some_and(|lifetime| lifetime.closed.load(Ordering::Acquire))
    }

    /// Track accepted work on the legacy submission path. Called for every backend; a no-op where
    /// tracking already exists (G15 and later attach it when they create the VM).
    pub(crate) fn with_job_lifetime(mut self) -> Result<Self> {
        if self.lifetime.is_none() {
            self.lifetime = Some(VmLifetime::new()?);
        }
        Ok(self)
    }

    /// Tests mappings and reservations which userspace must never replace.
    pub(crate) fn driver_range_overlaps(&self, range: Range<u64>) -> bool {
        let Some(lifetime) = self.lifetime.as_ref() else {
            return false;
        };
        let driver = lifetime.driver.lock();
        driver.as_ref().is_some_and(|driver| {
            driver
                .ranges()
                .any(|reserved| range.start < reserved.end && reserved.start < range.end)
        })
    }

    /// Waits before reservation acquisition, allowing healthy retirement to drain.
    pub(crate) fn wait_for_user_map_admission(&self) -> Result {
        let Some(lifetime) = self.lifetime.as_ref() else {
            return Ok(());
        };
        let mut state = lifetime.state.lock();
        let mut remaining = msecs_to_jiffies(ADMISSION_WAIT_MS);
        loop {
            let failed = self.status.as_ref().is_some_and(|status| status.get() != 0);
            if !failed
                && !state.closed
                && (state.blocked || (state.active != 0 && state.quarantined))
                && remaining != 0
            {
                remaining = match lifetime
                    .changed
                    .wait_interruptible_timeout(&mut state, remaining)
                {
                    CondVarTimeoutResult::Signal { .. } => return Err(ERESTARTSYS),
                    CondVarTimeoutResult::Timeout => 0,
                    CondVarTimeoutResult::Woken { jiffies } => jiffies,
                };
                continue;
            }
            if state.closed {
                return Err(ENOENT);
            }
            if failed || state.blocked || (state.active != 0 && state.quarantined) {
                return Err(EIO);
            }
            if !state.draining {
                return Ok(());
            }
            if lifetime.changed.wait_interruptible(&mut state) {
                return Err(ERESTARTSYS);
            }
        }
    }

    /// Reuses the shared active VM handle and residency lease when jobs are already in flight
    /// and the residency gate needs neither restoration nor close handling.
    fn try_retain_active_jobs(&self, lifetime: &Arc<VmLifetime>, count: usize) -> Result<bool> {
        if !lifetime.has_active.load(Ordering::Relaxed)
            || self
                .residency
                .as_ref()
                .is_some_and(|gate| gate.needs_slow_enter())
        {
            return Ok(false);
        }
        let mut state = lifetime.state.lock();
        if state.closed {
            return Err(ENOENT);
        }
        if state.blocked {
            return Err(EIO);
        }
        if state.draining
            || state.active == 0
            || self
                .residency
                .as_ref()
                .is_some_and(|gate| gate.needs_slow_enter())
        {
            return Ok(false);
        }
        state.active = state.active.checked_add(count).ok_or(EOVERFLOW)?;
        Ok(true)
    }

    /// Acquires a job reference without imposing a VM-wide limit on healthy work.
    pub(crate) fn retain_job(&self) -> Result<VmJobGuard> {
        let lifetime = self.lifetime.as_ref().ok_or(EINVAL)?;
        if self.try_retain_active_jobs(lifetime, 1)? {
            return Ok(VmJobGuard {
                lifetime: lifetime.clone(),
            });
        }
        let mut residency = self.enter_residency()?;
        let mut state = lifetime.state.lock();
        loop {
            if state.closed {
                drop(state);
                drop(residency);
                return Err(ENOENT);
            }
            if state.blocked {
                drop(state);
                drop(residency);
                return Err(EIO);
            }
            if !state.draining {
                let next = state.active.checked_add(1).ok_or(EOVERFLOW)?;
                if state.active == 0 {
                    state.active_vm = Some(self.clone());
                    state.active_residency = residency.take();
                    lifetime.has_active.store(true, Ordering::Release);
                }
                state.active = next;
                drop(state);
                // Drop any redundant lease outside lifetime.state to preserve lock order.
                drop(residency);
                return Ok(VmJobGuard {
                    lifetime: lifetime.clone(),
                });
            }
            lifetime.changed.wait(&mut state);
        }
    }

    /// Acquires `count` additional job references under one lifetime lock acquisition.
    pub(crate) fn retain_jobs(&self, count: usize, out: &mut KVVec<VmJobGuard>) -> Result {
        if count == 0 {
            return Ok(());
        }
        let lifetime = self.lifetime.as_ref().ok_or(EINVAL)?;
        out.reserve(count, GFP_KERNEL)?;
        if self.try_retain_active_jobs(lifetime, count)? {
            for _ in 0..count {
                let _ = out.push_within_capacity(VmJobGuard {
                    lifetime: lifetime.clone(),
                });
            }
            return Ok(());
        }
        let mut residency = self.enter_residency()?;
        let mut state = lifetime.state.lock();
        loop {
            if state.closed {
                drop(state);
                drop(residency);
                return Err(ENOENT);
            }
            if state.blocked {
                drop(state);
                drop(residency);
                return Err(EIO);
            }
            if !state.draining {
                let next = state.active.checked_add(count).ok_or(EOVERFLOW)?;
                if state.active == 0 {
                    state.active_vm = Some(self.clone());
                    state.active_residency = residency.take();
                    lifetime.has_active.store(true, Ordering::Release);
                }
                state.active = next;
                drop(state);
                drop(residency);
                for _ in 0..count {
                    let _ = out.push_within_capacity(VmJobGuard {
                        lifetime: lifetime.clone(),
                    });
                }
                return Ok(());
            }
            lifetime.changed.wait(&mut state);
        }
    }

    /// The first job of a submission may wait for a clean VM's quarantine drain.
    pub(crate) fn retain_first_job(&self) -> Result<VmJobGuard> {
        match self.retain_job() {
            Err(error)
                if error == EIO && self.status.as_ref().is_some_and(|status| status.get() == 0) => {
            }
            result => return result,
        }
        let lifetime = self.lifetime.as_ref().ok_or(EINVAL)?;
        let mut remaining = msecs_to_jiffies(ADMISSION_WAIT_MS);
        let mut state = lifetime.state.lock();
        while state.blocked
            && remaining != 0
            && self.status.as_ref().is_some_and(|status| status.get() == 0)
        {
            remaining = match lifetime
                .changed
                .wait_interruptible_timeout(&mut state, remaining)
            {
                CondVarTimeoutResult::Signal { .. } => return Err(ERESTARTSYS),
                CondVarTimeoutResult::Timeout => 0,
                CondVarTimeoutResult::Woken { jiffies } => jiffies,
            };
        }
        drop(state);
        self.retain_job()
    }

    /// Called only after the GPUVM exec/reservation locks have been acquired.
    pub(super) fn mapping_commit(&self) -> Result<Option<MappingCommit>> {
        let Some(lifetime) = self.lifetime.as_ref() else {
            return Ok(None);
        };
        let mut state = lifetime.state.lock();
        if state.closed {
            return Err(ENOENT);
        }
        if state.blocked {
            return Err(EIO);
        }
        state.commits = state.commits.checked_add(1).ok_or(EOVERFLOW)?;
        Ok(Some(MappingCommit {
            lifetime: lifetime.clone(),
        }))
    }

    /// Reserves cleanup bookkeeping before a batch starts committing leaves.
    pub(crate) fn reserve_deferred_user_unmaps(&self, count: usize) -> Result {
        if let Some(lifetime) = self.lifetime.as_ref() {
            lifetime.state.lock().unmaps.reserve(count, GFP_KERNEL)?;
        }
        Ok(())
    }

    pub(super) fn defer_bind_batch(
        &self,
        batch: &mut PreparedUserBindBatch<'_>,
        start: usize,
    ) -> Result<bool> {
        use super::bind::PreparedUserBindOp;
        let Some(lifetime) = self.lifetime.as_ref() else {
            return Ok(false);
        };
        loop {
            let gen = {
                let state = lifetime.state.lock();
                if !state.blocked {
                    return Ok(false);
                }
                if state.closed {
                    return Err(ENOENT);
                }
                if batch
                    .ops
                    .iter()
                    .skip(start)
                    .any(|op| matches!(op, PreparedUserBindOp::Map(_)))
                {
                    return Err(EIO);
                }
                if !state.quarantined {
                    return Err(EBUSY);
                }
                state.quarantine_gen
            };

            // Reserve a split charge before accepting any deferred hole-punch unmap so
            // drain_mappings() never hits ENOMEM after VM_BIND returned 0 and quarantined
            // unmaps cannot bypass client/device limits. While quarantined, maps cannot
            // commit, so any unmap that can split at drain time is already strictly inside
            // an existing GPUVA here.
            if let Some(client) = self.memory_client() {
                let inner = self.gpuvm.lock_inner();
                for op in batch.ops.iter_mut().skip(start) {
                    if let PreparedUserBindOp::Unmap(unmap) = op {
                        if inner.range_strictly_inside_va(unmap.iova, unmap.size, |va| {
                            va.data()._charge.is_some()
                        }) {
                            unmap.resources.reserve_split_charge(Some(client))?;
                        }
                    }
                }
            }

            let mut state = lifetime.state.lock();
            if !state.blocked {
                return Ok(false);
            }
            if state.closed {
                return Err(ENOENT);
            }
            if !state.quarantined {
                return Err(EBUSY);
            }
            if state.quarantine_gen != gen {
                continue;
            }
            // Reserve before accepting any range, so a deferred batch is accepted whole.
            state.unmaps.reserve(batch.ops.len() - start, GFP_KERNEL)?;
            // Transfer the preallocated split nodes (and any reserved split charge)
            // along with each accepted range. Already-committed prefix operations
            // must not be replayed: their nodes may have been consumed and another
            // binding may now occupy the range.
            for op in batch.ops.drain(start..) {
                if let PreparedUserBindOp::Unmap(unmap) = op {
                    if !state
                        .unmaps
                        .iter()
                        .any(|old| old.iova == unmap.iova && old.size == unmap.size)
                    {
                        state.unmaps.push(unmap, GFP_KERNEL)?;
                    }
                }
            }
            drop(state);
            return Ok(true);
        }
    }

    /// Returns true if a quarantined owner requires this unmap to be deferred.
    pub(super) fn defer_unmap(&self, iova: u64, size: u64) -> Result<bool> {
        let Some(lifetime) = self.lifetime.as_ref() else {
            return Ok(false);
        };
        let mut prepared: Option<bind::PreparedUserUnmap> = None;
        loop {
            let gen = {
                let state = lifetime.state.lock();
                if state.closed {
                    return Err(ENOENT);
                }
                if !state.blocked {
                    return Ok(false);
                }
                if !state.quarantined {
                    return Err(EBUSY);
                }
                if state
                    .unmaps
                    .iter()
                    .any(|old| old.iova == iova && old.size == size)
                {
                    return Ok(true);
                }
                state.quarantine_gen
            };

            let unmap = match prepared.as_mut() {
                Some(unmap) => unmap,
                None => prepared.insert(self.prepare_user_unmap(iova, size)?),
            };
            if let Some(client) = self.memory_client() {
                let inner = self.gpuvm.lock_inner();
                if inner.range_strictly_inside_va(iova, size, |va| va.data()._charge.is_some()) {
                    unmap.resources.reserve_split_charge(Some(client))?;
                }
            }

            let mut state = lifetime.state.lock();
            if state.closed {
                return Err(ENOENT);
            }
            if !state.blocked {
                return Ok(false);
            }
            if !state.quarantined {
                return Err(EBUSY);
            }
            if state.quarantine_gen != gen {
                continue;
            }
            if !state
                .unmaps
                .iter()
                .any(|old| old.iova == iova && old.size == size)
            {
                if let Some(unmap) = prepared.take() {
                    state.unmaps.push(unmap, GFP_KERNEL)?;
                }
            }
            return Ok(true);
        }
    }

    /// Defers handle-close cleanup while any accepted job can still use the BO.
    pub(crate) fn drop_mappings(&self, gem: &gem::Object) -> Result {
        let Some(lifetime) = self.lifetime.as_ref() else {
            return self.drop_mappings_now(gem);
        };
        let mut state = lifetime.state.lock();
        let bind_sequence = self.current_bind_sequence();
        if let Some(object) = state.objects.iter_mut().find(|object| {
            core::ptr::eq(&*object.gem, gem)
        }) {
            object.bind_sequence = object.bind_sequence.max(bind_sequence);
        } else {
            state.objects.push(ClosedObject {
                gem: gem.into(),
                bind_sequence,
            }, GFP_KERNEL)?;
        }
        if state.active != 0 || state.draining {
            return Ok(());
        }
        state.draining = true;
        drop(state);
        self.drain_mappings(lifetime);
        Ok(())
    }

    /// Closes admission permanently and preserves mappings referenced by accepted jobs.
    pub(crate) fn unmap_user_ranges(&self, user: Range<u64>, kernel: Range<u64>) -> Result {
        if let Some(lifetime) = self.lifetime.as_ref() {
            let mut state = lifetime.state.lock();
            state.blocked = true;
            while state.commits != 0 {
                lifetime.changed.wait(&mut state);
            }
            state.closed = true;
            lifetime.closed.store(true, Ordering::Release);
            if state.active != 0 {
                state.close_ranges = Some((user, kernel));
                return Ok(());
            }
        }
        self.unmap_user_ranges_now(user, kernel)
    }

    fn unmap_user_ranges_now(&self, user: Range<u64>, _kernel: Range<u64>) -> Result {
        let _residency = self.enter_retirement_residency();
        // User mappings alone have GPUVA nodes. Kernel and driver aliases use
        // mm::Node and are untouched; GPUVM's embedded kernel cutout is skipped.
        // Closed admission and zero accepted jobs make whole-node teardown safe.
        let mut inner = self.gpuvm.lock_inner();
        let result = inner.with_deferred_tlbi(|inner| inner.unmap_all(VmInner::unmap_gpuva));
        if result.is_ok() {
            self.untrack_shared_range(user.start, user.end - user.start);
        }
        drop(inner);
        // Final GEM/SG-table destruction may acquire reservations itself.
        self.bo_deferred_cleanup();
        result
    }
}

impl Drop for VmJobGuard {
    fn drop(&mut self) {
        let mut state = self.lifetime.state.lock();
        state.active -= 1;
        if state.active != 0 {
            return;
        }
        self.lifetime.has_active.store(false, Ordering::Release);
        // Retain the residency lease after `vm` drops, matching the previous struct order.
        let _residency = state.active_residency.take();
        let Some(vm) = state.active_vm.take() else {
            return;
        };
        // Healthy last-job release need not close mapping/job admission when
        // there is no accepted cleanup to drain. Keep every recovery, close,
        // in-progress commit and failed-cleanup path on the existing drain.
        if !state.blocked
            && !state.quarantined
            && !state.draining
            && !state.closed
            && !state.cleanup_failed
            && state.commits == 0
            && state.close_ranges.is_none()
            && state.unmaps.is_empty()
            && state.objects.is_empty()
            && vm.status.as_ref().is_some_and(|status| {
                status.get() == 0 && status.reported_error() == 0
            })
        {
            drop(state);
            // The C deferred list is independent of the queues above. Its
            // GEM puts may sleep/reenter; run after unlocking, while this
            // job guard still retains the VM and its residency lease.
            vm.bo_deferred_cleanup();
            return;
        }
        state.draining = true;
        drop(state);
        vm.drain_mappings(&self.lifetime);
    }
}

impl Vm {
    fn drain_unmaps(&self, unmaps: &mut [bind::PreparedUserUnmap]) -> Result {
        if unmaps.is_empty() {
            return Ok(());
        }
        let mut inner = self.gpuvm.lock_inner();
        inner.with_deferred_tlbi(|inner| {
            let mut first_error = None;
            for unmap in unmaps {
                if let Err(error) = self.unmap_prepared_locked(inner, unmap) {
                    // Keep retiring accepted ranges after a failed one.
                    first_error.get_or_insert(error);
                }
            }
            first_error.map_or(Ok(()), Err)
        })
    }

    /// Admission stays closed to new jobs while the exec lock is acquired for cleanup.
    /// Recheck queued cleanup and reopen under the same lock used to append it.
    fn drain_mappings(&self, lifetime: &VmLifetime) {
        let _residency = self.enter_retirement_residency();
        let mut state = lifetime.state.lock();
        let mut failure = None;
        loop {
            let close = state.close_ranges.take();
            let mut unmaps = core::mem::take(&mut state.unmaps);
            let objects = core::mem::take(&mut state.objects);
            drop(state);
            if let Some((user, kernel)) = close {
                if let Err(error) = self.unmap_user_ranges_now(user, kernel) {
                    failure.get_or_insert(error);
                    pr_err!("MMU: deferred VM close failed\n");
                }
            } else if let Err(error) = self.drain_unmaps(&mut unmaps) {
                failure.get_or_insert(error);
                pr_err!("MMU: deferred user unmap failed\n");
            }
            drop(unmaps);
            for object in objects {
                if let Err(error) = self.drop_mappings_before(&object.gem, object.bind_sequence) {
                    failure.get_or_insert(error);
                    pr_err!("MMU: deferred object unmap failed\n");
                }
            }
            state = lifetime.state.lock();
            if state.close_ranges.is_some() || !state.unmaps.is_empty() || !state.objects.is_empty()
            {
                continue;
            }
            state.quarantined = false;
            state.draining = false;
            if let Some(error) = failure {
                // Cleanup is allocation-free for accepted ranges and has a
                // whole-node low-memory fallback for objects. An unexpected
                // invariant error must not reopen admission over stale leaves.
                // GPUVA owners retain backing until final VM close; report the
                // terminal failure instead of silently discarding its outcome.
                state.blocked = true;
                state.cleanup_failed = true;
                if let Some(status) = &self.status {
                    status.record(error);
                }
            } else if !state.closed && !state.cleanup_failed {
                state.blocked = false;
            }
            drop(state);
            lifetime.changed.notify_all();
            break;
        }
        self.bo_deferred_cleanup();
    }
}
