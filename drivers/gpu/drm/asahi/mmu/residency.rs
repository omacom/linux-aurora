// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Pressure-only backing residency for idle G17 user VMs.
//!
//! This gate protects backing/address preparation as well as accepted jobs.
//! Its writer never waits for active readers: reclaim skips the VM instead.

use super::*;
use kernel::drm::gem::BaseObject;
use kernel::{new_condvar, sync::CondVar};

/// Re-evicting backing that a job just had to restore only repeats the
/// restoration. After a restore, reclaim of this VM pauses for a backoff
/// proportional to what the restore cost, within these bounds.
const RESTORE_BACKOFF_MIN_NS: u64 = 1_000_000_000;
const RESTORE_BACKOFF_MAX_NS: u64 = 30_000_000_000;
const RESTORE_BACKOFF_FACTOR: u64 = 16;
/// A VM whose last job, binding or other residency user ended (or which was
/// created) more recently than this is in use: a submitting or loading client
/// would restore whatever reclaim released, synchronously in its next job.
const RECLAIM_QUIET_NS: u64 = 2000000000;

kernel::sync::global_lock! {
    // SAFETY: Module initialization initializes this lock before registering adapters.
    unsafe(uninit) static IDLE_VMS: Mutex<KVec<usize>> = KVec::new();
}

/// Initializes the list of VMs whose idle backing [`evict_idle`] may release.
///
/// # Safety
///
/// Called exactly once per module instance, before any VM is created.
pub(crate) unsafe fn init() {
    // SAFETY: The module initializer establishes the single-call ordering above.
    unsafe { IDLE_VMS.init() };
}

/// When [`evict_idle`] looks for idle backing again (monotonic nanoseconds).
static NEXT_LOOK: AtomicU64 = AtomicU64::new(0);

/// When to look again after a look at `now` that left `missing` of the pages it was asked for.
///
/// A look visits every mapping of every user VM and holds a VM's reservation meanwhile. While
/// everything held is in use, the binds of a client past the ceiling would each repeat it for
/// nothing. A VM in use is not idle before [`RECLAIM_QUIET_NS`] after its last job, so binds that
/// follow within that time populate right away.
fn next_look(now: u64, missing: usize) -> u64 {
    match missing {
        0 => 0,
        _ => now.saturating_add(RECLAIM_QUIET_NS),
    }
}

/// Releases up to `bytes` of the idle backing of every user VM, as the first of a VM's
/// shrinkers would under memory pressure: for population past the ceiling on held memory
/// (`memacct::Ledger::populate`). Objects userspace asked to keep resident stay: the ceiling
/// only starts eviction, and only reclaim that nothing else relieves releases those.
pub(crate) fn evict_idle(bytes: u64) {
    if now_ns() < NEXT_LOOK.load(Ordering::Relaxed) {
        return;
    }
    let mut target =
        usize::try_from(bytes.div_ceil(kernel::page::PAGE_SIZE as u64)).unwrap_or(usize::MAX);
    let Some(owners) = IDLE_VMS.try_lock() else { return };
    // The check above keeps a bind within the quiet time off the lock. It can be stale by now:
    // another bind may have looked, come up short and set the time under the lock meanwhile.
    if now_ns() < NEXT_LOOK.load(Ordering::Relaxed) {
        return;
    }
    for &owner in owners.iter() {
        if target == 0 {
            break;
        }
        // SAFETY: A shrinker owner leaves the list, under this lock, before it is freed.
        let owner = unsafe { &*(owner as *const VmShrinker) };
        target = target.saturating_sub(owner.vm.reclaim_idle_pages(target, false));
    }
    NEXT_LOOK.store(next_look(now_ns(), target), Ordering::Relaxed);
}

/// `DRM_ASAHI_FEATURE_IDLE_VM_RECLAIM` for a backend whose user VMs have idle reclaim (a
/// residency gate and shrinkers): a user VM bind that populates past the ceiling on held memory
/// evicts idle backing first ([`evict_idle`]). Without a ceiling (`held_limit` 0) it never does.
pub(crate) fn idle_vm_reclaim_feature() -> u64 {
    idle_vm_reclaim_feature_for(
        crate::memacct::LEDGER
            .held_limit
            .load(core::sync::atomic::Ordering::Relaxed),
    )
}

fn idle_vm_reclaim_feature_for(held_limit: u64) -> u64 {
    if held_limit != 0 {
        kernel::uapi::DRM_ASAHI_FEATURE_IDLE_VM_RECLAIM as u64
    } else {
        0
    }
}

#[kernel::macros::kunit_tests(asahi_idle_vm_reclaim_feature)]
mod feature_tests {
    use super::*;

    #[test]
    fn a_look_that_came_up_short_is_not_repeated_at_once() {
        assert_eq!(next_look(5, 0), 0);
        assert_eq!(next_look(5, 1), 5 + RECLAIM_QUIET_NS);
        assert_eq!(next_look(u64::MAX, 1), u64::MAX);
    }

    #[test]
    fn reported_only_with_a_ceiling() {
        assert_eq!(idle_vm_reclaim_feature_for(1 << 30), 1 << 49);
        assert_eq!(idle_vm_reclaim_feature_for(0), 0);
    }

    #[test]
    fn slow_enter_mirrors_evicted_and_closed_transitions() {
        let gate = Gate::new().unwrap();
        assert!(!gate.needs_slow_enter());

        let lease = Gate::enter(&gate, || Ok(())).unwrap();
        assert!(!gate.needs_slow_enter());

        gate.note_evicted();
        assert!(gate.needs_slow_enter());
        drop(lease);
        assert!(gate.needs_slow_enter());

        let mut restored = 0usize;
        let lease = Gate::enter(&gate, || {
            restored += 1;
            Ok(())
        })
        .unwrap();
        assert_eq!(restored, 1);
        assert!(!gate.needs_slow_enter());
        drop(lease);

        gate.close();
        assert!(gate.needs_slow_enter());
        assert!(matches!(Gate::enter(&gate, || Ok(())), Err(ENOENT)));
    }

    #[test]
    fn metadata_entry_succeeds_while_lease_held_after_note_evicted() {
        let gate = Gate::new().unwrap();
        let active = Gate::enter(&gate, || Ok(())).unwrap();

        gate.note_evicted();
        assert!(gate.needs_slow_enter());

        // Kernel arena mappings may run while a job already holds a residency lease;
        // metadata entry must proceed without waiting for users == 0 or restoring.
        let meta = Gate::enter_metadata(&gate).unwrap();
        assert!(Gate::try_reclaim(&gate).is_none());
        drop(meta);
        drop(active);

        let mut restored = 0usize;
        let _lease = Gate::enter(&gate, || {
            restored += 1;
            Ok(())
        })
        .unwrap();
        assert_eq!(restored, 1);
    }
}

fn now_ns() -> u64 {
    <kernel::time::Monotonic as kernel::time::ClockSource>::ktime_get() as u64
}

#[derive(Default)]
struct State {
    users: usize,
    busy: bool,
    evicted: bool,
    closed: bool,
    /// Monotonic time the last restoration finished and its duration.
    restored_at: u64,
    restore_cost: u64,
    /// Monotonic time the last residency user (job, binding, retirement)
    /// released its lease; the gate's creation time before the first one.
    last_active: u64,
}

impl State {
    /// Reclaim skips a VM that is in use, was recently used or recently restored.
    fn reclaim_deferred(&self, now: u64) -> bool {
        if now.saturating_sub(self.last_active) < RECLAIM_QUIET_NS {
            return true;
        }
        if self.restored_at == 0 {
            return false;
        }
        let backoff = self
            .restore_cost
            .saturating_mul(RESTORE_BACKOFF_FACTOR)
            .clamp(RESTORE_BACKOFF_MIN_NS, RESTORE_BACKOFF_MAX_NS);
        now.saturating_sub(self.restored_at) < backoff
    }
}

#[pin_data]
pub(crate) struct Gate {
    #[pin]
    state: Mutex<State>,
    /// Lock-free mirror of `state.closed || state.busy || state.evicted`, updated
    /// under `state` so active jobs can fast-path without locking the gate.
    slow_enter: AtomicBool,
    #[pin]
    ready: CondVar,
}

pub(crate) struct Lease {
    gate: Arc<Gate>,
}

pub(crate) struct Reclaim {
    gate: Arc<Gate>,
    changed: bool,
}

impl Gate {
    pub(crate) fn new() -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                state <- new_mutex!(
                    State { last_active: now_ns(), ..State::default() },
                    "Aurora residency"
                ),
                slow_enter: AtomicBool::new(false),
                ready <- new_condvar!("Aurora residency ready"),
            }),
            GFP_KERNEL,
        )
    }

    fn update_slow_enter(&self, state: &State) {
        self.slow_enter.store(
            state.closed || state.busy || state.evicted,
            Ordering::Release,
        );
    }

    /// Returns whether entering residency requires the gate lock (closed, busy, or evicted).
    pub(super) fn needs_slow_enter(&self) -> bool {
        self.slow_enter.load(Ordering::Acquire)
    }

    /// Only a previous pressure eviction can cause restoration or waiting.
    pub(crate) fn enter(gate: &Arc<Self>, mut restore: impl FnMut() -> Result) -> Result<Lease> {
        loop {
            let mut state = gate.state.lock();
            if state.closed {
                return Err(ENOENT);
            }
            while state.busy {
                if gate.ready.wait_interruptible(&mut state) {
                    return Err(ERESTARTSYS);
                }
            }
            if state.closed {
                return Err(ENOENT);
            }
            if !state.evicted {
                state.users = state.users.checked_add(1).ok_or(EOVERFLOW)?;
                return Ok(Lease { gate: gate.clone() });
            }
            // Binding edits can add mappings or retire invalidated GPUVAs
            // without restoring the rest of the VM. Wait for those mutations
            // before walking the authoritative logical bindings for restoration.
            if state.users != 0 {
                if gate.ready.wait_interruptible(&mut state) {
                    return Err(ERESTARTSYS);
                }
                continue;
            }
            // No new reader can enter until every retained mapping is restored.
            state.busy = true;
            gate.update_slow_enter(&state);
            drop(state);
            let started = now_ns();
            let result = restore();
            let mut state = gate.state.lock();
            state.busy = false;
            if result.is_ok() {
                state.evicted = false;
                let now = now_ns();
                state.restored_at = now;
                state.restore_cost = now.saturating_sub(started);
            }
            gate.update_slow_enter(&state);
            drop(state);
            gate.ready.notify_all();
            result?;
        }
    }

    pub(crate) fn enter_metadata(gate: &Arc<Self>) -> Result<Lease> {
        let mut state = gate.state.lock();
        while state.busy {
            if gate.ready.wait_interruptible(&mut state) {
                return Err(ERESTARTSYS);
            }
        }
        if state.closed {
            return Err(ENOENT);
        }
        state.users = state.users.checked_add(1).ok_or(EOVERFLOW)?;
        Ok(Lease { gate: gate.clone() })
    }

    /// Retirement of an already closed handle may outlive the file's VM.
    /// A closed gate excludes every new reclaimer and restorer, so no lease
    /// is necessary then. Otherwise serialize metadata removal with restoration.
    pub(super) fn enter_retirement(gate: &Arc<Self>) -> Option<Lease> {
        let mut state = gate.state.lock();
        while state.busy {
            gate.ready.wait(&mut state);
        }
        if state.closed {
            return None;
        }
        state.users += 1;
        Some(Lease { gate: gate.clone() })
    }

    /// Direct reclaim cannot block on a job, another reclaimer or restoration.
    /// A prior partial eviction does not exclude another scan: the VM may
    /// still retain eligible BOs after satisfying a previous scan target.
    /// The busy gate continues to exclude restoration and metadata changes.
    pub(crate) fn try_reclaim(gate: &Arc<Self>) -> Option<Reclaim> {
        let mut state = gate.state.try_lock()?;
        if state.users != 0 || state.busy || state.closed || state.reclaim_deferred(now_ns()) {
            return None;
        }
        state.busy = true;
        gate.update_slow_enter(&state);
        Some(Reclaim {
            gate: gate.clone(),
            changed: false,
        })
    }

    pub(crate) fn close(&self) {
        let mut state = self.state.lock();
        state.closed = true;
        self.update_slow_enter(&state);
        while state.busy {
            self.ready.wait(&mut state);
        }
    }

    pub(crate) fn idle(&self) -> bool {
        self.state.try_lock().is_some_and(|state| {
            state.users == 0
                && !state.busy
                && !state.closed
                && !state.reclaim_deferred(now_ns())
        })
    }

    /// Pressure reclaim released this VM's backing and no user has entered
    /// since: its next job restores first. Never blocks; a contended gate
    /// reads as not evicted.
    pub(crate) fn evicted(&self) -> bool {
        self.state
            .try_lock()
            .is_some_and(|state| state.evicted && !state.busy && state.users == 0)
    }

    /// A page-table mutation happened outside a `Reclaim` (the purge path runs
    /// on busy VMs). The next `enter` restores every INVALIDATED mapping.
    pub(crate) fn note_evicted(&self) {
        let mut state = self.state.lock();
        state.evicted = true;
        self.update_slow_enter(&state);
    }
}

impl Reclaim {
    /// Call before the first page-table mutation, including fallible unmaps.
    pub(crate) fn mark_changed(&mut self) {
        self.changed = true;
    }
}

impl Drop for Reclaim {
    fn drop(&mut self) {
        let mut state = self.gate.state.lock();
        state.evicted |= self.changed;
        state.busy = false;
        self.gate.update_slow_enter(&state);
        drop(state);
        self.gate.ready.notify_all();
    }
}

impl Drop for Lease {
    fn drop(&mut self) {
        let mut state = self.gate.state.lock();
        debug_assert!(state.users != 0);
        state.users -= 1;
        if state.users == 0 {
            state.last_active = now_ns();
            drop(state);
            self.gate.ready.notify_all();
        }
    }
}

/// Registration lifetime belongs to the file's VM handle, not the VM clone
/// retained by the callback. Unregister synchronously before dropping the clone.
///
/// A VM has two shrinkers. The first purges advised contents and releases the
/// idle objects userspace did not ask to keep, in step with the rest of
/// reclaim. The second releases the objects userspace asked to keep resident
/// (DRM_IOCTL_ASAHI_GEM_RESIDENCY) as well, after the others, and the shrinker
/// core calls its scan only for a pass that is to scan everything it counted:
/// see `KEPT_BATCH`.
///
/// Neither is memcg-aware: reclaim inside a memory cgroup below the root does
/// not call them, so only reclaim on behalf of the whole system releases GPU
/// memory. Both release idle backing only of a VM that passes the gate's
/// test (`Gate::try_reclaim`): no lease held, none released for
/// `RECLAIM_QUIET_NS`, and the backoff after a restoration over. Userspace's
/// request to keep an object is thus an order among the objects that these
/// shrinkers may release, and no more.
pub(crate) struct VmShrinker {
    vm: crate::mmu::Vm,
    raw: *mut kernel::bindings::shrinker,
    kept: *mut kernel::bindings::shrinker,
}

/// The batch of the shrinker of kept objects: more than a scan target can be.
///
/// The shrinker core scans a shrinker when the target it worked out reaches the
/// batch, or reaches everything the shrinker counted. The target is the count
/// scaled down by the reclaim priority (at most twice the count, at the last
/// priority), so with this batch only the second case is left: the target of
/// the last two of the thirteen priorities, or of the last three once scans
/// deferred by earlier passes have built up. A pass at an earlier priority
/// does not scan kept objects.
///
/// Reclaim works down the priorities only as far as it must to free what it
/// was asked for. It comes to the last ones when the page cache, the other
/// shrinkers and this VM's first one did not give that much at the
/// priorities before: under memory pressure that nothing else relieves, and
/// also for a request that names more than the system has to spare (a reclaim
/// request to the root memory cgroup, say). Dropping the slab caches
/// (`drop_caches`) runs every shrinker at the last priority at once.
const KEPT_BATCH: kernel::ffi::c_long = kernel::ffi::c_long::MAX;

// SAFETY: shrinker core serializes registration lifetime; callback VM operations
// use its residency/reservation locks. raw is never dereferenced after free.
unsafe impl Send for VmShrinker {}
// SAFETY: Shared callbacks use the VM's residency/reservation locks. The
// registration remains live until shrinker_free has drained all callbacks.
unsafe impl Sync for VmShrinker {}

impl VmShrinker {
    pub(crate) fn new(vm: &crate::mmu::Vm) -> Result<KBox<Self>> {
        let mut owner = KBox::new(
            Self {
                vm: vm.clone(),
                raw: core::ptr::null_mut(),
                kept: core::ptr::null_mut(),
            },
            GFP_KERNEL,
        )?;
        // SAFETY: The format is static and has no format arguments.
        let raw =
            unsafe { kernel::bindings::shrinker_alloc(0, c_str!("aurora-idle-vm").as_char_ptr()) };
        if raw.is_null() {
            return Err(ENOMEM);
        }
        owner.raw = raw;
        // SAFETY: As above.
        let kept =
            unsafe { kernel::bindings::shrinker_alloc(0, c_str!("aurora-kept-vm").as_char_ptr()) };
        if kept.is_null() {
            return Err(ENOMEM);
        }
        owner.kept = kept;
        // SAFETY: Newly allocated/unregistered shrinkers are exclusively owned. The
        // shrinker of kept objects is registered second: a reclaim pass that reaches it
        // has asked this VM's first shrinker before.
        unsafe {
            (*raw).count_objects = Some(Self::count);
            (*raw).scan_objects = Some(Self::scan);
            (*raw).private_data = core::ptr::from_ref(&*owner).cast_mut().cast();
            (*raw).seeks = 2;
            (*raw).batch = 256;
            (*kept).count_objects = Some(Self::count_kept);
            (*kept).scan_objects = Some(Self::scan_kept);
            (*kept).private_data = core::ptr::from_ref(&*owner).cast_mut().cast();
            (*kept).seeks = 2;
            (*kept).batch = KEPT_BATCH;
            kernel::bindings::shrinker_register(raw);
            kernel::bindings::shrinker_register(kept);
        }
        IDLE_VMS
            .lock()
            .push(core::ptr::from_ref(&*owner) as usize, GFP_KERNEL)?;
        Ok(owner)
    }

    /// Count reclaimable pages.
    ///
    /// # Safety
    ///
    /// `raw` must be this owner's live registered shrinker. The core must
    /// retain its private data until the callback returns.
    unsafe extern "C" fn count(
        raw: *mut kernel::bindings::shrinker,
        _sc: *mut kernel::bindings::shrink_control,
    ) -> kernel::ffi::c_ulong {
        // SAFETY: The registration owns this stable allocation until callbacks drain.
        let owner = unsafe { &*((*raw).private_data as *const Self) };
        owner.vm.idle_reclaim_count(false)
    }

    /// Count the reclaimable pages of the objects userspace asked to keep resident.
    ///
    /// # Safety
    ///
    /// As for [`Self::count`].
    unsafe extern "C" fn count_kept(
        raw: *mut kernel::bindings::shrinker,
        _sc: *mut kernel::bindings::shrink_control,
    ) -> kernel::ffi::c_ulong {
        // SAFETY: The registration owns this stable allocation until callbacks drain.
        let owner = unsafe { &*((*raw).private_data as *const Self) };
        owner.vm.idle_reclaim_count(true)
    }

    /// Reclaim idle pages.
    ///
    /// # Safety
    ///
    /// `raw` must be this owner's live registered shrinker, and `sc` must
    /// point to the initialized control supplied by the shrinker core.
    unsafe extern "C" fn scan(
        raw: *mut kernel::bindings::shrinker,
        sc: *mut kernel::bindings::shrink_control,
    ) -> kernel::ffi::c_ulong {
        // SAFETY: Both pointers are supplied by the registered shrinker core.
        let owner = unsafe { &*((*raw).private_data as *const Self) };
        // SAFETY: The shrinker core supplies a live initialized control.
        let target = unsafe { (*sc).nr_to_scan };
        owner.vm.reclaim_idle_pages(target, false)
    }

    /// Reclaim idle pages for a pass that scans everything: the objects userspace asked to
    /// keep resident too, after the others.
    ///
    /// # Safety
    ///
    /// As for [`Self::scan`].
    unsafe extern "C" fn scan_kept(
        raw: *mut kernel::bindings::shrinker,
        sc: *mut kernel::bindings::shrink_control,
    ) -> kernel::ffi::c_ulong {
        // SAFETY: Both pointers are supplied by the registered shrinker core.
        let owner = unsafe { &*((*raw).private_data as *const Self) };
        // SAFETY: The shrinker core supplies a live initialized control.
        let target = unsafe { (*sc).nr_to_scan };
        owner.vm.reclaim_idle_pages(target, true)
    }
}

impl Drop for VmShrinker {
    fn drop(&mut self) {
        let this = core::ptr::from_ref(&*self) as usize;
        IDLE_VMS.lock().retain(|owner| *owner != this);
        for raw in [self.kept, self.raw] {
            if !raw.is_null() {
                // SAFETY: This owns the sole registration; free drains callbacks
                // before the embedded VM and callback private_data can disappear.
                unsafe { kernel::bindings::shrinker_free(raw) };
            }
        }
    }
}

/// Only uncached aliases can use reclaim's direct leaf removal. The private
/// reservation excludes mapping changes until backing release. The GEM mutex
/// protects the alias list and must not block a pressure scan.
fn reclaimable_aliases(
    _reservation: &gpuvm::PrivateGpuVmGuard<'_, VmInner>,
    bo: &gpuvm::GpuVmBo<VmInner>,
) -> bool {
    use kernel::bindings;

    // SAFETY: The private BO and its GEM object are retained by the linked VAs.
    let (list, mutex) = unsafe {
        let raw = bo.as_raw();
        (
            &raw const (*raw).list.gpuva,
            &raw mut (*(*raw).obj).gpuva.lock,
        )
    };
    // SAFETY: This is the initialized GEM GPUVA mutex and holds no Rust data.
    let Some(_lock) = (unsafe { kernel::sync::Mutex::<()>::from_raw(mutex) }).try_lock() else {
        return false;
    };
    // SAFETY: The mutex protects the list links, and the reservation protects flags.
    unsafe {
        let mut node = (*list).next;
        while node != list.cast_mut() {
            let va = kernel::container_of!(node, bindings::drm_gpuva, gem.entry);
            if (*va).flags & GPUVA_CACHED != 0 {
                return false;
            }
            node = (*node).next;
        }
    }
    true
}

impl Vm {
    pub(crate) fn close_idle_reclaim(&self) {
        if let Some(gate) = self.residency.as_ref() {
            gate.close();
        }
    }

    pub(crate) fn residency_reclaim_enabled(&self) -> bool {
        self.residency.is_some()
    }

    /// The residency gate of a user VM, for observers that must not keep the VM.
    pub(crate) fn residency_gate(&self) -> Option<Arc<Gate>> {
        self.residency.clone()
    }

    pub(super) fn enter_residency_metadata(&self) -> Result<Option<Lease>> {
        self.residency
            .as_ref()
            .map(Gate::enter_metadata)
            .transpose()
    }

    pub(super) fn enter_residency(&self) -> Result<Option<Lease>> {
        self.residency
            .as_ref()
            .map(|gate| Gate::enter(gate, || self.restore_idle_pages()))
            .transpose()
    }

    /// The pages reclaim could release now: with `kept`, those of the idle objects userspace
    /// asked to keep resident; without, those of the other idle objects and of every object
    /// whose contents userspace advised away, kept or not.
    pub(crate) fn idle_reclaim_count(&self, kept: bool) -> usize {
        let Some(gate) = self.residency.as_ref() else {
            return 0;
        };
        if self
            .status
            .as_ref()
            .is_none_or(|status| status.get() != 0)
        {
            return 0;
        }
        let idle = gate.idle();
        let Some(mut inner) = self.gpuvm.try_lock_private() else {
            return 0;
        };
        let mut pages = 0usize;
        // SAFETY: Counting changes no logical mapping/list. Private BOs share
        // this reservation; linked aliases retain their borrowed BO and GEM.
        let _ = unsafe { inner.for_each_private_bo(|inner, bo| {
            let object = bo.obj();
            // Count retained backing on idle VMs, including pages that CPU faults populated
            // after idle reclaim released the table, and purgeable contents even if it did.
            // Never wait on the BO mutex under resv.
            let Some(segments) = bo.data().segments.try_lock() else { return Ok(true); };
            let advised = object.madv_locked() > 0;
            let resident = object.resident_pages_locked();
            let releasable = if segments.is_some() {
                object.sole_sg_lease_releasable_locked()
            } else {
                (advised || resident != 0) && object.unleased_pages_releasable_locked()
            };
            let counted = if advised {
                !kept
            } else {
                idle && object.keep_resident() == kept
            };
            if object.idle_reclaim_candidate()
                && counted
                && releasable
                && reclaimable_aliases(inner, bo)
            {
                pages = pages.saturating_add(if advised {
                    object.size() / kernel::page::PAGE_SIZE
                } else {
                    resident
                });
            }
            Ok(true)
        }) };

        pages
    }

    /// Discard the backing of objects userspace marked DONTNEED. This needs
    /// only the VM reservation: binding edits and restoration hold it too,
    /// and the advice guarantees no pending or future GPU reference until
    /// the next WILLNEED. Purged mappings stay INVALIDATED until unbound.
    fn purge_advised_pages(&self, target: usize) -> usize {
        let Some(gate) = self.residency.as_ref() else {
            return 0;
        };
        if self
            .status
            .as_ref()
            .is_none_or(|status| status.get() != 0)
        {
            return 0;
        }
        let Some(mut inner) = self.gpuvm.try_lock_private() else {
            return 0;
        };
        let uat = inner.uat_inner.clone();
        let Some(shared) = uat.shared.try_lock() else {
            return 0;
        };
        let contexts = shared.contexts_naming_root(inner.ttb(), inner.uat_inner.m4_adopted);
        let mut purged = 0usize;
        // SAFETY: The private reservation excludes binding edits and restoration.
        // Callbacks change PTEs/flags only; all aliases stay linked.
        let _ = unsafe { inner.for_each_private_bo(|inner, bo| {
            if purged >= target { return Ok(false); }
            let object = bo.obj();
            if !object.idle_reclaim_candidate()
                || object.madv_locked() <= 0
                || !reclaimable_aliases(inner, bo)
            {
                return Ok(true);
            }
            {
                let Some(segments) = bo.data().segments.try_lock() else { return Ok(true); };
                let releasable = if segments.is_some() {
                    object.sole_sg_lease_releasable_locked()
                } else {
                    object.unleased_pages_releasable_locked()
                };
                if !releasable { return Ok(true); }
            }
            // Any mutation that does not end in a completed purge leaves
            // INVALIDATED aliases with cleared PTEs while madv stays >= 0, so
            // the next WILLNEED would report the contents retained. Record the
            // eviction so the gate restores those aliases before the next job.
            let mut mutated = false;
            let invalidated = inner.invalidate_private_bo_mappings(bo, |inner, start, range| {
                mutated = true;
                let end = start.checked_add(range).ok_or(EOVERFLOW)?;
                let _change = inner.mapping_mutation();
                inner.page_table.discard_partial_map(start..end)?;
                inner.tlbi_context_mask(start, range as usize, contexts);
                Ok(())
            });
            if let Err(error) = invalidated {
                if mutated {
                    gate.note_evicted();
                }
                return Err(error);
            }
            {
                let Some(mut segments) = bo.data().segments.try_lock() else {
                    gate.note_evicted();
                    return Ok(true);
                };
                *segments = None;
            }
            if object.purge_locked().is_ok() {
                purged = purged.saturating_add(object.size() / kernel::page::PAGE_SIZE);
            } else {
                gate.note_evicted();
            }
            Ok(purged < target)
        }) };
        drop(shared);
        drop(inner);
        purged
    }

    /// Releases idle backing until `target` pages are free: contents userspace advised away
    /// first, then the objects it did not ask to keep resident and, only with `kept` and only
    /// if those did not reach the target, the objects it did.
    pub(crate) fn reclaim_idle_pages(&self, target: usize, kept: bool) -> usize {
        let Some(gate) = self.residency.as_ref() else {
            return 0;
        };
        let purged = self.purge_advised_pages(target);
        if purged >= target {
            return purged;
        }
        let target = target - purged;
        let Some(mut reclaim) = Gate::try_reclaim(gate) else {
            return purged;
        };
        // Error fences cannot prove firmware ownership ended.
        if self
            .status
            .as_ref()
            .is_none_or(|status| status.get() != 0)
            || !self
                .lifetime
                .as_ref()
                .is_some_and(|lifetime| lifetime.can_reclaim())
        {
            return purged;
        }
        let Some(mut inner) = self.gpuvm.try_lock_private() else {
            return purged;
        };
        let uat = inner.uat_inner.clone();
        let Some(shared) = uat.shared.try_lock() else {
            return purged;
        };
        let contexts = shared.contexts_naming_root(inner.ttb(), inner.uat_inner.m4_adopted);
        let mut unpinned = 0usize;
        // Kept objects go in a second pass, when the first left the target unmet.
        for keep_pass in [false, true] {
            if unpinned >= target || (keep_pass && !kept) { break; }
            // SAFETY: Exclusive residency and the private reservation exclude jobs,
            // binding edits and retirement. Callbacks change PTEs/flags only; all
            // logical aliases stay linked and retain their borrowed BO/GEM.
            let _ = unsafe { inner.for_each_private_bo(|inner, bo| {
                if unpinned >= target { return Ok(false); }
                let object = bo.obj();
                if !object.idle_reclaim_candidate()
                    || object.keep_resident() != keep_pass
                    || !reclaimable_aliases(inner, bo)
                {
                    return Ok(true);
                }
                {
                    // Avoid inversion against preparation (VmBoInner -> resv).
                    let Some(segments) = bo.data().segments.try_lock() else { return Ok(true); };
                    let releasable = if segments.is_some() {
                        object.sole_sg_lease_releasable_locked()
                    } else {
                        // A competing lease may have made the previous release fail after we
                        // dropped our segments: retry that table. Or CPU faults populated pages
                        // after an earlier release: revoke them. Do not count empty backing.
                        object.resident_pages_locked() != 0
                            && object.unleased_pages_releasable_locked()
                    };
                    if !releasable { return Ok(true); }
                }
                // The association retains SG backing until *all* aliases have
                // been invalidated and their device translations flushed. A
                // contended cursor or PTE failure retains backing and the touched
                // INVALIDATED prefix for restoration or a later reclaim attempt.
                inner.invalidate_private_bo_mappings(bo, |inner, start, range| {
                    reclaim.mark_changed();
                    let end = start.checked_add(range).ok_or(EOVERFLOW)?;
                    let _change = inner.mapping_mutation();
                    inner.page_table.discard_partial_map(start..end)?;
                    inner.tlbi_context_mask(start, range as usize, contexts);
                    Ok(())
                })?;
                {
                    let Some(mut segments) = bo.data().segments.try_lock() else {
                        return Ok(true);
                    };
                    *segments = None;
                }
                // Every private GPUVA alias was removed from the device page
                // tables above. Kernel mappings and other SG owners are excluded;
                // the C/Rust backing helper rechecks exclusion before release.
                let resident = object.resident_pages_locked();
                if object.release_idle_pages_locked().is_ok() {
                    unpinned = unpinned.saturating_add(resident);
                }
                Ok(unpinned < target)
            }) };
        }
        drop(shared);
        drop(inner);

        purged + unpinned
    }

    fn restore_idle_pages(&self) -> Result {
        // Unbind/free can remove or split invalidated mappings while the VM
        // stays evicted. Rebuild solely from the authoritative logical GPUVAs,
        // never from stale pre-eviction records that could resurrect a BO.
        // Gate::enter holds exclusive residency ownership for this entire
        // walk: metadata edits, retirement and reclaim cannot change the tree.
        // Retain one invalidated mapping at a time, avoiding a VM-sized KVec
        // allocation precisely when memory pressure requires restoration.
        let mut cursor = 0u64;
        loop {
            let map = loop {
                if let Some(inner) = self.gpuvm.try_lock_private() {
                    let map = inner.next_private_mapping(
                        &mut cursor, GpuVaFlag::INVALIDATED.into(),
                    )?;
                    // Purged (DONTNEED) objects have no contents to restore;
                    // their mappings stay INVALIDATED until unbound.
                    // SAFETY: The private guard holds the VM reservation.
                    let purged = map.as_ref().is_some_and(|map| unsafe { map.object.madv_locked() < 0 });
                    break (map, purged);
                }
                // Wait for reservation ownership without retaining a mapping.
                drop(lock_vm(&self.gpuvm, None, true)?);
            };
            // The reservation guard has dropped before pinning backing, and
            // before any returned object reference can be released on failure.
            let (Some(map), purged) = map else { break; };
            if purged {
                continue;
            }
            let mut restored = 0u64;
            let bo_owner = lock_vm(&self.gpuvm, None, true)?
                .0
                .unique_gpuvm
                .find_bo(&map.object)
                .ok_or(EFAULT)?;
            {
                let needs_segments = bo_owner.data().segments.lock().is_none();
                if needs_segments {
                    // Preserve review1's reservation/BO lock order: the getter
                    // may acquire the object reservation; never hold BO here.
                    // SAFETY: As in `Vm::bind_object()`.
                    let dev = unsafe { self.dev.as_bound() };
                    let segments = prefetch_sgt_segments(dev, &map.object)?;
                    let mut bo = bo_owner.data().segments.lock();
                    if bo.is_none() { bo.replace(segments); }
                    drop(bo);
                }
            }
            let mut inner = lock_vm(&self.gpuvm, None, true)?;
            let bo = bo_owner.data().segments.lock();
            let sgt = bo.as_ref().ok_or(EFAULT)?;
            let result = (|| -> Result {
                let end = map.addr.checked_add(map.range).ok_or(EOVERFLOW)?;
                let _mutation = inner.mapping_mutation();
                inner.page_table.discard_partial_map(map.addr..end)?;
                inner.tlbi_contexts_naming_root(map.addr, map.range as usize);
                let prot = map.inner.prot.ok_or(EINVAL)?;
                if super::is_sparse_tile(map.flags) {
                    // A tile fill has no GEM pages to restore: reinstall it.
                    let _change = inner.mapping_mutation();
                    inner.map_sparse_tile(map.addr..end, prot)?;
                    inner.tlbi_contexts_naming_root(map.addr, map.range as usize);
                    inner.set_invalidated(map.addr, map.range, false)?;
                    return Ok(());
                }
                let repeat = map.flags.contains(GpuVaFlag::REPEAT);
                let mut skip = map
                    .offset
                    .checked_add(if repeat { 0 } else { restored })
                    .ok_or(EOVERFLOW)? as usize;
                let mut left = map.range.checked_sub(restored).ok_or(EOVERFLOW)? as usize;
                for &(dma_address, dma_len) in sgt.iter() {
                    if left == 0 {
                        break;
                    }
                    let len = dma_len as usize;
                    if skip >= len {
                        skip -= len;
                        continue;
                    }
                    let physical = dma_address as usize + skip;
                    let bytes = if repeat { left } else { left.min(len - skip) };
                    let start = map.addr.checked_add(restored).ok_or(EOVERFLOW)?;
                    let end = start.checked_add(bytes as u64).ok_or(EOVERFLOW)?;
                    let _change = inner.mapping_mutation();
                    inner.page_table.map_pages(
                        start..end,
                        physical as PhysicalAddr,
                        prot,
                        repeat,
                    )?;
                    restored += bytes as u64;
                    left -= bytes;
                    skip = 0;
                }
                if left != 0 {
                    return Err(EFAULT);
                }
                // The exclusive residency gate excludes submissions until
                // every invalidated mapping is restored. Publish this logical
                // range once, instead of issuing a synchronized TLBI for each
                // physical SG segment. Keep the preceding break-before-make
                // invalidation; the error path clears and flushes the entire
                // range if any map operation (including a partial one) fails.
                inner.tlbi_contexts_naming_root(map.addr, map.range as usize);
                inner.set_invalidated(map.addr, map.range, false)?;

                Ok(())
            })();
            if let Err(error) = result {
                // Keep an invalidated GPUVA wholly unmapped even on partial
                // restoration failure, so later unbind/close cannot skip a
                // prefix that was already reinstalled. Backing stays retained.
                // map_pages may fail inside its current SG segment. Clear the
                // complete logical range, including that partially written segment.
                let end = map.addr.checked_add(map.range).ok_or(EOVERFLOW)?;
                let _mutation = inner.mapping_mutation();
                inner.page_table.discard_partial_map(map.addr..end)?;
                inner.tlbi_contexts_naming_root(map.addr, map.range as usize);
                return Err(error);
            }
        }
        Ok(())
    }

    pub(super) fn enter_retirement_residency(&self) -> Option<Lease> {
        self.residency.as_ref().and_then(Gate::enter_retirement)
    }
}
