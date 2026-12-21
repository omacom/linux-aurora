// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! User VMs on G16.
//!
//! A user VM is a shared-layer [`mmu::Vm`] created by the adopted UAT, with tracked status and
//! idle-VM residency reclaim ([`mmu::Vm::with_status`]: VM_STATUS, mirror, job guards, deferred
//! close, shrinkers and pressure-triggered idle reclaim). At creation:
//!
//! - install the client aliases of the firmware objects marked for every user VM
//!   ([`object::Objects::clients`]) as driver mappings at their fixed GVAs, and reserve
//!   [`super::hw::client::CLIENT_APERTURE`], the pass-slot range and the PB page list
//!   (`vm.install_driver_mappings`): user binds there fail (EINVAL);
//! - keep it unbound ([`IdleVm`]) until its client creates a queue.
//!
//! With the VM's first queue ([`lookup`]):
//!
//! - bind it to an exclusive TTBAT slot ([`mmu::Uat::bind`]) for as long as its [`VmState`]
//!   lives; at most [`super::hw::sizes::MAX_VMS`] such VMs (ENOSPC beyond, checked before
//!   binding so the slot allocator never blocks), shared between processes as the queues are
//!   ([`crate::queue_share::Shares`]), since a process may open the device many times.
//!
//! Only a queue's jobs run in a VM's context, so a VM without one needs no slot: a Vulkan
//! client opens one such VM for its physical device beside the VM its logical device uses.
//!
//! The [`VmState`] of a VM is shared by the [`Registry`] (while the client's VM handle exists),
//! the VM's queues and its jobs. It cannot be owned by the [`mmu::Vm`] itself: the slot binding
//! holds a `Vm` reference. The registry drops its reference once the shared lifetime reports the
//! client's handle closed ([`mmu::Vm::is_closed`]), via the shared close hook. After the last
//! queue, job or retained resource owner releases it, preallocated cleanup releases the slot
//! outside the completion mutex. Quarantined firmware storage may retain a binding after
//! the last job guard has drained the user mappings.
//!
//! User page tables are cleaned to the point of coherency by the shared `pgtable.rs` (enabled by
//! the adopted UAT); user objects populate lazily on first bind or CPU fault.
//! User leaves use the shared GPU-shared protections (AttrIndex 2) for NC and WRITEBACK objects
//! alike.

use core::ops::Range;
use core::sync::atomic::{AtomicU32, Ordering};
use kernel::{
    drm::gem::BaseObject,
    new_mutex,
    prelude::*,
    rbtree::{RBTree, RBTreeNode},
    sync::{aref::ARef, Arc, Mutex, UniqueArc},
};

use super::{hw, object, Gpu};
use crate::{debug::*, g17::status::VmStatus, gem, mmu, module_parameters};

const DEBUG_CLASS: DebugFlags = DebugFlags::Mmu;

/// Descriptor bits the shared page-table code adds to every user leaf: valid page, non-global.
const USER_LEAF_BITS: u64 = 0x803;
const MAX_VMS_PER_FILE: u32 = 8;

/// A firmware object aliased at a fixed GVA in every user VM.
pub(crate) struct ClientAlias {
    /// The object (a GEM kernel object); its first `size` bytes are mapped.
    gem: ARef<gem::Object>,
    /// Page-aligned client GVA of the object's first page.
    gva: u64,
    /// Mapped size, whole pages.
    size: usize,
    /// The exact client leaf word ([`hw::pte::LEAF_NC`], [`hw::pte::LEAF_CACHED`] or
    /// [`hw::pte::LEAF_PB_LIST`]).
    leaf: u64,
}

impl ClientAlias {
    /// The client aliases of the firmware object allocator, validated: whole pages of the
    /// object, inside a range reserved for the kernel, and a leaf word that round-trips exactly
    /// through the shared page-table code.
    pub(crate) fn collect(objects: &object::Objects, aliases: &mut KVec<ClientAlias>) -> Result {
        let clients = objects.clients();
        if clients.len() > aliases.capacity() {
            return Err(ENOSPC);
        }
        for object in clients {
            let Some((gva, leaf)) = object.client() else {
                continue;
            };
            let alias = ClientAlias {
                gem: object.gem(),
                gva,
                size: object.bytes(),
                leaf,
            };
            alias.check()?;
            // The caller reserved the maximum inventory before taking the completion lock.
            aliases.push(alias, GFP_NOWAIT)?;
        }
        Ok(())
    }

    fn check(&self) -> Result {
        let end = self.gva.checked_add(self.size as u64).ok_or(EINVAL)?;
        let leaf = mmu::Prot::from_pte(self.leaf).leaf_bits() | USER_LEAF_BITS;
        if self.size == 0
            || (self.gva | self.size as u64) & mmu::UAT_PGMSK as u64 != 0
            || self.size > self.gem.size()
            || leaf != self.leaf
            || !reserved_ranges()
                .iter()
                .any(|range| range.start <= self.gva && end <= range.end)
        {
            pr_err!(
                "G16: refusing client alias {:#x}+{:#x} leaf {:#x}\n",
                self.gva,
                self.size,
                self.leaf
            );
            return Err(EINVAL);
        }
        Ok(())
    }
}

/// G16 state of one user VM, shared by the registry, its queues and its jobs.
/// The final owner can disappear during resource retarget under the completion mutex.
/// Preallocated cleanup defers its reservation-taking VM destruction to a worker.
pub(crate) struct VmState(crate::cleanup::Deferred<VmStateInner>);

impl core::ops::Deref for VmState {
    type Target = VmStateInner;

    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

pub(crate) struct VmStateInner {
    /// The `mmu::Vm` identifier (`Gpu::ids.vm`).
    pub(crate) id: u64,
    /// The VM's TTBAT slot (ASID), for the work images' context.
    pub(crate) slot: u32,
    /// Nonzero root-installation incarnation, stable while this VM owns its TTBAT slot.
    pub(crate) generation: u8,
    /// The sticky status (shared with `file.rs`).
    pub(crate) status: Arc<VmStatus>,
    /// The VM: span checks, stream reads and job guards.
    pub(crate) vm: mmu::Vm,
    /// Private mappings are kept outside generic close's user GPUVA teardown.
    context_mappings: Option<Arc<KVec<mmu::KernelMapping>>>,
    pub(crate) resources: Option<Arc<super::resources::Cache>>,
    #[allow(dead_code)]
    pub(crate) live: Arc<LiveToken>,
}

impl VmStateInner {
    /// Whether renders this VM's SUBMITs accepted are not yet published.
    pub(crate) fn renders_unpublished(&self) -> bool {
        self.resources
            .as_ref()
            .is_some_and(|cache| cache.renders_unpublished())
    }
}

impl Drop for VmStateInner {
    fn drop(&mut self) {
        mod_pr_debug!("G16: VM {} releases context {}\n", self.id, self.slot);
        drop(self.resources.take());
        drop(self.context_mappings.take());
    }
}

/// Count a bound VM until every deferred arena has unmapped and released its binding.
pub(crate) struct LiveToken {
    registry: Arc<Registry>,
    bind: Option<mmu::VmBind>,
    _place: Arc<FilePlace>,
    process: usize,
}
impl Drop for LiveToken {
    fn drop(&mut self) {
        drop(self.bind.take());
        self.registry.release(self.process);
    }
}

/// One of its file's VMs, counted until the VM is closed and, if it was bound, every deferred
/// arena has unmapped.
pub(crate) struct FilePlace {
    registry: Arc<Registry>,
    file_id: u64,
}
impl Drop for FilePlace {
    fn drop(&mut self) {
        self.registry.leave(self.file_id);
    }
}

/// A VM whose client has created no queue yet. Nothing runs in its context, so it holds no TTBAT
/// slot; [`lookup`] binds it for its first queue.
struct IdleVm {
    vm: mmu::Vm,
    status: Arc<VmStatus>,
    mappings: Arc<KVec<mmu::KernelMapping>>,
    place: Arc<FilePlace>,
}

/// VM accounting and the VMs whose client handle is open.
#[pin_data]
pub(crate) struct Registry {
    /// Bound VMs whose client handle may still be open, oldest first.
    #[pin]
    vms: Mutex<KVec<Arc<VmState>>>,
    /// VMs without a queue, by identifier. Its nodes are allocated before taking the lock,
    /// which `fail_all()` takes under the device lock.
    #[pin]
    idle: Mutex<RBTree<u64, IdleVm>>,
    /// Serializes the binding of VMs ([`lookup`]): a VM is bound once.
    #[pin]
    binding: Mutex<()>,
    /// Live [`VmState`]s (each holds a TTBAT slot) plus reservations being created.
    live: AtomicU32,
    /// The VMs of each file. Includes deferred/retained bindings after the file handle closes.
    #[pin]
    files: Mutex<KVec<(u64, u32)>>,
    /// The live VMs counted per creating process; taken under `files`.
    #[pin]
    processes: Mutex<crate::queue_share::Shares>,
}

/// A reserved TTBAT slot among the live VMs, released unless a [`VmState`] takes it over.
struct Reservation<'a>(Option<&'a Registry>, usize);

impl Reservation<'_> {
    fn into_state(mut self) {
        self.0 = None;
    }
}

impl Drop for Reservation<'_> {
    fn drop(&mut self) {
        if let Some(registry) = self.0 {
            registry.release(self.1);
        }
    }
}

impl Registry {
    pub(crate) fn new() -> Result<Arc<Self>> {
        let vms = KVec::with_capacity(hw::sizes::MAX_VMS as usize, GFP_KERNEL)?;
        let files = KVec::with_capacity(hw::sizes::MAX_VMS as usize, GFP_KERNEL)?;
        Arc::pin_init(
            pin_init!(Self {
                vms <- new_mutex!(vms, "g16::Registry::vms"),
                idle <- new_mutex!(RBTree::new(), "g16::Registry::idle"),
                binding <- new_mutex!((), "g16::Registry::binding"),
                live: AtomicU32::new(0),
                files <- new_mutex!(files, "g16::Registry::files"),
                processes <- new_mutex!(crate::queue_share::Shares::new(),
                    "g16::Registry::processes"),
            }),
            GFP_KERNEL,
        )
    }

    /// Counts a new VM against its file.
    fn admit(registry: &Arc<Self>, file_id: u64) -> Result<Arc<FilePlace>> {
        // The place gives its count back when dropped, so allocate it before counting.
        let place = UniqueArc::<FilePlace>::new_uninit(GFP_KERNEL)?;
        {
            let mut files = registry.files.lock();
            match files.iter().position(|(id, _)| *id == file_id) {
                Some(index) if files[index].1 >= MAX_VMS_PER_FILE => return Err(ENOSPC),
                Some(index) => files[index].1 += 1,
                None => files.push((file_id, 1), GFP_NOWAIT)?,
            }
        }
        Ok(place
            .write(FilePlace {
                registry: registry.clone(),
                file_id,
            })
            .into())
    }

    /// Takes a VM off its file's count.
    fn leave(&self, file_id: u64) {
        let mut files = self.files.lock();
        if let Some(index) = files.iter().position(|(id, _)| *id == file_id) {
            files[index].1 -= 1;
            if files[index].1 == 0 {
                let _ = files.remove(index);
            }
        }
    }

    /// Reserves a TTBAT slot for a VM's first queue after dropping the registry's references to
    /// closed VMs.
    fn reserve(&self) -> Result<Reservation<'_>> {
        self.prune();
        // The shared slot allocator hands out a single slot with robust isolation.
        let limit = if module_parameters::robust_isolation.value() != 0 {
            1
        } else {
            hw::sizes::MAX_VMS
        };
        self.live
            .fetch_update(Ordering::AcqRel, Ordering::Acquire, |live| {
                (live < limit).then_some(live + 1)
            })
            .map_err(|_| ENOSPC)?;
        let rollback = kernel::types::ScopeGuard::new(|| {
            self.live.fetch_sub(1, Ordering::AcqRel);
        });
        let process = self
            .processes
            .lock()
            .take_current(limit, GFP_NOWAIT)
            // The share refusing is "no room"; a failed allocation stays ENOMEM.
            .map_err(|error| if error == EBUSY { ENOSPC } else { error })?;
        rollback.dismiss();
        Ok(Reservation(Some(self), process))
    }

    fn release(&self, process: usize) {
        let gone = self.processes.lock().give_back(process);
        // Drops the process's mm reference outside the registry locks.
        drop(gone);
        self.live.fetch_sub(1, Ordering::AcqRel);
    }

    /// Drop the handle owner immediately, outside the registry lock. Other references
    /// still protect jobs, both hardware units' last owners, and deferred destruction.
    pub(crate) fn close(&self, id: u64) {
        // A VM that never had a queue: its mappings go here, outside the registry locks.
        let idle = self.idle.lock().remove_node(&id);
        drop(idle);
        let state = {
            let mut vms = self.vms.lock();
            let index = vms.iter().position(|state| state.id == id);
            index.and_then(|index| vms.remove(index).ok())
        };
        // Arenas still reachable by firmware stay with the slot leases and jobs that hold
        // them; the rest (and the spare epochs, which hold the VM) go now.
        if let Some(cache) = state.as_ref().and_then(|state| state.resources.as_ref()) {
            cache.close();
        }
        drop(state);
    }

    /// Drops the registry's references to VMs whose client handle is closed.
    fn prune(&self) {
        loop {
            let closed = {
                let mut vms = self.vms.lock();
                let index = vms.iter().position(|state| state.vm.is_closed());
                index.and_then(|index| vms.remove(index).ok())
            };
            let Some(closed) = closed else {
                break;
            };
            // Break the spare-epoch cycle before releasing the registry reference, matching
            // close(). No allocation while holding the registry lock, which fail_all() also
            // needs. Final VM destruction is deferred independently of this caller's locks.
            if let Some(cache) = closed.resources.as_ref() {
                cache.close();
            }
            drop(closed);
        }
    }

    pub(crate) fn counts(&self) -> (u32, usize) {
        (self.live.load(Ordering::Acquire), self.vms.lock().len())
    }

    /// The driver mappings and reserved ranges of a new VM.
    fn driver_mappings(
        vm: &mmu::Vm,
        aliases: &[ClientAlias],
    ) -> Result<(KVec<mmu::KernelMapping>, KVec<Range<u64>>)> {
        // Every M4 client root owns a fresh zeroed 64 KiB context store. It is not a
        // shared firmware object and cannot alias another client's context. The mapping
        // retains its GEM pin until all queues/jobs and deferred closes have retired.
        let context = gem::new_kernel_object_wc(vm.get_resv_obj().dev(), 0x10000)?;
        let registered = context.gem.dev().registration_guard().ok_or(ENODEV)?;
        let parent: &kernel::platform::Device<kernel::device::Bound> = registered.as_ref();
        gem::prepare_new_object(&context.gem, parent.as_ref())?;
        // One exec lock for the context and every alias. Each mapping pins its own GEM; on a
        // failure the partial mappings drop after the exec lock is released, and an adopted
        // tree that failed retains its node (mmu::Vm::map_at_many).
        let mut maps = KVec::with_capacity(aliases.len() + 1, GFP_KERNEL)?;
        maps.push(
            (
                0x1000000000,
                0x10000,
                &*context.gem,
                mmu::Prot::from_pte(hw::pte::LEAF_NC),
            ),
            GFP_KERNEL,
        )?;
        for alias in aliases {
            maps.push(
                (
                    alias.gva,
                    alias.size,
                    &*alias.gem,
                    mmu::Prot::from_pte(alias.leaf),
                ),
                GFP_KERNEL,
            )?;
        }
        let mappings = vm.map_at_many(&maps)?;
        let ranges = reserved_ranges();
        let mut reserved = KVec::with_capacity(ranges.len(), GFP_KERNEL)?;
        for range in ranges {
            reserved.push(range, GFP_KERNEL)?;
        }
        Ok((mappings, reserved))
    }

    /// The state of a VM whose client handle is open.
    pub(crate) fn find(&self, vm: &mmu::Vm) -> Result<Arc<VmState>> {
        let id = vm.id();
        self.vms
            .lock()
            .iter()
            .find(|state| state.id == id)
            .cloned()
            .ok_or(ENOENT)
    }

    /// The VM id of a live VM currently bound to TTBAT `slot`, if any.
    pub(crate) fn find_by_slot(&self, slot: u32) -> Option<u64> {
        self.vms
            .lock()
            .iter()
            .find(|state| state.slot == slot)
            .map(|state| state.id)
    }

    /// Snapshot of currently open VMs for out-of-lock idle maintenance.
    /// Pre-allocates before taking the registry lock so no allocation occurs under `vms`.
    pub(crate) fn snapshot(&self) -> Result<KVec<Arc<VmState>>> {
        let mut out = KVec::with_capacity(hw::sizes::MAX_VMS as usize, GFP_KERNEL)?;
        let vms = self.vms.lock();
        for state in vms.iter() {
            let _ = out.push_within_capacity(state.clone());
        }
        Ok(out)
    }

    /// Latches `error` on every VM whose client handle is open. The fail-stop path calls it under
    /// the device lock.
    pub(crate) fn fail_all(&self, error: Error) {
        for idle in self.idle.lock().values() {
            idle.status.record(error);
        }
        for state in self.vms.lock().iter() {
            state.status.record(error);
        }
    }
}

/// Exact M4/Mesa reservations, including the per-client context and all private driver
/// mappings. Ordinary client roots never use the detached fixture's larger aperture.
pub(crate) fn reserved_ranges() -> [Range<u64>; 2] {
    [0x1000000000..0x1000010000, 0x7000000000..0x7100000000]
}

/// Creates a user VM (`gpu::Gpu::new_vm`), unbound until its first queue.
///
/// Kernel memory sized by the VM's client (its private arenas) is charged to `memory`.
pub(crate) fn new_vm(
    gpu: &Gpu,
    kernel_range: Range<u64>,
    file_id: u64,
    memory: Option<Arc<crate::memacct::Client>>,
) -> Result<mmu::Vm> {
    if gpu.shared.crashed.load(Ordering::Acquire) {
        return Err(EIO);
    }
    let registry = &gpu.shared.vms;
    let place = Registry::admit(registry, file_id)?;
    let id = gpu.ids.vm.next();
    let mut vm = gpu
        .uat
        .new_vm(id, kernel_range.clone())?
        .with_status()?;
    if let Some(memory) = memory {
        vm = vm.with_memory_client(memory);
    }
    // Driver mappings retain their VM. Break that ownership if any later step fails,
    // including registry insertion.
    let failed_vm = kernel::types::ScopeGuard::new_with_data(vm.clone(), |vm| {
        if let Err(error) = vm.unmap_user_ranges(hw::USER_RANGE.clone(), kernel_range) {
            pr_err!("G16: closing unpublished VM failed: {:?}\n", error);
        }
        vm.bo_deferred_cleanup();
    });
    let status = vm.status().ok_or(EINVAL)?.clone();
    let (mappings, reserved) = Registry::driver_mappings(&vm, &gpu.client_aliases)?;
    vm.install_driver_mappings(KVec::new(), reserved)?;
    let idle = IdleVm {
        vm: vm.clone(),
        status,
        mappings: Arc::new(mappings, GFP_KERNEL)?,
        place,
    };
    let node = RBTreeNode::new(id, idle, GFP_KERNEL)?;
    // Identifiers are never reused, so nothing is replaced.
    let replaced = registry.idle.lock().insert(node);
    drop(replaced);
    drop(failed_vm.dismiss());
    Ok(vm)
}

/// Binds the idle VM `vm` to a TTBAT slot for its first queue. The caller holds
/// [`Registry::binding`]; a failure leaves the VM idle.
fn bind_idle(
    gpu: &Gpu,
    registry: &Arc<Registry>,
    factory: object::Factory,
    id: u64,
) -> Result<Arc<VmState>> {
    let (vm, status, mappings, place) = {
        let idle = registry.idle.lock();
        let idle = idle.get(&id).ok_or(ENOENT)?;
        (
            idle.vm.clone(),
            idle.status.clone(),
            idle.mappings.clone(),
            idle.place.clone(),
        )
    };
    let reservation = registry.reserve()?;
    // The context names the root only now: the driver mappings and everything the client mapped
    // so far are already visible to the walker.
    let bind = gpu.uat.bind(&vm)?;
    let slot = bind.slot();
    let generation = bind.generation();
    // Allocate storage before transferring the reservation, so an allocation failure
    // cannot release the live count both through a failed token and the reservation.
    let token = UniqueArc::<LiveToken>::new_uninit(GFP_KERNEL)?;
    let live: Arc<LiveToken> = token
        .write(LiveToken {
            registry: registry.clone(),
            bind: Some(bind),
            _place: place,
            process: reservation.1,
        })
        .into();
    reservation.into_state();
    let resources = super::resources::Cache::new(
        factory,
        live.bind.as_ref().ok_or(EIO)?.clone(),
        live.clone(),
        gpu.shared.clone(),
    )?;
    let inner = VmStateInner {
        id,
        slot,
        generation,
        status,
        vm: vm.clone(),
        context_mappings: Some(mappings),
        resources: Some(resources),
        live,
    };
    let state = Arc::new(VmState(crate::cleanup::Deferred::new(inner)?), GFP_KERNEL)?;
    // Registry storage was bounded and preallocated at backend startup. NOWAIT also keeps
    // an invariant failure from entering reclaim under a lock required by fail_all().
    registry.vms.lock().push(state.clone(), GFP_NOWAIT)?;
    let idle = registry.idle.lock().remove_node(&id);
    drop(idle);
    // A close that found neither: the VM was closed before its state was pushed.
    if vm.is_closed() {
        registry.close(id);
        return Err(ENOENT);
    }
    mod_pr_debug!("G16: VM {} context {}\n", id, slot);
    Ok(state)
}

/// The state of a VM for a new queue.
pub(crate) fn lookup(gpu: &Gpu, vm: &mmu::Vm) -> Result<Arc<VmState>> {
    let registry = &gpu.shared.vms;
    let _binding = registry.binding.lock();
    match registry.find(vm) {
        Err(error) if error == ENOENT => {
            bind_idle(gpu, registry, gpu.private_factory.clone(), vm.id())
        }
        found => found,
    }
}
