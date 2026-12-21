// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Kernel objects shared with the G17 firmware.
//!
//! Each firmware object is backed by its own GEM object, mapped into a kernel address space
//! either at an address the firmware interface fixes or anywhere in a given range, and kept
//! mapped into the kernel CPU address space for its whole lifetime. The host builds an object's
//! contents through [`KernelObject::bytes_mut`] and [`KernelObject::write`] before it publishes
//! its address; after that, words the firmware accesses concurrently are only touched through
//! the single-access helpers.

use core::ops::Range;
use core::ptr::NonNull;
use core::sync::atomic::{
    AtomicBool,
    AtomicU32,
    AtomicU64,
    Ordering, //
};

use kernel::{
    drm::gem::shmem,
    prelude::*, //
};

use crate::driver::AsahiDrmDevice;
use crate::{
    gem,
    mmu, //
};

/// CPU caching of the kernel mapping of a [`KernelObject`].
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum CpuMap {
    /// Write-back, for memory the firmware only reads through a cached mapping or that the host
    /// only reads.
    WriteBack,
    /// Write-combined, for memory the firmware reads uncached as soon as the host published it.
    WriteCombined,
}

/// Where a [`KernelObject`] is mapped.
pub(crate) enum Placement {
    /// At this address, which the firmware interface fixes.
    At(u64),
    /// Anywhere in this range, at this alignment, followed by an unmapped guard page.
    In(Range<u64>, u64),
    /// Highest fitting address in this range, at this alignment, followed by an unmapped guard page.
    InHigh(Range<u64>, u64),
}

/// A zero-initialized kernel object mapped into a GPU address space and the kernel.
///
/// # Invariants
///
/// `ptr` points to the start of the kernel mapping of `obj`, which is `size` bytes long and stays
/// valid as long as `obj` exists, since `obj` holds an owned kernel mapping.
pub(crate) struct KernelObject {
    // Unmap from the GPU before dropping the backing object.
    mapping: Option<mmu::KernelMapping>,
    obj: gem::ObjectRef,
    ptr: NonNull<u8>,
    size: usize,
    /// The client charge of backing from [`Self::client_backing`], released with the object.
    charge: Option<crate::memacct::Charge>,
}

// SAFETY: The object only refers to kernel memory; concurrent access goes through `&self`
// methods that use atomic or volatile accesses.
unsafe impl Send for KernelObject {}
// SAFETY: See `Send`.
unsafe impl Sync for KernelObject {}

impl KernelObject {
    /// Allocates a zeroed object of `size` bytes and maps it into `vm`.
    pub(crate) fn new(
        dev: &AsahiDrmDevice,
        vm: &mmu::Vm,
        placement: Placement,
        size: usize,
        prot: mmu::Prot,
        cpu: CpuMap,
    ) -> Result<Self> {
        Self::backing(dev, size, cpu)?.placed(vm, placement, prot)
    }

    /// Maps fresh backing into `vm`.
    fn placed(mut self, vm: &mmu::Vm, placement: Placement, prot: mmu::Prot) -> Result<Self> {
        let site_for = |range: &Range<u64>| {
            // The pool window of either split; client-private windows end past it.
            if range.start >= crate::hw::t8140::dynamic::WIDE_LOWER.start
                && range.end <= crate::hw::t8140::dynamic::WIDE_LOWER.end
            {
                super::capacity::Site::LowerVa
            } else {
                super::capacity::Site::UpperVa
            }
        };
        let mapping = match placement {
            Placement::At(addr) => self.obj.map_at(vm, addr, prot, false)?,
            Placement::In(range, align) => {
                let site = site_for(&range);
                self.obj.map_into_range(vm, range, align, prot, true).map_err(|error| {
                    if error == ENOSPC { super::capacity::refused(site) } else { error }
                })?
            }
            Placement::InHigh(range, align) => {
                let site = site_for(&range);
                self.map_highest(vm, range, align, prot, mmu::UAT_PGSZ).map_err(|error| {
                    if error == ENOSPC { super::capacity::refused(site) } else { error }
                })?
            }
        };
        self.mapping = Some(mapping);
        Ok(self)
    }

    /// Allocates CPU-accessible backing whose GPU mappings will be installed later.
    pub(crate) fn backing(dev: &AsahiDrmDevice, size: usize, cpu: CpuMap) -> Result<Self> {
        Self::with_object(match cpu {
            CpuMap::WriteBack => gem::new_kernel_object(dev, size)?,
            CpuMap::WriteCombined => gem::new_kernel_object_wc(dev, size)?,
        }, size)
    }

    /// Write-combined [`Self::backing`] that a client's commands size, charged to that client
    /// (`client`) as a user buffer of the same size would be: admitted against its and the
    /// device's memory limits before it is allocated, failing with ENOMEM over either, and then
    /// counted as its held memory instead of kernel memory, and its pages charged to the client's
    /// memory cgroup, until the object is dropped. Callers run in workers too (tiler heap growth at
    /// publication), so the pages go to the client's cgroup whatever task populates them.
    /// Without a client (a kernel VM's object) it is kernel memory, as [`Self::backing`].
    pub(crate) fn client_backing(
        dev: &AsahiDrmDevice,
        size: usize,
        client: Option<&kernel::sync::Arc<crate::memacct::Client>>,
    ) -> Result<Self> {
        let Some(client) = client else {
            return Self::backing(dev, size, CpuMap::WriteCombined);
        };
        let bytes = gem::checked_object_size(size)? as u64;
        let commit = crate::memacct::LEDGER.admit(client, bytes)?;
        Self::charged(dev, size, CpuMap::WriteCombined, client, commit)
    }

    /// [`Self::backing`] that `client`'s queues need, charged to it whatever the limits: counted
    /// as its held memory instead of kernel memory, and its pages charged to the client's memory
    /// cgroup, until the object is dropped, also after the client is gone. Without a client it is
    /// kernel memory, as [`Self::backing`].
    pub(crate) fn queue_backing(
        dev: &AsahiDrmDevice,
        size: usize,
        cpu: CpuMap,
        client: Option<&kernel::sync::Arc<crate::memacct::Client>>,
    ) -> Result<Self> {
        let Some(client) = client else {
            return Self::backing(dev, size, cpu);
        };
        let bytes = gem::checked_object_size(size)? as u64;
        Self::charged(dev, size, cpu, client, crate::memacct::LEDGER.commit_kernel(client, bytes))
    }

    fn charged(
        dev: &AsahiDrmDevice,
        size: usize,
        cpu: CpuMap,
        client: &kernel::sync::Arc<crate::memacct::Client>,
        commit: crate::memacct::Commit,
    ) -> Result<Self> {
        let obj = match cpu {
            CpuMap::WriteBack => gem::new_kernel_object_user_charged(dev, size)?,
            CpuMap::WriteCombined => gem::new_kernel_object_wc_user_charged(dev, size)?,
        };
        // `with_object()` populates the pages.
        let mut object = client.charging(|| Self::with_object(obj, size))?;
        let charge = crate::memacct::Charge::user(commit, None);
        charge.set_held(true);
        object.charge = Some(charge);
        Ok(object)
    }

    fn with_object(mut obj: gem::ObjectRef, size: usize) -> Result<Self> {
        let vmap = obj.vmap()?;
        let ptr = NonNull::new(vmap.addr.cast::<u8>()).ok_or(ENOMEM)?;
        // SAFETY: The mapping covers the whole object.
        unsafe { ptr.as_ptr().write_bytes(0, kernel::drm::gem::BaseObject::size(vmap.owner())) };

        // INVARIANT: `vmap()` created the owned kernel mapping of `obj` that `ptr` points into,
        // and `obj` keeps it until it is dropped.
        Ok(Self {
            mapping: None,
            obj,
            ptr,
            size,
            charge: None,
        })
    }

    /// Maps this object into another address space at `addr`, as an alias of the same memory.
    pub(crate) fn map_alias(
        &self,
        vm: &mmu::Vm,
        addr: u64,
        prot: mmu::Prot,
    ) -> Result<mmu::KernelMapping> {
        gem::ObjectRef::new(self.obj.gem.clone()).map_at(vm, addr, prot, false)
            .map_err(|error| if error == ENOSPC {
                super::capacity::refused(super::capacity::Site::AliasVa)
            } else { error })
    }

    /// Reuses only a complete alias of this exact retained backing. A render pair keeps its
    /// views of its kick rings while it moves between contexts of one VM; preparing the view
    /// for that VM again must not replace or duplicate them.
    pub(crate) fn prepare_alias(
        &self,
        vm: &mmu::Vm,
        address: u64,
        prot: mmu::Prot,
        requires_write: bool,
    ) -> Result<Option<mmu::KernelMapping>> {
        if self.size == 0 || self.size % mmu::UAT_PGSZ != 0 || address & mmu::UAT_PGMSK as u64 != 0
        {
            return Err(EINVAL);
        }
        address.checked_add(self.size as u64).ok_or(EOVERFLOW)?;
        let source = self.mapping.as_ref().ok_or(EINVAL)?;
        let mut existing = 0;
        for offset in (0..self.size).step_by(mmu::UAT_PGSZ) {
            let client = address + offset as u64;
            if vm.covers_range(client, mmu::UAT_PGSZ as u64, true, requires_write) {
                if vm.translate_iova(client)? != source.translate_offset(offset)? {
                    return Err(EFAULT);
                }
                existing += 1;
            }
        }
        if existing != 0 {
            if existing != self.size / mmu::UAT_PGSZ {
                return Err(EFAULT);
            }
            return Ok(None);
        }
        self.map_alias(vm, address, prot).map(Some)
    }

    /// Maps this backing into a dynamically placed kernel alias.
    pub(crate) fn alias_in(
        &self,
        vm: &mmu::Vm,
        range: Range<u64>,
        align: u64,
        prot: mmu::Prot,
    ) -> Result<mmu::KernelMapping> {
        gem::ObjectRef::new(self.obj.gem.clone()).map_into_range(vm, range, align, prot, false)
            .map_err(|error| if error == ENOSPC {
                super::capacity::refused(super::capacity::Site::AliasVa)
            } else { error })
    }

    /// Maps this backing into a dynamically placed kernel alias at the highest fitting hole.
    pub(crate) fn alias_in_highest(
        &self,
        vm: &mmu::Vm,
        range: Range<u64>,
        align: u64,
        prot: mmu::Prot,
    ) -> Result<mmu::KernelMapping> {
        self.map_highest(vm, range, align, prot, 0).map_err(|error| {
            if error == ENOSPC {
                super::capacity::refused(super::capacity::Site::AliasVa)
            } else {
                error
            }
        })
    }

    fn alias_in_lowest(
        &self,
        vm: &mmu::Vm,
        range: Range<u64>,
        align: u64,
        prot: mmu::Prot,
        guard_size: usize,
    ) -> Result<mmu::KernelMapping> {
        vm.map_in_range_lowest(&self.obj.gem, 0..self.size, align, range, prot, guard_size)
    }

    fn map_highest(
        &self,
        vm: &mmu::Vm,
        range: Range<u64>,
        align: u64,
        prot: mmu::Prot,
        guard_size: usize,
    ) -> Result<mmu::KernelMapping> {
        vm.map_in_range_highest(&self.obj.gem, 0..self.size, align, range, prot, guard_size)
    }

    /// Maps an exact backing subrange, retaining an explicit unmapped guard.
    pub(crate) fn map_range(
        &self,
        vm: &mmu::Vm,
        source: Range<usize>,
        range: Range<u64>,
        align: u64,
        prot: mmu::Prot,
        guard_size: usize,
    ) -> Result<mmu::KernelMapping> {
        vm.map_in_range_with_guard_size(&self.obj.gem, source, align, range, prot, guard_size)
    }

    /// Maps an exact backing subrange at the highest fitting hole, retaining an explicit guard.
    pub(crate) fn map_range_highest(
        &self,
        vm: &mmu::Vm,
        source: Range<usize>,
        range: Range<u64>,
        align: u64,
        prot: mmu::Prot,
        guard_size: usize,
    ) -> Result<mmu::KernelMapping> {
        vm.map_in_range_highest(&self.obj.gem, source, align, range, prot, guard_size)
    }

    /// Initializes a typed view before publishing the object to the firmware.
    ///
    /// The view is cleared first, making every `Zeroable` representation valid.
    pub(crate) fn initialize<T: Zeroable>(
        &mut self,
        offset: usize,
        init: impl FnOnce(&mut T) -> Result,
    ) -> Result {
        let ptr = self.aligned::<T>(offset)?;
        // SAFETY: The checked view lies within the exclusively borrowed object. Zeroable makes
        // the cleared bytes a valid T, and the closure cannot retain the reference.
        unsafe {
            ptr.write_bytes(0, 1);
            init(&mut *ptr)
        }
    }

    /// Updates a typed view in place without clearing it first, before publishing the object to
    /// the firmware.
    ///
    /// Every `KernelObject` starts zero-initialized, so callers that reuse a slot only need to
    /// overwrite or clear fields that may hold data from an earlier publication or firmware write.
    pub(crate) fn edit<T: kernel::transmute::FromBytes>(
        &mut self,
        offset: usize,
        update: impl FnOnce(&mut T) -> Result,
    ) -> Result {
        let ptr = self.aligned::<T>(offset)?;
        // SAFETY: The checked view lies within the exclusively borrowed object. `FromBytes`
        // guarantees any bit pattern in the existing bytes is a valid `T` with no interior
        // mutability, and the closure cannot retain the reference.
        unsafe { update(&mut *ptr) }
    }

    /// Returns a reference-counted kernel mapping of the object.
    pub(crate) fn kernel_map(&self) -> Result<shmem::VMapOwned<gem::AsahiObject>> {
        self.obj.gem.owned_vmap()
    }

    /// Transfers an unpublished object's GPU mapping to a longer-lived owner.
    /// The CPU view remains valid; gpu_va returns zero after this transfer.
    pub(crate) fn take_mapping(&mut self) -> Result<mmu::KernelMapping> {
        self.mapping.take().ok_or(EINVAL)
    }

    /// Publishes the page-table updates of the object's own mapping to every context naming its
    /// VM's root (see [`mmu::KernelMapping::publish_to_contexts`]).
    pub(crate) fn publish_to_contexts(&self) -> Result {
        self.mapping.as_ref().ok_or(EINVAL)?.publish_to_contexts();
        Ok(())
    }

    /// Returns the GPU address of the object.
    pub(crate) fn gpu_va(&self) -> u64 {
        self.mapping.as_ref().map_or(0, |mapping| mapping.iova())
    }

    /// Returns the size of the object in bytes.
    pub(crate) fn size(&self) -> usize {
        self.size
    }

    /// Reads the contents of the object. The firmware may be writing them, so a reader sees a
    /// torn snapshot: for diagnostics, never for anything the host acts on.
    pub(crate) fn bytes(&self) -> &[u8] {
        // SAFETY: Per the type invariant `ptr` is valid for `size` bytes.
        unsafe { core::slice::from_raw_parts(self.ptr.as_ptr(), self.size) }
    }

    /// Returns the contents of the object.
    ///
    /// Only for building an object the firmware does not access concurrently, before its address
    /// is published or while the firmware is known not to use it.
    pub(crate) fn bytes_mut(&mut self) -> &mut [u8] {
        // SAFETY: Per the type invariant `ptr` is valid for `size` bytes, and the exclusive borrow
        // excludes other host accesses.
        unsafe { core::slice::from_raw_parts_mut(self.ptr.as_ptr(), self.size) }
    }

    /// Writes `value` at `offset`, with the same restrictions as [`Self::bytes_mut`].
    pub(crate) fn write<T: Copy>(&mut self, offset: usize, value: T) -> Result {
        let end = offset
            .checked_add(core::mem::size_of::<T>())
            .ok_or(EINVAL)?;
        if end > self.size {
            return Err(EINVAL);
        }
        // SAFETY: The range was checked to be within the object, and the exclusive borrow excludes
        // other host accesses. The destination may be unaligned.
        unsafe {
            self.ptr
                .as_ptr()
                .add(offset)
                .cast::<T>()
                .write_unaligned(value)
        };
        Ok(())
    }

    /// Returns a pointer to the naturally aligned `T` at `offset`.
    fn aligned<T>(&self, offset: usize) -> Result<*mut T> {
        let end = offset
            .checked_add(core::mem::size_of::<T>())
            .ok_or(EINVAL)?;
        if end > self.size {
            return Err(EINVAL);
        }
        // SAFETY: The checked offset lies within the retained CPU mapping.
        let address = unsafe { self.ptr.as_ptr().add(offset) };
        if address as usize % core::mem::align_of::<T>() != 0 {
            return Err(EINVAL);
        }
        // The actual address, not only the offset, satisfies T's alignment.
        Ok(address.cast())
    }

    /// Returns a checked raw view; dereferencing it requires external serialization.
    pub(super) fn pointer(&self, offset: usize, length: usize) -> Result<*mut u8> {
        if offset.checked_add(length).ok_or(EINVAL)? > self.size {
            return Err(EINVAL);
        }
        // SAFETY: The offset was checked against the live object mapping.
        Ok(unsafe { self.ptr.as_ptr().add(offset) })
    }

    /// Returns the live 32-bit word at `offset`, which must be naturally aligned.
    pub(crate) fn word(&self, offset: usize) -> Result<&AtomicU32> {
        // SAFETY: `aligned()` returns a valid, aligned pointer into the object, which lives as long
        // as `self`. Other agents only access the word with single 32-bit accesses.
        Ok(unsafe { AtomicU32::from_ptr(self.aligned(offset)?) })
    }

    /// Returns the live 64-bit word at `offset`, which must be naturally aligned.
    pub(crate) fn dword(&self, offset: usize) -> Result<&AtomicU64> {
        // SAFETY: As for `word()`, with 64-bit accesses.
        Ok(unsafe { AtomicU64::from_ptr(self.aligned(offset)?) })
    }

    /// Copies `N` 32-bit words that start at `offset` out of the object, one volatile access each.
    ///
    /// Used for records another agent has published, which it no longer modifies.
    pub(crate) fn read_words<const N: usize>(&self, offset: usize) -> Result<[u32; N]> {
        let base = self.aligned::<[u32; N]>(offset)?.cast::<u32>();
        let mut words = [0u32; N];
        // Most views are uncached: where the copy is 8-byte aligned, load two words at a time.
        if N % 2 == 0 && base as usize % 8 == 0 {
            let pairs = base.cast::<u64>();
            for (i, pair) in words.chunks_exact_mut(2).enumerate() {
                // SAFETY: As below; the 8-byte loads cover the same aligned `N` words.
                let bytes = unsafe { pairs.add(i).read_volatile() }.to_ne_bytes();
                pair[0] = u32::from_ne_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
                pair[1] = u32::from_ne_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]);
            }
            return Ok(words);
        }
        for (i, word) in words.iter_mut().enumerate() {
            // SAFETY: `aligned()` checked that all `N` words are within the object and aligned.
            *word = unsafe { base.add(i).read_volatile() };
        }
        Ok(words)
    }
}

/// Allocation domains shared by the G17 resource builders. Dynamic objects
/// retain a guard page; aliases keep the existing backing and its exact VA.
/// `client`, if there is one, is the client whose queues the objects are for; they are charged
/// to it ([`KernelObject::queue_backing`]).
pub(crate) struct Allocator<'a> {
    pub(crate) dev: &'a AsahiDrmDevice,
    pub(crate) uat: &'a mmu::Uat,
    pub(crate) client: Option<&'a kernel::sync::Arc<crate::memacct::Client>>,
}

/// A client's charge for holding a pooled object ([`Allocator::lease_charge`]).
pub(crate) type LeaseCharge = crate::memacct::Lease;

impl Allocator<'_> {
    /// [`Self::kernel`] for the object pool: memory that belongs to no client. It is kernel
    /// memory for the device's totals, and its pages are charged to no memory cgroup, whichever
    /// client's ioctl populates them, since the pool recycles them across clients.
    pub(crate) fn pool_kernel(
        &self,
        size: usize,
        align: u64,
        prot: mmu::Prot,
        cpu: CpuMap,
    ) -> Result<KernelObject> {
        let pool = Allocator {
            dev: self.dev,
            uat: self.uat,
            client: None,
        };
        crate::memacct::device_memory(|| pool.kernel(size, align, prot, cpu))
    }

    /// The charge of `size` bytes of a pooled object to the allocator's client while it holds
    /// the object: its held memory, whatever the limits, counted for the client alone, as the
    /// object's own kernel charge already counts it for the device.
    pub(crate) fn lease_charge(&self, size: usize) -> Result<Option<LeaseCharge>> {
        let Some(client) = self.client else {
            return Ok(None);
        };
        let bytes = gem::checked_object_size(size)? as u64;
        Ok(Some(crate::memacct::Lease::new(client, bytes)))
    }

    /// Allocates fresh backing, charged to the allocator's client.
    pub(crate) fn backing(&self, size: usize, cpu: CpuMap) -> Result<KernelObject> {
        KernelObject::queue_backing(self.dev, size, cpu, self.client)
    }

    /// [`KernelObject::new`] with backing charged to the allocator's client.
    pub(crate) fn object(
        &self,
        vm: &mmu::Vm,
        placement: Placement,
        size: usize,
        prot: mmu::Prot,
        cpu: CpuMap,
    ) -> Result<KernelObject> {
        self.backing(size, cpu)?.placed(vm, placement, prot)
    }

    /// Allocates in the dynamic part of the firmware's upper address space.
    pub(crate) fn kernel(
        &self,
        size: usize,
        align: u64,
        prot: mmu::Prot,
        cpu: CpuMap,
    ) -> Result<KernelObject> {
        let range = self.uat.kernel_dynamic_range();
        self.object(self.uat.kernel_vm(), Placement::In(range, align), size, prot, cpu)
    }

    /// Refuses a lower placement no hole in `range` can take (with its guard page) before its
    /// backing is populated. Backing dropped in an ioctl keeps its shmem pages until the task
    /// returns to userspace (`fput` task work), so a SUBMIT retrying a full window for its
    /// render pool held a fresh pool's pages per attempt until it gave up.
    fn lower_hole(&self, size: usize, align: u64, range: Range<u64>) -> Result {
        let reserved = (size as u64).checked_add(mmu::UAT_PGSZ as u64).ok_or(EOVERFLOW)?;
        if self.uat.kernel_lower_vm().has_hole(reserved, align, range) {
            Ok(())
        } else {
            Err(crate::g17::capacity::refused(crate::g17::capacity::Site::LowerVa))
        }
    }

    /// Allocates a canonical low mapping, which can be aliased at the same
    /// address into an execution context without overlapping client objects.
    /// Small long-lived lower objects pack from the top of the dynamic range
    /// downward so they never pin freed pool holes near the low end.
    pub(crate) fn lower(
        &self,
        size: usize,
        align: u64,
        prot: mmu::Prot,
        cpu: CpuMap,
    ) -> Result<KernelObject> {
        self.lower_hole(size, align, self.uat.kernel_lower_dynamic_range())?;
        self.object(
            self.uat.kernel_lower_vm(),
            Placement::InHigh(self.uat.kernel_lower_dynamic_range(), align),
            size,
            prot,
            cpu,
        )
    }

    /// Places compute free-list backing in the lower dynamic range, packing
    /// top-down below the high-end headroom used by small long-lived objects so
    /// compute pools neither interleave with render pools (`InsertMode::Low`)
    /// nor trap small permanent objects beneath them. Falls back to the full
    /// lower dynamic range when the preferred subrange has no fitting hole.
    pub(crate) fn lower_pool(
        &self,
        size: usize,
        align: u64,
        prot: mmu::Prot,
        cpu: CpuMap,
    ) -> Result<KernelObject> {
        let full = self.uat.kernel_lower_dynamic_range();
        self.lower_hole(size, align, full.clone())?;
        let mut object = self.backing(size, cpu)?;
        let preferred = lower_compute_pool_range(full.clone());
        let mapping = if preferred.end > preferred.start {
            match object.map_highest(
                self.uat.kernel_lower_vm(),
                preferred,
                align,
                prot,
                mmu::UAT_PGSZ,
            ) {
                Ok(mapping) => Some(mapping),
                Err(error) if error == ENOSPC => None,
                Err(error) => return Err(error),
            }
        } else {
            None
        };
        let mapping = match mapping {
            Some(mapping) => mapping,
            None => object
                .map_highest(
                    self.uat.kernel_lower_vm(),
                    full,
                    align,
                    prot,
                    mmu::UAT_PGSZ,
                )
                .map_err(|error| {
                    if error == ENOSPC {
                        super::capacity::refused(super::capacity::Site::LowerVa)
                    } else {
                        error
                    }
                })?,
        };
        object.mapping = Some(mapping);
        Ok(object)
    }

    /// [`Self::lower`] write-combined backing that is not counted as kernel memory: the
    /// caller charges it to a client ([`crate::memacct::Charge::user`]).
    pub(crate) fn lower_user_charged(
        &self,
        size: usize,
        align: u64,
        prot: mmu::Prot,
    ) -> Result<KernelObject> {
        self.lower_hole(size, align, self.uat.kernel_lower_dynamic_range())?;
        KernelObject::with_object(gem::new_kernel_object_wc_user_charged(self.dev, size)?, size)?
            .placed(
                self.uat.kernel_lower_vm(),
                Placement::In(self.uat.kernel_lower_dynamic_range(), align),
                prot,
            )
    }

    /// Place fresh backing at one address in the canonical and both alias VMs.
    /// Render pools pack lowest-hole-first from the bottom of the lower dynamic
    /// range so equal-sized pools reuse each other's holes cleanly. A client
    /// may retain mappings after their canonical reservation is freed; retry
    /// only address collisions, keeping the same backing throughout.
    pub(crate) fn lower_with_aliases(
        &self,
        size: usize,
        align: u64,
        prot: mmu::Prot,
        cpu: CpuMap,
        aliases: [&mmu::Vm; 2],
    ) -> Result<(KernelObject, [mmu::KernelMapping; 2])> {
        if size == 0 || size % mmu::UAT_PGSZ != 0 {
            return Err(EINVAL);
        }
        let mut range = self.uat.kernel_lower_dynamic_range();
        self.lower_hole(size, align, range.clone())?;
        let mut object = self.backing(size, cpu)?;
        loop {
            let mapping = object
                .alias_in_lowest(
                    self.uat.kernel_lower_vm(),
                    range.clone(),
                    align,
                    prot,
                    mmu::UAT_PGSZ,
                )
                .map_err(|error| {
                    if error == ENOSPC {
                        crate::g17::capacity::refused(crate::g17::capacity::Site::LowerVa)
                    } else {
                        error
                    }
                })?;
            let address = mapping.iova();
            let end = address.checked_add(size as u64).ok_or(EOVERFLOW)?;
            // Partial aliases are destroyed before releasing the canonical
            // reservation, so a retry cannot expose its address prematurely.
            let mapped: core::result::Result<_, (Error, usize)> = (|| {
                let first = object.map_alias(aliases[0], address, prot)
                    .map_err(|error| (error, 0))?;
                let second = object.map_alias(aliases[1], address, prot)
                    .map_err(|error| (error, 1))?;
                Ok([first, second])
            })();
            match mapped {
                Ok(mapped) => {
                    object.mapping = Some(mapping);
                    return Ok((object, mapped));
                }
                Err((error, index)) if error == ENOSPC && end < range.end => {
                    drop(mapping);
                    let start = address + mmu::UAT_PGSZ as u64;
                    // Jump to an actual hole in the VM that refused the alias,
                    // rather than remapping backing at every intervening page.
                    let candidate = object.alias_in_lowest(
                        aliases[index], start..range.end, align, prot, 0,
                    ).map_err(|error| if error == ENOSPC {
                        crate::g17::capacity::refused(crate::g17::capacity::Site::AliasVa)
                    } else { error })?;
                    range.start = candidate.iova();
                    drop(candidate);
                }
                Err((error, _)) => return Err(error),
            }
        }
    }
}

/// Preferred subrange for compute free-list backing inside the lower dynamic
/// range: leaves a soft high-end headroom (one eighth of the range, capped at
/// 256 MiB, page-aligned) for small long-lived lower objects (`InsertMode::High`)
/// so transient compute pools neither interleave with render pools (`Low`) nor
/// trap permanent QID objects beneath them.
pub(crate) fn lower_compute_pool_range(range: Range<u64>) -> Range<u64> {
    const MAX_SMALL_HEADROOM: u64 = 256 * 1024 * 1024;
    let len = range.end.saturating_sub(range.start);
    let headroom = (len / 8).min(MAX_SMALL_HEADROOM) & !(mmu::UAT_PGSZ as u64 - 1);
    range.start..range.end.saturating_sub(headroom)
}

#[kernel::macros::kunit_tests(asahi_g17_lower_placement)]
mod lower_placement_tests {
    use super::*;
    use kernel::drm::mm;

    #[test]
    fn compute_pool_range_leaves_page_aligned_headroom() {
        let narrow = crate::hw::t8140::dynamic::LOWER;
        let narrow_pref = lower_compute_pool_range(narrow.clone());
        assert_eq!(narrow_pref.start, narrow.start);
        assert!(narrow_pref.end < narrow.end);
        assert_eq!((narrow.end - narrow_pref.end) % mmu::UAT_PGSZ as u64, 0);
        assert_eq!(narrow.end - narrow_pref.end, (narrow.end - narrow.start) / 8);

        let wide = crate::hw::t8140::dynamic::WIDE_LOWER;
        let wide_pref = lower_compute_pool_range(wide.clone());
        assert_eq!(wide_pref.start, wide.start);
        assert_eq!(wide.end - wide_pref.end, 256 * 1024 * 1024);

        let tiny = 0x1000_0000u64..0x1004_0000u64;
        let tiny_pref = lower_compute_pool_range(tiny.clone());
        assert_eq!(tiny_pref.start, tiny.start);
        assert!(tiny_pref.end <= tiny.end);
        assert_eq!((tiny.end - tiny_pref.end) % mmu::UAT_PGSZ as u64, 0);
    }

    #[test]
    fn segregated_placement_avoids_fragmentation_under_mixed_churn() {
        let range = crate::hw::t8140::dynamic::LOWER;
        let align = mmu::UAT_PGSZ as u64;
        let render_span = super::super::freelist::RENDER_POOL_SPAN;
        let compute_span = super::super::freelist::pool_span(60);
        let small_size = 64 * 1024u64;
        let compute_pref = lower_compute_pool_range(range.clone());

        let mut mm = mm::Allocator::new(range.start, range.end - range.start, ()).unwrap();

        let place_small = |mm: &mut mm::Allocator<(), ()>| {
            mm.insert_node_in_range((), small_size, align, 0, range.start, range.end, mm::InsertMode::High)
        };
        let place_render = |mm: &mut mm::Allocator<(), ()>| {
            mm.insert_node_in_range((), render_span, align, 0, range.start, range.end, mm::InsertMode::Low)
        };
        let place_compute = |mm: &mut mm::Allocator<(), ()>| {
            mm.insert_node_in_range(
                (), compute_span, align, 0,
                compute_pref.start, compute_pref.end, mm::InsertMode::High,
            ).or_else(|_| {
                mm.insert_node_in_range(
                    (), compute_span, align, 0,
                    range.start, range.end, mm::InsertMode::High,
                )
            })
        };

        // Long-lived desktop render pools and permanent QID objects.
        let mut desktop = KVec::with_capacity(14, GFP_KERNEL).unwrap();
        let mut permanent = KVec::with_capacity(96, GFP_KERNEL).unwrap();
        for _ in 0..14 {
            desktop.push(place_render(&mut mm).unwrap(), GFP_KERNEL).unwrap();
        }
        for _ in 0..32 {
            permanent.push(place_small(&mut mm).unwrap(), GFP_KERNEL).unwrap();
        }

        // Churn interleaved render pools, compute pools, and newly created permanent QID objects.
        let mut renders = KVec::with_capacity(10, GFP_KERNEL).unwrap();
        let mut computes = KVec::with_capacity(10, GFP_KERNEL).unwrap();
        for round in 0..20usize {
            for _ in 0..10 {
                let c = place_compute(&mut mm).unwrap();
                let r = place_render(&mut mm).unwrap();
                // Render pools stay below compute pools; permanent objects stay above both.
                assert!(r.start() + render_span <= c.start());
                computes.push(c, GFP_KERNEL).unwrap();
                renders.push(r, GFP_KERNEL).unwrap();
            }
            // Drop half the transient pools and allocate permanent QID objects during the churn.
            for _ in 0..5 {
                let _ = renders.pop();
                let _ = computes.pop();
            }
            if round < 16 {
                let s = place_small(&mut mm).unwrap();
                assert!(s.start() >= compute_pref.end);
                permanent.push(s, GFP_KERNEL).unwrap();
            }
            renders.clear();
            computes.clear();
        }

        // After churn, the entire remaining range between desktop render pools and small objects
        // can still hold a full wave of render pools with zero fragmentation refusals.
        let mut wave = KVec::with_capacity(20, GFP_KERNEL).unwrap();
        for _ in 0..20 {
            wave.push(place_render(&mut mm).unwrap(), GFP_KERNEL).unwrap();
        }
        drop(wave);
        drop(permanent);
        drop(desktop);
    }

    #[test]
    fn compute_pool_falls_back_into_headroom_when_preferred_subrange_is_full() {
        let range = crate::hw::t8140::dynamic::LOWER;
        let align = mmu::UAT_PGSZ as u64;
        let compute_pref = lower_compute_pool_range(range.clone());
        let compute_span = super::super::freelist::pool_span(60);

        let mut mm = mm::Allocator::new(range.start, range.end - range.start, ()).unwrap();
        // Fill the entire preferred subrange with one block.
        let blocker = mm.insert_node_in_range(
            (),
            compute_pref.end - compute_pref.start,
            align,
            0,
            compute_pref.start,
            compute_pref.end,
            mm::InsertMode::Low,
        ).unwrap();

        // Preferred subrange refuses with ENOSPC, full-range fallback succeeds in the headroom.
        assert!(mm.insert_node_in_range(
            (), compute_span, align, 0, compute_pref.start, compute_pref.end, mm::InsertMode::High,
        ).is_err());
        let fallback = mm.insert_node_in_range(
            (), compute_span, align, 0, range.start, range.end, mm::InsertMode::High,
        ).unwrap();
        assert!(fallback.start() >= compute_pref.end);
        drop(fallback);
        drop(blocker);
    }
}

#[kernel::macros::kunit_tests(asahi_g17_exposure)]
mod exposure_tests {
    use super::*;

    #[test]
    fn untracked_and_exposed_objects_wait_for_the_fence() {
        assert!(!never_exposed(None));
        let exposure = Exposure::new();
        exposure.expose();
        assert!(!never_exposed(Some(&exposure)));
        assert!(!never_exposed(Some(&Exposure::assumed())));
    }

    #[test]
    fn an_unexposed_or_withdrawn_object_is_unmapped_at_once() {
        assert!(never_exposed(Some(&Exposure::new())));
        let exposure = Exposure::assumed();
        exposure.withdraw();
        assert!(never_exposed(Some(&exposure)));
    }
}

/// Families whose upper mappings remain cached and installed until firmware
/// stops, even after the logical owner releases the object.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum Family {
    Descriptor = 0,
    WorkState = 1,
    QueueState = 2,
    QueueConfig = 3,
    /// An M5 context's scheduler page, whose mapping the M5 firmware caches.
    Scheduler = 4,
}

const POOL_FAMILIES: usize = 5;
const POOL_SLOTS: usize = 64;
const POOL_BYTES: usize = 128 * 1024 * 1024;

/// How far the address of a cached work state reached the firmware, which decides the fence
/// the object waits for when it comes back (see `Pool::return_object`). Set only on the
/// A18 Pro ([`super::fw::Variant::objects_after_release`]): the lease of each cached work state
/// carries one, and its context updates it whenever it hands the address out or lets go of it.
pub(crate) struct ReturnMark(AtomicU64);

/// Work-state return classes, counted in the capacity snapshot.
const RETURN_UNSEEN: usize = 0;
const RETURN_RELEASED: usize = 1;
const RETURN_STRICT: usize = 2;

impl ReturnMark {
    /// The address never left its context: no record or command names the object.
    const UNSEEN: u64 = 0;
    /// A queue record or command may name the object.
    const STRICT: u64 = u64::MAX - 1;
    /// A compute queue record kept installed after its owner let go named the object. The
    /// record is rewritten when the queue is bound again, possibly for another VM, and no
    /// control record shows when the firmware stops following the old one, so the object
    /// keeps the strict fence whatever its owner does later. Any other value is the
    /// control-ring witness at which the owner's release was found consumed.
    const RETAINED: u64 = u64::MAX;

    fn new() -> Self {
        Self(AtomicU64::new(Self::UNSEEN))
    }

    /// The address is being written to a queue record or command.
    pub(crate) fn expose(&self) {
        let _ = self.0.fetch_update(Ordering::AcqRel, Ordering::Acquire, |mark| {
            (mark != Self::STRICT && mark != Self::RETAINED).then_some(Self::STRICT)
        });
    }

    /// A queue record that outlives its owner names the object (see `RETAINED`).
    pub(crate) fn retain(&self) {
        self.0.store(Self::RETAINED, Ordering::Release);
    }

    /// The firmware has consumed the owner's scheduler release, `witnessed` control records
    /// in, and the owner's work list was empty. Only an exposed object changes: an unseen one
    /// needs no fence and a retained one keeps the strict fence.
    pub(crate) fn released(&self, witnessed: u64) {
        let _ = self.0.compare_exchange(
            Self::STRICT,
            witnessed.clamp(1, Self::STRICT - 1),
            Ordering::AcqRel,
            Ordering::Acquire,
        );
    }

    /// The return class of a work state and the fence it waits for. One without a mark keeps
    /// the strict fence.
    fn fence(mark: Option<&Self>) -> (usize, u64) {
        match mark.map_or(Self::STRICT, |mark| mark.0.load(Ordering::Acquire)) {
            Self::UNSEEN => (RETURN_UNSEEN, 0),
            // The fence 34b438de added for an M4 Pro crash on a recycled work state.
            Self::STRICT | Self::RETAINED => (RETURN_STRICT, super::channel::control_fence()),
            // Already met: the witness only grows.
            witnessed => (RETURN_RELEASED, witnessed),
        }
    }
}

/// Whether its owner handed the address of an unpooled object to the firmware. An owner whose
/// accessors call [`Self::expose`] before any record, command or control message may name the
/// object attaches one with [`PooledObject::defer_once_exposed`]. Until it is exposed nothing
/// the firmware reads names the object, so when it is dropped it is unmapped at once instead
/// of waiting for the control fence (`Pool::defer_object`): a queue created and closed without
/// any work publishes no control record that would meet that fence. An unpooled object without
/// one always waits for the fence.
pub(crate) struct Exposure(AtomicBool);

impl Exposure {
    pub(crate) fn new() -> Self {
        Self(AtomicBool::new(false))
    }

    /// The address is being handed to the firmware: a record, command or control message may
    /// name the object from now on.
    pub(crate) fn expose(&self) {
        self.0.store(true, Ordering::Release);
    }

    /// For objects whose addresses reach the firmware on paths that do not call
    /// [`Self::expose`]: dropped uncached, they wait for the control fence as without an
    /// exposure, unless their owner [withdraws](Self::withdraw) it first.
    pub(crate) fn assumed() -> Self {
        Self(AtomicBool::new(true))
    }

    /// Only for an owner whose objects failed to install before any of their addresses was
    /// handed to the firmware: nothing the firmware reads names them, so they are unmapped at
    /// once when dropped instead of waiting for a control record that may not come.
    pub(crate) fn withdraw(&self) {
        self.0.store(false, Ordering::Release);
    }

    fn exposed(&self) -> bool {
        self.0.load(Ordering::Acquire)
    }
}

/// Whether a returned uncached object may be unmapped at once instead of waiting for the
/// control fence: its owner tracks its exposure, and nothing the firmware reads names it.
fn never_exposed(exposure: Option<&Exposure>) -> bool {
    exposure.is_some_and(|exposure| !exposure.exposed())
}

struct Retained {
    object: KernelObject,
    prefix: usize,
    cpu: CpuMap,
    poisoned: bool,
    /// Return order: reuse takes the object returned longest ago.
    order: u64,
    /// Firmware progress after which the previous owner's references are gone
    /// (see [`super::channel::control_fence`]).
    fence: u64,
    /// Cached queue records: reused only once a scheduler release published after `fence`
    /// is consumed (see [`super::channel::release_witnessed`]).
    flush: bool,
}

impl Retained {
    fn ready(&self, witnessed: u64, released: u64) -> bool {
        if self.flush { released > self.fence } else { self.fence <= witnessed }
    }
}

struct PoolInner {
    returned: KVec<Option<Retained>>,
    reserved: [usize; POOL_FAMILIES],
    bytes: usize,
    stopped: bool,
    /// Objects the firmware may still reference after their owner dropped them, kept mapped
    /// and out of reuse until firmware stop (see [`PooledObject::retain_until_stop`]).
    kept: KVec<KernelObject>,
    kept_bytes: usize,
    /// Kept objects still owned by their users, whose list entries are reserved.
    kept_reserved: usize,
    /// Uncached objects their owner dropped, kept mapped until the firmware has met their
    /// fence (see `Pool::defer_object`), with that fence.
    deferred: KVec<(KernelObject, u64)>,
    deferred_bytes: usize,
    /// Uncached objects still owned by their users, whose list entries are reserved.
    deferred_reserved: usize,
    /// Uncached objects unmapped at their drop because their address never reached the
    /// firmware ([`Exposure`]).
    unexposed_freed: u64,
    /// Objects returned so far, ordering the reuse cache.
    returns: u64,
    /// Reuses that had to take an object whose fence the firmware had not met yet, per family.
    /// Reuse waits for the fence, so this stays zero; the snapshot keeps the count.
    fence_overruns: [u64; POOL_FAMILIES],
    /// Fresh objects left uncached because their family had no room, per family.
    uncached: [u64; POOL_FAMILIES],
    /// Work states returned per class (see `ReturnMark::fence`); only the A18 Pro counts.
    work_returns: [u64; 3],
}

/// Retained objects past this many are still retained, with one warning.
const KEPT_WARN: usize = 256;

/// Per-device cache-safe object recycling. Every converted mapping reserves
/// one return slot before its page-table attributes change. Active leases and
/// poisoned mappings count against the same capacity as reusable objects.
#[pin_data]
pub(crate) struct Pool {
    #[pin]
    inner: kernel::sync::Mutex<PoolInner>,
    /// [`super::fw::Variant::objects_after_release`].
    after_release: bool,
}

struct CacheLease {
    pool: kernel::sync::Arc<Pool>,
    family: Family,
    prefix: usize,
    cpu: CpuMap,
    poisoned: bool,
    /// A work state's [`ReturnMark`], on the A18 Pro.
    mark: Option<kernel::sync::Arc<ReturnMark>>,
}

/// A firmware object whose cached mapping is returned to its device pool
/// instead of being unmapped while either firmware processor can reference it.
pub(crate) struct PooledObject {
    object: core::mem::ManuallyDrop<KernelObject>,
    lease: Option<CacheLease>,
    /// The pool keeping this object until firmware stop, and whether `reserve_kept` took its
    /// list entry.
    keep: Option<(kernel::sync::Arc<Pool>, bool)>,
    /// The pool that keeps this uncached object mapped until its fence once it is dropped.
    defer: Option<kernel::sync::Arc<Pool>>,
    /// Whether the owner exposed this uncached object to the firmware; none counts as exposed.
    exposure: Option<kernel::sync::Arc<Exposure>>,
    /// The holder's client charged for a pooled object while it holds it
    /// ([`Allocator::lease_charge`]); dropped with this, when the object goes back to the pool.
    _charge: Option<LeaseCharge>,
}

impl core::ops::Deref for PooledObject {
    type Target = KernelObject;
    fn deref(&self) -> &Self::Target {
        &self.object
    }
}
impl core::ops::DerefMut for PooledObject {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.object
    }
}
impl PooledObject {
    /// The firmware may still reference this object after its owner drops it: keep it mapped
    /// and never hand it out again before firmware stop. It leaves the reuse cache, so it
    /// does not take cache capacity. Call from sleepable context: this reserves the list
    /// entry, so the drop, wherever it happens, does not allocate.
    pub(crate) fn retain_until_stop(&mut self, pool: &kernel::sync::Arc<Pool>) {
        if self.keep.is_none() {
            let reserved = pool.reserve_kept();
            self.keep = Some((pool.clone(), reserved));
        }
    }

    /// Its owner hands this object's address to the firmware only after `exposure.expose()`:
    /// dropped uncached before that, it is unmapped at once (see [`Exposure`]). A cached object
    /// keeps the fence its return decides.
    pub(crate) fn defer_once_exposed(&mut self, exposure: &kernel::sync::Arc<Exposure>) {
        self.exposure = Some(exposure.clone());
    }

    /// The mark its owner keeps up to date, for a cached work state on the A18 Pro.
    pub(crate) fn return_mark(&self) -> Option<kernel::sync::Arc<ReturnMark>> {
        self.lease.as_ref().and_then(|lease| lease.mark.clone())
    }
}

impl Drop for PooledObject {
    fn drop(&mut self) {
        // SAFETY: This destructor is the only operation that moves `object`
        // out; ManuallyDrop prevents a second implicit drop of the field.
        let object = unsafe { core::mem::ManuallyDrop::take(&mut self.object) };
        let defer = self.defer.take();
        if let Some((pool, reserved)) = self.keep.take() {
            if let Some(defer) = &defer {
                defer.cancel_deferred();
            }
            pool.keep_object(object, self.lease.take(), reserved);
            return;
        }
        match (self.lease.take(), defer) {
            (Some(lease), _) => lease.pool.return_object(object, &lease),
            // No cache slot: the firmware may follow the owner's pointers into this object
            // exactly as into a cached one, so it stays mapped until the same fence, unless
            // its address never reached the firmware.
            (None, Some(pool)) => pool.defer_object(object, self.exposure.take()),
            (None, None) => drop(object),
        }
    }
}

impl Pool {
    pub(crate) fn new(after_release: bool) -> Result<kernel::sync::Arc<Self>> {
        let mut returned = KVec::with_capacity(POOL_FAMILIES * POOL_SLOTS, GFP_KERNEL)?;
        for _ in 0..POOL_FAMILIES * POOL_SLOTS {
            returned.push(None, GFP_KERNEL)?;
        }
        kernel::sync::Arc::pin_init(
            pin_init!(Self {
                inner <- kernel::new_mutex!(PoolInner {
                    returned, reserved: [0; POOL_FAMILIES], bytes: 0, stopped: false, kept: KVec::new(),
                    kept_bytes: 0, kept_reserved: 0, deferred: KVec::new(), deferred_bytes: 0,
                    deferred_reserved: 0, unexposed_freed: 0, returns: 0, fence_overruns: [0; POOL_FAMILIES],
                    uncached: [0; POOL_FAMILIES], work_returns: [0; 3],
                }, "g17::object::Pool"),
                after_release,
            }),
            GFP_KERNEL,
        )
    }

    /// Allocates or reuses a matching object. A non-zero `prefix` maps `[0..prefix)`
    /// firmware-cached; `prefix == 0` keeps the whole mapping uncached (for objects
    /// that both firmware and host write) while still retaining and fencing the VA
    /// in the pool. Capacity pressure leaves a fresh mapping unpooled and uncached,
    /// preserving allocation and submission concurrency.
    ///
    /// The firmware may still follow a previous owner's pointers into a returned object
    /// until it has processed that owner's release. Reuse takes the matching object
    /// returned longest ago once its fence is met (see `return_object`), and never one whose
    /// fence is not met. With no room for a fresh pooled object, a fresh one stays unpooled;
    /// its drop keeps it mapped until the fence too, once its address reached the firmware
    /// (see `defer_object`).
    pub(crate) fn allocate(
        self: &kernel::sync::Arc<Self>,
        alloc: &Allocator<'_>,
        family: Family,
        size: usize,
        prefix: usize,
        prot: mmu::Prot,
        cpu: CpuMap,
    ) -> Result<PooledObject> {
        let family_index = family as usize;
        let begin = family_index * POOL_SLOTS;
        let witnessed = super::channel::control_witnessed();
        let released = super::channel::release_witnessed();
        self.reap_deferred(witnessed);
        // On the A18 Pro a cached work state carries a ReturnMark, allocated before an entry is
        // taken so that a failure loses no returned object, and is never reused before its fence.
        let marked = self.after_release && family == Family::WorkState;
        // The client's charge for holding a pooled object (see the slot reservation below).
        let mut charge = alloc.lease_charge(size)?;
        let mark = if marked {
            Some(kernel::sync::Arc::new(ReturnMark::new(), GFP_KERNEL)?)
        } else {
            None
        };
        let reused = {
            let mut inner = self.inner.lock();
            if inner.stopped {
                return Err(ENODEV);
            }
            let mut oldest: Option<(usize, u64, bool)> = None;
            for (index, entry) in inner.returned[begin..begin + POOL_SLOTS].iter().enumerate() {
                let Some(entry) = entry.as_ref().filter(|entry| {
                    !entry.poisoned
                        && entry.object.size() == size
                        && entry.prefix == prefix
                        && entry.cpu == cpu
                }) else {
                    continue;
                };
                let ready = entry.ready(witnessed, released);
                if oldest.is_none_or(|(_, order, best_ready)| {
                    (ready && !best_ready) || (ready == best_ready && entry.order < order)
                }) {
                    oldest = Some((begin + index, entry.order, ready));
                }
            }
            match oldest {
                Some((index, _, true)) => inner.returned[index].take(),
                _ => None,
            }
        };
        let lease = || CacheLease {
            pool: self.clone(),
            family,
            prefix,
            cpu,
            poisoned: false,
            mark: mark.clone(),
        };
        if let Some(mut entry) = reused {
            entry.object.bytes_mut().fill(0);
            core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
            return Ok(PooledObject {
                object: core::mem::ManuallyDrop::new(entry.object),
                lease: Some(lease()),
                keep: None,
                exposure: None,
                defer: None,
                _charge: charge,
            });
        }
        // The slot is taken before the object is allocated: a pooled object is the pool's
        // memory, recycled across clients and firmware-cached, and its client is charged only
        // while it holds it. One the pool has no room for is the client's own, charged to it and
        // to its memory cgroup until it is unmapped at its fence.
        let reserved = {
            let mut inner = self.inner.lock();
            if inner.stopped {
                return Err(ENODEV);
            }
            if inner.reserved[family_index] == POOL_SLOTS
                || inner
                    .bytes
                    .checked_add(size)
                    .is_none_or(|bytes| bytes > POOL_BYTES)
            {
                inner.uncached[family_index] += 1;
                false
            } else {
                inner.reserved[family_index] += 1;
                inner.bytes += size;
                true
            }
        };
        let allocated = if reserved {
            alloc.pool_kernel(size, mmu::UAT_PGSZ as u64, prot, cpu)
        } else {
            // The object carries its own charge.
            charge = None;
            alloc.kernel(size, mmu::UAT_PGSZ as u64, prot, cpu)
        };
        let object = match allocated {
            Ok(object) => object,
            Err(error) => {
                let mut inner = self.inner.lock();
                if reserved {
                    inner.reserved[family_index] -= 1;
                    inner.bytes -= size;
                } else {
                    inner.uncached[family_index] -= 1;
                }
                return Err(error);
            }
        };
        let mut result = PooledObject {
            object: core::mem::ManuallyDrop::new(object),
            lease: reserved.then(lease),
            keep: None,
            exposure: None,
            defer: None,
            _charge: charge,
        };
        if !reserved {
            // Nothing names the object yet: a failed reservation just frees it.
            self.reserve_deferred()?;
            result.defer = Some(self.clone());
            return Ok(result);
        }
        if prefix == 0 {
            return Ok(result);
        }
        let (proof, mutated) = match result.mapping.as_ref() {
            // SAFETY: The allocator just created the private mapping. No
            // pointer or alias has been published; its reserved lease retains
            // it until processor stop if any attribute change was attempted.
            Some(mapping) => unsafe { mapping.set_fw_cached_prefix(prefix) },
            None => (Err(EINVAL), false),
        };
        match proof {
            Ok(_) => Ok(result),
            Err(error) if mutated => {
                if let Some(lease) = &mut result.lease {
                    lease.poisoned = true;
                }
                // Drop retains the unproven mapping but never makes it reusable.
                Err(error)
            }
            Err(_) => {
                result.lease = None;
                {
                    let mut inner = self.inner.lock();
                    inner.reserved[family_index] -= 1;
                    inner.bytes -= size;
                }
                self.reserve_deferred()?;
                result.defer = Some(self.clone());
                Ok(result)
            }
        }
    }

    fn return_object(&self, object: KernelObject, lease: &CacheLease) {
        let mut inner = self.inner.lock();
        let family = lease.family as usize;
        if inner.stopped {
            inner.reserved[family] -= 1;
            inner.bytes -= object.size();
            drop(inner);
            drop(object);
            return;
        }
        let begin = family * POOL_SLOTS;
        inner.returns += 1;
        let order = inner.returns;
        // The firmware writes cached queue records, and meeting their fence does not show that
        // it no longer holds their lines. A release published after the fence does: it flushes
        // the firmware data cache.
        let flush = lease.family == Family::QueueState && lease.prefix != 0;
        let fence = match lease.family {
            // On the A18 Pro a work state's owner records how far its address reached the
            // firmware: one never named needs no fence, and one whose owner's release was
            // consumed with an empty work list is reused at once. One a record or command may
            // still name keeps the strict fence.
            Family::WorkState if self.after_release => {
                let (class, fence) = ReturnMark::fence(lease.mark.as_deref());
                inner.work_returns[class] += 1;
                fence
            }
            // These families come back only after their owner's release was consumed, or
            // unseen by the firmware.
            Family::Descriptor | Family::QueueState | Family::QueueConfig if self.after_release => {
                super::channel::control_published()
            }
            // Scheduler pages, and every family on the other GPUs.
            _ => super::channel::control_fence(),
        };
        for slot in &mut inner.returned[begin..begin + POOL_SLOTS] {
            if slot.is_none() {
                *slot = Some(Retained {
                    object,
                    prefix: lease.prefix,
                    cpu: lease.cpu,
                    poisoned: lease.poisoned,
                    order,
                    fence,
                    flush,
                });
                return;
            }
        }
        // A private CacheLease reserves capacity before conversion, so a
        // missing slot means host accounting corruption. Never unmap a cached
        // object the firmware may still hold in that failure case.
        pr_err!("G17 cached-object return capacity was lost\n");
        core::mem::forget(object);
    }

    /// Room for one more deferred object, taken by the matching `defer_object` or given back
    /// by `cancel_deferred`, so that the drop does not allocate.
    fn reserve_deferred(&self) -> Result {
        let mut inner = self.inner.lock();
        if inner.stopped {
            return Err(ENODEV);
        }
        let pending = inner.deferred_reserved + 1;
        if inner.deferred.capacity() - inner.deferred.len() < pending {
            inner.deferred.reserve(pending, GFP_KERNEL)?;
        }
        inner.deferred_reserved = pending;
        Ok(())
    }

    fn cancel_deferred(&self) {
        let mut inner = self.inner.lock();
        inner.deferred_reserved = inner.deferred_reserved.saturating_sub(1);
    }

    /// An uncached object came back. It has no slot in the reuse cache, but the firmware may
    /// still follow its previous owner's pointers into it like into a cached one: keep it
    /// mapped until the strict fence, then unmap it (`reap_deferred`). One whose owner never
    /// exposed it (`exposure`, see [`Exposure`]) is named by nothing the firmware reads and is
    /// unmapped at once, so that the list grows only with objects the firmware saw.
    fn defer_object(&self, object: KernelObject, exposure: Option<kernel::sync::Arc<Exposure>>) {
        let unexposed = never_exposed(exposure.as_deref());
        let mut inner = self.inner.lock();
        inner.deferred_reserved = inner.deferred_reserved.saturating_sub(1);
        if inner.stopped || unexposed {
            if unexposed {
                inner.unexposed_freed += 1;
            }
            // Mapping teardown must not run while the pool mutex is held.
            drop(inner);
            drop(object);
            return;
        }
        let fence = super::channel::control_fence();
        let size = object.size();
        if inner.deferred.len() == KEPT_WARN {
            kernel::pr_warn_once!(
                "G17 keeps {} uncached firmware objects until their control fence\n",
                KEPT_WARN
            );
        }
        // reserve_deferred reserved the entry; this never allocates.
        match inner.deferred.push_within_capacity((object, fence)) {
            Ok(()) => inner.deferred_bytes += size,
            Err(error) => {
                // Never unmap an object the firmware may still reference.
                pr_err!("G17 could not record an uncached firmware object; leaking it\n");
                core::mem::forget(error.0);
            }
        }
        drop(inner);
        self.reap_deferred(super::channel::control_witnessed());
    }

    /// Unmaps the deferred objects whose fence the firmware has met.
    pub(super) fn reap_deferred(&self, witnessed: u64) {
        loop {
            let entry = {
                let mut inner = self.inner.lock();
                let Some(index) = inner.deferred.iter().position(|(_, fence)| *fence <= witnessed)
                else {
                    return;
                };
                let entry = inner.deferred.swap_remove(index);
                inner.deferred_bytes -= entry.0.size();
                entry
            };
            // Mapping teardown must not run while the pool mutex is held.
            drop(entry);
        }
    }

    /// Room for one more kept object, taken by the matching `keep_object`. Returns whether
    /// it was reserved; after a failed allocation that drop leaks the object instead.
    fn reserve_kept(&self) -> bool {
        let mut inner = self.inner.lock();
        let pending = inner.kept_reserved + 1;
        if inner.kept.capacity() - inner.kept.len() < pending
            && inner.kept.reserve(pending, GFP_KERNEL).is_err()
        {
            return false;
        }
        inner.kept_reserved = pending;
        true
    }

    fn keep_object(&self, object: KernelObject, lease: Option<CacheLease>, reserved: bool) {
        let mut inner = self.inner.lock();
        if reserved {
            inner.kept_reserved = inner.kept_reserved.saturating_sub(1);
        }
        if let Some(lease) = &lease {
            // The object leaves the reuse cache and its capacity.
            inner.reserved[lease.family as usize] -= 1;
            inner.bytes -= object.size();
        }
        if inner.stopped {
            drop(inner);
            drop(object);
            return;
        }
        let size = object.size();
        if inner.kept.len() == KEPT_WARN {
            pr_warn!("G17 keeps {} firmware-linked objects until the GPU firmware restarts\n", KEPT_WARN);
        }
        if !reserved {
            // Another kept object's reservation must not be used: leak this one instead.
            pr_err!("G17 could not record a firmware-linked object; leaking it\n");
            core::mem::forget(object);
            return;
        }
        // retain_until_stop reserved the entry; this never allocates.
        match inner.kept.push_within_capacity(object) {
            Ok(()) => inner.kept_bytes += size,
            Err(error) => {
                // Never unmap an object the firmware may still reference.
                pr_err!("G17 could not record a firmware-linked object; leaking it\n");
                core::mem::forget(error.0);
            }
        }
    }

    /// Releases retained mappings after both firmware processors have stopped.
    /// Active objects returned later observe the same stop witness.
    pub(crate) fn stop_after_firmware(&self) {
        let kept = {
            let mut inner = self.inner.lock();
            inner.stopped = true;
            inner.kept_bytes = 0;
            inner.deferred_bytes = 0;
            (core::mem::take(&mut inner.kept), core::mem::take(&mut inner.deferred))
        };
        // Mapping teardown must not run while the pool mutex is held.
        drop(kept);
        for index in 0..POOL_FAMILIES * POOL_SLOTS {
            let entry = {
                let mut inner = self.inner.lock();
                let entry = inner.returned[index].take();
                if let Some(entry) = &entry {
                    inner.reserved[index / POOL_SLOTS] -= 1;
                    inner.bytes -= entry.object.size();
                }
                entry
            };
            // Mapping teardown must not run while the pool mutex is held.
            drop(entry);
        }
    }
}

impl Pool {
    pub(crate) fn write_capacity(&self, f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
        let inner = self.inner.lock();
        let witnessed = super::channel::control_witnessed();
        let released = super::channel::release_witnessed();
        let waiting = |entry: &&Retained| !entry.ready(witnessed, released);
        for family in 0..POOL_FAMILIES {
            let entries = &inner.returned[family * POOL_SLOTS..(family + 1) * POOL_SLOTS];
            writeln!(f, concat!("cached_objects_{} used={} total={} returned={} poisoned={} ",
                                "waiting={} overruns={} uncached={}"),
                     family, inner.reserved[family], POOL_SLOTS, entries.iter().flatten().count(),
                     entries.iter().flatten().filter(|entry| entry.poisoned).count(),
                     entries.iter().flatten().filter(waiting).count(),
                     inner.fence_overruns[family], inner.uncached[family])?;
        }
        writeln!(f, "cached_object_bytes used={} total={}", inner.bytes, POOL_BYTES)?;
        writeln!(f, "cached_objects_fenced waiting={} overruns={}",
                 inner.returned.iter().flatten().filter(waiting).count(),
                 inner.fence_overruns.iter().sum::<u64>())?;
        writeln!(f, "workstate_returns unseen={} released={} strict={}",
                 inner.work_returns[RETURN_UNSEEN], inner.work_returns[RETURN_RELEASED],
                 inner.work_returns[RETURN_STRICT])?;
        writeln!(f, "firmware_linked_objects kept={} bytes={}", inner.kept.len(), inner.kept_bytes)?;
        writeln!(f, "uncached_objects_fenced waiting={} bytes={} unexposed_freed={}", inner.deferred.len(),
                 inner.deferred_bytes, inner.unexposed_freed)
    }
}
