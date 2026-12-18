// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! GPU kernel object allocator.
//!
//! This kernel driver needs to manage a large number of GPU objects, in both firmware/kernel
//! address space and user address space. This module implements a simple grow-only heap allocator
//! based on the DRM MM range allocator, and a debug allocator that allocates each object as a
//! separate GEM object.
//!
//! Allocations may optionally have debugging enabled, which adds preambles that store metadata
//! about the allocation. This is useful for live debugging using the hypervisor or postmortem
//! debugging with a GPU memory snapshot, since it makes it easier to identify use-after-free and
//! caching issues.

use kernel::{
    drm::mm,
    error::Result,
    io::Io,
    prelude::*,
    str::CString, //
};

use crate::debug::*;
use crate::driver::{
    AsahiDevRef,
    AsahiDevice,
    AsahiDrmDevice, //
};
use crate::fw::types::Zeroable;
use crate::mmu;
use crate::object::{
    GpuArray,
    GpuObject,
    GpuOnlyArray,
    GpuStruct,
    GpuWeakPointer, //
};
use crate::util::RangeExt;

use core::cmp::Ordering;
use core::fmt;
use core::fmt::{
    Debug,
    Formatter, //
};
use core::marker::PhantomData;
use core::mem;
use core::ops::Range;
use core::ptr::NonNull;

const DEBUG_CLASS: DebugFlags = DebugFlags::Alloc;

#[cfg(not(CONFIG_DRM_ASAHI_DEBUG_ALLOCATOR))]
/// The driver-global allocator type
pub(crate) type DefaultAllocator = HeapAllocator;

#[cfg(not(CONFIG_DRM_ASAHI_DEBUG_ALLOCATOR))]
/// The driver-global allocation type
pub(crate) type DefaultAllocation = HeapAllocation;

#[cfg(CONFIG_DRM_ASAHI_DEBUG_ALLOCATOR)]
/// The driver-global allocator type
pub(crate) type DefaultAllocator = SimpleAllocator;

#[cfg(CONFIG_DRM_ASAHI_DEBUG_ALLOCATOR)]
/// The driver-global allocation type
pub(crate) type DefaultAllocation = SimpleAllocation;

/// Represents a raw allocation (without any type information).
pub(crate) trait RawAllocation {
    /// Returns the CPU-side pointer (if CPU mapping is enabled) as a byte non-null pointer.
    fn ptr(&self) -> Option<NonNull<u8>>;
    /// Returns the GPU VA pointer as a u64.
    fn gpu_ptr(&self) -> u64;
    /// Returns the AsahiDevice that owns this allocation.
    fn device(&self) -> &AsahiDevice;
}

/// Represents a typed allocation.
pub(crate) trait Allocation<T>: Debug {
    /// Returns the typed CPU-side pointer (if CPU mapping is enabled).
    fn ptr(&self) -> Option<NonNull<T>>;
    /// Returns the GPU VA pointer as a u64.
    fn gpu_ptr(&self) -> u64;
    /// Returns the size of the allocation in bytes.
    fn size(&self) -> usize;
    /// Returns the AsahiDevice that owns this allocation.
    fn device(&self) -> &AsahiDevice;
}

/// A generic typed allocation wrapping a RawAllocation.
///
/// This is currently the only Allocation implementation, since it is shared by all allocators.
///
/// # Invariants
/// The alloaction at `alloc` must have a size equal or greater than `alloc_size` plus `debug_offset` plus `padding`.
pub(crate) struct GenericAlloc<T, U: RawAllocation> {
    alloc: U,
    alloc_size: usize,
    debug_offset: usize,
    padding: usize,
    tag: u32,
    pad_word: u32,
    _p: PhantomData<T>,
}

impl<T, U: RawAllocation> Allocation<T> for GenericAlloc<T, U> {
    /// Returns a pointer to the inner (usable) part of the allocation.
    fn ptr(&self) -> Option<NonNull<T>> {
        // SAFETY: self.debug_offset is always within the allocation per the invariant, so is safe to add
        // to the base pointer.
        unsafe { self.alloc.ptr().map(|p| p.add(self.debug_offset).cast()) }
    }
    /// Returns the GPU pointer to the inner (usable) part of the allocation.
    fn gpu_ptr(&self) -> u64 {
        self.alloc.gpu_ptr() + self.debug_offset as u64
    }
    /// Returns the size of the inner (usable) part of the allocation.
    fn size(&self) -> usize {
        self.alloc_size
    }
    fn device(&self) -> &AsahiDevice {
        self.alloc.device()
    }
}

impl<T, U: RawAllocation> Debug for GenericAlloc<T, U> {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.debug_struct(core::any::type_name::<GenericAlloc<T, U>>())
            .field("ptr", &format_args!("{:?}", self.ptr()))
            .field("gpu_ptr", &format_args!("{:#X?}", self.gpu_ptr()))
            .field("size", &format_args!("{:#X?}", self.size()))
            .finish()
    }
}

/// Debugging data associated with an allocation, when debugging is enabled.
#[repr(C)]
struct AllocDebugData {
    state: u32,
    tag: u32,
    size: u64,
    base_gpuva: u64,
    obj_gpuva: u64,
    name: [u8; 0x20],
}

/// Magic flag indicating a live allocation.
const STATE_LIVE: u32 = u32::from_le_bytes(*b"LIVE");
/// Magic flag indicating a freed allocation.
const STATE_DEAD: u32 = u32::from_le_bytes(*b"DEAD");

/// Marker byte to identify when firmware/GPU write beyond the end of an allocation.
const GUARD_MARKER: u32 = 0x93939393;

impl<T, U: RawAllocation> Drop for GenericAlloc<T, U> {
    fn drop(&mut self) {
        let debug_len = mem::size_of::<AllocDebugData>();
        if self.debug_offset >= debug_len {
            if let Some(p) = self.alloc.ptr() {
                // SAFETY: self.debug_offset is always greater than the alloc size per
                // the invariant, and greater than debug_len as checked above.
                unsafe {
                    let p = p.as_ptr().add(self.debug_offset - debug_len);
                    p.cast::<u32>().write(STATE_DEAD);
                }
            }
        }
        if debug_enabled(DebugFlags::FillAllocations) {
            if let Some(p) = self.ptr() {
                // SAFETY: Writing to our inner base pointer with our known inner size is safe.
                unsafe { p.as_ptr().cast::<u8>().write_bytes(0xde, self.size()) };
            }
        }
        if self.padding != 0 {
            if let Some(p) = self.ptr() {
                // SAFETY: Per the invariant, we have at least `self.padding` bytes trailing
                // the inner base pointer, after `size()` bytes.
                let guard = unsafe {
                    core::slice::from_raw_parts(
                        p.as_ptr().cast::<u8>().cast_const().add(self.size()),
                        self.padding,
                    )
                };
                let mut first_err = None;
                let mut last_err = 0;
                for (i, p) in guard.iter().enumerate() {
                    if *p != (self.pad_word >> (8 * (i & 3))) as u8 {
                        if first_err.is_none() {
                            first_err = Some(i);
                        }
                        last_err = i;
                    }
                }
                if let Some(start) = first_err {
                    dev_warn!(
                        self.device().as_ref(),
                        "Allocator: Corruption after object of type {}/{:#x} at {:#x}:{:#x} + {:#x}..={:#x}\n",
                        core::any::type_name::<T>(),
                        self.tag,
                        self.gpu_ptr(),
                        self.size(),
                        start,
                        last_err,
                    );
                }
            }
        }
    }
}

static_assert!(mem::size_of::<AllocDebugData>() == 0x40);

/// A trait representing an allocator.
pub(crate) trait Allocator {
    /// The raw allocation type used by this allocator.
    type Raw: RawAllocation;
    // TODO: Needs associated_type_defaults
    // type Allocation<T> = GenericAlloc<T, Self::Raw>;

    /// Returns whether CPU-side mapping is enabled.
    fn cpu_maps(&self) -> bool;
    /// Returns the minimum alignment for allocations.
    fn min_align(&self) -> usize;
    /// Allocate an object of the given size in bytes with the given alignment.
    fn alloc(&mut self, size: usize, align: usize) -> Result<Self::Raw>;

    /// Returns a tuple of (count, size) of how much garbage (freed but not yet reusable objects)
    /// exists in this allocator. Optional.
    fn garbage(&self) -> (usize, usize) {
        (0, 0)
    }
    /// Collect garbage for this allocator, up to the given object count. Optional.
    fn collect_garbage(&mut self, _count: usize) {}

    /// Allocate a new GpuStruct object. See [`GpuObject::new`].
    #[inline(never)]
    fn new_object<T: GpuStruct>(
        &mut self,
        inner: T,
        callback: impl for<'a> FnOnce(&'a T) -> T::Raw<'a>,
    ) -> Result<GpuObject<T, GenericAlloc<T, Self::Raw>>> {
        GpuObject::<T, GenericAlloc<T, Self::Raw>>::new(self.alloc_object()?, inner, callback)
    }

    /// Allocate a new GpuStruct object. See [`GpuObject::new_default`].
    #[inline(never)]
    fn new_default<T: GpuStruct + Default>(
        &mut self,
    ) -> Result<GpuObject<T, GenericAlloc<T, Self::Raw>>>
    where
        for<'a> <T as GpuStruct>::Raw<'a>: Default + Zeroable,
    {
        GpuObject::<T, GenericAlloc<T, Self::Raw>>::new_default(self.alloc_object()?)
    }

    /// Allocate a new GpuStruct object. See [`GpuObject::new_init`].
    #[inline(never)]
    fn new_init<'a, T: GpuStruct, R: PinInit<T::Raw<'a>, F>, E, F>(
        &mut self,
        inner_init: impl Init<T, E>,
        raw_init: impl FnOnce(&'a T, GpuWeakPointer<T>) -> R,
    ) -> Result<GpuObject<T, GenericAlloc<T, Self::Raw>>>
    where
        kernel::error::Error: core::convert::From<E>,
        kernel::error::Error: core::convert::From<F>,
    {
        GpuObject::<T, GenericAlloc<T, Self::Raw>>::new_init_prealloc(
            self.alloc_object()?,
            |_p| inner_init,
            raw_init,
        )
    }

    /// Allocate a generic buffer of the given size and alignment, applying the debug features if
    /// enabled to tag it and detect overflows.
    fn alloc_generic<T>(
        &mut self,
        size: usize,
        align: usize,
        tag: Option<u32>,
    ) -> Result<GenericAlloc<T, Self::Raw>> {
        let padding = if debug_enabled(DebugFlags::DetectOverflows) {
            size
        } else {
            0
        };

        let ret: GenericAlloc<T, Self::Raw> =
            if self.cpu_maps() && debug_enabled(debug::DebugFlags::DebugAllocations) {
                let debug_align = self.min_align().max(align);
                let debug_len = mem::size_of::<AllocDebugData>();
                let debug_offset = (debug_len * 2 + debug_align - 1) & !(debug_align - 1);

                let alloc = self.alloc(size + debug_offset + padding, align)?;

                let mut debug = AllocDebugData {
                    state: STATE_LIVE,
                    tag: tag.unwrap_or(0),
                    size: size as u64,
                    base_gpuva: alloc.gpu_ptr(),
                    obj_gpuva: alloc.gpu_ptr() + debug_offset as u64,
                    name: [0; 0x20],
                };

                let name = core::any::type_name::<T>().as_bytes();
                let len = name.len().min(debug.name.len() - 1);
                debug.name[..len].copy_from_slice(&name[..len]);

                if let Some(p) = alloc.ptr() {
                    // SAFETY: Per the size calculations above, this pointer math and the
                    // writes never exceed the allocation size.
                    unsafe {
                        let p = p.as_ptr();
                        p.write_bytes(0x42, debug_offset - 2 * debug_len);
                        let cur = p.add(debug_offset - debug_len).cast::<AllocDebugData>();
                        let prev = p.add(debug_offset - 2 * debug_len).cast::<AllocDebugData>();
                        prev.copy_from(cur, 1);
                        cur.copy_from(&debug, 1);
                    };
                }

                GenericAlloc {
                    alloc,
                    alloc_size: size,
                    debug_offset,
                    tag: tag.unwrap_or(0),
                    pad_word: tag.unwrap_or(GUARD_MARKER) | 0x81818181,
                    padding,
                    _p: PhantomData,
                }
            } else {
                GenericAlloc {
                    alloc: self.alloc(size + padding, align)?,
                    alloc_size: size,
                    debug_offset: 0,
                    tag: tag.unwrap_or(0),
                    pad_word: tag.unwrap_or(GUARD_MARKER) | 0x81818181,
                    padding,
                    _p: PhantomData,
                }
            };

        if debug_enabled(DebugFlags::FillAllocations) {
            if let Some(p) = ret.ptr() {
                // SAFETY: Writing to our inner base pointer with our known inner size is safe.
                unsafe { p.as_ptr().cast::<u8>().write_bytes(0xaa, ret.size()) };
            }
        }

        if padding != 0 {
            if let Some(p) = ret.ptr() {
                // SAFETY: Per the invariant, we have at least `self.padding` bytes trailing
                // the inner base pointer, after `size()` bytes.
                let guard = unsafe {
                    core::slice::from_raw_parts_mut(
                        p.as_ptr().cast::<u8>().add(ret.size()),
                        padding,
                    )
                };
                for (i, p) in guard.iter_mut().enumerate() {
                    *p = (ret.pad_word >> (8 * (i & 3))) as u8;
                }
            }
        }

        Ok(ret)
    }

    /// Allocate an object of a given type, without actually initializing the allocation.
    ///
    /// This is useful to directly call [`GpuObject::new_*`], without borrowing a reference to the
    /// allocator for the entire duration (e.g. if further allocations need to happen inside the
    /// callbacks).
    fn alloc_object<T: GpuStruct>(&mut self) -> Result<GenericAlloc<T, Self::Raw>> {
        let size = mem::size_of::<T::Raw<'static>>();
        let align = mem::align_of::<T::Raw<'static>>();

        self.alloc_generic(size, align, None)
    }

    /// Allocate an empty `GpuArray` of a given type and length.
    fn array_empty<T: Sized + Default>(
        &mut self,
        count: usize,
    ) -> Result<GpuArray<T, GenericAlloc<T, Self::Raw>>> {
        let size = mem::size_of::<T>() * count;
        let align = mem::align_of::<T>();

        let alloc = self.alloc_generic(size, align, None)?;
        GpuArray::<T, GenericAlloc<T, Self::Raw>>::empty(alloc, count)
    }

    /// Allocate an empty `GpuArray` of a given type and length.
    fn array_empty_tagged<T: Sized + Default>(
        &mut self,
        count: usize,
        tag: &[u8; 4],
    ) -> Result<GpuArray<T, GenericAlloc<T, Self::Raw>>> {
        let size = mem::size_of::<T>() * count;
        let align = mem::align_of::<T>();

        let alloc = self.alloc_generic(size, align, Some(u32::from_le_bytes(*tag)))?;
        GpuArray::<T, GenericAlloc<T, Self::Raw>>::empty(alloc, count)
    }

    /// Allocate an empty `GpuOnlyArray` of a given type and length.
    fn array_gpuonly<T: Sized + Default>(
        &mut self,
        count: usize,
    ) -> Result<GpuOnlyArray<T, GenericAlloc<T, Self::Raw>>> {
        let size = mem::size_of::<T>() * count;
        let align = mem::align_of::<T>();

        let alloc = self.alloc_generic(size, align, None)?;
        GpuOnlyArray::<T, GenericAlloc<T, Self::Raw>>::new(alloc, count)
    }
}

/// A simple allocation backed by a separate GEM object.
///
/// # Invariants
/// `ptr` is either None or a valid, non-null pointer to the CPU view of the object.
/// `gpu_ptr` is the GPU-side VA of the object.
pub(crate) struct SimpleAllocation {
    dev: AsahiDevRef,
    ptr: Option<NonNull<u8>>,
    gpu_ptr: u64,
    _mapping: mmu::KernelMapping,
    obj: crate::gem::ObjectRef,
}

/// SAFETY: `SimpleAllocation` just points to raw memory and should be safe to send across threads.
unsafe impl Send for SimpleAllocation {}
/// SAFETY: `SimpleAllocation` just points to raw memory and should be safe to share across threads.
unsafe impl Sync for SimpleAllocation {}

impl Drop for SimpleAllocation {
    fn drop(&mut self) {
        mod_dev_dbg!(
            self.dev,
            "SimpleAllocator: drop object @ {:#x}\n",
            self.gpu_ptr()
        );
        if debug_enabled(DebugFlags::FillAllocations) {
            let obj_size = self.obj.size();
            if let Ok(vmap) = self.obj.vmap() {
                for off in 0..obj_size {
                    vmap.try_write8(0x42, off).unwrap();
                }
            }
        }
    }
}

impl RawAllocation for SimpleAllocation {
    fn ptr(&self) -> Option<NonNull<u8>> {
        self.ptr
    }
    fn gpu_ptr(&self) -> u64 {
        self.gpu_ptr
    }
    fn device(&self) -> &AsahiDevice {
        &self.dev
    }
}

/// A simple allocator that allocates each object as its own GEM object, aligned to the end of a
/// page.
///
/// This is very slow, but it has the advantage that over-reads by the firmware or GPU will fault on
/// the guard page after the allocation, which can be useful to validate that the firmware's or
/// GPU's idea of object size what we expect.
pub(crate) struct SimpleAllocator {
    dev: AsahiDevRef,
    range: Range<u64>,
    prot: mmu::Prot,
    vm: mmu::Vm,
    min_align: usize,
    cpu_maps: bool,
    map_wc: bool,
}

impl SimpleAllocator {
    /// Create a new `SimpleAllocator` for a given address range and `Vm`.
    #[allow(dead_code)]
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        dev: &AsahiDrmDevice,
        vm: &mmu::Vm,
        range: Range<u64>,
        min_align: usize,
        prot: mmu::Prot,
        _block_size: usize,
        mut cpu_maps: bool,
        _name: fmt::Arguments<'_>,
        _keep_garbage: bool,
    ) -> Result<SimpleAllocator> {
        if debug_enabled(DebugFlags::ForceCPUMaps) {
            cpu_maps = true;
        }
        Ok(SimpleAllocator {
            dev: dev.into(),
            vm: vm.clone(),
            range,
            prot,
            min_align,
            cpu_maps,
            map_wc: false,
        })
    }

    /// Map backing objects write-combined on the CPU (`MT_NORMAL_NC`).
    #[allow(dead_code)]
    pub(crate) fn with_wc(mut self, map_wc: bool) -> Self {
        self.map_wc = map_wc;
        self
    }
}

impl Allocator for SimpleAllocator {
    type Raw = SimpleAllocation;

    fn cpu_maps(&self) -> bool {
        self.cpu_maps
    }

    fn min_align(&self) -> usize {
        self.min_align
    }

    #[inline(never)]
    fn alloc(&mut self, size: usize, align: usize) -> Result<SimpleAllocation> {
        let size_aligned = (size + mmu::UAT_PGSZ - 1) & !mmu::UAT_PGMSK;
        let align = self.min_align.max(align);
        let offset = (size_aligned - size) & !(align - 1);

        mod_dev_dbg!(
            &self.dev,
            "SimpleAllocator::new: size={:#x} size_al={:#x} al={:#x} off={:#x}\n",
            size,
            size_aligned,
            align,
            offset
        );

        let mut obj = if self.map_wc {
            crate::gem::new_kernel_object_wc(&self.dev, size_aligned)?
        } else {
            crate::gem::new_kernel_object(&self.dev, size_aligned)?
        };
        let mapping = obj.map_into_range(
            &self.vm,
            self.range.clone(),
            self.min_align.max(mmu::UAT_PGSZ) as u64,
            self.prot,
            true,
        )?;
        let p = obj.vmap()?.addr.cast::<u8>();
        if debug_enabled(DebugFlags::FillAllocations) {
            let obj_size = obj.size();
            if let Ok(vmap) = obj.vmap() {
                for off in 0..obj_size {
                    vmap.try_write8(0xde, off)?;
                }
            }
        }

        let iova = mapping.iova();

        // SAFETY: Per the math above to calculate `size_aligned`, this can never overflow.
        let ptr = unsafe { p.add(offset) };
        let gpu_ptr = iova + offset as u64;

        mod_dev_dbg!(
            &self.dev,
            "SimpleAllocator::new -> {:#?} / {:#?} | {:#x} / {:#x}\n",
            p,
            ptr,
            iova,
            gpu_ptr
        );

        Ok(SimpleAllocation {
            dev: self.dev.clone(),
            ptr: NonNull::new(ptr),
            gpu_ptr,
            _mapping: mapping,
            obj,
        })
    }
}

/// Inner data for an allocation from the heap allocator.
///
/// This is wrapped in an `mm::Node`.
pub(crate) struct HeapAllocationInner {
    dev: AsahiDevRef,
    ptr: Option<NonNull<u8>>,
    real_size: usize,
}

/// SAFETY: `HeapAllocationInner` just points to raw memory and should be safe to send across threads.
unsafe impl Send for HeapAllocationInner {}
/// SAFETY: `HeapAllocationInner` just points to raw memory and should be safe to share between threads.
unsafe impl Sync for HeapAllocationInner {}

/// Outer view of a heap allocation.
///
/// This uses an Option<> so we can move the internal `Node` into the garbage pool when it gets
/// dropped.
///
/// # Invariants
/// The `Option` must always be `Some(...)` while this object is alive.
pub(crate) struct HeapAllocation(Option<mm::Node<HeapAllocatorInner, HeapAllocationInner>>);

/// Stashes a freed node into `garbage`, returning `Some(node)` on allocation
/// failure so the caller can drop it after releasing the `drm_mm` lock.
fn stash_garbage<T>(
    garbage: &mut KVec<T>,
    total_garbage: &mut usize,
    node: T,
    size: usize,
    reserve: impl FnOnce(&mut KVec<T>) -> core::result::Result<(), kernel::alloc::AllocError>,
) -> Option<T> {
    if reserve(garbage).is_err() {
        return Some(node);
    }
    match garbage.push_within_capacity(node) {
        Ok(()) => {
            *total_garbage += size;
            None
        }
        Err(kernel::alloc::kvec::PushError(node)) => Some(node),
    }
}

/// Aligns `size` up to `UAT_PGSZ` and verifies `[top, top + size_aligned)` stays
/// within `range_end`.
fn check_block_va_bounds(top: u64, range_end: u64, size: usize) -> Result<usize> {
    let size_aligned = size.checked_add(mmu::UAT_PGSZ - 1).ok_or(ENOMEM)? & !mmu::UAT_PGMSK;
    if size_aligned == 0 {
        return Err(ENOMEM);
    }
    match top.checked_add(size_aligned as u64) {
        Some(new_top) if new_top <= range_end => Ok(size_aligned),
        _ => Err(ENOMEM),
    }
}

/// Computes the page-aligned size of the next backing block needed to cover
/// `end` starting from `top`, clamped to `[top, range_end)`.
fn next_block_size(
    top: u64,
    range_end: u64,
    end: u64,
    default_block_size: usize,
) -> Result<usize> {
    if end <= top || end > range_end || top >= range_end {
        return Err(ENOMEM);
    }
    let pgmask = mmu::UAT_PGMSK as u64;
    let min_needed = (end - top).checked_add(pgmask).ok_or(ENOMEM)? & !pgmask;
    let avail = (range_end - top) & !pgmask;
    if min_needed == 0 || min_needed > avail {
        return Err(ENOMEM);
    }
    let preferred = (default_block_size as u64)
        .checked_add(pgmask)
        .map(|v| v & !pgmask)
        .unwrap_or(u64::MAX);
    let size = preferred.max(min_needed).min(avail);
    usize::try_from(size).map_err(|_| ENOMEM)
}

/// Returns the guard node size to reserve after a backing block ending at
/// `new_top`, clamped to the remaining VA space before `range_end`.
fn guard_node_size(new_top: u64, range_end: u64, min_align: usize) -> u64 {
    let remaining = range_end.saturating_sub(new_top);
    remaining.min(min_align.max(mmu::UAT_PGSZ) as u64)
}

impl Drop for HeapAllocation {
    fn drop(&mut self) {
        let node = self.0.take().unwrap();
        let size = node.size();
        let alloc = node.alloc_ref();

        alloc.with(|a| {
            if let Some(garbage) = a.garbage.as_mut() {
                if let Some(node) = stash_garbage(
                    garbage,
                    &mut a.total_garbage,
                    node,
                    size as usize,
                    |g| g.reserve(1, GFP_KERNEL),
                ) {
                    dev_err!(
                        &a.dev.as_ref(),
                        "HeapAllocation[{}]::drop: Failed to keep garbage\n",
                        &*a.name,
                    );
                    // We need to ensure node survives this scope, since dropping it
                    // will try to take the mm lock and deadlock us.
                    return Some(node);
                }
                None
            } else {
                // We need to ensure node survives this scope, since dropping it
                // will try to take the mm lock and deadlock us
                Some(node)
            }
        });
    }
}

impl mm::AllocInner<HeapAllocationInner> for HeapAllocatorInner {
    fn drop_object(
        &mut self,
        start: u64,
        _size: u64,
        _color: usize,
        obj: &mut HeapAllocationInner,
    ) {
        /* real_size == 0 means it's a guard node */
        if obj.real_size > 0 {
            mod_dev_dbg!(
                obj.dev,
                "HeapAllocator[{}]: drop object @ {:#x} ({} bytes)\n",
                &*self.name,
                start,
                obj.real_size,
            );
            self.allocated -= obj.real_size;
        }
    }
}

impl RawAllocation for HeapAllocation {
    // SAFETY: This function must always return a valid pointer.
    // Since the HeapAllocation contains a reference to the
    // backing_objects array that contains the object backing this pointer,
    // and objects are only ever added to it, this pointer is guaranteed to
    // remain valid for the lifetime of the HeapAllocation.
    fn ptr(&self) -> Option<NonNull<u8>> {
        self.0.as_ref().unwrap().ptr
    }
    // SAFETY: This function must always return a valid GPU pointer.
    // See the explanation in ptr().
    fn gpu_ptr(&self) -> u64 {
        self.0.as_ref().unwrap().start()
    }
    fn device(&self) -> &AsahiDevice {
        &self.0.as_ref().unwrap().dev
    }
}

/// Inner data for a heap allocator which uses the DRM MM range allocator to manage the heap.
///
/// This is wrapped by an `mm::Allocator`.
struct HeapAllocatorInner {
    dev: AsahiDevRef,
    allocated: usize,
    /// Each block, its mapping, its GPU address and, for a client VM, its charge.
    backing_objects: KVec<(
        crate::gem::ObjectRef,
        mmu::KernelMapping,
        u64,
        Option<crate::memacct::Charge>,
    )>,
    garbage: Option<KVec<mm::Node<HeapAllocatorInner, HeapAllocationInner>>>,
    total_garbage: usize,
    name: CString,
}

/// A heap allocator which uses the DRM MM range allocator to manage its objects.
///
/// The heap is composed of a series of GEM objects. This implementation only ever grows the heap,
/// never shrinks it.
pub(crate) struct HeapAllocator {
    dev: AsahiDevRef,
    range: Range<u64>,
    top: u64,
    prot: mmu::Prot,
    vm: mmu::Vm,
    min_align: usize,
    block_size: usize,
    cpu_maps: bool,
    map_wc: bool,
    guard_nodes: KVec<mm::Node<HeapAllocatorInner, HeapAllocationInner>>,
    mm: mm::Allocator<HeapAllocatorInner, HeapAllocationInner>,
    name: CString,
    garbage: Option<KVec<mm::Node<HeapAllocatorInner, HeapAllocationInner>>>,
}

impl HeapAllocator {
    /// Create a new HeapAllocator for a given `Vm` and address range.
    #[allow(dead_code)]
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        dev: &AsahiDrmDevice,
        vm: &mmu::Vm,
        range: Range<u64>,
        min_align: usize,
        prot: mmu::Prot,
        block_size: usize,
        mut cpu_maps: bool,
        name: fmt::Arguments<'_>,
        keep_garbage: bool,
    ) -> Result<HeapAllocator> {
        if !min_align.is_power_of_two() {
            return Err(EINVAL);
        }
        if debug_enabled(DebugFlags::ForceCPUMaps) {
            cpu_maps = true;
        }

        let name = CString::try_from_fmt(name)?;

        let inner = HeapAllocatorInner {
            dev: dev.into(),
            allocated: 0,
            backing_objects: KVec::new(),
            // TODO: This clearly needs a try_clone() or similar
            name: CString::try_from_fmt(fmt!("{}", &*name))?,
            garbage: if keep_garbage {
                Some(KVec::new())
            } else {
                None
            },
            total_garbage: 0,
        };

        let mm = mm::Allocator::new(range.start, range.range(), inner)?;

        Ok(HeapAllocator {
            dev: dev.into(),
            vm: vm.clone(),
            top: range.start,
            range,
            prot,
            min_align,
            block_size: block_size.max(min_align),
            cpu_maps,
            map_wc: false,
            guard_nodes: KVec::new(),
            mm,
            name,
            garbage: if keep_garbage {
                Some({
                    let mut v = KVec::new();
                    v.reserve(128, GFP_KERNEL)?;
                    v
                })
            } else {
                None
            },
        })
    }

    /// Map kernel-VM backing blocks write-combined on the CPU (`MT_NORMAL_NC`) so
    /// host writes never allocate WB cache lines or RFO-clobber adjacent firmware
    /// words sharing a 64B/128B cache line.
    #[allow(dead_code)]
    pub(crate) fn with_wc(mut self, map_wc: bool) -> Self {
        self.map_wc = map_wc;
        self
    }

    /// Add a new backing block of the given size to this heap.
    ///
    /// If CPU mapping is enabled, this also adds a guard node to the range allocator to ensure that
    /// objects cannot straddle backing block boundaries, since we cannot easily create a contiguous
    /// CPU VA mapping for them. This can create some fragmentation. If CPU mapping is disabled, we
    /// skip the guard blocks, since the GPU view of the heap is always contiguous.
    #[inline(never)]
    fn add_block(&mut self, size: usize) -> Result {
        let size_aligned = match check_block_va_bounds(self.top, self.range.end, size) {
            Ok(size_aligned) => size_aligned,
            Err(err) => {
                dev_err!(
                    self.dev.as_ref(),
                    "HeapAllocator[{}]::add_block: Exhausted VA space\n",
                    &*self.name,
                );
                return Err(err);
            }
        };

        mod_dev_dbg!(
            &self.dev,
            "HeapAllocator[{}]::add_block: size={:#x} size_al={:#x}\n",
            &*self.name,
            size,
            size_aligned,
        );

        // A client VM's heap grows with what the client submits (scene buffers are sized
        // from its render targets), so its blocks count against that client's limit, like
        // the client's own objects, and not as kernel memory. Map them write-combined (as
        // G16/G17/G18 per-VM GPU heaps already do) so CPU zeroing on allocation and hole
        // reuse never leaves dirty WB cache lines racing non-coherent GPU/firmware traffic.
        let (mut obj, charge) = match self.vm.memory_client() {
            Some(client) => {
                let commit = crate::memacct::LEDGER.admit(client, size_aligned as u64)?;
                let obj = crate::gem::new_kernel_object_wc_user_charged(&self.dev, size_aligned)?;
                let charge = crate::memacct::Charge::user(commit, None);
                charge.set_held(true);
                (obj, Some(charge))
            }
            None => (
                if self.map_wc {
                    crate::gem::new_kernel_object_wc(&self.dev, size_aligned)?
                } else {
                    crate::gem::new_kernel_object(&self.dev, size_aligned)?
                },
                None,
            ),
        };

        let gpu_ptr = self.top;
        let mapping = obj
            .map_at(&self.vm, gpu_ptr, self.prot, self.cpu_maps)
            .inspect_err(|err| {
                dev_err!(
                    self.dev.as_ref(),
                    "HeapAllocator[{}]::add_block: Failed to map at {:#x} ({:?})\n",
                    &*self.name,
                    gpu_ptr,
                    err
                );
            })?;

        if self.cpu_maps {
            // Create virtual mapping here ahead of time so that the vmap() in
            // alloc_inner() does not take the the object's dma_resv lock while
            // the mm lock is locked. mmu::Vm requires the opposite lock order.
            // Mapping after map_at() ensures dma_map_sgtable cleans fresh shmem
            // pages before any write-combined CPU access.
            let obj_size = obj.size();
            let vmap = obj.vmap()?;
            if debug_enabled(DebugFlags::FillAllocations) {
                for off in 0..obj_size {
                    vmap.try_write8(0xde, off)?;
                }
            }
        }

        self.mm
            .with_inner(|inner| inner.backing_objects.reserve(1, GFP_KERNEL))?;

        let mut new_top = self.top + size_aligned as u64;
        if self.cpu_maps {
            let guard = guard_node_size(new_top, self.range.end, self.min_align);
            if guard > 0 {
                mod_dev_dbg!(
                    self.dev,
                    "HeapAllocator[{}]::add_block: Adding guard node {:#x}:{:#x}\n",
                    &*self.name,
                    new_top,
                    guard
                );

                let inner = HeapAllocationInner {
                    dev: self.dev.clone(),
                    ptr: None,
                    real_size: 0,
                };

                let node = match self.mm.reserve_node(inner, new_top, guard, 0) {
                    Ok(a) => a,
                    Err(a) => {
                        dev_err!(
                            self.dev.as_ref(),
                            "HeapAllocator[{}]::add_block: Failed to reserve guard node {:#x}:{:#x}: {:?}\n",
                            &*self.name,
                            guard,
                            new_top,
                            a
                        );
                        return Err(EIO);
                    }
                };

                self.guard_nodes.push(node, GFP_KERNEL)?;

                new_top += guard;
            }
        }
        mod_dev_dbg!(
            &self.dev,
            "HeapAllocator[{}]::add_block: top={:#x}\n",
            &*self.name,
            new_top
        );

        self.mm.with_inner(|inner| {
            inner
                .backing_objects
                .push((obj, mapping, gpu_ptr, charge), GFP_KERNEL)
        })?;

        self.top = new_top;

        cls_dev_dbg!(
            MemStats,
            &self.dev,
            "{} Heap: grow to {} bytes\n",
            &*self.name,
            self.top - self.range.start
        );

        Ok(())
    }

    /// Find the backing object index that backs a given GPU address.
    fn find_obj(&mut self, addr: u64) -> Result<usize> {
        self.mm.with_inner(|inner| {
            inner
                .backing_objects
                .binary_search_by(|obj| {
                    let start = obj.2;
                    let end = obj.2 + obj.0.size() as u64;
                    if start > addr {
                        Ordering::Greater
                    } else if end <= addr {
                        Ordering::Less
                    } else {
                        Ordering::Equal
                    }
                })
                .or(Err(ENOENT))
        })
    }

    fn alloc_inner(&mut self, size: usize, align: usize) -> Result<HeapAllocation> {
        if align != 0 && !align.is_power_of_two() {
            return Err(EINVAL);
        }
        let align = self.min_align.max(align);
        let size_aligned = (size + align - 1) & !(align - 1);

        mod_dev_dbg!(
            self.dev.as_ref(),
            "HeapAllocator[{}]::new: size={:#x} size_al={:#x}\n",
            &*self.name,
            size,
            size_aligned,
        );

        let inner = HeapAllocationInner {
            dev: self.dev.clone(),
            ptr: None,
            real_size: size,
        };

        let mut node = match self.mm.insert_node_generic(
            inner,
            size_aligned as u64,
            align as u64,
            0,
            mm::InsertMode::Best,
        ) {
            Ok(a) => a,
            Err(a) => {
                dev_err!(
                    self.dev.as_ref(),
                    "HeapAllocator[{}]::new: Failed to insert node of size {:#x} / align {:#x}: {:?}\n",
                    &*self.name, size_aligned, align, a
                );
                return Err(a);
            }
        };

        self.mm.with_inner(|inner| inner.allocated += size);

        let mut new_object = false;
        let start = node.start();
        let end = start + node.size();
        if end > self.top {
            if start > self.top {
                dev_warn!(
                    self.dev.as_ref(),
                    "HeapAllocator[{}]::alloc: top={:#x}, start={:#x}\n",
                    &*self.name,
                    self.top,
                    start
                );
            }
            let block_size = next_block_size(self.top, self.range.end, end, self.block_size)?;
            self.add_block(block_size)?;
            new_object = true;
        }
        assert!(end <= self.top);

        if self.cpu_maps {
            mod_dev_dbg!(
                self.dev,
                "HeapAllocator[{}]::alloc: mapping to CPU\n",
                &*self.name
            );

            let idx = if new_object {
                None
            } else {
                Some(match self.find_obj(start) {
                    Ok(a) => a,
                    Err(_) => {
                        dev_warn!(
                            self.dev.as_ref(),
                            "HeapAllocator[{}]::alloc: Failed to find object at {:#x}\n",
                            &*self.name,
                            start
                        );
                        return Err(EIO);
                    }
                })
            };
            let (obj_start, obj_size, p) = self.mm.with_inner(|inner| -> Result<_> {
                let idx = idx.unwrap_or(inner.backing_objects.len() - 1);
                let obj = &mut inner.backing_objects[idx];
                let p = obj.0.vmap()?.addr.cast::<u8>();
                Ok((obj.2, obj.0.size(), p))
            })?;
            assert!(obj_start <= start);
            assert!(obj_start + obj_size as u64 >= end);
            node.as_mut().inner_mut().ptr =
                // SAFETY: Per the asserts above, this offset is always within the allocation.
                NonNull::new(unsafe { p.add((start - obj_start) as usize) });
            mod_dev_dbg!(
                self.dev,
                "HeapAllocator[{}]::alloc: CPU pointer = {:?}\n",
                &*self.name,
                node.ptr
            );
        }

        mod_dev_dbg!(
            self.dev,
            "HeapAllocator[{}]::alloc: Allocated {:#x} bytes @ {:#x}\n",
            &*self.name,
            end - start,
            start
        );

        Ok(HeapAllocation(Some(node)))
    }
}

impl Allocator for HeapAllocator {
    type Raw = HeapAllocation;

    fn cpu_maps(&self) -> bool {
        self.cpu_maps
    }

    fn min_align(&self) -> usize {
        self.min_align
    }

    fn alloc(&mut self, size: usize, align: usize) -> Result<HeapAllocation> {
        let ret = self.alloc_inner(size, align);

        if ret.is_err() {
            dev_warn!(
                self.dev.as_ref(),
                "HeapAllocator[{}]::alloc: Allocation of {:#x}({:#x}) size object failed\n",
                &*self.name,
                size,
                align
            );
        }
        ret
    }

    fn garbage(&self) -> (usize, usize) {
        self.mm.with_inner(|inner| {
            if let Some(g) = inner.garbage.as_ref() {
                (g.len(), inner.total_garbage)
            } else {
                (0, 0)
            }
        })
    }

    fn collect_garbage(&mut self, mut count: usize) {
        if let Some(garbage) = self.garbage.as_mut() {
            garbage.clear();

            while count > 0 {
                let block = count.min(garbage.capacity());
                assert!(block > 0);

                // Take the garbage out of the inner block, so we can safely drop it without deadlocking
                self.mm.with_inner(|inner| {
                    if let Some(g) = inner.garbage.as_mut() {
                        for node in g.drain(0..block) {
                            inner.total_garbage -= node.size() as usize;
                            garbage
                                .push(node, GFP_KERNEL)
                                .expect("push() failed after reserve()");
                        }
                    }
                });

                count -= block;
                // Now drop it
                garbage.clear();
            }
        }
    }
}

impl Drop for HeapAllocatorInner {
    fn drop(&mut self) {
        mod_dev_dbg!(
            self.dev,
            "HeapAllocator[{}]: dropping allocator\n",
            &*self.name
        );
        if self.allocated > 0 {
            // This should never happen
            dev_crit!(
                self.dev.as_ref().as_ref(),
                "HeapAllocator[{}]: dropping with {} bytes allocated\n",
                &*self.name,
                self.allocated
            );
        }
    }
}

#[kunit_tests(asahi_alloc)]
mod tests {
    use super::*;
    use core::cell::Cell;
    use kernel::alloc::AllocError;

    struct DropProbe<'a> {
        in_lock: &'a Cell<bool>,
        dropped_in_lock: &'a Cell<usize>,
        dropped_outside_lock: &'a Cell<usize>,
    }

    impl Drop for DropProbe<'_> {
        fn drop(&mut self) {
            if self.in_lock.get() {
                self.dropped_in_lock.set(self.dropped_in_lock.get() + 1);
            } else {
                self.dropped_outside_lock
                    .set(self.dropped_outside_lock.get() + 1);
            }
        }
    }

    #[test]
    fn test_stash_garbage_oom_returns_node_outside_lock() {
        let in_lock = Cell::new(false);
        let dropped_in_lock = Cell::new(0);
        let dropped_outside_lock = Cell::new(0);
        let mut garbage: KVec<DropProbe<'_>> = KVec::new();
        let mut total_garbage = 0usize;

        let probe = DropProbe {
            in_lock: &in_lock,
            dropped_in_lock: &dropped_in_lock,
            dropped_outside_lock: &dropped_outside_lock,
        };

        let deferred = {
            in_lock.set(true);
            let ret = stash_garbage(
                &mut garbage,
                &mut total_garbage,
                probe,
                0x1000,
                |_| Err(AllocError),
            );
            in_lock.set(false);
            ret
        };

        assert!(deferred.is_some());
        assert_eq!(dropped_in_lock.get(), 0);
        assert_eq!(dropped_outside_lock.get(), 0);
        assert_eq!(total_garbage, 0);
        assert!(garbage.is_empty());

        drop(deferred);
        assert_eq!(dropped_in_lock.get(), 0);
        assert_eq!(dropped_outside_lock.get(), 1);
    }

    #[test]
    fn test_stash_garbage_no_capacity_preserves_node_and_total() {
        let in_lock = Cell::new(false);
        let dropped_in_lock = Cell::new(0);
        let dropped_outside_lock = Cell::new(0);
        let mut garbage: KVec<DropProbe<'_>> = KVec::new();
        let mut total_garbage = 0x2000usize;

        let probe = DropProbe {
            in_lock: &in_lock,
            dropped_in_lock: &dropped_in_lock,
            dropped_outside_lock: &dropped_outside_lock,
        };

        let deferred = {
            in_lock.set(true);
            let ret = stash_garbage(&mut garbage, &mut total_garbage, probe, 0x1000, |_| Ok(()));
            in_lock.set(false);
            ret
        };

        assert!(deferred.is_some());
        assert_eq!(dropped_in_lock.get(), 0);
        assert_eq!(total_garbage, 0x2000);
        assert!(garbage.is_empty());

        drop(deferred);
        assert_eq!(dropped_outside_lock.get(), 1);
    }

    #[test]
    fn test_stash_garbage_success_tracks_size() {
        let in_lock = Cell::new(false);
        let dropped_in_lock = Cell::new(0);
        let dropped_outside_lock = Cell::new(0);
        let mut garbage: KVec<DropProbe<'_>> = KVec::new();
        let mut total_garbage = 0usize;

        let probe = DropProbe {
            in_lock: &in_lock,
            dropped_in_lock: &dropped_in_lock,
            dropped_outside_lock: &dropped_outside_lock,
        };

        let deferred = {
            in_lock.set(true);
            let ret = stash_garbage(&mut garbage, &mut total_garbage, probe, 0x4000, |g| {
                g.reserve(1, GFP_KERNEL)
            });
            in_lock.set(false);
            ret
        };

        assert!(deferred.is_none());
        assert_eq!(dropped_in_lock.get(), 0);
        assert_eq!(dropped_outside_lock.get(), 0);
        assert_eq!(garbage.len(), 1);
        assert_eq!(total_garbage, 0x4000);

        garbage.clear();
        assert_eq!(dropped_outside_lock.get(), 1);
    }

    #[test]
    fn test_next_block_size_clamps_to_range_end() {
        let pg = mmu::UAT_PGSZ;
        let range_end = 0x10_0000u64;
        let block_size = 0x8_0000usize;

        assert_eq!(
            next_block_size(0x0, range_end, pg as u64, block_size),
            Ok(block_size)
        );

        let top = range_end - 4 * pg as u64;
        let end = top + pg as u64;
        assert_eq!(
            next_block_size(top, range_end, end, block_size),
            Ok(4 * pg)
        );

        assert_eq!(
            next_block_size(0x0, range_end, 0xa_0000, block_size),
            Ok(0xa_0000)
        );

        let unaligned_end = range_end + (pg / 2) as u64;
        assert_eq!(
            next_block_size(top, unaligned_end, end, block_size),
            Ok(4 * pg)
        );

        assert_eq!(
            next_block_size(top, unaligned_end, range_end + 0x100, block_size),
            Err(ENOMEM)
        );

        assert_eq!(
            next_block_size(range_end, range_end, range_end + pg as u64, block_size),
            Err(ENOMEM)
        );
        assert_eq!(
            next_block_size(top, range_end, range_end + pg as u64, block_size),
            Err(ENOMEM)
        );
    }

    #[test]
    fn test_check_block_va_bounds_rejects_overrun_and_overflow() {
        let pg = mmu::UAT_PGSZ;
        let range_end = 0x10_0000u64;

        assert_eq!(
            check_block_va_bounds(range_end - 2 * pg as u64, range_end, 2 * pg),
            Ok(2 * pg)
        );

        assert_eq!(
            check_block_va_bounds(range_end - pg as u64, range_end, 1),
            Ok(pg)
        );

        assert_eq!(
            check_block_va_bounds(range_end - pg as u64, range_end, 2 * pg),
            Err(ENOMEM)
        );

        assert_eq!(
            check_block_va_bounds(range_end, range_end, pg),
            Err(ENOMEM)
        );

        assert_eq!(
            check_block_va_bounds(u64::MAX - (pg / 2) as u64, u64::MAX, pg),
            Err(ENOMEM)
        );

        assert_eq!(
            check_block_va_bounds(0, u64::MAX, usize::MAX),
            Err(ENOMEM)
        );

        assert_eq!(check_block_va_bounds(0, range_end, 0), Err(ENOMEM));
    }

    #[test]
    fn test_guard_node_size_clamps_at_range_end() {
        let pg = mmu::UAT_PGSZ;
        let range_end = 0x10_0000u64;

        assert_eq!(
            guard_node_size(range_end - 4 * pg as u64, range_end, 0x80),
            pg as u64
        );

        assert_eq!(guard_node_size(range_end, range_end, 0x80), 0);

        assert_eq!(
            guard_node_size(range_end - (pg / 2) as u64, range_end, 0x80),
            (pg / 2) as u64
        );
    }

    #[test]
    fn test_stash_garbage_oom_with_drm_mm_node_drops_outside_lock() -> Result {
        struct TestInner {
            garbage: KVec<mm::Node<TestInner, ()>>,
            total_garbage: usize,
            dropped_objects: usize,
        }

        impl mm::AllocInner<()> for TestInner {
            fn drop_object(&mut self, _start: u64, _size: u64, _color: usize, _obj: &mut ()) {
                self.dropped_objects += 1;
            }
        }

        let mut mm = mm::Allocator::new(
            0,
            0x1_0000,
            TestInner {
                garbage: KVec::new(),
                total_garbage: 0,
                dropped_objects: 0,
            },
        )?;

        let node = mm.insert_node((), 0x4000)?;
        let size = node.size() as usize;
        let alloc = node.alloc_ref();

        alloc.with(|a| {
            stash_garbage(&mut a.garbage, &mut a.total_garbage, node, size, |_| {
                Err(AllocError)
            })
        });

        alloc.with(|a| {
            assert!(a.garbage.is_empty());
            assert_eq!(a.total_garbage, 0);
            assert_eq!(a.dropped_objects, 1);
        });

        Ok(())
    }
}
