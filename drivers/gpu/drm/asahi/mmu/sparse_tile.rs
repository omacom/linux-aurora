// SPDX-License-Identifier: GPL-2.0-only

//! Kernel-owned scratch for sparse fills (DRM_ASAHI_BIND_SPARSE_TILE).

use kernel::{prelude::*, sync::Arc};

/// A zeroed, physically contiguous kernel allocation. The page tables repeat
/// its first page across a filled range, as a SINGLE_PAGE bind repeats its
/// GEM's first page. Its owner cleans it with [`Self::clean_poc`] before
/// mapping it.
pub(super) struct SparseTile {
    page: *mut kernel::bindings::page,
    physical: u64,
}

// SAFETY: The pages are exclusively owned until Drop; only their physical
// address is shared, and it is immutable.
unsafe impl Send for SparseTile {}
// SAFETY: See Send. No interior mutability.
unsafe impl Sync for SparseTile {}

impl SparseTile {
    /// One UAT page, the only part the page tables read: the order of the kernel pages that
    /// make up a UAT page, naturally aligned to it.
    const ORDER: u32 = (crate::pgtable::UAT_PGSZ / kernel::page::PAGE_SIZE).trailing_zeros();

    pub(super) fn new() -> Result<Arc<Self>> {
        // SAFETY: A plain zeroed higher-order page allocation.
        let page = unsafe { kernel::bindings::alloc_pages(
            kernel::bindings::GFP_KERNEL | kernel::bindings::__GFP_ZERO, Self::ORDER) };
        if page.is_null() { return Err(ENOMEM); }
        // SAFETY: page is a live allocation returned above.
        let physical = unsafe { kernel::bindings::page_to_phys(page) } as u64;
        // `Arc::new` takes `Self` by value and drops it on allocation failure,
        // so `Drop` owns `__free_pages` on every path from here on.
        Ok(Arc::new(Self { page, physical }, GFP_KERNEL)?)
    }

    pub(super) fn physical(&self) -> u64 { self.physical }

    /// Writes the zeroes back to the point of coherency and completes the maintenance. A GPU
    /// that does not snoop the CPU caches (G15) would otherwise read whatever RAM held before
    /// the allocation. These pages never go through the DMA preparation of GEM backing.
    pub(super) fn clean_poc(&self) {
        // SAFETY: `page` is a live GFP_KERNEL allocation, so it is in the linear map, and the
        // address of its first page covers the whole naturally aligned run.
        unsafe {
            let va = kernel::bindings::kmap_local_page(self.page);
            crate::pgtable::clean_poc(va.cast_const().cast(), crate::pgtable::UAT_PGSZ);
            kernel::bindings::kunmap_local(va);
        }
        crate::pgtable::poc_barrier();
    }
}

impl Drop for SparseTile {
    fn drop(&mut self) {
        // SAFETY: The VM that maps the tile owns it and drops it after its
        // page tables.
        unsafe { kernel::bindings::__free_pages(self.page, Self::ORDER) };
    }
}
