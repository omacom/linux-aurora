// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! The GPU firmware's reserved memory as the boot loader handed it over.
//!
//! The boot loader sets up the firmware's data segment and translation tables once per boot.
//! Firmware stopped at unbind or for hibernation leaves its data segment and its
//! tables behind, and booting it again from them faults. Each probe keeps a copy of every region
//! the firmware may write. Unbind restores it once the firmware can no longer access memory,
//! before module removal can discard the copy.
//!
//! The text segment (`fw-text`) is not kept: the boot loader keeps it from being written, so it
//! never changes.

use crate::pgtable::{clean_invalidate_poc, clean_poc, poc_barrier};
use core::{mem::MaybeUninit, ptr};

use kernel::{
    device,
    io::{
        mem::{Mem, MemFlag},
        resource::Resource,
    },
    prelude::*,
    str::CStr,
};

unsafe extern "C" {
    fn asahi_g17_boot_l2(res: *mut Resource) -> core::ffi::c_int;
}

/// Save the current handoff before the probe writes the firmware's memory.
pub(crate) fn prepare(dev: &device::Device) -> Result<Carried> {
    let mut carried = Carried::new(dev)?;
    carried.save();
    Ok(carried)
}

/// The granule pages are compared and written back in.
const PAGE: usize = 1 << 14;

/// The region the boot loader keeps from being written.
const READ_ONLY: &[u8] = b"fw-text";

/// One reserved region and its copy.
struct Region {
    mem: Mem,
    copy: KVVec<u8>,
}

impl Region {
    fn new(res: Resource) -> Result<Self> {
        // SAFETY: These are CPU copies of reserved memory. No DMA is initiated here.
        let mem = unsafe { Mem::try_new(res, MemFlag::WB.into())? };
        let copy = KVVec::from_elem(0u8, mem.size(), GFP_KERNEL)?;
        Ok(Self { mem, copy })
    }
}

/// Every writable reserved region of a GPU, with its copy.
pub(crate) struct Carried {
    regions: KVec<Region>,
}

// SAFETY: The mappings are plain write-back memory owned by this object. Access is
// exclusive, with the firmware stopped.
unsafe impl Send for Carried {}

/// Writes the `PAGE`-sized chunks of `saved` that differ from `live` into `live`, and returns
/// how many did.
fn put_back_pages(saved: &[u8], live: &mut [u8]) -> usize {
    let mut changed = 0;
    for (from, to) in saved.chunks(PAGE).zip(live.chunks_mut(PAGE)) {
        if from != &*to {
            changed += 1;
            to.copy_from_slice(from);
        }
    }
    changed
}

impl Carried {
    /// Map the writable named regions and any separately reserved shared table.
    /// Allocate their copies before reading any of them.
    fn new(dev: &device::Device) -> Result<Self> {
        let node = dev.of_node().ok_or(ENODEV)?;
        let names: KVec<u8> = node.get_property(c"memory-region-names")?;
        let mut resource = MaybeUninit::uninit();
        // SAFETY: The helper initializes the entire resource on return of 1.
        let extra = unsafe { asahi_g17_boot_l2(resource.as_mut_ptr()) };
        kernel::error::to_result(extra)?;
        let mut l2 = if extra == 1 {
            // SAFETY: The helper resolved and validated the shared table.
            Some(unsafe { resource.assume_init() })
        } else {
            None
        };
        let mut regions = KVec::new();
        for name in names.split_inclusive(|byte| *byte == 0) {
            let name = CStr::from_bytes_with_nul(name).map_err(|_| EINVAL)?;
            if name.is_empty() || name.to_bytes() == READ_ONLY {
                continue;
            }
            let res = node.reserved_mem_region_to_resource_byname(name)?;
            // A named mapping may already cover the shared table under any name.
            if let Some(table) = &l2 {
                let end = res.start().checked_add(res.size()).ok_or(EINVAL)?;
                let table_end = table.start().checked_add(table.size()).ok_or(EINVAL)?;
                if res.start() <= table.start() && table_end <= end {
                    l2 = None;
                } else if res.start() < table_end && table.start() < end {
                    return Err(EINVAL);
                }
            }
            regions.push(Region::new(res)?, GFP_KERNEL)?;
        }
        if let Some(res) = l2 {
            regions.push(Region::new(res)?, GFP_KERNEL)?;
        }
        if regions.is_empty() {
            return Err(ENOENT);
        }
        Ok(Self { regions })
    }

    /// Copies every region. Nothing has written them since the boot loader, which doesn't go
    /// through the CPU's caches, so they are read from memory.
    fn save(&mut self) {
        for region in self.regions.iter_mut() {
            let size = region.mem.size();
            clean_invalidate_poc(region.mem.ptr(), size);
            poc_barrier();
            // SAFETY: The mapping and the copy are both `size` bytes and don't overlap.
            unsafe { ptr::copy_nonoverlapping(region.mem.ptr(), region.copy.as_mut_ptr(), size) };
        }
    }

    /// Writes every region back as it was handed over, with the firmware stopped, and cleans it
    /// to the point of coherency for the firmware. Returns how many pages differed.
    pub(crate) fn put_back(self) -> usize {
        let mut written = 0;
        for region in self.regions.iter() {
            let size = region.mem.size();
            clean_invalidate_poc(region.mem.ptr(), size);
            poc_barrier();
            // SAFETY: The mapping is `size` bytes of reserved memory that nothing else touches
            // with the firmware stopped.
            let live = unsafe { core::slice::from_raw_parts_mut(region.mem.ptr(), size) };
            let n = put_back_pages(&region.copy, live);
            written += n;
            clean_poc(region.mem.ptr(), size);
        }
        poc_barrier();
        written
    }
}

#[kernel::macros::kunit_tests(asahi_boot_memory)]
mod tests {
    use super::*;

    fn pages(fill: &[u8]) -> KVec<u8> {
        let mut v = KVec::new();
        for byte in fill {
            for _ in 0..PAGE {
                v.push(*byte, GFP_KERNEL).unwrap();
            }
        }
        v
    }

    #[test]
    fn only_changed_pages_are_written() {
        let saved = pages(&[1, 2, 3]);
        let mut live = pages(&[1, 9, 3]);
        assert_eq!(put_back_pages(&saved, &mut live), 1);
        assert!(saved[..] == live[..]);
        assert_eq!(put_back_pages(&saved, &mut live), 0);
    }

    #[test]
    fn a_zeroed_region_is_written_whole() {
        let saved = pages(&[1, 2]);
        let mut live = pages(&[0, 0]);
        assert_eq!(put_back_pages(&saved, &mut live), 2);
        assert!(saved[..] == live[..]);
    }

    #[test]
    fn a_partial_last_page_is_compared() {
        let mut saved = pages(&[4]);
        saved.push(5, GFP_KERNEL).unwrap();
        let mut live = pages(&[4]);
        live.push(6, GFP_KERNEL).unwrap();
        assert_eq!(put_back_pages(&saved, &mut live), 1);
        assert_eq!(live[PAGE], 5);
    }
}
