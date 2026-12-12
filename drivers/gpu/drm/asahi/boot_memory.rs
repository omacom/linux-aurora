// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! The GPU firmware's reserved memory as the boot loader handed it over.
//!
//! The firmware's memory regions (the device's `memory-region` list: its data segment and the
//! tables it and the boot loader build) are set up by the boot loader once per boot. A firmware
//! that ran and was stopped, by an unbind or for a hibernation, leaves its data segment and its
//! tables behind, and booting it again from them faults. The first probe of a device in a boot
//! keeps a copy of every region the firmware may write, before anything touches them, and every
//! later probe of that device puts the copy back first, so each boot of the firmware starts
//! from memory as it was handed over.
//!
//! The text segment (`fw-text`) is not kept: the boot loader keeps it from being written, so it
//! never changes.

use core::ptr;

use kernel::{
    device,
    io::mem::{Mem, MemFlag},
    prelude::*,
    str::CStr, //
};

kernel::sync::global_lock! {
    // SAFETY: Module initialization initializes this lock before registering adapters.
    unsafe(uninit) static HANDED_OVER: Mutex<KVec<(usize, Carried)>> = KVec::new();
}

/// # Safety
///
/// Called exactly once per module instance, before any device probes.
pub(crate) unsafe fn init() {
    // SAFETY: The module initializer establishes the single-call ordering above.
    unsafe { HANDED_OVER.init() };
}

/// Called by a probe before anything writes the firmware's memory: keeps it as handed over on
/// the device's first probe, and puts it back on every later one.
pub(crate) fn prepare(dev: &device::Device) -> Result {
    let key = dev.as_raw() as usize;
    let mut handed_over = HANDED_OVER.lock();
    if let Some((_, carried)) = handed_over.iter_mut().find(|(k, _)| *k == key) {
        // A restored image finds the memory a later boot handed over.
        carried.save();
        return Ok(());
    }
    let mut carried = Carried::new(dev)?;
    carried.save();
    handed_over.push((key, carried), GFP_KERNEL)?;
    Ok(())
}

/// After the firmware stopped and its processors were reset: the memory goes back to how the
/// boot loader handed it over, so the next start boots the firmware afresh.
pub(crate) fn put_back(dev: &device::Device) {
    let key = dev.as_raw() as usize;
    let handed_over = HANDED_OVER.lock();
    if let Some((_, carried)) = handed_over.iter().find(|(k, _)| *k == key) {
        let pages = carried.put_back();
        dev_dbg!(dev, "GPU firmware memory as handed over: {} pages put back\n", pages);
    }
}

use crate::pgtable::{clean_invalidate_poc, clean_poc, poc_barrier};

/// The granule pages are compared and written back in.
const PAGE: usize = 1 << 14;

/// The region the boot loader keeps from being written.
const READ_ONLY: &[u8] = b"fw-text";

/// One reserved region and its copy.
struct Region {
    mem: Mem,
    copy: KVVec<u8>,
}

/// Every writable reserved region of a GPU, with its copy.
struct Carried {
    regions: KVec<Region>,
}

// SAFETY: The mappings are plain write-back memory owned by this object, and every access is
// made under `HANDED_OVER`'s lock, with the firmware stopped.
unsafe impl Send for Carried {}
// SAFETY: As above.
unsafe impl Sync for Carried {}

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
    /// Maps every region named in `dev`'s `memory-region-names` but the text, and allocates its
    /// copy. Nothing is copied yet.
    fn new(dev: &device::Device) -> Result<Self> {
        let node = dev.of_node().ok_or(ENODEV)?;
        let names: KVec<u8> = node.get_property(c"memory-region-names")?;
        let mut regions = KVec::new();
        for name in names.split_inclusive(|byte| *byte == 0) {
            let name = CStr::from_bytes_with_nul(name).map_err(|_| EINVAL)?;
            if name.is_empty() || name.to_bytes() == READ_ONLY {
                continue;
            }
            let res = node.reserved_mem_region_to_resource_byname(name)?;
            // SAFETY: A region the boot loader reserved (no-map) for the GPU firmware; it stays
            // reserved until reboot. The mapping is only used for CPU copies, never for DMA.
            let mem = unsafe { Mem::try_new(res, MemFlag::WB.into())? };
            let copy = KVVec::from_elem(0u8, mem.size(), GFP_KERNEL)?;
            regions.push(Region { mem, copy }, GFP_KERNEL)?;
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
    fn put_back(&self) -> usize {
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
