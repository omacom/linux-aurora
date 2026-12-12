// SPDX-License-Identifier: GPL-2.0-only OR MIT
//! G17P compute pool capacity for a validated Gen1 SCS request.

use kernel::prelude::*;
use super::initdata::{FREE_LIST_BLOCK_PAGES, FREE_LIST_BLOCK_SIZE};
use super::freelist::{COMPUTE_BLOCKS, COMPUTE_BLOCKS_PER_CORE, PAGE_LIST_SIZE};

pub(crate) fn extra_bytes(active_cores: u32, scs_pages: u16) -> Result<u64> {
    if active_cores == 0 { return Err(EINVAL); }
    if scs_pages == 0 { return Ok(0); }
    // Register0x101d1 counts 4-KiB pages and their 1-MiB large-page inventory.
    // Register0x0d479 reserves eight further pages for each enabled USC.
    let small = u64::from(scs_pages);
    let per_core = small.checked_add(small.div_ceil(256))
        .and_then(|pages| pages.checked_add(8)).ok_or(EOVERFLOW)?;
    let extra = per_core.checked_mul(u64::from(active_cores))
        .and_then(|pages| pages.checked_mul(4096)).ok_or(EOVERFLOW)?;
    Ok(extra)
}

/// Minimum compute pool in 1 MiB blocks for a GPU's active core count.
///
/// Scales linearly at [`COMPUTE_BLOCKS_PER_CORE`] (3) blocks per enabled USC
/// core and keeps whichever floor is larger between `base` and
/// [`COMPUTE_BLOCKS`].
pub(crate) fn base_blocks(base: usize, active_cores: u32) -> Result<usize> {
    if active_cores == 0 {
        return Err(EINVAL);
    }
    let scaled = usize::try_from(active_cores)
        .ok()
        .and_then(|cores| cores.checked_mul(COMPUTE_BLOCKS_PER_CORE))
        .ok_or(EOVERFLOW)?;
    Ok(scaled.max(base).max(COMPUTE_BLOCKS))
}

pub(crate) fn required_blocks(base: usize, active_cores: u32, scs_pages: u16) -> Result<usize> {
    let effective_base = base_blocks(base, active_cores)?;
    let extra = extra_bytes(active_cores, scs_pages)?;
    let base_bytes = u64::try_from(effective_base)
        .ok()
        .and_then(|blocks| blocks.checked_mul(FREE_LIST_BLOCK_SIZE as u64))
        .ok_or(EOVERFLOW)?;
    let bytes = extra.checked_add(base_bytes).ok_or(EOVERFLOW)?;
    let blocks = usize::try_from(bytes.div_ceil(FREE_LIST_BLOCK_SIZE as u64))
        .map_err(|_| EOVERFLOW)?;
    let maximum = PAGE_LIST_SIZE / (FREE_LIST_BLOCK_PAGES as usize * 8);
    if blocks > maximum { return Err(E2BIG); }
    Ok(blocks)
}

#[kernel::macros::kunit_tests(asahi_g17_compute_pool)]
mod tests {
    use super::*;

    #[test]
    fn small_parts_keep_default_floor() {
        for cores in [1, 5, 6, 7] {
            assert_eq!(base_blocks(COMPUTE_BLOCKS, cores), Ok(COMPUTE_BLOCKS));
            assert_eq!(required_blocks(COMPUTE_BLOCKS, cores, 0), Ok(COMPUTE_BLOCKS));
        }
    }

    #[test]
    fn larger_parts_scale_with_active_cores_and_keep_higher_static_floors() {
        assert_eq!(required_blocks(COMPUTE_BLOCKS, 16, 0), Ok(48));
        assert_eq!(required_blocks(COMPUTE_BLOCKS, 20, 0), Ok(60));
        assert_eq!(required_blocks(COMPUTE_BLOCKS, 32, 0), Ok(96));
        assert_eq!(required_blocks(96, 32, 0), Ok(96));
        assert_eq!(required_blocks(160, 40, 0), Ok(160));
    }

    #[test]
    fn ray_query_scratch_adds_on_top_of_scaled_base() {
        // 791 pages/core -> per_core = 791 + 4 + 8 = 803 4-KiB pages -> ceil(20 * 803 / 256) = 63 blocks.
        assert_eq!(required_blocks(COMPUTE_BLOCKS, 20, 791), Ok(60 + 63));
        // 5-core A18 Pro keeps base 21: ceil(5 * 803 / 256) = 16 blocks.
        assert_eq!(required_blocks(COMPUTE_BLOCKS, 5, 791), Ok(21 + 16));
    }

    #[test]
    fn rejects_invalid_shape_and_oversized_pools() {
        assert_eq!(base_blocks(COMPUTE_BLOCKS, 0), Err(EINVAL));
        assert_eq!(required_blocks(COMPUTE_BLOCKS, 0, 0), Err(EINVAL));
        assert_eq!(required_blocks(COMPUTE_BLOCKS, 400, 0), Err(E2BIG));
        assert_eq!(required_blocks(usize::MAX, 20, 0), Err(EOVERFLOW));
    }
}
