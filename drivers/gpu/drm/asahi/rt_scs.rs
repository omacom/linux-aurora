// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Shader-context scratch (SCS) and intersection-table validation shared by the GPU backends.
//!
//! The G17P ray-tracing command state, as decoded by the G16 backend (`g16::rt`): a packed SCS
//! layout becomes a per-core page request and its register words, intersection tables are
//! checked against the HAL200 Gen1 table rules, and an SCS request is sized into a UMA pool
//! whose row size and capacity the backend gives ([`PoolGeometry`]): 2-MiB rows on G16, 4-MiB
//! rows on G15. This module is pure: no kernel objects, no allocation, no firmware layout.
#![cfg_attr(not(CONFIG_DRM_ASAHI_G16), allow(dead_code))]

use kernel::prelude::*;

/// Validated per-command shader-context scratch request (g17 `fw::compute::ScratchRequest`).
///
/// The layout word is Apple's packed SCS layout: depth (bits 0:15), levels (16:23), cliques
/// (24:31), user (32:47) and driver (48:63). The region the hardware needs is derived with the
/// Gen1 section model: fixed prefixes totalling [`Self::FIXED_BYTES`], then per-thread stack,
/// per-thread driver and per-thread user bytes, rounded up with a two-page guard.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ScratchRequest {
    pages: u16,
    window: u64,
    stack: u64,
    driver: u64,
    tail: u64,
}

impl ScratchRequest {
    /// Native ScsLayoutGen1::getSectionEnd(4).
    const FIXED_BYTES: u64 = 0x58000;
    const THREADS_PER_CLIQUE: u64 = 32;
    const BYTES_PER_STACK_ENTRY: u64 = 8;
    const PAGE_SHIFT: u32 = 12;
    const PAGE_SIZE: u64 = 1 << Self::PAGE_SHIFT;
    const PAGES_PER_MIB: u64 = 1 << (20 - Self::PAGE_SHIFT);
    /// Window word when enabled: bit 24 plus the clique count at 16:23.
    const WINDOW_ENABLED: u64 = 1 << 24;
    /// Disabled window word: the value G16G's work lists write today.
    pub(crate) const WINDOW_DISABLED: u64 = 0xff_0000;
    /// Disabled stack word: the value G16G's work lists write today.
    pub(crate) const STACK_DISABLED: u64 = 8;
    /// TA/FS tail reservation when enabled (0xd471, 0xd469), matching macOS 27.2's J773g
    /// ray-query tail reservation (0x2c).
    const TAIL_ENABLED: u64 = 0x2c;
    /// Compute tail reservation when enabled (0xd479), as macOS 27.2 on the J773g writes it in
    /// its ray-query compute work.
    const COMPUTE_TAIL_ENABLED: u64 = 0x2c;

    /// No scratch.
    pub(crate) const NONE: Self = Self {
        pages: 0,
        window: Self::WINDOW_DISABLED,
        stack: Self::STACK_DISABLED,
        driver: 0,
        tail: 0,
    };

    /// Payload-free layouts request no scratch even if depth or cliques are set.
    pub(crate) fn new(layout: u64) -> Result<Self> {
        let depth = layout & u64::from(u16::MAX);
        let cliques = (layout >> 24) & u64::from(u8::MAX);
        let user = (layout >> 32) & u64::from(u16::MAX);
        let driver = (layout >> 48) & u64::from(u16::MAX);
        if user == 0 && driver == 0 {
            return Ok(Self::NONE);
        }
        let threads = cliques
            .checked_mul(Self::THREADS_PER_CLIQUE)
            .ok_or(EINVAL)?;
        let stack_bytes = threads
            .checked_mul(
                depth
                    .checked_mul(Self::BYTES_PER_STACK_ENTRY)
                    .ok_or(EINVAL)?,
            )
            .ok_or(EINVAL)?;
        let driver_bytes = threads.checked_mul(driver).ok_or(EINVAL)?;
        let user_bytes = threads.checked_mul(user).ok_or(EINVAL)?;
        let end = Self::FIXED_BYTES
            .checked_add(stack_bytes)
            .and_then(|bytes| bytes.checked_add(driver_bytes))
            .and_then(|bytes| bytes.checked_add(user_bytes))
            .and_then(|bytes| bytes.checked_add(2 * Self::PAGE_SIZE - 1))
            .ok_or(EINVAL)?;
        let pages = end >> Self::PAGE_SHIFT;
        Ok(Self {
            pages: u16::try_from(pages).map_err(|_| EINVAL)?,
            window: Self::WINDOW_ENABLED | (cliques << 16),
            stack: depth & !7,
            // The Gen1 register list publishes no level region: the word stays zero.
            driver: 0,
            tail: Self::TAIL_ENABLED,
        })
    }

    pub(crate) fn enabled(self) -> bool {
        self.pages != 0
    }

    /// Per-core 4-KiB pages of the request.
    pub(crate) fn pages(self) -> u16 {
        self.pages
    }

    /// 0x101d1 (compute), 0x101c9 (TA), 0x101c1 (FS): the pages and their 1-MiB count.
    pub(crate) fn size_word(self) -> u64 {
        let pages = u64::from(self.pages);
        pages | (pages.div_ceil(Self::PAGES_PER_MIB) << 16)
    }

    /// 0x107a1 (compute), 0x10799 (TA); the FS 0x10791 also sets bit 9.
    pub(crate) fn window_word(self) -> u64 {
        self.window
    }

    /// 0x1a0e9 (compute), 0x1a0f1 (TA), 0x1a0f9 (FS).
    pub(crate) fn stack_word(self) -> u64 {
        self.stack
    }

    /// 0x1a141 (compute), written only with `COMPUTE_SCS_DRIVER_WORD`.
    pub(crate) fn driver_word(self) -> u64 {
        self.driver
    }

    /// 0xd471 (TA), 0xd469 (FS).
    pub(crate) fn tail_word(self) -> u64 {
        self.tail
    }

    /// 0xd479 (compute).
    pub(crate) fn compute_tail_word(self) -> u64 {
        if self.enabled() {
            Self::COMPUTE_TAIL_ENABLED
        } else {
            0
        }
    }
}

/// Validated intersection tables (g17 `fw::compute::IntersectionTables`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct IntersectionTables {
    pub(crate) pool: u64,
    pub(crate) pool_bytes: u64,
    first: u32,
    count: u32,
    pub(crate) default_program: u64,
    default_control: u64,
}

impl IntersectionTables {
    pub(crate) const NONE: Self = Self {
        pool: 0,
        pool_bytes: 0,
        first: 0,
        count: 0,
        default_program: 0,
        default_control: 0,
    };

    /// The HAL200 Gen1 table: a 16-KiB aligned pool of 16-KiB units below 2^48, a byte-sized
    /// table length of 25 bits, 128-byte entries, and a default program whose 48-bit code
    /// address is 64-byte aligned and whose control word has bit 40 set.
    pub(crate) fn new(
        pool: u64,
        pool_bytes: u64,
        first: u32,
        count: u32,
        default_program: u64,
        default_control: u64,
    ) -> Result<Self> {
        if pool == 0 {
            if pool_bytes != 0
                || first != 0
                || count != 0
                || default_program != 0
                || default_control != 0
            {
                return Err(EINVAL);
            }
            return Ok(Self::NONE);
        }
        let end = pool.checked_add(pool_bytes).ok_or(EINVAL)?;
        let blocks_end = u64::from(first) + u64::from(count);
        let code = default_program & 0x0000_ffff_ffff_ffff;
        if pool & 0x3fff != 0
            || pool_bytes == 0
            || pool_bytes & 0x3fff != 0
            || end > (1u64 << 48)
            || (pool_bytes >> 14) >= (1u64 << 25)
            || count == 0
            || count >= (1 << 18)
            || blocks_end * 128 > pool_bytes
            || code & 63 != 0
            || default_control & !0x0000_7fff_0000_3fff != 0
            || (code == 0 && (default_program != 0 || default_control != 0))
            || (code != 0 && default_control & (1u64 << 40) == 0)
        {
            return Err(EINVAL);
        }
        Ok(Self {
            pool,
            pool_bytes,
            first,
            count,
            default_program,
            default_control,
        })
    }

    /// A render stage's 48-byte table: the auxiliary word (zero or 8..=32, only with a pool),
    /// four MBZ bytes, then the fields of [`Self::new`]. Bytes past 48 must be zero. The
    /// auxiliary word is validated only: the M4 Pro's render programs write the scratch tail
    /// where its compute program would write it.
    pub(crate) fn parse(bytes: &[u8]) -> Result<Self> {
        if bytes
            .get(48..)
            .is_some_and(|tail| tail.iter().any(|&b| b != 0))
        {
            return Err(EINVAL);
        }
        let mut tail = [0u8; 48];
        let count = bytes.len().min(tail.len());
        tail[..count].copy_from_slice(&bytes[..count]);
        let u32_at =
            |at: usize| u32::from_le_bytes([tail[at], tail[at + 1], tail[at + 2], tail[at + 3]]);
        let u64_at = |at: usize| u64::from(u32_at(at)) | u64::from(u32_at(at + 4)) << 32;
        let auxiliary = u32_at(0);
        if u32_at(4) != 0 || (auxiliary != 0 && !(8..=32).contains(&auxiliary)) {
            return Err(EINVAL);
        }
        let tables = Self::new(
            u64_at(8),
            u64_at(16),
            u32_at(24),
            u32_at(28),
            u64_at(32),
            u64_at(40),
        )?;
        if auxiliary != 0 && !tables.enabled() {
            return Err(EINVAL);
        }
        Ok(tables)
    }

    pub(crate) fn enabled(self) -> bool {
        self.pool != 0
    }

    /// The 48-bit address of the default program, or zero.
    pub(crate) fn default_code(self) -> u64 {
        self.default_program & 0x0000_ffff_ffff_ffff
    }

    /// The six table words: compute 0x1a089, 0x1a091, 0x1a059, 0x1a061, 0x1a0b9, 0x1a0c1; TA
    /// 0x1a099, 0x1a0a1, 0x1a069, 0x1a071, 0x1a0c9, 0x1a0d1; FS 0x1a0a9, 0x1a0b1, 0x1a079,
    /// 0x1a081, 0x1a0d9, 0x1a0e1. The M4 Pro's encoding (AGXMetalG17P endComputePass): the
    /// first entry, the byte length, and two fixed pool words. Zero without tables, the value
    /// G16G's work lists write today.
    pub(crate) fn words(self) -> [u64; 6] {
        if !self.enabled() {
            return [0; 6];
        }
        [
            self.pool + u64::from(self.first) * 128,
            0xc000_0000 | (u64::from(self.count) << 7),
            0x6f_0000_0000,
            0x3feff,
            self.default_program,
            self.default_control,
        ]
    }
}

/// The 4-KiB pages one SCS request adds to a UMA pool for `active_cores` cores, as the M4 Pro
/// sizes its free list (g17 `fw::compute_pool::extra_bytes`): per core the request's pages,
/// their 1-MiB large-page inventory (pages / 256, rounded up) and eight tail pages.
pub(crate) fn extra_pages(active_cores: u32, scs_pages: u16) -> Result<u64> {
    if active_cores == 0 {
        return Err(EINVAL);
    }
    if scs_pages == 0 {
        return Ok(0);
    }
    let small = u64::from(scs_pages);
    small
        .checked_add(small.div_ceil(256))
        .and_then(|pages| pages.checked_add(8))
        .and_then(|pages| pages.checked_mul(u64::from(active_cores)))
        .ok_or(EOVERFLOW)
}

/// The rows and capacity of the UMA pool an SCS request is sized into, in 4-KiB freelist
/// entries (seeds): `base_seeds` the pool needs without SCS, `seeds_per_row` one pool-table row
/// (512 for a 2-MiB row, 1024 for a 4-MiB row) and `max_seeds` the largest pool the backend can
/// place.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct PoolGeometry {
    pub(crate) base_seeds: u32,
    pub(crate) seeds_per_row: u32,
    pub(crate) max_seeds: u32,
}

/// Freelist entries a UMA pool of `geometry` needs to serve SCS requests of `pages` per stage at
/// once (one compute dispatch, or the two stages of one render): the base pool plus every
/// stage's [`extra_pages`], rounded up to whole pool-table rows. E2BIG beyond
/// `geometry.max_seeds`; without SCS it is `geometry.base_seeds`. EINVAL for a zero row.
pub(crate) fn required_seeds(
    geometry: &PoolGeometry,
    active_cores: u32,
    pages: &[u16],
) -> Result<u32> {
    if geometry.seeds_per_row == 0 {
        return Err(EINVAL);
    }
    let mut seeds = u64::from(geometry.base_seeds);
    for &stage in pages {
        seeds = seeds
            .checked_add(extra_pages(active_cores, stage)?)
            .ok_or(EOVERFLOW)?;
    }
    let row = u64::from(geometry.seeds_per_row);
    let seeds = seeds.checked_add(row - 1).ok_or(EOVERFLOW)? / row * row;
    if seeds > u64::from(geometry.max_seeds) {
        return Err(E2BIG);
    }
    u32::try_from(seeds).map_err(|_| E2BIG)
}

/// Freelist entries of a pool of `geometry` created for requests of `pages` per stage: two
/// stages at the larger one where that fits, otherwise the request itself; E2BIG if neither
/// fits. A pool that cannot grow once the hardware may hold it then also serves a later job
/// that reserves the other stage.
pub(crate) fn pool_seeds(
    geometry: &PoolGeometry,
    active_cores: u32,
    pages: [u16; 2],
) -> Result<u32> {
    let largest = pages[0].max(pages[1]);
    required_seeds(geometry, active_cores, &[largest, largest])
        .or_else(|_| required_seeds(geometry, active_cores, &pages))
}
