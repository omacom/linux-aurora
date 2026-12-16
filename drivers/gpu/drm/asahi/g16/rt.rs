// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Hardware ray tracing on G16G (RENDER_RAY_QUERY and BOUNDED_AS_BUILD).
//!
//! The command state is the shared G17P UAPI: a compute command's packed shader-context
//! scratch (SCS) layout and intersection tables, a render's per-stage ray-query state, and the
//! compute AS-build flag. The validation, the register words they become and the SCS memory
//! sizing are those of the M4 Pro (T6041, the same G16 GPU generation) on its 26B123 firmware
//! (`g17::fw::variant::V26B123`), except where macOS 27.2 on the J773g (G16G, 26B123) has
//! been traced: a ray-query compute item's 0x017e1/0x017d9 records and 0xd479 tail
//! ([`super::encode`]), and the SCS pools' freelists (+0x1c, [`SCS_FREELIST_RECORDS`]) and
//! row words (+0x48). The request validation and the pool sizing are [`crate::rt_scs`], shared
//! with the other backends. This module is pure: no kernel objects, no allocation.
//!
//! What neither settles for G16G stays off behind a named gate or is open, as trace questions
//! of mesa#577:
//!
//! - 0x017d9 (SCS enable) in a render stage, [`super::encode`]'s `RENDER_SCS_ENABLE` (T5,
//!   T6): the M4 Pro's 25G83 render programs write it in a stage with SCS. No G16G render with
//!   ray queries has been traced.
//! - 0x1a141 (SCS driver word), `COMPUTE_SCS_DRIVER_WORD` (T1): macOS's ray-query compute
//!   items on the J773g do not write it.
//! - The SCS-enable bit (T6, g17's kick header bit 61) is a u32 of each start command:
//!   StartCompute +0x40, StartTA +0x60, StartFS +0x78 (`fw::work`'s `START_SCS`). macOS 27.2 on
//!   the J773g sets it on every compute item whose list opens with 0x017e1 and on no other. A
//!   slot without it is not protected from the firmware's idle SCS teardown (0x017e0 = 0,
//!   compute and TA windows 0xff0000), which runs while its dispatch is still executing.
//! - A traversal exclusion between clients (T8): the A18 Pro needs one (`g17::traversal`), the
//!   M4 Pro's variants do not set it; G16G adds none.
//! - How macOS sizes the SCS pool for a given request (T3): it grows its compute pool beyond
//!   the M4 Pro's extras ([`pool_seeds`]); one request size does not give the rule.

use kernel::prelude::*;

pub(crate) use crate::rt_scs::{IntersectionTables, ScratchRequest};

/// The ray state of a compute command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ComputeRay {
    pub(crate) intersection: IntersectionTables,
    pub(crate) scratch: ScratchRequest,
}

impl ComputeRay {
    #[allow(dead_code, reason = "The empty state of the host regressions.")]
    pub(crate) const NONE: Self = Self {
        intersection: IntersectionTables::NONE,
        scratch: ScratchRequest::NONE,
    };

    /// As the M4 Pro (G17P command set): an auxiliary allocation is M5-only and must be zero,
    /// as must the reserved word; tables and scratch are independent of each other.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        scs_layout: u64,
        auxiliary: u32,
        reserved: u32,
        pool: u64,
        pool_bytes: u64,
        first: u32,
        count: u32,
        default_program: u64,
        default_control: u64,
    ) -> Result<Self> {
        if auxiliary != 0 || reserved != 0 {
            return Err(EINVAL);
        }
        Ok(Self {
            intersection: IntersectionTables::new(
                pool,
                pool_bytes,
                first,
                count,
                default_program,
                default_control,
            )?,
            scratch: ScratchRequest::new(scs_layout)?,
        })
    }
}

/// The ray state of one render stage (g17 `fw::render_rt::RayQueryStage`): index 0 the
/// vertex (tiling) stage, 1 the fragment stage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct RayQueryStage {
    pub(crate) intersection: IntersectionTables,
    pub(crate) scratch: ScratchRequest,
}

impl RayQueryStage {
    /// Size of one `drm_asahi_render_ray_query_stage`.
    pub(crate) const SIZE: usize = 56;

    #[allow(dead_code, reason = "The empty state of the host regressions.")]
    pub(crate) const NONE: Self = Self {
        intersection: IntersectionTables::NONE,
        scratch: ScratchRequest::NONE,
    };

    fn parse(wire: &[u8; Self::SIZE]) -> Result<Self> {
        let layout = u64::from_le_bytes([
            wire[0], wire[1], wire[2], wire[3], wire[4], wire[5], wire[6], wire[7],
        ]);
        let intersection = IntersectionTables::parse(&wire[8..])?;
        let scratch = ScratchRequest::new(layout)?;
        if scratch.enabled() != intersection.enabled() {
            return Err(EINVAL);
        }
        Ok(Self {
            intersection,
            scratch,
        })
    }

    /// Both stages from the render payload bytes after `prior_cdm`: shorter payloads are read
    /// zero-filled, bytes past the two stages must be zero.
    pub(crate) fn parse_pair(bytes: &[u8]) -> Result<[Self; 2]> {
        if bytes
            .get(2 * Self::SIZE..)
            .is_some_and(|tail| tail.iter().any(|&b| b != 0))
        {
            return Err(EINVAL);
        }
        let mut wire = [[0u8; Self::SIZE]; 2];
        for (index, stage) in wire.iter_mut().enumerate() {
            let start = (index * Self::SIZE).min(bytes.len());
            let end = ((index + 1) * Self::SIZE).min(bytes.len());
            stage[..end - start].copy_from_slice(&bytes[start..end]);
        }
        Ok([Self::parse(&wire[0])?, Self::parse(&wire[1])?])
    }

    /// Whether the stage carries intersection tables.
    pub(crate) fn traces(self) -> bool {
        self.intersection.enabled()
    }
}

/// Only the explicit AS-build bit (bit 2) is accepted; reserved and unrelated compute flags
/// stay invalid on G16G, as on the M4 Pro (g17 `timeout::as_build`).
pub(crate) fn as_build(flags: u32) -> Option<bool> {
    const AS_BUILD: u32 = 1 << 2;
    if flags & !AS_BUILD != 0 {
        None
    } else {
        Some(flags & AS_BUILD != 0)
    }
}

/// Whether a command needs the long execution allowance (g17 `timeout::select`): a compute
/// command with intersection tables, a render with tables in either stage, or an AS build.
pub(crate) fn select(compute_ray: bool, render_ray: [bool; 2], as_build: bool) -> bool {
    compute_ray || render_ray.into_iter().any(|enabled| enabled) || as_build
}

/// Freelist entries (4-KiB pages) of a UMA pool without SCS, the value G16G seeds today.
pub(crate) const BASE_SEEDS: u32 = 8192;
/// Records of a base UMA freelist: the capacity G16G's managers report at +0x1c for their
/// 0x20000-byte freelist (`UNK_1C_VALUE`).
pub(crate) const FREELIST_RECORDS: u32 = 16384;
/// Records of an SCS-capable pool's freelist: the +0x1c macOS 27.2 on the J773g writes on
/// every pool, over a 4-MiB freelist, whatever the pool's rows (20 to 108 seen).
pub(crate) const SCS_FREELIST_RECORDS: u32 = 0x80000;
/// Bytes of one freelist record, the 64-bit address of one 4-KiB seed.
pub(crate) const RECORD_BYTES: u64 = 8;
/// Bytes of one seed.
pub(crate) const SEED_BYTES: u64 = 0x1000;
/// Freelist entries of one 2-MiB pool-table row.
pub(crate) const SEEDS_PER_ROW: u32 = 512;
/// Maximum seeds for compute and standard render pools: the whole rows whose pool and
/// freelist fit one SCS pool window (126 rows, 252 MiB, and the 4-MiB freelist). The 256-row
/// pool table holds more.
pub(crate) const MAX_SCS_SEEDS: u32 = max_window_seeds(super::hw::client::SCS_POOL_WINDOW);
const _: () = assert!(BASE_SEEDS % SEEDS_PER_ROW == 0 && MAX_SCS_SEEDS % SEEDS_PER_ROW == 0);
const _: () = assert!(BASE_SEEDS < FREELIST_RECORDS && FREELIST_RECORDS < MAX_SCS_SEEDS);
const _: () = assert!(MAX_SCS_SEEDS < SCS_FREELIST_RECORDS);
const _: () = assert!(freelist_records(BASE_SEEDS) as u64 * RECORD_BYTES == 0x20000);

/// The freelist records (+0x1c) of a UMA pool with `seeds` entries. +0x1c is the record count
/// of the freelist +0x14 points at. A base pool keeps the 16384 G16G has always written; an
/// SCS-capable pool (more than the base seeds) gets [`SCS_FREELIST_RECORDS`], as macOS 27.2 on
/// the J773g gives every pool.
pub(crate) const fn freelist_records(seeds: u32) -> u32 {
    if seeds > BASE_SEEDS {
        SCS_FREELIST_RECORDS
    } else {
        FREELIST_RECORDS
    }
}

/// Bytes of the freelist of a pool with `seeds` entries, in whole 16-KiB pages.
pub(crate) const fn freelist_bytes(seeds: u32) -> u64 {
    (freelist_records(seeds) as u64 * RECORD_BYTES).next_multiple_of(0x4000)
}

/// Bytes an SCS pool window needs for a pool of `seeds` entries and, after it, its freelist.
pub(crate) const fn window_bytes(seeds: u32) -> u64 {
    seeds as u64 * SEED_BYTES + freelist_bytes(seeds)
}

/// The most whole-row seeds whose pool and freelist fit `window` bytes.
const fn max_window_seeds(window: u64) -> u32 {
    let mut seeds = (window / SEED_BYTES) as u32 / SEEDS_PER_ROW * SEEDS_PER_ROW;
    while seeds != 0 && window_bytes(seeds) > window {
        seeds -= SEEDS_PER_ROW;
    }
    seeds
}

/// The SCS pool of G16G: 2-MiB rows over the base pool, up to [`MAX_SCS_SEEDS`].
const POOL: crate::rt_scs::PoolGeometry = crate::rt_scs::PoolGeometry {
    base_seeds: BASE_SEEDS,
    seeds_per_row: SEEDS_PER_ROW,
    max_seeds: MAX_SCS_SEEDS,
};

/// Render-only limit. A table page holds 256 rows, two more than a wide window.
pub(crate) const MAX_RENDER_SEEDS: u32 = max_window_seeds(super::hw::client::WIDE_RENDER_WINDOW);
const _: () = assert!(MAX_RENDER_SEEDS < SCS_FREELIST_RECORDS);

pub(crate) const fn render_geometry(wide: bool) -> crate::rt_scs::PoolGeometry {
    if wide {
        crate::rt_scs::PoolGeometry {
            max_seeds: MAX_RENDER_SEEDS,
            ..POOL
        }
    } else {
        POOL
    }
}

/// Freelist entries a UMA pool needs to serve SCS requests of `pages` per stage at once (one
/// compute dispatch, or the two stages of one render): the base pool plus every stage's extra
/// pages ([`crate::rt_scs::extra_pages`]), rounded up to whole pool-table rows. E2BIG beyond
/// the largest SCS-capable pool ([`MAX_SCS_SEEDS`]); without SCS it is [`BASE_SEEDS`].
pub(crate) fn required_seeds(active_cores: u32, pages: &[u16]) -> Result<u32> {
    crate::rt_scs::required_seeds(&POOL, active_cores, pages)
}

/// The SCS-capable UMA pool a command runs on: one of at least `needed` freelist entries, or
/// if its VM has none yet, a new one of `pool` ([`pool_seeds`]). Both zero without scratch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ScsSeeds {
    pub(crate) needed: u32,
    pub(crate) pool: u32,
}

impl ScsSeeds {
    /// No scratch.
    pub(crate) const NONE: Self = Self { needed: 0, pool: 0 };
}

/// Freelist entries of the SCS-capable pools created for requests of `pages` per stage (a
/// render's two stages, or a compute dispatch and zero). The pools serve every later job of the
/// VM and cannot grow once the hardware may hold them, so they hold two stages at the larger
/// one where a window holds that, otherwise the request itself; E2BIG if neither fits.
///
/// - A render pool then takes a later queue that reserves the other stage too (Mesa replaces
///   its queue to add one).
/// - A compute pool gets two dispatches' extras. One is less than macOS provisions: for its
///   own ray-query kernel of 1703 pages per core, macOS 27.2 on the J773g grew the compute pool
///   to 108 rows, about 2.6 times the extras of [`crate::rt_scs::extra_pages`].
pub(crate) fn pool_seeds(active_cores: u32, pages: [u16; 2]) -> Result<u32> {
    crate::rt_scs::pool_seeds(&POOL, active_cores, pages)
}
