// SPDX-License-Identifier: GPL-2.0-only

//! Ray queries: a dispatch's or render stage's shader-context scratch (SCS) and intersection
//! tables (`DRM_AURORA_SUB_RAY_QUERY`), validated and turned into register words as stock does,
//! and the private-memory pool extras the scratch needs.
//!
//! The scratch takes no address: its size words tell each core how many pages to carve out of
//! the queue's USC private-memory pool, which grows by as much. Ported without changing the
//! arithmetic from stock's `g17/fw/compute.rs` (`ScratchRequest`, `IntersectionTables`: the
//! Gen1 section model of G17P, which `rt_scs.rs` and `g16/rt.rs` share with Classic),
//! `g17/fw/m5/compute.rs` (the Gen2 model and table words of M5), `g17/fw/render_rt.rs`
//! (`RayQueryStage`, `required_blocks`) and `g17/fw/compute_pool.rs`. Pure: no kernel objects,
//! no allocation.

use kernel::prelude::*;
use kernel::uapi;

/// Bytes of one `struct drm_aurora_ray_query`, stock's `drm_asahi_render_ray_query_stage`.
pub(crate) const RAY_QUERY_SIZE: usize = core::mem::size_of::<uapi::drm_aurora_ray_query>();
static_assert!(RAY_QUERY_SIZE == 56);

/// Which command set a tier's ray state is checked and encoded for.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Tier {
    /// The tier runs no ray queries: the sub-block is refused with EOPNOTSUPP.
    None,
    /// HAL200 (A18 Pro): Gen1 scratch, compute and render stages.
    G17p,
    /// Classic (stock's G16 backend, generation 15 and later): Gen1 scratch, compute and render
    /// stages, the Classic tail ([`CLASSIC_TAIL`]) and SCS-capable UMA pools ([`classic`]).
    Classic,
    /// HAL300 (M5): Gen2 scratch with its auxiliary allocation, compute only (stock
    /// `render_ray_query: false`, g17/fw/variant.rs:255-280).
    M5,
}

/// Gen1 shader-context scratch: stock `ScratchRequest` (g17/fw/compute.rs:44-159,
/// rt_scs.rs:14-140). The packed layout is depth (bits 0:15), levels (16:23), cliques (24:31),
/// user (32:47) and driver (48:63) bytes; the region is the fixed sections (0x58000 bytes), then
/// per thread the stack, driver and user bytes, with a two-page guard. A layout with neither user
/// nor driver bytes asks for no scratch. Zero is no scratch, so a zeroed value is [`Self::NONE`].
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub(crate) struct Gen1Scratch {
    pages: u16,
    cliques: u8,
    depth: u16,
}

impl Gen1Scratch {
    /// Native `ScsLayoutGen1::getSectionEnd(4)`.
    const FIXED_BYTES: u64 = 0x58000;
    const THREADS_PER_CLIQUE: u64 = 32;
    const BYTES_PER_STACK_ENTRY: u64 = 8;
    const PAGE_SHIFT: u32 = 12;
    const PAGE_SIZE: u64 = 1 << Self::PAGE_SHIFT;
    const PAGES_PER_MIB: u64 = 1 << (20 - Self::PAGE_SHIFT);
    /// Window word when enabled: bit 24 plus the clique count at 16:23.
    const WINDOW_ENABLED: u64 = 1 << 24;
    /// The disabled window and stack words (`UNK_10791`, `UNK_1A0E9`).
    pub(crate) const WINDOW_DISABLED: u64 = 0xff_0000;
    pub(crate) const STACK_DISABLED: u64 = 8;

    pub(crate) const NONE: Self = Self {
        pages: 0,
        cliques: 0,
        depth: 0,
    };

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
        Ok(Self {
            pages: u16::try_from(end >> Self::PAGE_SHIFT).map_err(|_| EINVAL)?,
            cliques: cliques as u8,
            depth: depth as u16,
        })
    }

    pub(crate) fn enabled(self) -> bool {
        self.pages != 0
    }

    /// Per-core 4 KiB pages of the request.
    pub(crate) fn pages(self) -> u16 {
        self.pages
    }

    /// 0x101d1 (compute), 0x101c9 (TA), 0x101c1 (fragment): the pages and their 1 MiB count.
    pub(crate) fn size_word(self) -> u64 {
        let pages = u64::from(self.pages);
        pages | (pages.div_ceil(Self::PAGES_PER_MIB) << 16)
    }

    /// 0x107a1 (compute), 0x10799 (TA); the fragment's 0x10791 also sets bit 9.
    pub(crate) fn window_word(self) -> u64 {
        if self.enabled() {
            Self::WINDOW_ENABLED | (u64::from(self.cliques) << 16)
        } else {
            Self::WINDOW_DISABLED
        }
    }

    /// 0x1a0e9 (compute), 0x1a0f1 (TA), 0x1a0f9 (fragment).
    pub(crate) fn stack_word(self) -> u64 {
        if self.enabled() {
            u64::from(self.depth) & !7
        } else {
            Self::STACK_DISABLED
        }
    }

    /// 0xd479 (compute), 0xd471 (TA), 0xd469 (fragment): the tier's tail reservation with
    /// scratch, else zero. G17P reserves [`G17P_TAIL`] (g17/fw/compute.rs:77), Classic
    /// [`CLASSIC_TAIL`] (rt_scs.rs:43-48).
    pub(crate) fn tail_word(self, tail: u64) -> u64 {
        if self.enabled() {
            tail
        } else {
            0
        }
    }
}

/// The tail reservation of a G17P stage with scratch (stock `TAIL_ENABLED`).
pub(crate) const G17P_TAIL: u64 = 8;
/// The tail reservation of a Classic compute or render stage with scratch, as macOS 27.2 on the
/// J773g writes it (stock rt_scs.rs `TAIL_ENABLED`, `COMPUTE_TAIL_ENABLED`, 39-48).
pub(crate) const CLASSIC_TAIL: u64 = 0x2c;
/// Gen2 (M5) shader-context scratch: stock `g17/fw/m5/compute.rs` `ScratchRequest` (192-243).
/// No cliques is no scratch; four fixed sections (0x68000 bytes), then per thread the stack and
/// driver bytes (their end must fit 24 bits), the user bytes and the per-level state.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub(crate) struct Gen2Scratch {
    layout: u64,
    driver_end: u32,
    pages: u16,
}

impl Gen2Scratch {
    pub(crate) const NONE: Self = Self {
        layout: 0,
        driver_end: 0,
        pages: 0,
    };

    pub(crate) fn new(layout: u64) -> Result<Self> {
        let cliques = (layout >> 24) & 0xff;
        if cliques == 0 {
            return Ok(Self::NONE);
        }
        let depth = layout & 0xffff;
        let levels = (layout >> 16) & 0xff;
        let user = (layout >> 32) & 0xffff;
        let driver = layout >> 48;
        let threads = cliques * 32;
        let driver_end = 0x68000 + threads * (depth * 8 + driver);
        if driver_end > 0xff_ffff {
            return Err(EINVAL);
        }
        let bytes = driver_end + threads * user + cliques * 256 * (levels + u64::from(levels > 1));
        let pages = (bytes + 0x1fff) >> 12;
        Ok(Self {
            layout,
            driver_end: driver_end as u32,
            pages: u16::try_from(pages).map_err(|_| EINVAL)?,
        })
    }

    pub(crate) fn enabled(self) -> bool {
        self.pages != 0
    }

    pub(crate) fn pages(self) -> u16 {
        self.pages
    }

    /// 0x101d1.
    pub(crate) fn size_word(self) -> u64 {
        let pages = u64::from(self.pages);
        pages | (pages.div_ceil(256) << 16)
    }

    /// 0x107a1, before the matrix bit.
    pub(crate) fn window_word(self) -> u64 {
        if self.enabled() {
            (1 << 24) | (((self.layout >> 24) & 0xff) << 16)
        } else {
            0xff_0000
        }
    }

    /// 0x1a0e9.
    pub(crate) fn stack_word(self) -> u64 {
        if self.enabled() {
            self.layout & 0xfff8
        } else {
            8
        }
    }

    /// 0x1a141: the end of the driver section and the level count.
    pub(crate) fn driver_word(self) -> u64 {
        if !self.enabled() {
            return 0;
        }
        let levels = (self.layout >> 16) & 0xff;
        u64::from(self.driver_end) | ((levels + u64::from(levels > 1)) << 24)
    }
}

/// Intersection tables: a 16 KiB aligned pool of 128-byte entries below 2^48 and a default
/// program (stock `IntersectionTables::new`, g17/fw/compute.rs:276-302, the same rules as
/// g17/fw/m5/compute.rs:265-291 and rt_scs.rs:166-211). A zero pool is none.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub(crate) struct Tables {
    pub(crate) pool: u64,
    pub(crate) pool_bytes: u64,
    first: u32,
    count: u32,
    pub(crate) default_program: u64,
    default_control: u64,
}

impl Tables {
    pub(crate) const NONE: Self = Self {
        pool: 0,
        pool_bytes: 0,
        first: 0,
        count: 0,
        default_program: 0,
        default_control: 0,
    };

    pub(crate) fn new(q: &uapi::drm_aurora_ray_query) -> Result<Self> {
        let (pool, pool_bytes, first, count) = (
            q.intersection_pool,
            q.intersection_pool_bytes,
            q.intersection_first,
            q.intersection_count,
        );
        let (default_program, default_control) = (
            q.intersection_default_program,
            q.intersection_default_control,
        );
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

    pub(crate) fn enabled(self) -> bool {
        self.pool != 0
    }

    /// The six Gen1 table words (AGXMetalG17P endComputePass): compute 0x1a089, 0x1a091,
    /// 0x1a059, 0x1a061, 0x1a0b9, 0x1a0c1; TA 0x1a099, 0x1a0a1, 0x1a069, 0x1a071, 0x1a0c9,
    /// 0x1a0d1; fragment 0x1a0a9, 0x1a0b1, 0x1a079, 0x1a081, 0x1a0d9, 0x1a0e1. Zero without
    /// tables (g17/fw/compute.rs:347-354, rt_scs.rs:262-274).
    pub(crate) fn gen1_words(self) -> [u64; 6] {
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

    /// The six M5 table words: the first entry with bit 51, the length, the pool and its size in
    /// 16 KiB pages (g17/fw/m5/compute.rs:293-299).
    pub(crate) fn m5_words(self) -> [u64; 6] {
        if !self.enabled() {
            return [0; 6];
        }
        [
            (self.pool + u64::from(self.first) * 128) | (1u64 << 51),
            0xc000_0000 | (u64::from(self.count) << 7),
            self.pool,
            self.pool_bytes >> 14,
            self.default_program,
            self.default_control,
        ]
    }
}

/// The table pool's auxiliary word: zero, or 8..=32 with tables (stock
/// `IntersectionTables::parse`, g17/fw/compute.rs:318-341), and the MBZ pad.
fn auxiliary(q: &uapi::drm_aurora_ray_query, tables: Tables) -> Result<u32> {
    let aux = q.auxiliary;
    if q.pad != 0 || (aux != 0 && (!(8..=32).contains(&aux) || !tables.enabled())) {
        return Err(EINVAL);
    }
    Ok(aux)
}

/// The ray state of a compute dispatch. Zeroed is none.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub(crate) struct ComputeRay {
    pub(crate) tables: Tables,
    pub(crate) gen1: Gen1Scratch,
    /// M5.
    pub(crate) gen2: Gen2Scratch,
    /// M5: the per-USC pages of the scratch's auxiliary storage (`0x0d479`), which its pool is
    /// sized for (stock `cdm_auxiliary_allocation`).
    pub(crate) auxiliary: u32,
}

impl ComputeRay {
    /// A compute command's ray state on `tier`, as stock checks it (g17/command.rs:1003-1060):
    /// tables and scratch are independent; the auxiliary allocation is M5's alone.
    pub(crate) fn new(q: &uapi::drm_aurora_ray_query, tier: Tier) -> Result<Self> {
        let tables = Tables::new(q)?;
        match tier {
            Tier::None => Err(EOPNOTSUPP),
            /* Classic as the M4 Pro (stock g16/rt.rs `ComputeRay::new`, 56-80). */
            Tier::G17p | Tier::Classic => {
                if auxiliary(q, tables)? != 0 {
                    return Err(EINVAL);
                }
                Ok(Self {
                    tables,
                    gen1: Gen1Scratch::new(q.scs_layout)?,
                    ..Self::default()
                })
            }
            /* M5: its reserved word is zero, and the auxiliary allocation is the per-USC pages
             * of the dispatch's scratch storage, so there is none without scratch (stock
             * g17/command.rs:1003-1016, 1030-1046). */
            Tier::M5 => {
                let gen2 = Gen2Scratch::new(q.scs_layout)?;
                if q.pad != 0 || (!gen2.enabled() && q.auxiliary != 0) {
                    return Err(EINVAL);
                }
                Ok(Self {
                    tables,
                    gen2,
                    auxiliary: q.auxiliary,
                    ..Self::default()
                })
            }
        }
    }

    /// The scratch of the tier's model is enabled (the SCS brackets and kick bit 61 apply).
    pub(crate) fn scratch(&self) -> bool {
        self.gen1.enabled() || self.gen2.enabled()
    }

    /// The command traces rays: it carries tables or scratch (stock `traces_rays`,
    /// g17/command.rs:744-757).
    pub(crate) fn traces(&self) -> bool {
        self.tables.enabled() || self.scratch()
    }
}

/// The ray state of one render stage (stock `RayQueryStage`, g17/fw/render_rt.rs:11-67,
/// g16/rt.rs:82-137): scratch and tables come together; the auxiliary word is checked only.
/// Zeroed is none.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub(crate) struct StageRay {
    pub(crate) tables: Tables,
    pub(crate) scratch: Gen1Scratch,
}

impl StageRay {
    pub(crate) fn new(q: &uapi::drm_aurora_ray_query) -> Result<Self> {
        let tables = Tables::new(q)?;
        auxiliary(q, tables)?;
        let scratch = Gen1Scratch::new(q.scs_layout)?;
        if scratch.enabled() != tables.enabled() {
            return Err(EINVAL);
        }
        Ok(Self { tables, scratch })
    }

    pub(crate) fn enabled(&self) -> bool {
        self.tables.enabled() || self.scratch.enabled()
    }
}

/// The per-core extra bytes one Gen1 scratch request adds to a G17P pool (stock
/// `compute_pool::extra_bytes`, g17/fw/compute_pool.rs:8-19): the request's pages, their 1 MiB
/// large-page inventory and eight tail pages, for every active core.
pub(crate) fn g17p_extra_bytes(active_cores: u32, pages: u16) -> Result<u64> {
    if active_cores == 0 {
        return Err(EINVAL);
    }
    if pages == 0 {
        return Ok(0);
    }
    let small = u64::from(pages);
    let per_core = small
        .checked_add(small.div_ceil(256))
        .and_then(|pages| pages.checked_add(8))
        .ok_or(EOVERFLOW)?;
    per_core
        .checked_mul(u64::from(active_cores))
        .and_then(|pages| pages.checked_mul(4096))
        .ok_or(EOVERFLOW)
}

/// Bytes of one G17P pool block (stock `FREE_LIST_BLOCK_SIZE`, 0x100 pages of 4 KiB).
const G17P_BLOCK_BYTES: u64 = 0x10_0000;
/// The most blocks a G17P pool's page list holds (stock `PAGE_LIST_SIZE / (0x100 * 8)`).
pub(crate) const G17P_MAX_BLOCKS: usize = 0x20_0000 / (0x100 * 8);
/// The default G17P compute and render pools (stock `COMPUTE_BLOCKS`, `RENDER_BLOCKS`).
pub(crate) const G17P_COMPUTE_BLOCKS: usize = 21;
pub(crate) const G17P_RENDER_BLOCKS: usize = 44;
/// Blocks per enabled core of larger parts (stock `COMPUTE_BLOCKS_PER_CORE`,
/// `MULTI_CLUSTER_RENDER_BLOCKS_PER_CORE`).
const G17P_BLOCKS_PER_CORE: usize = 3;

fn g17p_blocks(base: usize, extra: u64) -> Result<usize> {
    let base_bytes = u64::try_from(base)
        .ok()
        .and_then(|blocks| blocks.checked_mul(G17P_BLOCK_BYTES))
        .ok_or(EOVERFLOW)?;
    let bytes = extra.checked_add(base_bytes).ok_or(EOVERFLOW)?;
    let blocks = usize::try_from(bytes.div_ceil(G17P_BLOCK_BYTES)).map_err(|_| EOVERFLOW)?;
    if blocks > G17P_MAX_BLOCKS {
        return Err(E2BIG);
    }
    Ok(blocks)
}

/// Blocks of the G17P compute pool a dispatch with `pages` of scratch per core runs on (stock
/// `compute_pool::required_blocks` with the default base, g17/fw/compute_pool.rs:21-50).
pub(crate) fn g17p_compute_blocks(active_cores: u32, pages: u16) -> Result<usize> {
    if active_cores == 0 {
        return Err(EINVAL);
    }
    let scaled = usize::try_from(active_cores)
        .ok()
        .and_then(|cores| cores.checked_mul(G17P_BLOCKS_PER_CORE))
        .ok_or(EOVERFLOW)?;
    g17p_blocks(
        scaled.max(G17P_COMPUTE_BLOCKS),
        g17p_extra_bytes(active_cores, pages)?,
    )
}

/// Blocks of the G17P render pool of an owner whose renders reserve `pages` of scratch per core
/// in their vertex and fragment stages, shared by its `pairs` render pairs (stock
/// `render_rt::required_blocks`, g17/fw/render_rt.rs:70-117): one- and two-cluster parts keep the
/// default pool as their base, larger ones three blocks per enabled core.
pub(crate) fn g17p_render_blocks(
    active_cores: u32,
    clusters: u32,
    pages: [u16; 2],
    pairs: u8,
) -> Result<usize> {
    if active_cores == 0 || clusters == 0 {
        return Err(EINVAL);
    }
    let base = if clusters <= 2 {
        G17P_RENDER_BLOCKS
    } else {
        usize::try_from(active_cores)
            .ok()
            .and_then(|cores| cores.checked_mul(G17P_BLOCKS_PER_CORE))
            .ok_or(EOVERFLOW)?
            .max(G17P_RENDER_BLOCKS)
    };
    let extra = g17p_extra_bytes(active_cores, pages[0])?
        .checked_add(g17p_extra_bytes(active_cores, pages[1])?)
        .and_then(|bytes| bytes.checked_mul(u64::from(pairs)))
        .ok_or(EOVERFLOW)?;
    g17p_blocks(base, extra)
}

/// Classic SCS-capable UMA pools (stock `g16/rt.rs`, 139-250, and `rt_scs.rs`, 276-344): a
/// command with scratch runs on a UMA pool of 4 KiB seeds in whole 2 MiB pool-table rows, the
/// base pool's 8192 plus the extra pages of every stage it serves at once, in one 256 MiB window
/// with its freelist after it.
pub(crate) mod classic {
    use kernel::prelude::*;

    /// Seeds of a UMA pool without SCS (stock `BASE_SEEDS`).
    pub(crate) const BASE_SEEDS: u32 = 8192;
    /// Records of a base pool's freelist (stock `FREELIST_RECORDS`, the managers' +0x1c).
    pub(crate) const FREELIST_RECORDS: u32 = 16384;
    /// Records of an SCS-capable pool's freelist, whatever its rows (stock
    /// `SCS_FREELIST_RECORDS`, as macOS 27.2 on the J773g writes +0x1c).
    pub(crate) const SCS_FREELIST_RECORDS: u32 = 0x80000;
    /// Bytes of one freelist record, the address of one seed.
    pub(crate) const RECORD_BYTES: u64 = 8;
    /// Bytes of one seed.
    pub(crate) const SEED_BYTES: u64 = 0x1000;
    /// Seeds of one 2 MiB pool-table row.
    pub(crate) const SEEDS_PER_ROW: u32 = 512;
    /// Bytes of a pool-table row's entry (stock `pools::TABLE_STRIDE`).
    pub(crate) const ROW_STRIDE: u64 = 0x40;
    /// Bytes of the window an SCS-capable pool and its freelist take (stock
    /// `client::SCS_POOL_WINDOW`, g16/hw.rs:1394).
    pub(crate) const POOL_WINDOW: u64 = 0x1000_0000;
    /// Bytes of the wide render SCS window on >=4-cluster Classic GPUs (512 MiB, stock
    /// `client::WIDE_RENDER_WINDOW`, g16/hw.rs).
    pub(crate) const WIDE_RENDER_WINDOW: u64 = 0x2000_0000;
    /// The most seeds of an SCS-capable pool: the whole rows whose pool and freelist fit one
    /// window, 126 rows (stock `MAX_SCS_SEEDS`).
    pub(crate) const MAX_SCS_SEEDS: u32 = max_window_seeds(POOL_WINDOW);
    /// The most seeds of a wide Classic render SCS pool: 254 rows (130,048 seeds) plus its
    /// 4 MiB freelist fit inside [`WIDE_RENDER_WINDOW`], and 254 * 64 B = 16,256 B fits inside
    /// the 16 KiB page list.
    pub(crate) const MAX_WIDE_RENDER_SEEDS: u32 = max_window_seeds(WIDE_RENDER_WINDOW);
    const _: () = assert!(BASE_SEEDS % SEEDS_PER_ROW == 0 && MAX_SCS_SEEDS % SEEDS_PER_ROW == 0);
    const _: () = assert!(BASE_SEEDS < FREELIST_RECORDS && FREELIST_RECORDS < MAX_SCS_SEEDS);
    const _: () = assert!(MAX_SCS_SEEDS < SCS_FREELIST_RECORDS);
    const _: () = assert!(MAX_SCS_SEEDS == 126 * SEEDS_PER_ROW);
    const _: () = assert!(
        MAX_WIDE_RENDER_SEEDS % SEEDS_PER_ROW == 0
            && MAX_WIDE_RENDER_SEEDS == 254 * SEEDS_PER_ROW
            && MAX_WIDE_RENDER_SEEDS < SCS_FREELIST_RECORDS
            && (MAX_WIDE_RENDER_SEEDS / SEEDS_PER_ROW) as u64 * ROW_STRIDE <= 0x4000
    );

    /// Maximum Classic render SCS pool seeds for `clusters` GPU clusters: 512 MiB on >=4-cluster
    /// parts (e.g. 40-core G15C), 256 MiB otherwise (stock `Config::wide_render_scs`).
    pub(crate) const fn render_max_seeds(clusters: u32) -> u32 {
        if clusters >= 4 {
            MAX_WIDE_RENDER_SEEDS
        } else {
            MAX_SCS_SEEDS
        }
    }

    /// The freelist records (+0x1c) of a pool of `seeds`: an SCS-capable pool's
    /// [`SCS_FREELIST_RECORDS`], a base pool's [`FREELIST_RECORDS`].
    pub(crate) const fn freelist_records(seeds: u32) -> u32 {
        if seeds > BASE_SEEDS {
            SCS_FREELIST_RECORDS
        } else {
            FREELIST_RECORDS
        }
    }

    /// Bytes of the freelist of a pool of `seeds`, in whole 16 KiB pages.
    pub(crate) const fn freelist_bytes(seeds: u32) -> u64 {
        (freelist_records(seeds) as u64 * RECORD_BYTES).next_multiple_of(0x4000)
    }

    /// Bytes a window needs for a pool of `seeds` and, after it, its freelist.
    pub(crate) const fn window_bytes(seeds: u32) -> u64 {
        seeds as u64 * SEED_BYTES + freelist_bytes(seeds)
    }

    const fn max_window_seeds(window: u64) -> u32 {
        let mut seeds = (window / SEED_BYTES) as u32 / SEEDS_PER_ROW * SEEDS_PER_ROW;
        while seeds != 0 && window_bytes(seeds) > window {
            seeds -= SEEDS_PER_ROW;
        }
        seeds
    }

    /// The u64 words of a pool's valid pool-table rows, eight per row (the managers' +0x48,
    /// stock `pools::row_words`): 128 for the base pool's 16 rows.
    pub(crate) const fn row_words(seeds: u32) -> u32 {
        (seeds / SEEDS_PER_ROW) * (ROW_STRIDE / RECORD_BYTES) as u32
    }

    /// The pages one request of `pages` per core adds to a pool for `active_cores` cores (stock
    /// `rt_scs::extra_pages`): its pages, their 1 MiB large-page inventory and eight tail pages.
    pub(crate) fn extra_pages(active_cores: u32, pages: u16) -> Result<u64> {
        Ok(super::g17p_extra_bytes(active_cores, pages)? / SEED_BYTES)
    }

    fn required_seeds_capped(active_cores: u32, pages: &[u16], max_seeds: u32) -> Result<u32> {
        let mut seeds = u64::from(BASE_SEEDS);
        for &stage in pages {
            seeds = seeds
                .checked_add(extra_pages(active_cores, stage)?)
                .ok_or(EOVERFLOW)?;
        }
        let row = u64::from(SEEDS_PER_ROW);
        let seeds = seeds.checked_add(row - 1).ok_or(EOVERFLOW)? / row * row;
        if seeds > u64::from(max_seeds) {
            return Err(E2BIG);
        }
        u32::try_from(seeds).map_err(|_| E2BIG)
    }

    /// Seeds a pool needs to serve requests of `pages` per stage at once (one dispatch, or a
    /// render's two stages): the base pool and every stage's [`extra_pages`], in whole rows
    /// (stock `required_seeds`). E2BIG beyond [`MAX_SCS_SEEDS`].
    pub(crate) fn required_seeds(active_cores: u32, pages: &[u16]) -> Result<u32> {
        required_seeds_capped(active_cores, pages, MAX_SCS_SEEDS)
    }

    /// Seeds a Classic render pool needs on `clusters` GPU clusters: allows
    /// [`MAX_WIDE_RENDER_SEEDS`] on >=4-cluster parts and keeps [`MAX_SCS_SEEDS`] otherwise.
    pub(crate) fn required_render_seeds(
        active_cores: u32,
        clusters: u32,
        pages: &[u16],
    ) -> Result<u32> {
        required_seeds_capped(active_cores, pages, render_max_seeds(clusters))
    }

    fn pool_seeds_capped(active_cores: u32, pages: [u16; 2], max_seeds: u32) -> Result<u32> {
        let largest = pages[0].max(pages[1]);
        required_seeds_capped(active_cores, &[largest, largest], max_seeds)
            .or_else(|_| required_seeds_capped(active_cores, &pages, max_seeds))
    }

    /// Seeds of the pools made for requests of `pages` per stage: two stages at the larger one
    /// where that fits, else the request itself (stock `pool_seeds`). The pools serve every later
    /// command of the VM and never grow once the hardware may hold them.
    pub(crate) fn pool_seeds(active_cores: u32, pages: [u16; 2]) -> Result<u32> {
        pool_seeds_capped(active_cores, pages, MAX_SCS_SEEDS)
    }

    /// The pool a command with scratch runs on: one of at least `needed` seeds, or, while its VM
    /// has none, a new one of `pool` (stock `ScsSeeds`). Zero is no scratch.
    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    pub(crate) struct Seeds {
        pub(crate) needed: u32,
        pub(crate) pool: u32,
    }

    impl Seeds {
        /// A dispatch with `pages` of scratch per core (stock `check_compute_ray`,
        /// g16/command.rs:1386-1402): E2BIG when no pool holds it.
        pub(crate) fn compute(active_cores: u32, pages: u16) -> Result<Self> {
            if pages == 0 {
                return Ok(Self::default());
            }
            Ok(Self {
                needed: required_seeds(active_cores, &[pages])?,
                pool: pool_seeds(active_cores, [pages, 0])?,
            })
        }

        /// A render whose stages have `pages` of scratch per core, of a queue that reserved
        /// `reserved` (stock `check_render_ray`, g16/command.rs:1360-1384): its stages must fit
        /// the reservation (EINVAL), and its pool is sized for the reservation.
        pub(crate) fn render(
            active_cores: u32,
            clusters: u32,
            pages: [u16; 2],
            reserved: [u16; 2],
        ) -> Result<Self> {
            if pages == [0; 2] {
                return Ok(Self::default());
            }
            let max_seeds = render_max_seeds(clusters);
            let needed = required_seeds_capped(active_cores, &pages, max_seeds)?;
            if needed > required_seeds_capped(active_cores, &reserved, max_seeds)? {
                return Err(EINVAL);
            }
            Ok(Self {
                needed,
                pool: pool_seeds_capped(active_cores, reserved, max_seeds)?,
            })
        }

        /// The pool commands with `self` and `other` both run on, as stock folds a job's
        /// commands (g16/resources.rs:2561-2572).
        pub(crate) fn fold(self, other: Self) -> Self {
            Self {
                needed: self.needed.max(other.needed),
                pool: self.pool.max(other.pool).max(other.needed),
            }
        }
    }
}
