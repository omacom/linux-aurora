// SPDX-License-Identifier: GPL-2.0-only

//! M5 (HAL300) compute and render private-memory planning.
//!
//! A compute or render packet may carry the storage demand of each program it runs
//! (`DRM_AURORA_SUB_RESOURCES`). The kernel folds every program into one demand, sizes the
//! queue's USC private-memory pool from it, and programs the command's resource words from the
//! same plan: a dispatch's resource control and policy, a render's per-stage resource flags and
//! thread-context cap.
//!
//! This is the stock drm/asahi G17 mechanism, ported without changing its arithmetic:
//! `fw/m5/render_demand.rs` (`RenderDemand`, `FragmentStorage::parameters`,
//! `TileStorage::parameters`), `fw/m5/pool_budget.rs` (`RenderBudget::{new, sizes}`,
//! `Sizes::geometry`), `fw/m5/pool.rs` (`PoolGeometry::g17s`) and `render_resources.rs`
//! (`M5Policy::{new, plan_compute, plan}`, `Programs::{parse, validate, demands}`), including
//! every constant, with the mesh and object stages of `Programs::parse_v2` and
//! `RenderDemand::include_mesh`, and a dispatch's ray-query scratch
//! (`RenderBudget::compute_scs_requirements`, `M5Policy::plan_compute_scs`). Render-stage
//! scratch stays out: Mesa never asks for it, and drm/aurora refuses it.

use kernel::prelude::*;
use kernel::uapi;

use crate::chip::M5Board;

/// Resident kicks of a render queue's pool: tiling and fragment work of the realtime class
/// (0), and of every other class (stock `M5Policy::new` and `plan`).
const RENDER_ACTIVE_KICKS: [u32; 2] = [3, 4];

/// Configured G17S context storage per enabled core (stock `M5Policy::new` `CONTEXT_FLOOR`).
const CONTEXT_FLOOR: u32 = 96;
/// Resident warps per core and shared-memory budget per core: device policy, not API
/// limits (stock `M5Policy::plan_compute_scs` passes `96, 114688` to `include_compute`).
const RESIDENT_WARPS: u32 = 96;
const SHARED_BUDGET: u32 = 114688;
/// Resource-control word of a dispatch without a plan (stock `queue/compute.rs`
/// `plan.map_or(0x54b, ..)`): one primary unit, equal to the plan of an empty program.
pub(crate) const DEFAULT_RESOURCE_CONTROL: u64 = 0x54b;
/// Low half of the first resource-policy write; the plan's pressure fills bits 32.. (stock
/// `queue/compute.rs` `u64::from(p.pressure) << 32 | 0x0040_0020`).
const RESOURCE_POLICY_LOW: u64 = 0x0040_0020;
/// Resource-policy word of a dispatch without a plan on M5 HAL300 (`plan.map_or(0xf5_0040_0020)`).
pub(crate) const DEFAULT_RESOURCE_POLICY: u64 = 0xf5_0040_0020;
/// Resource-policy word of a dispatch without a plan on G17P silicon (`0x60_0040_0020`).
pub(crate) const G17P_DEFAULT_RESOURCE_POLICY: u64 = 0x60_0040_0020;
/// Resource-control word of a dispatch without a plan on single-cluster common26 (`j813_forms`).
pub(crate) const J813_DEFAULT_RESOURCE_CONTROL: u64 = 0x0104_054b;
/// Blocks of a compute pool built without a plan, on every board: stock `compute_m5`'s
/// `PoolGeometry::g17s(8)`, eight 4 MiB blocks on the M5 Pro and eight 8 MiB blocks on the
/// M5 Max. A planned pool grows to what its dispatches need.
pub(crate) const DEFAULT_POOL_BLOCKS: usize = 8;
/// Largest private-memory directory the ring addressing allows, in 4 KiB pages (stock
/// `pool.rs` `RING_MAX_PAGES`).
pub(crate) const RING_MAX_PAGES: u64 = 0x3ff800;
/// GPU page of the directory and block-list allocations (stock `pool.rs` `GPU_PAGE`).
const GPU_PAGE: usize = 0x4000;
const _: () = {
    assert!(crate::chip::M5_J714.block_bytes().is_power_of_two());
    assert!(crate::chip::M5_J716C.block_bytes().is_power_of_two());
    assert!(crate::chip::M5_J775D.block_bytes().is_power_of_two());
    assert!(crate::chip::M5_J813.block_bytes().is_power_of_two());
    assert!(crate::chip::M5_J704.block_bytes().is_power_of_two());
    assert!(core::mem::size_of::<uapi::drm_aurora_compute_program>() == 32);
    assert!(core::mem::size_of::<uapi::drm_aurora_render_program>() == 40);
};

fn add(a: u64, b: u64) -> Result<u64> {
    a.checked_add(b).ok_or(EINVAL)
}
fn mul(a: u64, b: u64) -> Result<u64> {
    a.checked_mul(b).ok_or(EINVAL)
}
fn count(value: u64) -> Result<u32> {
    value.try_into().map_err(|_| EINVAL)
}
fn pages(value: u64, size: u64) -> Result<u64> {
    Ok(add(value, size - 1)? / size)
}

/// Storage and execution width of one linked compute dispatch (stock `ComputeStorage`).
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub(crate) struct ComputeStorage {
    pub(crate) primary_bytes: u32,
    pub(crate) secondary_bytes: u32,
    pub(crate) linked_bytes: u32,
    pub(crate) minimum_primary_bytes: u32,
    pub(crate) threadgroup_bytes: u32,
    pub(crate) threads: u32,
}

impl ComputeStorage {
    /// Validate one UAPI entry: reserved words are zero and a dispatch has threads (stock
    /// `ComputePrograms::parse`).
    pub(crate) fn from_uapi(entry: &uapi::drm_aurora_compute_program) -> Result<Self> {
        if entry.flags != 0 || entry.pad != 0 || entry.threads == 0 {
            return Err(EINVAL);
        }
        Ok(Self {
            primary_bytes: entry.primary_bytes,
            secondary_bytes: entry.secondary_bytes,
            linked_bytes: entry.linked_bytes,
            minimum_primary_bytes: entry.minimum_primary_bytes,
            threadgroup_bytes: entry.threadgroup_bytes,
            threads: entry.threads,
        })
    }
}

/// Storage of one linked fragment (or vertex) program (stock `FragmentStorage`; a vertex
/// program, stock's `VertexStorage`, has no auxiliary entries).
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub(crate) struct FragmentStorage {
    pub(crate) primary_bytes: u32,
    pub(crate) secondary_bytes: u32,
    pub(crate) linked_bytes: u32,
    pub(crate) minimum_primary_bytes: u32,
    pub(crate) auxiliary_count: u32,
}

/// What a fragment program adds to a demand (stock `FragmentParams`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct FragmentParams {
    pressure: u32,
    page_units: u32,
    large_units: u32,
    auxiliary_units: u32,
    primary_large: u32,
    secondary_large: u32,
}

impl FragmentStorage {
    /// Stock `FragmentStorage::parameters`.
    fn parameters(self) -> Result<FragmentParams> {
        let primary = mul(
            add(u64::from(self.primary_bytes), u64::from(self.linked_bytes))?
                .max(u64::from(self.minimum_primary_bytes)),
            32,
        )?;
        let primary = add(primary, 0x4380)?;
        let secondary = mul(u64::from(self.secondary_bytes), 32)?;
        let primary_large = pages(primary, 0x10000)?;
        let secondary_large = pages(secondary, 0x10000)?;
        let small = add(pages(primary, 0x1000)?, pages(secondary, 0x1000)?)?;
        let large = add(primary_large, secondary_large)?;
        let auxiliary = mul(u64::from(self.auxiliary_count), 128)?;
        let (auxiliary, reserved) = if auxiliary == 0 {
            (0, 0)
        } else {
            (auxiliary | 64, auxiliary.max(0x4000) | 64)
        };
        let pressure = add(
            add(mul(small, 96)?, mul(large, 10)?)?,
            add(
                mul(pages(auxiliary, 0x1000)?, 64)?,
                mul(pages(auxiliary, 0x10000)?, 5)?,
            )?,
        )?;
        Ok(FragmentParams {
            pressure: count(pressure)?,
            page_units: count(add(small, large)?)?,
            large_units: count(large)?,
            auxiliary_units: count(add(pages(reserved, 0x1000)?, pages(reserved, 0x10000)?)?)?,
            primary_large: count(primary_large)?,
            secondary_large: count(secondary_large)?,
        })
    }
}

/// A render's tile storage (stock `TileStorage`).
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub(crate) struct TileStorage {
    pub(crate) threadgroup_bytes: u32,
    pub(crate) imageblock_bytes: u32,
    pub(crate) multisample_bytes: u32,
}

/// What tile storage adds to a demand (stock `TileParams`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct TileParams {
    pressure: u32,
    page_units: u32,
    large_units: u32,
    threadgroup_large: u32,
    imageblock_large: u32,
    multisample_large: u32,
}

impl TileStorage {
    /// Stock `TileStorage::parameters(false)`, the factor render plans take.
    fn parameters(self) -> Result<TileParams> {
        let imageblock = u64::from(self.imageblock_bytes);
        let sizes = [
            u64::from(self.threadgroup_bytes),
            if imageblock == 0 {
                0
            } else {
                add(imageblock, 64)?
            },
            u64::from(self.multisample_bytes),
        ];
        let large = [
            pages(sizes[0], 0x10000)?,
            pages(sizes[1], 0x10000)?,
            pages(sizes[2], 0x10000)?,
        ];
        let small = add(
            add(pages(sizes[0], 0x1000)?, pages(sizes[1], 0x1000)?)?,
            pages(sizes[2], 0x1000)?,
        )?;
        let total_large = add(add(large[0], large[1])?, large[2])?;
        const FACTOR: u64 = 6;
        Ok(TileParams {
            pressure: count(add(mul(small, FACTOR)?, mul(total_large, FACTOR.min(8))?)?)?,
            page_units: count(add(small, total_large)?)?,
            large_units: count(total_large)?,
            threadgroup_large: count(large[0])?,
            imageblock_large: count(large[1])?,
            multisample_large: count(large[2])?,
        })
    }
}

/// One linked render program of a render packet's `DRM_AURORA_SUB_RESOURCES`, validated (stock
/// `Programs::validate`): a vertex program (stage 0) has only its primary and secondary storage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum RenderProgram {
    Vertex(FragmentStorage),
    Fragment(FragmentStorage, TileStorage),
    /// A mesh or object stage of a version-2 list: compute-like storage, planned on the tiling
    /// engine (stock `Programs::demands`, `include_mesh`).
    Mesh(ComputeStorage),
}

impl RenderProgram {
    pub(crate) fn from_uapi(entry: &uapi::drm_aurora_render_program) -> Result<Self> {
        let storage = FragmentStorage {
            primary_bytes: entry.primary_bytes,
            secondary_bytes: entry.secondary_bytes,
            linked_bytes: entry.linked_bytes,
            minimum_primary_bytes: entry.minimum_primary_bytes,
            auxiliary_count: entry.auxiliary_count,
        };
        let tile = TileStorage {
            threadgroup_bytes: entry.threadgroup_bytes,
            imageblock_bytes: entry.imageblock_bytes,
            multisample_bytes: entry.multisample_bytes,
        };
        match (entry.stage, entry.flags) {
            (0, 0) if storage.auxiliary_count == 0 && tile == TileStorage::default() => {
                Ok(Self::Vertex(storage))
            }
            (1, 0) => Ok(Self::Fragment(storage, tile)),
            _ => Err(EINVAL),
        }
    }

    /// One entry of a version-2 list, validated as stock `Programs::parse_v2`
    /// (g17/render_resources.rs:157-168), with its mesh class: an ordinary program is a version-1
    /// entry without threads; a mesh or object stage (never both) is a vertex-stage entry with
    /// threads, which may have threadgroup storage but no auxiliary entries, imageblock or
    /// multisample storage; TASK goes only with OBJECT.
    pub(crate) fn from_uapi_v2(entry: &uapi::drm_aurora_render_program_v2) -> Result<(Self, u8)> {
        const MESH: u32 = uapi::drm_aurora_render_program_flags_DRM_AURORA_RENDER_PROGRAM_MESH;
        const OBJECT: u32 = uapi::drm_aurora_render_program_flags_DRM_AURORA_RENDER_PROGRAM_OBJECT;
        const TASK: u32 = uapi::drm_aurora_render_program_flags_DRM_AURORA_RENDER_PROGRAM_TASK;
        let flags = entry.usage_flags;
        let e = &entry.legacy;
        let staged = flags & (MESH | OBJECT) != 0;
        let task = flags & TASK != 0;
        if flags & !(MESH | OBJECT | TASK) != 0
            || flags & (MESH | OBJECT) == MESH | OBJECT
            || (task && flags & OBJECT == 0)
            || e.flags != 0
            || e.stage > 1
            || (staged
                && (e.stage != 0
                    || entry.threads == 0
                    || e.auxiliary_count != 0
                    || e.imageblock_bytes != 0
                    || e.multisample_bytes != 0))
            || (!staged && entry.threads != 0)
        {
            return Err(EINVAL);
        }
        if !staged {
            return Ok((Self::from_uapi(e)?, MESH_CLASS_NONE));
        }
        let storage = ComputeStorage {
            primary_bytes: e.primary_bytes,
            secondary_bytes: e.secondary_bytes,
            linked_bytes: e.linked_bytes,
            minimum_primary_bytes: e.minimum_primary_bytes,
            threadgroup_bytes: e.threadgroup_bytes,
            threads: entry.threads,
        };
        let class = if task {
            MESH_CLASS_TASK
        } else {
            MESH_CLASS_MESH
        };
        Ok((Self::Mesh(storage), class))
    }
}

/// The per-stage words of a planned render (stock `StagePlan`): the resource flags and the
/// thread-context cap (`ptc_max`) of its tiling (0) and fragment (1) programs.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub(crate) struct StagePlan {
    pub(crate) resource_flags: u64,
    pub(crate) ptc_max: u32,
}

/// The stage words of a render without a plan: stock's M5 render controls (resource flags
/// 0x4054b tiling and 0x104054b fragment, thread-context cap 96; stock
/// `m5_render_submission.rs:240-260` `controls`).
pub(crate) const RENDER_DEFAULT_STAGES: [StagePlan; 2] = [
    StagePlan {
        resource_flags: 0x4_054b,
        ptc_max: 96,
    },
    StagePlan {
        resource_flags: 0x104_054b,
        ptc_max: 96,
    },
];

/// The plan of one render packet: the pool it needs, and each stage's words (stock `Plan` of
/// `M5Policy::plan`). Plain integers, so a zeroed `DecodedCmd` stays valid.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub(crate) struct RenderPlan {
    pub(crate) minimum_bytes: u64,
    pub(crate) ideal_bytes: u64,
    pub(crate) stages: [StagePlan; 2],
    /// The render's mesh class (stock `Programs::mesh_class`): [`MESH_CLASS_NONE`],
    /// [`MESH_CLASS_MESH`] or [`MESH_CLASS_TASK`].
    pub(crate) mesh_class: u8,
}

/// A render without a mesh stage.
pub(crate) const MESH_CLASS_NONE: u8 = 0;
/// A render with a mesh stage, its object stage (if any) the mesh-only passthrough.
pub(crate) const MESH_CLASS_MESH: u8 = 1;
/// A render whose object stage is an API task stage feeding its mesh stage.
pub(crate) const MESH_CLASS_TASK: u8 = 2;

/// One submission's maximum pressure across its linked programs (stock `RenderDemand`).
/// Different programs may maximize different dimensions.
#[derive(Clone, Copy, Default)]
pub(crate) struct RenderDemand {
    counts: [u32; 5],
    minimum_pages: u32,
    ideal_pages: u32,
    pressure: u32,
    clusters: u64,
    maximum: u64,
    total: u64,
    floor: u64,
    /// The tiling engine's core topology, which vertex work runs with: at most twice the
    /// nominal cores per cluster.
    limited_maximum: u64,
    limited_total: u64,
    included: bool,
}

impl RenderDemand {
    fn new(core_masks: &[u64], nominal_cores: u32, ptc_floor: u32) -> Result<Self> {
        let clusters = core_masks.len() as u64;
        let maximum = u64::from(core_masks.iter().map(|m| m.count_ones()).max().unwrap_or(0));
        let total = core_masks
            .iter()
            .try_fold(0u64, |n, m| add(n, u64::from(m.count_ones())))?;
        if total == 0 || ptc_floor == 0 || u64::from(nominal_cores) < total {
            return Err(EINVAL);
        }
        let limit = mul(u64::from(nominal_cores), 2)? / clusters;
        Ok(Self {
            counts: [0; 5],
            minimum_pages: 0,
            ideal_pages: 0,
            pressure: 0,
            clusters,
            maximum,
            total,
            floor: u64::from(ptc_floor),
            limited_maximum: maximum.min(limit),
            limited_total: total.min(mul(limit, clusters)?),
            included: false,
        })
    }

    /// A fragment program and the render's tile storage (stock `include_fragment`).
    fn include_fragment(&mut self, fragment: FragmentParams, tile: TileParams) -> Result {
        let Self {
            maximum,
            total,
            floor,
            ..
        } = *self;
        let base = add(mul(maximum, add(floor, 11)?)?, 58)?;
        let fragment_small = u64::from(fragment.page_units);
        let tile_small = u64::from(tile.page_units);
        let pressure = add(u64::from(fragment.pressure), u64::from(tile.pressure))?;
        let large = add(
            add(
                u64::from(fragment.large_units),
                u64::from(fragment.auxiliary_units),
            )?,
            u64::from(tile.large_units),
        )?;
        let parts = [
            fragment.primary_large,
            fragment.secondary_large,
            tile.threadgroup_large,
            tile.imageblock_large,
            tile.multisample_large,
        ];
        let tails = parts[..4]
            .iter()
            .try_fold(0u64, |n, &v| add(n, u64::from(v)))?;
        let fixed = add(add(base, u64::from(tile.multisample_large))?, tails)?;
        let ideal = add(
            fixed,
            add(mul(pressure.saturating_sub(floor), maximum)?, 64)?,
        )?;
        let spread = add(fragment_small, tile_small)?.saturating_sub(floor);
        let minimum = add(
            fixed,
            add(
                add(mul(add(spread, tile_small)?, maximum)?, mul(large, total)?)?,
                64,
            )?,
        )?;
        self.merge(parts, minimum, ideal, pressure)
    }

    /// Vertex work has no imageblock and uses the tiling execution limits (stock
    /// `include_vertex`).
    fn include_vertex(&mut self, storage: FragmentStorage) -> Result {
        let params = FragmentStorage {
            auxiliary_count: 0,
            ..storage
        }
        .parameters()?;
        let Self {
            floor,
            limited_maximum: maximum,
            limited_total: total,
            ..
        } = *self;
        let large = u64::from(params.large_units);
        let base = add(add(add(mul(maximum, add(floor, 11)?)?, 58)?, large)?, 64)?;
        let minimum = add(
            base,
            add(
                mul(u64::from(params.page_units).saturating_sub(floor), maximum)?,
                mul(large, total)?,
            )?,
        )?;
        let ideal = add(
            base,
            mul(u64::from(params.pressure).saturating_sub(floor), maximum)?,
        )?;
        self.merge(
            [params.primary_large, params.secondary_large, 0, 0, 0],
            minimum,
            ideal,
            u64::from(params.pressure),
        )
    }

    /// Mesh and object stages run on the tiling engine: compute's occupancy arithmetic with the
    /// tiling-limited core topology, never compute's full enabled core count (stock
    /// `include_mesh`, which `Programs::demands` gives stock's 96 resident warps and 114688 shared
    /// bytes, as `include_compute` here takes them).
    fn include_mesh(&mut self, storage: ComputeStorage) -> Result {
        let (maximum, total) = (self.maximum, self.total);
        self.maximum = self.limited_maximum;
        self.total = self.limited_total;
        let result = self.include_compute(storage);
        self.maximum = maximum;
        self.total = total;
        result
    }

    /// Compute storage is evaluated per dispatch before merging component maxima.
    pub(crate) fn include_compute(&mut self, storage: ComputeStorage) -> Result {
        if storage.threads == 0 {
            return Err(EINVAL);
        }
        let frame = mul(
            add(
                u64::from(storage.primary_bytes),
                u64::from(storage.linked_bytes),
            )?
            .max(u64::from(storage.minimum_primary_bytes)),
            32,
        )?;
        let frame = add(frame, 0x4380)?;
        let secondary = mul(u64::from(storage.secondary_bytes), 32)?;
        let primary_large = pages(frame, 0x10000)?;
        let secondary_large = pages(secondary, 0x10000)?;
        let small = add(pages(frame, 0x1000)?, pages(secondary, 0x1000)?)?;
        let large = add(primary_large, secondary_large)?;
        let shared = u64::from(storage.threadgroup_bytes);
        let shared_small = pages(shared, 0x1000)?;
        let shared_large = pages(shared, 0x10000)?;
        let warps = pages(u64::from(storage.threads), 32)?;
        let mut groups = u64::from(RESIDENT_WARPS) / warps;
        if shared != 0 {
            let aligned_shared = mul(pages(shared, 64)?, 64)?;
            groups = groups.min(u64::from(SHARED_BUDGET) / aligned_shared);
        }
        if groups == 0 {
            return Err(EINVAL);
        }
        let pressure = add(
            add(
                mul(mul(groups, warps)?.min(96), small)?,
                mul(mul(groups, warps)?.min(10), large)?,
            )?,
            add(
                mul(groups, shared_small)?,
                mul(groups.min(8), shared_large)?,
            )?,
        )?;
        let Self {
            maximum,
            total,
            floor,
            ..
        } = *self;
        let group_large = mul(warps.min(10), large)?;
        let tile = add(shared_small, shared_large)?;
        let transient = add(add(mul(warps, small)?, group_large)?, tile)?;
        let transient = add(transient.saturating_sub(floor), tile)?;
        let base = add(mul(maximum, add(floor, 11)?)?, 58)?;
        let tail = add(add(large, shared_large)?, 64)?;
        let minimum = add(
            add(add(base, tail)?, mul(transient, maximum)?)?,
            mul(add(shared_large, group_large)?, total)?,
        )?;
        let ideal = add(
            add(base, tail)?,
            mul(pressure.saturating_sub(floor), maximum)?,
        )?;
        self.merge(
            [
                count(primary_large)?,
                count(secondary_large)?,
                count(shared_large)?,
                0,
                0,
            ],
            minimum,
            ideal,
            pressure,
        )
    }

    fn merge(&mut self, parts: [u32; 5], minimum: u64, ideal: u64, pressure: u64) -> Result {
        let clusters = self.clusters;
        // Stored page counts are signed before conversion to byte counts. Reject an
        // unrepresentable request instead of wrapping into a small pool.
        let round = |value| -> Result<u32> {
            let value = add(mul(value, clusters)?, 7)? & !7;
            if value > i32::MAX as u64 {
                return Err(EINVAL);
            }
            count(value)
        };
        let mut next = *self;
        next.minimum_pages = next.minimum_pages.max(round(minimum)?);
        next.ideal_pages = next.ideal_pages.max(round(ideal)?);
        next.pressure = next.pressure.max(count(pressure)?);
        for (out, value) in next.counts.iter_mut().zip(parts) {
            *out = (*out).max(value);
        }
        next.resource_flags()?;
        next.included = true;
        *self = next;
        Ok(())
    }

    fn resource_flags(&self) -> Result<u64> {
        let [primary, secondary, shared, imageblock, multisample] = self.counts;
        if primary > 0xff
            || secondary > 0xf
            || shared > 3
            || imageblock > 0xff
            || multisample > 0xff
        {
            return Err(EINVAL);
        }
        Ok(0x14b
            | (u64::from(primary) << 10)
            | (u64::from(secondary) << 18)
            | (u64::from(shared) << 22)
            | (u64::from(imageblock) << 24)
            | (u64::from(multisample) << 32))
    }

    fn requirements(&self) -> Result<Requirements> {
        if !self.included {
            return Err(EINVAL);
        }
        let counts = self
            .counts
            .iter()
            .try_fold(0u64, |n, &v| add(n, u64::from(v)))?;
        let render_target = mul(
            add(add(mul(self.maximum, 11)?, counts)?, 10)?,
            self.clusters,
        )?;
        Ok(Requirements {
            minimum_bytes: u64::from(self.minimum_pages) << 12,
            ideal_bytes: u64::from(self.ideal_pages) << 12,
            render_target_pages: count(render_target)?,
            has_spill: false,
        })
    }
}

/// Stock `Requirements` of a request without self reservation: with SCS scratch, its spill
/// state (`has_spill`).
#[derive(Clone, Copy)]
struct Requirements {
    minimum_bytes: u64,
    ideal_bytes: u64,
    render_target_pages: u32,
    has_spill: bool,
}

/// Shared-pool private-memory budget (stock `RenderBudget`): counts describe hardware and
/// simultaneous work; byte requirements come from the submitted programs.
#[derive(Clone, Copy)]
struct Budget {
    active_cores: u32,
    constant_pages: u32,
    active_kicks: u32,
    /// The board's block size, which pools are sized in.
    block: u64,
}

impl Budget {
    fn new(board: &M5Board, core_masks: &[u64], ptc_floor: u32, active_kicks: u32) -> Result<Self> {
        let mut active_cores = 0u32;
        let mut cluster_cores = 0u32;
        for mask in core_masks {
            let n = mask.count_ones();
            active_cores = active_cores.checked_add(n).ok_or(EINVAL)?;
            cluster_cores = cluster_cores.max(n);
        }
        if active_cores == 0 || active_kicks == 0 || ptc_floor == 0 {
            return Err(EINVAL);
        }
        let constant_pages = cluster_cores
            .checked_mul(ptc_floor)
            .and_then(|n| n.checked_add(32))
            .and_then(|n| n.checked_mul(u32::try_from(core_masks.len()).ok()?))
            .ok_or(EINVAL)?;
        Ok(Self {
            active_cores,
            constant_pages,
            active_kicks,
            block: board.block_bytes() as u64,
        })
    }

    /// Compute SCS storage is private to each enabled USC: the dispatch's pages, their 1 MiB
    /// inventory and its auxiliary allocation, at least the eight-page tail, per enabled core;
    /// it brings spill state (stock `RenderBudget::compute_scs_requirements`,
    /// g17/fw/m5/pool_budget.rs:75-94).
    fn compute_scs_requirements(
        &self,
        mut request: Requirements,
        pages: u16,
        auxiliary_pages: u32,
    ) -> Result<Requirements> {
        if pages != 0 {
            let small = u64::from(pages);
            let per_core = add(
                add(small, small.div_ceil(256))?,
                u64::from(auxiliary_pages.max(8)),
            )?;
            let bytes = mul(mul(per_core, u64::from(self.active_cores))?, 4096)?;
            request.minimum_bytes = add(request.minimum_bytes, bytes)?;
            request.ideal_bytes = add(request.ideal_bytes, bytes)?;
            request.has_spill = true;
        }
        Ok(request)
    }

    /// Stock `RenderBudget::sizes` with `History::default()`: nothing is retained between
    /// plans, so live demand alone sizes the pool.
    fn sizes(&self, request: Requirements) -> Result<(u64, u64)> {
        let reserved = u64::from(request.render_target_pages) << 12;
        if request.minimum_bytes < reserved || request.ideal_bytes < reserved {
            return Err(EINVAL);
        }
        // Every enabled USC has execution-state storage. Programs with spill state add twelve
        // pages (stock g17/fw/m5/pool_budget.rs:120-125).
        let execution = mul(
            u64::from(self.active_cores),
            if request.has_spill {
                76 << 12
            } else {
                64 << 12
            },
        )?;
        let constant = mul(
            u64::from(self.constant_pages),
            u64::from(self.active_kicks - 1) << 12,
        )?;
        let per_kick = mul(reserved, u64::from(self.active_kicks))?;
        let size = |base: u64| -> Result<u64> {
            let base = add(base, execution)?.checked_sub(reserved).ok_or(EINVAL)?;
            add(add(base, constant)?, per_kick)
        };
        let ideal = aligned(size(request.ideal_bytes)?, self.block)?;
        let minimum = aligned(size(request.minimum_bytes)?.min(ideal), self.block)?;
        if minimum == 0 || minimum > ideal {
            return Err(EINVAL);
        }
        Ok((minimum, ideal))
    }
}

fn aligned(bytes: u64, block: u64) -> Result<u64> {
    Ok(add(bytes, block - 1)? & !(block - 1))
}

fn round_page(bytes: usize) -> Result<usize> {
    bytes
        .checked_add(GPU_PAGE - 1)
        .map(|n| n & !(GPU_PAGE - 1))
        .ok_or(EINVAL)
}

/// G17S block-pool geometry (stock `PoolGeometry` with `g17s_render_blocks`): the full
/// address inventory is reserved in the directory, only `blocks` are allocated.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub(crate) struct PoolGeometry {
    pub(crate) blocks: usize,
    /// The board's block size (stock `render_block_bytes()`).
    pub(crate) block_bytes: usize,
    pub(crate) directory_entries: u32,
    pub(crate) pages: u32,
    pub(crate) directory_bytes: usize,
    pub(crate) freelist_bytes: usize,
}

impl PoolGeometry {
    /// `blocks` of `board`'s blocks over its inventory (stock `PoolGeometry::g17s` with the
    /// board's `render_pool`).
    pub(crate) fn g17s(board: &M5Board, blocks: usize) -> Result<Self> {
        let directory_entries = board.dir_entries();
        let block_bytes = board.block_bytes();
        let pages = blocks
            .checked_mul(block_bytes / 0x1000)
            .and_then(|n| u32::try_from(n).ok())
            .ok_or(EINVAL)?;
        if blocks == 0 || pages > directory_entries {
            return Err(EINVAL);
        }
        let directory_bytes =
            round_page((directory_entries as usize).checked_mul(8).ok_or(EINVAL)?)?;
        let stride = if board.j813_forms { 0x40 } else { 8 };
        let freelist_bytes = round_page(blocks.checked_mul(stride).ok_or(EINVAL)?)?;
        if freelist_bytes >> 12 >= 1 << 20 {
            return Err(EINVAL);
        }
        Ok(Self {
            blocks,
            block_bytes,
            directory_entries,
            pages,
            directory_bytes,
            freelist_bytes,
        })
    }

    /// Bytes of one backing holding the directory, the block list and every block.
    pub(crate) fn backing_bytes(&self) -> Result<usize> {
        self.blocks
            .checked_mul(self.block_bytes)
            .and_then(|n| n.checked_add(self.directory_bytes))
            .and_then(|n| n.checked_add(self.freelist_bytes))
            .ok_or(EINVAL)
    }
}

/// The plan of one compute packet. Plain integers, so a zeroed `DecodedCmd` stays valid.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub(crate) struct ComputePlan {
    pub(crate) minimum_bytes: u64,
    pub(crate) ideal_bytes: u64,
    pub(crate) geometry: PoolGeometry,
    pub(crate) resource_flags: u64,
    pub(crate) pressure: u32,
}

impl ComputePlan {
    /// Second resource-control write of the dispatch (`0x0d4a1`).
    pub(crate) fn resource_control(&self) -> u64 {
        self.resource_flags
    }

    /// First resource-policy write of the dispatch (`0x0a599`).
    pub(crate) fn resource_policy(&self) -> u64 {
        (u64::from(self.pressure) << 32) | RESOURCE_POLICY_LOW
    }
}

/// Frozen device topology and queue policy (stock `M5Policy`). No allocation.
#[derive(Clone, Copy)]
pub(crate) struct M5Policy {
    board: &'static M5Board,
    demand: RenderDemand,
    budgets: [Budget; 2],
    /// A render's demand before its programs: one empty vertex and fragment program, as a
    /// whole and per stage (stock `render_demand`, `render_stages`).
    render_demand: RenderDemand,
    render_stages: [RenderDemand; 2],
    render_budgets: [Budget; 2],
}

impl M5Policy {
    /// `core_masks` holds the enabled cores of each physical cluster (from the SGX core-mask
    /// registers); `cores_per_cluster` is the nominal count. Pools are sized in `board`'s blocks.
    pub(crate) fn new(
        board: &'static M5Board,
        core_masks: &[u64],
        cores_per_cluster: u32,
    ) -> Result<Self> {
        let clusters = u32::try_from(core_masks.len()).map_err(|_| EINVAL)?;
        let nominal = cores_per_cluster.checked_mul(clusters).ok_or(EINVAL)?;
        let demand = RenderDemand::new(core_masks, nominal, CONTEXT_FLOOR)?;
        let empty = FragmentStorage::default().parameters()?;
        let no_tile = TileStorage::default().parameters()?;
        let mut render_stages = [demand; 2];
        render_stages[0].include_vertex(FragmentStorage::default())?;
        render_stages[1].include_fragment(empty, no_tile)?;
        let mut render_demand = demand;
        render_demand.include_vertex(FragmentStorage::default())?;
        render_demand.include_fragment(empty, no_tile)?;
        Ok(Self {
            board,
            demand,
            budgets: [
                Budget::new(board, core_masks, CONTEXT_FLOOR, 3)?,
                Budget::new(board, core_masks, CONTEXT_FLOOR, 2)?,
            ],
            render_demand,
            render_stages,
            render_budgets: [
                Budget::new(board, core_masks, CONTEXT_FLOOR, RENDER_ACTIVE_KICKS[0])?,
                Budget::new(board, core_masks, CONTEXT_FLOOR, RENDER_ACTIVE_KICKS[1])?,
            ],
        })
    }

    /// Plan a render of a queue of firmware priority class `priority` that runs `programs`
    /// (stock `M5Policy::plan` and `Programs::demands`): each stage's resource flags, and its
    /// thread-context cap, the stage's pressure over the resident kicks between 96 and 512;
    /// and the pool the whole render needs.
    pub(crate) fn plan_render(
        &self,
        programs: impl Iterator<Item = Result<RenderProgram>>,
        priority: u8,
    ) -> Result<RenderPlan> {
        let (budget, active_kicks) = match priority {
            0 => (&self.render_budgets[0], RENDER_ACTIVE_KICKS[0]),
            1..=3 => (&self.render_budgets[1], RENDER_ACTIVE_KICKS[1]),
            _ => return Err(EINVAL),
        };
        let mut demand = self.render_demand;
        let mut stages = self.render_stages;
        for program in programs {
            match program? {
                RenderProgram::Vertex(storage) => {
                    demand.include_vertex(storage)?;
                    stages[0].include_vertex(storage)?;
                }
                RenderProgram::Fragment(storage, tile) => {
                    let (fragment, tile) = (storage.parameters()?, tile.parameters()?);
                    demand.include_fragment(fragment, tile)?;
                    stages[1].include_fragment(fragment, tile)?;
                }
                RenderProgram::Mesh(storage) => {
                    demand.include_mesh(storage)?;
                    stages[0].include_mesh(storage)?;
                }
            }
        }
        let stage = |d: &RenderDemand| -> Result<StagePlan> {
            Ok(StagePlan {
                resource_flags: d.resource_flags()?,
                ptc_max: (d.pressure / active_kicks).clamp(96, 512),
            })
        };
        let (minimum_bytes, ideal_bytes) = budget.sizes(demand.requirements()?)?;
        Ok(RenderPlan {
            minimum_bytes,
            ideal_bytes,
            stages: [stage(&stages[0])?, stage(&stages[1])?],
            mesh_class: MESH_CLASS_NONE,
        })
    }

    /// Render plan for a HAL200 client whose `DRM_AURORA_SUB_RESOURCES` sub-block may be omitted
    /// (stock `M5Policy::plan_with_pass_floor`): folds the pass's own tilebuffer/MSAA storage into
    /// the default render demand.
    pub(crate) fn plan_render_pass_floor(
        &self,
        pkt: &uapi::drm_aurora_pkt_render,
        priority: u8,
    ) -> Result<RenderPlan> {
        let (budget, active_kicks) = match priority {
            0 => (&self.render_budgets[0], RENDER_ACTIVE_KICKS[0]),
            1..=3 => (&self.render_budgets[1], RENDER_ACTIVE_KICKS[1]),
            _ => return Err(EINVAL),
        };
        let uw = if pkt.utile_width_px == 16 { 16u32 } else { 32u32 };
        let uh = if pkt.utile_height_px == 16 { 16u32 } else { 32u32 };
        let sample_bytes = uw
            .checked_mul(uh)
            .and_then(|t| t.checked_mul(u32::from(pkt.sample_size_bytes)))
            .ok_or(EINVAL)?;
        let samples = u32::from(pkt.samples.max(1));
        let tile = TileStorage {
            threadgroup_bytes: 0,
            imageblock_bytes: sample_bytes.checked_mul(samples).ok_or(EINVAL)?,
            multisample_bytes: match samples {
                2 => sample_bytes / 4,
                4 => sample_bytes,
                8 => sample_bytes.checked_mul(4).ok_or(EINVAL)?,
                _ => 0,
            },
        }
        .parameters()?;
        let empty = FragmentStorage::default().parameters()?;
        let mut demand = self.render_demand;
        let mut stages = self.render_stages;
        demand.include_fragment(empty, tile)?;
        stages[1].include_fragment(empty, tile)?;
        let stage = |d: &RenderDemand| -> Result<StagePlan> {
            Ok(StagePlan {
                resource_flags: d.resource_flags()?,
                ptc_max: (d.pressure / active_kicks).clamp(96, 512),
            })
        };
        let (minimum_bytes, ideal_bytes) = budget.sizes(demand.requirements()?)?;
        Ok(RenderPlan {
            minimum_bytes,
            ideal_bytes,
            stages: [stage(&stages[0])?, stage(&stages[1])?],
            mesh_class: MESH_CLASS_NONE,
        })
    }

    /// The board whose pool geometry and policy this planner implements.
    pub(crate) fn board(&self) -> &'static M5Board {
        self.board
    }

    /// An empty demand to fold a packet's programs into ([`RenderDemand::include`]).
    pub(crate) fn demand(&self) -> RenderDemand {
        self.demand
    }

    /// Plan `demand` for a queue of firmware priority class `priority`, with `pages` of ray-query
    /// scratch per core and an auxiliary allocation of `auxiliary_pages` (none: zero). The UMA
    /// pool class of realtime (class 0) keeps three kicks resident, every other class two (stock
    /// `M5Policy::plan_compute`, `plan_compute_scs`, g17/render_resources.rs:366-401).
    pub(crate) fn plan(
        &self,
        demand: &RenderDemand,
        priority: u8,
        pages: u16,
        auxiliary_pages: u32,
    ) -> Result<ComputePlan> {
        let (budget, active_kicks) = match priority {
            0 => (&self.budgets[0], 3),
            1..=3 => (&self.budgets[1], 2),
            _ => return Err(EINVAL),
        };
        let request =
            budget.compute_scs_requirements(demand.requirements()?, pages, auxiliary_pages)?;
        let (minimum_bytes, ideal_bytes) = budget.sizes(request)?;
        let block = self.board.block_bytes() as u64;
        if ideal_bytes % block != 0 {
            return Err(EINVAL);
        }
        let blocks = usize::try_from(ideal_bytes / block).map_err(|_| EINVAL)?;
        Ok(ComputePlan {
            minimum_bytes,
            ideal_bytes,
            geometry: PoolGeometry::g17s(self.board, blocks)?,
            resource_flags: demand.resource_flags()?,
            pressure: (demand.pressure / active_kicks).clamp(96, 512),
        })
    }
}
