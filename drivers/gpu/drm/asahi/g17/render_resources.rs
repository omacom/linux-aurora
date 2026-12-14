// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Immutable linked-program storage, shared by commands in one submission.

use super::fw::m5::{
    pool::PoolGeometry,
    pool_budget::{History, RenderBudget, Sizes},
    render_demand::{ComputeStorage, FragmentStorage, RenderDemand, TileStorage, VertexStorage},
};
use super::fw::m5::compute::{ScratchRequest, IntersectionTables};
use crate::util::Reader;
use kernel::{prelude::*, uapi};

// SAFETY: The UAPI record contains only fixed-width unsigned integers.
unsafe impl crate::util::AnyBitPattern for uapi::drm_asahi_render_program {}
// SAFETY: The versioned record contains only unsigned integer storage.
unsafe impl crate::util::AnyBitPattern for uapi::drm_asahi_render_program_v2 {}

/// Compact per-program fields retained for M5 pool planning after UAPI validation.
#[derive(Clone, Copy)]
struct ProgramDemandEntry {
    legacy: uapi::drm_asahi_render_program,
    threads: u32,
    usage_flags: u32,
}

impl ProgramDemandEntry {
    const ZERO: Self = Self {
        legacy: uapi::drm_asahi_render_program {
            stage: 0,
            primary_bytes: 0,
            secondary_bytes: 0,
            linked_bytes: 0,
            minimum_primary_bytes: 0,
            auxiliary_count: 0,
            threadgroup_bytes: 0,
            imageblock_bytes: 0,
            multisample_bytes: 0,
            flags: 0,
        },
        threads: 0,
        usage_flags: 0,
    };

    const fn from_legacy(legacy: uapi::drm_asahi_render_program) -> Self {
        Self { legacy, threads: 0, usage_flags: 0 }
    }

    const fn from_v2(entry: &uapi::drm_asahi_render_program_v2) -> Self {
        Self {
            legacy: entry.legacy,
            threads: entry.threads,
            usage_flags: entry.usage_flags,
        }
    }
}

/// Ordinary single-pass render tables (vertex, fragment, background/EOT) stay inline inside
/// `Arc<Programs>` (`kmalloc-256`) without a second `KVVec` allocation per submit.
const RENDER_INLINE_CAP: usize = 4;

enum RenderEntryStorage {
    Inline {
        entries: [ProgramDemandEntry; RENDER_INLINE_CAP],
        len: u8,
    },
    Many(KVVec<ProgramDemandEntry>),
}

impl RenderEntryStorage {
    fn as_slice(&self) -> &[ProgramDemandEntry] {
        match self {
            Self::Inline { entries, len } => &entries[..usize::from(*len)],
            Self::Many(entries) => entries.as_slice(),
        }
    }
}

pub(crate) struct Programs {
    /// As many as userspace sends in one command: inline for up to [`RENDER_INLINE_CAP`]
    /// programs, spilled to an accounted `KVVec` for larger tables.
    entries: RenderEntryStorage,
    /// Per-stage SCS / intersection-table bindings validated during parse (`None` when unused).
    stage_scs: Option<KBox<[StageScratch; 2]>>,
    /// 0 ordinary, 1 hardware mesh, 2 API task (object) -> mesh.
    mesh_class: u8,
}
impl Programs {
    #[inline(never)]
    pub(crate) fn parse(bytes: &[u8]) -> Result<Self> {
        let stride = size_of::<uapi::drm_asahi_render_program>();
        if bytes.is_empty() || bytes.len() % stride != 0 { return Err(EINVAL); }
        let count = bytes.len() / stride;
        let mut reader = Reader::new(bytes);
        if count <= RENDER_INLINE_CAP {
            let mut entries = [ProgramDemandEntry::ZERO; RENDER_INLINE_CAP];
            for slot in entries.iter_mut().take(count) {
                let entry: uapi::drm_asahi_render_program = reader.read()?;
                Self::validate(&entry)?;
                *slot = ProgramDemandEntry::from_legacy(entry);
            }
            return Ok(Self {
                entries: RenderEntryStorage::Inline { entries, len: count as u8 },
                stage_scs: None,
                mesh_class: 0,
            });
        }
        let mut entries = KVVec::with_capacity(count, GFP_KERNEL_ACCOUNT)?;
        for _ in 0..count {
            let entry: uapi::drm_asahi_render_program = reader.read()?;
            Self::validate(&entry)?;
            entries.push(ProgramDemandEntry::from_legacy(entry), GFP_KERNEL_ACCOUNT)?;
        }
        Ok(Self { entries: RenderEntryStorage::Many(entries), stage_scs: None, mesh_class: 0 })
    }

    #[inline(never)]
    pub(crate) fn from_entries(values: &[uapi::drm_asahi_render_program]) -> Result<Self> {
        if values.is_empty() { return Err(EINVAL); }
        if values.len() <= RENDER_INLINE_CAP {
            let mut entries = [ProgramDemandEntry::ZERO; RENDER_INLINE_CAP];
            for (slot, entry) in entries.iter_mut().zip(values.iter()) {
                Self::validate(entry)?;
                *slot = ProgramDemandEntry::from_legacy(*entry);
            }
            return Ok(Self {
                entries: RenderEntryStorage::Inline { entries, len: values.len() as u8 },
                stage_scs: None,
                mesh_class: 0,
            });
        }
        let mut entries = KVVec::with_capacity(values.len(), GFP_KERNEL_ACCOUNT)?;
        for entry in values {
            Self::validate(entry)?;
            entries.push(ProgramDemandEntry::from_legacy(*entry), GFP_KERNEL_ACCOUNT)?;
        }
        Ok(Self { entries: RenderEntryStorage::Many(entries), stage_scs: None, mesh_class: 0 })
    }

    #[inline(never)]
    pub(crate) fn parse_v2(bytes: &[u8]) -> Result<Self> {
        let stride = size_of::<uapi::drm_asahi_render_program_v2>();
        if bytes.is_empty() || bytes.len() % stride != 0 { return Err(EINVAL); }
        let count = bytes.len() / stride;
        let mut inline = [ProgramDemandEntry::ZERO; RENDER_INLINE_CAP];
        let mut many = if count > RENDER_INLINE_CAP {
            Some(KVVec::with_capacity(count, GFP_KERNEL_ACCOUNT)?)
        } else {
            None
        };
        let mut stage_scs = [StageScratch::NONE; 2];
        let mut has_scs = false;
        let mut uses_mesh = false;
        let mut uses_task = false;
        let mut reader = Reader::new(bytes);
        for index in 0..count {
            let entry: uapi::drm_asahi_render_program_v2 = reader.read()?;
            let mesh = entry.usage_flags & (uapi::DRM_ASAHI_RENDER_PROGRAM_MESH
                | uapi::DRM_ASAHI_RENDER_PROGRAM_OBJECT) != 0;
            let task = entry.usage_flags & crate::file::DRM_ASAHI_RENDER_PROGRAM_TASK != 0;
            if entry.reserved != 0 || entry.usage_flags & !0xf != 0
                || entry.usage_flags & 6 == 6 || entry.legacy.flags != 0
                || (task && entry.usage_flags & uapi::DRM_ASAHI_RENDER_PROGRAM_OBJECT == 0)
                || entry.legacy.stage > 1 || (mesh && (entry.legacy.stage != 0
                    || entry.threads == 0 || entry.legacy.auxiliary_count != 0
                    || entry.legacy.imageblock_bytes != 0 || entry.legacy.multisample_bytes != 0))
                || (!mesh && entry.threads != 0) { return Err(EINVAL); }
            if !mesh { Self::validate(&entry.legacy)?; }
            let scratch = ScratchRequest::new(entry.scs_layout)?;
            let intersection = Self::intersection(&entry)?;
            if scratch.enabled() != (entry.usage_flags & uapi::DRM_ASAHI_RENDER_PROGRAM_SCS != 0)
                || scratch.enabled() != intersection.enabled()
                || (!scratch.enabled() && (entry.scs_layout != 0 || entry.auxiliary_allocation != 0)) {
                return Err(EINVAL);
            }
            // A render kick has one SCS layout and one intersection-table binding
            // per engine, even when several linked programs contribute demand.
            if entry.scs_layout != 0 {
                let next = StageScratch {
                    scratch,
                    intersection,
                    auxiliary_allocation: entry.auxiliary_allocation,
                };
                let out = &mut stage_scs[entry.legacy.stage as usize];
                if out.scratch.enabled() && *out != next { return Err(EINVAL); }
                *out = next;
                has_scs = true;
            }
            uses_mesh |= mesh;
            uses_task |= task;
            let compact = ProgramDemandEntry::from_v2(&entry);
            if let Some(entries) = many.as_mut() {
                entries.push(compact, GFP_KERNEL_ACCOUNT)?;
            } else {
                inline[index] = compact;
            }
        }
        let entries = match many {
            Some(entries) => RenderEntryStorage::Many(entries),
            None => RenderEntryStorage::Inline { entries: inline, len: count as u8 },
        };
        let stage_scs = if has_scs {
            Some(KBox::new(stage_scs, GFP_KERNEL_ACCOUNT)?)
        } else {
            None
        };
        let mesh_class = if uses_task { 2 } else if uses_mesh { 1 } else { 0 };
        Ok(Self { entries, stage_scs, mesh_class })
    }

    fn intersection(e: &uapi::drm_asahi_render_program_v2) -> Result<IntersectionTables> {
        IntersectionTables::new(e.intersection_pool, e.intersection_pool_bytes,
            e.intersection_first, e.intersection_count,
            e.intersection_default_program, e.intersection_default_control)
    }

    /// Any linked program runs as a hardware mesh or object (task) stage.
    pub(crate) fn uses_mesh(&self) -> bool {
        self.mesh_class != 0
    }

    /// An API task (object) stage is linked. Only such kicks get the TA mesh
    /// rendering buffer: only the object→mesh TA program binds it, never the
    /// mesh-single, grid or indirect ones.
    pub(crate) fn uses_task(&self) -> bool {
        self.mesh_class == 2
    }

    /// 0 ordinary, 1 hardware mesh (including the mesh-only passthrough object
    /// stage), 2 API task (object) → mesh.
    pub(crate) fn mesh_class(&self) -> u8 {
        self.mesh_class
    }

    pub(crate) fn stage_scs_ref(&self) -> Option<&[StageScratch; 2]> {
        self.stage_scs.as_deref()
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn stage_scs(&self) -> Result<[StageScratch; 2]> {
        Ok(self.stage_scs.as_deref().copied().unwrap_or([StageScratch::NONE; 2]))
    }

    fn validate(entry: &uapi::drm_asahi_render_program) -> Result {
        if entry.stage > 1 || entry.flags != 0
            || (entry.stage == 0 && (entry.auxiliary_count != 0
                || entry.threadgroup_bytes != 0 || entry.imageblock_bytes != 0
                || entry.multisample_bytes != 0)) { return Err(EINVAL); }
        Ok(())
    }

    fn demands(
        &self,
        mut demand: RenderDemand,
        mut stages: [RenderDemand; 2],
    ) -> Result<(RenderDemand, [RenderDemand; 2])> {
        for e in self.entries.as_slice() {
            let entry = &e.legacy;
            if entry.stage == 0 {
                let storage = VertexStorage {
                    primary_bytes: entry.primary_bytes,
                    secondary_bytes: entry.secondary_bytes,
                    linked_bytes: entry.linked_bytes,
                    minimum_primary_bytes: entry.minimum_primary_bytes,
                };
                if e.usage_flags & 6 != 0 {
                    let storage = ComputeStorage {
                        primary_bytes: storage.primary_bytes, secondary_bytes: storage.secondary_bytes,
                        linked_bytes: storage.linked_bytes, minimum_primary_bytes: storage.minimum_primary_bytes,
                        threadgroup_bytes: entry.threadgroup_bytes, threads: e.threads,
                    };
                    demand.include_mesh(storage, 96, 114688).map_err(|_| EINVAL)?;
                    stages[0].include_mesh(storage, 96, 114688).map_err(|_| EINVAL)?;
                } else {
                    demand.include_vertex(storage).map_err(|_| EINVAL)?;
                    stages[0].include_vertex(storage).map_err(|_| EINVAL)?;
                }
            } else {
                let fragment = FragmentStorage {
                    primary_bytes: entry.primary_bytes,
                    secondary_bytes: entry.secondary_bytes,
                    linked_bytes: entry.linked_bytes,
                    minimum_primary_bytes: entry.minimum_primary_bytes,
                    auxiliary_count: entry.auxiliary_count,
                }.parameters().map_err(|_| EINVAL)?;
                let tile = TileStorage {
                    threadgroup_bytes: entry.threadgroup_bytes,
                    imageblock_bytes: entry.imageblock_bytes,
                    multisample_bytes: entry.multisample_bytes,
                }.parameters(false).map_err(|_| EINVAL)?;
                demand.include_fragment(fragment, tile).map_err(|_| EINVAL)?;
                stages[1].include_fragment(fragment, tile).map_err(|_| EINVAL)?;
            }
        }
        Ok((demand, stages))
    }
}

/// Frozen device topology and shared-queue policy. No per-command allocation.
#[derive(Clone, Copy)]
pub(crate) struct M5Policy {
    demand: RenderDemand,
    render_demand: RenderDemand,
    render_stages: [RenderDemand; 2],
    budgets: [RenderBudget; 2],
    compute_budgets: [RenderBudget; 2],
}

#[derive(Clone, Copy)]
pub(crate) struct Plan {
    pub(crate) sizes: Sizes,
    pub(crate) geometry: PoolGeometry,
    pub(crate) resource_flags: u64,
    pub(crate) pressure: u32,
    pub(crate) stages: Option<[StagePlan; 2]>,
}

#[derive(Clone, Copy)]
pub(crate) struct StagePlan {
    pub(crate) resource_flags: u64,
    pub(crate) ptc_max: u32,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) struct StageScratch {
    pub(crate) scratch: ScratchRequest,
    pub(crate) intersection: IntersectionTables,
    pub(crate) auxiliary_allocation: u32,
}
impl StageScratch {
    pub(crate) const NONE: Self = Self { scratch: ScratchRequest::NONE,
        intersection: IntersectionTables::NONE, auxiliary_allocation: 0 };
}

impl M5Policy {
    pub(crate) fn new(id: &crate::regs::G17Id) -> Result<Self> {
        // Configured G17S context storage per enabled core. This is separate
        // from the final per-kick PTC cap selected during command preparation.
        const CONTEXT_FLOOR: u32 = 96;
        let nominal = id.num_cores.checked_mul(id.num_clusters).ok_or(EOVERFLOW)?;
        let demand = RenderDemand::new(&id.core_masks, nominal, CONTEXT_FLOOR)
            .map_err(|_| EINVAL)?;
        let empty = FragmentStorage::default().parameters().map_err(|_| EINVAL)?;
        let no_tile = TileStorage::default().parameters(false).map_err(|_| EINVAL)?;
        let mut render_stages = [demand; 2];
        render_stages[0].include_vertex(VertexStorage::default()).map_err(|_| EINVAL)?;
        render_stages[1].include_fragment(empty, no_tile).map_err(|_| EINVAL)?;
        let mut render_demand = demand;
        render_demand.include_vertex(VertexStorage::default()).map_err(|_| EINVAL)?;
        render_demand.include_fragment(empty, no_tile).map_err(|_| EINVAL)?;
        Ok(Self {
            demand,
            render_demand,
            render_stages,
            compute_budgets: [
                RenderBudget::new(&id.core_masks, CONTEXT_FLOOR, 3).map_err(|_| EINVAL)?,
                RenderBudget::new(&id.core_masks, CONTEXT_FLOOR, 2).map_err(|_| EINVAL)?,
            ],
            budgets: [
                RenderBudget::new(&id.core_masks, CONTEXT_FLOOR, 3).map_err(|_| EINVAL)?,
                RenderBudget::new(&id.core_masks, CONTEXT_FLOOR, 4).map_err(|_| EINVAL)?,
            ],
        })
    }

    pub(crate) fn plan_compute(&self, programs: &ComputePrograms, priority: u8) -> Result<Plan> {
        self.plan_compute_scs(programs, priority, 0, 0)
    }

    pub(crate) fn plan_compute_scs(&self, programs: &ComputePrograms, priority: u8,
        scs_layout: u64, auxiliary_pages: u32) -> Result<Plan> {
        let scratch = super::fw::m5::compute::ScratchRequest::new(scs_layout)?;
        // UMA pool class 1 is realtime; class 2 covers all other
        // public priorities. Its resident-kick count also depends on engine.
        let (budget, active_kicks) = match priority {
            0 => (&self.compute_budgets[0], 3),
            1..=3 => (&self.compute_budgets[1], 2),
            _ => return Err(EINVAL),
        };
        let mut demand = self.demand;
        for entry in programs.entries.as_slice() {
            demand.include_compute(ComputeStorage {
                primary_bytes: entry.primary_bytes,
                secondary_bytes: entry.secondary_bytes,
                linked_bytes: entry.linked_bytes,
                minimum_primary_bytes: entry.minimum_primary_bytes,
                threadgroup_bytes: entry.threadgroup_bytes,
                threads: entry.threads,
            }, 96, 114688).map_err(|_| EINVAL)?;
        }
        let request = budget.compute_scs_requirements(
            demand.requirements().map_err(|_| EINVAL)?, scratch.pages(), auxiliary_pages)
            .map_err(|_| EINVAL)?;
        let sizes = budget.sizes(request, History::default()).map_err(|_| EINVAL)?;
        Ok(Plan {
            geometry: sizes.geometry().map_err(|_| EINVAL)?, sizes,
            resource_flags: demand.resource_flags().map_err(|_| EINVAL)?,
            pressure: (demand.pressure() / active_kicks).clamp(96, 512),
            stages: None,
        })
    }

    pub(crate) fn plan(&self, programs: &Programs, priority: u8) -> Result<Plan> {
        let (demand, stage_demands) = programs.demands(self.render_demand, self.render_stages)?;
        self.plan_from_demands(demand, stage_demands, programs.stage_scs_ref(), priority)
    }

    /// Render plan for a HAL200 client whose render-resource table may be absent or zero-filled:
    /// folds the pass's own tilebuffer/MSAA storage into the default render demand before any
    /// declared program entries.
    pub(crate) fn plan_with_pass_floor(
        &self,
        programs: Option<&Programs>,
        pass: &super::fw::render::RenderPass,
        priority: u8,
    ) -> Result<Plan> {
        let tile_size = u32::from(pass.utile_width) * u32::from(pass.utile_height);
        let sample_bytes = tile_size * u32::from(pass.sample_size);
        let samples = 1u32 << pass.samples_log2;
        let tile = TileStorage {
            threadgroup_bytes: 0,
            imageblock_bytes: sample_bytes * samples,
            multisample_bytes: match samples {
                2 => sample_bytes / 4,
                4 => sample_bytes,
                8 => 4 * sample_bytes,
                _ => 0,
            },
        }
        .parameters(false)
        .map_err(|_| EINVAL)?;
        let empty = FragmentStorage::default().parameters().map_err(|_| EINVAL)?;
        let mut demand = self.render_demand;
        let mut stage_demands = self.render_stages;
        demand.include_fragment(empty, tile).map_err(|_| EINVAL)?;
        stage_demands[1].include_fragment(empty, tile).map_err(|_| EINVAL)?;
        let (demand, stage_demands, stage_scs) = match programs {
            Some(programs) => {
                let (d, s) = programs.demands(demand, stage_demands)?;
                (d, s, programs.stage_scs_ref())
            }
            None => (demand, stage_demands, None),
        };
        self.plan_from_demands(demand, stage_demands, stage_scs, priority)
    }

    fn plan_from_demands(
        &self,
        demand: RenderDemand,
        stage_demands: [RenderDemand; 2],
        stage_scs: Option<&[StageScratch; 2]>,
        priority: u8,
    ) -> Result<Plan> {
        let (budget, active_kicks) = match priority { 0 => (&self.budgets[0], 3), 1..=3 => (&self.budgets[1], 4),
            _ => return Err(EINVAL) };
        let stage = |d: RenderDemand| -> Result<StagePlan> { Ok(StagePlan {
            resource_flags: d.resource_flags().map_err(|_| EINVAL)?,
            ptc_max: (d.pressure() / active_kicks).clamp(96, 512),
        }) };
        let (scs_pages, scs_aux) = match stage_scs {
            Some(scs) => (
                scs[0].scratch.pages().max(scs[1].scratch.pages()),
                scs[0].auxiliary_allocation.max(scs[1].auxiliary_allocation),
            ),
            None => (0, 0),
        };
        let request = budget.render_scs_requirements(
            demand.requirements().map_err(|_| EINVAL)?,
            scs_pages,
            scs_aux).map_err(|_| EINVAL)?;
        let sizes = budget.sizes(request, History::default())
            .map_err(|_| EINVAL)?;
        Ok(Plan {
            geometry: sizes.geometry().map_err(|_| EINVAL)?, sizes,
            resource_flags: demand.resource_flags().map_err(|_| EINVAL)?,
            pressure: demand.pressure(),
            stages: Some([stage(stage_demands[0])?, stage(stage_demands[1])?]),
        })
    }
}

// SAFETY: The record contains only fixed-width unsigned integers.
unsafe impl crate::util::AnyBitPattern for uapi::drm_asahi_compute_program {}

enum ComputeEntryStorage {
    Single(uapi::drm_asahi_compute_program),
    Many(KVVec<uapi::drm_asahi_compute_program>),
}

impl ComputeEntryStorage {
    fn as_slice(&self) -> &[uapi::drm_asahi_compute_program] {
        match self {
            Self::Single(entry) => core::slice::from_ref(entry),
            Self::Many(entries) => entries.as_slice(),
        }
    }
}

pub(crate) struct ComputePrograms {
    /// As many as userspace sends in one command: inline for a single program
    /// (keeping `Arc<ComputePrograms>` in `kmalloc-64` without a second heap
    /// allocation), spilled to an accounted `KVVec` for multi-program tables.
    entries: ComputeEntryStorage,
}
impl ComputePrograms {
    #[inline(never)]
    pub(crate) fn parse(bytes: &[u8]) -> Result<Self> {
        let stride = size_of::<uapi::drm_asahi_compute_program>();
        if bytes.is_empty() || bytes.len() % stride != 0 { return Err(EINVAL); }
        let count = bytes.len() / stride;
        let mut reader = Reader::new(bytes);
        if count == 1 {
            let entry: uapi::drm_asahi_compute_program = reader.read()?;
            if entry.flags != 0 || entry.threads == 0 { return Err(EINVAL); }
            return Ok(Self { entries: ComputeEntryStorage::Single(entry) });
        }
        let mut entries = KVVec::with_capacity(count, GFP_KERNEL_ACCOUNT)?;
        for _ in 0..count {
            let entry: uapi::drm_asahi_compute_program = reader.read()?;
            if entry.flags != 0 || entry.threads == 0 { return Err(EINVAL); }
            entries.push(entry, GFP_KERNEL_ACCOUNT)?;
        }
        Ok(Self { entries: ComputeEntryStorage::Many(entries) })
    }
}

#[kunit_tests(asahi_g17_render_resources)]
mod tests {
    use super::*;

    /// The largest table a command can carry (its header's size is a u16), of zeroed records.
    fn largest(stride: usize) -> KVVec<u8> {
        let mut bytes = KVVec::new();
        bytes
            .extend_with(u16::MAX as usize / stride * stride, 0, GFP_KERNEL)
            .unwrap();
        bytes
    }

    #[test]
    fn the_largest_legacy_render_table_is_widened_whole() {
        let stride = size_of::<uapi::drm_asahi_render_program>();
        let bytes = largest(stride);
        let programs = Programs::parse(&bytes).unwrap();
        assert!(matches!(programs.entries, RenderEntryStorage::Many(_)));
        assert_eq!(programs.entries.as_slice().len(), bytes.len() / stride);
        // Widened to the v2 records: larger than the command that carried them.
        assert!(
            programs.entries.as_slice().len() * size_of::<uapi::drm_asahi_render_program_v2>()
                > u16::MAX as usize
        );
        assert_eq!(Programs::parse(&bytes[..stride + 1]).err(), Some(EINVAL));
        assert_eq!(Programs::parse(&[]).err(), Some(EINVAL));
    }

    #[test]
    fn the_largest_v2_render_table_parses() {
        let stride = size_of::<uapi::drm_asahi_render_program_v2>();
        let bytes = largest(stride);
        let programs = Programs::parse_v2(&bytes).unwrap();
        assert!(matches!(programs.entries, RenderEntryStorage::Many(_)));
        assert_eq!(programs.entries.as_slice().len(), bytes.len() / stride);
        assert_eq!(Programs::parse_v2(&bytes[..stride - 1]).err(), Some(EINVAL));
    }

    #[test]
    fn the_largest_compute_table_parses() {
        let stride = size_of::<uapi::drm_asahi_compute_program>();
        let mut bytes = largest(stride);
        let threads = core::mem::offset_of!(uapi::drm_asahi_compute_program, threads);
        for record in bytes.chunks_exact_mut(stride) {
            record[threads..threads + 4].copy_from_slice(&1u32.to_le_bytes());
        }
        let programs = ComputePrograms::parse(&bytes).unwrap();
        assert_eq!(programs.entries.as_slice().len(), bytes.len() / stride);
        // A program without threads is refused, wherever it is.
        let last = bytes.len() - stride;
        bytes[last + threads..last + threads + 4].copy_from_slice(&0u32.to_le_bytes());
        assert_eq!(ComputePrograms::parse(&bytes).err(), Some(EINVAL));
    }

    #[test]
    fn single_compute_stays_inline_and_render_metadata_tracks_tables() {
        let c_stride = size_of::<uapi::drm_asahi_compute_program>();
        let threads = core::mem::offset_of!(uapi::drm_asahi_compute_program, threads);
        let mut c_bytes = KVVec::new();
        c_bytes.extend_with(c_stride * 3, 0, GFP_KERNEL).unwrap();
        for record in c_bytes.chunks_exact_mut(c_stride) {
            record[threads..threads + 4].copy_from_slice(&64u32.to_le_bytes());
        }
        let c1 = ComputePrograms::parse(&c_bytes[..c_stride]).unwrap();
        assert!(matches!(c1.entries, ComputeEntryStorage::Single(_)));
        assert_eq!(c1.entries.as_slice().len(), 1);
        let c2 = ComputePrograms::parse(&c_bytes[..c_stride * 2]).unwrap();
        assert!(matches!(c2.entries, ComputeEntryStorage::Many(_)));
        assert_eq!(c2.entries.as_slice().len(), 2);
        let c3 = ComputePrograms::parse(&c_bytes).unwrap();
        assert!(matches!(c3.entries, ComputeEntryStorage::Many(_)));
        assert_eq!(c3.entries.as_slice().len(), 3);

        let r_stride = size_of::<uapi::drm_asahi_render_program_v2>();
        let mut r_bytes = KVVec::new();
        r_bytes.extend_with(r_stride * (RENDER_INLINE_CAP + 1), 0, GFP_KERNEL).unwrap();
        let r1 = Programs::parse_v2(&r_bytes[..r_stride]).unwrap();
        assert!(matches!(r1.entries, RenderEntryStorage::Inline { len: 1, .. }));
        assert_eq!(r1.entries.as_slice().len(), 1);
        assert_eq!(r1.mesh_class(), 0);
        assert!(!r1.uses_mesh());
        assert!(!r1.uses_task());
        let r_inline_max = Programs::parse_v2(&r_bytes[..r_stride * RENDER_INLINE_CAP]).unwrap();
        assert!(matches!(
            r_inline_max.entries,
            RenderEntryStorage::Inline { len, .. } if usize::from(len) == RENDER_INLINE_CAP
        ));
        assert_eq!(r_inline_max.entries.as_slice().len(), RENDER_INLINE_CAP);
        let r_spill = Programs::parse_v2(&r_bytes).unwrap();
        assert!(matches!(r_spill.entries, RenderEntryStorage::Many(_)));
        assert_eq!(r_spill.entries.as_slice().len(), RENDER_INLINE_CAP + 1);
        assert!(r_spill.stage_scs().unwrap().iter().all(|s| !s.scratch.enabled()));
        // Legacy parse also stays inline up to RENDER_INLINE_CAP and spills above it.
        let l_stride = size_of::<uapi::drm_asahi_render_program>();
        let mut l_bytes = KVVec::new();
        l_bytes.extend_with(l_stride * (RENDER_INLINE_CAP + 1), 0, GFP_KERNEL).unwrap();
        let l_inline = Programs::parse(&l_bytes[..l_stride * 2]).unwrap();
        assert!(matches!(l_inline.entries, RenderEntryStorage::Inline { len: 2, .. }));
        let l_spill = Programs::parse(&l_bytes).unwrap();
        assert!(matches!(l_spill.entries, RenderEntryStorage::Many(_)));
    }

    #[test]
    fn pass_floor_plans_absent_and_zero_filled_g17p_render_resources() {
        let mut core_masks = KVec::new();
        core_masks.push(0x3f, GFP_KERNEL).unwrap();
        let id = crate::regs::G17Id {
            family: 17,
            variant: 0,
            gpu_rev: crate::hw::GpuRevision::B1,
            num_dies: 1,
            num_clusters: 1,
            num_cores: 6,
            core_masks,
            perf_control: 0,
            perf_map: [0; 2],
        };
        let policy = M5Policy::new(&id).unwrap();
        // SAFETY: RenderPass and its nested fields are plain integers/bools.
        let mut pass: super::super::fw::render::RenderPass = unsafe { core::mem::zeroed() };
        pass.utile_width = 32;
        pass.utile_height = 16;
        pass.sample_size = 24;
        pass.samples_log2 = 2;
        let absent = policy.plan_with_pass_floor(None, &pass, 2).unwrap();
        assert!(absent.stages.is_some());
        let zero = Programs::parse_v2(&[0u8; size_of::<uapi::drm_asahi_render_program_v2>()]).unwrap();
        let zero_plan = policy.plan_with_pass_floor(Some(&zero), &pass, 2).unwrap();
        assert_eq!(absent.resource_flags, zero_plan.resource_flags);
        assert_eq!(absent.pressure, zero_plan.pressure);
    }
}
