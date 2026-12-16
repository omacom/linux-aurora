// SPDX-License-Identifier: GPL-2.0-only OR MIT
//! M5 render admission, target layout and command inputs on the shared submission path.

use kernel::prelude::*;
use crate::g17::fw::m5::{render as cmd, render_registers as regs};
use crate::g17::{buffer::{compact, target}, command::Validated, fw::render::{RenderArgs, RenderPass, RegisterPrograms}};

/// Compressed single-layer MSAA ZLS admission: D32 depth with optional plain
/// stencil, and the compressed Z/S form.
pub(crate) fn depth_msaa_compression_enabled() -> bool {
    crate::module_parameters::m5_depth_msaa_compression.value() == 1
}

pub(crate) fn validate(pass: &RenderPass) -> Result {
    // The hardware carries the sample stride in eight bits. The 64-byte limit
    // belonged to the first qualified profile, not the M5 imageblock.
    let single_sample = pass.samples_log2 == 0
        && matches!((pass.utile_width, pass.utile_height),
                    (32, 32) | (32, 16) | (16, 16))
        && pass.sample_size % 8 == 0
        && u32::from(pass.sample_size) * u32::from(pass.utile_width)
            * u32::from(pass.utile_height) <= 65536
        && (pass.sample_size != 0 || pass.layers == 1);
    // ZLS addresses/actions and page strides are sample-independent.
    // Retain the checked plain layout; compression is not admitted here,
    // except in the layered compressed Z/S form (every enabled Z/S load or
    // store compressed, a compression address per compressed plane, depth
    // and stencil strides as supplied by userspace). The same form in
    // single-layer 2x/4x MSAA depth/stencil passes is admitted only with the
    // opt-in.
    let plain_zls = pass.zls_control == 0
        || (pass.zls_control & 0x154 == 0
            && pass.depth.compression_va == 0 && pass.stencil.compression_va == 0);
    let multisample = (plain_zls || layered_compressed_zls(pass)
        || (depth_msaa_compression_enabled() && (single_layer_compressed_depth_zls(pass)
            || single_layer_compressed_zls(pass))))
        && matches!(pass.samples_log2, 1..=3)
        && matches!((pass.utile_width, pass.utile_height),
                    (32, 32) | (32, 16) | (16, 16))
        && pass.sample_size >= 8 && pass.sample_size % 8 == 0
        && (u32::from(pass.utile_width) * u32::from(pass.utile_height)
            << pass.samples_log2) <= 2048
        && (u32::from(pass.sample_size) * u32::from(pass.utile_width)
            * u32::from(pass.utile_height) << pass.samples_log2) <= 65536;
    if !(single_sample || multisample)
        || (pass.zls_control != 0 && pass.depth.va == 0 && pass.stencil.va == 0) {
        return Err(EOPNOTSUPP);
    }
    Ok(())
}

/// Layered multisample depth/stencil in the compressed Z/S form.
fn layered_compressed_zls(pass: &RenderPass) -> bool {
    pass.layers > 1 && compressed_zls_form(pass)
}

/// Single-layer 2x/4x depth/stencil in the compressed Z/S form, the same form
/// as the layered one, compressed stencil included.
fn single_layer_compressed_zls(pass: &RenderPass) -> bool {
    pass.layers == 1 && matches!(pass.samples_log2, 1 | 2) && compressed_zls_form(pass)
}

/// Multisample depth/stencil in the compressed Z/S form: each enabled load or
/// store of a plane is compressed (ZLS bits: Z load 15 / compress 2, S load 14
/// / compress 4, Z store 19 / compress 6, S store 18 / compress 8; the depth
/// format bits 25:26 are allowed), a plane
/// with any compression has a compression address, and no other ZLS bits.
fn compressed_zls_form(pass: &RenderPass) -> bool {
    const Z_LOAD: u64 = 1 << 15;
    const S_LOAD: u64 = 1 << 14;
    const Z_STORE: u64 = 1 << 19;
    const S_STORE: u64 = 1 << 18;
    const Z_LOAD_COMPRESS: u64 = 1 << 2;
    const S_LOAD_COMPRESS: u64 = 1 << 4;
    const Z_STORE_COMPRESS: u64 = 1 << 6;
    const S_STORE_COMPRESS: u64 = 1 << 8;
    /// Depth format (bits 25:26) is a property of the plane, not of layering.
    const Z_FORMAT: u64 = 3 << 25;
    const KNOWN: u64 = Z_LOAD | S_LOAD | Z_STORE | S_STORE | Z_LOAD_COMPRESS | S_LOAD_COMPRESS
        | Z_STORE_COMPRESS | S_STORE_COMPRESS | Z_FORMAT;
    let control = pass.zls_control;
    let z_compressed = control & (Z_LOAD_COMPRESS | Z_STORE_COMPRESS) != 0;
    let s_compressed = control & (S_LOAD_COMPRESS | S_STORE_COMPRESS) != 0;
    control != 0
        && control & !KNOWN == 0
        && (control & Z_LOAD == 0 || control & Z_LOAD_COMPRESS != 0)
        && (control & S_LOAD == 0 || control & S_LOAD_COMPRESS != 0)
        && (control & Z_STORE == 0 || control & Z_STORE_COMPRESS != 0)
        && (control & S_STORE == 0 || control & S_STORE_COMPRESS != 0)
        && (!z_compressed || (pass.depth.va != 0 && pass.depth.compression_va != 0))
        && (!s_compressed || (pass.stencil.va != 0 && pass.stencil.compression_va != 0))
        && (z_compressed || pass.depth.compression_va == 0)
        && (s_compressed || pass.stencil.compression_va == 0)
}

/// Single-layer D32 depth compression, with optional plain S8.
/// The compressed Z/S form is checked separately. Both depth compression bits
/// are required because partial rendering forces depth load and store even
/// when one of those operations is disabled in the final render pass.
fn single_layer_compressed_depth_zls(pass: &RenderPass) -> bool {
    const Z_LOAD: u64 = 1 << 15;
    const S_LOAD: u64 = 1 << 14;
    const Z_STORE: u64 = 1 << 19;
    const S_STORE: u64 = 1 << 18;
    const Z_COMPRESS: u64 = (1 << 2) | (1 << 6);
    const KNOWN: u64 = Z_LOAD | S_LOAD | Z_STORE | S_STORE | Z_COMPRESS;
    pass.layers == 1
        && matches!(pass.samples_log2, 1 | 2)
        && pass.zls_control & !KNOWN == 0
        && pass.zls_control & Z_COMPRESS == Z_COMPRESS
        && pass.depth.va != 0 && pass.depth.compression_va != 0
        && pass.stencil.compression_va == 0
        && (pass.zls_control & (S_LOAD | S_STORE) == 0 || pass.stencil.va != 0)
}

fn total_ram_bytes() -> Result<u64> {
    use core::sync::atomic::{AtomicU64, Ordering};
    static TOTAL_RAM_BYTES: AtomicU64 = AtomicU64::new(0);
    let cached = TOTAL_RAM_BYTES.load(Ordering::Relaxed);
    if cached != 0 {
        return Ok(cached);
    }
    let mut info = core::mem::MaybeUninit::<kernel::bindings::sysinfo>::zeroed();
    // SAFETY: The complete sysinfo is initialized and writable.
    unsafe { kernel::bindings::si_meminfo(info.as_mut_ptr()); }
    // SAFETY: The object was initialized before si_meminfo filled it.
    let info = unsafe { info.assume_init() };
    let ram = (info.totalram as u64).checked_mul(u64::from(info.mem_unit)).ok_or(EOVERFLOW)?;
    if ram != 0 {
        TOTAL_RAM_BYTES.store(ram, Ordering::Relaxed);
    }
    Ok(ram)
}

pub(crate) fn parameter_geometry(blocks: usize) -> Result<crate::g17::buffer::BlockGeometry> {
    let ram = total_ram_bytes()?;
    let initial = blocks.checked_mul(crate::g17::buffer::BlockGeometry::M5_BLOCK_BYTES)
        .ok_or(EOVERFLOW)?;
    crate::g17::buffer::BlockGeometry::m5(ram, initial as u64)
}

/// The target layout of a render: G17P's for a command without an M5 plan. `board` is the M5
/// board, which an M5 plan needs.
pub(crate) fn layout(command: &Validated, clusters: u32, programs: RegisterPrograms,
    board: Option<&'static crate::g17::fw::m5::initdata::Board>) -> Result<target::Layout> {
    let Validated::Render { pass, plan, pair_window, .. } = command else { return Err(EINVAL); };
    // `SUBMIT` already validated the pass and checked its compact-window reservation when
    // `pair_window` is populated; skip repeating those checks during pair preparation.
    if pair_window.is_none() {
        return Ok(layout_and_window(command, clusters, programs, board)?.0);
    }
    let layout = target::Layout::new(pass, clusters, programs)?;
    if plan.is_none() {
        return Ok(layout);
    }
    let geometry = parameter_geometry(layout.tvb_blocks)?;
    m5_slices(layout, pass, clusters, geometry)
}

/// The target layout of a render and, for an M5 render, the bytes of the client's compact
/// window that each render pair built for it reserves.
pub(crate) fn layout_and_window(command: &Validated, clusters: u32, programs: RegisterPrograms,
    board: Option<&'static crate::g17::fw::m5::initdata::Board>)
    -> Result<(target::Layout, Option<usize>)> {
    let Validated::Render { pass, plan, .. } = command else { return Err(EINVAL); };
    let layout = target::Layout::new(pass, clusters, programs)?;
    if plan.is_none() { return Ok((layout, None)); }
    validate(pass)?;
    let geometry = parameter_geometry(layout.tvb_blocks)?;
    let mesh_storage = compact::mesh_storage()?.map(|(_, bytes)| bytes);
    // The context state a pair allocates for each command slot (`Generation::allocate_state`).
    let board = board.ok_or(EINVAL)?;
    let state = super::generation::Layout::m5(board).bytes;
    let (layout, reserved) = m5_layout(
        layout, pass, clusters, geometry, mesh_storage, state, board.compact_window_bytes())?;
    Ok((layout, Some(reserved)))
}

/// Derives the M5 tiler slice layout of `pass` from its G17P layout.
fn m5_slices(layout: target::Layout, pass: &RenderPass, clusters: u32,
    geometry: crate::g17::buffer::BlockGeometry) -> Result<target::Layout> {
    // One target group per cluster unless the pass asks for few primitives.
    // Both target storage and the segment controls use the physical cluster count.
    // The auxiliary tables cover the complete parameter inventory, including
    // future growth, rather than just the initially resident physical blocks.
    let bytes = geometry.capacity.checked_mul(geometry.block_bytes).ok_or(EOVERFLOW)?;
    let groups = if pass.few_primitives { 1 } else { clusters };
    layout.with_m5_slices(pass, clusters, groups, 64, bytes)
}

/// The M5 layout of `pass` from its G17P layout, and the compact-window bytes a pair built for
/// it reserves ([`pair_window_bytes`]) with `mesh_storage` bytes of task-stage mesh storage.
fn m5_layout(layout: target::Layout, pass: &RenderPass, clusters: u32,
    geometry: crate::g17::buffer::BlockGeometry, mesh_storage: Option<usize>, state: usize,
    window_bytes: u64)
    -> Result<(target::Layout, usize)> {
    let layout = m5_slices(layout, pass, clusters, geometry)?;
    // A pair maps its objects in the client's compact window, whose 32-bit offsets make it
    // 4 GiB (or its board-reserved slice on G17P). A layout whose pair does not fit there on its
    // own can never be mapped: refuse it as memory that cannot be had, before any of it is
    // allocated. SUBMIT derives the layout, so the refusal is the ioctl's.
    let reserved = pair_window_bytes(&layout, clusters, geometry, state, mesh_storage)?;
    if reserved as u64 > window_bytes {
        return Err(ENOMEM);
    }
    Ok((layout, reserved))
}

/// The objects a render pair built for `layout` maps in the client's M5 compact window
/// ([`compact::PairObject`]): its target records (a page-rounded record for each command slot),
/// its TPC object and its initial parameter blocks, which the layout sizes, the context state
/// of each command slot (`state` bytes each), the parameter buffer's scratch, discard and page
/// list, its metrics entry, and, while the binding is enabled, the task-stage mesh storage. A
/// pair maps that storage on its first task-stage kick and keeps it for the passes that follow,
/// so every pair counts it, whether or not this pass has a task stage.
fn pair_sizes(layout: &target::Layout, clusters: u32,
    geometry: crate::g17::buffer::BlockGeometry, state: usize, mesh_storage: Option<usize>)
    -> Result<compact::PairSizes> {
    let depth = usize::from(crate::g17::pairs::render_depth_for(
        crate::g17::fw::m5::pool::SCENE_TABLE_ENTRIES,
        crate::g17::pairs::pairs_for_clusters(clusters),
    ));
    Ok(compact::PairSizes {
        records: layout.record_stride()?.checked_mul(depth).ok_or(EOVERFLOW)?,
        tpc: layout.tpc_capacity()?,
        blocks: layout.tvb_blocks,
        geometry,
        depth,
        state,
        mesh_storage,
    })
}

/// Bytes of the client's M5 compact window that a render pair built for `layout` reserves
/// ([`pair_sizes`]).
fn pair_window_bytes(layout: &target::Layout, clusters: u32,
    geometry: crate::g17::buffer::BlockGeometry, state: usize, mesh_storage: Option<usize>)
    -> Result<usize> {
    pair_sizes(layout, clusters, geometry, state, mesh_storage)?.window_bytes()
}

pub(crate) fn controls(
    pass: &RenderPass,
    board: &'static crate::g17::fw::m5::initdata::Board,
) -> Result<regs::M5RenderControls> {
    validate(pass)?;
    let stage = |resource_flags| regs::M5RenderStageControls {
        scs: crate::g17::render_resources::StageScratch::NONE,
        resource_flags, resource_control: 0x200000001, ptc_max: 96, work_key: 0,
    };
    Ok(regs::M5RenderControls {
        board,
        fragment_event_control: regs::fragment_event_control(true, 1),
        ta: stage(0x4054b), fragment: stage(0x104054b),
        ta_tile_control: if board.g17p_regs() { 0x8860 } else { 0x10c08860 },
        ta_dispatch_control: 0x700,
        fragment_raster_control: 0x200000ff0200, fragment_tile_flags: 0x200003717f,
        store_pipeline_2_bind: pass.eot_rsrc_spec << 32,
        store_pipeline_2: pass.usc_base + u64::from(pass.eot_offset & !7),
        partial_store_pipeline_2_bind: pass.partial_eot_rsrc_spec << 32,
        partial_store_pipeline_2: pass.usc_base + u64::from(pass.partial_eot_offset & !7),
        partial_tile_flags: 0x200000,
        aux_fb_flags: (if board.g17p_regs() { 0xc000 } else { 0x10c000 })
            | u64::from(pass.few_primitives)
            | (u64::from(pass.depth_bias_is_int) << 18),
        aux_fb_control: 0x100000,
    })
}

pub(crate) fn inputs(
    args: &RenderArgs<'_>,
    usage: [u64; 2],
    cluster_affinity: u32,
) -> Result<cmd::M5RenderCommandInputs> {
    let r = args.resources;
    let mut fields = cmd::M5RenderCommandInputs::default();
    let token = crate::g17::fw::m5::render_tail::context_token(u32::from(r.context_id),
        u64::from(r.context_generation)).ok_or(EINVAL)?;
    fields.ta.context_token = token;
    fields.fragment.context_token = token;
    fields.ta.resolved_tail_value = usage[0];
    fields.fragment.resolved_tail_value = Some(usage[1]);
    fields.scheduler_record = r.kick_record_va;
    // The compiler's external-write class of the render's graphics programs.
    fields.ta.shader_write_class = cmd::shader_write_class(args.pass.shader_writes_memory);
    fields.ta.sequence = args.ordinal.checked_mul(2).and_then(|n| n.checked_add(1)).ok_or(EOVERFLOW)?;
    fields.fragment.sequence = args.ordinal.checked_mul(2).ok_or(EOVERFLOW)?;
    fields.fragment.pass = 1;
    fields.ta.predecessor_id = r.ta_ids.predecessor;
    fields.fragment.predecessor_id = r.fragment_ids.predecessor;
    fields.fragment.fragment_word_n = 1;
    fields.fragment.fragment_flag_c = 1;
    fields.fragment.binding_pairs[22][1] = 0x04040404;
    // Pass policy is filled by apply_pass alongside its register copies.
    fields.fragment.empty_tile_flags = [0; 4];
    fields.ta.timestamp_va = r.timestamp_va;
    fields.ta.diagnostic_ta_timestamp_upper = r.timestamp_va + 8;
    fields.fragment.timestamp_va = [r.timestamp_va + 16, r.timestamp_va + 24];
    let stamp = (args.ordinal as u32).wrapping_add(1).wrapping_shl(8);
    fields.ta.linked_3d = cmd::M5TaLinked3d {
        queue_index: u32::from(args.fragment.qid), stamp, ..Default::default()
    };
    let completion = |stage: &crate::g17::fw::render::RenderStage, key| cmd::M5StageCompletion {
        stamp_addresses: [stage.stamp_va, stage.aux_stamp_va], stamp,
        queue_index: u32::from(stage.qid), ordinal: args.ordinal as u32,
        key, ..Default::default()
    };
    fields.ta.completion = completion(&args.ta, u64::from(r.ta_ids.current));
    fields.fragment.completion = completion(&args.fragment, u64::from(r.fragment_ids.current));
    fields.ta.pb_slot = r.pb_slot;
    fields.ta.ta_word_a = cluster_affinity;
    fields.ta.pb_state = r.pb_va;
    fields.fragment.pm_state = r.pb_va;
    fields.ta.pm_scene = r.scene_va;
    fields.fragment.pm_scene = r.scene_va;
    fields.ta.scene_end_va = r.scene_end_va;
    fields.fragment.scene_end_va = r.scene_end_va;
    fields.ta.uma_state = r.free_list_control_va;
    fields.fragment.uma_state = r.free_list_control_va;
    fields.ta.tail_flag = 1;
    fields.fragment.tail_flag = 1;
    Ok(fields)
}


#[kernel::macros::kunit_tests(asahi_g17_m5_pair_window)]
mod tests {
    use super::*;
    use crate::g17::buffer::{compact::PairObject, BlockGeometry};

    /// The J775D (M5 Ultra, eight clusters) of the measured boot, 98970480 KiB of memory.
    const RAM: u64 = 98970480 << 10;
    const WINDOW: usize = 1 << 32;
    const MIB: usize = 1 << 20;
    /// The task-stage mesh storage of the default module parameter: 0x200 64 KiB chunks.
    const MESH: Option<usize> = Some(0x200 * compact::MESH_STORAGE_CHUNK);
    /// The J775D's context state per command slot.
    const STATE: usize =
        super::super::generation::Layout::m5(&crate::g17::fw::m5::initdata::J775D).bytes;

    /// A single-sample pass as Borealis sends it: `utile` tiles, and few-primitives for a pass
    /// of at most four primitives.
    fn pass(size: u32, layers: u16, utile: u8, few: bool) -> RenderPass {
        // SAFETY: RenderPass and its nested surfaces/programs contain only
        // integers and bools, for which the all-zero representation is valid.
        let mut pass: RenderPass = unsafe { core::mem::zeroed() };
        pass.width = size;
        pass.height = size;
        pass.layers = layers;
        pass.utile_width = utile;
        pass.utile_height = utile;
        pass.few_primitives = few;
        pass
    }

    /// The window bytes of a pair for that pass with `mesh` bytes of mesh storage.
    fn reserved_with(size: u32, layers: u16, utile: u8, few: bool, mesh: Option<usize>)
        -> Result<usize> {
        let pass = pass(size, layers, utile, few);
        let layout = target::Layout::new(&pass, 8, RegisterPrograms::G17P)?;
        let geometry = BlockGeometry::m5(RAM,
            (layout.tvb_blocks * BlockGeometry::M5_BLOCK_BYTES) as u64)?;
        m5_layout(layout, &pass, 8, geometry, mesh, STATE, WINDOW as u64).map(|(_, bytes)| bytes)
    }

    /// The same with the default mesh storage.
    fn reserved(size: u32, layers: u16, utile: u8, few: bool) -> Result<usize> {
        reserved_with(size, layers, utile, few, MESH)
    }

    /// The pairs a two-pair queue uses for that pass.
    fn pairs(size: u32, layers: u16, utile: u8, few: bool, mesh: Option<usize>) -> u8 {
        let bytes = reserved_with(size, layers, utile, few, mesh).unwrap() as u64;
        crate::g17::pairs::for_window(2, Some(bytes), compact::WINDOW_BYTES)
    }

    #[test]
    fn borealis_32x32_passes_of_more_than_four_primitives() {
        assert!(reserved(16384, 21, 32, false).unwrap() <= WINDOW);
        assert_eq!(reserved(16384, 22, 32, false), Err(ENOMEM));
        assert!(reserved(512, 2048, 32, false).unwrap() <= WINDOW);
        assert!(reserved(1024, 2048, 32, false).unwrap() <= WINDOW);
        assert_eq!(reserved(1152, 2048, 32, false), Err(ENOMEM));
    }

    #[test]
    fn borealis_32x32_passes_of_few_primitives() {
        assert!(reserved(16384, 53, 32, true).unwrap() <= WINDOW);
        assert_eq!(reserved(16384, 54, 32, true), Err(ENOMEM));
        assert!(reserved(2048, 2047, 32, true).unwrap() <= WINDOW);
        assert!(reserved(2048, 2048, 32, true).unwrap() <= WINDOW);
        assert_eq!(reserved(2112, 2048, 32, true), Err(ENOMEM));
        assert!(reserved(1152, 2048, 32, true).unwrap() <= WINDOW);
    }

    #[test]
    fn passes_with_16x16_tiles() {
        assert!(reserved(16384, 5, 16, false).unwrap() <= WINDOW);
        assert_eq!(reserved(16384, 6, 16, false), Err(ENOMEM));
        assert!(reserved(512, 2048, 16, false).unwrap() <= WINDOW);
        assert_eq!(reserved(1024, 2048, 16, false), Err(ENOMEM));
    }

    #[test]
    fn mesh_storage_counts_at_the_4_gib_edge() {
        // A pass that fits only without the mesh storage a pair keeps once it has run a
        // task-stage pass is refused while the binding is enabled.
        assert!(reserved_with(16384, 22, 32, false, None).unwrap() <= WINDOW);
        assert_eq!(reserved_with(16384, 22, 32, false, MESH), Err(ENOMEM));
        let with = reserved_with(16384, 21, 32, false, MESH).unwrap();
        let without = reserved_with(16384, 21, 32, false, None).unwrap();
        assert_eq!(with - without, PairObject::MeshStorage.window_bytes(MESH.unwrap()).unwrap());
        assert!(with - without >= 32 * MIB);
    }

    #[test]
    fn mesh_storage_counts_at_the_2_gib_edge() {
        // A pass whose pair the window holds twice only without mesh storage runs on one pair.
        assert_eq!(pairs(16384, 17, 32, true, None), 2);
        assert_eq!(pairs(16384, 17, 32, true, MESH), 1);
        assert_eq!(pairs(16384, 16, 32, true, MESH), 2);
    }

    #[test]
    fn a_pair_counts_the_objects_its_layout_does_not_size() {
        // A trace of a pair on the J775D found 3824 KiB of these objects, guards included and
        // alignment holes not.
        let geometry = BlockGeometry::m5(RAM, 32 * BlockGeometry::M5_BLOCK_BYTES as u64).unwrap();
        let sizes = compact::PairSizes {
            records: 0, tpc: 0, blocks: 0, geometry,
            depth: usize::from(crate::g17::pairs::render_depth_for(
                crate::g17::fw::m5::pool::SCENE_TABLE_ENTRIES,
                crate::g17::pairs::pairs_for_clusters(8),
            )),
            state: STATE, mesh_storage: None,
        };
        let sized = [PairObject::Records, PairObject::Tpc, PairObject::ParameterBlock]
            .into_iter().map(|object| sizes.object_bytes(object).unwrap()).sum::<usize>();
        let fixed = sizes.window_bytes().unwrap() - sized;
        assert!(fixed >= 3824 * 1024);
        assert!(fixed <= 5 * MIB);
        // Each block takes its stride, guard included.
        assert_eq!(PairObject::ParameterBlock.window_bytes(geometry.block_bytes).unwrap(),
            geometry.stride);
    }

    #[test]
    fn cluster_affinity_survives_full_and_patched_ta_commands() {
        use crate::g17::fw::{
            m5::{initdata::J714, render_assembly::COMMAND_STORAGE_BYTES, render_template},
            render::{Deflake, RenderResources, RenderStage},
            render_rt::RayQueryStage,
        };

        const USER_BASE: u64 = 0x10_0000_0000;
        const LOW: u64 = USER_BASE + 0x90_0000;
        const STATUS: u64 = 0xffff_f000_0003_0000;
        let mut pass = pass(256, 1, 32, false);
        pass.vdm_va = USER_BASE + 0x10_0000;
        pass.usc_base = USER_BASE + 0x20_0000;
        pass.sample_size = 8;
        // SAFETY: RenderResources and TaExtra contain only integers and a bool.
        let mut resources: RenderResources = unsafe { core::mem::zeroed() };
        let extra: regs::TaExtra = unsafe { core::mem::zeroed() };
        resources.context_id = 4;
        resources.context_generation = 2;
        resources.pb_slot = 1;
        resources.pb_va = USER_BASE + 0x30_0000;
        resources.scene_va = USER_BASE + 0x40_0000;
        resources.scene_end_va = USER_BASE + 0x41_0000;
        resources.pm_scratch = USER_BASE + 0x42_0000;
        resources.pm_metric = USER_BASE + 0x43_0000;
        resources.tilemap_va = USER_BASE + 0x50_0000;
        resources.layermeta_va = USER_BASE + 0x51_0000;
        resources.heapmeta_va = USER_BASE + 0x52_0000;
        resources.tpc_va = USER_BASE + 0x53_0000;
        resources.tpc_size = 0x1_0000;
        resources.deflake_va = USER_BASE + 0x70_0000;
        resources.aux_fb_va = USER_BASE + 0x80_0000;
        resources.ta_status_va = STATUS;
        resources.fragment_status_va = STATUS + 8;
        resources.fragment_status_fw_va = STATUS + 8;
        resources.timestamp_va = STATUS + 0x100;
        let stage = RenderStage {
            qid: 5, descriptor_va: LOW, state_word: 0,
            stamp_va: STATUS + 0x200, aux_stamp_va: STATUS + 0x208,
        };
        let mut args = RenderArgs {
            pass: &pass,
            resources: &resources,
            ray_query: RayQueryStage::NONE_PAIR,
            ordinal: 0,
            ta_notify: false,
            ta: stage,
            fragment: RenderStage { qid: 6, descriptor_va: LOW + 0x4000, ..stage },
            programs: RegisterPrograms::G17P,
            ta_mode_1: false,
            clusters: J714.clusters,
            deflake: Deflake::FOUR_CLUSTERS,
        };

        let mut workspace = KBox::<regs::Workspace>::new_uninit(GFP_KERNEL).unwrap();
        // SAFETY: The complete workspace contains only integer storage and is zeroed here.
        let mut workspace = unsafe {
            core::ptr::write_bytes(workspace.as_mut_ptr(), 0, 1);
            workspace.assume_init()
        };
        let mut storage = KVVec::with_capacity(COMMAND_STORAGE_BYTES, GFP_KERNEL).unwrap();
        storage.resize(COMMAND_STORAGE_BYTES, 0u8, GFP_KERNEL).unwrap();
        let mut template = render_template::TemplateSlot::new_box().unwrap();
        let controls = controls(&pass, &J714).unwrap();
        use render_template::Path;
        for (ordinal, (affinity, expected)) in
            [(0, Path::Full), (0, Path::Verified), (0, Path::Patched),
             (1, Path::Full), (1, Path::Verified), (1, Path::Patched)].into_iter().enumerate()
        {
            args.ordinal = ordinal as u64;
            let mut fields = inputs(&args, [STATUS + 0x300, STATUS + 0x340], affinity).unwrap();
            regs::apply_pass(&args, &controls, &mut fields).unwrap();
            let (_, path) = render_template::encode(
                &mut storage, LOW, 1, &args, &controls, extra,
                regs::FragmentDispatch { words: [0; 2] }, &fields, &mut workspace, &mut template,
            ).unwrap();
            assert_eq!(path, expected);
            assert_eq!(u32::from_le_bytes(storage[0x1c..0x20].try_into().unwrap()), affinity);
        }
    }

    #[test]
    fn layout_fast_path_matches_layout_and_window() {
        let board = &crate::g17::fw::m5::initdata::J716C;
        let plan = crate::g17::render_resources::Plan {
            sizes: crate::g17::fw::m5::pool_budget::Sizes {
                minimum: 0,
                ideal: 0,
            },
            geometry: crate::g17::fw::m5::pool::PoolGeometry::g17s(1).unwrap(),
            resource_flags: 0,
            pressure: 96,
            stages: None,
        };
        for few in [false, true] {
            let mut cmd = Validated::Render {
                long_job: false,
                pass: pass(1024, 1, 32, few),
                ray_query: None,
                resources: None,
                plan: Some(plan),
                pair_window: None,
            };
            let (full, window) =
                layout_and_window(&cmd, 4, RegisterPrograms::G17P, Some(board)).unwrap();
            assert!(window.is_some());
            if let Validated::Render { pair_window, .. } = &mut cmd {
                *pair_window = window;
            }
            let fast = layout(&cmd, 4, RegisterPrograms::G17P, Some(board)).unwrap();
            assert_eq!(fast.tilemap_size, full.tilemap_size);
            assert_eq!(fast.layer_offset, full.layer_offset);
            assert_eq!(fast.heap_offset, full.heap_offset);
            assert_eq!(fast.used, full.used);
            assert_eq!(fast.tpc_size, full.tpc_size);
            assert_eq!(fast.tvb_blocks, full.tvb_blocks);
            assert_eq!(fast.record_stride().unwrap(), full.record_stride().unwrap());
            assert_eq!(fast.tpc_capacity().unwrap(), full.tpc_capacity().unwrap());
        }
    }

    #[test]
    fn j700_g17p_silicon_render_registers_and_template() {
        use crate::g17::fw::{
            m5::{
                initdata::J700_26B123,
                render_assembly::COMMAND_STORAGE_BYTES,
                render_registers as regs,
                render_template,
            },
            render::{Deflake, RenderArgs, RenderResources, RenderStage},
            render_rt::RayQueryStage,
        };
        const LOW: u64 = 0x10_0200_0000;
        const STATUS: u64 = 0xffff_fc20_0020_0000;
        let mut pass = pass(64, 1, 32, false);
        pass.sample_size = 8;
        pass.usc_base = 0x100_0000_0000;
        pass.vdm_va = 0x10_0080_0000;
        pass.scissor_va = 0x40_0000_1000;
        pass.depth_bias_va = 0x40_0000_2000;
        let mut resources: RenderResources = unsafe { core::mem::zeroed() };
        resources.context_id = 1;
        resources.context_generation = 1;
        resources.free_list_control_va = STATUS;
        resources.kick_record_va = STATUS + 0x100;
        resources.pb_va = STATUS + 0x200;
        resources.scene_va = LOW + 0x1_0000;
        resources.scene_end_va = LOW + 0x2_0000;
        resources.tilemap_va = LOW + 0x3_0000;
        resources.layermeta_va = LOW + 0x4_0000;
        resources.heapmeta_va = LOW + 0x4_0000;
        resources.tpc_va = LOW + 0x5_0000;
        resources.tpc_size = 2048;
        resources.deflake_va = LOW + 0x6_0000;
        resources.ta_status_va = STATUS + 0x400;
        resources.fragment_status_va = STATUS + 0x500;
        resources.aux_fb_va = LOW + 0x7_0000;
        resources.timestamp_va = STATUS + 0x600;
        let stage = |qid, off| RenderStage {
            qid,
            descriptor_va: LOW + off,
            state_word: 1,
            stamp_va: STATUS + 0x700 + off,
            aux_stamp_va: STATUS + 0x800 + off,
        };
        let extra = regs::TaExtra {
            gtp1: 0, gtp2: 0, gtp4: 0, gtp5: 0, gtp6: 0, gtp7: 0,
            segment_control: 1, segment_index: 0, min_free_tvb_pages: 48,
            scs_bracket: 0, matrix_bracket: 0, j813: true,
        };
        let mut args = RenderArgs {
            pass: &pass,
            ray_query: [RayQueryStage::NONE; 2],
            resources: &resources,
            ordinal: 0,
            ta_notify: false,
            ta: stage(2, 0),
            fragment: stage(3, 0x4000),
            programs: RegisterPrograms::G17P,
            ta_mode_1: false,
            clusters: J700_26B123.clusters,
            deflake: Deflake::ONE_CLUSTER,
        };
        let mut workspace = KBox::<regs::Workspace>::new_uninit(GFP_KERNEL).unwrap();
        // SAFETY: Workspace is integer-only.
        let mut workspace = unsafe {
            core::ptr::write_bytes(workspace.as_mut_ptr(), 0, 1);
            workspace.assume_init()
        };
        let mut storage = KVVec::with_capacity(COMMAND_STORAGE_BYTES, GFP_KERNEL).unwrap();
        storage.resize(COMMAND_STORAGE_BYTES, 0u8, GFP_KERNEL).unwrap();
        let mut template = render_template::TemplateSlot::new_box().unwrap();
        let controls = controls(&pass, &J700_26B123).unwrap();
        use render_template::Path;
        for (ordinal, expected) in [(0u64, Path::Full), (1, Path::Verified), (2, Path::Patched)] {
            args.ordinal = ordinal;
            let mut fields = inputs(&args, [STATUS + 0x300, STATUS + 0x340], 0).unwrap();
            regs::apply_pass(&args, &controls, &mut fields).unwrap();
            let (_, path) = render_template::encode(
                &mut storage, LOW, 1, &args, &controls, extra,
                regs::FragmentDispatch { words: [0; 2] }, &fields, &mut workspace, &mut template,
            ).unwrap();
            assert_eq!(path, expected);
        }
        let ta = workspace.ta.registers();
        let find = |list: &[crate::g17::fw::kick::RegisterWrite], reg: u32| {
            list.iter().find(|w| w.reg == reg).map(|w| w.value)
        };
        // 64x64 -> mtile_x=4, mtile_y=4; G17P 9-bit fields: (12) | (8<<9) | (4<<18) = 0x10100c
        assert_eq!(find(ta, 0x1c069), Some(0x10100c));
        assert_eq!(find(ta, 0x1c071), Some(0x10100c));
        assert_eq!(find(ta, 0x1c8f8), Some(0x8860));
        assert!(find(ta, 0x1ca50).is_none());
        assert!(find(ta, 0x1ca70).is_none());
        let frag = &workspace.fragment[..workspace.fragment_count];
        assert!(find(frag, 0x100b1).is_some());
        assert!(find(frag, 0x100d9).is_some());
        assert!(find(frag, 0x100b8).is_some());
        assert!(find(frag, 0x16469).is_none());
        assert!(find(frag, 0x16471).is_none());
        assert!(find(frag, 0x16138).is_none());
        assert!(find(frag, 0x153b1).is_none());
        assert!(find(frag, 0x153b9).is_none());
        // 32x32 * 8B * 1 sample / 2048 = 4 tile-buffer blocks.
        assert_eq!(find(frag, 0x10051), Some(4));
        // 64x64 -> tiles_x=2, tiles_y=2; G17P 0x16068 places tiles_x-1 at <<44, tiles_y-1 at <<53.
        let ts = find(frag, 0x16068).unwrap();
        assert_eq!((ts >> 44) & 0x1ff, 1);
        assert_eq!((ts >> 53) & 0x1ff, 1);
    }
}
