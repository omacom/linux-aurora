// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Self-verifying template delta-patching for M5 render commands.
//!
//! From one render of a pass to the next on M5, only per-render addresses,
//! ordinals, lifecycle IDs, work keys, stamps, timestamps, usage pointers,
//! clear values, and USC program offsets change. The remaining ~230 register
//! entries and command fields stay identical.
//!
//! Each M5 render pair owns one heap-backed [`TemplateSlot`] caching up to
//! [`TEMPLATE_CACHE_ENTRIES`] static [`Key`]s, golden encoded TA and fragment
//! command buffers, precomputed byte offsets of every dynamic register value,
//! and per-ring-slot template generation tracking. A new template enters
//! [`State::Pending`] and is admitted only after the next matching render
//! verifies byte-for-byte against a full encoding in cached RAM; any mismatch
//! permanently rejects that key while it remains cached.
//!
//! Firmware command storage on M5 is mapped write-combined, so this module
//! never reads from `storage`: full encodes and pending verifications run in
//! cached memory and copy sequentially to `storage`, while admitted wraparound
//! hits write only the dynamic fields directly into `storage`.

use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicU64, Ordering};
use kernel::prelude::*;

use super::super::kick::{RegisterArrayBinding, RegisterWrite, StageKickFlags};
use super::super::render::{
    self, Deflake, RegisterPrograms, RenderArgs, RenderPass, RenderResources, RenderStage,
    UscProgram,
};
use super::super::render_rt::RayQueryStage;
use super::super::{offset_va, work_key, ObjectIds};
use super::render::{
    M53dCommandFields, M5RenderCommandInputs, M5StageCompletion, M5TaCommandFields, M5TaLinked3d,
    M5_3D_COMMAND_BYTES, M5_3D_PROGRAM_OFFSETS, M5_TA_COMMAND_BYTES, M5_TA_PROGRAM_OFFSET,
};
use super::render_assembly::{self, EncodedRender, COMMAND_STORAGE_BYTES, FRAGMENT_OFFSET};
use super::render_registers::{
    ContextStore, FragmentDispatch, M5RenderControls, M5RenderStageControls, TaExtra, Workspace,
};
use super::render_tail;

/// Maximum descriptor slots in an M5 render pair's ring (`memory::RECORDS_MAX`).
pub(crate) const RING_SLOTS_MAX: usize = 64;

/// Maximum distinct render-pass templates lazily cached per M5 render pair.
///
/// Complex multi-pass frames (GTA V / DX12 deferred + shadow + RT + post-FX)
/// cycle through 60-120+ distinct passes per frame; entries are allocated
/// lazily on first miss via `KVBox<TemplateEntry>` so small workloads pay only
/// for the passes they actually use while 128-entry LRU eliminates thrashing.
pub(crate) const TEMPLATE_CACHE_ENTRIES: usize = 128;

const _: () = assert!(TEMPLATE_CACHE_ENTRIES == 128);

const PROGRAM_AREA: usize = 0x700;
const REGISTER_BYTES: usize = 12;

/// Device-lifetime M5 render-template counters:
/// `[full, patched, verified, mismatched, unmapped]`.
static COUNTERS: [AtomicU64; 5] = [const { AtomicU64::new(0) }; 5];

pub(crate) fn counters() -> [u64; 5] {
    core::array::from_fn(|i| COUNTERS[i].load(Ordering::Relaxed))
}

fn record_path(path: Path) {
    let idx = match path {
        Path::Full => 0,
        Path::Patched => 1,
        Path::Verified => 2,
        Path::Mismatch { .. } => 3,
        Path::Unmapped => 4,
    };
    COUNTERS[idx].fetch_add(1, Ordering::Relaxed);
}

/// How [`encode`] encoded an M5 render pair's commands.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Path {
    /// Encoded in full (empty slot, key changed, or rejected template).
    Full,
    /// Encoded in full because a required register slot could not be located.
    Unmapped,
    /// Patched from an admitted template.
    Patched,
    /// Patched and verified byte-for-byte against a full encode; template admitted.
    Verified,
    /// Patched encoding differed from a full encode; full encode used and key rejected.
    Mismatch { stage: u8, offset: u32 },
}

/// Every input to [`render_assembly::encode_into`] except the per-render fields
/// patched by [`TemplateSlot::patch`].
///
/// Exhaustive destructuring ensures any new field added to [`RenderPass`],
/// [`RenderResources`], [`RenderStage`], [`RenderArgs`], [`M5RenderControls`],
/// [`M5RenderCommandInputs`], [`M5TaCommandFields`], or [`M53dCommandFields`]
/// forces an explicit compile-time choice between keying and patching.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Key {
    pass: RenderPass,
    resources: RenderResources,
    ta: RenderStage,
    fragment: RenderStage,
    ray_query: [RayQueryStage; 2],
    programs: RegisterPrograms,
    ta_mode_1: bool,
    clusters: u32,
    deflake: Deflake,
    controls: M5RenderControls,
    extra: TaExtra,
    dispatch: FragmentDispatch,
    inputs: M5RenderCommandInputs,
}

impl Key {
    /// Fast invariant fingerprint over a subset of keyed fields used to
    /// pre-filter multi-entry template lookups before running full [`Self::matches`].
    ///
    /// Every field mixed here is checked verbatim by [`Self::matches`], so two
    /// matching renders are guaranteed to produce identical tags.
    #[inline]
    fn quick_tag(
        args: &RenderArgs<'_>,
        controls: &M5RenderControls,
        inputs: &M5RenderCommandInputs,
    ) -> u64 {
        const MUL: u64 = 0x9e37_79b9_7f4a_7c15;
        let mix = |h: u64, v: u64| (h ^ v).wrapping_mul(MUL);
        let p = args.pass;
        let f = &inputs.fragment;
        let mut h = (u64::from(p.width) << 32) | u64::from(p.height);
        h = mix(
            h,
            (u64::from(p.layers) << 48)
                | (u64::from(p.samples_log2) << 40)
                | (u64::from(p.sample_size) << 32)
                | (u64::from(f.short_partial_programs) << 24)
                | (u64::from(f.resolved_tail_value.is_some()) << 16)
                | (u64::from(p.process_empty_tiles) << 8)
                | u64::from(p.shader_writes_memory),
        );
        h = mix(h, p.msaa_control);
        h = mix(h, p.zls_control);
        h = mix(h, p.usc_base);
        h = mix(
            h,
            (u64::from(p.bg.rsrc_spec) << 32) | u64::from(p.eot_rsrc_spec),
        );
        h = mix(h, core::ptr::from_ref(controls.board) as usize as u64);
        h = mix(h, controls.fragment_tile_flags);
        h = mix(h, controls.store_pipeline_2_bind);
        h = mix(h, f.depth_va);
        h = mix(h, f.stencil_va);
        h = mix(h, f.binding_pairs[0][0]);
        h = mix(h, f.binding_pairs[0][1]);
        h = mix(h, f.binding_pairs[18][0]);
        h = mix(h, f.binding_pairs[21][0]);
        h = mix(h, u64::from(f.tile_count));
        h ^ (h >> 33)
    }

    #[inline(never)]
    fn matches(
        &self,
        args: &RenderArgs<'_>,
        controls: &M5RenderControls,
        extra: TaExtra,
        dispatch: FragmentDispatch,
        inputs: &M5RenderCommandInputs,
    ) -> bool {
        let RenderArgs {
            pass,
            ray_query,
            resources,
            ordinal: _,
            ta_notify: _,
            ta,
            fragment,
            programs,
            ta_mode_1,
            clusters,
            deflake,
        } = *args;
        self.programs == programs
            && self.ta_mode_1 == ta_mode_1
            && self.clusters == clusters
            && self.deflake == deflake
            && self.ray_query == ray_query
            && self.extra == extra
            && self.dispatch == dispatch
            && Self::stage_equal(&self.ta, &ta)
            && Self::stage_equal(&self.fragment, &fragment)
            && Self::controls_equal(&self.controls, controls)
            && Self::pass_equal(&self.pass, pass)
            && Self::resources_equal(&self.resources, resources)
            && Self::inputs_equal(&self.inputs, inputs)
    }

    fn usc_program_equal(stored: UscProgram, live: UscProgram) -> bool {
        let UscProgram {
            offset: _,
            rsrc_spec,
        } = live;
        stored.rsrc_spec == rsrc_spec
    }

    /// Compares a stored masked `RenderPass` against a live one in place without
    /// materializing a temporary masked copy on the stack.
    fn pass_equal(stored: &RenderPass, live: &RenderPass) -> bool {
        let RenderPass {
            width,
            height,
            layers,
            utile_width,
            utile_height,
            samples_log2,
            sample_size,
            process_empty_tiles,
            msaa_control,
            ppp_control,
            vdm_va: _,
            scissor_va: _,
            depth_bias_va: _,
            depth_bias_is_int,
            few_primitives,
            mesh_output,
            fragment_barriers,
            stage_prefixes,
            whole_attachments,
            shader_writes_memory,
            occlusion_query_va: _,
            sampler_heap_va: _,
            sampler_count: _,
            zls_control,
            depth_dimensions,
            depth,
            stencil,
            depth_clear: _,
            stencil_clear: _,
            merge_upper_x,
            merge_upper_y,
            usc_base,
            bg,
            partial_bg,
            eot_offset: _,
            eot_rsrc_spec,
            partial_eot_offset: _,
            partial_eot_rsrc_spec,
            rsrc_spec_hi,
        } = *live;
        stored.width == width
            && stored.height == height
            && stored.layers == layers
            && stored.utile_width == utile_width
            && stored.utile_height == utile_height
            && stored.samples_log2 == samples_log2
            && stored.sample_size == sample_size
            && stored.process_empty_tiles == process_empty_tiles
            && stored.msaa_control == msaa_control
            && stored.ppp_control == ppp_control
            && stored.depth_bias_is_int == depth_bias_is_int
            && stored.few_primitives == few_primitives
            && stored.mesh_output == mesh_output
            && stored.fragment_barriers == fragment_barriers
            && stored.stage_prefixes == stage_prefixes
            && stored.whole_attachments == whole_attachments
            && stored.shader_writes_memory == shader_writes_memory
            && stored.zls_control == zls_control
            && stored.depth_dimensions == depth_dimensions
            && stored.depth == depth
            && stored.stencil == stencil
            && stored.merge_upper_x == merge_upper_x
            && stored.merge_upper_y == merge_upper_y
            && stored.usc_base == usc_base
            && Self::usc_program_equal(stored.bg, bg)
            && Self::usc_program_equal(stored.partial_bg, partial_bg)
            && stored.eot_rsrc_spec == eot_rsrc_spec
            && stored.partial_eot_rsrc_spec == partial_eot_rsrc_spec
            && stored.rsrc_spec_hi == rsrc_spec_hi
    }

    /// Compares a stored masked `RenderResources` against a live one in place without
    /// materializing a temporary masked copy on the stack.
    fn resources_equal(stored: &RenderResources, live: &RenderResources) -> bool {
        let RenderResources {
            context_id,
            context_generation,
            pb_slot,
            free_list_slot,
            free_list_control_va,
            kick_record_va: _,
            pb_va,
            scene_va: _,
            scene_end_va,
            pm_scratch: _,
            pm_metric: _,
            tilemap_va: _,
            layermeta_va: _,
            heapmeta_va: _,
            tpc_va,
            tpc_size,
            gtp_va,
            deflake_va: _,
            ta_status_va: _,
            mesh_storage,
            fragment_status_va: _,
            fragment_status_fw_va: _,
            aux_fb_va: _,
            timestamp_va: _,
            timestamp_window: _,
            ta_ids: _,
            fragment_ids: _,
            unk_2104,
            unk_210c,
        } = *live;
        stored.context_id == context_id
            && stored.context_generation == context_generation
            && stored.pb_slot == pb_slot
            && stored.free_list_slot == free_list_slot
            && stored.free_list_control_va == free_list_control_va
            && stored.pb_va == pb_va
            && stored.scene_end_va == scene_end_va
            && stored.tpc_va == tpc_va
            && stored.tpc_size == tpc_size
            && stored.gtp_va == gtp_va
            && stored.mesh_storage == mesh_storage
            && stored.unk_2104 == unk_2104
            && stored.unk_210c == unk_210c
    }

    fn stage_equal(stored: &RenderStage, live: &RenderStage) -> bool {
        let RenderStage {
            qid,
            descriptor_va: _,
            state_word: _,
            stamp_va,
            aux_stamp_va,
        } = *live;
        stored.qid == qid
            && stored.stamp_va == stamp_va
            && stored.aux_stamp_va == aux_stamp_va
    }

    fn stage_controls_equal(
        stored: &M5RenderStageControls,
        live: &M5RenderStageControls,
    ) -> bool {
        let M5RenderStageControls {
            scs,
            resource_flags,
            resource_control,
            ptc_max,
            work_key: _,
        } = *live;
        stored.scs == scs
            && stored.resource_flags == resource_flags
            && stored.resource_control == resource_control
            && stored.ptc_max == ptc_max
    }

    /// Compares a stored masked `M5RenderControls` against a live one in place without
    /// materializing a temporary masked copy on the stack.
    fn controls_equal(stored: &M5RenderControls, live: &M5RenderControls) -> bool {
        let M5RenderControls {
            board,
            fragment_event_control,
            ref ta,
            ref fragment,
            ta_tile_control,
            ta_dispatch_control,
            fragment_raster_control,
            fragment_tile_flags,
            store_pipeline_2_bind,
            store_pipeline_2: _,
            partial_store_pipeline_2_bind,
            partial_store_pipeline_2: _,
            partial_tile_flags,
            aux_fb_flags,
            aux_fb_control,
        } = *live;
        core::ptr::eq(stored.board, board)
            && stored.fragment_event_control == fragment_event_control
            && Self::stage_controls_equal(&stored.ta, ta)
            && Self::stage_controls_equal(&stored.fragment, fragment)
            && stored.ta_tile_control == ta_tile_control
            && stored.ta_dispatch_control == ta_dispatch_control
            && stored.fragment_raster_control == fragment_raster_control
            && stored.fragment_tile_flags == fragment_tile_flags
            && stored.store_pipeline_2_bind == store_pipeline_2_bind
            && stored.partial_store_pipeline_2_bind == partial_store_pipeline_2_bind
            && stored.partial_tile_flags == partial_tile_flags
            && stored.aux_fb_flags == aux_fb_flags
            && stored.aux_fb_control == aux_fb_control
    }

    #[inline(never)]
    fn write_into(
        dst: &mut MaybeUninit<Self>,
        args: &RenderArgs<'_>,
        controls: &M5RenderControls,
        extra: TaExtra,
        dispatch: FragmentDispatch,
        inputs: &M5RenderCommandInputs,
    ) {
        let RenderArgs {
            pass,
            ray_query,
            resources,
            ordinal: _,
            ta_notify: _,
            ta,
            fragment,
            programs,
            ta_mode_1,
            clusters,
            deflake,
        } = *args;
        dst.write(Self {
            pass: Self::masked_pass(pass),
            resources: Self::masked_resources(resources),
            ta: Self::masked_stage(ta),
            fragment: Self::masked_stage(fragment),
            ray_query,
            programs,
            ta_mode_1,
            clusters,
            deflake,
            controls: Self::masked_controls(controls),
            extra,
            dispatch,
            inputs: Self::masked_inputs(inputs),
        });
    }

    fn masked_pass(pass: &RenderPass) -> RenderPass {
        let RenderPass {
            width,
            height,
            layers,
            utile_width,
            utile_height,
            samples_log2,
            sample_size,
            process_empty_tiles,
            msaa_control,
            ppp_control,
            vdm_va: _,
            scissor_va: _,
            depth_bias_va: _,
            depth_bias_is_int,
            few_primitives,
            mesh_output,
            fragment_barriers,
            stage_prefixes,
            whole_attachments,
            shader_writes_memory,
            occlusion_query_va: _,
            sampler_heap_va: _,
            sampler_count: _,
            zls_control,
            depth_dimensions,
            depth,
            stencil,
            depth_clear: _,
            stencil_clear: _,
            merge_upper_x,
            merge_upper_y,
            usc_base,
            bg,
            partial_bg,
            eot_offset: _,
            eot_rsrc_spec,
            partial_eot_offset: _,
            partial_eot_rsrc_spec,
            rsrc_spec_hi,
        } = *pass;
        RenderPass {
            width,
            height,
            layers,
            utile_width,
            utile_height,
            samples_log2,
            sample_size,
            process_empty_tiles,
            msaa_control,
            ppp_control,
            vdm_va: 0,
            scissor_va: 0,
            depth_bias_va: 0,
            depth_bias_is_int,
            few_primitives,
            mesh_output,
            fragment_barriers,
            stage_prefixes,
            whole_attachments,
            shader_writes_memory,
            occlusion_query_va: 0,
            sampler_heap_va: 0,
            sampler_count: 0,
            zls_control,
            depth_dimensions,
            depth,
            stencil,
            depth_clear: 0,
            stencil_clear: 0,
            merge_upper_x,
            merge_upper_y,
            usc_base,
            bg: UscProgram { offset: 0, ..bg },
            partial_bg: UscProgram { offset: 0, ..partial_bg },
            eot_offset: 0,
            eot_rsrc_spec,
            partial_eot_offset: 0,
            partial_eot_rsrc_spec,
            rsrc_spec_hi,
        }
    }

    fn masked_resources(resources: &RenderResources) -> RenderResources {
        let RenderResources {
            context_id,
            context_generation,
            pb_slot,
            free_list_slot,
            free_list_control_va,
            kick_record_va: _,
            pb_va,
            scene_va: _,
            scene_end_va,
            pm_scratch: _,
            pm_metric: _,
            tilemap_va: _,
            layermeta_va: _,
            heapmeta_va: _,
            tpc_va,
            tpc_size,
            gtp_va,
            deflake_va: _,
            ta_status_va: _,
            mesh_storage,
            fragment_status_va: _,
            fragment_status_fw_va: _,
            aux_fb_va: _,
            timestamp_va: _,
            timestamp_window: _,
            ta_ids: _,
            fragment_ids: _,
            unk_2104,
            unk_210c,
        } = *resources;
        let none = ObjectIds {
            predecessor: 0,
            current: 0,
        };
        RenderResources {
            context_id,
            context_generation,
            pb_slot,
            free_list_slot,
            free_list_control_va,
            kick_record_va: 0,
            pb_va,
            scene_va: 0,
            scene_end_va,
            pm_scratch: 0,
            pm_metric: 0,
            tilemap_va: 0,
            layermeta_va: 0,
            heapmeta_va: 0,
            tpc_va,
            tpc_size,
            gtp_va,
            deflake_va: 0,
            ta_status_va: 0,
            mesh_storage,
            fragment_status_va: 0,
            fragment_status_fw_va: 0,
            aux_fb_va: 0,
            timestamp_va: 0,
            timestamp_window: [0; 4],
            ta_ids: none,
            fragment_ids: none,
            unk_2104,
            unk_210c,
        }
    }

    fn masked_stage(stage: RenderStage) -> RenderStage {
        let RenderStage {
            qid,
            descriptor_va: _,
            state_word: _,
            stamp_va,
            aux_stamp_va,
        } = stage;
        RenderStage {
            qid,
            descriptor_va: 0,
            state_word: 0,
            stamp_va,
            aux_stamp_va,
        }
    }

    fn masked_stage_controls(s: M5RenderStageControls) -> M5RenderStageControls {
        let M5RenderStageControls {
            scs,
            resource_flags,
            resource_control,
            ptc_max,
            work_key: _,
        } = s;
        M5RenderStageControls {
            scs,
            resource_flags,
            resource_control,
            ptc_max,
            work_key: 0,
        }
    }

    fn masked_controls(c: &M5RenderControls) -> M5RenderControls {
        let M5RenderControls {
            board,
            fragment_event_control,
            ta,
            fragment,
            ta_tile_control,
            ta_dispatch_control,
            fragment_raster_control,
            fragment_tile_flags,
            store_pipeline_2_bind,
            store_pipeline_2: _,
            partial_store_pipeline_2_bind,
            partial_store_pipeline_2: _,
            partial_tile_flags,
            aux_fb_flags,
            aux_fb_control,
        } = *c;
        M5RenderControls {
            board,
            fragment_event_control,
            ta: Self::masked_stage_controls(ta),
            fragment: Self::masked_stage_controls(fragment),
            ta_tile_control,
            ta_dispatch_control,
            fragment_raster_control,
            fragment_tile_flags,
            store_pipeline_2_bind,
            store_pipeline_2: 0,
            partial_store_pipeline_2_bind,
            partial_store_pipeline_2: 0,
            partial_tile_flags,
            aux_fb_flags,
            aux_fb_control,
        }
    }

    fn masked_completion(c: M5StageCompletion) -> M5StageCompletion {
        let M5StageCompletion {
            stamp_addresses,
            stamp: _,
            queue_index,
            ordinal: _,
            has_wait: _,
            completion: _,
            key: _,
        } = c;
        M5StageCompletion {
            stamp_addresses,
            stamp: 0,
            queue_index,
            ordinal: 0,
            has_wait: false,
            completion: 0,
            key: 0,
        }
    }

    fn masked_linked_3d(l: M5TaLinked3d) -> M5TaLinked3d {
        let M5TaLinked3d {
            queue_index,
            stamp: _,
            flag: _,
            completion: _,
        } = l;
        M5TaLinked3d {
            queue_index,
            stamp: 0,
            flag: 0,
            completion: 0,
        }
    }

    fn masked_inputs(i: &M5RenderCommandInputs) -> M5RenderCommandInputs {
        let M5RenderCommandInputs {
            context_id,
            scheduler_record: _,
            ta,
            fragment,
        } = *i;
        let M5TaCommandFields {
            sequence: _,
            completion: ta_completion,
            pb_slot,
            ta_word_a,
            pb_state,
            pm_scene: _,
            scene_end_va,
            ta_word_b,
            ta_word_e,
            context_token: ta_context_token,
            tail_descriptor: ta_tail_descriptor,
            resolved_tail_value: _,
            tpc_va,
            tpc_size,
            linked_3d,
            ta_word_c,
            ta_word_d,
            deflake_state_va: _,
            stage_flag_a: ta_stage_flag_a,
            predecessor_id: _,
            stage_word_a: ta_stage_word_a,
            stage_word_b: ta_stage_word_b,
            timestamp_va: _,
            diagnostic_ta_timestamp_upper: _,
            ta_pair_a,
            timestamp_counts: ta_timestamp_counts,
            ta_word_f,
            shifted_usage_hint: _,
            uma_state: ta_uma_state,
            tail_flag: ta_tail_flag,
            pb_growth_request,
            shader_write_class,
            policy,
            extra: ta_extra,
        } = ta;
        let M53dCommandFields {
            sequence: _,
            completion: frag_completion,
            pass: _,
            context_token: frag_context_token,
            tail_descriptor: frag_tail_descriptor,
            resolved_tail_value: frag_resolved_tail_value,
            fragment_word_l,
            fragment_flag_a,
            short_partial_programs,
            tail_flag: frag_tail_flag,
            pm_state,
            pm_scene: _,
            scene_end_va: frag_scene_end_va,
            tilemap_va: _,
            msaa_control,
            fragment_word_a,
            sample_count,
            utile_grid,
            merge_bounds,
            fragment_word_b,
            tile_count,
            depth_bias_va: _,
            scissor_va: _,
            occlusion_query_va: _,
            fragment_word_c,
            mut binding_pairs,
            depth_dimensions,
            depth_va,
            depth_va_pair,
            stencil_va,
            stencil_va_pair,
            fragment_word_d,
            fragment_word_e,
            depth_stride,
            stencil_stride,
            depth_compression_va,
            depth_compression_stride,
            stencil_compression_va,
            stencil_compression_stride,
            sample_aux_flags,
            size_aux_control,
            eot_program,
            partial_eot_program,
            fragment_word_f,
            fragment_word_g,
            fragment_word_h,
            fragment_word_i,
            zs_clear_values: _,
            fragment_word_j,
            fragment_word_k,
            sample_size,
            fragment_pass_flag,
            fragment_word_n,
            fragment_flag_c,
            stage_flag_a: frag_stage_flag_a,
            predecessor_id: _,
            stage_word_a: frag_stage_word_a,
            stage_word_b: frag_stage_word_b,
            fragment_pair_a,
            timestamp_counts: frag_timestamp_counts,
            fragment_word_m,
            uma_state: frag_uma_state,
            timestamp_va: _,
            empty_tile_flags,
            fragment_flag_b,
            extra: frag_extra,
        } = fragment;
        binding_pairs[18][1] = 0;
        binding_pairs[21][1] = 0;
        M5RenderCommandInputs {
            context_id,
            scheduler_record: 0,
            ta: M5TaCommandFields {
                sequence: 0,
                completion: Self::masked_completion(ta_completion),
                pb_slot,
                ta_word_a,
                pb_state,
                pm_scene: 0,
                scene_end_va,
                ta_word_b,
                ta_word_e,
                context_token: ta_context_token,
                tail_descriptor: ta_tail_descriptor,
                resolved_tail_value: 0,
                tpc_va,
                tpc_size,
                linked_3d: Self::masked_linked_3d(linked_3d),
                ta_word_c,
                ta_word_d,
                deflake_state_va: 0,
                stage_flag_a: ta_stage_flag_a,
                predecessor_id: 0,
                stage_word_a: ta_stage_word_a,
                stage_word_b: ta_stage_word_b,
                timestamp_va: 0,
                diagnostic_ta_timestamp_upper: 0,
                ta_pair_a,
                timestamp_counts: ta_timestamp_counts,
                ta_word_f,
                shifted_usage_hint: 0,
                uma_state: ta_uma_state,
                tail_flag: ta_tail_flag,
                pb_growth_request,
                shader_write_class,
                policy,
                extra: ta_extra,
            },
            fragment: M53dCommandFields {
                sequence: 0,
                completion: Self::masked_completion(frag_completion),
                pass: 0,
                context_token: frag_context_token,
                tail_descriptor: frag_tail_descriptor,
                // Key presence (`Some` vs `None`); value is patched when `Some`.
                resolved_tail_value: frag_resolved_tail_value.map(|_| 0),
                fragment_word_l,
                fragment_flag_a,
                short_partial_programs,
                tail_flag: frag_tail_flag,
                pm_state,
                pm_scene: 0,
                scene_end_va: frag_scene_end_va,
                tilemap_va: 0,
                msaa_control,
                fragment_word_a,
                sample_count,
                utile_grid,
                merge_bounds,
                fragment_word_b,
                tile_count,
                depth_bias_va: 0,
                scissor_va: 0,
                occlusion_query_va: 0,
                fragment_word_c,
                binding_pairs,
                depth_dimensions,
                depth_va,
                depth_va_pair,
                stencil_va,
                stencil_va_pair,
                fragment_word_d,
                fragment_word_e,
                depth_stride,
                stencil_stride,
                depth_compression_va,
                depth_compression_stride,
                stencil_compression_va,
                stencil_compression_stride,
                sample_aux_flags,
                size_aux_control,
                eot_program: [eot_program[0], 0],
                partial_eot_program: [partial_eot_program[0], 0],
                fragment_word_f,
                fragment_word_g,
                fragment_word_h,
                fragment_word_i,
                zs_clear_values: 0,
                fragment_word_j,
                fragment_word_k,
                sample_size,
                fragment_pass_flag,
                fragment_word_n,
                fragment_flag_c,
                stage_flag_a: frag_stage_flag_a,
                predecessor_id: 0,
                stage_word_a: frag_stage_word_a,
                stage_word_b: frag_stage_word_b,
                fragment_pair_a,
                timestamp_counts: frag_timestamp_counts,
                fragment_word_m,
                uma_state: frag_uma_state,
                timestamp_va: [0; 2],
                empty_tile_flags,
                fragment_flag_b,
                extra: frag_extra,
            },
        }
    }

    /// Compares a stored masked `M5RenderCommandInputs` against a live one
    /// without materializing a ~1 KiB masked copy on the stack.
    fn inputs_equal(stored: &M5RenderCommandInputs, live: &M5RenderCommandInputs) -> bool {
        let M5RenderCommandInputs {
            context_id,
            scheduler_record: _,
            ref ta,
            ref fragment,
        } = *live;
        if stored.context_id != context_id {
            return false;
        }
        let M5TaCommandFields {
            sequence: _,
            completion: ta_completion,
            pb_slot,
            ta_word_a,
            pb_state,
            pm_scene: _,
            scene_end_va,
            ta_word_b,
            ta_word_e,
            context_token: ta_context_token,
            tail_descriptor: ta_tail_descriptor,
            resolved_tail_value: _,
            tpc_va,
            tpc_size,
            linked_3d,
            ta_word_c,
            ta_word_d,
            deflake_state_va: _,
            stage_flag_a: ta_stage_flag_a,
            predecessor_id: _,
            stage_word_a: ta_stage_word_a,
            stage_word_b: ta_stage_word_b,
            timestamp_va: _,
            diagnostic_ta_timestamp_upper: _,
            ta_pair_a,
            timestamp_counts: ta_timestamp_counts,
            ta_word_f,
            shifted_usage_hint: _,
            uma_state: ta_uma_state,
            tail_flag: ta_tail_flag,
            pb_growth_request,
            shader_write_class,
            policy,
            extra: ta_extra,
        } = *ta;
        let st = &stored.ta;
        if st.completion != Self::masked_completion(ta_completion)
            || st.pb_slot != pb_slot
            || st.ta_word_a != ta_word_a
            || st.pb_state != pb_state
            || st.scene_end_va != scene_end_va
            || st.ta_word_b != ta_word_b
            || st.ta_word_e != ta_word_e
            || st.context_token != ta_context_token
            || st.tail_descriptor != ta_tail_descriptor
            || st.tpc_va != tpc_va
            || st.tpc_size != tpc_size
            || st.linked_3d != Self::masked_linked_3d(linked_3d)
            || st.ta_word_c != ta_word_c
            || st.ta_word_d != ta_word_d
            || st.stage_flag_a != ta_stage_flag_a
            || st.stage_word_a != ta_stage_word_a
            || st.stage_word_b != ta_stage_word_b
            || st.ta_pair_a != ta_pair_a
            || st.timestamp_counts != ta_timestamp_counts
            || st.ta_word_f != ta_word_f
            || st.uma_state != ta_uma_state
            || st.tail_flag != ta_tail_flag
            || st.pb_growth_request != pb_growth_request
            || st.shader_write_class != shader_write_class
            || st.policy != policy
            || st.extra != ta_extra
        {
            return false;
        }
        let M53dCommandFields {
            sequence: _,
            completion: frag_completion,
            pass: _,
            context_token: frag_context_token,
            tail_descriptor: frag_tail_descriptor,
            resolved_tail_value: frag_resolved_tail_value,
            fragment_word_l,
            fragment_flag_a,
            short_partial_programs,
            tail_flag: frag_tail_flag,
            pm_state,
            pm_scene: _,
            scene_end_va: frag_scene_end_va,
            tilemap_va: _,
            msaa_control,
            fragment_word_a,
            sample_count,
            utile_grid,
            merge_bounds,
            fragment_word_b,
            tile_count,
            depth_bias_va: _,
            scissor_va: _,
            occlusion_query_va: _,
            fragment_word_c,
            ref binding_pairs,
            depth_dimensions,
            depth_va,
            depth_va_pair,
            stencil_va,
            stencil_va_pair,
            fragment_word_d,
            fragment_word_e,
            depth_stride,
            stencil_stride,
            depth_compression_va,
            depth_compression_stride,
            stencil_compression_va,
            stencil_compression_stride,
            sample_aux_flags,
            size_aux_control,
            eot_program,
            partial_eot_program,
            fragment_word_f,
            fragment_word_g,
            fragment_word_h,
            fragment_word_i,
            zs_clear_values: _,
            fragment_word_j,
            fragment_word_k,
            sample_size,
            fragment_pass_flag,
            fragment_word_n,
            fragment_flag_c,
            stage_flag_a: frag_stage_flag_a,
            predecessor_id: _,
            stage_word_a: frag_stage_word_a,
            stage_word_b: frag_stage_word_b,
            fragment_pair_a,
            timestamp_counts: frag_timestamp_counts,
            fragment_word_m,
            uma_state: frag_uma_state,
            timestamp_va: _,
            empty_tile_flags,
            fragment_flag_b,
            extra: frag_extra,
        } = *fragment;
        let sf = &stored.fragment;
        if sf.completion != Self::masked_completion(frag_completion)
            || sf.context_token != frag_context_token
            || sf.tail_descriptor != frag_tail_descriptor
            || sf.resolved_tail_value.is_some() != frag_resolved_tail_value.is_some()
            || sf.fragment_word_l != fragment_word_l
            || sf.fragment_flag_a != fragment_flag_a
            || sf.short_partial_programs != short_partial_programs
            || sf.tail_flag != frag_tail_flag
            || sf.pm_state != pm_state
            || sf.scene_end_va != frag_scene_end_va
            || sf.msaa_control != msaa_control
            || sf.fragment_word_a != fragment_word_a
            || sf.sample_count != sample_count
            || sf.utile_grid != utile_grid
            || sf.merge_bounds != merge_bounds
            || sf.fragment_word_b != fragment_word_b
            || sf.tile_count != tile_count
            || sf.fragment_word_c != fragment_word_c
            || sf.depth_dimensions != depth_dimensions
            || sf.depth_va != depth_va
            || sf.depth_va_pair != depth_va_pair
            || sf.stencil_va != stencil_va
            || sf.stencil_va_pair != stencil_va_pair
            || sf.fragment_word_d != fragment_word_d
            || sf.fragment_word_e != fragment_word_e
            || sf.depth_stride != depth_stride
            || sf.stencil_stride != stencil_stride
            || sf.depth_compression_va != depth_compression_va
            || sf.depth_compression_stride != depth_compression_stride
            || sf.stencil_compression_va != stencil_compression_va
            || sf.stencil_compression_stride != stencil_compression_stride
            || sf.sample_aux_flags != sample_aux_flags
            || sf.size_aux_control != size_aux_control
            || sf.eot_program[0] != eot_program[0]
            || sf.partial_eot_program[0] != partial_eot_program[0]
            || sf.fragment_word_f != fragment_word_f
            || sf.fragment_word_g != fragment_word_g
            || sf.fragment_word_h != fragment_word_h
            || sf.fragment_word_i != fragment_word_i
            || sf.fragment_word_j != fragment_word_j
            || sf.fragment_word_k != fragment_word_k
            || sf.sample_size != sample_size
            || sf.fragment_pass_flag != fragment_pass_flag
            || sf.fragment_word_n != fragment_word_n
            || sf.fragment_flag_c != fragment_flag_c
            || sf.stage_flag_a != frag_stage_flag_a
            || sf.stage_word_a != frag_stage_word_a
            || sf.stage_word_b != frag_stage_word_b
            || sf.fragment_pair_a != fragment_pair_a
            || sf.timestamp_counts != frag_timestamp_counts
            || sf.fragment_word_m != fragment_word_m
            || sf.uma_state != frag_uma_state
            || sf.empty_tile_flags != empty_tile_flags
            || sf.fragment_flag_b != fragment_flag_b
            || sf.extra != frag_extra
        {
            return false;
        }
        // Check binding_pairs: slots 18 and 21 patch `[1]` (USC program VA).
        sf.binding_pairs[..18] == binding_pairs[..18]
            && sf.binding_pairs[18][0] == binding_pairs[18][0]
            && sf.binding_pairs[19..21] == binding_pairs[19..21]
            && sf.binding_pairs[21][0] == binding_pairs[21][0]
            && sf.binding_pairs[22] == binding_pairs[22]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    Empty,
    Pending,
    Admitted,
    Rejected,
}

/// Byte offsets of per-render 64-bit register values inside the encoded TA command.
#[derive(Clone, Copy)]
struct TaOffsets {
    tilemap: [u16; 2],
    heapmeta: [u16; 2],
    deflake_stream: [u16; 3],
    deflake_aux: [u16; 2],
    deflake: u16,
    vdm: u16,
    layermeta: [u16; 2],
    pm_scratch: [u16; 2],
    pm_metric: u16,
    ids: [u16; 3],
    key: [u16; 3],
    ta_status: u16,
}

/// Byte offsets of per-render 64-bit register values in the partial fragment programs.
#[derive(Clone, Copy)]
struct PartialOffsets {
    store_eot_va: u16,
    store_pipeline_2: Option<u16>,
    resume_eot_va: u16,
    resume_pipeline_2: Option<u16>,
    resume_bg_va: u16,
    resume_stencil: u16,
    load_bg_va: u16,
    load_stencil: u16,
    load_pipeline_2: Option<u16>,
}

/// Byte offsets of per-render 64-bit register values inside the encoded fragment command.
#[derive(Clone, Copy)]
struct FragOffsets {
    eot_va: u16,
    store_pipeline_2: Option<u16>,
    bg_va: u16,
    heapmeta: u16,
    scissor: Option<u16>,
    depth_bias: Option<u16>,
    depth_clear: u16,
    stencil_clear: u16,
    occlusion: u16,
    tilemap: u16,
    layermeta: u16,
    aux_fb: [u16; 2],
    ids: [u16; 3],
    pm_scratch: u16,
    key: [u16; 2],
    frag_status: u16,
    partial: Option<PartialOffsets>,
}

#[inline(always)]
fn reg_val_offset(base: u32, idx: usize) -> Option<u16> {
    let byte_off = (base as usize).checked_add(idx * REGISTER_BYTES + 4)?;
    u16::try_from(byte_off).ok()
}

#[inline(always)]
fn set_first(slot: &mut Option<u16>, base: u32, idx: usize) -> Option<()> {
    if slot.is_none() {
        *slot = Some(reg_val_offset(base, idx)?);
    }
    Some(())
}

impl TaOffsets {
    fn discover(entries: &[RegisterWrite]) -> Option<Self> {
        let base = M5_TA_PROGRAM_OFFSET;
        let mut tilemap_0 = None;
        let mut tilemap_1 = None;
        let mut heapmeta_0 = None;
        let mut heapmeta_1 = None;
        let mut deflake_stream_0 = None;
        let mut deflake_stream_1 = None;
        let mut deflake_stream_2 = None;
        let mut deflake_aux_0 = None;
        let mut deflake_aux_1 = None;
        let mut deflake = None;
        let mut vdm = None;
        let mut layermeta_0 = None;
        let mut layermeta_1 = None;
        let mut pm_scratch_0 = None;
        let mut pm_scratch_1 = None;
        let mut pm_metric = None;
        let mut ids_0 = None;
        let mut ids_1 = None;
        let mut ids_2 = None;
        let mut key_0 = None;
        let mut key_1 = None;
        let mut key_2 = None;
        let mut ta_status = None;

        for (idx, w) in entries.iter().enumerate() {
            match w.reg {
                0x1c039 => set_first(&mut tilemap_0, base, idx)?,
                0x1c9c8 => set_first(&mut tilemap_1, base, idx)?,
                0x1c031 => set_first(&mut heapmeta_0, base, idx)?,
                0x1c9c0 => set_first(&mut heapmeta_1, base, idx)?,
                0x10111 => set_first(&mut deflake_stream_0, base, idx)?,
                0x1c9b0 => set_first(&mut deflake_stream_1, base, idx)?,
                0x1c880 => {
                    if vdm.is_none() {
                        vdm = Some(reg_val_offset(base, idx)?);
                    } else if deflake_stream_2.is_none() {
                        deflake_stream_2 = Some(reg_val_offset(base, idx)?);
                    }
                }
                0x10119 => set_first(&mut deflake_aux_0, base, idx)?,
                0x1c9b8 => set_first(&mut deflake_aux_1, base, idx)?,
                0x1c950 => set_first(&mut deflake, base, idx)?,
                0x1c079 => set_first(&mut layermeta_0, base, idx)?,
                0x1c9d8 => set_first(&mut layermeta_1, base, idx)?,
                0x1ca30 => set_first(&mut pm_scratch_0, base, idx)?,
                0x16c39 => set_first(&mut pm_scratch_1, base, idx)?,
                0x1c910 => set_first(&mut pm_metric, base, idx)?,
                0x1ca10 => set_first(&mut ids_0, base, idx)?,
                0x014a1 => set_first(&mut ids_1, base, idx)?,
                0x0a349 => set_first(&mut ids_2, base, idx)?,
                0x10209 => set_first(&mut key_0, base, idx)?,
                0x1c9f0 => set_first(&mut key_1, base, idx)?,
                0x14320 => set_first(&mut key_2, base, idx)?,
                0x14318 => set_first(&mut ta_status, base, idx)?,
                _ => {}
            }
        }

        Some(Self {
            tilemap: [tilemap_0?, tilemap_1?],
            heapmeta: [heapmeta_0?, heapmeta_1?],
            deflake_stream: [deflake_stream_0?, deflake_stream_1?, deflake_stream_2?],
            deflake_aux: [deflake_aux_0?, deflake_aux_1?],
            deflake: deflake?,
            vdm: vdm?,
            layermeta: [layermeta_0?, layermeta_1?],
            pm_scratch: [pm_scratch_0?, pm_scratch_1?],
            pm_metric: pm_metric?,
            ids: [ids_0?, ids_1?, ids_2?],
            key: [key_0?, key_1?, key_2?],
            ta_status: ta_status?,
        })
    }
}

impl FragOffsets {
    fn discover(workspace: &Workspace, short_partial: bool) -> Option<Self> {
        let m = &workspace.fragment[..workspace.fragment_count];
        let mb = M5_3D_PROGRAM_OFFSETS[0];
        let partial = if short_partial {
            None
        } else {
            let sb = M5_3D_PROGRAM_OFFSETS[1];
            let rb = M5_3D_PROGRAM_OFFSETS[2];
            let lb = M5_3D_PROGRAM_OFFSETS[3];
            let (mut store_eot_va, mut store_pipeline_2) = (None, None);
            for (idx, w) in workspace.store[..workspace.store_count].iter().enumerate() {
                match w.reg {
                    0x15381 => set_first(&mut store_eot_va, sb, idx)?,
                    0x153b9 => set_first(&mut store_pipeline_2, sb, idx)?,
                    _ => {}
                }
            }
            let (mut resume_eot_va, mut resume_pipeline_2, mut resume_bg_va, mut resume_stencil) =
                (None, None, None, None);
            for (idx, w) in workspace.resume[..workspace.resume_count].iter().enumerate() {
                match w.reg {
                    0x15381 => set_first(&mut resume_eot_va, rb, idx)?,
                    0x153b9 => set_first(&mut resume_pipeline_2, rb, idx)?,
                    0x15371 => set_first(&mut resume_bg_va, rb, idx)?,
                    0x15309 => set_first(&mut resume_stencil, rb, idx)?,
                    _ => {}
                }
            }
            let (mut load_bg_va, mut load_stencil, mut load_pipeline_2) = (None, None, None);
            for (idx, w) in workspace.load[..workspace.load_count].iter().enumerate() {
                match w.reg {
                    0x15371 => set_first(&mut load_bg_va, lb, idx)?,
                    0x15309 => set_first(&mut load_stencil, lb, idx)?,
                    0x153b9 => set_first(&mut load_pipeline_2, lb, idx)?,
                    _ => {}
                }
            }
            Some(PartialOffsets {
                store_eot_va: store_eot_va?,
                store_pipeline_2,
                resume_eot_va: resume_eot_va?,
                resume_pipeline_2,
                resume_bg_va: resume_bg_va?,
                resume_stencil: resume_stencil?,
                load_bg_va: load_bg_va?,
                load_stencil: load_stencil?,
                load_pipeline_2,
            })
        };

        let mut eot_va = None;
        let mut store_pipeline_2 = None;
        let mut bg_va = None;
        let mut heapmeta = None;
        let mut scissor = None;
        let mut depth_bias = None;
        let mut depth_clear = None;
        let mut stencil_clear = None;
        let mut occlusion = None;
        let mut tilemap = None;
        let mut layermeta = None;
        let mut aux_fb_0 = None;
        let mut aux_fb_1 = None;
        let mut ids_0 = None;
        let mut ids_1 = None;
        let mut ids_2 = None;
        let mut pm_scratch = None;
        let mut key_0 = None;
        let mut key_1 = None;
        let mut frag_status = None;

        for (idx, w) in m.iter().enumerate() {
            match w.reg {
                0x15381 => set_first(&mut eot_va, mb, idx)?,
                0x153b9 => set_first(&mut store_pipeline_2, mb, idx)?,
                0x15371 => set_first(&mut bg_va, mb, idx)?,
                0x16098 => set_first(&mut heapmeta, mb, idx)?,
                0x15109 => set_first(&mut scissor, mb, idx)?,
                0x15101 => set_first(&mut depth_bias, mb, idx)?,
                0x15301 => set_first(&mut depth_clear, mb, idx)?,
                0x15309 => set_first(&mut stencil_clear, mb, idx)?,
                0x15311 => set_first(&mut occlusion, mb, idx)?,
                0x16429 => set_first(&mut tilemap, mb, idx)?,
                0x16060 => set_first(&mut layermeta, mb, idx)?,
                0x16461 => set_first(&mut aux_fb_0, mb, idx)?,
                0x16090 => set_first(&mut aux_fb_1, mb, idx)?,
                0x160e0 => set_first(&mut ids_0, mb, idx)?,
                0x01499 => set_first(&mut ids_1, mb, idx)?,
                0x0a341 => set_first(&mut ids_2, mb, idx)?,
                0x1ca28 => set_first(&mut pm_scratch, mb, idx)?,
                0x10211 => set_first(&mut key_0, mb, idx)?,
                0x10420 => set_first(&mut key_1, mb, idx)?,
                0x14080 => set_first(&mut frag_status, mb, idx)?,
                _ => {}
            }
        }

        Some(Self {
            eot_va: eot_va?,
            store_pipeline_2,
            bg_va: bg_va?,
            heapmeta: heapmeta?,
            scissor,
            depth_bias,
            depth_clear: depth_clear?,
            stencil_clear: stencil_clear?,
            occlusion: occlusion?,
            tilemap: tilemap?,
            layermeta: layermeta?,
            aux_fb: [aux_fb_0?, aux_fb_1?],
            ids: [ids_0?, ids_1?, ids_2?],
            pm_scratch: pm_scratch?,
            key: [key_0?, key_1?],
            frag_status: frag_status?,
            partial,
        })
    }
}

#[inline(always)]
fn put8(out: &mut [u8], offset: usize, value: u8) {
    out[offset] = value;
}

#[inline(always)]
fn put32(out: &mut [u8], offset: usize, value: u32) {
    out[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
}

#[inline(always)]
fn put64(out: &mut [u8], offset: usize, value: u64) {
    out[offset..offset + 8].copy_from_slice(&value.to_le_bytes());
}

struct TemplateEntry {
    state: State,
    generation: u64,
    last_used: u64,
    key: MaybeUninit<Key>,
    ta_off: MaybeUninit<TaOffsets>,
    frag_off: MaybeUninit<FragOffsets>,
    register_counts: [u16; 5],
    kick_flags: StageKickFlags,
    common26: bool,
    ta: [u8; M5_TA_COMMAND_BYTES],
    fragment: [u8; M5_3D_COMMAND_BYTES],
}

impl TemplateEntry {
    fn new_box() -> Result<KVBox<Self>> {
        let mut storage = KVBox::<Self>::new_uninit(GFP_KERNEL)?;
        // SAFETY: Zero all byte buffers and integer metadata, then explicitly
        // initialize the non-Zeroable `State` enum.
        unsafe {
            let ptr = storage.as_mut_ptr();
            core::ptr::write_bytes(ptr, 0, 1);
            core::ptr::addr_of_mut!((*ptr).state).write(State::Empty);
            Ok(storage.assume_init())
        }
    }

    fn capture(
        &mut self,
        generation: u64,
        last_used: u64,
        args: &RenderArgs<'_>,
        controls: &M5RenderControls,
        extra: TaExtra,
        dispatch: FragmentDispatch,
        inputs: &M5RenderCommandInputs,
        workspace: &Workspace,
        encoded: &EncodedRender,
    ) -> bool {
        let short_partial = inputs.fragment.short_partial_programs & 1 != 0;
        let (Some(ta_off), Some(frag_off)) = (
            TaOffsets::discover(workspace.ta.registers()),
            FragOffsets::discover(workspace, short_partial),
        ) else {
            self.state = State::Empty;
            return false;
        };
        if encoded.register_counts[0] < 3 || encoded.register_counts[1] < 4 {
            self.state = State::Empty;
            return false;
        }
        self.ta.copy_from_slice(&workspace.encoded_ta);
        self.fragment.copy_from_slice(&workspace.encoded_fragment);
        Key::write_into(&mut self.key, args, controls, extra, dispatch, inputs);
        self.ta_off.write(ta_off);
        self.frag_off.write(frag_off);
        self.register_counts = encoded.register_counts;
        self.kick_flags = encoded.kick_flags;
        self.common26 = controls.board.graph.is_common26();
        self.generation = generation;
        self.last_used = last_used;
        self.state = State::Pending;
        true
    }
}

/// Heap-backed multi-entry template cache for one M5 render pair.
pub(crate) struct TemplateSlot {
    next_generation: u64,
    use_clock: u64,
    last_hit: u8,
    occupied_mask: u128,
    tags: [u64; TEMPLATE_CACHE_ENTRIES],
    slot_gen: [u64; RING_SLOTS_MAX],
    verify_ta: [u8; M5_TA_COMMAND_BYTES],
    verify_fragment: [u8; M5_3D_COMMAND_BYTES],
    entries: [Option<KVBox<TemplateEntry>>; TEMPLATE_CACHE_ENTRIES],
}

impl TemplateSlot {
    /// Allocates an empty heap-backed template cache without placing command
    /// buffers on the submit stack or eagerly allocating unused entry slots.
    pub(crate) fn new_box() -> Result<KVBox<Self>> {
        let mut storage = KVBox::<Self>::new_uninit(GFP_KERNEL)?;
        // SAFETY: Zero scalar fields and verify buffers, then initialize `entries`
        // to `None` explicitly without relying on Option niche bit-patterns.
        unsafe {
            let ptr = storage.as_mut_ptr();
            core::ptr::write_bytes(ptr, 0, 1);
            core::ptr::addr_of_mut!((*ptr).entries)
                .write([const { None }; TEMPLATE_CACHE_ENTRIES]);
            Ok(storage.assume_init())
        }
    }

    #[inline]
    fn bump_clock(&mut self) -> u64 {
        self.use_clock = self.use_clock.wrapping_add(1).max(1);
        self.use_clock
    }

    #[inline]
    fn next_gen(&mut self) -> u64 {
        self.next_generation = self.next_generation.wrapping_add(1).max(1);
        self.next_generation
    }

    #[inline]
    fn clear_entry(&mut self, idx: usize) {
        if let Some(entry) = self.entries[idx].as_deref_mut() {
            entry.state = State::Empty;
            entry.generation = 0;
            entry.last_used = 0;
        }
        self.occupied_mask &= !(1u128 << idx);
        self.tags[idx] = 0;
    }

    #[inline]
    fn lookup(
        &self,
        tag: u64,
        args: &RenderArgs<'_>,
        controls: &M5RenderControls,
        extra: TaExtra,
        dispatch: FragmentDispatch,
        inputs: &M5RenderCommandInputs,
    ) -> Option<usize> {
        let last = usize::from(self.last_hit);
        if (self.occupied_mask & (1u128 << last)) != 0 && self.tags[last] == tag {
            if let Some(entry) = self.entries[last].as_deref() {
                // SAFETY: `key` is initialized whenever bit `last` is set in `occupied_mask`.
                if unsafe {
                    entry
                        .key
                        .assume_init_ref()
                        .matches(args, controls, extra, dispatch, inputs)
                } {
                    return Some(last);
                }
            }
        }
        let mut mask = self.occupied_mask & !(1u128 << last);
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if self.tags[idx] == tag {
                if let Some(entry) = self.entries[idx].as_deref() {
                    // SAFETY: `key` is initialized whenever bit `idx` is set in `occupied_mask`.
                    if unsafe {
                        entry
                            .key
                            .assume_init_ref()
                            .matches(args, controls, extra, dispatch, inputs)
                    } {
                        return Some(idx);
                    }
                }
            }
        }
        None
    }

    fn select_victim(&mut self) -> Option<usize> {
        let valid = if TEMPLATE_CACHE_ENTRIES == 128 {
            u128::MAX
        } else {
            (1u128 << TEMPLATE_CACHE_ENTRIES) - 1
        };
        let free = !self.occupied_mask & valid;
        if free != 0 {
            let mut f = free;
            while f != 0 {
                let idx = f.trailing_zeros() as usize;
                f &= f - 1;
                if self.entries[idx].is_some() {
                    return Some(idx);
                }
            }
            let idx = free.trailing_zeros() as usize;
            if let Ok(boxed) = TemplateEntry::new_box() {
                self.entries[idx] = Some(boxed);
                return Some(idx);
            }
        }
        let mut victim = None;
        let mut oldest = u64::MAX;
        let mut mask = self.occupied_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if let Some(entry) = self.entries[idx].as_deref() {
                if entry.last_used <= oldest {
                    oldest = entry.last_used;
                    victim = Some(idx);
                }
            }
        }
        victim
    }

    /// Patches per-render fields into `ta` and `frag` using write-only stores
    /// (safe for write-combined command mappings), validating every fallible
    /// input before mutating either buffer.
    #[inline(never)]
    fn patch(
        ta_off: &TaOffsets,
        frag_off: &FragOffsets,
        register_counts: [u16; 5],
        kick_flags: StageKickFlags,
        common26: bool,
        ta: &mut [u8; M5_TA_COMMAND_BYTES],
        frag: &mut [u8; M5_3D_COMMAND_BYTES],
        low: u64,
        args: &RenderArgs<'_>,
        controls: &M5RenderControls,
        inputs: &M5RenderCommandInputs,
    ) -> Result<EncodedRender> {
        let p = args.pass;
        let r = args.resources;

        // Pre-validate every fallible derivation before mutating storage.
        let fragment_low = low.checked_add(FRAGMENT_OFFSET as u64).ok_or(EINVAL)?;
        fragment_low
            .checked_add(M5_3D_COMMAND_BYTES as u64)
            .ok_or(EINVAL)?;
        if inputs.context_id != u32::from(r.context_id) {
            return Err(EINVAL);
        }
        let ta_prog_va = low
            .checked_add(u64::from(M5_TA_PROGRAM_OFFSET))
            .ok_or(EINVAL)?;
        let frag_prog_va = [
            fragment_low
                .checked_add(u64::from(M5_3D_PROGRAM_OFFSETS[0]))
                .ok_or(EINVAL)?,
            fragment_low
                .checked_add(u64::from(M5_3D_PROGRAM_OFFSETS[1]))
                .ok_or(EINVAL)?,
            fragment_low
                .checked_add(u64::from(M5_3D_PROGRAM_OFFSETS[2]))
                .ok_or(EINVAL)?,
            fragment_low
                .checked_add(u64::from(M5_3D_PROGRAM_OFFSETS[3]))
                .ok_or(EINVAL)?,
        ];
        let ta_rce_count = u8::try_from(register_counts[0].checked_sub(3).ok_or(EINVAL)?)
            .map_err(|_| EINVAL)?;
        let frag_rce_counts = [
            u8::try_from(register_counts[1].checked_sub(4).ok_or(EINVAL)?).map_err(|_| EINVAL)?,
            u8::try_from(register_counts[2]).map_err(|_| EINVAL)?,
            u8::try_from(register_counts[3]).map_err(|_| EINVAL)?,
            u8::try_from(register_counts[4]).map_err(|_| EINVAL)?,
        ];
        let ta_rce = [
            Some(RegisterArrayBinding::new(ta_prog_va, ta_rce_count)?),
            None,
            None,
            None,
        ];
        let frag_rce = [
            Some(RegisterArrayBinding::new(frag_prog_va[0], frag_rce_counts[0])?),
            Some(RegisterArrayBinding::new(frag_prog_va[1], frag_rce_counts[1])?),
            Some(RegisterArrayBinding::new(frag_prog_va[2], frag_rce_counts[2])?),
            Some(RegisterArrayBinding::new(frag_prog_va[3], frag_rce_counts[3])?),
        ];

        let tilemap = render::user_offset(r.tilemap_va)?;
        let layermeta = render::user_offset(r.layermeta_va)?;
        let heapmeta_raw = render::user_offset(r.heapmeta_va)?;
        let heapmeta = heapmeta_raw | (1 << 63);
        let deflake_base = render::user_offset(r.deflake_va)?;
        let deflake_u32 = render::user_offset32(r.deflake_va)?;
        let _ = render::user_offset32(offset_va(r.deflake_va, 0x20)?)?;
        let _ = render::user_offset32(offset_va(r.deflake_va, 0x2a0)?)?;
        let store = ContextStore::selected(controls.board);
        let deflake_stream = deflake_base
            .checked_add(store.stream as u64)
            .ok_or(EINVAL)?;
        let deflake_aux = deflake_base
            .checked_add(store.auxiliary as u64)
            .ok_or(EINVAL)?;
        let vdm = render::user_offset(p.vdm_va)?;
        if vdm >= render::VDM_OFFSET_LIMIT {
            return Err(EINVAL);
        }
        let usc = |off: u32| offset_va(p.usc_base, u64::from(off & !render::USC_OFFSET_TAG_MASK));
        let bg_va = usc(p.bg.offset)?;
        let partial_bg_va = usc(p.partial_bg.offset)?;
        let eot_va = usc(p.eot_offset)?;
        let partial_eot_va = usc(p.partial_eot_offset)?;
        let descriptor_value = render_tail::tiling_descriptor_value(
            inputs.ta.tail_descriptor,
            inputs.ta.shifted_usage_hint,
        )
        .ok_or(EINVAL)?;

        let ta_key = work_key(r.context_id, args.ta.state_word);
        let frag_key = work_key(r.context_id, args.fragment.state_word);
        let ta_ids = (u64::from(inputs.ta.predecessor_id) << 32)
            | u64::from(inputs.ta.completion.key as u32);
        let frag_ids = (u64::from(inputs.fragment.predecessor_id) << 32)
            | u64::from(inputs.fragment.completion.key as u32);
        let stencil_word = u64::from(p.stencil_clear | render::STENCIL_CLEAR_BASE);
        let ta_layermeta = if p.layers == 1 { heapmeta_raw } else { layermeta };
        let frag_layermeta = if p.layers == 1 {
            r.heapmeta_va
        } else {
            r.layermeta_va
        };
        let tail_shift = if common26 { 6 } else { 0 };

        // --- Patch TA command (pure writes only; safe on WriteCombined storage) ---
        let t = &inputs.ta;
        put64(ta, 0x04, t.sequence);
        put64(ta, 0x10, inputs.scheduler_record);
        put64(ta, 0x28, t.pm_scene);
        put64(ta, M5_TA_PROGRAM_OFFSET as usize + PROGRAM_AREA, ta_prog_va);

        put64(ta, usize::from(ta_off.tilemap[0]), tilemap);
        put64(ta, usize::from(ta_off.tilemap[1]), tilemap);
        put64(ta, usize::from(ta_off.heapmeta[0]), heapmeta);
        put64(ta, usize::from(ta_off.heapmeta[1]), heapmeta);
        put64(ta, usize::from(ta_off.deflake_stream[0]), deflake_stream);
        put64(ta, usize::from(ta_off.deflake_stream[1]), deflake_stream);
        put64(ta, usize::from(ta_off.deflake_stream[2]), deflake_stream);
        put64(ta, usize::from(ta_off.deflake_aux[0]), deflake_aux);
        put64(ta, usize::from(ta_off.deflake_aux[1]), deflake_aux);
        put64(ta, usize::from(ta_off.deflake), u64::from(deflake_u32) | (1 << 50));
        put64(ta, usize::from(ta_off.vdm), vdm);
        put64(ta, usize::from(ta_off.layermeta[0]), ta_layermeta);
        put64(ta, usize::from(ta_off.layermeta[1]), ta_layermeta);
        put64(ta, usize::from(ta_off.pm_scratch[0]), r.pm_scratch);
        put64(ta, usize::from(ta_off.pm_scratch[1]), r.pm_scratch);
        put64(ta, usize::from(ta_off.pm_metric), r.pm_metric);
        put64(ta, usize::from(ta_off.ids[0]), ta_ids);
        put64(ta, usize::from(ta_off.ids[1]), ta_ids);
        put64(ta, usize::from(ta_off.ids[2]), ta_ids);
        put64(ta, usize::from(ta_off.key[0]), ta_key);
        put64(ta, usize::from(ta_off.key[1]), ta_key);
        put64(ta, usize::from(ta_off.key[2]), ta_key);
        put64(ta, usize::from(ta_off.ta_status), r.ta_status_va | 1);

        put32(ta, 0x7a0, t.linked_3d.stamp);
        put32(ta, 0x7a4, u32::from(t.linked_3d.flag & 1));
        put64(ta, 0x7a8, t.linked_3d.completion & 0xff_ffff_ffff);
        let linked_pass = (t.linked_3d.completion >> 40) as u8;
        put8(ta, 0x7b0, linked_pass);
        put8(ta, 0x7b1, linked_pass);
        put64(ta, 0x7d6, t.deflake_state_va);
        put32(ta, 0x86e, t.predecessor_id);
        put32(ta, 0x8b6, t.completion.stamp);
        put32(ta, 0x8be, t.completion.ordinal);
        put32(ta, 0x8c2, u32::from(t.completion.has_wait));
        put64(ta, 0x8c6, t.completion.completion);
        put64(ta, 0x8ce, t.completion.key);
        put64(ta, 0x8fe, t.timestamp_va);
        put64(ta, 0x906, t.diagnostic_ta_timestamp_upper);
        put64(ta, 0x937 + tail_shift, descriptor_value);
        put64(ta, 0x93f + tail_shift, t.resolved_tail_value);

        // --- Patch Fragment command (pure writes only; safe on WriteCombined storage) ---
        let f = &inputs.fragment;
        put64(frag, 0x04, f.sequence);
        put64(frag, 0x20, inputs.scheduler_record);
        put64(frag, 0x30, f.pm_scene);
        put64(frag, 0x40, f.tilemap_va);
        put8(frag, 0x90, f.pass);
        for (off, va) in M5_3D_PROGRAM_OFFSETS.into_iter().zip(frag_prog_va) {
            put64(frag, off as usize + PROGRAM_AREA, va);
        }

        put64(frag, usize::from(frag_off.eot_va), eot_va);
        if let Some(off) = frag_off.store_pipeline_2 {
            put64(frag, usize::from(off), controls.store_pipeline_2);
        }
        put64(frag, usize::from(frag_off.bg_va), bg_va);
        put64(frag, usize::from(frag_off.heapmeta), r.heapmeta_va);
        if let Some(off) = frag_off.scissor {
            put64(frag, usize::from(off), p.scissor_va);
        }
        if let Some(off) = frag_off.depth_bias {
            put64(frag, usize::from(off), p.depth_bias_va);
        }
        put64(frag, usize::from(frag_off.depth_clear), u64::from(p.depth_clear));
        put64(frag, usize::from(frag_off.stencil_clear), stencil_word);
        put64(frag, usize::from(frag_off.occlusion), p.occlusion_query_va);
        put64(frag, usize::from(frag_off.tilemap), r.tilemap_va);
        put64(frag, usize::from(frag_off.layermeta), frag_layermeta);
        put64(frag, usize::from(frag_off.aux_fb[0]), r.aux_fb_va);
        put64(frag, usize::from(frag_off.aux_fb[1]), r.aux_fb_va);
        put64(frag, usize::from(frag_off.ids[0]), frag_ids);
        put64(frag, usize::from(frag_off.ids[1]), frag_ids);
        put64(frag, usize::from(frag_off.ids[2]), frag_ids);
        put64(frag, usize::from(frag_off.pm_scratch), r.pm_scratch);
        put64(frag, usize::from(frag_off.key[0]), frag_key);
        put64(frag, usize::from(frag_off.key[1]), frag_key);
        put64(frag, usize::from(frag_off.frag_status), r.fragment_status_va | 1);

        if let Some(po) = &frag_off.partial {
            put64(frag, usize::from(po.store_eot_va), partial_eot_va);
            if let Some(off) = po.store_pipeline_2 {
                put64(frag, usize::from(off), controls.partial_store_pipeline_2);
            }
            put64(frag, usize::from(po.resume_eot_va), partial_eot_va);
            if let Some(off) = po.resume_pipeline_2 {
                put64(frag, usize::from(off), controls.partial_store_pipeline_2);
            }
            put64(frag, usize::from(po.resume_bg_va), partial_bg_va);
            put64(frag, usize::from(po.resume_stencil), stencil_word);
            put64(frag, usize::from(po.load_bg_va), partial_bg_va);
            put64(frag, usize::from(po.load_stencil), stencil_word);
            if let Some(off) = po.load_pipeline_2 {
                put64(frag, usize::from(off), eot_va);
            }
        }

        put64(frag, 0x1d20, f.depth_bias_va);
        put64(frag, 0x1d30, f.scissor_va);
        put64(frag, 0x1d40, f.occlusion_query_va);
        put64(frag, 0x1d58 + 18 * 16 + 8, f.binding_pairs[18][1]);
        put64(frag, 0x1d58 + 21 * 16 + 8, f.binding_pairs[21][1]);
        put64(frag, 0x1f74 + 8, f.eot_program[1]);
        put64(frag, 0x1f94 + 8, f.partial_eot_program[1]);
        put64(frag, 0x1fa8, f.zs_clear_values);
        put32(frag, 0x2108, f.predecessor_id);
        put32(frag, 0x2150, f.completion.stamp);
        put32(frag, 0x2158, f.completion.ordinal);
        put32(frag, 0x215c, u32::from(f.completion.has_wait));
        put64(frag, 0x2160, f.completion.completion);
        put64(frag, 0x2168, f.completion.key);
        put64(frag, 0x2198, f.timestamp_va[0]);
        put64(frag, 0x21a0, f.timestamp_va[1]);
        if let Some(resolved) = f.resolved_tail_value {
            put64(frag, 0x21d9 + tail_shift, resolved);
        }

        Ok(EncodedRender {
            rce: [ta_rce, frag_rce],
            register_counts,
            kick_flags,
        })
    }
}

fn first_diff(a: &[u8], b: &[u8]) -> Option<u32> {
    a.iter()
        .zip(b.iter())
        .position(|(x, y)| x != y)
        .map(|pos| pos as u32)
}

fn split_storage(
    storage: &mut [u8],
) -> Result<(&mut [u8; M5_TA_COMMAND_BYTES], &mut [u8; M5_3D_COMMAND_BYTES])> {
    if storage.len() < COMMAND_STORAGE_BYTES {
        return Err(EINVAL);
    }
    let (ta, fragment) = storage.split_at_mut(FRAGMENT_OFFSET);
    Ok((
        (&mut ta[..M5_TA_COMMAND_BYTES])
            .try_into()
            .map_err(|_| EINVAL)?,
        (&mut fragment[..M5_3D_COMMAND_BYTES])
            .try_into()
            .map_err(|_| EINVAL)?,
    ))
}

/// Encodes an M5 render pair's commands into `storage` using `template`,
/// returning the kick bindings/flags and which encoding path ran.
pub(crate) fn encode(
    storage: &mut [u8],
    low: u64,
    records: usize,
    args: &RenderArgs<'_>,
    controls: &M5RenderControls,
    extra: TaExtra,
    dispatch: FragmentDispatch,
    inputs: &M5RenderCommandInputs,
    workspace: &mut Workspace,
    template: &mut TemplateSlot,
) -> Result<(EncodedRender, Path)> {
    if records == 0 || records > RING_SLOTS_MAX {
        return Err(EINVAL);
    }
    let (ta_storage, frag_storage) = split_storage(storage)?;
    let slot = args.ordinal as usize % records;
    let tag = Key::quick_tag(args, controls, inputs);
    let hit = template.lookup(tag, args, controls, extra, dispatch, inputs);

    let (encoded, path) = match hit {
        Some(idx) => {
            let now = template.bump_clock();
            template.last_hit = idx as u8;
            let (state, generation) = {
                let entry = template.entries[idx].as_deref_mut().ok_or(EINVAL)?;
                entry.last_used = now;
                (entry.state, entry.generation)
            };
            match state {
                State::Admitted => {
                    if template.slot_gen[slot] == generation {
                        // Slot already holds this template generation: patch
                        // dynamic fields in place using write-only stores.
                        let entry = template.entries[idx].as_deref().ok_or(EINVAL)?;
                        // SAFETY: Offsets are initialized while `state == State::Admitted`.
                        let (ta_off, frag_off) = unsafe {
                            (
                                entry.ta_off.assume_init_ref(),
                                entry.frag_off.assume_init_ref(),
                            )
                        };
                        match TemplateSlot::patch(
                            ta_off,
                            frag_off,
                            entry.register_counts,
                            entry.kick_flags,
                            entry.common26,
                            ta_storage,
                            frag_storage,
                            low,
                            args,
                            controls,
                            inputs,
                        ) {
                            Ok(encoded) => (encoded, Path::Patched),
                            Err(_) => {
                                template.slot_gen[slot] = 0;
                                template.clear_entry(idx);
                                let encoded = render_assembly::encode_to_workspace(
                                    low, args, controls, extra, dispatch, inputs, workspace,
                                )?;
                                ta_storage.copy_from_slice(&workspace.encoded_ta);
                                frag_storage.copy_from_slice(&workspace.encoded_fragment);
                                (encoded, Path::Full)
                            }
                        }
                    } else {
                        // First use of this ring slot for this generation: patch
                        // the cached template buffer in place (every dynamic
                        // field is overwritten unconditionally after validation),
                        // then copy sequentially to WC command storage.
                        let entry = template.entries[idx].as_deref_mut().ok_or(EINVAL)?;
                        // SAFETY: Offsets are initialized while `state == State::Admitted`.
                        let (ta_off, frag_off) = unsafe {
                            (
                                entry.ta_off.assume_init_ref(),
                                entry.frag_off.assume_init_ref(),
                            )
                        };
                        match TemplateSlot::patch(
                            ta_off,
                            frag_off,
                            entry.register_counts,
                            entry.kick_flags,
                            entry.common26,
                            &mut entry.ta,
                            &mut entry.fragment,
                            low,
                            args,
                            controls,
                            inputs,
                        ) {
                            Ok(encoded) => {
                                ta_storage.copy_from_slice(&entry.ta);
                                frag_storage.copy_from_slice(&entry.fragment);
                                template.slot_gen[slot] = generation;
                                (encoded, Path::Patched)
                            }
                            Err(_) => {
                                template.slot_gen[slot] = 0;
                                template.clear_entry(idx);
                                let encoded = render_assembly::encode_to_workspace(
                                    low, args, controls, extra, dispatch, inputs, workspace,
                                )?;
                                ta_storage.copy_from_slice(&workspace.encoded_ta);
                                frag_storage.copy_from_slice(&workspace.encoded_fragment);
                                (encoded, Path::Full)
                            }
                        }
                    }
                }
                State::Pending => {
                    // Patch a cached copy of the golden template and verify it
                    // byte-for-byte against a full encode in `workspace`, without
                    // reading from write-combined `storage`.
                    let entry = template.entries[idx].as_deref().ok_or(EINVAL)?;
                    template.verify_ta.copy_from_slice(&entry.ta);
                    template.verify_fragment.copy_from_slice(&entry.fragment);
                    // SAFETY: Offsets are initialized while `state == State::Pending`.
                    let (ta_off, frag_off) = unsafe {
                        (
                            entry.ta_off.assume_init_ref(),
                            entry.frag_off.assume_init_ref(),
                        )
                    };
                    let patch_res = TemplateSlot::patch(
                        ta_off,
                        frag_off,
                        entry.register_counts,
                        entry.kick_flags,
                        entry.common26,
                        &mut template.verify_ta,
                        &mut template.verify_fragment,
                        low,
                        args,
                        controls,
                        inputs,
                    );
                    let full_res = render_assembly::encode_to_workspace(
                        low, args, controls, extra, dispatch, inputs, workspace,
                    );
                    match (patch_res, full_res) {
                        (Ok(patched_enc), Ok(full_enc)) => {
                            ta_storage.copy_from_slice(&workspace.encoded_ta);
                            frag_storage.copy_from_slice(&workspace.encoded_fragment);
                            if let Some(offset) =
                                first_diff(&template.verify_ta, &workspace.encoded_ta)
                            {
                                if let Some(entry) = template.entries[idx].as_deref_mut() {
                                    entry.state = State::Rejected;
                                }
                                template.slot_gen[slot] = 0;
                                (full_enc, Path::Mismatch { stage: 0, offset })
                            } else if let Some(offset) =
                                first_diff(&template.verify_fragment, &workspace.encoded_fragment)
                            {
                                if let Some(entry) = template.entries[idx].as_deref_mut() {
                                    entry.state = State::Rejected;
                                }
                                template.slot_gen[slot] = 0;
                                (full_enc, Path::Mismatch { stage: 1, offset })
                            } else if patched_enc != full_enc {
                                if let Some(entry) = template.entries[idx].as_deref_mut() {
                                    entry.state = State::Rejected;
                                }
                                template.slot_gen[slot] = 0;
                                (full_enc, Path::Mismatch { stage: 3, offset: 0 })
                            } else {
                                if let Some(entry) = template.entries[idx].as_deref_mut() {
                                    entry.state = State::Admitted;
                                }
                                template.slot_gen[slot] = generation;
                                (full_enc, Path::Verified)
                            }
                        }
                        (Err(_), Ok(full_enc)) => {
                            ta_storage.copy_from_slice(&workspace.encoded_ta);
                            frag_storage.copy_from_slice(&workspace.encoded_fragment);
                            if let Some(entry) = template.entries[idx].as_deref_mut() {
                                entry.state = State::Rejected;
                            }
                            template.slot_gen[slot] = 0;
                            (full_enc, Path::Mismatch { stage: 2, offset: 0 })
                        }
                        (_, Err(err)) => {
                            template.slot_gen[slot] = 0;
                            return Err(err);
                        }
                    }
                }
                State::Rejected | State::Empty => {
                    let encoded = render_assembly::encode_to_workspace(
                        low, args, controls, extra, dispatch, inputs, workspace,
                    )?;
                    ta_storage.copy_from_slice(&workspace.encoded_ta);
                    frag_storage.copy_from_slice(&workspace.encoded_fragment);
                    template.slot_gen[slot] = 0;
                    (encoded, Path::Full)
                }
            }
        }
        None => {
            let encoded = render_assembly::encode_to_workspace(
                low, args, controls, extra, dispatch, inputs, workspace,
            )?;
            ta_storage.copy_from_slice(&workspace.encoded_ta);
            frag_storage.copy_from_slice(&workspace.encoded_fragment);
            if let Some(victim) = template.select_victim() {
                let generation = template.next_gen();
                let now = template.bump_clock();
                let captured = template.entries[victim]
                    .as_deref_mut()
                    .is_some_and(|entry| {
                        entry.capture(
                            generation, now, args, controls, extra, dispatch, inputs, workspace,
                            &encoded,
                        )
                    });
                if captured {
                    template.tags[victim] = tag;
                    template.occupied_mask |= 1u128 << victim;
                    template.last_hit = victim as u8;
                    template.slot_gen[slot] = generation;
                    (encoded, Path::Full)
                } else {
                    template.clear_entry(victim);
                    template.slot_gen[slot] = 0;
                    (encoded, Path::Unmapped)
                }
            } else {
                template.slot_gen[slot] = 0;
                (encoded, Path::Full)
            }
        }
    };

    record_path(path);
    Ok((encoded, path))
}
