#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host unit tests for M5 render command template delta-patching.

Compiles the real firmware modules (`fw/kick.rs`, `fw/compute.rs`,
`fw/render.rs`, `fw/m5/render.rs`, `fw/m5/render_tail.rs`,
`fw/m5/render_registers.rs`, `fw/m5/render_assembly.rs`, and
`fw/m5/render_template.rs`) with `rustc --test` against a minimal `kernel`
shim so the exact production encoding logic executes byte-for-byte against
`render_assembly::encode_into` across:
- standard M5 (4-cluster and 8-cluster G17D) and common26 (J813) boards,
- single-layer and layered passes,
- SCS scratch on/off and mesh_storage on/off,
- full partial programs and short_partial_programs,
- ring wraparound with simulated link_completions() and bind_work_slot(),
- key-change invalidation and validation error parity.

Also checks source guards in `queue/render/memory.rs`,
`queue/render/m5_render_submission.rs`, and `capacity.rs`.
"""
import argparse
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi'
G17 = ROOT / 'g17'


def strip_kunit_blocks(src: str) -> str:
    """Remove `#[kunit_tests(...)] mod ... { ... }` blocks for standalone rustc."""
    out = []
    i = 0
    marker = '#[kunit_tests('
    while True:
        idx = src.find(marker, i)
        if idx < 0:
            out.append(src[i:])
            break
        out.append(src[i:idx])
        brace = src.index('{', idx)
        depth = 1
        pos = brace + 1
        while depth:
            ch = src[pos]
            if ch == '{':
                depth += 1
            elif ch == '}':
                depth -= 1
            pos += 1
        i = pos
    return ''.join(out)


def check_source_guards():
    memory_rs = (G17 / 'queue/render/memory.rs').read_text()
    assert 'render_template::encode(' in memory_rs, \
        'Memory::write_m5_commands must use fw::m5::render_template::encode'
    assert 'fw::m5::render_template::RING_SLOTS_MAX == RECORDS_MAX' in memory_rs, \
        'memory.rs must assert M5 RING_SLOTS_MAX == RECORDS_MAX'

    sub_rs = (G17 / 'queue/render/m5_render_submission.rs').read_text()
    assert 'TOTAL_RAM_BYTES' in sub_rs, \
        'm5_render_submission::parameter_geometry must cache totalram'

    capacity_rs = (G17 / 'capacity.rs').read_text()
    assert 'g17_m5_render_template full={} patched={} verified={} mismatched={} unmapped={}' in capacity_rs, \
        'capacity debugfs must report g17_m5_render_template counters'


def build_and_run_rust_tests(mutation: str | None = None):
    fw_mod = (G17 / 'fw/mod.rs').read_text()
    fw_kick = strip_kunit_blocks((G17 / 'fw/kick.rs').read_text())
    fw_compute = strip_kunit_blocks((G17 / 'fw/compute.rs').read_text())
    fw_render = strip_kunit_blocks((G17 / 'fw/render.rs').read_text())
    m5_render = strip_kunit_blocks((G17 / 'fw/m5/render.rs').read_text())
    m5_render_tail = strip_kunit_blocks((G17 / 'fw/m5/render_tail.rs').read_text())
    m5_render_registers = strip_kunit_blocks((G17 / 'fw/m5/render_registers.rs').read_text())
    m5_render_assembly = strip_kunit_blocks((G17 / 'fw/m5/render_assembly.rs').read_text())
    m5_render_template = strip_kunit_blocks((G17 / 'fw/m5/render_template.rs').read_text())

    for name, text in [
        ('fw_kick', fw_kick),
        ('fw_compute', fw_compute),
        ('fw_render', fw_render),
        ('m5_render_registers', m5_render_registers),
        ('m5_render_assembly', m5_render_assembly),
        ('m5_render_template', m5_render_template),
    ]:
        text = text.replace('use kernel::prelude::*;', 'use crate::kernel::prelude::*;')
        text = text.replace('kernel::transmute::FromBytes', 'crate::kernel::transmute::FromBytes')
        if name == 'fw_kick':
            fw_kick = text
        elif name == 'fw_compute':
            fw_compute = text
        elif name == 'fw_render':
            fw_render = text.replace('pub(crate) mod storage;', 'pub(crate) mod storage {}')
        elif name == 'm5_render_registers':
            m5_render_registers = text.replace(
                'crate::g17::render_resources::StageScratch',
                'crate::g17::render_resources::StageScratch',
            )
        elif name == 'm5_render_assembly':
            m5_render_assembly = text
        elif name == 'm5_render_template':
            m5_render_template = text

    if mutation == 'skip_ta_vdm_patch':
        m5_render_template = m5_render_template.replace(
            'put64(ta, usize::from(ta_off.vdm), vdm);',
            '// mutated: omitted vdm patch',
            1,
        )
    elif mutation == 'skip_frag_eot_patch':
        m5_render_template = m5_render_template.replace(
            'put64(frag, usize::from(frag_off.eot_va), eot_va);',
            '// mutated: omitted eot_va patch',
            1,
        )
    elif mutation == 'skip_common26_shift':
        m5_render_template = m5_render_template.replace(
            'let tail_shift = if common26 { 6 } else { 0 };',
            'let tail_shift = 0;',
            1,
        )
    elif mutation == 'skip_key_ppp_control_check':
        m5_render_template = m5_render_template.replace(
            'stored.ppp_control == ppp_control',
            'true',
            1,
        )
    elif mutation == 'skip_work_slot_reset':
        m5_render_template = m5_render_template.replace(
            'put32(ta, 0x8be, t.completion.ordinal);',
            '// mutated: omitted 0x8be reset',
            1,
        )
    elif mutation == 'single_entry_cache':
        m5_render_template = m5_render_template.replace(
            'pub(crate) const TEMPLATE_CACHE_ENTRIES: usize = 128;',
            'pub(crate) const TEMPLATE_CACHE_ENTRIES: usize = 1;',
            1,
        ).replace(
            'const _: () = assert!(TEMPLATE_CACHE_ENTRIES == 128);',
            '// mutated: allow 1-entry cache',
            1,
        )

    fw_helpers = fw_mod[fw_mod.index('pub(crate) fn clear'):]

    harness = r'''
#![allow(dead_code, unused_imports, unused_variables, unused_parens)]

pub mod kernel {
    pub mod transmute {
        pub unsafe trait FromBytes {}
    }
    pub mod prelude {
        pub type Error = i32;
        pub type Result<T = ()> = core::result::Result<T, Error>;
        pub const EINVAL: Error = -22;
        pub const EOVERFLOW: Error = -75;
        pub const ENOMEM: Error = -12;
        pub const GFP_KERNEL: u32 = 0;

        pub unsafe trait Zeroable: Sized {}
        unsafe impl Zeroable for u8 {}
        unsafe impl Zeroable for u16 {}
        unsafe impl Zeroable for u32 {}
        unsafe impl Zeroable for u64 {}
        unsafe impl<T: Zeroable, const N: usize> Zeroable for [T; N] {}

        pub struct KBox<T>(pub Box<T>);
        pub type KVBox<T> = KBox<T>;
        impl<T> KBox<T> {
            pub fn new_uninit(_flags: u32) -> Result<KBox<core::mem::MaybeUninit<T>>> {
                let layout = std::alloc::Layout::new::<core::mem::MaybeUninit<T>>();
                let ptr = unsafe { std::alloc::alloc(layout) } as *mut core::mem::MaybeUninit<T>;
                if ptr.is_null() {
                    return Err(ENOMEM);
                }
                Ok(KBox(unsafe { Box::from_raw(ptr) }))
            }
        }
        impl<T> KBox<core::mem::MaybeUninit<T>> {
            pub fn as_mut_ptr(&mut self) -> *mut T {
                self.0.as_mut_ptr()
            }
            pub unsafe fn assume_init(self) -> KBox<T> {
                let raw = Box::into_raw(self.0) as *mut T;
                KBox(unsafe { Box::from_raw(raw) })
            }
        }
        impl<T> core::ops::Deref for KBox<T> {
            type Target = T;
            fn deref(&self) -> &T { &self.0 }
        }
        impl<T> core::ops::DerefMut for KBox<T> {
            fn deref_mut(&mut self) -> &mut T { &mut self.0 }
        }

        #[macro_export]
        macro_rules! static_assert {
            ($cond:expr) => { const _: () = assert!($cond); };
        }
        pub use crate::static_assert;
    }
}

pub mod g17 {
    pub mod render_resources {
        use crate::fw::m5::compute::IntersectionTables;
        use crate::fw::m5::compute::ScratchRequest;
        #[derive(Clone, Copy, PartialEq, Eq)]
        pub(crate) struct StageScratch {
            pub(crate) scratch: ScratchRequest,
            pub(crate) intersection: IntersectionTables,
            pub(crate) auxiliary_allocation: u32,
        }
        impl StageScratch {
            pub(crate) const NONE: Self = Self {
                scratch: ScratchRequest::NONE,
                intersection: IntersectionTables::NONE,
                auxiliary_allocation: 0,
            };
        }
    }
}

pub mod fw {
    use crate::kernel::prelude::*;

    pub(crate) mod queue {
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        #[repr(u32)]
        pub(crate) enum CommandTag {
            Tiling = 0x100,
            Fragment = 0x101,
            Compute = 0x102,
        }
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        #[repr(u8)]
        pub(crate) enum DataMaster {
            Tiling = 0,
            Fragment = 1,
            Compute = 2,
        }
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        pub(crate) struct Policy(pub(crate) u8);
        impl Policy {
            pub(crate) const PRIORITIES: u8 = 4;
            pub(crate) fn kick_priority(self) -> u8 { self.0 }
        }
    }

    pub(crate) mod render_rt {
        use super::compute::{IntersectionTables, ScratchRequest};
        #[derive(Clone, Copy, PartialEq, Eq)]
        pub(crate) struct RayQueryStage {
            pub(crate) intersection: IntersectionTables,
            pub(crate) scratch: ScratchRequest,
        }
    }

    #[path = "kick.rs"]
    pub(crate) mod kick;
    #[path = "compute.rs"]
    pub(crate) mod compute;
    #[path = "render.rs"]
    pub(crate) mod render;

    pub(crate) mod m5 {
        pub(crate) mod initdata {
            pub(crate) struct Graph {
                pub(crate) common26: bool,
            }
            impl Graph {
                pub(crate) const fn is_common26(&self) -> bool { self.common26 }
            }
            pub(crate) struct Board {
                pub(crate) graph: &'static Graph,
                pub(crate) clusters: u32,
                pub(crate) g17d: bool,
                pub(crate) j813: bool,
                pub(crate) g17p: bool,
            }
            impl Board {
                pub(crate) const fn g17d_forms(&self) -> bool { self.g17d }
                pub(crate) const fn j813_forms(&self) -> bool { self.j813 }
                pub(crate) const fn g17p_regs(&self) -> bool { self.g17p }
            }
            pub(crate) static GRAPH_STD: Graph = Graph { common26: false };
            pub(crate) static GRAPH_COMMON26: Graph = Graph { common26: true };
            pub(crate) static J716C: Board = Board {
                graph: &GRAPH_STD, clusters: 4, g17d: false, j813: false, g17p: false,
            };
            pub(crate) static J775D: Board = Board {
                graph: &GRAPH_STD, clusters: 8, g17d: true, j813: false, g17p: false,
            };
            pub(crate) static GEN1_REGS: Board = Board {
                graph: &GRAPH_COMMON26, clusters: 1, g17d: false, j813: true, g17p: true,
            };
            pub(crate) static J813: Board = Board {
                graph: &GRAPH_COMMON26, clusters: 1, g17d: false, j813: true, g17p: false,
            };
        }
        pub(crate) mod compute {
            use crate::kernel::prelude::*;
            include!("rt_resources.rs");
            pub(crate) fn dispatch_control(board: &super::initdata::Board, base: u64) -> u64 {
                if board.clusters > 4 { base | 0x9c } else { base }
            }
        }
        pub(crate) mod target {
            pub(crate) fn cluster_control(clusters: u32, pb_pages: u64) -> Option<[u64; 3]> {
                let difference = match clusters {
                    1 => return Some([1, 0, pb_pages]),
                    2 => 4u64,
                    4 => 5u64,
                    8 => 6u64,
                    _ => return None,
                };
                Some([0x40 | (difference << 8) | (difference << 19), 4, pb_pages])
            }
        }

        #[path = "render_tail.rs"]
        pub(crate) mod render_tail;
        #[path = "render.rs"]
        pub(crate) mod render;
        #[path = "render_registers.rs"]
        pub(crate) mod render_registers;
        #[path = "render_assembly.rs"]
        pub(crate) mod render_assembly;
        #[path = "render_template.rs"]
        pub(crate) mod render_template;
    }

    include!("helpers.rs");
}

#[cfg(test)]
mod tests {
    use super::fw::compute::{IntersectionTables, ScratchRequest};
    use super::fw::kick::KickTimestamp;
    use super::fw::m5::initdata::{Board, J716C, J775D, J813, GEN1_REGS};
    use super::fw::m5::render::{
        mesh_class_usage_hint, shader_write_class, M5RenderCommandInputs, M5StageCompletion,
        M5TaLinked3d,
    };
    use super::fw::m5::render_assembly::{
        self, bind_work_slot, encode_into, link_completions, COMMAND_STORAGE_BYTES,
    };
    use super::fw::m5::render_registers::{
        apply_pass, fragment_event_control, FragmentDispatch, M5RenderControls,
        M5RenderStageControls, TaExtra, Workspace,
    };
    use super::fw::m5::render_tail::context_token;
    use super::fw::m5::render_template::{encode, Path, TemplateSlot};
    use super::fw::render::{
        Deflake, RegisterPrograms, RenderArgs, RenderPass, RenderResources, RenderStage, UscProgram,
    };
    use super::fw::render_rt::RayQueryStage;
    use super::fw::ObjectIds;
    use super::g17::render_resources::StageScratch;
    use super::kernel::prelude::*;

    const USER_BASE: u64 = 0x10_0000_0000;
    const RECORDS: usize = 32;

    fn zero_box<T>() -> KBox<T> {
        let mut b = KBox::<T>::new_uninit(GFP_KERNEL).unwrap();
        unsafe {
            core::ptr::write_bytes(b.as_mut_ptr(), 0, 1);
            b.assume_init()
        }
    }

    fn base_render(layers: u16, mesh_storage: u64) -> (RenderPass, RenderResources) {
        let mut pass: RenderPass = unsafe { core::mem::zeroed() };
        let mut resources: RenderResources = unsafe { core::mem::zeroed() };
        pass.width = 1920;
        pass.height = 1080;
        pass.layers = layers;
        pass.utile_width = 32;
        pass.utile_height = 32;
        pass.sample_size = 8;
        pass.process_empty_tiles = true;
        pass.usc_base = USER_BASE + 0x20_0000;
        pass.bg = UscProgram { offset: 0x100, rsrc_spec: 0x11 };
        pass.partial_bg = UscProgram { offset: 0x200, rsrc_spec: 0x12 };
        pass.eot_offset = 0x300;
        pass.eot_rsrc_spec = 0x13;
        pass.partial_eot_offset = 0x400;
        pass.partial_eot_rsrc_spec = 0x14;

        resources.context_id = 4;
        resources.context_generation = 2;
        resources.pb_slot = 1;
        resources.free_list_slot = 2;
        resources.free_list_control_va = 0xffff_f000_0001_0000;
        resources.pb_va = USER_BASE + 0x30_0000;
        resources.scene_end_va = USER_BASE + 0x41_0000;
        resources.tpc_va = USER_BASE + 0x53_0000;
        resources.tpc_size = 0x10000;
        resources.mesh_storage = mesh_storage;
        (pass, resources)
    }

    fn make_inputs_and_controls<'a>(
        pass: &'a mut RenderPass,
        resources: &'a mut RenderResources,
        ordinal: u64,
        board: &'static Board,
        scs: bool,
        short_partial: bool,
    ) -> (RenderArgs<'a>, M5RenderControls, TaExtra, M5RenderCommandInputs, u64) {
        let step = ordinal * 0x100;
        pass.vdm_va = USER_BASE + 0x10_0000 + step;
        pass.scissor_va = USER_BASE + 0x11_0000 + step;
        pass.depth_bias_va = USER_BASE + 0x12_0000 + step;
        pass.occlusion_query_va = USER_BASE + 0x13_0000 + step;
        pass.depth_clear = 0x3f80_0000u32.wrapping_add(ordinal as u32);
        pass.stencil_clear = (ordinal as u32) & 0xff;
        pass.bg.offset = 0x100 + ((ordinal as u32 & 0x1f) << 4);
        pass.partial_bg.offset = 0x200 + ((ordinal as u32 & 0x1f) << 4);
        pass.eot_offset = 0x300 + ((ordinal as u32 & 0x1f) << 4);
        pass.partial_eot_offset = 0x400 + ((ordinal as u32 & 0x1f) << 4);

        resources.kick_record_va = 0xffff_f000_0002_0000 + step;
        resources.scene_va = USER_BASE + 0x40_0000 + step;
        resources.pm_scratch = USER_BASE + 0x42_0000 + step;
        resources.pm_metric = USER_BASE + 0x43_0000 + step;
        resources.tilemap_va = USER_BASE + 0x50_0000 + step;
        resources.layermeta_va = USER_BASE + 0x51_0000 + step;
        resources.heapmeta_va = USER_BASE + 0x52_0000 + step;
        resources.deflake_va = USER_BASE + 0x70_0000 + step;
        resources.ta_status_va = 0xffff_f000_0003_0000 + step;
        resources.fragment_status_va = 0xffff_f000_0004_0000 + step;
        resources.fragment_status_fw_va = 0xffff_f000_0004_0000 + step;
        resources.aux_fb_va = USER_BASE + 0x80_0000 + step;
        resources.timestamp_va = 0xffff_f000_0005_0000 + step;
        resources.ta_ids = ObjectIds {
            predecessor: (ordinal as u32).wrapping_add(10),
            current: (ordinal as u32).wrapping_add(11),
        };
        resources.fragment_ids = ObjectIds {
            predecessor: (ordinal as u32).wrapping_add(20),
            current: (ordinal as u32).wrapping_add(21),
        };

        let low = USER_BASE + 0x90_0000 + (ordinal % RECORDS as u64) * COMMAND_STORAGE_BYTES as u64;
        let ray = RayQueryStage {
            intersection: IntersectionTables::NONE,
            scratch: ScratchRequest::new(0).unwrap(),
        };
        let args = RenderArgs {
            pass,
            resources,
            ray_query: [ray; 2],
            ordinal,
            ta_notify: ordinal % 4 == 0,
            ta: RenderStage {
                qid: 5,
                descriptor_va: low,
                state_word: (ordinal as u32) & 0x3f,
                stamp_va: 0xffff_f000_0006_0000,
                aux_stamp_va: 0xffff_f000_0006_0008,
            },
            fragment: RenderStage {
                qid: 6,
                descriptor_va: low + render_assembly::FRAGMENT_OFFSET as u64,
                state_word: (ordinal as u32).wrapping_add(3) & 0x3f,
                stamp_va: 0xffff_f000_0006_0010,
                aux_stamp_va: 0xffff_f000_0006_0018,
            },
            programs: RegisterPrograms::G17P,
            ta_mode_1: false,
            clusters: board.clusters,
            deflake: if board.g17p_regs() { Deflake::ONE_CLUSTER } else { Deflake::FOUR_CLUSTERS },
        };

        let stage_scs = if scs {
            StageScratch {
                scratch: super::fw::m5::compute::ScratchRequest::new(
                    (1 << 32) | (1 << 24) | 8,
                ).unwrap(),
                intersection: super::fw::m5::compute::IntersectionTables::new(
                    0x8000_0000, 0x4000, 1, 4, 0, 0,
                ).unwrap(),
                auxiliary_allocation: 0,
            }
        } else {
            StageScratch::NONE
        };
        let controls = M5RenderControls {
            board,
            fragment_event_control: fragment_event_control(true, 1),
            ta: M5RenderStageControls {
                scs: stage_scs,
                resource_flags: 0x4054b,
                resource_control: 0x200000001,
                ptc_max: 96,
                work_key: 0,
            },
            fragment: M5RenderStageControls {
                scs: stage_scs,
                resource_flags: 0x104054b,
                resource_control: 0x200000001,
                ptc_max: 96,
                work_key: 0,
            },
            ta_tile_control: 0x10c08860,
            ta_dispatch_control: 0x700,
            fragment_raster_control: 0x200000ff0200,
            fragment_tile_flags: 0x200003717f,
            store_pipeline_2_bind: args.pass.eot_rsrc_spec << 32,
            store_pipeline_2: args.pass.usc_base + u64::from(args.pass.eot_offset & !7),
            partial_store_pipeline_2_bind: args.pass.partial_eot_rsrc_spec << 32,
            partial_store_pipeline_2: args.pass.usc_base
                + u64::from(args.pass.partial_eot_offset & !7),
            partial_tile_flags: 0x200000,
            aux_fb_flags: if board.g17p_regs() { 0xc000 } else { 0x10c000 },
            aux_fb_control: 0x100000,
        };
        let extra = TaExtra {
            gtp1: 0x1000,
            gtp2: 0x2000,
            gtp4: 0x4000,
            gtp5: 0x5000,
            gtp6: 0x6000,
            gtp7: 0x7000,
            segment_control: 0x280540,
            segment_index: 4,
            min_free_tvb_pages: 0x60,
            scs_bracket: 0,
            matrix_bracket: 0,
            j813: false,
        };

        let mut inputs = M5RenderCommandInputs::default();
        let token = context_token(u32::from(args.resources.context_id),
            u64::from(args.resources.context_generation)).unwrap();
        inputs.ta.context_token = token;
        inputs.fragment.context_token = token;
        inputs.ta.resolved_tail_value = 0xffff_f000_0008_0000 + (ordinal % RECORDS as u64) * 0x80;
        inputs.fragment.resolved_tail_value = Some(inputs.ta.resolved_tail_value + 0x40);
        inputs.scheduler_record = args.resources.kick_record_va;
        inputs.ta.shader_write_class = shader_write_class(args.pass.shader_writes_memory);
        inputs.ta.sequence = ordinal * 2 + 1;
        inputs.fragment.sequence = ordinal * 2;
        inputs.fragment.pass = 1;
        inputs.ta.predecessor_id = args.resources.ta_ids.predecessor;
        inputs.fragment.predecessor_id = args.resources.fragment_ids.predecessor;
        inputs.fragment.fragment_word_n = 1;
        inputs.fragment.fragment_flag_c = 1;
        inputs.fragment.binding_pairs[22][1] = 0x04040404;
        inputs.fragment.short_partial_programs = u8::from(short_partial);
        inputs.ta.timestamp_va = args.resources.timestamp_va;
        inputs.ta.diagnostic_ta_timestamp_upper = args.resources.timestamp_va + 8;
        inputs.fragment.timestamp_va = [args.resources.timestamp_va + 16, args.resources.timestamp_va + 24];
        let stamp = (ordinal as u32).wrapping_add(1).wrapping_shl(8);
        inputs.ta.linked_3d = M5TaLinked3d {
            queue_index: u32::from(args.fragment.qid),
            stamp,
            ..Default::default()
        };
        inputs.ta.completion = M5StageCompletion {
            stamp_addresses: [args.ta.stamp_va, args.ta.aux_stamp_va],
            stamp,
            queue_index: u32::from(args.ta.qid),
            ordinal: ordinal as u32,
            key: u64::from(args.resources.ta_ids.current),
            ..Default::default()
        };
        inputs.fragment.completion = M5StageCompletion {
            stamp_addresses: [args.fragment.stamp_va, args.fragment.aux_stamp_va],
            stamp,
            queue_index: u32::from(args.fragment.qid),
            ordinal: ordinal as u32,
            key: u64::from(args.resources.fragment_ids.current),
            ..Default::default()
        };
        inputs.ta.pb_slot = args.resources.pb_slot;
        inputs.ta.pb_state = args.resources.pb_va;
        inputs.fragment.pm_state = args.resources.pb_va;
        inputs.ta.pm_scene = args.resources.scene_va;
        inputs.fragment.pm_scene = args.resources.scene_va;
        inputs.ta.scene_end_va = args.resources.scene_end_va;
        inputs.fragment.scene_end_va = args.resources.scene_end_va;
        inputs.ta.uma_state = args.resources.free_list_control_va;
        inputs.fragment.uma_state = args.resources.free_list_control_va;
        inputs.ta.tail_flag = 1;
        inputs.fragment.tail_flag = 1;
        inputs.ta.shifted_usage_hint = mesh_class_usage_hint((ordinal % 3) as u8);
        apply_pass(&args, &controls, &mut inputs).unwrap();
        (args, controls, extra, inputs, low)
    }

    #[test]
    fn gen1_rejects_empty_payload_and_auxiliary_override_on_both_stages() {
        use super::fw::m5::compute::ScratchRequest as Request;
        let empty = Request::new((1 << 24) | 8).unwrap();
        let valid = Request::new((1 << 32) | (1 << 24) | 8).unwrap();
        assert!(empty.enabled());
        assert!(empty.gen1(0).is_err());
        assert!(valid.gen1(16).is_err());
        assert!(!Request::NONE.gen1(0).unwrap().enabled());
        for ta in [false, true] {
            for (scratch, auxiliary) in [(empty, 0), (valid, 16)] {
                let (mut pass, mut resources) = base_render(1, 0);
                let (args, mut controls, extra, inputs, low) = make_inputs_and_controls(
                    &mut pass, &mut resources, 0, &GEN1_REGS, true, false,
                );
                let stage = if ta { &mut controls.ta } else { &mut controls.fragment };
                stage.scs.scratch = scratch;
                stage.scs.auxiliary_allocation = auxiliary;
                let mut ws: KBox<Workspace> = zero_box();
                let mut bytes = vec![0u8; COMMAND_STORAGE_BYTES];
                let dispatch = FragmentDispatch { words: [0; 2] };
                assert!(encode_into(
                    &mut bytes, low, &args, &controls, extra, dispatch, &inputs, &mut ws,
                ).is_err());
            }
        }
    }

    #[test]
    fn m5_render_template_matches_full_across_boards_modes_and_wraparound() {
        let mut ring: Vec<Vec<u8>> = (0..RECORDS)
            .map(|_| vec![0u8; COMMAND_STORAGE_BYTES])
            .collect();
        let mut ref_storage = vec![0u8; COMMAND_STORAGE_BYTES];
        let mut ws: KBox<Workspace> = zero_box();
        let mut ref_ws: KBox<Workspace> = zero_box();
        let mut slot = TemplateSlot::new_box().unwrap();
        let dispatch = FragmentDispatch { words: [0; 2] };

        for board in [&J716C, &J775D, &J813, &GEN1_REGS] {
            for (layers, mesh_storage, scs, short_partial) in [
                (1u16, 0u64, false, false),
                (1u16, 0x0200_0000_0001_0000u64, true, false),
                (4u16, 0u64, false, true),
            ] {
                let (mut pass, mut resources) = base_render(layers, mesh_storage);
                for i in 0u64..80 {
                    let ring_idx = (i as usize) % RECORDS;
                    let (args, controls, extra, mut inputs, low) = make_inputs_and_controls(
                        &mut pass, &mut resources, i, board, scs, short_partial,
                    );
                    let affinity = u32::from(board.clusters > 1);
                    inputs.ta.ta_word_a = affinity;
                    let (enc, path) = encode(
                        &mut ring[ring_idx],
                        low,
                        RECORDS,
                        &args,
                        &controls,
                        extra,
                        dispatch,
                        &inputs,
                        &mut ws,
                        &mut slot,
                    )
                    .unwrap();
                    let expected = match i {
                        0 => Path::Full,
                        1 => Path::Verified,
                        _ => Path::Patched,
                    };
                    assert_eq!(
                        path, expected,
                        "unexpected path at i={} clusters={} common26={} layers={} scs={} short={}",
                        i, board.clusters, board.graph.is_common26(), layers, scs, short_partial
                    );

                    assert_eq!(
                        u32::from_le_bytes(ring[ring_idx][0x1c..0x20].try_into().unwrap()),
                        affinity,
                    );
                    ref_storage.fill(0);
                    let ref_enc = encode_into(
                        &mut ref_storage,
                        low,
                        &args,
                        &controls,
                        extra,
                        dispatch,
                        &inputs,
                        &mut ref_ws,
                    )
                    .unwrap();
                    assert_eq!(enc, ref_enc, "EncodedRender diff at i={}", i);
                    assert_eq!(ring[ring_idx], ref_storage,
                        "storage diff at i={} clusters={} common26={} layers={} scs={} short={}",
                        i, board.clusters, board.graph.is_common26(), layers, scs, short_partial);

                    if board.g17p_regs() && scs {
                        let scratch = ScratchRequest::new((1 << 32) | (1 << 24) | 8).unwrap();
                        let tables = IntersectionTables::new(0x8000_0000, 0x4000, 1, 4, 0, 0).unwrap();
                        for stage in 0..2 {
                            let regs = if stage == 0 { ref_ws.ta.registers() }
                                else { &ref_ws.fragment[..ref_ws.fragment_count] };
                            let value = |r| regs.iter().find(|w| w.reg == r).unwrap().value;
                            let offset = if stage == 0 { 8 } else { 0 };
                            assert!(enc.kick_flags.scratch[stage]);
                            assert_eq!(value(0x10791 + offset) & 0x1ff0000, scratch.window_word());
                            assert_eq!(value(0x101c1 + offset), scratch.size_word());
                            assert_eq!(value(0xd469 + offset), scratch.tail_word());
                            let table = [0x1a0a9, 0x1a0b1, 0x1a079, 0x1a081, 0x1a0d9, 0x1a0e1]
                                .map(|r| value(if stage == 0 { r - 16 } else { r }));
                            assert_eq!(table, tables.words());
                        }
                    }

                    // Simulate publication-time mutations (`bind_work_slot` and
                    // `link_completions`) so the next wrap around the ring proves
                    // `patch()` resets every mutated field cleanly.
                    bind_work_slot(&mut ring[ring_idx], (i % 4) as u32).unwrap();
                    let kicks = [
                        KickTimestamp::new(100 + i * 2).unwrap(),
                        KickTimestamp::new(101 + i * 2).unwrap(),
                    ];
                    link_completions(&mut ring[ring_idx], kicks, ((i % 7) + 1) as u8, i % 2 == 1)
                        .unwrap();
                }
            }
        }
    }

    #[test]
    fn m5_render_template_key_change_and_validation_error_parity() {
        let mut storage = vec![0u8; COMMAND_STORAGE_BYTES];
        let mut ref_storage = vec![0u8; COMMAND_STORAGE_BYTES];
        let mut ws: KBox<Workspace> = zero_box();
        let mut ref_ws: KBox<Workspace> = zero_box();
        let mut slot = TemplateSlot::new_box().unwrap();
        let dispatch = FragmentDispatch { words: [0; 2] };
        let (mut pass, mut resources) = base_render(1, 0);

        for i in 0..3 {
            let (args, controls, extra, inputs, low) =
                make_inputs_and_controls(&mut pass, &mut resources, i, &J716C, false, false);
            let _ = encode(
                &mut storage, low, RECORDS, &args, &controls, extra, dispatch, &inputs, &mut ws,
                &mut slot,
            )
            .unwrap();
        }
        // Key change: ppp_control changes (affects TA register 0x10121 only, not M5RenderCommandInputs)
        // -> Full then Verified.
        pass.ppp_control = 0x1234;
        let (args, controls, extra, inputs, low) =
            make_inputs_and_controls(&mut pass, &mut resources, 3, &J716C, false, false);
        let (_, p) = encode(
            &mut storage, low, RECORDS, &args, &controls, extra, dispatch, &inputs, &mut ws,
            &mut slot,
        )
        .unwrap();
        assert_eq!(p, Path::Full);
        let (args, controls, extra, inputs, low) =
            make_inputs_and_controls(&mut pass, &mut resources, 4, &J716C, false, false);
        let (_, p) = encode(
            &mut storage, low, RECORDS, &args, &controls, extra, dispatch, &inputs, &mut ws,
            &mut slot,
        )
        .unwrap();
        assert_eq!(p, Path::Verified);

        // Validation error parity: bad vdm_va fails identically and leaves next render clean.
        let mut bad_pass = pass;
        let mut bad_res = resources;
        let (mut bad_args, controls, extra, inputs, low) =
            make_inputs_and_controls(&mut bad_pass, &mut bad_res, 5, &J716C, false, false);
        let mut bad_pass_copy = *bad_args.pass;
        bad_pass_copy.vdm_va = USER_BASE - 0x1000;
        bad_args.pass = &bad_pass_copy;
        assert!(encode(
            &mut storage, low, RECORDS, &bad_args, &controls, extra, dispatch, &inputs, &mut ws,
            &mut slot,
        )
        .is_err());
        assert!(encode_into(
            &mut ref_storage, low, &bad_args, &controls, extra, dispatch, &inputs, &mut ref_ws,
        )
        .is_err());

        let (args, controls, extra, inputs, low) =
            make_inputs_and_controls(&mut pass, &mut resources, 6, &J716C, false, false);
        let (enc, p) = encode(
            &mut storage, low, RECORDS, &args, &controls, extra, dispatch, &inputs, &mut ws,
            &mut slot,
        )
        .unwrap();
        assert_eq!(p, Path::Full);
        ref_storage.fill(0);
        let ref_enc = encode_into(
            &mut ref_storage, low, &args, &controls, extra, dispatch, &inputs, &mut ref_ws,
        )
        .unwrap();
        assert_eq!(enc, ref_enc);
        assert_eq!(storage, ref_storage);
    }

    #[test]
    fn m5_render_template_multipass_postfx_cycle_and_lru_eviction() {
        let mut ring: Vec<Vec<u8>> = (0..RECORDS)
            .map(|_| vec![0u8; COMMAND_STORAGE_BYTES])
            .collect();
        let mut ref_storage = vec![0u8; COMMAND_STORAGE_BYTES];
        let mut ws: KBox<Workspace> = zero_box();
        let mut ref_ws: KBox<Workspace> = zero_box();
        let mut slot = TemplateSlot::new_box().unwrap();
        let dispatch = FragmentDispatch { words: [0; 2] };

        // 12 distinct passes per frame (simulating render.postfx 11-pass chain + 1)
        // cycling across 6 frames on a 32-slot ring (gcd(12, 32) = 4, exercising
        // both in-place cached patching and ring-slot wraparound).
        let mut passes: Vec<(RenderPass, RenderResources)> = (0..64)
            .map(|p| {
                let (mut pass, res) = base_render(1, 0);
                pass.width = 2560 >> (p % 5);
                pass.height = 1440 >> (p % 5);
                pass.ppp_control = 0x100 + p as u64;
                pass.zls_control = if p == 0 { 0x11 } else { 0 };
                (pass, res)
            })
            .collect();

        let mut ordinal = 0u64;
        for frame in 0..6u64 {
            for (p_idx, (pass, resources)) in passes.iter_mut().enumerate() {
                let ring_idx = (ordinal as usize) % RECORDS;
                let (args, controls, extra, inputs, low) = make_inputs_and_controls(
                    pass, resources, ordinal, &J775D, false, p_idx % 3 == 0,
                );
                let (enc, path) = encode(
                    &mut ring[ring_idx],
                    low,
                    RECORDS,
                    &args,
                    &controls,
                    extra,
                    dispatch,
                    &inputs,
                    &mut ws,
                    &mut slot,
                )
                .unwrap();
                let expected = match frame {
                    0 => Path::Full,
                    1 => Path::Verified,
                    _ => Path::Patched,
                };
                assert_eq!(
                    path, expected,
                    "multipass unexpected path at frame={} pass={}",
                    frame, p_idx
                );

                ref_storage.fill(0);
                let ref_enc = encode_into(
                    &mut ref_storage, low, &args, &controls, extra, dispatch, &inputs, &mut ref_ws,
                )
                .unwrap();
                assert_eq!(enc, ref_enc);
                assert_eq!(
                    ring[ring_idx], ref_storage,
                    "multipass storage diff at frame={} pass={}",
                    frame, p_idx
                );

                bind_work_slot(&mut ring[ring_idx], (ordinal % 4) as u32).unwrap();
                let kicks = [
                    KickTimestamp::new(100 + ordinal * 2).unwrap(),
                    KickTimestamp::new(101 + ordinal * 2).unwrap(),
                ];
                link_completions(
                    &mut ring[ring_idx],
                    kicks,
                    ((ordinal % 7) + 1) as u8,
                    ordinal % 2 == 1,
                )
                .unwrap();
                ordinal += 1;
            }
        }

        // Fill the remaining 4 slots (12..16) and then insert a 17th pass, which
        // must evict pass 0 (the least-recently-used entry) while keeping passes
        // 1..12 admitted.
        for extra_id in 64..129u64 {
            let (mut pass, mut res) = base_render(1, 0);
            pass.ppp_control = 0x100 + extra_id;
            let ring_idx = (ordinal as usize) % RECORDS;
            let (args, controls, extra, inputs, low) =
                make_inputs_and_controls(&mut pass, &mut res, ordinal, &J775D, false, false);
            let (_, path) = encode(
                &mut ring[ring_idx],
                low,
                RECORDS,
                &args,
                &controls,
                extra,
                dispatch,
                &inputs,
                &mut ws,
                &mut slot,
            )
            .unwrap();
            assert_eq!(path, Path::Full);
            ordinal += 1;
        }

        // Pass 1 must still be cached and admitted.
        {
            let (pass, resources) = &mut passes[1];
            let ring_idx = (ordinal as usize) % RECORDS;
            let (args, controls, extra, inputs, low) =
                make_inputs_and_controls(pass, resources, ordinal, &J775D, false, false);
            let (_, path) = encode(
                &mut ring[ring_idx],
                low,
                RECORDS,
                &args,
                &controls,
                extra,
                dispatch,
                &inputs,
                &mut ws,
                &mut slot,
            )
            .unwrap();
            assert_eq!(path, Path::Patched);
            ordinal += 1;
        }

        // Pass 0 was LRU-evicted, so it re-enters cleanly via Full -> Verified -> Patched.
        for expected in [Path::Full, Path::Verified, Path::Patched] {
            let (pass, resources) = &mut passes[0];
            let ring_idx = (ordinal as usize) % RECORDS;
            let (args, controls, extra, inputs, low) =
                make_inputs_and_controls(pass, resources, ordinal, &J775D, false, true);
            let (_, path) = encode(
                &mut ring[ring_idx],
                low,
                RECORDS,
                &args,
                &controls,
                extra,
                dispatch,
                &inputs,
                &mut ws,
                &mut slot,
            )
            .unwrap();
            assert_eq!(path, expected);
            ordinal += 1;
        }
    }
}
'''
    # Compile the same scratch and intersection encoders as the descriptor.
    compute = (G17 / 'fw/m5/compute.rs').read_text()
    start = compute.index('/// The SCS scratch allocation.')
    end = compute.index('/// Addresses and policy owned', start)
    checkpoints = compute.index('pub(crate) const CHECKPOINTS:')
    dispatch = compute.index('/// A dispatch control word')
    resources = compute[checkpoints:dispatch] + compute[start:end]

    with tempfile.TemporaryDirectory() as tmp:
        td = Path(tmp)
        fw_dir = td / 'fw'
        m5_dir = fw_dir / 'm5'
        m5_dir.mkdir(parents=True)
        (td / 'rt_resources.rs').write_text(resources)
        (fw_dir / 'kick.rs').write_text(fw_kick)
        (fw_dir / 'compute.rs').write_text(fw_compute)
        (fw_dir / 'render.rs').write_text(fw_render)
        (m5_dir / 'render.rs').write_text(m5_render)
        (m5_dir / 'render_tail.rs').write_text(m5_render_tail)
        (m5_dir / 'render_registers.rs').write_text(m5_render_registers)
        (m5_dir / 'render_assembly.rs').write_text(m5_render_assembly)
        (m5_dir / 'render_template.rs').write_text(m5_render_template)
        (td / 'helpers.rs').write_text(fw_helpers)
        (td / 'lib.rs').write_text(harness)
        bin_path = td / 'tests'
        subprocess.run(
            ['rustc', '--edition=2021', '--test', str(td / 'lib.rs'), '-o', str(bin_path)],
            check=True,
        )
        res = subprocess.run([str(bin_path), '--nocapture'], capture_output=True, text=True)
        if res.returncode != 0:
            print(res.stdout)
            print(res.stderr)
            raise SystemExit(res.returncode)
        print(res.stdout.strip().splitlines()[-1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', default=None)
    args = ap.parse_args()
    check_source_guards()
    build_and_run_rust_tests(args.mutation)


if __name__ == '__main__':
    main()
