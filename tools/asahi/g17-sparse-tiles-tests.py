#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Verify G17 DRM_ASAHI_FEATURE_SPARSE_TILES advertisement and VM_BIND routing.

Extracts g17::Gpu::get_params() and M5_FEATURES from drivers/gpu/drm/asahi/g17/mod.rs
and builds them with rustc --test to confirm DRM_ASAHI_FEATURE_SPARSE_TILES is
advertised on both non-M5 G17 (T8140 G17P, T6040 G16S, T6041 G16C) and M5 GPUs,
and verifies that G17 routes VM_BIND through vm_bind_g17() with
DRM_ASAHI_BIND_SPARSE_TILE and SINGLE_PAGE validation.
"""
import argparse
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
ASAHI = ROOT / 'drivers/gpu/drm/asahi'
UAPI_H = ROOT / 'include/uapi/drm/asahi_drm.h'


def extract_fn(source: str, signature: str) -> str:
    start = source.index(signature)
    brace = source.index('{', start)
    depth, end = 1, brace + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def extract_const(source: str, prefix: str) -> str:
    start = source.index(prefix)
    end = source.index(';', start) + 1
    return source[start:end]


HARNESS = r'''
#![allow(dead_code, unused_imports, unused_variables, non_camel_case_types, non_upper_case_globals)]

type Error = i32;
type Result<T = ()> = std::result::Result<T, Error>;
const EIO: Error = -5;

mod uapi {
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_RENDER_TIMESTAMP_COPIES: u32 = 1 << 4;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_COMPUTE_TIMESTAMP_COPIES: u32 = 1 << 5;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_PER_COMMAND_INPUT_SYNCS: u32 = 1 << 6;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_EXACT_PRIOR_BARRIERS: u32 = 1 << 7;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_FRAGMENT_BARRIERS: u32 = 1 << 8;
    pub const DRM_ASAHI_FEATURE_ORDERED_FRAGMENT_BARRIERS: u32 = 1 << 9;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_COMPUTE_NO_QUERY_ACCESS: u32 = 1 << 10;
    pub const DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED: u32 = 1 << 11;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_BOUNDED_AS_BUILD: u32 = 1 << 12;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_FEW_PRIMITIVES: u32 = 1 << 13;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_RENDER_RAY_QUERY: u32 = 1 << 14;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_COMPUTE_RESOURCES: u32 = 1 << 15;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_RENDER_RESOURCES: u32 = 1 << 16;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_RENDER_RESOURCES_V2: u32 = 1 << 17;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_COMPUTE_STAGE_BARRIERS: u32 = 1 << 24;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_RENDER_STAGE_PREFIXES: u32 = 1 << 25;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_SPARSE_TILES: u32 = 1 << __SPARSE_SHIFT__;
    pub const DRM_ASAHI_FEATURE_ORDERED_PARTIAL_RENDERS: u32 = 1 << 28;
    pub const DRM_ASAHI_FEATURE_RAY_QUERY_RESOURCES: u64 = 1 << 57;

    #[derive(Default)]
    pub struct drm_asahi_params_global {
        pub features: u64,
        pub gpu_generation: u32,
        pub gpu_variant: u32,
        pub gpu_revision: u32,
        pub chip_id: u32,
        pub num_dies: u32,
        pub num_clusters_total: u32,
        pub num_cores_per_cluster: u32,
        pub max_frequency_khz: u32,
        pub usc_generation: u32,
        pub gpu_hal_generation: u32,
        pub max_mesh_workgroups: u32,
        pub core_masks: [u64; 4],
    }
}

mod file {
    pub const DRM_ASAHI_FEATURE_COMPUTE_TIMEOUT: u64 = 1 << 30;
    pub const DRM_ASAHI_FEATURE_SPARSE_TILES: u64 =
        super::uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_SPARSE_TILES as u64;
    pub const DRM_ASAHI_FEATURE_RENDER_MESH_OUTPUT: u64 = 1 << 31;
    pub const DRM_ASAHI_FEATURE_RENDER_STAGE_PREFIXES_V2: u64 = 1 << 32;
    pub const DRM_ASAHI_FEATURE_TILE_BUFFER_48K: u64 = 1 << 33;
    pub const DRM_ASAHI_FEATURE_COMPUTE_MATRIX: u64 = 1 << 34;
    pub const DRM_ASAHI_FEATURE_RENDER_SHADER_WRITES: u64 = 1 << 35;
    pub const DRM_ASAHI_FEATURE_WHOLE_ATTACHMENT_RENDERS: u64 = 1 << 36;
    pub const DRM_ASAHI_FEATURE_M5_DEPTH_MSAA_COMPRESSION: u64 = 1 << 37;
    pub const DRM_ASAHI_FEATURE_M5_STENCIL_MSAA_COMPRESSION: u64 = 1 << 38;
    pub const DRM_ASAHI_FEATURE_TASK_MESH_STORAGE: u64 = 1 << 39;
    pub const DRM_ASAHI_FEATURE_COMPUTE_VISIBLE_COMPLETION: u64 = 1 << 40;
}

mod mmu {
    pub fn idle_vm_reclaim_feature() -> u64 {
        0
    }
}

mod module_parameters {
    pub struct Param(u32);
    impl Param {
        pub fn value(&self) -> u32 {
            self.0
        }
    }
    pub static m5_mesh_storage_chunks: Param = Param(0);
}

mod sync_output {
    pub const FEATURE_CUMULATIVE_SIGNALS: u64 = 1 << 21;
}

mod pairs {
    pub fn compute_channels_per_owner() -> u8 {
        1
    }
}

mod command {
    pub const TILE_BUFFER_48K: u64 = 48 * 1024;
}

mod queue {
    pub mod render {
        pub mod m5_render_submission {
            pub fn depth_msaa_compression_enabled() -> bool {
                false
            }
        }
    }
}

fn compute_channel_features(_channels: u8) -> u64 {
    0
}

fn ordered_partial_renders_feature(fragment_busy: bool) -> u64 {
    if fragment_busy {
        uapi::DRM_ASAHI_FEATURE_ORDERED_PARTIAL_RENDERS as u64
    } else {
        0
    }
}

__M5_FEATURES__
__M5_MSAA__

#[derive(Copy, Clone)]
struct Variant {
    m5_commands: bool,
    fragment_busy: bool,
    few_primitives: bool,
    render_stage_prefixes: bool,
    whole_attachment_renders: bool,
    max_tile_buffer: u64,
    render_ray_query: bool,
    ray_traversal: bool,
}

#[derive(Copy, Clone)]
struct M5Board { gen1: bool }
impl M5Board {
    fn g17p_regs(self) -> bool { self.gen1 }
    fn firmware_cross_waits(self) -> bool {
        false
    }
}

struct Shared {
    variant: Variant,
    m5_board: Option<M5Board>,
}

struct Identity {
    gpu_variant: u8,
    usc_generation: u32,
    hal_generation: u32,
}

struct Cfg {
    gpu_generation: u32,
    identity: Identity,
    chip_id: u32,
    max_mesh_workgroups: u32,
}

struct Id {
    gpu_rev: u32,
    num_dies: u32,
    num_clusters: u32,
    num_cores: u32,
    core_masks: [u32; 2],
}

struct Gpu {
    shared: Shared,
    cfg: Cfg,
    id: Id,
    max_frequency_khz: u32,
}

impl Gpu {
    __GET_PARAMS_FN__
}

fn mock_gpu(chip_id: u32, m5_commands: bool) -> Gpu {
    Gpu {
        shared: Shared {
            variant: Variant {
                m5_commands,
                fragment_busy: false,
                few_primitives: true,
                render_stage_prefixes: true,
                whole_attachment_renders: chip_id == 0x6041 && !m5_commands,
                max_tile_buffer: command::TILE_BUFFER_48K,
                render_ray_query: !m5_commands,
                ray_traversal: true,
            },
            m5_board: if m5_commands { Some(M5Board { gen1: false }) } else { None },
        },
        cfg: Cfg {
            gpu_generation: 17,
            identity: Identity {
                gpu_variant: if m5_commands { b'G' } else { b'P' },
                usc_generation: 3,
                hal_generation: if m5_commands { 3 } else { 2 },
            },
            chip_id,
            max_mesh_workgroups: 1024,
        },
        id: Id {
            gpu_rev: 0x20,
            num_dies: 1,
            num_clusters: 1,
            num_cores: 5,
            core_masks: [0x1f, 0],
        },
        max_frequency_khz: 1_578_000,
    }
}

#[test]
fn g17_non_m5_and_m5_advertise_sparse_tiles() {
    for (chip_id, m5) in [(0x8140, false), (0x6040, false), (0x6041, false), (0x8142, true)] {
        let gpu = mock_gpu(chip_id, m5);
        let mut params = uapi::drm_asahi_params_global::default();
        gpu.get_params(&mut params).expect("get_params must succeed");
        assert_ne!(
            params.features & file::DRM_ASAHI_FEATURE_SPARSE_TILES,
            0,
            "chip {chip_id:#x} (m5={m5}) must advertise DRM_ASAHI_FEATURE_SPARSE_TILES"
        );
    }
}

#[test]
fn resource_list_traversal_requires_gen1_registers_and_traversal() {
    for lists in [false, true] {
        for gen1 in [false, true] {
            for traversal in [false, true] {
                let mut gpu = mock_gpu(0x8140, lists);
                gpu.shared.variant.ray_traversal = traversal;
                gpu.shared.m5_board = lists.then_some(M5Board { gen1 });
                let mut params = uapi::drm_asahi_params_global::default();
                gpu.get_params(&mut params).unwrap();
                assert_eq!(
                    params.features & uapi::DRM_ASAHI_FEATURE_RAY_QUERY_RESOURCES != 0,
                    lists && gen1 && traversal,
                );
            }
        }
    }
}

#[test]
fn file_routes_g17_vm_bind_with_sparse_tile_validation() {
    assert!(__HAS_G17_ROUTE__, "file.rs must route g17::Gpu through vm_bind_g17");
    assert!(__HAS_SPARSE_GUARD__, "vm_bind_g17 must require SINGLE_PAGE for DRM_ASAHI_BIND_SPARSE_TILE");
}
'''


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=('drop-g17-sparse-tiles', 'drop-g17-route', 'allow-non-single-page'))
    ap.add_argument('--out', '--output', dest='output', type=Path)
    args = ap.parse_args()

    uapi_text = UAPI_H.read_text(encoding='utf-8')
    m = re.search(r'DRM_ASAHI_FEATURE_SPARSE_TILES\s*=\s*\(1UL\)\s*<<\s*(\d+)', uapi_text)
    if not m:
        print('FAIL: DRM_ASAHI_FEATURE_SPARSE_TILES missing from UAPI header')
        return 1
    sparse_shift = m.group(1)

    mod_text = (ASAHI / 'g17/mod.rs').read_text(encoding='utf-8')
    file_text = (ASAHI / 'file.rs').read_text(encoding='utf-8')

    m5_features = extract_const(mod_text, 'const M5_FEATURES: u64 =')
    m5_msaa = extract_const(mod_text, 'const M5_MSAA_COMPRESSION_FEATURES: u64 =')
    get_params = extract_fn(mod_text, 'fn get_params(&self, params: &mut uapi::drm_asahi_params_global) -> Result')

    if args.mutation == 'drop-g17-sparse-tiles':
        needle = '| crate::file::DRM_ASAHI_FEATURE_SPARSE_TILES'
        if needle not in get_params:
            print('FAIL: mutation target missing in g17::Gpu::get_params')
            return 1
        get_params = get_params.replace(needle, '', 1)

    has_g17_route = (
        'reg_data.gpu.as_any().is::<crate::g17::Gpu>()' in file_text
        and 'return Self::vm_bind_g17(data, file, reg_data.gpu.sparse_tiles());' in file_text
    )
    if args.mutation == 'drop-g17-route':
        has_g17_route = False

    bind_text = (ASAHI / 'mmu/bind.rs').read_text(encoding='utf-8')
    has_sparse_guard = (
        'let sparse_tile = op.flags & DRM_ASAHI_BIND_SPARSE_TILE != 0;' in file_text
        and 'sparse_tile,' in file_text
        and 'if sparse_tile && !single_page' in bind_text
    )
    if args.mutation == 'allow-non-single-page':
        has_sparse_guard = False

    code = (
        HARNESS
        .replace('__SPARSE_SHIFT__', sparse_shift)
        .replace('__M5_FEATURES__', m5_features)
        .replace('__M5_MSAA__', m5_msaa)
        .replace('__GET_PARAMS_FN__', get_params)
        .replace('__HAS_G17_ROUTE__', 'true' if has_g17_route else 'false')
        .replace('__HAS_SPARSE_GUARD__', 'true' if has_sparse_guard else 'false')
    )

    rustc = os.environ.get('RUSTC', 'rustc')
    with tempfile.TemporaryDirectory(prefix='g17-sparse-tiles-') as td:
        rs_path = Path(td) / 'test.rs'
        bin_path = args.output if args.output else Path(td) / 'g17_sparse_tiles_test'
        rs_path.write_text(code, encoding='utf-8')

        comp = subprocess.run(
            [rustc, '--edition=2021', '--test', str(rs_path), '-o', str(bin_path)],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        if comp.returncode != 0:
            sys.stdout.write(comp.stdout)
            return comp.returncode

        run = subprocess.run(
            [str(bin_path)],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        sys.stdout.write(run.stdout)
        return run.returncode


if __name__ == '__main__':
    raise SystemExit(main())
