#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Verify G18 DRM_ASAHI_FEATURE_SPARSE_TILES advertisement and VM_BIND routing.

Extracts G18DrmGpu::get_params(), sparse_tiles(), tracked_submission() from
drivers/gpu/drm/asahi/g18/drm.rs and File::check_map_flags() from file.rs and
builds them with rustc --test to confirm DRM_ASAHI_FEATURE_SPARSE_TILES is
advertised on G18, routed through vm_bind_g17(), and enforces SINGLE_PAGE.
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


HARNESS = r'''
#![allow(dead_code, unused_imports, unused_variables, non_camel_case_types, non_upper_case_globals)]

macro_rules! cls_pr_debug { ($($t:tt)*) => {}; }

type Error = i32;
type Result<T = ()> = std::result::Result<T, Error>;
const EINVAL: Error = -22;

mod hw {
    #[repr(u32)]
    pub enum GpuGen { G18 = 18 }
    #[repr(u32)]
    pub enum GpuVariant { G = 0 }
}

mod uapi {
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_SPARSE_TILES: u32 = 1 << __SPARSE_SHIFT__;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_G18_GRAPHICS_SCRATCH: u32 = 1 << 24;
    pub const DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES: u64 = 1 << 35;
    pub const DRM_ASAHI_FEATURE_G18_SAMPLE_LOCATIONS: u64 = 1 << 36;
    pub const DRM_ASAHI_FEATURE_G18_LAYERED_MSAA_48B: u64 = 1 << 37;
    pub const DRM_ASAHI_FEATURE_G18_PARTIAL_DEPTH_STORE: u64 = 1 << 38;
    pub const DRM_ASAHI_FEATURE_G18_NATIVE_TILE_SAMPLES: u64 = 1 << 39;
    pub const DRM_ASAHI_FEATURE_ASYNC_SUBMIT: u64 = 1 << 40;
    pub const DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED: u64 = 1 << 48;
    pub const DRM_ASAHI_FEATURE_RETIRED_RENDER_STAMPS: u64 = 1 << 53;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_PER_COMMAND_INPUT_SYNCS: u32 = 1 << 10;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_EXACT_PRIOR_BARRIERS: u32 = 1 << 12;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_FRAGMENT_BARRIERS: u32 = 1 << 14;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_COMPUTE_NO_QUERY_ACCESS: u32 = 1 << 30;
    pub const DRM_ASAHI_FEATURE_ORDERED_FRAGMENT_BARRIERS: u64 = 1 << 44;
    pub const DRM_ASAHI_FEATURE_ORDERED_PARTIAL_RENDERS: u64 = 1 << 45;
    pub const drm_asahi_bind_flags_DRM_ASAHI_BIND_READ: u32 = 1 << 0;
    pub const drm_asahi_bind_flags_DRM_ASAHI_BIND_WRITE: u32 = 1 << 1;
    pub const drm_asahi_bind_flags_DRM_ASAHI_BIND_SINGLE_PAGE: u32 = 1 << 2;
    pub const drm_asahi_bind_flags_DRM_ASAHI_BIND_CACHED: u32 = 1 << 3;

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
        pub core_masks: [u32; 4],
        pub max_frequency_khz: u32,
        pub usc_generation: u32,
        pub gpu_hal_generation: u32,
        pub max_commands_per_submission: u32,
    }
}

mod file {
    pub const MAX_COMMANDS_PER_SUBMISSION: u32 = 64;
    pub const DRM_ASAHI_FEATURE_SPARSE_TILES: u64 =
        super::uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_SPARSE_TILES as u64;
}

mod g17 {
    pub mod sync_output {
        pub const FEATURE_CUMULATIVE_SIGNALS: u64 = 1 << 29;
    }
}

mod g18 {
    pub mod fw {
        pub mod initdata {
            pub fn j873_max_frequency_khz() -> u32 { 1_735_000 }
        }
    }
}

const DRM_ASAHI_BIND_SPARSE_TILE: u32 = 1 << 4;
const G18_CHIP_ID: u32 = 0x8152;
const G18_USC_GENERATION: u32 = 18;
const G18_UAPI_HAL_GENERATION: u32 = 300;

fn compute_resources_feature(admit: bool) -> u64 {
    if admit { uapi::DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES } else { 0 }
}
fn compute_timeout_feature(admit: bool) -> u64 {
    if admit { 1u64 << 36 } else { 0 }
}
fn compute_no_query_access_feature(admit: bool) -> u64 {
    if admit { uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_COMPUTE_NO_QUERY_ACCESS as u64 } else { 0 }
}
fn sample_locations_feature(admit: bool) -> u64 {
    if admit { uapi::DRM_ASAHI_FEATURE_G18_SAMPLE_LOCATIONS } else { 0 }
}
fn layered_msaa_48b_feature(admit: bool) -> u64 {
    if admit { uapi::DRM_ASAHI_FEATURE_G18_LAYERED_MSAA_48B } else { 0 }
}

#[derive(Default)]
struct G18DrmConfig {
    admit_graphics_scratch: bool,
    admit_compute: bool,
    admit_msaa4: bool,
}

struct Topology {
    clusters: u32,
    cores_per_cluster: u32,
    masks: [u16; 4],
}

struct G18DrmGpu {
    revision: u32,
    topology: Topology,
    config: G18DrmConfig,
}

impl G18DrmGpu {
__GET_PARAMS__
__SPARSE_TILES__
__TRACKED_SUBMISSION__
}

struct File;
impl File {
__CHECK_MAP_FLAGS__
}

#[test]
fn g18_advertises_sparse_tiles_regardless_of_optional_gates() {
    for (scratch, compute, msaa4) in [(false, false, false), (true, true, true)] {
        let gpu = G18DrmGpu {
            revision: 0x11,
            topology: Topology { clusters: 1, cores_per_cluster: 10, masks: [0x3ff, 0, 0, 0] },
            config: G18DrmConfig {
                admit_graphics_scratch: scratch,
                admit_compute: compute,
                admit_msaa4: msaa4,
            },
        };
        let mut params = uapi::drm_asahi_params_global::default();
        assert_eq!(gpu.get_params(&mut params), Ok(()));
        assert_ne!(
            params.features & file::DRM_ASAHI_FEATURE_SPARSE_TILES,
            0,
            "G18 must advertise DRM_ASAHI_FEATURE_SPARSE_TILES"
        );
        assert!(gpu.sparse_tiles(), "G18DrmGpu::sparse_tiles() must return true");
        assert!(gpu.tracked_submission(), "G18DrmGpu::tracked_submission() must route through vm_bind_g17");
    }
}

#[test]
fn g18_vm_bind_validates_sparse_tile_and_single_page() {
    let ro_tile = uapi::drm_asahi_bind_flags_DRM_ASAHI_BIND_READ
        | uapi::drm_asahi_bind_flags_DRM_ASAHI_BIND_SINGLE_PAGE
        | DRM_ASAHI_BIND_SPARSE_TILE;
    let rw_tile = ro_tile | uapi::drm_asahi_bind_flags_DRM_ASAHI_BIND_WRITE;
    let bad_no_single = uapi::drm_asahi_bind_flags_DRM_ASAHI_BIND_READ
        | DRM_ASAHI_BIND_SPARSE_TILE;

    assert_eq!(File::check_map_flags(ro_tile, true), Ok(()));
    assert_eq!(File::check_map_flags(rw_tile, true), Ok(()));
    assert_eq!(File::check_map_flags(bad_no_single, true), Err(EINVAL));
    assert_eq!(File::check_map_flags(ro_tile, false), Err(EINVAL));
}
'''


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', help='optional compiled binary output path')
    ap.add_argument(
        '--mutation',
        choices=('drop-g18-sparse-tiles', 'drop-sparse-tiles-fn', 'drop-tracked-route', 'allow-non-single-page'),
    )
    args = ap.parse_args()

    uapi_text = UAPI_H.read_text()
    m = re.search(r'DRM_ASAHI_FEATURE_SPARSE_TILES\s*=\s*\(1UL\)\s*<<\s*(\d+)', uapi_text)
    if not m:
        print('FAIL: DRM_ASAHI_FEATURE_SPARSE_TILES missing from UAPI header')
        return 1
    sparse_shift = int(m.group(1))

    drm_text = (ASAHI / 'g18/drm.rs').read_text()
    file_text = (ASAHI / 'file.rs').read_text()

    if args.mutation == 'drop-g18-sparse-tiles':
        mutated = drm_text.replace('| crate::file::DRM_ASAHI_FEATURE_SPARSE_TILES', '', 1)
        assert mutated != drm_text
        drm_text = mutated
    elif args.mutation == 'drop-sparse-tiles-fn':
        mutated = drm_text.replace('fn sparse_tiles(&self) -> bool { true }', 'fn sparse_tiles(&self) -> bool { false }', 1)
        assert mutated != drm_text
        drm_text = mutated
    elif args.mutation == 'drop-tracked-route':
        mutated = drm_text.replace('fn tracked_submission(&self) -> bool { true }', 'fn tracked_submission(&self) -> bool { false }', 1)
        assert mutated != drm_text
        drm_text = mutated
    elif args.mutation == 'allow-non-single-page':
        mutated = file_text.replace('if sparse_tile && (!sparse_tiles || !single_page)', 'if sparse_tile && !sparse_tiles', 1)
        assert mutated != file_text
        file_text = mutated

    # Verify vm_bind routes tracked_submission() GPUs through vm_bind_g17 with sparse_tiles().
    if 'reg_data.gpu.tracked_submission()' not in file_text or \
       'return Self::vm_bind_g17(data, file, reg_data.gpu.sparse_tiles());' not in file_text:
        print('FAIL: file.rs must route tracked_submission() GPUs through vm_bind_g17(..., sparse_tiles())')
        return 1

    get_params = extract_fn(drm_text, 'fn get_params(&self, params: &mut uapi::drm_asahi_params_global) -> Result')
    sparse_tiles_fn = extract_fn(drm_text, 'fn sparse_tiles(&self) -> bool')
    tracked_fn = extract_fn(drm_text, 'fn tracked_submission(&self) -> bool')
    check_flags = extract_fn(file_text, 'fn check_map_flags(flags: u32, sparse_tiles: bool) -> Result')

    src = (
        HARNESS
        .replace('__SPARSE_SHIFT__', str(sparse_shift))
        .replace('__GET_PARAMS__', get_params)
        .replace('__SPARSE_TILES__', sparse_tiles_fn)
        .replace('__TRACKED_SUBMISSION__', tracked_fn)
        .replace('__CHECK_MAP_FLAGS__', check_flags)
    )

    with tempfile.TemporaryDirectory() as td:
        rs_path = Path(td) / 'g18_sparse_tiles_test.rs'
        bin_path = Path(args.out) if args.out else Path(td) / 'g18_sparse_tiles_test'
        rs_path.write_text(src)
        subprocess.run(['rustc', '--edition=2021', '--test', str(rs_path), '-o', str(bin_path)], check=True)
        run = subprocess.run([str(bin_path)])
        return run.returncode


if __name__ == '__main__':
    sys.exit(main())
