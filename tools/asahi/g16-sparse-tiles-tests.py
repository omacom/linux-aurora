#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Verify G16 DRM_ASAHI_FEATURE_SPARSE_TILES advertisement and VM_BIND routing.

Extracts g16::params::fill() from drivers/gpu/drm/asahi/g16/params.rs and builds
it with rustc --test to confirm DRM_ASAHI_FEATURE_SPARSE_TILES is advertised on
G15 and G16 GPUs, and verifies that G16 routes batched VM_BIND through
vm_bind_g17() with DRM_ASAHI_BIND_SPARSE_TILE and SINGLE_PAGE validation.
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

type Error = i32;
type Result<T = ()> = std::result::Result<T, Error>;
const EIO: Error = -5;

mod uapi {
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_PER_COMMAND_INPUT_SYNCS: u32 = 1 << 6;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_EXACT_PRIOR_BARRIERS: u32 = 1 << 7;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_FRAGMENT_BARRIERS: u32 = 1 << 8;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_COMPUTE_NO_QUERY_ACCESS: u32 = 1 << 9;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_FEW_PRIMITIVES: u32 = 1 << 10;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_RENDER_RAY_QUERY: u32 = 1 << 11;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_BOUNDED_AS_BUILD: u32 = 1 << 12;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_SPARSE_TILES: u32 = 1 << __SPARSE_SHIFT__;
    pub const DRM_ASAHI_FEATURE_ORDERED_FRAGMENT_BARRIERS: u64 = 1 << 44;
    pub const DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED: u64 = 1 << 48;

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
        pub max_commands_per_submission: u32,
        pub max_attachments: u32,
        pub core_masks: [u64; 4],
    }
}

mod file {
    pub const DRM_ASAHI_FEATURE_RENDER_MESH_OUTPUT: u64 = 1 << 13;
    pub const DRM_ASAHI_FEATURE_TILE_BUFFER_48K: u64 = 1 << 14;
    pub const DRM_ASAHI_FEATURE_COMPUTE_TI_SPILL_LAUNCH: u64 = 1 << 15;
    pub const DRM_ASAHI_FEATURE_SPARSE_TILES: u64 =
        super::uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_SPARSE_TILES as u64;
    pub const DRM_ASAHI_FEATURE_RENDER_STAGE_PREFIXES_V2: u64 = 1 << 20;
}

mod g17 {
    pub mod sync_output {
        pub const FEATURE_CUMULATIVE_SIGNALS: u64 = 1 << 21;
    }
}

mod hw {
    pub mod sizes {
        pub const TILE_BUFFER_48K: u32 = 48 * 1024;
        pub const MAX_ATTACHMENTS: usize = 16;
    }
}

mod command {
    pub const MAX_COMMANDS: u32 = 64;
}

struct Cfg {
    gpu_generation: u32,
    gpu_variant: u8,
    gpu_revision: u32,
    chip_id: u32,
    num_clusters: u32,
    num_cores_per_cluster: u32,
    gpu_hal_generation: u32,
    max_tile_buffer: u32,
    pub supports_few_primitives: bool,
    pub max_mesh_workgroups: u32,
}

struct Abi(bool);
impl Abi {
    fn compute_ti_spill_launch(&self) -> bool {
        self.0
    }
}

struct Id {
    core_masks: [u32; 2],
}

struct Gpu {
    cfg: Cfg,
    abi: Abi,
    id: Id,
    max_frequency_khz: u32,
}

mod fill_under_test {
    use super::*;
    __FILL_FN__
}

fn mock_gpu(gen: u32) -> Gpu {
    Gpu {
        cfg: Cfg {
            gpu_generation: gen,
            gpu_variant: b'G',
            gpu_revision: 0x20,
            chip_id: 0x8132,
            num_clusters: 1,
            num_cores_per_cluster: 10,
            gpu_hal_generation: 2,
            max_tile_buffer: hw::sizes::TILE_BUFFER_48K,
            supports_few_primitives: gen >= 16,
            max_mesh_workgroups: 0,
        },
        abi: Abi(false),
        id: Id { core_masks: [0x3ff, 0] },
        max_frequency_khz: 1_470_000,
    }
}

#[test]
fn g16_and_g15_advertise_sparse_tiles() {
    for gen in [15u32, 16u32] {
        let gpu = mock_gpu(gen);
        let mut params = uapi::drm_asahi_params_global::default();
        fill_under_test::fill(&gpu, &mut params).expect("fill succeeds");
        assert_ne!(
            params.features & file::DRM_ASAHI_FEATURE_SPARSE_TILES,
            0,
            "generation {gen} must advertise DRM_ASAHI_FEATURE_SPARSE_TILES"
        );
    }
}
'''


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path)
    parser.add_argument(
        '--mutation',
        choices=('drop-g16-sparse-tiles', 'drop-tracked-route', 'allow-non-single-page'),
    )
    args = parser.parse_args()

    uapi_text = UAPI_H.read_text(encoding='utf-8')
    m = re.search(r'DRM_ASAHI_FEATURE_SPARSE_TILES\s*=\s*\(1UL\)\s*<<\s*(\d+)', uapi_text)
    if not m:
        print('FAIL line 1: DRM_ASAHI_FEATURE_SPARSE_TILES missing from UAPI header')
        return 1
    sparse_shift = m.group(1)

    params_src = (ASAHI / 'g16/params.rs').read_text(encoding='utf-8')
    g16_mod = (ASAHI / 'g16/mod.rs').read_text(encoding='utf-8')
    file_rs = (ASAHI / 'file.rs').read_text(encoding='utf-8')
    bind_rs = (ASAHI / 'mmu/bind.rs').read_text(encoding='utf-8')

    fill_fn = extract_fn(params_src, 'pub(crate) fn fill(')
    if args.mutation == 'drop-g16-sparse-tiles':
        needle = '| crate::file::DRM_ASAHI_FEATURE_SPARSE_TILES'
        if needle not in fill_fn:
            raise RuntimeError('mutation site missing: drop-g16-sparse-tiles')
        fill_fn = fill_fn.replace(needle, '', 1)
    elif args.mutation == 'drop-tracked-route':
        needle = '|| reg_data.gpu.tracked_submission()'
        if needle not in file_rs:
            raise RuntimeError('mutation site missing: drop-tracked-route')
        file_rs = file_rs.replace(needle, '', 1)
    elif args.mutation == 'allow-non-single-page':
        needle = 'if sparse_tile && !single_page {\n            return Err(EINVAL);\n        }'
        if needle not in bind_rs:
            raise RuntimeError('mutation site missing: allow-non-single-page')
        bind_rs = bind_rs.replace(needle, '', 1)

    # Check G16 VM_BIND routing & sparse tile invariants.
    tracked_fn = extract_fn(g16_mod, 'fn tracked_submission(&self) -> bool')
    batch_fn = extract_fn(g16_mod, 'fn bind_batch_limit(&self) -> Option<u32>')
    vm_bind_fn = extract_fn(file_rs, 'pub(crate) fn vm_bind(')
    vm_bind_g17_fn = extract_fn(file_rs, 'fn vm_bind_g17(')
    prep_fn = extract_fn(bind_rs, 'pub(crate) fn prepare_bind_object(')

    checks = [
        ('true' in tracked_fn, 'g16::Gpu::tracked_submission() must return true'),
        ('Some(params::MAX_BINDS)' in batch_fn, 'g16::Gpu::bind_batch_limit() must enable batches'),
        ('reg_data.gpu.tracked_submission()' in vm_bind_fn and 'Self::vm_bind_g17(' in vm_bind_fn,
         'File::vm_bind() must route tracked_submission() GPUs through vm_bind_g17()'),
        ('DRM_ASAHI_BIND_SPARSE_TILE' in vm_bind_g17_fn,
         'vm_bind_g17() must accept DRM_ASAHI_BIND_SPARSE_TILE'),
        ('if sparse_tile && !single_page' in prep_fn and 'return Err(EINVAL)' in prep_fn,
         'prepare_bind_object() must reject sparse_tile without single_page'),
    ]
    for ok, msg in checks:
        if not ok:
            print(f'FAIL line 1: {msg}')
            return 1

    # Rewrite crate:: / super:: paths inside extracted fill() for standalone host compilation.
    fill_host = (
        fill_fn
        .replace('crate::file::', 'file::')
        .replace('crate::g17::sync_output::', 'g17::sync_output::')
        .replace('super::command::', 'command::')
    )
    code = (
        HARNESS
        .replace('__SPARSE_SHIFT__', sparse_shift)
        .replace('__FILL_FN__', fill_host)
    )

    rustc = os.environ.get('RUSTC', 'rustc')
    with tempfile.TemporaryDirectory(prefix='g16-sparse-tiles-') as tmp:
        out_dir = args.out if args.out else Path(tmp)
        out_dir.mkdir(parents=True, exist_ok=True)
        rs_path = out_dir / 'g16_sparse_tiles_test.rs'
        bin_path = out_dir / 'g16_sparse_tiles_test'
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
