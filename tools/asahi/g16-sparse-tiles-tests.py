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
import shlex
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


def uapi_constants(directory: Path) -> str:
    """Use the host C compiler for enum values and the complete group-0 ABI."""
    enums = ('PER_COMMAND_INPUT_SYNCS EXACT_PRIOR_BARRIERS FRAGMENT_BARRIERS '
             'COMPUTE_NO_QUERY_ACCESS FEW_PRIMITIVES RENDER_RAY_QUERY '
             'BOUNDED_AS_BUILD SPARSE_TILES CUMULATIVE_SIGNALS').split()
    macros = ('ORDERED_FRAGMENT_BARRIERS SUBMIT_REFUSAL_UNTOUCHED RENDER_MESH_OUTPUT ZLS_DEPTH_ONLY '
              'TILE_BUFFER_48K COMPUTE_TI_SPILL_LAUNCH RENDER_STAGE_PREFIXES_V2').split()
    source = directory / 'params.c'
    binary = directory / 'params'
    lines = ['#include <stddef.h>', '#include <stdio.h>', '#include "asahi_drm.h"',
             'typedef struct drm_asahi_params_global Params;',
             '_Static_assert(sizeof(Params) == 624, "params size");',
             '_Static_assert(offsetof(Params, features) == 0, "feature offset");',
             '_Static_assert(sizeof(((Params *)0)->features) == 8, "feature width");',
             '_Static_assert(offsetof(Params, max_mesh_workgroups) == 616, "mesh offset");',
             '_Static_assert(sizeof(((Params *)0)->max_mesh_workgroups) == 4, "mesh width");',
             '_Static_assert(DRM_ASAHI_FEATURE_ZLS_DEPTH_ONLY == (1ULL << 58), "depth-only bit");',
             '_Static_assert(DRM_ASAHI_FEATURE_RENDER_MESH_OUTPUT == (1ULL << 38), "mesh bit");',
             '_Static_assert(DRM_ASAHI_RENDER_MESH_OUTPUT == (1U << 26), "render bit");',
             'int main(void) {']
    for feature in enums + macros:
        name = 'DRM_ASAHI_FEATURE_' + feature
        rust = 'drm_asahi_feature_' + name if feature in enums else name
        ty = 'u32' if feature in enums else 'u64'
        lines.append(rf'printf("pub const {rust}: {ty} = %llu;\n", (unsigned long long){name});')
    source.write_text('\n'.join(lines + ['return 0;', '}']) + '\n')
    subprocess.run(shlex.split(os.environ.get('CC', 'cc')) +
                   ['-std=gnu11', '-Werror', '-D__user=', '-I', str(UAPI_H.parent),
                    '-idirafter', str(UAPI_H.parents[1]), str(source), '-o', str(binary)], check=True)
    return subprocess.check_output([str(binary)], text=True)


def chip_rows(hardware: str) -> str:
    rows = []
    for chip in ('t6031', 't6030', 't8122', 't8132'):
        cfg = extract_fn(hardware, f'pub(crate) mod {chip} {{')
        fields = ('chip_id', 'gpu_generation', 'num_clusters', 'num_cores_per_cluster',
                  'supports_render_scs', 'supports_few_primitives', 'max_mesh_workgroups')
        values = [re.search(rf'\b{field}: (\w+),', cfg)[1] for field in fields]
        tile_kib = re.search(r'max_tile_buffer: super::sizes::TILE_BUFFER_(\d+)K,', cfg)[1]
        variant = re.search(r'gpu_variant: crate::hw::GpuVariant::(\w),', cfg)[1]
        rows.append('(' + ', '.join(values) + f", {tile_kib}, hw::GpuVariant::{variant})")
    return ',\n'.join(rows)


HARNESS = r'''
#![allow(dead_code, unused_imports, unused_variables, non_camel_case_types, non_upper_case_globals)]

type Error = i32;
type Result<T = ()> = std::result::Result<T, Error>;
const EIO: Error = -5;

mod uapi {
    __UAPI_CONSTANTS__

    #[repr(C)]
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
        pub core_masks: [u64; 64],
        pub vm_start: u64,
        pub vm_end: u64,
        pub vm_kernel_min_size: u64,
        pub max_commands_per_submission: u32,
        pub max_attachments: u32,
        pub command_timestamp_frequency_hz: u64,
        pub usc_generation: u32,
        pub gpu_hal_generation: u32,
        pub memory_limit: u64,
        pub client_memory_limit: u64,
        pub max_mesh_workgroups: u32,
        pub pad: u32,
    }
}

mod file {
    use super::uapi;
    __FILE_CONSTANTS__
}

mod g17 {
    pub mod sync_output {
        pub const FEATURE_CUMULATIVE_SIGNALS: u64 =
            crate::uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_CUMULATIVE_SIGNALS as u64;
    }
}

mod mmu {
    pub fn idle_vm_reclaim_feature() -> u64 {
        0
    }
}

mod hw {
    #[derive(Clone, Copy)]
    #[repr(u32)]
    __GPU_VARIANT__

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
    gpu_variant: hw::GpuVariant,
    gpu_revision: u32,
    chip_id: u32,
    num_clusters: u32,
    num_cores_per_cluster: u32,
    gpu_hal_generation: u32,
    max_tile_buffer: u32,
    pub supports_few_primitives: bool,
    pub supports_render_scs: bool,
    pub max_mesh_workgroups: u32,
}

impl Cfg {
    __MESH_PREDICATE__
    __ZLS_PREDICATE__
}

struct Abi(bool);
impl Abi {
    fn compute_ti_spill_launch(&self) -> bool {
        self.0
    }
}

struct Id {
    core_masks: [u32; 4],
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

fn mock_gpu(gen: u32, chip_id: u32, supports_render_scs: bool) -> Gpu {
    Gpu {
        cfg: Cfg {
            gpu_generation: gen,
            gpu_variant: hw::GpuVariant::G,
            gpu_revision: 0x20,
            chip_id,
            num_clusters: 1,
            num_cores_per_cluster: 10,
            gpu_hal_generation: 2,
            max_tile_buffer: hw::sizes::TILE_BUFFER_48K,
            supports_few_primitives: gen >= 16,
            supports_render_scs,
            max_mesh_workgroups: 0,
        },
        abi: Abi(false),
        id: Id { core_masks: [0; 4] },
        max_frequency_khz: 1_470_000,
    }
}

fn reply(gpu: &Gpu) -> uapi::drm_asahi_params_global {
    // SAFETY: the C reply contains only integer fields and arrays of integers.
    let mut params = unsafe { core::mem::zeroed() };
    fill_under_test::fill(gpu, &mut params).unwrap();
    params
}

#[test]
fn g16_and_g15_advertise_sparse_tiles() {
    use uapi::drm_asahi_params_global as Params;
    assert_eq!(core::mem::size_of::<Params>(), 624);
    assert_eq!(core::mem::offset_of!(Params, features), 0);
    assert_eq!(core::mem::offset_of!(Params, max_mesh_workgroups), 616);
    for (chip, generation, clusters, cores, scs, few, bound, tile_kib, variant) in [__CHIP_ROWS__] {
        let mut gpu = mock_gpu(generation, chip, scs);
        gpu.cfg.gpu_variant = variant;
        gpu.cfg.max_tile_buffer = tile_kib * 1024;
        gpu.abi = Abi(generation == 15);
        gpu.cfg.num_clusters = clusters;
        gpu.cfg.num_cores_per_cluster = cores;
        gpu.cfg.supports_few_primitives = few;
        gpu.cfg.max_mesh_workgroups = bound;
        gpu.id.core_masks[..clusters as usize].fill((1 << cores) - 1);
        let params = reply(&gpu);
        let qualified = chip != 0x6031;
        assert_ne!(params.features & file::DRM_ASAHI_FEATURE_SPARSE_TILES, 0);
        assert_ne!(params.features & (1 << 16), 0, "AS build {chip:#x}");
        // Gating render ray queries on render SCS is left to the T6031 bring-up.
        if qualified {
            assert_ne!(params.features & (1 << 15), 0, "ray query {chip:#x}");
        }
        assert_eq!(params.features & (1 << 38) != 0, qualified, "mesh {chip:#x}");
        assert_eq!(params.features & uapi::DRM_ASAHI_FEATURE_ZLS_DEPTH_ONLY != 0,
                   chip == 0x8132, "depth only {chip:#x}");
        assert_eq!(params.max_mesh_workgroups, bound);
        assert_eq!(bound != 0, qualified);
        assert_eq!(params.pad, 0);
        if !qualified {
            assert_eq!((params.gpu_generation, params.gpu_variant), (15, b'C' as u32));
            assert_eq!((params.num_clusters_total, params.num_cores_per_cluster), (4, 10));
            assert_eq!(params.features & ((1 << 46) | (1 << 13)), 0);
            assert_ne!(params.features & (1 << 47), 0);
            assert_eq!(&params.core_masks[..4], &[0x3ff; 4]);
        }
        // Model a zero-initialized caller receiving only a legacy prefix.
        // SAFETY: the checked repr(C) layout has no padding and fill starts zeroed.
        let wire = unsafe { core::slice::from_raw_parts((&params as *const Params).cast::<u8>(), 624) };
        for size in [600, 616, 620, 624] {
            let mut buf = [0u8; 624];
            buf[..size].copy_from_slice(&wire[..size]);
            assert_eq!(u64::from_ne_bytes(buf[..8].try_into().unwrap()), params.features);
            assert_eq!(u32::from_ne_bytes(buf[616..620].try_into().unwrap()),
                       if size >= 620 { bound } else { 0 });
        }
    }
}

#[test]
fn mesh_bound_and_scs_are_independent() {
    for generation in [14, 15, 16] {
        for scs in [false, true] {
            let mut ray = None;
            for bound in [0, 1, 0x10001] {
                let mut gpu = mock_gpu(generation, 0, scs);
                gpu.cfg.max_mesh_workgroups = bound;
                let params = reply(&gpu);
                assert_eq!(params.features & (1 << 38) != 0, generation >= 15 && bound != 0);
                let bit = params.features & (1 << 15) != 0;
                assert!(generation >= 15 || !bit);
                assert_eq!(*ray.get_or_insert(bit), bit, "ray query follows the mesh bound");
                assert_eq!(params.features & (1 << 16) != 0, generation >= 15);
                assert_eq!(params.max_mesh_workgroups, bound);
            }
        }
    }
}
'''


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path)
    parser.add_argument(
        '--mutation',
        choices=('drop-g16-sparse-tiles', 'drop-tracked-route', 'allow-non-single-page',
                 'force-mesh', 'force-ray', 'truncate-features', 'drop-mesh-bound'),
    )
    args = parser.parse_args()

    params_src = (ASAHI / 'g16/params.rs').read_text(encoding='utf-8')
    g16_mod = (ASAHI / 'g16/mod.rs').read_text(encoding='utf-8')
    file_rs = (ASAHI / 'file.rs').read_text(encoding='utf-8')
    bind_rs = (ASAHI / 'mmu/bind.rs').read_text(encoding='utf-8')

    hardware = (ASAHI / 'g16/hw.rs').read_text(encoding='utf-8')
    mesh_predicate = extract_fn(hardware, 'pub(crate) const fn supports_mesh_output(')
    fill_fn = extract_fn(params_src, 'pub(crate) fn fill(')
    mutations = {
        'force-mesh': ('if gpu.cfg.supports_mesh_output()', 'if true'),
        'force-ray': ('if gpu.cfg.gpu_generation >= 15 {', 'if true {'),
        'truncate-features': ('Ok(())', 'params.features &= 0xffff_ffff; Ok(())'),
        'drop-mesh-bound': ('params.max_mesh_workgroups = gpu.cfg.max_mesh_workgroups;', ''),
    }
    if args.mutation in mutations:
        before, after = mutations[args.mutation]
        assert fill_fn.count(before) == 1
        fill_fn = fill_fn.replace(before, after)
    elif args.mutation == 'drop-g16-sparse-tiles':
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
    constants = []
    for name in sorted(set(re.findall(r'file::(DRM_ASAHI_FEATURE_\w+)', params_src))):
        start = file_rs.index('pub(crate) const ' + name + ':')
        constants.append(file_rs[start:file_rs.index(';', start) + 1])
    code = (
        HARNESS
        .replace('__FILE_CONSTANTS__', '\n'.join(constants))
        .replace('__CHIP_ROWS__', chip_rows(hardware))
        .replace('__FILL_FN__', fill_host)
        .replace('__MESH_PREDICATE__', mesh_predicate)
        .replace('__GPU_VARIANT__', extract_fn((ASAHI / 'hw/mod.rs').read_text(), 'pub(crate) enum GpuVariant'))
        .replace('__ZLS_PREDICATE__', extract_fn(hardware, 'pub(crate) const fn supports_zls_depth_only('))
    )

    rustc = os.environ.get('RUSTC', 'rustc')
    with tempfile.TemporaryDirectory(prefix='g16-sparse-tiles-') as tmp:
        out_dir = args.out if args.out else Path(tmp)
        out_dir.mkdir(parents=True, exist_ok=True)
        rs_path = out_dir / 'g16_sparse_tiles_test.rs'
        bin_path = out_dir / 'g16_sparse_tiles_test'
        rs_path.write_text(code.replace('__UAPI_CONSTANTS__', uapi_constants(out_dir)), encoding='utf-8')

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
