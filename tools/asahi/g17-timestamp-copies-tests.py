#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test for G17 render and compute end-timestamp copies.

Extracts the production timestamp resolution, fanout and feature-reporting code
from `drivers/gpu/drm/asahi/g17/{completion.rs,command.rs,mod.rs}` and builds
it with `rustc --test` against an in-memory timestamp buffer fixture to verify:
1. Render `ts_frag_end_copies` fans out `ticks[3]` (fragment end) across same-BO
   and cross-BO destinations, including after `disable_window()` (host
   predecessors) and alongside firmware-windowed primary `ts_frag.end`.
2. Compute `ts_end_copies` fans out `ticks[1]` (compute end) across same-BO and
   cross-BO destinations.
3. Zero/unused copy slots (`{handle: 0, offset: 0}`) are skipped cleanly, sparse
   slots and all 8 slots work, and copy-only commands still report
   `has_outputs() == true` and `Completion::has_timestamps() == true`.
4. Invalid copy entries are rejected before enqueueing: non-zero offset with
   zero handle (`-EINVAL`), misaligned copy offset (`-EINVAL`), out-of-bounds
   offset (`-ERANGE`), missing handle (`-ENOENT`), and oversized copy slices
   (`-EINVAL`).
5. `g17::Gpu::get_params()` advertises `DRM_ASAHI_FEATURE_RENDER_TIMESTAMP_COPIES`
   and `DRM_ASAHI_FEATURE_COMPUTE_TIMESTAMP_COPIES` on both G17P and M5.
"""
import argparse
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ASAHI = ROOT / 'drivers/gpu/drm/asahi'
G17 = ASAHI / 'g17'
UAPI_H = ROOT / 'include/uapi/drm/asahi_drm.h'


def extract_block(source: str, signature: str) -> str:
    assert source.count(signature) == 1, signature
    start = source.index(signature)
    brace = source.index('{', start)
    depth, end = 1, brace + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def extract_const(source: str, prefix: str) -> str:
    assert source.count(prefix) == 1, prefix
    start = source.index(prefix)
    end = source.index(';', start) + 1
    return source[start:end]


MUTATIONS = {
    'drop-render-feature': (
        'mod',
        'u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_RENDER_TIMESTAMP_COPIES)',
        '0u64',
    ),
    'drop-compute-feature': (
        'mod',
        'u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_COMPUTE_TIMESTAMP_COPIES)',
        '0u64',
    ),
    'drop-copy-fanout': (
        'completion',
        'for target in self.end_copies[..usize::from(self.copy_count)].iter().flatten() {',
        'for target in self.end_copies[..0].iter().flatten() {',
    ),
    'wrong-render-end-slot': (
        'completion',
        'let end_ticks = ticks[usize::from(self.end_slot)];',
        'let end_ticks = ticks[if self.allow_window { 3 } else { 1 }];',
    ),
    'drop-has-outputs-copies': (
        'completion',
        'self.copy_count != 0 || self.stamps.iter().any(Option::is_some)',
        'self.stamps.iter().any(Option::is_some)',
    ),
    'allow-misaligned-copy': (
        'completion',
        'if offset % size_of::<u64>() != 0 {\n        return Err(EINVAL);\n    }',
        'if false {\n        return Err(EINVAL);\n    }',
    ),
    'allow-zero-handle-offset': (
        'completion',
        'if timestamp.offset != 0 {\n            return Err(EINVAL);\n        }',
        'if false {\n            return Err(EINVAL);\n        }',
    ),
}

HARNESS = r'''
#![allow(dead_code, unused_imports, unused_variables, non_camel_case_types, non_upper_case_globals)]

use core::mem::size_of;
use core::pin::Pin;
use core::sync::atomic::{fence as barrier, AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
struct Error(i32);
impl From<core::num::TryFromIntError> for Error {
    fn from(_: core::num::TryFromIntError) -> Self {
        EINVAL
    }
}
type Result<T = ()> = std::result::Result<T, Error>;
const EINVAL: Error = Error(-22);
const ENOENT: Error = Error(-2);
const ERANGE: Error = Error(-34);
const EIO: Error = Error(-5);

type KBox<T> = Box<T>;

mod cfg {
    pub const COMMAND_TIMESTAMP_HZ: u64 = 24_000_000;
}

mod kernel {
    pub mod time {
        #[derive(Copy, Clone)]
        pub struct Delta(pub i64);
        impl Delta {
            pub fn from_micros(us: i64) -> Self { Self(us) }
        }
        pub mod delay {
            pub fn udelay(_: super::Delta) {}
        }
    }
}

mod uapi {
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_RENDER_TIMESTAMP_COPIES: u32 = 1 << __RENDER_SHIFT__;
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_COMPUTE_TIMESTAMP_COPIES: u32 = 1 << __COMPUTE_SHIFT__;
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

    #[repr(C)]
    #[derive(Copy, Clone, Default, Debug, PartialEq, Eq)]
    pub struct drm_asahi_timestamp {
        pub handle: u32,
        pub offset: u32,
    }

    #[repr(C)]
    #[derive(Copy, Clone, Default, Debug, PartialEq, Eq)]
    pub struct drm_asahi_timestamps {
        pub start: drm_asahi_timestamp,
        pub end: drm_asahi_timestamp,
    }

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

mod timestamp {
    use super::*;

    pub struct Bound {
        words: Vec<AtomicU64>,
        base_offset: usize,
        size: usize,
        window_iova: Option<u64>,
    }

    impl Bound {
        pub fn new(size: usize, window_iova: Option<u64>) -> Arc<Self> {
            assert!(size % 8 == 0);
            let words = (0..(size / 8))
                .map(|_| AtomicU64::new(u64::MAX))
                .collect();
            Arc::new(Self {
                words,
                base_offset: 0,
                size,
                window_iova,
            })
        }

        pub fn size(&self) -> usize {
            self.size
        }

        pub fn window_va(&self, offset: usize) -> Option<u64> {
            let base = self.window_iova?;
            if offset % 8 != 0 || offset.checked_add(8)? > self.size {
                return None;
            }
            Some(base + offset as u64)
        }

        pub fn timestamp_offset(&self, offset: usize) -> Result<usize> {
            if offset.checked_add(8).ok_or(EINVAL)? > self.size {
                return Err(ERANGE);
            }
            Ok(self.base_offset + offset)
        }

        pub fn write_timestamp(&self, offset: usize, value: u64) {
            assert_eq!(offset % 8, 0);
            self.words[offset / 8].store(value, Ordering::Relaxed);
        }

        pub fn read_timestamp(&self, offset: usize) -> Option<u64> {
            if offset % 8 != 0 || offset + 8 > self.size {
                return None;
            }
            Some(self.words[offset / 8].load(Ordering::Acquire))
        }
    }
}

mod file {
    use super::*;

    #[derive(Clone)]
    pub enum Object {
        TimestampBuffer(Arc<crate::timestamp::Bound>),
    }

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

mod xarray {
    use super::*;

    pub struct Guard<'a, T>(std::sync::MutexGuard<'a, BTreeMap<usize, T>>);

    impl<T> Guard<'_, KBox<T>> {
        pub fn get(&self, index: usize) -> Option<&T> {
            self.0.get(&index).map(|b| &**b)
        }
    }

    pub struct XArray<T> {
        inner: Mutex<BTreeMap<usize, T>>,
    }

    impl<T> XArray<T> {
        pub fn new() -> Self {
            Self {
                inner: Mutex::new(BTreeMap::new()),
            }
        }

        pub fn insert(&self, index: usize, value: T) {
            self.inner.lock().unwrap().insert(index, value);
        }

        pub fn lock(&self) -> Guard<'_, T> {
            Guard(self.inner.lock().unwrap())
        }
    }
}

mod completion {
    use super::*;
__COMPLETION_CODE__
}
use completion::*;

mod mmu {
    pub fn idle_vm_reclaim_feature() -> u64 { 0 }
}

mod module_parameters {
    pub struct Param(u32);
    impl Param { pub fn value(&self) -> u32 { self.0 } }
    pub static m5_mesh_storage_chunks: Param = Param(0);
}

mod sync_output {
    pub const FEATURE_CUMULATIVE_SIGNALS: u64 = 1 << 21;
}

mod pairs {
    pub fn compute_channels_per_owner() -> u8 { 1 }
}

mod command {
    pub const TILE_BUFFER_48K: u64 = 48 * 1024;
}

mod queue {
    pub mod render {
        pub mod m5_render_submission {
            pub fn depth_msaa_compression_enabled() -> bool { false }
        }
    }
}

fn compute_channel_features(_channels: u8) -> u64 { 0 }

fn ordered_partial_renders_feature(fragment_busy: bool) -> u64 {
    if fragment_busy { uapi::DRM_ASAHI_FEATURE_ORDERED_PARTIAL_RENDERS as u64 } else { 0 }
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
struct M5Board;
impl M5Board {
    fn g17p_regs(self) -> bool { false }
    fn firmware_cross_waits(self) -> bool { false }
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
            m5_board: m5_commands.then_some(M5Board),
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
            num_clusters: 4,
            num_cores: 10,
            core_masks: [0x3ff, 0x3ff],
        },
        max_frequency_khz: 1_578_000,
    }
}

fn ts(handle: u32, offset: u32) -> uapi::drm_asahi_timestamp {
    uapi::drm_asahi_timestamp { handle, offset }
}

fn pair(start: uapi::drm_asahi_timestamp, end: uapi::drm_asahi_timestamp) -> uapi::drm_asahi_timestamps {
    uapi::drm_asahi_timestamps { start, end }
}

#[test]
fn render_timestamp_copies_fan_out_frag_end_across_same_and_different_bos() {
    let xa = Box::pin(xarray::XArray::new());
    let bo1 = timestamp::Bound::new(128, None);
    let bo2 = timestamp::Bound::new(64, None);
    xa.insert(1, Box::new(file::Object::TimestampBuffer(bo1.clone())));
    xa.insert(2, Box::new(file::Object::TimestampBuffer(bo2.clone())));

    let copies = [
        ts(1, 32),
        ts(0, 0),
        ts(2, 0),
        ts(1, 48),
        ts(0, 0),
        ts(0, 0),
        ts(2, 56),
        ts(0, 0),
    ];
    let dest = Destinations::resolve(
        xa.as_ref(),
        &[pair(ts(1, 0), ts(1, 8)), pair(ts(1, 16), ts(1, 24))],
        &copies,
    )
    .expect("resolve render timestamps + copies");
    assert!(dest.has_outputs());

    let ticks = [24, 48, 72, 240];
    dest.write(ticks);

    assert_eq!(bo1.read_timestamp(0), Some(ticks_to_ns(24)));
    assert_eq!(bo1.read_timestamp(8), Some(ticks_to_ns(48)));
    assert_eq!(bo1.read_timestamp(16), Some(ticks_to_ns(72)));
    assert_eq!(bo1.read_timestamp(24), Some(ticks_to_ns(240)));
    // Copies receive ticks[3] (fragment end).
    assert_eq!(bo1.read_timestamp(32), Some(ticks_to_ns(240)));
    assert_eq!(bo1.read_timestamp(40), Some(u64::MAX));
    assert_eq!(bo1.read_timestamp(48), Some(ticks_to_ns(240)));
    assert_eq!(bo2.read_timestamp(0), Some(ticks_to_ns(240)));
    assert_eq!(bo2.read_timestamp(8), Some(u64::MAX));
    assert_eq!(bo2.read_timestamp(56), Some(ticks_to_ns(240)));
}

#[test]
fn render_copies_keep_frag_end_slot_after_disable_window() {
    let xa = Box::pin(xarray::XArray::new());
    let bo = timestamp::Bound::new(64, Some(0x1000_0000));
    xa.insert(1, Box::new(file::Object::TimestampBuffer(bo.clone())));

    let mut dest = Destinations::resolve(
        xa.as_ref(),
        &[pair(ts(0, 0), ts(0, 0)), pair(ts(0, 0), ts(1, 0))],
        &[ts(1, 8), ts(0, 0), ts(0, 0), ts(0, 0), ts(0, 0), ts(0, 0), ts(0, 0), ts(0, 0)],
    )
    .unwrap();
    dest.disable_window();
    assert_eq!(dest.window_vas(), [0; 4]);

    dest.write([100, 200, 300, 480]);
    assert_eq!(bo.read_timestamp(0), Some(ticks_to_ns(480)));
    assert_eq!(bo.read_timestamp(8), Some(ticks_to_ns(480)));
}

#[test]
fn render_windowed_primary_still_fans_out_host_copies() {
    let xa = Box::pin(xarray::XArray::new());
    let bo_win = timestamp::Bound::new(64, Some(0x2000_0000));
    let bo_copy = timestamp::Bound::new(64, Some(0x3000_0000));
    xa.insert(1, Box::new(file::Object::TimestampBuffer(bo_win.clone())));
    xa.insert(2, Box::new(file::Object::TimestampBuffer(bo_copy.clone())));

    let dest = Destinations::resolve(
        xa.as_ref(),
        &[pair(ts(0, 0), ts(0, 0)), pair(ts(0, 0), ts(1, 16))],
        &[ts(2, 24), ts(0, 0), ts(0, 0), ts(0, 0), ts(0, 0), ts(0, 0), ts(0, 0), ts(0, 0)],
    )
    .unwrap();
    // Only primary fragment end goes through the firmware window.
    assert_eq!(dest.window_vas(), [0, 0, 0, 0x2000_0010]);
    // Simulate firmware writing the primary window stamp before retirement.
    bo_win.write_timestamp(16, ticks_to_ns(720));

    dest.write([24, 48, 96, 720]);
    assert_eq!(bo_win.read_timestamp(16), Some(ticks_to_ns(720)));
    assert_eq!(bo_copy.read_timestamp(24), Some(ticks_to_ns(720)));
}

#[test]
fn compute_timestamp_copies_fan_out_compute_end_and_all_eight_slots() {
    let xa = Box::pin(xarray::XArray::new());
    let bo1 = timestamp::Bound::new(128, None);
    let bo2 = timestamp::Bound::new(128, None);
    xa.insert(1, Box::new(file::Object::TimestampBuffer(bo1.clone())));
    xa.insert(2, Box::new(file::Object::TimestampBuffer(bo2.clone())));

    let copies = [
        ts(1, 16),
        ts(1, 24),
        ts(1, 32),
        ts(1, 40),
        ts(2, 0),
        ts(2, 8),
        ts(2, 16),
        ts(2, 24),
    ];
    let dest = Destinations::resolve(
        xa.as_ref(),
        &[pair(ts(1, 0), ts(1, 8))],
        &copies,
    )
    .expect("resolve compute timestamps + 8 copies");
    assert!(dest.has_outputs());
    assert_eq!(dest.window_vas(), [0; 4]);

    dest.write([120, 960, 0, 0]);
    assert_eq!(bo1.read_timestamp(0), Some(ticks_to_ns(120)));
    assert_eq!(bo1.read_timestamp(8), Some(ticks_to_ns(960)));
    for off in [16, 24, 32, 40] {
        assert_eq!(bo1.read_timestamp(off), Some(ticks_to_ns(960)));
    }
    for off in [0, 8, 16, 24] {
        assert_eq!(bo2.read_timestamp(off), Some(ticks_to_ns(960)));
    }
    assert_eq!(bo1.read_timestamp(48), Some(u64::MAX));
    assert_eq!(bo2.read_timestamp(32), Some(u64::MAX));
}

#[test]
fn copy_only_commands_report_has_outputs_and_write_end_timestamp() {
    let xa = Box::pin(xarray::XArray::new());
    let bo = timestamp::Bound::new(64, None);
    xa.insert(1, Box::new(file::Object::TimestampBuffer(bo.clone())));

    let render_only = Destinations::resolve(
        xa.as_ref(),
        &[pair(ts(0, 0), ts(0, 0)), pair(ts(0, 0), ts(0, 0))],
        &[ts(0, 0), ts(1, 8)],
    )
    .unwrap();
    assert!(render_only.has_outputs());
    render_only.write([10, 20, 30, 360]);
    assert_eq!(bo.read_timestamp(8), Some(ticks_to_ns(360)));

    let compute_only = Destinations::resolve(
        xa.as_ref(),
        &[pair(ts(0, 0), ts(0, 0))],
        &[ts(1, 16)],
    )
    .unwrap();
    assert!(compute_only.has_outputs());
    compute_only.write([10, 480, 0, 0]);
    assert_eq!(bo.read_timestamp(16), Some(ticks_to_ns(480)));

    let empty = Destinations::resolve(
        xa.as_ref(),
        &[pair(ts(0, 0), ts(0, 0))],
        &[ts(0, 0); MAX_TIMESTAMP_COPIES],
    )
    .unwrap();
    assert!(!empty.has_outputs());
}

#[test]
fn invalid_copy_slots_are_rejected() {
    let xa = Box::pin(xarray::XArray::new());
    let bo = timestamp::Bound::new(64, None);
    xa.insert(1, Box::new(file::Object::TimestampBuffer(bo)));

    // Unused slot with non-zero offset -> EINVAL.
    assert_eq!(
        Destinations::resolve(xa.as_ref(), &[pair(ts(0, 0), ts(0, 0))], &[ts(0, 8)]).err(),
        Some(EINVAL)
    );
    // Misaligned offsets -> EINVAL.
    for off in [1u32, 2, 4, 7, 12, 60] {
        assert_eq!(
            Destinations::resolve(xa.as_ref(), &[pair(ts(0, 0), ts(0, 0))], &[ts(1, off)]).err(),
            Some(EINVAL)
        );
    }
    // Out-of-bounds aligned offsets -> ERANGE.
    for off in [64u32, 72, u32::MAX & !7] {
        assert_eq!(
            Destinations::resolve(xa.as_ref(), &[pair(ts(0, 0), ts(0, 0))], &[ts(1, off)]).err(),
            Some(ERANGE)
        );
    }
    // Unknown handle -> ENOENT.
    assert_eq!(
        Destinations::resolve(xa.as_ref(), &[pair(ts(0, 0), ts(0, 0))], &[ts(99, 0)]).err(),
        Some(ENOENT)
    );
    // Too many copy entries (> MAX_TIMESTAMP_COPIES) -> EINVAL.
    assert_eq!(
        Destinations::resolve(
            xa.as_ref(),
            &[pair(ts(0, 0), ts(0, 0))],
            &[ts(0, 0); MAX_TIMESTAMP_COPIES + 1],
        )
        .err(),
        Some(EINVAL)
    );
    // Invalid primary timestamp slice lengths -> EINVAL.
    assert_eq!(Destinations::resolve(xa.as_ref(), &[], &[]).err(), Some(EINVAL));
    assert_eq!(
        Destinations::resolve(
            xa.as_ref(),
            &[pair(ts(0, 0), ts(0, 0)); 3],
            &[],
        )
        .err(),
        Some(EINVAL)
    );
}

#[test]
fn get_params_advertises_render_and_compute_timestamp_copies() {
    let want = u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_RENDER_TIMESTAMP_COPIES)
        | u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_COMPUTE_TIMESTAMP_COPIES);
    assert_eq!(want, (1u64 << 4) | (1u64 << 5));
    for (chip_id, m5) in [
        (0x8140, false),
        (0x6040, false),
        (0x6041, false),
        (0x8142, true),
        (0x6050, true),
    ] {
        let gpu = mock_gpu(chip_id, m5);
        let mut params = uapi::drm_asahi_params_global::default();
        gpu.get_params(&mut params).expect("get_params must succeed");
        assert_eq!(
            params.features & want,
            want,
            "chip {chip_id:#x} (m5={m5}) must advertise render and compute timestamp copies"
        );
    }
}
'''


def build(mutation=None) -> str:
    files = {
        'completion': (G17 / 'completion.rs').read_text(encoding='utf-8'),
        'command': (G17 / 'command.rs').read_text(encoding='utf-8'),
        'mod': (G17 / 'mod.rs').read_text(encoding='utf-8'),
        'uapi': UAPI_H.read_text(encoding='utf-8'),
    }
    if mutation is not None:
        key, old, new = MUTATIONS[mutation]
        assert files[key].count(old) == 1, (mutation, old)
        files[key] = files[key].replace(old, new, 1)

    comp = files['completion']
    cmd = files['command']
    mod = files['mod']
    uapi = files['uapi']

    # Structural wiring assertions across command.rs and completion.rs.
    assert 'no_timestamp_copies' not in cmd, 'g17/command.rs must not reject timestamp copies'
    resolve_ts = extract_block(cmd, 'pub(crate) fn resolve_timestamps(')
    assert '&cmd.ts_frag_end_copies' in resolve_ts, 'render must pass ts_frag_end_copies'
    assert '&cmd.ts_end_copies' in resolve_ts, 'compute must pass ts_end_copies'
    has_ts = extract_block(comp, 'pub(crate) fn has_timestamps(&self) -> bool')
    assert 'destinations.has_outputs()' in has_ts, 'Completion::has_timestamps must delegate to has_outputs()'

    render_shift = re.search(
        r'DRM_ASAHI_FEATURE_RENDER_TIMESTAMP_COPIES\s*=\s*\(1UL\)\s*<<\s*(\d+)', uapi
    ).group(1)
    compute_shift = re.search(
        r'DRM_ASAHI_FEATURE_COMPUTE_TIMESTAMP_COPIES\s*=\s*\(1UL\)\s*<<\s*(\d+)', uapi
    ).group(1)
    sparse_shift = re.search(
        r'DRM_ASAHI_FEATURE_SPARSE_TILES\s*=\s*\(1UL\)\s*<<\s*(\d+)', uapi
    ).group(1)

    # Extract the entire timestamp-destination section of completion.rs verbatim
    # (skipping the UAPI layout const assert, which relies on full drm_asahi_cmd_* structs).
    start = comp.index('pub(crate) const MAX_TIMESTAMP_COPIES: usize =')
    end = comp.index('/// Public outputs do not own physical command resources')
    comp_section = comp[start:end]
    comp_section = re.sub(r'const _: \(\) = \{.*?\};\n', '', comp_section, count=1, flags=re.S)
    # Expose private helpers/methods for the sibling test module.
    comp_section = comp_section.replace('fn window_vas(&self)', 'pub(super) fn window_vas(&self)')
    comp_section = comp_section.replace('fn write(&self, ticks: [u64; 4])', 'pub(super) fn write(&self, ticks: [u64; 4])')
    comp_section = comp_section.replace('fn ticks_to_ns(', 'pub(super) fn ticks_to_ns(')

    m5_features = extract_const(mod, 'const M5_FEATURES: u64 =')
    m5_msaa = extract_const(mod, 'const M5_MSAA_COMPRESSION_FEATURES: u64 =')
    get_params = extract_block(
        mod, 'fn get_params(&self, params: &mut uapi::drm_asahi_params_global) -> Result'
    )

    return (
        HARNESS
        .replace('__RENDER_SHIFT__', render_shift)
        .replace('__COMPUTE_SHIFT__', compute_shift)
        .replace('__SPARSE_SHIFT__', sparse_shift)
        .replace('__COMPLETION_CODE__', comp_section)
        .replace('__M5_FEATURES__', m5_features)
        .replace('__M5_MSAA__', m5_msaa)
        .replace('__GET_PARAMS_FN__', get_params)
    )


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    ap.add_argument('--out', '--output', dest='output', type=Path)
    args = ap.parse_args()

    code = build(args.mutation)
    rustc = os.environ.get('RUSTC', 'rustc')
    with tempfile.TemporaryDirectory(prefix='g17-timestamp-copies-') as td:
        rs_path = Path(td) / 'test.rs'
        bin_path = args.output if args.output else Path(td) / 'g17_timestamp_copies_test'
        rs_path.write_text(code, encoding='utf-8')
        comp = subprocess.run(
            [rustc, '--edition=2021', '--test', '--cfg', 'CONFIG_KUNIT="y"', str(rs_path), '-o', str(bin_path)],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        if comp.returncode != 0:
            sys.stdout.write(comp.stdout)
            return comp.returncode
        run = subprocess.run([str(bin_path)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        sys.stdout.write(run.stdout)
        return run.returncode


if __name__ == '__main__':
    sys.exit(main())
