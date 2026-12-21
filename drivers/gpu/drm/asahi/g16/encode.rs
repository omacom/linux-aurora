// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! M4 HAL200 work-image and microsequence encoders (25G83 and 26B123 work layouts).
//!
//! Pure byte builders over retained firmware/client addresses. Allocation,
//! address-range admission, owner leases, cache visibility and publication are
//! performed by the engine; these routines never mutate live allocator state.

use kernel::{prelude::*, uapi};

use super::fw::graph::{manager, pools};
use super::fw::work::{self, barrier, compute, fs, initbm, scene, ta, REG_RECORD};
use super::hw;

/// Stores `v` little-endian at `off`. Every offset is a literal inside a fixed-size image; an
/// out-of-range store is dropped rather than panicking.
#[inline(always)]
fn put(b: &mut [u8], off: usize, v: &[u8]) {
    if let Some(dst) = b.get_mut(off..off + v.len()) {
        dst.copy_from_slice(v);
    }
}

#[inline(always)]
fn put8(b: &mut [u8], off: usize, v: u8) {
    put(b, off, &[v]);
}

#[inline(always)]
fn put16(b: &mut [u8], off: usize, v: u16) {
    put(b, off, &v.to_le_bytes());
}

#[inline(always)]
fn put32(b: &mut [u8], off: usize, v: u32) {
    put(b, off, &v.to_le_bytes());
}

#[inline(always)]
fn put64(b: &mut [u8], off: usize, v: u64) {
    put(b, off, &v.to_le_bytes());
}

/// `DIV_ROUND_UP`.
const fn div_round_up(n: u64, d: u64) -> u64 {
    n.div_ceil(d)
}

/// `round_up` / `ALIGN` to a power of two, wrapping on overflow (no panic).
const fn align(n: u64, a: u64) -> u64 {
    n.wrapping_add(a - 1) & !(a - 1)
}

/// Native M4 stage target: a 32-bit addition of 0x100, including zero on wrap.
/// Logical host ordinals remain monotonic; zero is not an unpublished sentinel.
pub(crate) const fn stamp_seed(_seed: u32, n: u64) -> u32 {
    (n as u32).wrapping_mul(0x100)
}

/// M4 stage target, independent of the diagnostic engine identifier.
pub(crate) const fn stamp(n: u64) -> u32 {
    stamp_seed(0, n)
}

/// 32-bit compact pointer of a GVA in the compact window.
pub(crate) const fn compact(gva: u64) -> u64 {
    gva.wrapping_sub(0x1000000000)
}

/// Packed UMA page-table cache (PTC) policy word written to `0xa5a1` (TA), `0xa5a9` (FS),
/// and `0xa599` (compute): low 16 bits = min entries, bits 31..16 = mid entries, bits 63..32 =
/// max entries.
pub(super) const fn uma_ptc_word(min: u16, mid: u16, max: u16) -> u64 {
    (min as u64) | ((mid as u64) << 16) | ((max as u64) << 32)
}

/// Packed DUPM resource-control word written to `0xd419` (TA), `0xd429` (FS), and `0xd411`
/// (compute): lower and upper 32-bit resource-allocation limits.
pub(super) const fn dupm_control_word(lo: u32, hi: u32) -> u64 {
    (lo as u64) | ((hi as u64) << 32)
}

/// Default DUPM resource-control word shared by TA, FS and compute work items.
pub(super) const DEFAULT_DUPM_CONTROL: u64 = dupm_control_word(1, 2);

/// Default per-stage hardware control word written to `0x101e1`/`0x12099` (TA),
/// `0x101e9`/`0x120a1` (FS), and `0x101d9`/`0x12091` (compute).
pub(super) const STAGE_CTRL_DEFAULT: u64 = 0x1c;

/// Fragment tile-state base bits (`0x16068`) for G15 and G16+ hardware, plus the required
/// enable bit at bit 37.
const TILE_STATE_BASE_G15: u64 = 0x36011;
const TILE_STATE_BASE_G16: u64 = 0x3717f;
const TILE_STATE_ENABLE_BIT: u64 = 1 << 37;

#[path = "encode/compute.rs"]
mod compute_encoder;
use compute_encoder::put_generation;
#[allow(unused_imports)] // Pure encoder utilities are exercised by the host ABI harness.
pub(crate) use compute_encoder::{
    encode_compute, encode_compute_for, encode_compute_rt, init_compute_pool,
    preserve_compute_descriptor, validate_compute_descriptor, ComputeEncodeError, ComputeRefs,
    ComputeRt, COMPUTE_SCS_DRIVER_WORD,
};

/// Tiling geometry and register words of a render (accelerator count 2).
#[derive(Copy, Clone, Default, Debug, PartialEq, Eq)]
pub(crate) struct Geometry {
    pub(crate) tx: u32,
    pub(crate) ty: u32,
    pub(crate) bx: u32,
    pub(crate) by: u32,
    pub(crate) sx: u32,
    pub(crate) sy: u32,
    pub(crate) pixels: u32,
    pub(crate) screen: u32,
    pub(crate) blocks: u32,
    pub(crate) tiles: u32,
    pub(crate) region_stride: u32,
    pub(crate) tpc_stride: u32,
    pub(crate) isp_blocks: u32,
    pub(crate) utile_config: u32,
    pub(crate) layer_mode: u32,
    pub(crate) tilebuffer_control: u32,
    pub(crate) tile_mode: u32,
    pub(crate) isp_control: u32,
    pub(crate) e: u64,
    pub(crate) x_blocks: u64,
    pub(crate) y_blocks: u64,
    pub(crate) tilemap_bytes: u64,
    pub(crate) tpc_bytes: u64,
    pub(crate) layer_metadata: u64,
    pub(crate) native_tiles: u64,
}

impl Geometry {
    /// Rejects geometry that cannot fit the retained render storage. Admission and the
    /// final publication check use the same byte counts; this must run before any command
    /// in a userspace job can reach firmware.
    pub(crate) fn validate_capacity(&self, tpc: u64, tilemap: u64) -> Result {
        if self.tpc_bytes > tpc || self.tilemap_bytes > tilemap {
            return Err(E2BIG);
        }
        Ok(())
    }

    /// The geometry of render `u` with layer metadata at `heap` for single-cluster G16G.
    pub(crate) fn new(u: &uapi::drm_asahi_cmd_render, heap: u64) -> Self {
        Self::new_for(u, heap, 1, 16)
    }

    /// The geometry of render `u` with layer metadata at `heap` for a GPU with `num_clusters`
    /// clusters and `gpu_generation`. The render was validated (width, height, layers >= 1,
    /// samples 1, 2 or 4, utiles 16 or 32).
    pub(crate) fn new_for(
        u: &uapi::drm_asahi_cmd_render,
        heap: u64,
        num_clusters: u32,
        gpu_generation: u32,
    ) -> Self {
        let (w, h, l) = (
            u32::from(u.width_px),
            u32::from(u.height_px),
            u32::from(u.layers),
        );
        let empty =
            u.flags & uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_PROCESS_EMPTY_TILES != 0;
        let log2s = u32::from(u.samples).max(1).ilog2();
        let mut g = Geometry::default();

        g.tx = div_round_up(u64::from(w), 32) as u32;
        g.ty = div_round_up(u64::from(h), 32) as u32;
        g.bx = align(div_round_up(u64::from(g.tx), 4), 4) as u32;
        g.by = align(div_round_up(u64::from(g.ty), 4), 4) as u32;
        g.sx = g.bx * if u.utile_width_px == 16 { 2 } else { 1 };
        g.sy = g.by * if u.utile_height_px == 16 { 2 } else { 1 };
        g.e = (4 * u64::from(g.sx)) * (4 * u64::from(g.sy));
        g.pixels = w.wrapping_sub(1) | h.wrapping_sub(1) << 16;
        g.screen = g.tx.wrapping_sub(1) | g.ty.wrapping_sub(1) << 12;
        g.x_blocks = u64::from(g.bx) << 10 | u64::from(g.bx) << 18 | (3 * u64::from(g.bx));
        g.y_blocks = u64::from(g.by) << 18 | u64::from(g.by) << 10 | (3 * u64::from(g.by));
        g.blocks = g.bx * g.by;
        g.tiles = g.tx * g.ty;
        g.region_stride = (5 * g.e / 64) as u32;
        g.tpc_stride = (g.e / 8) as u32;
        g.isp_blocks = ((g.sx & 0x3fd) << 16) | (g.sy & 0x3fd);
        let utile_w = if u.utile_width_px == 32 {
            0x2000
        } else {
            0x1000
        };
        let utile_h = if u.utile_height_px == 32 {
            0x8000
        } else {
            0x4000
        };
        g.utile_config = utile_w | utile_h | log2s;
        g.tilemap_bytes = align(5 * g.e * u64::from(l), 0x1000);
        g.tpc_bytes = u64::from(num_clusters.max(1)) * g.e * 8 * u64::from(l);
        g.layer_metadata = heap + if l > 1 { 0x200 } else { 0 };
        g.layer_mode = if l == 1 {
            0x8000
        } else {
            0xc000 | (if empty { 0x2000 } else { 0x1000 }) | l.wrapping_sub(1)
        };
        g.tilebuffer_control = div_round_up(
            u64::from(u.sample_size_B)
                * u64::from(u.utile_width_px)
                * u64::from(u.utile_height_px)
                * u64::from(u.samples),
            2048,
        ) as u32
            | log2s << 17;
        g.tile_mode = 0x280 | u32::from(l > 1) | if empty { 1 << 16 } else { 0 };
        let few_primitives =
            u.flags & uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_FEW_PRIMITIVES != 0;
        g.isp_control = 0xc000 | (u.flags & (1 << 18)) | u32::from(few_primitives);
        let native_tiles_base = if gpu_generation < 16 {
            TILE_STATE_BASE_G15
        } else {
            TILE_STATE_BASE_G16
        };
        g.native_tiles = native_tiles_base
            | u64::from(l > 1) << 32
            | u64::from(g.tx.wrapping_sub(1)) << 44
            | u64::from(g.ty.wrapping_sub(1)) << 53
            | TILE_STATE_ENABLE_BIT
            | u64::from(g.utile_config & 0xf000) << 28;
        g
    }
}

/// Minimum M4 (`0x16c41`/`0x1ca40`) metadata size matching macOS (covers partial renders).
const CLUSTER_M4_MIN: u64 = 0x1c00;
/// Four-cluster metadata sizes matching `g17/buffer/target.rs` (M2, M3, M4 floor, M1 floor/block).
const CLUSTER_4C_M2_SIZE: u64 = 0x1180;
const CLUSTER_4C_M3_SIZE: u64 = 0x2800;
const CLUSTER_4C_M4_MIN: u64 = 0x10 * 128;
const CLUSTER_4C_M1_MIN: u64 = 0x4000;
const CLUSTER_4C_M1_BLOCK: u64 = 0x44;

/// Clustered tiling layout across the shared 64-segment tilemap buffer (`ct`) and per-pass
/// zeroed metadata buffer (`m2`, `m3`, `m4`, `m1`), plus the cluster control register words.
#[derive(Copy, Clone, Default, Debug, PartialEq, Eq)]
pub(crate) struct ClusterLayout {
    pub(crate) ct: u64,
    pub(crate) m1: u64,
    pub(crate) m2: u64,
    pub(crate) m3: u64,
    pub(crate) m4: u64,
    pub(crate) ct_bytes: u64,
    pub(crate) meta_bytes: u64,
    pub(crate) segment_control: u64,
    pub(crate) segment_index: u64,
    pub(crate) pb_pages: u64,
}

impl ClusterLayout {
    /// Tiler segment control (`0x1c890`), segment index (`0x1c918`), and minimum free PB pages
    /// (`0x1c9a8`) for a multi-cluster GPU.
    pub(crate) const fn cluster_control(num_clusters: u32) -> Option<(u64, u64, u64)> {
        let difference = match num_clusters {
            2 => 4u64,
            4 => 5u64,
            8 => 6u64,
            _ => return None,
        };
        Some((
            0x40 | (difference << 8) | (difference << 19),
            4,
            // Free parameter-buffer pages (0x1c9a8): 28 + 16 * clusters (0x3c on 2C, 0x5c on 4C).
            0x1c + 0x10 * num_clusters as u64,
        ))
    }

    /// Computes the clustered tilemap and metadata addresses and extents for `geo` on a GPU with
    /// `num_clusters` clusters.
    pub(crate) fn new_for(
        geo: &Geometry,
        ct_base: u64,
        meta_base: u64,
        num_clusters: u32,
    ) -> Option<Self> {
        let (segment_control, segment_index, pb_pages) = Self::cluster_control(num_clusters)?;
        let ct_raw = geo.e.checked_mul(64 * 5)?;
        let ct_bytes = ct_raw.checked_add(31)? & !31;
        let q = div_round_up(div_round_up(hw::client::PB_HEAP_SIZE, 0x8000), 0x1800);
        let m4_derived = (q + 1) * 8 * 64;
        let (m2_size, m3_size, m4_size, m1_size) = if num_clusters > 2 {
            let utiles_x = u64::from(geo.sx / geo.bx.max(1)).max(1);
            let utiles_y = u64::from(geo.sy / geo.by.max(1)).max(1);
            let utiles = utiles_x.checked_mul(utiles_y)?;
            let meta1_blocks = div_round_up(
                align(u64::from(geo.tx), 2)
                    .checked_mul(align(u64::from(geo.ty), 4))?
                    .checked_mul(utiles)?,
                0x1980,
            );
            let m1_raw = meta1_blocks.checked_mul(CLUSTER_4C_M1_BLOCK)?;
            let m1_aligned = (m1_raw.checked_add(127)? & !127).max(CLUSTER_4C_M1_MIN);
            (
                CLUSTER_4C_M2_SIZE,
                CLUSTER_4C_M3_SIZE,
                m4_derived.max(CLUSTER_M4_MIN).max(CLUSTER_4C_M4_MIN),
                m1_aligned,
            )
        } else {
            (0xc00, 0xa00, m4_derived.max(CLUSTER_M4_MIN), 0x80)
        };
        let m2_off = 0u64;
        let m3_off = align(m2_off.checked_add(m2_size)?, 32);
        let m4_off = align(m3_off.checked_add(m3_size)?, 128);
        let m1_off = align(m4_off.checked_add(m4_size)?, 128);
        let meta_bytes = m1_off.checked_add(m1_size)?;
        Some(ClusterLayout {
            ct: ct_base,
            m2: meta_base.checked_add(m2_off)?,
            m3: meta_base.checked_add(m3_off)?,
            m4: meta_base.checked_add(m4_off)?,
            m1: meta_base.checked_add(m1_off)?,
            ct_bytes,
            meta_bytes,
            segment_control,
            segment_index,
            pb_pages,
        })
    }
}

/// Clustered tiling eligibility for a render on a GPU with `num_clusters` clusters and TA
/// register profile `profile`.
///
/// `mode` (`params::vertex_clustering_mode`):
/// - `0`: disabled
/// - `1`: 1 layer, 1 sample, 32x32 utiles (`utile_config == 0xa000`, matching G15)
/// - `2`: 1 layer, 1 sample, any utile size (`32x32`, `32x16`, `16x32`, `16x16`)
/// - `3`: 1 layer, any utile size and sample count
pub(crate) fn cluster_eligible(
    u: &uapi::drm_asahi_cmd_render,
    geo: &Geometry,
    num_clusters: u32,
    profile: ta::RegProfile,
    mode: u32,
) -> bool {
    if mode == 0
        || num_clusters <= 1
        || !matches!(profile, ta::RegProfile::G15S)
        || ClusterLayout::cluster_control(num_clusters).is_none()
        || u.layers != 1
        || u.flags
            & (uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_NO_VERTEX_CLUSTERING
                | uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_FEW_PRIMITIVES)
            != 0
    {
        return false;
    }
    match mode {
        1 => geo.utile_config == 0xa000,
        2 => u.samples == 1,
        _ => true,
    }
}

/// Program address.
pub(crate) fn prog_addr(usc_base: u64, p: &uapi::drm_asahi_bg_eot) -> u64 {
    usc_base.wrapping_add(u64::from(p.usc & !63))
}

/// Program resource word, 64-bit with RSRC_SPEC_HI.
pub(crate) fn prog_rsrc(
    u: &uapi::drm_asahi_cmd_render,
    p: &uapi::drm_asahi_bg_eot,
    hi: u32,
) -> u64 {
    if u.flags & uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_RSRC_SPEC_HI != 0 {
        u64::from(hi) << 32 | u64::from(p.rsrc_spec)
    } else {
        u64::from(p.rsrc_spec)
    }
}

/// Register records.
pub(crate) fn regs(dst: &mut [u8], sel: &[u32], val: &[u64]) {
    for (i, (s, v)) in sel.iter().zip(val.iter()).enumerate() {
        put32(dst, REG_RECORD * i, *s);
        put64(dst, REG_RECORD * i + 4, *v);
    }
}

/// A barrier record waiting until the stamp at `stamp_va` reaches `wait`:
/// `event` names the producing event (0x70 TA, 0x71 FS, 15 compute), `own` is the waiter's stamp.
pub(crate) fn barrier(
    stamp_va: u64,
    wait: u32,
    event: u32,
    own: u32,
    _uuid: u32,
    ty: work::BarrierType,
) -> [u8; barrier::SIZE] {
    let mut x = [0u8; barrier::SIZE];

    put32(&mut x, 0x0, work::op::BARRIER);
    put64(&mut x, barrier::STAMP_VA, stamp_va);
    put64(&mut x, barrier::STAMP_VA2, stamp_va);
    put32(&mut x, barrier::WAIT, wait);
    put32(&mut x, barrier::EVENT, event);
    put32(&mut x, barrier::OWN, own);
    put32(&mut x, barrier::TYPE, ty as u32);
    x
}

#[path = "encode/render.rs"]
mod render_encoder;
#[allow(unused_imports)] // Includes private-tail variants rejected by the shared Mesa UAPI.
pub(crate) use render_encoder::{
    append_fs_timestamp_copies, encode_fs, encode_fs_for, encode_fs_rt, encode_ta, encode_ta_for,
    encode_ta_rt, fill_scene, initbm, render_attachments, render_attachments_for, scene,
    scene_prefix, scene_render, PassRefs, RenderRefs, StageRt, RENDER_SCS_ENABLE,
};
