// SPDX-License-Identifier: GPL-2.0-only

//! TOCTOU-safe single-copy shared-memory submission ring reader and
//! zero-dead-byte TLV command packet validator/decoder.
//!
//! Security invariant:
//! Userspace has RW access to the submission ring. Every packet is copied ONCE
//! out of shared memory into a private kernel buffer before ANY header, size,
//! VA, or TLV field is validated or consumed by the hardware encoder.

use kernel::prelude::*;
use kernel::uapi;

use crate::resources::{
    ComputePlan, ComputeStorage, M5Policy, RenderDemand, RenderPlan, RenderProgram,
};
use crate::rt;

pub(crate) const MAX_PKT_BYTES: u32 = uapi::DRM_AURORA_MAX_PKT_BYTES;
pub(crate) const MAX_SAMPLER_COUNT: u32 = 0x10000;

const PROCESS_EMPTY_TILES: u32 =
    uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_PROCESS_EMPTY_TILES;
const DBIAS_IS_INT: u32 = uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_DBIAS_IS_INT;
const FEW_PRIMITIVES: u32 = uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_FEW_PRIMITIVES;
const SHADER_WRITES: u32 = uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_SHADER_WRITES;
const VERTEX_SCRATCH: u32 = uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_VERTEX_SCRATCH;
const NO_VERTEX_CLUSTERING: u32 =
    uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_NO_VERTEX_CLUSTERING;
const WHOLE_ATTACHMENTS: u32 = uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_WHOLE_ATTACHMENTS;
const MESH_OUTPUT: u32 = uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_MESH_OUTPUT;
/// Render flags every tier takes (stock g16/command.rs:573-592, g17/command.rs:65-72).
const RENDER_FLAGS: u32 = PROCESS_EMPTY_TILES | DBIAS_IS_INT | FEW_PRIMITIVES | MESH_OUTPUT;
/// Render flags only the HAL300 command set takes (stock g17/command.rs:69, 842-849).
const M5_RENDER_FLAGS: u32 = SHADER_WRITES | WHOLE_ATTACHMENTS;

const AS_BUILD: u32 = uapi::drm_aurora_compute_flags_DRM_AURORA_COMPUTE_AS_BUILD;
/// Every tier takes it (stock g16/command.rs:687 and 1413, g17/command.rs:999-1013).
const NO_QUERY_ACCESS: u32 = uapi::drm_aurora_compute_flags_DRM_AURORA_COMPUTE_NO_QUERY_ACCESS;
/// Compute flags of the HAL300 command set, which has no AS-build flag (stock
/// g17/command.rs:999-1013).
const M5_COMPUTE_FLAGS: u32 = uapi::drm_aurora_compute_flags_DRM_AURORA_COMPUTE_USES_MATRIX
    | uapi::drm_aurora_compute_flags_DRM_AURORA_COMPUTE_VISIBLE_COMPLETION
    | NO_QUERY_ACCESS;

pub(crate) const COST_AUTO: u32 = uapi::drm_aurora_compute_flags_DRM_AURORA_COMPUTE_COST_AUTO;
pub(crate) const COST_LIGHT: u32 = uapi::drm_aurora_compute_flags_DRM_AURORA_COMPUTE_COST_LIGHT;
pub(crate) const COST_HEAVY: u32 = uapi::drm_aurora_compute_flags_DRM_AURORA_COMPUTE_COST_HEAVY;
pub(crate) const COST_MASK: u32 = COST_AUTO | COST_LIGHT | COST_HEAVY;

const HDR_SIZE: usize = core::mem::size_of::<uapi::drm_aurora_pkt_hdr>();
const SUB_SIZE: usize = core::mem::size_of::<uapi::drm_aurora_sub_hdr>();
const RENDER_SIZE: usize = core::mem::size_of::<uapi::drm_aurora_pkt_render>();
static_assert!(RENDER_SIZE == 256);
static_assert!(core::mem::offset_of!(uapi::drm_aurora_pkt_render, bg) == 176);
const COMPUTE_SIZE: usize = core::mem::size_of::<uapi::drm_aurora_pkt_compute>();
static_assert!(COMPUTE_SIZE == 56);
const PROGRAM_SIZE: usize = core::mem::size_of::<uapi::drm_aurora_compute_program>();
/// Most compute programs one packet can carry within [`MAX_PKT_BYTES`].
pub(crate) const MAX_COMPUTE_PROGRAMS: usize =
    (MAX_PKT_BYTES as usize - HDR_SIZE - COMPUTE_SIZE - SUB_SIZE) / PROGRAM_SIZE;
const RENDER_PROGRAM_SIZE: usize = core::mem::size_of::<uapi::drm_aurora_render_program>();
/// Most render programs one packet can carry within [`MAX_PKT_BYTES`].
/// A render's fragment attachments at most (stock `MAX_ATTACHMENTS`, g17/command.rs:39).
pub(crate) const MAX_ATTACHMENTS: usize = uapi::DRM_AURORA_MAX_ATTACHMENTS as usize;
const ATTACHMENT_SIZE: usize = core::mem::size_of::<uapi::drm_aurora_attachment>();
pub(crate) const MAX_RENDER_PROGRAMS: usize =
    (MAX_PKT_BYTES as usize - HDR_SIZE - RENDER_SIZE - SUB_SIZE) / RENDER_PROGRAM_SIZE;
const RENDER_PROGRAM_V2_SIZE: usize = core::mem::size_of::<uapi::drm_aurora_render_program_v2>();
/// Most version-2 render programs one packet can carry within [`MAX_PKT_BYTES`].
pub(crate) const MAX_RENDER_PROGRAMS_V2: usize =
    (MAX_PKT_BYTES as usize - HDR_SIZE - RENDER_SIZE - SUB_SIZE) / RENDER_PROGRAM_V2_SIZE;

const _: () = {
    /* Every packet fits the smallest ring a queue can have. */
    assert!(MAX_PKT_BYTES <= crate::chip::MIN_RING_BYTES);
    assert!(HDR_SIZE == 8);
    assert!(SUB_SIZE == 8);
    assert!(RENDER_SIZE % 8 == 0);
    assert!(COMPUTE_SIZE % 8 == 0);
    assert!(PROGRAM_SIZE % 8 == 0);
    assert!(MAX_COMPUTE_PROGRAMS >= 1 && MAX_COMPUTE_PROGRAMS <= u16::MAX as usize);
    assert!(RENDER_PROGRAM_SIZE % 8 == 0);
    assert!(MAX_RENDER_PROGRAMS >= 1 && MAX_RENDER_PROGRAMS <= u16::MAX as usize);
    assert!(RENDER_PROGRAM_V2_SIZE == RENDER_PROGRAM_SIZE + 8);
    assert!(MAX_RENDER_PROGRAMS_V2 >= 1 && MAX_RENDER_PROGRAMS_V2 <= u16::MAX as usize);
    assert!(ATTACHMENT_SIZE == 24);
};

/// What a render or compute packet may ask of the chip (stock `g17/command.rs:850-880` and
/// `1012-1020` for SKSM, `g16/command.rs:1260-1290` and `1413-1421` for Classic).
#[derive(Clone, Copy)]
pub(crate) struct RenderLimits {
    /// Tile buffer bytes a utile may use: sample size x utile area x samples.
    pub(crate) max_tile_buffer: u32,
    /// 8 samples per pixel (M5).
    pub(crate) samples8: bool,
    /// Classic: the ISP scissor base is 4-byte aligned, `ppp_ctrl`, `zls_ctrl` and
    /// `isp_zls_pixels` carry only the bits stock passes, a compute stream spans at most
    /// 2 GiB, and a render with vertex scratch is refused with EOPNOTSUPP.
    pub(crate) classic: bool,
    /// Classic G15S/G16G depth-only ZLS control bit 0 (`DRM_AURORA_FEAT_ZLS_DEPTH_ONLY`).
    pub(crate) zls_depth_only: bool,
    /// The render flags the tier takes.
    pub(crate) render_flags: u32,
    /// The compute flags the tier takes.
    pub(crate) compute_flags: u32,
    /// Render packets take `DRM_AURORA_SUB_ATTACHMENTS` (`DRM_AURORA_FEAT_RENDER_ATTACHMENTS`):
    /// M5 orders overlapping passes and Classic forwards the ranges to firmware.
    pub(crate) attachments: bool,
    /// G17P HAL200 compute packets take `DRM_AURORA_SUB_ATTACHMENTS` for the hardware MCache
    /// write table (`DRM_AURORA_FEAT_COMPUTE_ATTACHMENTS`, up to 16 ranges).
    pub(crate) compute_attachments: bool,
    pub(crate) render_prior: bool,
    /// The command set compute packets' `DRM_AURORA_SUB_RAY_QUERY` is checked for
    /// (`DRM_AURORA_FEAT_COMPUTE_RAY_QUERY`); [`rt::Tier::None`] refuses it.
    pub(crate) ray: rt::Tier,
    /// Render packets take `DRM_AURORA_SUB_RAY_QUERY` (`DRM_AURORA_FEAT_RENDER_RAY_QUERY`).
    pub(crate) render_ray: bool,
}

impl RenderLimits {
    /// The limits of `spec`'s tier, as stock's: Classic g16/command.rs:550-592 and 687-692
    /// (no vertex clustering flag from generation 16, AS builds from generation 15, which every
    /// Classic GPU here is), HAL200 and HAL300 g17/command.rs:842-849 and 999-1013.
    pub(crate) fn of(spec: &crate::chip::ChipSpec) -> Self {
        let (render_flags, compute_flags) = match spec.cmd_abi {
            crate::chip::CmdAbi::Classic => {
                let clustering = if spec.has_flag(crate::chip::CHIP_F_NO_VERTEX_CLUSTERING) {
                    NO_VERTEX_CLUSTERING
                } else {
                    0
                };
                (RENDER_FLAGS | clustering, AS_BUILD | NO_QUERY_ACCESS)
            }
            crate::chip::CmdAbi::SksmHal300 => {
                let hints = if spec.compute_visible_completion() {
                    COST_MASK
                } else {
                    0
                };
                (RENDER_FLAGS | M5_RENDER_FLAGS, M5_COMPUTE_FLAGS | hints)
            }
            crate::chip::CmdAbi::SksmHal200 => (RENDER_FLAGS, AS_BUILD | NO_QUERY_ACCESS),
        };
        Self {
            max_tile_buffer: spec.max_tile_buffer_bytes,
            samples8: spec.has_flag(crate::chip::CHIP_F_SAMPLES8),
            classic: spec.cmd_abi == crate::chip::CmdAbi::Classic,
            zls_depth_only: spec.supports_zls_depth_only(),
            render_flags,
            compute_flags,
            attachments: spec.has_flag(crate::chip::CHIP_F_RENDER_ATTACHMENTS),
            compute_attachments: spec.has_flag(crate::chip::CHIP_F_COMPUTE_MCACHE),
            render_prior: spec.render_pairs() > 1,
            ray: rt_tier(spec),
            render_ray: render_ray(spec),
        }
    }

    fn check(&self, r: &uapi::drm_aurora_pkt_render) -> Result {
        let samples_ok = matches!(r.samples, 1 | 2 | 4) || (self.samples8 && r.samples == 8);
        let utile_ok = matches!(
            (r.utile_width_px, r.utile_height_px),
            (16, 16) | (32, 16) | (32, 32)
        );
        let tile_buffer = u64::from(r.sample_size_bytes)
            * u64::from(r.utile_width_px)
            * u64::from(r.utile_height_px)
            * u64::from(r.samples);
        let scissor_align = if self.classic { 3 } else { 7 };
        if !samples_ok
            || !utile_ok
            || r.layers == 0
            || tile_buffer > u64::from(self.max_tile_buffer)
            || r.vdm_ctrl_stream_base == 0
            || r.vdm_ctrl_stream_base & 3 != 0
            || r.isp_scissor_base == 0
            || r.isp_scissor_base & scissor_align != 0
        {
            return Err(EINVAL);
        }
        if self.classic {
            const DEPTH_ONLY: u64 = 1;
            const DEPTH_TRANSFER: u64 = (1 << 15) | (1 << 19);
            let z = r.zls_ctrl;
            let bit = |n: u32| (z >> n) & 1;
            if r.ppp_ctrl & !0x203 != 0
                || z & !(0x0000_0000_060c_c1fe | DEPTH_ONLY) != 0
                || (z & DEPTH_ONLY != 0
                    && (!self.zls_depth_only
                        || r.samples != 1
                        || r.sample_size_bytes != 0
                        || r.depth_base == 0
                        || r.stencil_base != 0
                        || z & DEPTH_TRANSFER == 0))
                || r.isp_zls_pixels & 0xc000_0000 != 0
                || !matches!((z >> 25) & 3, 0 | 2)
                || bit(1) != bit(5)
                || bit(2) != bit(6)
                || bit(3) != bit(7)
                || bit(4) != bit(8)
            {
                return Err(EINVAL);
            }
        }
        Ok(())
    }

    /// A compute stream is a non-empty, 4-byte aligned range, as stock checks it.
    fn check_compute(&self, c: &uapi::drm_aurora_pkt_compute) -> Result {
        let (base, end) = (c.cdm_ctrl_stream_base, c.cdm_ctrl_stream_end);
        if base == 0
            || base & 3 != 0
            || end & 3 != 0
            || end <= base
            || (self.classic && end - base > 1 << 31)
        {
            return Err(EINVAL);
        }
        Ok(())
    }
}

#[cfg(CONFIG_KUNIT = "y")]
impl RenderLimits {
    /// An M5-like chip, for tests.
    pub(crate) const KUNIT: Self = Self {
        max_tile_buffer: 65536,
        samples8: true,
        classic: false,
        zls_depth_only: false,
        render_flags: RENDER_FLAGS | M5_RENDER_FLAGS,
        compute_flags: M5_COMPUTE_FLAGS | COST_MASK,
        attachments: true,
        compute_attachments: false,
        render_prior: true,
        ray: rt::Tier::None,
        render_ray: false,
    };
}

/// The command set `spec`'s compute ray queries are checked and encoded for: stock runs ray
/// traversal on every tier here (`Variant::ray_traversal`, g17/fw/variant.rs:84-85, 180, 224;
/// g16/params.rs:97-104 from generation 15, g16/command.rs:687-714 refusing it before).
pub(crate) fn rt_tier(spec: &crate::chip::ChipSpec) -> rt::Tier {
    spec.rt_tier
}

/// Whether `spec`'s renders take ray-query stages: stock's `RENDER_RAY_QUERY` (HAL200,
/// g17/fw/variant.rs:182; Classic where the chip takes render scratch, g16/hw.rs
/// `supports_render_scs`: the T6030 and T8132, 303, 495, every Classic GPU here), never on M5
/// (`render_ray_query: false`).
pub(crate) fn render_ray(spec: &crate::chip::ChipSpec) -> bool {
    match rt_tier(spec) {
        rt::Tier::G17p => true,
        rt::Tier::Classic => spec.classic_layout().supports_render_scs,
        rt::Tier::M5 | rt::Tier::None => false,
    }
}

/// What a queue can plan from a compute or render packet's `DRM_AURORA_SUB_RESOURCES`: the
/// device policy and the queue's firmware priority class. `None` refuses the sub-block.
#[derive(Clone, Copy)]
pub(crate) struct PlanResources<'a> {
    pub(crate) policy: &'a M5Policy,
    pub(crate) priority: u8,
    /// Render packets may carry the sub-block too (`DRM_AURORA_FEAT_RENDER_RESOURCES`).
    pub(crate) render: bool,
    /// Render packets may carry a version-2 list instead
    /// (`DRM_AURORA_FEAT_RENDER_RESOURCES_V2`).
    pub(crate) render_v2: bool,
}

/// A render's `DRM_AURORA_SUB_ATTACHMENTS`: the `[start, end)` ranges its tile stores may write.
#[derive(Clone, Copy)]
pub(crate) struct Attachments {
    pub(crate) ranges: [(u64, u64); MAX_ATTACHMENTS],
    pub(crate) count: usize,
}

#[derive(Clone)]
pub(crate) struct DecodedCmd {
    pub(crate) pkt_type: u16,
    pub(crate) flags: u16,
    pub(crate) end_cons: u32,
    pub(crate) render: uapi::drm_aurora_pkt_render,
    pub(crate) compute: uapi::drm_aurora_pkt_compute,
    pub(crate) has_timestamps: bool,
    pub(crate) timestamps: uapi::drm_aurora_sub_timestamps,
    pub(crate) has_resources: bool,
    /// Set with `has_resources` on a compute packet: the folded plan of the listed compute
    /// programs.
    pub(crate) compute_plan: ComputePlan,
    /// Set with `has_resources` on a render packet: the plan of the listed render programs.
    pub(crate) render_plan: RenderPlan,
    /// A render's attachments; empty without the sub-block.
    pub(crate) attachments: Attachments,
    /// The packet carried `DRM_AURORA_SUB_RAY_QUERY`.
    pub(crate) has_ray: bool,
    /// A compute packet's ray state; none without the sub-block.
    pub(crate) compute_ray: rt::ComputeRay,
    /// A render packet's vertex and fragment ray state; none without the sub-block.
    pub(crate) render_ray: [rt::StageRay; 2],
    /// The queue's renders in ring order up to this command, counted at its KICK
    /// (`QueueInner::ring_renders`): a render's own number from 1, and for a compute the number of
    /// the renders before it, against which its `prior_render` names the one it waits for
    /// (`render_target`).
    pub(crate) rseq: u64,
    /// The queue's compute commands in ring order up to this command, counted at its KICK
    /// (`QueueInner::ring_computes`): a compute's own number from 1, and for a render the number
    /// of the compute commands before it, against which `ta_prior_compute` and
    /// `frag_prior_compute` name the compute prefix each stage waits for
    /// (`render_compute_targets`).
    pub(crate) cseq: u64,
}

impl DecodedCmd {
    /// The command traces rays: tables or scratch in its dispatch or either render stage (stock
    /// `Validated::traces_rays`, g17/command.rs:744-757).
    pub(crate) fn traces_rays(&self) -> bool {
        self.compute_ray.traces() || self.render_ray.iter().any(rt::StageRay::enabled)
    }

    pub(crate) fn zeroed() -> Self {
        // SAFETY: all UAPI structs, `ComputePlan` and the remaining fields are plain-old-data
        // integers and booleans, for which zero is valid.
        unsafe { core::mem::zeroed() }
    }
}

#[inline]
fn read_pod<T: Copy>(buf: &[u8], off: usize) -> Option<T> {
    let sz = core::mem::size_of::<T>();
    if off.checked_add(sz)? > buf.len() {
        return None;
    }
    // SAFETY: `T` is a plain-old-data UAPI struct and bounds were checked above.
    Some(unsafe { core::ptr::read_unaligned(buf.as_ptr().add(off).cast::<T>()) })
}

#[inline]
fn volatile_copy_chunk(dst: &mut [u8], src: *const u8) {
    let n = dst.len();
    let mut off = 0usize;
    if ((src as usize) & 7) == 0 && n >= 8 {
        let words = n / 8;
        let dp = dst.as_mut_ptr();
        for w in 0..words {
            // SAFETY: `src` is 8-byte aligned and `w * 8 + 8 <= n <= ring_data.len()`.
            let v = unsafe { core::ptr::read_volatile(src.add(w * 8).cast::<u64>()) };
            // SAFETY: `dp` covers `n` bytes; `write_unaligned` handles arbitrary dst alignment.
            unsafe { core::ptr::write_unaligned(dp.add(w * 8).cast::<u64>(), v) };
        }
        off = words * 8;
    }
    while off < n {
        // SAFETY: `off < n <= ring_data.len()`.
        dst[off] = unsafe { core::ptr::read_volatile(src.add(off)) };
        off += 1;
    }
}

/// Raw pointer view of a shared ring buffer; avoids creating `&[u8]` over
/// memory userspace may mutate concurrently.
#[derive(Clone, Copy)]
pub(crate) struct RingView {
    ptr: *const u8,
    len: usize,
}

impl RingView {
    /// Create a view over `len` bytes starting at `ptr`.
    ///
    /// # Safety
    ///
    /// `ptr` must remain valid for volatile reads of `len` bytes for the lifetime
    /// of this `RingView`.
    #[inline]
    pub(crate) unsafe fn from_raw(ptr: *const u8, len: usize) -> Self {
        Self { ptr, len }
    }

    #[cfg(CONFIG_KUNIT = "y")]
    #[inline]
    pub(crate) fn from_slice(data: &[u8]) -> Self {
        Self {
            ptr: data.as_ptr(),
            len: data.len(),
        }
    }
}

#[inline]
fn copy_from_ring(dst: &mut [u8], ring_data: RingView, ring_mask: u32, offset: u32) {
    let ring_size = (ring_mask as usize) + 1;
    let pos = (offset & ring_mask) as usize;
    let first = dst.len().min(ring_size - pos);
    /* Single-copy volatile read so compiler never elides or reloads shared user memory */
    // SAFETY: `read_next` verified `!ring_data.ptr.is_null()` and `ring_size <= ring_data.len`,
    // so `pos + first <= ring_size <= ring_data.len`.
    volatile_copy_chunk(&mut dst[..first], unsafe { ring_data.ptr.add(pos) });
    if dst.len() > first {
        volatile_copy_chunk(&mut dst[first..], ring_data.ptr);
    }
}

/// Decode one render packet's `DRM_AURORA_SUB_ATTACHMENTS` payload, `count` attachments in
/// `pay_len` bytes at `pay_off`. On M5 a range is only the host's ordering hint, so it need not
/// be mapped, but it must be a range (stock `Attachments::validate_hint`,
/// g17/command.rs:143-155), and its pad and flags are zero (`parse_into`, :116-135).
fn decode_attachments(
    pkt: &[u8],
    pay_off: usize,
    pay_len: usize,
    count: u16,
) -> Result<Attachments> {
    let count = usize::from(count);
    if count == 0 || count > MAX_ATTACHMENTS || pay_len != count * ATTACHMENT_SIZE {
        return Err(EINVAL);
    }
    let mut out = Attachments {
        ranges: [(0, 0); MAX_ATTACHMENTS],
        count,
    };
    for (i, range) in out.ranges[..count].iter_mut().enumerate() {
        let a: uapi::drm_aurora_attachment =
            read_pod(pkt, pay_off + i * ATTACHMENT_SIZE).ok_or(EINVAL)?;
        let end = a.pointer.checked_add(a.size).ok_or(EINVAL)?;
        if a.pad != 0 || a.flags != 0 || a.size == 0 {
            return Err(EINVAL);
        }
        *range = (a.pointer, end);
    }
    Ok(out)
}

/// Validate one compute packet's `DRM_AURORA_SUB_RESOURCES` payload, `count` compute programs
/// (stock's bare program array), and fold them into a plan. Every field is checked before use;
/// arithmetic on them is checked.
fn decode_compute_resources(
    pkt: &[u8],
    pay_off: usize,
    pay_len: usize,
    count: u16,
    res: &PlanResources<'_>,
) -> Result<RenderDemand> {
    let n = usize::from(count);
    if n == 0 || n > MAX_COMPUTE_PROGRAMS || pay_len != n * PROGRAM_SIZE {
        return Err(EINVAL);
    }
    let mut demand = res.policy.demand();
    for i in 0..n {
        let entry: uapi::drm_aurora_compute_program =
            read_pod(pkt, pay_off + i * PROGRAM_SIZE).ok_or(EINVAL)?;
        demand.include_compute(ComputeStorage::from_uapi(&entry)?)?;
    }
    Ok(demand)
}

/// Validate one render packet's `DRM_AURORA_SUB_RESOURCES` payload, `count` render programs
/// (stock's `SET_RENDER_RESOURCES` array), and plan the render from them.
fn decode_render_resources(
    pkt: &[u8],
    pay_off: usize,
    pay_len: usize,
    count: u16,
    res: &PlanResources<'_>,
) -> Result<RenderPlan> {
    let n = usize::from(count);
    if n == 0 || n > MAX_RENDER_PROGRAMS || pay_len != n * RENDER_PROGRAM_SIZE {
        return Err(EINVAL);
    }
    let programs = (0..n).map(|i| {
        let entry: uapi::drm_aurora_render_program =
            read_pod(pkt, pay_off + i * RENDER_PROGRAM_SIZE).ok_or(EINVAL)?;
        RenderProgram::from_uapi(&entry)
    });
    res.policy.plan_render(programs, res.priority)
}

/// Validate one render packet's `DRM_AURORA_SUB_RENDER_PROGRAMS_V2` payload, `count` version-2
/// render programs (stock's `SET_RENDER_RESOURCES_V2` array, `Programs::parse_v2`), and plan the
/// render from them with its mesh class: a task stage, else a mesh stage, else none.
fn decode_render_resources_v2(
    pkt: &[u8],
    pay_off: usize,
    pay_len: usize,
    count: u16,
    res: &PlanResources<'_>,
) -> Result<RenderPlan> {
    let n = usize::from(count);
    if n == 0 || n > MAX_RENDER_PROGRAMS_V2 || pay_len != n * RENDER_PROGRAM_V2_SIZE {
        return Err(EINVAL);
    }
    let mut mesh_class = crate::resources::MESH_CLASS_NONE;
    let programs = (0..n).map(|i| {
        let entry: uapi::drm_aurora_render_program_v2 =
            read_pod(pkt, pay_off + i * RENDER_PROGRAM_V2_SIZE).ok_or(EINVAL)?;
        let (program, class) = RenderProgram::from_uapi_v2(&entry)?;
        mesh_class = mesh_class.max(class);
        Ok(program)
    });
    let plan = res.policy.plan_render(programs, res.priority)?;
    Ok(RenderPlan { mesh_class, ..plan })
}

/// Validate and decode a private kernel-copied command packet. `resources` is the queue's
/// planner when the device implements `DRM_AURORA_FEAT_COMPUTE_RESOURCES` and
/// `DRM_AURORA_FEAT_RENDER_RESOURCES`.
pub(crate) fn decode_packet(
    pkt: &[u8],
    limits: &RenderLimits,
    resources: Option<&PlanResources<'_>>,
) -> Result<DecodedCmd> {
    if pkt.len() < HDR_SIZE || (pkt.len() & 7) != 0 {
        return Err(EINVAL);
    }

    let hdr: uapi::drm_aurora_pkt_hdr = read_pod(pkt, 0).ok_or(EINVAL)?;
    if hdr.size_bytes as usize != pkt.len() || hdr.flags != 0 {
        return Err(EINVAL);
    }

    let mut out = DecodedCmd::zeroed();
    out.pkt_type = hdr.type_;
    out.flags = hdr.flags;
    let mut off = HDR_SIZE;

    match u32::from(hdr.type_) {
        uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_NOP => return Ok(out),
        uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER => {
            const MAX_FB_DIM: u32 = 16384;
            const MAX_FB_LAYERS: u16 = 2048;
            let r: uapi::drm_aurora_pkt_render = read_pod(pkt, off).ok_or(EINVAL)?;
            /* Nothing sets up vertex scratch: Classic refuses it as unsupported, as stock
             * g16/command.rs:550-559 refuses helper programs. */
            if r.render_flags & VERTEX_SCRATCH != 0 && limits.classic {
                return Err(EOPNOTSUPP);
            }
            if r.width_px == 0
                || r.height_px == 0
                || r.width_px > MAX_FB_DIM
                || r.height_px > MAX_FB_DIM
                || r.layers > MAX_FB_LAYERS
                || (r.render_flags & !limits.render_flags) != 0
                || r.sampler_count > MAX_SAMPLER_COUNT
                || r.ta_prior_compute.max(r.frag_prior_compute) > u64::from(u32::MAX)
                || r.ta_prior_render.max(r.frag_prior_render)
                    > if limits.render_prior {
                        u64::from(u32::MAX)
                    } else {
                        1
                    }
                || r.pad_sampler != 0
                || r.bg.pad != 0
                || r.eot.pad != 0
                || r.partial_bg.pad != 0
                || r.partial_eot.pad != 0
            {
                return Err(EINVAL);
            }
            limits.check(&r)?;
            out.render = r;
            off += RENDER_SIZE;
        }
        uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE => {
            let c: uapi::drm_aurora_pkt_compute = read_pod(pkt, off).ok_or(EINVAL)?;
            let cost = c.compute_flags & COST_MASK;
            if (c.compute_flags & !limits.compute_flags) != 0
                || c.prior_render > u64::from(u32::MAX)
                || cost.count_ones() > 1
                || c.prior_compute > u64::from(u32::MAX)
                || (cost == 0 && c.prior_compute > 1)
                || c.pad != 0
                || c.pad1 != 0
                || c.sampler_count > MAX_SAMPLER_COUNT
            {
                return Err(EINVAL);
            }
            limits.check_compute(&c)?;
            out.compute = c;
            off += COMPUTE_SIZE;
        }
        _ => return Err(EINVAL),
    }

    /* A compute packet's program storage, planned once every sub-block is read: the plan holds
     * its ray-query scratch whichever comes first (stock `plan_compute_scs`). */
    let mut compute_demand: Option<RenderDemand> = None;
    while off < pkt.len() {
        let rem = pkt.len() - off;
        if rem < SUB_SIZE {
            return Err(EINVAL);
        }
        let sub: uapi::drm_aurora_sub_hdr = read_pod(pkt, off).ok_or(EINVAL)?;
        let sub_sz = sub.size_bytes as usize;
        if sub_sz < SUB_SIZE || (sub_sz & 7) != 0 || sub_sz > rem {
            return Err(EINVAL);
        }
        let pay_off = off + SUB_SIZE;
        let pay_len = sub_sz - SUB_SIZE;

        match u32::from(sub.type_) {
            uapi::drm_aurora_sub_type_DRM_AURORA_SUB_TIMESTAMPS => {
                if sub.count > 1
                    || pay_len != core::mem::size_of::<uapi::drm_aurora_sub_timestamps>()
                {
                    return Err(EINVAL);
                }
                out.timestamps = read_pod(pkt, pay_off).ok_or(EINVAL)?;
                out.has_timestamps = true;
            }
            uapi::drm_aurora_sub_type_DRM_AURORA_SUB_RESOURCES => {
                let res = resources.ok_or(EOPNOTSUPP)?;
                if out.has_resources {
                    return Err(EINVAL);
                }
                if u32::from(hdr.type_) == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE {
                    compute_demand = Some(decode_compute_resources(
                        pkt, pay_off, pay_len, sub.count, res,
                    )?);
                } else if res.render {
                    out.render_plan =
                        decode_render_resources(pkt, pay_off, pay_len, sub.count, res)?;
                } else {
                    return Err(EOPNOTSUPP);
                }
                out.has_resources = true;
            }
            uapi::drm_aurora_sub_type_DRM_AURORA_SUB_RENDER_PROGRAMS_V2 => {
                let res = resources.ok_or(EOPNOTSUPP)?;
                if u32::from(hdr.type_) != uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER
                    || !res.render_v2
                {
                    return Err(EOPNOTSUPP);
                }
                if out.has_resources {
                    return Err(EINVAL);
                }
                out.render_plan =
                    decode_render_resources_v2(pkt, pay_off, pay_len, sub.count, res)?;
                out.has_resources = true;
            }
            uapi::drm_aurora_sub_type_DRM_AURORA_SUB_ATTACHMENTS => {
                let is_compute =
                    u32::from(hdr.type_) == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE;
                let allowed = if is_compute {
                    limits.compute_attachments
                } else {
                    limits.attachments
                };
                if !allowed {
                    return Err(EOPNOTSUPP);
                }
                if out.attachments.count != 0 {
                    return Err(EINVAL);
                }
                if is_compute && usize::from(sub.count) > crate::cmd::G17P_MCACHE_MAX_RANGES {
                    return Err(EINVAL);
                }
                out.attachments = decode_attachments(pkt, pay_off, pay_len, sub.count)?;
                if is_compute {
                    for &(start, end) in &out.attachments.ranges[..out.attachments.count] {
                        let sl = start / 0x80;
                        let el = end.div_ceil(0x80);
                        if el >= (1u64 << 41) || el - sl > u64::from(u32::MAX) {
                            return Err(EINVAL);
                        }
                    }
                }
            }
            uapi::drm_aurora_sub_type_DRM_AURORA_SUB_RAY_QUERY => {
                let compute =
                    u32::from(hdr.type_) == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE;
                if limits.ray == rt::Tier::None || (!compute && !limits.render_ray) {
                    return Err(EOPNOTSUPP);
                }
                if out.has_ray {
                    return Err(EINVAL);
                }
                let count = if compute { 1 } else { 2 };
                if usize::from(sub.count) != count || pay_len != count * rt::RAY_QUERY_SIZE {
                    return Err(EINVAL);
                }
                let entry = |i: usize| -> Result<uapi::drm_aurora_ray_query> {
                    read_pod(pkt, pay_off + i * rt::RAY_QUERY_SIZE).ok_or(EINVAL)
                };
                if compute {
                    out.compute_ray = rt::ComputeRay::new(&entry(0)?, limits.ray)?;
                } else {
                    out.render_ray = [
                        rt::StageRay::new(&entry(0)?)?,
                        rt::StageRay::new(&entry(1)?)?,
                    ];
                }
                out.has_ray = true;
            }
            _ => return Err(EINVAL),
        }

        off += sub_sz;
    }

    /* M5: the pool is sized for the dispatch's scratch and its auxiliary allocation, from the
     * dispatch's storage declarations; scratch without them is refused (stock `prepare_command`,
     * g17/runtime/backend.rs:670-680). */
    if let Some(demand) = compute_demand {
        let res = resources.ok_or(EOPNOTSUPP)?;
        let ray = &out.compute_ray;
        out.compute_plan =
            res.policy
                .plan(&demand, res.priority, ray.gen2.pages(), ray.auxiliary)?;
    } else if out.compute_ray.gen2.enabled() {
        return Err(EINVAL);
    }

    if u32::from(hdr.type_) == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER && !out.has_resources
    {
        if let Some(res) = resources {
            if res.policy.board().default_render_resources {
                out.render_plan = res
                    .policy
                    .plan_render_pass_floor(&out.render, res.priority)?;
                out.has_resources = true;
            }
        }
    }

    Ok(out)
}

/// The render a compute command of `cmd` waits for through its `prior_render`, by its number in
/// the queue's ring order (`DecodedCmd::rseq`): `prior_render` renders back from the compute, 1
/// for the render just before it, and with it every render before that one, as stock's barrier
/// is a prefix of the queue's renders (`Order::new`, g17/job.rs:56-107, g16/command.rs:98-139).
/// None for a compute without one, one naming more renders than the queue has had, and a render.
pub(crate) fn render_target(cmd: &DecodedCmd) -> Option<u64> {
    if cmd.pkt_type != uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16 {
        return None;
    }
    let back = cmd.compute.prior_render;
    (back != 0 && back <= cmd.rseq).then(|| cmd.rseq + 1 - back)
}

/// The compute command numbered by count-back distance `back` from a render at compute sequence
/// `cseq` (`DecodedCmd::cseq`): 1 names the compute just before it, `n` names the n-th compute
/// before it, 0 or a count past the queue's first compute waits for none.
pub(crate) const fn compute_target(back: u64, cseq: u64) -> Option<u64> {
    if back != 0 && back <= cseq {
        Some(cseq + 1 - back)
    } else {
        None
    }
}

/// The compute commands a render's TA and fragment stages wait through (`ta_prior_compute`,
/// `frag_prior_compute`). `(None, None)` for a compute command.
pub(crate) fn render_compute_targets(cmd: &DecodedCmd) -> (Option<u64>, Option<u64>) {
    if cmd.pkt_type != uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER as u16 {
        return (None, None);
    }
    (
        compute_target(cmd.render.ta_prior_compute, cmd.cseq),
        compute_target(cmd.render.frag_prior_compute, cmd.cseq),
    )
}

/// Number `cmd` in the queue's ring order (`DecodedCmd::rseq`, `DecodedCmd::cseq`), `renders`
/// and `computes` being the renders and computes before it.
pub(crate) fn number(cmd: &mut DecodedCmd, renders: &mut u64, computes: &mut u64) {
    if cmd.pkt_type == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER as u16 {
        *renders += 1;
    } else if cmd.pkt_type == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16 {
        *computes += 1;
    }
    cmd.rseq = *renders;
    cmd.cseq = *computes;
}

/// Read the next packet from the shared ring with a single TOCTOU-safe copy.
/// Returns `Ok(None)` when ring is empty, `Ok(Some((cmd, is_nop)))` on packet.
/// A decoded command's barriers on earlier work of its queue, as `aurora_publish` reports them:
/// bit 0 on its renders, bit 1 on its compute (a compute's `prior_render` and `prior_compute`, or
/// those of any stage of a render); bits 2-3 a render's tiling stage's and bits 4-5 its
/// fragment stage's, each as render (1) and compute (2).
pub(crate) fn barrier_bits(cmd: &DecodedCmd) -> u8 {
    let b = |v: u64| u8::from(v != 0);
    if cmd.pkt_type == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16 {
        return b(cmd.compute.prior_render) | b(cmd.compute.prior_compute) << 1;
    }
    let r = &cmd.render;
    let ta = b(r.ta_prior_render) | b(r.ta_prior_compute) << 1;
    let frag = b(r.frag_prior_render) | b(r.frag_prior_compute) << 1;
    (ta | frag) | ta << 2 | frag << 4
}

pub(crate) fn read_next(
    ring_data: RingView,
    ring_mask: u32,
    cons: &mut u32,
    prod: u32,
    pkt_buf: &mut [u8],
    limits: &RenderLimits,
    resources: Option<&PlanResources<'_>>,
) -> Result<Option<(DecodedCmd, bool)>> {
    let ring_size = ring_mask.wrapping_add(1);
    if ring_data.ptr.is_null() || ring_size == 0 || (ring_size as usize) > ring_data.len {
        return Err(EINVAL);
    }
    if (prod & 7) != 0 || (*cons & 7) != 0 {
        return Err(EINVAL);
    }
    let avail = prod.wrapping_sub(*cons);
    if avail == 0 {
        return Ok(None);
    }
    if avail > ring_size || avail < HDR_SIZE as u32 || (avail & 7) != 0 {
        return Err(EINVAL);
    }

    let mut hdr_bytes = [0u8; HDR_SIZE];
    copy_from_ring(&mut hdr_bytes, ring_data, ring_mask, *cons);
    let hdr: uapi::drm_aurora_pkt_hdr = read_pod(&hdr_bytes, 0).ok_or(EINVAL)?;
    let pkt_size = hdr.size_bytes;

    if pkt_size < HDR_SIZE as u32
        || pkt_size > avail
        || pkt_size > MAX_PKT_BYTES
        || (pkt_size & 7) != 0
    {
        return Err(EINVAL);
    }

    /* Decode a private copy: userspace can rewrite the shared ring at any time. */
    let pkt = pkt_buf.get_mut(..pkt_size as usize).ok_or(EINVAL)?;
    copy_from_ring(pkt, ring_data, ring_mask, *cons);
    let hdr2: uapi::drm_aurora_pkt_hdr = read_pod(pkt, 0).ok_or(EINVAL)?;
    if hdr2.size_bytes != pkt_size {
        return Err(EINVAL);
    }
    let mut cmd = decode_packet(pkt, limits, resources)?;

    *cons = cons.wrapping_add(pkt_size);
    cmd.end_cons = *cons;
    let is_nop = u32::from(cmd.pkt_type) == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_NOP;
    Ok(Some((cmd, is_nop)))
}
