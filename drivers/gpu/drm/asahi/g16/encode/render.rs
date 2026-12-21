// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! M4 HAL200 render wire records (25G83 and 26B123). Inputs are frozen, retained addresses;
//! these builders neither allocate nor publish queue/notifier state.

use super::*;

/// Persistent operands of a paired TA/FS submission.
#[derive(Copy, Clone, Default)]
pub(crate) struct RenderRefs {
    /// TA notifier page (uncached) and FS notifier page (ASC-cached), same layout.
    pub(crate) notifier: u64,
    pub(crate) fs_notifier: u64,
    #[allow(dead_code)]
    pub(crate) legacy_empty: u64,
    pub(crate) qinfo: [u64; 2],
    /// Actual notifier stamp cells and runtime stage cells, respectively.
    pub(crate) user_stamp: [u64; 2],
    pub(crate) fw_stamp: [u64; 2],
    /// Both entries name the one retained M4 UMA descriptor.
    pub(crate) uma_mgr: [u64; 2],
    /// Firmware aliases of the two GPU-writable auxiliary records; never manager metadata.
    pub(crate) uma_aux: [u64; 2],
    pub(crate) uma_gpu: u64,
    pub(crate) pb_mgr: u64,
    /// Fallback GPU VA of the scene list when `PassRefs::scene_list` is zero (ABI tests).
    #[allow(dead_code)]
    pub(crate) scene_list: u64,
    #[allow(dead_code)]
    pub(crate) mgr_misc: u64,
    #[allow(dead_code)]
    pub(crate) pb_init_blocks: u32,
    pub(crate) parameter_id: u32,
    pub(crate) generation: u8,
    /// Final activity record interiors: TA +4, FS +8.
    pub(crate) activity: [u64; 2],
    /// Frozen 64-bit UMA counters; TA is the even member, FS the preceding odd.
    pub(crate) counter: [u64; 2],
    pub(crate) uma_submitted: u64,
    pub(crate) uuid: u32,
    pub(crate) usc_base: u64,
    /// `[TA, FS]` completion events of the render's queue pair (`work::render_pair::events`).
    pub(crate) event: [u32; 2],
}

/// Addresses retained for one render pass.
#[derive(Copy, Clone, Default)]
pub(crate) struct PassRefs {
    pub(crate) ta_work: u64,
    pub(crate) ta_work_gva: u64,
    pub(crate) fs_work: u64,
    pub(crate) fs_work_gva: u64,
    pub(crate) ta_seq: u64,
    pub(crate) fs_seq: u64,
    pub(crate) scene: u64,
    pub(crate) tpc_gva: u64,
    pub(crate) tpc_fw: u64,
    pub(crate) tilemap_gva: u64,
    /// Scene metadata GPU VA, including layer metadata at +0x200.
    pub(crate) heap_gva: u64,
    /// Scratch GPU VA; scratch_fw is a same-backing firmware alias.
    pub(crate) scene_user_gva: u64,
    /// Per-pass scene list GPU VA, not its firmware alias.
    pub(crate) scene_list: u64,
    pub(crate) scratch_fw: u64,
    pub(crate) pre_gva: [u64; 3],
    #[allow(dead_code)]
    pub(crate) fs_scratch_gva: u64,
    pub(crate) aux_gva: u64,
    #[allow(dead_code)]
    pub(crate) its: u64,
    #[allow(dead_code)]
    pub(crate) ta_scratch: u64,
}

/// Packed 16-bit tiler hardware configuration fields written to TA `0x1c051`.
const TA_TILER_CONFIG: u64 = 0x0003 | (0x006b << 16) | (0x0012 << 32) | (0x003a << 48);
/// Default render cache configuration written to TA `0x1c8f8` and FS `0x100b8`.
const RENDER_CACHE_CONFIG: u64 = 0x8860;
/// Default ISP control word written to FS `0x15049` and mirrored at FS work `+0x9d0`.
const FS_ISP_CTRL_DEFAULT: u64 = 0x10_0000;
/// Default ZLS per-lane sample mask written to FS `0x15349` and mirrored at FS work `+0x940`.
const FS_ZLS_SAMPLE_MASK_DEFAULT: u64 = 0x0404_0404;
/// UMA page-table cache (PTC) policy words for G16G and G15S TA (`0xa5a1`); the FS word is its
/// layout's.
const G16G_TA_UMA_PTC: u64 = uma_ptc_word(0x20, 0x40, 0x60);
const G15S_TA_UMA_PTC: u64 = uma_ptc_word(0x20, 0x40, 0x7f);

/// Write the macOS 27.2 J773g SCS enable pair (`0x017e1 = 1` before `at`, `0x017d9 = 1` at the
/// end) in the register list of a render stage with scratch: `0x017e1 = 1` first in the TA list
/// (before `0x1748`) and after `0x1739` in the FS list, with `0x017d9 = 1` last in both, matching
/// `encode::compute` (`RAY_QUERY_FIRST`/`RAY_QUERY_LAST`) and the M5 render register lists.
pub(crate) const RENDER_SCS_ENABLE: bool = true;

const _: () = {
    assert!(ta::SEL_G15S[3] == 0x1c041);
    assert!(ta::SEL_G15S[4] == 0x1c9d0);
    assert!(ta::SEL_G15S[21] == 0x1c948);
    assert!(ta::SEL_G15S[22] == 0x1c888);
    assert!(ta::SEL_G15S[23] == 0x1c890);
    assert!(ta::SEL_G15S[24] == 0x1c918);
    assert!(ta::SEL_G15S[29] == 0x16c41);
    assert!(ta::SEL_G15S[30] == 0x1ca40);
    assert!(ta::SEL_G15S[31] == 0x1c9a8);
    assert!(ta::SEL_G15S[32] == 0x1c920);
};

/// The ray-query words of one render stage (the M4 Pro's 25G83 render programs).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct StageRt {
    /// TA 0x1a099, 0x1a0a1, 0x1a069, 0x1a071, 0x1a0c9, 0x1a0d1; FS 0x1a0a9, 0x1a0b1, 0x1a079,
    /// 0x1a081, 0x1a0d9, 0x1a0e1.
    pub(crate) intersection: [u64; 6],
    /// TA 0x101c9, FS 0x101c1.
    pub(crate) size: u64,
    /// TA 0xd471, FS 0xd469.
    pub(crate) tail: u64,
    /// TA 0x1a0f1, FS 0x1a0f9.
    pub(crate) stack: u64,
    /// TA 0x10799; FS 0x10791 with bit 9.
    pub(crate) window: u64,
    /// The stage has scratch (the gated register applies).
    pub(crate) scs: bool,
}

impl StageRt {
    /// A stage without ray queries: the words G16G has always written.
    pub(crate) const DISABLED: Self = Self {
        intersection: [0; 6],
        size: 0,
        tail: 0,
        stack: 8,
        window: 0xff0000,
        scs: false,
    };
}

/// Register records, bracketed with `0x017e1 = 1` before record `at` and `0x017d9 = 1` at the
/// end when `RENDER_SCS_ENABLE && scs`; returns the record count.
fn stage_regs(dst: &mut [u8], sel: &[u32], val: &[u64], scs: bool, at: usize) -> u16 {
    if !(RENDER_SCS_ENABLE && scs) {
        regs(dst, sel, val);
        return sel.len() as u16;
    }
    regs(dst, &sel[..at], &val[..at]);
    put32(dst, REG_RECORD * at, 0x017e1);
    put64(dst, REG_RECORD * at + 4, 1);
    if let Some(rest) = dst.get_mut(REG_RECORD * (at + 1)..) {
        regs(rest, &sel[at..], &val[at..]);
    }
    let last = REG_RECORD * (sel.len() + 1);
    put32(dst, last, 0x017d9);
    put64(dst, last + 4, 1);
    sel.len() as u16 + 2
}

fn scene_list_va(r: &RenderRefs, p: &PassRefs) -> u64 {
    if p.scene_list != 0 {
        p.scene_list
    } else {
        r.scene_list
    }
}

fn metadata(w: &mut [u8], off: usize, r: &RenderRefs, engine: usize, target: u32) {
    put64(w, off, r.user_stamp[engine]);
    put64(w, off + 8, r.fw_stamp[engine]);
    put32(w, off + 0x10, target);
    put32(w, off + 0x14, r.event[engine]);
    put32(w, off + 0x1c, 1);
    put32(w, off + 0x20, r.uuid);
    // Wire sequence stays zero; host reservations are 64-bit notifier state.
}

fn inline_uma(q: &mut [u8], off: usize, r: &RenderRefs, engine: usize, engine_byte: bool) {
    put64(q, off, r.uma_mgr[0]);
    put64(
        q,
        off + 0x18,
        r.uma_gpu + if engine == 0 { 0x100 } else { 0x200 },
    );
    put64(q, off + 0x28, r.counter[engine]);
    put32(q, off + 0x30, r.event[engine]);
    if engine_byte {
        put8(q, off + 0x34, engine as u8);
    }
}

#[allow(clippy::too_many_arguments)]
fn timestamps(
    q: &mut [u8],
    off: usize,
    work: u64,
    queue: u64,
    user: bool,
    uuid: u32,
    engine: usize,
    auxiliary: usize,
) {
    let (control, pair, context, user_pair) = if engine == 0 {
        (0x8c0, 0x8c8, 0x83c, 0x8d8)
    } else {
        (0xc08, 0xc10, 0xb84, 0xc20)
    };
    for end in [false, true] {
        let base = off + if end { 0x50 } else { 0 };
        put32(q, base, if end { 3 } else { 0x80000003 });
        put64(q, base + 4, work + control);
        put64(q, base + 0xc, work + pair);
        put64(q, base + 0x14, work + pair + if end { 8 } else { 0 });
        put64(q, base + 0x1c, queue);
        put64(q, base + 0x24, if user { work + user_pair } else { 0 });
        put64(q, base + 0x2c, work + auxiliary as u64);
        put64(q, base + 0x34, work + context);
        put64(q, base + 0x44, u64::from(uuid));
    }
    put32(q, off + 0x4c, 1);
}

fn internal_pair(w: &mut [u8], p: &PassRefs, engine: usize, ts: &[u64; 4]) {
    let off = if engine == 0 { 0x8c8 } else { 0xc10 };
    let result = p.scene + 0x600 + 0x20 * engine as u64;
    put64(w, off, result);
    put64(w, off + 8, result + 8);
    put64(w, off + 0x10, ts[2 * engine]);
    put64(w, off + 0x18, ts[2 * engine + 1]);
}

/// Encode the 25G83 66-record single-cluster tiler work and its exact 0x300 sequence.
#[allow(clippy::too_many_arguments, dead_code)]
pub(crate) fn encode_ta(
    r: &RenderRefs,
    p: &PassRefs,
    u: &uapi::drm_asahi_cmd_render,
    ts_va: &[u64; 4],
    ctx: u32,
    target: u32,
    geo: &Geometry,
    cl: Option<&ClusterLayout>,
    w: &mut [u8; ta::WORK_SIZE],
    q: &mut [u8; ta::SEQ_SIZE],
) {
    encode_ta_for(&ta::V25G83, r, p, u, ts_va, ctx, target, geo, cl, w, q)
}

/// Encode the 66-record single-cluster tiler work of `layout`'s ABI and its exact 0x300
/// sequence.
#[allow(clippy::too_many_arguments, dead_code)]
pub(crate) fn encode_ta_for(
    layout: &ta::Layout,
    r: &RenderRefs,
    p: &PassRefs,
    u: &uapi::drm_asahi_cmd_render,
    ts_va: &[u64; 4],
    ctx: u32,
    target: u32,
    geo: &Geometry,
    cl: Option<&ClusterLayout>,
    w: &mut [u8; ta::WORK_SIZE],
    q: &mut [u8; ta::SEQ_SIZE],
) {
    encode_ta_rt(
        layout,
        r,
        p,
        u,
        ts_va,
        ctx,
        target,
        geo,
        cl,
        &StageRt::DISABLED,
        w,
        q,
    )
}

/// [`encode_ta_for`] with the vertex stage's ray-query words. With [`StageRt::DISABLED`] the
/// bytes are [`encode_ta_for`]'s.
#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_ta_rt(
    layout: &ta::Layout,
    r: &RenderRefs,
    p: &PassRefs,
    u: &uapi::drm_asahi_cmd_render,
    ts_va: &[u64; 4],
    ctx: u32,
    target: u32,
    geo: &Geometry,
    cl: Option<&ClusterLayout>,
    rt: &StageRt,
    w: &mut [u8; ta::WORK_SIZE],
    q: &mut [u8; ta::SEQ_SIZE],
) {
    w.fill(0);
    q.fill(0);
    let scratch = p.scene_user_gva;
    let scratch_word = 1
        | ((scratch.wrapping_add(if scratch & (1 << 42) != 0 {
            0
        } else {
            0x7000000000
        })) & 0x7ffffffffe)
        | ((scratch & (1 << 42)) >> 3);
    let count = match layout.profile {
        ta::RegProfile::G16G => {
            let val: [u64; 66] = [
                1,
                0x200,
                compact(p.tilemap_gva),
                compact(p.tilemap_gva),
                compact(p.tpc_gva),
                compact(p.heap_gva) | 1 << 63,
                compact(p.heap_gva) | 1 << 63,
                TA_TILER_CONFIG,
                1,
                u64::from(geo.utile_config),
                u.ppp_multisamplectl,
                compact(p.pre_gva[0]),
                compact(p.pre_gva[0]),
                compact(p.pre_gva[1]),
                compact(p.pre_gva[1]),
                1,
                compact(p.pre_gva[2]) | 1 << 50,
                0,
                compact(u.vdm_ctrl_stream_base) & !3,
                compact(geo.layer_metadata),
                compact(geo.layer_metadata),
                0,
                0,
                0,
                0,
                0,
                0,
                RENDER_CACHE_CONFIG,
                u64::from(geo.region_stride),
                u64::from(geo.region_stride),
                0x88,
                u64::from(2 | (u.ppp_ctrl & 0x201)),
                u64::from(geo.pixels),
                u64::from(geo.screen),
                geo.x_blocks,
                geo.y_blocks,
                u64::from(geo.blocks),
                u64::from(geo.tpc_stride),
                0x100,
                u64::from(geo.layer_mode),
                0,
                u64::MAX,
                u64::MAX,
                0,
                STAGE_CTRL_DEFAULT,
                0,
                rt.intersection[0],
                rt.intersection[1],
                rt.intersection[2],
                rt.intersection[3],
                rt.intersection[4],
                rt.intersection[5],
                rt.size,
                rt.tail,
                rt.stack,
                rt.window,
                u64::from(r.parameter_id),
                compact(scene_list_va(r, p)),
                compact(scene_list_va(r, p)),
                scratch_word,
                G16G_TA_UMA_PTC,
                DEFAULT_DUPM_CONTROL,
                u64::from(r.uuid),
                u64::from(r.uuid),
                u64::from(r.uuid),
                // USC base is a shared queue property carried by the render refs.
                r.usc_base,
            ];
            stage_regs(&mut w[ta::REGS..], &ta::SEL, &val, rt.scs, 0)
        }
        ta::RegProfile::G15S => {
            let mut val: [u64; 74] = [
                0x200,
                compact(p.tilemap_gva),
                compact(p.tilemap_gva),
                0,
                0,
                compact(p.tpc_gva),
                compact(p.heap_gva) | 1 << 63,
                compact(p.heap_gva) | 1 << 63,
                TA_TILER_CONFIG,
                1,
                u64::from(geo.utile_config),
                u.ppp_multisamplectl,
                compact(p.pre_gva[0]),
                compact(p.pre_gva[0]),
                compact(p.pre_gva[1]),
                compact(p.pre_gva[1]),
                1,
                compact(p.pre_gva[2]) | 1 << 50,
                0,
                compact(u.vdm_ctrl_stream_base) & !3,
                0,
                0,
                0,
                1,
                0,
                compact(geo.layer_metadata),
                compact(geo.layer_metadata),
                0,
                0,
                0,
                0,
                4 * u64::from(r.pb_init_blocks),
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                RENDER_CACHE_CONFIG,
                u64::from(geo.region_stride),
                u64::from(geo.region_stride),
                0x88,
                u64::from(2 | (u.ppp_ctrl & 0x201)),
                u64::from(geo.pixels),
                u64::from(geo.screen),
                geo.x_blocks,
                geo.y_blocks,
                u64::from(geo.blocks),
                u64::from(geo.tpc_stride),
                0x100,
                u64::from(geo.layer_mode),
                STAGE_CTRL_DEFAULT,
                STAGE_CTRL_DEFAULT,
                0,
                rt.intersection[0],
                rt.intersection[1],
                rt.intersection[2],
                rt.intersection[3],
                rt.intersection[4],
                rt.intersection[5],
                rt.size,
                rt.tail,
                rt.stack,
                rt.window,
                G15S_TA_UMA_PTC,
                DEFAULT_DUPM_CONTROL,
                u64::from(r.uuid),
                u64::from(r.uuid),
                u64::from(r.uuid),
                u64::from(r.parameter_id),
                compact(scene_list_va(r, p)),
                compact(scene_list_va(r, p)),
                scratch_word,
            ];
            if let Some(cl) = cl {
                // The ten clustered TA register values in `ta::SEL_G15S`, compact form.
                val[3] = compact(cl.ct);
                val[4] = compact(cl.ct);
                val[21] = compact(cl.m2);
                val[22] = compact(cl.m3);
                val[23] = cl.segment_control;
                val[24] = cl.segment_index;
                val[29] = compact(cl.m4);
                val[30] = compact(cl.m4);
                val[31] = cl.pb_pages;
                val[32] = compact(cl.m1);
            }
            stage_regs(&mut w[ta::REGS..], &ta::SEL_G15S, &val, rt.scs, 0)
        }
    };
    put64(w, 4, r.counter[0]);
    put32(w, 0xc, ctx);
    put64(w, 0x10, r.notifier);
    put32(w, 0x18, r.parameter_id);
    put64(w, 0x20, r.pb_mgr);
    put64(w, 0x28, p.scene);
    put64(w, 0x30, p.scene + 0x100);
    put64(w, 0x740, p.ta_work_gva + 0x40);
    put16(w, 0x748, count);
    put16(w, 0x74a, count * 12);
    put64(w, 0x760, if layout.tpc_is_gva { p.tpc_gva } else { p.tpc_fw });
    put64(w, ta::TPC_BYTES, geo.tpc_bytes);
    put64(w, 0x770, p.ta_seq);
    put32(w, 0x778, ta::SEQ_SIZE as u32);
    put32(w, 0x77c, r.event[1]);
    put32(w, 0x780, target);
    put64(w, 0x7a8, compact(p.pre_gva[0]));
    metadata(w, 0x878, r, 0, target);
    internal_pair(w, p, 0, ts_va);
    put64(w, 0x8fe, r.uma_mgr[0]);
    put8(w, 0x906, 1);
    put64(w, 0x90f, r.uma_aux[0]);
    put_generation(w, ta::GENERATION, layout.generation_bytes, r.generation);

    let work = p.ta_work;
    put32(q, 0, 5);
    put64(q, 0x14, work + 0x40);
    put64(q, 0x1c, r.pb_mgr);
    put64(q, 0x24, p.scene);
    put64(q, 0x2c, r.activity[0]);
    put64(q, 0x34, r.qinfo[0]);
    put64(q, 0x3c, work + 0x85c);
    put32(q, 0x44, ctx);
    put32(q, 0x48, 1);
    put32(q, 0x50, r.parameter_id);
    put64(q, 0x64, work + 0x784);
    put64(q, 0x6c, work + 0x8a8);
    put32(q, 0x7c, r.uuid);
    put32(q, ta::START_SCS, u32::from(RENDER_SCS_ENABLE && rt.scs));
    // TA attachments are filled by render_attachments before publication.
    inline_uma(q, 0x190, r, 0, layout.inline_uma_engine_byte);
    timestamps(
        q,
        0x1cc,
        work,
        r.qinfo[0],
        ts_va[0] != 0 || ts_va[1] != 0,
        r.uuid,
        0,
        layout.auxiliary,
    );
    let f = 0x268;
    put32(q, f, 6);
    put64(q, f + 4, p.scene);
    put64(q, f + 0xc, r.pb_mgr);
    put64(q, f + 0x14, r.activity[0]);
    put64(q, f + 0x1c, r.qinfo[0]);
    put64(q, f + 0x24, work + 0x85c);
    put32(q, f + 0x2c, ctx);
    put64(q, f + 0x34, work + 0x784);
    put32(q, f + 0x40, r.uuid);
    put64(q, f + 0x48, r.fw_stamp[0]);
    put32(q, f + 0x50, target);
    put64(q, f + 0x78, p.ta_seq + 0x190);
    put32(q, f + 0x80, 0u32.wrapping_sub(f as u32));
    put64(q, f + 0x85, work + layout.completion as u64);
    put8(q, f + 0x8d, layout.finalize_flag);
    put32(q, f + 0x94, 0x40000002);
}

/// Encode the 25G83 82-record fragment work and base 0x380 sequence.
#[allow(clippy::too_many_arguments, dead_code)]
pub(crate) fn encode_fs(
    r: &RenderRefs,
    p: &PassRefs,
    u: &uapi::drm_asahi_cmd_render,
    ts_va: &[u64; 4],
    ctx: u32,
    usc: u64,
    n: u64,
    target: u32,
    geo: &Geometry,
    w: &mut [u8; fs::WORK_SIZE],
    q: &mut [u8],
) {
    encode_fs_for(&fs::V25G83, r, p, u, ts_va, ctx, usc, n, target, geo, w, q)
}

/// Encode the 82-record fragment work of `layout`'s ABI and base 0x380 sequence.
#[allow(clippy::too_many_arguments, dead_code)]
pub(crate) fn encode_fs_for(
    layout: &fs::Layout,
    r: &RenderRefs,
    p: &PassRefs,
    u: &uapi::drm_asahi_cmd_render,
    ts_va: &[u64; 4],
    ctx: u32,
    usc: u64,
    n: u64,
    target: u32,
    geo: &Geometry,
    w: &mut [u8; fs::WORK_SIZE],
    q: &mut [u8],
) {
    encode_fs_rt(
        layout,
        r,
        p,
        u,
        ts_va,
        ctx,
        usc,
        n,
        target,
        geo,
        &StageRt::DISABLED,
        w,
        q,
    )
}

/// [`encode_fs_for`] with the fragment stage's ray-query words. With [`StageRt::DISABLED`]
/// the bytes are [`encode_fs_for`]'s.
#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_fs_rt(
    layout: &fs::Layout,
    r: &RenderRefs,
    p: &PassRefs,
    u: &uapi::drm_asahi_cmd_render,
    ts_va: &[u64; 4],
    ctx: u32,
    usc: u64,
    _n: u64,
    target: u32,
    geo: &Geometry,
    rt: &StageRt,
    w: &mut [u8; fs::WORK_SIZE],
    q: &mut [u8],
) {
    w.fill(0);
    q.fill(0);
    let count = match layout.profile {
        fs::RegProfile::G16G => {
            let val: [u64; 82] = [
                1,
                u64::from(geo.utile_config),
                prog_rsrc(u, &u.eot, u.bg_eot_rsrc_spec_hi),
                prog_addr(usc, &u.eot),
                prog_rsrc(u, &u.bg, u.bg_rsrc_spec_hi),
                prog_addr(usc, &u.bg),
                u64::from(u.isp_merge_upper_x),
                u64::from(u.isp_merge_upper_y),
                0,
                0,
                0,
                0,
                u.ppp_multisamplectl,
                u64::from(geo.isp_blocks),
                u64::from(geo.isp_blocks),
                u64::from(geo.screen),
                0,
                rt.window | 1 << 9,
                p.heap_gva & !63,
                u.isp_scissor_base & !3,
                u.isp_dbias_base & !3,
                u64::from(geo.isp_control),
                u64::from(u.height_px) << 32 | u64::from(u.width_px),
                FS_ISP_CTRL_DEFAULT,
                u64::from(geo.tilebuffer_control),
                u64::from(u.isp_zls_pixels),
                u64::from(u.isp_bgobjdepth),
                u64::from(u.isp_bgobjvals),
                u.isp_oclqry_base & !15,
                u.zls_ctrl,
                FS_ZLS_SAMPLE_MASK_DEFAULT,
                0,
                u.depth.base,
                u.depth.base,
                u.stencil.base,
                u.stencil.base,
                0,
                0,
                0,
                0,
                u64::from(u.depth.stride),
                u64::from(u.depth.stride),
                u64::from(u.stencil.stride),
                u64::from(u.stencil.stride),
                u.depth.comp_base,
                u64::from(u.depth.comp_stride),
                u.depth.comp_base,
                u64::from(u.depth.comp_stride),
                u.stencil.comp_base,
                u64::from(u.stencil.comp_stride),
                u.stencil.comp_base,
                u64::from(u.stencil.comp_stride),
                p.tilemap_gva,
                geo.layer_metadata,
                u64::from(geo.region_stride) << 26,
                u64::from(geo.tile_mode),
                0,
                0,
                0,
                RENDER_CACHE_CONFIG,
                p.aux_gva,
                p.aux_gva,
                STAGE_CTRL_DEFAULT,
                0,
                geo.native_tiles,
                rt.intersection[0],
                rt.intersection[1],
                rt.intersection[2],
                rt.intersection[3],
                rt.intersection[4],
                rt.intersection[5],
                rt.size,
                rt.tail,
                rt.stack,
                layout.uma_ptc,
                DEFAULT_DUPM_CONTROL,
                u64::from(r.uuid),
                u64::from(r.uuid),
                u64::from(r.uuid),
                u64::from(r.parameter_id),
                compact(scene_list_va(r, p)),
                usc,
            ];
            stage_regs(&mut w[fs::REGS..], &fs::SEL, &val, rt.scs, 1)
        }
        fs::RegProfile::G15S => {
            let val: [u64; 82] = [
                1,
                u64::from(geo.utile_config),
                prog_rsrc(u, &u.eot, u.bg_eot_rsrc_spec_hi),
                prog_addr(usc, &u.eot),
                prog_rsrc(u, &u.bg, u.bg_rsrc_spec_hi),
                prog_addr(usc, &u.bg),
                u64::from(u.isp_merge_upper_x),
                u64::from(u.isp_merge_upper_y),
                0,
                0,
                0,
                0,
                u.ppp_multisamplectl,
                u64::from(geo.isp_blocks),
                u64::from(geo.isp_blocks),
                u64::from(geo.screen),
                rt.window | 1 << 9,
                p.heap_gva & !63,
                u.isp_scissor_base & !3,
                u.isp_dbias_base & !3,
                u64::from(geo.isp_control),
                u64::from(u.height_px) << 32 | u64::from(u.width_px),
                FS_ISP_CTRL_DEFAULT,
                u64::from(geo.tilebuffer_control),
                u64::from(u.isp_zls_pixels),
                u64::from(u.isp_bgobjdepth),
                u64::from(u.isp_bgobjvals),
                u.isp_oclqry_base & !15,
                u.zls_ctrl,
                FS_ZLS_SAMPLE_MASK_DEFAULT,
                0,
                u.depth.base,
                u.depth.base,
                u.stencil.base,
                u.stencil.base,
                0,
                0,
                0,
                0,
                u64::from(u.depth.stride),
                u64::from(u.depth.stride),
                u64::from(u.stencil.stride),
                u64::from(u.stencil.stride),
                u.depth.comp_base,
                u64::from(u.depth.comp_stride),
                u.depth.comp_base,
                u64::from(u.depth.comp_stride),
                u.stencil.comp_base,
                u64::from(u.stencil.comp_stride),
                u.stencil.comp_base,
                u64::from(u.stencil.comp_stride),
                p.tilemap_gva,
                geo.layer_metadata,
                u64::from(geo.region_stride) << 26,
                u64::from(geo.tile_mode),
                0,
                0,
                0,
                RENDER_CACHE_CONFIG,
                p.aux_gva,
                p.aux_gva,
                STAGE_CTRL_DEFAULT,
                STAGE_CTRL_DEFAULT,
                0,
                geo.native_tiles,
                0,
                rt.intersection[0],
                rt.intersection[1],
                rt.intersection[2],
                rt.intersection[3],
                rt.intersection[4],
                rt.intersection[5],
                rt.size,
                rt.tail,
                rt.stack,
                u64::from(r.parameter_id),
                compact(scene_list_va(r, p)),
                layout.uma_ptc,
                DEFAULT_DUPM_CONTROL,
                u64::from(r.uuid),
                u64::from(r.uuid),
                u64::from(r.uuid),
            ];
            stage_regs(&mut w[fs::REGS..], &fs::SEL_G15S, &val, rt.scs, 1)
        }
    };
    put32(w, 0, 1);
    put64(w, 4, r.counter[1]);
    put32(w, 0xc, ctx);
    put64(w, 0x14, p.fs_seq);
    put32(w, 0x1c, layout.seq_size as u32);
    put64(w, 0x20, r.fs_notifier + 0x200);
    put64(w, 0x28, r.pb_mgr);
    put64(w, 0x30, p.scene);
    put64(w, 0x38, p.scene + 0x100);
    put64(w, 0x40, p.tilemap_gva);
    match layout.profile {
        fs::RegProfile::G16G => {
            put32(w, 0x50, 1);
            put32(w, 0x54, geo.isp_blocks);
            put32(w, 0x60, geo.x_blocks as u32);
            put32(w, 0x64, geo.y_blocks as u32);
            put32(w, 0x68, geo.blocks);
        }
        fs::RegProfile::G15S => {
            put32(w, 0x48, 0x88);
            put32(w, 0x50, 1);
            put32(w, 0x54, geo.isp_blocks);
            put32(w, 0x68, u.isp_merge_upper_x);
            put32(w, 0x6c, u.isp_merge_upper_y);
        }
    }
    put32(w, 0x78, geo.tiles);
    put64(w, 0x780, p.fs_work_gva + 0x80);
    put16(w, 0x788, count);
    put16(w, 0x78a, count * 12);
    put64(w, 0x7a0, u.isp_dbias_base);
    put64(w, 0x7b0, u.isp_scissor_base);
    put64(w, 0x7c0, u.isp_oclqry_base);
    put64(w, 0x8f8, prog_rsrc(u, &u.bg, u.bg_rsrc_spec_hi));
    put64(w, 0x900, prog_addr(usc, &u.bg));
    put64(
        w,
        0x928,
        prog_rsrc(u, &u.partial_bg, u.bg_partial_rsrc_spec_hi),
    );
    put64(w, 0x930, prog_addr(usc, &u.partial_bg));
    put64(w, 0x938, u.zls_ctrl);
    put64(w, 0x940, FS_ZLS_SAMPLE_MASK_DEFAULT);
    put64(w, 0x948, u.depth.base);
    put64(w, 0x950, u64::from(u.depth.stride));
    put64(w, 0x958, u64::from(u.depth.comp_stride));
    put64(w, 0x960, u.depth.base);
    put64(w, 0x968, u.depth.base);
    put64(w, 0x970, u.depth.comp_base);
    put64(w, 0x978, u.stencil.base);
    put64(w, 0x980, u64::from(u.stencil.stride));
    put64(w, 0x988, u64::from(u.stencil.comp_stride));
    put64(w, 0x990, u.stencil.base);
    put64(w, 0x998, u.stencil.base);
    put64(w, 0x9a0, u.stencil.comp_base);
    put64(w, 0x9b8, u64::from(geo.tilebuffer_control));
    put64(w, 0x9c0, u64::from(geo.isp_control));
    put64(
        w,
        0x9c8,
        u64::from(u.height_px) << 32 | u64::from(u.width_px),
    );
    put64(w, 0x9d0, FS_ISP_CTRL_DEFAULT);
    put64(w, 0x9d8, u64::from(geo.tile_mode));
    put64(w, 0x9f4, prog_rsrc(u, &u.eot, u.bg_eot_rsrc_spec_hi));
    put64(w, 0x9fc, prog_addr(usc, &u.eot));
    put64(
        w,
        0xa14,
        prog_rsrc(u, &u.partial_eot, u.bg_eot_partial_rsrc_spec_hi),
    );
    put64(w, 0xa1c, prog_addr(usc, &u.partial_eot));
    put64(
        w,
        0xa28,
        u64::from(u.isp_bgobjvals) << 32 | u64::from(u.isp_bgobjdepth),
    );
    put64(w, 0xa50, u64::from(u.isp_zls_pixels));
    metadata(w, 0xbc0, r, 1, target);
    internal_pair(w, p, 1, ts_va);
    put64(w, 0xc46, r.uma_mgr[0]);
    put8(w, 0xc4e, 1);
    put64(w, 0xc57, r.uma_aux[1]);
    put_generation(w, fs::GENERATION, layout.generation_bytes, r.generation);
    put8(w, layout.flag, 1);

    let work = p.fs_work;
    put32(q, 0, 7);
    put64(q, 0x14, work + 0x80);
    put64(q, 0x1c, p.scene);
    put64(q, 0x24, r.activity[1]);
    put64(q, 0x2c, work + 0xb70);
    put64(q, 0x34, p.scene + layout.scene_field_off);
    put64(q, 0x3c, work + 0xbb0);
    put64(q, 0x44, work + 0xbb4);
    put64(q, 0x4c, r.qinfo[1]);
    put64(q, 0x54, work);
    put32(q, 0x5c, ctx);
    put32(q, 0x60, 1);
    put32(q, 0x68, r.parameter_id);
    put64(q, 0x7c, work + 0xa58);
    put64(q, 0x84, work + 0xbf0);
    put32(q, 0xa0, r.uuid);
    put32(q, fs::START_SCS, u32::from(RENDER_SCS_ENABLE && rt.scs));
    inline_uma(q, 0x1b0, r, 1, layout.inline_uma_engine_byte);
    timestamps(
        q,
        layout.ts_start,
        work,
        r.qinfo[1],
        ts_va[2] != 0 || ts_va[3] != 0,
        r.uuid,
        1,
        layout.auxiliary,
    );
    let f = layout.finalize;
    put32(q, f, 8);
    put32(q, f + 4, r.uuid);
    put64(q, f + 0xc, r.fw_stamp[1]);
    put32(q, f + 0x14, target);
    put64(q, f + 0x1c, p.scene);
    put64(q, f + 0x24, r.pb_mgr);
    put32(q, f + 0x2c, 1);
    put64(q, f + 0x30, r.activity[1]);
    put64(q, f + 0x38, work + 0xbb0);
    put64(q, f + 0x40, work + 0xbb4);
    put64(q, f + 0x48, work + 0xb70);
    put64(q, f + 0x50, r.qinfo[1]);
    put64(q, f + 0x58, work);
    put32(q, f + 0x60, ctx);
    put64(q, f + 0x64, work + 0xa58);
    put64(q, f + 0x98, p.fs_seq + 0x1b0);
    put32(q, f + 0xa0, 0u32.wrapping_sub(f as u32));
    put64(q, f + 0xa5, work + layout.completion as u64);
    if layout.compact_finalize {
        put32(q, f + 0xad, r.event[1]);
        put32(q, f + 0xb4, work::op::END);
    } else {
        put32(q, f + 0xad, 1);
        put8(q, f + 0xb1, 1);
        put32(q, f + 0xb2, r.event[1]);
        put32(q, f + 0xbc, work::op::END);
    }
}

/// Complete attachment blocks include the count at the last word. The scheduler
/// has validated full retained ranges; alignment is for firmware cache lines.
pub(crate) fn render_attachments(q: &mut [u8], engine: usize, att: &[uapi::drm_asahi_attachment]) {
    let finalize = if engine == 0 {
        ta::FINALIZE
    } else {
        fs::FINALIZE
    };
    render_attachments_for(q, engine, finalize, att);
}

/// [`render_attachments`] with an explicit finalize-record offset for ABIs whose FS
/// microsequence finalize offset differs from [`fs::FINALIZE`].
pub(crate) fn render_attachments_for(
    q: &mut [u8],
    engine: usize,
    finalize: usize,
    att: &[uapi::drm_asahi_attachment],
) {
    let base = if engine == 0 { 0x88 } else { 0xa8 };
    for (i, a) in att.iter().enumerate().take(16) {
        let start = a.pointer & !127;
        let end = align(a.pointer.wrapping_add(a.size), 128);
        let off = base + 16 * i;
        put64(q, off, start);
        put32(q, off + 8, (end.wrapping_sub(start) / 128) as u32);
        put16(q, off + 0xc, 0x18);
        put16(q, off + 0xe, 1);
    }
    put32(q, base + 0x100, att.len().min(16) as u32);
    let f = finalize + if engine == 0 { 0x84 } else { 0xa4 };
    put8(q, f, u8::from(!att.is_empty()));
}

/// Base scene metadata in caller-owned storage. A full scene belongs to the
/// retained slot and should not be placed on the kernel stack.
pub(crate) fn fill_scene(r: &RenderRefs, p: &PassRefs, out: &mut [u8]) {
    if out.len() < scene::ACTIVE_SIZE {
        return;
    }
    let len = out.len().min(scene::SIZE);
    let out = &mut out[..len];
    out.fill(0);
    put64(out, 0, p.scene_user_gva);
    put64(out, 8, p.scratch_fw);
    put64(out, 0x28, compact(scene_list_va(r, p)));
    put64(out, 0x40, p.scene + 0x200);
    put64(out, 0x500, r.uma_submitted);
}

/// Small scene header for direct writes into a zeroed retained firmware object.
pub(crate) fn scene(r: &RenderRefs, p: &PassRefs, _n: u64) -> [u8; 0x80] {
    let mut out = [0u8; 0x80];
    put64(&mut out, 0, p.scene_user_gva);
    put64(&mut out, 8, p.scratch_fw);
    put64(&mut out, 0x28, compact(scene_list_va(r, p)));
    put64(&mut out, 0x40, p.scene + 0x200);
    out
}

/// Active scene prefix block (`0x300..0x380`: optional InitBM record + own-TA wait barrier)
/// for direct clean same-VM writes without zeroing dead gaps in the 2 KiB scene scratch image.
pub(crate) fn scene_prefix(r: &RenderRefs, ctx: u32, target: u32, init: bool) -> [u8; 0x80] {
    let mut out = [0u8; 0x80];
    if init {
        put(
            &mut out,
            0,
            &initbm(ctx, r.parameter_id, r.pb_mgr, target),
        );
    }
    put(
        &mut out,
        0x40,
        &barrier(
            r.fw_stamp[0],
            target,
            r.event[0],
            target,
            0,
            work::BarrierType::Stamp,
        ),
    );
    out
}

/// Populate the scene-owned InitBM and own-TA wait before exposing either work.
pub(crate) fn scene_render(
    r: &RenderRefs,
    p: &PassRefs,
    ts: &[u64; 4],
    ctx: u32,
    target: u32,
    init: bool,
    out: &mut [u8],
) {
    if init {
        put(out, 0x300, &initbm(ctx, r.parameter_id, r.pb_mgr, target));
    }
    put(
        out,
        0x340,
        &barrier(
            r.fw_stamp[0],
            target,
            r.event[0],
            target,
            0,
            work::BarrierType::Stamp,
        ),
    );
    for (i, value) in ts.iter().enumerate() {
        put64(out, 0x610 + i / 2 * 0x20 + i % 2 * 8, *value);
    }
    let _ = p;
}

/// Fresh PB initialization. The zero +0xc/+0x10 request a firmware rebuild.
pub(crate) fn initbm(ctx: u32, parameter_id: u32, pb_mgr: u64, target: u32) -> [u8; initbm::SIZE] {
    let mut x = [0u8; initbm::SIZE];
    put32(&mut x, 0, 6);
    put32(&mut x, 4, ctx);
    put32(&mut x, 8, parameter_id);
    put64(&mut x, 0x14, pb_mgr);
    put32(&mut x, 0x1c, target);
    x
}

/// Additional API fragment-end copies. Returns None without touching output if
/// the fixed eight-copy grammar or retained sequence allocation cannot fit.
#[allow(dead_code)]
pub(crate) fn append_fs_timestamp_copies(
    w: &mut [u8; fs::WORK_SIZE],
    q: &mut [u8],
    p: &PassRefs,
    copies: &[u64; 8],
    scene: &mut [u8],
) -> Option<usize> {
    let count = copies.iter().filter(|&&va| va != 0).count();
    let length = fs::SEQ_SIZE + count * 0x4c;
    if q.len() < length || scene.len() < 0x780 {
        return None;
    }
    if count == 0 {
        return Some(length);
    }
    q.copy_within(0x288..fs::SEQ_SIZE, 0x288 + count * 0x4c);
    let mut record = [0u8; 0x4c];
    record.copy_from_slice(&q[0x23c..0x288]);
    let mut ordinal = 0;
    for (i, &va) in copies.iter().enumerate() {
        if va == 0 {
            continue;
        }
        put64(scene, 0x708 + i * 16, va);
        put64(&mut record, 0x24, p.scene + 0x700 + i as u64 * 16);
        put(q, 0x288 + ordinal * 0x4c, &record);
        ordinal += 1;
    }
    put32(
        q,
        0x328 + count * 0x4c,
        0u32.wrapping_sub((0x288 + count * 0x4c) as u32),
    );
    put32(w, 0x1c, length as u32);
    Some(length)
}
