// SPDX-License-Identifier: GPL-2.0-only

//! Render command template cache for M5 and G17P (patching per-render fields into WC ring slots).

use kernel::prelude::*;
use kernel::uapi;

use crate::cmd::{self, KickSlots, SksmRenderArgs};

pub(crate) const TA_BYTES: usize = 0x9a0;
pub(crate) const G17P_TA_BYTES: usize = 0x9c0;
const TA_MAX_BYTES: usize = G17P_TA_BYTES;
pub(crate) const FRAGMENT_BYTES: usize = 0x2240;
pub(crate) const FRAGMENT_OFFSET: usize = 0x4000;
pub(crate) const RING_SLOTS_MAX: usize = 64;
const TEMPLATE_CACHE_ENTRIES: usize = 128;
const TA_PROGRAM: usize = 0x60;
const FRAGMENT_PROGRAMS: [usize; 4] = [0xa0, 0x7c0, 0xee0, 0x1600];
const PROGRAM_AREA: usize = 0x700;
const REGISTER_BYTES: usize = 12;

#[derive(Clone, Copy, PartialEq, Eq)]
enum State { Empty, Pending, Admitted, Rejected }

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Path { Full, Unmapped, Patched, Verified, Mismatch }

/// Non-per-render inputs; exhaustive destructuring enforces every new field is keyed or patched.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Key {
    usc_exec_base: u64,
    context_id: u32,
    context_generation: u8,
    pb_slot: u32,
    cluster_affinity: u32,
    fl_slot: u32,
    fl_ctrl_va: u64,
    pb_va: u64,
    scene_end_va: u64,
    tpc_va: u64,
    tpc_size: u64,
    gtp_va: [u64; 8],
    ta_qid: u32,
    render_channel: u32,
    fs_qid: u32,
    stamps: [u64; 4],
    sgx: [u32; 2],
    num_clusters: u32,
    stages: [crate::resources::StagePlan; 2],
    g17d: bool,
    j813: bool,
    g17p_regs: bool,
    mesh_class: u8,
    mesh_storage: u64,
    ray: [crate::rt::StageRay; 2],
    surfaces: [u64; 4],
    controls: [u64; 3],
    rsrc_specs: [u64; 4],
    pass: [u32; 10],
    shape: [u16; 3],
    utile: [u8; 2],
}

impl Key {
    fn new(a: &SksmRenderArgs<'_>) -> Self {
        let SksmRenderArgs {
            pkt, usc_exec_base, context_id, context_generation, pb_slot, cluster_affinity,
            fl_slot, fl_ctrl_va, kick_record_va: _, pb_va, scene_va: _, scene_end_va,
            pm_scratch: _, pm_metric: _, tilemap_va: _, layermeta_va: _, heapmeta_va: _,
            tpc_va, tpc_size, gtp_va, deflake_va: _, ta_status_va: _, fs_status_va: _,
            fs_status_fw_va: _, aux_fb_va: _, ta_usage_fw_va: _, fs_usage_fw_va: _,
            timestamp_va: _, ta_qid, render_channel, fs_qid, ta_desc_low_va: _, fs_desc_low_va: _,
            ta_stamp_va, ta_aux_stamp_va, fs_stamp_va, fs_aux_stamp_va, ordinal: _,
            ta_kick_ts: _, fs_kick_ts: _, pass_seq: _, stamp_val: _, sgx_2104, sgx_210c,
            num_clusters, fragment_busy: _, fs_aux_control: _, ta_notify: _, work_state_word: _,
            ta_ids: _, fs_ids: _, stages, g17d, j813, g17p_regs, mesh_class, mesh_storage, ray,
        } = *a;
        let uapi::drm_aurora_pkt_render {
            ta_prior_render: _, ta_prior_compute: _, frag_prior_render: _, frag_prior_compute: _,
            vdm_ctrl_stream_base: _, isp_scissor_base: _, isp_dbias_base: _, isp_oclqry_base: _,
            depth_base, depth_comp_base, stencil_base, stencil_comp_base, zls_ctrl, ppp_ctrl,
            ppp_multisamplectl, render_flags, width_px, height_px, layers, samples,
            sample_size_bytes, utile_width_px, utile_height_px, isp_merge_upper_x,
            isp_merge_upper_y, isp_zls_pixels, depth_stride_bytes, depth_comp_stride_bytes,
            stencil_stride_bytes, stencil_comp_stride_bytes, depth_clear_value: _,
            isp_bgobjvals: _, bg, eot, partial_bg, partial_eot, sampler_heap: _,
            sampler_count: _, pad_sampler: _,
        } = *pkt;
        Self {
            usc_exec_base, context_id, context_generation, pb_slot, cluster_affinity, fl_slot,
            fl_ctrl_va, pb_va, scene_end_va, tpc_va, tpc_size, gtp_va, ta_qid, render_channel,
            fs_qid, stamps: [ta_stamp_va, ta_aux_stamp_va, fs_stamp_va, fs_aux_stamp_va],
            sgx: [sgx_2104, sgx_210c], num_clusters, stages, g17d, j813, g17p_regs, mesh_class,
            mesh_storage, ray,
            surfaces: [depth_base, depth_comp_base, stencil_base, stencil_comp_base],
            controls: [zls_ctrl, ppp_ctrl, ppp_multisamplectl],
            rsrc_specs: [bg.rsrc_spec, eot.rsrc_spec, partial_bg.rsrc_spec, partial_eot.rsrc_spec],
            pass: [
                render_flags, width_px, height_px, isp_merge_upper_x, isp_merge_upper_y,
                isp_zls_pixels, depth_stride_bytes, depth_comp_stride_bytes, stencil_stride_bytes,
                stencil_comp_stride_bytes,
            ],
            shape: [layers, samples, sample_size_bytes],
            utile: [utile_width_px, utile_height_px],
        }
    }

    fn tag(&self) -> u64 {
        const MUL: u64 = 0x9e37_79b9_7f4a_7c15;
        let mut h = (u64::from(self.pass[1]) << 32) | u64::from(self.pass[2]);
        for v in [
            u64::from(self.pass[0]) | (u64::from(self.shape[0]) << 32),
            self.controls[0],
            self.usc_exec_base,
            self.rsrc_specs[0] ^ self.rsrc_specs[1].rotate_left(32),
            self.surfaces[0],
            self.surfaces[2],
            self.pb_va,
            (u64::from(self.context_id) << 8) | u64::from(self.context_generation),
        ] {
            h = (h ^ v).wrapping_mul(MUL);
        }
        h ^ (h >> 33)
    }
}

#[derive(Clone, Copy, Default)]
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

#[derive(Clone, Copy, Default)]
struct PartialOffsets {
    store_eot_va: u16,
    store_pipeline_2: u16,
    resume_eot_va: u16,
    resume_pipeline_2: u16,
    resume_bg_va: u16,
    resume_stencil: u16,
    load_bg_va: u16,
    load_stencil: u16,
    load_pipeline_2: u16,
}

#[derive(Clone, Copy, Default)]
struct FragOffsets {
    eot_va: u16,
    store_pipeline_2: u16,
    bg_va: u16,
    heapmeta: u16,
    scissor: u16,
    dbias: u16,
    depth_clear: u16,
    stencil_clear: u16,
    occlusion: u16,
    tilemap: u16,
    layermeta: u16,
    aux_fb: [u16; 2],
    ids: [u16; 3],
    pm_scratch: u16,
    aux_control: u16,
    key: [u16; 2],
    frag_status: u16,
    partial: PartialOffsets,
}

fn program(cmd: &[u8], base: usize, is_m5: bool) -> Option<impl Iterator<Item = (u32, u16)> + '_> {
    let raw = cmd.get(base + PROGRAM_AREA + 8..base + PROGRAM_AREA + 12)?;
    let raw = u32::from_le_bytes(raw.try_into().ok()?);
    let count = if is_m5 {
        raw as usize
    } else {
        let n = (raw & 0xffff) as usize;
        if (raw >> 16) as usize != n * REGISTER_BYTES {
            return None;
        }
        n
    };
    if count * REGISTER_BYTES > PROGRAM_AREA {
        return None;
    }
    Some((0..count).filter_map(move |i| {
        let at = base + i * REGISTER_BYTES;
        let reg = u32::from_le_bytes(cmd.get(at..at + 4)?.try_into().ok()?);
        Some((reg, u16::try_from(at + 4).ok()?))
    }))
}

fn find<const N: usize>(cmd: &[u8], base: usize, is_m5: bool, want: [u32; N]) -> Option<[u16; N]> {
    let mut found = [None; N];
    for (reg, at) in program(cmd, base, is_m5)? {
        if let Some(i) = (0..N).find(|&i| want[i] == reg && found[i].is_none()) {
            found[i] = Some(at);
        }
    }
    let mut out = [0u16; N];
    for (o, f) in out.iter_mut().zip(found) {
        *o = f?;
    }
    Some(out)
}

impl TaOffsets {
    /// `0x1c880` appears twice: first VDM stream, then deflake stream.
    fn discover(ta: &[u8], is_m5: bool) -> Option<Self> {
        let r = find(ta, TA_PROGRAM, is_m5, [
            0x1c039, 0x1c9c8, 0x1c031, 0x1c9c0, 0x10111, 0x1c9b0, 0x1c880, 0x10119, 0x1c9b8,
            0x1c950, 0x1c880, 0x1c079, 0x1c9d8, 0x1ca30, 0x16c39, 0x1c910, 0x1ca10, 0x014a1,
            0x0a349, 0x10209, 0x1c9f0, 0x14320, 0x14318,
        ])?;
        Some(Self {
            tilemap: [r[0], r[1]], heapmeta: [r[2], r[3]], vdm: r[6],
            deflake_stream: [r[4], r[5], r[10]], deflake_aux: [r[7], r[8]], deflake: r[9],
            layermeta: [r[11], r[12]], pm_scratch: [r[13], r[14]], pm_metric: r[15],
            ids: [r[16], r[17], r[18]], key: [r[19], r[20], r[21]], ta_status: r[22],
        })
    }
}

impl FragOffsets {
    fn discover(fs: &[u8], is_m5: bool, g17p_regs: bool) -> Option<Self> {
        let [main, store, resume, load] = FRAGMENT_PROGRAMS;
        let m = find(fs, main, is_m5, [
            0x15381, 0x15371, 0x16098, 0x15301, 0x15309, 0x15311, 0x16429, 0x16060, 0x16461,
            0x16090, 0x160e0, 0x01499, 0x0a341, 0x1ca28, 0x10211, 0x10420, 0x14080,
        ])?;
        let s = find(fs, store, is_m5, [0x15381])?;
        let r = find(fs, resume, is_m5, [0x15381, 0x15371, 0x15309])?;
        let l = find(fs, load, is_m5, [0x15371, 0x15309])?;
        let (store_pipeline_2, aux_control, scissor, dbias, sp2, rp2, lp2) =
            if is_m5 && !g17p_regs {
                let [sp, aux] = find(fs, main, true, [0x153b9, 0x0a741])?;
                (
                    sp, aux, 0, 0,
                    find(fs, store, true, [0x153b9])?[0],
                    find(fs, resume, true, [0x153b9])?[0],
                    find(fs, load, true, [0x153b9])?[0],
                )
            } else {
                let [sc, db] = find(fs, main, is_m5, [0x15109, 0x15101])?;
                (0, 0, sc, db, 0, 0, 0)
            };
        Some(Self {
            eot_va: m[0], store_pipeline_2, bg_va: m[1], heapmeta: m[2], scissor, dbias,
            depth_clear: m[3], stencil_clear: m[4], occlusion: m[5], tilemap: m[6],
            layermeta: m[7], aux_fb: [m[8], m[9]], ids: [m[10], m[11], m[12]],
            pm_scratch: m[13], aux_control, key: [m[14], m[15]], frag_status: m[16],
            partial: PartialOffsets {
                store_eot_va: s[0], store_pipeline_2: sp2, resume_eot_va: r[0],
                resume_pipeline_2: rp2, resume_bg_va: r[1], resume_stencil: r[2],
                load_bg_va: l[0], load_stencil: l[1], load_pipeline_2: lp2,
            },
        })
    }
}

#[inline(always)]
fn put32(out: &mut [u8], at: usize, value: u32) {
    out[at..at + 4].copy_from_slice(&value.to_le_bytes());
}

#[inline(always)]
fn put64(out: &mut [u8], at: usize, value: u64) {
    out[at..at + 8].copy_from_slice(&value.to_le_bytes());
}

#[inline(always)]
fn put64_all(out: &mut [u8], offs: &[u16], value: u64) {
    for &o in offs {
        put64(out, usize::from(o), value);
    }
}

/// Write per-render fields of `a` into a pair's commands with stores only (WC-safe).
fn patch_pair(
    is_m5: bool,
    ta_off: &TaOffsets,
    fs_off: &FragOffsets,
    ta: &mut [u8],
    fs: &mut [u8; FRAGMENT_BYTES],
    a: &SksmRenderArgs<'_>,
) {
    let v = cmd::SksmRenderDynamic::new(a, is_m5);
    let p = a.pkt;
    let at = usize::from;

    put64(ta, 0x04, v.ta_sequence);
    put64(ta, 0x10, a.kick_record_va);
    put64(ta, 0x28, a.scene_va);
    if !is_m5 {
        put32(ta, 0x48, v.ta_ordinal_term);
    }
    put64(ta, TA_PROGRAM + PROGRAM_AREA, a.ta_desc_low_va + TA_PROGRAM as u64);
    put64_all(ta, &ta_off.tilemap, v.tilemap);
    put64_all(ta, &ta_off.heapmeta, v.heapmeta);
    put64_all(ta, &ta_off.deflake_stream, v.deflake_stream);
    put64_all(ta, &ta_off.deflake_aux, v.deflake_aux);
    put64(ta, at(ta_off.deflake), v.deflake);
    put64(ta, at(ta_off.vdm), v.vdm);
    put64_all(ta, &ta_off.layermeta, v.ta_layermeta);
    put64_all(ta, &ta_off.pm_scratch, a.pm_scratch);
    put64(ta, at(ta_off.pm_metric), a.pm_metric);
    put64_all(ta, &ta_off.ids, a.ta_ids);
    put64_all(ta, &ta_off.key, v.key);
    put64(ta, at(ta_off.ta_status), a.ta_status_va | 1);
    put32(ta, 0x7a0, a.stamp_val);
    put32(ta, 0x7a4, u32::from(a.fragment_busy));
    put64(ta, 0x7a8, a.fs_kick_ts & 0x00ff_ffff_ffff);
    ta[0x7b0] = a.pass_seq;
    ta[0x7b1] = a.pass_seq;
    if is_m5 {
        put64(ta, 0x7d6, v.deflake_stream);
    } else {
        put32(ta, 0x7d6, v.deflake_stream as u32);
    }
    put32(ta, 0x86e, (a.ta_ids >> 32) as u32);
    if !is_m5 {
        put64(ta, 0x87a, p.sampler_heap);
        put32(ta, 0x882, p.sampler_count);
        put32(ta, 0x886, v.sampler_max);
    }
    put32(ta, 0x8b6, a.stamp_val);
    if is_m5 {
        put32(ta, 0x8be, a.render_channel);
        put32(ta, 0x8c2, 0);
    } else {
        put32(ta, 0x8c2, u32::from(a.ta_notify));
    }
    put64(ta, 0x8c6, v.ta_completion);
    put64(ta, 0x8ce, a.ta_ids & 0xffff_ffff);
    if !is_m5 {
        put32(ta, 0x8d6, a.ordinal as u32);
    }
    put64(ta, 0x8fe, a.timestamp_va);
    let tail_shift = if a.j813 { 6 } else { 0 };
    if is_m5 {
        put64(ta, 0x906, a.timestamp_va + 8);
        put64(ta, 0x937 + tail_shift, v.tail_descriptor);
        put64(ta, 0x93f + tail_shift, a.ta_usage_fw_va);
    } else {
        let (b0, b1) = if a.ordinal == 0 { (0xd0, 0x91) } else { (0, 0) };
        ta[0x93e] = b0;
        ta[0x93f] = b1;
        put64(ta, 0x945, a.ta_status_va);
    }

    put64(fs, 0x04, v.fs_sequence);
    put64(fs, 0x20, a.kick_record_va);
    put64(fs, 0x30, a.scene_va);
    put64(fs, 0x40, a.tilemap_va);
    fs[0x90] = a.pass_seq;
    for base in FRAGMENT_PROGRAMS {
        put64(fs, base + PROGRAM_AREA, a.fs_desc_low_va + base as u64);
    }
    put64(fs, at(fs_off.eot_va), v.eot_va);
    if fs_off.store_pipeline_2 != 0 {
        put64(fs, at(fs_off.store_pipeline_2), v.eot_va);
    }
    put64(fs, at(fs_off.bg_va), v.bg_va);
    put64(fs, at(fs_off.heapmeta), a.heapmeta_va);
    if fs_off.scissor != 0 {
        put64(fs, at(fs_off.scissor), p.isp_scissor_base);
    }
    if fs_off.dbias != 0 {
        put64(fs, at(fs_off.dbias), p.isp_dbias_base);
    }
    put64(fs, at(fs_off.depth_clear), u64::from(p.depth_clear_value));
    put64(fs, at(fs_off.stencil_clear), v.stencil_word);
    put64(fs, at(fs_off.occlusion), p.isp_oclqry_base);
    put64(fs, at(fs_off.tilemap), a.tilemap_va);
    put64(fs, at(fs_off.layermeta), v.fs_layermeta);
    put64_all(fs, &fs_off.aux_fb, a.aux_fb_va);
    put64_all(fs, &fs_off.ids, a.fs_ids);
    put64(fs, at(fs_off.pm_scratch), a.pm_scratch);
    if fs_off.aux_control != 0 {
        put64(fs, at(fs_off.aux_control), if a.j813 { 0 } else { a.fs_aux_control });
    }
    put64_all(fs, &fs_off.key, v.key);
    put64(fs, at(fs_off.frag_status), a.fs_status_va | 1);
    let po = &fs_off.partial;
    put64(fs, at(po.store_eot_va), v.peot_va);
    put64(fs, at(po.resume_eot_va), v.peot_va);
    put64(fs, at(po.resume_bg_va), v.pbg_va);
    put64(fs, at(po.resume_stencil), v.stencil_word);
    put64(fs, at(po.load_bg_va), v.pbg_va);
    put64(fs, at(po.load_stencil), v.stencil_word);
    if po.store_pipeline_2 != 0 {
        put64(fs, at(po.store_pipeline_2), v.peot_va);
    }
    if po.resume_pipeline_2 != 0 {
        put64(fs, at(po.resume_pipeline_2), v.peot_va);
    }
    if po.load_pipeline_2 != 0 {
        put64(fs, at(po.load_pipeline_2), v.eot_va);
    }
    put64(fs, 0x1d20, p.isp_dbias_base);
    put64(fs, 0x1d30, p.isp_scissor_base);
    put64(fs, 0x1d40, p.isp_oclqry_base);
    put64(fs, 0x1e80, v.bg_va);
    put64(fs, 0x1eb0, v.pbg_va);
    put64(fs, 0x1f7c, v.eot_va);
    put64(fs, 0x1f9c, v.peot_va);
    if is_m5 {
        put64(fs, 0x1fa8, v.zs_clear);
    } else {
        put32(fs, 0x1fa8, p.depth_clear_value);
    }
    put32(fs, 0x2108, (a.fs_ids >> 32) as u32);
    put32(fs, 0x2150, a.stamp_val);
    if is_m5 {
        put32(fs, 0x2158, a.render_channel);
        put32(fs, 0x215c, 0);
    }
    put64(fs, 0x2160, v.fs_completion);
    put64(fs, 0x2168, a.fs_ids & 0xffff_ffff);
    if is_m5 {
        put64(fs, 0x2198, a.timestamp_va + 16);
        put64(fs, 0x21a0, a.timestamp_va + 24);
        put64(fs, 0x21d9 + tail_shift, a.fs_usage_fw_va);
    } else {
        put32(fs, 0x2170, a.ordinal as u32);
        put64(fs, 0x2198, a.timestamp_va);
        put64(fs, 0x21a0, a.timestamp_va + 8);
        put64(fs, 0x21d7, a.fs_status_va);
        put64(fs, 0x21df, a.fs_status_fw_va);
    }
}

struct TemplateEntry {
    state: State,
    generation: u64,
    last_used: u64,
    key: Key,
    ta_off: TaOffsets,
    fs_off: FragOffsets,
    slots: (KickSlots, KickSlots),
    ta: [u8; TA_MAX_BYTES],
    fs: [u8; FRAGMENT_BYTES],
}

pub(crate) struct TemplateSlot {
    is_m5: bool,
    next_generation: u64,
    use_clock: u64,
    last_hit: usize,
    tags: [u64; TEMPLATE_CACHE_ENTRIES],
    occupied: u128,
    slot_gen: [u64; RING_SLOTS_MAX],
    work_ta: [u8; TA_MAX_BYTES],
    work_fs: [u8; FRAGMENT_BYTES],
    verify_ta: [u8; TA_MAX_BYTES],
    verify_fs: [u8; FRAGMENT_BYTES],
    entries: [Option<KVBox<TemplateEntry>>; TEMPLATE_CACHE_ENTRIES],
}

impl TemplateSlot {
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn new() -> Result<KVBox<Self>> {
        Self::new_for(true)
    }

    pub(crate) fn new_for(is_m5: bool) -> Result<KVBox<Self>> {
        let t = KVBox::<Self>::new_uninit(GFP_KERNEL)?;
        let p = t.as_ptr().cast_mut();
        // SAFETY: all fields except `entries` are valid zeroed; `is_m5`/`entries` written next.
        unsafe {
            core::ptr::write_bytes(p, 0, 1);
            core::ptr::addr_of_mut!((*p).is_m5).write(is_m5);
            core::ptr::addr_of_mut!((*p).entries).write([const { None }; TEMPLATE_CACHE_ENTRIES]);
            Ok(t.assume_init())
        }
    }

    #[inline]
    fn ta_len(&self) -> usize {
        if self.is_m5 { TA_BYTES } else { G17P_TA_BYTES }
    }

    pub(crate) fn forget_slots(&mut self) {
        self.slot_gen = [0; RING_SLOTS_MAX];
    }

    fn lookup(&self, tag: u64, key: &Key) -> Option<usize> {
        let hit = |i: usize| {
            self.occupied & (1u128 << i) != 0
                && self.tags[i] == tag
                && self.entries[i].as_ref().is_some_and(|e| e.key == *key)
        };
        if hit(self.last_hit) {
            return Some(self.last_hit);
        }
        (0..TEMPLATE_CACHE_ENTRIES).find(|&i| hit(i))
    }

    fn victim(&mut self) -> Option<usize> {
        if let Some(i) = (0..TEMPLATE_CACHE_ENTRIES).find(|&i| self.occupied & (1u128 << i) == 0) {
            if self.entries[i].is_none() {
                let e = KVBox::<TemplateEntry>::new_uninit(GFP_KERNEL).ok()?;
                let p = e.as_ptr().cast_mut();
                // SAFETY: all fields except `state`/`slots` are valid zeroed; both written next.
                let e = unsafe {
                    core::ptr::write_bytes(p, 0, 1);
                    core::ptr::addr_of_mut!((*p).state).write(State::Empty);
                    core::ptr::addr_of_mut!((*p).slots).write(([None; 4], [None; 4]));
                    e.assume_init()
                };
                self.entries[i] = Some(e);
            }
            return Some(i);
        }
        (0..TEMPLATE_CACHE_ENTRIES)
            .filter_map(|i| Some((self.entries[i].as_ref()?.last_used, i)))
            .min()
            .map(|(_, i)| i)
    }

    fn clear(&mut self, i: usize) {
        if let Some(e) = self.entries[i].as_deref_mut() {
            e.state = State::Empty;
        }
        self.occupied &= !(1u128 << i);
        self.tags[i] = 0;
    }

    fn bump(counter: &mut u64) -> u64 {
        *counter = counter.wrapping_add(1).max(1);
        *counter
    }

    fn capture(&mut self, slot: usize, key: Key, tag: u64, slots: (KickSlots, KickSlots)) -> Path {
        let Some(v) = self.victim() else { return Path::Full };
        let ta_len = self.ta_len();
        let offsets = TaOffsets::discover(&self.work_ta[..ta_len], self.is_m5)
            .zip(FragOffsets::discover(&self.work_fs, self.is_m5, key.g17p_regs));
        let (Some((ta_off, fs_off)), Some(e)) = (offsets, self.entries[v].as_deref_mut()) else {
            self.clear(v);
            return Path::Unmapped;
        };
        e.ta[..ta_len].copy_from_slice(&self.work_ta[..ta_len]);
        e.fs.copy_from_slice(&self.work_fs);
        e.key = key;
        e.ta_off = ta_off;
        e.fs_off = fs_off;
        e.slots = slots;
        e.generation = Self::bump(&mut self.next_generation);
        e.last_used = Self::bump(&mut self.use_clock);
        e.state = State::Pending;
        self.slot_gen[slot] = e.generation;
        self.tags[v] = tag;
        self.occupied |= 1u128 << v;
        self.last_hit = v;
        Path::Full
    }

    fn encode_full(&mut self, a: &SksmRenderArgs<'_>) -> (KickSlots, KickSlots) {
        if self.is_m5 {
            cmd::encode_sksm_render_m5(&mut self.work_ta[..TA_BYTES], &mut self.work_fs, a)
        } else {
            cmd::encode_sksm_render_g17p(&mut self.work_ta[..G17P_TA_BYTES], &mut self.work_fs, a)
        }
    }
}

pub(crate) fn encode(
    ta: &mut [u8; TA_BYTES],
    fs: &mut [u8; FRAGMENT_BYTES],
    slot: usize,
    a: &SksmRenderArgs<'_>,
    tpl: &mut TemplateSlot,
) -> ((KickSlots, KickSlots), Path) {
    encode_slice(&mut ta[..], fs, slot, a, tpl)
}

pub(crate) fn encode_g17p(
    ta: &mut [u8; G17P_TA_BYTES],
    fs: &mut [u8; FRAGMENT_BYTES],
    slot: usize,
    a: &SksmRenderArgs<'_>,
    tpl: &mut TemplateSlot,
) -> ((KickSlots, KickSlots), Path) {
    encode_slice(&mut ta[..], fs, slot, a, tpl)
}

fn encode_slice(
    ta: &mut [u8],
    fs: &mut [u8; FRAGMENT_BYTES],
    slot: usize,
    a: &SksmRenderArgs<'_>,
    tpl: &mut TemplateSlot,
) -> ((KickSlots, KickSlots), Path) {
    let (ta_len, is_m5) = (tpl.ta_len(), tpl.is_m5);
    let key = Key::new(a);
    let tag = key.tag();
    let Some((i, slot)) = tpl.lookup(tag, &key).zip((slot < RING_SLOTS_MAX).then_some(slot)) else {
        let out = tpl.encode_full(a);
        ta[..ta_len].copy_from_slice(&tpl.work_ta[..ta_len]);
        fs.copy_from_slice(&tpl.work_fs);
        if slot >= RING_SLOTS_MAX {
            return (out, Path::Full);
        }
        tpl.slot_gen[slot] = 0;
        return (out, tpl.capture(slot, key, tag, out));
    };
    tpl.last_hit = i;
    let now = TemplateSlot::bump(&mut tpl.use_clock);
    let Some(e) = tpl.entries[i].as_deref_mut() else {
        return (tpl.encode_full(a), Path::Full);
    };
    e.last_used = now;
    match e.state {
        State::Admitted if tpl.slot_gen[slot] == e.generation => {
            patch_pair(is_m5, &e.ta_off, &e.fs_off, &mut ta[..ta_len], fs, a);
            (e.slots, Path::Patched)
        }
        State::Admitted => {
            patch_pair(is_m5, &e.ta_off, &e.fs_off, &mut e.ta[..ta_len], &mut e.fs, a);
            ta[..ta_len].copy_from_slice(&e.ta[..ta_len]);
            fs.copy_from_slice(&e.fs);
            tpl.slot_gen[slot] = e.generation;
            (e.slots, Path::Patched)
        }
        State::Pending => {
            tpl.verify_ta[..ta_len].copy_from_slice(&e.ta[..ta_len]);
            tpl.verify_fs.copy_from_slice(&e.fs);
            let (ta_off, fs_off, generation, seen) = (e.ta_off, e.fs_off, e.generation, e.slots);
            patch_pair(
                is_m5, &ta_off, &fs_off, &mut tpl.verify_ta[..ta_len], &mut tpl.verify_fs, a,
            );
            let out = tpl.encode_full(a);
            ta[..ta_len].copy_from_slice(&tpl.work_ta[..ta_len]);
            fs.copy_from_slice(&tpl.work_fs);
            let same = tpl.verify_ta[..ta_len] == tpl.work_ta[..ta_len]
                && tpl.verify_fs == tpl.work_fs
                && seen == out;
            let (state, slot_gen, path) = if same {
                (State::Admitted, generation, Path::Verified)
            } else {
                (State::Rejected, 0, Path::Mismatch)
            };
            if let Some(e) = tpl.entries[i].as_deref_mut() {
                e.state = state;
            }
            tpl.slot_gen[slot] = slot_gen;
            (out, path)
        }
        State::Rejected | State::Empty => {
            let out = tpl.encode_full(a);
            ta[..ta_len].copy_from_slice(&tpl.work_ta[..ta_len]);
            fs.copy_from_slice(&tpl.work_fs);
            tpl.slot_gen[slot] = 0;
            (out, Path::Full)
        }
    }
}
