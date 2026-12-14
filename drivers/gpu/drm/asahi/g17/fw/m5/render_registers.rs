// SPDX-License-Identifier: GPL-2.0-only OR MIT
//! M5 register adaptation over the shared render-pass/resource lowering.
#![allow(dead_code)]
use kernel::prelude::*;
use super::super::{kick::RegisterWrite, render::{RenderArgs, RenderPass, M5RegisterPrograms as RegisterPrograms}};
use super::render::M5RenderCommandInputs;

/// A pass's tiler context store for N clusters: 0x20 + 0x40 x N bytes of per-cluster control
/// words, the auxiliary sub-buffer at the next 64-byte boundary, the state stream
/// align64((N + 1) x 0x2e0) after it, and N x 0x680 + 0x800 bytes of the stream's storage
/// beyond it. Offsets from the store's base.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct ContextStore {
    pub(crate) auxiliary: usize,
    pub(crate) stream: usize,
    pub(crate) extent: usize,
}
const fn align64(bytes: usize) -> usize {
    (bytes + 63) & !63
}
impl ContextStore {
    pub(crate) const fn of(clusters: usize) -> Self {
        let auxiliary = align64(0x20 + 0x40 * clusters);
        let stream = auxiliary + align64(0x2e0 * (clusters + 1));
        Self { auxiliary, stream, extent: stream + 0x680 * clusters + 0x800 }
    }

    /// The four-cluster Max and G17D use their physical cluster count for the
    /// control words and state stream. Other boards keep the two-cluster store.
    pub(crate) const fn selected(board: &super::initdata::Board) -> Self {
        Self::of(if board.g17d_forms() || board.clusters == 4 {
            board.clusters as usize
        } else { 2 })
    }
}
const _: () = {
    let two = ContextStore::of(2);
    assert!(two.auxiliary == 0xc0 && two.stream == 0x980 && two.extent == 0x1e80);
    let max = ContextStore::selected(&super::initdata::J716C);
    assert!(max.auxiliary == 0x140 && max.stream == 0xfc0 && max.extent == 0x31c0);
    let eight = ContextStore::of(8);
    assert!(eight.auxiliary == 0x240 && eight.stream == 0x1c40 && eight.extent == 0x5840);
};

fn utile_config(p: &RenderPass) -> u64 {
    (u64::from(p.utile_width / 16) << 12) | (u64::from(p.utile_height / 16) << 14)
        | u64::from(p.samples_log2)
}
#[derive(Copy, Clone, PartialEq, Eq)]
pub(crate) struct M5RenderStageControls {
    pub(crate) scs: crate::g17::render_resources::StageScratch,

    pub(crate) resource_flags: u64,

    pub(crate) resource_control: u64,

    pub(crate) ptc_max: u32,
    pub(crate) work_key: u64,
}

#[derive(Copy, Clone)]
pub(crate) struct M5RenderControls {
    /// The board the render's encodings are for.
    pub(crate) board: &'static super::initdata::Board,
    /// Encoded event-command state for the initial fragment register list.
    pub(crate) fragment_event_control: u64,
    pub(crate) ta: M5RenderStageControls,
    pub(crate) fragment: M5RenderStageControls,
    pub(crate) ta_tile_control: u64,

    pub(crate) ta_dispatch_control: u64,
    pub(crate) fragment_raster_control: u64,

    pub(crate) fragment_tile_flags: u64,

    pub(crate) store_pipeline_2_bind: u64,
    pub(crate) store_pipeline_2: u64,
    pub(crate) partial_store_pipeline_2_bind: u64,
    pub(crate) partial_store_pipeline_2: u64,
    pub(crate) partial_tile_flags: u64,
    pub(crate) aux_fb_flags: u64,
    pub(crate) aux_fb_control: u64,
}

impl PartialEq for M5RenderControls {
    fn eq(&self, other: &Self) -> bool {
        let Self {
            board,
            fragment_event_control,
            ta,
            fragment,
            ta_tile_control,
            ta_dispatch_control,
            fragment_raster_control,
            fragment_tile_flags,
            store_pipeline_2_bind,
            store_pipeline_2,
            partial_store_pipeline_2_bind,
            partial_store_pipeline_2,
            partial_tile_flags,
            aux_fb_flags,
            aux_fb_control,
        } = *self;
        core::ptr::eq(board, other.board)
            && fragment_event_control == other.fragment_event_control
            && ta == other.ta
            && fragment == other.fragment
            && ta_tile_control == other.ta_tile_control
            && ta_dispatch_control == other.ta_dispatch_control
            && fragment_raster_control == other.fragment_raster_control
            && fragment_tile_flags == other.fragment_tile_flags
            && store_pipeline_2_bind == other.store_pipeline_2_bind
            && store_pipeline_2 == other.store_pipeline_2
            && partial_store_pipeline_2_bind == other.partial_store_pipeline_2_bind
            && partial_store_pipeline_2 == other.partial_store_pipeline_2
            && partial_tile_flags == other.partial_tile_flags
            && aux_fb_flags == other.aux_fb_flags
            && aux_fb_control == other.aux_fb_control
    }
}
impl Eq for M5RenderControls {}

struct RegisterWriter<'a> {
    values: &'a mut [RegisterWrite],
    count: usize,
}

impl RegisterWriter<'_> {
    fn push(&mut self, number: u32, value: u64) -> Result {
        let slot = self.values.get_mut(self.count)
            .ok_or(EINVAL)?;
        *slot = RegisterWrite { reg: number, value };
        self.count += 1;
        Ok(())
    }
    fn finish(self) -> Result {
        if self.count != self.values.len() {
            return Err(EINVAL);
        }
        Ok(())
    }
}

fn value(registers: &[RegisterWrite], number: u32) -> Result<u64> {
    registers
        .iter()
        .find(|r| r.reg == number)
        .map(|r| r.value)
        .ok_or(EINVAL)
}

/// The event-command state of the initial fragment register list: 0 when
/// disabled, 3 for kind 1, otherwise 1.
pub(crate) const fn fragment_event_control(enabled: bool, kind: u32) -> u64 {
    if !enabled { 0 } else if kind == 1 { 3 } else { 1 }
}

const fn ptc_control(maximum: u32) -> u64 {
    let maximum = if maximum == 0 { 0x60 } else { maximum };
    ((maximum as u64) << 32) | 0x400020
}

fn tile_state(p: &RenderPass, flags: u64) -> Result<u64> {
    let tiles_x = (p.width as u64 + 31) / 32;
    let tiles_y = (p.height as u64 + 31) / 32;
    if !(1..=1024).contains(&tiles_x) || !(1..=1024).contains(&tiles_y) {
        return Err(EINVAL);
    }

    let geometry_mask = (0xfffff_u64 << 42) | (0xf_u64 << 38) | (1_u64 << 32);
    if flags & geometry_mask != 0 {
        return Err(EINVAL);
    }
    Ok(flags
        | ((tiles_x - 1) << 42)
        | ((tiles_y - 1) << 52)
        | ((utile_config(p) & 0xf000) << 26)
        | if p.layers > 1 { 1_u64 << 32 } else { 0 })
}

fn tile_blocks(pixels: u32) -> u64 {
    let tiles = (pixels as u64 + 31) / 32;
    let first = (((tiles + 3) / 4) + 3) & !3;

    (3 * first) | ((2 * first) << 10) | (first << 20)
}

pub(crate) fn build_ta_registers_into(
    p: &RenderPass,
    controls: &M5RenderControls,
    free_list_slot: u32,
    out: &mut [RegisterWrite; 82],
    common: &[RegisterWrite; 73],
) -> Result {
    let written = build_ta_registers_len_into(p, controls, free_list_slot, out, common)?;
    if written != out.len() {
        return Err(EINVAL);
    }
    Ok(())
}

/// The register layout selects the SCS size, tail and driver section for
/// both stages. Gen1 has a fixed tail and no separate driver register.
fn scs_registers(
    scs: crate::g17::render_resources::StageScratch,
    gen1: bool,
) -> Result<(u64, u64, u64)> {
    if gen1 {
        let scratch = scs.scratch.gen1(scs.auxiliary_allocation)?;
        Ok((scratch.size_word(), scratch.tail_word(), 0))
    } else {
        Ok((
            scs.scratch.size_word(),
            u64::from(scs.auxiliary_allocation),
            scs.scratch.driver_word(),
        ))
    }
}

fn build_ta_registers_len_into(
    p: &RenderPass,
    controls: &M5RenderControls,
    free_list_slot: u32,
    out: &mut [RegisterWrite; 82],
    common: &[RegisterWrite; 73],
) -> Result<usize> {
    if controls.ta_dispatch_control & 1 != 0 {
        return Err(EINVAL);
    }

    tile_state(p, controls.fragment_tile_flags)?;
    let g17p = controls.board.g17p_regs();
    let scs = controls.ta.scs;
    let intersection = scs.intersection.register_words(g17p)?;
    let (size, tail, driver) = scs_registers(scs, g17p)?;
    let expected = if g17p { 76 } else { 82 };
    let mut out = RegisterWriter { values: &mut out[..expected], count: 0 };
    for mut register in common.iter().copied() {
        match register.reg {
            0x0a309 | 0x0a5a1 | 0x0d419 => continue,
            // A fixed word of the M5 TA program; G17P silicon keeps msaa_control from common.
            0x10131 if !g17p => register.value = 0x88,
            0x1c8f8 => {
                out.push(0x0d499, controls.ta.resource_flags)?;
                out.push(0x0d419, controls.ta.resource_control)?;
                out.push(0x0a5a1, ptc_control(controls.ta.ptc_max))?;
                // Above four clusters the tiler's control word takes the topology term, as
                // compute's dispatch control does; the fragment side's must agree with it.
                register.value =
                    super::compute::dispatch_control(controls.board, controls.ta_tile_control);
            }
            0x10171 if !g17p => {
                for (number, source) in [(0x1ca50, 0x101b9), (0x1ca58, 0x10149), (0x1ca60, 0x10141)]
                {
                    out.push(number, value(common, source)?)?;
                }
                out.push(0x1ca70, tile_blocks(p.width))?;
                out.push(0x1ca78, tile_blocks(p.height))?;
                out.push(0x1ca68, value(common, 0x1c081)?)?;
            }
            // M5 encodes 0x1c069/0x1c071 with 10-bit fields; G17P silicon uses 9-bit fields
            // already populated in `common`.
            0x1c069 if !g17p => register.value = tile_blocks(p.width),
            0x1c071 if !g17p => register.value = tile_blocks(p.height),
            0x1c898 => {
                if register.value > 1 {
                    return Err(EINVAL);
                }
                if !g17p {
                    register.value |= controls.ta_dispatch_control;
                }
            }
            0x101c9 => register.value = size,
            0xd471 => register.value = tail,
            0x1a0f1 => register.value = controls.ta.scs.scratch.stack_word(),
            0x1a099 => register.value = intersection[0],
            0x1a0a1 => register.value = intersection[1],
            0x1a069 => register.value = intersection[2],
            0x1a071 => register.value = intersection[3],
            0x1a0c9 => register.value = intersection[4],
            0x1a0d1 => register.value = intersection[5],
            0x10799 => {
                register.value = controls.ta.scs.scratch.window_word()
                    | (register.value & (1 << 25));
                out.push(0x1a149, driver)?;
            },
            0x10209 => {
                out.push(0x0a739, 0)?;
                register.value = controls.ta.work_key;
            }
            0x1c9f0 | 0x14320 => register.value = controls.ta.work_key,
            0x14308 => register.value = free_list_slot as i32 as i64 as u64,
            _ => {}
        }
        out.push(register.reg, register.value)?;
        if register.reg == 0x01740 {
            out.push(0x0a739, 0)?;
        }
    }
    out.finish()?;
    Ok(expected)
}

pub(crate) fn build_fragment_registers_into(
    p: &RenderPass,
    controls: &M5RenderControls,
    free_list_slot: u32,
    out: &mut [RegisterWrite; 90],
    common: &[RegisterWrite; 89],
) -> Result {
    let g17p = controls.board.g17p_regs();
    let scs = controls.fragment.scs;
    let intersection = scs.intersection.register_words(g17p)?;
    let (size, tail, driver) = scs_registers(scs, g17p)?;
    let geometry = tile_state(p, controls.fragment_tile_flags)?;
    let mut out = RegisterWriter { values: out, count: 0 };
    let mut dispatch_writes = 0;
    let mut tile_writes = 0;
    for mut register in common.iter().copied() {
        match register.reg {
            0x0a301 | 0x160a8 | 0x0a5a9 | 0x0d429 => continue,
            0x15109 | 0x15101 if !g17p => continue,
            0x100b1 if !g17p => register.reg = 0x16469,
            0x100d9 if !g17p => register.reg = 0x16471,
            0x100b8 => {
                if !g17p {
                    register.reg = 0x16138;
                }
                register.value = super::compute::dispatch_control(controls.board, register.value);
            }
            0x10791 if g17p && scs.scratch.enabled() => {
                // common was built without SCS. Preserve its raster state.
                register.value = (register.value & !(0x1ff << 16)) | scs.scratch.window_word();
            }
            0x10791 if !g17p => {
                let scratch = controls.fragment.scs.scratch;
                register.value = if scratch.enabled() {
                    (controls.fragment_raster_control | (1 << 24)) & 0x200001000204
                        | (scratch.window_word() & 0xff0000)
                        | (controls.fragment_raster_control & (1 << 25))
                } else { controls.fragment_raster_control };
            },
            0x101c1 => register.value = size,
            0xd469 => register.value = tail,
            0x1a0f9 => register.value = controls.fragment.scs.scratch.stack_word(),
            0x1a0a9 => register.value = intersection[0],
            0x1a0b1 => register.value = intersection[1],
            0x1a079 => register.value = intersection[2],
            0x1a081 => register.value = intersection[3],
            0x1a0d9 => register.value = intersection[4],
            0x1a0e1 => register.value = intersection[5],
            0x15321 => {
                out.push(0x0d491, controls.fragment.resource_flags)?;
                out.push(0x0d429, controls.fragment.resource_control)?;
                out.push(0x0a5a9, ptc_control(controls.fragment.ptc_max))?;
            }
            0x16068 => {
                tile_writes += 1;
                // M5 encodes 0x16068 tile state with <<42/<<52/<<26; G17P silicon uses
                // <<44/<<53/<<28 already populated in `common`.
                if tile_writes == 1 && !g17p {
                    register.value = geometry;
                }
            }
            0x16020 => {
                dispatch_writes += 1;
                if dispatch_writes == 3 {
                    if register.value != 0 {
                        return Err(EINVAL);
                    }
                    continue;
                }
            }
            0x160e0 => out.push(0x1a151, driver)?,
            0x10211 => {
                out.push(0x0a741, controls.fragment_event_control)?;
                register.value = controls.fragment.work_key;
            }
            0x10420 => register.value = controls.fragment.work_key,
            0x14048 => register.value = free_list_slot as i32 as i64 as u64,
            _ => {}
        }
        out.push(register.reg, register.value)?;
        if !g17p && register.reg == 0x15381 {
            out.push(0x153b1, controls.store_pipeline_2_bind)?;
            out.push(0x153b9, controls.store_pipeline_2)?;
        }
        if register.reg == 0x01731 {
            out.push(0x0a741, 0)?;
        }
    }
    if dispatch_writes != 3 || tile_writes != 2 {
        return Err(EINVAL);
    }
    out.finish()
}

#[derive(Copy, Clone, PartialEq, Eq)]
pub(crate) struct FragmentDispatch {
    pub(crate) words: [u64; 2],
}

impl FragmentDispatch {

    pub(crate) fn initial(self, descriptor_flag: u8) -> u64 {
        if descriptor_flag & 1 != 0 { return 0x20; }
        ((self.words[0] >> 27) & 0x1f_ffff_f860)
            | (self.words[1].wrapping_shl(2) & 0x3_ffff_f87c)
            | ((self.words[1] >> 32) << 7)
    }
}

#[derive(Copy, Clone, PartialEq, Eq)]
pub(crate) struct TaExtra {
    pub(crate) gtp1: u64,
    pub(crate) gtp2: u64,
    pub(crate) gtp4: u64,
    pub(crate) gtp5: u64,
    pub(crate) gtp6: u64,
    pub(crate) gtp7: u64,
    pub(crate) segment_control: u64,
    pub(crate) segment_index: u64,
    pub(crate) min_free_tvb_pages: u64,
    pub(crate) scs_bracket: u8,
    pub(crate) matrix_bracket: u8,
    /// The J813's form, as macOS 27.0 writes it there: the program keeps its own 0x1748/0x1740
    /// bracket (every TA program opens with 0x1748 = 1 and closes with 0x1740 = 1) and carries
    /// the common registers unchanged, without the tiler parameter sub-buffer writes.
    pub(crate) j813: bool,
}

pub(crate) struct TaProgram {
    registers: [RegisterWrite; 99],
    length: usize,
}

impl TaProgram {
    pub(crate) const fn empty() -> Self {
        Self { registers: [RegisterWrite {reg: 0, value: 0}; 99], length: 0 }
    }
    pub(crate) fn registers(&self) -> &[RegisterWrite] { &self.registers[..self.length] }
    pub(crate) fn set_lifecycle(&mut self, value: u64) {
        for r in &mut self.registers[..self.length] {
            if matches!(r.reg, 0x1ca10 | 0x14a1 | 0xa349) {
                r.value = value;
            }
        }
    }
    fn push(&mut self, number: u32, value: u64) -> Result {
        let slot = self.registers.get_mut(self.length).ok_or(EINVAL)?;
        *slot = RegisterWrite { reg: number, value };
        self.length += 1;
        Ok(())
    }
}

pub(crate) fn tiling_with_scratch_into(common: &[RegisterWrite], e: TaExtra,
    mesh_storage: u64, out: &mut TaProgram) -> Result {
    out.length = 0;
    if e.scs_bracket & 1 != 0 { out.push(0x17e1, 1)?; }
    if e.matrix_bracket & 1 != 0 { out.push(0x17f1, 1)?; }
    let mut deflake = false;
    for r in common.iter().copied() {
        if r.reg == 0x1748 {
            if e.j813 { out.push(0x1748, 1)?; }
            continue;
        }
        if r.reg == 0x1740 {
            if e.scs_bracket & 1 != 0 { out.push(0x17d9, 1)?; }
            if e.matrix_bracket & 1 != 0 { out.push(0x17e9, 1)?; }
            if e.j813 { out.push(0x1740, 1)?; }
            continue;
        }
        if e.j813 {
            // 0x10141 (copied to 0x1ca60) keeps the one-layer 0x200, as macOS writes it.
            out.push(r.reg, r.value)?;
            // A task-stage kick needs its mesh rendering buffer on these boards too.
            if r.reg == 0x10799 && mesh_storage != 0 {
                out.push(0x1ca48, mesh_storage)?;
            }
            continue;
        }
        out.push(r.reg, r.value)?;
        let register = r.reg;
        match register {
            // In a mesh-object TA program the mesh rendering buffer register
            // follows the scratch-window register.
            0x10799 if mesh_storage != 0 => out.push(0x1ca48, mesh_storage)?,
            0x1c9c8 => { out.push(0x1c041, e.gtp1)?; out.push(0x1c9d0, e.gtp1)?; }
            0x1c880 if !deflake => {
                deflake = true;
                for (n,v) in [(0x1c948,e.gtp4),(0x1c888,e.gtp5),
                    (0x1c890,e.segment_control),(0x1c918,e.segment_index)] { out.push(n,v)?; }
            }
            0x1c9d8 => {
                for (n,v) in [(0x1c089,e.gtp2),(0x1c9e0,e.gtp2),
                    (0x16c41,e.gtp6 & !0x7f),(0x1ca40,e.gtp6 & !0x7f),
                    (0x1c9a8,e.min_free_tvb_pages),(0x1c920,e.gtp7 & !0x3f)] { out.push(n,v)?; }
            }
            _ => {}
        }
    }
    if !e.j813 && out.length != 92 + usize::from(e.scs_bracket & 1) * 2
        + usize::from(e.matrix_bracket & 1) * 2 + usize::from(mesh_storage != 0) {
        return Err(EINVAL);
    }
    Ok(())
}

pub(crate) fn fragment_main_with_scratch_into(p: &RenderPass, common: &[RegisterWrite],
    dispatch: FragmentDispatch, descriptor_flag: u8, scs: bool, out: &mut [RegisterWrite]) -> Result {
    fragment_main_forms_into(p, common, dispatch, descriptor_flag, scs, false, out)
}

/// As [`fragment_main_with_scratch_into`]; with `j813`, the J813's macOS 27.0 form, which writes no
/// 0x160a8 before either tile write.
pub(crate) fn fragment_main_forms_into(p: &RenderPass, common: &[RegisterWrite],
    dispatch: FragmentDispatch, descriptor_flag: u8, scs: bool, j813: bool,
    out: &mut [RegisterWrite]) -> Result {
    fragment_main_silicon_into(p, common, dispatch, descriptor_flag, scs, j813, false, out)
}

fn fragment_main_silicon_into(p: &RenderPass, common: &[RegisterWrite],
    dispatch: FragmentDispatch, descriptor_flag: u8, scs: bool, j813: bool, g17p: bool,
    out: &mut [RegisterWrite]) -> Result {

    let mut n = 0;
    let mut tile = 0;
    for mut r in common.iter().copied() {

        if r.reg == 0x10051 && !g17p {
            r.value = isp_sample_control(p);
        }
        if r.reg == 0x16068 {
            if tile == 2 { return Err(EINVAL); }
            if !j813 {
                out[n] = RegisterWrite { reg: 0x160a8,
                    value: if tile == 0 { dispatch.initial(descriptor_flag) } else { 0x20 } };
                n += 1;
            }
            tile += 1;
        }
        let slot = out.get_mut(n).ok_or(EINVAL)?;
        *slot = r;
        n += 1;
        // The SCS controls bracket the fragment main list after entry and exit.
        if scs && matches!(r.reg, 0x1739 | 0x1731) {
            *out.get_mut(n).ok_or(EINVAL)? = RegisterWrite {
                reg: if r.reg == 0x1739 { 0x17e1 } else { 0x17d9 }, value: 1 };
            n += 1;
        }
    }
    if n != out.len() || tile != 2 { return Err(EINVAL); }
    Ok(())
}

/// ISP sample allocation, in the M5 register's units.
pub(crate) fn isp_sample_control(p: &RenderPass) -> u64 {
    let samples = 1u32 << p.samples_log2;
    if samples <= 1 { return 0; }
    let sample_bytes = (u32::from(p.sample_size).max(8) + 7) & !7;
    let groups = sample_bytes.div_ceil(32);
    let units = (u32::from(p.utile_width) >> 3) * (u32::from(p.utile_height) >> 2) * groups;
    let value = match samples { 2 => units.max(8) >> 3, 4 => units >> 1, 8 => units, _ => 0 };
    let value = if samples == 2 && p.utile_width == 16 && p.utile_height == 16 { value } else { value >> 1 };
    u64::from(value & 0x1f) << 16
}

fn partial<const N: usize>(common: &[RegisterWrite], insert_after: u32,
    c: &M5RenderControls, load: bool, out: &mut [RegisterWrite; N]) -> Result<usize> {
    let g17p = c.board.g17p_regs();
    let expected = if g17p { N - 2 } else { N };
    let mut w = RegisterWriter { values: &mut out[..expected], count: 0 };
    for r in common.iter().copied() {
        if r.reg == 0x15359 { continue; }
        w.push(r.reg, r.value | if r.reg == 0x10039 { c.partial_tile_flags } else { 0 })?;
        if !g17p && r.reg == insert_after {
            w.push(0x153b1, if load { c.store_pipeline_2_bind } else { c.partial_store_pipeline_2_bind })?;
            w.push(0x153b9, if load { c.store_pipeline_2 } else { c.partial_store_pipeline_2 })?;
        }
    }
    w.finish()?;
    Ok(expected)
}

/// Caller-owned assembly scratch. All resource addresses come from RenderArgs.
pub(crate) struct Workspace {
    common: RegisterPrograms,
    base: [RegisterWrite; 90],
    pub(crate) ta: TaProgram,
    pub(crate) fragment: [RegisterWrite; 94],
    pub(crate) fragment_count: usize,
    pub(crate) store: [RegisterWrite; 17],
    pub(crate) store_count: usize,
    pub(crate) resume: [RegisterWrite; 24],
    pub(crate) resume_count: usize,
    pub(crate) load: [RegisterWrite; 12],
    pub(crate) load_count: usize,
    // Assemble in normal cached memory. Firmware command mappings on M5
    // are write-combined and must not be used for header read/modify/write.
    pub(crate) encoded_ta: [u8; super::render::M5_TA_COMMAND_BYTES],
    pub(crate) encoded_fragment: [u8; super::render::M5_3D_COMMAND_BYTES],
}
// SAFETY: Every field consists only of integer storage.
unsafe impl Zeroable for Workspace {}
impl Workspace {
    #[inline(never)]
    pub(crate) fn write(&mut self, args: &RenderArgs<'_>, controls: &M5RenderControls,
        extra: TaExtra, dispatch: FragmentDispatch, inputs: &M5RenderCommandInputs) -> Result {
        self.common.write_m5(args)?;
        let r = args.resources;
        let p = args.pass;
        // The two sub-buffers sit at the context store's offsets from its base.
        let base = r.deflake_va.checked_sub(0x10_0000_0000).ok_or(EINVAL)?;
        let store = ContextStore::selected(controls.board);
        let (state_offset, aux_offset) = (store.stream as u64, store.auxiliary as u64);
        let mut vdm_seen = false;
        for reg in &mut self.common.ta {
            let register = reg.reg;
            reg.value = match register {
                0x1c880 if vdm_seen => base.checked_add(state_offset).ok_or(EINVAL)?,
                0x10111 | 0x1c9b0 => base.checked_add(state_offset).ok_or(EINVAL)?,
                0x10119 | 0x1c9b8 => base.checked_add(aux_offset).ok_or(EINVAL)?,
                0x1c079 | 0x1c9d8 if p.layers == 1 => r.heapmeta_va.checked_sub(0x10_0000_0000).ok_or(EINVAL)?,
                _ => reg.value,
            };
            if reg.reg == 0x1c880 { vdm_seen = true; }
        }
        for reg in &mut self.common.fragment {
            let register = reg.reg;
            reg.value = match register {
                0x16060 if p.layers == 1 => r.heapmeta_va,
                0x15021 => controls.aux_fb_flags,
                0x15049 => controls.aux_fb_control,
                // Main tile-control bits 17..19 carry the empty-tile and
                // depth/stencil attachment action flags. The ordinary M5
                // profile has one stored colour attachment. An unstored ZLS
                // aspect or a pass that skips empty
                // tiles needs its corresponding action bit. Partial phases
                // clear these bits independently and retain their own policy.
                0x10039 => {
                    let skip_empty = !p.process_empty_tiles;
                    reg.value
                        | (u64::from(skip_empty && inputs.fragment.empty_tile_flags[3] & 1 == 0) << 17)
                        | (u64::from(p.depth.va != 0
                            && (p.zls_control & (1 << 15) != 0 || p.zls_control & (1 << 19) == 0)) << 18)
                        | (u64::from(p.stencil.va != 0
                            && (p.zls_control & (1 << 14) != 0 || p.zls_control & (1 << 18) == 0)) << 19)
                }
                _ => reg.value,
            };
        }
        let mut c = *controls;
        c.ta.work_key = super::super::work_key(r.context_id, args.ta.state_word);
        c.fragment.work_key = super::super::work_key(r.context_id, args.fragment.state_word);
        let ta: &mut [RegisterWrite; 82] = (&mut self.base[..82]).try_into().map_err(|_| EINVAL)?;
        let ta_len = build_ta_registers_len_into(p, &c, r.free_list_slot, ta, &self.common.ta)?;
        let mut extra = extra;
        extra.scs_bracket |= u8::from(c.ta.scs.scratch.enabled());
        extra.j813 = c.board.j813_forms();
        tiling_with_scratch_into(&self.base[..ta_len], extra, r.mesh_storage, &mut self.ta)?;
        self.ta.set_lifecycle((u64::from(inputs.ta.predecessor_id) << 32) | u64::from(inputs.ta.completion.key as u32));
        c.fragment_tile_flags = (c.fragment_tile_flags & !0x7ffff) | 0x36011
            | (u64::from(inputs.fragment.empty_tile_flags[3] & 1) << 18);
        let j813 = c.board.j813_forms();
        let g17p = c.board.g17p_regs();
        if j813 {
            // macOS 27.0's J813 fragment program writes 0xa741 = 0 at entry.
            c.fragment_event_control = 0;
        }
        build_fragment_registers_into(p, &c, r.free_list_slot, &mut self.base, &self.common.fragment)?;
        self.fragment_count = if j813 { 90 } else { 92 } + usize::from(c.fragment.scs.scratch.enabled()) * 2;
        fragment_main_silicon_into(p, &self.base, dispatch, inputs.fragment.empty_tile_flags[3],
            c.fragment.scs.scratch.enabled(), j813, g17p, &mut self.fragment[..self.fragment_count])?;
        for reg in &mut self.fragment[..self.fragment_count] {
            if matches!(reg.reg, 0x160e0 | 0x1499 | 0xa341) {
                reg.value = (u64::from(inputs.fragment.predecessor_id) << 32) | u64::from(inputs.fragment.completion.key as u32);
            }
        }
        if inputs.fragment.short_partial_programs & 1 == 0 {
            self.store_count = partial(&self.common.store, 0x15381, &c, false, &mut self.store)?;
            // The ordinary SPM store takes its own empty-tile flag, independent
            // of main empty-tile processing and of the SPM load's flag. Stored
            // ZLS surfaces still force empty-tile processing in the store.
            for register in &mut self.store[..self.store_count] {
                if register.reg == 0x10039 {
                    let empty = inputs.fragment.empty_tile_flags[1] & 1 != 0
                        || p.depth.va != 0 || p.stencil.va != 0;
                    register.value = (register.value & !(1 << 16))
                        | (u64::from(empty) << 16);
                }
            }
            self.resume_count = partial(&self.common.resume, 0x15381, &c, false, &mut self.resume)?;
            // The load phase uses the primary normal store binding.
            // Normal EOT values are in the main array, before any adaptation.
            c.store_pipeline_2_bind = self.common.fragment[2].value << 32;
            c.store_pipeline_2 = self.common.fragment[3].value;
            self.load_count = partial(&self.common.load, 0x15309, &c, true, &mut self.load)?;
            // The SPM load phase takes its empty-tile policy from its own flag,
            // which the fragment command also carries. It differs from the main
            // and partial-store policy for multisample resolve passes.
            for register in &mut self.load[..self.load_count] {
                if register.reg == 0x10039 {
                    register.value = (register.value & !(1 << 16))
                        | (u64::from(inputs.fragment.empty_tile_flags[2] & 1) << 16);
                }
            }
        } else {
            self.store_count = 0;
            self.resume_count = 0;
            self.load_count = 0;
        }
        Ok(())
    }
}

/// Populate command-side copies from the same pass that produces the registers.
/// Queue identity, completion sequencing and resource budgets remain caller-owned.
pub(crate) fn apply_pass(args: &RenderArgs<'_>, c: &M5RenderControls,
    i: &mut M5RenderCommandInputs) -> Result {
    let p=args.pass;let r=args.resources;
    if p.width==0 || p.width>32768 || p.height==0 || p.height>32768
        || p.layers==0 || p.layers>2048 || r.context_id==0 || r.context_id>63 || p.samples_log2>3
        || !matches!((p.utile_width,p.utile_height),(32,32)|(32,16)|(16,16)) { return Err(EINVAL); }
    let usc=|v:u32|p.usc_base.checked_add(u64::from(v&!7)).ok_or(EINVAL);
    let spec=|v:u64|if p.rsrc_spec_hi {v}else{v&u64::from(u32::MAX)};
    // Check every address before changing command inputs.
    let bg=usc(p.bg.offset)?;let pbg=usc(p.partial_bg.offset)?;
    let eot=usc(p.eot_offset)?;let peot=usc(p.partial_eot_offset)?;
    let deflake=r.deflake_va.checked_sub(0x10_0000_0000)
        .and_then(|offset|offset.checked_add(ContextStore::selected(c.board).stream as u64)).ok_or(EINVAL)?;
    i.context_id=u32::from(r.context_id);
    i.ta.tpc_va=r.tpc_va;i.ta.tpc_size=r.tpc_size;i.ta.deflake_state_va=deflake;
    // With the G17D forms the tiler asks the host for parameter-buffer blocks when the buffer
    // runs out (a growth request, served by the shared growth worker) instead of rendering
    // partially. J714 keeps 0.
    i.ta.pb_growth_request = u8::from(c.board.g17d_forms());
    let f=&mut i.fragment;
    f.empty_tile_flags[0]=u8::from(p.process_empty_tiles);
    // The fragment command's pass flag: 1 in every ordinary render pass with the G17D forms. It
    // follows the render context, not the attachments, sample count, layers or tile size. J714
    // keeps 0.
    f.fragment_pass_flag = u8::from(c.board.g17d_forms());
    // The admitted ordinary single-sample profile has one stored colour
    // attachment. Its clear-intent flag follows empty-tile intent; a LOAD
    // pass uses zero here, while partial-store ZLS addresses can
    // independently force empty tiles in the register program.
    if p.samples_log2 == 0 {
        f.empty_tile_flags[1] = u8::from(p.process_empty_tiles);
        f.empty_tile_flags[2] = 0;
    } else {
        // Multisample stored-colour CLEAR and LOAD passes both process empty
        // tiles in the SPM load. Only CLEAR sets the store flag; the BG
        // resource specification publishes that intent in bit 6. An empty
        // seed pass has no BG or empty-tile intent.
        f.empty_tile_flags[1] = u8::from(p.process_empty_tiles && p.bg.rsrc_spec & (1 << 6) != 0);
        f.empty_tile_flags[2] = u8::from(p.process_empty_tiles);
    }
    f.depth_bias_va=p.depth_bias_va;f.scissor_va=p.scissor_va;f.occlusion_query_va=p.occlusion_query_va;
    f.binding_pairs[18]=[spec(p.bg.rsrc_spec),bg];
    f.binding_pairs[21]=[spec(p.partial_bg.rsrc_spec),pbg];f.binding_pairs[22][0]=p.zls_control;
    f.depth_dimensions=p.depth_dimensions;f.depth_va=p.depth.va;f.depth_va_pair=[p.depth.va;2];
    f.stencil_va=p.stencil.va;f.stencil_va_pair=[p.stencil.va;2];
    f.depth_stride=p.depth.stride;f.stencil_stride=p.stencil.stride;
    f.depth_compression_va=p.depth.compression_va;f.depth_compression_stride=p.depth.compression_stride;
    f.stencil_compression_va=p.stencil.compression_va;f.stencil_compression_stride=p.stencil.compression_stride;
    let sample_control = if c.board.g17p_regs() {
        (u64::from(p.sample_size)
            * u64::from(p.utile_width)
            * u64::from(p.utile_height)
            * (1u64 << p.samples_log2))
            .div_ceil(2048)
    } else {
        isp_sample_control(p)
    };
    f.sample_aux_flags=[sample_control,c.aux_fb_flags];
    f.size_aux_control=[u64::from(p.width)|(u64::from(p.height)<<32),c.aux_fb_control];
    f.eot_program=[spec(p.eot_rsrc_spec)<<32,eot];
    f.partial_eot_program=[spec(p.partial_eot_rsrc_spec)<<32,peot];
    f.zs_clear_values=u64::from(p.depth_clear)|(u64::from(p.stencil_clear|0x300)<<32);
    f.tilemap_va=r.tilemap_va;f.msaa_control=p.msaa_control;f.sample_count=1u32<<p.samples_log2;
    let tx=p.width.div_ceil(32);let ty=p.height.div_ceil(32);
    let mx=tx.div_ceil(4).next_multiple_of(4);let my=ty.div_ceil(4).next_multiple_of(4);
    f.utile_grid=((mx*(32/u32::from(p.utile_width)))<<16)|(my*(32/u32::from(p.utile_height)));
    f.merge_bounds[1]=u64::from(p.merge_upper_x)|(u64::from(p.merge_upper_y)<<32);
    f.tile_count=tx*ty;
    // The fragment command copies userspace's imageblock allocation (the
    // sample size), not a tile count: 8 for one RGBA8 target at any size,
    // 16/32/64 for two/four/eight RGBA8 targets and 16 for RGBA32F.
    f.sample_size=u32::from(p.sample_size);
    Ok(())
}
