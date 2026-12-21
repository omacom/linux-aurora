// SPDX-License-Identifier: GPL-2.0-only

//! Wire-exact firmware command encoders for SKSM (HAL200/HAL300) and
//! Classic 27.2 (M3/M4) compute and render (TA + Fragment) submissions.

use crate::abi::{put_u16, put_u32, put_u64};
use core::sync::atomic::{AtomicU32, Ordering};
use kernel::error::{
    code::{EINVAL, ENOSPC},
    Result,
};
use kernel::uapi;

pub(crate) const COMPACT_USER_BASE: u64 = 0x10_0000_0000;

#[inline]
const fn compact_va(va: u64) -> u64 {
    if va >= COMPACT_USER_BASE {
        va - COMPACT_USER_BASE
    } else {
        va
    }
}

struct RegWriter<'a> {
    buf: &'a mut [u8],
    base: usize,
    count: u32,
}

impl<'a> RegWriter<'a> {
    fn new(buf: &'a mut [u8], base: usize) -> Self {
        Self {
            buf,
            base,
            count: 0,
        }
    }

    #[inline]
    fn push(&mut self, reg: u32, val: u64) {
        let off = self.base + (self.count as usize) * 12;
        put_u32(self.buf, off, reg);
        put_u64(self.buf, off + 4, val);
        self.count += 1;
    }

    #[inline]
    fn finish_hal200(self, desc_low_va: u64) {
        put_u64(self.buf, self.base + 0x700, desc_low_va + self.base as u64);
        put_u32(self.buf, self.base + 0x708, ((self.count * 12) << 16) | self.count);
    }

    #[inline]
    fn finish_m5(self, desc_low_va: u64) -> u32 {
        put_u64(self.buf, self.base + 0x700, desc_low_va + self.base as u64);
        put_u32(self.buf, self.base + 0x708, self.count);
        self.count
    }
}

macro_rules! wr {
    ($b:expr; $($k:ident $o:expr => $v:expr),* $(,)?) => {{
        $(wr!(@o $b, $k, $o, $v);)*
    }};
    (@o $b:expr, b, $o:expr, $v:expr) => { $b[$o] = $v; };
    (@o $b:expr, w, $o:expr, $v:expr) => { put_u16($b, $o, $v); };
    (@o $b:expr, d, $o:expr, $v:expr) => { put_u32($b, $o, $v); };
    (@o $b:expr, q, $o:expr, $v:expr) => { put_u64($b, $o, $v); };
}

macro_rules! regs {
    ($rw:expr; $($r:expr => $v:expr),* $(,)?) => {{
        $($rw.push($r, $v);)*
    }};
}

#[derive(Default)]
pub(crate) struct ComputeEncodeParams {
    pub(crate) desc_low_va: u64,
    pub(crate) desc_fw_va: u64,
    pub(crate) seq_fw_va: u64,
    pub(crate) qinfo_fw_va: u64,
    pub(crate) notifier_fw_va: u64,
    pub(crate) fw_stamp_va: u64,
    pub(crate) stats_fw_va: u64,
    pub(crate) descriptor_fw_va: u64,
    pub(crate) counter_fw_va: u64,
    pub(crate) its_fw_va: u64,
    pub(crate) aux_fw_va: u64,
    pub(crate) aux_gva: u64,
    pub(crate) context_store_gva: u64,
    pub(crate) pool_state_gva: u64,
    pub(crate) page_list_gva: u64,
    pub(crate) cdm_base_va: u64,
    pub(crate) cdm_end_va: u64,
    pub(crate) sampler_heap_va: u64,
    pub(crate) sampler_count: u32,
    pub(crate) usc_exec_base: u64,
    pub(crate) preempt_va: u64,
    pub(crate) stamp_va: u64,
    pub(crate) ts_start_va: u64,
    pub(crate) ts_end_va: u64,
    pub(crate) context_id: u32,
    pub(crate) stamp_val: u32,
    pub(crate) event_slot: u32,
    pub(crate) uma_slot: u32,
    pub(crate) compute_index: u32,
    pub(crate) binding_generation: u8,
    pub(crate) is_g15s: bool,
    /// Optional Classic layout parameters (preempt tail, context-store offsets, PTC/DUPM words).
    /// When `None`, defaults to `CLASSIC_LAYOUT_G15S` if `is_g15s` else `CLASSIC_LAYOUT_G16G`.
    pub(crate) classic: Option<&'static crate::chip::ClassicLayout>,
    pub(crate) ray: crate::rt::ComputeRay,
}

const CLASSIC_RAY_QUERY_FIRST: (u32, u64) = (0x017e1, 1);
const CLASSIC_RAY_QUERY_LAST: (u32, u64) = (0x017d9, 1);
const CLASSIC_START_COMPUTE_SCS: usize = 0x40;

pub(crate) fn encode_classic_sched_ctx(dst: &mut [u8]) {
    dst[..0x38].fill(0);
    wr!(dst; b 0x00 => 0xff, b 0x01 => 0xff, b 0x05 => 0x01, b 0x26 => 0x02, b 0x33 => 0xff);
}

pub(crate) fn encode_classic_notifier(dst: &mut [u8], threshold_va: u64, context: u32) {
    dst[..0x118].fill(0);
    wr!(dst; q 0x00 => threshold_va, d 0x10 => 0x50, d 0x24 => context);
    dst[0xa8..0xb0].fill(0xff);
    put_u32(dst, 0x114, 1);
}

pub(crate) fn encode_classic_qinfo(
    dst: &mut [u8], is_g15s: bool, qstate_va: u64, ring_va: u64, job_list_va: u64, qinfo_va: u64,
    sched_ctx_va: u64,
) {
    dst[..0x24c0].fill(0);
    let header: u64 = if is_g15s { 0x88 } else { 0x80 };
    wr!(dst;
        q 0x00 => qstate_va, q 0x08 => ring_va, q 0x10 => job_list_va,
        q 0x18 => qinfo_va + header, d 0x2c => u32::MAX, d 0x30 => 2, d 0x34 => 2,
        q 0x38 => 0xffff_0000_0000_0000, d 0x44 => 2, d 0x48 => u32::MAX, q 0x78 => sched_ctx_va,
    );
    if is_g15s {
        put_u64(dst, 0x80, 4);
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_classic_pb_manager(
    dst: &mut [u8], is_g15s: bool, param_id: u32, pages_fw: u64, pages_gpu: u64, blocks_fw: u64,
    ring_fw: u64, count_fw: u64, heap_blocks: u32,
) {
    dst[..0xc0].fill(0);
    let blocks = heap_blocks.clamp(1, 2048);
    let pages = blocks * 4;
    let s = if is_g15s { 0 } else { 4 };
    if is_g15s {
        put_u32(dst, 0x08, param_id);
    } else {
        wr!(dst; d 0x0c => param_id, d 0x10 => param_id);
    }
    wr!(dst;
        q 0x1c + s => pages_fw, q 0x24 + s => pages_gpu, d 0x2c + s => 0x8000,
        d 0x30 + s => pages, d 0x34 + s => 4096, d 0x38 + s => blocks,
        q 0x40 + s => blocks_fw, q 0x48 + s => ring_fw, d 0x50 + s => pages - 1,
        d 0x54 + s => 0x20000, q 0x60 + s => count_fw, d 0x78 + s => pages, d 0x7c + s => pages,
    );
}

pub(crate) fn encode_classic_initbm(
    dst: &mut [u8], ctx: u32, param_id: u32, pb_mgr: u64, target: u32,
) {
    dst[..0x20].fill(0);
    wr!(dst; d 0x00 => 6, d 0x04 => ctx, d 0x08 => param_id, q 0x14 => pb_mgr, d 0x1c => target);
}

pub(crate) fn encode_classic_barrier(
    dst: &mut [u8], stamp_va: u64, wait: u32, event: u32, own: u32, hold: bool,
) {
    dst[..0x40].fill(0);
    wr!(dst;
        d 0x00 => 4, q 0x04 => stamp_va, q 0x0c => stamp_va, d 0x14 => wait, d 0x20 => event,
        d 0x24 => own, d 0x3c => u32::from(hold),
    );
}

pub(crate) const SKSM_ITEM_RING_ENTRIES: u32 = 0x500;
pub(crate) const SKSM_COMPUTE_QOS_CLASS: u8 = 0x08;
pub(crate) const SKSM_G17P_COMPUTE_BLOCKS: usize = 21;

const SKSM_COMP_PRED_ID: u32 = 0x0100_01d7;
const SKSM_COMP_CURR_ID: u32 = 0x0200_01dc;
const SKSM_COMP_OBJ_IDS: u64 = ((SKSM_COMP_PRED_ID as u64) << 32) | (SKSM_COMP_CURR_ID as u64);

pub(crate) struct SksmComputeArgs {
    pub(crate) desc_low_va: u64,
    pub(crate) preempt_gva: u64,
    pub(crate) operand_gva: u64,
    pub(crate) usage_gva: u64,
    pub(crate) usage_fw_va: u64,
    pub(crate) cdm_base_va: u64,
    pub(crate) cdm_end_va: u64,
    pub(crate) sampler_heap_va: u64,
    pub(crate) sampler_count: u32,
    pub(crate) usc_exec_base: u64,
    pub(crate) work_state_va: u64,
    pub(crate) work_state_word: u32,
    pub(crate) free_list_slot: u32,
    pub(crate) free_list_control_va: u64,
    pub(crate) stamp_va: u64,
    pub(crate) aux_stamp_va: u64,
    pub(crate) status_va: [u64; 2],
    pub(crate) ts_start_va: u64,
    pub(crate) ts_end_va: u64,
    pub(crate) qid: u32,
    pub(crate) channel_index: u32,
    pub(crate) context_id: u32,
    pub(crate) context_generation: u8,
    pub(crate) kick_ts: u64,
    pub(crate) kick_count: u32,
    pub(crate) parent_pipelined: bool,
    pub(crate) stamp_val: u32,
    pub(crate) num_clusters: u32,
    pub(crate) matrix_ops: bool,
    pub(crate) resource_control: u64,
    pub(crate) resource_policy: u64,
    pub(crate) g17d: bool,
    pub(crate) j813: bool,
    pub(crate) g17p_regs: bool,
    pub(crate) ray: crate::rt::ComputeRay,
}

pub(crate) fn encode_sksm_compute_g17p(d: &mut [u8], a: &SksmComputeArgs) {
    encode_sksm_compute_hal200::<false>(d, a);
}

pub(crate) fn encode_sksm_compute_v25f84(d: &mut [u8], a: &SksmComputeArgs) {
    encode_sksm_compute_hal200::<true>(d, a);
}

#[inline]
fn sampler_max(count: u32) -> u32 {
    if count == 0 {
        0
    } else {
        count.saturating_add(1)
    }
}

#[inline]
fn compute_checkpoint<const V25F84: bool>(scs: bool) -> u16 {
    (if V25F84 { 34 } else { 39 }) + u16::from(scs)
}

#[inline(always)]
fn encode_sksm_compute_hal200<const V25F84: bool>(d: &mut [u8], a: &SksmComputeArgs) {
    d[..0x1000].fill(0);
    let key = (u64::from(a.context_id) << 8) | u64::from(a.work_state_word & 0x3f);
    let pre = a.preempt_gva;
    let op = a.operand_gva;
    let scratch = a.ray.gen1;
    let ift = a.ray.tables.gen1_words();
    let first = compute_checkpoint::<V25F84>(scratch.enabled());
    let (first_end, second, second_end, control, usage) = if V25F84 {
        if a.num_clusters >= 4 {
            (0x3c000, 0x3c405, 0x78400, 0x78800, 0x7a800)
        } else {
            (0x1e000, 0x1e405, 0x3c400, 0x3c800, 0x3d800)
        }
    } else {
        (0x9000, 0x9405, 0x12400, 0x12800, 0x13000)
    };

    wr!(d;
        d 0x000 => 3, d 0x00c => a.context_id, q 0x010 => a.work_state_va, w 0x018 => first,
        w 0x01a => first + 1, w 0x01c => first + 1, w 0x01e => first + 2,
    );

    {
        let mut rw = RegWriter::new(d, 0x040);
        if scratch.enabled() {
            rw.push(0x017d9, 1);
        }
        regs!(rw;
            0x1a510 => pre, 0x1a420 => a.cdm_base_va, 0x1a4d0 => pre + 0x1480,
            0x1a4d8 => pre + 0x1488, 0x1a4e0 => pre + 0x1490, 0x1a4e8 => pre + 0x1498,
        );
        if !V25F84 {
            regs!(rw; 0x10071 => a.usc_exec_base, 0x11841 => 0, 0x11849 => 0, 0x11f81 => 0);
        }
        regs!(rw;
            0x1a440 => 0x1_5402_4201, 0x1a458 => 0x10c0_8860, 0x101d9 => 0x1c, 0x1a089 => ift[0],
            0x1a091 => ift[1], 0x1a059 => ift[2], 0x1a061 => ift[3], 0x1a0b9 => ift[4],
            0x1a0c1 => ift[5], 0x101d1 => scratch.size_word(),
            0x0d479 => if a.ray.auxiliary == 0 {
                scratch.tail_word(crate::rt::G17P_TAIL)
            } else {
                u64::from(a.ray.auxiliary)
            },
            0x1a0e9 => scratch.stack_word(),
        );
        if !V25F84 {
            rw.push(0x1a141, 0);
        }
        regs!(rw;
            0x107a1 => scratch.window_word(),
            0x0a599 => ptc_control(if V25F84 { 0x132 } else { 0x60 }),
            0x0d411 => 0x0002_0000_0001, 0x1a540 => SKSM_COMP_OBJ_IDS,
            0x014a9 => SKSM_COMP_OBJ_IDS, 0x0a351 => SKSM_COMP_OBJ_IDS, 0x10201 => key,
            0x10428 => key, 0x14028 => u64::from(a.free_list_slot), 0x14070 => a.usage_gva | 1,
            0x10229 => op + control, 0x140a8 => op + usage, 0x10099 => op + second,
            0x10091 => op + second_end, 0x0a5c1 => op + 0x0005, 0x0a5c9 => op + first_end,
            0x1a440 => 0x1_5402_4209, 0x0a599 => 0x0060_0040_0020,
        );
        rw.finish_hal200(a.desc_low_va);
    }

    {
        let mut rw = RegWriter::new(d, 0x760);
        regs!(rw;
            0x10099 => op + 0x0005, 0x10091 => op + first_end, 0x0a5c1 => op + second,
            0x0a5c9 => op + second_end,
        );
        rw.finish_hal200(a.desc_low_va);
    }

    wr!(d;
        q 0xed8 => pre, q 0xee0 => a.cdm_end_va, q 0xf08 => 0x1_5402_4201,
        d 0xf20 => SKSM_COMP_PRED_ID, d 0xf28 => u32::MAX, q 0xf2c => a.sampler_heap_va,
        d 0xf34 => a.sampler_count, d 0xf38 => sampler_max(a.sampler_count),
        q 0xf40 => a.stamp_va, q 0xf48 => a.aux_stamp_va, d 0xf50 => a.stamp_val,
        d 0xf54 => a.qid, q 0xf60 => a.kick_ts, q 0xf68 => u64::from(SKSM_COMP_CURR_ID),
        d 0xf70 => a.kick_count, q 0xf7c => a.status_va[0], q 0xf84 => a.status_va[1],
        q 0xf8c => a.ts_start_va, q 0xf94 => a.ts_end_va, w 0xfb0 => 0x1a,
        q 0xfb2 => a.free_list_control_va,
    );
    if V25F84 {
        wr!(d; d 0xfba => 0x6c00_0001, b 0xfbe => 0x06, b 0xfc5 => 0x5f, b 0xfc6 => 0x04);
    } else {
        wr!(d; d 0xfba => 0xe0a0_0001, b 0xfc5 => 0x9f);
    }
    wr!(d; q 0xfcb => a.usage_fw_va, b 0xfd3 => a.context_generation);
}

pub(crate) const G17P_MCACHE_OFFSET: usize = 0x040 + 0x600;
pub(crate) const G17P_MCACHE_MAX_RANGES: usize = 16;

pub(crate) fn write_sksm_compute_mcache_g17p(
    desc: &mut [u8],
    context_id: u32,
    ranges: &[(u64, u64)],
) -> Option<u8> {
    if ranges.is_empty() || ranges.len() > G17P_MCACHE_MAX_RANGES || context_id > 63 {
        return None;
    }
    let mut written = 0usize;
    for &(va, end) in ranges {
        if end <= va {
            return None;
        }
        let start_line = va / 0x80;
        let end_line = end.div_ceil(0x80);
        if end_line >= (1u64 << 41) || end_line - start_line > u64::from(u32::MAX) {
            return None;
        }
        let start_word = start_line | (u64::from(context_id) << 41) | (0x118u64 << 47);
        let end_word = end_line | (1u64 << 41) | (1u64 << 43);
        let off = G17P_MCACHE_OFFSET + written * 0x10;
        wr!(desc; q off => start_word, q off + 8 => end_word);
        written += 1;
    }
    u8::try_from(written).ok()
}

pub(crate) fn set_sksm_kick_entry_mcache(dst: &mut [u8], mcache_va: u64, count: u8) {
    if count == 0 || usize::from(count) > G17P_MCACHE_MAX_RANGES || (mcache_va & 0x1f) != 0 {
        return;
    }
    let header = u64::from_le_bytes([
        dst[0], dst[1], dst[2], dst[3], dst[4], dst[5], dst[6], dst[7],
    ]);
    wr!(dst;
        q 0x000 => header | (1u64 << 58),
        q 0x008 => ((mcache_va >> 5) << 6) | (u64::from(count - 1) << 54),
    );
}

pub(crate) fn encode_sksm_compute_m5(d: &mut [u8], a: &SksmComputeArgs) {
    d[..0x1000].fill(0);
    let key = (u64::from(a.context_id) << 8) | u64::from(a.work_state_word & 0x3f);
    let pre = a.preempt_gva;
    let op = a.operand_gva;
    let operand = crate::chip::m5_operand_for(a.num_clusters, a.g17p_regs);
    let region: u64 = operand.bank;
    let aux_off: u64 = operand.tail;
    let dispatch: u64 = if a.j813 {
        0x14c0_8a60
    } else if a.num_clusters > 4 {
        0x10c0_88fc
    } else {
        0x10c0_8860
    };

    let m5_ordinal = a.kick_count.wrapping_add(1);
    let pred_id = if a.kick_count == 0 { 1u32 } else { a.kick_count };
    let curr_id = if m5_ordinal == 0 { 1u32 } else { m5_ordinal };
    let (obj_ids, pred_id, curr_id, submit_seq, ordinal, preempt_state, aux_control) =
        if a.g17d || a.g17p_regs {
            (
                0x0000_0001_0000_0001u64,
                1,
                1,
                0,
                a.kick_count,
                0x1480u64,
                0,
            )
        } else if a.j813 {
            /* Stock `J813_TUPLE` + 1-based submit_sequence + 0-based completion_ordinal. */
            (
                0x0000_0001_0000_0001u64,
                1,
                1,
                u64::from(a.kick_count) + 1,
                a.kick_count,
                0x1480u64,
                0,
            )
        } else {
            (
                (u64::from(pred_id) << 32) | u64::from(curr_id),
                pred_id,
                curr_id,
                u64::from(m5_ordinal),
                m5_ordinal,
                0x1b80,
                u64::from(a.parent_pipelined),
            )
        };

    let scratch = a.ray.gen2;
    let scs = scratch.enabled();
    let ift = a.ray.tables.m5_words();
    wr!(d;
        d 0x000 => 3, q 0x004 => submit_seq, d 0x00c => a.context_id, q 0x010 => a.work_state_va,
    );
    if a.g17p_regs {
        let scs_add = u16::from(scs);
        wr!(d;
            w 0x018 => 34 + scs_add, w 0x01a => 35 + scs_add, w 0x01c => 35 + scs_add,
            w 0x01e => 36 + scs_add,
        );
    } else {
        let ckpt_add: u16 = 2 * u16::from(a.matrix_ops) + 2 * u16::from(scs);
        wr!(d;
            w 0x018 => 37 + ckpt_add, w 0x01a => 39 + ckpt_add, w 0x01c => 39 + ckpt_add,
            w 0x01e => 40 + ckpt_add,
        );
    }

    if a.g17p_regs {
        let mut rw = RegWriter::new(d, 0x040);
        if scs {
            rw.push(0x17d9, 1);
        }
        let aux_word = if a.ray.auxiliary != 0 {
            u64::from(a.ray.auxiliary)
        } else if scs {
            8
        } else {
            0
        };
        regs!(rw;
            0x1a510 => pre, 0x1a420 => a.cdm_base_va, 0x1a4d0 => pre + preempt_state,
            0x1a4d8 => pre + preempt_state + 8, 0x1a4e0 => pre + preempt_state + 16,
            0x1a4e8 => pre + preempt_state + 24, 0x1a440 => 0x1_5402_4201, 0x1a458 => dispatch,
            0x101d9 => 0x1c, 0x1a089 => ift[0], 0x1a091 => ift[1], 0x1a059 => ift[2],
            0x1a061 => ift[3], 0x1a0b9 => ift[4], 0x1a0c1 => ift[5],
            0x101d1 => scratch.size_word(), 0x0d479 => aux_word,
            0x1a0e9 => scratch.stack_word(), 0x107a1 => scratch.window_word(),
            0x0a599 => a.resource_policy, 0x0d411 => 0x0002_0000_0001, 0x1a540 => obj_ids,
            0x014a9 => obj_ids, 0x0a351 => obj_ids, 0x10201 => key, 0x10428 => key,
            0x14028 => u64::from(a.free_list_slot), 0x14070 => a.usage_gva | 1,
            0x10229 => op + region * 2 + 0x800, 0x140a8 => op + aux_off,
            0x10099 => op + region + 0x405, 0x10091 => op + region * 2 + 0x400,
            0x0a5c1 => op + 5, 0x0a5c9 => op + region, 0x1a440 => 0x1_5402_4209,
            0x0a599 => 0x0060_0040_0020,
        );
        let _ = rw.finish_m5(a.desc_low_va);
    } else {
        let mut rw = RegWriter::new(d, 0x040);
        if scs {
            rw.push(0x17e1, 1);
        }
        if a.matrix_ops {
            rw.push(0x17f1, 1);
        }
        regs!(rw;
            0x1a510 => pre, 0x1a420 => a.cdm_base_va, 0x1a4d0 => pre + preempt_state,
            0x1a4d8 => pre + preempt_state + 8, 0x1a4e0 => pre + preempt_state + 16,
            0x1a4e8 => pre + preempt_state + 24, 0x1a440 => 0x1_5402_4201,
            0x0d4a1 => a.resource_control, 0x0d411 => 0x0002_0000_0001,
            0x0a599 => a.resource_policy, 0x1a458 => dispatch, 0x101d9 => 0x1c, 0x1a089 => ift[0],
            0x1a091 => ift[1], 0x1a059 => ift[2], 0x1a061 => ift[3], 0x1a0b9 => ift[4],
            0x1a0c1 => ift[5], 0x101d1 => scratch.size_word(),
            0x0d479 => u64::from(a.ray.auxiliary), 0x1a0e9 => scratch.stack_word(),
            0x1a141 => scratch.driver_word(),
            0x107a1 => scratch.window_word() | (u64::from(a.matrix_ops) << 25),
            0x1a540 => obj_ids, 0x014a9 => obj_ids, 0x0a351 => obj_ids, 0x0a731 => aux_control,
            0x10201 => key, 0x10428 => key, 0x14028 => u64::from(a.free_list_slot),
            0x14070 => a.usage_gva | 1, 0x10229 => op + region * 2 + 0x800,
            0x140a8 => op + aux_off,
        );
        if scs {
            rw.push(0x17d9, 1);
        }
        if a.matrix_ops {
            rw.push(0x17e9, 1);
        }
        regs!(rw;
            0x10099 => op + region + 0x405, 0x10091 => op + region * 2 + 0x400, 0x0a5c1 => op + 5,
            0x0a5c9 => op + region, 0x0a731 => 0, 0x1a440 => 0x1_5402_4209,
            0x0a599 => 0x0060_0040_0020,
        );
        let _ = rw.finish_m5(a.desc_low_va);
    }

    {
        let mut rw = RegWriter::new(d, 0x760);
        regs!(rw;
            0x10099 => op + 5, 0x10091 => op + region, 0x0a5c1 => op + region + 0x405,
            0x0a5c9 => op + region * 2 + 0x400,
        );
        let _ = rw.finish_m5(a.desc_low_va);
    }

    wr!(d;
        q 0xed8 => pre, q 0xee0 => a.cdm_end_va, q 0xf08 => 0x1_5402_4201, d 0xf20 => pred_id,
        d 0xf28 => u32::MAX, q 0xf40 => a.stamp_va, q 0xf48 => a.aux_stamp_va,
        d 0xf50 => a.stamp_val, d 0xf54 => a.qid, d 0xf58 => a.channel_index,
        q 0xf60 => a.kick_ts, q 0xf68 => u64::from(curr_id), d 0xf70 => ordinal,
        q 0xf7c => a.status_va[0], q 0xf84 => a.status_va[1], q 0xf8c => a.ts_start_va,
        q 0xf94 => a.ts_end_va,
    );

    let tail = if a.j813 { 0xfb2usize } else { 0xfacusize };
    wr!(d;
        q tail => a.free_list_control_va, b tail + 0x08 => u8::from(a.free_list_control_va != 0),
        q tail + 0x19 => a.usage_fw_va,
        q tail + 0x21 => if a.j813 { 0x0400_0000_0000_0002 } else { 1 },
    );
    if a.j813 {
        const J813_EVENT_META: [u8; 16] =
            [0, 0, 0x55, 0x01, 0, 0, 0, 0, 0, 0, 0x85, 0, 0, 0, 0, 0];
        d[tail + 0x09..tail + 0x19].copy_from_slice(&J813_EVENT_META);
    }
}

#[cfg(CONFIG_KUNIT = "y")]
#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_sksm_kick_entry(
    dst: &mut [u8], qid: u32, prio: u8, ts: u64, parent_ts: u64, parent_pipelined: bool,
    extra_deps: &[(u32, u64, u64)], desc_fw_va: u64, desc_low_va: u64, queue_va: u64,
    qos_slot: u32, context_id: u32, is_m5: bool, g17d: bool, matrix_ops: bool, scs: bool,
) {
    encode_sksm_kick_entry_for(
        dst, qid, prio, ts, parent_ts, parent_pipelined, extra_deps, desc_fw_va, desc_low_va,
        queue_va, qos_slot, context_id, is_m5, g17d, false, false, matrix_ops, scs,
    );
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_sksm_kick_entry_for(
    dst: &mut [u8], qid: u32, prio: u8, ts: u64, parent_ts: u64, parent_pipelined: bool,
    extra_deps: &[(u32, u64, u64)], desc_fw_va: u64, desc_low_va: u64, queue_va: u64,
    qos_slot: u32, context_id: u32, is_m5: bool, g17d: bool, j813: bool, g17p_regs: bool,
    matrix_ops: bool, scs: bool,
) {
    encode_sksm_compute_kick::<false>(
        dst, qid, prio, ts, parent_ts, parent_pipelined, extra_deps, desc_fw_va, desc_low_va,
        queue_va, qos_slot, context_id, is_m5, g17d, j813, g17p_regs, matrix_ops, scs,
    );
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_sksm_kick_entry_v25f84(
    dst: &mut [u8], qid: u32, prio: u8, ts: u64, parent_ts: u64, extra_deps: &[(u32, u64, u64)],
    desc_fw_va: u64, desc_low_va: u64, queue_va: u64, qos_slot: u32, context_id: u32, scs: bool,
) {
    encode_sksm_compute_kick::<true>(
        dst, qid, prio, ts, parent_ts, false, extra_deps, desc_fw_va, desc_low_va, queue_va,
        qos_slot, context_id, false, false, false, false, false, scs,
    );
}

#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn encode_sksm_compute_kick<const V25F84: bool>(
    dst: &mut [u8], qid: u32, prio: u8, ts: u64, parent_ts: u64, parent_pipelined: bool,
    extra_deps: &[(u32, u64, u64)], desc_fw_va: u64, desc_low_va: u64, queue_va: u64,
    qos_slot: u32, context_id: u32, is_m5: bool, g17d: bool, j813: bool, g17p_regs: bool,
    matrix_ops: bool, scs: bool,
) {
    dst[..0x200].fill(0);
    let mut header = (ts << 2) | (u64::from(qid) << 42) | ((u64::from(prio)) << 59);
    if scs {
        header |= 1u64 << 61;
    }
    if is_m5 && matrix_ops {
        header |= 1u64 << 63;
    }
    wr!(dst; q 0x000 => header, q 0x010 => desc_fw_va, q 0x018 => queue_va);

    let mut dep_count: u32 = 0;
    let mut dep_types: u64 = 0;
    for &(dep_qid, dep_ts, m5_class) in extra_deps.iter().take(30) {
        put_u64(dst, 0x028 + (dep_count as usize) * 8, dep_ts | (u64::from(dep_qid) << 40));
        if is_m5 {
            dep_types |= (m5_class & 3) << (dep_count * 2);
        }
        dep_count += 1;
    }
    put_u64(dst, 0x028 + (dep_count as usize) * 8, parent_ts | (u64::from(qid) << 40));
    if is_m5 {
        let ptype: u64 = if parent_pipelined && !g17d && !j813 { 2 } else { 1 };
        dep_types |= ptype << (dep_count * 2);
    }
    dep_count += 1;

    let dep_mask = (1u64 << dep_count) - 1;
    let dep_ctrl = dep_mask
        | (u64::from(qos_slot) << 32)
        | (u64::from(SKSM_COMPUTE_QOS_CLASS) << 40)
        | (0xffffu64 << 48);
    put_u64(dst, 0x020, dep_ctrl);

    if is_m5 {
        if j813 {
            /* J813 compute waits on event 64 + context_id (word 1 at 0x130, no gate). */
            put_u64(dst, 0x130, 1u64 << (context_id & 63));
        } else {
            put_u64(dst, 0x138, 1u64 << (context_id & 63));
            if g17d {
                put_u64(dst, 0x140, 1u64 << 62);
            }
        }
    } else {
        put_u64(dst, 0x138, 4);
    }

    let ckpt0: u64 = if is_m5 && g17p_regs {
        34 + u64::from(scs)
    } else if is_m5 {
        37 + 2 * u64::from(scs) + 2 * u64::from(matrix_ops)
    } else {
        u64::from(compute_checkpoint::<V25F84>(scs))
    };
    let r0 = ((desc_low_va + 0x040) >> 5) | (ckpt0 << 43);
    let r1 = ((desc_low_va + 0x760) >> 5) | (4u64 << 43);
    wr!(dst; q 0x150 => r0, q 0x158 => r1, q 0x178 => 0x003f_ffff_ffff_ffff);
    if is_m5 {
        put_u64(dst, 0x180, dep_types);
    }
}

#[inline]
pub(crate) const fn sksm_pointer_prod_off(is_v26b123: bool) -> usize {
    if is_v26b123 {
        0x50
    } else {
        0x40
    }
}

pub(crate) fn encode_sksm_pointer_block(dst: &mut [u8]) {
    encode_sksm_pointer_block_v25g83(dst);
    put_u32(dst, 0x50, u32::MAX);
}

pub(crate) fn encode_sksm_pointer_block_v25g83(dst: &mut [u8]) {
    dst[..0x80].fill(0);
    put_u32(dst, 0x60, SKSM_ITEM_RING_ENTRIES);
}

pub(crate) fn encode_sksm_init_buffer_manager(
    dst: &mut [u8], context_id: u32, pb_slot: u32, pb_va: u64, stamp_val: u32,
) {
    dst[..0x18].fill(0);
    wr!(dst;
        d 0x00 => 5, d 0x04 => context_id, d 0x08 => pb_slot, q 0x0c => pb_va,
        d 0x14 => stamp_val,
    );
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) struct SksmPolicy {
    pub(crate) prio: u8,
    pub(crate) policy: u16,
    pub(crate) qos_class: u8,
    pub(crate) qos_share: u32,
}

impl SksmPolicy {
    pub(crate) fn of(priority: u32, is_m5: bool) -> Result<Self> {
        let prio = match priority {
            uapi::drm_aurora_queue_priority_DRM_AURORA_PRIORITY_LOW => 3,
            uapi::drm_aurora_queue_priority_DRM_AURORA_PRIORITY_MEDIUM => 2,
            uapi::drm_aurora_queue_priority_DRM_AURORA_PRIORITY_HIGH => 1,
            _ => return Err(EINVAL),
        };
        Ok(if is_m5 {
            let (policy, qos_class) = if prio == 2 { (2, 4) } else { (0, 20) };
            Self {
                prio,
                policy,
                qos_class,
                qos_share: 8192,
            }
        } else {
            Self {
                prio,
                policy: 2,
                qos_class: 0x0f,
                qos_share: 0x2000,
            }
        })
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_sksm_queue_record(
    dst: &mut [u8], is_m5: bool, pointers_va: u64, items_va: u64, job_list_va: u64,
    scheduler_va: u64, policy: &SksmPolicy, owner_pid: u32,
) {
    let len = if is_m5 { 0x80 } else { 0xc0 };
    dst[..len].fill(0);
    wr!(dst; q 0x00 => pointers_va, q 0x08 => items_va, d 0x24 => u32::MAX);
    put_sksm_queue_record_policy(dst, is_m5, policy);
    if is_m5 {
        put_u32(dst, 0x40, u32::MAX);
    } else {
        wr!(dst; w 0x36 => u16::MAX, d 0x44 => u32::MAX);
    }
    put_sksm_queue_record_context(dst, is_m5, job_list_va, scheduler_va);
    put_sksm_queue_record_owner(dst, is_m5, owner_pid);
}

pub(crate) fn put_sksm_queue_record_context(
    dst: &mut [u8], is_m5: bool, job_list_va: u64, scheduler_va: u64,
) {
    wr!(dst; q 0x10 => job_list_va, q if is_m5 { 0x70 } else { 0x9c } => scheduler_va);
}

pub(crate) fn put_sksm_queue_record_new_owner(
    dst: &mut [u8], is_m5: bool, job_list_va: u64, scheduler_va: u64,
) {
    put_sksm_queue_record_context(dst, is_m5, job_list_va, scheduler_va);
    if !is_m5 {
        put_u32(dst, 0x38, 0);
    }
}

pub(crate) fn put_sksm_queue_record_owner(dst: &mut [u8], is_m5: bool, owner_pid: u32) {
    put_u32(dst, if is_m5 { 0x44 } else { 0x48 }, owner_pid);
}

pub(crate) fn put_sksm_queue_record_policy(dst: &mut [u8], is_m5: bool, policy: &SksmPolicy) {
    let mut held = [0u8; 4];
    held.copy_from_slice(&dst[0x28..0x2c]);
    let class_changed = u32::from_le_bytes(held) != u32::from(policy.prio);
    wr!(dst; d 0x28 => u32::from(policy.prio), d 0x2c => u32::from(policy.prio));
    if is_m5 {
        let (words, sentinel): ([u8; 6], u16) = match (policy.prio, policy.policy) {
            (1, 0) => ([0, 0, 0, 0, 0xff, 0xff], u16::MAX),
            (2, 2) => ([0; 6], u16::MAX),
            _ => ([0; 6], 0),
        };
        dst[0x30..0x36].copy_from_slice(&words);
        wr!(dst; w 0x36 => sentinel, d 0x38 => 0, d 0x3c => u32::from(policy.policy));
        if class_changed {
            put_u32(dst, 0x40, u32::MAX);
        }
    } else {
        put_u32(dst, 0x40, u32::from(policy.policy));
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_sksm_queue_config(
    dst: &mut [u8], kick_ring_va: u64, kick_ring_fw_va: u64, qid: u32, install: bool, prio: u8,
    dm: u16, policy: u16, context_id: u32, fl_va: u64, fl_gen: u64, fl_slot: u32,
    scheduler_va: u64, qos_slot: u32, qos_update: bool, owner_pid: u32, pb_va: u64, pb_token: u64,
    pb_slot: u32, fragment_qid: u32, comp_seed: Option<u64>, context_update: bool,
) {
    dst[..0xc0].fill(0);
    wr!(dst;
        d 0x00 => 0x0f, q 0x08 => kick_ring_va, q 0x10 => kick_ring_fw_va, w 0x18 => qid as u16,
        w 0x1a => u16::from(install), w 0x1e => u16::from(prio), w 0x22 => dm,
    );
    if let Some(seed) = comp_seed {
        wr!(dst; d 0x26 => 1, q 0x2a => seed);
    }
    wr!(dst;
        w 0x32 => context_id as u16, q 0x36 => fl_va, q 0x3e => fl_gen, d 0x46 => fl_slot,
        q 0x4a => scheduler_va, d 0x52 => u32::from(qos_update), w 0x56 => qos_slot as u16,
        d 0x5a => owner_pid, w 0x5e => policy, w 0x62 => u16::from(context_update), w 0x66 => 1,
        q 0x6e => pb_va, q 0x76 => pb_token, d 0x7e => pb_slot, d 0x82 => fragment_qid,
    );
}

pub(crate) fn encode_sksm_kick_announce(dst: &mut [u8], qid: u32, prio: u8, dm: u32, ts: u64) {
    dst[..0x40].fill(0);
    wr!(dst;
        d 0x00 => 0x0e, w 0x04 => qid as u16, w 0x06 => 1, b 0x08 => prio, q 0x09 => ts,
        d 0x11 => dm,
    );
}

pub(crate) fn encode_sksm_kick_predecessor(dst: &mut [u8], qid: u32, ts: u64) {
    dst[..0x40].fill(0);
    wr!(dst; d 0x00 => 0x10, w 0x04 => qid as u16, q 0x06 => ts, d 0x0e => 0xfe);
}

pub(crate) fn encode_sksm_queue_context_item(
    dst: &mut [u8], desc_fw_va: u64, queue_va: u64, qid: u32,
) {
    dst[..0x200].fill(0);
    wr!(dst;
        q 0x000 => 0x1000_1000_0000_0004, q 0x010 => desc_fw_va, q 0x018 => queue_va,
        q 0x020 => 0xffff_0801_0000_0001, q 0x028 => u64::from(qid) << 40, q 0x138 => 4,
        q 0x150 => 0x0001_1003_8001_a002, q 0x158 => 0x0000_2003_8001_a03b,
        q 0x178 => 0x003f_ffff_ffff_ffff,
    );
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_sksm_freelist_g17p(
    ctrl: &mut [u8], state: &mut [u8], slot: u32, page_list_va: u64, run_list_va: u64,
    state_va: u64, blocks: u32, is_render: bool,
) {
    ctrl[..0x80].fill(0);
    let pages = blocks * 0x100;
    wr!(ctrl;
        q 0x00 => if is_render { state_va } else { 2 }, d 0x08 => slot, d 0x10 => 2,
        q 0x14 => page_list_va, d 0x1c => 0x4_0000, d 0x24 => pages, d 0x2c => pages,
        q 0x30 => run_list_va, d 0x40 => 4, d 0x48 => blocks * 8, q 0x4c => state_va,
    );
    if !is_render {
        put_u32(ctrl, 0x5c, 1);
    }
    put_u32(ctrl, 0x60, if is_render { 3 } else { 2 });

    state[..0x40].fill(0);
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_sksm_freelist_m5(
    ctrl: &mut [u8], slot: u32, dir_va: u64, freelist_va: u64, submitted_va: u64, blocks: u32,
    dir_entries: u32, block_bytes: usize, _freelist_bytes: usize, is_render: bool,
) {
    ctrl[..0x100].fill(0);
    let pages = blocks * ((block_bytes >> 12) as u32);
    wr!(ctrl;
        d 0x00 => 1, d 0x08 => slot, d 0x0c => 2, d 0x10 => 2, q 0x14 => dir_va,
        d 0x1c => dir_entries, d 0x24 => pages, d 0x2c => pages, q 0x30 => freelist_va,
        d 0x38 => blocks, d 0x3c => blocks, d 0x40 => (block_bytes >> 12) as u32,
        q 0x50 => freelist_va, d 0x60 => 0, d 0x68 => blocks, q 0x6c => submitted_va,
    );
    if is_render {
        wr!(ctrl; d 0x7c => 0, d 0x80 => 4);
    } else {
        wr!(ctrl; d 0x7c => 1, d 0x80 => 1);
    }
}

/// J813 / Common 26B123 G17P-form pool control (stock `g17/fw/m5/pool.rs:372` `encode_j813_state`):
/// 0x68-byte control with run cursor +0x48 (`blocks * 8`), submitted ptr +0x4c, completed +0x54.
#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_sksm_freelist_j813(
    ctrl: &mut [u8], slot: u32, dir_va: u64, freelist_va: u64, submitted_va: u64, blocks: u32,
    dir_entries: u32, block_bytes: usize, is_render: bool,
) {
    ctrl[..0x100].fill(0);
    let pages = blocks * ((block_bytes >> 12) as u32);
    let compute = !is_render;
    wr!(ctrl;
        d 0x00 => if compute { 3 } else { 1 }, d 0x08 => slot, d 0x10 => 1, q 0x14 => dir_va,
        d 0x1c => dir_entries, d 0x24 => pages, d 0x2c => pages, q 0x30 => freelist_va,
        d 0x48 => blocks * 8, q 0x4c => submitted_va, d 0x5c => u32::from(compute),
        d 0x60 => if compute { 1 } else { 2 },
    );
}

/// Encode a G17P-silicon `PagePoolDescriptor` row (`g17p_regs`) for Common 26B123.
pub(crate) fn encode_sksm_page_pool_g17p_m5(
    row: &mut [u8], dir_va: u64, blocks: usize, dir_entries: u32, block_bytes: usize,
) {
    let pages = (blocks as u64) * ((block_bytes as u64) >> 12);
    row[..0x40].fill(0);
    wr!(row;
        q 0x00 => (u64::from(dir_entries) << 41) | (dir_va >> 7),
        q 0x08 => pages << 33, q 0x10 => pages,
    );
}

pub(crate) fn encode_sksm_page_pool_m5(
    row: &mut [u8], dir_va: u64, freelist_va: u64, blocks: usize, dir_entries: u32,
    block_bytes: usize,
) {
    let pages = (blocks as u64) * ((block_bytes as u64) >> 12);
    row[..0x40].fill(0);
    wr!(row;
        q 0x00 => dir_va >> 7, q 0x08 => pages << 32,
        q 0x10 => pages | (u64::from(dir_entries) << 32),
        q 0x20 => (freelist_va >> 6) | (((block_bytes as u64) >> 12) << 44),
        q 0x28 => blocks as u64, q 0x38 => blocks as u64,
    );
}

pub(crate) fn encode_classic_compute(
    w: &mut [u8],
    seq_out: Option<&mut [u8]>,
    p: &ComputeEncodeParams,
) {
    let need_fallback = p.notifier_fw_va == 0 || p.descriptor_fw_va == 0;
    let work_len = w.len().min(if need_fallback { 0x1000 } else { 0xc00 });
    w[..work_len].fill(0);

    let cl = p.classic.unwrap_or(if p.is_g15s {
        &crate::chip::CLASSIC_LAYOUT_G15S
    } else {
        &crate::chip::CLASSIC_LAYOUT_G16G
    });
    let preempt_tail: u64 = cl.compute_preempt_tail;
    let pool_words: [u64; 2] = cl.compute_pool_words;
    let ctx_offs: [u64; 4] = cl.compute_ctx_offs;

    let notifier_fw = if p.notifier_fw_va != 0 { p.notifier_fw_va } else { p.desc_fw_va + 0xc00 };
    let seq_fw = if p.seq_fw_va != 0 { p.seq_fw_va } else { p.desc_fw_va + 0x900 };
    let descriptor_fw = if p.descriptor_fw_va != 0 {
        p.descriptor_fw_va
    } else {
        p.desc_fw_va + 0xe00
    };
    let fw_stamp_va = if p.fw_stamp_va != 0 { p.fw_stamp_va } else { p.stamp_va };
    let its_fw = if p.its_fw_va != 0 { p.its_fw_va } else { p.desc_fw_va + 0x834 };
    let cmd_id = (u64::from(p.compute_index) << 32) | 1;

    wr!(w; d 0x000 => 3, d 0x00c => p.context_id, q 0x010 => notifier_fw);

    let scs = p.ray.scratch();
    let [i0, i1, i2, i3, i4, i5] = p.ray.tables.gen1_words();
    let n = {
        let mut rw = RegWriter::new(w, 0x020);
        if scs {
            rw.push(CLASSIC_RAY_QUERY_FIRST.0, CLASSIC_RAY_QUERY_FIRST.1);
        }
        regs!(rw;
            0x1a510 => p.preempt_va, 0x1a420 => p.cdm_base_va,
            0x1a4d0 => p.preempt_va + preempt_tail, 0x1a4d8 => p.preempt_va + preempt_tail + 0x08,
            0x1a4e0 => p.preempt_va + preempt_tail + 0x10,
            0x1a4e8 => p.preempt_va + preempt_tail + 0x18, 0x1a440 => 0x1_5402_4201,
            0x1a458 => 0x10c0_8860,
        );
        if p.is_g15s {
            rw.push(0x12091, 0x1c);
        }
        regs!(rw;
            0x101d9 => 0x1c, 0x1a089 => i0, 0x1a091 => i1, 0x1a059 => i2, 0x1a061 => i3,
            0x1a0b9 => i4, 0x1a0c1 => i5, 0x101d1 => p.ray.gen1.size_word(),
            0x0d479 => p.ray.gen1.tail_word(crate::rt::CLASSIC_TAIL),
            0x1a0e9 => p.ray.gen1.stack_word(), 0x107a1 => p.ray.gen1.window_word(),
            0x0a599 => cl.compute_uma_ptc, 0x0d411 => cl.compute_dupm, 0x1a540 => 1, 0x014a9 => 1,
            0x0a351 => 1,
        );
        if !p.is_g15s && p.usc_exec_base != 0 && (p.usc_exec_base & 0xffff_ffff) == 0 {
            rw.push(0x10071, p.usc_exec_base);
        }
        if scs {
            rw.push(CLASSIC_RAY_QUERY_LAST.0, CLASSIC_RAY_QUERY_LAST.1);
        }
        rw.count
    };

    wr!(w;
        q 0x720 => p.desc_low_va + 0x020, w 0x728 => n as u16, w 0x72a => (n * 12) as u16,
        q 0x760 => seq_fw, d 0x768 => 0x300, q 0x798 => p.preempt_va,
        q 0x7a0 => p.cdm_end_va.saturating_sub(4), q 0x7c8 => 0x1_5402_4201, d 0x7e8 => u32::MAX,
        q 0x7ec => p.sampler_heap_va, d 0x7f4 => p.sampler_count,
        d 0x7f8 => if p.sampler_count == 0 {0} else {p.sampler_count.saturating_add(1)},
    );

    wr!(w;
        q 0x800 => p.stamp_va, q 0x808 => fw_stamp_va, d 0x810 => p.stamp_val,
        d 0x814 => p.event_slot, d 0x81c => 1, q 0x820 => cmd_id, q 0x834 => its_fw,
        q 0x83c => its_fw + 8, q 0x844 => p.ts_start_va, q 0x84c => p.ts_end_va,
        q 0x86a => descriptor_fw, b 0x872 => 1, q 0x873 => pool_words[0],
        q 0x87b => pool_words[1], q 0x883 => p.aux_fw_va,
        q 0x88b => u64::from(p.binding_generation),
    );

    let mut seq = [0u8; 0x300];
    put_u32(&mut seq, 0x000, 0x0b);
    put_u64(&mut seq, 0x014, p.desc_fw_va + 0x020);
    put_u64(&mut seq, 0x01c, p.stats_fw_va);
    put_u64(&mut seq, 0x024, p.qinfo_fw_va);
    put_u32(&mut seq, 0x02c, p.context_id);
    put_u32(&mut seq, 0x030, 1);
    put_u32(&mut seq, 0x038, p.compute_index);
    put_u32(&mut seq, CLASSIC_START_COMPUTE_SCS, u32::from(scs));
    put_u64(&mut seq, 0x044, p.desc_fw_va + 0x76c);
    put_u32(&mut seq, 0x050, 1);
    put_u64(&mut seq, 0x160, descriptor_fw);
    put_u64(&mut seq, 0x178, p.aux_gva);
    put_u64(&mut seq, 0x188, p.context_store_gva + ctx_offs[0]);
    put_u64(&mut seq, 0x190, p.context_store_gva + ctx_offs[1]);
    put_u64(&mut seq, 0x198, p.context_store_gva + ctx_offs[2]);
    put_u64(&mut seq, 0x1a0, p.context_store_gva + ctx_offs[3]);
    put_u64(&mut seq, 0x1a8, p.desc_fw_va + 0x8b3);
    put_u32(&mut seq, 0x1b8, p.event_slot);

    let ts_req = p.ts_start_va != 0 || p.ts_end_va != 0;
    put_u32(&mut seq, 0x1bc, 0x8000_0003);
    put_u64(&mut seq, 0x1bc + 0x04, p.desc_fw_va + 0x82c);
    put_u64(&mut seq, 0x1bc + 0x0c, p.desc_fw_va + 0x834);
    put_u64(&mut seq, 0x1bc + 0x14, p.desc_fw_va + 0x834);
    put_u64(&mut seq, 0x1bc + 0x1c, p.qinfo_fw_va);
    put_u64(&mut seq, 0x1bc + 0x24, if ts_req { p.desc_fw_va + 0x844 } else { 0 });
    put_u64(&mut seq, 0x1bc + 0x2c, p.desc_fw_va + 0x8a3);
    put_u64(&mut seq, 0x1bc + 0x34, p.desc_fw_va + 0x7dc);
    put_u64(&mut seq, 0x1bc + 0x44, 1);

    put_u32(&mut seq, 0x208, 1);

    put_u32(&mut seq, 0x20c, 0x03);
    put_u64(&mut seq, 0x20c + 0x04, p.desc_fw_va + 0x82c);
    put_u64(&mut seq, 0x20c + 0x0c, p.desc_fw_va + 0x834);
    put_u64(&mut seq, 0x20c + 0x14, p.desc_fw_va + 0x83c);
    put_u64(&mut seq, 0x20c + 0x1c, p.qinfo_fw_va);
    put_u64(&mut seq, 0x20c + 0x24, if ts_req { p.desc_fw_va + 0x844 } else { 0 });
    put_u64(&mut seq, 0x20c + 0x2c, p.desc_fw_va + 0x8a3);
    put_u64(&mut seq, 0x20c + 0x34, p.desc_fw_va + 0x7dc);
    put_u64(&mut seq, 0x20c + 0x44, 1);

    put_u32(&mut seq, 0x258, 0x0c);
    put_u64(&mut seq, 0x258 + 0x04, p.stats_fw_va);
    put_u64(&mut seq, 0x258 + 0x0c, p.qinfo_fw_va);
    put_u32(&mut seq, 0x258 + 0x14, p.context_id);
    put_u64(&mut seq, 0x258 + 0x18, p.desc_fw_va + 0x76c);
    put_u32(&mut seq, 0x258 + 0x24, 1);
    put_u64(&mut seq, 0x258 + 0x2c, fw_stamp_va);
    put_u32(&mut seq, 0x258 + 0x34, p.stamp_val);
    put_u64(&mut seq, 0x258 + 0x5c, seq_fw + 0x160);
    put_u32(&mut seq, 0x258 + 0x64, 0u32.wrapping_sub(0x258));
    put_u64(&mut seq, 0x258 + 0x69, p.desc_fw_va + 0x8b3);
    put_u64(&mut seq, 0x258 + 0x71, p.desc_fw_va + 0x893);

    put_u32(&mut seq, 0x2d4, 0x4000_0002);

    w[0x900..0xc00].copy_from_slice(&seq);
    if let Some(dst) = seq_out {
        if dst.len() >= 0x300 {
            dst[..0x300].copy_from_slice(&seq);
        }
    }

    if need_fallback && w.len() >= 0xf08 {
        encode_classic_notifier(&mut w[0xc00..0xd18], p.desc_fw_va + 0xf00, p.context_id);
        wr!(w;
            q 0xe00 => p.desc_fw_va, d 0xe08 => p.uma_slot.max(1), d 0xe10 => 2,
            q 0xe14 => p.pool_state_gva, d 0xe1c => 16384, d 0xe24 => 8192, d 0xe2c => 8192,
            q 0xe30 => p.page_list_gva, d 0xe40 => 4, d 0xe48 => 128, q 0xe4c => p.counter_fw_va,
            d 0xe5c => 1, d 0xe84 => 1, d 0xe94 => 2, d 0xee0 => u32::MAX, d 0xee4 => u32::MAX,
            q 0xf00 => 1,
        );
    }
}

#[inline]
pub(crate) fn isp_bgobjvals(pkt: &uapi::drm_aurora_pkt_render) -> u32 {
    let v = pkt.isp_bgobjvals;
    if (v & 0xffff_ff00) != 0 {
        v
    } else {
        0x300 | (v & 0xff)
    }
}

#[derive(Copy, Clone, Default)]
pub(crate) struct ClassicRenderRefs {
    pub(crate) ta_notifier: u64,
    pub(crate) fs_notifier: u64,
    pub(crate) qinfo: [u64; 2],
    pub(crate) user_stamp: [u64; 2],
    pub(crate) fw_stamp: [u64; 2],
    pub(crate) uma_mgr: u64,
    pub(crate) uma_aux: [u64; 2],
    pub(crate) uma_gpu: u64,
    pub(crate) pb_mgr: u64,
    pub(crate) pb_init_blocks: u32,
    pub(crate) parameter_id: u32,
    pub(crate) activity: [u64; 2],
    pub(crate) counter: [u64; 2],
    pub(crate) uma_submitted: u64,
    pub(crate) uuid: u32,
    pub(crate) usc_base: u64,
    pub(crate) event: [u32; 2],
    pub(crate) binding_generation: u8,
}

#[derive(Copy, Clone, Default)]
pub(crate) struct ClassicPassRefs {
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
    pub(crate) heap_gva: u64,
    pub(crate) scene_user_gva: u64,
    pub(crate) scene_list_gva: u64,
    pub(crate) scratch_fw: u64,
    pub(crate) pre_gva: [u64; 3],
    pub(crate) aux_gva: u64,
}

#[derive(Copy, Clone, Default)]
pub(crate) struct ClassicGeometry {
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
    pub(crate) x_blocks: u64,
    pub(crate) y_blocks: u64,
    pub(crate) tilemap_bytes: u64,
    pub(crate) tpc_bytes: u64,
    pub(crate) layer_metadata: u64,
    pub(crate) native_tiles: u64,
    pub(crate) tx: u32,
    pub(crate) ty: u32,
    pub(crate) bx: u32,
    pub(crate) by: u32,
    pub(crate) sx: u32,
    pub(crate) sy: u32,
    pub(crate) e: u64,
}

#[inline]
const fn align_up(n: u64, a: u64) -> u64 {
    n.wrapping_add(a - 1) & !(a - 1)
}

impl ClassicGeometry {
    pub(crate) fn new(
        r: &uapi::drm_aurora_pkt_render, heap_gva: u64, num_clusters: u32, gpu_gen: u32,
    ) -> Self {
        let w = r.width_px.max(1);
        let h = r.height_px.max(1);
        let l = u32::from(r.layers).max(1);
        let samples = u32::from(r.samples);
        let log2s = samples.ilog2();
        let uw = if r.utile_width_px == 16 { 16u32 } else { 32u32 };
        let uh = if r.utile_height_px == 16 { 16u32 } else { 32u32 };
        let sample_sz = u32::from(r.sample_size_bytes);
        let empty = (r.render_flags
            & uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_PROCESS_EMPTY_TILES)
            != 0;
        let few =
            (r.render_flags & uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_FEW_PRIMITIVES) != 0;
        let dbias_int =
            (r.render_flags & uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_DBIAS_IS_INT) != 0;

        let tx = u64::from(w).div_ceil(32) as u32;
        let ty = u64::from(h).div_ceil(32) as u32;
        let bx = align_up(u64::from(tx).div_ceil(4), 4) as u32;
        let by = align_up(u64::from(ty).div_ceil(4), 4) as u32;
        let sx = bx * if uw == 16 { 2 } else { 1 };
        let sy = by * if uh == 16 { 2 } else { 1 };
        let e = (4 * u64::from(sx)) * (4 * u64::from(sy));

        let utile_w: u32 = if uw == 32 { 0x2000 } else { 0x1000 };
        let utile_h: u32 = if uh == 32 { 0x8000 } else { 0x4000 };
        let utile_config = utile_w | utile_h | log2s;
        let tilemap_bytes = align_up(5 * e * u64::from(l), 0x1000);
        let tpc_bytes = u64::from(num_clusters.max(1)) * e * 8 * u64::from(l);
        let layer_metadata = heap_gva + if l > 1 { 0x200 } else { 0 };
        let layer_mode = if l == 1 {
            0x8000
        } else {
            0xc000 | (if empty { 0x2000 } else { 0x1000 }) | l.wrapping_sub(1)
        };
        let tilebuffer_control =
            ((u64::from(sample_sz) * u64::from(uw) * u64::from(uh) * u64::from(samples))
                .div_ceil(2048) as u32)
                | (log2s << 17);
        let tile_mode = 0x280 | u32::from(l > 1) | if empty { 1 << 16 } else { 0 };
        let isp_control = 0xc000 | (if dbias_int { 1 << 18 } else { 0 }) | u32::from(few);
        let nt_base: u64 = if gpu_gen < 16 { 0x36011 } else { 0x3717f };
        let native_tiles = nt_base
            | (u64::from(l > 1) << 32)
            | (u64::from(tx.wrapping_sub(1)) << 44)
            | (u64::from(ty.wrapping_sub(1)) << 53)
            | (1u64 << 37)
            | (u64::from(utile_config & 0xf000) << 28);

        Self {
            pixels: w.wrapping_sub(1) | (h.wrapping_sub(1) << 16),
            screen: tx.wrapping_sub(1) | (ty.wrapping_sub(1) << 12),
            blocks: bx * by,
            tiles: tx * ty,
            region_stride: (5 * e / 64) as u32,
            tpc_stride: (e / 8) as u32,
            isp_blocks: ((sx & 0x3fd) << 16) | (sy & 0x3fd),
            utile_config,
            layer_mode,
            tilebuffer_control,
            tile_mode,
            isp_control,
            x_blocks: (u64::from(bx) << 10) | (u64::from(bx) << 18) | (3 * u64::from(bx)),
            y_blocks: (u64::from(by) << 18) | (u64::from(by) << 10) | (3 * u64::from(by)),
            tilemap_bytes,
            tpc_bytes,
            layer_metadata,
            native_tiles,
            tx,
            ty,
            bx,
            by,
            sx,
            sy,
            e,
        }
    }
}

pub(crate) const CLASSIC_CT_META_2C_BYTES: usize = 0x4000;
pub(crate) const CLASSIC_CT_META_4C_BYTES: usize = 0x10000;

/// Per-pass clustered tiling metadata capacity for a multi-cluster Classic G15 GPU, or 0 if
/// single-cluster/unsupported.
#[inline]
pub(crate) const fn classic_cluster_meta_capacity(num_clusters: u32) -> usize {
    match num_clusters {
        2 => CLASSIC_CT_META_2C_BYTES,
        4 | 8 => CLASSIC_CT_META_4C_BYTES,
        _ => 0,
    }
}

/// Clustered TA tilemap and per-pass metadata layout for multi-cluster Classic G15 GPUs
/// (`G15S` 2C / `G15C` 4C), matching the hardware-verified register layout in `g16`.
#[derive(Copy, Clone, Default, Debug, PartialEq, Eq)]
pub(crate) struct ClassicClusterLayout {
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

impl ClassicClusterLayout {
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

    pub(crate) fn new_for(
        geo: &ClassicGeometry,
        ct_base: u64,
        meta_base: u64,
        num_clusters: u32,
        pb_heap_bytes: u64,
    ) -> Option<Self> {
        // Minimum M4 (0x16c41/0x1ca40) metadata size matching macOS (covers partial renders).
        const CLUSTER_M4_MIN: u64 = 0x1c00;
        const CLUSTER_4C_M2_SIZE: u64 = 0x1180;
        const CLUSTER_4C_M3_SIZE: u64 = 0x2800;
        const CLUSTER_4C_M4_MIN: u64 = 0x10 * 128;
        const CLUSTER_4C_M1_MIN: u64 = 0x4000;
        const CLUSTER_4C_M1_BLOCK: u64 = 0x44;

        let (segment_control, segment_index, pb_pages) = Self::cluster_control(num_clusters)?;
        let ct_raw = geo.e.checked_mul(64 * 5)?;
        let ct_bytes = ct_raw.checked_add(31)? & !31;
        let q = pb_heap_bytes.div_ceil(0x8000).div_ceil(0x1800);
        let m4_derived = (q + 1) * 8 * 64;
        let (m2_size, m3_size, m4_size, m1_size) = if num_clusters > 2 {
            let utiles_x = u64::from(geo.sx / geo.bx.max(1)).max(1);
            let utiles_y = u64::from(geo.sy / geo.by.max(1)).max(1);
            let utiles = utiles_x.checked_mul(utiles_y)?;
            let meta1_blocks = align_up(u64::from(geo.tx), 2)
                .checked_mul(align_up(u64::from(geo.ty), 4))?
                .checked_mul(utiles)?
                .div_ceil(0x1980);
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
        let m3_off = align_up(m2_off.checked_add(m2_size)?, 32);
        let m4_off = align_up(m3_off.checked_add(m3_size)?, 128);
        let m1_off = align_up(m4_off.checked_add(m4_size)?, 128);
        let meta_bytes = m1_off.checked_add(m1_size)?;
        Some(Self {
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

/// Clustered TA eligibility for multi-cluster Classic G15 GPUs, gated by `mode`:
/// `0` = disabled, `1` = 1 layer / 1 sample / 32x32 utiles (`utile_config == 0xa000`),
/// `2` = 1 layer / 1 sample / any utile size, `3` = 1 layer / any utile and sample count.
/// Always excludes `NO_VERTEX_CLUSTERING` and `FEW_PRIMITIVES` (hardware-incompatible with
/// clustered tilemaps).
#[inline]
pub(crate) fn classic_cluster_eligible(
    pkt: &uapi::drm_aurora_pkt_render,
    geo: &ClassicGeometry,
    is_g15s: bool,
    num_clusters: u32,
    mode: u32,
) -> bool {
    const EXCLUDE_FLAGS: u32 = uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_NO_VERTEX_CLUSTERING
        | uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_FEW_PRIMITIVES;
    if mode == 0
        || !is_g15s
        || num_clusters <= 1
        || ClassicClusterLayout::cluster_control(num_clusters).is_none()
        || pkt.layers != 1
        || (pkt.render_flags & EXCLUDE_FLAGS) != 0
    {
        return false;
    }
    match mode {
        1 => geo.utile_config == 0xa000,
        2 => pkt.samples == 1,
        _ => true,
    }
}

pub(crate) fn encode_classic_scene(
    scene: &mut [u8], r: &ClassicRenderRefs, p: &ClassicPassRefs, ctx: u32, target: u32,
    init_bm: bool,
) {
    scene[..0x800].fill(0);
    wr!(scene;
        q 0x000 => p.scene_user_gva, q 0x008 => p.scratch_fw,
        q 0x028 => compact_va(p.scene_list_gva), q 0x040 => p.scene + 0x200,
    );
    if init_bm {
        encode_classic_initbm(&mut scene[0x300..0x320], ctx, r.parameter_id, r.pb_mgr, target);
    }
    encode_classic_barrier(
        &mut scene[0x340..0x380],
        r.fw_stamp[0],
        target,
        r.event[0],
        target,
        false,
    );
    put_u64(scene, 0x500, r.uma_submitted);
}

#[inline]
fn classic_put_render_meta(
    w: &mut [u8], off: usize, r: &ClassicRenderRefs, eng: usize, target: u32,
) {
    wr!(w;
        q off => r.user_stamp[eng], q off + 0x08 => r.fw_stamp[eng], d off + 0x10 => target,
        d off + 0x14 => r.event[eng], d off + 0x1c => 1, d off + 0x20 => r.uuid,
    );
}

#[inline]
fn classic_put_inline_uma(
    q: &mut [u8], off: usize, r: &ClassicRenderRefs, eng: usize, eng_byte: bool,
) {
    wr!(q;
        q off => r.uma_mgr, q off + 0x18 => r.uma_gpu + if eng == 0 { 0x100 } else { 0x200 },
        q off + 0x28 => r.counter[eng], d off + 0x30 => r.event[eng],
    );
    if eng_byte {
        q[off + 0x34] = eng as u8;
    }
}

#[allow(clippy::too_many_arguments)]
fn classic_put_render_ts(
    q: &mut [u8], off: usize, work: u64, queue: u64, uuid: u32, eng: usize, aux_off: usize,
) {
    let (ctrl, pair, ctx_off) = if eng == 0 {
        (0x8c0u64, 0x8c8u64, 0x83cu64)
    } else {
        (0xc08u64, 0xc10u64, 0xb84u64)
    };
    for end in [false, true] {
        let base = off + if end { 0x50 } else { 0 };
        wr!(q;
            d base => if end { 3 } else { 0x8000_0003 }, q base + 0x04 => work + ctrl,
            q base + 0x0c => work + pair, q base + 0x14 => work + pair + if end { 8 } else { 0 },
            q base + 0x1c => queue, q base + 0x24 => 0, q base + 0x2c => work + aux_off as u64,
            q base + 0x34 => work + ctx_off, q base + 0x44 => u64::from(uuid),
        );
    }
    put_u32(q, off + 0x4c, 1);
}

static CLASSIC_TA_SEL_G16G: [u32; 66] = [
    0x1748, 0x10141, 0x1c039, 0x1c9c8, 0x1c0a1, 0x1c031, 0x1c9c0, 0x1c051, 0x1c061, 0x10149,
    0x10139, 0x10111, 0x1c9b0, 0x10119, 0x1c9b8, 0x1c958, 0x1c950, 0x1c930, 0x1c880, 0x1c079,
    0x1c9d8, 0x10151, 0x1c199, 0x1c1a1, 0x1c1a9, 0x1c1b1, 0x1c1b9, 0x1c8f8, 0x1c0b1, 0x1c850,
    0x10131, 0x10121, 0x10129, 0x101b9, 0x1c069, 0x1c071, 0x1c081, 0x1c0a9, 0x10171, 0x10169,
    0xa309, 0x1c8e0, 0x1c8e8, 0x1c898, 0x101e1, 0x1c9e8, 0x1a099, 0x1a0a1, 0x1a069, 0x1a071,
    0x1a0c9, 0x1a0d1, 0x101c9, 0xd471, 0x1a0f1, 0x10799, 0x1c830, 0x1ca30, 0x16c39, 0x1c910,
    0xa5a1, 0xd419, 0x1ca10, 0x14a1, 0xa349, 0x10061,
];

static CLASSIC_TA_SEL_G15S: [u32; 74] = [
    0x10141, 0x1c039, 0x1c9c8, 0x1c041, 0x1c9d0, 0x1c0a1, 0x1c031, 0x1c9c0, 0x1c051, 0x1c061,
    0x10149, 0x10139, 0x10111, 0x1c9b0, 0x10119, 0x1c9b8, 0x1c958, 0x1c950, 0x1c930, 0x1c880,
    0x1c898, 0x1c948, 0x1c888, 0x1c890, 0x1c918, 0x1c079, 0x1c9d8, 0x1c089, 0x1c9e0, 0x16c41,
    0x1ca40, 0x1c9a8, 0x1c920, 0x10151, 0x1c199, 0x1c1a1, 0x1c1a9, 0x1c1b1, 0x1c1b9, 0x1c8f8,
    0x1c0b1, 0x1c850, 0x10131, 0x10121, 0x10129, 0x101b9, 0x1c069, 0x1c071, 0x1c081, 0x1c0a9,
    0x10171, 0x10169, 0x12099, 0x101e1, 0x1c9e8, 0x1a099, 0x1a0a1, 0x1a069, 0x1a071, 0x1a0c9,
    0x1a0d1, 0x101c9, 0xd471, 0x1a0f1, 0x10799, 0xa5a1, 0xd419, 0x1ca10, 0x14a1, 0xa349, 0x1c830,
    0x1ca30, 0x16c39, 0x1c910,
];

static CLASSIC_FS_SEL_G16G: [u32; 82] = [
    0x1739, 0x10009, 0x15379, 0x15381, 0x15369, 0x15371, 0x15131, 0x15139, 0x100a1, 0x15069,
    0x15071, 0x16058, 0x10019, 0x100b1, 0x16030, 0x100d9, 0xa301, 0x10791, 0x16098, 0x15109,
    0x15101, 0x15021, 0x15211, 0x15049, 0x10051, 0x15321, 0x15301, 0x15309, 0x15311, 0x15319,
    0x15349, 0x15351, 0x15329, 0x15331, 0x15339, 0x15341, 0x15231, 0x15221, 0x15239, 0x15229,
    0x15401, 0x15421, 0x15409, 0x15429, 0x153c1, 0x15411, 0x153c9, 0x15431, 0x153d1, 0x15419,
    0x153d9, 0x15439, 0x16429, 0x16060, 0x16431, 0x10039, 0x16020, 0x16451, 0x15359, 0x100b8,
    0x16461, 0x16090, 0x101e9, 0x160a8, 0x16068, 0x1a0a9, 0x1a0b1, 0x1a079, 0x1a081, 0x1a0d9,
    0x1a0e1, 0x101c1, 0xd469, 0x1a0f9, 0xa5a9, 0xd429, 0x160e0, 0x1499, 0xa341, 0x1c838, 0x1ca28,
    0x10069,
];

static CLASSIC_FS_SEL_G15S: [u32; 82] = [
    0x1739, 0x10009, 0x15379, 0x15381, 0x15369, 0x15371, 0x15131, 0x15139, 0x100a1, 0x15069,
    0x15071, 0x16058, 0x10019, 0x100b1, 0x16030, 0x100d9, 0x10791, 0x16098, 0x15109, 0x15101,
    0x15021, 0x15211, 0x15049, 0x10051, 0x15321, 0x15301, 0x15309, 0x15311, 0x15319, 0x15349,
    0x15351, 0x15329, 0x15331, 0x15339, 0x15341, 0x15231, 0x15221, 0x15239, 0x15229, 0x15401,
    0x15421, 0x15409, 0x15429, 0x153c1, 0x15411, 0x153c9, 0x15431, 0x153d1, 0x15419, 0x153d9,
    0x15439, 0x16429, 0x16060, 0x16431, 0x10039, 0x16020, 0x16451, 0x15359, 0x100b8, 0x16461,
    0x16090, 0x120a1, 0x101e9, 0x160a8, 0x16068, 0x160b8, 0x1a0a9, 0x1a0b1, 0x1a079, 0x1a081,
    0x1a0d9, 0x1a0e1, 0x101c1, 0xd469, 0x1a0f9, 0x1c838, 0x1ca28, 0xa5a9, 0xd429, 0x160e0, 0x1499,
    0xa341,
];

const CLASSIC_TA_RT_REGS: [u32; 10] = [
    0x1a099, 0x1a0a1, 0x1a069, 0x1a071, 0x1a0c9, 0x1a0d1, 0x101c9, 0xd471, 0x1a0f1, 0x10799,
];
const CLASSIC_FS_RT_REGS: [u32; 10] = [
    0x1a0a9, 0x1a0b1, 0x1a079, 0x1a081, 0x1a0d9, 0x1a0e1, 0x101c1, 0xd469, 0x1a0f9, 0x10791,
];
const CLASSIC_START_TA_SCS: usize = 0x60;
const CLASSIC_START_FS_SCS: usize = 0x78;

fn classic_stage_rt(
    sel: &[u32], val: &mut [u64], regs: &[u32; 10], rt: &crate::rt::StageRay, window_bits: u64,
) {
    let [t0, t1, t2, t3, t4, t5] = rt.tables.gen1_words();
    let words = [
        t0,
        t1,
        t2,
        t3,
        t4,
        t5,
        rt.scratch.size_word(),
        rt.scratch.tail_word(crate::rt::CLASSIC_TAIL),
        rt.scratch.stack_word(),
        rt.scratch.window_word() | window_bits,
    ];
    for (r, word) in regs.iter().zip(words) {
        if let Some(v) = sel.iter().position(|s| s == r).and_then(|i| val.get_mut(i)) {
            *v = word;
        }
    }
}

fn classic_stage_regs(
    w: &mut [u8], base: usize, sel: &[u32], val: &[u64], scs: bool, at: usize,
) -> u16 {
    let mut n = 0usize;
    let mut put = |w: &mut [u8], r: u32, v: u64| {
        wr!(w; d base + n * 12 => r, q base + n * 12 + 4 => v);
        n += 1;
    };
    for (i, (&r, &v)) in sel.iter().zip(val).enumerate() {
        if scs && i == at {
            put(w, CLASSIC_RAY_QUERY_FIRST.0, CLASSIC_RAY_QUERY_FIRST.1);
        }
        put(w, r, v);
    }
    if scs {
        put(w, CLASSIC_RAY_QUERY_LAST.0, CLASSIC_RAY_QUERY_LAST.1);
    }
    n as u16
}

const _: () = {
    assert!(CLASSIC_TA_SEL_G15S[3] == 0x1c041);
    assert!(CLASSIC_TA_SEL_G15S[4] == 0x1c9d0);
    assert!(CLASSIC_TA_SEL_G15S[21] == 0x1c948);
    assert!(CLASSIC_TA_SEL_G15S[22] == 0x1c888);
    assert!(CLASSIC_TA_SEL_G15S[23] == 0x1c890);
    assert!(CLASSIC_TA_SEL_G15S[24] == 0x1c918);
    assert!(CLASSIC_TA_SEL_G15S[29] == 0x16c41);
    assert!(CLASSIC_TA_SEL_G15S[30] == 0x1ca40);
    assert!(CLASSIC_TA_SEL_G15S[31] == 0x1c9a8);
    assert!(CLASSIC_TA_SEL_G15S[32] == 0x1c920);
};

#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_classic_ta_v26(
    w: &mut [u8], q: &mut [u8], is_g15s: bool, r: &ClassicRenderRefs, p: &ClassicPassRefs,
    pkt: &uapi::drm_aurora_pkt_render, geo: &ClassicGeometry, cl: Option<&ClassicClusterLayout>,
    ctx: u32, target: u32, rt: &crate::rt::StageRay,
) {
    const TA_TILER_CFG: u64 = 0x0003 | (0x006b << 16) | (0x0012 << 32) | (0x003a << 48);
    const G16G_PTC: u64 = 0x20 | (0x40 << 16) | (0x60 << 32);
    const G15S_TA_PTC: u64 = 0x20 | (0x40 << 16) | (0x7f << 32);
    const DUPM: u64 = 1 | (2 << 32);

    w[..0x940].fill(0);
    q[..0x300].fill(0);

    let scratch = p.scene_user_gva;
    let scratch_word = 1
        | ((scratch.wrapping_add(if (scratch & (1 << 42)) != 0 {
            0
        } else {
            0x70_0000_0000
        })) & 0x7f_ffff_fffe)
        | ((scratch & (1 << 42)) >> 3);

    let scs = rt.scratch.enabled();
    let count: u16 = if !is_g15s {
        let mut val: [u64; 66] = [
            1, 0x200, compact_va(p.tilemap_gva), compact_va(p.tilemap_gva), compact_va(p.tpc_gva),
            compact_va(p.heap_gva) | (1 << 63), compact_va(p.heap_gva) | (1 << 63), TA_TILER_CFG,
            1, u64::from(geo.utile_config), pkt.ppp_multisamplectl, compact_va(p.pre_gva[0]),
            compact_va(p.pre_gva[0]), compact_va(p.pre_gva[1]), compact_va(p.pre_gva[1]), 1,
            compact_va(p.pre_gva[2]) | (1 << 50), 0, compact_va(pkt.vdm_ctrl_stream_base) & !3,
            compact_va(geo.layer_metadata), compact_va(geo.layer_metadata), 0, 0, 0, 0, 0, 0,
            0x8860, u64::from(geo.region_stride), u64::from(geo.region_stride), 0x88,
            2 | (pkt.ppp_ctrl & 0x201), u64::from(geo.pixels), u64::from(geo.screen),
            geo.x_blocks, geo.y_blocks, u64::from(geo.blocks), u64::from(geo.tpc_stride), 0x100,
            u64::from(geo.layer_mode), 0, u64::MAX, u64::MAX, 0, 0x1c, 0, 0, 0, 0, 0, 0, 0, 0, 0,
            8, 0xff0000, u64::from(r.parameter_id), compact_va(p.scene_list_gva),
            compact_va(p.scene_list_gva), scratch_word, G16G_PTC, DUPM, u64::from(r.uuid),
            u64::from(r.uuid), u64::from(r.uuid), r.usc_base,
        ];
        classic_stage_rt(&CLASSIC_TA_SEL_G16G, &mut val, &CLASSIC_TA_RT_REGS, rt, 0);
        classic_stage_regs(w, 0x40, &CLASSIC_TA_SEL_G16G, &val, scs, 0)
    } else {
        let mut val: [u64; 74] = [
            0x200, compact_va(p.tilemap_gva), compact_va(p.tilemap_gva), 0, 0,
            compact_va(p.tpc_gva), compact_va(p.heap_gva) | (1 << 63),
            compact_va(p.heap_gva) | (1 << 63), TA_TILER_CFG, 1, u64::from(geo.utile_config),
            pkt.ppp_multisamplectl, compact_va(p.pre_gva[0]), compact_va(p.pre_gva[0]),
            compact_va(p.pre_gva[1]), compact_va(p.pre_gva[1]), 1,
            compact_va(p.pre_gva[2]) | (1 << 50), 0, compact_va(pkt.vdm_ctrl_stream_base) & !3, 0,
            0, 0, 1, 0, compact_va(geo.layer_metadata), compact_va(geo.layer_metadata), 0, 0, 0,
            0, 4 * u64::from(r.pb_init_blocks), 0, 0, 0, 0, 0, 0, 0, 0x8860,
            u64::from(geo.region_stride), u64::from(geo.region_stride), 0x88,
            2 | (pkt.ppp_ctrl & 0x201), u64::from(geo.pixels), u64::from(geo.screen),
            geo.x_blocks, geo.y_blocks, u64::from(geo.blocks), u64::from(geo.tpc_stride), 0x100,
            u64::from(geo.layer_mode), 0x1c, 0x1c, 0, 0, 0, 0, 0, 0, 0, 0, 0, 8, 0xff0000,
            G15S_TA_PTC, DUPM, u64::from(r.uuid), u64::from(r.uuid), u64::from(r.uuid),
            u64::from(r.parameter_id), compact_va(p.scene_list_gva), compact_va(p.scene_list_gva),
            scratch_word,
        ];
        if let Some(cl) = cl {
            val[3] = compact_va(cl.ct);
            val[4] = compact_va(cl.ct);
            val[21] = compact_va(cl.m2);
            val[22] = compact_va(cl.m3);
            val[23] = cl.segment_control;
            val[24] = cl.segment_index;
            val[29] = compact_va(cl.m4);
            val[30] = compact_va(cl.m4);
            val[31] = cl.pb_pages;
            val[32] = compact_va(cl.m1);
        }
        classic_stage_rt(&CLASSIC_TA_SEL_G15S, &mut val, &CLASSIC_TA_RT_REGS, rt, 0);
        classic_stage_regs(w, 0x40, &CLASSIC_TA_SEL_G15S, &val, scs, 0)
    };

    wr!(w;
        q 0x04 => r.counter[0], d 0x0c => ctx, q 0x10 => r.ta_notifier, d 0x18 => r.parameter_id,
        q 0x20 => r.pb_mgr, q 0x28 => p.scene, q 0x30 => p.scene + 0x100,
        q 0x740 => p.ta_work_gva + 0x40, w 0x748 => count, w 0x74a => count * 12,
        q 0x760 => if is_g15s { p.tpc_gva } else { p.tpc_fw }, q 0x768 => geo.tpc_bytes,
        q 0x770 => p.ta_seq, d 0x778 => 0x300, d 0x77c => r.event[1], d 0x780 => target,
        q 0x7a8 => compact_va(p.pre_gva[0]),
    );
    classic_put_render_meta(w, 0x878, r, 0, target);
    wr!(w;
        q 0x8c8 => p.scene + 0x600, q 0x8d0 => p.scene + 0x608, q 0x8fe => r.uma_mgr,
        b 0x906 => 1, q 0x90f => r.uma_aux[0], q 0x917 => u64::from(r.binding_generation),
    );

    let work = p.ta_work;
    wr!(q;
        d 0x000 => 5, q 0x014 => work + 0x40, q 0x01c => r.pb_mgr, q 0x024 => p.scene,
        q 0x02c => r.activity[0], q 0x034 => r.qinfo[0], q 0x03c => work + 0x85c, d 0x044 => ctx,
        d 0x048 => 1, d 0x050 => r.parameter_id, d CLASSIC_START_TA_SCS => u32::from(scs),
        q 0x064 => work + 0x784, q 0x06c => work + 0x8a8, d 0x07c => r.uuid,
    );
    classic_put_inline_uma(q, 0x190, r, 0, !is_g15s);
    classic_put_render_ts(q, 0x1cc, work, r.qinfo[0], r.uuid, 0, 0x92f);

    let f = 0x268usize;
    wr!(q;
        d f => 6, q f + 0x04 => p.scene, q f + 0x0c => r.pb_mgr, q f + 0x14 => r.activity[0],
        q f + 0x1c => r.qinfo[0], q f + 0x24 => work + 0x85c, d f + 0x2c => ctx,
        q f + 0x34 => work + 0x784, d f + 0x40 => r.uuid, q f + 0x48 => r.fw_stamp[0],
        d f + 0x50 => target, q f + 0x78 => p.ta_seq + 0x190,
        d f + 0x80 => 0u32.wrapping_sub(f as u32), q f + 0x85 => work + 0x91f,
        b f + 0x8d => if is_g15s { 0 } else { 1 }, d f + 0x94 => 0x4000_0002,
    );
}

pub(crate) fn encode_classic_fs_attachments(q: &mut [u8], is_g15s: bool, ranges: &[(u64, u64)]) {
    const BASE: usize = 0xa8;
    let f: usize = if is_g15s { 0x280 } else { 0x288 };
    let ranges = ranges.get(..ranges.len().min(16)).unwrap_or(&[]);
    for (i, &(start, end)) in ranges.iter().enumerate() {
        let first = start & !127;
        let last = end.wrapping_add(127) & !127;
        let off = BASE + 16 * i;
        wr!(q;
            q off => first, d off + 8 => (last.wrapping_sub(first) / 128) as u32,
            w off + 0xc => 0x18, w off + 0xe => 1,
        );
    }
    put_u32(q, BASE + 0x100, ranges.len() as u32);
    if let Some(flag) = q.get_mut(f + 0xa4) {
        *flag = u8::from(!ranges.is_empty());
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_classic_fs_v26(
    w: &mut [u8], q: &mut [u8], is_g15s: bool, r: &ClassicRenderRefs, p: &ClassicPassRefs,
    pkt: &uapi::drm_aurora_pkt_render, geo: &ClassicGeometry, ctx: u32, target: u32,
    rt: &crate::rt::StageRay,
) {
    let fs_uma_ptc = if is_g15s {
        crate::chip::CLASSIC_LAYOUT_G15S.fs_uma_ptc
    } else {
        crate::chip::CLASSIC_LAYOUT_G16G.fs_uma_ptc
    };
    encode_classic_fs_v26_for(w, q, is_g15s, fs_uma_ptc, r, p, pkt, geo, ctx, target, rt);
}

/// Wire-exact Classic 27.2 Fragment descriptor + microsequence with layout-supplied FS UMA PTC word.
#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_classic_fs_v26_for(
    w: &mut [u8],
    q: &mut [u8],
    is_g15s: bool,
    fs_uma_ptc: u64,
    r: &ClassicRenderRefs,
    p: &ClassicPassRefs,
    pkt: &uapi::drm_aurora_pkt_render,
    geo: &ClassicGeometry,
    ctx: u32,
    target: u32,
    rt: &crate::rt::StageRay,
) {
    const DUPM: u64 = 1 | (2 << 32);
    const ISP_DEF: u64 = 0x10_0000;
    const ZLS_MASK: u64 = 0x0404_0404;

    w[..0xca0].fill(0);
    let seq_size: usize = if is_g15s { 0x340 } else { 0x380 };
    q[..seq_size].fill(0);

    let bg_va = r.usc_base.wrapping_add(u64::from(pkt.bg.usc_offset & !7));
    let eot_va = r.usc_base.wrapping_add(u64::from(pkt.eot.usc_offset & !7));
    let pbg_va = r.usc_base.wrapping_add(u64::from(pkt.partial_bg.usc_offset & !7));
    let peot_va = r.usc_base.wrapping_add(u64::from(pkt.partial_eot.usc_offset & !7));
    let bgobjvals = u64::from(isp_bgobjvals(pkt));
    let wh: u64 = (u64::from(pkt.height_px) << 32) | u64::from(pkt.width_px);
    let rt_win: u64 = 0xff0000 | (1 << 9);
    let scs = rt.scratch.enabled();

    let count = if !is_g15s {
        let mut val: [u64; 82] = [
            1, u64::from(geo.utile_config), pkt.eot.rsrc_spec, eot_va, pkt.bg.rsrc_spec, bg_va,
            u64::from(pkt.isp_merge_upper_x), u64::from(pkt.isp_merge_upper_y), 0, 0, 0, 0,
            pkt.ppp_multisamplectl, u64::from(geo.isp_blocks), u64::from(geo.isp_blocks),
            u64::from(geo.screen), 0, rt_win, p.heap_gva & !63, pkt.isp_scissor_base & !3,
            pkt.isp_dbias_base & !3, u64::from(geo.isp_control), wh, ISP_DEF,
            u64::from(geo.tilebuffer_control), u64::from(pkt.isp_zls_pixels),
            u64::from(pkt.depth_clear_value), bgobjvals, pkt.isp_oclqry_base & !15, pkt.zls_ctrl,
            ZLS_MASK, 0, pkt.depth_base, pkt.depth_base, pkt.stencil_base, pkt.stencil_base, 0, 0,
            0, 0, u64::from(pkt.depth_stride_bytes), u64::from(pkt.depth_stride_bytes),
            u64::from(pkt.stencil_stride_bytes), u64::from(pkt.stencil_stride_bytes),
            pkt.depth_comp_base, u64::from(pkt.depth_comp_stride_bytes), pkt.depth_comp_base,
            u64::from(pkt.depth_comp_stride_bytes), pkt.stencil_comp_base,
            u64::from(pkt.stencil_comp_stride_bytes), pkt.stencil_comp_base,
            u64::from(pkt.stencil_comp_stride_bytes), p.tilemap_gva, geo.layer_metadata,
            u64::from(geo.region_stride) << 26, u64::from(geo.tile_mode), 0, 0, 0, 0x8860,
            p.aux_gva, p.aux_gva, 0x1c, 0, geo.native_tiles, 0, 0, 0, 0, 0, 0, 0, 0, 8, fs_uma_ptc,
            DUPM, u64::from(r.uuid), u64::from(r.uuid), u64::from(r.uuid),
            u64::from(r.parameter_id), compact_va(p.scene_list_gva), r.usc_base,
        ];
        classic_stage_rt(&CLASSIC_FS_SEL_G16G, &mut val, &CLASSIC_FS_RT_REGS, rt, 1 << 9);
        classic_stage_regs(w, 0x80, &CLASSIC_FS_SEL_G16G, &val, scs, 1)
    } else {
        let mut val: [u64; 82] = [
            1, u64::from(geo.utile_config), pkt.eot.rsrc_spec, eot_va, pkt.bg.rsrc_spec, bg_va,
            u64::from(pkt.isp_merge_upper_x), u64::from(pkt.isp_merge_upper_y), 0, 0, 0, 0,
            pkt.ppp_multisamplectl, u64::from(geo.isp_blocks), u64::from(geo.isp_blocks),
            u64::from(geo.screen), rt_win, p.heap_gva & !63, pkt.isp_scissor_base & !3,
            pkt.isp_dbias_base & !3, u64::from(geo.isp_control), wh, ISP_DEF,
            u64::from(geo.tilebuffer_control), u64::from(pkt.isp_zls_pixels),
            u64::from(pkt.depth_clear_value), bgobjvals, pkt.isp_oclqry_base & !15, pkt.zls_ctrl,
            ZLS_MASK, 0, pkt.depth_base, pkt.depth_base, pkt.stencil_base, pkt.stencil_base, 0, 0,
            0, 0, u64::from(pkt.depth_stride_bytes), u64::from(pkt.depth_stride_bytes),
            u64::from(pkt.stencil_stride_bytes), u64::from(pkt.stencil_stride_bytes),
            pkt.depth_comp_base, u64::from(pkt.depth_comp_stride_bytes), pkt.depth_comp_base,
            u64::from(pkt.depth_comp_stride_bytes), pkt.stencil_comp_base,
            u64::from(pkt.stencil_comp_stride_bytes), pkt.stencil_comp_base,
            u64::from(pkt.stencil_comp_stride_bytes), p.tilemap_gva, geo.layer_metadata,
            u64::from(geo.region_stride) << 26, u64::from(geo.tile_mode), 0, 0, 0, 0x8860,
            p.aux_gva, p.aux_gva, 0x1c, 0x1c, 0, geo.native_tiles, 0, 0, 0, 0, 0, 0, 0, 0, 0, 8,
            u64::from(r.parameter_id), compact_va(p.scene_list_gva), fs_uma_ptc, DUPM,
            u64::from(r.uuid), u64::from(r.uuid), u64::from(r.uuid),
        ];
        classic_stage_rt(&CLASSIC_FS_SEL_G15S, &mut val, &CLASSIC_FS_RT_REGS, rt, 1 << 9);
        classic_stage_regs(w, 0x80, &CLASSIC_FS_SEL_G15S, &val, scs, 1)
    };

    wr!(w;
        d 0x00 => 1, q 0x04 => r.counter[1], d 0x0c => ctx, q 0x14 => p.fs_seq,
        d 0x1c => seq_size as u32, q 0x20 => r.fs_notifier + 0x200, q 0x28 => r.pb_mgr,
        q 0x30 => p.scene, q 0x38 => p.scene + 0x100, q 0x40 => p.tilemap_gva,
    );
    if !is_g15s {
        wr!(w;
            d 0x50 => 1, d 0x54 => geo.isp_blocks, d 0x60 => geo.x_blocks as u32,
            d 0x64 => geo.y_blocks as u32, d 0x68 => geo.blocks,
        );
    } else {
        wr!(w;
            d 0x48 => 0x88, d 0x50 => 1, d 0x54 => geo.isp_blocks,
            d 0x68 => pkt.isp_merge_upper_x, d 0x6c => pkt.isp_merge_upper_y,
        );
    }
    wr!(w;
        d 0x78 => geo.tiles, q 0x780 => p.fs_work_gva + 0x80, w 0x788 => count,
        w 0x78a => count * 12, q 0x7a0 => pkt.isp_dbias_base, q 0x7b0 => pkt.isp_scissor_base,
        q 0x7c0 => pkt.isp_oclqry_base, q 0x8f8 => pkt.bg.rsrc_spec, q 0x900 => bg_va,
        q 0x928 => pkt.partial_bg.rsrc_spec, q 0x930 => pbg_va, q 0x938 => pkt.zls_ctrl,
        q 0x940 => ZLS_MASK, q 0x948 => pkt.depth_base,
        q 0x950 => u64::from(pkt.depth_stride_bytes),
        q 0x958 => u64::from(pkt.depth_comp_stride_bytes), q 0x960 => pkt.depth_base,
        q 0x968 => pkt.depth_base, q 0x970 => pkt.depth_comp_base, q 0x978 => pkt.stencil_base,
        q 0x980 => u64::from(pkt.stencil_stride_bytes),
        q 0x988 => u64::from(pkt.stencil_comp_stride_bytes), q 0x990 => pkt.stencil_base,
        q 0x998 => pkt.stencil_base, q 0x9a0 => pkt.stencil_comp_base,
        q 0x9b8 => u64::from(geo.tilebuffer_control), q 0x9c0 => u64::from(geo.isp_control),
        q 0x9c8 => wh, q 0x9d0 => ISP_DEF, q 0x9d8 => u64::from(geo.tile_mode),
        q 0x9f4 => pkt.eot.rsrc_spec, q 0x9fc => eot_va, q 0xa14 => pkt.partial_eot.rsrc_spec,
        q 0xa1c => peot_va, q 0xa28 => (bgobjvals << 32) | u64::from(pkt.depth_clear_value),
        q 0xa50 => u64::from(pkt.isp_zls_pixels),
    );
    classic_put_render_meta(w, 0xbc0, r, 1, target);
    wr!(w;
        q 0xc10 => p.scene + 0x620, q 0xc18 => p.scene + 0x628, q 0xc46 => r.uma_mgr,
        b 0xc4e => 1, q 0xc57 => r.uma_aux[1], q 0xc5f => u64::from(r.binding_generation),
        b 0xc8b => 1,
    );

    let work = p.fs_work;
    let scene_field_off: u64 = if is_g15s { 0x4c } else { 0x54 };
    let ts_start: usize = if is_g15s { 0x1e4 } else { 0x1ec };
    let f: usize = if is_g15s { 0x280 } else { 0x288 };

    wr!(q;
        d 0x000 => 7, q 0x014 => work + 0x80, q 0x01c => p.scene, q 0x024 => r.activity[1],
        q 0x02c => work + 0xb70, q 0x034 => p.scene + scene_field_off, q 0x03c => work + 0xbb0,
        q 0x044 => work + 0xbb4, q 0x04c => r.qinfo[1], q 0x054 => work, d 0x05c => ctx,
        d 0x060 => 1, d 0x068 => r.parameter_id, d CLASSIC_START_FS_SCS => u32::from(scs),
        q 0x07c => work + 0xa58, q 0x084 => work + 0xbf0, d 0x0a0 => r.uuid,
    );
    classic_put_inline_uma(q, 0x1b0, r, 1, !is_g15s);
    classic_put_render_ts(q, ts_start, work, r.qinfo[1], r.uuid, 1, 0xc77);

    wr!(q;
        d f => 8, d f + 0x04 => r.uuid, q f + 0x0c => r.fw_stamp[1], d f + 0x14 => target,
        q f + 0x1c => p.scene, q f + 0x24 => r.pb_mgr, d f + 0x2c => 1,
        q f + 0x30 => r.activity[1], q f + 0x38 => work + 0xbb0, q f + 0x40 => work + 0xbb4,
        q f + 0x48 => work + 0xb70, q f + 0x50 => r.qinfo[1], q f + 0x58 => work,
        d f + 0x60 => ctx, q f + 0x64 => work + 0xa58, q f + 0x98 => p.fs_seq + 0x1b0,
        d f + 0xa0 => 0u32.wrapping_sub(f as u32), q f + 0xa5 => work + 0xc67,
    );
    if is_g15s {
        wr!(q; d f + 0xad => r.event[1], d f + 0xb4 => 0x4000_0002);
    } else {
        wr!(q;
            d f + 0xad => 1, b f + 0xb1 => 1, d f + 0xb2 => r.event[1], d f + 0xbc => 0x4000_0002,
        );
    }
}

pub(crate) const SKSM_TA_QOS_CLASS: u8 = 0x0c;
pub(crate) const SKSM_FS_QOS_CLASS: u8 = 0x18;
pub(crate) const SKSM_G17P_RENDER_BLOCKS: usize = 44;
pub(crate) const SKSM_PB_SCENES: usize = 0x50;
pub(crate) const SKSM_PB_FIRST_SCENE: usize = 1;

static OBJECTS: AtomicU32 = AtomicU32::new(1);

fn reserve_objects(count: u32) -> Option<u32> {
    let mut old = OBJECTS.load(Ordering::Acquire);
    loop {
        let next = old.checked_add(count)?;
        match OBJECTS.compare_exchange_weak(old, next, Ordering::AcqRel, Ordering::Acquire) {
            Ok(_) => return Some(old),
            Err(current) => old = current,
        }
    }
}

pub(crate) fn render_graph_object() -> Option<u32> {
    reserve_objects(1).filter(|&id| id != 0)
}

pub(crate) fn render_object_ids(predecessor: u32) -> Option<(u64, u64)> {
    let fragment = reserve_objects(2)?;
    if predecessor == 0 || fragment == 0 {
        return None;
    }
    let word = |current: u32| (u64::from(predecessor) << 32) | u64::from(current);
    Some((word(fragment + 1), word(fragment)))
}

pub(crate) fn encode_sksm_viewport(dst: &mut [u8], width: u32, height: u32, ctrl: u32) {
    fn half_f32(v: u32) -> u32 {
        let v = v.max(1);
        let hi = 31 - v.leading_zeros();
        let shift = 23u32.saturating_sub(hi);
        ((hi + 126) << 23) | ((v << shift) & 0x7f_ffff)
    }
    let w = width.max(1);
    let h = height.max(1);
    let x = half_f32(w);
    let y = half_f32(h);
    wr!(dst;
        d 0x00 => ctrl, d 0x04 => 0x8000_0000 | (w.div_ceil(32) - 1),
        d 0x08 => h.div_ceil(32) - 1, d 0x10 => x, d 0x14 => x, d 0x18 => y,
        d 0x1c => y | 0x8000_0000, d 0x24 => 0x3f80_0000,
    );
}

pub(crate) fn sksm_scene_registers(
    is_m5: bool, scene_idx: usize, scratch_gva: u64, metrics_client_gva: u64,
    scratch_slots: usize, scratch_stride: usize, metric_stride: usize,
) -> (u64, u64) {
    let scratch = compact_va(scratch_gva) + ((scene_idx % scratch_slots) * scratch_stride) as u64;
    if is_m5 {
        let metric = compact_va(metrics_client_gva) + (scene_idx * metric_stride) as u64;
        return (scratch, metric | 1);
    }
    let metric = metrics_client_gva + (scene_idx * metric_stride) as u64;
    let adjusted = metric
        + if (metric & (1u64 << 42)) == 0 {
            0x70_0000_0000
        } else {
            0
        };
    let pm_metric = (adjusted & 0x7f_ffff_fffe) | ((metric >> 3) & 0x80_0000_0000) | 1;
    (scratch, pm_metric)
}

pub(crate) const M5_TVB_BLOCKS: usize = 48;
pub(crate) const M5_PB_BLOCK_PAGES: usize = 16;
const M5_GROUP: usize = 33;
const M5_MAX_SLOTS: usize = 7 * 0x1800 / M5_PB_BLOCK_PAGES / M5_GROUP * M5_GROUP;

#[derive(Clone, Copy)]
pub(crate) struct PbLayout {
    pub(crate) m5: bool,
    pub(crate) slots: usize,
    pub(crate) normal_blocks: usize,
    pub(crate) grow_step: usize,
    pub(crate) pages_off: usize,
    pub(crate) page_bytes: usize,
}

pub(crate) const G17P_PB_GROW_STEP: usize = 10;
pub(crate) const G17P_PB_GROW_FOUR_CLUSTERS: usize = 32;

impl PbLayout {
    pub(crate) const fn new(m5: bool, ram: u64) -> Self {
        Self::new_for(m5, ram, false)
    }

    pub(crate) const fn new_for(m5: bool, ram: u64, four_cluster_g17p: bool) -> Self {
        if !m5 {
            return Self {
                m5,
                slots: G17P_PB_BLOCK_SLOTS,
                normal_blocks: if four_cluster_g17p {
                    G17P_PB_BLOCK_SLOTS
                } else {
                    G17P_PB_NORMAL_BLOCKS
                },
                grow_step: if four_cluster_g17p {
                    G17P_PB_GROW_FOUR_CLUSTERS
                } else {
                    G17P_PB_GROW_STEP
                },
                pages_off: G17P_PB_PAGE_LIST,
                page_bytes: 0x10000,
            };
        }
        let groups = (ram / 20).div_ceil(M5_GROUP as u64 * 0x80000);
        let min_groups = (3 * M5_TVB_BLOCKS).div_ceil(M5_GROUP);
        let slots = if groups > (M5_MAX_SLOTS / M5_GROUP) as u64 {
            M5_MAX_SLOTS
        } else if groups < min_groups as u64 {
            min_groups * M5_GROUP
        } else {
            groups as usize * M5_GROUP
        };
        Self {
            m5,
            slots,
            normal_blocks: slots / 3,
            grow_step: G17P_PB_GROW_STEP,
            pages_off: (0x4000 + slots * 8).next_multiple_of(0x4000),
            page_bytes: (slots * M5_PB_BLOCK_PAGES * 4).next_multiple_of(0x4000),
        }
    }

    pub(crate) const fn bytes(self) -> usize {
        if self.m5 {
            self.pages_off + self.page_bytes
        } else {
            0x48000
        }
    }
}

const _: () = {
    let max = PbLayout::new(true, u64::MAX);
    assert!(M5_PB_BLOCK_PAGES * 0x8000 == 0x80000);
    assert!(max.page_bytes + 0x4000 <= 0x30000);
    assert!(max.slots * M5_PB_BLOCK_PAGES <= 0x003f_ffff);
    assert!(max.slots * 0x88000 <= 0x7e00_0000);
    assert!(PbLayout::new(true, 0).slots / 3 >= M5_TVB_BLOCKS);
};

pub(crate) const G17P_PB_BLOCK_SLOTS: usize = 0x0d1a;
pub(crate) const G17P_PB_NORMAL_BLOCKS: usize = 0x45e;
pub(crate) const G17P_PB_PAGE_LIST: usize = 0x8000;
pub(crate) const G17P_PB_CONTROL: usize = 0x20000;
pub(crate) const G17P_PB_BLOCK_TABLE: usize = 0x40000;
pub(crate) const G17P_PB_MAX_PAGES_OFF: usize = G17P_PB_CONTROL + 0x40;
pub(crate) const G17P_PB_BLOCK_PAGES: usize = 4;

#[inline]
fn get_u32(buf: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]])
}

impl PbLayout {
    pub(crate) fn m5_idle_target(self, peak: u32, blocks: usize) -> Option<usize> {
        let pages = peak as usize;
        (blocks < self.slots / 3 && pages.saturating_mul(2) > blocks * M5_PB_BLOCK_PAGES).then(
            || {
                pages
                    .saturating_mul(3)
                    .div_ceil(M5_PB_BLOCK_PAGES)
                    .min(self.slots / 3)
            },
        )
    }

    pub(crate) fn m5_idle_inventory(
        self,
        [total, committed, read, reset]: [u32; 4],
        blocks: usize,
    ) -> bool {
        let slots = self.slots as u32;
        reset == 0
            && total == committed
            && total < slots
            && read < slots
            && (total + slots - read) % slots <= blocks as u32
    }

    pub(crate) fn m5_idle_heap(
        self, header: &mut [u8], blocks: usize, addresses: impl ExactSizeIterator<Item = u64>,
        read: usize, mut page: impl FnMut(usize, u32),
    ) -> (u32, u32) {
        let slot = |i: usize| 0x4000 + i % self.slots * 8;
        let start = if blocks == 0 {
            header[0x4000..0x4000 + self.slots * 8].fill(0);
            read
        } else {
            get_u32(header, 0x300) as usize
        };
        let added = addresses.len();
        for (i, gva) in addresses.enumerate() {
            let first = (compact_va(gva) / 0x8000) as u32;
            wr!(header; d slot(start + i) => first, d slot(start + i) + 4 => 0);
        }
        let total = ((start + added) % self.slots) as u32;
        let available = (total as usize + self.slots - read) % self.slots;
        for i in 0..available {
            let first = get_u32(header, slot(read + i));
            for p in 0..M5_PB_BLOCK_PAGES {
                page(i * M5_PB_BLOCK_PAGES + p, first + p as u32);
            }
        }
        let pages = ((blocks + added) * M5_PB_BLOCK_PAGES) as u32;
        if blocks == 0 {
            for i in pages as usize..self.slots * M5_PB_BLOCK_PAGES {
                page(i, 0);
            }
        }
        wr!(header; d 0x34 => pages, d 0x3c => total, d 0x40 => read as u32, d 0x54 => pages - 1);
        (total, pages)
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct SksmPbGrowth {
    pub(crate) total: u32,
    pub(crate) pages: Option<u32>,
}

pub(crate) fn encode_sksm_pb_growth(
    pb: &mut [u8], blocks: usize, added: &[u64], idle: bool,
) -> Result<SksmPbGrowth> {
    const SLOTS: usize = G17P_PB_BLOCK_SLOTS;
    const PAGES: usize = G17P_PB_BLOCK_PAGES;
    if pb.len() < G17P_PB_BLOCK_TABLE + SLOTS * 8 || added.is_empty() {
        return Err(EINVAL);
    }
    let total = get_u32(pb, G17P_PB_CONTROL) as usize;
    let committed = get_u32(pb, G17P_PB_CONTROL + 4) as usize;
    let read = get_u32(pb, G17P_PB_CONTROL + 8) as usize;
    if total >= SLOTS || committed != total || read >= SLOTS {
        return Err(EINVAL);
    }
    let retained = (total + SLOTS - read) % SLOTS;
    let available = retained + added.len();
    let target = blocks + added.len();
    if available >= SLOTS || target >= SLOTS {
        return Err(ENOSPC);
    }
    let page = |va: u64| -> Option<u32> {
        if va < COMPACT_USER_BASE || va % 0x8000 != 0 {
            return None;
        }
        u32::try_from(compact_va(va) / 0x8000)
            .ok()
            .filter(|p| p.checked_add(PAGES as u32 - 1).is_some())
    };
    if added.iter().any(|&va| page(va).is_none()) {
        return Err(EINVAL);
    }
    let slot_off = |ordinal: usize| G17P_PB_BLOCK_TABLE + ((read + ordinal) % SLOTS) * 8;
    if idle
        && (0..retained).any(|o| {
            get_u32(pb, slot_off(o))
                .checked_add(PAGES as u32 - 1)
                .is_none()
        })
    {
        return Err(EINVAL);
    }
    for (i, &va) in added.iter().enumerate() {
        let at = G17P_PB_BLOCK_TABLE + ((total + i) % SLOTS) * 8;
        wr!(pb; d at => page(va).unwrap_or(0), d at + 4 => 0);
    }
    let total = ((total + added.len()) % SLOTS) as u32;
    if !idle {
        return Ok(SksmPbGrowth { total, pages: None });
    }
    for ordinal in 0..available {
        let first = get_u32(pb, slot_off(ordinal));
        for p in 0..PAGES {
            put_u32(pb, G17P_PB_PAGE_LIST + (ordinal * PAGES + p) * 4, first + p as u32);
        }
    }
    let pages = (target * PAGES) as u32;
    wr!(pb; d 0x34 => pages, d 0x3c => total, d 0x40 => read as u32, d 0x54 => pages - 1);
    Ok(SksmPbGrowth {
        total,
        pages: Some(pages),
    })
}

pub(crate) fn encode_sksm_pb_page_list(out: &mut [u8], layout: PbLayout, block_gvas: &[u64]) {
    let PbLayout {
        pages_off,
        page_bytes,
        m5,
        ..
    } = layout;
    let pages_per_blk = if m5 { M5_PB_BLOCK_PAGES } else { G17P_PB_BLOCK_PAGES };
    out[pages_off..pages_off + page_bytes].fill(0);
    for (idx, &bva) in block_gvas.iter().enumerate() {
        let first_pg = (compact_va(bva) / 0x8000) as u32;
        for pg in 0..pages_per_blk {
            put_u32(out, pages_off + (idx * pages_per_blk + pg) * 4, first_pg + (pg as u32));
        }
    }
}

#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub(crate) fn encode_sksm_pb_graph(
    out: &mut [u8], layout: PbLayout, fw_va: u64, page_list_client: u64, metrics_client: u64,
    metrics_fw: u64, block_gvas: &[u64], scratch_gva: u64, discard_gva: u64, buffer_id: u32,
) {
    let (
        pages_off,
        page_bytes,
        control_off,
        counter_off,
        scenes_off,
        blocks_off,
        total_bytes,
        block_bytes,
        pages_per_blk,
        capacity,
        normal_blocks,
        scratch_slots,
        scratch_stride,
        metric_stride,
    ): (
        usize,
        usize,
        usize,
        usize,
        usize,
        usize,
        usize,
        u32,
        usize,
        usize,
        usize,
        usize,
        usize,
        usize,
    ) = if layout.m5 {
        (
            layout.pages_off,
            layout.page_bytes,
            0x300,
            0x200,
            0x400,
            0x4000,
            layout.bytes(),
            0x80000,
            M5_PB_BLOCK_PAGES,
            layout.slots,
            layout.slots / 3,
            SKSM_PB_SCENES,
            64,
            64,
        )
    } else {
        (
            G17P_PB_PAGE_LIST,
            0x10000,
            G17P_PB_CONTROL,
            0x28000,
            0x38000,
            G17P_PB_BLOCK_TABLE,
            0x48000,
            0x20000,
            G17P_PB_BLOCK_PAGES,
            G17P_PB_BLOCK_SLOTS,
            layout.normal_blocks,
            0x24,
            0x20,
            4,
        )
    };

    out[..total_bytes].fill(0);
    let scratch_off = compact_va(scratch_gva);
    let discard_off = compact_va(discard_gva);
    let pages = (block_gvas.len() * pages_per_blk) as u32;
    let max_pages = (capacity * pages_per_blk) as u32;
    let normal_pages = (normal_blocks * pages_per_blk) as u32;

    for (idx, &bva) in block_gvas.iter().enumerate() {
        put_u32(out, blocks_off + idx * 8, (compact_va(bva) / 0x8000) as u32);
    }
    encode_sksm_pb_page_list(out, layout, block_gvas);

    let stats_va = fw_va + (control_off + 0x40) as u64;
    for idx in 0..SKSM_PB_SCENES {
        let at = scenes_off + idx * 0x80;
        let m_off = (idx * metric_stride) as u64;
        wr!(out;
            q at => metrics_client + m_off, q at + 0x08 => metrics_fw + m_off,
            q at + 0x28 => scratch_off + ((idx % scratch_slots) * scratch_stride) as u64,
            q at + 0x40 => stats_va,
        );
    }
    put_u64(out, scenes_off + SKSM_PB_FIRST_SCENE * 0x80 + 0x4c, 1);

    wr!(out;
        d control_off => block_gvas.len() as u32, d control_off + 0x04 => block_gvas.len() as u32,
        d control_off + 0x60 => 1,
    );

    wr!(out;
        d 0x0c => buffer_id, q 0x20 => fw_va + pages_off as u64, q 0x28 => page_list_client,
        d 0x30 => page_bytes as u32, d 0x34 => pages, d 0x38 => capacity as u32,
        d 0x3c => block_gvas.len() as u32, q 0x44 => fw_va + blocks_off as u64,
        q 0x4c => fw_va + control_off as u64, d 0x54 => pages.saturating_sub(1),
        d 0x58 => block_bytes, q 0x64 => fw_va + counter_off as u64, d 0x7c => max_pages,
        d 0x80 => normal_pages, q 0x84 => discard_off,
    );
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_sksm_render_kick_entry(
    dst: &mut [u8], is_m5: bool, is_frag: bool, qid: u32, prio: u8, ts: u64, parent_ts: u64,
    extra_deps: &[(u32, u64, u64)], desc_fw_va: u64, desc_low_va: u64, queue_va: u64,
    qos_slot: u32, reg_ckpts: [Option<(u64, u8)>; 4], g17d: bool, ancestor: Option<u64>,
    scs: bool,
) {
    let default_parent_class = if is_frag { 3 } else { 1 };
    encode_sksm_render_kick_entry_with_parent_class(
        dst,
        is_m5,
        is_frag,
        qid,
        prio,
        ts,
        parent_ts,
        default_parent_class,
        extra_deps,
        desc_fw_va,
        desc_low_va,
        queue_va,
        qos_slot,
        reg_ckpts,
        g17d,
        ancestor,
        scs,
    );
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_sksm_render_kick_entry_with_parent_class(
    dst: &mut [u8],
    is_m5: bool,
    is_frag: bool,
    qid: u32,
    prio: u8,
    ts: u64,
    parent_ts: u64,
    parent_class: u64,
    extra_deps: &[(u32, u64, u64)],
    desc_fw_va: u64,
    desc_low_va: u64,
    queue_va: u64,
    qos_slot: u32,
    reg_ckpts: [Option<(u64, u8)>; 4],
    g17d: bool,
    ancestor: Option<u64>,
    scs: bool,
) {
    dst[..0x200].fill(0);
    let header =
        (ts << 2) | (u64::from(qid) << 42) | ((u64::from(prio)) << 59) | (u64::from(scs) << 61);
    wr!(dst; q 0x000 => header, q 0x010 => desc_fw_va, q 0x018 => queue_va);

    let mut dep_count: u32 = 0;
    let mut dep_types: u64 = 0;
    for &(dep_qid, dep_ts, m5_class) in extra_deps.iter().take(30) {
        put_u64(dst, 0x028 + (dep_count as usize) * 8, dep_ts | (u64::from(dep_qid) << 40));
        if is_m5 {
            dep_types |= (m5_class & 3) << (dep_count * 2);
        }
        dep_count += 1;
    }
    put_u64(dst, 0x028 + (dep_count as usize) * 8, parent_ts | (u64::from(qid) << 40));
    if is_m5 {
        dep_types |= (parent_class & 3) << (dep_count * 2);
    }
    dep_count += 1;
    if let (true, Some(ts)) = (is_m5 && is_frag && g17d, ancestor) {
        put_u64(dst, 0x028 + (dep_count as usize) * 8, ts | (u64::from(qid) << 40));
        dep_types |= 1 << (dep_count * 2);
        dep_count += 1;
    }

    let dep_mask = (1u64 << dep_count) - 1;
    let qos_class = if is_frag { SKSM_FS_QOS_CLASS } else { SKSM_TA_QOS_CLASS };
    let dep_ctrl =
        dep_mask | (u64::from(qos_slot) << 32) | (u64::from(qos_class) << 40) | (0xffffu64 << 48);
    put_u64(dst, 0x020, dep_ctrl);

    if is_m5 && !is_frag && g17d {
        put_u64(dst, 0x140, 1u64 << 62);
    }

    for (i, binding) in reg_ckpts.iter().enumerate() {
        if let Some((off, ckpt)) = *binding {
            let va = desc_low_va + off;
            let word = (va >> 5) | ((u64::from(ckpt)) << 43);
            put_u64(dst, 0x150 + i * 8, word);
        }
    }
    put_u64(dst, 0x178, 0x003f_ffff_ffff_ffff);
    if is_m5 {
        put_u64(dst, 0x180, dep_types);
    }
}

pub(crate) struct SksmRenderArgs<'a> {
    pub(crate) pkt: &'a uapi::drm_aurora_pkt_render,
    pub(crate) usc_exec_base: u64,
    pub(crate) context_id: u32,
    pub(crate) context_generation: u8,
    pub(crate) pb_slot: u32,
    pub(crate) cluster_affinity: u32,
    pub(crate) fl_slot: u32,
    pub(crate) fl_ctrl_va: u64,
    pub(crate) kick_record_va: u64,
    pub(crate) pb_va: u64,
    pub(crate) scene_va: u64,
    pub(crate) scene_end_va: u64,
    pub(crate) pm_scratch: u64,
    pub(crate) pm_metric: u64,
    pub(crate) tilemap_va: u64,
    pub(crate) layermeta_va: u64,
    pub(crate) heapmeta_va: u64,
    pub(crate) tpc_va: u64,
    pub(crate) tpc_size: u64,
    pub(crate) gtp_va: [u64; 8],
    pub(crate) deflake_va: u64,
    pub(crate) ta_status_va: u64,
    pub(crate) fs_status_va: u64,
    pub(crate) fs_status_fw_va: u64,
    pub(crate) aux_fb_va: u64,
    pub(crate) ta_usage_fw_va: u64,
    pub(crate) fs_usage_fw_va: u64,
    pub(crate) timestamp_va: u64,
    pub(crate) ta_qid: u32,
    pub(crate) render_channel: u32,
    pub(crate) fs_qid: u32,
    pub(crate) ta_desc_low_va: u64,
    pub(crate) fs_desc_low_va: u64,
    pub(crate) ta_stamp_va: u64,
    pub(crate) ta_aux_stamp_va: u64,
    pub(crate) fs_stamp_va: u64,
    pub(crate) fs_aux_stamp_va: u64,
    pub(crate) ordinal: u64,
    pub(crate) ta_kick_ts: u64,
    pub(crate) fs_kick_ts: u64,
    pub(crate) pass_seq: u8,
    pub(crate) stamp_val: u32,
    pub(crate) sgx_2104: u32,
    pub(crate) sgx_210c: u32,
    pub(crate) num_clusters: u32,
    pub(crate) fragment_busy: bool,
    /// M5 fragment pipeline control written to register `0x0a741` (`0` paired with
    /// full-completion class-1 self-parent, `3` paired with pipelined class-3 self-parent).
    pub(crate) fs_aux_control: u64,
    pub(crate) ta_notify: bool,
    pub(crate) work_state_word: u32,
    pub(crate) ta_ids: u64,
    pub(crate) fs_ids: u64,
    pub(crate) stages: [crate::resources::StagePlan; 2],
    pub(crate) g17d: bool,
    pub(crate) j813: bool,
    pub(crate) g17p_regs: bool,
    pub(crate) mesh_class: u8,
    pub(crate) mesh_storage: u64,
    pub(crate) ray: [crate::rt::StageRay; 2],
}

pub(crate) const fn m5_tiling_usage_hint(mesh_class: u8) -> u64 {
    match mesh_class {
        crate::resources::MESH_CLASS_NONE => 0xc0c0,
        crate::resources::MESH_CLASS_MESH => 0x1_0ac0,
        _ => 0x1_2b40,
    }
}

const fn ptc_control(maximum: u32) -> u64 {
    let maximum = if maximum == 0 { 0x60 } else { maximum };
    ((maximum as u64) << 32) | 0x40_0020
}

struct SksmRenderPassDerived {
    tiles_x: u64,
    tiles_y: u64,
    region_size: u64,
    macro_tiles: u64,
    utile_slots: u64,
    x_blocks_9: u64,
    y_blocks_9: u64,
    x_blocks_10: u64,
    y_blocks_10: u64,
    screen: u64,
    pixels: u64,
    macro_size: u64,
    utile_config: u64,
    tile_config: u64,
    layer_mode: u64,
    tib_blocks: u64,
    partial_zls_ctrl: u64,
    partial_zls_reload: u64,
    aux_fb_flags: u64,
    bg_va: u64,
    eot_va: u64,
    pbg_va: u64,
    peot_va: u64,
    stencil_clear: u32,
    samples_log2: u8,
}

impl SksmRenderPassDerived {
    fn compute(pkt: &uapi::drm_aurora_pkt_render, usc_base: u64) -> Self {
        let w = u64::from(pkt.width_px.max(1));
        let h = u64::from(pkt.height_px.max(1));
        let layers = u64::from(pkt.layers).max(1);
        let samples = u64::from(pkt.samples);
        let samples_log2 = (samples as u32).ilog2().min(3) as u8;
        let uw = if pkt.utile_width_px == 16 { 16u64 } else { 32u64 };
        let uh = if pkt.utile_height_px == 16 { 16u64 } else { 32u64 };
        let sample_sz = u64::from(pkt.sample_size_bytes).max(4);
        let empty = (pkt.render_flags
            & uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_PROCESS_EMPTY_TILES)
            != 0;
        let few = (pkt.render_flags
            & uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_FEW_PRIMITIVES)
            != 0;
        let dbias_int =
            (pkt.render_flags & uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_DBIAS_IS_INT) != 0;

        let tiles_x = w.div_ceil(32);
        let tiles_y = h.div_ceil(32);
        let utiles_x = 32 / uw;
        let utiles_y = 32 / uh;
        let utiles = utiles_x * utiles_y;
        let mtile_x = align_up(tiles_x.div_ceil(4), 4);
        let mtile_y = align_up(tiles_y.div_ceil(4), 4);
        let macro_tiles = mtile_x * mtile_y;

        let utile_config = ((uw / 16) << 12) | ((uh / 16) << 14) | u64::from(samples_log2);
        let mut tile_config: u64 = 0x280;
        let mut layer_mode: u64 = (1 << 15) | (layers - 1);
        if layers > 1 {
            tile_config |= 1;
            layer_mode |= (1 << 14) | if empty { 1 << 13 } else { 1 << 12 };
        }
        if empty {
            tile_config |= 1 << 16;
        }
        let tib_blocks = (sample_sz * uw * uh * (1u64 << samples_log2)).div_ceil(2048);

        let mut pz = pkt.zls_ctrl & !((1 << 6) | (1 << 8) | (0xfu64 << 56));
        if pkt.depth_base != 0 {
            pz |= 1 << 19;
        }
        if pkt.depth_comp_base != 0 {
            pz |= 1 << 6;
        }
        if pkt.stencil_base != 0 {
            pz |= 1 << 18;
        }
        if pkt.stencil_comp_base != 0 {
            pz |= 1 << 8;
        }
        let mut pr = pz;
        if pkt.depth_base != 0 {
            pr |= 1 << 15;
        }
        if pkt.stencil_base != 0 {
            pr |= 1 << 14;
        }

        let mut aux_fb_flags: u64 = 0xc000;
        if dbias_int {
            aux_fb_flags |= 1 << 18;
        }
        if few {
            aux_fb_flags |= 1;
        }

        let stencil_clear = isp_bgobjvals(pkt);

        Self {
            tiles_x,
            tiles_y,
            region_size: (5 * macro_tiles * utiles).div_ceil(4),
            macro_tiles,
            utile_slots: 2 * macro_tiles * utiles,
            x_blocks_9: (3 * mtile_x) | ((2 * mtile_x) << 9) | (mtile_x << 18),
            y_blocks_9: (3 * mtile_y) | ((2 * mtile_y) << 9) | (mtile_y << 18),
            x_blocks_10: (3 * mtile_x) | ((2 * mtile_x) << 10) | (mtile_x << 20),
            y_blocks_10: (3 * mtile_y) | ((2 * mtile_y) << 10) | (mtile_y << 20),
            screen: ((tiles_y - 1) << 12) | (tiles_x - 1),
            pixels: (w - 1) | ((h - 1) << 16),
            macro_size: (mtile_y * utiles_y) | ((mtile_x * utiles_x) << 16),
            utile_config,
            tile_config,
            layer_mode,
            tib_blocks,
            partial_zls_ctrl: pz,
            partial_zls_reload: pr,
            aux_fb_flags,
            bg_va: usc_base.wrapping_add(u64::from(pkt.bg.usc_offset & !7)),
            eot_va: usc_base.wrapping_add(u64::from(pkt.eot.usc_offset & !7)),
            pbg_va: usc_base.wrapping_add(u64::from(pkt.partial_bg.usc_offset & !7)),
            peot_va: usc_base.wrapping_add(u64::from(pkt.partial_eot.usc_offset & !7)),
            stencil_clear,
            samples_log2,
        }
    }
}

const TA_NOTIFY_STRIDE: u64 = 4;

pub(crate) const fn ta_notify_for_depth(
    ordinal: u64, in_flight: usize, batch_renders: u16, backlog: usize, depth: usize,
) -> bool {
    if ordinal == 0 || in_flight == 0 {
        return true;
    }
    if batch_renders <= 1 || depth < 2 {
        return false;
    }
    let floor = depth / 2;
    let deep_batch =
        (batch_renders as usize) > floor || in_flight.saturating_add(backlog) > depth;
    deep_batch
        && in_flight >= floor
        && (ordinal % TA_NOTIFY_STRIDE == 0 || in_flight.saturating_add(1) >= depth)
}

pub(crate) type KickSlots = [Option<(u64, u8)>; 4];

pub(crate) const fn v25g83_deflake_offsets(clusters: u32) -> (u64, u64) {
    if clusters >= 4 {
        (0x140, 0xfc0)
    } else {
        (0xa0, 0x820)
    }
}

pub(crate) const fn v25g83_ta_segment_words(clusters: u32, ta_mode_1: bool) -> (u64, u64, u64) {
    if ta_mode_1 {
        (1, 0, 0x3c)
    } else if clusters >= 4 {
        (0x28_0540, 4, 28 + 16 * (clusters as u64))
    } else {
        (0x20_0440, 4, 0x3c)
    }
}

pub(crate) fn encode_sksm_render_g17p(
    ta: &mut [u8],
    fs: &mut [u8],
    a: &SksmRenderArgs<'_>,
) -> (KickSlots, KickSlots) {
    encode_sksm_render_hal200::<false>(ta, fs, a, false)
}

#[cfg(CONFIG_KUNIT = "y")]
pub(crate) fn encode_sksm_render_v25g83(
    ta: &mut [u8],
    fs: &mut [u8],
    a: &SksmRenderArgs<'_>,
) -> (KickSlots, KickSlots) {
    encode_sksm_render_hal200::<true>(ta, fs, a, false)
}

pub(crate) fn encode_sksm_render_v25g83_with(
    ta: &mut [u8],
    fs: &mut [u8],
    a: &SksmRenderArgs<'_>,
    ta_mode_1: bool,
) -> (KickSlots, KickSlots) {
    encode_sksm_render_hal200::<true>(ta, fs, a, ta_mode_1)
}

#[inline(always)]
fn encode_sksm_render_hal200<const V25G83: bool>(
    ta: &mut [u8],
    fs: &mut [u8],
    a: &SksmRenderArgs<'_>,
    ta_mode_1: bool,
) -> (KickSlots, KickSlots) {
    let p = a.pkt;
    let mut d = SksmRenderPassDerived::compute(p, a.usc_exec_base);
    if V25G83 {
        d.aux_fb_flags &= !1;
    }
    ta[..0x9c0].fill(0);
    fs[..0x2240].fill(0);

    let key = (u64::from(a.context_id) << 8) | u64::from(a.work_state_word & 0x3f);
    let tilemap = compact_va(a.tilemap_va);
    let layermeta = compact_va(a.layermeta_va);
    let heapmeta = compact_va(a.heapmeta_va) | (1u64 << 63);
    let tpc = compact_va(a.tpc_va);
    let deflake = compact_va(a.deflake_va) & 0xffff_ffff;
    let (aux_off, stream_off) = if V25G83 {
        v25g83_deflake_offsets(a.num_clusters)
    } else {
        (0x20, 0x2a0)
    };
    let deflake_aux = compact_va(a.deflake_va + aux_off) & 0xffff_ffff;
    let deflake_stream = compact_va(a.deflake_va + stream_off) & 0xffff_ffff;
    let vdm = compact_va(p.vdm_ctrl_stream_base);
    let [ta_rt, fs_rt] = a.ray;
    let ta_scs = u16::from(ta_rt.scratch.enabled());
    let fs_scs = u16::from(fs_rt.scratch.enabled());
    let ta_ift = ta_rt.tables.gen1_words();
    let fs_ift = fs_rt.tables.gen1_words();

    let ta_first = (if V25G83 { 81 } else { 71 }) + ta_scs;
    wr!(ta;
        d 0x000 => 0, q 0x004 => a.ordinal.wrapping_mul(2).wrapping_add(1),
        d 0x00c => a.context_id, q 0x010 => a.kick_record_va, d 0x018 => a.pb_slot,
        q 0x020 => a.pb_va, q 0x028 => a.scene_va, q 0x030 => a.scene_end_va, w 0x038 => ta_first,
        w 0x03a => ta_first + 2, w 0x03c => ta_first + 2,
        d 0x048 => (a.ordinal as u32).wrapping_add((a.ordinal / 2) as u32),
    );

    {
        let mut rw = RegWriter::new(ta, 0x060);
        if !V25G83 {
            rw.push(0x01748, 1);
        }
        if ta_scs != 0 {
            rw.push(0x017d9, 1);
        }
        regs!(rw; 0x10141 => 0x200, 0x1c039 => tilemap, 0x1c9c8 => tilemap);
        if V25G83 {
            let gtp1 = compact_va(a.gtp_va[1]);
            regs!(rw; 0x1c041 => gtp1, 0x1c9d0 => gtp1);
        }
        regs!(rw;
            0x1c0a1 => tpc, 0x1c031 => heapmeta, 0x1c9c0 => heapmeta,
            0x1c051 => 0x003a_0012_006b_0003, 0x1c061 => 1, 0x10149 => d.utile_config,
            0x10139 => p.ppp_multisamplectl, 0x10111 => deflake_stream, 0x1c9b0 => deflake_stream,
            0x10119 => deflake_aux, 0x1c9b8 => deflake_aux, 0x1c958 => 1,
            0x1c950 => deflake | (1u64 << 50), 0x1c930 => 0, 0x1c880 => vdm,
        );
        let (seg_ctrl, seg_idx, free_pages) = v25g83_ta_segment_words(a.num_clusters, ta_mode_1);
        if V25G83 {
            regs!(rw;
                0x1c948 => compact_va(a.gtp_va[4]), 0x1c888 => compact_va(a.gtp_va[5]),
                0x1c890 => seg_ctrl, 0x1c918 => seg_idx,
            );
        }
        regs!(rw; 0x1c079 => layermeta, 0x1c9d8 => layermeta);
        if V25G83 {
            let gtp2 = if p.layers > 1 { compact_va(a.gtp_va[2]) } else { 0 };
            let gtp6 = compact_va(a.gtp_va[6]) & !127;
            regs!(rw;
                0x1c089 => gtp2, 0x1c9e0 => gtp2, 0x16c41 => gtp6, 0x1ca40 => gtp6,
                0x1c9a8 => free_pages, 0x1c920 => compact_va(a.gtp_va[7]),
            );
        }
        regs!(rw;
            0x10151 => 0, 0x1c199 => 0, 0x1c1a1 => 0, 0x1c1a9 => 0, 0x1c1b1 => 0, 0x1c1b9 => 0,
            0x1c8f8 => 0x8860, 0x1c0b1 => d.region_size, 0x1c850 => d.region_size,
            0x10131 => if V25G83 { 0x88 } else { p.ppp_multisamplectl }, 0x10121 => p.ppp_ctrl,
            0x10129 => d.pixels, 0x101b9 => d.screen, 0x1c069 => d.x_blocks_9,
            0x1c071 => d.y_blocks_9, 0x1c081 => d.macro_tiles, 0x1c0a9 => d.utile_slots,
            0x10171 => 0x100, 0x10169 => d.layer_mode, 0x0a309 => 0, 0x1c8e0 => u64::MAX,
            0x1c8e8 => u64::MAX, 0x1c898 => 0, 0x101e1 => 0x1c, 0x1c9e8 => d.layer_mode & 0x47ff,
            0x1a099 => ta_ift[0], 0x1a0a1 => ta_ift[1], 0x1a069 => ta_ift[2],
            0x1a071 => ta_ift[3], 0x1a0c9 => ta_ift[4], 0x1a0d1 => ta_ift[5],
            0x101c9 => ta_rt.scratch.size_word(),
            0x0d471 => ta_rt.scratch.tail_word(crate::rt::G17P_TAIL),
            0x1a0f1 => ta_rt.scratch.stack_word(), 0x10799 => ta_rt.scratch.window_word(),
            0x1c830 => u64::from(a.pb_slot), 0x1ca30 => a.pm_scratch, 0x16c39 => a.pm_scratch,
            0x1c910 => a.pm_metric, 0x0a5a1 => 0x0060_0040_0020, 0x0d419 => 0x0002_0000_0001,
            0x1ca10 => a.ta_ids, 0x014a1 => a.ta_ids, 0x0a349 => a.ta_ids, 0x10209 => key,
            0x1c9f0 => key, 0x14320 => key, 0x14308 => u64::from(a.fl_slot),
            0x14318 => a.ta_status_va | 1,
        );
        if !V25G83 {
            rw.push(0x01740, 1);
        }
        regs!(rw; 0x1c880 => deflake_stream, 0x1c898 => 1);
        rw.finish_hal200(a.ta_desc_low_va);
    }

    wr!(ta;
        q 0x780 => a.tpc_va, q 0x788 => a.tpc_size, d 0x79c => a.fs_qid, d 0x7a0 => a.stamp_val,
        d 0x7a4 => u32::from(!V25G83 && a.fragment_busy),
        q 0x7a8 => a.fs_kick_ts & 0x00ff_ffff_ffff, b 0x7b0 => a.pass_seq, b 0x7b1 => a.pass_seq,
        d 0x7d6 => deflake_stream as u32, d 0x86e => (a.ta_ids >> 32) as u32, d 0x876 => u32::MAX,
        q 0x87a => p.sampler_heap, d 0x882 => p.sampler_count,
        d 0x886 => sampler_max(p.sampler_count), d 0x892 => u32::from(!V25G83),
        q 0x8a6 => a.ta_stamp_va, q 0x8ae => a.ta_aux_stamp_va, d 0x8b6 => a.stamp_val,
        d 0x8ba => a.ta_qid, d 0x8c2 => u32::from(a.ta_notify),
        q 0x8c6 => (a.ta_kick_ts & 0x00ff_ffff_ffff) | (u64::from(a.pass_seq) << 40),
        q 0x8ce => a.ta_ids & 0xffff_ffff, d 0x8d6 => a.ordinal as u32, q 0x8fe => a.timestamp_va,
        b 0x932 => if V25G83 { 79 + ta_scs as u8 } else { 0x44 }, q 0x934 => a.fl_ctrl_va,
        b 0x93c => 1,
    );
    if a.ordinal == 0 {
        wr!(ta; b 0x93e => 0xd0, b 0x93f => 0x91);
    }
    wr!(ta; q 0x945 => a.ta_status_va, b 0x94d => a.context_generation);

    let fs_first = (if V25G83 { 87 } else { 86 }) + fs_scs;
    let mut tile_state = (if V25G83 { 0x36011 } else { 0x3717f })
        | (1u64 << 37)
        | ((d.utile_config & 0xf000) << 28)
        | ((d.tiles_x - 1) << 44)
        | ((d.tiles_y - 1) << 53);
    if p.layers > 1 {
        tile_state |= 1u64 << 32;
    }

    wr!(fs;
        d 0x000 => 1, q 0x004 => a.ordinal.wrapping_mul(2), d 0x00c => a.context_id,
        q 0x020 => a.kick_record_va, q 0x028 => a.pb_va, q 0x030 => a.scene_va,
        q 0x038 => a.scene_end_va, q 0x040 => a.tilemap_va, q 0x048 => p.ppp_multisamplectl,
        d 0x050 => 1u32 << d.samples_log2, d 0x054 => d.macro_size as u32,
        d 0x068 => p.isp_merge_upper_x, d 0x06c => p.isp_merge_upper_y,
        q 0x078 => d.tiles_x * d.tiles_y, w 0x080 => fs_first, w 0x082 => fs_first + 1,
        w 0x084 => fs_first + 1, w 0x088 => fs_first + if V25G83 { 4 } else { 3 },
        b 0x090 => a.pass_seq,
    );

    {
        let mut rw = RegWriter::new(fs, 0x0a0);
        rw.push(0x01739, 1);
        if fs_scs != 0 {
            rw.push(0x017d9, 1);
        }
        regs!(rw;
            0x10009 => d.utile_config, 0x15379 => p.eot.rsrc_spec, 0x15381 => d.eot_va,
            0x15369 => p.bg.rsrc_spec, 0x15371 => d.bg_va,
            0x15131 => u64::from(p.isp_merge_upper_x), 0x15139 => u64::from(p.isp_merge_upper_y),
            0x100a1 => 0, 0x15069 => 0, 0x15071 => 0, 0x16058 => 0,
            0x10019 => p.ppp_multisamplectl, 0x100b1 => d.macro_size, 0x16030 => d.macro_size,
            0x100d9 => d.screen, 0x0a301 => 0, 0x10791 => fs_rt.scratch.window_word() | (1 << 9),
            0x16098 => a.heapmeta_va, 0x15109 => p.isp_scissor_base, 0x15101 => p.isp_dbias_base,
            0x15021 => d.aux_fb_flags,
            0x15211 => (u64::from(p.height_px) << 32) | u64::from(p.width_px),
            0x15049 => 0x10_0000, 0x10051 => d.tib_blocks, 0x15321 => u64::from(p.isp_zls_pixels),
            0x15301 => u64::from(p.depth_clear_value), 0x15309 => u64::from(d.stencil_clear),
            0x15311 => p.isp_oclqry_base, 0x15319 => p.zls_ctrl, 0x15349 => 0x0404_0404,
            0x15351 => 0, 0x15329 => p.depth_base, 0x15331 => p.depth_base,
            0x15339 => p.stencil_base, 0x15341 => p.stencil_base, 0x15231 => 0, 0x15221 => 0,
            0x15239 => 0, 0x15229 => 0, 0x15401 => u64::from(p.depth_stride_bytes),
            0x15421 => u64::from(p.depth_stride_bytes),
            0x15409 => u64::from(p.stencil_stride_bytes),
            0x15429 => u64::from(p.stencil_stride_bytes), 0x153c1 => p.depth_comp_base,
            0x15411 => u64::from(p.depth_comp_stride_bytes), 0x153c9 => p.depth_comp_base,
            0x15431 => u64::from(p.depth_comp_stride_bytes), 0x153d1 => p.stencil_comp_base,
            0x15419 => u64::from(p.stencil_comp_stride_bytes), 0x153d9 => p.stencil_comp_base,
            0x15439 => u64::from(p.stencil_comp_stride_bytes), 0x16429 => a.tilemap_va,
            0x16060 => a.layermeta_va, 0x16431 => (4 * d.region_size) << 24,
            0x10039 => d.tile_config, 0x16020 => 0, 0x16451 => 0, 0x15359 => 0, 0x100b8 => 0x8860,
            0x16461 => a.aux_fb_va, 0x16090 => a.aux_fb_va, 0x101e9 => 0x1c, 0x160a8 => 0,
            0x16068 => tile_state,
        );
        if V25G83 {
            rw.push(0x160b8, 0);
        }
        regs!(rw;
            0x1a0a9 => fs_ift[0], 0x1a0b1 => fs_ift[1], 0x1a079 => fs_ift[2],
            0x1a081 => fs_ift[3], 0x1a0d9 => fs_ift[4], 0x1a0e1 => fs_ift[5],
            0x101c1 => fs_rt.scratch.size_word(),
            0x0d469 => fs_rt.scratch.tail_word(crate::rt::G17P_TAIL),
            0x1a0f9 => fs_rt.scratch.stack_word(), 0x0a5a9 => 0x0060_0040_0020,
            0x0d429 => 0x0002_0000_0001, 0x160e0 => a.fs_ids, 0x01499 => a.fs_ids,
            0x0a341 => a.fs_ids, 0x1c838 => u64::from(a.pb_slot), 0x1ca28 => a.pm_scratch,
            0x10211 => key, 0x10420 => key, 0x14048 => u64::from(a.fl_slot),
            0x14080 => a.fs_status_va | 1, 0x01731 => 1, 0x16020 => 1, 0x16020 => 0,
        );
        if V25G83 {
            rw.push(0x160a8, 0x20);
        }
        rw.push(0x16068, 0x4_0000);
        rw.finish_hal200(a.fs_desc_low_va);
    }

    {
        let mut rw = RegWriter::new(fs, 0x7c0);
        regs!(rw;
            0x15379 => p.partial_eot.rsrc_spec, 0x15381 => d.peot_va, 0x10039 => d.tile_config,
            0x15359 => 0x20, 0x15331 => p.depth_base, 0x153c9 => p.depth_comp_base,
            0x15341 => p.stencil_base, 0x153d9 => p.stencil_comp_base,
            0x15421 => u64::from(p.depth_stride_bytes),
            0x15431 => u64::from(p.depth_comp_stride_bytes),
            0x15429 => u64::from(p.stencil_stride_bytes),
            0x15439 => u64::from(p.stencil_comp_stride_bytes), 0x15221 => 0, 0x15229 => 0,
            0x15319 => d.partial_zls_ctrl, 0x15349 => 0x0404_0404,
        );
        rw.finish_hal200(a.fs_desc_low_va);
    }

    {
        let mut rw = RegWriter::new(fs, 0xee0);
        regs!(rw;
            0x15379 => p.partial_eot.rsrc_spec, 0x15381 => d.peot_va,
            0x15369 => p.partial_bg.rsrc_spec, 0x15371 => d.pbg_va,
            0x10039 => d.tile_config & !(1u64 << 16), 0x15359 => 0x20, 0x15331 => p.depth_base,
            0x153c9 => p.depth_comp_base, 0x15341 => p.stencil_base,
            0x153d9 => p.stencil_comp_base, 0x15421 => u64::from(p.depth_stride_bytes),
            0x15431 => u64::from(p.depth_comp_stride_bytes),
            0x15429 => u64::from(p.stencil_stride_bytes),
            0x15439 => u64::from(p.stencil_comp_stride_bytes), 0x15221 => 0, 0x15229 => 0,
            0x15309 => u64::from(d.stencil_clear), 0x15329 => p.depth_base,
            0x153c1 => p.depth_comp_base, 0x15339 => p.stencil_base,
            0x153d1 => p.stencil_comp_base, 0x15319 => d.partial_zls_reload,
            0x15349 => 0x0404_0404,
        );
        rw.finish_hal200(a.fs_desc_low_va);
    }

    {
        let mut rw = RegWriter::new(fs, 0x1600);
        regs!(rw;
            0x15369 => p.partial_bg.rsrc_spec, 0x15371 => d.pbg_va,
            0x10039 => d.tile_config | (1u64 << 16), 0x15309 => u64::from(d.stencil_clear),
            0x15329 => p.depth_base, 0x153c1 => p.depth_comp_base, 0x15339 => p.stencil_base,
            0x153d1 => p.stencil_comp_base, 0x15319 => d.partial_zls_reload,
            0x15349 => 0x0404_0404,
        );
        rw.finish_hal200(a.fs_desc_low_va);
    }

    wr!(fs;
        q 0x1d20 => p.isp_dbias_base, q 0x1d30 => p.isp_scissor_base,
        q 0x1d40 => p.isp_oclqry_base, q 0x1e78 => p.bg.rsrc_spec, q 0x1e80 => d.bg_va,
        q 0x1ea8 => p.partial_bg.rsrc_spec, q 0x1eb0 => d.pbg_va, d 0x1ec0 => 0x0404_0404,
        q 0x1f38 => d.tib_blocks, q 0x1f40 => d.aux_fb_flags, d 0x1f48 => p.width_px,
        d 0x1f4c => p.height_px, q 0x1f50 => 0x10_0000, q 0x1f58 => d.tile_config,
        d 0x1f78 => p.eot.rsrc_spec as u32, q 0x1f7c => d.eot_va,
        d 0x1f98 => p.partial_eot.rsrc_spec as u32, q 0x1f9c => d.peot_va,
        d 0x1fa8 => p.depth_clear_value, q 0x1fac => (d.tib_blocks << 33) | 0x300,
    );

    wr!(fs;
        d 0x2104 => a.sgx_2104, d 0x2108 => (a.fs_ids >> 32) as u32, d 0x210c => a.sgx_210c,
        d 0x2110 => u32::MAX, d 0x2124 => 1, d 0x2128 => 1, q 0x2140 => a.fs_stamp_va,
        q 0x2148 => a.fs_aux_stamp_va, d 0x2150 => a.stamp_val, d 0x2154 => a.fs_qid,
        d 0x215c => u32::from(!V25G83 || a.ordinal == 0),
        q 0x2160 => (a.fs_kick_ts & 0x00ff_ffff_ffff) | (u64::from(a.pass_seq) << 40),
        q 0x2168 => a.fs_ids & 0xffff_ffff, d 0x2170 => a.ordinal as u32,
        q 0x2198 => a.timestamp_va, q 0x21a0 => a.timestamp_va + 8,
        b 0x21cc => if V25G83 { 84 + fs_scs as u8 } else { 0x53 }, q 0x21ce => a.fl_ctrl_va,
        b 0x21d6 => 1, q 0x21d7 => a.fs_status_va, q 0x21df => a.fs_status_fw_va,
        b 0x21e7 => a.context_generation, b 0x2208 => 1, b 0x220c => 1, b 0x222d => 1,
    );

    (
        [Some((0x060, ta_first as u8)), None, None, None],
        [
            Some((0x0a0, fs_first as u8)),
            Some((0x7c0, 16)),
            Some((0xee0, 23)),
            Some((0x1600, 10)),
        ],
    )
}

pub(crate) struct SksmRenderDynamic {
    pub(crate) ta_sequence: u64,
    pub(crate) fs_sequence: u64,
    pub(crate) ta_ordinal_term: u32,
    pub(crate) tilemap: u64,
    pub(crate) heapmeta: u64,
    pub(crate) ta_layermeta: u64,
    pub(crate) fs_layermeta: u64,
    pub(crate) deflake: u64,
    pub(crate) deflake_aux: u64,
    pub(crate) deflake_stream: u64,
    pub(crate) vdm: u64,
    pub(crate) key: u64,
    pub(crate) ta_completion: u64,
    pub(crate) fs_completion: u64,
    pub(crate) sampler_max: u32,
    pub(crate) tail_descriptor: u64,
    pub(crate) bg_va: u64,
    pub(crate) eot_va: u64,
    pub(crate) pbg_va: u64,
    pub(crate) peot_va: u64,
    pub(crate) stencil_word: u64,
    pub(crate) zs_clear: u64,
}

impl SksmRenderDynamic {
    pub(crate) fn new(a: &SksmRenderArgs<'_>, is_m5: bool) -> Self {
        Self::with(a, &SksmRenderPassDerived::compute(a.pkt, a.usc_exec_base), is_m5)
    }

    fn with(a: &SksmRenderArgs<'_>, d: &SksmRenderPassDerived, is_m5: bool) -> Self {
        let p = a.pkt;
        let (deflake_base, deflake_aux, deflake_stream) = if is_m5 {
            let (aux_off, stream_off): (u64, u64) = match a.num_clusters.max(1) {
                4 => (0x140, 0xfc0),
                8.. => (0x240, 0x1c40),
                _ => (0xc0, 0x980),
            };
            let base = compact_va(a.deflake_va);
            (base, base + aux_off, base + stream_off)
        } else {
            (
                compact_va(a.deflake_va) & 0xffff_ffff,
                compact_va(a.deflake_va + 0x20) & 0xffff_ffff,
                compact_va(a.deflake_va + 0x2a0) & 0xffff_ffff,
            )
        };
        let layermeta = if is_m5 && p.layers == 1 { a.heapmeta_va } else { a.layermeta_va };
        let completion = |ts: u64| (ts & 0x00ff_ffff_ffff) | (u64::from(a.pass_seq) << 40);
        let stencil_word = u64::from(if is_m5 { d.stencil_clear | 0x300 } else { d.stencil_clear });
        Self {
            ta_sequence: a.ordinal.wrapping_mul(2).wrapping_add(1),
            fs_sequence: a.ordinal.wrapping_mul(2),
            ta_ordinal_term: (a.ordinal as u32).wrapping_add((a.ordinal / 2) as u32),
            tilemap: compact_va(a.tilemap_va),
            heapmeta: compact_va(a.heapmeta_va) | (1u64 << 63),
            ta_layermeta: compact_va(layermeta),
            fs_layermeta: layermeta,
            deflake: deflake_base | (1u64 << 50),
            deflake_aux,
            deflake_stream,
            vdm: compact_va(p.vdm_ctrl_stream_base),
            key: (u64::from(a.context_id) << 8) | u64::from(a.work_state_word & 0x3f),
            ta_completion: completion(a.ta_kick_ts),
            fs_completion: completion(a.fs_kick_ts),
            sampler_max: sampler_max(p.sampler_count),
            tail_descriptor: m5_tiling_usage_hint(a.mesh_class) << 8,
            bg_va: d.bg_va,
            eot_va: d.eot_va,
            pbg_va: d.pbg_va,
            peot_va: d.peot_va,
            stencil_word,
            zs_clear: u64::from(p.depth_clear_value) | (stencil_word << 32),
        }
    }
}

pub(crate) fn encode_sksm_render_m5(
    ta: &mut [u8],
    fs: &mut [u8],
    a: &SksmRenderArgs<'_>,
) -> (KickSlots, KickSlots) {
    let p = a.pkt;
    let d = SksmRenderPassDerived::compute(p, a.usc_exec_base);
    let v = SksmRenderDynamic::with(a, &d, true);
    ta[..0x9a0].fill(0);
    fs[..0x2240].fill(0);
    if a.g17d {
        put_u32(ta, 0x892, 1);
        put_u32(fs, 0x20fc, 1);
    }

    let key = v.key;
    let ctx_token = (u64::from(a.context_id) << 58) | u64::from(a.context_generation);
    let clusters = a.num_clusters.max(1);
    let few_primitives =
        (p.render_flags & uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_FEW_PRIMITIVES) != 0;
    let groups = if few_primitives { 1 } else { clusters };
    let min_free_tvb: u64 = 32 + 16 * u64::from(clusters);
    let (seg_ctrl, seg_idx): (u64, u64) = match groups {
        1 => (1, 0),
        2 => (0x0020_0440, 4),
        4 => (0x0028_0540, 4),
        8 => (0x0030_0640, 4),
        _ => (0x0020_0440, 4),
    };
    let disp_ctrl: u64 = if a.g17p_regs {
        0x8860
    } else if clusters > 4 {
        0x10c0_88fc
    } else {
        0x10c0_8860
    };
    let frag_disp: u64 = if clusters > 4 { 0x88fc } else { 0x8860 };

    let tilemap = v.tilemap;
    let layermeta = v.ta_layermeta;
    let heapmeta = v.heapmeta;
    let tpc = compact_va(a.tpc_va);
    let gtp = |i: usize| -> u64 {
        if groups < 2 || a.gtp_va[i] == 0 {
            0
        } else {
            compact_va(a.gtp_va[i])
        }
    };
    let deflake_aux = v.deflake_aux;
    let deflake_stream = v.deflake_stream;
    let vdm = v.vdm;

    let isp_sample_ctrl: u64 = if a.g17p_regs {
        let uw = if p.utile_width_px == 16 { 16u64 } else { 32u64 };
        let uh = if p.utile_height_px == 16 { 16u64 } else { 32u64 };
        (u64::from(p.sample_size_bytes) * uw * uh * (1u64 << d.samples_log2)).div_ceil(2048)
    } else {
        let s = 1u32 << d.samples_log2;
        if s <= 1 {
            0
        } else {
            let sb = (u32::from(p.sample_size_bytes).max(8) + 7) & !7;
            let groups = sb.div_ceil(32);
            let uw = if p.utile_width_px == 16 { 16u32 } else { 32u32 };
            let uh = if p.utile_height_px == 16 { 16u32 } else { 32u32 };
            let units = (uw >> 3) * (uh >> 2) * groups;
            let v = match s {
                2 => units.max(8) >> 3,
                4 => units >> 1,
                8 => units,
                _ => 0,
            };
            let v = if s == 2 && uw == 16 && uh == 16 { v } else { v >> 1 };
            u64::from(v & 0x1f) << 16
        }
    };
    let m5_aux_flags: u64 = (if a.g17p_regs { 0xc000 } else { 0x10_c000 })
        | u64::from(
            (p.render_flags & uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_FEW_PRIMITIVES) != 0,
        )
        | (u64::from(
            (p.render_flags & uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_DBIAS_IS_INT) != 0,
        ) << 18);
    let empty_flag =
        (p.render_flags & uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_PROCESS_EMPTY_TILES) != 0;
    let m5_main_tile_cfg = d.tile_config
        | (u64::from(!empty_flag) << 17)
        | (u64::from(
            p.depth_base != 0 && ((p.zls_ctrl & (1 << 15)) != 0 || (p.zls_ctrl & (1 << 19)) == 0),
        ) << 18)
        | (u64::from(
            p.stencil_base != 0 && ((p.zls_ctrl & (1 << 14)) != 0 || (p.zls_ctrl & (1 << 18)) == 0),
        ) << 19);

    let m5_tile_state: u64 = if a.g17p_regs {
        0x3717fu64
            | (1u64 << 37)
            | ((d.utile_config & 0xf000) << 28)
            | ((d.tiles_x - 1) << 44)
            | ((d.tiles_y - 1) << 53)
            | if p.layers > 1 { 1u64 << 32 } else { 0 }
    } else {
        0x20_0003_6011
            | ((d.tiles_x - 1) << 42)
            | ((d.tiles_y - 1) << 52)
            | ((d.utile_config & 0xf000) << 26)
            | if p.layers > 1 { 1u64 << 32 } else { 0 }
    };

    let n_ta = {
        let mut rw = RegWriter::new(ta, 0x060);
        if a.j813 {
            rw.push(0x1748, 1);
        }
        regs!(rw; 0x10141 => 0x200, 0x1c039 => tilemap, 0x1c9c8 => tilemap);
        if !a.j813 {
            regs!(rw; 0x1c041 => gtp(1), 0x1c9d0 => gtp(1));
        }
        regs!(rw;
            0x1c0a1 => tpc, 0x1c031 => heapmeta, 0x1c9c0 => heapmeta,
            0x1c051 => 0x003a_0012_006b_0003, 0x1c061 => 1, 0x10149 => d.utile_config,
            0x10139 => p.ppp_multisamplectl, 0x10111 => deflake_stream, 0x1c9b0 => deflake_stream,
            0x10119 => deflake_aux, 0x1c9b8 => deflake_aux, 0x1c958 => 1, 0x1c950 => v.deflake,
            0x1c930 => 0, 0x1c880 => vdm,
        );
        if !a.j813 {
            regs!(rw;
                0x1c948 => gtp(4), 0x1c888 => gtp(5), 0x1c890 => seg_ctrl, 0x1c918 => seg_idx,
            );
        }
        regs!(rw; 0x1c079 => layermeta, 0x1c9d8 => layermeta);
        if !a.j813 {
            regs!(rw;
                0x1c089 => gtp(2), 0x1c9e0 => gtp(2), 0x16c41 => gtp(6) & !0x7f,
                0x1ca40 => gtp(6) & !0x7f, 0x1c9a8 => min_free_tvb, 0x1c920 => gtp(7) & !0x3f,
            );
        }
        regs!(rw;
            0x10151 => 0, 0x1c199 => 0, 0x1c1a1 => 0, 0x1c1a9 => 0, 0x1c1b1 => 0, 0x1c1b9 => 0,
            0x0d499 => a.stages[0].resource_flags, 0x0d419 => 0x2_0000_0001,
            0x0a5a1 => ptc_control(a.stages[0].ptc_max), 0x1c8f8 => disp_ctrl,
            0x1c0b1 => d.region_size, 0x1c850 => d.region_size,
            0x10131 => if a.g17p_regs { p.ppp_multisamplectl } else { 0x88 },
            0x10121 => p.ppp_ctrl, 0x10129 => d.pixels, 0x101b9 => d.screen,
            0x1c069 => if a.g17p_regs { d.x_blocks_9 } else { d.x_blocks_10 },
            0x1c071 => if a.g17p_regs { d.y_blocks_9 } else { d.y_blocks_10 },
            0x1c081 => d.macro_tiles, 0x1c0a9 => d.utile_slots,
        );
        if !a.g17p_regs {
            regs!(rw;
                0x1ca50 => d.screen, 0x1ca58 => d.utile_config, 0x1ca60 => 0x200,
                0x1ca70 => d.x_blocks_10, 0x1ca78 => d.y_blocks_10, 0x1ca68 => d.macro_tiles,
            );
        }
        regs!(rw;
            0x10171 => 0x100, 0x10169 => d.layer_mode, 0x1c8e0 => u64::MAX, 0x1c8e8 => u64::MAX,
            0x1c898 => if a.g17p_regs { 0 } else { 0x700 }, 0x101e1 => 0x1c,
            0x1c9e8 => d.layer_mode & 0x47ff, 0x1a099 => 0, 0x1a0a1 => 0, 0x1a069 => 0,
            0x1a071 => 0, 0x1a0c9 => 0, 0x1a0d1 => 0, 0x101c9 => 0, 0x0d471 => 0, 0x1a0f1 => 8,
            0x1a149 => 0, 0x10799 => 0x00ff_0000,
        );
        if a.mesh_storage != 0 {
            rw.push(0x1ca48, a.mesh_storage);
        }
        regs!(rw;
            0x1c830 => u64::from(a.pb_slot), 0x1ca30 => a.pm_scratch, 0x16c39 => a.pm_scratch,
            0x1c910 => a.pm_metric, 0x1ca10 => a.ta_ids, 0x014a1 => a.ta_ids, 0x0a349 => a.ta_ids,
            0x0a739 => 0, 0x10209 => key, 0x1c9f0 => key, 0x14320 => key,
            0x14308 => u64::from(a.fl_slot), 0x14318 => a.ta_status_va | 1,
        );
        if a.j813 {
            rw.push(0x1740, 1);
        }
        regs!(rw;
            0x0a739 => 0, 0x1c880 => deflake_stream,
            0x1c898 => if a.g17p_regs { 1 } else { 0x701 },
        );
        rw.count
    };
    let ta_rce = (n_ta - 3) as u16;
    wr!(ta;
        d 0x000 => 0, q 0x004 => v.ta_sequence, d 0x00c => a.context_id,
        q 0x010 => a.kick_record_va, d 0x018 => a.pb_slot, d 0x01c => a.cluster_affinity,
        q 0x020 => a.pb_va, q 0x028 => a.scene_va, q 0x030 => a.scene_end_va, w 0x038 => ta_rce,
        w 0x03a => n_ta as u16, w 0x03c => n_ta as u16,
        q 0x060 + 0x700 => a.ta_desc_low_va + 0x060, d 0x060 + 0x708 => n_ta, q 0x780 => a.tpc_va,
        q 0x788 => a.tpc_size, d 0x79c => a.fs_qid, d 0x7a0 => a.stamp_val,
        d 0x7a4 => u32::from(a.fragment_busy), q 0x7a8 => a.fs_kick_ts & 0x00ff_ffff_ffff,
        b 0x7b0 => a.pass_seq, b 0x7b1 => a.pass_seq, q 0x7d6 => deflake_stream,
        q 0x85e => if a.g17p_regs { 0 } else { 0x700 },
        d 0x86e => (a.ta_ids >> 32) as u32, d 0x876 => u32::MAX,
        d 0x89a => u32::from(
            (p.render_flags & uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_SHADER_WRITES) != 0
        ),
        q 0x8a6 => a.ta_stamp_va, q 0x8ae => a.ta_aux_stamp_va, d 0x8b6 => a.stamp_val,
        d 0x8ba => a.ta_qid, d 0x8be => a.render_channel, q 0x8c6 => v.ta_completion,
        q 0x8ce => a.ta_ids & 0xffff_ffff, q 0x8fe => a.timestamp_va,
        q 0x906 => a.timestamp_va + 8, q 0x92e => a.fl_ctrl_va,
        b 0x936 => 1, q 0x937 => v.tail_descriptor,
        q 0x93f => a.ta_usage_fw_va, q 0x947 => ctx_token,
    );

    let stencil_word = v.stencil_word;

    let n_f0 = {
        let mut rw = RegWriter::new(fs, 0x0a0);
        regs!(rw;
            0x01739 => 1, 0x10009 => d.utile_config, 0x15379 => p.eot.rsrc_spec,
            0x15381 => v.eot_va,
        );
        if !a.g17p_regs {
            regs!(rw; 0x153b1 => p.eot.rsrc_spec << 32, 0x153b9 => v.eot_va);
        }
        regs!(rw;
            0x15369 => p.bg.rsrc_spec, 0x15371 => v.bg_va,
            0x15131 => u64::from(p.isp_merge_upper_x), 0x15139 => u64::from(p.isp_merge_upper_y),
            0x100a1 => 0, 0x15069 => 0, 0x15071 => 0, 0x16058 => 0,
            0x10019 => p.ppp_multisamplectl,
            if a.g17p_regs { 0x100b1 } else { 0x16469 } => d.macro_size, 0x16030 => d.macro_size,
            if a.g17p_regs { 0x100d9 } else { 0x16471 } => d.screen,
            0x10791 => if a.g17p_regs { 0x00ff_0200 } else { 0x2000_00ff_0200 },
            0x16098 => a.heapmeta_va,
        );
        if a.g17p_regs {
            regs!(rw; 0x15109 => p.isp_scissor_base, 0x15101 => p.isp_dbias_base);
        }
        regs!(rw;
            0x15021 => m5_aux_flags,
            0x15211 => (u64::from(p.height_px) << 32) | u64::from(p.width_px),
            0x15049 => 0x10_0000, 0x10051 => isp_sample_ctrl,
            0x0d491 => a.stages[1].resource_flags, 0x0d429 => 0x2_0000_0001,
            0x0a5a9 => ptc_control(a.stages[1].ptc_max), 0x15321 => u64::from(p.isp_zls_pixels),
            0x15301 => u64::from(p.depth_clear_value), 0x15309 => stencil_word,
            0x15311 => p.isp_oclqry_base, 0x15319 => p.zls_ctrl, 0x15349 => 0x0404_0404,
            0x15351 => 0, 0x15329 => p.depth_base, 0x15331 => p.depth_base,
            0x15339 => p.stencil_base, 0x15341 => p.stencil_base, 0x15231 => 0, 0x15221 => 0,
            0x15239 => 0, 0x15229 => 0, 0x15401 => u64::from(p.depth_stride_bytes),
            0x15421 => u64::from(p.depth_stride_bytes),
            0x15409 => u64::from(p.stencil_stride_bytes),
            0x15429 => u64::from(p.stencil_stride_bytes), 0x153c1 => p.depth_comp_base,
            0x15411 => u64::from(p.depth_comp_stride_bytes), 0x153c9 => p.depth_comp_base,
            0x15431 => u64::from(p.depth_comp_stride_bytes), 0x153d1 => p.stencil_comp_base,
            0x15419 => u64::from(p.stencil_comp_stride_bytes), 0x153d9 => p.stencil_comp_base,
            0x15439 => u64::from(p.stencil_comp_stride_bytes), 0x16429 => a.tilemap_va,
            0x16060 => v.fs_layermeta, 0x16431 => (4 * d.region_size) << 24,
            0x10039 => m5_main_tile_cfg, 0x16020 => 0, 0x16451 => 0, 0x15359 => 0,
            if a.g17p_regs { 0x100b8 } else { 0x16138 } => frag_disp, 0x16461 => a.aux_fb_va,
            0x16090 => a.aux_fb_va, 0x101e9 => 0x1c,
        );
        if !a.j813 {
            rw.push(0x160a8, 0);
        }
        regs!(rw;
            0x16068 => m5_tile_state, 0x1a0a9 => 0, 0x1a0b1 => 0, 0x1a079 => 0, 0x1a081 => 0,
            0x1a0d9 => 0, 0x1a0e1 => 0, 0x101c1 => 0, 0x0d469 => 0, 0x1a0f9 => 8, 0x1a151 => 0,
            0x160e0 => a.fs_ids, 0x01499 => a.fs_ids, 0x0a341 => a.fs_ids,
            0x1c838 => u64::from(a.pb_slot), 0x1ca28 => a.pm_scratch,
            0x0a741 => if a.j813 { 0 } else { a.fs_aux_control },
            0x10211 => key, 0x10420 => key, 0x14048 => u64::from(a.fl_slot),
            0x14080 => a.fs_status_va | 1, 0x01731 => 1, 0x0a741 => 0, 0x16020 => 1,
        );
        if !a.j813 {
            rw.push(0x160a8, 0x20);
        }
        rw.push(0x16068, 0x4_0000);
        rw.finish_m5(a.fs_desc_low_va)
    };

    let mut m5_p_both = p.zls_ctrl;
    if p.depth_base != 0 {
        m5_p_both |= (1 << 15) | (1 << 19);
    }
    if p.stencil_base != 0 {
        m5_p_both |= (1 << 14) | (1 << 18);
    }
    let m5_p_store_zls =
        (m5_p_both & !((1 << 14) | (1 << 15))) | (p.zls_ctrl & ((1 << 14) | (1 << 15)));
    let m5_p_load_zls =
        (m5_p_both & !((1 << 18) | (1 << 19))) | (p.zls_ctrl & ((1 << 18) | (1 << 19)));
    let store_flag = if d.samples_log2 == 0 {
        empty_flag
    } else {
        empty_flag && (p.bg.rsrc_spec & (1 << 6)) != 0
    };
    let store_empty = store_flag || p.depth_base != 0 || p.stencil_base != 0;
    let load_empty = d.samples_log2 > 0 && empty_flag;

    let n_f1 = {
        let mut rw = RegWriter::new(fs, 0x7c0);
        regs!(rw; 0x15379 => p.partial_eot.rsrc_spec, 0x15381 => v.peot_va);
        if !a.g17p_regs {
            regs!(rw; 0x153b1 => p.partial_eot.rsrc_spec << 32, 0x153b9 => v.peot_va);
        }
        regs!(rw;
            0x10039 => ((d.tile_config | 0x20_0000) & !(1 << 16)) | (u64::from(store_empty) << 16),
            0x15331 => p.depth_base, 0x153c9 => p.depth_comp_base, 0x15341 => p.stencil_base,
            0x153d9 => p.stencil_comp_base, 0x15421 => u64::from(p.depth_stride_bytes),
            0x15431 => u64::from(p.depth_comp_stride_bytes),
            0x15429 => u64::from(p.stencil_stride_bytes),
            0x15439 => u64::from(p.stencil_comp_stride_bytes), 0x15221 => 0, 0x15229 => 0,
            0x15319 => m5_p_store_zls, 0x15349 => 0x0404_0404,
        );
        rw.finish_m5(a.fs_desc_low_va)
    };

    let n_f2 = {
        let mut rw = RegWriter::new(fs, 0xee0);
        regs!(rw; 0x15379 => p.partial_eot.rsrc_spec, 0x15381 => v.peot_va);
        if !a.g17p_regs {
            regs!(rw; 0x153b1 => p.partial_eot.rsrc_spec << 32, 0x153b9 => v.peot_va);
        }
        regs!(rw;
            0x15369 => p.partial_bg.rsrc_spec, 0x15371 => v.pbg_va,
            0x10039 => (d.tile_config & !(1 << 16)) | 0x20_0000, 0x15331 => p.depth_base,
            0x153c9 => p.depth_comp_base, 0x15341 => p.stencil_base,
            0x153d9 => p.stencil_comp_base, 0x15421 => u64::from(p.depth_stride_bytes),
            0x15431 => u64::from(p.depth_comp_stride_bytes),
            0x15429 => u64::from(p.stencil_stride_bytes),
            0x15439 => u64::from(p.stencil_comp_stride_bytes), 0x15221 => 0, 0x15229 => 0,
            0x15309 => stencil_word, 0x15329 => p.depth_base, 0x153c1 => p.depth_comp_base,
            0x15339 => p.stencil_base, 0x153d1 => p.stencil_comp_base, 0x15319 => m5_p_both,
            0x15349 => 0x0404_0404,
        );
        rw.finish_m5(a.fs_desc_low_va)
    };

    let n_f3 = {
        let mut rw = RegWriter::new(fs, 0x1600);
        regs!(rw;
            0x15369 => p.partial_bg.rsrc_spec, 0x15371 => v.pbg_va,
            0x10039 => ((d.tile_config | 0x20_0000) & !(1 << 16)) | (u64::from(load_empty) << 16),
            0x15309 => stencil_word,
        );
        if !a.g17p_regs {
            regs!(rw; 0x153b1 => p.eot.rsrc_spec << 32, 0x153b9 => v.eot_va);
        }
        regs!(rw;
            0x15329 => p.depth_base, 0x153c1 => p.depth_comp_base, 0x15339 => p.stencil_base,
            0x153d1 => p.stencil_comp_base, 0x15319 => m5_p_load_zls, 0x15349 => 0x0404_0404,
        );
        rw.finish_m5(a.fs_desc_low_va)
    };

    wr!(fs;
        d 0x000 => 1, q 0x004 => v.fs_sequence, d 0x00c => a.context_id,
        q 0x020 => a.kick_record_va, q 0x028 => a.pb_va, q 0x030 => a.scene_va,
        q 0x038 => a.scene_end_va, q 0x040 => a.tilemap_va, q 0x048 => p.ppp_multisamplectl,
        d 0x050 => 1u32 << d.samples_log2, d 0x054 => d.macro_size as u32,
        q 0x068 => u64::from(p.isp_merge_upper_x) | (u64::from(p.isp_merge_upper_y) << 32),
        d 0x078 => (d.tiles_x * d.tiles_y) as u32, w 0x080 => (n_f0 - 4) as u16,
        w 0x082 => (n_f0 - 2) as u16, w 0x084 => (n_f0 - 2) as u16, w 0x088 => n_f0 as u16,
        b 0x090 => a.pass_seq,
    );

    wr!(fs;
        q 0x1d20 => p.isp_dbias_base, q 0x1d30 => p.isp_scissor_base,
        q 0x1d40 => p.isp_oclqry_base, q 0x1d58 + 18 * 16 => p.bg.rsrc_spec,
        q 0x1d58 + 18 * 16 + 8 => v.bg_va, q 0x1d58 + 21 * 16 => p.partial_bg.rsrc_spec,
        q 0x1d58 + 21 * 16 + 8 => v.pbg_va, q 0x1d58 + 22 * 16 => p.zls_ctrl,
        q 0x1d58 + 22 * 16 + 8 => 0x0404_0404, q 0x1ec8 => p.depth_base,
        q 0x1ed0 => u64::from(p.depth_stride_bytes),
        q 0x1ed8 => u64::from(p.depth_comp_stride_bytes), q 0x1ee0 => p.depth_base,
        q 0x1ee8 => p.depth_base, q 0x1ef0 => p.depth_comp_base, q 0x1ef8 => p.stencil_base,
        q 0x1f00 => u64::from(p.stencil_stride_bytes),
        q 0x1f08 => u64::from(p.stencil_comp_stride_bytes), q 0x1f10 => p.stencil_base,
        q 0x1f18 => p.stencil_base, q 0x1f20 => p.stencil_comp_base, q 0x1f38 => isp_sample_ctrl,
        q 0x1f40 => m5_aux_flags,
        q 0x1f48 => u64::from(p.width_px) | (u64::from(p.height_px) << 32), q 0x1f50 => 0x10_0000,
        q 0x1f58 => m5_main_tile_cfg, q 0x1f74 => p.eot.rsrc_spec << 32, q 0x1f7c => v.eot_va,
        q 0x1f94 => p.partial_eot.rsrc_spec << 32, q 0x1f9c => v.peot_va, q 0x1fa8 => v.zs_clear,
        d 0x1fb0 => u32::from(p.sample_size_bytes), q 0x1fd0 => u64::from(p.isp_zls_pixels),
    );

    wr!(fs;
        d 0x2108 => (a.fs_ids >> 32) as u32, d 0x2110 => u32::MAX,
        d 0x2124 => u32::from(empty_flag), d 0x2128 => u32::from(store_flag),
        d 0x212c => u32::from(load_empty), q 0x2140 => a.fs_stamp_va,
        q 0x2148 => a.fs_aux_stamp_va, d 0x2150 => a.stamp_val, d 0x2154 => a.fs_qid,
        d 0x2158 => a.render_channel, q 0x2160 => v.fs_completion,
        q 0x2168 => a.fs_ids & 0xffff_ffff, q 0x2198 => a.timestamp_va + 16,
        q 0x21a0 => a.timestamp_va + 24, q 0x21c8 => a.fl_ctrl_va,
        b 0x21d0 => 1, q 0x21d9 => a.fs_usage_fw_va,
        q 0x21e1 => ctx_token, d 0x2209 => 1,
        b 0x220d => 1,
    );
    if a.j813 {
        /* Common 26A428/26B123 inserts 6 zero bytes before the UMA pointer in both tails. */
        ta.copy_within(0x92e..0x990, 0x934);
        ta[0x92e..0x934].fill(0);
        fs.copy_within(0x21c8..0x2233, 0x21ce);
        fs[0x21c8..0x21ce].fill(0);
    }

    (
        [Some((0x060, ta_rce as u8)), None, None, None],
        [
            Some((0x0a0, (n_f0 - 4) as u8)),
            Some((0x7c0, n_f1 as u8)),
            Some((0xee0, n_f2 as u8)),
            Some((0x1600, n_f3 as u8)),
        ],
    )
}
