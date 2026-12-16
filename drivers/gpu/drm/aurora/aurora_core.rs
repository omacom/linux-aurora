// SPDX-License-Identifier: GPL-2.0-only

//! Clean-slate, lean, lock-minimal Rust DRM GPU driver for Apple Silicon AGX
//! (G15G, G15S, G15C, G16G, G16S, G17P, G17S, and G17C).

mod abi;
mod admission;
mod chip;
mod cmd;
mod driver;
mod fence;
mod file;
mod fw;
mod gem;
mod initdata;
mod power;
mod qos;
mod queue;
mod regs;
mod resources;
mod ring;
mod rt;
mod shim;
mod sleep;
#[allow(dead_code)]
mod t6040_v26b123;
mod target;
mod template;
mod uat;
mod vm;

kernel::module_platform_driver! {
    type: driver::AuroraPlatformDriver,
    name: "drm_aurora",
    authors: ["Aurora Silicon Contributors"],
    description: "Aurora DRM GPU driver for Apple Silicon AGX",
    license: "GPL v2",
    params: {
        soft_faults: u8 {
            default: 2,
            description: "Soft fault mode (0=disabled, 1=enabled, 2=auto: enabled on G16+)",
        },
        hang_timeout_ms: u32 {
            default: 5000,
            description: "Hardware hang timeout in milliseconds",
        },
    },
}

#[kernel::macros::kunit_tests(aurora_gpu)]
mod tests {
    use super::*;
    use fw::CachedFamily;
    use kernel::init::InPlaceInit;
    use kernel::prelude::*;
    use kernel::uapi;
    use t6040_v26b123 as v;
    use target::tvb;

    macro_rules! ok {
        ($e:expr) => {
            match Value::value($e) {
                Some(v) => v,
                None => {
                    let has_value = false;
                    kernel::kunit_assert!("aurora_gpu", c"aurora_core.rs", 0, has_value);
                    return Default::default();
                }
            }
        };
    }

    #[allow(unused)]
    macro_rules! check_words {
        ($rd:ident, $b:expr; $($o:expr => $v:expr),+ $(,)?) => {
            $(kernel::kunit_assert_eq!("aurora_gpu", c"aurora_core.rs", 0, $rd($b, $o), $v);)+
        };
    }

    #[allow(unused)]
    macro_rules! eqs {
        ($($lhs:expr => $rhs:expr),+ $(,)?) => {
            $(kernel::kunit_assert_eq!("aurora_gpu", c"aurora_core.rs", 0, ($lhs), ($rhs));)+
        };
    }

    #[allow(unused)]
    macro_rules! checks {
        ($($cond:expr),+ $(,)?) => {
            $(kernel::kunit_assert!("aurora_gpu", c"aurora_core.rs", 0, $cond);)+
        };
    }

    #[allow(unused)]
    macro_rules! kbuf {
        ($len:expr) => { kbuf!($len, 0u8) };
        ($len:expr, $fill:expr) => { ok!(KVec::from_elem($fill, $len, GFP_KERNEL)) };
    }

    #[allow(unused)]
    macro_rules! stamp_slot {
        ($qid:expr) => { stamp_slot!($qid, 0) };
        ($qid:expr, $base:expr) => {
            ok!(kernel::sync::Arc::pin_init(
                fence::StampSlot::new_with_base($qid, $base, core::ptr::null_mut()),
                GFP_KERNEL,
            ))
        };
    }

    trait Value<T> { fn value(self) -> Option<T>; }
    impl<T> Value<T> for Option<T> { fn value(self) -> Option<T> { self } }
    impl<T, E> Value<T> for Result<T, E> { fn value(self) -> Option<T> { self.ok() } }

    fn wire_buf(size: usize) -> KVVec<u8> { ok!(KVVec::from_elem(0, size, GFP_KERNEL)) }
    fn rd16(b: &[u8], o: usize) -> u16 { u16::from_le_bytes(ok!(ok!(b.get(o..o + 2)).try_into())) }
    fn rd32(b: &[u8], o: usize) -> u32 { u32::from_le_bytes(ok!(ok!(b.get(o..o + 4)).try_into())) }
    fn rd64(b: &[u8], o: usize) -> u64 { u64::from_le_bytes(ok!(ok!(b.get(o..o + 8)).try_into())) }
    fn compute_checkpoints(d: &[u8]) -> [u16; 4] { [0x18, 0x1a, 0x1c, 0x1e].map(|o| rd16(d, o)) }

    #[allow(dead_code)]
    fn fw_src(
        qid: u32, ts: u64, render: bool, vm: u32, gen: u64, has_host_ts: bool,
    ) -> fence::FwSource {
        fence::FwSource { qid, ts, render, vm, gen, has_host_ts }
    }

    fn descriptor_regs(d: &[u8], start: usize, count: usize) -> KVec<(u32, u64)> {
        let mut regs = KVec::new();
        for i in 0..count {
            let off = start + 12 * i;
            ok!(regs.push((rd32(d, off), rd64(d, off + 4)), GFP_KERNEL));
        }
        regs
    }

    fn compute_args() -> cmd::SksmComputeArgs {
        cmd::SksmComputeArgs {
            desc_low_va: 0x70_0404_0000, preempt_gva: 0x11_0408_0000,
            operand_gva: 0x11_040a_0000, usage_gva: 0x11_0409_0000,
            usage_fw_va: 0xffff_fc20_0050_0000, cdm_base_va: 0x5a_fd00_0000,
            cdm_end_va: 0x5a_fd00_0200, sampler_heap_va: 0, sampler_count: 0,
            usc_exec_base: 0x100_0000_0000, work_state_va: 0xffff_fc20_0060_0000,
            work_state_word: 0, free_list_slot: 32,
            free_list_control_va: 0xffff_fc20_0070_0000,
            stamp_va: 0xffff_fc20_0080_0300, aux_stamp_va: 0xffff_fc20_0080_0308,
            status_va: [0xffff_fc20_0080_0310, 0xffff_fc20_0080_0318],
            ts_start_va: 0xffff_fc20_0090_0000, ts_end_va: 0xffff_fc20_0090_0008,
            qid: 32, channel_index: 0, context_id: 6, context_generation: 1,
            kick_ts: 1, kick_count: 0, parent_pipelined: true, stamp_val: 0x100,
            num_clusters: 2, matrix_ops: false,
            resource_control: resources::DEFAULT_RESOURCE_CONTROL,
            resource_policy: resources::DEFAULT_RESOURCE_POLICY,
            g17d: false, j813: false, g17p_regs: false, ray: rt::ComputeRay::default(),
        }
    }

    fn render_args(pkt: &uapi::drm_aurora_pkt_render) -> cmd::SksmRenderArgs<'_> {
        cmd::SksmRenderArgs {
            pkt, usc_exec_base: 0x100_0000_0000, context_id: 6, context_generation: 1,
            pb_slot: 2, cluster_affinity: 0, fl_slot: 129,
            fl_ctrl_va: 0xffff_fc20_0030_0000, kick_record_va: 0xffff_fc20_0031_0000,
            pb_va: 0xffff_fc20_0032_0000, scene_va: 0xffff_fc20_0032_0480,
            scene_end_va: 0xffff_fc20_0032_2c00, pm_scratch: 0x0204_0040,
            pm_metric: 0x0202_0041, tilemap_va: 0x10_0210_0000, layermeta_va: 0x10_0210_1000,
            heapmeta_va: 0x10_0210_2000, tpc_va: 0x10_0218_0000, tpc_size: 0x4000,
            gtp_va: [0; 8], deflake_va: 0x10_0208_0000, ta_status_va: 0x10_0208_4000,
            fs_status_va: 0x10_0208_8000, fs_status_fw_va: 0xffff_fc20_0033_8000,
            aux_fb_va: 0x10_0208_c000, ta_usage_fw_va: 0xffff_fc20_0033_4000,
            fs_usage_fw_va: 0xffff_fc20_0033_8000, timestamp_va: 0xffff_fc20_0034_0000,
            ta_qid: 0, render_channel: 0, fs_qid: 1,
            ta_desc_low_va: 0x71_0008_0000, fs_desc_low_va: 0x71_0008_4000,
            ta_stamp_va: 0xffff_fc20_0035_0300, ta_aux_stamp_va: 0xffff_fc20_0035_0308,
            fs_stamp_va: 0xffff_fc20_0036_0300, fs_aux_stamp_va: 0xffff_fc20_0036_0308,
            ordinal: 0, ta_kick_ts: 0x100, fs_kick_ts: 0x100, pass_seq: 0,
            stamp_val: 0x100, sgx_2104: 0, sgx_210c: 0, num_clusters: 1,
            fragment_busy: false, fs_aux_control: 3, ta_notify: true, work_state_word: 0x40,
            ta_ids: 0x5_0000_0007, fs_ids: 0x5_0000_0006,
            stages: resources::RENDER_DEFAULT_STAGES, g17d: false, j813: false, g17p_regs: false,
            mesh_class: resources::MESH_CLASS_NONE, mesh_storage: 0,
            ray: [rt::StageRay::default(); 2],
        }
    }

    const VM_RO: u32 = uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_READ;
    const VM_RW: u32 = VM_RO | uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_WRITE;
    const VM_CA: u32 = uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_CACHED;

    fn pkt_hdr(type_: u16, size_bytes: usize) -> uapi::drm_aurora_pkt_hdr {
        uapi::drm_aurora_pkt_hdr { type_, flags: 0, size_bytes: size_bytes as u32 }
    }
    fn decode_kunit(buf: &[u8]) -> Result {
        ring::decode_packet(buf, &ring::RenderLimits::KUNIT, None).map(|_| ())
    }
    fn xorshift64(seed: &mut u64, n: u64) -> u64 {
        *seed ^= *seed << 13;
        *seed ^= *seed >> 7;
        *seed ^= *seed << 17;
        *seed % n
    }
    fn kunit_fw_obj(f: CachedFamily, fence: u64, poisoned: bool) -> fw::RetainedFwObj {
        fw::RetainedFwObj::kunit_entry(f, fence, poisoned)
    }
    fn free_pt(pt: &mut uat::PgTable) {
        uat::PgTable::free_pt_pages(core::ptr::null_mut(), pt.take_freed_pt());
    }

    #[test]
    fn test_sksm_event_consumer() {
        #[repr(align(8))]
        struct Slot(abi::FwEventRecord);
        let words = core::array::from_fn(|i| 0x1234_0000 + i as u32);
        let mut slot = Slot(abi::FwEventRecord {
            tag: abi::EVENT_TAG_FAULT.to_le(), words: words.map(u32::to_le),
        });
        let (mut cons, mut consumer) = (255u32, 255u32.to_le());
        // SAFETY: this test owns the aligned, initialized slot and cursor.
        let ev = ok!(unsafe { fw::take_event(&slot.0, &mut consumer, &mut cons, false, |_| true) });
        eqs!(u32::from_le(consumer) => 0, cons => 0);
        (slot.0.tag, slot.0.words) = (abi::EVENT_TAG_STAMP.to_le(), [0; 17]);
        eqs!(ev => (abi::EVENT_TAG_FAULT, words));
        // SAFETY: the new record is complete and the test still owns both objects.
        let st = ok!(unsafe { fw::take_event(&slot.0, &mut consumer, &mut cons, false, |_| true) });
        eqs!(st => (abi::EVENT_TAG_STAMP, [0; 17]), u32::from_le(consumer) => 1, cons => 1);
        // SAFETY: same initialized test slot and cursor (classic advances locally).
        let cl = ok!(unsafe { fw::take_event(&slot.0, &mut consumer, &mut cons, true, |_| true) });
        eqs!(cl => st, cons => 2, u32::from_le(consumer) => 1);
    }

    #[test]
    fn test_devctl_release_only_progress() {
        let (mut prod, mut posted) = (1, 1);
        for expected in 2..=16 {
            let (fence, cons) = (fw::devctl_fence(posted), prod);
            (prod, posted) = ok!(fw::devctl_try_advance(prod, cons, posted));
            eqs!(posted => expected, fw::devctl_witnessed(prod, cons, posted) => fence - 1,
                fw::devctl_witnessed(prod, prod, posted) => fence,
                fw::devctl_fence(posted) => fence + 1);
        }
    }

    #[test]
    fn test_devctl_release_wrap() {
        let fence = fw::devctl_fence(255);
        let (prod, posted) = ok!(fw::devctl_try_advance(255, 255, 255));
        eqs!((prod, posted) => (0, 256), fw::devctl_witnessed(prod, 255, posted) => 255,
            fw::devctl_witnessed(prod, 0, posted) => fence);
    }

    #[test]
    fn test_devctl_release_full() {
        eqs!(fw::devctl_try_advance(255, 256, 255) => Err(EBUSY),
            fw::devctl_try_advance(1, 2, 257) => Err(EBUSY));
    }

    #[test]
    fn test_ctx_return_mark() {
        let m = queue::CtxReturnMark::new();
        m.note_released(7);
        eqs!(m.fence(|| 10) => 0);
        m.expose();
        eqs!(m.fence(|| 10) => 10);
        m.note_released(8);
        eqs!(m.fence(|| 11) => 8);
        m.note_retained();
        m.expose();
        m.note_released(9);
        eqs!(m.fence(|| 12) => 12);
        for (w, exp) in [(0, 1), (u64::MAX, u64::MAX - 2)] {
            let m = queue::CtxReturnMark::new();
            m.expose();
            m.note_released(w);
            eqs!(m.fence(|| 99) => exp);
        }
    }

    #[test]
    fn test_render_qrec_ptes() {
        let g17p = ok!(chip::lookup_by_id(0x8140));
        eqs!(chip::PAGE_SIZE => 0x4000, fw::SKSM_RENDER_QUEUE_SIZE => 7 * chip::PAGE_SIZE);
        let (base, pages): (u64, [u64; 7]) =
            (0x1_0000_0000, core::array::from_fn(|i| 0x4000_0000 + i as u64 * 0x4000));
        let m5 = chip::CHIPS.iter().filter(|s| s.is_m5_family());
        for spec in Iterator::chain(core::iter::once(g17p), m5) {
            let mut pt = ok!(uat::PgTable::new(core::ptr::null_mut()));
            ok!(pt.map_fw_pages_with(base, &pages, |i| fw::render_queue_pte(spec, i)));
            for (i, phys) in pages.into_iter().enumerate() {
                let pte = if spec.chip_id == 0x8140 && !spec.is_m5_family() && i < 2 {
                    uat::PTE_FW_CACHED_RW
                } else { uat::PTE_FW_SHARED_RW };
                eqs!(pt.lookup(base + i as u64 * 0x4000) => uat::encode_fw_pte(phys, pte));
            }
        }
    }

    #[test]
    fn test_cached_qrec_release_fence() {
        let mut pool = fw::FwPoolInner::default();
        let (family, fence) = (CachedFamily::Qrec, fw::devctl_fence(255));
        for poisoned in [true, false] {
            checks!(pool.reserve_cached(family, fw::SKSM_RENDER_QUEUE_SIZE));
            pool.retain(kunit_fw_obj(family, fence, poisoned));
        }
        checks!(pool.take_ctx(u64::MAX).is_none(), pool.take_qrec(fence - 1, fence + 1).is_none(),
            pool.take_qrec(fence + 1, fence - 1).is_none(),
            pool.take_qrec(fence + 1, fence).is_none());
        let (prod, posted) = ok!(fw::devctl_try_advance(0, 0, fence));
        let consumed = fw::devctl_witnessed(prod, prod, posted);
        eqs!(ok!(pool.take_qrec(consumed, posted)).kunit_fence() => fence);
        checks!(pool.take_qrec(u64::MAX, u64::MAX).is_none());
        eqs!(pool.stats.qrec_retained => 1);
    }

    #[test]
    fn test_cached_qrec_churn() {
        let mut pool = fw::FwPoolInner::default();
        let (f, sz) = (CachedFamily::Qrec, fw::SKSM_RENDER_QUEUE_SIZE);
        checks!(pool.reserve_cached(f, sz));
        pool.stats.allocated(f, true);
        for cycle in 0..128 {
            let fence = fw::devctl_fence(cycle * 2);
            pool.retain(kunit_fw_obj(f, fence, false));
            checks!(pool.take_qrec(fence, fence).is_none());
            eqs!(ok!(pool.take_qrec(fence + 1, fence + 1)).kunit_fence() => fence,
                pool.cached.total_objs => 1, pool.stats.qrec_retained => 0);
        }
        eqs!(pool.stats.qrec_fresh => 1, pool.stats.qrec_reused => 128,
            pool.stats.qrec_uncached => 0);
        for _ in 1..fw::FW_CACHED_QREC_MAX { checks!(pool.reserve_cached(f, sz)); }
        for _ in 0..fw::FW_CACHED_QREC_MAX { pool.retain(kunit_fw_obj(f, 300, false)); }
        checks!(!pool.reserve_cached(f, sz), pool.take_qrec(400, 300).is_none());
        eqs!(pool.stats.qrec_retained => fw::FW_CACHED_QREC_MAX, pool.cached.desc_bytes => 0,
            pool.cached.ctx_count => 0);
        pool.cached.mark_released();
        checks!(!pool.reserve_cached(f, sz), pool.take_qrec(400, 400).is_none());
    }

    #[test]
    fn test_cached_ctx_churn() {
        let mut pool = fw::FwPoolInner::default();
        for _ in 0..128 {
            let entry = if let Some(entry) = pool.take_ctx(0) { entry } else {
                let cached = pool.reserve_cached(CachedFamily::Context, 0xc000);
                pool.stats.allocated(CachedFamily::Context, cached);
                checks!(cached);
                kunit_fw_obj(CachedFamily::Context, 0, false)
            };
            eqs!(pool.stats.ctx_retained => 0);
            pool.retain(entry);
            eqs!(pool.stats.ctx_retained => 1, pool.cached.ctx_count => 1,
                pool.cached.total_objs => 1);
        }
        eqs!(pool.stats.ctx_fresh => 1, pool.stats.ctx_reused => 127, pool.stats.ctx_uncached => 0);
    }

    #[test]
    fn test_cached_ctx_fence_order() {
        let mut pool = fw::FwPoolInner::default();
        for fence in [12, 10, 9] {
            checks!(pool.reserve_cached(CachedFamily::Context, 0xc000));
            pool.retain(kunit_fw_obj(CachedFamily::Context, fence, false));
        }
        checks!(pool.take_ctx(8).is_none());
        eqs!(pool.stats.ctx_fence_pending => 1, ok!(pool.take_ctx(10)).kunit_fence() => 10,
            pool.stats.ctx_fence_pending => 1, ok!(pool.take_ctx(12)).kunit_fence() => 12,
            ok!(pool.take_ctx(12)).kunit_fence() => 9, pool.cached.total_objs => 3,
            pool.stats.ctx_retained => 0);
    }

    #[test]
    fn test_cached_ctx_poison() {
        let mut pool = fw::FwPoolInner::default();
        checks!(pool.reserve_cached(CachedFamily::Context, 0xc000));
        let killed = kunit_fw_obj(CachedFamily::Context, 0, true);
        eqs!(killed.kunit_fence() => u64::MAX);
        pool.retain(killed);
        checks!(pool.take_ctx(u64::MAX).is_none());
        eqs!(pool.stats.ctx_poisoned => 1, pool.stats.ctx_retained => 1,
            pool.stats.ctx_fence_pending => 0);
    }

    #[test]
    fn test_cached_ctx_excludes_descriptors() {
        let mut pool = fw::FwPoolInner::default();
        let d = CachedFamily::Descriptor;
        let c1 = pool.reserve_cached(d, 0xc000);
        pool.stats.allocated(d, c1);
        pool.retain(kunit_fw_obj(d, 0, false));
        let c2 = pool.reserve_cached(d, fw::FW_CACHED_DESC_MAX_BYTES);
        pool.stats.allocated(d, c2);
        checks!(c1, !c2, pool.take_ctx(u64::MAX).is_none());
        eqs!(pool.stats.desc_fresh => 1, pool.stats.desc_uncached => 1,
            pool.stats.desc_retained => 1, pool.stats.ctx_reused => 0,
            pool.stats.ctx_uncached => 0, pool.cached.ctx_count => 0);
    }

    #[test]
    fn test_gem_export_refuses_vm_private() {
        let priv_f = uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_VM_PRIVATE;
        let wb = uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_WRITEBACK;
        checks!(gem::user_bo_exportable(0), gem::user_bo_exportable(wb),
            !gem::user_bo_exportable(priv_f), !gem::user_bo_exportable(priv_f | wb));
    }

    #[test]
    fn test_m5_restart_blame() {
        use fw::{m5_restart_blame as blame, progress_verdict as pv, restart_blamed_qid as qid,
                 M5Blame, Progress};
        const NONE: u32 = u32::MAX;
        let prog = |suspects, guilty| Some(Progress { suspects, guilty, failed: 0 });
        let alone = [(7, 6, 8, 1usize), (35, NONE, 8, 0)];
        let shared = [
            (35, NONE, 8, 1usize), (36, NONE, 8, 1), (37, NONE, 8, 1),
            (7, 6, 8, 1), (38, NONE, 9, 0), (9, 8, 9, 1),
        ];
        eqs!(qid(0x7) => 7, blame(7, alone) => M5Blame::Render(8),
            pv([(8, false, false)]) => prog(1 << 8, 0),
            pv([(8, true, false)]) => prog(1 << 8, 1 << 8),
            qid(0x24) => 36, blame(36, shared) => M5Blame::Compute,
            pv([(8, false, false), (9, false, false)]).map(|p| p.guilty) => Some(0),
            qid(0x9) => 9, blame(9, shared) => M5Blame::Render(9),
            blame(8, shared) => M5Blame::Render(9),
            blame(9, [(9, 8, 9, 0usize)]) => M5Blame::Idle, blame(40, shared) => M5Blame::Unowned,
            qid(u32::MAX) => -1, qid(128) => -1, blame(-1, shared) => M5Blame::Unowned,
            blame(qid(u32::MAX), shared) => M5Blame::Unowned);
    }

    #[test]
    fn test_m5_progress_rule_j714s_integ7() {
        use fw::{m5_restart_blame as blame, progress_verdict as pv, restart_blamed_qid as qid,
                 M5Blame, Progress};
        const NONE: u32 = u32::MAX;
        let (inn, hang, late) = (stamp_slot!(7), stamp_slot!(9), stamp_slot!(9));
        let push = |s: &fence::StampSlot, p: *const u64| {
            let mut pr = Value::value(s.prepare(false))?;
            Value::value(s.push_full(&mut pr, None, fence::FwTimes::M5Render(p)))
        };
        let queues = |i, h| [
            (40, NONE, 8, 1usize), (41, NONE, 8, 1), (42, NONE, 8, 1),
            (7, 6, 8, i), (43, NONE, 9, 1), (9, 8, 9, h),
        ];
        let verdict = |g| pv([
            (8, inn.running_before(g), inn.vm_failed()),
            (9, hang.running_before(g), hang.vm_failed()),
        ]);
        let prog = |suspects, guilty| Some(Progress { suspects, guilty, failed: 0 });
        let (queued, running) = ([0u64; 4], [5000u64, 0, 6000, 0]);
        let done = [5000u64, 0, 6000, 6000 + fence::COMMAND_TIMESTAMP_HZ];
        let both = (1u64 << 8) | (1u64 << 9);
        let _ = (ok!(push(&inn, queued.as_ptr())), ok!(push(&hang, running.as_ptr())));
        let bl = |q| blame(q, queues(inn.in_flight(), hang.in_flight()));
        eqs!(qid(0x6) => 6, bl(6) => M5Blame::Render(8),
            (inn.running_start(), hang.running_start()) => (None, Some(5000)),
            verdict(2) => prog(both, 0));
        for s in [&inn, &hang] { s.note_running(2); s.abort_all(ECANCELED); }
        let (_, si2) = ok!(push(&inn, done.as_ptr()));
        eqs!(inn.retire_hardirq(si2, 1) => 1);
        let _ = (ok!(push(&inn, running.as_ptr())), ok!(push(&hang, running.as_ptr())));
        eqs!(qid(0x9) => 9, bl(9) => M5Blame::Render(9), verdict(3) => prog(both, 1 << 9));
        let _ = ok!(push(&late, queued.as_ptr()));
        checks!(late.running_start().is_none());
        late.abort_all(ECANCELED);
        let _ = ok!(push(&late, running.as_ptr()));
        checks!(!late.running_before(3));
        late.note_running(3);
        checks!(late.running_before(4));
    }

    #[test]
    fn test_chip_table_coverage() {
        eqs!(chip::CHIPS.len() => 15, ok!(chip::lookup_by_id(0x6050)).gpu_variant => 'S' as u32);
        let ids = [
            0x8122, 0x6030, 0x6031, 0x6032, 0x6034, 0x8132, 0x6040, 0x6041, 0x8140, 0x6050,
            0x8142,
        ];
        checks!(ids.iter().all(|&id| chip::lookup_by_id(id).is_some()),
            chip::lookup_by_id(0x8103).is_none());
        let g15g = ok!(chip::lookup_by_id(0x8122));
        eqs!((g15g.gpu_gen, g15g.gpu_variant, g15g.hal_gen) => (15, 'G' as u32, 100),
            (g15g.max_tile_buffer_bytes, g15g.vm_compute_pipes, g15g.max_mesh_workgroups) => (32768, 2, 128),
            g15g.default_sgx_phys => 0x02_9000_0000);
        checks!(g15g.is_classic(), g15g.is_classic_g15(), !g15g.is_classic_g16(),
            !g15g.is_multicluster_host_block(), !g15g.has_classic_ring_header_tx(),
            !g15g.has_flag(chip::CHIP_F_IDLE_POWER_OFF), !g15g.has_flag(chip::CHIP_F_AXI2AF),
            !g15g.has_flag(chip::CHIP_F_PMP_GPU_PREP),
            g15g.has_flag(chip::CHIP_F_ADT_OPPS),
            g15g.has_flag(chip::CHIP_F_NO_VERTEX_CLUSTERING),
            g15g.has_flag(chip::CHIP_F_SOFT_FAULTS_DEFAULT));
        let compute = |s: &chip::ChipSpec| (s.compute_channels(), s.firmware_cross_waits(),
            s.compute_visible_completion(), s.firmware_render_cross_waits());
        for (id, cnt, var, board, comp) in [
            (0x0b03_1100, 0x0011_020a, 'S', &chip::M5_J714, (3, true, true, true)),
            (0x0b04_1100, 0x0011_040a, 'C', &chip::M5_J716C, (1, true, true, true)),
            (0x0b06_1100, 0x0002_040a, 'D', &chip::M5_J775D, (1, false, false, false)),
        ] {
            let s = ok!(chip::select_t6050(id, cnt));
            eqs!((s.chip_id, s.gpu_variant) => (0x6050, var as u32), compute(s) => comp);
            checks!(core::ptr::eq(ok!(s.m5), board), var != 'D' || ok!(s.m5).g17d_forms);
        }
        for spec in chip::CHIPS.iter().filter(|s| s.m5.is_none()) {
            eqs!(compute(spec) => (
                1, !spec.is_classic(), false, spec.has_flag(chip::CHIP_F_RENDER_CROSS_WAITS)
            ));
        }
        checks!([(0x0b06_1100, 0x0001_040a), (0x0b04_1100, 0x0002_040a), (0x0a04_1100, 0x0001_040a)]
            .iter().all(|&(id, cnt)| chip::select_t6050(id, cnt).is_none()),
            ok!(chip::lookup_by_id(0x6030)).vm_start <= 0x1_0000_0000);
    }

    type AuxTable<'a> = (&'a [u64], &'a [[u32; chip::M5_PERF_TABLES]], u32);
    type M5Tables = (
        [u64; 14], [[u32; chip::M5_PERF_TABLES]; 14], [[u32; chip::M5_PERF_TABLES]; 14],
        [u64; 14], [[u32; chip::M5_PERF_TABLES]; 14],
    );

    fn m5_board_rows(
        board: &chip::M5Board, aux_lanes: u32, hz: &[u64],
        core: &[[u32; chip::M5_PERF_TABLES]], sram: &[[u32; chip::M5_PERF_TABLES]],
        cells: &[u32], aux: Option<AuxTable<'_>>,
    ) -> Option<chip::M5PerfRows> {
        let (sram_cells, aux_cells) = ([board.perf_tables as u32; 14], [aux_lanes; 14]);
        let aux_zero = [[0u32; chip::M5_PERF_TABLES]; 14];
        static NO_SRAM: [u32; 14] = [0; 14];
        let main = chip::LoaderOpps {
            hz, core_uv: core, sram_uv: sram, cells, sram_cells: sram_cells.get(..cells.len())?,
        };
        let aux = match aux {
            Some((hz, core, floor)) => {
                let n = hz.len();
                Some((chip::LoaderOpps {
                    hz, core_uv: core, sram_uv: aux_zero.get(..n)?,
                    cells: aux_cells.get(..n)?, sram_cells: NO_SRAM.get(..n)?,
                }, floor))
            }
            None => None,
        };
        Some(chip::M5PerfRows::with_loader_voltages(board, board.perf_states?, main, aux))
    }

    fn m5_fill_tables(board: &chip::M5Board) -> Option<M5Tables> {
        let (table, aux_table) = (board.perf_states?, board.aux_perf_states?);
        let (mut hz, mut aux_hz, z) = ([0u64; 14], [0u64; 14], [[0u32; chip::M5_PERF_TABLES]; 14]);
        let (mut core, mut sram, mut aux_core) = (z, z, z);
        for (((h, c), s), st) in hz.iter_mut().zip(&mut core).zip(&mut sram).zip(table) {
            *h = u64::from(st.0) * 1_000_000;
            for t in 0..board.perf_tables {
                *ok!(c.get_mut(t)) = *ok!(st.1.get(t)) * 1000;
                *ok!(s.get_mut(t)) = *ok!(st.2.get(t)) * 1000;
            }
        }
        for ((h, c), st) in aux_hz.iter_mut().zip(&mut aux_core).zip(aux_table) {
            (*h, c[0], c[1]) = (u64::from(st.0) * 1_000_000, st.1[0] * 1000, st.1[1] * 1000);
        }
        Some((hz, core, sram, aux_hz, aux_core))
    }

    #[test]
    fn test_m5_max_loader_voltages() {
        use chip::LoaderOppError as E;
        let board = &chip::M5_J716C;
        let (table, aux_table) = (ok!(board.perf_states), ok!(board.aux_perf_states));
        let (mut cells, z) = ([4u32; 14], [[0u32; chip::M5_PERF_TABLES]; 14]);
        let r = ok!(m5_board_rows(board, 1, &[0; 14], &z, &z, &cells, None));
        eqs!(r.loader => Err(E::NotFilled), (r.states, r.aux) => (*table, Some(*aux_table)));
        let (mut hz, mut core, sram, aux_hz, mut aux_core) = ok!(m5_fill_tables(board));
        for c in &mut core { c[2] += 5000; }
        aux_core[12][0] += 10_000;
        let r = ok!(m5_board_rows(board, 1, &hz, &core, &sram, &cells,
            Some((&aux_hz, &aux_core, 775_000))));
        eqs!(r.loader => Ok(15), r.states[5].1 => [740, 725, 730, 740, 0, 0, 0, 0],
            r.states[13].2 => table[13].2, ok!(r.aux)[12] => (1578, [985, 0], [985, 0]),
            ok!(r.aux)[3] => aux_table[3]);
        for aux in [
            None, Some((&aux_hz[..], &aux_core[..], 775_500)),
            Some((&aux_hz[..13], &aux_core[..13], 775_000)),
        ] {
            let r = ok!(m5_board_rows(board, 1, &hz, &core, &sram, &cells, aux));
            eqs!(r.loader => Err(E::Shape), r.states => *table);
        }
        aux_core[4][0] += 55_000;
        let r = ok!(m5_board_rows(board, 1, &hz, &core, &sram, &cells,
            Some((&aux_hz, &aux_core, 775_000))));
        eqs!(r.loader => Err(E::Voltage(4)), (r.states, r.aux) => (*table, Some(*aux_table)));
        aux_core[4][0] -= 55_000;
        let full = Some((&aux_hz[..], &aux_core[..], 775_000));
        cells[7] = 3;
        let r = ok!(m5_board_rows(board, 1, &hz, &core, &sram, &cells, full));
        eqs!(r.loader => Err(E::Shape), r.states => *table);
        cells[7] = 4;
        eqs!(ok!(m5_board_rows(board, 1, &hz[..13], &core[..13], &sram[..13], &cells[..13], full))
            .loader => Err(E::Shape));
        hz[3] += 1_000_000;
        let r = ok!(m5_board_rows(board, 1, &hz, &core, &sram, &cells, full));
        eqs!(r.loader => Err(E::State(3)), r.states => *table);
        hz[3] -= 1_000_000;
        core[9][1] += 55_000;
        eqs!(ok!(m5_board_rows(board, 1, &hz, &core, &sram, &cells, full)).loader
            => Err(E::Voltage(9)));
    }

    #[test]
    fn test_m5_ultra_loader_voltages() {
        let board = &chip::M5_J775D;
        let (table, aux_table) = (ok!(board.perf_states), ok!(board.aux_perf_states));
        eqs!(chip::aux_lanes(aux_table) => 2,
            chip::aux_lanes(ok!(chip::M5_J716C.aux_perf_states)) => 1,
            aux_table[2] => (486, [660, 655], [775, 775]),
            aux_table[13] => (1620, [1075, 1085], [1075, 1085]));
        let cells = [board.perf_tables as u32; 14];
        let (hz, core, sram, aux_hz, mut aux_core) = ok!(m5_fill_tables(board));
        aux_core[11][1] += 10_000;
        let aux = Some((&aux_hz[..], &aux_core[..], 775_000));
        let r = ok!(m5_board_rows(board, 2, &hz, &core, &sram, &cells, aux));
        eqs!(r.loader => Ok(1), r.states => *table,
            ok!(r.aux)[11] => (1470, [945, 965], [945, 965]), ok!(r.aux)[6] => aux_table[6]);
        let r = ok!(m5_board_rows(board, 1, &hz, &core, &sram, &cells, aux));
        eqs!(r.loader => Err(chip::LoaderOppError::Shape),
            (r.states, r.aux) => (*table, Some(*aux_table)));
        aux_core[6][1] += 55_000;
        let r = ok!(m5_board_rows(board, 2, &hz, &core, &sram, &cells,
            Some((&aux_hz[..], &aux_core[..], 775_000))));
        eqs!(r.loader => Err(chip::LoaderOppError::Voltage(6)),
            (r.states, r.aux) => (*table, Some(*aux_table)));
    }

    #[test]
    fn test_m5_submission_history() {
        use fw::m5_history_slot as slot;
        let hz = 1_000_000_000;
        eqs!(qos::firmware_time(hz, hz) => 24_000_000,
            slot(1_041_666, hz, 100_000, 4) => Some(0), slot(1_041_667, hz, 100_000, 4) => Some(1),
            slot(4_166_667, hz, 100_000, 4) => Some(0),
            slot(25_000, 24_000_000, 100_000, 4) => Some(1),
            slot(25_000, 0, 100_000, 4) => None, slot(hz, hz, 0, 4) => None,
            slot(1_041_667, hz, 100_000, 1) => None);
    }

    #[test]
    fn test_sksm_ring_ptes() {
        let (single, g17p) = (ok!(chip::lookup_by_id(0x6040)), ok!(chip::lookup_by_id(0x8140)));
        eqs!(fw::sksm_ring_ptes(single) => (uat::PTE_FW_SHARED_RW, uat::PTE_GPU_FW_SHARED_RW),
            fw::render_queue_pte(single, 0) => uat::PTE_FW_SHARED_RW,
            fw::sksm_ring_ptes(g17p) => (uat::PTE_FW_CACHED_RW, uat::PTE_FW_CACHED_RW));
        for spec in chip::CHIPS.iter().filter(|s| s.is_m5_family()) {
            eqs!(fw::sksm_ring_ptes(spec) => (uat::PTE_FW_CACHED_RW, uat::PTE_GPU_FW_SHARED_RW));
        }
    }

    #[test]
    fn test_uat_pte_encoding_and_slc() {
        let rw = uat::encode_user_pte(0x4000_0000, VM_RW | VM_CA);
        let ro = uat::encode_user_pte(0x4000_0000, VM_RO | VM_CA);
        let uc = uat::encode_user_pte(0x4000_0000, VM_RO);
        eqs!((rw >> 2) & 7 => 0, (uc >> 2) & 7 => 2,
            ro & (1u64 << 54) => 0, ro & (1u64 << 53) => 0);
        checks!(rw & (1u64 << 54) != 0);
    }

    #[test]
    fn test_ring_wrap_and_decode() {
        let (mut buf, mut pkt, mut pkt_buf) = ([0u8; 256], [0u8; 256], [0u8; 256]);
        let hdr = pkt_hdr(uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16,
            core::mem::size_of::<uapi::drm_aurora_pkt_hdr>()
                + core::mem::size_of::<uapi::drm_aurora_pkt_compute>());
        let off = put_pod(&mut pkt, 0, &hdr);
        put_pod(&mut pkt, off, &uapi::drm_aurora_pkt_compute {
            cdm_ctrl_stream_base: 0x10_0000_4000, cdm_ctrl_stream_end: 0x10_0000_8000,
            ..Default::default()
        });
        for i in 0..hdr.size_bytes as usize {
            *ok!(buf.get_mut((240 + i) & 255)) = *ok!(pkt.get(i));
        }
        let mut cons = 240u32;
        let res = ok!(ring::read_next(
            ring::RingView::from_slice(&buf), 255, &mut cons, 240 + hdr.size_bytes,
            &mut pkt_buf, &ring::RenderLimits::KUNIT, None,
        ));
        checks!(res.is_some());
        let (decoded, is_nop) = ok!(res);
        checks!(!is_nop);
        eqs!(decoded.compute.cdm_ctrl_stream_base => 0x10_0000_4000, cons => 240 + hdr.size_bytes);
    }

    #[test]
    fn test_cmd_encoders() {
        let mut buf = kbuf!(0x1000);
        cmd::encode_classic_compute(&mut buf, None, &cmd::ComputeEncodeParams {
            desc_low_va: 0x70_0000_0000, desc_fw_va: 0xffff_fc20_0010_0000,
            cdm_base_va: 0x10_0000_4000, cdm_end_va: 0x10_0000_8000,
            usc_exec_base: 0x10_0000_0000, preempt_va: 0xffff_fc20_0020_0000,
            stamp_va: 0xffff_fc20_0030_0000, context_id: 5, stamp_val: 0x100,
            event_slot: 15, uma_slot: 1, ..Default::default()
        });
        check_words!(rd32, &buf; 0 => 3, 12 => 5);
    }

    #[test]
    fn test_vm_bind_break_before_make() {
        let mut pt = ok!(uat::PgTable::new(core::ptr::null_mut()));
        let mut brk = vm::BindBreaks::default();
        let (pg, va) = (0x4000, 0x200_0000 - 0x4000);
        ok!(pt.prepare(va, 3 * pg));
        eqs!(brk.clear(&mut pt, va, 3 * pg, false) => None);
        pt.write_user(va, 3 * pg, VM_RO, |_| 0x4000_0000);
        eqs!(brk.clear(&mut pt, va, 2 * pg, false) => Some((va, 2 * pg)),
            pt.lookup(va) => 0, pt.lookup(va + pg) => 0);
        checks!(pt.lookup(va + 2 * pg) != 0);
        pt.write_user(va, 2 * pg, VM_RO, |_| 0x5000_0000);
        eqs!(pt.lookup(va) & uat::PTE_ADDR_MASK => 0x5000_0000,
            brk.clear(&mut pt, va, pg, true) => None,
            brk.clear(&mut pt, va, pg, false) => Some((va, pg)),
            brk.clear(&mut pt, va, pg, false) => None);
    }

    #[test]
    fn test_uat_batch_map_and_unmap() {
        let mut pt = ok!(uat::PgTable::new(core::ptr::null_mut()));
        let base_va = 0x1ffe_c000u64; // Spans 32 MiB L3 boundary.
        let pages: [u64; 8] = core::array::from_fn(|i| 0x4000_0000 + i as u64 * 0x4000);
        ok!(pt.map_user_pages(base_va, &pages, VM_RW | VM_CA));
        for (i, &pa) in pages.iter().enumerate() {
            let pte = pt.lookup(base_va + i as u64 * 16384);
            eqs!(pte & uat::PTE_ADDR_MASK => pa, (pte >> 2) & 7 => 0);
        }
        eqs!(pt.unmap_range(base_va + 16384, 5 * 16384) => 5,
            pt.lookup(base_va + 16384) => 0, pt.lookup(base_va + 5 * 16384) => 0);
        checks!(pt.lookup(base_va) != 0, pt.lookup(base_va + 6 * 16384) != 0);
    }

    #[test]
    fn test_pt_reprot_user_keeps_pages() {
        let mut pt = ok!(uat::PgTable::new(core::ptr::null_mut()));
        let (va, size, phys) =
            (0x1_0200_0000u64 - 2 * 16384, 4 * 16384u64, |i: u64| 0x4000_0000 + i * 16384);
        ok!(pt.prepare(va, size));
        pt.write_user(va, size, VM_RW | VM_CA, |i| phys(i as u64));
        eqs!(pt.clear_range(va + 16384, 16384) => 1);
        let p0 = phys(0);
        checks!(uat::encode_user_pte(p0, VM_RW | VM_CA) != uat::encode_user_pte(p0, VM_RW));
        eqs!(pt.reprot_user(va, size, VM_RW) => 3);
        for i in [0u64, 2, 3] {
            eqs!(pt.lookup(va + i * 16384) => uat::encode_user_pte(phys(i), VM_RW));
        }
        eqs!(pt.lookup(va + 16384) => 0, pt.reprot_user(va + size, 16384, VM_RW) => 0,
            pt.reprot_user(0x2_0000_0000, 16384, VM_RW) => 0, pt.unmap_range(va, size) => 3);
        free_pt(&mut pt);
    }

    #[test]
    fn test_vm_downgrade_cached_overlaps() {
        const PG: u64 = 0x4000;
        let (c_rw, c_ro) = (VM_RW | VM_CA, VM_RO | VM_CA);
        let mut pt = ok!(uat::PgTable::new(core::ptr::null_mut()));
        let mut maps = vm::Mappings::new();
        ok!(maps.reserve(8, GFP_KERNEL));
        let (base, phys) = (0x1_0000_0000u64, |i: u64| 0x4000_0000 + i * PG);
        eqs!(maps.count_overlapping_cached(base, 8 * PG) => (0, false),
            vm::downgrade_cached_range(&mut pt, &mut maps, base, 8 * PG) => None);
        ok!(pt.prepare(base, 12 * PG));
        for (start, pgs, prot) in [(0, 4, c_rw), (6, 2, VM_RW), (10, 2, c_ro)] {
            pt.write_user(base + start * PG, pgs * PG, prot, |i| phys(start + i as u64));
            maps.insert(base + start * PG, vm::VmMapping {
                size: pgs * PG, bo_offset: 0, prot, single_page: false, _bo: None,
            });
        }
        eqs!(maps.count_overlapping_cached(base + 5 * PG, 4 * PG) => (1, false),
            vm::downgrade_cached_range(&mut pt, &mut maps, base + 5 * PG, 4 * PG) => None,
            maps.count_overlapping_cached(base + PG, 2 * PG) => (1, true),
            vm::downgrade_cached_range(&mut pt, &mut maps, base + PG, 2 * PG)
                => Some((base + PG, base + 3 * PG)));
        for (i, p) in [(0, c_rw), (1, VM_RW), (2, VM_RW), (3, c_rw)] {
            eqs!(pt.lookup(base + i * PG) => uat::encode_user_pte(phys(i), p));
        }
        eqs!(maps.count_overlapping_cached(base + 6 * PG, 5 * PG) => (2, true),
            vm::downgrade_cached_range(&mut pt, &mut maps, base + 6 * PG, 5 * PG)
                => Some((base + 10 * PG, base + 11 * PG)),
            pt.lookup(base + 10 * PG) => uat::encode_user_pte(phys(10), VM_RO),
            pt.lookup(base + 11 * PG) => uat::encode_user_pte(phys(11), c_ro),
            pt.unmap_range(base, 12 * PG) => 8);
        free_pt(&mut pt);
    }

    #[test]
    fn test_pt_const_slots() {
        const PG: u64 = 0x4000;
        const SLOT: u64 = 1 << 25;
        let (zero, scratch) =
            (uat::encode_user_pte(0x4000_0000, VM_RO), uat::encode_user_pte(0x4000_4000, VM_RW));
        let set_c = |pt: &mut uat::PgTable, va, sz, k, p| {
            ok!(pt.prepare_const(va, sz, k, p));
            pt.write_const(va, sz, k);
        };
        let mut pt = ok!(uat::PgTable::new(core::ptr::null_mut()));
        let (base, size, before) = (0x10_0000_0000u64, 2 * SLOT + 2 * PG, pt.pt_pages);
        set_c(&mut pt, base, size, uat::CONST_ZERO, zero);
        let c = pt.l3_dma_of(base);
        checks!(c != 0, pt.l3_dma_of(base + 2 * SLOT) != c);
        eqs!(pt.pt_pages => before + 3, pt.l3_dma_of(base + SLOT) => c,
            pt.lookup(base + 5 * PG) => zero, pt.lookup(base + 2 * SLOT + PG) => zero,
            pt.lookup(base + 2 * SLOT + 2 * PG) => 0);
        ok!(pt.prepare_clear(base + SLOT + PG, PG, false));
        checks!(pt.l3_dma_of(base + SLOT) != c);
        eqs!(pt.pt_pages => before + 4, pt.lookup(base + SLOT) => zero,
            pt.clear_range(base + SLOT + PG, PG) => 1,
            pt.lookup(base + SLOT + PG) => 0, pt.lookup(base + SLOT + 2 * PG) => zero,
            pt.clear_range(base, SLOT) => 2048, pt.l3_dma_of(base) => 0, pt.lookup(base) => 0);
        pt.reclaim_empty(base, 3 * SLOT);
        checks!(pt.take_freed_pt().is_empty());
        set_c(&mut pt, base, SLOT, uat::CONST_SCRATCH, scratch);
        eqs!(pt.lookup(base + PG) => scratch);
        set_c(&mut pt, base, SLOT, uat::CONST_ZERO, zero);
        eqs!(pt.l3_dma_of(base) => c);
        checks!(pt.prepare_const(base, SLOT, uat::CONST_ZERO, scratch).is_err());
        let b2 = base + 8 * SLOT;
        ok!(pt.prepare_clear(b2 + PG, PG, true));
        let own = pt.l3_dma_of(b2);
        checks!(own != 0);
        set_c(&mut pt, b2, SLOT, uat::CONST_ZERO, zero);
        eqs!(pt.l3_dma_of(b2) => own, pt.clear_range(b2 + PG, PG) => 1,
            pt.lookup(b2) => zero, pt.lookup(b2 + PG) => 0,
            pt.unmap_range(base, 16 * SLOT) => 3 * 2048);
        free_pt(&mut pt);
    }

    #[test]
    fn test_sg_cursor() {
        eqs!(shim::sg_cursor_selftest() => 0);
    }

    #[test]
    fn test_pt_prepare_write_clear_reclaim() {
        let mut pt = ok!(uat::PgTable::new(core::ptr::null_mut()));
        let (va, size, base) = (0x1_0200_0000u64 - 2 * 16384, 4 * 16384u64, pt.pt_pages);
        ok!(pt.prepare(va, size));
        eqs!(pt.pt_pages => base + 3, pt.lookup(va) => 0);
        pt.write_user(va, size, VM_RW, |i| 0x4000_0000 + i as u64 * 16384);
        for i in 0..4u64 {
            eqs!(pt.lookup(va + i * 16384) & uat::PTE_ADDR_MASK => 0x4000_0000 + i * 16384);
        }
        eqs!(pt.clear_range(va, size) => 4, pt.pt_pages => base + 3);
        pt.write_user(va, 16384, VM_RW, |_| 0x5000_0000);
        eqs!(pt.lookup(va) & uat::PTE_ADDR_MASK => 0x5000_0000);
        pt.reclaim_empty(va, size);
        let freed = pt.take_freed_pt();
        eqs!(pt.pt_pages => base + 2, freed.len() => 1);
        uat::PgTable::free_pt_pages(core::ptr::null_mut(), freed);
        checks!(pt.lookup(va) != 0);
        eqs!(pt.unmap_range(va, size) => 1, pt.pt_pages => base + 1);
        free_pt(&mut pt);

        let mut pt = ok!(uat::PgTable::new_user(core::ptr::null_mut()));
        ok!(pt.prepare(va, size));
        pt.write_user(va, size, VM_RW, |i| 0x4000_0000 + i as u64 * 16384);
        let tables = pt.pt_pages;
        eqs!(pt.unmap_range(va, size) => 4);
        let freed = pt.take_freed_pt();
        let kept = [ok!(freed.first()).1, ok!(freed.get(1)).1];
        eqs!(freed.len() => 2);
        checks!(pt.keep_spare(freed).is_empty());
        eqs!(pt.pt_pages => tables - 2);
        ok!(pt.prepare(va, size));
        eqs!(pt.pt_pages => tables, pt.lookup(va) => 0);
        pt.write_user(va, size, VM_RW, |_| 0x5000_0000);
        eqs!(pt.lookup(va + 3 * 16384) & uat::PTE_ADDR_MASK => 0x5000_0000);
        checks!(kept.contains(&pt.l3_dma_of(va)));
        eqs!(pt.unmap_range(va, size) => 4);
        let freed = pt.take_freed_pt();
        checks!(pt.keep_spare(freed).is_empty());
    }

    #[test]
    fn test_vm_mapping_trim_and_split() {
        const PG: u64 = 0x4000;
        let mk = |size, bo_offset, single_page| vm::VmMapping {
            size, bo_offset, prot: VM_RW, single_page, _bo: None,
        };
        let span = |m: Option<(u64, &vm::VmMapping)>| m.map(|(s, m)| (s, m.size, m.bo_offset));
        let mut maps = vm::Mappings::new();
        let mut dead: KVVec<kernel::sync::aref::ARef<gem::AuroraBo>> = KVVec::new();
        ok!(maps.reserve(8, GFP_KERNEL));
        maps.insert(4 * PG, mk(16 * PG, 0, false));
        maps.insert(24 * PG, mk(8 * PG, 0, false));
        eqs!(span(maps.find(4 * PG)) => Some((4 * PG, 16 * PG, 0)),
            span(maps.find(20 * PG - 8)) => Some((4 * PG, 16 * PG, 0)),
            maps.count_overlapping(36 * PG, 4 * PG) => 0);
        checks!(maps.find(20 * PG).is_none(), maps.find(4 * PG - 8).is_none(),
            maps.find(32 * PG).is_none(), !maps.clear(36 * PG, 4 * PG, &mut dead));
        eqs!(maps.count_overlapping(8 * PG, 4 * PG) => 1);
        checks!(maps.clear(8 * PG, 4 * PG, &mut dead));
        eqs!(span(maps.find(4 * PG)) => Some((4 * PG, 4 * PG, 0)),
            span(maps.find(12 * PG)) => Some((12 * PG, 8 * PG, 8 * PG)),
            maps.count_overlapping(12 * PG, 16 * PG) => 2);
        checks!(maps.clear(12 * PG, 16 * PG, &mut dead), maps.find(12 * PG).is_none());
        eqs!(span(maps.find(28 * PG)) => Some((28 * PG, 4 * PG, 4 * PG)));
        checks!(maps.clear(6 * PG, 2 * PG, &mut dead));
        eqs!(span(maps.find(4 * PG)) => Some((4 * PG, 2 * PG, 0)));
        maps.insert(40 * PG, mk(8 * PG, 3 * PG, true));
        checks!(maps.clear(42 * PG, PG, &mut dead));
        eqs!(span(maps.find(43 * PG)) => Some((43 * PG, 5 * PG, 3 * PG)));
        checks!(maps.clear(0, 64 * PG, &mut dead), maps.is_empty(), dead.is_empty());
    }

    #[test]
    fn test_vm_mappings_match_page_model() {
        const PG: u64 = 0x4000;
        const PAGES: usize = 96;
        let (mut model, mut maps) = ([None::<(u32, u64)>; PAGES], vm::Mappings::new());
        let mut dead: KVVec<kernel::sync::aref::ARef<gem::AuroraBo>> = KVVec::new();
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        for id in 1..=3000u32 {
            let first = xorshift64(&mut seed, PAGES as u64);
            let len = 1 + xorshift64(&mut seed, (PAGES as u64 - first).min(24));
            let (va, size) = (first * PG, len * PG);
            let rem = maps.count_overlapping(va, size);
            let cov = (first..first + len).any(|p| ok!(model.get(p as usize)).is_some());
            eqs!(rem != 0 => cov);
            ok!(dead.reserve(rem + 2, GFP_KERNEL));
            ok!(maps.reserve(2, GFP_KERNEL));
            eqs!(maps.clear(va, size, &mut dead) => cov);
            for p in first..first + len { *ok!(model.get_mut(p as usize)) = None; }
            if xorshift64(&mut seed, 3) != 0 {
                let bo_offset = xorshift64(&mut seed, 64) * PG;
                maps.insert(va, vm::VmMapping {
                    size, bo_offset, prot: id, single_page: false, _bo: None,
                });
                for p in first..first + len {
                    *ok!(model.get_mut(p as usize)) = Some((id, bo_offset + (p - first) * PG));
                }
            }
            maps.trim();
        }
        for (p, want) in model.iter().enumerate() {
            let va = p as u64 * PG;
            eqs!(maps.find(va + 8).map(|(s, m)| (m.prot, m.bo_offset + (va - s))) => *want);
        }
        let mut end = 0u64;
        for (s, m) in maps.iter() { checks!(s >= end && m.size != 0); end = s + m.size; }
    }

    #[test]
    fn test_asid_pick_stock_order() {
        use uat::pick_asid;
        const N: usize = chip::MAX_ASIDS;
        let put = |a: &mut [u64; N], i, v| { if let Some(x) = a.get_mut(i) { *x = v; } };
        let (mut ret, mut fen) = ([0u64; N], [0u64; N]);
        let all = (5..=62u32).fold(0u64, |m, a| m | (1u64 << a));
        let two = (1u64 << 5) | (1u64 << 7);
        eqs!(pick_asid(all, &ret, &fen, 0, 0) => Some((5, true)));
        put(&mut ret, 5, 1);
        put(&mut fen, 5, 10);
        eqs!(pick_asid(all, &ret, &fen, 0, 99) => Some((6, true)));
        put(&mut ret, 7, 2);
        eqs!(pick_asid(two, &ret, &fen, 0, 9) => Some((7, true)),
            pick_asid(two, &ret, &fen, 0, 10) => Some((5, true)),
            pick_asid(two, &ret, &fen, 1u64 << 5, 10) => Some((7, true)),
            pick_asid(1u64 << 5, &ret, &fen, 1u64 << 5, 10) => Some((5, false)));
        put(&mut fen, 7, 20);
        eqs!(pick_asid(two, &ret, &fen, 0, 9) => Some((5, false)));
        put(&mut fen, 7, 10);
        eqs!(pick_asid(two, &ret, &fen, 0, 9) => Some((5, false)),
            pick_asid(two, &ret, &fen, 1u64 << 5, 9) => Some((7, false)),
            pick_asid(0, &ret, &fen, 0, 99) => None);
    }

    #[test]
    fn test_owner_change_clears_work_slot() {
        let mut rec = [0u8; 0xc0];
        ok!(rec.get_mut(0x38..0x3c)).copy_from_slice(&2u32.to_le_bytes());
        ok!(rec.get_mut(0x10..0x18)).copy_from_slice(&0x1111_0000u64.to_le_bytes());
        cmd::put_sksm_queue_record_new_owner(&mut rec, false, 0x2222_8100, 0x2222_0000);
        check_words!(rd32, &rec; 0x38 => 0);
        check_words!(rd64, &rec; 0x10 => 0x2222_8100, 0x9c => 0x2222_0000);
        let mut m5 = [0u8; 0xc0];
        ok!(m5.get_mut(0x38..0x3c)).copy_from_slice(&2u32.to_le_bytes());
        cmd::put_sksm_queue_record_new_owner(&mut m5, true, 0x2222_8100, 0x2222_0000);
        check_words!(rd32, &m5; 0x38 => 2);
        check_words!(rd64, &m5; 0x70 => 0x2222_0000);
    }

    #[test]
    fn test_asid_bound_with_first_queue() {
        use vm::AsidBinding;
        const VMS: usize = 100;
        const ALL: u64 = !1u64;
        let mut free = ALL;
        let take = |free: &mut u64| -> Result<u32> {
            if *free == 0 { return Err(ENOSPC); }
            let a = free.trailing_zeros();
            *free &= !(1u64 << a);
            Ok(a)
        };
        let mut vms: KVec<AsidBinding> = KVec::new();
        for _ in 0..VMS { ok!(vms.push(AsidBinding::new(), GFP_KERNEL)); }
        let (mut queues, mut total, mut seed) = ([0u32; VMS], 0u32, 0x9e37_79b9_7f4a_7c15u64);
        for _ in 0..20_000 {
            let i = xorshift64(&mut seed, VMS as u64) as usize;
            let q = ok!(queues.get_mut(i));
            if (*q == 0 || xorshift64(&mut seed, 2) == 0) && total < chip::MAX_QUEUE_POOL {
                checks!(ok!(vms.get_mut(i)).attach(|| take(&mut free)).is_ok());
                *q += 1;
                total += 1;
            } else if *q > 0 {
                ok!(vms.get_mut(i)).detach(false, |a| { free |= 1u64 << a; true });
                *q -= 1;
                total -= 1;
            }
            let mut held = 0u64;
            for (b, &q) in vms.iter().zip(queues.iter()) {
                let bound = b.asid() != 0;
                eqs!(bound => q != 0);
                if bound { eqs!(held & (1u64 << b.asid()) => 0); held |= 1u64 << b.asid(); }
            }
            eqs!(held & free => 0, held | free => ALL);
        }
        for (b, q) in vms.iter_mut().zip(queues.iter_mut()) {
            while *q > 0 { b.detach(false, |a| { free |= 1u64 << a; true }); *q -= 1; }
        }
        eqs!(free => ALL);
        for b in vms.iter_mut() {
            eqs!(ok!(b.attach(|| take(&mut free))) => 1,
                b.detach(false, |a| { free |= 1u64 << a; true }) => Some(1));
        }
        let v0 = ok!(vms.first_mut());
        eqs!(free => ALL, v0.attach(|| Err(ENOSPC)).err() => Some(ENOSPC),
            v0.asid() => 0, v0.detach(false, |_| true) => None);
        let v1 = ok!(vms.get_mut(1));
        let a = ok!(v1.attach(|| take(&mut free)));
        eqs!(v1.detach(true, |_| true) => None, v1.asid() => a,
            ok!(v1.attach(|| take(&mut free))) => a, v1.detach(false, |_| false) => None,
            v1.asid() => a, ok!(v1.attach(|| take(&mut free))) => a,
            v1.detach(false, |x| { free |= 1u64 << x; true }) => Some(a), free => ALL);
    }

    #[test]
    fn test_gem_align_overflow_guard() {
        let pg = chip::PAGE_SIZE;
        checks!(gem::align_bo_size(0).is_err(), gem::align_bo_size(usize::MAX).is_err(),
            gem::align_bo_size(usize::MAX - pg + 2).is_err());
        eqs!(ok!(gem::align_bo_size(1)) => pg, ok!(gem::align_bo_size(pg)) => pg,
            ok!(gem::align_bo_size(pg + 1)) => pg * 2);
    }

    #[test]
    fn test_security_ring_prot_and_reserved_va_guards() {
        let hsz = core::mem::size_of::<uapi::drm_aurora_pkt_hdr>();
        let csz = core::mem::size_of::<uapi::drm_aurora_pkt_compute>();
        let (ssz, rsz) = (core::mem::size_of::<uapi::drm_aurora_sub_hdr>(), 40usize);
        let comp = |sampler_count| uapi::drm_aurora_pkt_compute {
            cdm_ctrl_stream_base: 0x10_0000_4000, cdm_ctrl_stream_end: 0x10_0000_8000,
            sampler_count, ..Default::default()
        };
        let mut pkt = [0u8; 256];
        let ty = uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16;
        let o0 = put_pod(&mut pkt, 0, &pkt_hdr(ty, hsz + csz));
        let n = put_pod(&mut pkt, o0, &comp(u32::MAX));
        checks!(decode_kunit(ok!(pkt.get(..n))).is_err());
        pkt.fill(0);
        let o1 = put_pod(&mut pkt, 0, &pkt_hdr(ty, hsz + csz + ssz + rsz));
        let off = put_pod(&mut pkt, o1, &comp(16));
        put_pod(&mut pkt, off,
            &uapi::drm_aurora_sub_hdr { type_: 2, count: 1, size_bytes: (ssz + rsz) as u32 });
        eqs!(decode_kunit(ok!(pkt.get(..off + ssz + rsz))).err() => Some(EINVAL));
        for (id, rs, re, s, e, want) in [
            (0x6030, 0x7e_0000_0000, 0x7f_0000_0000, 0x70_0400_0000, 0x70_0401_0000, true),
            (0x8140, 0x70_0000_0000, 0x71_0000_0000, 0x10_0200_0000, 0x10_0201_0000, true),
            (0x8140, 0x70_0000_0000, 0x71_0000_0000, 0x10_0000_0000, 0x10_0200_0000, false),
            (0x6050, 0x70_0000_0000, 0x71_0000_0000, 0x11_0408_0000, 0x11_0409_0000, true),
            (0x6050, 0x70_0000_0000, 0x71_0000_0000, 0x12_0000_0000, 0x12_0001_0000, true),
            (0x6050, 0x70_0000_0000, 0x71_0000_0000, 0x40_0000_0000, 0x40_0010_0000, false),
        ] {
            eqs!(vm::Vm::va_overlaps_reserved(ok!(chip::lookup_by_id(id)), rs, re, s, e) => want);
        }
        checks!(vm::Vm::validate_user_prot(0, true).is_err(),
            vm::Vm::validate_user_prot(1u32 << 31, false).is_err(),
            vm::Vm::validate_user_prot(VM_RO, true).is_ok());
        let slot = stamp_slot!(1, 0x00ff_fffe);
        eqs!((ok!(slot.push(true)).1, ok!(slot.push(true)).1, ok!(slot.push(true)).1)
                => (0x00ff_ffff, 0x0100_0000, 0x0100_0001),
            slot.retire_hardirq(1, 1234) => 3, slot.in_flight() => 0,
            slot.retired_lockless() => 0x0100_0001);
    }

    #[test]
    fn test_m5_freelist_and_compute_encoder() {
        let mut fl = [0u8; 0x100];
        for (is_r, e7c, e80) in [(false, 1, 1), (true, 0, 4)] {
            cmd::encode_sksm_freelist_m5(
                &mut fl, 32, 0x11_0410_0000, 0x11_0490_0000, 0xffff_fc20_0040_0000, 8,
                chip::M5_J714.dir_entries(), chip::M5_J714.block_bytes(), chip::PAGE_SIZE, is_r,
            );
            check_words!(rd32, &fl; 0x7c => e7c, 0x80 => e80);
        }
        let (mut d, mut held) = (kbuf!(0x1000), kbuf!(0x1000));
        for (kc, ord, pred, curr) in [(0u32, 1u32, 1u32, 1u32), (1, 2, 1, 2), (2, 3, 2, 3)] {
            let (ch, local, shared) = (kc % 2, u64::from(kc / 2), u64::from(kc));
            eqs!(queue::compute_kick_count(false, shared, local) => kc / 2);
            cmd::encode_sksm_compute_m5(&mut d, &cmd::SksmComputeArgs {
                channel_index: ch, kick_ts: u64::from(kc) + 1,
                kick_count: queue::compute_kick_count(true, shared, local),
                parent_pipelined: kc == 0, stamp_val: (kc + 1) * 0x100, ..compute_args()
            });
            check_words!(rd64, &d; 4 => u64::from(ord), 0xf68 => u64::from(curr));
            check_words!(rd32, &d; 0xf20 => pred, 0xf70 => ord, 0xf58 => ch);
        }
        let reg_val = |d: &[u8], reg: u32| {
            (0..rd32(d, 0x748) as usize).map(|i| 0x40 + i * 12)
                .find(|&o| rd32(d, o) == reg).map(|o| rd64(d, o + 4))
        };
        let margs = cmd::SksmComputeArgs {
            matrix_ops: true, resource_control: 0x94b, resource_policy: 0x200_0040_0020,
            ..compute_args()
        };
        cmd::encode_sksm_compute_m5(&mut d, &margs);
        let op = margs.operand_gva;
        check_words!(rd16, &d; 0x18 => 39, 0x1e => 42);
        check_words!(rd32, &d; 0x748 => 42);
        for (r, v) in [(0x0d4a1, 0x94b), (0x0a599, 0x200_0040_0020),
            (0x0a5c9, op + 0x1e000), (0x140a8, op + 0x3d800)] { eqs!(reg_val(&d, r) => Some(v)); }
        cmd::encode_sksm_compute_m5(&mut d, &cmd::SksmComputeArgs { num_clusters: 4, ..margs });
        for (r, v) in [
            (0x10229, op + 0x78800), (0x140a8, op + 0x7a800), (0x10099, op + 0x3c405),
            (0x10091, op + 0x78400), (0x0a5c1, op + 5), (0x0a5c9, op + 0x3c000),
        ] { eqs!(reg_val(&d, r) => Some(v)); }
        cmd::encode_sksm_compute_m5(&mut d, &margs);
        cmd::encode_sksm_compute_m5(
            &mut held, &cmd::SksmComputeArgs { parent_pipelined: false, ..margs },
        );
        eqs!(reg_val(&d, 0x0a731) => Some(1), reg_val(&held, 0x0a731) => Some(0));
        let mut ke = [0u8; 0x200];
        let kick = |ke: &mut [u8], ts, prev, pipe, deps: &[(u32, u64, u64)],
                    v: (u64, u64, u64), g17d, sig| {
            cmd::encode_sksm_kick_entry(
                ke, 32, 2, ts, prev, pipe, deps, v.0, v.1, v.2, 32, 6, true, g17d, sig, false,
            );
        };
        for (pipe, cls) in [(false, 1u64), (true, 2)] {
            kick(&mut ke, 9, 8, pipe, &[], (0, 0, 0), false, false);
            check_words!(rd64, &ke; 0x180 => cls);
        }
        let vas = (0xffff_fc20_0010_0000, 0x70_0404_0000, 0xffff_fc20_0020_0000);
        kick(&mut ke, 1, 0, true, &[], vas, false, true);
        checks!(rd64(&ke, 0) & (1u64 << 63) != 0);
        eqs!(rd64(&ke, 0x150) >> 43 => 39, rd64(&ke, 0x140) => 0);
        let ultra = cmd::SksmComputeArgs {
            kick_count: 5, num_clusters: 8, matrix_ops: false, g17d: true, ..margs
        };
        cmd::encode_sksm_compute_m5(&mut d, &ultra);
        let pre = ultra.preempt_gva;
        for (r, v) in [
            (0x1a4d0, pre + 0x1480), (0x1a4e8, pre + 0x1498), (0x1a458, 0x10c0_88fc),
            (0x1a540, 0x0000_0001_0000_0001), (0x0a731, 0),
        ] { eqs!(reg_val(&d, r) => Some(v)); }
        check_words!(rd64, &d; 0x004 => 0);
        check_words!(rd32, &d; 0xf70 => 5, 0xf20 => 1);
        kick(&mut ke, 6, 0, true, &[(40, 3, 2)], vas, true, false);
        check_words!(rd64, &ke; 0x138 => 1 << 6, 0x140 => 1 << 62, 0x180 => 2 | (1 << 2));
    }

    #[test]
    fn test_m5_render_kick_and_few_primitives() {
        let mut ke = [0u8; 0x200];
        let rkick = |ke: &mut [u8], fs, qid, ts, prev, deps: &[(u32, u64, u64)],
                     progs: [Option<(u64, u8)>; 4], g17d, parent_prev| {
            let (fw, low, ws) = if fs {
                (0xffff_fc20_0010_4000, 0x71_0008_4000, 0xffff_fc20_0020_0080)
            } else { (0xffff_fc20_0010_0000, 0x71_0008_0000, 0xffff_fc20_0020_0000) };
            cmd::encode_sksm_render_kick_entry(
                ke, true, fs, qid, 2, ts, prev, deps, fw, low, ws, 0,
                progs, g17d, parent_prev, false,
            );
        };
        let ta_p = [Some((0x60, 89)), None, None, None];
        let fs_p = [Some((0xa0, 86)), Some((0x7c0, 17)), Some((0xee0, 24)), Some((0x1600, 12))];
        rkick(&mut ke, false, 0, 1, 0, &[], ta_p, false, None);
        check_words!(rd64, &ke; 0x180 => 1, 0x140 => 0);
        rkick(&mut ke, false, 0, 2, 1, &[(1, 1, 2), (2, 7, 2)], ta_p, false, None);
        check_words!(rd64, &ke; 0x180 => 0x1a);
        rkick(&mut ke, true, 1, 1, 0, &[(0, 1, 1)], fs_p, false, Some(4));
        eqs!(rd64(&ke, 0x180) => 0xd, rd64(&ke, 0x020) & 0xffff_ffff => 0b11);
        rkick(&mut ke, true, 1, 6, 5, &[(0, 6, 1)], [None; 4], true, Some(4));
        eqs!(rd64(&ke, 0x180) => 1 | (3 << 2) | (1 << 4), rd64(&ke, 0x020) & 0xffff_ffff => 0b111,
            rd64(&ke, 0x038) => 4 | (1 << 40), rd64(&ke, 0x140) => 0);
        rkick(&mut ke, false, 0, 6, 5, &[], [None; 4], true, None);
        check_words!(rd64, &ke; 0x140 => 1 << 62);

        let (mut ta, mut fs) = (kbuf!(0x1000), kbuf!(0x3000));
        let ta_regs = |ta: &[u8]| descriptor_regs(ta, 0x60, rd32(ta, 0x768) as usize);
        for few in [false, true] {
            let pkt = uapi::drm_aurora_pkt_render {
                width_px: 256, height_px: 256, layers: 1, samples: 1, sample_size_bytes: 8,
                utile_width_px: 32, utile_height_px: 32, vdm_ctrl_stream_base: 0x10_1000_0000,
                render_flags: if few {
                    uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_FEW_PRIMITIVES
                } else { 0 },
                ..Default::default()
            };
            let rargs = cmd::SksmRenderArgs {
                heapmeta_va: 0x10_0210_1000, ta_kick_ts: 1, fs_kick_ts: 1, pass_seq: 1,
                num_clusters: 2, gtp_va: [
                    0x10_0218_0000, 0x10_0238_0000, 0x10_02b8_0000, 0,
                    0x10_02b8_4000, 0x10_02b8_8000, 0x10_02b8_c000, 0x10_02b9_0000,
                ],
                ..render_args(&pkt)
            };
            cmd::encode_sksm_render_m5(&mut ta, &mut fs, &rargs);
            for (class, hint) in [
                (resources::MESH_CLASS_NONE, 0x00c0_c000u64),
                (resources::MESH_CLASS_MESH, 0x010a_c000),
                (resources::MESH_CLASS_TASK, 0x012b_4000),
            ] {
                cmd::encode_sksm_render_m5(
                    &mut ta, &mut fs, &cmd::SksmRenderArgs { mesh_class: class, ..rargs },
                );
                check_words!(rd64, &ta; 0x937 => hint);
            }
            cmd::encode_sksm_render_m5(
                &mut ta, &mut fs,
                &cmd::SksmRenderArgs { render_channel: 1, cluster_affinity: 1, ..rargs },
            );
            check_words!(rd64, &ta; 0x8be => 1, 0x18 => 2 | (1 << 32));
            check_words!(rd64, &fs; 0x2158 => 1);
            cmd::encode_sksm_render_m5(&mut ta, &mut fs, &rargs);
            let plain = ta_regs(&ta);
            checks!(!plain.iter().any(|&(r, _)| r == 0x1ca48));
            let storage = 0x10_8200_0000u64 | (0x200 << 48);
            cmd::encode_sksm_render_m5(&mut ta, &mut fs, &cmd::SksmRenderArgs {
                mesh_class: resources::MESH_CLASS_TASK, mesh_storage: storage, ..rargs
            });
            let bound = ta_regs(&ta);
            let at = ok!(bound.iter().position(|&(r, _)| r == 0x10799));
            eqs!(bound.len() => plain.len() + 1, *ok!(bound.get(at + 1)) => (0x1ca48, storage));
            cmd::encode_sksm_render_m5(&mut ta, &mut fs, &rargs);
            let (mut seg_ctrl, mut gtp1) = (u64::MAX, u64::MAX);
            for &(reg, val) in &ta_regs(&ta) {
                if reg == 0x1c890 { seg_ctrl = val; }
                if reg == 0x1c041 { gtp1 = val; }
            }
            if few { eqs!(seg_ctrl => 1, gtp1 => 0); }
            else { eqs!(seg_ctrl => 0x0020_0440); checks!(gtp1 != 0); }
            let fs_regs = descriptor_regs(&fs, 0xa0, rd32(&fs, 0x7a8) as usize);
            let first_16068 = fs_regs.iter().find(|&&(r, v)| r == 0x16068 && v != 0)
                .map_or(0, |&(_, v)| v);
            checks!(fs_regs.iter().any(|&(r, _)| r == 0x160a8));
            eqs!(fs_regs.len() => 92, first_16068 & 0xffff_ffff => 0x0003_6011,
                (rd64(&fs, 0x1fa8) >> 32) & 0x300 => 0x300);
        }
    }

    #[test]
    fn test_m5_publication_and_compute_stamps() {
        use fence::m5_compute_stamp as done;
        for raw in [0x100, 0x201, 0x2ff, 0x301, 0x8000_0200] {
            checks!(!target::stamp_passed(raw, 0x200, true));
            eqs!(done(raw, 1) => 1);
        }
        checks!(target::stamp_passed(0x201, 0x200, false),
            target::stamp_passed(0, 0xffff_ff00, true),
            queue::target_stamp_drained(0x8000_0000, None, true),
            queue::target_stamp_drained(0x201, None, true),
            !queue::target_stamp_drained(0x8000_0000, Some(0), true),
            !queue::target_stamp_drained(0x201, Some(0), true),
            queue::target_stamp_drained(0, Some(0), true));
        eqs!(done(0x200, 1) => 2, done(0x300, 1) => 3, done(1, 0xff_ffff) => 0xff_ffff,
            done(0, 0xff_ffff) => 0, done(0x100, 0x100_0000) => 1);
    }

    #[test]
    fn test_m5_render_stamp() {
        for (a, b, prev, want) in [
            (0x200, 0x201, 1, 1), (0x2ff, 0x200, 1, 1), (0x100, 0x200, 1, 1),
            (0x200, 0x300, 1, 2), (0x300, 0x200, 1, 2), (0, 0xffff_ff00, 0xff_fffe, 0xff_ffff),
            (0, 0x100, 0xff_ffff, 0), (0x100, 0x100, 0x100_0000, 1), (0x8000_0200, 0x200, 1, 1),
        ] { eqs!(fence::m5_render_stamp(a, b, prev) => want); }
    }

    #[test]
    fn test_m5_render_template() {
        use template::{Path, FRAGMENT_BYTES, TA_BYTES};
        let st = |usc_offset, rsrc_spec| uapi::drm_aurora_usc_stage {
            usc_offset, rsrc_spec, ..Default::default()
        };
        let pkt = |vdm: u64, clear: u32, usc: u32| uapi::drm_aurora_pkt_render {
            width_px: 1920, height_px: 1080, layers: 1, samples: 1, sample_size_bytes: 8,
            utile_width_px: 32, utile_height_px: 32, vdm_ctrl_stream_base: vdm,
            isp_scissor_base: vdm + 0x100, isp_dbias_base: vdm + 0x200,
            isp_oclqry_base: vdm + 0x300, depth_base: 0x10_0400_0000,
            stencil_base: 0x10_0500_0000, zls_ctrl: 0x8_c000, depth_clear_value: clear,
            isp_bgobjvals: clear >> 24, bg: st(usc, 0x41), eot: st(usc + 0x40, 0x42),
            partial_bg: st(usc + 0x80, 0x43), partial_eot: st(usc + 0xc0, 0x44),
            ..Default::default()
        };
        fn args(p: &uapi::drm_aurora_pkt_render, n: u64, slot: u64) -> cmd::SksmRenderArgs<'_> {
            cmd::SksmRenderArgs {
                kick_record_va: 0xffff_fc20_0031_0000 + n * 0x100,
                scene_va: 0xffff_fc20_0032_0480 + n * 0x40,
                pm_scratch: 0x0204_0040 + n, pm_metric: 0x0202_0041 + n,
                tilemap_va: 0x10_0210_0000 + n * 0x4000,
                layermeta_va: 0x10_0210_1000 + n * 0x4000,
                heapmeta_va: 0x10_0210_2000 + n * 0x4000,
                deflake_va: 0x10_0208_0000 + n * 0x1_0000,
                ta_status_va: 0x10_0208_4000 + n * 0x40, fs_status_va: 0x10_0208_8000 + n * 0x40,
                fs_status_fw_va: 0xffff_fc20_0033_8000 + n * 0x40,
                aux_fb_va: 0x10_0208_c000 + n * 0x100,
                ta_usage_fw_va: 0xffff_fc20_0033_4000 + n * 0x20,
                fs_usage_fw_va: 0xffff_fc20_0033_8000 + n * 0x20,
                timestamp_va: 0xffff_fc20_0034_0000 + n * 0x20,
                ta_desc_low_va: 0x71_0008_0000 + slot * 0x8000,
                fs_desc_low_va: 0x71_0008_4000 + slot * 0x8000,
                ordinal: n, ta_kick_ts: 0x100 + n, fs_kick_ts: 0x100 + n, pass_seq: n as u8,
                stamp_val: 0x100 + n as u32, num_clusters: 2, fragment_busy: n % 2 == 1,
                fs_aux_control: if n % 2 == 1 { 0 } else { 3 },
                work_state_word: 0x40 + n as u32, ta_ids: 0x5_0000_0007 + (n << 32),
                fs_ids: 0x5_0000_0006 + (n << 32), ..render_args(p)
            }
        }
        let slot_mem = |fill: u8| -> KVec<u8> { kbuf!(TA_BYTES + FRAGMENT_BYTES, fill) };
        let encode = |st: &mut KVec<u8>, slot, a: &cmd::SksmRenderArgs<'_>,
                      tpl: &mut template::TemplateSlot| -> Option<Path> {
            let (t, f) = st.as_mut_slice().split_at_mut(TA_BYTES);
            Some(template::encode(ok!(t.try_into()), ok!(f.try_into()), slot, a, tpl).1)
        };
        let full = |a: &cmd::SksmRenderArgs<'_>| -> KVec<u8> {
            let mut st = slot_mem(0);
            let (t, f) = st.as_mut_slice().split_at_mut(TA_BYTES);
            cmd::encode_sksm_render_m5(t, f, a);
            st
        };
        let (p0, p1, p2) = (
            pkt(0x10_1000_0000, 0x3f80_0000, 0x400), pkt(0x10_1100_0000, 0x1200_0000, 0x800),
            pkt(0x10_1200_0000, 0x3f00_0000, 0xc00),
        );
        let mut tpl = ok!(template::TemplateSlot::new());
        let (mut s1, a2) = (slot_mem(0), args(&p2, 2, 1));
        eqs!(encode(&mut slot_mem(0), 0, &args(&p0, 0, 0), &mut tpl) => Some(Path::Full),
            encode(&mut s1, 1, &args(&p1, 1, 1), &mut tpl) => Some(Path::Verified));
        checks!(s1 == full(&args(&p1, 1, 1)));
        eqs!(encode(&mut s1, 1, &a2, &mut tpl) => Some(Path::Patched));
        let want = full(&a2);
        let (mut z, mut f, mut stock) = (slot_mem(0), slot_mem(0xff), slot_mem(0));
        checks!(s1 == want);
        eqs!(encode(&mut z, 1, &a2, &mut tpl) => Some(Path::Patched),
            encode(&mut f, 1, &a2, &mut tpl) => Some(Path::Patched));
        let mut mark = |at, len| { for b in stock.iter_mut().skip(at).take(len) { *b = 1; } };
        for (at, len) in [
            (0x04, 8), (0x10, 8), (0x28, 8), (0x760, 8), (0x7a0, 4), (0x7a4, 4), (0x7a8, 8),
            (0x7b0, 2), (0x7d6, 8), (0x86e, 4), (0x8b6, 4), (0x8be, 4), (0x8c2, 4), (0x8c6, 8),
            (0x8ce, 8), (0x8fe, 8), (0x906, 8), (0x937, 8), (0x93f, 8),
        ] { mark(at, len); }
        for (at, len) in [
            (0x04, 8), (0x20, 8), (0x30, 8), (0x40, 8), (0x90, 1), (0x7a0, 8), (0xec0, 8),
            (0x15e0, 8), (0x1d00, 8), (0x1d20, 8), (0x1d30, 8), (0x1d40, 8),
            (0x1d58 + 18 * 16 + 8, 8), (0x1d58 + 21 * 16 + 8, 8), (0x1f7c, 8), (0x1f9c, 8),
            (0x1fa8, 8), (0x2108, 4), (0x2150, 4), (0x2158, 8), (0x2160, 8), (0x2168, 8),
            (0x2198, 8), (0x21a0, 8), (0x21d9, 8),
        ] { mark(TA_BYTES + at, len); }
        let programs: [(usize, &[u32]); 5] = [
            (0x60, &[
                0x1c039, 0x1c9c8, 0x1c031, 0x1c9c0, 0x10111, 0x1c9b0, 0x1c880, 0x1c880,
                0x10119, 0x1c9b8, 0x1c950, 0x1c079, 0x1c9d8, 0x1ca30, 0x16c39, 0x1c910,
                0x1ca10, 0x014a1, 0x0a349, 0x10209, 0x1c9f0, 0x14320, 0x14318,
            ]),
            (TA_BYTES + 0xa0, &[
                0x15381, 0x153b9, 0x15371, 0x16098, 0x15301, 0x15309, 0x15311, 0x16429,
                0x16060, 0x16461, 0x16090, 0x160e0, 0x01499, 0x0a341, 0x1ca28, 0x0a741,
                0x10211, 0x10420, 0x14080,
            ]),
            (TA_BYTES + 0x7c0, &[0x15381, 0x153b9]),
            (TA_BYTES + 0xee0, &[0x15381, 0x153b9, 0x15371, 0x15309]),
            (TA_BYTES + 0x1600, &[0x15371, 0x15309, 0x153b9]),
        ];
        for (base, regs) in programs {
            let mut taken = [false; 32];
            for i in 0..rd32(&want, base + 0x708) as usize {
                let reg = rd32(&want, base + i * 12);
                if let Some((_, t)) =
                    regs.iter().zip(taken.iter_mut()).find(|(r, t)| **r == reg && !**t)
                { *t = true; mark(base + i * 12 + 4, 8); }
            }
            checks!(taken.iter().take(regs.len()).all(|&t| t));
        }
        checks!(z.iter().zip(f.iter()).map(|(a, b)| u8::from(a == b)).eq(stock.iter().copied()));
        for (forget, slot, a) in [(false, 2, args(&p0, 3, 2)), (true, 1, args(&p1, 4, 1))] {
            if forget { tpl.forget_slots(); }
            let mut s = slot_mem(0xee);
            eqs!(encode(&mut s, slot, &a, &mut tpl) => Some(Path::Patched));
            checks!(s == full(&a));
        }
        let wide = uapi::drm_aurora_pkt_render { width_px: 2560, ..p1 };
        eqs!(encode(&mut s1, 1, &args(&wide, 5, 1), &mut tpl) => Some(Path::Full));
    }

    #[test]
    fn test_stamp_slot_fault_publish_and_detach() {
        const FAULT: u32 = uapi::drm_aurora_vm_status_code_DRM_AURORA_VM_STATUS_FAULT;
        const LOST: u32 = uapi::drm_aurora_vm_status_code_DRM_AURORA_VM_STATUS_LOST;
        let mk = |qid, st: &mut uapi::drm_aurora_vm_status_page| kernel::sync::Arc::pin_init(
            fence::StampSlot::new(qid, core::ptr::from_mut(st)), GFP_KERNEL,
        );
        let (mut vm_st, mut lost, mut timed): (uapi::drm_aurora_vm_status_page, _, _) =
            Default::default();
        let (slot, lost_slot, timed_slot) =
            (ok!(mk(7, &mut vm_st)), ok!(mk(8, &mut lost)), ok!(mk(9, &mut timed)));
        eqs!(vm_st.error => 0);
        slot.note_fault_hardirq(FAULT);
        eqs!(vm_st.status => FAULT, vm_st.error => EIO.to_errno());
        slot.note_fault_hardirq(LOST);
        eqs!(vm_st.status => LOST, vm_st.error => EIO.to_errno());
        lost_slot.note_fault_hardirq(LOST);
        eqs!(lost.error => ENODEV.to_errno());
        timed_slot.note_fault_errno_hardirq(FAULT, ETIMEDOUT.to_errno());
        eqs!(timed.error => ETIMEDOUT.to_errno());
        timed_slot.note_fault_hardirq(LOST);
        eqs!(timed.status => LOST, timed.error => ETIMEDOUT.to_errno());
        timed_slot.detach_pages();
        slot.detach_pages();
        slot.note_fault_hardirq(FAULT);
        eqs!(vm_st.status => LOST);
    }

    #[test]
    fn test_ring_hostile_packets_rejected() {
        checks!(decode_kunit(&[0u8; 4]).is_err());
        let mut raw = [0u8; 8];
        for (ty, want_ok) in [
            (0xdead, false), (uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16, false),
            (uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_NOP as u16, true),
        ] {
            put_pod(&mut raw, 0, &pkt_hdr(ty, 8));
            eqs!(decode_kunit(&raw).is_ok() => want_ok);
        }
        let hsz = core::mem::size_of::<uapi::drm_aurora_pkt_hdr>();
        let rsz = core::mem::size_of::<uapi::drm_aurora_pkt_render>();
        let mut rbuf = [0u8; 512];
        let rhdr = pkt_hdr(uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER as u16, hsz + rsz);
        for (width_px, samples) in [(65536, 1), (64, 3)] {
            let o = put_pod(&mut rbuf, 0, &rhdr);
            let n = put_pod(&mut rbuf, o, &uapi::drm_aurora_pkt_render {
                width_px, height_px: 64, layers: 1, samples, ..Default::default()
            });
            checks!(decode_kunit(ok!(rbuf.get(..n))).is_err());
        }
    }

    #[test]
    fn test_render_attachments_decode() {
        let (hsz, rsz, ssz) = (
            core::mem::size_of::<uapi::drm_aurora_pkt_hdr>(),
            core::mem::size_of::<uapi::drm_aurora_pkt_render>(),
            core::mem::size_of::<uapi::drm_aurora_sub_hdr>(),
        );
        let att = |pointer, size| uapi::drm_aurora_attachment { pointer, size, pad: 0, flags: 0 };
        let decode = |list: &[uapi::drm_aurora_attachment], count, lim: &ring::RenderLimits| {
            let (mut buf, sub_b) = ([0u8; 1024], ssz + core::mem::size_of_val(list));
            let off = put_pod(&mut buf, 0, &pkt_hdr(
                uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER as u16, hsz + rsz + sub_b,
            ));
            let off = put_pod(&mut buf, off, &uapi::drm_aurora_pkt_render {
                width_px: 64, height_px: 64, layers: 1, samples: 1, sample_size_bytes: 8,
                utile_width_px: 32, utile_height_px: 32, vdm_ctrl_stream_base: 0x10_1000_0000,
                isp_scissor_base: 0x10_1000_1000, ..Default::default()
            });
            let mut off = put_pod(&mut buf, off, &uapi::drm_aurora_sub_hdr {
                type_: uapi::drm_aurora_sub_type_DRM_AURORA_SUB_ATTACHMENTS as u16,
                count, size_bytes: sub_b as u32,
            });
            for a in list { off = put_pod(&mut buf, off, a); }
            ring::decode_packet(buf.get(..off).ok_or(EFAULT)?, lim, None)
        };
        let (two, list) = (
            ring::RenderLimits::KUNIT,
            [att(0x40_0000_0000, 0x10_0000), att(0x40_0100_0000, 0x1000)],
        );
        let one = ring::RenderLimits { attachments: false, ..two };
        let (cmd, full) = (ok!(decode(&list, 2, &two)), [att(0x1000, 0x1000); 17]);
        checks!(decode(&full[..16], 16, &two).is_ok());
        eqs!(ok!(cmd.attachments.ranges.get(..cmd.attachments.count))
                => &[(0x40_0000_0000, 0x40_0010_0000), (0x40_0100_0000, 0x40_0100_1000)],
            decode(&list, 2, &one).err() => Some(EOPNOTSUPP),
            decode(&list, 1, &two).err() => Some(EINVAL),
            decode(&[], 0, &two).err() => Some(EINVAL),
            decode(&full, 17, &two).err() => Some(EINVAL));
        for a in [
            att(0x1000, 0), att(u64::MAX, 2),
            uapi::drm_aurora_attachment { pad: 1, ..att(0x1000, 0x1000) },
            uapi::drm_aurora_attachment { flags: 1, ..att(0x1000, 0x1000) },
        ] { eqs!(decode(&[a], 1, &two).err() => Some(EINVAL)); }
    }

    fn pkt_hdr_put(buf: &mut [u8], ty: u32, psz: usize) -> (usize, usize) {
        let sz = core::mem::size_of::<uapi::drm_aurora_pkt_hdr>() + psz;
        let hdr = uapi::drm_aurora_pkt_hdr { type_: ty as u16, flags: 0, size_bytes: sz as u32 };
        (put_pod(buf, 0, &hdr), sz)
    }
    fn pkt_decode_render(
        r: &uapi::drm_aurora_pkt_render, lim: &ring::RenderLimits,
    ) -> kernel::error::Result {
        let mut b = [0u8; 512];
        let (o, sz) = pkt_hdr_put(&mut b, uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER,
            core::mem::size_of_val(r));
        put_pod(&mut b, o, r);
        ring::decode_packet(b.get(..sz).ok_or(EFAULT)?, lim, None).map(|_| ())
    }
    fn pkt_decode_compute(
        c: &uapi::drm_aurora_pkt_compute, lim: &ring::RenderLimits,
    ) -> kernel::error::Result {
        let mut b = [0u8; 128];
        let (o, sz) = pkt_hdr_put(&mut b, uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE,
            core::mem::size_of_val(c));
        put_pod(&mut b, o, c);
        ring::decode_packet(b.get(..sz).ok_or(EFAULT)?, lim, None).map(|_| ())
    }
    fn pb_graph_enc(dst: &mut [u8], lay: cmd::PbLayout, scratch: u64, blocks: &[u64]) {
        cmd::encode_sksm_pb_graph(dst, lay, 0xffff_fe00_0010_0000, 0x10_0200_0000, scratch,
            0xffff_fe00_0020_0000, blocks, 0x10_0204_0000, 0x10_0206_0000, 3);
    }
    fn wire_buf_fill(n: usize, v: u8) -> KVVec<u8> {
        let mut b = wire_buf(n); b.fill(v); b
    }
    fn wire_buf_u32(n: usize, fill: u32) -> KVVec<u32> {
        let mut v: KVVec<u32> = ok!(KVVec::with_capacity(n, GFP_KERNEL));
        ok!(v.resize(n, fill, GFP_KERNEL)); v
    }

    #[test]
    fn test_render_limits_match_stock() {
        use uapi::drm_aurora_pkt_render as Pkt;
        let dr = pkt_decode_render;
        let good = Pkt {
            width_px: 64, height_px: 64, layers: 1, samples: 4, sample_size_bytes: 8,
            utile_width_px: 32, utile_height_px: 16, vdm_ctrl_stream_base: 0x10_1000_0000,
            isp_scissor_base: 0x10_1000_1000, zls_ctrl: 0x0400_0022, ppp_ctrl: 0x203,
            ..Default::default()
        };
        let m5 = ring::RenderLimits::KUNIT;
        let g17p = ring::RenderLimits { samples8: false, ..m5 };
        let classic = ring::RenderLimits { samples8: false, classic: true, ..m5 };
        let single = ring::RenderLimits { render_prior: false, ..m5 };
        let lims = [&m5, &g17p, &classic];
        for (w, h) in [(16, 16), (32, 16), (32, 32)] {
            let r = Pkt { utile_width_px: w, utile_height_px: h, ..good };
            for lim in lims { checks!(dr(&r, lim).is_ok()); }
        }
        let older = Pkt { ta_prior_render: 2, frag_prior_render: 3, ..good };
        let prior = Pkt { ta_prior_render: 1, ta_prior_compute: 2,
            frag_prior_render: 1, frag_prior_compute: 3, ..good };
        checks!(dr(&older, &m5).is_ok(), dr(&prior, &m5).is_ok());
        eqs!(dr(&older, &single).err() => Some(EINVAL));
        for bad in [
            Pkt { ta_prior_render: 1 << 32, ..good }, Pkt { ta_prior_compute: 1 << 32, ..good },
            Pkt { frag_prior_render: u64::MAX, ..good },
            Pkt { frag_prior_compute: 1 << 32, ..good },
        ] { eqs!(dr(&bad, &m5).err() => Some(EINVAL)); }
        let bad: [fn(&mut Pkt); 10] = [
            |r| { r.utile_width_px = 16; r.utile_height_px = 32; }, |r| r.utile_width_px = 8,
            |r| r.samples = 0, |r| r.samples = 3, |r| r.layers = 0, |r| r.sample_size_bytes = 64,
            |r| r.vdm_ctrl_stream_base = 0, |r| r.vdm_ctrl_stream_base |= 2,
            |r| r.isp_scissor_base = 0, |r| r.isp_scissor_base |= 1,
        ];
        for edit in bad {
            let mut r = good; edit(&mut r);
            for lim in lims { eqs!(dr(&r, lim).err() => Some(EINVAL)); }
        }
        let r8 = Pkt { samples: 8, sample_size_bytes: 4, ..good };
        let r4 = Pkt { isp_scissor_base: good.isp_scissor_base + 4, ..good };
        checks!(dr(&r8, &m5).is_ok(), dr(&r4, &classic).is_ok());
        eqs!(dr(&r8, &g17p).err() => Some(EINVAL), dr(&r4, &m5).err() => Some(EINVAL));
        let cbad: [fn(&mut Pkt); 5] = [
            |r| r.zls_ctrl = 0x2, |r| r.zls_ctrl |= 1,
            |r| r.zls_ctrl = (r.zls_ctrl & !(3 << 25)) | (1 << 25),
            |r| r.ppp_ctrl = 0x4, |r| r.isp_zls_pixels = 0x8000_0000,
        ];
        for edit in cbad {
            let mut r = good; edit(&mut r);
            eqs!(dr(&r, &classic).err() => Some(EINVAL)); checks!(dr(&r, &m5).is_ok());
        }
        /* Stock's tile buffers: 64 KiB on M5, 32 KiB on G16S, G15G and G15C,
         * 48 KiB on G15S, G16G, G16C and G17P. */
        for c in crate::chip::CHIPS.iter() {
            let want = if c.m5.is_some() && !c.is_g17p_silicon() {
                65536
            } else if (c.is_sksm_v26b123() && c.gpu_variant == 'S' as u32)
                || (c.is_classic() && !c.classic_layout().supports_render_scs)
                || c.chip_id == 0x8122
            {
                32768
            } else {
                49152
            };
            assert_eq!(c.max_tile_buffer_bytes, want);
        }
    }

    #[test]
    fn test_compute_stream_bounds_match_stock() {
        use uapi::drm_aurora_pkt_compute as Pkt;
        let base = 0x10_0000_4000u64;
        let dc = |b, e, lim| pkt_decode_compute(&Pkt {
            cdm_ctrl_stream_base: b, cdm_ctrl_stream_end: e, ..Default::default() }, lim);
        let df = |r, c, f, lim| pkt_decode_compute(&Pkt {
            prior_render: r, prior_compute: c, compute_flags: f,
            cdm_ctrl_stream_base: base, cdm_ctrl_stream_end: base + 4, ..Default::default() }, lim);
        let sksm = ring::RenderLimits::KUNIT;
        let classic = ring::RenderLimits {
            classic: true, compute_flags: sksm.compute_flags & !ring::COST_MASK, ..sksm };
        for lim in [&sksm, &classic] {
            checks!(dc(base, base + 4, lim).is_ok());
            for (b, e) in [(0, 0x100), (base | 2, base + 0x100), (base, base + 0x102),
                (base, base), (base + 0x100, base)] { eqs!(dc(b, e, lim).err() => Some(EINVAL)); }
        }
        let huge = base + (1 << 31) + 4;
        checks!(dc(base, huge, &sksm).is_ok(), dc(base, huge - 4, &classic).is_ok());
        eqs!(dc(base, huge, &classic).err() => Some(EINVAL));
        for f in [ring::COST_AUTO, ring::COST_LIGHT, ring::COST_HEAVY] {
            checks!(df(0, u64::from(u32::MAX), f, &sksm).is_ok());
            eqs!(df(0, 1 << 32, f, &sksm).err() => Some(EINVAL),
                df(0, 1, f, &classic).err() => Some(EINVAL));
        }
        checks!(df(1, 1, 0, &sksm).is_ok(), df(2, 0, 0, &sksm).is_ok(),
            df(u64::from(u32::MAX), 0, 0, &sksm).is_ok());
        for (r, c, f) in [(0, 1, ring::COST_LIGHT | ring::COST_HEAVY),
            (1 << 32, 0, 0), (0, 2, 0), (0, 1 << 40, 0)] {
            eqs!(df(r, c, f, &sksm).err() => Some(EINVAL));
        }
    }

    #[test]
    fn test_compute_waits_for_the_named_render_only() {
        use crate::queue::{fs_kick_through as fkt, RenderLog, RenderMark, Through, RENDER_LOG};
        let rt = uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER;
        let ct = uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE;
        let (mut renders, mut computes, mut targets) = (0, 0, [None; 10]);
        for (&(t, prior), dst) in [(rt, 0), (rt, 0), (rt, 0), (ct, 2), (rt, 0),
            (rt, 0), (ct, 4), (ct, 1), (ct, 6), (ct, 0)].iter().zip(targets.iter_mut()) {
            let mut c = ring::DecodedCmd::zeroed();
            c.pkt_type = t as u16; c.compute.prior_render = prior;
            ring::number(&mut c, &mut renders, &mut computes);
            *dst = ring::render_target(&c);
        }
        eqs!(renders => 5,
            targets => [None, None, None, Some(2), None, None, Some(2), Some(5), None, None]);
        let (mut log, mut replay) = (ok!(RenderLog::new()), ok!(RenderLog::new()));
        let mk = |seq, pair, kick| RenderMark { seq, kick, stamp: seq, pair, initbm: false };
        for seq in 1..=5u64 { log.note(mk(seq, 0, 100 + seq)); }
        for (s, k) in [(2, 105), (4, 104)] { replay.note(mk(s, 0, k)); }
        let (last, ov) = (Some((44u32, 105u64)), Some((44, 104)));
        eqs!(log.through(2, 0) => Through::At(mk(2, 0, 102)),
            fkt(last, log.through(2, 0)) => Some((44, 102)),
            fkt(last, log.through(5, 0)) => Some((44, 105)),
            log.render_wait(2, 0, last, ov) => ov, log.render_wait(2, 0, last, last) => last,
            replay.render_wait(2, 0, last, ov) => last,
            log.through(5, 1) => Through::Nothing, fkt(None, log.through(5, 1)) => None,
            fkt(Some((44, 103)), log.through(5, 0)) => Some((44, 103)),
            fkt(None, log.through(5, 0)) => None);
        for (s, p, k) in [(6, 1, 201), (7, 0, 106)] { log.note(mk(s, p, k)); }
        eqs!(log.through(6, 1) => Through::At(mk(6, 1, 201)),
            log.through(6, 0) => Through::At(mk(5, 0, 105)),
            log.through(7, 0) => Through::At(mk(7, 0, 106)));
        log.note(mk(4, 0, 107));
        eqs!(log.through(4, 0) => Through::At(mk(4, 0, 107)),
            log.through(3, 0) => Through::At(mk(3, 0, 103)));
        let mut classic = ok!(RenderLog::new());
        for seq in 1..=3 { classic.note(mk(seq, 0, (1 << 24) - 2 + seq)); }
        for (seq, tgt) in [(1, 0xffff_ff00), (2, 0), (3, 0x100)] {
            let exp = mk(seq, 0, (1 << 24) - 2 + seq);
            eqs!(classic.through(seq, 0) => Through::At(exp), exp.classic_target() => tgt);
        }
        let (mut long, n) = (ok!(RenderLog::new()), RENDER_LOG as u64 + 3);
        for seq in 1..=n { long.note(mk(seq, 0, 1000 + seq)); }
        long.note(mk(2, 0, 9999));
        eqs!(long.through(n, 0) => Through::At(mk(n, 0, 1000 + n)),
            long.through(3, 0) => Through::Newest,
            long.through(4, 0) => Through::At(mk(4, 0, 1004)),
            long.through(n, 1) => Through::Newest);
    }

    #[test]
    fn test_g17p_render_waits_for_compute_replay() {
        use crate::queue::{render_compute_hold, CompThrough, ComputeLog, ComputeMark, KeepReason};
        let mut r = ring::DecodedCmd::zeroed();
        r.pkt_type = uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER as u16; r.cseq = 5;
        let mut log = ok!(ComputeLog::new());
        let mk = |seq, kick| ComputeMark { seq, kick, stamp: kick, ch: 0 };
        for (s, k) in [(2, 9), (3, 10), (4, 11)] { log.note(mk(s, k)); }
        let hold = |r: &ring::DecodedCmd, first| render_compute_hold(r, 4, first);
        eqs!(hold(&r, Some(3)) => None);
        r.render.ta_prior_compute = 4; eqs!(hold(&r, Some(3)) => None);
        r.render.frag_prior_compute = 3;
        eqs!(hold(&r, None) => None, hold(&r, Some(3)) => Some(KeepReason::Replay));
        r.render.ta_prior_compute = 1; eqs!(hold(&r, Some(3)) => Some(KeepReason::Barrier));
        log.note(mk(3, 12)); r.render.ta_prior_compute = 3;
        eqs!(hold(&r, Some(4)) => None, log.through(2, 0) => CompThrough::At(mk(2, 9)),
            log.through(3, 0) => CompThrough::At(mk(3, 12)));
        r.render.ta_prior_compute = 2;
        eqs!(hold(&r, Some(4)) => Some(KeepReason::Replay), hold(&r, None) => None);
    }

    #[test]
    fn test_render_exact_compute_prior_and_log() {
        use crate::queue::{
            comp_kick_through as ckt, resolve_render_compute_deps as rdeps, CompThrough,
            ComputeLog, ComputeMark, RenderLog, RenderMark, Through, COMPUTE_LOG, RENDER_LOG,
        };
        let (mut renders, mut computes) = (0u64, 0u64);
        for _ in 0..4 {
            let mut c = ring::DecodedCmd::zeroed();
            c.pkt_type = uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16;
            ring::number(&mut c, &mut renders, &mut computes);
        }
        let mut r = ring::DecodedCmd::zeroed();
        r.pkt_type = uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER as u16;
        (r.render.ta_prior_compute, r.render.frag_prior_compute) = (3, 1);
        ring::number(&mut r, &mut renders, &mut computes);
        eqs!(computes => 4, ring::render_compute_targets(&r) => (Some(2), Some(4)));
        (r.render.ta_prior_compute, r.render.frag_prior_compute) = (5, 0);
        eqs!(ring::render_compute_targets(&r) => (None, None));
        let mut log = ok!(ComputeLog::new());
        let mk = |seq, ch, kick| ComputeMark { seq, kick, stamp: seq, ch };
        for (s, c, k) in [(1, 0, 10), (2, 1, 20), (3, 0, 11), (4, 2, 30)] { log.note(mk(s, c, k)); }
        let pk = [Some((50u32, 11u64)), Some((51, 20)), Some((52, 30))];
        eqs!(ckt(pk[0], log.through(2, 0)) => Some((50, 10)),
            ckt(pk[1], log.through(2, 1)) => Some((51, 20)),
            ckt(pk[2], log.through(2, 2)) => None);
        let (mut ta, mut fs) = ([(0u32, 0u64, 0u64); 8], [(0u32, 0u64, 0u64); 4]);
        type Dep = (u32, u64, u64);
        type Case<'a> = (Option<u64>, Option<u64>, bool, &'a [Dep], &'a [Dep]);
        let cases: [Case<'_>; 3] = [
            (Some(2), Some(4), false, &[(50, 10, 1), (51, 20, 1)], &[(50, 11, 1), (52, 30, 1)]),
            (None, Some(2), true, &[(50, 10, 1), (51, 20, 1)], &[]),
            (Some(2), Some(4), true, &[(50, 11, 1), (51, 20, 1), (52, 30, 1)], &[]),
        ];
        for (tt, ft, prom, wta, wfs) in cases {
            let (tn, fn_) = rdeps(&log, &pk, tt, ft, prom, 1, &mut ta, &mut fs);
            eqs!(tn => wta.len(), &ta[..tn] => wta, fn_ => wfs.len(), &fs[..fn_] => wfs);
        }
        let (mut long, n) = (ok!(ComputeLog::new()), COMPUTE_LOG as u64 + 3);
        for seq in 1..=n { long.note(mk(seq, 0, 500 + seq)); }
        eqs!(long.through(3, 0) => CompThrough::Newest,
            long.through(4, 0) => CompThrough::At(mk(4, 0, 504)),
            long.through(n, 1) => CompThrough::Newest);
        // Stale-slot hole guard: skipping seq LOG+1 must ignore 128-stale slot 1.
        let (mut ch, mut rh) = (ok!(ComputeLog::new()), ok!(RenderLog::new()));
        let rmk = |seq, pair, kick| RenderMark { seq, kick, stamp: seq, pair, initbm: false };
        for (s, k) in [(1, 10), (2, 11)] { ch.note(mk(s, 0, k)); rh.note(rmk(s, 0, k)); }
        for seq in 3..=(COMPUTE_LOG as u64) { ch.note(mk(seq, 1, 100 + seq)); }
        for seq in 3..=(RENDER_LOG as u64) { rh.note(rmk(seq, 1, 100 + seq)); }
        ch.note(mk(COMPUTE_LOG as u64 + 2, 1, 900));
        rh.note(rmk(RENDER_LOG as u64 + 2, 1, 900));
        eqs!(ch.through(5, 0) => CompThrough::Newest, ch.through(1, 0) => CompThrough::Newest,
            ch.through(5, 1) => CompThrough::At(mk(5, 1, 105)),
            rh.through(5, 0) => Through::Newest, rh.through(1, 0) => Through::Newest,
            rh.through(5, 1) => Through::At(rmk(5, 1, 105)));
    }

    #[test]
    fn test_m5_tvb_proactive_promotion() {
        use crate::queue::{
            m5_tvb_should_latch as latch, m5_tvb_should_promote as prom,
            M5_TVB_PROMOTE_THRESHOLD_PAGES as THRESH,
        };
        eqs!(THRESH => (cmd::M5_TVB_BLOCKS * cmd::M5_PB_BLOCK_PAGES * 3 / 4) as u32);
        checks!(!latch(THRESH - 1, 1280, 720), latch(THRESH, 64, 64),
            latch(0, 1920, 1080), latch(0, 2560, 1440));
        let (mut drn, mut ndef, mut ndrn) = (0u32, 0u32, 0u32);
        checks!(prom(true, false, 1, 0, || false, || { drn += 1; true }));
        for (l, p, s, i) in [(false, false, 1, 0), (true, true, 1, 0),
            (true, false, 0, 0), (true, false, 1, 1)] {
            checks!(!prom(l, p, s, i, || { ndef += 1; false }, || { ndrn += 1; true }));
        }
        checks!(!prom(true, false, 1, 0, || true, || { ndrn += 1; true }),
            !prom(true, false, 1, 0, || false, || false));
        eqs!(drn => 1, ndef => 0, ndrn => 0);
    }

    #[test]
    fn test_progress_timeline_ordering() {
        use uapi::drm_aurora_queue_progress as Prog;
        let mut page = Prog { ring_cons: 0, pad: 0, completed_timeline: 0 };
        let (sa, sb) = (stamp_slot!(21, 0), stamp_slot!(22, 0));
        let ((f5, s5), (f6, _), (f7, s7), (f8, s8)) = (
            ok!(sa.push(false)), ok!(sb.push(true)), ok!(sb.push(true)), ok!(sa.push(false)),
        );
        // SAFETY: `page` outlives `tl` and `tl.detach()` runs before `page` drops.
        let tl = ok!(unsafe { shim::ProgressTimeline::new(&raw mut page.completed_timeline) });
        for (f, v) in [(&f5, 5), (&f6, 6), (&f7, 7), (&f8, 8)] {
            tl.arm(ok!(shim::TimelineNode::new()), f, v);
        }
        eqs!(page.completed_timeline => 0, sb.retire_hardirq(s7, 1) => 2,
            page.completed_timeline => 0, sa.retire_hardirq(s5, 1) => 1,
            page.completed_timeline => 7);
        tl.detach(); eqs!(sa.retire_hardirq(s8, 1) => 1, page.completed_timeline => 7);
    }

    #[test]
    fn test_progress_timeline_waits_for_untracked_predecessor() {
        use kernel::dma_fence::{FenceChain, RawDmaFence};
        let mut page = uapi::drm_aurora_queue_progress {
            ring_cons: 0, pad: 0, completed_timeline: 0 };
        let (so, slot) = (ok!(kernel::drm::syncobj::SyncObj::new_kunit()), stamp_slot!(23, 0));
        let ((f1, s1), (f3, s3)) = (ok!(slot.push(false)), ok!(slot.push(false)));
        so.add_point(ok!(FenceChain::new()), &f1, 1);
        let c1 = ok!(so.fence_get()); checks!(!shim::fence_is_signaled(c1.raw()));
        // SAFETY: `page` outlives `tl` and `tl.detach()` runs before `page` drops.
        let tl = ok!(unsafe { shim::ProgressTimeline::new(&raw mut page.completed_timeline) });
        let stub = shim::fence_stub();
        so.add_point(ok!(FenceChain::new()), &stub, 2);
        tl.arm_syncobj(ok!(shim::TimelineNode::new()), &so, &stub, 2);
        let c2 = ok!(so.fence_get());
        checks!(!shim::fence_is_signaled(c2.raw())); eqs!(page.completed_timeline => 0);
        so.add_point(ok!(FenceChain::new()), &f3, 3);
        tl.arm_syncobj(ok!(shim::TimelineNode::new()), &so, &f3, 3);
        eqs!(page.completed_timeline => 0, slot.retire_hardirq(s1, 1) => 1);
        ok!(shim::fence_wait(c1.raw(), 1000)); ok!(shim::fence_wait(c2.raw(), 1000));
        eqs!(page.completed_timeline => 2, slot.retire_hardirq(s3, 1) => 1,
            page.completed_timeline => 3);
        tl.detach();
    }

    #[test]
    fn test_classic_mesh_renders_exclude_other_vms() {
        let slot = stamp_slot!(3);
        let ((plain, _), (mesh, last)) = (ok!(slot.push(false)), ok!(slot.push(false)));
        let (mut tr, mut wait) = (ok!(fw::ClassicEngineTrack::new()), None);
        ok!(tr.claim_render(1, false));
        tr.note_render(1, &plain, false, false); tr.release_render(1, false);
        checks!(!tr.render_blockers(2, false, &mut wait), wait.is_none(),
            !tr.render_blockers(2, true, &mut wait), wait.is_some());
        wait = None; checks!(!tr.render_blockers(1, true, &mut wait), wait.is_none());
        ok!(tr.claim_render(1, true)); checks!(tr.render_blockers(2, false, &mut wait));
        tr.note_render(1, &mesh, true, false); tr.release_render(1, true);
        for m in [false, true] {
            wait = None; checks!(!tr.render_blockers(2, m, &mut wait), wait.is_some());
        }
        eqs!(slot.retire_hardirq(last, 1) => 2);
        wait = None; checks!(!tr.render_blockers(2, true, &mut wait), wait.is_none());
    }

    #[test]
    fn test_classic_initbm_runs_alone() {
        use vm::classic_initbm;
        checks!(classic_initbm(0, false, 1, 1), classic_initbm(2, true, 1, 1),
            classic_initbm(2, false, 1, 2), !classic_initbm(2, false, 1, 1));
        let slot = stamp_slot!(3);
        let ((other, os), (prime, ps)) = (ok!(slot.push(false)), ok!(slot.push(false)));
        let (mut tr, mut wait) = (ok!(fw::ClassicEngineTrack::new()), None);
        checks!(!tr.engine_busy(&mut wait), wait.is_none());
        ok!(tr.claim_render(2, false)); checks!(tr.engine_busy(&mut wait), wait.is_none());
        tr.note_render(2, &other, false, false); tr.release_render(2, false);
        checks!(tr.engine_busy(&mut wait), wait.is_some());
        let turn = fw::ClassicTurn { queue: 5, prio: 2 };
        tr.hold_drain(turn, wait.take(), 100);
        checks!(tr.drain_holder(6, 100), !tr.drain_holder(5, 100));
        eqs!(slot.retire_hardirq(os, 1) => 1);
        checks!(tr.drain_holder(6, 200), !tr.drain_holder(6, 200 + fw::CLASSIC_WAITER_GRACE_NS),
            !tr.engine_busy(&mut wait));
        tr.hold_drain(turn, None, 300); tr.release_drain(5); checks!(!tr.drain_holder(6, 300));
        ok!(tr.claim_render(1, false));
        tr.note_render(1, &prime, false, true); tr.release_render(1, false);
        checks!(tr.initbm_blocker().is_some()); eqs!(slot.retire_hardirq(ps, 2) => 1);
        checks!(tr.initbm_blocker().is_none(), !tr.engine_busy(&mut wait));
    }

    #[test]
    fn test_classic_initbm_live_count() {
        use core::sync::atomic::{AtomicU32, Ordering};
        let live = ok!(kernel::sync::Arc::new(AtomicU32::new(0), GFP_KERNEL));
        let cnt = || live.load(Ordering::Acquire);
        let (a, b) = (stamp_slot!(3), stamp_slot!(4));
        let (_, s1) = ok!(a.push(false));
        a.note_initbm(s1, &live); a.note_initbm(s1, &live); eqs!(cnt() => 1);
        let ((_, s2), (_, s3)) = (ok!(a.push(false)), ok!(b.push(false)));
        b.note_initbm(s3, &live); eqs!(cnt() => 2);
        a.note_initbm(s1, &live); eqs!(cnt() => 2, a.retire_hardirq(s2, 1) => 2, cnt() => 1);
        b.abort_all(ECANCELED); eqs!(cnt() => 0);
        let (_, s4) = ok!(a.push(false));
        a.note_initbm(s4, &live); eqs!(cnt() => 1);
        checks!(a.rollback(s4, ECANCELED)); eqs!(cnt() => 0);
    }

    const ADM_A: u64 = 1;
    const ADM_B: u64 = 2;
    const ADM_C: u64 = 3;
    const ADM_EX: bool = true;
    const ADM_CO: bool = false;
    fn adm_ended(mask: u64) -> impl Fn(&u32) -> bool { move |job| mask & (1 << job) != 0 }
    fn adm_run(steps: &[(bool, u64, u32, u64, Option<u32>)]) -> admission::Admission<u32> {
        let mut g = admission::Admission::<u32>::new();
        for &(ex, c, j, m, want) in steps {
            let e = adm_ended(m);
            eqs!(if ex { g.exclusive(c, &j, e) } else { g.compute(c, &j, e) } => want);
        }
        g
    }
    #[test]
    fn test_admission_one_client_s_exclusive_commands_run_together() {
        checks!(adm_run(&[(ADM_EX, ADM_A, 1, 0, None), (ADM_EX, ADM_A, 2, 0, None),
            (ADM_EX, ADM_A, 1, 0, None)]).busy());
    }
    #[test]
    fn test_admission_another_client_s_exclusive_command_waits_for_the_running_one() {
        adm_run(&[(ADM_EX, ADM_A, 1, 0, None), (ADM_EX, ADM_B, 2, 0, Some(1)),
            (ADM_EX, ADM_B, 2, 0, Some(1)), (ADM_EX, ADM_B, 2, 1 << 1, None)]);
    }
    #[test]
    fn test_admission_the_first_refused_client_goes_before_the_holder_s_next_command() {
        adm_run(&[(ADM_EX, ADM_A, 1, 0, None), (ADM_EX, ADM_B, 2, 0, Some(1)),
            (ADM_EX, ADM_A, 3, 0, Some(2)), (ADM_EX, ADM_C, 4, 0, Some(1)),
            (ADM_EX, ADM_A, 3, 1 << 1, Some(2)), (ADM_EX, ADM_B, 2, 1 << 1, None),
            (ADM_EX, ADM_A, 3, 1 << 1, Some(2)), (ADM_EX, ADM_A, 3, 1 << 1 | 1 << 2, None)]);
    }
    #[test]
    fn test_admission_a_refused_command_that_ended_gives_up_its_place() {
        adm_run(&[(ADM_EX, ADM_A, 1, 0, None), (ADM_EX, ADM_B, 2, 0, Some(1)),
            (ADM_EX, ADM_A, 3, 1 << 2, None)]);
    }
    #[test]
    fn test_admission_a_client_with_the_limit_in_flight_waits_for_one_of_its_own() {
        let mut g = admission::Admission::<u32>::new();
        for j in 0..16u32 { eqs!(g.exclusive(ADM_A, &j, adm_ended(0)) => None); }
        eqs!(g.exclusive(ADM_A, &40, adm_ended(0)) => Some(0),
            g.exclusive(ADM_A, &40, adm_ended(1 << 5)) => None);
    }
    #[test]
    fn test_admission_other_clients_compute_waits_for_a_exclusive_command() {
        checks!(!adm_run(&[(ADM_CO, ADM_B, 9, 0, None)]).busy());
        adm_run(&[(ADM_EX, ADM_A, 1, 0, None), (ADM_CO, ADM_A, 2, 0, None),
            (ADM_CO, ADM_B, 3, 0, Some(1)), (ADM_CO, ADM_C, 4, 0, Some(1)),
            (ADM_CO, ADM_C, 4, 1 << 1, None), (ADM_CO, ADM_B, 3, 1 << 1, None)]);
    }
    #[test]
    fn test_admission_a_compute_command_that_waited_runs_before_more_exclusive_work() {
        adm_run(&[(ADM_EX, ADM_A, 1, 0, None), (ADM_CO, ADM_B, 2, 0, Some(1)),
            (ADM_EX, ADM_A, 3, 0, Some(2)), (ADM_CO, ADM_B, 2, 1 << 1, None),
            (ADM_EX, ADM_A, 3, 1 << 1, Some(2)), (ADM_EX, ADM_A, 3, 1 << 1 | 1 << 2, None),
            (ADM_CO, ADM_B, 4, 1 << 1 | 1 << 2, Some(3))]);
    }
    #[test]
    fn test_admission_a_waiting_compute_command_does_not_hold_its_own_client_s_exclusive() {
        adm_run(&[(ADM_EX, ADM_A, 1, 0, None), (ADM_CO, ADM_B, 2, 0, Some(1)),
            (ADM_EX, ADM_B, 3, 0, Some(1)), (ADM_EX, ADM_B, 3, 1 << 1, None)]);
    }
    #[test]
    fn test_admission_a_waiting_compute_command_that_ended_gives_up_its_turn() {
        checks!(!adm_run(&[(ADM_EX, ADM_A, 1, 0, None), (ADM_CO, ADM_B, 2, 0, Some(1)),
            (ADM_EX, ADM_A, 3, 1 << 2, None),
            (ADM_CO, ADM_B, 5, 1 << 1 | 1 << 2 | 1 << 3, None)]).busy());
    }
    #[test]
    fn test_admission_a_waiting_compute_command_and_a_refused_client_both_get_their_turn() {
        let (f, c) = (1 << 1, 1 << 1 | 1 << 3);
        checks!(!adm_run(&[(ADM_EX, ADM_A, 1, 0, None), (ADM_EX, ADM_B, 2, 0, Some(1)),
            (ADM_CO, ADM_C, 3, 0, Some(1)), (ADM_EX, ADM_A, 4, 0, Some(3)),
            (ADM_CO, ADM_C, 3, f, None), (ADM_EX, ADM_B, 2, f, Some(3)),
            (ADM_EX, ADM_A, 4, f, Some(3)), (ADM_EX, ADM_A, 4, c, Some(2)),
            (ADM_EX, ADM_B, 2, c, None), (ADM_EX, ADM_A, 4, c, Some(2)),
            (ADM_EX, ADM_A, 4, c | 1 << 2, None),
            (ADM_CO, ADM_C, 5, c | 1 << 2 | 1 << 4, None)]).busy());
    }
    #[test]
    fn test_admission_everything_ended_leaves_nothing_behind() {
        checks!(!adm_run(&[(ADM_EX, ADM_A, 1, 0, None), (ADM_EX, ADM_B, 2, 0, Some(1)),
            (ADM_CO, ADM_C, 3, 0, Some(1)), (ADM_CO, ADM_C, 3, 0b1110, None)]).busy());
    }
    #[test]
    fn test_admission_job_ends_with_its_command() {
        let (slot, dropped) = (stamp_slot!(3), ok!(admission::Job::new()));
        drop(admission::Ticket::new(dropped.clone()));
        checks!(dropped.ended(), dropped.wait_committed(1).is_ok());
        let job = ok!(admission::Job::new());
        let ticket = admission::Ticket::new(job.clone());
        checks!(!job.ended(), job.fence().is_none());
        eqs!(job.wait_committed(1).err() => Some(ETIMEDOUT));
        let (fence, stamp) = ok!(slot.push(false)); ticket.commit(&fence);
        checks!(!job.ended(), job.wait_committed(1).is_ok(), job.fence().is_some());
        eqs!(slot.retire_hardirq(stamp, 1) => 1);
        checks!(job.ended(), job != dropped && job == job.clone());
    }

    #[test]
    fn test_sksm_policy_matches_stock() {
        use uapi::{
            drm_aurora_queue_priority_DRM_AURORA_PRIORITY_HIGH as HIGH,
            drm_aurora_queue_priority_DRM_AURORA_PRIORITY_LOW as LOW,
            drm_aurora_queue_priority_DRM_AURORA_PRIORITY_MEDIUM as MEDIUM,
            drm_aurora_queue_priority_DRM_AURORA_PRIORITY_REALTIME as REALTIME,
        };
        for (p, m5, want) in [
            (HIGH, false, (1, 2, 0x0f, 0x2000)), (MEDIUM, false, (2, 2, 0x0f, 0x2000)),
            (LOW, false, (3, 2, 0x0f, 0x2000)), (HIGH, true, (1, 0, 20, 8192)),
            (MEDIUM, true, (2, 2, 4, 8192)), (LOW, true, (3, 0, 20, 8192)),
        ] {
            let s = ok!(cmd::SksmPolicy::of(p, m5));
            eqs!((s.prio, s.policy, s.qos_class, s.qos_share) => want);
        }
        checks!(cmd::SksmPolicy::of(REALTIME, false).is_err());
        let med = ok!(cmd::SksmPolicy::of(MEDIUM, true));
        let hi = ok!(cmd::SksmPolicy::of(HIGH, true));
        let (mut rec, mut g17p) = ([0u8; 0x80], [0u8; 0xc0]);
        cmd::encode_sksm_queue_record(&mut rec, true, 1, 2, 3, 4, &med, 7);
        check_words!(rd32, &rec; 0x28 => 2, 0x2c => 2, 0x3c => 2);
        eqs!((&rec[0x30..0x36], rd32(&rec, 0x34) >> 16) => (&[0u8; 6][..], 0xffff));
        rec[0x40..0x44].copy_from_slice(&5u32.to_le_bytes());
        cmd::put_sksm_queue_record_policy(&mut rec, true, &med); eqs!(rd32(&rec, 0x40) => 5);
        cmd::put_sksm_queue_record_policy(&mut rec, true, &hi);
        check_words!(rd32, &rec; 0x28 => 1, 0x3c => 0, 0x40 => u32::MAX);
        eqs!(&rec[0x30..0x38] => &[0, 0, 0, 0, 0xff, 0xff, 0xff, 0xff]);
        let low = ok!(cmd::SksmPolicy::of(LOW, false));
        cmd::encode_sksm_queue_record(&mut g17p, false, 1, 2, 3, 4, &low, 7);
        check_words!(rd32, &g17p; 0x28 => 3, 0x40 => 2, 0x48 => 7);
    }

    #[test]
    fn test_packet_flags_match_stock() {
        use uapi::{
            drm_aurora_compute_flags_DRM_AURORA_COMPUTE_AS_BUILD as AS_BUILD,
            drm_aurora_compute_flags_DRM_AURORA_COMPUTE_NO_QUERY_ACCESS as NO_QUERY,
            drm_aurora_compute_flags_DRM_AURORA_COMPUTE_USES_MATRIX as MATRIX,
            drm_aurora_compute_flags_DRM_AURORA_COMPUTE_VISIBLE_COMPLETION as VISIBLE,
            drm_aurora_render_flags_DRM_AURORA_RENDER_DBIAS_IS_INT as DBIAS,
            drm_aurora_render_flags_DRM_AURORA_RENDER_FEW_PRIMITIVES as FEW,
            drm_aurora_render_flags_DRM_AURORA_RENDER_MESH_OUTPUT as MESH,
            drm_aurora_render_flags_DRM_AURORA_RENDER_NO_VERTEX_CLUSTERING as NO_CLUSTER,
            drm_aurora_render_flags_DRM_AURORA_RENDER_PROCESS_EMPTY_TILES as EMPTY,
            drm_aurora_render_flags_DRM_AURORA_RENDER_SHADER_WRITES as WRITES,
            drm_aurora_render_flags_DRM_AURORA_RENDER_VERTEX_SCRATCH as SCRATCH,
            drm_aurora_render_flags_DRM_AURORA_RENDER_WHOLE_ATTACHMENTS as WHOLE,
        };
        const COMMON: u32 = EMPTY | DBIAS | FEW | MESH;
        let render = |flags, lim: &ring::RenderLimits| pkt_decode_render(
            &uapi::drm_aurora_pkt_render {
                render_flags: flags, width_px: 64, height_px: 64, layers: 1, samples: 1,
                sample_size_bytes: 8, utile_width_px: 32, utile_height_px: 32,
                vdm_ctrl_stream_base: 0x10_1000_0000, isp_scissor_base: 0x10_1000_1000,
                ..Default::default()
            },
            lim,
        );
        let compute = |flags, lim: &ring::RenderLimits| pkt_decode_compute(
            &uapi::drm_aurora_pkt_compute {
                cdm_ctrl_stream_base: 0x10_0000_4000, cdm_ctrl_stream_end: 0x10_0000_8000,
                compute_flags: flags, ..Default::default()
            },
            lim,
        );
        for (id, takes, ctakes) in [
            (0x8122, COMMON | NO_CLUSTER, AS_BUILD | NO_QUERY),
            (0x6030, COMMON | NO_CLUSTER, AS_BUILD | NO_QUERY),
            (0x6031, COMMON | NO_CLUSTER, AS_BUILD | NO_QUERY),
            (0x6032, COMMON | NO_CLUSTER, AS_BUILD | NO_QUERY),
            (0x6034, COMMON | NO_CLUSTER, AS_BUILD | NO_QUERY),
            (0x8132, COMMON, AS_BUILD | NO_QUERY), (0x8140, COMMON, AS_BUILD | NO_QUERY),
            (0x6050, COMMON | WRITES | WHOLE, MATRIX | VISIBLE | NO_QUERY | ring::COST_MASK),
        ] {
            let spec = ok!(chip::lookup_by_id(id));
            let lim = ring::RenderLimits::of(spec);
            checks!(render(takes, &lim).is_ok());
            for bit in 0..32 {
                let f = 1u32 << bit;
                let rexp = if takes & f != 0 { Ok(()) }
                    else if f == SCRATCH && spec.is_classic() { Err(EOPNOTSUPP) }
                    else { Err(EINVAL) };
                eqs!(render(f, &lim) => rexp,
                    compute(f, &lim) => if ctakes & f != 0 { Ok(()) } else { Err(EINVAL) });
            }
        }
    }

    #[test]
    fn test_uat_sparse_single_page_and_permissions() {
        let mut pt = ok!(uat::PgTable::new(core::ptr::null_mut()));
        let ro = uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_READ;
        let wo = uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_WRITE;
        let (p_wo, p_no) = (uat::encode_user_pte(0x5000_0000, wo),
            uat::encode_user_pte(0x5000_0000, 0));
        checks!(p_wo & (1 << 53) != 0, p_wo & (1 << 54) == 0,
            p_no & (1 << 53) != 0, p_no & (1 << 54) != 0);
        ok!(pt.map_user_range(0x1_0000_0000, 0x6000_0000, 4 * 16384, ro, true));
        ok!(pt.map_user_range(0x1_0000_0000, 0x7000_0000, 16384, ro, true));
        eqs!(pt.lookup(0x1_0000_0000) & uat::PTE_ADDR_MASK => 0x7000_0000);
        for i in 1..4u64 {
            eqs!(pt.lookup(0x1_0000_0000 + i * 16384) & uat::PTE_ADDR_MASK => 0x6000_0000);
        }
        eqs!(pt.unmap_range(0x1_0000_0000, 4 * 16384) => 4);
    }

    #[test]
    fn test_classic_qinfo_and_sched_ctx_encoders() {
        let (mut sctx, mut notif, mut qbuf) = ([0u8; 0x38], [0u8; 0x118], kbuf!(0x24c0));
        cmd::encode_classic_sched_ctx(&mut sctx);
        eqs!(sctx[0x00] => 0xff, sctx[0x01] => 0xff, sctx[0x05] => 0x01,
            sctx[0x26] => 0x02, sctx[0x33] => 0xff);
        cmd::encode_classic_notifier(&mut notif, 0xffff_fc20_0000_4000, 7);
        eqs!(rd64(&notif, 0x00) => 0xffff_fc20_0000_4000);
        check_words!(rd32, &notif; 0x24 => 7, 0x114 => 1);
        for (is_g15s, hdr) in [(false, 0x80u64), (true, 0x88u64)] {
            cmd::encode_classic_qinfo(&mut qbuf, is_g15s, 0xffff_fc20_0001_0000,
                0xffff_fc20_0002_0000, 0xffff_fc20_0003_0000, 0xffff_fc20_0004_0000,
                0xffff_fc20_0005_0000);
            check_words!(rd64, &qbuf; 0x18 => 0xffff_fc20_0004_0000 + hdr,
                0x78 => 0xffff_fc20_0005_0000, 0x80 => if is_g15s { 4 } else { 0 });
        }
    }

    #[test]
    fn test_initdata_mmio_regmap_all_chips() {
        let (esz, mut hw) = (core::mem::size_of::<abi::FwRegmapEntry>(), kbuf!(0x2000));
        for spec in &chip::CHIPS {
            hw.fill(0); initdata::populate_mmio_regmap(spec, spec.default_sgx_phys, None, &mut hw);
            let s17 = 0x640 + 17 * esz;
            checks!(rd64(&hw, 0x640) != 0, rd64(&hw, 0x648) >= initdata::FW_MMIO_APERTURE_42BIT,
                rd32(&hw, s17 + 0x10) != 0);
            eqs!(rd64(&hw, s17) => spec.default_sgx_phys);
            if spec.chip_id == 0x6050 {
                let s3 = ok!(spec.mmio.windows.iter().find(|w| w.slot == 3));
                for i in 1..s3.count() { eqs!(s3.instance(i) - s3.instance(i - 1) => 0x200_0000); }
                eqs!(rd32(&hw, 0x640 + 3 * esz + 0x10) => s3.elem_size * s3.count() as u32);
            }
        }
        let ultra = ok!(chip::select_t6050(0x0b06_1100, 0x0002_040a));
        let win = |s: u8| ultra.mmio.windows.iter().find(|w| w.slot == s);
        eqs!((ok!(win(3)).count(), ok!(win(20)).count(), ok!(win(24)).count()) => (8, 12, 8),
            ok!(win(20)).instance(8) => 0x35a_8000, ok!(win(24)).instance(4) => 0x40_00ec_0000,
            (ok!(win(13)).count(), ok!(win(59)).count()) => (1, 4));
        hw.fill(0); initdata::populate_mmio_regmap(ultra, ultra.default_sgx_phys, None, &mut hw);
        for (slot, total) in [(20usize, 12 * 0x40000u32), (24, 8 * 0x10000), (59, 4 * 0x60000)] {
            let o = 0x640 + slot * esz;
            eqs!(rd64(&hw, o) => ultra.default_sgx_phys + ok!(win(slot as u8)).instance(0),
                rd32(&hw, o + 0x10) => total);
        }
    }

    #[test]
    fn test_classic_governor_as_stock() {
        use power::{
            demand, smooth, top_of, utilization, Governor, FLOOR, PSTATE_MAX as PMAX,
            RAMP_WINDOW_NS as RAMP, WINDOW_NS as W,
        };
        const TOP: u32 = 9;
        const T: u64 = 1_000_000_000;
        eqs!(utilization(W / 4, W) => 25, utilization(2 * W, W) => 100,
            utilization(0, 0) => 100, utilization(u64::MAX, u64::MAX) => 100,
            smooth(100, 0, W) => 75, smooth(100, 0, 4 * W) => 0,
            demand(FLOOR, 70, 0, TOP) => TOP, demand(4, 50, 0, TOP) => 5,
            demand(TOP, 5, 80, TOP) => TOP, demand(6, 20, 20, TOP) => 5,
            demand(TOP, 0, 5, TOP) => FLOOR, demand(FLOOR, 25, 24, TOP) => FLOOR,
            (top_of(10), top_of(11), top_of(12), top_of(0)) => (9, 10, PMAX, FLOOR));
        let started = |top| {
            let mut g = Governor::new(TOP); eqs!(g.govern(T, TOP, false) => FLOOR); g.top = top; g
        };
        let mut g = started(TOP);
        for dt in [1_000_000, 3_000_000] { g.busy(T + dt); }
        for dt in [6_000_000, 9_000_000] { g.idle(T + dt); }
        eqs!(g.govern(T + W - 1, TOP, false) => FLOOR,
            g.govern(T + W, TOP, false) => FLOOR, g.average => 6);
        let (mut g, mut now, mut passes) = (started(TOP), T + 8 * W, 0);
        g.busy(T); for n in 1..=8 { eqs!(g.govern(T + n * W, TOP, true) => TOP); }
        eqs!(g.steady_until(TOP) => Some(now + W), g.next_check(now, TOP) => Some(W),
            g.govern(now + W - 1, TOP, true) => TOP, g.steady_until(TOP) => Some(now + W));
        g.idle(now); eqs!(g.steady_until(TOP) => None);
        while g.decaying() {
            eqs!(g.next_check(now, TOP) => Some(W));
            now += W; g.govern(now, TOP, false); passes += 1; checks!(passes <= 10);
        }
        checks!(g.demand == FLOOR && passes > 1); eqs!(g.next_check(now, TOP) => None);
        let (mut g, mut t) = (started(PMAX), T);
        for _ in 0..20 { g.busy(t); g.idle(t + 200_000); t += 250_000; }
        g.busy(t); eqs!(g.govern(t, PMAX, true) => PMAX);
        let mut g = started(PMAX);
        g.busy(T); g.idle(T + 2_500_000); g.busy(T + RAMP);
        eqs!(g.govern(T + RAMP, PMAX, true) => FLOOR + 1);
        let (mut g, mut now) = (started(PMAX), T);
        for _ in 0..10 {
            g.busy(now); checks!(g.govern(now + 2_500_000, PMAX, true) <= FLOOR + 1);
            g.idle(now + 2_500_000); now += 16_666_667;
            checks!(g.govern(now, PMAX, false) <= FLOOR + 1);
        }
        eqs!(g.demand => FLOOR);
    }

    #[test]
    fn test_classic_clpc_busy_share() {
        use power::{
            classic_next_check, permille_of, ClpcBusyAction as A, ClpcBusyShare,
            CLPC_BUSY_IDLE_RESET_NS as IDLE_RST, CLPC_BUSY_LONG_NS as LONG_NS,
            CLPC_BUSY_WINDOW_NS as WIN,
        };
        const T0: u64 = 2_000_000_000;
        eqs!(
            permille_of(0, WIN) => 0,
            permille_of(WIN / 4, WIN) => 250,
            permille_of(2 * WIN, WIN) => 1000,
            permille_of(0, 0) => 1000,
            classic_next_check(None, Some(IDLE_RST)) => Some(IDLE_RST),
            classic_next_check(Some(20_000_000), Some(IDLE_RST)) => Some(20_000_000),
            classic_next_check(Some(IDLE_RST), Some(5_000_000)) => Some(5_000_000),
            classic_next_check(None, None) => None
        );

        // Light paced workload: 2 ms busy per 20 ms over 200 ms -> ~100 permille, then idle clear.
        let mut s = ClpcBusyShare::new();
        let mut t = T0;
        let mut got = None;
        for _ in 0..10 {
            if let Some(act) = s.on_publish(t) { got = Some(act); }
            if let Some(act) = s.on_drain(t + 2_000_000) { got = Some(act); }
            t += 20_000_000;
        }
        let act = got.or_else(|| s.on_service(T0 + WIN, false));
        eqs!(act => Some(A::Set(100)));
        // After drain, idle-clear timer is armed even if governor is at FLOOR.
        checks!(s.next_check(T0 + WIN).is_some());
        // Once idle reaches CLPC_BUSY_IDLE_RESET_NS from last drain, emits Clear and stops timer.
        let last_drain = T0 + 9 * 20_000_000 + 2_000_000;
        eqs!(
            s.on_service(last_drain + IDLE_RST - 1, false) => None,
            s.on_service(last_drain + IDLE_RST, false) => Some(A::Clear),
            s.next_check(last_drain + IDLE_RST) => None
        );

        // Sustained continuous run while below top lifts immediately at CLPC_BUSY_LONG_NS.
        let mut s2 = ClpcBusyShare::new();
        eqs!(s2.on_publish(T0) => None);
        eqs!(s2.on_drain(T0 + 20_000_000) => None);
        eqs!(s2.on_publish(T0 + 110_000_000) => None);
        eqs!(s2.on_drain(T0 + 120_000_000) => None);
        eqs!(s2.on_service(T0 + WIN, false) => Some(A::Set(150)));
        // Next burst within idle-reset keeps below_top; running LONG_NS lifts to 1000.
        let t_burst = T0 + WIN + 10_000_000;
        eqs!(s2.on_publish(t_burst) => None);
        eqs!(s2.steady_until() => None);
        eqs!(s2.on_service(t_burst + LONG_NS, true) => Some(A::Set(1000)));
        checks!(s2.steady_until().is_some());

        // Resume after >= IDLE_RST clears stale busy share so cold bursts start at top column.
        let mut s3 = ClpcBusyShare::new();
        let _ = s3.on_publish(T0);
        let _ = s3.on_drain(T0 + 5_000_000);
        eqs!(s3.on_publish(T0 + 5_000_000 + IDLE_RST) => Some(A::Clear));
    }

    #[test]
    fn test_m5_region_c_freelist_and_canonical_resv() {
        let mut rc = kbuf!(0x1ca0);
        initdata::encode_m5_region_c(&mut rc, 13, 0x1_8244, 3500);
        check_words!(rd32, &rc; 0x0024 => 0xbb8, 0x0030 => 1, 0x0034 => 1, 0x0038 => 1,
            0x0040 => 0x78, 0x0062 => 1, 0x0066 => 1, 0x006a => 3, 0x007c => 1,
            0x0088 => 0x1_8244, 0x008c => 1300, 0x0090 => 1300, 0x009c => 1400, 0x07c8 => 3500,
            0x07e4 => 0x3f19_999a, 0x07f4 => 1, 0x09a0 => 0x28, 0x09c0 => 2, 0x09c4 => 40,
            0x09d4 => 50, 0x09e0 => 50, 0x1c30 => 250, 0x1c80 => 0x300, 0x1c84 => 0x100);
        check_words!(rd16, &rc; 0x0058 => 0xffff, 0x005a => 0x28, 0x005c => 0xffff);
        eqs!(*ok!(rc.get(0x006e)) => 1, *ok!(rc.get(0x1c45)) => 1);
        let mut fl = [0u8; 0x100];
        cmd::encode_sksm_freelist_m5(&mut fl, 1, 0x11_0000_0000, 0x11_0001_0000,
            0xffff_fe00_0000_0000, 8, 8192, 0x40_0000, 0x4000, false);
        check_words!(rd32, &fl; 0x7c => 1, 0x80 => 1);
        cmd::encode_sksm_freelist_m5(&mut fl, 129, 0x12_0000_0000, 0x12_0001_0000,
            0xffff_fe00_0000_0000, 16, 16384, 0x40_0000, 0x4000, true);
        check_words!(rd32, &fl; 0x7c => 0, 0x80 => 4);
        let m5 = ok!(chip::CHIPS.iter().find(|c| c.chip_id == 0x6050));
        let ov = |a, b| vm::Vm::va_overlaps_reserved(m5, 0x10_0000_0000, 0x10_0200_0000, a, b);
        checks!(ov(0x80_0400_0000, 0x80_0440_0000), ov(0x81_0000_0000, 0x81_0004_0000),
            !ov(0x71_0000_0000, 0x71_0004_0000));
    }

    fn assert_disjoint_aligned(ranges: &[(u64, u64)]) {
        let mask = (chip::PAGE_SIZE as u64) - 1;
        for (i, &(a, an)) in ranges.iter().enumerate() {
            if an == 0 { continue; }
            eqs!(a & mask => 0, an & mask => 0);
            for &(b, bn) in ok!(ranges.get(i + 1..)) {
                checks!(bn == 0 || a + an <= b || b + bn <= a);
            }
        }
    }

    #[test]
    fn test_graph_range_tables_and_classic_spans() {
        use queue::{
            ClientPerm as Cp, CompObj as Co, RendObj as Ro, SksmComputeLayout as CLay,
            SksmRenderLayout as RLay,
        };
        let (m5, g17p) = (ok!(chip::lookup_by_id(0x6050)), ok!(chip::lookup_by_id(0x8140)));
        let page = chip::PAGE_SIZE as u64;
        for (spec, is_m5, ckib, rkib) in [
            (g17p, false, 23_616, 55_456), (m5, true, 40_976, 35_168),
        ] {
            let mut all: KVec<(u64, u64)> = KVec::new();
            let mut check = |cl: &[(u64, u64)], lo: &[(u64, u64)]| {
                assert_disjoint_aligned(cl);
                for &(va, n) in lo.iter().filter(|r| r.1 != 0) { checks!(cl.contains(&(va, n))); }
                for &(va, n) in cl.iter().filter(|r| r.1 != 0) {
                    checks!(vm::Vm::va_overlaps_reserved(spec, 0, 0, va, va + page),
                        vm::Vm::va_overlaps_reserved(spec, 0, 0, va + n - page, va + n));
                    ok!(all.push((va, n), GFP_KERNEL));
                }
            };
            for qid in 32..64u32 {
                let lay = CLay::new(is_m5, qid);
                check(&lay.client_ranges(), &lay.lower_ranges());
                eqs!(lay.pinned_bytes() => ckib * 1024);
            }
            for pair in 0..fw::SKSM_RENDER_GRAPH_SLOTS as u32 {
                let lay = RLay::new(cmd::PbLayout::new(is_m5, 24 << 30), pair);
                check(&lay.client_ranges(), &lay.lower_ranges());
                let (n, blk, stride) = lay.tvb_geometry();
                checks!(n >= 1 && blk as u64 <= stride);
                eqs!(lay.range(Ro::Tvb).1 => (n as u64 - 1) * stride + blk as u64,
                    lay.pinned_bytes() => rkib * 1024);
            }
            assert_disjoint_aligned(&all);
        }
        for m in &queue::SKSM_COMPUTE_MAPS {
            checks!(m.perm(true) != Cp::FwRw);
            if matches!(m.obj, Co::KickRing | Co::Descriptors) {
                for m5 in [false, true] { checks!(matches!(m.perm(m5), Cp::Ro | Cp::None)); }
            }
        }
        for m in &queue::SKSM_RENDER_MAPS {
            checks!(m.perm(true) != Cp::FwRw);
            if matches!(m.obj, Ro::TaKickRing | Ro::FsKickRing | Ro::Descriptors) {
                for m5 in [false, true] { eqs!(m.perm(m5) => Cp::Ro); }
            }
        }
        let ranges = &vm::CLASSIC_RENDER_CLIENT_RANGES;
        eqs!(vm::CLASSIC_RENDER_POOL_BYTES => 150_928 * 1024,
            ranges.len() => 6 + vm::CLASSIC_RENDER_SLOTS);
        for s in 0..vm::CLASSIC_RENDER_SLOTS {
            let (base, size) = *ok!(ranges.get(6 + s));
            checks!(size >= 0x28_0000 + vm::CLASSIC_TILEMAP_BYTES as u64);
            if s + 1 < vm::CLASSIC_RENDER_SLOTS {
                checks!(base + size <= ok!(ranges.get(7 + s)).0);
            }
        }
    }

    #[test]
    fn test_sksm_pool_tables_in_place() {
        for (is_m5, is_render) in [(false, false), (false, true), (true, false), (true, true)] {
            let l = queue::SksmPoolLayout::new(is_m5, is_render, 0x70_0410_0000);
            let mut buf = wire_buf(l.table_bytes); l.encode_tables(&mut buf);
            let (spans, mut mis, mut out) = (l.table_spans(), 0usize, 0usize);
            for q in 0..l.table_bytes / 8 {
                let (off, want) = (q * 8, rd64(&buf, q * 8));
                if l.table_qword(q) != want { mis += 1; }
                if want != 0 && !spans.iter().any(|&(o, n)| (o..o + n).contains(&off)) { out += 1; }
            }
            let written: usize = spans.iter().map(|&(_, n)| n).sum();
            eqs!(mis => 0, out => 0); checks!(written * 8 <= l.table_bytes);
        }
    }

    #[test]
    fn test_sksm_pool_tables_reseed() {
        for (is_m5, is_render) in [(false, false), (false, true), (true, false), (true, true)] {
            let gva = 0x70_0410_0000u64;
            let l = queue::SksmPoolLayout::new(is_m5, is_render, gva);
            checks!(l.table_bytes < l.total);
            eqs!(l.total => l.table_bytes + l.blocks * l.blk_bytes);
            let mut fresh = wire_buf(l.table_bytes);
            let mut dirty = wire_buf_fill(l.table_bytes, 0xa5);
            l.encode_tables(&mut fresh); l.encode_tables(&mut dirty);
            let first = gva + l.table_bytes as u64;
            eqs!(rd64(&fresh, 0) => first); checks!(dirty[..] == fresh[..]);
            if !is_m5 {
                let st = if is_render { 0x40 } else { 8 };
                eqs!(rd64(&fresh, 0x20_0000 + st) & 0x0000_ffff_ffff_f000 =>
                    first + l.blk_bytes as u64);
            }
        }
    }

    #[test]
    fn test_isp_bgobjvals() {
        let mut pkt = uapi::drm_aurora_pkt_render { isp_bgobjvals: 0x5a, ..Default::default() };
        eqs!(cmd::isp_bgobjvals(&pkt) => 0x35a);
        pkt.isp_bgobjvals = 0x0012_345a; eqs!(cmd::isp_bgobjvals(&pkt) => 0x0012_345a);
    }

    #[test]
    fn test_tvb_firmware_step_and_budget() {
        for (m5, slots, bytes) in [
            (true, cmd::PbLayout::new(true, 24 << 30).slots, 0x80000u64),
            (false, cmd::G17P_PB_BLOCK_SLOTS, 0x20000),
        ] {
            let lay = tvb::Layout::new(cmd::PbLayout::new(m5, 24 << 30));
            let (lim, room) = (128u64 << 20, (128u64 << 20) - (128u64 << 20) / 8);
            eqs!(lay.step(48, room - 10 * bytes, lim) => 10,
                lay.step(48, room - 10 * bytes + 1, lim) => 0,
                lay.step(48, u64::MAX, lim) => 0, lay.step(48, 0, 0) => 10,
                lay.step(slots - 4, room - 3 * bytes, lim) => 3,
                lay.step(slots - 1, 0, lim) => 0, lay.step(slots, 0, lim) => 0);
        }
    }

    #[test]
    fn test_tvb_firmware_append() {
        let m5_pb = cmd::PbLayout::new(true, 24 << 30);
        for (m5, size, slots, table, ctl, stride) in [
            (true, m5_pb.bytes(), m5_pb.slots, 0x4000, 0x300, 17u32),
            (false, 0x48000, 0xd1a, 0x40000, 0x20000, 5),
        ] {
            let lay = tvb::Layout::new(cmd::PbLayout::new(m5, 24 << 30));
            let gva = target::target_arena_start(m5, false);
            let first = ((gva - 0x10_0000_0000) / 0x8000) as u32;
            let (mut words, total) = (wire_buf_u32(size / 4, 0xfeed_beef), slots - 3);
            let (before, after) = ([total, total, total - 8], [total, total, total - 2]);
            for (i, &w) in after.iter().enumerate() { *ok!(words.get_mut(ctl / 4 + i)) = w as u32; }
            let pb = fw::FwObj::kunit_view(words.as_mut_ptr().cast(), size, true);
            let (mut exts, mut pend) = (ok!(KVec::with_capacity(1, GFP_KERNEL)), Some(gva));
            let append = ok!(lay.plan(before, after, gva, 10));
            checks!(append.commit(&pb, &mut pend, &mut exts), pend.is_none());
            eqs!(exts.first() => Some(&gva), words[ctl / 4] => 7,
                words[ctl / 4 + 1] => 7, words[ctl / 4 + 2] => after[2] as u32);
            for i in 0..10 {
                let s = (total + i) % slots;
                eqs!(words[table / 4 + s * 2] => first + i as u32 * stride,
                    words[table / 4 + s * 2 + 1] => 0);
            }
            for at in [table + 7 * 8, table + (total - 1) * 8, 0x8000, 0x34, 0x3c, 0x40, 0x54] {
                eqs!(words[at / 4] => 0xfeed_beef);
            }
        }
    }

    #[test]
    fn test_tvb_firmware_request_identity() {
        let mut req = fw::TvbGrowReq { token: 52, vm_slot: 7, buffer_slot: 3, counter: 0x1234,
            subpipe: 2, halt_count: 0x1_0000_0003 };
        checks!(req.current(true, req.halt_count), !req.current(false, req.halt_count),
            !req.current(true, req.halt_count + 1),
            req.matches(52, 7), !req.matches(52, 8), !req.matches(53, 7));
        eqs!(tvb::pair(3) => Some(1));
        for s in [0, 1, 2 + fw::SKSM_RENDER_GRAPH_SLOTS as u32, u32::MAX] {
            checks!(tvb::pair(s).is_none());
        }
        req.vm_slot = -1; checks!(req.matches(52, 8), !req.matches(53, 8));
        for grew in [true, false] {
            let mut reply = [0u8; 64]; req.reply(&mut reply, grew);
            let exp = [abi::DEVCTL_TVB_GROW_REPLY, u32::from(grew), 3, u32::MAX, 0x1234, 2, 3, 1];
            for (i, w) in exp.into_iter().enumerate() { eqs!(rd32(&reply, 4 * i) => w); }
        }
    }

    #[test]
    fn test_tvb_firmware_unknown_and_backpressure() {
        let mut q = ok!(KBox::new(fw::TvbGrowQueue::new(), GFP_KERNEL));
        let mut req = fw::TvbGrowReq { buffer_slot: 2, vm_slot: -1, ..Default::default() };
        checks!(q.owner(req).is_none());
        req.buffer_slot = u32::MAX; checks!(q.owner(req).is_none());
        for c in 0..31 { req.counter = c; checks!(q.enqueue(req), q.enqueue(req)); }
        req.counter = 31;
        #[repr(align(8))]
        struct Slot(abi::FwEventRecord);
        let mut rec = Slot(abi::FwEventRecord {
            tag: abi::EVENT_TAG_TVB_GROW.to_le(), words: [0; 17] });
        rec.0.words[2] = req.counter.to_le();
        let (mut cons, mut consumer) = (255, 255u32.to_le());
        for full in [true, false] {
            // SAFETY: the aligned slot and cursor are private to this test.
            let ev = unsafe {
                fw::take_event(&rec.0, &mut consumer, &mut cons, false, |r| q.enqueue(r))
            };
            eqs!(ev.is_none() => full, cons => if full { 255 } else { 0 },
                u32::from_le(consumer) => cons);
            if full { checks!(q.finish()); }
        }
        checks!(!q.finish());
    }

    #[test]
    fn test_tvb_firmware_race_rollback() {
        for m5 in [true, false] {
            let lay = tvb::Layout::new(cmd::PbLayout::new(m5, 24 << 30));
            let (gva, before) = (target::target_arena_start(m5, false), [48, 48, 40]);
            checks!(lay.plan(before, [48, 48, 48], gva, 10).is_some(),
                lay.plan([1, 1, 2], [1, 1, 2], gva, 1).is_none(),
                lay.plan(before, before, target::target_arena_end(m5, false), 1).is_none());
            for after in [[49, 49, 40], [48, 47, 40], [48, 48, 39], [48, 48, 49]] {
                checks!(lay.plan(before, after, gva, 10).is_none());
            }
            let mut words = wire_buf_u32(0x48000 / 4, 0);
            let pb = fw::FwObj::kunit_view(words.as_mut_ptr().cast(), 0x48000, true);
            let (mut exts, mut pend) = (KVec::new(), Some(gva));
            let append = ok!(lay.plan(before, before, gva, 10));
            checks!(!append.commit(&pb, &mut pend, &mut exts),
                exts.is_empty(), words.iter().all(|&v| v == 0));
            eqs!(pend => Some(gva));
        }
    }

    #[test]
    fn test_pb_growth_matches_stock() {
        use crate::abi::put_u32;
        use cmd::{
            G17P_PB_BLOCK_SLOTS as SLOTS, G17P_PB_BLOCK_TABLE as BT, G17P_PB_CONTROL as CTL,
            SksmPbGrowth,
        };
        let mut blocks: KVec<u64> = ok!(KVec::with_capacity(112, GFP_KERNEL));
        for i in 0..48u64 { ok!(blocks.push(0x10_02e0_0000 + i * 0x28000, GFP_KERNEL)); }
        for i in 0..64u64 { ok!(blocks.push(0x10_4200_8000 + i * 0x28000, GFP_KERNEL)); }
        let lay = cmd::PbLayout::new(false, 24 << 30);
        let graph = |n| {
            let mut out = wire_buf(0x48000);
            pb_graph_enc(&mut out, lay, 0x10_0202_0000, ok!(blocks.get(..n))); out
        };
        let (fresh, add) = (graph(112), ok!(blocks.get(48..)));
        let mut g = graph(48);
        let r = ok!(cmd::encode_sksm_pb_growth(&mut g, 48, add, true));
        eqs!(r => SksmPbGrowth { total: 112, pages: Some(448) });
        for o in [CTL, CTL + 4] { put_u32(&mut g, o, r.total); }
        checks!(g[..] == fresh[..]);
        let (mut g, mut before) = (graph(48), graph(48));
        put_u32(&mut g, CTL + 8, 5); put_u32(&mut before, CTL + 8, 5);
        eqs!(ok!(cmd::encode_sksm_pb_growth(&mut g, 48, add, false)) =>
            SksmPbGrowth { total: 112, pages: None });
        checks!(ok!(g.get(..BT + 48 * 8)) == ok!(before.get(..BT + 48 * 8)),
            ok!(g.get(BT + 48 * 8..BT + 112 * 8)) == ok!(fresh.get(BT + 48 * 8..BT + 112 * 8)),
            ok!(g.get(BT + 112 * 8..)) == ok!(before.get(BT + 112 * 8..)));
        let mut g = graph(48);
        for s in 0xcd0..0xd10usize { put_u32(&mut g, BT + s * 8, 0x10 * s as u32); }
        for (o, v) in [(CTL, 0xd10), (CTL + 4, 0xd10), (CTL + 8, 0xcd0)] { put_u32(&mut g, o, v); }
        let r = ok!(cmd::encode_sksm_pb_growth(&mut g, 64, add, true));
        let fnew = rd32(&fresh, BT + 48 * 8);
        eqs!(r => SksmPbGrowth { total: 0x36, pages: Some(512) });
        check_words!(rd32, &g; BT + 0xd19 * 8 => fnew + 9 * 5, BT => fnew + 10 * 5,
            0x8000 => 0xcd00, 0x8000 + 63 * 16 + 12 => 0x10 * 0xd0f + 3,
            0x8000 + 64 * 16 => fnew, 0x8000 + 127 * 16 + 12 => fnew + 63 * 5 + 3,
            0x34 => 512, 0x3c => 0x36, 0x40 => 0xcd0, 0x54 => 511);
        let oob = 0x0f_ffff_8000u64.wrapping_sub(*ok!(blocks.get(48)));
        for (tot, com, rd, skew, err) in [
            (0xd00, 0xd00, 0, 0, ENOSPC), (48, 47, 0, 0, EINVAL),
            (SLOTS as u32, SLOTS as u32, 0, 0, EINVAL), (48, 48, SLOTS as u32, 0, EINVAL),
            (48, 48, 0, 0x4000, EINVAL), (48, 48, 0, oob, EINVAL),
        ] {
            let (mut g, mut want) = (graph(48), graph(48));
            for (o, v) in [(CTL, tot), (CTL + 4, com), (CTL + 8, rd)] { put_u32(&mut g, o, v); }
            want[..].copy_from_slice(&g);
            let mut added = [0u64; 64];
            for (a, &b) in added.iter_mut().zip(add.iter()) { *a = b.wrapping_add(skew); }
            eqs!(cmd::encode_sksm_pb_growth(&mut g, 48, &added, true) => Err(err));
            checks!(g[..] == want[..]);
        }
    }

    #[test]
    fn test_m5_tvb_chunks() {
        let (mut chunks, mut i) = ([0; 3], 0);
        ok!(queue::tvb_chunks(145, true, |n| { chunks[i] = n; i += 1; Ok(()) }));
        eqs!(chunks => [64, 64, 17]);
        for err in [ENOMEM, ENOSPC, EIO] {
            let mut made = 0;
            let res = queue::tvb_chunks(145, true, |n| {
                if made != 0 { return Err(err); }
                made += n; Ok(())
            });
            eqs!(made => 64, res => if err == EIO { Err(err) } else { Ok(()) },
                queue::tvb_chunks(64, true, |_| Err(err)) => Err(err));
        }
    }

    #[test]
    fn test_m5_tvb_initial_size_and_pb_header() {
        let slice = queue::sksm_render_compact_slice(true, false);
        for pair in 0..fw::SKSM_RENDER_GRAPH_SLOTS as u32 {
            let lay = queue::SksmRenderLayout::new(cmd::PbLayout::new(true, 24 << 30), pair);
            let g17 = queue::SksmRenderLayout::new(cmd::PbLayout::new(false, 24 << 30), pair);
            let (va, len) = lay.range(queue::RendObj::Tvb);
            let base = queue::SKSM_RENDER_COMPACT_BASE + u64::from(pair) * slice;
            eqs!(lay.tvb_geometry() => (48, 0x80000, 0x88000), lay.tvb_bytes() => 24 << 20,
                va => base + 0x01c0_0000, len => 47 * 0x88000 + 0x80000,
                g17.tvb_geometry() => (48, 0x20000, 0x28000));
            checks!(va + len <= base + slice);
            for &(o, n) in &lay.client_ranges() {
                if n != 0 && (o, n) != (va, len) && (base..base + slice).contains(&o) {
                    checks!(o + n <= va || o >= va + len);
                }
            }
        }
        let lay = cmd::PbLayout::new(true, 24 << 30);
        eqs!((lay.slots, lay.slots / 3) => (2475, 825),
            (lay.pages_off, lay.page_bytes) => (0xc000, 0x28000));
        for (ram, slots) in [(16 << 30, 1650), (u64::MAX, 2673), (0, 165)] {
            eqs!(cmd::PbLayout::new(true, ram).slots => slots);
        }
        let (n, mut blocks) = (cmd::M5_TVB_BLOCKS, [0u64; 48]);
        for (i, b) in blocks.iter_mut().take(n).enumerate() {
            *b = 0x10_03c0_0000 + i as u64 * 0x88000;
        }
        let mut pb = wire_buf_fill(lay.bytes(), 0xee);
        pb_graph_enc(&mut pb, lay, 0x10_0203_0000, ok!(blocks.get(..n)));
        let pages = (n * 16) as u32;
        check_words!(rd32, &pb; 0x30 => 0x28000, 0x34 => pages, 0x38 => 2475, 0x3c => n as u32,
            0x54 => pages - 1, 0x58 => 0x80000, 0x7c => 2475 * 16, 0x80 => 825 * 16,
            0x300 => n as u32, 0x304 => n as u32, 0x308 => 0, 0x360 => 1);
        checks!(rd32(&pb, 0x34) < rd32(&pb, 0x80) && rd32(&pb, 0x80) < rd32(&pb, 0x7c),
            rd32(&pb, 0x7c) as usize * 4 <= rd32(&pb, 0x30) as usize);
        for slot in 0..lay.slots {
            let first = if slot < n {
                ((*ok!(blocks.get(slot)) - 0x10_0000_0000) / 0x8000) as u32
            } else { 0 };
            check_words!(rd32, &pb; 0x4000 + slot * 8 => first, 0x4000 + slot * 8 + 4 => 0);
            for p in 0..16usize {
                let w = if slot < n { first + p as u32 } else { 0 };
                eqs!(rd32(&pb, lay.pages_off + (slot * 16 + p) * 4) => w);
            }
        }
        checks!(pb[lay.pages_off + 2475 * 16 * 4..].iter().all(|&b| b == 0),
            pb[0x4000 + 2475 * 8..lay.pages_off].iter().all(|&b| b == 0));
    }

    #[test]
    fn test_m5_idle_growth() {
        const BASE: usize = cmd::M5_TVB_BLOCKS;
        const N: u32 = BASE as u32;
        const LAYOUT: cmd::PbLayout = cmd::PbLayout::new(true, 24 << 30);
        const SLOTS: u32 = LAYOUT.slots as u32;
        for (peak, cur, want) in [
            (384, BASE, None), (385, BASE, Some(73)), (512, BASE, Some(96)), (768, 96, None),
            (769, 96, Some(145)), (u32::MAX, 145, Some(825)), (u32::MAX, 825, None),
        ] { eqs!(LAYOUT.m5_idle_target(peak, cur) => want); }
        for (inv, b, want) in [
            ([N, N, 0, 0], BASE, true), ([N, N, 1, 0], BASE, true),
            ([1, 1, SLOTS + 1 - 96, 0], 96, true), ([1, 1, SLOTS + 1 - N, 0], BASE, true),
            ([N, N - 1, 0, 0], BASE, false), ([N, N, 0, 1], BASE, false),
            ([N, N, SLOTS - 1, 0], BASE, false), ([N, N, SLOTS, 0], BASE, false),
            ([SLOTS, SLOTS, SLOTS - N, 0], BASE, false),
        ] { eqs!(LAYOUT.m5_idle_inventory(inv, b) => want); }
        let mut pb = wire_buf(LAYOUT.bytes());
        let (h, list) = pb.split_at_mut(LAYOUT.pages_off);
        for (blocks, gva, read, n, total) in [
            (0, 0x10_03c0_0000, 2452, BASE, 25), (BASE, 0x10_8200_0000, 2452, 96, 73),
            (96, 0x10_a000_0000, 2452, 825, 802), (0, 0x10_03c0_0000, 0, BASE, N),
        ] {
            let addrs = (0..n - blocks).map(|i| gva + i as u64 * 0x88000);
            let (cur, pages) = LAYOUT.m5_idle_heap(h, blocks, addrs, read,
                |i, p| abi::put_u32(list, i * 4, p));
            abi::put_u32(h, 0x300, cur); eqs!((cur, pages) => (total, n as u32 * 16));
            check_words!(rd32, h; 0x34 => pages, 0x3c => total,
                0x40 => read as u32, 0x54 => pages - 1);
            for i in 0..LAYOUT.slots {
                let first = if i < BASE { 0x780 + i * 17 } else if i >= n { 0 }
                    else if i < 96 { 0x10400 + (i - BASE) * 17 } else { 0x14000 + (i - 96) * 17 };
                eqs!(rd32(h, 0x4000 + (read + i) % LAYOUT.slots * 8) => first as u32);
                if i < LAYOUT.slots / 3 {
                    for p in 0..16 {
                        let w = if i < n { (first + p) as u32 } else { 0 };
                        eqs!(rd32(list, (i * 16 + p) * 4) => w);
                    }
                }
            }
        }
        let (tot, pages) = LAYOUT.m5_idle_heap(h, BASE, [0x10_8200_0000].into_iter(), 1,
            |i, p| abi::put_u32(list, i * 4, p));
        eqs!((tot, pages) => (N + 1, (N + 1) * 16));
        check_words!(rd32, list; 0 => 0x780 + 17, (BASE - 1) * 16 * 4 => 0x10400);
    }

    #[test]
    fn test_pb_page_list_reseed() {
        for is_m5 in [false, true] {
            let lay = cmd::PbLayout::new(is_m5, 24 << 30);
            let (n, stride) = if is_m5 { (cmd::M5_TVB_BLOCKS, 0x88000u64) } else { (48, 0x28000) };
            let mut blocks = [0u64; 48];
            for (i, b) in blocks.iter_mut().take(n).enumerate() {
                *b = 0x10_02e0_0000 + i as u64 * stride;
            }
            let blks = ok!(blocks.get(..n));
            let (mut fresh, mut graph) = (wire_buf(lay.bytes()), wire_buf(lay.bytes()));
            pb_graph_enc(&mut fresh, lay, 0x10_0202_0000, blks);
            graph.copy_from_slice(&fresh);
            ok!(graph.get_mut(lay.pages_off..lay.pages_off + lay.page_bytes)).fill(0xee);
            cmd::encode_sksm_pb_page_list(&mut graph, lay, blks); checks!(graph[..] == fresh[..]);
            graph.fill(0xee); pb_graph_enc(&mut graph, lay, 0x10_0202_0000, blks);
            checks!(graph[..] == fresh[..]);
        }
    }

    #[test]
    fn test_freelist_reencode_matches_fresh() {
        for is_r in [false, true] {
            let (mut f, mut u) = (([0u8; 0x80], [0u8; 0x40]), ([0xeeu8; 0x80], [0xeeu8; 0x40]));
            for (c, st) in [(&mut f.0, &mut f.1), (&mut u.0, &mut u.1)] {
                cmd::encode_sksm_freelist_g17p(c, st, 130, 0x70_6010_0000, 0x70_6030_0000,
                    0xffff_fe00_0030_0000, 48, is_r);
            }
            checks!(f.0 == u.0 && f.1 == u.1);
            eqs!(rd32(&f.0, 0x60) => if is_r { 3 } else { 2 }, f.1 => [0u8; 0x40]);
            let (mut fm5, mut um5) = ([0u8; 0x100], [0xeeu8; 0x100]);
            for c in [&mut fm5, &mut um5] {
                cmd::encode_sksm_freelist_m5(c, 130, 0x12_0010_0000, 0x12_0011_0000,
                    0xffff_fe00_0030_0000, 16, 2048, 0x80_0000, 0x4000, is_r);
            }
            checks!(fm5 == um5);
        }
    }

    #[test]
    fn test_m5_pool_owner_change_matches_create() {
        let state_va = 0xffff_fe00_0030_0000u64;
        for board in [&chip::M5_J714, &chip::M5_J716C] {
            let dir = board.dir_entries() as usize;
            for is_render in [true, false] {
                let (gva, slot, blocks) = if is_render {
                    (queue::M5_RENDER_POOL_ARENA.start, 131, 18)
                } else { (0x84_0000_0000, 32, resources::DEFAULT_POOL_BLOCKS) };
                let lay = queue::SksmPoolLayout::m5_with_blocks(board, is_render, gva, blocks);
                eqs!(lay.blk_bytes => board.block_bytes(), (dir * 8) % chip::PAGE_SIZE => 0,
                    lay.table_bytes => dir * 8 + chip::PAGE_SIZE);
                let (fl, first, pages) = (gva + (dir * 8) as u64, gva + lay.table_bytes as u64,
                    lay.blocks * (lay.blk_bytes >> 12));
                let mut created = wire_buf(lay.table_bytes); lay.encode_tables(&mut created);
                let (mut c_ctrl, mut c_row) = ([0u8; 0x100], [0u8; 0x40]);
                lay.encode_m5_freelist(slot, state_va, [0; 8], &mut c_ctrl, &mut c_row);
                for p in [0, 1, pages - 1] {
                    eqs!(rd64(&created, p * 8) => first + p as u64 * 0x1000);
                }
                for b in 0..lay.blocks {
                    eqs!(rd64(&created, dir * 8 + b * 8) => first + (b * lay.blk_bytes) as u64);
                }
                check_words!(rd64, &created; pages * 8 => 0, dir * 8 + lay.blocks * 8 => 0);
                check_words!(rd64, &c_ctrl; 0x14 => gva, 0x30 => fl, 0x6c => state_va);
                check_words!(rd32, &c_ctrl; 0x1c => dir as u32, 0x24 => pages as u32,
                    0x38 => lay.blocks as u32, 0x40 => (lay.blk_bytes >> 12) as u32,
                    0x80 => if is_render { 4 } else { 1 });
                check_words!(rd64, &c_row; 0x00 => gva >> 7, 0x08 => (pages as u64) << 32,
                    0x10 => pages as u64 | ((dir as u64) << 32),
                    0x20 => (fl >> 6) | (((lay.blk_bytes as u64) >> 12) << 44),
                    0x28 => lay.blocks as u64, 0x38 => lay.blocks as u64);
                let mut used = wire_buf_fill(lay.table_bytes, 0xa5);
                ok!(used.get_mut(..8)).fill(0);
                let (mut u_ctrl, mut u_row) = ([0xeeu8; 0x100], [0xeeu8; 0x40]);
                let sub = 0x1234_5678u64;
                lay.encode_tables(&mut used);
                lay.encode_m5_freelist(slot, state_va, sub.to_le_bytes(), &mut u_ctrl, &mut u_row);
                checks!(used[..] == created[..], u_row == c_row,
                    u_ctrl[..0x74] == c_ctrl[..0x74], u_ctrl[0x7c..] == c_ctrl[0x7c..]);
                eqs!(rd64(&u_ctrl, 0x74) => sub);
            }
        }
        let m5_r = queue::SksmRenderLayout::new(cmd::PbLayout::new(true, 24 << 30), 2);
        let g17_r = queue::SksmRenderLayout::new(cmd::PbLayout::new(false, 24 << 30), 2);
        eqs!(m5_r.range(queue::RendObj::Pool) => (0, 0));
        checks!(g17_r.range(queue::RendObj::Pool).1 != 0);
    }

    #[test]
    fn test_classic_allocators_reencode_matches_fresh() {
        let mut fresh = wire_buf(chip::PAGE_SIZE);
        let mut used = wire_buf_fill(chip::PAGE_SIZE, 0xee);
        for d in [&mut fresh, &mut used] {
            vm::Vm::encode_classic_uma_manager(d, 0xffff_fe00_0040_0000, 35, 0xffff_fe00_0041_0000);
        }
        checks!(fresh[..] == used[..], ok!(fresh.get(0x98..)).iter().all(|&b| b == 0));
        check_words!(rd32, &fresh; 0x08 => 35, 0x1c => 16384, 0x24 => 8192, 0x2c => 8192);
        ok!(fresh.resize(0x8000, 0, GFP_KERNEL)); ok!(used.resize(0x8000, 0xee, GFP_KERNEL));
        vm::Vm::encode_classic_pb_block_list(&mut fresh);
        vm::Vm::encode_classic_pb_block_list(&mut used);
        checks!(fresh[..] == used[..]);
    }

    #[test]
    fn test_classic_reinit_idle_wait() {
        use kernel::time::{Instant, Monotonic};
        let s = Instant::<Monotonic>::now(); vm::Vm::wait_classic_reinit_idle(None);
        checks!(s.elapsed() < vm::CLASSIC_REINIT_IDLE);
        let idle = Instant::<Monotonic>::now(); vm::Vm::wait_classic_reinit_idle(Some(idle));
        checks!(idle.elapsed() >= vm::CLASSIC_REINIT_IDLE);
        let a = Instant::<Monotonic>::now(); vm::Vm::wait_classic_reinit_idle(Some(idle));
        checks!(a.elapsed() < vm::CLASSIC_REINIT_IDLE);
    }

    #[test]
    fn test_classic_quarantine_reclaim() {
        checks!(fw::classic_pipe_reclaimable(true, false, 4, 5),
            !fw::classic_pipe_reclaimable(false, false, 4, 5),
            !fw::classic_pipe_reclaimable(true, false, 5, 5),
            fw::classic_pipe_reclaimable(true, true, 5, 5),
            fw::classic_pipe_reclaimable(true, false, 5, 6),
            !fw::classic_pipe_reclaimable(false, true, 5, 6));
    }

    #[test]
    fn test_sksm_kill_hold() {
        use fw::{sksm_kill_now as kill, KillNow::{Beside as B, Hold as H, Now as N}};
        const MS: u64 = 1_000_000;
        let (t, f) = (true, false);
        for (m5, fail, comp, rend, stal, held, tok, press, want) in [
            (f, f, t, f, f, 0, t, f, H), (f, f, t, f, f, 30_000 * MS, t, t, H),
            (f, f, f, t, f, 0, t, f, H), (f, f, f, f, f, 0, t, f, N),
            (f, f, t, t, t, 0, f, f, N), (f, t, f, t, f, 0, f, f, N),
            (f, t, t, f, f, 4_999 * MS, t, f, H), (f, t, t, f, f, 5_000 * MS, t, f, B),
            (f, t, t, f, f, 0, t, t, B), (f, t, t, f, f, 5_000 * MS, f, t, H),
            (t, t, t, t, f, 0, f, f, N), (t, f, t, t, f, 25_999 * MS, t, t, H),
            (t, f, t, t, f, 26_000 * MS, f, f, N),
        ] { eqs!(kill(m5, fail, comp, rend, stal, held, tok, press) => want); }
        let ledger = ok!(kernel::sync::Arc::new(gem::Ledger::new(800, 400), GFP_KERNEL));
        let first = gem::MemReservation::kernel(&ledger, 700); checks!(!ledger.pressed());
        let second = gem::MemReservation::kernel(&ledger, 1); checks!(ledger.pressed());
        drop(second); checks!(!ledger.pressed());
        drop(first); checks!(!gem::Ledger::new(0, 0).pressed());
    }

    extern "C" fn sksm_noop_cb(_: *mut core::ffi::c_void) {}

    fn sksm_fence_err(f: &kernel::dma_fence::Fence) -> i32 {
        use kernel::dma_fence::RawDmaFence;
        // SAFETY: `f` is live and `error` is read after it signalled.
        unsafe { (*f.raw()).error }
    }

    fn sksm_fw_src(f: &kernel::dma_fence::Fence) -> Option<fence::FwSource> {
        use kernel::dma_fence::RawDmaFence;
        // SAFETY: `f` holds a live reference.
        unsafe { fence::fw_source(f.raw()) }
    }

    fn g17p_push_r(s: &fence::StampSlot, p: &[u64; 2]) -> Option<(kernel::dma_fence::Fence, u64)> {
        Value::value(s.push_full(
            &mut Value::value(s.prepare(false))?, None, fence::FwTimes::G17pRender(p.as_ptr()),
        ))
    }

    fn g17p_push_c(s: &fence::StampSlot, p: &[u64; 2]) -> Option<(kernel::dma_fence::Fence, u64)> {
        let (f, st) = Value::value(s.push_full(
            &mut Value::value(s.prepare(true))?, None, fence::FwTimes::G17pCompute([0; 2]),
        ))?;
        s.set_ticks(st, p.as_ptr());
        Some((f, st))
    }

    fn g17p_decide(
        s: &fence::StampSlot, out: &mut KVec<fence::SetMember>,
    ) -> fence::ReplayDecision {
        out.clear();
        s.restart_set(out);
        fence::decide_replay(out.iter().map(|m| m.group))
    }

    fn g17p_vec<T>(n: usize) -> KVec<T> {
        let mut v = KVec::new();
        ok!(v.reserve(n, GFP_KERNEL));
        v
    }

    fn qos_row(t: &[u8], q: usize) -> [u8; 2] { ok!(ok!(t.get(q * 8..q * 8 + 2)).try_into()) }

    fn make_fw_src(
        qid: u32, ts: u64, render: bool, vm: u32, gen: u64, has_host_ts: bool,
    ) -> fence::FwSource {
        fence::FwSource { qid, ts, render, vm, gen, has_host_ts }
    }

    macro_rules! worker_slot {
        ($q:expr, $w:expr) => {{ let s = stamp_slot!($q); s.set_replay_worker($w.as_raw()); s }};
    }

    #[test] fn test_sksm_watchdog_replay_keeps_account() {
        use fw::{sksm_head_watch as watch, sksm_renewal as renew, HeadWatch, Renewal};
        use kernel::dma_fence::RawDmaFence;
        const MS: u64 = 1_000_000;
        const POLL: u64 = 2000 * MS;
        let base = 1_000 * MS;
        let at = |ms: u64| base + ms * MS;
        let run = |h: &mut HeadWatch, until: u64| -> Option<u64> {
            loop {
                let now = h.next_expiry;
                if now > at(until) { return None; }
                if renew(h, (now - h.origin) / MS, 2000, false, true, None).is_none() {
                    return Some((now - base) / MS);
                }
                h.next_expiry = now + POLL;
            }
        };
        let mut head = watch(at(2000), None, POLL);
        eqs!(fw::restart_blamed_qid(0x29) => 41, run(&mut head, 29_000) => None, head.shared => 13);
        let acc = head.account();
        let worker = ok!(shim::Backlog::new(sksm_noop_cb, core::ptr::null_mut()));
        let (slot, unrun) = (worker_slot!(45, worker), [0u64; 2]);
        let (hang, s1) = ok!(g17p_push_c(&slot, &unrun));
        slot.set_head_watch(acc);
        eqs!(acc.origin => at(2000), slot.mark_g17p_restart(false) => (0, 1),
            slot.retire_hardirq(s1, 1) => 0);
        let mut parked: KVec<fence::Parked> = g17p_vec(fence::STAMP_RING_SIZE);
        slot.take_set(&mut parked);
        let p = ok!(parked.first());
        eqs!(p.fence.raw() => hang.raw(), p.watch => Some(acc));
        let mut prep = slot.prepare_replay(&p.fence, true, p.replays + 1, p.watch);
        ok!(slot.push_full(&mut prep, None, fence::FwTimes::G17pCompute([0; 2])));
        eqs!(slot.take_head_carry() => Some(acc), slot.take_head_carry() => None);
        let mut kept = watch(at(29_611), Some(acc), POLL);
        let (mut first, mut fresh, new) =
            (kept, watch(at(29_611), None, POLL), watch(at(40_000), None, POLL));
        eqs!(renew(&mut first, 31_611 - 2000, 2000, false, true, None) => Some(Renewal::Replayed),
            run(&mut kept, 60_000) => Some(35_611), kept.shared => 14,
            run(&mut fresh, 60_000) => Some(59_611));
        checks!(new.origin == at(40_000) && !new.replayed && new.shared == 0);
        slot.set_replay_worker(core::ptr::null_mut()); slot.abort_all(ENODATA);
    }

    #[test] fn test_sksm_watchdog_rules() {
        use fw::{sksm_allowance_ms as allow, sksm_renewal, HeadWatch};
        let r = |h: &mut HeadWatch, at, a, l, s, b| sksm_renewal(h, at, a, l, s, b).is_some();
        eqs!(allow(0) => 2000, allow(500) => 2000,
            allow(20_000) => 20_000, allow(u32::MAX) => 30_000);
        let (mut h1, mut h2, mut h3, mut h4) = (
            HeadWatch::default(), HeadWatch::default(), HeadWatch::default(), HeadWatch::default(),
        );
        checks!(!r(&mut h1, 2000, 2000, false, false, None),
            r(&mut h2, 2000, 10_000, false, false, None),
            r(&mut h2, 8000, 10_000, false, false, None));
        eqs!(h2.shared => 2);
        checks!(!r(&mut h2, 10_000, 10_000, false, false, None));
        for _ in 0..14 { checks!(r(&mut h3, 4000, 2000, false, true, None)); }
        checks!(!r(&mut h3, 30_000, 2000, false, true, None));
        for _ in 0..23 { checks!(r(&mut h4, 4000, 2000, false, false, Some(true))); }
        eqs!((h4.excused, h4.deferrals) => (15, 8));
        checks!(r(&mut h4, 60_000, 2000, false, false, Some(false)));
    }

    #[test] fn test_g17p_progress_rule_j700_row() {
        use fw::{g17p_progress_verdict as verdict, Progress};
        let (inn, hang, both) = (stamp_slot!(1), stamp_slot!(3), (1u64 << 5) | (1u64 << 6));
        let (inn3, hang3) = ([7_093_672_330u64, 0], [7_093_793_734u64, 0]);
        let ((_, si1), (_, sh1)) = (ok!(g17p_push_r(&inn, &inn3)), ok!(g17p_push_r(&hang, &hang3)));
        eqs!(
            inn.running_start() => Some(7_093_672_330), hang.running_start() => Some(7_093_793_734),
            verdict([
                (5, 7_093_672_330, inn.running_before(2), inn.vm_failed()),
                (6, 7_093_793_734, hang.running_before(2), hang.vm_failed()),
            ]) => Some(Progress { suspects: both, guilty: 0, failed: 0 }),
        );
        inn.note_running(2); hang.note_running(2);
        eqs!(inn.mark_g17p_restart(false) => (1, 0), hang.mark_g17p_restart(false) => (1, 0),
            inn.retire_hardirq(si1, 1) => 1, hang.retire_hardirq(sh1, 1) => 1);
        checks!(inn.running_before(3) && hang.running_before(3));
        let (frame, inn4, hang4) = ([100u64, 200], [7_096_786_816u64, 0], [7_096_782_320u64, 0]);
        let (_, si2) = ok!(g17p_push_r(&inn, &frame));
        eqs!(inn.retire_hardirq(si2, 1) => 1);
        checks!(!inn.running_before(3));
        let _ = (ok!(g17p_push_r(&inn, &inn4)), ok!(g17p_push_r(&hang, &hang4)));
        eqs!(verdict([
            (5, 7_096_786_816, inn.running_before(3), inn.vm_failed()),
            (6, 7_096_782_320, hang.running_before(3), hang.vm_failed()),
        ]) => Some(Progress { suspects: both, guilty: 1u64 << 6, failed: 0 }), verdict([]) => None);
    }

    #[test] fn test_g17p_progress_rule_slow_innocent() {
        use fw::{g17p_progress_verdict as verdict, Progress};
        let (slot, first, second) = (stamp_slot!(1), [7_093_672_330u64, 0], [7_096_786_816u64, 0]);
        let (_, s1) = ok!(g17p_push_r(&slot, &first));
        checks!(!slot.running_before(7));
        slot.note_running(7);
        eqs!(slot.mark_g17p_restart(false) => (1, 0), slot.retire_hardirq(s1, 1) => 1);
        let (_, s2) = ok!(g17p_push_r(&slot, &second));
        checks!(slot.running_before(8), !slot.running_before(9));
        eqs!(verdict([(5, 7_096_786_816, slot.running_before(8), false)])
            => Some(Progress { suspects: 1u64 << 5, guilty: 1u64 << 5, failed: 0 }));
        slot.note_running(8);
        eqs!(slot.mark_g17p_restart(false) => (1, 0), slot.retire_hardirq(s2, 1) => 1);
        checks!(!slot.running_before(10), !slot.vm_failed());
        eqs!(verdict([(5, 7_093_672_330, true, false), (6, 7_096_786_816, false, true)]) => Some(
            Progress { suspects: (1u64 << 5) | (1u64 << 6), guilty: 1u64 << 6, failed: 1u64 << 6 }
        ));
    }

    #[test] fn test_g17p_progress_rule_shared_starved() {
        use fw::{g17p_progress_verdict as verdict, progress_verdict, Progress};
        let (inn, hang, both) = (stamp_slot!(1), stamp_slot!(3), (1u64 << 5) | (1u64 << 6));
        let (inn3, hang3) = ([7_954_544_260u64, 0], [7_954_616_411u64, 0]);
        let ((_, si1), (_, sh1)) = (ok!(g17p_push_r(&inn, &inn3)), ok!(g17p_push_r(&hang, &hang3)));
        eqs!(verdict([
            (5, 7_954_544_260, inn.running_before(2), inn.vm_failed()),
            (6, 7_954_616_411, hang.running_before(2), hang.vm_failed()),
        ]) => Some(Progress { suspects: both, guilty: 0, failed: 0 }));
        inn.note_running(2); hang.note_running(2);
        eqs!(inn.mark_g17p_restart(false) => (1, 0), hang.mark_g17p_restart(false) => (1, 0),
            inn.retire_hardirq(si1, 1) => 1, hang.retire_hardirq(sh1, 1) => 1);
        let (inn4, hang4) = ([7_957_654_729u64, 0], [7_957_653_557u64, 0]);
        let _ = (ok!(g17p_push_r(&inn, &inn4)), ok!(g17p_push_r(&hang, &hang4)));
        checks!(inn.running_before(3) && hang.running_before(3));
        eqs!(
            progress_verdict([(5, true, false), (6, true, false)]).map(|p| p.guilty) => Some(both),
            verdict([
                (5, 7_957_654_729, inn.running_before(3), inn.vm_failed()),
                (6, 7_957_653_557, hang.running_before(3), hang.vm_failed()),
            ]) => Some(Progress { suspects: both, guilty: 1u64 << 6, failed: 0 }),
            verdict([(6, 7_911_553_213, true, false)]).map(|p| p.guilty) => Some(1u64 << 6),
            verdict([(5, 7_957_653_557, true, false), (6, 7_957_654_729, true, false)])
                .map(|p| p.guilty) => Some(1u64 << 5),
        );
    }

    #[test] fn test_g17p_collateral_mark() {
        let slot = stamp_slot!(10);
        checks!(!slot.collateral_before());
        let _ = ok!(slot.push(false));
        slot.note_collateral(); checks!(slot.collateral_before());
        slot.abort_all(ECANCELED); checks!(slot.collateral_before());
        let (_, stamp) = ok!(slot.push(false));
        eqs!(slot.retire_hardirq(stamp, 1) => 1);
        checks!(!slot.collateral_before(), slot.running_start().is_none(),
            slot.g17p_front().is_none());
    }

    #[test] fn test_sksm_qos_busy_intervals() {
        use qos::{QosOwner, SksmQos};
        let (qos, mut table) = (ok!(kernel::sync::Arc::pin_init(SksmQos::new(), GFP_KERNEL)),
            kbuf!(0x1000));
        qos.set_table(table.as_mut_ptr());
        let (slot, compute) = (stamp_slot!(40), [QosOwner { qid: 40, qos: 40, dm: 2 }]);
        let pub_q = |o: &[QosOwner]| -> u64 {
            let (_, s) = ok!(slot.push(true));
            checks!(qos.publish(o, 0x1234_0000, 3, 0x2000), slot.set_qos(s, &qos, o));
            s
        };
        let s1 = pub_q(&compute);
        eqs!(qos_row(&table, 40) => [40, 3]);
        check_words!(rd64, &table; 0x800 + 40 * 8 => 0x1234_0000, 0xe00 => 1, 0xe30 => 1);
        ok!(table.get_mut(0xe18..0xe20)).fill(0);
        let s2 = pub_q(&compute);
        check_words!(rd64, &table; 0xe00 => 1, 0xe18 => 0, 0xe30 => 2);
        eqs!(slot.retire_hardirq(s1, 1) => 1, qos_row(&table, 40) => [40, 3],
            slot.retire_hardirq(s2, 1) => 1, qos_row(&table, 40) => [0xff, 0]);
        let s3 = pub_q(&compute);
        eqs!(rd64(&table, 0xe00) => 2); checks!(slot.rollback(s3, ECANCELED));
        eqs!(qos_row(&table, 40) => [0xff, 0]);
        let render = [QosOwner { qid: 41, qos: 42, dm: 1 }, QosOwner { qid: 42, qos: 42, dm: 0 }];
        checks!(qos.publish(&render, 0x5678_0000, 3, 0x2000),
            !qos.publish(&[compute[0], compute[0]], 0x1234_0000, 3, 0x2000));
        eqs!(rd64(&table, 0xe00) => 4, rd64(&table, 0x600 + 42 * 4) & 0xffff_ffff => 2);
        qos.forget(42); eqs!(rd64(&table, 0x800 + 42 * 8) => 0x5678_0000);
        qos.complete(&render);
        eqs!(qos_row(&table, 41) => [0xff, 0], qos_row(&table, 42) => [0xff, 0],
            rd64(&table, 0x800 + 42 * 8) => 0);
        qos.forget(40); eqs!(rd64(&table, 0x800 + 40 * 8) => 0);
    }

    #[test] fn test_watchdog_keeps_qos_until_retirement() {
        use qos::{QosOwner, SksmQos};
        let (qos, mut table) = (ok!(kernel::sync::Arc::pin_init(SksmQos::new(), GFP_KERNEL)),
            kbuf!(0x1000));
        qos.set_table(table.as_mut_ptr());
        let (compute, slot) = ([QosOwner { qid: 32, qos: 33, dm: 2 }], stamp_slot!(32));
        let pub_q = |s: &fence::StampSlot| -> Option<(kernel::dma_fence::Fence, u64)> {
            let (f, st) = ok!(s.push(true));
            checks!(qos.publish(&compute, 0x1234_0000, 3, 0x2000), s.set_qos(st, &qos, &compute));
            Some((f, st))
        };
        let ((f1, s1), (f2, s2)) = (ok!(pub_q(&slot)), ok!(pub_q(&slot)));
        slot.time_out_all(ETIMEDOUT);
        eqs!(slot.in_flight() => 0, sksm_fence_err(&f1) => ETIMEDOUT.to_errno(),
            sksm_fence_err(&f2) => ETIMEDOUT.to_errno(), qos_row(&table, 32) => [33, 3]);
        qos.forget(33);
        eqs!(rd64(&table, 0x800 + 33 * 8) => 0x1234_0000,
            slot.retire_hardirq(s1, 1) => 0, qos_row(&table, 32) => [33, 3],
            slot.retire_hardirq(s2, 1) => 0, qos_row(&table, 32) => [0xff, 0],
            rd64(&table, 0x800 + 33 * 8) => 0);
        let (f3, _) = ok!(pub_q(&slot));
        slot.time_out_all(ETIMEDOUT); eqs!(qos_row(&table, 32) => [33, 3]);
        drop((f1, f2, f3, slot)); eqs!(qos_row(&table, 32) => [0xff, 0]);
        let slot = stamp_slot!(32);
        let (f4, _) = ok!(pub_q(&slot));
        slot.abort_all(ECANCELED);
        eqs!(sksm_fence_err(&f4) => ECANCELED.to_errno(), qos_row(&table, 32) => [0xff, 0]);
    }

    #[test] fn test_sksm_qos_ids() {
        let qos = ok!(kernel::sync::Arc::pin_init(qos::SksmQos::new(), GFP_KERNEL));
        eqs!(qos.acquire_id(0) => Some(2), qos.acquire_id(0) => Some(3));
        qos.release_id(2, 0);
        eqs!(qos.acquire_id(0) => Some(4));
        let mut held = 2;
        while qos.acquire_id(0).is_some() { held += 1; }
        eqs!(held => 126);
        for (id, f) in [(10, 0), (11, 20), (12, 0)] { qos.release_id(id, f); }
        eqs!(qos.acquire_id(5) => Some(10), qos.acquire_id(5) => Some(12),
            qos.acquire_id(5) => Some(11), qos.acquire_id(5) => None);
    }

    #[test] fn test_context_binding_keeps_bound_context() {
        let mut b = queue::ContextBinding::new(1u32);
        eqs!(b.rebind(2) => None, *b => 2, b.rebind(3) => Some(2), b.consumed() => Some(1),
            b.consumed() => None, b.rebind(4) => None, b.consumed() => Some(3));
    }

    #[test] fn test_g17p_restart_marks() {
        use fence::G17pFront;
        let slot = stamp_slot!(11);
        let (done, hung, unrun, mut later) = ([100u64, 200], [300u64, 0], [0u64; 2], [0u64; 2]);
        let ((f1, s1), (f2, _)) = (ok!(g17p_push_r(&slot, &done)), ok!(g17p_push_r(&slot, &hung)));
        let (f3, _) = ok!(g17p_push_r(&slot, &later));
        let (f4, s4) = ok!(g17p_push_r(&slot, &unrun));
        eqs!(slot.running_start() => Some(300), slot.g17p_front() => Some(G17pFront::Started));
        slot.note_collateral();
        eqs!(slot.mark_g17p_restart(false) => (1, 2), slot.running_start() => None,
            slot.g17p_front() => Some(G17pFront::Unstarted), slot.retire_hardirq(s1, 1) => 2,
            (sksm_fence_err(&f1), sksm_fence_err(&f2)) => (0, ECANCELED.to_errno()));
        checks!(!slot.collateral_before());
        slot.note_collateral(); later = [400, 500]; core::hint::black_box(&later);
        eqs!(slot.retire_hardirq(s4, 1) => 2,
            (sksm_fence_err(&f3), sksm_fence_err(&f4)) => (0, ENODATA.to_errno()));
        checks!(!slot.collateral_before());
        let (f5, _) = ok!(g17p_push_r(&slot, &hung));
        slot.note_collateral(); eqs!(slot.mark_g17p_restart(false) => (1, 0));
        slot.retire_hardirq(s4, 1);
        eqs!(sksm_fence_err(&f5) => ECANCELED.to_errno()); checks!(slot.collateral_before());
        let (f6, _) = ok!(g17p_push_r(&slot, &unrun));
        eqs!(slot.mark_g17p_restart(true) => (1, 0));
        slot.retire_hardirq(s4, 1);
        eqs!(sksm_fence_err(&f6) => EIO.to_errno(), slot.in_flight() => 0);
    }

    #[test] fn test_g17p_replay_decide() {
        use fence::{decide_replay as decide, ReplayDecision as D, ReplayGroup as G};
        const OK: G = G {
            innocent: true, abandoned: true, exhausted: false, ran: false, lost: false,
        };
        const RAN: G = G { abandoned: false, ran: true, ..OK };
        const LOST: G = G { abandoned: false, lost: true, ..OK };
        const GUILTY: G = G { innocent: false, ..OK };
        const LIVE: G = G { abandoned: false, ..OK };
        const EXH: G = G { exhausted: true, ..OK };
        for (set, exp) in [
            (&[OK][..], D::Replay), (&[OK, OK, OK], D::Replay), (&[], D::Refuse),
            (&[GUILTY], D::Refuse), (&[OK, GUILTY], D::Refuse), (&[OK, LIVE], D::Wait),
            (&[LIVE, GUILTY], D::Wait), (&[OK, EXH], D::Refuse), (&[EXH, OK], D::Replay),
            (&[EXH, EXH], D::Replay), (&[OK, OK, RAN, RAN], D::Fail), (&[OK, RAN, OK], D::Fail),
            (&[EXH, RAN], D::Fail), (&[RAN], D::Wait), (&[RAN, OK], D::Wait),
            (&[OK, LOST], D::Fail), (&[LOST, OK], D::Fail), (&[OK, RAN, LIVE], D::Wait),
            (&[OK, RAN, GUILTY], D::Refuse),
        ] { eqs!(decide(set.iter().copied()) => exp); }
        let mut seen = 0;
        eqs!(decide([LIVE, OK, OK].into_iter().inspect(|_| seen += 1)) => D::Wait, seen => 1);
    }

    #[test] fn test_g17p_restart_group() {
        use fence::{restart_group as group, ReplayGroup as G, RestartRecord as R};
        const T: bool = true;
        const F: bool = false;
        let ran = G { innocent: T, ran: T, ..G::default() };
        let ab = G { innocent: T, abandoned: T, ..G::default() };
        let lost = G { innocent: T, lost: T, ..G::default() };
        let live = G { innocent: T, ..G::default() };
        let g = G { innocent: F, ..G::default() };
        let exh = G { exhausted: T, ..ab };
        for (r, ret, kept, fail, rep, exp) in [
            (R::Render([100, 200]), T, T, F, 0, ran), (R::Render([0, 0]), T, T, F, 0, ab),
            (R::Render([7_093_672_330, 0]), T, T, F, 0, lost),
            (R::Render([0, 0]), T, F, F, 0, lost), (R::Render([0, 0]), F, T, F, 0, live),
            (R::Render([0, 0]), T, T, T, 0, g), (R::Compute([10, 20]), T, T, F, 0, ran),
            (R::Compute([5, 5]), T, T, F, 0, ab), (R::Compute([0, 0]), T, T, F, 0, ab),
            (R::Compute([5, 6]), T, T, F, 0, lost), (R::Compute([10, 0]), T, T, F, 0, lost),
            (R::None, T, T, F, 0, lost), (R::Render([0, 0]), T, T, F, fence::MAX_REPLAYS, exh),
        ] { eqs!(group(r, ret, kept, fail, rep) => exp); }
        checks!(!group(R::Render([0, 0]), T, T, F, fence::MAX_REPLAYS - 1).exhausted);
    }

    #[test] fn test_g17p_restart_engines_apart() {
        use fence::{decide_replay, ReplayDecision as D};
        use kernel::dma_fence::RawDmaFence;
        let worker = ok!(shim::Backlog::new(sksm_noop_cb, core::ptr::null_mut()));
        let (mut members, unrun) = (g17p_vec(fence::STAMP_RING_SIZE), [0u64; 2]);
        let (rend, comp) = (worker_slot!(1, worker), worker_slot!(33, worker));
        let ((r1, s1), mut c1_words) = (ok!(g17p_push_r(&rend, &unrun)), [0u64; 2]);
        let (c1, cs1) = ok!(g17p_push_c(&comp, &c1_words));
        comp.set_kick(cs1, 0x301); rend.note_firmware_consumer(&r1); comp.set_producer(cs1, &r1);
        eqs!(rend.mark_g17p_restart(false) => (0, 1), comp.mark_g17p_restart(false) => (0, 1),
            rend.retire_hardirq(s1, 1) => 0);
        c1_words = [10, 20]; core::hint::black_box(&c1_words);
        comp.note_compute_record(0x301, 10, 20);
        eqs!(comp.retire_hardirq(cs1, 1) => 0, g17p_decide(&rend, &mut members) => D::Fail);
        checks!(ok!(members.first()).group.lost); rend.abort_all(ENODATA);
        eqs!(sksm_fence_err(&r1) => ENODATA.to_errno(),
            g17p_decide(&comp, &mut members) => D::Wait);
        checks!(ok!(members.first()).group.ran); comp.release_kept(ok!(members.first()).published);
        checks!(shim::fence_is_signaled(c1.raw()));
        eqs!(sksm_fence_err(&c1) => ECANCELED.to_errno());
        let (rend, comp) = (worker_slot!(3, worker), worker_slot!(34, worker));
        let ((r2, s2), mut c2_words) = (ok!(g17p_push_r(&rend, &unrun)), [0u64; 2]);
        let (c2, cs2) = ok!(g17p_push_c(&comp, &c2_words)); comp.set_kick(cs2, 0x302);
        let (r3, s3) = ok!(g17p_push_r(&rend, &unrun));
        eqs!(rend.mark_g17p_restart(false) => (0, 2), comp.mark_g17p_restart(false) => (0, 1),
            rend.retire_hardirq(s2, 1) => 0, rend.retire_hardirq(s3, 1) => 0);
        c2_words = [30, 40]; core::hint::black_box(&c2_words);
        comp.note_compute_record(0x302, 30, 40); eqs!(comp.retire_hardirq(cs2, 1) => 0);
        let mut joint = g17p_vec(2 * fence::STAMP_RING_SIZE);
        rend.restart_set(&mut joint); comp.restart_set(&mut joint);
        joint.sort_unstable_by_key(|m| m.published);
        eqs!(decide_replay(joint.iter().map(|m| m.group)) => D::Fail,
            g17p_decide(&rend, &mut members) => D::Replay,
            g17p_decide(&comp, &mut members) => D::Wait);
        comp.release_kept(ok!(members.first()).published); eqs!(sksm_fence_err(&c2) => 0);
        checks!(!shim::fence_is_signaled(r2.raw()) && !shim::fence_is_signaled(r3.raw()));
        rend.abort_all(ENODATA);
    }

    #[test] fn test_g17p_restart_hold_and_replay() {
        use fence::{FwTimes, Parked, ReplayDecision as D};
        use kernel::dma_fence::RawDmaFence;
        let worker = ok!(shim::Backlog::new(sksm_noop_cb, core::ptr::null_mut()));
        let slot = worker_slot!(1, worker);
        let sig = |f: &kernel::dma_fence::Fence| shim::fence_is_signaled(f.raw());
        let (mut members, mut parked) =
            (g17p_vec(fence::STAMP_RING_SIZE), g17p_vec::<Parked>(fence::STAMP_RING_SIZE));
        let (unrun, mut first) = ([0u64; 2], [0u64; 2]);
        let replay = |p: &Parked, rep, buf: &[u64; 2]| {
            let mut pr = slot.prepare_replay(&p.fence, false, rep, p.watch);
            Value::value(slot.push_full(&mut pr, None, FwTimes::G17pRender(buf.as_ptr())))
        };
        let (f1, _) = ok!(g17p_push_r(&slot, &first));
        let (f2, s2) = ok!(g17p_push_r(&slot, &unrun));
        eqs!(slot.mark_g17p_restart(false) => (0, 2)); checks!(slot.kept_since().is_some());
        eqs!(slot.retire_hardirq(s2, 1) => 0);
        checks!(!sig(&f1) && !sig(&f2), !slot.front_finished(s2));
        eqs!(g17p_decide(&slot, &mut members) => D::Replay);
        slot.take_set(&mut parked);
        let p1 = ok!(parked.first());
        eqs!(slot.in_flight() => 0, parked.len() => 2, p1.fence.raw() => f1.raw());
        checks!(slot.kept_since().is_none());
        first = [100, 200]; core::hint::black_box(&first);
        let (again, s3) = ok!(replay(p1, p1.replays + 1, &first));
        eqs!(again.raw() => f1.raw()); checks!(slot.attach_timestamps(s3, None).is_none());
        eqs!(slot.retire_hardirq(s3, 1) => 1, sksm_fence_err(&f1) => 0); checks!(sig(&f1));

        let (fx, sx) = ok!(g17p_push_r(&slot, &unrun));
        eqs!(slot.mark_g17p_restart(false) => (0, 1), slot.retire_hardirq(sx, 1) => 0);
        let mut taken: KVec<Parked> = g17p_vec(fence::STAMP_RING_SIZE);
        slot.take_set(&mut taken);
        let (again, sy) = ok!(replay(ok!(taken.first()), fence::MAX_REPLAYS, &unrun));
        eqs!(again.raw() => fx.raw(), slot.mark_g17p_restart(false) => (0, 1),
            slot.retire_hardirq(sy, 1) => 0, g17p_decide(&slot, &mut members) => D::Replay);
        checks!(ok!(members.first()).group.exhausted);
        slot.abort_all(ENODATA); eqs!(sksm_fence_err(&fx) => ENODATA.to_errno());

        let p2 = ok!(parked.get(1));
        let (_, s4) = ok!(replay(p2, p2.replays + 1, &unrun));
        checks!(slot.rollback(s4, EIO), !sig(&f2));
        p2.fence.set_error(ENODATA); p2.fence.signal();
        eqs!(sksm_fence_err(&f2) => ENODATA.to_errno());

        let mut later = [0u64; 2];
        let (f5, s5) = ok!(g17p_push_r(&slot, &later));
        eqs!(slot.mark_g17p_restart(false) => (0, 1));
        later = [100, 200]; core::hint::black_box(&later);
        eqs!(slot.retire_hardirq(s5, 1) => 0, g17p_decide(&slot, &mut members) => D::Wait);
        slot.release_kept(ok!(members.first()).published);
        checks!(sig(&f5)); eqs!(sksm_fence_err(&f5) => 0);

        let mut ran = [0u64; 2];
        let ((f6, _), (f7, s7)) = (ok!(g17p_push_r(&slot, &unrun)), ok!(g17p_push_r(&slot, &ran)));
        eqs!(slot.mark_g17p_restart(false) => (0, 2));
        ran = [100, 200]; core::hint::black_box(&ran);
        eqs!(slot.retire_hardirq(s7, 1) => 0, g17p_decide(&slot, &mut members) => D::Fail);
        slot.abort_all(ENODATA);
        eqs!(sksm_fence_err(&f6) => ENODATA.to_errno(), sksm_fence_err(&f7) => ENODATA.to_errno());

        let (comp, zero, started) = (worker_slot!(44, worker), [5u64, 5], [10u64, 20]);
        let (c1, cs1) = ok!(g17p_push_c(&comp, &started));
        let (c2, _) = ok!(g17p_push_c(&comp, &zero));
        eqs!(comp.mark_g17p_restart(false) => (1, 1)); comp.retire_hardirq(cs1, 1);
        eqs!(sksm_fence_err(&c1) => ECANCELED.to_errno()); checks!(!sig(&c2));
        comp.fail_kept_compute(ECANCELED); eqs!(sksm_fence_err(&c2) => ECANCELED.to_errno());
        slot.set_replay_worker(core::ptr::null_mut());
        comp.set_replay_worker(core::ptr::null_mut()); drop(worker);
    }

    #[test] fn test_graph_release_kills_once() {
        use queue::{graph_release, GraphRelease as R};
        const T: bool = true; const F: bool = false;
        let q = |kill| R::Quarantine { kill };
        for (h, st, dr, ack, k, fail, ex, exp) in [
            (T, F, T, F, F, F, F, R::Release), (T, F, F, F, F, F, F, q(T)),
            (T, F, F, F, T, F, F, q(F)), (T, F, T, F, T, F, F, q(F)),
            (T, F, T, T, F, F, F, q(T)), (F, F, T, F, F, F, F, q(F)),
            (F, T, F, F, F, F, F, R::Free), (F, T, T, F, T, F, F, R::Free),
        ] { eqs!(graph_release(h, st, dr, ack, k, fail, ex) => exp); }
    }

    #[test] fn test_next_freelist_gen_wraps_nonzero() {
        use queue::next_freelist_gen as f;
        eqs!(f(0) => 1, f(1) => 2, f(41) => 42, f(u64::MAX) => 1);
    }

    #[test] fn test_g17p_compute_pool_settled_before_release() {
        use queue::compute_quarantine_pool_settled as s;
        checks!(s(true, true, || false, false, false), s(false, false, || false, false, false),
            s(false, true, || true, false, false), !s(false, true, || false, false, false),
            s(false, true, || false, true, false), s(false, true, || false, false, true));
    }

    #[test] fn test_failed_context_killed_once_before_pooling() {
        use queue::{graph_release, quarantine_settled, GraphRelease as R};
        const T: bool = true; const F: bool = false;
        let q = |kill| R::Quarantine { kill };
        for (h, st, dr, ack, k, fail, ex, exp) in [
            (T, F, T, F, F, F, F, R::Release), (T, F, T, F, F, T, F, q(T)),
            (T, F, T, F, T, T, F, q(F)), (F, T, T, F, F, T, F, R::Free),
        ] { eqs!(graph_release(h, st, dr, ack, k, fail, ex) => exp); }
        for (k, ack, dr, r, st, exp) in [
            (T, F, T, F, F, F), (T, F, T, T, F, F), (T, T, F, F, F, T), (T, F, F, F, T, T),
            (F, F, T, F, F, T), (F, F, F, T, F, T), (F, F, F, F, F, F),
        ] { eqs!(quarantine_settled(k, ack, || dr, r, st) => exp); }
    }

    #[test] fn test_quarantine_never_frees_while_firmware_runs() {
        use queue::{quarantine_exit, quarantine_settled, QuarantineExit as E};
        let (prod, done, rprod, rdone) = (25u32, 25u32, 8_061_051u32, 8_061_051u32);
        checks!(!quarantine_settled(true, false, || false, false, false),
            !quarantine_settled(true, false, || true, true, false),
            quarantine_settled(true, true, || false, false, false));
        let (finfo, far, esr): (u64, u64, u64) =
            (0x0082_6912_0211, 0xffff_fc20_07bc_c012, 0x9600_0007);
        eqs!(quarantine_exit(false, || prod == done) => E::Recycle,
            quarantine_exit(false, || rprod == rdone) => E::Recycle,
            quarantine_exit(false, || false) => E::Keep,
            quarantine_exit(true, || true) => E::Free, quarantine_exit(true, || false) => E::Free,
            fw::restart_blamed_qid(0xffff_ffff) => -1, 1u64 << 6 => 0x40,
            ((finfo >> 17) & 0x3f, (finfo >> 9) & 0xff) => (9, 0x1),
            esr & 0x3f => 0x07, esr & (1 << 6) => 0,
            far.wrapping_sub(0xffff_fc20_0000_0000) & 0x3fff => 0x12);
        checks!(finfo & 0x10 != 0);
    }

    #[test] fn test_compute_fault_pending() {
        let t = 7 * 0x100;
        for (f, c, st, tgt, exp) in [
            (None, false, 0, t, false), (Some(5 * 0x100), true, 4 * 0x100, t, true),
            (Some(5 * 0x100), false, 4 * 0x100, t, true),
            (Some(7 * 0x100), true, 6 * 0x100, t, false),
            (Some(7 * 0x100), false, 6 * 0x100, t, true),
            (Some(5 * 0x100), true, 7 * 0x100, t, false),
            (Some(0x100), true, 0xffff_ff00, 0x100, false),
            (Some(0xffff_ff00), true, 0xffff_fe00, 0x100, true),
        ] { eqs!(queue::compute_fault_pending(f, c, st, tgt) => exp); }
        let slot = stamp_slot!(32);
        eqs!(slot.compute_fault() => None);
        slot.note_compute_fault(5 * 0x100); slot.note_compute_fault(3 * 0x100);
        eqs!(slot.compute_fault() => Some(5 * 0x100));
        slot.note_compute_fault(0);
        eqs!(slot.compute_fault() => Some(5 * 0x100));
        slot.note_compute_fault(9 * 0x100);
        eqs!(slot.compute_fault() => Some(9 * 0x100));
    }

    #[test] fn test_g17p_failed_open_owner() {
        use queue::{failed_open_owner, OpenOwner as O};
        const T: bool = true; const F: bool = false;
        let (asid, unit) = (|f: u64| ((f >> 17) & 0x3f) as u32, |f: u64| ((f >> 9) & 0xff) as u32);
        let (g1, g2): (u64, u64) = (0x0081_a90c_0211, 0x0081_a90c_2211);
        let guilty = (1u64 << asid(g1)) | (1u64 << asid(g2));
        eqs!(fw::restart_blamed_qid(0x22) => 34, (asid(g1), unit(g1)) => (6, 0x1),
            fw::restart_blamed_qid(0x21) => 33, (asid(g2), unit(g2)) => (6, 0x11),
            guilty => 1u64 << 6);
        checks!(g1 & 0x10 != 0, g2 & 0x10 != 0);
        let failed = |a: u32| guilty & (1u64 << a) != 0;
        for (g, a, o, h, ok, r, exp) in [
            (T, 6, T, T, T, F, O::Close), (T, 6, T, T, T, T, O::Later),
            (T, 5, T, T, T, F, O::Keep), (T, 8, T, T, T, F, O::Keep), (F, 6, T, T, T, F, O::Keep),
            (T, 6, F, T, T, F, O::Keep), (T, 6, T, F, T, F, O::Keep),
            (T, 6, T, T, F, F, O::Keep), (T, 6, T, T, F, T, O::Keep),
        ] { eqs!(failed_open_owner(g, failed(a), o, h, ok, r) => exp); }
    }

    #[test] fn test_queue_closes_once() {
        use queue::Closed;
        let mut c = Closed::default();
        eqs!(c => Closed::Open); checks!(c.close(true));
        eqs!(c => Closed::ForOpenClient); checks!(!c.close(false), !c.close(true));
        eqs!(c => Closed::ForOpenClient);
        let mut c = Closed::default();
        checks!(c.close(false)); eqs!(c => Closed::ByClient);
        checks!(!c.close(true)); eqs!(c => Closed::ByClient);
    }

    #[test] fn test_g17p_guilty_restart_tells_worker() {
        use core::sync::atomic::{AtomicU32, Ordering};
        use kernel::time::{delay::fsleep, Delta};
        static RUNS: AtomicU32 = AtomicU32::new(0);
        extern "C" fn count(_: *mut core::ffi::c_void) { RUNS.fetch_add(1, Ordering::AcqRel); }
        let ran_since = |before: u32, ms: u32| {
            for _ in 0..ms {
                if RUNS.load(Ordering::Acquire) != before { return true; }
                fsleep(Delta::from_millis(1));
            }
            RUNS.load(Ordering::Acquire) != before
        };
        let worker = ok!(shim::Backlog::new(count, core::ptr::null_mut()));
        let slot = worker_slot!(33, worker);
        let ((f, _), before) = (ok!(slot.push(true)), RUNS.load(Ordering::Acquire));
        eqs!(slot.mark_g17p_restart(true) => (1, 0));
        slot.abort_all(EIO); eqs!(sksm_fence_err(&f) => EIO.to_errno(), slot.in_flight() => 0);
        slot.kick_worker(); checks!(ran_since(before, 1000));
        slot.set_replay_worker(core::ptr::null_mut());
        let settled = RUNS.load(Ordering::Acquire);
        slot.kick_worker(); checks!(!ran_since(settled, 20)); drop(worker);
    }

    #[test] fn test_g17p_restart_keeps_surviving_kicks() {
        let slot = stamp_slot!(1);
        let push = |p: &[u64; 2], k: u64| {
            let pushed = g17p_push_r(&slot, p);
            if let Some((_, s)) = pushed.as_ref() { slot.set_kick(*s, k); }
            pushed
        };
        let (done, running, unrun) = ([100u64, 200], [7_093_672_330u64, 0], [0u64; 2]);
        let (k1, k2, k3, k4) =
            (0x200_0000_0009, 0x200_0000_000a, 0x200_0000_000b, 0x200_0000_000c);
        let _ = (ok!(push(&done, k1)), ok!(push(&running, k2)));
        let ((_, s3), (_, s4)) = (ok!(push(&unrun, k3)), ok!(push(&unrun, k4)));
        eqs!(slot.surviving_kick() => None, slot.mark_g17p_restart(false) => (1, 2),
            slot.surviving_kick() => Some(k4),
            queue::surviving_kick(Some((1, k4)), slot.surviving_kick()) => Some((1, k4)),
            slot.retire_hardirq(s3, 1) => 3, slot.surviving_kick() => Some(k4),
            slot.retire_hardirq(s4, 1) => 1, slot.surviving_kick() => None,
            queue::surviving_kick(Some((1, k4)), None) => None);
        let _ = ok!(push(&unrun, k4 + 1));
        eqs!(slot.mark_g17p_restart(true) => (1, 0), slot.surviving_kick() => None);
        let comp = stamp_slot!(44);
        let (_, cs) = ok!(comp.push_full(
            &mut ok!(comp.prepare(true)), None, fence::FwTimes::G17pCompute([0; 2]),
        ));
        comp.set_kick(cs, k1);
        eqs!(comp.mark_g17p_restart(false) => (1, 0), comp.surviving_kick() => None,
            queue::surviving_kick(Some((44, k1)), comp.surviving_kick()) => None);
    }

    #[test] fn test_progress_since() {
        let slot = stamp_slot!(16);
        eqs!(slot.progress_since() => None);
        let (before, (_, s1)) = (fence::now_ns(), ok!(slot.push(true)));
        let (first, (_, s2)) = (ok!(slot.progress_since()), ok!(slot.push(true)));
        checks!(first >= before);
        eqs!(slot.progress_since() => Some(first), slot.retire_hardirq(s1, 1) => 1);
        checks!(ok!(slot.progress_since()) >= first);
        let later = fence::now_ns();
        slot.note_progress(later);
        eqs!(slot.progress_since() => Some(later), slot.retire_hardirq(s2, 1) => 1,
            slot.progress_since() => None);
        slot.note_progress(fence::now_ns()); eqs!(slot.progress_since() => None);
        let _ = ok!(slot.push(true)); checks!(slot.progress_since().is_some());
        slot.abort_all(ETIMEDOUT); eqs!(slot.progress_since() => None);
    }

    #[test] fn test_fw_wait_sources() {
        use kernel::dma_fence::RawDmaFence;
        let slot = stamp_slot!(5);
        let (f, _) = ok!(slot.push(true));
        let src = make_fw_src(37, 0x12_3456_789a, true, 3, 2, false);
        eqs!(sksm_fw_src(&f) => None); fence::export_source(&f, src);
        eqs!(sksm_fw_src(&f) => Some(src), src.dep_word() => 0x12_3456_789a | (37 << 40));
        let mut waits = queue::FwWaits::new();
        checks!(waits.adopt(&f, src.vm, false), waits.untaken());
        for (c, ch) in [(true, 0), (false, 1), (true, 2), (false, 0), (true, 1)] {
            let mut deps = [(0, 0, 0); 8];
            checks!(waits.settled(c, ch, src.gen));
            eqs!(waits.take(c, ch, &mut deps) => 1,
                deps[0] => (src.qid, src.ts, if c { 1 } else { 2 }));
            checks!(!waits.untaken(), waits.settled(c, ch, src.gen));
            eqs!(waits.take(c, ch, &mut deps) => 0);
        }
        checks!(!waits.settled(true, 0, src.gen + 1));
        let (f2, s2) = ok!(slot.push(false));
        let top = fence::FwSource { qid: crate::chip::MAX_QIDS - 1, render: false, ..src };
        fence::export_source(&f2, top);
        let (stub, mut leaves) = (shim::fence_stub(), [const { None }; 8]);
        eqs!(sksm_fw_src(&f2) => Some(top), sksm_fw_src(&stub) => None,
            shim::fence_leaves(&f, &mut leaves) => Some(1),
            shim::fence_leaves(&stub, &mut leaves[1..]) => Some(0),
            leaves[0].as_ref().map(|l| l.raw()) => Some(f.raw()),
            slot.retire_hardirq(s2, 1) => 2, shim::fence_leaves(&f, &mut leaves[1..]) => Some(0));
    }

    #[test] fn test_fw_wait_host_ts_decoupling() {
        use queue::{publication_waits, settle_inputs, FwWaits};
        const VM: u32 = 9;
        let slot = stamp_slot!(11);
        let ((f, _), src) = (ok!(slot.push(true)), make_fw_src(11, 0x200, false, VM, 4, true));
        fence::export_source(&f, src);
        eqs!(sksm_fw_src(&f) => Some(src));
        let (mut qa, mut nqa, mut deps) = (FwWaits::new(), FwWaits::new(), [(0, 0, 0); 8]);
        checks!(!qa.adopt(&f, VM, false), !qa.untaken(), !qa.has_host_ts(),
            nqa.adopt(&f, VM, true), nqa.untaken(), nqa.has_host_ts(),
            nqa.settled(false, 0, src.gen));
        eqs!(nqa.take(false, 0, &mut deps) => 1, deps[0] => (src.qid, src.ts, 1));
        let (mut ins, mut host, mut failed) = (KVec::new(), KVec::new(), false);
        ok!(ins.push(f.clone(), GFP_KERNEL));
        let (mut fw_nqa, mut fw_qa, mut pubs) = (FwWaits::new(), FwWaits::new(), KVec::new());
        ok!(settle_inputs(&mut ins, &mut host, &mut failed, true, true, &mut fw_nqa, VM, src.gen));
        checks!(host.is_empty() && !failed && fw_nqa.untaken() && fw_nqa.has_host_ts());
        ok!(settle_inputs(&mut ins, &mut host, &mut failed, true, false, &mut fw_qa, VM, src.gen));
        eqs!((host.len(), ins.len()) => (1, 0));
        checks!(!fw_qa.untaken() && !fw_qa.has_host_ts(),
            !ok!(publication_waits(&f, VM, false, &mut pubs)), pubs.is_empty());
        slot.abort_all(ECANCELED);
    }

    #[test] fn test_fw_wait_transitive_host_ts_and_settle() {
        use kernel::dma_fence::RawDmaFence;
        use queue::{deferred_no_query_access, ForeignTsWriters, FwWaits, FOREIGN_TS_MAX};
        const VM: u32 = 12;
        let (slot_p, slot_q) = (stamp_slot!(31), stamp_slot!(32));
        let (f_p, s_p) = ok!(slot_p.push(true));
        let src_p = make_fw_src(31, 0x300, false, VM, 7, true);
        fence::export_source(&f_p, src_p);
        let (mut q_w, mut q_for) = (FwWaits::new(), ForeignTsWriters::new());
        let mut deps = [(0, 0, 0); 8];
        checks!(q_w.adopt(&f_p, VM, true), q_w.has_host_ts(), q_w.settled(false, 0, src_p.gen),
            q_for.can_record(&q_w));
        eqs!(q_w.take(false, 0, &mut deps) => 1);
        q_for.record(&q_w);
        let pending = q_for.first_pending();
        checks!(pending.is_some(), q_for.has_pending(), !slot_q.host_timestamps_pending());
        eqs!(pending.as_ref().map(|f| f.raw()) => Some(f_p.raw()));
        let (f_q1, s_q1) = ok!(slot_q.push(false));
        let exp_q = |f: &kernel::dma_fence::Fence, ts| {
            let s = make_fw_src(32, ts, true, VM, 7, slot_q.host_timestamps_pending());
            fence::export_source(f, s);
        };
        exp_q(&f_q1, 0x400);
        let snap = q_for.snapshot_pending();
        let foreign_f = ok!(snap[0].as_ref());
        eqs!(foreign_f.raw() => f_p.raw());
        let out_q1 = ok!(shim::OutFence::new()).arm(&[f_q1.raw(), foreign_f.raw()], None);
        eqs!(slot_q.retire_hardirq(s_q1, 1) => 1);
        let (mut r_w, mut q2_w, mut untaken) = (FwWaits::new(), FwWaits::new(), FwWaits::new());
        checks!(shim::fence_is_signaled(f_q1.raw()), !shim::fence_is_signaled(out_q1.raw()),
            !r_w.adopt(&out_q1, VM, false), q2_w.adopt(&out_q1, VM, true), q2_w.has_host_ts(),
            untaken.adopt(&f_p, VM, true), untaken.has_host_ts());
        let (f_q2, s_q2) = ok!(slot_q.push(false));
        exp_q(&f_q2, 0x401);
        let out_q2 = ok!(shim::OutFence::new()).arm(&[f_q2.raw(), f_p.raw()], None);
        eqs!(slot_p.retire_hardirq(s_p, 1) => 1);
        checks!(shim::fence_is_signaled(out_q1.raw()), !shim::fence_is_signaled(out_q2.raw()),
            q_for.first_pending().is_none(), !q_for.has_pending(),
            untaken.settled(true, 0, src_p.gen), !untaken.has_host_ts(),
            q_w.settled(false, 0, src_p.gen), !q_w.has_host_ts(),
            r_w.adopt(&out_q2, VM, false), !r_w.has_host_ts());
        let mut cap_for = ForeignTsWriters::new();
        let mut cap_slots: KVec<kernel::sync::Arc<fence::StampSlot>> = KVec::new();
        let mut cap_stamps: KVec<u64> = KVec::new();
        for i in 0..=FOREIGN_TS_MAX {
            let slot = stamp_slot!(40 + i as u32);
            let (f, s) = ok!(slot.push(true));
            let src = make_fw_src(40 + i as u32, 0x500 + i as u64, false, VM, 7, true);
            fence::export_source(&f, src);
            let mut w = FwWaits::new();
            checks!(w.adopt(&f, VM, true));
            if i < FOREIGN_TS_MAX {
                checks!(cap_for.can_record(&w));
            } else {
                checks!(!cap_for.can_record(&w), w.first_host_ts_fence().is_some());
                eqs!(ok!(cap_slots.first()).retire_hardirq(*ok!(cap_stamps.first()), 1) => 1);
                checks!(cap_for.can_record(&w));
            }
            cap_for.record(&w);
            ok!(cap_slots.push(slot, GFP_KERNEL)); ok!(cap_stamps.push(s, GFP_KERNEL));
        }
        for (slot, s) in cap_slots.iter().zip(cap_stamps.iter()).skip(1) {
            eqs!(slot.retire_hardirq(*s, 1) => 1);
        }
        let mk_cmd = |ty, fl| {
            let mut c = ring::DecodedCmd::zeroed();
            c.pkt_type = ty as u16; c.compute.compute_flags = fl; c
        };
        let r_cmd = mk_cmd(uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER, 0);
        let c_nqa = mk_cmd(uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE,
            uapi::drm_aurora_compute_flags_DRM_AURORA_COMPUTE_NO_QUERY_ACCESS);
        let c_qa = mk_cmd(uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE, 0);
        checks!(!deferred_no_query_access(false, core::slice::from_ref(&r_cmd)),
            deferred_no_query_access(true, &[r_cmd.clone(), c_nqa.clone()]),
            !deferred_no_query_access(true, &[r_cmd, c_nqa, c_qa]));
        eqs!(slot_q.retire_hardirq(s_q2, 1) => 1);
    }

    #[test] fn test_compute_placement() {
        use queue::{compute_spread as sp, CompThrough as C, ComputeLog, ComputeMark};
        checks!(sp(ring::COST_HEAVY, false), !sp(ring::COST_LIGHT, true));
        for c in [0, ring::COST_AUTO] { checks!(!sp(c, false), sp(c, true)); }
        let mut log = ok!(ComputeLog::new());
        let mk = |seq, ch| ComputeMark { seq, ch, kick: 10 + seq, stamp: seq };
        for (seq, ch) in [(1, 1), (2, 0), (3, 1), (4, 2)] { log.note(mk(seq, ch)); }
        for (back, ch, exp) in [
            (3, 1, C::At(mk(1, 1))), (3, 2, C::Nothing), (2, 1, C::At(mk(3, 1))),
            (1, 2, C::Newest), (5, 1, C::Nothing), (0, 1, C::Nothing),
        ] { eqs!(log.compute_prior(5, back, ch) => exp); }
        log.note(mk(130, 0));
        eqs!(log.compute_prior(131, 130, 1) => C::Newest);
    }

    #[test] fn test_m5_sibling_visibility() {
        let (slot, mut ch) = (stamp_slot!(32), queue::ComputeVisibility::default());
        let ((_, a), (_, b)) = (ok!(slot.push(true)), ok!(slot.push(true)));
        let (_, c) = ok!(slot.push(true));
        ch.publish(a, false); ch.publish(b, false); ch.publish(c, true);
        slot.retire_hardirq(a, 0); checks!(ch.pending(&slot).is_some());
        slot.retire_hardirq(b, 0); checks!(ch.pending(&slot).is_none());
        eqs!(slot.in_flight() => 1); slot.retire_hardirq(c, 0);
    }

    #[test] fn test_compute_channel() {
        use queue::compute_channel as pick;
        eqs!(pick(false, &[(5, 1), (0, 0)], true) => Some(0),
            pick(true, &[(0, 3), (2, 1)], true) => Some(0),
            pick(true, &[(1, 3)], true) => Some(0), pick(true, &[(2, 3)], true) => None,
            pick(true, &[(1, 3), (1, 2)], true) => None,
            pick(true, &[(2, 3), (0, 1)], true) => Some(1),
            pick(true, &[(1, 3), (1, 2), (1, 4)], false) => Some(1),
            pick(true, &[(2, 3)], false) => Some(0));
    }

    #[test] fn test_sksm_graph_from_worker() {
        use queue::sksm_graph_from_worker as f;
        checks!(f(false, false, true), !f(false, false, false), !f(false, true, true),
            !f(false, true, false), !f(true, false, true), !f(true, false, false));
    }

    #[test] fn test_sksm_render_claim_at_kick() {
        use queue::sksm_render_claim_at_kick as f;
        checks!(f(false, false, false), !f(false, false, true), !f(false, true, true),
            !f(false, true, false), !f(true, false, false));
    }

    #[test] fn test_wc_fw_obj_no_clean() {
        let mut buf = [0u8; 256];
        let p = buf.as_mut_ptr();
        let (wb, wc) = (fw::FwObj::kunit_view(p, 256, false), fw::FwObj::kunit_view(p, 256, true));
        checks!(wb.kunit_cleans(0, 256), wb.kunit_cleans(64, 64), !wb.kunit_cleans(200, 64),
            !wb.kunit_cleans(0, 0), !wc.kunit_cleans(0, 256), !wc.kunit_cleans(64, 64));
        wb.clean_all(); wb.clean_range_nodsb(0, 64); wc.clean_all(); wc.clean_range(0, 64);
    }

    #[test] fn test_classic_fw_asc_cached_pte_policy() {
        let attr = |pte: u64| (pte >> 2) & 7;
        let act = fw::CLASSIC_ACTIVITY_PAGE;
        eqs!(
            act => 0x2c000 / kernel::page::PAGE_SIZE,
            fw::classic_priv_cluster_pte(act) => uat::PTE_FW_CACHED_RW,
            fw::classic_priv_cluster_pte(0) => uat::PTE_FW_SHARED_RW,
            fw::classic_priv_cluster_pte(act - 1) => uat::PTE_FW_SHARED_RW,
            fw::classic_priv_cluster_pte(act + 1) => uat::PTE_FW_SHARED_RW,
            fw::classic_boot_reg_pte(0) => uat::PTE_FW_CACHED_RW,
            fw::classic_boot_reg_pte(1) => uat::PTE_FW_SHARED_RW,
            fw::classic_boot_reg_pte(3) => uat::PTE_FW_SHARED_RW,
            attr(uat::PTE_FW_CACHED_RW) => 0,
            attr(uat::PTE_FW_SHARED_RW) => 2,
            shim::classic_vertex_clustering() => 1
        );
        checks!(
            fw::CL_QSTATE_OFF + 0x80 <= fw::CL_PIPE_SCRATCH_BYTES,
            fw::CL_QINFO_OFF + 0x24c0 <= fw::CL_PIPE_CACHED_BYTES,
            fw::CL_R_TA_NOTIFIER_OFF + 0x1000 <= fw::CL_R_GRAPH_BYTES,
            fw::CL_R_FS_QINFO_OFF + 0x24c0 <= fw::CL_R_CACHED_BYTES
        );
    }

    #[test] fn test_m5_comp_cfg_records_fw_cached() {
        use queue::{sksm_comp_cfg_at as at, CompCfgAt};
        let attr = |pte: u64| (pte >> 2) & 7;
        let (cfg, recs, ticks) =
            (fw::FW_OBJ_WC_FW_CACHED_PTE, fw::fw_obj_wc_pte(false), fw::fw_obj_wc_pte(true));
        eqs!(cfg => uat::PTE_FW_CACHED_RW, recs => uat::PTE_FW_SHARED_RW,
            ticks => uat::PTE_GPU_FW_SHARED_RW, attr(cfg) => 0, attr(recs) => 2,
            attr(ticks) => 2, cfg ^ recs => 2 << 2);
        for s in 0..64 {
            eqs!(at(true, s) => CompCfgAt::Cached(s * 0x1000),
                at(false, s) => CompCfgAt::Records(s * 0x2000));
        }
        let mut pool = fw::FwPoolInner::default();
        for _ in 0..fw::SKSM_COMP_GRAPH_SLOTS {
            checks!(pool.reserve_cached(CachedFamily::Descriptor, queue::SKSM_COMP_CFG_BYTES));
        }
        eqs!(pool.cached.desc_bytes => fw::SKSM_COMP_GRAPH_SLOTS * queue::SKSM_COMP_CFG_BYTES);
        checks!(pool.cached.desc_bytes <= fw::FW_CACHED_DESC_MAX_BYTES);
    }

    #[test] fn test_m5_comp_cfg_records_layout() {
        use queue::{
            sksm_comp_cfg_at as at, CompCfgAt, SKSM_COMP_ANN_OFF, SKSM_COMP_CFG_BYTES,
            SKSM_COMP_CFG_STRIDE, SKSM_COMP_PRED_OFF, SKSM_QUEUE_CONFIG_BYTES,
        };
        eqs!(SKSM_QUEUE_CONFIG_BYTES => 0xc0, SKSM_COMP_CFG_STRIDE => 0x1000,
            SKSM_COMP_CFG_BYTES => 64 * 0x1000, SKSM_COMP_CFG_BYTES % chip::PAGE_SIZE => 0,
            SKSM_COMP_PRED_OFF => 0x400, SKSM_COMP_ANN_OFF => 0x800);
        let mut end = 0usize;
        for slot in 0..64 {
            let off = ok!(match at(true, slot) { CompCfgAt::Cached(o) => Some(o), _ => None });
            eqs!(off % 0x100 => 0); checks!(off >= end);
            end = off + SKSM_QUEUE_CONFIG_BYTES;
            checks!(end <= (slot + 1) * SKSM_COMP_CFG_STRIDE, end <= SKSM_COMP_CFG_BYTES);
            let rec = ok!(match at(false, slot) { CompCfgAt::Records(r) => Some(r), _ => None });
            let regions = [(rec, SKSM_QUEUE_CONFIG_BYTES), (rec + SKSM_COMP_PRED_OFF, 0x40),
                (rec + SKSM_COMP_ANN_OFF, 0x40), (rec + 0x1000, 0x10)];
            for (i, &(a, alen)) in regions.iter().enumerate() {
                checks!(a + alen <= (slot + 1) * 0x2000);
                for &(b, blen) in &regions[i + 1..] { checks!(a + alen <= b || b + blen <= a); }
            }
        }
        let last = ok!(match at(true, 63) { CompCfgAt::Cached(l) => Some(l), _ => None });
        eqs!(last + SKSM_COMP_CFG_STRIDE => SKSM_COMP_CFG_BYTES);
    }

    #[test] fn test_retained_bytes_counts_cfg_records() {
        let objs = [0x20000usize, 0x100000, 0xc000, 0x4000, 0x80000];
        let base: u64 = objs.iter().map(|&s| s as u64).sum();
        eqs!(
            queue::retained_bytes(objs.iter().copied(),
                [None, Some(queue::SKSM_COMP_CFG_BYTES)].into_iter()) => base + 0x40000,
            queue::retained_bytes(objs.iter().copied(),
                [Some(0x20000), None].into_iter()) => base + 0x20000,
            queue::retained_bytes(objs.iter().copied(), core::iter::empty()) => base,
        );
    }

    #[test] fn test_backlog_worker_rt_unbound() {
        let (cpus, policy, prio, online) = ok!(shim::backlog_selftest());
        eqs!(cpus => online, policy => 1, prio => 1); // SCHED_FIFO == 1
        checks!(cpus >= 1);
    }

    #[test] fn test_top_cpu_util_min() {
        use fw::{backlog_cpu_util_min as bg, top_cpu_util_min as top_u, WAIT_UTIL_MIN_BASE as B,
            WAIT_UTIL_MIN_CAP as CAP};
        for (nt, t, exp) in [
            (0, 1024, B), (0, 0, B), (1024, 1024, B), (456, 1024, 512), (510, 1024, 512),
            (794, 1024, CAP), (512, 1024, 768), (600, 1024, 812), (920, 1024, 921),
            (1023, 1024, 1024), (300, 500, 301),
        ] { eqs!(top_u(nt, t) => exp); }
        let m5 = top_u(794, 1024);
        checks!(m5 > 794 && m5 < 1024);
        eqs!(bg(0, 1024) => 0, bg(1024, 1024) => 0, bg(456, 1024) => 512, bg(794, 1024) => CAP);
        let (nt, t) = shim::cpu_capacity_bounds();
        let live = top_u(nt, t);
        checks!(t <= 1024, nt <= t, (B..=1024).contains(&live));
        if nt > 0 && nt < t { checks!(live > nt); }
    }

    #[test] fn test_backlog_signal_during_arm_retry() {
        use queue::{backlog_arm_action as act, BacklogArmAction as A};
        eqs!(act(true, true, false, 1) => A::Done, act(true, true, false, 0) => A::Done,
            act(true, false, false, 1) => A::RetryNow, act(true, false, false, 0) => A::Kick,
            act(false, false, true, 1) => A::Kick, act(false, false, false, 1) => A::Done);
    }

    #[test] fn test_mem_ledger_unreclaimable() {
        use kernel::sync::Arc;
        let page = 1u64 << 14;
        eqs!(gem::pct_of(16 << 30, gem::CLIENT_UNRECLAIMABLE_PCT) => 8 << 30,
            gem::pct_of(199, gem::CLIENT_UNRECLAIMABLE_PCT) => 99,
            gem::pct_of(100 * page, gem::UNRECLAIMABLE_PCT) => 67 * page);
        let ledger = ok!(Arc::new(gem::Ledger::new(67 * page, 50 * page), GFP_KERNEL));
        let (a, b) = (ok!(Arc::new(gem::FileMem::new(), GFP_KERNEL)),
            ok!(Arc::new(gem::FileMem::new(), GFP_KERNEL)));
        let a1 = ok!(gem::MemReservation::user(&ledger, 50 * page, &a));
        eqs!(gem::MemReservation::user(&ledger, page, &a).err() => Some(ENOMEM),
            (a.unreclaimable(), ledger.totals()) => (50 * page, (50 * page, 0)),
            a.bytes() => (50 * page, 0));
        let b1 = ok!(gem::MemReservation::user(&ledger, 17 * page, &b));
        eqs!(gem::MemReservation::user(&ledger, page, &b).err() => Some(ENOMEM),
            b.unreclaimable() => 17 * page);
        drop(b1);
        let k = gem::MemReservation::kernel(&ledger, 80 * page);
        eqs!(ledger.totals() => (50 * page, 80 * page), ledger.device_used() => 130 * page);
        let b2 = ok!(gem::MemReservation::user(&ledger, 17 * page, &b));
        eqs!(ledger.totals() => (67 * page, 80 * page), b.unreclaimable() => 17 * page);
        let k2 = gem::MemReservation::kernel(&ledger, page);
        eqs!(gem::MemReservation::user(&ledger, page, &b).err() => Some(ENOMEM));
        drop((b, b2, gem::MemReservation::none(), k, k2)); eqs!(ledger.totals() => (50 * page, 0));
        drop(a1); eqs!(ledger.totals() => (0, 0), (a.unreclaimable(), a.bytes()) => (0, (0, 0)));
    }

    #[test] fn test_classic_priority_order() {
        use fw::{classic_outranked as out, classic_waiter_live as live,
            CLASSIC_WAITER_GRACE_NS as G};
        checks!(out(1, 2, [(2, 1)]), !out(1, 2, [(1, 1)]), !out(1, 2, [(2, 2)]),
            !out(1, 2, [(2, 3)]), !out(1, 1, [(2, 1), (3, 2)]), out(1, 3, [(2, 3), (3, 2)]),
            !out(1, 2, core::iter::empty::<(u32, u8)>()), live(Some(false), 0, 10 * G),
            live(None, 100, 100 + G - 1), !live(None, 100, 100 + G),
            live(Some(true), 100, 100), !live(Some(true), 100, 100 + G));
    }

    #[test]
    fn test_classic_directed_wakeup_no_herd() {
        use fw::{ClassicEngineTrack, ClassicTurn, ClassicWaitKind, CLASSIC_WAITER_GRACE_NS};
        use kernel::dma_fence::{Fence, RawDmaFence};

        let mut tr = ok!(ClassicEngineTrack::new());
        let slot1 = stamp_slot!(1);
        let (f1, _) = ok!(slot1.push(true));
        ok!(tr.note_compute_for_test(1, f1.clone(), false));

        // 8 queues (VMs 2..=9) wait behind VM 1's active compute fence.
        let mut gates: [Option<Fence>; 8] = [const { None }; 8];
        let mut now = 1_000_000u64;
        for (i, slot) in gates.iter_mut().enumerate() {
            let q = (i + 2) as u32;
            let g = ok!(tr.register_waiter(
                ClassicTurn { queue: q, prio: 1 },
                q,
                ClassicWaitKind::Compute { rt: false },
                Some(f1.clone()),
                now,
            ));
            checks!(!shim::fence_is_signaled(g.raw()), g.raw() != f1.raw());
            *slot = Some(g);
            now += 1_000;
        }
        eqs!(tr.waiter_count_for_test() => 8);
        // Active fence still unsignaled -> 0 wakeups.
        checks!(tr.take_next_wake(now).is_none());

        // Retire f1: strictly ONE waiter (earliest FIFO, queue 2) wakes!
        eqs!(slot1.retire_hardirq(1, 1) => 1);
        let w2 = ok!(tr.take_next_wake(now));
        eqs!(w2.raw() => ok!(gates[0].as_ref()).raw());
        w2.signal();
        checks!(shim::fence_is_signaled(ok!(gates[0].as_ref()).raw()));
        for g in gates[1..].iter().flatten() {
            checks!(!shim::fence_is_signaled(g.raw()));
        }
        // Second wake while queue 2 is inside its woken grace window wakes NOBODY.
        checks!(tr.take_next_wake(now + 10_000).is_none());

        // If queue 2 cancels/forgets without submitting, baton passes immediately to queue 3!
        let (own, next) = tr.forget_waiter(2, now + 20_000);
        checks!(own.is_none());
        let w3 = ok!(next);
        eqs!(w3.raw() => ok!(gates[1].as_ref()).raw());
        w3.signal();
        for g in gates[2..].iter().flatten() {
            checks!(!shim::fence_is_signaled(g.raw()));
        }

        // A high-priority waiter (prio 0, queue 20) jumps ahead of prio-1 waiters (4..=9)
        // once queue 3 expires past CLASSIC_WAITER_GRACE_NS.
        let g_hi = ok!(tr.register_waiter(
            ClassicTurn { queue: 20, prio: 0 },
            20,
            ClassicWaitKind::Compute { rt: false },
            None,
            now + 30_000,
        ));
        let later = now + 20_000 + CLASSIC_WAITER_GRACE_NS;
        let w_hi = ok!(tr.take_next_wake(later));
        eqs!(w_hi.raw() => g_hi.raw());
        w_hi.signal();

        // Non-mesh render concurrency: VM 30 active non-mesh render lets VM 31 non-mesh
        // render wake while compute waiters stay asleep.
        let mut drained: [Option<Fence>; 16] = [const { None }; 16];
        let _ = tr.drain_all_gates(&mut drained);
        let slot_r = stamp_slot!(2);
        let (fr, _) = ok!(slot_r.push(false));
        ok!(tr.note_render_for_test(30, fr.clone(), false, false));
        let g_comp = ok!(tr.register_waiter(
            ClassicTurn { queue: 32, prio: 1 },
            32,
            ClassicWaitKind::Compute { rt: false },
            None,
            later + 2_000,
        ));
        let g_rend = ok!(tr.register_waiter(
            ClassicTurn { queue: 31, prio: 1 },
            31,
            ClassicWaitKind::Render { mesh: false, initbm: false },
            None,
            later + 3_000,
        ));
        let w_r = ok!(tr.take_next_wake(later + 4_000));
        eqs!(w_r.raw() => g_rend.raw());
        w_r.signal();
        checks!(
            !shim::fence_is_signaled(g_comp.raw()),
            shim::fence_is_signaled(g_rend.raw())
        );
        eqs!(slot_r.retire_hardirq(1, 1) => 1);
    }

    #[test]
    fn test_classic_waiter_broadcast_fallback() {
        use fw::{ClassicEngineTrack, ClassicTurn, ClassicWaitKind};
        use kernel::dma_fence::{Fence, RawDmaFence};

        let mut tr = ok!(ClassicEngineTrack::new());
        let slot1 = stamp_slot!(3);
        let (f1, _) = ok!(slot1.push(true));
        ok!(tr.note_compute_for_test(1, f1.clone(), false));

        // 8 waiters + an initbm drain holder, all blocked behind unsignaled f1.
        let mut gates: [Option<Fence>; 8] = [const { None }; 8];
        tr.hold_drain(ClassicTurn { queue: 10, prio: 1 }, Some(f1.clone()), 1_000);
        for (i, slot) in gates.iter_mut().enumerate() {
            let q = (i + 10) as u32;
            let g = ok!(tr.register_waiter(
                ClassicTurn { queue: q, prio: 1 },
                q,
                ClassicWaitKind::Compute { rt: false },
                None,
                1_000 + i as u64,
            ));
            checks!(!shim::fence_is_signaled(g.raw()));
            *slot = Some(g);
        }
        eqs!(tr.waiter_count_for_test() => 8);

        // Simulate reset / error / S2R / shutdown broadcast while f1 is still unsignaled.
        let mut total = 0usize;
        loop {
            let mut batch: [Option<Fence>; 4] = [const { None }; 4];
            let n = tr.drain_all_gates(&mut batch);
            for f in batch[..n].iter().flatten() {
                f.signal();
            }
            total += n;
            if n < batch.len() { break; }
        }
        eqs!(total => 8, tr.waiter_count_for_test() => 0);
        checks!(!tr.drain_holder(99, 2_000));
        for g in gates.iter().flatten() {
            checks!(shim::fence_is_signaled(g.raw()));
        }
        eqs!(slot1.retire_hardirq(1, 1) => 1);
    }

    #[test]
    fn test_classic_grace_expiry_when_idle() {
        use fw::{ClassicEngineTrack, ClassicTurn, ClassicWaitKind, CLASSIC_WAITER_GRACE_NS};
        use kernel::dma_fence::{Fence, RawDmaFence};

        let mut tr = ok!(ClassicEngineTrack::new());
        let slot1 = stamp_slot!(4);
        let (f1, _) = ok!(slot1.push(true));
        ok!(tr.note_compute_for_test(1, f1.clone(), false));

        let now = 10_000_000u64;
        let g2 = ok!(tr.register_waiter(
            ClassicTurn { queue: 2, prio: 1 },
            2,
            ClassicWaitKind::Compute { rt: false },
            Some(f1.clone()),
            now,
        ));
        let g3 = ok!(tr.register_waiter(
            ClassicTurn { queue: 3, prio: 1 },
            3,
            ClassicWaitKind::Compute { rt: false },
            Some(f1.clone()),
            now + 1_000,
        ));
        // While fence f1 is in flight, sleeping waiters exist but no grace timer is needed.
        checks!(tr.has_pending_waiters(), tr.next_grace_delay_ns(now + 2_000).is_none());

        // Hardware drains to in_flight == 0: Q2 wakes, Q3 sleeps behind Q2's grace window.
        eqs!(slot1.retire_hardirq(1, 1) => 1);
        let mut wakes: [Option<Fence>; 8] = [const { None }; 8];
        let t1 = now + 5_000;
        let (n, delay) = tr.take_next_wakes(t1, &mut wakes);
        eqs!(n => 1, delay => Some(CLASSIC_WAITER_GRACE_NS));
        let w2 = ok!(wakes[0].take());
        eqs!(w2.raw() => g2.raw());
        w2.signal();
        checks!(
            shim::fence_is_signaled(g2.raw()),
            !shim::fence_is_signaled(g3.raw()),
            tr.has_pending_waiters()
        );

        // Mid-grace: Q2 still live, Q3 stays asleep and timer predicate reports remaining grace.
        let half = t1 + CLASSIC_WAITER_GRACE_NS / 2;
        let (n, delay) = tr.take_next_wakes(half, &mut wakes);
        eqs!(n => 0, delay => Some(CLASSIC_WAITER_GRACE_NS - CLASSIC_WAITER_GRACE_NS / 2));
        checks!(!shim::fence_is_signaled(g3.raw()), tr.has_pending_waiters());

        // Once now >= Q2.since + CLASSIC_WAITER_GRACE_NS while in_flight == 0, Q3 wakes and
        // no sleeping waiters remain so the timer stops cleanly.
        let exp = t1 + CLASSIC_WAITER_GRACE_NS;
        let (n, delay) = tr.take_next_wakes(exp, &mut wakes);
        eqs!(n => 1, delay => None);
        let w3 = ok!(wakes[0].take());
        eqs!(w3.raw() => g3.raw());
        w3.signal();
        checks!(
            shim::fence_is_signaled(g3.raw()),
            !tr.has_pending_waiters(),
            tr.next_grace_delay_ns(exp).is_none()
        );
        let (own, n, delay) = tr.forget_waiter_batch(3, exp + 1_000, &mut wakes);
        checks!(own.is_none());
        eqs!(n => 0, delay => None, tr.waiter_count_for_test() => 0);

        // Same idle grace-expiry path for a woken initbm drain_for holder.
        let slot2 = stamp_slot!(5);
        let (f2, _) = ok!(slot2.push(false));
        ok!(tr.note_render_for_test(1, f2.clone(), false, false));
        let t2 = exp + 10_000;
        let initbm_turn = ClassicTurn { queue: 10, prio: 1 };
        tr.hold_drain(initbm_turn, Some(f2.clone()), t2);
        let g_initbm = ok!(tr.register_waiter(
            initbm_turn,
            10,
            ClassicWaitKind::Render { mesh: false, initbm: true },
            Some(f2.clone()),
            t2,
        ));
        let g4 = ok!(tr.register_waiter(
            ClassicTurn { queue: 11, prio: 1 },
            11,
            ClassicWaitKind::Compute { rt: false },
            None,
            t2 + 500,
        ));
        eqs!(slot2.retire_hardirq(1, 1) => 1);
        let t3 = t2 + 1_000;
        let (n, delay) = tr.take_next_wakes(t3, &mut wakes);
        eqs!(n => 1, delay => Some(CLASSIC_WAITER_GRACE_NS));
        let wi = ok!(wakes[0].take());
        eqs!(wi.raw() => g_initbm.raw());
        wi.signal();
        checks!(!shim::fence_is_signaled(g4.raw()), tr.has_pending_waiters());

        let (n, delay) = tr.take_next_wakes(t3 + CLASSIC_WAITER_GRACE_NS, &mut wakes);
        eqs!(n => 1, delay => None);
        let w4 = ok!(wakes[0].take());
        eqs!(w4.raw() => g4.raw());
        w4.signal();
        checks!(
            shim::fence_is_signaled(g4.raw()),
            !tr.has_pending_waiters(),
            !tr.drain_holder(99, t3 + CLASSIC_WAITER_GRACE_NS)
        );
    }

    #[test]
    fn test_classic_reblock_baton_pass() {
        use fw::{ClassicEngineTrack, ClassicTurn, ClassicWaitKind, CLASSIC_WAITER_GRACE_NS};
        use kernel::dma_fence::{Fence, RawDmaFence};

        let mut tr = ok!(ClassicEngineTrack::new());
        let mut wakes: [Option<Fence>; 8] = [const { None }; 8];

        // 1. ClassicSlot re-block: woken Q2 forgets and wakes Q3 immediately without grace wait.
        let slot1 = stamp_slot!(6);
        let (f1, _) = ok!(slot1.push(true));
        ok!(tr.note_compute_for_test(1, f1.clone(), false));
        let now = 20_000_000u64;
        let g2 = ok!(tr.register_waiter(
            ClassicTurn { queue: 2, prio: 1 },
            2,
            ClassicWaitKind::Render { mesh: false, initbm: false },
            Some(f1.clone()),
            now,
        ));
        let g3 = ok!(tr.register_waiter(
            ClassicTurn { queue: 3, prio: 1 },
            3,
            ClassicWaitKind::Compute { rt: false },
            Some(f1.clone()),
            now + 1_000,
        ));
        eqs!(slot1.retire_hardirq(1, 1) => 1);
        let (n, delay) = tr.take_next_wakes(now + 2_000, &mut wakes);
        eqs!(n => 1, delay => Some(CLASSIC_WAITER_GRACE_NS));
        let w2 = ok!(wakes[0].take());
        eqs!(w2.raw() => g2.raw());
        w2.signal();
        checks!(!shim::fence_is_signaled(g3.raw()));

        let (own, n, delay) = tr.forget_waiter_batch(2, now + 3_000, &mut wakes);
        checks!(own.is_none());
        eqs!(n => 1, delay => None);
        let w3 = ok!(wakes[0].take());
        eqs!(w3.raw() => g3.raw());
        w3.signal();
        checks!(shim::fence_is_signaled(g3.raw()), !tr.has_pending_waiters());
        let _ = tr.forget_waiter_batch(3, now + 4_000, &mut wakes);

        // 2. vm_pipe_blocker re-block: woken Q20 (VM 2, pipe_b) hits same-VM pipe limit and
        //    immediately passes the baton to sleeping Q21 (VM 2, pipe_a).
        let slot_a = stamp_slot!(7);
        let (f_other, _) = ok!(slot_a.push(true));
        ok!(tr.note_compute_for_test(1, f_other.clone(), false));
        let g20 = ok!(tr.register_waiter(
            ClassicTurn { queue: 20, prio: 1 },
            2,
            ClassicWaitKind::Compute { rt: false },
            Some(f_other.clone()),
            now + 10_000,
        ));
        let g21 = ok!(tr.register_waiter(
            ClassicTurn { queue: 21, prio: 1 },
            2,
            ClassicWaitKind::Compute { rt: false },
            Some(f_other.clone()),
            now + 11_000,
        ));
        eqs!(slot_a.retire_hardirq(1, 1) => 1);
        let (n, _) = tr.take_next_wakes(now + 12_000, &mut wakes);
        eqs!(n => 1);
        let w20 = ok!(wakes[0].take());
        eqs!(w20.raw() => g20.raw());
        w20.signal();
        checks!(!shim::fence_is_signaled(g21.raw()));

        let slot_pipe = stamp_slot!(8);
        let (f_pipe_a, _) = ok!(slot_pipe.push(true));
        let pipe_a = shim::fence_context_seqno(f_pipe_a.raw()).0;
        let pipe_b = pipe_a.wrapping_add(1);
        ok!(tr.note_compute_for_test(2, f_pipe_a.clone(), false));
        let local = ok!(tr.compute_local_blocker(2, pipe_b, false, 1));
        eqs!(ok!(local).raw() => f_pipe_a.raw());
        let (own, n, delay) = tr.forget_waiter_batch(20, now + 13_000, &mut wakes);
        checks!(own.is_none());
        eqs!(n => 1, delay => None);
        let w21 = ok!(wakes[0].take());
        eqs!(w21.raw() => g21.raw());
        w21.signal();
        checks!(shim::fence_is_signaled(g21.raw()), !tr.has_pending_waiters());
        eqs!(slot_pipe.retire_hardirq(1, 1) => 1);
        let _ = tr.forget_waiter_batch(21, now + 14_000, &mut wakes);

        // 3. rt_compute_blocker re-block: woken Q40 (VM 4, RT) hits same-VM non-RT compute
        //    and immediately passes the baton to sleeping Q41 (VM 4, non-RT).
        let slot_b = stamp_slot!(9);
        let (f_other2, _) = ok!(slot_b.push(true));
        ok!(tr.note_compute_for_test(1, f_other2.clone(), false));
        let g40 = ok!(tr.register_waiter(
            ClassicTurn { queue: 40, prio: 1 },
            4,
            ClassicWaitKind::Compute { rt: true },
            Some(f_other2.clone()),
            now + 20_000,
        ));
        let g41 = ok!(tr.register_waiter(
            ClassicTurn { queue: 41, prio: 1 },
            4,
            ClassicWaitKind::Compute { rt: false },
            Some(f_other2.clone()),
            now + 21_000,
        ));
        eqs!(slot_b.retire_hardirq(1, 1) => 1);
        let (n, _) = tr.take_next_wakes(now + 22_000, &mut wakes);
        eqs!(n => 1);
        let w40 = ok!(wakes[0].take());
        eqs!(w40.raw() => g40.raw());
        w40.signal();
        checks!(!shim::fence_is_signaled(g41.raw()));

        let slot_rt = stamp_slot!(10);
        let (f_non_rt, _) = ok!(slot_rt.push(true));
        ok!(tr.note_compute_for_test(4, f_non_rt.clone(), false));
        let local_rt = ok!(tr.compute_local_blocker(4, pipe_b, true, 1));
        eqs!(ok!(local_rt).raw() => f_non_rt.raw());
        let (own, n, delay) = tr.forget_waiter_batch(40, now + 23_000, &mut wakes);
        checks!(own.is_none());
        eqs!(n => 1, delay => None);
        let w41 = ok!(wakes[0].take());
        eqs!(w41.raw() => g41.raw());
        w41.signal();
        checks!(shim::fence_is_signaled(g41.raw()), !tr.has_pending_waiters());
        eqs!(slot_rt.retire_hardirq(1, 1) => 1);
    }

    #[test]
    fn test_classic_concurrent_non_mesh_render_batch_wake() {
        use fw::{ClassicEngineTrack, ClassicTurn, ClassicWaitKind, CLASSIC_WAITER_GRACE_NS};
        use kernel::dma_fence::{Fence, RawDmaFence};

        let mut tr = ok!(ClassicEngineTrack::new());
        let slot1 = stamp_slot!(11);
        let (f1, _) = ok!(slot1.push(true));
        ok!(tr.note_compute_for_test(1, f1.clone(), false));

        let now = 30_000_000u64;
        let g2 = ok!(tr.register_waiter(
            ClassicTurn { queue: 2, prio: 1 },
            2,
            ClassicWaitKind::Render { mesh: false, initbm: false },
            Some(f1.clone()),
            now,
        ));
        let g3 = ok!(tr.register_waiter(
            ClassicTurn { queue: 3, prio: 1 },
            3,
            ClassicWaitKind::Compute { rt: false },
            Some(f1.clone()),
            now + 1_000,
        ));
        let g4 = ok!(tr.register_waiter(
            ClassicTurn { queue: 4, prio: 1 },
            4,
            ClassicWaitKind::Render { mesh: false, initbm: false },
            Some(f1.clone()),
            now + 2_000,
        ));
        let g5 = ok!(tr.register_waiter(
            ClassicTurn { queue: 5, prio: 1 },
            5,
            ClassicWaitKind::Render { mesh: true, initbm: false },
            Some(f1.clone()),
            now + 3_000,
        ));
        let g6 = ok!(tr.register_waiter(
            ClassicTurn { queue: 6, prio: 1 },
            6,
            ClassicWaitKind::Render { mesh: false, initbm: false },
            Some(f1.clone()),
            now + 4_000,
        ));

        // Retiring f1 wakes all 3 compatible non-mesh renders in one shot while keeping
        // conflicting compute (Q3) and mesh render (Q5) asleep.
        eqs!(slot1.retire_hardirq(1, 1) => 1);
        let mut wakes: [Option<Fence>; 8] = [const { None }; 8];
        let t1 = now + 10_000;
        let (n, delay) = tr.take_next_wakes(t1, &mut wakes);
        eqs!(n => 3, delay => Some(CLASSIC_WAITER_GRACE_NS));
        eqs!(
            ok!(wakes[0].as_ref()).raw() => g2.raw(),
            ok!(wakes[1].as_ref()).raw() => g4.raw(),
            ok!(wakes[2].as_ref()).raw() => g6.raw()
        );
        for f in wakes[..n].iter_mut().filter_map(Option::take) {
            f.signal();
        }
        checks!(
            shim::fence_is_signaled(g2.raw()),
            shim::fence_is_signaled(g4.raw()),
            shim::fence_is_signaled(g6.raw()),
            !shim::fence_is_signaled(g3.raw()),
            !shim::fence_is_signaled(g5.raw()),
            tr.has_pending_waiters()
        );

        // Once the render grace expires, strictly ONE exclusive waiter (Q3) wakes; Q5 sleeps.
        let t2 = t1 + CLASSIC_WAITER_GRACE_NS;
        let (n, delay) = tr.take_next_wakes(t2, &mut wakes);
        eqs!(n => 1, delay => Some(CLASSIC_WAITER_GRACE_NS));
        let w3 = ok!(wakes[0].take());
        eqs!(w3.raw() => g3.raw());
        w3.signal();
        checks!(
            shim::fence_is_signaled(g3.raw()),
            !shim::fence_is_signaled(g5.raw()),
            tr.has_pending_waiters()
        );

        // Passing baton from Q3 wakes Q5 and clears all pending waiters.
        let (own, n, delay) = tr.forget_waiter_batch(3, t2 + 1_000, &mut wakes);
        checks!(own.is_none());
        eqs!(n => 1, delay => None);
        let w5 = ok!(wakes[0].take());
        eqs!(w5.raw() => g5.raw());
        w5.signal();
        checks!(shim::fence_is_signaled(g5.raw()), !tr.has_pending_waiters());
    }

    #[test] fn test_m5_install_never_waits_in_kick() {
        use queue::{consume_wait as wait, ConsumeWait as W};
        const B: u64 = 1_000_000;
        for (done, kick, elapsed, exp) in [
            (true, true, 0, W::Proceed), (true, false, 0, W::Proceed),
            (true, false, B, W::Proceed), (false, true, 0, W::KeepForWorker),
            (false, true, B, W::KeepForWorker), (false, true, u64::MAX, W::KeepForWorker),
            (false, false, 0, W::RetryLater), (false, false, B - 1, W::RetryLater),
            (false, false, B, W::TimedOut), (false, false, u64::MAX, W::TimedOut),
        ] { eqs!(wait(done, kick, elapsed, B) => exp); }
    }

    #[test] fn test_m5_install_retry_on_event_pass() {
        use core::sync::atomic::{AtomicU32, Ordering};
        use kernel::dma_fence::RawDmaFence;
        use kernel::time::{delay::fsleep, Delta};
        use queue::{install_slice_ns as slice, ADMISSION_SLICE_NS as S};
        eqs!(slice(0, 10 * S) => S, slice(10 * S - 3, 10 * S) => 3, slice(0, S / 2) => S / 2);
        /// # Safety
        /// `ctx` points to the test's `AtomicU32`, which outlives the backlog.
        unsafe extern "C" fn ran(ctx: *mut core::ffi::c_void) {
            // SAFETY: `ctx` is the test's counter, which outlives the backlog.
            unsafe { &*ctx.cast::<AtomicU32>() }.fetch_add(1, Ordering::AcqRel);
        }
        /// # Safety
        /// `ctx` points to the test's `shim::Progress`, which outlives the work item.
        unsafe extern "C" fn pass(ctx: *mut core::ffi::c_void) {
            // SAFETY: `ctx` is the test's progress object, which outlives the work item.
            unsafe { &*ctx.cast::<shim::Progress>() }.notify();
        }
        let (runs, p) = (AtomicU32::new(0), ok!(shim::Progress::new()));
        let b = ok!(shim::Backlog::new(ran, (&raw const runs).cast_mut().cast()));
        const LONG: u64 = 1_000_000_000_000;
        let wait_runs = |want: u32| {
            for _ in 0..1000 {
                if runs.load(Ordering::Acquire) >= want { break; }
                fsleep(Delta::from_millis(1));
            }
            eqs!(runs.load(Ordering::Acquire) => want);
        };
        let seen = p.observe(); p.notify(); checks!(matches!(p.wait(seen, LONG), Ok(None)));
        let seen = p.observe();
        let f = ok!(ok!(p.wait(seen, LONG)));
        checks!(b.arm(0, &f)); fsleep(Delta::from_millis(5));
        eqs!(runs.load(Ordering::Acquire) => 0);
        let g = p.wait(seen, LONG);
        checks!(!shim::fence_is_signaled(f.raw()), matches!(&g, Ok(Some(g)) if g.raw() == f.raw()));
        p.notify(); checks!(shim::fence_is_signaled(f.raw())); wait_runs(1);
        let pw = shim::work_alloc(pass, (&raw const p).cast_mut().cast());
        checks!(!pw.is_null()); if pw.is_null() { return; }
        let k = p.wait(p.observe(), LONG);
        checks!(matches!(k, Ok(Some(_))));
        if let Ok(Some(k)) = k {
            checks!(b.arm(0, &k), shim::work_queue(pw), shim::fence_wait(k.raw(), 1000).is_ok());
            wait_runs(2);
        }
        shim::work_disable(pw); shim::work_destroy(pw);
        let h = ok!(ok!(p.wait(p.observe(), 1_000_000)));
        checks!(shim::fence_wait(h.raw(), 1000).is_ok());
    }

    #[test] fn test_classic_lease_on_worker() {
        use fw::{classic_pair_pick as pick, classic_pair_ready as ready, pair_lease, PairLease::*};
        use vm::classic_ready_inline as inline;
        const U: u64 = 7;
        eqs!(ready(&[Owned(0)], U) => Some(0), ready(&[Owned(U)], U) => Some(0),
            ready(&[New], U) => None, ready(&[Owned(3)], U) => None,
            ready(&[Taken, New, Owned(3)], U) => None,
            ready(&[New, Owned(3), Owned(0)], U) => Some(2),
            pair_lease(None) => New, pair_lease(Some(0)) => Owned(0),
            pair_lease(Some(3)) => Owned(3), pick(&[New, Owned(3)], U) => Some((0, false)),
            pick(&[Owned(3), New], U) => Some((0, true)), pick(&[Taken, Taken], U) => None);
        checks!(inline(true, true, false), !inline(true, false, false),
            !inline(false, false, false));
    }

    #[test] fn test_classic_kick_during_preparation() {
        use core::sync::atomic::{AtomicBool, Ordering};
        use vm::{kick_lease, prepare_unlocked};
        let m = ok!(KBox::pin_init(kernel::new_mutex!(None::<u32>), GFP_KERNEL));
        let prep = AtomicBool::new(false);
        eqs!(kick_lease(&m, &prep, |s| s.is_some()) => Some(false));
        let (mut free, mut kick) = (false, Some(true));
        let r = prepare_unlocked(&m, &prep, |s| s.is_none(), |taken| {
            free = m.try_lock().is_some();
            kick = kick_lease(&m, &prep, |s| s.is_some());
            (Some(taken.map_or(1, |t| t + 1)), Ok(()))
        }, |s| if s.is_some() { Ok(()) } else { Err(ENODEV) });
        checks!(free, !prep.load(Ordering::Acquire));
        eqs!(kick => None, r => Ok(()), kick_lease(&m, &prep, |s| *s) => Some(Some(1)));
        let (mut done, mut marked) = (false, true);
        let r = prepare_unlocked(&m, &prep, |s| s.is_none(),
            |t| { done = true; (t, Ok(())) },
            |_| { marked = prep.load(Ordering::Acquire); Ok(()) });
        checks!(!done, !marked);
        eqs!(r => Ok(()));
        *m.lock() = None;
        let r = prepare_unlocked(
            &m, &prep, |s| s.is_none(), |_| (Some(5), Err(ENOMEM)), |_| Ok(()),
        );
        checks!(!prep.load(Ordering::Acquire));
        eqs!(r => Err(ENOMEM), *m.lock() => Some(5));
    }

    #[test] fn test_classic_recovery_scrub_on_worker() {
        use vm::{classic_ready_inline as inline, classic_recovery_scrub as pending};
        checks!(!pending(3, 3, 3), inline(true, true, pending(3, 3, 3)), pending(3, 3, 4),
            !inline(true, true, pending(3, 3, 4)), !inline(true, false, pending(3, 3, 4)),
            !pending(3, 4, 4), inline(true, true, pending(3, 4, 4)),
            !pending(4, 3, 4), pending(3, 4, 5));
    }

    #[test] fn test_sksm_slot_reuse_on_worker() {
        use queue::{consume_wait as w, sksm_item_consumed as c, ConsumeWait as W,
            SLOT_REUSE_LIMIT_NS as B};
        checks!(c(10, 6, 5), !c(10, 6, 8));
        eqs!(w(c(10, 6, 5), true, 0, B) => W::Proceed, w(c(10, 6, 5), false, B, B) => W::Proceed,
            w(c(10, 6, 8), true, 0, B) => W::KeepForWorker,
            w(c(10, 6, 8), true, 2 * B, B) => W::KeepForWorker,
            w(c(10, 6, 8), false, B - 1, B) => W::RetryLater,
            w(c(10, 6, 8), false, B, B) => W::TimedOut, B => 500_000_000);
    }

    #[test] fn test_kept_gate_error_is_not_the_commands() {
        use kernel::dma_fence::RawDmaFence;
        use queue::next_wait;
        let slot = stamp_slot!(6);
        let (pending, _) = ok!(slot.push(true));
        let failed_gate = ok!(shim::OutFence::new()).arm(&[core::ptr::null_mut()], Some(EIO));
        let failed_input = ok!(shim::OutFence::new()).arm(&[core::ptr::null_mut()], Some(EIO));
        checks!(shim::fence_is_signaled(failed_gate.raw()));
        let (mut gate, mut waits, mut failed) = (Some(pending.clone()), KVec::new(), false);
        eqs!(next_wait(&mut gate, &mut waits, &mut failed).map(|f| f.raw()) => Some(pending.raw()));
        checks!(!failed);
        gate = Some(failed_gate);
        checks!(next_wait(&mut gate, &mut waits, &mut failed).is_none(), gate.is_none(), !failed,
            waits.push(failed_input, GFP_KERNEL).is_ok(),
            next_wait(&mut gate, &mut waits, &mut failed).is_none(), waits.is_empty(), failed);
        slot.abort_all(ECANCELED);
    }

    #[test] fn test_kept_kicks_unbounded() {
        let mut f: crate::queue::Fifo<u32> = crate::queue::Fifo::new();
        let push = |f: &mut crate::queue::Fifo<u32>, v| {
            ok!(f.reserve()); checks!(f.push_back(v).is_ok());
        };
        checks!(f.is_empty(), f.pop_front().is_none());
        for i in 0..1000u32 { push(&mut f, i); }
        for i in 0..500u32 { eqs!(f.pop_front() => Some(i)); }
        f.put_back(499); eqs!(f.first().copied() => Some(499));
        if let Some(v) = f.first_mut() { *v = 498; }
        eqs!(f.pop_front() => Some(498));
        for i in 1000..1600u32 { push(&mut f, i); }
        for i in 500..1600u32 { eqs!(f.pop_front() => Some(i)); }
        checks!(f.is_empty()); ok!(f.reserve()); checks!(f.push_front(7).is_ok()); push(&mut f, 8);
        let mut all = [0u32; 2];
        for (slot, v) in all.iter_mut().zip(f.take_all()) { *slot = v; }
        eqs!(all => [7, 8]); checks!(f.is_empty());
    }

    #[test] fn test_requeue_after_drain_keeps_kick() {
        use crate::queue::Fifo;
        let mut f: Fifo<u32> = Fifo::new();
        let push = |f: &mut Fifo<u32>, v| { ok!(f.reserve()); checks!(f.push_back(v).is_ok()); };
        let pop = |f: &mut Fifo<u32>, v| { ok!(f.reserve()); eqs!(f.pop_front() => Some(v)); };
        let mut next = 0u32;
        for _ in 0..8 { push(&mut f, next); next += 1; }
        for i in 0..200u32 { pop(&mut f, i); push(&mut f, next); next += 1; }
        for i in 200..207u32 { pop(&mut f, i); }
        pop(&mut f, 207); checks!(f.is_empty());
        f.put_back(207); checks!(!f.is_empty()); eqs!(f.first().copied() => Some(207));
        push(&mut f, 208); pop(&mut f, 207); pop(&mut f, 208); checks!(f.is_empty());
        f.trim(); checks!(f.is_empty(), f.pop_front().is_none());
        push(&mut f, 209); pop(&mut f, 209); f.put_back(209);
        eqs!(f.first().copied() => Some(209), f.pop_front() => Some(209));
        checks!(f.is_empty());
        push(&mut f, 210); f.trim(); eqs!(f.pop_front() => Some(210));
    }

    fn c4_fence_err(f: &kernel::dma_fence::Fence) -> i32 {
        use kernel::dma_fence::RawDmaFence;
        // SAFETY: `f` holds a live reference to the `dma_fence`.
        unsafe { (*f.raw()).error }
    }
    fn c4_slot_push(
        slot: &fence::StampSlot, comp: bool, times: fence::FwTimes,
    ) -> Option<(kernel::dma_fence::Fence, u64)> {
        Value::value(slot.push_full(&mut Value::value(slot.prepare(comp))?, None, times))
    }
    fn c4_fw_src(qid: u32, ts: u64, vm: u32) -> fence::FwSource {
        fence::FwSource { qid, ts, render: false, vm, gen: 0, has_host_ts: false }
    }
    macro_rules! c4_usage_slot {
        () => {{
            let u = ok!(kernel::sync::Arc::new(fence::EngineTime::new(), GFP_KERNEL));
            let s = ok!(kernel::sync::Arc::pin_init(
                fence::StampSlot::new(3, core::ptr::null_mut()), GFP_KERNEL));
            s.set_usage(u.clone());
            (u, s)
        }};
    }
    #[test]
    fn test_kept_producer_is_waited_for_in_firmware() {
        use kernel::dma_fence::RawDmaFence;
        use queue::{next_wait, publication_waits as pub_w, settle_inputs as settle, FwWaits};
        use shim::fence_is_signaled as is_sig;
        const VM: u32 = 3;
        let slot = stamp_slot!(6);
        let ((child, _), kept) = (ok!(slot.push(true)), ok!(shim::OutFence::new()).defer());
        fence::export_source(&child, c4_fw_src(6, 0x41, VM));
        shim::out_keep(&kept, VM, 0x1000, 1);
        let (mut fw, mut waits) = (FwWaits::new(), KVec::new());
        checks!(shim::out_published(&kept, VM + 1).is_none(), !fw.adopt(&kept, VM, false),
            ok!(pub_w(&kept, VM, false, &mut waits)));
        let published = ok!(waits.as_slice().first()).clone();
        let (mut inputs, mut failed, mut before) = (KVec::new(), false, KVec::new());
        ok!(inputs.push(kept.clone(), GFP_KERNEL));
        ok!(settle(&mut inputs, &mut before, &mut failed, true, false, &mut fw, VM, 0));
        checks!(!is_sig(published.raw()), !fw.untaken());
        eqs!((before.len(), inputs.len()) => (1, 1));
        shim::out_resolve(&kept, &[child.raw()], None);
        checks!(is_sig(published.raw()), shim::out_published(&kept, VM).is_none());
        let (mut after, mut fw2, mut host) = (KVec::new(), FwWaits::new(), KVec::new());
        ok!(settle(&mut inputs, &mut after, &mut failed, true, false, &mut fw, VM, 0));
        checks!(after.is_empty(), fw.untaken(), !failed);
        ok!(settle(&mut inputs, &mut host, &mut failed, false, false, &mut fw2, VM, 0));
        eqs!((host.len(), inputs.len()) => (1, 0));
        let (dropped, mut waits) = (ok!(shim::OutFence::new()).defer(), KVec::new());
        shim::out_keep(&dropped, VM, 0x1000, 2);
        checks!(ok!(pub_w(&dropped, VM, false, &mut waits)));
        shim::out_resolve(&dropped, &[], Some(ECANCELED));
        let mut gate = None;
        checks!(next_wait(&mut gate, &mut waits, &mut failed).is_none(), failed);
        slot.abort_all(ECANCELED);
    }
    #[test]
    fn test_sksm_wn_claim_on_worker() {
        use queue::{consume_wait as w, wn_wait_on as on, ConsumeWait as W, WnWaitOn as O};
        const B: u64 = 2_000_000_000;
        eqs!(on(Some(false)) => O::Holder, on(Some(true)) => O::NextPass, on(None) => O::NextPass,
            w(false, true, 0, B) => W::KeepForWorker, w(false, true, B, B) => W::KeepForWorker,
            w(false, false, B - 1, B) => W::RetryLater, w(false, false, B, B) => W::TimedOut);
    }
    #[test]
    fn test_sksm_ring_room_on_worker() {
        use queue::{
            consume_wait as w, install_slice_ns as sl, ConsumeWait as W, RING_ROOM_LIMIT_NS as B,
        };
        eqs!(B => 40 * 250_000, w(false, true, 0, B) => W::KeepForWorker,
            w(false, false, B - 1, B) => W::RetryLater, w(false, false, B, B) => W::TimedOut,
            sl(0, B) => B, sl(B - 1_000, B) => 1_000);
    }
    #[test]
    fn test_m5_pool_growth_on_worker() {
        use queue::{
            consume_wait as w, pool_wait as pw, ConsumeWait as W, PoolWait as P,
            POOL_DRAIN_LIMIT_NS as B,
        };
        eqs!(pw(true, Some(1u32)) => P::KeepForWorker, pw(true, None::<u32>) => P::KeepForWorker,
            pw(false, Some(1u32)) => P::Retire(1), pw(false, None::<u32>) => P::Grow,
            B => 10_000 * 50_000, w(false, false, B - 1, B) => W::RetryLater,
            w(false, false, B, B) => W::TimedOut);
    }
    #[test]
    fn test_m5_killed_in_fence_on_worker() {
        use queue::{fw_settle as s, FwSettle as F};
        eqs!(s(true, 3, 3) => F::Drop, s(true, 2, 3) => F::Drop,
            s(false, 3, 3) => F::Firmware, s(false, 2, 3) => F::Host);
    }
    #[test]
    fn test_ts_barrier_on_worker() {
        use kernel::dma_fence::RawDmaFence;
        use queue::first_unsignalled as first;
        let slot = stamp_slot!(6);
        let (pending, _) = ok!(slot.push(true));
        let done = ok!(shim::OutFence::new()).arm(&[core::ptr::null_mut()], None);
        let fences = [None, Some(done.clone()), Some(pending.clone())];
        eqs!(first(&fences).map(|f| f.raw()) => Some(pending.raw()));
        checks!(shim::fence_is_signaled(done.raw()), first(&[None, Some(done)]).is_none(),
            first(&[]).is_none());
        slot.abort_all(ECANCELED); checks!(first(&fences).is_none());
    }
    #[test]
    fn test_m5_mesh_storage_on_worker() {
        use queue::prepare_on_worker as k;
        checks!(k(false, true), !k(false, false), !k(true, true), !k(true, false));
    }
    #[test]
    fn test_classic_kick_never_maps() {
        use vm::classic_ready_inline as i;
        checks!(i(true, true, false), !i(true, false, false),
            !i(false, false, false), !i(false, true, false));
    }
    #[test]
    fn test_classic_uma_seed_in_place() {
        use vm::classic_uma_seed_qword as q;
        const GVA: u64 = 0x70_0400_0000;
        eqs!(q(false, 0, GVA) => GVA, q(false, 1, GVA) => GVA + 0x1000,
            q(false, 8191, GVA) => GVA + 8191 * 0x1000, q(false, 8192, GVA) => 0,
            q(false, 0x20000 / 8 - 1, GVA) => 0, q(true, 0, GVA) => (1u64 << 61) | GVA,
            q(true, 1, GVA) => 0, q(true, 8, GVA) => (1u64 << 61) | (GVA + 0x20_0000),
            q(true, 15 * 8, GVA) => (1u64 << 61) | (GVA + 15 * 0x20_0000),
            q(true, 16 * 8, GVA) => 0);
    }
    #[test]
    fn test_sksm_target_growth_on_worker() {
        use queue::prepare_on_worker as k;
        checks!(!k(true, true), !k(true, false), k(false, true), !k(false, false));
    }
    #[test]
    fn test_classic_compute_pool_on_worker() {
        use queue::prepare_on_worker as k;
        checks!(k(false, true), !k(false, false), !k(true, true));
    }
    #[test]
    fn test_fw_alloc_zeroed() {
        let p = core::ptr::null_mut();
        let cases = [(chip::PAGE_SIZE, false), (0xc000, false), (0xc000, true), (0x1c000, true)];
        for (sz, wc) in cases {
            for _ in 0..2 {
                let (cpu, pg, h) = ok!(if wc {
                    shim::fw_alloc_wc(p, sz)
                } else {
                    shim::fw_alloc(p, sz)
                });
                // SAFETY: `fw_alloc` maps `sz` bytes at `cpu` until `fw_free(h)`.
                let bytes = unsafe { core::slice::from_raw_parts_mut(cpu, sz) };
                let nz = bytes.iter().filter(|&&b| b != 0).count();
                bytes.fill(0xa5); shim::fw_free(h);
                eqs!(pg.len() => sz.div_ceil(chip::PAGE_SIZE), nz => 0);
            }
        }
    }
    #[test]
    fn test_sksm_pool_scrub_after_restore() {
        let mut p = queue::BulkScrub::default();
        p.mapped(); checks!(!p.usable()); p.fresh(); checks!(p.usable());
        p.mapped(); checks!(!p.usable(), !queue::BulkScrub::default().usable());
    }
    #[test]
    fn test_sksm_render_bulk_scrub_after_restore() {
        let mut b = queue::BulkScrub::default();
        b.mapped(); checks!(!b.usable()); b.fresh(); checks!(b.usable());
        b.mapped(); checks!(!b.usable());
    }
    #[test]
    fn test_sksm_dirty_pools_never_handed_out() {
        let mut b = queue::BulkScrub::default();
        b.mapped(); checks!(!b.usable(), b.pending());
        let g1 = ok!(b.begin()); checks!(!b.usable(), !b.pending(), b.begin().is_none());
        b.finish(g1, true); checks!(b.usable()); b.mapped(); checks!(!b.usable());
        let g2 = ok!(b.begin()); b.dropped(); b.fresh(); checks!(b.usable());
        b.mapped(); b.finish(g2, true); checks!(!b.usable(), b.pending());
        let g3 = ok!(b.begin()); b.finish(g3, false);
        checks!(!b.usable(), !b.pending(), !queue::BulkScrub::default().usable());
    }
    #[test]
    fn test_sksm_render_dirty_bulks_never_handed_out() {
        eqs!(fw::render_checkout_slot(0, 0b10, 0b11) => Some(1),
            fw::render_checkout_slot(0b10, 0b10, 0b11) => Some(0),
            fw::render_checkout_slot(0b11, 0, 0) => Some(2));
        let mut b = queue::BulkScrub::default();
        b.mapped(); let g = ok!(b.begin()); checks!(!b.usable());
        b.finish(g, true); checks!(b.usable()); b.mapped(); checks!(!b.usable());
    }
    #[test]
    fn test_g17p_render_power_on_worker() {
        use queue::{g17p_render_power_waits as w, prepare_on_worker as k};
        checks!(w(None, 2, false), w(Some(1), 2, false), k(!w(None, 2, false), true),
            !k(!w(None, 2, false), false), !w(Some(2), 2, false), !k(!w(Some(2), 2, false), true),
            w(Some(2), 2, true), k(!w(Some(2), 2, true), true));
    }
    #[test]
    fn test_g17p_tvb_growth_on_worker() {
        use queue::{prepare_on_worker as k, tvb_step as st, TvbStep as T};
        eqs!(st(64, 64, true, false, true) => T::Hold, st(80, 64, false, false, true) => T::Hold,
            st(48, 64, true, true, false) => T::Grow { idle: true },
            st(48, 64, false, true, true) => T::Hold, st(48, 64, false, false, false) => T::Defer,
            st(48, 64, false, false, true) => T::Grow { idle: false });
        for s in [T::Hold, T::Defer, T::Grow { idle: true }] {
            let g = matches!(s, T::Grow { .. }); eqs!(k(!g, true) => g); checks!(!k(!g, false));
        }
    }
    #[test]
    fn test_g17p_tvb_auto_growth() {
        use queue::{g17p_tvb_auto_target as t, tvb_auto_step as s, TvbStep as T};
        eqs!(t(0, 48) => None, t(96, 48) => None, t(97, 48) => Some(73), t(192, 48) => Some(144),
            t(576, 144) => Some(432), t(2000, 432) => Some(cmd::G17P_PB_NORMAL_BLOCKS),
            t(4000, cmd::G17P_PB_NORMAL_BLOCKS) => None,
            s(48, 144, true, false, true) => T::Grow { idle: true },
            s(48, 144, false, false, true) => T::Grow { idle: false },
            s(48, 144, true, true, true) => T::Hold, s(48, 144, true, false, false) => T::Defer,
            s(144, 144, true, false, true) => T::Hold);
    }
    #[test]
    fn test_mesh_admission_on_worker() {
        use fw::{mesh_behind as mb, MeshAdmission::Behind};
        let (job, other) = (ok!(admission::Job::new()), ok!(admission::Job::new()));
        let ticket = admission::Ticket::new(job.clone());
        checks!(job.fence().is_none(), matches!(mb(job.fence(), true), Some(Behind(None))),
            mb(job.fence(), false).is_none());
        ticket.commit(&shim::fence_stub()); drop(admission::Ticket::new(other.clone()));
        checks!(matches!(mb(job.fence(), true), Some(Behind(Some(_)))),
            matches!(mb(job.fence(), false), Some(Behind(Some(_)))),
            job.wait_committed(0).is_ok(), job.ended(), other.ended(),
            other.wait_committed(0).is_ok());
    }
    #[test]
    fn test_classic_pass_slot_on_worker() {
        use vm::classic_slot_gate as gate;
        checks!(matches!(gate(Some(shim::fence_stub()), true), Some(Some(_))),
            matches!(gate(Some(shim::fence_stub()), false), Some(Some(_))),
            matches!(gate(None, true), Some(None)), gate(None, false).is_none());
    }
    #[test]
    fn test_kick_gate_never_waits_in_a_kick() {
        use fw::{kick_gate_step as s, KickGateStep as K};
        eqs!(s(false, true) => K::Enter, s(false, false) => K::Enter,
            s(true, true) => K::Keep, s(true, false) => K::Wait);
    }
    #[test]
    fn test_classic_ring_room_on_worker() {
        use fw::SubmitRing::Classic;
        use queue::{
            classic_room_rings as r, consume_wait as w, ConsumeWait as W, RING_ROOM_LIMIT_NS as B,
        };
        checks!(r(true) == (Classic(2), None), r(false) == (Classic(1), Some(Classic(0))));
        eqs!(w(false, true, 0, B) => W::KeepForWorker,
            w(false, false, B - 1, B) => W::RetryLater, w(false, false, B, B) => W::TimedOut);
    }
    #[test]
    fn test_mem_chunk_fallback() {
        use shim::{chunk_order as ord, fill_chunks as fill};
        eqs!(ord(1, 6) => 0, ord(64, 6) => 6, ord(63, 6) => 5, ord(100, 0) => 0);
        let run = |pages: usize, max_ok: u32| {
            let (mut seen, mut n) = ([0u32; 16], 0usize);
            let res = fill(pages, 6, |o| {
                if let Some(s) = seen.get_mut(n) { *s = o; }
                n += 1; if o > max_ok { Err(ENOMEM) } else { Ok(()) }
            });
            (res, seen, n)
        };
        let (((c1, s1, _), (c2, s2, n2)), mut tries) = ((run(100, u32::MAX), run(20, 2)), 0u32);
        let failed = fill(64, 6, |_| { tries += 1; Err(EINVAL) });
        eqs!(c1 => Ok(3), &s1[..3] => &[6, 5, 2][..], c2 => Ok(5), n2 => 7,
            &s2[..7] => &[4, 3, 2, 2, 2, 2, 2][..], fill(3, 6, |_| Err(ENOMEM)) => Err(ENOMEM),
            failed => Err(EINVAL), tries => 1);
    }
    #[test]
    fn test_mem_chunk_no_direct_reclaim() {
        for acc in [false, true] {
            for o in 0..=shim::MEM_CHUNK_MAX_ORDER {
                eqs!(shim::mem_chunk_gfp(o, acc) => [o == 0, true, true, acc, o != 0]);
            }
        }
    }
    #[test]
    fn test_mem_alloc_chunks_zeroed() {
        let opts = shim::MemOpts { map: shim::MemMap::WriteBack, max_order: 6, account: true };
        let (live, sz) = (shim::mem_live(), 70 * chip::PAGE_SIZE);
        for _ in 0..2 {
            let (cpu, pg, h) = ok!(shim::mem_alloc(core::ptr::null_mut(), sz, opts));
            eqs!(shim::mem_live() => live + 1);
            // SAFETY: `mem_alloc` maps `sz` bytes at `cpu` until `fw_free(h)`.
            let bytes = unsafe { core::slice::from_raw_parts_mut(cpu, sz) };
            let nz = bytes.iter().filter(|&&b| b != 0).count();
            bytes.fill(0x5a); shim::fw_free(h);
            eqs!(pg.len() => 70, nz => 0, shim::mem_live() => live);
        }
    }
    #[test]
    fn test_pinned_pages_free_order() {
        use core::cell::Cell;
        struct Bulk<'a>(&'a Cell<u32>, &'a Cell<u32>);
        impl Drop for Bulk<'_> {
            fn drop(&mut self) { self.1.set(self.0.get()); self.0.set(self.0.get() + 1); }
        }
        let (step, unmapped, freed) = (Cell::new(1u32), Cell::new(0u32), Cell::new(0u32));
        queue::release_after_unmap(
            || { unmapped.set(step.get()); step.set(step.get() + 1); }, Bulk(&step, &freed));
        let live = shim::mem_live();
        let mem = ok!(kernel::sync::Arc::new(
            ok!(shim::PinnedPages::new(core::ptr::null_mut(), 4 * chip::PAGE_SIZE)), GFP_KERNEL));
        eqs!((unmapped.get(), freed.get()) => (1, 2), shim::mem_live() => live + 1);
        let job = mem.clone();
        queue::release_after_unmap(|| (), mem); eqs!(shim::mem_live() => live + 1);
        drop(job); eqs!(shim::mem_live() => live);
    }
    #[test]
    fn test_pinned_pages_zeroed() {
        let pg = chip::PAGE_SIZE;
        for _ in 0..2 {
            let mem = ok!(shim::PinnedPages::new_mapped(core::ptr::null_mut(), 5 * pg));
            let cpu = ok!(mem.cpu());
            // SAFETY: `new_mapped` maps all `5 * pg` bytes at `cpu` while `mem` lives.
            let at = |i: usize| unsafe { core::ptr::read_volatile(cpu.add(i)) };
            eqs!((0..5 * pg).filter(|&i| at(i) != 0).count() => 0);
            checks!(mem.write(pg - 2, &[0xa5; 4]).is_ok());
            eqs!([at(pg - 2), at(pg - 1), at(pg), at(pg + 1)] => [0xa5; 4]);
            checks!(mem.zero(pg - 1, 2).is_ok());
            eqs!([at(pg - 2), at(pg - 1), at(pg), at(pg + 1)] => [0xa5, 0, 0, 0xa5],
                mem.size() => 5 * pg, ok!(mem.range(pg, 2 * pg)).len() => 2);
            checks!(mem.write(5 * pg - 1, &[1, 2]).is_err(), mem.range(1, pg).is_err(),
                mem.range(4 * pg, 2 * pg).is_err(), mem.write(0, &[0x5a; 64]).is_ok());
        }
    }
    #[test]
    fn test_classic_uma_seed_pinned() {
        use vm::{classic_uma_seed_qword as q, COMPUTE_LIST_BYTES as LB, COMPUTE_STATE_BYTES as SB};
        const GVA: u64 = 0x70_0400_0000;
        let state = ok!(shim::PinnedPages::new_mapped(core::ptr::null_mut(), SB));
        let list = ok!(shim::PinnedPages::new_mapped(core::ptr::null_mut(), LB));
        checks!(vm::Vm::seed_uma_tables(&state, &list, GVA).is_ok());
        let (sp, lp) = (ok!(state.cpu()), ok!(list.cpu()));
        // SAFETY: both objects are mapped whole at `sp` and `lp` while they live.
        let qw = |p: *mut u8, i: usize| unsafe {
            core::ptr::read_volatile(p.add(i * 8).cast::<u64>())
        };
        for i in [0, 1, 8191, 8192, SB / 8 - 1] { eqs!(qw(sp, i) => q(false, i, GVA)); }
        for i in [0, 1, 8, 15 * 8, 16 * 8, LB / 8 - 1] { eqs!(qw(lp, i) => q(true, i, GVA)); }
    }
    #[test]
    fn test_wn_words_per_context() {
        let mut table = vm::WnTable::new();
        let contexts = [queue::WnWords::new(), queue::WnWords::new()];
        let (mut newest, mut held) = ([[0u32; 64]; 2], [usize::MAX; 4]);
        for i in 0..(64 * 6 + 5) {
            let c = usize::from(i % 3 == 2);
            let (idx, word) = ok!(ok!(contexts.get(c)).claim_with(|next| table.claim(next)));
            let last = ok!(newest.get_mut(c).and_then(|n| n.get_mut(idx)));
            eqs!(idx => (word & 63) as usize);
            checks!(idx < vm::SKSM_WN_COUNT, word >= 0x40, !held.contains(&idx), word > *last);
            *last = word;
            let [oldest, a, b, d] = held; table.release(oldest); held = [a, b, d, idx];
        }
        checks!(ok!(newest.first()).iter().any(|&w| w >= 0x100));
    }
    #[test]
    fn test_build_outside_queue_lock() {
        use queue::{build_unlocked as bu, Built};
        let m = ok!(KBox::pin_init(kernel::new_mutex!(None::<u32>), GFP_KERNEL));
        let (mut free, mut built) = (false, false);
        let r1 = bu(&m, |s| s.is_none().then_some(7u32),
            |w| { free = m.try_lock().is_some(); Ok(w * 2) },
            |s, t| if s.is_none() { *s = Some(t); None } else { Some(t) });
        checks!(free); eqs!(r1 => Ok(Built::Installed), *m.lock() => Some(14));
        let r2 = bu(&m, |s| s.is_none().then_some(1u32),
            |w| { built = true; Ok(w) }, |_, t| Some(t));
        checks!(!built); eqs!(r2 => Ok(Built::Nothing));
        *m.lock() = None;
        let r3 = bu(&m, |s| s.is_none().then_some(3u32),
            |w| { *m.lock() = Some(1); Ok(w) }, |s, t| if s.is_none() { None } else { Some(t) });
        eqs!(r3 => Ok(Built::Returned(3)), *m.lock() => Some(1));
        *m.lock() = None;
        eqs!(bu(&m, |_| Some(0u32), |_| Err::<u32, _>(ENOMEM), |_, t| Some(t)) => Err(ENOMEM),
            *m.lock() => None);
    }
    #[test]
    fn test_classic_pair_zeroed_before_lease() {
        use fw::{classic_pair_pick as p, PairLease::*};
        let (a, b) = (11u64, 22u64);
        eqs!(p(&[Owned(a)], b) => Some((0, true)), p(&[Taken], b) => None,
            p(&[Owned(0)], b) => Some((0, false)),
            p(&[Owned(a), New, Owned(0)], b) => Some((2, false)),
            p(&[Owned(a), Owned(b)], b) => Some((1, false)), p(&[Owned(a)], a) => Some((0, false)),
            p(&[Taken, New, Owned(a)], b) => Some((1, false)),
            p(&[Taken, Owned(a), New], b) => Some((1, true)));
        let mixes: [&[fw::PairLease]; 4] = [&[Owned(a), Taken], &[Taken, Owned(a), Owned(33)],
            &[Owned(a), New], &[Owned(33), Owned(a), Taken, New]];
        for m in mixes {
            if let Some((i, zero)) = p(m, b) {
                let s = *ok!(m.get(i));
                checks!(!matches!(s, Owned(o) if o != 0 && o != b) || zero, s != Taken);
            }
        }
    }
    #[test]
    fn test_classic_pair_map_cost() {
        let (p, pages) = (core::ptr::null_mut(), vm::CLASSIC_RENDER_POOL_BYTES / 16384);
        let (mut pt, mut list) = (ok!(uat::PgTable::new(p)), KVVec::<u64>::new());
        ok!(list.reserve(pages, GFP_KERNEL));
        for i in 0..pages { ok!(list.push(0x8_0000_0000 + (i as u64) * 16384, GFP_KERNEL)); }
        let (va, t0) = (0x70_1000_0000u64, shim::timer_ns());
        let r = pt.map_fw_pages(va, &list, uat::PTE_GPU_SHARED_RW);
        let ns = shim::timer_ns().saturating_sub(t0); checks!(r.is_ok());
        pr_info!("aurora: KUnit: mapping a Classic render pair ({} pages, {} MiB) took {} us\n",
            pages, vm::CLASSIC_RENDER_POOL_BYTES >> 20, ns / 1000);
        let last = va + ((pages - 1) as u64) * 16384;
        eqs!(pt.lookup(va) & uat::PTE_ADDR_MASK => 0x8_0000_0000,
            pt.lookup(last) & uat::PTE_ADDR_MASK => 0x8_0000_0000 + ((pages - 1) as u64) * 16384,
            pt.unmap_range(va, (pages as u64) * 16384) => pages as u64);
        uat::PgTable::free_pt_pages(p, pt.take_freed_pt());
    }
    #[test]
    fn test_memcg_charging() {
        let (cg, before) = (shim::MemCgroup::current(), shim::memcg_active());
        let (inside, nested) = cg.charging(|| {
            let n = shim::MemCgroup::current(); (shim::memcg_active(), n.as_ptr())
        });
        eqs!(inside => cg.as_ptr(), nested => cg.as_ptr(), shim::memcg_active() => before);
        let r = gem::FileMem::new().charging(|| cg.charging(shim::memcg_active) == cg.as_ptr());
        checks!(r); eqs!(shim::memcg_active() => before);
    }
    #[test]
    fn test_claims_at_kick() {
        use queue::{classic_render_claim_at_kick as pair, sibling_claim_at_kick as sib};
        checks!(pair(false, false), !pair(false, true), !pair(true, false), !pair(true, true),
            sib(true, 2, 1, false), !sib(true, 2, 1, true), !sib(true, 2, 2, false),
            !sib(false, 2, 1, false), !sib(true, 1, 1, false));
        let quota = ok!(file::FileQuota::new(ok!(chip::lookup_by_id(0x8132))));
        let mut held: KVec<file::QuotaClaim> = KVec::new();
        while let Ok(c) = quota.claim(file::QuotaKind::ClassicRenderPair) {
            ok!(held.push(c, GFP_KERNEL));
        }
        eqs!(quota.claim(file::QuotaKind::ClassicRenderPair).err() => Some(ENOSPC));
    }
    #[test]
    fn test_m5_compute_fanout() {
        use queue::pick_compute_channel as p;
        let mut c = ring::DecodedCmd::zeroed();
        let (two, three) = ([(2, 1), (1, 2)], [(2, 1), (1, 2), (0, 0)]);
        eqs!(c.compute.compute_flags => 0, p(&c, false, true, &two[..1], true, true) => None,
            p(&c, false, true, &two, false, true) => Some(1),
            p(&c, false, true, &two, true, true) => None,
            p(&c, false, true, &three, false, false) => Some(2),
            p(&c, false, true, &two, true, false) => Some(1),
            p(&c, true, true, &two, true, true) => Some(0),
            p(&c, false, false, &two, true, true) => Some(0));
        c.compute.prior_compute = 1;
        eqs!(p(&c, false, true, &two, true, true) => Some(0));
    }
    #[test]
    fn test_compute_sibling_from_worker() {
        use queue::{sibling_bind as sb, SiblingBind as S};
        eqs!(sb(true, false) => S::ClaimAndKeep, sb(true, true) => S::ClaimAndKeep,
            sb(false, true) => S::Bind, sb(false, false) => S::NoSibling);
        checks!(queue::sibling_claim_at_kick(true, 2, 1, false),
            !queue::sibling_claim_at_kick(true, 2, 1, true));
    }
    #[test]
    fn test_render_sibling_from_worker() {
        use queue::{render_sibling_claim_at_kick as ak, sibling_bind as sb, SiblingBind as S};
        eqs!(sb(true, false) => S::ClaimAndKeep, sb(false, true) => S::Bind,
            sb(false, false) => S::NoSibling);
        checks!(ak(true, 2, true, false, false), !ak(true, 2, true, false, true),
            !ak(true, 2, true, true, false), !ak(true, 2, false, false, false),
            !ak(false, 2, true, false, false), !ak(true, 1, true, false, false));
    }
    #[test]
    fn test_render_pairs_per_board() {
        use queue::render_depth as rd;
        let pro = ok!(chip::select_t6050(0x0b03_1100, 0x0011_020a));
        let max = ok!(chip::select_t6050(0x0b04_1100, 0x0011_040a));
        eqs!(pro.render_pairs() => 1, max.render_pairs() => 2,
            ok!(chip::lookup_by_id(0x8122)).render_pairs() => 1,
            ok!(chip::lookup_by_id(0x6030)).render_pairs() => 1,
            rd(true, pro.render_pairs()) => 64, rd(true, 1) => queue::sksm_render_slots(true),
            rd(true, max.render_pairs()) => 32, rd(false, 1) => 32);
        checks!(ring::RenderLimits::of(pro).attachments, ring::RenderLimits::of(max).attachments);
    }
    #[test]
    fn test_compute_ti_spill_launch_profile() {
        for (id, spill) in [(0x8122, true), (0x6030, true), (0x8132, false), (0x8140, false)] {
            let p = abi::select_profile(ok!(chip::lookup_by_id(id)), core::ptr::null_mut());
            eqs!(p.compute_ti_spill_launch => spill);
        }
        checks!(!abi::PROFILE_HAL300_27_0.compute_ti_spill_launch,
            !abi::PROFILE_HAL300_27_2.compute_ti_spill_launch,
            !abi::PROFILE_HAL300_27_3.compute_ti_spill_launch);
    }
    #[test]
    fn test_classic_fragment_attachments() {
        for (id, classic) in [(0x8122, true), (0x8132, true), (0x6030, true), (0x8140, false)] {
            eqs!(ring::RenderLimits::of(ok!(chip::lookup_by_id(id))).attachments => classic);
        }
        let ranges = [(0x10_d700_0040u64, 0x10_d700_0040 + 0x7e_9000),
            (0x10_d500_0000, 0x10_d500_0000 + 0x80), (0x10_d600_0000, 0x10_d600_0000 + 0x1f_a400)];
        for (g15, fin) in [(false, 0x288usize), (true, 0x280)] {
            let mut q = [0u8; 0x380];
            cmd::encode_classic_fs_attachments(&mut q, g15, &ranges);
            check_words!(rd64, &q; 0xa8 => 0x10_d700_0000, 0xb8 => 0x10_d500_0000);
            check_words!(rd32, &q; 0xb0 => 0x7e_9080 / 128, 0xb4 => 0x0001_0018, 0xc0 => 1,
                0xd0 => 0x1f_a400 / 128, 0x1a8 => 3);
            eqs!(q.get(fin + 0xa4).copied() => Some(1));
            q = [0u8; 0x380]; cmd::encode_classic_fs_attachments(&mut q, g15, &[]);
            eqs!(rd32(&q, 0x1a8) => 0, q.get(fin + 0xa4).copied() => Some(0));
        }
    }
    #[test]
    fn test_render_pair() {
        let d = queue::render_depth(true, 2);
        type Pair = (usize, u64, bool);
        let cases: [(&[Pair], usize); 12] = [
            (&[(0, 0, false), (0, 0, false)], 0), (&[(1, 5, false), (0, 0, false)], 0),
            (&[(d - 1, 5, false), (0, 0, false)], 0), (&[(d, 5, false), (0, 0, false)], 1),
            (&[(3, 5, false), (7, 6, false)], 1), (&[(1, 5, true), (0, 0, false)], 0),
            (&[(2, 5, true), (0, 0, false)], 1), (&[(2, 5, true), (1, 6, false)], 1),
            (&[(3, 5, true), (2, 6, false)], 1), (&[(0, 5, false), (0, 6, false)], 1),
            (&[(d, 6, false), (d, 5, false)], 0), (&[(d, 5, true)], 0),
        ];
        for (pairs, want) in cases { eqs!(queue::render_pair(pairs, d, None, false) => want); }
    }
    #[test]
    fn test_render_pair_independent_burst() {
        use queue::{cross_pair_prior, independent_render_burst as irb, render_pair};
        let d = queue::render_depth(true, 2);
        let mk = |rseq: u64, prior: u64, att: u64| {
            let mut c = ring::DecodedCmd::zeroed();
            c.pkt_type = uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER as u16;
            (c.rseq, c.render.ta_prior_render, c.render.frag_prior_render) = (rseq, prior, prior);
            (c.attachments.ranges[0], c.attachments.count) = ((att, att + 0x1000), 1); c
        };
        let (mut burst, mut chain) = (KVec::new(), KVec::new());
        for i in 0..6u64 {
            ok!(burst.push(mk(11 + i, 1 + i, 0x10_0000 + i * 0x10000), GFP_KERNEL));
            ok!(chain.push(mk(11 + i, 1, 0x10_0000 + i * 0x10000), GFP_KERNEL));
        }
        let (mut pairs, mut seq, mut picked) = ([(0usize, 0u64, false); 2], 0u64, [0usize; 6]);
        for ci in 0..6usize {
            checks!(irb(&burst, ci), burst[ci].render.ta_prior_render != 0);
            let p = render_pair(&pairs, d, None, true);
            picked[ci] = p; seq += 1; pairs[p].0 += 1; pairs[p].1 = seq;
            if ci > 0 { eqs!(cross_pair_prior(&burst[ci], true) => Some(10)); }
        }
        eqs!(picked => [0, 1, 0, 1, 0, 1], (pairs[0].0, pairs[1].0) => (3, 3));
        let (mut dep, mut dseq) = ([(0usize, 0u64, false); 2], 0u64);
        for ci in 0..6usize {
            checks!(!irb(&chain, ci));
            let p = render_pair(&dep, d, None, false);
            eqs!(p => 0); dseq += 1; dep[p].0 += 1; dep[p].1 = dseq;
        }
        let (mut ov, mut med) = (KVec::new(), KVec::new());
        for c in [mk(11, 1, 0x10_0000), mk(12, 2, 0x10_0800)] { ok!(ov.push(c, GFP_KERNEL)); }
        eqs!((dep[0].0, dep[1].0) => (6, 0),
            render_pair(&[(1, 1, false), (0, 0, false)], d, Some(0), true) => 0);
        let mut comp = ring::DecodedCmd::zeroed();
        comp.pkt_type = uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16;
        (comp.rseq, comp.cseq, comp.compute.prior_render) = (11, 1, 1);
        let mut r1 = mk(12, 2, 0x20_0000); (r1.cseq, r1.render.ta_prior_compute) = (1, 1);
        for c in [mk(11, 1, 0x10_0000), comp, r1] { ok!(med.push(c, GFP_KERNEL)); }
        checks!(!irb(&ov, 0), !irb(&ov, 1), !irb(&med, 0), !irb(&med, 2));
    }
    #[test]
    fn test_render_live_pair_indexing() {
        use queue::{clear_live_render_pair as clr, find_live_render_overlap as find};
        use queue::LiveRender as LR;
        let mut cmd = ring::DecodedCmd::zeroed();
        (cmd.attachments.ranges[0], cmd.attachments.count) = ((0x10_0000, 0x10_1000), 1);
        let a = ok!(queue::Footprint::of(&cmd));
        let mk = |stamp, seq, ord, fs_kick| Some(LR { stamp, seq, ord, fs_kick, footprint: a });
        let (mut l1, mut l2) = (KVVec::new(), KVVec::new());
        ok!(l1.resize(64, None, GFP_KERNEL)); ok!(l2.resize(64, None, GFP_KERNEL));
        l1[45] = mk(45, 10, 45, (7, 0x4500));
        eqs!(find(&l1, 1, [0, u64::MAX], &a, Some(0), 0) => Some((0, (7, 0x4500), 45)),
            find(&l1, 1, [0, u64::MAX], &a, None, 0) => Some((0, (7, 0x4500), 45)));
        clr(&mut l1, 1, 1); checks!(l1[45].is_some());
        clr(&mut l1, 0, 1); checks!(l1[45].is_none());
        (l2[5], l2[32 + 9]) = (mk(5, 1, 5, (3, 0x500)), mk(9, 2, 12, (4, 0x900)));
        eqs!(find(&l2, 2, [0, 0], &a, Some(0), 0) => Some((0, (3, 0x500), 5)),
            find(&l2, 2, [0, 0], &a, Some(1), 0) => Some((1, (4, 0x900), 12)));
        clr(&mut l2, 0, 2); checks!(l2[5].is_none(), l2[32 + 9].is_some());
        clr(&mut l2, 1, 2); checks!(l2[32 + 9].is_none());
    }
    #[test]
    fn test_render_join() {
        use queue::{render_join as rj, render_pair as rp, Footprint};
        let fp = |start: u64, whole: bool| {
            let mut c = ring::DecodedCmd::zeroed();
            (c.attachments.ranges[0], c.attachments.count) = ((start, start + 0x1000), 1);
            if whole {
                c.render.render_flags =
                    uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_WHOLE_ATTACHMENTS;
            }
            Footprint::of(&c)
        };
        checks!(Footprint::of(&ring::DecodedCmd::zeroed()).is_none());
        let (mine, near) = (ok!(fp(0, false)), ok!(fp(0x800, false)));
        let (nearer, far) = (ok!(fp(0x400, false)), ok!(fp(0x10000, false)));
        let (whole, d) = (ok!(fp(0, true)), queue::render_depth(true, 2));
        eqs!(rj(&mine, [(1, 3, &near)]) => Some(1), rj(&mine, [(1, 3, &far)]) => None,
            rj(&mine, [(0, 5, &near), (1, 9, &nearer)]) => Some(1),
            rj(&mine, [(0, 9, &near), (1, 5, &nearer)]) => Some(0),
            rj(&whole, [(0, 3, &ok!(fp(0xfff, true)))]) => Some(0),
            rj(&whole, [(0, 3, &ok!(fp(0x1000, true)))]) => None,
            rj(&whole, [(0, 3, &near)]) => Some(0),
            rp(&[(3, 5, false), (1, 6, false)], d, Some(0), false) => 0,
            rp(&[(d, 5, false), (1, 6, false)], d, Some(0), false) => 1,
            rp(&[(d, 5, false), (d, 6, false)], d, Some(0), false) => 0);
    }
    #[test]
    fn test_render_heavy_run() {
        use fence::render_heavy_run as rhr;
        let heavy = 20_000 * fence::COMMAND_TIMESTAMP_HZ / 1_000_000_000;
        eqs!(rhr(0, 1000, 1000 + heavy - 1) => 0, rhr(0, 0, heavy * 4) => 0,
            rhr(0, 1000, 1000 + heavy) => 1, rhr(1, 2000, 2000 + heavy) => 2,
            rhr(2, 3000, 3000 + heavy - 1) => 0);
        let (slot, mut st) = (stamp_slot!(41), [0u64; 2]);
        let mut recs = [[1000, 1100, 1200, 1000 + heavy]; 2];
        for (r, s) in recs.iter_mut().zip(st.iter_mut()) {
            *s = ok!(c4_slot_push(&slot, false, fence::FwTimes::M5Render(r.as_ptr()))).1;
        }
        checks!(!slot.sustained()); eqs!(slot.retire_hardirq(st[0], 1) => 1);
        checks!(!slot.sustained()); eqs!(slot.retire_hardirq(st[1], 1) => 1);
        checks!(slot.sustained());
    }
    #[test]
    fn test_render_cluster_affinity() {
        for (b, want) in [(&chip::M5_J714, [0, 1, 0, 1, 0]), (&chip::M5_J716C, [0, 1, 2, 3, 0])] {
            let got: [u32; 5] =
                core::array::from_fn(|i| queue::render_cluster_affinity(i, b.clusters));
            eqs!(got => want);
        }
        eqs!(queue::render_cluster_affinity(1, 0) => 0);
    }
    #[test]
    fn test_compute_heavy_run() {
        use fence::heavy_run as hr;
        let heavy = 100_000 * fence::COMMAND_TIMESTAMP_HZ / 1_000_000_000;
        eqs!(hr(0, 10, 10 + heavy - 1) => 0, hr(0, 10, 10 + heavy) => 1, hr(3, 10, 10 + heavy) => 4,
            hr(4, 10, 10 + heavy) => 4, hr(4, 10, 11) => 3, hr(3, 20, 10) => 0);
        let (slot, mut st) = (stamp_slot!(40), [0u64; 2]);
        for (i, s) in st.iter_mut().enumerate() {
            *s = ok!(c4_slot_push(&slot, true, fence::FwTimes::M5Compute([0; 2]))).1;
            slot.set_kick(*s, 0x200 + i as u64);
            slot.note_compute_record(0x200 + i as u64, 1000, 1000 + heavy);
        }
        checks!(!slot.sustained()); eqs!(slot.retire_hardirq(st[0], 1) => 1);
        checks!(!slot.sustained()); eqs!(slot.retire_hardirq(st[1], 1) => 1);
        checks!(slot.sustained());
    }
    #[test]
    fn test_compute_front_finished() {
        let slot = stamp_slot!(40);
        let push = |k, t| { let s = ok!(c4_slot_push(&slot, true, t)).1; slot.set_kick(s, k); s };
        let m5 = fence::FwTimes::M5Compute([0; 2]);
        let (s1, s2) = (push(0x101, m5), push(0x102, m5));
        checks!(!slot.front_finished(0)); slot.note_compute_record(0x101, 5, 9);
        checks!(!slot.front_finished(0), slot.front_finished(s1));
        eqs!(slot.retire_hardirq(s1, 1) => 1);
        checks!(!slot.front_finished(s1), slot.front_finished(s2));
        eqs!(slot.retire_hardirq(s2, 1) => 1);
        let s3 = push(0x103, fence::FwTimes::G17pCompute([0; 2]));
        checks!(!slot.front_finished(s2)); slot.note_compute_record(0x103, 30, 40);
        checks!(slot.front_finished(s2));
        eqs!(slot.retire_hardirq(s3, 1) => 1); checks!(!slot.front_finished(s3));
    }
    #[test]
    fn test_active_slot_mask() {
        let mask = fw::ActiveSlotMask::new();
        checks!(mask.is_empty(), mask.snapshot().is_empty());
        eqs!(mask.snapshot().iter().count() => 0);

        for slot in [0u32, 63, 64, 127] {
            mask.set(slot);
        }
        // Out-of-range indices must be ignored safely.
        mask.set(chip::MAX_QIDS);
        mask.set(u32::MAX);
        checks!(!mask.is_empty());

        let mut got = [0usize; 4];
        let mut n = 0usize;
        for idx in mask.snapshot().iter() {
            got[n] = idx;
            n += 1;
        }
        eqs!(n => 4, got => [0, 63, 64, 127]);

        // Skip-mask across both 64-bit words.
        let skip = (1u128 << 0) | (1u128 << 64);
        let mut rem = [0usize; 4];
        let mut rn = 0usize;
        for idx in mask.snapshot_without_u128(skip).iter() {
            rem[rn] = idx;
            rn += 1;
        }
        eqs!(rn => 2, rem[..2] => [63, 127]);

        // Clear/wrap/re-set across word boundary and verify empty state.
        for slot in [0u32, 63, 64, 127] {
            mask.clear(slot);
        }
        checks!(mask.is_empty(), mask.snapshot().is_empty());
        mask.set(127);
        mask.set(0);
        mask.clear(127);
        let mut wrapped = [0usize; 2];
        let mut wn = 0usize;
        for idx in mask.snapshot().iter() {
            wrapped[wn] = idx;
            wn += 1;
        }
        eqs!(wn => 1, wrapped[0] => 0);
        mask.clear(0);
        checks!(mask.is_empty());
    }
    #[test]
    fn test_syncobj_wait_hint_ms() {
        eqs!(
            fw::syncobj_wait_hint_ms(false, false) => fw::SYNCOBJ_WAIT_HINT_SHORT_MS,
            fw::syncobj_wait_hint_ms(true, false) => fw::SYNCOBJ_WAIT_HINT_LONG_MS,
            fw::syncobj_wait_hint_ms(false, true) => fw::SYNCOBJ_WAIT_HINT_LONG_MS,
            fw::syncobj_wait_hint_ms(true, true) => fw::SYNCOBJ_WAIT_HINT_LONG_MS
        );
    }
    #[test]
    fn test_classic_render_slot_va_layout() {
        let ranges = &vm::CLASSIC_RENDER_CLIENT_RANGES;
        checks!(vm::CLASSIC_RENDER_SLOTS >= 16, vm::CLASSIC_RENDER_SLOTS.is_power_of_two());
        checks!(vm::CLASSIC_RENDER_SLOTS * 4 < 0x80);
        eqs!(ranges.len() => 6 + vm::CLASSIC_RENDER_SLOTS);
        for s in 0..vm::CLASSIC_RENDER_SLOTS {
            let (base, size) = *ok!(ranges.get(6 + s));
            checks!(
                base >= 0x70_2000_0000,
                size >= 0x28_0000 + vm::CLASSIC_TILEMAP_BYTES as u64,
                base + size <= 0x70_6000_0000
            );
            if s + 1 < vm::CLASSIC_RENDER_SLOTS {
                checks!(base + size <= ok!(ranges.get(7 + s)).0);
            }
        }
        let work_end = fw::CL_R_WORK_BASE_GVA
            + (fw::CLASSIC_RENDER_MAX_PAIRS as u64) * (fw::CL_R_WORK_TOTAL_BYTES as u64);
        checks!(work_end <= 0x70_0400_0000);
    }
    #[test]
    fn test_fw_wait_timeline_leaves() {
        use kernel::dma_fence::{FenceChain, RawDmaFence};
        use shim::fence_leaves as leaves;
        let (compute, render) = (stamp_slot!(33), stamp_slot!(6));
        let (tl, mut last) = (ok!(kernel::drm::syncobj::SyncObj::new_kunit()), [None, None]);
        for pt in 1..=24u64 {
            let i = usize::from(pt % 2 == 0);
            let (f, s) = ok!((*ok!([&compute, &render].get_mut(i))).push(i == 0));
            tl.add_point(ok!(FenceChain::new()), &f, pt); *ok!(last.get_mut(i)) = Some((f, s));
        }
        let point = ok!(ok!(ok!(tl.fence_get()).chain_find_seqno(24)));
        let raw = |l: &Option<kernel::dma_fence::Fence>| l.as_ref().map(|l| l.raw());
        let want = last.each_ref().map(|l| l.as_ref().map(|(f, _)| f.raw()));
        let (mut lv, mut one) = ([const { None }; 8], [const { None }; 1]);
        eqs!(leaves(&point, &mut lv) => Some(2));
        checks!(want.contains(&raw(&lv[0])) && want.contains(&raw(&lv[1])),
            raw(&lv[0]) != raw(&lv[1]));
        let ((_, s0), (_, s1)) = (ok!(last[0].as_ref()), ok!(last[1].as_ref()));
        eqs!(compute.retire_hardirq(*s0, 1) => 12, leaves(&point, &mut one) => Some(1),
            raw(&one[0]) => want[1], render.retire_hardirq(*s1, 1) => 12,
            leaves(&point, &mut one) => Some(0));
    }
    #[test]
    fn test_kept_kicks_of_one_backlog_are_one_leaf() {
        use kernel::dma_fence::{Fence, FenceChain, RawDmaFence};
        use kernel::drm::syncobj::SyncObj;
        use queue::{publication_waits as pub_w, settle_inputs as settle, FwWaits};
        use shim::{fence_is_signaled as is_sig, fence_leaves as leaves, out_resolve as res};
        const VM: u32 = 3;
        const A: u64 = 0x1000;
        const B: u64 = 0x2000;
        let raw = |l: &Option<Fence>| l.as_ref().map(|l| l.raw());
        let mk_tl = |n: u64, keep: &dyn Fn(u64) -> Option<(u64, u64)>| {
            let (tl, mut v) = (Value::value(SyncObj::new_kunit())?, KVec::new());
            for pt in 1..=n {
                let o = Value::value(shim::OutFence::new())?.defer();
                if let Some((bl, seq)) = keep(pt) { shim::out_keep(&o, VM, bl, seq); }
                tl.add_point(Value::value(FenceChain::new())?, &o, pt);
                Value::value(v.push(o, GFP_KERNEL))?;
            }
            let h = Value::value(tl.fence_get())?;
            Some((v, Value::value(Value::value(h.chain_find_seqno(n))?)?))
        };
        let (slot, (kept, point)) = (stamp_slot!(6), ok!(mk_tl(12, &|pt| Some((A, pt)))));
        let (mut fw, mut waits, mut lv) = (FwWaits::new(), KVec::new(), [const { None }; 8]);
        eqs!(leaves(&point, &mut lv) => Some(1), raw(&lv[0]) => Some(ok!(kept.get(11)).raw()));
        checks!(!fw.adopt(&point, VM, false), !fw.untaken(),
            ok!(pub_w(&point, VM, false, &mut waits)));
        eqs!(waits.len() => 1); let last = ok!(waits.first()).clone();
        let (mut ch, (c, s)) = (KVec::<(Fence, u64)>::new(), ok!(slot.push(true)));
        fence::export_source(&c, c4_fw_src(6, 0x100 + 12, VM));
        res(ok!(kept.get(11)), &[c.raw()], None); ok!(ch.push((c, s), GFP_KERNEL));
        let (mut lv, mut waits) = ([const { None }; 8], KVec::new());
        let want = [Some(ok!(ch.first()).0.raw()), Some(ok!(kept.get(10)).raw())];
        checks!(is_sig(last.raw())); eqs!(leaves(&point, &mut lv) => Some(2));
        checks!(want.contains(&raw(&lv[0])) && want.contains(&raw(&lv[1])),
            !fw.adopt(&point, VM, false), ok!(pub_w(&point, VM, false, &mut waits)));
        eqs!(waits.len() => 1);
        let mut inputs = KVec::new(); ok!(inputs.push(point.clone(), GFP_KERNEL));
        for i in 0..11usize {
            let (mut before, mut failed, mut fw2) = (KVec::new(), false, FwWaits::new());
            ok!(settle(&mut inputs, &mut before, &mut failed, true, false, &mut fw2, VM, 0));
            eqs!((before.len(), inputs.len()) => (1, 1)); checks!(!fw2.untaken(), !failed);
            let (c, s) = ok!(slot.push(true));
            fence::export_source(&c, c4_fw_src(6, 0x100 + i as u64, VM));
            res(ok!(kept.get(i)), &[c.raw()], None); ok!(ch.push((c, s), GFP_KERNEL));
            eqs!(is_sig(ok!(before.first()).raw()) => i == 10);
        }
        let (mut lv, mut after, mut failed) = ([const { None }; 8], KVec::new(), false);
        eqs!(leaves(&point, &mut lv) => Some(1), raw(&lv[0]) => Some(ok!(ch.last()).0.raw()));
        ok!(settle(&mut inputs, &mut after, &mut failed, true, false, &mut fw, VM, 0));
        checks!(after.is_empty(), !failed, fw.untaken());
        let (two, point) = ok!(mk_tl(12, &|p| Some(if p % 2 == 0 { (B, p) } else { (A, 13 - p) })));
        let (mut lv, mut pubs) = ([const { None }; 8], KVec::new());
        let want = [Some(ok!(two.get(11)).raw()), Some(ok!(two.first()).raw())];
        eqs!(leaves(&point, &mut lv) => Some(2));
        checks!(want.contains(&raw(&lv[0])) && want.contains(&raw(&lv[1])),
            raw(&lv[0]) != raw(&lv[1]), ok!(pub_w(&point, VM, false, &mut pubs)));
        eqs!(pubs.len() => 2); checks!(!ok!(pub_w(&point, VM + 1, false, &mut pubs)));
        eqs!(pubs.len() => 2);
        let (loose, point) = ok!(mk_tl(9, &|_| None));
        let (mut lv, mut waits) = ([const { None }; 8], KVec::new());
        eqs!(leaves(&point, &mut lv) => None);
        checks!(lv.iter().all(Option::is_none), !ok!(pub_w(&point, VM, false, &mut waits)),
            waits.is_empty());
        for o in Iterator::chain(two.iter(), loose.iter()) { res(o, &[], Some(ECANCELED)); }
        let (mut gate, mut failed) = (None, false);
        checks!(is_sig(point.raw()),
            queue::next_wait(&mut gate, &mut pubs, &mut failed).is_none(), failed);
        drop(ch); slot.abort_all(ECANCELED);
    }
    #[test]
    fn test_classic_vm_compute_pipes() {
        use fw::vm_pipe_blocker as blk;
        use kernel::dma_fence::RawDmaFence;
        let ((a, b), none) = ((stamp_slot!(8), stamp_slot!(9)), [0u32; 0]);
        let ((fa, _), (fb, _)) = (ok!(a.push(true)), ok!(b.push(true)));
        let ctx = |f: &kernel::dma_fence::Fence| shim::fence_context_seqno(f.raw()).0;
        let mut act = KVec::new();
        ok!(act.push((1u32, fa.clone()), GFP_KERNEL));
        ok!(act.push((2u32, fb.clone()), GFP_KERNEL));
        eqs!(blk(&act, &none, 1, ctx(&fb), 1).flatten().map(|f| f.raw()) => Some(fa.raw()));
        checks!(blk(&act, &none, 1, ctx(&fa), 1).is_none(),
            blk(&act, &none, 1, ctx(&fb), 2).is_none(),
            blk(&act, &none, 3, ctx(&fb), 1).is_none(),
            matches!(blk(&act, &[3], 3, ctx(&fb), 1), Some(None)),
            blk(&act, &[3], 3, ctx(&fb), 2).is_none());
        for s in crate::chip::CHIPS.iter().filter(|s| s.is_classic()) {
            eqs!(s.vm_compute_pipes => if s.chip_id == 0x6030 { 1 } else { 2 });
        }
    }
    #[test]
    fn test_out_fence() {
        use kernel::dma_fence::RawDmaFence;
        use shim::{fence_is_signaled as is_sig, fence_leaves as leaves, out_resolve as res};
        let sig = |f: &kernel::dma_fence::Fence| {
            // SAFETY: `f` holds a reference.
            let flags = unsafe { (*f.raw()).flags };
            flags & (1 << kernel::bindings::dma_fence_flag_bits_DMA_FENCE_FLAG_SIGNALED_BIT) != 0
        };
        let of = || Value::value(shim::OutFence::new());
        let (comp, rend, mut lv) = (stamp_slot!(6), stamp_slot!(7), [const { None }; 8]);
        let ((c, sc), (r, sr)) = (ok!(comp.push(true)), ok!(rend.push(false)));
        let out = ok!(of()).arm(&[c.raw(), r.raw()], None);
        eqs!(leaves(&out, &mut lv) => Some(2)); checks!(!sig(&out));
        eqs!(comp.retire_hardirq(sc, 1) => 1); checks!(!sig(&out));
        eqs!(leaves(&out, &mut lv[2..]) => Some(1), rend.retire_hardirq(sr, 1) => 1,
            c4_fence_err(&out) => 0, leaves(&out, &mut lv[3..]) => Some(0));
        checks!(sig(&out));
        let mut last_c = None;
        for (armed, want) in [(None, ETIMEDOUT), (Some(EIO), EIO)] {
            let (c, _) = ok!(comp.push(true));
            let out = ok!(of()).arm(&[c.raw()], armed);
            comp.abort_all(ETIMEDOUT);
            checks!(is_sig(out.raw())); eqs!(c4_fence_err(&out) => want.to_errno());
            last_c = Some(c);
        }
        let o1 = ok!(of()).arm(&[ok!(last_c).raw()], None);
        let o2 = ok!(of()).arm(&[core::ptr::null_mut()], Some(EIO));
        checks!(sig(&o1), sig(&o2));
        eqs!(c4_fence_err(&o1) => ETIMEDOUT.to_errno(), c4_fence_err(&o2) => EIO.to_errno());
        let ((c, sc), out) = (ok!(comp.push(true)), ok!(of()).defer());
        checks!(!is_sig(out.raw())); eqs!(leaves(&out, &mut lv[3..4]) => Some(1));
        res(&out, &[c.raw()], None); checks!(!sig(&out));
        eqs!(leaves(&out, &mut lv[4..]) => Some(1), comp.retire_hardirq(sc, 1) => 1,
            c4_fence_err(&out) => 0);
        checks!(sig(&out));
        let out = ok!(of()).defer(); res(&out, &[], Some(ECANCELED));
        checks!(sig(&out)); eqs!(c4_fence_err(&out) => ECANCELED.to_errno());
        let slots = [stamp_slot!(20), stamp_slot!(21), stamp_slot!(22), stamp_slot!(23)];
        let (r, sr) = ok!(rend.push(false));
        let p = [ok!(slots[0].push(true)), ok!(slots[1].push(true)),
            ok!(slots[2].push(true)), ok!(slots[3].push(false))];
        let raws = [p[0].0.raw(), p[1].0.raw(), p[2].0.raw(), r.raw(), p[3].0.raw()];
        let out = ok!(of()).arm(&raws, None);
        eqs!(leaves(&out, &mut lv[..5]) => Some(5));
        for (s, (_, st)) in slots.iter().zip(p.iter()) {
            eqs!(s.retire_hardirq(*st, 1) => 1); checks!(!sig(&out));
        }
        eqs!(rend.retire_hardirq(sr, 1) => 1, c4_fence_err(&out) => 0); checks!(sig(&out));
    }
    #[test]
    fn test_fw_wait_merge() {
        use queue::fw_wait_merge as m;
        let (mut h, s) = ([None; 3], |q, t| c4_fw_src(q, t, 1));
        eqs!(m(&mut h, s(4, 10)) => Some((0, true)), m(&mut h, s(4, 9)) => Some((0, false)),
            m(&mut h, s(4, 12)) => Some((0, true)), h[0] => Some(s(4, 12)),
            m(&mut h, s(5, 1)) => Some((1, true)), m(&mut h, s(6, 1)) => Some((2, true)),
            m(&mut h, s(7, 1)) => None, m(&mut h, s(5, 3)) => Some((1, true)));
    }
    #[test]
    fn test_compute_kick_parent() {
        let mut p = queue::KickParent::none();
        eqs!(p.take(41) => 0, p.take(42) => 42);
        p.clear(); eqs!(p.take(57) => 0, p.take(58) => 58);
    }
    #[test]
    fn test_sksm_render_pairs() {
        eqs!(fw::SKSM_RENDER_GRAPH_SLOTS => fw::SKSM_COMP_GRAPH_SLOTS);
        let comp_end = fw::SKSM_COMP_QID_BASE + fw::SKSM_COMP_GRAPH_SLOTS as u32;
        let (comp, mut seen) = (fw::SKSM_COMP_QID_BASE..comp_end, [0u64; 2]);
        for pair in 0..fw::SKSM_RENDER_GRAPH_SLOTS as u32 {
            let (ta, fs) = fw::sksm_render_pair_qids(pair);
            eqs!(ta % 2 => 0, fs => ta + 1, fw::sksm_render_pair_of(ta) => pair);
            checks!(fs < chip::MAX_QIDS, !comp.contains(&ta) && !comp.contains(&fs));
            for q in [ta, fs] {
                let (w, bit) = ((q / 64) as usize, 1u64 << (q % 64));
                eqs!(*ok!(seen.get(w)) & bit => 0); *ok!(seen.get_mut(w)) |= bit;
            }
            if pair < 16 { eqs!((ta, fs) => (2 * pair, 2 * pair + 1)); } else { checks!(ta >= 64); }
            let (pb, fl) = (2 + pair as usize, 129 + pair as usize);
            checks!((pb + 1) * 0x10 <= chip::PAGE_SIZE, (fl + 1) * 0x40 <= chip::PAGE_SIZE,
                fl > comp_end as usize);
        }
        eqs!(seen[0].count_ones() + seen[1].count_ones() => 2 * fw::SKSM_RENDER_GRAPH_SLOTS as u32);
    }
    #[test]
    fn test_sksm_render_checkout_prefers_warm() {
        use fw::render_checkout_slot as p;
        let n = fw::SKSM_RENDER_GRAPH_SLOTS as u32;
        let (two, all, last) = ((1 << 9) | (1 << 4), u32::MAX >> (u32::BITS - n), n - 1);
        let rest = all & !(1 << last);
        eqs!(p(0, 0, 0) => Some(0), p(0b0111, 0, 0) => Some(3), p(0, 1 << 5, 1 << 5) => Some(5),
            p(0b0001, two, two) => Some(4), p(1 << 4, 1 << 4, 1 << 4) => Some(0),
            p(0, 1 << 6, (1 << 2) | (1 << 6)) => Some(6),
            p(1 << 6, 1 << 6, (1 << 2) | (1 << 6)) => Some(2), p(0b0001, 0, 1 << 3) => Some(3),
            p(all, all, all) => None, p(rest, 0, 0) => Some(last),
            p(rest, 1 << last, 1 << last) => Some(last), p(rest, 0, 1 << last) => Some(last));
    }
    #[test]
    fn test_sksm_checkout_never_sweeps_quarantine() {
        use file::QuotaKind::SksmRenderGraph as RG;
        let quota = ok!(file::FileQuota::new(ok!(chip::lookup_by_id(0x8140))));
        let w = fw::QuarantineWaiting::new(); checks!(!w.sweep_due());
        let (q0, mut in_use) = (ok!(quota.claim(RG)), 1u32);
        w.entered(false); checks!(w.sweep_due());
        let (next, slot) = (ok!(quota.claim(RG)), ok!(fw::render_checkout_slot(in_use, 0, 0)));
        eqs!(slot => 1); in_use |= 1 << slot; w.left(false); checks!(!w.sweep_due());
        in_use &= !(1 | (1 << slot)); drop((q0, next)); eqs!(in_use => 0);
        for (en, st, want) in [
            (true, true, false), (true, false, true), (false, false, false), (false, true, false),
        ] {
            if en { w.entered(st); } else { w.left(st); } eqs!(w.sweep_due() => want);
        }
        w.entered(false); w.clear(); checks!(!w.sweep_due());
        let (mut claims, mut in_use) = (KVec::<file::QuotaClaim>::new(), 0u32);
        for _ in 0..fw::SKSM_RENDER_GRAPH_SLOTS {
            ok!(claims.push(ok!(quota.claim(RG)), GFP_KERNEL));
            let slot = ok!(fw::render_checkout_slot(in_use, 0, 0));
            in_use |= 1 << slot; if slot % 2 == 0 { w.entered(false); }
        }
        let all = u32::MAX >> (u32::BITS - fw::SKSM_RENDER_GRAPH_SLOTS as u32);
        eqs!(in_use => all, fw::render_checkout_slot(in_use, 0, 0) => None);
        checks!(quota.claim(RG).is_ok(), w.sweep_due());
    }
    struct TestGraph<'a> {
        retained: KBox<TestRetained<'a>>, bulk: Option<TestBulk<'a>>, done: bool,
    }
    struct TestRetained<'a> { bytes: [u8; 64], drops: &'a core::sync::atomic::AtomicU32 }
    struct TestBulk<'a>(&'a core::sync::atomic::AtomicU32);
    impl Drop for TestRetained<'_> {
        fn drop(&mut self) { self.drops.fetch_add(1, core::sync::atomic::Ordering::Relaxed); }
    }
    impl Drop for TestBulk<'_> {
        fn drop(&mut self) { self.0.fetch_add(1, core::sync::atomic::Ordering::Relaxed); }
    }
    impl fw::PooledGraph for TestGraph<'_> {
        fn warm(&self) -> bool { self.bulk.is_some() }
        fn firmware_done(&self) -> bool { self.done }
        fn shrink(&mut self) { self.bulk = None; }
    }
    impl<'a> TestGraph<'a> {
        fn new(
            bytes: [u8; 64], kept: &'a core::sync::atomic::AtomicU32,
            bulks: &'a core::sync::atomic::AtomicU32, done: bool,
        ) -> Option<Self> {
            Some(Self {
                retained: Value::value(KBox::new(TestRetained { bytes, drops: kept }, GFP_KERNEL))?,
                bulk: Some(TestBulk(bulks)), done,
            })
        }
    }
    #[test]
    fn test_sksm_idle_shrink() {
        use core::sync::atomic::{AtomicU32, Ordering::Relaxed};
        use fw::ShrinkStep::{Shrunk, Wait};
        use kernel::time::{Delta, Instant, Monotonic};
        let (ms, t0) = (Delta::from_millis, Instant::<Monotonic>::now());
        let (kept, bulks) = (AtomicU32::new(0), AtomicU32::new(0));
        let g = |done| TestGraph::new([0; 64], &kept, &bulks, done);
        let mut pool = fw::IdlePool::<TestGraph<'_>, 8>::new();
        eqs!(fw::SKSM_GRAPH_IDLE_SHRINK => ms(5000), pool.shrink_step(t0, 0) => Wait(None));
        for i in [1, 2, 4, 6] { pool.put(i, ok!(g(true)), t0); }
        eqs!(pool.occupied() => 0b0101_0110, pool.warm() => 0b0101_0110,
            pool.shrink_step(t0 + ms(3000), 0) => Wait(Some(ms(2000))));
        pool.put(7, ok!(g(true)), t0 + ms(4000));
        let t5 = t0 + ms(5000);
        eqs!(pool.shrink_step(t5, 0) => Shrunk(2), pool.shrink_step(t5, 0) => Shrunk(4),
            pool.shrink_step(t5, 0) => Shrunk(6), pool.shrink_step(t5, 0) => Wait(Some(ms(4000))),
            pool.warm() => (1 << 1) | (1 << 7), pool.occupied() => 0b1101_0110,
            pool.shrink_step(t0 + ms(9000), 0) => Shrunk(7),
            pool.shrink_step(t0 + ms(600_000), 0) => Wait(None),
            pool.warm() => 1 << 1, pool.occupied() => 0b1101_0110,
            fw::render_checkout_slot(0, pool.warm() as u32, pool.occupied() as u32) => Some(1),
            bulks.load(Relaxed) => 4, kept.load(Relaxed) => 0);
        let mut out = ok!(pool.take(6)); checks!(out.bulk.is_none());
        out.bulk = Some(TestBulk(&bulks)); pool.put(6, out, t0 + ms(600_000));
        eqs!(pool.shrink_step(t0 + ms(600_001), 0) => Wait(Some(ms(4999))));
        pool.clear(); eqs!(bulks.load(Relaxed) => 6, kept.load(Relaxed) => 5);
        let mut pool = fw::IdlePool::<TestGraph<'_>, 8>::new();
        for i in [0, 1, 2] { pool.put(i, ok!(g(true)), t0); }
        let (out, t10) = (pool.take(1), t0 + ms(10_000)); checks!(out.is_some());
        eqs!(pool.shrink_step(t10, 1 << 0) => Wait(None), pool.warm() => (1 << 0) | (1 << 2),
            pool.shrink_step(t10, 0) => Shrunk(2), pool.shrink_step(t10, 0) => Wait(None));
        if let Some(out) = out { pool.put(1, out, t10); }
        eqs!(pool.shrink_step(t0 + ms(12_000), 0) => Wait(Some(ms(3000))),
            pool.shrink_step(t0 + ms(15_000), 0) => Shrunk(1),
            pool.warm() => 1 << 0, pool.occupied() => 0b0111);
        pool.put(3, ok!(g(false)), t0);
        eqs!(pool.shrink_step(t10, 0) => Wait(None), pool.warm() => (1 << 0) | (1 << 3));
        pool.clear(); eqs!(bulks.load(Relaxed) => 10, kept.load(Relaxed) => 9);
    }
    #[test]
    fn test_sksm_shrink_keeps_retained_set() {
        use core::sync::atomic::{AtomicU32, Ordering::Relaxed};
        use fw::ShrinkStep::{Shrunk, Wait};
        use kernel::time::{Delta, Instant, Monotonic};
        use queue::{CompObj, RendObj, SKSM_COMPUTE_MAPS as CM, SKSM_RENDER_MAPS as RM};
        for m in CM.iter() { eqs!(m.bulk => m.obj == CompObj::Pool); }
        for m in RM.iter() {
            eqs!(m.bulk => !matches!(m.obj, RendObj::TaKickRing | RendObj::FsKickRing
                | RendObj::Descriptors | RendObj::PbPageList | RendObj::Metrics));
        }
        let check = |lo: &[(u64, u64)], bk: &[(u64, u64)], kt: &[(u64, u64)]| {
            for (i, &(va, n)) in bk.iter().enumerate() {
                if n != 0 { eqs!(*ok!(lo.get(i)) => (va, n)); }
            }
            for &(kva, kn) in kt.iter().filter(|r| r.1 != 0) {
                for &(va, n) in bk.iter().filter(|r| r.1 != 0) {
                    checks!(kva + kn <= va || va + n <= kva);
                }
            }
        };
        for is_m5 in [false, true] {
            for qid in 32..64u32 {
                let (lay, mut k) = (queue::SksmComputeLayout::new(is_m5, qid), KVec::new());
                for m in CM.iter().filter(|m| !m.bulk) {
                    ok!(k.push(lay.range(m.obj), GFP_KERNEL));
                }
                eqs!(lay.bulk_lower_ranges() => lay.lower_ranges());
                check(&lay.lower_ranges(), &lay.bulk_lower_ranges(), &k);
            }
            for pair in 0..fw::SKSM_RENDER_GRAPH_SLOTS as u32 {
                let lay = queue::SksmRenderLayout::new(cmd::PbLayout::new(is_m5, 24 << 30), pair);
                let mut k = KVec::new();
                for m in RM.iter().filter(|m| !m.bulk) {
                    ok!(k.push(lay.range(m.obj), GFP_KERNEL));
                }
                check(&lay.lower_ranges(), &lay.bulk_lower_ranges(), &k);
                let pb = lay.range(RendObj::PbPageList);
                checks!(!lay.bulk_lower_ranges().contains(&pb), lay.lower_ranges().contains(&pb));
            }
        }
        /* 4-cluster non-M5 SKSM (T6041) 0x80000 operand state stays disjoint from CompObj::Pool. */
        for qid in 32..64u32 {
            let lay = queue::SksmComputeLayout::new_for_clusters(false, true, 4, qid);
            let mut k = KVec::new();
            for m in CM.iter().filter(|m| !m.bulk) {
                ok!(k.push(lay.range(m.obj), GFP_KERNEL));
            }
            assert_disjoint_aligned(&lay.client_ranges());
            eqs!(lay.bulk_lower_ranges() => lay.lower_ranges());
            check(&lay.lower_ranges(), &lay.bulk_lower_ranges(), &k);
        }
        let (ms, t0) = (Delta::from_millis, Instant::<Monotonic>::now());
        let (kept, bulks) = (AtomicU32::new(0), AtomicU32::new(0));
        let (mut pool, mut addrs) =
            (fw::IdlePool::<TestGraph<'_>, 4>::new(), [core::ptr::null::<TestRetained<'_>>(); 3]);
        for (i, addr) in addrs.iter_mut().enumerate() {
            let bytes = core::array::from_fn(|k| (i * 64 + k) as u8);
            let g = ok!(TestGraph::new(bytes, &kept, &bulks, true));
            *addr = &*g.retained; pool.put(i, g, t0);
        }
        let (t5, t10) = (t0 + ms(5000), t0 + ms(10_000));
        eqs!(pool.shrink_step(t5, 0) => Shrunk(1), pool.shrink_step(t5, 0) => Shrunk(2),
            pool.shrink_step(t5, 0) => Wait(None),
            bulks.load(Relaxed) => 2, kept.load(Relaxed) => 0);
        for (i, &addr) in addrs.iter().enumerate() {
            let mut g = ok!(pool.take(i));
            eqs!(g.bulk.is_some() => i == 0); checks!(core::ptr::eq(&*g.retained, addr));
            for (k, &b) in g.retained.bytes.iter().enumerate() { eqs!(b => (i * 64 + k) as u8); }
            if g.bulk.is_none() { g.bulk = Some(TestBulk(&bulks)); }
            checks!(core::ptr::eq(&*g.retained, addr)); pool.put(i, g, t5);
        }
        eqs!(pool.warm() => 0b0111, kept.load(Relaxed) => 0,
            pool.shrink_step(t10, 0) => Shrunk(1), pool.shrink_step(t10, 0) => Shrunk(2),
            kept.load(Relaxed) => 0);
        pool.clear(); eqs!(bulks.load(Relaxed) => 5, kept.load(Relaxed) => 3);
    }
    #[test]
    fn test_process_pool_shares() {
        use file::{may_take as mt, share_reserve as sr, QuotaKind as Q};
        checks!(mt(0, 31, 32, false), mt(16, 16, 32, false), !mt(16, 28, 32, false),
            mt(16, 20, 32, false), mt(27, 27, 32, true), !mt(28, 28, 32, true));
        eqs!(sr(20) => 2, sr(4) => 1);
        let spec = ok!(chip::lookup_by_id(0x8132));
        let (quota, mut held) = (ok!(file::FileQuota::new(spec)), KVec::new());
        let vms = quota.pool(Q::Vm);
        eqs!(vms as usize => spec.user_asid_count(), quota.pool(Q::Queue) => chip::MAX_QUEUE_POOL);
        while let Ok(c) = quota.claim(Q::Vm) { ok!(held.push(c, GFP_KERNEL)); }
        eqs!(held.len() as u32 => vms - sr(vms), quota.held(Q::Vm) => vms - sr(vms));
        let q = ok!(held.pop()); eqs!(quota.claim(Q::Vm).err() => Some(ENOSPC));
        drop(q); drop(ok!(quota.claim(Q::Vm))); drop(held); eqs!(quota.held(Q::Vm) => 0);
        let mut qs = KVec::new();
        for _ in 0..chip::MAX_QUEUE_POOL { ok!(qs.push(ok!(quota.claim(Q::Queue)), GFP_KERNEL)); }
        let (pairs, mut held_p) = (quota.pool(Q::ClassicRenderPair), KVec::new());
        while let Ok(c) = quota.claim(Q::ClassicRenderPair) { ok!(held_p.push(c, GFP_KERNEL)); }
        eqs!(held_p.len() as u32 => pairs - sr(pairs));
        checks!(Q::Vm.kept(), Q::ClassicRenderPair.kept(),
            !Q::Queue.kept(), !Q::SksmRenderGraph.kept());
    }
    #[test]
    fn test_killed_sched_page_parked_per_context() {
        use crate::fw::{FwObj, KilledSchedPages, SKSM_COMP_QID_BASE};
        let page = |va: u64| { let mut p = FwObj::empty(); p.gpu_va = va; p };
        let (q, mut k) = (SKSM_COMP_QID_BASE, KilledSchedPages::new());
        checks!(!k.holds_va(0x1000));
        k.park((1u128 << q) | (1u128 << 2), page(0x1000));
        checks!(k.holds_va(0x1000)); eqs!(k.killed_mask() => (1u128 << q) | (1u128 << 2));
        k.release(q); checks!(k.take_released().is_none()); eqs!(k.killed_mask() => 1u128 << 2);
        k.release(2); eqs!(ok!(k.take_released()).gpu_va => 0x1000);
        checks!(k.take_released().is_none(), !k.holds_va(0x1000));
        k.park(1u128 << q, page(0x2000)); k.release(u32::MAX); checks!(k.take_released().is_none());
        k.release(q); eqs!(ok!(k.take_released()).gpu_va => 0x2000);
    }
    #[test]
    fn test_killed_qid_last_resort() {
        use crate::fw::{avoid_mask, pick_qid, SKSM_COMP_QID_BASE as Q};
        let (qids, killed) = (Q..Q + 4, (1u128 << Q) | (1u128 << (Q + 1)));
        let (empty, busy) = ([0u64; 2], [(1u64 << (Q + 2)) | (1u64 << (Q + 3)), 0]);
        checks!(Q + 3 < 64);
        eqs!(pick_qid(&empty, qids.clone(), avoid_mask(killed, false)) => Some(Q + 2),
            pick_qid(&empty, qids.clone(), avoid_mask(killed, true)) => Some(Q),
            pick_qid(&busy, qids.clone(), killed) => Some(Q),
            pick_qid(&[u64::MAX; 2], qids, killed) => None);
    }
    #[test]
    fn test_old_owner_stamps_never_retire_new_work() {
        for base in [0u64, 157, 0x00ff_fff0] {
            let slot = stamp_slot!(32, base);
            let ((_, s1), (_, s2)) = (ok!(slot.push(true)), ok!(slot.push(true)));
            eqs!(s1 => base + 1);
            for st in if base == 0 { [0, 0x00ff_ffff] } else { [base, base - 1] } {
                eqs!(slot.retire_hardirq(st & 0x00ff_ffff, 1) => 0, slot.in_flight() => 2);
            }
            eqs!(slot.retire_hardirq(s1 & 0x00ff_ffff, 1) => 1,
                slot.retire_hardirq(s2 & 0x00ff_ffff, 1) => 1, slot.in_flight() => 0);
        }
    }
    #[test]
    fn test_g17p_unexecuted_command_never_succeeds() {
        use fence::FwTimes as T;
        let (slot, skip) = (stamp_slot!(32), [4000u64, 4000]);
        let (f1, _) = ok!(c4_slot_push(&slot, true, T::G17pCompute([1000, 2000])));
        let (f2, _) = ok!(c4_slot_push(&slot, true, T::G17pCompute([3000, 3000])));
        let (f3, _) = ok!(c4_slot_push(&slot, false, T::G17pRender(skip.as_ptr())));
        let (f4, s4) = ok!(c4_slot_push(&slot, true, T::M5Compute([0; 2])));
        eqs!(slot.retire_hardirq(s4, 1) => 4, c4_fence_err(&f1) => 0,
            c4_fence_err(&f2) => ENODATA.to_errno(), c4_fence_err(&f3) => ENODATA.to_errno(),
            c4_fence_err(&f4) => 0);
    }
    #[test]
    fn test_stamp_rollback_before_publish() {
        use kernel::dma_fence::RawDmaFence;
        let slot = stamp_slot!(9, 0x10);
        let ((f1, s1), (f2, s2)) = (ok!(slot.push(true)), ok!(slot.push(true)));
        eqs!((s1, s2) => (0x11, 0x12));
        checks!(!slot.rollback(s1, ECANCELED), slot.rollback(s2, ECANCELED),
            shim::fence_is_signaled(f2.raw()), !shim::fence_is_signaled(f1.raw()));
        eqs!(slot.in_flight() => 1);
        let (_f3, s3) = ok!(slot.push(true));
        eqs!(s3 => 0x12, slot.retire_hardirq(0x12, 1) => 2, slot.in_flight() => 0);
        checks!(!slot.rollback(s3, ECANCELED));
    }
    #[test]
    fn test_fault_fails_only_the_named_entry() {
        use kernel::dma_fence::RawDmaFence;
        use shim::fence_is_signaled as is_sig;
        let slot = stamp_slot!(9, 0x10);
        let ((f1, s1), (f2, s2), (f3, s3)) =
            (ok!(slot.push(true)), ok!(slot.push(true)), ok!(slot.push(true)));
        checks!(slot.fail_entry(s2, EIO), !is_sig(f1.raw()), !is_sig(f2.raw()));
        eqs!(slot.in_flight() => 3, slot.retire_hardirq(s1, 1) => 2);
        checks!(is_sig(f1.raw()), is_sig(f2.raw()), !is_sig(f3.raw()),
            !slot.fail_entry(s3 + 1, EIO));
        eqs!(c4_fence_err(&f1) => 0, c4_fence_err(&f2) => EIO.to_errno(),
            slot.retire_hardirq(s3, 1) => 1, slot.in_flight() => 0);
        let (f4, s4) = ok!(slot.push(true));
        checks!(slot.fail_entry(s4, EIO), is_sig(f4.raw()));
        eqs!(c4_fence_err(&f4) => EIO.to_errno());
        let ((f5, s5), (f6, _)) = (ok!(slot.push(true)), ok!(slot.push(true)));
        checks!(slot.fail_entry(s5 + 1, EIO)); slot.abort_all(ECANCELED);
        eqs!(c4_fence_err(&f5) => ECANCELED.to_errno(), c4_fence_err(&f6) => EIO.to_errno());
    }
    #[test]
    fn test_fw_times_charge_engine_time() {
        use fence::{FwTimes as T, ENGINE_COMPUTE, ENGINE_RENDER, ENGINE_TILING};
        let ((usage, slot), freq) = (c4_usage_slot!(), fence::COMMAND_TIMESTAMP_HZ);
        let ns = |t: u64| (t / freq) * 1_000_000_000 + (t % freq) * 1_000_000_000 / freq;
        let (comp, m5) = ([1000, 1000 + freq], [5000, 5000 + freq / 2, 6000, 6000 + 3 * freq]);
        let (g17p, unset) = ([9000, 9000 + freq / 4], [0u64, 77, 100, 200]);
        let tail = [6000 + 3 * freq - freq / 2, 6000 + 3 * freq + freq / 4];
        for (c, t) in [(true, T::M5Compute(comp)), (false, T::M5Render(m5.as_ptr())),
            (false, T::G17pRender(g17p.as_ptr())), (false, T::M5Render(unset.as_ptr()))] {
            ok!(c4_slot_push(&slot, c, t));
        }
        let (_, s5) = ok!(c4_slot_push(&slot, false, T::G17pRender(tail.as_ptr())));
        eqs!(slot.retire_hardirq(s5, 1) => 5, usage.ns(ENGINE_COMPUTE) => 1_000_000_000,
            usage.ns(ENGINE_TILING) => ns(freq / 2),
            usage.ns(ENGINE_RENDER) => 3_000_000_000 + ns(freq / 4));
    }
    #[test]
    fn test_render_stage_charged_alone() {
        use fence::{FwTimes, ENGINE_RENDER, ENGINE_TILING};
        let (usage, slot) = c4_usage_slot!();
        let ticks = [5000u64, 0, 6000, 6000 + fence::COMMAND_TIMESTAMP_HZ];
        let (_, stamp) = ok!(c4_slot_push(&slot, false, FwTimes::M5Render(ticks.as_ptr())));
        eqs!(slot.retire_hardirq(stamp, 1) => 1, usage.ns(ENGINE_TILING) => 0,
            usage.ns(ENGINE_RENDER) => 1_000_000_000);
    }

    #[test]
    fn test_user_timestamps_per_stage() {
        use fence::FwTimes;
        let ns = |t: u64| shim::counter_to_ns(t, fence::COMMAND_TIMESTAMP_HZ);
        let ord = |c: [u64; 4]| c[0] <= c[1] && c[2] <= c[3] && c[0] <= c[2] && c[1] <= c[3];
        let chk = |r: FwTimes, raw: &[u64; 4], ret: u64, want: [u64; 4]| {
            let g = r.user_ns(Some(raw), ret);
            eqs!(g => want);
            checks!(ord(g));
            g
        };
        let null = core::ptr::null();
        let (ts, fs, fe) = (24_000_000 - 4_800, 24_000_000, 24_002_400);
        let (te, ret, mid) = (fs - 1_200, ns(fe) + 5_000, ns(ts) + 1_000);
        let fb = [ns(fs), ns(fs), ns(fs), ns(fe)];
        for r in [FwTimes::M5Render(null), FwTimes::ClassicRender(null.cast())] {
            let g = chk(r, &[ts, 0, fs, fe], ret, [ns(ts), ns(fs), ns(fs), ns(fe)]);
            eqs!(g[3] - g[2] => 100_000, g[3] - g[0] => 300_000);
            chk(r, &[ts, 0, fs, fe], mid, [ns(ts), mid, ns(fs), ns(fe)]);
            chk(r, &[ts, 0, fs, fe], 0, [ns(ts), ns(ts), ns(fs), ns(fe)]);
            for t in [[0, 0, fs, fe], [fs + 1, 0, fs, fe]] {
                chk(r, &t, ret, fb);
                chk(r, &t, 0, [0, 0, ns(fs), ns(fe)]);
            }
            chk(r, &[fs, ts, fs, fe], ret, fb);
            chk(r, &[ts, te, fs, fe], ret, [ns(ts), ns(te), ns(fs), ns(fe)]);
            for [a, b] in [[0, 0], [fs, 0], [fe, fs]] {
                chk(r, &[ts, te, a, b], ret, [ns(ts), ns(te), ret, ret]);
                chk(r, &[ts, te, a, b], 0, [ns(ts), ns(te), ns(te), ns(te)]);
            }
            for t in [Some([0, 0, 0, 0]), Some([ts, 0, fe, fs]), Some([0, 0, 0, fe]), None] {
                eqs!(r.user_ns(t.as_ref(), ret) => [ret; 4]);
            }
        }
        let g17p = FwTimes::G17pRender(null);
        for (raw, want) in [
            ([fs, fs, fs, fe], fb), ([fe, fe, fe, fs], [ret; 4]), ([0, 0, 0, fe], [ret; 4]),
        ] { eqs!(g17p.user_ns(Some(&raw), ret) => want); }
        for comp in [
            FwTimes::M5Compute([0, 0]), FwTimes::G17pCompute([0, 0]),
            FwTimes::ClassicCompute(null.cast()),
        ] {
            for (raw, want) in [
                ([fs, fe, 0, 0], [ns(fs), ns(fe)]),
                ([0, fe, 0, 0], [ret, ret]), ([fe, fs, 0, 0], [ret, ret]),
            ] { let g = comp.user_ns(Some(&raw), ret); eqs!([g[0], g[1]] => want); }
        }
        eqs!(FwTimes::None.user_ns(None, ret) => [ret; 4]);
    }
    #[test]
    fn test_timestamps_in_ns() {
        let (hz, ghz) = (fence::COMMAND_TIMESTAMP_HZ, 1_000_000_000u64);
        eqs!(
            shim::counter_to_ns(hz, hz) => ghz, shim::counter_to_ns(hz / 24, hz) => 41_666_666,
            shim::counter_to_ns(1_000_000_123, ghz) => 1_000_000_123,
            shim::counter_to_ns(150 * hz, hz) => shim::counter_to_ns(150 * ghz, ghz),
            shim::counter_to_ns(u64::MAX / 2, ghz) => u64::MAX / 2, shim::counter_to_ns(5, 0) => 0,
        );
    }
    #[test]
    fn test_binding_generation() {
        use crate::uat::{binding_wire_generation as wire, next_binding_incarnation as next};
        for (g, w) in [(0, 0), (1, 1), (2, 2), (255, 255), (256, 1), (510, 255), (511, 1)] {
            eqs!(wire(g) => w);
        }
        for m4 in [false, true] {
            eqs!(next(0, false, m4) => 1, next(1, true, m4) => 2, next(255, true, m4) => 256);
        }
        eqs!(next(1, false, true) => 1, next(1, false, false) => 2);
    }
    #[test]
    fn test_asid_generation() {
        for (g, m5, w) in [
            (0, true, 1), (7, true, 8), (255, true, 1), (0, false, 1), (255, false, 0),
        ] { eqs!(crate::uat::next_asid_generation(g, m5) => w); }
    }
    #[test]
    fn test_render_object_ids() {
        let g = ok!(cmd::render_graph_object());
        let ((ta, fs), (ta2, fs2)) =
            (ok!(cmd::render_object_ids(g)), ok!(cmd::render_object_ids(g)));
        eqs!(
            [ta >> 32, fs >> 32, ta2 >> 32] => [u64::from(g); 3],
            ta & 0xffff_ffff => (fs & 0xffff_ffff) + 1, ta2 => fs2 + 1,
        );
        checks!((fs & 0xffff_ffff) > u64::from(g), fs2 > ta, cmd::render_object_ids(0).is_none());
    }
    #[test]
    fn test_wn_share_rule() {
        use crate::queue::{wn_batch_limit, wn_split_before as split};
        eqs!(wn_batch_limit(true) => 8, wn_batch_limit(false) => 4);
        checks!(
            !split(0, 8, true, true), !split(7, 8, false, false), split(8, 8, false, false),
            split(1, 8, true, false), split(1, 8, false, true),
        );
    }
    #[test]
    fn test_ts_barrier_waits_for_the_writer() {
        use kernel::dma_fence::{Fence, RawDmaFence};
        use queue::{ts_barrier, TsBarrier};
        let slot = stamp_slot!(50);
        let push = |ts: bool| {
            let mut prep = Value::value(slot.prepare(false))?;
            let c = if ts {
                Some(Value::value(fence::TsDropNode::new(KVec::new()))?)
            } else { None };
            Value::value(slot.push_full(&mut prep, c, fence::FwTimes::None))
        };
        let same = |a: &Option<Fence>, b: &Fence| a.as_ref().is_some_and(|a| a.raw() == b.raw());
        let waits = |p: bool, w: &[Option<Fence>], f: &Fence| {
            matches!(ts_barrier(p, w), TsBarrier::Wait(x) if x.raw() == f.raw())
        };
        checks!(slot.host_timestamps_writer().is_none());
        let ((_, a), (fb, b), (fc, _)) = (ok!(push(false)), ok!(push(true)), ok!(push(false)));
        let w = slot.host_timestamps_writer();
        checks!(
            same(&w, &fb), same(&slot.latest_pending(), &fc),
            waits(true, core::slice::from_ref(&w), &fb),
            matches!(ts_barrier(false, &[w]), TsBarrier::Pass),
        );
        eqs!(slot.retire_hardirq(a, 0) => 1);
        checks!(same(&slot.host_timestamps_writer(), &fb));
        eqs!(slot.retire_hardirq(b, 0) => 1);
        checks!(
            slot.host_timestamps_writer().is_none(), same(&slot.latest_pending(), &fc),
            matches!(ts_barrier(true, &[None]), TsBarrier::Clear),
        );
        let ((_, d), (fe, e), (ff, _)) = (ok!(push(true)), ok!(push(true)), ok!(push(false)));
        checks!(same(&slot.host_timestamps_writer(), &fe));
        eqs!(slot.retire_hardirq(d, 0) => 2);
        checks!(same(&slot.host_timestamps_writer(), &fe));
        eqs!(slot.retire_hardirq(e, 0) => 1);
        checks!(
            slot.host_timestamps_writer().is_none(),
            waits(true, &[None, Some(fb.clone()), Some(ff.clone())], &ff),
            matches!(ts_barrier(true, &[None, Some(fb), Some(fc)]), TsBarrier::Clear),
        );
        let _ = ok!(push(true));
        slot.abort_all(EIO);
        checks!(slot.host_timestamps_writer().is_none());
        let _ = ok!(push(true));
        let mut parked: KVec<fence::Parked> = KVec::new();
        ok!(parked.reserve(fence::STAMP_RING_SIZE, GFP_KERNEL));
        slot.take_set(&mut parked);
        eqs!(parked.len() => 1);
        checks!(slot.host_timestamps_writer().is_none());
        let (fi, _) = ok!(push(false));
        checks!(same(&slot.host_timestamps_writer(), &fi));
        slot.abort_all(EIO);
        for p in parked.iter() { p.fence.set_error(EIO); p.fence.signal(); }
    }
    #[test]
    fn test_m5_state_frequency() {
        use crate::fw::{pstate_report, state_frequency, PSTATE_GATED, PSTATE_STALE, PSTATE_VALID};
        for (w, want) in [
            ([0x1b, 13, 13], Some(Some(13))), ([0x1b, 13, 12], Some(None)),
            ([0x1b, 0, 0], Some(None)), ([0x1b, 14, 14], Some(None)), ([0x19, 13, 13], None),
        ] { eqs!(pstate_report(w, 13) => want); }
        let (mhz, max, v, s) = (
            &crate::chip::M5_STATE_MHZ[..], 1_620_000_000, PSTATE_VALID << 8, PSTATE_STALE << 8,
        );
        for (raw, want) in [
            (v | 13, Some((Some(max), max))), (v | 1, Some((Some(338_000_000), max))),
            (s | 13, Some((None, max))), (0, Some((None, max))),
            (s | 13 | PSTATE_GATED, Some((Some(0), max))),
        ] { eqs!(state_frequency(mhz, raw) => want); }
        eqs!(state_frequency(&[0; 14], v | 13) => None);
    }
    #[test]
    fn test_m5_compute_record_ticks() {
        use fence::{EngineTime, FwTimes, ENGINE_COMPUTE};
        let freq = fence::COMMAND_TIMESTAMP_HZ;
        let mk = |id| Value::value(kernel::sync::Arc::pin_init(
            fence::StampSlot::new(id, core::ptr::null_mut()), GFP_KERNEL,
        ));
        let push = |slot: &fence::StampSlot, ft: FwTimes, kick: u64| {
            let (_, s) = Value::value(
                slot.push_full(&mut Value::value(slot.prepare(true))?, None, ft),
            )?;
            slot.set_kick(s, kick);
            Some(s)
        };
        let hw = |s: u64| s & 0x00ff_ffff;
        let usage = ok!(kernel::sync::Arc::new(EngineTime::new(), GFP_KERNEL));
        let slot = ok!(mk(33));
        slot.set_usage(usage.clone());
        let (s1, s2) = (
            ok!(push(&slot, FwTimes::M5Compute([0; 2]), 0x100_0000_0005)),
            ok!(push(&slot, FwTimes::M5Compute([0; 2]), 0x100_0000_0006)),
        );
        checks!(slot.awaits_compute_record(hw(s2)));
        slot.note_compute_record(0x7, 10, 20);
        slot.note_compute_record(0x6, 1000 + freq, 1000 + 2 * freq);
        checks!(slot.awaits_compute_record(hw(s2)), !slot.awaits_compute_record(hw(s1) - 1));
        slot.note_compute_record(0x5, 1000, 1000 + freq / 2);
        checks!(!slot.awaits_compute_record(hw(s2)));
        eqs!(slot.retire_hardirq(s2, 1) => 2, usage.ns(ENGINE_COMPUTE) => 1_500_000_000);

        let g17p = ok!(mk(34));
        let s3 = ok!(push(&g17p, FwTimes::G17pCompute([0; 2]), 0x200_0000_0009));
        checks!(g17p.awaits_compute_record(hw(s3)));
        g17p.note_compute_record(0x9, 2000, 2000 + freq);
        checks!(!g17p.awaits_compute_record(hw(s3)));

        let late = ok!(kernel::sync::Arc::new(EngineTime::new(), GFP_KERNEL));
        g17p.set_usage(late.clone());
        let s4 = ok!(push(&g17p, FwTimes::G17pCompute([0; 2]), 0x200_0000_000a));
        eqs!(g17p.retire_hardirq(hw(s4), 1) => 2, late.ns(ENGINE_COMPUTE) => 1_000_000_000);
        for _ in 0..2 {
            g17p.note_compute_record(0xa, 2000 + 2 * freq, 2000 + 2 * freq + freq / 4);
            eqs!(late.ns(ENGINE_COMPUTE) => 1_250_000_000);
        }
    }
    #[test]
    fn test_classic_fw_times_charge_engine_time() {
        use fence::{EngineTime, FwTimes, ENGINE_COMPUTE, ENGINE_RENDER, ENGINE_TILING};
        let freq = fence::COMMAND_TIMESTAMP_HZ;
        let usage = ok!(kernel::sync::Arc::new(EngineTime::new(), GFP_KERNEL));
        let slot = ok!(kernel::sync::Arc::pin_init(
            fence::StampSlot::new(3, core::ptr::null_mut()), GFP_KERNEL,
        ));
        slot.set_usage(usage.clone());
        let (s, e) = (0x1_0000_1000u64, 0x1_0000_1000u64 + 2 * freq);
        let work = [0, s as u32, (s >> 32) as u32, e as u32, (e >> 32) as u32, 0, 0, 0];
        let p = work.as_ptr().cast::<u8>().wrapping_add(4);
        let _ = ok!(slot.push_full(&mut ok!(slot.prepare(true)), None, FwTimes::ClassicCompute(p)));
        let pass: [u64; 6] = [100, 100 + freq, 7, 7, 200 + freq, 200 + 4 * freq];
        let (_, last) = ok!(slot.push_full(
            &mut ok!(slot.prepare(false)), None, FwTimes::ClassicRender(pass.as_ptr().cast()),
        ));
        eqs!(
            slot.retire_hardirq(last, 1) => 2, usage.ns(ENGINE_COMPUTE) => 2_000_000_000,
            usage.ns(ENGINE_TILING) => 1_000_000_000, usage.ns(ENGINE_RENDER) => 3_000_000_000,
        );
    }
    #[test]
    fn test_sksm_event7_decode() {
        use abi::SksmEvent7 as Ev;
        let fault = [1, 2, 0x39, 0x300, 0xffff_fc00, 1];
        eqs!(
            abi::decode_sksm_event7(&fault, false) => Ev::ComputeFault { qid: 0x39, stamp: 0x300 },
            abi::decode_sksm_event7(&fault, true) =>
                Ev::ChannelError { class: 1, engine: abi::ENGINE_COMPUTE, qid: 0x39, stamp: 0x300 },
            abi::decode_sksm_event7(&[0, 1, 46, 0x301], true) =>
                Ev::ChannelError { class: 0, engine: 1, qid: 46, stamp: 0x301 },
        );
        for (w, m5) in [
            (&[1u32, 2, 128, 0x300][..], false), (&[1, 2, 128, 0x300][..], true),
            (&[1, 2][..], false), (&[1, 2][..], true), (&[1, 2, 9, 0x301][..], false),
            (&[5, 0, 1, 0x301][..], true), (&[0, 3, 1, 0x301][..], true),
        ] { eqs!(abi::decode_sksm_event7(w, m5) => Ev::Unknown); }
    }

    fn render_target(
        w: u32, h: u32, layers: u16, utile: u8, few: bool,
    ) -> uapi::drm_aurora_pkt_render {
        uapi::drm_aurora_pkt_render {
            width_px: w, height_px: h, layers, samples: 1,
            utile_width_px: utile, utile_height_px: utile,
            render_flags: u32::from(few)
                * uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_FEW_PRIMITIVES,
            ..Default::default()
        }
    }
    #[test]
    fn test_sksm_target_layout() {
        use target::{SksmTargetLayout as Lay, TpcGeometry, DEFAULT_RECORD_STRIDE, M5_SEGMENTS};
        for (w, h, layers, utile, u) in [
            (2976u32, 1872u32, 1u16, 16u8, 1536u64), (3840, 2160, 1, 16, 2560),
            (4096, 4096, 1, 16, 4096), (4096, 4096, 4, 32, 4096), (8192, 8192, 1, 32, 4096),
            (16384, 16384, 1, 32, 16384), (16384, 16384, 32, 32, 524288),
        ] {
            let l = Lay::new(&render_target(w, h, layers, utile, false), 2);
            eqs!(
                l.tilemap => 80 * u, l.tpc => 128 * 2 * u, l.segment => l.tilemap,
                l.layer_off => target::align_up(80 * u, 0x1000),
                l.heap_off => l.layer_off + if layers > 1 { 0x100 } else { 0 },
                l.record => l.heap_off + 0x200,
            );
        }
        let swap = Lay::new(&render_target(2976, 1872, 1, 16, false), 2);
        let uhd = Lay::new(&render_target(3840, 2160, 1, 16, false), 2);
        let few = Lay::new(&render_target(3840, 2160, 1, 16, true), 2);
        let max = Lay::new(&render_target(u32::MAX, u32::MAX, u16::MAX, 16, false), 8);
        let (m5, g17p) = (TpcGeometry::default_for(true), TpcGeometry::default_for(false));
        eqs!(
            (swap.tilemap, swap.record, swap.tpc) => (0x1_e000, 0x1_e200, 0x6_0000),
            (few.segment, few.tpc) => (0, uhd.tpc),
            Lay::new(&render_target(3840, 2160, 1, 16, false), 1).segment => 0,
            (max.tilemap, max.tpc, max.record) => (u64::MAX, u64::MAX, u64::MAX),
            m5.bytes(true) => 0xa4_0000, g17p.bytes(false) => 0x20_0000,
            m5.gtp_va(0x10_0250_0000, true) => [
                0x10_0250_0000, 0x10_0270_0000, 0x10_02f0_0000, 0,
                0x10_02f0_4000, 0x10_02f0_8000, 0x10_02f0_c000, 0x10_02f1_0000,
            ],
            g17p.gtp_va(0x10_0250_0000, false) => [0x10_0250_0000, 0, 0, 0, 0, 0, 0, 0],
        );
        checks!(
            m5.holds(&swap, true), g17p.holds(&swap, false),
            uhd.record > DEFAULT_RECORD_STRIDE, !m5.holds(&max, true),
        );
        let (pages, gtp, end) =
            ((16u64 * 0x8_0000).div_ceil(0x8000), m5.gtp_va(0, true), m5.bytes(true));
        for k in [2u64, 4, 8] {
            for (i, sz, al) in [
                (2usize, 0x100 * M5_SEGMENTS, 0x100u64), (4, k * 0x300 + 0x680, 0x40),
                (5, k * 0x5c0, 0x40), (6, (pages.div_ceil(0x1800) + 1) * 8 * M5_SEGMENTS, 0x80),
                (7, 0x80, 0x40),
            ] {
                let next = ok!(gtp.get(i + 1..)).iter().copied().find(|&v| v != 0).unwrap_or(end);
                let base = *ok!(gtp.get(i));
                eqs!(base % al => 0);
                checks!(base + sz <= next);
            }
        }
    }
    #[test]
    fn test_m5_record_clear_range() {
        let layout = target::SksmTargetLayout::new(&render_target(32, 32, 1, 32, false), 2);
        for (m5, slot, stride, bytes, want) in [
            (true, 1, 0x8000, 0xc000, Some(0x8000..0xc000)),
            (false, 1, 0x8000, 0xc000, Some(0x8000..0x9200)), (true, 1, 0x8000, 0xbfff, None),
            (true, 0, 0x2000, 0x8000, None), (true, usize::MAX, 0x4000, usize::MAX, None),
        ] { eqs!(layout.clear_range(m5, slot, stride, bytes) => want); }
    }
    #[test]
    fn test_sksm_target_growth() {
        use target::{
            plan_growth, stamp_passed, target_arena_end, target_arena_start, Growth,
            SksmTargetLayout, TpcGeometry, VaArena, DEFAULT_RECORD_STRIDE as DEF,
        };
        let (m5_a, neo_a) = (
            target_arena_end(true, false) - target_arena_start(true, false),
            target_arena_end(false, false) - target_arena_start(false, false),
        );
        eqs!((m5_a, neo_a) => (0x7e00_0000, 0x3e00_0000));
        eqs!(target_arena_end(true, true) - target_arena_start(true, true) => 0x1200_0000);
        let (dm, dn) = (TpcGeometry::default_for(true), TpcGeometry::default_for(false));
        let lay = |w, h, l, u, c| SksmTargetLayout::new(&render_target(w, h, l, u, false), c);
        let geo = |tpc, segment| TpcGeometry { tpc, segment };
        let gr = |s, g| Growth { stride: Some(s), geometry: g };
        let pm = |s, g: &TpcGeometry, l: &SksmTargetLayout| plan_growth(s, g, l, true, m5_a);
        let pn = |l: &SksmTargetLayout| plan_growth(DEF, &dn, l, false, neo_a);

        let (swap, uhd) = (lay(2976, 1872, 1, 16, 2), lay(3840, 2160, 1, 16, 2));
        let (casc, big) = (lay(4096, 4096, 4, 32, 2), lay(16384, 16384, 1, 32, 2));
        let (grown, layered) = (geo(0x20_0000, 0x3_2000), lay(16384, 16384, 2, 16, 2));
        let (g_uhd, g_big) = (ok!(pm(DEF, &dm, &uhd)), ok!(pm(DEF, &dm, &big)));
        eqs!(
            swap.record_stride() => DEF, pm(DEF, &dm, &swap) => Ok(Growth::default()),
            pn(&swap) => Ok(Growth::default()), g_uhd => gr(0x3_4000, Some(grown)),
            g_uhd.bytes(true) => 64 * 0x3_4000 + 0xec_0000, pn(&uhd) => Ok(gr(0x3_4000, None)),
            pm(0x3_4000, &grown, &swap) => Ok(Growth::default()),
            (casc.record, casc.tpc) => (0x5_0300, 0x10_0000),
            pm(0x3_4000, &grown, &casc) => Ok(gr(0x5_4000, Some(geo(0x20_0000, 0x5_0000)))),
            g_big.geometry => Some(geo(0x40_0000, 0x14_0000)),
            pn(&lay(16384, 16384, 1, 16, 1)) => Ok(gr(0x50_4000, Some(geo(0x80_0000, 0)))),
            pn(&layered) => Err(E2BIG),
            pm(DEF, &dm, &lay(16384, 16384, 2048, 16, 2)) => Err(E2BIG),
            pm(DEF, &dm, &lay(16384, 16384, 32, 32, 2)) => Err(E2BIG),
        );
        checks!(g_big.bytes(true) < m5_a, pm(DEF, &dm, &layered).is_ok());

        let (pg, base) = (chip::PAGE_SIZE as u64, target_arena_start(true, false));
        let mut wins = [
            VaArena::new(base, target_arena_end(true, false)),
            VaArena::new(base, target_arena_end(true, false)),
        ];
        for w in wins.iter_mut() {
            eqs!(w.alloc(g_big.bytes(true), pg) => Ok(base), w.alloc(m5_a, pg) => Err(ENOMEM));
        }
        let sp = |r, t| stamp_passed(r, t, false);
        checks!(
            sp(0x100, 0x100), sp(0x200, 0x100), !sp(0x100, 0x200),
            sp(0x100, 0xffff_ff00), !sp(0xffff_ff00, 0x100),
        );
        let mut a = VaArena::new(base, base + 0x10_0000);
        eqs!(a.bytes() => 0x10_0000);
        let (x, y, z) = (
            ok!(a.alloc(0x1_0000, pg)), ok!(a.alloc(0x2_0000, pg)), ok!(a.alloc(0x1_0000, pg)),
        );
        eqs!(
            (x, y, z) => (base, base + 0x1_0000, base + 0x3_0000),
            a.alloc(0x10_0000, pg) => Err(ENOMEM), a.alloc(0x3000, pg) => Err(EINVAL),
        );
        a.free(y);
        eqs!(
            a.largest_free() => 0xc_0000, a.alloc(0x8000, pg) => Ok(base + 0x1_0000),
            a.alloc(0x2_0000, pg) => Ok(base + 0x4_0000),
            a.alloc(0x1_8000, pg) => Ok(base + 0x1_8000),
        );
        for r in [x, z, base + 0x1_0000, base + 0x4_0000, base + 0x1_8000] { a.free(r); }
        eqs!(a.largest_free() => 0x10_0000);
        let (p, q) = (ok!(a.alloc(pg, pg)), ok!(a.alloc(0x2_8000, 0x8000)));
        eqs!(
            (p, q) => (base, base + 0x8000), a.alloc(pg, pg) => Ok(base + pg),
            a.alloc(pg, 3 * pg) => Err(EINVAL), a.alloc(pg, pg / 2) => Err(EINVAL),
            a.alloc(pg, 0x20_0000) => Err(ENOMEM),
        );
        for r in [p, q, base + pg] { a.free(r); }
        eqs!(a.largest_free() => 0x10_0000);
        let (neo, m5) = (ok!(chip::lookup_by_id(0x8140)), ok!(chip::lookup_by_id(0x6050)));
        for (c, s, e, want) in [
            (neo, 0x10_7fff_c000, 0x10_8000_0000, true),
            (neo, 0x10_8000_0000, 0x10_8000_4000, false),
            (m5, 0x10_ffff_c000, 0x11_0000_0000, true),
            (m5, 0x11_0000_0000, 0x11_0000_4000, false),
        ] { eqs!(vm::Vm::va_overlaps_reserved(c, 0x70_0000_0000, 0x71_0000_0000, s, e) => want); }
    }

    fn put_pod<T: Copy>(buf: &mut [u8], off: usize, value: &T) -> usize {
        let n = core::mem::size_of::<T>();
        assert!(off + n <= buf.len());
        // SAFETY: `T` is a plain-old-data UAPI struct and `off + n <= buf.len()`.
        unsafe {
            core::ptr::copy_nonoverlapping(
                core::ptr::from_ref::<T>(value).cast::<u8>(), buf.as_mut_ptr().add(off), n,
            );
        }
        off + n
    }
    fn program(
        primary: u32, secondary: u32, linked: u32, minimum: u32, tg: u32, threads: u32,
    ) -> uapi::drm_aurora_compute_program {
        uapi::drm_aurora_compute_program {
            primary_bytes: primary, secondary_bytes: secondary, linked_bytes: linked,
            minimum_primary_bytes: minimum, threadgroup_bytes: tg, threads, flags: 0, pad: 0,
        }
    }
    fn compute_resources_packet(
        buf: &mut [u8], progs: &[uapi::drm_aurora_compute_program],
        edit: impl FnOnce(&mut uapi::drm_aurora_sub_hdr),
    ) -> usize {
        use core::mem::{size_of, size_of_val};
        let sub_b = size_of::<uapi::drm_aurora_sub_hdr>() + size_of_val(progs);
        let tot = size_of::<uapi::drm_aurora_pkt_hdr>()
            + size_of::<uapi::drm_aurora_pkt_compute>() + sub_b;
        ok!(buf.get_mut(..tot)).fill(0);
        let hdr = uapi::drm_aurora_pkt_hdr {
            type_: uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16,
            flags: 0, size_bytes: tot as u32,
        };
        let body = uapi::drm_aurora_pkt_compute {
            cdm_ctrl_stream_base: 0x40_0000_4000, cdm_ctrl_stream_end: 0x40_0000_8000,
            ..Default::default()
        };
        let mut sub = uapi::drm_aurora_sub_hdr {
            type_: uapi::drm_aurora_sub_type_DRM_AURORA_SUB_RESOURCES as u16,
            count: progs.len() as u16, size_bytes: sub_b as u32,
        };
        edit(&mut sub);
        let mut off = put_pod(buf, 0, &hdr);
        off = put_pod(buf, off, &body);
        off = put_pod(buf, off, &sub);
        for p in progs { off = put_pod(buf, off, p); }
        off
    }
    fn rprog(
        stage: u32, primary: u32, aux: u32, tg: u32, ib: u32, flags: u32,
    ) -> uapi::drm_aurora_render_program {
        uapi::drm_aurora_render_program {
            stage, primary_bytes: primary, secondary_bytes: 0, linked_bytes: 0,
            minimum_primary_bytes: 0, auxiliary_count: aux, threadgroup_bytes: tg,
            imageblock_bytes: ib, multisample_bytes: 0, flags,
        }
    }
    #[test]
    fn test_m5_render_plan() {
        use resources::{FragmentStorage, PoolGeometry, RenderProgram, StagePlan, TileStorage};
        let (mib, stg) = (|n: u64| n << 20, |f, p| StagePlan { resource_flags: f, ptc_max: p });
        let fits = |b, n| {
            let g = PoolGeometry::g17s(b, n)?;
            queue::m5_render_pool_fits(&g)
        };
        let policy = ok!(j714s_policy());
        let empty = ok!(policy.plan_render(core::iter::empty(), 2));
        let max = ok!(resources::M5Policy::new(&chip::M5_J716C, &[0x3ff; 4], 10));
        let max_e = ok!(max.plan_render(core::iter::empty(), 2));
        eqs!(
            empty.stages => [stg(0x54b, 122), stg(0x54b, 122)],
            (empty.minimum_bytes, empty.ideal_bytes) => (mib(44), mib(72)),
            (max_e.minimum_bytes, max_e.ideal_bytes) => (mib(88), mib(144)),
            fits(&chip::M5_J716C, 1024) => Err(ENOMEM),
        );
        checks!(
            fits(&chip::M5_J714, 18).is_ok(), fits(&chip::M5_J714, 1024).is_ok(),
            fits(&chip::M5_J716C, 18).is_ok(),
        );
        let vtx = |p, s| Ok(RenderProgram::Vertex(FragmentStorage {
            primary_bytes: p, secondary_bytes: s, ..Default::default()
        }));
        let frag = |p, tg, ib, ms, aux| Ok(RenderProgram::Fragment(
            FragmentStorage { primary_bytes: p, auxiliary_count: aux, ..Default::default() },
            TileStorage { threadgroup_bytes: tg, imageblock_bytes: ib, multisample_bytes: ms },
        ));
        let plan = ok!(policy.plan_render([vtx(4096, 64), frag(256, 0, 8, 0, 0)].into_iter(), 2));
        let hvy = ok!(policy.plan_render(
            [vtx(16384, 0), frag(2048, 4096, 128, 512, 3)].into_iter(), 2,
        ));
        eqs!(
            plan.stages => [stg(0x4_0d4b, 512), stg(0x100_054b, 173)],
            (plan.minimum_bytes, plan.ideal_bytes) => (mib(44), mib(324)),
            hvy.stages => [stg(0x254b, 512), stg(0x1_0140_094b, 512)],
            (hvy.minimum_bytes, hvy.ideal_bytes) => (mib(48), mib(1040)),
        );
        for (st, aux, fl, ok_v) in [
            (0, 0, 0, true), (1, 2, 0, true), (0, 2, 0, false), (2, 0, 0, false), (1, 0, 1, false),
        ] { eqs!(RenderProgram::from_uapi(&rprog(st, 64, aux, 0, 0, fl)).is_ok() => ok_v); }
    }
    #[test]
    fn test_m5_render_programs_v2() {
        use resources::{RenderProgram, MESH_CLASS_MESH, MESH_CLASS_NONE, MESH_CLASS_TASK};
        let mesh = uapi::drm_aurora_render_program_flags_DRM_AURORA_RENDER_PROGRAM_MESH;
        let obj = uapi::drm_aurora_render_program_flags_DRM_AURORA_RENDER_PROGRAM_OBJECT;
        let task = uapi::drm_aurora_render_program_flags_DRM_AURORA_RENDER_PROGRAM_TASK;
        let entry = |st, threads, usage_flags, tg, ib| uapi::drm_aurora_render_program_v2 {
            legacy: rprog(st, 256, 0, tg, ib, 0), threads, usage_flags,
        };
        let class = |e| RenderProgram::from_uapi_v2(&e).map(|(_, c)| c);
        for (e, want) in [
            (entry(0, 0, 0, 0, 0), Ok(MESH_CLASS_NONE)),
            (entry(1, 0, 0, 0, 64), Ok(MESH_CLASS_NONE)),
            (entry(0, 32, mesh, 0x4000, 0), Ok(MESH_CLASS_MESH)),
            (entry(0, 3, obj, 0, 0), Ok(MESH_CLASS_MESH)),
            (entry(0, 64, obj | task, 0, 0), Ok(MESH_CLASS_TASK)),
        ] { eqs!(class(e) => want); }
        for bad in [
            entry(0, 32, mesh | obj, 0, 0), entry(0, 32, task, 0, 0),
            entry(0, 32, mesh | task, 0, 0), entry(0, 32, mesh | 1, 0, 0),
            entry(0, 32, 1 << 4, 0, 0), entry(1, 32, mesh, 0, 0), entry(0, 0, mesh, 0, 0),
            entry(0, 32, 0, 0, 0), entry(0, 32, mesh, 0, 64), entry(0, 0, 0, 0x100, 0),
        ] { eqs!(class(bad) => Err(EINVAL)); }
        let policy = ok!(j714s_policy());
        let empty = ok!(policy.plan_render(core::iter::empty(), 2));
        let (staged, _) = ok!(RenderProgram::from_uapi_v2(&entry(0, 128, mesh, 0x1_0000, 0)));
        let plan = ok!(policy.plan_render([Ok(staged)].into_iter(), 2));
        eqs!(
            (plan.stages[0].resource_flags >> 22) & 3 => 1,
            (empty.stages[0].resource_flags >> 22) & 3 => 0,
            plan.stages[1] => empty.stages[1], plan.mesh_class => MESH_CLASS_NONE,
        );
        checks!(plan.ideal_bytes >= empty.ideal_bytes);
    }

    fn j714s_policy() -> Option<resources::M5Policy> {
        Value::value(resources::M5Policy::new(&chip::M5_J714, &[0x3ff, 0x3ff], 10))
    }
    fn plan_of(
        policy: &resources::M5Policy, progs: &[[u32; 6]], priority: u8,
    ) -> Result<resources::ComputePlan> {
        let mut demand = policy.demand();
        for p in progs {
            demand.include_compute(resources::ComputeStorage {
                primary_bytes: p[0], secondary_bytes: p[1], linked_bytes: p[2],
                minimum_primary_bytes: p[3], threadgroup_bytes: p[4], threads: p[5],
            })?;
        }
        policy.plan(&demand, priority, 0, 0)
    }
    #[test]
    fn test_m5_compute_plan_matches_stock_policy() {
        use resources::{M5Policy, PoolGeometry, DEFAULT_POOL_BLOCKS as DEF_B};
        let policy = ok!(j714s_policy());
        let (p0, p1) = ([[0, 0, 0, 0, 0, 64]], [[0, 0, 0, 0, 32768, 1024]]);
        let (p2, p3) = ([[256, 0, 0, 0, 0, 64]], [[2048, 0, 0, 0, 0, 1024]]);
        let p4 = [[0, 0, 0, 0, 0, 64], [512, 128, 64, 256, 16384, 256]];
        for (progs, prio, min, ideal, blks, fl, press, rpol) in [
            (&p0[..], 2u8, 0x180_0000u64, 0x380_0000u64, 14usize, 0x54bu64, 245, 0xf5_0040_0020u64),
            (&p1[..], 2, 0x200_0000, 0x380_0000, 14, 0x40054b, 258, 0x102_0040_0020),
            (&p2[..], 2, 0x180_0000, 0x480_0000, 18, 0x54b, 341, 0x155_0040_0020),
            (&p3[..], 2, 0x4c0_0000, 0xb00_0000, 44, 0x94b, 512, 0x200_0040_0020),
            (&p4[..], 2, 0x1c0_0000, 0x400_0000, 16, 0x44054b, 307, 0x133_0040_0020),
            (&p3[..], 0, 0x540_0000, 0xb80_0000, 46, 0x94b, 512, 0x200_0040_0020),
        ] {
            let p = ok!(plan_of(&policy, progs, prio));
            eqs!(
                p.minimum_bytes => min, p.ideal_bytes => ideal, p.geometry.blocks => blks,
                p.geometry.directory_entries => 0x10_0000,
                p.geometry.pages as usize => blks * 0x400,
                p.geometry.directory_bytes => 0x80_0000, p.geometry.freelist_bytes => 0x4000,
                p.resource_control() => fl, p.pressure => press, p.resource_policy() => rpol,
            );
        }
        let empty = ok!(plan_of(&policy, &p0, 2));
        let p16 = ok!(M5Policy::new(&chip::M5_J714, &[0xff, 0xff], 10));
        let q = ok!(plan_of(&p16, &[[1024, 0, 0, 0, 0, 256]], 2));
        eqs!(
            empty.resource_control() => resources::DEFAULT_RESOURCE_CONTROL,
            empty.resource_policy() => resources::DEFAULT_RESOURCE_POLICY,
            (q.minimum_bytes, q.ideal_bytes, q.geometry.blocks) => (0x180_0000, 0x5c0_0000, 23),
            (q.resource_control(), q.pressure) => (0x54b, 512),
            plan_of(&policy, &p0, 4).err() => Some(EINVAL),
            policy.plan(&policy.demand(), 2, 0, 0).err() => Some(EINVAL),
        );
        for bad in [
            [0x80_0000, 0, 0, 0, 0, 64], [0, 0, 0, 0, 114689, 32], [0, 0, 0, 0, 0, 0],
            [0, 0, 0, 0, 0, 4097], [0, 0x8000, 0, 0, 0, 64], [u32::MAX, 0, u32::MAX, 0, 0, 64],
        ] { eqs!(plan_of(&policy, &[bad], 2).err() => Some(EINVAL)); }
        let (j714, j716c, ultra) = (&chip::M5_J714, &chip::M5_J716C, &chip::M5_J775D);
        checks!(
            M5Policy::new(j714, &[], 10).is_err(), M5Policy::new(j714, &[0, 0], 10).is_err(),
            M5Policy::new(j714, &[0x3ff, 0x3ff], 4).is_err(),
            PoolGeometry::g17s(j714, 0).is_err(), PoolGeometry::g17s(j714, 0x401).is_err(),
            PoolGeometry::g17s(j716c, 0x401).is_err(),
        );
        let arena = vm::M5_CANONICAL_RESV_END - target::M5_POOL_ARENA_START;
        let bof = |b, n| ok!(ok!(PoolGeometry::g17s(b, n)).backing_bytes());
        let (full_pro, full_max, def_u) = (bof(j714, 0x400), bof(j716c, 0x400), bof(ultra, DEF_B));
        eqs!(
            full_pro => 0x80_0000 + 0x4000 + 0x1_0000_0000,
            full_max => 0x100_0000 + 0x4000 + 0x2_0000_0000,
            bof(j714, DEF_B) => 0x80_0000 + 0x4000 + 8 * 0x40_0000,
            bof(j716c, DEF_B) => 0x100_0000 + 0x4000 + 8 * 0x80_0000,
            def_u => 0x3f_f000 * 8 + 0x4000 + 8 * 0x100_0000,
            queue::SksmComputeLayout::new(true, 32).pinned_bytes() => bof(chip::m5_board(), DEF_B),
        );
        checks!(
            full_pro as u64 * 8 <= arena, full_max as u64 * 4 <= arena,
            def_u as u64 <= crate::target::M5_DEFAULT_POOL_SLOT,
        );
        for board in [j714, j716c] {
            for blks in [1usize, 4, 8, 14, 40, 93] {
                let lay = queue::SksmPoolLayout::m5_with_blocks(board, false, 0x84_0000_0000, blks);
                let geo = ok!(PoolGeometry::g17s(board, blks));
                eqs!(
                    lay.total => ok!(geo.backing_bytes()), lay.blocks => geo.blocks,
                    lay.table_bytes => geo.directory_bytes + geo.freelist_bytes,
                );
            }
        }
    }
    #[test]
    fn test_m5_compute_resources_decode() {
        use core::mem::size_of;
        let policy = ok!(j714s_policy());
        let res = ring::PlanResources {
            policy: &policy, priority: 2, render: true, render_v2: false,
        };
        let dec = |b: &[u8], r: Option<&ring::PlanResources<'_>>| {
            ring::decode_packet(b, &ring::RenderLimits::KUNIT, r)
        };
        let mixed = [program(0, 0, 0, 0, 0, 64), program(512, 128, 64, 256, 16384, 256)];
        let mut buf = kbuf!(uapi::DRM_AURORA_MAX_PKT_BYTES as usize);

        let n = compute_resources_packet(&mut buf, &mixed, |_| {});
        let cmd = ok!(dec(ok!(buf.get(..n)), Some(&res)));
        let want_c =
            ok!(plan_of(&policy, &[[0, 0, 0, 0, 0, 64], [512, 128, 64, 256, 16384, 256]], 2));
        checks!(cmd.has_resources);
        eqs!(cmd.compute_plan => want_c, dec(ok!(buf.get(..n)), None).err() => Some(EOPNOTSUPP));
        for cnt in [1u16, 0, 3] {
            let n = compute_resources_packet(&mut buf, &mixed, |h| h.count = cnt);
            eqs!(dec(ok!(buf.get(..n)), Some(&res)).err() => Some(EINVAL));
        }
        let (mut flagged, mut padded) = (mixed, mixed);
        flagged[1].flags = 1;
        padded[0].pad = 1;
        for bad in [
            &flagged[..], &padded[..], &[program(0, 0, 0, 0, 0, 0)][..],
            &[program(0x80_0000, 0, 0, 0, 0, 64)][..],
        ] {
            let n = compute_resources_packet(&mut buf, bad, |_| {});
            eqs!(dec(ok!(buf.get(..n)), Some(&res)).err() => Some(EINVAL));
        }
        let n = compute_resources_packet(&mut buf, &mixed, |h| h.size_bytes += 8);
        ok!(buf.get_mut(4..8)).copy_from_slice(&((n + 8) as u32).to_le_bytes());
        ok!(buf.get_mut(n..n + 8)).fill(0);
        eqs!(dec(ok!(buf.get(..n + 8)), Some(&res)).err() => Some(EINVAL));

        let n = compute_resources_packet(&mut buf, &mixed[..1], |_| {});
        let ssz = size_of::<uapi::drm_aurora_sub_hdr>();
        let sub_len = ssz + size_of::<uapi::drm_aurora_compute_program>();
        let (head, tail) = buf.split_at_mut(n);
        ok!(tail.get_mut(..sub_len)).copy_from_slice(ok!(head.get(n - sub_len..n)));
        ok!(buf.get_mut(4..8)).copy_from_slice(&((n + sub_len) as u32).to_le_bytes());
        eqs!(dec(ok!(buf.get(..n + sub_len)), Some(&res)).err() => Some(EINVAL));

        let hdr_sz = size_of::<uapi::drm_aurora_pkt_hdr>()
            + size_of::<uapi::drm_aurora_pkt_render>();
        let render = uapi::drm_aurora_pkt_render {
            width_px: 64, height_px: 64, layers: 1, samples: 1, sample_size_bytes: 8,
            utile_width_px: 32, utile_height_px: 32,
            vdm_ctrl_stream_base: 0x10_1000_0000, isp_scissor_base: 0x10_1000_1000,
            ..Default::default()
        };
        let rpkt = |b: &mut [u8], sub_ty: u16, ent: &[u8], count: u16| {
            let sub_b = ssz + ent.len();
            let rhdr = uapi::drm_aurora_pkt_hdr {
                type_: uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER as u16,
                flags: 0, size_bytes: (hdr_sz + sub_b) as u32,
            };
            let sub = uapi::drm_aurora_sub_hdr { type_: sub_ty, count, size_bytes: sub_b as u32 };
            b.fill(0);
            let mut off = put_pod(b, 0, &rhdr);
            off = put_pod(b, off, &render);
            off = put_pod(b, off, &sub);
            ok!(b.get_mut(off..off + ent.len())).copy_from_slice(ent);
            off + ent.len()
        };
        let sub_res = uapi::drm_aurora_sub_type_DRM_AURORA_SUB_RESOURCES as u16;
        let sub_v2 = uapi::drm_aurora_sub_type_DRM_AURORA_SUB_RENDER_PROGRAMS_V2 as u16;
        let entry = |stage, aux| uapi::drm_aurora_render_program {
            secondary_bytes: 128, linked_bytes: 64, minimum_primary_bytes: 256,
            ..rprog(stage, 512, aux, 0, if stage == 1 { 128 } else { 0 }, 0)
        };
        let entries = [entry(0, 0), entry(1, 2)];
        const R1_SZ: usize = size_of::<uapi::drm_aurora_render_program>();
        let mut bytes = [0u8; 2 * R1_SZ];
        let o0 = put_pod(&mut bytes, 0, &entries[0]);
        put_pod(&mut bytes, o0, &entries[1]);
        let n = rpkt(&mut buf, sub_res, &bytes, 2);
        let cmd = ok!(dec(ok!(buf.get(..n)), Some(&res)));
        let want_r1 = ok!(policy.plan_render(
            entries.iter().map(resources::RenderProgram::from_uapi), 2,
        ));
        let comp_only = ring::PlanResources { render: false, ..res };
        checks!(cmd.has_resources);
        eqs!(
            cmd.render_plan => want_r1,
            dec(ok!(buf.get(..n)), Some(&comp_only)).err() => Some(EOPNOTSUPP),
            dec(ok!(buf.get(..n)), None).err() => Some(EOPNOTSUPP),
        );
        let mut cb = [0u8; size_of::<uapi::drm_aurora_compute_program>()];
        put_pod(&mut cb, 0, &program(0, 0, 0, 0, 0, 64));
        let mut br = [0u8; R1_SZ];
        put_pod(&mut br, 0, &entry(2, 0));
        for (sl, cnt) in [
            (&bytes[..], 1u16), (&bytes[..], 3), (&[][..], 0), (&cb[..], 1), (&br[..], 1),
        ] {
            let n = rpkt(&mut buf, sub_res, sl, cnt);
            eqs!(dec(ok!(buf.get(..n)), Some(&res)).err() => Some(EINVAL));
        }

        let mesh_f = uapi::drm_aurora_render_program_flags_DRM_AURORA_RENDER_PROGRAM_MESH;
        let obj_f = uapi::drm_aurora_render_program_flags_DRM_AURORA_RENDER_PROGRAM_OBJECT;
        let task_f = uapi::drm_aurora_render_program_flags_DRM_AURORA_RENDER_PROGRAM_TASK;
        let v2 = |legacy, threads, usage_flags| uapi::drm_aurora_render_program_v2 {
            legacy, threads, usage_flags,
        };
        let staged = uapi::drm_aurora_render_program { threadgroup_bytes: 0x4000, ..entry(0, 0) };
        let entries_v2 = [
            v2(entries[0], 0, 0), v2(entries[1], 0, 0),
            v2(staged, 64, mesh_f), v2(staged, 32, obj_f | task_f),
        ];
        const V2_SZ: usize = size_of::<uapi::drm_aurora_render_program_v2>();
        let mut bytes_v2 = [0u8; 4 * V2_SZ];
        for (i, e) in entries_v2.iter().enumerate() { put_pod(&mut bytes_v2, i * V2_SZ, e); }
        let res_v2 = ring::PlanResources { render_v2: true, ..res };
        let n = rpkt(&mut buf, sub_v2, &bytes_v2, 4);
        let cmd = ok!(dec(ok!(buf.get(..n)), Some(&res_v2)));
        let want_v2 = ok!(policy.plan_render(
            entries_v2.iter().map(|e| resources::RenderProgram::from_uapi_v2(e).map(|(p, _)| p)),
            2,
        ));
        checks!(cmd.has_resources);
        eqs!(
            cmd.render_plan.mesh_class => resources::MESH_CLASS_TASK,
            cmd.render_plan =>
                resources::RenderPlan { mesh_class: resources::MESH_CLASS_TASK, ..want_v2 },
        );
        let n2 = rpkt(&mut buf, sub_v2, &bytes_v2[..2 * V2_SZ], 2);
        eqs!(
            ok!(dec(ok!(buf.get(..n2)), Some(&res_v2))).render_plan => want_r1,
            dec(ok!(buf.get(..n2)), Some(&res)).err() => Some(EOPNOTSUPP),
        );
        let n3 = rpkt(&mut buf, sub_v2, &bytes_v2[..3 * V2_SZ], 3);
        eqs!(
            ok!(dec(ok!(buf.get(..n3)), Some(&res_v2))).render_plan.mesh_class
                => resources::MESH_CLASS_MESH
        );
        let nb = rpkt(&mut buf, sub_v2, &bytes, 2);
        eqs!(dec(ok!(buf.get(..nb)), Some(&res_v2)).err() => Some(EINVAL));

        eqs!(ring::MAX_COMPUTE_PROGRAMS => 509);
        let mut many: KVec<uapi::drm_aurora_compute_program> = KVec::new();
        for i in 0..ring::MAX_COMPUTE_PROGRAMS as u32 {
            ok!(many.push(program(i * 16, 0, 0, 0, 0, 64), GFP_KERNEL));
        }
        let n = compute_resources_packet(&mut buf, &many, |_| {});
        checks!(n <= uapi::DRM_AURORA_MAX_PKT_BYTES as usize, n > 512);
        let ring_bytes = 2 * uapi::DRM_AURORA_MAX_PKT_BYTES as usize;
        let mut ring_mem = kbuf!(ring_bytes);
        ok!(ring_mem.get_mut(..n)).copy_from_slice(ok!(buf.get(..n)));
        let (mut cons, mut pkt_buf) = (0u32, kbuf!(ring::MAX_PKT_BYTES as usize));
        let (cmd, is_nop) = ok!(ok!(ring::read_next(
            ring::RingView::from_slice(&ring_mem), ring_bytes as u32 - 1, &mut cons, n as u32,
            &mut pkt_buf, &ring::RenderLimits::KUNIT, Some(&res),
        )));
        let last = (ring::MAX_COMPUTE_PROGRAMS as u32 - 1) * 16;
        checks!(!is_nop, cmd.has_resources);
        eqs!(cmd.compute_plan => ok!(plan_of(&policy, &[[last, 0, 0, 0, 0, 64]], 2)));

        ok!(many.push(program(0, 0, 0, 0, 0, 64), GFP_KERNEL));
        let mut big = kbuf!(ring_bytes);
        let n = compute_resources_packet(&mut big, &many, |_| {});
        checks!(n > uapi::DRM_AURORA_MAX_PKT_BYTES as usize);
        eqs!(dec(ok!(big.get(..n)), Some(&res)).err() => Some(EINVAL));
    }
    #[test]
    fn test_keep_plan_empty_kick() {
        use queue::{KeepPlan, KeepReason, LANE_COMPUTE, LANE_RENDER};
        let why = (KeepReason::Waits, 0);
        let mut empty = KeepPlan::new([true, true]);
        ok!(empty.ensure_part(why));
        let part = ok!(empty.parts.first());
        eqs!(empty.parts.len() => 1, part.lane => LANE_RENDER);
        checks!(part.cmds.is_empty(), part.after.is_none());
        let mut work = KeepPlan::new([true, true]);
        ok!(work.keep(LANE_COMPUTE, &ring::DecodedCmd::zeroed(), None, why, None));
        ok!(work.ensure_part(why));
        let part = ok!(work.parts.first());
        eqs!(work.parts.len() => 1, (part.lane, part.cmds.len()) => (LANE_COMPUTE, 1));
    }
    #[test]
    fn test_keep_plan_lanes() {
        use queue::{After, KeepPlan, KeepReason, LANE_COMPUTE, LANE_RENDER};
        let (c, why) = (ring::DecodedCmd::zeroed(), (KeepReason::BehindEngine, 0));
        let mut p = KeepPlan::new([true, false]);
        ok!(p.keep(LANE_RENDER, &c, None, why, None));
        ok!(p.keep(LANE_RENDER, &c, None, why, None));
        eqs!(
            p.parts.len() => 1, p.parts.first().map(|x| x.cmds.len()) => Some(2),
            p.held => [true, false],
        );
        let after = p.after_other(LANE_COMPUTE, Some(7));
        checks!(matches!(after, Some(After::Part(0))));
        ok!(p.keep(LANE_COMPUTE, &c, None, (KeepReason::Barrier, 2), after));
        ok!(p.keep(LANE_RENDER, &c, None, why, None));
        eqs!(
            p.parts.len() => 3, p.held => [true, true],
            p.parts.get(1).map(|x| x.lane) => Some(LANE_COMPUTE),
            p.parts.get(2).map(|x| (x.lane, x.cmds.len())) => Some((LANE_RENDER, 1)),
        );
        let mut q = KeepPlan::new([true, false]);
        checks!(
            matches!(p.parts.get(1).and_then(|x| x.after), Some(After::Part(0))),
            matches!(q.after_other(LANE_COMPUTE, Some(7)), Some(After::Seq(7))),
            q.after_other(LANE_COMPUTE, None).is_none(),
        );
    }

    fn decoded_pkt(pkt_type: u16) -> ring::DecodedCmd {
        let mut c = ring::DecodedCmd::zeroed();
        c.pkt_type = pkt_type;
        c
    }
    #[test]
    fn test_ring_barrier_bits() {
        let mut c = decoded_pkt(uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16);
        eqs!(ring::barrier_bits(&c) => 0);
        c.compute.prior_render = 1;
        eqs!(ring::barrier_bits(&c) => 1);
        c.compute.prior_compute = 1;
        eqs!(ring::barrier_bits(&c) => 3);
        let mut r = decoded_pkt(uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER as u16);
        r.render.ta_prior_compute = 1;
        eqs!(ring::barrier_bits(&r) => 0b00_1010);
        r.render.frag_prior_render = 1;
        eqs!(ring::barrier_bits(&r) => 0b01_1011);
    }
    #[test]
    fn test_m5_initdata_abi_profiles() {
        use core::ptr::null_mut as nul;
        let spec = ok!(chip::select_t6050(0x0b04_1100, 0x0011_040a));
        let topo = chip::Topology::discover(spec, nul(), 0, false);
        let opp = chip::OppTable::load(nul(), false, 720);
        let mk = |v: &mut KVVec<u8>, gpu_va: u64| initdata::FwBuf {
            cpu: v.as_mut_ptr(), pages_ptr: core::ptr::null(), nr_pages: 0, gpu_va, size: v.len(),
        };
        let empty = initdata::FwBuf::empty;
        let va = |gpu_va| initdata::FwBuf { gpu_va, ..empty() };
        let (bva, pva, ra_va, ks_va) = (
            0xffff_fc20_0013_4000u64, 0xffff_fc20_0020_0000u64,
            0xffff_fc20_0011_0000u64, 0xffff_fc20_0050_0000u64,
        );
        let run = |prof: &'static abi::AbiProfile| {
            let (mut root, mut reg_a, mut bundle, mut priv_c, mut policy) = (
                wire_buf(0xc000), wire_buf(0x4000), wire_buf(0x34000),
                wire_buf(0x180000), wire_buf(0x4000),
            );
            let mut data = initdata::InitData {
                profile: prof, root: mk(&mut root, 0xffff_fc20_0010_8000),
                region_a: mk(&mut reg_a, ra_va), fwctl: va(0xffff_fc20_0011_8000),
                log_buf: empty(), bundle: mk(&mut bundle, bva), priv_cluster: mk(&mut priv_c, pva),
                hwdata_b: empty(), policy: mk(&mut policy, 0xffff_fc20_0012_0000),
                qos: va(0xffff_fc20_0051_0000), zero_page: va(0xffff_fc20_0052_0000),
                pb_desc: empty(), page_pool_desc: empty(), comp_ring0: va(0xffff_fc20_0060_0000),
                comp_ring1: empty(), lower_uma: va(ks_va), lower_param: empty(),
                pri_ctrl_state: nul(), sec_ctrl_state: nul(), pri_devctl_ring: nul(),
                sec_devctl_ring: nul(), event_state: nul(), event_ring: nul(),
                sec_event_state: nul(), sec_event_ring: nul(), work_states: [nul(); 12],
                work_rings: [nul(); 12], ready_ctrl_word: nul(), pri_devctl_prod: 0,
            };
            initdata::populate_sksm_bundle(spec, &topo, None, &opp, &mut data);
            (root, bundle, priv_c)
        };
        let (root0, b0, p0) = run(&abi::PROFILE_HAL300_27_0);
        check_words!(rd64, &root0;
            0x00 => abi::ROOT_VER_HAL300_27_0, 0x18 => bva + 0x2a380, 0xa8 => pva + 0x00f200,
            0x8018 => bva + 0x2e840, 0x80a8 => pva + 0x0c34c0, 0x80c0 => pva + 0x1777c0,
        );
        check_words!(rd64, &b0;
            0x27dc => ks_va, 0x5380 + 0x8254 => pva + 0x177880, 0x5380 + 0x11a1c => ra_va + 0x2000,
        );
        check_words!(rd32, &p0; 0x00ea80 + 0x774 => 1);
        check_words!(rd64, &p0;
            0x00ea80 + 0x778 => pva + 0x340 + 0xe71c, 0x340 + 0xe720 => pva + 0x00ea80 + 0x774,
        );
        let (root2, b2, p2) = run(&abi::PROFILE_HAL300_27_2);
        check_words!(rd64, &root2;
            0x00 => abi::ROOT_VER_HAL300_27_2, 0x18 => bva + 0x2a400, 0xa8 => pva + 0x00f240,
            0x8018 => bva + 0x2e8c0, 0x80a8 => pva + 0x0c3500, 0x80c0 => pva + 0x177800,
        );
        check_words!(rd64, &b2;
            0x27dc => ks_va, 0x5380 + 0x8254 => 0, 0x5380 + 0x8284 => pva + 0x1778c0,
            0x5380 + 0x11a1c => 0, 0x5380 + 0x11a4c => ra_va + 0x2000,
            0x2a400 + 0x254 + 3 * 8 => bva + 0x17ac0, 0x2a400 + 0x254 + 4 * 8 => bva + 0x17b40,
            0x2a400 + 0x20 + 9 * 32 + 24 => bva + 0x18400,
            0x2a400 + 0x20 + 12 * 32 + 24 => bva + 0x2a8c0,
            0x2e8c0 + 0x20 + 12 * 32 => pva + 0x1777c0,
            0x2e8c0 + 0x20 + 12 * 32 + 24 => bva + 0x2ed80,
        );
        check_words!(rd32, &b2;
            0x5380 + 0x492c => 5000, 0x5380 + 0x4a14 => 1600,
            0x5380 + 0x11a64 + 0x30 => 3, 0x5380 + 0x121b0 + 0x30 => 0x4524_9000,
        );
        check_words!(rd32, &p2; 0x00ea80 + 0x60c => 5000, 0x00ea80 + 0x784 => 1);
        check_words!(rd64, &p2;
            0x00ea80 + 0x788 => pva + 0x340 + 0xe71c, 0x340 + 0xe720 => pva + 0x00ea80 + 0x784,
        );
        eqs!(
            initdata::m5_submission_history_offs(abi::FwAbiId::V27_0) => (0x73c, 0x74c, 0x750),
            initdata::m5_submission_history_offs(abi::FwAbiId::V27_2) => (0x74c, 0x75c, 0x760),
        );
        let (root3, b3, _) = run(&abi::PROFILE_HAL300_27_3);
        check_words!(rd64, &root3; 0x00 => abi::ROOT_VER_HAL300_27_2);
        check_words!(rd64, &b3;
            0x5380 + 0x8284 => pva + 0x1778c0, 0x5380 + 0x11a4c => ra_va + 0x2000, 0x27e0 => ks_va,
        );
        check_words!(rd32, &b3; 0x2720 => 5000, 0x2846 => 1, 0x284a => 1);
    }
    #[test]
    fn test_other_pair_render_prior() {
        let mut c = ring::DecodedCmd::zeroed();
        c.rseq = 7;
        for (frag, ta, cross, want) in [
            (0, 0, true, Some(0)), (4, 0, true, Some(3)), (4, 0, false, None),
            (4, 2, true, Some(5)), (1, 2, true, None), (0, 7, true, None),
        ] {
            c.render.frag_prior_render = frag;
            c.render.ta_prior_render = ta;
            eqs!(queue::cross_pair_prior(&c, cross) => want);
        }
    }

    /// M5 same-pair ordering: selective `(class 1, 0x0a741=0)` for fragment-dependent renders,
    /// `(class 3, 0x0a741=3)` preserved for independent renders, and exact `ta_prior_render > 1`
    /// resolution through `RenderLog::through`.
    #[test]
    fn test_m5_same_pair_order() {
        use queue::{m5_same_pair_order, M5SamePairOrder, RenderMark, Through};
        let older = RenderMark { seq: 8, kick: 100, stamp: 8, pair: 0, initbm: false };
        let ord = |ta_wait_ts, skip_same_pair_hazard_ta, fs_parent_class, fs_aux_control| {
            M5SamePairOrder {
                ta_wait_ts, skip_same_pair_hazard_ta, fs_parent_class, fs_aux_control,
            }
        };
        let (no, nw, at) = (Through::Nothing, Through::Newest, Through::At(older));
        for ((ps, pt, busy, ta, frag, haz, tt, ft), want) in [
            /* First render on a pair: no same-pair wait, default class 3 + 0x0a741=3. */
            ((0, 0, false, 0, 1, false, no, nw), ord(None, false, 3, 3)),
            /* Independent render: TA free, 3D keeps class 3 + 0x0a741=3 pipelining. */
            ((10, 105, true, 0, 0, false, no, no), ord(None, true, 3, 3)),
            /* Fragment-only barrier (ta=0, frag=1): TA free, 3D class 1 + 0x0a741=0. */
            ((10, 105, true, 0, 1, false, no, nw), ord(None, true, 1, 0)),
            /* Exact older TA render (ta=3 -> kick 100 < prev_ts 105, frag=1):
             * TA waits on older kick 100 (overlaps prev_ts 105), 3D uses class 1 + 0x0a741=0. */
            ((10, 105, true, 3, 1, false, at, nw), ord(Some(100), true, 1, 0)),
            /* Evicted TA render (Through::Newest): conservatively waits on prev_ts. */
            ((10, 105, true, 80, 1, false, nw, nw), ord(Some(105), true, 1, 0)),
            /* Unbarriered same-pair attachment hazard: TA free, 3D class 1 + 0x0a741=0. */
            ((10, 105, true, 0, 0, true, no, no), ord(None, true, 1, 0)),
            /* Exact disjoint frag suffix (ta=3, frag=3 -> kick 100 < prev_ts 105):
             * when prev is retired, 3D keeps class 3; when prev is in flight, conservatively class 1. */
            ((10, 105, false, 3, 3, false, at, at), ord(Some(100), true, 3, 3)),
            ((10, 105, true, 3, 3, false, at, at), ord(Some(100), true, 1, 0)),
        ] {
            eqs!(m5_same_pair_order(ps, pt, busy, ta, frag, haz, tt, ft) => want);
        }
        /* Exact log lookup glue: counts at or past queue start keep full wait (`Newest`);
         * valid in-range counts resolve the newest render on the same pair up to `rseq - prior`. */
        let mut log = ok!(queue::RenderLog::new());
        log.note(older);
        eqs!(
            queue::same_pair_log_through(&log, 11, 3, 0) => at,
            queue::same_pair_log_through(&log, 11, 3, 1) => no,
            queue::same_pair_log_through(&log, 11, 11, 0) => nw,
            queue::same_pair_log_through(&log, 11, 20, 0) => nw,
            queue::same_pair_log_through(&log, 11, 1, 0) => nw,
        );
    }
    #[test]
    fn test_m5_27_2_g17d_policy_words() {
        let common: &[(usize, u32)] = &[(0x492c, 5000), (0x4a14, 1600)];
        let g17d: &[(usize, u32)] = &[
            (0x4920, 2500), (0x4928, 800), (0x492c, 1100), (0x49e4, 0), (0x4a14, 1600),
        ];
        eqs!(
            initdata::m5_27_2_policy_words(&chip::M5_J775D) => g17d,
            initdata::m5_27_2_policy_words(&chip::M5_J714) => common,
            initdata::m5_27_2_policy_words(&chip::M5_J716C) => common,
        );
    }

    #[derive(Default)]
    struct FakeMailbox {
        holds: core::cell::Cell<u32>,
        hold_ok: core::cell::Cell<bool>,
        fail: core::cell::Cell<bool>,
        rang: core::cell::Cell<[Option<(queue::DoorbellKey, u32)>; 8]>,
        rang_len: core::cell::Cell<usize>,
        refused: core::cell::Cell<Option<(queue::DoorbellKey, Error)>>,
        refused_len: core::cell::Cell<usize>,
        locked: core::cell::Cell<bool>,
        rang_locked: core::cell::Cell<[bool; 8]>,
        holds_at_lock: core::cell::Cell<[u32; 8]>,
        locks: core::cell::Cell<usize>,
        holds_at_unlock: core::cell::Cell<Option<u32>>,
        tx_recs: core::cell::Cell<[Option<(u32, u64, u16, u8, bool)>; 8]>,
        tx_len: core::cell::Cell<usize>,
    }
    impl FakeMailbox {
        fn new() -> Self { let s = Self::default(); s.hold_ok.set(true); s }
        fn tx_rec(&self, i: usize) -> Option<(u32, u64, u16, u8, bool)> {
            self.tx_recs.get().get(i).copied().flatten()
        }
        fn rh(&self) -> (usize, u32) { (self.rang_len.get(), self.holds.get()) }
        fn ref_st(&self) -> (usize, Option<(queue::DoorbellKey, Error)>, u32) {
            (self.refused_len.get(), self.refused.get(), self.holds.get())
        }
        fn rang_locked(&self, i: usize) -> bool {
            self.rang_locked.get().get(i).copied().unwrap_or(false)
        }
        fn holds_at_lock(&self, i: usize) -> u32 {
            self.holds_at_lock.get().get(i).copied().unwrap_or(u32::MAX)
        }
        fn rang(&self, i: usize) -> Option<(queue::DoorbellKey, u32)> {
            self.rang.get().get(i).copied().flatten()
        }
    }
    struct FakeHold<'a>(&'a core::cell::Cell<u32>);
    impl Drop for FakeHold<'_> { fn drop(&mut self) { self.0.set(self.0.get() - 1); } }
    impl<'a> queue::DoorbellPort for &'a FakeMailbox {
        type Hold = FakeHold<'a>;
        type Room = u32;
        fn hold(&self) -> Option<FakeHold<'a>> {
            let m: &'a FakeMailbox = self;
            if !m.hold_ok.get() { return None; }
            m.holds.set(m.holds.get() + 1);
            Some(FakeHold(&m.holds))
        }
        fn ring(&self, key: queue::DoorbellKey) -> Result {
            if self.fail.get() { return Err(EIO); }
            let n = self.rang_len.get();
            let (mut rang, mut locked) = (self.rang.get(), self.rang_locked.get());
            if let Some(r) = rang.get_mut(n) { *r = Some((key, self.holds.get())); }
            if let Some(l) = locked.get_mut(n) { *l = self.locked.get(); }
            self.rang.set(rang);
            self.rang_locked.set(locked);
            self.rang_len.set(n + 1);
            Ok(())
        }
        fn refused(&self, key: queue::DoorbellKey, error: Error) {
            self.refused.set(Some((key, error)));
            self.refused_len.set(self.refused_len.get() + 1);
        }
        fn enqueue_classic(
            &self, room: &mut u32, qinfo_va: u64, head: u16, event_slot: u8, new_queue: bool,
        ) -> Result<u32> {
            if self.fail.get() { return Err(EIO); }
            let ch = *room;
            let n = self.tx_len.get();
            let mut recs = self.tx_recs.get();
            if let Some(slot) = recs.get_mut(n) {
                *slot = Some((ch, qinfo_va, head, event_slot, new_queue));
            }
            self.tx_recs.set(recs);
            self.tx_len.set(n + 1);
            Ok(ch)
        }
        fn ring_classic(&self, ch: u32) -> Result {
            self.ring(queue::DoorbellKey { compute: ch == 2, dm: ch, prio: 0 })
        }
        fn refused_classic(&self, ch: u32, error: Error) {
            self.refused(queue::DoorbellKey { compute: ch == 2, dm: ch, prio: 0 }, error);
        }
    }
    struct FakeQueueLock<'a>(&'a FakeMailbox);
    impl<'a> FakeQueueLock<'a> {
        fn lock(m: &'a FakeMailbox) -> Self {
            let (n, mut at) = (m.locks.get(), m.holds_at_lock.get());
            if let Some(a) = at.get_mut(n) { *a = m.holds.get(); }
            m.holds_at_lock.set(at);
            m.locks.set(n + 1);
            m.locked.set(true);
            Self(m)
        }
    }
    impl Drop for FakeQueueLock<'_> {
        fn drop(&mut self) {
            self.0.holds_at_unlock.set(Some(self.0.holds.get()));
            self.0.locked.set(false);
        }
    }
    fn doorbell(compute: bool, prio: u8) -> queue::DoorbellKey {
        queue::DoorbellKey { compute, dm: 2, prio }
    }
    #[test]
    fn test_may_defer_doorbell() {
        use queue::may_defer_doorbell as defer;
        let mut comp = decoded_pkt(uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16);
        let rend = decoded_pkt(uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER as u16);
        for ends in [false, true] {
            checks!(
                defer(true, true, Some(&comp), ends), defer(true, true, Some(&rend), ends),
                !defer(true, false, Some(&comp), ends), !defer(true, false, Some(&rend), ends),
                !defer(false, true, Some(&comp), ends), !defer(false, true, Some(&rend), ends),
                !defer(false, true, None, ends), !defer(false, false, None, ends),
            );
        }
        comp.has_timestamps = true;
        checks!(
            !defer(true, true, Some(&comp), true), !defer(true, true, None, false),
            !defer(true, false, None, false), defer(true, true, None, true),
            defer(true, false, None, true),
        );
    }
    #[test]
    fn test_doorbell_key_same_message() {
        let wire = |k: queue::DoorbellKey| {
            (0x83u64 << 48) | u64::from(k.dm) | (u64::from(k.prio) << 2)
        };
        for prio in 0..3u8 {
            let (c, r) = (doorbell(true, prio), doorbell(false, prio));
            checks!(c.same_message(&r), r.same_message(&c));
            eqs!(wire(c) => wire(r));
            for other in 0..3u8 {
                let o = doorbell(false, other);
                eqs!(c.same_message(&o) => prio == other, c.same_message(&o) => wire(c) == wire(o));
            }
            let g17p = queue::DoorbellKey { compute: false, dm: 0, prio };
            checks!(!c.same_message(&g17p), wire(c) != wire(g17p));
        }
    }
    #[test]
    fn test_doorbell_cross_engine_coalesces() {
        let (mb, comp, rend) = (FakeMailbox::new(), doorbell(true, 1), doorbell(false, 1));
        {
            let mut db = queue::DoorbellBatch::new(&mb);
            for k in [comp, rend, rend] { db.publish(k, true); }
            checks!(db.is_pending());
            eqs!(mb.rh() => (0, 1));
            db.publish(comp, false);
            checks!(!db.is_pending());
            eqs!(mb.rh() => (1, 0), mb.rang(0) => Some((comp, 1)));
        }
        eqs!(mb.rang_len.get() => 1, mb.refused_len.get() => 0);
    }
    #[test]
    fn test_doorbell_idle_after_other_engine_rings_at_once() {
        let (mb, rend, comp) = (FakeMailbox::new(), doorbell(false, 0), doorbell(true, 0));
        {
            let mut db = queue::DoorbellBatch::new(&mb);
            db.publish(rend, true);
            eqs!(mb.rang_len.get() => 0);
            db.publish(comp, false);
            checks!(!db.is_pending());
            eqs!(mb.rh() => (1, 0), mb.rang(0) => Some((comp, 1)));
        }
        eqs!(mb.rang_len.get() => 1);
    }
    #[test]
    fn test_doorbell_fence_reclaim() {
        let mb = FakeMailbox::new();
        let mut db = queue::DoorbellBatch::new(&mb);
        db.publish(doorbell(true, 1), true);
        let flags = ok!(db.prepare_fence(Ok));
        checks!(flags == GFP_NOWAIT);
        eqs!(mb.rh() => (0, 1));
        let mut n = 0;
        let flags = ok!(db.prepare_fence(|f| { n += 1; if n == 1 { Err(ENOMEM) } else { Ok(f) } }));
        checks!(flags == GFP_KERNEL, !db.is_pending());
        eqs!(n => 2, mb.rh() => (1, 0));
    }
    #[test]
    fn test_doorbell_busy_burst_coalesces() {
        let (mb, key) = (FakeMailbox::new(), doorbell(true, 1));
        {
            let mut db = queue::DoorbellBatch::new(&mb);
            db.publish(key, true);
            checks!(db.is_pending());
            eqs!(mb.holds.get() => 1);
            db.publish(key, true);
            db.publish(key, true);
            eqs!(mb.rh() => (0, 1));
            db.publish(key, false);
            checks!(!db.is_pending());
            eqs!(mb.rh() => (1, 0), mb.rang(0) => Some((key, 1)));
        }
        eqs!(mb.rang_len.get() => 1, mb.refused_len.get() => 0);
        let (mb, key) = (FakeMailbox::new(), doorbell(false, 2));
        {
            let mut db = queue::DoorbellBatch::new(&mb);
            db.publish(key, true);
            db.publish(key, true);
            db.flush();
            eqs!(mb.rh() => (1, 0), mb.rang(0) => Some((key, 1)));
            db.flush();
        }
        eqs!(mb.rang_len.get() => 1);
    }
    #[test]
    fn test_doorbell_idle_rings_at_once() {
        let (mb, key) = (FakeMailbox::new(), doorbell(true, 0));
        {
            let mut db = queue::DoorbellBatch::new(&mb);
            db.publish(key, false);
            checks!(!db.is_pending());
            eqs!(mb.rh() => (1, 0), mb.rang(0) => Some((key, 0)));
            mb.hold_ok.set(false);
            db.publish(key, true);
            checks!(!db.is_pending());
            eqs!(mb.rh() => (2, 0));
        }
        eqs!(mb.rang_len.get() => 2);
    }
    #[test]
    fn test_doorbell_mismatch_rings_older_first() {
        let (mb, p0, p2) = (FakeMailbox::new(), doorbell(false, 0), doorbell(false, 2));
        {
            let mut db = queue::DoorbellBatch::new(&mb);
            db.publish(p0, true);
            db.publish(p2, false);
        }
        eqs!(mb.rh() => (2, 0), mb.rang(0) => Some((p0, 1)), mb.rang(1) => Some((p2, 0)));
        let (mb, c1, r2) = (FakeMailbox::new(), doorbell(true, 1), doorbell(false, 2));
        {
            let mut db = queue::DoorbellBatch::new(&mb);
            db.publish(c1, true);
            db.publish(r2, true);
            checks!(db.is_pending());
            eqs!(mb.rh() => (1, 1), mb.rang(0) => Some((c1, 2)));
            db.flush();
        }
        eqs!(mb.rh() => (2, 0), mb.rang(1) => Some((r2, 1)));
        let (mb, a, b) = (FakeMailbox::new(), doorbell(true, 0), doorbell(false, 1));
        {
            let mut db = queue::DoorbellBatch::new(&mb);
            for (k, d) in [(a, true), (b, true), (a, true), (b, false)] { db.publish(k, d); }
        }
        eqs!(
            mb.rh() => (4, 0), mb.rang(0).map(|r| r.0) => Some(a),
            mb.rang(1).map(|r| r.0) => Some(b), mb.rang(2).map(|r| r.0) => Some(a),
            mb.rang(3) => Some((b, 0)),
        );
    }
    #[test]
    fn test_doorbell_exit_flushes_and_reports_refusal() {
        use queue::DoorbellBatch as Db;
        let key = doorbell(true, 1);
        let mb = FakeMailbox::new();
        { let mut db = Db::new(&mb); db.publish(key, true); eqs!(mb.rh() => (0, 1)); }
        eqs!(mb.rh() => (1, 0), mb.rang(0) => Some((key, 1)));
        let mb = FakeMailbox::new();
        {
            let mut db = Db::new(&mb);
            db.publish(key, true);
            db.flush();
            eqs!(mb.rang_len.get() => 1);
            checks!(!db.is_pending());
        }
        eqs!(mb.rang_len.get() => 1);
        let mb = FakeMailbox::new();
        {
            let mut db = Db::new(&mb);
            db.publish(key, true);
            mb.fail.set(true);
            db.flush();
            checks!(!db.is_pending());
            eqs!(mb.ref_st() => (1, Some((key, EIO)), 0));
        }
        eqs!(mb.refused_len.get() => 1, mb.rang_len.get() => 0);
        let mb = FakeMailbox::new();
        { let mut db = Db::new(&mb); db.publish(key, true); mb.fail.set(true); }
        eqs!(mb.refused_len.get() => 1, mb.holds.get() => 0);
        let mb = FakeMailbox::new();
        {
            let mut db = Db::new(&mb);
            db.publish(key, true);
            mb.fail.set(true);
            db.publish(doorbell(false, 2), false);
            checks!(!db.is_pending());
        }
        eqs!(mb.ref_st() => (1, Some((key, EIO)), 0));
        let mut st = queue::DeferredDoorbell::<()>::new();
        eqs!(st.publish(key, Some(()), |_| Ok(())) => Ok(()), st.flush(|_| Err(EIO)) => Err(EIO));
        checks!(!st.is_pending());
        eqs!(st.flush(|_| Err(EIO)) => Ok(()));
    }
    #[test]
    fn test_backlog_partial_publish() {
        use queue::{requeue_next, Next};
        let slot = stamp_slot!(6);
        let (gate, _) = ok!(slot.push(true));
        checks!(
            matches!(requeue_next(Some(&gate), true), Next::Done),
            matches!(requeue_next(Some(&gate), false), Next::Wait(_)),
            matches!(requeue_next(None, true), Next::Retry),
            matches!(requeue_next(None, false), Next::Retry),
        );
        for published in [false, true] {
            let mb = FakeMailbox::new();
            let (mut db, g, mut armed) =
                (queue::DoorbellBatch::new(&mb), FakeQueueLock::lock(&mb), false);
            if published { db.publish(doorbell(false, 1), true); }
            queue::finish_backlog_pass(g, &mut db, published, || {
                checks!(!mb.locked.get());
                eqs!(mb.rh() => (1, 0));
                armed = true;
            });
            eqs!(armed => published);
            checks!(!db.is_pending(), !mb.locked.get());
        }
        slot.abort_all(ECANCELED);
    }
    #[test]
    fn test_doorbell_last_rings_after_unlock() {
        let (mb, key) = (FakeMailbox::new(), doorbell(false, 1));
        {
            let (mut db, g) = (queue::DoorbellBatch::new(&mb), FakeQueueLock::lock(&mb));
            db.publish(key, queue::may_defer_doorbell(true, false, None, true));
            checks!(db.is_pending());
            eqs!(mb.rh() => (0, 1));
            queue::unlock_then_ring(g, &mut db);
            checks!(!db.is_pending(), !mb.locked.get(), !mb.rang_locked(0));
            eqs!(
                mb.holds_at_unlock.get() => Some(1), mb.rh() => (1, 0),
                mb.rang(0) => Some((key, 1)),
            );
        }
        eqs!(mb.rang_len.get() => 1, mb.refused_len.get() => 0);
    }
    #[test]
    fn test_doorbell_burst_then_last_after_unlock() {
        use queue::may_defer_doorbell as defer;
        let cc = decoded_pkt(uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16);
        let rc = decoded_pkt(uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER as u16);
        let (mb, comp, rend) = (FakeMailbox::new(), doorbell(true, 2), doorbell(false, 2));
        {
            let (mut db, g) = (queue::DoorbellBatch::new(&mb), FakeQueueLock::lock(&mb));
            db.publish(comp, defer(true, true, Some(&rc), true));
            db.publish(rend, defer(true, true, Some(&cc), true));
            eqs!(mb.rang_len.get() => 0);
            db.publish(comp, defer(true, false, Some(&rc), true));
            checks!(mb.rang_locked(0));
            eqs!(mb.rh() => (1, 0));
            db.publish(rend, defer(true, true, Some(&rc), true));
            db.publish(rend, defer(true, false, None, true));
            eqs!(mb.rh() => (1, 1));
            queue::unlock_then_ring(g, &mut db);
            checks!(!mb.rang_locked(1));
            eqs!(mb.rh() => (2, 0), mb.rang(1) => Some((rend, 1)));
        }
        eqs!(mb.rang_len.get() => 2);
    }
    #[test]
    fn test_doorbell_last_with_recovery() {
        let key = doorbell(true, 0);
        let mb = FakeMailbox::new();
        {
            let (mut db, g) = (queue::DoorbellBatch::new(&mb), FakeQueueLock::lock(&mb));
            mb.hold_ok.set(false);
            db.publish(key, queue::may_defer_doorbell(true, true, None, true));
            checks!(!db.is_pending(), mb.rang_locked(0));
            eqs!(mb.rang_len.get() => 1, mb.rang(0) => Some((key, 0)));
            queue::unlock_then_ring(g, &mut db);
            eqs!(mb.rang_len.get() => 1);
        }
        eqs!(mb.rh() => (1, 0));
        let mb = FakeMailbox::new();
        {
            let (mut db, g) = (queue::DoorbellBatch::new(&mb), FakeQueueLock::lock(&mb));
            db.publish(key, true);
            mb.hold_ok.set(false);
            eqs!(mb.holds.get() => 1);
            queue::unlock_then_ring(g, &mut db);
            checks!(!mb.rang_locked(0));
            eqs!(
                mb.holds_at_unlock.get() => Some(1), mb.rang(0) => Some((key, 1)),
                mb.holds.get() => 0,
            );
        }
        eqs!(mb.rang_len.get() => 1);
    }
    #[test]
    fn test_doorbell_last_refused_after_unlock() {
        let (mb, key) = (FakeMailbox::new(), doorbell(false, 0));
        {
            let (mut db, g) = (queue::DoorbellBatch::new(&mb), FakeQueueLock::lock(&mb));
            db.publish(key, true);
            mb.fail.set(true);
            queue::unlock_then_ring(g, &mut db);
            checks!(!mb.locked.get(), !db.is_pending());
            eqs!(mb.ref_st() => (1, Some((key, EIO)), 0));
        }
        eqs!(mb.refused_len.get() => 1, mb.rang_len.get() => 0);
    }
    #[test]
    fn test_doorbell_error_exit_rings_under_lock() {
        let (mb, key) = (FakeMailbox::new(), doorbell(true, 1));
        {
            let (mut db, g) = (queue::DoorbellBatch::new(&mb), FakeQueueLock::lock(&mb));
            db.publish(key, true);
            db.flush();
            checks!(mb.rang_locked(0));
            eqs!(mb.rh() => (1, 0));
            queue::unlock_then_ring(g, &mut db);
        }
        eqs!(mb.rang_len.get() => 1);
        let mb = FakeMailbox::new();
        { let (_db, _g) = (queue::DoorbellBatch::new(&mb), FakeQueueLock::lock(&mb)); }
        eqs!(mb.rh() => (0, 0));
    }
    #[test]
    fn test_doorbell_never_held_across_relock() {
        let mb = FakeMailbox::new();
        let keys = [doorbell(true, 1), doorbell(false, 1), doorbell(false, 1)];
        for (i, &key) in keys.iter().enumerate() {
            let (mut db, g) = (queue::DoorbellBatch::new(&mb), FakeQueueLock::lock(&mb));
            db.publish(key, queue::may_defer_doorbell(true, i != 0, None, true));
            eqs!(mb.holds.get() => 1);
            queue::unlock_then_ring(g, &mut db);
            eqs!(mb.rang_len.get() => i + 1);
            checks!(!mb.rang_locked(i));
        }
        eqs!(mb.locks.get() => 3, mb.holds.get() => 0);
        for i in 0..3 { eqs!(mb.holds_at_lock(i) => 0); }
    }
    #[test]
    fn test_classic_slot_busy_and_doorbell_batch() {
        use queue::{may_defer_classic_doorbell as defer, DoorbellKey};
        use vm::{
            classic_slot_settle_step as settle, ClassicSlotSettle as S,
            CLASSIC_SLOT_SETTLE_LIMIT_NS as LIMIT, CLASSIC_SLOT_SPIN_ITERS as SPINS,
        };
        // Bounded non-sleeping settle step: brief spin, then non-blocking Keep, then hard timeout.
        eqs!(
            settle(0, 0, LIMIT) => S::Spin,
            settle(SPINS - 1, 0, LIMIT) => S::Spin,
            settle(SPINS, 0, LIMIT) => S::Keep,
            settle(SPINS, LIMIT - 1, LIMIT) => S::Keep,
            settle(SPINS, LIMIT, LIMIT) => S::TimedOut
        );

        let cc = decoded_pkt(uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16);
        let rc = decoded_pkt(uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER as u16);
        let mut rc_ts = decoded_pkt(uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER as u16);
        rc_ts.has_timestamps = true;
        // Idle or first-ever submit always rings immediately; busy same-engine chains coalesce.
        checks!(
            !defer(false, false, false, Some(&rc), true),
            !defer(true, false, true, Some(&rc), true),
            defer(true, false, false, Some(&rc), false),
            !defer(true, false, false, Some(&rc_ts), true),
            !defer(true, false, false, Some(&cc), true),
            defer(true, false, false, None, true),
            !defer(true, false, false, None, false)
        );

        let fs = DoorbellKey { compute: false, dm: 1, prio: 0 };
        let ta = DoorbellKey { compute: false, dm: 0, prio: 0 };
        let comp = DoorbellKey { compute: true, dm: 2, prio: 0 };

        // 14-pass render.pass_chain from idle: pass 0 rings FS->TA immediately; passes 1..13
        // coalesce into one FS->TA flush after unlock_then_ring (4 doorbells instead of 28).
        let mb = FakeMailbox::new();
        {
            let (mut db, g) = (queue::DoorbellBatch::new(&mb), FakeQueueLock::lock(&mb));
            for pass in 0..14usize {
                let next = (pass + 1 < 14).then_some(&rc);
                let d = defer(pass > 0, false, false, next, true);
                db.publish_classic(1, d);
                db.publish_classic(0, d);
            }
            checks!(db.is_pending());
            eqs!(mb.rh() => (2, 1), mb.rang(0) => Some((fs, 0)), mb.rang(1) => Some((ta, 0)));
            queue::unlock_then_ring(g, &mut db);
            checks!(!db.is_pending(), !mb.rang_locked(2), !mb.rang_locked(3));
            eqs!(
                mb.rh() => (4, 0),
                mb.rang(2) => Some((fs, 1)),
                mb.rang(3) => Some((ta, 1))
            );
        }

        // Pre-block flush on slot-busy + cross-engine flush ordering (FS -> TA -> Compute).
        let mb2 = FakeMailbox::new();
        {
            let (mut db, g) = (queue::DoorbellBatch::new(&mb2), FakeQueueLock::lock(&mb2));
            db.publish_classic(1, true);
            db.publish_classic(0, true);
            checks!(db.is_pending());
            eqs!(mb2.rh() => (0, 1));
            // Pre-block flush before yielding on ClassicSlot.
            db.flush();
            checks!(!db.is_pending());
            eqs!(
                mb2.rh() => (2, 0),
                mb2.rang(0) => Some((fs, 1)),
                mb2.rang(1) => Some((ta, 1))
            );
            // Cross-engine switch flushes pending render FS->TA before compute ch 2.
            db.publish_classic(1, true);
            db.publish_classic(0, true);
            db.publish_classic(2, false);
            checks!(!db.is_pending());
            eqs!(
                mb2.rh() => (5, 0),
                mb2.rang(2) => Some((fs, 1)),
                mb2.rang(3) => Some((ta, 1)),
                mb2.rang(4) => Some((comp, 0))
            );
            queue::unlock_then_ring(g, &mut db);
        }
    }

    #[test]
    fn test_classic_render_tx_coalesce_and_comp_bar() {
        use queue::{
            can_coalesce_classic_render, may_defer_classic_doorbell as defer,
            resolve_classic_comp_bar, ClassicRenderSubmit, ComputeLog, ComputeMark,
            CLASSIC_RENDER_COALESCE_MAX_RING_ENTRIES as CAP,
        };
        let rc = decoded_pkt(uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER as u16);
        let mk = |fs_h: u16, ta_h: u16, new_q: bool, ta_e: u32, fs_e: u32| ClassicRenderSubmit {
            fs_qinfo_va: 0x1000, ta_qinfo_va: 0x2000, fs_head: fs_h, ta_head: ta_h,
            fs_event_id: 0x71, ta_event_id: 0x70, new_queue: new_q,
            ta_entries: ta_e, fs_entries: fs_e,
        };

        // Cold 14-pass chain: pass 0 emits immediately (new_queue=true); passes 1..13 fold
        // into one FS + one TA TX SubmitRecord (4 TX records total instead of 28).
        let mb_cold = FakeMailbox::new();
        {
            let (mut db, g) = (queue::DoorbellBatch::new(&mb_cold), FakeQueueLock::lock(&mb_cold));
            let (mut ta_h, mut fs_h) = (0u16, 0u16);
            for pass in 0..14usize {
                ta_h = (ta_h + 2) & 0xff;
                fs_h = (fs_h + 2) & 0xff;
                let next = (pass + 1 < 14).then_some(&rc);
                let d = defer(pass > 0, false, pass == 0, next, true);
                db.publish_classic_render(mk(fs_h, ta_h, pass == 0, 2, 2), 1, 0, d, false);
            }
            eqs!(mb_cold.tx_len.get() => 2, mb_cold.rh() => (2, 1));
            queue::unlock_then_ring(g, &mut db);
            eqs!(
                mb_cold.tx_len.get() => 4,
                mb_cold.rh() => (4, 0),
                mb_cold.tx_rec(0) => Some((1, 0x1000, 2, 0x71, true)),
                mb_cold.tx_rec(1) => Some((0, 0x2000, 2, 0x70, true)),
                mb_cold.tx_rec(2) => Some((1, 0x1000, 28, 0x71, false)),
                mb_cold.tx_rec(3) => Some((0, 0x2000, 28, 0x70, false))
            );
        }

        // Warm 14-pass chain crossing 256-entry ring wraparound: 2 TX records total.
        let mb_warm = FakeMailbox::new();
        {
            let (mut db, g) = (queue::DoorbellBatch::new(&mb_warm), FakeQueueLock::lock(&mb_warm));
            let (mut ta_h, mut fs_h) = (250u16, 252u16);
            for pass in 0..14usize {
                ta_h = (ta_h + 3) & 0xff;
                fs_h = (fs_h + 2) & 0xff;
                let next = (pass + 1 < 14).then_some(&rc);
                let d = defer(true, false, false, next, true);
                db.publish_classic_render(mk(fs_h, ta_h, false, 3, 2), 1, 0, d, false);
            }
            eqs!(mb_warm.tx_len.get() => 0, mb_warm.rh() => (0, 1));
            queue::unlock_then_ring(g, &mut db);
            eqs!(
                mb_warm.tx_len.get() => 2,
                mb_warm.rh() => (2, 0),
                mb_warm.tx_rec(0) => Some((1, 0x1000, (252 + 28) & 0xff, 0x71, false)),
                mb_warm.tx_rec(1) => Some((0, 0x2000, (250 + 42) & 0xff, 0x70, false))
            );
        }

        // Ring-entry cap (<= 240) and InitBM boundaries force a clean split.
        let base = mk(10, 10, false, CAP - 2, 10);
        checks!(
            can_coalesce_classic_render(&base, &mk(12, 12, false, 2, 2), false),
            !can_coalesce_classic_render(&base, &mk(12, 13, false, 3, 2), false),
            !can_coalesce_classic_render(&base, &mk(12, 12, false, 2, 2), true),
            !can_coalesce_classic_render(&base, &mk(12, 12, true, 2, 2), false)
        );

        // comp_log exact comp_bar resolution, retired skip, and aged-out fallback.
        let mut log = ok!(ComputeLog::new());
        let pipe = Some((0x5000u64, 0x0500u32, 15u32));
        for seq in 1..=5u64 {
            log.note(ComputeMark { seq, kick: seq, stamp: seq * 0x100, ch: 0 });
        }
        eqs!(
            resolve_classic_comp_bar(&log, 3, true, pipe, 1) => Some((0x5000, 0x0300, 15, 3)),
            resolve_classic_comp_bar(&log, 2, true, pipe, 2) => None,
            resolve_classic_comp_bar(&log, 3, false, pipe, 0) => None
        );
        // Age out seq 1..5 past COMPUTE_LOG (128): older target falls back to pipe.last_target.
        for seq in 6..=140u64 {
            log.note(ComputeMark { seq, kick: seq, stamp: seq * 0x100, ch: 0 });
        }
        eqs!(
            resolve_classic_comp_bar(&log, 2, true, Some((0x5000, 0x8c00, 15)), 100)
                => Some((0x5000, 0x8c00, 15, u64::MAX)),
            resolve_classic_comp_bar(&log, 135, true, Some((0x5000, 0x8c00, 15)), 100)
                => Some((0x5000, 135 * 0x100, 15, 135))
        );
    }

    fn fw_va(o: u64) -> u64 { 0xffff_fc20_0000_0000 | o }

    fn mesa_ray_query(layout: u64, pool: u64) -> uapi::drm_aurora_ray_query {
        uapi::drm_aurora_ray_query {
            scs_layout: layout, auxiliary: 0, pad: 0, intersection_pool: pool,
            intersection_pool_bytes: 0x4000, intersection_first: 1, intersection_count: 112,
            intersection_default_program: 0x100_1002_0000,
            intersection_default_control: 0x160_0000_0000,
        }
    }

    fn rt_reg(regs: &[(u32, u64)], r: u32) -> Option<u64> {
        regs.iter().find(|&&(x, _)| x == r).map(|&(_, v)| v)
    }

    fn check_rt_regs(regs: &[(u32, u64)], want: &[(u32, u64)]) {
        for &(r, v) in want { eqs!(rt_reg(regs, r) => Some(v)); }
    }

    fn check_rt_tbl(regs: &[(u32, u64)], keys: [u32; 6], vals: [u64; 6]) {
        for (r, w) in keys.into_iter().zip(vals) { eqs!(rt_reg(regs, r) => Some(w)); }
    }

    fn desc_regs_at(b: &[u8], start: usize, cnt_off: usize) -> KVec<(u32, u64)> {
        descriptor_regs(b, start, usize::from(rd16(b, cnt_off)))
    }

    #[test]
    fn test_rt_gen1_scratch_matches_stock() {
        for (layout, pages, size, window, stack) in [
            (0x0028_0000_6000_0070u64, 791u16, 0x40317u64, 0x160_0000u64, 0x70u64),
            (0x0058_0000_6001_0070, 827, 0x4033b, 0x160_0000, 0x70),
            (0x0130_0000_6001_0070, 989, 0x403dd, 0x160_0000, 0x70),
            ((1 << 32) | (1 << 24) | 8, 90, 0x1005a, 0x101_0000, 8),
        ] {
            let s = ok!(rt::Gen1Scratch::new(layout));
            checks!(s.enabled());
            eqs!(s.pages() => pages, s.size_word() => size, s.window_word() => window,
                 s.stack_word() => stack, s.tail_word(rt::G17P_TAIL) => 8);
        }
        let n = ok!(rt::Gen1Scratch::new(0x6000_0070));
        checks!(!n.enabled(), rt::Gen1Scratch::new(0xffff_ffff_ffff_ffff).is_err());
        eqs!(n.size_word() => 0, n.window_word() => 0xff_0000,
             n.stack_word() => 8, n.tail_word(8) => 0);
    }

    #[test]
    fn test_rt_g17p_compute_blocks_match_stock() {
        for (cores, pages, want) in [
            (5, 0, Ok(21)), (16, 0, Ok(48)), (20, 791, Ok(60 + 63)), (5, 791, Ok(21 + 16)),
            (400, 0, Err(E2BIG)), (0, 0, Err(EINVAL)), (5, 989, Ok(41)), (6, 989, Ok(45)),
        ] { assert_eq!(rt::g17p_compute_blocks(cores, pages), want); }
    }

    #[test]
    fn test_rt_tables_and_ray_rules() {
        let q = mesa_ray_query(0x0130_0000_6001_0070, 0x10_0040_0000);
        let (c, none) = (ok!(rt::ComputeRay::new(&q, rt::Tier::G17p)), rt::ComputeRay::default());
        checks!(c.traces() && c.scratch(), !none.traces() && none.tables.gen1_words() == [0; 6]);
        eqs!(
            c.tables.gen1_words() => [
                0x10_0040_0080, 0xc000_3800, 0x6f_0000_0000,
                0x3feff, 0x100_1002_0000, 0x160_0000_0000,
            ],
            rt::ComputeRay::new(&q, rt::Tier::None).err() => Some(EOPNOTSUPP),
        );
        let edits: [&dyn Fn(&mut uapi::drm_aurora_ray_query); 8] = [
            &|b| b.intersection_pool += 0x1000, &|b| b.intersection_count = 0,
            &|b| b.intersection_count = 128, &|b| b.intersection_default_control = 0,
            &|b| b.pad = 1, &|b| b.auxiliary = 8, &|b| b.auxiliary = 4,
            &|b| { b.intersection_pool = 0; b.intersection_pool_bytes = 0; },
        ];
        for edit in edits {
            let mut b = q; edit(&mut b);
            assert_eq!(rt::ComputeRay::new(&b, rt::Tier::G17p).err(), Some(EINVAL));
        }
        let (mut aux, mut lone, zero) = (q, q, uapi::drm_aurora_ray_query::default());
        aux.auxiliary = 32; lone.scs_layout = 0;
        checks!(ok!(rt::StageRay::new(&q)).enabled(), rt::StageRay::new(&aux).is_ok(),
                !ok!(rt::StageRay::new(&zero)).enabled());
        assert_eq!(rt::StageRay::new(&lone).err(), Some(EINVAL));
    }

    #[test]
    fn test_g17p_compute_ray_words_and_kick() {
        let mut d = [0u8; 0x1000];
        let mut args = cmd::SksmComputeArgs {
            preempt_gva: 0x70_0410_0000, operand_gva: 0x70_0412_0000, usage_gva: 0x70_0411_0000,
            free_list_slot: 1, qid: 1, num_clusters: 1, ..compute_args()
        };
        cmd::encode_sksm_compute_g17p(&mut d, &args);
        let plain = desc_regs_at(&d, 0x40, 0x748);
        eqs!(compute_checkpoints(&d) => [39, 40, 40, 41], plain.len() => 41);
        checks!(plain.iter().all(|&(r, _)| r != 0x017d9));
        args.ray = ok!(rt::ComputeRay::new(
            &mesa_ray_query(0x0130_0000_6001_0070, 0x10_0040_0000), rt::Tier::G17p));
        cmd::encode_sksm_compute_g17p(&mut d, &args);
        let rq = desc_regs_at(&d, 0x40, 0x748);
        eqs!(compute_checkpoints(&d) => [40, 41, 41, 42], rq.len() => 42,
             rq.first().copied() => Some((0x017d9, 1)));
        check_rt_regs(&rq, &[
            (0x1a089, 0x10_0040_0080), (0x1a091, 0xc000_3800), (0x1a059, 0x6f_0000_0000),
            (0x1a061, 0x3feff), (0x1a0b9, 0x100_1002_0000), (0x1a0c1, 0x160_0000_0000),
            (0x101d1, 0x403dd), (0x0d479, 8), (0x1a0e9, 0x70), (0x1a141, 0),
            (0x107a1, 0x160_0000),
        ]);
        let mut aux_args = args;
        aux_args.ray.auxiliary = 0x1234_5678;
        cmd::encode_sksm_compute_g17p(&mut d, &aux_args);
        assert_eq!(rt_reg(&desc_regs_at(&d, 0x40, 0x748), 0x0d479), Some(0x1234_5678));
        checks!(rq.iter().skip(1).zip(plain.iter()).all(|(&(a, _), &(b, _))| a == b));
        let mut ke = [0u8; 0x200];
        for scs in [false, true] {
            cmd::encode_sksm_kick_entry(
                &mut ke, 33, 2, 1, 0, true, &[], fw_va(0x10_0000), 0x70_0404_0000,
                fw_va(0x20_0000), 32, 6, false, false, false, scs,
            );
            let s = u64::from(scs);
            eqs!(rd64(&ke, 0) >> 61 & 1 => s, rd64(&ke, 0x150) >> 43 => 39 + s);
        }
    }

    #[test]
    fn test_rt_gen2_scratch_matches_stock() {
        for (layout, pages, size, window, stack, driver) in [
            (0x0080_0000_2801_00e8u64, 0x2d8u16, 0x302d8u64, 0x128_0000u64, 0xe8u64, 0x12d_4000u64),
            ((1 << 32) | (1 << 24) | 8, 0x6a, 0x1006a, 0x101_0000, 8, 0x6_8800),
            (0x0102_0008, 0x6a, 0x1006a, 0x101_0000, 8, 0x306_8800),
            (0x0130_0000_6001_0070, 0x3f3, 0x403f3, 0x160_0000, 0x70, 0x13e_c000),
            (0x6000_0070, 0x309, 0x40309, 0x160_0000, 0x70, 0x30_8000),
            (0x0001_0101_0400, 0xaa, 0x100aa, 0x101_0000, 0x400, 0x10a_8000),
        ] {
            let s = ok!(rt::Gen2Scratch::new(layout));
            checks!(s.enabled());
            eqs!(s.pages() => pages, s.size_word() => size, s.window_word() => window,
                 s.stack_word() => stack, s.driver_word() => driver);
        }
        let n = ok!(rt::Gen2Scratch::new(0x0001_0000_00ff_ffff));
        checks!(!n.enabled());
        eqs!(n.pages() => 0, n.size_word() => 0, n.window_word() => 0xff_0000,
             n.stack_word() => 8, n.driver_word() => 0,
             rt::Gen2Scratch::new(0x0100_ffff).err() => Some(EINVAL),
             rt::Gen2Scratch::new(0xffff_ff00_0000).err() => Some(EINVAL));
    }

    #[test]
    fn test_rt_m5_compute_ray_rules() {
        let mut q = mesa_ray_query(0x0080_0000_2801_00e8, 0x10_0040_0000);
        q.auxiliary = 16;
        let c = ok!(rt::ComputeRay::new(&q, rt::Tier::M5));
        checks!(c.traces() && c.scratch() && !c.gen1.enabled());
        eqs!((c.gen2.pages(), c.auxiliary) => (0x2d8, 16),
             c.tables.m5_words() => [
                 0x8_0010_0040_0080, 0xc000_3800, 0x10_0040_0000,
                 1, 0x100_1002_0000, 0x160_0000_0000,
             ]);
        let edit = |f: &dyn Fn(&mut uapi::drm_aurora_ray_query)| {
            let mut b = q; f(&mut b); rt::ComputeRay::new(&b, rt::Tier::M5)
        };
        checks!(edit(&|b| b.auxiliary = 0x1000).is_ok());
        eqs!(edit(&|b| b.pad = 1).err() => Some(EINVAL),
             edit(&|b| b.scs_layout = 0x0100_ffff).err() => Some(EINVAL),
             edit(&|b| b.scs_layout = 0).err() => Some(EINVAL),
             edit(&|b| b.intersection_count = 0).err() => Some(EINVAL));
        let tables = ok!(edit(&|b| { b.scs_layout = 0; b.auxiliary = 0; }));
        let lone = ok!(edit(&|b| {
            b.intersection_pool = 0; b.intersection_pool_bytes = 0; b.intersection_first = 0;
            b.intersection_count = 0; b.intersection_default_program = 0;
            b.intersection_default_control = 0;
        }));
        checks!(tables.traces() && !tables.scratch(), lone.scratch() && !lone.tables.enabled());
        assert_eq!(lone.tables.m5_words(), [0; 6]);
        let mut m5 = 0;
        for s in crate::chip::CHIPS.iter().filter(|s| s.is_m5_family()) {
            assert_eq!(ring::rt_tier(s), rt::Tier::M5); checks!(!ring::render_ray(s)); m5 += 1;
        }
        assert_eq!(m5, 6);
    }

    #[test]
    fn test_m5_compute_ray_words_and_kick() {
        let mut d = [0u8; 0x1000];
        let mut q = mesa_ray_query(0x0080_0000_2801_00e8, 0x10_0040_0000);
        q.auxiliary = 16;
        let ray = ok!(rt::ComputeRay::new(&q, rt::Tier::M5));
        for matrix_ops in [false, true] {
            let m = u16::from(matrix_ops);
            let mut args = cmd::SksmComputeArgs { matrix_ops, ..compute_args() };
            cmd::encode_sksm_compute_m5(&mut d, &args);
            let plain = desc_regs_at(&d, 0x40, 0x748);
            assert_eq!(compute_checkpoints(&d), [37 + 2 * m, 39 + 2 * m, 39 + 2 * m, 40 + 2 * m]);
            check_rt_regs(&plain, &[
                (0x1a089, 0), (0x101d1, 0), (0x0d479, 0), (0x1a0e9, 8), (0x1a141, 0),
                (0x107a1, 0xff_0000 | (u64::from(m) << 25)),
            ]);
            checks!(plain.iter().all(|&(r, _)| r != 0x17e1 && r != 0x17d9));
            args.ray = ray;
            cmd::encode_sksm_compute_m5(&mut d, &args);
            let rq = desc_regs_at(&d, 0x40, 0x748);
            let at = |r: u32| rq.iter().position(|&(x, _)| x == r);
            let last = ok!(at(0x10099));
            eqs!(compute_checkpoints(&d) => [39 + 2 * m, 41 + 2 * m, 41 + 2 * m, 42 + 2 * m],
                 rq.len() => plain.len() + 2, rq.first().copied() => Some((0x17e1, 1)),
                 at(0x17d9) => Some(last - 1 - usize::from(matrix_ops)));
            if matrix_ops {
                eqs!(rq.get(1).copied() => Some((0x17f1, 1)), at(0x17e9) => Some(last - 1));
            }
            check_rt_regs(&rq, &[
                (0x17d9, 1), (0x1a089, 0x8_0010_0040_0080), (0x1a091, 0xc000_3800),
                (0x1a059, 0x10_0040_0000), (0x1a061, 1), (0x1a0b9, 0x100_1002_0000),
                (0x1a0c1, 0x160_0000_0000), (0x101d1, 0x302d8), (0x0d479, 16), (0x1a0e9, 0xe8),
                (0x1a141, 0x12d_4000), (0x107a1, 0x128_0000 | (u64::from(m) << 25)),
            ]);
            let mut rest = rq.iter().filter(|&&(r, _)| r != 0x17e1 && r != 0x17d9);
            checks!(plain.iter().all(|&(a, _)| rest.next().map(|&(b, _)| b) == Some(a)));
            let mut ke = [0u8; 0x200];
            for scs in [false, true] {
                cmd::encode_sksm_kick_entry(
                    &mut ke, 32, 2, 1, 0, true, &[], fw_va(0x10_0000), 0x70_0404_0000,
                    fw_va(0x20_0000), 32, 6, true, false, matrix_ops, scs,
                );
                let (h, s, mu) = (rd64(&ke, 0), u64::from(scs), u64::from(matrix_ops));
                eqs!(h >> 61 & 1 => s, h >> 63 => mu, rd64(&ke, 0x150) >> 43 => 37 + 2 * (s + mu));
            }
        }
    }

    #[test]
    fn test_m5_compute_scs_plan_matches_stock() {
        let policy = ok!(j714s_policy());
        let p16 = ok!(resources::M5Policy::new(&chip::M5_J714, &[0xff, 0xff], 10));
        let mesa = ok!(rt::Gen2Scratch::new(0x0080_0000_2801_00e8)).pages();
        let fix = ok!(rt::Gen2Scratch::new((1 << 32) | (1 << 24) | 8)).pages();
        let (p0, p1) = ([0, 0, 0, 0, 0, 64], [2048, 0, 0, 0, 0, 1024]);
        let p2 = [0, 0, 0, 0, 32768, 1024];
        #[allow(clippy::type_complexity)]
        let cases: [(bool, [u32; 6], u8, u16, u32, u64, u64, usize, u64, u32); 16] = [
            (false, p0, 2, 0, 0, 0x180_0000, 0x380_0000, 14, 0x54b, 0xf5),
            (false, p0, 2, mesa, 0, 0x540_0000, 0x740_0000, 29, 0x54b, 0xf5),
            (false, p0, 2, mesa, 16, 0x540_0000, 0x740_0000, 29, 0x54b, 0xf5),
            (false, p0, 2, fix, 300, 0x3c0_0000, 0x580_0000, 22, 0x54b, 0xf5),
            (false, p0, 0, mesa, 16, 0x5c0_0000, 0x7c0_0000, 31, 0x54b, 0xa3),
            (false, p0, 0, fix, 300, 0x440_0000, 0x600_0000, 24, 0x54b, 0xa3),
            (false, p1, 2, mesa, 0, 0x840_0000, 0xec0_0000, 59, 0x94b, 0x200),
            (false, p1, 2, mesa, 16, 0x880_0000, 0xec0_0000, 59, 0x94b, 0x200),
            (false, p1, 0, mesa, 16, 0x900_0000, 0xf40_0000, 61, 0x94b, 0x200),
            (false, p1, 2, fix, 300, 0x6c0_0000, 0xd00_0000, 52, 0x94b, 0x200),
            (false, p2, 2, mesa, 16, 0x5c0_0000, 0x740_0000, 29, 0x40054b, 0x102),
            (true, p0, 2, mesa, 16, 0x440_0000, 0x5c0_0000, 23, 0x54b, 0xf5),
            (true, p1, 0, mesa, 16, 0x740_0000, 0xc40_0000, 49, 0x94b, 0x200),
            (true, p2, 2, mesa, 0, 0x4c0_0000, 0x5c0_0000, 23, 0x40054b, 0x102),
            (true, p2, 2, mesa, 16, 0x4c0_0000, 0x600_0000, 24, 0x40054b, 0x102),
            (true, p2, 0, mesa, 16, 0x540_0000, 0x640_0000, 25, 0x40054b, 0xac),
        ];
        for (small, p, prio, pages, aux, min_b, ideal, blks, flags, press) in cases {
            let pol = if small { &p16 } else { &policy };
            let mut demand = pol.demand();
            ok!(demand.include_compute(resources::ComputeStorage {
                primary_bytes: p[0], secondary_bytes: p[1], linked_bytes: p[2],
                minimum_primary_bytes: p[3], threadgroup_bytes: p[4], threads: p[5],
            }));
            let pl = ok!(pol.plan(&demand, prio, pages, aux));
            eqs!(pl.minimum_bytes => min_b, pl.ideal_bytes => ideal, pl.geometry.blocks => blks,
                 pl.resource_control() => flags, pl.pressure => press);
        }
    }

    #[test]
    fn test_graph_release_spares_traversal() {
        use kernel::dma_fence::RawDmaFence;
        use queue::{graph_release as gr, GraphRelease as GR};
        eqs!(gr(true, false, false, false, false, false, true) => GR::Quarantine { kill: false },
             gr(true, false, false, false, false, true, true) => GR::Quarantine { kill: true },
             gr(true, false, true, false, false, false, true) => GR::Release);
        let slot = stamp_slot!(32);
        let (f, s) = ok!(slot.push(true));
        slot.set_ray(s, true, true);
        checks!(slot.traversal_running());
        slot.time_out_all(ETIMEDOUT);
        checks!(shim::fence_is_signaled(f.raw()), slot.traversal_running());
        eqs!(slot.in_flight() => 0, slot.retire_hardirq(s, 1) => 0);
        checks!(!slot.traversal_running());
        let (_g, s2) = ok!(slot.push(true));
        slot.set_ray(s2, true, true);
        slot.time_out_all(ETIMEDOUT);
        checks!(slot.traversal_running());
        slot.end_held_traversal();
        checks!(!slot.traversal_running());
        let (_h, s3) = ok!(slot.push(true));
        slot.set_ray(s3, true, false);
        slot.time_out_all(ETIMEDOUT);
        checks!(!slot.traversal_running());
    }

    #[test]
    fn test_sksm_long_job_execution_renewals() {
        use fw::{sksm_head_watch, sksm_renewal, HeadWatch, Renewal};
        let (mut h, mut short) = (HeadWatch::default(), HeadWatch::default());
        for at in [2000, 4000, 6000, 8000] {
            assert_eq!(sksm_renewal(&mut h, at, 2000, true, false, None), Some(Renewal::Execution));
        }
        eqs!(h.execution => 4, sksm_renewal(&mut h, 10_000, 2000, true, false, None) => None,
             sksm_renewal(&mut h, 10_000, 2000, true, true, None) => Some(Renewal::Shared),
             sksm_renewal(&mut short, 2000, 2000, false, false, None) => None,
             sksm_head_watch(5, Some(h.account()), 2_000_000_000).execution => 4);
    }

    #[test]
    fn test_rt_g17p_render_blocks_match_stock() {
        for (c, cl) in [(5, 1), (6, 1), (8, 1), (10, 1), (16, 2), (20, 2)] {
            assert_eq!(rt::g17p_render_blocks(c, cl, [0, 0], 1), Ok(44));
        }
        for (c, cl, scs, d, want) in [
            (32, 4, [0, 0], 1, Ok(96)), (40, 4, [0, 0], 1, Ok(120)), (8, 4, [0, 0], 1, Ok(44)),
            (64, 8, [0, 0], 2, Ok(192)), (80, 8, [0, 0], 2, Ok(240)),
            (20, 2, [64, 64], 1, Ok(44 + 12)), (32, 4, [64, 64], 1, Ok(96 + 19)),
            (40, 4, [64, 64], 1, Ok(120 + 23)), (0, 4, [0, 0], 1, Err(EINVAL)),
            (32, 0, [0, 0], 1, Err(EINVAL)), (400, 4, [0, 0], 1, Err(E2BIG)),
            (5, 1, [989, 989], 1, Ok(84)), (6, 1, [989, 989], 1, Ok(91)),
        ] { assert_eq!(rt::g17p_render_blocks(c, cl, scs, d), want); }
    }

    #[test]
    fn test_render_scs_reservation() {
        let layout = 0x0130_0000_6001_0070;
        let a18 = ok!(chip::CHIPS.iter().find(|c| c.chip_id == 0x8140));
        let m5 = ok!(chip::CHIPS.iter().find(|c| c.chip_id == 0x6050));
        eqs!(queue::render_scs_pages(a18, 5, 1, [layout, 0]) => Ok([989, 0]),
             queue::render_scs_pages(m5, 20, 2, [0, 0]) => Ok([0, 0]),
             queue::render_scs_pages(m5, 20, 2, [layout, layout]).err() => Some(EOPNOTSUPP),
             queue::render_scs_pages(a18, 5, 1, [0xffff_ffff_ffff_ffff, 0]).err() => Some(EINVAL));
    }

    #[test]
    fn test_g17p_pool_window() {
        use target::{VaArena, G17P_POOL_MAX_BYTES, G17P_POOL_WINDOW};
        let [lo, hi] = G17P_POOL_WINDOW;
        let bytes = |blocks| queue::SksmPoolLayout::g17p_with_blocks(true, 0, blocks).total as u64;
        let (pool, pg) = (bytes(91), chip::PAGE_SIZE as u64);
        eqs!((lo.start, lo.end) => (0x70_4400_0000, 0x70_6000_0000),
             (hi.start, hi.end) => (0x70_e000_0000, 0x71_0000_0000),
             pool => 0x21_0000 + 91 * 0x10_0000);
        checks!(lo.start >= 0x70_4400_0000 && lo.end <= 0x70_6000_0000,
                hi.start >= 0x70_e000_0000 && hi.end <= 0x71_0000_0000);
        let (mut a, mut b) = (VaArena::new(lo.start, lo.end), VaArena::new(hi.start, hi.end));
        for i in 0..4 { assert_eq!(a.try_alloc(pool, pg), Ok(Some(lo.start + i * pool))); }
        assert_eq!(a.try_alloc(pool, pg), Ok(None));
        checks!(a.contains(lo.start + pool) && !a.contains(lo.end),
                bytes(509) <= G17P_POOL_MAX_BYTES && bytes(510) > G17P_POOL_MAX_BYTES);
        a.free(lo.start + pool);
        let a18 = ok!(chip::CHIPS.iter().find(|c| c.chip_id == 0x8140));
        eqs!(a.try_alloc(pool, pg) => Ok(Some(lo.start + pool)), a.alloc(pool, pg) => Err(ENOMEM),
             queue::g17p_pool_fits(509) => Ok(()), queue::g17p_pool_fits(510) => Err(E2BIG),
             queue::g17p_pool_fits(rt::G17P_MAX_BLOCKS) => Err(E2BIG),
             b.try_alloc(bytes(509), pg) => Ok(Some(hi.start)),
             queue::pool_va_room(Ok(())) => Ok(Some(())),
             queue::pool_va_room(Err(ENOSPC)) => Ok(None),
             queue::pool_va_room(Err(ENOMEM)) => Err(ENOMEM),
             queue::POOL_VA_LIMIT_NS => 30_000_000_000,
             queue::render_scs_pages(a18, 6, 1, [0x0130_0000_6001_0070; 2]) => Ok([989, 989]));
    }

    #[test]
    fn test_rt_classic_seeds_match_stock() {
        use rt::classic::*;
        let a = Seeds { needed: 52 * 512, pool: 87 * 512 };
        let b = Seeds { needed: 90 * 512, pool: 0 };
        eqs!(MAX_SCS_SEEDS => 126 * 512, window_bytes(MAX_SCS_SEEDS) => POOL_WINDOW,
             freelist_records(BASE_SEEDS) => 16384, freelist_records(BASE_SEEDS + 512) => 0x80000,
             freelist_bytes(BASE_SEEDS) => 0x2_0000, freelist_bytes(BASE_SEEDS + 512) => 0x40_0000,
             (row_words(BASE_SEEDS), row_words(95 * 512)) => (128, 760),
             required_seeds(20, &[989, 989]) => Ok(95 * 512), 95 * 512 * SEED_BYTES => 190 << 20,
             required_seeds(18, &[989]) => Ok(52 * 512), pool_seeds(18, [989, 0]) => Ok(87 * 512),
             pool_seeds(10, [989, 0]) => Ok(56 * 512), Seeds::compute(18, 989) => Ok(a),
             Seeds::compute(18, 0) => Ok(Seeds::default()),
             required_seeds(20, &[]) => Ok(BASE_SEEDS), required_seeds(20, &[0]) => Ok(BASE_SEEDS),
             required_seeds(20, &[0xffff]) => Err(E2BIG), Seeds::compute(20, 0xffff) => Err(E2BIG),
             required_seeds(0, &[1]) => Err(EINVAL), pool_seeds(20, [1400, 0]) => Ok(72 * 512),
             Seeds::default().fold(a).fold(b) => Seeds { needed: 90 * 512, pool: 90 * 512 });
    }

    #[test]
    fn test_classic_base_manager_per_vm() {
        let mut page = [0xffu8; 0x108];
        for va in [fw_va(0x40_0000), fw_va(0x40_4000)] {
            vm::init_classic_base_manager(&mut page, va);
            check_words!(rd64, &page; 0 => va, 0x14 => 0x70_0600_0000, 0x30 => 0x70_0602_0000,
                         0x4c => va + 0x100, 0x54 => 0, 0x100 => 0);
            page.fill(0xaa);
        }
    }

    #[test]
    fn test_classic_scs_units() {
        let seeds = 95 * 512;
        let r = vm::classic_scs_ranges(0, seeds);
        let r1 = vm::classic_scs_ranges(1, rt::classic::MAX_SCS_SEEDS);
        let (pool, q) = (r[0].0, |l, i| vm::classic_uma_qword(l, i, r[0].0, seeds));
        eqs!(r[0] => (0x70_6000_0000, 190 << 20), r[1] => (0x70_6000_0000 + (190 << 20), 0x40_0000),
             r[2] => (0x70_b802_0000, 0x4000), r[3] => (0x70_b803_0000, 0x4000),
             r[4] => (0x70_b808_0000, 0x4_0000), r[5] => (0x70_b804_0000, 0x4000),
             (r1[0].0, r1[2].0) => (0x70_7000_0000, 0x70_bc02_0000),
             r1[1].0 + r1[1].1 => 0x70_8000_0000,
             (q(false, 0), q(false, 1)) => (pool, pool + 0x1000),
             q(false, seeds as usize - 1) => pool + (u64::from(seeds) - 1) * 0x1000,
             q(false, seeds as usize) => 0, (q(true, 0), q(true, 1)) => ((1 << 61) | pool, 0),
             q(true, 8 * 94) => (1 << 61) | (pool + 94 * 0x20_0000), q(true, 8 * 95) => 0);
        for i in [0, 8191, 8192, 8, 15 * 8, 16 * 8] {
            let l = i % 8 == 0 && i < 16 * 8;
            eqs!(vm::classic_uma_seed_qword(l, i, pool) => vm::classic_uma_qword(l, i, pool, 8192));
        }
        let mut d = [0u8; 0xa0];
        vm::encode_classic_compute_uma_manager(
            &mut d, fw_va(0x40_0000), 2, r[1].0, r[2].0, fw_va(0x40_0100), seeds,
            rt::classic::freelist_records(seeds),
        );
        check_words!(rd64, &d; 0x00 => fw_va(0x40_0000), 0x14 => r[1].0,
                     0x30 => r[2].0, 0x4c => fw_va(0x40_0100));
        check_words!(rd32, &d; 0x08 => 2, 0x10 => 2, 0x1c => 0x80000, 0x24 => seeds, 0x2c => seeds,
                     0x40 => 4, 0x48 => 760, 0x5c => 1, 0x84 => 1, 0x94 => 2);
    }

    #[test]
    fn test_classic_compute_ray_words() {
        let mut buf = kbuf!(0x1000);
        let base = cmd::ComputeEncodeParams {
            desc_low_va: 0x70_0000_0000, desc_fw_va: fw_va(0x10_0000), cdm_base_va: 0x10_0000_4000,
            cdm_end_va: 0x10_0000_8000, usc_exec_base: 0x10_0000_0000, preempt_va: fw_va(0x20_0000),
            stamp_va: fw_va(0x30_0000), context_id: 5, stamp_val: 0x100, event_slot: 15,
            uma_slot: 1, ..Default::default()
        };
        cmd::encode_classic_compute(&mut buf, None, &base);
        let plain = desc_regs_at(&buf, 0x20, 0x728);
        eqs!(plain.len() => 25, ok!(plain.first()).0 => 0x1a510,
             rt_reg(&plain, 0x017d9) => None, *ok!(buf.get(0x940)) => 0);
        check_rt_regs(&plain, &[
            (0x1a089, 0), (0x101d1, 0), (0x0d479, 0), (0x1a0e9, 8), (0x107a1, 0xff_0000),
        ]);
        let q = mesa_ray_query(0x0130_0000_6001_0070, 0x10_0040_0000);
        let ray = ok!(rt::ComputeRay::new(&q, rt::Tier::Classic));
        cmd::encode_classic_compute(&mut buf, None, &cmd::ComputeEncodeParams { ray, ..base });
        let (v, tables) = (desc_regs_at(&buf, 0x20, 0x728), ray.tables.gen1_words());
        check_rt_tbl(&v, [0x1a089, 0x1a091, 0x1a059, 0x1a061, 0x1a0b9, 0x1a0c1], tables);
        check_rt_regs(&v, &[
            (0x101d1, 0x403dd), (0x0d479, 0x2c), (0x1a0e9, 0x70), (0x107a1, 0x160_0000),
        ]);
        eqs!(v.len() => 27, *ok!(v.first()) => (0x017e1, 1), *ok!(v.last()) => (0x017d9, 1),
             ok!(v.get(25)).0 => 0x10071, tables[0] => 0x10_0040_0080, *ok!(buf.get(0x940)) => 1);
        let (mut t, mut aux) = (q, q);
        t.scs_layout = 0; aux.auxiliary = 8;
        let pt = cmd::ComputeEncodeParams {
            ray: ok!(rt::ComputeRay::new(&t, rt::Tier::Classic)), ..base
        };
        cmd::encode_classic_compute(&mut buf, None, &pt);
        let v = desc_regs_at(&buf, 0x20, 0x728);
        eqs!((v.len(), ok!(v.first()).0) => (25, 0x1a510), *ok!(buf.get(0x940)) => 0,
             rt_reg(&v, 0x1a089) => Some(0x10_0040_0080), rt_reg(&v, 0x0d479) => Some(0),
             rt::ComputeRay::new(&aux, rt::Tier::Classic).err() => Some(EINVAL));
        for s in crate::chip::CHIPS.iter().filter(|s| s.is_classic()) {
            assert_eq!(ring::rt_tier(s), rt::Tier::Classic);
        }
    }

    #[test]
    fn test_classic_g15s_vertex_clustering() {
        let mut pkt = ring::DecodedCmd::zeroed().render;
        pkt.width_px = 1920;
        pkt.height_px = 1080;
        pkt.layers = 1;
        pkt.samples = 1;
        pkt.utile_width_px = 32;
        pkt.utile_height_px = 32;
        let geo = cmd::ClassicGeometry::new(&pkt, 0x70_2001_0000, 2, 15);
        assert!(cmd::classic_cluster_eligible(&pkt, &geo, true, 2, 1));
        assert!(cmd::classic_cluster_eligible(&pkt, &geo, true, 4, 1));
        assert!(cmd::classic_cluster_eligible(&pkt, &geo, true, 8, 1));
        assert!(!cmd::classic_cluster_eligible(&pkt, &geo, true, 2, 0));
        assert!(!cmd::classic_cluster_eligible(&pkt, &geo, true, 1, 1));
        assert!(!cmd::classic_cluster_eligible(&pkt, &geo, false, 2, 1));

        let mut pkt_16 = pkt;
        pkt_16.utile_width_px = 16;
        let geo_16 = cmd::ClassicGeometry::new(&pkt_16, 0x70_2001_0000, 2, 15);
        assert!(!cmd::classic_cluster_eligible(&pkt_16, &geo_16, true, 2, 1));
        assert!(cmd::classic_cluster_eligible(&pkt_16, &geo_16, true, 2, 2));

        let mut pkt_msaa = pkt;
        pkt_msaa.samples = 4;
        let geo_msaa = cmd::ClassicGeometry::new(&pkt_msaa, 0x70_2001_0000, 2, 15);
        assert!(!cmd::classic_cluster_eligible(&pkt_msaa, &geo_msaa, true, 2, 2));
        assert!(cmd::classic_cluster_eligible(&pkt_msaa, &geo_msaa, true, 2, 3));

        let mut pkt_few = pkt;
        pkt_few.render_flags = uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_FEW_PRIMITIVES;
        assert!(!cmd::classic_cluster_eligible(&pkt_few, &geo, true, 2, 3));

        let mut pkt_nocl = pkt;
        pkt_nocl.render_flags =
            uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_NO_VERTEX_CLUSTERING;
        assert!(!cmd::classic_cluster_eligible(&pkt_nocl, &geo, true, 2, 3));
        assert!(!cmd::classic_cluster_eligible(&pkt_nocl, &geo, true, 8, 3));

        let cl = ok!(cmd::ClassicClusterLayout::new_for(
            &geo,
            0x70_8000_0000,
            0x70_2006_0000,
            2,
            vm::PB_HEAP_BYTES as u64,
        )
        .ok_or(EINVAL));
        eqs!(
            cl.segment_control => 0x0020_0440,
            cl.segment_index => 4,
            cl.pb_pages => 0x3c,
            cl.m1 - cl.m4 => 0x1c00,
            vm::CLASSIC_CT_PTE => uat::PTE_GPU_SHARED_RW
        );
        assert!(cl.ct_bytes <= vm::CLASSIC_CT_BYTES as u64);
        assert!(cl.meta_bytes <= cmd::CLASSIC_CT_META_2C_BYTES as u64);
        checks!(
            queue::classic_needs_clustered_ta_barrier(true, true, 0x100, false, 0),
            !queue::classic_needs_clustered_ta_barrier(true, false, 0x100, false, 0),
            !queue::classic_needs_clustered_ta_barrier(false, true, 0x100, false, 0),
            !queue::classic_needs_clustered_ta_barrier(true, true, 0, false, 0),
            !queue::classic_needs_clustered_ta_barrier(true, true, 0x100, true, 0x100),
            !queue::classic_needs_clustered_ta_barrier(true, true, 0x100, true, 0x200),
            queue::classic_needs_clustered_ta_barrier(true, true, 0x200, true, 0x100)
        );

        let cl4 = ok!(cmd::ClassicClusterLayout::new_for(
            &geo,
            0x70_8000_0000,
            0x70_2006_0000,
            4,
            vm::PB_HEAP_BYTES as u64,
        )
        .ok_or(EINVAL));
        eqs!(cl4.segment_control => 0x0028_0540, cl4.segment_index => 4, cl4.pb_pages => 0x5c);
        assert!(cl4.meta_bytes <= cmd::CLASSIC_CT_META_4C_BYTES as u64);

        let (mut w, mut q) = (kbuf!(0xca0), kbuf!(0x380));
        let (r, p) = (cmd::ClassicRenderRefs::default(), cmd::ClassicPassRefs::default());
        let none = rt::StageRay::default();
        cmd::encode_classic_ta_v26(&mut w, &mut q, true, &r, &p, &pkt, &geo, Some(&cl), 5, 0x100, &none);
        let v = desc_regs_at(&w, 0x40, 0x748);
        eqs!(
            rt_reg(&v, 0x1c041) => Some(cl.ct - cmd::COMPACT_USER_BASE),
            rt_reg(&v, 0x1c9d0) => Some(cl.ct - cmd::COMPACT_USER_BASE),
            rt_reg(&v, 0x1c948) => Some(cl.m2 - cmd::COMPACT_USER_BASE),
            rt_reg(&v, 0x1c888) => Some(cl.m3 - cmd::COMPACT_USER_BASE),
            rt_reg(&v, 0x1c890) => Some(0x0020_0440),
            rt_reg(&v, 0x1c918) => Some(4),
            rt_reg(&v, 0x16c41) => Some(cl.m4 - cmd::COMPACT_USER_BASE),
            rt_reg(&v, 0x1ca40) => Some(cl.m4 - cmd::COMPACT_USER_BASE),
            rt_reg(&v, 0x1c9a8) => Some(0x3c),
            rt_reg(&v, 0x1c920) => Some(cl.m1 - cmd::COMPACT_USER_BASE)
        );
    }

    #[test]
    fn test_classic_render_ray_words() {
        let (mut w, mut q) = (kbuf!(0xca0), kbuf!(0x380));
        let (r, p, geo) = (cmd::ClassicRenderRefs::default(), cmd::ClassicPassRefs::default(),
                           cmd::ClassicGeometry::default());
        let pkt = ring::DecodedCmd::zeroed().render;
        let ray = ok!(rt::StageRay::new(&mesa_ray_query(0x0130_0000_6001_0070, 0x10_0040_0000)));
        let (none, tbl) = (rt::StageRay::default(), ray.tables.gen1_words());
        for g15s in [false, true] {
            let base_n = if g15s { 74 } else { 66 };
            cmd::encode_classic_ta_v26(&mut w, &mut q, g15s, &r, &p, &pkt, &geo, None, 5, 0x100, &none);
            let v = desc_regs_at(&w, 0x40, 0x748);
            eqs!(v.len() => base_n, rt_reg(&v, 0x017d9) => None, rd32(&q, 0x60) => 0);
            check_rt_regs(&v, &[(0x1a099, 0), (0x0d471, 0), (0x1a0f1, 8), (0x10799, 0xff_0000)]);
            cmd::encode_classic_ta_v26(&mut w, &mut q, g15s, &r, &p, &pkt, &geo, None, 5, 0x100, &ray);
            let v = desc_regs_at(&w, 0x40, 0x748);
            check_rt_tbl(&v, [0x1a099, 0x1a0a1, 0x1a069, 0x1a071, 0x1a0c9, 0x1a0d1], tbl);
            check_rt_regs(&v, &[
                (0x101c9, 0x403dd), (0x0d471, 0x2c), (0x1a0f1, 0x70), (0x10799, 0x160_0000),
            ]);
            eqs!(v.len() => base_n + 2, *ok!(v.first()) => (0x017e1, 1),
                 *ok!(v.last()) => (0x017d9, 1), rd32(&q, 0x60) => 1);
            cmd::encode_classic_fs_v26(&mut w, &mut q, g15s, &r, &p, &pkt, &geo, 5, 0x100, &none);
            let v = desc_regs_at(&w, 0x80, 0x788);
            eqs!(v.len() => 82, rd32(&q, 0x78) => 0);
            check_rt_regs(&v, &[(0x10791, 0xff_0200), (0x1a0f9, 8)]);
            cmd::encode_classic_fs_v26(&mut w, &mut q, g15s, &r, &p, &pkt, &geo, 5, 0x100, &ray);
            let v = desc_regs_at(&w, 0x80, 0x788);
            check_rt_tbl(&v, [0x1a0a9, 0x1a0b1, 0x1a079, 0x1a081, 0x1a0d9, 0x1a0e1], tbl);
            check_rt_regs(&v, &[
                (0x101c1, 0x403dd), (0x0d469, 0x2c), (0x1a0f9, 0x70), (0x10791, 0x160_0200),
            ]);
            eqs!(v.len() => 84, *ok!(v.first()) => (0x1739, 1), *ok!(v.get(1)) => (0x017e1, 1),
                 *ok!(v.last()) => (0x017d9, 1), rd32(&q, 0x78) => 1);
        }
    }

    #[test]
    fn test_classic_render_scs() {
        use rt::classic::Seeds;
        let layout = 0x0130_0000_6001_0070;
        for spec in crate::chip::CHIPS.iter().filter(|s| s.is_classic()) {
            let supported = spec.classic_layout().supports_render_scs;
            assert_eq!(ring::render_ray(spec), supported);
            if supported {
                assert_eq!(
                    queue::render_scs_pages(spec, 18, 3, [layout, layout]),
                    Ok([989, 989])
                );
                assert_eq!(
                    queue::render_scs_pages(spec, 18, 3, [0x1460_0000_6000_0000, 0]).err(),
                    Some(E2BIG)
                );
            } else {
                assert_eq!(
                    queue::render_scs_pages(spec, 18, 3, [layout, layout]).err(),
                    Some(EOPNOTSUPP)
                );
            }
        }
        let r = vm::classic_scs_render_ranges(95 * 512);
        let max = vm::classic_scs_render_ranges(rt::classic::MAX_SCS_SEEDS);
        let wide_max = vm::classic_scs_render_ranges(rt::classic::MAX_WIDE_RENDER_SEEDS);
        let mk = |n: u32, p: u32| Ok(Seeds { needed: n * 512, pool: p * 512 });
        eqs!(Seeds::render(20, 2, [989, 989], [989, 989]) => mk(95, 95),
             Seeds::render(18, 2, [989, 0], [989, 989]) => mk(52, 87),
             Seeds::render(18, 2, [989, 989], [989, 0]) => Err(EINVAL),
             Seeds::render(18, 2, [1, 0], [0, 0]) => Err(EINVAL),
             Seeds::render(18, 2, [0, 0], [0, 0]) => Ok(Seeds::default()),
             /* Wide 512 MiB render SCS on >=4-cluster Classic GPUs (40-core G15C: 173 rows);
              * <=2-cluster parts and compute pools keep the 256 MiB (126-row) cap. */
             rt::classic::render_max_seeds(2) => rt::classic::MAX_SCS_SEEDS,
             rt::classic::render_max_seeds(4) => rt::classic::MAX_WIDE_RENDER_SEEDS,
             Seeds::render(40, 2, [989, 989], [989, 989]) => Err(E2BIG),
             Seeds::render(40, 4, [989, 989], [989, 989]) => mk(173, 173),
             Seeds::render(40, 4, [989, 0], [989, 989]) => mk(95, 173),
             Seeds::render(40, 4, [1525, 1525], [1525, 1525]) => Err(E2BIG),
             Seeds::compute(40, 1500) => Err(E2BIG),
             r[0] => (0x70_d000_0000, 190 << 20), r[1] => (0x70_d000_0000 + (190 << 20), 0x40_0000),
             r[2] => (0x70_1212_0000, 0x4000), r[3] => (0x70_1213_0000, 0x4000),
             max[1].0 + max[1].1 => 0x70_e000_0000,
             wide_max[1].0 + wide_max[1].1 => 0x70_f000_0000);
    }

    #[test]
    fn test_classic_rt_compute_rules() {
        use kernel::dma_fence::RawDmaFence;
        let (a, b) = (stamp_slot!(8), stamp_slot!(9));
        let ((plain, _), (traced, _)) = (ok!(a.push(true)), ok!(b.push(true)));
        let (mut active, mut active_rt) = (KVec::new(), KVec::new());
        ok!(active.push((1u32, plain.clone()), GFP_KERNEL));
        ok!(active.push((1u32, traced.clone()), GFP_KERNEL));
        ok!(active_rt.push((1u32, traced.clone()), GFP_KERNEL));
        let raw = |f: Option<kernel::dma_fence::Fence>| f.map(|f| f.raw());
        let only_rt = [(1u32, traced.clone())];
        eqs!(raw(fw::rt_compute_blocker(&active, &active_rt, 1, true)) => Some(plain.raw()),
             raw(fw::rt_compute_blocker(&active, &active_rt, 1, false)) => Some(traced.raw()),
             fw::classic_long_deadline_ms(0) => 0, fw::classic_long_deadline_ms(5000) => 10_000,
             fw::classic_long_deadline_ms(10_000) => 10_000,
             fw::classic_long_deadline_ms(30_000) => 30_000);
        checks!(fw::rt_compute_blocker(&active, &active_rt, 2, true).is_none(),
                fw::rt_compute_blocker(&only_rt, &active_rt, 1, true).is_none());
    }

    #[test]
    fn test_g17p_render_ray_words_and_kick() {
        use cmd::SksmRenderArgs as RA;
        use kernel::dma_fence::{FenceChain, RawDmaFence};
        use kernel::drm::syncobj::SyncObj;
        use template::Path as TP;
        use CachedFamily::{Context as Ctx, Descriptor as Desc};
        let pkt = uapi::drm_aurora_pkt_render {
            vdm_ctrl_stream_base: 0x5a_fd00_0000, isp_scissor_base: 0x5a_fe00_0000,
            width_px: 256, height_px: 256, layers: 1, samples: 1, sample_size_bytes: 4,
            utile_width_px: 32, utile_height_px: 32, ..Default::default()
        };
        let stage = ok!(rt::StageRay::new(&mesa_ray_query(0x0130_0000_6001_0070, 0x10_0040_0000)));
        let (mut ta, mut fs, base) = (kbuf!(0x9c0), kbuf!(0x2240), render_args(&pkt));
        let (ta0, fs0) = cmd::encode_sksm_render_g17p(&mut ta, &mut fs, &base);
        let (ta_plain, fs_plain) = (desc_regs_at(&ta, 0x60, 0x768), desc_regs_at(&fs, 0xa0, 0x7a8));
        let (ta1, fs1) = cmd::encode_sksm_render_g17p(
            &mut ta, &mut fs, &RA { ray: [stage, stage], ..base });
        let (ta_rq, fs_rq) = (desc_regs_at(&ta, 0x60, 0x768), desc_regs_at(&fs, 0xa0, 0x7a8));
        eqs!((ta_plain.len(), fs_plain.len()) => (73, 89),
             (ta0[0], fs0[0]) => (Some((0x060, 71)), Some((0x0a0, 86))),
             (ta_rq.len(), fs_rq.len()) => (74, 90),
             (ta1[0], fs1[0]) => (Some((0x060, 72)), Some((0x0a0, 87))),
             [0x38, 0x3a, 0x3c].map(|o| rd16(&ta, o)) => [72, 74, 74],
             [0x80, 0x82, 0x84, 0x88].map(|o| rd16(&fs, o)) => [87, 88, 88, 90],
             ta_rq.get(1).copied() => Some((0x017d9, 1)),
             fs_rq.get(1).copied() => Some((0x017d9, 1)), rd32(&ta, 0x8c2) => 1);
        cmd::encode_sksm_render_g17p(&mut ta, &mut fs, &RA { ta_notify: false, ..base });
        assert_eq!(rd32(&ta, 0x8c2), 0);
        for (a, b, c, d, e, w) in [
            (0, 0, 1, 0, 32, true), (5, 0, 1, 0, 32, true), (5, 15, 1, 0, 32, false),
            (8, 16, 16, 0, 32, false), (8, 16, 17, 0, 32, true),
            (9, 16, 17, 0, 32, false), (9, 31, 17, 0, 32, true),
        ] { assert_eq!(cmd::ta_notify_for_depth(a, b, c, d, e), w); }
        let mut tpl = ok!(template::TemplateSlot::new_for(false));
        let (ts, fsz) = (template::G17P_TA_BYTES, template::FRAGMENT_BYTES);
        let (mut s0t, mut s0f) = (kbuf!(ts, 0xa5), kbuf!(fsz, 0x5a));
        let (mut s1t, mut s1f) = (kbuf!(ts, 0x3c), kbuf!(fsz, 0xc3));
        let (mut ft, mut ff) = (kbuf!(ts), kbuf!(fsz));
        let mut p1 = uapi::drm_aurora_pkt_render {
            vdm_ctrl_stream_base: 0x2200_0000, isp_scissor_base: 0x2201_0000,
            isp_dbias_base: 0x2202_0000, isp_oclqry_base: 0x2203_0000,
            depth_clear_value: 0x3f80_0000, isp_bgobjvals: 0x1234_5678,
            sampler_heap: 0x2300_0000, sampler_count: 7, ..pkt
        };
        p1.bg.usc_offset = 0x100; p1.eot.usc_offset = 0x200;
        p1.partial_bg.usc_offset = 0x300; p1.partial_eot.usc_offset = 0x400;
        let a0 = RA { ordinal: 0, ta_notify: true, ..base };
        let a1 = RA {
            pkt: &p1, ordinal: 1, ta_notify: false, fragment_busy: true, ta_kick_ts: 0x101,
            fs_kick_ts: 0x101, pass_seq: 1, stamp_val: 0x101, work_state_word: 0x41,
            ta_ids: 0x6_0000_0009, fs_ids: 0x6_0000_0008,
            ta_desc_low_va: 0x71_0008_8000, fs_desc_low_va: 0x71_0008_c000, ..base
        };
        let a2 = RA {
            pkt: &p1, ordinal: 2, ta_notify: false, fragment_busy: false, ta_kick_ts: 0x102,
            fs_kick_ts: 0x102, pass_seq: 2, stamp_val: 0x102, work_state_word: 0x42,
            ta_ids: 0x7_0000_000b, fs_ids: 0x7_0000_000a, ..base
        };
        let a3 = RA { ordinal: 3, ray: [stage, stage], ..a2 };
        let a4 = RA { ordinal: 4, ta_notify: true, ..a3 };
        let mut enc = |tb: &mut KVec<u8>, fb: &mut KVec<u8>, slot, args: &RA<'_>| {
            Some(template::encode_g17p(
                tb.as_mut_slice().try_into().ok()?, fb.as_mut_slice().try_into().ok()?,
                slot, args, &mut tpl,
            ))
        };
        let ((_, p0), (_, p1p), (rce2, p2)) = (
            ok!(enc(&mut s0t, &mut s0f, 0, &a0)), ok!(enc(&mut s1t, &mut s1f, 1, &a1)),
            ok!(enc(&mut s0t, &mut s0f, 0, &a2)),
        );
        let full_rce2 = cmd::encode_sksm_render_g17p(&mut ft, &mut ff, &a2);
        eqs!(p0 => TP::Full, p1p => TP::Verified, p2 => TP::Patched, rce2 => full_rce2,
             s0t.as_slice() => ft.as_slice(), s0f.as_slice() => ff.as_slice(),
             ok!(enc(&mut s0t, &mut s0f, 0, &a3)).1 => TP::Full,
             ok!(enc(&mut s1t, &mut s1f, 1, &a4)).1 => TP::Verified);
        let feed = |fd: &fw::FeedDetector, id, n, dur, dt, dn, t: &mut u64, now: &mut u64| {
            for _ in 0..n { fd.note(id, *t, *t + dur, *now); *t += dt; *now += dn; }
        };
        let d = fw::FeedDetector::new(fence::COMMAND_TIMESTAMP_HZ);
        let (mut t, mut now) = (24_000, 1_000_000_000);
        feed(&d, 1, 12, 1_200, 240_000, 10_000_000, &mut t, &mut now);
        checks!(!d.wanted(now), !d.bound(now), !d.take_pending());
        feed(&d, 1, 10, 1_200, 3_600, 150_000, &mut t, &mut now);
        checks!(d.wanted(now), d.take_pending(), !d.take_pending());
        let d2 = fw::FeedDetector::new(fence::COMMAND_TIMESTAMP_HZ);
        let (mut t2, mut now2) = (24_000, 2_000_000_000);
        feed(&d2, 2, 10, 240_000, 240_240, 10_010_000, &mut t2, &mut now2);
        checks!(!d2.wanted(now2), d2.gpu_bound(now2));
        d2.begin_shutdown();
        checks!(!d2.bound(now2));
        let exp = |f: &kernel::dma_fence::Fence, qid, ts, gen| {
            fence::export_source(f, fw_src(qid, ts, false, 7, gen, false))
        };
        let arm = |fs: &[*mut _], e| shim::OutFence::new().map(|o| o.arm(fs, e));
        let reject_adopt = |f: &kernel::dma_fence::Fence| {
            let mut w = queue::FwWaits::new();
            checks!(!w.adopt(f, 7, false), !w.has_pending());
        };
        let settle1 = |f: kernel::dma_fence::Fence, own, gen| {
            let (mut ins, mut ws) = (KVec::new(), KVec::new());
            let (mut fail, mut fw) = (false, queue::FwWaits::new());
            checks!(ins.push(f, GFP_KERNEL).is_ok());
            ok!(queue::settle_inputs_max(
                &mut ins, &mut ws, &mut fail, 1, own, false, &mut fw, 7, gen));
            checks!(ins.is_empty(), !fw.has_pending(), !fail);
            assert_eq!(ws.len(), 1);
        };
        let (s1, s2) = (stamp_slot!(10), stamp_slot!(11));
        let ((f1, _), (f2, _)) = (ok!(s1.push(true)), ok!(s2.push(true)));
        exp(&f1, 10, 1, 0); exp(&f2, 11, 2, 0);
        checks!(queue::g17p_fw_wait_representable(0, true),
                queue::g17p_fw_wait_representable(1, false),
                !queue::g17p_fw_wait_representable(2, false),
                !queue::g17p_fw_wait_representable(1, true));
        let mut fw_m = queue::FwWaits::new();
        checks!(fw_m.adopt(&f1, 7, false)); assert_eq!(fw_m.live_count(), 1);
        checks!(fw_m.adopt(&f2, 7, false)); assert_eq!(fw_m.live_count(), 2);
        checks!(!queue::g17p_fw_wait_representable(fw_m.live_count(), false));
        let agg_live = ok!(arm(&[f1.raw(), f2.raw()], None));
        settle1(agg_live.clone(), None, 0);
        reject_adopt(&ok!(arm(&[f1.raw()], Some(EIO))));
        let (anchor, user_tl) = (ok!(SyncObj::new_kunit()), ok!(SyncObj::new_kunit()));
        let (sa, mut latest_f) = (stamp_slot!(12), None);
        for pt in 1..=6u64 {
            let (cf, _) = ok!(sa.push(true));
            exp(&cf, 12, 0x200 + pt, 0);
            let prev = anchor.fence_get();
            anchor.add_point(ok!(FenceChain::new()), &cf, pt);
            let ex = match prev {
                Some(p) => ok!(arm(&[p.raw(), cf.raw()], None)),
                None => cf.clone(),
            };
            user_tl.add_point(ok!(FenceChain::new()), &ex, pt);
            latest_f = Some(cf);
        }
        let pt6 = ok!(ok!(ok!(user_tl.fence_get()).chain_find_seqno(6)));
        let (mut lbuf, mut fw_sc) = ([const { None }; 8], queue::FwWaits::new());
        eqs!(shim::fence_leaves(&pt6, &mut lbuf) => Some(1),
             lbuf[0].as_ref().map(|f| f.raw()) => latest_f.as_ref().map(|f| f.raw()));
        checks!(fw_sc.adopt(&pt6, 7, false)); assert_eq!(fw_sc.live_foreign_count(None), 1);
        let (s_err, tl_err) = (stamp_slot!(13), ok!(SyncObj::new_kunit()));
        let (fe, _) = ok!(s_err.push(true));
        tl_err.add_point(ok!(FenceChain::new()), &fe, 1);
        let scope_err = ok!(arm(&[ok!(tl_err.fence_get()).raw(), f1.raw()], None));
        s_err.abort_all(ENODATA);
        reject_adopt(&scope_err);
        sa.abort_all(EIO);
        let (s_own, s_old, s_cons) = (stamp_slot!(20), stamp_slot!(20), stamp_slot!(20));
        let ((f_own, _), (f_f1, _), (f_f2, _)) =
            (ok!(s_own.push(true)), ok!(s1.push(true)), ok!(s2.push(true)));
        exp(&f_own, 20, 5, 3); exp(&f_f1, 10, 6, 3); exp(&f_f2, 11, 7, 3);
        let (mut fw_own1, mut deps) = (queue::FwWaits::new(), [(0u32, 0u64, 0u64); 4]);
        checks!(fw_own1.adopt(&f_own, 7, false), fw_own1.adopt(&f_f1, 7, false),
                fw_own1.settled(true, 0, 3),
                queue::g17p_fw_wait_representable(fw_own1.live_foreign_count(Some(20)), false));
        eqs!(fw_own1.live_foreign_count(Some(20)) => 1,
             fw_own1.own_fence(20).map(|f| f.raw()) => Some(f_own.raw()),
             fw_own1.first_foreign_fence(Some(20)).map(|f| f.raw()) => Some(f_f1.raw()),
             fw_own1.take_for_qid(true, 0, Some(20), &mut deps) => 1, deps[0].0 => 10);
        settle1(ok!(arm(&[f_own.raw(), f_f1.raw(), f_f2.raw()], None)), Some(20), 3);
        let (f_old, _) = ok!(s_old.push(true));
        exp(&f_old, 20, 1, 2);
        let (mut fw_old, mut fw_oe) = (queue::FwWaits::new(), queue::FwWaits::new());
        checks!(fw_old.adopt(&f_old, 7, false), !fw_old.settled(true, 0, 3));
        let (f_cons, st_cons) = ok!(s_cons.push(true));
        s_cons.set_producer(st_cons, &f_f1); s_cons.set_producer(st_cons, &f_own);
        checks!(fw_oe.adopt(&f_own, 7, false));
        s_own.abort_all(ENODATA);
        checks!(!fw_oe.settled(true, 0, 3));
        eqs!(s_cons.retire_hardirq(st_cons, 1) => 1,
             shim::fence_error(f_cons.raw()) => ECANCELED.to_errno());
        s_old.abort_all(EIO);
        let mut fw_err = queue::FwWaits::new();
        checks!(fw_err.adopt(&f1, 7, false), fw_err.adopt(&f2, 7, false));
        s2.abort_all(ENODATA);
        checks!(!fw_err.settled(true, 0, 0), fw_err.has_pending());
        reject_adopt(&agg_live);
        s1.abort_all(EIO);
        let mut b = fw::FwCachedBudget::default();
        for _ in 0..fw::FW_CACHED_CTX_MAX {
            checks!(b.can_reserve(Ctx, 0xc000)); b.commit_reserve(Ctx, 0xc000);
        }
        checks!(!b.can_reserve(Ctx, 0xc000));
        let (chunk, mut dn) = (512 * 1024, 0usize);
        while b.can_reserve(Desc, chunk) { b.commit_reserve(Desc, chunk); dn += 1; }
        checks!(dn > 0, b.desc_bytes <= fw::FW_CACHED_DESC_MAX_BYTES,
                b.total_objs <= fw::FW_CACHED_MAX_OBJS, !b.can_reserve(Desc, chunk));
        b.rollback_reserve(Desc, chunk); checks!(b.can_reserve(Desc, chunk));
        b.mark_released();
        checks!(b.is_released(), !b.can_reserve(Ctx, 0xc000), !b.can_reserve(Desc, chunk));
        b.reset(); checks!(!b.is_released(), b.can_reserve(Ctx, 0xc000));
        let (mut cdesc, mut ke) = (kbuf!(0x1000), [0u8; 0x200]);
        let mcnt = ok!(cmd::write_sksm_compute_mcache_g17p(
            &mut cdesc, 6, &[(0x10_0000_0000, 0x10_0400_0000)]));
        let mva = 0x71_0008_0000u64 + cmd::G17P_MCACHE_OFFSET as u64;
        cmd::set_sksm_kick_entry_mcache(&mut ke, mva, mcnt);
        eqs!(mcnt => 1, rd64(&ke, 0) & (1u64 << 58) => 1u64 << 58, rd64(&ke, 8) => (mva >> 5) << 6,
             rd64(&cdesc, cmd::G17P_MCACHE_OFFSET)
                 => (0x10_0000_0000u64 / 0x80) | (6u64 << 41) | (0x118u64 << 47),
             rd64(&cdesc, cmd::G17P_MCACHE_OFFSET + 8)
                 => (0x10_0400_0000u64 / 0x80) | (1u64 << 41) | (1u64 << 43));
        let tbl = stage.tables.gen1_words();
        check_rt_tbl(&ta_rq, [0x1a099, 0x1a0a1, 0x1a069, 0x1a071, 0x1a0c9, 0x1a0d1], tbl);
        check_rt_regs(&ta_rq, &[
            (0x101c9, 0x403dd), (0x0d471, 8), (0x1a0f1, 0x70), (0x10799, 0x160_0000),
        ]);
        check_rt_tbl(&fs_rq, [0x1a0a9, 0x1a0b1, 0x1a079, 0x1a081, 0x1a0d9, 0x1a0e1], tbl);
        check_rt_regs(&fs_rq, &[
            (0x101c1, 0x403dd), (0x0d469, 8), (0x1a0f9, 0x70), (0x10791, 0x160_0200),
        ]);
        let others = |v: &[(u32, u64)]| v.iter().filter(|&&(r, _)| r != 0x017d9).count();
        eqs!(rt_reg(&fs_plain, 0x10791) => Some(0xff_0200),
             (others(&ta_rq), others(&fs_rq)) => (73, 89));
        checks!(ta_rq.iter().filter(|&&(r, _)| r != 0x017d9).zip(ta_plain.iter())
                .all(|(&(a, _), &(b, _))| a == b));
        let mut ke = [0u8; 0x200];
        for scs in [false, true] {
            cmd::encode_sksm_render_kick_entry(
                &mut ke, false, true, 7, 2, 1, 0, &[], 0, 0x70_6400_0000,
                0, 32, fs1, false, None, scs,
            );
            assert_eq!(rd64(&ke, 0) >> 61 & 1, u64::from(scs));
        }
    }

    #[test]
    fn test_classic_priv_cluster_layout() {
        use core::ptr::null_mut as nm;
        let spec = ok!(chip::lookup_by_id(0x8132));
        let (prof, opp) = (abi::select_profile(spec, nm()), chip::OppTable::load(nm(), false, 720));
        let e = initdata::FwBuf::empty;
        let mk = |v: &mut KVVec<u8>, gpu_va| initdata::FwBuf {
            cpu: v.as_mut_ptr(), pages_ptr: core::ptr::null(), nr_pages: 0, gpu_va, size: v.len(),
        };
        let vb = |gpu_va| initdata::FwBuf { gpu_va, ..e() };
        let (mut root, mut bundle) = (wire_buf(prof.initdata_root_size), wire_buf(0x8000));
        let mut priv_c = wire_buf(initdata::CLASSIC_PRIV_CLUSTER_SIZE);
        let (mut hwdata_b, mut policy) = (wire_buf(0x8000), wire_buf(0x4000));
        let (bva, pva) = (fw_va(0x12_c000), fw_va(0x13_8000));
        let log_buf = initdata::FwBuf {
            gpu_va: fw_va(0x11_8000), size: initdata::CLASSIC_LOG_BUF_SIZE, ..e()
        };
        let mut data = initdata::InitData {
            profile: prof, root: mk(&mut root, fw_va(0x10_0000)),
            region_a: vb(fw_va(0x10_8000)), fwctl: vb(fw_va(0x11_0000)), log_buf,
            bundle: mk(&mut bundle, bva), priv_cluster: mk(&mut priv_c, pva),
            hwdata_b: mk(&mut hwdata_b, fw_va(0x23_c000)),
            policy: mk(&mut policy, fw_va(0x24_8000)),
            qos: e(), zero_page: e(), pb_desc: e(), page_pool_desc: e(), comp_ring0: e(),
            comp_ring1: e(), lower_uma: vb(fw_va(0x25_0000)), lower_param: vb(fw_va(0x25_c000)),
            pri_ctrl_state: nm(), sec_ctrl_state: nm(), pri_devctl_ring: nm(),
            sec_devctl_ring: nm(), event_state: nm(), event_ring: nm(), sec_event_state: nm(),
            sec_event_ring: nm(), work_states: [nm(); 12], work_rings: [nm(); 12],
            ready_ctrl_word: nm(), pri_devctl_prod: 0,
        };
        initdata::populate_classic_bundle(spec, 0, None, &opp, 10, &mut data);
        let off = |va: u64| { assert!(va >= pva); (va - pva) as usize };
        let bo = |o: usize| off(rd64(&bundle, 0x3000 + o));
        let regions = [
            (bo(0x1a0), 0x30), (bo(0x1c0), 0x30),
            (off(rd64(&root, core::mem::offset_of!(abi::FwRoot, status_a_va))), 0x20),
            (bo(0x1e0), 0x30), (bo(0x1f0), 0x30), (off(rd64(&hwdata_b, 0x3b98)), 0x4),
            (bo(0x1d0), 0x1b0), (bo(0x20), 12 * 0x40), (bo(0x1b8), 0x4000), (bo(0x1c8), 0x4800),
            (bo(0x1e8), 0x4800),
            (off(rd64(&root, core::mem::offset_of!(abi::FwRoot, status_b_va))), 0xedd0),
            (bo(0x2c8), 0x4000), (bo(0x254), 0xc18), (bo(0x25c), 0x1248), (bo(0x264), 0xe10),
            (bo(0x26c), 0x60), (bo(0x38), 12 * 0x2000), (bo(0x1d8), 0x28800),
            (bo(0x200), 0x79800), (bo(0x1f8), 0x9000),
        ];
        for (i, &(sa, la)) in regions.iter().enumerate() {
            let ea = sa + la;
            assert!(ea <= initdata::CLASSIC_PRIV_CLUSTER_SIZE);
            for &(sb, lb) in &regions[i + 1..] { assert!(ea <= sb || sb + lb <= sa); }
        }
    }

    #[test]
    fn test_t8122_g15g_initdata_and_mmio_invariants() {
        use core::ptr::null_mut as nm;
        let g15g = ok!(chip::lookup_by_id(0x8122));
        let g15s = ok!(chip::lookup_by_id(0x6030));
        let g15c = ok!(chip::lookup_by_id(0x6031));
        let g16g = ok!(chip::lookup_by_id(0x8132));

        /* G15G ClassicHandoff contract matches g16/hw.rs::t8122 (apple,m3-handoff-version v2)
         * and validates 27.2.x structural segment layout (ascending 16 KiB-aligned kernel-half VAs). */
        let h = ok!(g15g.classic_layout().handoff.as_ref());
        let valid_vas = [
            0xffff_fc00_0000_0000,
            0xffff_fc00_0006_4000,
            0xffff_fc00_0011_8000,
        ];
        eqs!(h.property => c"apple,m3-handoff-version",
            g15g.classic_layout().main_core_slots => None,
            g15g.classic_layout().supports_render_scs => true,
            g15g.classic_fs_uma_ptc() => 0x9f_0040_0020);
        checks!(
            abi::validate_classic_handoff(h, 2, [27, 2, 0], valid_vas, [0x1, 0x10, 0x0]),
            abi::validate_classic_handoff(
                h,
                2,
                [27, 2, 1],
                [0xffff_fc00_0000_4000, 0xffff_fc00_0008_0000, 0xffff_fc00_0020_0000],
                h.seg_flags,
            ),
            !abi::validate_classic_handoff(h, 2, [14, 8, 3], valid_vas, h.seg_flags),
            !abi::validate_classic_handoff(h, 1, [27, 2, 0], valid_vas, h.seg_flags),
            !abi::validate_classic_handoff(
                h,
                2,
                [27, 2, 0],
                [valid_vas[0] + 0x1000, valid_vas[1], valid_vas[2]],
                h.seg_flags,
            ),
            !abi::validate_classic_handoff(
                h,
                2,
                [27, 2, 0],
                [valid_vas[1], valid_vas[0], valid_vas[2]],
                h.seg_flags,
            ),
            !abi::validate_classic_handoff(
                h,
                2,
                [27, 2, 0],
                [0x1_0000_0000, valid_vas[1], valid_vas[2]],
                h.seg_flags,
            ),
            !abi::validate_classic_handoff(h, 2, [27, 2, 0], valid_vas, [0x1, 0x20, 0x0]),
        );

        /* MMIO_PROFILE_G15G: 16 windows, zero overlap with empty_rw_mask, exact regmap entries. */
        eqs!(g15g.mmio.windows.len() => 16, g15g.mmio.max_slots => 60);
        let mut seen = 0u64;
        for w in g15g.mmio.windows {
            checks!(w.slot < g15g.mmio.max_slots);
            let bit = 1u64 << w.slot;
            eqs!(seen & bit => 0, g15g.mmio.empty_rw_mask & bit => 0);
            seen |= bit;
        }
        let esz = core::mem::size_of::<abi::FwRegmapEntry>();
        let mut hw = kbuf!(0x2000);
        initdata::populate_mmio_regmap(g15g, g15g.default_sgx_phys, None, &mut hw);
        let s = |slot: usize| 0x640 + slot * esz;
        check_words!(rd64, &hw;
            s(0) => 0x2_d101_4000, s(3) => 0x2_201c_4000, s(12) => 0x3_1145_c000,
            s(17) => 0x2_9000_0000, s(33) => 0x2_90d5_0000, s(40) => 0x2_90e0_0000,
            s(45) => 0x2_90e1_c000,
        );
        check_words!(rd32, &hw;
            s(3) + 0x10 => 0x30000, s(3) + 0x14 => 0x18000,
            s(10) + 0x20 => 0, s(14) + 0x20 => 0, s(33) + 0x20 => 2,
            s(2) + 0x20 => 2, s(5) + 0x20 => 2, s(35) + 0x20 => 2,
            s(38) + 0x20 => 2, s(42) + 0x20 => 2, s(46) + 0x20 => 2, s(48) + 0x20 => 2,
        );

        let build = |spec: &'static chip::ChipSpec| {
            let (prof, opp) =
                (abi::select_profile(spec, nm()), chip::OppTable::load(nm(), false, 720));
            let e = initdata::FwBuf::empty;
            let mk = |v: &mut KVVec<u8>, gpu_va| initdata::FwBuf {
                cpu: v.as_mut_ptr(), pages_ptr: core::ptr::null(), nr_pages: 0, gpu_va,
                size: v.len(),
            };
            let vb = |gpu_va| initdata::FwBuf { gpu_va, ..e() };
            let (mut root, mut bundle) = (wire_buf(prof.initdata_root_size), wire_buf(0x8000));
            let mut priv_c = wire_buf(initdata::CLASSIC_PRIV_CLUSTER_SIZE);
            let (mut hwdata_b, mut policy) =
                (wire_buf(spec.classic_layout().power_alloc_bytes), wire_buf(0x4000));
            let (bva, pva) = (fw_va(0x12_c000), fw_va(0x13_8000));
            let log_buf = initdata::FwBuf {
                gpu_va: fw_va(0x11_8000), size: initdata::CLASSIC_LOG_BUF_SIZE, ..e()
            };
            let mut data = initdata::InitData {
                profile: prof, root: mk(&mut root, fw_va(0x10_0000)),
                region_a: vb(fw_va(0x10_8000)), fwctl: vb(fw_va(0x11_0000)), log_buf,
                bundle: mk(&mut bundle, bva), priv_cluster: mk(&mut priv_c, pva),
                hwdata_b: mk(&mut hwdata_b, fw_va(0x23_c000)),
                policy: mk(&mut policy, fw_va(0x24_8000)),
                qos: e(), zero_page: e(), pb_desc: e(), page_pool_desc: e(), comp_ring0: e(),
                comp_ring1: e(), lower_uma: vb(fw_va(0x25_0000)),
                lower_param: vb(fw_va(0x25_c000)),
                pri_ctrl_state: nm(), sec_ctrl_state: nm(), pri_devctl_ring: nm(),
                sec_devctl_ring: nm(), event_state: nm(), event_ring: nm(),
                sec_event_state: nm(), sec_event_ring: nm(), work_states: [nm(); 12],
                work_rings: [nm(); 12], ready_ctrl_word: nm(), pri_devctl_prod: 0,
            };
            initdata::populate_classic_bundle(spec, 0, None, &opp, 10, &mut data);
            (root, bundle, policy, hwdata_b, pva, opp.count as u32)
        };

        /* G15G: G15 root version + globals +5 + G15G power words, StateBlock TX + Standard13. */
        let (root, bundle, glob, pwr, pva, opp_cnt) = build(g15g);
        eqs!(rd64(&root, 0) => abi::ROOT_VER_CLASSIC_G15_27_2);
        let rt = 0x3000usize;
        check_words!(rd64, &bundle;
            rt + 0x008 => 0, rt + 0x018 => initdata::FW_SCRATCH_VA_42BIT,
            rt + 0x020 => pva + 0x400, rt + 0x028 => pva + 0x410,
            rt + 0x030 => pva + 0x420, rt + 0x038 => pva + 0x31000,
            rt + 0x1a0 => pva, rt + 0x1a8 => pva + 0x10,
            rt + 0x1b0 => pva + 0x20, rt + 0x1b8 => pva + 0x1000,
        );
        check_words!(rd32, &bundle; 0x277e => 1, 0x275c => 0, 0x2786 => 0, 0x278a => 0);
        /* G15 globals +5 shift at 0xe28 => 0xe2d = 3; no G15S 0xe31 policy word. */
        check_words!(rd32, &glob; 0x0e2d => 3, 0x0e31 => 0, 0x09bc => 2, 0x09c0 => 40);
        check_words!(rd32, &pwr; 0x2f34 => 1, 0x6ac8 => 1, 0x62b4 => opp_cnt);
        eqs!(cmd::classic_cluster_meta_capacity(1) => 0);

        /* G15S regression check: RingHeader TX + split scratch + G15S policy, no G15G words. */
        let (root_s, bundle_s, glob_s, pwr_s, pva_s, _) = build(g15s);
        eqs!(rd64(&root_s, 0) => abi::ROOT_VER_CLASSIC_G15_27_2);
        check_words!(rd64, &bundle_s;
            rt + 0x018 => initdata::FW_SCRATCH_VA_42BIT + 0x12068,
            rt + 0x028 => pva_s + 0x408, rt + 0x030 => pva_s + 0x31000,
            rt + 0x038 => pva_s + 0x31008, rt + 0x1a8 => pva_s + 0x08,
        );
        checks!(rd64(&bundle_s, rt + 0x008) != 0);
        check_words!(rd32, &bundle_s; 0x275c => 1, 0x2786 => 1, 0x278a => 1);
        check_words!(rd32, &glob_s; 0x0e2d => 3, 0x0e31 => 1);
        check_words!(rd32, &pwr_s; 0x2f34 => 0, 0x6ac8 => 0, 0x62b4 => 0);

        /* G15C regression check: G15C root version + RingHeader TX + +0x408 shift, no G15G words. */
        let (root_c, bundle_c, glob_c, pwr_c, pva_c, _) = build(g15c);
        eqs!(rd64(&root_c, 0) => abi::ROOT_VER_CLASSIC_G15C_27_2);
        checks!(g15c.has_classic_ring_header_tx());
        check_words!(rd64, &bundle_c; rt + 0x028 => pva_c + 0x408, rt + 0x1a8 => pva_c + 0x08);
        check_words!(rd32, &glob_c; 0x0e2d + 0x408 => 3, 0x0e31 + 0x408 => 1);
        check_words!(rd32, &pwr_c; 0x2f34 => 0, 0x6ac8 => 0, 0x62b4 => 0);

        /* G16G regression check: G16G root version + globals +4, no G15G words. */
        let (root_4, _, glob_4, pwr_4, _, _) = build(g16g);
        eqs!(rd64(&root_4, 0) => abi::ROOT_VER_CLASSIC_G16G_27_2);
        check_words!(rd32, &glob_4; 0x0e2c => 3, 0x0e31 => 0);
        check_words!(rd32, &pwr_4; 0x2f34 => 0, 0x6ac8 => 0, 0x62b4 => 0);
    }

    #[test]
    fn test_abandoned_vm_eviction_policy() {
        for (classic, rel, quar, qs, want) in [
            (false, true, true, 0, true), (false, false, true, 0, false),
            (false, true, false, 0, false), (false, true, true, 1, false),
            (true, true, true, 0, false), (true, false, true, 0, false),
            (true, true, false, 0, false),
        ] { assert_eq!(vm::should_evict_abandoned_vm(classic, rel, quar, qs), want); }
    }

    #[test]
    fn test_stage_a_eligibility() {
        use sleep::{FabricSnapshot, StageAController, StageAQuiescence};
        let quiet = StageAQuiescence { healthy: true, ..Default::default() };
        let (classic, neo) = (ok!(chip::lookup_by_id(0x8132)), ok!(chip::lookup_by_id(0x8140)));
        let mut ctl = StageAController::new();
        assert_eq!(ctl.arm(ctl.can_restart(classic), quiet, 0), Err(EOPNOTSUPP));
        checks!(ctl.arm(ctl.can_restart(neo), quiet, 0).is_ok()); ok!(ctl.cancel());
        ctl.fabric = FabricSnapshot::capture(classic, 0x0100_1000, |_| 1);
        checks!(ctl.arm(ctl.can_restart(classic), quiet, 0).is_ok()); ok!(ctl.cancel());
        for spec in chip::CHIPS.iter().filter(|s| s.is_m5_family()) {
            checks!(ctl.arm(ctl.can_restart(spec), quiet, 0).is_ok());
            ok!(ctl.cancel());
        }
    }

    #[test]
    fn test_stage_b_capabilities() {
        use chip::{CHIP_F_AXI2AF, CHIP_F_DUAL_ASC, CHIP_F_FABRIC_BRIDGE, CHIP_F_M5_FW_PREP};
        let mut classic = *ok!(chip::lookup_by_id(0x8132));
        let mut dual = *ok!(chip::lookup_by_id(0x8140));
        classic.chip_id = 0; dual.chip_id = 0;
        let t6030 = ok!(chip::lookup_by_id(0x6030));
        checks!(sleep::supported(&classic), sleep::supported(&dual),
                !sleep::supported(ok!(chip::lookup_by_id(0x8122))),
                !sleep::supported(ok!(chip::lookup_by_id(0x6031))),
                !sleep::supported(ok!(chip::lookup_by_id(0x6040))),
                !sleep::supported(ok!(chip::lookup_by_id(0x6041))),
                sleep::supported(t6030));
        let mut t6030_no_sram = *t6030;
        t6030_no_sram.sleep_sram = None;
        checks!(!sleep::supported(&t6030_no_sram));
        classic.flags |= CHIP_F_DUAL_ASC; checks!(!sleep::supported(&classic));
        classic.flags &= !(CHIP_F_DUAL_ASC | CHIP_F_AXI2AF); checks!(!sleep::supported(&classic));
        for flag in [CHIP_F_DUAL_ASC, CHIP_F_FABRIC_BRIDGE] {
            let mut m = dual; m.flags &= !flag; checks!(!sleep::supported(&m));
        }
        dual.hal_gen = 300; checks!(!sleep::supported(&dual));
        for spec in chip::CHIPS.iter().filter(|s| s.hal_gen >= 300) {
            checks!(sleep::supported(spec));
            let mut b = *spec; b.flags |= CHIP_F_FABRIC_BRIDGE | CHIP_F_DUAL_ASC;
            checks!(!sleep::supported(&b));
            let mut no_prep = *spec; no_prep.flags &= !CHIP_F_M5_FW_PREP;
            checks!(!sleep::supported(&no_prep));
        }
        eqs!(
            sleep::policy_flags(t6030) => sleep::SLEEP_F_CLASSIC | sleep::SLEEP_F_STRICT_RAISE_POLL,
            sleep::policy_flags(ok!(chip::lookup_by_id(0x8132))) =>
                sleep::SLEEP_F_CLASSIC | sleep::SLEEP_F_STRICT_RAISE_POLL
                    | sleep::SLEEP_F_BUSY_TOLERANT_LOWER,
            sleep::policy_flags(ok!(chip::lookup_by_id(0x8140))) =>
                sleep::SLEEP_F_DUAL_ASC | sleep::SLEEP_F_FABRIC_BRIDGE,
            sleep::policy_flags(ok!(chip::lookup_by_id(0x6050))) =>
                sleep::SLEEP_F_DUAL_ASC | sleep::SLEEP_F_COMMIT_RAISES,
            sleep::policy_flags(chip::select_t8142(false)) =>
                sleep::SLEEP_F_DUAL_ASC | sleep::SLEEP_F_COMMIT_RAISES,
            sleep::policy_flags(chip::select_t8142(true)) =>
                sleep::SLEEP_F_DUAL_ASC | sleep::SLEEP_F_COMMIT_RAISES,
        );
    }

    #[test]
    fn test_stage_b_mmio_bounds() {
        let (classic, dual) = (ok!(chip::lookup_by_id(0x8132)), ok!(chip::lookup_by_id(0x8140)));
        let (m5, t8142) = (ok!(chip::lookup_by_id(0x6050)), ok!(chip::lookup_by_id(0x8142)));
        let (asc, fab) = ((regs::ASC_CPU_STATUS + 4) as u64, 0x0100_1000);
        let br = (regs::SGX_G17_BRIDGE_CTRL_1 + 4) as u64;
        let gate = (regs::SGX_G17_GATING_CTRL + 4) as u64;
        checks!(sleep::mmio_supported(classic, asc, fab),
                !sleep::mmio_supported(classic, asc - 1, fab),
                !sleep::mmio_supported(classic, asc, fab - 1), sleep::mmio_supported(dual, 0, br),
                !sleep::mmio_supported(dual, 0, br - 1), !sleep::mmio_supported(dual, asc, 0),
                sleep::mmio_supported(m5, 0, gate), !sleep::mmio_supported(m5, 0, gate - 1),
                sleep::mmio_supported(t8142, 0, gate), !sleep::mmio_supported(t8142, 0, gate - 1));
    }

    #[test]
    fn test_stage_a_dual_asc_order_and_failures() {
        use sleep::Asc::{Gfx, Gfx1};
        use sleep::WakeStep::*;
        use sleep::{CompleteAction as CA, StageAController as Ctl};
        use sleep::{StageAQuiescence as Q, StageAState as St};
        let quiet = Q { healthy: true, ..Default::default() };
        let mut ctl = Ctl::new();
        let generation = ok!(ctl.arm(ctl.can_restart(ok!(chip::lookup_by_id(0x8140))), quiet, 9));
        ok!(ctl.begin_prepare(true, quiet, 9));
        assert_eq!(sleep::STOP_ORDER, [Gfx, Gfx1]);
        let mut abort = ctl;
        abort.abort_prepare_before_commit();
        checks!(matches!(abort.state(), St::Armed { .. }));
        ok!(abort.begin_prepare(true, quiet, 9));
        assert_eq!(abort.on_complete(false, false, false, 9, false), CA::AbortedBeforeStop);
        checks!(abort.allows_open());
        for (ran, ok) in [(false, false), (true, false)] {
            let mut f = ctl;
            let act = f.on_complete(ran, ok, true, 10, false);
            checks!(matches!(act, CA::PinFailed { .. }), !f.allows_open());
        }
        assert_eq!(ctl.on_complete(true, true, true, 10, false), CA::WarmRestart { generation });
        let g17p = ok!(chip::lookup_by_id(0x8140));
        let expected = [
            Raise, Bridge, Auto, Pmp, Gating, Rings, Restart(Gfx1), Restart(Gfx),
            PowerOnDone(Gfx), PowerOnDone(Gfx1),
        ];
        for fail in 0..=expected.len() {
            let (mut attempt, mut seen, mut count) = (ctl, [None; 10], 0);
            let res = sleep::wake_sksm(g17p, |step| {
                if let Some(slot) = seen.get_mut(count) { *slot = Some(step); }
                count += 1;
                if count == fail + 1 { Err(EIO) } else { Ok(()) }
            });
            let n = (fail + 1).min(expected.len());
            eqs!(count => n, &seen[..n] => &expected.map(Some)[..n]);
            attempt.finish_restart(res.is_ok());
            if fail == expected.len() {
                eqs!(attempt.state() => St::Running, attempt.epoch() => 1);
            } else {
                checks!(matches!(attempt.state(), St::FailedPinned { .. }), !attempt.allows_open());
                assert_eq!(attempt.epoch(), 0);
            }
        }
        let m5_expected = [
            Raise, Auto, Pmp, Gating, Restart(Gfx1), Restart(Gfx),
            PowerOnDone(Gfx), PowerOnDone(Gfx1),
        ];
        for spec in [ok!(chip::lookup_by_id(0x6050)), ok!(chip::lookup_by_id(0x8142))] {
            let (mut m5_seen, mut m5_count) = ([None; 10], 0);
            ok!(sleep::wake_sksm(spec, |step| {
                if let Some(slot) = m5_seen.get_mut(m5_count) { *slot = Some(step); }
                m5_count += 1;
                Ok(())
            }));
            eqs!(m5_count => m5_expected.len(), &m5_seen[..m5_count] => &m5_expected.map(Some)[..]);
        }
    }

    #[test]
    fn test_stage_a_cached_pool_restart() {
        use CachedFamily::{Context, Descriptor, Qrec};
        let mut pool = fw::FwPoolInner::default();
        let (sizes, mut prev) = ([0xc000, 0xc000, fw::SKSM_RENDER_QUEUE_SIZE], [0; 3]);
        for cycle in 0..4 {
            for (i, fam) in [Context, Descriptor, Qrec].into_iter().enumerate() {
                checks!(pool.reserve_cached(fam, sizes[i]));
                pool.stats.allocated(fam, true);
                let va = ok!(pool.alloc_va(sizes[i]));
                if cycle != 0 { assert_eq!(va, prev[i]); }
                prev[i] = va;
                pool.retain(fw::RetainedFwObj::kunit_entry(fam, 17, true));
            }
            eqs!(pool.cached.total_objs => 3, pool.stats.qrec_retained => 1);
            let retained = pool.release_cached();
            eqs!(retained.len() => 3, pool.cached.total_objs => 0, pool.cached.qrec_count => 0,
                 pool.cached.ctx_count => 0, pool.cached.desc_bytes => 0,
                 pool.stats.qrec_fresh => 0, pool.stats.qrec_retained => 0,
                 pool.stats.ctx_retained => 0, pool.stats.desc_retained => 0);
            checks!(pool.cached.is_released(), !pool.reserve_cached(Qrec, sizes[2]));
            for (va, sz) in prev.into_iter().zip(sizes) { pool.return_va(va, sz); }
            pool.cached.reset();
            checks!(pool.take_qrec(u64::MAX, u64::MAX).is_none(),
                    pool.take_ctx(u64::MAX).is_none());
        }
    }

    #[test]
    fn test_stage_a_fabric_restore() {
        use core::cell::Cell;
        use sleep::FabricSnapshot;
        const BASE: usize = 0x0100_0000;
        const SIZE: u64 = 0x0100_1000;
        let spec = ok!(chip::lookup_by_id(0x8132));
        let (boot, mut captured) = (|off: usize| 0x8000_0000 | off as u32, 0);
        let snap = FabricSnapshot::capture(spec, SIZE, |off| { captured += 1; boot(off) });
        assert_eq!(captured, 29);
        let run = |is_lost: &dyn Fn(usize) -> bool| {
            let (mut w, mut n, mut r, last) = ([(0, 0); 5], 0, 0, Cell::new(None));
            snap.restore(
                spec, SIZE,
                |o| { r += 1; last.set(Some(o)); if is_lost(o) { 0 } else { boot(o) } },
                |o, v| { last.set(None); if let Some(s) = w.get_mut(n) { *s = (o, v); } n += 1; },
            );
            (r, n, w, last.get())
        };
        let lost = [BASE + 0x24c, BASE + 0x104, BASE + 0x600, BASE + 0xc00, BASE];
        let (r1, n1, w1, l1) = run(&|o| lost.contains(&o));
        let (r2, n2, w2, l2) = run(&|o| o == BASE + 0x600);
        let (r3, n3, _, _) = run(&|_| false);
        eqs!(n1 => lost.len(), w1 => lost.map(|o| (o, boot(o))), r1 => 30, l1 => Some(BASE),
             n2 => 1, w2[0] => (BASE + 0x600, boot(BASE + 0x600)), r2 => 30, l2 => Some(BASE),
             r3 => 29, n3 => 0);
    }

    #[test]
    fn test_stage_a_fabric_restore_guards() {
        use sleep::FabricSnapshot;
        let classic = ok!(chip::lookup_by_id(0x8132));
        let (g15s, g17p) = (ok!(chip::lookup_by_id(0x6030)), ok!(chip::lookup_by_id(0x8140)));
        let (size, mut reads, mut writes) = (0x0100_1000, 0, 0);
        let valid = FabricSnapshot::capture(classic, size, |_| 1);
        let (mut read, mut write) = (|_| { reads += 1; 0 }, |_, _| writes += 1);
        FabricSnapshot::EMPTY.restore(classic, size, &mut read, &mut write);
        for (spec, len) in [(classic, size - 1), (g15s, 0x0100_0000), (g17p, size)] {
            let inv = FabricSnapshot::capture(spec, len, &mut read);
            inv.restore(classic, size, &mut read, &mut write);
            valid.restore(spec, len, &mut read, &mut write);
        }
        eqs!(reads => 0, writes => 0);
    }

    #[test]
    fn test_stage_a_s2r_state_machine_and_aborts() {
        use sleep::{CompleteAction as CA, PrepareAction as PA, StageAController as Ctl};
        use sleep::{StageAQuiescence as Q, StageAState as St};
        let (quiet, mut ctl) = (Q { healthy: true, ..Q::default() }, Ctl::new());
        checks!(ctl.allows_open());
        eqs!(ctl.arm(false, quiet, 0) => Err(EOPNOTSUPP), ctl.state() => St::Running);
        for busy in [
            Q { open_files: 1, ..quiet }, Q { live_vms: 1, ..quiet },
            Q { active_kicks: 1, ..quiet }, Q { quarantined_classic_comp: 1, ..quiet },
            Q { quarantined_classic_render: 1, ..quiet }, Q { quarantined_sksm_comp: 1, ..quiet },
            Q { quarantined_sksm_render: 1, ..quiet }, Q { held_kills: 1, ..quiet },
            Q { address_space_leaked: true, ..quiet }, Q { recovery_active: true, ..quiet },
            Q { healthy: false, ..quiet }, Q { stopped: true, ..quiet },
        ] {
            eqs!(ctl.arm(true, busy, 0) => Err(EBUSY), ctl.state() => St::Running);
            checks!(ctl.allows_open());
        }
        eqs!(ctl.begin_prepare(true, quiet, 0) => Err(EBUSY),
             ctl.begin_prepare(false, quiet, 0) => Ok(PA::SkipNonFirmware));
        checks!(ctl.holds_genpd_noirq(false));
        let gen1 = ok!(ctl.arm(true, quiet, 5));
        let st1 = ctl.state();
        checks!(!ctl.allows_open(),
                matches!(st1, St::Armed { generation: g, pre_resume_count: 5 } if g == gen1));
        eqs!(ctl.begin_prepare(false, quiet, 5) => Err(EBUSY),
             ctl.cancel() => Ok(()), ctl.state() => St::Running);
        checks!(ctl.allows_open());
        let gen2 = ok!(ctl.arm(true, quiet, 5));
        eqs!(ctl.begin_prepare(true, quiet, 5) => Ok(PA::ArmCommitStop { generation: gen2 }));
        checks!(ctl.holds_genpd_noirq(true));
        eqs!(ctl.cancel() => Err(EBUSY),
             ctl.on_complete(false, false, false, 5, false) => CA::AbortedBeforeStop,
             ctl.state() => St::Running, ctl.restart_count() => 0);
        checks!(ctl.allows_open());
        let _ = ok!(ctl.arm(true, quiet, 5));
        checks!(ctl.begin_prepare(true, quiet, 5).is_ok());
        ctl.abort_prepare_before_commit();
        checks!(matches!(ctl.state(), St::Armed { .. }));
        assert_eq!(ctl.cancel(), Ok(()));
        let gen3 = ok!(ctl.arm(true, quiet, 5));
        eqs!(ctl.begin_prepare(true, quiet, 5) => Ok(PA::ArmCommitStop { generation: gen3 }),
             ctl.on_complete(true, true, true, 6, false) => CA::WarmRestart { generation: gen3 });
        checks!(!ctl.allows_open());
        ctl.finish_restart(true);
        eqs!(ctl.state() => St::Running, ctl.restart_count() => 1, ctl.epoch() => 1);
        checks!(ctl.allows_open());
        let gen4 = ok!(ctl.arm(true, quiet, 6));
        checks!(ctl.begin_prepare(true, quiet, 6).is_ok());
        assert_eq!(ctl.on_complete(true, true, true, 7, true), CA::DeferDarkWake);
        checks!(matches!(ctl.state(), St::Stopped { .. }));
        assert_eq!(ctl.begin_prepare(true, quiet, 7), Ok(PA::KeepParked));
        let (mut failed, mut aborted) = (ctl, ctl);
        failed.park_failed();
        checks!(matches!(failed.state(), St::FailedPinned { .. }));
        eqs!(failed.cancel() => Err(EBUSY),
             aborted.on_complete(false, false, true, 7, false)
                 => CA::PinFailed { reason: "no_physical_wake" },
             ctl.on_complete(false, false, true, 8, false) => CA::WarmRestart { generation: gen4 });
        ctl.finish_restart(true);
        assert_eq!(ctl.restart_count(), 2);
        let armed_prep = |c| {
            let mut x = Ctl::new();
            checks!(x.arm(true, quiet, c).is_ok(), x.begin_prepare(true, quiet, c).is_ok());
            x
        };
        let mut ctl_ab = armed_prep(10);
        eqs!(ctl_ab.on_complete(true, true, true, 10, false)
                 => CA::PinFailed { reason: "no_physical_wake" },
             ctl_ab.cancel() => Err(EBUSY), ctl_ab.arm(true, quiet, 11) => Err(EBUSY));
        checks!(!ctl_ab.allows_open());
        for dark in [false, true] {
            let mut ce = armed_prep(10);
            eqs!(ce.on_complete(true, false, true, 11, dark)
                     => CA::PinFailed { reason: "commit_stop_failed" },
                 ce.begin_prepare(true, quiet, 11) => Err(EBUSY));
            checks!(!ce.allows_open());
        }
        let mut wf = armed_prep(10);
        checks!(matches!(wf.on_complete(true, true, true, 11, false), CA::WarmRestart { .. }));
        wf.finish_restart(false);
        checks!(matches!(wf.state(), St::FailedPinned { reason: "warm_restart_failed" }),
                !wf.allows_open());
    }

    #[test]
    fn test_stage_c_classic_live_client_s2r() {
        use sleep::{CompleteAction as CA, PrepareAction as PA, StageAController as Ctl};
        use sleep::{StageAQuiescence as Q, StageAState as St};
        let t6030 = ok!(chip::lookup_by_id(0x6030));
        checks!(sleep::live_clients_supported(ok!(chip::lookup_by_id(0x8132))),
                sleep::live_clients_supported(ok!(chip::lookup_by_id(0x8140))),
                !sleep::live_clients_supported(ok!(chip::lookup_by_id(0x8122))),
                sleep::live_clients_supported(t6030),
                sleep::mmio_supported(t6030, (regs::ASC_CPU_STATUS + 4) as u64, 0x100_0000),
                !sleep::mmio_supported(t6030, (regs::ASC_CPU_STATUS + 4) as u64, 0xd7_fff8));
        /* Prepare-stop S2R: SRAM save/partial-restore, genpd not held, abort triggers restart. */
        let sram = ok!(t6030.sleep_sram);
        let mut mem = [0u64; 4];
        let small = chip::SleepSram { offset: 0x10, save_len: 32, restore_len: 16 };
        let snap = ok!(sleep::SramSnapshot::save(0x40, small, |off| (off as u64) + 1));
        ok!(snap.restore(0x40, small, |off, val| mem[(off - 0x10) / 8] = val));
        eqs!(mem => [0x11, 0x19, 0, 0]);
        checks!(sram.is_valid(0x100_0000), !sram.is_valid(0xd7_fff8));
        let mut pctl = Ctl::new();
        let live_q = Q { open_files: 2, live_vms: 1, healthy: true, ..Default::default() };
        eqs!(pctl.begin_prepare_live(true, live_q, 9, true)
                 => Ok(PA::ArmCommitStop { generation: 1 }));
        checks!(!pctl.holds_genpd_noirq_for(true, true), pctl.holds_genpd_noirq_for(false, true));
        assert_eq!(pctl.on_complete_for(true, true, false, 9, false, true),
                   CA::WarmRestart { generation: 1 });
        pctl.finish_restart(true);
        eqs!(pctl.state() => St::Running, pctl.restart_count() => 1);
        for s in chip::CHIPS.iter().filter(|s| s.is_m5_family()) {
            eqs!(sleep::live_clients_supported(s) => sleep::supported(s));
        }
        checks!(sleep::live_clients_supported(ok!(chip::lookup_by_id(0x6050))),
                sleep::live_clients_supported(chip::select_t8142(false)),
                sleep::live_clients_supported(chip::select_t8142(true)));
        let live = Q { open_files: 6, live_vms: 2, healthy: true, ..Default::default() };
        checks!(!live.is_quiescent(), live.is_quiescent_live());
        let mut ctl = Ctl::new();
        let prep1 = ctl.begin_prepare_live(true, live, 4, true);
        let st1 = ctl.state();
        eqs!(prep1 => Ok(PA::ArmCommitStop { generation: 1 }));
        checks!(matches!(st1, St::Quiesced { generation: 1, pre_resume_count: 4, auto_live: true }),
                !ctl.allows_open(), ctl.holds_genpd_noirq(true));
        assert_eq!(ctl.on_complete(true, true, true, 5, false), CA::WarmRestart { generation: 1 });
        ctl.finish_restart(true);
        eqs!(ctl.state() => St::Running, ctl.restart_count() => 1, ctl.epoch() => 1);
        checks!(ctl.allows_open());
        for busy in [
            Q { active_kicks: 1, ..live }, Q { quarantined_classic_render: 1, ..live },
            Q { address_space_leaked: true, ..live }, Q { recovery_active: true, ..live },
        ] {
            checks!(!busy.is_quiescent_live());
            eqs!(ctl.begin_prepare_live(true, busy, 5, true) => Err(EBUSY),
                 ctl.state() => St::Running, ctl.last_outcome() => "refused_busy");
        }
        checks!(ctl.begin_prepare_live(true, live, 5, true).is_ok());
        ctl.abort_prepare_before_commit();
        assert_eq!(ctl.state(), St::Running);
        checks!(ctl.allows_open(), ctl.begin_prepare_live(true, live, 5, true).is_ok());
        eqs!(ctl.on_complete(false, false, false, 5, false) => CA::AbortedBeforeStop,
             ctl.state() => St::Running);
        checks!(ctl.allows_open(), ctl.begin_prepare_live(true, live, 5, true).is_ok(),
                ctl.is_auto_live());
        assert_eq!(ctl.on_complete(true, true, true, 6, true), CA::DeferDarkWake);
        checks!(ctl.is_auto_live());
        assert_eq!(ctl.begin_prepare_live(true, live, 6, true), Ok(PA::KeepParked));
        checks!(
            ctl.is_auto_live(),
            matches!(ctl.on_complete(false, false, true, 7, false), CA::WarmRestart { .. })
        );
        ctl.finish_restart(true);
        checks!(!ctl.is_auto_live());
        eqs!(ctl.state() => St::Running,
             ctl.begin_prepare_live(false, live, 7, true) => Ok(PA::SkipNonFirmware),
             ctl.begin_prepare_live(true, live, 7, false) => Err(EBUSY),
             ctl.last_outcome() => "refused_unarmed",
             ctl.begin_prepare_live(true, live, 7, true) => Ok(PA::ArmCommitStop { generation: 5 }),
             ctl.on_complete(true, true, true, 8, true) => CA::DeferDarkWake,
             ctl.begin_prepare_live(true, live, 8, true) => Ok(PA::KeepParked));
        ctl.park_failed();
        checks!(matches!(ctl.state(), St::FailedPinned { reason: "park_failed" }),
                !ctl.allows_open());
        eqs!(ctl.begin_prepare_live(true, live, 8, true) => Err(EBUSY),
             fw::kick_gate_sleep_step(false, false) => fw::KickGateStep::Enter,
             fw::kick_gate_sleep_step(false, true) => fw::KickGateStep::Enter,
             fw::kick_gate_sleep_step(true, false) => fw::KickGateStep::Keep,
             fw::kick_gate_sleep_step(true, true) => fw::KickGateStep::Wait);
    }

    #[test]
    fn test_hibernation_lifecycle_and_fail_safe_containment() {
        use sleep::{
            hib_freeze_action, hib_holds_genpd_noirq, hib_restore_action, hib_thaw_action,
            HibFreezeAction as FA, HibRestoreAction as RA, HibState as HS,
        };
        eqs!(
            HS::from_u8(0) => HS::Running,
            HS::from_u8(1) => HS::Frozen,
            HS::from_u8(2) => HS::Contained,
            HS::from_u8(99) => HS::Running,
            hib_freeze_action(HS::Running, true) => FA::Quiesce,
            hib_freeze_action(HS::Running, false) => FA::Noop,
            hib_freeze_action(HS::Frozen, true) => FA::Noop,
            hib_freeze_action(HS::Contained, true) => FA::Noop,
            hib_freeze_action(HS::Contained, false) => FA::Noop,
            hib_thaw_action(HS::Frozen, true) => RA::ThawInPlace,
            hib_thaw_action(HS::Frozen, false) => RA::Noop,
            hib_thaw_action(HS::Contained, true) => RA::Noop,
            hib_thaw_action(HS::Running, true) => RA::Noop,
            /* Only restored_cold == 0 thaws in-place; >0 and -ENODATA fail safe as cold. */
            hib_restore_action(HS::Frozen, 0, true) => RA::ThawInPlace,
            hib_restore_action(HS::Frozen, 0, false) => RA::Noop,
            hib_restore_action(HS::Frozen, 1, true) => RA::ContainCold,
            hib_restore_action(HS::Frozen, -(kernel::bindings::ENODATA as i32), true)
                => RA::ContainCold,
            hib_restore_action(HS::Running, 1, true) => RA::ContainCold,
            hib_restore_action(HS::Contained, 0, true) => RA::ContainCold,
            hib_restore_action(HS::Contained, 1, false) => RA::ContainCold,
        );
        checks!(
            hib_holds_genpd_noirq(HS::Frozen, true),
            !hib_holds_genpd_noirq(HS::Frozen, false),
            !hib_holds_genpd_noirq(HS::Running, true),
            !hib_holds_genpd_noirq(HS::Contained, true),
            !hib_holds_genpd_noirq(HS::Contained, false),
        );
    }

    #[test]
    fn test_t6031_g15c_initdata_and_regmap() {
        let spec = ok!(chip::lookup_by_id(0x6031));
        assert_eq!(spec.gpu_gen, 15);
        assert_eq!(spec.gpu_variant, 'C' as u32);
        assert!(spec.is_classic());
        assert!(spec.is_classic_g15());
        assert!(spec.is_multicluster_host_block());
        assert_eq!(spec.max_tile_buffer_bytes, 32768);
        assert_eq!(spec.max_mesh_workgroups, 0);
        assert!(!ring::render_ray(spec));
        assert_eq!(spec.classic_compute_seeds(), 32768);
        assert_eq!(spec.classic_compute_ctx_bytes(), 0x80000);
        let prof = abi::select_profile(spec, core::ptr::null_mut());
        assert_eq!(abi::root_version_word(spec, prof), 0x0c8a_836f_0496_04b8);
        assert_eq!(spec.classic_layout().power_alloc_bytes, 0xc000);

        let mut opp = chip::OppTable::load(core::ptr::null_mut(), false, 720);
        opp.count = 9;
        opp.tables = 4;
        for i in 0..9 {
            opp.freq_mhz[i] = if i == 0 { 0 } else { 300 + (i as u32) * 120 };
            opp.main_aux_freq_mhz[i] = opp.freq_mhz[i];
            for t in 0..4 {
                opp.cluster_volt_mv[t][i] = 600 + (i as u32) * 20 + (t as u32) * 5;
                opp.cluster_sram_mv[t][i] = 720 + (i as u32) * 15 + (t as u32) * 3;
            }
            opp.volt_mv[i] = opp.cluster_volt_mv[0][i];
            opp.sram_mv[i] = opp.cluster_sram_mv[0][i];
        }
        opp.cs_dies = 1;
        opp.cs_count = 4;
        opp.cs_sram_floor_mv[0] = 750;
        for i in 0..4 {
            opp.cs_freq_mhz[i] = 400 + (i as u32) * 200;
            opp.cs_volt_mv[0][i] = 650 + (i as u32) * 50;
        }
        opp.afr_dies = 1;
        opp.afr_count = 3;
        opp.afr_sram_floor_mv[0] = 760;
        for i in 0..3 {
            opp.afr_freq_mhz[i] = 500 + (i as u32) * 250;
            opp.afr_volt_mv[0][i] = 700 + (i as u32) * 60;
        }
        opp.memory_controllers = 8;
        /* Non-default machine power-sampling period (10 ms @ 24 MHz, 200 ms TC -> 20 samples). */
        opp.power_sample_clks = 240_000;
        opp.avg_power_filter_tc_ms = 200;

        /* Fabric validation accepts full 4-cluster + CS/AFR + 8-MCC + power sampling ADT and
         * rejects missing/invalid tables, row overflows, or absent/too-short power sampling. */
        assert!(initdata::validate_classic_fabric(spec, &opp, 40));
        let mut bad = opp;
        bad.tables = 1;
        assert!(!initdata::validate_classic_fabric(spec, &bad, 40));
        bad = opp;
        bad.count = 12;
        assert!(!initdata::validate_classic_fabric(spec, &bad, 40));
        bad = opp;
        bad.cs_count = 0;
        assert!(!initdata::validate_classic_fabric(spec, &bad, 40));
        bad = opp;
        bad.memory_controllers = 6;
        assert!(!initdata::validate_classic_fabric(spec, &bad, 40));
        bad = opp;
        bad.power_sample_clks = 0;
        assert!(!initdata::validate_classic_fabric(spec, &bad, 40));
        bad = opp;
        bad.avg_power_filter_tc_ms = 0;
        assert!(!initdata::validate_classic_fabric(spec, &bad, 40));
        bad = opp;
        bad.avg_power_filter_tc_ms = 10;
        assert!(!initdata::validate_classic_fabric(spec, &bad, 40));

        let rd32 = |b: &[u8], off: usize| -> u32 {
            u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
        };
        let rd64 = |b: &[u8], off: usize| -> u64 {
            u64::from_le_bytes([
                b[off],
                b[off + 1],
                b[off + 2],
                b[off + 3],
                b[off + 4],
                b[off + 5],
                b[off + 6],
                b[off + 7],
            ])
        };
        let mk_buf = |v: &mut KVVec<u8>, gpu_va: u64| initdata::FwBuf {
            cpu: v.as_mut_ptr(),
            gpu_va,
            size: v.len(),
            pages_ptr: core::ptr::null(),
            nr_pages: 0,
        };

        let mut root: KVVec<u8> = ok!(KVVec::with_capacity(prof.initdata_root_size, GFP_KERNEL));
        ok!(root.resize(prof.initdata_root_size, 0, GFP_KERNEL));
        let mut bundle: KVVec<u8> = ok!(KVVec::with_capacity(0x8000, GFP_KERNEL));
        ok!(bundle.resize(0x8000, 0, GFP_KERNEL));
        let mut priv_c: KVVec<u8> = ok!(KVVec::with_capacity(
            initdata::CLASSIC_PRIV_CLUSTER_SIZE,
            GFP_KERNEL
        ));
        ok!(priv_c.resize(initdata::CLASSIC_PRIV_CLUSTER_SIZE, 0, GFP_KERNEL));
        let mut hwdata_b: KVVec<u8> = ok!(KVVec::with_capacity(
            spec.classic_layout().power_alloc_bytes,
            GFP_KERNEL
        ));
        ok!(hwdata_b.resize(spec.classic_layout().power_alloc_bytes, 0, GFP_KERNEL));
        let mut policy: KVVec<u8> = ok!(KVVec::with_capacity(0x4000, GFP_KERNEL));
        ok!(policy.resize(0x4000, 0, GFP_KERNEL));

        let bva = 0xffff_fc20_0012_c000u64;
        let pva = 0xffff_fc20_0013_8000u64;
        let mut data = initdata::InitData {
            profile: prof,
            root: mk_buf(&mut root, 0xffff_fc20_0010_0000),
            region_a: initdata::FwBuf {
                gpu_va: 0xffff_fc20_0010_8000,
                ..initdata::FwBuf::empty()
            },
            fwctl: initdata::FwBuf {
                gpu_va: 0xffff_fc20_0011_0000,
                ..initdata::FwBuf::empty()
            },
            log_buf: initdata::FwBuf {
                gpu_va: 0xffff_fc20_0011_8000,
                size: initdata::CLASSIC_LOG_BUF_SIZE,
                ..initdata::FwBuf::empty()
            },
            bundle: mk_buf(&mut bundle, bva),
            priv_cluster: mk_buf(&mut priv_c, pva),
            hwdata_b: mk_buf(&mut hwdata_b, 0xffff_fc20_0023_c000),
            policy: mk_buf(&mut policy, 0xffff_fc20_0024_8000),
            qos: initdata::FwBuf::empty(),
            zero_page: initdata::FwBuf::empty(),
            pb_desc: initdata::FwBuf::empty(),
            page_pool_desc: initdata::FwBuf::empty(),
            comp_ring0: initdata::FwBuf::empty(),
            comp_ring1: initdata::FwBuf::empty(),
            lower_uma: initdata::FwBuf {
                gpu_va: 0xffff_fc20_0025_0000,
                ..initdata::FwBuf::empty()
            },
            lower_param: initdata::FwBuf {
                gpu_va: 0xffff_fc20_0025_c000,
                ..initdata::FwBuf::empty()
            },
            pri_ctrl_state: core::ptr::null_mut(),
            sec_ctrl_state: core::ptr::null_mut(),
            pri_devctl_ring: core::ptr::null_mut(),
            sec_devctl_ring: core::ptr::null_mut(),
            event_state: core::ptr::null_mut(),
            event_ring: core::ptr::null_mut(),
            sec_event_state: core::ptr::null_mut(),
            sec_event_ring: core::ptr::null_mut(),
            work_states: [core::ptr::null_mut(); 12],
            work_rings: [core::ptr::null_mut(); 12],
            ready_ctrl_word: core::ptr::null_mut(),
            pri_devctl_prod: 0,
        };

        // SAFETY: `bundle` is exclusively owned by this test.
        initdata::populate_mmio_regmap(spec, 0x04_0800_0000, None, unsafe {
            data.bundle.as_mut_slice()
        });
        initdata::populate_classic_bundle(spec, 0x04_0800_0000, None, &opp, 40, &mut data);

        /* Verify ROOT version word. */
        assert_eq!(rd64(&root, 0x00), 0x0c8a_836f_0496_04b8);

        /* Verify MMIO regmap: slot 3 (8 MCC banks = 0xc0000 / 0x18000), slot 18 (AFR), slot 45 (0xe1c000),
         * and empty RW slots 20 and 48. */
        let esz = core::mem::size_of::<abi::FwRegmapEntry>();
        assert_eq!(rd64(&bundle, 0x640 + 3 * esz), 0x2_201c_4000);
        assert_eq!(rd32(&bundle, 0x640 + 3 * esz + 0x10), 8 * 0x18000);
        assert_eq!(rd32(&bundle, 0x640 + 3 * esz + 0x14), 0x18000);
        assert_eq!(rd64(&bundle, 0x640 + 18 * esz), 0x04_08eb_4000);
        assert_eq!(rd64(&bundle, 0x640 + 22 * esz), 0x04_0900_0000);
        assert_eq!(rd64(&bundle, 0x640 + 45 * esz), 0x04_08e1_c000);
        assert_eq!(rd32(&bundle, 0x640 + 20 * esz + 0x20), 2);
        assert_eq!(rd32(&bundle, 0x640 + 48 * esz + 0x20), 2);

        /* Verify MAIN: 40 core slots at 0x0fc0+0x11c, power-up topology at 0x0f88+0x11c = 0x10a4,
         * 4-lane voltages (lanes 0..3 distinct, lane 4 falls back to lane 0), CS @ 0x1b64, AFR @ 0x1cac. */
        assert_eq!(rd32(&bundle, 0x0fc0 + 0x11c), 40);
        assert_eq!(rd32(&bundle, 0x10a4), 40);
        assert_eq!(rd64(&bundle, 0x10a8), 0xff);
        for lane in 0..4usize {
            assert_eq!(
                rd32(&bundle, 0x1008 + 0x11c + (2 * 16 + lane) * 4),
                opp.cluster_volt_mv[lane][2]
            );
            assert_eq!(
                rd32(&bundle, 0x1408 + 0x11c + (2 * 16 + lane) * 4),
                opp.cluster_sram_mv[lane][2]
            );
        }
        assert_eq!(
            rd32(&bundle, 0x1008 + 0x11c + (2 * 16 + 4) * 4),
            opp.cluster_volt_mv[0][2]
        );
        /* CS table at 0x1b64: top = 3, state 0 = 400 MHz, 650 mV, SRAM max(650, 750) = 750 mV. */
        assert_eq!(rd32(&bundle, 0x1b64), 3);
        assert_eq!(rd32(&bundle, 0x1b64 + 4), 3);
        assert_eq!(rd32(&bundle, 0x1b64 + 0x08), 400);
        assert_eq!(rd32(&bundle, 0x1b64 + 0x48), 650);
        assert_eq!(rd32(&bundle, 0x1b64 + 0xc8), 750);
        /* AFR table at 0x1cac: top = 2, state 2 = 1000 MHz, 820 mV, SRAM max(820, 760) = 820 mV. */
        assert_eq!(rd32(&bundle, 0x1cac), 2);
        assert_eq!(rd32(&bundle, 0x1cac + 0x08 + 2 * 4), 1000);
        assert_eq!(rd32(&bundle, 0x1cac + 0x48 + 2 * 8), 820);
        assert_eq!(rd32(&bundle, 0x1cac + 0xc8 + 2 * 8), 820);

        /* Verify GLOBALS tail shifted by +0x408 (0xe28+5+0x408 = 0x1235; policy 0xe31+0x408 = 0x1239). */
        assert_eq!(rd32(&policy, 0x0e28 + 5 + 0x408), 3);
        assert_eq!(rd32(&policy, 0x0e31 + 0x408), 1);
        assert_eq!(rd32(&policy, 0x0e31), 0);

        /* Verify POWER_PERFORMANCE: temp pointer at 0x3b50+0x48+0x1018 = 0x4bb0, ceiling behind
         * sensor mask (0x22b0+0x18), controller ceiling (0x2870+0x10+0x408, 0x2c88+0x28+0x408),
         * sampling words shifted by +0x408, and 0x279e untouched. */
        assert_eq!(rd64(&hwdata_b, 0x4bb0), pva + 0x140);
        assert_eq!(rd64(&hwdata_b, 0x3b98), 0);
        assert_eq!(rd32(&hwdata_b, 0x22b0 + 0x18), 800);
        assert_eq!(rd32(&hwdata_b, 0x2870 + 0x10 + 0x408), 800);
        assert_eq!(rd32(&hwdata_b, 0x2c88 + 0x28 + 0x408), 800);
        assert_eq!(rd32(&hwdata_b, 0x279e + 0x10), 0);
        assert_eq!(rd32(&hwdata_b, 0x04), 240_000);
        assert_eq!(rd32(&hwdata_b, 0x08), 240_000);
        assert_eq!(rd32(&hwdata_b, 0x2b48 + 0x408), 10_000);
        assert_eq!(rd32(&hwdata_b, 0x2c10 + 0x408), 10_000);
        assert_eq!(rd32(&hwdata_b, 0x2bbc + 0x408), initdata::f32_bits(10_000, 1));
        assert_eq!(rd32(&hwdata_b, 0x29e4 + 0x408), 20 * 4);
        assert_eq!(rd32(&hwdata_b, 0x29f0 + 0x408), initdata::f32_bits(19, 20));
        assert_eq!(rd32(&hwdata_b, 0x29f8 + 0x408), initdata::f32_bits(1, 20));
    }

    #[test]
    fn test_t6031_g15c_commands_and_handoff() {
        let spec = ok!(chip::lookup_by_id(0x6031));
        let cl = spec.classic_layout();

        /* Handoff contract accepts 27.2.x G15C with ascending 16 KiB-aligned kernel-half VAs
         * and rejects pre-27.2, wrong version, misaligned/non-ascending/low VAs, or wrong flags. */
        let h = ok!(cl.handoff.as_ref());
        let valid_vas = [
            0xffff_fc00_0000_0000,
            0xffff_fc00_0006_0000,
            0xffff_fc00_0018_c000,
        ];
        assert_eq!(h.property, c"apple,g16-handoff-version");
        assert!(abi::validate_classic_handoff(h, 2, [27, 2, 0], valid_vas, [0x1, 0x10, 0x0]));
        assert!(abi::validate_classic_handoff(
            h,
            2,
            [27, 2, 1],
            [0xffff_fc00_0000_4000, 0xffff_fc00_0008_0000, 0xffff_fc00_0020_0000],
            h.seg_flags
        ));
        assert!(!abi::validate_classic_handoff(h, 2, [14, 8, 3], valid_vas, h.seg_flags));
        assert!(!abi::validate_classic_handoff(h, 1, [27, 2, 0], valid_vas, h.seg_flags));
        assert!(!abi::validate_classic_handoff(
            h,
            2,
            [27, 2, 0],
            [valid_vas[0] + 0x1000, valid_vas[1], valid_vas[2]],
            h.seg_flags
        ));
        assert!(!abi::validate_classic_handoff(
            h,
            2,
            [27, 2, 0],
            [valid_vas[1], valid_vas[0], valid_vas[2]],
            h.seg_flags
        ));
        assert!(!abi::validate_classic_handoff(
            h,
            2,
            [27, 2, 0],
            [0x1_0000_0000, valid_vas[1], valid_vas[2]],
            h.seg_flags
        ));
        assert!(!abi::validate_classic_handoff(h, 2, [27, 2, 0], valid_vas, [0x1, 0x20, 0x0]));

        /* Compute command encoding uses G15C preempt tail (0x2980), 512 KiB context-store offsets,
         * PTC (0x60_0040_0020), and DUPM (0x3c0_0000_0140). */
        let mut buf = ok!(KVVec::with_capacity(0x1000, GFP_KERNEL));
        ok!(buf.resize(0x1000, 0, GFP_KERNEL));
        let p = cmd::ComputeEncodeParams {
            desc_low_va: 0x70_0100_0000,
            desc_fw_va: 0xffff_fc20_0050_0000,
            preempt_va: 0x70_0603_0000,
            context_store_gva: 0x70_0608_0000,
            is_g15s: true,
            classic: spec.classic,
            ..Default::default()
        };
        cmd::encode_classic_compute(&mut buf, None, &p);
        let reg_val = |reg: u32| -> Option<u64> {
            let count = u16::from_le_bytes([buf[0x728], buf[0x729]]) as usize;
            for i in 0..count {
                let off = 0x020 + i * 12;
                let r = u32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]]);
                if r == reg {
                    return Some(u64::from_le_bytes([
                        buf[off + 4],
                        buf[off + 5],
                        buf[off + 6],
                        buf[off + 7],
                        buf[off + 8],
                        buf[off + 9],
                        buf[off + 10],
                        buf[off + 11],
                    ]));
                }
            }
            None
        };
        assert_eq!(reg_val(0x1a4d0), Some(p.preempt_va + 0x2980));
        assert_eq!(reg_val(0x0a599), Some(0x60_0040_0020));
        assert_eq!(reg_val(0x0d411), Some(0x3c0_0000_0140));
        /* Context-store four offsets at StartCompute (seq @ 0x900) +0x188..+0x1a0. */
        let rd64 = |off: usize| -> u64 {
            u64::from_le_bytes([
                buf[off],
                buf[off + 1],
                buf[off + 2],
                buf[off + 3],
                buf[off + 4],
                buf[off + 5],
                buf[off + 6],
                buf[off + 7],
            ])
        };
        assert_eq!(rd64(0x900 + 0x188), p.context_store_gva);
        assert_eq!(rd64(0x900 + 0x190), p.context_store_gva + 0x3c400);
        assert_eq!(rd64(0x900 + 0x198), p.context_store_gva + 0x78800);
        assert_eq!(rd64(0x900 + 0x1a0), p.context_store_gva + 0x7a800);

        /* Base compute VA ranges carry 128 MiB pool + 4 MiB freelist + 512 KiB context store
         * below R_POOL_GVA (0x70_1000_0000); SCS context store carries 512 KiB. */
        let cr = vm::classic_compute_client_ranges(
            spec.classic_compute_seeds(),
            spec.classic_compute_preempt_bytes(),
            spec.classic_compute_ctx_bytes(),
        );
        assert_eq!(cr[0], (0x70_0400_0000, 0x0800_0000));
        assert_eq!(cr[1], (0x70_0c00_0000, 0x0040_0000));
        assert_eq!(cr[4].1, 0x8_0000);
        assert!(cr[4].0 + cr[4].1 <= 0x70_1000_0000);
        let r = vm::classic_scs_ranges_with_ctx(0, 8192, spec.classic_compute_ctx_bytes());
        assert_eq!(r[4], (0x70_b808_0000, 0x8_0000));
        assert_eq!(spec.classic_fs_uma_ptc(), 0x60_0040_0020);
        assert_eq!(
            ok!(chip::lookup_by_id(0x6030)).classic_fs_uma_ptc(),
            0x9f_0040_0020
        );
    }

    #[test]
    fn test_t6034_g15c_six_mcc_initdata() {
        let spec = ok!(chip::lookup_by_id(0x6034));
        assert_eq!(spec.gpu_gen, 15);
        assert_eq!(spec.gpu_variant, 'C' as u32);
        assert!(spec.is_classic());
        assert!(spec.is_classic_g15());
        assert!(spec.is_multicluster_host_block());
        assert_eq!(spec.max_tile_buffer_bytes, 32768);
        assert_eq!(spec.max_mesh_workgroups, 0);
        assert_eq!(spec.classic_compute_seeds(), 32768);
        assert_eq!(spec.classic_compute_ctx_bytes(), 0x80000);
        let prof = abi::select_profile(spec, core::ptr::null_mut());
        assert_eq!(abi::root_version_word(spec, prof), 0x0c8a_836f_0496_04b8);
        let h = ok!(spec.classic_layout().handoff.as_ref());
        assert_eq!(h.property, c"apple,g16-handoff-version");
        assert_eq!(h.compat, [27, 2]);

        let mut opp = chip::OppTable::load(core::ptr::null_mut(), false, 720);
        opp.count = 9;
        opp.tables = 4;
        for i in 0..9 {
            opp.freq_mhz[i] = if i == 0 { 0 } else { 300 + (i as u32) * 120 };
            opp.main_aux_freq_mhz[i] = opp.freq_mhz[i];
            for t in 0..4 {
                opp.cluster_volt_mv[t][i] = 600 + (i as u32) * 20 + (t as u32) * 5;
                opp.cluster_sram_mv[t][i] = 720 + (i as u32) * 15 + (t as u32) * 3;
            }
            opp.volt_mv[i] = opp.cluster_volt_mv[0][i];
            opp.sram_mv[i] = opp.cluster_sram_mv[0][i];
        }
        opp.cs_dies = 1;
        opp.cs_count = 4;
        opp.cs_sram_floor_mv[0] = 750;
        for i in 0..4 {
            opp.cs_freq_mhz[i] = 400 + (i as u32) * 200;
            opp.cs_volt_mv[0][i] = 650 + (i as u32) * 50;
        }
        opp.afr_dies = 1;
        opp.afr_count = 3;
        opp.afr_sram_floor_mv[0] = 760;
        for i in 0..3 {
            opp.afr_freq_mhz[i] = 500 + (i as u32) * 250;
            opp.afr_volt_mv[0][i] = 700 + (i as u32) * 60;
        }
        opp.memory_controllers = 6;
        opp.power_sample_clks = 240_000;
        opp.avg_power_filter_tc_ms = 200;

        /* Six-channel G15C accepts 6 MCCs and refuses T6031's 8 MCCs. */
        assert!(initdata::validate_classic_fabric(spec, &opp, 30));
        let mut bad = opp;
        bad.memory_controllers = 8;
        assert!(!initdata::validate_classic_fabric(spec, &bad, 30));
        bad.memory_controllers = 0;
        assert!(!initdata::validate_classic_fabric(spec, &bad, 30));

        let rd32 = |b: &[u8], off: usize| -> u32 {
            u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
        };
        let rd64 = |b: &[u8], off: usize| -> u64 {
            u64::from_le_bytes([
                b[off],
                b[off + 1],
                b[off + 2],
                b[off + 3],
                b[off + 4],
                b[off + 5],
                b[off + 6],
                b[off + 7],
            ])
        };
        let mk_buf = |v: &mut KVVec<u8>, gpu_va: u64| initdata::FwBuf {
            cpu: v.as_mut_ptr(),
            gpu_va,
            size: v.len(),
            pages_ptr: core::ptr::null(),
            nr_pages: 0,
        };

        let mut root: KVVec<u8> = ok!(KVVec::with_capacity(prof.initdata_root_size, GFP_KERNEL));
        ok!(root.resize(prof.initdata_root_size, 0, GFP_KERNEL));
        let mut bundle: KVVec<u8> = ok!(KVVec::with_capacity(0x8000, GFP_KERNEL));
        ok!(bundle.resize(0x8000, 0, GFP_KERNEL));
        let mut priv_c: KVVec<u8> = ok!(KVVec::with_capacity(
            initdata::CLASSIC_PRIV_CLUSTER_SIZE,
            GFP_KERNEL
        ));
        ok!(priv_c.resize(initdata::CLASSIC_PRIV_CLUSTER_SIZE, 0, GFP_KERNEL));
        let mut hwdata_b: KVVec<u8> = ok!(KVVec::with_capacity(
            spec.classic_layout().power_alloc_bytes,
            GFP_KERNEL
        ));
        ok!(hwdata_b.resize(spec.classic_layout().power_alloc_bytes, 0, GFP_KERNEL));
        let mut policy: KVVec<u8> = ok!(KVVec::with_capacity(0x4000, GFP_KERNEL));
        ok!(policy.resize(0x4000, 0, GFP_KERNEL));

        let mut data = initdata::InitData {
            profile: prof,
            root: mk_buf(&mut root, 0xffff_fc20_0010_0000),
            region_a: initdata::FwBuf {
                gpu_va: 0xffff_fc20_0010_8000,
                ..initdata::FwBuf::empty()
            },
            fwctl: initdata::FwBuf {
                gpu_va: 0xffff_fc20_0011_0000,
                ..initdata::FwBuf::empty()
            },
            log_buf: initdata::FwBuf {
                gpu_va: 0xffff_fc20_0011_8000,
                size: initdata::CLASSIC_LOG_BUF_SIZE,
                ..initdata::FwBuf::empty()
            },
            bundle: mk_buf(&mut bundle, 0xffff_fc20_0012_c000),
            priv_cluster: mk_buf(&mut priv_c, 0xffff_fc20_0013_8000),
            hwdata_b: mk_buf(&mut hwdata_b, 0xffff_fc20_0023_c000),
            policy: mk_buf(&mut policy, 0xffff_fc20_0024_8000),
            qos: initdata::FwBuf::empty(),
            zero_page: initdata::FwBuf::empty(),
            pb_desc: initdata::FwBuf::empty(),
            page_pool_desc: initdata::FwBuf::empty(),
            comp_ring0: initdata::FwBuf::empty(),
            comp_ring1: initdata::FwBuf::empty(),
            lower_uma: initdata::FwBuf {
                gpu_va: 0xffff_fc20_0025_0000,
                ..initdata::FwBuf::empty()
            },
            lower_param: initdata::FwBuf {
                gpu_va: 0xffff_fc20_0025_c000,
                ..initdata::FwBuf::empty()
            },
            pri_ctrl_state: core::ptr::null_mut(),
            sec_ctrl_state: core::ptr::null_mut(),
            pri_devctl_ring: core::ptr::null_mut(),
            sec_devctl_ring: core::ptr::null_mut(),
            event_state: core::ptr::null_mut(),
            event_ring: core::ptr::null_mut(),
            sec_event_state: core::ptr::null_mut(),
            sec_event_ring: core::ptr::null_mut(),
            work_states: [core::ptr::null_mut(); 12],
            work_rings: [core::ptr::null_mut(); 12],
            ready_ctrl_word: core::ptr::null_mut(),
            pri_devctl_prod: 0,
        };

        // SAFETY: `bundle` is exclusively owned by this test.
        initdata::populate_mmio_regmap(spec, 0x04_0800_0000, None, unsafe {
            data.bundle.as_mut_slice()
        });
        initdata::populate_classic_bundle(spec, 0x04_0800_0000, None, &opp, 30, &mut data);

        /* Slot 3 maps 6 contiguous MCC banks (6 * 0x18000 = 0x90000); MAIN keeps 40 physical
         * core slots while power-up topology carries 30 enabled cores and 0x3f active MCC mask. */
        let esz = core::mem::size_of::<abi::FwRegmapEntry>();
        assert_eq!(rd64(&bundle, 0x640 + 3 * esz), 0x2_201c_4000);
        assert_eq!(rd32(&bundle, 0x640 + 3 * esz + 0x10), 6 * 0x18000);
        assert_eq!(rd32(&bundle, 0x640 + 3 * esz + 0x14), 0x18000);
        assert_eq!(rd32(&bundle, 0x0fc0 + 0x11c), 40);
        assert_eq!(rd32(&bundle, 0x10a4), 30);
        assert_eq!(rd64(&bundle, 0x10a8), 0x3f);
    }

    #[test]
    fn test_t6032_g15d_dual_die_initdata_and_commands() {
        let spec = ok!(chip::lookup_by_id(0x6032));
        assert_eq!(spec.gpu_gen, 15);
        assert_eq!(spec.gpu_variant, 'D' as u32);
        assert!(spec.is_classic());
        assert!(spec.is_classic_g15());
        assert!(spec.is_multicluster_host_block());
        assert_eq!(spec.max_tile_buffer_bytes, 32768);
        assert_eq!(spec.max_mesh_workgroups, 0);
        assert!(!ring::render_ray(spec));
        assert_eq!(spec.classic_compute_seeds(), 32768);
        assert_eq!(spec.classic_compute_preempt_bytes(), 0x8000);
        assert_eq!(spec.classic_compute_ctx_bytes(), 0x10_0000);
        let prof = abi::select_profile(spec, core::ptr::null_mut());
        assert_eq!(abi::root_version_word(spec, prof), 0x0c8a_836f_0496_04b8);

        /* G15D shares the Classic handoff contract even when the segment sizes differ. */
        let h = ok!(spec.classic_layout().handoff.as_ref());
        assert_eq!(h.property, c"apple,g16-handoff-version");
        let base = 0xffff_fc00_0000_0000;
        let vas = [base, base + 0x64000, base + 0x18c000];
        let flags = [0x1, 0x10, 0x0];
        assert!(abi::validate_classic_handoff(h, 2, [27, 2, 0], vas, flags));
        assert!(abi::validate_classic_handoff(
            h,
            2,
            [27, 2, 1],
            [base, base + 0x60000, vas[2]],
            flags
        ));
        assert!(!abi::validate_classic_handoff(
            h,
            2,
            [27, 2, 0],
            [base, vas[1], vas[1]],
            flags
        ));
        assert!(!abi::validate_classic_handoff(h, 2, [27, 1, 0], vas, flags));

        let mut opp = chip::OppTable::load(core::ptr::null_mut(), false, 720);
        opp.count = 9;
        opp.tables = 8;
        for i in 0..9 {
            opp.freq_mhz[i] = if i == 0 { 0 } else { 300 + (i as u32) * 120 };
            opp.main_aux_freq_mhz[i] = opp.freq_mhz[i];
            for t in 0..8 {
                opp.cluster_volt_mv[t][i] = 600 + (i as u32) * 20 + (t as u32) * 4;
                opp.cluster_sram_mv[t][i] = 720 + (i as u32) * 15 + (t as u32) * 3;
            }
            opp.volt_mv[i] = opp.cluster_volt_mv[0][i];
            opp.sram_mv[i] = opp.cluster_sram_mv[0][i];
        }
        opp.cs_dies = 2;
        opp.cs_count = 4;
        opp.cs_sram_floor_mv = [750, 770];
        for i in 0..4 {
            opp.cs_freq_mhz[i] = 400 + (i as u32) * 200;
            opp.cs_volt_mv[0][i] = 650 + (i as u32) * 50;
            opp.cs_volt_mv[1][i] = 665 + (i as u32) * 50;
        }
        opp.afr_dies = 2;
        opp.afr_count = 3;
        opp.afr_sram_floor_mv = [760, 785];
        for i in 0..3 {
            opp.afr_freq_mhz[i] = 500 + (i as u32) * 250;
            opp.afr_volt_mv[0][i] = 700 + (i as u32) * 60;
            opp.afr_volt_mv[1][i] = 715 + (i as u32) * 60;
        }
        opp.memory_controllers = 16;
        opp.power_sample_clks = 240_000;
        opp.avg_power_filter_tc_ms = 200;

        /* Dual-die fabric requires 8 voltage tables, 2-die CS/AFR tables, and 16 MCCs. */
        assert!(initdata::validate_classic_fabric(spec, &opp, 80));
        assert!(initdata::validate_classic_fabric(spec, &opp, 60));
        let mut bad = opp;
        bad.tables = 4;
        assert!(!initdata::validate_classic_fabric(spec, &bad, 80));
        bad = opp;
        bad.cs_dies = 1;
        assert!(!initdata::validate_classic_fabric(spec, &bad, 80));
        bad = opp;
        bad.afr_dies = 1;
        assert!(!initdata::validate_classic_fabric(spec, &bad, 80));
        bad = opp;
        bad.memory_controllers = 8;
        assert!(!initdata::validate_classic_fabric(spec, &bad, 80));

        /* Verify dual-die MMIO instances on slots 1, 3, 13, and 18. */
        let find_win = |slot: u8| {
            spec.mmio
                .windows
                .iter()
                .find(|w| w.slot == slot)
                .copied()
        };
        let w1 = ok!(find_win(1));
        assert_eq!(w1.count(), 2);
        assert!(!w1.rw);
        assert_eq!(w1.instance(0), 0x2_9044_4000);
        assert_eq!(w1.instance(1), 0x22_9044_4000);
        let w3 = ok!(find_win(3));
        assert_eq!(w3.count(), 16);
        assert_eq!(w3.instance(0), 0x2_201c_4000);
        assert_eq!(w3.instance(7), 0x2_2e1c_4000);
        assert_eq!(w3.instance(8), 0x22_201c_4000);
        assert_eq!(w3.instance(15), 0x22_2e1c_4000);
        let w13 = ok!(find_win(13));
        assert_eq!(w13.count(), 1);
        assert!(w13.rw);
        assert_eq!(w13.instance(0), 0x23_c945_c000);
        let w18 = ok!(find_win(18));
        assert_eq!(w18.count(), 2);
        assert!(w18.sgx_rel);
        assert_eq!(w18.instance(0), 0x00eb_4000);
        assert_eq!(w18.instance(1), 0x20_00eb_4000);

        let rd32 = |b: &[u8], off: usize| -> u32 {
            u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
        };
        let rd64 = |b: &[u8], off: usize| -> u64 {
            u64::from_le_bytes([
                b[off],
                b[off + 1],
                b[off + 2],
                b[off + 3],
                b[off + 4],
                b[off + 5],
                b[off + 6],
                b[off + 7],
            ])
        };
        let mk_buf = |v: &mut KVVec<u8>, gpu_va: u64| initdata::FwBuf {
            cpu: v.as_mut_ptr(),
            gpu_va,
            size: v.len(),
            pages_ptr: core::ptr::null(),
            nr_pages: 0,
        };

        let mut root: KVVec<u8> = ok!(KVVec::with_capacity(prof.initdata_root_size, GFP_KERNEL));
        ok!(root.resize(prof.initdata_root_size, 0, GFP_KERNEL));
        let mut bundle: KVVec<u8> = ok!(KVVec::with_capacity(0x8000, GFP_KERNEL));
        ok!(bundle.resize(0x8000, 0, GFP_KERNEL));
        let mut priv_c: KVVec<u8> = ok!(KVVec::with_capacity(
            initdata::CLASSIC_PRIV_CLUSTER_SIZE,
            GFP_KERNEL
        ));
        ok!(priv_c.resize(initdata::CLASSIC_PRIV_CLUSTER_SIZE, 0, GFP_KERNEL));
        let mut hwdata_b: KVVec<u8> = ok!(KVVec::with_capacity(
            spec.classic_layout().power_alloc_bytes,
            GFP_KERNEL
        ));
        ok!(hwdata_b.resize(spec.classic_layout().power_alloc_bytes, 0, GFP_KERNEL));
        let mut policy: KVVec<u8> = ok!(KVVec::with_capacity(0x4000, GFP_KERNEL));
        ok!(policy.resize(0x4000, 0, GFP_KERNEL));

        let mut data = initdata::InitData {
            profile: prof,
            root: mk_buf(&mut root, 0xffff_fc20_0010_0000),
            region_a: initdata::FwBuf {
                gpu_va: 0xffff_fc20_0010_8000,
                ..initdata::FwBuf::empty()
            },
            fwctl: initdata::FwBuf {
                gpu_va: 0xffff_fc20_0011_0000,
                ..initdata::FwBuf::empty()
            },
            log_buf: initdata::FwBuf {
                gpu_va: 0xffff_fc20_0011_8000,
                size: initdata::CLASSIC_LOG_BUF_SIZE,
                ..initdata::FwBuf::empty()
            },
            bundle: mk_buf(&mut bundle, 0xffff_fc20_0012_c000),
            priv_cluster: mk_buf(&mut priv_c, 0xffff_fc20_0013_8000),
            hwdata_b: mk_buf(&mut hwdata_b, 0xffff_fc20_0023_c000),
            policy: mk_buf(&mut policy, 0xffff_fc20_0024_8000),
            qos: initdata::FwBuf::empty(),
            zero_page: initdata::FwBuf::empty(),
            pb_desc: initdata::FwBuf::empty(),
            page_pool_desc: initdata::FwBuf::empty(),
            comp_ring0: initdata::FwBuf::empty(),
            comp_ring1: initdata::FwBuf::empty(),
            lower_uma: initdata::FwBuf {
                gpu_va: 0xffff_fc20_0025_0000,
                ..initdata::FwBuf::empty()
            },
            lower_param: initdata::FwBuf {
                gpu_va: 0xffff_fc20_0025_c000,
                ..initdata::FwBuf::empty()
            },
            pri_ctrl_state: core::ptr::null_mut(),
            sec_ctrl_state: core::ptr::null_mut(),
            pri_devctl_ring: core::ptr::null_mut(),
            sec_devctl_ring: core::ptr::null_mut(),
            event_state: core::ptr::null_mut(),
            event_ring: core::ptr::null_mut(),
            sec_event_state: core::ptr::null_mut(),
            sec_event_ring: core::ptr::null_mut(),
            work_states: [core::ptr::null_mut(); 12],
            work_rings: [core::ptr::null_mut(); 12],
            ready_ctrl_word: core::ptr::null_mut(),
            pri_devctl_prod: 0,
        };

        // SAFETY: `bundle` is exclusively owned by this test.
        initdata::populate_mmio_regmap(spec, 0x04_0800_0000, None, unsafe {
            data.bundle.as_mut_slice()
        });
        initdata::populate_classic_bundle(spec, 0x04_0800_0000, None, &opp, 80, &mut data);

        /* Verify regmap entries for slots 1, 3, 13, 18. */
        let esz = core::mem::size_of::<abi::FwRegmapEntry>();
        assert_eq!(rd64(&bundle, 0x640 + 1 * esz), 0x2_9044_4000);
        assert_eq!(rd32(&bundle, 0x640 + 1 * esz + 0x10), 2 * 0x4000);
        assert_eq!(rd32(&bundle, 0x640 + 1 * esz + 0x14), 0x4000);
        assert_eq!(rd64(&bundle, 0x640 + 3 * esz), 0x2_201c_4000);
        assert_eq!(rd32(&bundle, 0x640 + 3 * esz + 0x10), 16 * 0x18000);
        assert_eq!(rd32(&bundle, 0x640 + 3 * esz + 0x14), 0x18000);
        assert_eq!(rd64(&bundle, 0x640 + 13 * esz), 0x23_c945_c000);
        assert_eq!(rd32(&bundle, 0x640 + 13 * esz + 0x10), 0x4000);
        assert_eq!(rd64(&bundle, 0x640 + 18 * esz), 0x04_08eb_4000);
        assert_eq!(rd32(&bundle, 0x640 + 18 * esz + 0x10), 2 * 0x4000);

        /* Verify MAIN: 80 core slots, topology 80 / 0xffff, 8 voltage lanes + lane 8 fallback,
         * and dual-die CS/AFR lanes 0 & 1. */
        assert_eq!(rd32(&bundle, 0x0fc0 + 0x11c), 80);
        assert_eq!(rd32(&bundle, 0x10a4), 80);
        assert_eq!(rd64(&bundle, 0x10a8), 0xffff);
        for lane in 0..8usize {
            assert_eq!(
                rd32(&bundle, 0x1008 + 0x11c + (2 * 16 + lane) * 4),
                opp.cluster_volt_mv[lane][2]
            );
            assert_eq!(
                rd32(&bundle, 0x1408 + 0x11c + (2 * 16 + lane) * 4),
                opp.cluster_sram_mv[lane][2]
            );
        }
        assert_eq!(
            rd32(&bundle, 0x1008 + 0x11c + (2 * 16 + 8) * 4),
            opp.cluster_volt_mv[0][2]
        );
        /* CS @ 0x1b64: state 0 (650/750, 665/770), state 3 (800/800, 815/815). */
        assert_eq!(rd32(&bundle, 0x1b64 + 0x48), 650);
        assert_eq!(rd32(&bundle, 0x1b64 + 0x4c), 665);
        assert_eq!(rd32(&bundle, 0x1b64 + 0xc8), 750);
        assert_eq!(rd32(&bundle, 0x1b64 + 0xcc), 770);
        assert_eq!(rd32(&bundle, 0x1b64 + 0x48 + 3 * 8), 800);
        assert_eq!(rd32(&bundle, 0x1b64 + 0x4c + 3 * 8), 815);
        assert_eq!(rd32(&bundle, 0x1b64 + 0xc8 + 3 * 8), 800);
        assert_eq!(rd32(&bundle, 0x1b64 + 0xcc + 3 * 8), 815);
        /* AFR @ 0x1cac: state 0 (700/760, 715/785), state 2 (820/820, 835/835). */
        assert_eq!(rd32(&bundle, 0x1cac + 0x48), 700);
        assert_eq!(rd32(&bundle, 0x1cac + 0x4c), 715);
        assert_eq!(rd32(&bundle, 0x1cac + 0xc8), 760);
        assert_eq!(rd32(&bundle, 0x1cac + 0xcc), 785);
        assert_eq!(rd32(&bundle, 0x1cac + 0x48 + 2 * 8), 820);
        assert_eq!(rd32(&bundle, 0x1cac + 0x4c + 2 * 8), 835);
        assert_eq!(rd32(&bundle, 0x1cac + 0xc8 + 2 * 8), 820);
        assert_eq!(rd32(&bundle, 0x1cac + 0xcc + 2 * 8), 835);

        /* Compute command encoding uses G15D preempt tail (0x4580), 1 MiB context-store offsets,
         * and 32 KiB preempt + 1 MiB context-store VM ranges below R_POOL_GVA. */
        let mut buf = ok!(KVVec::with_capacity(0x1000, GFP_KERNEL));
        ok!(buf.resize(0x1000, 0, GFP_KERNEL));
        let p = cmd::ComputeEncodeParams {
            desc_low_va: 0x70_0100_0000,
            desc_fw_va: 0xffff_fc20_0050_0000,
            preempt_va: 0x70_0603_0000,
            context_store_gva: 0x70_0608_0000,
            is_g15s: true,
            classic: spec.classic,
            ..Default::default()
        };
        cmd::encode_classic_compute(&mut buf, None, &p);
        let reg_val = |reg: u32| -> Option<u64> {
            let count = u16::from_le_bytes([buf[0x728], buf[0x729]]) as usize;
            for i in 0..count {
                let off = 0x020 + i * 12;
                let r = u32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]]);
                if r == reg {
                    return Some(u64::from_le_bytes([
                        buf[off + 4],
                        buf[off + 5],
                        buf[off + 6],
                        buf[off + 7],
                        buf[off + 8],
                        buf[off + 9],
                        buf[off + 10],
                        buf[off + 11],
                    ]));
                }
            }
            None
        };
        assert_eq!(reg_val(0x1a4d0), Some(p.preempt_va + 0x4580));
        assert_eq!(rd64(&buf, 0x900 + 0x188), p.context_store_gva);
        assert_eq!(rd64(&buf, 0x900 + 0x190), p.context_store_gva + 0x78400);
        assert_eq!(rd64(&buf, 0x900 + 0x198), p.context_store_gva + 0xf0800);
        assert_eq!(rd64(&buf, 0x900 + 0x1a0), p.context_store_gva + 0xf4800);

        let cr = vm::classic_compute_client_ranges(
            spec.classic_compute_seeds(),
            spec.classic_compute_preempt_bytes(),
            spec.classic_compute_ctx_bytes(),
        );
        assert_eq!(cr[3].1, 0x8000);
        assert!(cr[3].0 + cr[3].1 <= cr[5].0);
        assert_eq!(cr[4].1, 0x10_0000);
        assert!(cr[4].0 + cr[4].1 <= 0x70_1000_0000);
        let sr = vm::classic_scs_ranges_with_sizes(
            0,
            8192,
            spec.classic_compute_preempt_bytes(),
            spec.classic_compute_ctx_bytes(),
        );
        assert_eq!(sr[3], (0x70_b803_0000, 0x8000));
        assert_eq!(sr[4], (0x70_b808_0000, 0x10_0000));
    }

    /* Expand each wire offset separately so KUnit reports the failing field. */
    macro_rules! check_words {
        ($read:ident, $buf:expr; $($offset:expr => $value:expr),+ $(,)?) => {
            $(assert_eq!($read($buf, $offset), $value);)+
        };
    }

    fn register_off(slot: usize) -> usize {
        v::V26B123_REGISTER_MAP_OFF + slot * v::V26B123_REGISTER_MAP_ENTRY_SIZE
    }

    #[test]
    fn test_v26b123_register_table_and_remap() {
        let (mut hw, wins) = (wire_buf(v::V26B123_HWDATA_ALLOC_SIZE), &v::T6040_REGISTER_WINDOWS);
        let (mut mapped, mut saw41) = (0usize, false);
        ok!(v::populate_v26b123_register_table(&mut hw, wins, 0, |va, phys, span, _| {
            mapped += 1;
            saw41 |= (phys, va, span) == (0x2_88e1_c000, 0xffff_fc21_8046_8000, 0x8000);
            Ok(())
        }));
        assert_eq!(mapped, 31); checks!(saw41);
        for slot in [2, 5, 6, 7, 8, 25, 26, 27, 32, 35, 43, 47, 52, 53, 54, 55, 58] {
            let off = register_off(slot);
            eqs!(rd64(&hw, off) => 0, rd32(&hw, off + 0x20) => 2);
        }
        let (gptbat, last) = (register_off(37), register_off(48));
        check_words!(rd64, &hw; register_off(4) => 0x5_0244_c000, gptbat => v::GPTBAT_PHYS,
                     gptbat + 8 => 0xffff_fc21_8041_0000, gptbat + 0x18 => 0xd6_0000,
                     last => 0x2_88e6_0000, last + 0x18 => 0xe6_0000);
        check_words!(rd32, &hw; register_off(4) + 0x20 => 0, gptbat + 0x10 => 0x2_0000,
                     gptbat + 0x14 => 0x2_0000, gptbat + 0x20 => 2, last + 0x10 => 0x58);
        let e = v::populate_v26b123_register_table(&mut hw, &wins[..24], 0, |_, _, _, _| Ok(()));
        checks!(e.is_err());
        eqs!(v::v26b123_register_slot(25) => None, v::v26b123_register_slot(43) => Some(48));
    }

    #[test]
    fn test_v26b123_hwdata_and_power_config() {
        let pm = |m: &[u32; 16]| ok!(v::v26b123_parse_perf_map(m));
        let states_a = pm(&[0, 1, 2, 3, 4, 6, 8, 10, 12, 14, 15, 0, 0, 0, 0, 0]);
        let states_b = pm(&[0, 1, 2, 3, 4, 6, 7, 9, 11, 13, 15, 0, 0, 0, 0, 0]);
        let mut leakage = [0u32; 56];
        for (i, val) in [
            (0, 0x4120_0000), (1, 0x4130_0000), (32, 0x4080_0000),
            (33, 0x40a0_0000), (52, 0x4000_0000), (54, 0x3f80_0000),
        ] { leakage[i] = val; }
        let cal = v::T6040Calibration {
            states_a, states_b, relative_a: [0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100],
            relative_b: [0, 0, 7, 14, 21, 35, 50, 64, 78, 92, 100], sram_min_mv: 810, leakage,
            max_power_mw: 70_000, active_mcc_mask: None, aon_table: None, clusters: 2,
            core_mask: 0xfffff, base_pstate: 1,
        };
        let mut opps = ok!(KVVec::from_elem(v::V26b123Opp::default(), 16, GFP_KERNEL));
        for (i, o) in opps.iter_mut().enumerate() {
            o.cells = 2; o.freq_hz = i as u64 * 100_000_000;
            if i != 0 {
                o.volt_uv[0] = 600_000 + i as u32 * 25_000;
                o.volt_uv[1] = 605_000 + i as u32 * 25_000;
            }
        }
        checks!(cal.check_opps(&opps).is_ok(), cal.check_cores(&[0x3ff, 0x3ff]).is_ok(),
                cal.check_cores(&[0x3ff, 0x1ff]).is_err());
        let mut aux_opps = ok!(KVVec::from_elem(v::V26b123Opp::default(), 4, GFP_KERNEL));
        for (i, o) in aux_opps.iter_mut().enumerate() {
            o.cells = 1; o.freq_hz = (i as u64 + 1) * 300_000_000;
            o.volt_uv[0] = 700_000 + i as u32 * 50_000;
        }
        let mut hw = wire_buf(v::V26B123_HWDATA_ALLOC_SIZE);
        let w = &v::T6040_REGISTER_WINDOWS;
        ok!(v::populate_v26b123_register_table(&mut hw, w, 0, |_, _, _, _| Ok(())));
        ok!(v::populate_v26b123_hwdata(&mut hw, &v::V26b123HwDataArgs {
            chip_id: 0x6040, active_cores: 20, opps: &opps, cs_opps: Some(&aux_opps),
            afr_opps: &aux_opps, cal: &cal, perf_a_replicate_lanes: false,
            gptbat_va: 0xffff_fc21_8041_0000, gptbat_size: v::GPTBAT_SIZE,
            completion_low: [0x70_03f0_0000, 0x70_03f2_8000],
            completion_high: [fw_va(0x48_0000), fw_va(0x70_0000)],
            qos_va: fw_va(0x80_0000), auxiliary_va: fw_va(0x90_0000),
            relative_words: None, legacy_hw_overlay: &[], overrides: &v::T6040_HWDATA_OVERRIDES,
        }));
        check_words!(rd64, &hw; register_off(37) => v::GPTBAT_PHYS,
                     0x0fa0 => 0xffff_fc21_8041_0000, 0x2740 => 0x70_03f0_0000,
                     0x2788 => fw_va(0x70_0000), 0x27d8 => fw_va(0x80_0000),
                     0x27e0 => fw_va(0x90_0000));
        check_words!(rd32, &hw; 0x0fa8 => v::GPTBAT_SIZE, 0x0fb0 => 0x6040, 0x1044 => 12,
                     0x10a4 => 20, 0x10d4 => 19, 0x10dc => 20, 0x19e4 => 0,
                     0x19e4 + 10 * 4 => 0x42c8_0000, 0x1a24 + 10 * 4 => 0x42c8_0000, 0x268c => 20,
                     0x271c => 150, 0x2734 => 1, 0x2844 => 0x10000, 0x2848 => 0x10000);
        let mut pwr = wire_buf(v::V26B123_POWER_CONFIG_ALLOC_SIZE);
        ok!(v::populate_v26b123_power_config(&mut pwr, &v::V26b123PowerConfigArgs {
            config_va: fw_va(0x100_0000), aon_va: fw_va(0xc050_0000), startup_word: 0xdead_beef,
            max_power_mw: 70_000, leakage: &leakage, legacy_power_overlay: &[],
        }));
        check_words!(rd32, &pwr; 0x0004 => 200_000, 0x009c => 1, 0x00d0 => 0x3f82_8f5c,
                     0x09f0 => v::u32_to_f32_bits(70_000),
                     0x09fc => v::neg_1000_div_u32_f32_bits(70_000), 0x0a14 => 70_000, 0x0ac8 => 0,
                     0x0acc => 70_000, 0x0ae0 => 0x5dc00, 0x2a2c => v::u32_to_f32_bits(70_000),
                     0x6348 => u32::from_be_bytes(*b"g0TR"), 0x6a7c => 0xdead_beef, 0x6ac8 => 1,
                     0x6ad4 => 0x4120_0000, 0x6ad4 + 54 * 4 => 0x3f80_0000);
        check_words!(rd64, &pwr; 0x3b98 => fw_va(0x100_0080), 0x6340 => fw_va(0xc050_0000));
    }

    #[test]
    fn test_v26b123_power_state_region_c_aon_main_root_initbm() {
        let mut ps = wire_buf(v::V26B123_POWER_STATE_ALLOC_SIZE);
        ok!(v::populate_v26b123_power_state(&mut ps, 70_000, &v::T6040_POWER_STATE_OVERRIDES));
        check_words!(rd32, &ps; 0x010 => 31, 0x014 => 0x3d25_bea1, 0x018 => 0x3f4f_2e49,
                     0x0d8 => 0x4214_0000, 0x0dc => 0x414e_eeee, 0x12c => 70_000,
                     0x130 => 0x3ecf_2e49, 0x134 => 0x3e3b_d7b3, 0x640 => 900);
        let mut rc = wire_buf(v::V26B123_REGION_C_SIZE);
        ok!(v::populate_v26b123_region_c(&mut rc, &v::T6040_REGION_C, 70_000));
        check_words!(rd32, &rc; 0x0024 => 0xbb8, 0x0030 => 1, 0x0038 => 1, 0x0040 => 0x78,
                     0x0088 => 70_000, 0x07c8 => 1500, 0x09dc => 50, 0x09e4 => 1,
                     0x09e8 => 0x0102_0200, 0x0e0c => 250, 0x0e21 => 1, 0x0e3d => 3, 0x0e41 => 1);
        assert_eq!(*ok!(rc.get(0x006e)), 1);
        let mut aon = [0u8; v::V26B123_AON_TABLE_SIZE];
        ok!(v::populate_v26b123_aon_table(&mut aon, &v::T6040_AON_SENSORS));
        check_words!(rd32, &aon; 0 => u32::from_be_bytes(*b"g0TR"), 4 => 0x006b_0001,
                     8 => 0x0000_1401, 24 => u32::from_be_bytes(*b"r0TR"),
                     28 => 0x00c1_0001, 36 => 0);
        let mut mc = wire_buf(v::MAIN_CONFIG_SIZE);
        let (bva, pva) = (fw_va(0x50_0000), fw_va(0x100_0000));
        ok!(v::populate_v26b123_main_config(&mut mc, &v::V26b123MainConfigArgs {
            hw_data_va: fw_va(0x91_0000), main_config_va: bva + v::MAIN_CONFIG_OFF as u64,
            state_grid_va: pva, status_a_va: pva + v::STATUS_A_OFF as u64,
            work_rings_va: bva + v::WORK_RINGS_OFF as u64, view_va: [1, 2, 3, 4, 5],
            firmware_area_va: [fw_va(0x41_0000); 2], zero_page_va: fw_va(0x54_0000),
            pb_descriptors_low_va: 0x70_0183_8000, pb_descriptors_va: fw_va(0x60_0000),
            page_pool_descriptors_low_va: 0x70_0184_0000,
            page_pool_descriptors_va: fw_va(0x60_4000), power_config_va: fw_va(0x92_0000),
        }));
        check_words!(rd64, &mc; 0x000 => fw_va(0x91_0000),
                     0x1a0 + 0x18 => bva + v::DEVCTL_RING_OFF as u64,
                     0x471 => 0, 0x481 => fw_va(0x92_0000));
        check_words!(rd32, &mc; 0x300 => 4, 0x32c => 0, 0x344 => 0, 0x3e0 => 0xff);
        let mut root = [0u8; v::V26B123_MERGED_ROOT_SIZE];
        ok!(v::populate_v26b123_merged_root(&mut root, &v::V26b123MergedRootArgs {
            region_a_va: fw_va(0x10_0000), main_config_va: bva + v::MAIN_CONFIG_OFF as u64,
            region_c_va: fw_va(0x20_0000), status_a_va: pva + v::STATUS_A_OFF as u64,
            status_b_va: pva + v::STATUS_B_OFF as u64, power_state_va: fw_va(0x17_0000),
            config_va: pva + v::CONFIG_OFF as u64, uat_ias: 42, uat_oas: 42,
        }));
        check_words!(rd64, &root; 0x00 => v::ROOT_VER_V26B123_HAL200,
                     0xa8 => pva + v::STATUS_A_OFF as u64, 0xb0 => pva + v::STATUS_B_OFF as u64,
                     0xb8 => fw_va(0x17_0000), 0xc0 => pva + v::CONFIG_OFF as u64);
        check_words!(rd32, &root; 0x28 => 0, 0x2c => 1);
        let mut bm = [0u8; v::SKSM_INIT_BUFFER_MANAGER_SIZE];
        ok!(v::encode_sksm_init_buffer_manager(&mut bm, 7, 3, fw_va(0x123_4000), 0x400));
        check_words!(rd32, &bm; 0x00 => 5, 0x04 => 7, 0x08 => 3, 0x14 => 0x400);
        assert_eq!(rd64(&bm, 0x0c), fw_va(0x123_4000));
    }

    #[test]
    fn test_t6040_v26b123_protocol_and_layout() {
        let spec = ok!(chip::lookup_by_id(0x6040));
        let prof = abi::select_profile(spec, core::ptr::null_mut());
        checks!(spec.is_sksm_v26b123(), spec.has_sksm_gtp_slices(), !spec.is_m5_family(),
                !spec.is_classic(), spec.has_flag(chip::CHIP_F_CLEAN_TABLES),
                spec.has_flag(chip::CHIP_F_PAGE_TLBI),
                spec.has_flag(chip::CHIP_F_NATIVE_GPU_PERMS));
        let rw = uat::to_native_gpu_pte(uat::PTE_GPU_SHARED_RW);
        let ro = uat::to_native_gpu_pte(uat::PTE_GPU_SHARED_RO);
        eqs!(spec.max_tile_buffer_bytes => 32768, spec.max_mesh_workgroups => 256,
             abi::root_version_word(spec, prof) => abi::ROOT_VER_SKSM_26B123,
             rw & (3u64 << 6) => 0, ro & (3u64 << 6) => 0, ro & (1u64 << 54) => 0,
             uat::to_native_gpu_pte(uat::PTE_FW_SHARED_RW) => uat::PTE_FW_SHARED_RW,
             cmd::sksm_pointer_prod_off(true) => 0x50, cmd::sksm_pointer_prod_off(false) => 0x40);
        checks!(rw & (1u64 << 53) != 0, rw & (1u64 << 54) != 0, ro & (1u64 << 53) != 0,
                (uat::PTE_GPU_FW_SHARED_RW | uat::PTE_NG) & uat::PTE_NG != 0);
        let mut pb = [0xffu8; 0x80];
        cmd::encode_sksm_pointer_block_v25g83(&mut pb);
        check_words!(rd32, &pb; 0x40 => 0, 0x50 => 0, 0x60 => cmd::SKSM_ITEM_RING_ENTRIES);
        let clay = queue::SksmComputeLayout::new_for(false, true, 32);
        let ((op_va, op_sz), (cpool_va, _)) =
            (clay.range(queue::CompObj::Operand), clay.range(queue::CompObj::Pool));
        let rlay = queue::SksmRenderLayout::new_for(cmd::PbLayout::new(false, 24 << 30), true, 0);
        let ((tr_v, tr_s), (tp_v, tp_s), (tv_v, tv_s)) = (
            rlay.range(queue::RendObj::TargetRec), rlay.range(queue::RendObj::Tpc),
            rlay.range(queue::RendObj::Tvb),
        );
        let rend_end =
            queue::SKSM_RENDER_COMPACT_BASE + queue::sksm_render_compact_slice(false, false);
        eqs!(op_sz => 0x44000, tp_s => 0x00a4_0000);
        checks!(op_va + op_sz <= cpool_va, tr_v + tr_s <= tp_v,
                tp_v + tp_s <= tv_v, tv_v + tv_s <= rend_end);
        let (mut cdesc, mut ke) = (kbuf!(0x1000), [0u8; 0x200]);
        cmd::encode_sksm_compute_v25f84(&mut cdesc, &cmd::SksmComputeArgs {
            preempt_gva: 0x70_0418_0000, operand_gva: 0x70_041a_0000, usage_gva: 0x70_0419_0000,
            usage_fw_va: fw_va(0x2100_0000), cdm_base_va: 0x10_1000_0000,
            cdm_end_va: 0x10_1000_1000, sampler_heap_va: 0x10_1000_2000, sampler_count: 1,
            usc_exec_base: 0x10_0000_0000, work_state_va: fw_va(0x2200_4000), work_state_word: 1,
            free_list_slot: 33, free_list_control_va: fw_va(0x2400_0000),
            stamp_va: fw_va(0x1000_0300), aux_stamp_va: fw_va(0x1000_0308),
            status_va: [fw_va(0x2000_0000), fw_va(0x2000_4000)],
            ts_start_va: fw_va(0x2300_1000), ts_end_va: fw_va(0x2300_1008),
            context_id: 5, ..compute_args()
        });
        check_words!(rd16, &cdesc; 0x018 => 34, 0x01a => 35, 0x01c => 35, 0x01e => 36);
        check_words!(rd32, &cdesc; 0x748 => ((36 * 12) << 16) | 36,
                     0x0fba => 0x6c00_0001, 0x0fbe => 6);
        cmd::encode_sksm_kick_entry_v25f84(
            &mut ke, 32, 2, 1, 0, &[], fw_va(0x3000_0000), 0x70_0404_0000,
            fw_va(0x3100_0000), 0, 5, false,
        );
        eqs!(cdesc[0x0fc5] => 0x5f, cdesc[0x0fc6] => 4, rd64(&ke, 0x150) >> 43 => 34);
        let (mut ta_desc, mut fs_desc) = (kbuf!(0x1000), kbuf!(0x3000));
        let rpkt = uapi::drm_aurora_pkt_render {
            width_px: 1920, height_px: 1080, layers: 1, samples: 1,
            utile_width_px: 32, utile_height_px: 32, sample_size_bytes: 16, ..Default::default()
        };
        let gtp_va = target::TpcGeometry::default_for(true).gtp_va(0x10_02c0_0000, true);
        let rargs = cmd::SksmRenderArgs {
            usc_exec_base: 0x10_0000_0000, context_id: 5, ta_desc_low_va: 0x70_6008_0000,
            fs_desc_low_va: 0x70_6008_4000, ta_stamp_va: fw_va(0x4000_0300),
            ta_aux_stamp_va: fw_va(0x4000_0308), fs_stamp_va: fw_va(0x4001_0300),
            fs_aux_stamp_va: fw_va(0x4001_0308), ta_kick_ts: 1, fs_kick_ts: 1, pass_seq: 1,
            pb_va: fw_va(0x4100_0000), scene_va: fw_va(0x4103_8000),
            scene_end_va: fw_va(0x4103_9c00), pm_scratch: 0x10_0204_0000,
            pm_metric: 0x10_0202_0000, fl_ctrl_va: fw_va(0x4200_0000),
            kick_record_va: fw_va(0x4300_4000), tilemap_va: 0x10_0280_0000,
            heapmeta_va: 0x10_0280_0400, layermeta_va: 0x10_0280_0200, tpc_va: 0x10_02c0_0000,
            tpc_size: 0x20000, gtp_va, ta_usage_fw_va: fw_va(0x4400_4000),
            fs_status_fw_va: fw_va(0x4400_8000), fs_usage_fw_va: fw_va(0x4400_8000),
            timestamp_va: fw_va(0x4500_1000), sgx_2104: 0x100, sgx_210c: 0x200, num_clusters: 2,
            fragment_busy: true, ta_notify: false, work_state_word: 1, ta_ids: 1, fs_ids: 2,
            ..render_args(&rpkt)
        };
        let (ta_rce, fs_rce) = cmd::encode_sksm_render_v25g83(&mut ta_desc, &mut fs_desc, &rargs);
        eqs!(ta_rce[0] => Some((0x060, 81)), fs_rce[0] => Some((0x0a0, 87)),
             rd32(&ta_desc, 0x060 + 0x708) => ((83 * 12) << 16) | 83,
             rd32(&fs_desc, 0x0a0 + 0x708) => ((91 * 12) << 16) | 91,
             rd32(&ta_desc, 0x0892) => 0, ta_desc[0x0932] => 79, fs_desc[0x21cc] => 84);
    }

    #[test]
    fn test_review10_hardening_helpers() {
        use core::sync::atomic::AtomicU32;
        let ctr = AtomicU32::new(u32::MAX);
        eqs!(file::alloc_nonzero_id(&ctr) => u32::MAX, file::alloc_nonzero_id(&ctr) => 1,
             file::alloc_nonzero_id(&ctr) => 2, fw::rtkit_shmem_aligned_size(0) => None,
             fw::rtkit_shmem_aligned_size(1) => Some(chip::PAGE_SIZE),
             fw::rtkit_shmem_aligned_size(chip::PAGE_SIZE) => Some(chip::PAGE_SIZE),
             fw::rtkit_shmem_aligned_size(usize::MAX) => None,
             fw::rtkit_shmem_aligned_size((64 << 20) + 1) => None,
             fw::rtkit_shmem_aligned_size(64 << 20) => Some(64 << 20));
        let quota = ok!(file::FileQuota::new(ok!(chip::lookup_by_id(0x8132))));
        checks!(file::QuotaKind::VmObject.kept(), quota.pool(file::QuotaKind::VmObject) > 0);
        let claim = ok!(quota.claim(file::QuotaKind::VmObject));
        assert_eq!(quota.held(file::QuotaKind::VmObject), 1);
        drop(claim);
        assert_eq!(quota.held(file::QuotaKind::VmObject), 0);
    }

    #[test]
    fn test_g16g_zls_depth_only_admission() {
        let hsz = core::mem::size_of::<uapi::drm_aurora_pkt_hdr>();
        let rsz = core::mem::size_of::<uapi::drm_aurora_pkt_render>();
        let decode = |r: &uapi::drm_aurora_pkt_render, lim: &ring::RenderLimits| {
            let mut buf = [0u8; 512];
            let hdr = pkt_hdr(uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER as u16, hsz + rsz);
            let off = put_pod(&mut buf, 0, &hdr);
            put_pod(&mut buf, off, r);
            ring::decode_packet(buf.get(..hsz + rsz).ok_or(EFAULT)?, lim, None).map(|_| ())
        };
        /* Classic G15S, G15C, G15D and G16G advertise and admit depth-only ZLS control bit 0. */
        let zls_bit = u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_ZLS_DEPTH_ONLY);
        let prior_bits =
            u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_KICK_NO_QUERY_ACCESS)
                | u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_EXACT_COMPUTE_PRIOR)
                | u64::from(
                    uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_QUEUE_PROGRESS_TIMELINE,
                )
                | u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_COMPUTE_PLACEMENT);
        eqs!(zls_bit => 1u64 << 21, zls_bit & prior_bits => 0);
        let supported = [0x6030, 0x6031, 0x6032, 0x6034, 0x8132];
        for spec in &chip::CHIPS {
            let want = supported.contains(&spec.chip_id);
            eqs!(
                spec.supports_zls_depth_only() => want,
                ring::RenderLimits::of(spec).zls_depth_only => want,
            );
        }
        let g16g = ring::RenderLimits::of(ok!(chip::lookup_by_id(0x8132)));
        let g15s = ring::RenderLimits::of(ok!(chip::lookup_by_id(0x6030)));
        let depth_only = uapi::drm_aurora_pkt_render {
            width_px: 64, height_px: 64, layers: 1, samples: 1, sample_size_bytes: 0,
            utile_width_px: 32, utile_height_px: 32, vdm_ctrl_stream_base: 0x10_1000_0000,
            isp_scissor_base: 0x10_1000_1000, depth_base: 0x10_2000_0000, stencil_base: 0,
            zls_ctrl: 1 | (1 << 19), ..Default::default()
        };
        /* Exercise depth store, depth load and both together on each advertised layout. */
        for id in supported {
            let lim = ring::RenderLimits::of(ok!(chip::lookup_by_id(id)));
            for ctrl in [1 | (1 << 19), 1 | (1 << 15), 1 | (1 << 15) | (1 << 19)] {
                let p = uapi::drm_aurora_pkt_render { zls_ctrl: ctrl, ..depth_only };
                checks!(decode(&p, &lim).is_ok());
            }
        }
        /* G15S also refuses every depth-only precondition violation with EINVAL. */
        eqs!(
            decode(
                &uapi::drm_aurora_pkt_render { sample_size_bytes: 4, ..depth_only },
                &g15s
            ).err() => Some(EINVAL)
        );
        /* Every depth-only precondition violation is refused with EINVAL on G16G. */
        let bad: [&dyn Fn(&mut uapi::drm_aurora_pkt_render); 6] = [
            &|r| r.samples = 2, &|r| r.sample_size_bytes = 4, &|r| r.depth_base = 0,
            &|r| r.stencil_base = 0x10_3000_0000, &|r| r.zls_ctrl = 1,
            &|r| r.zls_ctrl = 1 | (1 << 19) | (1 << 20),
        ];
        for edit in bad {
            let mut pkt = depth_only;
            edit(&mut pkt);
            eqs!(decode(&pkt, &g16g).err() => Some(EINVAL));
        }
    }

    #[test]
    fn test_j700_26b123_profile_initdata_pools_and_commands() {
        let rd32 = |b: &[u8], off: usize| -> u32 {
            u32::from_le_bytes(ok!((*ok!(b.get(off..off + 4))).try_into()))
        };
        let rd64 = |b: &[u8], off: usize| -> u64 {
            u64::from_le_bytes(ok!((*ok!(b.get(off..off + 8))).try_into()))
        };

        /* 1. Firmware-version selection: 26.6.2 / < 27.2 keeps HAL200; >= 27.2 picks Common 26B123. */
        let hal200 = ok!(chip::lookup_by_id(0x8140));
        assert!(!hal200.is_m5_family() && !hal200.is_g17p_silicon() && !hal200.is_common26_graph());
        assert!(core::ptr::eq(chip::select_sksm_for_fw(hal200, [0, 0, 0]), hal200));
        assert!(core::ptr::eq(chip::select_sksm_for_fw(hal200, [26, 6, 2]), hal200));
        assert!(core::ptr::eq(chip::select_sksm_for_fw(hal200, [27, 1, 9]), hal200));
        let j700 = chip::select_sksm_for_fw(hal200, [27, 2, 0]);
        assert!(j700.is_m5_family() && j700.is_g17p_silicon() && j700.is_common26_graph());
        assert_eq!(j700.max_tile_buffer_bytes, 49152);
        assert!(j700.has_flag(chip::CHIP_F_FABRIC_BRIDGE));
        assert!(!j700.has_flag(chip::CHIP_F_M5_FW_PREP));
        let limits = ring::RenderLimits::of(j700);
        assert!(!limits.samples8);
        assert_eq!(limits.max_tile_buffer, 49152);
        let prof = abi::select_profile(j700, core::ptr::null_mut());
        assert_eq!(prof.abi_id, abi::PROFILE_HAL300_27_2.abi_id);
        assert_eq!(abi::root_version_word(j700, prof), abi::ROOT_VER_SKSM_26B123);
        assert!(sleep::supported(j700) && sleep::live_clients_supported(j700));

        /* 2. Loader OPP rows: J700 DT has 16 rows, picked at J700_LOADER_ROWS with 765 mV SRAM floor. */
        let board = ok!(j700.m5);
        assert!(
            board.loader_required
                && board.j813_forms
                && board.g17p_regs
                && board.common26_graph
        );
        let table = ok!(board.perf_states);
        let pick = ok!(board.loader_rows);
        assert_eq!(pick.len(), 11);
        let mut hz = [0u64; 16];
        let mut core = [[0u32; chip::M5_PERF_TABLES]; 16];
        let sram = [[0u32; chip::M5_PERF_TABLES]; 16];
        let cells = [1u32; 16];
        let sram_cells = [0u32; 16];
        let empty = chip::M5PerfRows::with_loader_voltages(
            board,
            table,
            chip::LoaderOpps {
                hz: &hz,
                core_uv: &core,
                sram_uv: &sram,
                cells: &cells,
                sram_cells: &sram_cells,
            },
            None,
        );
        assert_eq!(empty.loader, Err(chip::LoaderOppError::NotFilled));
        for (state, &src) in pick.iter().enumerate() {
            hz[src] = u64::from(table[state].0) * 1_000_000;
            let delta = if state > 0 { 5 } else { 0 };
            core[src][0] = (table[state].1[0] + delta) * 1000;
        }
        let rows = chip::M5PerfRows::with_loader_voltages(
            board,
            table,
            chip::LoaderOpps {
                hz: &hz,
                core_uv: &core,
                sram_uv: &sram,
                cells: &cells,
                sram_cells: &sram_cells,
            },
            None,
        );
        assert_eq!(rows.loader, Ok(10));
        assert_eq!(
            chip::m5_operand_for(1, true),
            chip::M5Operand { bank: 0x9000, tail: 0x13000, size: 0x14000 }
        );
        assert_eq!(rows.states[0].1[0], 125);
        assert_eq!(rows.states[0].2[0], 765);
        assert_eq!(rows.states[1].1[0], 610);
        assert_eq!(rows.states[1].2[0], 765);
        assert_eq!(rows.states[6].1[0], 805);
        assert_eq!(rows.states[6].2[0], 805);
        let short_rows = chip::M5PerfRows::with_loader_voltages(
            board,
            table,
            chip::LoaderOpps {
                hz: &hz[..15],
                core_uv: &core[..15],
                sram_uv: &sram[..15],
                cells: &cells[..15],
                sram_cells: &sram_cells[..15],
            },
            None,
        );
        assert!(short_rows.loader.is_err());

        /* 3. Compact render layout (54 MiB slices, Metrics mapped in kernel-lower VM) & target arena. */
        let rlay = queue::SksmRenderLayout::new_for_compact(
            cmd::PbLayout::new(true, 8 << 30),
            true,
            true,
            0,
        );
        assert_eq!(rlay.range(queue::RendObj::Metrics), (0x10_0203_0000, 0x4000));
        assert!(rlay.lower_ranges().contains(&rlay.range(queue::RendObj::Metrics)));
        assert_eq!(
            (target::target_arena_start(true, true), target::target_arena_end(true, true)),
            (0x10_6e00_0000, 0x10_8000_0000)
        );

        /* 4. J813 0x40-byte run-list pools and 24-byte G17P page-pool descriptor (word 3 preserved). */
        let play = queue::SksmPoolLayout::m5_with_blocks(board, false, 0x84_0000_0000, 8);
        assert_eq!(play.blk_bytes, 0x10_0000);
        let mut tbl: KVVec<u8> = ok!(KVVec::with_capacity(play.table_bytes, GFP_KERNEL));
        ok!(tbl.resize(play.table_bytes, 0, GFP_KERNEL));
        play.encode_tables(&mut tbl);
        let run_base = (board.dir_entries() as usize) * 8;
        let first_blk = 0x84_0000_0000u64 + play.table_bytes as u64;
        assert_eq!(rd64(&tbl, run_base), first_blk | ((0x10_0000u64 >> 12) << 52));
        assert_eq!(
            rd64(&tbl, run_base + 0x40),
            (first_blk + 0x10_0000) | ((0x10_0000u64 >> 12) << 52)
        );
        let (mut fl_ctrl, mut fl_row) = ([0u8; 0x100], [0u8; 0x40]);
        play.encode_m5_freelist(32, 0xffff_fe00_0030_0000, [0; 8], &mut fl_ctrl, &mut fl_row);
        assert_eq!(rd32(&fl_ctrl, 0x00), 3);
        assert_eq!(rd32(&fl_ctrl, 0x08), 32);
        assert_eq!(rd64(&fl_ctrl, 0x14), 0x84_0000_0000);
        assert_eq!(rd32(&fl_ctrl, 0x48), 8 * 8);
        assert_eq!(
            rd64(&fl_row, 0x00),
            (u64::from(board.dir_entries()) << 41) | (0x84_0000_0000u64 >> 7)
        );
        assert_eq!(rd64(&fl_row, 0x18), 0);

        /* 5. Common 26B123 InitData graph layout (all large buffers on heap). */
        let mut root: KVec<u8> = KVec::new();
        let mut region_a: KVec<u8> = KVec::new();
        let mut bundle: KVec<u8> = KVec::new();
        let mut priv_cluster: KVec<u8> = KVec::new();
        let mut policy: KVec<u8> = KVec::new();
        let mut qos: KVec<u8> = KVec::new();
        let mut zero_page: KVec<u8> = KVec::new();
        let mut log_buf: KVec<u8> = KVec::new();
        let mut fwctl: KVec<u8> = KVec::new();
        let mut pb_desc: KVec<u8> = KVec::new();
        let mut pp_desc: KVec<u8> = KVec::new();
        let mut comp_ring0: KVec<u8> = KVec::new();
        let mut comp_ring1: KVec<u8> = KVec::new();
        ok!(root.resize(0xc000, 0, GFP_KERNEL));
        ok!(region_a.resize(0x4000, 0, GFP_KERNEL));
        ok!(bundle.resize(0x30000, 0, GFP_KERNEL));
        ok!(priv_cluster.resize(0x180000, 0, GFP_KERNEL));
        ok!(policy.resize(0x4000, 0, GFP_KERNEL));
        ok!(qos.resize(0x4000, 0, GFP_KERNEL));
        ok!(zero_page.resize(0x4000, 0, GFP_KERNEL));
        ok!(log_buf.resize(0x4000, 0, GFP_KERNEL));
        ok!(fwctl.resize(0x4000, 0, GFP_KERNEL));
        ok!(pb_desc.resize(0x4000, 0, GFP_KERNEL));
        ok!(pp_desc.resize(0x4000, 0, GFP_KERNEL));
        ok!(comp_ring0.resize(0xa0000, 0, GFP_KERNEL));
        ok!(comp_ring1.resize(0x4000, 0, GFP_KERNEL));
        let buf = |v: &mut KVec<u8>, gpu_va: u64| initdata::FwBuf {
            cpu: v.as_mut_ptr(),
            pages_ptr: core::ptr::null(),
            nr_pages: 0,
            gpu_va,
            size: v.len(),
        };
        let mut idata = initdata::InitData {
            profile: prof,
            root: buf(&mut root, 0xffff_fc20_0010_0000),
            region_a: buf(&mut region_a, 0xffff_fc20_0011_0000),
            fwctl: buf(&mut fwctl, 0xffff_fc20_0012_0000),
            log_buf: buf(&mut log_buf, 0xffff_fc20_0013_0000),
            bundle: buf(&mut bundle, 0xffff_fc20_0014_0000),
            priv_cluster: buf(&mut priv_cluster, 0xffff_fc20_0020_0000),
            hwdata_b: initdata::FwBuf::empty(),
            policy: buf(&mut policy, 0xffff_fc20_0040_0000),
            qos: buf(&mut qos, 0xffff_fc20_0041_0000),
            zero_page: buf(&mut zero_page, 0xffff_fc20_0042_0000),
            pb_desc: buf(&mut pb_desc, 0xffff_fc20_0043_0000),
            page_pool_desc: buf(&mut pp_desc, 0xffff_fc20_0044_0000),
            comp_ring0: buf(&mut comp_ring0, 0xffff_fc20_0050_0000),
            comp_ring1: buf(&mut comp_ring1, 0xffff_fc20_0060_0000),
            lower_uma: initdata::FwBuf::empty(),
            lower_param: initdata::FwBuf::empty(),
            pri_ctrl_state: core::ptr::null_mut(),
            sec_ctrl_state: core::ptr::null_mut(),
            pri_devctl_ring: core::ptr::null_mut(),
            sec_devctl_ring: core::ptr::null_mut(),
            event_state: core::ptr::null_mut(),
            event_ring: core::ptr::null_mut(),
            sec_event_state: core::ptr::null_mut(),
            sec_event_ring: core::ptr::null_mut(),
            work_states: [core::ptr::null_mut(); 12],
            work_rings: [core::ptr::null_mut(); 12],
            ready_ctrl_word: core::ptr::null_mut(),
            pri_devctl_prod: 0,
        };
        let topo = chip::Topology::discover(j700, core::ptr::null_mut(), 0, false);
        let mut opp = chip::OppTable::load(core::ptr::null_mut(), false, 765);
        opp.count = 10;
        opp.lanes = 1;
        opp.m5_rows = Some(rows);
        for i in 0..10usize {
            opp.freq_mhz[i] = chip::J700_STATE_MHZ[i + 1];
            opp.volt_mv[i] = 650 + (i as u32) * 35;
            opp.sram_mv[i] = (740 + (i as u32) * 20).max(765);
        }
        initdata::populate_sksm_bundle(j700, &topo, None, &opp, &mut idata);
        assert_eq!(rd64(&root, 0x00), abi::ROOT_VER_SKSM_26B123);
        assert_eq!(rd64(&root, 0x18), 0xffff_fc20_0014_0000 + 0x1f540);
        assert_eq!(rd32(&root, 0x8000 + 0x28), 1);
        assert_eq!(rd64(&root, 0x8000 + 0x18), 0xffff_fc20_0014_0000 + 0x23a00);
        assert_eq!(rd32(&bundle, 0x23a00 + 0x300), 4);
        assert_eq!(rd64(&bundle, 0x2728), 1);
        assert_eq!(rd32(&bundle, 0x2730), 256);
        assert_eq!(rd32(&bundle, 0x2660), 4);
        assert_eq!(rd32(&bundle, 0x2684), 5);

        /* 6. Compute descriptor & kick entry for G17P 26B123. */
        let mut cd: KVec<u8> = KVec::new();
        ok!(cd.resize(0x1000, 0, GFP_KERNEL));
        let cargs = cmd::SksmComputeArgs {
            desc_low_va: 0x70_0404_0000,
            preempt_gva: 0x11_0400_0000,
            operand_gva: 0x11_0401_0000,
            usage_gva: 0x11_0402_0000,
            usage_fw_va: 0xffff_fc20_0080_0000,
            cdm_base_va: 0x40_0010_0000,
            cdm_end_va: 0x40_0010_0100,
            sampler_heap_va: 0,
            sampler_count: 0,
            usc_exec_base: 0x100_0000_0000,
            work_state_va: 0x80_0001_0000,
            work_state_word: 0x2a,
            free_list_slot: 32,
            free_list_control_va: 0xffff_fc20_0081_0000,
            stamp_va: 0x80_0002_0000,
            aux_stamp_va: 0x80_0002_0008,
            status_va: [0x80_0003_0000, 0x80_0003_0008],
            ts_start_va: 0x80_0004_0000,
            ts_end_va: 0x80_0004_0008,
            qid: 32,
            context_id: 6,
            context_generation: 1,
            kick_ts: 1,
            kick_count: 3,
            parent_pipelined: true,
            stamp_val: 0x100,
            num_clusters: 1,
            matrix_ops: false,
            resource_control: resources::J813_DEFAULT_RESOURCE_CONTROL,
            resource_policy: resources::G17P_DEFAULT_RESOURCE_POLICY,
            channel_index: 0,
            g17d: false,
            j813: true,
            g17p_regs: true,
            ray: rt::ComputeRay::default(),
        };
        cmd::encode_sksm_compute_m5(&mut cd, &cargs);
        assert_eq!(rd32(&cd, 0x748), 36);
        assert_eq!(rd64(&cd, 0xfb2), cargs.free_list_control_va);
        assert_eq!(rd64(&cd, 0xfb2 + 0x21), 0x0400_0000_0000_0002);
        let mut ke = [0u8; 0x200];
        cmd::encode_sksm_kick_entry_for(
            &mut ke, 32, 2, 1, 0, true, &[], 0xffff_fc20_0010_0000, 0x70_0404_0000,
            0xffff_fc20_0020_0000, 32, 6, true, false, true, true, false, false,
        );
        assert_eq!(rd64(&ke, 0x130), 1 << 6);
        assert_eq!(rd64(&ke, 0x138), 0);
        assert_eq!(rd64(&ke, 0x150) >> 43, 34);
        assert_eq!(rd64(&ke, 0x180), 1);

        /* 7. Render descriptors + TemplateSlot round-trip for G17P 26B123. */
        let mut ta: KVBox<[u8; template::TA_BYTES]> =
            ok!(KVBox::new([0u8; template::TA_BYTES], GFP_KERNEL));
        let mut fs: KVBox<[u8; template::FRAGMENT_BYTES]> =
            ok!(KVBox::new([0u8; template::FRAGMENT_BYTES], GFP_KERNEL));
        let pkt = uapi::drm_aurora_pkt_render {
            vdm_ctrl_stream_base: 0x40_0010_0000,
            isp_scissor_base: 0x40_0020_0000,
            width_px: 640,
            height_px: 480,
            layers: 1,
            samples: 1,
            utile_width_px: 32,
            utile_height_px: 32,
            sample_size_bytes: 4,
            ..Default::default()
        };
        let mut rargs = cmd::SksmRenderArgs {
            pkt: &pkt,
            usc_exec_base: 0x100_0000_0000,
            context_id: 6,
            context_generation: 1,
            pb_slot: 2,
            cluster_affinity: 0,
            fl_slot: 129,
            fl_ctrl_va: 0xffff_fc20_0081_0000,
            kick_record_va: 0xffff_fc20_0082_0000,
            pb_va: 0x10_0200_0000,
            scene_va: 0x10_0208_0000,
            scene_end_va: 0x10_0208_4000,
            pm_scratch: 0x10_0204_0000,
            pm_metric: 0x10_0202_0000,
            tilemap_va: 0x10_0210_0000,
            layermeta_va: 0x10_0211_0000,
            heapmeta_va: 0x10_0212_0000,
            tpc_va: 0x10_0220_0000,
            tpc_size: 0x10000,
            gtp_va: [0; 8],
            deflake_va: 0x10_0230_0000,
            ta_status_va: 0x80_0003_0000,
            fs_status_va: 0x80_0003_0040,
            fs_status_fw_va: 0xffff_fc20_0083_0000,
            aux_fb_va: 0x10_0240_0000,
            ta_usage_fw_va: 0xffff_fc20_0084_0000,
            fs_usage_fw_va: 0xffff_fc20_0085_0000,
            timestamp_va: 0x80_0004_0000,
            ta_qid: 1,
            fs_qid: 2,
            ta_desc_low_va: 0x70_0404_0000,
            fs_desc_low_va: 0x70_0404_4000,
            ta_stamp_va: 0x80_0002_0000,
            ta_aux_stamp_va: 0x80_0002_0008,
            fs_stamp_va: 0x80_0002_0010,
            fs_aux_stamp_va: 0x80_0002_0018,
            ordinal: 0,
            ta_kick_ts: 1,
            fs_kick_ts: 1,
            pass_seq: 1,
            stamp_val: 0x100,
            sgx_2104: 0,
            sgx_210c: 0,
            num_clusters: 1,
            fragment_busy: false,
            ta_notify: true,
            work_state_word: 0x40,
            ta_ids: 0x5_0000_0007,
            fs_ids: 0x5_0000_0006,
            stages: resources::RENDER_DEFAULT_STAGES,
            render_channel: 0,
            fs_aux_control: 3,
            g17d: false,
            j813: true,
            g17p_regs: true,
            mesh_class: resources::MESH_CLASS_NONE,
            mesh_storage: 0,
            ray: [rt::StageRay::default(); 2],
        };
        let mut tpl = ok!(template::TemplateSlot::new_for(true));
        let ((ta_rce, fs_rce), p0) = template::encode(&mut ta, &mut fs, 0, &rargs, &mut tpl);
        assert!(ta_rce[0].is_some() && fs_rce[0].is_some());
        assert_eq!(p0, template::Path::Full);
        assert_eq!(rd64(&ta[..], 0x934), rargs.fl_ctrl_va);
        assert_eq!(rd64(&fs[..], 0x21ce), rargs.fl_ctrl_va);
        rargs.ordinal = 1;
        rargs.stamp_val = 0x200;
        let ((_, _), p1) = template::encode(&mut ta, &mut fs, 0, &rargs, &mut tpl);
        assert_eq!(p1, template::Path::Verified);
        rargs.ordinal = 2;
        rargs.stamp_val = 0x300;
        let ((_, _), p2) = template::encode(&mut ta, &mut fs, 0, &rargs, &mut tpl);
        assert_eq!(p2, template::Path::Patched);
    }

    #[test]
    fn test_g17p_open_compute_pool_vacate_policy() {
        use queue::{
            g17p_open_compute_pool_vacate_due, OpenComputePoolVacateState, OpenPoolVacate,
            COMPUTE_OPEN_IDLE_NS,
        };
        let idle = OpenComputePoolVacateState {
            has_grown_pool: true,
            open: true,
            claimed: false,
            has_backlog: false,
            drained: true,
            pool_settled: true,
            killed: false,
            channel_ack_pending: false,
            traversal_running: false,
            restart_pending: false,
        };
        let t0 = 1_000_000_000u64;
        /* Pressure reclaim vacates immediately regardless of idle elapsed time. */
        eqs!(
            g17p_open_compute_pool_vacate_due(idle, t0 + 1, t0, false) => OpenPoolVacate::VacateNow,
            /* Idle timer waits until COMPUTE_OPEN_IDLE_NS (30 s) has elapsed, then vacates. */
            g17p_open_compute_pool_vacate_due(idle, t0 + 5_000_000_000, t0, true)
                => OpenPoolVacate::Wait(COMPUTE_OPEN_IDLE_NS - 5_000_000_000),
            g17p_open_compute_pool_vacate_due(idle, t0 + COMPUTE_OPEN_IDLE_NS, t0, true)
                => OpenPoolVacate::VacateNow
        );
        /* Every safety guard blocks both pressure reclaim and idle expiry. */
        let guards: [&dyn Fn(&mut OpenComputePoolVacateState); 10] = [
            &|s| s.has_grown_pool = false,
            &|s| s.open = false,
            &|s| s.claimed = true,
            &|s| s.has_backlog = true,
            &|s| s.drained = false,
            &|s| s.pool_settled = false,
            &|s| s.killed = true,
            &|s| s.channel_ack_pending = true,
            &|s| s.traversal_running = true,
            &|s| s.restart_pending = true,
        ];
        for mutate in guards {
            let mut st = idle;
            mutate(&mut st);
            eqs!(
                g17p_open_compute_pool_vacate_due(st, t0 + COMPUTE_OPEN_IDLE_NS * 2, t0, false)
                    => OpenPoolVacate::Skip,
                g17p_open_compute_pool_vacate_due(st, t0 + COMPUTE_OPEN_IDLE_NS * 2, t0, true)
                    => OpenPoolVacate::Skip
            );
        }
    }

    #[test]
    fn test_t6041_m4max_v26b123_and_4cluster_features() {
        let spec = ok!(chip::lookup_by_id(0x6041));
        eqs!(
            spec.gpu_gen => 16,
            spec.gpu_variant => 'C' as u32,
            spec.hal_gen => 200,
            spec.render_pairs() => 1,
            spec.max_tile_buffer_bytes => 49152
        );
        checks!(
            spec.is_sksm_v26b123(),
            spec.has_flag(chip::CHIP_F_T6040_CAL),
            spec.firmware_render_cross_waits(),
            spec.firmware_cross_waits()
        );
        /* 4-cluster v26b123 profile, MCC 8->6 shift, and AON table key validation. */
        let prof = ok!(v::v26b123_profile(4));
        eqs!(prof.aon_sensors.len() => 5, prof.power_overlay.len() => 4);
        let mut wins = *prof.windows;
        eqs!(wins[1].instances => 8, wins[2].va => v::V26B123_MMIO_APERTURE + 0x2c_c000);
        let mut cal = v::V26b123Calibration {
            states_a: [0, 1, 2, 3, 4, 6, 8, 10, 12, 14, 15],
            states_b: [0, 1, 2, 3, 4, 6, 7, 9, 11, 13, 15],
            relative_a: [0, 10, 18, 25, 31, 40, 50, 62, 70, 78, 100],
            relative_b: [0, 0, 22, 36, 47, 57, 68, 78, 84, 91, 100],
            sram_min_mv: 810,
            leakage: [0; 56],
            max_power_mw: 129_702,
            active_mcc_mask: Some(0x3f),
            aon_table: None,
            clusters: 4,
            core_mask: 0xf6_fdbf_6fdb,
            base_pstate: 1,
        };
        ok!(cal.apply_mcc(&mut wins, v::T6040_DEFAULT_SGX_PHYS));
        eqs!(wins[1].instances => 6, wins[2].va => v::V26B123_MMIO_APERTURE + 0x29_c000);
        ok!(cal.check_cores(&[0x3db, 0x3db, 0x3db, 0x3db]));
        cal.core_mask = 0;
        checks!(cal.check_cores(&[0x3db, 0x3db, 0x3db, 0x3db]).is_err());

        let mut aon_tbl = [0u32; 15];
        for (i, &k) in v::T6041_AON_KEYS.iter().enumerate() {
            aon_tbl[i * 3] = k;
            aon_tbl[i * 3 + 1] = 0x00c2_0001 + i as u32;
            aon_tbl[i * 3 + 2] = 0x1401;
        }
        checks!(v::v26b123_check_aon_keys(&aon_tbl));
        let rows = v::v26b123_aon_sensors_from_table(&aon_tbl);
        eqs!(rows[0].key => *b"g0TR", rows[4].key => *b"r0TR");
        aon_tbl[6] = 0;
        checks!(!v::v26b123_check_aon_keys(&aon_tbl));

        /* 4-cluster compute operand layout (0x80000) stays disjoint from Pool and next slot. */
        let clay = queue::SksmComputeLayout::new_for_clusters(false, true, 4, 32);
        let clay_next = queue::SksmComputeLayout::new_for_clusters(false, true, 4, 33);
        let (op_va, op_sz) = clay.range(queue::CompObj::Operand);
        let (pool_va, pool_sz) = clay.range(queue::CompObj::Pool);
        let (next_va, _) = clay_next.range(queue::CompObj::KickRing);
        eqs!(op_sz => 0x80000);
        checks!(op_va + op_sz <= pool_va, pool_va + pool_sz <= next_va);
        assert_disjoint_aligned(&clay.client_ranges());
        let mut cdesc = kbuf!(0x1000);
        let op = 0x70_041a_0000u64;
        cmd::encode_sksm_compute_v25f84(&mut cdesc, &cmd::SksmComputeArgs {
            operand_gva: op, num_clusters: 4, ..compute_args()
        });
        let find_reg = |buf: &[u8], reg: u32| -> Option<u64> {
            let n = usize::from(rd16(buf, 0x01e));
            for i in 0..n {
                let off = 0x040 + i * 12;
                if rd32(buf, off) == reg {
                    return Some(rd64(buf, off + 4));
                }
            }
            None
        };
        eqs!(find_reg(&cdesc, 0x0a5c9) => Some(op + 0x3c000),
             find_reg(&cdesc, 0x140a8) => Some(op + 0x7a800));

        /* 4-cluster V25G83 deflake offsets, clustered vs ta_mode_1 TA words, and 32-block TVB step. */
        eqs!(
            cmd::v25g83_deflake_offsets(4) => (0x140, 0xfc0),
            cmd::v25g83_deflake_offsets(2) => (0xa0, 0x820),
            cmd::v25g83_ta_segment_words(4, false) => (0x28_0540, 4, 0x5c),
            cmd::v25g83_ta_segment_words(4, true) => (1, 0, 0x3c),
            cmd::v25g83_ta_segment_words(2, false) => (0x20_0440, 4, 0x3c)
        );
        let pb4 = cmd::PbLayout::new_for(false, 64 << 30, true);
        let tvb4 = target::tvb::Layout::new(pb4);
        eqs!(
            pb4.normal_blocks => cmd::G17P_PB_BLOCK_SLOTS,
            pb4.grow_step => cmd::G17P_PB_GROW_FOUR_CLUSTERS,
            tvb4.firmware_step(48) => 32
        );
    }

    #[test]
    fn test_classic_query_access_ts_barrier() {
        use kernel::dma_fence::RawDmaFence;
        use queue::{compute_needs_ts_barrier, ts_barrier, TsBarrier};
        let no_qa = uapi::drm_aurora_compute_flags_DRM_AURORA_COMPUTE_NO_QUERY_ACCESS;
        checks!(
            compute_needs_ts_barrier(true, 0),
            !compute_needs_ts_barrier(true, no_qa),
            !compute_needs_ts_barrier(false, 0),
        );
        /* Exercise Classic attach_timestamps() -> host_timestamps_writer() -> ts_barrier(). */
        let slot = stamp_slot!(51);
        let (f_ts, s_ts) = ok!(slot.push(false));
        let ts = ok!(fence::TsDropNode::new(KVec::new()));
        checks!(slot.attach_timestamps(s_ts, Some(ts)).is_none());
        let (f_plain, _) = ok!(slot.push(false));
        let writer = slot.host_timestamps_writer();
        checks!(
            writer.as_ref().is_some_and(|w| w.raw() == f_ts.raw()),
            matches!(
                ts_barrier(true, core::slice::from_ref(&writer)),
                TsBarrier::Wait(x) if x.raw() == f_ts.raw()
            ),
            matches!(ts_barrier(false, core::slice::from_ref(&writer)), TsBarrier::Pass),
        );
        eqs!(slot.retire_hardirq(s_ts, 0) => 1);
        checks!(
            slot.host_timestamps_writer().is_none(),
            slot.latest_pending().as_ref().is_some_and(|f| f.raw() == f_plain.raw()),
            matches!(ts_barrier(true, &[None]), TsBarrier::Clear),
        );
        slot.abort_all(ECANCELED);
    }

    #[test]
    fn test_t8142_g17g_j813_j704() {
        let (j813, j704) = (chip::select_t8142(false), chip::select_t8142(true));
        let by_id = ok!(chip::lookup_by_id(0x8142));
        checks!(
            core::ptr::eq(by_id, j813),
            j813.is_m5_family(), j704.is_m5_family(),
            j813.is_j813_forms(), j704.is_j813_forms(),
            !j813.has_sksm_gtp_slices(), !j704.has_sksm_gtp_slices(),
            j813.firmware_cross_waits(), j813.firmware_render_cross_waits(),
            j704.firmware_cross_waits(), j704.firmware_render_cross_waits(),
            !ok!(chip::lookup_by_id(0x6050)).is_j813_forms(),
            !ok!(chip::lookup_by_id(0x8140)).is_j813_forms(),
            core::ptr::eq(ok!(j813.m5), &chip::M5_J813),
            core::ptr::eq(ok!(j704.m5), &chip::M5_J704),
        );
        eqs!(
            (j813.chip_id, j813.gpu_variant, j813.max_power_budget, j813.aon_ptd_records.len())
                => (0x8142, 'G' as u32, 24_240, 1),
            (j704.chip_id, j704.gpu_variant, j704.max_power_budget, j704.aon_ptd_records.len())
                => (0x8142, 'G' as u32, 38_110, 4),
            (j813.render_pairs(), j813.compute_channels()) => (1, 1),
            chip::m5_operand(1) => chip::M5Operand { bank: 0xf000, tail: 0x1f000, size: 0x20000 },
            abi::root_version_word(j813, &abi::PROFILE_HAL300_27_0) => abi::ROOT_VER_COMMON26_27_0,
            abi::root_version_word(j704, &abi::PROFILE_HAL300_27_2) => abi::ROOT_VER_COMMON26_27_2,
            abi::root_version_word(ok!(chip::lookup_by_id(0x6050)), &abi::PROFILE_HAL300_27_0)
                => abi::ROOT_VER_HAL300_27_0,
            abi::root_version_word(ok!(chip::lookup_by_id(0x8140)), &abi::PROFILE_HAL300_27_0)
                => abi::ROOT_VER_HAL200_26_6,
        );

        /* Pool geometry (2 MiB blocks, 0x8_0000 dir entries, 0x40 freelist stride) & 1x10 policy. */
        for b in [&chip::M5_J813, &chip::M5_J704] {
            eqs!(b.block_bytes() => 0x20_0000, b.dir_entries() => 0x8_0000);
            let geo = ok!(resources::PoolGeometry::g17s(b, 8));
            let lay = queue::SksmPoolLayout::m5_with_blocks(b, false, 0x70_0410_0000, 8);
            eqs!(lay.total => ok!(geo.backing_bytes()), lay.blocks => 8, lay.blk_bytes => 0x20_0000);
            checks!(resources::M5Policy::new(b, &[0x3ff], 10).is_ok());
        }
        let mut fl = [0u8; 0x100];
        cmd::encode_sksm_freelist_j813(
            &mut fl, 1, 0x10_0200_0000, 0x10_0210_0000, 0x10_0220_0000, 8, 0x8_0000, 0x20_0000,
            false,
        );
        check_words!(rd32, &fl;
            0x00 => 3, 0x08 => 1, 0x10 => 1, 0x1c => 0x8_0000, 0x24 => 0x1000, 0x2c => 0x1000,
            0x48 => 64, 0x54 => 0, 0x5c => 1, 0x60 => 1,
        );
        check_words!(rd64, &fl;
            0x14 => 0x10_0200_0000, 0x30 => 0x10_0210_0000, 0x4c => 0x10_0220_0000,
        );
        cmd::encode_sksm_freelist_j813(
            &mut fl, 2, 0x10_0200_0000, 0x10_0210_0000, 0x10_0220_0000, 8, 0x8_0000, 0x20_0000,
            true,
        );
        check_words!(rd32, &fl; 0x00 => 1, 0x08 => 2, 0x5c => 0, 0x60 => 2);

        /* Loader OPP validation: 13 rows on J813 (12 active), 14 rows on J704 (13 active). */
        let j813_tbl = ok!(chip::M5_J813.perf_states);
        let (mut hz13, mut core13, mut sram13) = (
            [0u64; 13], [[0u32; chip::M5_PERF_TABLES]; 13], [[0u32; chip::M5_PERF_TABLES]; 13],
        );
        for i in 0..13 {
            hz13[i] = u64::from(j813_tbl[i].0) * 1_000_000;
            core13[i][0] = j813_tbl[i].1[0] * 1000;
            sram13[i][0] = j813_tbl[i].2[0] * 1000;
        }
        core13[5][0] += 5_000;
        let cells13 = [1u32; 13];
        eqs!(
            ok!(m5_board_rows(&chip::M5_J813, 0, &hz13, &core13, &sram13, &cells13, None)).loader
                => Ok(1),
            ok!(m5_board_rows(&chip::M5_J704, 0, &hz13, &core13, &sram13, &cells13, None)).loader
                => Err(chip::LoaderOppError::Shape),
        );

        /* Common26 initdata bundle (27.0 & 27.2) on both J813 and J704. */
        let (bva, pva, ra_va, ks_va) = (
            0xffff_fc20_0020_0000u64, 0xffff_fc20_0030_0000u64,
            0xffff_fc20_0010_0000u64, 0xffff_fc20_0050_0000u64,
        );
        use core::ptr::null_mut as nul;
        let opp = chip::OppTable::load(nul(), false, 720);
        let mk = |v: &mut KVVec<u8>, gpu_va: u64| initdata::FwBuf {
            cpu: v.as_mut_ptr(), pages_ptr: core::ptr::null(), nr_pages: 0, gpu_va, size: v.len(),
        };
        let empty = initdata::FwBuf::empty;
        let va = |gpu_va| initdata::FwBuf { gpu_va, ..empty() };
        let run_bundle = |spec: &'static chip::ChipSpec, prof: &'static abi::AbiProfile| {
            let topo = chip::Topology::discover(spec, nul(), 0, false);
            let (mut root, mut reg_a, mut bundle, mut priv_c, mut policy) = (
                wire_buf(0xc000), wire_buf(0x4000), wire_buf(0x34000),
                wire_buf(0x180000), wire_buf(0x4000),
            );
            let mut data = initdata::InitData {
                profile: prof, root: mk(&mut root, 0xffff_fc20_0000_0000),
                region_a: mk(&mut reg_a, ra_va), fwctl: va(0xffff_fc20_0011_8000),
                log_buf: empty(), bundle: mk(&mut bundle, bva), priv_cluster: mk(&mut priv_c, pva),
                hwdata_b: empty(), policy: mk(&mut policy, 0xffff_fc20_0012_0000),
                qos: va(0xffff_fc20_0051_0000), zero_page: va(0xffff_fc20_0052_0000),
                pb_desc: empty(), page_pool_desc: empty(), comp_ring0: va(0xffff_fc20_0060_0000),
                comp_ring1: empty(), lower_uma: va(ks_va), lower_param: empty(),
                pri_ctrl_state: nul(), sec_ctrl_state: nul(), pri_devctl_ring: nul(),
                sec_devctl_ring: nul(), event_state: nul(), event_ring: nul(),
                sec_event_state: nul(), sec_event_ring: nul(), work_states: [nul(); 12],
                work_rings: [nul(); 12], ready_ctrl_word: nul(), pri_devctl_prod: 0,
            };
            initdata::populate_sksm_bundle(spec, &topo, None, &opp, &mut data);
            (root, bundle, priv_c, policy, reg_a)
        };
        let (r0, b0, p0, c0, a0) = run_bundle(j813, &abi::PROFILE_HAL300_27_0);
        check_words!(rd64, &r0;
            0x00 => abi::ROOT_VER_COMMON26_27_0,
            0x18 => bva + 0x1f4c0, 0xa8 => pva + 0x00f180,
            0x8018 => bva + 0x23980, 0x80a8 => pva + 0x0c3440,
            0x80b8 => pva + 0x00ea80, 0x80c0 => pva + 0x177740,
        );
        check_words!(rd32, &b0;
            0x2684 => 8, 0x26a8 => 0x18_0000, 0x2714 => 0x96, 0x2728 => 1, 0x2730 => 256,
            0x5380 + 0x64e0 => j813.aon_ptd_records[0][0],
        );
        check_words!(rd64, &b0;
            0x2734 => 0x72_0184_8000,
            0x27d4 => ks_va,
            0x5380 + 0x3d30 => pva + 0x1777c0,
            0x5380 + 0x64d8 => ra_va + 0x2000,
        );
        check_words!(rd32, &p0; 0x00ea80 + 0x6c4 => 1);
        check_words!(rd32, &c0; 0x038 => 1, 0x9b0 => 0x200, 0x9dc => 50, 0xe0c => 250);
        check_words!(rd32, &a0; 0x2000 => j813.aon_ptd_records[0][0]);

        let (r2, b2, p2, c2, a2) = run_bundle(j704, &abi::PROFILE_HAL300_27_2);
        check_words!(rd64, &r2; 0x00 => abi::ROOT_VER_COMMON26_27_2);
        check_words!(rd32, &b2;
            0x5380 + 0x2f28 => 5000, 0x5380 + 0x22b0 => 0x44a2_8000, 0x5380 + 0x22b4 => 1620,
            0x5380 + 0x64f8 => j704.aon_ptd_records[0][0],
        );
        check_words!(rd64, &b2;
            0x5380 + 0x3d30 => 0, 0x5380 + 0x3d48 => pva + 0x1777c0,
            0x5380 + 0x64d8 => 0, 0x5380 + 0x64f0 => ra_va + 0x2000,
        );
        check_words!(rd32, &p2; 0x00ea80 + 0x5b8 => 5000, 0x00ea80 + 0x6cc => 1);
        check_words!(rd32, &c2;
            0x088 => 38_110, 0x08c => 1300, 0x090 => 1300, 0x09c => 1300,
            0x9dc => 50, 0xe0c => 250,
        );
        check_words!(rd32, &a2; 0x2000 => j704.aon_ptd_records[0][0]);

        /* J813 compute descriptor + kick entry. */
        let mut cd = kbuf!(0x1000);
        let cargs = cmd::SksmComputeArgs {
            num_clusters: 1, kick_count: 3, j813: true,
            resource_control: 0x0104_054b, ..compute_args()
        };
        cmd::encode_sksm_compute_m5(&mut cd, &cargs);
        let reg_val = |d: &[u8], reg: u32| {
            (0..rd32(d, 0x748) as usize).map(|i| 0x40 + i * 12)
                .find(|&o| rd32(d, o) == reg).map(|o| rd64(d, o + 4))
        };
        let (pre, op) = (cargs.preempt_gva, cargs.operand_gva);
        for (r, v) in [
            (0x1a4d0, pre + 0x1480), (0x1a458, 0x14c0_8a60), (0x1a540, 0x0000_0001_0000_0001),
            (0x0a5c9, op + 0xf000), (0x140a8, op + 0x1f000), (0x0d4a1, 0x0104_054b),
        ] { eqs!(reg_val(&cd, r) => Some(v)); }
        check_words!(rd64, &cd;
            0x004 => 4, 0xfb2 => cargs.free_list_control_va,
            0xfcb => cargs.usage_fw_va, 0xfd3 => 0x0400_0000_0000_0002,
        );
        check_words!(rd32, &cd; 0xf70 => 3, 0xf20 => 1);
        eqs!(cd[0xfbd] => 0x55, cd[0xfbe] => 0x01, cd[0xfc5] => 0x85);
        let mut ke = [0u8; 0x200];
        cmd::encode_sksm_kick_entry_for(
            &mut ke, 32, 2, 9, 8, true, &[], 0xffff_fc20_0010_0000, 0x70_0404_0000,
            0xffff_fc20_0020_0000, 32, 6, true, false, true, false, false, false,
        );
        check_words!(rd64, &ke; 0x130 => 1u64 << 6, 0x180 => 1);

        /* J813 render descriptor (TA 0x1748/0x1740, no GTP/0x160a8, common26 +6 tail) & template. */
        let rpkt = uapi::drm_aurora_pkt_render {
            width_px: 1280, height_px: 720, layers: 1, samples: 1,
            utile_width_px: 32, utile_height_px: 32, sample_size_bytes: 16,
            vdm_ctrl_stream_base: 0x10_1000_0000, isp_scissor_base: 0x10_1000_1000,
            ..Default::default()
        };
        let (mut ta, mut fs) = (kbuf!(template::TA_BYTES), kbuf!(template::FRAGMENT_BYTES));
        let rargs = cmd::SksmRenderArgs {
            num_clusters: 1, j813: true, fs_aux_control: 3, ..render_args(&rpkt)
        };
        cmd::encode_sksm_render_m5(&mut ta, &mut fs, &rargs);
        let ta_regs = descriptor_regs(&ta, 0x60, rd32(&ta, 0x768) as usize);
        let fs_regs = descriptor_regs(&fs, 0xa0, rd32(&fs, 0x7a8) as usize);
        checks!(
            ta_regs.first() == Some(&(0x1748, 1)),
            ta_regs.iter().any(|&(r, v)| r == 0x1740 && v == 1),
            ta_regs.iter().all(|&(r, _)| r != 0x1c041 && r != 0x1c890),
            fs_regs.iter().all(|&(r, _)| r != 0x160a8),
            fs_regs.iter().all(|&(r, v)| r != 0x0a741 || v == 0),
            ta[0x92e..0x934] == [0; 6],
            fs[0x21c8..0x21ce] == [0; 6],
        );
        check_words!(rd64, &ta; 0x934 => rargs.fl_ctrl_va, 0x945 => rargs.ta_usage_fw_va);
        check_words!(rd64, &fs; 0x21ce => rargs.fl_ctrl_va, 0x21df => rargs.fs_usage_fw_va);
        let mut tpl = ok!(template::TemplateSlot::new());
        let (mut ta_t, mut fs_t) = (kbuf!(template::TA_BYTES), kbuf!(template::FRAGMENT_BYTES));
        let _ = template::encode(
            ok!(ta_t.as_mut_slice().try_into()), ok!(fs_t.as_mut_slice().try_into()), 0, &rargs,
            &mut tpl,
        );
        let rargs2 = cmd::SksmRenderArgs {
            ordinal: 1, ta_kick_ts: 0x101, fs_kick_ts: 0x101, stamp_val: 0x101, ..rargs
        };
        let (mut ta_f2, mut fs_f2) = (kbuf!(template::TA_BYTES), kbuf!(template::FRAGMENT_BYTES));
        cmd::encode_sksm_render_m5(&mut ta_f2, &mut fs_f2, &rargs2);
        let (mut ta_t2, mut fs_t2) = (kbuf!(template::TA_BYTES), kbuf!(template::FRAGMENT_BYTES));
        let (_, path) = template::encode(
            ok!(ta_t2.as_mut_slice().try_into()), ok!(fs_t2.as_mut_slice().try_into()), 1, &rargs2,
            &mut tpl,
        );
        eqs!(path => template::Path::Verified);
        checks!(ta_t2[..] == ta_f2[..], fs_t2[..] == fs_f2[..]);

        /* /chosen/asahi,os-fw-version fallback parsing + HAL300 profile mapping. */
        eqs!(
            abi::parse_os_fw_version(b"27.2") => Some([27, 2, 0]),
            abi::parse_os_fw_version(b"27.2\0trailing") => Some([27, 2, 0]),
            abi::parse_os_fw_version(b"27.0") => Some([27, 0, 0]),
            abi::parse_os_fw_version(b"27.3.1") => Some([27, 3, 1]),
            abi::parse_os_fw_version(b"26.6.2\0") => Some([26, 6, 2]),
            abi::parse_os_fw_version(b"") => None,
            abi::parse_os_fw_version(b"\0") => None,
            abi::parse_os_fw_version(b"27") => None,
            abi::parse_os_fw_version(b"27.") => None,
            abi::parse_os_fw_version(b".2") => None,
            abi::parse_os_fw_version(b"27..2") => None,
            abi::parse_os_fw_version(b"27.2.0.1") => None,
            abi::parse_os_fw_version(b"27.2a") => None,
            abi::parse_os_fw_version(b"12345.0") => None,
        );
        eqs!(
            abi::hal300_profile_for_version([27, 0, 0]).abi_id => abi::FwAbiId::V27_0,
            abi::hal300_profile_for_version([27, 1, 0]).abi_id => abi::FwAbiId::V27_0,
            abi::hal300_profile_for_version([27, 2, 0]).abi_id => abi::FwAbiId::V27_2,
            abi::hal300_profile_for_version([27, 3, 0]).abi_id => abi::FwAbiId::V27_3,
            abi::hal300_profile_for_version([28, 0, 0]).abi_id => abi::FwAbiId::V27_3,
        );

        /* T8142 defers EP_FIRMWARE/EP_DOORBELL start until after EP_CRASHLOG buffer publication. */
        checks!(
            fw::sksm_j813_defer_eps(j813),
            fw::sksm_j813_defer_eps(j704),
            !fw::sksm_j813_defer_eps(ok!(chip::lookup_by_id(0x6050))),
            !fw::sksm_j813_defer_eps(ok!(chip::lookup_by_id(0x8140))),
        );

        /* T8142/J813 renders share the M5 work ring, ring pipe 0, and omit steady config reloads. */
        checks!(
            queue::sksm_render_uses_shared_work_ring(true),
            !queue::sksm_render_uses_shared_work_ring(false),
            queue::sksm_render_cfg_identity_update(true, false),
            queue::sksm_render_cfg_identity_update(false, true),
            !queue::sksm_render_cfg_identity_update(false, false),
        );
        eqs!(
            queue::sksm_render_doorbell_dm(true, true) => 0,
            queue::sksm_render_doorbell_dm(true, false) => 2,
            queue::sksm_render_doorbell_dm(false, false) => 0,
        );
        let mut cfg_first = [0u8; 0xc0];
        cmd::encode_sksm_queue_config(
            &mut cfg_first, 0x70_0400_0000, 0xffff_fc20_0001_0000, 32, true, 0, 1, 0, 2,
            0xffff_fc20_0002_0000, 1, 0, 0xffff_fc20_0003_0000, 0, true, 1234, 0, u64::MAX,
            u32::MAX, u32::MAX, Some(0x01_0000_0000_0042), true,
        );
        let mut cfg_steady = [0u8; 0xc0];
        cmd::encode_sksm_queue_config(
            &mut cfg_steady, 0x70_0400_0000, 0xffff_fc20_0001_0000, 32, false, 0, 1, 0, 2,
            0xffff_fc20_0002_0000, 1, 0, 0xffff_fc20_0003_0000, 0, false, 1234, 0, u64::MAX,
            u32::MAX, u32::MAX, None, false,
        );
        check_words!(rd16, &cfg_first; 0x1a => 1, 0x62 => 1);
        check_words!(rd32, &cfg_first; 0x26 => 1, 0x52 => 1);
        check_words!(rd64, &cfg_first; 0x2a => 0x01_0000_0000_0042);
        check_words!(rd16, &cfg_steady; 0x1a => 0, 0x62 => 0);
        check_words!(rd32, &cfg_steady; 0x26 => 0, 0x52 => 0);
        check_words!(rd64, &cfg_steady; 0x2a => 0);
    }

    #[test]
    fn test_sksm_gating_tables_and_tally() {
        let j813 = chip::select_t8142(false);
        let j704 = chip::select_t8142(true);
        let t6050_pro = ok!(chip::select_t6050(0x0b03_1100, 0x0011_020a));
        let t6050_max = ok!(chip::select_t6050(0x0b04_1100, 0x0011_040a));
        let t6050_ultra = ok!(chip::select_t6050(0x0b06_1100, 0x0002_040a));
        let t8140 = ok!(chip::lookup_by_id(0x8140));
        let t6040 = ok!(chip::lookup_by_id(0x6040));
        let t6041 = ok!(chip::lookup_by_id(0x6041));

        /* SGX_G17_GATING_CTRL clear stage matches drm/asahi across all SKSM families. */
        eqs!(
            fw::sksm_gating_clear_stage(j813) => fw::SksmGatingClear::PostAsc,
            fw::sksm_gating_clear_stage(j704) => fw::SksmGatingClear::PostAsc,
            fw::sksm_gating_clear_stage(t6050_pro) => fw::SksmGatingClear::PostInit,
            fw::sksm_gating_clear_stage(t6050_max) => fw::SksmGatingClear::PostInit,
            fw::sksm_gating_clear_stage(t6050_ultra) => fw::SksmGatingClear::PostInit,
            fw::sksm_gating_clear_stage(t8140) => fw::SksmGatingClear::PostInit,
            fw::sksm_gating_clear_stage(t6040) => fw::SksmGatingClear::None,
            fw::sksm_gating_clear_stage(t6041) => fw::SksmGatingClear::None,
        );

        /* Region C power-assert tally offsets match drm/asahi across all SKSM families. */
        eqs!(
            fw::sksm_power_assert_tally_off_for(j813) => 0x0e75,
            fw::sksm_power_assert_tally_off_for(j704) => 0x0e75,
            fw::sksm_power_assert_tally_off_for(t6050_pro) => 0x1c99,
            fw::sksm_power_assert_tally_off_for(t6050_max) => 0x1c99,
            fw::sksm_power_assert_tally_off_for(t6050_ultra) => 0x1c99,
            fw::sksm_power_assert_tally_off_for(t8140) => 0x0e51,
            fw::sksm_power_assert_tally_off_for(t6040) => 0x0e55,
            fw::sksm_power_assert_tally_off_for(t6041) => 0x0e55,
        );

        /* Common26 status_config 16x16 tables populated on T8142 (27.0 & 27.2), zero on T6050. */
        use core::ptr::null_mut as nul;
        let opp = chip::OppTable::load(nul(), false, 720);
        let mk = |v: &mut KVVec<u8>, gpu_va: u64| initdata::FwBuf {
            cpu: v.as_mut_ptr(), pages_ptr: core::ptr::null(), nr_pages: 0, gpu_va, size: v.len(),
        };
        let empty = initdata::FwBuf::empty;
        let va = |gpu_va| initdata::FwBuf { gpu_va, ..empty() };
        let run_priv = |spec: &'static chip::ChipSpec, prof: &'static abi::AbiProfile| {
            let topo = chip::Topology::discover(spec, nul(), 0, false);
            let (mut root, mut reg_a, mut bundle, mut priv_c, mut policy) = (
                wire_buf(0xc000), wire_buf(0x4000), wire_buf(0x34000),
                wire_buf(0x180000), wire_buf(0x4000),
            );
            let mut data = initdata::InitData {
                profile: prof, root: mk(&mut root, 0xffff_fc20_0000_0000),
                region_a: mk(&mut reg_a, 0xffff_fc20_0010_0000), fwctl: va(0xffff_fc20_0011_8000),
                log_buf: empty(), bundle: mk(&mut bundle, 0xffff_fc20_0020_0000),
                priv_cluster: mk(&mut priv_c, 0xffff_fc20_0030_0000), hwdata_b: empty(),
                policy: mk(&mut policy, 0xffff_fc20_0012_0000), qos: va(0xffff_fc20_0051_0000),
                zero_page: va(0xffff_fc20_0052_0000), pb_desc: empty(), page_pool_desc: empty(),
                comp_ring0: va(0xffff_fc20_0060_0000), comp_ring1: empty(),
                lower_uma: va(0xffff_fc20_0050_0000), lower_param: empty(),
                pri_ctrl_state: nul(), sec_ctrl_state: nul(), pri_devctl_ring: nul(),
                sec_devctl_ring: nul(), event_state: nul(), event_ring: nul(),
                sec_event_state: nul(), sec_event_ring: nul(), work_states: [nul(); 12],
                work_rings: [nul(); 12], ready_ctrl_word: nul(), pri_devctl_prod: 0,
            };
            initdata::populate_sksm_bundle(spec, &topo, None, &opp, &mut data);
            priv_c
        };
        let sc_off = 0x00ea80usize;
        for (spec, prof) in [
            (j813, &abi::PROFILE_HAL300_27_0),
            (j813, &abi::PROFILE_HAL300_27_2),
            (j704, &abi::PROFILE_HAL300_27_2),
        ] {
            let p = run_priv(spec, prof);
            eqs!(rd32(&p, sc_off + 0x4e8) => 0x0001_0001);
            for row in 0..16usize {
                for col in 0..16usize {
                    let active = row != 0 && col != 0;
                    let exp16 = if active { (col * 0x1000 - 1) as u16 } else { 0 };
                    let exp8 = if active { (col * 0x10 - 1) as u8 } else { 0 };
                    eqs!(
                        rd16(&p, sc_off + 0x1e8 + 2 * (row * 16 + col)) => exp16,
                        p[sc_off + 0x3e8 + row * 16 + col] => exp8,
                    );
                }
            }
        }
        for (spec, prof) in [
            (t6050_pro, &abi::PROFILE_HAL300_27_0),
            (t6050_max, &abi::PROFILE_HAL300_27_2),
        ] {
            let p = run_priv(spec, prof);
            eqs!(rd32(&p, sc_off + 0x4e8) => 0);
            checks!(p[sc_off + 0x1e8..sc_off + 0x4e8].iter().all(|&b| b == 0));
        }
    }

    #[test]
    fn test_uat_reserved_region_oas_bounds() {
        let oas = uat::UAT_OAS_BITS;
        let lim = 1u64 << oas;
        checks!(
            /* Valid extents up to 1u64 << uat_oas (including 32/64 GiB+ RAM addresses). */
            uat::validate_reserved_region_oas(0x100_0000_0000, 0x4000, oas).is_ok(),
            uat::validate_reserved_region_oas(0x106_0000_0000, 0xbc000, oas).is_ok(),
            uat::validate_reserved_region_oas(0x110_0000_0000, 0x8000, oas).is_ok(),
            uat::validate_reserved_region_oas(lim - 0x4000, 0x4000, oas).is_ok(),
            /* Zero size, misaligned start, out-of-OAS end, overflow, and invalid OAS width. */
            uat::validate_reserved_region_oas(0x100_0000_0000, 0, oas).is_err(),
            uat::validate_reserved_region_oas(0x100_0000_1000, 0x4000, oas).is_err(),
            uat::validate_reserved_region_oas(lim - 0x4000, 0x8000, oas).is_err(),
            uat::validate_reserved_region_oas(lim, 0x4000, oas).is_err(),
            uat::validate_reserved_region_oas(u64::MAX - 0x3fff, 0x4000, oas).is_err(),
            uat::validate_reserved_region_oas(0x100_0000_0000, 0x4000, 64).is_err(),
            /* Touching/disjoint extents pass; overlapping extents fail. */
            uat::validate_reserved_extents(
                &[(0x106_0000_0000, 0x4000), (0x106_0000_4000, 0x8000), (lim - 0x4000, 0x4000)],
                oas,
            )
            .is_ok(),
            /* Identical duplicate phandle alias and full nested containment pass. */
            uat::validate_reserved_extents(
                &[(0x106_0000_0000, 0x8000), (0x106_0000_0000, 0x8000)],
                oas,
            )
            .is_ok(),
            /* Parent before child and children before parent (e.g. gfx/gfx1 in fw-data). */
            uat::validate_reserved_extents(
                &[(0x106_0000_0000, 0x8000), (0x106_0000_4000, 0x4000)],
                oas,
            )
            .is_ok(),
            uat::validate_reserved_extents(
                &[
                    (0x100_0245_8000, 0x000c_0000),
                    (0x100_0252_0000, 0x000b_4000),
                    (0x100_0245_8000, 0x0018_4000),
                ],
                oas,
            )
            .is_ok(),
            uat::validate_reserved_extents(
                &[
                    (0x100_0245_8000, 0x0018_4000),
                    (0x100_0245_8000, 0x000c_0000),
                    (0x100_0252_0000, 0x000b_4000),
                ],
                oas,
            )
            .is_ok(),
            /* Partial/straddling overlaps fail in both orders, even inside a parent. */
            uat::validate_reserved_extents(
                &[(0x106_0000_0000, 0x8000), (0x106_0000_4000, 0x8000)],
                oas,
            )
            .is_err(),
            uat::validate_reserved_extents(
                &[(0x106_0000_4000, 0x8000), (0x106_0000_0000, 0x8000)],
                oas,
            )
            .is_err(),
            uat::validate_reserved_extents(
                &[
                    (0x106_0000_0000, 0x1_0000),
                    (0x106_0000_0000, 0x8000),
                    (0x106_0000_4000, 0x8000),
                ],
                oas,
            )
            .is_err(),
            uat::validate_reserved_extents(&[(lim - 0x4000, 0x8000)], oas).is_err(),
        );
    }
}
