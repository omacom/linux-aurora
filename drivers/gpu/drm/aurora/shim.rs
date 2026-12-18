// SPDX-License-Identifier: GPL-2.0-only

//! Safe Rust wrappers around the minimal `shim.c` FFI glue.

use core::ffi::{c_char, c_int, c_uint, c_ulong, c_void};
use kernel::bindings;
use kernel::error::{from_err_ptr, to_result, Result};
use kernel::prelude::*;

macro_rules! opaque_types {
    ($($name:ident),* $(,)?) => {
        $(#[repr(C)] pub(crate) struct $name { _opaque: [u8; 0] })*
    };
}

macro_rules! unsafe_send_sync {
    ($($ty:ident),* $(,)?) => {
        $(
            // SAFETY: kernel handle synchronized by caller/C shim locking.
            unsafe impl Send for $ty {}
            // SAFETY: kernel handle synchronized by caller/C shim locking.
            unsafe impl Sync for $ty {}
        )*
    };
}

macro_rules! shim_pass {
    ($($(#[$attr:meta])* fn $rs:ident => $c:ident($($a:ident: $t:ty),* $(,)?) $(-> $r:ty)?;)*) => {
        #[allow(improper_ctypes)]
        extern "C" { $($(#[$attr])* fn $c($($a: $t),*) $(-> $r)?;)* }
        $(
            $(#[$attr])*
            #[inline]
            #[allow(clippy::too_many_arguments)]
            pub(crate) fn $rs($($a: $t),*) $(-> $r)? {
                // SAFETY: caller upholds C shim preconditions for `$c`.
                unsafe { $c($($a),*) }
            }
        )*
    };
}

macro_rules! shim_result {
    ($($(#[$attr:meta])* fn $rs:ident => $c:ident($($a:ident: $t:ty),* $(,)?) : $cty:ty;)*) => {
        #[allow(improper_ctypes)]
        extern "C" { $($(#[$attr])* fn $c($($a: $t),*) -> $cty;)* }
        $(
            $(#[$attr])*
            #[inline]
            #[allow(clippy::too_many_arguments)]
            pub(crate) fn $rs($($a: $t),*) -> Result {
                // SAFETY: caller upholds C shim preconditions for `$c`; returns negative errno.
                to_result(unsafe { $c($($a),*) })
            }
        )*
    };
}

macro_rules! shim_nonnull {
    ($($(#[$attr:meta])* fn $rs:ident => $c:ident(
        $p:ident: $pt:ty $(, $a:ident: $t:ty)* $(,)?
    );)*) => {
        #[allow(improper_ctypes)]
        extern "C" { $($(#[$attr])* fn $c($p: $pt $(, $a: $t)*);)* }
        $(
            $(#[$attr])*
            #[inline]
            pub(crate) fn $rs($p: $pt $(, $a: $t)*) {
                if !$p.is_null() {
                    // SAFETY: `$p` is non-null and owned/live per caller contract.
                    unsafe { $c($p $(, $a)*) };
                }
            }
        )*
    };
    ($($(#[$attr:meta])* fn $rs:ident => $c:ident(
        $p:ident: $pt:ty $(, $a:ident: $t:ty)* $(,)?
    ) -> bool;)*) => {
        #[allow(improper_ctypes)]
        extern "C" { $($(#[$attr])* fn $c($p: $pt $(, $a: $t)*) -> bool;)* }
        $(
            $(#[$attr])*
            #[inline]
            pub(crate) fn $rs($p: $pt $(, $a: $t)*) -> bool {
                if $p.is_null() {
                    return false;
                }
                // SAFETY: `$p` is non-null and live per caller contract.
                unsafe { $c($p $(, $a)*) }
            }
        )*
    };
}

opaque_types!(
    PmCtx, AppleMbox, ClpcCtx, FeedQosCtx, FwMemHandle,
    RtWorkerCtx, WorkCtx, DelayedWorkCtx, GemVmapCookie,
);

#[allow(improper_ctypes)]
extern "C" {
    fn aurora_shim_pm_attach(
        dev: *mut bindings::device, is_classic: bool, prepare_pmp: bool,
    ) -> *mut PmCtx;
    fn aurora_shim_pm_post_fw_ready(ctx: *mut PmCtx);
    fn aurora_shim_set_auto_pm(dev: *mut bindings::device, enable: bool) -> c_int;
    fn aurora_shim_stage_a_supported(
        dev: *mut bindings::device, flags: u32, peers: *const SleepPeer,
    ) -> bool;
    fn aurora_shim_sleep_commit_prepare(
        dev: *mut bindings::device, flags: u32, peers: *const SleepPeer, bridge: *mut u8,
        gating: *mut u8,
    ) -> *mut c_void;
    fn aurora_shim_sleep_stop_now(
        dev: *mut bindings::device, flags: u32, peers: *const SleepPeer,
    ) -> *mut c_void;
    fn aurora_shim_readq(ptr: *const u8) -> u64;
    fn aurora_shim_writeq(val: u64, ptr: *mut u8);
    fn aurora_shim_sleep_commit_finish(
        ptr: *mut c_void, saved: *mut u32, ok_out: *mut bool,
    ) -> bool;
    fn aurora_shim_classic_vertex_clustering() -> u32;
    fn aurora_shim_pm_detach(ctx: *mut PmCtx);
    fn aurora_shim_of_mem_region(
        dev: *mut bindings::device, name: *const c_char, phys_out: *mut u64, size_out: *mut u64,
        cpu_out: *mut *mut c_void, is_wb_out: *mut bool,
    ) -> c_int;
    fn aurora_shim_of_mem_region_count(dev: *mut bindings::device) -> c_int;
    fn aurora_shim_of_mem_region_at(
        dev: *mut bindings::device, idx: c_int, phys_out: *mut u64, size_out: *mut u64,
    ) -> c_int;
    fn aurora_shim_ioremap_res(
        pdev: *mut bindings::platform_device, idx: c_int, name: *const c_char, phys_out: *mut u64,
        size_out: *mut u64,
    ) -> *mut c_void;
    fn aurora_shim_iounmap(base: *mut c_void);
    fn aurora_shim_dma_alloc(
        dev: *mut bindings::device, size: usize, dma_out: *mut u64,
    ) -> *mut c_void;
    fn aurora_shim_pt_alloc(dev: *mut bindings::device, dma_out: *mut u64) -> *mut c_void;
    fn aurora_shim_dma_free(dev: *mut bindings::device, size: usize, cpu: *mut c_void, dma: u64);
    fn aurora_shim_mem_new(
        dev: *mut bindings::device, nr_pages: usize, flags: c_uint,
    ) -> *mut FwMemHandle;
    fn aurora_shim_mem_add_chunk(handle: *mut FwMemHandle, order: c_uint) -> c_int;
    #[cfg(CONFIG_KUNIT = "y")]
    fn aurora_shim_mem_chunk_gfp_bits(order: c_uint, account: bool) -> c_uint;
    fn aurora_shim_mem_finish(
        handle: *mut FwMemHandle, pages_out: *mut u64, max_pages: usize,
        cpu_out: *mut *mut c_void,
    ) -> c_int;
    fn aurora_shim_mem_write(
        handle: *mut FwMemHandle, off: usize, src: *const c_void, len: usize,
    ) -> c_int;
    fn aurora_shim_work_alloc(
        fn_cb: unsafe extern "C" fn(*mut c_void), ctx: *mut c_void,
    ) -> *mut WorkCtx;
    fn aurora_shim_work_alloc_rt(
        rt_worker: *mut RtWorkerCtx, fn_cb: unsafe extern "C" fn(*mut c_void), ctx: *mut c_void,
    ) -> *mut WorkCtx;
    fn aurora_shim_delayed_work_alloc(
        fn_cb: unsafe extern "C" fn(*mut c_void), ctx: *mut c_void,
    ) -> *mut DelayedWorkCtx;
    fn aurora_shim_gem_vmap(
        obj: *mut bindings::drm_gem_object, cookie_out: *mut *mut GemVmapCookie,
    ) -> *mut c_void;
    fn aurora_shim_gem_vunmap(obj: *mut bindings::drm_gem_object, cookie: *mut GemVmapCookie);
    fn aurora_shim_fence_leaves(
        head: *mut bindings::dma_fence, out: *mut *mut bindings::dma_fence, capacity: i32,
    ) -> i32;
    fn aurora_shim_out_alloc() -> *mut c_void;
    fn aurora_shim_out_free(prealloc: *mut c_void);
    fn aurora_shim_out_init(prealloc: *mut c_void, error: c_int) -> *mut bindings::dma_fence;
    fn aurora_shim_out_resolve(
        fence: *mut bindings::dma_fence, fences: *const *mut bindings::dma_fence, count: u32,
        error: c_int,
    );
    fn aurora_shim_out_arm(
        prealloc: *mut c_void, fences: *const *mut bindings::dma_fence, count: u32, error: c_int,
    ) -> *mut bindings::dma_fence;
    fn aurora_shim_out_keep(fence: *mut bindings::dma_fence, vm: u32, backlog: u64, seq: u64);
    fn aurora_shim_out_published(
        fence: *mut bindings::dma_fence, vm: u32,
    ) -> *mut bindings::dma_fence;
    fn aurora_shim_timeline_alloc(completed_ptr: *mut u64) -> *mut c_void;
    fn aurora_shim_timeline_detach(timeline: *mut c_void);
    fn aurora_shim_timeline_node_alloc() -> *mut c_void;
    fn aurora_shim_timeline_node_free(node: *mut c_void);
    #[cfg(CONFIG_KUNIT)]
    fn aurora_shim_timeline_arm(
        timeline: *mut c_void, node: *mut c_void, fence: *mut bindings::dma_fence, point: u64,
    );
    fn aurora_shim_timeline_arm_syncobj(
        timeline: *mut c_void, node: *mut c_void, syncobj: *mut bindings::drm_syncobj,
        fence: *mut bindings::dma_fence, point: u64,
    );
    fn aurora_shim_backlog_pool_alloc() -> *mut c_void;
    fn aurora_shim_backlog_pool_destroy(pool: *mut c_void);
    fn aurora_shim_backlog_alloc_pooled(
        pool: *mut c_void, fn_cb: unsafe extern "C" fn(*mut c_void), ctx: *mut c_void,
        util_min: u32,
    ) -> *mut c_void;
    #[cfg(CONFIG_KUNIT = "y")]
    fn aurora_shim_backlog_alloc(
        fn_cb: unsafe extern "C" fn(*mut c_void), ctx: *mut c_void, util_min: u32,
    ) -> *mut c_void;
    #[cfg(CONFIG_KUNIT = "y")]
    fn aurora_shim_backlog_selftest(
        cpus: *mut c_int, policy: *mut c_int, prio: *mut c_int, online: *mut c_int,
    ) -> c_int;
    fn aurora_shim_backlog_kick(backlog: *mut c_void);
    fn aurora_shim_backlog_arm(
        backlog: *mut c_void, slot: u32, fence: *mut bindings::dma_fence,
    ) -> bool;
    fn aurora_shim_backlog_stop(backlog: *mut c_void);
    fn aurora_shim_backlog_free(backlog: *mut c_void);
    fn aurora_shim_progress_alloc() -> *mut c_void;
    fn aurora_shim_progress_observe(progress: *mut c_void) -> u64;
    fn aurora_shim_progress_wait(
        progress: *mut c_void, observed: u64, slice_ns: u64, out: *mut *mut bindings::dma_fence,
    ) -> c_int;
    fn aurora_shim_progress_notify(progress: *mut c_void);
    fn aurora_shim_progress_free(progress: *mut c_void);
    fn aurora_shim_memcg_get() -> *mut c_void;
    fn aurora_shim_memcg_put(memcg: *mut c_void);
    fn aurora_shim_memcg_enter(memcg: *mut c_void) -> *mut c_void;
    fn aurora_shim_memcg_leave(old: *mut c_void);
    fn aurora_shim_signal_draining(fences: *mut *mut bindings::dma_fence, n: c_uint);
    fn aurora_shim_zero_wc(ptr: *mut c_void, len: usize);
    fn aurora_shim_rtkit_boot_with_log(
        rtk: *mut bindings::apple_rtkit, log_msg: u64,
        shmem_ready: *const core::sync::atomic::AtomicI32,
        crashed: *const core::sync::atomic::AtomicI32,
    ) -> c_int;
    fn aurora_shim_of_read_u32_array(
        dev: *mut bindings::device, prop: *const c_char, out: *mut u32, count: usize,
    ) -> c_int;
    fn aurora_shim_of_read_u32_array_exact(
        dev: *mut bindings::device,
        prop: *const c_char,
        out: *mut u32,
        count: usize,
    ) -> c_int;
    fn aurora_shim_of_read_u64_array_exact(
        dev: *mut bindings::device,
        prop: *const c_char,
        out: *mut u64,
        count: usize,
    ) -> c_int;
    fn aurora_shim_of_machine_is_compatible(compat: *const c_char) -> bool;
    fn aurora_shim_of_read_chosen_string(
        prop: *const c_char,
        out: *mut u8,
        max_len: usize,
    ) -> c_int;
    fn aurora_shim_of_read_opps(
        dev: *mut bindings::device, freq_mhz: *mut u32, volt_mv: *mut u32, sram_mv: *mut u32,
        volt1_mv: *mut u32, sram1_mv: *mut u32, lanes_out: *mut u32, max_count: usize,
    ) -> c_int;
    fn aurora_shim_of_read_aux_opps(
        dev: *mut bindings::device, freq_mhz: *mut u32, volt0_mv: *mut u32, volt1_mv: *mut u32,
        sram_floor_mv_out: *mut u32, lanes_out: *mut u32, max_count: usize,
    ) -> c_int;
    fn aurora_shim_of_read_opp_cells(
        dev: *mut bindings::device, table: *const c_char, hz: *mut u64, core_uv: *mut u32,
        sram_uv: *mut u32, cells: *mut u32, sram_cells: *mut u32, max_cells: usize,
        max_count: usize,
    ) -> c_int;
    fn aurora_shim_adt_read_gpu_classic(out: *mut AdtGpuClassic) -> c_int;
    fn aurora_shim_adt_read_gpu_opps(
        freq_mhz: *mut u32, aux_freq_mhz: *mut u32, volt_mv: *mut u32, sram_mv: *mut u32,
        max_count: usize,
    ) -> c_int;
    fn aurora_shim_clpc_get(dev: *mut bindings::device, out: *mut *mut ClpcCtx) -> c_int;
    fn aurora_shim_clpc_has_gpu(ctx: *const ClpcCtx) -> bool;
    fn aurora_shim_clpc_power_cap(ctx: *mut ClpcCtx) -> u32;
    fn aurora_shim_zone_temp(name: *const c_char, temp: *mut c_int) -> c_int;
    fn aurora_shim_zone_passive(name: *const c_char, temp: *mut c_int) -> c_int;
    fn aurora_shim_fans_request(
        dev: *mut bindings::device, permille: c_uint, min_step_rpm: c_uint,
    ) -> c_int;
    fn aurora_shim_clpc_put(ctx: *mut ClpcCtx);
    fn aurora_shim_rtkit_set_rx_util_min(
        rtk: *mut bindings::apple_rtkit, util_min: c_int,
    ) -> c_int;
    fn aurora_shim_cpu_capacity_bounds(max_non_top_out: *mut u32, top_out: *mut u32);
    fn aurora_shim_module_try_get() -> bool;
    fn aurora_shim_userptr_pin(
        dev: *mut bindings::device, userptr: u64, size: u64, readonly: bool,
        pages_out: *mut *mut *mut bindings::page, nr_pages_out: *mut c_ulong,
        sgt_out: *mut *mut bindings::sg_table, mm_out: *mut *mut bindings::mm_struct,
    ) -> c_int;
    fn aurora_shim_userptr_unpin(
        dev: *mut bindings::device, pages: *mut *mut bindings::page, nr_pages: c_ulong,
        sgt: *mut bindings::sg_table, readonly: bool, mm: *mut bindings::mm_struct,
    );
    fn aurora_shim_sg_cursor_init(
        c: *mut SgCursor, sgt: *mut bindings::sg_table, start: usize, count: usize,
    ) -> c_int;
    fn aurora_shim_sg_cursor_fill(c: *mut SgCursor, out: *mut u64, n: usize);
    #[cfg(CONFIG_KUNIT = "y")]
    fn aurora_shim_sg_cursor_selftest() -> c_int;
    fn aurora_shim_warn_render_target(
        dev: *mut bindings::device, err: c_int, width: u32, height: u32, layers: u32,
        samples: u32, utile_w: u32, utile_h: u32, tilemap: u64, record: u64, tpc: u64, need: u64,
        avail: u64,
    );
    fn aurora_trace_irq(phase: u8, is_sec: u8, ep: u8, msg: u64);
    fn aurora_trace_publish(
        engine: u8, qid: u32, stamp: u64, fence: *mut bindings::dma_fence, barriers: u8,
    );
    fn aurora_trace_keep(
        uq: u32, qid: u32, engine: u8, index: u32, reason: u8, fence: *mut bindings::dma_fence,
        depth: u32,
    );
    fn aurora_trace_complete(
        qid: u32, stamp: u64, hw_stamp: u64, gpu_start: u64, gpu_end: u64,
        fence: *mut bindings::dma_fence,
    );
}

shim_pass!(
    fn clean_range => aurora_shim_clean_range(addr: *const u8, len: usize);
    fn clean_range_nodsb => aurora_shim_clean_range_nodsb(addr: *const u8, len: usize);
    fn flush_inval_range => aurora_shim_flush_inval_range(addr: *const u8, len: usize);
    fn memremap => aurora_shim_memremap(phys: u64, size: usize, is_wb: bool) -> *mut u8;
    fn cond_resched_or_fatal => aurora_shim_cond_resched_or_fatal() -> bool;
    #[cfg(CONFIG_KUNIT = "y")] fn mem_live => aurora_shim_mem_live() -> core::ffi::c_long;
    fn rt_worker_alloc => aurora_shim_rt_worker_alloc() -> *mut RtWorkerCtx;
    fn work_flush => aurora_shim_work_flush(work_ctx: *mut WorkCtx);
    fn work_enable => aurora_shim_work_enable(work_ctx: *mut WorkCtx);
    fn dsb_sy => aurora_shim_dsb_sy();
    fn dsb_ld => aurora_shim_dsb_ld();
    fn fence_is_signaled => aurora_shim_fence_is_signaled(
        fence: *mut bindings::dma_fence,
    ) -> bool;
    #[cfg(CONFIG_KUNIT = "y")] fn memcg_active => aurora_shim_memcg_active() -> *mut c_void;
    fn tlbi_vmalle1os => aurora_shim_tlbi_vmalle1os();
    fn tlbi_aside1os => aurora_shim_tlbi_aside1os(asid: u32);
    fn tlbi_rvae1os_range => aurora_shim_tlbi_rvae1os_range(asid: u32, va: u64, size: u64);
    fn tlbi_pages => aurora_shim_tlbi_pages(asid: u32, va: u64, size: u64);
    fn mbox_get => aurora_shim_mbox_get(dev: *mut bindings::device, idx: i32) -> *mut AppleMbox;
    fn mbox_stop_cpu => aurora_shim_mbox_stop_cpu(mbox: *mut AppleMbox) -> bool;
    fn sys_ram_bytes => aurora_shim_sys_ram_bytes() -> u64;
    fn timer_freq => aurora_shim_timer_freq() -> u64;
    fn timer_counter => aurora_shim_timer_counter() -> u64;
    fn feed_qos_alloc => aurora_shim_feed_qos_alloc(floor_pct: u32) -> *mut FeedQosCtx;
    fn feed_qos_apply => aurora_shim_feed_qos_apply(ctx: *mut FeedQosCtx, enabled: bool) -> bool;
    fn feed_qos_begin_stop => aurora_shim_feed_qos_begin_stop(ctx: *mut FeedQosCtx);
    fn feed_qos_destroy => aurora_shim_feed_qos_destroy(ctx: *mut FeedQosCtx);
    fn gem_set_ro_mmap => aurora_shim_gem_set_ro_mmap(obj: *mut bindings::drm_gem_object);
    fn vma_revoke => aurora_shim_vma_revoke(
        obj: *mut bindings::drm_gem_object, file: *mut bindings::drm_file,
    );
    fn trace_kick => aurora_trace_kick(phase: u8, qid: u32, count: u32, result: i32);
    fn trace_doorbell => aurora_trace_doorbell(phase: u8, dm: u32, prio: u8, result: i32);
    fn trace_vm_bind_enabled => aurora_trace_vm_bind_enabled() -> bool;
    fn trace_vm_bind => aurora_trace_vm_bind(
        phase: u8, ops: u32, pages: u64, value: u64, result: i32,
    );
    fn trace_complete_enabled => aurora_trace_complete_enabled() -> bool;
    fn sleep_pd_suspend_noirq_hold => aurora_shim_sleep_pd_suspend_noirq_hold(
        dev: *mut bindings::device, hold_firmware: bool,
    ) -> i32;
    fn sleep_pd_resume_noirq_release => aurora_shim_sleep_pd_resume_noirq_release(
        dev: *mut bindings::device,
    ) -> i32;
    fn pm_suspend_via_firmware => aurora_shim_pm_suspend_via_firmware() -> bool;
    fn pm_resume_via_firmware => aurora_shim_pm_resume_via_firmware() -> bool;
    fn pm_dark_wake => aurora_shim_pm_dark_wake() -> bool;
    fn sleep_resume_count => aurora_shim_sleep_resume_count() -> u64;
    fn clpc_quiesce => aurora_shim_clpc_quiesce(ctx: *mut ClpcCtx);
    fn clpc_set_busy => aurora_shim_clpc_set_busy(ctx: *mut ClpcCtx, permille: u32);
    fn clpc_clear_busy => aurora_shim_clpc_clear_busy(ctx: *mut ClpcCtx);
    fn stage_a_sysfs_unregister => aurora_shim_stage_a_sysfs_unregister(
        dev: *mut bindings::device,
    );
);
shim_result!(
    fn mbox_start_cpu => aurora_shim_mbox_start_cpu(mbox: *mut AppleMbox): c_int;
    fn vma_allow => aurora_shim_vma_allow(
        obj: *mut bindings::drm_gem_object, file: *mut bindings::drm_file,
    ): c_int;
    fn sleep_pd_init => aurora_shim_sleep_pd_init(dev: *mut bindings::device): i32;
    fn g16_tvm_enable => aurora_shim_g16_tvm_enable(dev: *mut bindings::device): i32;
    fn g16_hold_for_snapshot => aurora_shim_g16_hold_for_snapshot(
        dev: *mut bindings::device,
    ): i32;
    fn sleep_power_lower => aurora_shim_sleep_power_lower(
        dev: *mut bindings::device, flags: u32,
    ): i32;
    fn sleep_power_raise => aurora_shim_sleep_power_raise(
        dev: *mut bindings::device, saved: u32, flags: u32,
    ): i32;
    fn sleep_power_auto_on => aurora_shim_sleep_power_auto_on(
        dev: *mut bindings::device, saved: u32,
    ): i32;
    fn rtkit_sleep_return => aurora_shim_rtkit_sleep_return(
        rtk: *mut bindings::apple_rtkit, cpu: *mut u8,
    ): i32;
    fn rtkit_prepare_restart => aurora_shim_rtkit_prepare_restart(
        rtk: *mut bindings::apple_rtkit, cpu: *mut u8,
    ): i32;
    fn sleep_pmp_restore => aurora_shim_sleep_pmp_restore(
        dev: *mut bindings::device, required: bool,
    ): i32;
    fn stage_a_sysfs_register => aurora_shim_stage_a_sysfs_register(
        dev: *mut bindings::device, ctx: *mut c_void, show: StageAShowFn, store: StageAStoreFn,
    ): i32;
);
shim_nonnull!(
    fn mem_unmap => aurora_shim_mem_unmap(cpu: *mut u8, is_wb: bool);
    fn clpc_set_effort => aurora_shim_clpc_set_effort(ctx: *mut ClpcCtx, effort_ptr: *mut u8);
    fn fw_free => aurora_shim_fw_free(handle: *mut FwMemHandle);
    fn rt_worker_destroy => aurora_shim_rt_worker_destroy(rt_worker: *mut RtWorkerCtx);
    fn work_disable => aurora_shim_work_disable(work_ctx: *mut WorkCtx);
    fn work_destroy => aurora_shim_work_destroy(work_ctx: *mut WorkCtx);
    fn delayed_work_cancel => aurora_shim_delayed_work_cancel(dwork_ctx: *mut DelayedWorkCtx);
    fn delayed_work_destroy => aurora_shim_delayed_work_destroy(dwork_ctx: *mut DelayedWorkCtx);
    fn clpc_poke => aurora_shim_clpc_poke(ctx: *mut ClpcCtx);
    fn clpc_set_power_mw => aurora_shim_clpc_set_power_mw(ctx: *mut ClpcCtx, power_mw: u32);
);
shim_nonnull!(
    fn work_queue => aurora_shim_work_queue(work_ctx: *mut WorkCtx) -> bool;
    fn delayed_work_arm => aurora_shim_delayed_work_arm(
        dwork_ctx: *mut DelayedWorkCtx, delay_ms: u32,
    ) -> bool;
    fn delayed_work_mod => aurora_shim_delayed_work_mod(
        dwork_ctx: *mut DelayedWorkCtx, delay_ms: u32,
    ) -> bool;
);
unsafe_send_sync!(
    PmGuard, ReservedRegion, IoRegion, PinnedPages, ProgressTimeline,
    Backlog, Progress, MemCgroup, ClpcGuard, UserptrPin,
);

pub(crate) struct PmGuard(*mut PmCtx);

impl PmGuard {
    pub(crate) fn attach(
        dev: *mut bindings::device,
        is_classic: bool,
        prepare_pmp: bool,
    ) -> Result<Self> {
        // SAFETY: `dev` is a valid platform device pointer during probe.
        let p = from_err_ptr(unsafe { aurora_shim_pm_attach(dev, is_classic, prepare_pmp) })?;
        Ok(Self(p))
    }

    pub(crate) fn post_fw_ready(&self) {
        if !self.0.is_null() {
            // SAFETY: `self.0` is live until `Drop`.
            unsafe { aurora_shim_pm_post_fw_ready(self.0) };
        }
    }
}

impl Drop for PmGuard {
    fn drop(&mut self) {
        if !self.0.is_null() {
            // SAFETY: `self.0` was returned by `aurora_shim_pm_attach`.
            unsafe { aurora_shim_pm_detach(self.0) };
        }
    }
}

pub(crate) struct ReservedRegion {
    pub(crate) phys: u64,
    pub(crate) size: u64,
    pub(crate) cpu: *mut u8,
    pub(crate) is_wb: bool,
}

impl ReservedRegion {
    pub(crate) fn count(dev: *mut bindings::device) -> usize {
        // SAFETY: `dev` is a valid platform device pointer (or null, handled in C).
        let n = unsafe { aurora_shim_of_mem_region_count(dev) };
        if n > 0 { n as usize } else { 0 }
    }

    pub(crate) fn bounds_at(dev: *mut bindings::device, idx: usize) -> Result<Option<(u64, u64)>> {
        let idx = c_int::try_from(idx).map_err(|_| EINVAL)?;
        let mut phys = 0u64;
        let mut size = 0u64;
        // SAFETY: `dev` is a valid device pointer; output pointers are valid stack locals.
        let ret = unsafe { aurora_shim_of_mem_region_at(dev, idx, &mut phys, &mut size) };
        if ret == -(bindings::ENODEV as c_int) {
            return Ok(None);
        }
        to_result(ret)?;
        Ok(Some((phys, size)))
    }

    pub(crate) fn map(dev: *mut bindings::device, name: &CStr) -> Option<Self> {
        let mut phys = 0u64;
        let mut size = 0u64;
        let mut cpu = core::ptr::null_mut();
        let mut is_wb = false;
        // SAFETY: `dev` and `name` are valid; output pointers are valid stack locals.
        let ret = unsafe {
            aurora_shim_of_mem_region(
                dev,
                name.as_char_ptr(),
                &mut phys,
                &mut size,
                &mut cpu,
                &mut is_wb,
            )
        };
        if ret == 0 && !cpu.is_null() {
            Some(Self {
                phys,
                size,
                cpu: cpu.cast::<u8>(),
                is_wb,
            })
        } else {
            None
        }
    }
}

impl Drop for ReservedRegion {
    fn drop(&mut self) {
        mem_unmap(self.cpu, self.is_wb);
    }
}

pub(crate) struct IoRegion {
    pub(crate) base: *mut u8,
    pub(crate) phys: u64,
    pub(crate) size: u64,
}

impl IoRegion {
    pub(crate) const NONE: Self = Self {
        base: core::ptr::null_mut(),
        phys: 0,
        size: 0,
    };

    pub(crate) fn ioremap(
        pdev: *mut bindings::platform_device,
        idx: i32,
        name: Option<&CStr>,
    ) -> Option<Self> {
        let mut phys = 0u64;
        let mut size = 0u64;
        let cname = name.map_or(core::ptr::null(), |s| s.as_char_ptr());
        // SAFETY: `pdev` is a valid platform_device pointer.
        let base = unsafe { aurora_shim_ioremap_res(pdev, idx, cname, &mut phys, &mut size) };
        if base.is_null() {
            None
        } else {
            Some(Self {
                base: base.cast::<u8>(),
                phys,
                size,
            })
        }
    }

    #[inline]
    pub(crate) fn read32(&self, off: usize) -> u32 {
        // SAFETY: callers check `off + 4 <= self.size`.
        unsafe { core::ptr::read_volatile(self.base.add(off).cast::<u32>()) }
    }

    #[inline]
    pub(crate) fn write32(&self, off: usize, val: u32) {
        // SAFETY: callers check `off + 4 <= self.size`.
        unsafe { core::ptr::write_volatile(self.base.add(off).cast::<u32>(), val) }
    }
}

impl Drop for IoRegion {
    fn drop(&mut self) {
        if !self.base.is_null() {
            // SAFETY: `self.base` came from `aurora_shim_ioremap_res`.
            unsafe { aurora_shim_iounmap(self.base.cast::<c_void>()) };
        }
    }
}

#[inline]
pub(crate) fn dma_alloc(dev: *mut bindings::device, size: usize) -> Option<(*mut u8, u64)> {
    let mut dma = 0u64;
    // SAFETY: `dev` is either valid or null (for KUnit fallback).
    let p = unsafe { aurora_shim_dma_alloc(dev, size, &mut dma) };
    if p.is_null() {
        None
    } else {
        Some((p.cast::<u8>(), dma))
    }
}

#[inline]
pub(crate) fn pt_alloc(dev: *mut bindings::device) -> Option<(*mut u8, u64)> {
    let mut dma = 0u64;
    // SAFETY: `dev` is either valid or null (for KUnit fallback).
    let p = unsafe { aurora_shim_pt_alloc(dev, &mut dma) };
    if p.is_null() {
        None
    } else {
        Some((p.cast::<u8>(), dma))
    }
}

#[inline]
pub(crate) fn cond_resched() {
    let _ = cond_resched_or_fatal();
}

#[inline]
pub(crate) fn dma_free(dev: *mut bindings::device, size: usize, cpu: *mut u8, dma: u64) {
    if !cpu.is_null() {
        // SAFETY: pointer was allocated by `dma_alloc` with matching `dev`/`size`/`dma`.
        unsafe { aurora_shim_dma_free(dev, size, cpu.cast::<c_void>(), dma) };
    }
}

#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub(crate) enum MemMap {
    None,
    WriteBack,
    WriteCombined,
}

#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub(crate) struct MemOpts {
    pub(crate) map: MemMap,
    pub(crate) max_order: u32,
    pub(crate) account: bool,
}

const MEM_WC: c_uint = 1 << 0;
const MEM_VMAP: c_uint = 1 << 1;
const MEM_ACCOUNT: c_uint = 1 << 2;

pub(crate) const fn chunk_order(left: usize, cap: u32) -> u32 {
    let mut order = cap;
    while order > 0 && (1usize << order) > left {
        order -= 1;
    }
    order
}

pub(crate) fn fill_chunks(
    pages: usize,
    max_order: u32,
    mut chunk: impl FnMut(u32) -> Result,
) -> Result<usize> {
    let mut cap = max_order;
    let mut left = pages;
    let mut chunks = 0usize;
    while left > 0 {
        let order = chunk_order(left, cap);
        match chunk(order) {
            Ok(()) => {
                left -= 1usize << order;
                chunks += 1;
            }
            Err(e) if e == ENOMEM && order > 0 => cap = order - 1,
            Err(e) => return Err(e),
        }
    }
    Ok(chunks)
}

pub(crate) fn mem_alloc(
    dev: *mut bindings::device,
    size: usize,
    opts: MemOpts,
) -> Option<(*mut u8, KVec<u64>, *mut FwMemHandle)> {
    let nr_pages = size.div_ceil(crate::chip::PAGE_SIZE);
    if nr_pages == 0 {
        return None;
    }
    let mut pages = KVec::with_capacity(nr_pages, GFP_KERNEL).ok()?;
    for _ in 0..nr_pages {
        pages.push(0, GFP_KERNEL).ok()?;
    }
    let flags = match opts.map {
        MemMap::None => 0,
        MemMap::WriteBack => MEM_VMAP,
        MemMap::WriteCombined => MEM_VMAP | MEM_WC,
    } | if opts.account { MEM_ACCOUNT } else { 0 };
    // SAFETY: a new object of `nr_pages` pages, freed below on failure.
    let handle = unsafe { aurora_shim_mem_new(dev, nr_pages, flags) };
    if handle.is_null() {
        return None;
    }
    let filled = fill_chunks(nr_pages, opts.max_order, |order| {
        // SAFETY: `handle` is the live object above; it checks the chunk fits.
        to_result(unsafe { aurora_shim_mem_add_chunk(handle, order) })
    });
    let mut cpu = core::ptr::null_mut();
    let finished = filled.and_then(|_| {
        // SAFETY: `pages` holds `nr_pages` entries and `cpu` is a valid stack out-pointer.
        to_result(unsafe { aurora_shim_mem_finish(handle, pages.as_mut_ptr(), nr_pages, &mut cpu) })
    });
    if finished.is_err() {
        fw_free(handle);
        return None;
    }
    Some((cpu.cast::<u8>(), pages, handle))
}

pub(crate) fn fw_alloc(
    dev: *mut bindings::device,
    size: usize,
) -> Option<(*mut u8, KVec<u64>, *mut FwMemHandle)> {
    let opts = MemOpts {
        map: MemMap::WriteBack,
        max_order: 0,
        account: false,
    };
    mem_alloc(dev, size, opts)
}

pub(crate) fn fw_alloc_wc(
    dev: *mut bindings::device,
    size: usize,
) -> Option<(*mut u8, KVec<u64>, *mut FwMemHandle)> {
    let opts = MemOpts {
        map: MemMap::WriteCombined,
        max_order: 0,
        account: false,
    };
    mem_alloc(dev, size, opts)
}

pub(crate) const MEM_CHUNK_MAX_ORDER: u32 = 6;

pub(crate) struct PinnedPages {
    handle: *mut FwMemHandle,
    pages: KVec<u64>,
    cpu: *mut u8,
}

impl PinnedPages {
    pub(crate) fn new(dev: *mut bindings::device, size: usize) -> Result<Self> {
        Self::alloc(dev, size, MemMap::None)
    }

    pub(crate) fn new_mapped(dev: *mut bindings::device, size: usize) -> Result<Self> {
        Self::alloc(dev, size, MemMap::WriteCombined)
    }

    fn alloc(dev: *mut bindings::device, size: usize, map: MemMap) -> Result<Self> {
        let opts = MemOpts {
            map,
            max_order: MEM_CHUNK_MAX_ORDER,
            account: true,
        };
        let (cpu, pages, handle) = mem_alloc(dev, size, opts).ok_or(ENOMEM)?;
        Ok(Self { handle, pages, cpu })
    }

    pub(crate) fn cpu(&self) -> Option<*mut u8> {
        (!self.cpu.is_null()).then_some(self.cpu)
    }

    pub(crate) fn size(&self) -> usize {
        self.pages.len() * crate::chip::PAGE_SIZE
    }

    pub(crate) fn pages(&self) -> &[u64] {
        &self.pages
    }

    pub(crate) fn range(&self, off: usize, len: usize) -> Result<&[u64]> {
        let pg = crate::chip::PAGE_SIZE;
        if off % pg != 0 || len % pg != 0 {
            return Err(EINVAL);
        }
        let end = off.checked_add(len).ok_or(EINVAL)? / pg;
        self.pages.get(off / pg..end).ok_or(EINVAL)
    }

    pub(crate) fn write(&self, off: usize, src: &[u8]) -> Result {
        // SAFETY: a live complete object; the C side checks the range.
        to_result(unsafe {
            aurora_shim_mem_write(self.handle, off, src.as_ptr().cast(), src.len())
        })
    }

    pub(crate) fn zero(&self, off: usize, len: usize) -> Result {
        // SAFETY: as in `write`; a null source writes zeroes.
        to_result(unsafe { aurora_shim_mem_write(self.handle, off, core::ptr::null(), len) })
    }
}

impl Drop for PinnedPages {
    fn drop(&mut self) {
        fw_free(self.handle);
    }
}

#[cfg(CONFIG_KUNIT = "y")]
pub(crate) fn mem_chunk_gfp(order: u32, account: bool) -> [bool; 5] {
    // SAFETY: a pure function of its arguments.
    let bits = unsafe { aurora_shim_mem_chunk_gfp_bits(order, account) };
    [0, 1, 2, 3, 4].map(|i| bits & (1 << i) != 0)
}

#[inline]
pub(crate) fn work_alloc(
    fn_cb: unsafe extern "C" fn(*mut c_void),
    ctx: *mut c_void,
) -> *mut WorkCtx {
    // SAFETY: caller ensures `ctx` remains valid until `work_destroy` completes.
    unsafe { aurora_shim_work_alloc(fn_cb, ctx) }
}

#[inline]
pub(crate) fn work_alloc_rt(
    rt_worker: *mut RtWorkerCtx,
    fn_cb: unsafe extern "C" fn(*mut c_void),
    ctx: *mut c_void,
) -> *mut WorkCtx {
    // SAFETY: `rt_worker` and `ctx` remain valid until `work_destroy` completes.
    unsafe { aurora_shim_work_alloc_rt(rt_worker, fn_cb, ctx) }
}

#[inline]
pub(crate) fn delayed_work_alloc(
    fn_cb: unsafe extern "C" fn(*mut c_void),
    ctx: *mut c_void,
) -> *mut DelayedWorkCtx {
    // SAFETY: caller ensures `ctx` remains valid until `delayed_work_destroy` completes.
    unsafe { aurora_shim_delayed_work_alloc(fn_cb, ctx) }
}

#[inline]
pub(crate) fn gem_vmap(
    obj: *mut bindings::drm_gem_object,
) -> Option<(*mut u8, *mut GemVmapCookie)> {
    let mut cookie: *mut GemVmapCookie = core::ptr::null_mut();
    // SAFETY: caller passes a live referenced shmem GEM object.
    let cpu = unsafe { aurora_shim_gem_vmap(obj, &mut cookie) };
    if cpu.is_null() || cookie.is_null() {
        None
    } else {
        Some((cpu.cast::<u8>(), cookie))
    }
}

#[inline]
pub(crate) fn gem_vunmap(obj: *mut bindings::drm_gem_object, cookie: *mut GemVmapCookie) {
    if !cookie.is_null() {
        // SAFETY: `cookie` was returned by `gem_vmap` for `obj`.
        unsafe { aurora_shim_gem_vunmap(obj, cookie) };
    }
}

pub(crate) fn fence_leaves(
    head: &kernel::dma_fence::Fence,
    out: &mut [Option<kernel::dma_fence::Fence>],
) -> Option<usize> {
    let mut raw = [core::ptr::null_mut::<bindings::dma_fence>(); 8];
    let cap = out.len().min(raw.len());
    // SAFETY: `head` holds a reference; the helper writes at most `cap` entries of `raw`.
    let n = unsafe {
        aurora_shim_fence_leaves(
            kernel::dma_fence::RawDmaFence::raw(head),
            raw.as_mut_ptr(),
            cap as i32,
        )
    };
    let n = usize::try_from(n).ok()?;
    for (slot, &f) in out.iter_mut().zip(raw[..n].iter()) {
        // SAFETY: the helper took a reference on each fence it returned; it moves into `slot`.
        *slot = Some(unsafe { kernel::dma_fence::Fence::from_raw(f) });
    }
    Some(n)
}

#[inline]
pub(crate) fn fence_wait(fence: *mut bindings::dma_fence, slice_ms: u32) -> Result {
    if fence_is_signaled(fence) {
        return Ok(());
    }
    // SAFETY: the caller holds a reference to `fence`.
    let ret = unsafe {
        bindings::dma_fence_wait_timeout(
            fence,
            true,
            bindings::__msecs_to_jiffies(slice_ms) as isize,
        )
    };
    match ret {
        r if r < 0 => Err(Error::from_errno(r as i32)),
        0 => Err(EAGAIN),
        _ => Ok(()),
    }
}

pub(crate) fn fence_stub() -> kernel::dma_fence::Fence {
    // SAFETY: `dma_fence_get_stub` returns a new reference to a static, always-valid fence.
    unsafe { kernel::dma_fence::Fence::from_raw(bindings::dma_fence_get_stub()) }
}

pub(crate) fn signal_draining(fences: &mut [Option<kernel::dma_fence::Fence>]) {
    let mut raw = [core::ptr::null_mut::<bindings::dma_fence>(); 64];
    for chunk in fences.chunks_mut(raw.len()) {
        let mut n = 0usize;
        for f in chunk.iter().flatten() {
            raw[n] = kernel::dma_fence::RawDmaFence::raw(f);
            n += 1;
        }
        // SAFETY: each of the `n` pointers is a fence `chunk` holds a reference to.
        unsafe { aurora_shim_signal_draining(raw.as_mut_ptr(), n as c_uint) };
        for f in chunk.iter_mut() {
            drop(f.take());
        }
    }
}

pub(crate) struct OutFence(core::ptr::NonNull<c_void>);

// SAFETY: an unarmed output fence is plain kmalloc memory owned by this handle.
unsafe impl Send for OutFence {}

impl OutFence {
    pub(crate) fn new() -> Option<Self> {
        // SAFETY: no preconditions; returns an owned allocation or null.
        core::ptr::NonNull::new(unsafe { aurora_shim_out_alloc() }).map(Self)
    }

    pub(crate) fn into_raw(self) -> *mut c_void {
        let p = self.0.as_ptr();
        core::mem::forget(self);
        p
    }

    /// # Safety
    /// `p` came from `into_raw` and is not owned by anything else.
    pub(crate) unsafe fn from_raw(p: *mut c_void) -> Option<Self> {
        core::ptr::NonNull::new(p).map(Self)
    }

    pub(crate) fn arm(
        self,
        fences: &[*mut bindings::dma_fence],
        error: Option<Error>,
    ) -> kernel::dma_fence::Fence {
        let p = self.into_raw();
        let error = error.map_or(0, |e| e.to_errno());
        // SAFETY: `p` is an unarmed output fence from `aurora_shim_out_alloc`, which the armed
        unsafe {
            kernel::dma_fence::Fence::from_raw(aurora_shim_out_arm(
                p,
                fences.as_ptr(),
                fences.len() as u32,
                error,
            ))
        }
    }
}

impl OutFence {
    pub(crate) fn defer(self) -> kernel::dma_fence::Fence {
        let p = self.into_raw();
        // SAFETY: `p` is an unarmed output fence from `aurora_shim_out_alloc`, which the fence
        unsafe { kernel::dma_fence::Fence::from_raw(aurora_shim_out_init(p, 0)) }
    }
}

pub(crate) struct TimelineNode(core::ptr::NonNull<c_void>);

// SAFETY: an unarmed node is plain kmalloc memory owned by this handle.
unsafe impl Send for TimelineNode {}

impl TimelineNode {
    pub(crate) fn new() -> Option<Self> {
        // SAFETY: no preconditions; returns an owned allocation or null.
        core::ptr::NonNull::new(unsafe { aurora_shim_timeline_node_alloc() }).map(Self)
    }
}

impl Drop for TimelineNode {
    fn drop(&mut self) {
        // SAFETY: unarmed node owned by this handle.
        unsafe { aurora_shim_timeline_node_free(self.0.as_ptr()) };
    }
}

pub(crate) struct ProgressTimeline(core::sync::atomic::AtomicPtr<c_void>);

impl ProgressTimeline {
    /// # Safety
    /// `completed_ptr` must remain valid until [`Self::detach`] or [`Drop`] completes.
    pub(crate) unsafe fn new(completed_ptr: *mut u64) -> Option<Self> {
        // SAFETY: caller guarantees `completed_ptr` stays valid until `detach()`.
        let p = unsafe { aurora_shim_timeline_alloc(completed_ptr) };
        (!p.is_null()).then(|| Self(core::sync::atomic::AtomicPtr::new(p)))
    }

    #[cfg(CONFIG_KUNIT)]
    pub(crate) fn arm(&self, node: TimelineNode, fence: &kernel::dma_fence::Fence, point: u64) {
        let tl = self.0.load(core::sync::atomic::Ordering::Acquire);
        if tl.is_null() {
            return;
        }
        let raw_node = node.0.as_ptr();
        core::mem::forget(node);
        // SAFETY: `tl` is live until `detach()`; `raw_node` moves ownership; `fence` is live.
        unsafe {
            aurora_shim_timeline_arm(
                tl,
                raw_node,
                kernel::dma_fence::RawDmaFence::raw(fence),
                point,
            )
        };
    }

    pub(crate) fn arm_syncobj(
        &self, node: TimelineNode, obj: &kernel::drm::syncobj::SyncObj,
        fence: &kernel::dma_fence::Fence, point: u64,
    ) {
        let tl = self.0.load(core::sync::atomic::Ordering::Acquire);
        if tl.is_null() {
            return;
        }
        let raw_node = node.0.as_ptr();
        core::mem::forget(node);
        // SAFETY: `tl` is live until `detach()`, `raw_node` transfers ownership to C,
        unsafe {
            aurora_shim_timeline_arm_syncobj(
                tl,
                raw_node,
                obj.as_raw(),
                kernel::dma_fence::RawDmaFence::raw(fence),
                point,
            )
        };
    }

    pub(crate) fn detach(&self) {
        let tl = self.0.swap(core::ptr::null_mut(), core::sync::atomic::Ordering::AcqRel);
        if !tl.is_null() {
            // SAFETY: owns the queue's reference to `tl`.
            unsafe { aurora_shim_timeline_detach(tl) };
        }
    }
}

impl Drop for ProgressTimeline {
    fn drop(&mut self) {
        self.detach();
    }
}

pub(crate) fn out_resolve(
    fence: &kernel::dma_fence::Fence,
    fences: &[*mut bindings::dma_fence],
    error: Option<Error>,
) {
    let error = error.map_or(0, |e| e.to_errno());
    // SAFETY: `fence` came from `OutFence::defer` and is resolved once; the caller passes live
    unsafe {
        aurora_shim_out_resolve(
            kernel::dma_fence::RawDmaFence::raw(fence),
            fences.as_ptr(),
            fences.len() as u32,
            error,
        )
    }
}

pub(crate) fn out_keep(fence: &kernel::dma_fence::Fence, vm: u32, backlog: u64, seq: u64) {
    // SAFETY: `fence` came from `OutFence::defer` and is not resolved yet; once per fence.
    unsafe { aurora_shim_out_keep(kernel::dma_fence::RawDmaFence::raw(fence), vm, backlog, seq) }
}

pub(crate) fn out_published(
    fence: &kernel::dma_fence::Fence,
    vm: u32,
) -> Option<kernel::dma_fence::Fence> {
    // SAFETY: `fence` holds a reference.
    let p = unsafe { aurora_shim_out_published(kernel::dma_fence::RawDmaFence::raw(fence), vm) };
    // SAFETY: a non-null return carries a reference, which moves into the `Fence`.
    (!p.is_null()).then(|| unsafe { kernel::dma_fence::Fence::from_raw(p) })
}

pub(crate) fn fence_context_seqno(fence: *mut bindings::dma_fence) -> (u64, u64) {
    // SAFETY: the caller holds a reference to `fence`.
    unsafe { ((*fence).context, (*fence).seqno) }
}

pub(crate) fn fence_error(fence: *mut bindings::dma_fence) -> i32 {
    // SAFETY: the caller holds a reference to `fence`, which has signalled.
    unsafe { (*fence).error }
}

pub(crate) struct BacklogPool(core::ptr::NonNull<c_void>);

// SAFETY: `aurora_backlog_pool` serializes all pool operations with its internal mutex.
unsafe impl Send for BacklogPool {}
// SAFETY: `aurora_backlog_pool` serializes all pool operations with its internal mutex.
unsafe impl Sync for BacklogPool {}

impl BacklogPool {
    pub(crate) fn new() -> Result<Self> {
        // SAFETY: allocates a pool object freed in `Drop`.
        core::ptr::NonNull::new(unsafe { aurora_shim_backlog_pool_alloc() })
            .map(Self)
            .ok_or(ENOMEM)
    }
}

impl Drop for BacklogPool {
    fn drop(&mut self) {
        // SAFETY: every `Backlog` that borrowed this pool holds an `Arc<BacklogPool>` and has
        // already stopped and released its worker before this runs.
        unsafe { aurora_shim_backlog_pool_destroy(self.0.as_ptr()) }
    }
}

pub(crate) struct Backlog {
    raw: core::ptr::NonNull<c_void>,
    _pool: Option<kernel::sync::Arc<BacklogPool>>,
}

#[cfg(CONFIG_KUNIT = "y")]
pub(crate) fn backlog_selftest() -> Result<(i32, i32, i32, i32)> {
    let (mut cpus, mut policy, mut prio, mut online) = (0, 0, 0, 0);
    // SAFETY: the four out-pointers are valid for the call.
    let ret =
        unsafe { aurora_shim_backlog_selftest(&mut cpus, &mut policy, &mut prio, &mut online) };
    if ret < 0 {
        return Err(Error::from_errno(ret));
    }
    Ok((cpus, policy, prio, online))
}

impl Backlog {
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn new(fn_cb: unsafe extern "C" fn(*mut c_void), ctx: *mut c_void) -> Option<Self> {
        Self::new_with_util_min(fn_cb, ctx, 0)
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn new_with_util_min(
        fn_cb: unsafe extern "C" fn(*mut c_void),
        ctx: *mut c_void,
        util_min: u32,
    ) -> Option<Self> {
        // SAFETY: the caller keeps `ctx` valid until `stop` returns.
        core::ptr::NonNull::new(unsafe { aurora_shim_backlog_alloc(fn_cb, ctx, util_min) })
            .map(|raw| Self { raw, _pool: None })
    }

    pub(crate) fn new_pooled(
        pool: &kernel::sync::Arc<BacklogPool>,
        fn_cb: unsafe extern "C" fn(*mut c_void),
        ctx: *mut c_void,
        util_min: u32,
    ) -> Option<Self> {
        // SAFETY: `pool` stays alive via `_pool: Some(pool.clone())` until after
        // `aurora_shim_backlog_stop` returns in `Drop`, and the caller keeps `ctx` valid until
        // `Drop`.
        core::ptr::NonNull::new(unsafe {
            aurora_shim_backlog_alloc_pooled(pool.0.as_ptr(), fn_cb, ctx, util_min)
        })
        .map(|raw| Self {
            raw,
            _pool: Some(pool.clone()),
        })
    }

    pub(crate) fn kick(&self) {
        // SAFETY: a live backlog object.
        unsafe { aurora_shim_backlog_kick(self.raw.as_ptr()) }
    }

    pub(crate) fn as_raw(&self) -> *mut c_void {
        self.raw.as_ptr()
    }

    pub(crate) fn arm(&self, slot: u32, fence: &kernel::dma_fence::Fence) -> bool {
        // SAFETY: a live backlog object; `fence` holds a reference.
        unsafe {
            aurora_shim_backlog_arm(
                self.raw.as_ptr(),
                slot,
                kernel::dma_fence::RawDmaFence::raw(fence),
            )
        }
    }
}

pub(crate) struct Progress(core::ptr::NonNull<c_void>);

impl Progress {
    pub(crate) fn new() -> Result<Self> {
        // SAFETY: allocates an object `Drop` frees.
        core::ptr::NonNull::new(unsafe { aurora_shim_progress_alloc() })
            .map(Self)
            .ok_or(ENOMEM)
    }

    pub(crate) fn observe(&self) -> u64 {
        // SAFETY: a live progress object.
        unsafe { aurora_shim_progress_observe(self.0.as_ptr()) }
    }

    pub(crate) fn wait(
        &self,
        observed: u64,
        slice_ns: u64,
    ) -> Result<Option<kernel::dma_fence::Fence>> {
        let mut f: *mut bindings::dma_fence = core::ptr::null_mut();
        // SAFETY: a live progress object; `f` is valid for the call.
        let ret = unsafe { aurora_shim_progress_wait(self.0.as_ptr(), observed, slice_ns, &mut f) };
        if ret < 0 {
            return Err(Error::from_errno(ret));
        }
        if ret != 0 || f.is_null() {
            return Ok(None);
        }
        // SAFETY: `f` is a live fence whose reference the call took for us.
        Ok(Some(unsafe { kernel::dma_fence::Fence::from_raw(f) }))
    }

    pub(crate) fn notify(&self) {
        // SAFETY: a live progress object.
        unsafe { aurora_shim_progress_notify(self.0.as_ptr()) }
    }
}

impl Drop for Progress {
    fn drop(&mut self) {
        // SAFETY: a live progress object; nothing uses it after this.
        unsafe { aurora_shim_progress_free(self.0.as_ptr()) }
    }
}

/// # Safety
///
/// `raw` is a live backlog object: its owner clears every copy of it before it stops it.
pub(crate) unsafe fn backlog_kick_raw(raw: *mut c_void) {
    // SAFETY: a live backlog object, as the caller guarantees; queueing its work takes an
    unsafe { aurora_shim_backlog_kick(raw) }
}

pub(crate) struct MemCgroup(*mut c_void);

impl MemCgroup {
    pub(crate) fn current() -> Self {
        // SAFETY: takes a reference `Drop` gives back.
        Self(unsafe { aurora_shim_memcg_get() })
    }

    pub(crate) fn charging<T>(&self, f: impl FnOnce() -> T) -> T {
        // SAFETY: the cgroup stays referenced while `self` exists; the previous one is restored
        let old = unsafe { aurora_shim_memcg_enter(self.0) };
        let r = f();
        // SAFETY: restores what `aurora_shim_memcg_enter` replaced.
        unsafe { aurora_shim_memcg_leave(old) };
        r
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn as_ptr(&self) -> *mut c_void {
        self.0
    }
}

impl Drop for MemCgroup {
    fn drop(&mut self) {
        if !self.0.is_null() {
            // SAFETY: drops the reference `aurora_shim_memcg_get` took.
            unsafe { aurora_shim_memcg_put(self.0) }
        }
    }
}

impl Drop for Backlog {
    fn drop(&mut self) {
        // SAFETY: a live backlog object, stopped first so nothing runs or calls back after;
        // `_pool` drops after this body finishes, keeping the pool alive across `stop`.
        unsafe {
            aurora_shim_backlog_stop(self.raw.as_ptr());
            aurora_shim_backlog_free(self.raw.as_ptr());
        }
    }
}

impl Drop for OutFence {
    fn drop(&mut self) {
        // SAFETY: an unarmed output fence from `aurora_shim_out_alloc` that this handle owns.
        unsafe { aurora_shim_out_free(self.0.as_ptr()) }
    }
}

#[inline]
pub(crate) fn zero_region(ptr: *mut u8, len: usize, is_wb: bool) {
    if is_wb {
        // SAFETY: caller guarantees `[ptr, ptr + len)` is writable normal WB memory.
        unsafe { core::ptr::write_bytes(ptr, 0, len) };
    } else {
        // SAFETY: caller guarantees `[ptr, ptr + len)` is writable WC/MMIO memory.
        unsafe { aurora_shim_zero_wc(ptr.cast::<c_void>(), len) };
    }
}

#[inline]
pub(crate) fn rtkit_boot_with_log(
    rtk: *mut bindings::apple_rtkit, log_msg: u64, shmem_ready: &core::sync::atomic::AtomicI32,
    crashed: &core::sync::atomic::AtomicI32,
) -> Result {
    // SAFETY: `rtk` is a live apple_rtkit handle and atomics outlive the synchronous call.
    to_result(unsafe {
        aurora_shim_rtkit_boot_with_log(
            rtk,
            log_msg,
            core::ptr::from_ref(shmem_ready),
            core::ptr::from_ref(crashed),
        )
    })
}

static MODULE_RETAINED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

pub(crate) fn set_auto_pm(dev: *mut bindings::device, enable: bool) -> Result {
    if dev.is_null() {
        return Err(ENODEV);
    }
    // SAFETY: `dev` is the bound GPU device.
    to_result(unsafe { aurora_shim_set_auto_pm(dev, enable) })
}

pub(crate) fn retain_module() -> Result {
    use core::sync::atomic::Ordering;
    if MODULE_RETAINED.load(Ordering::Acquire) {
        return Ok(());
    }
    // SAFETY: takes a reference to this module unless its removal has begun.
    if !unsafe { aurora_shim_module_try_get() } {
        return Err(ENODEV);
    }
    MODULE_RETAINED.store(true, Ordering::Release);
    Ok(())
}

pub(crate) fn timer_ns() -> u64 {
    counter_to_ns(timer_counter(), timer_freq())
}

pub(crate) const fn counter_to_ns(counter: u64, freq: u64) -> u64 {
    const NSEC_PER_SEC: u64 = 1_000_000_000;
    if freq == 0 {
        return 0;
    }
    (counter / freq) * NSEC_PER_SEC + (counter % freq) * NSEC_PER_SEC / freq
}

#[inline]
pub(crate) fn of_read_u32_array(dev: *mut bindings::device, prop: &CStr, out: &mut [u32]) -> i32 {
    // SAFETY: `dev` is valid or null; `out` slice provides valid writable buffer.
    unsafe { aurora_shim_of_read_u32_array(dev, prop.as_char_ptr(), out.as_mut_ptr(), out.len()) }
}

#[inline]
pub(crate) fn of_read_u32_array_exact(
    dev: *mut bindings::device,
    prop: &CStr,
    out: &mut [u32],
) -> i32 {
    // SAFETY: `dev` is valid or null; `out` slice provides valid writable buffer.
    unsafe {
        aurora_shim_of_read_u32_array_exact(dev, prop.as_char_ptr(), out.as_mut_ptr(), out.len())
    }
}

#[inline]
pub(crate) fn of_read_u64_array_exact(
    dev: *mut bindings::device,
    prop: &CStr,
    out: &mut [u64],
) -> i32 {
    // SAFETY: `dev` is valid or null; `out` slice provides valid writable buffer.
    unsafe {
        aurora_shim_of_read_u64_array_exact(dev, prop.as_char_ptr(), out.as_mut_ptr(), out.len())
    }
}

#[inline]
pub(crate) fn of_machine_is_compatible(compat: &CStr) -> bool {
    // SAFETY: `compat` is a valid NUL-terminated C string.
    unsafe { aurora_shim_of_machine_is_compatible(compat.as_char_ptr()) }
}

#[inline]
pub(crate) fn of_read_chosen_string(prop: &CStr, out: &mut [u8]) -> i32 {
    // SAFETY: `prop` is a valid NUL-terminated C string and `out` is valid for `out.len()` bytes.
    unsafe { aurora_shim_of_read_chosen_string(prop.as_char_ptr(), out.as_mut_ptr(), out.len()) }
}

#[inline]
pub(crate) fn of_read_opps(
    dev: *mut bindings::device, freq: &mut [u32], volt: &mut [u32], sram: &mut [u32],
    volt1: &mut [u32], sram1: &mut [u32],
) -> (usize, usize) {
    let max_n = freq.len().min(volt.len()).min(sram.len()).min(volt1.len()).min(sram1.len());
    let mut lanes = 1u32;
    // SAFETY: all slices have length >= `max_n`.
    let n = unsafe {
        aurora_shim_of_read_opps(
            dev,
            freq.as_mut_ptr(),
            volt.as_mut_ptr(),
            sram.as_mut_ptr(),
            volt1.as_mut_ptr(),
            sram1.as_mut_ptr(),
            &mut lanes,
            max_n,
        )
    };
    if n < 0 {
        (0, 1)
    } else {
        (n as usize, (lanes as usize).clamp(1, 2))
    }
}

pub(crate) fn of_read_opp_cells<const N: usize>(
    dev: *mut bindings::device, table: &CStr, hz: &mut [u64], core_uv: &mut [[u32; N]],
    sram_uv: &mut [[u32; N]], cells: &mut [u32], sram_cells: &mut [u32],
) -> Result<usize> {
    let max_n = hz
        .len()
        .min(core_uv.len())
        .min(sram_uv.len())
        .min(cells.len())
        .min(sram_cells.len());
    // SAFETY: every slice holds `max_n` entries; `[[u32; N]]` is `max_n * N` contiguous `u32`s.
    let n = unsafe {
        aurora_shim_of_read_opp_cells(
            dev,
            table.as_char_ptr(),
            hz.as_mut_ptr(),
            core_uv.as_mut_ptr().cast::<u32>(),
            sram_uv.as_mut_ptr().cast::<u32>(),
            cells.as_mut_ptr(),
            sram_cells.as_mut_ptr(),
            N,
            max_n,
        )
    };
    if n < 0 {
        Err(Error::from_errno(n))
    } else {
        Ok(n as usize)
    }
}

#[inline]
pub(crate) fn of_read_aux_opps(
    dev: *mut bindings::device, freq: &mut [u32], volt0: &mut [u32], volt1: &mut [u32],
) -> (usize, usize, u32) {
    let max_n = freq.len().min(volt0.len()).min(volt1.len());
    let mut floor_mv = 0u32;
    let mut lanes = 1u32;
    // SAFETY: all slices have length >= `max_n`.
    let n = unsafe {
        aurora_shim_of_read_aux_opps(
            dev,
            freq.as_mut_ptr(),
            volt0.as_mut_ptr(),
            volt1.as_mut_ptr(),
            &mut floor_mv,
            &mut lanes,
            max_n,
        )
    };
    if n < 0 {
        (0, 1, 0)
    } else {
        (n as usize, (lanes as usize).clamp(1, 2), floor_mv)
    }
}

#[repr(C)]
#[derive(Copy, Clone, Default)]
pub(crate) struct AdtGpuClassic {
    pub(crate) rows: u32,
    pub(crate) tables: u32,
    pub(crate) freq_mhz: [u32; 16],
    pub(crate) aux_freq_mhz: [u32; 16],
    pub(crate) volt_mv: [[u32; 16]; 8],
    pub(crate) sram_mv: [[u32; 16]; 8],
    pub(crate) cs_dies: u32,
    pub(crate) cs_count: u32,
    pub(crate) cs_sram_floor_mv: [u32; 2],
    pub(crate) cs_freq_mhz: [u32; 16],
    pub(crate) cs_volt_mv: [[u32; 16]; 2],
    pub(crate) afr_dies: u32,
    pub(crate) afr_count: u32,
    pub(crate) afr_sram_floor_mv: [u32; 2],
    pub(crate) afr_freq_mhz: [u32; 16],
    pub(crate) afr_volt_mv: [[u32; 16]; 2],
    pub(crate) memory_controllers: u32,
    pub(crate) power_sample_clks: u32,
    pub(crate) avg_power_filter_tc_ms: u32,
}

#[inline]
pub(crate) fn adt_read_gpu_classic() -> Option<AdtGpuClassic> {
    let mut out = AdtGpuClassic::default();
    // SAFETY: `out` is a valid `#[repr(C)]` struct matching `struct aurora_adt_gpu_classic`.
    let n = unsafe { aurora_shim_adt_read_gpu_classic(&mut out) };
    if n >= 2 && out.tables >= 1 && out.tables <= 8 {
        Some(out)
    } else {
        None
    }
}

#[inline]
pub(crate) fn adt_read_gpu_opps(
    freq: &mut [u32], aux_freq: &mut [u32], volt: &mut [u32], sram: &mut [u32],
) -> usize {
    let max_n = freq.len().min(aux_freq.len()).min(volt.len()).min(sram.len());
    // SAFETY: all slices have length >= `max_n`.
    let n = unsafe {
        aurora_shim_adt_read_gpu_opps(
            freq.as_mut_ptr(),
            aux_freq.as_mut_ptr(),
            volt.as_mut_ptr(),
            sram.as_mut_ptr(),
            max_n,
        )
    };
    if n < 0 {
        0
    } else {
        n as usize
    }
}

pub(crate) struct ClpcGuard(*mut ClpcCtx);

impl ClpcGuard {
    pub(crate) fn get(dev: *mut bindings::device) -> Result<Self> {
        let mut ctx = core::ptr::null_mut();
        // SAFETY: `dev` is a valid platform device pointer during probe.
        to_result(unsafe { aurora_shim_clpc_get(dev, &mut ctx) })?;
        Ok(Self(ctx))
    }

    #[inline]
    pub(crate) fn raw(&self) -> *mut ClpcCtx {
        self.0
    }

    #[inline]
    pub(crate) fn is_present(&self) -> bool {
        // SAFETY: `self.0` is null or a live `ClpcCtx` owned by `self`.
        unsafe { aurora_shim_clpc_has_gpu(self.0) }
    }
}

impl Drop for ClpcGuard {
    fn drop(&mut self) {
        if !self.0.is_null() {
            // SAFETY: `self.0` was returned by `aurora_shim_clpc_get`.
            unsafe { aurora_shim_clpc_put(self.0) };
            self.0 = core::ptr::null_mut();
        }
    }
}

#[inline]
pub(crate) fn clpc_power_cap(ctx: *mut ClpcCtx) -> u32 {
    if ctx.is_null() {
        return 0;
    }
    // SAFETY: `ctx` is held alive by the caller's `ClpcGuard`.
    unsafe { aurora_shim_clpc_power_cap(ctx) }
}

pub(crate) fn zone_temp(name: &CStr) -> Option<i32> {
    let mut temp: c_int = 0;
    // SAFETY: `name` is NUL-terminated and `temp` is a valid destination.
    let ret = unsafe { aurora_shim_zone_temp(name.as_char_ptr(), &mut temp) };
    (ret == 0 && (0..=125_000).contains(&temp)).then_some(temp)
}

pub(crate) fn zone_passive(name: &CStr) -> Option<i32> {
    let mut temp: c_int = 0;
    // SAFETY: `name` is NUL-terminated and `temp` is a valid destination.
    let ret = unsafe { aurora_shim_zone_passive(name.as_char_ptr(), &mut temp) };
    (ret == 0 && (1..=125_000).contains(&temp)).then_some(temp)
}

pub(crate) fn fans_request(dev: *mut bindings::device, permille: u32, min_step_rpm: u32) -> i32 {
    // SAFETY: `dev` is NULL (shim locks `macsmc-hwmon` internally) or a locked bound hwmon device.
    unsafe { aurora_shim_fans_request(dev, permille, min_step_rpm) }
}

pub(crate) fn rtkit_set_rx_util_min(rtk: *mut bindings::apple_rtkit, util_min: i32) -> i32 {
    // SAFETY: NULL is ignored; valid RTKit handle is live while caller holds it.
    unsafe { aurora_shim_rtkit_set_rx_util_min(rtk, util_min) }
}

pub(crate) fn cpu_capacity_bounds() -> (u32, u32) {
    let (mut max_non_top, mut top) = (0u32, 0u32);
    // SAFETY: both out-pointers are valid for the duration of the call.
    unsafe { aurora_shim_cpu_capacity_bounds(&mut max_non_top, &mut top) };
    (max_non_top, top)
}

pub(crate) struct UserptrPin {
    pub(crate) dev: *mut bindings::device,
    pub(crate) pages: *mut *mut bindings::page,
    pub(crate) nr_pages: c_ulong,
    pub(crate) sgt: *mut bindings::sg_table,
    pub(crate) readonly: bool,
    mm: *mut bindings::mm_struct,
}

impl UserptrPin {
    pub(crate) fn pin(
        dev: *mut bindings::device, userptr: u64, size: u64, readonly: bool,
    ) -> Result<Self> {
        let mut pages = core::ptr::null_mut();
        let mut nr_pages = 0;
        let mut sgt = core::ptr::null_mut();
        let mut mm = core::ptr::null_mut();
        // SAFETY: `dev` is valid and output pointers are valid locals.
        to_result(unsafe {
            aurora_shim_userptr_pin(
                dev,
                userptr,
                size,
                readonly,
                &mut pages,
                &mut nr_pages,
                &mut sgt,
                &mut mm,
            )
        })?;
        Ok(Self {
            dev,
            pages,
            nr_pages,
            sgt,
            readonly,
            mm,
        })
    }
}

impl Drop for UserptrPin {
    fn drop(&mut self) {
        // SAFETY: fields were populated by `aurora_shim_userptr_pin`.
        unsafe {
            aurora_shim_userptr_unpin(
                self.dev,
                self.pages,
                self.nr_pages,
                self.sgt,
                self.readonly,
                self.mm,
            );
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub(crate) struct SgCursor {
    sg: *mut bindings::scatterlist,
    left: c_uint,
    off: u64,
}

pub(crate) fn sg_cursor(
    sgt: *mut bindings::sg_table,
    start: usize,
    count: usize,
) -> Result<SgCursor> {
    let mut c = SgCursor {
        sg: core::ptr::null_mut(),
        left: 0,
        off: 0,
    };
    // SAFETY: `sgt` is null or a DMA-mapped sg_table; `c` is writable.
    to_result(unsafe { aurora_shim_sg_cursor_init(&mut c, sgt, start, count) })?;
    Ok(c)
}

#[cfg(CONFIG_KUNIT = "y")]
pub(crate) fn sg_cursor_selftest() -> i32 {
    // SAFETY: No arguments; the C side builds and frees its own table.
    unsafe { aurora_shim_sg_cursor_selftest() }
}

pub(crate) fn sg_fill(c: &mut SgCursor, out: &mut [u64]) {
    // SAFETY: `c` came from `sg_cursor` over a table still mapped, and its caller asks for no
    unsafe { aurora_shim_sg_cursor_fill(c, out.as_mut_ptr(), out.len()) };
}

#[derive(Copy, Clone, Debug)]
pub(crate) struct RenderTargetBytes {
    pub(crate) tilemap: u64,
    pub(crate) record: u64,
    pub(crate) tpc: u64,
    pub(crate) need: u64,
    pub(crate) avail: u64,
}

pub(crate) fn warn_render_target(
    dev: *mut bindings::device, err: Error, pkt: &kernel::uapi::drm_aurora_pkt_render,
    bytes: &RenderTargetBytes,
) {
    // SAFETY: `dev` is the live GPU device; the call only formats its integer arguments and the
    unsafe {
        aurora_shim_warn_render_target(
            dev,
            err.to_errno(),
            pkt.width_px,
            pkt.height_px,
            u32::from(pkt.layers),
            u32::from(pkt.samples),
            u32::from(pkt.utile_width_px),
            u32::from(pkt.utile_height_px),
            bytes.tilemap,
            bytes.record,
            bytes.tpc,
            bytes.need,
            bytes.avail,
        )
    };
}

#[inline]
pub(crate) fn trace_irq(phase: u8, is_sec: bool, ep: u8, msg: u64) {
    // SAFETY: static-key tracepoint helper with plain scalar arguments.
    unsafe { aurora_trace_irq(phase, u8::from(is_sec), ep, msg) };
}

#[inline]
pub(crate) fn trace_publish(
    engine: u8, qid: u32, stamp: u64, fence: &kernel::dma_fence::Fence, barriers: u8,
) {
    let raw = kernel::dma_fence::RawDmaFence::raw(fence);
    // SAFETY: `raw` is a live `dma_fence` the caller holds a reference to for this call.
    unsafe { aurora_trace_publish(engine, qid, stamp, raw, barriers) };
}

#[inline]
pub(crate) fn trace_keep(
    uq: u32, qid: u32, engine: u8, index: u32, reason: u8,
    fence: Option<&kernel::dma_fence::Fence>, depth: u32,
) {
    let raw = fence.map_or(core::ptr::null_mut(), kernel::dma_fence::RawDmaFence::raw);
    // SAFETY: `raw` is null or a live `dma_fence` the caller holds a reference to for this call.
    unsafe { aurora_trace_keep(uq, qid, engine, index, reason, raw, depth) };
}

#[inline]
pub(crate) fn trace_complete(
    qid: u32, stamp: u64, hw_stamp: u64, gpu_start: u64, gpu_end: u64,
    fence: Option<&kernel::dma_fence::Fence>,
) {
    let raw = fence.map_or(core::ptr::null_mut(), |f| {
        kernel::dma_fence::RawDmaFence::raw(f)
    });
    // SAFETY: `raw` is either null or a live `dma_fence` reference held by the caller.
    unsafe { aurora_trace_complete(qid, stamp, hw_stamp, gpu_start, gpu_end, raw) };
}

pub(crate) type StageAShowFn = unsafe extern "C" fn(*mut c_void, *mut u8, usize) -> isize;
pub(crate) type StageAStoreFn = unsafe extern "C" fn(*mut c_void, *const u8, usize) -> i32;

pub(crate) fn stage_a_supported(
    dev: *mut bindings::device,
    flags: u32,
    peers: [SleepPeer; 2],
) -> bool {
    // SAFETY: the bound device owns both records' handles. The check retains no pointers.
    unsafe { aurora_shim_stage_a_supported(dev, flags, peers.as_ptr()) }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub(crate) struct SleepPeer {
    pub(crate) rtk: *mut bindings::apple_rtkit,
    pub(crate) mbox: *mut AppleMbox,
}

pub(crate) fn sleep_commit_prepare(
    dev: *mut bindings::device, flags: u32, peers: [SleepPeer; 2], bridge: *mut u8,
    gating: *mut u8,
) -> Result<*mut c_void> {
    // SAFETY: copies both records. The bound GPU owns the handles and optional SGX mappings.
    let ptr = unsafe {
        aurora_shim_sleep_commit_prepare(dev, flags, peers.as_ptr(), bridge, gating)
    };
    kernel::error::from_err_ptr(ptr)
}

pub(crate) fn sleep_stop_now(
    dev: *mut bindings::device, flags: u32, peers: [SleepPeer; 2],
) -> Result<*mut c_void> {
    // SAFETY: copies both records. The bound GPU owns the RTKit handle.
    let ptr = unsafe { aurora_shim_sleep_stop_now(dev, flags, peers.as_ptr()) };
    kernel::error::from_err_ptr(ptr)
}

#[inline]
pub(crate) unsafe fn readq(ptr: *const u8) -> u64 {
    // SAFETY: caller guarantees `ptr` is a valid 8-byte aligned MMIO address.
    unsafe { aurora_shim_readq(ptr) }
}

#[inline]
pub(crate) unsafe fn writeq(val: u64, ptr: *mut u8) {
    // SAFETY: caller guarantees `ptr` is a valid 8-byte aligned MMIO address.
    unsafe { aurora_shim_writeq(val, ptr) }
}

pub(crate) fn sleep_commit_finish(ptr: *mut c_void, saved: &mut u32) -> (bool, bool) {
    let mut ok = false;
    // SAFETY: `ptr` came from `sleep_commit_prepare` and is finished at most once.
    let stopped = unsafe { aurora_shim_sleep_commit_finish(ptr, saved, &mut ok) };
    (stopped, ok)
}

#[inline]
pub(crate) fn classic_vertex_clustering() -> u32 {
    // SAFETY: Reads a module parameter via READ_ONCE; no other effect.
    unsafe { aurora_shim_classic_vertex_clustering() }
}
