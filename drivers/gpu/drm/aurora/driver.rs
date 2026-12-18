// SPDX-License-Identifier: GPL-2.0-only

//! Aurora DRM driver registration, platform probe/unbind, and Device Tree
//! match table (G15S, G16G, G17P, and the T6050's G17S and G17C).

use core::ffi::c_void;
use core::fmt::Write as _;
use core::sync::atomic::AtomicU32;
use kernel::bindings;
use kernel::device::{Core, DeviceContext};
use kernel::dma::{Device as DmaDevice, DmaMask};
use kernel::drm::{self, ioctl};
use kernel::macros::vtable;
use kernel::of;
use kernel::platform;
use kernel::prelude::*;
use kernel::sync::aref::ARef;
use kernel::sync::Arc;

use crate::chip::{self, ChipSpec, OppTable, Topology};
use crate::file::AuroraFile;
use crate::fw::Firmware;
use crate::gem::AuroraGemData;
use crate::resources::M5Policy;
use crate::shim::{ClpcGuard, IoRegion, PmGuard};
use crate::uat::Uat;

pub(crate) struct AuroraDrmDriver;
pub(crate) type AuroraDrmDevice<Ctx = drm::Normal> = drm::Device<AuroraDrmDriver, Ctx>;

const INFO: drm::driver::DriverInfo = drm::driver::DriverInfo {
    major: 3,
    minor: 3,
    patchlevel: 0,
    name: c"aurora-agx",
    desc: c"Aurora GPU driver for Apple Silicon AGX",
};

#[pin_data]
pub(crate) struct AuroraRegData<'a> {
    pub(crate) raw_dev: *mut bindings::device,
    pub(crate) spec: &'static ChipSpec,
    pub(crate) topo: Topology,
    /// Compute private-memory planner; `Some` exactly where
    /// `DRM_AURORA_FEAT_COMPUTE_RESOURCES` is reported.
    pub(crate) compute_policy: Option<M5Policy>,
    pub(crate) uat: Arc<Uat>,
    pub(crate) fw: Arc<Firmware>,
    /// GPU memory accounting and admission (stock `memacct::LEDGER`), shared with the firmware.
    pub(crate) ledger: Arc<crate::gem::Ledger>,
    pub(crate) next_vm_id: AtomicU32,
    pub(crate) next_queue_id: AtomicU32,
    /// The device's pools shared between processes.
    pub(crate) quota: Arc<crate::file::FileQuota>,
    _marker: core::marker::PhantomData<&'a ()>,
}

// SAFETY: `raw_dev` is bound for the lifetime of `AuroraRegData<'a>`; all other fields are Send+Sync.
unsafe impl Send for AuroraRegData<'_> {}
// SAFETY: all shared fields are immutable, atomic, or internally synchronized.
unsafe impl Sync for AuroraRegData<'_> {}

#[vtable]
impl drm::driver::Driver for AuroraDrmDriver {
    type Data = ();
    type RegistrationData<'a> = AuroraRegData<'a>;
    type File = AuroraFile;
    type Object = drm::gem::shmem::Object<AuroraGemData>;
    type ParentDevice<Ctx: DeviceContext> = platform::Device<Ctx>;

    const INFO: drm::driver::DriverInfo = INFO;
    const FEAT_RENDER: bool = true;
    const FEAT_SYNCOBJ: bool = true;
    const FEAT_SYNCOBJ_TIMELINE: bool = true;

    kernel::declare_drm_ioctls! {
        (AURORA_GET_INFO,        drm_aurora_device_info,
            ioctl::RENDER_ALLOW, crate::file::AuroraFile::get_info),
        (AURORA_GET_TIME,        drm_aurora_get_time,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::AuroraFile::get_time),
        (AURORA_VM_CREATE,       drm_aurora_vm_create,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::AuroraFile::vm_create),
        (AURORA_VM_DESTROY,      drm_aurora_vm_destroy,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::AuroraFile::vm_destroy),
        (AURORA_VM_BIND,         drm_aurora_vm_bind,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::AuroraFile::vm_bind),
        (AURORA_GEM_CREATE,      drm_aurora_gem_create,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::AuroraFile::gem_create),
        (AURORA_GEM_USERPTR,     drm_aurora_gem_userptr,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::AuroraFile::gem_userptr),
        (AURORA_GEM_MMAP_OFFSET, drm_aurora_gem_mmap_offset,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::AuroraFile::gem_mmap_offset),
        (AURORA_QUEUE_CREATE,    drm_aurora_queue_create,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::AuroraFile::queue_create),
        (AURORA_QUEUE_DESTROY,   drm_aurora_queue_destroy,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::AuroraFile::queue_destroy),
        (AURORA_KICK,            drm_aurora_kick,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::AuroraFile::kick),
    }
}

pub(crate) struct AuroraPlatformDriver;

pub(crate) struct AuroraPlatformData<'bound> {
    _drm_dev: ARef<AuroraDrmDevice>,
    reg: Option<drm::Registration<'bound, AuroraDrmDriver>>,
    fw: Arc<Firmware>,
    _uat: Arc<Uat>,
    _clpc: Arc<ClpcGuard>,
    _pm: PmGuard,
}

// SAFETY: driver lifetime resources are torn down strictly in `Drop` order on unbind.
unsafe impl Send for AuroraPlatformData<'_> {}
// SAFETY: platform device data is only dropped on unbind.
unsafe impl Sync for AuroraPlatformData<'_> {}

impl Drop for AuroraPlatformData<'_> {
    fn drop(&mut self) {
        /* Unregister the DRM device first so no new ioctls can enter before firmware shutdown. */
        drop(self.reg.take());
        self.fw.set_clpc_ctx(None);
        self.fw.shutdown();
    }
}

kernel::of_device_table!(
    OF_TABLE,
    <AuroraPlatformDriver as platform::Driver>::IdInfo,
    [
        (of::DeviceId::new(c"apple,agx-t8122"), 0x8122u32),
        (of::DeviceId::new(c"apple,agx-t6030"), 0x6030u32),
        (of::DeviceId::new(c"apple,agx-t6031"), 0x6031u32),
        (of::DeviceId::new(c"apple,agx-t6032"), 0x6032u32),
        (of::DeviceId::new(c"apple,agx-t6034"), 0x6034u32),
        (of::DeviceId::new(c"apple,agx-t8132"), 0x8132u32),
        (of::DeviceId::new(c"apple,agx-t6040"), 0x6040u32),
        (of::DeviceId::new(c"apple,agx-t6041"), 0x6041u32),
        (of::DeviceId::new(c"apple,agx-t8140"), 0x8140u32),
        (of::DeviceId::new(c"apple,agx-t8142"), 0x8142u32),
        /* Every T6050 GPU node lists one of these (an M5 Max's starts with
         * "apple,agx-g17c"); the ID registers select the board (stock driver.rs:218-224). */
        (of::DeviceId::new(c"apple,agx-t6050"), 0x6050u32),
        (of::DeviceId::new(c"apple,agx-g17s"), 0x6050u32),
    ]
);

struct SleepOps(bindings::dev_pm_ops);

// SAFETY: `dev_pm_ops` contains only stateless function pointers used by the PM core.
unsafe impl Sync for SleepOps {}

/// Borrow `&Firmware` from a bound platform device during a PM core callback.
///
/// # Safety
///
/// `dev` must be bound to `AuroraPlatformDriver` for the duration of the callback.
unsafe fn bound_fw<'a>(dev: *mut bindings::device) -> Option<&'a Arc<Firmware>> {
    // SAFETY: `platform::Adapter::probe_callback` stored `Pin<KBox<AuroraPlatformData>>`
    // in `dev_set_drvdata`, valid while the device remains bound.
    let ptr = unsafe { bindings::dev_get_drvdata(dev) }.cast::<AuroraPlatformData<'a>>();
    if ptr.is_null() {
        return None;
    }
    // SAFETY: `ptr` points to live `AuroraPlatformData` while bound.
    Some(unsafe { &(*ptr).fw })
}

/// # Safety
///
/// The PM core must keep `dev` bound to `AuroraPlatformDriver` throughout the callback.
unsafe extern "C" fn sleep_prepare(dev: *mut bindings::device) -> core::ffi::c_int {
    // SAFETY: called by PM core on a bound `AuroraPlatformDriver` device.
    match unsafe { bound_fw(dev) } {
        Some(fw) => kernel::error::from_result(|| fw.stage_a_prepare().map(|()| 0)),
        None => EBUSY.to_errno(),
    }
}

/// # Safety
///
/// The PM core must keep `dev` bound to `AuroraPlatformDriver` throughout the callback.
unsafe extern "C" fn sleep_complete(dev: *mut bindings::device) {
    // SAFETY: called by PM core on a bound `AuroraPlatformDriver` device.
    if let Some(fw) = unsafe { bound_fw(dev) } {
        fw.stage_a_complete();
    }
}

/// # Safety
///
/// The PM core must keep `dev` bound to `AuroraPlatformDriver` throughout the callback.
unsafe extern "C" fn sleep_suspend_noirq(dev: *mut bindings::device) -> core::ffi::c_int {
    // SAFETY: called by PM core on a bound `AuroraPlatformDriver` device.
    let hold_fw = unsafe { bound_fw(dev) }.is_some_and(|fw| fw.stage_a_holds_genpd_noirq());
    crate::shim::sleep_pd_suspend_noirq_hold(dev, hold_fw)
}

/// # Safety
///
/// The PM core must keep `dev` bound to `AuroraPlatformDriver` throughout the callback.
unsafe extern "C" fn sleep_resume_noirq(dev: *mut bindings::device) -> core::ffi::c_int {
    crate::shim::sleep_pd_resume_noirq_release(dev)
}

/// # Safety
///
/// The PM core must keep `dev` bound to `AuroraPlatformDriver` throughout the callback.
unsafe extern "C" fn sleep_freeze(dev: *mut bindings::device) -> core::ffi::c_int {
    // SAFETY: called by PM core on a bound `AuroraPlatformDriver` device.
    match unsafe { bound_fw(dev) } {
        Some(fw) => kernel::error::from_result(|| fw.hib_freeze().map(|()| 0)),
        None => 0,
    }
}

/// # Safety
///
/// The PM core must keep `dev` bound to `AuroraPlatformDriver` throughout the callback.
unsafe extern "C" fn sleep_freeze_noirq(dev: *mut bindings::device) -> core::ffi::c_int {
    // SAFETY: called by PM core on a bound `AuroraPlatformDriver` device.
    let hold_fw = unsafe { bound_fw(dev) }.is_some_and(|fw| fw.hib_holds_genpd_noirq());
    if hold_fw {
        crate::shim::sleep_pd_suspend_noirq_hold(dev, true)
    } else {
        0
    }
}

/// # Safety
///
/// The PM core must keep `dev` bound to `AuroraPlatformDriver` throughout the callback.
unsafe extern "C" fn sleep_thaw_noirq(dev: *mut bindings::device) -> core::ffi::c_int {
    crate::shim::sleep_pd_resume_noirq_release(dev)
}

/// # Safety
///
/// The PM core must keep `dev` bound to `AuroraPlatformDriver` throughout the callback.
unsafe extern "C" fn sleep_thaw(dev: *mut bindings::device) -> core::ffi::c_int {
    // SAFETY: called by PM core on a bound `AuroraPlatformDriver` device.
    if let Some(fw) = unsafe { bound_fw(dev) } {
        fw.hib_thaw();
    }
    0
}

/// # Safety
///
/// The PM core must keep `dev` bound to `AuroraPlatformDriver` throughout the callback.
unsafe extern "C" fn sleep_restore_noirq(dev: *mut bindings::device) -> core::ffi::c_int {
    let _ = crate::shim::sleep_pd_resume_noirq_release(dev);
    // SAFETY: Reads global hibernation restore state (`0` = in-place, `!= 0` = cold/unknown).
    let restored_cold = unsafe { bindings::pm_hibernate_restored_cold() };
    // SAFETY: called by PM core on a bound `AuroraPlatformDriver` device.
    if let Some(fw) = unsafe { bound_fw(dev) } {
        fw.hib_restore_noirq(restored_cold);
    }
    0
}

/// # Safety
///
/// The PM core must keep `dev` bound to `AuroraPlatformDriver` throughout the callback.
unsafe extern "C" fn sleep_restore(dev: *mut bindings::device) -> core::ffi::c_int {
    // SAFETY: Reads global hibernation restore state (`0` = in-place, `!= 0` = cold/unknown).
    let restored_cold = unsafe { bindings::pm_hibernate_restored_cold() };
    // SAFETY: called by PM core on a bound `AuroraPlatformDriver` device.
    if let Some(fw) = unsafe { bound_fw(dev) } {
        fw.hib_restore(restored_cold);
    }
    0
}

static SLEEP_OPS: SleepOps = SleepOps(bindings::dev_pm_ops {
    prepare: Some(sleep_prepare),
    complete: Some(sleep_complete),
    suspend_noirq: Some(sleep_suspend_noirq),
    resume_noirq: Some(sleep_resume_noirq),
    freeze: Some(sleep_freeze),
    freeze_noirq: Some(sleep_freeze_noirq),
    thaw_noirq: Some(sleep_thaw_noirq),
    thaw: Some(sleep_thaw),
    poweroff: Some(sleep_freeze),
    restore_noirq: Some(sleep_restore_noirq),
    restore: Some(sleep_restore),
    // SAFETY: zero-initializing absent optional callbacks.
    ..unsafe { core::mem::zeroed() }
});

struct BufWriter<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl core::fmt::Write for BufWriter<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let bytes = s.as_bytes();
        let avail = self.buf.len().saturating_sub(self.pos);
        let n = bytes.len().min(avail);
        self.buf[self.pos..self.pos + n].copy_from_slice(&bytes[..n]);
        self.pos += n;
        Ok(())
    }
}

/// # Safety
///
/// `ctx` must point to a live `Firmware` throughout the callback.
/// `buf` must be writable for `cap` bytes with exclusive access.
unsafe extern "C" fn stage_a_sysfs_show(ctx: *mut c_void, buf: *mut u8, cap: usize) -> isize {
    if ctx.is_null() || buf.is_null() || cap == 0 {
        return EINVAL.to_errno() as isize;
    }
    // SAFETY: `ctx` is `Arc::as_ptr(&fw)` and the devm sysfs attr is removed before `fw` drops.
    let fw = unsafe { &*ctx.cast::<Firmware>() };
    let (state, restarts, epoch, resumes, q, last) = fw.stage_a_status();
    // SAFETY: sysfs passes a valid `PAGE_SIZE` writable buffer (`cap`).
    let slice = unsafe { core::slice::from_raw_parts_mut(buf, cap) };
    let mut w = BufWriter { buf: slice, pos: 0 };
    let _ = writeln!(
        w,
        "state={} restarts={} epoch={} resumes={} open_files={} live_vms={} quarantined={} leaked_as={} last={}",
        state,
        restarts,
        epoch,
        resumes,
        q.open_files,
        q.live_vms,
        q.quarantined_total(),
        u8::from(q.address_space_leaked),
        last,
    );
    w.pos as isize
}

/// # Safety
///
/// `ctx` must point to a live `Firmware` throughout the callback.
/// `buf` must be readable for `len` bytes and remain immutable.
unsafe extern "C" fn stage_a_sysfs_store(ctx: *mut c_void, buf: *const u8, len: usize) -> i32 {
    if ctx.is_null() || buf.is_null() {
        return EINVAL.to_errno();
    }
    // SAFETY: `ctx` is `Arc::as_ptr(&fw)` and the devm sysfs attr is removed before `fw` drops.
    let fw = unsafe { &*ctx.cast::<Firmware>() };
    // SAFETY: sysfs passes a valid `len`-byte buffer.
    let raw = unsafe { core::slice::from_raw_parts(buf, len) };
    let Ok(text) = core::str::from_utf8(raw) else {
        return EINVAL.to_errno();
    };
    match text.trim() {
        "arm" => kernel::error::from_result(|| fw.stage_a_arm().map(|_| 0)),
        "cancel" | "disarm" => kernel::error::from_result(|| fw.stage_a_cancel().map(|()| 0)),
        _ => EINVAL.to_errno(),
    }
}

impl platform::Driver for AuroraPlatformDriver {
    type IdInfo = u32;
    type Data<'bound> = AuroraPlatformData<'bound>;

    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);

    /// No manual unbind: once probed, the GPU firmware runs until reboot (see `retain_module`).
    fn suppress_bind_attrs() -> bool {
        true
    }

    fn pm_ops() -> Option<&'static bindings::dev_pm_ops> {
        Some(&SLEEP_OPS.0)
    }

    fn probe<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        id_info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        let res: Result<Self::Data<'bound>> = (|| {
            /* Do not start GPU firmware in a restore kernel while hibernation resume from disk
             * is pending: the restored kernel expects a cold-staged ASC on cold restore. */
            // SAFETY: Only reads a global hibernation state flag.
            if unsafe { bindings::pm_hibernate_resume_pending() } {
                return Err(EPROBE_DEFER);
            }
            let chip_id = *id_info.ok_or(ENODEV)?;
            let mut spec = if chip_id == 0x8142 {
                chip::select_t8142(crate::shim::of_machine_is_compatible(c"apple,j704"))
            } else {
                chip::lookup_by_id(chip_id).ok_or(ENODEV)?
            };
            let dev = pdev.as_ref();
            let raw_dev = dev.as_raw();
            if let Some(fw_ver) = crate::abi::read_os_fw_version(raw_dev) {
                spec = chip::select_sksm_for_fw(spec, fw_ver);
            }
            crate::abi::validate_device_handoff(spec, raw_dev)?;
            // SAFETY: `pdev` embeds `struct device` at `bindings::platform_device::dev`.
            let raw_pdev =
                unsafe { kernel::container_of!(raw_dev, bindings::platform_device, dev) };

            /* Acquire optional CLPC GPU demand handle before powering GPU (honors -EPROBE_DEFER) */
            let clpc = Arc::new(ClpcGuard::get(raw_dev)?, GFP_KERNEL)?;
            crate::shim::sleep_pd_init(raw_dev)?;

            /* Stage 1: Power domains & runtime PM */
            let family = if spec.has_flag(chip::CHIP_F_ID_SELECT) {
                "Apple T6050, board from the ID registers"
            } else {
                spec.name
            };
            dev_dbg!(
                dev,
                "Aurora GPU probe [1/5]: powering domains ({})\n",
                family
            );
            let pm = PmGuard::attach(
                raw_dev,
                spec.has_flag(chip::CHIP_F_CLASSIC_PM) || spec.is_j813_forms(),
                spec.has_flag(chip::CHIP_F_PMP_GPU_PREP),
            )?;

            let mask = DmaMask::new::<42>();
            // SAFETY: DMA mask setup during probe before any DMA allocations.
            unsafe { pdev.dma_set_mask_and_coherent(mask) }?;

            /* Stage 2: Map MMIO (honoring IORESOURCE_MEM_NONPOSTED + asc 0x4000 clamp) */
            let sgx = IoRegion::ioremap(raw_pdev, 1, Some(c"sgx")).ok_or(ENODEV)?;
            /* The ASC window is the "asc" region, else the first one. A node without an ASC
             * window (the J714s's, the J775D's and the T8152's) has its SGX window first: the
             * GPU then has no ASC window, and only the mailbox provider runs its CPUs, as on
             * stock (regs.rs `CpuControl`, g18/boot/mod.rs:593-604). */
            let asc = IoRegion::ioremap(raw_pdev, 0, Some(c"asc"))
                .filter(|asc| asc.phys != sgx.phys)
                .unwrap_or(IoRegion::NONE);

            let sf_param = crate::module_parameters::soft_faults.value();
            let soft_faults =
                sf_param == 1 || (sf_param == 2 && spec.has_flag(chip::CHIP_F_SOFT_FAULTS_DEFAULT));
            let topo = Topology::discover(spec, sgx.base, sgx.size, soft_faults);
            if spec.has_flag(chip::CHIP_F_ID_SELECT) {
                /* Every T6050 board binds the same node; the ID registers name the board (stock
                 * hw/t6050.rs:439). Nothing has reached the firmware yet. */
                spec = chip::select_t6050(topo.id_version_raw, topo.id_counts_raw).ok_or_else(
                    || {
                        dev_err!(
                            dev,
                            "Aurora GPU: no T6050 board for GPU family {:#x} variant {:#x} with {} dies (id={:#010x} counts={:#010x}); M5 Pro is variant 3 and M5 Max variant 4 on one die, M5 Ultra variant 6 on two\n",
                            (topo.id_version_raw >> 24) & 0xff,
                            (topo.id_version_raw >> 16) & 0xff,
                            topo.num_dies,
                            topo.id_version_raw,
                            topo.id_counts_raw,
                        );
                        ENODEV
                    },
                )?;
            }
            if let Some(board) = spec.m5 {
                chip::select_m5_board(spec);
                dev_info!(
                    dev,
                    "Aurora GPU: {} (board {}, ID variant {}, {} die(s)): {} clusters x {} cores, {} of {} cores enabled, revision {:#x}\n",
                    spec.name,
                    board.board,
                    (topo.id_version_raw >> 16) & 0xff,
                    topo.num_dies,
                    topo.num_clusters_total,
                    topo.num_cores_per_cluster,
                    topo.num_cores_total,
                    board.gpu_cores,
                    topo.gpu_revision,
                );
                if topo.num_clusters_total != board.clusters
                    || topo.num_clusters_total * topo.num_cores_per_cluster != board.gpu_cores
                {
                    dev_warn!(
                        dev,
                        "Aurora GPU: ID registers give {} x {} core slots, board {} has {} x {}\n",
                        topo.num_clusters_total,
                        topo.num_cores_per_cluster,
                        board.board,
                        board.clusters,
                        board.gpu_cores / board.clusters.max(1),
                    );
                }
            }
            let compute_policy = if spec.has_flag(crate::chip::CHIP_F_M5_COMPUTE_RESOURCES) {
                let clusters = (topo.num_clusters_total as usize).min(topo.core_masks.len());
                let board = spec.m5.unwrap_or(&chip::M5_J714);
                match M5Policy::new(
                    board,
                    &topo.core_masks[..clusters],
                    topo.num_cores_per_cluster,
                ) {
                    Ok(policy) => Some(policy),
                    Err(e) => {
                        dev_warn!(
                            dev,
                            "Aurora GPU: no compute resource policy for this topology ({:?})\n",
                            e
                        );
                        None
                    }
                }
            } else {
                None
            };
            let mut min_sram_uv = [0u32; 1];
            let sram_floor_mv = if crate::shim::of_read_u32_array(
                raw_dev,
                c"apple,min-sram-microvolt",
                &mut min_sram_uv,
            ) == 0
                && min_sram_uv[0] >= 100_000
            {
                min_sram_uv[0] / 1000
            } else {
                720
            };
            let mut opp = OppTable::load_for_spec(raw_dev, spec, sram_floor_mv);
            if let Some(board) = spec.m5 {
                opp.load_m5_rows(raw_dev, board);
                match opp.m5_rows.map(|r| r.loader) {
                    Some(Ok(changed)) => dev_dbg!(
                        dev,
                        "Aurora GPU: voltages from the boot loader's ADT tables: {} states differ from board {}'s\n",
                        changed,
                        board.board,
                    ),
                    Some(Err(why)) if board.loader_required => {
                        dev_err!(
                            dev,
                            "Aurora GPU: refusing to start board {} without valid boot-loader DT operating points ({:?})\n",
                            board.board,
                            why,
                        );
                        return Err(ENODEV);
                    }
                    Some(Err(chip::LoaderOppError::NotFilled)) => dev_dbg!(
                        dev,
                        "Aurora GPU: DT operating points not filled, board {}'s tables\n",
                        board.board,
                    ),
                    Some(Err(why)) => dev_warn!(
                        dev,
                        "Aurora GPU: operating points not used ({:?}), board {}'s tables instead\n",
                        why,
                        board.board,
                    ),
                    None if board.loader_required => {
                        dev_err!(
                            dev,
                            "Aurora GPU: refusing to start board {} without boot-loader DT operating points\n",
                            board.board,
                        );
                        return Err(ENODEV);
                    }
                    None => {}
                }
            } else if spec.has_flag(chip::CHIP_F_T6040_CAL) {
                opp.load_t6040_calibration(raw_dev, &topo).inspect_err(|e| {
                    dev_err!(
                        dev,
                        "Aurora GPU: T604x v2 loader calibration missing or invalid ({:?})\n",
                        e
                    );
                })?;
                if let Some(cal) = opp.t6040_cal {
                    dev_info!(
                        dev,
                        "Aurora GPU: T604x v2 loader calibration loaded (clusters={}, max_power={} mW, core_mask={:#x}, cs={}, afr={})\n",
                        cal.clusters,
                        cal.max_power_mw,
                        cal.core_mask,
                        cal.cs_count,
                        cal.afr_count,
                    );
                }
            }

            /* Stage 3: UAT initialization */
            let uat = Uat::new(raw_dev, spec)?;
            dev_dbg!(
                dev,
                "Aurora GPU probe [2/5]: {} id={:#010x} counts={:#010x} clusters={} cores={} opps={}(aux={},l={}) clpc={} dt_uat={}/{}/{}/{}\n",
                spec.name,
                topo.id_version_raw,
                topo.id_counts_raw,
                topo.num_clusters_total,
                topo.num_cores_total,
                opp.count,
                opp.aux_count,
                opp.lanes,
                u32::from(clpc.is_present()),
                uat.dt_uat[0],
                uat.dt_uat[1],
                uat.dt_uat[2],
                uat.dt_uat[3],
            );
            dev_dbg!(dev, "Aurora GPU probe [3/5]: UAT initialized\n");

            /* Stage 4: RTKit firmware boot. The firmware reads the ledger's pressure for the kills it
             * holds (`fw::sksm_kill_now`). */
            dev_dbg!(dev, "Aurora GPU probe [4/5]: starting RTKit firmware\n");
            let ledger = Arc::new(
                crate::gem::Ledger::new(topo.memory_limit, topo.client_memory_limit),
                GFP_KERNEL,
            )?;
            let fw = Firmware::boot(
                raw_dev,
                raw_pdev,
                spec,
                &topo,
                &opp,
                uat.clone(),
                ledger.clone(),
                asc,
                sgx,
            )?;
            /* Stopped GPU firmware does not start again on this boot (Classic re-probes time
             * out on the GFX power domain, G17P fails RTKit endpoint discovery), and it calls
             * back into this module: keep the module loaded until reboot. */
            if let Err(e) = crate::shim::retain_module() {
                fw.shutdown();
                return Err(e);
            }
            fw.set_clpc_ctx(Some(clpc.clone()));
            pm.post_fw_ready();
            if !fw.is_healthy() {
                fw.set_clpc_ctx(None);
                fw.shutdown();
                return Err(EIO);
            }

            /* Stage 5: Register DRM device */
            let (drm_aref, reg) = match (|| -> Result<(ARef<AuroraDrmDevice>, drm::Registration<'bound, AuroraDrmDriver>)> {
                let drm_unreg = drm::UnregisteredDevice::<AuroraDrmDriver>::new(pdev, Ok(()))?;
                let drm_aref: ARef<AuroraDrmDevice> = (&*drm_unreg).into();
                let uat_reg = uat.clone();
                let fw_reg = fw.clone();
                let quota = crate::file::FileQuota::new(spec)?;
                let reg_init = pin_init!(AuroraRegData {
                    raw_dev,
                    spec,
                    topo,
                    compute_policy,
                    uat: uat_reg,
                    fw: fw_reg,
                    ledger,
                    next_vm_id: AtomicU32::new(1),
                    next_queue_id: AtomicU32::new(1),
                    quota,
                    _marker: core::marker::PhantomData,
                });
                // SAFETY: `reg` is stored in `AuroraPlatformData<'bound>` and dropped on unbind.
                let reg = unsafe { drm::Registration::new(dev, drm_unreg, reg_init, 0) }?;
                Ok((drm_aref, reg))
            })() {
                Ok(pair) => pair,
                Err(e) => {
                    fw.set_clpc_ctx(None);
                    fw.shutdown();
                    return Err(e);
                }
            };

            fw.set_wedge_target(drm_aref.clone());
            if fw.stage_a_available() {
                if let Err(e) = crate::shim::stage_a_sysfs_register(
                    raw_dev,
                    Arc::as_ptr(&fw).cast::<c_void>().cast_mut(),
                    stage_a_sysfs_show,
                    stage_a_sysfs_store,
                ) {
                    dev_warn!(dev, "Stage A controls unavailable: {:?}\n", e);
                }
            }
            let fw_ver = fw.fw_version();
            let mut dt_ver = [0u32; 3];
            let have_dt_ver =
                crate::shim::of_read_u32_array(raw_dev, c"apple,firmware-version", &mut dt_ver)
                    == 0;
            let dt_ver_state = if have_dt_ver { "present" } else { "absent" };
            dev_info!(
                dev,
                "Aurora GPU probe [5/5]: {} ready (tier={}, hal={}, asids={}..={}, firmware profile {}.{}.{}, DT apple,firmware-version {})\n",
                spec.name,
                spec.sched_tier,
                spec.hal_gen,
                spec.first_user_asid,
                spec.last_user_asid,
                fw_ver.0,
                fw_ver.1,
                fw_ver.2,
                dt_ver_state,
            );
            if have_dt_ver {
                dev_dbg!(
                    dev,
                    "Aurora GPU: DT apple,firmware-version = <{} {} {}>\n",
                    dt_ver[0],
                    dt_ver[1],
                    dt_ver[2],
                );
            }

            Ok(AuroraPlatformData {
                _drm_dev: drm_aref,
                reg: Some(reg),
                fw,
                _uat: uat,
                _clpc: clpc,
                _pm: pm,
            })
        })();
        res
    }
}
