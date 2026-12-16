// SPDX-License-Identifier: GPL-2.0-only

//! Per-client DRM file state and all 12 pure v2.0 Aurora UAPI ioctl handlers.
//!
//! Locking contract:
//!   - `GET_INFO` and `GET_TIME`: 100% LOCKLESS.
//!   - `VM_BIND`: brief per-file lookup lock -> drop -> per-VM `Mutex`.
//!   - `KICK`: brief per-file lookup lock -> drop -> per-queue `Mutex`.
//!   - ZERO global device mutex on any ioctl hot path.

use core::sync::atomic::Ordering;
use kernel::bindings;
use kernel::drm;
use kernel::drm::gem::BaseObject;
use kernel::mm::Mm;
use kernel::prelude::*;
use kernel::sync::aref::ARef;
use kernel::sync::{new_mutex, Arc, Mutex};
use kernel::uaccess::UserSlice;
use kernel::uapi;

use crate::chip::{ChipSpec, MAX_QUEUE_POOL};
use crate::driver::{AuroraDrmDevice, AuroraDrmDriver, AuroraRegData};
use crate::fence::{EngineTime, ENGINE_COMPUTE, ENGINE_RENDER, ENGINE_TILING};
use crate::fw::Firmware;
use crate::gem::{self, AuroraBo};
use crate::queue::Queue;
use crate::vm::Vm;

const MAX_VM_BIND_OPS: usize = 1024;
const MAX_KICK_SYNCS: usize = 4096;
/// Maximum live VMs a single DRM file descriptor may hold (`VM_CREATE`).
const MAX_VMS_PER_FILE: usize = 64;
/// Device-wide pool of live VM objects shared across processes (`QuotaKind::VmObject`).
const MAX_DEVICE_VMS: u32 = 512;

/// Allocate a non-zero u32 ID from `counter`, skipping `0` on wrap-around.
#[inline]
pub(crate) fn alloc_nonzero_id(counter: &core::sync::atomic::AtomicU32) -> u32 {
    loop {
        let id = counter.fetch_add(1, Ordering::Relaxed);
        if id != 0 {
            return id;
        }
    }
}

/// Device-wide pools whose entries VMs and queues hold.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum QuotaKind {
    /// A user ASID, held by a VM from its first queue to its last (`vm::AsidBinding`).
    Vm,
    /// A compute QID (a Classic compute pipe or an SKSM compute graph slot), held by a queue.
    Queue,
    /// An SKSM render graph (one `(TA, FS)` QID pair), held by a queue.
    SksmRenderGraph,
    /// A Classic render `(TA, FS)` pipe pair, held by a VM.
    ClassicRenderPair,
    /// A live `Vm` object created via `VM_CREATE` (bounds unqueued VM allocations).
    VmObject,
}

impl QuotaKind {
    /// Held for as long as a VM has queues, not given back between jobs: an ASID, and a
    /// Classic render pair, which a VM keeps until its last queue detaches (stock
    /// `queue_share.rs` `may_take_held`, :56-61).
    pub(crate) const fn kept(self) -> bool {
        matches!(self, Self::Vm | Self::ClassicRenderPair | Self::VmObject)
    }
}

const QUOTA_KINDS: usize = 5;

/// Entries of the device's pools one process holds.
struct ProcessShare {
    /// The process's `mm_struct` address, 0 for a kernel thread.
    key: usize,
    /// Keeps the `mm_struct`, and with it `key`, from being reused while entries count.
    _mm: Option<ARef<Mm>>,
    held: [u32; QUOTA_KINDS],
}

/// Entries kept free for the other processes once one process holds half of a `pool`.
#[inline]
pub(crate) const fn share_reserve(pool: u32) -> u32 {
    let r = pool / 8;
    if r == 0 {
        1
    } else {
        r
    }
}

/// Whether a process holding `held` of the `total` entries of a `pool` counted device-wide may
/// take another (stock `queue_share.rs` `may_take`). A process may always hold half of the
/// pool; beyond that it needs `share_reserve` left free for the others, unless no other process
/// holds any (`held == total`). Entries a process keeps for as long as it keeps a VM (`keep`,
/// stock `may_take_held`) always leave the reserve, so a client started before the compositor
/// cannot take every ASID.
#[inline]
pub(crate) const fn may_take(held: u32, total: u32, pool: u32, keep: bool) -> bool {
    held < pool / 2
        || (!keep && held == total)
        || pool.saturating_sub(total.saturating_add(1)) >= share_reserve(pool)
}

/// The device's pools shared between processes, as stock `queue_share.rs` shares queues.
///
/// Entries count, device-wide, against the process (its `mm`) that took them, for as long as
/// they are out of their pool: a pipe, pair or graph the driver had to quarantine keeps its
/// claim until it is reclaimed, and a VM's ASID claim stays while its ASID is bound, even after
/// `VM_DESTROY` while a queue still holds the VM. Opening the device again changes nothing.
#[pin_data]
pub(crate) struct FileQuota {
    pools: [u32; QUOTA_KINDS],
    #[pin]
    processes: Mutex<KVec<ProcessShare>>,
}

impl FileQuota {
    pub(crate) fn new(spec: &ChipSpec) -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                pools: [
                    spec.user_asid_count() as u32,
                    MAX_QUEUE_POOL,
                    crate::fw::SKSM_RENDER_GRAPH_SLOTS as u32,
                    crate::fw::CLASSIC_RENDER_MAX_PAIRS as u32,
                    MAX_DEVICE_VMS,
                ],
                processes <- new_mutex!(KVec::new()),
            }),
            GFP_KERNEL,
        )
    }

    /// Size of the device-wide pool of `kind`.
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn pool(&self, kind: QuotaKind) -> u32 {
        self.pools[kind as usize]
    }

    /// Entries of `kind` the current process holds now.
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn held(&self, kind: QuotaKind) -> u32 {
        let key = current_key().0;
        self.processes
            .lock()
            .iter()
            .find(|p| p.key == key)
            .map_or(0, |p| p.held[kind as usize])
    }

    /// Take one entry of `kind` for the current process, or fail with `ENOSPC` when `may_take`
    /// refuses it. The entry is given back when the returned claim is dropped.
    pub(crate) fn claim(self: &Arc<Self>, kind: QuotaKind) -> Result<QuotaClaim> {
        let (key, mm) = current_key();
        let k = kind as usize;
        let mut procs = self.processes.lock();
        let total = procs.iter().map(|p| p.held[k]).sum::<u32>();
        let idx = procs.iter().position(|p| p.key == key);
        let held = idx.map_or(0, |i| procs[i].held[k]);
        if !may_take(held, total, self.pools[k], kind.kept()) {
            return Err(ENOSPC);
        }
        match idx {
            Some(i) => procs[i].held[k] += 1,
            None => {
                let mut held = [0; QUOTA_KINDS];
                held[k] = 1;
                procs.push(ProcessShare { key, _mm: mm, held }, GFP_KERNEL)?;
            }
        }
        Ok(QuotaClaim {
            quota: self.clone(),
            key,
            kind,
        })
    }
}

/// The current process's key and an `mm` reference that keeps it from being reused.
fn current_key() -> (usize, Option<ARef<Mm>>) {
    let mm = kernel::current!().mm().map(|mm| ARef::from(&**mm));
    (mm.as_ref().map_or(0, |mm| mm.as_raw() as usize), mm)
}

/// One pool entry counted against the process that took it until dropped. It moves with the
/// entry: into a quarantine slot when the driver has to keep the entry out of use.
pub(crate) struct QuotaClaim {
    quota: Arc<FileQuota>,
    key: usize,
    kind: QuotaKind,
}

impl Drop for QuotaClaim {
    fn drop(&mut self) {
        let gone = {
            let mut procs = self.quota.processes.lock();
            let Some(i) = procs.iter().position(|p| p.key == self.key) else {
                return;
            };
            let k = self.kind as usize;
            procs[i].held[k] = procs[i].held[k].saturating_sub(1);
            (procs[i].held == [0; QUOTA_KINDS]).then(|| procs.swap_remove(i))
        };
        /* The `mm` reference goes outside the lock. */
        drop(gone);
    }
}

/// A VM in a file's VM list. Dropping it (`VM_DESTROY` or closing the file) tells the VM that
/// userspace can no longer reach it.
struct UserVm(Arc<Vm>);

impl Drop for UserVm {
    fn drop(&mut self) {
        Vm::note_user_released(&self.0);
    }
}

#[pin_data]
pub(crate) struct AuroraFile {
    #[pin]
    vms: Mutex<KVec<UserVm>>,
    #[pin]
    queues: Mutex<KVec<Arc<Queue>>>,
    quota: Arc<FileQuota>,
    /// Busy time of this file's commands, from firmware ticks.
    usage: Arc<EngineTime>,
    /// Memory of the BOs this file created.
    mem: Arc<gem::FileMem>,
    /// Engines with busy time in fdinfo: render and compute on G17P, whose render ticks span
    /// the whole pass; tiling too on Classic and M5, whose TA has its own.
    engines: &'static [(&'static CStr, usize)],
    /// The device's firmware, for the state frequency fdinfo prints.
    fw: Arc<Firmware>,
    /// Open-file count guard for Stage A zero-client quiescence.
    _client_guard: crate::fw::ClientOpenGuard,
}

impl drm::file::DriverFile for AuroraFile {
    type Driver = AuroraDrmDriver;

    fn open(device: &AuroraDrmDevice<drm::Registered>) -> Result<Pin<KBox<Self>>> {
        const G17P: &[(&CStr, usize)] = &[(c"render", ENGINE_RENDER), (c"compute", ENGINE_COMPUTE)];
        const TILING: &[(&CStr, usize)] = &[
            (c"render", ENGINE_RENDER),
            (c"compute", ENGINE_COMPUTE),
            (c"tiling", ENGINE_TILING),
        ];
        let (quota, spec, fw) =
            device.registration_data_with(|reg| (reg.quota.clone(), reg.spec, reg.fw.clone()));
        let client_guard = fw.try_open_client()?;
        let engines = if spec.has_flag(crate::chip::CHIP_F_TA_TICKS) {
            TILING
        } else {
            G17P
        };
        let usage = Arc::new(EngineTime::new(), GFP_KERNEL)?;
        let mem = Arc::new(gem::FileMem::new(), GFP_KERNEL)?;
        KBox::pin_init(
            pin_init!(Self {
                vms <- new_mutex!(KVec::new()),
                queues <- new_mutex!(KVec::new()),
                quota,
                usage,
                mem,
                engines,
                fw,
                _client_guard: client_guard,
            }),
            GFP_KERNEL,
        )
    }

    fn as_raw(&self) -> *mut bindings::drm_file {
        core::ptr::null_mut()
    }

    fn memory_stats(&self) -> Option<drm::file::MemoryStats> {
        let (total, resident) = self.mem.bytes();
        Some(drm::file::MemoryStats {
            private: total,
            resident: Some(resident),
            ..Default::default()
        })
    }

    fn engine_stats(&self, mut emit: impl FnMut(&CStr, u64)) {
        for &(name, engine) in self.engines {
            emit(name, self.usage.ns(engine));
        }
    }

    /// One clock drives every engine (stock `file.rs:747-750`).
    fn engine_frequency(&self) -> Option<(Option<u64>, u64)> {
        self.fw.engine_frequency()
    }
}

impl AuroraFile {
    fn find_vm(&self, vm_id: u32) -> Result<Arc<Vm>> {
        let g = self.vms.lock();
        g.iter()
            .find(|v| v.0.id == vm_id)
            .map(|v| v.0.clone())
            .ok_or(ENOENT)
    }

    fn find_queue(&self, queue_id: u32) -> Result<Arc<Queue>> {
        let g = self.queues.lock();
        g.iter().find(|q| q.id == queue_id).cloned().ok_or(ENOENT)
    }

    /* 1. DRM_IOCTL_AURORA_GET_INFO (LOCKLESS) */
    pub(crate) fn get_info(
        _dev: &AuroraDrmDevice<drm::Registered>,
        reg: &AuroraRegData<'_>,
        args: &mut uapi::drm_aurora_device_info,
        _file: &drm::File<Self>,
    ) -> Result<u32> {
        let req_size = args.size;
        let expected = core::mem::size_of::<uapi::drm_aurora_device_info>() as u32;
        if req_size != 0 && req_size < expected {
            return Err(EINVAL);
        }
        reg.topo
            .fill_device_info(reg.spec, reg.fw.fw_version(), args);
        /* Every queue takes the hint; only SKSM queues use it (sharing WorkNodes). */
        args.feat_compat |=
            u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_COMPUTE_NO_QUERY_ACCESS);
        if reg.spec.compute_visible_completion() {
            args.feat_compat |=
                u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_COMPUTE_PLACEMENT);
        }
        if reg.spec.compute_channels() > 1 {
            args.feat_compat |=
                u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_COMPUTE_MULTI_CHANNEL);
        }
        if reg.compute_policy.is_some() {
            args.feat_compat |=
                u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_COMPUTE_RESOURCES);
        }
        if reg.fw.compute_ti_spill_launch() {
            args.feat_compat |= u64::from(
                uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_COMPUTE_TI_SPILL_LAUNCH,
            );
        }
        /* Ray queries wherever the tier encodes them, as stock runs ray traversal on every
         * firmware here (`Variant::ray_traversal`, g16/params.rs:97-104): compute packets take
         * their scratch and tables, and render packets their stages where stock takes
         * `RENDER_RAY_QUERY`. */
        if crate::ring::rt_tier(reg.spec) != crate::rt::Tier::None {
            args.feat_compat |=
                u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_COMPUTE_RAY_QUERY);
            if crate::ring::render_ray(reg.spec) {
                args.feat_compat |=
                    u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_RENDER_RAY_QUERY);
            }
        }
        /* Every M5 takes render programs too, version 2 with mesh and object stages included, and
         * binds the mesh rendering buffer to task stages, its render pools built to their plans
         * (stock `M5_FEATURES`, g17/mod.rs:1332-1343, 3305-3311). */
        if reg.compute_policy.is_some() {
            args.feat_compat |=
                u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_RENDER_RESOURCES)
                    | u64::from(
                        uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_RENDER_RESOURCES_V2,
                    )
                    | u64::from(
                        uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_TASK_MESH_STORAGE,
                    );
        }
        /* Split passes can depend on attachments even on a single M5 render pair. */
        let render_limits = crate::ring::RenderLimits::of(reg.spec);
        if render_limits.attachments {
            args.feat_compat |=
                u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_RENDER_ATTACHMENTS);
        }
        if render_limits.compute_attachments {
            args.feat_compat |=
                u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_COMPUTE_ATTACHMENTS);
        }
        if render_limits.zls_depth_only {
            args.feat_compat |=
                u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_ZLS_DEPTH_ONLY);
        }
        /* Where kicks wait in firmware for other queues' compute, which then needs the flush. */
        if reg.spec.compute_visible_completion() {
            args.feat_compat |= u64::from(
                uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_COMPUTE_VISIBLE_COMPLETION,
            );
        }
        /* M5 renders take compressed multisample depth and stencil as they take compressed
         * single-sample ones: the ZLS control and the compression bases and strides go to the
         * render's registers as userspace gives them, and its partial renders keep the
         * compression (`cmd::encode_sksm_render_m5`), the forms stock admits with its
         * M5_DEPTH/STENCIL_MSAA_COMPRESSION bits (asahi m5_render_submission.rs:10-110). */
        if reg.spec.has_flag(crate::chip::CHIP_F_MSAA_ZLS_COMP) {
            args.feat_compat |=
                u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_MSAA_ZLS_COMPRESSION);
        }
        args.feat_compat |=
            u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_VM_STATUS_ERROR);
        /* Every tier waits for the render a compute's prior_render names (`ring::render_target`). */
        args.feat_compat |=
            u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_COMPUTE_RENDER_PRIOR);
        /* Only a queue with two render pairs can skip a later dependency.
         * Tiling still waits for the latest fragment on its own pair. */
        if reg.spec.render_pairs() > 1 {
            args.feat_compat |=
                u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_EXACT_RENDER_PRIOR);
        }
        args.feat_compat |=
            u64::from(uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_KICK_NO_QUERY_ACCESS)
                | u64::from(
                    uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_EXACT_COMPUTE_PRIOR,
                )
                | u64::from(
                    uapi::drm_aurora_feat_compat_flags_DRM_AURORA_FEAT_QUEUE_PROGRESS_TIMELINE,
                );
        Ok(0)
    }

    /* 2. DRM_IOCTL_AURORA_GET_TIME (LOCKLESS) */
    pub(crate) fn get_time(
        _dev: &AuroraDrmDevice<drm::Registered>,
        _reg: &AuroraRegData<'_>,
        args: &mut uapi::drm_aurora_get_time,
        _file: &drm::File<Self>,
    ) -> Result<u32> {
        if args.flags != 0 {
            return Err(EINVAL);
        }
        args.gpu_timestamp = crate::shim::timer_ns();
        Ok(0)
    }

    /* 3. DRM_IOCTL_AURORA_VM_CREATE */
    pub(crate) fn vm_create(
        dev: &AuroraDrmDevice<drm::Registered>,
        reg: &AuroraRegData<'_>,
        args: &mut uapi::drm_aurora_vm_create,
        file: &drm::File<Self>,
    ) -> Result<u32> {
        if args.flags != 0 {
            return Err(EINVAL);
        }
        let inner = file.inner();
        if inner.vms.lock().len() >= MAX_VMS_PER_FILE {
            return Err(ENOSPC);
        }
        let vm_claim = inner.quota.claim(QuotaKind::VmObject)?;
        let vm_id = alloc_nonzero_id(&reg.next_vm_id);
        let raw_file = core::ptr::from_ref::<drm::File<Self>>(file) as *mut bindings::drm_file;
        let vm = Vm::new(
            dev,
            reg.raw_dev,
            raw_file,
            reg.spec,
            reg.uat.clone(),
            inner.quota.clone(),
            vm_claim,
            &reg.ledger,
            &inner.mem,
            vm_id,
            args.kernel_start,
            args.kernel_end,
        )?;
        let status_off = vm.status_mmap_offset;
        let kstart = vm.kernel_start;
        let kend = vm.kernel_end;

        {
            let mut vms = inner.vms.lock();
            if vms.len() >= MAX_VMS_PER_FILE {
                return Err(ENOSPC);
            }
            vms.push(UserVm(vm), GFP_KERNEL)?;
        }

        args.vm_id = vm_id;
        args.kernel_start = kstart;
        args.kernel_end = kend;
        args.status_mmap_offset = status_off;
        Ok(0)
    }

    /* 4. DRM_IOCTL_AURORA_VM_DESTROY */
    pub(crate) fn vm_destroy(
        _dev: &AuroraDrmDevice<drm::Registered>,
        _reg: &AuroraRegData<'_>,
        args: &mut uapi::drm_aurora_vm_destroy,
        file: &drm::File<Self>,
    ) -> Result<u32> {
        if args.flags != 0 {
            return Err(EINVAL);
        }
        let removed = {
            let inner = file.inner();
            let mut g = inner.vms.lock();
            let pos = g.iter().position(|v| v.0.id == args.vm_id).ok_or(ENOENT)?;
            g.swap_remove(pos)
        };
        /* Outside the list lock: this may evict the VM's user mappings or free it. */
        drop(removed);
        Ok(0)
    }

    /* 5. DRM_IOCTL_AURORA_VM_BIND (synchronous: single per-VM lock, single coalesced TLBI) */
    pub(crate) fn vm_bind(
        dev: &AuroraDrmDevice<drm::Registered>,
        _reg: &AuroraRegData<'_>,
        args: &mut uapi::drm_aurora_vm_bind,
        file: &drm::File<Self>,
    ) -> Result<u32> {
        let trace = crate::shim::trace_vm_bind_enabled();
        if trace {
            crate::shim::trace_vm_bind(0, args.num_ops, 0, 0, 0);
        }
        let res = Self::vm_bind_inner(dev, args, file, trace);
        if trace {
            let err = res.as_ref().err().map_or(0, |e| e.to_errno());
            crate::shim::trace_vm_bind(9, args.num_ops, 0, 0, err);
        }
        res
    }

    fn vm_bind_inner(
        dev: &AuroraDrmDevice<drm::Registered>,
        args: &uapi::drm_aurora_vm_bind,
        file: &drm::File<Self>,
        trace: bool,
    ) -> Result<u32> {
        if args.flags != 0 || args.num_ops == 0 || (args.num_ops as usize) > MAX_VM_BIND_OPS {
            return Err(EINVAL);
        }
        let expected_stride = core::mem::size_of::<uapi::drm_aurora_vm_bind_op>() as u32;
        let stride = if args.op_stride == 0 {
            expected_stride
        } else if args.op_stride != expected_stride {
            return Err(EINVAL);
        } else {
            args.op_stride
        };

        let vm = file.inner().find_vm(args.vm_id)?;
        let bound_dev: &kernel::device::Device<kernel::device::Bound> = dev.as_ref().as_ref();
        let n = args.num_ops as usize;
        let mut reader = UserSlice::new(
            kernel::uaccess::UserPtr::from_addr(args.ops_ptr as usize),
            n * (stride as usize),
        )
        .reader();

        /* A small batch, as most are, is read in one copy onto the stack, as KICK's syncs are. */
        const STACK_OPS: usize = 8;
        if n <= STACK_OPS {
            // SAFETY: `drm_aurora_vm_bind_op` is a plain-old-data UAPI struct.
            let mut raw: [uapi::drm_aurora_vm_bind_op; STACK_OPS] = unsafe { core::mem::zeroed() };
            // SAFETY: `raw` is contiguous POD memory covering `n * stride` bytes (`stride` is
            // the struct's size).
            let bytes = unsafe {
                core::slice::from_raw_parts_mut(raw.as_mut_ptr().cast::<u8>(), n * stride as usize)
            };
            reader.read_slice(bytes)?;
            let mut ops: [(uapi::drm_aurora_vm_bind_op, Option<ARef<AuroraBo>>); STACK_OPS] =
                core::array::from_fn(|i| (raw[i], None));
            let ops = ops.get_mut(..n).ok_or(EINVAL)?;
            for (op, bo) in ops.iter_mut() {
                *bo = Self::bind_op_bo(file, &vm, op)?;
            }
            if trace {
                crate::shim::trace_vm_bind(1, args.num_ops, 0, 0, 0);
            }
            vm.bind_batch(bound_dev, ops)?;
            return Ok(0);
        }

        let mut ops: KVec<(uapi::drm_aurora_vm_bind_op, Option<ARef<AuroraBo>>)> =
            KVec::with_capacity(n, GFP_KERNEL)?;
        for _ in 0..n {
            let mut raw = [0u8; core::mem::size_of::<uapi::drm_aurora_vm_bind_op>()];
            reader.read_slice(&mut raw)?;
            // SAFETY: `drm_aurora_vm_bind_op` is a UAPI POD struct; all bit patterns are valid.
            let op: uapi::drm_aurora_vm_bind_op =
                unsafe { core::ptr::read_unaligned(raw.as_ptr().cast()) };
            let bo_opt = Self::bind_op_bo(file, &vm, &op)?;
            ops.push((op, bo_opt), GFP_KERNEL)?;
        }
        if trace {
            crate::shim::trace_vm_bind(1, args.num_ops, 0, 0, 0);
        }
        vm.bind_batch(bound_dev, &ops)?;
        Ok(0)
    }

    /// The BO a VM_BIND op maps, looked up and checked against `vm`; none for other ops.
    fn bind_op_bo(
        file: &drm::File<Self>,
        vm: &Vm,
        op: &uapi::drm_aurora_vm_bind_op,
    ) -> Result<Option<ARef<AuroraBo>>> {
        if op.pad != 0 {
            return Err(EINVAL);
        }
        match op.op {
            uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_MAP
            | uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_MAP_SINGLE_PAGE => {
                let bo = AuroraBo::lookup_handle(file, op.handle)?;
                if bo.owner_vm_id != 0 && bo.owner_vm_id != vm.id {
                    return Err(EACCES);
                }
                if (bo.flags & uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_USERPTR_RO) != 0
                    && (op.prot & uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_WRITE) != 0
                {
                    return Err(EACCES);
                }
                Ok(Some(bo))
            }
            _ => Ok(None),
        }
    }

    /* 6. DRM_IOCTL_AURORA_GEM_CREATE (+ optional atomic BIND_ON_CREATE) */
    pub(crate) fn gem_create(
        dev: &AuroraDrmDevice<drm::Registered>,
        reg: &AuroraRegData<'_>,
        args: &mut uapi::drm_aurora_gem_create,
        file: &drm::File<Self>,
    ) -> Result<u32> {
        let valid_flags = uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_WRITEBACK
            | uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_VM_PRIVATE
            | uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_BIND_ON_CREATE;
        if (args.flags & !valid_flags) != 0 || args.size == 0 {
            return Err(EINVAL);
        }

        let bind_on_create =
            (args.flags & uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_BIND_ON_CREATE) != 0;
        let vm_private = (args.flags & uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_VM_PRIVATE) != 0;
        let owner_vm_id = if vm_private { args.vm_id } else { 0 };

        let vm_opt = if bind_on_create || vm_private {
            if args.vm_id == 0 {
                return Err(EINVAL);
            }
            Some(file.inner().find_vm(args.vm_id)?)
        } else {
            None
        };

        let bo = gem::create_user_bo(
            dev,
            args.size as usize,
            args.flags,
            owner_vm_id,
            &reg.ledger,
            &file.inner().mem,
        )?;
        let aligned_size = bo.size() as u64;

        if bind_on_create {
            if let Some(ref vm) = vm_opt {
                let bound_dev: &kernel::device::Device<kernel::device::Bound> =
                    dev.as_ref().as_ref();
                vm.bind_bo(
                    bound_dev,
                    &bo,
                    args.bind_va,
                    0,
                    aligned_size,
                    args.bind_prot,
                    false,
                )?;
            }
        }

        let handle = match bo.create_handle(file) {
            Ok(h) => h,
            Err(e) => {
                if bind_on_create {
                    if let Some(ref vm) = vm_opt {
                        let bound_dev: &kernel::device::Device<kernel::device::Bound> =
                            dev.as_ref().as_ref();
                        let unmap_pri = uapi::drm_aurora_vm_bind_op {
                            op: uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_UNMAP,
                            va: args.bind_va,
                            size: aligned_size,
                            ..Default::default()
                        };
                        let _ = vm.bind_batch(bound_dev, &[(unmap_pri, None)]);
                    }
                }
                return Err(e);
            }
        };
        args.handle = handle;
        args.size = aligned_size;
        Ok(0)
    }

    /* 7. DRM_IOCTL_AURORA_GEM_USERPTR */
    pub(crate) fn gem_userptr(
        dev: &AuroraDrmDevice<drm::Registered>,
        reg: &AuroraRegData<'_>,
        args: &mut uapi::drm_aurora_gem_userptr,
        file: &drm::File<Self>,
    ) -> Result<u32> {
        let valid_flags = uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_VM_PRIVATE
            | uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_USERPTR_RO
            | uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_BIND_ON_CREATE;
        if (args.flags & !valid_flags) != 0 || args.size == 0 {
            return Err(EINVAL);
        }
        let bind_on_create =
            (args.flags & uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_BIND_ON_CREATE) != 0;
        let vm_private = (args.flags & uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_VM_PRIVATE) != 0;
        let readonly = (args.flags & uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_USERPTR_RO) != 0;
        if bind_on_create
            && readonly
            && (args.bind_prot & uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_WRITE) != 0
        {
            return Err(EACCES);
        }

        let owner_vm_id = if vm_private { args.vm_id } else { 0 };
        let vm_opt = if vm_private || bind_on_create {
            if args.vm_id == 0 {
                return Err(EINVAL);
            }
            Some(file.inner().find_vm(args.vm_id)?)
        } else {
            None
        };

        let bo = gem::create_userptr_bo(
            dev,
            reg.raw_dev,
            args.userptr,
            args.size,
            args.flags,
            owner_vm_id,
            &reg.ledger,
            &file.inner().mem,
        )?;
        if bind_on_create {
            if let Some(ref vm) = vm_opt {
                let bound_dev: &kernel::device::Device<kernel::device::Bound> =
                    dev.as_ref().as_ref();
                vm.bind_bo(
                    bound_dev,
                    &bo,
                    args.bind_va,
                    0,
                    args.size,
                    args.bind_prot,
                    false,
                )?;
            }
        }
        args.handle = match bo.create_handle(file) {
            Ok(h) => h,
            Err(e) => {
                if bind_on_create {
                    if let Some(ref vm) = vm_opt {
                        let unmap = uapi::drm_aurora_vm_bind_op {
                            op: uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_UNMAP,
                            va: args.bind_va,
                            size: args.size,
                            ..Default::default()
                        };
                        let bound_dev: &kernel::device::Device<kernel::device::Bound> =
                            dev.as_ref().as_ref();
                        let _ = vm.bind_batch(bound_dev, &[(unmap, None)]);
                    }
                }
                return Err(e);
            }
        };
        Ok(0)
    }

    /* 8. DRM_IOCTL_AURORA_GEM_MMAP_OFFSET */
    pub(crate) fn gem_mmap_offset(
        _dev: &AuroraDrmDevice<drm::Registered>,
        _reg: &AuroraRegData<'_>,
        args: &mut uapi::drm_aurora_gem_mmap_offset,
        file: &drm::File<Self>,
    ) -> Result<u32> {
        if args.flags != 0 {
            return Err(EINVAL);
        }
        let bo = AuroraBo::lookup_handle(file, args.handle)?;
        if bo.userptr.is_some() {
            return Err(EINVAL);
        }
        args.offset = bo.create_mmap_offset()?;
        Ok(0)
    }

    /* 9. DRM_IOCTL_AURORA_QUEUE_CREATE */
    pub(crate) fn queue_create(
        dev: &AuroraDrmDevice<drm::Registered>,
        reg: &AuroraRegData<'_>,
        args: &mut uapi::drm_aurora_queue_create,
        file: &drm::File<Self>,
    ) -> Result<u32> {
        /* Checked before any claim, as stock checks the request first (file.rs:2043-2080), so a
         * process at its share asking for HIGH without the right sees EACCES, not ENOSPC:
         * REALTIME stays reserved; HIGH needs CAP_SYS_NICE, DRM master on this device, or DRM
         * master of an active KMS display (a compositor that opens the render node). */
        if args.flags != 0
            || args.priority >= uapi::drm_aurora_queue_priority_DRM_AURORA_PRIORITY_REALTIME
        {
            return Err(EINVAL);
        }
        if args.priority == uapi::drm_aurora_queue_priority_DRM_AURORA_PRIORITY_HIGH
            // SAFETY: `capable()` reads the current ioctl task's credentials.
            && !unsafe { bindings::capable(bindings::CAP_SYS_NICE as i32) }
            && !file.is_current_master()
            && !drm::file::current_is_kms_master()
        {
            return Err(EACCES);
        }
        let render_scs = crate::queue::render_scs_pages(
            reg.spec,
            reg.topo.num_cores_total,
            reg.topo.num_clusters_total,
            args.render_scs_layout,
        )?;
        let vm = file.inner().find_vm(args.vm_id)?;
        /* The queue holds this claim for its compute QID; a quarantine takes it over. */
        let claim = file.inner().quota.claim(QuotaKind::Queue)?;
        let queue_id = alloc_nonzero_id(&reg.next_queue_id);
        let raw_file = core::ptr::from_ref::<drm::File<Self>>(file) as *mut bindings::drm_file;
        let q = Queue::new(
            dev,
            raw_file,
            file.inner().quota.clone(),
            claim,
            reg.spec,
            reg.topo.num_clusters_total,
            reg.topo.num_cores_total,
            reg.compute_policy,
            reg.fw.clone(),
            vm,
            queue_id,
            args.usc_exec_base,
            args.compute_timeout_ms,
            render_scs,
            args.priority,
            &file.inner().usage,
            &file.inner().mem,
            args.ring_bytes,
        )?;
        let ring_off = q.ring_mmap_offset;
        let prog_off = q.progress_mmap_offset;
        let ring_sz = q.ring_bytes;

        file.inner().queues.lock().push(q, GFP_KERNEL)?;

        args.queue_id = queue_id;
        args.ring_bytes = ring_sz;
        args.ring_mmap_offset = ring_off;
        args.progress_mmap_offset = prog_off;
        Ok(0)
    }

    /* 10. DRM_IOCTL_AURORA_QUEUE_DESTROY */
    pub(crate) fn queue_destroy(
        _dev: &AuroraDrmDevice<drm::Registered>,
        _reg: &AuroraRegData<'_>,
        args: &mut uapi::drm_aurora_queue_destroy,
        file: &drm::File<Self>,
    ) -> Result<u32> {
        if args.flags != 0 {
            return Err(EINVAL);
        }
        let removed = {
            let inner = file.inner();
            let mut g = inner.queues.lock();
            let pos = g.iter().position(|q| q.id == args.queue_id).ok_or(ENOENT)?;
            g.swap_remove(pos)
        };
        removed.destroy();
        Ok(0)
    }

    /* 11. DRM_IOCTL_AURORA_KICK (32-byte doorbell, zero global lock) */
    pub(crate) fn kick(
        dev: &AuroraDrmDevice<drm::Registered>,
        _reg: &AuroraRegData<'_>,
        args: &mut uapi::drm_aurora_kick,
        file: &drm::File<Self>,
    ) -> Result<u32> {
        crate::shim::trace_kick(0, args.queue_id, args.out_sync_count, 0);
        let res = Self::kick_inner(dev, args, file);
        let err = match &res {
            Ok(_) => 0,
            Err(e) => e.to_errno(),
        };
        crate::shim::trace_kick(2, args.queue_id, args.out_sync_count, err);
        res
    }

    fn kick_inner(
        dev: &AuroraDrmDevice<drm::Registered>,
        args: &mut uapi::drm_aurora_kick,
        file: &drm::File<Self>,
    ) -> Result<u32> {
        let q = file.inner().find_queue(args.queue_id)?;
        q.kick(dev, file, args)?;
        Ok(0)
    }

    pub(crate) fn with_kick_syncs(
        args: &uapi::drm_aurora_kick,
        run: impl FnOnce(&[uapi::drm_aurora_sync], &[uapi::drm_aurora_sync]) -> Result,
    ) -> Result {
        const VALID_KICK_FLAGS: u64 =
            uapi::drm_aurora_kick_flags_DRM_AURORA_KICK_NO_QUERY_ACCESS as u64;
        if args.flags & !VALID_KICK_FLAGS != 0 {
            return Err(EINVAL);
        }
        let total = (args.in_sync_count as usize)
            .checked_add(args.out_sync_count as usize)
            .ok_or(EINVAL)?;
        if total > MAX_KICK_SYNCS {
            return Err(EINVAL);
        }

        let in_count = args.in_sync_count as usize;

        const STACK_SYNCS: usize = 8;
        if total == 0 {
            return run(&[], &[]);
        }
        if args.syncs_ptr == 0 {
            return Err(EINVAL);
        }
        let sz = core::mem::size_of::<uapi::drm_aurora_sync>();
        let mut reader = UserSlice::new(
            kernel::uaccess::UserPtr::from_addr(args.syncs_ptr as usize),
            total * sz,
        )
        .reader();

        if total <= STACK_SYNCS {
            // SAFETY: `drm_aurora_sync` is a plain-old-data UAPI struct.
            let mut stack_syncs: [uapi::drm_aurora_sync; STACK_SYNCS] =
                unsafe { core::mem::zeroed() };
            // SAFETY: `stack_syncs` is contiguous POD memory covering `total * sz` bytes.
            let raw_bytes = unsafe {
                core::slice::from_raw_parts_mut(stack_syncs.as_mut_ptr().cast::<u8>(), total * sz)
            };
            reader.read_slice(raw_bytes)?;
            return run(&stack_syncs[..in_count], &stack_syncs[in_count..total]);
        }

        let mut syncs: KVec<uapi::drm_aurora_sync> = KVec::with_capacity(total, GFP_KERNEL)?;
        for _ in 0..total {
            let mut raw = [0u8; core::mem::size_of::<uapi::drm_aurora_sync>()];
            reader.read_slice(&mut raw)?;
            // SAFETY: `drm_aurora_sync` is a UAPI POD struct.
            let s: uapi::drm_aurora_sync =
                unsafe { core::ptr::read_unaligned(raw.as_ptr().cast()) };
            syncs.push(s, GFP_KERNEL)?;
        }

        run(&syncs[..in_count], &syncs[in_count..])
    }
}
