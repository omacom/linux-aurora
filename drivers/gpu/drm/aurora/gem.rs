// SPDX-License-Identifier: GPL-2.0-only

//! Aurora GEM shmem buffer objects, accurate memory accounting (fixing
//! internal-BO underflow), userptr pinning, and RO mmap ACL enforcement.

use core::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use kernel::bindings;
use kernel::drm::gem::{self, shmem, BaseObject, IntoGEMObject};
use kernel::prelude::*;
use kernel::sync::aref::ARef;
use kernel::sync::Arc;
use kernel::uapi;

use crate::chip::PAGE_SIZE;
use crate::driver::{AuroraDrmDevice, AuroraDrmDriver};
use crate::shim::{self, UserptrPin};

/// The memory a DRM file accounts for, as stock's client does (`memacct::Client`): its BOs for its
/// fdinfo, every byte and those whose pages are pinned (a userptr's at once, a shmem BO's once its
/// pages were first mapped for the GPU; nothing unpins them before the BO is freed); what it holds
/// that is never reclaimed, for the per-client limit (`Ledger`); and the memory cgroup of the task
/// that opened the file, which what its queues' backlog workers allocate is charged to (stock
/// `memacct::Client`, taken at open, file.rs:716).
pub(crate) struct FileMem {
    total: AtomicU64,
    resident: AtomicU64,
    /// Bytes of the file's user objects, its BOs and userptr BOs, which are never reclaimed
    /// (stock `Client::unreclaimable`).
    unreclaimable: AtomicU64,
    memcg: shim::MemCgroup,
}

impl FileMem {
    /// For a file the current task opens: its memory cgroup.
    pub(crate) fn new() -> Self {
        Self {
            total: AtomicU64::new(0),
            resident: AtomicU64::new(0),
            unreclaimable: AtomicU64::new(0),
            memcg: shim::MemCgroup::current(),
        }
    }

    /// Bytes the file holds that are never reclaimed.
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn unreclaimable(&self) -> u64 {
        self.unreclaimable.load(Ordering::Relaxed)
    }

    /// Run `f` charging the pages it populates to the file's memory cgroup, as its ioctls are
    /// (stock `memacct::Client::charging`).
    pub(crate) fn charging<T>(&self, f: impl FnOnce() -> T) -> T {
        self.memcg.charging(f)
    }

    /// `(total, resident)` bytes.
    pub(crate) fn bytes(&self) -> (u64, u64) {
        (
            self.total.load(Ordering::Relaxed),
            self.resident.load(Ordering::Relaxed),
        )
    }
}

/// The share of RAM, in percent, that what is never reclaimed may take on the device: stock's
/// `UNRECLAIMABLE_PCT` (memacct.rs:127-131).
pub(crate) const UNRECLAIMABLE_PCT: u64 = 67;
/// The share of RAM, in percent, that what one client holds and is never reclaimed may take:
/// stock's `CLIENT_UNRECLAIMABLE_PCT` (memacct.rs:127-131).
pub(crate) const CLIENT_UNRECLAIMABLE_PCT: u64 = 50;

/// `pct` percent of `total`, as stock takes a share of RAM (`pct_of`, memacct.rs:151-158).
pub(crate) const fn pct_of(total: u64, pct: u64) -> u64 {
    total / 100 * pct + total % 100 * pct / 100
}

/// Add `bytes` to `counter` unless it would then exceed `limit` (0: no limit) together with
/// `extra`; concurrent callers cannot overshoot (stock `try_add_within`, memacct.rs:198-212).
fn try_add_within(counter: &AtomicU64, bytes: u64, limit: u64, extra: u64) -> bool {
    let mut cur = counter.load(Ordering::Relaxed);
    loop {
        let Some(new) = cur.checked_add(bytes) else {
            return false;
        };
        if limit != 0 && new.saturating_add(extra) > limit {
            return false;
        }
        match counter.compare_exchange_weak(cur, new, Ordering::AcqRel, Ordering::Relaxed) {
            Ok(_) => return true,
            Err(actual) => cur = actual,
        }
    }
}

/// Take back `bytes` added to `counter` (stock `sub`, memacct.rs:231-237).
fn sub(counter: &AtomicU64, bytes: u64) {
    let prev = counter.fetch_sub(bytes, Ordering::AcqRel);
    if prev < bytes {
        pr_warn!(
            "drm_aurora: GPU memory accounting underflow ({} < {})\n",
            prev,
            bytes
        );
        counter.store(0, Ordering::Relaxed);
    }
}

/// The device's GPU memory ledger (stock `memacct::Ledger`). drm/aurora's user VMs have no idle
/// reclaim: a shmem BO's pages are pinned at its first GPU map and stay until it is freed. So
/// every user object, a BO or a userptr, counts as memory that is never reclaimed, within stock's
/// shares of RAM for such memory, per client and per device (`Ledger::admit`, memacct.rs:382-461),
/// and a refusal fails its creation with ENOMEM. Kernel objects (graphs, pools, contexts and what
/// they grow) are counted but never refused, as stock's are, and stay out of the user check: the
/// queues a client opens do not shrink what its objects may take. That last point is where this
/// departs from stock's path for VMs without reclaim, which counts kernel memory in the device's
/// check; stock's G17 user VMs have idle reclaim and admit user objects with no size limit at all.
pub(crate) struct Ledger {
    /// User objects (stock `user_unreclaimable`).
    user: AtomicU64,
    /// Kernel objects (stock `kernel_resident`).
    kernel: AtomicU64,
    /// The device's limit on `user`.
    device_limit: u64,
    /// Each client's limit on its user objects (`FileMem::unreclaimable`).
    client_limit: u64,
}

impl Ledger {
    pub(crate) const fn new(device_limit: u64, client_limit: u64) -> Self {
        Self {
            user: AtomicU64::new(0),
            kernel: AtomicU64::new(0),
            device_limit,
            client_limit,
        }
    }

    /// The device's limit (0: none).
    pub(crate) fn device_limit(&self) -> u64 {
        self.device_limit
    }

    /// The bytes held on the device, user and kernel together (stock `unreclaimable_headroom`,
    /// memacct.rs:350-380), for best-effort kernel growth to leave room.
    pub(crate) fn device_used(&self) -> u64 {
        self.user
            .load(Ordering::Relaxed)
            .saturating_add(self.kernel.load(Ordering::Relaxed))
    }

    /// User and kernel objects take more than seven eighths of the device's limit (stock
    /// `memory_pressed`, g17/runtime/compute_exit.rs:161-170): a failed context's held kill may
    /// go beside other contexts' compute (`fw::sksm_kill_now`).
    pub(crate) fn pressed(&self) -> bool {
        self.device_limit != 0 && self.device_used() > self.device_limit - self.device_limit / 8
    }

    /// `(user, kernel)` bytes.
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn totals(&self) -> (u64, u64) {
        (
            self.user.load(Ordering::Relaxed),
            self.kernel.load(Ordering::Relaxed),
        )
    }
}

/// What a `MemReservation` counts.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Charge {
    /// Nothing: a dma-buf another device exported, charged to its exporter.
    None,
    /// A user object of `file`, admitted within the limits (stock `Ledger::admit`).
    User,
    /// A kernel object, never refused (stock `kernel_resident`).
    Kernel,
}

/// Bytes counted in the device's `Ledger`, given back when this is dropped.
pub(crate) struct MemReservation {
    bytes: u64,
    charge: Charge,
    ledger: Option<Arc<Ledger>>,
    /// The file a user object counts for.
    file: Option<Arc<FileMem>>,
    /// Whether a user BO counts as resident in its file's tally.
    resident: AtomicBool,
}

impl MemReservation {
    /// No charge: a dma-buf another device exported is charged to its exporter (stock
    /// `Charge::none`, memacct.rs:752-766).
    pub(crate) fn none() -> Self {
        Self {
            bytes: 0,
            charge: Charge::None,
            ledger: None,
            file: None,
            resident: AtomicBool::new(false),
        }
    }

    /// Count this BO's pages as resident in its file's tally, once.
    fn note_resident(&self) {
        if let (Charge::User, Some(file)) = (self.charge, self.file.as_ref()) {
            if !self.resident.swap(true, Ordering::Relaxed) {
                file.resident.fetch_add(self.bytes, Ordering::Relaxed);
            }
        }
    }

    /// A user object of `bytes` that `file` creates, a GEM object or a userptr, admitted as stock
    /// admits an object of a VM without idle reclaim (`Ledger::admit`, `reserve`,
    /// memacct.rs:382-461): within the file's limit on its user objects, then within the device's
    /// on all user objects; else ENOMEM, with nothing taken.
    pub(crate) fn user(ledger: &Arc<Ledger>, bytes: u64, file: &Arc<FileMem>) -> Result<Self> {
        if !try_add_within(&file.unreclaimable, bytes, ledger.client_limit, 0) {
            return Err(ENOMEM);
        }
        if !try_add_within(&ledger.user, bytes, ledger.device_limit, 0) {
            sub(&file.unreclaimable, bytes);
            return Err(ENOMEM);
        }
        file.total.fetch_add(bytes, Ordering::Relaxed);
        Ok(Self {
            bytes,
            charge: Charge::User,
            ledger: Some(ledger.clone()),
            file: Some(file.clone()),
            resident: AtomicBool::new(false),
        })
    }

    /// A user object whose pages are pinned immediately (e.g. userptr or VM status/PT pages).
    pub(crate) fn user_pinned(
        ledger: &Arc<Ledger>,
        bytes: u64,
        file: &Arc<FileMem>,
    ) -> Result<Self> {
        let res = Self::user(ledger, bytes, file)?;
        res.note_resident();
        Ok(res)
    }

    /// A kernel object: counted, never refused, and not in the user objects' check (stock
    /// `kernel_resident`, memacct.rs:41-50, 436-441).
    pub(crate) fn kernel(ledger: &Arc<Ledger>, bytes: u64) -> Self {
        ledger.kernel.fetch_add(bytes, Ordering::AcqRel);
        Self {
            bytes,
            charge: Charge::Kernel,
            ledger: Some(ledger.clone()),
            file: None,
            resident: AtomicBool::new(false),
        }
    }
}

impl Drop for MemReservation {
    fn drop(&mut self) {
        let Some(ledger) = self.ledger.as_ref() else {
            return;
        };
        match self.charge {
            Charge::None => {}
            Charge::Kernel => sub(&ledger.kernel, self.bytes),
            Charge::User => {
                sub(&ledger.user, self.bytes);
                if let Some(file) = self.file.as_ref() {
                    sub(&file.unreclaimable, self.bytes);
                    sub(&file.total, self.bytes);
                    if *self.resident.get_mut() {
                        sub(&file.resident, self.bytes);
                    }
                }
            }
        }
    }
}

#[pin_data(PinnedDrop)]
pub(crate) struct AuroraGemData {
    pub(crate) flags: u32,
    pub(crate) owner_vm_id: u32,
    pub(crate) readonly_mmap: bool,
    pub(crate) userptr: Option<UserptrPin>,
    pub(crate) size_bytes: usize,
    reservation: MemReservation,
    /// Whether PRIME may export the object (`export`).
    exportable: bool,
}

// SAFETY: Interior state is immutable, atomic, or owned RAII (`MemReservation`/`UserptrPin`).
unsafe impl Send for AuroraGemData {}
// SAFETY: Interior state is immutable or atomic.
unsafe impl Sync for AuroraGemData {}

pub(crate) struct AuroraGemArgs {
    pub(crate) flags: u32,
    pub(crate) owner_vm_id: u32,
    pub(crate) readonly_mmap: bool,
    pub(crate) userptr: Option<UserptrPin>,
    pub(crate) reservation: MemReservation,
    pub(crate) exportable: bool,
}

/// Whether a GEM_CREATE object with `flags` may be exported: not when it is private to its VM,
/// as stock exports only objects without a parent (asahi/gem.rs:395, 676-684).
pub(crate) const fn user_bo_exportable(flags: u32) -> bool {
    flags & uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_VM_PRIVATE == 0
}

#[vtable]
impl gem::DriverObject for AuroraGemData {
    type Driver = AuroraDrmDriver;
    type Args = AuroraGemArgs;

    fn new(_dev: &AuroraDrmDevice, size: usize, args: AuroraGemArgs) -> impl PinInit<Self, Error> {
        try_pin_init!(Self {
            flags: args.flags,
            owner_vm_id: args.owner_vm_id,
            readonly_mmap: args.readonly_mmap,
            userptr: args.userptr,
            size_bytes: size,
            reservation: args.reservation,
            exportable: args.exportable,
        })
    }

    /// Objects the DRM core allocates for the driver, dma-bufs imported from other devices,
    /// are shared objects: they may be exported again, as stock allows (asahi/gem.rs:647-656).
    fn core_object_args(_dev: &AuroraDrmDevice, _size: usize) -> Result<Self::Args> {
        Ok(AuroraGemArgs {
            flags: 0,
            owner_vm_id: 0,
            readonly_mmap: false,
            userptr: None,
            reservation: MemReservation::none(),
            exportable: true,
        })
    }

    /// PRIME export refuses what stock refuses with EINVAL (asahi/gem.rs:676-684): an object
    /// private to its VM, a kernel object and an object over user memory. Their pages may then
    /// reach only the GPU VM that owns them and the mappings the driver makes itself.
    fn export(
        obj: &<Self::Driver as kernel::drm::Driver>::Object,
        flags: u32,
    ) -> Result<gem::DmaBuf<AuroraBo>> {
        if !obj.exportable {
            return Err(EINVAL);
        }
        obj.prime_export(flags)
    }

    fn close(_obj: &<Self::Driver as kernel::drm::Driver>::Object, _file: &gem::DriverFile<Self>) {
        /* VM mappings hold an `ARef<AuroraBo>` and remain valid until explicit
         * `VM_BIND(UNMAP)` or `VM_DESTROY`, so closing a GEM handle never rips
         * live PTEs out from under in-flight GPU work. */
    }
}

#[pinned_drop]
impl PinnedDrop for AuroraGemData {
    fn drop(self: Pin<&mut Self>) {}
}

pub(crate) type AuroraBo = shmem::Object<AuroraGemData>;

pub(crate) fn align_bo_size(size: usize) -> Result<usize> {
    if size == 0 {
        return Err(EINVAL);
    }
    let aligned = size.checked_add(PAGE_SIZE - 1).ok_or(EINVAL)? & !(PAGE_SIZE - 1);
    if aligned == 0 {
        return Err(EINVAL);
    }
    Ok(aligned)
}

pub(crate) fn create_user_bo(
    ddev: &AuroraDrmDevice,
    size: usize,
    flags: u32,
    owner_vm_id: u32,
    ledger: &Arc<Ledger>,
    file_mem: &Arc<FileMem>,
) -> Result<ARef<AuroraBo>> {
    let aligned = align_bo_size(size)?;
    let reservation = MemReservation::user(ledger, aligned as u64, file_mem)?;
    let map_wc = (flags & uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_WRITEBACK) == 0;
    AuroraBo::new(
        ddev,
        aligned,
        shmem::ObjectConfig {
            map_wc,
            ..Default::default()
        },
        AuroraGemArgs {
            flags,
            owner_vm_id,
            readonly_mmap: false,
            userptr: None,
            reservation,
            exportable: user_bo_exportable(flags),
        },
    )
}

pub(crate) fn create_internal_bo(
    ddev: &AuroraDrmDevice,
    size: usize,
    readonly_mmap: bool,
) -> Result<ARef<AuroraBo>> {
    let aligned = align_bo_size(size)?;
    let bo = AuroraBo::new(
        ddev,
        aligned,
        shmem::ObjectConfig {
            map_wc: false,
            ..Default::default()
        },
        AuroraGemArgs {
            flags: 0,
            owner_vm_id: 0,
            readonly_mmap,
            userptr: None,
            reservation: MemReservation::none(),
            exportable: false,
        },
    )?;
    if readonly_mmap {
        shim::gem_set_ro_mmap(bo.as_raw());
    }
    Ok(bo)
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn create_userptr_bo(
    ddev: &AuroraDrmDevice,
    raw_dev: *mut bindings::device,
    userptr: u64,
    size: u64,
    flags: u32,
    owner_vm_id: u32,
    ledger: &Arc<Ledger>,
    file_mem: &Arc<FileMem>,
) -> Result<ARef<AuroraBo>> {
    let mask = (PAGE_SIZE as u64) - 1;
    if size == 0 || (userptr & mask) != 0 || (size & mask) != 0 {
        return Err(EINVAL);
    }
    /* Bounded by the file's and the device's share of RAM, not RLIMIT_MEMLOCK, as stock bounds
     * userptr pins (gem.rs:493-501, file.rs:894-898, 1299-1307): checked before pinning. */
    let reservation = MemReservation::user(ledger, size, file_mem)?;
    /* The pin below holds every page. */
    reservation.note_resident();
    let readonly = (flags & uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_USERPTR_RO) != 0;
    let pin = UserptrPin::pin(raw_dev, userptr, size, readonly)?;
    AuroraBo::new(
        ddev,
        size as usize,
        shmem::ObjectConfig {
            map_wc: false,
            ..Default::default()
        },
        AuroraGemArgs {
            flags,
            owner_vm_id,
            readonly_mmap: readonly,
            userptr: Some(pin),
            reservation,
            exportable: false,
        },
    )
}

/// The pages a `VM_BIND` map writes, `[bo_offset, bo_offset + size)` of a BO (its first only
/// for `single_page`): a cursor at the first in the BO's SG table, which holds them all. A shmem
/// BO's table stays leased, its backing with it, until the batch is written. No list of them is
/// built: the page-table writer reads them from the table as it writes (`BoPages::stream`).
pub(crate) struct BoPages<'a> {
    cursor: shim::SgCursor,
    count: usize,
    _lease: Option<shmem::SGTable<'a, AuroraGemData>>,
}

impl BoPages<'_> {
    /// The pages in order, from the first.
    pub(crate) fn stream(&self) -> PageStream {
        PageStream {
            cursor: self.cursor,
            left: self.count,
            base: 0,
            len: 0,
            buf: [0; PageStream::BATCH],
        }
    }
}

/// DMA addresses read from an SG table `BATCH` at a time, for a writer that asks for page `i`
/// in increasing order.
pub(crate) struct PageStream {
    cursor: shim::SgCursor,
    left: usize,
    base: usize,
    len: usize,
    buf: [u64; PageStream::BATCH],
}

impl PageStream {
    const BATCH: usize = 32;

    /// The DMA address of page `i`, no lower than the last asked for; 0 past the last page.
    pub(crate) fn page(&mut self, i: usize) -> u64 {
        while i >= self.base + self.len {
            if self.left == 0 {
                return 0;
            }
            let n = self.left.min(Self::BATCH);
            shim::sg_fill(&mut self.cursor, &mut self.buf[..n]);
            self.base += self.len;
            self.len = n;
            self.left -= n;
        }
        self.buf.get(i - self.base).copied().unwrap_or(0)
    }
}

/// The pages of a `VM_BIND` map of `bo` (`BoPages`), checked to lie within the BO and its table.
pub(crate) fn bo_pages<'a>(
    bo: &'a AuroraBo,
    bound_dev: &'a kernel::device::Device<kernel::device::Bound>,
    bo_offset: u64,
    size: u64,
    single_page: bool,
) -> Result<BoPages<'a>> {
    let mask = (PAGE_SIZE as u64) - 1;
    if size == 0 || (bo_offset & mask) != 0 || (size & mask) != 0 {
        return Err(EINVAL);
    }
    let start_page = usize::try_from(bo_offset >> 14).map_err(|_| EINVAL)?;
    let count = if single_page {
        1
    } else {
        usize::try_from(size >> 14).map_err(|_| EINVAL)?
    };
    let total_bo_pages = bo.size() >> 14;
    if start_page
        .checked_add(count)
        .is_none_or(|e| e > total_bo_pages)
    {
        return Err(EINVAL);
    }

    if let Some(ref up) = bo.userptr {
        /* Pinned and mapped for the life of the BO. */
        let cursor = shim::sg_cursor(up.sgt, start_page, count)?;
        return Ok(BoPages {
            cursor,
            count,
            _lease: None,
        });
    }

    let sgt = bo.sg_table(bound_dev)?;
    /* The table pins every page of the BO until it is freed. */
    bo.reservation.note_resident();
    /* `scatterlist::SGTable` is a transparent `struct sg_table`, leased while `sgt` lives. */
    let raw = core::ptr::from_ref::<kernel::scatterlist::SGTable>(&sgt)
        .cast_mut()
        .cast::<bindings::sg_table>();
    let cursor = shim::sg_cursor(raw, start_page, count)?;
    Ok(BoPages {
        cursor,
        count,
        _lease: Some(sgt),
    })
}
