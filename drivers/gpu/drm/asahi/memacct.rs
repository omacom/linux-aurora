// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! GPU memory attribution, accounting and admission limits.
//!
//! The backing of a GEM object that the GPU holds is pinned shmem: it sits on the
//! unevictable LRU and cannot be swapped out. It is charged to the memory cgroup of
//! the task that faulted it in, but the OOM killer scores a task by the resident set
//! of its mm, and GPU-only pages are mapped into no process. A game holding
//! gigabytes of buffers therefore scores like a tiny process, and so does a
//! compositor; which one an OOM kill hits is left to the other terms of the score.
//!
//! This module closes that gap:
//!
//! - Every user object remembers the mm of the process that created it (an `mmgrab`
//!   reference, which keeps only the `mm_struct` itself). While the object's backing
//!   is held (by the GPU, a CPU mapping, a dma-buf pin or a kernel vmap), its pages
//!   are added to that mm's `MM_SHMEMPAGES` counter.
//!   For shmem GEM objects they are shmem pages; `GEM_USERPTR` objects also charge
//!   `MM_SHMEMPAGES` so `oom_badness()` still sees long-term pinned file or unmapped
//!   pages even after CPU PTEs are unmapped (intentionally trading possible double
//!   counting while CPU-mapped so OOM targets the GPU pinner rather than the
//!   compositor). `oom_badness()`, the OOM report's `rss_shmem` column and
//!   `RssShmem`/`VmRSS` in `/proc/<pid>/status` all read this counter. Pages
//!   are uncharged when the last holder releases the backing (idle reclaim and purge
//!   among them) and when the object is freed; the mm reference is dropped after the
//!   last uncharge, so the counter is back to its own value before `__mmdrop()`
//!   checks it.
//! - Each client (DRM file) and the device keep totals of created and held bytes,
//!   reported in fdinfo (`drm-total-system`, `drm-resident-system`) and in the
//!   `gpu_memory` sysfs file next to `agx_stats`. The device also totals the bytes of
//!   objects that userspace asked to keep resident (which idle reclaim releases after
//!   the other objects of their VM), in `gpu_memory`.
//! - When the GPU is to hold more pages than a device-wide ceiling, half of RAM by
//!   default, user and kernel objects together, the idle backing of user VMs is
//!   released first, as TTM swaps out buffer objects over its own limit
//!   ([`Ledger::populate`]). The ceiling only starts eviction: like TTM's, it never
//!   refuses. An allocation fails only where the page allocator or the memory cgroup
//!   fails it: GEM pages are allocated with `__GFP_RETRY_MAYFAIL`, so either returns
//!   `ENOMEM` instead of calling the OOM killer.
//! - Opt-in limits (none by default) admit a new user object only while its client,
//!   and the device, stay within a fraction of RAM. A refused allocation fails with
//!   `ENOMEM`, which userspace reports as out-of-device-memory.
//! - What idle reclaim never releases stays within fixed fractions of RAM, per client
//!   and for the device: pinned user memory, shareable objects, the kernel memory that
//!   grows with a client's requests and, where user VMs have no idle reclaim, every
//!   user object ([`Ledger::admit`], [`Ledger::admit_reclaimable`]). Most of it is
//!   charged to no process, so the OOM killer could not find its owner, and user
//!   memory is pinned without `RLIMIT_MEMLOCK`.
//!
//! Imported dma-bufs are charged to their exporter and are not counted here.
//! Kernel objects a client's ioctls build for its queues (on G17, its context at queue
//! creation, and its compute pool pages and descriptor rings at a compute SUBMIT) are
//! charged to that client as its held memory, whatever the limits, and their pages to its
//! memory cgroup ([`Client::charging`]). The G17 object pool's objects are the exception:
//! their pages stay the pool's, which recycles them across clients, and a client is charged
//! its held memory only while it holds one. Kernel objects built later, when a submission is
//! published, and device memory (firmware heaps and boot structures, and objects that
//! outlive the client that caused them, [`device_memory`]) count towards the device total
//! and its limit, but are attributed to no process: a failure after a submission was
//! accepted would lose the device.

use core::sync::atomic::{
    AtomicBool,
    AtomicU64,
    Ordering, //
};

use kernel::{
    mm::{
        Mm,
        RssCounter, //
    },
    page::PAGE_SIZE,
    prelude::*,
    sync::{aref::ARef, Arc},
};

use core::ffi::c_void;

unsafe extern "C" {
    fn asahi_trace_memory_refused(
        bytes: u64,
        used: u64,
        kernel: u64,
        limit: u64,
        device: bool,
        unreclaimable: bool,
        transfer: bool,
    );
    fn asahi_memcg_get() -> *mut c_void;
    fn asahi_memcg_root() -> *mut c_void;
    fn asahi_memcg_put(memcg: *mut c_void);
    fn asahi_memcg_enter(memcg: *mut c_void) -> *mut c_void;
    fn asahi_memcg_leave(old: *mut c_void);
}

use crate::module_parameters;

/// Device-wide GPU memory totals, in bytes.
///
/// The layout is shared with the C sysfs shim (`struct asahi_gpu_memory`).
#[repr(C)]
pub(crate) struct Ledger {
    /// Size of every live user object (created, not imported).
    pub(crate) user_committed: AtomicU64,
    /// Size of the live user objects whose backing the GPU currently holds.
    pub(crate) user_resident: AtomicU64,
    /// Size of the live kernel objects whose backing the GPU holds.
    pub(crate) kernel_resident: AtomicU64,
    /// Reservations and transfers refused by a limit.
    pub(crate) refused: AtomicU64,
    /// Device-wide limit on user committed plus kernel resident bytes (0: none).
    pub(crate) limit: AtomicU64,
    /// Per-client limit on committed bytes (0: none).
    pub(crate) client_limit: AtomicU64,
    /// Size of the live user objects kept resident at userspace's request.
    pub(crate) user_kept: AtomicU64,
    /// Held bytes, user and kernel resident together, past which idle backing is evicted
    /// before more is populated (0: none).
    pub(crate) held_limit: AtomicU64,
    /// Committed user bytes that idle reclaim never releases.
    pub(crate) user_unreclaimable: AtomicU64,
    /// Device-wide limit on those plus kernel resident bytes (0: none).
    pub(crate) unreclaimable_limit: AtomicU64,
    /// Per-client limit on those (0: none).
    pub(crate) client_unreclaimable_limit: AtomicU64,
}

// Keep the Rust half of the C sysfs layout contract checked as well.
const _: () = {
    assert!(core::mem::offset_of!(Ledger, refused) == 24);
    assert!(core::mem::offset_of!(Ledger, client_limit) == 40);
    assert!(core::mem::offset_of!(Ledger, user_kept) == 48);
    assert!(core::mem::offset_of!(Ledger, held_limit) == 56);
    assert!(core::mem::offset_of!(Ledger, client_unreclaimable_limit) == 80);
    assert!(core::mem::size_of::<Ledger>() == 88);
};

/// The ledger of the (single) AGX GPU.
pub(crate) static LEDGER: Ledger = Ledger::new();

/// The shares of RAM, in percent, that memory idle reclaim never releases may take by default:
/// in all, and per client.
const UNRECLAIMABLE_PCT: u32 = 67;
const CLIENT_UNRECLAIMABLE_PCT: u32 = 50;

/// The limits that follow from the amount of RAM and two percentages.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) struct Limits {
    /// Device-wide limit in bytes (0: none).
    pub(crate) device: u64,
    /// Per-client limit in bytes (0: none).
    pub(crate) client: u64,
}

/// Remaining admission headroom `(remaining, limit)` against the tightest active device-wide and
/// per-client limits.
#[derive(Debug, Copy, Clone, Default, PartialEq, Eq)]
pub(crate) struct Headroom {
    /// Tightest active device-wide constraint, if any limit is configured.
    pub(crate) device: Option<(u64, u64)>,
    /// Tightest active per-client constraint, if any limit is configured.
    pub(crate) client: Option<(u64, u64)>,
}

fn pct_of(total: u64, pct: u32) -> u64 {
    match pct {
        0 => 0,
        // Above 100% cannot be held anyway; treat it as "no limit".
        p if p >= 100 => 0,
        p => total / 100 * u64::from(p) + total % 100 * u64::from(p) / 100,
    }
}

pub(crate) fn total_ram_bytes() -> u64 {
    // SAFETY: `struct sysinfo` is plain integers, for which all zeroes is a valid value.
    let mut info: kernel::bindings::sysinfo = unsafe { core::mem::zeroed() };
    // SAFETY: `si_meminfo()` only fills in the structure it is given.
    unsafe { kernel::bindings::si_meminfo(&mut info) };
    (info.totalram as u64).saturating_mul(u64::from(info.mem_unit))
}

/// Sets every limit, on all objects and on what idle reclaim never releases, from the percentage
/// written through sysfs.
#[no_mangle]
pub extern "C" fn asahi_set_mem_limit_pct(pct: u32) {
    let limits = limits_for(total_ram_bytes(), pct, pct);
    LEDGER.set_limits(limits);
    LEDGER.set_unreclaimable_limits(limits);
    pr_info!(
        "GPU memory limits set: device {} MiB, per client {} MiB (0 = none)\n",
        limits.device >> 20,
        limits.client >> 20
    );
}

/// Computes the limits for `total_ram` bytes of RAM.
///
/// A percentage of 0 or 100 and above disables that limit. A per-client limit
/// is never larger than the device limit.
pub(crate) fn limits_for(total_ram: u64, device_pct: u32, client_pct: u32) -> Limits {
    let device = pct_of(total_ram, device_pct);
    let mut client = pct_of(total_ram, client_pct);
    if device != 0 && (client == 0 || client > device) {
        client = device;
    }
    Limits { device, client }
}

/// The inputs of the failing comparison. A later sample can miss a short peak.
struct Refusal {
    bytes: u64,
    used: u64,
    limit: u64,
    /// Only the device check includes kernel memory, even when it is zero.
    kernel: Option<u64>,
}

enum Budget {
    Committed,
    Unreclaimable,
}

enum Operation {
    Reserve,
    Transfer,
}

/// Adds `bytes` to `counter` unless the result would exceed `limit` (0: no limit).
/// Concurrent callers cannot overshoot. A device check also counts `kernel`.
fn try_add_within(
    counter: &AtomicU64,
    bytes: u64,
    limit: u64,
    kernel: Option<u64>,
) -> Result<(), Refusal> {
    let mut cur = counter.load(Ordering::Relaxed);
    loop {
        let refused = || Refusal {
            bytes,
            used: cur,
            limit,
            kernel,
        };
        let new = cur.checked_add(bytes).ok_or_else(refused)?;
        if limit != 0 && new.saturating_add(kernel.unwrap_or(0)) > limit {
            return Err(refused());
        }
        match counter.compare_exchange_weak(cur, new, Ordering::AcqRel, Ordering::Relaxed) {
            Ok(_) => return Ok(()),
            Err(actual) => cur = actual,
        }
    }
}

/// Adds `bytes` to the client's and device's counters if both stay within their limits.
/// A failed device check rolls back the client's charge before reporting the refusal.
fn try_add_both(
    client: &AtomicU64,
    device: &AtomicU64,
    bytes: u64,
    limits: Limits,
    kernel: u64,
) -> Result<(), Refusal> {
    try_add_within(client, bytes, limits.client, None)?;
    try_add_within(device, bytes, limits.device, Some(kernel)).inspect_err(|_| sub(client, bytes))
}

fn sub(counter: &AtomicU64, bytes: u64) {
    let prev = counter.fetch_sub(bytes, Ordering::AcqRel);
    if prev < bytes {
        pr_warn!("GPU memory accounting underflow ({} < {})\n", prev, bytes);
        counter.store(0, Ordering::Relaxed);
    }
}

impl Ledger {
    pub(crate) const fn new() -> Self {
        Self {
            user_committed: AtomicU64::new(0),
            user_resident: AtomicU64::new(0),
            kernel_resident: AtomicU64::new(0),
            refused: AtomicU64::new(0),
            limit: AtomicU64::new(0),
            client_limit: AtomicU64::new(0),
            user_kept: AtomicU64::new(0),
            held_limit: AtomicU64::new(0),
            user_unreclaimable: AtomicU64::new(0),
            unreclaimable_limit: AtomicU64::new(0),
            client_unreclaimable_limit: AtomicU64::new(0),
        }
    }

    /// Sets the limits and the ceiling on held memory from the module parameters and the amount
    /// of RAM.
    pub(crate) fn configure(&self) {
        let ram = total_ram_bytes();
        let client_pct = module_parameters::client_mem_limit_pct.value();
        let (limits, held) = configured(
            ram,
            module_parameters::mem_limit_pct.value(),
            client_pct,
        );
        let unreclaimable = unreclaimable_limits_for(ram, client_pct);
        self.set_limits(limits);
        self.set_unreclaimable_limits(unreclaimable);
        self.held_limit.store(held, Ordering::Relaxed);
        pr_info!(
            "GPU memory: per-client limit {} MiB (0 = none), unreclaimable limits device {} MiB, per client {} MiB, idle reclaim above {} MiB held (0 = disabled)\n",
            limits.client >> 20,
            unreclaimable.device >> 20,
            unreclaimable.client >> 20,
            held >> 20
        );
    }

    /// Runs `populate`, which makes the GPU hold `bytes` more of a user object, after making
    /// room for them under the ceiling on held memory: past it, `evict` is asked to release the
    /// excess of idle backing first. Whatever it releases, `populate` runs; only its own error
    /// fails this, as TTM populates a buffer object after swapping out what it could
    /// (`ttm_tt_populate()`, `ttm_global_swapout()`).
    pub(crate) fn populate<T>(
        &self,
        bytes: u64,
        evict: impl FnOnce(u64),
        populate: impl FnOnce() -> Result<T>,
    ) -> Result<T> {
        let limit = self.held_limit.load(Ordering::Relaxed);
        let held = self
            .user_resident
            .load(Ordering::Acquire)
            .saturating_add(self.kernel_resident.load(Ordering::Acquire))
            .saturating_add(bytes);
        if limit != 0 && held > limit {
            evict(held - limit);
        }
        populate()
    }

    /// Admission capacities exported in the optional GET_PARAMS tail: the limits on an object
    /// created for a VM that has idle reclaim (`reclaimable`), and otherwise on every object.
    pub(crate) fn exported_limits(&self, reclaimable: bool) -> Limits {
        let limits = self.limits();
        if reclaimable {
            return limits;
        }
        let unreclaimable = self.unreclaimable_limits();
        // 0 is no limit: the smaller of those there are.
        let tighter = |a: u64, b: u64| if a == 0 || b == 0 { a.max(b) } else { a.min(b) };
        Limits {
            device: tighter(limits.device, unreclaimable.device),
            client: tighter(limits.client, unreclaimable.client),
        }
    }

    /// The limits on everything admitted.
    fn limits(&self) -> Limits {
        Limits {
            device: self.limit.load(Ordering::Relaxed),
            client: self.client_limit.load(Ordering::Relaxed),
        }
    }

    pub(crate) fn set_limits(&self, limits: Limits) {
        self.limit.store(limits.device, Ordering::Relaxed);
        self.client_limit.store(limits.client, Ordering::Relaxed);
    }

    /// The limits on what idle reclaim never releases.
    fn unreclaimable_limits(&self) -> Limits {
        Limits {
            device: self.unreclaimable_limit.load(Ordering::Relaxed),
            client: self.client_unreclaimable_limit.load(Ordering::Relaxed),
        }
    }

    pub(crate) fn set_unreclaimable_limits(&self, limits: Limits) {
        self.unreclaimable_limit.store(limits.device, Ordering::Relaxed);
        self.client_unreclaimable_limit
            .store(limits.client, Ordering::Relaxed);
    }

    /// Remaining unreclaimable admission headroom against the tightest active device-wide and
    /// per-client limits. Used to keep best-effort private arena extensions from crowding
    /// concurrent VMs or user allocations into `ENOMEM`.
    pub(crate) fn unreclaimable_headroom(&self, client: Option<&Client>) -> Headroom {
        let tighter = |a: Option<(u64, u64)>, used: u64, limit: u64| {
            if limit == 0 {
                return a;
            }
            let cand = (limit.saturating_sub(used), limit);
            match a {
                None => Some(cand),
                Some(cur) if cand.0 < cur.0 || (cand.0 == cur.0 && cand.1 > cur.1) => Some(cand),
                Some(_) => a,
            }
        };
        let kernel = self.kernel_resident.load(Ordering::Relaxed);
        let limits = self.limits();
        let unreclaimable = self.unreclaimable_limits();
        let user_committed = self.user_committed.load(Ordering::Relaxed);
        let user_unreclaimable = self.user_unreclaimable.load(Ordering::Relaxed);
        let device = tighter(
            tighter(None, user_committed.saturating_add(kernel), limits.device),
            user_unreclaimable.saturating_add(kernel),
            unreclaimable.device,
        );
        let client = client.and_then(|c| {
            tighter(
                tighter(None, c.committed.load(Ordering::Relaxed), limits.client),
                c.unreclaimable.load(Ordering::Relaxed),
                unreclaimable.client,
            )
        });
        Headroom { device, client }
    }

    /// Admits `bytes` for `client` that idle reclaim never releases.
    ///
    /// Reserves the bytes against the limits; the returned [`Commit`] gives
    /// them back when it is dropped.
    pub(crate) fn admit(&'static self, client: &Arc<Client>, bytes: u64) -> Result<Commit> {
        self.commit(client, bytes, false)
    }

    /// Admits a new user object of `bytes` for `client`, as [`Self::admit`], whose backing idle
    /// reclaim of its VM releases: only the opt-in limits apply to it.
    pub(crate) fn admit_reclaimable(
        &'static self,
        client: &Arc<Client>,
        bytes: u64,
    ) -> Result<Commit> {
        self.commit(client, bytes, true)
    }

    fn commit(
        &'static self,
        client: &Arc<Client>,
        bytes: u64,
        reclaimable: bool,
    ) -> Result<Commit> {
        self.reserve(client, bytes, reclaimable)?;
        Ok(Commit {
            ledger: self,
            client: client.clone(),
            bytes,
            reclaimable,
        })
    }

    /// Commits `bytes` of kernel memory that `client`'s queues need, whatever the limits. Idle
    /// reclaim never releases it, so the bytes count against the client's and the device's
    /// limits and unreclaimable limits for the client's later objects, and are given back when
    /// the returned [`Commit`] is dropped.
    pub(crate) fn commit_kernel(&'static self, client: &Arc<Client>, bytes: u64) -> Commit {
        for counter in [
            &client.committed,
            &self.user_committed,
            &client.unreclaimable,
            &self.user_unreclaimable,
        ] {
            counter.fetch_add(bytes, Ordering::AcqRel);
        }
        Commit {
            ledger: self,
            client: client.clone(),
            bytes,
            reclaimable: false,
        }
    }

    /// Adds `bytes` to `client`'s and the device's committed totals, and to their unreclaimable
    /// ones unless `reclaimable`, if all stay within their limits; otherwise counts a refusal and
    /// fails with `ENOMEM`, adding nothing.
    fn reserve(&self, client: &Client, bytes: u64, reclaimable: bool) -> Result {
        // Kernel objects share the device limits but are never refused.
        let kernel = self.kernel_resident.load(Ordering::Relaxed);
        try_add_both(&client.committed, &self.user_committed, bytes, self.limits(), kernel)
            .map_err(|r| self.refuse(r, Budget::Committed, Operation::Reserve))?;
        if !reclaimable {
            try_add_both(
                &client.unreclaimable,
                &self.user_unreclaimable,
                bytes,
                self.unreclaimable_limits(),
                kernel,
            )
            .map_err(|r| {
                self.release(client, bytes, true);
                self.refuse(r, Budget::Unreclaimable, Operation::Reserve)
            })?;
        }
        Ok(())
    }

    /// Count and trace the same failures, after undoing any partial reservation.
    #[cold]
    fn refuse(&self, r: Refusal, budget: Budget, operation: Operation) -> Error {
        self.refused.fetch_add(1, Ordering::Relaxed);
        // SAFETY: The tracepoint only copies these scalar arguments.
        unsafe {
            asahi_trace_memory_refused(
                r.bytes,
                r.used,
                r.kernel.unwrap_or(0),
                r.limit,
                r.kernel.is_some(),
                matches!(budget, Budget::Unreclaimable),
                matches!(operation, Operation::Transfer),
            );
        }
        ENOMEM
    }

    /// Takes back what [`Self::reserve`] added.
    fn release(&self, client: &Client, bytes: u64, reclaimable: bool) {
        sub(&client.committed, bytes);
        sub(&self.user_committed, bytes);
        if !reclaimable {
            sub(&client.unreclaimable, bytes);
            sub(&self.user_unreclaimable, bytes);
        }
    }
}

/// Kernel memory that grows with a client's requests and is freed with one of the client's
/// objects, such as the page tables of a VM: charged to the client as held user memory of the
/// same size would be, and released in full when this is dropped.
pub(crate) struct Usage {
    ledger: &'static Ledger,
    client: Arc<Client>,
    bytes: u64,
}

impl Usage {
    pub(crate) fn new(ledger: &'static Ledger, client: Arc<Client>) -> Self {
        Self {
            ledger,
            client,
            bytes: 0,
        }
    }

    /// Charges `bytes` more if the client and the device stay within their limits, as a new
    /// user object of that size would be admitted; otherwise fails with `ENOMEM` and charges
    /// nothing.
    pub(crate) fn try_add(&mut self, bytes: u64) -> Result {
        self.ledger.reserve(&self.client, bytes, false)?;
        self.hold(bytes);
        Ok(())
    }

    /// Charges `bytes` more whatever the limits, for memory that already exists.
    pub(crate) fn add(&mut self, bytes: u64) {
        for counter in [
            &self.client.committed,
            &self.ledger.user_committed,
            &self.client.unreclaimable,
            &self.ledger.user_unreclaimable,
        ] {
            counter.fetch_add(bytes, Ordering::AcqRel);
        }
        self.hold(bytes);
    }

    /// Creates a new [`Usage`] on the same ledger and client holding the same number of bytes,
    /// without checking limits: used to hand a removed record's charge to a surviving piece right
    /// before the removed record is dropped.
    pub(crate) fn transfer_copy(&self) -> Self {
        let mut copy = Self::new(self.ledger, self.client.clone());
        copy.add(self.bytes);
        copy
    }

    /// Creates a new [`Usage`] on the same ledger and client charged `bytes` if both limits
    /// admit it; otherwise fails with `ENOMEM` and charges nothing.
    pub(crate) fn try_fork(&self, bytes: u64) -> Result<Self> {
        let mut copy = Self::new(self.ledger, self.client.clone());
        copy.try_add(bytes)?;
        Ok(copy)
    }

    fn hold(&mut self, bytes: u64) {
        self.client.resident.fetch_add(bytes, Ordering::AcqRel);
        self.ledger.user_resident.fetch_add(bytes, Ordering::AcqRel);
        self.bytes += bytes;
    }
}

impl Drop for Usage {
    fn drop(&mut self) {
        sub(&self.client.resident, self.bytes);
        sub(&self.ledger.user_resident, self.bytes);
        self.ledger.release(&self.client, self.bytes, false);
    }
}

/// Per-client (DRM file) totals, in bytes.
pub(crate) struct Client {
    /// Size of the live user objects this client created.
    committed: AtomicU64,
    /// The part of `committed` that idle reclaim never releases.
    unreclaimable: AtomicU64,
    /// Size of those whose backing the GPU currently holds.
    resident: AtomicU64,
    /// Bytes of the device's firmware timestamp window this client's bound buffers hold.
    timestamp_window: AtomicU64,
    /// The memory cgroup of the task that opened the client, referenced (NULL without memory
    /// cgroups).
    memcg: *mut c_void,
}

// SAFETY: `memcg` is a counted reference, which may be used and dropped on any thread; the
// rest are atomics.
unsafe impl Send for Client {}

/// A client's charge for memory it holds that is counted elsewhere for the device, such as a
/// G17 pooled object, whose own kernel charge already counts it towards the device's totals:
/// the bytes count for the client alone (its committed, unreclaimable and resident totals),
/// whatever the limits, until this is dropped.
pub(crate) struct Lease {
    client: Arc<Client>,
    bytes: u64,
}

impl Lease {
    pub(crate) fn new(client: &Arc<Client>, bytes: u64) -> Self {
        for counter in [&client.committed, &client.unreclaimable, &client.resident] {
            counter.fetch_add(bytes, Ordering::AcqRel);
        }
        Self {
            client: client.clone(),
            bytes,
        }
    }
}

impl Drop for Lease {
    fn drop(&mut self) {
        for counter in [&self.client.committed, &self.client.unreclaimable, &self.client.resident] {
            sub(counter, self.bytes);
        }
    }
}
// SAFETY: See `Send`; shared access never changes `memcg`.
unsafe impl Sync for Client {}

impl Drop for Client {
    fn drop(&mut self) {
        // SAFETY: Drops the reference `asahi_memcg_get()` took in `Client::new()`.
        unsafe { asahi_memcg_put(self.memcg) };
    }
}

/// Runs `f` with the root memory cgroup as the one that pages populated in it are charged to:
/// device memory a client's ioctl allocates (objects that outlive the client and serve others)
/// is charged to no client's cgroup, as when a kernel thread allocates it.
pub(crate) fn device_memory<T>(f: impl FnOnce() -> T) -> T {
    // SAFETY: The root memory cgroup is never freed, and the previous cgroup is restored before
    // returning.
    let old = unsafe { asahi_memcg_enter(asahi_memcg_root()) };
    let result = f();
    // SAFETY: Restores what `asahi_memcg_enter()` replaced.
    unsafe { asahi_memcg_leave(old) };
    result
}

impl Client {
    pub(crate) fn new() -> Result<Arc<Self>> {
        Ok(Arc::new(
            Self {
                committed: AtomicU64::new(0),
                unreclaimable: AtomicU64::new(0),
                resident: AtomicU64::new(0),
                timestamp_window: AtomicU64::new(0),
                // SAFETY: Takes a reference to the current task's memory cgroup, which
                // `Drop` gives back.
                memcg: unsafe { asahi_memcg_get() },
            },
            GFP_KERNEL,
        )?)
    }

    /// Runs `f` with the client's memory cgroup as the one that pages populated in it are
    /// charged to, from any task.
    pub(crate) fn charging<T>(&self, f: impl FnOnce() -> T) -> T {
        // SAFETY: `memcg` stays referenced while `self` exists, and the previous cgroup is
        // restored before returning.
        let old = unsafe { asahi_memcg_enter(self.memcg) };
        let result = f();
        // SAFETY: Restores what `asahi_memcg_enter()` replaced.
        unsafe { asahi_memcg_leave(old) };
        result
    }

    pub(crate) fn committed(&self) -> u64 {
        self.committed.load(Ordering::Relaxed)
    }

    pub(crate) fn resident(&self) -> u64 {
        self.resident.load(Ordering::Relaxed)
    }

    /// Bytes of the firmware timestamp window this client holds.
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn timestamp_window(&self) -> u64 {
        self.timestamp_window.load(Ordering::Relaxed)
    }

    /// Takes `bytes` of the firmware timestamp window for `client` if its share stays within
    /// `limit` (which must not be 0); the returned [`WindowShare`] gives them back when dropped.
    /// Concurrent callers cannot overshoot.
    pub(crate) fn take_window(client: &Arc<Self>, bytes: u64, limit: u64) -> Option<WindowShare> {
        if limit == 0 || try_add_within(&client.timestamp_window, bytes, limit, None).is_err() {
            return None;
        }
        Some(WindowShare {
            client: client.clone(),
            bytes,
        })
    }
}

/// Bytes of the firmware timestamp window held by one bound buffer of a client.
pub(crate) struct WindowShare {
    client: Arc<Client>,
    bytes: u64,
}

impl Drop for WindowShare {
    fn drop(&mut self) {
        sub(&self.client.timestamp_window, self.bytes);
    }
}

/// The held bytes past which idle backing is evicted, for `total_ram` bytes of RAM and
/// `aurora.mem_limit_pct`: by default (0) half of RAM, the limit TTM sets on the system pages GPU
/// objects may hold before it swaps them out (`ttm_global_init()`, `ttm.pages_limit`); otherwise
/// that percentage of RAM, and none from 100 up.
pub(crate) fn held_ceiling(total_ram: u64, pct: u32) -> u64 {
    match pct {
        0 => total_ram / 2,
        pct => pct_of(total_ram, pct),
    }
}

/// The limits and the held-memory threshold the module parameters set for `total_ram` bytes of
/// RAM. `aurora.mem_limit_pct` (`mem_pct`) sets only where idle reclaim and eviction start: it
/// never refuses an allocation. `aurora.client_mem_limit_pct` (`client_pct`) is the opt-in
/// per-client limit, which does. A device limit on every object comes only from the
/// `gpu_mem_limit_pct` sysfs file.
fn configured(total_ram: u64, mem_pct: u32, client_pct: u32) -> (Limits, u64) {
    (limits_for(total_ram, 0, client_pct), held_ceiling(total_ram, mem_pct))
}

/// The limits on what idle reclaim never releases, for `total_ram` bytes of RAM:
/// `aurora.client_mem_limit_pct` (`client_pct`), if set, replaces the default per client.
fn unreclaimable_limits_for(total_ram: u64, client_pct: u32) -> Limits {
    let client_pct = match client_pct {
        0 => CLIENT_UNRECLAIMABLE_PCT,
        pct => pct,
    };
    limits_for(total_ram, UNRECLAIMABLE_PCT, client_pct)
}

/// Bytes of a user object reserved against the limits.
pub(crate) struct Commit {
    ledger: &'static Ledger,
    client: Arc<Client>,
    bytes: u64,
    /// Whether idle reclaim releases the object's backing.
    reclaimable: bool,
}

impl Drop for Commit {
    fn drop(&mut self) {
        self.ledger
            .release(&self.client, self.bytes, self.reclaimable);
    }
}

enum Kind {
    /// An object the DRM core created (a dma-buf import): charged to its exporter.
    None,
    /// A driver-owned object.
    Kernel(&'static Ledger),
    /// A user object, attributed to the process that created it.
    User {
        commit: Commit,
        mm: Option<ARef<Mm>>,
    },
}

/// The accounting state of one GEM object.
pub(crate) struct Charge {
    kind: Kind,
    bytes: u64,
    /// The bytes currently counted as held: all of them while the object's whole backing is
    /// held, fewer while only some of its pages are (CPU faults in revocable mappings).
    held: AtomicU64,
    /// Whether the bytes are currently counted as kept resident.
    kept: AtomicBool,
}

// SAFETY: `ARef<Mm>` may be dropped on any thread and the counters are atomic.
unsafe impl Send for Charge {}
// SAFETY: Shared access only touches atomics and the per-cpu RSS counters.
unsafe impl Sync for Charge {}

impl Charge {
    /// An object that is not counted: a dma-buf import, or a kernel object whose owner holds a
    /// user charge for it.
    pub(crate) fn none() -> Self {
        Self {
            kind: Kind::None,
            bytes: 0,
            held: AtomicU64::new(0),
            kept: AtomicBool::new(false),
        }
    }

    /// A kernel object of `bytes`.
    pub(crate) fn kernel(ledger: &'static Ledger, bytes: u64) -> Self {
        Self {
            kind: Kind::Kernel(ledger),
            bytes,
            held: AtomicU64::new(0),
            kept: AtomicBool::new(false),
        }
    }

    /// A user object admitted by `commit`, attributed to `mm` if there is one.
    pub(crate) fn user(commit: Commit, mm: Option<ARef<Mm>>) -> Self {
        let bytes = commit.bytes;
        let mm = if module_parameters::oom_attribution.value() != 0 {
            mm
        } else {
            None
        };
        Self {
            kind: Kind::User { commit, mm },
            bytes,
            held: AtomicU64::new(0),
            kept: AtomicBool::new(false),
        }
    }

    /// A user object attributed to the current process.
    pub(crate) fn user_current(commit: Commit) -> Self {
        let mm = kernel::current!().mm().map(|mm| ARef::from(&**mm));
        Self::user(commit, mm)
    }

    /// The bytes that populating the object for the GPU adds to held memory: those of a user
    /// object that are not held yet (CPU faults may have populated some of its pages before).
    /// Imports and user-memory objects never add any.
    pub(crate) fn adds_held(&self) -> u64 {
        match self.kind {
            Kind::User { .. } => self.bytes.saturating_sub(self.held.load(Ordering::Acquire)),
            _ => 0,
        }
    }

    /// Counts `bytes` more as held (`held`) or as no longer held.
    fn apply(&self, bytes: u64, held: bool) {
        match &self.kind {
            Kind::None => {}
            Kind::Kernel(ledger) => {
                if held {
                    ledger.kernel_resident.fetch_add(bytes, Ordering::AcqRel);
                } else {
                    sub(&ledger.kernel_resident, bytes);
                }
            }
            Kind::User { commit, mm } => {
                if held {
                    commit.client.resident.fetch_add(bytes, Ordering::AcqRel);
                    commit
                        .ledger
                        .user_resident
                        .fetch_add(bytes, Ordering::AcqRel);
                } else {
                    sub(&commit.client.resident, bytes);
                    sub(&commit.ledger.user_resident, bytes);
                }
                if let Some(mm) = mm {
                    let pages = isize::try_from(bytes / PAGE_SIZE as u64).unwrap_or(isize::MAX);
                    mm.add_rss_counter(RssCounter::Shmem, if held { pages } else { -pages });
                }
            }
        }
    }

    /// Moves a user object's charge to `to`, the client now using it: its committed bytes,
    /// within `to`'s limits, and its held bytes. The device totals and the process attribution
    /// stay as they are. A refusal fails with `ENOMEM` and leaves the charge where it was.
    /// Other kinds are attributed to no client and are left alone.
    pub(crate) fn transfer(&mut self, to: &Arc<Client>) -> Result {
        let bytes = self.bytes;
        let held = *self.held.get_mut();
        let Kind::User { commit, .. } = &mut self.kind else {
            return Ok(());
        };
        if Arc::ptr_eq(&commit.client, to) {
            return Ok(());
        }
        let ledger = commit.ledger;
        let reclaimable = commit.reclaimable;
        let unreclaimable_limit = ledger.unreclaimable_limits().client;
        try_add_within(&to.committed, bytes, ledger.limits().client, None)
            .map_err(|r| ledger.refuse(r, Budget::Committed, Operation::Transfer))?;
        if !reclaimable {
            try_add_within(&to.unreclaimable, bytes, unreclaimable_limit, None).map_err(|r| {
                sub(&to.committed, bytes);
                ledger.refuse(r, Budget::Unreclaimable, Operation::Transfer)
            })?;
        }
        if held != 0 {
            to.resident.fetch_add(held, Ordering::AcqRel);
            sub(&commit.client.resident, held);
        }
        sub(&commit.client.committed, bytes);
        if !reclaimable {
            sub(&commit.client.unreclaimable, bytes);
        }
        commit.client = to.clone();
        Ok(())
    }

    /// Records that all of the object's backing is now held (or none of it is).
    ///
    /// Idempotent: only a change of state is counted.
    pub(crate) fn set_held(&self, held: bool) {
        self.set_held_bytes(if held { self.bytes } else { 0 });
    }

    /// Records that `bytes` of the object's backing are now held, at most its size.
    ///
    /// Idempotent: only the difference to the bytes counted before is counted.
    pub(crate) fn set_held_bytes(&self, bytes: u64) {
        let bytes = bytes.min(self.bytes);
        let before = self.held.swap(bytes, Ordering::AcqRel);
        if bytes > before {
            self.apply(bytes - before, true);
        } else if before > bytes {
            self.apply(before - bytes, false);
        }
    }

    /// Records that userspace asked (or no longer asks) to keep the object resident. Only user
    /// objects are counted, in the device's total, which a transfer to another client leaves
    /// as it is.
    ///
    /// Idempotent: only a change of state is counted.
    pub(crate) fn set_kept(&self, kept: bool) {
        let Kind::User { commit, .. } = &self.kind else {
            return;
        };
        if self.kept.swap(kept, Ordering::AcqRel) == kept {
            return;
        }
        if kept {
            commit.ledger.user_kept.fetch_add(self.bytes, Ordering::AcqRel);
        } else {
            sub(&commit.ledger.user_kept, self.bytes);
        }
    }
}

impl Drop for Charge {
    fn drop(&mut self) {
        // Uncharge before `kind` (and with it the mm reference) is dropped.
        self.set_kept(false);
        self.set_held(false);
    }
}

#[kunit_tests(asahi_memacct)]
mod tests {
    use super::*;

    const GIB: u64 = 1 << 30;
    const MIB: u64 = 1 << 20;

    #[test]
    fn opt_in_limits_follow_ram() {
        let l = limits_for(8 * GIB, 67, 50);
        assert_eq!(l.device, 8 * GIB * 67 / 100);
        assert_eq!(l.client, 4 * GIB);
    }

    #[test]
    fn disabled_and_clamped_limits() {
        assert_eq!(limits_for(8 * GIB, 0, 0), Limits { device: 0, client: 0 });
        assert_eq!(limits_for(8 * GIB, 100, 0), Limits { device: 0, client: 0 });
        // A client limit above the device limit is clamped to it.
        let l = limits_for(8 * GIB, 25, 50);
        assert_eq!(l.client, l.device);
        // No client limit with a device limit means the device limit.
        let l = limits_for(8 * GIB, 50, 0);
        assert_eq!(l.client, 4 * GIB);
        // No device limit leaves the client limit alone.
        let l = limits_for(8 * GIB, 0, 25);
        assert_eq!(l, Limits { device: 0, client: 2 * GIB });
    }

    #[test]
    fn percentages_do_not_overflow() {
        let l = limits_for(u64::MAX, 99, 98);
        assert!(l.device > l.client);
        assert!(l.device <= u64::MAX / 100 * 99 + 99);
    }

    #[test]
    fn try_add_respects_limit_and_extra() {
        let c = AtomicU64::new(0);
        assert!(try_add_within(&c, 6, 10, None).is_ok());
        let refused = try_add_within(&c, 5, 10, None).unwrap_err();
        assert_eq!((refused.used, refused.bytes, refused.limit, refused.kernel), (6, 5, 10, None));
        assert!(try_add_within(&c, 4, 10, None).is_ok());
        assert_eq!(c.load(Ordering::Relaxed), 10);
        let d = AtomicU64::new(0);
        let refused = try_add_within(&d, 6, 10, Some(5)).unwrap_err();
        assert_eq!((refused.used, refused.kernel), (0, Some(5)));
        assert!(try_add_within(&d, 5, 10, Some(5)).is_ok());
        let e = AtomicU64::new(u64::MAX - 1);
        let refused = try_add_within(&e, 2, 0, None).unwrap_err();
        assert_eq!((refused.used, refused.limit), (u64::MAX - 1, 0));
        assert!(try_add_within(&e, 1, 0, None).is_ok());
    }

    static ADMIT: Ledger = Ledger::new();

    #[test]
    fn admission_reserves_and_releases() -> Result {
        ADMIT.set_limits(Limits { device: 100 * MIB, client: 60 * MIB });
        let a = Client::new()?;
        let b = Client::new()?;
        let c = Client::new()?;
        let a1 = ADMIT.admit(&a, 40 * MIB)?;
        // The client limit refuses a's second 40 MiB; nothing stays reserved.
        assert!(ADMIT.admit(&a, 40 * MIB).is_err());
        assert_eq!(a.committed(), 40 * MIB);
        assert_eq!(ADMIT.user_committed.load(Ordering::Relaxed), 40 * MIB);
        let b1 = ADMIT.admit(&b, 50 * MIB)?;
        // The device limit refuses c's 20 MiB and rolls back c's reservation.
        assert!(ADMIT.admit(&c, 20 * MIB).is_err());
        assert_eq!(c.committed(), 0);
        assert_eq!(ADMIT.user_committed.load(Ordering::Relaxed), 90 * MIB);
        assert_eq!(ADMIT.refused.load(Ordering::Relaxed), 2);
        drop(a1);
        assert_eq!(a.committed(), 0);
        let c1 = ADMIT.admit(&c, 20 * MIB)?;
        drop((b1, c1));
        assert_eq!(b.committed(), 0);
        assert_eq!(c.committed(), 0);
        assert_eq!(ADMIT.user_committed.load(Ordering::Relaxed), 0);
        Ok(())
    }

    static QUEUE: Ledger = Ledger::new();

    #[test]
    fn queue_objects_are_charged_to_their_client_and_released_once() -> Result {
        QUEUE.set_limits(Limits { device: 64 * MIB, client: 32 * MIB });
        let a = Client::new()?;
        let b = Client::new()?;
        // A queue's kernel objects are charged whatever the limits, like memory that already
        // exists. a is past its own limit afterwards.
        let ring = Charge::user(QUEUE.commit_kernel(&a, 24 * MIB), None);
        ring.set_held(true);
        let state = Charge::user(QUEUE.commit_kernel(&a, 16 * MIB), None);
        state.set_held(true);
        assert_eq!((a.committed(), a.resident()), (40 * MIB, 40 * MIB));
        assert_eq!(QUEUE.kernel_resident.load(Ordering::Relaxed), 0);
        // Idle reclaim never releases them.
        assert_eq!(QUEUE.user_unreclaimable.load(Ordering::Relaxed), 40 * MIB);
        // They count against the client's and the device's limits for its next objects.
        assert_eq!(QUEUE.admit(&a, MIB).err(), Some(ENOMEM));
        assert_eq!(QUEUE.admit(&b, 32 * MIB).err(), Some(ENOMEM));
        let b1 = QUEUE.admit(&b, 24 * MIB)?;
        // The client's file goes while the firmware still holds the objects: the charges stay
        // until the objects are freed, and each is released once.
        drop(a);
        assert_eq!(QUEUE.user_resident.load(Ordering::Relaxed), 40 * MIB);
        drop(ring);
        assert_eq!(QUEUE.user_committed.load(Ordering::Relaxed), 40 * MIB);
        drop(state);
        drop(b1);
        assert_eq!(QUEUE.user_committed.load(Ordering::Relaxed), 0);
        assert_eq!(QUEUE.user_resident.load(Ordering::Relaxed), 0);
        assert_eq!(QUEUE.user_unreclaimable.load(Ordering::Relaxed), 0);
        Ok(())
    }

    static UNRECLAIMABLE: Ledger = Ledger::new();

    #[test]
    fn unreclaimable_memory_is_bounded_by_default() -> Result {
        let default = unreclaimable_limits_for(8 * GIB, 0);
        assert_eq!(default, Limits { device: 8 * GIB * 67 / 100, client: 4 * GIB });
        // The per-client parameter moves it, within the device's share.
        assert_eq!(unreclaimable_limits_for(8 * GIB, 25).client, 2 * GIB);
        assert_eq!(unreclaimable_limits_for(8 * GIB, 100).client, default.device);
        // As configured by default: no limit on what idle reclaim releases.
        let (limits, _) = configured(8 * GIB, 0, 0);
        UNRECLAIMABLE.set_limits(limits);
        UNRECLAIMABLE.set_unreclaimable_limits(default);
        let a = Client::new()?;
        let idle = UNRECLAIMABLE.admit_reclaimable(&a, 7 * GIB)?;
        let more = UNRECLAIMABLE.admit_reclaimable(&a, GIB)?;
        assert_eq!(UNRECLAIMABLE.refused.load(Ordering::Relaxed), 0);
        // The rest of a client's memory has its own share, which those did not use up.
        let pinned = UNRECLAIMABLE.admit(&a, 4 * GIB)?;
        assert_eq!(UNRECLAIMABLE.admit(&a, 4096).err(), Some(ENOMEM));
        let mut usage = Usage::new(&UNRECLAIMABLE, a.clone());
        assert_eq!(usage.try_add(4096), Err(ENOMEM));
        assert_eq!(a.committed(), 12 * GIB);
        // Other clients stay within the device's share, together with kernel objects.
        let b = Client::new()?;
        let kernel = Charge::kernel(&UNRECLAIMABLE, GIB);
        kernel.set_held(true);
        assert_eq!(UNRECLAIMABLE.admit(&b, GIB).err(), Some(ENOMEM));
        assert_eq!(b.committed(), 0);
        drop(kernel);
        let shared = UNRECLAIMABLE.admit(&b, GIB)?;
        // A charge moves to another client within that client's share only.
        let mut moving = Charge::user(pinned, None);
        let before = UNRECLAIMABLE.refused.load(Ordering::Relaxed);
        assert_eq!(moving.transfer(&b), Err(ENOMEM));
        assert_eq!(UNRECLAIMABLE.refused.load(Ordering::Relaxed), before + 1);
        assert_eq!(b.committed(), GIB);
        drop(shared);
        moving.transfer(&b)?;
        let again = UNRECLAIMABLE.admit(&a, MIB)?;
        assert_eq!(UNRECLAIMABLE.admit(&b, MIB).err(), Some(ENOMEM));
        drop((idle, more, moving, again, usage));
        for counter in [
            &a.committed,
            &a.unreclaimable,
            &b.committed,
            &b.unreclaimable,
            &UNRECLAIMABLE.user_committed,
            &UNRECLAIMABLE.user_unreclaimable,
        ] {
            assert_eq!(counter.load(Ordering::Relaxed), 0);
        }
        Ok(())
    }

    #[test]
    fn device_memory_is_charged_to_the_root_cgroup() -> Result {
        let a = Client::new()?;
        // Inside a client's scope too: device memory goes to the root cgroup, and both scopes
        // are restored.
        let active = a.charging(|| device_memory(|| {
            // SAFETY: Reads the active memory cgroup by replacing it and at once restoring it.
            let active = unsafe { asahi_memcg_enter(core::ptr::null_mut()) };
            // SAFETY: Restores it.
            unsafe { asahi_memcg_leave(active) };
            active
        }));
        // SAFETY: As above. Without memory cgroups the root, like the active one, is null.
        assert_eq!(active, unsafe { asahi_memcg_root() });
        // SAFETY: As above.
        let old = unsafe { asahi_memcg_enter(core::ptr::null_mut()) };
        // SAFETY: Restores it.
        unsafe { asahi_memcg_leave(old) };
        assert!(old.is_null());
        Ok(())
    }

    #[test]
    fn exported_limits_follow_idle_reclaim() {
        static EXPORTED: Ledger = Ledger::new();
        let none = Limits { device: 0, client: 0 };
        let default = unreclaimable_limits_for(8 * GIB, 0);
        EXPORTED.set_unreclaimable_limits(default);
        assert_eq!(EXPORTED.exported_limits(true), none);
        assert_eq!(EXPORTED.exported_limits(false), default);
        // Opt-in limits apply to both; the smaller limit is the one that refuses.
        EXPORTED.set_limits(Limits { device: 0, client: 2 * GIB });
        assert_eq!(EXPORTED.exported_limits(true).client, 2 * GIB);
        assert_eq!(EXPORTED.exported_limits(false).client, 2 * GIB);
        EXPORTED.set_limits(Limits { device: 7 * GIB, client: 7 * GIB });
        assert_eq!(EXPORTED.exported_limits(false), default);
        EXPORTED.set_unreclaimable_limits(none);
        assert_eq!(EXPORTED.exported_limits(false).device, 7 * GIB);
    }

    #[test]
    fn unreclaimable_headroom_tracks_tightest_limits() -> Result {
        static HEADROOM: Ledger = Ledger::new();
        let a = Client::new()?;
        let b = Client::new()?;
        assert_eq!(HEADROOM.unreclaimable_headroom(Some(&a)), Headroom::default());

        let default = unreclaimable_limits_for(8 * GIB, 0);
        HEADROOM.set_unreclaimable_limits(default);
        assert_eq!(
            HEADROOM.unreclaimable_headroom(Some(&a)),
            Headroom {
                device: Some((default.device, default.device)),
                client: Some((default.client, default.client)),
            }
        );

        let a1 = HEADROOM.admit(&a, GIB)?;
        let kernel = Charge::kernel(&HEADROOM, 512 * MIB);
        kernel.set_held(true);
        assert_eq!(
            HEADROOM.unreclaimable_headroom(Some(&a)),
            Headroom {
                device: Some((default.device - GIB - 512 * MIB, default.device)),
                client: Some((default.client - GIB, default.client)),
            }
        );
        // Without a client, only the device constraint is reported.
        assert_eq!(
            HEADROOM.unreclaimable_headroom(None),
            Headroom {
                device: Some((default.device - GIB - 512 * MIB, default.device)),
                client: None,
            }
        );
        // Tighter opt-in limits win over the default unreclaimable limits.
        let b_reclaim = HEADROOM.admit_reclaimable(&b, 2 * GIB)?;
        HEADROOM.set_limits(Limits {
            device: 4 * GIB,
            client: 3 * GIB,
        });
        assert_eq!(
            HEADROOM.unreclaimable_headroom(Some(&b)),
            Headroom {
                device: Some((4 * GIB - 3 * GIB - 512 * MIB, 4 * GIB)),
                client: Some((GIB, 3 * GIB)),
            }
        );
        drop((a1, b_reclaim, kernel));
        Ok(())
    }

    #[test]
    fn mem_limit_pct_moves_the_threshold_and_never_refuses() {
        // An explicit percentage moves where reclaim starts and sets no refusing limit.
        let (limits, held) = configured(48 * GIB, 25, 0);
        assert_eq!(held, 12 * GIB);
        assert_eq!(limits, Limits { device: 0, client: 0 });
        // Admission past the threshold is never refused for it.
        CONFIGURED.set_limits(limits);
        CONFIGURED.held_limit.store(held, Ordering::Relaxed);
        let a = Client::new().unwrap();
        let big = CONFIGURED.admit(&a, 16 * GIB).unwrap();
        let mut asked = 0;
        CONFIGURED.populate(16 * GIB, |over| asked = over, || Ok(())).unwrap();
        assert_eq!(asked, 4 * GIB);
        assert_eq!(CONFIGURED.refused.load(Ordering::Relaxed), 0);
        drop(big);
        // The per-client limit stays the one that refuses, and is opt-in.
        let (limits, held) = configured(48 * GIB, 0, 50);
        assert_eq!(limits, Limits { device: 0, client: 24 * GIB });
        assert_eq!(held, 24 * GIB);
    }

    static CONFIGURED: Ledger = Ledger::new();

    #[test]
    fn the_held_ceiling_is_half_of_ram_by_default() {
        for gib in [8u64, 16, 24, 48, 64] {
            assert_eq!(held_ceiling(gib * GIB, 0), gib * GIB / 2);
            assert_eq!(held_ceiling(gib * GIB, 25), gib * GIB / 4);
            assert_eq!(held_ceiling(gib * GIB, 100), 0);
        }
    }

    static CEILING: Ledger = Ledger::new();

    #[test]
    fn past_the_ceiling_idle_backing_is_evicted_and_population_proceeds() -> Result {
        CEILING.held_limit.store(64 * MIB, Ordering::Relaxed);
        let a = Client::new()?;
        let idle = Charge::user(CEILING.admit(&a, 32 * MIB)?, None);
        idle.set_held(true);
        let kernel = Charge::kernel(&CEILING, 8 * MIB);
        kernel.set_held(true);
        // Within the ceiling: nothing is evicted.
        assert_eq!(CEILING.populate(24 * MIB, |_| panic!("evicted within the ceiling"), || Ok(1))?, 1);
        // Past it, the excess is asked of idle backing, which releases it, and population runs.
        let mut idle = Some(idle);
        let mut asked = 0;
        CEILING.populate(40 * MIB, |over| {
            asked = over;
            drop(idle.take());
        }, || Ok(()))?;
        assert_eq!(asked, 16 * MIB);
        assert!(idle.is_none());
        // With nothing idle to evict, population still runs.
        let mut ran = false;
        CEILING.populate(128 * MIB, |_| {}, || { ran = true; Ok(()) })?;
        assert!(ran);
        // Only population's own failure (a mayfail ENOMEM) fails it, and it is not a refusal.
        assert_eq!(CEILING.populate(128 * MIB, |_| {}, || Err::<(), _>(ENOMEM)), Err(ENOMEM));
        assert_eq!(CEILING.populate(MIB, |_| panic!(), || Err::<(), _>(ENOMEM)), Err(ENOMEM));
        assert_eq!(CEILING.refused.load(Ordering::Relaxed), 0);
        // No ceiling: nothing is ever evicted.
        CEILING.held_limit.store(0, Ordering::Relaxed);
        CEILING.populate(u64::MAX, |_| panic!("evicted without a ceiling"), || Ok(()))?;
        drop(kernel);
        Ok(())
    }

    #[test]
    fn charging_restores_the_memory_cgroup() -> Result {
        let a = Client::new()?;
        // Nested scopes restore what they replaced; a kernel thread's is none.
        let inner = a.charging(|| a.charging(|| 7));
        assert_eq!(inner, 7);
        // SAFETY: Replaces and at once restores the current task's active memory cgroup.
        let old = unsafe { asahi_memcg_enter(core::ptr::null_mut()) };
        // SAFETY: Restores it.
        unsafe { asahi_memcg_leave(old) };
        assert!(old.is_null());
        Ok(())
    }

    #[test]
    fn only_the_unheld_part_of_user_objects_adds_held_memory() -> Result {
        let a = Client::new()?;
        let user = Charge::user(UNHELD.admit(&a, MIB)?, None);
        assert_eq!(user.adds_held(), MIB);
        // Pages that CPU faults populated are held already.
        user.set_held_bytes(MIB / 4);
        assert_eq!(user.adds_held(), MIB * 3 / 4);
        user.set_held(true);
        assert_eq!(user.adds_held(), 0);
        assert_eq!(Charge::none().adds_held(), 0);
        assert_eq!(Charge::kernel(&UNHELD, MIB).adds_held(), 0);
        Ok(())
    }

    static UNHELD: Ledger = Ledger::new();

    static LEASED: Ledger = Ledger::new();

    #[test]
    fn a_lease_counts_for_its_client_only() -> Result {
        // A pooled object: its kernel charge counts it for the device, the lease for its holder.
        LEASED.set_limits(Limits { device: 2 * MIB, client: 0 });
        let a = Client::new()?;
        let pooled = Charge::kernel(&LEASED, MIB);
        pooled.set_held(true);
        let lease = Lease::new(&a, MIB);
        assert_eq!((a.committed(), a.resident(), a.unreclaimable.load(Ordering::Relaxed)), (MIB, MIB, MIB));
        assert_eq!(LEASED.user_committed.load(Ordering::Relaxed), 0);
        assert_eq!(LEASED.user_resident.load(Ordering::Relaxed), 0);
        // Counted once for the device: another MiB still fits its 2 MiB limit.
        let more = LEASED.admit(&a, MIB)?;
        assert_eq!(LEASED.admit(&a, 1).err(), Some(ENOMEM));
        drop((more, lease, pooled));
        assert_eq!((a.committed(), a.resident(), a.unreclaimable.load(Ordering::Relaxed)), (0, 0, 0));
        Ok(())
    }

    #[test]
    fn pool_pages_are_charged_to_the_root_cgroup() -> Result {
        let a = Client::new()?;
        // A pooled object populated in a client's ioctl: its pages go to the root cgroup,
        // and both scopes are restored.
        let active = a.charging(|| device_memory(|| {
            // SAFETY: Reads the active memory cgroup by replacing it and at once restoring it.
            let active = unsafe { asahi_memcg_enter(core::ptr::null_mut()) };
            // SAFETY: Restores it.
            unsafe { asahi_memcg_leave(active) };
            active
        }));
        // SAFETY: As above. Without memory cgroups the root, like the active one, is null.
        assert_eq!(active, unsafe { asahi_memcg_root() });
        // SAFETY: As above.
        let old = unsafe { asahi_memcg_enter(core::ptr::null_mut()) };
        // SAFETY: Restores it.
        unsafe { asahi_memcg_leave(old) };
        assert!(old.is_null());
        Ok(())
    }

    static KERNEL: Ledger = Ledger::new();

    #[test]
    fn kernel_objects_count_against_the_device_limit() -> Result {
        KERNEL.set_limits(Limits { device: 64 * MIB, client: 64 * MIB });
        let k = Charge::kernel(&KERNEL, 48 * MIB);
        k.set_held(true);
        let a = Client::new()?;
        assert!(KERNEL.admit(&a, 32 * MIB).is_err());
        let c = KERNEL.admit(&a, 16 * MIB)?;
        drop(k);
        assert_eq!(KERNEL.kernel_resident.load(Ordering::Relaxed), 0);
        drop(c);
        Ok(())
    }

    static HELD: Ledger = Ledger::new();

    #[test]
    fn held_transitions_are_idempotent() -> Result {
        HELD.set_limits(Limits { device: 0, client: 0 });
        let a = Client::new()?;
        let charge = Charge::user(HELD.admit(&a, 8 * MIB)?, None);
        assert_eq!(charge.held.load(Ordering::Relaxed), 0);
        charge.set_held(true);
        charge.set_held(true);
        assert_eq!(a.resident(), 8 * MIB);
        assert_eq!(HELD.user_resident.load(Ordering::Relaxed), 8 * MIB);
        charge.set_held(false);
        charge.set_held(false);
        assert_eq!(a.resident(), 0);
        charge.set_held(true);
        // Dropping a held object uncharges it and returns its commit.
        drop(charge);
        assert_eq!(a.resident(), 0);
        assert_eq!(a.committed(), 0);
        assert_eq!(HELD.user_resident.load(Ordering::Relaxed), 0);
        assert_eq!(HELD.user_committed.load(Ordering::Relaxed), 0);
        Ok(())
    }

    static MOVE: Ledger = Ledger::new();

    #[test]
    fn a_transfer_moves_the_charge_once() -> Result {
        MOVE.set_limits(Limits { device: 100 * MIB, client: 60 * MIB });
        let a = Client::new()?;
        let b = Client::new()?;
        let mut charge = Charge::user(MOVE.admit(&a, 40 * MIB)?, None);
        charge.set_held(true);
        let other = MOVE.admit(&b, 30 * MIB)?;
        // b is within 60 MiB only without the 40 MiB: refused, and nothing moved.
        assert_eq!(charge.transfer(&b), Err(ENOMEM));
        assert_eq!(MOVE.refused.load(Ordering::Relaxed), 1);
        assert_eq!((a.committed(), a.resident(), b.committed()), (40 * MIB, 40 * MIB, 30 * MIB));
        drop(other);
        charge.transfer(&b)?;
        assert_eq!((a.committed(), a.resident()), (0, 0));
        assert_eq!((b.committed(), b.resident()), (40 * MIB, 40 * MIB));
        // The device counts the bytes once, before and after the move.
        assert_eq!(MOVE.user_committed.load(Ordering::Relaxed), 40 * MIB);
        assert_eq!(MOVE.user_resident.load(Ordering::Relaxed), 40 * MIB);
        assert_eq!(MOVE.kernel_resident.load(Ordering::Relaxed), 0);
        // Moving to the current client changes nothing; dropping uncharges the new client.
        charge.transfer(&b)?;
        drop(charge);
        assert_eq!((b.committed(), b.resident()), (0, 0));
        assert_eq!(MOVE.user_committed.load(Ordering::Relaxed), 0);
        assert_eq!(MOVE.user_resident.load(Ordering::Relaxed), 0);
        Ok(())
    }

    static KEPT: Ledger = Ledger::new();

    #[test]
    fn kept_bytes_follow_the_object() -> Result {
        KEPT.set_limits(Limits { device: 0, client: 0 });
        let a = Client::new()?;
        let b = Client::new()?;
        let mut charge = Charge::user(KEPT.admit(&a, 8 * MIB)?, None);
        charge.set_kept(true);
        charge.set_kept(true);
        assert_eq!(KEPT.user_kept.load(Ordering::Relaxed), 8 * MIB);
        charge.set_kept(false);
        assert_eq!(KEPT.user_kept.load(Ordering::Relaxed), 0);
        charge.set_kept(true);
        // A move to another client leaves the device's count as it is.
        charge.transfer(&b)?;
        assert_eq!(KEPT.user_kept.load(Ordering::Relaxed), 8 * MIB);
        // Freeing a kept object stops counting it.
        drop(charge);
        assert_eq!(KEPT.user_kept.load(Ordering::Relaxed), 0);
        // Kernel objects and imports are never counted as kept.
        let k = Charge::kernel(&KEPT, MIB);
        k.set_kept(true);
        let i = Charge::none();
        i.set_kept(true);
        assert_eq!(KEPT.user_kept.load(Ordering::Relaxed), 0);
        Ok(())
    }

    static PART: Ledger = Ledger::new();

    #[test]
    fn some_pages_are_charged_as_they_are_held() -> Result {
        const PAGE: u64 = PAGE_SIZE as u64;
        PART.set_limits(Limits { device: 0, client: 0 });
        let a = Client::new()?;
        let charge = Charge::user(PART.admit(&a, 8 * PAGE)?, None);
        // Pages held one by one, as CPU faults in a revocable mapping hold them.
        charge.set_held_bytes(PAGE);
        charge.set_held_bytes(2 * PAGE);
        assert_eq!(a.resident(), 2 * PAGE);
        assert_eq!(PART.user_resident.load(Ordering::Relaxed), 2 * PAGE);
        // All of the backing, then some of it again; never more than the object's size.
        charge.set_held(true);
        assert_eq!(a.resident(), 8 * PAGE);
        charge.set_held_bytes(16 * PAGE);
        assert_eq!(a.resident(), 8 * PAGE);
        charge.set_held_bytes(3 * PAGE);
        assert_eq!(a.resident(), 3 * PAGE);
        charge.set_held_bytes(3 * PAGE);
        assert_eq!(PART.user_resident.load(Ordering::Relaxed), 3 * PAGE);
        // Freeing the object uncharges what it held.
        drop(charge);
        assert_eq!(a.resident(), 0);
        assert_eq!(PART.user_resident.load(Ordering::Relaxed), 0);
        Ok(())
    }

    static USAGE: Ledger = Ledger::new();

    #[test]
    fn usage_grows_within_the_limits_and_is_released_whole() -> Result {
        USAGE.set_limits(Limits { device: 100 * MIB, client: 60 * MIB });
        let a = Client::new()?;
        let mut usage = Usage::new(&USAGE, a.clone());
        // Memory that already exists is counted whatever the limits.
        usage.add(16 * MIB);
        usage.try_add(40 * MIB)?;
        // 4 MiB are left under a's limit: refused, and nothing more is counted.
        assert_eq!(usage.try_add(8 * MIB), Err(ENOMEM));
        assert_eq!((a.committed(), a.resident()), (56 * MIB, 56 * MIB));
        assert_eq!(USAGE.refused.load(Ordering::Relaxed), 1);
        assert_eq!(USAGE.user_resident.load(Ordering::Relaxed), 56 * MIB);
        // The bytes count against the device limit for other clients as well.
        let b = Client::new()?;
        assert!(USAGE.admit(&b, 50 * MIB).is_err());
        let b1 = USAGE.admit(&b, 44 * MIB)?;
        // Dropping releases everything it charged.
        drop(usage);
        assert_eq!((a.committed(), a.resident()), (0, 0));
        assert_eq!(USAGE.user_committed.load(Ordering::Relaxed), 44 * MIB);
        assert_eq!(USAGE.user_resident.load(Ordering::Relaxed), 0);
        drop(b1);
        assert_eq!(USAGE.user_committed.load(Ordering::Relaxed), 0);
        Ok(())
    }

    #[test]
    fn imports_are_not_counted() {
        let charge = Charge::none();
        charge.set_held(true);
        assert_eq!(charge.held.load(Ordering::Relaxed), 0);
        drop(charge);
    }

    static MM: Ledger = Ledger::new();

    // `mm_alloc()` is only exported to modules in the KUnit namespace.
    #[cfg(not(MODULE))]
    #[test]
    fn held_pages_are_charged_to_the_creating_mm() -> Result {
        MM.set_limits(Limits { device: 0, client: 0 });
        // SAFETY: `mm_alloc()` returns a new mm with one user and one count, or NULL.
        let raw = unsafe { kernel::bindings::mm_alloc() };
        if raw.is_null() {
            return Err(ENOMEM);
        }
        // SAFETY: `raw` is a live mm until the `mmput()` below.
        let mm = ARef::<Mm>::from(unsafe { Mm::from_raw(raw) });
        let a = Client::new()?;
        let charge = Charge::user(MM.admit(&a, 4 * PAGE_SIZE as u64)?, Some(mm.clone()));
        assert_eq!(mm.rss_counter(RssCounter::Shmem), 0);
        charge.set_held(true);
        assert_eq!(mm.rss_counter(RssCounter::Shmem), 4);
        assert_eq!(mm.rss_counter(RssCounter::Anon), 0);
        charge.set_held(false);
        assert_eq!(mm.rss_counter(RssCounter::Shmem), 0);
        charge.set_held(true);
        // Freeing a held object uncharges it before dropping its mm reference.
        drop(charge);
        assert_eq!(mm.rss_counter(RssCounter::Shmem), 0);
        drop(mm);
        // SAFETY: Drops the user reference `mm_alloc()` returned. `__mmdrop()` then
        // checks that every RSS counter is back to zero.
        unsafe { kernel::bindings::mmput(raw) };
        Ok(())
    }
}

#[kernel::macros::kunit_tests(asahi_gem_memory_limits)]
mod exported_limits_tests {
    use super::*;

    #[test]
    fn exported_capacities_match_admission() {
        let ledger = Ledger::new();
        assert_eq!(ledger.limits(), Limits { device: 0, client: 0 });
        let limits = limits_for(8 << 30, 67, 50);
        ledger.set_limits(limits);
        assert_eq!(ledger.limits(), limits);
        assert!(limits.client < limits.device);
        assert_eq!(limits.client, 4 << 30);
    }
}
