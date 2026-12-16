// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! G17 GPU support.
//!
//! G17 GPUs run their firmware on two coprocessor instances, the primary and the secondary
//! [`Role`]. Each has its own CPU control registers, RTKit mailbox, crash log buffer and kernel
//! page table root, and both share the UAT, the TTBAT and the firmware data structures that the
//! driver allocates at boot (see [`initdata`]).
//!
//! The firmware notifies the host of new records in its event and trace rings with a message on
//! either coprocessor; the event worker drains them.
//!
//! # Locking
//!
//! `Shared::state` is the device lock. It serializes binding, recovery, the event worker and all
//! firmware-shared state that has no narrower owner. Steady-state compute publication into a
//! bound queue takes only that queue's cell lock and the port's locks ([`port`]), reached under
//! a preparation lease. Completions are signalled after dropping the device lock. Lock order:
//! `Shared::state` -> compute queue cell (one at a time) -> port locks -> availability domains;
//! `Shared::state` -> UAT shared state -> VM exec lock -> GEM reservation. `RoleState::ack`
//! nests inside nothing. Capacity waits block on an availability domain signalled by the
//! release that provides the capacity, never on a sleep.

pub(crate) mod availability;
mod buffer;
mod calibration;
mod channel;
pub(crate) mod command;
pub(crate) use command::Attachments;
// M5 render encodings, reached only once the M5 render runtime is wired.
#[allow(dead_code)]
mod render_resources;
mod completion;
pub(crate) mod context;
mod data_segment;
mod dependency;
pub(crate) mod sync_input;
pub(crate) mod exec_share;
pub(crate) mod sync_output;
mod trace;
#[cfg(CONFIG_DRM_ASAHI_G15)]
pub(crate) use dependency::inherited_error;
mod capacity;
mod event;
pub(crate) mod feed;
mod fence;
mod freelist;
pub(crate) mod fw;
pub(crate) mod hazard;
mod pairs;
mod ids;
mod initdata;
mod job;
mod kick;
mod object;
mod port;
pub(crate) mod power;
mod preparation;
mod qos;
mod queue;
mod recovery;
mod replay;
mod reports;
mod runtime;
mod sleep;
pub(crate) use sleep::power_for_probe;
pub(crate) mod stats;
pub(crate) mod status;
mod teardown;
pub(crate) mod telemetry;
mod thermal;
mod timeout;
mod traversal;
mod validation;

use core::any::Any;
use core::ops::Range;
use core::sync::atomic::{
    AtomicBool,
    AtomicU32,
    AtomicU64,
    Ordering, //
};

use kernel::{
    c_str,
    device::{self, Core},
    drm::gem::shmem,
    impl_has_delayed_work, impl_has_hr_timer, impl_has_work,
    io::{
        IoBase,
        IoSysMap,
        Region, //
    },
    new_delayed_work, new_mutex, new_work, platform,
    prelude::*,
    soc::apple::rtkit,
    sync::{
        aref::ARef,
        Arc,
        ArcBorrow,
        Mutex, //
    },
    time::{
        delay::fsleep,
        hrtimer::{
            ArcHrTimerHandle, HrTimer, HrTimerCallback, HrTimerCallbackContext, HrTimerPointer,
            HrTimerRestart, RelativeMode,
        },
        msecs_to_jiffies,
        Delta,
        Monotonic, //
    },
    types::{ForeignOwnable, Opaque},
    uapi,
    workqueue::{
        self,
        DelayedWork,
        Work,
        WorkItem, //
    },
};

use crate::driver::{
    AsahiDevRef,
    AsahiDrmDevice, //
};
use crate::gem::AsahiObject;
use crate::{
    alloc,
    gem,
    gpu,
    hw,
    mmu,
    regs, //
};

use object::{
    CpuMap,
    KernelObject,
    Placement, //
};

/// Expected identification of a G17 GPU.
/// One monotonic domain for recovery grace, idle effort, pool retention and
/// control-ring retirement.
pub(crate) fn now_ns() -> u64 {
    <kernel::time::Monotonic as kernel::time::ClockSource>::ktime_get() as u64
}

pub(crate) struct Identity {
    /// GPU family field of the ID register.
    pub(crate) family: u8,
    /// GPU variant field of the ID register.
    pub(crate) variant: u8,
    /// Number of GPU dies.
    pub(crate) num_dies: u32,
    /// GPU variant reported to userspace.
    pub(crate) gpu_variant: hw::GpuVariant,
    /// Shader core generation reported to userspace.
    pub(crate) usc_generation: u32,
    /// Hardware abstraction generation reported to userspace.
    pub(crate) hal_generation: u32,
}

/// A buffer that the firmware expects at a fixed address of the kernel lower root.
pub(crate) struct FixedBuffer {
    /// GPU address.
    pub(crate) va: u64,
    /// Size in bytes.
    pub(crate) size: usize,
}

/// Firmware protocol of a G17 GPU.
#[derive(Copy, Clone, PartialEq, Eq)]
pub(crate) enum FirmwareProfile {
    /// The firmware publishes its kernel roots and the driver owns the page tables (A18 Pro,
    /// M4 Pro).
    PublishedRoots,
    /// The M5 firmware on bare metal: both roles publish their kernel roots
    /// ([`mmu::UatFirmware::PublishedRoots`]) and the driver owns the page tables.
    M5PublishedRoots,
}

/// Hardware preparation performed in [`Gpu::boot_m5`] right after mirroring the secondary UAT
/// root and before publishing InitData.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum M5Preparation {
    /// J813 (T8142): start control was set before coprocessor boot and gating cleared after;
    /// publish the firmware log buffers in secondary-then-primary order.
    J813LogBuffers,
    /// A G17 SoC with a fabric bridge (T8140 / G17P): no M5 start-control register at SGX+0xe90000;
    /// enable dynamic core power gating as on the 26.6.2 graph.
    FabricBridgeGating,
    /// M5 Pro/Max/Ultra (T6050): set the M5 start control and enable dynamic core power gating.
    StartControlAndGating,
}

impl Config {
    /// The fixed parameter-buffer metrics buffer of a 26A428 or 25G83 graph.
    pub(crate) fn pm_metrics(&self) -> Result<&FixedBuffer> {
        self.pm_metrics.as_ref().ok_or(EINVAL)
    }

    const fn m5_preparation(&self) -> M5Preparation {
        if self.chip_id == 0x8142 {
            M5Preparation::J813LogBuffers
        } else if self.fabric_bridge {
            M5Preparation::FabricBridgeGating
        } else {
            M5Preparation::StartControlAndGating
        }
    }

    /// The performance tables of a 26A428 or 25G83 graph.
    pub(crate) fn perf(&self) -> Result<&'static fw::initdata::PerfConfig> {
        self.perf.ok_or(EINVAL)
    }

    /// Region C of a 26A428 or 25G83 graph.
    pub(crate) fn region_c(&self) -> Result<&'static fw::initdata::RegionCConfig> {
        self.region_c.ok_or(EINVAL)
    }

    /// Whether a 25G83-graph configuration requires loader calibration from DT
    /// (no static power ceiling or leakage fallback).
    pub(crate) const fn requires_calibration(&self) -> bool {
        match self.chip {
            Some(chip) => !chip.has_static_power(),
            None => true,
        }
    }
}

impl FirmwareProfile {
    /// The M5 firmware's protocol (26A428 InitData graph, queues and submission).
    pub(crate) const fn is_m5(self) -> bool {
        matches!(self, Self::M5PublishedRoots)
    }
}

/// Static configuration of a SoC with a G17 GPU.
pub(crate) struct Config {
    /// SoC identifier.
    pub(crate) chip_id: u32,
    /// Expected GPU identification.
    pub(crate) identity: Identity,
    /// Input address bits translated by each UAT root.
    pub(crate) uat_ias: u32,
    /// Output (physical) address bits of the UAT.
    pub(crate) uat_oas: u32,
    /// Offset of the secondary coprocessor's kernel root in the `pagetables` region; `None` for
    /// a single-instance firmware.
    pub(crate) secondary_root_offset: Option<u64>,
    /// Where the coprocessors' crash log buffers live.
    pub(crate) crash_buffers: CrashBuffers,
    /// Firmware protocol.
    pub(crate) profile: FirmwareProfile,
    /// Parameter buffer page metrics shared with the firmware; `None` where the firmware graph
    /// places its own (M5).
    pub(crate) pm_metrics: Option<FixedBuffer>,
    /// Register windows the firmware maps through the hardware data.
    pub(crate) windows: &'static [fw::initdata::RegisterWindow],
    /// Register-map slots that are reserved but have no window.
    pub(crate) reserved_slots: &'static [usize],
    /// Per-SoC parts of the performance tables; `None` where the firmware graph has its own
    /// (M5, [`fw::m5::initdata`]).
    pub(crate) perf: Option<&'static fw::initdata::PerfConfig>,
    /// Number of operating points the device tree lists.
    pub(crate) opps: usize,
    /// UAT policy where it differs from the A18 Pro's.
    pub(crate) uat_quirks: mmu::UatQuirks,
    /// Snapshot the firmware root's own top-level entries after the firmware booted, clear the
    /// others and confirm the snapshot after building (A18 Pro). Otherwise the root is used as
    /// the firmware left it, which is the only way the M4 Pro has run.
    pub(crate) adopt_root_entries: bool,
    /// Enable the GPU-to-fabric bridge and dynamic core power gating before the firmware
    /// starts (A18 Pro). The M4 Pro has only run with neither written.
    pub(crate) fabric_bridge: bool,
    /// The firmware's warm restart across a system sleep is known for this SoC. Otherwise the
    /// driver refuses a sleep that powers the SoC down.
    pub(crate) sleep_restart: bool,
    /// A cold firmware boot on a restored hibernation image keeps the clients: their VMs carry
    /// over, and each queue is built again on its VM before its next submission. Otherwise
    /// every pre-image client sees a lost device.
    pub(crate) hib_keep_clients: bool,
    /// The SoC's values of region C; `None` where the firmware graph has its own (M5).
    pub(crate) region_c: Option<&'static fw::initdata::RegionCConfig>,
    pub(crate) chip: Option<&'static fw::initdata::v25g83::Chip>,
    /// The M5 board whose HW data and power policy the M5 graph is built with; `None` off M5.
    pub(crate) m5: Option<&'static fw::m5::initdata::Board>,
    /// Physical address of the firmware's per-slot recovery keys, read while the firmware is
    /// halted to attribute a fault; `None` where it is unknown (recovery then relies on the
    /// firmware's own blame).
    pub(crate) recovery_slot_keys: Option<u64>,
    /// GPU generation reported to userspace.
    pub(crate) gpu_generation: hw::GpuGen,
    /// The most mesh workgroups the GPU was measured to run at once, reported to userspace
    /// (`max_mesh_workgroups`); 0 where nobody has measured it. Userspace relies on it as an
    /// upper bound (a lower value can deadlock its mesh shaders), so it must never be too low.
    pub(crate) max_mesh_workgroups: u32,
    /// The firmware builds this SoC runs.
    pub(crate) firmware: fw::variant::Firmware,
    /// Per-SoC host CPU feed and completion-receive policy.
    pub(crate) feed_policy: &'static feed::Policy,
    /// Allow non-M5 render pairs to publish firmware source snapshots and resolve cross-queue
    /// firmware render barriers when queues share a UAT execution context
    /// (`execution_share_id != 0`).
    pub(crate) firmware_render_barriers: bool,
    /// Layouts of the command buffers that follow the GPU's core layout.
    pub(crate) core_layout: CoreLayout,
}

/// Layouts of the firmware command buffers that follow a SoC's GPU core layout.
pub(crate) struct CoreLayout {
    /// The measured cluster and enabled core counts; `None` admits every configuration.
    pub(crate) cores: Option<(u32, u32)>,
    /// An experimental layout: core slots and enabled cores per cluster.
    pub(crate) alternate_core_masks: Option<(u32, u32)>,
    /// A compute queue's operand-state buffer.
    pub(crate) operand_state: fw::compute::OperandState,
    /// A render's deflake buffer.
    pub(crate) deflake: fw::render::Deflake,
    pub(crate) compute_blocks: usize,
}

/// Where a G17 target's crash log buffers live.
pub(crate) enum CrashBuffers {
    /// The firmware places its crash log in its own data segment, the `fw-data` reserved
    /// region, and asks for it there by physical address.
    FirmwareData,
    /// As [`CrashBuffers::FirmwareData`] when the boot loader describes the data segment as
    /// the `fw-data` region. A boot loader that does not gets the driver's own buffers, one per
    /// [`Role`], at the low bits of the physical address the firmware asks for;
    /// the firmware does not write its crash log there.
    FirmwareDataOrFixed([FixedBuffer; 2]),
}

/// A firmware coprocessor instance.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(super) enum Role {
    /// The coprocessor that owns the device-control ring.
    Primary = 0,
    /// The coprocessor that only runs work the primary one hands to it.
    Secondary = 1,
}

/// RTKit's crash log endpoint, over which the host also publishes a log buffer of its own.
const EP_CRASHLOG: u8 = 0x01;
/// RTKit endpoint of firmware messages: initialization, its acknowledgement and event
/// notifications.
const EP_FIRMWARE: u8 = 0x20;
/// RTKit endpoint of host notifications to the firmware.
const EP_DOORBELL: u8 = 0x21;

/// Host message on the crashlog endpoint that hands a coprocessor a log buffer of the host's
/// own, which it reaches through its kernel window: the size in 4 KiB pages and the buffer's
/// address, in the fields of a buffer request but under a type of its own. macOS 27.0 sends it
/// to both coprocessors once they run, after RTKit has echoed each one's request for the buffer
/// in its own data segment; without it the firmware asks for that buffer a second time.
const MSG_LOG_BUFFER: u64 = 0x9 << 52;
/// Bit position of [`MSG_LOG_BUFFER`]'s size, in 4 KiB pages.
const MSG_LOG_BUFFER_PAGES_SHIFT: u32 = 44;
/// Address bits of a buffer that [`MSG_LOG_BUFFER`] carries.
const MSG_LOG_BUFFER_ADDR_MASK: u64 = (1 << 44) - 1;
/// Bit position of the type field of firmware messages.
const MSG_TYPE_SHIFT: u32 = 48;
/// Host message handing a coprocessor the address of its initialization root.
const MSG_INITDATA: u64 = 0x81 << MSG_TYPE_SHIFT;
/// Address bits of an initialization root that [`MSG_INITDATA`] carries.
const MSG_INITDATA_ADDR_MASK: u64 = (1 << 44) - 1;
/// Firmware message acknowledging [`MSG_INITDATA`].
const MSG_INITDATA_ACK: u64 = 0x09;
/// Host message on the doorbell endpoint that answers [`MSG_INITDATA_ACK`]: the acknowledgement
/// type with the host bit. macOS 27.0 on the J813 sends it to both roles a few milliseconds after
/// it hands them their initialization root (aura's trace: 0x89000000000000 on endpoint 0x21).
const MSG_INITDATA_DONE: u64 = 0x89 << MSG_TYPE_SHIFT;
/// Firmware message announcing new records in the event and trace rings.
const MSG_EVENTS: u64 = 0x42 << MSG_TYPE_SHIFT;
/// Primary processor notification for newly published device-control records.
const MSG_CONTROL_NOTIFY: u64 = (0x84 << MSG_TYPE_SHIFT) | 0x11;

/// The board is the J813 ([`fw::m5::initdata::Board::j813_forms`]), whose firmware (common
/// 26A428) takes work in the G17P forms. macOS 27.0 there submits through the doorbell alone: it
/// never writes the M5 Pro's host port (sgx+0x4090/0x4098) or the KSM queue registers
/// (sgx+0x21068..0x21080), and rings render doorbells as 0x83 | priority << 2 (0 and 8 in its
/// trace; compute is | 2).
pub(crate) static J813_FORMS: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);

/// Host message, sent to both coprocessors once both are initialized, ending the power-on
/// transition. The firmware then retires the opening device-control records.
const MSG_POWER_ON_DONE: u64 = 0x89 << MSG_TYPE_SHIFT;

/// Time the firmware takes at most to acknowledge its initialization.
const INITDATA_ACK_TIMEOUT_MS: u32 = 2000;
/// Bounded mailbox-provider readiness retries, before either coprocessor starts.
const RECEIVER_ATTEMPTS: usize = 3;
const RECEIVER_RETRY_MS: i64 = 20;
/// The firmware does not notify the host when it retires device-control records, so their
/// counters are sampled initially and after at most [`OPENING_RETIRE_POLLS`] waits.
const OPENING_RETIRE_POLL_MS: i64 = 1;
const OPENING_RETIRE_POLLS: usize = 100;
/// One-millisecond polls for a firmware that acknowledges its initialization only in status A
/// ([`fw::variant::InitAck::Status`]).
const INIT_ACCEPT_POLLS: usize = 3000;

/// Address bits of a buffer the coprocessor places itself; the coprocessor sets higher bits in
/// its buffer requests.
const RTKIT_BUFFER_ADDR_MASK: u64 = (1 << 40) - 1;
/// Initial contents of crash log buffers, so that a crash log shows what the firmware wrote.
const CRASH_BUFFER_FILL: [u8; 2] = [0xa5, 0x5a];

/// A crash log buffer handed to RTKit.
pub(crate) struct CrashLog {
    iova: usize,
    map: CrashLogMap,
}

/// The CPU mapping of a crash log buffer.
enum CrashLogMap {
    /// The driver's buffer ([`CrashBuffers::FirmwareDataOrFixed`]).
    Object(shmem::VMapOwned<AsahiObject>),
    /// A buffer in the firmware's data segment ([`CrashBuffers::FirmwareData`]).
    FirmwareData(data_segment::DataSegmentLog),
}

impl CrashLog {
    /// Map only the range firmware requested within its loader-reserved data.
    pub(crate) fn from_firmware(dev: &device::Device, iova: usize, size: usize) -> Result<Self> {
        Ok(Self {
            iova,
            map: CrashLogMap::FirmwareData(data_segment::DataSegmentLog::map(dev, iova, size)?),
        })
    }
}

impl rtkit::Buffer for CrashLog {
    fn iova(&self) -> Result<usize> {
        Ok(self.iova)
    }

    fn buf(&mut self) -> Result<IoSysMap<'_, Region>> {
        match &mut self.map {
            CrashLogMap::Object(map) => Ok(IoSysMap::from((&*map).as_view())),
            CrashLogMap::FirmwareData(log) => log.buf(),
        }
    }
}

/// Callback state; initialization ACKs can arrive in hard interrupt context.
#[pin_data]
struct RoleState {
    role: Role,
    shared: Arc<Shared>,
    /// The fixed crash log buffer and its mapping; `None` where the firmware places its own.
    crash_log: Option<(FixedBuffer, shmem::VMapOwned<AsahiObject>)>,
    crashed: AtomicBool,
    #[pin]
    ack: Opaque<kernel::bindings::completion>,
}

// SAFETY: Completion access uses the kernel completion API; the remaining fields are immutable
// shared references or atomics. The completion is pinned before callbacks can observe it.
unsafe impl Send for RoleState {}
// SAFETY: As above; complete_all is safe concurrently with the single boot waiter.
unsafe impl Sync for RoleState {}

impl RoleState {
    fn signal(&self, crashed: bool) {
        if crashed {
            self.crashed.store(true, Ordering::Release);
        }
        // SAFETY: ack is initialized and pinned for the lifetime of the callback state.
        unsafe { kernel::bindings::complete_all(self.ack.get()) };
    }

    fn wait_for_ack(&self) -> Result {
        // SAFETY: ack is initialized and remains pinned while this reference exists.
        let completed = unsafe {
            kernel::bindings::wait_for_completion_timeout(
                self.ack.get(),
                msecs_to_jiffies(INITDATA_ACK_TIMEOUT_MS),
            )
        };
        if self.crashed.load(Ordering::Acquire) {
            return Err(EIO);
        }
        if completed == 0 {
            return Err(ETIMEDOUT);
        }
        Ok(())
    }
}

fn is_events_message(endpoint: u8, message: u64) -> bool {
    endpoint == EP_FIRMWARE && message == MSG_EVENTS
}

/// RTKit callbacks of a coprocessor.
struct RoleOps;

#[vtable]
impl rtkit::Operations for RoleOps {
    type Data = Arc<RoleState>;
    type Buffer = CrashLog;

    const COPROC_PLACES_BUFFERS: bool = true;
    const RECV_MESSAGE_EARLY_RAW: bool = true;

    fn recv_message(
        data: <Self::Data as ForeignOwnable>::Borrowed<'_>,
        ep: u8,
        msg: u64,
    ) {
        if ep == EP_FIRMWARE && msg >> MSG_TYPE_SHIFT == MSG_INITDATA_ACK {
            data.signal(false);
        }
    }

    fn recv_message_early(
        data: <Self::Data as ForeignOwnable>::Borrowed<'_>,
        ep: u8,
        msg: u64,
    ) -> bool {
        if !is_events_message(ep, msg) {
            return false;
        }
        data.shared.queue_event_records();
        true
    }

    fn crashed(data: <Self::Data as ForeignOwnable>::Borrowed<'_>, crashlog: Option<&[u8]>) {
        data.signal(true);
        data.shared.lose_device(data.role, crashlog);
    }

    fn shmem_map(
        data: <Self::Data as ForeignOwnable>::Borrowed<'_>,
        iova: usize,
        size: usize,
    ) -> Result<CrashLog> {
        if let Some((buffer, map)) = data.crash_log.as_ref() {
            if (iova as u64) & RTKIT_BUFFER_ADDR_MASK != buffer.va || size > buffer.size {
                return Err(EINVAL);
            }
            return Ok(CrashLog {
                iova,
                map: CrashLogMap::Object(map.owner().owned_vmap()?),
            });
        }
        // The firmware places its buffers in its data segment, at their physical address.
        CrashLog::from_firmware(&data.shared.dev, iova, size)
    }
}

/// The RTKit of one coprocessor. The mailbox driver serializes its own register writes; this
/// lock only serializes the exclusive borrows the RTKit API takes, so that publishers holding
/// different locks can ring the same doorbell.
#[pin_data]
struct Mailbox {
    #[pin]
    lock: Mutex<()>,
    rtkit: core::cell::UnsafeCell<rtkit::RtKit<RoleOps>>,
}

// SAFETY: Every access to the RTKit goes through `with`, which holds the lock.
unsafe impl Sync for Mailbox {}

impl Mailbox {
    fn new(rtkit: rtkit::RtKit<RoleOps>) -> Result<Pin<KBox<Self>>> {
        KBox::pin_init(
            pin_init!(Self {
                lock <- new_mutex!((), "g17::Mailbox::lock"),
                rtkit: core::cell::UnsafeCell::new(rtkit),
            }),
            GFP_KERNEL,
        )
    }

    fn with<R>(&self, f: impl FnOnce(Pin<&mut rtkit::RtKit<RoleOps>>) -> R) -> R {
        let _guard = self.lock.lock();
        // SAFETY: The lock excludes every other borrow of the RTKit.
        f(Pin::new(unsafe { &mut *self.rtkit.get() }))
    }

    fn send(&self, endpoint: u8, message: u64) -> Result {
        self.with(|rtkit| rtkit.send_message(endpoint, message))
    }

    /// A handle on the receive thread's minimum utilization, usable from any context.
    ///
    /// # Safety
    ///
    /// The caller must not use the handle after this mailbox is dropped.
    unsafe fn rx_util_min_handle(&self) -> rtkit::RxUtilMin {
        // SAFETY: The caller's obligation is the handle's.
        self.with(|rtkit| unsafe { rtkit.rx_util_min_handle() })
    }
}

/// A running firmware coprocessor.
///
/// Dropping it stops the CPU before RTKit and the crash log buffer go away.
struct Coprocessor {
    cpu: regs::CpuControl,
    running: bool,
    rtkit: Pin<KBox<Mailbox>>,
    state: Arc<RoleState>,
    _crash_buffer: Option<KernelObject>,
}

impl Coprocessor {
    /// Sets up a coprocessor's RTKit and crash log buffer, without starting it.
    fn new(
        pdev: &platform::Device<Core<'_>>,
        dev: &AsahiDrmDevice,
        cfg: &Config,
        uat: &mmu::Uat,
        shared: &Arc<Shared>,
        role: Role,
    ) -> Result<Coprocessor> {
        let index = role as usize;
        let fixed = match &cfg.crash_buffers {
            CrashBuffers::FirmwareData => None,
            CrashBuffers::FirmwareDataOrFixed(buffers) => {
                let described = data_segment::described(dev.as_ref().as_ref());
                if role == Role::Primary {
                    if described {
                        dev_info!(dev.as_ref(), "G17: crash logs from the firmware data segment\n");
                    } else {
                        dev_info!(
                            dev.as_ref(),
                            "G17: no fw-data region from the boot loader, crash logs unreadable\n"
                        );
                    }
                }
                (!described).then_some(buffers)
            }
        };
        let (crash_buffer, crash_log) = match fixed {
            Some(buffers) => {
                let buffer = &buffers[index];
                let mut crash_buffer = KernelObject::new(
                    dev,
                    uat.kernel_lower_vm(),
                    Placement::At(buffer.va),
                    buffer.size,
                    mmu::PROT_FW_SHARED_RW,
                    CpuMap::WriteCombined,
                )?;
                crash_buffer.bytes_mut().fill(CRASH_BUFFER_FILL[index]);
                let crash_map = crash_buffer.kernel_map()?;
                let fixed = FixedBuffer {
                    va: buffer.va,
                    size: buffer.size,
                };
                (Some(crash_buffer), Some((fixed, crash_map)))
            }
            None => (None, None),
        };
        let state = Arc::pin_init(
            pin_init!(RoleState {
                role,
                shared: shared.clone(),
                crash_log,
                crashed: AtomicBool::new(false),
                ack <- Opaque::ffi_init(|ptr| {
                    // SAFETY: ptr is valid uninitialized completion storage that is pinned
                    // before any RTKit callback can use it.
                    unsafe { kernel::bindings::init_completion(ptr) };
                }),
            }),
            GFP_KERNEL,
        )?;

        Ok(Coprocessor {
            cpu: regs::CpuControl::new(pdev, index)?,
            running: false,
            rtkit: Mailbox::new(Self::receiver(dev, index, &state)?)?,
            state,
            _crash_buffer: crash_buffer,
        })
    }

    fn receiver(
        dev: &AsahiDrmDevice,
        index: usize,
        state: &Arc<RoleState>,
    ) -> Result<rtkit::RtKit<RoleOps>> {
        for attempt in 0..RECEIVER_ATTEMPTS {
            match rtkit::RtKit::<RoleOps>::new(dev.as_ref().as_ref(), None, index, state.clone()) {
                Ok(receiver) => return Ok(receiver),
                Err(error) if error == EINVAL || error == ETIMEDOUT => {
                    if attempt + 1 < RECEIVER_ATTEMPTS {
                        fsleep(Delta::from_millis(RECEIVER_RETRY_MS));
                    }
                }
                Err(error) => return Err(error),
            }
        }
        Err(EPROBE_DEFER)
    }

    /// Starts the CPU and waits for RTKit to come up.
    fn boot(&mut self) -> Result {
        self.cpu.start()?;
        self.running = true;
        self.rtkit.with(|rtkit| rtkit.boot())
    }

    /// Starts the firmware endpoints and hands the firmware its initialization root. An
    /// acknowledgment message is awaited here; one in status A is the caller's to poll.
    fn init(&mut self, root_va: u64, ack: fw::variant::InitAck) -> Result {
        self.rtkit.with(|mut rtkit| {
            rtkit.as_mut().start_endpoint(EP_FIRMWARE)?;
            rtkit.as_mut().start_endpoint(EP_DOORBELL)?;
            rtkit.send_message(
                EP_FIRMWARE,
                MSG_INITDATA | (root_va & MSG_INITDATA_ADDR_MASK),
            )
        })?;
        match ack {
            fw::variant::InitAck::Message => self.state.wait_for_ack(),
            fw::variant::InitAck::Status => Ok(()),
        }
    }

    /// Sends a host notification to the firmware.
    fn notify(&self, msg: u64) -> Result {
        trace::message(trace::MAILBOX, msg);
        self.rtkit.send(EP_DOORBELL, msg)
    }

    /// Starts the CPU of firmware that lost power with its state intact, and waits for RTKit to
    /// come up. No endpoint starts and no initialization: it already has both.
    fn restart(&mut self) -> Result {
        self.rtkit.with(|rtkit| rtkit.warm_restart())?;
        self.cpu.start()?;
        self.running = true;
        self.rtkit.with(|rtkit| rtkit.boot())
    }

    /// Hands the firmware the host's log buffer ([`MSG_LOG_BUFFER`]).
    fn publish_log_buffer(&self, va: u64, size: usize) -> Result {
        let msg = MSG_LOG_BUFFER
            | (((size >> 12) as u64) << MSG_LOG_BUFFER_PAGES_SHIFT)
            | (va & MSG_LOG_BUFFER_ADDR_MASK);
        trace::message(trace::MAILBOX, msg);
        self.rtkit.send(EP_CRASHLOG, msg)
    }

    /// Stops the CPU. The firmware keeps its state, but no longer runs.
    fn stop(&mut self) {
        if self.running {
            self.cpu.stop();
            self.running = false;
        }
    }

    /// The books for a CPU that the sleep's commit stopped, with no register access.
    fn stopped_at_commit(&mut self) {
        if self.running {
            self.cpu.stopped_elsewhere();
            self.running = false;
        }
    }
}

impl Drop for Coprocessor {
    fn drop(&mut self) {
        self.stop();
    }
}

/// The GPU-to-fabric bridge, enabled for as long as this exists.
struct Bridge {
    regs: regs::G17Resources,
    enabled: bool,
}

impl Bridge {
    fn enable(regs: regs::G17Resources) -> Result<Bridge> {
        let bridge = Bridge {
            regs,
            enabled: true,
        };
        bridge.regs.enable_g17_bridge()?;
        Ok(bridge)
    }

    /// Keeps the register block for a target that runs without the bridge.
    fn unused(regs: regs::G17Resources) -> Bridge {
        Bridge {
            regs,
            enabled: false,
        }
    }

    /// The bridge across a power-off of the GPU's domain. Nothing on a target that runs without
    /// it. Teardown still clears it afterwards.
    fn set(&self, enable: bool) -> Result {
        if !self.enabled {
            return Ok(());
        }
        if enable {
            return self.regs.enable_g17_bridge();
        }
        self.regs.disable_g17_bridge();
        Ok(())
    }

    /// Core gating across a power-off of the GPU's domain. Nothing on a target that runs without
    /// the bridge.
    fn set_gating(&self, enable: bool) -> Result {
        if !self.enabled {
            return Ok(());
        }
        if enable {
            self.regs.enable_g17_gating()
        } else {
            self.regs.hold_g17_gating()
        }
    }

    /// Both bridge words and the gating word, on a target that has them.
    fn words(&self) -> Option<[u32; 3]> {
        if !self.enabled {
            return None;
        }
        self.regs.g17_fabric_words().ok()
    }

    fn forget(&mut self) {
        self.enabled = false;
    }

    fn disable(&mut self) {
        if self.enabled {
            self.regs.disable_g17_bridge();
            self.enabled = false;
        }
    }
}

impl Drop for Bridge {
    fn drop(&mut self) {
        self.disable();
    }
}

/// Everything that exists while the firmware runs.
///
/// Field order is teardown order: both coprocessors stop (in [`Drop`]) before their RTKit is
/// dropped, the bridge is disabled once they are stopped, and the firmware objects and their
/// mappings go before the UAT. Page tables the firmware or the bootloader own are never freed.
struct Firmware {
    /// The secondary instance, on GPUs whose firmware runs on two (A18 Pro). A single-instance
    /// firmware (M4 Pro) carries both roles on the primary.
    secondary: Option<Coprocessor>,
    primary: Coprocessor,
    bridge: Bridge,
    /// Publication state shared with publishers that do not hold the device mutex.
    port: Arc<port::Port>,
    /// Fast-path submission admissions and exits already accounted by the idle check.
    direct_idle: power::DirectIdle,
    rings: channel::Rings,
    recovery: recovery::State,
    effort: power::Effort,
    hold: power::Hold,
    /// M5: host GPU power budget governor (Region C's budget word).
    governor: thermal::Governor,
    /// M5: fast CLPC low-power target (status config `+0x12c`).
    power_target: thermal::PowerTarget,
    registration_power_release_pending: bool,
    variant: &'static fw::Variant,
    queues: runtime::Registry,
    pool: Arc<object::Pool>,
    /// Render kick ring storage, kept and reused for the life of the device.
    render_rings: Arc<kick::RenderRings>,
    render_ids: Arc<freelist::RenderIds>,
    init: initdata::InitData,
    _render_global: mmu::Vm,
    _pm_metrics: Arc<KernelObject>,
    /// Translation memory a hibernation image needs to boot the firmware again:
    /// `Some` from `.freeze` until `.thaw` or `.restore` ([`sleep`]).
    hib: Option<mmu::ReservedCopy>,
    uat: Arc<mmu::Uat>,
}

/// Set once this module is pinned until reboot for a session that is never freed: an M5
/// session once a role has run, which no engine retirement witness releases
/// ([`initdata::InitData::has_engine_retirement_witness`]). Its RTKit and mailbox callbacks
/// run this module's code.
static SESSION_RETAINED: AtomicBool = AtomicBool::new(false);

/// Pins this module until reboot for a session that is never freed, once
/// ([`crate::retain::retain_module`]). ENODEV once the module's removal has begun.
fn retain_session() -> Result {
    crate::retain::retain_module(&SESSION_RETAINED)
}

impl Drop for Firmware {
    fn drop(&mut self) {
        if let Some(secondary) = self.secondary.as_mut() {
            secondary.stop();
        }
        self.primary.stop();
        self.port.clear_effort_and_busy();
        self.primary.state.shared.set_full_effort_published(false);
        self.pool.stop_after_firmware();
        // RTKit destruction releases the mailbox power references. Clear the bridge while
        // those references still keep the register block powered.
        self.bridge.disable();
    }
}

impl Firmware {
    /// Parks every running instance before its CPU stops: the AP side goes
    /// quiesced and the firmware to sleep, each acknowledged. An instance that
    /// does not answer in time only gets a warning: its CPU stops anyway.
    fn park(&mut self) {
        let dev = self.primary.state.shared.dev.clone();
        for role in [Role::Secondary, Role::Primary] {
            let coprocessor = match role {
                Role::Primary => &mut self.primary,
                Role::Secondary => match self.secondary.as_mut() {
                    Some(secondary) => secondary,
                    None => continue,
                },
            };
            if !coprocessor.running {
                continue;
            }
            if let Err(error) = coprocessor.rtkit.with(|rtkit| rtkit.shutdown()) {
                dev_warn!(dev.as_ref(), "GPU firmware {:?} did not park: {:?}\n", role, error);
            }
        }
    }

    /// The firmware's fixed timestamp window, on the older firmware graph; `None` on M5's graph.
    fn timestamp_window(&self) -> Option<Range<u64>> {
        (!self.uat.is_m5()).then_some(hw::t8140::dynamic::TIMESTAMP_WINDOW)
    }

    /// The firmware instances this GPU runs.
    fn roles(&self) -> &'static [Role] {
        if self.secondary.is_some() {
            &[Role::Primary, Role::Secondary]
        } else {
            &[Role::Primary]
        }
    }

    /// Publishes controls only while the restart handshake is closed. The device mutex remains
    /// held through publication and the following mailbox notification.
    fn publish_control(&mut self, record: &fw::channels::ControlRecord) -> Result<u32> {
        use recovery::Memory;
        if self.primary.state.shared.sleeping()
            || self.recovery.pending()
            || self.init.recovery_state()? != 0
        {
            return Err(EAGAIN);
        }
        let target = channel::Rings::publish_control(&self.init, record)?;
        core::sync::atomic::fence(Ordering::SeqCst);
        self.primary.notify(MSG_CONTROL_NOTIFY)?;
        Ok(target)
    }

    /// Holds idle descent while a fresh physical render pair is registered.
    fn acquire_registration_power(&mut self) -> Result {
        if !self.variant.registration_power_hold {
            return Ok(());
        }
        power::acquire(self)
    }

    fn release_registration_power(&mut self) -> Result {
        if !self.variant.registration_power_hold {
            return Ok(());
        }
        // An idle hold keeps the cores powered past registration; it releases them itself.
        if self.hold.active() {
            self.registration_power_release_pending = false;
            return Ok(());
        }
        power::release(self)
    }

    /// Both outer slots and their capacity are checked before any host-port
    /// write. The host command port needs no core power, and its transaction
    /// fails only once the register mapping is gone; the error propagates.
    /// After a successful transaction, publication is infallible.
    fn submit_m5_render_pair(
        &mut self,
        priority: u8,
        records: &[fw::channels::WorkSlot; 2],
        submission: &fw::m5::queue::HardwareSubmission,
        commit_accounting: impl FnOnce() -> Result,
        publish_inner: impl FnOnce(),
        deferred: bool,
        cursors: Option<[u32; 3]>,
    ) -> Result<[u32; 2]> {
        let pair = self.init.m5_work_pair(priority, &records[0], &records[1], cursors)?;
        pair.prepare();
        commit_accounting()?;
        self.port.submit_m5_work_held_with_outer(submission)?;
        publish_inner();
        Ok(if deferred { pair.next() } else { pair.publish() })
    }

    /// Commits accounting and advances an installed M5 render pair directly through the
    /// host command port. Reserves the two outer work-ring slots upfront so that if the
    /// post-MMIO SGX power and fragment-stamp confirmation shows hardware may have drained
    /// or power-gated during the window, fallback prepares the reserved slots without
    /// failing or repeating the host-port write.
    fn advance_m5_render_pair(
        &mut self,
        priority: u8,
        records: &[fw::channels::WorkSlot; 2],
        previous_published: u64,
        commit_accounting: impl FnOnce() -> Result,
        cursors: Option<[u32; 3]>,
    ) -> Result<Option<[u32; 2]>> {
        let pair = self
            .init
            .m5_work_pair(priority, &records[0], &records[1], cursors)?;
        let submission =
            fw::m5::queue::HardwareSubmission::advance_pair(records[0].qid, records[1].qid)?;
        let stamp_word = self.init.stamp(records[0].qid)?;
        let til_stamp_word = self.init.stamp(records[1].qid)?;
        commit_accounting()?;
        core::sync::atomic::fence(Ordering::SeqCst);
        self.port.submit_m5_work_held_with_outer(&submission)?;
        let powered = self.bridge.regs.m5_host_powered()?;
        core::sync::atomic::fence(Ordering::SeqCst);
        let frag_stamp = stamp_word.load(Ordering::Relaxed);
        let til_stamp = til_stamp_word.load(Ordering::Relaxed);
        core::sync::atomic::fence(Ordering::Acquire);
        if powered
            && !queue::render::retirement::stamp_covers(frag_stamp, previous_published)
            && !queue::render::retirement::stamp_covers(til_stamp, previous_published)
        {
            return Ok(None);
        }
        pair.prepare();
        Ok(Some(pair.next()))
    }

    /// Called at actual submission publication, not while a queued job is merely being built.
    fn note_submission(&mut self) -> Result {
        let now = now_ns();
        self.primary.state.shared.note_submitter();
        self.port.note_gpu_activity_at(now);
        self.primary.state.shared.note_gpu_activity_at(now);
        self.effort.submit();
        self.effort.note_waiters(now, fence::waiters());
        self.effort.note_compute_waiters(now, fence::compute_waiters());
        self.effort.note_bound(self.primary.state.shared.feed.busy_run());
        if self.effort.bound() {
            self.port.lift_busy_if_below_top(now);
        }
        self.apply_effort(power::FULL_EFFORT)
    }

    /// One governor step with the hotspot temperature reading; returns whether to run again and
    /// what the CPU ceiling should do (applied by the caller without the device lock). `None`
    /// while the firmware is stopped or crashed: the caller hands every actuator back.
    fn governor_tick(&mut self, temp_mc: Option<i32>, fans: bool)
        -> Option<(bool, thermal::CpuAdvice, bool)>
    {
        // A fault, its recovery, an unbind, a stop that keeps the firmware for outstanding
        // preparations, or the sleep's commit: the firmware no longer runs, and its latched
        // effort must not keep the fans boosted.
        if !self.primary.running || power::Control::crashed(self) {
            // No stale GPU power in CLPC's loop while the firmware is not running.
            self.port.set_power_mw(0);
            return None;
        }
        let now = now_ns();
        // Work published since the last step, with or without the device mutex.
        let published = self.primary.state.shared.governor_activity_ns.swap(0, Ordering::AcqRel);
        if published != 0 {
            self.governor.note_activity(published);
        }
        // Effort remains asserted until submitted work retires. A long job
        // must not look idle merely because it has no subsequent submission.
        if self.effort.applied() != 0 && thermal::requested() {
            self.governor.note_activity(now);
        }
        // The low-power profile's GPU power cap (CLPC), applied while the GPU is busy.
        let busy = thermal::requested() && self.governor.recent_activity(now);
        let power = if busy { self.init.m5_gpu_power_mw().unwrap_or(0) } else { 0 };
        self.port.set_power_mw(power);
        let raw_cap = self.port.power_cap_mw();
        let active_cap = if busy { raw_cap } else { 0 };
        // Prefer the fast M5 status-config power target; fall back to Region C if absent.
        let cap = if self.apply_power_target(active_cap) { 0 } else { raw_cap };
        // Without the budget controller (not requested, or the SoC die zone or its passive trip
        // gone) only the fan assistance and the cap run (FanBoost::apply). A budget the
        // controller left below the calibrated maximum (or the cap) goes back, and a failed write
        // is retried.
        if !thermal::enabled() {
            let cap = if busy { cap } else { 0 };
            if let Ok(current) = self.init.m5_power_budget() {
                self.governor.set_maximum(current);
            }
            if let Some(budget) = self.governor.restore_capped(cap) {
                self.publish_budget(budget);
            }
            let again = busy || fans || self.governor.pending() || self.power_target.pending();
            return Some((again, thermal::CpuAdvice::Release, busy));
        }
        let Ok(current) = self.init.m5_power_budget() else {
            return Some((self.power_target.pending(), thermal::CpuAdvice::Release, false));
        };
        self.governor.set_maximum(current);
        let clamped = self.init.m5_firmware_clamped().unwrap_or(false);
        let (publish, again) = self.governor.tick(temp_mc, power, clamped, cap, now);
        if let Some(budget) = publish {
            self.publish_budget(budget);
        }
        let advice = self.governor.cpu_advice(power, now);
        let want_fans = self.governor.fans_wanted(now);
        // Keep ticking while the fans are still boosted, so the hold can expire, and while a
        // budget or status-config target write is owed.
        Some((
            again || fans || self.governor.pending() || self.power_target.pending(),
            advice,
            want_fans,
        ))
    }

    /// Publishes the fast M5 status-config power target when available; returns true if handled.
    fn apply_power_target(&mut self, cap_mw: u32) -> bool {
        let Ok(current) = self.init.m5_power_target() else {
            return false;
        };
        // An unset target (0, as the M5 Pro/Max images ship it) is not one the firmware acts
        // on: cap through Region C, as when the words are absent, unless a cap we published
        // is still in force or its restore is owed.
        if current == 0 && !self.power_target.engaged() {
            return false;
        }
        if let Some((target_mw, reason)) = self.power_target.apply(cap_mw, current) {
            if self.init.publish_m5_power_target(target_mw, reason).is_err() {
                self.power_target.publish_failed();
            }
        }
        true
    }

    /// Publishes a budget the governor returned; a failed write stays owed for the next step.
    fn publish_budget(&mut self, budget: u32) {
        if self.init.publish_m5_power_budget(budget).is_err() {
            self.governor.publish_failed();
        }
    }

    /// Restore the calibrated maximum budget and status-config power target (shutdown).
    fn governor_restore(&mut self) {
        self.port.set_power_mw(0);
        if let Ok(current) = self.init.m5_power_target() {
            if let Some((target_mw, reason)) = self.power_target.restore(current) {
                let _ = self.init.publish_m5_power_target(target_mw, reason);
            }
        }
        if let Some(budget) = self.governor.restore() {
            let _ = self.init.publish_m5_power_budget(budget);
        }
    }

    fn apply_effort(&mut self, effort: u32) -> Result {
        // The power target is lazy (thermal::PowerTarget): a zero cap only restores a cap this
        // driver put in, so leaving the low-power profile under load uncaps at once.
        let cap = if effort == 0 { 0 } else { self.port.power_cap_mw() };
        let _ = self.apply_power_target(cap);
        Self::apply_shared_effort(
            &self.primary.state.shared,
            &self.init,
            &mut self.effort,
            &self.port,
            effort,
        )
    }

    fn apply_shared_effort(
        shared: &Shared,
        init: &initdata::InitData,
        state: &mut power::Effort,
        port: &port::Port,
        effort: u32,
    ) -> Result {
        // The performance-controller demand follows the requested effort; the firmware is
        // given, and the state records, the published value (InitData::submission_effort).
        let bound = state.bound() || (shared.feed.waited_counts_as_bound() && state.waited());
        let published = init.submission_effort(
            effort,
            state.waited(),
            bound,
            state.compute_waited(),
        );
        port.set_effort_full(effort == power::FULL_EFFORT);
        shared.set_full_effort_published(published == power::FULL_EFFORT);
        if state.applied() == published {
            // M5 maps region C read-only to the firmware: once confirmed, the word holds
            // `applied` without reading it back.
            if init.is_m5() && state.confirmed() {
                return Ok(());
            }
            if init.effort()? == published {
                state.confirm();
                return Ok(());
            }
        }
        init.publish_effort(published)?;
        trace::message(trace::EFFORT, u64::from(published));
        state.did_apply(published);
        Ok(())
    }

    /// Observe a telemetry epoch boundary without changing GPU power policy.
    fn observe_statistics_power(&mut self) {
        if self.rings.statistics_suspended() || self.primary.state.shared.sleeping() {
            return;
        }
        let roles = self.roles();
        self.rings.observe_statistics_power(
            &self.primary.state.shared.dev,
            &self.init,
            roles,
            self.bridge.regs.g17_core_power() & 0xf != 0,
            self.port.statistics_epoch(),
        );
    }

    fn idle_check(
        &mut self,
        now_ns: u64,
        in_flight: bool,
        direct: port::DirectSnapshot,
    ) -> Result<Option<u64>> {
        let direct_publishing = direct.publishing || self.port.direct_publishing();
        let active = self.direct_idle.observe(
            &mut self.effort,
            direct.submissions,
            direct.exits,
            in_flight,
            direct_publishing,
        );
        // A waiter or a busy run that began or ended since the last note moves the effort while
        // work streams. Skip a redundant Region C drop right before Effort::idle clears it to 0.
        if self.effort.streaming() {
            let waiters = self.effort.note_waiters(now_ns, fence::waiters());
            let compute_waiters = self
                .effort
                .note_compute_waiters(now_ns, fence::compute_waiters());
            let bound = self.effort.note_bound(self.primary.state.shared.feed.busy_run());
            if self.effort.bound() {
                self.port.lift_busy_if_below_top(now_ns);
            }
            if (waiters || compute_waiters || bound) && !self.effort.will_clear(now_ns, active) {
                self.apply_effort(power::FULL_EFFORT)?;
            }
        }
        let effort = match self.effort.idle(now_ns, active) {
            power::IdleAction::None => None,
            power::IdleAction::Clear => {
                // Close direct admission before checking for late publishers so a failed
                // validation never drops CLPC demand, discards the busy-share window, or
                // opens admission when effort was already off.
                let was_open = self.port.direct_admission_open();
                if was_open {
                    self.port.close_direct_admission();
                }
                if self.port.submissions() != direct.submissions || self.port.direct_publishing() {
                    if was_open {
                        self.port.reopen_direct_admission();
                    }
                    self.effort.submit();
                    return Ok(Some(power::IDLE_HOLD_NS));
                }
                self.primary.state.shared.feed.end_busy_run();
                self.apply_effort(0)?;
                self.port.release_m5_gating()?;
                None
            }
            power::IdleAction::Recheck(delay) => Some(delay),
        };
        let busy_recheck = if in_flight {
            self.port.report_busy(now_ns);
            self.port.busy_recheck_delay(now_ns)
        } else {
            None
        };
        let hold = self.idle_hold(now_ns, active, direct.submissions);
        let direct_recheck = power::DirectIdle::recheck_delay(direct_publishing);
        Ok([effort, hold, busy_recheck, direct_recheck]
            .into_iter()
            .flatten()
            .min())
    }

    /// Drives the idle hold (see power::Hold); returns the delay in ns for its next check. A
    /// refused control (recovery in progress) is retried on a later check.
    fn idle_hold(&mut self, now_ns: u64, active: bool, submissions: u64) -> Option<u64> {
        const RETRY_NS: u64 = 1_000_000;
        // The M5 firmware powers the cores for work by its own policy, and under a host
        // hold J775D's core-power witness reads unpowered until the hold is released. M5
        // takes no host hold, whatever delay the tree or sysfs asks for.
        if self.init.is_m5() {
            return None;
        }
        let (configured_ms, user_overridden) = power::idle_hold_policy();
        let bound = self.effort.bound()
            || (self.primary.state.shared.feed.waited_counts_as_bound() && self.effort.waited());
        let hold_ms = power::effective_idle_hold_ms(
            configured_ms,
            self.init.uses_base_for_light_work() && !user_overridden,
            bound,
            self.effort.compute_waited(),
        );
        for _ in 0..2 {
            match self
                .hold
                .step(now_ns, active, self.effort.submissions(), hold_ms)
            {
                power::HoldAction::None => return None,
                power::HoldAction::Recheck(delay) => return Some(delay),
                power::HoldAction::Assert => {
                    if self.set_idle_control(false).is_err() {
                        return None;
                    }
                    self.hold.asserted();
                }
                power::HoldAction::Release => {
                    // Close direct admission through validation and control publication so a
                    // lockless publisher cannot enter while AllowPowerOff is issued, even when
                    // the hold delay was lowered back to the native firmware delay.
                    let was_open = self.port.direct_admission_open();
                    if was_open {
                        self.port.close_direct_admission();
                    }
                    if self.port.submissions() != submissions || self.port.direct_publishing() {
                        if was_open {
                            self.port.reopen_direct_admission();
                        }
                        return Some(if hold_ms > power::FIRMWARE_IDLE_OFF_MS {
                            u64::from(hold_ms) * 1_000_000
                        } else {
                            RETRY_NS
                        });
                    }
                    let res = self.set_idle_control(true);
                    if was_open {
                        self.port.reopen_direct_admission();
                    }
                    if res.is_err() {
                        return Some(RETRY_NS);
                    }
                    self.hold.released();
                    return None;
                }
            }
        }
        None
    }

    fn set_idle_control(&mut self, enabled: bool) -> Result<u32> {
        power::Control::set_idle(self, enabled)
    }
}

impl power::Control for Firmware {
    fn crashed(&self) -> bool {
        self.primary.state.shared.crashed.load(Ordering::Acquire)
    }
    fn powered(&self) -> bool {
        self.bridge.regs.g17_configuration_powered()
    }
    fn counters(&self) -> Result<[u32; 3]> {
        self.init.control_counters()
    }
    fn set_idle(&mut self, enabled: bool) -> Result<u32> {
        use fw::channels::{ControlRecord, IdlePolicy, IdlePowerOff};
        self.publish_control(&ControlRecord::IdlePowerOff(IdlePowerOff::new(
            if enabled {
                IdlePolicy::AllowPowerOff
            } else {
                IdlePolicy::KeepPowered
            },
        )))
    }
    fn wait_tick(&self) {
        fsleep(Delta::from_millis(1));
    }
    fn registration_release_failed(&mut self) {
        self.registration_power_release_pending = true;
    }
    fn registration_release_succeeded(&mut self) {
        self.registration_power_release_pending = false;
    }
}

/// Every feature the M5 command set reports. GET_PARAMS leaves out the MSAA compression
/// and mesh storage bits while those paths are off.
const M5_FEATURES: u64 = (uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_COMPUTE_RESOURCES
    | uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_COMPUTE_NO_QUERY_ACCESS
    | uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_RENDER_RESOURCES
    | uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_RENDER_RESOURCES_V2) as u64
    | crate::file::DRM_ASAHI_FEATURE_COMPUTE_MATRIX
    | crate::file::DRM_ASAHI_FEATURE_RENDER_SHADER_WRITES
    | crate::file::DRM_ASAHI_FEATURE_RENDER_STAGE_PREFIXES_V2
    | crate::file::DRM_ASAHI_FEATURE_WHOLE_ATTACHMENT_RENDERS
    | M5_MSAA_COMPRESSION_FEATURES
    | crate::file::DRM_ASAHI_FEATURE_TASK_MESH_STORAGE;
const M5_MSAA_COMPRESSION_FEATURES: u64 = crate::file::DRM_ASAHI_FEATURE_M5_DEPTH_MSAA_COMPRESSION
    | crate::file::DRM_ASAHI_FEATURE_M5_STENCIL_MSAA_COMPRESSION;
/// Features 24 and 25, which no kernel may report again (see the UAPI header): userspace
/// that knows them sends staged renders whose prefix fields the render command gives to
/// its ray-query stages.
const RETIRED_FEATURES: u64 = (uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_COMPUTE_STAGE_BARRIERS
    | uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_RENDER_STAGE_PREFIXES) as u64;
const _: () = assert!(M5_FEATURES & RETIRED_FEATURES == 0);

/// The compute channel features of a GPU whose logical compute queues each hold up to `channels`
/// physical compute channels ([`pairs::compute_channels_per_owner`]): with more than one, the
/// kernel fans independent compute commands out itself.
fn compute_channel_features(channels: u8) -> u64 {
    if channels > 1 {
        crate::file::DRM_ASAHI_FEATURE_COMPUTE_MULTI_CHANNEL
    } else {
        0
    }
}

/// Whether a render's fragment work, partial renders (tiler-heap overflow fragment passes)
/// included, stays strictly ordered behind the renders its fragment barriers name: advertised
/// where the tiling descriptor reports an outstanding fragment pass (`fragment_busy`), and kept
/// by `render_barriers`, which orders tiling behind every such render's fragment completion.
fn ordered_partial_renders_feature(fragment_busy: bool) -> u64 {
    if fragment_busy {
        uapi::DRM_ASAHI_FEATURE_ORDERED_PARTIAL_RENDERS as u64
    } else {
        0
    }
}


extern "C" {
    fn asahi_g17_rt_events_create(
        cb: extern "C" fn(*mut core::ffi::c_void),
        ctx: *mut core::ffi::c_void,
    ) -> *mut core::ffi::c_void;
    fn asahi_g17_rt_events_queue(rt: *mut core::ffi::c_void);
    fn asahi_g17_rt_events_flush(rt: *mut core::ffi::c_void);
    fn asahi_g17_rt_events_stop(rt: *mut core::ffi::c_void) -> *mut core::ffi::c_void;
    fn asahi_g17_rt_events_free(rt: *mut core::ffi::c_void);
}

extern "C" fn rt_events_thunk(ctx: *mut core::ffi::c_void) {
    // SAFETY: `ctx` is an `Arc::into_raw` of `Shared` kept alive until
    // `asahi_g17_rt_events_destroy` returns after stopping the worker thread.
    let shared = core::mem::ManuallyDrop::new(unsafe { Arc::<Shared>::from_raw(ctx.cast()) });
    shared.run_runtime_events();
}

/// Event work item ID.
const EVENT_WORK: u64 = 0;
/// Short control/retirement polls do not wait behind the longer idle deadline.
const POLL_WORK: u64 = 1;
const IDLE_WORK: u64 = 2;
const GROW_WORK: u64 = 3;
const RECLAIM_WORK: u64 = 4;
const FEED_WORK: u64 = 5;
const GOVERNOR_WORK: u64 = 6;
/// Deferred housekeeping deadline when a completion drained the last in-flight work within
/// `HOUSEKEEPING_NS`.
const HOUSEKEEPING_WORK: u64 = 7;

/// Device state shared with the coprocessor callbacks and the event worker.
#[pin_data(PinnedDrop)]
struct Shared {
    /// Diagnostics may outlive shutdown without retaining the DRM data graph.
    dev: ARef<device::Device>,
    /// Allocation users take independent references before reserving resources.
    /// Shutdown removes this owning backedge after joining device work.
    #[pin]
    drm: Mutex<Option<AsahiDevRef>>,
    firmware_render_barriers: bool,
    clusters: u32,
    active_cores: u32,
    variant: &'static fw::Variant,
    /// Highest valid performance state index for 0x1b telemetry reports, derived from the
    /// state-frequency table.
    max_pstate: u32,
    /// Layout of compute queues' operand-state buffers for this GPU's cores.
    operand_state: &'static fw::compute::OperandState,
    /// The M5 board ([`Config::m5`]) of an M5 profile.
    m5_board: Option<&'static fw::m5::initdata::Board>,
    /// Layout of renders' deflake buffers for this GPU's cores.
    deflake: fw::render::Deflake,
    compute_blocks: usize,
    descriptor_flags: [u32; 2],
    /// Firmware events and work run: off for an M5 profile without the bare-metal boot.
    submission_enabled: bool,
    /// Such an M5 profile admits no render command.
    firmware_test: bool,
    /// The M5 shared-queue resource policy (frozen device topology).
    render_policy: Option<render_resources::M5Policy>,
    crashed: AtomicBool,
    /// The firmware is stopped, or about to be: nothing may read or publish to it.
    sleeping: AtomicBool,
    /// A sleep holds preparations closed, so a recovery settling meanwhile doesn't reopen them.
    sleep_gate: AtomicBool,
    /// Deadline to reopen an uncommitted sleep after a late preparation drain; zero otherwise.
    sleep_cancel_deadline: AtomicU64,
    /// Reserved memory as handed over, kept until the stopped session can restore it.
    #[pin]
    boot_memory: Mutex<Option<crate::boot_memory::Carried>>,
    /// The power state word as it was before the firmware stopped.
    sleep_ps: AtomicU32,
    /// The stop the sleep's commit makes, from `.prepare` to `.complete`; null otherwise.
    sleep_commit: core::sync::atomic::AtomicPtr<core::ffi::c_void>,
    feed: Arc<feed::Feed>,
    #[pin]
    feed_work: Work<Shared, FEED_WORK>,
    preparations: Arc<preparation::Gate>,
    #[pin]
    compute_provision: Mutex<()>,
    /// Compute admission waiting for a physical channel: signalled when a channel becomes
    /// reusable or shareable, a QID or slot is returned, or a pool vacancy is witnessed.
    channels: Arc<availability::Availability>,
    /// Compute admission waiting for retirement-bound capacity (work states, ring and
    /// in-flight room, drain witnesses, pool releases) or for publication to reopen.
    progress: Arc<availability::Availability>,
    /// Logical-queue creation waiting for a returned queue slot or execution context.
    queues: Arc<availability::Availability>,
    /// Render publication waiting for render capacity, a pair on loan, a work
    /// state or firmware room: signalled when a pair, lease or work state
    /// returns, an owner closes, a teardown parks, and on every event pass
    /// while a render publisher waits (firmware consumption has no event).
    renders: Arc<availability::Availability>,
    /// Which commands may enter the GPU beside a command that traces rays.
    traversal: Arc<runtime::traversal::Gate>,
    /// Unbound compute publishers which can reuse a retired channel.
    compute_demand: AtomicU32,
    #[pin]
    work: Work<Shared, EVENT_WORK>,
    rt_events: core::sync::atomic::AtomicPtr<core::ffi::c_void>,
    /// The next event pass runs every housekeeping step: set by every [`Self::queue_events`]
    /// request, not by the firmware's event notification ([`Self::queue_event_records`]).
    housekeeping: AtomicBool,
    /// When an event pass last ran every housekeeping step, in ns.
    housekeeping_ns: AtomicU64,
    reports_ns: AtomicU64,
    #[pin]
    poll: DelayedWork<Shared, POLL_WORK>,
    /// Active retirement rescan hrtimer, replacing 1-jiffy delayed-work waits while GPU work
    /// stays in flight.
    rescan_stopped: AtomicBool,
    rescan_deadline_ns: AtomicU64,
    #[pin]
    rescan: HrTimer<Shared>,
    #[pin]
    rescan_handle: Mutex<Option<ArcHrTimerHandle<Shared>>>,
    #[pin]
    idle: DelayedWork<Shared, IDLE_WORK>,
    #[pin]
    housekeeping_timer: DelayedWork<Shared, HOUSEKEEPING_WORK>,
    /// M5: the thermal governor runs (the firmware has the host power budget word).
    governs: bool,
    /// Submission-capable device registered for compute-waiter effort wakeups.
    tracks_effort_wake: bool,
    /// Region C currently holds FULL_EFFORT; mirrored with `BELOW_FULL_COUNT` under
    /// `EFFORT_TARGETS` so steady-state compute waits take no lock.
    full_effort_published: AtomicBool,
    #[pin]
    governor: DelayedWork<Shared, GOVERNOR_WORK>,
    governor_armed: AtomicBool,
    /// When work was last published while the governor is requested (0: none since its last
    /// step). Publishers without the device mutex set it too.
    governor_activity_ns: AtomicU64,
    /// The queue of all work that signals job fences: the event work, and every scheduler's
    /// timeout work. Memory reclaim may wait on those fences, so it is reclaim-safe, and it is
    /// high priority, as `system_highpri_wq`. The event work runs in the cluster of the CPU that
    /// last published work (see `queue_event_records`); [`Self::new_events_queue`] says where in
    /// it.
    events: Arc<workqueue::OwnedQueue>,
    /// Preallocated completion collector owned exclusively by `run_runtime_events`.
    #[pin]
    worker_deferred: Mutex<Option<runtime::DeferredBatch>>,
    /// Collector, as large as the event worker's, for the observation a render borrower owes the
    /// pair it puts back (`Backend::render_direct`). Taken only with `try_lock`, so no borrower
    /// waits for another, and finished after the device mutex is released.
    #[pin]
    render_collector: Mutex<runtime::DeferredBatch>,
    /// Restrict each scheduler's submit queue to the highest-capacity CPUs (`asahi_max_capacity_cpus`)
    /// on heterogeneous topologies so run and free work stays off efficiency cores. Single-die M5
    /// parts leave legacy drm_sched submit queues unrestricted.
    pin_scheduler_cluster: bool,
    /// The CPU of the last publication, `u32::MAX` before the first.
    submitter: AtomicU32,
    #[pin]
    grow: Work<Shared, GROW_WORK>,
    #[pin]
    reclaim_work: Work<Shared, RECLAIM_WORK>,
    /// Nests inside the device mutex; detached mappings are dropped after both unlock.
    #[pin]
    reclaim: Mutex<runtime::teardown::ReclaimBatch>,
    /// Serializes detached firmware destruction with unbind. Stop paths only;
    /// normal publication and RTKit/fence handlers never acquire this lock.
    #[pin]
    stop: Mutex<()>,
    /// The device lock. `None` before boot completes and after detachment.
    #[pin]
    state: Mutex<Option<KBox<Firmware>>>,
    /// M5: the CPU frequency ceiling the thermal governor shares the SoC's heat with, and the
    /// fan boost. Never taken with `state` held.
    #[pin]
    actuators: Mutex<thermal::Actuators>,
    /// The port of the session in `state`; null before boot and once detachment begins.
    port: core::sync::atomic::AtomicPtr<port::Port>,
}

impl_has_work! {
    impl HasWork<Shared, EVENT_WORK> for Shared { self.work }
}

impl_has_delayed_work! {
    impl HasDelayedWork<Shared, POLL_WORK> for Shared { self.poll }
}
impl_has_hr_timer! {
    impl HasHrTimer<Self> for Shared {
        mode: RelativeMode<Monotonic>, field: self.rescan
    }
}
impl HrTimerCallback for Shared {
    type Pointer<'a> = Arc<Self>;

    fn run(this: ArcBorrow<'_, Self>, _ctx: HrTimerCallbackContext<'_, Self>) -> HrTimerRestart {
        let this: Arc<Self> = this.into();
        this.rescan_deadline_ns.store(0, Ordering::Release);
        if !this.sleeping()
            && !this.rescan_stopped.load(Ordering::Acquire)
            && !this.crashed.load(Ordering::Acquire)
        {
            this.queue_event_records();
        }
        HrTimerRestart::NoRestart
    }
}
impl_has_delayed_work! {
    impl HasDelayedWork<Shared, IDLE_WORK> for Shared { self.idle }
}
impl_has_delayed_work! {
    impl HasDelayedWork<Shared, HOUSEKEEPING_WORK> for Shared { self.housekeeping_timer }
}
impl_has_delayed_work! {
    impl HasDelayedWork<Shared, GOVERNOR_WORK> for Shared { self.governor }
}
impl WorkItem<GOVERNOR_WORK> for Shared {
    type Pointer = Arc<Shared>;
    fn run(this: Arc<Shared>) {
        this.governor_armed.store(false, Ordering::Release);
        // Sensor reads may sleep: take them before the device lock.
        let temp = thermal::hotspot_temperature_mc();
        let fans = this.actuators.lock().fans.boosted();
        let tick = {
            let mut state = this.state.lock();
            (*state).as_deref_mut().and_then(|firmware| firmware.governor_tick(temp, fans))
        };
        // Frequency QoS updates and SMC accesses may sleep: outside the device lock.
        let again = match tick {
            Some((again, advice, want_fans)) => {
                this.actuators.lock().apply(advice, want_fans, temp, now_ns());
                again
            }
            // The firmware stopped or crashed (Firmware::governor_tick), or is gone: every
            // actuator goes back at once, without the fan hold, and the work runs again until
            // they are back.
            None => this.actuators.lock().stop(),
        };
        if again {
            this.queue_governor();
        }
    }
}
impl_has_work! {
    impl HasWork<Shared, GROW_WORK> for Shared { self.grow }
}
impl_has_work! {
    impl HasWork<Shared, RECLAIM_WORK> for Shared { self.reclaim_work }
}
impl WorkItem<GROW_WORK> for Shared {
    type Pointer = Arc<Shared>;
    fn run(this: Arc<Shared>) {
        if this.sleeping() {
            return;
        }
        if let Err(error) = this.grow_render() {
            if this.state.lock().is_some() {
                dev_err!(
                    this.dev.as_ref(),
                    "Render parameter-buffer growth failed: {:?}\n",
                    error
                );
                this.lose_device_quietly();
            }
        }
        this.queue_events();
    }
}
impl WorkItem<RECLAIM_WORK> for Shared {
    type Pointer = Arc<Shared>;
    fn run(this: Arc<Shared>) {
        this.drain_reclaims();
        this.queue_events();
    }
}
impl WorkItem<POLL_WORK> for Shared {
    type Pointer = Arc<Shared>;
    fn run(this: Arc<Shared>) {
        if this.sleeping() {
            this.sleep_cancel_poll();
            return;
        }
        let result = {
            let mut state = this.state.lock();
            match (*state).as_deref_mut() {
                Some(firmware) if firmware.render_control_backpressured() => {
                    firmware.note_render_control_backpressure()
                }
                _ => Ok(()),
            }
        };
        // Only an elapsed one-millisecond timer consumes the retry budget.
        // Concurrent event IRQs can request a pass without aging the control.
        if result.is_err() {
            this.lose_device_quietly();
        } else {
            this.queue_events();
        }
    }
}
impl WorkItem<IDLE_WORK> for Shared {
    type Pointer = Arc<Shared>;
    fn run(this: Arc<Shared>) {
        this.queue_events();
    }
}
impl WorkItem<HOUSEKEEPING_WORK> for Shared {
    type Pointer = Arc<Shared>;
    fn run(this: Arc<Shared>) {
        if this.sleeping() {
            return;
        }
        this.queue_events();
    }
}

impl WorkItem<EVENT_WORK> for Shared {
    type Pointer = Arc<Shared>;

    fn run(this: Arc<Shared>) {
        this.run_runtime_events();
    }
}

/// Non-M5 G17 devices registered for immediate full-effort wakeups when a host thread begins
/// waiting on a pure-compute submission while Region C is below `FULL_EFFORT`.
///
/// Lock order: `Shared::state` -> `EFFORT_TARGETS`; `dma_fence->lock` -> `EFFORT_TARGETS` ->
/// workqueue pool lock. Always acquired with `spin_lock_irqsave` so it nests safely inside C
/// `dma_fence->lock` (`spin_lock_irqsave`) without altering caller IRQ state.
const MAX_EFFORT_TARGETS: usize = 4;

struct EffortTargets {
    lock: Opaque<kernel::bindings::spinlock_t>,
    slots: core::cell::UnsafeCell<[Option<Arc<Shared>>; MAX_EFFORT_TARGETS]>,
}

// SAFETY: Every access to `slots` holds `lock` with hardware IRQ save/restore.
unsafe impl Sync for EffortTargets {}

struct EffortTargetsGuard<'a> {
    targets: &'a EffortTargets,
    flags: kernel::ffi::c_ulong,
}

impl core::ops::Deref for EffortTargetsGuard<'_> {
    type Target = [Option<Arc<Shared>>; MAX_EFFORT_TARGETS];

    fn deref(&self) -> &Self::Target {
        // SAFETY: The guard holds `targets.lock` exclusively.
        unsafe { &*self.targets.slots.get() }
    }
}

impl core::ops::DerefMut for EffortTargetsGuard<'_> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        // SAFETY: The guard holds `targets.lock` exclusively.
        unsafe { &mut *self.targets.slots.get() }
    }
}

impl Drop for EffortTargetsGuard<'_> {
    fn drop(&mut self) {
        // SAFETY: `self.flags` came from `spin_lock_irqsave` on `self.targets.lock`.
        unsafe { kernel::bindings::spin_unlock_irqrestore(self.targets.lock.get(), self.flags) };
    }
}

impl EffortTargets {
    const fn new() -> Self {
        Self {
            lock: Opaque::uninit(),
            slots: core::cell::UnsafeCell::new([const { None }; MAX_EFFORT_TARGETS]),
        }
    }

    unsafe fn init(&self) {
        // SAFETY: Called once during module init before any GPU adapter probes.
        unsafe {
            kernel::bindings::__spin_lock_init(
                self.lock.get(),
                c_str!("g17::EFFORT_TARGETS").as_char_ptr(),
                kernel::static_lock_class!().as_ptr(),
            );
        }
    }

    fn lock(&self) -> EffortTargetsGuard<'_> {
        // SAFETY: `self.lock` was initialized once in `g17::init` before any probe.
        let flags = unsafe { kernel::bindings::spin_lock_irqsave(self.lock.get()) };
        EffortTargetsGuard {
            targets: self,
            flags,
        }
    }
}

static EFFORT_TARGETS: EffortTargets = EffortTargets::new();
/// Registered non-M5 devices whose Region C effort is currently below `FULL_EFFORT`.
static BELOW_FULL_COUNT: AtomicU32 = AtomicU32::new(0);

/// # Safety
///
/// Called exactly once per module instance, before any platform adapter is registered.
pub(crate) unsafe fn init() {
    // SAFETY: Single-call module initialization invariant upheld by caller.
    unsafe { EFFORT_TARGETS.init() };
}

fn register_effort_target(shared: &Arc<Shared>) {
    if !shared.tracks_effort_wake {
        return;
    }
    let mut targets = EFFORT_TARGETS.lock();
    if let Some(slot) = targets.iter_mut().find(|slot| slot.is_none()) {
        *slot = Some(shared.clone());
        if !shared.full_effort_published.load(Ordering::Acquire) {
            BELOW_FULL_COUNT.fetch_add(1, Ordering::AcqRel);
        }
    }
}

fn unregister_effort_target(shared: &Arc<Shared>) {
    if !shared.tracks_effort_wake {
        return;
    }
    let removed = {
        let mut targets = EFFORT_TARGETS.lock();
        let mut found = None;
        for slot in targets.iter_mut() {
            if slot
                .as_ref()
                .is_some_and(|entry| Arc::ptr_eq(entry, shared))
            {
                found = slot.take();
                if !shared.full_effort_published.load(Ordering::Acquire) {
                    BELOW_FULL_COUNT.fetch_sub(1, Ordering::AcqRel);
                }
                break;
            }
        }
        found
    };
    // Drop outside the spinlock; caller also retains `shared`.
    drop(removed);
}

/// Wakes any submission-capable device still below `FULL_EFFORT` so a newly waited pure-compute
/// dispatch lifts Region C effort to `FULL_EFFORT` immediately instead of waiting 16 ms.
/// Safe in atomic `dma_fence->lock` context: lock-free once already at `FULL_EFFORT`, and
/// `EFFORT_TARGETS` keeps every `Arc<Shared>` refcount >= 2 across `queue_event_records()`.
pub(super) fn wake_for_compute_waiter() {
    if BELOW_FULL_COUNT.load(Ordering::Acquire) == 0 {
        return;
    }
    let targets = EFFORT_TARGETS.lock();
    for shared in targets.iter().flatten() {
        if !shared.full_effort_published.load(Ordering::Acquire)
            && !shared.sleeping()
            && !shared.crashed.load(Ordering::Acquire)
        {
            shared.queue_event_records();
        }
    }
}

/// `arch_scale_cpu_capacity()` of `cpu`: `SCHED_CAPACITY_SCALE` on the most capable CPUs, and on
/// every CPU where nothing describes their capacities.
fn cpu_capacity(cpu: kernel::cpu::CpuId) -> u32 {
    unsafe extern "C" {
        fn asahi_cpu_capacity(cpu: u32) -> u32;
    }
    // SAFETY: `cpu` is a valid CPU ID by its type invariant; the C function only reads the
    // per-CPU capacity.
    unsafe { asahi_cpu_capacity(cpu.as_u32()) }
}

impl Shared {
    fn set_full_effort_published(&self, full: bool) {
        if !self.tracks_effort_wake || self.full_effort_published.load(Ordering::Relaxed) == full {
            return;
        }
        let targets = EFFORT_TARGETS.lock();
        let registered = targets
            .iter()
            .flatten()
            .any(|entry| core::ptr::eq(Arc::as_ptr(entry), self));
        if registered && self.full_effort_published.swap(full, Ordering::AcqRel) != full {
            if full {
                BELOW_FULL_COUNT.fetch_sub(1, Ordering::AcqRel);
            } else {
                BELOW_FULL_COUNT.fetch_add(1, Ordering::AcqRel);
            }
        }
    }

    fn drm(&self) -> Result<AsahiDevRef> {
        self.drm.lock().as_ref().cloned().ok_or(ENODEV)
    }

    fn release_drm(&self) {
        // The final put may call device-release callbacks. Never run those with
        // the reference-slot mutex held.
        let retired = self.drm.lock().take();
        drop(retired);
    }

    /// Wakes the waiters for a returned pair, binding or capacity change.
    fn note_changed(&self) {
        self.renders.notify();
        self.progress.notify();
    }

    /// The session's port, valid while `lease` is held: shutdown and device loss join every
    /// lease before they detach the session.
    fn port<'a>(&self, lease: &'a preparation::Lease) -> Option<&'a port::Port> {
        let _ = lease;
        // SAFETY: The pointer is published before the session becomes reachable and cleared
        // only after every lease has been joined, so it names a live port for 'a.
        unsafe { self.port.load(Ordering::Acquire).as_ref() }
    }

    /// Called after joining every preparation lease, before the session is detached.
    fn forget_port(&self) {
        self.port.store(core::ptr::null_mut(), Ordering::Release);
    }

    /// Queues the event worker for a pass that runs every housekeeping step. Callable from any
    /// context.
    fn queue_events(self: &Arc<Self>) {
        self.housekeeping.store(true, Ordering::Release);
        self.queue_event_records();
    }

    /// After a hibernation cold boot: the freeze path cancelled the poll, idle
    /// and housekeeping timers and the rescan hrtimer. Re-arm them the way a
    /// fresh probe does after `queue_events`.
    fn rearm_after_cold_boot(self: &Arc<Self>) {
        self.housekeeping_ns.store(0, Ordering::Release);
        self.cancel_rescan();
        self.queue_events();
        self.queue_poll();
        self.queue_housekeeping(1_000_000);
        // wait_render_busy blocks on this same Availability. Advance it after
        // the cold boot so a sample taken against the pre-image generation does
        // not wait for a wakeup that belongs to the old epoch.
        self.renders.notify();
    }

    /// Queues the event worker for firmware records alone: completions, or records that arrived
    /// during a pass. The pass skips the housekeeping that nothing needs (see
    /// `runtime_event_turn`). Callable from any context.
    fn queue_event_records(self: &Arc<Self>) {
        if !self.submission_enabled {
            return;
        }
        let rt = self.rt_events.load(Ordering::Acquire);
        if !rt.is_null() {
            // SAFETY: `rt` stays allocated until `Drop for Shared` runs; `stop` serializes queueing under its spinlock.
            unsafe { asahi_g17_rt_events_queue(rt) };
            return;
        }
        // Here when the submitter shares this CPU's cluster: waking a worker elsewhere would only
        // add a wakeup to every completion. Already queued if this fails, which is just as good.
        let here = kernel::cpu::CpuId::current();
        let _ = match self.submitter() {
            Some(cpu) if !kernel::cpumask::Cpumask::cluster_of(here).test(cpu) => {
                self.events.enqueue_on::<Arc<Shared>, EVENT_WORK>(cpu, self.clone())
            }
            _ => self.events.enqueue::<Arc<Shared>, EVENT_WORK>(self.clone()),
        };
    }

    pub(super) fn flush_rt_events(&self) {
        let rt = self.rt_events.load(Ordering::Acquire);
        if !rt.is_null() {
            // SAFETY: `rt` stays allocated until `PinnedDrop for Shared` runs; `flush`
            // serializes against `stop` under its mutex while `rt->worker` is live.
            unsafe { asahi_g17_rt_events_flush(rt) };
        }
    }

    fn flush_event_workers(&self) {
        // SAFETY: An initialized, pinned work field of this Shared.
        unsafe { kernel::bindings::flush_work(Work::raw_get(&self.work)) };
        self.flush_rt_events();
    }

    fn stop_rt_events(&self) {
        let rt = self.rt_events.load(Ordering::Acquire);
        if !rt.is_null() {
            // SAFETY: `rt` stays allocated until `Drop for Shared`; `stop` marks it stopping
            // under its spinlock and synchronously destroys the worker before returning the
            // held `Arc<Shared>` pointer at most once.
            let raw = unsafe { asahi_g17_rt_events_stop(rt) };
            if !raw.is_null() {
                drop(unsafe { Arc::<Shared>::from_raw(raw.cast()) });
            }
        }
    }

    /// The queue for the schedulers' timeout work, which signals the fences of timed-out jobs.
    pub(super) fn fence_queue(&self) -> Arc<workqueue::OwnedQueue> {
        self.events.clone()
    }

    /// The queue of [`Self::events`].
    ///
    /// On M5 the queue is unbound. [`Self::queue_event_records`] queues the event work where the
    /// completion is taken when that is in the cluster of the CPU that last published work, and
    /// aims it at that CPU otherwise. On an unbound queue either only selects the affinity pod,
    /// the CPUs sharing that L2, and the scheduler wakes the worker on an idle CPU of the pod:
    /// beside the submitter and on its die, wherever the completion interrupt was taken. On a
    /// per-CPU queue the worker would run on the submitting CPU itself whenever the interrupt is
    /// taken there and, with the higher priority, preempt the submitter for every completion,
    /// often in the middle of a publication holding the locks the event work takes next. As
    /// their owner would not be running, the worker could not spin on them: it would sleep until
    /// the submitter unlocks and then preempt it again, two context switches of the submitter per
    /// completion.
    ///
    /// Otherwise the queue is per-CPU and the event work runs on the CPU it is queued on, as on
    /// `system_highpri_wq`.
    fn new_events_queue(m5: bool) -> Result<workqueue::OwnedQueue> {
        if m5 {
            workqueue::OwnedQueue::new_unbound_reclaim(c"aurora_g17_events", true)
        } else {
            workqueue::OwnedQueue::new_percpu_reclaim(c"aurora_g17_events", true)
        }
    }

    /// Whether each scheduler's submit queue should be restricted to the most capable CPUs (all
    /// but single-die M5).
    pub(super) fn pin_scheduler_cluster(&self) -> bool {
        self.pin_scheduler_cluster
    }

    /// Records the publishing CPU for the event work's placement.
    ///
    /// A CPU below the highest capacity is recorded only while no submitter is: the event work is
    /// aimed at the recorded CPU, and one publication from an efficiency core, made while the
    /// submitting thread passes through it, would otherwise move the completion handling there.
    fn note_submitter(&self) {
        let cpu = kernel::cpu::CpuId::current();
        let recorded = self.submitter.load(Ordering::Relaxed);
        // The completion side reads this line; write it only when the submitter moves.
        if recorded == cpu.as_u32()
            || (recorded != u32::MAX && cpu_capacity(cpu) < kernel::bindings::SCHED_CAPACITY_SCALE)
        {
            return;
        }
        self.submitter.store(cpu.as_u32(), Ordering::Relaxed);
    }

    fn submitter(&self) -> Option<kernel::cpu::CpuId> {
        kernel::cpu::CpuId::from_u32(self.submitter.load(Ordering::Relaxed))
    }

    fn queue_grow(self: &Arc<Self>) {
        let _ = workqueue::system_dfl().enqueue::<Arc<Self>, GROW_WORK>(self.clone());
    }

    fn queue_reclaims(self: &Arc<Self>) {
        let _ = workqueue::system_dfl().enqueue::<Arc<Self>, RECLAIM_WORK>(self.clone());
    }

    fn drain_reclaims(self: &Arc<Self>) {
        let mut reclaimed = false;
        loop {
            let next = self.reclaim.lock().take_one();
            let Some(next) = next else {
                break;
            };
            next.finish();
            reclaimed = true;
        }
        if reclaimed {
            // Context release returns its execution root off-lock. The next
            // device pass can now detach idle compute aliases and their QoS
            // leases, without depending on a new client's submission/event.
            self.queues.notify();
            self.queue_events();
        }
    }

    fn disable_work<const ID: u64>(self: &Arc<Self>, work: &Work<Self, ID>) {
        // SAFETY: Callers pass this Shared's initialized pinned work field.
        // Disabling joins a running callback and prevents subsequent enqueue.
        let cancelled = unsafe { kernel::bindings::disable_work_sync(Work::raw_get(work)) };
        if cancelled {
            // SAFETY: Cancelling the pending callback leaves its one enqueue-
            // transferred Arc to reclaim; the callback can no longer consume it.
            drop(unsafe { Arc::from_raw(Arc::as_ptr(self)) });
        }
    }

    fn queue_poll(self: &Arc<Self>) {
        // Sub-ms retirement rescan hrtimer: avoids 1-jiffy (4 ms at HZ=250) stalls when a
        // completion's stamps or ring cursors lag its event notification.
        const RESCAN_POLL_US: i64 = 50;
        const RESCAN_POLL_NS: u64 = (RESCAN_POLL_US as u64) * 1_000;
        if !self.submission_enabled
            || self.sleeping()
            || self.rescan_stopped.load(Ordering::Acquire)
            || self.crashed.load(Ordering::Acquire)
        {
            return;
        }
        let now = now_ns();
        let armed_ns = self.rescan_deadline_ns.load(Ordering::Acquire);
        if armed_ns != 0 && armed_ns > now {
            return;
        }
        let mut handle = self.rescan_handle.lock();
        if self.sleeping()
            || self.rescan_stopped.load(Ordering::Acquire)
            || self.crashed.load(Ordering::Acquire)
        {
            return;
        }
        let armed_ns = self.rescan_deadline_ns.load(Ordering::Acquire);
        if armed_ns != 0 && armed_ns > now {
            return;
        }
        drop(handle.take());
        self.rescan_deadline_ns
            .store(now.saturating_add(RESCAN_POLL_NS), Ordering::Release);
        *handle = Some(self.clone().start(Delta::from_micros(RESCAN_POLL_US)));
    }

    fn cancel_rescan(&self) {
        let mut handle = self.rescan_handle.lock();
        self.rescan_deadline_ns.store(0, Ordering::Release);
        drop(handle.take());
    }

    fn disable_rescan(&self) {
        self.rescan_stopped.store(true, Ordering::Release);
        self.cancel_rescan();
    }

    fn queue_poll_after(self: &Arc<Self>, delay_ms: u32) {
        let _ = workqueue::system_highpri()
            .enqueue_delayed::<Arc<Self>, POLL_WORK>(self.clone(), msecs_to_jiffies(delay_ms));
    }

    fn queue_governor(self: &Arc<Self>) {
        if !self.governor_armed.swap(true, Ordering::AcqRel) {
            let _ = workqueue::system_dfl().enqueue_delayed::<Arc<Self>, GOVERNOR_WORK>(
                self.clone(), msecs_to_jiffies(thermal::PERIOD_MS));
        }
    }

    /// M5: work was published. Arms the thermal governor while it is requested. Called at
    /// actual publication, by publishers with or without the device mutex; callable from any
    /// context.
    pub(super) fn note_gpu_activity(self: &Arc<Self>) {
        if self.governs && thermal::requested() {
            self.note_gpu_activity_at(now_ns());
        }
    }

    pub(super) fn note_gpu_activity_at(self: &Arc<Self>, now: u64) {
        if self.governs && thermal::requested() {
            self.governor_activity_ns.store(now.max(1), Ordering::Release);
            self.queue_governor();
        }
    }

    fn queue_idle(self: &Arc<Self>, delay_ns: u64) {
        // Effort::idle bounds this by the 16 ms idle interval. Round up so a
        // timer never changes the firmware effort word before that deadline.
        let delay_ms = delay_ns.div_ceil(1_000_000).min(u64::from(u32::MAX)) as u32;
        let _ = workqueue::system_highpri()
            .enqueue_delayed::<Arc<Self>, IDLE_WORK>(self.clone(), msecs_to_jiffies(delay_ms));
    }

    fn queue_housekeeping(self: &Arc<Self>, delay_ns: u64) {
        let delay_ms = delay_ns
            .div_ceil(1_000_000)
            .clamp(1, u64::from(u32::MAX)) as u32;
        let _ = workqueue::system_highpri().enqueue_delayed::<Arc<Self>, HOUSEKEEPING_WORK>(
            self.clone(),
            msecs_to_jiffies(delay_ms),
        );
    }

    fn disable_timer<const ID: u64>(self: &Arc<Self>, timer: &DelayedWork<Self, ID>) {
        // SAFETY: Every caller passes one of this Shared's initialized pinned
        // timer fields. raw_as_work points into its delayed_work; the C call
        // disables future enqueues, cancels pending work and joins execution.
        let cancelled = unsafe {
            let work = Work::raw_get(DelayedWork::raw_as_work(timer));
            let delayed = kernel::container_of!(work, kernel::bindings::delayed_work, work);
            kernel::bindings::disable_delayed_work_sync(delayed)
        };
        if cancelled {
            // SAFETY: The cancelled pending callback owned exactly one Arc
            // transferred by enqueue_delayed. It cannot run to reclaim it.
            drop(unsafe { Arc::from_raw(Arc::as_ptr(self)) });
        }
    }

    /// Marks the device lost without a crash log.
    fn lose_device_quietly(self: &Arc<Self>) {
        self.preparations.fail();
        if !self.crashed.swap(true, Ordering::AcqRel) {
            dev_err!(self.dev.as_ref(), "GPU runtime stopped, device lost\n");
        }
        self.queue_events();
    }

    /// Marks the device lost after a coprocessor crash and publishes a crash dump.
    ///
    /// The firmware cannot be restarted: outstanding and future work fails.
    fn lose_device(self: &Arc<Self>, role: Role, crashlog: Option<&[u8]>) {
        self.preparations.fail();
        self.crashed.store(true, Ordering::Release);
        dev_err!(
            self.dev.as_ref(),
            "GPU firmware ({:?}) crashed, device lost (crash log {} bytes)\n",
            role,
            crashlog.map_or(0, |log| log.len())
        );

        // The GPU dev coredump support this used is gone; the crash log is not published.
        let _ = crashlog;
        self.queue_events();
    }
}

/// A G17 GPU.
pub(crate) struct Gpu {
    cfg: &'static Config,
    id: regs::G17Id,
    max_frequency_khz: u32,
    geometry: mmu::UatGeometry,
    ids: gpu::SequenceIDs,
    shared: Arc<Shared>,
    stats: Arc<crate::stats::StatsSnapshot>,
    _capacity: Pin<KBox<kernel::debugfs::File<capacity::View>>>,
    _reports: Pin<KBox<kernel::debugfs::File<reports::View>>>,
    _power: Pin<KBox<kernel::debugfs::File<reports::PowerView>>>,
    _firmware_log: Pin<KBox<kernel::debugfs::File<reports::FirmwareLogView>>>,
    _hardware_data: Pin<KBox<kernel::debugfs::File<reports::HardwareDataView>>>,
}

impl Gpu {
    /// Boots the firmware of a G17 GPU.
    pub(crate) fn new(
        pdev: &platform::Device<Core<'_>>,
        dev: &AsahiDrmDevice,
        cfg: &'static Config,
        regs: regs::G17Resources,
        id: regs::G17Id,
        mut probe: sleep::Probe<'_>,
    ) -> Result<Arc<Gpu>> {
        let active_cores: u32 = id.core_masks.iter().map(|mask| mask.count_ones()).sum();
        let (variant, build_cfg) =
            Self::firmware_variant(dev, &cfg.firmware, (id.num_clusters, active_cores))?;
        // A build with its own configuration of the SoC runs with that one.
        let cfg = build_cfg.unwrap_or(cfg);
        let calibration = if variant.graph == fw::variant::InitGraph::V25G83 {
            let calibration = if cfg.requires_calibration() {
                Some(
                    calibration::Calibration::read(dev, id.num_clusters).inspect_err(|_| {
                        dev_err!(
                            dev.as_ref(),
                            "Missing or invalid v2 GPU calibration ({} clusters, {:#x})\n",
                            id.num_clusters,
                            cfg.chip_id
                        );
                    })?,
                )
            } else {
                calibration::Calibration::read_opt(dev, id.num_clusters).inspect_err(|_| {
                    dev_err!(
                        dev.as_ref(),
                        "Invalid GPU calibration handoff for {}-cluster chip {:#x}\n",
                        id.num_clusters,
                        cfg.chip_id
                    );
                })?
            };
            if let Some(ref calibration) = calibration {
                calibration.check_cores(&id.core_masks)?;
                let mut windows = KVec::with_capacity(cfg.windows.len(), GFP_KERNEL)?;
                windows.extend_from_slice(cfg.windows, GFP_KERNEL)?;
                calibration.apply_mcc(&mut windows)?;
                calibration.check_opps(&initdata::InitData::opps(
                    dev,
                    cfg.opps,
                    id.num_clusters,
                )?)?;
            }
            calibration
        } else {
            None
        };
        if id.family != cfg.identity.family
            || id.variant != cfg.identity.variant
            || id.num_dies != cfg.identity.num_dies
        {
            dev_err!(
                dev.as_ref(),
                "Unexpected GPU family {:#x} variant {:#x} with {} dies\n",
                id.family,
                id.variant,
                id.num_dies
            );
            return Err(ENODEV);
        }
        let m5 = cfg.profile.is_m5();
        if m5 {
            // The M5 graph builds the InitData layouts the firmware build names. A build that
            // names none is refused here, before anything is written to the GPU.
            if variant.m5_layouts.is_none() {
                dev_err!(
                    dev.as_ref(),
                    "No M5 InitData layouts for this GPU firmware build ({:?})\n",
                    variant.m5_layouts
                );
                return Err(ENODEV);
            }
            let board = cfg.m5.ok_or(EINVAL)?;
            J813_FORMS.store(board.j813_forms(), core::sync::atomic::Ordering::Relaxed);
            // Hold the J813's GFX power domain for the session, as the G15 and G16 paths do
            // for theirs. Without a hold genpd gates it once it finds no active consumer, and
            // the GPU's cores can never come up: ps_gfx reads target 0xf with actual 0 while
            // the coprocessors run out of their own always-on island and report the GPU busy.
            if cfg.chip_id == 0x8142 {
                extern "C" {
                    fn asahi_j813_hold_power(dev: *mut core::ffi::c_void) -> core::ffi::c_int;
                    fn asahi_j813_power_on_gfx() -> core::ffi::c_int;
                }
                // SAFETY: `dev` is this probe's device; runtime-PM accounting has no other
                // requirement.
                kernel::error::to_result(unsafe {
                    asahi_j813_hold_power(pdev.as_ref().as_raw().cast())
                })
                .inspect_err(|e| dev_err!(dev.as_ref(), "M5: no GFX power hold: {:?}\n", e))?;
                // SAFETY: the helper only ioremaps and pokes the T8142 PMGR GPU power-state
                // register.
                kernel::error::to_result(unsafe { asahi_j813_power_on_gfx() })
                    .inspect_err(|e| dev_err!(dev.as_ref(), "M5: GFX domain not powered: {:?}\n", e))?;
            }
            // The M5 layouts are sized for every core slot of the board, fused-off cores
            // included, so the GPU is matched on clusters and slots, not on enabled cores.
            if id.num_clusters != board.clusters || id.num_clusters * id.num_cores != board.gpu_cores
            {
                dev_err!(
                    dev.as_ref(),
                    "M5 board expects {} clusters of {} core slots, the GPU reports {} x {}\n",
                    board.clusters,
                    board.gpu_cores / board.clusters,
                    id.num_clusters,
                    id.num_cores
                );
                return Err(ENODEV);
            }
            fw::m5::pool::select_render_pool(board);
            buffer::compact::select_window(board);
            thermal::select_board(board);
            pairs::select_board(board);
        } else if variant.multi_pair_render && id.num_clusters >= 4 {
            pairs::select_clusters(id.num_clusters);
        }

        let geometry = mmu::UatGeometry {
            ias: cfg.uat_ias,
            oas: cfg.uat_oas,
        };
        let max_frequency_khz = if m5 {
            cfg.m5.ok_or(EINVAL)?.perf_states[13].0 * 1000
        } else {
            Self::max_frequency_khz(dev)?
        };
        let node = dev.as_ref().as_ref().of_node().ok_or(EIO)?;
        let idle_delay =
            power::idle_delay(node.get_opt_property(c_str!("apple,idle-off-delay-ms"))?)?;
        power::IDLE_HOLD_MS.store(idle_delay, Ordering::Relaxed);
        dev_info!(
            dev.as_ref(),
            "GPU idle power-off delay: {} ms\n",
            idle_delay
        );
        let channels = availability::Availability::new()?;
        let progress = availability::Availability::new()?;
        let queues = availability::Availability::new()?;
        let preparations = preparation::Gate::with_waiters(Some(progress.clone()))?;
        let renders = availability::Availability::new()?;
        let traversal = runtime::traversal::Gate::new()?;
        let reclaim = runtime::teardown::ReclaimBatch::new()?;
        // Firmware command timestamps count the system time base at its own 24 MHz, not at
        // the CPU counter's rate (CNTFRQ_EL0 is 1 GHz on T6040 and T8140).
        let feed = feed::Feed::new(
            cfg.feed_policy,
            crate::hw::t8140::resources::COMMAND_TIMESTAMP_HZ,
        )?;
        let alternate = cfg.core_layout.cores.is_some_and(|(clusters, cores)| {
            clusters == id.num_clusters
                && cores != active_cores
                && cfg.core_layout.alternate_core_masks.is_some_and(|(slots, enabled)| {
                    id.num_cores == slots
                        && id.core_masks.len() == clusters as usize
                        && id.core_masks.iter().all(|mask| mask.count_ones() == enabled)
                })
        });
        if cfg
            .core_layout
            .cores
            .is_some_and(|cores| cores != (id.num_clusters, active_cores))
            && !alternate
        {
            dev_err!(
                dev.as_ref(),
                "Unsupported GPU core layout: {} clusters with {} cores\n",
                id.num_clusters,
                active_cores
            );
            return Err(ENODEV);
        }
        if alternate {
            dev_warn!(
                dev.as_ref(),
                "Experimental GPU topology admission: command-buffer offsets are not yet validated\n"
            );
        }
        let render_policy = if m5 { Some(render_resources::M5Policy::new(&id)?) } else { None };
        // The bare-metal M5 boot runs both engines; other M5 profiles take no submission.
        let submits = !m5 || cfg.profile == FirmwareProfile::M5PublishedRoots;
        let events = Arc::new(Shared::new_events_queue(m5)?, GFP_KERNEL)?;
        let frequencies =
            Self::state_frequencies(dev, cfg, variant, id.num_clusters, calibration.as_ref())?;
        let max_pstate = frequencies
            .as_ref()
            .map_or(0, stats::StateFrequencies::max_pstate);
        let worker_deferred = runtime::DeferredBatch::worker()?;
        let render_collector = runtime::DeferredBatch::worker()?;
        let shared = Arc::pin_init(
            pin_init!(Shared {
                drm <- new_mutex!(Some(dev.into()), "g17::Shared::drm"),
                dev: dev.as_ref().as_ref().into(),
                firmware_render_barriers: cfg.firmware_render_barriers,
                clusters: id.num_clusters,
                active_cores,
                variant,
                max_pstate,
                operand_state: &cfg.core_layout.operand_state,
                m5_board: cfg.m5.filter(|_| m5),
                deflake: cfg.core_layout.deflake,
                compute_blocks: cfg.core_layout.compute_blocks,
                descriptor_flags: [id.perf_control, id.perf_map[0]],
                submission_enabled: submits,
                firmware_test: !submits,
                render_policy,
                crashed: AtomicBool::new(false),
                sleeping: AtomicBool::new(false),
                sleep_gate: AtomicBool::new(false),
                sleep_cancel_deadline: AtomicU64::new(0),
                boot_memory <- new_mutex!(None, "g17::Shared::boot_memory"),
                sleep_ps: AtomicU32::new(0),
                sleep_commit: core::sync::atomic::AtomicPtr::new(core::ptr::null_mut()),
                feed,
                feed_work <- new_work!("g17::Shared::feed_work"),
                rt_events: core::sync::atomic::AtomicPtr::new(core::ptr::null_mut()),
                preparations,
                channels,
                progress,
                queues,
                renders,
                traversal,
                compute_demand: AtomicU32::new(0),
                work <- new_work!("g17::Shared::work"),
                housekeeping: AtomicBool::new(true),
                housekeeping_ns: AtomicU64::new(0),
                reports_ns: AtomicU64::new(0),
                poll <- new_delayed_work!("g17::Shared::poll"),
                rescan_stopped: AtomicBool::new(false),
                rescan_deadline_ns: AtomicU64::new(0),
                rescan <- HrTimer::new(),
                rescan_handle <- new_mutex!(None, "g17::Shared::rescan_handle"),
                idle <- new_delayed_work!("g17::Shared::idle"),
                housekeeping_timer <- new_delayed_work!("g17::Shared::housekeeping_timer"),
                governs: m5,
                tracks_effort_wake: submits,
                full_effort_published: AtomicBool::new(false),
                governor <- new_delayed_work!("g17::Shared::governor"),
                governor_armed: AtomicBool::new(false),
                governor_activity_ns: AtomicU64::new(0),
                events,
                worker_deferred <- new_mutex!(
                    Some(worker_deferred),
                    "g17::Shared::worker_deferred"
                ),
                render_collector <- new_mutex!(render_collector, "g17::Shared::render_collector"),
                pin_scheduler_cluster: !m5 || id.num_dies > 1,
                submitter: AtomicU32::new(u32::MAX),
                grow <- new_work!("g17::Shared::grow"),
                reclaim_work <- new_work!("g17::Shared::reclaim_work"),
                reclaim <- new_mutex!(reclaim, "g17::Shared::reclaim"),
                stop <- new_mutex!((), "g17::Shared::stop"),
                state <- new_mutex!(None, "g17::Shared::state"),
                compute_provision <- new_mutex!((), "g17 compute provisioning"),
                actuators <- new_mutex!(thermal::Actuators::new(), "g17::Shared::actuators"),
                port: core::sync::atomic::AtomicPtr::new(core::ptr::null_mut()),
            }),
            GFP_KERNEL,
        )?;
        let directory = kernel::debugfs::Dir::new(c"aurora-g17");
        let capacity = KBox::pin_init(
            directory.read_only_file(c"capacity", capacity::View(shared.clone())),
            GFP_KERNEL,
        )?;
        let reports = KBox::pin_init(
            directory.read_only_file(c"firmware_reports", reports::View(shared.clone())),
            GFP_KERNEL,
        )?;
        let power = KBox::pin_init(
            directory.read_only_file(c"power", reports::PowerView(shared.clone())),
            GFP_KERNEL,
        )?;
        let firmware_log = KBox::pin_init(
            directory.read_only_file(c"firmware_log", reports::FirmwareLogView(shared.clone())),
            GFP_KERNEL,
        )?;
        let hardware_data = KBox::pin_init(
            directory.read_only_file(c"hardware_data", reports::HardwareDataView(shared.clone())),
            GFP_KERNEL,
        )?;
        let stats = Arc::new(
            crate::stats::StatsSnapshot {
                qualified_reader: Some(crate::stats::QualifiedReader::G17(stats::Reader(
                    shared.clone(),
                    frequencies,
                ))),
                ..Default::default()
            },
            GFP_KERNEL,
        )?;
        let gpu = Arc::new(
            Gpu {
                cfg,
                id,
                max_frequency_khz,
                geometry,
                ids: Default::default(),
                shared,
                stats,
                _capacity: capacity,
                _reports: reports,
                _power: power,
                _firmware_log: firmware_log,
                _hardware_data: hardware_data,
            },
            GFP_KERNEL,
        )?;
        if submits {
            let raw = Arc::into_raw(gpu.shared.clone()).cast_mut().cast();
            // SAFETY: `raw` is a valid `Arc<Shared>` reference released in `stop_rt_events()`.
            // `gpu` is already constructed, so `Gpu::drop()` -> `shutdown()` stops the worker
            // and drops `raw` even if `Self::boot()` fails, while installing it before
            // `Self::boot()` prevents early RTKit events from racing `self.work` against it.
            let rt = unsafe { asahi_g17_rt_events_create(rt_events_thunk, raw) };
            if rt.is_null() {
                // SAFETY: Creation failed so nobody owns `raw`.
                drop(unsafe { Arc::<Shared>::from_raw(raw.cast()) });
            } else {
                gpu.shared.rt_events.store(rt, Ordering::Release);
            }
        }
        let firmware = Self::boot(pdev, dev, cfg, regs, geometry, &gpu.shared, &mut probe)?;
        *gpu.shared.boot_memory.lock() = probe.dismiss();
        gpu.shared
            .port
            .store(Arc::as_ptr(&firmware.port).cast_mut(), Ordering::Release);
        *gpu.shared.state.lock() = Some(firmware);
        register_effort_target(&gpu.shared);
        gpu.shared.queue_events();
        Ok(gpu)
    }

    /// Returns the variant of the loaded firmware build and the configuration it runs with, if
    /// it has its own.
    ///
    /// Exact SHA-256 matches are always preferred. If no pinned digest matches, falls back only
    /// within the reported macOS `major.minor` (and matching core layout) when every pinned build
    /// in that scope uses the same `variant`, logging a warning with the measured identity.
    /// Refuses cross-minor, ambiguous-variant, and unversioned images before writing to the GPU.
    ///
    /// Builds can admit the same image with configurations measured on different core layouts.
    /// The first identified build whose configuration admits `cores` (clusters and enabled
    /// cores, as probed) is chosen, else the first identified one, whose core check then
    /// refuses the GPU.
    fn firmware_variant(
        dev: &AsahiDrmDevice,
        firmware: &fw::variant::Firmware,
        cores: (u32, u32),
    ) -> Result<(&'static fw::Variant, Option<&'static Config>)> {
        let (builds, unmeasured) = match firmware {
            fw::variant::Firmware::Fixed(variant) => return Ok((variant, None)),
            fw::variant::Firmware::Identified(builds) => (builds, None),
            fw::variant::Firmware::IdentifiedOrUnmeasured { builds, unmeasured } => {
                (builds, Some(*unmeasured))
            }
        };
        let version = Self::os_firmware_version(dev);
        // iBoot strings can be shared by OS releases. Prefer the reported release's
        // candidate first so exact matches resolve quickly; only fall back to version
        // matching after every pinned digest has been checked.
        let preferred = builds
            .iter()
            .filter(|build| Some(build.os_version) == version);
        let others = builds
            .iter()
            .filter(|build| Some(build.os_version) != version);
        // Measure the loaded TEXT once and try each build against it.
        let mut measured = match (Self::fw_text_described(dev), unmeasured) {
            // An older loader: no fw-text region at all, at the one release that ran without it.
            // Such loaders write no GPU node version on T8140; /chosen names the boot's release.
            (false, Some(build))
                if version.or_else(Self::chosen_os_version) == Some(build.os_version) =>
            {
                dev_info!(
                    dev.as_ref(),
                    "GPU firmware: {} (boot loader gives no fw-text region; not measured)\n",
                    build.name
                );
                return Ok((build.variant, build.config));
            }
            _ => Self::measure_text(dev)?,
        };
        let admits = |build: &fw::variant::Build| {
            build.config.is_none_or(|config| {
                config
                    .core_layout
                    .cores
                    .is_none_or(|measured| measured == cores)
            })
        };
        let mut identified = None;
        for build in Iterator::chain(preferred, others) {
            let Some(image) = measured.find(build.images) else {
                continue;
            };
            if admits(build) {
                identified = Some((build, image));
                break;
            }
            identified.get_or_insert((build, image));
        }
        if let Some((build, image)) = identified {
            dev_info!(dev.as_ref(), "GPU firmware build: {}\n", image.name);
            dev_info!(dev.as_ref(), "GPU firmware: {}\n", build.name);
            return Ok((build.variant, build.config));
        }
        let identity = measured.identity(builds.iter().flat_map(|build| build.images));
        let reported = version.or_else(Self::chosen_os_version);
        if let Some(reported) = reported {
            let mut same_minor = builds.iter().filter(|build| {
                build.os_version[0] == reported[0]
                    && build.os_version[1] == reported[1]
                    && admits(build)
            });
            if let Some(first) = same_minor.next() {
                let mut best = first;
                let mut uniform_variant = true;
                for build in same_minor {
                    if !core::ptr::eq(build.variant, first.variant) {
                        uniform_variant = false;
                        break;
                    }
                    let b_le = build.os_version <= reported;
                    let c_le = best.os_version <= reported;
                    if (b_le != c_le && b_le)
                        || (b_le == c_le && build.os_version > best.os_version)
                    {
                        best = build;
                    }
                }
                if uniform_variant {
                    dev_warn!(
                        dev.as_ref(),
                        "GPU firmware build {} not pinned; falling back to {} (macOS {}.{}.{})\n",
                        identity,
                        best.name,
                        reported[0],
                        reported[1],
                        reported[2]
                    );
                    return Ok((best.variant, best.config));
                }
            }
        }
        dev_err!(dev.as_ref(), "unsupported GPU firmware build: {}\n", identity);
        // Builds that differ only in their core layout share an image: list each image once.
        // Compare by name and digest; the address of a `const`-promoted entry is not unique.
        let images = || builds.iter().flat_map(|build| build.images);
        for (i, image) in images().enumerate() {
            if !images()
                .take(i)
                .any(|seen| (seen.name, seen.text_sha256) == (image.name, image.text_sha256))
            {
                dev_err!(dev.as_ref(), "supported: {}\n", image.name);
            }
        }
        dev_err!(
            dev.as_ref(),
            "Unsupported GPU firmware image (reported macOS version {:?})\n",
            reported
        );
        Err(ENODEV)
    }

    /// The boot firmware's macOS release from `/chosen` (`aurora,os-fw-version`, else
    /// `asahi,os-fw-version`, such as "26.6.2"), as (major, minor, patch). Only gates
    /// [`fw::variant::Firmware::IdentifiedOrUnmeasured`]'s unmeasured build; anything that is
    /// not two or three numbers is `None`.
    fn chosen_os_version() -> Option<[u32; 3]> {
        let chosen = kernel::of::chosen()?;
        let raw = [
            c_str!("aurora,os-fw-version"),
            c_str!("asahi,os-fw-version"),
        ]
        .iter()
        .find_map(|name| {
            chosen
                .get_property::<KVec<u8>>(name)
                .ok()
                .filter(|v| v.first().is_some_and(|&b| b != 0))
        })?;
        let end = raw.iter().position(|&b| b == 0).unwrap_or(raw.len());
        let mut parts = raw[..end].split(|&b| b == b'.');
        let mut out = [0u32; 3];
        for (i, slot) in out.iter_mut().enumerate() {
            let Some(part) = parts.next() else {
                // "27.2" is 27.2.0; one number alone is not a release.
                return (i >= 2).then_some(out);
            };
            if part.is_empty() || part.len() > 4 || !part.iter().all(u8::is_ascii_digit) {
                return None;
            }
            *slot = part.iter().fold(0, |n, &d| n * 10 + u32::from(d - b'0'));
        }
        parts.next().is_none().then_some(out)
    }

    /// Whether the boot loader described the loaded TEXT: the GPU node names a `fw-text` region
    /// (else `ENODATA`) and the loader enabled it (else `ENODEV`). A described but bad region is
    /// still measured, and refused there.
    fn fw_text_described(dev: &AsahiDrmDevice) -> bool {
        let Some(node) = dev.as_ref().as_ref().of_node() else {
            return false;
        };
        !matches!(
            node.reserved_mem_region_to_resource_byname(c_str!("fw-text")),
            Err(e) if e == ENODATA || e == ENODEV
        )
    }

    /// Measures the loaded TEXT (the `fw-text` region), with the DATA size of the `fw-data`
    /// region, for [`Self::firmware_variant`] to identify among the builds. The version
    /// property is only a selection hint.
    fn measure_text(dev: &AsahiDrmDevice) -> Result<crate::fwid::Measured> {
        let measure = || {
            let node = dev.as_ref().as_ref().of_node().ok_or(EINVAL)?;
            let text = node.reserved_mem_region_to_resource_byname(c_str!("fw-text"))?;
            let data = node.reserved_mem_region_to_resource_byname(c_str!("fw-data"))?;
            let start = text.start();
            let end = start.checked_add(text.size()).ok_or(EINVAL)?;
            crate::fwid::measure(start..end, data.size())
        };
        measure().inspect_err(|e| {
            if *e == EAGAIN {
                dev_err!(
                    dev.as_ref(),
                    "GPU firmware TEXT changed while it was measured\n"
                );
            } else {
                // A missing or bad fw-text/fw-data region: a DT or boot loader mismatch.
                dev_err!(
                    dev.as_ref(),
                    "GPU firmware image not measured (fw-text/fw-data): {:?}\n",
                    e
                );
            }
        })
    }

    /// The macOS version the boot loader reports for the boot firmware that loaded the GPU
    /// firmware: `apple,firmware-version` of the GPU node, which m1n1 writes from the ADT.
    fn os_firmware_version(dev: &AsahiDrmDevice) -> Option<[u32; 3]> {
        let node = dev.as_ref().as_ref().of_node()?;
        let cells = node
            .get_property::<KVec<u32>>(c_str!("apple,firmware-version"))
            .ok()?;
        cells.as_slice().try_into().ok()
    }

    /// The frequency of each performance state the firmware reports
    /// ([`stats::reports_pstate`]): M5's from its board, the A18 Pro's and T6041's from the
    /// operating points their performance table A names. Their records do not name the table;
    /// on the A18 Pro, at the top state where the GPU runs while work is in flight, a sustained
    /// FP32 FMA load completes faster than table B's frequency there allows. On T6041 both
    /// tables map state 10 to OPP 15 (1578 MHz) and only differ on states 5..=9 on the
    /// J616C (32-core; 40-core differs on 6..=9), so those mid-state frequencies are nominal
    /// (taken from table A) until measured by a mid-state ALU benchmark. `None` where the
    /// firmware reports no state.
    fn state_frequencies(
        dev: &AsahiDrmDevice,
        cfg: &'static Config,
        variant: &fw::variant::Variant,
        clusters: u32,
        calibration: Option<&calibration::Calibration>,
    ) -> Result<Option<stats::StateFrequencies>> {
        if !stats::reports_pstate(variant.telemetry_protocol) {
            return Ok(None);
        }
        if let Some(board) = cfg.m5 {
            return Ok(stats::StateFrequencies::new(
                board.perf_states.iter().map(|state| state.0),
            ));
        }
        let perf = match calibration {
            Some(calibration) => &calibration.perf,
            None => cfg.perf()?,
        };
        let opps = initdata::InitData::opps(dev, cfg.opps, clusters)?;
        let mut mhz = [0u32; fw::initdata::PERF_STATES];
        for (slot, &index) in mhz.iter_mut().zip(perf.states_a.iter()) {
            let opp = opps.get(usize::from(index)).ok_or(EINVAL)?;
            *slot = u32::try_from(opp.freq_hz / 1_000_000)?;
        }
        Ok(stats::StateFrequencies::new(mhz.into_iter()))
    }

    /// Returns the highest advertised operating-point frequency without changing table order.
    fn max_frequency_khz(dev: &AsahiDrmDevice) -> Result<u32> {
        let node = dev.as_ref().as_ref().of_node().ok_or(EIO)?;
        let opps = node
            .parse_phandle(c_str!("operating-points-v2"), 0)
            .ok_or(EIO)?;
        let mut freq_hz: Option<u64> = None;
        for opp in opps.children() {
            let frequency: u64 = opp.get_property(c_str!("opp-hz"))?;
            freq_hz = Some(freq_hz.map_or(frequency, |highest| highest.max(frequency)));
        }
        Ok((freq_hz.ok_or(EINVAL)? / 1000).try_into()?)
    }

    /// Starts the M5 firmware on bare metal: both roles boot and publish their kernel roots,
    /// the M5 graph is built in the kernel window they share, then the M5 preparation,
    /// InitData to the primary and then the secondary, POWER_ON_DONE to both, and both opening
    /// records retired.
    fn boot_m5(
        pdev: &platform::Device<Core<'_>>,
        dev: &AsahiDrmDevice,
        cfg: &'static Config,
        regs: regs::G17Resources,
        geometry: mmu::UatGeometry,
        shared: &Arc<Shared>,
        probe: &mut sleep::Probe<'_>,
    ) -> Result<KBox<Firmware>> {
        if cfg.profile != FirmwareProfile::M5PublishedRoots {
            return Err(ENODEV);
        }
        let board = cfg.m5.ok_or(EINVAL)?;
        // Names the step a failed bootstrap stopped at.
        let at = |step: &'static str| {
            move |e: &Error| {
                dev_err!(dev.as_ref(), "M5 bare-metal bootstrap failed at {}: {:?}\n", step, e)
            }
        };
        // Before anything starts: a board may run only on the voltages this machine's loader read.
        let perf = initdata::InitData::m5_perf_rows(dev, board).inspect_err(at("GPU voltages"))?;
        let uat = Arc::new(
            mmu::Uat::new(
                dev.into(),
                geometry,
                true,
                mmu::UatFirmware::PublishedRoots {
                    secondary_root_offset: cfg.secondary_root_offset,
                },
                cfg.uat_quirks,
            )
            .inspect_err(at("UAT"))?
            .with_m5(),
            GFP_KERNEL,
        )?;
        // The firmware samples the kernel lower root's top-level entries only when it starts:
        // link the tables of every lower range the M5 graph and its queues use first.
        uat.prepare_lower_tables(&initdata::InitData::m5_lower_links(
            uat.kernel_lower_dynamic_range(),
            board.graph,
        ))
        .inspect_err(at("lower links"))?;
        // The J813's firmware runs part of a render in context 0, whose user root is the kernel
        // lower VM, and touches the render's metrics through their compact-window address
        // there (InitData::bind_m5_metrics): link that window's table too.
        if J813_FORMS.load(core::sync::atomic::Ordering::Relaxed) {
            let compact = buffer::compact::window().start;
            uat.prepare_lower_tables(&[compact..compact + mmu::UAT_PGSZ as u64])
                .inspect_err(at("lower links"))?;
        }
        // The J813 in native order, from aura's trace of macOS 27.0 on that machine: the start
        // control is written first (macOS does it at platform init), the coprocessors are started
        // next, and the Fender gating is cleared only once both of them run -- not before them.
        // The other boards prepare both after the coprocessor boot (prepare_m5_firmware).
        if cfg.chip_id == 0x8142 {
            regs.set_m5_start_control().inspect_err(at("M5 start control"))?;
        }
        let primary = Coprocessor::new(pdev, dev, cfg, &uat, shared, Role::Primary)
            .inspect_err(|e| dev_err!(dev.as_ref(), "Primary coprocessor setup failed: {:?}\n", e))?;
        let secondary = Coprocessor::new(pdev, dev, cfg, &uat, shared, Role::Secondary)
            .inspect_err(|e| {
                dev_err!(dev.as_ref(), "Secondary coprocessor setup failed: {:?}\n", e)
            })?;
        let render_global = uat.new_vm(0, geometry.user_range()).inspect_err(at("render VM"))?;
        let metrics_ids = Arc::new(
            buffer::MetricsIds::with_stride(64).inspect_err(at("metrics IDs"))?,
            GFP_KERNEL,
        )?;
        let metrics = Arc::new(
            KernelObject::new(
                dev,
                &render_global,
                Placement::In(buffer::compact::window(), mmu::UAT_PGSZ as u64),
                metrics_ids.storage_bytes()?,
                mmu::PROT_GPU_FW_SHARED_RW,
                CpuMap::WriteCombined,
            )
            .inspect_err(at("metrics"))?,
            GFP_KERNEL,
        )?;
        let session_metrics = metrics.clone();
        let bridge = match cfg.fabric_bridge {
            true => Bridge::enable(regs).inspect_err(at("fabric bridge"))?,
            false => Bridge::unused(regs),
        };
        let firmware = KBox::try_init(
            kernel::try_init!(Firmware {
                secondary: Some(secondary),
                primary,
                bridge,
                port: port::Port::new(
                    power::Demand::new(pdev.as_ref().as_raw())?,
                    shared.feed.clone(),
                )?,
                direct_idle: power::DirectIdle::new(),
                rings: channel::Rings::new(
                    shared.variant.graph,
                    shared.variant.telemetry_protocol,
                    shared.max_pstate,
                )?,
                recovery: recovery::State::with_forgive_limit(
                    pairs::render_depth_for_device(shared.variant.m5_commands),
                ),
                effort: power::Effort::new(),
                hold: power::Hold::new(),
                governor: thermal::Governor::new(),
                power_target: thermal::PowerTarget::new(),
                registration_power_release_pending: false,
                variant: shared.variant,
                queues <- runtime::Registry::with_waiters(
                    shared.clusters,
                    shared.deflake,
                    shared.descriptor_flags,
                    shared.variant,
                    Some(shared.queues.clone()),
                    Some(shared.renders.clone()),
                ),
                pool: object::Pool::new(shared.variant.objects_after_release)?,
                render_rings: kick::RenderRings::new()?,
                render_ids: freelist::RenderIds::with_waiters(Some(shared.queues.clone()))?,
                init: initdata::InitData::new(),
                _render_global: render_global,
                _pm_metrics: session_metrics,
                hib: None,
                uat,
            }),
            GFP_KERNEL,
        )
        .inspect_err(at("session"))?;
        // Once a role runs, a stopped CPU is not proof that no engine still reads what it was
        // given: a failed bootstrap keeps the session, nothing is freed or unmapped. A kept
        // session's callbacks run this module's code, so the module is pinned first; once its
        // removal has begun nothing is started and the session is freed unstarted.
        retain_session().inspect_err(at("module pin"))?;
        probe.retain_session();
        let mut retained = core::mem::ManuallyDrop::new(firmware);
        let session = &mut **retained;
        // M5 renders take 64-byte metrics records.
        session.queues.metrics = metrics_ids;
        // The J813's macOS 27.0 starts GFX1's coprocessor first and GFX's 330 ms later (aura's
        // trace), the same way round as the InitData it publishes below.
        if cfg.chip_id == 0x8142 {
            session.secondary.as_mut().ok_or(EINVAL)?.boot().inspect_err(at("secondary boot"))?;
            session.primary.boot().inspect_err(at("primary boot"))?;
        } else {
            session.primary.boot().inspect_err(at("primary boot"))?;
            session.secondary.as_mut().ok_or(EINVAL)?.boot().inspect_err(at("secondary boot"))?;
        }
        // Both coprocessors run: clear the J813's Fender gating here, where macOS 27.0 clears it
        // (it reads 0x6 and writes 0 after both ASCs are running and the first mailbox exchange).
        if cfg.chip_id == 0x8142 {
            session
                .bridge
                .regs
                .enable_g17_gating()
                .inspect_err(at("G17 gating after the coprocessor boot"))?;
        }
        // The firmware built its root and kernel-window tables while booting.
        session.uat.invalidate_reserved_tables();
        let root_entries = session
            .uat
            .adopt_firmware_root_entries()
            .inspect_err(at("root adoption"))?;
        session
            .init
            .build_m5(dev, &session.uat, board, shared.active_cores, shared.variant, &perf)
            .inspect_err(at("M5 graph"))?;
        session
            .init
            .bind_m5_metrics(&session.uat, &metrics)
            .inspect_err(at("metrics binding"))?;
        // Publishers reach the mailbox, QoS table and recovery word through the port, as on
        // G17P; M5's rings are the shared ones its InitData views name.
        let mailbox: *const Mailbox = &*session.primary.rtkit;
        session
            .port
            .attach(
                session.init.port_views(mailbox)?,
                session.bridge.regs.clone(),
                shared.variant.registration,
            )
            .inspect_err(at("port"))?;
        session
            .uat
            .confirm_firmware_root_entries(root_entries)
            .inspect_err(at("root confirmation"))?;
        session.uat.mirror_secondary_root().inspect_err(at("secondary root"))?;
        match cfg.m5_preparation() {
            M5Preparation::J813LogBuffers => {
                // The J813's log buffers, GFX1's first and then GFX's, in macOS 27.0's order and
                // before any endpoint of theirs is started.
                for role in [Role::Secondary, Role::Primary] {
                    let (va, size) = initdata::InitData::fw_log(role);
                    let coprocessor = match role {
                        Role::Primary => &session.primary,
                        Role::Secondary => session.secondary.as_ref().ok_or(EINVAL)?,
                    };
                    coprocessor.publish_log_buffer(va, size).inspect_err(at("log buffer"))?;
                }
            }
            M5Preparation::FabricBridgeGating => {
                session
                    .bridge
                    .regs
                    .enable_g17_gating()
                    .inspect_err(at("G17 gating"))?;
            }
            M5Preparation::StartControlAndGating => {
                session
                    .bridge
                    .regs
                    .prepare_m5_firmware()
                    .inspect_err(at("M5 preparation"))?;
            }
        }
        let ack = shared.variant.init_ack;
        let primary_root = session.init.root_va(Role::Primary)?;
        let secondary_root = session.init.root_va(Role::Secondary)?;
        // The J813's macOS publishes and acknowledges GFX1's InitData first, then GFX's (its
        // 25G76 trace); the M5 Pro's graph starts with the primary.
        if cfg.chip_id == 0x8142 {
            let secondary = session.secondary.as_mut().ok_or(EINVAL)?;
            secondary.init(secondary_root, ack).inspect_err(at("secondary InitData"))?;
            secondary.notify(MSG_INITDATA_DONE)?;
            dev_info!(dev.as_ref(), "M5 secondary initdata acknowledged\n");
            session.primary.init(primary_root, ack).inspect_err(at("primary InitData"))?;
            session.primary.notify(MSG_INITDATA_DONE)?;
            dev_info!(dev.as_ref(), "M5 primary initdata acknowledged\n");
        } else {
            session.primary.init(primary_root, ack).inspect_err(at("primary InitData"))?;
            dev_info!(dev.as_ref(), "M5 primary initdata acknowledged\n");
            let secondary = session.secondary.as_mut().ok_or(EINVAL)?;
            secondary.init(secondary_root, ack).inspect_err(at("secondary InitData"))?;
            dev_info!(dev.as_ref(), "M5 secondary initdata acknowledged\n");
        }
        let secondary = session.secondary.as_mut().ok_or(EINVAL)?;
        session.primary.notify(MSG_POWER_ON_DONE)?;
        secondary.notify(MSG_POWER_ON_DONE)?;
        Self::wait_for_opening(dev, &session.init, &session.primary, session.secondary.as_ref())
            .inspect_err(at("opening records"))?;
        dev_info!(dev.as_ref(), "M5 firmware opening records retired\n");
        Ok(core::mem::ManuallyDrop::into_inner(retained))
    }

    /// Starts both coprocessors and initializes their firmware.
    fn boot(
        pdev: &platform::Device<Core<'_>>,
        dev: &AsahiDrmDevice,
        cfg: &'static Config,
        regs: regs::G17Resources,
        geometry: mmu::UatGeometry,
        shared: &Arc<Shared>,
        probe: &mut sleep::Probe<'_>,
    ) -> Result<KBox<Firmware>> {
        if cfg.profile.is_m5() {
            return Self::boot_m5(pdev, dev, cfg, regs, geometry, shared, probe);
        }
        let at = |step: &'static str| {
            move |e: &Error| dev_err!(dev.as_ref(), "G17 boot failed at {}: {:?}\n", step, e)
        };
        let uat = Arc::new(
            mmu::Uat::new(
                dev.into(),
                geometry,
                true,
                mmu::UatFirmware::PublishedRoots {
                    secondary_root_offset: cfg.secondary_root_offset,
                },
                cfg.uat_quirks,
            ).inspect_err(at("UAT"))?,
            GFP_KERNEL,
        ).map_err(Error::from).inspect_err(at("UAT allocation"))?;

        // The firmware only samples the kernel lower root's top-level entries when it starts, so
        // everything it uses there must be mapped first.
        let metrics = cfg.pm_metrics().inspect_err(at("metrics layout"))?;
        let pm_metrics = KernelObject::new(
            dev,
            uat.kernel_lower_vm(),
            Placement::At(metrics.va),
            metrics.size,
            mmu::PROT_GPU_FW_SHARED_RW,
            CpuMap::WriteCombined,
        ).inspect_err(at("metrics"))?;
        let primary = Coprocessor::new(pdev, dev, cfg, &uat, shared, Role::Primary)
            .inspect_err(at("primary setup"))?;
        let secondary = match cfg.secondary_root_offset {
            Some(_) => Some(
                Coprocessor::new(pdev, dev, cfg, &uat, shared, Role::Secondary)
                    .inspect_err(at("secondary setup"))?,
            ),
            None => None,
        };
        let render_global = uat.new_vm(0, geometry.user_range()).inspect_err(at("render VM"))?;

        let bridge = match cfg.fabric_bridge {
            true => Bridge::enable(regs).inspect_err(at("fabric bridge"))?,
            false => Bridge::unused(regs),
        };

        // Install all session ownership before either CPU starts. Error unwinding then runs
        // Firmware::drop, stopping both CPUs before releasing shared objects or translations.
        let mut firmware = KBox::try_init(
            kernel::try_init!(Firmware {
                secondary,
                primary,
                bridge,
                port: port::Port::new(
                    power::Demand::new(pdev.as_ref().as_raw()).inspect_err(at("power demand"))?,
                    shared.feed.clone(),
                ).inspect_err(at("port"))?,
                direct_idle: power::DirectIdle::new(),
                rings: channel::Rings::new(
                    shared.variant.graph,
                    shared.variant.telemetry_protocol,
                    shared.max_pstate,
                ).inspect_err(at("rings"))?,
                recovery: recovery::State::with_forgive_limit(
                    pairs::render_depth_for_device(shared.variant.m5_commands),
                ),
                effort: power::Effort::new(),
                hold: power::Hold::new(),
                governor: thermal::Governor::new(),
                power_target: thermal::PowerTarget::new(),
                registration_power_release_pending: false,
                variant: shared.variant,
                queues <- runtime::Registry::with_waiters(
                    shared.clusters,
                    shared.deflake,
                    shared.descriptor_flags,
                    shared.variant,
                    Some(shared.queues.clone()),
                    Some(shared.renders.clone()),
                ),
                pool: object::Pool::new(shared.variant.objects_after_release)
                    .inspect_err(at("object pool"))?,
                render_rings: kick::RenderRings::new().inspect_err(at("render rings"))?,
                render_ids: freelist::RenderIds::with_waiters(Some(shared.queues.clone()))
                    .inspect_err(at("render IDs"))?,
                init: initdata::InitData::new(),
                _render_global: render_global,
                _pm_metrics: Arc::new(pm_metrics, GFP_KERNEL)
                    .map_err(Error::from).inspect_err(at("metrics allocation"))?,
                hib: None,
                uat,
            }),
            GFP_KERNEL,
        ).inspect_err(at("session"))?;
        let session = &mut *firmware;
        probe.boot_primary(&mut session.primary).inspect_err(at("primary RTKit"))?;
        if let Some(secondary) = session.secondary.as_mut() {
            secondary.boot().inspect_err(at("secondary RTKit"))?;
        }
        // The firmware built its root and kernel-window tables while booting.
        session.uat.invalidate_reserved_tables();
        let root_entries = match cfg.adopt_root_entries {
            true => Some(session.uat.adopt_firmware_root_entries().inspect_err(at("adopt roots"))?),
            false => None,
        };
        session.init.build(
            dev,
            cfg,
            &session.uat,
            &session._render_global,
            &session._pm_metrics,
            shared.clusters,
            shared.active_cores,
            shared.variant,
        ).inspect_err(at("init data"))?;
        if let Some(root_entries) = root_entries {
            session.uat.confirm_firmware_root_entries(root_entries)
                .inspect_err(at("confirm roots"))?;
        }
        let mailbox: *const Mailbox = &*session.primary.rtkit;
        session.port.attach(
            session.init.port_views(mailbox).inspect_err(at("port views"))?,
            session.bridge.regs.clone(),
            shared.variant.registration,
        ).inspect_err(at("attach port"))?;
        session.uat.mirror_secondary_root().inspect_err(at("mirror root"))?;
        if cfg.fabric_bridge {
            session.bridge.regs.enable_g17_gating().inspect_err(at("gating"))?;
        }
        let ack = shared.variant.init_ack;
        let root_va = session.init.root_va(Role::Primary).inspect_err(at("primary root"))?;
        dev_dbg!(
            dev.as_ref(),
            "bring-up: initialization data built, publishing root {:#x}\n",
            root_va
        );
        session.primary.init(root_va, ack).inspect_err(at("primary init"))?;
        if ack == fw::variant::InitAck::Status {
            Self::wait_for_init_accepted(dev, &session.init, &session.primary)
                .inspect_err(at("init acceptance"))?;
        }
        dev_dbg!(dev.as_ref(), "bring-up: initialization data accepted\n");
        if let Some(secondary) = session.secondary.as_mut() {
            let root = session.init.root_va(Role::Secondary).inspect_err(at("secondary root"))?;
            secondary.init(root, ack).inspect_err(at("secondary init"))?;
        }
        if shared.variant.power_on_done {
            session.primary.notify(MSG_POWER_ON_DONE).inspect_err(at("primary power on"))?;
            if let Some(secondary) = session.secondary.as_mut() {
                secondary.notify(MSG_POWER_ON_DONE).inspect_err(at("secondary power on"))?;
            }
        }
        if shared.variant.opening_record {
            Self::wait_for_opening(
                dev,
                &session.init,
                &session.primary,
                session.secondary.as_ref(),
            ).inspect_err(at("opening record"))?;
            dev_dbg!(dev.as_ref(), "bring-up: opening record retired\n");
        } else {
            dev_dbg!(
                dev.as_ref(),
                "bring-up: no opening record staged; device-control counters {:?}\n",
                session.init.control_counters().inspect_err(at("control counters"))?
            );
        }
        session
            .uat
            .activate_render_context(&session._render_global).inspect_err(at("render context"))?;
        dev_dbg!(dev.as_ref(), "bring-up: firmware running\n");
        Ok(firmware)
    }

    /// Waits for a firmware that sends no acknowledgment message to accept its
    /// initialization in status A.
    fn wait_for_init_accepted(
        dev: &AsahiDrmDevice,
        init: &initdata::InitData,
        primary: &Coprocessor,
    ) -> Result {
        for poll in 0..=INIT_ACCEPT_POLLS {
            if primary.state.crashed.load(Ordering::Acquire) {
                return Err(EIO);
            }
            if init.init_accepted()? {
                return Ok(());
            }
            if poll < INIT_ACCEPT_POLLS {
                fsleep(Delta::from_millis(1));
            }
        }
        dev_err!(
            dev.as_ref(),
            "Firmware did not accept its initialization: status A {:#x?}\n",
            init.status_read_words::<4>(Role::Primary, 0x10)?
        );
        Err(ETIMEDOUT)
    }

    /// Waits for both coprocessors to retire their opening device-control records.
    fn wait_for_opening(
        dev: &AsahiDrmDevice,
        init: &initdata::InitData,
        primary: &Coprocessor,
        secondary: Option<&Coprocessor>,
    ) -> Result {
        for poll in 0..=OPENING_RETIRE_POLLS {
            if primary.state.crashed.load(Ordering::Acquire)
                || secondary.is_some_and(|s| s.state.crashed.load(Ordering::Acquire))
            {
                return Err(EIO);
            }
            if init.opening_retired(Role::Primary)?
                && (secondary.is_none() || init.opening_retired(Role::Secondary)?)
            {
                return Ok(());
            }
            if poll < OPENING_RETIRE_POLLS {
                fsleep(Delta::from_millis(OPENING_RETIRE_POLL_MS));
            }
        }
        dev_err!(
            dev.as_ref(),
            "Firmware did not retire its opening records\n"
        );
        Err(ETIMEDOUT)
    }

    /// Stops the firmware and releases everything it used.
    pub(crate) fn shutdown(&self) {
        unregister_effort_target(&self.shared);
        self.shared.feed.begin_shutdown();
        self.shared.preparations.remove();
        self.shared.stop_queues();
        self.shared.disable_rescan();
        self.shared.disable_timer(&self.shared.poll);
        self.shared.disable_timer(&self.shared.idle);
        self.shared.disable_timer(&self.shared.housekeeping_timer);
        self.shared.disable_timer(&self.shared.governor);
        if let Some(firmware) = (*self.shared.state.lock()).as_deref_mut() {
            firmware.governor_restore();
            let _ = firmware.port.release_m5_gating();
        }
        self.shared.actuators.lock().release();
        self.shared.disable_work(&self.shared.grow);
        self.shared.disable_work(&self.shared.reclaim_work);
        self.shared.disable_work(&self.shared.work);
        self.shared.stop_rt_events();
        self.shared.disable_work(&self.shared.feed_work);
        self.shared.feed.shutdown();
        self.shared.drain_reclaims();
        self.shared.release_drm();
    }
}

impl gpu::Gpu for Gpu {
    fn supports_high_priority(&self) -> bool {
        true
    }

    fn max_cmdbuf_size(&self) -> usize {
        command::MAX_STREAM
    }

    fn max_syncs(&self) -> usize {
        crate::file::MAX_SYNCS_PER_SUBMISSION
    }

    fn syncobj_wait_hint(&self) -> Option<(u32, u32)> {
        self.shared.feed.wait_hint()
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn arc_as_any(self: Arc<Self>) -> Arc<dyn Any + Sync + Send> {
        self as Arc<dyn Any + Sync + Send>
    }

    fn stats_snapshot(&self) -> Option<Arc<crate::stats::StatsSnapshot>> {
        Some(self.stats.clone())
    }

    fn manager(&self) -> Option<&dyn gpu::GpuManager> {
        None
    }

    fn init(&self) -> Result {
        Ok(())
    }

    fn ids(&self) -> &gpu::SequenceIDs {
        &self.ids
    }

    fn is_crashed(&self) -> bool {
        self.shared.crashed.load(Ordering::Acquire)
    }

    /// A parked render pair keeps its views of the kick rings in the VM that last ran on it
    /// while that VM is open. Once the client has closed the VM (its status says so before
    /// this runs), they go, one pair at a time and dropped off the device lock, so they do not
    /// keep the VM's page tables alive. A pair that parks or returns after this sees the
    /// closed status itself.
    fn vm_closed(&self, _vm: &mmu::Vm) {
        loop {
            let views = (*self.shared.state.lock())
                .as_deref_mut()
                .and_then(|firmware| firmware.queues.take_closed_parked_views());
            let Some(views) = views else { break };
            drop(views);
        }
    }

    fn get_params(&self, params: &mut uapi::drm_asahi_params_global) -> Result {
        params.features |=
            u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_RENDER_TIMESTAMP_COPIES)
                | u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_COMPUTE_TIMESTAMP_COPIES)
                | u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_PER_COMMAND_INPUT_SYNCS)
                | u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_EXACT_PRIOR_BARRIERS)
                | u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_FRAGMENT_BARRIERS)
                | uapi::DRM_ASAHI_FEATURE_ORDERED_FRAGMENT_BARRIERS as u64
                | u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_COMPUTE_NO_QUERY_ACCESS)
                | sync_output::FEATURE_CUMULATIVE_SIGNALS
                | crate::mmu::idle_vm_reclaim_feature()
                | uapi::DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED as u64
                | crate::file::DRM_ASAHI_FEATURE_SPARSE_TILES
                | crate::file::DRM_ASAHI_FEATURE_COMPUTE_TIMEOUT
                | compute_channel_features(pairs::compute_channels_per_owner());
        let variant = self.shared.variant;
        params.features |= ordered_partial_renders_feature(variant.fragment_busy);
        // The M5 command set has no AS-build flag: its validation refuses one.
        if !variant.m5_commands {
            params.features |= u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_BOUNDED_AS_BUILD);
        }
        if variant.few_primitives {
            params.features |= u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_FEW_PRIMITIVES);
        }
        // Only the A18 Pro heap sizes itself for it; other command sets accept the hint too.
        if !variant.m5_commands {
            params.features |= crate::file::DRM_ASAHI_FEATURE_RENDER_MESH_OUTPUT;
        }
        // The M5 command set reports it with M5_FEATURES.
        if !variant.m5_commands && variant.render_stage_prefixes {
            params.features |= crate::file::DRM_ASAHI_FEATURE_RENDER_STAGE_PREFIXES_V2;
        }
        if !variant.m5_commands && variant.whole_attachment_renders {
            params.features |= crate::file::DRM_ASAHI_FEATURE_WHOLE_ATTACHMENT_RENDERS;
        }
        if !variant.m5_commands && variant.max_tile_buffer >= command::TILE_BUFFER_48K {
            params.features |= crate::file::DRM_ASAHI_FEATURE_TILE_BUFFER_48K;
        }
        if variant.render_ray_query {
            params.features |=
                u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_RENDER_RAY_QUERY);
        }
        if variant.m5_commands {
            let mut features = M5_FEATURES;
            // Gen1 registers on resource-list queues. Legacy render suffixes
            // cannot populate these queues, so keep RENDER_RAY_QUERY clear.
            if variant.ray_traversal && self.shared.m5_board.is_some_and(|b| b.g17p_regs()) {
                features |= uapi::DRM_ASAHI_FEATURE_RAY_QUERY_RESOURCES as u64;
            }
            if !queue::render::m5_render_submission::depth_msaa_compression_enabled() {
                features &= !M5_MSAA_COMPRESSION_FEATURES;
            }
            if crate::module_parameters::m5_mesh_storage_chunks.value() == 0 {
                features &= !crate::file::DRM_ASAHI_FEATURE_TASK_MESH_STORAGE;
            }
            // Only where firmware waits need it (runtime::backend's
            // firmware_sources_need_visible_completion), so userspace adds the flush only there.
            if self.shared.m5_board.is_some_and(|board| board.firmware_cross_waits()) {
                features |= crate::file::DRM_ASAHI_FEATURE_COMPUTE_VISIBLE_COMPLETION;
            }
            params.features |= features;
        }
        params.gpu_generation = self.cfg.gpu_generation as u32;
        params.gpu_variant = self.cfg.identity.gpu_variant as u32;
        params.gpu_revision = self.id.gpu_rev as u32;
        params.chip_id = self.cfg.chip_id;
        params.num_dies = self.id.num_dies;
        params.num_clusters_total = self.id.num_clusters;
        params.num_cores_per_cluster = self.id.num_cores;
        params.max_frequency_khz = self.max_frequency_khz;
        params.usc_generation = self.cfg.identity.usc_generation;
        params.gpu_hal_generation = self.cfg.identity.hal_generation;
        params.max_mesh_workgroups = self.cfg.max_mesh_workgroups;

        for (i, mask) in self.id.core_masks.iter().enumerate() {
            *(params.core_masks.get_mut(i).ok_or(EIO)?) = (*mask).into();
        }

        Ok(())
    }

    fn base_clock_hz(&self) -> u32 {
        let frequency: u64;
        // SAFETY: CNTFRQ_EL0 is a read-only register containing the architectural counter rate.
        unsafe { core::arch::asm!("mrs {frequency}, CNTFRQ_EL0", frequency = out(reg) frequency) };
        frequency as u32
    }

    fn supports_vm_status(&self) -> bool {
        true
    }

    // get_params() reports DRM_ASAHI_FEATURE_SPARSE_TILES on every G17 variant.
    fn sparse_tiles(&self) -> bool {
        true
    }

    /// The G17 firmware takes no fault_control. Its own fault mode gives soft faults: a shader
    /// load of an unmapped client address returns zero and a store or atomic to one is dropped,
    /// with no fault reported (measured on the M4 Pro, firmware 25G83). The driver gives every
    /// queue of the family the same fault setting, 1 in `QueueConfig::unk_66`, the word the M5
    /// firmware names soft_fault_enabled, so this is not a per-SoC property. Advertise it unless
    /// fault_control asks for anything else.
    fn supports_soft_faults(&self) -> bool {
        crate::module_parameters::fault_control.value() == 0xb
    }

    fn queue_limits(&self) -> Option<uapi::drm_asahi_queue_limits> {
        Some(uapi::drm_asahi_queue_limits {
            max_queues: kick::queue_limit(self.shared.variant.qid_floor),
            max_in_flight_per_queue: pairs::per_owner().into(),
            ..Default::default()
        })
    }

    fn uat_geometry(&self) -> mmu::UatGeometry {
        self.geometry
    }

    fn new_vm(&self, kernel_range: Range<u64>) -> Result<mmu::Vm> {
        let mut state = self.shared.state.lock();
        let firmware = (*state).as_mut().ok_or(ENODEV)?;
        let firmware = &mut **firmware;
        let vm = firmware
            .uat
            .new_vm(self.ids.vm.next(), kernel_range)?
            .with_status()?;
        if self.cfg.profile.is_m5() {
            // The canonical arena the client's queues alias, the client-private one and the
            // compact window, where the kernel places the parameter buffers' page lists, render
            // targets, scratch and metrics records, stay reserved against userspace binds from
            // creation, so no bind replaces a kernel alias the firmware reads. The client's own
            // kernel range need not cover the compact window.
            let ranges = firmware.uat.m5_client_reserved_ranges();
            let mut reserved = KVec::with_capacity(ranges.len() + 1, GFP_KERNEL)?;
            for range in Iterator::chain(ranges.into_iter(), [buffer::compact::window()]) {
                reserved.push(range, GFP_KERNEL)?;
            }
            vm.install_driver_mappings(KVec::new(), reserved)?;
            return Ok(vm);
        }
        let mappings = firmware.init.user_aliases(&vm, &firmware._pm_metrics)?;
        let ranges =
            hw::t8140::resources::client_reserved_ranges(self.cfg.pm_metrics()?.va).ok_or(EINVAL)?;
        let mut reserved = KVec::with_capacity(ranges.len(), GFP_KERNEL)?;
        for range in ranges {
            reserved.push(range, GFP_KERNEL)?;
        }
        vm.install_driver_mappings(mappings, reserved)?;
        Ok(vm)
    }

    fn new_queue(
        &self,
        vm: mmu::Vm,
        _ualloc: Arc<Mutex<alloc::DefaultAllocator>>,
        _ualloc_priv: Arc<Mutex<alloc::DefaultAllocator>>,
        priority: u32,
        usc_exec_base: u64,
        usage: Arc<crate::usage::Client>,
    ) -> Result<KBox<dyn crate::queue::Queue>> {
        let dev = self.shared.drm()?;
        let owner = self.ids.queue.next();
        let frontend = queue::Frontend::new(
            priority,
            usc_exec_base,
            self.geometry.user_usable_range(),
            self.shared.variant,
        )?;
        let policy = if self.cfg.profile.is_m5() {
            fw::m5::queue::scheduling_policy(priority)?
        } else { scheduling_policy(priority)? };
        let admission_started = now_ns();
        let (backend, slot) = loop {
            let mut observed = self.shared.queues.observe();
            match runtime::Backend::new(&self.shared, &vm, owner, policy, &mut observed) {
                Err(error) if error == EAGAIN => continue,
                Err(error) if error == ENOSPC => {
                    // Closed logical queues can still own execution/QoS/render-pool
                    // IDs until teardown is consumed and reclaimed.
                    // Backend construction has rolled back all temporary leases.
                    let waited = now_ns().saturating_sub(admission_started);
                    let limit = u64::from(job::TIMEOUT_MS) * 1_000_000;
                    if waited >= limit {
                        return Err(EBUSY);
                    }
                    self.shared.queue_events();
                    // A returned queue slot, QoS ID, render-pool ID or context wakes this.
                    self.shared.queues.block(
                        observed,
                        (limit - waited).div_ceil(1_000_000) as u32,
                        true,
                    )?;
                }
                result => break result?,
            }
        };
        let frontend = match queue::Queue::new(
            &dev,
            backend.context.clone(),
            backend.clone(),
            frontend,
            slot,
            usage,
        ) {
            Ok(frontend) => frontend,
            Err(error) => {
                job::Backend::release_owner(&*backend);
                return Err(error);
            }
        };
        Ok(frontend)
    }

    fn timestamp_window_size(&self) -> u64 {
        let state = self.shared.state.lock();
        (*state)
            .as_ref()
            .and_then(|firmware| firmware.timestamp_window())
            .map_or(0, |window| window.end - window.start)
    }

    fn map_timestamp_buffer(
        &self,
        mut bo: gem::ObjectRef,
        range: Range<usize>,
        window: crate::timestamp::WindowPermit,
    ) -> Result<crate::timestamp::Buffer> {
        let windowed = {
            let state = self.shared.state.lock();
            let firmware = (*state).as_ref().ok_or(ENODEV)?;
            // A file whose share of the window is used up gets a host-written buffer, as when
            // the window is full.
            if window.is_allowed() {
                firmware.timestamp_window().and_then(|window| {
                    bo.map_range_into_range(
                        firmware.uat.kernel_vm(),
                        range.clone(),
                        window,
                        mmu::UAT_PGSZ as u64,
                        mmu::PROT_FW_SHARED_RW,
                        false,
                    )
                    .ok()
                })
            } else {
                None
            }
        };
        // The buffer's CPU mapping takes the reservation lock: not under the device mutex.
        match windowed {
            Some(mapping) => {
                crate::timestamp::Buffer::firmware_window(mapping, window.into_share())
            }
            // Outside the window the host writes every stamp, and the firmware never sees the
            // buffer: give it no firmware alias, which would take kernel address space shared
            // with every firmware object (queues, rings, pools) for as long as it is bound.
            None => crate::timestamp::Buffer::host(&bo, range),
        }
    }
}

/// Scheduling profile of a new logical queue. `file.rs` passes
/// `DRM_ASAHI_PRIORITY_REALTIME - priority` and refuses REALTIME, so HIGH
/// arrives as 1, MEDIUM as 2 and LOW as 3.
fn scheduling_policy(priority: u32) -> Result<fw::queue::Policy> {
    match priority {
        1 => Ok(hw::t8140::scheduling::HIGH),
        2 => Ok(hw::t8140::scheduling::MEDIUM),
        3 => Ok(hw::t8140::scheduling::LOW),
        _ => Err(EINVAL),
    }
}

#[pinned_drop]
impl PinnedDrop for Shared {
    fn drop(self: Pin<&mut Self>) {
        let rt = self.rt_events.swap(core::ptr::null_mut(), Ordering::AcqRel);
        if !rt.is_null() {
            // SAFETY: No other `Arc<Shared>` exists while `PinnedDrop for Shared` runs; freeing
            // the control struct here cannot race any `queue_event_records()` caller.
            unsafe { asahi_g17_rt_events_free(rt) };
        }
    }
}

impl Drop for Gpu {
    fn drop(&mut self) {
        self.shutdown();
    }
}

#[kernel::macros::kunit_tests(asahi_g17_m5_prep)]
mod m5_prep_tests {
    use super::*;

    #[test]
    fn t8140_uses_fabric_bridge_gating_not_m5_start_control() {
        assert!(hw::t8140::CONFIG.fabric_bridge);
        assert_eq!(
            hw::t8140::CONFIG.m5_preparation(),
            M5Preparation::FabricBridgeGating
        );
    }

    #[test]
    fn t8142_and_t6050_keep_their_m5_preparation_paths() {
        assert!(!hw::t8142::CONFIG.fabric_bridge);
        assert_eq!(
            hw::t8142::CONFIG.m5_preparation(),
            M5Preparation::J813LogBuffers
        );
        assert_eq!(
            hw::t8142::CONFIG_26B123.m5_preparation(),
            M5Preparation::J813LogBuffers
        );
        assert!(!hw::t6050::CONFIG.fabric_bridge);
        assert_eq!(
            hw::t6050::CONFIG.m5_preparation(),
            M5Preparation::StartControlAndGating
        );
        assert_eq!(
            hw::t6050::CONFIG_MAX.m5_preparation(),
            M5Preparation::StartControlAndGating
        );
        assert_eq!(
            hw::t6050::CONFIG_ULTRA.m5_preparation(),
            M5Preparation::StartControlAndGating
        );
    }
}
