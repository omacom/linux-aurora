// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Common code for AOP endpoint drivers

use kernel::{
    device::{Bound, Device},
    dma::Coherent,
    io::PhysAddr,
    new_mutex,
    prelude::*,
    sync::{
        aref::ARef,
        atomic::{Atomic, Relaxed},
        Arc,
        Mutex,
        SetOnce, //
    },
    types::ForeignOwnable,
};

/// Representation of an "EPIC" service.
#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(C)]
pub struct EPICService {
    /// Channel id
    pub channel: u32,
    /// RTKit endpoint
    pub endpoint: u8,
}

/// Listener for the "HID" events sent by aop.
///
/// The AOP driver keeps the listener in an [`Arc`] shared with the child driver that registered
/// it and invokes it from its own RTKit receive worker, so listeners have to be `Send + Sync`.
/// The callback runs with the AOP's RTKit lock, the endpoint's lock and the listener list lock
/// held: it must not sleep for long, must not call into the AOP (no [`AOP::epic_call`] and no
/// listener registration), and it keeps running until the listener is removed.
pub trait FakehidListener: Send + Sync {
    /// Process the event.
    fn process_fakehid_report(&self, data: &[u8]) -> Result<()>;
}

/// Listener for the EPIC reports of a service other than the fake-HID ones, such as the producer
/// reports (subtype 0x20) of the T8140 low-power microphone service.
///
/// The same rules as for [`FakehidListener`] apply: the callback runs from the AOP's RTKit
/// receive worker with the RTKit lock, the endpoint's lock and the listener list lock held, so
/// it must not sleep for long or call into the AOP, and it runs until the listener is removed.
pub trait ReportListener: Send + Sync {
    /// Process the report payload (everything after the EPIC headers).
    fn process_report(&self, subtype: u16, data: &[u8]) -> Result<()>;
}

/// The T8140 low-power microphone source ring: a buffer the AOP firmware produces audio frames
/// into, mapped through the audio child's IOMMU stream.
///
/// The firmware accepts one ring per boot (a second binding is answered with
/// 0x2000000000000009), so the AOP core owns the allocation and hands the same ring to every
/// probe of the audio driver.
pub struct SourceRing {
    buf: Coherent<[u8]>,
    /// The IOVA the firmware produces into.
    pub iova: u64,
}

impl SourceRing {
    /// Wraps a coherent allocation as the source ring.
    pub fn new(buf: Coherent<[u8]>) -> Self {
        let iova = buf.dma_address();
        Self { buf, iova }
    }

    /// Size of the ring in bytes.
    pub fn size(&self) -> usize {
        self.buf.size()
    }

    /// Copies `dst.len()` bytes from offset `offset` of the ring into `dst`.
    ///
    /// The firmware writes the ring while it runs, so the copy is only meaningful for a span the
    /// firmware has published through its producer report and has not yet reused; the caller
    /// keeps within it and treats the data as untrusted.
    pub fn read(&self, offset: usize, dst: &mut [u8]) -> Result<()> {
        let end = offset.checked_add(dst.len()).ok_or(EINVAL)?;
        if end > self.buf.size() {
            return Err(EINVAL);
        }
        // SAFETY: `offset + dst.len()` does not exceed the allocation, so the source pointer and
        // the copy stay inside it; `dst` is a distinct allocation. By the protocol above the
        // firmware does not write the span while it is copied.
        unsafe {
            let src = self.buf.as_ptr().cast::<u8>().add(offset);
            core::ptr::copy_nonoverlapping(src, dst.as_mut_ptr(), dst.len());
        }
        Ok(())
    }
}

/// A service can apply calibration cumulatively. Losing a reply at any
/// point leaves it unsafe to send another set of packets.
#[derive(Default)]
enum Calibration {
    #[default]
    Fresh,
    Uncertain,
    Applied,
}

impl Calibration {
    fn apply(&mut self, write: &mut dyn FnMut() -> Result) -> Result {
        match self {
            Self::Applied => return Ok(()),
            Self::Uncertain => return Err(EIO),
            Self::Fresh => {}
        }
        *self = Self::Uncertain;
        write()?;
        *self = Self::Applied;
        Ok(())
    }
}

/// Motion calibration belongs to the running AOP firmware. Both the AOP
/// and its children can be modular, so keep the state in the kernel and
/// identify the controller by its ASC resource. No device references,
/// module pointers or calibration data survive a driver unbind.
#[derive(Default)]
pub struct MotionCalibration {
    accel: Calibration,
    gyro: Calibration,
    paused: bool,
}

type Controllers = KVec<(PhysAddr, Arc<Mutex<MotionCalibration>>)>;

impl MotionCalibration {
    /// Get the record for a controller. Only the fixed platform resources
    /// determine the number of records. Never hold the list across an RPC.
    pub fn for_controller(asc: PhysAddr) -> Result<Arc<Mutex<Self>>> {
        static CONTROLLERS: SetOnce<Pin<KBox<Mutex<Controllers>>>> = SetOnce::new();

        if CONTROLLERS.as_ref().is_none() {
            CONTROLLERS.populate(KBox::pin_init(new_mutex!(KVec::new()), GFP_KERNEL)?);
        }
        let mut list = CONTROLLERS.as_ref().ok_or(EPROBE_DEFER)?.lock();
        if let Some((_, state)) = list.iter().find(|(addr, _)| *addr == asc) {
            return Ok(state.clone());
        }
        let state = Arc::pin_init(new_mutex!(Self::default()), GFP_KERNEL)?;
        list.push((asc, state.clone()), GFP_KERNEL)?;
        Ok(state)
    }

    /// The bootloader stages new firmware halted. A run bit cleared by
    /// the driver itself after a failed start only paused the old session.
    pub fn starting(&mut self, halted: bool) {
        if halted && !self.paused {
            *self = Self::default();
        }
        self.paused = false;
    }

    /// Remember a driver-initiated pause across a failed probe.
    pub fn paused(&mut self) {
        self.paused = true;
    }

    /// Resolve the service by name every time. A new channel number after
    /// rebinding the parent does not imply a new firmware session.
    pub fn calibrate(
        &mut self,
        aop: &dyn AOP,
        svc: &EPICService,
        write: &mut dyn FnMut() -> Result,
    ) -> Result {
        if aop.service(b"accel") == Some(*svc) {
            self.accel.apply(write)
        } else if aop.service(b"gyro") == Some(*svc) {
            self.gyro.apply(write)
        } else {
            Err(ENODEV)
        }
    }
}

/// AOP communications manager.
pub trait AOP: Send + Sync {
    /// Apply a motion service's calibration once. The callback may make
    /// EPIC calls but must not request another calibration.
    fn calibrate_motion(&self, svc: &EPICService, write: &mut dyn FnMut() -> Result) -> Result;

    /// Calls a method on a specified service
    fn epic_call(&self, svc: &EPICService, subtype: u16, msg_bytes: &[u8]) -> Result<u32>;
    /// Just like epic_call, but also returns a value
    fn epic_call_ret(
        &self,
        svc: &EPICService,
        subtype: u16,
        msg_bytes: &[u8],
        ret_len: usize,
    ) -> Result<(u32, KVec<u8>)>;

    /// Adds the listener for the specified service. A service takes one listener at a time;
    /// a second registration fails with `EBUSY`.
    fn add_fakehid_listener(
        &self,
        svc: EPICService,
        listener: Arc<dyn FakehidListener>,
    ) -> Result<()>;
    /// Removes the listener for the specified service. Returns once no callback into the
    /// listener is running any more.
    fn remove_fakehid_listener(&self, svc: &EPICService) -> bool;
    /// Adds a report listener for one report subtype of the specified service. A service and
    /// subtype take one listener at a time; a second registration fails with `EBUSY`.
    fn add_report_listener(
        &self,
        svc: EPICService,
        subtype: u16,
        listener: Arc<dyn ReportListener>,
    ) -> Result<()>;
    /// Removes the report listener for the specified service and subtype. Returns once no
    /// callback into the listener is running any more.
    fn remove_report_listener(&self, svc: &EPICService, subtype: u16) -> bool;
    /// The T8140 low-power microphone source ring: `size` bytes allocated on and mapped through
    /// `dev`, the audio child, and bound to the firmware over the setup port on first use, then
    /// shared for the rest of the AOP's lifetime. Fails with `ENODEV` on firmware without a setup
    /// port, with `EBUSY` when the bound ring is smaller than `size`, and with `EIO` after a
    /// binding whose outcome is unknown.
    fn source_ring(&self, dev: &Device<Bound>, size: usize) -> Result<Arc<SourceRing>>;
    /// A host ring of `size` bytes allocated on and mapped through `dev`, the audio child, and
    /// handed to the firmware by `bind(iova, size)` on first use; then shared for the rest of
    /// the AOP's lifetime, like [`AOP::source_ring`], whose binding goes over the setup port.
    /// `bind` runs with the ring binding held, so it must not ask for a ring itself. Fails as
    /// [`AOP::source_ring`] does, without its setup-port requirement.
    fn bound_ring(
        &self,
        dev: &Device<Bound>,
        size: usize,
        bind: &mut dyn FnMut(u64, u64) -> Result<()>,
    ) -> Result<Arc<SourceRing>>;
    /// Whether [`AOP::epic_command`] can be sent to this firmware.
    fn has_epic_commands(&self) -> bool {
        false
    }
    /// Sends an EPIC command: a request whose bytes describe a transfer the firmware makes
    /// itself, such as the address and length of a buffer from [`AOP::shared_buffer`].
    /// `inline_len` is the number of bytes of `msg_bytes` the header announces as the command's
    /// arguments. The firmware answers with the command's subtype with bit 7 set; the reply's
    /// return code and up to `ret_len` bytes after it are returned.
    fn epic_command(
        &self,
        _svc: &EPICService,
        _subtype: u16,
        _msg_bytes: &[u8],
        _inline_len: u32,
        _ret_len: usize,
    ) -> Result<(u32, KVec<u8>)> {
        Err(EOPNOTSUPP)
    }
    /// A buffer holding `contents`, mapped through the AOP's own IOMMU stream so that the
    /// firmware can read it at its DMA address. The caller keeps it for as long as the firmware
    /// may use it, and drops it before its own device unbinds.
    fn shared_buffer(&self, _contents: &[u8]) -> Result<Coherent<[u8]>> {
        Err(EOPNOTSUPP)
    }
    /// The service the firmware announced as `name`, when it has a device.
    fn service(&self, _name: &[u8]) -> Option<EPICService> {
        None
    }
    /// Makes `svc` a wake source while `dev` may wake the system (its `power/wakeup`): through
    /// suspend-to-idle the service's endpoint keeps running and the firmware is not told that the
    /// AP is idle, so the service's reports reach their listener while the system sleeps.
    /// `None` ends it. One service at a time; another service's request fails with `EBUSY`.
    fn set_sleep_wake(&self, _svc: &EPICService, _dev: Option<ARef<Device>>) -> Result {
        Err(EOPNOTSUPP)
    }
    /// Internal method to detach the device.
    fn remove(&self);
}

impl dyn AOP {
    /// Returns the AOP core that registered the service device `child`.
    ///
    /// The core registers its service devices from a workqueue while it is still probing, and the
    /// driver core publishes a driver's data only once its probe has returned, so a child can be
    /// probed before the core's data exists. This returns `EPROBE_DEFER` in that case; the child's
    /// probe is retried once the core has bound.
    ///
    /// # Safety
    ///
    /// `child` must be a platform device that the AOP core driver registered for one of its
    /// services, and the caller must be probing it or be bound to it. The core unregisters its
    /// children before it releases its driver data, so that data is valid for the lookup.
    pub unsafe fn from_child(child: &Device) -> Result<Arc<dyn AOP>> {
        let parent = child.parent().ok_or(ENODEV)?;
        let ptr = parent.get_drvdata::<c_void>();
        if ptr.is_null() {
            return Err(EPROBE_DEFER);
        }
        // SAFETY: By this function's contract `ptr` is the AOP core's driver data: a pinned box
        // holding the core's driver type, which is `#[repr(transparent)]` over an `Arc<dyn AOP>`,
        // and it stays valid while `child` is registered.
        let aop = unsafe { Pin::<KBox<Arc<dyn AOP>>>::borrow(ptr) };
        Ok((*aop).clone())
    }
}

/// A child driver's fake-HID subscription on an AOP service.
///
/// The AOP core calls the listener from its receive worker for as long as the subscription
/// exists, so the child has to end it before it releases anything the listener uses. Call
/// [`FakehidRegistration::unregister`] from the driver's `unbind`, while those resources are
/// still alive; dropping the registration unregisters as well, as a fallback for a failed probe.
pub struct FakehidRegistration {
    aop: Arc<dyn AOP>,
    service: EPICService,
    registered: Atomic<bool>,
}

impl FakehidRegistration {
    /// Subscribes `listener` to the fake-HID reports of `service`.
    pub fn new(
        aop: Arc<dyn AOP>,
        service: EPICService,
        listener: Arc<dyn FakehidListener>,
    ) -> Result<Self> {
        aop.add_fakehid_listener(service, listener)?;
        Ok(Self {
            aop,
            service,
            registered: Atomic::new(true),
        })
    }

    /// Ends the subscription. Returns once no callback into the listener is running any more;
    /// repeated calls do nothing.
    pub fn unregister(&self) {
        if self.registered.xchg(false, Relaxed) {
            self.aop.remove_fakehid_listener(&self.service);
        }
    }
}

impl Drop for FakehidRegistration {
    fn drop(&mut self) {
        self.unregister();
    }
}

/// Converts a text representation of a FourCC to u32
pub const fn from_fourcc(b: &[u8]) -> u32 {
    b[3] as u32 | (b[2] as u32) << 8 | (b[1] as u32) << 16 | (b[0] as u32) << 24
}
