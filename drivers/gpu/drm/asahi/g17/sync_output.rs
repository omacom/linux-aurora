// SPDX-License-Identifier: GPL-2.0-only OR MIT
//! Atomic preparation of a queue completion scope and its exported signals.

use kernel::{bindings, dma_fence::{Fence, RawDmaFence}, prelude::*};

// Wire values also documented in include/uapi/drm/asahi_drm.h. Keeping these
// local permits building this module against an older kernel's Rust bindings.
pub(crate) const SYNC_CUMULATIVE: u32 = 2;
pub(crate) const FEATURE_CUMULATIVE_SIGNALS: u64 = 1 << 29;

unsafe extern "C" {
    fn asahi_g17_signals_new(syncs: *const SignalSpec, count: usize, anchor: usize,
        error: *mut i32) -> *mut core::ffi::c_void;
    fn asahi_g17_signals_free(bundle: *mut core::ffi::c_void);
    fn asahi_g17_signals_prepare(bundle: *mut core::ffi::c_void,
        current: *mut bindings::dma_fence, compute_only: bool) -> i32;
    fn asahi_g17_signals_commit(bundle: *mut core::ffi::c_void);
    fn asahi_g17_signals_fail(bundle: *mut core::ffi::c_void,
        failure: *mut bindings::dma_fence);
}

#[repr(C)]
struct SignalSpec {
    syncobj: *mut core::ffi::c_void,
    point: u64,
    timeline: u32,
}

/// Owns syncobj references and preallocated chain nodes; never owns user pointers.
pub(crate) struct SignalBundle(*mut core::ffi::c_void);

const INLINE_SIGNAL_SPECS: usize = 4;

impl SignalBundle {
    /// C retains references before the borrowed sync items can be dropped.
    pub(crate) fn new(syncs: &[crate::file::SyncItem], anchor: usize) -> Result<Self> {
        let mut error = 0;
        let raw = if syncs.len() <= INLINE_SIGNAL_SPECS {
            let mut specs = [const {
                SignalSpec {
                    syncobj: core::ptr::null_mut(),
                    point: 0,
                    timeline: 0,
                }
            }; INLINE_SIGNAL_SPECS];
            for (dst, sync) in specs.iter_mut().zip(syncs.iter()) {
                *dst = SignalSpec {
                    syncobj: sync.syncobj.as_raw().cast(),
                    point: sync.timeline_value,
                    timeline: u32::from(sync.timeline),
                };
            }
            // SAFETY: All entries borrow live sync objects; C copies the entries and
            // acquires its own references before returning.
            unsafe { asahi_g17_signals_new(specs.as_ptr(), syncs.len(), anchor, &mut error) }
        } else {
            let mut specs = KVec::with_capacity(syncs.len(), GFP_KERNEL)?;
            for sync in syncs {
                specs.push(
                    SignalSpec {
                        syncobj: sync.syncobj.as_raw().cast(),
                        point: sync.timeline_value,
                        timeline: u32::from(sync.timeline),
                    },
                    GFP_KERNEL,
                )?;
            }
            // SAFETY: All entries borrow live sync objects; C copies the entries and
            // acquires its own references before returning.
            unsafe { asahi_g17_signals_new(specs.as_ptr(), specs.len(), anchor, &mut error) }
        };
        if raw.is_null() {
            return Err(Error::from_errno(error));
        }
        Ok(Self(raw))
    }

    /// Allocates what publishing `current` needs, storing nothing in an output yet.
    pub(crate) fn prepare(&mut self, current: &Fence, compute_only: bool) -> Result {
        // SAFETY: The bundle and current fence are owned for this call; C takes
        // its own references and reports failure before any store.
        let error = unsafe { asahi_g17_signals_prepare(self.0, current.raw(), compute_only) };
        if error == 0 { Ok(()) } else { Err(Error::from_errno(error)) }
    }

    /// [`Self::prepare`] and [`Self::commit`] at once: fails before any store. G16 publishes
    /// this way; G17 commits only once its commands are queued.
    #[cfg(CONFIG_DRM_ASAHI_G16)]
    pub(crate) fn publish(&mut self, current: &Fence, compute_only: bool) -> Result {
        self.prepare(current, compute_only)?;
        self.commit();
        Ok(())
    }

    /// Publishes what [`Self::prepare`] allocated in every output.
    pub(crate) fn commit(&mut self) {
        // SAFETY: The bundle is owned; C stores only what prepare allocated.
        unsafe { asahi_g17_signals_commit(self.0) };
    }

    pub(crate) fn fail(&mut self, failure: &Fence) {
        // SAFETY: Live owned arguments; this only consumes uninstalled chain nodes.
        unsafe { asahi_g17_signals_fail(self.0, failure.raw()) };
    }
}

impl Drop for SignalBundle {
    fn drop(&mut self) {
        // SAFETY: Exactly one owner; published syncobjs retain their own fences.
        unsafe { asahi_g17_signals_free(self.0) };
    }
}
