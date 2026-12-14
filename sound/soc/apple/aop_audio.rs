// SPDX-License-Identifier: GPL-2.0-only OR MIT
#![recursion_limit = "2048"]

//! Apple AOP audio driver
//!
//! One driver for the audio services of the AOP co-processor on every Apple
//! silicon Mac.  The compatible selects what the firmware offers:
//!
//! * the PDM microphones behind an `audio` node (T8103 to T6041): one card,
//!   with the high-power microphone array read over ADMAC, and on T6041 the
//!   speaker and headphone jack streams (`aop_spkr`);
//! * the T8140 services (`aop_t8140`): a card with the low-power and the
//!   high-quality microphones, and the back-end DAIs of the headphone jack
//!   and the speakers that macaudio links into its card.
//!
//! Closing the lid of a MacBook disconnects its internal microphones in
//! hardware.  Every microphone card has an "Internal Mic" jack that reads
//! unplugged while a lid is closed (`aop_lid`), so userspace stops offering
//! them.
//!
//! Copyright (C) The Asahi Linux Contributors

use core::fmt;
use core::{
    ffi::c_void,
    mem,
    ptr,
    slice, //
};

use aop_mic as mic;
use kernel::{
    bindings,
    c_str,
    device,
    device::property::FwNode,
    device::Core,
    dma::{Device as DmaDevice, DmaMask},
    error::from_err_ptr,
    module_platform_driver,
    new_mutex,
    of,
    platform,
    prelude::*,
    soc::apple::aop::{
        from_fourcc,
        EPICService,
        AOP, //
    },
    str::CString,
    sync::{
        aref::ARef,
        atomic::{
            Acquire,
            Atomic,
            AtomicFlag,
            Relaxed,
            Release, //
        },
        Arc,
        Mutex, //
    },
    types::{ForeignOwnable, ScopeGuard},
    workqueue::{self, impl_has_work, new_work, Work, WorkItem}, //
};

unsafe extern "C" {
    /// The array's capture privacy gate (aop-capture-indicator.c): 0 once the
    /// display confirmed or released the indicator, 1 when the node does not
    /// wire it, or a negative errno.
    fn apple_aop_hpai_indicator_set(dev: *mut c_void, on: bool) -> i32;
    /// Before the card is registered, marks the array's capture PCM as shown
    /// by the kernel's indicator when the gate above is wired (0 if not).
    fn apple_aop_hpai_pcm_owner(dev: *mut c_void, pcm: *mut c_void) -> i32;
}

use pin_init::Zeroable;

mod aop_capture_gate;
mod aop_lid;
mod aop_lpai;
mod aop_mic;
mod aop_spkr;
mod aop_t8140;

/// An unaligned u32 type.
///
/// This is useful to avoid having to pack firmware structures entirely, since that is incompatible
/// with `#[derive(Debug)]` and atomics.
#[derive(Copy, Clone, Default)]
#[repr(C, packed(1))]
pub(crate) struct U32(pub(crate) u32);

// SAFETY: U32 is zeroable just like u32
unsafe impl Zeroable for U32 {}

impl fmt::Debug for U32 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let v = self.0;
        f.write_fmt(format_args!("{:#x}", v))
    }
}

const EPIC_SUBTYPE_WRAPPED_CALL: u16 = 0x20;
const CALLTYPE_AUDIO_ATTACH_DEVICE: u32 = 0xc3000002;
/// kIOReturnBusy: the firmware keeps an attachment for its lifetime, so a reload sees this.
const AUDIO_RET_BUSY: u32 = 0xe00002d5;
const CALLTYPE_AUDIO_SET_PROP: u32 = 0xc3000005;
const DECIM_NUM_COEFFS: usize = 120;
const DECIM_NUM_COEFFS_HF: usize = 1023;
const DECIMATION_RATIOS: [u8; 3] = [0xf, 5, 2];
const DECIMATION_RATIOS_HF: [u8; 3] = [10, 5, 3];
const DECIM_LATENCY: U32 = U32(15);
const DECIM_LATENCY_HF: u32 = 36;
const COEFFICIENTS: [u8; 400] = [
    0x88, 0x03, 0x00, 0x00, 0x82, 0x08, 0x00, 0x00, 0x51, 0x12, 0x00, 0x00, 0x0a, 0x23, 0x00, 0x00,
    0xce, 0x3d, 0x00, 0x00, 0x97, 0x66, 0x00, 0x00, 0x43, 0xa2, 0x00, 0x00, 0x9c, 0xf6, 0x00, 0x00,
    0x53, 0x6a, 0x01, 0x00, 0xe6, 0x04, 0x02, 0x00, 0x7e, 0xce, 0x02, 0x00, 0xae, 0xcf, 0x03, 0x00,
    0x2e, 0x11, 0x05, 0x00, 0x7d, 0x9b, 0x06, 0x00, 0x75, 0x76, 0x08, 0x00, 0xd8, 0xa8, 0x0a, 0x00,
    0xd2, 0x37, 0x0d, 0x00, 0x82, 0x26, 0x10, 0x00, 0x86, 0x75, 0x13, 0x00, 0x97, 0x22, 0x17, 0x00,
    0x39, 0x28, 0x1b, 0x00, 0x89, 0x7d, 0x1f, 0x00, 0x2e, 0x16, 0x24, 0x00, 0x69, 0xe2, 0x28, 0x00,
    0x56, 0xcf, 0x2d, 0x00, 0x51, 0xc7, 0x32, 0x00, 0x80, 0xb2, 0x37, 0x00, 0x87, 0x77, 0x3c, 0x00,
    0x4c, 0xfc, 0x40, 0x00, 0xd9, 0x26, 0x45, 0x00, 0x47, 0xde, 0x48, 0x00, 0xa0, 0x0b, 0x4c, 0x00,
    0xc1, 0x9a, 0x4e, 0x00, 0x1f, 0x7b, 0x50, 0x00, 0x68, 0xa0, 0x51, 0x00, 0x06, 0x03, 0x52, 0x00,
    0x4a, 0x25, 0x00, 0x00, 0x4c, 0xaf, 0x00, 0x00, 0xc0, 0x07, 0x02, 0x00, 0x45, 0x99, 0x04, 0x00,
    0x9a, 0x84, 0x08, 0x00, 0x7d, 0x38, 0x0d, 0x00, 0x5f, 0x1a, 0x11, 0x00, 0xd9, 0x81, 0x11, 0x00,
    0x80, 0x44, 0x0b, 0x00, 0x8e, 0xe5, 0xfb, 0xff, 0xca, 0x32, 0xe3, 0xff, 0x52, 0xc7, 0xc4, 0xff,
    0xa6, 0xbc, 0xa8, 0xff, 0x83, 0xe6, 0x9a, 0xff, 0xb8, 0x5b, 0xa8, 0xff, 0x6b, 0xae, 0xdb, 0xff,
    0xe7, 0xd8, 0x38, 0x00, 0x24, 0x42, 0xba, 0x00, 0x33, 0x20, 0x50, 0x01, 0x6e, 0xdc, 0xe2, 0x01,
    0x42, 0x23, 0x58, 0x02, 0x2c, 0x50, 0x99, 0x02, 0xcf, 0xfa, 0xff, 0xff, 0x53, 0x0a, 0xff, 0xff,
    0x66, 0x23, 0xfb, 0xff, 0xa0, 0x3e, 0xf4, 0xff, 0xe6, 0x68, 0xf0, 0xff, 0xb8, 0x35, 0xf7, 0xff,
    0x56, 0xec, 0x04, 0x00, 0x37, 0xa3, 0x09, 0x00, 0x00, 0xd4, 0xfe, 0xff, 0x78, 0xa3, 0xf5, 0xff,
    0x03, 0xbf, 0xfe, 0xff, 0x84, 0xd5, 0x0b, 0x00, 0xbe, 0x0b, 0x04, 0x00, 0x52, 0x54, 0xf2, 0xff,
    0x6d, 0x3f, 0xf8, 0xff, 0xc5, 0x7f, 0x0f, 0x00, 0xe6, 0x9e, 0x0c, 0x00, 0x79, 0x03, 0xef, 0xff,
    0xd5, 0x33, 0xed, 0xff, 0xec, 0xd1, 0x11, 0x00, 0x7d, 0x69, 0x1a, 0x00, 0xd6, 0x55, 0xee, 0xff,
    0x88, 0x66, 0xdc, 0xff, 0x57, 0x26, 0x10, 0x00, 0xc7, 0x8d, 0x2e, 0x00, 0x82, 0x2e, 0xf3, 0xff,
    0x63, 0x69, 0xc4, 0xff, 0xcd, 0x08, 0x07, 0x00, 0x35, 0x34, 0x4b, 0x00, 0xaf, 0x21, 0x02, 0x00,
    0x83, 0xb6, 0xa1, 0xff, 0xe2, 0xd5, 0xef, 0xff, 0x94, 0x9b, 0x76, 0x00, 0xf3, 0xd7, 0x25, 0x00,
    0xff, 0xfc, 0x67, 0xff, 0xe3, 0xac, 0xb6, 0xff, 0x52, 0x1b, 0xcc, 0x00, 0x3c, 0x8a, 0x8b, 0x00,
    0x9f, 0x0c, 0xcd, 0xfe, 0x5c, 0x68, 0xcc, 0xfe, 0x4d, 0xc5, 0x98, 0x02, 0x82, 0xcf, 0xfb, 0x06,
];
const COEFFICIENTS_HF: [u8; 3088] = [
    0x6b, 0xae, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x70, 0x95, 0xfe, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x47, 0xf1, 0xfb, 0xff, 0xff, 0xff, 0xff, 0xff, 0x01, 0x72, 0xf6, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x6b, 0x6f, 0xec, 0xff, 0xff, 0xff, 0xff, 0xff, 0x46, 0xd3, 0xdb, 0xff, 0xff, 0xff, 0xff, 0xff,
    0xc2, 0x82, 0xc2, 0xff, 0xff, 0xff, 0xff, 0xff, 0xbd, 0xb2, 0x9e, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x4c, 0xa8, 0x6f, 0xff, 0xff, 0xff, 0xff, 0xff, 0x99, 0x69, 0x36, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x1d, 0xa3, 0xf6, 0xfe, 0xff, 0xff, 0xff, 0xff, 0x4c, 0x45, 0xb7, 0xfe, 0xff, 0xff, 0xff, 0xff,
    0x64, 0xec, 0x82, 0xfe, 0xff, 0xff, 0xff, 0xff, 0x0c, 0x9d, 0x67, 0xfe, 0xff, 0xff, 0xff, 0xff,
    0x79, 0xd7, 0x75, 0xfe, 0xff, 0xff, 0xff, 0xff, 0xfc, 0xb5, 0xbe, 0xfe, 0xff, 0xff, 0xff, 0xff,
    0x7c, 0x3e, 0x51, 0xff, 0xff, 0xff, 0xff, 0xff, 0x9b, 0xf3, 0x36, 0x00, 0x00, 0x00, 0x00, 0x00,
    0xc9, 0x1d, 0x70, 0x01, 0x00, 0x00, 0x00, 0x00, 0x1e, 0x41, 0xf0, 0x02, 0x00, 0x00, 0x00, 0x00,
    0xed, 0x80, 0x9b, 0x04, 0x00, 0x00, 0x00, 0x00, 0x43, 0x9c, 0x45, 0x06, 0x00, 0x00, 0x00, 0x00,
    0xaa, 0x3b, 0xb3, 0x07, 0x00, 0x00, 0x00, 0x00, 0x4e, 0xfe, 0x9d, 0x08, 0x00, 0x00, 0x00, 0x00,
    0x18, 0x76, 0xbb, 0x08, 0x00, 0x00, 0x00, 0x00, 0x48, 0xc4, 0xc6, 0x07, 0x00, 0x00, 0x00, 0x00,
    0x8b, 0x1a, 0x8c, 0x05, 0x00, 0x00, 0x00, 0x00, 0x48, 0xe3, 0xf4, 0x01, 0x00, 0x00, 0x00, 0x00,
    0x89, 0xfc, 0x12, 0xfd, 0xff, 0xff, 0xff, 0xff, 0x5f, 0x39, 0x29, 0xf7, 0xff, 0xff, 0xff, 0xff,
    0x6d, 0x6a, 0xaf, 0xf0, 0xff, 0xff, 0xff, 0xff, 0x64, 0x7b, 0x50, 0xea, 0xff, 0xff, 0xff, 0xff,
    0xef, 0xc6, 0xe1, 0xe4, 0xff, 0xff, 0xff, 0xff, 0xfb, 0x8c, 0x53, 0xe1, 0xff, 0xff, 0xff, 0xff,
    0x0d, 0x64, 0x9b, 0xe0, 0xff, 0xff, 0xff, 0xff, 0x09, 0x6d, 0x9a, 0xe3, 0xff, 0xff, 0xff, 0xff,
    0x19, 0xe0, 0x01, 0xeb, 0xff, 0xff, 0xff, 0xff, 0x17, 0x15, 0x39, 0xf7, 0xff, 0xff, 0xff, 0xff,
    0x19, 0x59, 0x48, 0x08, 0x00, 0x00, 0x00, 0x00, 0xe2, 0xa1, 0xcb, 0x1d, 0x00, 0x00, 0x00, 0x00,
    0x64, 0x81, 0xef, 0x36, 0x00, 0x00, 0x00, 0x00, 0xe3, 0xa9, 0x79, 0x52, 0x00, 0x00, 0x00, 0x00,
    0x7f, 0x02, 0xdd, 0x6e, 0x00, 0x00, 0x00, 0x00, 0x4a, 0xdf, 0x57, 0x8a, 0x00, 0x00, 0x00, 0x00,
    0xfb, 0x9f, 0x19, 0xa3, 0x00, 0x00, 0x00, 0x00, 0x47, 0xeb, 0x6b, 0xb7, 0x00, 0x00, 0x00, 0x00,
    0x9d, 0x23, 0xdb, 0xc5, 0x00, 0x00, 0x00, 0x00, 0x6f, 0x9d, 0x59, 0xcd, 0x00, 0x00, 0x00, 0x00,
    0x6f, 0x9d, 0x59, 0xcd, 0x00, 0x00, 0x00, 0x00, 0x9d, 0x23, 0xdb, 0xc5, 0x00, 0x00, 0x00, 0x00,
    0x47, 0xeb, 0x6b, 0xb7, 0x00, 0x00, 0x00, 0x00, 0xfb, 0x9f, 0x19, 0xa3, 0x00, 0x00, 0x00, 0x00,
    0x4a, 0xdf, 0x57, 0x8a, 0x00, 0x00, 0x00, 0x00, 0x7f, 0x02, 0xdd, 0x6e, 0x00, 0x00, 0x00, 0x00,
    0xe3, 0xa9, 0x79, 0x52, 0x00, 0x00, 0x00, 0x00, 0x64, 0x81, 0xef, 0x36, 0x00, 0x00, 0x00, 0x00,
    0xe2, 0xa1, 0xcb, 0x1d, 0x00, 0x00, 0x00, 0x00, 0x19, 0x59, 0x48, 0x08, 0x00, 0x00, 0x00, 0x00,
    0x17, 0x15, 0x39, 0xf7, 0xff, 0xff, 0xff, 0xff, 0x19, 0xe0, 0x01, 0xeb, 0xff, 0xff, 0xff, 0xff,
    0x09, 0x6d, 0x9a, 0xe3, 0xff, 0xff, 0xff, 0xff, 0x0d, 0x64, 0x9b, 0xe0, 0xff, 0xff, 0xff, 0xff,
    0xfb, 0x8c, 0x53, 0xe1, 0xff, 0xff, 0xff, 0xff, 0xef, 0xc6, 0xe1, 0xe4, 0xff, 0xff, 0xff, 0xff,
    0x64, 0x7b, 0x50, 0xea, 0xff, 0xff, 0xff, 0xff, 0x6d, 0x6a, 0xaf, 0xf0, 0xff, 0xff, 0xff, 0xff,
    0x5f, 0x39, 0x29, 0xf7, 0xff, 0xff, 0xff, 0xff, 0x89, 0xfc, 0x12, 0xfd, 0xff, 0xff, 0xff, 0xff,
    0x48, 0xe3, 0xf4, 0x01, 0x00, 0x00, 0x00, 0x00, 0x8b, 0x1a, 0x8c, 0x05, 0x00, 0x00, 0x00, 0x00,
    0x48, 0xc4, 0xc6, 0x07, 0x00, 0x00, 0x00, 0x00, 0x18, 0x76, 0xbb, 0x08, 0x00, 0x00, 0x00, 0x00,
    0x4e, 0xfe, 0x9d, 0x08, 0x00, 0x00, 0x00, 0x00, 0xaa, 0x3b, 0xb3, 0x07, 0x00, 0x00, 0x00, 0x00,
    0x43, 0x9c, 0x45, 0x06, 0x00, 0x00, 0x00, 0x00, 0xed, 0x80, 0x9b, 0x04, 0x00, 0x00, 0x00, 0x00,
    0x1e, 0x41, 0xf0, 0x02, 0x00, 0x00, 0x00, 0x00, 0xc9, 0x1d, 0x70, 0x01, 0x00, 0x00, 0x00, 0x00,
    0x9b, 0xf3, 0x36, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7c, 0x3e, 0x51, 0xff, 0xff, 0xff, 0xff, 0xff,
    0xfc, 0xb5, 0xbe, 0xfe, 0xff, 0xff, 0xff, 0xff, 0x79, 0xd7, 0x75, 0xfe, 0xff, 0xff, 0xff, 0xff,
    0x0c, 0x9d, 0x67, 0xfe, 0xff, 0xff, 0xff, 0xff, 0x64, 0xec, 0x82, 0xfe, 0xff, 0xff, 0xff, 0xff,
    0x4c, 0x45, 0xb7, 0xfe, 0xff, 0xff, 0xff, 0xff, 0x1d, 0xa3, 0xf6, 0xfe, 0xff, 0xff, 0xff, 0xff,
    0x99, 0x69, 0x36, 0xff, 0xff, 0xff, 0xff, 0xff, 0x4c, 0xa8, 0x6f, 0xff, 0xff, 0xff, 0xff, 0xff,
    0xbd, 0xb2, 0x9e, 0xff, 0xff, 0xff, 0xff, 0xff, 0xc2, 0x82, 0xc2, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x46, 0xd3, 0xdb, 0xff, 0xff, 0xff, 0xff, 0xff, 0x6b, 0x6f, 0xec, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x01, 0x72, 0xf6, 0xff, 0xff, 0xff, 0xff, 0xff, 0x47, 0xf1, 0xfb, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x70, 0x95, 0xfe, 0xff, 0xff, 0xff, 0xff, 0xff, 0x6b, 0xae, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x8f, 0xc2, 0xfd, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfa, 0x98, 0xf5, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x9f, 0x52, 0xe2, 0xff, 0xff, 0xff, 0xff, 0xff, 0x35, 0x21, 0xc1, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x25, 0xe4, 0x97, 0xff, 0xff, 0xff, 0xff, 0xff, 0xcd, 0xec, 0x7b, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x6b, 0x33, 0x94, 0xff, 0xff, 0xff, 0xff, 0xff, 0x4c, 0xd8, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x9a, 0x64, 0x14, 0x01, 0x00, 0x00, 0x00, 0x00, 0x75, 0x22, 0x92, 0x02, 0x00, 0x00, 0x00, 0x00,
    0x84, 0x8e, 0x2e, 0x04, 0x00, 0x00, 0x00, 0x00, 0x2f, 0x9d, 0x36, 0x05, 0x00, 0x00, 0x00, 0x00,
    0x68, 0x66, 0xc2, 0x04, 0x00, 0x00, 0x00, 0x00, 0xbf, 0x3c, 0x0b, 0x02, 0x00, 0x00, 0x00, 0x00,
    0x18, 0xf7, 0xe4, 0xfc, 0xff, 0xff, 0xff, 0xff, 0x1b, 0x0e, 0x2e, 0xf6, 0xff, 0xff, 0xff, 0xff,
    0x72, 0xea, 0xf7, 0xef, 0xff, 0xff, 0xff, 0xff, 0x41, 0xcb, 0x2e, 0xed, 0xff, 0xff, 0xff, 0xff,
    0x17, 0x9c, 0xae, 0xf0, 0xff, 0xff, 0xff, 0xff, 0xb1, 0xb5, 0xf1, 0xfb, 0xff, 0xff, 0xff, 0xff,
    0xe1, 0x3a, 0xca, 0x0d, 0x00, 0x00, 0x00, 0x00, 0xe4, 0xf4, 0xbe, 0x21, 0x00, 0x00, 0x00, 0x00,
    0x7e, 0x72, 0x94, 0x30, 0x00, 0x00, 0x00, 0x00, 0x4b, 0x8a, 0x37, 0x32, 0x00, 0x00, 0x00, 0x00,
    0x75, 0x57, 0xb8, 0x20, 0x00, 0x00, 0x00, 0x00, 0xd1, 0x52, 0x79, 0xfb, 0xff, 0xff, 0xff, 0xff,
    0x8e, 0x8f, 0x60, 0xc9, 0xff, 0xff, 0xff, 0xff, 0x32, 0x60, 0xeb, 0x98, 0xff, 0xff, 0xff, 0xff,
    0x65, 0x2d, 0x8f, 0x7d, 0xff, 0xff, 0xff, 0xff, 0x67, 0xdd, 0xb5, 0x8a, 0xff, 0xff, 0xff, 0xff,
    0x26, 0x98, 0x96, 0xcd, 0xff, 0xff, 0xff, 0xff, 0x1d, 0xe5, 0xcf, 0x47, 0x00, 0x00, 0x00, 0x00,
    0xe1, 0x3c, 0xb2, 0xec, 0x00, 0x00, 0x00, 0x00, 0x66, 0x20, 0x81, 0xa2, 0x01, 0x00, 0x00, 0x00,
    0x2b, 0xb4, 0xbe, 0x47, 0x02, 0x00, 0x00, 0x00, 0x99, 0x16, 0x3e, 0xbb, 0x02, 0x00, 0x00, 0x00,
    0xd9, 0x88, 0xb5, 0xe4, 0x02, 0x00, 0x00, 0x00, 0x99, 0x16, 0x3e, 0xbb, 0x02, 0x00, 0x00, 0x00,
    0x2b, 0xb4, 0xbe, 0x47, 0x02, 0x00, 0x00, 0x00, 0x66, 0x20, 0x81, 0xa2, 0x01, 0x00, 0x00, 0x00,
    0xe1, 0x3c, 0xb2, 0xec, 0x00, 0x00, 0x00, 0x00, 0x1d, 0xe5, 0xcf, 0x47, 0x00, 0x00, 0x00, 0x00,
    0x26, 0x98, 0x96, 0xcd, 0xff, 0xff, 0xff, 0xff, 0x67, 0xdd, 0xb5, 0x8a, 0xff, 0xff, 0xff, 0xff,
    0x65, 0x2d, 0x8f, 0x7d, 0xff, 0xff, 0xff, 0xff, 0x32, 0x60, 0xeb, 0x98, 0xff, 0xff, 0xff, 0xff,
    0x8e, 0x8f, 0x60, 0xc9, 0xff, 0xff, 0xff, 0xff, 0xd1, 0x52, 0x79, 0xfb, 0xff, 0xff, 0xff, 0xff,
    0x75, 0x57, 0xb8, 0x20, 0x00, 0x00, 0x00, 0x00, 0x4b, 0x8a, 0x37, 0x32, 0x00, 0x00, 0x00, 0x00,
    0x7e, 0x72, 0x94, 0x30, 0x00, 0x00, 0x00, 0x00, 0xe4, 0xf4, 0xbe, 0x21, 0x00, 0x00, 0x00, 0x00,
    0xe1, 0x3a, 0xca, 0x0d, 0x00, 0x00, 0x00, 0x00, 0xb1, 0xb5, 0xf1, 0xfb, 0xff, 0xff, 0xff, 0xff,
    0x17, 0x9c, 0xae, 0xf0, 0xff, 0xff, 0xff, 0xff, 0x41, 0xcb, 0x2e, 0xed, 0xff, 0xff, 0xff, 0xff,
    0x72, 0xea, 0xf7, 0xef, 0xff, 0xff, 0xff, 0xff, 0x1b, 0x0e, 0x2e, 0xf6, 0xff, 0xff, 0xff, 0xff,
    0x18, 0xf7, 0xe4, 0xfc, 0xff, 0xff, 0xff, 0xff, 0xbf, 0x3c, 0x0b, 0x02, 0x00, 0x00, 0x00, 0x00,
    0x68, 0x66, 0xc2, 0x04, 0x00, 0x00, 0x00, 0x00, 0x2f, 0x9d, 0x36, 0x05, 0x00, 0x00, 0x00, 0x00,
    0x84, 0x8e, 0x2e, 0x04, 0x00, 0x00, 0x00, 0x00, 0x75, 0x22, 0x92, 0x02, 0x00, 0x00, 0x00, 0x00,
    0x9a, 0x64, 0x14, 0x01, 0x00, 0x00, 0x00, 0x00, 0x4c, 0xd8, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x6b, 0x33, 0x94, 0xff, 0xff, 0xff, 0xff, 0xff, 0xcd, 0xec, 0x7b, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x25, 0xe4, 0x97, 0xff, 0xff, 0xff, 0xff, 0xff, 0x35, 0x21, 0xc1, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x9f, 0x52, 0xe2, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfa, 0x98, 0xf5, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x8f, 0xc2, 0xfd, 0xff, 0xff, 0xff, 0xff, 0xff, 0xc0, 0x83, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x79, 0x48, 0xfd, 0xff, 0xff, 0xff, 0xff, 0xff, 0x19, 0x6e, 0xf9, 0xff, 0xff, 0xff, 0xff, 0xff,
    0xb5, 0xec, 0xf4, 0xff, 0xff, 0xff, 0xff, 0xff, 0xbb, 0xbd, 0xf2, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x9a, 0xd2, 0xf5, 0xff, 0xff, 0xff, 0xff, 0xff, 0x70, 0x86, 0xfe, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x31, 0xdf, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0xd4, 0xed, 0x0d, 0x00, 0x00, 0x00, 0x00, 0x00,
    0xe0, 0x97, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x31, 0xa4, 0xfa, 0xff, 0xff, 0xff, 0xff, 0xff,
    0xc4, 0x9b, 0xed, 0xff, 0xff, 0xff, 0xff, 0xff, 0xc0, 0xf6, 0xec, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x00, 0xad, 0xfc, 0xff, 0xff, 0xff, 0xff, 0xff, 0xcc, 0x77, 0x13, 0x00, 0x00, 0x00, 0x00, 0x00,
    0xf9, 0x42, 0x1f, 0x00, 0x00, 0x00, 0x00, 0x00, 0xd0, 0xc9, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00,
    0xfc, 0xbf, 0xf2, 0xff, 0xff, 0xff, 0xff, 0xff, 0x94, 0x67, 0xd6, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x91, 0x9d, 0xd7, 0xff, 0xff, 0xff, 0xff, 0xff, 0xbe, 0x71, 0xfc, 0xff, 0xff, 0xff, 0xff, 0xff,
    0xf5, 0xde, 0x2c, 0x00, 0x00, 0x00, 0x00, 0x00, 0xad, 0xf3, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x61, 0xa5, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x97, 0xd1, 0xdc, 0xff, 0xff, 0xff, 0xff, 0xff,
    0xaf, 0x6c, 0xa9, 0xff, 0xff, 0xff, 0xff, 0xff, 0xa8, 0x0e, 0xb7, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x65, 0x2b, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0xed, 0x60, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x1f, 0x92, 0x77, 0x00, 0x00, 0x00, 0x00, 0x00, 0x6c, 0x3f, 0x2a, 0x00, 0x00, 0x00, 0x00, 0x00,
    0xd8, 0x9f, 0xa9, 0xff, 0xff, 0xff, 0xff, 0xff, 0x3d, 0x9f, 0x5c, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x87, 0xfc, 0x8f, 0xff, 0xff, 0xff, 0xff, 0xff, 0x99, 0xe7, 0x2d, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x8a, 0x5a, 0xbf, 0x00, 0x00, 0x00, 0x00, 0x00, 0xad, 0x57, 0xc3, 0x00, 0x00, 0x00, 0x00, 0x00,
    0xcd, 0x5a, 0x1e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x28, 0xd4, 0x43, 0xff, 0xff, 0xff, 0xff, 0xff,
    0xe0, 0x19, 0xe9, 0xfe, 0xff, 0xff, 0xff, 0xff, 0x68, 0xa7, 0x71, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x73, 0xe3, 0x8a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x69, 0x3a, 0x57, 0x01, 0x00, 0x00, 0x00, 0x00,
    0xba, 0xa4, 0x19, 0x01, 0x00, 0x00, 0x00, 0x00, 0x96, 0x6b, 0xdf, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x35, 0x3d, 0x93, 0xfe, 0xff, 0xff, 0xff, 0xff, 0x8d, 0xf7, 0x51, 0xfe, 0xff, 0xff, 0xff, 0xff,
    0x6e, 0x64, 0x7a, 0xff, 0xff, 0xff, 0xff, 0xff, 0x41, 0x7b, 0x3f, 0x01, 0x00, 0x00, 0x00, 0x00,
    0x27, 0xc5, 0x2f, 0x02, 0x00, 0x00, 0x00, 0x00, 0xb8, 0xbe, 0x5e, 0x01, 0x00, 0x00, 0x00, 0x00,
    0xc2, 0x04, 0x44, 0xff, 0xff, 0xff, 0xff, 0xff, 0x62, 0xfc, 0x83, 0xfd, 0xff, 0xff, 0xff, 0xff,
    0xbd, 0x4e, 0xac, 0xfd, 0xff, 0xff, 0xff, 0xff, 0x5f, 0x43, 0xd9, 0xff, 0xff, 0xff, 0xff, 0xff,
    0xe9, 0x98, 0x6d, 0x02, 0x00, 0x00, 0x00, 0x00, 0xd8, 0xdc, 0x3e, 0x03, 0x00, 0x00, 0x00, 0x00,
    0x68, 0xbb, 0x61, 0x01, 0x00, 0x00, 0x00, 0x00, 0x5c, 0x25, 0x1c, 0xfe, 0xff, 0xff, 0xff, 0xff,
    0x67, 0x17, 0x11, 0xfc, 0xff, 0xff, 0xff, 0xff, 0x11, 0xe7, 0x25, 0xfd, 0xff, 0xff, 0xff, 0xff,
    0xc8, 0xb5, 0xca, 0x00, 0x00, 0x00, 0x00, 0x00, 0xed, 0xa6, 0x2c, 0x04, 0x00, 0x00, 0x00, 0x00,
    0x8a, 0xb3, 0x5f, 0x04, 0x00, 0x00, 0x00, 0x00, 0x79, 0x42, 0xdd, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x78, 0x00, 0x3c, 0xfc, 0xff, 0xff, 0xff, 0xff, 0x3e, 0x3b, 0x50, 0xfa, 0xff, 0xff, 0xff, 0xff,
    0x0e, 0x98, 0x07, 0xfd, 0xff, 0xff, 0xff, 0xff, 0xb5, 0xe7, 0x8e, 0x02, 0x00, 0x00, 0x00, 0x00,
    0xcc, 0xd9, 0x7b, 0x06, 0x00, 0x00, 0x00, 0x00, 0x35, 0xf4, 0x4c, 0x05, 0x00, 0x00, 0x00, 0x00,
    0xfd, 0x2b, 0x7f, 0xff, 0xff, 0xff, 0xff, 0xff, 0x44, 0xf5, 0x8a, 0xf9, 0xff, 0xff, 0xff, 0xff,
    0x55, 0x2b, 0x7b, 0xf8, 0xff, 0xff, 0xff, 0xff, 0x21, 0x8f, 0xb0, 0xfd, 0xff, 0xff, 0xff, 0xff,
    0x4b, 0x6c, 0x5a, 0x05, 0x00, 0x00, 0x00, 0x00, 0x36, 0x50, 0x35, 0x09, 0x00, 0x00, 0x00, 0x00,
    0x00, 0xd8, 0xa1, 0x05, 0x00, 0x00, 0x00, 0x00, 0xd5, 0x27, 0xf7, 0xfc, 0xff, 0xff, 0xff, 0xff,
    0xac, 0x6c, 0x13, 0xf6, 0xff, 0xff, 0xff, 0xff, 0xaa, 0xdd, 0xf2, 0xf6, 0xff, 0xff, 0xff, 0xff,
    0x99, 0x6d, 0x89, 0xff, 0xff, 0xff, 0xff, 0xff, 0x68, 0x1a, 0x44, 0x09, 0x00, 0x00, 0x00, 0x00,
    0x44, 0x7e, 0x06, 0x0c, 0x00, 0x00, 0x00, 0x00, 0x80, 0x2e, 0xe4, 0x04, 0x00, 0x00, 0x00, 0x00,
    0xd8, 0x30, 0x0a, 0xf9, 0xff, 0xff, 0xff, 0xff, 0x43, 0xe2, 0x0e, 0xf2, 0xff, 0xff, 0xff, 0xff,
    0x75, 0x3f, 0x39, 0xf6, 0xff, 0xff, 0xff, 0xff, 0xb9, 0xab, 0xf0, 0x02, 0x00, 0x00, 0x00, 0x00,
    0x01, 0xe6, 0x34, 0x0e, 0x00, 0x00, 0x00, 0x00, 0x5d, 0xd6, 0x71, 0x0e, 0x00, 0x00, 0x00, 0x00,
    0x52, 0xee, 0x96, 0x02, 0x00, 0x00, 0x00, 0x00, 0x51, 0x29, 0xa6, 0xf3, 0xff, 0xff, 0xff, 0xff,
    0x09, 0x4e, 0xe9, 0xed, 0xff, 0xff, 0xff, 0xff, 0x06, 0xef, 0xe0, 0xf6, 0xff, 0xff, 0xff, 0xff,
    0x88, 0x68, 0x24, 0x08, 0x00, 0x00, 0x00, 0x00, 0xb2, 0x30, 0xdf, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x2e, 0xa3, 0xdb, 0x0f, 0x00, 0x00, 0x00, 0x00, 0xde, 0xdb, 0x51, 0xfe, 0xff, 0xff, 0xff, 0xff,
    0x93, 0xba, 0xef, 0xec, 0xff, 0xff, 0xff, 0xff, 0x0b, 0xb4, 0x38, 0xea, 0xff, 0xff, 0xff, 0xff,
    0xcd, 0x51, 0x75, 0xf9, 0xff, 0xff, 0xff, 0xff, 0x00, 0xbf, 0x2f, 0x0f, 0x00, 0x00, 0x00, 0x00,
    0x1c, 0x05, 0xc2, 0x19, 0x00, 0x00, 0x00, 0x00, 0x20, 0xed, 0xa0, 0x0f, 0x00, 0x00, 0x00, 0x00,
    0x3a, 0x63, 0xd8, 0xf7, 0xff, 0xff, 0xff, 0xff, 0x4b, 0xe2, 0x44, 0xe5, 0xff, 0xff, 0xff, 0xff,
    0x56, 0x89, 0xa8, 0xe7, 0xff, 0xff, 0xff, 0xff, 0x0e, 0x62, 0x60, 0xfe, 0xff, 0xff, 0xff, 0xff,
    0x85, 0x0c, 0xe2, 0x17, 0x00, 0x00, 0x00, 0x00, 0x91, 0x22, 0x3a, 0x1f, 0x00, 0x00, 0x00, 0x00,
    0xe7, 0x04, 0x34, 0x0d, 0x00, 0x00, 0x00, 0x00, 0xc6, 0xac, 0x28, 0xef, 0xff, 0xff, 0xff, 0xff,
    0x2e, 0xba, 0x30, 0xdd, 0xff, 0xff, 0xff, 0xff, 0x4c, 0x07, 0xdc, 0xe6, 0xff, 0xff, 0xff, 0xff,
    0x6d, 0x3e, 0xd5, 0x05, 0x00, 0x00, 0x00, 0x00, 0x5b, 0x0f, 0xd5, 0x21, 0x00, 0x00, 0x00, 0x00,
    0xbf, 0x57, 0x9f, 0x23, 0x00, 0x00, 0x00, 0x00, 0xae, 0x0a, 0x38, 0x08, 0x00, 0x00, 0x00, 0x00,
    0x58, 0xe7, 0x7c, 0xe4, 0xff, 0xff, 0xff, 0xff, 0xe9, 0x39, 0x50, 0xd5, 0xff, 0xff, 0xff, 0xff,
    0xb2, 0x32, 0x4d, 0xe8, 0xff, 0xff, 0xff, 0xff, 0x2c, 0x38, 0xc6, 0x0f, 0x00, 0x00, 0x00, 0x00,
    0x50, 0xcc, 0x83, 0x2c, 0x00, 0x00, 0x00, 0x00, 0x69, 0xb0, 0x69, 0x26, 0x00, 0x00, 0x00, 0x00,
    0x02, 0x91, 0x94, 0x00, 0x00, 0x00, 0x00, 0x00, 0xf0, 0x66, 0x3b, 0xd8, 0xff, 0xff, 0xff, 0xff,
    0x7d, 0xf0, 0x2a, 0xce, 0xff, 0xff, 0xff, 0xff, 0xb2, 0x0b, 0x2f, 0xec, 0xff, 0xff, 0xff, 0xff,
    0x2d, 0xad, 0xea, 0x1b, 0x00, 0x00, 0x00, 0x00, 0xee, 0xb9, 0x70, 0x37, 0x00, 0x00, 0x00, 0x00,
    0x74, 0xdc, 0x58, 0x27, 0x00, 0x00, 0x00, 0x00, 0xc5, 0xc2, 0x7c, 0xf6, 0xff, 0xff, 0xff, 0xff,
    0x0b, 0x05, 0xd6, 0xca, 0xff, 0xff, 0xff, 0xff, 0xc6, 0x46, 0x04, 0xc8, 0xff, 0xff, 0xff, 0xff,
    0x7e, 0x32, 0x57, 0xf2, 0xff, 0xff, 0xff, 0xff, 0x29, 0xa3, 0xd4, 0x29, 0x00, 0x00, 0x00, 0x00,
    0x62, 0x4d, 0x57, 0x42, 0x00, 0x00, 0x00, 0x00, 0x2c, 0x2a, 0x9a, 0x26, 0x00, 0x00, 0x00, 0x00,
    0x9a, 0x8d, 0x6a, 0xea, 0xff, 0xff, 0xff, 0xff, 0x1c, 0xe2, 0x9c, 0xbc, 0xff, 0xff, 0xff, 0xff,
    0xb5, 0x9c, 0xa8, 0xc2, 0xff, 0xff, 0xff, 0xff, 0x04, 0x55, 0x2d, 0xfa, 0xff, 0xff, 0xff, 0xff,
    0xd5, 0x68, 0x10, 0x39, 0x00, 0x00, 0x00, 0x00, 0x17, 0xa8, 0x64, 0x4d, 0x00, 0x00, 0x00, 0x00,
    0xc2, 0xca, 0xef, 0x24, 0x00, 0x00, 0x00, 0x00, 0xb2, 0xab, 0x16, 0xdd, 0xff, 0xff, 0xff, 0xff,
    0xec, 0x0e, 0x8c, 0xad, 0xff, 0xff, 0xff, 0xff, 0x63, 0x20, 0x34, 0xbd, 0xff, 0xff, 0xff, 0xff,
    0x62, 0xc0, 0x93, 0x02, 0x00, 0x00, 0x00, 0x00, 0xf6, 0x38, 0x40, 0x49, 0x00, 0x00, 0x00, 0x00,
    0xc2, 0x28, 0x75, 0x59, 0x00, 0x00, 0x00, 0x00, 0xf2, 0x57, 0xe8, 0x23, 0x00, 0x00, 0x00, 0x00,
    0x82, 0xda, 0x84, 0xcf, 0xff, 0xff, 0xff, 0xff, 0x2f, 0xeb, 0x20, 0x9d, 0xff, 0xff, 0xff, 0xff,
    0xb9, 0x6b, 0xc7, 0xb5, 0xff, 0xff, 0xff, 0xff, 0xb0, 0x48, 0xa8, 0x09, 0x00, 0x00, 0x00, 0x00,
    0x9c, 0x37, 0x15, 0x5a, 0x00, 0x00, 0x00, 0x00, 0x74, 0x23, 0x55, 0x68, 0x00, 0x00, 0x00, 0x00,
    0x8b, 0xd6, 0x4a, 0x26, 0x00, 0x00, 0x00, 0x00, 0x1e, 0xe6, 0x59, 0xc3, 0xff, 0xff, 0xff, 0xff,
    0x3d, 0x3f, 0x56, 0x8a, 0xff, 0xff, 0xff, 0xff, 0xa4, 0xcf, 0x12, 0xa9, 0xff, 0xff, 0xff, 0xff,
    0x3a, 0xc5, 0x14, 0x0c, 0x00, 0x00, 0x00, 0x00, 0xae, 0x04, 0xd9, 0x6a, 0x00, 0x00, 0x00, 0x00,
    0x27, 0xe7, 0xf0, 0x7c, 0x00, 0x00, 0x00, 0x00, 0x83, 0x35, 0xfc, 0x30, 0x00, 0x00, 0x00, 0x00,
    0x7c, 0xbf, 0xfb, 0xbb, 0xff, 0xff, 0xff, 0xff, 0x63, 0xba, 0x2d, 0x74, 0xff, 0xff, 0xff, 0xff,
    0x97, 0xe2, 0xab, 0x91, 0xff, 0xff, 0xff, 0xff, 0x57, 0xa5, 0x55, 0x03, 0x00, 0x00, 0x00, 0x00,
    0xf0, 0x0b, 0xae, 0x78, 0x00, 0x00, 0x00, 0x00, 0xa0, 0x97, 0xf1, 0x9a, 0x00, 0x00, 0x00, 0x00,
    0xc8, 0x79, 0xb8, 0x4c, 0x00, 0x00, 0x00, 0x00, 0xfb, 0x9a, 0xb7, 0xc1, 0xff, 0xff, 0xff, 0xff,
    0xe3, 0xf0, 0x39, 0x5c, 0xff, 0xff, 0xff, 0xff, 0xcb, 0x28, 0xc4, 0x67, 0xff, 0xff, 0xff, 0xff,
    0x79, 0xe2, 0xe5, 0xe1, 0xff, 0xff, 0xff, 0xff, 0x8c, 0x7a, 0x04, 0x79, 0x00, 0x00, 0x00, 0x00,
    0x84, 0xdc, 0x42, 0xc3, 0x00, 0x00, 0x00, 0x00, 0x87, 0xa2, 0x1c, 0x88, 0x00, 0x00, 0x00, 0x00,
    0x26, 0x4e, 0xaa, 0xe9, 0xff, 0xff, 0xff, 0xff, 0x45, 0x8e, 0x53, 0x50, 0xff, 0xff, 0xff, 0xff,
    0xad, 0x81, 0xc2, 0x25, 0xff, 0xff, 0xff, 0xff, 0x16, 0x3c, 0x3e, 0x8d, 0xff, 0xff, 0xff, 0xff,
    0x5f, 0xde, 0x95, 0x49, 0x00, 0x00, 0x00, 0x00, 0x91, 0xc6, 0x7f, 0xe2, 0x00, 0x00, 0x00, 0x00,
    0xe8, 0x96, 0x73, 0xf1, 0x00, 0x00, 0x00, 0x00, 0xcf, 0x44, 0x66, 0x64, 0x00, 0x00, 0x00, 0x00,
    0xb6, 0xf3, 0xb5, 0x8b, 0xff, 0xff, 0xff, 0xff, 0x2e, 0xbd, 0x92, 0xea, 0xfe, 0xff, 0xff, 0xff,
    0x06, 0x5a, 0xb8, 0xe7, 0xfe, 0xff, 0xff, 0xff, 0x2d, 0xca, 0x07, 0x8f, 0xff, 0xff, 0xff, 0xff,
    0xca, 0x3a, 0xeb, 0x88, 0x00, 0x00, 0x00, 0x00, 0xab, 0xac, 0x3a, 0x4b, 0x01, 0x00, 0x00, 0x00,
    0x4f, 0x55, 0xde, 0x65, 0x01, 0x00, 0x00, 0x00, 0xa5, 0x44, 0x63, 0xbf, 0x00, 0x00, 0x00, 0x00,
    0xc6, 0x47, 0x94, 0xa1, 0xff, 0xff, 0xff, 0xff, 0xb0, 0x5c, 0xad, 0x92, 0xfe, 0xff, 0xff, 0xff,
    0x62, 0x2e, 0x32, 0x13, 0xfe, 0xff, 0xff, 0xff, 0xe9, 0xae, 0xe5, 0x63, 0xfe, 0xff, 0xff, 0xff,
    0xdd, 0x67, 0xd8, 0x6e, 0xff, 0xff, 0xff, 0xff, 0xbb, 0xab, 0x7c, 0xd9, 0x00, 0x00, 0x00, 0x00,
    0x69, 0x27, 0x26, 0x31, 0x02, 0x00, 0x00, 0x00, 0x43, 0x5c, 0xb1, 0x19, 0x03, 0x00, 0x00, 0x00,
    0x49, 0xaf, 0xf9, 0x69, 0x03, 0x00, 0x00, 0x00, 0x2d, 0x04, 0x67, 0x2e, 0x03, 0x00, 0x00, 0x00,
    0xee, 0x25, 0x09, 0x97, 0x02, 0x00, 0x00, 0x00, 0xea, 0x83, 0xfb, 0xdd, 0x01, 0x00, 0x00, 0x00,
    0xda, 0x7a, 0x51, 0x32, 0x01, 0x00, 0x00, 0x00, 0x1f, 0xcb, 0x0c, 0xae, 0x00, 0x00, 0x00, 0x00,
    0xba, 0xe8, 0xe9, 0x56, 0x00, 0x00, 0x00, 0x00, 0xb6, 0xe4, 0x85, 0x25, 0x00, 0x00, 0x00, 0x00,
    0xbd, 0xc0, 0x9e, 0x0d, 0x00, 0x00, 0x00, 0x00, 0xf7, 0x2a, 0xf5, 0x03, 0x00, 0x00, 0x00, 0x00,
    0xb1, 0xdb, 0xd5, 0x00, 0x00, 0x00, 0x00, 0x00, 0xd2, 0x5f, 0x19, 0x00, 0x00, 0x00, 0x00, 0x00,
];
const FILTER_LENGTHS: U32 = U32(0x542c47);
const FILTER_LENGTHS_HF: u32 = 0xd94960;
const AUDIO_DEV_PDM0: u32 = from_fourcc(b"pdm0");
const AUDIO_DEV_LPAI: u32 = from_fourcc(b"lpai");
const AUDIO_DEV_HPAI: u32 = from_fourcc(b"hpai");
/// The PDM array's capture channels.
const HQAI_CHANNELS: u32 = 3;
/// The PDM array's only rate.
const HQAI_RATE: u32 = 48000;
const POWER_STATE_OFF: u32 = from_fourcc(b"idle");
const POWER_STATE_IDLE: u32 = from_fourcc(b"pw1 ");
const POWER_STATE_ON: u32 = from_fourcc(b"pwrd");

#[repr(C, packed)]
#[derive(Clone, Copy, Default)]
struct AudioAttachDevice {
    _zero0: u32,
    unk0: u32,
    calltype: u32,
    _zero1: u64,
    _zero2: u64,
    _pad0: u32,
    len: u64,
    dev_id: u32,
    _pad1: u32,
}

impl AudioAttachDevice {
    fn new(dev_id: u32) -> AudioAttachDevice {
        AudioAttachDevice {
            unk0: 0xFFFFFFFF,
            calltype: CALLTYPE_AUDIO_ATTACH_DEVICE,
            dev_id,
            len: 0x2c,
            ..AudioAttachDevice::default()
        }
    }
}

// macOS sets node property 300 to the three channel masks of the ADT node /product/audio
// (supportedChannels, enabledChannels, historyChannels).
#[repr(C, packed(4))]
#[derive(Clone, Copy, Default)]
struct LpaiChannelControl {
    supported: u32,
    enabled: u32,
    history: u32,
}

#[repr(C, packed(4))]
#[derive(Clone, Copy, Default)]
struct LpaiChannelConfig {
    channels_enabled: u32,
    channels_supported: u32,
    voice_trigger_channel: u32,
    unk4: u32,
}

#[repr(C, packed(4))]
#[derive(Debug, Copy, Clone)]
struct PDMConfig {
    bytes_per_sample: u32,
    clock_source: u32,
    pdm_frequency: u32,
    pdmc_frequency: u32,
    slow_clock_speed: u32,
    fast_clock_speed: u32,
    channel_polarity_select: u32,
    unk1: u8,
    channel_phase_select: U32,
    unk2: u8,
    decim: DecimatorConfig,
    mic_turn_on_time_valid: U32,
    mic_turn_on_time_ms: U32,
    _zero0: [u8; 8],
    _zero1: [u8; 8],
    mic_settle_time_valid: U32,
    mic_settle_time_ms: U32,
    _zero2: [u8; 69], // ?????
    _pad_extra: u8, // extra padding to increase the struct size to multiple of mem::size_of::<u32>()
}
// PDMConfig is intended to use `#[repr(C, packed)]` but this
// conflicts ith pin_init. Instead just ensure that it has the same size as if
// it where packed.
static_assert!(mem::size_of::<PDMConfig>() == 34 + mem::size_of::<DecimatorConfig>() + 32 + 69 + 1);

unsafe impl Zeroable for PDMConfig {}

#[repr(C, packed(4))]
#[derive(Debug, Copy, Clone)]
struct DecimatorConfig {
    latency: U32,
    ratio1: u8,
    ratio2: u8,
    ratio3: u8,
    _pad0: u8,
    filter_lengths: U32,
    coeff_bulk: U32,
    coeffs: [u8; DECIM_NUM_COEFFS * mem::size_of::<u32>()],
}
// DecimatorConfig is intended to use `#[repr(C, packed)]` but this
// conflicts ith pin_init. Instead just ensure that it has the same size as if
// it where packed.
static_assert!(mem::size_of::<DecimatorConfig>() == 16 + (DECIM_NUM_COEFFS * 4));

unsafe impl Zeroable for DecimatorConfig {}

#[repr(C, packed(4))]
#[derive(Debug, Copy, Clone)]
struct DecimatorConfigHf {
    latency: u32,
    ratio1: u8,
    ratio2: u8,
    ratio3: u8,
    _pad0: u8,
    filter_lengths: u32,
    coeff_bulk: u32,
    coeffs: [u8; DECIM_NUM_COEFFS_HF * mem::size_of::<u64>()],
}
// DecimatorConfigHf is intended to use `#[repr(C, packed)]` but this
// conflicts ith pin_init. Instead just ensure that it has the same size as if
// it where packed.
static_assert!(mem::size_of::<DecimatorConfigHf>() == 16 + (DECIM_NUM_COEFFS_HF * 8));

unsafe impl Zeroable for DecimatorConfigHf {}

#[repr(C, packed(4))]
#[derive(Clone, Copy, Default, Debug)]
struct PowerSetting {
    dev_id: u32,
    cookie: u32,
    _unk0: u32,
    _zero0: [u8; 8],
    target_pstate: u32,
    unk1: u32,
    _zero1: [u8; 20],
}

impl PowerSetting {
    fn new(dev_id: u32, cookie: u32, target_pstate: u32, unk1: u32) -> PowerSetting {
        PowerSetting {
            dev_id,
            cookie,
            target_pstate,
            unk1,
            ..PowerSetting::default()
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
struct AudioSetDeviceProp<T> {
    _zero0: u32,
    unk0: u32,
    calltype: u32,
    _zero1: [u8; 8],
    _zero2: [u8; 8],
    _pad0: u32,
    len: u32,
    _pad1: u32,
    dev_id: u32,
    modifier: u32,
    len2: u32,
    data: T,
}
// AudioSetDeviceProp<T> is intended to use `#[repr(C, packed)]` but this
// conflicts ith pin_init. Instead just ensure that it has the same size as if
// it where packed.
static_assert!(mem::size_of::<AudioSetDeviceProp<PDMConfig>>() == 52 + mem::size_of::<PDMConfig>());
static_assert!(
    mem::size_of::<AudioSetDeviceProp<DecimatorConfig>>() == 52 + mem::size_of::<DecimatorConfig>()
);
static_assert!(
    mem::size_of::<AudioSetDeviceProp<LpaiChannelConfig>>()
        == 52 + mem::size_of::<LpaiChannelConfig>()
);
static_assert!(
    mem::size_of::<AudioSetDeviceProp<PowerSetting>>() == 52 + mem::size_of::<PowerSetting>()
);
static_assert!(
    mem::size_of::<AudioSetDeviceProp<LpaiChannelControl>>()
        == 52 + mem::size_of::<LpaiChannelControl>()
);

impl<T: Default> AudioSetDeviceProp<T> {
    fn new(dev_id: u32, modifier: u32, data: T) -> AudioSetDeviceProp<T> {
        AudioSetDeviceProp {
            unk0: 0xFFFFFFFF,
            calltype: CALLTYPE_AUDIO_SET_PROP,
            dev_id,
            modifier,
            len: mem::size_of::<T>() as u32 + 0x30,
            len2: mem::size_of::<T>() as u32,
            data,
            ..AudioSetDeviceProp::default()
        }
    }
}

unsafe impl<T: Zeroable> Zeroable for AudioSetDeviceProp<T> {}

impl<T: Zeroable> AudioSetDeviceProp<T> {
    fn try_init<E>(
        dev_id: u32,
        modifier: u32,
        data: impl Init<T, E>,
    ) -> impl Init<AudioSetDeviceProp<T>, Error>
    where
        Error: From<E>,
    {
        try_init!(
            AudioSetDeviceProp {
                unk0: 0xFFFFFFFF,
                calltype: CALLTYPE_AUDIO_SET_PROP,
                dev_id,
                modifier,
                len: mem::size_of::<T>() as u32 + 0x30,
                len2: mem::size_of::<T>() as u32,
                data <- data,
                ..Zeroable::init_zeroed()
            }
        )
    }
}

struct SndSocAopHwConfig {
    bytes_per_sample: u32,
    hf_decimator: bool,
    // The T6040 firmware takes the microphone setup macOS sends. LPAI property 301 is the
    // read-only stream description; the channel masks are property 300 (12 bytes). A refused
    // step leaves out the microphones it sets up (see the probe), not the speaker or jack.
    t6040_flow: bool,
}

#[pin_data]
struct SndSocAopData {
    dev: ARef<device::Device>,
    adata: Arc<dyn AOP>,
    service: EPICService,
    pstate_cookie: Atomic<u32>,
    fwnode: ARef<FwNode>,
    hwdata: &'static SndSocAopHwConfig,
    /// Array captures open now (each holds the 'pwrd' state it set at open).
    open_streams: Atomic<u32>,
    /// PCM 0's single capture substream has a cyclic transfer paused for resume.
    dma_paused: AtomicFlag,
    /// The display confirmed the array's indicator and it is not released
    /// yet. Stays set while the firmware may still run the array.
    indicator_held: AtomicFlag,
    /// The array waits in `'pw1 '` after a system sleep until `resume_work`
    /// has the indicator confirmed again.
    regate: AtomicFlag,
    /// The `'pw1 '` request before the sleep failed: the array may still run,
    /// so `resume_work` confirms its stop before giving up the indicator.
    stop_unconfirmed: AtomicFlag,
    /// The open capture was refused by the display: it stays set up without
    /// any firmware power request, trigger START refuses it, and each prepare
    /// asks the display again.
    deferred: AtomicFlag,
    /// Runs the array again after a system sleep, once the panel is back.
    #[pin]
    resume_work: Work<SndSocAopData>,
    /// Serializes the array's indicator ownership and firmware power changes.
    #[pin]
    power: Mutex<()>,
}

// SAFETY: the fwnode reference (refcounted by the kernel) is only read for
// properties while probing; every other field is a thread-safe kernel type.
// The PCM callbacks already reach this data from any CPU.
unsafe impl Send for SndSocAopData {}
// SAFETY: see Send.
unsafe impl Sync for SndSocAopData {}

impl_has_work! {
    impl HasWork<Self> for SndSocAopData { self.resume_work }
}

impl WorkItem for SndSocAopData {
    type Pointer = Arc<Self>;

    /// The display resumes on its own schedule: wait here, outside the
    /// resume callbacks, for it to confirm the indicator again. Until then
    /// the array stays in `'pw1 '`, so the resumed DMA has no sample to move.
    fn run(this: Arc<Self>) {
        let _power = this.power.lock();
        if !this.regate.load(Acquire) {
            return;
        }
        // The indicator stays until the firmware has confirmed the array's stop.
        if this.stop_unconfirmed.load(Acquire) {
            if let Err(e) = this.set_audio_power(POWER_STATE_IDLE, 1) {
                dev_warn!(
                    this.dev,
                    "hpai: array stop still unconfirmed after the sleep: {:?}\n",
                    e
                );
                return;
            }
            this.stop_unconfirmed.store(false, Release);
        }
        this.indicator_off();
        if this.indicator_held.load(Acquire) {
            return;
        }
        if let Err(e) = this.indicator_on() {
            dev_warn!(this.dev, "hpai: array kept off after the sleep: {:?}\n", e);
            return;
        }
        if let Err(e) = this.set_audio_power(POWER_STATE_ON, 1) {
            dev_err!(
                this.dev,
                "array microphones not back after the sleep: {:?}\n",
                e
            );
            return;
        }
        this.regate.store(false, Release);
    }
}

impl SndSocAopData {
    fn new(
        dev: ARef<device::Device>,
        adata: Arc<dyn AOP>,
        service: EPICService,
        fwnode: ARef<FwNode>,
        hwdata: &'static SndSocAopHwConfig,
    ) -> Result<Arc<SndSocAopData>> {
        Ok(Arc::pin_init(
            try_pin_init!(SndSocAopData {
                dev,
                adata,
                service,
                fwnode,
                hwdata,
                pstate_cookie: Atomic::new(1),
                open_streams: Atomic::new(0),
                dma_paused: AtomicFlag::new(false),
                indicator_held: AtomicFlag::new(false),
                regate: AtomicFlag::new(false),
                stop_unconfirmed: AtomicFlag::new(false),
                deferred: AtomicFlag::new(false),
                resume_work <- new_work!("SndSocAopData::resume_work"),
                power <- new_mutex!(()),
            }),
            GFP_KERNEL,
        )?)
    }
    fn build_decimator_config(&self, decim: &mut DecimatorConfig) {
        decim.latency = DECIM_LATENCY;
        decim.ratio1 = DECIMATION_RATIOS[0];
        decim.ratio2 = DECIMATION_RATIOS[1];
        decim.ratio3 = DECIMATION_RATIOS[2];
        decim.filter_lengths = FILTER_LENGTHS;
        decim.coeff_bulk = U32(DECIM_NUM_COEFFS as u32);
        decim.coeffs[..COEFFICIENTS.len()].copy_from_slice(&COEFFICIENTS);
    }
    fn set_pdm_config(&self) -> Result<()> {
        let pdm_cfg = init!(PDMConfig {
            bytes_per_sample: self.hwdata.bytes_per_sample,
            clock_source: from_fourcc(b"pll "),
            pdm_frequency: 2400000,
            pdmc_frequency: 24000000,
            slow_clock_speed: 24000000,
            fast_clock_speed: 24000000,
            channel_polarity_select: 256,
            channel_phase_select: U32(0),
            unk1: 0,
            unk2: 0,
            mic_turn_on_time_valid: U32(1),
            mic_turn_on_time_ms: U32(20),
            mic_settle_time_valid: U32(1),
            mic_settle_time_ms: U32(50),
            ..Zeroable::init_zeroed()
        })
        .chain(|raw| {
            if !self.hwdata.hf_decimator {
                self.build_decimator_config(&mut raw.decim);
            }
            Ok(())
        });
        let set_prop = AudioSetDeviceProp::<PDMConfig>::try_init(AUDIO_DEV_PDM0, 200, pdm_cfg);
        let msg = KBox::try_init(set_prop, GFP_KERNEL)?;
        let ret = self.epic_wrapped_call(msg.as_ref())?;
        if ret != 0 {
            dev_err!(self.dev, "Unable to set pdm config, return code {}", ret);
            return Err(EIO);
        } else {
            Ok(())
        }
    }
    fn set_decimator_config(&self) -> Result<()> {
        let pdm_cfg = DecimatorConfig::init_zeroed().chain(|raw| {
            self.build_decimator_config(raw);
            Ok(())
        });
        let set_prop =
            AudioSetDeviceProp::<DecimatorConfig>::try_init(AUDIO_DEV_PDM0, 210, pdm_cfg);
        let msg = KBox::try_init(set_prop, GFP_KERNEL)?;
        let ret = self.epic_wrapped_call(msg.as_ref())?;
        if ret != 0 {
            dev_err!(
                self.dev,
                "Unable to set decimator config, return code {}",
                ret
            );
            return Err(EIO);
        } else {
            Ok(())
        }
    }
    fn set_decimator_config_hf(&self) -> Result<()> {
        let pdm_cfg = init!(DecimatorConfigHf {
            latency: DECIM_LATENCY_HF,
            ratio1: DECIMATION_RATIOS_HF[0],
            ratio2: DECIMATION_RATIOS_HF[1],
            ratio3: DECIMATION_RATIOS_HF[2],
            filter_lengths: FILTER_LENGTHS_HF,
            coeff_bulk: DECIM_NUM_COEFFS_HF as u32,
            ..Zeroable::init_zeroed()
        })
        .chain(|raw| {
            raw.coeffs[..COEFFICIENTS_HF.len()].copy_from_slice(&COEFFICIENTS_HF);
            Ok(())
        });
        let set_prop =
            AudioSetDeviceProp::<DecimatorConfigHf>::try_init(AUDIO_DEV_PDM0, 212, pdm_cfg);
        let msg = KBox::try_init(set_prop, GFP_KERNEL)?;
        let ret = self.epic_wrapped_call(msg.as_ref())?;
        if ret != 0 {
            dev_err!(
                self.dev,
                "Unable to set high frequency decimator config, return code {}",
                ret
            );
            return Err(EIO);
        } else {
            Ok(())
        }
    }
    fn set_lpai_channel_cfg(&self) -> Result<()> {
        let cfg = LpaiChannelConfig {
            channels_enabled: 7,
            channels_supported: 7,
            voice_trigger_channel: 1,
            unk4: 7,
        };
        let msg = AudioSetDeviceProp::new(AUDIO_DEV_LPAI, 301, cfg);
        let ret = self.epic_wrapped_call(&msg)?;
        if ret != 0 {
            dev_err!(
                self.dev,
                "Unable to set lpai channel config, return code {}",
                ret
            );
            return Err(EIO);
        } else {
            Ok(())
        }
    }
    fn set_lpai_channel_control(&self) -> Result<()> {
        // ADT /product/audio on J616s: supportedChannels = enabledChannels = historyChannels = 7.
        let ctl = LpaiChannelControl {
            supported: 7,
            enabled: 7,
            history: 7,
        };
        let msg = AudioSetDeviceProp::new(AUDIO_DEV_LPAI, 300, ctl);
        let ret = self.epic_wrapped_call(&msg)?;
        if ret != 0 {
            dev_err!(
                self.dev,
                "Unable to set lpai channel masks, return code {:#x}\n",
                ret
            );
            return Err(EIO);
        }
        Ok(())
    }
    /// A device the firmware still holds from before a module reload counts as attached.
    fn audio_attach_device(&self, dev_id: u32) -> Result<()> {
        let msg = AudioAttachDevice::new(dev_id);
        let ret = self.epic_wrapped_call(&msg)?;
        if ret == AUDIO_RET_BUSY {
            dev_dbg!(self.dev, "device {:#x} still attached\n", dev_id);
            return Ok(());
        }
        if ret != 0 {
            dev_err!(
                self.dev,
                "Unable to attach device {:?}, return code {}",
                dev_id,
                ret
            );
            return Err(EIO);
        } else {
            Ok(())
        }
    }
    fn set_audio_power(&self, pstate: u32, unk1: u32) -> Result<()> {
        let set_pstate = PowerSetting::new(
            AUDIO_DEV_HPAI,
            self.pstate_cookie.fetch_add(1, Relaxed),
            pstate,
            unk1,
        );
        let msg = AudioSetDeviceProp::new(AUDIO_DEV_HPAI, 202, set_pstate);
        let ret = self.epic_wrapped_call(&msg)?;
        if ret != 0 {
            dev_err!(
                self.dev,
                "Unable to set power state {:?}, return code {}",
                pstate,
                ret
            );
            return Err(EIO);
        } else {
            Ok(())
        }
    }
    fn epic_wrapped_call<T>(&self, data: &T) -> Result<u32> {
        let msg_bytes =
            unsafe { slice::from_raw_parts(data as *const T as *const u8, mem::size_of::<T>()) };
        self.adata
            .epic_call(&self.service, EPIC_SUBTYPE_WRAPPED_CALL, msg_bytes)
    }

    /// Has the display confirm the array's indicator before the firmware may
    /// run the array. Sleeps; the array must not be in `'pwrd'`.
    fn indicator_on(&self) -> Result<()> {
        if self.indicator_held.load(Acquire) {
            return Ok(());
        }
        // SAFETY: self holds a reference on the live device; this is a sleepable PCM op.
        let ret = unsafe { apple_aop_hpai_indicator_set(self.dev.as_raw().cast(), true) };
        if ret < 0 {
            dev_warn!(
                self.dev,
                "hpai: capture refused by the display indicator: {}\n",
                ret
            );
            // The panel cannot show it: a policy refusal, not a missing device.
            return Err(if ret == ENODEV.to_errno() {
                EPERM
            } else if ret == ETIMEDOUT.to_errno() {
                EBUSY
            } else {
                Error::from_errno(ret)
            });
        }
        self.indicator_held.store(ret == 0, Release);
        Ok(())
    }

    /// Releases the array's indicator. Only call once the firmware confirmed
    /// the array left `'pwrd'`; a failed release keeps it held.
    fn indicator_off(&self) {
        if !self.indicator_held.load(Acquire) {
            return;
        }
        // SAFETY: as in indicator_on.
        let ret = unsafe { apple_aop_hpai_indicator_set(self.dev.as_raw().cast(), false) };
        if ret < 0 {
            dev_err!(self.dev, "hpai: indicator release failed: {}\n", ret);
            return;
        }
        self.indicator_held.store(false, Release);
    }
    fn request_dma_channel(&self) -> Result<*mut bindings::dma_chan> {
        let res = unsafe {
            from_err_ptr(bindings::dma_request_chan(
                self.dev.as_raw(),
                c_str!("dma").as_ptr() as _,
            ))
        };
        if res.is_err() {
            dev_err!(self.dev, "Unable to get dma channel");
        }
        res
    }
}

struct SndSocAopDriver {
    card: *mut bindings::snd_card,
    /// The card's "Internal Mic" jack, unplugged while a lid is closed.
    mic: Arc<aop_lid::MicLid>,
    /// The J616s speaker and jack ASoC components (T6040, where the node has a "spkr" DMA channel)
    spkr: Option<aop_spkr::SpeakerComponent>,
    /// The low-power microphone, PCM 1 of the card, where the firmware streams it inline.
    lpai: Option<Arc<aop_lpai::LpaiCapture>>,
    /// The array's data and PCM 0, for system sleep; none on a Mac without mics.
    data: Option<Arc<SndSocAopData>>,
    pcm: *mut bindings::snd_pcm,
    /// Captures were open when the last system sleep began.
    slept_open: Atomic<u32>,
}

fn copy_str(target: &mut [u8], source: &[u8]) {
    target.fill(0);
    let len = source
        .len()
        .saturating_sub(1)
        .min(target.len().saturating_sub(1));
    target[..len].copy_from_slice(&source[..len]);
}

unsafe fn dmaengine_slave_config(
    chan: *mut bindings::dma_chan,
    config: *mut bindings::dma_slave_config,
) -> i32 {
    unsafe {
        match (*(*chan).device).device_config {
            Some(dc) => dc(chan, config),
            None => ENOSYS.to_errno(),
        }
    }
}

/// ALSA skips the STOP trigger when preparing or dropping a suspended
/// stream. ADMAC keeps the paused transfer current for RESUME, so a new
/// START would queue behind it forever. Retire it in sleepable context
/// before a fresh prepare or a change of buffer. A real RESUME skips these
/// callbacks and continues the same transfer.
unsafe extern "C" fn aop_pcm_discard_pause(substream: *mut bindings::snd_pcm_substream) -> i32 {
    // SAFETY: the PCM owns its private data and DMA channel from open to close.
    let data = unsafe { Arc::<SndSocAopData>::borrow((*substream).private_data.cast()) };
    if !data.dma_paused.load(Acquire) {
        return 0;
    }
    // SAFETY: ALSA serializes these callbacks against starting the substream.
    let ret = unsafe {
        bindings::snd_dmaengine_pcm_trigger(substream, bindings::SNDRV_PCM_TRIGGER_STOP as i32)
    };
    if ret < 0 {
        return ret;
    }
    // SAFETY: the asynchronous stop above must complete before reusing the channel.
    let ret = unsafe { bindings::snd_dmaengine_pcm_sync_stop(substream) };
    if ret == 0 {
        data.dma_paused.store(false, Release);
    }
    ret
}

unsafe extern "C" fn aop_hw_params(
    substream: *mut bindings::snd_pcm_substream,
    params: *mut bindings::snd_pcm_hw_params,
) -> i32 {
    // A drop can be followed directly by hw_params without hw_free.
    let ret = unsafe { aop_pcm_discard_pause(substream) };
    if ret < 0 {
        return ret;
    }
    let chan = unsafe { bindings::snd_dmaengine_pcm_get_chan(substream) };
    let mut slave_config = bindings::dma_slave_config::default();
    let ret =
        unsafe { bindings::snd_hwparams_to_dma_slave_config(substream, params, &mut slave_config) };
    if ret < 0 {
        return ret;
    }
    slave_config.src_port_window_size = 4;
    unsafe { dmaengine_slave_config(chan, &mut slave_config) }
}

unsafe extern "C" fn aop_pcm_open(substream: *mut bindings::snd_pcm_substream) -> i32 {
    let data = unsafe { Arc::<SndSocAopData>::borrow((*substream).private_data.cast()) };
    let _power = data.power.lock();
    // Still held: the last close could not confirm the array stopped.
    if data.indicator_held.load(Acquire) {
        if data.set_audio_power(POWER_STATE_OFF, 0).is_err() {
            return EBUSY.to_errno();
        }
        data.indicator_off();
        if data.indicator_held.load(Acquire) {
            return EBUSY.to_errno();
        }
    }
    data.regate.store(false, Relaxed);
    data.stop_unconfirmed.store(false, Relaxed);
    // The array's microphones are not powered before the panel shows its
    // indicator. A refusal still opens the PCM: a client that opens it while
    // the panel is off keeps the device, trigger START refuses it, and
    // prepare asks the display again.
    let admitted = match data.indicator_on() {
        Ok(()) => true,
        Err(e) if e == EPERM || e == EBUSY => false,
        Err(e) => return e.to_errno(),
    };
    data.deferred.store(!admitted, Relaxed);
    // 'pw1 ' powers the array's DMA path, not its microphones (those need
    // 'pwrd'): the host channel and its buffer must not be touched before it.
    if let Err(e) = data.set_audio_power(POWER_STATE_IDLE, 0) {
        dev_err!(data.dev, "Unable to enter 'pw1 ' state");
        data.deferred.store(false, Relaxed);
        data.indicator_off();
        return e.to_errno();
    }
    // ALSA does not call close after a failed open: unwind 'pw1 ' after any DMA release,
    // and the indicator once the firmware confirmed the array is off.
    let power = ScopeGuard::new(|| {
        data.deferred.store(false, Relaxed);
        if data.set_audio_power(POWER_STATE_OFF, 0).is_err() {
            dev_err!(data.dev, "Unable to restore 'idle' power state");
        } else {
            data.indicator_off();
        }
    });
    let mut hwparams = bindings::snd_pcm_hardware {
        info: bindings::SNDRV_PCM_INFO_MMAP
            | bindings::SNDRV_PCM_INFO_MMAP_VALID
            | bindings::SNDRV_PCM_INFO_INTERLEAVED,
        formats: bindings::BINDINGS_SNDRV_PCM_FMTBIT_FLOAT_LE,
        subformats: 0,
        rates: bindings::SNDRV_PCM_RATE_48000,
        rate_min: HQAI_RATE,
        rate_max: HQAI_RATE,
        channels_min: HQAI_CHANNELS,
        channels_max: HQAI_CHANNELS,
        periods_min: 2,
        buffer_bytes_max: usize::MAX,
        period_bytes_max: 0x4000,
        periods_max: u32::MAX,
        period_bytes_min: 256,
        fifo_size: 16,
    };
    let dma_chan = match data.request_dma_channel() {
        Ok(dc) => dc,
        Err(e) => return e.to_errno(),
    };

    // Until the PCM helper accepts ownership, every error must release this channel.
    let channel = ScopeGuard::new(|| unsafe { bindings::dma_release_channel(dma_chan) });

    if unsafe { (*substream).dma_buffer.dev.type_ == bindings::SNDRV_DMA_TYPE_UNKNOWN as _ } {
        let ret = unsafe {
            bindings::snd_pcm_set_managed_buffer(
                substream,
                bindings::SNDRV_DMA_TYPE_DEV_IRAM as i32,
                (*(*dma_chan).device).dev,
                0,
                0,
            )
        };
        if ret < 0 {
            dev_err!(data.dev, "Unable to allocate dma buffers");
            return ret;
        }
    }

    let ret = unsafe {
        let mut dai_data = bindings::snd_dmaengine_dai_dma_data::default();
        bindings::snd_dmaengine_pcm_refine_runtime_hwparams(
            substream,
            &mut dai_data,
            &mut hwparams,
            dma_chan,
        )
    };
    if ret != 0 {
        dev_err!(data.dev, "Unable to refine hwparams");
        return ret;
    }
    // The refinement adds every format whose sample width the DMA channel can move, but the
    // AOP always delivers 32-bit floats: keep only those.
    hwparams.formats &= bindings::BINDINGS_SNDRV_PCM_FMTBIT_FLOAT_LE;
    if hwparams.formats == 0 {
        dev_err!(data.dev, "The DMA channel cannot carry 32-bit samples");
        return EINVAL.to_errno();
    }
    unsafe { (*(*substream).runtime).hw = hwparams };
    let ret = unsafe { bindings::snd_dmaengine_pcm_open(substream, dma_chan) };
    if ret < 0 {
        return ret;
    }
    channel.dismiss();
    if admitted {
        if let Err(e) = data.set_audio_power(POWER_STATE_ON, 1) {
            dev_err!(data.dev, "Unable to power mic on");
            // The ALSA core will not call close after a failed open. Unwind the
            // accepted host channel even when firmware's power result is uncertain.
            unsafe { bindings::snd_dmaengine_pcm_close_release_chan(substream) };
            return e.to_errno();
        }
    }
    power.dismiss();
    data.open_streams.fetch_add(1, Relaxed);
    0
}

/// A capture the display refused at open (in `'pw1 '`) asks again here: the
/// indicator first, then `'pwrd'`. Another refusal is not an error: trigger
/// START refuses the stream.
unsafe extern "C" fn aop_pcm_prepare(substream: *mut bindings::snd_pcm_substream) -> i32 {
    let ret = unsafe { aop_pcm_discard_pause(substream) };
    if ret < 0 {
        return ret;
    }
    let data = unsafe { Arc::<SndSocAopData>::borrow((*substream).private_data.cast()) };
    let _power = data.power.lock();
    if !data.deferred.load(Acquire) {
        return 0;
    }
    match data.indicator_on() {
        Ok(()) => (),
        Err(e) if e == EPERM || e == EBUSY => return 0,
        Err(e) => return e.to_errno(),
    }
    if let Err(e) = data.set_audio_power(POWER_STATE_ON, 1) {
        dev_err!(data.dev, "Unable to power mic on");
        // The indicator stays until the firmware confirms the array is idle.
        if data.set_audio_power(POWER_STATE_IDLE, 1).is_ok() {
            data.indicator_off();
        }
        return e.to_errno();
    }
    data.deferred.store(false, Release);
    0
}

/// No sample moves for a capture the display has not admitted.
unsafe extern "C" fn aop_pcm_trigger(substream: *mut bindings::snd_pcm_substream, cmd: i32) -> i32 {
    let data = unsafe { Arc::<SndSocAopData>::borrow((*substream).private_data.cast()) };
    if data.deferred.load(Acquire) {
        // Its host channel never started: the stop after a refused START has
        // nothing to stop.
        return match cmd as u32 {
            bindings::SNDRV_PCM_TRIGGER_START
            | bindings::SNDRV_PCM_TRIGGER_RESUME
            | bindings::SNDRV_PCM_TRIGGER_PAUSE_RELEASE => EPERM.to_errno(),
            _ => 0,
        };
    }
    // SAFETY: ALSA holds the stream lock and the runtime is live for this trigger.
    let ret = unsafe { bindings::snd_dmaengine_pcm_trigger(substream, cmd) };
    if ret == 0 {
        // A stream already paused at suspend gets no SUSPEND trigger.
        let paused = match cmd as u32 {
            bindings::SNDRV_PCM_TRIGGER_PAUSE_PUSH => true,
            bindings::SNDRV_PCM_TRIGGER_SUSPEND => {
                // SAFETY: the runtime's negotiated capabilities are stable under the lock.
                unsafe { (*(*substream).runtime).info & bindings::SNDRV_PCM_INFO_PAUSE != 0 }
            }
            _ => false,
        };
        data.dma_paused.store(paused, Release);
    }
    ret
}

unsafe extern "C" fn aop_pcm_close(substream: *mut bindings::snd_pcm_substream) -> i32 {
    let data = unsafe { Arc::<SndSocAopData>::borrow((*substream).private_data.cast()) };
    // ALSA discards close's error and detaches the runtime. Its host DMA
    // callbacks must be drained before a firmware RPC can fail or time out.
    let ret = unsafe { bindings::snd_dmaengine_pcm_close_release_chan(substream) };
    data.dma_paused.store(false, Release);
    if ret != 0 {
        dev_err!(data.dev, "Unable to close channel");
        return ret;
    }
    data.open_streams.fetch_sub(1, Relaxed);
    let _power = data.power.lock();
    data.regate.store(false, Release);
    data.stop_unconfirmed.store(false, Release);
    if data.deferred.load(Acquire) {
        data.deferred.store(false, Release);
        // Never admitted: the array is only in 'pw1 ', and holds no indicator.
        // A prepare that got the indicator but could not confirm the array's
        // state closes below like an admitted capture, releasing the
        // indicator only once the firmware confirms the array is off.
        if !data.indicator_held.load(Acquire) {
            if let Err(e) = data.set_audio_power(POWER_STATE_OFF, 0) {
                dev_err!(data.dev, "Unable to enter 'idle' power state");
                return e.to_errno();
            }
            return 0;
        }
    }
    // A failed power-down keeps the indicator: the array may still run.
    if let Err(e) = data.set_audio_power(POWER_STATE_IDLE, 1) {
        dev_err!(data.dev, "Unable to power mic off");
        return e.to_errno();
    }
    if let Err(e) = data.set_audio_power(POWER_STATE_OFF, 0) {
        dev_err!(data.dev, "Unable to enter 'idle' power state");
        return e.to_errno();
    }
    data.indicator_off();
    0
}

unsafe extern "C" fn aop_pcm_free_private(pcm: *mut bindings::snd_pcm) {
    unsafe {
        Arc::<SndSocAopData>::from_foreign((*pcm).private_data.cast());
    }
}

impl SndSocAopDriver {
    const VTABLE: bindings::snd_pcm_ops = bindings::snd_pcm_ops {
        open: Some(aop_pcm_open),
        close: Some(aop_pcm_close),
        prepare: Some(aop_pcm_prepare),
        trigger: Some(aop_pcm_trigger),
        pointer: Some(bindings::snd_dmaengine_pcm_pointer),
        ioctl: None,
        hw_params: Some(aop_hw_params),
        hw_free: Some(aop_pcm_discard_pause),
        sync_stop: Some(bindings::snd_dmaengine_pcm_sync_stop),
        get_time_info: None,
        fill_silence: None,
        copy: None,
        page: None,
        mmap: None,
        ack: None,
    };
    fn new(data: Arc<SndSocAopData>, lpai: Option<Arc<aop_lpai::LpaiCapture>>) -> Result<Self> {
        // Set first, so that a failure below detaches its listener in Drop.
        let mut this = SndSocAopDriver {
            card: ptr::null_mut(),
            mic: aop_lid::MicLid::new()?,
            spkr: None,
            lpai,
            data: Some(data.clone()),
            pcm: ptr::null_mut(),
            slept_open: Atomic::new(0),
        };
        let ret = unsafe {
            bindings::snd_card_new(
                data.dev.as_raw(),
                -1,
                ptr::null(),
                kernel::module::this_module::<crate::LocalModule>().as_ptr(),
                0,
                &mut this.card,
            )
        };
        if ret < 0 {
            dev_err!(data.dev, "Unable to allocate sound card");
            return Err(Error::from_errno(ret));
        }
        let chassis = data
            .fwnode
            .property_read::<CString>(c_str!("apple,chassis-name"))
            .required_by(&data.dev)?;
        let machine_kind = data
            .fwnode
            .property_read::<CString>(c_str!("apple,machine-kind"))
            .required_by(&data.dev)?;
        // The built-in microphone card: the same names on every Mac.
        let names = mic::CardNames::new(&machine_kind, &chassis)?;
        unsafe {
            copy_str(
                &mut (*this.card).driver,
                mic::CARD_DRIVER.to_bytes_with_nul(),
            );
            copy_str(&mut (*this.card).id, names.id.to_bytes_with_nul());
            copy_str(&mut (*this.card).shortname, names.name.to_bytes_with_nul());
            copy_str(&mut (*this.card).longname, names.name.to_bytes_with_nul());
        }

        let mut pcm = ptr::null_mut();
        // The high quality array is device 0 on every Mac.
        let ret = unsafe {
            bindings::snd_pcm_new(
                this.card,
                mic::HQAI_PCM_ID.as_ptr(),
                mic::HQAI_DEVICE,
                0,
                1,
                &mut pcm,
            )
        };
        if ret < 0 {
            dev_err!(data.dev, "Unable to allocate PCM device");
            return Err(Error::from_errno(ret));
        }
        this.pcm = pcm;

        // SAFETY: the card is not registered yet and `pcm` is live.
        let ret = unsafe { apple_aop_hpai_pcm_owner(data.dev.as_raw().cast(), pcm.cast()) };
        if ret < 0 {
            dev_warn!(data.dev, "hpai: indicator ownership not advertised: {}\n", ret);
        }

        unsafe {
            bindings::snd_pcm_set_ops(
                pcm,
                bindings::SNDRV_PCM_STREAM_CAPTURE as i32,
                &Self::VTABLE,
            );
        }

        unsafe {
            (*pcm).private_data = data.clone().into_foreign() as _;
            (*pcm).private_free = Some(aop_pcm_free_private);
            (*pcm).info_flags = 0;
            copy_str(&mut (*pcm).name, mic::HQAI_PCM_NAME.to_bytes_with_nul());
        }
        // SAFETY: the card is live and not registered yet.
        unsafe { mic::add_component(this.card, mic::HQAI_DEVICE, HQAI_CHANNELS, HQAI_RATE)? };

        // The low-power microphone is device 1 on every Mac.
        if let Some(lpai) = &this.lpai {
            lpai.new_pcm(this.card, mic::LPMIC_DEVICE)?;
        }

        // The array's jack: unplugged while a lid is closed.
        this.mic.attach(&data.dev, this.card)?;

        let ret = unsafe { bindings::snd_card_register(this.card) };
        if ret < 0 {
            dev_err!(data.dev, "Unable to register sound card");
            return Err(Error::from_errno(ret));
        }
        Ok(this)
    }
}

impl SndSocAopDriver {
    /// Quiesces open PDM array streams before AOP stops its AFK endpoints during
    /// suspend-to-idle: stop the array's streams the ALSA way, so userspace sees
    /// them suspended and prepares them again afterwards, and take an open array
    /// from `'pwrd'` to `'pw1 '` as a close does.
    fn sleep_stop(&self) {
        let Some(data) = &self.data else { return };
        if self.pcm.is_null() {
            return;
        }
        // SAFETY: PCM 0 lives as long as the card, and the driver core keeps unbind away from
        // a system sleep.
        let ret = unsafe { bindings::snd_pcm_suspend_all(self.pcm) };
        if ret < 0 {
            dev_err!(data.dev, "unable to suspend the array PCM: {}\n", ret);
        }
        // A capture the display has not admitted has no firmware power state.
        let open = if data.deferred.load(Acquire) {
            0
        } else {
            data.open_streams.load(Relaxed)
        };
        self.slept_open.store(open, Relaxed);
        if open != 0 {
            let idle = data.set_audio_power(POWER_STATE_IDLE, 1);
            if idle.is_err() {
                dev_warn!(data.dev, "array not taken to 'pw1 ' before the sleep\n");
            }
            if data.indicator_held.load(Acquire) {
                // The panel may come back after the array: resume_work runs
                // the array again once the indicator is confirmed, and first
                // confirms the stop that failed here.
                data.stop_unconfirmed.store(idle.is_err(), Release);
                data.regate.store(true, Release);
            }
        }
    }

    /// After the wake: an array still open gets its `'pwrd'` state back before
    /// userspace starts it again, as at open.
    fn sleep_restore(&self) {
        let Some(data) = &self.data else { return };
        if self.slept_open.xchg(0, Relaxed) == 0 || data.open_streams.load(Relaxed) == 0 {
            return;
        }
        if data.regate.load(Acquire) {
            // The work holds its own reference; a queued one is left alone.
            let _ = workqueue::system_freezable().enqueue::<_, 0>(data.clone());
            return;
        }
        match data.set_audio_power(POWER_STATE_ON, 1) {
            Ok(()) => dev_dbg!(
                data.dev,
                "array microphones powered again after the sleep\n"
            ),
            Err(e) => dev_err!(
                data.dev,
                "array microphones not back after the sleep: {:?}\n",
                e
            ),
        }
    }
}

impl Drop for SndSocAopDriver {
    fn drop(&mut self) {
        if let Some(data) = &self.data {
            // A sleep's pending restart must not reach a firmware being torn down.
            data.regate.store(false, Release);
            // SAFETY: data owns the work item, which holds a reference while queued.
            unsafe { bindings::flush_work(Work::raw_get(&data.resume_work)) };
        }
        // The speaker component (and any card bound to its DAIs) goes before the microphone card.
        self.spkr.take();
        // No sample report reaches the low-power PCM once the card goes.
        if let Some(lpai) = &self.lpai {
            lpai.detach();
        }
        // The last jack report finishes before the card, and the jack with it, goes away.
        self.mic.detach();
        if self.card != ptr::null_mut() {
            unsafe {
                bindings::snd_card_free(self.card);
            }
        }
    }
}

unsafe impl Send for SndSocAopDriver {}
unsafe impl Sync for SndSocAopDriver {}

const HW_CFG_T8013: SndSocAopHwConfig = SndSocAopHwConfig {
    bytes_per_sample: 2,
    hf_decimator: false,
    t6040_flow: false,
};

const HW_CFG_T6030: SndSocAopHwConfig = SndSocAopHwConfig {
    bytes_per_sample: 3,
    hf_decimator: true,
    t6040_flow: false,
};

const HW_CFG_T6040: SndSocAopHwConfig = SndSocAopHwConfig {
    bytes_per_sample: 3,
    hf_decimator: true,
    t6040_flow: true,
};

/// What a compatible selects.
enum AopVariant {
    /// The PDM microphones behind the `audio` node, with this setup.
    Pdm(SndSocAopHwConfig),
    /// The T8140 AOP audio services.
    T8140,
}

static VARIANT_T8013: AopVariant = AopVariant::Pdm(HW_CFG_T8013);
static VARIANT_T6030: AopVariant = AopVariant::Pdm(HW_CFG_T6030);
static VARIANT_T6040: AopVariant = AopVariant::Pdm(HW_CFG_T6040);
static VARIANT_T8140: AopVariant = AopVariant::T8140;

kernel::of_device_table!(
    OF_TABLE,
    <AopAudio as platform::Driver>::IdInfo,
    [
        (of::DeviceId::new(c_str!("apple,aop-audio")), &VARIANT_T8013),
        (
            of::DeviceId::new(c_str!("apple,t6030-aop-audio")),
            &VARIANT_T6030
        ),
        (
            of::DeviceId::new(c_str!("apple,t6041-aop-audio")),
            &VARIANT_T6040
        ),
        (
            of::DeviceId::new(c_str!("apple,t8140-aop-audio")),
            &VARIANT_T8140
        ),
    ]
);

fn should_audio_sleep_stop(via_fw: bool, no_platform: bool, is_t8140: bool) -> bool {
    if via_fw {
        return is_t8140;
    }
    no_platform
}

/// A system sleep with a firmware behind it, or suspend-to-idle where AOP stops its endpoints.
/// The firmware keeps running, so what it runs for the streams has to stop first.
///
/// # Safety
///
/// Called by the PM core with a live device of this driver.
unsafe extern "C" fn aop_audio_suspend(dev: *mut bindings::device) -> i32 {
    // SAFETY: these helpers only read PM flags.
    let via_fw = unsafe { bindings::pm_suspend_via_firmware() };
    // SAFETY: these helpers only read PM flags.
    let no_platform = unsafe { bindings::pm_suspend_no_platform() };
    if !via_fw && !no_platform {
        return 0;
    }
    // SAFETY: the PM core passes a live device, and keeps unbind away for this call.
    let dev = unsafe { device::Device::<device::Normal>::from_raw(dev) };
    let driver = dev.get_drvdata::<AopAudio>();
    if driver.is_null() {
        return 0;
    }
    // SAFETY: this driver stored it at probe, and it stays until unbind.
    match unsafe { &*driver } {
        AopAudio::T8140(driver) if should_audio_sleep_stop(via_fw, no_platform, true) => {
            driver.sleep_stop();
        }
        AopAudio::Pdm { driver } if should_audio_sleep_stop(via_fw, no_platform, false) => {
            driver.sleep_stop();
        }
        AopAudio::T8140(_) | AopAudio::Pdm { .. } => {}
    }
    0
}

/// The wake after a sleep that quiesced an open PDM array: restore `'pwrd'`.
///
/// # Safety
///
/// Called by the PM core with a live device of this driver.
unsafe extern "C" fn aop_audio_resume(dev: *mut bindings::device) -> i32 {
    // SAFETY: the PM core passes a live device, and keeps unbind away for this call.
    let dev = unsafe { device::Device::<device::Normal>::from_raw(dev) };
    let driver = dev.get_drvdata::<AopAudio>();
    if driver.is_null() {
        return 0;
    }
    // SAFETY: this driver stored it at probe, and it stays until unbind.
    if let AopAudio::Pdm { driver } = unsafe { &*driver } {
        driver.sleep_restore();
    }
    0
}

static AOP_AUDIO_PM_OPS: bindings::dev_pm_ops = bindings::dev_pm_ops {
    suspend: Some(aop_audio_suspend),
    resume: Some(aop_audio_resume),
    // SAFETY: all-zero is a valid `dev_pm_ops`: no callbacks.
    ..unsafe { core::mem::zeroed() }
};

/// The bound driver, as the variant set it up.
enum AopAudio {
    /// Held for its `Drop`, which frees the card.
    Pdm {
        driver: SndSocAopDriver,
    },
    T8140(aop_t8140::SndSocT8140AopDriver),
}

impl platform::Driver for AopAudio {
    type IdInfo = &'static AopVariant;
    type Data<'bound> = AopAudio;

    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);

    fn pm_ops() -> Option<&'static bindings::dev_pm_ops> {
        Some(&AOP_AUDIO_PM_OPS)
    }

    fn probe<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        let variant: &'static AopVariant = *info.ok_or(ENODEV)?;
        Ok(match variant {
            AopVariant::Pdm(hw) => AopAudio::Pdm {
                driver: SndSocAopDriver::probe(pdev, hw)?,
            },
            AopVariant::T8140 => AopAudio::T8140(aop_t8140::SndSocT8140AopDriver::probe(pdev)?),
        })
    }

    fn unbind(_dev: &platform::Device<Core<'_>>, this: Pin<&Self>) {
        if let AopAudio::T8140(driver) = &*this {
            driver.unbind();
        }
    }
}

impl SndSocAopDriver {
    /// Registers only the speaker and jack streams the node lists, for a
    /// machine whose microphones are absent or could not be set up; `err`
    /// when it lists none either.
    fn without_microphones(data: Arc<SndSocAopData>, streams: bool, err: Error) -> Result<Self> {
        if !streams {
            return Err(err);
        }
        let mut this = SndSocAopDriver {
            card: ptr::null_mut(),
            mic: aop_lid::MicLid::new()?,
            spkr: None,
            lpai: None,
            data: None,
            pcm: ptr::null_mut(),
            slept_open: Atomic::new(0),
        };
        this.spkr = Some(aop_spkr::SpeakerComponent::register(data)?);
        Ok(this)
    }

    fn probe(pdev: &platform::Device<Core<'_>>, info: &'static SndSocAopHwConfig) -> Result<Self> {
        let dev = ARef::<device::Device>::from(pdev.as_ref());
        let parent = pdev.as_ref().parent().ok_or(ENODEV)?;
        // SAFETY: this is a service device the AOP core registered, being
        // probed here; the lookup defers the probe until the core has
        // published its driver data.
        let adata = unsafe { <dyn AOP>::from_child(pdev.as_ref()) }?;
        // SAFETY: the AOP core sets this child's platform data to the EPIC
        // service it created the child for; it lives as long as the child.
        let service = unsafe { (*dev.as_raw()).platform_data as *const EPICService };
        if service.is_null() {
            return Err(ENODEV);
        }
        // SAFETY: the pointer was checked above and stays valid with the child.
        let svc = unsafe { *service };
        let parent_fwnode = parent.fwnode().ok_or(ENOENT)?;
        let fwnode = parent_fwnode
            .get_child_by_name(c_str!("audio"))
            .ok_or(EIO)?;
        let audio = module_parameters::mic_check_123.value() != 0;
        if !audio && parent_fwnode.property_present(c_str!("apple,no-beamforming")) {
            return Err(ENODEV);
        }
        let data = SndSocAopData::new(dev, adata, svc, fwnode, info)?;
        let listed = |name: &CStr| {
            data.fwnode
                .property_match_string(c_str!("dma-names"), name)
                .is_ok()
        };
        let streams = listed(c_str!("spkr")) || (listed(c_str!("cout")) && listed(c_str!("cin")));
        // A Mac without microphones (Mac mini, Mac Studio) lists no "dma"
        // channel: its firmware has no PDM devices, so attach only the
        // speaker and jack streams.
        if info.t6040_flow && !listed(c_str!("dma")) {
            return Self::without_microphones(data, streams, ENODEV);
        }
        for dev in [AUDIO_DEV_PDM0, AUDIO_DEV_HPAI, AUDIO_DEV_LPAI] {
            data.audio_attach_device(dev)?;
        }
        if info.hf_decimator {
            data.audio_attach_device(from_fourcc(b"lilb"))?;
        }
        if info.t6040_flow {
            // Property 301 is the read-only stream description on this firmware (writing it
            // returns 0xE00002CF, kIOReturnNotWritable); the channel masks are property 300.
            // The masks are the low-power microphone's: without them the card offers the
            // array alone. Without the PDM and decimator setup the array would capture
            // from whatever the firmware held, so no microphone is offered; the speaker
            // and jack streams do not depend on it and are still registered.
            let lpai_masks = data
                .set_lpai_channel_control()
                .inspect_err(|e| {
                    dev_err!(
                        data.dev,
                        "lpai channel masks not set ({:?}): no low-power microphone\n",
                        e
                    );
                })
                .is_ok();
            if let Err(e) = data
                .set_pdm_config()
                .and_then(|()| data.set_decimator_config_hf())
            {
                dev_err!(
                    data.dev,
                    "microphone setup failed ({:?}): no microphones\n",
                    e
                );
                return Self::without_microphones(data, streams, e);
            }
            // The low-power microphone's ring goes through the audio node's
            // own DART stream; a node without one has the array only.
            let lpai = if !lpai_masks {
                None
            } else if data.fwnode.property_present(c_str!("iommus")) {
                // SAFETY: no DMA is in flight on this device yet.
                unsafe { pdev.dma_set_mask_and_coherent(DmaMask::new::<42>())? };
                aop_lpai::LpaiCapture::new_ring(
                    pdev.as_ref(),
                    &data.dev,
                    &data.adata,
                    data.service,
                    true,
                )
                .unwrap_or_else(|e| {
                    dev_warn!(data.dev, "no low-power microphone PCM: {:?}\n", e);
                    None
                })
            } else {
                None
            };
            let mut this = Self::new(data.clone(), lpai)?;
            // The speaker and jack streams, where the node has their DMA
            // channels: a machine may have the jack before its speakers.
            if streams {
                this.spkr = Some(aop_spkr::SpeakerComponent::register(data)?);
            }
            return Ok(this);
        }
        data.set_lpai_channel_cfg()?;
        data.set_pdm_config()?;
        if info.hf_decimator {
            data.set_decimator_config_hf()?;
        } else {
            data.set_decimator_config()?;
        }
        // The low-power microphone is optional: without it the card keeps the array alone.
        let lpai = aop_lpai::LpaiCapture::new_inline(&data.dev, &data.adata, data.service)
            .unwrap_or_else(|e| {
                dev_warn!(data.dev, "no low-power microphone PCM: {:?}\n", e);
                None
            });
        Ok(Self::new(data, lpai)?)
    }
}

module_platform_driver! {
    type: AopAudio,
    name: "snd_soc_apple_aop",
    description: "Apple AOP audio: microphones, and on T8140 the headphone jack and speakers",
    license: "Dual MIT/GPL",
    alias: ["platform:snd_soc_apple_aop"],
    params: {
        mic_check_123: u8 {
            default: 0,
            description: "Enable mics without user space handling",
        },
    },
}

#[kunit_tests(snd_soc_apple_aop_s2idle)]
mod s2idle_tests {
    use super::*;

    #[test]
    fn test_should_audio_sleep_stop() {
        // Firmware-driven deep sleep preserves existing T8140/PDM gating.
        assert!(should_audio_sleep_stop(true, false, true));
        assert!(!should_audio_sleep_stop(true, false, false));

        // s2idle stops open streams on both T8140 and PDM variants before AOP endpoints stop.
        assert!(should_audio_sleep_stop(false, true, true));
        assert!(should_audio_sleep_stop(false, true, false));

        // Non-firmware, non-s2idle states do not stop streams.
        assert!(!should_audio_sleep_stop(false, false, true));
        assert!(!should_audio_sleep_stop(false, false, false));
    }
}
