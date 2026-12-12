// SPDX-License-Identifier: GPL-2.0-only OR MIT
// Copyright 2026 Ryan Murray

//! The enclave's secure-repair endpoint (`srep`).
//!
//! The SEP on the M5 Pro (T6050) advertises a thirteenth endpoint, `srep`,
//! that the earlier SEPs do not. On our own recording of macOS 27.2 booting
//! on that Mac, macOS registers the endpoint's out-of-line buffers and sends
//! one empty request word at boot, which the enclave answers with an empty
//! word. Nothing else crossed the endpoint during boot, idle or hibernation
//! entry.
//!
//! What that boot word starts in the enclave is not known, and no Linux
//! service needs the endpoint, so the driver does what it does for `sse`, `hibe` and `skdl`:
//! it checks that the enclave offers the endpoint with the layout it knows
//! (two pages each way) and reports it in `diag/srep`. No request is sent
//! and no buffer is registered; the SEP runs its other services without it
//! (our M5 Pro boots on the fleet kernel, which never touched the endpoint,
//! show 0 unhandled messages and every other endpoint ready). A message on
//! the endpoint is counted as unhandled.

use super::*;
use crate::proto::*;
use kernel::prelude::*;
use kernel::soc::apple::mailbox::Message;

pub(crate) const EP_SREP: u8 = 0x1b;

/// The name in the endpoint's discovery descriptor (upper half of `msg0`).
pub(crate) const SREP_NAME: u32 = u32::from_be_bytes(*b"srep");

/// The buffer layout the endpoint advertises in its discovery configuration
/// word on the M5 Pro: two 16 KiB enclave pages each way.
pub(crate) const SREP_LAYOUT: u32 = 0x0202_0202;

impl SepData {
    /// Records the discovery messages of the endpoint.
    pub(crate) fn srep_discovered(&self, f: &Fields) {
        if f.param != EP_SREP {
            return;
        }
        match f.ty {
            DISCOVER_TYPE_DESCRIPTOR => self.srep_named.store(f.data_lo == SREP_NAME, Relaxed),
            DISCOVER_TYPE_CONFIG => self.srep_layout.store(f.data_lo, Relaxed),
            _ => {}
        }
    }

    /// Reports the endpoint once the bring-up has ended. Sends nothing.
    pub(crate) fn srep_attach(&self) {
        let layout = self.srep_layout.load(Relaxed);
        let offer = diag::Offer::of(
            self.endpoint_present(EP_SREP),
            self.srep_named.load(Relaxed),
            layout == SREP_LAYOUT,
        );
        if offer == diag::Offer::Unknown {
            dev_dbg!(
                self.dev,
                "srep: the endpoint advertises layout {:#010x}; left alone\n",
                layout
            );
        }
        diag::srep(offer);
    }

    /// Nothing is asked of the service, so nothing it says is expected.
    pub(crate) fn on_srep(&self, msg: Message) {
        if diag::unhandled() <= UNHANDLED_LOG_LIMIT {
            dev_info_ratelimited!(
                self.dev,
                "srep: unexpected message (msg0 {:#018x})\n",
                msg.msg0
            );
        }
    }
}

#[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
#[::kernel::macros::kunit_tests(apple_sep_srep)]
mod tests {
    use super::*;

    // The endpoint's discovery messages on the M5 Pro (our own recording).
    const DISCOVER_NAME: u64 = 0x7372_6570_1b00_00fd;
    const DISCOVER_LAYOUT: u64 = 0x0202_0202_1b01_00fd;

    #[test]
    fn the_discovery_words_name_the_endpoint_and_its_layout() {
        let name = decode(&Message {
            msg0: DISCOVER_NAME,
            msg1: 0,
        });
        assert_eq!(name.ep, EP_DISCOVER);
        assert_eq!(name.param, EP_SREP);
        assert_eq!(name.ty, DISCOVER_TYPE_DESCRIPTOR);
        assert_eq!(name.data_lo, SREP_NAME);

        let f = decode(&Message {
            msg0: DISCOVER_LAYOUT,
            msg1: 0,
        });
        assert_eq!(f.param, EP_SREP);
        assert_eq!(f.ty, DISCOVER_TYPE_CONFIG);
        assert_eq!(
            diag::Offer::of(true, true, f.data_lo == SREP_LAYOUT),
            diag::Offer::Idle
        );
    }

    #[test]
    fn a_one_page_layout_is_not_the_known_one() {
        // The layout every other attach-only endpoint uses must not pass.
        assert_ne!(SREP_LAYOUT, crate::hibe::HIBE_LAYOUT);
        assert_eq!(
            diag::Offer::of(true, true, crate::hibe::HIBE_LAYOUT == SREP_LAYOUT),
            diag::Offer::Unknown
        );
        assert_eq!(diag::Offer::of(false, false, false), diag::Offer::Absent);
    }
}
