// SPDX-License-Identifier: GPL-2.0-only OR MIT
//! The end of the bring-up: publishing `PHASE_READY` with the attach-only
//! endpoints (`sse`, `hibe`, `skdl`, `srep`) reported.
//!
//! `on_discovery()` refreshes an attach-only endpoint's report only once it
//! sees `PHASE_READY` under the endpoint table lock, and the bring-up reports
//! them before it stores `PHASE_READY` under that lock. An advertisement that
//! lands between the two would stay "absent" for the rest of the boot, so
//! [`publish`] reports them again after the store: an advertisement before
//! the store is in the table by then, one after it takes the late refresh.

use crate::{hdcp, hibe, skdl, srep, sse};

/// What the end of the bring-up needs from the driver.
pub(crate) trait Bringup {
    /// Reports the attach-only endpoints from what discovery recorded. Sends
    /// nothing to the SEP.
    fn attach_idle_endpoints(&self);
    /// Stores `PHASE_READY` under the endpoint table lock, ends the key-store
    /// and bring-up diagnostics there and wakes waiters.
    fn finish_bringup(&self, keystore_open: bool, keystore_only: bool);
}

/// Publishes `PHASE_READY`. `before_ready` runs after the first report and
/// before the store. `keystore_open` and `keystore_only` go to
/// [`Bringup::finish_bringup`].
pub(crate) fn publish<T: Bringup>(
    t: &T,
    keystore_open: bool,
    keystore_only: bool,
    before_ready: impl FnOnce(),
) {
    // Finalized first, so readers observing `PHASE_READY` never see "pending".
    t.attach_idle_endpoints();
    before_ready();
    t.finish_bringup(keystore_open, keystore_only);
    // Anything discovered since the report above is in the table now.
    t.attach_idle_endpoints();
}

/// The attach-only endpoint a discovery of `ep` refreshes by itself, given
/// whether it saw `PHASE_READY` under the endpoint table lock. Before that,
/// [`publish`] covers it.
pub(crate) fn late_refresh(ready: bool, ep: u8) -> Option<u8> {
    match ep {
        hdcp::EP_HDCP | sse::EP_SSE | hibe::EP_HIBE | skdl::EP_SKDL | srep::EP_SREP if ready => {
            Some(ep)
        }
        _ => None,
    }
}

#[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
#[kernel::macros::kunit_tests(apple_sep_ready)]
mod tests {
    use super::*;
    use crate::diag::Offer;
    use core::cell::{Cell, RefCell};

    const ATTACH_ONLY: [u8; 5] = [
        hdcp::EP_HDCP,
        sse::EP_SSE,
        hibe::EP_HIBE,
        skdl::EP_SKDL,
        srep::EP_SREP,
    ];

    /// The driver state the end of the bring-up touches: the endpoint table,
    /// the phase and the attach-only reports. A discovery can be
    /// delivered at any point of [`publish`] through `hook`, as the mailbox
    /// IRQ could.
    struct Fixture {
        table: RefCell<[Option<u8>; 8]>,
        ready: Cell<bool>,
        reports: RefCell<[Offer; 5]>,
        report_calls: Cell<u32>,
        last_report_saw_ready: Cell<bool>,
        hook: Cell<Option<u8>>,
        finished: Cell<Option<(bool, bool)>>,
    }

    impl Fixture {
        fn new() -> Self {
            Fixture {
                table: RefCell::new([None; 8]),
                ready: Cell::new(false),
                reports: RefCell::new([Offer::Absent; 5]),
                report_calls: Cell::new(0),
                last_report_saw_ready: Cell::new(false),
                hook: Cell::new(None),
                finished: Cell::new(None),
            }
        }

        fn present(&self, ep: u8) -> bool {
            self.table.borrow().iter().any(|e| *e == Some(ep))
        }

        fn report(&self, ep: u8) -> Offer {
            let i = ATTACH_ONLY.iter().position(|e| *e == ep).unwrap();
            self.reports.borrow()[i]
        }

        /// `on_discovery()`: record under the table lock, read the phase
        /// there, then refresh outside it.
        fn discover(&self, ep: u8) {
            let late = {
                let mut table = self.table.borrow_mut();
                if !table.iter().any(|e| *e == Some(ep)) {
                    let free = table.iter().position(|e| e.is_none()).unwrap();
                    table[free] = Some(ep);
                }
                late_refresh(self.ready.get(), ep)
            };
            if let Some(ep) = late {
                self.report_one(ep);
            }
        }

        /// `sse_attach()` and friends with a named, known-layout endpoint.
        fn report_one(&self, ep: u8) {
            let i = ATTACH_ONLY.iter().position(|e| *e == ep).unwrap();
            self.reports.borrow_mut()[i] = Offer::of(self.present(ep), true, true);
        }
    }

    impl Bringup for Fixture {
        fn attach_idle_endpoints(&self) {
            self.report_calls.set(self.report_calls.get() + 1);
            self.last_report_saw_ready.set(self.ready.get());
            for ep in ATTACH_ONLY {
                self.report_one(ep);
            }
            // The discovery the test delivers right after the pre-READY report.
            if let Some(ep) = self.hook.take() {
                self.discover(ep);
            }
        }

        fn finish_bringup(&self, keystore_open: bool, keystore_only: bool) {
            self.finished.set(Some((keystore_open, keystore_only)));
            self.ready.set(true);
        }
    }

    #[test]
    fn a_discovery_between_the_report_and_ready_is_not_left_absent() {
        for ep in ATTACH_ONLY {
            let fx = Fixture::new();
            fx.hook.set(Some(ep));
            publish(&fx, true, false, || {});
            assert!(fx.present(ep));
            assert_eq!(fx.report(ep), Offer::Idle);
            assert!(fx.last_report_saw_ready.get());
            // Two reports and the store: `Bringup` gives `publish` no way
            // to send anything to the SEP.
            assert_eq!(fx.report_calls.get(), 2);
        }
    }

    #[test]
    fn a_discovery_in_before_ready_is_reported() {
        let fx = Fixture::new();
        publish(&fx, true, false, || fx.discover(hibe::EP_HIBE));
        assert_eq!(fx.report(hibe::EP_HIBE), Offer::Idle);
        assert_eq!(fx.report(sse::EP_SSE), Offer::Absent);
    }

    #[test]
    fn a_discovery_after_ready_takes_the_late_refresh() {
        let fx = Fixture::new();
        publish(&fx, true, false, || {});
        assert_eq!(fx.report(skdl::EP_SKDL), Offer::Absent);
        fx.discover(skdl::EP_SKDL);
        assert_eq!(fx.report(skdl::EP_SKDL), Offer::Idle);
        assert_eq!(fx.report_calls.get(), 2);
    }

    #[test]
    fn only_attach_only_endpoints_refresh_and_only_once_ready() {
        for ep in ATTACH_ONLY {
            assert_eq!(late_refresh(false, ep), None);
            assert_eq!(late_refresh(true, ep), Some(ep));
        }
        assert_eq!(late_refresh(true, crate::stac::EP_STAC), None);
        assert_eq!(late_refresh(true, crate::proto::EP_SKS), None);
    }

    #[test]
    fn the_key_store_outcome_reaches_finish_bringup() {
        for outcome in [(true, false), (false, false), (true, true), (false, true)] {
            let fx = Fixture::new();
            publish(&fx, outcome.0, outcome.1, || {});
            assert_eq!(fx.finished.get(), Some(outcome));
        }
    }
}
