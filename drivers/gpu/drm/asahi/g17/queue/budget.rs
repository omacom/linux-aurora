// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! How much a userspace queue's pending commands may keep allocated.
//!
//! drm_sched credits bound only the commands on the firmware rings. Behind them a queue could keep
//! any number of commands waiting on a stalled job or a foreign fence, and each keeps its packet,
//! its fence vectors and its publication links, several of which grow with the number of other
//! pending commands it covers. So each queue has a budget of units: [`COMMAND_UNITS`] for a
//! command's own state and one for each fence reference or publication link it holds. A
//! submission waits, interruptibly, while the queue has used the whole budget, and the units come
//! back as that memory is freed ([`Charge`]).

use kernel::{prelude::*, sync::Arc};
use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use crate::g17::status::VmStatus;

/// The commands a queue may keep pending when they hold no references, a policy constant: about
/// 2.3 times the deepest queue measured (Cyberpunk 2077, 874 commands pending on one queue on an
/// M4 Pro; a Hearthstone session, 339). That is 32 times the queue's hardware credits there (32
/// render and 32 compute); amdgpu's default software queue is 16 times its hardware depth.
pub(crate) const COMMANDS: usize = 2048;

/// One command's own state: its packet with the validated command, its completion and frontier
/// entries, about 2.5 KB, or 80 publication links (32 bytes, the largest reference), rounded up.
pub(crate) const COMMAND_UNITS: usize = 128;

/// The whole budget of one queue: about 8 MB of what its pending commands hold however it is made
/// up (as links), and one submission (sized by its own arguments) past it.
pub(crate) const UNITS: usize = COMMANDS * COMMAND_UNITS;

#[pin_data]
pub(crate) struct Budget {
    used: AtomicUsize,
    limit: usize,
    status: Arc<VmStatus>,
    closed: AtomicBool,
}

impl Budget {
    pub(crate) fn for_vm(status: &Arc<VmStatus>, limit: usize) -> Result<Arc<Self>> {
        Arc::new(Self {
            used: AtomicUsize::new(0),
            limit,
            status: status.clone(),
            closed: AtomicBool::new(false),
        }, GFP_KERNEL).map_err(Into::into)
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn new() -> Result<Arc<Self>> {
        Self::with_limit(UNITS)
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn with_limit(limit: usize) -> Result<Arc<Self>> {
        Self::for_vm(&Arc::pin_init(VmStatus::new(), GFP_KERNEL)?, limit)
    }

    pub(crate) fn close(&self) {
        self.closed.store(true, Ordering::Release);
        self.status.wake_budget_waiters();
    }


    /// The queue has used its whole budget: a submission waits ([`Self::wait_for_room`]) before
    /// it is taken.
    pub(crate) fn full(&self) -> bool {
        self.used.load(Ordering::Acquire) >= self.limit
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn used(&self) -> usize {
        self.used.load(Ordering::Acquire)
    }

    /// Takes `units` until the returned charge drops. Never refused: a submission is admitted
    /// whole once the queue is below its budget, so it may end up to one submission past it.
    pub(crate) fn charge(self: &Arc<Self>, units: usize) -> Charge {
        self.used.fetch_add(units, Ordering::AcqRel);
        Charge { budget: self.clone(), units }
    }

    /// Sleeps, interruptibly, until the queue is below its budget. Called without the queue's
    /// lock: what frees the budget never takes it.
    pub(crate) fn wait_for_room(&self) -> Result {
        self.status.wait_for_budget(|| self.full(), || self.closed.load(Ordering::Acquire))
    }
}

impl crate::queue::Room for Budget {
    fn must_wait(&self) -> bool {
        self.full() || self.closed.load(Ordering::Acquire) || self.status.client_closed()
    }

    fn close(&self) {
        Budget::close(self);
    }

    fn wait(&self) -> Result {
        self.wait_for_room()
    }
}

/// Units of a [`Budget`] held by whatever owns the charged memory.
pub(crate) struct Charge {
    budget: Arc<Budget>,
    units: usize,
}

impl Drop for Charge {
    fn drop(&mut self) {
        let budget = &self.budget;
        let before = budget.used.fetch_sub(self.units, Ordering::AcqRel);
        // Only dropping below the budget can let a waiter in. Taking the lock orders this wake-up
        // after a waiter's check, so it cannot miss it.
        if before >= budget.limit && before - self.units < budget.limit {
            budget.status.wake_budget_waiters();
        }
    }
}

#[kernel::macros::kunit_tests(asahi_g17_queue_budget)]
mod tests {
    use super::*;

    #[test]
    fn charges_fill_the_budget_until_they_drop() {
        let budget = Budget::with_limit(10).unwrap();
        let first = budget.charge(4);
        let second = budget.charge(6);
        assert!(budget.full());
        drop(first);
        assert!(!budget.full());
        assert_eq!(budget.used(), 6);
        drop(second);
        assert_eq!(budget.used(), 0);
        // A submission is admitted whole below the budget, so a charge may pass it.
        let large = budget.charge(25);
        assert!(budget.full());
        drop(large);
        assert!(!budget.full());
    }

    #[test]
    fn teardown_refuses_a_wait_without_a_charge_return() {
        for vm in [false, true] {
            let budget = Budget::with_limit(1).unwrap();
            let _external = budget.charge(1);
            if vm { budget.status.mark_client_closed(); } else { budget.close(); }
            assert_eq!(budget.wait_for_room(), Err(ENOENT));
        }
    }

    #[test]
    fn a_waiter_wakes_once_a_charge_drops_elsewhere() {
        let budget = Budget::with_limit(1).unwrap();
        let charge = budget.charge(1);
        assert!(budget.full());
        // Dropped by another task, as the scheduler's free_job work or event work drops a
        // packet while the submitter sleeps.
        kernel::workqueue::system()
            .try_spawn(GFP_KERNEL, move || {
                kernel::time::delay::fsleep(kernel::time::Delta::from_millis(20));
                drop(charge);
            })
            .unwrap();
        assert_eq!(budget.wait_for_room(), Ok(()));
        assert!(!budget.full());
    }
}
