// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Logical queues of one VM share one UAT execution context.
//!
//! GPU caches are tagged by address and context: queues of one VM in separate contexts see
//! each other's writes only after a memory-scope write-back at the end of each command, so
//! every cross-queue hop pays for it. One context per VM lets the firmware order queues of a
//! client by kick dependencies alone and saves TTBAT slots.
//!
//! The sharers keep their own scheduler pages, QoS identities and work lists; only the
//! TTBAT slot (the context id) is common. Work keys are the context id plus the low six bits
//! of a work-state word, so the sharers draw their work-state indices from one claim map.
//! The root is released when the last sharer leaves, whether by explicit release or drop.

use crate::mmu::{ExecutionContext, Vm};
use core::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use kernel::{prelude::*, sync::Arc};

struct Entry {
    id: u64,
    vm: u64,
    execution: Arc<ExecutionContext>,
    claims: Arc<AtomicU64>,
    users: u32,
}

static NEXT_SHARE_ID: AtomicU64 = AtomicU64::new(1);

kernel::sync::global_lock! {
    // SAFETY: Module initialization initializes this lock before registering adapters.
    unsafe(uninit) static SHARES: Mutex<KVec<Entry>> = KVec::new();
}

/// # Safety
///
/// Called exactly once per module instance, before any queue is created.
pub(crate) unsafe fn init() {
    // SAFETY: The module initializer establishes the single-call ordering above.
    unsafe { SHARES.init() };
}

/// One logical queue's use of a shared execution context.
pub(crate) struct Use {
    id: u64,
    vm: u64,
    execution: Arc<ExecutionContext>,
    claims: Arc<AtomicU64>,
    done: AtomicBool,
}

impl Use {
    /// Non-zero identity shared by every logical queue in this execution context.
    pub(crate) fn id(&self) -> u64 {
        self.id
    }
    /// The work-state index claims of the sharers.
    pub(crate) fn claims(&self) -> &Arc<AtomicU64> {
        &self.claims
    }
    /// Called where an unshared context releases its root: the last sharer releases it.
    pub(crate) fn release_execution(&self) {
        if self.done.swap(true, Ordering::AcqRel) {
            return;
        }
        if let Some(last) = leave(self.vm, &self.execution) {
            last.release();
        }
    }
}

impl Drop for Use {
    fn drop(&mut self) {
        if !self.done.swap(true, Ordering::AcqRel) {
            if let Some(last) = leave(self.vm, &self.execution) {
                last.release();
            }
        }
    }
}

fn leave(vm: u64, execution: &Arc<ExecutionContext>) -> Option<Arc<ExecutionContext>> {
    let mut shares = SHARES.lock();
    let index = shares
        .iter()
        .position(|entry| entry.vm == vm && Arc::ptr_eq(&entry.execution, execution))?;
    shares[index].users -= 1;
    if shares[index].users != 0 {
        return None;
    }
    let entry = shares.swap_remove(index);
    drop(shares);
    Some(entry.execution)
}

/// Joins the live shared context of `vm`, if one exists.
pub(crate) fn join(vm: &Vm) -> Option<(Arc<ExecutionContext>, Use)> {
    let mut shares = SHARES.lock();
    let entry = shares
        .iter_mut()
        .find(|entry| entry.execution.vm().same_as(vm) && entry.execution.is_current())?;
    entry.users = entry.users.checked_add(1)?;
    Some((
        entry.execution.clone(),
        Use {
            id: entry.id,
            vm: entry.vm,
            execution: entry.execution.clone(),
            claims: entry.claims.clone(),
            done: AtomicBool::new(false),
        },
    ))
}

/// Offers a new context of `vm` for sharing.
pub(crate) fn offer(vm: &Vm, execution: &Arc<ExecutionContext>) -> Result<Use> {
    let claims = Arc::new(AtomicU64::new(0), GFP_KERNEL)?;
    let id = NEXT_SHARE_ID.fetch_add(1, Ordering::Relaxed);
    if id == 0 {
        return Err(EOVERFLOW);
    }
    let mut shares = SHARES.lock();
    shares.push(
        Entry {
            id,
            vm: vm.id(),
            execution: execution.clone(),
            claims: claims.clone(),
            users: 1,
        },
        GFP_KERNEL,
    )?;
    Ok(Use {
        id,
        vm: vm.id(),
        execution: execution.clone(),
        claims,
        done: AtomicBool::new(false),
    })
}
