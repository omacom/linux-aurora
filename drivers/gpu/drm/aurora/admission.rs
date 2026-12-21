// SPDX-License-Identifier: GPL-2.0-only

//! A18 Pro admission of commands that trace rays and of renders with mesh shading, as stock
//! admits them (g17/traversal.rs, g17/runtime/traversal.rs:60-130). Its firmware restarts the GPU
//! or fails a compute command when another client's compute or ray-traversal command arrives
//! beside one that traces rays, and loses or mixes up mesh output when two clients' renders with
//! mesh shading run on the GPU together (stock `traversal_exclusion`, g17/fw/variant.rs:181). A
//! client is a VM.
//!
//! - Commands that trace rays and renders with mesh shading run for one client at a time; the
//!   first client refused goes next.
//! - A compute command waits while another client's such command is admitted and unfinished.
//!   The first that waited keeps other clients' further ones out until it has finished, which
//!   bounds its wait.
//!
//! Other renders never wait. Only arrivals are ordered: a command already on its way to the GPU
//! is not recalled. [`Admission`] is stock's state over job handles (its `traversal` is
//! [`Admission::exclusive`] here); [`Job`] is a command from its admission until it ends.

use core::sync::atomic::{AtomicBool, Ordering};
use kernel::dma_fence::{Fence, RawDmaFence};
use kernel::prelude::*;
use kernel::sync::{new_spinlock, Arc, SpinLock};

use crate::shim;

/// Exclusive commands of one client admitted at a time; with more, it waits for one to end.
const HELD: usize = 16;

/// Admission state over job handles `H`. `done` says whether a handle's job has ended; ended
/// jobs are forgotten first.
pub(crate) struct Admission<H> {
    /// The client of the admitted exclusive commands; meaningful while one is held.
    client: u64,
    /// The admitted exclusive commands that had not ended when last looked at.
    held: [Option<H>; HELD],
    /// The first exclusive command refused for another client's: its client is next.
    next: Option<(u64, H)>,
    /// The first compute command that had to wait, and its client: it runs before another
    /// client's exclusive command is admitted again.
    turn: Option<(u64, H)>,
}

impl<H: Clone + PartialEq> Admission<H> {
    pub(crate) const fn new() -> Self {
        Self {
            client: 0,
            held: [const { None }; HELD],
            next: None,
            turn: None,
        }
    }

    /// Whether anything is admitted or waiting.
    pub(crate) fn busy(&self) -> bool {
        self.next.is_some() || self.turn.is_some() || self.held.iter().any(Option::is_some)
    }

    fn sweep(&mut self, done: &impl Fn(&H) -> bool) {
        for slot in self.held.iter_mut() {
            if slot.as_ref().is_some_and(done) {
                *slot = None;
            }
        }
        // A refused command that ended without its turn (cancelled, or failed before it ran).
        if self.next.as_ref().is_some_and(|(_, job)| done(job)) {
            self.next = None;
        }
        if self.turn.as_ref().is_some_and(|(_, job)| done(job)) {
            self.turn = None;
        }
    }

    fn running(&self) -> Option<&H> {
        self.held.iter().flatten().next()
    }

    /// An exclusive command `mine` of `client`. `None`: it is admitted and held until its job
    /// ends. `Some(job)`: wait for that job to end, then ask again.
    pub(crate) fn exclusive(
        &mut self,
        client: u64,
        mine: &H,
        done: impl Fn(&H) -> bool,
    ) -> Option<H> {
        self.sweep(&done);
        if self.held.iter().flatten().any(|job| job == mine) {
            // Asked again after another wait: already admitted.
            return None;
        }
        if let Some((owner, compute)) = &self.turn {
            if *owner != client {
                // Another client's compute command waited: it runs first.
                return Some(compute.clone());
            }
        }
        let foreign = self.running().filter(|_| self.client != client).cloned();
        if let Some((owner, command)) = &self.next {
            if *owner != client {
                // Another client is next: behind the running work, then behind its command.
                return Some(foreign.unwrap_or_else(|| command.clone()));
            }
        }
        if let Some(running) = foreign {
            if self.next.is_none() {
                self.next = Some((client, mine.clone()));
            }
            return Some(running);
        }
        match self.held.iter_mut().find(|slot| slot.is_none()) {
            Some(slot) => {
                *slot = Some(mine.clone());
                self.client = client;
                // Only this client's own refused command can be in line here.
                self.next = None;
                None
            }
            // HELD commands of this client are in flight already: behind one of them.
            None => self.running().cloned(),
        }
    }

    /// A compute command `mine` of `client`. `None`: it may go on. `Some(job)`: wait for
    /// another client's exclusive job to end, then ask again.
    pub(crate) fn compute(
        &mut self,
        client: u64,
        mine: &H,
        done: impl Fn(&H) -> bool,
    ) -> Option<H> {
        self.sweep(&done);
        let running = self.running().filter(|_| self.client != client).cloned()?;
        if self.turn.is_none() {
            self.turn = Some((client, mine.clone()));
        }
        Some(running)
    }
}

#[pin_data]
struct JobState {
    /// The command's fence once it was committed.
    #[pin]
    fence: SpinLock<Option<Fence>>,
    /// The command was never committed.
    dropped: AtomicBool,
}

/// A command from its admission until it ends: its fence signals, or it is never committed.
#[derive(Clone)]
pub(crate) struct Job(Arc<JobState>);

impl PartialEq for Job {
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }
}

impl Job {
    pub(crate) fn new() -> Result<Self> {
        Ok(Self(Arc::pin_init(
            pin_init!(JobState {
                fence <- new_spinlock!(None),
                dropped: AtomicBool::new(false),
            }),
            GFP_NOWAIT,
        )?))
    }

    pub(crate) fn ended(&self) -> bool {
        self.0.dropped.load(Ordering::Acquire)
            || self
                .0
                .fence
                .lock()
                .as_ref()
                .is_some_and(|f| shim::fence_is_signaled(f.raw()))
    }

    /// The command's fence, once it was committed: what a command this job keeps out waits for.
    pub(crate) fn fence(&self) -> Option<Fence> {
        self.0.fence.lock().clone()
    }

    /// Wait, at most `wait_ms`, until the job is committed (it then has a fence, `fence`) or
    /// ended. A job admitted but not yet committed is in its submitter's last steps before the
    /// commit: poll it.
    pub(crate) fn wait_committed(&self, wait_ms: u32) -> Result {
        let max_us = wait_ms.saturating_mul(1000);
        let mut slept_us = 0u32;
        loop {
            if self.0.dropped.load(Ordering::Acquire) || self.0.fence.lock().is_some() {
                return Ok(());
            }
            if slept_us >= max_us {
                return Err(ETIMEDOUT);
            }
            /* A killed client leaves at once, as from the fence wait (interruptible). */
            if shim::cond_resched_or_fatal() {
                return Err(EINTR);
            }
            kernel::time::delay::fsleep(kernel::time::Delta::from_micros(50));
            slept_us = slept_us.saturating_add(50);
        }
    }
}

/// An admitted command's hold on its [`Job`]: [`Self::commit`] gives the job the command's
/// fence; dropped before that, the job has ended.
pub(crate) struct Ticket(Option<Job>);

impl Ticket {
    pub(crate) fn new(job: Job) -> Self {
        Self(Some(job))
    }

    pub(crate) fn job(&self) -> Option<&Job> {
        self.0.as_ref()
    }

    pub(crate) fn commit(mut self, fence: &Fence) {
        if let Some(job) = self.0.take() {
            *job.0.fence.lock() = Some(fence.clone());
        }
    }
}

impl Drop for Ticket {
    fn drop(&mut self) {
        if let Some(job) = self.0.take() {
            job.0.dropped.store(true, Ordering::Release);
        }
    }
}
