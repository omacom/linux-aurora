// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Closed-context kill requests and the command-pin release witness.

use super::{Context, Deferred, Queue};
use core::sync::atomic::{fence, AtomicU32, Ordering};
use kernel::{prelude::*, sync::Arc};

pub(crate) const POLL_NS: u64 = 2_500_000_000;
const QUARANTINED_DELAY_NS: u64 = 250_000_000;
const CANCELLED_DELAY_NS: u64 = 2_000_000_000;

// Firmware-visible cookie namespace persists for the loaded module's lifetime.
static NEXT_COOKIE: AtomicU32 = AtomicU32::new(1);

pub(crate) fn next_cookie() -> Result<u64> {
    // Never reuse an identity while a delayed firmware ACK can still exist.
    // The final counter value is an exhaustion marker, not a wrapping cookie.
    NEXT_COOKIE
        .fetch_update(Ordering::Relaxed, Ordering::Relaxed, |next| next.checked_add(1))
        .map(u64::from)
        .map_err(|_| EOVERFLOW)
}

pub(crate) struct State {
    pub(crate) slot: u8,
    pub(crate) qids: u128,
    pub(crate) killed: u32,
}
impl State {
    pub(crate) fn read(context: &Context) -> Result<Self> {
        let words = context.scheduler_owner().read_words::<14>(0)?;
        let mut bytes = [0u8; 0x38];
        for (destination, word) in bytes.chunks_exact_mut(4).zip(words) {
            destination.copy_from_slice(&word.to_le_bytes());
        }
        fence(Ordering::Acquire);
        Ok(Self::decode(&bytes))
    }
    fn decode(bytes: &[u8; 0x38]) -> Self {
        let mut low = [0; 8];
        let mut high = [0; 8];
        let mut killed = [0; 4];
        low.copy_from_slice(&bytes[0x12..0x1a]);
        high.copy_from_slice(&bytes[0x1a..0x22]);
        killed.copy_from_slice(&bytes[0x34..0x38]);
        Self {
            slot: bytes[1],
            qids: u128::from(u64::from_le_bytes(low))
                | (u128::from(u64::from_le_bytes(high)) << 64),
            killed: u32::from_le_bytes(killed),
        }
    }
    pub(crate) fn scope(&self, target: u8, own: u128, foreign: u128) -> Option<u128> {
        if self.slot == 0xff || target >= 128 || self.qids & (1u128 << target) == 0 {
            return None;
        }
        let allowed = (own | (1u128 << target)) & !foreign & !0b11;
        (self.qids & !allowed == 0).then_some(self.qids)
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    Published,
    Acknowledged,
    Unproven,
    /// M5: the full-queue retirement witness covered the killed commands. Cached across
    /// collector failures, since `submitted` still counts entries a retry already drained.
    Witnessed,
    Released,
}

pub(super) struct Transaction {
    cookie: u64,
    published: u64,
    phase: Phase,
    announced: Option<u64>,
}

impl Transaction {
    /// The firmware acknowledged the kill and the killed commands were settled.
    pub(super) fn released(&self) -> bool {
        self.phase == Phase::Released
    }
}

impl Queue {
    /// This queue's open owner and its context while its VM failed as its own (its status
    /// records the failure: a recovery found it guilty, or the host watchdog failed its command)
    /// and the queue is quarantined: `close_failed_owners` closes it on its client's behalf. A
    /// bystander a recovery only spared or blamed collaterally keeps a clear status. Not on M5.
    pub(crate) fn failed_open_owner(&self) -> Option<(u64, Arc<Context>)> {
        let owner = self.owner?;
        let context = self.context()?;
        (!self.graph.m5 && self.quarantined && !self.released && context.status().get() != 0)
            .then(|| (owner, context.clone()))
    }

    /// A running command with ray traversal scratch is never killed. On Neo, killing a
    /// traversal that stopped making progress either crashed the GPU firmware
    /// when the queue's pool was then released, or stalled every later render
    /// when it was retained; left alone, the rest of the GPU kept working. Such
    /// a queue stays quarantined and retained until its commands retire. A
    /// traversal the firmware reported failed no longer runs (see `fault_pending`).
    fn active_traversal(&self) -> bool {
        self.active.iter().any(|active| {
            // A command whose stamp is owed finished: it no longer runs.
            !active.stamps_owed
                && matches!(
                &active.packet.command,
                crate::g17::command::Validated::Compute { scratch, .. } if scratch.enabled()
            )
        })
    }
    pub(crate) fn exit_candidate(&self, context: &Arc<Context>, age: u64) -> bool {
        self.context().is_some_and(|bound| Arc::ptr_eq(bound, context))
            && (self.released || self.timed_out())
            && self.active.len != 0
            && self.exit.is_none()
            && (!self.active_traversal() || self.fault_pending())
            && (self.quarantined || self.retired_by_teardown || self.holds_only_owed_stamp())
            && age
                >= if self.quarantined {
                    QUARANTINED_DELAY_NS
                } else {
                    CANCELLED_DELAY_NS
                }
    }
    /// The owner closed and every retained command retired on its completion record without
    /// a completion stamp (`Active::stamps_owed`): each was reported to its client, and only
    /// the stamp holds its descriptor. No later command of the closed owner can bring that
    /// stamp, so without a kill of the context the queue, its QID and its pool backing stay
    /// held until the processors stop. After the acknowledged kill the firmware no longer
    /// walks the context's work, as for the render pairs a kill releases.
    fn holds_only_owed_stamp(&self) -> bool {
        self.released && self.active.len != 0 && self.active.iter().all(|active| active.stamps_owed)
    }
    /// The firmware holds commands of this queue it has not been seen to finish: a published
    /// command still retained (`active`), or a configuration it has not consumed. Unlike
    /// `Queue::in_flight`, also while the queue is quarantined: on 25G83 the host cannot take
    /// published work back, so the queues of a VM that a restart failed keep their commands in
    /// the firmware, which runs and re-walks them when it resumes.
    fn firmware_published(&self) -> bool {
        self.active.len != 0 || self.configuration.is_some()
    }
    /// Commands of this queue may still run, for a kill of another context
    /// (`foreign_compute_running`): the firmware holds some (`firmware_published`), quarantined
    /// or not, and not only its closed owner's commands that all retired on their completion
    /// records and wait for stamps that no later command brings (`holds_only_owed_stamp`). Such a
    /// queue stays held until its own context is killed. An open owner's queue counts as long as
    /// it holds a command.
    ///
    /// A quarantined queue counts: right after a restart, the restart has quarantined every VM it
    /// failed while the firmware resumes their work, and a kill published then went out beside
    /// it unseen. On m4.197 and m4.201 every kill left 0.06-3 ms after a restart's resumption,
    /// none counted as beside, and two were followed by a firmware crash in agx_scheduler 1.7 and
    /// 24 ms later. Such a kill now waits for that work like any other (`kill_beside`).
    pub(crate) fn running_commands(&self) -> bool {
        self.firmware_published() && !self.holds_only_owed_stamp()
    }
    /// M5: the watchdog failed this queue's command, and nothing has killed it yet. Its
    /// commands may never retire on their own (a dispatch that does not terminate), so a kill
    /// of its context treats it as failed work, like a command the firmware reported failed.
    pub(crate) fn timed_out(&self) -> bool {
        self.graph.m5
            && self.quarantined
            && self.quarantine_error == Some(ETIMEDOUT)
            && !self.spared_quarantine
            && self.exit.is_none()
    }
    /// M5: a timed-out queue whose owner keeps it open, due for a kill of its context, with
    /// how long ago the watchdog failed it. The owner's VM has already failed, so it loses
    /// nothing it could still use; without the kill a command that never terminates keeps
    /// running, and keeps this queue, until the owner closes.
    ///
    /// That holds for a command whose allowance another VM's waiting work took
    /// ([`crate::g17::recovery::Class::Forfeited`]) too: only spared work keeps its VM through
    /// [`Self::timeout`], so the timeout of a forfeited command fails its VM as it does any
    /// command past its allowance. The kill names every queue of the context, sibling
    /// channels included, so it must not reach a VM that can still submit to them.
    pub(crate) fn open_timeout_kill(&self, now: u64) -> Option<(Arc<Context>, u64)> {
        if self.released || self.timed_out_at == 0 || !self.timed_out() {
            return None;
        }
        let context = self.context()?.clone();
        let age = now.saturating_sub(self.timed_out_at);
        self.exit_candidate(&context, age).then_some((context, age))
    }
    /// An open timed-out queue's kill is due within the exit polling window.
    pub(crate) fn open_timeout_polling(&self, now: u64) -> bool {
        !self.released
            && self.timed_out_at != 0
            && self.timed_out()
            && now.saturating_sub(self.timed_out_at) < POLL_NS
    }
    /// A kill of `context` was published through this queue.
    pub(crate) fn exit_published(&self, context: &Arc<Context>) -> bool {
        self.exit.is_some() && self.context().is_some_and(|bound| Arc::ptr_eq(bound, context))
    }
    pub(crate) fn exit_owner(&self, context: &Arc<Context>) -> Option<u64> {
        if !self
            .active
            .iter()
            .all(|active| Arc::ptr_eq(&active.packet.context, context))
        {
            return None;
        }
        self.owner.or_else(|| {
            self.active
                .back()
                .and_then(|active| active.ticket.map(|ticket| ticket.owner))
        })
    }
    /// The kill of this queue's failed context waits; returns how long it has waited, and
    /// whether this is the first time it crossed `slow`.
    pub(crate) fn note_kill_wait(&mut self, now: u64, slow: u64) -> (u64, bool) {
        let (since, warned) = self.kill_wait.get_or_insert((now, false));
        let waited = now.saturating_sub(*since);
        let crossed = waited >= slow && !*warned;
        *warned |= crossed;
        (waited, crossed)
    }
    /// How long the kill of this queue's failed context has been waiting, if it is.
    pub(crate) fn kill_waiting(&self, now: u64) -> Option<u64> {
        self.kill_wait.map(|(since, _)| now.saturating_sub(since))
    }
    /// The kill was published: how long it waited, if it did.
    pub(crate) fn take_kill_wait(&mut self, now: u64) -> u64 {
        self.kill_wait.take().map_or(0, |(since, _)| now.saturating_sub(since))
    }
    pub(crate) fn record_exit(&mut self, cookie: u64, now: u64) {
        self.exit = Some(Transaction {
            cookie,
            published: now,
            phase: Phase::Published,
            announced: None,
        });
    }
    /// A failed doorbell does not undo the published kill or consume its retry.
    /// The caller retries under the device mutex; only the original record exists.
    pub(crate) fn announce_exit(&mut self, now: u64, notify: impl FnOnce() -> Result) -> Result {
        let Some(exit) = self.exit.as_mut() else {
            return Ok(());
        };
        if exit.phase != Phase::Published || exit.announced.is_some() {
            return Ok(());
        }
        notify()?;
        exit.announced = Some(now);
        Ok(())
    }
    pub(crate) fn exit_polling(&self, now: u64) -> bool {
        self.exit.as_ref().is_some_and(|exit| {
            exit.phase == Phase::Published
                && now.saturating_sub(exit.announced.unwrap_or(exit.published)) < POLL_NS
        })
    }
    /// The firmware acknowledged ContextKill `cookie`. If it is the kill of the context this
    /// queue's record names, bound or retained after its owner exited, that kill is finished
    /// (`Context::kill_unfinished`): every kill's acknowledgement passes every compute queue.
    pub(crate) fn acknowledge_context_kill(&self, cookie: u64) {
        if let Some(context) = self.context() {
            context.acknowledge_kill(cookie);
        }
        if let Some(pages) = &self.retained_owner {
            pages.acknowledge_kill(cookie);
        }
    }
    /// Event consumption and record_exit are serialized by the device mutex.
    /// A kill pins this exact queue transaction through its final witness;
    /// duplicate, unknown and terminal cookies cannot acknowledge another owner.
    pub(crate) fn acknowledge_exit(&mut self, cookie: u64) -> bool {
        let Some(exit) = self.exit.as_mut() else {
            return false;
        };
        if cookie == 0 || exit.cookie != cookie || exit.phase != Phase::Published {
            return false;
        }
        exit.phase = Phase::Acknowledged;
        crate::g17::trace::teardown(4, cookie, u64::from(self.qid()), 0);
        true
    }
    pub(crate) fn settle_exit(
        &mut self,
        recovery_closed: bool,
        complete_qos: &mut impl FnMut(crate::g17::qos::Owner) -> Result,
        defer: &mut impl FnMut(Deferred) -> Result,
    ) -> Result {
        let Some(phase) = self.exit.as_ref().map(|exit| exit.phase) else {
            return Ok(());
        };
        if !matches!(phase, Phase::Acknowledged | Phase::Unproven | Phase::Witnessed) {
            return Ok(());
        }
        // An unproven kill (acknowledged before the scheduler page showed the killed
        // state) is re-read on later passes and settles only once the page proves it,
        // even after its commands were retired by other means.
        if (self.active.len != 0 || phase == Phase::Unproven) && phase != Phase::Witnessed {
            if !recovery_closed {
                return Ok(());
            }
            let Some(context) = self.context() else {
                return Ok(());
            };
            let state = match State::read(context) {
                Ok(state) => state,
                Err(_) => return Ok(()),
            };
            if state.killed != 1 {
                self.exit.as_mut().ok_or(EIO)?.phase = Phase::Unproven;
                return Ok(());
            }
            if self.graph.m5 {
                // A kill acknowledgement and the killed flag identify the control
                // transaction, not the end of the firmware's reads, and M5 compute
                // timestamp words stay zero even for executed work. The commands stay
                // until the full-queue retirement witness covers the newest of them.
                if self.active.len != 0 {
                    for active in self.active.iter() {
                        let Some(ticket) = active.ticket.as_ref() else {
                            return Ok(());
                        };
                        if self.valid_ticket(active, ticket).is_err() {
                            return Ok(());
                        }
                    }
                    let newest = self.active.back().and_then(|active| active.ticket).ok_or(EIO)?;
                    if !super::retirement::quarantined_retired(
                        &newest,
                        self.graph.cursors()?,
                        self.witness_stamp()?,
                        self.active.len as u32,
                        self.submitted,
                    )? {
                        return Ok(());
                    }
                }
                self.exit.as_mut().ok_or(EIO)?.phase = Phase::Witnessed;
            } else if !self.active.iter().all(|active| {
                active
                    .packet
                    .completion
                    .compute_words()
                    .is_ok_and(|words| words == [0, 0] || words[1] != 0)
            }) {
                return Ok(());
            }
        }
        while let Some(active) = self.active.front() {
            if active.qos_pending {
                complete_qos(self.qos_owner())?;
                self.active.iter_mut().next().ok_or(EIO)?.qos_pending = false;
            }
            let active = self.active.front().ok_or(EIO)?;
            // A command whose stamp was owed was reported when it retired.
            if !active.stamps_owed {
                defer(Deferred::Retired(
                    active.packet.completion.clone(),
                    Err(if self.spared_deferred {
                        ENODATA
                    } else {
                        ECANCELED
                    }),
                ))?;
            }
            drop(self.active.pop());
        }
        // The acknowledged kill and command settlement replace the ordinary
        // drain witness, including a failed first publication after rebinding.
        super::Previous::retire_witnessed(&mut self.previous);
        self.exit.as_mut().ok_or(EIO)?.phase = Phase::Released;
        self.quarantined = true;
        self.awaiting_witness = false;
        self.spared_deferred = false;
        self.spared_quarantine = false;
        self.retire_pending = false;
        self.retirement_ready = false;
        Ok(())
    }
}
