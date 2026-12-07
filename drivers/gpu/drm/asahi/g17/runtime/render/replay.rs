// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Republication of render groups that firmware retired without executing.
//! The pair proves the abandonment (retired, unlinked, stamps covering it, no
//! recovery, fragment end never written) and parks the packets in order; this
//! pass prepares and publishes the same commands again under the device mutex.

use super::super::DeferredBatch;
use crate::g17::{object::Allocator, queue::render::RenderAddresses, Firmware};
use kernel::prelude::*;

impl super::RenderState {
    /// (an executed group of the owner retired in `generation` or later,
    ///  a published group of the owner is still live and not parked).
    pub(in crate::g17) fn owner_render_state(&self, owner: u64, generation: u64) -> (bool, bool) {
        let mut executed = false;
        let mut live = false;
        let mut mask = self.populated_mask;
        while mask != 0 {
            let slot = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let Some(pair) = self.entries[slot].as_ref().and_then(|entry| entry.pair.as_ref()) else {
                continue;
            };
            if pair.owner() != Some(owner) {
                continue;
            }
            executed |= pair.executed_since(generation);
            live |= pair.live_unparked();
        }
        (executed, live)
    }
    fn entry_parked_through(entry: &super::Entry, owner: u64, through: Option<u64>) -> bool {
        if let Some(pair) = entry.pair.as_ref() {
            pair.owner() == Some(owner) && pair.replay_through(through)
        } else if let Some((borrowed_owner, sequence)) = entry.borrowed_replay {
            borrowed_owner == owner && crate::g17::job::Order::contains(through, sequence)
        } else {
            false
        }
    }

    /// A parked render of the owner precedes a command waiting through `through`.
    pub(in crate::g17) fn owner_parked_through(&self, owner: u64, through: Option<u64>) -> bool {
        if through.is_none() {
            return false;
        }
        let mut mask = self.populated_mask;
        while mask != 0 {
            let slot = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if self.entries[slot]
                .as_ref()
                .is_some_and(|entry| Self::entry_parked_through(entry, owner, through))
            {
                return true;
            }
        }
        false
    }

    /// A parked render of the owner on a sibling slot precedes `through` (either wait frontier).
    pub(in crate::g17) fn owner_parked_other_through(
        &self,
        owner: u64,
        slot: usize,
        through: Option<u64>,
        tiling_through: Option<u64>,
    ) -> bool {
        if through.is_none() && tiling_through.is_none() {
            return false;
        }
        let mut mask = self.populated_mask & !(1u64 << slot);
        while mask != 0 {
            let index = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if self.entries[index].as_ref().is_some_and(|entry| {
                Self::entry_parked_through(entry, owner, through)
                    || Self::entry_parked_through(entry, owner, tiling_through)
            }) {
                return true;
            }
        }
        false
    }

    /// Whether any pair holds a group parked for replay.
    pub(in crate::g17) fn replay_parked(&self) -> bool {
        let mut mask = self.populated_mask;
        while mask != 0 {
            let slot = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if self.entries[slot].as_ref().is_some_and(|entry| {
                entry
                    .pair
                    .as_ref()
                    .is_some_and(|pair| pair.replay_front().is_some())
                    || entry.borrowed_replay.is_some()
            }) {
                return true;
            }
        }
        false
    }

    pub(in crate::g17) fn replay_polling(&self) -> bool {
        let mut mask = self.populated_mask;
        while mask != 0 {
            let slot = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if self.entries[slot]
                .as_ref()
                .and_then(|entry| entry.pair.as_ref())
                .is_some_and(|pair| pair.replay_polling())
            {
                return true;
            }
        }
        false
    }
}

impl Firmware {
    pub(in crate::g17) fn replay_render(&mut self, deferred: &mut DeferredBatch) -> Result {
        // Runs on every event pass: with no group parked for replay, return before reading the
        // recovery state from shared memory.
        if self.recovery.pending() || !self.queues.render.replay_parked() {
            return Ok(());
        }
        if crate::g17::recovery::Memory::recovery_state(&self.init)? != 0 {
            return Ok(());
        }
        let mut progressed = true;
        while progressed {
            progressed = false;
            for slot in 0..self.queues.render.entries.len() {
                // Publish the parked groups front first; a pause keeps the rest parked.
                while self.replay_render_front(slot, deferred)? {
                    progressed = true;
                }
            }
        }
        Ok(())
    }

    /// Publishes the oldest parked group of `slot`; returns whether it was published.
    fn replay_render_front(&mut self, slot: usize, deferred: &mut DeferredBatch) -> Result<bool> {
        let Some((packet, owner, qids, closed, busy, stalled)) =
            self.queues.render.entries[slot].as_ref().and_then(|entry| {
                let pair = entry.pair.as_ref()?;
                let packet = pair.replay_front()?;
                Some((
                    packet,
                    entry.reservation.owner,
                    pair.qids(),
                    entry.closed,
                    entry.preparing.is_some()
                        || entry.growing
                        || entry.pending_timeout
                        || entry.pending_error.is_some(),
                    pair.replay_stalled(crate::g17::now_ns()),
                ))
            })
        else {
            return Ok(false);
        };
        if stalled {
            // The parked groups' fences must signal; a stalled replay is no reason to lose
            // every client's device.
            self.with_render(slot, |pair, _| {
                pair.fail_stalled_replay(&mut |event| deferred.push(event))
            })?;
            return Ok(false);
        }
        if busy {
            return Ok(false);
        }
        // Defer while a covered sibling predecessor of the same owner is still parked on
        // another slot so republication resolves its replacement kick into `render_prefix`.
        if self.queues.render.owner_parked_other_through(
            owner,
            slot,
            packet.order.wait_through[0],
            packet.order.tiling_wait_through[0],
        ) {
            return Ok(false);
        }
        if closed || packet.cancel_requested() || !packet.context.is_current() {
            self.with_render(slot, |pair, _| {
                pair.fail_replay(ECANCELED, &mut |event| deferred.push(event))
            })?;
            return Ok(false);
        }
        if packet.completion.status().get() != 0 {
            self.with_render(slot, |pair, _| {
                pair.fail_replay(EIO, &mut |event| deferred.push(event))
            })?;
            return Ok(false);
        }
        // Fail before preparing or publishing if a producer's fence already
        // signalled an error (for example a dropped compute replay); defer if
        // a host input fence is still pending.
        if let Err(error) = packet.check_replay_dependencies() {
            if error == EBUSY || error == EAGAIN {
                return Ok(false);
            }
            self.with_render(slot, |pair, _| {
                pair.fail_replay(error, &mut |event| deferred.push(event))
            })?;
            return Ok(false);
        }
        let addresses = RenderAddresses {
            stamps: [
                self.init.stamp_addresses(qids[0])?,
                self.init.stamp_addresses(qids[1])?,
            ],
        };
        let dev = self.primary.state.shared.drm()?;
        let uat = self.uat.clone();
        let prepared = self.with_render(slot, |pair, _| {
            if !pair.room() {
                return Err(EBUSY);
            }
            let alloc = Allocator {
                dev: &dev,
                uat: &uat,
                client: None,
            };
            pair.prepare(&alloc, &packet, addresses, 0)
        });
        match prepared {
            Ok(()) => {}
            Err(error) if error == EBUSY || error == EAGAIN => return Ok(false),
            Err(error) => {
                self.with_render(slot, |pair, _| {
                    pair.fail_replay(error, &mut |event| deferred.push(event))
                })?;
                return Ok(false);
            }
        }
        match self.publish_render(owner, slot as u8, &packet, deferred) {
            Ok(()) => {
                self.with_render(slot, |pair, _| pair.finish_replay(&packet))?;
                Ok(true)
            }
            Err(error) => {
                self.with_render(slot, |pair, _| {
                    // A refusal before publication leaves the descriptor prepared; the next
                    // pass prepares the group again, which it cannot while that one is held.
                    if !packet.is_published() {
                        pair.discard_prepared(&packet)?;
                    }
                    if error == EBUSY || error == EAGAIN {
                        return Ok(());
                    }
                    pair.fail_replay(error, &mut |event| deferred.push(event))
                })?;
                Ok(false)
            }
        }
    }
}
