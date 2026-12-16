// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Bounded displacement ledger of the retained owners of one hardware UMA slot. A completion
//! alone never makes an M4 UMA owner reusable: a later, fully retired publication must have
//! replaced it in the same hardware slot.
//!
//! The firmware runs one queue's commands strictly in order, each to its Finalize, so a
//! publication that retired started after every earlier one finished and displaced it. Owners
//! therefore retire in publication order and an owner is reusable once any owner published
//! after it retired. With `pipelined`, owners may be published while earlier ones are still
//! in flight (the compute queue); without it, publication stays serialized against every
//! owner (the render pass slots).
//!
//! With `ordered` pipes, the owners of every pipe run on the engines that load them in
//! publication order (the render queue pairs, ordered by their stage barriers): an owner is
//! then reusable once any owner published after it retired, on any pipe. Retirement is still
//! observed in order only per pipe.
//!
//! An owner the firmware aborted is quarantined for good, or, where its abort passed
//! ([`Lifetime::abandon`]), held back until an owner published after the abandonment retires
//! where it would displace it (its pipe, or any pipe when `ordered`). The aborted command never
//! runs again, so that retirement is the same proof a retired owner needs before reuse. An
//! abandoned owner never proves another one displaced. With a `reserve`, claims keep owners
//! out of flight so that abandoning everything in flight still leaves one to claim for the
//! release ([`Lifetime::admits`]).
//!
//! Core-only so the transition system is executable in host tests.

#[derive(Copy, Clone, Debug, Eq, PartialEq)]
enum State {
    Fresh,
    Preparing,
    Published,
    Retired,
    Quarantined,
    /// Aborted with a passed abort; reusable once released ([`Lifetime::abandon`]).
    Abandoned,
}

impl State {
    /// Held back after an abort, for good or until released.
    const fn held(self) -> bool {
        matches!(self, State::Quarantined | State::Abandoned)
    }
}

#[derive(Copy, Clone)]
struct Unit {
    state: State,
    previous: State,
    generation: u8,
    pipe: u8,
    publication: u64,
    /// A later publication retired ([`Lifetime::displaced_by_scan`]), kept by `retire()` and
    /// `quarantine()` so that claiming among many owners need not compare them all pairwise.
    displaced: bool,
    /// For an abandoned owner, the publication sequence when it was abandoned: only a
    /// publication after it, retired on the same pipe, releases it.
    release_after: u64,
}

/// Accounting of physical owners, including permanently retained abort storage.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq)]
pub(crate) struct Counts {
    pub(crate) fresh: u32,
    pub(crate) preparing: u32,
    pub(crate) published: u32,
    pub(crate) retired: u32,
    pub(crate) quarantined: u32,
    pub(crate) abandoned: u32,
    pub(crate) reusable: u32,
}

#[derive(Clone)]
pub(crate) struct Lifetime<const N: usize> {
    units: [Unit; N],
    sequence: u64,
    pipelined: bool,
    /// Owners of every pipe run in publication order (module documentation).
    ordered: bool,
    /// Abandoned owners released since the last [`Lifetime::take_released`] (bit `k`, `k < 64`).
    released: u64,
    /// Idle owners [`Lifetime::admits`] keeps while anything is in flight.
    reserve: u32,
}
impl<const N: usize> Lifetime<N> {
    pub(crate) const fn new(pipelined: bool) -> Self {
        let unit = Unit {
            state: State::Fresh,
            previous: State::Fresh,
            generation: 0,
            pipe: 0,
            publication: 0,
            displaced: false,
            release_after: 0,
        };
        Self {
            units: [unit; N],
            sequence: 0,
            pipelined,
            ordered: false,
            released: 0,
            reserve: 0,
        }
    }
    /// The owners of every pipe run in publication order (module documentation).
    pub(crate) const fn ordered(mut self) -> Self {
        self.ordered = true;
        self
    }
    /// Keeps `owners` idle while anything is in flight ([`Self::admits`]).
    pub(crate) const fn reserve(mut self, owners: u32) -> Self {
        self.reserve = owners;
        self
    }
    /// Whether one more owner, outside `taken` (bit `k`: owner `k` is already picked), may be
    /// claimed. While anything is in flight a claim must leave more than `reserve` idle owners
    /// (fresh or retired, not taken) for an `ordered` ledger, or more than `reserve` claimable
    /// (`available`) owners for an unordered multi-pipe ledger (where up to one owner per pipe
    /// may stay undisplaced `Retired`). A recovery can abandon everything in flight, and only a
    /// later publication that retires releases it; keeping a claimable owner idle guarantees
    /// that release can run. With nothing in flight one claim is always admitted, so the reserve
    /// never blocks that release.
    pub(crate) fn admits(&self, taken: u64) -> bool {
        if self.reserve == 0 {
            return true;
        }
        let mut ready = 0u32;
        let mut busy = taken != 0;
        for (k, u) in self.units.iter().enumerate() {
            match u.state {
                State::Fresh | State::Retired if k >= 64 || taken & (1u64 << k) == 0 => {
                    if self.ordered || self.available(k) {
                        ready += 1;
                    }
                }
                State::Preparing | State::Published => busy = true,
                _ => {}
            }
        }
        !busy || ready > self.reserve
    }
    /// Maximum additional claims [`Self::admits`] will accept from the current state.
    pub(crate) fn admissible(&self) -> u32 {
        let mut available = 0u32;
        let mut ready = 0u32;
        let mut busy = false;
        for (k, u) in self.units.iter().enumerate() {
            if self.available(k) {
                available += 1;
            }
            match u.state {
                State::Fresh | State::Retired => {
                    if self.ordered || self.available(k) {
                        ready += 1;
                    }
                }
                State::Preparing | State::Published => busy = true,
                _ => {}
            }
        }
        if self.reserve == 0 || available == 0 {
            return available;
        }
        let by_reserve = if busy {
            ready.saturating_sub(self.reserve)
        } else {
            1 + ready.saturating_sub(1).saturating_sub(self.reserve)
        };
        available.min(by_reserve)
    }
    /// Monotonic publication sequence counter.
    pub(crate) fn sequence(&self) -> u64 {
        self.sequence
    }
    /// Publication sequence recorded for owner `k`.
    pub(crate) fn publication(&self, k: usize) -> u64 {
        self.units[k].publication
    }
    /// Bitmask of pipes (`0..32`) that currently hold at least one abandoned owner.
    pub(crate) fn abandoned_pipes(&self) -> u32 {
        let mut pipes = 0u32;
        for u in &self.units {
            if u.state == State::Abandoned && (u.pipe as usize) < 32 {
                pipes |= 1u32 << u.pipe;
            }
        }
        pipes
    }
    #[allow(dead_code)]
    pub(crate) fn generation(&self, k: usize) -> u8 {
        self.units[k].generation
    }
    pub(crate) fn counts(&self) -> Counts {
        let mut counts = Counts::default();
        for (k, unit) in self.units.iter().enumerate() {
            match unit.state {
                State::Fresh => counts.fresh += 1,
                State::Preparing => counts.preparing += 1,
                State::Published => counts.published += 1,
                State::Retired => counts.retired += 1,
                State::Quarantined => counts.quarantined += 1,
                State::Abandoned => counts.abandoned += 1,
            }
            counts.reusable += u32::from(self.available(k));
        }
        counts
    }
    /// Published owners.
    pub(crate) fn published(&self) -> u32 {
        self.units
            .iter()
            .filter(|u| u.state == State::Published)
            .count() as u32
    }
    pub(crate) fn available(&self, k: usize) -> bool {
        let Some(u) = self.units.get(k) else {
            return false;
        };
        match u.state {
            State::Fresh => true,
            State::Retired => u.displaced,
            _ => false,
        }
    }
    /// Whether a later publication than retired owner `k`'s retired: with `ordered` pipes on any
    /// pipe, else on `k`'s own, where it started only after `k` finished and its load displaced
    /// `k` from the slot. The newest retired owner of a pipe is never claimed, so it stays
    /// [`State::Retired`] and keeps proving this for the others.
    fn displaced_by_scan(&self, k: usize) -> bool {
        let u = self.units[k];
        self.units.iter().any(|other| {
            other.state == State::Retired
                && (self.ordered || other.pipe == u.pipe)
                && other.publication > u.publication
        })
    }
    /// No amount of firmware progress can make a unit claimable. The caller must fail
    /// pending work rather than wait forever after abort/quarantine or sequence exhaustion.
    pub(crate) fn exhausted(&self) -> bool {
        self.exhausted_within(N)
    }
    /// [`Self::exhausted`] when only owners `0..n` exist.
    pub(crate) fn exhausted_within(&self, n: usize) -> bool {
        (0..n.min(N)).all(|k| !self.available(k))
            && !self
                .units
                .iter()
                .any(|u| matches!(u.state, State::Preparing | State::Published))
    }
    /// [`Self::exhausted`] restricted to owners selected by `mask` (bit `k` -> owner `k`).
    pub(crate) fn exhausted_in_mask(&self, mask: u64) -> bool {
        let mut rem = mask;
        while rem != 0 {
            let k = rem.trailing_zeros() as usize;
            rem &= rem - 1;
            if k < N && self.available(k) {
                return false;
            }
        }
        !self
            .units
            .iter()
            .any(|u| matches!(u.state, State::Preparing | State::Published))
    }
    /// Bitmask of the owners in `0..N.min(64)` held back after an abort: quarantined for good,
    /// or abandoned and not released yet.
    pub(crate) fn quarantined_mask(&self) -> u64 {
        let mut mask = 0u64;
        for k in 0..N.min(64) {
            if self.units[k].state.held() {
                mask |= 1u64 << k;
            }
        }
        mask
    }
    /// Whether any owner in `0..n` is held back after an abort.
    pub(crate) fn any_quarantined_within(&self, n: usize) -> bool {
        (0..n.min(N)).any(|k| self.units[k].state.held())
    }
    /// Whether owner `k` is held back after an abort: its leases stay where they are.
    pub(crate) fn is_quarantined(&self, k: usize) -> bool {
        self.units.get(k).is_some_and(|u| u.state.held())
    }
    pub(crate) fn claim(&mut self, k: usize) -> bool {
        if !self.available(k) {
            return false;
        }
        self.units[k].previous = self.units[k].state;
        self.units[k].state = State::Preparing;
        self.units[k].generation = 1;
        true
    }
    pub(crate) fn cancel(&mut self, k: usize) {
        if self.units[k].state == State::Preparing {
            self.units[k].state = self.units[k].previous;
            self.units[k].generation = if self.units[k].previous == State::Fresh {
                0
            } else {
                1
            };
        }
    }
    #[cfg(test)]
    pub(crate) fn publish(&mut self, k: usize) -> bool {
        self.publish_on(k, 0)
    }
    /// Publishes unit `k` onto hardware queue `pipe` (`0` for single-pipe engines, or the CDM
    /// pipe index for dual-pipe compute). Each pipe enforces FIFO retirement and same-pipe
    /// displacement independently while sharing a monotonic publication sequence.
    pub(crate) fn publish_on(&mut self, k: usize, pipe: u8) -> bool {
        if k >= N || self.units[k].state != State::Preparing || self.sequence == u64::MAX {
            return false;
        }
        // Without pipelining, publication is serialized against every owner on the same pipe.
        if !self.pipelined
            && self
                .units
                .iter()
                .any(|u| u.state == State::Published && u.pipe == pipe)
        {
            return false;
        }
        self.sequence += 1;
        self.units[k].pipe = pipe;
        self.units[k].publication = self.sequence;
        self.units[k].displaced = false;
        self.units[k].state = State::Published;
        true
    }
    /// Called only after the caller has established complete, exact wire retirement. Owners
    /// retire in publication order per pipe: `k` must be the oldest published owner on its pipe.
    pub(crate) fn retire(&mut self, k: usize) -> bool {
        if k >= N || self.units[k].state != State::Published {
            return false;
        }
        let publication = self.units[k].publication;
        let pipe = self.units[k].pipe;
        if self
            .units
            .iter()
            .any(|u| u.state == State::Published && u.pipe == pipe && u.publication < publication)
        {
            return false;
        }
        self.units[k].state = State::Retired;
        self.units[k].displaced = self.displaced_by_scan(k);
        let ordered = self.ordered;
        for (b, other) in self.units.iter_mut().enumerate() {
            if (ordered || other.pipe == pipe) && other.publication < publication {
                other.displaced = true;
            }
            // Published after this owner was abandoned and retired where it displaces it.
            if other.state == State::Abandoned
                && (ordered || other.pipe == pipe)
                && publication > other.release_after
            {
                other.state = State::Retired;
                other.displaced = true;
                if b < 64 {
                    self.released |= 1u64 << b;
                }
            }
        }
        true
    }
    /// An owner the firmware aborted, with a passed abort: out of use until a publication after
    /// this call retires on its pipe (any pipe when `ordered`), which releases it as a displaced
    /// retired owner ([`Self::retire`]). It proves no other owner displaced meanwhile. An owner
    /// that is not published is quarantined for good instead.
    pub(crate) fn abandon(&mut self, k: usize) {
        if k >= N || self.units[k].state != State::Published {
            if k < N {
                self.quarantine(k);
            }
            return;
        }
        self.units[k].state = State::Abandoned;
        self.units[k].displaced = false;
        self.units[k].release_after = self.sequence;
    }
    /// The abandoned owners released since the last call (bit `k`).
    pub(crate) fn take_released(&mut self) -> u64 {
        core::mem::take(&mut self.released)
    }
    /// A firmware-aborted owner is retained forever and cannot grant a displacement lease.
    pub(crate) fn quarantine(&mut self, k: usize) {
        let retired = self.units[k].state == State::Retired;
        self.units[k].state = State::Quarantined;
        if retired {
            // It may have been the only proof of an earlier owner's displacement.
            for b in 0..N {
                self.units[b].displaced = self.displaced_by_scan(b);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn kept_displacement_matches_the_pairwise_scan() {
        // Every transition of a small ledger, drawn by a fixed linear congruential sequence.
        fn run<const N: usize>(mut l: Lifetime<N>, pipes: u64) {
            let mut seed = 1u64;
            let mut next = |n: u64| {
                seed = seed
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
                (seed >> 33) % n
            };
            let mut reused = 0;
            for _ in 0..4000 {
                let k = next(N as u64) as usize;
                let abandoned = (0..N)
                    .filter(|&b| l.units[b].state == State::Abandoned)
                    .fold(0u64, |m, b| m | 1 << b);
                match next(16) {
                    0..=4 => reused += u32::from(l.claim(k)),
                    5 => l.cancel(k),
                    6..=9 => {
                        l.publish_on(k, next(pipes) as u8);
                    }
                    10..=14 => {
                        l.retire(k);
                    }
                    // Rare: a quarantined owner never comes back.
                    _ if next(200) == 0 && l.counts().quarantined as usize + 3 < N => {
                        l.quarantine(k)
                    }
                    // A passed abort: back once a later publication retires.
                    _ if next(4) == 0 && l.units[k].state == State::Published => l.abandon(k),
                    _ => {}
                }
                // Only abandoned owners are released, as displaced retired owners.
                let released = l.take_released();
                assert_eq!(released & !abandoned, 0);
                for b in (0..N).filter(|&b| released & (1 << b) != 0) {
                    assert!(l.units[b].state == State::Retired && l.available(b));
                }
                for b in 0..N {
                    let scan = match l.units[b].state {
                        State::Fresh => true,
                        State::Retired => l.displaced_by_scan(b),
                        _ => false,
                    };
                    assert_eq!(l.available(b), scan);
                }
            }
            assert!(reused > 100);
        }
        run(Lifetime::<12>::new(true), 3);
        run(Lifetime::<12>::new(true).ordered(), 3);
        run(Lifetime::<12>::new(false), 2);
    }
    #[test]
    fn passed_abort_is_released_by_a_later_publication_retiring() {
        let mut l = Lifetime::<5>::new(true).ordered();
        assert!(l.claim(0) && l.publish_on(0, 0) && l.retire(0));
        // A recovery aborts 1 and 2 on pair 0; 3 on pair 1 was published before it.
        assert!(l.claim(1) && l.publish_on(1, 0));
        assert!(l.claim(2) && l.publish_on(2, 0));
        assert!(l.claim(3) && l.publish_on(3, 1));
        l.abandon(1);
        l.abandon(2);
        assert!(!l.available(1) && !l.available(2) && !l.retire(1));
        assert!(l.is_quarantined(2) && l.quarantined_mask() == 0b110);
        assert_eq!(
            l.counts(),
            Counts {
                fresh: 1,
                published: 1,
                retired: 1,
                abandoned: 2,
                reusable: 1,
                ..Counts::default()
            }
        );
        // Published before the abandonment: its retirement releases nothing. It still
        // displaces 0, which the abandoned owners never did.
        assert!(l.retire(3));
        assert_eq!(l.take_released(), 0);
        assert!(!l.available(1) && !l.available(2) && l.available(0));
        // Published after it, on the other pair: ordered, its retirement releases both.
        assert!(l.claim(4) && l.publish_on(4, 1));
        assert!(l.retire(4));
        assert_eq!(l.take_released(), 0b110);
        assert_eq!(l.take_released(), 0);
        assert!(l.available(1) && l.available(2) && !l.available(4));
        assert_eq!(l.quarantined_mask(), 0);
        assert_eq!(
            l.counts(),
            Counts {
                retired: 5,
                reusable: 4,
                ..Counts::default()
            }
        );
        // Without ordered pipes only a later publication on the same pipe releases.
        let mut c = Lifetime::<3>::new(true);
        assert!(c.claim(0) && c.publish_on(0, 0));
        c.abandon(0);
        assert!(c.claim(1) && c.publish_on(1, 1) && c.retire(1));
        assert!(!c.available(0) && c.take_released() == 0);
        assert!(c.claim(2) && c.publish_on(2, 0) && c.retire(2));
        assert!(c.available(0) && c.take_released() == 1);
        // An owner that was never published is quarantined for good.
        let mut q = Lifetime::<2>::new(true);
        assert!(q.claim(0));
        q.abandon(0);
        assert_eq!(q.counts().quarantined, 1);
    }
    #[test]
    fn abandoning_every_owner_in_flight_needs_the_reserve() {
        // linux#5523: everything but the newest retired owner in flight, then abandoned. No
        // owner is left to publish the release, so the class is exhausted.
        let mut l = Lifetime::<4>::new(true).ordered();
        assert!(l.claim(0) && l.publish(0) && l.retire(0));
        for k in 1..4 {
            assert!(l.claim(k) && l.publish(k));
        }
        for k in 1..4 {
            l.abandon(k);
        }
        assert!(l.exhausted());
        // With a reserve of two, every recovery leaves one claimable owner, which releases
        // everything once it retires, on whichever pipe it ran.
        let mut l = Lifetime::<8>::new(true).ordered().reserve(2);
        let mut pipes = 0u8;
        for _ in 0..100 {
            let mut flight = 0u64;
            while l.admits(0) {
                let Some(k) = (0..8).find(|&k| l.available(k)) else {
                    break;
                };
                pipes = (pipes + 1) % 3;
                assert!(l.claim(k) && l.publish_on(k, pipes));
                flight |= 1 << k;
            }
            assert_eq!(flight.count_ones(), 6);
            // Picked but not yet claimed counts as in flight.
            let spare = (0..8).find(|&k| l.available(k)).unwrap();
            assert!(!l.admits(1 << spare));
            for k in (0..8).filter(|&k| flight & (1 << k) != 0) {
                l.abandon(k);
            }
            assert!(!l.exhausted() && l.admits(0));
            assert!(l.claim(spare) && l.publish_on(spare, (pipes + 1) % 3));
            assert!(!l.admits(0));
            assert!(l.retire(spare));
            assert_eq!(l.take_released(), flight);
            assert_eq!(l.counts().abandoned, 0);
        }
        // The reserve gives way when nothing is in flight.
        let l = Lifetime::<2>::new(true).ordered().reserve(2);
        assert!(l.admits(0) && !l.admits(1));
    }
    #[test]
    fn ordered_pipes_displace_by_publication_on_any_pipe() {
        // Owner 0 on pipe 0, then owner 1 on pipe 1; pipe 1 retires first.
        let mut l = Lifetime::<3>::new(true).ordered();
        assert!(l.claim(0) && l.publish_on(0, 0));
        assert!(l.claim(1) && l.publish_on(1, 1));
        assert!(l.retire(1));
        assert!(!l.available(1));
        assert!(l.retire(0));
        // The later publication displaced the earlier one across pipes, not the reverse.
        assert!(l.available(0) && !l.available(1));
        // Each pipe still retires its own owners in order.
        assert!(l.claim(0) && l.publish_on(0, 0));
        assert!(l.claim(2) && l.publish_on(2, 0));
        assert!(!l.retire(2));
        assert!(l.retire(0) && l.retire(2));
        // Without ordered pipes only the same pipe displaces (the compute pipes).
        let mut c = Lifetime::<3>::new(true);
        assert!(c.claim(0) && c.publish_on(0, 0) && c.retire(0));
        assert!(c.claim(2) && c.publish_on(2, 1) && c.retire(2));
        assert!(!c.available(0));
    }
    #[test]
    fn distinct_retired_displacement_is_required() {
        let mut l = Lifetime::<2>::new(false);
        assert!(l.claim(0));
        assert!(l.publish(0));
        assert!(!l.claim(0));
        assert!(l.retire(0));
        assert!(!l.claim(0)); // Idle/completed alone grants no reuse.
        assert!(l.claim(1));
        assert!(l.publish(1));
        assert!(!l.claim(0)); // Replacement must itself retire.
        assert!(l.retire(1));
        assert!(l.claim(0));
        assert!(l.publish(0));
        assert!(l.retire(0));
        assert!(l.claim(1));
        assert_eq!(l.generation(0), 1);
        assert_eq!(l.generation(1), 1);
    }
    #[test]
    fn abort_does_not_recycle_or_authorize_displacement() {
        let mut l = Lifetime::<2>::new(false);
        assert!(l.claim(0));
        assert!(l.publish(0));
        assert!(l.retire(0));
        assert!(l.claim(1));
        assert!(l.publish(1));
        l.quarantine(1);
        assert!(!l.claim(1));
        assert!(!l.claim(0));
        assert!(l.exhausted());
        assert_eq!(
            l.counts(),
            Counts {
                retired: 1,
                quarantined: 1,
                ..Counts::default()
            }
        );
        // Abandoned, it proves no displacement either.
        let mut l = Lifetime::<2>::new(false);
        assert!(l.claim(0) && l.publish(0) && l.retire(0));
        assert!(l.claim(1) && l.publish(1));
        l.abandon(1);
        assert!(!l.available(0) && l.exhausted());
    }
    #[test]
    fn preparation_cancel_preserves_retirement() {
        let mut l = Lifetime::<2>::new(false);
        assert!(l.claim(0));
        l.cancel(0);
        assert_eq!(l.generation(0), 0);
        assert!(l.claim(0));
        assert!(l.publish(0));
        assert!(l.retire(0));
        assert!(l.claim(1));
        assert!(l.publish(1));
        assert!(l.retire(1));
        assert!(l.claim(0));
        l.cancel(0);
        assert_eq!(l.generation(0), 1);
        assert!(l.claim(0));
    }
    #[test]
    fn publication_is_serialized_and_command_count_is_not_binding_generation() {
        let mut l = Lifetime::<2>::new(false);
        assert!(l.claim(0));
        assert!(l.publish(0));
        assert!(l.claim(1));
        assert!(!l.publish(1));
        l.cancel(1);
        assert!(l.retire(0));
        for n in 1..10000 {
            let k = n % 2;
            assert!(l.claim(k));
            assert!(l.publish(k));
            assert!(l.retire(k));
        }
        assert_eq!(l.generation(0), 1);
        assert_eq!(l.generation(1), 1);
        assert!(l.claim(0));
    }
    #[test]
    fn pipelined_owners_keep_n_minus_one_in_flight() {
        let mut l = Lifetime::<4>::new(true);
        // Fresh owners publish back to back.
        for k in 0..4 {
            assert!(l.claim(k));
            assert!(l.publish(k));
        }
        assert_eq!(l.published(), 4);
        // Out of order retirement is refused.
        assert!(!l.retire(1));
        assert!(l.retire(0));
        // Owner 0 retired but nothing after it has: not displaced yet.
        assert!(!l.claim(0));
        assert!(l.retire(1));
        assert!(l.claim(0)); // displaced by 1
        assert!(!l.claim(1)); // 2 still in flight
        assert!(l.publish(0));
        assert!(l.retire(2));
        assert!(l.claim(1));
        assert!(l.publish(1));
        // Steady state: round robin with up to three in flight.
        let mut next = 2;
        for _ in 0..1000 {
            let oldest = (0..4)
                .filter(|&k| l.units[k].state == State::Published)
                .min_by_key(|&k| l.units[k].publication)
                .unwrap();
            assert!(l.retire(oldest));
            assert!(l.claim(next));
            assert!(l.publish(next));
            assert!(l.published() <= 3);
            next = (next + 1) % 4;
        }
    }
    #[test]
    fn pipelined_newest_retired_owner_is_never_reusable() {
        let mut l = Lifetime::<3>::new(true);
        for k in 0..3 {
            assert!(l.claim(k));
            assert!(l.publish(k));
        }
        for k in 0..3 {
            assert!(l.retire(k));
        }
        assert!(l.available(0) && l.available(1));
        assert!(!l.available(2));
        assert!(l.claim(1));
        // 2 still proves 0 displaced although 1 is being prepared again.
        assert!(l.available(0));
        assert!(!l.available(2));
    }
    #[test]
    fn unordered_reserve_counts_available_across_undisplaced_pipes() {
        let mut l = Lifetime::<6>::new(true).reserve(1);
        // Three independent pipes each hold one undisplaced retired unit (0, 1, 2).
        for p in 0..3u8 {
            let k = p as usize;
            assert!(l.claim(k));
            assert!(l.publish_on(k, p));
            assert!(l.retire(k));
            assert!(!l.available(k));
        }
        // Only units 3, 4, 5 are available. With reserve(1), two may be in flight simultaneously
        // while the third stays available so a full recovery still leaves one claimable unit.
        assert!(l.admits(0));
        assert!(l.claim(3));
        assert!(l.publish_on(3, 1));
        assert!(l.admits(0));
        assert!(l.claim(4));
        assert!(l.publish_on(4, 2));
        // Unit 5 is the single reserved available unit.
        assert!(!l.admits(0));
        l.abandon(3);
        l.abandon(4);
        assert_eq!(l.abandoned_pipes(), (1u32 << 1) | (1u32 << 2));
        // Nothing is in flight, so the reserved unit 5 is admitted to release pipe 1.
        assert!(l.admits(0));
        assert!(l.claim(5));
        assert!(l.publish_on(5, 1));
        assert!(l.retire(5));
        assert_eq!(l.take_released(), 1u64 << 3);
        assert_eq!(l.abandoned_pipes(), 1u32 << 2);
        // Released unit 3 now releases pipe 2.
        assert!(l.admits(0));
        assert!(l.claim(3));
        assert!(l.publish_on(3, 2));
        assert!(l.retire(3));
        assert_eq!(l.take_released(), 1u64 << 4);
        assert_eq!(l.abandoned_pipes(), 0);
    }
    #[test]
    fn two_pipes_retire_out_of_order_and_displace_independently() {
        let mut l = Lifetime::<4>::new(true);
        // Publish unit 0 on pipe 0, then unit 2 on pipe 1.
        assert!(l.claim(0) && l.publish_on(0, 0));
        assert!(l.claim(2) && l.publish_on(2, 1));
        // Pipe 1 finishes ahead of pipe 0: out-of-order retirement across pipes must succeed.
        assert!(l.retire(2));
        // Pipe 1's second publication (unit 3) retires and displaces unit 2 on pipe 1.
        assert!(l.claim(3) && l.publish_on(3, 1));
        assert!(l.retire(3));
        assert!(l.available(2));
        assert!(!l.available(3));
        // Pipe 0's unit 0 now retires: unit 3 (pipe 1, higher publication) must NOT displace it.
        assert!(l.retire(0));
        assert!(!l.available(0));
        // Pipe 0's next publication (unit 1) retires and displaces unit 0 on pipe 0.
        assert!(l.claim(1) && l.publish_on(1, 0));
        assert!(l.retire(1));
        assert!(l.available(0));
        assert!(!l.available(1));
        assert!(!l.available(3));
    }
    #[test]
    fn admissible_matches_admits_across_idle_and_busy_states() {
        let mut l = Lifetime::<6>::new(true).reserve(1);
        // Idle with 6 fresh units: 1st admitted because !busy, then 4 more leaving 1 reserve.
        assert_eq!(l.admissible(), 5);
        assert!(l.claim(0) && l.publish_on(0, 0) && l.retire(0));
        // 1 undisplaced retired + 5 fresh, idle: 4 claims admitted (1 head + 3 folded).
        assert_eq!(l.admissible(), 4);
        assert!(l.admits(0) && l.claim(1));
        assert_eq!(l.admissible(), 3);
        for k in 2..=4 {
            assert!(l.admits(0) && l.claim(k));
        }
        assert_eq!(l.admissible(), 0);
        assert!(!l.admits(0));
        for k in 1..=4 {
            l.cancel(k);
        }
        assert_eq!(l.admissible(), 4);
        // With only 1 available unit and nothing in flight, 1 claim is still admitted for release.
        for k in 1..=4 {
            assert!(l.claim(k) && l.publish_on(k, 0));
            l.abandon(k);
        }
        assert_eq!(l.admissible(), 1);
        assert!(l.admits(0) && l.claim(5));
        assert_eq!(l.admissible(), 0);
        assert!(!l.admits(0));
    }
}
