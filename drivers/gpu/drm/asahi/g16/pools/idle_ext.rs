// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! When a VM that gave its demand-grown render memory back may have it again (pure functions).
//!
//! A tier is unmapped only after the VM has rendered without it ([`super::Pools`] and
//! [`super::super::slots::Slots::release_idle_passes`]). A desktop shell that wakes for a frame or
//! two overlaps those renders, which alone makes it grow, so without a hold ([`Hold`]) it would
//! take the memory back each time. A VM that keeps rendering does get it back, from a worker
//! ([`Grow`]): mapping this much takes longer than a frame, so no submit waits for it.

/// Keeps a VM from growing for its first `N` renders after an idle time. Not active by default.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq)]
pub(crate) struct Hold<const N: u32>(u32);

/// Holds the pass slots at the base ones: a frame or two of a desktop shell.
pub(crate) type SlotHold = Hold<8>;
/// Holds the PB heap at its base size: about half a second of two-pass frames.
pub(crate) type HeapHold = Hold<64>;

impl<const N: u32> Hold<N> {
    /// The idle VM let go of its grown memory.
    pub(crate) fn start(&mut self) {
        self.0 = N;
    }
    /// The VM submits `count` renders, the first after an idle time if `idle`.
    pub(crate) fn note_renders(&mut self, count: u32, idle: bool) {
        if idle && self.active() {
            self.start();
        }
        self.0 = self.0.saturating_sub(count);
    }
    /// Whether the VM must not grow yet.
    pub(crate) fn active(&self) -> bool {
        self.0 != 0
    }
}

/// How long a VM waits after the memory was refused before it tries again.
const RETRY_NS: u64 = 1_000_000_000;

/// The kinds of demand-grown memory, as indices of [`Grow::want`].
pub(crate) const SLOTS: usize = 0;
pub(crate) const HEAP: usize = 1;

/// The worker that grows a VM again. Every call is made under the lock the tiers are kept under.
#[derive(Copy, Clone, Debug, Default)]
pub(crate) struct Grow {
    /// The VM gave memory back once, so from now on it grows in the worker.
    background: bool,
    running: bool,
    /// How many tiers of each kind the VM wants.
    want: [usize; 2],
    /// Nothing is started before this time.
    retry_ns: u64,
}

impl Grow {
    /// The idle VM let go of its grown memory.
    pub(crate) fn gave_back(&mut self) {
        self.background = true;
        self.cancel();
    }
    /// Whether the VM grows in the worker, and not in its submits.
    pub(crate) fn background(&self) -> bool {
        self.background
    }
    pub(crate) fn running(&self) -> bool {
        self.running
    }
    /// The VM wants `tiers` tiers of `kind`.
    pub(crate) fn want(&mut self, kind: usize, tiers: usize) {
        self.want[kind] = self.want[kind].max(tiers);
    }
    /// The VM wants nothing any more. A worker drops what it is building.
    pub(crate) fn cancel(&mut self) {
        self.want = [0; 2];
    }
    /// The tier to add next to a VM with `backed` tiers of each kind, as its kind and index.
    /// Pass slots come first: the heap grows only with them.
    pub(crate) fn next(&self, backed: [usize; 2]) -> Option<(usize, usize)> {
        [SLOTS, HEAP]
            .into_iter()
            .find(|&kind| backed[kind] < self.want[kind])
            .map(|kind| (kind, backed[kind]))
    }
    /// Whether the caller has to start the worker, which is taken to run from here on.
    pub(crate) fn start(&mut self, backed: [usize; 2], now: u64) -> bool {
        if self.running || self.next(backed).is_none() {
            return false;
        }
        if now < self.retry_ns {
            self.cancel();
            return false;
        }
        self.running = true;
        true
    }
    /// A tier could not be had.
    pub(crate) fn refused(&mut self, now: u64) {
        self.cancel();
        self.retry_ns = now.saturating_add(RETRY_NS);
    }
    /// The worker ends, or could not be started.
    pub(crate) fn stopped(&mut self) {
        self.running = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_new_vm_is_not_held() {
        let mut hold = HeapHold::default();
        assert!(!hold.active());
        hold.note_renders(1, false);
        hold.note_renders(1, true);
        assert!(!hold.active());
        assert!(!Grow::default().background());
    }

    #[test]
    fn a_busy_vm_gets_its_heap_back() {
        let mut hold = HeapHold::default();
        hold.start();
        hold.note_renders(1, true);
        for _ in 0..64 - 2 {
            hold.note_renders(1, false);
        }
        assert!(hold.active());
        hold.note_renders(1, false);
        assert!(!hold.active());
        hold.start();
        hold.note_renders(u32::MAX, false);
        assert!(!hold.active());
    }

    #[test]
    fn short_wakeups_stay_held() {
        let (mut heap, mut slots) = (HeapHold::default(), SlotHold::default());
        heap.start();
        slots.start();
        for _ in 0..1000 {
            for idle in [true, false] {
                heap.note_renders(2, idle);
                slots.note_renders(2, idle);
            }
            assert!(heap.active() && slots.active());
        }
    }

    #[test]
    fn one_worker_grows_all_a_vm_wants() {
        let mut grow = Grow::default();
        grow.gave_back();
        assert!(!grow.start([0, 0], 1), "nothing wanted");
        grow.want(SLOTS, 2);
        grow.want(SLOTS, 1);
        assert!(grow.start([0, 0], 1));
        assert!(!grow.start([0, 0], 1), "one worker per VM");
        assert_eq!(grow.next([0, 0]), Some((SLOTS, 0)));
        // Wanted while it runs: the same worker gets to it, the slots first.
        grow.want(HEAP, 1);
        grow.want(SLOTS, 3);
        assert_eq!(grow.next([1, 0]), Some((SLOTS, 1)));
        assert_eq!(grow.next([3, 0]), Some((HEAP, 0)));
        assert_eq!(grow.next([3, 1]), None);
        grow.stopped();
        assert!(!grow.start([3, 1], 2));
        // A tier it keeps (or got elsewhere) is not built again.
        grow.want(SLOTS, 4);
        assert!(grow.start([3, 1], 2));
        assert_eq!(grow.next([3, 1]), Some((SLOTS, 3)));
    }

    #[test]
    fn going_idle_drops_what_is_being_built() {
        let mut grow = Grow::default();
        grow.gave_back();
        grow.want(SLOTS, 1);
        assert!(grow.start([0, 0], 1));
        grow.gave_back();
        assert!(grow.background() && grow.running());
        assert_eq!(grow.next([0, 0]), None);
        // It renders again before that worker has ended.
        grow.want(SLOTS, 1);
        assert!(!grow.start([0, 0], 2));
        assert_eq!(grow.next([0, 0]), Some((SLOTS, 0)));
    }

    #[test]
    fn a_refusal_is_not_repeated_at_once() {
        let mut grow = Grow::default();
        grow.gave_back();
        grow.want(SLOTS, 2);
        assert!(grow.start([0, 0], 10));
        grow.refused(10);
        assert_eq!(grow.next([0, 0]), None);
        grow.stopped();
        grow.want(SLOTS, 2);
        assert!(!grow.start([0, 0], 10 + RETRY_NS - 1));
        grow.want(SLOTS, 1);
        assert!(grow.start([0, 0], 10 + RETRY_NS));
    }
}
