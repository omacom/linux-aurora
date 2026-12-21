// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Context-local work-state identities. The low six bits address a node;
//! the complete sequence distinguishes its owner until exact retirement.

use core::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use kernel::{prelude::*, sync::Arc};

pub(super) const FREE: u32 = u32::MAX;
pub(super) const STATE_COUNT: usize = 63;
pub(super) const NODE_STRIDE: usize = 0x100;

/// Engines whose admissions take work-state nodes: render (0) and compute (1).
pub(super) const ENGINES: usize = 2;

/// Whether an engine that holds `held` nodes may take one of `free` nodes.
///
/// All engines of one ioctl share its node, and the node returns only once every command of
/// the ioctl has retired. So render admission can keep taking nodes for newer ioctls while
/// their compute commands still wait in the compute queue behind an older ioctl that has no
/// node yet; once render held every node, nothing could retire and both queues stalled. An
/// engine therefore never takes the last free node while it already holds one. The other
/// engine can then always take a node, and an engine refused here waits only for nodes it
/// took itself, for ioctls ahead of its waiting command. Each engine admits a context's
/// ioctls in submission order, so those waits cannot form a cycle.
pub(super) const fn may_take(free: usize, held: u32) -> bool {
    free > 1 || (free == 1 && held == 0)
}

pub(super) struct WorkStates {
    next: AtomicU32,
    live: [AtomicU32; 64],
    /// Nodes taken by each engine's admissions and not yet released.
    held: [AtomicU32; ENGINES],
    /// Indices claimed by every context sharing this one's execution context
    /// (`super::super::exec_share`), whose work keys would otherwise collide.
    claims: Option<Arc<AtomicU64>>,
}
impl WorkStates {
    pub(super) const fn new() -> Self {
        Self {
            // Start at generation 1: macOS 27.0 never uses generation 0 (its words run
            // 0x17c8.. 0x17ea on the J813).
            next: AtomicU32::new(0x40),
            live: [const { AtomicU32::new(FREE) }; 64],
            held: [const { AtomicU32::new(0) }; ENGINES],
            claims: None,
        }
    }
    /// Work states whose indices are unique among `claims`' sharers.
    pub(super) fn shared(claims: Arc<AtomicU64>) -> Self {
        Self { claims: Some(claims), ..Self::new() }
    }
    /// Oldest live word of this context relative to `reference` (signed 32-bit
    /// difference). Because allocations never wrap past `oldest + 64`, every
    /// live word sits strictly in `[reference - 64, reference - 1]`.
    fn oldest_live_any(&self, reference: u32) -> Option<u32> {
        self.live
            .iter()
            .map(|live| live.load(Ordering::Acquire))
            .filter(|&live| live != FREE)
            .min_by_key(|&live| live.wrapping_sub(reference) as i32)
    }
    /// Number of candidate words starting at `next` before wrapping past the
    /// oldest live node (`oldest + 64`). A node that retired behind an older
    /// live node can stay linked on firmware's work list until that older node
    /// drains, so its slot must not be re-initialized while the older node lives.
    fn non_wrapping_limit(&self, next: u32) -> u32 {
        match self.oldest_live_any(next) {
            Some(oldest) => {
                let span = next.wrapping_sub(oldest);
                if span >= 64 {
                    0
                } else {
                    64 - span
                }
            }
            None => 64,
        }
    }
    /// Starting word, non-wrapping candidate bound, and usable free count
    /// before wrapping past the oldest live node.
    fn window(&self) -> (u32, u32, usize) {
        let next = self.next.load(Ordering::Acquire);
        let limit = self.non_wrapping_limit(next);
        if limit == 0 {
            return (next, 0, 0);
        }
        let claims = self
            .claims
            .as_ref()
            .map_or(0u64, |claims| claims.load(Ordering::Acquire));
        let mut free = 0usize;
        for step in 0..limit {
            let word = next.wrapping_add(step);
            let index = (word & 63) as usize;
            if index != STATE_COUNT
                && self.live[index].load(Ordering::Acquire) == FREE
                && claims & (1u64 << index) == 0
            {
                free += 1;
            }
        }
        (next, limit, free)
    }
    /// Usable slots remaining before wrapping past the oldest live node.
    fn window_free(&self) -> usize {
        self.window().2
    }
    pub(super) fn has_headroom(&self, min_free: usize) -> bool {
        self.window_free() > min_free
    }
    /// Takes a node for `engine`, or none when [`may_take`] refuses or the next
    /// slot would wrap past the oldest live node. Callers serialize allocations
    /// of one context; releases may run concurrently.
    pub(super) fn allocate(&self, engine: usize) -> Option<u32> {
        let held = self.held.get(engine)?;
        let (next, limit, free) = self.window();
        if !may_take(free, held.load(Ordering::Acquire)) {
            return None;
        }
        for step in 0..limit {
            let word = next.wrapping_add(step);
            let index = (word & 63) as usize;
            if index != STATE_COUNT
                && self.live[index]
                    .compare_exchange(FREE, word, Ordering::AcqRel, Ordering::Acquire)
                    .is_ok()
            {
                if let Some(claims) = &self.claims {
                    if claims.fetch_or(1 << index, Ordering::AcqRel) & (1 << index) != 0 {
                        self.live[index].store(FREE, Ordering::Release);
                        continue;
                    }
                }
                self.next.store(word.wrapping_add(1), Ordering::Release);
                held.fetch_add(1, Ordering::AcqRel);
                return Some(word);
            }
        }
        None
    }
    pub(super) fn release(&self, word: u32, engine: usize) -> bool {
        let index = (word & 63) as usize;
        let released = index != STATE_COUNT
            && self.live[index]
                .compare_exchange(word, FREE, Ordering::AcqRel, Ordering::Acquire)
                .is_ok();
        if released {
            if let Some(claims) = &self.claims {
                claims.fetch_and(!(1 << index), Ordering::AcqRel);
            }
            if let Some(held) = self.held.get(engine) {
                held.fetch_sub(1, Ordering::AcqRel);
            }
        }
        released
    }
}

/// Maximum number of live ordinals waiting for a work-state node.
pub(super) const ORDER_WINDOW: u64 = 2048;

/// Cap for extra work-state splits inside multi-command ioctls, keeping the upper half of
/// [`ORDER_WINDOW`] permanently reserved for new ioctls.
pub(super) const ORDER_SPLIT_LIMIT: u64 = ORDER_WINDOW / 2;

// A full queue makes its submitter sleep on the budget before the window could make it wait,
// and after a second refuse it (EBUSY, a lost device to Vulkan). Every live ticket is the lease
// of at least one pending command: a split is taken only for a following command. A submission
// is admitted only while its queue holds less than its budget, and each pending command holds at
// least COMMAND_UNITS of it (`queue::budget`). So an admitted submission finds fewer than
// UNITS / COMMAND_UNITS live tickets. An early departure returns its ticket immediately.
const _: () = assert!(
    ORDER_WINDOW
        >= (super::super::queue::budget::UNITS / super::super::queue::budget::COMMAND_UNITS) as u64
);

/// The order in which a context's ioctls take work-state nodes.
///
/// Each engine admits a context's ioctls in submission order, but the engines advance
/// independently: render admission can take nodes for ioctls far ahead of an older ioctl still
/// waiting for its turn on the compute queue. Under deep mixed load (128 compute and 64 render
/// ioctls in flight on one queue) the firmware then stops completing all of the context's work
/// within seconds. Native macOS schedules a queue's command buffers in commit order across
/// engines, at most 36 between scheduling and completion, and the same load runs there without
/// failure.
///
/// So an ioctl takes its node only at its turn, once every older ioctl of its context has taken
/// one or left without one. The firmware sorts a context's nodes by their words and flushes
/// from the head, and a node's word is drawn when the node is taken
/// ([`WorkStates::allocate`]): an ioctl taking its node ahead of an older one would hold a lower
/// word than that ioctl, whose completion stamp would then wait behind a node submitted after
/// it. Taking nodes strictly in turn keeps the words in submission order. Each engine admits
/// from its own scheduler, so the turn costs a scheduler round trip whenever the other engine's
/// ioctl is ready first.
/// Which waiters to wake after [`Order::admit`] or [`Order::leave`] frees a ticket.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub(super) struct OrderWake {
    pub(super) publishers: bool,
    pub(super) submitters: bool,
}

pub(super) struct Order {
    /// The next ordinal to hand out.
    next: u64,
    /// A FIFO of live tickets. Normal admission advances its head in constant time.
    tickets: KVVec<u64>,
    head: usize,
    len: usize,
    /// A scheduler publisher was refused since the head last moved.
    refused: bool,
    /// A submitter hit the full window since a ticket last left.
    submitter_waiting: bool,
}
impl Order {
    pub(super) fn new() -> Result<Self> {
        Ok(Self {
            next: 0,
            tickets: KVVec::from_elem(0, ORDER_WINDOW as usize, GFP_KERNEL)?,
            head: 0,
            len: 0,
            refused: false,
            submitter_waiting: false,
        })
    }
    fn slot(&self, offset: usize) -> usize {
        (self.head + offset) % self.tickets.len()
    }
    /// The ordinal of a new ioctl, in submission order. None while [`ORDER_WINDOW`] ioctls of
    /// the context wait for their nodes; remembers the refusal so the next ticket to leave wakes
    /// blocked submitters.
    pub(super) fn assign(&mut self) -> Option<u64> {
        if self.len == self.tickets.len() {
            self.submitter_waiting = true;
            return None;
        }
        let ordinal = self.next;
        self.next += 1;
        let tail = self.slot(self.len);
        self.tickets[tail] = ordinal;
        self.len += 1;
        Some(ordinal)
    }
    /// The ordinal of an extra work-state split within a multi-command ioctl. None once
    /// [`ORDER_SPLIT_LIMIT`] tickets are live so new ioctls keep full headroom.
    pub(super) fn assign_split(&mut self) -> Option<u64> {
        if self.len >= ORDER_SPLIT_LIMIT as usize { return None }
        self.assign()
    }
    /// Whether the ioctl `ordinal` may take its node now: only at its turn. A refusal is
    /// remembered until the turn next moves, so that move wakes the refused publisher.
    pub(super) fn admits(&mut self, ordinal: u64) -> bool {
        let admits = self.len != 0 && self.tickets[self.head] == ordinal;
        self.refused |= !admits;
        admits
    }
    /// The ioctl `ordinal` took its node at its turn. Returns which waiters may now retry.
    pub(super) fn admit(&mut self, ordinal: u64) -> OrderWake {
        if self.len == 0 || self.tickets[self.head] != ordinal {
            return OrderWake::default();
        }
        self.head = self.slot(1);
        self.len -= 1;
        OrderWake {
            publishers: core::mem::take(&mut self.refused),
            submitters: core::mem::take(&mut self.submitter_waiting),
        }
    }
    /// The ioctl `ordinal` left without taking a node (it failed or was cancelled first).
    /// Returns which waiters may now retry: its ticket frees a slot at once, but only the head
    /// leaving moves the turn.
    pub(super) fn leave(&mut self, ordinal: u64) -> OrderWake {
        if self.len == 0 || ordinal < self.tickets[self.head] { return OrderWake::default() }
        if self.tickets[self.head] == ordinal { return self.admit(ordinal) }
        // Cancellation can remove a ticket anywhere. Compact only its younger
        // neighbors, preserving their admission order across ring wraparound.
        for offset in (1..self.len).rev() {
            let index = self.slot(offset);
            if self.tickets[index] == ordinal {
                for pos in offset..self.len - 1 {
                    let dest = self.slot(pos);
                    self.tickets[dest] = self.tickets[self.slot(pos + 1)];
                }
                self.len -= 1;
                return OrderWake {
                    publishers: false,
                    submitters: core::mem::take(&mut self.submitter_waiting),
                };
            }
        }
        OrderWake::default()
    }
}

/// Two stable logical ordinals (render channels), independent of physical pair numbering. A
/// context's render work can move between physical pairs (sibling pairs, lending, relocation,
/// QID recycling), so a channel is rebound to a new pair once every publication this context
/// made through it has retired. A context's channel counts its passes up for the whole
/// process, so a rebound channel continues its pass sequence.
pub(super) struct RenderSlots {
    pairs: [Option<u8>; 2],
    origins: [Option<u64>; 2],
    /// Pass of the channel's last publication on its previous pair.
    bases: [u8; 2],
    /// QIDs and visibility target (ordinal + 1) of the last publication made through each
    /// channel.
    last: [Option<([u8; 2], u64)>; 2],
    /// Recency of each channel's last publication.
    used: [u64; 2],
    epoch: u64,
}
/// Whether channel `index` may serve a pair whose queue records carry `required`.
fn allows(required: Option<u32>, index: usize) -> bool {
    required.is_none_or(|slot| slot as usize == index)
}

impl RenderSlots {
    pub(super) const fn new() -> Self {
        Self {
            pairs: [None; 2],
            origins: [None; 2],
            bases: [0; 2],
            last: [None; 2],
            used: [0; 2],
            epoch: 0,
        }
    }
    fn get(&mut self, pair: u8, required: Option<u32>) -> Option<u32> {
        if let Some(index) = self.pairs.iter().position(|value| *value == Some(pair)) {
            return Some(index as u32);
        }
        let index = (0..2).find(|&index| allows(required, index) && self.pairs[index].is_none())?;
        self.pairs[index] = Some(pair);
        Some(index as u32)
    }
    /// The channel of `pair`, rebinding the least recently used channel whose publications
    /// have all retired (`retired(qids, ordinal)`) when both are bound to other pairs. With
    /// `required`, the channel the pair's queue records already carry, only that channel may
    /// bind to it. `None`: no channel can move yet.
    pub(super) fn bind(
        &mut self,
        pair: u8,
        required: Option<u32>,
        retired: impl Fn([u8; 2], u64) -> bool,
    ) -> Option<(u32, Option<u8>)> {
        if let Some(index) = self.get(pair, required) {
            return Some((index, None));
        }
        let index = (0..2)
            .filter(|&index| allows(required, index))
            .filter(|index| self.last[*index].is_none_or(|(qids, ordinal)| retired(qids, ordinal)))
            .min_by_key(|index| self.used[*index])?;
        let previous = self.pairs[index];
        // `last` holds the ordinal after the last publication (its visibility target), so that
        // publication's pass is base + (next - origin).
        if let (Some(origin), Some((_, next))) = (self.origins[index], self.last[index]) {
            self.bases[index] = self.bases[index].wrapping_add(next.wrapping_sub(origin) as u8);
        }
        self.pairs[index] = Some(pair);
        self.origins[index] = None;
        self.last[index] = None;
        Some((index as u32, previous))
    }
    pub(super) fn payload(&mut self, pair: u8, ordinal: u64) -> Option<u8> {
        let index = self.pairs.iter().position(|value| *value == Some(pair))?;
        let origin = *self.origins[index].get_or_insert(ordinal);
        Some(self.bases[index].wrapping_add(ordinal.checked_sub(origin)?.wrapping_add(1) as u8))
    }
    /// Records a publication that reached firmware through `pair`'s channel.
    pub(super) fn published(&mut self, pair: u8, qids: [u8; 2], ordinal: u64) -> bool {
        let Some(index) = self.pairs.iter().position(|value| *value == Some(pair)) else {
            return false;
        };
        self.epoch = self.epoch.wrapping_add(1);
        self.used[index] = self.epoch;
        self.last[index] = Some((qids, ordinal));
        true
    }
}

impl WorkStates {
    /// The oldest node in use that the firmware lists ahead of `word`: a live word older than
    /// it by the signed 32-bit difference the firmware sorts by. Its ioctl was submitted
    /// earlier ([`Order`]), and until that node drains the firmware withholds every stamp of
    /// `word`'s node behind it.
    pub(super) fn older_live(&self, word: u32) -> Option<u32> {
        self.live
            .iter()
            .map(|live| live.load(Ordering::Acquire))
            .filter(|&live| live != FREE && (live.wrapping_sub(word) as i32) < 0)
            .min_by_key(|&live| live.wrapping_sub(word) as i32)
    }

    pub(super) fn used(&self) -> usize {
        if let Some(claims) = &self.claims {
            return claims.load(Ordering::Acquire).count_ones() as usize;
        }
        self.live.iter().filter(|word| word.load(Ordering::Acquire) != FREE).count()
    }
}
impl RenderSlots {
    pub(super) fn used(&self) -> usize { self.pairs.iter().flatten().count() }
}

#[kunit_tests(asahi_g17_work_states)]
mod tests {
    use super::*;

    #[test]
    fn last_node_stays_with_an_engine_holding_none() {
        assert!(!may_take(0, 0));
        assert!(may_take(1, 0));
        assert!(!may_take(1, 3));
        assert!(may_take(2, 3));
    }

    #[test]
    fn render_cannot_starve_compute_of_a_node() {
        let states = WorkStates::new();
        let mut render = KVec::new();
        while let Some(word) = states.allocate(0) {
            render.push(word, GFP_KERNEL).unwrap();
        }
        // Render stops one short; compute takes the last node, then nothing is left.
        assert_eq!(render.len(), STATE_COUNT - 1);
        let compute = states.allocate(1).unwrap();
        assert_eq!(states.used(), STATE_COUNT);
        assert!(states.allocate(0).is_none());
        assert!(states.allocate(1).is_none());
        // Releasing the newest node behind an older live render node must not
        // wrap past the oldest live node; releasing the oldest node opens one
        // slot, which goes only to the engine holding none.
        assert!(states.release(compute, 1));
        assert!(states.allocate(0).is_none());
        assert!(states.allocate(1).is_none());
        assert!(states.release(render.remove(0).unwrap(), 0));
        assert!(states.allocate(0).is_none());
        let compute = states.allocate(1).unwrap();
        // With both engines holding nodes, a lone free node waits for one of their returns.
        assert!(states.release(render.remove(0).unwrap(), 0));
        assert!(states.allocate(0).is_none());
        assert!(states.allocate(1).is_none());
        // Two free nodes: render may take one again, never the last.
        assert!(states.release(render.remove(0).unwrap(), 0));
        assert!(states.allocate(0).is_some());
        assert!(states.allocate(0).is_none());
        assert!(states.release(compute, 1));
        assert!(states.allocate(1).is_some());
    }

    #[test]
    fn node_allocation_does_not_wrap_past_oldest_live_node() {
        let states = WorkStates::new();
        // Render holds the oldest slot; compute completes and releases the next
        // slot behind it while 61 newer slots allocate and retire.
        let oldest = states.allocate(0).unwrap();
        let retired_behind = states.allocate(1).unwrap();
        assert!(states.release(retired_behind, 1));
        for _ in 2..STATE_COUNT {
            let word = states.allocate(1).unwrap();
            assert!(states.release(word, 1));
        }
        // Only `oldest` is live, yet every remaining slot would wrap past it
        // and risk re-initializing `retired_behind` while firmware still links it.
        assert_eq!(states.used(), 1);
        assert!(!states.has_headroom(0));
        assert!(states.allocate(1).is_none());
        assert!(states.allocate(0).is_none());
        // Releasing `oldest` clears the head of the window and reopens all slots.
        assert!(states.release(oldest, 0));
        assert!(states.has_headroom(STATE_COUNT - 1));
        let next_zero = states.allocate(1).unwrap();
        let next_one = states.allocate(1).unwrap();
        assert_eq!(next_zero & 63, oldest & 63);
        assert_eq!(next_one & 63, retired_behind & 63);
        assert_eq!(next_zero, oldest.wrapping_add(64));
        assert_eq!(next_one, retired_behind.wrapping_add(64));
    }

    #[test]
    fn ioctls_take_nodes_only_at_their_turn() {
        let mut order = Order::new().unwrap();
        let ordinals: [u64; 4] = core::array::from_fn(|_| order.assign().unwrap());
        // Only the oldest waiting ioctl may take its node; the others are refused.
        for &ordinal in &ordinals[1..] {
            assert!(!order.admits(ordinal));
        }
        assert!(order.admits(ordinals[0]));
        // Its admission moves the turn and wakes the refused.
        assert_eq!(order.admit(ordinals[0]), OrderWake { publishers: true, submitters: false });
        assert!(order.admits(ordinals[1]));
        // Nobody was refused since, so the next admission wakes nobody.
        assert_eq!(order.admit(ordinals[1]), OrderWake::default());
        assert!(!order.admits(ordinals[3]));
        assert!(order.admits(ordinals[2]));
        assert_eq!(order.admit(ordinals[2]), OrderWake { publishers: true, submitters: false });
        assert!(order.admits(ordinals[3]));
    }

    #[test]
    fn ioctls_leaving_without_a_node_pass_the_turn() {
        let mut order = Order::new().unwrap();
        let (a, b, c, d) = (
            order.assign().unwrap(),
            order.assign().unwrap(),
            order.assign().unwrap(),
            order.assign().unwrap(),
        );
        // b and c fail before their turn; while a waits, d waits too.
        assert_eq!(order.leave(b), OrderWake::default());
        assert_eq!(order.leave(c), OrderWake::default());
        assert!(!order.admits(d));
        // Once a takes its node, the turn passes b and c as well, and the refused one may retry.
        assert_eq!(order.admit(a), OrderWake { publishers: true, submitters: false });
        assert!(order.admits(d));
        // An ordinal already passed leaves without effect.
        assert_eq!(order.leave(a), OrderWake::default());
    }

    #[test]
    fn no_ioctl_is_ordered_past_the_window() {
        let mut order = Order::new().unwrap();
        let first = order.assign().unwrap();
        let mut last = first;
        for _ in 1..ORDER_WINDOW {
            last = order.assign().unwrap();
        }
        assert!(order.assign().is_none());
        // A younger ioctl leaving frees its ticket at once and wakes the submitter that found the
        // window full.
        assert_eq!(order.leave(last), OrderWake { publishers: false, submitters: true });
        // Keep the oldest blocked while more than a whole window of younger ioctls leave.
        for _ in 0..ORDER_WINDOW + 1 {
            let replacement = order.assign().unwrap();
            assert_eq!(order.leave(replacement), OrderWake::default());
        }
        // Full again: the oldest taking its node wakes the refused submitter, not a publisher.
        order.assign().unwrap();
        assert!(order.assign().is_none());
        assert!(order.admits(first));
        assert_eq!(order.admit(first), OrderWake { publishers: false, submitters: true });
        assert!(order.assign().is_some());
    }

    #[test]
    fn an_admitted_submission_always_finds_room_in_the_window() {
        use crate::g17::queue::budget::{Budget, COMMAND_UNITS};
        // Behind an oldest ordinal that never takes its node, submissions arrive while the queue
        // has budget left: first 64-command ones that split as often as they may (each split
        // carries a command), then single-command ones, which take the most ordinals for their
        // units. Each is admitted whole and charges its commands. The window must take every
        // admitted one; the next sleeps on the budget.
        let budget = Budget::new().unwrap();
        let mut order = Order::new().unwrap();
        let mut charges = KVec::new();
        let mut submissions = 0u32;
        let mut refused = 0u32;
        while !budget.full() {
            if order.assign().is_none() {
                refused += 1;
                break;
            }
            let commands = if submissions < 8 { 64 } else { 1 };
            for command in 0..commands {
                if command > 0 {
                    let _ = order.assign_split();
                }
                charges.push(budget.charge(COMMAND_UNITS), GFP_KERNEL).unwrap();
            }
            submissions += 1;
        }
        assert_eq!(refused, 0);
        assert!(budget.full());
    }

    #[test]
    fn split_ordinals_reserve_half_the_window_for_new_ioctls() {
        let mut order = Order::new().unwrap();
        for _ in 0..ORDER_SPLIT_LIMIT {
            assert!(order.assign_split().is_some());
        }
        assert!(order.assign_split().is_none());
        for _ in ORDER_SPLIT_LIMIT..ORDER_WINDOW {
            assert!(order.assign().is_some());
        }
        assert!(order.assign().is_none());
    }

    #[test]
    fn single_engine_admission_wakes_nobody() {
        let mut order = Order::new().unwrap();
        for _ in 0..24 {
            let ordinal = order.assign().unwrap();
            assert!(order.admits(ordinal));
            assert_eq!(order.admit(ordinal), OrderWake::default());
        }
    }

    #[test]
    fn a_pair_takes_only_the_channel_its_records_carry() {
        let retired = |_: [u8; 2], _: u64| true;
        let mut slots = RenderSlots::new();
        // A pair whose records carry channel 1 takes it although channel 0 is free.
        assert_eq!(slots.bind(5, Some(1), retired), Some((1, None)));
        assert_eq!(slots.bind(6, None, retired), Some((0, None)));
        assert!(slots.published(5, [10, 11], 1));
        assert!(slots.published(6, [12, 13], 2));
        // A third pair takes the least recently used retired channel.
        assert_eq!(slots.bind(7, None, retired), Some((1, Some(5))));
        assert!(slots.published(7, [14, 15], 3));
        // Pair 5's records carry channel 1: while pair 7's publications run it waits, although
        // channel 0 has retired, and it takes channel 1 once they retire.
        let running = |qids: [u8; 2], _: u64| qids != [14, 15];
        assert_eq!(slots.bind(5, Some(1), running), None);
        assert_eq!(slots.bind(5, Some(1), retired), Some((1, Some(7))));
        // Unconstrained, the same move takes the least recently used retired channel.
        assert_eq!(slots.bind(7, None, running), Some((0, Some(6))));
    }

    #[test]
    fn releases_return_nodes_to_their_engine() {
        let states = WorkStates::new();
        let word = states.allocate(1).unwrap();
        assert!(states.release(word, 1));
        assert!(!states.release(word, 1));
        assert_eq!(states.used(), 0);
        assert_eq!(states.held[1].load(Ordering::Acquire), 0);
        // An engine outside the table takes nothing.
        assert!(states.allocate(ENGINES).is_none());
    }
}
