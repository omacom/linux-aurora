// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Collapse a logical prefix to its newest still-live firmware kick per QID.

use core::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use super::{
    fw::kick::{KickDependency, KICK_BARRIERS_MAX},
    job::Order,
};
use kernel::prelude::*;

/// A failed producer does not establish a fault in its consumer's VM.
#[cfg(CONFIG_DRM_ASAHI_G15)]
pub(crate) fn inherited_error(error: Error) -> Error {
    if error == EIO || error == ENODEV || error == ETIMEDOUT {
        ECANCELED
    } else {
        error
    }
}

/// What a G17 consumer of a failed producer fails with, whatever the producer failed with: its
/// client does not see a cancellation as a lost device. A producer a recovery dropped fails with
/// ENODATA, and passing that on made every consumer of the producer's buffers lose its device too.
pub(crate) const PRODUCER_FAILED: Error = ECANCELED;

/// A replay's original host inputs must still be signalled. Treat an unmet
/// input as a failed replay, never as a wait under the device mutex.
pub(crate) fn replay_status(status: i32) -> Result {
    if status == 0 { Err(EBUSY) }
    else if status < 0 { Err(PRODUCER_FAILED) }
    else { Ok(()) }
}

/// Whether a failed command may still run or write: it holds its VM pin until it has physically
/// retired, or was never published.
pub(crate) trait Retention {
    fn retained(&self) -> bool;
}

/// The failed ordinals of one engine that later commands must not bypass. A command whose prefix
/// covers one is cancelled, so none runs before a failed producer the firmware may still replay.
/// Once that producer has retired nothing of it can run or write any more, so it stops counting:
/// otherwise one cancelled command cancelled every later command of its queue for good.
pub(crate) struct FailureRecord<T> {
    retained: KVec<(u64, T)>,
    /// A failure that could not be tracked: it keeps cancelling for good, as all failures once did.
    untracked: Option<(u64, T)>,
}

impl<T: Retention + Clone> FailureRecord<T> {
    pub(crate) const fn new() -> Self {
        Self { retained: KVec::new(), untracked: None }
    }

    /// A finished frontier entry, at pruning.
    pub(crate) fn note(&mut self, sequence: u64, status: i32, entry: &T) {
        if status >= 0 || !entry.retained() {
            return;
        }
        if self.retained.push((sequence, entry.clone()), GFP_KERNEL).is_err()
            && self.untracked.as_ref().is_none_or(|(first, _)| sequence < *first)
        {
            self.untracked = Some((sequence, entry.clone()));
        }
    }

    /// The earliest failure later prefixes must not bypass.
    pub(crate) fn earliest(&mut self) -> Option<(u64, &T)> {
        self.retained.retain(|(_, entry)| entry.retained());
        Iterator::chain(self.retained.iter(), self.untracked.iter())
            .min_by_key(|(sequence, _)| *sequence)
            .map(|(sequence, entry)| (*sequence, entry))
    }
}

/// One engine's command failures on one queue, kept while a consumer that covered the failed
/// command may still check it. A consumer used to keep one completed fence per unfinished producer
/// of the other engine it covered, only to fail when one of them failed. It now notes `since` (see
/// [`Self::since`]) before it reads its producers' statuses, and its prefix, and fails when a
/// failure past `since` is within the prefix ([`Self::failed`]).
///
/// A failure is entered before the failed command's fence signals ([`Self::begin`]) and marked done
/// after it ([`Self::end`]): a check that would find the fence failed finds the entry, and `since`
/// stays below an entry still in flight, whose fence a consumer may yet read as unfinished.
#[pin_data]
pub(crate) struct FailureLog {
    /// Monotonic failure count mirrored from `LogState::count` so healthy queues skip the lock.
    count: AtomicU64,
    /// Mirrors whether `LogState::entries` or `LogState::lost` is non-empty for lock-free `trim`.
    has_entries: AtomicBool,
    #[pin]
    state: kernel::sync::Mutex<LogState>,
}

#[derive(Default)]
struct LogState {
    /// Failures entered so far.
    count: u64,
    /// `(count after it, sequence, done)` of the failures a consumer may still need, oldest first.
    entries: KVVec<(u64, u64, bool)>,
    /// The count after the latest failure that could not be entered. A consumer whose `since` is
    /// below it fails, as it may have missed that failure.
    lost: Option<u64>,
    /// How many failures that could not be entered are still in flight, and the count after the
    /// first of them: `since` stays below it, as below an entry in flight.
    lost_open: (usize, u64),
}

impl FailureLog {
    pub(crate) fn new() -> Result<kernel::sync::Arc<Self>> {
        kernel::sync::Arc::pin_init(
            pin_init!(Self {
                count: AtomicU64::new(0),
                has_entries: AtomicBool::new(false),
                state <- kernel::new_mutex!(LogState::default(), "g17::FailureLog"),
            }),
            GFP_KERNEL,
        )
    }

    /// A consumer's `since`: every failure entered up to it has signalled its fence, so a
    /// consumer that reads its producers' statuses after this finds those failed; failures past
    /// it count through the log.
    pub(crate) fn since(&self) -> u64 {
        if self.count.load(Ordering::Acquire) == 0 {
            return 0;
        }
        let state = self.state.lock();
        let entry = state.entries.iter().find(|&&(_, _, done)| !done).map(|&(count, _, _)| count);
        let lost = (state.lost_open.0 > 0).then_some(state.lost_open.1);
        [entry, lost].into_iter().flatten().min().map_or(state.count, |count| count - 1)
    }

    /// The command `sequence` of this engine failed: called before its fence signals, and
    /// [`Self::end`] with the returned count after it. Takes no memory reclaim may wait for.
    pub(crate) fn begin(&self, sequence: u64) -> u64 {
        self.begin_with(sequence, |entries, entry| entries.push(entry, GFP_NOWAIT).is_ok())
    }

    fn begin_with(
        &self,
        sequence: u64,
        enter: impl FnOnce(&mut KVVec<(u64, u64, bool)>, (u64, u64, bool)) -> bool,
    ) -> u64 {
        let mut state = self.state.lock();
        state.count += 1;
        let count = state.count;
        self.has_entries.store(true, Ordering::Release);
        self.count.store(count, Ordering::Release);
        if !enter(&mut state.entries, (count, sequence, false)) {
            state.lost = Some(count);
            if state.lost_open.0 == 0 {
                state.lost_open.1 = count;
            }
            state.lost_open.0 += 1;
        }
        count
    }

    /// The failure entered as `count` has signalled its fence.
    pub(crate) fn end(&self, count: u64) {
        let mut state = self.state.lock();
        match state.entries.iter_mut().find(|entry| entry.0 == count) {
            Some(entry) => entry.2 = true,
            // Not entered: entries in flight are never trimmed.
            None => state.lost_open.0 -= 1,
        }
    }

    /// Whether a command of this engine within `prefix` failed after `since`.
    pub(crate) fn failed(&self, since: u64, prefix: Option<u64>) -> bool {
        if self.count.load(Ordering::Acquire) <= since {
            return false;
        }
        let state = self.state.lock();
        (prefix.is_some() && state.lost.is_some_and(|lost| lost > since))
            || state.entries.iter().any(|&(count, sequence, _)| {
                count > since && Order::contains(prefix, sequence)
            })
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn len(&self) -> usize {
        self.state.lock().entries.len()
    }

    /// Keeps only the failures a consumer may still check, and those still in flight.
    /// `consumers` are the `(since, prefix)` of the unfinished commands of the other engine, in
    /// the order they were accepted (so `since` does not decrease). A done failure is kept while
    /// one of them has a smaller `since` and covers its sequence. Each kept done failure then
    /// stands for at least one (consumer, producer) pair that used to hold a completed fence, so
    /// the log never holds more than those fences did, plus the failures in flight.
    pub(crate) fn trim(&self, consumers: impl Iterator<Item = (u64, Option<u64>)>) {
        if !self.has_entries.load(Ordering::Acquire) {
            return;
        }
        let mut guard = self.state.lock();
        let state = &mut *guard;
        if state.entries.is_empty() && state.lost.is_none() {
            self.has_entries.store(false, Ordering::Release);
            return;
        }
        let mut consumers = consumers.peekable();
        // The furthest prefix among the consumers whose `since` is below `count`.
        let mut reach: Option<u64> = None;
        let mut reach_below = |count: u64| {
            while let Some(&(since, prefix)) = consumers.peek() {
                if since >= count {
                    break;
                }
                reach = reach.max(prefix);
                consumers.next();
            }
            reach
        };
        state.entries.retain(|&mut (count, sequence, done)| {
            !done || Order::contains(reach_below(count), sequence)
        });
        if let Some(lost) = state.lost {
            if state.lost_open.0 == 0 && reach_below(lost).is_none() {
                state.lost = None;
            }
        }
        if state.entries.is_empty() && state.lost.is_none() {
            self.has_entries.store(false, Ordering::Release);
        }
    }
}

pub(crate) struct Frontier {
    dependencies: [KickDependency; KICK_BARRIERS_MAX],
    sequences: [u64; KICK_BARRIERS_MAX],
    count: usize,
}

impl Frontier {
    pub(crate) const fn new() -> Self {
        Self {
            dependencies: [KickDependency::ZERO; KICK_BARRIERS_MAX],
            sequences: [0; KICK_BARRIERS_MAX],
            count: 0,
        }
    }

    pub(crate) fn as_slice(&self) -> &[KickDependency] {
        &self.dependencies[..self.count]
    }

    /// Each QID's implicit parent supplies transitive ordering. Choose its newest
    /// logical sequence rather than comparing wrapped firmware timestamps.
    pub(crate) fn insert(&mut self, sequence: u64, dependency: KickDependency) -> Result {
        if let Some(index) = self
            .as_slice()
            .iter()
            .position(|prior| prior.qid() == dependency.qid())
        {
            if sequence > self.sequences[index] {
                self.dependencies[index] = dependency;
                self.sequences[index] = sequence;
            }
            return Ok(());
        }
        if self.count == KICK_BARRIERS_MAX {
            return Err(EIO);
        }
        self.dependencies[self.count] = dependency;
        self.sequences[self.count] = sequence;
        self.count += 1;
        Ok(())
    }

    /// Merges `dependency` into the frontier using modular 40-bit kick timestamp order on a
    /// matching QID, for callers combining dependencies from incompatible logical sequence spaces
    /// (for example, same-queue prefixes and cross-queue firmware input sources).
    pub(crate) fn insert_kick_order(&mut self, dependency: KickDependency) -> Result {
        if let Some(index) = self
            .as_slice()
            .iter()
            .position(|prior| prior.qid() == dependency.qid())
        {
            if dependency
                .timestamp()
                .is_later_than(self.dependencies[index].timestamp())
            {
                self.dependencies[index] = dependency;
                self.sequences[index] = 0;
            }
            return Ok(());
        }
        if self.count == KICK_BARRIERS_MAX {
            return Err(EIO);
        }
        self.dependencies[self.count] = dependency;
        self.sequences[self.count] = 0;
        self.count += 1;
        Ok(())
    }

    /// The caller has matched the logical owner and VM. Check every covered
    /// predecessor for failure, including one a newer kick would subsume.
    pub(crate) fn include(
        &mut self,
        prefix: Option<u64>,
        sequence: u64,
        status: i32,
        word: u64,
    ) -> Result {
        if !Order::contains(prefix, sequence) {
            return Ok(());
        }
        if status < 0 {
            return Err(ECANCELED);
        }
        if status > 0 {
            return Ok(());
        }
        let dependency = KickDependency::from_word(word).ok_or(EIO)?;
        self.insert(sequence, dependency)
    }
}

/// How a fence orders against an earlier-held one ([`FenceOrder::order`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum FenceOrdering {
    /// Same context, and it signals after the held one.
    Later,
    /// Same context, and it signals no later.
    NotLater,
    /// Another context: neither stands for the other.
    OtherContext,
}

/// A fence that can be ordered against another, as `dma_fence_is_later()` on a shared context.
pub(crate) trait FenceOrder {
    fn order(&self, earlier: &Self) -> FenceOrdering;
}

/// What a consumer's scheduler job must wait for from the scheduled fences of the unfinished
/// producers of the other engine that firmware orders it after.
///
/// The scheduled fences all come from that engine's one drm_sched entity, so they share a fence
/// context and the latest stands for every earlier one: drm_sched_job_add_dependency() and
/// dma_fence_unwrap_merge() would keep only it anyway, after comparing every pair of them. The
/// latest is kept by comparison, so the order producers come in does not matter, and a scheduled
/// fence of another context is waited for instead of dropped.
#[cfg(CONFIG_KUNIT)]
pub(crate) struct ProducerWaits<'a, F> {
    latest_scheduled: Option<&'a F>,
}

#[cfg(CONFIG_KUNIT)]
impl<'a, F: FenceOrder> ProducerWaits<'a, F> {
    pub(crate) const fn new() -> Self {
        Self { latest_scheduled: None }
    }

    /// The next producer's scheduled fence: `wait` gets a held one of another context.
    pub(crate) fn producer(
        &mut self,
        scheduled: &'a F,
        wait: impl FnOnce(&'a F) -> Result,
    ) -> Result {
        match self.latest_scheduled {
            Some(held) => match scheduled.order(held) {
                FenceOrdering::Later => self.latest_scheduled = Some(scheduled),
                FenceOrdering::NotLater => {}
                FenceOrdering::OtherContext => {
                    wait(held)?;
                    self.latest_scheduled = Some(scheduled);
                }
            },
            None => self.latest_scheduled = Some(scheduled),
        }
        Ok(())
    }

    /// After the last producer: `wait` gets the latest scheduled fence, if there was a producer.
    pub(crate) fn finish(self, wait: impl FnOnce(&'a F) -> Result) -> Result {
        self.latest_scheduled.map_or(Ok(()), wait)
    }
}

#[kunit_tests(asahi_g17_dependency)]
mod tests {
    use super::*;

    #[test]
    fn a_producer_failing_after_acceptance_fails_its_consumer() {
        let log = FailureLog::new().unwrap();
        let since = log.since();
        let entered = log.begin(5);
        // In flight: a check already finds it, and no later `since` passes it.
        assert!(log.failed(since, Some(10)));
        assert_eq!(log.since(), since);
        log.end(entered);
        assert!(log.failed(since, Some(10)));
        // Outside the prefix it covers, or covering nothing.
        assert!(!log.failed(since, Some(4)));
        assert!(!log.failed(since, None));
    }

    #[test]
    fn a_failure_before_acceptance_does_not_fail_a_later_consumer() {
        // A producer that failed (and retired) before the consumer was accepted: a plain
        // "lowest failed sequence" would fail every later consumer covering it for good.
        let log = FailureLog::new().unwrap();
        let entered = log.begin(5);
        log.end(entered);
        let since = log.since();
        assert!(!log.failed(since, Some(100)));
        // A failure after acceptance still counts, below or above the earlier one.
        log.begin(3);
        assert!(log.failed(since, Some(100)));
    }

    #[test]
    fn trimming_keeps_only_what_an_unfinished_consumer_can_check() {
        let log = FailureLog::new().unwrap();
        let early = log.since();
        for sequence in [5, 20] {
            let entered = log.begin(sequence);
            log.end(entered);
        }
        let late = log.since();
        let entered = log.begin(7);
        log.end(entered);
        // An unfinished consumer accepted before all three, covering up to 10, and one accepted
        // after the first two, covering up to 6.
        log.trim([(early, Some(10)), (late, Some(6))].into_iter());
        // Seq 20 is beyond every prefix, and seq 7 failed after the second consumer's acceptance
        // but beyond its prefix; the first consumer covers it.
        assert_eq!(log.len(), 2);
        assert!(log.failed(early, Some(10)));
        assert!(!log.failed(late, Some(6)));
        // With no consumer left, nothing is kept.
        log.trim(core::iter::empty());
        assert_eq!(log.len(), 0);
        assert!(!log.failed(early, Some(10)));
    }

    #[test]
    fn a_failure_the_log_could_not_enter_fails_whoever_may_have_missed_it() {
        let log = FailureLog::new().unwrap();
        let before = log.since();
        let first = log.begin_with(5, |_, _| false);
        // In flight: a consumer accepted now may read its fence as unfinished.
        let during = log.since();
        assert_eq!(during, before);
        log.end(first);
        let between = log.since();
        assert!(log.failed(during, Some(1)));
        assert!(!log.failed(between, Some(1)));
        // A later lost failure fails a consumer accepted between the two.
        let second = log.begin_with(6, |_, _| false);
        assert!(log.failed(between, Some(1)));
        // Kept while in flight, even with no consumer left.
        log.trim(core::iter::empty());
        assert!(log.failed(between, Some(1)));
        log.end(second);
        log.trim(core::iter::empty());
        assert!(!log.failed(between, Some(1)));
    }

    #[test]
    fn empty_fast_path_transitions_cleanly_across_failures_and_trim() {
        let log = FailureLog::new().unwrap();
        assert_eq!(log.since(), 0);
        assert!(!log.failed(0, Some(10)));
        log.trim(core::iter::empty());
        assert_eq!(log.len(), 0);

        let first = log.begin(5);
        assert!(log.failed(0, Some(10)));
        assert_eq!(log.since(), 0);
        log.end(first);
        let after = log.since();
        assert_eq!(after, 1);
        assert!(!log.failed(after, Some(10)));

        log.trim(core::iter::empty());
        assert_eq!(log.len(), 0);
        assert!(!log.failed(0, Some(10)));
        // Second failure after trimming back to empty must re-arm has_entries and count.
        let second = log.begin(2);
        assert!(log.failed(after, Some(10)));
        log.end(second);
        log.trim(core::iter::empty());
        assert_eq!(log.len(), 0);
    }

    #[derive(Clone)]
    struct Probe(kernel::sync::Arc<core::sync::atomic::AtomicBool>);

    impl Probe {
        fn new(retained: bool) -> Self {
            Self(kernel::sync::Arc::new(core::sync::atomic::AtomicBool::new(retained), GFP_KERNEL).unwrap())
        }
        fn retire(&self) {
            self.0.store(false, core::sync::atomic::Ordering::Relaxed);
        }
    }

    impl Retention for Probe {
        fn retained(&self) -> bool {
            self.0.load(core::sync::atomic::Ordering::Relaxed)
        }
    }

    fn earliest(record: &mut FailureRecord<Probe>) -> Option<u64> {
        record.earliest().map(|(sequence, _)| sequence)
    }

    #[test]
    fn a_cancelled_command_does_not_poison_its_queue() {
        // Cancelled or failed before publication: it released its pin and can never run.
        let mut record = FailureRecord::new();
        record.note(5, ECANCELED.to_errno(), &Probe::new(false));
        assert_eq!(earliest(&mut record), None);
    }

    #[test]
    fn a_retained_failure_cancels_until_it_retires() {
        let mut record = FailureRecord::new();
        let failed = Probe::new(true);
        record.note(5, EIO.to_errno(), &failed);
        assert_eq!(earliest(&mut record), Some(5));
        failed.retire();
        assert_eq!(earliest(&mut record), None);
    }

    #[test]
    fn a_later_retained_failure_survives_an_earlier_retirement() {
        let mut record = FailureRecord::new();
        let (first, second) = (Probe::new(true), Probe::new(true));
        record.note(5, EIO.to_errno(), &first);
        record.note(9, ECANCELED.to_errno(), &second);
        assert_eq!(earliest(&mut record), Some(5));
        first.retire();
        assert_eq!(earliest(&mut record), Some(9));
        second.retire();
        assert_eq!(earliest(&mut record), None);
    }

    #[test]
    fn successes_are_not_recorded() {
        let mut record = FailureRecord::new();
        record.note(5, 1, &Probe::new(true));
        assert_eq!(earliest(&mut record), None);
    }

    /// A fence on context `.0` with seqno `.1`.
    #[derive(Clone, Copy, PartialEq, Eq, Debug)]
    struct Mock(u32, u32);

    impl FenceOrder for Mock {
        fn order(&self, earlier: &Self) -> FenceOrdering {
            if self.0 != earlier.0 {
                FenceOrdering::OtherContext
            } else if self.1 > earlier.1 {
                FenceOrdering::Later
            } else {
                FenceOrdering::NotLater
            }
        }
    }

    fn waits(producers: &[Mock]) -> KVec<Mock> {
        let mut waited = KVec::new();
        let mut waits = ProducerWaits::new();
        for scheduled in producers {
            waits
                .producer(scheduled, |fence| {
                    waited.push(*fence, GFP_KERNEL).map_err(|_| ENOMEM)
                })
                .unwrap();
        }
        waits
            .finish(|fence| waited.push(*fence, GFP_KERNEL).map_err(|_| ENOMEM))
            .unwrap();
        waited
    }

    #[test]
    fn a_consumer_waits_for_the_latest_scheduled_producer_only() {
        assert!(waits(&[]).is_empty());
        let (s10, s11, s12) = (Mock(1, 10), Mock(1, 11), Mock(1, 12));
        assert_eq!(waits(&[s10]), [s10]);
        assert_eq!(waits(&[s10, s11, s12]), [s12]);
        // Whatever the order they come in.
        assert_eq!(waits(&[s12, s10, s11]), [s12]);
    }

    #[test]
    fn a_scheduled_fence_of_another_context_is_waited_for() {
        // A producer from another entity is not stood for by this one's fences.
        let (a5, b7, b8) = (Mock(1, 5), Mock(2, 7), Mock(2, 8));
        assert_eq!(waits(&[a5, b7, b8]), [a5, b8]);
    }

    #[test]
    fn failed_predecessor_cannot_be_bypassed() {
        let mut frontier = Frontier::new();
        for error in [ECANCELED, EIO, ETIMEDOUT] {
            assert_eq!(frontier.include(Some(5), 5, error.to_errno(), 0), Err(ECANCELED));
        }
        assert_eq!(frontier.include(Some(5), 5, 1, 0), Ok(()));
        assert_eq!(frontier.include(Some(5), 6, EIO.to_errno(), 0), Ok(()));
        assert_eq!(frontier.count, 0);
    }

    #[test]
    fn kick_order_keeps_newer_dependency_across_sequence_spaces() {
        use crate::g17::fw::kick::KickTimestamp;
        let dep = |qid, ts| KickDependency::new(qid, KickTimestamp::new(ts).unwrap()).unwrap();
        let mut frontier = Frontier::new();
        frontier.insert_kick_order(dep(13, 85)).unwrap();
        frontier.insert_kick_order(dep(13, 71)).unwrap();
        assert_eq!(frontier.as_slice(), &[dep(13, 85)]);
        frontier.insert_kick_order(dep(13, 92)).unwrap();
        assert_eq!(frontier.as_slice(), &[dep(13, 92)]);
        // Modular 40-bit wraparound: 3 follows (1 << 40) - 2.
        let mut wrap = Frontier::new();
        let near_max = (1u64 << 40) - 2;
        wrap.insert_kick_order(dep(7, near_max)).unwrap();
        wrap.insert_kick_order(dep(7, 3)).unwrap();
        assert_eq!(wrap.as_slice(), &[dep(7, 3)]);
        wrap.insert_kick_order(dep(7, near_max)).unwrap();
        assert_eq!(wrap.as_slice(), &[dep(7, 3)]);
    }

    #[test]
    fn kick_order_supersedes_sequenced_entry_on_same_qid() {
        use crate::g17::fw::kick::KickTimestamp;
        let dep = |qid, ts| KickDependency::new(qid, KickTimestamp::new(ts).unwrap()).unwrap();
        // Mirrors compute_direct(): a firmware render input source is inserted with a non-zero
        // publication sequence, then a newer same-queue render prefix on the same render QID is
        // merged by kick timestamp order.
        let mut frontier = Frontier::new();
        frontier.insert(500, dep(13, 85)).unwrap();
        frontier.insert_kick_order(dep(13, 71)).unwrap();
        assert_eq!(frontier.as_slice(), &[dep(13, 85)]);
        frontier.insert_kick_order(dep(13, 92)).unwrap();
        assert_eq!(frontier.as_slice(), &[dep(13, 92)]);
    }
}
