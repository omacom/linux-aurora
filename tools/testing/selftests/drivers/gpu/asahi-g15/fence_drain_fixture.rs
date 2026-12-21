// SPDX-License-Identifier: GPL-2.0-only
// Host model of the G15 fence timeline: `Entry`, `Pending` and its methods are pasted from
// fence.rs and compared with the old linear-search, drain-the-prefix timeline.
use std::cell::{Cell, RefCell};
use std::marker::PhantomData;
use std::ops::{Deref, DerefMut, RangeTo};

type Result<T = ()> = std::result::Result<T, i32>;
const ENOMEM: i32 = 12;
const ECANCELED: i32 = 125;
const EIO: i32 = 5;
const GFP_KERNEL: () = ();

thread_local! {
    static LOG: RefCell<Vec<(u32, Option<i32>)>> = RefCell::new(Vec::new());
    static MOVES: Cell<usize> = Cell::new(0);
    static FAIL_GROWTH: Cell<bool> = Cell::new(false);
}

struct JobFenceOps;
struct UserFence<T> {
    id: u32,
    error: Cell<Option<i32>>,
    _ops: PhantomData<T>,
}
impl<T> UserFence<T> {
    fn set_error(&self, error: i32) {
        self.error.set(Some(error));
    }
    fn signal(&self) {
        LOG.with(|l| l.borrow_mut().push((self.id, self.error.get())));
    }
}
fn fence(id: u32) -> UserFence<JobFenceOps> {
    UserFence {
        id,
        error: Cell::new(None),
        _ops: PhantomData,
    }
}

struct KVec<T>(Vec<T>);
impl<T> Deref for KVec<T> {
    type Target = Vec<T>;
    fn deref(&self) -> &Vec<T> {
        &self.0
    }
}
impl<T> DerefMut for KVec<T> {
    fn deref_mut(&mut self) -> &mut Vec<T> {
        &mut self.0
    }
}
impl<T> KVec<T> {
    fn reserve(&mut self, extra: usize, _flags: ()) -> Result {
        if self.0.capacity() - self.0.len() >= extra {
            return Ok(());
        }
        if FAIL_GROWTH.with(Cell::get) {
            return Err(ENOMEM);
        }
        self.0.reserve(extra);
        Ok(())
    }
    fn push_within_capacity(&mut self, v: T) -> std::result::Result<(), T> {
        if self.0.len() == self.0.capacity() {
            return Err(v);
        }
        self.0.push(v);
        Ok(())
    }
    fn drain(&mut self, range: RangeTo<usize>) -> std::vec::Drain<'_, T> {
        // The survivors are moved to the front.
        MOVES.with(|m| m.set(m.get() + self.0.len() - range.end));
        self.0.drain(range)
    }
}

/* pending */

/// The old timeline: search by fence, signal the ready prefix, drain it.
#[derive(Default)]
struct Old {
    entries: Vec<(u32, Option<Result>)>,
    log: Vec<(u32, Option<i32>)>,
    moves: usize,
}
impl Old {
    fn complete(&mut self, id: u32, result: Result) {
        let Some(entry) = self.entries.iter_mut().find(|e| e.0 == id) else {
            return;
        };
        if entry.1.is_some() {
            return;
        }
        entry.1 = Some(result);
        let mut n = 0;
        for e in &self.entries {
            let Some(r) = e.1 else { break };
            self.log.push((e.0, r.err()));
            n += 1;
        }
        self.moves += self.entries.len() - n;
        self.entries.drain(..n);
    }
}

enum Op {
    Submit,
    Complete(usize, Result),
}

/// Runs `ops` on both timelines and checks the signal order and errors are identical.
/// Returns the entry moves of (new, old).
fn run(ops: &[Op]) -> (usize, usize) {
    LOG.with(|l| l.borrow_mut().clear());
    MOVES.with(|m| m.set(0));
    let mut new = Pending {
        entries: KVec(Vec::new()),
        head: 0,
        first: 0,
    };
    let mut old = Old::default();
    let mut tickets = Vec::new();
    for op in ops {
        match *op {
            Op::Submit => {
                let id = tickets.len() as u32;
                new.reserve_one().unwrap();
                tickets.push(new.push(fence(id)).unwrap());
                old.entries.push((id, None));
            }
            Op::Complete(job, result) => {
                new.complete(tickets[job], result);
                old.complete(job as u32, result);
            }
        }
        let log = LOG.with(|l| l.borrow().clone());
        assert_eq!(log, old.log);
        assert_eq!(new.entries.len() - new.head, old.entries.len());
        assert!(new.head * 2 < new.entries.len() || new.entries.is_empty());
    }
    (MOVES.with(|m| m.get()), old.moves)
}

fn in_order(depth: usize) -> Vec<Op> {
    let mut ops: Vec<Op> = (0..depth).map(|_| Op::Submit).collect();
    ops.extend((0..depth).map(|j| Op::Complete(j, Ok(()))));
    ops
}

#[test]
fn in_order_drain_is_linear() {
    let (new, old) = run(&in_order(64));
    assert_eq!(old, 2016);
    assert!(new < 64, "{new} moves");
}

#[test]
fn out_of_order_completion_waits_for_the_head() {
    let mut ops: Vec<Op> = (0..8).map(|_| Op::Submit).collect();
    // A later job fails first, then the head completes: both signal, in order.
    ops.extend([
        Op::Complete(3, Err(EIO)),
        Op::Complete(1, Ok(())),
        Op::Complete(0, Ok(())),
    ]);
    ops.extend((2..8).rev().map(|j| Op::Complete(j, Ok(()))));
    run(&ops);
    let log = LOG.with(|l| l.borrow().clone());
    let ids: Vec<u32> = log.iter().map(|e| e.0).collect();
    assert_eq!(ids, (0..8).collect::<Vec<_>>());
    assert_eq!(log[3].1, Some(EIO));
}

#[test]
fn partial_retirement_keeps_later_fences_pending() {
    let mut ops: Vec<Op> = (0..5).map(|_| Op::Submit).collect();
    ops.extend([
        Op::Complete(0, Ok(())),
        Op::Complete(1, Ok(())),
        Op::Complete(3, Ok(())),
    ]);
    run(&ops);
    assert_eq!(LOG.with(|l| l.borrow().len()), 2);
}

#[test]
fn duplicate_and_late_results_are_ignored() {
    let mut ops: Vec<Op> = (0..3).map(|_| Op::Submit).collect();
    ops.extend([
        Op::Complete(1, Err(EIO)),
        Op::Complete(1, Ok(())),
        Op::Complete(0, Ok(())),
        Op::Complete(0, Err(ECANCELED)),
        Op::Complete(2, Err(ECANCELED)),
        Op::Complete(2, Ok(())),
    ]);
    run(&ops);
    let log = LOG.with(|l| l.borrow().clone());
    assert_eq!(log, vec![(0, None), (1, Some(EIO)), (2, Some(ECANCELED))]);
}

#[test]
fn interleaved_submits_and_mixed_orders_match_the_old_timeline() {
    // A small LCG drives submits and completions in random order with random errors.
    let mut seed = 0x2545_f491_u64;
    let mut rand = |n: usize| {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (seed >> 33) as usize % n
    };
    for _ in 0..200 {
        let mut ops = Vec::new();
        let mut jobs = 0;
        for _ in 0..rand(200) + 1 {
            if jobs == 0 || rand(3) == 0 {
                ops.push(Op::Submit);
                jobs += 1;
            } else {
                let result = if rand(4) == 0 { Err(EIO) } else { Ok(()) };
                // Mostly the oldest unfinished jobs, sometimes any (failure, cancellation).
                let job = if rand(2) == 0 {
                    jobs - 1 - rand(jobs).min(jobs - 1)
                } else {
                    rand(jobs)
                };
                ops.push(Op::Complete(job, result));
            }
        }
        for j in 0..jobs {
            ops.push(Op::Complete(j, Err(ECANCELED)));
        }
        let (new, _) = run(&ops);
        assert!(new <= jobs, "{new} moves for {jobs} fences");
    }
}

#[test]
fn failed_growth_reclaims_retired_prefix() {
    LOG.with(|l| l.borrow_mut().clear());
    let mut new = Pending {
        entries: KVec(Vec::with_capacity(4)),
        head: 0,
        first: 0,
    };
    let mut tickets = Vec::new();
    for id in 0..4 {
        new.reserve_one().unwrap();
        tickets.push(new.push(fence(id)).unwrap());
    }
    // Retire one entry so head == 1 (< half of len 4): not compacted yet.
    new.complete(tickets[0], Ok(()));
    assert_eq!(new.head, 1);
    assert_eq!(new.entries.len(), 4);

    // Fault-inject vector growth: reserve_one() must compact and reuse the retired slot.
    FAIL_GROWTH.with(|f| f.set(true));
    let res = new.reserve_one();
    FAIL_GROWTH.with(|f| f.set(false));
    assert_eq!(res, Ok(()));
    assert_eq!(new.head, 0);
    assert_eq!(new.entries.len(), 3);
    let t4 = new.push(fence(4)).unwrap();
    assert_eq!(t4, 4);

    // When no slot is retired, growth failure still returns ENOMEM.
    FAIL_GROWTH.with(|f| f.set(true));
    assert_eq!(new.reserve_one(), Err(ENOMEM));
    FAIL_GROWTH.with(|f| f.set(false));

    for t in [tickets[1], tickets[2], tickets[3], t4] {
        new.complete(t, Ok(()));
    }
    let ids: Vec<u32> = LOG.with(|l| l.borrow().iter().map(|e| e.0).collect());
    assert_eq!(ids, vec![0, 1, 2, 3, 4]);
}
