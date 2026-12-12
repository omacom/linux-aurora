// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Reuse policy for the compute preemption buffers of a queue.
//!
//! Every compute command needs an all-zero preemption buffer. Allocating and zeroing a fresh one
//! in the submit path costs more than the rest of the submission on GPUs with a large buffer, so a
//! queue keeps a few buffers of retired commands instead. A buffer comes back here only once its
//! command has retired and the firmware is done with it (see `compute::PreemptBuf`). It is zeroed
//! on the way in, outside the pool lock, so a buffer taken from the pool is always all-zero.
//!
//! A failed command, or the teardown of the queue, closes the pool: its buffers are freed and every
//! later one is freed on return as well.

use core::ops::DerefMut;

/// How many retired preemption buffers a queue keeps. Further ones are freed.
pub(crate) const DEPTH: usize = 4;

/// Maximum combined byte size of a retired render scene scratch set kept in the pool.
/// Oversized high-resolution or multi-layer scenes are freed on retirement without closing the
/// pool, bounding per-queue retained scene memory to `DEPTH * MAX_POOLED_SCENE_BYTES`.
pub(crate) const MAX_POOLED_SCENE_BYTES: usize = 2 * 1024 * 1024;

/// Required byte lengths of the GPU-mapped scratch buffers of a render scene.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct SceneLayout {
    pub(crate) user_buffer: usize,
    pub(crate) tvb_heapmeta: usize,
    pub(crate) tvb_tilemap: usize,
    pub(crate) preempt_buf: usize,
    pub(crate) clustering: Option<(usize, usize)>,
}

impl SceneLayout {
    /// Total GPU-mapped bytes across all scratch buffers in this scene layout.
    #[cfg(test)]
    pub(crate) const fn total_bytes(&self) -> usize {
        let mut total =
            self.user_buffer + self.tvb_heapmeta + self.tvb_tilemap + self.preempt_buf;
        if let Some((tilemaps, meta)) = self.clustering {
            total += tilemaps + meta;
        }
        total
    }
}

/// Policy decision for resizing an existing buffer slot in place.
///
/// If `slot` already has length `size`, leaves it untouched and returns `Ok(None)`. Otherwise
/// allocates a fresh buffer of `size` bytes, swaps it into `slot`, and returns `Ok(Some(old))`
/// so the caller can drop `old` outside locks.
pub(crate) fn replace_if_resized<B, E>(
    slot: &mut B,
    size: usize,
    len: impl Fn(&B) -> usize,
    alloc: impl FnOnce(usize) -> Result<B, E>,
) -> Result<Option<B>, E> {
    if len(slot) == size {
        return Ok(None);
    }
    let fresh = alloc(size)?;
    Ok(Some(core::mem::replace(slot, fresh)))
}

/// A buffer that can be restored to its freshly allocated state.
pub(crate) trait Scrub {
    /// Zeroes the buffer and resets any per-command state.
    fn scrub(&mut self);
}

/// How the command that used a buffer ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Outcome {
    /// The command completed without error.
    Completed,
    /// The command failed (GPU fault, timeout, firmware crash).
    Failed,
}

/// Bounded LIFO of scrubbed buffers. Kept under the owner's lock.
pub(crate) struct Recycler<T, const N: usize> {
    free: [Option<T>; N],
    len: usize,
    closed: bool,
}

impl<T, const N: usize> Recycler<T, N> {
    /// An empty, open pool.
    pub(crate) const fn new() -> Self {
        Self {
            free: [const { None }; N],
            len: 0,
            closed: false,
        }
    }

    /// Takes the most recently returned buffer. It was scrubbed when it was returned.
    pub(crate) fn take(&mut self) -> Option<T> {
        if self.len == 0 {
            return None;
        }
        self.len -= 1;
        self.free[self.len].take()
    }

    fn has_room(&self) -> bool {
        !self.closed && self.len < N
    }

    /// Keeps `item`, or hands it back when the pool is full or closed.
    fn put(&mut self, item: T) -> Option<T> {
        if !self.has_room() {
            return Some(item);
        }
        self.free[self.len] = Some(item);
        self.len += 1;
        None
    }

    /// Stops reuse for good and hands back the kept buffers, to be freed outside the lock.
    pub(crate) fn close(&mut self) -> [Option<T>; N] {
        self.closed = true;
        self.len = 0;
        core::mem::replace(&mut self.free, [const { None }; N])
    }
}

/// Returns the buffer of a retired command to the pool behind `lock`, or frees it.
///
/// The buffer is scrubbed without holding the lock, and everything freed here is freed after the
/// lock is released.
pub(crate) fn give_back<T, const N: usize, G>(lock: impl Fn() -> G, mut item: T, outcome: Outcome)
where
    T: Scrub,
    G: DerefMut<Target = Recycler<T, N>>,
{
    if outcome == Outcome::Failed {
        let kept = lock().close();
        drop(kept);
        drop(item);
        return;
    }
    if !lock().has_room() {
        drop(item);
        return;
    }
    item.scrub();
    // The pool may have filled up or closed meanwhile.
    let rejected = lock().put(item);
    drop(rejected);
}

/// Like [`give_back`], except a completed buffer with `keep == false` (for example an oversized
/// render scene) is freed without scrubbing and without closing the pool. Failed commands still
/// close the pool regardless of `keep`.
pub(crate) fn give_back_if<T, const N: usize, G>(
    lock: impl Fn() -> G,
    item: T,
    outcome: Outcome,
    keep: bool,
) where
    T: Scrub,
    G: DerefMut<Target = Recycler<T, N>>,
{
    if outcome == Outcome::Completed && !keep {
        drop(item);
        return;
    }
    give_back(lock, item, outcome);
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::Cell;
    use std::ops::Deref;
    use std::rc::Rc;

    thread_local! {
        static LOCKED: Cell<bool> = const { Cell::new(false) };
    }

    struct Pool(std::cell::RefCell<Recycler<Buf, DEPTH>>);

    struct Guard<'a>(std::cell::RefMut<'a, Recycler<Buf, DEPTH>>);

    impl Deref for Guard<'_> {
        type Target = Recycler<Buf, DEPTH>;
        fn deref(&self) -> &Self::Target {
            &self.0
        }
    }

    impl DerefMut for Guard<'_> {
        fn deref_mut(&mut self) -> &mut Self::Target {
            &mut self.0
        }
    }

    impl Drop for Guard<'_> {
        fn drop(&mut self) {
            LOCKED.with(|l| l.set(false));
        }
    }

    impl Pool {
        fn new() -> Self {
            Pool(std::cell::RefCell::new(Recycler::new()))
        }
        fn lock(&self) -> Guard<'_> {
            LOCKED.with(|l| {
                assert!(!l.get(), "pool lock taken twice");
                l.set(true);
            });
            Guard(self.0.borrow_mut())
        }
        fn give(&self, item: Buf, outcome: Outcome) {
            give_back(|| self.lock(), item, outcome);
        }
        fn take(&self) -> Option<Buf> {
            self.lock().take()
        }
    }

    /// A stand-in for a preemption buffer: an id, contents, and a count of frees.
    struct Buf {
        id: u32,
        data: Vec<u8>,
        freed: Rc<Cell<u32>>,
    }

    impl Buf {
        fn new(id: u32, freed: &Rc<Cell<u32>>) -> Self {
            Buf {
                id,
                data: vec![0; 64],
                freed: freed.clone(),
            }
        }
        /// What the firmware leaves behind after a preemption.
        fn dirty(mut self) -> Self {
            self.data.fill(0xa5);
            self
        }
    }

    impl Scrub for Buf {
        fn scrub(&mut self) {
            assert!(!LOCKED.with(|l| l.get()), "scrubbed under the pool lock");
            self.data.fill(0);
        }
    }

    impl Drop for Buf {
        fn drop(&mut self) {
            assert!(!LOCKED.with(|l| l.get()), "freed under the pool lock");
            self.freed.set(self.freed.get() + 1);
        }
    }

    #[test]
    fn returned_buffers_come_back_zeroed_newest_first() {
        let freed = Rc::new(Cell::new(0));
        let pool = Pool::new();
        assert!(pool.take().is_none());
        for id in 0..3 {
            pool.give(Buf::new(id, &freed).dirty(), Outcome::Completed);
        }
        for id in (0..3).rev() {
            let buf = pool.take().unwrap();
            assert_eq!(buf.id, id);
            assert!(buf.data.iter().all(|&b| b == 0));
        }
        assert!(pool.take().is_none());
        assert_eq!(freed.get(), 3);
    }

    #[test]
    fn pool_is_bounded_and_frees_the_rest() {
        let freed = Rc::new(Cell::new(0));
        let pool = Pool::new();
        for id in 0..(DEPTH as u32 + 3) {
            pool.give(Buf::new(id, &freed).dirty(), Outcome::Completed);
        }
        assert_eq!(freed.get(), 3);
        let mut kept = 0;
        while let Some(buf) = pool.take() {
            assert!(buf.id < DEPTH as u32);
            kept += 1;
        }
        assert_eq!(kept, DEPTH);
    }

    #[test]
    fn failed_command_frees_its_buffer_and_closes_the_pool() {
        let freed = Rc::new(Cell::new(0));
        let pool = Pool::new();
        pool.give(Buf::new(0, &freed), Outcome::Completed);
        pool.give(Buf::new(1, &freed), Outcome::Completed);
        pool.give(Buf::new(2, &freed).dirty(), Outcome::Failed);
        assert_eq!(freed.get(), 3);
        assert!(pool.take().is_none());
        // Buffers of commands that retire after the failure are not kept either.
        pool.give(Buf::new(3, &freed), Outcome::Completed);
        assert_eq!(freed.get(), 4);
        assert!(pool.take().is_none());
    }

    #[test]
    fn teardown_frees_kept_and_late_buffers() {
        let freed = Rc::new(Cell::new(0));
        let pool = Pool::new();
        pool.give(Buf::new(0, &freed), Outcome::Completed);
        pool.give(Buf::new(1, &freed), Outcome::Completed);
        let kept = pool.lock().close();
        drop(kept);
        assert_eq!(freed.get(), 2);
        // A command still in flight at teardown retires later.
        pool.give(Buf::new(2, &freed), Outcome::Completed);
        assert_eq!(freed.get(), 3);
        assert!(pool.take().is_none());
    }

    #[test]
    fn buffer_is_not_scrubbed_when_it_will_be_freed() {
        struct NoScrub;
        impl Scrub for NoScrub {
            fn scrub(&mut self) {
                panic!("scrubbed a buffer that is freed");
            }
        }
        let pool = std::cell::RefCell::new(Recycler::<NoScrub, 1>::new());
        pool.borrow_mut().put(NoScrub);
        give_back(|| pool.borrow_mut(), NoScrub, Outcome::Completed);
        give_back(|| pool.borrow_mut(), NoScrub, Outcome::Failed);
    }

    #[test]
    fn oversized_completed_buffer_is_freed_without_scrub_or_closing_pool() {
        struct NoScrub {
            freed: Rc<Cell<u32>>,
        }
        impl Scrub for NoScrub {
            fn scrub(&mut self) {
                panic!("scrubbed an oversized buffer that will not be pooled");
            }
        }
        impl Drop for NoScrub {
            fn drop(&mut self) {
                self.freed.set(self.freed.get() + 1);
            }
        }
        let freed = Rc::new(Cell::new(0));
        let pool = std::cell::RefCell::new(Recycler::<NoScrub, DEPTH>::new());
        give_back_if(
            || pool.borrow_mut(),
            NoScrub {
                freed: freed.clone(),
            },
            Outcome::Completed,
            false,
        );
        assert_eq!(freed.get(), 1);
        assert!(pool.borrow().has_room());
        assert!(pool.borrow_mut().take().is_none());
    }

    #[test]
    fn oversized_failed_buffer_still_closes_pool() {
        let freed = Rc::new(Cell::new(0));
        let pool = Pool::new();
        pool.give(Buf::new(0, &freed), Outcome::Completed);
        give_back_if(
            || pool.lock(),
            Buf::new(1, &freed).dirty(),
            Outcome::Failed,
            false,
        );
        assert_eq!(freed.get(), 2);
        assert!(pool.take().is_none());
        pool.give(Buf::new(2, &freed), Outcome::Completed);
        assert_eq!(freed.get(), 3);
    }

    #[test]
    fn scene_layout_total_bytes_and_reuse_buf() {
        let single = SceneLayout {
            user_buffer: 0x80,
            tvb_heapmeta: 0x200,
            tvb_tilemap: 0x500,
            preempt_buf: 0x7e0,
            clustering: None,
        };
        assert_eq!(single.total_bytes(), 0x80 + 0x200 + 0x500 + 0x7e0);

        let multi = SceneLayout {
            user_buffer: 0x10080,
            tvb_heapmeta: 0x200,
            tvb_tilemap: 0x500,
            preempt_buf: 0x7e0,
            clustering: Some((0x5000, 0x1d80)),
        };
        assert_eq!(
            multi.total_bytes(),
            0x10080 + 0x200 + 0x500 + 0x7e0 + 0x5000 + 0x1d80
        );
        assert!(multi.total_bytes() <= MAX_POOLED_SCENE_BYTES);

        let mut allocs = 0usize;
        let mut slot = vec![0u8; 64];
        let old = replace_if_resized(&mut slot, 64, Vec::len, |n| -> Result<Vec<u8>, ()> {
            allocs += 1;
            Ok(vec![0u8; n])
        })
        .unwrap();
        assert_eq!(allocs, 0);
        assert_eq!(slot.len(), 64);
        assert!(old.is_none());

        let replaced = replace_if_resized(&mut slot, 128, Vec::len, |n| -> Result<Vec<u8>, ()> {
            allocs += 1;
            Ok(vec![0u8; n])
        })
        .unwrap();
        assert_eq!(allocs, 1);
        assert_eq!(slot.len(), 128);
        assert_eq!(replaced.unwrap().len(), 64);
    }
}
