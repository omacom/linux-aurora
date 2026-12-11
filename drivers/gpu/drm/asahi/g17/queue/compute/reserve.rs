// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! The spare compute backing of one logical queue (owner).
//!
//! An owner's compute sets (pool pages and a descriptor ring) are allocated in its SUBMIT ioctl,
//! charged to its client, and are its own until it closes: a physical queue holds one while the
//! owner is bound to it, and gives it back here when the queue is taken from the owner. A
//! publication takes from here and never allocates. A fresh queue also takes a [`Kit`] from here.
//!
//! The spares are behind their own lock ([`Reserve`]), so backing a queue gives back returns to
//! them off the device mutex, once its client views are gone: the same pages and ring map at the
//! same client addresses again.
//!
//! [`Kit`]: super::Kit

use crate::g17::freelist::ComputeCapacity;
use kernel::{
    new_mutex,
    prelude::*,
    sync::{Arc, Mutex, MutexGuard},
};

/// Spare pages an owner keeps at most: one set for each compute channel it may hold, as its rings.
/// Beyond that, pages another spare covers are freed first (pages of one family are ordered by
/// size, and M5 has two block sizes).
const PAGES: usize = crate::g17::pairs::COMPUTE_CHANNELS_MAX;
/// Spare descriptor rings an owner keeps at most: one for each compute channel it may hold.
const RINGS: usize = crate::g17::pairs::COMPUTE_CHANNELS_MAX;

/// Pool pages as a spare: what they can serve.
pub(crate) trait Capacity {
    /// Whether these pages serve `required`.
    fn fits(&self, required: ComputeCapacity) -> bool;
    /// Whether these pages serve everything `other` serves.
    fn covers(&self, other: &Self) -> bool;
}

/// The spares of one owner: pages, descriptor rings and at most one kit.
pub(crate) struct Spares<P, R, K> {
    pages: [Option<P>; PAGES],
    rings: [Option<R>; RINGS],
    kit: Option<K>,
}

impl<P: Capacity, R, K> Spares<P, R, K> {
    pub(crate) fn new() -> Self {
        Self { pages: Default::default(), rings: Default::default(), kit: None }
    }

    /// Whether spare pages serve `required`.
    pub(crate) fn fits(&self, required: ComputeCapacity) -> bool {
        self.pages.iter().flatten().any(|pages| pages.fits(required))
    }

    pub(crate) fn has_ring(&self) -> bool {
        self.rings.iter().any(Option::is_some)
    }

    pub(crate) fn has_kit(&self) -> bool {
        self.kit.is_some()
    }

    /// Whether nothing is spare.
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn is_empty(&self) -> bool {
        self.pages.iter().all(Option::is_none) && !self.has_ring() && self.kit.is_none()
    }

    /// The smallest spare pages that serve `required`: larger ones stay for larger needs.
    pub(crate) fn take_pages(&mut self, required: ComputeCapacity) -> Option<P> {
        let pages = &self.pages;
        let index = (0..PAGES)
            .filter(|&i| pages[i].as_ref().is_some_and(|p| p.fits(required)))
            .min_by(|&a, &b| {
                let (a, b) = (pages[a].as_ref(), pages[b].as_ref());
                match (a, b) {
                    (Some(a), Some(b)) if b.covers(a) && !a.covers(b) => core::cmp::Ordering::Less,
                    (Some(a), Some(b)) if a.covers(b) && !b.covers(a) => core::cmp::Ordering::Greater,
                    _ => core::cmp::Ordering::Equal,
                }
            })?;
        self.pages[index].take()
    }

    pub(crate) fn take_ring(&mut self) -> Option<R> {
        self.rings.iter_mut().find_map(Option::take)
    }

    pub(crate) fn take_kit(&mut self) -> Option<K> {
        self.kit.take()
    }

    /// Keeps `pages`; returns what to free instead: nothing while a slot is free, else spare
    /// pages another spare (or `pages`) covers, else `pages` itself.
    pub(crate) fn put_pages(&mut self, pages: P) -> Option<P> {
        if let Some(slot) = self.pages.iter_mut().find(|slot| slot.is_none()) {
            *slot = Some(pages);
            return None;
        }
        let covered = |i: usize| {
            let Some(candidate) = self.pages[i].as_ref() else { return false };
            pages.covers(candidate)
                || (0..PAGES).any(|j| j != i && self.pages[j].as_ref().is_some_and(|p| p.covers(candidate)))
        };
        match (0..PAGES).find(|&i| covered(i)) {
            Some(i) => self.pages[i].replace(pages),
            None => Some(pages),
        }
    }

    /// Keeps `ring`; returns it if every slot is taken.
    pub(crate) fn put_ring(&mut self, ring: R) -> Option<R> {
        match self.rings.iter_mut().find(|slot| slot.is_none()) {
            Some(slot) => {
                *slot = Some(ring);
                None
            }
            None => Some(ring),
        }
    }

    /// Keeps `kit`; returns it if one is kept already.
    pub(crate) fn put_kit(&mut self, kit: K) -> Option<K> {
        if self.kit.is_some() {
            return Some(kit);
        }
        self.kit = Some(kit);
        None
    }

    /// Takes some spares out, for freeing: one each of pages, ring and kit at most. None once
    /// nothing is spare.
    #[allow(clippy::type_complexity)]
    pub(crate) fn take_any(&mut self) -> Option<(Option<P>, Option<R>, Option<K>)> {
        let item = (self.pages.iter_mut().find_map(Option::take), self.take_ring(), self.kit.take());
        (item.0.is_some() || item.1.is_some() || item.2.is_some()).then_some(item)
    }

    /// Takes everything out, for freeing.
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn take_all(&mut self) -> Self {
        core::mem::replace(self, Self::new())
    }
}

/// The spares of one owner.
pub(crate) type OwnerSpares = Spares<crate::g17::freelist::Pages, super::DescriptorRing, super::Kit>;

impl Reserve {
    /// The spares. Taken under the device mutex too; nothing takes the device mutex under it.
    pub(crate) fn lock(&self) -> MutexGuard<'_, OwnerSpares> {
        self.spares.lock()
    }

    /// Keeps pages and a ring a queue gave back, off the device mutex and after their client
    /// views are gone ([`super::Vacated`]), and wakes a publication that waits for them. Writing
    /// the pages' tables again allocates nothing and repeats only the checks these pages passed
    /// when first written, so it cannot fail. If it did, the pages are freed with a warning: a
    /// publication waiting for them would wait out its admission deadline, and the owner's next
    /// SUBMIT, finding it lacks pages, provisions.
    pub(crate) fn give_back(
        &self,
        pages: Option<crate::g17::freelist::Pages>,
        ring: Option<super::DescriptorRing>,
    ) {
        // Unreset tables would hand the firmware the old free list.
        let pages = pages.and_then(|mut pages| (!kernel::warn_on!(pages.reset().is_err())).then_some(pages));
        let ring = ring.map(|mut ring| {
            ring.clear();
            ring
        });
        let unused = {
            let mut spares = self.lock();
            (
                pages.and_then(|pages| spares.put_pages(pages)),
                ring.and_then(|ring| spares.put_ring(ring)),
            )
        };
        drop(unused);
        self.returned.notify();
    }
}

/// An owner's spares behind their own lock, shared with the backing its queues give back.
#[pin_data]
pub(crate) struct Reserve {
    #[pin]
    spares: Mutex<OwnerSpares>,
    /// Woken when backing comes back: the device's compute channel waiters.
    returned: Arc<crate::g17::availability::Availability>,
}

impl Reserve {
    pub(crate) fn new(returned: Arc<crate::g17::availability::Availability>) -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                spares <- new_mutex!(Spares::new(), "g17::compute::Reserve"),
                returned,
            }),
            GFP_KERNEL,
        )
    }
}

#[kunit_tests(asahi_g17_compute_reserve)]
mod tests {
    use super::*;
    use core::sync::atomic::{AtomicUsize, Ordering};

    /// Test items freed so far. KUnit runs a suite's cases one after another.
    static FREED: AtomicUsize = AtomicUsize::new(0);

    /// Pages of `0` blocks; `1` tells sizes that do not compare apart (M5's two block sizes).
    struct Pages(usize, u8);
    impl Drop for Pages {
        fn drop(&mut self) {
            FREED.fetch_add(1, Ordering::Relaxed);
        }
    }
    impl Capacity for Pages {
        fn fits(&self, required: ComputeCapacity) -> bool {
            matches!(required, ComputeCapacity::Blocks(blocks) if self.1 == 0 && self.0 >= blocks)
        }
        fn covers(&self, other: &Self) -> bool {
            self.1 == other.1 && self.0 >= other.0
        }
    }
    struct Ring;
    impl Drop for Ring {
        fn drop(&mut self) {
            FREED.fetch_add(1, Ordering::Relaxed);
        }
    }
    struct Kit;
    impl Drop for Kit {
        fn drop(&mut self) {
            FREED.fetch_add(1, Ordering::Relaxed);
        }
    }
    type Test = Spares<Pages, Ring, Kit>;

    fn freed() -> usize {
        FREED.load(Ordering::Relaxed)
    }

    #[test]
    fn moving_spares_frees_nothing() {
        let before = freed();
        let mut spares = Test::new();
        assert!(spares.is_empty());
        assert!(spares.put_pages(Pages(21, 0)).is_none());
        assert!(spares.put_ring(Ring).is_none());
        assert!(spares.put_kit(Kit).is_none());
        assert!(spares.fits(ComputeCapacity::Blocks(21)) && spares.has_ring() && spares.has_kit());
        assert!(!spares.fits(ComputeCapacity::Blocks(22)));
        let (pages, ring, kit) = (spares.take_pages(ComputeCapacity::Blocks(21)), spares.take_ring(),
            spares.take_kit());
        assert!(pages.is_some() && ring.is_some() && kit.is_some());
        assert!(spares.is_empty());
        // Back again, as a queue taken from its owner gives them back: still nothing freed.
        assert!(spares.put_pages(pages.unwrap()).is_none());
        assert!(spares.put_ring(ring.unwrap()).is_none());
        assert!(spares.put_kit(kit.unwrap()).is_none());
        assert_eq!(freed(), before);
        drop(spares);
        // Each spare is freed once.
        assert_eq!(freed(), before + 3);
    }

    #[test]
    fn the_smallest_fitting_pages_are_taken() {
        let mut spares = Test::new();
        for blocks in [30, 21, 24] {
            assert!(spares.put_pages(Pages(blocks, 0)).is_none());
        }
        assert_eq!(spares.take_pages(ComputeCapacity::Blocks(22)).map(|p| p.0), Some(24));
        assert_eq!(spares.take_pages(ComputeCapacity::Blocks(31)).map(|p| p.0), None);
        assert_eq!(spares.take_pages(ComputeCapacity::Blocks(21)).map(|p| p.0), Some(21));
        assert_eq!(spares.take_pages(ComputeCapacity::Blocks(21)).map(|p| p.0), Some(30));
        assert!(spares.is_empty());
    }

    #[test]
    fn a_full_owner_frees_only_covered_pages() {
        let mut spares = Test::new();
        // Two sizes that do not compare apart.
        for pages in [Pages(21, 0), Pages(21, 1), Pages(24, 1)] {
            assert!(spares.put_pages(pages).is_none());
        }
        // Full: a covered spare goes, never one that serves a need nothing else serves.
        let freed = spares.put_pages(Pages(40, 0)).unwrap();
        // Never one that serves a need nothing else serves.
        assert!(freed.1 == 0 || freed.0 == 21);
        assert!(spares.fits(ComputeCapacity::Blocks(40)));
        // Pages a spare covers are themselves what goes.
        let freed = spares.put_pages(Pages(21, 1)).unwrap();
        assert_eq!((freed.0, freed.1), (21, 1));
        assert!(spares.put_ring(Ring).is_none() && spares.put_ring(Ring).is_none()
            && spares.put_ring(Ring).is_none());
        // Rings beyond the channels are freed.
        assert!(spares.put_ring(Ring).is_some());
        assert!(spares.put_kit(Kit).is_none() && spares.put_kit(Kit).is_some());
    }

    #[test]
    fn an_owner_keeps_one_pages_per_channel() {
        let mut spares = Test::new();
        // Equal pages, one for each channel the owner may hold: all kept, so each can re-arm.
        for _ in 0..crate::g17::pairs::COMPUTE_CHANNELS_MAX {
            assert!(spares.put_pages(Pages(21, 0)).is_none());
        }
        // One more is covered by those kept: one goes, every channel still has its pages.
        assert!(spares.put_pages(Pages(21, 0)).is_some());
        for _ in 0..crate::g17::pairs::COMPUTE_CHANNELS_MAX {
            assert!(spares.take_pages(ComputeCapacity::Blocks(21)).is_some());
        }
        assert!(spares.is_empty());
    }

    #[test]
    fn taking_all_frees_each_spare_once() {
        let mut spares = Test::new();
        assert!(spares.put_pages(Pages(21, 0)).is_none());
        assert!(spares.put_ring(Ring).is_none());
        let before = freed();
        let all = spares.take_all();
        assert!(spares.is_empty());
        assert_eq!(freed(), before);
        drop(all);
        assert_eq!(freed(), before + 2);
        drop(spares);
        assert_eq!(freed(), before + 2);
    }
}
