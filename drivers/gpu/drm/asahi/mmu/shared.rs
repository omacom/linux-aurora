// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Shared-object identities for attachment ordering across user address spaces.
//! These records do not own mappings. The VM's job guard protects the mappings
//! while submission captures the intersecting object offsets. Mapping commits
//! hold the GPUVM exec lock through metadata updates, then release it. The lock
//! order is GPUVM exec followed by bindings; footprint readers take only bindings.

use super::*;
use crate::g17::{fw::kick::WriteRange, hazard::Footprint, Attachments};
use kernel::rbtree::{RBTree, RBTreeNode};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Binding {
    start: u64,
    end: u64,
    object: usize,
    offset: u64,
    bind_sequence: u64,
}

/// Disjoint shared-object VA intervals keyed by `start`.
///
/// Sparse external DMA-BUF workloads can maintain tens of thousands of
/// non-contiguous bindings in a single VM. Indexing by `start` in an `RBTree`
/// keeps per-bind range updates and `render_footprint()` intersection queries
/// `O(log N + k)` instead of scanning every binding linearly on each bind and
/// render submission.
struct BindingTree {
    tree: RBTree<u64, Binding>,
    len: usize,
    /// Latched if a tracking node allocation fails, keeping shared footprints
    /// conservative so an OOM can never drop a shared-object hazard.
    oom_overflow: bool,
}

impl BindingTree {
    fn new() -> Self {
        Self {
            tree: RBTree::new(),
            len: 0,
            oom_overflow: false,
        }
    }

    fn count_u32(&self) -> u32 {
        let n = self.len.min(u32::MAX as usize) as u32;
        if self.oom_overflow {
            n.max(1)
        } else {
            n
        }
    }

    fn insert_node(&mut self, node: RBTreeNode<u64, Binding>) {
        if self.tree.insert(node).is_none() {
            self.len += 1;
        }
    }

    /// Removes or trims any intervals overlapping `[address, end)`.
    ///
    /// Preserves non-overlapping prefixes/suffixes (with adjusted object
    /// offsets) so partial unmaps and sparse hole-punches retain accurate
    /// shared-object hazard tracking for the surviving sub-ranges.
    fn erase_range(&mut self, address: u64, end: u64) {
        if address >= end {
            return;
        }

        // At most one existing entry has `start < address` and `end > address`.
        let mut split_tail: Option<Binding> = None;
        if let Some(mut cursor) = self.tree.cursor_lower_bound_mut(&address) {
            if let Some((_, prev)) = cursor.peek_prev_mut() {
                if prev.end > address {
                    if prev.end > end {
                        split_tail = Some(Binding {
                            start: end,
                            end: prev.end,
                            object: prev.object,
                            offset: prev.offset.saturating_add(end - prev.start),
                            bind_sequence: prev.bind_sequence,
                        });
                    }
                    prev.end = address;
                }
            }
        } else if let Some(mut cursor) = self.tree.cursor_back_mut() {
            let (_, prev) = cursor.current_mut();
            if prev.end > address {
                if prev.end > end {
                    split_tail = Some(Binding {
                        start: end,
                        end: prev.end,
                        object: prev.object,
                        offset: prev.offset.saturating_add(end - prev.start),
                        bind_sequence: prev.bind_sequence,
                    });
                }
                prev.end = address;
            }
        }

        if let Some(tail) = split_tail {
            if let Ok(node) = RBTreeNode::new(tail.start, tail, GFP_KERNEL) {
                self.insert_node(node);
            } else {
                self.oom_overflow = true;
            }
            // Disjointness guarantees no other entry can overlap `[address, end)`.
            return;
        }

        let mut reinsert_tail: Option<RBTreeNode<u64, Binding>> = None;
        let mut cursor = self.tree.cursor_lower_bound_mut(&address);
        while let Some(c) = cursor {
            let entry = *c.current().1;
            if entry.start >= end {
                break;
            }
            if entry.end > end {
                let (_, node) = c.remove_current();
                let tail = Binding {
                    start: end,
                    end: entry.end,
                    object: entry.object,
                    offset: entry.offset.saturating_add(end - entry.start),
                    bind_sequence: entry.bind_sequence,
                };
                reinsert_tail = Some(node.into_reservation().into_node(end, tail));
                break;
            }
            let has_next = c.peek_next().is_some();
            let (next_cursor, _) = c.remove_current();
            self.len -= 1;
            cursor = if has_next { next_cursor } else { None };
        }

        if let Some(node) = reinsert_tail {
            if self.tree.insert(node).is_some() {
                self.len -= 1;
            }
        }
    }

    fn untrack_object_before(&mut self, object: usize, sequence: u64) {
        let mut cursor = self.tree.cursor_front_mut();
        while let Some(c) = cursor {
            let remove = {
                let entry = c.current().1;
                entry.object == object && entry.bind_sequence <= sequence
            };
            if remove {
                let has_next = c.peek_next().is_some();
                let (next_cursor, _) = c.remove_current();
                self.len -= 1;
                cursor = if has_next { next_cursor } else { None };
            } else {
                cursor = c.move_next();
            }
        }
    }

    fn visit_overlaps(&mut self, start: u64, end: u64, mut visit: impl FnMut(Binding)) {
        if start >= end {
            return;
        }
        if let Some(c) = self.tree.cursor_lower_bound_mut(&start) {
            if let Some((_, prev)) = c.peek_prev() {
                if prev.end > start {
                    visit(*prev);
                }
            }
            let mut cursor = Some(c);
            while let Some(c) = cursor {
                let entry = *c.current().1;
                if entry.start >= end {
                    break;
                }
                visit(entry);
                cursor = c.move_next();
            }
        } else if let Some(c) = self.tree.cursor_back() {
            let prev = *c.current().1;
            if prev.end > start {
                visit(prev);
            }
        }
    }
}

#[pin_data]
pub(super) struct SharedBindings {
    #[pin]
    bindings: Mutex<BindingTree>,
    count: AtomicU32,
}

impl SharedBindings {
    pub(super) fn new() -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                bindings <- new_mutex!(BindingTree::new(), "Shared attachment bindings"),
                count: AtomicU32::new(0),
            }),
            GFP_KERNEL,
        )
    }
}

impl Vm {
    pub(super) fn track_shared_binding(
        &self,
        gem: &gem::Object,
        address: u64,
        size: u64,
        offset: u64,
        single_page: bool,
        bind_sequence: u64,
    ) {
        let Some(shared) = &self.shared_bindings else {
            return;
        };
        if size == 0 {
            return;
        }
        let Some(end) = address.checked_add(size) else {
            return;
        };
        let external = !single_page && self.is_extobj(gem);
        if !external && shared.count.load(Ordering::Relaxed) == 0 {
            return;
        }
        let node = external
            .then(|| {
                RBTreeNode::new(
                    address,
                    Binding {
                        start: address,
                        end,
                        object: core::ptr::from_ref(gem) as usize,
                        offset,
                        bind_sequence,
                    },
                    GFP_KERNEL,
                )
                .ok()
            })
            .flatten();
        let mut bindings = shared.bindings.lock();
        bindings.erase_range(address, end);
        if external {
            if let Some(node) = node {
                bindings.insert_node(node);
            } else {
                bindings.oom_overflow = true;
            }
        }
        shared.count.store(bindings.count_u32(), Ordering::Relaxed);
    }

    pub(super) fn untrack_shared_range(&self, address: u64, size: u64) {
        let Some(shared) = &self.shared_bindings else {
            return;
        };
        if size == 0 || shared.count.load(Ordering::Relaxed) == 0 {
            return;
        }
        let Some(end) = address.checked_add(size) else {
            return;
        };
        let mut bindings = shared.bindings.lock();
        bindings.erase_range(address, end);
        shared.count.store(bindings.count_u32(), Ordering::Relaxed);
    }

    pub(crate) fn untrack_shared_object(&self, gem: &gem::Object) {
        self.untrack_shared_object_before(gem, u64::MAX);
    }

    pub(super) fn untrack_shared_object_before(&self, gem: &gem::Object, sequence: u64) {
        let Some(shared) = &self.shared_bindings else {
            return;
        };
        if shared.count.load(Ordering::Relaxed) == 0 {
            return;
        }
        let object = core::ptr::from_ref(gem) as usize;
        let mut bindings = shared.bindings.lock();
        bindings.untrack_object_before(object, sequence);
        shared.count.store(bindings.count_u32(), Ordering::Relaxed);
    }

    pub(crate) fn render_footprint(
        &self,
        attachments: &Attachments,
        whole: bool,
    ) -> Result<Option<Arc<Footprint>>> {
        if attachments.as_slice().is_empty() {
            return Ok(None);
        }
        let mut footprint = Footprint::new(self.id, whole);
        let mut bindings = self.shared_bindings.as_ref().and_then(|shared| {
            (shared.count.load(Ordering::Relaxed) != 0).then(|| shared.bindings.lock())
        });
        if bindings.as_ref().is_some_and(|b| b.oom_overflow) {
            footprint.mark_shared_overflow();
        }
        record_footprint(
            &mut footprint,
            attachments.as_slice(),
            bindings.as_deref_mut(),
        );
        drop(bindings);
        Ok(Some(Arc::new(footprint, GFP_KERNEL)?))
    }
}

/// Records every attachment range before any shared-object range: same-VM
/// overlap compares attachment ranges, so object ranges spend only the entries
/// left over and their overflow never displaces an attachment range.
fn record_footprint(
    footprint: &mut Footprint,
    attachments: &[WriteRange],
    bindings: Option<&mut BindingTree>,
) {
    for attachment in attachments {
        footprint.push_vm(attachment.va, attachment.va.saturating_add(attachment.size));
    }
    let Some(bindings) = bindings else {
        return;
    };
    for attachment in attachments {
        let end = attachment.va.saturating_add(attachment.size);
        bindings.visit_overlaps(attachment.va, end, |entry| {
            let first = entry.start.max(attachment.va);
            let last = entry.end.min(end);
            if first < last {
                let offset = entry.offset.saturating_add(first - entry.start);
                footprint.push_object(entry.object, offset, offset.saturating_add(last - first));
            }
        });
    }
}

#[kunit_tests(asahi_mmu_shared_bindings)]
mod shared_bindings_tests {
    use super::*;

    fn bind(tree: &mut BindingTree, start: u64, size: u64, object: usize, offset: u64, seq: u64) {
        let end = start + size;
        let node = RBTreeNode::new(
            start,
            Binding {
                start,
                end,
                object,
                offset,
                bind_sequence: seq,
            },
            GFP_KERNEL,
        )
        .unwrap();
        tree.erase_range(start, end);
        tree.insert_node(node);
    }

    #[test]
    fn partial_overlap_and_hole_punch_preserve_adjusted_offsets() {
        let mut tree = BindingTree::new();
        bind(&mut tree, 0x10000, 0x50000, 0x100, 0x2000, 1);
        assert_eq!(tree.len, 1);

        // Punch a hole in the middle: `[0x20000, 0x40000)`.
        tree.erase_range(0x20000, 0x40000);
        assert_eq!(tree.len, 2);

        let mut hits = [Binding { start: 0, end: 0, object: 0, offset: 0, bind_sequence: 0 }; 4];
        let mut count = 0usize;
        tree.visit_overlaps(0x0, 0x100000, |entry| {
            hits[count] = entry;
            count += 1;
        });
        assert_eq!(count, 2);
        assert_eq!(hits[0], Binding { start: 0x10000, end: 0x20000, object: 0x100, offset: 0x2000, bind_sequence: 1 });
        assert_eq!(hits[1], Binding { start: 0x40000, end: 0x60000, object: 0x100, offset: 0x32000, bind_sequence: 1 });

        // Partial overlap spanning across both pieces' inner edges trims both cleanly.
        bind(&mut tree, 0x18000, 0x30000, 0x200, 0x5000, 2);
        assert_eq!(tree.len, 3);
        count = 0;
        tree.visit_overlaps(0x10000, 0x60000, |entry| {
            hits[count] = entry;
            count += 1;
        });
        assert_eq!(count, 3);
        assert_eq!(hits[0], Binding { start: 0x10000, end: 0x18000, object: 0x100, offset: 0x2000, bind_sequence: 1 });
        assert_eq!(hits[1], Binding { start: 0x18000, end: 0x48000, object: 0x200, offset: 0x5000, bind_sequence: 2 });
        assert_eq!(hits[2], Binding { start: 0x48000, end: 0x60000, object: 0x100, offset: 0x3a000, bind_sequence: 1 });
    }

    #[test]
    fn visit_overlaps_respects_boundaries_and_tail_predecessor() {
        let mut tree = BindingTree::new();
        bind(&mut tree, 0x10000, 0x20000, 0x10, 0, 1);
        bind(&mut tree, 0x50000, 0x20000, 0x20, 0x4000, 2);

        // Exact non-overlapping boundaries before, between, and after return 0 hits.
        let mut count = 0usize;
        tree.visit_overlaps(0x0, 0x10000, |_| count += 1);
        tree.visit_overlaps(0x30000, 0x50000, |_| count += 1);
        tree.visit_overlaps(0x70000, 0x90000, |_| count += 1);
        assert_eq!(count, 0);

        // Query starting inside the last entry hits via `cursor_back()`.
        let mut last_hit = None;
        tree.visit_overlaps(0x60000, 0x80000, |entry| last_hit = Some(entry));
        assert_eq!(
            last_hit,
            Some(Binding { start: 0x50000, end: 0x70000, object: 0x20, offset: 0x4000, bind_sequence: 2 })
        );
    }

    #[test]
    fn untrack_object_before_prunes_only_older_entries_including_tail() {
        let mut tree = BindingTree::new();
        bind(&mut tree, 0x10000, 0x10000, 0x10, 0, 1);
        bind(&mut tree, 0x20000, 0x10000, 0x20, 0, 2);
        bind(&mut tree, 0x30000, 0x10000, 0x10, 0, 5);
        bind(&mut tree, 0x40000, 0x10000, 0x10, 0, 3);
        assert_eq!(tree.len, 4);

        // Removes seq=1 (front) and seq=3 (tail), keeps object 0x20 and seq=5.
        tree.untrack_object_before(0x10, 3);
        assert_eq!(tree.len, 2);

        let mut seqs = [0u64; 4];
        let mut n = 0usize;
        tree.visit_overlaps(0, 0x100000, |entry| {
            seqs[n] = entry.bind_sequence;
            n += 1;
        });
        assert_eq!(n, 2);
        assert_eq!(&seqs[..2], &[2, 5]);
    }

    fn range(va: u64, size: u64) -> WriteRange {
        WriteRange { va, size }
    }

    #[test]
    fn a_later_attachment_survives_shared_bindings_filling_the_footprint() {
        // The first attachment intersects more shared bindings than the
        // footprint holds; the second intersects none.
        let mut tree = BindingTree::new();
        for i in 0..40u64 {
            let object = 0x100 * (i as usize + 1);
            bind(&mut tree, 0x100000 + i * 0x1000, 0x1000, object, 0, 1);
        }
        let attachments = [range(0x100000, 40 * 0x1000), range(0x800000, 0x1000)];
        let mut a = Footprint::new(1, false);
        record_footprint(&mut a, &attachments, Some(&mut tree));

        // A same-VM render on the second attachment overlaps.
        let mut b = Footprint::new(1, false);
        record_footprint(&mut b, &[range(0x800800, 0x1000)], Some(&mut tree));
        assert!(a.overlaps(&b) && b.overlaps(&a));
        // Reserving two VA spans leaves room for 22 objects. The 23rd
        // previously fit before the second attachment was recorded.
        // Its alias in the same VM must still order against the first VA.
        bind(&mut tree, 0x900000, 0x1000, 0x100 * 23, 0, 2);
        let mut c = Footprint::new(1, false);
        record_footprint(&mut c, &[range(0x900000, 0x1000)], Some(&mut tree));
        assert!(a.overlaps(&c) && c.overlaps(&a));

        // Another VM's render on the 40th object, past the recorded ones, overlaps.
        let mut foreign = BindingTree::new();
        bind(&mut foreign, 0x200000, 0x1000, 0x100 * 40, 0, 1);
        let mut d = Footprint::new(2, false);
        record_footprint(&mut d, &[range(0x200000, 0x1000)], Some(&mut foreign));
        assert!(a.overlaps(&d) && d.overlaps(&a));
        // Without a shared object it stays concurrent.
        let mut e = Footprint::new(2, false);
        record_footprint(&mut e, &[range(0x800000, 0x1000)], None);
        assert!(!a.overlaps(&e) && !e.overlaps(&a));
    }

    #[test]
    fn every_attachment_range_is_recorded_beside_shared_bindings() {
        const ATTACHMENTS: usize = crate::microseq::MAX_ATTACHMENTS;
        let mut tree = BindingTree::new();
        let mut attachments = [range(0, 0); ATTACHMENTS];
        for (i, attachment) in attachments.iter_mut().enumerate() {
            let va = 0x1000000 * (i as u64 + 1);
            // Two shared bindings under each attachment's first half.
            bind(&mut tree, va, 0x1000, 0x100 * (2 * i + 1), 0, 1);
            bind(&mut tree, va + 0x1000, 0x1000, 0x100 * (2 * i + 2), 0, 1);
            *attachment = range(va, 0x4000);
        }
        let mut a = Footprint::new(1, false);
        record_footprint(&mut a, &attachments, Some(&mut tree));

        for i in 0..ATTACHMENTS as u64 {
            let va = 0x1000000 * (i + 1);
            // The unbound tail of each attachment orders a same-VM render.
            let mut b = Footprint::new(1, false);
            record_footprint(&mut b, &[range(va + 0x3fff, 0x10)], None);
            assert!(a.overlaps(&b) && b.overlaps(&a));
            // One byte past it, the pair stays concurrent.
            let mut c = Footprint::new(1, false);
            record_footprint(&mut c, &[range(va + 0x4000, 0x1000)], None);
            assert!(!a.overlaps(&c) && !c.overlaps(&a));
        }
    }

    #[test]
    fn a_range_ending_at_the_top_of_the_address_space_saturates() {
        let top = u64::MAX - 0xfff;
        let mut a = Footprint::new(1, false);
        record_footprint(&mut a, &[range(top, 0x2000), range(0x1000, 0)], None);
        let mut b = Footprint::new(1, false);
        record_footprint(&mut b, &[range(u64::MAX - 0x10, 0x8)], None);
        assert!(a.overlaps(&b) && b.overlaps(&a));
        // A zero-size range writes nothing.
        let mut c = Footprint::new(1, false);
        record_footprint(&mut c, &[range(0x1000, 0x1000)], None);
        assert!(!a.overlaps(&c));
    }
}
