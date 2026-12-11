// SPDX-License-Identifier: GPL-2.0-only
// Run the driver's batch, teardown and flush code with recorded invalidations and BO puts.
#![allow(dead_code)]
use std::cell::{RefCell, RefMut};
use std::collections::BTreeSet;
use std::ops::{Deref, DerefMut, Range};

const UAT_NUM_CTX: usize = 64;
const PAGE: u64 = 0x4000;
const UPPER: u64 = 1 << 63;

#[derive(Debug, Clone, PartialEq)]
enum Op {
    Sync,
    Range(u8, u64, u64),
    Asid(u8),
    Lock,
    PublishEpoch,
    ReleaseBacking,
}
thread_local!(static OPS: RefCell<Vec<Op>> = RefCell::new(Vec::new()));
fn record(op: Op) {
    OPS.with(|o| o.borrow_mut().push(op));
}

mod mem {
    use super::{record, Op};
    pub fn sync() {
        record(Op::Sync);
    }
    pub fn tlbi_asid(asid: u8) {
        record(Op::Asid(asid));
    }
    pub fn tlbi_range(asid: u8, va: usize, len: usize) {
        record(Op::Range(asid, va as u64, len as u64));
    }
    pub fn tlbi_range_or_asid(asid: u8, va: usize, len: usize) {
        record(Op::Range(asid, va as u64, len as u64));
    }
    /* mem */
}

#[derive(Default)]
struct KVec(Vec<(u64, u64)>);
const GFP_KERNEL: () = ();
impl KVec {
    fn new() -> Self {
        Self::default()
    }
    fn push(&mut self, range: (u64, u64), _: ()) -> Result {
        self.0.push(range);
        Ok(())
    }
}
impl Deref for KVec {
    type Target = Vec<(u64, u64)>;
    fn deref(&self) -> &Vec<(u64, u64)> {
        &self.0
    }
}
impl DerefMut for KVec {
    fn deref_mut(&mut self) -> &mut Vec<(u64, u64)> {
        &mut self.0
    }
}

#[derive(Clone, Copy, PartialEq)]
enum UatFirmware {
    Handoff,
    PublishedRoots { no_peer: bool },
}
impl UatFirmware {
    fn is_no_peer(&self) -> bool {
        matches!(self, UatFirmware::PublishedRoots { no_peer: true })
    }
}
struct Roots(u64);
impl Roots {
    fn contexts_naming_root(&self, _: u64, _: bool) -> u64 {
        self.0
    }
}
struct UatInner {
    firmware: UatFirmware,
    m4_adopted: bool,
    contexts: u64,
}
impl UatInner {
    fn lock(&self) -> Roots {
        Roots(self.contexts)
    }
}
struct VmInner {
    deferred_tlbi: Option<KVec>,
    uat_inner: UatInner,
    slot: Option<u32>,
    mappings: Vec<u64>,
}
impl VmInner {
    fn slot(&self) -> Option<u32> {
        self.slot
    }
    fn ttb(&self) -> u64 {
        0
    }
    fn tlbi_range(&self, asid: u8, iova: u64, size: usize) {
        record(Op::Range(asid, iova, size as u64));
    }
    fn tlbi_contexts_naming_root(&self, _: u64, _: usize) {
        panic!("teardown issued an immediate invalidation");
    }

    fn mapping_addition(&self) -> Mutation {
        Mutation
    }

    fn unmap_gpuva(&mut self, address: u64) -> Result {
        if address == 0 {
            return Err(1);
        }
        self.invalidate_or_defer(address, PAGE);
        Ok(())
    }

    fn unmap_all(&mut self, unmap: impl Fn(&mut Self, u64) -> Result) -> Result {
        for address in self.mappings.clone() {
            unmap(self, address)?;
        }
        Ok(())
    }

    /* invalidate */
    /* flush */
}

/* merge */

/// Flushes `ranges` with slot 7 and contexts 3 and 9 naming the root.
fn flush(ranges: &[(u64, u64)], firmware: UatFirmware) -> Vec<Op> {
    OPS.with(|o| o.borrow_mut().clear());
    let mut vm = VmInner {
        deferred_tlbi: Some(KVec(ranges.to_vec())),
        uat_inner: UatInner {
            firmware,
            m4_adopted: false,
            contexts: (1 << 3) | (1 << 9),
        },
        slot: Some(7),
        mappings: Vec::new(),
    };
    vm.flush_deferred_tlbi();
    assert!(vm.deferred_tlbi.is_none());
    OPS.with(|o| o.borrow().clone())
}

fn pages(ranges: &[(u64, u64)]) -> BTreeSet<u64> {
    ranges
        .iter()
        .flat_map(|&(a, s)| (a / PAGE..(a + s).div_ceil(PAGE)).map(|p| p * PAGE))
        .collect()
}

/// Every input page is invalidated for each ASID, and range operations reach nothing else.
fn check_cover(ranges: &[(u64, u64)], ops: &[Op]) {
    let want = pages(ranges);
    for asid in [7u8, 3, 9] {
        if ops.contains(&Op::Asid(asid)) {
            continue;
        }
        let got: Vec<_> = ops
            .iter()
            .filter_map(|op| match *op {
                Op::Range(a, va, len) if a == asid => Some((va, len)),
                _ => None,
            })
            .collect();
        assert_eq!(pages(&got), want, "ASID {asid}");
    }
}

fn ranges_of(ops: &[Op], asid: u8) -> usize {
    ops.iter()
        .filter(|op| matches!(op, Op::Range(a, ..) if *a == asid))
        .count()
}

const PUBLISHED: UatFirmware = UatFirmware::PublishedRoots { no_peer: false };

#[test]
fn adjacent_tiles_merge_into_one_range() {
    // 1024 adjacent tiles, unbound in reverse order.
    let ranges: Vec<_> = (0..1024u64)
        .rev()
        .map(|i| (0x100_0000 + i * PAGE, PAGE))
        .collect();
    let ops = flush(&ranges, PUBLISHED);
    let span = Op::Range(7, 0x100_0000, 1024 * PAGE);
    assert_eq!(ops.iter().filter(|op| **op == span).count(), 1);
    for asid in [7, 3, 9] {
        assert_eq!(ranges_of(&ops, asid), 1);
    }
    check_cover(&ranges, &ops);
}

#[test]
fn unsorted_and_overlapping_ranges_merge_to_their_union() {
    let ranges = [
        (0x40_0000, 0x8000),
        (0x10_0000, 0x4000),
        (0x40_4000, 0x10000),
        (0x10_0000, 0x4000),
        (0x20_0000, 0x4000),
        (0x10_4000, 0x4000),
        (0x41_0000, 0),
    ];
    let ops = flush(&ranges, PUBLISHED);
    let slot: Vec<_> = ops
        .iter()
        .filter(|op| matches!(op, Op::Range(7, ..)))
        .cloned()
        .collect();
    assert_eq!(
        slot,
        [
            Op::Range(7, 0x10_0000, 0x8000),
            Op::Range(7, 0x20_0000, 0x4000),
            Op::Range(7, 0x40_0000, 0x14000)
        ]
    );
    check_cover(&ranges, &ops);
}

#[test]
fn more_than_64_merged_ranges_flush_each_asid_whole() {
    let gaps = |n: u64| -> Vec<_> { (0..n).map(|i| (0x100_0000 + i * 2 * PAGE, PAGE)).collect() };
    let ops = flush(&gaps(64), PUBLISHED);
    assert!(!ops.iter().any(|op| matches!(op, Op::Asid(_))));
    assert_eq!(ranges_of(&ops, 7), 64);
    let ops = flush(&gaps(65), PUBLISHED);
    assert_eq!(
        ops.iter().filter(|op| matches!(op, Op::Range(..))).count(),
        0
    );
    assert_eq!(
        ops.iter()
            .filter(|op| matches!(op, Op::Asid(_)))
            .cloned()
            .collect::<Vec<_>>(),
        [Op::Asid(7), Op::Asid(3), Op::Asid(9)]
    );
    // 130 tiles that merge into 65 runs also take the cutoff.
    let pairs: Vec<_> = (0..65u64)
        .flat_map(|i| {
            [
                (0x100_0000 + i * 3 * PAGE + PAGE, PAGE),
                (0x100_0000 + i * 3 * PAGE, PAGE),
            ]
        })
        .collect();
    assert!(flush(&pairs, PUBLISHED)
        .iter()
        .all(|op| !matches!(op, Op::Range(..))));
    // Under Handoff without adopted M4 roots only the slot is flushed.
    assert_eq!(
        flush(&gaps(65), UatFirmware::Handoff)
            .iter()
            .filter(|op| matches!(op, Op::Asid(_)))
            .count(),
        1
    );
}

#[test]
fn upper_half_ranges_are_never_flushed_by_asid() {
    let ranges: Vec<_> = (0..100u64).map(|i| (UPPER + i * 2 * PAGE, PAGE)).collect();
    let ops = flush(&ranges, PUBLISHED);
    assert!(!ops.iter().any(|op| matches!(op, Op::Asid(_))));
    check_cover(&ranges, &ops);
}

#[test]
fn barriers_bracket_the_slot_and_context_flushes() {
    let ops = flush(
        &[(0x10_0000, PAGE)],
        UatFirmware::PublishedRoots { no_peer: true },
    );
    assert_eq!(ops.first(), Some(&Op::Sync));
    assert_eq!(ops.last(), Some(&Op::Sync));
    assert!(flush(&[], PUBLISHED).is_empty());
}

#[test]
fn random_batches_invalidate_every_unmapped_page() {
    let mut seed = 0x2545_f491_4f6c_dd1d_u64;
    let mut rand = |n: u64| {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (seed >> 33) % n
    };
    for _ in 0..2000 {
        let ranges: Vec<_> = (0..rand(150) + 1)
            .map(|_| (0x100_0000 + rand(400) * PAGE, (rand(4) + 1) * PAGE))
            .collect();
        let ops = flush(&ranges, PUBLISHED);
        check_cover(&ranges, &ops);
        assert!(ranges_of(&ops, 7) <= 64 && ranges_of(&ops, 7) <= ranges.len());
    }
}

type Result = std::result::Result<(), i32>;
struct Mutation;
impl Drop for Mutation {
    fn drop(&mut self) {
        record(Op::PublishEpoch);
    }
}

/* batch */

impl UnmapBatch for RefMut<'_, VmInner> {
    fn inner(&mut self) -> &mut VmInner {
        self
    }
}

mod bind {
    pub struct PreparedUserUnmap(pub u64);
}

struct GpuVm(RefCell<VmInner>);
impl GpuVm {
    fn lock_inner(&self) -> RefMut<'_, VmInner> {
        record(Op::Lock);
        self.0.borrow_mut()
    }
}

struct Vm {
    gpuvm: GpuVm,
}
impl Vm {
    fn new(mappings: Vec<u64>, slot: Option<u32>, contexts: u64) -> Self {
        OPS.with(|ops| ops.borrow_mut().clear());
        Self {
            gpuvm: GpuVm(RefCell::new(VmInner {
                deferred_tlbi: None,
                uat_inner: UatInner {
                    firmware: PUBLISHED,
                    m4_adopted: false,
                    contexts,
                },
                slot,
                mappings,
            })),
        }
    }

    fn enter_retirement_residency(&self) {}
    fn untrack_shared_range(&self, _: u64, _: u64) {}
    fn bo_deferred_cleanup(&self) {
        assert!(self.gpuvm.0.borrow().deferred_tlbi.is_none());
        record(Op::ReleaseBacking);
    }

    fn unmap_prepared_locked(
        &self,
        vm: &mut VmInner,
        unmap: &mut bind::PreparedUserUnmap,
    ) -> Result {
        vm.unmap_gpuva(unmap.0)
    }

    /* close */
    /* drain */
}

#[test]
fn close_flushes_partial_progress_before_releasing_backing() {
    let mut addresses: Vec<_> = (1..=80).map(|i| i * 2 * PAGE).collect();
    // Fail on the final GPUVA, after removing enough disjoint ranges for an ASID flush.
    addresses.push(0);
    let vm = Vm::new(addresses, Some(7), (1 << 7) | (1 << 9));
    assert_eq!(vm.unmap_user_ranges_now(0..256 * PAGE, 0..0), Err(1));
    OPS.with(|ops| {
        assert_eq!(
            *ops.borrow(),
            [
                Op::Lock,
                Op::Sync,
                Op::Asid(7),
                Op::Sync,
                Op::Sync,
                Op::Asid(9),
                Op::Sync,
                Op::PublishEpoch,
                Op::ReleaseBacking,
            ]
        );
    });
}

#[test]
fn drain_flushes_all_accepted_ranges_even_after_an_error() {
    let vm = Vm::new(Vec::new(), None, 1 << 3);
    let mut unmaps: Vec<_> = [2 * PAGE, 0, 3 * PAGE].map(bind::PreparedUserUnmap).into();
    assert_eq!(vm.drain_unmaps(&mut unmaps), Err(1));
    vm.bo_deferred_cleanup();
    OPS.with(|ops| {
        assert_eq!(
            *ops.borrow(),
            [
                Op::Lock,
                Op::Sync,
                Op::Range(3, 2 * PAGE, 2 * PAGE),
                Op::Sync,
                Op::PublishEpoch,
                Op::ReleaseBacking,
            ]
        );
    });
}

#[test]
fn unbound_and_empty_teardown_reset_the_batch() {
    let vm = Vm::new(vec![PAGE], None, 0);
    vm.unmap_user_ranges_now(0..2 * PAGE, 0..0).unwrap();
    OPS.with(|ops| {
        assert_eq!(
            *ops.borrow(),
            [Op::Lock, Op::Sync, Op::PublishEpoch, Op::ReleaseBacking,]
        )
    });
    let vm = Vm::new(Vec::new(), Some(7), 1 << 7);
    vm.drain_unmaps(&mut []).unwrap();
    vm.unmap_user_ranges_now(0..PAGE, 0..0).unwrap();
    OPS.with(|ops| {
        assert_eq!(
            *ops.borrow(),
            [Op::Lock, Op::PublishEpoch, Op::ReleaseBacking]
        )
    });
}
