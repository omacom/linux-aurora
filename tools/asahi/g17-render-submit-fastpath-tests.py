#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host tests for the G17 render-submit CPU fast paths:

1. `admission::State` maintains an `occupied` bitmask in `set_owner()` and scans
   only occupied/live slots across `has_live_owner`, `owner_released`,
   `owner_quarantine`, `acquire_for`, `wide`, `mark_wide`, `retained`,
   `release_owner`, and `Pool::try_acquire_render`.
2. `Completion::scheduler_fence_status()` inspects the private `CompletionFence`
   without a `dma_fence_get`/`dma_fence_put` round-trip, and render dependency
   collection uses it plus `prefix.is_none()` short-circuits.
3. `Programs` stores up to `RENDER_INLINE_CAP` compact render program demand
   entries inline inside `Arc<Programs>` and retains validated `stage_scs`.
"""

import argparse
import os
import re
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
G17 = ROOT / 'drivers/gpu/drm/asahi/g17'


def item(source: str, anchor: str) -> str:
    at = source.index(anchor)
    begin = source.index('{', at)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[at:end]


MUTATIONS = {
    'drop-occupied-set': (
        'admission.rs',
        'if owner != 0 {\n            self.occupied |= bit;\n        } else {',
        'if owner != 0 {\n        } else {',
    ),
    'drop-occupied-clear': (
        'admission.rs',
        '} else {\n            self.occupied &= !bit;\n        }',
        '} else {\n        }',
    ),
    'try-acquire-skips-quarantine': (
        'admission.rs',
        '|| state.owner_quarantine(owner).is_some()\n',
        '',
    ),
    'dep-status-uses-fence-clone': (
        'dependencies.rs',
        'let status = packet.completion.scheduler_fence_status();',
        'let status = job::fence_status(&packet.completion.scheduler_fence());',
    ),
    'status-ignores-terminal': (
        'completion.rs',
        'let fence = self.terminal.as_ref().unwrap_or(&self.output.output().fence);',
        'let fence = &self.output.output().fence;',
    ),
    'programs-drop-stage-scs': (
        'render_resources.rs',
        'let stage_scs = if has_scs {',
        'let stage_scs = if false {',
    ),
    'programs-always-heap': (
        'render_resources.rs',
        'let mut many = if count > RENDER_INLINE_CAP {',
        'let mut many = if count > 0 {',
    ),
}


def check_sources(admission: str, completion: str, deps: str, resources: str) -> None:
    status_fn = item(completion, 'pub(crate) fn scheduler_fence_status(')
    assert 'asahi_g17_completion_fence_status(fence.raw())' in status_fn, (
        'scheduler_fence_status must use asahi_g17_completion_fence_status'
    )
    assert 'Fence::from_fence' not in status_fn, (
        'scheduler_fence_status must not take a dma_fence reference'
    )
    for fn_name in (
        'pub(crate) fn collect(',
        'pub(crate) fn collect_tiling(',
        'pub(crate) fn collect_dependencies(',
        'pub(crate) fn collect_tiling_dependencies(',
    ):
        body = item(deps, fn_name)
        assert 'prefix.is_none()' in body, f'{fn_name} must short-circuit when prefix is None'

    assert 'stage_scs: Option<KBox<[StageScratch; 2]>>' in resources, (
        'Programs must retain validated stage_scs'
    )
    assert 'fn compute_stage_scs(' not in resources, (
        'Programs must not re-parse stage_scs after parse_v2'
    )
    try_acq = item(admission, 'pub(crate) fn try_acquire_render(')
    assert 'state.refusal(owner)' not in try_acq, (
        'try_acquire_render must avoid redundant refusal()/has_live_owner() scan'
    )


def run_rust_fixture(admission: str, completion: str, deps: str, resources: str) -> None:
    hw = (ROOT / 'drivers/gpu/drm/asahi/hw/t8140.rs').read_text()
    constants = '\n'.join(
        re.search(r'pub\(crate\) const ' + name + r': [^;]+;', hw).group(0)
        for name in ['RENDER_SLOTS', 'RENDER_PAIRS_MAX', 'RENDER_DEPTH']
    )
    pairs = (G17 / 'pairs.rs').read_text()
    at = pairs.index('const SIBLING_BACKLOG')
    backlog = pairs[at:pairs.index('\n}\n', pairs.index('fn sibling_backlog', at)) + 3]

    state_methods = '\n'.join(
        item(admission, name)
        for name in [
            'const fn new(',
            'fn owns_live(',
            'fn has_live_owner(',
            'fn live_owners(',
            'fn live_siblings(',
            'fn exhausted(',
            'fn owner_quarantine(',
            'fn owner_released(',
            'fn refusal(',
            'fn advance(',
            'fn set_owner(',
            'fn take_idle(',
            'fn acquire(',
            'fn acquire_for(',
            'fn acquire_for_burst(',
            'fn unavailable_released(',
            'fn reclaimable_siblings_in(',
            'fn reclaimable_siblings(',
            'fn promotes_reclaimable_sibling(',
            'fn can_lease_slot(',
            'fn total_pair_demand(',
            'fn pair_demand(',
            'fn claim_sibling(',
            'fn can_reassign_unused_spare(',
            'fn reassign_unused_spare(',
            'fn release_unused_sibling(',
            'fn warmable_sibling(',
            'fn borrow_warm_sibling(',
            'fn cancel_empty_slot(',
            'fn plan(',
            'fn can_pick_for(',
            'fn wide(',
            'fn mark_wide(',
            'fn pick_for(',
            'fn pick_for_burst(',
            'fn usable(',
            'fn join_for(',
            'fn record(',
            'fn release(',
            'fn retained(',
        ]
    )
    queues_fn = item(admission, 'pub(crate) fn queues(')
    queue_count_fn = item(admission, 'fn queue_count(')
    try_acquire = item(admission, 'pub(crate) fn try_acquire_render(')
    release_owner = item(admission, 'pub(crate) fn release_owner(')

    status_fn = item(completion, 'pub(crate) fn scheduler_fence_status(')
    # Strip edition-2024 `unsafe extern "C"` to edition-2021 `extern "C"` for host rustc compatibility.
    status_fn = status_fn.replace('unsafe extern "C"', 'extern "C"')
    include_fn = item(deps, 'fn include(')

    p_entry = item(resources, 'struct ProgramDemandEntry {')
    p_entry_impl = item(resources, 'impl ProgramDemandEntry {')
    r_storage = item(resources, 'enum RenderEntryStorage {')
    r_storage_impl = item(resources, 'impl RenderEntryStorage {')
    programs_struct = item(resources, 'pub(crate) struct Programs {')
    parse_v2_fn = item(resources, 'pub(crate) fn parse_v2(').replace(
        'crate::file::DRM_ASAHI_RENDER_PROGRAM_TASK',
        'uapi::DRM_ASAHI_RENDER_PROGRAM_TASK',
    )
    validate_fn = item(resources, 'fn validate(')
    intersection_fn = item(resources, 'fn intersection(')
    inline_cap_const = re.search(r'const RENDER_INLINE_CAP: usize = \d+;', resources).group(0)

    code = r'''
#![allow(dead_code, unused_variables, unused_imports, unused_unsafe)]
use std::sync::{
    Arc, Mutex, MutexGuard,
    atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
};

type Result<T = ()> = std::result::Result<T, i32>;
const EIO: i32 = -5;
const EINVAL: i32 = -22;
const ENOSPC: i32 = -28;
const GFP_KERNEL: u32 = 0;
const GFP_KERNEL_ACCOUNT: u32 = 0;

mod cfg {
''' + constants + r'''
}
mod g17 {
    pub mod pairs {
        use std::sync::atomic::{AtomicU8, Ordering::Relaxed};
''' + backlog + r'''
    }
    pub mod capacity {
        pub enum Site { RenderSlots }
        pub fn refused(_: Site) -> i32 { -28 }
    }
    pub mod trace {
        pub fn teardown(_: u64, _: u64, _: u64, _: u64) {}
    }
}
mod hazard {
    pub struct Live<'a> {
        pub owner: u64, pub sequence: u64, pub slot: Option<u8>,
        pub ticket: u64, pub footprint: &'a (), pub quarantined: bool,
    }
    pub fn plan<'a>(
        _: u64, _: Option<u64>, _: Option<u64>, _: &(), _: impl Iterator<Item = Live<'a>>,
    ) -> super::Plan { super::Plan::Any }
}
type KVec<T> = Vec<T>;
trait KVecPush<T> { fn push_k(&mut self, value: T, _: u32) -> Result; }
impl<T> KVecPush<T> for Vec<T> {
    fn push_k(&mut self, value: T, _: u32) -> Result { self.push(value); Ok(()) }
}
#[derive(Clone, Copy)]
pub(crate) struct Request<'a> {
    pub footprint: &'a (),
    pub sequence: u64,
    pub prefix: Option<u64>,
    pub spread: bool,
}
struct InFlight {
    owner: u64, sequence: u64, slot: Option<u8>, ticket: u64,
    footprint: (), fragment: Option<()>, published_order: Option<u64>,
    parked: bool, later_consumer_executed: bool,
}
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Plan { Wait, Pair(u8), Join(u8), Any }
pub(crate) struct RenderLease {
    pool: Arc<Pool>,
    pub slot: u8,
    record: Option<(u64, u64)>,
}
impl Drop for RenderLease {
    fn drop(&mut self) { self.pool.state.lock().release(self.slot); }
}
''' + item(admission, 'struct State {') + '\nimpl State {\n' + re.search(
        r'    const MASK: u64 = .*;', admission
    ).group(0) + '\n' + state_methods.replace(
        'crate::g17::', 'g17::'
    ).replace(
        'self.footprints\n            .push(', 'self.footprints.push_k('
    ).replace(
        '#[cfg(CONFIG_KUNIT = "y")]', ''
    ) + r'''
}
struct Lock(Mutex<State>);
impl Lock { fn lock(&self) -> MutexGuard<'_, State> { self.0.lock().unwrap() } }
pub(crate) struct Pool { state: Lock, queues: AtomicU64 }
impl Pool {
    fn new() -> Arc<Self> {
        Arc::new(Self { state: Lock(Mutex::new(State::new())), queues: AtomicU64::new(1) })
    }
    fn returned(&self) {}
    fn notify_queue_waiters(&self) {}
''' + queues_fn + '\n' + queue_count_fn + '\n' + try_acquire + '\n' + release_owner + r'''
}

fn check_occupied(state: &State) {
    let expected = state.owners.iter().enumerate().fold(0u64, |bits, (slot, owner)| {
        bits | if *owner != 0 { 1u64 << slot } else { 0 }
    });
    assert_eq!(state.occupied, expected, "occupied mask diverged from owners[]");
    assert_eq!(state.retained(), expected & State::MASK);
}

fn test_admission() {
    let pool = Pool::new();
    assert!(pool.try_acquire_render(1, 2, None).unwrap().is_none());

    let first = pool.state.lock().acquire_for(1, 2, 1).expect("first slot");
    check_occupied(&pool.state.lock());
    assert!(pool.state.lock().has_live_owner(1));
    assert_eq!(pool.state.lock().live_owners(), 1);
    assert_eq!(pool.state.lock().live_siblings(), 1);

    let early = pool.try_acquire_render(1, 2, None).unwrap().expect("early lease");
    assert_eq!(early.slot, first);
    drop(early);

    let sib = (1..cfg::RENDER_SLOTS)
        .find(|slot| *slot != usize::from(first) && pool.state.lock().owns_live(1, *slot))
        .expect("sibling slot");
    pool.state.lock().quarantined |= 1u64 << sib;
    assert!(
        pool.try_acquire_render(1, 2, None).unwrap().is_none(),
        "quarantined sibling must block try_acquire_render"
    );
    pool.state.lock().quarantined = 0;

    assert!(pool.state.lock().release_unused_sibling(sib as u8, Some(1), false));
    check_occupied(&pool.state.lock());
    assert_eq!(pool.state.lock().occupied & (1u64 << sib), 0);
    let second = pool.state.lock().acquire_for(2, 1, 2).expect("second owner");
    assert_eq!(usize::from(second), sib);
    check_occupied(&pool.state.lock());
    assert!(pool.state.lock().cancel_empty_slot(second, 2));
    check_occupied(&pool.state.lock());
    pool.state.lock().release(second);

    pool.state.lock().release(first);
    pool.release_owner(1);
    check_occupied(&pool.state.lock());
    assert!(pool.state.lock().owner_released(1));
    assert!(pool.try_acquire_render(1, 2, None).unwrap().is_none());
}

// --- Part 2: Completion::scheduler_fence_status() + Dependencies::include() ---
mod bindings {
    #[repr(C)]
    pub struct dma_fence {
        pub status: i32,
    }
}

#[no_mangle]
pub unsafe extern "C" fn asahi_g17_completion_fence_status(fence: *mut bindings::dma_fence) -> i32 {
    unsafe { (*fence).status }
}

mod dep_test {
    use super::{Arc, AtomicBool, AtomicUsize, Ordering, Result, bindings};

    pub static FENCE_CLONES: AtomicUsize = AtomicUsize::new(0);

    pub struct RawFence {
        raw: Box<bindings::dma_fence>,
    }
    impl RawFence {
        pub fn new(status: i32) -> Self {
            Self { raw: Box::new(bindings::dma_fence { status }) }
        }
        pub fn raw(&self) -> *mut bindings::dma_fence {
            (&*self.raw) as *const bindings::dma_fence as *mut bindings::dma_fence
        }
    }

    pub struct Fence {
        pub status: i32,
    }
    pub struct Output {
        pub fence: RawFence,
    }
    pub struct HostOutput(Output);
    impl HostOutput {
        pub fn output(&self) -> &Output { &self.0 }
    }
    pub struct VmStatus;

    pub struct Completion {
        pub output: HostOutput,
        pub terminal: Option<RawFence>,
        pub status: Arc<VmStatus>,
        pub fw_consumer: AtomicBool,
    }
    impl Completion {
        pub fn status(&self) -> &Arc<VmStatus> { &self.status }
        pub fn note_firmware_consumer(&self) { self.fw_consumer.store(true, Ordering::Release); }
        pub fn scheduler_fence(&self) -> Fence {
            FENCE_CLONES.fetch_add(1, Ordering::AcqRel);
            let f = self.terminal.as_ref().unwrap_or(&self.output.output().fence);
            Fence { status: f.raw.status }
        }
''' + status_fn + r'''
    }

    pub mod job {
        use super::{Arc, Completion, Fence};
        pub struct Order { pub sequence: u64 }
        impl Order {
            pub fn contains(prefix: Option<u64>, sequence: u64) -> bool {
                prefix.is_some_and(|p| sequence <= p)
            }
        }
        pub struct Packet {
            pub order: Order,
            pub completion: Arc<Completion>,
        }
        pub fn fence_status(fence: &Fence) -> i32 { fence.status }
    }

    pub struct Frontier {
        pub seen: Vec<(u64, i32, u64)>,
    }
    impl Frontier {
        pub fn include(&mut self, _prefix: Option<u64>, seq: u64, status: i32, word: u64) -> Result {
            self.seen.push((seq, status, word));
            Ok(())
        }
    }

    use job::Packet;
''' + include_fn + r'''

    pub fn run() {
        let vm = Arc::new(VmStatus);
        // Terminal fence takes precedence over output fence when present.
        let with_term = Arc::new(Completion {
            output: HostOutput(Output { fence: RawFence::new(0) }),
            terminal: Some(RawFence::new(-5)),
            status: vm.clone(),
            fw_consumer: AtomicBool::new(false),
        });
        assert_eq!(
            with_term.scheduler_fence_status(),
            -5,
            "scheduler_fence_status must prefer terminal fence over output fence"
        );

        let without_term = Arc::new(Completion {
            output: HostOutput(Output { fence: RawFence::new(1) }),
            terminal: None,
            status: vm.clone(),
            fw_consumer: AtomicBool::new(false),
        });
        assert_eq!(without_term.scheduler_fence_status(), 1);

        // include() must query status without cloning scheduler_fence().
        FENCE_CLONES.store(0, Ordering::Release);
        let pkt_unsignaled = Arc::new(Packet {
            order: job::Order { sequence: 3 },
            completion: Arc::new(Completion {
                output: HostOutput(Output { fence: RawFence::new(0) }),
                terminal: None,
                status: vm.clone(),
                fw_consumer: AtomicBool::new(false),
            }),
        });
        let pkt_signaled = Arc::new(Packet {
            order: job::Order { sequence: 4 },
            completion: without_term,
        });
        let mut frontier = Frontier { seen: Vec::new() };
        include(&mut frontier, &vm, Some(10), &pkt_unsignaled, 0x11, true).unwrap();
        include(&mut frontier, &vm, Some(10), &pkt_signaled, 0x22, true).unwrap();
        assert_eq!(
            FENCE_CLONES.load(Ordering::Acquire),
            0,
            "render dependency include() must not clone scheduler_fence()"
        );
        assert_eq!(frontier.seen, vec![(3, 0, 0x11), (4, 1, 0x22)]);
        assert!(pkt_unsignaled.completion.fw_consumer.load(Ordering::Acquire));
        assert!(!pkt_signaled.completion.fw_consumer.load(Ordering::Acquire));
    }
}

// --- Part 3: Programs::parse_v2() inline RenderEntryStorage ---
mod res_test {
    use super::{EINVAL, GFP_KERNEL_ACCOUNT, Result};
    use std::mem::size_of;

    pub mod uapi {
        pub const DRM_ASAHI_RENDER_PROGRAM_SCS: u32 = 1 << 0;
        pub const DRM_ASAHI_RENDER_PROGRAM_MESH: u32 = 1 << 1;
        pub const DRM_ASAHI_RENDER_PROGRAM_OBJECT: u32 = 1 << 2;
        pub const DRM_ASAHI_RENDER_PROGRAM_TASK: u32 = 1 << 3;

        #[repr(C)]
        #[derive(Clone, Copy, Default)]
        pub struct drm_asahi_render_program {
            pub stage: u32,
            pub primary_bytes: u32,
            pub secondary_bytes: u32,
            pub linked_bytes: u32,
            pub minimum_primary_bytes: u32,
            pub auxiliary_count: u32,
            pub threadgroup_bytes: u32,
            pub imageblock_bytes: u32,
            pub multisample_bytes: u32,
            pub flags: u32,
        }

        #[repr(C)]
        #[derive(Clone, Copy, Default)]
        pub struct drm_asahi_render_program_v2 {
            pub legacy: drm_asahi_render_program,
            pub threads: u32,
            pub usage_flags: u32,
            pub scs_layout: u64,
            pub auxiliary_allocation: u32,
            pub reserved: u32,
            pub intersection_pool: u64,
            pub intersection_pool_bytes: u64,
            pub intersection_first: u32,
            pub intersection_count: u32,
            pub intersection_default_program: u64,
            pub intersection_default_control: u64,
        }
    }

    pub struct KVVec<T>(Vec<T>);
    impl<T> KVVec<T> {
        pub fn with_capacity(cap: usize, _: u32) -> Result<Self> { Ok(Self(Vec::with_capacity(cap))) }
        pub fn push(&mut self, v: T, _: u32) -> Result { self.0.push(v); Ok(()) }
        pub fn as_slice(&self) -> &[T] { self.0.as_slice() }
    }
    pub struct KBox<T>(Box<T>);
    impl<T> KBox<T> {
        pub fn new(v: T, _: u32) -> Result<Self> { Ok(Self(Box::new(v))) }
    }

    #[derive(Clone, Copy, PartialEq, Eq)]
    pub struct ScratchRequest(u64);
    impl ScratchRequest {
        pub const NONE: Self = Self(0);
        pub fn new(layout: u64) -> Result<Self> { Ok(Self(layout)) }
        pub fn enabled(&self) -> bool { self.0 != 0 }
    }

    #[derive(Clone, Copy, PartialEq, Eq)]
    pub struct IntersectionTables(bool);
    impl IntersectionTables {
        pub const NONE: Self = Self(false);
        pub fn new(pool: u64, _: u64, _: u32, _: u32, _: u64, _: u64) -> Result<Self> {
            Ok(Self(pool != 0))
        }
        pub fn enabled(&self) -> bool { self.0 }
    }

    #[derive(Clone, Copy, PartialEq, Eq)]
    pub struct StageScratch {
        pub scratch: ScratchRequest,
        pub intersection: IntersectionTables,
        pub auxiliary_allocation: u32,
    }
    impl StageScratch {
        pub const NONE: Self = Self {
            scratch: ScratchRequest::NONE,
            intersection: IntersectionTables::NONE,
            auxiliary_allocation: 0,
        };
    }

    pub struct Reader<'a>(&'a [u8]);
    impl<'a> Reader<'a> {
        pub fn new(bytes: &'a [u8]) -> Self { Self(bytes) }
        pub fn read<T: Copy>(&mut self) -> Result<T> {
            let sz = size_of::<T>();
            if self.0.len() < sz { return Err(EINVAL); }
            let val = unsafe { std::ptr::read_unaligned(self.0.as_ptr() as *const T) };
            self.0 = &self.0[sz..];
            Ok(val)
        }
    }

''' + p_entry + '\n' + p_entry_impl + '\n' + inline_cap_const + '\n' + r_storage + '\n' + r_storage_impl + '\n' + programs_struct + '\nimpl Programs {\n' + parse_v2_fn + '\n' + intersection_fn + '\n' + validate_fn + r'''
}

    fn encode_v2(entries: &[uapi::drm_asahi_render_program_v2]) -> Vec<u8> {
        let mut out = Vec::with_capacity(entries.len() * size_of::<uapi::drm_asahi_render_program_v2>());
        for e in entries {
            let bytes = unsafe {
                std::slice::from_raw_parts(
                    (e as *const uapi::drm_asahi_render_program_v2) as *const u8,
                    size_of::<uapi::drm_asahi_render_program_v2>(),
                )
            };
            out.extend_from_slice(bytes);
        }
        out
    }

    // Encode the UAPI offsets independently of the fixture struct. The scratch
    // and intersection mocks only test routing.
    fn check_stage_scs() {
        let mut bytes = [0u8; 104];
        assert_eq!(size_of::<uapi::drm_asahi_render_program_v2>(), bytes.len());
        bytes[0..4].copy_from_slice(&1u32.to_ne_bytes()); // fragment
        bytes[44..48].copy_from_slice(&uapi::DRM_ASAHI_RENDER_PROGRAM_SCS.to_ne_bytes());
        bytes[48..56].copy_from_slice(&1u64.to_ne_bytes()); // enabled scratch
        bytes[56..60].copy_from_slice(&2u32.to_ne_bytes()); // auxiliary allocation
        bytes[64..72].copy_from_slice(&1u64.to_ne_bytes()); // nonempty pool

        let programs = Programs::parse_v2(&bytes).unwrap();
        let stages = &programs.stage_scs.as_ref().expect("lost stage scratch").0;
        assert!(!stages[0].scratch.enabled());
        assert!(stages[1].scratch.enabled());
        assert!(stages[1].intersection.enabled());
        assert_eq!(stages[1].auxiliary_allocation, 2);
    }

    pub fn run() {
        check_stage_scs();
        let mut vtx = uapi::drm_asahi_render_program_v2::default();
        vtx.legacy.stage = 0;
        vtx.legacy.primary_bytes = 64;
        let mut frag = uapi::drm_asahi_render_program_v2::default();
        frag.legacy.stage = 1;
        frag.legacy.primary_bytes = 128;

        for count in 1..=RENDER_INLINE_CAP {
            let mut list = Vec::with_capacity(count);
            for i in 0..count {
                list.push(if i % 2 == 0 { vtx } else { frag });
            }
            let p = Programs::parse_v2(&encode_v2(&list)).unwrap();
            assert!(
                matches!(p.entries, RenderEntryStorage::Inline { len, .. } if usize::from(len) == count),
                "tables up to RENDER_INLINE_CAP ({count}) must stay inline"
            );
            assert_eq!(p.entries.as_slice().len(), count);
        }

        let spill_list = vec![vtx, frag, vtx, frag, vtx];
        let p_spill = Programs::parse_v2(&encode_v2(&spill_list)).unwrap();
        assert!(
            matches!(p_spill.entries, RenderEntryStorage::Many(_)),
            "tables larger than RENDER_INLINE_CAP must spill to Many"
        );
        assert_eq!(p_spill.entries.as_slice().len(), 5);
    }
}

fn main() {
    test_admission();
    dep_test::run();
    res_test::run();
}
'''
    with tempfile.TemporaryDirectory(prefix='g17-render-submit-fastpath-') as tmp:
        src = Path(tmp) / 'test.rs'
        binary = Path(tmp) / 'test'
        src.write_text(code)
        subprocess.run(
            [os.environ.get('RUSTC', 'rustc'), '--edition=2021', str(src), '-o', str(binary)],
            check=True,
        )
        res = subprocess.run([str(binary)])
        if res.returncode:
            raise SystemExit(res.returncode)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split('\n', 1)[0])
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = ap.parse_args()

    sources = {
        'admission.rs': (G17 / 'queue/admission.rs').read_text(),
        'completion.rs': (G17 / 'completion.rs').read_text(),
        'dependencies.rs': (G17 / 'queue/render/dependencies.rs').read_text(),
        'render_resources.rs': (G17 / 'render_resources.rs').read_text(),
    }
    if args.mutation:
        fname, old, new = MUTATIONS[args.mutation]
        assert sources[fname].count(old) == 1, f'mutation anchor not unique: {args.mutation}'
        sources[fname] = sources[fname].replace(old, new, 1)
    else:
        check_sources(
            sources['admission.rs'],
            sources['completion.rs'],
            sources['dependencies.rs'],
            sources['render_resources.rs'],
        )

    run_rust_fixture(
        sources['admission.rs'],
        sources['completion.rs'],
        sources['dependencies.rs'],
        sources['render_resources.rs'],
    )
    print('PASS g17 render-submit fast paths: occupied bitmask, lock-free dependency status, and inline render program storage')


if __name__ == '__main__':
    main()
