#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host tests for M3 empty fence-only packet completion ordering.

Extracts and compiles the production `submit`, `publish_next`, and `next_batch`
methods from `drivers/gpu/drm/asahi/m3/m3_runtime.rs` with lightweight mocks
and verifies that an empty packet submitted behind an active same-queue packet
stays unsignalled until the earlier packet retires, never coalesces past the
barrier in `next_batch()`, and retires immediately when the runtime is idle.
"""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
RUNTIME_RS = ROOT / 'drivers/gpu/drm/asahi/m3/m3_runtime.rs'
POLICY_RS = ROOT / 'drivers/gpu/drm/asahi/m3/m3_batch_policy.rs'


def extract_method(source, signature):
    assert source.count(signature) == 1, f'expected 1 {signature!r}, got {source.count(signature)}'
    start = source.index(signature)
    body = source.index('{', start)
    depth = 1
    end = body + 1
    while depth:
        ch = source[end]
        if ch == '{':
            depth += 1
        elif ch == '}':
            depth -= 1
        end += 1
    return source[start:end]


def build_harness(mutation=None):
    src = RUNTIME_RS.read_text()
    submit_fn = extract_method(
        src,
        '    pub(crate) fn submit(shared:&crate::m3::m3_drm::Shared,packet:Arc<crate::m3::m3_submit::Packet>)->Result {',
    )
    publish_next_fn = extract_method(src, '    fn publish_next(&mut self)->bool {')
    next_batch_fn = extract_method(
        src,
        '    fn next_batch(&self,max:usize)->Result<KVec<(Arc<crate::m3::m3_submit::Packet>,usize)>> {',
    )

    if mutation == 'early-empty-retire':
        needle = '        if vm_failed(&packet) {return Err(EIO);}\n'
        assert needle in submit_fn
        submit_fn = submit_fn.replace(
            needle,
            needle + '        if packet.commands.is_empty() { drop(guard); packet.retired(); return Ok(()); }\n',
            1,
        )
    elif mutation == 'coalesce-past-empty':
        needle = ('if position>0 && (self.solo_next || candidate.commands.is_empty()\n'
                  '                || !policy::may_join(*start,candidate.vm.same(&packet.vm),\n'
                  '                    candidate.urgency==packet.urgency))')
        assert needle in next_batch_fn
        next_batch_fn = next_batch_fn.replace(
            needle,
            'if position>0 && (self.solo_next || !policy::may_join(*start,candidate.vm.same(&packet.vm),candidate.urgency==packet.urgency))',
            1,
        )
    elif mutation is not None:
        raise ValueError(f'unknown mutation: {mutation}')

    policy_src = POLICY_RS.read_text()

    return f'''
#![allow(warnings)]
use std::sync::{{Arc, Mutex as StdMutex, atomic::{{AtomicBool, AtomicUsize, Ordering}}}};

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Error(pub i32);
pub type Result<T = ()> = core::result::Result<T, Error>;

pub const EIO: Error = Error(-5);
pub const EAGAIN: Error = Error(-11);
pub const ENOMEM: Error = Error(-12);
pub const EBUSY: Error = Error(-16);
pub const ENODEV: Error = Error(-19);
pub const E2BIG: Error = Error(-7);

pub struct GfpKernel;
pub const GFP_KERNEL: GfpKernel = GfpKernel;

macro_rules! pr_err {{ ($($t:tt)*) => {{}}; }}

pub struct KVec<T>(Vec<T>);
impl<T> KVec<T> {{
    pub fn new() -> Self {{ Self(Vec::new()) }}
    pub fn push(&mut self, v: T, _: GfpKernel) -> Result {{ self.0.push(v); Ok(()) }}
    pub fn reserve(&mut self, n: usize, _: GfpKernel) -> Result {{ self.0.reserve(n); Ok(()) }}
    pub fn insert_within_capacity(&mut self, i: usize, v: T) -> Result {{
        self.0.insert(i, v);
        Ok(())
    }}
    pub fn remove(&mut self, i: usize) -> Result<T> {{
        if i < self.0.len() {{ Ok(self.0.remove(i)) }} else {{ Err(EIO) }}
    }}
    pub fn len(&self) -> usize {{ self.0.len() }}
    pub fn is_empty(&self) -> bool {{ self.0.is_empty() }}
    pub fn first(&self) -> Option<&T> {{ self.0.first() }}
    pub fn last(&self) -> Option<&T> {{ self.0.last() }}
    pub fn iter(&self) -> core::slice::Iter<'_, T> {{ self.0.iter() }}
}}
impl<T> core::ops::Index<usize> for KVec<T> {{
    type Output = T;
    fn index(&self, i: usize) -> &T {{ &self.0[i] }}
}}
impl<T> core::ops::IndexMut<usize> for KVec<T> {{
    fn index_mut(&mut self, i: usize) -> &mut T {{ &mut self.0[i] }}
}}
impl<T> core::ops::Deref for KVec<T> {{
    type Target = [T];
    fn deref(&self) -> &[T] {{ &self.0 }}
}}

pub mod debug {{
    pub fn update_debug_flags() {{}}
}}

pub mod policy {{
{policy_src}
}}

pub mod m3 {{
    use super::*;
    pub mod m3_params {{
        use crate::Soc;
        pub fn mixed_batch() -> bool {{ false }}
        pub fn render_batch_size() -> usize {{ 4 }}
        pub fn compute_batch_size(_profile: ()) -> usize {{ 4 }}
        pub fn compute_batch_overridden() -> bool {{ false }}
        pub fn render_batch_budget_ns(_soc: &Soc) -> Option<u64> {{ Some(10_000_000) }}
    }}
    pub mod m3_compute_storage {{
        pub const SLOTS: usize = 8;
    }}
    pub mod m3_completion {{
        use super::State;
        use std::sync::Arc;
        use std::sync::atomic::Ordering;
        pub fn queue(state: &Arc<State>) {{
            state.queued.fetch_add(1, Ordering::SeqCst);
        }}
    }}
    pub mod t8122_start {{
        use crate::{{Drm, Soc}};
        pub fn is_t8122(_soc: &Soc) -> bool {{ false }}
        pub fn job_setup_failed_verdict(_drm: &Drm, _err: super::Error) {{}}
    }}
    pub mod m3_submit {{
        use super::*;
        #[derive(Copy, Clone, Debug)]
        pub enum Command {{
            Compute(u64),
            Render {{ id: u64 }},
        }}
        #[derive(Clone)]
        pub struct Vm {{
            pub id: u32,
            pub failed: Arc<AtomicBool>,
        }}
        impl Vm {{
            pub fn new(id: u32) -> Self {{ Self {{ id, failed: Arc::new(AtomicBool::new(false)) }} }}
            pub fn id(&self) -> u32 {{ self.id }}
            pub fn same(&self, other: &Self) -> bool {{ self.id == other.id }}
        }}
        pub struct Packet {{
            pub vm: Vm,
            pub urgency: u8,
            pub commands: Vec<Command>,
            pub retired_count: AtomicUsize,
            pub failed_err: StdMutex<Option<Error>>,
            pub guard_released: AtomicBool,
        }}
        impl Packet {{
            pub fn new(vm: Vm, urgency: u8, commands: Vec<Command>) -> Arc<Self> {{
                Arc::new(Self {{
                    vm,
                    urgency,
                    commands,
                    retired_count: AtomicUsize::new(0),
                    failed_err: StdMutex::new(None),
                    guard_released: AtomicBool::new(false),
                }})
            }}
            pub fn retired(&self) {{
                self.guard_released.store(true, Ordering::SeqCst);
                self.retired_count.fetch_add(1, Ordering::SeqCst);
            }}
            pub fn release_guard(&self) {{ self.guard_released.store(true, Ordering::SeqCst); }}
            pub fn mark_published(&self) {{}}
            pub fn clear_published(&self) {{}}
            pub fn fail_packet(&self, err: Error) {{ *self.failed_err.lock().unwrap() = Some(err); }}
            pub fn finish(&self, res: Result) {{
                match res {{
                    Ok(()) => self.retired(),
                    Err(e) => self.fail_packet(e),
                }}
            }}
            pub fn is_retired(&self) -> bool {{ self.retired_count.load(Ordering::SeqCst) > 0 }}
        }}
    }}
    pub mod m3_drm {{
        use super::Runtime;
        use std::sync::{{Mutex as StdMutex, MutexGuard}};
        pub struct Shared(StdMutex<Option<Runtime>>);
        impl Shared {{
            pub fn new(rt: Option<Runtime>) -> Self {{ Self(StdMutex::new(rt)) }}
            pub fn lock(&self) -> MutexGuard<'_, Option<Runtime>> {{ self.0.lock().unwrap() }}
        }}
    }}
}}

pub struct Soc {{ pub chip_id: u32 }}
pub struct Firmware;
impl Firmware {{ pub fn profile(&self) -> () {{}} }}
pub struct Device {{ pub soc: Soc }}
impl Device {{
    pub fn soc(&self) -> &Soc {{ &self.soc }}
    pub fn firmware(&self) -> Firmware {{ Firmware }}
}}
pub struct PassCost;
impl PassCost {{ pub fn get(&self, _vm: u32) -> Option<u64> {{ Some(1_000_000) }} }}
pub struct Drm;
impl Drm {{ pub fn as_ref(&self) -> &Self {{ self }} }}

pub enum NativeJob {{
    Render(RenderJob),
}}
pub struct RenderJob(bool);
impl RenderJob {{ pub fn started(&self) -> bool {{ self.0 }} }}

pub struct State {{
    pub healthy: AtomicBool,
    pub queued: AtomicUsize,
}}
impl State {{
    pub fn healthy(&self) -> bool {{ self.healthy.load(Ordering::Acquire) }}
}}

pub struct Batch {{
    pub entries: Vec<(Arc<m3::m3_submit::Packet>, usize)>,
}}

fn vm_failed(packet: &m3::m3_submit::Packet) -> bool {{
    packet.vm.failed.load(Ordering::Acquire)
}}

pub struct Inner {{
    pub state: Arc<State>,
    pub asleep: bool,
    pub sleep_held: bool,
    pub pending: KVec<(Arc<m3::m3_submit::Packet>, usize)>,
    pub active: KVec<Batch>,
    pub jobs: Vec<NativeJob>,
    pub device: Device,
    pub drm: Drm,
    pub pass_cost: PassCost,
    pub compute_cost: PassCost,
    pub solo_next: bool,
    pub render_initialized: bool,
    pub fault_captured: bool,
    pub t8122_verdict: bool,
}}

impl Inner {{
    fn fail_front(&mut self, error: Error) {{
        if let Ok((packet, _)) = self.pending.remove(0) {{
            packet.release_guard();
            packet.fail_packet(error);
        }}
    }}
    fn fail_active(&mut self, _error: Error) {{ self.active = KVec::new(); }}
    fn fail_pending(&mut self, error: Error) {{
        while !self.pending.is_empty() {{ self.fail_front(error); }}
    }}
    fn capture_fault(&mut self, _error: Error) {{ self.fault_captured = true; }}
    fn finish_all(entries: &[(Arc<m3::m3_submit::Packet>, usize)], result: Result) {{
        for (p, _) in entries {{ p.finish(result); }}
    }}
    fn reseed_stamp_epochs(&mut self) -> Result<bool> {{ Ok(true) }}
    fn pipeline_slot(&mut self) -> Result<Option<(usize, usize)>> {{
        if self.active.is_empty() {{ Ok(Some((0, 4))) }} else {{ Ok(None) }}
    }}
    fn publish(
        &mut self,
        entries: &[(Arc<m3::m3_submit::Packet>, usize)],
        _base: usize,
        _overlap: bool,
    ) -> core::result::Result<Batch, (Error, bool)> {{
        Ok(Batch {{ entries: entries.to_vec() }})
    }}

{next_batch_fn}
{publish_next_fn}
}}

pub struct Runtime {{
    pub inner: Box<Inner>,
}}

impl Runtime {{
    fn new() -> m3::m3_drm::Shared {{
        m3::m3_drm::Shared::new(Some(Runtime {{
            inner: Box::new(Inner {{
                state: Arc::new(State {{
                    healthy: AtomicBool::new(true),
                    queued: AtomicUsize::new(0),
                }}),
                asleep: false,
                sleep_held: false,
                pending: KVec::new(),
                active: KVec::new(),
                jobs: vec![NativeJob::Render(RenderJob(true))],
                device: Device {{ soc: Soc {{ chip_id: 0x8122 }} }},
                drm: Drm,
                pass_cost: PassCost,
                compute_cost: PassCost,
                solo_next: false,
                render_initialized: true,
                fault_captured: false,
                t8122_verdict: false,
            }}),
        }}))
    }}

{submit_fn}
}}

fn test_empty_packet_waits_for_same_queue_compute_then_signals() {{
    let shared = Runtime::new();
    let vm = m3::m3_submit::Vm::new(1);

    // Submit compute packet A and publish it into active (holding A unsignalled).
    let pkt_a = m3::m3_submit::Packet::new(vm.clone(), 1, vec![m3::m3_submit::Command::Compute(0x1000)]);
    assert_eq!(Runtime::submit(&shared, pkt_a.clone()), Ok(()));
    {{
        let mut g = shared.lock();
        let inner = &mut g.as_mut().unwrap().inner;
        assert!(inner.publish_next());
        assert_eq!(inner.active.len(), 1);
    }}
    assert!(!pkt_a.is_retired());

    // Submit empty packet B behind A while A is still unsignalled.
    let pkt_b = m3::m3_submit::Packet::new(vm.clone(), 1, vec![]);
    assert_eq!(Runtime::submit(&shared, pkt_b.clone()), Ok(()));
    assert!(!pkt_b.is_retired(), "empty packet B must not signal during submit while A is active");
    {{
        let mut g = shared.lock();
        let inner = &mut g.as_mut().unwrap().inner;
        assert!(!inner.publish_next(), "publish_next must hold B while A is active");
        assert_eq!(inner.pending.len(), 1);
    }}
    assert!(!pkt_b.is_retired(), "empty packet B must stay unsignalled while A is active");

    // Retire A; publish_next() must now retire B in order.
    {{
        let mut g = shared.lock();
        let inner = &mut g.as_mut().unwrap().inner;
        let batch = inner.active.remove(0).unwrap();
        for (p, _) in batch.entries {{ p.retired(); }}
        assert!(pkt_a.is_retired());
        assert!(!pkt_b.is_retired());
        assert!(inner.publish_next());
    }}
    assert!(pkt_b.is_retired());
    assert!(pkt_b.guard_released.load(Ordering::SeqCst));

    // Positive control: standalone empty packet C submitted after A signals retires on idle.
    let pkt_c = m3::m3_submit::Packet::new(vm.clone(), 1, vec![]);
    assert_eq!(Runtime::submit(&shared, pkt_c.clone()), Ok(()));
    {{
        let mut g = shared.lock();
        let inner = &mut g.as_mut().unwrap().inner;
        assert!(inner.publish_next());
        assert!(inner.pending.is_empty());
        assert!(inner.active.is_empty());
    }}
    assert!(pkt_c.is_retired());
}}

fn test_empty_packet_blocks_render_coalescing() {{
    let shared = Runtime::new();
    let vm = m3::m3_submit::Vm::new(2);
    let r1 = m3::m3_submit::Packet::new(vm.clone(), 1, vec![m3::m3_submit::Command::Render {{ id: 1 }}]);
    let empty = m3::m3_submit::Packet::new(vm.clone(), 1, vec![]);
    let r2 = m3::m3_submit::Packet::new(vm.clone(), 1, vec![m3::m3_submit::Command::Render {{ id: 2 }}]);

    assert_eq!(Runtime::submit(&shared, r1.clone()), Ok(()));
    assert_eq!(Runtime::submit(&shared, empty.clone()), Ok(()));
    assert_eq!(Runtime::submit(&shared, r2.clone()), Ok(()));

    let mut g = shared.lock();
    let inner = &mut g.as_mut().unwrap().inner;
    let entries = inner.next_batch(4).unwrap();
    assert_eq!(entries.len(), 1, "render coalescing must stop before an empty barrier packet");
    assert!(Arc::ptr_eq(&entries[0].0, &r1));
}}

fn main() {{
    test_empty_packet_waits_for_same_queue_compute_then_signals();
    test_empty_packet_blocks_render_coalescing();
    println!("m3-empty-packet-order-tests: all 2 cases passed");
}}
'''


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n', 1)[0])
    ap.add_argument('--out', type=Path, help='directory for generated Rust source and binary')
    ap.add_argument('--mutation', help='apply a negative-control mutation that must fail')
    args = ap.parse_args()

    src = build_harness(args.mutation)
    if args.out is not None:
        args.out.mkdir(parents=True, exist_ok=True)
        workdir = args.out
        tmp = None
    else:
        tmp = tempfile.TemporaryDirectory(prefix='m3-empty-packet-order-')
        workdir = Path(tmp.name)

    try:
        rs = workdir / 'harness.rs'
        exe = workdir / 'harness'
        rs.write_text(src)
        rustc = os.environ.get('RUSTC', 'rustc')
        comp = subprocess.run(
            [rustc, '--edition=2021', str(rs), '-o', str(exe)],
            capture_output=True,
            text=True,
        )
        if comp.returncode != 0:
            sys.stderr.write(comp.stdout)
            sys.stderr.write(comp.stderr)
            return comp.returncode
        run = subprocess.run([str(exe)])
        return run.returncode
    finally:
        if tmp is not None:
            tmp.cleanup()


if __name__ == '__main__':
    sys.exit(main())
