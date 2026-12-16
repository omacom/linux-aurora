#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host unit & mutation tests for M5 Hop B render-consumer firmware input waits.

Exercises production code extracted from:
- `drivers/gpu/drm/asahi/g17/fence.rs` (`Submission::shares_execution`)
- `drivers/gpu/drm/asahi/g17/queue/render.rs` (`RenderDependencies::push_input_source`,
  `render_barriers`, `RENDER_INPUT_SOURCES_MAX`)
- `drivers/gpu/drm/asahi/g17/runtime.rs` (`Backend::resolve_direct_render_sources`)
plus structural ordering & lifecycle checks across `runtime/backend.rs`,
`queue/mod.rs`, `runtime/render/direct.rs`, `runtime/render/submit.rs`,
`runtime/compute_replay.rs`, and `mod.rs`.
"""
import argparse
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
G17 = ROOT / 'drivers/gpu/drm/asahi/g17'

MUTATIONS = (
    'render-consumers-ignore-exec-share',
    'render-inputs-skip-exec-share',
    'render-inputs-skip-budget',
    'enqueue-ungated-render-consumer',
    'admit-render-skips-sources',
    'submit-holds-lease-on-source-wait',
    'publish-render-ignores-exec-share',
    'publish-render-self-hold',
    'direct-render-ignores-exec-share',
    'replay-leaks-source-holds',
    'compute-replay-ignores-cross-queue',
    'barriers-wrong-render-class',
    'barriers-skip-qid-dedup',
    'shares-exec-allows-zero',
)


def item(source, signature):
    assert source.count(signature) == 1, f'expected 1 occurrence of {signature!r}'
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def mutate(text, old, new, mutation, name):
    if mutation != name:
        return text
    assert old in text, f'mutation {name!r} target not found'
    return text.replace(old, new, 1)


def ordered(where, text, *needles):
    pos = -1
    for needle in needles:
        idx = text.find(needle, pos + 1)
        if idx < 0:
            line = text[:max(pos, 0)].count('\n') + 1
            print(f'FAIL line {line}: {where}: missing or out-of-order: {needle!r}')
            sys.exit(1)
        pos = idx


def structural(mutation):
    backend = (G17 / 'runtime/backend.rs').read_text()
    queue_mod = (G17 / 'queue/mod.rs').read_text()
    completion_rs = (G17 / 'completion.rs').read_text()
    direct_rs = (G17 / 'runtime/render/direct.rs').read_text()
    submit_rs = (G17 / 'runtime/render/submit.rs').read_text()
    compute_replay = (G17 / 'runtime/compute_replay.rs').read_text()
    mod_rs = (G17 / 'mod.rs').read_text()

    gate = item(backend, 'fn firmware_render_consumers(&self) -> bool {')
    gate = mutate(gate, '&& self.context.execution_share_id() != 0', '',
                  mutation, 'render-consumers-ignore-exec-share')
    ordered('runtime/backend.rs', gate,
            'self.shared.m5_board.is_some_and(|board| board.firmware_cross_waits())',
            '&& self.context.execution_share_id() != 0')

    r_inputs = item(backend, 'fn render_input_sources(')
    r_inputs = mutate(r_inputs, '''                if !submission.shares_execution(consumer_share) {
                    sync_input::note_refusal(Refusal::ConsumerRender);
                    if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {
                        return refuse(Refusal::Collect);
                    }
                    continue;
                }''', '', mutation, 'render-inputs-skip-exec-share')
    r_inputs = mutate(r_inputs, '''                if !already_present && member_budget.saturating_add(members) > RENDER_INPUT_SOURCES_MAX {
                    sync_input::note_refusal(Refusal::Collect);
                    if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {
                        return refuse(Refusal::Collect);
                    }
                    continue;
                }''', '', mutation, 'render-inputs-skip-budget')
    ordered('runtime/backend.rs', r_inputs,
            'if !self.firmware_render_consumers() || consumer_share == 0 {',
            'if !submission.same_vm(self.context.status()) {',
            'if !submission.shares_execution(consumer_share) {',
            'sync_input::note_refusal(Refusal::ConsumerRender);',
            'member_budget.saturating_add(members) > RENDER_INPUT_SOURCES_MAX',
            'sync_input::coalesce_source(',
            'member_budget += members;')

    enqueue = item(queue_mod, '    fn enqueue(')
    enqueue = mutate(enqueue, 'Engine::Render => render_consumer,', 'Engine::Render => true,',
                     mutation, 'enqueue-ungated-render-consumer')
    ordered('queue/mod.rs', enqueue,
            'let render_consumer = self.backend.firmware_render_consumers();',
            'Engine::Render => render_consumer,',
            'Engine::Compute => self.backend.input_sources(inputs),',
            'Engine::Render => self.backend.render_input_sources(inputs),',
            'Engine::Render if !render_consumer => {',
            'super::sync_input::Refusal::ConsumerRender')

    admit = item(submit_rs, 'pub(in crate::g17::runtime) fn admit_render(')
    admit = mutate(admit, 'if packet.completion.sources().is_some() {', 'if false {',
                   mutation, 'admit-render-skips-sources')
    ordered('runtime/render/submit.rs', admit,
            'if packet.completion.sources().is_some() {',
            'match self.sources_published(packet) {',
            'self.shared.progress.observe()',
            'self.shared.progress.wait(observed)',
            'match work.acquire_detailed(crate::g17::job::Engine::Render)')

    rwl = item(submit_rs, 'fn render_with_lease(')
    rwl = mutate(rwl, 'let released = packet.completion.detach_render_lease();',
                 'let released: Option<()> = None;',
                 mutation, 'submit-holds-lease-on-source-wait')
    ordered('runtime/render/submit.rs', rwl,
            'self.wait_render_sources(packet, &mut source_clock, sleep)?;',
            'self.acquire_render_with_ids(packet, early, sleep)?;',
            'let released = packet.completion.detach_render_lease();',
            'self.wait_render_sources(packet, &mut source_clock, sleep)?;',
            'self.acquire_render_with_ids(packet, None, sleep)?;')

    resolve_pub = item(submit_rs, 'fn resolve_render_inputs(')
    resolve_pub = mutate(resolve_pub, '''                if !same_execution {
                    return Err(EINVAL);
                }''', '', mutation, 'publish-render-ignores-exec-share')
    resolve_pub = mutate(resolve_pub, 'if dependency.qid() != target_qids[1] {', 'if true {',
                         mutation, 'publish-render-self-hold')
    ordered('runtime/render/submit.rs', resolve_pub,
            'if (!self.init.is_m5() && !self.primary.state.shared.firmware_render_barriers)',
            '|| packet.context.execution_share_id() == 0',
            'sources.check()?;',
            'queue.source_dependency_counted(',
            'render_source_dependencies(',
            'render_snapshot_dependency(source, generation, &packet.context)?',
            'if !same_execution {',
            'dependencies.push_input_source(dependency, false)?;',
            'if !same_execution {',
            'dependencies.push_input_source(dependency, true)?;',
            'if dependency.qid() != target_qids[1] {')

    pub_render = item(submit_rs, 'pub(super) fn publish_render(')
    ordered('runtime/render/submit.rs', pub_render,
            'self.resolve_render_inputs(pair_qids, packet, &sources, &mut dependencies)?;',
            'pair.publish(',
            'if packet.is_published() {',
            'queue.note_input_consumer(source);',
            'source.submission.note_firmware_consumer();',
            'sources.set_holds(holds);',
            'crate::g17::sync_input::note_published();')

    r_direct = item(direct_rs, 'pub(in crate::g17::runtime) fn render_direct(')
    ordered('runtime/render/direct.rs', r_direct,
            'let render_inputs = m5 || self.shared.firmware_render_barriers;',
            'self.resolve_direct_render_sources(port, generation, render_inputs, sources)?',
            'firmware.lend_render(',
            'dependencies.input_source_count = *count;',
            'if qid != own_frag_qid {',
            'pair.publish(',
            'if packet.is_published() {',
            'source.submission.note_firmware_consumer();',
            'sources.set_holds(holds);',
            'crate::g17::sync_input::note_published();')

    begin_replay = item(completion_rs, 'pub(crate) fn begin_replay(&self) -> bool {')
    begin_replay = mutate(begin_replay, '''            if let Some(sources) = &self.sources {
                sources.release();
            }''', '', mutation, 'replay-leaks-source-holds')
    ordered('completion.rs', begin_replay,
            'self.clear_source_published();',
            'if let Some(sources) = &self.sources {',
            'sources.release();',
            'self.replay_timeout.store(true, Ordering::Release);')

    c_replay = item(compute_replay, 'pub(in crate::g17) fn replay_compute(')
    c_replay = mutate(c_replay,
                      'if packet.completion.has_cross_queue_consumer() {',
                      'if false && packet.completion.has_cross_queue_consumer() {',
                      mutation, 'compute-replay-ignores-cross-queue')
    ordered('runtime/compute_replay.rs', c_replay,
            'if packet.completion.has_cross_queue_consumer() {',
            '(true, false)',
            'else if packet.completion.has_firmware_consumer() {')

    note_changed = item(mod_rs, 'fn note_changed(&self) {')
    ordered('mod.rs', note_changed,
            'self.renders.notify();',
            'self.progress.notify();')
    enqueue = item((G17 / 'queue/mod.rs').read_text(), 'fn enqueue(')
    assert '&& !has_outputs' not in enqueue, 'timestamp-writing consumers must convert firmware inputs'
    ordered('queue/mod.rs', enqueue,
            'Engine::Render => self.backend.render_input_sources(inputs),',
            '!ordering.predecessors.is_empty() || !links.is_empty(),')


def build_rust_harness(mutation):
    fence_rs = (G17 / 'fence.rs').read_text()
    render_rs = (G17 / 'queue/render.rs').read_text()
    runtime_rs = (G17 / 'runtime.rs').read_text()

    sub_impl = item(fence_rs, 'impl Submission {')
    shares_fn = item(sub_impl, 'pub(super) fn shares_execution(&self, consumer_share: u64) -> bool {')
    shares_fn = mutate(shares_fn, 'self.execution_share != 0 && self.execution_share == consumer_share',
                       'self.execution_share == consumer_share',
                       mutation, 'shares-exec-allows-zero')

    rd_impl = item(render_rs, 'impl RenderDependencies {')
    push_fn = item(rd_impl, 'pub(crate) fn push_input_source(&mut self, dep: KickDependency, is_render: bool) -> Result {')

    source_budget = re.search(r'const RENDER_INPUT_SOURCES_MAX: usize = [^;]+;', render_rs)[0]
    rb_fn = item(render_rs, 'fn render_barriers(')
    rb_fn = mutate(rb_fn, '''        let kind = if dependencies.input_source_render[idx] {
            2
        } else {
            compute_class
        };''', '''        let kind = if dependencies.input_source_render[idx] {
            3
        } else {
            compute_class
        };''', mutation, 'barriers-wrong-render-class')
    rb_fn = mutate(rb_fn, '''if let Some(slot) = (0..tiling_count).find(|&i| {
            tiling_barriers[i].qid() == dep.qid() && tiling_types[i] == kind
        }) {''',
                   'if let Some(slot) = Option::<usize>::None {',
                   mutation, 'barriers-skip-qid-dedup')

    direct_fn = item(runtime_rs, 'pub(super) fn resolve_direct_render_sources(')
    direct_fn = mutate(direct_fn, '''                if !same_execution {
                    return None;
                }''', '', mutation, 'direct-render-ignores-exec-share')

    def host(code):
        return (
            code
            .replace('pub(super) ', '')
            .replace('pub(crate) ', '')
            .replace('crate::g17::fw::kick::', '')
            .replace('super::fw::kick::', '')
            .replace('crate::g17::pairs::', '')
            .replace('crate::g17::hazard::', '')
            .replace('super::queue::render::', '')
            .replace('super::sync_input::', '')
            .replace('super::port::', '')
            .replace('KVec::new()', 'Vec::new()')
            .replace('KVec<', 'Vec<')
            .replace(', GFP_KERNEL).ok()?', ');')
            .replace('holds.push((dep.qid(), hold));', 'holds.push((dep.qid(), hold));')
        )

    # Fix push replacement cleanly for Vec::push (returns () not Result)
    direct_host = (
        direct_fn
        .replace('pub(super) ', '')
        .replace('super::port::', '')
        .replace('super::sync_input::', '')
        .replace('super::fw::kick::', '')
        .replace('super::queue::render::', '')
        .replace('holds.push((dep.qid(), hold), GFP_KERNEL).ok()?;', 'holds.push((dep.qid(), hold));')
        .replace('KVec::new()', 'Vec::new()')
        .replace('KVec::with_capacity(', 'Vec::with_capacity(')
        .replace(', GFP_KERNEL).ok()?', ')')
        .replace('KVec<', 'Vec<')
    )

    return f'''
use std::sync::{{Arc, Mutex, atomic::{{AtomicBool, AtomicI32, AtomicU32, Ordering}}}};

const ENOSPC: i32 = -28;
const EIO: i32 = -5;
const KICK_DEPENDENCIES: usize = 32;
const KICK_BARRIERS_MAX: usize = 31;
const COMPUTE_CHANNELS_MAX: usize = 3;
const PUBLICATION_BARRIERS: usize = 7;
{host(source_budget)}
const KICK_TIMESTAMP_MASK: u64 = (1u64 << 40) - 1;
const KICK_TIMESTAMP_HALF: u64 = 1u64 << 39;

type Result<T = ()> = std::result::Result<T, i32>;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
struct KickTimestamp(u64);
impl KickTimestamp {{
    const ZERO: Self = Self(0);
    const fn is_later_than(self, other: Self) -> bool {{
        let delta = self.0.wrapping_sub(other.0) & KICK_TIMESTAMP_MASK;
        delta != 0 && delta < KICK_TIMESTAMP_HALF
    }}
}}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
struct KickDependency {{ qid: u8, timestamp: KickTimestamp }}
impl KickDependency {{
    const ZERO: Self = Self {{ qid: 0, timestamp: KickTimestamp::ZERO }};
    const fn new(qid: u8, ts: u64) -> Self {{ Self {{ qid, timestamp: KickTimestamp(ts & KICK_TIMESTAMP_MASK) }} }}
    const fn qid(self) -> u8 {{ self.qid }}
    const fn timestamp(self) -> KickTimestamp {{ self.timestamp }}
    const fn word(self) -> u64 {{ self.timestamp.0 | ((self.qid as u64) << 40) }}
}}

#[derive(Copy, Clone)]
struct RenderDependencies {{
    render: [KickDependency; 2],
    render_count: usize,
    render_tiling: [KickDependency; 2],
    render_tiling_count: usize,
    tiling: [KickDependency; 2],
    tiling_count: usize,
    compute: [KickDependency; COMPUTE_CHANNELS_MAX],
    compute_count: usize,
    fragment_compute: [KickDependency; COMPUTE_CHANNELS_MAX],
    fragment_compute_count: usize,
    hazards: [KickDependency; PUBLICATION_BARRIERS],
    hazard_count: usize,
    sibling_in_flight: bool,
    input_sources: [KickDependency; RENDER_INPUT_SOURCES_MAX],
    input_source_render: [bool; RENDER_INPUT_SOURCES_MAX],
    input_source_count: usize,
}}

impl RenderDependencies {{
    const EMPTY: Self = Self {{
        render: [KickDependency::ZERO; 2],
        render_count: 0,
        render_tiling: [KickDependency::ZERO; 2],
        render_tiling_count: 0,
        tiling: [KickDependency::ZERO; 2],
        tiling_count: 0,
        compute: [KickDependency::ZERO; COMPUTE_CHANNELS_MAX],
        compute_count: 0,
        fragment_compute: [KickDependency::ZERO; COMPUTE_CHANNELS_MAX],
        fragment_compute_count: 0,
        hazards: [KickDependency::ZERO; PUBLICATION_BARRIERS],
        hazard_count: 0,
        sibling_in_flight: true,
        input_sources: [KickDependency::ZERO; RENDER_INPUT_SOURCES_MAX],
        input_source_render: [false; RENDER_INPUT_SOURCES_MAX],
        input_source_count: 0,
    }};
    fn render(&self) -> &[KickDependency] {{ &self.render[..self.render_count] }}
    {host(push_fn)}
}}

struct RenderBarriers {{
    tiling: [KickDependency; KICK_BARRIERS_MAX],
    tiling_count: usize,
    fragment: [KickDependency; 3 + COMPUTE_CHANNELS_MAX + PUBLICATION_BARRIERS],
    fragment_count: usize,
    tiling_types: [u8; KICK_DEPENDENCIES],
    fragment_types: [u8; 4 + COMPUTE_CHANNELS_MAX + PUBLICATION_BARRIERS],
}}

{host(rb_fn)}

struct Hold(Arc<AtomicU32>);
impl Hold {{
    fn new(readers: &Arc<AtomicU32>) -> Result<Self> {{
        readers.fetch_add(1, Ordering::AcqRel);
        Ok(Self(readers.clone()))
    }}
}}
impl Drop for Hold {{
    fn drop(&mut self) {{ self.0.fetch_sub(1, Ordering::AcqRel); }}
}}

#[derive(Clone)]
struct PublishedSource {{
    epoch: u64,
    dependency: KickDependency,
    execution_share: u64,
    readers: Arc<AtomicU32>,
    render: bool,
}}

struct Submission {{
    execution_share: u64,
    multi: bool,
    retired: AtomicBool,
    error: AtomicI32,
    published: Mutex<Option<PublishedSource>>,
    published_multi: Mutex<Vec<PublishedSource>>,
}}

impl Submission {{
    fn new(execution_share: u64, multi: bool) -> Arc<Self> {{
        Arc::new(Self {{
            execution_share,
            multi,
            retired: AtomicBool::new(false),
            error: AtomicI32::new(0),
            published: Mutex::new(None),
            published_multi: Mutex::new(Vec::new()),
        }})
    }}
    {host(shares_fn)}
    fn is_multi_member(&self) -> bool {{ self.multi }}
    fn has_pending_publication(&self) -> bool {{ false }}
    fn source_status(&self) -> Result<bool> {{
        let err = self.error.load(Ordering::Acquire);
        if err != 0 {{ return Err(err); }}
        Ok(self.retired.load(Ordering::Acquire))
    }}
    fn published_source(&self, epoch: u64) -> Option<PublishedSource> {{
        if self.multi {{ return None; }}
        let g = self.published.lock().unwrap();
        g.as_ref().filter(|p| p.epoch == epoch).cloned()
    }}
    fn published_sources(&self, epoch: u64, out: &mut Vec<PublishedSource>) -> bool {{
        out.clear();
        let g = self.published_multi.lock().unwrap();
        if g.is_empty() || g.iter().any(|p| p.epoch != epoch) {{ return false; }}
        out.extend(g.iter().cloned());
        true
    }}
    fn has_published_epoch(&self, epoch: u64) -> bool {{
        if self.multi {{
            let g = self.published_multi.lock().unwrap();
            return !g.is_empty() && g.iter().all(|p| p.epoch == epoch);
        }}
        self.published.lock().unwrap().as_ref().is_some_and(|p| p.epoch == epoch)
    }}
    fn set_published(&self, p: PublishedSource) {{ *self.published.lock().unwrap() = Some(p); }}
    fn set_published_multi(&self, items: Vec<PublishedSource>) {{ *self.published_multi.lock().unwrap() = items; }}
}}

struct Source {{ submission: Arc<Submission> }}
struct Sources {{ sources: Vec<Source> }}
impl Sources {{
    fn check(&self) -> Result {{
        for s in &self.sources {{ s.submission.source_status()?; }}
        Ok(())
    }}
    // No source of this harness is converted behind a pending publication (Hop C Stage C2).
    fn is_chained(&self, _submission: &Arc<Submission>) -> bool {{ false }}
}}

struct Port {{ generation: u64, recovery_state: u32 }}
impl Port {{
    fn generation(&self) -> u64 {{ self.generation }}
    fn recovery_state(&self) -> Result<u32> {{ Ok(self.recovery_state) }}
}}

struct Context {{ share_id: u64 }}
impl Context {{ fn execution_share_id(&self) -> u64 {{ self.share_id }} }}

struct Backend {{ context: Context }}
impl Backend {{
    {direct_host}
}}

fn main() {{
    // 1. shares_execution requires matching non-zero execution share.
    assert!(Submission::new(42, false).shares_execution(42));
    assert!(!Submission::new(42, false).shares_execution(43));
    assert!(!Submission::new(42, false).shares_execution(0));
    assert!(!Submission::new(0, false).shares_execution(0));
    assert!(!Submission::new(0, false).shares_execution(42));

    // 2. render_barriers encodes compute input sources with compute_class (1 on J714)
    //    and render fragment input sources with class 2 on J714, preserving implicit parent = 1.
    let mut deps = RenderDependencies::EMPTY;
    deps.compute[0] = KickDependency::new(6, 10);
    deps.compute_count = 1;
    // Newer kick on same compute QID 6 coalesces cleanly with same-owner compute prefix.
    deps.push_input_source(KickDependency::new(6, 14), false).unwrap();
    // Distinct compute QID 8 and render fragment QID 13.
    deps.push_input_source(KickDependency::new(8, 22), false).unwrap();
    deps.push_input_source(KickDependency::new(13, 30), true).unwrap();
    // Older kick on QID 13 does not overwrite newer kick 30.
    deps.push_input_source(KickDependency::new(13, 29), true).unwrap();
    assert_eq!(deps.input_source_count, 3);

    let own_tiling = KickDependency::new(2, 100);
    let rb = render_barriers(false, false, false, 1, &deps, own_tiling, 1);
    assert_eq!(rb.tiling_count, 3, "same-QID compute 6 must deduplicate into one slot");
    assert_eq!(rb.tiling[0], KickDependency::new(6, 14));
    assert_eq!(rb.tiling_types[0], 1);
    assert_eq!(rb.tiling[1], KickDependency::new(8, 22));
    assert_eq!(rb.tiling_types[1], 1);
    assert_eq!(rb.tiling[2], KickDependency::new(13, 30));
    assert_eq!(rb.tiling_types[2], 2);
    assert_eq!(rb.tiling_types[3], 1, "implicit self-parent must stay class 1");

    // 3. A full tiling prefix, promoted waits and the full source budget leave room for CrossPairOrder.
    let mut full = RenderDependencies::EMPTY;
    full.render_tiling = [KickDependency::new(40, 1), KickDependency::new(41, 1)];
    full.render_tiling_count = 2;
    full.render = [KickDependency::new(42, 1), KickDependency::new(43, 1)];
    full.render_count = 2;
    full.tiling = [KickDependency::new(44, 1), KickDependency::new(45, 1)];
    full.tiling_count = 2;
    full.compute = [KickDependency::new(46, 1), KickDependency::new(47, 1), KickDependency::new(48, 1)];
    full.compute_count = 3;
    full.fragment_compute = std::array::from_fn(|i| KickDependency::new(49 + i as u8, 1));
    full.fragment_compute_count = COMPUTE_CHANNELS_MAX;
    full.hazards = std::array::from_fn(|i| KickDependency::new(80 + i as u8, 1));
    full.hazard_count = PUBLICATION_BARRIERS;
    for q in 0..RENDER_INPUT_SOURCES_MAX as u8 {{
        full.push_input_source(KickDependency::new(60 + q, 10 + u64::from(q)), q % 2 == 1).unwrap();
    }}
    assert_eq!(full.push_input_source(KickDependency::new(99, 1), false), Err(ENOSPC));
    let rb_full = render_barriers(false, true, true, 2, &full, own_tiling, 1);
    assert_eq!(rb_full.tiling_count + 1, KICK_BARRIERS_MAX);
    assert!(rb_full.tiling_count + 1 <= KICK_BARRIERS_MAX, "must leave room for CrossPairOrder");
    assert_eq!(rb_full.tiling_types[rb_full.tiling_count], 1);

    // 4. resolve_direct_render_sources: same_execution M5 compute + render sources succeed lock-free.
    let readers_c = Arc::new(AtomicU32::new(0));
    let readers_r = Arc::new(AtomicU32::new(0));
    let sub_c = Submission::new(42, false);
    sub_c.set_published(PublishedSource {{
        epoch: 7, dependency: KickDependency::new(6, 55), execution_share: 42,
        readers: readers_c.clone(), render: false,
    }});
    let sub_r = Submission::new(42, false);
    sub_r.set_published(PublishedSource {{
        epoch: 7, dependency: KickDependency::new(13, 88), execution_share: 42,
        readers: readers_r.clone(), render: true,
    }});
    let sources = Sources {{
        sources: vec![Source {{ submission: sub_c.clone() }}, Source {{ submission: sub_r.clone() }}],
    }};
    let backend = Backend {{ context: Context {{ share_id: 42 }} }};
    let port = Port {{ generation: 7, recovery_state: 0 }};

    let (d, r, n, holds, rmask, wmask) =
        backend.resolve_direct_render_sources(&port, 7, true, &sources).unwrap();
    assert_eq!(n, 2);
    assert_eq!(d[0], KickDependency::new(6, 55));
    assert!(!r[0]);
    assert_eq!(d[1], KickDependency::new(13, 88));
    assert!(r[1]);
    assert_eq!(rmask, 0b10);
    assert_eq!(wmask, 0b11);
    assert_eq!(holds.len(), 2);
    assert_eq!(readers_c.load(Ordering::Acquire), 1);
    assert_eq!(readers_r.load(Ordering::Acquire), 1);
    drop(holds);
    assert_eq!(readers_c.load(Ordering::Acquire), 0);
    assert_eq!(readers_r.load(Ordering::Acquire), 0);

    // 5. Non-M5, different execution share, unshared, multi-member, recovery, error -> None with zero leaked holds.
    assert!(backend.resolve_direct_render_sources(&port, 7, false, &sources).is_none());
    let other_exec = Backend {{ context: Context {{ share_id: 99 }} }};
    assert!(other_exec.resolve_direct_render_sources(&port, 7, true, &sources).is_none());
    let unshared = Backend {{ context: Context {{ share_id: 0 }} }};
    assert!(unshared.resolve_direct_render_sources(&port, 7, true, &sources).is_none());
    let recovering = Port {{ generation: 7, recovery_state: 1 }};
    assert!(backend.resolve_direct_render_sources(&recovering, 7, true, &sources).is_none());
    // Incomplete multi-member returns None; complete multi-member resolves lock-free.
    let sub_multi = Submission::new(42, true);
    let multi_src = Sources {{ sources: vec![Source {{ submission: sub_multi.clone() }}] }};
    assert!(backend.resolve_direct_render_sources(&port, 7, true, &multi_src).is_none());
    sub_multi.set_published_multi(vec![
        PublishedSource {{
            epoch: 7, dependency: KickDependency::new(9, 10), execution_share: 42,
            readers: readers_c.clone(), render: false,
        }},
        PublishedSource {{
            epoch: 7, dependency: KickDependency::new(14, 20), execution_share: 42,
            readers: readers_r.clone(), render: true,
        }},
    ]);
    let (dm, rm, nm, hm, rmask_m, wmask_m) =
        backend.resolve_direct_render_sources(&port, 7, true, &multi_src).unwrap();
    assert_eq!(nm, 2);
    assert_eq!(dm[0], KickDependency::new(9, 10));
    assert!(!rm[0]);
    assert_eq!(dm[1], KickDependency::new(14, 20));
    assert!(rm[1]);
    assert_eq!(rmask_m, 0b1);
    assert_eq!(wmask_m, 0b1);
    assert_eq!(hm.len(), 2);
    assert_eq!((readers_c.load(Ordering::Acquire), readers_r.load(Ordering::Acquire)), (1, 1));
    drop(hm);
    assert_eq!(readers_c.load(Ordering::Acquire), 0);
    assert_eq!(readers_r.load(Ordering::Acquire), 0);

    // 6. Retired source skipped with zero holds; errored source fails resolution cleanly.
    sub_c.retired.store(true, Ordering::Release);
    let (_, _, n2, holds2, rmask2, wmask2) =
        backend.resolve_direct_render_sources(&port, 7, true, &sources).unwrap();
    assert_eq!(n2, 1);
    assert_eq!(rmask2, 0b10);
    assert_eq!(wmask2, 0b10);
    assert_eq!(holds2.len(), 1);
    drop(holds2);
    sub_r.error.store(EIO, Ordering::Release);
    assert!(backend.resolve_direct_render_sources(&port, 7, true, &sources).is_none());
    assert_eq!(readers_c.load(Ordering::Acquire), 0);
    assert_eq!(readers_r.load(Ordering::Acquire), 0);

    println!("PASS g17-m5-render-consumer-tests");
}}
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=MUTATIONS)
    args = ap.parse_args()

    structural(args.mutation)
    src = build_rust_harness(args.mutation)
    with tempfile.TemporaryDirectory(prefix='g17-hopb-') as tmp:
        rs = os.path.join(tmp, 'harness.rs')
        bin_path = os.path.join(tmp, 'harness')
        Path(rs).write_text(src)
        c = subprocess.run(['rustc', '--edition=2021', '-O', rs, '-o', bin_path],
                           capture_output=True, text=True)
        if c.returncode != 0:
            sys.stderr.write(c.stderr)
            return 2
        r = subprocess.run([bin_path], capture_output=True, text=True)
        sys.stdout.write(r.stdout)
        sys.stderr.write(r.stderr)
        return r.returncode


if __name__ == '__main__':
    sys.exit(main())
