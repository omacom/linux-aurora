#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test for M5 render sources, multi-command producers, consumer-prefix relaxation,
and partial conversion: compute commands of another queue waiting in firmware for
single-render, multi-render, and mixed compute+render submissions.

Builds the real Rust items, extracted from the driver, against small stand-ins and runs them:

1. `sync_input::source_eligibility()`, `submission_source_eligibility()`,
   `consumer_prefix_allows_sources()` and `Refusal`:
   - compute producers keep the single-command rule bit for bit;
   - multi-render and mixed compute+render submissions are eligible iff every command satisfies
     `source_eligibility()`, and any member with outputs, pending publication, weak compute
     visibility, or unsupported render disqualifies the whole submission;
   - consumer-prefix relaxation allows conversion whenever `EnqueueOrdering` produced no host
     wait and no covered failure (unfinished same-queue renders ordered in firmware do not block).
2. `Pair::count_input_sources()`, `Pair::source_dependency_counted()`, `Pair::source_dependency()`,
   `Pair::no_source_readers()`, `Pair::detachable()`, `Pair::can_park()`, and
   `compute::Queue::count_input_sources()` / `source_dependency_counted()`:
   - single-render and multi-render producers resolve to the newest fragment kick on each pair
     with one reader hold per referenced pair, blocking detach/rebind/park until the hold drops;
   - mixed compute+render producers resolve across both compute channels and render pairs;
   - cross-VM (`EINVAL`), epoch mismatch / quarantine / replay / failed group (`EAGAIN`),
     cancel (`ECANCELED`), failed source (`PRODUCER_FAILED`), and non-M5 graphs (`EINVAL`) on
     ANY matching member fail before taking any hold.
3. Multi-member `Submission` lifecycle (`unretired`, `enqueued`, `ready_fences`, `set_published`,
   `note_retired`):
   - multi-member sources never publish a single-kick lock-free snapshot;
   - `retired` flips only when the last member retires (with idempotent per-member accounting);
   - `ready_fences()` stays `None` until `mark_enqueued()` and then exposes both render and
     compute scheduled fences for mixed submissions.
4. `render_snapshot_dependency()`: lent-pair single-render snapshot holds first and revalidates.
5. Partial conversion & structural checks on the production sources:
   - non-convertible (`Foreign`, `OtherVm`, `Producer*`, overflow) leaves are retained as host
     dependencies while valid same-VM sources convert, without dropping any non-convertible leaf;
   - publication, cancel recheck, `commit()` allocation order, multi-member device-mutex scans,
     consumer-prefix ordering, `mark_source_enqueued()`, consumer marking, and replay loss rules.
"""
import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
G17 = ROOT / 'drivers/gpu/drm/asahi/g17'


def item(source, signature):
    assert source.count(signature) == 1, signature
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def fail(path, source, needle, why):
    line = source.find(needle)
    number = source[:line].count('\n') + 1 if line >= 0 else 0
    print(f'FAIL line {number}: {path}: {why}')
    sys.exit(1)


def ordered(path, source, *parts):
    at = -1
    for part in parts:
        index = source.find(part, at + 1)
        if index < 0:
            fail(path, source, parts[0], f'expected {part!r} after the preceding steps')
        at = index


def mutate(text, old, new, mutation, name):
    if mutation != name:
        return text
    assert text.count(old) == 1, (name, old)
    return text.replace(old, new, 1)


def structural(mutation):
    render = (G17 / 'queue/render.rs').read_text()
    parked = (G17 / 'queue/render/parked.rs').read_text()
    runtime = (G17 / 'runtime.rs').read_text()
    backend = (G17 / 'runtime/backend.rs').read_text()
    queue = (G17 / 'queue/mod.rs').read_text()
    completion = (G17 / 'completion.rs').read_text()

    publish = item(render, '    pub(crate) fn publish(')
    publish = mutate(publish, '''                if packet.cancel_requested() {
                    packet.completion.clear_source_published();
                }''', '', mutation, 'publish-without-cancel-recheck')
    publish = mutate(publish, '''        self.announce_publication(
            host,
            outer,
            lease.free_list_generation,
            policy.priority(),
            &packet,
            defer,
        )?;
        // Publish a single-render firmware-source snapshot only after `announce_publication`
        // has exposed the retained pair and rung the doorbell (matching compute publication),
        // so a direct consumer never observes a kick before outer exposure or after an error.
        if (m5 || self.firmware_render_sources) && !packet.cancel_requested() {
            if let Some(fragment) = fragment {
                packet.completion.note_source_published(crate::g17::fence::PublishedSource {
                    epoch,
                    published,
                    dependency: fragment,
                    stamp_va: 0,
                    execution_share: packet.context.execution_share_id(),
                    readers: self.source_readers.clone(),
                    render: true,
                });
                if packet.cancel_requested() {
                    packet.completion.clear_source_published();
                }
            }
        }''', '''        if (m5 || self.firmware_render_sources) && !packet.cancel_requested() {
            if let Some(fragment) = fragment {
                packet.completion.note_source_published(crate::g17::fence::PublishedSource {
                    epoch,
                    published,
                    dependency: fragment,
                    stamp_va: 0,
                    execution_share: packet.context.execution_share_id(),
                    readers: self.source_readers.clone(),
                    render: true,
                });
                if packet.cancel_requested() {
                    packet.completion.clear_source_published();
                }
            }
        }
        self.announce_publication(
            host,
            outer,
            lease.free_list_generation,
            policy.priority(),
            &packet,
            defer,
        )?;''', mutation, 'render-snapshot-before-announce')
    ordered('queue/render.rs', publish, 'let (epoch, policy) = self.publication_preflight(',
            '.push(Active {', 'epoch,', 'fragment_kick.commit();',
            'packet.completion.note_render_publication(fragment);',
            'self.announce_publication(',
            'if (m5 || self.firmware_render_sources) && !packet.cancel_requested() {', 'note_source_published(',
            'readers: self.source_readers.clone(),', 'render: true,',
            'if packet.cancel_requested() {\n                    packet.completion.clear_source_published();')

    commit = item(parked, 'pub(crate) fn commit(')
    commit = mutate(commit, '''        let source_readers = Arc::new(core::sync::atomic::AtomicU32::new(0), GFP_KERNEL)?;
        let kicks = self.kicks.take().ok_or(EIO)?;''', '''        let kicks = self.kicks.take().ok_or(EIO)?;
        let source_readers = Arc::new(core::sync::atomic::AtomicU32::new(0), GFP_KERNEL)?;''',
        mutation, 'commit-alloc-after-take')
    # A failed allocation must not lose the parked pair's kick queues.
    ordered('queue/render/parked.rs', commit, 'let source_readers = Arc::new(',
            'let kicks = self.kicks.take()', 'source_readers,')

    inputs = item(backend, 'fn input_sources(')
    inputs = mutate(inputs, '''                    let render_found = firmware.queues.render.count_render_input_sources(
                        submission, self.context.status(), generation);''',
                    '                    let render_found = 0usize;',
                    mutation, 'unchecked-skips-render')
    inputs = mutate(inputs, '''                    // SAFETY: As above.
                    sync_input::note_refusal(unsafe { fence::exported_refusal_raw(leaf.fence) });
                    if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {
                        return refuse(Refusal::Collect);
                    }
                    continue;''',
                    '''                    // SAFETY: As above.
                    sync_input::note_refusal(unsafe { fence::exported_refusal_raw(leaf.fence) });
                    continue;''',
                    mutation, 'partial-drops-foreign-leaf')
    inputs = mutate(inputs, '''                if !submission.same_vm(self.context.status()) {
                    sync_input::note_refusal(Refusal::OtherVm);
                    if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {
                        return refuse(Refusal::Collect);
                    }
                    continue;
                }''',
                    '''                if !submission.same_vm(self.context.status()) {
                    sync_input::note_refusal(Refusal::OtherVm);
                    continue;
                }''',
                    mutation, 'partial-drops-other-vm-leaf')
    inputs = mutate(inputs, '''                if !submission.render_execution_compatible(self.context.execution_share_id()) {
                    sync_input::note_refusal(Refusal::ProducerRender);
                    if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {
                        return refuse(Refusal::Collect);
                    }
                    continue;
                }''',
                    '',
                    mutation, 'input-sources-skip-exec-share')
    inputs = mutate(inputs, '''                if !input_retained.is_empty() {
                    kept_host = true;
                    for fence in input_retained {
                        if publication_waits.push(fence, GFP_KERNEL).is_err() {
                            return refuse(Refusal::Collect);
                        }
                    }
                }''',
                    '''                if !input_retained.is_empty() {
                    kept_host = true;
                }''',
                    mutation, 'partial-skips-retained-waits')
    ordered('runtime/backend.rs', inputs,
            'sync_input::note_refusal(unsafe { fence::exported_refusal_raw(leaf.fence) });',
            'input_retained.push(leaf.clone_fence(), GFP_KERNEL)',
            'match submission.source_status() {',
            'if !submission.same_vm(self.context.status()) {',
            'sync_input::note_refusal(Refusal::OtherVm);',
            'input_retained.push(leaf.clone_fence(), GFP_KERNEL)',
            'if !submission.render_execution_compatible(self.context.execution_share_id()) {',
            'sync_input::note_refusal(Refusal::ProducerRender);',
            'input_retained.push(leaf.clone_fence(), GFP_KERNEL)',
            'let pub_key =',
            'if input_converted {',
            'heads.push(input.clone(), GFP_KERNEL)',
            'for fence in input_retained {',
            'publication_waits.push(fence, GFP_KERNEL)',
            'if !unchecked.is_empty() {', 'let state = self.shared.state.lock();', 'for idx in unchecked {',
            'queue.count_input_sources(submission, self.context.status(), generation)',
            'count_render_input_sources(', 'compute_found + render_found >= needed',
            'if !published {', 'submission.ready_fences()',
            'if kept_host {', 'sync_input::note_partial();',
            'sync_input::Sources::new(heads, sources, coalesced_errors, publication_waits, chain)')
    gate = item(backend, 'fn firmware_render_sources(&self) -> bool {')
    gate = mutate(gate, '&& self.context.execution_share_id() != 0', '',
                  mutation, 'render-sources-ignore-exec-share')
    ordered('runtime/backend.rs', gate,
            'self.shared.m5_board.is_some_and(|board| board.firmware_cross_waits())',
            '&& self.context.execution_share_id() != 0')

    direct_resolve = item(runtime, 'fn resolve_direct_sources(')
    direct_resolve = mutate(direct_resolve, '''                if published.render && !same_execution {
                    return None;
                }''', '', mutation, 'direct-render-ignores-exec-share')
    ordered('runtime.rs', direct_resolve,
            'let same_execution =',
            'if published.render && !same_execution {',
            'return None;',
            'if m5 || same_execution {')

    sources_published = item(runtime, 'fn sources_published(')
    sources_published = mutate(sources_published, '''            let render_found = firmware.queues.render.count_render_input_sources(
                &source.submission, packet.completion.status(), generation);''',
                               '            let render_found = 0usize;',
                               mutation, 'sources-published-skips-render')
    ordered('runtime.rs', sources_published, 'let state = self.shared.state.lock();',
            'let needed = usize::from(source.submission.unretired_members());',
            'queue.count_input_sources(&source.submission,',
            'count_render_input_sources(',
            'if compute_found + render_found < needed',
            'return Ok(false);')

    publish_on = item(runtime, 'pub(super) fn publish_compute_on(')
    ordered('runtime.rs', publish_on, 'combined.insert_kick_order(*dependency)?;')

    consumer = item(runtime, 'fn publish_compute_inputs(')
    consumer = mutate(consumer, '                    source.submission.note_firmware_consumer();\n', '',
                      mutation, 'consumer-unmarked')
    consumer = mutate(consumer, '''            if found_members < needed {
                return Err(EAGAIN);
            }''', '', mutation, 'multi-skips-member-count-check')
    consumer = mutate(consumer, 'merged.insert_kick_order(dependency)?;',
                      'merged.insert(sequence, dependency)?;',
                      mutation, 'publish-inputs-zero-seq')
    consumer = mutate(consumer, '''                if render_sources & (1u64 << index) != 0 && !same_execution {
                    return Err(EINVAL);
                }''', '', mutation, 'publish-render-ignores-exec-share')
    ordered('runtime.rs', consumer,
            'merged.insert_kick_order(*dependency)?;',
            'queue.source_dependency_counted(', 'render_source_dependencies(',
            'render_snapshot_dependency(source, generation, &packet.context)?',
            'if source.submission.source_status()? {',
            'if found_members < needed {\n                return Err(EAGAIN);',
            'if render_sources & (1u64 << index) != 0 && !same_execution {',
            'merged.insert_kick_order(dependency)?;',
            'self.publish_compute_raw(', 'if packet.is_published() {',
            'if is_render || is_multi {', 'source.submission.note_firmware_consumer();',
            'sources.set_holds(holds);')

    enqueue = item(queue, '    fn enqueue(')
    ordered('queue/mod.rs', enqueue,
            'let mut ordering = EnqueueOrdering::build(',
            'super::sync_input::consumer_prefix_allows_sources(',
            '!ordering.host_waits.is_empty(),',
            'failure_count != 0,',
            'self.backend.input_sources(inputs)',
            'Completion::new(',
            'sources.clone(),')

    submit = item(queue, 'fn submit(\n        &mut self,')
    submit = mutate(submit, '            aggregate.mark_source_enqueued();\n', '',
                    mutation, 'submit-no-mark-enqueued')
    ordered('queue/mod.rs', submit,
            'self.backend.firmware_sources_need_visible_completion()',
            'self.backend.firmware_render_sources()',
            'super::sync_input::submission_source_eligibility(',
            'outputs.publish_with_status(',
            'source_members,',
            'self.context.execution_share_id(),',
            'aggregate.note_source_refusal(refusal);',
            'let aggregate = outputs.publish(',
            'self.context.execution_share_id(),',
            'aggregate.note_source_refusal(refusal);',
            'aggregate.mark_source_enqueued();')

    replay = mutate(render, '''                    let lost = (active.packet.completion.interrupted() && !snapshot.untouched())
                        || active.packet.completion.has_firmware_consumer();''',
                    '''                    let lost = active.packet.completion.interrupted() && !snapshot.untouched();''',
                    mutation, 'replay-ignores-consumer')
    ordered('queue/render.rs', replay, 'let unexecuted = witness(false);',
            '|| active.packet.completion.has_firmware_consumer();')
    # The render replay reads the source's mark through the member, as the consumer sets it.
    ordered('completion.rs', item(completion, 'pub(crate) fn has_firmware_consumer(&self) -> bool {'),
            'self.firmware_consumer.load(Ordering::Acquire)',
            '|| self.output.output().member.has_firmware_consumer()')


def build_rust_harness(mutation):
    sync_rs = (G17 / 'sync_input.rs').read_text()
    render = (G17 / 'queue/render.rs').read_text()
    compute = (G17 / 'queue/compute.rs').read_text()
    parked = (G17 / 'queue/render/parked.rs').read_text()
    runtime = (G17 / 'runtime.rs').read_text()
    fence = (G17 / 'fence.rs').read_text()
    kick_rs = (G17 / 'fw/kick.rs').read_text()
    dep_rs = (G17 / 'dependency.rs').read_text()

    kick_is_later = item(kick_rs, 'pub(crate) const fn is_later_than(self, other: Self) -> bool {')
    frontier_kick_order = item(dep_rs, 'pub(crate) fn insert_kick_order(&mut self, dependency: KickDependency) -> Result {')
    frontier_kick_order = mutate(frontier_kick_order, '''            if dependency
                .timestamp()
                .is_later_than(self.dependencies[index].timestamp())
            {''', '            if true {', mutation, 'frontier-overwrites-newer-prefix')

    refusal_enum = item(sync_rs, 'pub(crate) enum Refusal {')
    refusal_impl = item(sync_rs, 'impl Refusal {')
    eligibility = item(sync_rs, 'pub(crate) fn source_eligibility(')
    eligibility = mutate(eligibility, '    } else if render_sources {', '    } else if true {',
                         mutation, 'render-source-ungated')
    eligibility = mutate(eligibility, '''    if has_outputs {
        return Err(Refusal::ProducerOutputs);
    }''', '', mutation, 'outputs-source')
    sub_eligibility = item(sync_rs, 'pub(crate) fn submission_source_eligibility<I>(')
    sub_eligibility = mutate(sub_eligibility,
                             '        count = count.checked_add(1).ok_or(Refusal::ProducerMulti)?;',
                             '        count = count.checked_add(1).ok_or(Refusal::ProducerMulti)?; break;',
                             mutation, 'multi-ignores-later-outputs')
    sub_eligibility = mutate(sub_eligibility, '''    if count == 0 {
        return Err(Refusal::ProducerMulti);
    }''', '', mutation, 'multi-allows-empty')
    prefix_allows = item(sync_rs, 'pub(crate) const fn consumer_prefix_allows_sources(')
    prefix_allows = mutate(prefix_allows, '!has_host_waits && !has_covered_failure',
                           '!has_covered_failure', mutation, 'prefix-ignores-host-waits')
    prefix_allows = mutate(prefix_allows, '!has_host_waits && !has_covered_failure',
                           '!has_host_waits', mutation, 'prefix-ignores-failure')
    hold_impl = item(sync_rs, 'impl Hold {')
    hold_drop = item(sync_rs, 'impl Drop for Hold {')
    hint_impl = item(sync_rs, 'impl ReaderHint {')

    no_readers = item(render, 'pub(crate) fn no_source_readers(&self) -> bool {')
    count_sources = item(render, 'pub(crate) fn count_input_sources(\n        &self,\n        source: &Arc<crate::g17::fence::Submission>,')
    count_sources = mutate(count_sources, '                !active.stamps_owed\n                    && ',
                           '                ', mutation, 'render-counts-stamps-owed')
    dep_counted = item(render, 'pub(crate) fn source_dependency_counted(\n        &mut self,\n        source: &crate::g17::sync_input::Source,')
    dep_counted = mutate(dep_counted, 'if active.stamps_owed || !active.packet.completion.is_input_source(&source.submission) {',
                         'if !active.packet.completion.is_input_source(&source.submission) {',
                         mutation, 'render-dep-includes-stamps-owed')
    dep_counted = mutate(dep_counted, '''            if !Arc::ptr_eq(active.packet.completion.status(), status)
                || !allow_render
                || !active.packet.context.shares_execution(consumer)
            {''',
                         '''            if !allow_render
                || !active.packet.context.shares_execution(consumer)
            {''', mutation, 'skip-vm-check')
    dep_counted = mutate(dep_counted, '''                || !active.packet.context.shares_execution(consumer)
            {''',
                         '''            {''', mutation, 'skip-render-exec-share')
    dep_counted = mutate(dep_counted, ' || active.failed || active.epoch != epoch {', ' || active.failed {',
                         mutation, 'skip-epoch-check')
    dep_counted = mutate(dep_counted, 'if self.quarantined || self.replay.len() != 0 || active.failed ||',
                         'if', mutation, 'skip-quarantine-check')
    dep_counted = mutate(dep_counted, '''            if active.packet.cancel_requested() {
                return Err(ECANCELED);
            }''', '', mutation, 'skip-cancel-check')
    dep_counted = mutate(dep_counted, '''            if active.stamps_owed || !active.packet.completion.is_input_source(&source.submission) {
                continue;
            }''', '''            if active.stamps_owed || !active.packet.completion.is_input_source(&source.submission) {
                continue;
            }
            core::mem::forget(self.source_hint.hold(&self.source_readers)?);''',
                         mutation, 'hold-before-checks')
    dep_counted = mutate(dep_counted,
                         '            if newest.is_none_or(|(published, _, _)| active.published > published) {',
                         '            if newest.is_none() {',
                         mutation, 'pair-picks-first-member')
    detachable = item(render, 'pub(crate) fn detachable(&self) -> Result<bool> {')
    detachable = mutate(detachable, '            && self.no_source_readers()\n', '\n',
                        mutation, 'detach-ignores-readers')
    can_park = item(parked, 'pub(crate) fn can_park(&self, context: &Arc<Context>) -> Result<bool> {')
    can_park = mutate(can_park, ' && self.no_source_readers()', '', mutation, 'park-ignores-readers')

    c_count_sources = item(compute, 'pub(crate) fn count_input_sources(\n        &self,\n        source: &Arc<crate::g17::fence::Submission>,')
    c_count_sources = mutate(c_count_sources, '                !active.stamps_owed\n                    && ',
                             '                ', mutation, 'compute-counts-stamps-owed')
    c_dep_counted = item(compute, 'pub(crate) fn source_dependency_counted(\n        &mut self,\n        source: &crate::g17::sync_input::Source,')
    c_dep_counted = mutate(c_dep_counted, 'if active.stamps_owed || !active.packet.completion.is_input_source(&source.submission) {',
                           'if !active.packet.completion.is_input_source(&source.submission) {',
                           mutation, 'compute-dep-includes-stamps-owed')
    c_dep_counted = mutate(c_dep_counted,
                           '            if newest.is_none_or(|(published, _, _)| active.published > published) {',
                           '            if newest.is_none() {',
                           mutation, 'compute-picks-first-member')

    snapshot = item(runtime, 'fn render_snapshot_dependency(')
    snapshot = mutate(snapshot, '''    if !published.render {
        return Ok(None);
    }''', '', mutation, 'snapshot-any-source')
    snapshot = mutate(snapshot, '''    if share == 0 || share != published.execution_share {
        return Err(EINVAL);
    }''', '', mutation, 'snapshot-ignores-exec-share')
    snapshot = mutate(snapshot, '''    if source.submission.source_status()? || !source.submission.has_published_epoch(generation) {
        return Ok(None);
    }''', '', mutation, 'snapshot-no-revalidate')

    # Extract real multi-member Submission/Member lifecycle methods from fence.rs.
    sub_impl = item(fence, 'impl Submission {')
    sub_compat = item(sub_impl, 'pub(super) fn render_execution_compatible(&self, consumer_share: u64) -> bool {')
    sub_compat = mutate(sub_compat,
                        '!self.has_render || (self.execution_share != 0 && self.execution_share == consumer_share)',
                        'true',
                        mutation, 'compat-ignores-share')
    sub_ready_fences = item(sub_impl, 'pub(super) fn ready_fences(&self) -> Option<[Option<Fence>; 2]> {')
    sub_ready_fences = mutate(sub_ready_fences,
                              'if !self.firmware_source || !self.enqueued.load(Ordering::Acquire) {',
                              'if !self.firmware_source {',
                              mutation, 'ready-before-enqueued')
    sub_set_published = item(sub_impl, 'pub(super) fn set_published(&self, source: PublishedSource) {')
    sub_set_published_multi = item(sub_impl, 'fn set_published_multi(&self, source: PublishedSource) {')
    sub_set_published_multi = mutate(
        sub_set_published_multi,
        'if state.published_multi_count >= self.source_members {',
        'if state.published_multi_count >= 1 {',
        mutation, 'multi-publishes-snapshot')
    sub_published_sources = item(sub_impl, 'pub(super) fn published_sources(&self, epoch: u64, out: &mut KVec<PublishedSource>) -> bool {')
    sub_set_ready = item(sub_impl, 'fn set_ready(&self, compute: bool, ready: Fence) {')
    member_impl = item(fence, 'impl Member {')
    member_note_retired = item(member_impl, 'pub(super) fn note_retired(&self) {')
    member_note_retired = mutate(member_note_retired,
                                 'if source.unretired.fetch_sub(1, Ordering::AcqRel) == 1 {',
                                 'if source.unretired.fetch_sub(1, Ordering::AcqRel) >= 1 {',
                                 mutation, 'multi-retire-on-first')

    def host(text):
        for old, new in (('crate::g17::fence::Submission', 'Submission'),
                         ('crate::g17::sync_input::Source', 'Source'),
                         ('crate::g17::queue::compute::SourceDependency', 'SourceDependency'),
                         ('crate::g17::context::Context', 'Context'),
                         ('crate::g17::fw::kick::KickDependency', 'KickDependency'),
                         ('crate::g17::fw::kick::KickTimestamp', 'KickTimestamp'),
                         ('super::sync_input::Source', 'Source'),
                         ('super::sync_input::Hold', 'Hold'),
                         ('super::context::Context', 'Context'),
                         ('super::queue::compute::SourceDependency', 'SourceDependency'),
                         ('self.state.lock()', 'self.state.lock().unwrap()'),
                         ('pub(crate) ', ''), ('pub(super) ', '')):
            text = text.replace(old, new)
        return text

    return f'''
#![allow(dead_code)]
use std::sync::{{Arc, Mutex, atomic::{{AtomicBool, AtomicI32, AtomicU32, AtomicU64, AtomicU8, Ordering}}}};

type Result<T = ()> = std::result::Result<T, i32>;
const EIO: i32 = -5;
const EAGAIN: i32 = -11;
const EBUSY: i32 = -16;
const EINVAL: i32 = -22;
const EOVERFLOW: i32 = -75;
const ECANCELED: i32 = -125;
const PRODUCER_FAILED: i32 = -1000;
const STAMP: usize = 0x40;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
{host(refusal_enum)}
{host(refusal_impl)}
{host(eligibility)}
{host(sub_eligibility)}
{host(prefix_allows)}

struct Hold(Arc<AtomicU32>);
{host(hold_impl)}
{host(hold_drop)}
struct ReaderHint {{ possible: bool }}
{host(hint_impl)}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Fence(u64);
struct VmStatus;
const KICK_TIMESTAMP_BITS: u32 = 40;
const KICK_TIMESTAMP_MASK: u64 = (1 << KICK_TIMESTAMP_BITS) - 1;
const KICK_TIMESTAMP_HALF: u64 = 1 << (KICK_TIMESTAMP_BITS - 1);
const KICK_BARRIERS_MAX: usize = 31;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct KickTimestamp(u64);
impl KickTimestamp {{
    fn new(v: u64) -> Option<Self> {{ (v & !KICK_TIMESTAMP_MASK == 0).then_some(Self(v)) }}
    {host(kick_is_later)}
}}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct KickDependency {{ qid: u8, kick: u64 }}
impl KickDependency {{
    const ZERO: Self = Self {{ qid: 0, kick: 0 }};
    fn new(qid: u8, timestamp: KickTimestamp) -> Option<Self> {{
        (qid <= 0x7f).then_some(Self {{ qid, kick: timestamp.0 }})
    }}
    fn qid(self) -> u8 {{ self.qid }}
    fn timestamp(self) -> KickTimestamp {{ KickTimestamp(self.kick) }}
}}
struct Frontier {{
    dependencies: [KickDependency; KICK_BARRIERS_MAX],
    sequences: [u64; KICK_BARRIERS_MAX],
    count: usize,
}}
impl Frontier {{
    const fn new() -> Self {{
        Self {{ dependencies: [KickDependency::ZERO; KICK_BARRIERS_MAX], sequences: [0; KICK_BARRIERS_MAX], count: 0 }}
    }}
    fn as_slice(&self) -> &[KickDependency] {{ &self.dependencies[..self.count] }}
    {host(frontier_kick_order)}
}}
#[derive(Clone)]
struct PublishedSource {{
    epoch: u64, published: u64, dependency: KickDependency, stamp_va: u64,
    execution_share: u64, readers: Arc<AtomicU32>, render: bool,
}}
struct SubState {{
    work: Option<()>,
    ready: Option<Fence>,
    ready_compute: Option<Fence>,
    published: Option<PublishedSource>,
    published_multi: Vec<PublishedSource>,
    published_multi_epoch: u64,
    published_multi_count: u8,
    released: bool,
}}
struct Submission {{
    state: Mutex<SubState>,
    vm_status: Option<()>,
    firmware_source: bool,
    source_members: u8,
    has_render: bool,
    execution_share: u64,
    unretired: AtomicU8,
    enqueued: AtomicBool,
    error: AtomicI32,
    failed: AtomicBool,
    retired: AtomicBool,
    published_epoch: AtomicU64,
    multi_published_any: AtomicBool,
    published_render: AtomicBool,
    published_order: AtomicU64,
}}
impl Submission {{
    const PUBLISHED_SEQ_MASK: u64 = (1u64 << 56) - 1;
    fn encode_epoch(epoch: u64) -> u64 {{ epoch.wrapping_add(1) }}
    fn encode_order(qid: u8, published: u64) -> u64 {{ (u64::from(qid) << 56) | published }}
    fn new_with(source_members: u8, has_render: bool, execution_share: u64) -> Arc<Self> {{
        let firmware_source = source_members != 0;
        Arc::new(Self {{
            state: Mutex::new(SubState {{
                work: if source_members == 1 {{ Some(()) }} else {{ None }},
                ready: None, ready_compute: None, published: None,
                published_multi: Vec::new(), published_multi_epoch: 0, published_multi_count: 0,
                released: false,
            }}),
            vm_status: Some(()),
            firmware_source,
            source_members,
            has_render,
            execution_share,
            unretired: AtomicU8::new(source_members),
            enqueued: AtomicBool::new(source_members <= 1),
            error: AtomicI32::new(0),
            failed: AtomicBool::new(false),
            retired: AtomicBool::new(false),
            published_epoch: AtomicU64::new(0),
            multi_published_any: AtomicBool::new(false),
            published_render: AtomicBool::new(false),
            published_order: AtomicU64::new(0),
        }})
    }}
    fn new_members(source_members: u8) -> Arc<Self> {{ Self::new_with(source_members, true, 9) }}
    fn new() -> Arc<Self> {{ Self::new_members(1) }}
    {host(sub_compat)}
    fn is_multi_member(&self) -> bool {{ self.source_members > 1 }}
    fn unretired_members(&self) -> u8 {{ self.unretired.load(Ordering::Acquire) }}
    fn mark_enqueued(&self) {{ self.enqueued.store(true, Ordering::Release); }}
    fn clear_published(&self) {{
        self.published_epoch.store(0, Ordering::Release);
        self.multi_published_any.store(false, Ordering::Release);
        let mut s = self.state.lock().unwrap();
        s.published = None;
        s.published_multi.clear();
        s.published_multi_count = 0;
        s.published_multi_epoch = 0;
    }}
    fn source_status(&self) -> Result<bool> {{
        if self.failed.load(Ordering::Acquire) || self.error.load(Ordering::Acquire) != 0 {{
            return Err(PRODUCER_FAILED);
        }}
        Ok(self.retired.load(Ordering::Acquire))
    }}
    fn published_source(&self, epoch: u64) -> Option<PublishedSource> {{
        if self.is_multi_member() {{ return None; }}
        self.state.lock().unwrap().published.clone().filter(|p| p.epoch == epoch)
    }}
    fn has_published_epoch(&self, epoch: u64) -> bool {{
        if self.is_multi_member() {{
            let tag = Self::encode_epoch(epoch);
            return self.firmware_source && tag != 0 && self.published_epoch.load(Ordering::Acquire) == tag;
        }}
        !self.retired.load(Ordering::Acquire) && !self.failed.load(Ordering::Acquire)
            && self.state.lock().unwrap().published.as_ref().is_some_and(|p| p.epoch == epoch)
    }}
    {host(sub_ready_fences)}
    {host(sub_set_published)}
    {host(sub_set_published_multi).replace("else if state.published_multi.push(source, GFP_KERNEL).is_err() {\n            self.published_epoch.store(0, Ordering::Release);\n            return;\n        }", "else { state.published_multi.push(source); }")}
    {host(sub_published_sources).replace("KVec<PublishedSource>", "Vec<PublishedSource>").replace("return out.push(source.clone(), GFP_KERNEL).is_ok();", "out.push(source.clone()); return true;").replace("if out.reserve(state.published_multi.len(), GFP_KERNEL).is_err() {\n            return false;\n        }", "out.reserve(state.published_multi.len());").replace("if out.push_within_capacity(source.clone()).is_err() {\n                out.clear();\n                return false;\n            }", "out.push(source.clone());")}
    {host(sub_set_ready)}
}}
struct FakeAggregate(Arc<Submission>);
impl FakeAggregate {{ fn source(&self) -> &Arc<Submission> {{ &self.0 }} }}
struct Member {{ aggregate: FakeAggregate, retired: AtomicBool }}
impl Member {{
    fn new(sub: &Arc<Submission>) -> Self {{
        Self {{ aggregate: FakeAggregate(sub.clone()), retired: AtomicBool::new(false) }}
    }}
    {host(member_note_retired)}
}}

struct Source {{ submission: Arc<Submission> }}
struct Context {{ share: u64 }}
impl Context {{
    fn shares_execution(&self, other: &Context) -> bool {{ self.share != 0 && self.share == other.share }}
    fn execution_share_id(&self) -> u64 {{ self.share }}
}}
struct Completion {{ status: Arc<VmStatus>, source: Option<Arc<Submission>> }}
impl Completion {{
    fn status(&self) -> &Arc<VmStatus> {{ &self.status }}
    fn is_input_source(&self, source: &Arc<Submission>) -> bool {{
        self.source.as_ref().is_some_and(|own| Arc::ptr_eq(own, source))
    }}
}}
struct Packet {{ completion: Completion, context: Context, cancelled: AtomicBool }}
impl Packet {{ fn cancel_requested(&self) -> bool {{ self.cancelled.load(Ordering::Acquire) }} }}
struct Active {{ published: u64, epoch: u64, failed: bool, stamps_owed: bool, packet: Arc<Packet>, kicks: [KickTimestamp; 2] }}
struct Tracker<T>(Vec<T>);
impl<T> Tracker<T> {{
    fn iter(&self) -> std::slice::Iter<'_, T> {{ self.0.iter() }}
    fn len(&self) -> usize {{ self.0.len() }}
}}
struct Graph {{ m5: bool }}
impl Graph {{ fn is_m5(&self) -> bool {{ self.m5 }} }}
struct Memory {{ graph: Graph }}
struct Previous {{ memory: Option<()>, ready: bool }}
type SourceDependency = (u64, KickDependency, u64, u32, Hold, bool);
struct Pair {{
    active: Tracker<Active>, replay: Tracker<()>, quarantined: bool, memory: Memory, pair_qids: [u8; 2],
    source_readers: Arc<AtomicU32>, source_hint: ReaderHint, channel_error: bool,
    displaced: Option<()>, previous: Option<Previous>, context_update: bool, idle: bool,
    owner: Option<u64>, ctx: Arc<Context>, firmware_render_sources: bool,
}}
impl Pair {{
    fn qids(&self) -> [u8; 2] {{ self.pair_qids }}
    fn context(&self) -> &Arc<Context> {{ &self.ctx }}
    fn idle_for_context(&self, _context: &Arc<Context>) -> Result<bool> {{ Ok(self.idle) }}
    fn can_park_backing(&self, _context: &Arc<Context>) -> Result<bool> {{ Ok(true) }}
    {host(no_readers)}
    {host(count_sources)}
    {host(dep_counted)}
    fn has_input_source(&self, source: &Arc<Submission>, status: &Arc<VmStatus>, epoch: u64) -> bool {{
        self.count_input_sources(source, status, epoch) != 0
    }}
    fn source_dependency(&mut self, source: &Source, status: &Arc<VmStatus>, epoch: u64, consumer: &Context) -> Result<Option<SourceDependency>> {{
        Ok(self.source_dependency_counted(source, status, epoch, consumer)?.map(|(_, d)| d))
    }}
    {host(detachable)}
    {host(can_park)}
}}
#[derive(Clone, Copy)]
struct Ticket {{ epoch: u64, kick: u64 }}
struct ComputeActive {{ published: u64, stamps_owed: bool, ticket: Option<Ticket>, packet: Arc<Packet> }}
struct Replays {{ len: usize }}
struct Support;
impl Support {{ fn gpu_va(&self) -> u64 {{ 0x1000 }} }}
struct ComputeGraph {{ support: Support }}
struct ComputeQueue {{
    active: Vec<ComputeActive>, replays: Replays, quarantined: bool, qid: u8,
    graph: ComputeGraph, source_readers: Arc<AtomicU32>, source_hint: ReaderHint,
}}
impl ComputeQueue {{
    fn qid(&self) -> u8 {{ self.qid }}
    fn valid_ticket(&self, _active: &ComputeActive, _ticket: &Ticket) -> Result {{ Ok(()) }}
    {host(c_count_sources)}
    {host(c_dep_counted)}
}}
{host(snapshot)}

fn old_compute_rule(visible: bool, outputs: bool, pending: bool, required: bool) -> bool {{
    (visible || !required) && !outputs && !pending
}}

fn make_packet(source: &Arc<Submission>, status: &Arc<VmStatus>, share: u64) -> Arc<Packet> {{
    Arc::new(Packet {{
        completion: Completion {{ status: status.clone(), source: Some(source.clone()) }},
        context: Context {{ share }},
        cancelled: AtomicBool::new(false),
    }})
}}

fn pair(source: &Arc<Submission>, status: &Arc<VmStatus>, epoch: u64) -> Pair {{
    let packet = make_packet(source, status, 9);
    Pair {{
        active: Tracker(vec![Active {{ published: 41, epoch, failed: false, stamps_owed: false, packet, kicks: [KickTimestamp(70), KickTimestamp(71)] }}]),
        replay: Tracker(Vec::new()), quarantined: false, memory: Memory {{ graph: Graph {{ m5: true }} }},
        pair_qids: [12, 13], source_readers: Arc::new(AtomicU32::new(0)), source_hint: ReaderHint {{ possible: false }},
        channel_error: false, displaced: None, previous: None, context_update: false, idle: true,
        owner: None, ctx: Arc::new(Context {{ share: 9 }}), firmware_render_sources: false,
    }}
}}

fn readers(pair: &Pair) -> u32 {{ pair.source_readers.load(Ordering::Acquire) }}

fn main() {{
    // 1. Eligibility: single-command, multi-render, mixed compute+render, and consumer prefix.
    for bits in 0..64u32 {{
        let b = |n: u32| bits & (1 << n) != 0;
        let (compute, visible, outputs, pending, required, render_sources) = (b(0), b(1), b(2), b(3), b(4), b(5));
        let got = source_eligibility(compute, visible, outputs, pending, required, render_sources);
        if compute {{
            assert_eq!(got.is_ok(), old_compute_rule(visible, outputs, pending, required), "compute rule changed: {{bits:#x}}");
        }} else {{
            assert_eq!(got.is_ok(), render_sources && !outputs && !pending, "render rule: {{bits:#x}}");
        }}
    }}
    assert_eq!(source_eligibility(false, false, false, false, true, false), Err(Refusal::ProducerRender));
    assert_eq!(source_eligibility(false, false, true, false, true, true), Err(Refusal::ProducerOutputs));
    assert_eq!(source_eligibility(true, false, false, false, true, true), Err(Refusal::ProducerNotVisible));
    assert_eq!(source_eligibility(false, false, false, true, true, true), Err(Refusal::ProducerPending));
    // Phase 2: multi-render (2-render GTA V shape) and mixed 5R+3C shape.
    assert_eq!(submission_source_eligibility([(false, false, false, false); 2], true, true), Ok(2));
    assert_eq!(
        submission_source_eligibility(
            [
                (false, false, false, false),
                (false, false, false, false),
                (true, true, false, false),
            ],
            true,
            true,
        ),
        Ok(3)
    );
    assert_eq!(
        submission_source_eligibility(
            [(false, false, false, false), (false, false, true, false)],
            true,
            true,
        ),
        Err(Refusal::ProducerOutputs),
        "second command outputs must disqualify multi-command producer"
    );
    assert_eq!(
        submission_source_eligibility(
            [(false, false, false, false), (true, false, false, false)],
            true,
            true,
        ),
        Err(Refusal::ProducerNotVisible),
        "weak compute in mixed producer must disqualify it"
    );
    assert_eq!(
        submission_source_eligibility([(false, false, false, false); 2], true, false),
        Err(Refusal::ProducerRender)
    );
    assert_eq!(
        submission_source_eligibility([(true, true, false, false); 3], true, false),
        Ok(3),
        "multi-command pure compute with visible completion stays eligible when render sources are disabled"
    );
    assert_eq!(
        submission_source_eligibility(
            [(true, true, false, false), (false, false, false, false)],
            true,
            false,
        ),
        Err(Refusal::ProducerRender),
        "mixed render+compute must be refused with ProducerRender when render sources are disabled"
    );
    assert_eq!(
        submission_source_eligibility(std::iter::empty(), true, true),
        Err(Refusal::ProducerMulti),
        "empty submission cannot be a source"
    );
    assert!(consumer_prefix_allows_sources(false, false));
    assert!(!consumer_prefix_allows_sources(true, false), "host wait must refuse conversion");
    assert!(!consumer_prefix_allows_sources(false, true), "covered failure must refuse conversion");
    assert!(!consumer_prefix_allows_sources(true, true));
    for value in 0..Refusal::COUNT as u8 {{ assert_eq!(Refusal::from_u8(value).to_u8(), value); }}
    assert_eq!(Refusal::from_u8(Refusal::COUNT as u8), Refusal::Foreign);
    assert_eq!(Refusal::NAMES.len(), Refusal::COUNT);

    let vm = Arc::new(VmStatus);
    let other_vm = Arc::new(VmStatus);
    let consumer = Context {{ share: 9 }};

    // 2a. Single-render, same VM, same epoch: fragment kick, one hold, pair stays put while held.
    let source = Source {{ submission: Submission::new() }};
    let mut p = pair(&source.submission, &vm, 7);
    assert!(p.has_input_source(&source.submission, &vm, 7));
    assert_eq!(p.count_input_sources(&source.submission, &vm, 7), 1);
    assert!(p.detachable().unwrap() && p.can_park(&p.ctx.clone()).unwrap());
    let (published, dependency, stamp, slot, hold, shared) = p.source_dependency(&source, &vm, 7, &consumer).unwrap().unwrap();
    assert_eq!((published, dependency, stamp, slot, shared), (41, KickDependency {{ qid: 13, kick: 71 }}, 0, 13, true));
    assert_eq!(readers(&p), 1);
    assert!(!p.no_source_readers());
    assert!(!p.detachable().unwrap(), "a held pair must not be detached or rebound");
    assert!(!p.can_park(&p.ctx.clone()).unwrap(), "a held pair must not be parked");
    drop(hold);
    assert_eq!(readers(&p), 0);
    assert!(p.detachable().unwrap() && p.can_park(&p.ctx.clone()).unwrap());

    // 2b. Another VM's render or a different/unshared execution context: refused before any hold.
    assert!(!p.has_input_source(&source.submission, &other_vm, 7));
    assert_eq!(p.source_dependency(&source, &other_vm, 7, &consumer).err(), Some(EINVAL));
    let other_exec = Context {{ share: 10 }};
    let unshared_exec = Context {{ share: 0 }};
    assert_eq!(
        p.source_dependency(&source, &vm, 7, &other_exec).err(),
        Some(EINVAL),
        "same-VM different-execution render->compute must be refused before any hold"
    );
    assert_eq!(
        p.source_dependency(&source, &vm, 7, &unshared_exec).err(),
        Some(EINVAL),
        "unshared execution context render->compute must be refused before any hold"
    );
    assert_eq!(readers(&p), 0);

    // 2b2. Submission::render_execution_compatible gates render sources strictly on same_execution
    //      while keeping pure-compute sources unaffected.
    let render_shared = Submission::new_with(1, true, 9);
    let render_unshared = Submission::new_with(1, true, 0);
    let compute_unshared = Submission::new_with(1, false, 0);
    assert!(render_shared.render_execution_compatible(9), "same_execution render->compute converts to firmware input");
    assert!(!render_shared.render_execution_compatible(10), "different execution_share render->compute stays on CPU path");
    assert!(!render_shared.render_execution_compatible(0), "unshared consumer must keep render on CPU path");
    assert!(!render_unshared.render_execution_compatible(0), "unshared producer must not match unshared consumer");
    assert!(!render_unshared.render_execution_compatible(9), "unshared producer must stay on CPU path");
    assert!(compute_unshared.render_execution_compatible(0), "pure compute stays governed by visible-completion rule");
    assert!(compute_unshared.render_execution_compatible(9));

    // 2c. Another epoch, a quarantined, replaying or failed pair: the host waits.
    assert!(!p.has_input_source(&source.submission, &vm, 8));
    assert_eq!(p.source_dependency(&source, &vm, 8, &consumer).err(), Some(EAGAIN));
    p.quarantined = true;
    assert!(!p.has_input_source(&source.submission, &vm, 7));
    assert_eq!(p.source_dependency(&source, &vm, 7, &consumer).err(), Some(EAGAIN));
    p.quarantined = false;
    p.replay.0.push(());
    assert_eq!(p.source_dependency(&source, &vm, 7, &consumer).err(), Some(EAGAIN));
    p.replay.0.clear();
    p.active.0[0].failed = true;
    assert!(!p.has_input_source(&source.submission, &vm, 7));
    assert_eq!(p.source_dependency(&source, &vm, 7, &consumer).err(), Some(EAGAIN));
    p.active.0[0].failed = false;
    assert_eq!(readers(&p), 0);

    // 2d. A cancelled producer and a failed source fail the lookup without a hold.
    p.active.0[0].packet.cancelled.store(true, Ordering::Release);
    assert_eq!(p.source_dependency(&source, &vm, 7, &consumer).err(), Some(ECANCELED));
    p.active.0[0].packet.cancelled.store(false, Ordering::Release);
    source.submission.failed.store(true, Ordering::Release);
    assert_eq!(p.source_dependency(&source, &vm, 7, &consumer).err(), Some(PRODUCER_FAILED));
    source.submission.failed.store(false, Ordering::Release);
    assert_eq!(readers(&p), 0);

    // 2e. Non-M5 without firmware_render_sources: refused; T6041 (firmware_render_sources=true) allowed.
    p.memory.graph.m5 = false;
    assert_eq!(p.source_dependency(&source, &vm, 7, &consumer).err(), Some(EINVAL));
    p.firmware_render_sources = true;
    {{
        let (_, dependency, _, _, hold, shared) = p.source_dependency(&source, &vm, 7, &consumer).unwrap().unwrap();
        assert_eq!((dependency, shared), (KickDependency {{ qid: 13, kick: 71 }}, true));
        drop(hold);
    }}
    p.firmware_render_sources = false;
    p.memory.graph.m5 = true;
    let elsewhere = Source {{ submission: Submission::new() }};
    assert!(p.source_dependency(&elsewhere, &vm, 7, &consumer).unwrap().is_none());
    assert_eq!(readers(&p), 0);

    // 2f. Phase 2: multi-render producer (2 renders on one pair) selects newest kick (R1) with 1 hold,
    // and rejects mid-flight fault/cancel on the 2nd render without leaking any hold.
    let multi_sub = Submission::new_members(2);
    let multi = Source {{ submission: multi_sub.clone() }};
    let mut mp = pair(&multi_sub, &vm, 7);
    mp.active.0.push(Active {{
        published: 45, epoch: 7, failed: false, stamps_owed: false,
        packet: make_packet(&multi_sub, &vm, 9),
        kicks: [KickTimestamp(80), KickTimestamp(85)],
    }});
    assert_eq!(mp.count_input_sources(&multi_sub, &vm, 7), 2);
    {{
        let (matched, (published, dep, _, slot, hold, _)) =
            mp.source_dependency_counted(&multi, &vm, 7, &consumer).unwrap().unwrap();
        assert_eq!(matched, 2);
        assert_eq!((published, dep, slot), (45, KickDependency {{ qid: 13, kick: 85 }}, 13),
                   "multi-render on one pair must name the newest fragment kick");
        assert_eq!(readers(&mp), 1);
        assert!(!mp.detachable().unwrap() && !mp.can_park(&mp.ctx.clone()).unwrap());
        drop(hold);
    }}
    assert_eq!(readers(&mp), 0);
    // Mid-flight fault or cancel on the 2nd render must fail lookup with zero holds taken.
    mp.active.0[1].failed = true;
    assert_eq!(mp.source_dependency_counted(&multi, &vm, 7, &consumer).err(), Some(EAGAIN));
    assert_eq!(readers(&mp), 0);
    mp.active.0[1].failed = false;
    mp.active.0[1].packet.cancelled.store(true, Ordering::Release);
    assert_eq!(mp.source_dependency_counted(&multi, &vm, 7, &consumer).err(), Some(ECANCELED));
    assert_eq!(readers(&mp), 0);
    mp.active.0[1].packet.cancelled.store(false, Ordering::Release);

    // 2g. Phase 2: mixed compute+render producer (2 renders across 2 pairs + 2 computes on channel):
    // compute channel must also select its newest active kick (C1) and count both members,
    // all referenced pairs/channels stay held until consumer retires, and incomplete publication
    // releases all acquired holds cleanly.
    let mixed_sub = Submission::new_members(4);
    let mixed = Source {{ submission: mixed_sub.clone() }};
    let mut p0 = pair(&mixed_sub, &vm, 7);
    p0.pair_qids = [12, 13];
    let mut p1 = pair(&mixed_sub, &vm, 7);
    p1.pair_qids = [14, 15];
    p1.active.0[0].published = 43;
    p1.active.0[0].kicks = [KickTimestamp(90), KickTimestamp(91)];
    let mut cq = ComputeQueue {{
        active: vec![
            ComputeActive {{ published: 50, stamps_owed: false, ticket: Some(Ticket {{ epoch: 7, kick: 200 }}), packet: make_packet(&mixed_sub, &vm, 9) }},
            ComputeActive {{ published: 55, stamps_owed: false, ticket: Some(Ticket {{ epoch: 7, kick: 205 }}), packet: make_packet(&mixed_sub, &vm, 9) }},
        ],
        replays: Replays {{ len: 0 }}, quarantined: false, qid: 22,
        graph: ComputeGraph {{ support: Support }},
        source_readers: Arc::new(AtomicU32::new(0)), source_hint: ReaderHint {{ possible: false }},
    }};
    assert_eq!(
        p0.count_input_sources(&mixed_sub, &vm, 7)
            + p1.count_input_sources(&mixed_sub, &vm, 7)
            + cq.count_input_sources(&mixed_sub, &vm, 7),
        usize::from(mixed_sub.unretired_members())
    );
    {{
        let (r0_m, r0_dep) = p0.source_dependency_counted(&mixed, &vm, 7, &consumer).unwrap().unwrap();
        let (r1_m, r1_dep) = p1.source_dependency_counted(&mixed, &vm, 7, &consumer).unwrap().unwrap();
        let (c_m, c_dep) = cq.source_dependency_counted(&mixed, &vm, 7, &consumer).unwrap().unwrap();
        assert_eq!(r0_m + r1_m + c_m, 4);
        assert_eq!((r0_dep.1, r1_dep.1, c_dep.1), (
            KickDependency {{ qid: 13, kick: 71 }},
            KickDependency {{ qid: 15, kick: 91 }},
            KickDependency {{ qid: 22, kick: 205 }},
        ));
        assert_eq!((readers(&p0), readers(&p1), cq.source_readers.load(Ordering::Acquire)), (1, 1, 1));
        assert!(!p0.detachable().unwrap() && !p1.detachable().unwrap());
        assert!(!p0.can_park(&p0.ctx.clone()).unwrap() && !p1.can_park(&p1.ctx.clone()).unwrap());
        drop((r0_dep, r1_dep, c_dep));
    }}
    assert_eq!((readers(&p0), readers(&p1), cq.source_readers.load(Ordering::Acquire)), (0, 0, 0));
    assert!(p0.detachable().unwrap() && p1.detachable().unwrap());
    // Incomplete publication (p1 missing/lent): dropping partial holds leaves zero readers.
    {{
        let (r0_m, r0_dep) = p0.source_dependency_counted(&mixed, &vm, 7, &consumer).unwrap().unwrap();
        let (c_m, c_dep) = cq.source_dependency_counted(&mixed, &vm, 7, &consumer).unwrap().unwrap();
        assert!(r0_m + c_m < usize::from(mixed_sub.unretired_members()));
        drop((r0_dep, c_dep));
    }}
    assert_eq!((readers(&p0), cq.source_readers.load(Ordering::Acquire)), (0, 0));
    // Cross-VM rejection on compute channel takes no hold.
    assert_eq!(cq.source_dependency_counted(&mixed, &other_vm, 7, &consumer).err(), Some(EINVAL));
    assert_eq!(cq.source_readers.load(Ordering::Acquire), 0);

    // 2h. Phase 2: multi-member Submission lifecycle (complete multi-QID snapshot, enqueued gate, last-member retire).
    let sub2 = Submission::new_members(2);
    let snap_readers = Arc::new(AtomicU32::new(0));
    let snap_readers_c = Arc::new(AtomicU32::new(0));
    sub2.set_published(PublishedSource {{
        epoch: 7, published: 99, dependency: KickDependency {{ qid: 13, kick: 99 }}, stamp_va: 0,
        execution_share: 9, readers: snap_readers.clone(), render: true,
    }});
    assert!(sub2.published_source(7).is_none(), "multi-member source must not publish a single-kick snapshot");
    assert!(!sub2.has_published_epoch(7), "partial multi-member source must not expose published_epoch before all members publish");
    let mut multi_out = Vec::new();
    assert!(!sub2.published_sources(7, &mut multi_out));
    sub2.set_published(PublishedSource {{
        epoch: 7, published: 100, dependency: KickDependency {{ qid: 6, kick: 100 }}, stamp_va: 0,
        execution_share: 9, readers: snap_readers_c.clone(), render: false,
    }});
    assert!(sub2.has_published_epoch(7), "complete multi-member source exposes published_epoch");
    assert!(sub2.published_sources(7, &mut multi_out));
    assert_eq!(multi_out.len(), 2);
    assert!(sub2.published_source(7).is_none(), "single-kick published_source remains None for multi-member");
    sub2.state.lock().unwrap().work = None;
    // Ready fences stay hidden until mark_enqueued(), and record both render & compute engines.
    sub2.set_ready(false, Fence(101));
    sub2.set_ready(false, Fence(102));
    sub2.set_ready(true, Fence(201));
    assert!(sub2.ready_fences().is_none(), "ready_fences must stay None until all members are enqueued");
    sub2.mark_enqueued();
    assert_eq!(sub2.ready_fences(), Some([Some(Fence(102)), Some(Fence(201))]),
               "ready_fences must expose latest render and compute scheduled fences");
    // Retirement only marks the submission retired when the LAST member retires (and is idempotent).
    let m0 = Member::new(&sub2);
    let m1 = Member::new(&sub2);
    m0.note_retired();
    assert!(!sub2.has_published_epoch(7), "partial retirement must invalidate multi-member snapshot");
    assert_eq!(sub2.unretired_members(), 1);
    assert_eq!(sub2.source_status(), Ok(false), "retiring member 0 of 2 must not mark submission retired");
    m0.note_retired();
    assert_eq!(sub2.unretired_members(), 1, "repeated note_retired on same member must be a no-op");
    assert_eq!(sub2.source_status(), Ok(false));
    m1.note_retired();
    assert_eq!(sub2.unretired_members(), 0);
    assert_eq!(sub2.source_status(), Ok(true), "retiring last member marks submission retired");

    // 3. Snapshot of a lent pair: render only, this epoch only, revalidated after the hold.
    let lent = Source {{ submission: Submission::new() }};
    let lent_readers = Arc::new(AtomicU32::new(0));
    let snap = |render: bool| PublishedSource {{
        epoch: 7, published: 52, dependency: KickDependency {{ qid: 21, kick: 300 }}, stamp_va: 0,
        execution_share: 9, readers: lent_readers.clone(), render,
    }};
    *lent.submission.state.lock().unwrap().published.get_or_insert(snap(false)) = snap(false);
    assert!(render_snapshot_dependency(&lent, 7, &consumer).unwrap().is_none(), "a compute snapshot is not a render source");
    lent.submission.state.lock().unwrap().published = Some(snap(true));
    assert!(render_snapshot_dependency(&lent, 8, &consumer).unwrap().is_none());
    {{
        let (published, dependency, _, slot, _hold, shared) = render_snapshot_dependency(&lent, 7, &consumer).unwrap().unwrap();
        assert_eq!((published, dependency, slot, shared), (52, KickDependency {{ qid: 21, kick: 300 }}, 21, true));
        assert_eq!(lent_readers.load(Ordering::Acquire), 1);
    }}
    assert_eq!(lent_readers.load(Ordering::Acquire), 0);
    assert_eq!(
        render_snapshot_dependency(&lent, 7, &other_exec).err(),
        Some(EINVAL),
        "lent render snapshot must reject different execution_share before taking any hold"
    );
    assert_eq!(
        render_snapshot_dependency(&lent, 7, &unshared_exec).err(),
        Some(EINVAL),
        "lent render snapshot must reject unshared consumer before taking any hold"
    );
    assert_eq!(lent_readers.load(Ordering::Acquire), 0);
    lent.submission.retired.store(true, Ordering::Release);
    assert!(render_snapshot_dependency(&lent, 7, &consumer).unwrap().is_none(), "retired meanwhile: no wait");
    lent.submission.retired.store(false, Ordering::Release);
    lent.submission.failed.store(true, Ordering::Release);
    assert_eq!(render_snapshot_dependency(&lent, 7, &consumer).err(), Some(PRODUCER_FAILED));
    assert_eq!(lent_readers.load(Ordering::Acquire), 0, "no hold survives a refused snapshot");

    // 4. Stampless-retired (`stamps_owed`) active entries must never count as unretired members
    //    or satisfy a multi-command producer before its unpublished sibling publishes.
    let owed_sub = Submission::new_members(2);
    let owed_src = Source {{ submission: owed_sub.clone() }};
    let owed_m0 = Member::new(&owed_sub);
    // Member 0 retired stampless (unretired: 2 -> 1), while still holding its active descriptor
    // with `stamps_owed = true`, and member 1 is still unpublished in drm_sched.
    owed_m0.note_retired();
    assert_eq!(owed_sub.unretired_members(), 1);
    let mut cq_owed = ComputeQueue {{
        active: vec![ComputeActive {{
            published: 60, stamps_owed: true,
            ticket: Some(Ticket {{ epoch: 7, kick: 210 }}),
            packet: make_packet(&owed_sub, &vm, 9),
        }}],
        replays: Replays {{ len: 0 }}, quarantined: false, qid: 23,
        graph: ComputeGraph {{ support: Support }},
        source_readers: Arc::new(AtomicU32::new(0)), source_hint: ReaderHint {{ possible: false }},
    }};
    assert_eq!(
        cq_owed.count_input_sources(&owed_sub, &vm, 7), 0,
        "stampless-retired compute member must not inflate count_input_sources"
    );
    assert!(
        cq_owed.source_dependency_counted(&owed_src, &vm, 7, &consumer).unwrap().is_none(),
        "stampless-retired compute member must not satisfy source_dependency_counted"
    );
    assert_eq!(cq_owed.source_readers.load(Ordering::Acquire), 0);
    // Once member 1 publishes (`stamps_owed = false`), lookup finds only member 1.
    cq_owed.active.push(ComputeActive {{
        published: 61, stamps_owed: false,
        ticket: Some(Ticket {{ epoch: 7, kick: 211 }}),
        packet: make_packet(&owed_sub, &vm, 9),
    }});
    assert_eq!(cq_owed.count_input_sources(&owed_sub, &vm, 7), 1);
    {{
        let (matched, (published, dep, _, _, hold, _)) =
            cq_owed.source_dependency_counted(&owed_src, &vm, 7, &consumer).unwrap().unwrap();
        assert_eq!((matched, published, dep), (1, 61, KickDependency {{ qid: 23, kick: 211 }}));
        drop(hold);
    }}
    // Same invariant on render pairs.
    let mut rp_owed = pair(&owed_sub, &vm, 7);
    rp_owed.active.0[0].stamps_owed = true;
    assert_eq!(
        rp_owed.count_input_sources(&owed_sub, &vm, 7), 0,
        "stampless-retired render member must not inflate count_input_sources"
    );
    assert!(
        rp_owed.source_dependency_counted(&owed_src, &vm, 7, &consumer).unwrap().is_none(),
        "stampless-retired render member must not satisfy source_dependency_counted"
    );
    assert_eq!(readers(&rp_owed), 0);

    // 5. Frontier::insert_kick_order preserves the newer kick on a shared QID across
    //    incompatible logical sequence spaces (same-queue prefix vs cross-queue source),
    //    including 40-bit modular wraparound.
    let mut frontier = Frontier::new();
    let newer_prefix = KickDependency::new(13, KickTimestamp::new(85).unwrap()).unwrap();
    let older_source = KickDependency::new(13, KickTimestamp::new(71).unwrap()).unwrap();
    let newest_source = KickDependency::new(13, KickTimestamp::new(92).unwrap()).unwrap();
    frontier.insert_kick_order(newer_prefix).unwrap();
    frontier.insert_kick_order(older_source).unwrap();
    assert_eq!(
        frontier.as_slice(), &[newer_prefix],
        "an older input source must never overwrite a newer same-queue prefix on the same QID"
    );
    frontier.insert_kick_order(newest_source).unwrap();
    assert_eq!(frontier.as_slice(), &[newest_source]);
    let mut wrap = Frontier::new();
    let before_wrap = KickDependency::new(7, KickTimestamp::new((1u64 << 40) - 2).unwrap()).unwrap();
    let after_wrap = KickDependency::new(7, KickTimestamp::new(3).unwrap()).unwrap();
    wrap.insert_kick_order(before_wrap).unwrap();
    wrap.insert_kick_order(after_wrap).unwrap();
    assert_eq!(wrap.as_slice(), &[after_wrap]);
    wrap.insert_kick_order(before_wrap).unwrap();
    assert_eq!(wrap.as_slice(), &[after_wrap]);

    println!("PASS g17-m5-render-source-tests");
}}
'''


MUTATIONS = (
    'render-source-ungated', 'outputs-source', 'skip-vm-check', 'skip-epoch-check',
    'skip-quarantine-check', 'skip-cancel-check', 'hold-before-checks', 'detach-ignores-readers',
    'park-ignores-readers', 'snapshot-any-source', 'snapshot-no-revalidate',
    'publish-without-cancel-recheck', 'commit-alloc-after-take', 'unchecked-skips-render',
    'sources-published-skips-render', 'consumer-unmarked', 'replay-ignores-consumer',
    # Phase 2 mutations:
    'multi-ignores-later-outputs', 'multi-allows-empty', 'prefix-ignores-host-waits',
    'prefix-ignores-failure', 'pair-picks-first-member', 'compute-picks-first-member',
    'multi-retire-on-first', 'multi-publishes-snapshot', 'ready-before-enqueued',
    'multi-skips-member-count-check', 'partial-drops-foreign-leaf', 'partial-drops-other-vm-leaf',
    'partial-skips-retained-waits', 'submit-no-mark-enqueued',
    # M5 Hop A same_execution gating, owed-stamp, kick-order, and snapshot-order regressions:
    'render-sources-ignore-exec-share', 'input-sources-skip-exec-share',
    'direct-render-ignores-exec-share', 'publish-render-ignores-exec-share',
    'compat-ignores-share', 'skip-render-exec-share', 'snapshot-ignores-exec-share',
    'render-snapshot-before-announce', 'publish-inputs-zero-seq',
    'frontier-overwrites-newer-prefix', 'compute-counts-stamps-owed',
    'compute-dep-includes-stamps-owed', 'render-counts-stamps-owed',
    'render-dep-includes-stamps-owed',
)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=MUTATIONS)
    args = parser.parse_args()
    structural(args.mutation)
    rustc = os.environ.get('HOSTRUSTC', 'rustc')
    with tempfile.TemporaryDirectory(prefix='g17-render-source-') as td:
        rs_file = Path(td) / 'render_source.rs'
        rs_exe = Path(td) / 'render_source'
        rs_file.write_text(build_rust_harness(args.mutation))
        subprocess.run([rustc, '--edition=2021', '-O', '-o', str(rs_exe), str(rs_file)], check=True)
        sys.exit(subprocess.run([str(rs_exe)]).returncode)


if __name__ == '__main__':
    main()
