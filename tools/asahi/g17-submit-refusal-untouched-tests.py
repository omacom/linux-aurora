#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""A refused G17 SUBMIT leaves its outputs untouched (feature bit 48).

KUnit (asahi_g17_aggregate_promise) checks the two decisions, untouched_refusal
and submit_result. This checks that the submit path consults them at every
place the outputs could be changed before publication, which KUnit cannot
reach without DRM sync objects:

- Outputs::new returns without installing allocation_failure on a refusal;
- Outputs' Drop leaves the outputs alone on a refusal;
- G17's submit reports no allocation_failure on a refusal, and passes its
  result through submit_result, so a late ENOMEM/ENOSPC is EIO;
- drm_asahi_submit::flags stays MBZ;
- only G17 reports DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED;
- a queue-budget wait that fails after the outputs were resolved (EIO, ENOENT)
  hands them to the queue, which fails them through fail_unsubmitted, with the
  queue's preallocated allocation_failure if no fresh error fence can be had
  (KUnit asahi_g17_aggregate_promise checks what that installs);
- the submission's fence reaches the outputs only after the enqueue loop
  (Outputs::install), and is left out only while no command was queued;
- creating the submission stores nothing in an output: the cumulative signal
  is prepared there and committed by install;
- a failure after a command was queued is never ENOMEM;
- a failed queue-budget wait leaves the outputs alone when the ioctl is called
  again as it is (ERESTARTSYS, EAGAIN) or refused, as the install does
  (fence::untouched).

--mutation new-installs / drop-installs / no-errno-map / flags-accepted /
not-reported / admission-untouched / no-failure-fallback / rebuild-after-admission /
install-early /
ignore-queued / queued-enomem / wait-fails-retried inject each fault and must be caught.
"""
import argparse
import re
import sys
from pathlib import Path

ASAHI = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi'


def item(source, signature):
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def sources(mutation):
    files = {n: (ASAHI / n).read_text() for n in ('g17/fence.rs', 'g17/queue/mod.rs', 'file.rs', 'g17/mod.rs', 'g17/sync_scope.c', 'g17/sync_output.c')}
    if mutation == 'new-installs':
        files['g17/fence.rs'] = files['g17/fence.rs'].replace(
            'if untouched_refusal(false, &Err(error)) {', 'if false {', 1)
    elif mutation == 'drop-installs':
        files['g17/fence.rs'] = files['g17/fence.rs'].replace(
            'if untouched_refusal(false, &self.result) {', 'if false {', 1)
    elif mutation == 'no-errno-map':
        files['g17/queue/mod.rs'] = files['g17/queue/mod.rs'].replace(
            'let result = super::fence::submit_result(outputs.published(), result);', '', 1)
    elif mutation == 'flags-accepted':
        files['file.rs'] = files['file.rs'].replace('if data.flags != 0 || data.pad != 0 {', 'if data.pad != 0 {', 1)
    elif mutation == 'admission-untouched':
        files['file.rs'] = files['file.rs'].replace(
            '                guard.queue.fail_admission(syncs, data.in_sync_count as usize, error);\n', '', 1)
    elif mutation == 'rebuild-after-admission':
        rebuild = ('            if let Err(e) = guard.rebuild_if_needed(reg_data, file.inner().usage.clone()) {\n'
                   '                guard.return_cmdbuf(cmdbuf);\n'
                   '                return Err(e);\n'
                   '            }\n')
        text = files['file.rs']
        assert rebuild in text
        text = text.replace(rebuild, '', 1)
        tail = '        };\n        let ret = guard.queue.submit('
        assert tail in text
        files['file.rs'] = text.replace(tail, '        };\n' + rebuild.replace('            ', '        ', 1)
                                        .replace('\n                ', '\n            ').replace('\n            }', '\n        }')
                                        + '        let ret = guard.queue.submit(', 1)
    elif mutation == 'no-failure-fallback':
        files['g17/fence.rs'] = files['g17/fence.rs'].replace(
            'let fence = fence.as_ref().unwrap_or(allocation_failure);',
            'let Ok(fence) = fence.as_ref() else { return };', 1)
    elif mutation == 'install-early':
        files['g17/fence.rs'] = files['g17/fence.rs'].replace(
            'bundle.prepare(&submission.fence(), compute_only)?;\n        }\n        Ok(submission)',
            'bundle.prepare(&submission.fence(), compute_only)?;\n        }\n        self.install();\n        Ok(submission)', 1)
    elif mutation == 'ignore-queued':
        files['g17/queue/mod.rs'] = files['g17/queue/mod.rs'].replace(
            'untouched(enqueued != 0, &result)', 'untouched(false, &result)', 1)
    elif mutation == 'wait-fails-retried':
        files['g17/fence.rs'] = files['g17/fence.rs'].replace(
            '    if untouched(false, &Err(error)) {\n        return;\n    }\n',
            '    if error == ERESTARTSYS || untouched_refusal(false, &Err(error)) {\n        return;\n    }\n', 1)
    elif mutation == 'queued-enomem':
        files['g17/queue/mod.rs'] = files['g17/queue/mod.rs'].replace(
            '.push_within_capacity(order.sequence, fences).map_err(|_| EIO)?;',
            '.push_within_capacity(order.sequence, fences)?;', 1)
    elif mutation == 'not-reported':
        files['g17/mod.rs'] = files['g17/mod.rs'].replace(
            '| uapi::DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED as u64\n', '', 1)
    return files


def check(files):
    failures = []
    fence = files['g17/fence.rs']
    new = item(fence, 'pub(crate) fn new(\n        contexts: &FenceContexts,')
    if 'if untouched_refusal(false, &Err(error)) {' not in new:
        failures.append('FAIL line 1: Outputs::new installs allocation_failure on a refusal')
    drop = item(fence, 'impl Drop for Outputs')
    if 'if untouched_refusal(false, &self.result) {' not in drop:
        failures.append('FAIL line 2: Outputs drop installs the fallback on a refusal')
    queue = files['g17/queue/mod.rs']
    submit = item(queue, 'impl<B: Backend> crate::queue::Queue for Queue<B>')
    submit = item(submit, 'fn submit(')
    if '!super::fence::untouched_refusal(false, &Err(error))' not in submit:
        failures.append('FAIL line 3: submit reports allocation_failure on a refusal')
    if 'super::fence::submit_result(outputs.published(), result)' not in submit:
        failures.append('FAIL line 4: a late ENOMEM/ENOSPC is not returned as EIO')
    publish = item(fence, 'fn publish_source(')
    state = item(fence, 'pub(crate) fn published(')
    if ('self.installed' not in state
            or 'bundle.prepare(' not in publish or 'self.installed = true;' in publish
            or 'if !self.installed && !untouched(false, &self.result)' not in drop):
        failures.append('FAIL: cumulative allocation failure publishes the private aggregate')
    if 'if super::fence::untouched(outputs.published(), &result)' not in submit:
        failures.append('FAIL: refusal trace exposes a private fence')
    scope = files['g17/sync_scope.c']
    create = item(scope, 'struct dma_fence *asahi_g17_scope_create(')
    signals = files['g17/sync_output.c']
    commit = item(signals, 'void asahi_g17_signals_commit(')
    free = item(signals, 'void asahi_g17_signals_free(')
    if ('dma_fence_add_callback' in create or 'asahi_g17_scope_arm(' in create
            or not 0 <= commit.find('asahi_g17_scope_arm(scope)') < commit.find('asahi_g17_signal_install')
            or 'dma_fence_put(bundle->scope)' not in free):
        failures.append('FAIL: an abandoned scope keeps callback or child references')
    ioctl = item(files['file.rs'], 'pub(crate) fn submit(\n        device: &AsahiDrmDevice,')
    if 'if data.flags != 0 || data.pad != 0 {' not in ioctl:
        failures.append('FAIL line 5: drm_asahi_submit::flags is not MBZ')
    if 'DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED' not in item(files['g17/mod.rs'], 'fn get_params('):
        failures.append('FAIL line 6: G17 does not report the feature')
    wait = item(ioctl, 'if let Err(error) = room.wait() {')
    if 'guard.queue.fail_admission(syncs, data.in_sync_count as usize, error);' not in wait:
        failures.append('FAIL line 10: a failed queue-budget wait leaves the resolved outputs untouched')
    g17 = item(item(queue, 'impl<B: Backend> crate::queue::Queue for Queue<B>'), 'fn fail_admission(')
    if 'super::fence::fail_unsubmitted(' not in g17:
        failures.append('FAIL line 11: G17 does not fail the outputs of a failed queue-budget wait')
    rebuild = ioctl.find('guard.rebuild_if_needed(')
    room = ioctl.find('let Some(room) = guard.queue.admission().filter(|room| room.must_wait()) else {')
    if not 0 <= rebuild < room:
        failures.append('FAIL line 13: a submitter checks a room other than the live, rebuilt queue\'s')
    unsubmitted = item(fence, 'pub(crate) fn fail_unsubmitted(')
    if 'if untouched(false, &Err(error)) {\n        return;\n    }' not in unsubmitted:
        failures.append('FAIL line 25: a failed wait fails outputs the ioctl is called again with (EAGAIN, ERESTARTSYS)')
    resolved = item(fence, 'fn fail_resolved(')
    if ('fail_resolved(fence, syncs, input_count, allocation_failure);' not in unsubmitted
            or 'let fence = fence.as_ref().unwrap_or(allocation_failure);' not in resolved):
        failures.append('FAIL line 12: a failed wait whose error fence cannot be allocated leaves the outputs')
    publish = '\n'.join(l.split('//')[0] for l in item(fence, 'fn publish_source(').split('\n'))
    if 'install(' in publish or 'commit(' in publish:
        failures.append('FAIL line 7: creating the submission stores it in the outputs')
    loop_end = submit.find('enqueued += 1;')
    gate = submit.find('if !super::fence::untouched(enqueued != 0, &result) {\n            outputs.install();')
    if loop_end < 0 or gate < loop_end:
        failures.append('FAIL line 8: the outputs are not installed after the loop, gated on queued commands')
    install_trace = re.compile(r'super::trace::submit\(\s*1,')
    trace_sites = list(install_trace.finditer(submit))
    published = 'if outputs.published() {'
    if (len(trace_sites) != 1 or gate < 0 or published not in submit[gate:]
            or not install_trace.search(item(submit[gate:], published))):
        failures.append('FAIL: the installation trace must follow publication')
    enqueue = item(queue, 'fn enqueue(')
    if enqueue.count('.map_err(|_| EIO)?;') < 2:
        failures.append('FAIL line 9: a failure after a command was queued can read as ENOMEM')
    return failures


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=['new-installs', 'drop-installs', 'no-errno-map',
                                               'flags-accepted', 'not-reported', 'admission-untouched',
                                               'no-failure-fallback', 'rebuild-after-admission',
                                               'install-early', 'ignore-queued', 'queued-enomem',
                                               'wait-fails-retried'])
    args = parser.parse_args()
    failures = check(sources(args.mutation))
    for f in failures:
        print(f)
    if failures:
        sys.exit(1)
    print('ok: a refused submission leaves its outputs untouched')


if __name__ == '__main__':
    main()
