#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Run every Aurora host test: tools/asahi, the GPU/display and the Apple driver selftests.

Each tools/asahi test runs under `python3 -I` with its own output directory,
once as a control and once per mutation or old-code negative control listed
below. A mutation run is only accepted as a kill when the test reports one
(an assertion, an abort or a panic of the built control), so a mutant that
merely stops compiling is a failure, not a pass.

Every tools/asahi/*-tests.{py,rs,sh} file and every Python script in
tools/testing/selftests/drivers/apple must appear here (the Apple ones that
need the hardware are listed as such). A new test that is not registered fails
the run, so it cannot be silently skipped.

Negative controls read older revisions with `git show`, so the checkout needs
the commits (a full or treeless clone, not a depth-1 one).

A test that reads device trees gets '{dtc}', this tree's scripts/dtc/dtc, built
with the kconfig tool unless --dtc names one.

Usage: tools/asahi/run-host-tests.py [--jobs N] [--work DIR] [--only SUBSTR]
"""
import argparse
import concurrent.futures
import os
import re
import shlex
import shutil
import signal
import stat
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ASAHI = ROOT / 'tools/asahi'
GPU = ROOT / 'tools/testing/selftests/drivers/gpu'
APPLE = ROOT / 'tools/testing/selftests/drivers/apple'
AVE_TESTS = ROOT / 'drivers/media/platform/apple/ave/tests'

PASS = 'pass'
KILL = 'kill'

# A killed mutant shows the failing control: a C assertion or abort (-6), or
# a Rust panic (exit 101). A Python traceback means the harness itself broke.
KILL_SIGN = re.compile(r'FAIL line [0-9]+|Assertion|": -6\b|"exit": 101\b|panicked at')
BROKEN_SIGN = re.compile(r'Traceback \(most recent call last\)')


def out(flag='--out'):
    return [flag, '{out}']


def mutations(flag, names, base, expect=KILL):
    return [(base + [flag, n], expect) for n in names]


# test file -> [(arguments, expectation)]. '{out}' is a fresh directory.
ASAHI_TESTS = {
    'amdgpu-vcn-rlc-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-vcn-header-bounds', 'drop-rlc-csb-enomem'), out()),
    'amdgpu-vm-16k-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-subpage-offset', 'drop-spanned-contiguity',
                                   'drop-rom-nonposted'), out()),
    'g14-v27-2-pool-tests.py': [(out(), PASS)] + mutations(
        '--mutation', ['flip-on-encode', 'no-publish-flip'], out()),
    'g16-restart-budget-tests.py': [(out(), PASS)] + mutations(
        '--mutation', ('ignore-charged', 'short-circuit-charge'), out()),
    'g16-stats-tests.py': [([], PASS)] + mutations(
        '--mutation', ('drop-t8132-protocol', 'drop-t6030-protocol',
                       'set-t6030-powered-638',
                       'drop-register-qualified', 'drop-sleep-guard',
                       'drop-handoff-guard'), []),
    'g18-stage9-worker-tests.py': [(out(), PASS)] + mutations(
        '--mutation', ['no-wait', 'signal-before-drop'], out()),
    'g18-compute-resources-feature-tests.py': [([], PASS)] + mutations(
        '--mutation', ['drop-g18', 'always-on', 'report-g17', 'colliding-bit',
                       'drop-parse-flag'], []),
    'aurora-wake-output-tests.py': [(out(), PASS)],
    'nouveau-bar-16k-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('old-page-mask', 'drop-addr-nonposted',
                                   'drop-nonposted-fault-migrate',
                                   'drop-vm-bind-page-check',
                                   'drop-push-iomem', 'drop-acquire-iomap-np'), out()),
    'xe-16k-nonposted-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('ring-ctl-page-size', 'guc-page-shift',
                                   'emit-pte-page-size', 'query-min-align-4k',
                                   'drop-xe-nonposted-io', 'drop-xe-fault-migrate'), out()),
    'dcpext26-crossbar-union-tests.py': [([], PASS), (['--drop-native26'], KILL), (['--drop-t8132'], KILL),
                                         (['--drop-on-link'], KILL)],
    'dcpext26-suspend-route-tests.py': [([], PASS), (['--native-parks'], KILL), (['--drop-h17p-park'], KILL)],
    'j613-mux-order-tests.py': [([], PASS), (['--negative-control'], KILL),
                                 (['--ignore-nomodeset'], KILL), (['--drop-failed-completion'], KILL),
                                 (['--ignore-external-node'], KILL), (['--drop-board-scope'], KILL)],
    'display-sleep-merge-tests.py': [(out(), PASS)],
    'dcpext26-slot-unregister-tests.py': [(out(), PASS)],
    'dcpext26-budget-tests.py': [([], PASS)],
    'mcc-boot-dma-tests.py': [([], PASS), (['--accept-unresolved'], KILL), (['--ignore-detached-supplier'], KILL),
                              (['--final-skips-unresolved'], KILL),
                              (['--detach-retired-only'], KILL),
                              (['--resume-after-detach'], KILL)],
    'dcp-peer-shown-tests.py': [([], PASS), (['--always-shown'], KILL), (['--owner-only'], KILL)],
    'dcp-crtc-release-tests.py': [([], PASS), (['--release-on-relink'], KILL),
                                  (['--keep-on-unplug'], KILL), (['--release-on-sleep'], KILL),
                                  (['--release-at-prepare'], KILL), (['--keep-after-sleep'], KILL),
                                  (['--keep-on-safe'], KILL), (['--ignore-replug'], KILL)],
    'dcpext26-queue-tests.py': [([], PASS), (['--drop-v27-close'], KILL)],
    'rtkit-v27-late-tests.py': [(out(), PASS), (out() + ['--consume-committed'], KILL),
                                (out() + ['--fail-foreign'], KILL)],
    'dcpext26-retrain-tests.py': [([], PASS), (['--negative-control'], KILL)],
    'dcp-ext-repower-tests.py': [([], PASS), (['--negative-control'], KILL)],
    'dcpext26-lifecycle-tests.py': [([], PASS)],
    'dcpext26-modeset-tests.py': [([], PASS)],
    'dcpext26-parity-tests.py': [([], PASS)],
    'dcpext26-present-tests.py': [([], PASS)],
    'dcpext26-profile-tests.py': [([], PASS)],
    'dcpext26-edid-tests.py': [([], PASS)],
    'dcpext26-changeset-tests.py': [([], PASS)],
    'dcpext26-admission-tests.py': [([], PASS)],

    'dcpext26-startup-tests.py': [([], PASS)],
    'iomfb-startup-tests.py': [([], PASS)],
    'atc-dp-drive-tests.py': [([], PASS)] + mutations(
        '--mutation', ['eopnotsupp', 'accept-with-rate', 'refuse-drive'], []),
    'dcp-v27-dptx-layout-tests.py': [([], PASS)] + mutations(
        '--mutation', ['ignore-advertisement', 'ignore-pinned', 'ignore-dcpext',
                       'ignore-typec-routes', 'ignore-fixed-phy'], []),
    'dptx-set-active-lane-count-tests.py': [([], PASS)] + mutations(
        '--mutation', ['drop-fixed-phy', 'skip-all-unexpected'], []),
    'dcpext26-wire-tests.py': [([], PASS)],
    'pmp-native26-tests.py': [([], PASS)],


    'm3-empty-packet-order-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('early-empty-retire', 'coalesce-past-empty'), out()),
    'm3-packet-completion-tests.py': [(out(), PASS), (out() + ['--mutate'], KILL)],
    'm3-recovery-tests.py': [(out(), PASS), (out() + ['--mutate'], KILL)],
    'm3-sleep-steps-tests.py': [(out(), PASS)]
        + mutations('--mutate', (
            'hold-on-pre-commit-abort',
            'reopen-on-post-commit-abort',
            'restart-on-aborted-wake',
            'skip-hold-raise-ps',
            'lower-domain-on-s2idle-while-held',
        ), out()),
    't8122-apcie-wake-tests.py': [([], PASS)],
    'm3-stamp-admission-tests.py': [(out(), PASS),
                                     (out() + ['--mutation', 'live-reseed'], KILL)],
    'hardware-defaults-tests.py': [([], PASS)],
    'j613-mtp-s2idle-tests.py': [([], PASS)],
    'legacy-wq-prepub-abort-tests.py': [([], PASS)]
        + mutations('--mutation', ('old-job-drop-rollback',
                                   'old-submission-drop-last-submitted',
                                   'omit-submit-seq-advance',
                                   'omit-barrier-invalidation',
                                   'stale-event-info-tail',
                                   'partial-take-in-run',
                                   'omit-rebind-tvb-init',
                                   'late-rebind-latch',
                                   'record-intra-ioctl-barrier'), []),
    # 11eccbedc3ed writes frames without a transport-wide lock.
    'mtp-tx-frame-tests.py': [(out(), PASS),
                              (out() + ['--old-transport', '11eccbedc3ed'], PASS)],
    'pmgr-ppt-tests.py': [([], PASS)],
    'queue-priority-tests.py': [([], PASS)],
    # The old revision reports a DART fault that clears before the second latch read as success.
    'ane-tm-transient-fault-tests.py': [([], PASS),
                                        (['--old-ref', 'b50066848322c6799c1433ee3a358aab2e9faabb'], PASS)],
    'ane-fw-cold-peer-detach-tests.py': [([], PASS),
                                         (['--mutation', 'skip-quiesce'], KILL),
                                         (['--mutation', 'skip-sync-irq'], KILL),
                                         (['--mutation', 'drop-on-dma-busy'], KILL),
                                         (['--mutation', 'cancel-on-ebusy'], KILL),
                                         (['--mutation', 'drop-stale-lock'], KILL)],
    'test-m3-power.py': [([], PASS)],
    'test-m3-uapi.py': [([], PASS)],
    'test-m3-mailbox.py': [([], PASS)],
    'test-j613-dcp-power.py': [([], PASS)],
    'aop-als-channel-tests.py': [([], PASS)],
    'aop-als-calibration-tests.py': [([], PASS)],
    'aop-audio-open-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-power-guard', 'no-dismiss', 'swap-dma-power-order'), out()),
    'aop-bootargs-tests.py': [([], PASS)],
    # 24dc422773c9 registers another child device for each repeated service announcement.
    'aop-service-tests.py': [([], PASS),
                             (['--old-ref', '24dc422773c9beb9e99ee9e1ab713e9d6abb1e7b'], PASS)]
        + mutations('--mutation', ('no-work-release', 'no-slot-release', 'no-register-release'), [], PASS),
    'mtp-pm-tests.py': [(out(), PASS),
                         (out() + ['--old-transport', '4db3a5a22c43'], PASS),
                         (out() + ['--old-mouse', '62d2045d8928'], PASS)],
    'ave-mctf-dt-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS)]
        + mutations('--mutation', ('drop-t6040-sid12', 'drop-t8122-sid15', 'wrong-t8132-sid12'),
                    out('--output') + ['--dtc', '{dtc}']),
    'ave-pm-tests.py': [(out(), PASS),
                         (out() + ['--old-ref', '4db3a5a22c43'], PASS)],
    'ave-probe-pm-tests.py': [(out(), PASS), (out() + ['--negative-control'], PASS)],
    'binding-lifetime-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('no-close', 'no-join'), out()),
    'apple-pwm-pm-tests.py': [([], PASS), (['--negative-control'], PASS)],
    # 70a00e583b032 underflows get_timeleft() on cur > bite and ignores the reconfig reg.
    # a0e5cf151159 stops WD1 at .suspend while a WD1 sleep owns it (#4247).
    'apple-wdt-tests.py': [(out(), PASS),
                           (out() + ['--old-ref', '70a00e583b032'], KILL),
                           (out() + ['--old-ref', 'a0e5cf151159'], KILL)]
        + mutations('--mutation', ('ignore-sleep-handoff', 'wd1-suspend-stops', 'no-bark-in-start',
                                   'no-status-clear', 'reconfig-before-bark', 'register-after-arm',
                                   'hwrunning-after-arm', 'no-wd1-adopt',
                                   'no-t6050-wake-restore'), out()),
    'apple-m4-pmu-tests.py': [([], PASS)]
        + mutations('--mutation', ('m1-layout', 'cycles-anywhere', 'expose-8-9', 'flags-in-event'), []),
    # 255761f1d55f leaves streams on a domain whose paging attach failed part way.
    'apple-dart-attach-undo-tests.py': [([], PASS),
                                        (['--ref', '255761f1d55f8dcf3e2c24d17095439237ad6f72'],
                                         KILL)],
    'apple-dart-dapf-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('missing-guard', 'ignore-replay', 'ignore-orphan',
                                   'ignore-orphan-r0', 'ignore-r0', 'ignore-orphan-ctrl',
                                   'skip-ctrl-length', 'ignore-ctrl', 'wrong-default-ctrl'), out()),
    'apple-dart-dcp-placeholder-tests.py': [([], PASS), (['--keep-placeholders'], KILL)],
    'apple-dart-fw-tests.py': [(out(), PASS)],
    'apple-dart-fw-harness-tests.py': [([], PASS)],
    'apple-dart-dispext-window-tests.py': [([], PASS)]
        + mutations('--mutation', ('single-slice-only', 'allow-second-slice-dva',
                                   'skip-second-slice-unmap', 'claim-before-alloc',
                                   'peer-allow-same-dart'), []),
    'apple-dcp-m4-peer-tests.py': [([], PASS)]
        + mutations('--mutation', ('width-only', 'no-concurrent-oob'), []),
    'apple-dcp-m4-peer-idle-tests.py': [([], PASS)]
        + mutations('--mutation', ('no-arm-hold', 'no-work-hold', 'no-wake', 'no-owner-release',
                                   'no-peer-release', 'no-forget-peer-release',
                                   'no-forget-owner-release'), []),
    'apple-dart-isp-host-tests.py': [([], PASS)],
    'apple-dart-pciec-iova32-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('ignore-offset', 'drop-doorbell-clamp',
                                   'allow-empty-clamped', 'ignore-bad-offset',
                                   'drop-legacy-t8112',
                                   'always-32bit-absent'), out()),
    'apple-dart-range-tests.py': [([], PASS)],
    'asahi-residency-accounting-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('ignore-before-floor', 'drop-overhead-subtract',
                                   'allow-underflow'), out()),
    # 551b937502b5 gives up on a stalled J700 display invalidate after 2 ms; the
    # every-dart mutation waits it out on every locked DART, not just the display's.
    'apple-dart-tlb-stall-tests.py': [(['--dtc', '{dtc}'], PASS),
                                      (['--ref', '551b937502b54b0d1eb250bba6d9442b3672a0fb'],
                                       KILL),
                                      (['--dtc', '{dtc}', '--mutation', 'every-dart'],
                                       KILL)],
    'apple-router-sleep-tests.py': [(out('--output'), PASS)],
    # The old revision returns the buffers of a failed job before stopping the engine.
    'apple-scaler-recovery-tests.py': [([], PASS),
                                       (['--ref', '40e5e29cc915a421fb2676f895ff7dcc3f47a224'], KILL)],
    'asahi-driver-map-charge-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('admit-driver-map', 'map-node-admits', 'commit-prepared-bind',
                                   'commit-bind', 'uncharged-driver-map'), out()),
    'asahi-stats-raw-tests.py': [([], PASS)],
    'user-subpage-rmap-gfp-tests.py': [([], PASS)]
        + mutations('--mutation', ('force-nowait', 'prepare-nowait',
                                   'add-blocking', 'move-blocking'), []),
    'agx-stats-busy-tests.py': [([], PASS), (['--negative-control'], PASS)],
    'atc-cio-sleep-tests.py': [(out('--output'), PASS)],
    'pcie-apple-msi-slice-tests.py': [([], PASS)],
    'atc-usb3-tests.py': [(out(), PASS), (out() + ['--mutations'], PASS)],
    'avd-av1-tail-tests.py': [(out(), PASS)]
        + [(out() + ['--case', c], PASS) for c in ('copy', 'seed', 'aligned')]
        + mutations('--mutation', ('round-up', 'cpu-unaligned', 'seg-cpu-unaligned',
                                   'seg-any-size', 'ref-index-upper', 'frame-width-unchecked',
                                   'tile-info-unchecked', 'tile-end-unchecked'), out()),
    'avd-codec-tail-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    # The old revision hardcodes unexplained 38/42/64-bit DMA masks and lacks
    # instruction-stream addressability overflow checks.
    'avd-dma-mask-tests.py': [([], PASS),
                              (['--ref', '8f4ed4792bdafb29cf38ad88df9b7d5f414587af'], KILL)],
    # The old revision has a fixed 12 MiB FIFO that 7680x4320 AV1 overruns.
    'avd-fifo-size-tests.py': [([], PASS),
                               (['--ref', 'a2cc412a8c69b0ace1ef9c56609f987bba95960b'], KILL)],
    # The old revision wraps the PP kick count of 256 and more tiles.
    'avd-pp-count-tests.py': [([], PASS),
                              (['--ref', '255761f1d55f8dcf3e2c24d17095439237ad6f72'], KILL)],
    'bcm4377-completion-tests.py': [([], PASS)],
    # The old revision is the one before the J493 hardware-table ID match.
    'bcm4377-id-tests.py': [(out() + ['--old-ref', '87ddae1397f6f70817cb57df76477a86bdf96424'], PASS)],
    # These mutations are caught inside the test, which then exits 0.
    'bcm4377-resume-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('epoch', 'close', 'producer-fence', 'active-fence', 'board',
                                   'rom-reset', 'rom-recheck', 'rom-rebind', 'rom-irq-guard',
                                   'flush-frozen-firmware', 'fail-sleep-on-recovery-error',
                                   'unlocked-recovery-reset', 'resume-mmio-guard',
                                   'rom-present-guard', 's2idle-window-reset',
                                   'high-window-rom-boot', 'high-window-live-keep',
                                   'high-window-rom-irq-guard'), out(), PASS),
    'bcm4377-sleep-config-tests.py': [([], PASS)],
    'bcm4377-suspend-notifier-tests.py': [([], PASS)]
        + mutations('--mutation', ('drop-quirk',), []),
    'brcmf-assoc-tests.py': [(out('--output'), PASS)]
        + mutations('--mutation', ('short-ie', 'header-length', 'skb-capacity', 'cmplt-header'), out('--output')),
    'brcmf-bss-tests.py': [(out(), PASS)],
    'brcmf-cipher-tests.py': [(out(), PASS)]
        + [(out() + ['--ref', '33bec4016c466985bfbb5ff4c2089fcab8242dcf'], KILL)],
    # The old revision reports a failed join against the last associated BSS.
    'brcmf-join-bssid-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('stale-target', 'zero-named', 'no-call', 'lost-bss-success'), out()),
    'brcmf-join-scan-tests.py': [(out(), PASS)]
        + [(out() + ['--ref', '33bec4016c466985bfbb5ff4c2089fcab8242dcf'], KILL)],
    'brcmf-msgbuf-pktid-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('publish-at-claim', 'reserved-is-ready', 'plain-read',
                                   'publish-before-skb', 'release-reserved',
                                   'publish-before-reserve', 'no-claim'), out()),
    'brcmf-pcie-dma-tests.py': [(out('--output'), PASS)]
        + mutations('--mutation', ('narrow-stream', 'ignore-aperture', 'revision-wide'), out('--output')),
    'brcmf-pcie-reset-irq-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('remove-irq-after-reset', 'reset-irq-after-reset', 'remove-reset-after-detach'), out()),
    'brcmf-ps-nap-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('down-disarms', 'work-unlocked-gate', 'resume-no-write',
                                   'stop-after-teardown'), out()),
    'brcmf-recovery-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('stall-limit', 'trap-flag', 'console', 'line-start', 'once',
                                   'rate-limit', 'stall-reset', 'ring-full', 'trap-bound'), out()),
    'brcmf-roam-tests.py': [(out(), PASS)],
    'brcmf-shared-tcm-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('shared', 'htod-mb', 'dtoh-mb', 'ring-info', 'ring-mem', 'ring-idx',
                                   'flowring-idx', 'dma-counts', 'rptr-depth', 'wptr-depth', 'unconfigured-depth',
                                   'console-desc', 'console-none',
                                   'console-buf', 'console-widx', 'console-reinit'), out()),
    'brcmf-sae-vendor-tests.py': [(out(), PASS)]
        + [(out() + ['--ref', '9260e1f021e075713931f3c23c0a5fa1da936b0b'], KILL)],
    'brcmf-join-cancel-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('no-recheck', 'skip-retry-disassoc', 'retry-wedge', 'no-barrier-arm',
                                   'admit-unfenced', 'no-reset'), out()),
    'brcmf-disconnect-flowring-tests.py': [(out(), PASS)] + mutations(
        '--mutation', (
            'drop-disconnect-carrier', 'drop-link-down-carrier',
            'drop-worker-carrier-guard'), out()),
    'brcmf-suspend-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('country-gate', 'queue-reasons', 'worker-gate',
                                   'resume-order', 'tx-drain', 'lpas-resume',
                                   'wowl-s2idle-only', 'restore-pm', 'resume-join',
                                   'down-error-fence', 'd0-quiesce', 'd0-restore-irq',
                                   'd0-kick', 's2idle-l1-prepare', 's2idle-l1-complete',
                                   'd3-absent-bar0', 'd3-isr-guard', 'd3-euclean-clear',
                                   's2idle-d0-absent-bar0', 's2idle-d0-cold-reprobe',
                                   's2idle-d0-allones-reprobe'), out()),
    'brcmf-wowl-filter-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('base-order', 'mask-last', 'totsize', 'no-track'), out()),
    'brcmfmac-scan-timeout-tests.py': [(out('--output'), PASS)],
    'brcmfmac-sleep-lifetime-tests.py': [([], PASS)],
    'cio-native-tests.py': [(out('--output'), PASS)],
    'centauri-wifi-pm-tests.py': [(out(), PASS), (out() + ['--negative-controls'], PASS)],
    'centauri-wifi-avoid-tests.py': [([], PASS), (['--negative-control'], KILL)],
    'centauri-scan-tests.py': [(out(), PASS), (out() + ['--negative-controls'], PASS)],
    'centauri-bt-arena-tests.py': [(out(), PASS), (out() + ['--negative-controls'], PASS)],
    'centauri-bt-sco-tests.py': [(out(), PASS), (out() + ['--negative-controls'], PASS)],
    'centauri-recovery-tests.py': [(out(), PASS), (out() + ['--negative-controls'], PASS)],
    'centauri-physical-recovery-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('bound-guard-reverted', 'owner-guard-reverted',
                                   'missing-control-firmware', 'missing-control-descriptor',
                                   'missing-owner-ipc', 'missing-owner-firmware',
                                   'missing-owner-descriptor', 'missing-owner-arena',
                                   'host-reset-reused', 'host-reset-not-recorded',
                                   'sleep-keeps-reset-used', 'unordered-pm-notifier'), out()),
    # A DP audio PCM open reads a replaced service's successor; a gone service opens unplugged.
    'dcpaud-open-fallback-tests.py': [([], PASS)] + mutations('--mutation', ('no-retry', 'wait-any', 'gone-fails', 'keep-cookie', 'mask-all', 'drop-put-dma', 'void-lib-free', 'void-alloc-lib-free', 'managed-in-init-dma', 'void-free-runtime-dmab', 'stale-managed-on-unplug', 'no-rearm-managed-on-plug'), []),
    # a7638d51880c, the parent of the fix, ran pm_runtime_force_suspend in the late
    # slot, so the dp-audio domain dropped under a running DCP.
    'dcpaud-sleep-hold-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('bound-only', 'stopped-holds', 'invert-runs', 'no-lock',
                                     'leak-device', 'leak-node', 'ignore-dcp'), out())
        + [(out() + ['--ref', 'a7638d51880ce077cfb3edfa7ff638de2be74c85'], KILL)],
    'sio-engine-reset-tests.py': [([], PASS)],
    'sio-rpm-issue-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('publish-while-suspended', 'skip-rpm-get',
                                     'drop-tx-pm-early', 'skip-issue-flush',
                                     'skip-remove-cancel', 'strand-on-resume-fail',
                                     'late-issue-rearms-tasklet',
                                     'clear-errors-on-start',
                                     'skip-remove-mailbox-off',
                                     'skip-remove-shutdown',
                                     'admit-after-suspend-double-fail'), out())
        + [(out() + ['--ref', 'a8d2f37caf8953f54470eb4d54bfb21e903846d3'], KILL)],
    # A DCP whose firmware runs through the sleep holds its DP PHYs' domains.
    'dcp-sleep-phy-hold-tests.py': [([], PASS)]
        + mutations('--mutation', ('no-route', 'no-own-phy', 'class-device', 'no-err-check'), []),
    # An HDMI display kept through a sleep but unplugged during it is released on resume.
    'dcp-hdmi-standby-hold-tests.py': [([], PASS)]
        + mutations('--mutation', ('mod-delayed-work', 'no-replug-cancel', 'error-is-high'), []),
    'dcp-hdmi-sleep-unplug-tests.py': [([], PASS)]
        + mutations('--mutation', ('keep-native', 'gpio-error', 'ignore-borrowed',
                                     'suspend-ignore-borrowed', 'no-fabric',
                                     'no-native-unplug-fabric', 'native-unplug-gpio-error',
                                     'no-fabric-lock', 'no-suspend-fabric-lock',
                                     'no-resume-check', 'no-suspend-check',
                                     'no-stale-dptx-release'), []),
    # Non-retained firmware-27 s2r_ext link withdrawal before deep sleep.
    'dcp-s2r-ext-disconnect-tests.py': [([], PASS)]
        + mutations('--mutation', ('always-external', 'short-timeout', 'abort-on-hpd-err',
                                     'no-restore-crtc-off', 'no-hpd-rearm', 'skip-retained',
                                     'skip-split'), []),
    # Primary DCPs with external outputs route to dcp_s2r_ext_capable().
    'dcp-s2r-primary-ext-tests.py': [([], PASS)]
        + mutations('--mutation', ('keep-internal', 'drop-ext-route', 'ignore-ext-output',
                                     'ignore-hdmia', 'ignore-secure-port',
                                     'early-pm-register'), []),
    # fw27 external idle-off waits for the DP audio ADMAC and DART to suspend.
    'dcp-ext-idle-audio-dma-tests.py': [([], PASS)] + mutations(
        '--mutation', ['skip-dart', 'skip-admac', 'skip-bound', 'leak-ep'], []),
    # External s2r_ext quiesce before A500/idle and live-firmware preservation on idle refusal.
    'dcp-s2r-ext-idle-tests.py': [([], PASS)]
        + mutations('--mutation', ('skip-quiesce', 'skip-post-a500-idle', 'skip-retry',
                                     'mark-live-crashed', 'skip-idle-undo',
                                     'skip-fixed-hdmi-reconnect'), []),
    # A fixed (non-Type-C) output takes its DP AV service again after a sleep.
    'dpavserv-admission-tests.py': [([], PASS)]
        + mutations('--mutation', ('old-cable-wait', 'ignore-generation', 'ignore-cable',
                                     'ignore-quiescing'), []),
    # Compact AFK services start before publication and discard on start failure.
    'afk-compact-start-tests.py': [([], PASS)]
        + mutations('--mutation', ('no-discard-on-start-fail', 'publish-before-start',
                                   'skip-start', 'ignore-ops-defer',
                                   'dpavctrl-no-defer-prepare', 'no-enabled-check-in-start',
                                   'reuse-pinned-slot', 'discard-clears-pinned-ops',
                                   'discard-keeps-defer-flag', 'dptxport-no-defer-unit0'), []),
    # DP tunnel prepare runs pre-commit in route activation and unwinds on failure.
    'dcp-tunnel-prepare-tests.py': [([], PASS)]
        + mutations('--mutation', ('ignore-preselect-fail',
                                   'fail-on-preselect-enoent',
                                   'ignore-open-fail',
                                   'no-preselect-unwind', 'no-source-unwind',
                                   'use-stale-dcp-phy', 'skip-mux0-prepare',
                                   'restore-unselected-fixed',
                                   'split-teardown-stale-phy',
                                   'split-teardown-ungated',
                                   'split-teardown-ignore-clock-ok',
                                   'split-teardown-ignore-clock-held',
                                   'split-clock-held-clear-on-err',
                                   'split-clock-held-clear-on-rate-fail',
                                   'split-clock-held-no-clear-on-zero',
                                   'split-join-no-init-clock-held',
                                   'split-teardown-no-clear-clock-held'), []),
    'dcp-bw-scratch-window-tests.py': [([], PASS)] + mutations('--mutation', ('old-check', 'start-only'), []),
    'clpc-gpu-demand-tests.py': [([], PASS)],
    'clpc-gpu-get-tests.py': [(out(), PASS)],
    'clpc-ane-cpu-opp-tests.py': [([], PASS)] + mutations('--mutation', ('any-cpu', 'hz', 'leak', 'u32', 'no-parent'), []),
    'clpc-high-power-cleanup-tests.py': [(out(), PASS),
        (out() + ['--old-ref', '677be395b9d2e15d98696107ebf88191f08efbf9'], PASS)],
    # The old policy always disabled compute preemption.
    'compute-preempt-tests.py': [(out(), PASS),
                                 (out() + ['--old-ref', '6dbfbcb21eb09d07ae59037a1ceca8cc3500841f'], PASS)],
    'dart-cio-owner-tests.py': [(out('--output'), PASS)],
    'dart-cio-power-tests.py': [(out('--output'), PASS)],
    'dart-sleep-power-tests.py': [([], PASS)],
    'dart-sleep-snapshot-tests.py': [([], PASS)],
    'dart-sleep-writer-tests.py': [([], PASS)],
    'backlight-coldboot-tests.py': [(out('--output'), PASS), (out('--output') + ['--negative-controls'], PASS)],
    'dcp14-backlight-tests.py': [([], PASS)],
    'dcp14-panel-tests.py': [([], PASS)],
    'devcoredump-init-tests.py': [([], PASS)],
    'display26-tests.py': [([], PASS)],
    # The old revision publishes the fd before copy_to_user() succeeds.
    'dma-heap-fd-tests.py': [(out() + ['--old-ref', 'cb732d027aa18e1fcf9d2797f47d20b179ebc59c'], PASS)],
    'g14-v27-2-fw-window-gc-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('boot-only-mirror', 'skip-l3-clean', 'skip-l3-barrier',
                                   'skip-shared-l2-clean', 'skip-tlbi', 'skip-intact-check',
                                   'skip-existing-shared-check',
                                   'partial-publish-before-validate', 'info-in-private-leak',
                                   'premature-free-in-flight'), out()),
    'g14-v27-2-try-bind-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('blocking-bind', 'no-peer-try-bind', 'fail-when-running',
                                   'no-retry-arm', 'no-bind-timeout', 'poison-vm-on-timeout',
                                   'prepare-before-bind', 'keep-waiting-bind-on-withdraw',
                                   'keep-waiting-bind-across-sleep'), out()),
    'g14-v27-2-pump-ebusy-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('dead-render-ebusy', 'poison-vm-on-fail-pub',
                                   'poison-vm-on-deferred-fail-pub', 'no-ebusy-retry-arm',
                                   'no-ebusy-timeout', 'keep-ebusy-wait-on-withdraw',
                                   'keep-ebusy-wait-on-sleep', 'no-precheck-render-ring',
                                   'early-empty-retire'), out()),
    'g15-boot-filled-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'g15-display-order-tests.py': [([], PASS)],
    'g15-input-error-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS),
                                 (out('--output') + ['--ref', 'ede99b3c1990b4a4a8c045fdf627a2bd0f14446a'], PASS)],
    'g15-j514c-firmware-tests.py': [([], PASS)],
    'g15-maintained-handoff-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'g15-pb-growth-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'g15-probe-init-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'g15-queue-credit-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'g15-retention-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'g15-stats-drain-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'g15-t6034-profile-tests.py': [([], PASS)],
    'g15-zero-words-tests.py': [([], PASS), (['--mutations'], PASS)],
    'g16-late-pb-spare-tests.py': [([], PASS), (['--mutations'], PASS)],
    'g16-sparse-tiles-tests.py': [(out(), PASS)] + mutations(
        '--mutation', ('drop-g16-sparse-tiles', 'drop-tracked-route', 'allow-non-single-page'), out()),
    'g16-submit-refusal-tests.py': [([], PASS)] +
        mutations('--mutation', ('drop-feature', 'always-refuse', 'no-eio-rewrite'), []),
    'g16-t6030-mesh-workgroups-tests.py': [([], PASS)] +
        mutations('--mutation', ('zero-t6030', 'drop-forward'), []),
    'g16-t8122-mesh-workgroups-tests.py': [([], PASS)] +
        mutations('--mutation', ('zero-t8122', 'drop-forward'), []),
    'g16-t8132-mesh-workgroups-tests.py': [([], PASS)] +
        mutations('--mutation', ('zero-t8132', 'drop-forward'), []),
    'g17-t8140-mesh-workgroups-tests.py': [([], PASS)] +
        mutations('--mutation', ('zero-t8140', 'drop-forward'), []),
    'g17-sparse-tiles-tests.py': [(out(), PASS)] + mutations(
        '--mutation', ('drop-g17-sparse-tiles', 'drop-g17-route', 'allow-non-single-page'), out()),
    'g16-vm-share-tests.py': [([], PASS), (['--mutations'], PASS)],
    'g18-client-handoff-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'g18-job-error-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'g18-post-pub-alloc-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'm5-client-handoff-tests.py': [([], PASS), (['--mutations'], PASS)],
    'g17-telemetry-integration-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('fields', 'range', 'timestamp', 'age', 'delivery',
                                   'quarantine', 'epoch', 'cutoff', 'whole-batch', 'legacy-format', 'read-drain'), out()),
    'g17-admission-deadline-tests.py': [([], PASS)],
    'g17-admission-order-tests.py': [([], PASS)]
        + mutations('--mutation', ('no-held-free', 'no-held-sibling', 'no-held-refusal', 'no-held-pick',
                                   'no-held-spare', 'no-held-other', 'no-held-cancel', 'no-held-killed',
                                   'no-held-used', 'no-held-wake', 'no-queue-wake-held',
                                   'no-queue-wake-drain', 'queue-wake-on-refusal',
                                   'wake-on-every-clear', 'no-held-stop',
                                   'held-blocks-owner', 'released-owner-retakes', 'hold-ignores-release', 'hold-ignores-work',
                                   'close-unheld', 'hold-after-release', 'put-back-own-work',
                                   'sync-skips-lent', 'lent-close-unheld', 'parked-stays-held',
                                   'sync-clobbers', 'sync-no-wake', 'close-twice', 'latch-before-close',
                                   'spare-detach-reassigns'), []),
    'g17-queue-id-wakeup-tests.py': [([], PASS)]
        + mutations('--mutation', ('no-qos-wake', 'no-render-id-wake', 'no-qos-cancel',
                                   'no-render-id-cancel', 'no-qos-precheck',
                                   'no-render-id-precheck', 'qos-after-slot',
                                   'no-qos-wire', 'no-render-id-wire'), []),
    'g17-capacity-backoff-tests.py': [([], PASS)],
    'g17-capacity-fault-tests.py': [([], PASS)],
    'g17-chunk-work-guard-tests.py': [([], PASS)]
        + mutations('--mutation', ('no-guard', 'no-finish-enqueue'), []),
    'g17-compute-constructor-tests.py': [([], PASS)],
    'g17-m5-compute-poll-tests.py': [([], PASS)]
        + mutations('--mutation', ('poll-on-observed', 'poll-on-consumed'), []),
    'g17-render-rescan-storm-tests.py': [([], PASS)]
        + mutations('--mutation', ('never-clear-inflight', 'clear-before-grace',
                                      'clear-while-stamp-waiting', 'clear-during-recovery'), []),
    'g17-work-turn-domain-tests.py': [([], PASS)]
        + mutations('--mutation', ('fixed-batch-limit', 'order-uses-returns', 'compute-work-queues-events'), []),
    'g17-host-wait-preacquire-tests.py': [([], PASS)]
        + mutations('--mutation', ('drop-headroom', 'preacquire-external-waits', 'observe-before-ready'), []),
    'g17-compute-owed-stamp-tests.py': [([], PASS)]
        + mutations('--mutation', ('own-finished', 'no-retire-glue', 'retire-unchecked', 'no-expiry',
                                   'no-step-past', 'pop-owed', 'head-includes-owed', 'held-stamped-pops',
                                   'crossed-behind-owed', 'owed-classified', 'rebind-check-entry',
                                   'timeout-fails-retired', 'no-owed-poll', 'count-recordless',
                                   'count-owed-twice', 'forfeit-spared', 'forfeit-unclassified',
                                   'failed-unnoted', 'succeeded-noted', 'signalled-kept',
                                   'owner-keeps-failures'), []),
    'g17-compute-deadline-tests.py': [([], PASS)],
    'g17-compute-growth-deadline-tests.py': [([], PASS)],
    'g17-render-template-tests.py': [([], PASS)]
        + mutations('--mutation', ('skip_ta_vdm_patch',
                                   'skip_frag_eot_patch', 'skip_key_width_check'), []),
    'g17-m5-render-template-tests.py': [([], PASS)]
        + mutations('--mutation', ('skip_ta_vdm_patch',
                                   'skip_frag_eot_patch', 'skip_common26_shift',
                                   'skip_key_ppp_control_check', 'skip_work_slot_reset'), []),
    'g17-compute-retired-tests.py': [([], PASS)]
        + mutations('--mutation', ('queue-under-lock', 'binding-under-lock', 'drain-under-lock',
                                   'drain-local-on-eagain', 'finish-stops-at-error',
                                   'early-return-skips-finish', 'overwrite-full'), []),
    'g17-kill-vacate-tests.py': [([], PASS)]
        + mutations('--mutation', ('bound-only', 'no-gate', 'any-cookie', 'bound-ack-only', 'reuse-ungated'), []),
    'g17-failed-owner-kill-tests.py': [([], PASS)]
        + mutations('--mutation', ('guilty-only', 'close-guilty-only'), []),
    'g17-kill-pending-tests.py': [([], PASS)] + mutations('--mutation', ('page-word',), []),
    'g17-kill-route-tests.py': [([], PASS)]
        + mutations('--mutation', ('no-executed-route', 'no-executed-input', 'kill-twice', 'executed-on-m5',
                                   'unsafe-wait', 'guilty-waits-delay', 'no-guilty-input', 'owed-blocks-kill',
                                   'open-owed-skipped', 'post-latch-swallowed', 'close-pairs-only', 'reserve-fails-pass'), []),
    'g17-mcache-table-tests.py': [([], PASS)]
        + mutations('--mutation', ('render-table', 'fragment-writer', 'compute-dropped', 'compute-on-m5',
                                   'class', 'line-end', 'inline-bound', 'kick-bit'), []),
    'g17-m5-direct-compute-tests.py': [([], PASS)]
        + mutations('--mutation', ('no-pre-recovery-drain', 'direct-debits-published',
                                   'scope-allows-reserve'), []),
    'g17-direct-compute-render-prefix-tests.py': [([], PASS)]
        + mutations('--mutation', ('bail-on-render-seen', 'skip-render-prefix',
                                   'ignore-replay-parked', 'drop-active-dec',
                                   'drop-count-on-park'), []),
    'g17-timestamp-wait-pruning-tests.py': [([], PASS)]
        + mutations('--mutation', ('locked-fence-status', 'unpruned-same-chain',
                                   'unpruned-cross-chain', 'double-probe',
                                   'skip-settled-failure'), []),
    'g17-publication-lazy-tests.py': [([], PASS)]
        + mutations('--mutation', ('eager-activate', 'cycle-target-some',
                                   'skip-error-phase', 'defer-error-revoke',
                                   'skip-fast-check', 'retry-failed-pred',
                                   'keep-attached-successors', 'no-subscribe',
                                   'bounded-subscribe'), []),
    'g17-m5-multiqueue-contention-tests.py': [([], PASS)]
        + mutations('--mutation', ('unlocked-claim-outer', 'raw-compute-scope',
                                   'raw-render-scope', 'unlocked-scope-drop',
                                   'drop-direct-claim-on-fallback', 'pin-single-die'), []),
    'g17-m5-direct-gates-tests.py': [([], PASS)]
        + mutations('--mutation', ('blanket-render-seen', 'ignore-render-prefix',
                                   'outer-before-dependencies', 'outer-before-hazards',
                                   'holds-under-render-lock', 'hazards-unlocked'), []),
    'g17-m5-idle-housekeeping-tests.py': [([], PASS)]
        + mutations('--mutation', ('idle-forces-housekeeping', 'no-deferred-timer',
                                   'hardcode-in-flight-true', 'skip-cadence-expiry'), []),
    'g17-report-drain-tests.py': [([], PASS)]
        + mutations('--mutation', ('per-record-store', 'always-read-full-trace',
                                   'drop-partial-error-flush', 'keep-stale-render-masks'), []),
    'g17-m5-event-placement-tests.py': [([], PASS)]
        + mutations('--mutation', ('percpu-always', 'unbound-always', 'aim-local',
                                   'record-never', 'not-reclaim', 'split-flag'), []),
    'g17-m5-render-fast-done-tests.py': [([], PASS)]
        + mutations('--mutation', ('hold-m5-outer-across-doorbell',
                                   'hold-render-lock-across-doorbell',
                                   'skip-pending-error-fallback',
                                   'single-slot-bailout',
                                   'skip-epoch-check',
                                   'unconditional-changed-notify',
                                   'skip-generation-bump'), []),
    'g17-m5-gating-hold-tests.py': [([], PASS)]
        + mutations('--mutation', ('configure-uses-persistent-hold',
                                   'transient-sets-held-flag',
                                   'skip-sleep-entry-release',
                                   'skip-sleep-drain-release',
                                   'skip-wake-cache-clear',
                                   'skip-idle-release'), []),
    'g17-host-only-render-kick-tests.py': [([], PASS)]
        + mutations('--mutation', ('skip-pre-stamp-check',
                                   'skip-post-stamp-check',
                                   'skip-post-powered-check',
                                   'missing-fence-before-mmio',
                                   'doorbell-in-host-only-finish',
                                   'skip-outer-published-flag',
                                   'skip-history-in-finish',
                                   'hold-locks-in-finish'), []),
    'g17-m5-cross-qid-direct-tests.py': [([], PASS)]
        + mutations('--mutation', ('always-walk-fence', 'no-chain-dedup',
                                   'coalesce-failed-leaf',
                                   'hint-blind-spot',
                                   'skip-epoch-check',
                                   'skip-recovery-recheck',
                                   'lock-per-leaf',
                                   'hold-m5-outer-compute-host',
                                   'same-qid-emits-barrier',
                                   'lock-has-published-epoch',
                                   'lock-same-vm',
                                   'drop-coalesced-error',
                                   'skip-coalesced-error-check'), []),
    'g17-m5-render-source-tests.py': [([], PASS)]
        + mutations('--mutation', ('render-source-ungated', 'outputs-source', 'skip-vm-check',
                                   'skip-epoch-check', 'skip-quarantine-check',
                                   'skip-cancel-check', 'hold-before-checks',
                                   'detach-ignores-readers', 'park-ignores-readers',
                                   'snapshot-any-source', 'snapshot-no-revalidate',
                                   'publish-without-cancel-recheck', 'commit-alloc-after-take',
                                   'unchecked-skips-render', 'sources-published-skips-render',
                                   'consumer-unmarked', 'replay-ignores-consumer',
                                   'multi-ignores-later-outputs', 'multi-allows-empty',
                                   'prefix-ignores-host-waits', 'prefix-ignores-failure',
                                   'pair-picks-first-member', 'compute-picks-first-member',
                                   'multi-retire-on-first', 'multi-publishes-snapshot',
                                   'ready-before-enqueued', 'multi-skips-member-count-check',
                                   'partial-drops-foreign-leaf', 'partial-drops-other-vm-leaf',
                                   'partial-skips-retained-waits', 'submit-no-mark-enqueued',
                                   'render-sources-ignore-exec-share',
                                   'input-sources-skip-exec-share',
                                   'direct-render-ignores-exec-share',
                                   'publish-render-ignores-exec-share',
                                   'compat-ignores-share', 'skip-render-exec-share',
                                   'snapshot-ignores-exec-share',
                                   'render-snapshot-before-announce',
                                   'publish-inputs-zero-seq', 'frontier-overwrites-newer-prefix',
                                   'compute-counts-stamps-owed', 'compute-dep-includes-stamps-owed',
                                   'render-counts-stamps-owed', 'render-dep-includes-stamps-owed'), []),
    'g17-m5-producer-chain-tests.py': [([], PASS),
                                       (['--mutation', 'probe-with-submission-locked'], KILL)]
        + mutations('--mutation', ('links-skip-pending', 'links-drop-timestamp-waits',
                                   'links-ignore-pubs-attached', 'chain-duplicates-links',
                                   'retired-skips-pending', 'query-waits-render', 'query-waits-never',
                                   'attach-drops-timestamp-waits', 'clear-keeps-timestamp-waits',
                                   'enqueue-drops-links', 'enqueue-no-host-predecessors',
                                   'enqueue-skips-chained-inherit', 'enqueue-skips-chained-host-waits',
                                   'enqueue-attach-no-waits', 'backend-compute-refuses-pending',
                                   'backend-render-refuses-pending', 'backend-compute-skips-retired',
                                   'backend-render-skips-retired', 'guard-compute-rejects-chained',
                                   'guard-direct-compute-rejects-chained',
                                   'guard-direct-render-rejects-chained',
                                   'guard-render-rejects-chained'), []),
    'g17-m5-producer-pending-tests.py': [([], PASS)]
        + mutations('--mutation', ('submit-freezes-pending-refusal',
                                   'submit-drops-initial-pending',
                                   'enqueue-skips-attach-pub',
                                   'fence-skips-pubs-attached',
                                   'fence-clears-while-any-pending',
                                   'fence-mark-enqueued-no-pubs-attached',
                                   'pub-clears-pending-on-error',
                                   'backend-compute-skips-pending',
                                   'backend-compute-drops-retained',
                                   'backend-render-skips-pending',
                                   'backend-render-drops-retained',
                                   'resolve-compute-skips-pending',
                                   'resolve-direct-compute-skips-pending',
                                   'resolve-direct-render-skips-pending',
                                   'resolve-render-skips-pending'), []),
    'g17-m5-render-consumer-tests.py': [([], PASS)]
        + mutations('--mutation', ('render-consumers-ignore-exec-share',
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
                                   'shares-exec-allows-zero'), []),
    'g17-m5-sibling-compute-tests.py': [([], PASS)]
        + mutations('--mutation', ('fixed-object-ids', 'primary-before-sibling',
                                   'exit-ack-stops-first', 'direct-allows-multi-barrier',
                                   'direct-blocks-sibling', 'direct-locks-sibling-when-idle',
                                   'direct-skips-multi', 'same-qid-pipelined'), []),
    'g17-m5-sibling-gate-tests.py': [([], PASS)]
        + mutations('--mutation', ('sources-fan-out', 'select-sources-anywhere', 'tiny-fans-out',
                                   'no-sustain-run', 'short-keeps-run', 'direct-ignores-gate',
                                   'direct-can-add-ungated', 'wants-ignores-sustained',
                                   'select-ignores-sustained', 'cell-drops-sustained',
                                   'fans-out-locks-first', 'keep-run-across-owners', 'overlap-at-one',
                                   'direct-ignores-in-flight', 'select-ignores-in-flight',
                                   'wants-ignores-in-flight', 'detour-at-one'), []),
    'g17-m5-sibling-rearm-tests.py': [([], PASS)]
        + mutations('--mutation', ('old-headroom', 'no-vacant-sibling', 'no-foreign-sibling',
                                   'steal-shareable', 'steal-unowned', 'ignore-rearm-reservation',
                                   'ignore-releasing', 'parallel-give-back', 'foreign-before-fresh',
                                   'rearm-binds-primary', 'try-add-ignores-waiters', 'try-add-skips-rearm',
                                   'rearm-any-index', 'primary-own-give-back'), []),
    'g17-primary-sibling-livelock-tests.py': [([], PASS)]
        + mutations('--mutation', ('rebind-falls-back-to-sibling', 'steal-primary-with-sibling',
                                   'readiness-falls-back-to-sibling', 'readiness-counts-protected-primary',
                                   'grow-falls-back-to-sibling'), []),
    'g17-channel-wait-vacate-tests.py': [([], PASS)]
        + mutations('--mutation', ('evict-warm-on-occupancy-wait', 'skip-forced-on-occupancy-wait',
                                   'rebind-wait-reclaims-backing', 'skip-undersized-same-vm-released',
                                   'strand-stolen-undersized-same-vm', 'undersized-before-foreign'), []),
    'g17-compute-multi-channel-feature-tests.py': [([], PASS)]
        + mutations('--mutation', ('always-multi', 'never-multi', 'not-reported', 'per-board-gate',
                                   'colliding-bit', 'unsynced-binding', 'forms-gate',
                                   'max-channels', 'multi-channel-max'), []),
    'g17-m5-effort-tests.py': [([], PASS)]
        + mutations('--mutation', ('m5-ignores-bound', 'idle-counts-submitted'), []),
    'g17-feed-tests.py': [([], PASS)]
        + mutations('--mutation', ('global-last-end', 'decay-subsumed', 'drop-turnaround',
                                   'no-hold-hysteresis', 'drop-busy-cap', 'unconditional-ctx-prev',
                                   'fixed-tick-cap'), []),
    'g17-command-inputs-tests.py': [([], PASS)]
        + mutations('--mutation', ('scan-without-sources', 'wait-on-covered', 'always-share'), []),
    'g17-inline-cross-engine-tests.py': [([], PASS)]
        + mutations('--mutation', ('always-wait-scheduled', 'skip-unpublished-scheduled',
                                   'block-firmware-early', 'skip-compute-producer-check',
                                   'skip-render-producer-check', 'copy-try-early-bool',
                                   'host-deps-skip-shared'), []),
    'g17-direct-stage-prefixes-tests.py': [([], PASS)]
        + mutations('--mutation', ('reject-staged', 'skip-render-tiling',
                                   'skip-tiling-prefix', 'skip-compute-resolve',
                                   'skip-eagain-fallback', 'skip-other-pair-guard',
                                   'skip-borrowed-sibling', 'skip-tiling-sibling'), []),
    'g17-m5-governor-stop-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-stop-gate', 'drop-ineligible-restore',
                                   'drop-publish-retry'), out()),
    'g17-highpri-sched-wq-tests.py': [([], PASS)]
        + mutations('--mutation', ('drop-highpri', 'drop-reclaim', 'drop-highpri-flag'), []),
    'g17-m5-loader-opps-tests.py': [([], PASS)]
        + mutations('--mutation', ('no-state-check', 'no-slack', 'no-whole-mv', 'no-floor',
                                   'no-floor-check', 'aux-optional', 'placeholder-taken'), []),
    'g17-firmware-selection-tests.py': [([], PASS)],
    'g17-freelist-lease-direct-tests.py': [([], PASS)]
        + mutations('--mutation', ('reject-preparing-complete', 'snapshot-rollback',
                                   'drop-pending-flush', 'drop-doorbell-loss'), []),
    'g17-growth-gate-tests.py': [([], PASS)],
    'g17-growth-tests.py': [([], PASS)],
    'g17-object-fence-tests.py': [([], PASS)]
        + mutations('--mutation', ('overrun-full-family', 'unmap-uncached', 'reap-early', 'stop-keeps-deferred',
                                   'unseen-strict', 'retain-not-sticky', 'node-unmarked', 'no-release',
                                   'm5-cached-nodes', 'm5-cached-descriptors', 'm5-cached-queue-records',
                                   'uncached-g17p-queue-records', 'rebound-work-slot', 'retarget-same-vm',
                                   'unbound-channel', 'uncached-g17p-nodes', 'defer-unexposed',
                                   'unexposed-head', 'queue-records-no-flush', 'queue-records-early-flush',
                                   'queue-records-until-stop', 'channel-unconsumed-release',
                                   'client-uncached', 'client-skips-reuse', 'client-charged-pages'), []),
    'g17-output-fence-tests.py': [([], PASS)]
        + mutations('--mutation', ('unlocked-member-done', 'set-error-when-signalled',
                                   'check-outside-lock'), []),
    'g17-owner-release-order-tests.py': [([], PASS)],
    'g17-pool-release-tests.py': [([], PASS)],
    'g17-submit-outputs-tests.py': [([], PASS)] + mutations('--mutation', ['merge-across-binary'], []),
    # no-drain-release is the old rule: only a lease ends a slot's quarantine.
    'g17-quarantine-drain-tests.py': [([], PASS)]
        + mutations('--mutation', ('no-drain-release', 'without-witness', 'ignore-leases', 'no-last-lease',
                                   'witness-covers-later-failure', 'unquarantined-drain'), []),
    'g17-render-owed-stamp-tests.py': [([], PASS)]
        + mutations('--mutation', ('head-includes-owed', 'head-includes-executed', 'head-includes-parked',
                                   'head-suppresses-live', 'note-front-only', 'waiting-front-only',
                                   'expire-front-only', 'report-timeout-front-only',
                                   'retire-no-step-past', 'retire-no-step-second-owed',
                                   'retire-pops-behind-owed', 'retire-observed-rejects-step',
                                   'replay-abandoned-owed-front',
                                   'fail-after-obs-includes-owed', 'oldest-includes-owed',
                                   'untouched-includes-owed', 'oldest-spared-includes-owed',
                                   'quarantine-spared-check-includes-owed',
                                   'quarantine-reclassify-includes-owed', 'classify-includes-owed',
                                   'interrupted-exact-marks-owed', 'interrupted-exact-falls-through',
                                   'interrupted-fallback-includes-owed',
                                   'note-retirement-on-stampless', 'note-retirement-missing-owed-pop',
                                   'note-retirement-missing-release-witnessed',
                                   'stampless-skips-executed-generation',
                                   'live-unparked-includes-owed',
                                   'defer-timeout-ignores-retirement-queued',
                                   'render-timeout-decision-includes-owed',
                                   'visit-contexts-includes-owed',
                                   'pass-started-includes-owed',
                                   'running-owner-includes-owed',
                                   'park-outside-render-lock', 'park-keeps-kick',
                                   'executed-outside-render-lock', 'executed-not-noted'), []),
    'g17-render-parked-dependency-tests.py': [([], PASS)]
        + mutations('--mutation', ('spin', 'renewed-clock', 'short-bound', 'render-domain',
                                   'no-event-pass', 'ioctl-waits', 'busy-waits-here',
                                   'parked-unseen', 'failed-unseen', 'batch-kept',
                                   'batch-unchecked'), []),
    'g17-render-partial-order-tests.py': [([], PASS)]
        + mutations('--mutation', ('every-count', 'sibling-only', 'compute-every-count',
                                   'hazard-every-count', 'count-ignored', 'idle-siblings-promoted',
                                   'no-count', 'compute-dropped', 'hazard-dropped',
                                   'render-dropped', 'render-several-only', 'own-pair-promoted',
                                   'own-pair-untyped-dropped', 'own-pair-hazard-promoted',
                                   'undrained-promoted'), []),
    'g17-render-depth-tests.py': [([], PASS)]
        + mutations('--mutation', ('global-forgive-64', 'm5-stuck-32'), []),
    'g17-render-submit-fastpath-tests.py': [([], PASS)]
        + mutations('--mutation', ('drop-occupied-set', 'drop-occupied-clear',
                                   'try-acquire-skips-quarantine',
                                   'dep-status-uses-fence-clone',
                                   'status-ignores-terminal',
                                   'programs-always-heap'), []),
    'g17-render-return-observe-tests.py': [([], PASS)]
        + mutations('--mutation', ('rescan-owed', 'observe-all-slots', 'observe-ignores-gate',
                                   'rescan-in-loop-bail', 'rescan-is-fallback', 'missed-dropped',
                                   'observe-in-recovery', 'collector-blocks', 'finish-under-mutex',
                                   'no-pass-requested', 'rescan-no-poll', 'worker-rescan-slow-path',
                                   'owed-slow-path', 'lend-parked', 'borrowed-frontier-ignored',
                                   'borrowed-frontier-any-owner', 'borrowed-not-parked',
                                   'return-keeps-frontier', 'own-slot-is-sibling',
                                   'tiling-frontier-ignored'), []),
    'g17-rescan-poll-tests.py': [([], PASS)]
        + mutations('--mutation', ('starve-fast-pending', 'starve-slow-pending', 'jiffy-poll',
                                   'skip-backpressure-poll', 'skip-sleep-cancel',
                                   'skip-shutdown-disable'), []),
    'g17-render-direct-recovery-tests.py': [([], PASS)]
        + mutations('--mutation', ('recovery-state-eio', 'drop-generation-check',
                                   'wrong-j813-pipe'), []),
    'g17-resource-tests.py': [([], PASS)],
    'g17-shared-pool-tests.py': [([], PASS)],
    'g17-queue-object-charge-tests.py': [([], PASS)] + mutations(
        '--mutation', ['drop-client', 'uncharged-backing', 'none-client', 'uncharged-pages',
                       'root-populate'], []),
    'asahi-idle-vm-reclaim-feature-tests.py': [([], PASS)] + mutations(
        '--mutation', ['drop-g17', 'drop-m5', 'report-g16'], []),
    'asahi-held-ceiling-tests.py': [([], PASS)] + mutations(
        '--mutation', ['skip-populate', 'skip-g16-ledger', 'no-unregister',
                       'late-unregister', 'every-bind-looks',
                       'unlocked-look-check', 'refuse', 'mem-pct-refuses'], []),
    'asahi-drop-mappings-cleanup-tests.py': [(out(), PASS)] + mutations(
        '--mutation', ['skip-now-cleanup', 'skip-before-cleanup', 'cleanup-under-lock'], out()),
    'g17-submit-refusal-untouched-tests.py': [([], PASS)] + mutations(
        '--mutation', ['new-installs', 'drop-installs', 'no-errno-map', 'flags-accepted',
                       'not-reported', 'install-early', 'ignore-queued', 'queued-enomem'], []),
    'g17-t6041-initdata-tests.py': [([], PASS)],
    'g17-uninstalled-cleanup-tests.py': [([], PASS)],
    'g17-unpublished-tests.py': [([], PASS)],
    'isp-preview-flow-tests.py': [([], PASS)],
    'isp-preview-tests.py': [([], PASS)],
    'isp-tests.py': [(['--suite', suite] + out(), PASS) for suite in ['session', 'buffers', 'receive', 'returns', 'queue']] + [(['--suite', suite, '--control', control] + out(), KILL) for suite, controls in [('session', ['send', 'overwrite', 'stop', 'reset']), ('buffers', ['rollback']), ('receive', ['drain']), ('returns', ['address', 'pool', 'duplicate', 'snapshot']), ('queue', ['queue-error'])] for control in controls],
    'm5-hotspot-fans-dt-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS),
                                    (out('--output') + ['--dtc', '{dtc}', '--mutation', 'drop-fans'], KILL),
                                    (out('--output') + ['--dtc', '{dtc}', '--mutation', 'drop-siblings'], KILL),
                                    (out('--output') + ['--dtc', '{dtc}', '--mutation', 'drop-hotspot'], KILL),
                                    (out('--output') + ['--dtc', '{dtc}', '--mutation', 'drop-trip'], KILL),
                                    (out('--output') + ['--dtc', '{dtc}', '--mutation', 'drop-settable'], KILL),
                                    (out('--output') + ['--dtc', '{dtc}', '--mutation', 'drop-provider-check'], KILL),
                                    (out('--output') + ['--dtc', '{dtc}', '--mutation', 'drop-budget-release-pending'], KILL)],
    'mt7932-association-events-tests.py': [(out(), PASS)],
    'mt7932-connect-result-tests.py': [(out('--output'), PASS)],
    'mt7932-owe-retry-tests.py': [(out(), PASS)],
    'mt7932-policy-6ghz-tests.py': [([], PASS)],
    'mt7932-policy-classes-tests.py': [([], PASS)],
    'mt7932-scan-tests.py': [(out(), PASS)],
    'neo-auxiliary-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutation'], KILL),
                               (out('--output') + ['--old'], KILL)],
    'neo-stability-tests.py': [(out('--output'), PASS)]
        + mutations('--mutation', ('sep-syscore', 'wake-irq', 'rx-suspend', 'stale-policy',
                                   'usb-rpm', 'usb-epoch-syscore', 'vlp-client', 'six-band'), out('--output'))
        + [(out('--output') + ['--old-usb'], KILL), (out('--output') + ['--old-regulatory'], KILL)],
    'pcie-adopted-clkpm-tests.py': [([], PASS)],
    'pcie-apple-pwren-link-tests.py': [([], PASS)]
        + mutations('--mutation', ('drop-boot-trained-gpios',
                                   'wrong-reset-direction',
                                   'drop-aux-phased-guard',
                                   'drop-asis-enoent'), []),
    'pciec-policy-tests.py': [(out(), PASS)],
    'pmgr-bus-tests.py': [([], PASS)],
    'sep-suspend-errors-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('unsupported-as-success', 'read-as-deadline', 'no-capability-check',
                                   'no-transport-check', 'lost-accept', 'nonphysical-wake',
                                   'wake-before-arm', 'bulk-error-as-success', 'omit-pending-wake',
                                   'omit-before-send', 'leak-prepared', 'sent-error-return',
                                   'accept-unanswered-gate', 'ignore-result', 'ignore-gate-timeout',
                                   'finish-without-physical', 'poll-after-callback', 'poll-unsupported',
                                   'stale-observation', 'drain-two', 'post-send-wake-refusal'), out()),
    'pmp-agx-vote-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'pmp-floor-tests.py': [([], PASS)] + mutations('--mutant', ['no-hold', 'no-rate', 'no-streak', 'bad-word', 'foreign-ok', 'no-names', 'no-sum', 'zero-ok', 'lane-wide', 'class-twice'], []),
    'pmp-j613-hwmon-tests.py': [([], PASS)],
    'pmp-teardown-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-under-lock', 'skip-retain-dma',
                                   'unregister-after-stop', 'skip-retired-store',
                                   'skip-cpu-run-check', 'cpu-run-after-bootargs',
                                   'skip-telemetry-unregister', 'skip-drop-teardown'), out()),
    'pmp-thermal-poll-tests.py': [([], PASS)],
    'pmu-rtc-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('ack-clobber', 'arm-ack', 'offset-seconds',
                                   'offset-sign', 'event-bit', 'wrong-control',
                                   'maverick-event', 'stowe-offset', 'reg-base', 'baku-limit',
                                   'abbey-limit', 'set-no-round', 'set-negative',
                                   'init-sentinel'), out()),
    'perf-mmap-alias-lifecycle-tests.py': [([], PASS)],
    'qspi-nvram-tests.py': [(out('--output'), PASS)],
    'radio-pm-tests.py': [([], PASS)],
    'radio-sleep-fence-tests.py': [([], PASS)],
    'radio-sleep-power-tests.py': [([], PASS)],
    'radio-sleep-snapshot-tests.py': [([], PASS)],
    # cacf35543b4d serves endpoint 7 for every co-processor.
    'rtkit-coreanalytics-tests.py': [(out(), PASS),
                                     (out() + ['--old-ref', 'cacf35543b4d534fccef3033bd2ddbb415a325b2'], PASS)],
    'rtkit-crashlog-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('buffer-header', 'header-min-size', 'section-header',
                                   'section-size', 'payload-size', 'str-minimum',
                                   'version-minimum', 'time-minimum', 'mailbox-minimum',
                                   'version-string', 'message-string'), out()),
    # cacf35543b4d steps from an unaligned crash log buffer by the page size and maps it cacheable, unchecked.
    'rtkit-crashlog-map-tests.py': [(out(), PASS),
                                    (out() + ['--old-ref', 'cacf35543b4d534fccef3033bd2ddbb415a325b2'], PASS)],
    'rtkit-oslog-tests.py': [(out(), PASS)]
        + mutations('--mutate', ('owed', 'policy', 'counter', 'reset', 'buffer'), out()),
    'rtkit-adopted-session-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('no-management', 'any-system', 'any-version',
                                   'ignore-ops-version', 'any-buffer-endpoint'), out()),
    'rtkit-retained-tests.py': [(out(), PASS)],
    'sleep-legacy-fw-tests.py': [([], PASS)],
    't600x-dp-tunnel-dt-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS)]
        + mutations('--mutation', ('drop-dpin-controls', 'drop-dpin1', 'wrong-dpin-cell'),
                    out('--output') + ['--dtc', '{dtc}']),
    't6030-clock-tests.py': [(out(), PASS)],
    't6030-display-admission-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    't6030-display-linkage-tests.py': [(out('--output') + ['--conf', '{conf}'], PASS)],
    't6030-pmp-dt-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS)],
    't6030-pmp-graph-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    't6030-pmp-supplier-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    't6030-sleep-qblk-tests.py': [([], PASS)]
        + mutations('--mutation', ('pcie-dart-offset',), []),
    't6030-wiring-tests.py': [(out(), PASS), (out() + ['--old-classifier', 'tb'], PASS),
                              (out() + ['--old-classifier', 'dcp'], PASS)],
    't6034-display-tests.py': [([], PASS)],
    't6040-calibration-tests.py': [([], PASS)],
    't604x-cpu-order-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS)],
    't6050-dp-tunnel-dt-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS)],
    't6050-combo-join-tests.py': [([], PASS)],
    't6050-pmu-rtc-dt-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS)]
        + mutations('--mutation', ('smc-alarm-overlap', 'drop-pmu-irq', 'drop-rtc-aliases'),
                    out('--output') + ['--dtc', '{dtc}']),
    't8112-j473-sleep-dt-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS)]
        + mutations('--mutation', ('drop-wake-reasons', 'drop-sleep-ssps', 'wrong-wake-bit'),
                    out('--output') + ['--dtc', '{dtc}']),
    't8132-apcie-sleep-tests.py': [([], PASS)],
    't8132-display-gate-tests.py': [([], PASS)],
    't8132-sleep-refuse-tests.py': [([], PASS)],
    'sleep-s2idle-fallback-tests.py': [([], PASS)]
        + mutations('--mutation', ('drop-fallback', 'drop-no-platform',
                                   'fallback-any-error', 'drop-precheck-priority'), []),
    # A deep sleep that a driver vetoes before it starts goes to s2idle instead.
    'sleep-deep-veto-tests.py': [([], PASS)]
        + mutations('--mutation', ('core-ignores-veto', 'drivers-ignored', 'acio-silent'), []),
    't8132-usb4-policy-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS)],
    'tb-cio-sleep-tests.py': [(out('--output'), PASS)],
    'tb-dock-pm-tests.py': [(out('--output'), PASS)],
    'tb-dp-relink-hold-tests.py': [([], PASS)],
    'tb-dp-repair-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'tbnet-lifecycle-tests.py': [(out(), PASS)]
        + mutations('--mutant', (
            'suspend-late-unregister',
            'suspend-no-cancel-disconnect',
            'shutdown-no-unregister',
            'remove-no-stop-login',
        ), out()),
    'tbnet-refill-tests.py': [(out(), PASS)]
        + mutations('--mutant', ('refill-count', 'no-retry', 'no-cancel', 'worker-allocation'), out()),
    'tiled-split-tests.py': [(out(), PASS), (out() + ['--mutations'], PASS)],
    'tunnel-route-tests.py': [(out(), PASS)],
    # Touch ID factory records read from the iBoot System Container: every
    # mutant of the APFS reader or of the record admission fails a test.
    'sep-factory-records-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('no-checksum', 'incomplete-checkpoint', 'oldest-version',
                                   'future-version', 'hashed-nodes', 'encrypted-volume',
                                   'encrypted-extent', 'compressed', 'hole', 'gap', 'no-size-limit',
                                   'no-binding', 'first-calibration', 'no-pairing', 'trust-bytes',
                                   'trust-name', 'no-reseal', 'standalone-fscl'), out()),
    'bar-safe-tests.py': [(out('--output'), PASS)],
}

# Rust unit-test files built with `rustc --test`, and shell drivers.
ASAHI_RUST = ['m3-batching-tests.rs', 'm3-stamp-tests.rs', 'm3-runtime-tests.rs', 'pmp-bootargs-tests.rs', 'pmp-power-tests.rs',
              'usage-tests.rs']
ASAHI_SHELL = ['g17-ray-query-timeout-tests.sh', 'g17-traversal-admission-tests.sh']

# Production G17 decoder vectors also build directly with rustc --test.
ASAHI_RUST += ['g17-telemetry-tests.rs', 'legacy-frequency-tests.rs']
ASAHI_RUST.append('m3-firmware-tests.rs')
# G14 firmware 27.2 queue, event and recovery records (its KUnit suite, run on the host).
ASAHI_RUST.append('g14-v27-2-abi-tests.rs')
ASAHI_RUST.append('pmp-alloc-tests.rs')
# Legacy compute preemption buffer reuse policy.
ASAHI_RUST.append('preempt-pool-tests.rs')
# Syncobj wait hint arming (legacy backend).
ASAHI_RUST.append('wait-hint-tests.rs')

# Python that runs on the host but imports its neighbours, so it keeps the
# script directory on sys.path (-E -s instead of -I).
SUITES = [
    ('apple-dcp', GPU / 'apple-dcp', ['python3', '-E', '-s', '-B', 'run.py', '--output', '{out}']),
    ('apple-dcp-plane-layout', GPU / 'apple-dcp',
     ['python3', '-E', '-s', '-B', 'plane-layout.py', '--mutations', '--output', '{out}']),
    ('dcp-backlight-retry', ROOT / 'tools/testing/apple',
     ['python3', '-I', '-B', 'check-backlight-retry.py', '--output', '{out}']),
    ('asahi-g15', GPU / 'asahi-g15', ['python3', '-E', '-s', '-B', 'run.py', '--output', '{out}']),
    ('asahi-m4', GPU / 'asahi-m4', ['python3', '-E', '-s', '-B', 'run-host-tests.py']),
    ('apple-afkv2-gcc', GPU / 'apple-afkv2', ['sh', 'run-afkv2-tests.sh']),
    ('apple-afkv2-clang', GPU / 'apple-afkv2', ['sh', 'run-afkv2-tests.sh']),
    ('t8140-external-bw', GPU, ['python3', '-I', '-B', 'test_t8140_external_bw.py']),
    # The AVE encoder's own harnesses: the production command, session and
    # recovery code built against host boundaries.
    ('ave-host', AVE_TESTS, ['python3', '-I', '-B', 'run.py', '--build', '{out}']),
    ('ave-recovery', AVE_TESTS, ['python3', '-I', '-B', 'run-recovery.py']),
    # This revision keeps every session stopped beside a running one.
    ('ave-recovery-old', AVE_TESTS, ['python3', '-I', '-B', 'run-recovery.py',
                                     '--ref', '2fd49a614f3deeb465e3a1378f963e476d52774c'], KILL),
    ('ave-input', AVE_TESTS, ['python3', '-I', '-B', 'run-input.py']),
    ('ave-ipc', AVE_TESTS, ['python3', '-I', '-B', 'run-ipc.py']),
]

# tools/testing/selftests/drivers/apple: the host-runnable harnesses build the
# production driver code against host mocks. The others drive real devices.
APPLE_TESTS = ['aop-als.py', 'aop-devmotion.py', 'aop-las.py', 'aop-motion.py', 'aop-temp.py', 'atc-sleep-pd.py', 'atc-t8132-usb3.py', 'bcm4377-dma-window.py',
               'bcm4377-radio-sids.py', 'bcm4377-rti-address.py', 'bcm4377-state-wait.py',
               'centauri-t6050-probe.py', 'dart-s2idle-retention.py', 'dwc3-initial-role.py',
               'dwc3-sleep-gadget.py', 'macsmc-j713.py', 'pmgr-inherited.py', 'sn201202x-transport.py']
APPLE_HARDWARE = ['j616s-parity.py', 'sep-ioctl-fuzz.py']


def registered(found, known, where):
    missing = sorted(found - known)
    gone = sorted(name for name in known if not (where / name).is_file())
    rel = where.relative_to(ROOT)
    for name in missing:
        print(f'not registered in {Path(__file__).name}: {rel}/{name}', file=sys.stderr)
    for name in gone:
        print(f'registered but missing: {rel}/{name}', file=sys.stderr)
    return not (missing or gone)


def jobs(work, conf, dtc):
    found = {p.name for p in ASAHI.iterdir()
             if re.search(r'-tests\.(py|rs|sh)$', p.name) and p.name != Path(__file__).name}
    # This Rust fixture is compiled and executed by the paired-header wrapper.
    if 'test-m3-uapi.py' in ASAHI_TESTS:
        found.discard('m3-uapi-tests.rs')
    known = set(ASAHI_TESTS) | set(ASAHI_RUST) | set(ASAHI_SHELL)
    ok = registered(found, known, ASAHI)
    ok &= registered({p.name for p in APPLE.glob('*.py')}, set(APPLE_TESTS) | set(APPLE_HARDWARE), APPLE)
    if not ok:
        sys.exit(2)
    result = []
    # The suites take longest, so start them first.
    for name, cwd, cmd, *expect in SUITES:
        d = work / name
        # Only ASan catches an unbounded legacy reply copy, so keep it on.
        env = {'AFKV2_SANITIZERS': '1', 'HOSTCC': name.rsplit('-', 1)[1]} if name.startswith('apple-afkv2') else {}
        result.append((name, [a.replace('{out}', str(d / 'out')) for a in cmd], cwd,
                       expect[0] if expect else PASS, d, env))
    for name, runs in ASAHI_TESTS.items():
        for index, (args, expect) in enumerate(runs):
            label = name.removesuffix('.py') + ('' if not args or args == out() or args == out('--output')
                                                 else ' ' + ' '.join(a for a in args if a not in ('{out}', '--out', '--output', '{conf}', '--conf',
                                                                                                   '{dtc}', '--dtc')))
            d = work / f'{name}.{index}'
            cmd = ['python3', '-I', '-B', str(ASAHI / name)] + [a.replace('{out}', str(d / 'out')).replace('{conf}', str(conf))
                                                                 .replace('{dtc}', str(dtc)) for a in args]
            result.append((label, cmd, ASAHI, expect, d, {}))
    for name in APPLE_TESTS:
        d = work / f'apple-{name}'
        result.append(('apple/' + name.removesuffix('.py'), ['python3', '-I', '-B', str(APPLE / name)], APPLE, PASS, d, {}))
    for name in ASAHI_RUST:
        d = work / name
        binary = d / 'tests'
        cmd = ['sh', '-c', f'{os.environ.get("RUSTC", "rustc")} --edition=2021 --test {shlex.quote(str(ASAHI / name))} '
               f'-o {shlex.quote(str(binary))} && {shlex.quote(str(binary))}']
        result.append((name.removesuffix('.rs'), cmd, ASAHI, PASS, d, {}))
    for name in ASAHI_SHELL:
        d = work / name
        result.append((name.removesuffix('.sh'), ['sh', str(ASAHI / name), str(d / 'out')], ROOT, PASS, d, {}))
    return result


def kill_group(p):
    try:
        os.killpg(p.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass


def run(job, timeout):
    label, cmd, cwd, expect, d, extra = job
    (d / 'tmp').mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, TMPDIR=str(d / 'tmp'), **extra)
    start = time.monotonic()
    # Each test runs in its own session: a timeout (or an interrupted run) stops the test and everything it started, such
    # as a compiler or a `git show` of an old revision, which would otherwise outlive it, re-parented to init.
    p = subprocess.Popen(cmd, cwd=cwd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True, errors='replace', start_new_session=True)
    try:
        text, _ = p.communicate(timeout=timeout)
        rc = p.returncode
    except subprocess.TimeoutExpired:
        kill_group(p)
        text, _ = p.communicate()
        rc = 'timeout'
    except BaseException:
        kill_group(p)
        p.wait()
        raise
    took = time.monotonic() - start
    (d / 'log').write_text(f'$ {shlex.join(cmd)}\n{text}\nexit: {rc}\n')
    if expect == PASS:
        ok = rc == 0
        why = '' if ok else died(rc) or f'exit {rc}'
    else:
        ok = rc not in (0, 'timeout') and KILL_SIGN.search(text) and not BROKEN_SIGN.search(text)
        why = '' if ok else (f'mutant survived (exit {rc})' if rc == 0 else died(rc) or f'exit {rc} without a control failure')
    return label, bool(ok), why, took, d / 'log'


def died(rc):
    """Name a signal death: SIGKILL with no timeout is most often the out-of-memory killer, not a test failure."""
    if not isinstance(rc, int) or rc >= 0:
        return ''
    try:
        name = signal.Signals(-rc).name
    except ValueError:
        name = f'signal {-rc}'
    hint = ' (likely the out-of-memory killer: an infrastructure failure, re-run it)' if rc == -signal.SIGKILL else ''
    return f'killed by {name}{hint}'


def case_reasons(log, not_ok, lines=20):
    """A suite that keeps one '<case>-failure.log' per failing TAP case (apple-dcp) gets its tail printed here."""
    out = []
    for line in not_ok:
        name = line.split(' - ', 1)[1].strip() if ' - ' in line else ''
        path = log.parent / 'out' / f'{name}-failure.log'
        if not name or '/' in name:
            continue
        # Best effort: a missing, unreadable or non-regular reason file (a FIFO would block the read) must never hide
        # the normal failure report.
        try:
            if not stat.S_ISREG(path.lstat().st_mode):
                continue
            text = path.read_text(errors='replace').splitlines()
        except OSError:
            continue
        out.append(f'--- {line}: {path}')
        out.extend(text[-lines:])
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n', 1)[0])
    ap.add_argument('--jobs', type=int, default=os.cpu_count() or 2)
    ap.add_argument('--work', type=Path, help='keep logs and build products here (default: a temporary directory, '
                    'removed at the end but for the failed runs\' logs)')
    ap.add_argument('--conf', type=Path, help='a built scripts/kconfig/conf (default: build one)')
    ap.add_argument('--dtc', type=Path, help='a built scripts/dtc/dtc (default: build one)')
    ap.add_argument('--only', help='run only jobs whose name contains this text')
    ap.add_argument('--timeout', type=int, default=900)
    args = ap.parse_args()

    if args.work:
        work = args.work.resolve()
        work.mkdir(parents=True, exist_ok=True)
        return 1 if run_all(args, work) else 0
    # A run leaves several GB of build products, so a temporary work directory goes when it ends: all of it after a
    # pass or an interrupted run, all but the failed runs' logs after a failure.
    work = Path(tempfile.mkdtemp(prefix='aurora-host-tests-')).resolve()
    failed = []
    try:
        failed = run_all(args, work)
    finally:
        keep = {log.parent for _, log in failed}
        for d in work.iterdir():
            for path in (d.iterdir() if d in keep else [d]):
                if path.name == 'log' and d in keep:
                    continue
                if path.is_dir() and not path.is_symlink():
                    shutil.rmtree(path)
                else:
                    path.unlink()
        if not keep:
            work.rmdir()
    if failed:
        print(f'\nthe failed runs\' logs are kept in {work}')
    return 1 if failed else 0


def run_all(args, work):
    conf, dtc = args.conf, args.dtc
    build = work / 'kconfig'
    if conf is None or dtc is None:
        subprocess.run(['make', '-s', '-C', str(ROOT), f'O={build}', 'ARCH=arm64', 'allnoconfig'],
                       check=True, stdout=subprocess.DEVNULL)
    if conf is None:
        conf = build / 'scripts/kconfig/conf'
    if dtc is None:
        subprocess.run(['make', '-s', '-C', str(ROOT), f'O={build}', 'ARCH=arm64', 'scripts_dtc'],
                       check=True, stdout=subprocess.DEVNULL)
        dtc = build / 'scripts/dtc/dtc'
    todo = jobs(work, conf.resolve(), dtc.resolve())
    if args.only:
        todo = [j for j in todo if args.only in j[0]]
    print(f'{len(todo)} runs, {args.jobs} at a time, logs in {work}', flush=True)
    failed = []
    start = time.monotonic()
    with concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        for label, ok, why, took, log in pool.map(lambda j: run(j, args.timeout), todo):
            print(f'{"ok" if ok else "FAIL"} {label} ({took:.1f}s){"" if ok else ": " + why}', flush=True)
            if not ok:
                failed.append((label, log))
    print(f'{len(todo) - len(failed)}/{len(todo)} passed in {time.monotonic() - start:.0f}s')
    for label, log in failed:
        text = log.read_text(errors='replace').splitlines()
        not_ok = [line for line in text if line.startswith('not ok ')]
        if not_ok:
            print(f'\n=== {label}: failing TAP cases ({len(not_ok)})')
            print('\n'.join(not_ok[:40]))
            reasons = case_reasons(log, not_ok[:10])
            if reasons:
                print(f'\n=== {label}: why they failed')
                print('\n'.join(reasons))
        print(f'\n=== {label}: last lines of {log}')
        print('\n'.join(text[-40:]))
    return failed


if __name__ == '__main__':
    sys.exit(main())
