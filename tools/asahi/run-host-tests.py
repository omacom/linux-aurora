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
FWABI = ROOT / 'tools/aurora-fwabi'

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
    # The Touch Bar pipe after a power loss: DCS frames where the DT asks, held together, and
    # the wrapper's size.
    'adp-power-loss-tests.py': [([], PASS)]
        + mutations('--mutation', ('flag-ignored', 'summit-unchecked', 'restore-inverted',
                                   'property-unread', 'bind-reinit', 'complete-reinit',
                                   'bind-silent', 'logs-every-wake', 'frame-unlocked',
                                   'owner-relocks', 'owner-kept', 'frame-unused',
                                   'frame-not-ended', 'top-size-ignored', 'top-size-short',
                                   'top-size-long', 'top-size-unaligned',
                                   'invalid-keeps-default', 'malformed-kept',
                                   'extra-cells-accepted', 'save-ignores-size',
                                   'save-without-size', 'resume-ignores-size',
                                   'top-size-unparsed', 'j493-dcs-missing', 'j293-dcs-added',
                                   'j493-top-size-missing', 'j493-dphy-missing'), []),
    'amdgpu-vcn-rlc-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-vcn-header-bounds', 'drop-rlc-csb-enomem'), out()),
    'nouveau-gp10x-counter-tests.py': [(out(), PASS)],
    'nouveau-gp10x-reclock-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-fbvddq-match-guard', 'drop-gddr5-type04-req',
                                   'drop-fbpa-fuse-mask', 'truncate-pll-opp',
                                   'drop-qdr-mr8-bits', 'drop-nonqdr-stepdown-r200'), out()),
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
    'g18-compute-timeout-tests.py': [([], PASS)] + mutations(
        '--mutation', ['drop-feature', 'always-on', 'drop-floor',
                       'drop-ceiling', 'drop-admit-gate', 'drop-busy-gate',
                       'drop-wait-timeout'], []),
    'g18-wait-hint-tests.py': [([], PASS)] + mutations(
        '--mutation', ['drop-client-wait-hint', 'return-none'], []),
    'g18-post-recovery-compute-tests.py': [([], PASS)] + mutations(
        '--mutation', ['drop-bound-context', 'drop-successful-retirement',
                       'drop-previous-pool-clear', 'clear-unverified-pool',
                       'advance-unverified-context', 'keep-aliases',
                       'always-verified-session'], []),
    'g18-sample-locations-tests.py': [([], PASS)] + mutations(
        '--mutation', ['drop-g18', 'always-on', 'report-g17', 'colliding-bit',
                       'reject-1x-custom', 'allow-1x-overflow',
                       'allow-2x-overflow', 'allow-4x-overflow'], []),
    'g18-layered-msaa-tests.py': [([], PASS)] + mutations(
        '--mutation', ['drop-layered-mrt', 'ignore-msaa-samples-in-zls',
                       'allow-compressed-msaa-zls',
                       'allow-bad-layered-depth-fmt',
                       'drop-msaa4-gate'], []),
    'g18-partial-depth-store-tests.py': [([], PASS)] + mutations(
        '--mutation', ['drop-store-depth-bit', 'drop-store-depth-compress-bit',
                       'force-store-without-depth-buffer',
                       'drop-load-depth-bit', 'force-load-store-bit',
                       'drop-g18-feature', 'report-g17', 'colliding-bit'], []),
    'g18-stats-tests.py': [([], PASS)] + mutations(
        '--mutation', ['drop-26b123-protocol', 'admit-26a428-pstate',
                       'drop-register-qualified', 'drop-stats-snapshot',
                       'drop-detach-clear', 'drop-suspend-guard',
                       'drop-util-unsupported', 'drop-pstate-ts-order',
                       'drop-invalid-ts-order', 'allow-equal-ts-conflict',
                       'drop-immediate-discard'], []),
    'g18-hw-timestamps-tests.py': [([], PASS)] + mutations(
        '--mutation', ['drop-ta-end-ptr', 'drop-ta-end-encode',
                       'drop-usage-vertex', 'drop-usage-fragment',
                       'drop-usage-compute', 'use-cpu-counter-hz',
                       'admit-zero-stage', 'admit-reversed-stage'], []),
    'g18-irq-wait-tests.py': [([], PASS)] + mutations(
        '--mutation', ['drop-early-events-wake', 'drop-crash-wake',
                       'drop-wait-event', 'snapshot-after-poll',
                       'drop-post-event-fine-fallback',
                       'drop-acquire-barrier'], []),
    'aurora-wake-output-tests.py': [(out(), PASS)],
    'nouveau-bar-16k-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('old-page-mask', 'drop-addr-nonposted',
                                   'drop-nonposted-fault-migrate',
                                   'drop-vm-bind-page-check',
                                   'drop-push-iomem', 'drop-acquire-iomap-np'), out()),
    'nouveau-gp10x-vfe-math-tests.py': [(out(), PASS)],
    'nouveau-gp10x-fan-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-hysteresis-deadband',
                                   'drop-sensor-err-failsafe',
                                   'drop-pmu-active-fallback', 'ignore-missing-policy',
                                   'reverse-probe', 'ignore-divider-rejection'), out()),
    'nouveau-gp10x-boost-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('react-only-at-limit', 'target-as-limit',
                                   'ignore-sensor-limit', 'drop-recovery',
                                   'sustained-at-base', 'step-while-idle',
                                   'busy-by-achieved-clock',
                                   'step-from-cap',
                                   'drop-rate-limit', 'critical-at-boost', 'ignore-fan-failure',
                                   'forget-thermal-fault', 'write-on-volt-error',
                                   'skip-pwm-check', 'unsafe-pwm-step',
                                   'ignore-pwm-error', 'wrong-pwm-divider',
                                   'ignore-pwm-limit',
                                   'round-pwm-twice',
                                   'forget-live-curve-fault',
                                   'forget-voltage-fault', 'ignore-planner-voltage',
                                   'ignore-writable-loss',
                                   'ignore-read-only-change', 'ignore-read-only-limit',
                                   'skip-stepdown-on-volt-error', 'raise-on-volt-error',
                                   'strand-after-raise', 'ignore-raise-error',
                                   'rewrite-after-raise',
                                   'relax-on-dropout',
                                   'discard-probe', 'repeat-probe', 'critical-skips-step',
                                   'zero-as-headroom', 'zero-loses-clamp',
                                   'zero-disables-sensor', 'zero-strands-cap', 'idle-loses-clamp',
                                   'replan-every-poll', 'no-failure-retry',
                                   'skip-pin-stepdown', 'cache-pin-stepdown',
                                   'raise-before-fan-check', 'skip-late-fan-check',
                                   'reuse-previous-pin',
                                   'drop-volt-key',
                                   'drop-floor'), out()),
    'nouveau-gp102-clkgate-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('skip-surprise-guard', 'elcg-leave-run',
                                   'elcg-no-restore', 'sys-no-restore',
                                   'fini-without-enable', 'oob-engine',
                                   'elcg-gate-sec2', 'dedup-engine'), out()),
    'nouveau-gp10x-vfe-fuse-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('round-integer', 'cache-rounded',
                                   'accept-low', 'partial-field',
                                   'short-reg-table', 'raw-width', 'ignore-scaling',
                                   'ignore-effective', 'signed-reply', 'wrap-offset',
                                   'map-after-set', 'read-after-status',
                                   'skip-type-check', 'ignore-override',
                                   'vfield-any-id', 'vfield-any-reg',
                                   'parse-any-range', 'parse-swap-ver',
                                   'valid-no-max', 'wrong-version', 'ignore-mismatch',
                                   'empty-raw', 'no-clear'), out()),
    'nouveau-gp10x-devfreq-load-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('merge-peak', 'first-match', 'snap-outlier',
                                   'no-nesting', 'drop-open-interval',
                                   'no-restart', 'no-reset',
                                   'underflow', 'early-fence', 'early-poll'), out()),
    'nouveau-gp10x-pmu-load-tests.py': [(out(), PASS)],
    'nouveau-gp10x-idle-mclk-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-disp-active-guard',
                                   'drop-idle-hysteresis',
                                   'reuse-idle-sample',
                                   'park-without-sample',
                                   'drop-unpark-on-pin',
                                   'unpark-while-busy',
                                   'drop-force-boot-mclk-lock',
                                   'drop-force-boot-ebusy-retry',
                                   'drop-fb-active-guard',
                                   'drop-pfifo-chsw-guard',
                                   'drop-runlist-pending-guard',
                                   'drop-pbdma-status-busy-check',
                                   'narrow-pbdma-sem-mask',
                                   'drop-sched-runlist-fetch-guard',
                                   'skip-bad0-engine-status',
                                   'drop-fb-pause-lock'), out()),
    'nouveau-gp104-fan-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-floor', 'drop-feedback-age', 'ignore-cooler-set',
                                   'drop-link-check', 'date-at-reply', 'hide-stale-tach',
                                   'ignore-duty-loss',
                                   'ignore-manual-stall', 'ignore-spin-stall',
                                   'ignore-pivot-stall', 'clear-stall-on-cool',
                                   'delay-spin-check',
                                   'ignore-feedback-regression',
                                   'drop-fan-fb-pause-lock'), out()),
    'nouveau-gp104-probe-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('skip-display-drain', 'skip-early-drain'), out()),
    'nouveau-gp102-acr-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('whole-wpr', 'short-bld', 'wrap-bld', 'late-sentinel'), out()),
    'nouveau-gp10x-pmu-cbc-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-sec2-v2-gate',
                                   'drop-acr-v1-gate',
                                   'drop-cbc-readback',
                                   'drop-cbc-bounds',
                                   'drop-once-clear',
                                   'drop-rpc-heap-check',
                                   'ignore-ina-mode',
                                   'reverse-ina-channels',
                                   'ignore-ina-reset',
                                   'ignore-host-write',
                                   'ignore-host-mode',
                                   'drop-pmu-power-cap',
                                   'drop-pmu-power-plm-gate',
                                   'drop-580-msgq-seq',
                                   'drop-msgq-size',
                                   'drop-msgq-head',
                                   'drop-detach-notification',
                                   'drop-detach-status',
                                   'ignore-detach-failure',
                                   'default-nvpmuls-true',
                                   'drop-pmu-fb-pause-lock'), out()),
    'nouveau-gp10x-nvdec-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-pmu-ls-gate',
                                   'drop-wpr-image-check',
                                   'drop-dma-base-hi',
                                   'drop-dma-base-readback',
                                   'drop-fini-owner-guard',
                                   'drop-in-image-bld-tail',
                                   'drop-in-image-bld-underflow-guard',
                                   'drop-bld-patch-null-guard',
                                   'keep-nvdec-ctx-priv',
                                   'drop-falcon-rm',
                                   'drop-cg-prod',
                                   'keep-pascal-nvdec-tsg'), out()),
    'nouveau-gp10x-iccsense-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-fxp8-8',
                                   'drop-signed-shunt',
                                   'drop-pascal-plm-gate',
                                   'swallow-power-error',
                                   'ignore-missing-rails'), out()),
    'nouveau-gp10x-pcie-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-gen5-speed-clamp',
                                   'drop-gp100-ver-bit16',
                                   'drop-pascal-chipset-gate'), out()),
    'nouveau-gp10x-preos-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-halted-check',
                                   'drop-lost-gpu-guard',
                                   'drop-pascal-chipset-gate',
                                   'drop-acr-unload-preos'), out()),
    'nouveau-gp10x-null-intr-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('keep-fb-null-intr',
                                   'keep-pmu-null-intr',
                                   'keep-therm-null-intr'), out()),
    'nouveau-gp100-volt-round-tests.py': [(out(), PASS)]
        + mutations('--mutate', ('ignore-sor-period',
                                 'ignore-writable-guard',
                                 'drop-round-uv-step',
                                 'drop-max-uv-guard',
                                 'drop-hw-max-clamp'), out()),
    'nouveau-gp10x-vfe-oc-tests.py': [(out(), PASS)]
        + mutations('--mutate', ('drop-factory-delta',
                                 'apply-delta-before-fmax',
                                 'drop-delta-range-check',
                                 'drop-delta-bounds-check',
                                 'drop-multi-image-bounds',
                                 'truncate-mhz-before-khz',
                                 'coarse-min-uv-search'), out()),
    'nouveau-gp10x-vfe-range-tests.py': [(out(), PASS)]
        + mutations('--mutate', ('drop-volt-max-clamp',
                                 'drop-volt-min-clamp',
                                 'drop-range-order',
                                 'drop-temp-clamp',
                                 'drop-derived-clamp',
                                 'drop-fuse-rmax-check'), out()),
    'nouveau-gp10x-pmu-nafll-tests.py': [(out(), PASS)]
        + mutations('--mutate', ('drop-fw-version-gate',
                                 'drop-vin-cal-check',
                                 'drop-volt-bounds',
                                 'drop-fll-gpc-master-req',
                                 'drop-snap-ndiv-min',
                                 'drop-snap-ndiv-max',
                                 'drop-lut-verify',
                                 'drop-halt-fail-closed',
                                 'drop-slave-clk-info-req',
                                 'drop-ss-bounds-check',
                                 'drop-dirty-nafll-check',
                                 'strand-on-pmu-restore-fail'), out()),
    'nouveau-gp10x-nafll-vbios-tests.py': [(out(), PASS)]
        + mutations('--mutate', ('no-range-check',
                                 'reject-lower', 'relax-mixed', 'stale-fr', 'ignore-scale',
                                 'unknown-fll', 'single-sram-user', 'sram-table-index',
                                 'disabled-sram', 'stale-vin-users',
                                 'bit-version', 'bit-extent', 'bit-last-byte', 'bit-short-vin',
                                 'duplicate-vin', 'unknown-vin', 'vin-position',
                                 'vin-revision', 'vin-zero-slope', 'vin-skip-missing',
                                 'vin-repeat-record', 'vin-early-map', 'vin-last-map',
                                 'vin-index-mask', 'vin-mixed-format',
                                 'drop-last-mhz', 'admit-next-mhz',
                                 'forget-request', 'relax-exact', 'last-domain-wins',
                                 'narrow-companion', 'ignore-program-end',
                                 'ignore-companion-max', 'round-ratio-up',
                                 'incomplete-plan', 'mix-sources',
                                 'publish-on-error', 'skip-owner',
                                 'duplicate-ratio', 'use-master-regime',
                                 'cutoff-exclusive', 'truncate-mhz', 'half-rate',
                                 'mixed-regimes', 'early-master',
                                 'wrong-cal-format', 'drop-gain-msb',
                                 'allow-reserved-vselect', 'wrong-vin-slope',
                                 'no-sram-vselect-guard',
                                 'no-shared-mask', 'wrong-domain',
                                 'wrong-lut-index', 'duplicate-id',
                                 'allow-zero-mdiv',
                                 'skip-disabled-vin-ref',
                                 'vin-fuse-allones', 'vin-delta-allones',
                                 'vin-sram-width', 'vin-slope-frac',
                                 'vin-icpt-sign', 'vin-slope-sign',
                                 'vin-icpt-underflow', 'vin-slope-underflow',
                                 'lut-idx-oob', 'ndiv-round-up',
                                 'ndiv-u8-trunc', 'ndiv-zero-out',
                                 'ndiv-non-avfs', 'ndiv-khz-zero',
                                 'lut-skip-ceiling', 'lut-skip-mono',
                                 'lut-clamp-up', 'lut-count-oob',
                                 'lut-early-pub',
                                 'linked-round-up', 'linked-skip-ceil',
                                 'linked-skip-mono', 'linked-non-master',
                                 'linked-dup-master', 'linked-partial-pub',
                                 'drop-multi-image-extent',
                                 'drop-broadcast-scale-check',
                                 'drop-quantized-regime-check'), out()),
    'nouveau-falcon-oneinit-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-pmc-enable',
                                   'drop-reset-pmc-check',
                                   'drop-enabled-check'), out()),
    'nouveau-surprise-removal-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-disconnected-cb', 'probe-lost-clock',
                                   'flush-lost-vmm',
                                   'drop-timer-gone-check',
                                   'drop-timer-all-ones',
                                   'drop-sec2-gone-check',
                                   'drop-ttm-fault-unplug-guard',
                                   'drop-gem-close-unplug-guard',
                                   'drop-gem-del-unplug-guard', 'skip-ttm-drain',
                                   'touch-detached-mmu',
                                   'double-dma-unmap',
                                   'late-coherent-free',
                                   'encrypted-streaming',
                                   'oversized-streaming',
                                   'keep-import-sg',
                                   'vmap-after-unplug',
                                   'always-read-boot0',
                                   'drop-intr-all-ones-check',
                                   'drop-vm-open-unplug-guard',
                                   'drop-vm-close-unplug-guard',
                                   'drop-vm-access-unplug-guard',
                                   'drop-gem-mmap-unplug-guard',
                                   'eager-mode-config-cleanup',
                                   'drop-ioctl-unplug-guard'), out()),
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
    'dual-stream-pairing-tests.py': [(out(), PASS)],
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
    'pmp-crashed-sleep-tests.py': [([], PASS)],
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
            'deep-on-legacy-profile',
        ), out()),
    't8122-apcie-wake-tests.py': [([], PASS)],
    # The GPU backends that can never take a deep sleep say so at probe.
    'gpu-sleep-veto-tests.py': [([], PASS)]
        + mutations('--mutation', ('m3-no-veto', 'm5-no-veto', 'g15-no-veto',
                                   'veto-with-callback'), []),
    'm3-stamp-admission-tests.py': [(out(), PASS),
                                     (out() + ['--mutation', 'live-reseed'], KILL)],
    'm3-batch-select-tests.py': [(out(), PASS),
                                  (out() + ['--mutation', 'unbudgeted'], KILL)],
    'hardware-defaults-tests.py': [([], PASS)],
    'j613-mtp-s2idle-tests.py': [([], PASS)],
    'legacy-progress-tests.py': [([], PASS)],
    'legacy-probe-compat-tests.py': [([], PASS)]
        + mutations('--mutation', ('start-cpu-before-select', 'accept-g14x-27-2'), []),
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
    'ane-dart-cycle-tests.py': [([], PASS)]
        + mutations('--mutation', ('skip-last', 'ignore-error', 'skip-restore', 'ignore-cycle'), []),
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
    'aop-capture-activity-tests.py': [(out(), PASS), (['--no-notify'], KILL), (['--activate-on-refusal'], KILL),
                                      (['--always-kernel'], KILL), (['--stale-revoke'], KILL),
                                      (['--drop-cancel-first'], KILL), (['--no-detach-pcm'], KILL)],
    'aop-audio-open-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-power-guard', 'no-dismiss', 'swap-dma-power-order'), out()),
    'mic-indicator-dt-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS)]
        + mutations('--mutation', ('drop-hpai', 'drop-lpai', 'ungated-lp-ring', 'drop-notch-hpai', 'drop-notch-camera',
                                                   'led-on-neo', 'drop-notch-led'), out('--output') + ['--dtc', '{dtc}']),
    'aop-bootargs-tests.py': [([], PASS)],
    # 24dc422773c9 registers another child device for each repeated service announcement.
    'aop-service-tests.py': [([], PASS),
                             (['--old-ref', '24dc422773c9beb9e99ee9e1ab713e9d6abb1e7b'], PASS)]
        + mutations('--mutation', ('no-work-release', 'no-slot-release', 'no-register-release'), [], PASS),
    'mtp-pm-tests.py': [(out(), PASS),
                         (out() + ['--old-transport', '4db3a5a22c43'], PASS),
                         (out() + ['--old-mouse', '62d2045d8928'], PASS)],
    'ave-mctf-dt-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS)]
        + mutations('--mutation', ('drop-t6040-sid12', 'add-t8122-sid15', 'wrong-t8132-sid12'),
                    out('--output') + ['--dtc', '{dtc}']),
    'ave-pm-tests.py': [(out(), PASS),
                         (out() + ['--old-ref', '4db3a5a22c43'], PASS)],
    'ave-probe-pm-tests.py': [(out(), PASS), (out() + ['--negative-control'], PASS)],
    'binding-lifetime-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('no-close', 'no-join'), out()),
    'apple-pwm-pm-tests.py': [([], PASS), (['--negative-control'], PASS)],
    't8103-isp-dart-dapf-dt-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS)]
        + mutations('--mutation', ('drop-dapf-reg', 'drop-reg-names', 'wrong-reg-names',
                                   'wrong-dapf-addr', 'enable-j274', 'add-dapf-ranges'),
                    out('--output') + ['--dtc', '{dtc}']),
    # 70a00e583b032 underflows get_timeleft() on cur > bite and ignores the reconfig reg.
    # a0e5cf151159 stops WD1 at .suspend while a WD1 sleep owns it (#4247).
    'apple-wdt-tests.py': [(out(), PASS),
                           (out() + ['--old-ref', '70a00e583b032'], KILL),
                           (out() + ['--old-ref', 'a0e5cf151159'], KILL)]
        + mutations('--mutation', ('ignore-sleep-handoff', 'wd1-suspend-stops', 'no-bark-in-start',
                                   'no-status-clear', 'reconfig-before-bark', 'register-after-arm',
                                   'hwrunning-after-arm', 'no-wd1-adopt',
                                   'no-t6050-wake-restore', 'wd1-hib-no-arm',
                                   'thaw-clobbers-backstop'), out()),
    # 9250adf4c15e8 recycles busnum before USB_BUS_REMOVE and notifies outside usb_bus_idr_lock.
    'usb-bus-notify-order-tests.py': [(out(), PASS),
                                      (out() + ['--old-ref', '9250adf4c15e8'], KILL)]
        + mutations('--mutation', ('notify-remove-unlocked', 'notify-add-unlocked',
                                   'idr-remove-before-notify'), out()),
    # c80d78247f3d frees the image's swap pages while its signature may still be on the disk.
    'hibernate-signature-tests.py': [(out(), PASS),
                                     (out() + ['--old-ref', 'c80d78247f3de9d7444bf903207d472f26585af4'], KILL)]
        + mutations('--mutation', ('writer-free-always', 'writer-ignore-map-page',
                                   'free-unchecked', 'no-flush'), out()),
    'hibernate-layout-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('hash-zero-rel', 'rel-nomap-not-kept',
                                   'mbox-nomap-not-kept', 'no-t8103-exclude',
                                   'reject-identity-dma-ranges'), out()),
    'apple-m4-pmu-tests.py': [([], PASS)]
        + mutations('--mutation', ('m1-layout', 'cycles-anywhere', 'expose-8-9', 'flags-in-event'), []),
    # 255761f1d55f leaves streams on a domain whose paging attach failed part way.
    'apple-dart-attach-undo-tests.py': [([], PASS),
                                        (['--ref', '255761f1d55f8dcf3e2c24d17095439237ad6f72'],
                                         KILL)],
    'apple-dart-dapf-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('missing-guard', 'ignore-replay', 'ignore-orphan',
                                   'ignore-orphan-r0', 'ignore-r0', 'ignore-orphan-ctrl',
                                   'ignore-no-window-replay', 'ignore-no-window-r20',
                                   'ignore-no-window-r0', 'ignore-no-window-ctrl',
                                   'reject-mapping-only',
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
                                   'commit-bind', 'uncharged-driver-map',
                                   'wrong-scope', 'wrong-budget', 'wrong-operation'), out()),
    'asahi-stats-raw-tests.py': [([], PASS)],
    'user-subpage-rmap-gfp-tests.py': [([], PASS)]
        + mutations('--mutation', ('force-nowait', 'prepare-nowait',
                                   'add-blocking', 'move-blocking'), []),
    'agx-stats-busy-tests.py': [([], PASS), (['--negative-control'], PASS)],
    'atc-cio-sleep-tests.py': [(out('--output'), PASS)],
    'pcie-apple-msi-slice-tests.py': [([], PASS)],
    'pcie-t6050-l2-timeout-tests.py': [([], PASS)] + mutations(
        '--mutation', ('revert-500ms', 'skip-l2-wait'), []),
    'atc-usb3-tests.py': [(out(), PASS), (out() + ['--mutations'], PASS)],
    'avd-av1-tail-tests.py': [(out(), PASS)]
        + [(out() + ['--case', c], PASS) for c in ('copy', 'seed', 'aligned')]
        + mutations('--mutation', ('round-up', 'cdf-wrong-ref', 'seg-wrong-dma',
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
    # The old revision is the board-gated one (J493 only), before the chip flag.
    'bcm4377-id-tests.py': [(out() + ['--old-ref', '8935b9f50620e'], PASS)],
    # These mutations are caught inside the test, which then exits 0.
    'bcm4377-resume-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('epoch', 'close', 'producer-fence', 'active-fence', 'chip',
                                   'rom-reset', 'rom-recheck', 'rom-rebind', 'rom-irq-guard',
                                   'flush-frozen-firmware', 'fail-sleep-on-recovery-error',
                                   'unlocked-recovery-reset', 'resume-mmio-guard',
                                   'rom-present-guard', 's2idle-window-reset',
                                   'high-window-rom-boot', 'high-window-live-keep',
                                   'high-window-rom-irq-guard', 'unquiesce-pending',
                                   'deep-sleep-msi-wake'), out(), PASS),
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
    'brcmf-pcie-wowl-dt-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('deep-hot-any-irq', 'deep-hot-kept'), out()),
    'brcmf-pcie-reset-irq-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('remove-irq-after-reset', 'reset-irq-after-reset', 'remove-reset-after-detach'), out()),
    'brcmf-ps-nap-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('down-disarms', 'work-unlocked-gate', 'resume-no-write',
                                   'stop-after-teardown'), out()),
    'brcmf-recovery-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('stall-limit', 'trap-flag', 'console', 'line-start', 'once',
                                   'rate-limit', 'reset-wanted', 'wanted-over-limit',
                                   'wedge-marks-dead', 'wedge-shared-budget', 'wedge-died-log',
                                   'stall-reset', 'ring-full', 'trap-bound'), out()),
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
                                   'unassoc-l1-hold', 'unassoc-l1-release',
                                   'unassoc-l1-suspend-freeze', 'unassoc-l1-d3-sync',
                                   'd3-absent-bar0', 'd3-isr-guard', 'd3-euclean-clear',
                                   's2idle-d0-absent-bar0', 's2idle-d0-cold-reprobe',
                                   's2idle-d0-allones-reprobe', 'wowl-deep-relay',
                                   'wowl-deep-msi', 'wowl-deep-report', 'wowl-deep-arm',
                                   'lost-link-prepare', 'lost-link-enter',
                                   'lost-link-leave', 'lost-link-reset',
                                   'bus-down-suspend'), out()),
    'brcmf-wowl-filter-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('base-order', 'mask-last', 'totsize', 'no-track'), out()),
    'brcmfmac-scan-timeout-tests.py': [(out('--output'), PASS)],
    'brcmfmac-sleep-lifetime-tests.py': [([], PASS)],
    'macsmc-session-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('stale-generation', 'skip-rail-check'), out()),
    'macsmc-radio-relay-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('fallback-table',), out()),
    'macsmc-dark-wake-radio-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('ignore-radio-armed',), out()),
    'cio-native-tests.py': [(out('--output'), PASS)],
    # dea0e6bc0f89 waits under tb->lock for PCI probe and removal (rtnl_mutex vs thunderbolt_net).
    # d6dae114164e stops a deauthorized router's PCIe-C after its tunnel paths are down.
    # 26bbc67098bf removes PCI functions inside the authorized store's active protection.
    # 2fd6eda1a768 leaves that protection without holding the domain.
    # be9fef1cfb9b lets the lock's result overwrite -EINVAL, and releases the domain under kn->active.
    'cio-pcie-tunnel-lock-order-tests.py': [(out(), PASS),
                                            (out() + ['--old-ref', 'dea0e6bc0f89c'], KILL),
                                            (out() + ['--old-ref', 'd6dae114164e'], KILL),
                                            (out() + ['--old-ref', '26bbc67098bf'], KILL),
                                            (out() + ['--old-ref', '2fd6eda1a768'], KILL),
                                            (out() + ['--old-ref', 'be9fef1cfb9b'], KILL)]
        + mutations('--mutation', ('post-activate-waits', 'deactivate-quiesces',
                                   'retry-overrides-kick', 'teardown-keeps-hierarchy',
                                   'no-hotplug-settle', 'no-disapprove-begin',
                                   'begin-no-hold', 'holds-bool', 'no-begin-call',
                                   'store-keeps-active-ref', 'disapprove-trylock',
                                   'no-domain-ref', 'no-registered-check',
                                   'lock-ret-overwrites-einval', 'put-after-unbreak',
                                   'orderly-no-settle', 'remove-no-settle'), out()),
    # 7f674cf7's NHI registers its s2idle plan notifier under acio->lock and takes acio->lock
    # in it: an ABBA against the PM chain's rwsem (linux#5332).
    'cio-s2idle-plan-tests.py': [(out('--output'), PASS),
                                 (out('--output') + ['--old-ref', '7f674cf7d5a872e892e60dfdab867b3dcd372372'],
                                  KILL)],
    # f02aed54995d omits sleep_dp_undo_work in apple_cio_shutdown() and runs
    # apple_cio_stop() under acio->lock without quiescing works in apple_cio_reboot_notify().
    'cio-teardown-quiesce-tests.py': [(out(), PASS),
                                      (out() + ['--old-ref', 'f02aed54995d'], KILL)]
        + mutations('--mutation', ('shutdown-skips-dp-undo', 'undo-after-restart',
                                   'reboot-skips-quiesce'), out()),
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
    'pmp-t8103-sram-tests.py': [([], PASS)]
        + mutations('--mutation', ('fixed-2f000', 'include-text', 'drop-verify',
                                   'ignore-sram-keep', 'read-u64', 'skip-suspend-health',
                                   'skip-noreply-poll', 'skip-noreply-room',
                                   'drop-resume-error-latch'), []),
    'sio-rpm-issue-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('publish-while-suspended', 'skip-rpm-get',
                                     'drop-tx-pm-early', 'skip-issue-flush',
                                     'skip-remove-cancel', 'strand-on-resume-fail',
                                     'late-issue-rearms-tasklet',
                                     'clear-errors-on-start',
                                     'skip-remove-mailbox-off',
                                     'skip-remove-shutdown',
                                     'admit-after-suspend-double-fail',
                                     'ignore-hib-off',
                                     'free-v9-shmem-ignores-hib-off'), out())
        + [(out() + ['--ref', 'a8d2f37caf8953f54470eb4d54bfb21e903846d3'], KILL)],
    # A DCP whose firmware runs through the sleep holds its DP PHYs' domains.
    'dcp-sleep-phy-hold-tests.py': [([], PASS)]
        + mutations('--mutation', ('no-route', 'no-own-phy', 'class-device', 'no-err-check'), []),
    # An HDMI display kept through a sleep but unplugged during it is released on resume.
    'dcp-hdmi-standby-hold-tests.py': [([], PASS)]
        + mutations('--mutation', ('mod-delayed-work', 'no-replug-cancel', 'error-is-high'), []),
    'dcp-hdmi-sleep-release-tests.py': [([], PASS)]
        + mutations('--mutation', ('ignore-route', 'ignore-connected', 'no-mark-on-error', 'no-release-on-refusal',
                                     'no-fabric-lock', 'no-reconnect', 'no-reinit',
                                     'keep-mark', 'connect-when-down'), []),
    'dcp-hdmi-sleep-unplug-tests.py': [([], PASS)]
        + mutations('--mutation', ('keep-native', 'gpio-error', 'ignore-borrowed',
                                     'suspend-ignore-borrowed', 'no-fabric',
                                     'no-native-unplug-fabric', 'native-unplug-gpio-error',
                                     'no-fabric-lock', 'no-suspend-fabric-lock',
                                     'no-resume-check', 'release-without-fw',
                                     'no-release-after-restart', 'ignore-fw-start',
                                     'no-suspend-check',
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
                                     'early-pm-register', 'drop-sleep-tested', 'skip-layout-gate'), []),
    # fw27 external idle-off waits for the DP audio ADMAC and DART to suspend.
    'dcp-ext-idle-audio-dma-tests.py': [([], PASS)] + mutations(
        '--mutation', ['skip-dart', 'skip-admac', 'skip-bound', 'leak-ep'], []),
    # External s2r_ext quiesce before A500/idle and live-firmware preservation on idle refusal.
    'dcp-s2r-ext-idle-tests.py': [([], PASS)]
        + mutations('--mutation', ('skip-quiesce', 'skip-post-a500-idle', 'retry-on-refusal',
                                     'mark-live-crashed', 'skip-idle-undo',
                                     'skip-fixed-hdmi-reconnect', 'skip-dptx-settle',
                                     'separate-dptx-deadlines', 'dptx-wait-ignores-crash'), []),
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
    'dcp-shutdown-idle-tests.py': [([], PASS)] + mutations(
        '--mutation', ('wake-on-shutdown', 'drop-ext-idle-domains-off', 'drop-s2r-fw-down-iomfb'), []),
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
    'g18-demand-tests.py': [([], PASS)]
        + mutations('--mutation', ('no-idle-reset', 'no-long-lift',
                                   'no-high-duty-lift', 'no-window-charge',
                                   'no-recheck-cancel'), []),
    'clpc-gpu-get-tests.py': [(out(), PASS)],
    'clpc-ane-cpu-opp-tests.py': [([], PASS)] + mutations('--mutation', ('any-cpu', 'hz', 'leak', 'u32', 'no-parent'), []),
    'clpc-high-power-cleanup-tests.py': [(out(), PASS),
        (out() + ['--old-ref', '677be395b9d2e15d98696107ebf88191f08efbf9'], PASS)],
    't8103-clpc-dt-tests.py': [(out() + ['--dtc', '{dtc}'], PASS)] + mutations(
        '--mutation', ('drop-clpc-compat', 'drop-generic-compat', 'drop-smc',
                       'wrong-power-key', 'hardcode-lpm-mhz',
                       'drop-j313-notice', 'spill-other-board'),
        out() + ['--dtc', '{dtc}']),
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
    'hda-nvidia-msi-cap-tests.py': [([], PASS)] + mutations(
        '--mutation', ('drop-nvidia-cap-guard', 'drop-tcsel-cap-guard',
                       'drop-msi-read-fallback'), []),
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
    'g15-cluster-layout-tests.py': [([], PASS), (['--mutations'], PASS)],
    'g15-display-order-tests.py': [([], PASS)],
    'g15-input-error-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS),
                                 (out('--output') + ['--ref', 'ede99b3c1990b4a4a8c045fdf627a2bd0f14446a'], PASS)],
    'g15-maintained-handoff-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'g15-pb-growth-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'g15-probe-init-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'g15-queue-credit-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'g15-retention-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'g15-share-budget-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'g15-stats-drain-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'g15-t6034-profile-tests.py': [([], PASS)],
    'g15-zero-words-tests.py': [([], PASS), (['--mutations'], PASS)],
    'g16-compute-receipt-tests.py': [([], PASS), (['--mutations'], PASS)],
    'g16-late-pb-spare-tests.py': [([], PASS), (['--mutations'], PASS)],
    'g16-sparse-tiles-tests.py': [(out(), PASS)] + mutations(
        '--mutation', ('drop-g16-sparse-tiles', 'drop-tracked-route', 'allow-non-single-page'), out()),
    'g16-submit-refusal-tests.py': [([], PASS)] +
        mutations('--mutation', ('drop-feature', 'always-refuse', 'no-eio-rewrite'), []),
    'g18-submit-refusal-tests.py': [([], PASS)] +
        mutations('--mutation', ('drop-feature', 'drop-install-guard', 'always-refuse',
                                 'no-eio-rewrite', 'drop-sync-rewrite', 'drop-failed-rewrite'), []),
    'g18-retired-stamps-tests.py': [([], PASS)] +
        mutations('--mutation', ('drop-retired-stamps', 'drop-no-query-feature',
                                 'unconditional-no-query-feature', 'drop-no-query-flag',
                                 'drop-nonzero-fallback'), []),
    'g18-userptr-tests.py': [([], PASS)] +
        mutations('--mutation', ('drop-g18-userptr', 'drop-feature-bits',
                                 'drop-cached-guard', 'drop-ro-guard',
                                 'drop-timestamp-guard'), []),
    'g18-per-command-input-syncs-tests.py': [([], PASS)] +
        mutations('--mutation', ('drop-feature', 'drop-foreign-wait',
                                 'drop-input-error-check', 'wrong-bit'), []),
    'g18-cumulative-signals-tests.py': [([], PASS)] +
        mutations('--mutation', ('drop-feature', 'drop-file-admit', 'drop-prepare',
                                 'drop-commit', 'drop-fail', 'drop-scope-walk',
                                 'drop-empty-scope-recheck'), []),
    'g18-exact-prior-barriers-tests.py': [([], PASS)] +
        mutations('--mutation', ('drop-feature', 'drop-prior-check',
                                 'advance-before-push', 'allow-same-batch-prior',
                                 'wrong-bit'), []),
    'g18-ordered-fragment-barriers-tests.py': [([], PASS)] +
        mutations('--mutation', ('drop-fragment-barriers', 'drop-ordered-fragment-barriers',
                                 'drop-ordered-partial-renders', 'drop-command-flag',
                                 'drop-application-flag', 'wrong-flag-bit',
                                 'wrong-feature-bit'), []),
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
    'g18-sparse-tiles-tests.py': [(out(), PASS)] + mutations(
        '--mutation', ('drop-g18-sparse-tiles', 'drop-sparse-tiles-fn', 'drop-tracked-route', 'allow-non-single-page'), out()),
    'asahi-sparse-tile-bind-tests.py': [([], PASS)],
    'g16-vm-share-tests.py': [([], PASS), (['--mutations'], PASS)],
    'g18-client-handoff-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'g18-job-error-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'g18-post-pub-alloc-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    'm5-client-handoff-tests.py': [([], PASS), (['--mutations'], PASS)],
    'g17-telemetry-integration-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('fields', 'range', 'timestamp', 'age', 'delivery',
                                   'quarantine', 'epoch', 'cutoff', 'whole-batch', 'legacy-format', 'read-drain'), out()),
    'g17-admission-deadline-tests.py': [([], PASS)],
    'g17-render-burst-spread-tests.py': [([], PASS)]
        + mutations('--mutation', ('drop-hysteresis', 'drop-spread',
                                   'ignore-overlap', 'ignore-compute-mediated'), []),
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
        + mutations('--mutation', ('no-guard', 'no-finish-enqueue',
                                   'drop-while-borrowed', 'leak-last-borrow'), []),
    'g17-compute-constructor-tests.py': [([], PASS)],
    'g17-compute-reserve-tests.py': [([], PASS)] + mutations(
        '--mutation', ['allocating-bind', 'allocating-graph', 'publication-allocates',
                       'claim-after-provision', 'provision-in-enqueue', 'm5-reset-allocates',
                       'reset-fail-silent', 'closed-provision-ok', 'cold-boot-drops-prepared',
                       'free-returned', 'bind-other-owner', 'kit-needs-qid',
                       'keep-idle', 'return-before-unmap', 'submit-no-reclaim',
                       'reclaim-unbounded', 'kit-kept-bound', 'kit-dropped-for-sibling',
                       'kit-freed-without-queue'], []),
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
                                   'skip_frag_eot_patch', 'skip_key_width_check',
                                   'unmask-gtp4-7', 'skip-gtp4-patch',
                                   'skip-gtp6-mask127', 'single-slot-cache'), []),
    'g17-target-gtp6-size-tests.py': [([], PASS)]
        + mutations('--mutation', ('divisor-24', 'below-macos-floor',
                                   'under-clear-used', 'page-round-used'), []),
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
        + mutations('--mutation', ('restart-after-close', 'guilty-only', 'close-guilty-only'), []),
    'g17-kill-pending-tests.py': [([], PASS)] + mutations('--mutation', ('page-word',), []),
    'g17-kill-route-tests.py': [([], PASS)]
        + mutations('--mutation', ('no-executed-route', 'no-executed-input', 'kill-twice', 'executed-on-m5',
                                   'unsafe-wait', 'guilty-waits-delay', 'no-guilty-input', 'owed-blocks-kill', 'quarantined-idle',
                                   'open-owed-skipped', 'post-latch-swallowed', 'close-pairs-only', 'reserve-fails-pass'), []),
    'g17-compute-inplace-tests.py': [([], PASS)]
        + mutations('--mutation', ('skip-scs-tail-clear', 'skip-mcache-tail-clear',
                                   'skip-unk-f9c-clear', 'skip-g17p-tail-zero',
                                   'revert-to-initialize', 'skip-mcache-slot-reset',
                                   'skip-mcache-slot-update', 'zero-unk-fd4'), []),
    'g17-mcache-table-tests.py': [([], PASS)]
        + mutations('--mutation', ('render-table', 'fragment-writer', 'compute-dropped', 'compute-on-m5',
                                   'class', 'line-end', 'inline-bound', 'kick-bit'), []),
    'g17-m5-direct-compute-tests.py': [([], PASS)]
        + mutations('--mutation', ('no-pre-recovery-drain', 'direct-debits-published',
                                   'scope-allows-reserve'), []),
    'g17-direct-compute-render-prefix-tests.py': [([], PASS)]
        + mutations('--mutation', ('bail-on-render-seen', 'skip-render-prefix',
                                   'ignore-replay-parked', 'drop-active-dec',
                                   'drop-count-on-park',
                                   'zero-seq-render-merge'), []),
    'g17-timestamp-wait-pruning-tests.py': [([], PASS)]
        + mutations('--mutation', ('locked-fence-status', 'unpruned-same-chain',
                                   'unpruned-cross-chain', 'double-probe',
                                   'skip-settled-failure'), []),
    'g17-timestamp-copies-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-render-feature', 'drop-compute-feature',
                                   'drop-copy-fanout', 'wrong-render-end-slot',
                                   'drop-has-outputs-copies', 'allow-misaligned-copy',
                                   'allow-zero-handle-offset'), out()),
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
    'g17-failed-workstate-release-tests.py': [([], PASS)]
        + mutations('--mutation', ('skip-release-owner', 'release-before-remaining-zero',
                                   'skip-error-zero-owner-check', 'skip-fail-unpublished-release'), []),
    'g17-idle-open-compute-vacate-tests.py': [([], PASS)]
        + mutations('--mutation', ('skip-claimed-guard', 'skip-kill-guard',
                                   'skip-channel-error-guard', 'skip-config-guard',
                                   'ignore-vacancy-pending', 'ignore-idle-timeout',
                                   'skip-pressure-vacate', 'skip-idle-open-vacate',
                                   'propagate-ebusy-pressure', 'propagate-ebusy-idle',
                                   'skip-recheck-pressure', 'skip-recheck-idle'), []),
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
    'g17-inline-doorbell-coalesce-tests.py': [([], PASS)]
        + mutations('--mutation', ('drop-guard-drop-flush', 'drop-rt-sched-flush',
                                   'drop-render-fallback-flush',
                                   'drop-compute-fallback-flush',
                                   'drop-compute-err-flush',
                                   'discard-render-fallback-flush-err',
                                   'skip-generation-check',
                                   'clear-mismatched-pending',
                                   'ring-new-before-flush-mismatch',
                                   'drop-lease-before-matching-ring',
                                   'defer-first-command'), []),
    'g17-bounded-early-render-tests.py': [([], PASS)]
        + mutations('--mutation', ('drop-rt-gate', 'drop-budget-cap', 'drop-fallback-stop',
                                   'cap-compute', 'defer-last-inline-head'), []),
    'g17-rt-drain-batch-tests.py': [([], PASS)]
        + mutations('--mutation', ('skip-flush-before-arm-cb',
                                   'skip-flush-before-slow-path',
                                   'skip-flush-on-error',
                                   'ring-every-queued',
                                   'defer-first-queued',
                                   'skip-backlog-before-unlock',
                                   'skip-reap-at-credits',
                                   'skip-try-render-queued-doorbell',
                                   'skip-try-compute-queued-doorbell',
                                   'skip-submit-batch-flush',
                                   'skip-render-direct-nondefer-flush',
                                   'skip-host-only-doorbell-flush',
                                   'skip-prereserve-before-fence'), []),
    'g17-submit-alloc-lock-slim-tests.py': [([], PASS)]
        + mutations('--mutation', ('file-double-mutex-lock',
                                   'file-zero-size-locks',
                                   'rt-scheduled-uses-independent',
                                   'inline-always-spills',
                                   'inline-skip-clear-drop',
                                   'inline-iter-leaks-tail',
                                   'queue-uses-kvvec-deps',
                                   'reap-drops-on-oom'), []),
    'g17-m5-rt-scheduler-tests.py': [([], PASS)]
        + mutations('--mutation', ('drop-wdog-slot-guard', 'drop-deadline-check', 'drop-in-task-guard'), []),
    'g17-direct-stage-prefixes-tests.py': [([], PASS)]
        + mutations('--mutation', ('reject-staged', 'skip-render-tiling',
                                   'skip-tiling-prefix', 'skip-compute-resolve',
                                   'skip-eagain-fallback', 'skip-sibling-merge',
                                   'skip-borrowed-sibling', 'skip-tiling-sibling'), []),
    'g17-m5-governor-stop-tests.py': [(out(), PASS)]
        + mutations('--mutation', ('drop-stop-gate', 'drop-ineligible-restore',
                                   'drop-publish-retry'), out()),
    'g17-highpri-sched-wq-tests.py': [([], PASS)]
        + mutations('--mutation', ('drop-highpri', 'drop-reclaim', 'drop-highpri-flag'), []),
    'g17-feed-burst-tests.py': [([], PASS)]
        + mutations('--mutation', ('no-min-run', 'single-context', 'per-ctx-gap',
                                   'shared-linger', 'short-bound-linger', 'count-subsumed',
                                   'clip-overlap', 'per-ctx-bound'), []),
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
                                   'render-dropped', 'render-several-only', 'own-pair-dropped',
                                   'undrained-promoted'), []),
    'g17-render-depth-tests.py': [([], PASS)]
        + mutations('--mutation', ('global-forgive-64', 'm5-stuck-32'), []),
    'g17-render-submit-fastpath-tests.py': [([], PASS)]
        + mutations('--mutation', ('drop-occupied-set', 'drop-occupied-clear',
                                   'try-acquire-skips-quarantine',
                                   'dep-status-uses-fence-clone',
                                   'status-ignores-terminal',
                                   'programs-always-heap', 'programs-drop-stage-scs'), []),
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
    'g17-reload-tests.py': [([], PASS)] + mutations(
        '--mutation', ('skip-l2', 'double-map', 'allow-reusable', 'allow-ram',
                       'require-l2', 'skip-unwind', 'skip-started', 'lower-live',
                       'lower-retained', 'unsafe-copy', 'skip-withdraw',
                       'busy-live', 'wrong-target', 'auto-target', 'partial-off', 'busy-off', 'auto-off',
                       'skip-detached', 'restore-retained', 'early-id'), []),
    'g17-resource-tests.py': [([], PASS)],
    'g17-shared-pool-tests.py': [([], PASS)],
    'g17-submit-placement-tests.py': [([], PASS)]
        + mutations('--mutation', ('restrict-uniform', 'record-efficiency', 'ignore-first', 'unpin-rt-events'), []),
    'g17-queue-object-charge-tests.py': [([], PASS)] + mutations(
        '--mutation', ['drop-client', 'uncharged-backing', 'none-client', 'uncharged-pages',
                       'root-populate', 'uncharged-compute', 'charged-kit'], []),
    'asahi-idle-vm-reclaim-feature-tests.py': [([], PASS)] + mutations(
        '--mutation', ['drop-g16', 'drop-g17', 'drop-m5', 'report-g15'], []),
    'asahi-held-ceiling-tests.py': [([], PASS)] + mutations(
        '--mutation', ['skip-populate', 'skip-g16-ledger', 'no-unregister',
                       'late-unregister', 'every-bind-looks',
                       'unlocked-look-check', 'refuse', 'mem-pct-refuses'], []),
    'asahi-drop-mappings-cleanup-tests.py': [(out(), PASS)] + mutations(
        '--mutation', ['skip-now-cleanup', 'skip-before-cleanup', 'cleanup-under-lock'], out()),
    'g17-submit-refusal-untouched-tests.py': [([], PASS)] + mutations(
        '--mutation', ['new-installs', 'drop-installs', 'no-errno-map', 'flags-accepted',
                       'not-reported', 'admission-untouched', 'no-failure-fallback',
                       'rebuild-after-admission', 'install-early',
                       'ignore-queued', 'queued-enomem', 'wait-fails-retried'], []),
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
    'pcie-apple-hibernate-tests.py': [([], PASS)]
        + mutations('--mutation', ('drop-pm-ops',
                                   'no-defer-on-s2r-noirq',
                                   'require-fw-resume',
                                   'skip-warm-irq-hw',
                                   'rc-ctl-only',
                                   'block-non-pipe-rst',
                                   'noirq-skip-rc-check',
                                   'noirq-port-failed-no-disconnect',
                                   'noirq-rc-stopped-keep-hib-saved'), []),
    'pcie-apple-storm-guard-tests.py': [([], PASS)]
        + mutations('--mutation', ('skip-gated-count', 'no-stop-flag'), []),
    'pcie-apple-phased-resume-tests.py': [([], PASS)]
        + mutations('--mutation', ('unmask-before-link-up', 'skip-link-up-ack'), []),
    'pcie-apple-pwren-link-tests.py': [([], PASS)]
        + mutations('--mutation', ('drop-boot-trained-gpios',
                                   'wrong-reset-direction',
                                   'drop-aux-phased-guard',
                                   'drop-asis-enoent',
                                   'noirq-hw-teardown',
                                   'drop-wakeup-check',
                                   'pre-commit-pwren-off',
                                   'pwren-before-prepare-regs',
                                   'drop-saved-committed-flag',
                                   'bad-smc-key-base',
                                   'restore-perst-high-while-unpowered',
                                   'pre-commit-port-quiesce',
                                   'quiesce-after-perst',
                                   'wrong-s2r-pme-turn-off-offset',
                                   'wrong-t8152-pme-turn-off-offset',
                                   'wrong-pme-turn-off-offset',
                                   'drop-t8103-s2r-noirq',
                                   'drop-t8112-s2r-noirq'), []),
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
                                   'init-sentinel', 'init-wall-sentinel'), out()),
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
    't6031-pmp-agx-tests.py': [(out('--output'), PASS), (out('--output') + ['--mutations'], PASS)],
    't6034-display-tests.py': [(['--dtc', '{dtc}'], PASS)],
    't6040-calibration-tests.py': [([], PASS)],
    # 403bd959de38 skips GP PCIe save/stop/restore when apcie_sys_gp is auto-clock-gated (ACTUAL 4).
    't6041-sleep-apcie-auto-tests.py': [([], PASS),
                                        (['--ref', '403bd959de3818734301c445d1b524a853caa348'], KILL)]
        + mutations('--mutation', ('no-save-wake', 'no-clk-wake', 'no-clear-poll',
                                   'wrong-order', 'wake-gp-order', 'forget-auto'), []),
    't604x-cpu-order-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS)],
    't604x-uart0-pd-dt-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS)]
        + mutations('--mutation', ('drop-serial0-pd', 'disable-ps-uart0'),
                    out('--output') + ['--dtc', '{dtc}']),
    't6050-dp-tunnel-dt-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS)],
    't6050-combo-join-tests.py': [([], PASS)],
    't6050-combo-usb2-role-tests.py': [([], PASS)]
        + mutations('--mutation', ('drop-usb2-mode-restart', 'drop-reset-restart',
                                   'drop-device-rollback', 'restart-dp2'), []),
    't6050-pmu-rtc-dt-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS)]
        + mutations('--mutation', ('smc-alarm-overlap', 'drop-pmu-irq', 'drop-rtc-aliases'),
                    out('--output') + ['--dtc', '{dtc}']),
    't6000-j316s-sleep-dt-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS)]
        + mutations('--mutation', ('drop-sleep-status', 'drop-pinctrl-skip', 'drop-hpm-ssps',
                                   'drop-edac-wake-latched', 'drop-edac-event-logs'),
                    out('--output') + ['--dtc', '{dtc}']),
    't8112-j473-sleep-dt-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS)]
        + mutations('--mutation', ('drop-wake-reasons', 'drop-sleep-ssps', 'wrong-wake-bit',
                                   'drop-sleep-tested', 'drop-pcie-axi2af', 'drop-pmp-dart-dapf'),
                    out('--output') + ['--dtc', '{dtc}']),
    't8132-air-pmp-dt-tests.py': [(['--dtc', '{dtc}'], PASS)]
        + mutations('--mutation', ('disable-pmp', 'disable-dcp', 'disable-request'),
                    ['--dtc', '{dtc}']),
    't8132-apcie-sleep-tests.py': [([], PASS)],
    't8132-display-gate-tests.py': [([], PASS)],
    't8132-sleep-refuse-tests.py': [([], PASS)],
    'tipd-charger-veto-tests.py': [([], PASS)]
        + mutations('--mutation', ('role-ignored', 'connection-ignored', 'never-vetoes',
                                   'drvdata-unchecked', 'property-ignored', 'not-registered',
                                   'dt-missing', 'fw27-dropped', 'j413-dt-missing',
                                   'j413-fw27-dropped', 'j815-dt-missing', 'j813-dt-missing',
                                   'sn-binding-missing', 'sn-ready-dropped', 'j314c-dt-missing',
                                   'j316c-dt-missing'), []),
    'sleep-s2idle-fallback-tests.py': [([], PASS)]
        + mutations('--mutation', ('drop-fallback', 'drop-no-platform',
                                   'fallback-any-error', 'drop-precheck-priority'), []),
    # A deep sleep that a driver vetoes before it starts goes to s2idle instead.
    'sleep-deep-veto-tests.py': [([], PASS)]
        + mutations('--mutation', ('core-ignores-veto', 'drivers-ignored',
                                   'enclave-missing-ignored', 'sep-gate-ignored',
                                   'cold-restore-keeps-enclave', 'acio-silent',
                                   'gates-sep-any-node', 'gates-sep-leaks', 'sep-gated-unset',
                                   't6041-drivers-ignored', 't6041-enclave-ignored',
                                   'pmp-error-ignored', 'pmp-stopped-ignored',
                                   'gp-tables-ignored', 't6030-gp-unset', 't6031-gp-unset'), []),
    # A board whose ADT can't give the power-word lists keeps the driver; only deep sleep goes.
    'sleep-adt-unread-tests.py': [([], PASS)]
        + mutations('--mutation', ('unread-fails-probe', 'deep-still-offered', 'unread-silent',
                                   'empty-list-kept'), []),
    't8132-usb4-policy-tests.py': [(out('--output') + ['--dtc', '{dtc}'], PASS)],
    't8132-v27-tunnel-tests.py': [([], PASS)],
    't8132-v27-connect-tests.py': [([], PASS)],
    'dock-display-replug-tests.py': [([], PASS)],
    'tb-cio-sleep-tests.py': [(out('--output'), PASS)],
    'tb-ctl-match-tests.py': [([], PASS)],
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
    ('asahi-mmu-reclaim-order', ROOT / 'drivers/gpu/drm/asahi/mmu/tests',
     ['python3', '-I', '-B', 'reclaim_order.py']),
    ('asahi-mmu-tlbi-merge', ROOT / 'drivers/gpu/drm/asahi/mmu/tests',
     ['python3', '-I', '-B', 'tlbi_merge.py']),
    ('apple-afkv2-gcc', GPU / 'apple-afkv2', ['sh', 'run-afkv2-tests.sh']),
    ('asahi-g15-fence-drain', GPU / 'asahi-g15', ['python3', '-I', '-B', 'fence_drain_tests.py']),
    ('apple-afkv2-clang', GPU / 'apple-afkv2', ['sh', 'run-afkv2-tests.sh']),
    ('t8140-external-bw', GPU, ['python3', '-I', '-B', 'test_t8140_external_bw.py']),
    # The AVE encoder's own harnesses: the production command, session and
    # recovery code built against host boundaries.
    ('ave-host', AVE_TESTS, ['python3', '-I', '-B', 'run.py', '--build', '{out}']),
    ('ave-recovery', AVE_TESTS, ['python3', '-I', '-B', 'run-recovery.py']),
    # This revision keeps every session stopped beside a running one.
    ('ave-recovery-old', AVE_TESTS, ['python3', '-I', '-B', 'run-recovery.py',
                                     '--ref', '2fd49a614f3deeb465e3a1378f963e476d52774c'], KILL),
    # fwabi: firmware tables generated from facts files must equal the hand tables.
    ('fwabi-ane-gen', FWABI, ['python3', '-I', '-B', 'ane-fw-gen-tests.py']),
    ('fwabi-ane-gen-flip-pin', FWABI, ['python3', '-I', '-B', 'ane-fw-gen-tests.py', '--mutation', 'flip-pin'], KILL),
    ('fwabi-ane-gen-drop-ce-env', FWABI, ['python3', '-I', '-B', 'ane-fw-gen-tests.py', '--mutation', 'drop-ce-env'], KILL),
    ('fwabi-ane-gen-data-size', FWABI, ['python3', '-I', '-B', 'ane-fw-gen-tests.py', '--mutation', 'data-size'], KILL),
    ('fwabi-ane-gen-text-dva', FWABI, ['python3', '-I', '-B', 'ane-fw-gen-tests.py', '--mutation', 'text-dva'], KILL),
    ('fwabi-ane-gen-flip-alt-pin', FWABI, ['python3', '-I', '-B', 'ane-fw-gen-tests.py', '--mutation', 'flip-alt-pin'], KILL),
    ('fwabi-ane-gen-drop-alt', FWABI, ['python3', '-I', '-B', 'ane-fw-gen-tests.py', '--mutation', 'drop-alt'], KILL),
    ('fwabi-ane-preload', FWABI, ['python3', '-I', '-B', 'ane-preload-gen-tests.py']),
    ('fwabi-ane-preload-flip-digest', FWABI, ['python3', '-I', '-B', 'ane-preload-gen-tests.py', '--mutation', 'flip-digest'], KILL),
    ('fwabi-ane-preload-text-zero-short', FWABI, ['python3', '-I', '-B', 'ane-preload-gen-tests.py', '--mutation', 'text-zero-short'], KILL),
    ('fwabi-ane-preload-patchbay-long', FWABI, ['python3', '-I', '-B', 'ane-preload-gen-tests.py', '--mutation', 'patchbay-long'], KILL),
    ('fwabi-ane-preload-data-zero-moved', FWABI, ['python3', '-I', '-B', 'ane-preload-gen-tests.py', '--mutation', 'data-zero-moved'], KILL),
    ('fwabi-ave-gen', FWABI, ['python3', '-I', '-B', 'ave-fw-gen-tests.py']),
    ('fwabi-ave-gen-flip-crc', FWABI, ['python3', '-I', '-B', 'ave-fw-gen-tests.py', '--mutation', 'flip-crc'], KILL),
    ('fwabi-ave-gen-text-size', FWABI, ['python3', '-I', '-B', 'ave-fw-gen-tests.py', '--mutation', 'text-size'], KILL),
    ('fwabi-ave-gen-data-size', FWABI, ['python3', '-I', '-B', 'ave-fw-gen-tests.py', '--mutation', 'data-size'], KILL),
    ('fwabi-ave-gen-rename-build', FWABI, ['python3', '-I', '-B', 'ave-fw-gen-tests.py', '--mutation', 'rename-build'], KILL),
    ('fwabi-ave-gen-missing-row', FWABI, ['python3', '-I', '-B', 'ave-fw-gen-tests.py', '--mutation', 'missing-row'], KILL),
    ('fwabi-ave-gen-commented-row', FWABI, ['python3', '-I', '-B', 'ave-fw-gen-tests.py', '--mutation', 'commented-row'], KILL),
    ('fwabi-ave-gen-literal-crc', FWABI, ['python3', '-I', '-B', 'ave-fw-gen-tests.py', '--mutation', 'literal-crc'], KILL),
    ('fwabi-ave-gen-missing-size', FWABI, ['python3', '-I', '-B', 'ave-fw-gen-tests.py', '--mutation', 'missing-size'], KILL),
    ('fwabi-ave-gen-size-selected', FWABI, ['python3', '-I', '-B', 'ave-fw-gen-tests.py', '--mutation', 'size-selected'], KILL),
    ('fwabi-ave-gen-conflicting-crc', FWABI, ['python3', '-I', '-B', 'ave-fw-gen-tests.py', '--mutation', 'conflicting-crc'], KILL),
    ('fwabi-ave-gen-missing-zero', FWABI, ['python3', '-I', '-B', 'ave-fw-gen-tests.py', '--mutation', 'missing-zero'], KILL),
    ('fwabi-mt7932-config', FWABI, ['python3', '-I', '-B', 'mt7932-config-gen-tests.py']),
    ('fwabi-mt7932-config-old', FWABI, ['python3', '-I', '-B', 'mt7932-config-gen-tests.py', '--mutation', 'old'], KILL),
    ('fwabi-mt7932-config-new', FWABI, ['python3', '-I', '-B', 'mt7932-config-gen-tests.py', '--mutation', 'new'], KILL),
    ('fwabi-mt7932-config-early', FWABI, ['python3', '-I', '-B', 'mt7932-config-gen-tests.py', '--mutation', 'early'], KILL),
    ('fwabi-mt7932-config-extra', FWABI, ['python3', '-I', '-B', 'mt7932-config-gen-tests.py', '--mutation', 'extra'], KILL),
    ('fwabi-mt7932-config-stride', FWABI, ['python3', '-I', '-B', 'mt7932-config-gen-tests.py', '--mutation', 'stride'], KILL),
    ('fwabi-mt7932-config-header', FWABI, ['python3', '-I', '-B', 'mt7932-config-gen-tests.py', '--mutation', 'header'], KILL),
    ('fwabi-mt7932-config-offset', FWABI, ['python3', '-I', '-B', 'mt7932-config-gen-tests.py', '--mutation', 'offset'], KILL),
    ('fwabi-mt7932-config-bypass', FWABI, ['python3', '-I', '-B', 'mt7932-config-gen-tests.py', '--mutation', 'bypass'], KILL),
    ('fwabi-mt7932-config-missing', FWABI, ['python3', '-I', '-B', 'mt7932-config-gen-tests.py', '--mutation', 'missing'], KILL),
    ('fwabi-mt7932-config-future', FWABI, ['python3', '-I', '-B', 'mt7932-config-gen-tests.py', '--mutation', 'future'], KILL),
    ('fwabi-isp-gen', FWABI, ['python3', '-I', '-B', 'isp-fw-gen-tests.py']),
    ('fwabi-isp-gen-fact-opcode', FWABI, ['python3', '-I', '-B', 'isp-fw-gen-tests.py', '--mutation', 'fact-opcode'], KILL),
    ('fwabi-isp-gen-fact-size', FWABI, ['python3', '-I', '-B', 'isp-fw-gen-tests.py', '--mutation', 'fact-size'], KILL),
    ('fwabi-isp-gen-fact-old-size', FWABI, ['python3', '-I', '-B', 'isp-fw-gen-tests.py', '--mutation', 'fact-old-size'], KILL),
    ('fwabi-isp-gen-driver-opcode', FWABI, ['python3', '-I', '-B', 'isp-fw-gen-tests.py', '--mutation', 'driver-opcode'], KILL),
    ('fwabi-isp-gen-known-difference', FWABI, ['python3', '-I', '-B', 'isp-fw-gen-tests.py', '--mutation', 'known-difference'], KILL),
    ('fwabi-isp-gen-struct-size', FWABI, ['python3', '-I', '-B', 'isp-fw-gen-tests.py', '--mutation', 'struct-size'], KILL),
    ('fwabi-isp-gen-switch-later', FWABI, ['python3', '-I', '-B', 'isp-fw-gen-tests.py', '--mutation', 'switch-later'], KILL),
    ('fwabi-isp-gen-version-map', FWABI, ['python3', '-I', '-B', 'isp-fw-gen-tests.py', '--mutation', 'version-map'], KILL),
    ('fwabi-dcp-gen', FWABI, ['python3', '-I', '-B', 'dcp-fw-gen-tests.py']),
    ('fwabi-dcp-gen-drop-used', FWABI, ['python3', '-I', '-B', 'dcp-fw-gen-tests.py', '--mutation', 'drop-used'], KILL),
    ('fwabi-dcp-gen-renumber', FWABI, ['python3', '-I', '-B', 'dcp-fw-gen-tests.py', '--mutation', 'renumber'], KILL),
    ('fwabi-dcp-gen-shape-shift', FWABI, ['python3', '-I', '-B', 'dcp-fw-gen-tests.py', '--mutation', 'shape-shift'], KILL),
    ('fwabi-dcp-gen-label-swap', FWABI, ['python3', '-I', '-B', 'dcp-fw-gen-tests.py', '--mutation', 'label-swap'], KILL),
    ('fwabi-dcp-gen-label-release', FWABI,
     ['python3', '-I', '-B', 'dcp-fw-gen-tests.py', '--mutation', 'label-release'], KILL),
    ('fwabi-dcp-push-sizes', FWABI, ['python3', '-I', '-B', 'dcp-push-sizes-tests.py']),
    ('fwabi-dcp-push-sizes-fact-size', FWABI, ['python3', '-I', '-B', 'dcp-push-sizes-tests.py', '--mutation', 'fact-size'], KILL),
    ('fwabi-dcp-push-sizes-unmapped', FWABI, ['python3', '-I', '-B', 'dcp-push-sizes-tests.py', '--mutation', 'unmapped'], KILL),
    ('fwabi-dcp-push-sizes-drop-record', FWABI, ['python3', '-I', '-B', 'dcp-push-sizes-tests.py', '--mutation', 'drop-record'], KILL),
    ('fwabi-dcp-push-sizes-drop-function', FWABI, ['python3', '-I', '-B', 'dcp-push-sizes-tests.py', '--mutation', 'drop-function'], KILL),
    ('fwabi-dcp-push-sizes-no-peer', FWABI, ['python3', '-I', '-B', 'dcp-push-sizes-tests.py', '--mutation', 'no-peer'], KILL),
    ('fwabi-dcp-push-sizes-file-scope-tag', FWABI, ['python3', '-I', '-B', 'dcp-push-sizes-tests.py', '--mutation', 'file-scope-tag'], KILL),
    ('fwabi-dcp-push-sizes-no-tag-table', FWABI, ['python3', '-I', '-B', 'dcp-push-sizes-tests.py', '--mutation', 'no-tag-table'], KILL),
    ('fwabi-dcp-push-sizes-no-fill', FWABI, ['python3', '-I', '-B', 'dcp-push-sizes-tests.py', '--mutation', 'no-fill'], KILL),
    ('fwabi-dcp-push-sizes-peer-args', FWABI, ['python3', '-I', '-B', 'dcp-push-sizes-tests.py', '--mutation', 'peer-args'], KILL),
    ('fwabi-dcp-push-sizes-clone-names', FWABI, ['python3', '-I', '-B', 'dcp-push-sizes-tests.py', '--mutation', 'clone-names'], KILL),
    ('fwabi-dcp-push-sizes-map-literals', FWABI, ['python3', '-I', '-B', 'dcp-push-sizes-tests.py', '--mutation', 'map-literals'], KILL),
    ('fwabi-mt7932-join', FWABI, ['python3', '-I', '-B', 'mt7932-join-gen-tests.py']),
    ('fwabi-mt7932-join-missing', FWABI, ['python3', '-I', '-B', 'mt7932-join-gen-tests.py', '--mutation', 'missing'], KILL),
    ('fwabi-mt7932-join-conflict', FWABI, ['python3', '-I', '-B', 'mt7932-join-gen-tests.py', '--mutation', 'conflict'], KILL),
    ('fwabi-mt7932-join-crc', FWABI, ['python3', '-I', '-B', 'mt7932-join-gen-tests.py', '--mutation', 'crc'], KILL),
    ('fwabi-mt7932-join-size', FWABI, ['python3', '-I', '-B', 'mt7932-join-gen-tests.py', '--mutation', 'size'], KILL),
    ('fwabi-mt7932-join-base', FWABI, ['python3', '-I', '-B', 'mt7932-join-gen-tests.py', '--mutation', 'base'], KILL),
    ('fwabi-mt7932-join-extra', FWABI, ['python3', '-I', '-B', 'mt7932-join-gen-tests.py', '--mutation', 'extra'], KILL),
    ('fwabi-pmp-window', FWABI, ['python3', '-I', '-B', 'pmp-window-check-tests.py']),
    ('fwabi-pmp-window-base-size', FWABI, ['python3', '-I', '-B', 'pmp-window-check-tests.py', '--mutation', 'base-size'], KILL),
    ('fwabi-pmp-window-fixed-size', FWABI, ['python3', '-I', '-B', 'pmp-window-check-tests.py', '--mutation', 'fixed-size'], KILL),
    ('fwabi-pmp-window-fixed-source', FWABI, ['python3', '-I', '-B', 'pmp-window-check-tests.py', '--mutation', 'fixed-source'], KILL),
    ('fwabi-pmp-window-fixed-move', FWABI, ['python3', '-I', '-B', 'pmp-window-check-tests.py', '--mutation', 'fixed-move'], KILL),
    ('fwabi-pmp-window-pro-start', FWABI, ['python3', '-I', '-B', 'pmp-window-check-tests.py', '--mutation', 'pro-start'], KILL),
    ('fwabi-pmp-window-pro-fixed', FWABI, ['python3', '-I', '-B', 'pmp-window-check-tests.py', '--mutation', 'pro-fixed'], KILL),
    ('fwabi-pmp-window-header', FWABI, ['python3', '-I', '-B', 'pmp-window-check-tests.py', '--mutation', 'header'], KILL),
    ('fwabi-pmp-window-ignore', FWABI, ['python3', '-I', '-B', 'pmp-window-check-tests.py', '--mutation', 'ignore'], KILL),
    ('fwabi-pmp-window-bypass', FWABI, ['python3', '-I', '-B', 'pmp-window-check-tests.py', '--mutation', 'bypass'], KILL),
    ('fwabi-pmp-window-dt-order', FWABI, ['python3', '-I', '-B', 'pmp-window-check-tests.py', '--mutation', 'dt-order'], KILL),
    ('fwabi-pmp-window-compatible', FWABI, ['python3', '-I', '-B', 'pmp-window-check-tests.py', '--mutation', 'compatible'], KILL),
    ('fwabi-pmp-window-static-dt', FWABI, ['python3', '-I', '-B', 'pmp-window-check-tests.py', '--mutation', 'static-dt'], KILL),
    ('fwabi-pmp-window-update', FWABI, ['python3', '-I', '-B', 'pmp-window-check-tests.py', '--mutation', 'update'], KILL),
    ('fwabi-pmp-window-missing', FWABI, ['python3', '-I', '-B', 'pmp-window-check-tests.py', '--mutation', 'missing'], KILL),
    ('fwabi-inventory', FWABI, ['python3', '-I', '-B', 'inventory-tests.py']),
    # fwabi: the ANE staged-loader image pins equal the facts computed from the 13.5 restore image.
    ('fwabi-ane-pin', FWABI, ['python3', '-I', '-B', 'ane-pin-check-tests.py']),
    ('fwabi-ane-pin-sha-byte', FWABI, ['python3', '-I', '-B', 'ane-pin-check-tests.py', '--mutation', 'sha-byte'], KILL),
    ('fwabi-ane-pin-seg-size', FWABI, ['python3', '-I', '-B', 'ane-pin-check-tests.py', '--mutation', 'seg-size'], KILL),
    ('fwabi-ane-pin-rtk', FWABI, ['python3', '-I', '-B', 'ane-pin-check-tests.py', '--mutation', 'rtk'], KILL),
    ('fwabi-ane-pin-tunables', FWABI, ['python3', '-I', '-B', 'ane-pin-check-tests.py', '--mutation', 'tunables'], KILL),
    ('fwabi-ane-pin-ncmds', FWABI, ['python3', '-I', '-B', 'ane-pin-check-tests.py', '--mutation', 'ncmds'], KILL),
    ('fwabi-ane-pin-expression', FWABI, ['python3', '-I', '-B', 'ane-pin-check-tests.py', '--mutation', 'expression'], KILL),
    ('fwabi-ane-pin-no-row', FWABI, ['python3', '-I', '-B', 'ane-pin-check-tests.py', '--mutation', 'no-row'], KILL),
    # fwabi: the sleep profiles' power-state lists equal the PMGR power-controllers of the device tree.
    ('fwabi-gpu-regslot', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py']),
    ('fwabi-gpu-regslot-hand-size', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'hand-size'], KILL),
    ('fwabi-gpu-regslot-hand-drop', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'hand-drop'], KILL),
    ('fwabi-gpu-regslot-hand-relative', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'hand-relative'], KILL),
    ('fwabi-gpu-regslot-hand-extra', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'hand-extra'], KILL),
    ('fwabi-gpu-regslot-hand-expression', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'hand-expression'], KILL),
    ('fwabi-gpu-regslot-fact-offset', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'fact-offset'], KILL),
    ('fwabi-gpu-regslot-phys-temperature', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'phys-temperature'], KILL),
    ('fwabi-gpu-regslot-phys-base', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'phys-base'], KILL),
    ('fwabi-gpu-regslot-phys-g13x-temperature', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'phys-g13x-temperature'], KILL),
    ('fwabi-gpu-regslot-g13x-mcc-count', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'g13x-mcc-count'], KILL),
    ('fwabi-gpu-regslot-phys-size', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'phys-size'], KILL),
    ('fwabi-gpu-regslot-phys-extra', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'phys-extra'], KILL),
    ('fwabi-gpu-regslot-host-move', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'host-move'], KILL),
    ('fwabi-gpu-regslot-fact-window', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'fact-window'], KILL),
    ('fwabi-gpu-regslot-phys-drop', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'phys-drop'], KILL),
    ('fwabi-gpu-regslot-phys-relative', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'phys-relative'], KILL),
    ('fwabi-gpu-regslot-host-unmap', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'host-unmap'], KILL),
    ('fwabi-gpu-regslot-sgx-unmap', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'sgx-unmap'], KILL),
    ('fwabi-gpu-regslot-mcc-count', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'mcc-count'], KILL),
    ('fwabi-gpu-regslot-mcc-mask', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'mcc-mask'], KILL),
    ('fwabi-gpu-regslot-mcc-unbound', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'mcc-unbound'], KILL),
    ('fwabi-gpu-regslot-mcc-window', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'mcc-window'], KILL),
    ('fwabi-gpu-regslot-mcc-duplicate', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'mcc-duplicate'], KILL),
    ('fwabi-gpu-regslot-host-extra-window', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'host-extra-window'], KILL),
    ('fwabi-gpu-regslot-g13g-select', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'g13g-select'], KILL),
    ('fwabi-gpu-regslot-g14g-select', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'g14g-select'], KILL),
    ('fwabi-gpu-regslot-aic-drop', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'aic-drop'], KILL),
    ('fwabi-gpu-regslot-aic-move', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'aic-move'], KILL),
    ('fwabi-gpu-regslot-aic-size', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'aic-size'], KILL),
    ('fwabi-gpu-regslot-aic-install', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'aic-install'], KILL),
    ('fwabi-gpu-regslot-aic-unmap', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'aic-unmap'], KILL),
    ('fwabi-gpu-regslot-aic-extra', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'aic-extra'], KILL),
    ('fwabi-gpu-regslot-dual-die-missing', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'dual-die-missing'], KILL),
    ('fwabi-gpu-regslot-dual-die-stride', FWABI, ['python3', '-I', '-B', 'gpu-regslot-check-tests.py', '--mutation', 'dual-die-stride'], KILL),
    ('fwabi-sleep-dt', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py']),
    ('fwabi-sleep-dt-drop-word', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'drop-word'], KILL),
    ('fwabi-sleep-dt-repeat-word', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'repeat-word'], KILL),
    ('fwabi-sleep-dt-expression', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'expression'], KILL),
    ('fwabi-sleep-dt-add-node', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'add-node'], KILL),
    ('fwabi-sleep-dt-child-node', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'child-node'], KILL),
    ('fwabi-sleep-dt-renamed-reg', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'renamed-reg'], KILL),
    ('fwabi-sleep-dt-named-value', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'named-value'], KILL),
    ('fwabi-sleep-dt-m3-named-value', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'm3-named-value'], KILL),
    ('fwabi-sleep-dt-m3-value-word', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'm3-value-word'], KILL),
    ('fwabi-sleep-dt-m2-base', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'm2-base'], KILL),
    ('fwabi-sleep-dt-m2-stride', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'm2-stride'], KILL),
    ('fwabi-sleep-dt-m2-count', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'm2-count'], KILL),
    ('fwabi-sleep-dt-m2-pro', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'm2-pro'], KILL),
    ('fwabi-sleep-dt-m2-max', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'm2-max'], KILL),
    ('fwabi-sleep-dt-m2-spacing', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'm2-spacing'], KILL),
    ('fwabi-sleep-dt-m2-controller', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'm2-controller'], KILL),
    ('fwabi-sleep-dt-m2-extra', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'm2-extra'], KILL),
    ('fwabi-sleep-dt-m2-plane', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'm2-plane'], KILL),
    ('fwabi-sleep-dt-m2-bank', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'm2-bank'], KILL),
    ('fwabi-sleep-dt-nco-count', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'nco-count'], KILL),
    ('fwabi-sleep-dt-nco-bit', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'nco-bit'], KILL),
    ('fwabi-sleep-dt-nco-step', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'nco-step'], KILL),
    ('fwabi-sleep-dt-nco-enable', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'nco-enable'], KILL),
    ('fwabi-sleep-dt-nco-reg', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'nco-reg'], KILL),
    ('fwabi-sleep-dt-nco-short', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'nco-short'], KILL),
    ('fwabi-sleep-dt-nco-node', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'nco-node'], KILL),
    ('fwabi-sleep-dt-nco-driver', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'nco-driver'], KILL),
    ('fwabi-sleep-dt-named-instance', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'named-instance'], KILL),
    ('fwabi-sleep-dt-named-missing', FWABI, ['python3', '-I', '-B', 'sleep-dt-check-tests.py', '--mutation', 'named-missing'], KILL),
    ('fwabi-sleep-adt', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py']),
    ('fwabi-sleep-adt-drop-word', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'drop-word'], KILL),
    ('fwabi-sleep-adt-repeat-word', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'repeat-word'], KILL),
    ('fwabi-sleep-adt-adt-word', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'adt-word'], KILL),
    ('fwabi-sleep-adt-other-pmgr', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'other-pmgr'], KILL),
    ('fwabi-sleep-adt-named-define', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'named-define'], KILL),
    ('fwabi-sleep-adt-named-east-word', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'named-east-word'], KILL),
    ('fwabi-sleep-adt-named-gpu-reg', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'named-gpu-reg'], KILL),
    ('fwabi-sleep-adt-named-adt-word', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'named-adt-word'], KILL),
    ('fwabi-sleep-adt-named-board', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'named-board'], KILL),
    ('fwabi-sleep-adt-m3-gpu-word', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'm3-gpu-word'], KILL),
    ('fwabi-sleep-adt-m3-gpu-prefix', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'm3-gpu-prefix'], KILL),
    ('fwabi-sleep-adt-t6040-slots', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6040-slots'], KILL),
    ('fwabi-sleep-adt-t6040-atc', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6040-atc'], KILL),
    ('fwabi-sleep-adt-t6040-first', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6040-first'], KILL),
    ('fwabi-sleep-adt-t6040-common', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6040-common'], KILL),
    ('fwabi-sleep-adt-t6040-row', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6040-row'], KILL),
    ('fwabi-sleep-adt-t6040-wake-id', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6040-wake-id'], KILL),
    ('fwabi-sleep-adt-t6040-wake-mask', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6040-wake-mask'], KILL),
    ('fwabi-sleep-adt-t6040-wake-width', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6040-wake-width'], KILL),
    ('fwabi-sleep-adt-t6040-drop', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6040-drop'], KILL),
    ('fwabi-sleep-adt-t6040-sio', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6040-sio'], KILL),
    ('fwabi-sleep-adt-t6040-block', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6040-block'], KILL),
    ('fwabi-sleep-adt-adt-table', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'adt-table'], KILL),
    ('fwabi-sleep-adt-adt-flag', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'adt-flag'], KILL),
    ('fwabi-sleep-adt-adt-empty', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'adt-empty'], KILL),
    ('fwabi-sleep-adt-adt-new', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'adt-new'], KILL),
    ('fwabi-sleep-adt-adt-missing', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'adt-missing'], KILL),
    ('fwabi-sleep-adt-adt-pmgr', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'adt-pmgr'], KILL),
    ('fwabi-sleep-adt-adt-repeat', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'adt-repeat'], KILL),
    ('fwabi-sleep-adt-words-drop', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'words-drop'], KILL),
    ('fwabi-sleep-adt-words-repeat', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'words-repeat'], KILL),
    ('fwabi-sleep-adt-words-extra', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'words-extra'], KILL),
    ('fwabi-sleep-adt-t6050-drop', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6050-drop'], KILL),
    ('fwabi-sleep-adt-t6050-block', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6050-block'], KILL),
    ('fwabi-sleep-adt-t6050-no-ps', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6050-no-ps'], KILL),
    ('fwabi-sleep-adt-t6050-macro', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6050-macro'], KILL),
    ('fwabi-sleep-adt-t6050-core', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6050-core'], KILL),
    ('fwabi-sleep-adt-words-adt', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'words-adt'], KILL),
    ('fwabi-sleep-adt-words-known', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'words-known'], KILL),
    ('fwabi-sleep-adt-words-board', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 'words-board'], KILL),
    ('fwabi-sleep-adt-t6020-omit', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6020-omit'], KILL),
    ('fwabi-sleep-adt-t6020-duplicate', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6020-duplicate'], KILL),
    ('fwabi-sleep-adt-t6020-offset', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6020-offset'], KILL),
    ('fwabi-sleep-adt-t6020-block', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6020-block'], KILL),
    ('fwabi-sleep-adt-t6020-expression', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6020-expression'], KILL),
    ('fwabi-sleep-adt-t6020-adt', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6020-adt'], KILL),
    ('fwabi-sleep-adt-t6020-missing', FWABI, ['python3', '-I', '-B', 'sleep-adt-check-tests.py', '--mutation', 't6020-missing'], KILL),
    ('fwabi-facts-update', FWABI, ['python3', '-I', '-B', 'facts-update-tests.py']),
    ('fwabi-facts-update-overwrite', FWABI, ['python3', '-I', '-B', 'facts-update-tests.py', '--mutation', 'overwrite'], KILL),
    ('fwabi-facts-update-duplicate', FWABI, ['python3', '-I', '-B', 'facts-update-tests.py', '--mutation', 'duplicate'], KILL),
    ('fwabi-facts-update-case', FWABI, ['python3', '-I', '-B', 'facts-update-tests.py', '--mutation', 'case'], KILL),
    ('fwabi-facts-update-soc-group', FWABI, ['python3', '-I', '-B', 'facts-update-tests.py', '--mutation', 'soc-group'], KILL),
    ('fwabi-gpu-gen', FWABI, ['python3', '-I', '-B', 'gpu-fw-gen-tests.py']),
    ('fwabi-gpu-gen-policy-size', FWABI, ['python3', '-I', '-B', 'gpu-fw-gen-tests.py', '--mutation', 'policy-size'], KILL),
    ('fwabi-gpu-gen-flip-word', FWABI, ['python3', '-I', '-B', 'gpu-fw-gen-tests.py', '--mutation', 'flip-word'], KILL),
    ('fwabi-gpu-gen-secondary-kind', FWABI, ['python3', '-I', '-B', 'gpu-fw-gen-tests.py', '--mutation', 'secondary-kind'], KILL),
    ('fwabi-gpu-gen-struct-size', FWABI, ['python3', '-I', '-B', 'gpu-fw-gen-tests.py', '--mutation', 'struct-size'], KILL),
    ('fwabi-gpu-gen-drop-entry', FWABI, ['python3', '-I', '-B', 'gpu-fw-gen-tests.py', '--mutation', 'drop-entry'], KILL),
    ('fwabi-gpu-gen-g17p-region-c', FWABI, ['python3', '-I', '-B', 'gpu-fw-gen-tests.py', '--mutation', 'g17p-region-c'], KILL),
    ('fwabi-gpu-gen-g17p-policy-under', FWABI, ['python3', '-I', '-B', 'gpu-fw-gen-tests.py', '--mutation', 'g17p-policy-under'], KILL),
    ('fwabi-gpu-gen-flip-g15-word', FWABI, ['python3', '-I', '-B', 'gpu-fw-gen-tests.py', '--mutation', 'flip-g15-word'], KILL),
    ('fwabi-gpu-gen-g15c-as-g15s', FWABI, ['python3', '-I', '-B', 'gpu-fw-gen-tests.py', '--mutation', 'g15c-as-g15s'], KILL),
    ('fwabi-gpu-cluster', FWABI, ['python3', '-I', '-B', 'gpu-cluster-check-tests.py']),
    ('fwabi-gpu-cluster-src-offset', FWABI, ['python3', '-I', '-B', 'gpu-cluster-check-tests.py', '--mutation', 'src-offset'], KILL),
    ('fwabi-gpu-cluster-src-size', FWABI, ['python3', '-I', '-B', 'gpu-cluster-check-tests.py', '--mutation', 'src-size'], KILL),
    ('fwabi-gpu-cluster-src-fwctl', FWABI, ['python3', '-I', '-B', 'gpu-cluster-check-tests.py', '--mutation', 'src-fwctl'], KILL),
    ('fwabi-gpu-cluster-src-ring', FWABI, ['python3', '-I', '-B', 'gpu-cluster-check-tests.py', '--mutation', 'src-ring'], KILL),
    ('fwabi-gpu-cluster-src-missing', FWABI, ['python3', '-I', '-B', 'gpu-cluster-check-tests.py', '--mutation', 'src-missing'], KILL),
    ('fwabi-gpu-cluster-src-page', FWABI, ['python3', '-I', '-B', 'gpu-cluster-check-tests.py', '--mutation', 'src-page'], KILL),
    ('fwabi-gpu-cluster-src-align', FWABI, ['python3', '-I', '-B', 'gpu-cluster-check-tests.py', '--mutation', 'src-align'], KILL),
    ('fwabi-gpu-cluster-src-order', FWABI, ['python3', '-I', '-B', 'gpu-cluster-check-tests.py', '--mutation', 'src-order'], KILL),
    ('fwabi-gpu-cluster-src-role-set', FWABI, ['python3', '-I', '-B', 'gpu-cluster-check-tests.py', '--mutation', 'src-role-set'], KILL),
    ('fwabi-gpu-cluster-src-loop', FWABI, ['python3', '-I', '-B', 'gpu-cluster-check-tests.py', '--mutation', 'src-loop'], KILL),
    ('fwabi-gpu-cluster-fact-order', FWABI, ['python3', '-I', '-B', 'gpu-cluster-check-tests.py', '--mutation', 'fact-order'], KILL),
    ('fwabi-gpu-cluster-fact-role-set', FWABI, ['python3', '-I', '-B', 'gpu-cluster-check-tests.py', '--mutation', 'fact-role-set'], KILL),
    ('fwabi-gpu-cluster-fact-size', FWABI, ['python3', '-I', '-B', 'gpu-cluster-check-tests.py', '--mutation', 'fact-size'], KILL),
    ('fwabi-gpu-cluster-fact-align', FWABI, ['python3', '-I', '-B', 'gpu-cluster-check-tests.py', '--mutation', 'fact-align'], KILL),
    ('fwabi-gpu-cluster-fact-brn', FWABI, ['python3', '-I', '-B', 'gpu-cluster-check-tests.py', '--mutation', 'fact-brn'], KILL),
    ('fwabi-gpu-fw-access', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py']),
    ('fwabi-gpu-fw-access-g18-info', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'g18-info'], KILL),
    ('fwabi-gpu-fw-access-g18-entries', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'g18-entries'], KILL),
    ('fwabi-gpu-fw-access-g18-emitted', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'g18-emitted'], KILL),
    ('fwabi-gpu-fw-access-g18-source-count', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'g18-source-count'], KILL),
    ('fwabi-gpu-fw-access-g18-slot-mask', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'g18-slot-mask'], KILL),
    ('fwabi-gpu-fw-access-g18-stride', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'g18-stride'], KILL),
    ('fwabi-gpu-fw-access-g18-cursor', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'g18-cursor'], KILL),
    ('fwabi-gpu-fw-access-m5-info', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'm5-info'], KILL),
    ('fwabi-gpu-fw-access-m5-slots-walked', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'm5-slots-walked'], KILL),
    ('fwabi-gpu-fw-access-m5-slot-mask', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'm5-slot-mask'], KILL),
    ('fwabi-gpu-fw-access-m5-stride', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'm5-stride'], KILL),
    ('fwabi-gpu-fw-access-m5-fixed-word', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'm5-fixed-word'], KILL),
    ('fwabi-gpu-fw-access-m5-forced-idle', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'm5-forced-idle'], KILL),
    ('fwabi-gpu-fw-access-g14-snapshot', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'g14-snapshot'], KILL),
    ('fwabi-gpu-fw-access-fact-word', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'fact-word'], KILL),
    ('fwabi-gpu-fw-access-fact-width', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'fact-width'], KILL),
    ('fwabi-gpu-fw-access-fact-kind', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'fact-kind'], KILL),
    ('fwabi-gpu-fw-access-fact-new-word', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'fact-new-word'], KILL),
    ('fwabi-gpu-fw-access-fact-old-word', FWABI, ['python3', '-I', '-B', 'gpu-fw-access-check-tests.py', '--mutation', 'fact-old-word'], KILL),
    ('fwabi-gpu-initdata-shapes', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py']),
    ('fwabi-gpu-initdata-shapes-m5-channel-table', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'm5-channel-table'], KILL),
    ('fwabi-gpu-initdata-shapes-g18-channel-table', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'g18-channel-table'], KILL),
    ('fwabi-gpu-initdata-shapes-m26-channel-table', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'm26-channel-table'], KILL),
    ('fwabi-gpu-initdata-shapes-m5-entry-size', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'm5-entry-size'], KILL),
    ('fwabi-gpu-initdata-shapes-g18-entry-size', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'g18-entry-size'], KILL),
    ('fwabi-gpu-initdata-shapes-m26-entry-size', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'm26-entry-size'], KILL),
    ('fwabi-gpu-initdata-shapes-m5-state-spacing', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'm5-state-spacing'], KILL),
    ('fwabi-gpu-initdata-shapes-g18-state-spacing', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'g18-state-spacing'], KILL),
    ('fwabi-gpu-initdata-shapes-m26-state-spacing', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'm26-state-spacing'], KILL),
    ('fwabi-gpu-initdata-shapes-state-stride', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'state-stride'], KILL),
    ('fwabi-gpu-initdata-shapes-m5-slot-size', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'm5-slot-size'], KILL),
    ('fwabi-gpu-initdata-shapes-g18-slot-size', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'g18-slot-size'], KILL),
    ('fwabi-gpu-initdata-shapes-m26-slot-size', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'm26-slot-size'], KILL),
    ('fwabi-gpu-initdata-shapes-g18-slots', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'g18-slots'], KILL),
    ('fwabi-gpu-initdata-shapes-m5-status-one', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'm5-status-one'], KILL),
    ('fwabi-gpu-initdata-shapes-g18-status-one', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'g18-status-one'], KILL),
    ('fwabi-gpu-initdata-shapes-m26-status-one', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'm26-status-one'], KILL),
    ('fwabi-gpu-initdata-shapes-m5-main-size', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'm5-main-size'], KILL),
    ('fwabi-gpu-initdata-shapes-g18-main-size', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'g18-main-size'], KILL),
    ('fwabi-gpu-initdata-shapes-m26-main-size', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'm26-main-size'], KILL),
    ('fwabi-gpu-initdata-shapes-m26-control-ring', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'm26-control-ring'], KILL),
    ('fwabi-gpu-initdata-shapes-m5-region-c-size', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'm5-region-c-size'], KILL),
    ('fwabi-gpu-initdata-shapes-g18-region-c-size', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'g18-region-c-size'], KILL),
    ('fwabi-gpu-initdata-shapes-m26-region-c-size', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'm26-region-c-size'], KILL),
    ('fwabi-gpu-initdata-shapes-m5-status-size', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'm5-status-size'], KILL),
    ('fwabi-gpu-initdata-shapes-g18-status-size', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'g18-status-size'], KILL),
    ('fwabi-gpu-initdata-shapes-m26-status-size', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'm26-status-size'], KILL),
    ('fwabi-gpu-initdata-shapes-g18-record-size', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'g18-record-size'], KILL),
    ('fwabi-gpu-initdata-shapes-m26-record-size', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'm26-record-size'], KILL),
    ('fwabi-gpu-initdata-shapes-ring-entries', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'ring-entries'], KILL),
    ('fwabi-gpu-initdata-shapes-fact-entry', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'fact-entry'], KILL),
    ('fwabi-gpu-initdata-shapes-fact-words', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'fact-words'], KILL),
    ('fwabi-gpu-initdata-shapes-fact-slots', FWABI, ['python3', '-I', '-B', 'gpu-initdata-shapes-check-tests.py', '--mutation', 'fact-slots'], KILL),
    ('fwabi-gpu-g14-queues', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py']),
    ('fwabi-gpu-g14-queues-tiler', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'tiler'], KILL),
    ('fwabi-gpu-g14-queues-fragment', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'fragment'], KILL),
    ('fwabi-gpu-g14-queues-compute', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'compute'], KILL),
    ('fwabi-gpu-g14-queues-event-ring', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'event-ring'], KILL),
    ('fwabi-gpu-g14-queues-log-rings', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'log-rings'], KILL),
    ('fwabi-gpu-g14-queues-trace-ring', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'trace-ring'], KILL),
    ('fwabi-gpu-g14-queues-statistics-ring', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'statistics-ring'], KILL),
    ('fwabi-gpu-g14-queues-record-bytes', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'record-bytes'], KILL),
    ('fwabi-gpu-g14-queues-record-mask-dispatch', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'record-mask-dispatch'], KILL),
    ('fwabi-gpu-g14-queues-record-mask-render', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'record-mask-render'], KILL),
    ('fwabi-gpu-g14-queues-record-mask-none', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'record-mask-none'], KILL),
    ('fwabi-gpu-g14-queues-record-count', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'record-count'], KILL),
    ('fwabi-gpu-g14-queues-timeout-slot', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'timeout-slot'], KILL),
    ('fwabi-gpu-g14-queues-timeout-kind', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'timeout-kind'], KILL),
    ('fwabi-gpu-g14-queues-fwutil-bytes', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'fwutil-bytes'], KILL),
    ('fwabi-gpu-g14-queues-fwutil-place', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'fwutil-place'], KILL),
    ('fwabi-gpu-g14-queues-fwutil-levels', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'fwutil-levels'], KILL),
    ('fwabi-gpu-g14-queues-aux-rows', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'aux-rows'], KILL),
    ('fwabi-gpu-g14-queues-aux-lanes', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'aux-lanes'], KILL),
    ('fwabi-gpu-g14-queues-aux-place', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'aux-place'], KILL),
    ('fwabi-gpu-g14-queues-aux-next', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'aux-next'], KILL),
    ('fwabi-gpu-g14-queues-ring-order', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'ring-order'], KILL),
    ('fwabi-gpu-g14-queues-constant-gone', FWABI, ['python3', '-I', '-B', 'gpu-g14-queues-check-tests.py', '--mutation', 'constant-gone'], KILL),
    ('fwabi-gpu-g14-values', FWABI, ['python3', '-I', '-B', 'gpu-g14-values-check-tests.py']),
    ('fwabi-gpu-g14-values-unk-38', FWABI, ['python3', '-I', '-B', 'gpu-g14-values-check-tests.py', '--mutation', 'unk-38'], KILL),
    ('fwabi-gpu-g14-values-unk-38-place', FWABI, ['python3', '-I', '-B', 'gpu-g14-values-check-tests.py', '--mutation', 'unk-38-place'], KILL),
    ('fwabi-gpu-g14-values-unk-58', FWABI, ['python3', '-I', '-B', 'gpu-g14-values-check-tests.py', '--mutation', 'unk-58'], KILL),
    ('fwabi-gpu-g14-values-parameters', FWABI, ['python3', '-I', '-B', 'gpu-g14-values-check-tests.py', '--mutation', 'parameters'], KILL),
    ('fwabi-gpu-g14-values-alarm-enable', FWABI, ['python3', '-I', '-B', 'gpu-g14-values-check-tests.py', '--mutation', 'alarm-enable'], KILL),
    ('fwabi-gpu-g14-values-alarm-place', FWABI, ['python3', '-I', '-B', 'gpu-g14-values-check-tests.py', '--mutation', 'alarm-place'], KILL),
    ('fwabi-gpu-g14-values-grow-reply', FWABI, ['python3', '-I', '-B', 'gpu-g14-values-check-tests.py', '--mutation', 'grow-reply'], KILL),
    ('fwabi-gpu-g14-values-grow-size', FWABI, ['python3', '-I', '-B', 'gpu-g14-values-check-tests.py', '--mutation', 'grow-size'], KILL),
    ('fwabi-gpu-g14-values-user-buffer', FWABI, ['python3', '-I', '-B', 'gpu-g14-values-check-tests.py', '--mutation', 'user-buffer'], KILL),
    ('fwabi-gpu-g14-values-shared1', FWABI, ['python3', '-I', '-B', 'gpu-g14-values-check-tests.py', '--mutation', 'shared1'], KILL),
    ('fwabi-gpu-g14-values-shared2', FWABI, ['python3', '-I', '-B', 'gpu-g14-values-check-tests.py', '--mutation', 'shared2'], KILL),
    ('fwabi-gpu-g14-values-samplers', FWABI, ['python3', '-I', '-B', 'gpu-g14-values-check-tests.py', '--mutation', 'samplers'], KILL),
    ('fwabi-gpu-g14-values-tail-start', FWABI, ['python3', '-I', '-B', 'gpu-g14-values-check-tests.py', '--mutation', 'tail-start'], KILL),
    ('fwabi-gpu-g14-values-fact-policy', FWABI, ['python3', '-I', '-B', 'gpu-g14-values-check-tests.py', '--mutation', 'fact-policy'], KILL),
    ('fwabi-gpu-g14-values-fact-scene', FWABI, ['python3', '-I', '-B', 'gpu-g14-values-check-tests.py', '--mutation', 'fact-scene'], KILL),
    ('fwabi-gpu-g14-values-user-buffer-unk-20', FWABI, ['python3', '-I', '-B', 'gpu-g14-values-check-tests.py', '--mutation', 'user-buffer-unk-20'], KILL),
    ('fwabi-gpu-g14-values-constant-gone', FWABI, ['python3', '-I', '-B', 'gpu-g14-values-check-tests.py', '--mutation', 'constant-gone'], KILL),
    ('fwabi-gpu-m5-layout', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py']),
    ('fwabi-gpu-m5-layout-aux-perf-state', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'aux-perf-state'], KILL),
    ('fwabi-gpu-m5-layout-core-slots', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'core-slots'], KILL),
    ('fwabi-gpu-m5-layout-core-slots-shared', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'core-slots-shared'], KILL),
    ('fwabi-gpu-m5-layout-power-target-common-reason', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'power-target-common-reason'], KILL),
    ('fwabi-gpu-m5-layout-power-target-shared', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'power-target-shared'], KILL),
    ('fwabi-gpu-m5-layout-power-target-unaligned', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'power-target-unaligned'], KILL),
    ('fwabi-gpu-m5-layout-policy-tail-size', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'policy-tail-size'], KILL),
    ('fwabi-gpu-m5-layout-status-tail-size', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'status-tail-size'], KILL),
    ('fwabi-gpu-m5-layout-enabled-cores', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'enabled-cores'], KILL),
    ('fwabi-gpu-m5-layout-pause-timeout', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'pause-timeout'], KILL),
    ('fwabi-gpu-m5-layout-kick-shared', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'kick-shared'], KILL),
    ('fwabi-gpu-m5-layout-maximum-power', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'maximum-power'], KILL),
    ('fwabi-gpu-m5-layout-policy-state', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'policy-state'], KILL),
    ('fwabi-gpu-m5-layout-policy-aon-ptd', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'policy-aon-ptd'], KILL),
    ('fwabi-gpu-m5-layout-slot-word', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'slot-word'], KILL),
    ('fwabi-gpu-m5-layout-reason', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'reason'], KILL),
    ('fwabi-gpu-m5-layout-detail', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'detail'], KILL),
    ('fwabi-gpu-m5-layout-recovery-state', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'recovery-state'], KILL),
    ('fwabi-gpu-m5-layout-host-recovery', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'host-recovery'], KILL),
    ('fwabi-gpu-m5-layout-progress', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'progress'], KILL),
    ('fwabi-gpu-m5-layout-history', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'history'], KILL),
    ('fwabi-gpu-m5-layout-history-generation', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'history-generation'], KILL),
    ('fwabi-gpu-m5-layout-link-word', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'link-word'], KILL),
    ('fwabi-gpu-m5-layout-link-pointer', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'link-pointer'], KILL),
    ('fwabi-gpu-m5-layout-policy-first-delta', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'policy-first-delta'], KILL),
    ('fwabi-gpu-m5-layout-policy-third-delta', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'policy-third-delta'], KILL),
    ('fwabi-gpu-m5-layout-policy-main-delta', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'policy-main-delta'], KILL),
    ('fwabi-gpu-m5-layout-policy-tail-delta', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'policy-tail-delta'], KILL),
    ('fwabi-gpu-m5-layout-policy-gap', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'policy-gap'], KILL),
    ('fwabi-gpu-m5-layout-status-first-delta', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'status-first-delta'], KILL),
    ('fwabi-gpu-m5-layout-status-second-delta', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'status-second-delta'], KILL),
    ('fwabi-gpu-m5-layout-status-third-delta', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'status-third-delta'], KILL),
    ('fwabi-gpu-m5-layout-status-tail-delta', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'status-tail-delta'], KILL),
    ('fwabi-gpu-m5-layout-status-start', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'status-start'], KILL),
    ('fwabi-gpu-m5-layout-fact-added-word', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'fact-added-word'], KILL),
    ('fwabi-gpu-m5-layout-fact-old-word', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'fact-old-word'], KILL),
    ('fwabi-gpu-m5-layout-fact-new-word', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'fact-new-word'], KILL),
    ('fwabi-gpu-m5-layout-fact-width', FWABI, ['python3', '-I', '-B', 'gpu-m5-layout-check-tests.py', '--mutation', 'fact-width'], KILL),
    ('fwabi-ave-command', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py']),
    ('fwabi-ave-command-avc-start-bytes', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'avc-start-bytes'], KILL),
    ('fwabi-ave-command-hevc-start-bytes', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'hevc-start-bytes'], KILL),
    ('fwabi-ave-command-avc-process-bytes', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'avc-process-bytes'], KILL),
    ('fwabi-ave-command-hevc-process-bytes', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'hevc-process-bytes'], KILL),
    ('fwabi-ave-command-header', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'header'], KILL),
    ('fwabi-ave-command-coded-count', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'coded-count'], KILL),
    ('fwabi-ave-command-tile', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'tile'], KILL),
    ('fwabi-ave-command-bitrate', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'bitrate'], KILL),
    ('fwabi-ave-command-avc-profile', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'avc-profile'], KILL),
    ('fwabi-ave-command-hevc-width', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'hevc-width'], KILL),
    ('fwabi-ave-command-hevc-cq', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'hevc-cq'], KILL),
    ('fwabi-ave-command-picture-y', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'picture-y'], KILL),
    ('fwabi-ave-command-picture-slot', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'picture-slot'], KILL),
    ('fwabi-ave-command-past-the-end', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'past-the-end'], KILL),
    ('fwabi-ave-command-picture-block', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'picture-block'], KILL),
    ('fwabi-ave-command-word-gone', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'word-gone'], KILL),
    ('fwabi-ave-command-start-moved', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'start-moved'], KILL),
    ('fwabi-ave-command-process-moved', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'process-moved'], KILL),
    ('fwabi-ave-command-fact-size', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'fact-size'], KILL),
    ('fwabi-ave-command-open-found', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'open-found'], KILL),
    ('fwabi-ave-command-layout-gone', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'layout-gone'], KILL),
    ('fwabi-ave-command-rate-copy-zero', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'rate-copy-zero'], KILL),
    ('fwabi-ave-command-dyn-rc-off', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'dyn-rc-off'], KILL),
    ('fwabi-ave-command-dyn-rc-field', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'dyn-rc-field'], KILL),
    ('fwabi-ave-command-refs-count-narrow', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'refs-count-narrow'], KILL),
    ('fwabi-ave-command-narrow-stale', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'narrow-stale'], KILL),
    ('fwabi-ave-command-store-wider', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'store-wider'], KILL),
    ('fwabi-ave-command-open-past-end', FWABI, ['python3', '-I', '-B', 'ave-command-check-tests.py', '--mutation', 'open-past-end'], KILL),
    ('fwabi-gpu-image', FWABI, ['python3', '-I', '-B', 'gpu-image-check-tests.py']),
    ('fwabi-gpu-image-fact-text', FWABI, ['python3', '-I', '-B', 'gpu-image-check-tests.py', '--mutation', 'fact-text'], KILL),
    ('fwabi-gpu-image-nub-text', FWABI, ['python3', '-I', '-B', 'gpu-image-check-tests.py', '--mutation', 'nub-text'], KILL),
    ('fwabi-gpu-image-nub-member', FWABI, ['python3', '-I', '-B', 'gpu-image-check-tests.py', '--mutation', 'nub-member'], KILL),
    ('fwabi-gpu-image-nub-build', FWABI, ['python3', '-I', '-B', 'gpu-image-check-tests.py', '--mutation', 'nub-build'], KILL),
    ('fwabi-gpu-image-nub-uuid', FWABI, ['python3', '-I', '-B', 'gpu-image-check-tests.py', '--mutation', 'nub-uuid'], KILL),
    ('fwabi-gpu-image-fact-secondary', FWABI, ['python3', '-I', '-B', 'gpu-image-check-tests.py', '--mutation', 'fact-secondary'], KILL),
    ('fwabi-gpu-image-fact-segment-va', FWABI, ['python3', '-I', '-B', 'gpu-image-check-tests.py', '--mutation', 'fact-segment-va'], KILL),
    ('fwabi-gpu-image-hand-size', FWABI, ['python3', '-I', '-B', 'gpu-image-check-tests.py', '--mutation', 'hand-size'], KILL),
    ('fwabi-gpu-image-base-layout', FWABI, ['python3', '-I', '-B', 'gpu-image-check-tests.py', '--mutation', 'base-layout'], KILL),
    ('fwabi-gpu-image-unbound-build', FWABI, ['python3', '-I', '-B', 'gpu-image-check-tests.py', '--mutation', 'unbound-build'], KILL),
    ('fwabi-gpu-struct', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py']),
    ('fwabi-gpu-struct-layout', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py']),
    ('fwabi-gpu-struct-layout-hand-padding', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'hand-padding'], KILL),
    ('fwabi-gpu-struct-layout-hand-aux', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'hand-aux'], KILL),
    ('fwabi-gpu-struct-layout-hand-u8', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'hand-u8'], KILL),
    ('fwabi-gpu-struct-layout-hand-prefix-split', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'hand-prefix-split'], KILL),
    ('fwabi-gpu-struct-layout-hand-prefix-word', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'hand-prefix-word'], KILL),
    ('fwabi-gpu-struct-layout-hand-power-offset', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'hand-power-offset'], KILL),
    ('fwabi-gpu-struct-layout-fact-power-field', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'fact-power-field'], KILL),
    ('fwabi-gpu-struct-layout-fact-callee', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'fact-callee'], KILL),
    ('fwabi-gpu-struct-layout-fact-field', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'fact-field'], KILL),
    ('fwabi-gpu-struct-layout-fact-dropped-stored', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'fact-dropped-stored'], KILL),
    ('fwabi-gpu-struct-layout-fact-unwritten-stored', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'fact-unwritten-stored'], KILL),
    ('fwabi-gpu-struct-layout-fact-register-entry', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'fact-register-entry'], KILL),
    ('fwabi-gpu-struct-layout-pro-config', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'pro-config'], KILL),
    ('fwabi-gpu-struct-layout-max-config', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'max-config'], KILL),
    ('fwabi-gpu-struct-layout-pro-slot', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'pro-slot'], KILL),
    ('fwabi-gpu-struct-layout-pro-duplicate', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'pro-duplicate'], KILL),
    ('fwabi-gpu-struct-layout-max-extra', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'max-extra'], KILL),
    ('fwabi-gpu-struct-layout-pro-detached', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'pro-detached'], KILL),
    ('fwabi-gpu-struct-layout-hw-unused', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'hw-unused'], KILL),
    ('fwabi-gpu-struct-layout-power-unused', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'power-unused'], KILL),
    ('fwabi-gpu-struct-layout-power-ignored', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'power-ignored'], KILL),
    ('fwabi-gpu-struct-layout-power-disabled', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'power-disabled'], KILL),
    ('fwabi-gpu-struct-layout-power-limit', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'power-limit'], KILL),
    ('fwabi-gpu-struct-layout-power-offset', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'power-offset'], KILL),
    ('fwabi-gpu-struct-layout-limiter-upper', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'limiter-upper'], KILL),
    ('fwabi-gpu-struct-layout-limiter-lower', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'limiter-lower'], KILL),
    ('fwabi-gpu-struct-layout-relative-loop', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'relative-loop'], KILL),
    ('fwabi-gpu-struct-layout-relative-width', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'relative-width'], KILL),
    ('fwabi-gpu-struct-layout-fact-limiter', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'fact-limiter'], KILL),
    ('fwabi-gpu-struct-layout-fact-variant', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'fact-variant'], KILL),
    ('fwabi-gpu-struct-layout-fact-config', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'fact-config'], KILL),
    ('fwabi-gpu-struct-layout-fact-zone', FWABI, ['python3', '-I', '-B', 'gpu-struct-layout-check-tests.py', '--mutation', 'fact-zone'], KILL),
    ('fwabi-gpu-ver-layout', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py']),
    ('fwabi-gpu-ver-layout-hand-gate', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'hand-gate'], KILL),
    ('fwabi-gpu-ver-layout-hand-no-gate', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'hand-no-gate'], KILL),
    ('fwabi-gpu-ver-layout-hand-width', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'hand-width'], KILL),
    ('fwabi-gpu-ver-layout-fact-access', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'fact-access'], KILL),
    ('fwabi-gpu-ver-layout-fact-tail-stored', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'fact-tail-stored'], KILL),
    ('fwabi-gpu-ver-layout-fact-combo', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'fact-combo'], KILL),
    ('fwabi-gpu-ver-layout-op-no-gate', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'op-no-gate'], KILL),
    ('fwabi-gpu-ver-layout-op-gate', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'op-gate'], KILL),
    ('fwabi-gpu-ver-layout-op-g14x', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'op-g14x'], KILL),
    ('fwabi-gpu-ver-layout-op-width', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'op-width'], KILL),
    ('fwabi-gpu-ver-layout-fact-op-access', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'fact-op-access'], KILL),
    ('fwabi-gpu-ver-layout-fact-unmatched-stale', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'fact-unmatched-stale'], KILL),
    ('fwabi-gpu-ver-layout-run-no-gate', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'run-no-gate'], KILL),
    ('fwabi-gpu-ver-layout-buffer-info-gate', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'buffer-info-gate'], KILL),
    ('fwabi-gpu-ver-layout-buffer-scene-gate', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'buffer-scene-gate'], KILL),
    ('fwabi-gpu-ver-layout-driver-gate', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'driver-gate'], KILL),
    ('fwabi-gpu-ver-layout-enum-variant-gate', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'enum-variant-gate'], KILL),
    ('fwabi-gpu-ver-layout-const-arm', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'const-arm'], KILL),
    ('fwabi-gpu-ver-layout-dup-pad-gate', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'dup-pad-gate'], KILL),
    ('fwabi-gpu-ver-layout-fact-ring-size', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'fact-ring-size'], KILL),
    ('fwabi-gpu-ver-layout-initdata-hwdata-gate', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'initdata-hwdata-gate'], KILL),
    ('fwabi-gpu-ver-layout-initdata-root-gate', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'initdata-root-gate'], KILL),
    ('fwabi-gpu-ver-layout-initdata-ptr-gate', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'initdata-ptr-gate'], KILL),
    ('fwabi-gpu-ver-layout-initdata-io-count', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'initdata-io-count'], KILL),
    ('fwabi-gpu-ver-layout-initdata-cores', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'initdata-cores'], KILL),
    ('fwabi-gpu-ver-layout-fact-initdata-root', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'fact-initdata-root'], KILL),
    ('fwabi-gpu-ver-layout-stmt-gate', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'stmt-gate'], KILL),
    ('fwabi-gpu-ver-layout-fact-ptr-scalar', FWABI, ['python3', '-I', '-B', 'gpu-ver-layout-check-tests.py', '--mutation', 'fact-ptr-scalar'], KILL),
    ('fwabi-gpu-g14-objects', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py']),
    ('fwabi-gpu-g14-objects-globals-bytes', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'globals-bytes'], KILL),
    ('fwabi-gpu-g14-objects-power-bytes', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'power-bytes'], KILL),
    ('fwabi-gpu-g14-objects-controller-const', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'controller-const'], KILL),
    ('fwabi-gpu-g14-objects-controller-bytes', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'controller-bytes'], KILL),
    ('fwabi-gpu-g14-objects-record-bytes', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'record-bytes'], KILL),
    ('fwabi-gpu-g14-objects-ring-records', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'ring-records'], KILL),
    ('fwabi-gpu-g14-objects-trace-records', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'trace-records'], KILL),
    ('fwabi-gpu-g14-objects-record-stride', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'record-stride'], KILL),
    ('fwabi-gpu-g14-objects-recovery-phase', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'recovery-phase'], KILL),
    ('fwabi-gpu-g14-objects-flush-ring', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'flush-ring'], KILL),
    ('fwabi-gpu-g14-objects-power-word', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'power-word'], KILL),
    ('fwabi-gpu-g14-objects-aux-table', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'aux-table'], KILL),
    ('fwabi-gpu-g14-objects-aux-cap', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'aux-cap'], KILL),
    ('fwabi-gpu-g14-objects-dpe-budgets', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'dpe-budgets'], KILL),
    ('fwabi-gpu-g14-objects-dpe-bytes', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'dpe-bytes'], KILL),
    ('fwabi-gpu-g14-objects-globals-shared', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'globals-shared'], KILL),
    ('fwabi-gpu-g14-objects-controller-shared', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'controller-shared'], KILL),
    ('fwabi-gpu-g14-objects-controller-run', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'controller-run'], KILL),
    ('fwabi-gpu-g14-objects-globals-run', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'globals-run'], KILL),
    ('fwabi-gpu-g14-objects-progress', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'progress'], KILL),
    ('fwabi-gpu-g14-objects-fact-size', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'fact-size'], KILL),
    ('fwabi-gpu-g14-objects-fact-field', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'fact-field'], KILL),
    ('fwabi-gpu-g14-objects-fact-array', FWABI, ['python3', '-I', '-B', 'gpu-g14-objects-check-tests.py', '--mutation', 'fact-array'], KILL),
    ('fwabi-gpu-g14-records', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py']),
    ('fwabi-gpu-g14-records-fact-advance', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'fact-advance'], KILL),
    ('fwabi-gpu-g14-records-fact-field', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'fact-field'], KILL),
    ('fwabi-gpu-g14-records-hand-opcode', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'hand-opcode'], KILL),
    ('fwabi-gpu-g14-records-hand-size', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'hand-size'], KILL),
    ('fwabi-gpu-g14-records-hand-field', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'hand-field'], KILL),
    ('fwabi-gpu-g14-records-hand-literal', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'hand-literal'], KILL),
    ('fwabi-gpu-g14-records-render-fact-field', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'render-fact-field'], KILL),
    ('fwabi-gpu-g14-records-render-opcode', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'render-opcode'], KILL),
    ('fwabi-gpu-g14-records-render-start-bytes', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'render-start-bytes'], KILL),
    ('fwabi-gpu-g14-records-render-size', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'render-size'], KILL),
    ('fwabi-gpu-g14-records-render-start-literal', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'render-start-literal'], KILL),
    ('fwabi-gpu-g14-records-render-literal', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'render-literal'], KILL),
    ('fwabi-gpu-g14-records-hand-start-flag', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'hand-start-flag'], KILL),
    ('fwabi-gpu-g14-records-hand-stream-end', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'hand-stream-end'], KILL),
    ('fwabi-gpu-g14-records-hand-word-op', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'hand-word-op'], KILL),
    ('fwabi-gpu-g14-records-render-timestamp', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'render-timestamp'], KILL),
    ('fwabi-gpu-g14-records-g14x-shift', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'g14x-shift'], KILL),
    ('fwabi-gpu-g14-records-g14x-slot', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'g14x-slot'], KILL),
    ('fwabi-gpu-g14-records-g14x-advance', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'g14x-advance'], KILL),
    ('fwabi-gpu-g14-records-g14x-registers', FWABI, ['python3', '-I', '-B', 'gpu-g14-records-check-tests.py', '--mutation', 'g14x-registers'], KILL),
    ('fwabi-gpu-g14-commands', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py']),
    ('fwabi-gpu-g14-commands-command-type', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'command-type'], KILL),
    ('fwabi-gpu-g14-commands-user-timestamps', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'user-timestamps'], KILL),
    ('fwabi-gpu-g14-commands-flush-stamps', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'flush-stamps'], KILL),
    ('fwabi-gpu-g14-commands-sampler-heap', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'sampler-heap'], KILL),
    ('fwabi-gpu-g14-commands-sampler-count', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'sampler-count'], KILL),
    ('fwabi-gpu-g14-commands-sampler-max', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'sampler-max'], KILL),
    ('fwabi-gpu-g14-commands-job-meta', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'job-meta'], KILL),
    ('fwabi-gpu-g14-commands-latch', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'latch'], KILL),
    ('fwabi-gpu-g14-commands-g14x-tail', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'g14x-tail'], KILL),
    ('fwabi-gpu-g14-commands-job-parameters', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'job-parameters'], KILL),
    ('fwabi-gpu-g14-commands-vertex-parameters', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'vertex-parameters'], KILL),
    ('fwabi-gpu-g14-commands-vertex-tiling', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'vertex-tiling'], KILL),
    ('fwabi-gpu-g14-commands-fragment-parameters1', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'fragment-parameters1'], KILL),
    ('fwabi-gpu-g14-commands-fragment-parameters2', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'fragment-parameters2'], KILL),
    ('fwabi-gpu-g14-commands-cdm-config-word', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'cdm-config-word'], KILL),
    ('fwabi-gpu-g14-commands-helper-config', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'helper-config'], KILL),
    ('fwabi-gpu-g14-commands-list-offset', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'list-offset'], KILL),
    ('fwabi-gpu-g14-commands-list-stride', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'list-stride'], KILL),
    ('fwabi-gpu-g14-commands-list-address', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'list-address'], KILL),
    ('fwabi-gpu-g14-commands-list-count', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'list-count'], KILL),
    ('fwabi-gpu-g14-commands-compute-register', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'compute-register'], KILL),
    ('fwabi-gpu-g14-commands-vertex-register', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'vertex-register'], KILL),
    ('fwabi-gpu-g14-commands-fragment-order', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'fragment-order'], KILL),
    ('fwabi-gpu-g14-commands-vertex-run', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'vertex-run'], KILL),
    ('fwabi-gpu-g14-commands-fragment-run', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'fragment-run'], KILL),
    ('fwabi-gpu-g14-commands-fact-field', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'fact-field'], KILL),
    ('fwabi-gpu-g14-commands-fact-register', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'fact-register'], KILL),
    ('fwabi-gpu-g14-commands-fact-type', FWABI, ['python3', '-I', '-B', 'gpu-g14-commands-check-tests.py', '--mutation', 'fact-type'], KILL),
    ('fwabi-gpu-struct-fact-mask', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'fact-mask'], KILL),
    ('fwabi-gpu-struct-fact-zero-field', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'fact-zero-field'], KILL),
    ('fwabi-gpu-struct-fact-not-built', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'fact-not-built'], KILL),
    ('fwabi-gpu-struct-hand-offset', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'hand-offset'], KILL),
    ('fwabi-gpu-struct-hand-root-size', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'hand-root-size'], KILL),
    ('fwabi-gpu-struct-hand-new-write', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'hand-new-write'], KILL),
    ('fwabi-gpu-struct-table-wrong-role', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'table-wrong-role'], KILL),
    ('fwabi-gpu-struct-fact-g18g-policy', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'fact-g18g-policy'], KILL),
    ('fwabi-gpu-struct-hand-g18g-root-size', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'hand-g18g-root-size'], KILL),
    ('fwabi-gpu-struct-fact-j813-mask', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'fact-j813-mask'], KILL),
    ('fwabi-gpu-struct-fact-status-access', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'fact-status-access'], KILL),
    ('fwabi-gpu-struct-hand-level-size', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'hand-level-size'], KILL),
    ('fwabi-gpu-struct-hand-level-gone', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'hand-level-gone'], KILL),
    ('fwabi-gpu-struct-copy-level-size', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'copy-level-size'], KILL),
    ('fwabi-gpu-struct-hand-status-offset', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'hand-status-offset'], KILL),
    ('fwabi-gpu-struct-hand-band', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'hand-band'], KILL),
    ('fwabi-gpu-struct-hand-status-config-band', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'hand-status-config-band'], KILL),
    ('fwabi-gpu-struct-fact-fastdie', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'fact-fastdie'], KILL),
    ('fwabi-gpu-struct-hand-alloc', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'hand-alloc'], KILL),
    ('fwabi-gpu-struct-fact-hw-chip', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'fact-hw-chip'], KILL),
    ('fwabi-gpu-struct-fact-hw-ref', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'fact-hw-ref'], KILL),
    ('fwabi-gpu-struct-fact-hw-state', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'fact-hw-state'], KILL),
    ('fwabi-gpu-struct-fact-region-c', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'fact-region-c'], KILL),
    ('fwabi-gpu-struct-hand-hw-offset', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'hand-hw-offset'], KILL),
    ('fwabi-gpu-struct-hand-hw-new-write', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'hand-hw-new-write'], KILL),
    ('fwabi-gpu-struct-copy-m5', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'copy-m5'], KILL),
    ('fwabi-gpu-struct-copy-g17', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'copy-g17'], KILL),
    ('fwabi-gpu-struct-copy-use', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'copy-use'], KILL),
    ('fwabi-gpu-struct-copy-alias', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'copy-alias'], KILL),
    ('fwabi-gpu-struct-copy-alias-use', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'copy-alias-use'], KILL),
    ('fwabi-gpu-struct-copy-alias-width', FWABI, ['python3', '-I', '-B', 'gpu-struct-check-tests.py', '--mutation', 'copy-alias-width'], KILL),
    # fwabi: the tree's firmware constants equal what the stored IPSW sweep computed for every supported release.
    ('fwabi-ipsw-sweep', FWABI, ['python3', '-I', '-B', 'ipsw-sweep-check-tests.py']),
    ('fwabi-ipsw-sweep-swept-uuid', FWABI, ['python3', '-I', '-B', 'ipsw-sweep-check-tests.py', '--mutation', 'swept-uuid'], KILL),
    ('fwabi-ipsw-sweep-tree-uuid', FWABI, ['python3', '-I', '-B', 'ipsw-sweep-check-tests.py', '--mutation', 'tree-uuid'], KILL),
    ('fwabi-ipsw-sweep-gate-pmp-swap', FWABI, ['python3', '-I', '-B', 'ipsw-sweep-check-tests.py', '--mutation', 'gate-pmp-swap'], KILL),
    ('fwabi-ipsw-sweep-method', FWABI, ['python3', '-I', '-B', 'ipsw-sweep-check-tests.py', '--mutation', 'method'], KILL),
    ('fwabi-ipsw-sweep-alloc-size', FWABI, ['python3', '-I', '-B', 'ipsw-sweep-check-tests.py', '--mutation', 'alloc-size'], KILL),
    ('fwabi-ipsw-sweep-version-word', FWABI, ['python3', '-I', '-B', 'ipsw-sweep-check-tests.py', '--mutation', 'version-word'], KILL),
    ('fwabi-ipsw-sweep-unswept-ave-crc', FWABI, ['python3', '-I', '-B', 'ipsw-sweep-check-tests.py', '--mutation', 'unswept-ave-crc'], KILL),
    ('fwabi-ipsw-sweep-unswept-ane-pin', FWABI, ['python3', '-I', '-B', 'ipsw-sweep-check-tests.py', '--mutation', 'unswept-ane-pin'], KILL),
    ('fwabi-ipsw-sweep-unswept-gpu-digest', FWABI, ['python3', '-I', '-B', 'ipsw-sweep-check-tests.py', '--mutation', 'unswept-gpu-digest'], KILL),
    ('fwabi-ipsw-sweep-unread-ane-pin', FWABI, ['python3', '-I', '-B', 'ipsw-sweep-check-tests.py', '--mutation', 'unread-ane-pin'], KILL),
    ('fwabi-ipsw-sweep-crc-upper-0x', FWABI, ['python3', '-I', '-B', 'ipsw-sweep-check-tests.py', '--mutation', 'crc-upper-0x'], KILL),
    ('fwabi-ipsw-sweep-crc-octal', FWABI, ['python3', '-I', '-B', 'ipsw-sweep-check-tests.py', '--mutation', 'crc-octal'], KILL),
    ('fwabi-ipsw-sweep-crc-bad-octal', FWABI, ['python3', '-I', '-B', 'ipsw-sweep-check-tests.py', '--mutation', 'crc-bad-octal'], KILL),
    ('fwabi-ipsw-sweep-word-parens', FWABI, ['python3', '-I', '-B', 'ipsw-sweep-check-tests.py', '--mutation', 'word-parens'], KILL),
    ('fwabi-ipsw-sweep-word-comment', FWABI, ['python3', '-I', '-B', 'ipsw-sweep-check-tests.py', '--mutation', 'word-comment'], KILL),
    ('fwabi-ipsw-sweep-word-unreadable', FWABI, ['python3', '-I', '-B', 'ipsw-sweep-check-tests.py', '--mutation', 'word-unreadable'], KILL),
    ('ave-input', AVE_TESTS, ['python3', '-I', '-B', 'run-input.py']),
    ('ave-ipc', AVE_TESTS, ['python3', '-I', '-B', 'run-ipc.py']),
]

# tools/testing/selftests/drivers/apple: the host-runnable harnesses build the
# production driver code against host mocks. The others drive real devices.
APPLE_TESTS = ['aop-als.py', 'aop-devmotion.py', 'aop-las.py', 'aop-motion.py', 'aop-temp.py', 'atc-sleep-pd.py', 'atc-t8132-usb3.py', 'bcm4377-dma-window.py',
               'bcm4377-radio-sids.py', 'bcm4377-rti-address.py', 'bcm4377-state-wait.py',
               'centauri-t6050-probe.py', 'dart-s2idle-retention.py', 'dwc3-initial-role.py',
               'dwc3-sleep-gadget.py', 'macsmc-j713.py', 'pci-resume.py',
               'pmgr-inherited.py', 'sn201202x-transport.py']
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
