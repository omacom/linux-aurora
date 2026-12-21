#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Pick and run the Apple KUnit suites for a change (apple-build-kunit.yml).

  apple-kunit.py plan [--full] [--files FILE | --suites 'A B']   matrix JSON
  apple-kunit.py run SUITE...   run suites in order in one build dir

plan reads the changed files from FILE (one per line) or `git diff HEAD^1 HEAD`
(a PR's merge commit). A suite runs when the change touches its paths. A header
no table entry names selects the suites whose sources include it, or the smoke
set when none or more than four do. Other shared code (Kconfig, Makefile, rust/,
arm64, KUnit tooling) selects the smoke set. --full selects every suite, one
matrix entry (job) each; otherwise each entry holds up to four suites.
"""
import fnmatch
import json
import os
import subprocess
import sys
import time

RTKIT = ['drivers/soc/apple/rtkit*', 'drivers/soc/apple/mailbox*']
MEDIA = 'drivers/media/platform/apple/'
# name, kunitconfig, Rust, paths, extra kunit.py arguments. Suites with similar
# configurations sit next to each other, so a shared build dir rebuilds less.
SUITES = [
    ('ane-boot', 'drivers/accel/ane/boot.kunitconfig', False, ['drivers/accel/ane/', 'include/uapi/drm/ane*'], []),
    ('capture-privacy', 'drivers/misc/capture_privacy.kunitconfig', False,
     ['drivers/misc/capture_privacy*', 'include/linux/capture_privacy.h'], []),
    ('clpc', 'drivers/soc/apple/clpc.kunitconfig', False, ['drivers/soc/apple/clpc*', 'drivers/pmdomain/apple/pmc*'], []),
    ('apple-mcc', 'drivers/soc/apple/mcc.kunitconfig', False,
     ['drivers/soc/apple/mcc*', 'include/linux/soc/apple/mcc.h'], []),
    ('panel-notch', 'drivers/soc/apple/panel-notch.kunitconfig', False,
     ['drivers/soc/apple/panel-notch*', 'include/linux/soc/apple/panel-notch.h', 'drivers/hid/hid-apple-mtp-kiwi.c'], []),
    ('display-gate', 'drivers/soc/apple/display-gate.kunitconfig', False,
     ['drivers/soc/apple/display-gate*', 'drivers/soc/apple/*-gate-test.dtso', 'drivers/soc/apple/*pmp.dtso'], []),
    ('ane-pm', 'tools/testing/selftests/drivers/ane/pm.kunitconfig', False,
     ['drivers/accel/ane/', 'tools/testing/selftests/drivers/ane/'], []),
    ('dcp-fabric', 'drivers/gpu/drm/apple/tests/.kunitconfig', False, ['drivers/gpu/drm/apple/'], []),
    ('dcp-topology', 'drivers/gpu/drm/apple/tests/topology.kunitconfig', False, ['drivers/gpu/drm/apple/'] + RTKIT, []),
    ('dcp-display', 'drivers/gpu/drm/apple/tests/display.kunitconfig', False, ['drivers/gpu/drm/apple/'], []),
    ('macsmc', 'drivers/mfd/macsmc.kunitconfig', False,
     ['drivers/mfd/macsmc*', 'drivers/power/supply/macsmc*', 'include/linux/mfd/macsmc*'] + RTKIT, []),
    ('apple-spmi-nvmem', 'drivers/nvmem/apple-spmi-nvmem.kunitconfig', False, ['drivers/nvmem/apple-spmi*'], []),
    ('trusted-keys', 'security/keys/trusted-keys/tests/.kunitconfig', False,
     ['security/keys/trusted-keys/', 'include/keys/trusted*'], []),
    ('spi-hid-apple', 'drivers/hid/spi-hid/.kunitconfig', False, ['drivers/hid/spi-hid/'], []),
    ('hid-magicmouse', 'drivers/hid/hid-magicmouse.kunitconfig', False,
     ['drivers/hid/hid-magicmouse*', 'drivers/hid/hid-apple-mtp-haptic*'],
     ['hid-magicmouse*']),
    ('dockchannel-hid', 'drivers/hid/dockchannel-hid/dockchannel-hid.kunitconfig', False,
     ['drivers/hid/dockchannel-hid/', 'drivers/soc/apple/dockchannel*'], []),
    ('apple-z2', 'drivers/input/touchscreen/apple_z2.kunitconfig', False, ['drivers/input/touchscreen/apple_z2*'], []),
    ('macsmc-input', 'drivers/input/misc/macsmc-input.kunitconfig', False, ['drivers/input/misc/macsmc-input*'], []),
    ('ane-transport', 'drivers/accel/ane/transport.kunitconfig', False, ['drivers/accel/ane/'], []),
    ('io-pgtable-dart', 'drivers/iommu/io-pgtable-dart.kunitconfig', False, ['drivers/iommu/io-pgtable-dart*'], []),
    ('apple-soc-cpufreq', 'drivers/cpufreq/apple-soc-cpufreq.kunitconfig', False,
     ['drivers/cpufreq/apple-soc-cpufreq*'], ['--qemu_args=-smp 2']),
    ('apple-soc-edac', 'drivers/edac/apple_soc_edac.kunitconfig', False, ['drivers/edac/apple_soc_edac*'], []),
    ('gpio-macsmc', 'drivers/gpio/gpio-macsmc.kunitconfig', False,
     ['drivers/gpio/gpio-macsmc*', 'drivers/mfd/macsmc*'], []),
    ('macsmc-reboot', 'drivers/power/reset/macsmc-reboot.kunitconfig', False,
     ['drivers/power/reset/macsmc-reboot*', 'drivers/mfd/macsmc*'], []),
    ('rtc-macsmc', 'drivers/rtc/rtc-macsmc.kunitconfig', False, ['drivers/rtc/rtc-macsmc*', 'drivers/mfd/macsmc*'], []),
    ('avd-pm', MEDIA + 'avd/avd-pm.kunitconfig', False, [MEDIA + 'avd/'], []),
    ('centauri-t6050', 'drivers/net/wireless/apple/centauri/t6050/.kunitconfig', False,
     ['drivers/net/wireless/apple/centauri/'], []),
    ('apple-stockholm', 'drivers/nfc/.kunitconfig', False, ['drivers/nfc/apple-stockholm*'], []),
    ('nvme-apple', 'drivers/nvme/host/apple.kunitconfig', False, ['drivers/nvme/host/apple*'], []),
    ('apple-efuses', 'drivers/nvmem/apple-efuses.kunitconfig', False, ['drivers/nvmem/apple-efuses*'], []),
    ('apple-m1-cpu-pmu', 'drivers/perf/apple_m1_cpu_pmu.kunitconfig', False, ['drivers/perf/apple_m1_cpu_pmu*'], []),
    ('apple-atc', 'drivers/phy/apple/.kunitconfig.apple-atc', False, ['drivers/phy/apple/'], []),
    ('apple-pmp', 'drivers/pmdomain/apple/.kunitconfig.apple-pmp', False, ['drivers/pmdomain/apple/pmp*'], []),
    ('apple-pmp-start', 'drivers/pmdomain/apple/.kunitconfig.apple-pmp-start', False,
     ['drivers/pmdomain/apple/pmp*'], []),
    ('pwm-apple', 'drivers/pwm/pwm-apple.kunitconfig', False, ['drivers/pwm/pwm-apple*'], []),
    ('reset-apple-cio', 'drivers/reset/reset-apple-cio.kunitconfig', False, ['drivers/reset/reset-apple-cio*'], []),
    ('adt-sysfs', 'drivers/soc/apple/adt-sysfs.kunitconfig', False, ['drivers/soc/apple/adt-sysfs*'], []),
    ('apple-pmgr-misc', 'drivers/soc/apple/apple-pmgr-misc.kunitconfig', False, ['drivers/soc/apple/apple-pmgr-*'], []),
    ('aurora-boot-security', 'drivers/soc/apple/aurora-boot-security.kunitconfig', False,
     ['drivers/soc/apple/aurora-boot-security*'], []),
    ('dbgview', 'drivers/soc/apple/dbgview.kunitconfig', False, ['drivers/soc/apple/dbgview*'], []),
    ('dockchannel', 'drivers/soc/apple/dockchannel.kunitconfig', False, ['drivers/soc/apple/dockchannel*'], []),
    ('regview', 'drivers/soc/apple/regview.kunitconfig', False, ['drivers/soc/apple/regview*'], []),
    ('rtkit-helper', 'drivers/soc/apple/rtkit-helper.kunitconfig', False, RTKIT, []),
    ('rtkit', 'drivers/soc/apple/rtkit.kunitconfig', False, RTKIT, []),
    ('sart', 'drivers/soc/apple/sart.kunitconfig', False, ['drivers/soc/apple/sart*'], []),
    ('t6050-aop', 'drivers/soc/apple/t6050-aop.kunitconfig', False, ['drivers/soc/apple/t6050-aop*'], []),
    ('tunable', 'drivers/soc/apple/tunable.kunitconfig', False, ['drivers/soc/apple/tunable*'], []),
    ('apple-dpin', 'drivers/thunderbolt/.kunitconfig.apple-dpin', False, ['drivers/thunderbolt/apple-dpin*'], []),
    ('apple-dockchannel-uart', 'drivers/tty/serial/apple_dockchannel_uart.kunitconfig', False,
     ['drivers/tty/serial/apple_dockchannel_uart*'], []),
    ('apple-dwi-bl', 'drivers/video/backlight/apple_dwi_bl.kunitconfig', False,
     ['drivers/video/backlight/apple_dwi_bl*'], []),
    ('apple-wdt', 'drivers/watchdog/apple_wdt.kunitconfig', False, ['drivers/watchdog/apple_wdt*'], []),
    ('pmgr-pwrstate', 'drivers/pmdomain/apple/.kunitconfig.pmgr-pwrstate', False, ['drivers/pmdomain/apple/'], []),
    ('macaudio', 'sound/soc/apple/macaudio.kunitconfig', False,
     ['sound/soc/apple/', 'sound/soc/codecs/tas2764*', 'sound/core/control.c'],
     ['--timeout=180', 'apple-speaker-*']),
    ('avd', MEDIA + 'avd/tests/.kunitconfig', False, [MEDIA + 'avd/'], []),
    ('ave', MEDIA + 'ave/.kunitconfig', False, [MEDIA + 'ave/'], []),
    ('apple-dart', 'drivers/iommu/apple-dart.kunitconfig', False,
     ['drivers/iommu/apple-dart*', 'include/linux/soc/apple/dcp-v27-sleep.h'], ['apple-dart*']),
    ('jpeg', MEDIA + 'jpeg/.kunitconfig', False, [MEDIA + 'jpeg/', 'drivers/iommu/apple-dart*'], []),
    ('prores', MEDIA + 'prores/.kunitconfig', False, [MEDIA + 'prores/'], []),
    ('scaler', MEDIA + 'scaler/.kunitconfig', False, [MEDIA + 'scaler/'], []),
    ('isp', MEDIA + 'isp/.kunitconfig', False, [MEDIA + 'isp/'], []),
    ('apple-sio', 'drivers/dma/apple-sio.kunitconfig', False, ['drivers/dma/apple-sio*'], []),
    ('centauri', 'drivers/net/wireless/apple/centauri/centauri.kunitconfig', False,
     ['drivers/net/wireless/apple/centauri/'], ['apple-centauri-wifi*']),
    ('mt7932', 'drivers/net/wireless/mediatek/mt7932/mt7932.kunitconfig', False,
     ['drivers/net/wireless/mediatek/mt7932/', 'drivers/pci/controller/pcie-apple*', 'include/linux/mt7932.h',
      'include/linux/soc/apple/pci-apple-piodma.h', 'net/wireless/', 'include/net/cfg80211.h'],
     ['--kernel_args=panic_on_warn=1']),
    ('asahi', 'drivers/gpu/drm/asahi/.kunitconfig', True, ['drivers/gpu/drm/asahi/', 'include/uapi/drm/asahi_drm.h', 'rust/'], []),
    ('sep', 'drivers/soc/apple/sep.kunitconfig', True,
     ['drivers/soc/apple/*.rs', 'drivers/soc/apple/*_shim*', 'drivers/soc/apple/sep*', 'include/linux/apple-sep*',
      'include/uapi/linux/apple-sep.h', 'rust/'], ['apple_sep*']),
    ('aop', 'drivers/soc/apple/aop.kunitconfig', True, ['drivers/soc/apple/aop*', 'rust/'], ['apple_aop*']),
    ('aop-capture-gate', 'sound/soc/apple/aop_audio.kunitconfig', True,
     ['sound/soc/apple/aop_capture_gate.rs', 'sound/soc/apple/*capture-indicator*', 'include/linux/soc/apple/display.h',
      'rust/'], ['snd_soc_apple_aop_capture_gate']),
]
SMOKE = ['dcp-topology', 'asahi']
# Code every KUnit kernel builds: the smoke set covers it.
SHARED = ['include/', 'rust/', 'arch/arm64/', 'tools/testing/kunit/', 'scripts/', 'kernel/', 'mm/', 'lib/',
          'init/', 'drivers/base/', 'drivers/of/', '*/Kconfig*', 'Kconfig*', '*/Makefile', 'Makefile']
# Shared, but checked by other workflows and never built into these kernels.
IGNORE = ['arch/arm64/boot/dts/', 'scripts/dtc/', 'scripts/ci/', 'include/dt-bindings/', 'Documentation/']
SELF = ['.github/workflows/apple-build-kunit.yml', 'scripts/ci/apple-kunit.py']
BY_NAME = {s[0]: s for s in SUITES}


def match(path, pats):
    return any(path.startswith(p) if p.endswith('/') else fnmatch.fnmatchcase(path, p) for p in pats)


def includers(header):
    """Suites whose own sources #include this header."""
    name = header.split('/', 1)[1]
    name = name.split('/', 1)[1] if name.startswith('uapi/') else name
    tree = subprocess.run(['git', 'ls-files', '*.[ch]', '*.rs'], check=True, capture_output=True,
                          text=True).stdout.split()
    hits = []
    for s, _, _, paths, _ in SUITES:
        own = [p for p in paths if not p.startswith(('include/', 'rust/'))]
        for f in (f for f in tree if match(f, own)):
            with open(f, errors='replace') as fh:
                if name in fh.read():
                    hits.append(s)
                    break
    return hits


def plan(files, full=False):
    """-> (suite names in table order, reason per file)."""
    picked, why = set(), {}
    for f in files:
        if match(f, SELF):
            full = True
        hit = [s[0] for s in SUITES if match(f, s[3])]
        if not hit and f.startswith(MEDIA):
            hit = [s[0] for s in SUITES if s[1].startswith(MEDIA)]
        if not hit and f.startswith('include/') and f.endswith('.h') and not match(f, IGNORE):
            hit = includers(f)
            hit = hit if 0 < len(hit) <= 4 else SMOKE
        if not hit and match(f, SHARED) and not match(f, IGNORE):
            hit = SMOKE
        why[f] = hit
        picked.update(hit)
    if full:
        picked = set(BY_NAME)
    return [s[0] for s in SUITES if s[0] in picked], why


def matrix(names, full):
    """--full: one job per suite. Otherwise up to four suites per job, run in order in one build dir."""
    groups = [[n] for n in names] if full else [names[i:i + 4] for i in range(0, len(names), 4)]
    return {'include': [{'suite': ' '.join(g), 'rust': any(BY_NAME[n][2] for n in g)} for g in groups]}


def run(names, build_dir, jobs):
    failed, rows = [], []
    for n in names:
        _, kunitconfig, _, _, extra = BY_NAME[n]
        opts = [a for a in extra if a.startswith('--')]
        timeout = [] if any(a.startswith('--timeout') for a in opts) else ['--timeout=900']
        cmd = ['./tools/testing/kunit/kunit.py', 'run', '--arch=arm64', '--make_options', 'LLVM=1',
               f'--build_dir={build_dir}', f'--kunitconfig={kunitconfig}', f'--jobs={jobs}',
               *timeout, *opts, *[a for a in extra if not a.startswith('--')]]
        print(f'::group::KUnit {n}: {" ".join(cmd)}', flush=True)
        t = time.monotonic()
        rc = subprocess.run(cmd).returncode
        rows.append(f'| {n} | {"pass" if rc == 0 else "FAIL"} | {time.monotonic() - t:.0f} s |')
        print('::endgroup::', flush=True)
        if rc:
            print(f'::error::KUnit {n} ({kunitconfig}) failed')
            failed.append(n)
    summary = '\n'.join(['| suite | result | time |', '| --- | --- | --- |', *rows])
    print(summary)
    if os.environ.get('GITHUB_STEP_SUMMARY'):
        with open(os.environ['GITHUB_STEP_SUMMARY'], 'a') as fh:
            fh.write(summary + '\n')
    return 1 if failed else 0


def main(argv):
    if argv[:1] == ['run'] and len(argv) > 1:
        names = [n for a in argv[1:] for n in a.split()]
        bad = [n for n in names if n not in BY_NAME]
        if bad:
            sys.exit(f'unknown suite(s): {" ".join(bad)}')
        return run(names, os.environ.get('KUNIT_BUILD_DIR', '.kunit'), os.environ.get('KUNIT_JOBS', os.cpu_count()))
    if argv[:1] != ['plan']:
        sys.exit(__doc__)
    full = '--full' in argv
    if '--suites' in argv:
        names = argv[argv.index('--suites') + 1].split()
        if not names or any(n not in BY_NAME for n in names):
            sys.exit(f'--suites takes names from: {" ".join(BY_NAME)}')
        print(json.dumps(matrix([n for n in BY_NAME if n in names], full), separators=(',', ':')))
        return 0
    if '--files' in argv:
        files = open(argv[argv.index('--files') + 1]).read().split()
    elif full:
        files = []
    else:
        files = subprocess.run(['git', 'diff', '--name-only', '--no-renames', 'HEAD^1', 'HEAD'],
                               check=True, capture_output=True, text=True).stdout.split()
    names, why = plan(files, full)
    for f, hit in why.items():
        print(f'{f}: {" ".join(hit) or "-"}', file=sys.stderr)
    print(json.dumps(matrix(names, full), separators=(',', ':')))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
