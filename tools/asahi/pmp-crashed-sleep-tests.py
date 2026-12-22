#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""A crashed PMP refuses deep sleep, and only deep sleep.

The crash hook, the PM notifier and the late suspend callback are extracted from
pmp-export.c; the PM core, the firmware and the locks are stubs. Each mutation
must fail the same checks.
"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SOURCE = (ROOT / "drivers/soc/apple/pmp-export.c").read_text()


def function(signature):
    start = SOURCE.index(signature)
    end = SOURCE.index("{", start) + 1
    depth = 1
    while depth:
        depth += (SOURCE[end] == "{") - (SOURCE[end] == "}")
        end += 1
    return SOURCE[start:end] + "\n"


STUBS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint32_t u32;
struct device { int unused; };
struct notifier_block { int unused; };
struct apple_pmp_commit_stop { size_t count; };
enum { PM_HIBERNATION_PREPARE = 1, PM_POST_HIBERNATION, PM_SUSPEND_PREPARE, PM_POST_SUSPEND,
       PM_POST_RESTORE = 6 };
#define NOTIFY_DONE 0
#define notifier_from_errno(e) (e)
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define guard(x) (void)
#define scoped_guard(...)
#define dev_warn(dev, ...) ((void)(dev), warnings++)
#define dev_err(dev, ...) ((void)(dev))
#define dev_info(dev, ...) ((void)(dev))
#define dev_err_probe(dev, e, ...) ((void)(dev), (e))
static int warnings, idled;
static bool s2idle, no_platform, via_firmware = true;
static struct device pmp, *pmp_device = &pmp;
static const void *pmp_data = &pmp;
static bool pmp_asleep, pmp_restore_failed, pmp_crashed;
static int pmp_lock;
static struct apple_pmp_commit_stop pmp_commit;
static bool pm_suspend_default_s2idle(void) { return s2idle; }
static bool pm_suspend_no_platform(void) { return no_platform; }
static bool pm_suspend_via_firmware(void) { return via_firmware; }
static bool pm_hibernate_restored_cold(void) { return false; }
static struct device *pmp_dart(struct device *d) { return d; }
static void put_device(struct device *d) { (void)d; }
static int apple_dart_display_restore(struct device *d) { (void)d; return 0; }
static void apple_dart_display_unpowered(struct device *d) { (void)d; }
static void apple_pmp_fail_restore(const void *d, int e) { (void)d; (void)e; }
static int apple_pmp_restore(const void *d) { (void)d; return 0; }
static void apple_pmp_report_wake(struct device *d, bool l) { (void)d; (void)l; }
static void apple_pmp_report_sleep(struct device *d, bool c) { (void)d; (void)c; }
static bool apple_pmp_stop_late(struct device *d) { (void)d; return false; }
static bool apple_sleep_dry_run(void) { return false; }
static bool apple_sleep_commit_stops_coprocs(void) { return true; }
static bool apple_pmp_commit_available(struct device *d) { (void)d; return true; }
static int apple_pmp_commit_prepare(struct device *d) { (void)d; idled++; return 0; }
static int apple_pmp_sleep(const void *d) { (void)d; idled++; return 0; }
static int apple_pmp_sleep_prepare(const void *d, struct apple_pmp_commit_stop *c)
{ (void)d; (void)c; return 0; }
"""

CHECKS = r"""
int main(void)
{
	struct notifier_block nb;

	/* Healthy: nothing refused. */
	assert(apple_pmp_pm_notify(&nb, PM_SUSPEND_PREPARE, NULL) == NOTIFY_DONE);
	assert(apple_pmp_suspend_late(&pmp) == 0 && idled == 1 && pmp_asleep);
	pmp_asleep = false;

	/* Crashed in the dark wake: the notifier doesn't run again, the late callback refuses. */
	apple_pmp_firmware_crashed();
	assert(apple_pmp_suspend_late(&pmp) == -EIO && idled == 1 && !pmp_asleep);

	/* The next deep sleep is refused at once, and says so. */
	assert(apple_pmp_pm_notify(&nb, PM_SUSPEND_PREPARE, NULL) == -EBUSY && warnings == 1);
	pmp_device = NULL;
	assert(apple_pmp_pm_notify(&nb, PM_SUSPEND_PREPARE, NULL) == -EBUSY && warnings == 1);
	pmp_device = &pmp;

	/* The end of a sleep, suspend-to-idle and the core's own tests aren't. */
	assert(apple_pmp_pm_notify(&nb, PM_POST_SUSPEND, NULL) == NOTIFY_DONE);
	s2idle = true;
	assert(apple_pmp_pm_notify(&nb, PM_SUSPEND_PREPARE, NULL) == NOTIFY_DONE);
	via_firmware = false;
	assert(apple_pmp_suspend_late(&pmp) == 0 && idled == 1);
	s2idle = false;
	no_platform = true;
	assert(apple_pmp_pm_notify(&nb, PM_SUSPEND_PREPARE, NULL) == NOTIFY_DONE);
	return 0;
}
"""

MUTATIONS = {
    "crash not recorded": ("WRITE_ONCE(pmp_crashed, true)", "(void)0"),
    "notifier doesn't refuse": ("return notifier_from_errno(-EBUSY)", "return NOTIFY_DONE"),
    "s2idle refused too": ("!pm_suspend_default_s2idle() && ", ""),
    "refused after the sleep": ("action == PM_SUSPEND_PREPARE && ", ""),
    "late callback doesn't check": ("if (READ_ONCE(pmp_crashed))", "if (0)"),
}


def passes(code, tmp):
    (tmp / "t.c").write_text(STUBS + code + CHECKS)
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused",
                    "-fsanitize=address,undefined", "-o", tmp / "t", tmp / "t.c"], check=True)
    return subprocess.run([tmp / "t"], capture_output=True).returncode == 0


def main():
    code = (function("void apple_pmp_firmware_crashed(") +
            function("static int apple_pmp_pm_notify(") +
            function("static int apple_pmp_suspend_late("))
    with tempfile.TemporaryDirectory(prefix="pmp-crashed-") as directory:
        tmp = Path(directory)
        assert passes(code, tmp), "production code fails its checks"
        for name, (old, new) in MUTATIONS.items():
            assert code.count(old) == 1, f"{name}: {old!r} found {code.count(old)} times"
            assert not passes(code.replace(old, new), tmp), f"not caught: {name}"
    print(f"ok: 1 production run, {len(MUTATIONS)} mutations caught")


if __name__ == "__main__":
    main()
