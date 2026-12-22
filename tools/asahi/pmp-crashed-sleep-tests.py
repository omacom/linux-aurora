#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""A crashed PMP turns a deep sleep into a light one, or refuses it when it's too late.

The crash hook, the veto, its registration and the late suspend callback are
extracted from pmp-export.c; the sleep driver, the firmware and the locks are
stubs. Each mutation must fail the same checks.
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
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define guard(x) (void)
#define scoped_guard(...)
#define dev_warn(dev, ...) ((void)(dev))
#define dev_err(dev, ...) ((void)(dev))
#define dev_info(dev, ...) ((void)(dev))
#define dev_err_probe(dev, e, ...) ((void)(dev), (e))
static int idled, notifiers, veto_ret;
static bool via_firmware = true;
static struct device pmp, *pmp_device;
static const void *pmp_data;
static struct notifier_block apple_pmp_pm_nb;
static bool (*vetoes)(struct device *dev);
static int devm_apple_sleep_deep_veto(struct device *d, bool (*v)(struct device *dev))
{ (void)d; if (veto_ret) return veto_ret; vetoes = v; return 0; }
static void register_pm_notifier(struct notifier_block *nb) { (void)nb; notifiers++; }
static bool pmp_asleep, pmp_restore_failed, pmp_crashed;
static int pmp_lock;
static struct apple_pmp_commit_stop pmp_commit;
static bool pm_suspend_via_firmware(void) { return via_firmware; }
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
	/* No veto, no PMP: the probe fails, and nothing is left registered. */
	veto_ret = -ENOMEM;
	assert(apple_pmp_register(&pmp, &pmp) == -ENOMEM && !pmp_data && !pmp_device && !notifiers);
	veto_ret = 0;
	assert(apple_pmp_register(&pmp, &pmp) == 0 && pmp_data && pmp_device && notifiers == 1);

	/* Healthy: deep sleep is allowed, and the PMP idles for it. */
	assert(vetoes && !vetoes(&pmp));
	assert(apple_pmp_suspend_late(&pmp) == 0 && idled == 1 && pmp_asleep);
	pmp_asleep = false;

	/* Crashed in the dark wake: the veto isn't asked again, the late callback refuses. */
	apple_pmp_firmware_crashed();
	assert(apple_pmp_suspend_late(&pmp) == -EIO && idled == 1 && !pmp_asleep);

	/* Every later deep sleep is vetoed, and the light one in its place goes through. */
	assert(vetoes(&pmp) && vetoes(&pmp));
	via_firmware = false;
	assert(apple_pmp_suspend_late(&pmp) == 0 && idled == 1);

	/* Crashed between its start and the registration: still known. */
	pmp_data = NULL;
	assert(apple_pmp_register(&pmp, &pmp) == 0 && vetoes(&pmp));
	return 0;
}
"""

MUTATIONS = {
    "crash not recorded": ("WRITE_ONCE(pmp_crashed, true)", "(void)0"),
    "veto never given": ("return READ_ONCE(pmp_crashed)", "return false"),
    "veto always given": ("return READ_ONCE(pmp_crashed)", "return true"),
    "veto not registered": ("devm_apple_sleep_deep_veto(dev, apple_pmp_vetoes_deep)", "0"),
    "failed registration left behind": ("pmp_data = NULL;", ""),
    "crash forgotten at registration": ("pmp_data = data;", "pmp_data = data; pmp_crashed = false;"),
    "late callback doesn't check": ("if (READ_ONCE(pmp_crashed))", "if (0)"),
    "light sleep refused too": ("if (!pm_suspend_via_firmware())\n\t\treturn 0;", ""),
}


def passes(code, tmp):
    (tmp / "t.c").write_text(STUBS + code + CHECKS)
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused",
                    "-fsanitize=address,undefined", "-o", tmp / "t", tmp / "t.c"], check=True)
    return subprocess.run([tmp / "t"], capture_output=True).returncode == 0


def main():
    code = (function("void apple_pmp_firmware_crashed(") +
            function("static bool apple_pmp_vetoes_deep(") +
            function("int apple_pmp_register(") +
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
