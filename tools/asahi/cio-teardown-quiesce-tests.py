#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Verify ACIO reboot, shutdown, and remove teardown work quiescence and lock order.

Extracts the production apple_cio_quiesce_works(), apple_cio_reboot_notify(),
apple_cio_shutdown(), and apple_cio_remove() bodies from
drivers/thunderbolt/apple.c and compiles them with ASan/UBSan against a
deterministic lock/work model.

- apple_cio_shutdown() sets removing and clears link_lost_* under acio->lock,
  drains all five asynchronous works outside acio->lock (with sleep_dp_undo_work
  strictly before sleep_restart_work), and only then stops the router under
  acio->lock with target_cable_info cleared.
- apple_cio_reboot_notify() performs the same work quiescence outside acio->lock
  before calling apple_cio_stop(), avoiding both an in-flight sleep_dp_undo_work
  race and an ABBA deadlock when pcie_tunnel_work notifies the switch into
  acio->lock.
- apple_cio_remove() unregisters notifiers, drains all five works outside
  acio->lock, unregisters the switch, and stops with APPLE_CIO_AWAKE_FORCE.
"""
import argparse
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DRIVER = 'drivers/thunderbolt/apple.c'

MUTATIONS = {
    'shutdown-skips-dp-undo': (
        'apple_cio_quiesce_works',
        '\tdisable_work_sync(&acio->sleep_dp_undo_work);\n',
        '',
    ),
    'undo-after-restart': (
        'apple_cio_quiesce_works',
        '\tdisable_work_sync(&acio->sleep_dp_undo_work);\n'
        '\tdisable_delayed_work_sync(&acio->sleep_restart_work);\n',
        '\tdisable_delayed_work_sync(&acio->sleep_restart_work);\n'
        '\tdisable_work_sync(&acio->sleep_dp_undo_work);\n',
    ),
    'reboot-skips-quiesce': (
        'apple_cio_reboot_notify',
        '\tapple_cio_quiesce_works(acio);\n',
        '',
    ),
}


def show(ref, path):
    if ref:
        return subprocess.check_output(
            ['git', 'show', f'{ref}:{path}'], cwd=ROOT, text=True)
    return (ROOT / path).read_text()


def function(source, name):
    m = re.search(r'^static (?:int|void) ' + re.escape(name) +
                  r'\([^;]+?\{.*?\n\}', source, re.M | re.S)
    assert m, f'function not found: {name}'
    return m.group()


PREFIX = r'''
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NOTIFY_DONE 0
#define container_of(ptr, type, member) \
	((type *)((char *)(ptr) - __builtin_offsetof(type, member)))

struct mutex {
	const char *name;
	bool held;
};

struct work_struct {
	const char *name;
	int disabled;
	int disable_order;
	void (*inflight)(void);
};

struct delayed_work {
	struct work_struct work;
};

struct notifier_block {
	const char *name;
	int unregistered;
};

struct apple_cio_hw {
	bool strict_power_cycle;
	bool stop_at_reboot;
};

struct typec_thunderbolt_switch_dev {
	int unregistered;
};

enum apple_cio_awake {
	APPLE_CIO_AWAKE_KEEP,
	APPLE_CIO_AWAKE_HOLD,
	APPLE_CIO_AWAKE_FORCE,
};

struct apple_cio {
	const struct apple_cio_hw *hw;
	struct mutex lock;
	bool removing;
	bool link_lost_restart;
	bool link_lost_recheck;
	uint32_t current_cable_info;
	uint32_t target_cable_info;
	struct notifier_block reboot_notifier;
	struct notifier_block pcie_notifier;
	struct notifier_block pm_notifier;
	struct notifier_block pm_notifier_check;
	struct notifier_block pm_notifier_s2idle;
	struct notifier_block pm_notifier_dp;
	struct work_struct sleep_dp_undo_work;
	struct delayed_work sleep_restart_work;
	struct delayed_work resume_link_work;
	struct delayed_work link_lost_work;
	struct delayed_work pcie_tunnel_work;
	struct typec_thunderbolt_switch_dev *tbt_switch;
};

struct platform_device {
	struct apple_cio *drvdata;
};

static const struct apple_cio_hw apple_cio_t8132_hw = {};
static struct apple_cio g_acio;
static struct typec_thunderbolt_switch_dev g_switch;
static int g_seq;
static int g_stop_calls;
static enum apple_cio_awake g_stop_awake;
static uint32_t g_stop_target_cable_info;
static bool g_stop_saw_all_disabled;
static bool g_dp_undo_ran;
static bool g_pcie_notify_ran;

static void fail(const char *msg, int line)
{
	fprintf(stderr, "FAIL line %d: %s\n", line, msg);
	exit(1);
}

#define CHECK(cond) do { if (!(cond)) fail(#cond, __LINE__); } while (0)

static void mutex_lock(struct mutex *m)
{
	if (m->held)
		fail("recursive/deadlock mutex_lock", __LINE__);
	m->held = true;
}

static void mutex_unlock(struct mutex *m)
{
	if (!m->held)
		fail("unlock of unheld mutex", __LINE__);
	m->held = false;
}

static inline void mutex_cleanup(struct mutex **mp)
{
	if (*mp)
		mutex_unlock(*mp);
}

#define _CAT2(a, b) a##b
#define _CAT(a, b) _CAT2(a, b)
#define guard(mutex) \
	struct mutex *_CAT(_g_, __LINE__) __attribute__((cleanup(mutex_cleanup))) = _guard_lock
static struct mutex *_guard_lock(struct mutex *m)
{
	mutex_lock(m);
	return m;
}

#define scoped_guard(mutex, m) \
	for (struct mutex *_sg __attribute__((cleanup(mutex_cleanup))) = _guard_lock(m), \
	     *_once = (struct mutex *)1; _once; _once = NULL)

static struct apple_cio *platform_get_drvdata(struct platform_device *pdev)
{
	return pdev->drvdata;
}

static void unregister_reboot_notifier(struct notifier_block *nb)
{
	CHECK(!g_acio.lock.held);
	nb->unregistered = ++g_seq;
}

static void apple_pcie_tunnel_unregister_notifier(struct notifier_block *nb)
{
	CHECK(!g_acio.lock.held);
	nb->unregistered = ++g_seq;
}

static void unregister_pm_notifier(struct notifier_block *nb)
{
	CHECK(!g_acio.lock.held);
	nb->unregistered = ++g_seq;
}

static bool disable_work_sync(struct work_struct *w)
{
	if (g_acio.lock.held)
		fail("disable_work_sync called under acio->lock", __LINE__);
	if (!g_acio.removing)
		fail("disable_work_sync before removing=true", __LINE__);
	if (g_acio.link_lost_restart || g_acio.link_lost_recheck)
		fail("disable_work_sync before clearing link_lost_*", __LINE__);
	if (w->inflight) {
		void (*fn)(void) = w->inflight;
		w->inflight = NULL;
		fn();
	}
	w->disabled++;
	w->disable_order = ++g_seq;
	return false;
}

static bool disable_delayed_work_sync(struct delayed_work *dw)
{
	return disable_work_sync(&dw->work);
}

static void typec_thunderbolt_switch_unregister(struct typec_thunderbolt_switch_dev *sw)
{
	CHECK(!g_acio.lock.held);
	CHECK(g_acio.pcie_tunnel_work.work.disabled > 0);
	sw->unregistered = ++g_seq;
}

/* linux#6133: teardown also drops the idle-port standby domain, under acio->lock
 * and after the ACIO itself is stopped. */
static int g_standby_stop_calls;
static void apple_cio_standby_stop(struct apple_cio *acio)
{
	CHECK(acio->lock.held);
	g_standby_stop_calls++;
}

static int apple_cio_stop(struct apple_cio *acio, enum apple_cio_awake awake)
{
	CHECK(acio->lock.held);
	/* Mirror apple_cio_stop_pcie_tunnel() -> cancel_delayed_work_sync(&pcie_tunnel_work):
	 * if pcie_tunnel_work was not already disabled outside acio->lock and is in flight,
	 * waiting for it under acio->lock deadlocks when it notifies the switch into acio->lock. */
	if (acio->pcie_tunnel_work.work.inflight) {
		void (*fn)(void) = acio->pcie_tunnel_work.work.inflight;
		acio->pcie_tunnel_work.work.inflight = NULL;
		fn();
	}
	g_stop_calls++;
	g_stop_awake = awake;
	g_stop_target_cable_info = acio->target_cable_info;
	g_stop_saw_all_disabled =
		acio->sleep_dp_undo_work.disabled > 0 &&
		acio->sleep_restart_work.work.disabled > 0 &&
		acio->resume_link_work.work.disabled > 0 &&
		acio->link_lost_work.work.disabled > 0 &&
		acio->pcie_tunnel_work.work.disabled > 0;
	acio->current_cable_info = 0;
	return 0;
}
'''

MAIN = r'''
static void reset_acio(const struct apple_cio_hw *hw)
{
	memset(&g_acio, 0, sizeof(g_acio));
	memset(&g_switch, 0, sizeof(g_switch));
	g_acio.hw = hw;
	g_acio.lock.name = "acio->lock";
	g_acio.tbt_switch = &g_switch;
	g_acio.sleep_dp_undo_work.name = "sleep_dp_undo_work";
	g_acio.sleep_restart_work.work.name = "sleep_restart_work";
	g_acio.resume_link_work.work.name = "resume_link_work";
	g_acio.link_lost_work.work.name = "link_lost_work";
	g_acio.pcie_tunnel_work.work.name = "pcie_tunnel_work";
	g_seq = 0;
	g_stop_calls = 0;
	g_stop_awake = APPLE_CIO_AWAKE_KEEP;
	g_stop_target_cable_info = 0;
	g_stop_saw_all_disabled = false;
	g_dp_undo_ran = false;
	g_pcie_notify_ran = false;
}

static void inflight_dp_undo(void)
{
	CHECK(!g_acio.lock.held);
	CHECK(g_stop_calls == 0);
	/* sleep_dp_undo_work acquires acio->lock during teardown. */
	mutex_lock(&g_acio.lock);
	CHECK(g_acio.removing);
	mutex_unlock(&g_acio.lock);
	g_dp_undo_ran = true;
}

static void inflight_pcie_tunnel_notify(void)
{
	/* pcie_tunnel_work notifies tbt_switch which calls .set -> acio->lock. */
	mutex_lock(&g_acio.lock);
	CHECK(g_acio.removing);
	mutex_unlock(&g_acio.lock);
	g_pcie_notify_ran = true;
}

static void case_shutdown_quiesces_all_works(void)
{
	static const struct apple_cio_hw strict_hw = { .strict_power_cycle = true };
	struct platform_device pdev = { .drvdata = &g_acio };

	reset_acio(&strict_hw);
	g_acio.current_cable_info = 0x1;
	g_acio.target_cable_info = 0x1;
	g_acio.link_lost_restart = true;
	g_acio.link_lost_recheck = true;
	g_acio.sleep_dp_undo_work.inflight = inflight_dp_undo;
	g_acio.pcie_tunnel_work.work.inflight = inflight_pcie_tunnel_notify;

	apple_cio_shutdown(&pdev);

	CHECK(!g_acio.lock.held);
	CHECK(g_acio.removing);
	CHECK(g_dp_undo_ran);
	CHECK(g_pcie_notify_ran);
	CHECK(g_stop_calls == 1);
	CHECK(g_stop_awake == APPLE_CIO_AWAKE_HOLD);
	CHECK(g_stop_target_cable_info == 0);
	CHECK(g_stop_saw_all_disabled);
	CHECK(g_acio.sleep_dp_undo_work.disable_order <
	      g_acio.sleep_restart_work.work.disable_order);
}

static void case_shutdown_skips_non_strict(void)
{
	static const struct apple_cio_hw non_strict_hw = { .strict_power_cycle = false };
	struct platform_device pdev = { .drvdata = &g_acio };

	reset_acio(&non_strict_hw);
	g_acio.current_cable_info = 0x1;
	apple_cio_shutdown(&pdev);
	CHECK(!g_acio.removing && g_stop_calls == 0);
}

static void case_reboot_notify_quiesces_outside_lock(void)
{
	static const struct apple_cio_hw reboot_hw = { .stop_at_reboot = true };

	reset_acio(&reboot_hw);
	g_acio.current_cable_info = 0x1;
	g_acio.target_cable_info = 0xdead;
	g_acio.link_lost_restart = true;
	g_acio.link_lost_recheck = true;
	g_acio.sleep_dp_undo_work.inflight = inflight_dp_undo;
	g_acio.pcie_tunnel_work.work.inflight = inflight_pcie_tunnel_notify;

	CHECK(apple_cio_reboot_notify(&g_acio.reboot_notifier, 0, NULL) == NOTIFY_DONE);

	CHECK(!g_acio.lock.held);
	CHECK(g_acio.removing);
	CHECK(g_dp_undo_ran);
	CHECK(g_pcie_notify_ran);
	CHECK(g_stop_calls == 1);
	CHECK(g_stop_awake == APPLE_CIO_AWAKE_HOLD);
	CHECK(g_stop_target_cable_info == 0xdead);
	CHECK(g_stop_saw_all_disabled);
	CHECK(g_acio.sleep_dp_undo_work.disable_order <
	      g_acio.sleep_restart_work.work.disable_order);
}

static void case_remove_quiesces_after_notifiers(void)
{
	static const struct apple_cio_hw rm_hw = { .stop_at_reboot = true };
	struct platform_device pdev = { .drvdata = &g_acio };

	reset_acio(&rm_hw);
	g_acio.current_cable_info = 0x1;
	g_acio.sleep_dp_undo_work.inflight = inflight_dp_undo;
	g_acio.pcie_tunnel_work.work.inflight = inflight_pcie_tunnel_notify;

	apple_cio_remove(&pdev);

	CHECK(!g_acio.lock.held);
	CHECK(g_acio.removing);
	CHECK(g_dp_undo_ran);
	CHECK(g_pcie_notify_ran);
	CHECK(g_stop_calls == 1);
	CHECK(g_stop_awake == APPLE_CIO_AWAKE_FORCE);
	CHECK(g_stop_saw_all_disabled);
	CHECK(g_acio.pm_notifier.unregistered <
	      g_acio.sleep_dp_undo_work.disable_order);
	CHECK(g_acio.sleep_dp_undo_work.disable_order <
	      g_acio.sleep_restart_work.work.disable_order);
	CHECK(g_acio.pcie_tunnel_work.work.disable_order <
	      g_switch.unregistered);
}

int main(void)
{
	case_shutdown_quiesces_all_works();
	case_shutdown_skips_non_strict();
	case_reboot_notify_quiesces_outside_lock();
	case_remove_quiesces_after_notifiers();
	printf("cio-teardown-quiesce: 4 cases passed\n");
	return 0;
}
'''


def build(ref, mutation):
    source = show(ref, DRIVER)
    names = ('apple_cio_reboot_notify', 'apple_cio_shutdown', 'apple_cio_remove')
    funcs = {}
    if 'static void apple_cio_quiesce_works(' in source:
        funcs['apple_cio_quiesce_works'] = function(source, 'apple_cio_quiesce_works')
    for n in names:
        funcs[n] = function(source, n)
    if mutation:
        fname, old, new = MUTATIONS[mutation]
        if fname not in funcs or old not in funcs[fname]:
            raise SystemExit(f'mutation {mutation}: pattern not found in {fname}')
        funcs[fname] = funcs[fname].replace(old, new, 1)
    ordered = [funcs[n] for n in ('apple_cio_quiesce_works',) + names if n in funcs]
    return PREFIX + '\n\n'.join(ordered) + '\n' + MAIN


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--out', type=Path, help='keep build and result files here')
    parser.add_argument('--cc', default='cc')
    parser.add_argument('--old-ref', help='compile the functions from this revision')
    parser.add_argument('--mutation', choices=sorted(MUTATIONS),
                        help='apply a named mutation and expect failure')
    args = parser.parse_args()
    code = build(args.old_ref, args.mutation)

    def run(out):
        out.mkdir(parents=True, exist_ok=True)
        cfile, exe = out / 'cio-teardown-quiesce.c', out / 'cio-teardown-quiesce'
        cfile.write_text(code)
        subprocess.run([args.cc, '-std=gnu11', '-O1', '-g', '-Wall', '-Wextra', '-Werror',
                        '-Wno-unused-parameter', '-Wno-unused-function',
                        '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                        str(cfile), '-o', str(exe)], check=True)
        res = subprocess.run([str(exe)], capture_output=True, text=True)
        print(res.stdout + res.stderr, end='')
        return res.returncode

    if args.out:
        return run(args.out)
    with tempfile.TemporaryDirectory(prefix='cio-teardown-quiesce-') as out:
        return run(Path(out))


if __name__ == '__main__':
    raise SystemExit(main())
