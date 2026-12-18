#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Check usb_register_bus() / usb_deregister_bus() serialization with usb_bus_idr_lock.

The production usb_register_bus() and usb_deregister_bus() from
drivers/usb/core/hcd.c are extracted unchanged and compiled under ASan/UBSan
against a deterministic model of usb_bus_idr, usb_bus_idr_lock, usb_notifier_list,
and usbmon (mon_init / mon_exit / mon_bus_add / mon_bus_remove / sysfs usbmonN).

Cases covered:
- Concurrent usb_deregister_bus(bus1) and usb_register_bus(bus2): bus2 must not
  reuse bus1's busnum before USB_BUS_REMOVE has destroyed /class/usbmon/usbmonN.
- Concurrent usb_deregister_bus(bus1) and modular mon_init(): mon_init() walks
  usb_bus_idr and registers mon_nb under usb_bus_idr_lock, so USB_BUS_REMOVE
  must not run outside usb_bus_idr_lock before idr_remove() (otherwise mon_init
  attaches usbmonN to a dying bus that never receives USB_BUS_REMOVE).
- Concurrent usb_register_bus(bus1) and modular mon_init(): USB_BUS_ADD must
  run under usb_bus_idr_lock so mon_init() cannot attach to bus1 during the IDR
  walk and then receive USB_BUS_ADD for the same bus (duplicate usbmonN).
- Exact lock and IDR invariants: usb_notify_add_bus() and usb_notify_remove_bus()
  run with usb_bus_idr_lock held while bus->busnum is present in usb_bus_idr.
- Error path and lock order: idr_alloc() exhaustion unlocks cleanly without
  notifying; lock graph usb_bus_idr_lock -> usb_notifier_rwsem -> mon_lock is
  acyclic across register, deregister, mon_init(), and mon_exit().

--old-ref REV compiles drivers/usb/core/hcd.c from REV and expects failure
(9250adf4c15e8: usb_deregister_bus() recycles busnum before USB_BUS_REMOVE,
and usb_register_bus() releases usb_bus_idr_lock before USB_BUS_ADD).
--mutation NAME mutates the production source and expects failure.
"""
import argparse
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HCD = 'drivers/usb/core/hcd.c'


def show(ref, path):
    if not ref:
        return (ROOT / path).read_text()
    return subprocess.run(
        ['git', '-C', str(ROOT), 'show', f'{ref}:{path}'],
        check=True,
        capture_output=True,
        text=True,
    ).stdout


def extract_hcd_bus_funcs(source):
    m_start = re.search(r'^static int usb_register_bus\s*\(', source, re.M)
    if not m_start:
        raise ValueError('hcd.c: usb_register_bus not found')
    m_end = re.search(r'^static int register_root_hub\s*\(', source[m_start.start():], re.M)
    if not m_end:
        raise ValueError('hcd.c: register_root_hub not found after usb_deregister_bus')
    chunk = source[m_start.start():m_start.start() + m_end.start()]
    # Drop trailing doc-comment belonging to register_root_hub.
    idx = chunk.rfind('/**')
    if idx != -1 and 'register_root_hub' in chunk[idx:]:
        chunk = chunk[:idx]
    return chunk


def apply_mutation(body, mutation):
    if not mutation:
        return body
    if mutation == 'notify-remove-unlocked':
        old = ('\tmutex_lock(&usb_bus_idr_lock);\n'
               '\tusb_notify_remove_bus(bus);\n'
               '\tidr_remove(&usb_bus_idr, bus->busnum);\n'
               '\tmutex_unlock(&usb_bus_idr_lock);')
        new = ('\tusb_notify_remove_bus(bus);\n'
               '\tmutex_lock(&usb_bus_idr_lock);\n'
               '\tidr_remove(&usb_bus_idr, bus->busnum);\n'
               '\tmutex_unlock(&usb_bus_idr_lock);')
        if old not in body:
            raise SystemExit(f'mutation {mutation}: target pattern not found')
        return body.replace(old, new, 1)
    if mutation == 'notify-add-unlocked':
        old = ('\tusb_notify_add_bus(bus);\n'
               '\tmutex_unlock(&usb_bus_idr_lock);')
        new = ('\tmutex_unlock(&usb_bus_idr_lock);\n'
               '\tusb_notify_add_bus(bus);')
        if old not in body:
            raise SystemExit(f'mutation {mutation}: target pattern not found')
        return body.replace(old, new, 1)
    if mutation == 'idr-remove-before-notify':
        old = ('\tusb_notify_remove_bus(bus);\n'
               '\tidr_remove(&usb_bus_idr, bus->busnum);')
        new = ('\tidr_remove(&usb_bus_idr, bus->busnum);\n'
               '\tusb_notify_remove_bus(bus);')
        if old not in body:
            raise SystemExit(f'mutation {mutation}: target pattern not found')
        return body.replace(old, new, 1)
    raise SystemExit(f'unknown mutation: {mutation}')


HARNESS_PREFIX = r'''
#include <errno.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define E2BIG 7
#define GFP_KERNEL 0
#define USB_MAXBUS 8

struct device {
	const char *name;
};

struct usb_bus {
	struct device *controller;
	int busnum;
	void *mon_bus;
};

struct idr {
	struct usb_bus *slots[USB_MAXBUS + 1];
};

enum lock_id {
	LOCK_IDR = 0,
	LOCK_NOTIFIER = 1,
	LOCK_MON = 2,
	LOCK_MAX = 3,
};

struct mutex {
	enum lock_id id;
	int held;
};

static const char *const usbcore_name __attribute__((unused)) = "usbcore";
static struct idr usb_bus_idr;
static struct mutex usb_bus_idr_lock = { .id = LOCK_IDR };
static struct mutex usb_notifier_rwsem = { .id = LOCK_NOTIFIER };
static struct mutex mon_lock = { .id = LOCK_MON };

static enum lock_id lock_stack[LOCK_MAX];
static int lock_depth;
static bool lock_edge[LOCK_MAX][LOCK_MAX];
static bool lock_cycle_seen;

#define CHECK(cond, msg) do { \
	if (!(cond)) { \
		fprintf(stderr, "FAIL line %d: %s\n", __LINE__, (msg)); \
		exit(1); \
	} \
} while (0)

static bool lock_has_path(int src, int dst)
{
	int q[LOCK_MAX];
	bool vis[LOCK_MAX] = { false };
	int head = 0, tail = 0;

	q[tail++] = src;
	vis[src] = true;
	while (head < tail) {
		int cur = q[head++];
		if (cur == dst)
			return true;
		for (int nxt = 0; nxt < LOCK_MAX; nxt++) {
			if (lock_edge[cur][nxt] && !vis[nxt]) {
				vis[nxt] = true;
				q[tail++] = nxt;
			}
		}
	}
	return false;
}

static void raw_lock(struct mutex *m)
{
	CHECK(!m->held, "recursive mutex acquisition");
	for (int i = 0; i < lock_depth; i++) {
		int outer = lock_stack[i];
		if (lock_has_path(m->id, outer))
			lock_cycle_seen = true;
		lock_edge[outer][m->id] = true;
	}
	CHECK(lock_depth < LOCK_MAX, "lock stack overflow");
	lock_stack[lock_depth++] = m->id;
	m->held = 1;
}

static void raw_unlock(struct mutex *m)
{
	CHECK(m->held, "unlock of unheld mutex");
	CHECK(lock_depth > 0 && lock_stack[lock_depth - 1] == m->id,
	      "non-LIFO mutex unlock");
	m->held = 0;
	lock_depth--;
}

/* Hooks to deterministically interleave a second CPU at unlocked boundaries. */
typedef void (*hook_fn)(void);
static hook_fn on_idr_unlock_hook;
static hook_fn after_notify_remove_hook;
static hook_fn after_notify_add_hook;

static void mutex_lock(struct mutex *m)
{
	raw_lock(m);
}

static void mutex_unlock(struct mutex *m)
{
	raw_unlock(m);
	if (m == &usb_bus_idr_lock && on_idr_unlock_hook) {
		hook_fn fn = on_idr_unlock_hook;
		on_idr_unlock_hook = NULL;
		fn();
	}
}

static int idr_alloc(struct idr *idr, void *ptr, int start, int end, int gfp)
{
	(void)gfp;
	CHECK(usb_bus_idr_lock.held, "idr_alloc without usb_bus_idr_lock");
	for (int id = start; id < end; id++) {
		if (!idr->slots[id]) {
			idr->slots[id] = ptr;
			return id;
		}
	}
	return -ENOSPC;
}

static void *idr_remove(struct idr *idr, unsigned long id)
{
	CHECK(usb_bus_idr_lock.held, "idr_remove without usb_bus_idr_lock");
	CHECK(id >= 1 && id < USB_MAXBUS, "idr_remove invalid busnum");
	void *old = idr->slots[id];
	idr->slots[id] = NULL;
	return old;
}

static void *idr_find(const struct idr *idr, unsigned long id)
{
	if (id < 1 || id >= USB_MAXBUS)
		return NULL;
	return idr->slots[id];
}

#define pr_err(...) ((void)0)
#define dev_info(...) ((void)0)

/* Modeled usbmon + sysfs /class/usbmon/usbmonN state */
struct mon_bus {
	struct usb_bus *u_bus;
	int busnum;
	bool bin_inited;
};

static bool mon_nb_registered;
static struct usb_bus *sysfs_usbmon[USB_MAXBUS + 1];
static int sysfs_dup_count;
static int mon_attach_total;
static int mon_remove_total;
static int mon_remove_missing_mbus;
static int notify_add_calls;
static int notify_remove_calls;
static int notify_add_without_lock;
static int notify_remove_without_lock;
static int notify_add_missing_idr;
static int notify_remove_missing_idr;

static void mon_bus_init(struct usb_bus *ubus)
{
	struct mon_bus *mbus = calloc(1, sizeof(*mbus));
	CHECK(mbus != NULL, "calloc mon_bus");
	mbus->u_bus = ubus;
	mbus->busnum = ubus->busnum;
	if (sysfs_usbmon[ubus->busnum] != NULL) {
		sysfs_dup_count++;
		mbus->bin_inited = false;
	} else {
		sysfs_usbmon[ubus->busnum] = ubus;
		mbus->bin_inited = true;
	}
	ubus->mon_bus = mbus;
	raw_lock(&mon_lock);
	mon_attach_total++;
	raw_unlock(&mon_lock);
}

static void mon_bus_add(struct usb_bus *ubus)
{
	mon_bus_init(ubus);
	raw_lock(&mon_lock);
	raw_unlock(&mon_lock);
}

static void mon_bus_remove(struct usb_bus *ubus)
{
	struct mon_bus *mbus = ubus->mon_bus;
	if (!mbus) {
		mon_remove_missing_mbus++;
		return;
	}
	raw_lock(&mon_lock);
	if (mbus->bin_inited) {
		CHECK(sysfs_usbmon[mbus->busnum] == ubus,
		      "mon_bin_del destroying wrong bus sysfs entry");
		sysfs_usbmon[mbus->busnum] = NULL;
	}
	ubus->mon_bus = NULL;
	free(mbus);
	mon_remove_total++;
	raw_unlock(&mon_lock);
}

static void mon_init(void)
{
	raw_lock(&usb_bus_idr_lock);
	for (int id = 1; id < USB_MAXBUS; id++) {
		if (usb_bus_idr.slots[id])
			mon_bus_init(usb_bus_idr.slots[id]);
	}
	raw_lock(&usb_notifier_rwsem);
	mon_nb_registered = true;
	raw_unlock(&usb_notifier_rwsem);
	raw_unlock(&usb_bus_idr_lock);
}

static void mon_exit(void)
{
	raw_lock(&usb_notifier_rwsem);
	mon_nb_registered = false;
	raw_unlock(&usb_notifier_rwsem);

	raw_lock(&mon_lock);
	for (int id = 1; id < USB_MAXBUS; id++) {
		if (sysfs_usbmon[id]) {
			struct usb_bus *ubus = sysfs_usbmon[id];
			struct mon_bus *mbus = ubus->mon_bus;
			sysfs_usbmon[id] = NULL;
			ubus->mon_bus = NULL;
			free(mbus);
		}
	}
	raw_unlock(&mon_lock);
}

static void usb_notify_add_bus(struct usb_bus *ubus)
{
	notify_add_calls++;
	if (!usb_bus_idr_lock.held)
		notify_add_without_lock++;
	if (idr_find(&usb_bus_idr, ubus->busnum) != ubus)
		notify_add_missing_idr++;

	raw_lock(&usb_notifier_rwsem);
	if (mon_nb_registered)
		mon_bus_add(ubus);
	raw_unlock(&usb_notifier_rwsem);

	if (after_notify_add_hook) {
		hook_fn fn = after_notify_add_hook;
		after_notify_add_hook = NULL;
		fn();
	}
}

static void usb_notify_remove_bus(struct usb_bus *ubus)
{
	notify_remove_calls++;
	if (!usb_bus_idr_lock.held)
		notify_remove_without_lock++;
	if (idr_find(&usb_bus_idr, ubus->busnum) != ubus)
		notify_remove_missing_idr++;

	raw_lock(&usb_notifier_rwsem);
	if (mon_nb_registered)
		mon_bus_remove(ubus);
	raw_unlock(&usb_notifier_rwsem);

	if (after_notify_remove_hook) {
		hook_fn fn = after_notify_remove_hook;
		after_notify_remove_hook = NULL;
		fn();
	}
}
'''

HARNESS_SUFFIX = r'''
static void reset_world(void)
{
	memset(&usb_bus_idr, 0, sizeof(usb_bus_idr));
	usb_bus_idr_lock.held = 0;
	usb_notifier_rwsem.held = 0;
	mon_lock.held = 0;
	lock_depth = 0;
	memset(lock_edge, 0, sizeof(lock_edge));
	lock_cycle_seen = false;
	on_idr_unlock_hook = NULL;
	after_notify_remove_hook = NULL;
	after_notify_add_hook = NULL;
	mon_nb_registered = false;
	memset(sysfs_usbmon, 0, sizeof(sysfs_usbmon));
	sysfs_dup_count = 0;
	mon_attach_total = 0;
	mon_remove_total = 0;
	mon_remove_missing_mbus = 0;
	notify_add_calls = 0;
	notify_remove_calls = 0;
	notify_add_without_lock = 0;
	notify_remove_without_lock = 0;
	notify_add_missing_idr = 0;
	notify_remove_missing_idr = 0;
}

static struct device dev1 = { .name = "xhci-hcd.8.auto" };
static struct device dev2 = { .name = "xhci-hcd.9.auto" };
static struct usb_bus concurrent_bus2;

static void hook_register_bus2(void)
{
	memset(&concurrent_bus2, 0, sizeof(concurrent_bus2));
	concurrent_bus2.controller = &dev2;
	CHECK(usb_register_bus(&concurrent_bus2) == 0,
	      "concurrent usb_register_bus(bus2) failed");
}

static void hook_mon_init_if_unlocked(void)
{
	if (!usb_bus_idr_lock.held)
		mon_init();
}

static void test_deregister_vs_register_reuse(void)
{
	struct usb_bus bus1 = { .controller = &dev1 };

	reset_world();
	mon_init();
	CHECK(usb_register_bus(&bus1) == 0, "register bus1");
	CHECK(bus1.busnum == 1, "bus1 gets busnum 1");
	CHECK(sysfs_usbmon[1] == &bus1, "usbmon1 created for bus1");

	/* Interleave bus2 registration at the first unlock inside deregister. */
	on_idr_unlock_hook = hook_register_bus2;
	usb_deregister_bus(&bus1);

	CHECK(sysfs_dup_count == 0,
	      "duplicate /class/usbmon/usbmon1 created during concurrent deregister/register");
	CHECK(concurrent_bus2.busnum == 1, "bus2 reuses busnum 1 after teardown");
	CHECK(sysfs_usbmon[1] == &concurrent_bus2,
	      "usbmon1 belongs to bus2 after concurrent handoff");
	CHECK(bus1.mon_bus == NULL, "bus1 mon_bus dissolved");
	CHECK(concurrent_bus2.mon_bus != NULL, "bus2 has active mon_bus");
	CHECK(!lock_cycle_seen, "lockdep cycle detected");

	usb_deregister_bus(&concurrent_bus2);
	mon_exit();
	CHECK(sysfs_usbmon[1] == NULL, "usbmon1 cleaned up");
}

static void test_deregister_vs_mon_init_race(void)
{
	struct usb_bus bus1 = { .controller = &dev1 };

	reset_world();
	CHECK(usb_register_bus(&bus1) == 0, "register bus1 before mon_init");
	CHECK(bus1.busnum == 1, "bus1 gets busnum 1");

	/*
	 * If usb_notify_remove_bus() ran outside usb_bus_idr_lock before
	 * idr_remove(), modular mon_init() can run in that window, attach a
	 * monitor to bus1, and never receive USB_BUS_REMOVE.
	 */
	after_notify_remove_hook = hook_mon_init_if_unlocked;
	usb_deregister_bus(&bus1);
	if (!mon_nb_registered)
		mon_init();

	CHECK(sysfs_usbmon[1] == NULL,
	      "mon_init() leaked usbmon1 for bus deregistered before idr_remove()");
	CHECK(bus1.mon_bus == NULL, "deregistered bus1 still has leaked mon_bus");
	CHECK(mon_attach_total == mon_remove_total,
	      "unbalanced mon_bus attach/remove count");
	CHECK(!lock_cycle_seen, "lockdep cycle detected");

	mon_exit();
}

static void test_register_vs_mon_init_race(void)
{
	struct usb_bus bus1 = { .controller = &dev1 };

	reset_world();
	/*
	 * If usb_register_bus() unlocks usb_bus_idr_lock before
	 * usb_notify_add_bus(), modular mon_init() can attach bus1 via
	 * idr_for_each_entry() and then receive USB_BUS_ADD for bus1 too.
	 */
	on_idr_unlock_hook = hook_mon_init_if_unlocked;
	CHECK(usb_register_bus(&bus1) == 0, "register bus1");
	if (!mon_nb_registered)
		mon_init();

	CHECK(sysfs_dup_count == 0,
	      "mon_init() and USB_BUS_ADD created duplicate usbmon1");
	CHECK(mon_attach_total == 1,
	      "bus1 attached to usbmon more than once");
	CHECK(sysfs_usbmon[1] == &bus1, "usbmon1 exists for bus1");
	CHECK(!lock_cycle_seen, "lockdep cycle detected");

	usb_deregister_bus(&bus1);
	CHECK(sysfs_usbmon[1] == NULL, "usbmon1 removed cleanly");
	CHECK(mon_remove_total == 1, "bus1 detached once");
	mon_exit();
}

static void test_notify_invariants_and_order(void)
{
	struct usb_bus bus1 = { .controller = &dev1 };

	reset_world();
	mon_init();
	CHECK(usb_register_bus(&bus1) == 0, "register bus1");
	CHECK(notify_add_calls == 1, "one USB_BUS_ADD");
	CHECK(notify_add_without_lock == 0,
	      "usb_notify_add_bus called without usb_bus_idr_lock");
	CHECK(notify_add_missing_idr == 0,
	      "usb_notify_add_bus called before bus entered usb_bus_idr");

	usb_deregister_bus(&bus1);
	CHECK(notify_remove_calls == 1, "one USB_BUS_REMOVE");
	CHECK(notify_remove_without_lock == 0,
	      "usb_notify_remove_bus called without usb_bus_idr_lock");
	CHECK(notify_remove_missing_idr == 0,
	      "usb_notify_remove_bus called after idr_remove recycled busnum");
	CHECK(idr_find(&usb_bus_idr, 1) == NULL, "bus1 removed from usb_bus_idr");
	CHECK(!lock_cycle_seen, "lockdep cycle detected");
	mon_exit();
}

static void test_idr_full_error_path(void)
{
	struct usb_bus buses[USB_MAXBUS];
	struct usb_bus overflow = { .controller = &dev2 };

	reset_world();
	mon_init();
	for (int i = 0; i < USB_MAXBUS - 1; i++) {
		memset(&buses[i], 0, sizeof(buses[i]));
		buses[i].controller = &dev1;
		CHECK(usb_register_bus(&buses[i]) == 0, "fill idr slot");
	}
	CHECK(usb_register_bus(&overflow) == -E2BIG,
	      "full usb_bus_idr returns -E2BIG");
	CHECK(!usb_bus_idr_lock.held, "error path unlocked usb_bus_idr_lock");
	CHECK(notify_add_calls == USB_MAXBUS - 1,
	      "failed registration did not send USB_BUS_ADD");

	for (int i = 0; i < USB_MAXBUS - 1; i++)
		usb_deregister_bus(&buses[i]);
	CHECK(!lock_cycle_seen, "lockdep cycle detected");
	mon_exit();
}

int main(void)
{
	test_deregister_vs_register_reuse();
	test_deregister_vs_mon_init_race();
	test_register_vs_mon_init_race();
	test_notify_invariants_and_order();
	test_idr_full_error_path();
	printf("ok 5/5 usb-bus-notify-order tests\n");
	return 0;
}
'''


def build_and_run(src_text, out_dir, cc):
    c_path = out_dir / 'usb_bus_notify_order.c'
    bin_path = out_dir / f'usb_bus_notify_order_{Path(cc).name}'
    c_path.write_text(src_text)
    cmd = [
        cc, '-std=gnu11', '-O1', '-g', '-Wall', '-Wextra', '-Werror',
        '-Wno-unused-function', '-Wno-unused-parameter',
        '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
        str(c_path), '-o', str(bin_path),
    ]
    subprocess.run(cmd, check=True)
    res = subprocess.run([str(bin_path)], capture_output=True, text=True)
    if res.stdout:
        sys.stdout.write(res.stdout)
    if res.stderr:
        sys.stderr.write(res.stderr)
    return res.returncode


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', type=Path)
    ap.add_argument('--old-ref')
    ap.add_argument('--mutation')
    ap.add_argument('--cc', default=os.environ.get('CC', 'cc'))
    args = ap.parse_args()

    source = show(args.old_ref, HCD)
    body = extract_hcd_bus_funcs(source)
    body = apply_mutation(body, args.mutation)
    full_c = HARNESS_PREFIX + '\n/* Extracted verbatim from drivers/usb/core/hcd.c */\n' + body + '\n' + HARNESS_SUFFIX

    if args.out:
        args.out.mkdir(parents=True, exist_ok=True)
        return build_and_run(full_c, args.out, args.cc)
    with tempfile.TemporaryDirectory(prefix='usb-bus-notify-') as td:
        return build_and_run(full_c, Path(td), args.cc)


if __name__ == '__main__':
    sys.exit(main())
