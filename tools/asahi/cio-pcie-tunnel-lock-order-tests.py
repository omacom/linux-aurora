#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Check that the ACIO PCIe tunnel callbacks never wait for PCI drivers under tb->lock.

The production PCIe-C hand-off from drivers/thunderbolt/apple.c (the tunnel
post-activation and deactivation callbacks, pcie_tunnel_work, the quiesce
helper and the stop/reopen pair) is compiled unchanged against a lock-class
model. The Thunderbolt core runs both callbacks with tb->lock held. PCI
probe and removal run under pci_rescan_remove_lock, and a network function
driver takes rtnl_mutex there; thunderbolt_net takes tb->lock under rtnl_mutex
and its connection_lock (tbnet_stop() -> tb_xdomain_disable_paths()). Every
acquisition records an edge from each lock already held, and the cases fail
on a cycle, on PCI function drivers unbinding under tb->lock, and on a
sleeping call under the hand-off spinlock.

- A callback only posts its request under pcie_req_lock and queues the
  worker; the worker probes and removes the hierarchy under pcie_tunnel_lock.
- A teardown removes the hierarchy from the worker, before a new activation
  that arrived meanwhile.
- Shutdown refuses a later activation and returns the earlier request for the
  reopen.
- A teardown during system sleep waits for resume to finish.
- A bind retry does not delay a run a callback queued meanwhile, and the
  retries end in a reported failure.
- A deauthorization, written to the router's production authorized_store()
  and tb_switch_set_authorized() from drivers/thunderbolt/switch.c, removes the
  hierarchy and stops PCIe-C before the tb core takes tb->lock, while the live
  router's tunnel still carries the tunneled-reset handshake. The store leaves
  the attribute's kernfs active protection first: the router's removal under
  tb->lock drains it (modeled as tb->lock -> kn->active), so a removal racing
  the store neither waits for it nor closes the cycle. It holds the domain
  meanwhile: a port stop or NHI unbind (tb_stop()'s shape, routers unregistered
  without is_unplugged, then the domain and the NHI freed on its last
  reference) while the store waits for tb->lock leaves tb->lock, the NHI and
  its ops valid, and the store gives up. A contended tb->lock
  neither restarts the write nor brings the hierarchy back. Nothing brings it
  back until every deauthorization in flight ends, and one that leaves the
  tunnel up brings it back then.

The production apple_pcie_tunnel_quiesce() from drivers/pci/controller/pcie-apple.c
then runs on a modeled tunneled hierarchy (root port, a dock's switch, its hotplug
downstream ports and functions) whose first downstream port has a pciehp IRQ
thread under way: the router behind the dock lost its tunnel first, as on a
deauthorization. That thread takes pci_rescan_remove_lock to remove what is below
its port, and removing the port waits for the thread (free_irq()), so the
quiesce must let it finish before it takes the lock, and must not wait for it
inside pci_walk_bus(), whose bus lock the thread's removals need. The same
holds for the deep-sleep removal, apple_pcie_tunnel_remove_orderly(), and for
the host's own removal, apple_pcie_remove().

--old-ref REV compiles the functions from REV and expects failure
(dea0e6bc0f89: the callbacks take pcie_tunnel_lock, held across PCI probe, the
deactivation unbinds the PCI functions under tb->lock, and the quiesce removes a
hotplug port whose IRQ thread waits for the rescan lock it holds).
--mutation NAME mutates the production source and expects failure.
"""
import argparse
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DRIVER = 'drivers/thunderbolt/apple.c'
PCIE = 'drivers/pci/controller/pcie-apple.c'
SWITCH = 'drivers/thunderbolt/switch.c'
FUNCTIONS = ('apple_cio_quiesce_pcie_tunnel_locked', 'apple_cio_pcie_tunnel_work',
             'apple_nhi_pci_tunnel_deactivate', 'apple_nhi_pci_tunnel_post_activate',
             'apple_cio_stop_pcie_tunnel', 'apple_cio_reopen_pcie_tunnel')
# Older revisions stop the port from the deactivation callback: no-ops stand in.
OPTIONAL = {
    'apple_nhi_pci_tunnel_disapprove_begin':
        'static bool apple_nhi_pci_tunnel_disapprove_begin(struct tb_nhi *nhi, struct tb_switch *sw)'
        ' { return false; }',
    'apple_nhi_pci_tunnel_disapprove_end':
        'static void apple_nhi_pci_tunnel_disapprove_end(struct tb_nhi *nhi, struct tb_switch *sw) { }',
}
SWITCH_FUNCTIONS = ('tb_switch_set_authorized', 'authorized_store')
SWITCH_OPTIONAL = {
    'tb_switch_disapprove_hooked':
        'static bool tb_switch_disapprove_hooked(struct tb_switch *sw, unsigned int val) { return false; }',
}

MUTATIONS = {
    # The post-activation callback waits for the worker again.
    'post-activate-waits': ('apple_nhi_pci_tunnel_post_activate',
                            'guard(spinlock)(&acio->pcie_req_lock);',
                            'guard(mutex)(&acio->pcie_tunnel_lock);'),
    # The deactivation callback removes the hierarchy itself, under tb->lock.
    'deactivate-quiesces': ('apple_nhi_pci_tunnel_deactivate',
                            'WRITE_ONCE(acio->pcie_quiesce_pending, true);',
                            'WRITE_ONCE(acio->pcie_quiesce_pending, true);\n'
                            '\tapple_pcie_tunnel_quiesce(acio->dev);'),
    # A bind retry pushes back a run a callback queued meanwhile.
    'retry-overrides-kick': ('apple_cio_pcie_tunnel_work', 'queue_delayed_work(',
                             'mod_delayed_work('),
    # The quiesce removes the hierarchy without letting its hotplug threads finish.
    'no-hotplug-settle': ('apple_pcie_tunnel_quiesce',
                          'apple_pcie_tunnel_settle_hotplug(bridge->bus, true);', '(void)bridge;'),
    # A deauthorization leaves the hierarchy to the worker, after the paths are gone.
    'no-disapprove-begin': ('apple_nhi_pci_tunnel_disapprove_begin',
                            'if (tb_switch_depth(sw) != 1)\n\t\treturn false;',
                            'return false;'),
    # A run queued during a deauthorization brings the hierarchy back too early.
    'begin-no-hold': ('apple_nhi_pci_tunnel_disapprove_begin',
                      'acio->pcie_tunnel_holds++;', '(void)0;'),
    # Two deauthorizations in flight: the first to end reopens activation.
    'holds-bool': ('apple_nhi_pci_tunnel_disapprove_begin',
                   'acio->pcie_tunnel_holds++;', 'acio->pcie_tunnel_holds = 1;'),
    # The core no longer lets the host act before tb->lock.
    'no-begin-call': ('tb_switch_set_authorized',
                      'begun = ops->pci_tunnel_disapprove_begin(sw->tb->nhi, sw);', 'begun = false;'),
    # The store keeps the attribute's active protection: router removal waits for it.
    'store-keeps-active-ref': ('authorized_store',
                               'kn = sysfs_break_active_protection(&dev->kobj, &attr->attr);',
                               'kn = sysfs_keep_active_protection();'),
    # tb->lock by trylock: a busy tb->lock restarts the write and the hierarchy comes back.
    'disapprove-trylock': ('tb_switch_set_authorized',
                           'err = mutex_lock_interruptible(&sw->tb->lock);\n\t\tif (err) {\n'
                           '\t\t\tret = err;\n\t\t\tgoto end;\n\t\t}',
                           '(void)err;\n\t\tif (!mutex_trylock(&sw->tb->lock)) {\n'
                           '\t\t\tret = restart_syscall();\n\t\t\tgoto end;\n\t\t}'),
    # The lock's result overwrites -EINVAL: a second deauthorization succeeds.
    'lock-ret-overwrites-einval': ('tb_switch_set_authorized',
                                   'err = mutex_lock_interruptible(&sw->tb->lock);\n\t\tif (err) {\n'
                                   '\t\t\tret = err;\n\t\t\tgoto end;\n\t\t}',
                                   '(void)err;\n\t\tret = mutex_lock_interruptible(&sw->tb->lock);\n'
                                   '\t\tif (ret)\n\t\t\tgoto end;'),
    # The last domain put runs with the attribute's active reference held again.
    'put-after-unbreak': ('authorized_store',
                          '\t\ttb_domain_put(tb);\n\t\tsysfs_unbreak_active_protection(kn);',
                          '\t\tsysfs_unbreak_active_protection(kn);\n\t\ttb_domain_put(tb);'),
    # The store holds only the router: a port stop frees the domain under it.
    'no-domain-ref': ('authorized_store', [('tb = tb_domain_get(sw->tb);', 'tb = sw->tb;'),
                                           ('\t\t\ttb_domain_put(tb);\n', '\t\t\t(void)tb;\n'),
                                           ('\t\ttb_domain_put(tb);\n', '\t\t(void)tb;\n')]),
    # A router the domain's stop removed (no is_unplugged) is disapproved anyway.
    'no-registered-check': ('tb_switch_set_authorized',
                            'if (sw->is_unplugged || !device_is_registered(&sw->dev)) {',
                            'if (sw->is_unplugged) {'),
    # The deep-sleep and host removals no longer let hotplug threads finish.
    'orderly-no-settle': ('apple_pcie_tunnel_remove_orderly',
                          'apple_pcie_tunnel_settle_hotplug(bridge->bus, false);', '(void)bridge;'),
    'remove-no-settle': ('apple_pcie_remove',
                         'apple_pcie_tunnel_settle_hotplug(bridge->bus, true);', '(void)bridge;'),
    # A teardown leaves the hierarchy in place.
    'teardown-keeps-hierarchy': ('apple_nhi_pci_tunnel_deactivate',
                                 'WRITE_ONCE(acio->pcie_quiesce_pending, true);', ''),
}


def show(ref, path):
    if not ref:
        return (ROOT / path).read_text()
    return subprocess.run(['git', '-C', str(ROOT), 'show', f'{ref}:{path}'], check=True,
                          capture_output=True, text=True).stdout


def function(source, name):
    start = re.search(r'^(?:static\s+)?(?:bool|int|void|ssize_t|struct \w+)\s+' + name + r'\([^{;]*\)\s*\{',
                      source, re.M).start()
    end = source.index('{', start) + 1
    depth = 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def struct(source, name):
    m = re.search(r'^struct ' + name + r' \{.*?^\};', source, re.M | re.S)
    return m.group(0) if m else ''


def define(source, name):
    return re.search(r'^#define\s+' + name + r'\s+.*$', source, re.M).group(0)


PREFIX = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FAIL(...) do { fprintf(stderr, "FAIL line %d: ", __LINE__); \
	fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); abort(); } while (0)
#define CHECK(cond) do { if (!(cond)) FAIL("%s", #cond); } while (0)

#define container_of(p, type, member) ((type *)((char *)(p) - offsetof(type, member)))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define msecs_to_jiffies(ms) ((unsigned long)(ms))
#define system_freezable_wq NULL
#define dev_err(dev, ...) fprintf(stderr, __VA_ARGS__)
#define dev_warn(dev, ...) fprintf(stderr, __VA_ARGS__)

enum { L_TB, L_TUNNEL, L_REQ, L_RESCAN, L_RTNL, L_CONN, L_KN, L_N };
static const char *const lock_name[L_N] = {
	"tb->lock", "pcie_tunnel_lock", "pcie_req_lock", "pci_rescan_remove_lock",
	"rtnl_mutex", "tbnet connection_lock", "kn->active#authorized",
};
struct lockmodel { int cls; bool held, spin; };
struct mutex { struct lockmodel m; };
typedef struct { struct lockmodel m; } spinlock_t;

static bool held[L_N], edge[L_N][L_N];
static int atomic_depth;

static void might_sleep(void)
{
	if (atomic_depth)
		FAIL("sleeping call under a spinlock");
}

static void lm_acquire(struct lockmodel *l)
{
	if (l->held)
		FAIL("%s taken again while held (a waiter on its holder)", lock_name[l->cls]);
	if (!l->spin)
		might_sleep();
	for (int i = 0; i < L_N; i++)
		if (held[i])
			edge[i][l->cls] = true;
	held[l->cls] = l->held = true;
	atomic_depth += l->spin;
}

static void lm_release(struct lockmodel *l)
{
	CHECK(l->held);
	held[l->cls] = l->held = false;
	atomic_depth -= l->spin;
}

/* A trylock, or kernfs taking an active reference back: no dependency recorded. */
static void lm_take_quiet(struct lockmodel *l)
{
	if (l->held)
		FAIL("%s taken again while held", lock_name[l->cls]);
	held[l->cls] = l->held = true;
	atomic_depth += l->spin;
}

struct tb_nhi;
struct tb { struct mutex lock; struct tb_nhi *nhi; };
static struct tb domain = { .lock = { { .cls = L_TB } } };
#define tb_lock (domain.lock)
/* The domain's lifetime: removed, then freed with the NHI on its last reference. */
static int domain_refs;
static bool domain_removed, domain_freed;
static struct mutex rescan_lock = { { .cls = L_RESCAN } }, rtnl = { { .cls = L_RTNL } },
	conn = { { .cls = L_CONN } };
static void (*before_tb_lock)(void);

static void mutex_lock(struct mutex *l)
{
	/* Something another thread does while this one waits for tb->lock. */
	if (l == &tb_lock && before_tb_lock) {
		void (*f)(void) = before_tb_lock;

		before_tb_lock = NULL;
		f();
	}
	if (l == &tb_lock && domain_freed)
		FAIL("tb->lock taken after its domain was freed");
	lm_acquire(&l->m);
}

static bool lock_interrupted;

/* A fatal signal while the writer waits: the wait ends without the lock. */
static int mutex_lock_interruptible(struct mutex *l)
{
	if (lock_interrupted) {
		lock_interrupted = false;
		return -EINTR;
	}
	mutex_lock(l);
	return 0;
}
static void mutex_unlock(struct mutex *l)
{
	if (l == &tb_lock && domain_freed)
		FAIL("tb->lock unlocked after its domain was freed");
	lm_release(&l->m);
}
#define WARN_ON_ONCE(c) ({ bool _w = (c); if (_w) FAIL("WARN_ON_ONCE(%s)", #c); _w; })
#define lockdep_assert_held(l) CHECK((l)->m.held)

typedef struct { struct lockmodel *l; } guard_t;
static void guard_release(guard_t *g) { lm_release(g->l); }
static guard_t guard_ctor_mutex(struct mutex *l) { lm_acquire(&l->m); return (guard_t){ &l->m }; }
static guard_t guard_ctor_spinlock(spinlock_t *l) { lm_acquire(&l->m); return (guard_t){ &l->m }; }
#define CAT2(a, b) a##b
#define CAT(a, b) CAT2(a, b)
#define guard(type) guard_t __attribute__((cleanup(guard_release), unused)) \
	CAT(guard_, __COUNTER__) = guard_ctor_##type
#define scoped_guard(type, l) \
	for (int CAT(once_, __LINE__) = 1; CAT(once_, __LINE__); CAT(once_, __LINE__) = 0) \
		for (guard_t __attribute__((cleanup(guard_release), unused)) \
		     CAT(sguard_, __LINE__) = guard_ctor_##type(l); \
		     CAT(once_, __LINE__); CAT(once_, __LINE__) = 0)

struct kobject { int unused; };
struct device { struct kobject kobj; bool registered; };
static bool device_is_registered(struct device *dev) { return dev->registered; }
struct platform_device { struct device dev; };
struct work_struct { int unused; };
struct delayed_work { struct work_struct work; bool pending; unsigned long delay; };
#define to_delayed_work(w) container_of(w, struct delayed_work, work)
struct typec_thunderbolt_switch_dev { int ready, revalidate; };

struct apple_cio {
	struct device *dev;
	struct typec_thunderbolt_switch_dev *tbt_switch;
	struct mutex pcie_tunnel_lock;
	spinlock_t pcie_req_lock;
	struct delayed_work pcie_tunnel_work;
	bool pcie_tunnel_requested;
	bool pcie_tunnel_populated;
	unsigned int pcie_bind_retries;
	bool pcie_tunnel_stopping;
	bool pcie_pm_prepared;
	bool pcie_resume_expected;
	bool pcie_quiesce_pending;
	bool pcie_tunnel_held;		/* d6dae114..26bbc670 */
	unsigned int pcie_tunnel_holds;
};
struct tb_nhi_ops;
struct tb_nhi { const struct tb_nhi_ops *ops; };
struct tb_switch {
	struct device dev;
	struct tb *tb;
	int depth;
	unsigned long long route;
	unsigned int authorized;
	bool is_unplugged;
	void *key;
};
static int tb_switch_depth(const struct tb_switch *sw) { return sw->depth; }
struct apple_nhi { struct tb_nhi nhi; struct apple_cio *acio; };
static struct apple_nhi *nhi_to_anhi(struct tb_nhi *nhi)
{
	return container_of(nhi, struct apple_nhi, nhi);
}

static struct apple_cio *cur;
static struct platform_device host;
static char events[64];
static int activate_ret, quiesce_ret;
static void (*during_activate)(void);
/*
 * The tunneled-reset handshake: a live router's PCIe-C port has to stop while the
 * tunnel's paths are up. A router that is gone (an unplug) cannot answer anyway.
 */
static bool host_up, paths_down, router_live;
static void (*during_quiesce)(void);

static void event(char c)
{
	size_t n = strlen(events);

	CHECK(n + 1 < sizeof(events));
	events[n] = c;
}

static bool mod_delayed_work(void *wq, struct delayed_work *dw, unsigned long delay)
{
	bool was = dw->pending;

	dw->pending = true;
	dw->delay = delay;
	return was;
}

static bool queue_delayed_work(void *wq, struct delayed_work *dw, unsigned long delay)
{
	if (dw->pending)
		return false;
	dw->pending = true;
	dw->delay = delay;
	return true;
}

static bool cancel_delayed_work(struct delayed_work *dw)
{
	bool was = dw->pending;

	dw->pending = false;
	return was;
}

static bool cancel_delayed_work_sync(struct delayed_work *dw)
{
	might_sleep();
	/* The work takes pcie_tunnel_lock: draining it under that lock never ends. */
	CHECK(!cur->pcie_tunnel_lock.m.held);
	return cancel_delayed_work(dw);
}

static struct platform_device *apple_cio_find_pcie_tunnel(struct apple_cio *acio)
{
	return acio->pcie_tunnel_populated ? &host : NULL;
}

static void put_device(struct device *dev) { }

/* PCI probe or removal: a network function driver (un)registers its netdev. */
static void pci_function_drivers(void)
{
	might_sleep();
	if (tb_lock.m.held)
		FAIL("PCI function drivers probe or unbind under tb->lock");
	mutex_lock(&rescan_lock);
	mutex_lock(&rtnl);
	mutex_unlock(&rtnl);
	mutex_unlock(&rescan_lock);
}

/* The ACIO cases' host: probe and removal of PCI function drivers. */
static int acio_host_quiesce(struct device *dev)
{
	if (!host_up)
		return quiesce_ret;	/* stopped already: nothing to remove or stop */
	if (router_live && paths_down)
		FAIL("PCIe-C stopped after the live router's tunnel paths went down");
	pci_function_drivers();
	if (during_quiesce) {
		void (*f)(void) = during_quiesce;

		during_quiesce = NULL;
		f();
	}
	host_up = false;
	event('Q');
	return quiesce_ret;
}

static int apple_cio_activate_pcie_tunnel_locked(struct apple_cio *acio)
{
	lockdep_assert_held(&acio->pcie_tunnel_lock);
	pci_function_drivers();
	event('A');
	if (during_activate)
		during_activate();
	if (!activate_ret) {
		acio->pcie_tunnel_populated = true;
		host_up = true;
	}
	return activate_ret;
}

static void typec_thunderbolt_switch_notify_ready(struct typec_thunderbolt_switch_dev *sw)
{
	sw->ready++;
}

static void typec_thunderbolt_switch_notify(struct typec_thunderbolt_switch_dev *sw)
{
	sw->revalidate++;
}
'''

PCI_PREFIX = r'''
/* --- the tunneled hierarchy, for apple_pcie_tunnel_quiesce() --- */
#define GFP_KERNEL 0
#define dev_info(dev, ...) ((void)(dev))
struct list_head { struct list_head *next, *prev; };
#define list_entry(p, type, member) container_of(p, type, member)
#define list_for_each_entry(pos, head, member) \
	for (pos = list_entry((head)->next, __typeof__(*pos), member); &pos->member != (head); \
	     pos = list_entry(pos->member.next, __typeof__(*pos), member))
#define list_for_each_entry_safe(pos, n, head, member) \
	for (pos = list_entry((head)->next, __typeof__(*pos), member), \
	     n = list_entry(pos->member.next, __typeof__(*pos), member); &pos->member != (head); \
	     pos = n, n = list_entry(n->member.next, __typeof__(*n), member))
static void list_init(struct list_head *h) { h->next = h->prev = h; }
static void list_add_tail(struct list_head *e, struct list_head *h)
{
	e->prev = h->prev; e->next = h; h->prev->next = e; h->prev = e;
}
static void list_del(struct list_head *e) { e->prev->next = e->next; e->next->prev = e->prev; }

struct pci_bus { struct list_head devices; };
struct pci_dev {
	struct list_head bus_list;
	struct pci_bus *subordinate;
	const char *name;
	int irq;
	bool bridge, disconnected, removed, ist_running;
};
struct apple_pcie_hw { bool tunneled; };
struct apple_pcie_port { struct list_head entry; bool started, needs_stop; };
struct apple_pcie {
	const struct apple_pcie_hw *hw;
	bool bus_stopped;
	struct list_head ports;
	bool hib_l1ss_closing;
	int hib_l1ss_work;
};
struct pci_host_bridge { struct pci_bus *bus; struct apple_pcie priv; };
typedef int (*apple_pcie_dart_fn)(struct device *);

static struct pci_host_bridge *drvdata;
static bool bus_sem_read;
static int removals, port_stops, ist_removals;
static struct pci_dev *devs[8];
static int ndevs;

static struct pci_host_bridge *dev_get_drvdata(struct device *dev) { return drvdata; }
static struct apple_pcie *pci_host_bridge_priv(struct pci_host_bridge *b) { return &b->priv; }
static bool pci_is_bridge(struct pci_dev *pdev) { return pdev->bridge; }
static int pci_dev_set_disconnected(struct pci_dev *pdev, void *unused)
{
	pdev->disconnected = true;
	return 0;
}

static int walk(struct pci_bus *bus, int (*cb)(struct pci_dev *, void *), void *data)
{
	struct pci_dev *pdev;
	int ret;

	list_for_each_entry(pdev, &bus->devices, bus_list) {
		if ((ret = cb(pdev, data)))
			return ret;
		if (pdev->subordinate && (ret = walk(pdev->subordinate, cb, data)))
			return ret;
	}
	return 0;
}

/* Holds pci_bus_sem for reading, as the PCI core does. */
static void pci_walk_bus(struct pci_bus *bus, int (*cb)(struct pci_dev *, void *), void *data)
{
	bus_sem_read = true;
	walk(bus, cb, data);
	bus_sem_read = false;
}

static int pci_irq_vector(struct pci_dev *pdev, unsigned int nr)
{
	return nr ? -EINVAL : pdev->irq;
}

static void *krealloc_array(void *p, size_t n, size_t size, int gfp)
{
	return realloc(p, n * size);
}

static void kfree(void *p) { free(p); }
static void pci_lock_rescan_remove(void) { mutex_lock(&rescan_lock); }
static void pci_unlock_rescan_remove(void) { mutex_unlock(&rescan_lock); }

static void remove_subtree(struct pci_dev *pdev, bool by_ist)
{
	struct pci_dev *child, *tmp;

	CHECK(rescan_lock.m.held);
	if (pdev->subordinate)
		list_for_each_entry_safe(child, tmp, &pdev->subordinate->devices, bus_list)
			remove_subtree(child, by_ist);
	/* pciehp_remove() -> free_irq() waits for the port's IRQ thread. */
	if (pdev->ist_running)
		FAIL("%s removed while its pciehp IRQ thread waits for pci_rescan_remove_lock", pdev->name);
	/* pci_destroy_dev() takes pci_bus_sem for writing. */
	CHECK(!bus_sem_read);
	list_del(&pdev->bus_list);
	pdev->removed = true;
	by_ist ? ist_removals++ : removals++;
}

static void pci_stop_and_remove_bus_device(struct pci_dev *pdev) { remove_subtree(pdev, false); }

/* The port's pciehp IRQ thread: pciehp_unconfigure_device() under the rescan lock. */
static void run_ist(struct pci_dev *port)
{
	struct pci_dev *child, *tmp;

	if (bus_sem_read)
		FAIL("waiting for %s's IRQ thread inside pci_walk_bus(): its removals need pci_bus_sem", port->name);
	if (rescan_lock.m.held)
		FAIL("waiting for %s's IRQ thread with pci_rescan_remove_lock held", port->name);
	port->ist_running = false;
	pci_lock_rescan_remove();
	list_for_each_entry_safe(child, tmp, &port->subordinate->devices, bus_list)
		remove_subtree(child, true);
	pci_unlock_rescan_remove();
}

static void synchronize_irq(unsigned int irq)
{
	might_sleep();
	for (int i = 0; i < ndevs; i++)
		if (devs[i]->irq == (int)irq && devs[i]->ist_running)
			run_ist(devs[i]);
}

static void apple_pcie_port_disable_irq(struct apple_pcie_port *port) { }
static int apple_dart_quiesce_commands(struct device *dev) { return 0; }
static int apple_pcie_walk_tunnel_darts(struct apple_pcie *pcie, apple_pcie_dart_fn fn, bool required)
{
	CHECK(pcie->bus_stopped);
	return 0;
}

static int apple_pcie_tunnel_stop(struct apple_pcie_port *port)
{
	port_stops++;
	port->started = false;
	return 0;
}

/* apple_pcie_tunnel_remove_orderly(): nothing in use, all removable. */
struct apple_pcie_tunnel_use { struct pci_host_bridge *bridge; unsigned int disks, open; };
static int apple_pcie_tunnel_check_removable(struct device *dev, struct pci_host_bridge *bridge,
					     bool in_use_too, struct apple_pcie_tunnel_use *use)
{
	CHECK(rescan_lock.m.held);
	return 0;
}

/* apple_pcie_remove() */
static struct pci_host_bridge *platform_get_drvdata(struct platform_device *pdev) { return drvdata; }
static void apple_pcie_quiesce_sleep(struct apple_pcie *pcie, bool unregister_pm)
{
	might_sleep();
	CHECK(pcie == pci_host_bridge_priv(drvdata));
	CHECK(unregister_pm && !rescan_lock.m.held);
}

static void cancel_work_sync(int *work) { }
static void apple_pcie_hib_free_l1ss(struct apple_pcie *pcie) { CHECK(rescan_lock.m.held); }

static void stop_subtree(struct pci_dev *pdev)
{
	struct pci_dev *child;

	if (pdev->subordinate)
		list_for_each_entry(child, &pdev->subordinate->devices, bus_list)
			stop_subtree(child);
	if (pdev->ist_running)
		FAIL("%s unbound while its pciehp IRQ thread waits for pci_rescan_remove_lock", pdev->name);
}

static void pci_stop_root_bus(struct pci_bus *bus)
{
	struct pci_dev *pdev;

	CHECK(rescan_lock.m.held);
	list_for_each_entry(pdev, &bus->devices, bus_list)
		stop_subtree(pdev);
}

static void pci_remove_root_bus(struct pci_bus *bus)
{
	struct pci_dev *pdev, *tmp;

	list_for_each_entry_safe(pdev, tmp, &bus->devices, bus_list)
		remove_subtree(pdev, false);
}
'''

SWITCH_PREFIX = r'''
/* --- drivers/thunderbolt/switch.c: the authorized attribute --- */
#define ERESTARTNOINTR 513
#define KOBJ_CHANGE 2
typedef long ssize_t;
struct tb_nhi_ops {
	bool (*pci_tunnel_disapprove_begin)(struct tb_nhi *nhi, struct tb_switch *sw);
	void (*pci_tunnel_disapprove_end)(struct tb_nhi *nhi, struct tb_switch *sw);
};
struct attribute { const char *name; };
struct device_attribute { struct attribute attr; };
struct kernfs_node { int unused; };
static struct lockmodel kn_active = { .cls = L_KN };
static struct kernfs_node authorized_kn;
static bool tb_contended, restarted, disapprove_fail;
static int pm_refs;
static struct apple_nhi anhi;

static struct tb_switch *tb_to_switch(struct device *dev) { return container_of(dev, struct tb_switch, dev); }

static void release_domain(void)
{
	/* tb_domain_release() destroys the domain's workqueue; then the NHI goes. */
	if (kn_active.held)
		FAIL("domain released with the authorized attribute's active reference held");
	domain_freed = true;
}

static struct tb *tb_domain_get(struct tb *tb)
{
	CHECK(!domain_freed);
	domain_refs++;
	return tb;
}

static void tb_domain_put(struct tb *tb)
{
	CHECK(domain_refs > 0);
	if (!--domain_refs && domain_removed)
		release_domain();
}
static unsigned long long tb_route(const struct tb_switch *sw) { return sw->route; }

static int kstrtouint(const char *s, unsigned int base, unsigned int *res)
{
	char *end;
	unsigned long v = strtoul(s, &end, base);

	if (end == s)
		return -EINVAL;
	*res = v;
	return 0;
}

static int pm_runtime_get_sync(struct device *dev) { pm_refs++; return 0; }
static void pm_runtime_mark_last_busy(struct device *dev) { }
static void pm_runtime_put_autosuspend(struct device *dev) { pm_refs--; }
static int kobject_uevent_env(struct kobject *kobj, int action, char *envp[]) { return 0; }

static int restart_syscall(void)
{
	restarted = true;
	return -ERESTARTNOINTR;
}

/* tb->lock is busy elsewhere (a hotplug or DP event) when the write arrives. */
static bool mutex_trylock(struct mutex *l)
{
	if (l == &tb_lock && tb_contended)
		return false;
	lm_take_quiet(&l->m);
	return true;
}

static struct kernfs_node *sysfs_break_active_protection(struct kobject *kobj,
							 const struct attribute *attr)
{
	CHECK(kn_active.held);
	lm_release(&kn_active);
	return &authorized_kn;
}

static bool kn_kept;

/* The store-keeps-active-ref mutation: protection kept, the unbreak then does nothing. */
static struct kernfs_node *sysfs_keep_active_protection(void)
{
	kn_kept = true;
	return &authorized_kn;
}

static void sysfs_unbreak_active_protection(struct kernfs_node *kn)
{
	CHECK(kn == &authorized_kn);
	if (kn_kept) {
		kn_kept = false;
		return;
	}
	lm_take_quiet(&kn_active);
}

/* The tb core, under tb->lock: children first (none here), then the router's tunnel. */
static int disapprove_switch(struct device *dev, void *data)
{
	struct tb_switch *sw = tb_to_switch(dev);

	CHECK(tb_lock.m.held);
	if (sw->is_unplugged)
		FAIL("disapproving a router that has gone");
	if (!sw->dev.registered)
		FAIL("disapproving a router the domain's stop has removed");
	if (disapprove_fail)
		return -EIO;
	if (sw->depth == 1) {
		CHECK(!apple_nhi_pci_tunnel_deactivate(&anhi.nhi));
		paths_down = true;
	}
	sw->authorized = 0;
	return 0;
}

static int tb_domain_approve_switch(struct tb *tb, struct tb_switch *sw)
{
	CHECK(tb_lock.m.held);
	if (sw->depth == 1) {
		paths_down = false;
		CHECK(!apple_nhi_pci_tunnel_post_activate(&anhi.nhi));
	}
	return 0;
}

static int tb_domain_approve_switch_key(struct tb *tb, struct tb_switch *sw) { return -EINVAL; }
static int tb_domain_challenge_switch_key(struct tb *tb, struct tb_switch *sw) { return -EINVAL; }
'''

MAIN = r'''
static struct device cio_dev;
static struct typec_thunderbolt_switch_dev tbt;
static struct apple_cio acio;
static struct apple_nhi anhi;

/* The ops live in the NHI's module: calls through a freed NHI are bugs. */
static bool begin_checked(struct tb_nhi *nhi, struct tb_switch *sw)
{
	if (domain_freed)
		FAIL("begin hook called through a freed NHI");
	return BEGIN_CALL(nhi, sw);
}

static void end_checked(struct tb_nhi *nhi, struct tb_switch *sw)
{
	if (domain_freed)
		FAIL("end hook called through a freed NHI");
	apple_nhi_pci_tunnel_disapprove_end(nhi, sw);
}

static const struct tb_nhi_ops apple_tb_ops = {
	.pci_tunnel_disapprove_begin = begin_checked,
	.pci_tunnel_disapprove_end = end_checked,
};
static struct tb_switch first_router, chained_router;
static struct device_attribute dev_attr_authorized = { { "authorized" } };

static void setup(void)
{
	memset(&acio, 0, sizeof(acio));
	anhi.nhi.ops = &apple_tb_ops;
	domain.nhi = &anhi.nhi;
	first_router = (struct tb_switch){ .tb = &domain, .depth = 1, .route = 0x1, .authorized = 1,
					   .dev.registered = true };
	chained_router = (struct tb_switch){ .tb = &domain, .depth = 2, .route = 0x301, .authorized = 1,
					     .dev.registered = true };
	domain_refs = 0;
	domain_removed = domain_freed = false;
	tb_contended = restarted = disapprove_fail = lock_interrupted = false;
	before_tb_lock = NULL;
	during_quiesce = NULL;
	acio.dev = &cio_dev;
	acio.tbt_switch = &tbt;
	acio.pcie_tunnel_lock.m.cls = L_TUNNEL;
	acio.pcie_req_lock.m = (struct lockmodel){ .cls = L_REQ, .spin = true };
	anhi.acio = &acio;
	cur = &acio;
	memset(&tbt, 0, sizeof(tbt));
	memset(events, 0, sizeof(events));
	activate_ret = quiesce_ret = 0;
	during_activate = NULL;
	host_up = paths_down = router_live = false;
}

/* The Thunderbolt core runs both callbacks with tb->lock held. */
static int post_activate(void)
{
	int ret;

	mutex_lock(&tb_lock);
	paths_down = false;
	ret = apple_nhi_pci_tunnel_post_activate(&anhi.nhi);
	mutex_unlock(&tb_lock);
	return ret;
}

static int deactivate(void)
{
	int ret;

	mutex_lock(&tb_lock);
	ret = apple_nhi_pci_tunnel_deactivate(&anhi.nhi);
	/* The tb core then disables the adapters and tears the paths down. */
	paths_down = true;
	mutex_unlock(&tb_lock);
	return ret;
}

/* A write to the router's authorized attribute: kernfs holds its active reference around the store. */
static long store_inner(struct tb_switch *sw, const char *buf)
{
	long ret;

	lm_acquire(&kn_active);
	ret = authorized_store(&sw->dev, &dev_attr_authorized, buf, strlen(buf));
	lm_release(&kn_active);
	return ret;
}

static long store(struct tb_switch *sw, const char *buf)
{
	long ret;

	restarted = false;
	ret = store_inner(sw, buf);
	CHECK(!atomic_depth && !pm_refs && !domain_refs);
	for (int i = 0; i < L_N; i++)
		CHECK(!held[i]);
	return ret;
}

/* The hooks alone, as a second writer on another fd would run them. */
static void disapprove_begin(struct tb_switch *sw)
{
	CHECK(!tb_lock.m.held);
	apple_nhi_pci_tunnel_disapprove_begin(&anhi.nhi, sw);
	CHECK(!atomic_depth);
}

static void disapprove_end(struct tb_switch *sw)
{
	CHECK(!tb_lock.m.held);
	apple_nhi_pci_tunnel_disapprove_end(&anhi.nhi, sw);
}

static void run_work(void)
{
	CHECK(acio.pcie_tunnel_work.pending);
	acio.pcie_tunnel_work.pending = false;
	apple_cio_pcie_tunnel_work(&acio.pcie_tunnel_work.work);
	CHECK(!atomic_depth);
	for (int i = 0; i < L_N; i++)
		CHECK(!held[i]);
}

/* Orders that exist without the ACIO code. */
static void upstream_orders(void)
{
	/* tbnet_stop() -> tbnet_tear_down() -> tb_xdomain_disable_paths() */
	mutex_lock(&rtnl);
	mutex_lock(&conn);
	mutex_lock(&tb_lock);
	mutex_unlock(&tb_lock);
	mutex_unlock(&conn);
	mutex_unlock(&rtnl);
	/* tbnet_connected_work() -> tb_xdomain_enable_paths() */
	mutex_lock(&conn);
	mutex_lock(&tb_lock);
	mutex_unlock(&tb_lock);
	mutex_unlock(&conn);
	/* tb_handle_hotplug() -> tb_switch_remove() -> device_unregister(): drains the attribute */
	mutex_lock(&tb_lock);
	lm_acquire(&kn_active);
	lm_release(&kn_active);
	mutex_unlock(&tb_lock);
}

static int path[L_N + 1], depth;
static bool on_path[L_N], done[L_N];

static bool cycle_from(int v)
{
	path[depth++] = v;
	on_path[v] = true;
	for (int w = 0; w < L_N; w++) {
		if (!edge[v][w])
			continue;
		if (on_path[w]) {
			path[depth++] = w;
			return true;
		}
		if (!done[w] && cycle_from(w))
			return true;
	}
	on_path[v] = false;
	done[v] = true;
	depth--;
	return false;
}

static void check_acyclic(void)
{
	memset(on_path, 0, sizeof(on_path));
	memset(done, 0, sizeof(done));
	for (int v = 0; v < L_N; v++) {
		depth = 0;
		if (!done[v] && cycle_from(v)) {
			for (int i = 0; i < depth; i++)
				fprintf(stderr, "%s%s", i ? " -> " : "lock cycle: ", lock_name[path[i]]);
			fputc('\n', stderr);
			FAIL("circular lock dependency");
		}
	}
}

static void case_lock_order(void)
{
	setup();
	upstream_orders();
	CHECK(!post_activate());
	run_work();
	check_acyclic();
	CHECK(!deactivate());
	check_acyclic();
	run_work();
	CHECK(!post_activate());
	run_work();
	CHECK(apple_cio_stop_pcie_tunnel(&acio));
	apple_cio_reopen_pcie_tunnel(&acio, true);
	run_work();
	check_acyclic();
	/* A deauthorization and a new authorization through the attribute. */
	router_live = true;
	CHECK(store(&first_router, "0") == 1);
	if (acio.pcie_tunnel_work.pending)
		run_work();
	check_acyclic();
	CHECK(store(&first_router, "1") == 1);
	run_work();
	check_acyclic();
	/* The callbacks only nest the hand-off spinlock in tb->lock. */
	CHECK(edge[L_TB][L_REQ] && !edge[L_TB][L_TUNNEL] && !edge[L_TB][L_RESCAN]);
	CHECK(!edge[L_REQ][L_TUNNEL] && !edge[L_REQ][L_RESCAN]);
}

static void case_teardown_defers(void)
{
	setup();
	CHECK(!post_activate());
	CHECK(acio.pcie_tunnel_work.pending && !acio.pcie_tunnel_work.delay);
	run_work();
	CHECK(!strcmp(events, "A") && acio.pcie_tunnel_populated && tbt.ready == 1);
	CHECK(!acio.pcie_tunnel_work.pending);

	CHECK(!deactivate());
	CHECK(!strcmp(events, "A"));
	CHECK(!acio.pcie_tunnel_requested && acio.pcie_quiesce_pending);
	CHECK(acio.pcie_tunnel_work.pending && !acio.pcie_tunnel_work.delay);
	run_work();
	CHECK(!strcmp(events, "AQ") && !acio.pcie_quiesce_pending);
	CHECK(!acio.pcie_tunnel_work.pending && tbt.ready == 1 && !tbt.revalidate);
}

static void case_teardown_then_activation(void)
{
	setup();
	CHECK(!post_activate());
	run_work();
	CHECK(!deactivate());
	CHECK(!post_activate());
	run_work();
	/* The old hierarchy goes before the new tunnel's is brought up. */
	CHECK(!strcmp(events, "AQA") && !acio.pcie_quiesce_pending);
	CHECK(acio.pcie_tunnel_requested && tbt.ready == 2);
}

static void case_stopping(void)
{
	setup();
	CHECK(!post_activate());
	run_work();
	CHECK(apple_cio_stop_pcie_tunnel(&acio));
	CHECK(!strcmp(events, "AQ") && acio.pcie_tunnel_stopping);
	CHECK(!acio.pcie_tunnel_requested && !acio.pcie_tunnel_work.pending);

	/* Domain removal deactivates the tunnel; a late activation is refused. */
	CHECK(!deactivate());
	CHECK(!acio.pcie_quiesce_pending && !acio.pcie_tunnel_work.pending);
	CHECK(post_activate() == -ESHUTDOWN);
	CHECK(!acio.pcie_tunnel_requested && !acio.pcie_tunnel_work.pending);

	/* A port that stays up gets its tunnel back. */
	apple_cio_reopen_pcie_tunnel(&acio, true);
	CHECK(!acio.pcie_tunnel_stopping && acio.pcie_tunnel_requested);
	run_work();
	CHECK(!strcmp(events, "AQA"));
}

static void case_stop_returns_request(void)
{
	setup();
	CHECK(!post_activate());
	CHECK(apple_cio_stop_pcie_tunnel(&acio));
	CHECK(!acio.pcie_tunnel_requested && !acio.pcie_tunnel_work.pending);
	CHECK(!strcmp(events, ""));
	apple_cio_reopen_pcie_tunnel(&acio, false);
	CHECK(!acio.pcie_tunnel_work.pending);
	CHECK(!apple_cio_stop_pcie_tunnel(&acio));
}

static void case_system_sleep(void)
{
	setup();
	CHECK(!post_activate());
	run_work();
	acio.pcie_pm_prepared = true;
	CHECK(!deactivate());
	run_work();
	/* Endpoint drivers are suspended: their removal waits for resume. */
	CHECK(!strcmp(events, "A") && acio.pcie_quiesce_pending);
	acio.pcie_pm_prepared = false;
	mod_delayed_work(NULL, &acio.pcie_tunnel_work, 0); /* apple_nhi_complete() */
	run_work();
	CHECK(!strcmp(events, "AQ") && !acio.pcie_quiesce_pending);
}

static void teardown_during_activation(void)
{
	during_activate = NULL;
	CHECK(!deactivate());
}

static void case_retry_keeps_callback_run(void)
{
	setup();
	activate_ret = -EAGAIN;
	CHECK(!post_activate());
	during_activate = teardown_during_activation;
	run_work();
	CHECK(acio.pcie_tunnel_work.pending);
	/* The teardown queued during the bind wait runs at once. */
	CHECK(!acio.pcie_tunnel_work.delay);
	run_work();
	/* Nothing was populated: the queued teardown has nothing to remove. */
	CHECK(!strcmp(events, "A") && !acio.pcie_quiesce_pending);
	CHECK(!acio.pcie_tunnel_work.pending && !acio.pcie_tunnel_requested);
}

static void case_retries_end(void)
{
	setup();
	activate_ret = -EAGAIN;
	CHECK(!post_activate());
	run_work();
	CHECK(acio.pcie_tunnel_work.pending && acio.pcie_tunnel_work.delay == APPLE_CIO_PCIE_BIND_WAIT_MS);
	for (int i = 0; i < APPLE_CIO_PCIE_BIND_RETRIES; i++)
		run_work();
	CHECK(!acio.pcie_tunnel_work.pending && !acio.pcie_bind_retries);
	CHECK(tbt.revalidate == 1 && !tbt.ready);
	CHECK((int)strlen(events) == APPLE_CIO_PCIE_BIND_RETRIES + 1);
}

static void queued_run(void)
{
	if (acio.pcie_tunnel_work.pending)
		run_work();
}

static void case_deauthorize(void)
{
	setup();
	router_live = true;
	CHECK(!post_activate());
	run_work();
	CHECK(!strcmp(events, "A"));

	/* A router behind the dock: not the host's tunnel. */
	CHECK(store(&chained_router, "0") == 1);
	CHECK(!strcmp(events, "A") && !acio.pcie_tunnel_holds && !chained_router.authorized);

	/* The dock: removed and stopped while its tunnel is still up. */
	mod_delayed_work(NULL, &acio.pcie_tunnel_work, 0);
	before_tb_lock = queued_run;	/* a run queued meanwhile gets in first */
	CHECK(store(&first_router, "0") == 1);
	CHECK(!restarted && !first_router.authorized && !strcmp(events, "AQ"));
	CHECK(!acio.pcie_tunnel_holds && !acio.pcie_tunnel_requested);
	queued_run();
	CHECK(!strcmp(events, "AQ"));

	/* Authorized again: the hierarchy comes back. */
	CHECK(store(&first_router, "1") == 1);
	run_work();
	CHECK(!strcmp(events, "AQA") && tbt.ready == 2 && first_router.authorized);
}

static void case_deauthorize_refused(void)
{
	setup();
	router_live = true;
	CHECK(!post_activate());
	run_work();
	disapprove_fail = true;
	CHECK(store(&first_router, "0") == -EIO);
	/* The tunnel stays: the hierarchy comes back once the write ends. */
	CHECK(!acio.pcie_tunnel_holds && acio.pcie_tunnel_work.pending && !acio.pcie_tunnel_work.delay);
	run_work();
	CHECK(!strcmp(events, "AQA") && tbt.ready == 2);
}

static void case_deauthorize_contended(void)
{
	setup();
	router_live = true;
	CHECK(!post_activate());
	run_work();
	/* tb->lock is busy: the write waits for it instead of restarting. */
	tb_contended = true;
	CHECK(store(&first_router, "0") == 1);
	CHECK(!restarted && !strcmp(events, "AQ"));
	queued_run();
	CHECK(!strcmp(events, "AQ") && !acio.pcie_tunnel_holds);
}

static void unplug_first_router(void)
{
	/* tb_handle_hotplug(), under tb->lock */
	mutex_lock(&tb_lock);
	first_router.is_unplugged = true;
	first_router.dev.registered = false;
	router_live = false;
	CHECK(!apple_nhi_pci_tunnel_deactivate(&anhi.nhi));
	paths_down = true;
	/* tb_switch_remove() -> device_unregister() drains the attribute's active references. */
	if (kn_active.held)
		FAIL("router removal under tb->lock waits for the authorized store, which waits for PCI drivers");
	lm_acquire(&kn_active);
	lm_release(&kn_active);
	mutex_unlock(&tb_lock);
}

static void case_deauthorize_unplug_race(void)
{
	setup();
	router_live = true;
	upstream_orders();
	CHECK(!post_activate());
	run_work();
	/* The dock is unplugged while the write removes its functions. */
	during_quiesce = unplug_first_router;
	CHECK(store(&first_router, "0") == -ENODEV);
	CHECK(!strcmp(events, "AQ") && !acio.pcie_tunnel_holds && !acio.pcie_tunnel_requested);
	queued_run();
	CHECK(!strcmp(events, "AQ"));
	check_acyclic();
}

/*
 * The port's stop or the NHI's unbind, as apple_cio_stop() and apple_nhi_remove() do it: PCIe-C stopped,
 * then tb_domain_remove(): tb_stop() unregisters the routers under tb->lock without marking them
 * unplugged, and the domain, the NHI and its ops go with the domain's last reference.
 */
static void port_stop(void)
{
	apple_cio_stop_pcie_tunnel(&acio);
	mutex_lock(&tb_lock);
	CHECK(!apple_nhi_pci_tunnel_deactivate(&anhi.nhi));
	paths_down = true;
	if (kn_active.held)
		FAIL("router removal under tb->lock waits for the authorized store");
	first_router.dev.registered = chained_router.dev.registered = false;
	mutex_unlock(&tb_lock);
	domain_removed = true;
	if (!domain_refs)
		release_domain();
}

static void case_deauthorize_twice(void)
{
	setup();
	router_live = true;
	CHECK(!post_activate());
	run_work();
	CHECK(store(&first_router, "0") == 1);
	/* Already deauthorized: -EINVAL, as upstream. */
	CHECK(store(&first_router, "0") == -EINVAL);
	CHECK(!acio.pcie_tunnel_holds && !strcmp(events, "AQ"));
}

static void case_deauthorize_interrupted(void)
{
	setup();
	router_live = true;
	CHECK(!post_activate());
	run_work();
	/* Killed while waiting for tb->lock: nothing withdrawn, the hierarchy comes back. */
	lock_interrupted = true;
	CHECK(store(&first_router, "0") == -EINTR);
	CHECK(first_router.authorized && !acio.pcie_tunnel_holds && acio.pcie_tunnel_requested);
	run_work();
	CHECK(!strcmp(events, "AQA"));
}

static void case_store_port_stop(void)
{
	setup();
	router_live = true;
	CHECK(!post_activate());
	run_work();
	before_tb_lock = port_stop;
	CHECK(store(&first_router, "0") == -ENODEV);
	CHECK(domain_freed && !acio.pcie_tunnel_holds && !strcmp(events, "AQ"));
}

static void case_store_port_stop_chained(void)
{
	setup();
	router_live = true;
	CHECK(!post_activate());
	run_work();
	before_tb_lock = port_stop;
	CHECK(store(&chained_router, "0") == -ENODEV);
	CHECK(domain_freed && !acio.pcie_tunnel_holds);
}

/* A second writer on another fd, whose deauthorization fails, gets in while the first waits. */
static void second_writer(void)
{
	disapprove_fail = true;
	CHECK(store_inner(&first_router, "0") == -EIO);
	disapprove_fail = false;
	/* The worker gets pcie_tunnel_lock next: the first writer still holds activation off. */
	queued_run();
}

static void case_two_writers(void)
{
	setup();
	router_live = true;
	CHECK(!post_activate());
	run_work();
	before_tb_lock = second_writer;
	CHECK(store(&first_router, "0") == 1);
	queued_run();
	CHECK(!strcmp(events, "AQ") && !acio.pcie_tunnel_holds && !acio.pcie_tunnel_requested);
}

static struct pci_bus root_bus, rp_bus, us_bus, ds1_bus;
static struct pci_dev rp, us, ds1, ds2, behind, nic;
static struct pci_host_bridge bridge;
static struct apple_pcie_port port;
static struct device host_dev;
static struct platform_device host_pdev;

/* A root port, the dock's switch and its downstream ports; ds1's IRQ thread is under way. */
static void build_hierarchy(void)
{
	static const struct apple_pcie_hw hw = { .tunneled = true };

	rp = (struct pci_dev){ .name = "root port", .irq = 30, .bridge = true };
	us = (struct pci_dev){ .name = "dock upstream port", .irq = 31, .bridge = true };
	ds1 = (struct pci_dev){ .name = "dock downstream port 1", .irq = 32, .bridge = true };
	ds2 = (struct pci_dev){ .name = "dock downstream port 2", .irq = 33, .bridge = true };
	behind = (struct pci_dev){ .name = "function behind the chained router" };
	nic = (struct pci_dev){ .name = "dock network function", .irq = 34 };
	list_init(&root_bus.devices); list_init(&rp_bus.devices);
	list_init(&us_bus.devices); list_init(&ds1_bus.devices);
	rp.subordinate = &rp_bus; us.subordinate = &us_bus; ds1.subordinate = &ds1_bus;
	list_add_tail(&rp.bus_list, &root_bus.devices);
	list_add_tail(&us.bus_list, &rp_bus.devices);
	list_add_tail(&ds1.bus_list, &us_bus.devices);
	list_add_tail(&ds2.bus_list, &us_bus.devices);
	list_add_tail(&nic.bus_list, &us_bus.devices);
	list_add_tail(&behind.bus_list, &ds1_bus.devices);
	ndevs = 0;
	devs[ndevs++] = &rp; devs[ndevs++] = &us; devs[ndevs++] = &ds1;
	devs[ndevs++] = &ds2; devs[ndevs++] = &behind; devs[ndevs++] = &nic;
	ds1.ist_running = true;
	removals = ist_removals = port_stops = 0;
	bridge = (struct pci_host_bridge){ .bus = &root_bus };
	bridge.priv.hw = &hw;
	list_init(&bridge.priv.ports);
	port = (struct apple_pcie_port){ .started = true };
	list_add_tail(&port.entry, &bridge.priv.ports);
	drvdata = &bridge;
}

static void case_orderly_settles_hotplug(void)
{
	setup();
	build_hierarchy();
	CHECK(!apple_pcie_tunnel_remove_orderly(&host_dev, false));
	CHECK(ist_removals == 1 && removals == 5 && bridge.priv.bus_stopped);
	CHECK(!ds2.disconnected);	/* an orderly removal leaves them connected */
}

static void case_remove_settles_hotplug(void)
{
	setup();
	build_hierarchy();
	apple_pcie_remove(&host_pdev);
	CHECK(ist_removals == 1 && removals == 5 && ds2.disconnected);
	CHECK(!rescan_lock.m.held && !bus_sem_read);
}

static void case_quiesce_settles_hotplug(void)
{
	static struct pci_bus root_bus, rp_bus, us_bus, ds1_bus;
	static struct pci_dev rp = { .name = "root port", .irq = 30, .bridge = true },
		us = { .name = "dock upstream port", .irq = 31, .bridge = true },
		ds1 = { .name = "dock downstream port 1", .irq = 32, .bridge = true },
		ds2 = { .name = "dock downstream port 2", .irq = 33, .bridge = true },
		behind = { .name = "function behind the chained router" },
		nic = { .name = "dock network function", .irq = 34 };
	static const struct apple_pcie_hw hw = { .tunneled = true };
	static struct pci_host_bridge bridge;
	static struct apple_pcie_port port = { .started = true };
	static struct device host_dev;
	struct pci_dev *all[] = { &rp, &us, &ds1, &ds2, &behind, &nic };

	setup();
	list_init(&root_bus.devices); list_init(&rp_bus.devices);
	list_init(&us_bus.devices); list_init(&ds1_bus.devices);
	rp.subordinate = &rp_bus; us.subordinate = &us_bus; ds1.subordinate = &ds1_bus;
	list_add_tail(&rp.bus_list, &root_bus.devices);
	list_add_tail(&us.bus_list, &rp_bus.devices);
	list_add_tail(&ds1.bus_list, &us_bus.devices);
	list_add_tail(&ds2.bus_list, &us_bus.devices);
	list_add_tail(&nic.bus_list, &us_bus.devices);
	list_add_tail(&behind.bus_list, &ds1_bus.devices);
	ndevs = 0;
	for (unsigned int i = 0; i < sizeof(all) / sizeof(all[0]); i++)
		devs[ndevs++] = all[i];
	/* The router behind the dock lost its tunnel first: ds1's IRQ thread is under way. */
	ds1.ist_running = true;
	bridge.bus = &root_bus;
	bridge.priv.hw = &hw;
	list_init(&bridge.priv.ports);
	list_add_tail(&port.entry, &bridge.priv.ports);
	drvdata = &bridge;

	CHECK(!apple_pcie_tunnel_quiesce(&host_dev));
	for (int i = 0; i < ndevs; i++)
		CHECK(devs[i]->removed && devs[i]->disconnected);
	CHECK(ist_removals == 1 && removals == 5 && port_stops == 1);
	CHECK(bridge.priv.bus_stopped && !rescan_lock.m.held && !bus_sem_read);
	/* A second quiesce of a stopped host touches nothing. */
	CHECK(!apple_pcie_tunnel_quiesce(&host_dev));
	CHECK(removals == 5 && port_stops == 1);
}

int main(void)
{
	case_lock_order();
	case_teardown_defers();
	case_teardown_then_activation();
	case_stopping();
	case_stop_returns_request();
	case_system_sleep();
	case_retry_keeps_callback_run();
	case_retries_end();
	case_deauthorize();
	case_deauthorize_refused();
	case_deauthorize_contended();
	case_deauthorize_unplug_race();
	case_two_writers();
	case_deauthorize_twice();
	case_deauthorize_interrupted();
	case_store_port_stop();
	case_store_port_stop_chained();
	case_quiesce_settles_hotplug();
	case_orderly_settles_hotplug();
	case_remove_settles_hotplug();
	printf("cio-pcie-tunnel-lock-order: 20 cases passed\n");
	return 0;
}
'''


PCI_FUNCTIONS = ('apple_pcie_tunnel_add_bridge_irqs', 'apple_pcie_tunnel_settle_hotplug',
                 'apple_pcie_tunnel_quiesce', 'apple_pcie_tunnel_remove_orderly', 'apple_pcie_remove')


def build(ref, mutation):
    source = show(ref, DRIVER)
    pci = show(ref, PCIE)
    funcs = {name: function(source, name) for name in FUNCTIONS}
    funcs.update({name: function(source, name) if name + '(' in source else stub
                  for name, stub in OPTIONAL.items()})
    # Older revisions have no settle helpers: their quiesce runs alone.
    funcs.update({name: function(pci, name) for name in PCI_FUNCTIONS
                  if name not in ('apple_pcie_tunnel_add_bridge_irqs', 'apple_pcie_tunnel_settle_hotplug')
                  or name + '(' in pci})
    sw = show(ref, SWITCH)
    funcs.update({name: function(sw, name) for name in SWITCH_FUNCTIONS})
    funcs.update({name: function(sw, name) if name + '(' in sw else stub
                  for name, stub in SWITCH_OPTIONAL.items()})
    if mutation:
        name, *edits = MUTATIONS[mutation]
        for old, new in (edits[0] if len(edits) == 1 else [edits]):
            if old not in funcs[name]:
                raise SystemExit(f'mutation {mutation}: pattern not found')
            funcs[name] = funcs[name].replace(old, new, 1)
    # The ACIO cases call the modeled host; the hierarchy case calls the production quiesce.
    acio = '\n\n'.join(funcs[n] for n in FUNCTIONS + tuple(OPTIONAL)).replace(
        'apple_pcie_tunnel_quiesce(', 'acio_host_quiesce(')
    defines = '\n'.join(define(source, name) for name in
                        ('APPLE_CIO_PCIE_BIND_RETRIES', 'APPLE_CIO_PCIE_BIND_WAIT_MS'))
    pcie = '\n\n'.join([struct(pci, 'apple_pcie_tunnel_irqs')] +
                        [funcs[n] for n in PCI_FUNCTIONS if n in funcs])
    switch = '\n\n'.join(funcs[n] for n in tuple(SWITCH_OPTIONAL) + SWITCH_FUNCTIONS)
    # 26bbc670's begin returned nothing: its core ignored the result.
    begin_void = re.search(r'static void apple_nhi_pci_tunnel_disapprove_begin', funcs[
        'apple_nhi_pci_tunnel_disapprove_begin'])
    begin = ('#define BEGIN_CALL(nhi, sw) (apple_nhi_pci_tunnel_disapprove_begin(nhi, sw), true)\n'
             if begin_void else '#define BEGIN_CALL(nhi, sw) apple_nhi_pci_tunnel_disapprove_begin(nhi, sw)\n')
    return (PREFIX + defines + '\n' + acio + PCI_PREFIX + pcie + SWITCH_PREFIX + switch + '\n'
            + begin + MAIN)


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
        cfile, exe = out / 'cio-pcie-tunnel-lock-order.c', out / 'cio-pcie-tunnel-lock-order'
        cfile.write_text(code)
        subprocess.run([args.cc, '-std=gnu11', '-O1', '-g', '-Wall', '-Wextra', '-Werror',
                        '-Wno-unused-parameter', '-Wno-unused-function', '-Wno-format-overflow', '-Wno-sign-compare',
                        '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                        str(cfile), '-o', str(exe)], check=True)
        res = subprocess.run([str(exe)], capture_output=True, text=True)
        print(res.stdout + res.stderr, end='')
        return res.returncode

    if args.out:
        return run(args.out)
    with tempfile.TemporaryDirectory(prefix='cio-pcie-tunnel-lock-order-') as out:
        return run(Path(out))


if __name__ == '__main__':
    raise SystemExit(main())
