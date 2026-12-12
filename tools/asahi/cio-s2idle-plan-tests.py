#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise the T8132 suspend-to-idle CIO sleep plan's lifecycle with the actual bodies.

linux#5299/#5332: a suspend-to-idle with a PCIe tunnel up takes the port's CIO sleep. The plan
is made at PM_SUSPEND_PREPARE, ahead of the USB controller's notifier, and ends at
PM_POST_SUSPEND, or with the NHI if the NHI goes first (an unplug, a port restart, an
s2idle_teardown inside the chain).

The PM notifier chain is modeled with its rwsem: a lock that a notifier takes inside the chain
must never be held while a notifier is (un)registered (that waits for the rwsem for write), and
nothing (un)registers a notifier from inside the chain. The port's lock, the tunnel lock, the
NHI's device lock and the PHY's lock are tracked; the NHI's PHY handle must be held while the
plan is written.

The actual bodies: apple_cio_s2idle_pm_notify() and the probe/remove registration (apple.c),
apple_nhi_cio_s2idle_wanted/plan/drop() and apple_nhi_cio_bind_owner() (apple-cio-sleep.c).

  --old-ref REV  run the same lifecycle on REV's per-NHI notifier and expect it to fail
                 (7f674cf7: the NHI's notifier takes acio->lock in the chain while the NHI
                 (un)registers it under acio->lock: an ABBA against the chain's rwsem)
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sleep_test_utils import function  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
ACIO = 'drivers/thunderbolt/apple.c'
SLEEP = 'drivers/thunderbolt/apple-cio-sleep.c'

FIXTURE = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NOTIFY_DONE 0
#define PM_HIBERNATION_PREPARE 1
#define PM_POST_HIBERNATION 2
#define PM_SUSPEND_PREPARE 3
#define PM_POST_SUSPEND 4
#define EINVAL 22
#define EPROBE_DEFER 517
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define IS_ERR(p) ((unsigned long)(p) > (unsigned long)-4096L)
#define PTR_ERR(p) ((long)(p))
#define dev_info(dev, ...) ((void)(dev), plan_logs++)

/* The locks one task takes here, each a bit. */
enum { L_ACIO, L_TUNNEL, L_NHI_DEV, L_PHY };
struct mutex { int id; };
static unsigned held, chain_taken, registration_held, chain_port_locks;
static int chain_depth;
static unsigned plan_logs;

static void check_order(void)
{
	/* Held at a (un)registration, taken inside the chain: ABBA against the chain's rwsem. */
	if (chain_taken & registration_held) {
		fprintf(stderr, "FAIL line %d: lock mask %#x taken inside the PM chain and held while a PM notifier is (un)registered\n",
			__LINE__, chain_taken & registration_held);
		abort();
	}
}

static void mutex_lock(struct mutex *m)
{
	assert(!(held & 1u << m->id));
	held |= 1u << m->id;
	if (chain_depth)
		chain_taken |= 1u << m->id;
	chain_port_locks += chain_depth && m->id == L_ACIO;
	check_order();
}

static void mutex_unlock(struct mutex *m)
{
	assert(held & 1u << m->id);
	held &= ~(1u << m->id);
}

static struct mutex *guard_lock(struct mutex *m)
{
	mutex_lock(m);
	return m;
}

static void guard_unlock(struct mutex **m)
{
	mutex_unlock(*m);
}

#define CAT2(a, b) a##b
#define CAT(a, b) CAT2(a, b)
#define guard(type) struct mutex *CAT(_guard, __COUNTER__) __attribute__((cleanup(guard_unlock))) = guard_lock
#define scoped_guard(type, m) \
	for (struct mutex *_sg __attribute__((cleanup(guard_unlock))) = guard_lock(m), \
	     *_once = (struct mutex *)1; _once; _once = NULL)
#define lockdep_assert_held(m) assert(held & 1u << (m)->id)

/* The PM notifier chain, called in priority order (equal priorities in registration order). */
struct notifier_block {
	int (*notifier_call)(struct notifier_block *nb, unsigned long event, void *data);
	int priority;
};
static struct notifier_block *chain[8];
static unsigned chain_len;

static void registration(void)
{
	/* From inside the chain this waits for the chain's own rwsem. */
	if (chain_depth) {
		fprintf(stderr, "FAIL line %d: PM notifier (un)registered inside the PM notifier chain\n", __LINE__);
		abort();
	}
	registration_held |= held;
	check_order();
}

static int register_pm_notifier(struct notifier_block *nb)
{
	unsigned i = 0;

	registration();
	while (i < chain_len && chain[i]->priority >= nb->priority)
		i++;
	assert(chain_len < 8);
	memmove(&chain[i + 1], &chain[i], (chain_len - i) * sizeof(*chain));
	chain[i] = nb;
	chain_len++;
	return 0;
}

static int unregister_pm_notifier(struct notifier_block *nb)
{
	registration();
	for (unsigned i = 0; i < chain_len; i++) {
		if (chain[i] != nb)
			continue;
		memmove(&chain[i], &chain[i + 1], (chain_len - i - 1) * sizeof(*chain));
		chain_len--;
		return 0;
	}
	return -2;
}

static void call_chain(unsigned long event)
{
	chain_depth++;
	for (unsigned i = 0; i < chain_len; i++)
		chain[i]->notifier_call(chain[i], event, NULL);
	chain_depth--;
	assert(!held);
}

/* Devices, with their lock and devres actions (released in reverse, under the lock). */
struct device {
	struct mutex mutex;
	const void *driver;
	void *drvdata;
	struct { void (*fn)(void *data); void *data; } res[8];
	unsigned nres;
};
struct platform_device { struct device dev; };
struct device_node { int unused; };
struct of_phandle_args { struct device_node *np; };
struct dev_pm_domain_list { unsigned num_pds; };

static void device_lock(struct device *dev) { mutex_lock(&dev->mutex); }
static void device_unlock(struct device *dev) { mutex_unlock(&dev->mutex); }
static void *platform_get_drvdata(struct platform_device *pdev) { return pdev->dev.drvdata; }
static void put_device(struct device *dev) { (void)dev; }
static void of_node_put(struct device_node *np) { (void)np; }

static int devm_add_action_or_reset(struct device *dev, void (*fn)(void *), void *data)
{
	assert(dev->nres < 8);
	dev->res[dev->nres].fn = fn;
	dev->res[dev->nres].data = data;
	dev->nres++;
	return 0;
}

static void devres_release_all(struct device *dev)
{
	lockdep_assert_held(&dev->mutex);
	while (dev->nres) {
		dev->nres--;
		dev->res[dev->nres].fn(dev->res[dev->nres].data);
	}
}

/* The NHI's device: its driver data is the NHI. */
static struct platform_device nhi_pdev;

/* The port's PHY: one per port, a reference per NHI handle. */
struct phy { unsigned refs, sets; bool planned; };
static struct phy port_phy;
static struct mutex phy_lock = { L_PHY };

static void phy_put_action(void *data)
{
	struct phy *phy = data;

	assert(phy->refs);
	phy->refs--;
}

static struct phy *devm_of_phy_get(struct device *dev, struct device_node *np, const char *name)
{
	(void)np;
	assert(!strcmp(name, "cio"));
	port_phy.refs++;
	devm_add_action_or_reset(dev, phy_put_action, &port_phy);
	return &port_phy;
}

static void apple_atcphy_cio_sleep_plan(struct phy *phy, bool planned)
{
	/* The NHI's handle: only while the NHI holds it, under the NHI's device lock. */
	assert(phy == &port_phy && phy->refs);
	lockdep_assert_held(&nhi_pdev.dev.mutex);
	mutex_lock(&phy_lock);
	phy->planned = planned;
	phy->sets += planned;
	mutex_unlock(&phy_lock);
}

/* The NHI's DART: bound once per NHI. */
static struct platform_device dart_pdev;
static int dart_cio;
static int of_parse_phandle_with_args(struct device_node *np, const char *list, const char *cells,
				      int index, struct of_phandle_args *args)
{
	(void)np; (void)list; (void)cells; (void)index;
	args->np = NULL;
	return 0;
}
static struct platform_device *of_find_device_by_node(struct device_node *np)
{
	(void)np;
	return &dart_pdev;
}
static int apple_dart_cio_bind(struct device *dev, struct device *dart, void **cio)
{
	(void)dev; (void)dart;
	*cio = &dart_cio;
	return 0;
}

struct tb_nhi { int unused; };
struct apple_cio_hw { int unused; };
static const struct apple_cio_hw apple_cio_t8132_hw, apple_cio_other_hw;
struct apple_cio {
	const struct apple_cio_hw *hw;
	struct device_node *np;
	struct dev_pm_domain_list *pd_list;
	struct mutex lock, pcie_tunnel_lock;
	bool removing, resume_recovery_failed;
	unsigned current_cable_info;
	struct platform_device *nhi_pdev;
	struct notifier_block pm_notifier_s2idle;
	bool s2idle_asked;
	bool tunnel_up;	/* model: a PCIe-C tunnel populated */
};
struct apple_nhi {
	struct device *dev;
	struct device_node *np;
	struct apple_cio *acio;
	void *cio_dart;
	struct phy *cio_phy;
	struct { int (*router_sleep)(struct tb_nhi *nhi); int (*router_wake)(struct tb_nhi *nhi); } ops;
	bool cio_cycles, cio_s2idle;
	struct notifier_block cio_pm_nb;	/* the per-NHI notifier (--old-ref) */
};

static int apple_nhi_cio_router_sleep(struct tb_nhi *nhi) { (void)nhi; return 0; }
static int apple_nhi_cio_router_wake(struct tb_nhi *nhi) { (void)nhi; return 0; }

static bool no_platform, s2idle_teardown;
static bool pm_suspend_no_platform(void) { return no_platform; }
static bool apple_cio_sleep_tears_down(struct apple_cio *acio) { (void)acio; return no_platform && s2idle_teardown; }

static struct platform_device pcie_pdev;
static struct platform_device *apple_cio_find_pcie_tunnel(struct apple_cio *acio)
{
	lockdep_assert_held(&acio->pcie_tunnel_lock);
	return acio->tunnel_up ? &pcie_pdev : NULL;
}

/* ACTUAL */

static struct apple_cio acio_port;
static struct apple_nhi *nhi;
static bool dwc3_stops_host;

/* DWC3 (default priority): stops the host for a planned suspend-to-idle. */
static int dwc3_notify(struct notifier_block *nb, unsigned long event, void *data)
{
	(void)nb; (void)data;
	if (event == PM_SUSPEND_PREPARE)
		dwc3_stops_host = port_phy.planned;
	return NOTIFY_DONE;
}
static struct notifier_block dwc3_nb = { dwc3_notify, 0 };

/* NHI probe and removal, under acio->lock from a cable start and stop, as apple_cio_start/stop. */
static void cable_start(void)
{
	static struct apple_nhi nhis[4];
	static unsigned n;

	guard(mutex)(&acio_port.lock);
	acio_port.current_cable_info = 0x10;
	assert(n < 4);
	nhi = &nhis[n++];
	memset(nhi, 0, sizeof(*nhi));
	nhi->dev = &nhi_pdev.dev;
	nhi->acio = &acio_port;
	device_lock(&nhi_pdev.dev);
	nhi_pdev.dev.driver = "thunderbolt-apple-nhi";
	nhi_pdev.dev.drvdata = nhi;
	assert(!apple_nhi_cio_bind_owner(nhi));
	acio_port.nhi_pdev = &nhi_pdev;
	device_unlock(&nhi_pdev.dev);
}

static void nhi_remove_locked(void)
{
	lockdep_assert_held(&acio_port.lock);
	device_lock(&nhi_pdev.dev);
	acio_port.nhi_pdev = NULL;
	devres_release_all(&nhi_pdev.dev);
	nhi_pdev.dev.driver = NULL;
	nhi_pdev.dev.drvdata = NULL;
	device_unlock(&nhi_pdev.dev);
	acio_port.current_cable_info = 0;
}

static void cable_stop(void)
{
	guard(mutex)(&acio_port.lock);
	nhi_remove_locked();
}

/* The port's own notifier at 40: s2idle_teardown tears the NHI down inside the chain. */
static int teardown_notify(struct notifier_block *nb, unsigned long event, void *data)
{
	(void)nb; (void)data;
	if (event == PM_SUSPEND_PREPARE && apple_cio_sleep_tears_down(&acio_port) &&
	    acio_port.nhi_pdev)
		cable_stop();
	return NOTIFY_DONE;
}
static struct notifier_block teardown_nb = { teardown_notify, 40 };

static void acio_probe(struct apple_cio *acio)
{
	/* ACTUAL_PROBE */
	(void)acio;
}

static void acio_remove(struct apple_cio *acio)
{
	/* ACTUAL_REMOVE */
	(void)acio;
}

static void sleep_prepare(void)
{
	dwc3_stops_host = false;
	call_chain(PM_SUSPEND_PREPARE);
}

static void sleep_post(void)
{
	call_chain(PM_POST_SUSPEND);
}

int main(void)
{
	static struct dev_pm_domain_list pds = { 4 };
	unsigned cases = 0, sets, locks;

	acio_port.hw = &apple_cio_t8132_hw;
	acio_port.pd_list = &pds;
	acio_port.lock.id = L_ACIO;
	acio_port.pcie_tunnel_lock.id = L_TUNNEL;
	nhi_pdev.dev.mutex.id = L_NHI_DEV;
	register_pm_notifier(&dwc3_nb);
	register_pm_notifier(&teardown_nb);
	acio_probe(&acio_port);
	cable_start();

	/* A suspend-to-idle with a PCIe tunnel up: planned ahead of DWC3, ended after the wake. */
	acio_port.tunnel_up = true;
	no_platform = true;
	sleep_prepare();
	assert(nhi->cio_s2idle && port_phy.planned && dwc3_stops_host && plan_logs == 1);
	sleep_post();
	assert(!nhi->cio_s2idle && !port_phy.planned);
	cases++;

	/* A deep sleep takes the CIO sleep without a plan, and this notifier takes no port lock. */
	no_platform = false;
	locks = chain_port_locks;
	sleep_prepare();
	assert(!nhi->cio_s2idle && !port_phy.planned && !dwc3_stops_host);
	sleep_post();
	assert(chain_port_locks == locks);
	cases++;

	/* No PCIe tunnel, a port being removed or failed: the link stays up as before. */
	no_platform = true;
	for (unsigned bad = 0; bad < 3; bad++) {
		acio_port.tunnel_up = bad != 0;
		acio_port.removing = bad == 1;
		acio_port.resume_recovery_failed = bad == 2;
		sleep_prepare();
		assert(!nhi->cio_s2idle && !port_phy.planned && !dwc3_stops_host);
		sleep_post();
		cases++;
	}
	acio_port.removing = acio_port.resume_recovery_failed = false;

	/* The NHI goes before PM_POST_SUSPEND (an unplug handled after the wake): so does the plan. */
	acio_port.tunnel_up = true;
	sleep_prepare();
	assert(port_phy.planned);
	cable_stop();
	assert(!port_phy.planned && !port_phy.refs);
	sleep_post();
	assert(!port_phy.planned);
	cable_start();
	acio_port.tunnel_up = false;
	sleep_prepare();
	assert(!nhi->cio_s2idle && !port_phy.planned && !dwc3_stops_host);
	sleep_post();
	cases++;

	/* s2idle_teardown: the port tears its NHI down inside the chain; no plan is made for it. */
	acio_port.tunnel_up = true;
	s2idle_teardown = true;
	sets = port_phy.sets;
	sleep_prepare();
	assert(!acio_port.nhi_pdev && port_phy.sets == sets && !port_phy.planned && !dwc3_stops_host);
	sleep_post();
	s2idle_teardown = false;
	cable_start();
	sleep_prepare();
	assert(nhi->cio_s2idle && port_phy.planned && dwc3_stops_host);
	sleep_post();
	assert(!port_phy.planned);
	cases++;

	/* Another port generation registers nothing. */
	{
		unsigned len = chain_len;
		struct apple_cio other = { .hw = &apple_cio_other_hw };

		acio_probe(&other);
		assert(chain_len == len);
		acio_remove(&other);
		assert(chain_len == len);
		cases++;
	}

	/* Port removal: the cable stops, the notifier goes with no lock held. */
	cable_stop();
	acio_remove(&acio_port);
	assert(chain_len == 2);
	check_order();
	cases++;
	printf("PASS %u CIO s2idle plan lifecycle cases\n", cases);
	return 0;
}
'''

PROBE = re.compile(r'\tif \(acio->hw == &apple_cio_t8132_hw\) \{\n'
                   r'\t\tacio->pm_notifier_s2idle\.notifier_call = [^\n]+\n'
                   r'\t\tacio->pm_notifier_s2idle\.priority = [^\n]+\n'
                   r'\t\tregister_pm_notifier\(&acio->pm_notifier_s2idle\);\n\t\}\n')
REMOVE = re.compile(r'\tif \(acio->hw == &apple_cio_t8132_hw\)\n'
                    r'\t\tunregister_pm_notifier\(&acio->pm_notifier_s2idle\);\n')

POST = '\t\tif (!READ_ONCE(acio->s2idle_asked))\n\t\t\treturn NOTIFY_DONE;\n\t\tplan = false;\n'
MUTATIONS = {
    # The plan stays on the PHY when the NHI goes before PM_POST_SUSPEND.
    'keep-plan-past-nhi': ('\tWRITE_ONCE(anhi->cio_s2idle, false);\n\tapple_atcphy_cio_sleep_plan(anhi->cio_phy, false);\n}',
                           '\tWRITE_ONCE(anhi->cio_s2idle, false);\n}'),
    # The plan read without the port's lock.
    'plan-without-port-lock': ('\tguard(mutex)(&acio->lock);\n\tWRITE_ONCE(acio->s2idle_asked, plan);\n',
                               '\tWRITE_ONCE(acio->s2idle_asked, plan);\n'),
    # The plan written without the NHI held.
    'plan-without-nhi-lock': ('\tdevice_lock(&pdev->dev);\n\tanhi = platform_get_drvdata(pdev);',
                              '\tanhi = platform_get_drvdata(pdev);'),
    # A plan made for a port torn down for the sleep.
    'plan-for-teardown': ('!pm_suspend_no_platform() || apple_cio_sleep_tears_down(acio)',
                          '!pm_suspend_no_platform()'),
    # The plan not ended after the wake.
    'plan-kept-after-wake': (POST, '\t\treturn NOTIFY_DONE;\n'),
    # Ended only if it was asked for at entry: forgetting that keeps the plan.
    'forget-asked': ('WRITE_ONCE(acio->s2idle_asked, plan);', '(void)0;'),
    # A deep sleep's entry or end waits for the port's lock (a port restart) in this notifier.
    'deep-entry-takes-port-lock': ('\t\tif (!pm_suspend_no_platform() || apple_cio_sleep_tears_down(acio))\n\t\t\treturn NOTIFY_DONE;\n\t\tplan = true;\n',
                                   '\t\tplan = pm_suspend_no_platform() && !apple_cio_sleep_tears_down(acio);\n'),
    'deep-end-takes-port-lock': (POST, '\t\tplan = false;\n'),
    # Behind DWC3's notifier, which then keeps the host.
    'plan-after-dwc3': ('acio->pm_notifier_s2idle.priority = 120;', 'acio->pm_notifier_s2idle.priority = -1;'),
    # Registered by the NHI again, under the port's lock.
    'nhi-registers-notifier': ('\t/* Planned for a suspend-to-idle by the port\'s notifier, see above. */\n\tanhi->cio_cycles = true;\n',
                               '\tanhi->cio_cycles = true;\n\tregister_pm_notifier(&anhi->cio_pm_nb);\n'),
}


def show(ref, path):
    return subprocess.run(['git', '-C', str(ROOT), 'show', f'{ref}:{path}'], check=True,
                          capture_output=True, text=True).stdout


def fixture(acio, sleep):
    if 'apple_cio_s2idle_pm_notify' in acio:
        names = ((sleep, 'apple_nhi_cio_s2idle_wanted'), (sleep, 'apple_nhi_cio_s2idle_plan'),
                 (sleep, 'apple_nhi_cio_s2idle_drop'), (sleep, 'apple_nhi_cio_bind_owner'),
                 (acio, 'apple_cio_s2idle_pm_notify'))
        probe, remove = PROBE.search(acio), REMOVE.search(acio)
        assert probe and remove, 'the port registers and unregisters its s2idle notifier'
        probe, remove = probe.group(), remove.group()
    else:
        # The per-NHI notifier: registered by the NHI's bind, unregistered by its devres.
        names = ((sleep, 'apple_nhi_cio_s2idle_wanted'), (sleep, 'apple_nhi_cio_pm_notify'),
                 (sleep, 'apple_nhi_cio_pm_unregister'), (sleep, 'apple_nhi_cio_bind_owner'))
        probe = remove = ''
    actual = '\n'.join(function(src, name) for src, name in names)
    return (FIXTURE.replace('/* ACTUAL */', actual)
            .replace('\t/* ACTUAL_PROBE */\n', probe)
            .replace('\t/* ACTUAL_REMOVE */\n', remove))


def build_run(out, name, text):
    unit, binary = out / (name + '.c'), out / name
    unit.write_text(text)
    subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function',
                    '-Wno-unused-parameter', '-g', '-fsanitize=address,undefined',
                    str(unit), '-o', str(binary)], check=True)
    run = subprocess.run([str(binary)], capture_output=True, text=True, timeout=20)
    return {'exit': run.returncode, 'stdout': run.stdout, 'stderr': run.stderr}


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--old-ref')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='cio-s2idle-plan-') as tmp:
        out = args.output or Path(tmp)
        out.mkdir(parents=True, exist_ok=True)
        if args.old_ref:
            result = build_run(out, 'old', fixture(show(args.old_ref, ACIO), show(args.old_ref, SLEEP)))
            print(json.dumps({'old': result}, indent=2))
            return 1 if result['exit'] else 0
        acio, sleep = (ROOT / ACIO).read_text(), (ROOT / SLEEP).read_text()
        # The NHI comes and goes with the cable under the port's lock: it registers no PM notifier.
        assert not re.search(r'\b(un)?register_pm_notifier\(', sleep), \
            'apple-cio-sleep.c (the NHI) must not (un)register a PM notifier'
        real = fixture(acio, sleep)
        results = {'real': build_run(out, 'real', real)}
        assert results['real']['exit'] == 0, results['real']
        print(results['real']['stdout'], end='')
        for name, (old, new) in MUTATIONS.items():
            assert real.count(old) == 1, name
            results[name] = build_run(out, name, real.replace(old, new))
            assert results[name]['exit'] != 0, (name, results[name])
        (out / 'receipt.json').write_text(json.dumps(results, indent=2) + '\n')
        print(f'PASS {len(MUTATIONS)} negative controls')
    return 0


if __name__ == '__main__':
    sys.exit(main())
