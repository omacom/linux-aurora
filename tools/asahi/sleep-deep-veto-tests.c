// SPDX-License-Identifier: GPL-2.0-only
/*
 * A deep sleep that a driver vetoes before it starts: pm_suspend() takes s2idle for that one
 * sleep, and deep again once nothing vetoes. The PM core, the sleep driver's veto list and the
 * USB4 port's check are the production functions; the rest is stubbed.
 */
#include <assert.h>
#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint32_t u32;
typedef int suspend_state_t;
#define PM_SUSPEND_ON 0
#define PM_SUSPEND_TO_IDLE 1
#define PM_SUSPEND_STANDBY 2
#define PM_SUSPEND_MEM 3
#define PM_SUSPEND_MAX 4
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define GFP_KERNEL 0
#define EXPORT_SYMBOL(x)
#define EXPORT_SYMBOL_GPL(x)
#define __maybe_unused __attribute__((unused))
#define container_of(ptr, type, member) ((type *)((char *)(ptr) - offsetof(type, member)))

struct list_head {
	struct list_head *next, *prev;
};

#define LIST_HEAD(name) struct list_head name = { &(name), &(name) }

static void list_add_tail(struct list_head *node, struct list_head *head)
{
	node->prev = head->prev;
	node->next = head;
	head->prev->next = node;
	head->prev = node;
}

static void list_del(struct list_head *node)
{
	node->prev->next = node->next;
	node->next->prev = node->prev;
	node->next = NULL;
	node->prev = NULL;
}

static bool list_empty(const struct list_head *head)
{
	return head->next == head;
}

#define list_for_each_entry(pos, head, member)                                   \
	for (pos = container_of((head)->next, typeof(*pos), member);             \
	     &pos->member != (head);                                             \
	     pos = container_of(pos->member.next, typeof(*pos), member))

/* A mutex taken twice, or released when free, is a bug in the code under test. */
struct mutex {
	bool held;
};

#define DEFINE_MUTEX(name) struct mutex name

static struct mutex *mutex_guard_take(struct mutex *lock)
{
	assert(!lock->held);
	lock->held = true;
	return lock;
}

static void mutex_guard_release(struct mutex **lock)
{
	assert((*lock)->held);
	(*lock)->held = false;
}

#define GUARD_NAME_(n) guard_##n
#define GUARD_NAME(n) GUARD_NAME_(n)
#define guard(type)                                                               \
	struct type *__attribute__((cleanup(type##_guard_release)))               \
	GUARD_NAME(__COUNTER__) = type##_guard_take
#define scoped_guard(type, lock)                                                  \
	for (struct type *scope_ = type##_guard_take(lock); scope_;               \
	     type##_guard_release(&scope_), scope_ = NULL)

/* A device with what devres needs: its allocations and actions, undone at unbind. */
struct device {
	const char *name;
	void *drvdata;
	void *allocs[4];
	unsigned int nallocs;
	void (*actions[4])(void *data);
	void *action_data[4];
	unsigned int nactions;
};

struct platform_device {
	struct device dev;
};

static const char *dev_name(const struct device *dev)
{
	return dev->name;
}

static void *dev_get_drvdata(const struct device *dev)
{
	return dev->drvdata;
}

static void *devm_kzalloc(struct device *dev, size_t size, int gfp)
{
	void *p = calloc(1, size);

	(void)gfp;
	assert(p && dev->nallocs < 4);
	dev->allocs[dev->nallocs++] = p;
	return p;
}

static int devm_add_action_or_reset(struct device *dev, void (*action)(void *data), void *data)
{
	assert(dev->nactions < 4);
	dev->actions[dev->nactions] = action;
	dev->action_data[dev->nactions++] = data;
	return 0;
}

static void unbind(struct device *dev)
{
	while (dev->nactions--)
		dev->actions[dev->nactions](dev->action_data[dev->nactions]);
	dev->nactions = 0;
	while (dev->nallocs--)
		free(dev->allocs[dev->nallocs]);
	dev->nallocs = 0;
}

static char logged[4096];

static void log_line(const char *prefix, const char *fmt, ...)
{
	size_t len = strlen(logged);
	va_list ap;

	va_start(ap, fmt);
	snprintf(logged + len, sizeof(logged) - len, "%s: ", prefix);
	len = strlen(logged);
	vsnprintf(logged + len, sizeof(logged) - len, fmt, ap);
	va_end(ap);
}

#define pr_info(fmt, ...) log_line("PM", fmt, ##__VA_ARGS__)
#define dev_info(dev, fmt, ...) log_line(dev_name(dev), fmt, ##__VA_ARGS__)

/* The PM core around pm_suspend(). */
struct platform_suspend_ops {
	bool (*deep_vetoed)(void);
};

static const char *const mem_sleep_labels[] = {
	[PM_SUSPEND_TO_IDLE] = "s2idle",
	[PM_SUSPEND_STANDBY] = "shallow",
	[PM_SUSPEND_MEM] = "deep",
};

static const struct platform_suspend_ops *suspend_ops __maybe_unused;
static suspend_state_t entered = PM_SUSPEND_ON;
static int enter_error, saved_errno = 1;

static int enter_state(suspend_state_t state)
{
	entered = state;
	return enter_error;
}

static void dpm_save_errno(int error)
{
	saved_errno = error;
}

/* A DT node, and the sleep driver's lookup of a gate's node: each found one is referenced. */
struct device_node {
	const char *name;
	int refs;
};

struct apple_sleep_gate_coproc {
	struct device_node *node;
};

static struct device_node *sleep_gate_node(const struct apple_sleep_gate_coproc *g)
{
	if (g->node)
		g->node->refs++;
	return g->node;
}

/* The node name up to its unit address, as the kernel's helper compares it. */
static bool __maybe_unused of_node_name_eq(const struct device_node *np, const char *name)
{
	size_t len = strcspn(np->name, "@");

	return strlen(name) == len && !strncmp(np->name, name, len);
}

static void __maybe_unused of_node_put(struct device_node *np)
{
	if (np)
		np->refs--;
}

/* The sleep driver. */
struct apple_sleep_soc {
	bool apcie_ports_host;
	bool require_enclave;
	const struct apple_sleep_gate_coproc *gate_coprocs;
	unsigned int ngate_coprocs;
};

struct apple_sleep {
	const struct apple_sleep_soc *soc;
	struct device *dev;
	bool apcie_ports_unowned;
	bool sep_gated;
	bool gp_pcie_undescribed;
};

static struct apple_sleep *apple_sleep;

/* The M4 Max's own sleep driver, which has its own suspend ops. */
struct t6041_sleep {
	struct device *dev;
};

static struct t6041_sleep *t6041_sleep;
static LIST_HEAD(sleep_deep_vetoes);
static DEFINE_MUTEX(sleep_deep_veto_lock);
static bool apcie_ports_host_owned;
static bool enclave_bound;
static unsigned int asked;

struct apple_rtkit {
	bool running;
};

struct t8103_pmp {
	struct apple_rtkit *rtk;
	int error;
};

static bool apple_rtkit_is_running(struct apple_rtkit *rtk)
{
	return rtk->running;
}

/* A USB4 port. */
struct apple_cio {
	struct mutex lock, pcie_tunnel_lock;
	bool removing, resume_recovery_failed;
	u32 current_cable_info;
	bool pcie_tunnel_requested, pcie_tunnel_populated;
};

static struct platform_device tunnel_host = { .dev = { .name = "530000000.pcie" } };
static bool tunnel_host_found = true;
static int tunnel_removable = 0, tunnel_refs;
static struct apple_cio *tunnel_acio;

static struct platform_device *apple_cio_find_pcie_tunnel(struct apple_cio *acio)
{
	/* Under both of the port's locks, as the teardown looks it up. */
	assert(acio->lock.held && acio->pcie_tunnel_lock.held);
	if (!acio->pcie_tunnel_populated || !tunnel_host_found)
		return NULL;
	tunnel_refs++;
	return &tunnel_host;
}

static void put_device(struct device *dev)
{
	assert(dev == &tunnel_host.dev && tunnel_refs > 0);
	tunnel_refs--;
}

static int apple_pcie_tunnel_can_remove_orderly(struct device *dev, bool in_use_too)
{
	assert(dev == &tunnel_host.dev && !in_use_too);
	assert(tunnel_acio && tunnel_acio->lock.held && tunnel_acio->pcie_tunnel_lock.held);
	return tunnel_removable;
}

/* The SEP PM shim around sep_pm_register(), sep_pm_unregister() and sep_pm_notify(). */
#define NOTIFY_DONE 0x0000
#define NOTIFY_OK 0x0001
#define PM_HIBERNATION_PREPARE 0x0001
#define PM_POST_HIBERNATION 0x0002
#define PM_SUSPEND_PREPARE 0x0003
#define PM_POST_SUSPEND 0x0004
#define PM_RESTORE_PREPARE 0x0005
#define PM_POST_RESTORE 0x0006

struct notifier_block {
	int (*notifier_call)(struct notifier_block *nb, unsigned long action, void *data);
};

static void (*sep_pm_event)(bool entering);
static void (*sep_pm_hib)(int phase);
static int (*sep_pm_sleep)(void);
static void (*sep_pm_wake)(void);
static bool (*sep_pm_told)(void);
static void (*sep_pm_shutdown)(void);
static struct notifier_block sep_pm_nb, sep_reboot_nb;
static int pm_notifier_err, reboot_notifier_err;
static bool pm_notifier_registered, reboot_notifier_registered;
static bool hibernate_restored_cold, sep_diag_sleeping, last_sep_event;
static int last_hib_phase = -1;

static int register_pm_notifier(struct notifier_block *nb)
{
	assert(nb == &sep_pm_nb && !pm_notifier_registered);
	if (pm_notifier_err)
		return pm_notifier_err;
	pm_notifier_registered = true;
	return 0;
}

static int unregister_pm_notifier(struct notifier_block *nb)
{
	assert(nb == &sep_pm_nb && pm_notifier_registered);
	pm_notifier_registered = false;
	return 0;
}

static int register_reboot_notifier(struct notifier_block *nb)
{
	assert(nb == &sep_reboot_nb && !reboot_notifier_registered);
	if (reboot_notifier_err)
		return reboot_notifier_err;
	reboot_notifier_registered = true;
	return 0;
}

static int unregister_reboot_notifier(struct notifier_block *nb)
{
	assert(nb == &sep_reboot_nb && reboot_notifier_registered);
	reboot_notifier_registered = false;
	return 0;
}

static bool pm_hibernate_restored_cold(void)
{
	return hibernate_restored_cold;
}

static void sep_diag_sleep(bool sleeping)
{
	sep_diag_sleeping = sleeping;
}

static void test_sep_event(bool entering)
{
	last_sep_event = entering;
}

static void test_sep_hib(int phase)
{
	last_hib_phase = phase;
}

/* ACTUAL_FUNCTIONS */

static bool counted_vetoed(void)
{
	asked++;
	return apple_sleep_deep_vetoed();
}

static const struct platform_suspend_ops apple_ops = { .deep_vetoed = counted_vetoed };
static const struct platform_suspend_ops t6041_ops = { .deep_vetoed = t6041_sleep_deep_vetoed };
static const struct platform_suspend_ops other_ops = { 0 };

#define sleep_as(state, expect, why) sleep_as_at(state, expect, why, __LINE__)

static void sleep_as_at(suspend_state_t state, suspend_state_t expect, const char *why, int line)
{
	char want[64];

	logged[0] = '\0';
	entered = PM_SUSPEND_ON;
	assert(pm_suspend(state) == enter_error);
	assert(saved_errno == enter_error);
	snprintf(want, sizeof(want), "PM: suspend entry (%s)\n", mem_sleep_labels[expect]);
	if (entered != expect || !strstr(logged, want)) {
		fprintf(stderr, "FAIL line %d: %s: asked %s, entered %s\n%s", line, why,
			mem_sleep_labels[state], mem_sleep_labels[entered], logged);
		abort();
	}
	assert(!strstr(logged, "vetoed") == (expect == state));
	printf("ok - %s\n", why);
}

int main(void)
{
	static const struct apple_sleep_soc t8132 = { .apcie_ports_host = true };
	static const struct apple_sleep_soc t6040 = { .require_enclave = true };
	static const struct apple_sleep_soc other = { 0 };
	struct device sleep_dev = { .name = "23d2b0000.sleep" };
	struct device pmp = { .name = "2a0000000.pmp" };
	struct apple_rtkit rtk = { .running = true };
	struct t8103_pmp m1 = { .rtk = &rtk };
	struct device pmp_dev = { .name = "23bc00000.coprocessor", .drvdata = &m1 };
	struct device port = { .name = "501ac0000.cio" };
	struct apple_cio acio = { .current_cable_info = 0x1 };
	struct apple_sleep s = { .soc = &other, .dev = &sleep_dev };

	/* A platform without the callback: deep stays deep. */
	suspend_ops = &other_ops;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "no callback, deep");

	/* A driver that knows at its probe, before the sleep driver's: it still counts. */
	assert(devm_apple_sleep_deep_veto(&pmp, NULL) == 0);
	apple_sleep = &s;
	suspend_ops = &apple_ops;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE, "static veto: s2idle instead of deep");
	assert(strstr(logged, "deep sleep vetoed by 2a0000000.pmp"));

	/* A sleep that isn't deep asks nothing and stays what it was. */
	asked = 0;
	sleep_as(PM_SUSPEND_TO_IDLE, PM_SUSPEND_TO_IDLE, "s2idle stays s2idle");
	sleep_as(PM_SUSPEND_STANDBY, PM_SUSPEND_STANDBY, "shallow stays shallow");
	assert(!asked);

	/* An error from the s2idle sleep is still the caller's. */
	enter_error = -EBUSY;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE, "s2idle error returned");
	enter_error = 0;

	/* Unbound, it vetoes no more. */
	unbind(&pmp);
	assert(list_empty(&sleep_deep_vetoes));
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "veto gone: deep again");

	assert(devm_apple_sleep_deep_veto(&pmp_dev, t8103_pmp_deep_vetoed) == 0);
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "healthy T8103 PMP: deep");
	rtk.running = false;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE, "T8103 PMP stopped: s2idle");
	rtk.running = true;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "T8103 PMP running again: deep");
	m1.error = -ETIMEDOUT;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE, "T8103 PMP wake failed: s2idle");
	assert(strstr(logged, "deep sleep vetoed by 23bc00000.coprocessor"));
	unbind(&pmp_dev);
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "T8103 PMP veto removed: deep");

	/* T8132 with no host that sets its PCIe ports up again after a deep sleep. */
	s.soc = &t8132;
	s.apcie_ports_unowned = true;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE, "orphaned PCIe ports: s2idle");
	apple_sleep_apcie_ports_owned(true);
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "host owns the ports: deep");
	s.soc = &other;

	/* T6030/T6031 with a GP PCIe table or window missing: known since probe, s2idle. */
	s.gp_pcie_undescribed = true;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE, "no GP PCIe tables: s2idle");
	assert(strstr(logged, "deep sleep vetoed: GP PCIe tables or windows missing"));
	sleep_as(PM_SUSPEND_TO_IDLE, PM_SUSPEND_TO_IDLE, "no GP PCIe tables, s2idle asked: s2idle");
	s.gp_pcie_undescribed = false;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "GP PCIe tables there: deep");

	/* T6040/T6000 requiring apple_sep: fall back to s2idle while PM is unregistered. */
	s.soc = &t6040;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE, "unbound enclave: s2idle");
	assert(strstr(logged, "deep sleep vetoed: apple_sep PM is not registered"));

	pm_notifier_err = -ENOMEM;
	assert(sep_pm_register(NULL, test_sep_event, test_sep_hib, NULL, NULL, NULL, NULL) ==
	       -ENOMEM);
	assert(!pm_notifier_registered && !reboot_notifier_registered && !sep_pm_event);
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE, "pm notifier register fail: s2idle");
	pm_notifier_err = 0;

	reboot_notifier_err = -ENOMEM;
	assert(sep_pm_register(NULL, test_sep_event, test_sep_hib, NULL, NULL, NULL, NULL) ==
	       -ENOMEM);
	assert(!pm_notifier_registered && !reboot_notifier_registered && !sep_pm_event);
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE, "reboot notifier register fail: s2idle");
	reboot_notifier_err = 0;

	assert(sep_pm_register(NULL, test_sep_event, test_sep_hib, NULL, NULL, NULL, NULL) == 0);
	assert(pm_notifier_registered && reboot_notifier_registered);
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "registered enclave: deep");

	hibernate_restored_cold = false;
	last_hib_phase = -1;
	assert(sep_pm_notify(&sep_pm_nb, PM_POST_HIBERNATION, NULL) == NOTIFY_OK);
	assert(last_hib_phase == 1 && !last_sep_event && !sep_diag_sleeping);
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "in-place hibernate resume keeps enclave: deep");

	hibernate_restored_cold = true;
	last_hib_phase = -1;
	assert(sep_pm_notify(&sep_pm_nb, PM_POST_HIBERNATION, NULL) == NOTIFY_OK);
	assert(last_hib_phase == 2 && !last_sep_event && !sep_diag_sleeping);
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE, "cold hibernate restore vetoes: s2idle");
	hibernate_restored_cold = false;

	sep_pm_unregister();
	assert(!pm_notifier_registered && !reboot_notifier_registered && !sep_pm_event);
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE, "unregistered after cold restore: s2idle");

	assert(sep_pm_register(NULL, test_sep_event, test_sep_hib, NULL, NULL, NULL, NULL) == 0);
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "rebound enclave: deep");
	sep_pm_unregister();
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE, "enclave unregistered again: s2idle");
	s.soc = &other;

	/* Which SoCs that is: a gate list with a node named "sep", whatever its unit address. */
	{
		struct device_node sep = { .name = "sep@242400000" };
		struct device_node aop = { .name = "aop@24ac00000" };
		struct device_node sepos = { .name = "sepos@0" };
		const struct apple_sleep_gate_coproc with_sep[] = {
			{ .node = &aop }, { .node = NULL }, { .node = &sep },
		};
		const struct apple_sleep_gate_coproc without[] = {
			{ .node = &aop }, { .node = &sepos }, { .node = NULL },
		};
		const struct apple_sleep_soc gated = { .gate_coprocs = with_sep, .ngate_coprocs = 3 };
		const struct apple_sleep_soc ungated = { .gate_coprocs = without, .ngate_coprocs = 3 };
		const struct apple_sleep_soc no_gates = { 0 };

		assert(apple_sleep_gates_sep(&gated));
		assert(!apple_sleep_gates_sep(&ungated));
		assert(!apple_sleep_gates_sep(&no_gates));
		assert(!sep.refs && !aop.refs && !sepos.refs);
		printf("ok - gate lists naming the SEP\n");
	}

	/* Any other SoC whose gate list names the SEP: its gate refuses an unbound one late. */
	s.sep_gated = true;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE, "SEP gate, unbound enclave: s2idle");
	assert(strstr(logged, "deep sleep vetoed: apple_sep PM is not registered"));
	assert(sep_pm_register(NULL, test_sep_event, test_sep_hib, NULL, NULL, NULL, NULL) == 0);
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "SEP gate, registered enclave: deep");
	sep_pm_unregister();
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE, "SEP gate, enclave gone again: s2idle");
	s.sep_gated = false;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "no SEP gate, no enclave: deep");

	/* A USB4 port asks its PCIe tunnel each time. */
	port.drvdata = &acio;
	tunnel_acio = &acio;
	assert(devm_apple_sleep_deep_veto(&port, apple_cio_deep_vetoed) == 0);
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "port, no PCIe tunnel: deep");
	acio.pcie_tunnel_populated = true;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "port, removable tunnel: deep");
	tunnel_removable = -EOPNOTSUPP;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE, "eGPU behind the port: s2idle");
	assert(strstr(logged, "deep sleep vetoed by 501ac0000.cio"));
	tunnel_removable = -EBUSY;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE, "disk in use behind the port: s2idle");
	acio.pcie_tunnel_populated = false;
	acio.pcie_tunnel_requested = true;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "tunnel asked for, not up yet: deep");
	acio.pcie_tunnel_populated = true;
	tunnel_host_found = false;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "no tunnelled host: deep");
	tunnel_host_found = true;
	acio.current_cable_info = 0;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "nothing plugged in: deep");
	acio.current_cable_info = 0x1;
	acio.removing = true;
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "port going away: deep");
	acio.removing = false;
	unbind(&port);
	assert(list_empty(&sleep_deep_vetoes));
	sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "port unbound: deep");

	assert(!tunnel_refs && !acio.lock.held && !acio.pcie_tunnel_lock.held);

	/* The M4 Max: its sleep driver asks for the enclave and then the same driver list. */
	{
		struct device t6041_dev = { .name = "5023a0000.sleep" };
		struct t6041_sleep t = { .dev = &t6041_dev };
		struct device dwc3 = { .name = "702280000.usb" };

		t6041_sleep = &t;
		suspend_ops = &t6041_ops;
		sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE, "T6041, unbound enclave: s2idle");
		assert(strstr(logged, "deep sleep vetoed: apple_sep PM is not registered"));
		assert(sep_pm_register(NULL, test_sep_event, test_sep_hib, NULL, NULL, NULL,
				       NULL) == 0);
		sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "T6041, registered enclave: deep");
		assert(devm_apple_sleep_deep_veto(&dwc3, NULL) == 0);
		sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE, "T6041, a driver vetoes: s2idle");
		assert(strstr(logged, "5023a0000.sleep: deep sleep vetoed by 702280000.usb"));
		unbind(&dwc3);
		sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_MEM, "T6041, veto gone: deep");
		sep_pm_unregister();
		t6041_sleep = NULL;
		sleep_as(PM_SUSPEND_MEM, PM_SUSPEND_TO_IDLE,
			 "T6041 driver gone, unbound enclave: s2idle");
		suspend_ops = &apple_ops;
	}
	return 0;
}
