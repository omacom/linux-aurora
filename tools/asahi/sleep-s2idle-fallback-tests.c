// SPDX-License-Identifier: GPL-2.0-only
/*
 * Host test for deep-sleep -> s2idle fallback when a tunneled PCIe-C device
 * (e.g. a Thunderbolt eGPU or an open external NVMe disk) cannot be removed.
 */
#include <assert.h>
#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define BIT(n) (1U << (n))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define container_of(ptr, type, member) \
	((type *)((char *)(ptr) - offsetof(type, member)))

#define PM_SUSPEND_ON		0
#define PM_SUSPEND_TO_IDLE	1
#define PM_SUSPEND_STANDBY	2
#define PM_SUSPEND_MEM		3
#define PM_SUSPEND_MAX		4
typedef int suspend_state_t;

#define PM_SUSPEND_PREPARE	0x0003
#define PM_POST_SUSPEND		0x0004

#define NOTIFY_DONE		0x0000
#define NOTIFY_OK		0x0001
#define NOTIFY_STOP_MASK	0x8000
#define NOTIFY_BAD		(NOTIFY_STOP_MASK | 0x0002)

static inline int notifier_from_errno(int err)
{
	if (err)
		return NOTIFY_STOP_MASK | (NOTIFY_OK - err);
	return NOTIFY_OK;
}

static inline int notifier_to_errno(int ret)
{
	ret &= ~NOTIFY_STOP_MASK;
	return ret > NOTIFY_OK ? NOTIFY_OK - ret : 0;
}

#define PM_SUSPEND_FLAG_FW_SUSPEND	BIT(0)
#define PM_SUSPEND_FLAG_FW_RESUME	BIT(1)
#define PM_SUSPEND_FLAG_NO_PLATFORM	BIT(2)
#define PM_SUSPEND_FLAG_DARK_WAKE	BIT(3)
#define PM_SUSPEND_FLAG_FALLBACK_S2IDLE	BIT(4)

static unsigned int pm_suspend_global_flags;
static unsigned int pm_dark_wake_irq;
static bool pm_dark_reentry;
static suspend_state_t mem_sleep_current = PM_SUSPEND_MEM;

static const char * const __attribute__((unused)) mem_sleep_labels[] = {
	[PM_SUSPEND_TO_IDLE] = "s2idle",
	[PM_SUSPEND_STANDBY] = "shallow",
	[PM_SUSPEND_MEM] = "deep",
};

static inline void pm_suspend_clear_flags(void)
{
	pm_suspend_global_flags = 0;
	pm_dark_wake_irq = 0;
}

static inline void pm_set_suspend_no_platform(void)
{
	pm_suspend_global_flags |= PM_SUSPEND_FLAG_NO_PLATFORM;
}

static inline bool pm_suspend_no_platform(void)
{
	return !!(pm_suspend_global_flags & PM_SUSPEND_FLAG_NO_PLATFORM);
}

static inline void pm_set_suspend_fallback_s2idle(void)
{
	pm_suspend_global_flags |= PM_SUSPEND_FLAG_FALLBACK_S2IDLE;
}

static inline bool pm_suspend_fallback_s2idle(void)
{
	return !!(pm_suspend_global_flags & PM_SUSPEND_FLAG_FALLBACK_S2IDLE);
}

static inline bool pm_dark_wake(void)
{
	return !!(pm_suspend_global_flags & PM_SUSPEND_FLAG_DARK_WAKE);
}

static bool pm_suspend_default_s2idle(void)
{
	return mem_sleep_current == PM_SUSPEND_TO_IDLE;
}

static void pr_info(const char *fmt, ...) { (void)fmt; }
static void pr_warn(const char *fmt, ...) { (void)fmt; }
static void pm_pr_dbg(const char *fmt, ...) { (void)fmt; }
static void dev_info(const void *d, const char *fmt, ...) { (void)d; (void)fmt; }
static void dev_warn(const void *d, const char *fmt, ...) { (void)d; (void)fmt; }
static const char *TPS(const char *x) { return x; }
static void trace_suspend_resume(const char *a, int b, bool c)
{
	(void)a;
	(void)b;
	(void)c;
}
#define TEST_FREEZER 1

struct device_driver {
	const char *name;
};

struct device {
	struct device_driver *driver;
	void *drvdata;
};

static void *dev_get_drvdata(const struct device *dev)
{
	return dev->drvdata;
}

static void put_device(struct device *dev)
{
	(void)dev;
}

struct platform_device {
	struct device dev;
};

struct pci_dev {
	struct device dev;
	unsigned int disks;
	unsigned int open_disks;
};

struct pci_bus {
	struct pci_dev *devs[4];
	unsigned int ndevs;
};

struct apple_pcie_hw {
	bool tunneled;
};

struct apple_pcie {
	const struct apple_pcie_hw *hw;
	bool bus_stopped;
};

struct pci_host_bridge {
	struct pci_bus *bus;
	struct apple_pcie pcie;
};

static struct apple_pcie *pci_host_bridge_priv(struct pci_host_bridge *bridge)
{
	return &bridge->pcie;
}

struct apple_pcie_tunnel_use {
	struct pci_host_bridge *bridge;
	unsigned int disks, open;
};

static int apple_pcie_tunnel_function_disks(struct pci_dev *pdev, void *data)
{
	struct apple_pcie_tunnel_use *use = data;

	use->disks += pdev->disks;
	use->open += pdev->open_disks;
	return 0;
}

static void pci_walk_bus(struct pci_bus *bus,
			 int (*cb)(struct pci_dev *, void *), void *userdata)
{
	for (unsigned int i = 0; i < bus->ndevs; i++)
		if (cb(bus->devs[i], userdata))
			break;
}

static void pci_lock_rescan_remove(void) {}
static void pci_unlock_rescan_remove(void) {}
static void msleep(unsigned int ms) { (void)ms; }

struct mutex {
	int locked;
};

static void mutex_lock(struct mutex *m) { m->locked++; }
static void mutex_unlock(struct mutex *m) { m->locked--; }
static bool mutex_trylock(struct mutex *m) { m->locked++; return true; }

static void __guard_mutex_cleanup(struct mutex **m)
{
	if (*m)
		mutex_unlock(*m);
}

#define __GUARD_CAT2(a, b) a##b
#define __GUARD_CAT(a, b) __GUARD_CAT2(a, b)
#define guard(type) \
	struct mutex *__GUARD_CAT(__guard_, __COUNTER__) \
		__attribute__((cleanup(__guard_mutex_cleanup))) = \
		__guard_mutex_lock
static struct mutex *__guard_mutex_lock(struct mutex *m)
{
	mutex_lock(m);
	return m;
}

struct notifier_block {
	int (*notifier_call)(struct notifier_block *nb,
			     unsigned long event, void *data);
	int priority;
};

struct apple_cio_hw {
	bool sleep_removes_domains;
};

struct apple_cio {
	struct device *dev;
	const struct apple_cio_hw *hw;
	struct mutex lock;
	struct mutex pcie_tunnel_lock;
	bool removing;
	bool resume_recovery_failed;
	unsigned int current_cable_info;
	bool pcie_tunnel_requested;
	bool pcie_tunnel_populated;
	struct platform_device *pcie_pdev;
	struct notifier_block pm_notifier;
	struct notifier_block pm_notifier_check;
	unsigned int teardown_calls;
};

static struct platform_device *apple_cio_find_pcie_tunnel(struct apple_cio *acio)
{
	return acio->pcie_tunnel_populated ? acio->pcie_pdev : NULL;
}

/* ACTUAL_PCIE_FUNCTIONS */

/* ACTUAL_ACIO_FUNCTIONS */

/* Simulated PM notifier chain sorted descending by priority. */
static struct notifier_block *pm_chain[16];
static unsigned int pm_chain_len;

static void pm_chain_reset(void)
{
	pm_chain_len = 0;
}

static void pm_chain_register(struct notifier_block *nb)
{
	unsigned int i = pm_chain_len++;

	assert(pm_chain_len <= 16);
	while (i > 0 && pm_chain[i - 1]->priority < nb->priority) {
		pm_chain[i] = pm_chain[i - 1];
		i--;
	}
	pm_chain[i] = nb;
}

static int pm_notifier_call_chain_robust(unsigned long val_up,
					 unsigned long val_down)
{
	unsigned int i;

	for (i = 0; i < pm_chain_len; i++) {
		int ret = pm_chain[i]->notifier_call(pm_chain[i], val_up, NULL);

		if (ret & NOTIFY_STOP_MASK) {
			while (i-- > 0)
				pm_chain[i]->notifier_call(pm_chain[i], val_down, NULL);
			return notifier_to_errno(ret);
		}
	}
	return 0;
}

static struct mutex system_transition_mutex;
static bool sync_on_suspend_enabled;
static bool events_check_enabled;
static unsigned int s2idle_begin_calls;
static suspend_state_t entered_state;
static bool entered_no_platform;
static unsigned int entered_count;

static bool valid_state(suspend_state_t state)
{
	return state == PM_SUSPEND_MEM;
}

static void s2idle_begin(void)
{
	s2idle_begin_calls++;
}

static int pm_sleep_fs_sync(void)
{
	return 0;
}

static int suspend_prepare(suspend_state_t state)
{
	(void)state;
	return pm_notifier_call_chain_robust(PM_SUSPEND_PREPARE, PM_POST_SUSPEND);
}

static bool suspend_test(int level)
{
	(void)level;
	return false;
}

static int suspend_devices_and_enter(suspend_state_t state)
{
	entered_state = state;
	entered_no_platform = pm_suspend_no_platform();
	entered_count++;
	return 0;
}

static void suspend_finish(void)
{
	for (unsigned int i = 0; i < pm_chain_len; i++)
		pm_chain[i]->notifier_call(pm_chain[i], PM_POST_SUSPEND, NULL);
}

/* ACTUAL_ENTER_STATE */

static int fake_cio_teardown_notify(struct notifier_block *nb,
				    unsigned long event, void *unused)
{
	struct apple_cio *acio = container_of(nb, struct apple_cio, pm_notifier);

	(void)unused;
	if (event != PM_SUSPEND_PREPARE || !apple_cio_sleep_removes_domains(acio))
		return NOTIFY_DONE;
	acio->teardown_calls++;
	return NOTIFY_DONE;
}

static int unrelated_err;
static int fake_unrelated_notify(struct notifier_block *nb,
				 unsigned long event, void *unused)
{
	(void)nb;
	(void)unused;
	/* Deep-only refusal that did not ask for s2idle fallback (e.g. hardware error). */
	if (event == PM_SUSPEND_PREPARE && !pm_suspend_no_platform() && unrelated_err)
		return notifier_from_errno(unrelated_err);
	return NOTIFY_DONE;
}

static void reset_run(struct apple_cio *p0, struct apple_cio *p1)
{
	p0->teardown_calls = 0;
	p1->teardown_calls = 0;
	s2idle_begin_calls = 0;
	entered_state = PM_SUSPEND_ON;
	entered_no_platform = false;
	entered_count = 0;
	unrelated_err = 0;
	mem_sleep_current = PM_SUSPEND_MEM;
}

int main(void)
{
	static const struct apple_cio_hw t8112_hw = { .sleep_removes_domains = true };
	static const struct apple_pcie_hw tunneled_hw = { .tunneled = true };
	struct device_driver drv_nvme = { .name = "nvme" };
	struct device_driver drv_nouveau = { .name = "nouveau" };
	struct device_driver drv_hda = { .name = "snd_hda_intel" };
	struct device dev0 = {}, dev1 = {};

	struct pci_dev nvme_dev = { .dev = { .driver = &drv_nvme }, .disks = 1, .open_disks = 0 };
	struct pci_dev egpu_dev = { .dev = { .driver = &drv_nouveau } };
	struct pci_dev hda_dev = { .dev = { .driver = &drv_hda } };

	struct pci_bus bus0 = { .devs = { &nvme_dev }, .ndevs = 1 };
	struct pci_bus bus1 = { .devs = { &egpu_dev }, .ndevs = 1 };
	struct pci_host_bridge br0 = { .bus = &bus0, .pcie = { .hw = &tunneled_hw } };
	struct pci_host_bridge br1 = { .bus = &bus1, .pcie = { .hw = &tunneled_hw } };
	struct platform_device pcie0 = { .dev = { .drvdata = &br0 } };
	struct platform_device pcie1 = { .dev = { .drvdata = &br1 } };

	struct apple_cio port0 = {
		.dev = &dev0, .hw = &t8112_hw,
		.current_cable_info = 1,
		.pcie_tunnel_requested = true, .pcie_tunnel_populated = true,
		.pcie_pdev = &pcie0,
	};
	struct apple_cio port1 = {
		.dev = &dev1, .hw = &t8112_hw,
		.current_cable_info = 1,
		.pcie_tunnel_requested = true, .pcie_tunnel_populated = true,
		.pcie_pdev = &pcie1,
	};
	struct notifier_block unrelated_nb = {
		.notifier_call = fake_unrelated_notify,
		.priority = 10,
	};

	port0.pm_notifier.notifier_call = fake_cio_teardown_notify;
	port0.pm_notifier.priority = 40;
	port0.pm_notifier_check.notifier_call = apple_cio_pm_check_notify;
	port0.pm_notifier_check.priority = CHECK_PRIORITY;

	port1.pm_notifier.notifier_call = fake_cio_teardown_notify;
	port1.pm_notifier.priority = 40;
	port1.pm_notifier_check.notifier_call = apple_cio_pm_check_notify;
	port1.pm_notifier_check.priority = CHECK_PRIORITY;

	pm_chain_reset();
	pm_chain_register(&port0.pm_notifier);
	pm_chain_register(&port1.pm_notifier);
	pm_chain_register(&port0.pm_notifier_check);
	pm_chain_register(&port1.pm_notifier_check);
	pm_chain_register(&unrelated_nb);

	/* 1. Multi-port: Port 0 idle NVMe + Port 1 eGPU (nouveau) -> s2idle, 0 teardowns. */
	reset_run(&port0, &port1);
	assert(enter_state(PM_SUSPEND_MEM) == 0);
	assert(entered_count == 1);
	assert(entered_state == PM_SUSPEND_TO_IDLE);
	assert(entered_no_platform);
	assert(s2idle_begin_calls == 1);
	assert(port0.teardown_calls == 0);
	assert(port1.teardown_calls == 0);
	assert(mem_sleep_current == PM_SUSPEND_MEM);

	/* 2. GPU HDMI-audio function (snd_hda_intel) alone also falls back to s2idle. */
	bus1.devs[0] = &hda_dev;
	reset_run(&port0, &port1);
	assert(enter_state(PM_SUSPEND_MEM) == 0);
	assert(entered_state == PM_SUSPEND_TO_IDLE);
	assert(entered_no_platform);
	assert(port0.teardown_calls == 0 && port1.teardown_calls == 0);

	/* 3. Mounted/open TB NVMe disk (-EBUSY) falls back to s2idle without tearing down ports. */
	port1.current_cable_info = 0;
	nvme_dev.open_disks = 1;
	reset_run(&port0, &port1);
	assert(enter_state(PM_SUSPEND_MEM) == 0);
	assert(entered_state == PM_SUSPEND_TO_IDLE);
	assert(entered_no_platform);
	assert(port0.teardown_calls == 0 && port1.teardown_calls == 0);

	/* 4. Once eGPU is unplugged and disk closed, deep sleep proceeds normally. */
	nvme_dev.open_disks = 0;
	reset_run(&port0, &port1);
	assert(enter_state(PM_SUSPEND_MEM) == 0);
	assert(entered_count == 1);
	assert(entered_state == PM_SUSPEND_MEM);
	assert(!entered_no_platform);
	assert(s2idle_begin_calls == 0);
	assert(port0.teardown_calls == 1);

	/* 5. Explicit freeze goes straight to s2idle with zero teardowns. */
	reset_run(&port0, &port1);
	assert(enter_state(PM_SUSPEND_TO_IDLE) == 0);
	assert(entered_state == PM_SUSPEND_TO_IDLE);
	assert(entered_no_platform);
	assert(s2idle_begin_calls == 1);
	assert(port0.teardown_calls == 0);

	/* 6. Unrelated PM notifier error does NOT silently fall back to s2idle. */
	reset_run(&port0, &port1);
	unrelated_err = -EBUSY;
	assert(enter_state(PM_SUSPEND_MEM) == -EBUSY);
	assert(entered_count == 0);

	puts("PASS: deep-refused s2idle fallback (eGPU, open TB disk, multi-port, errors)");
	return 0;
}
