// SPDX-License-Identifier: GPL-2.0-only
/* A T8132 deep sleep without a host that sets the PCIe ports up again: refused. */
#include <assert.h>
#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t ktime_t;
typedef int suspend_state_t;
#define PM_SUSPEND_TO_IDLE 1
#define PM_SUSPEND_MEM 3
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define __iomem
#define GFP_KERNEL 0
#define PORTS 2

struct device {
	int unused;
};

struct platform_device {
	struct device dev;
};

struct apple_sleep;
struct apple_sleep_ops {
	int (*begin)(struct apple_sleep *s);
	void (*finish)(struct apple_sleep *s);
	void (*pmu_wake)(struct apple_sleep *s);
};

struct apple_sleep_soc {
	const struct apple_sleep_ops *ops;
	bool apcie_ports_host, require_enclave, wdt_wd1, no_wd2;
};

struct apple_sleep {
	const struct apple_sleep_soc *soc;
	struct device *dev;
	bool untested, dry_run, apcie_ports_unowned, sep_gated;
	bool apcie_port_stopped, usb_down_ran, smc_woke_alone, smc_lid_wake_alone;
	bool wd1_saved, mbox_lost;
	u32 wd1_saved_ctl, wd1_saved_bite;
	char *wdt;
};

struct hw_info {
	bool t8132_sleep;
};

struct apple_pcie_port {
	int unused;
};

struct apple_pcie {
	const struct hw_info *hw;
	bool managed_sids, t8132_sleep;
	int ports;
};

static suspend_state_t mem_sleep_current;
static struct apple_sleep *apple_sleep;
static bool apcie_ports_host_owned, enclave_bound;
static bool sleep_debug_link_cut, sleep_deep_requested, sleep_untested_commit;
static int sleep_lid_closed, sleep_radio_woke;
static bool sleep_smc_woke_alone;
static int sleep_cpus_awake;
static const int *cpu_online_mask;
static int apple_sleep_wdt_lock;
static bool apple_sleep_wd2_owned, via_firmware, ans_open;
static ktime_t apple_sleep_wd2_deadline;
static int armed, disarmed, pins_saved, ops_begun, ops_ended, errors;
static struct apple_sleep the_sleep;

#define WDT_WD1_CTL 0
#define WDT_WD1_COUNT 4
#define WDT_WD1_BITE 8
#define WDT_SUSPEND_SECS 120
#define MSEC_PER_SEC 1000L
#define ktime_get() ((ktime_t)1000000000)
#define ktime_add_ms(t, ms) ((t) + (ktime_t)(ms) * 1000000)

#define spin_lock_irqsave(l, f) ((void)(l), (f) = 0)
#define spin_unlock_irqrestore(l, f) ((void)(l), (void)(f))
#define cpumask_copy(d, s) ((void)(d), (void)(s))
#define dev_info(d, ...) ((void)(d), printf(__VA_ARGS__))
#define dev_warn(d, ...) ((void)(d), printf(__VA_ARGS__))
#define dev_err(d, ...) ((void)(d), errors++, printf(__VA_ARGS__))
#define ERR_PTR(e) ((void *)(long)(e))

static u32 readl(const void *p)
{
	(void)p;
	return 0;
}

static void writel(u32 v, void *p)
{
	(void)v;
	(void)p;
}

static int apple_sleep_profile_check(struct apple_sleep *s)
{
	return s ? 0 : -ENODEV;
}

static void apple_sleep_set_wd2(struct apple_sleep *s, int secs)
{
	(void)s;
	assert(secs == WDT_SUSPEND_SECS);
	armed++;
}

static void apple_sleep_wdt_end(char *wdt)
{
	(void)wdt;
	apple_sleep_wd2_owned = false;
	apple_sleep_wd2_deadline = 0;
	disarmed++;
}

static void apple_sleep_pcie_pwren_clear(struct apple_sleep *s)
{
	(void)s;
}

static void apple_sleep_pcie_port_quiesce_clear(struct apple_sleep *s)
{
	(void)s;
}

static void apple_sleep_pcie_port_quiesce_report(struct apple_sleep *s)
{
	(void)s;
}

static void sleep_pins_save(struct apple_sleep *s)
{
	(void)s;
	pins_saved++;
}

static void pm_set_suspend_via_firmware(void)
{
	via_firmware = true;
}

static bool pm_suspend_via_firmware(void)
{
	return via_firmware;
}

static void sleep_ans_late_open(void)
{
	ans_open = true;
}

static void sleep_ans_late_release(bool end)
{
	assert(end);
	ans_open = false;
}

static void sleep_v27_scope_end(void)
{
}

/* The host's probe: one port's preparation or DART that fails, and the actions it leaves. */
static int fail_prepare, fail_dart, fail_group, fail_action;
static int prepared, darts;
static void (*action)(void *data);
static void *action_data;
static struct apple_pcie_port ports[PORTS];

#define devres_open_group(d, id, gfp) ((void)(d), (void)(gfp), fail_group ? NULL : (void *)ports)
#define devres_remove_group(d, g) ((void)(d), (void)(g))
#define list_empty(p) (!*(p))
#define list_for_each_entry(p, head, member) \
	for (p = ports; p < ports + *(head); p++)

static void devres_release_group(struct device *d, void *group)
{
	(void)d;
	assert(group && !action);
	darts = 0;
}

static int devm_add_action_or_reset(struct device *d, void (*fn)(void *), void *data)
{
	(void)d;
	if (fail_action) {
		fn(data);
		return -ENOMEM;
	}
	action = fn;
	action_data = data;
	return 0;
}

static int apple_pcie_t8132_port_prepare(struct platform_device *pdev, struct apple_pcie_port *port)
{
	(void)pdev;
	(void)port;
	return ++prepared == fail_prepare ? -ENOENT : 0;
}

static int apple_pcie_t8132_get_dart(struct apple_pcie_port *port)
{
	(void)port;
	return ++darts == fail_dart ? -ENODEV : 0;
}

void apple_sleep_apcie_ports_owned(bool owned);

/* ACTUAL_FUNCTIONS */

static int t_begin(struct apple_sleep *s)
{
	(void)s;
	ops_begun++;
	return 0;
}

static void t_finish(struct apple_sleep *s)
{
	(void)s;
	ops_ended++;
}

static const struct apple_sleep_ops ops = { t_begin, t_finish, NULL };
/* With every T8132 board's tree, and a SoC whose wake leaves no ports to a host */
static const struct apple_sleep_soc t8132 = { .ops = &ops, .apcie_ports_host = true };
static const struct apple_sleep_soc t6040 = { .ops = &ops, .require_enclave = true };
static const struct apple_sleep_soc other = { .ops = &ops };
static const struct hw_info t8132_hw = { .t8132_sleep = true };
static const struct hw_info other_hw;
static struct device dev;
static struct platform_device pdev;
static struct apple_pcie host;

static void boot(void)
{
	mem_sleep_current = PM_SUSPEND_MEM;
	apple_sleep = NULL;
	apcie_ports_host_owned = false;
	enclave_bound = false;
	fail_prepare = fail_dart = fail_group = fail_action = prepared = darts = 0;
	action = NULL;
	via_firmware = ans_open = apple_sleep_wd2_owned = false;
	apple_sleep_wd2_deadline = 0;
	armed = disarmed = pins_saved = ops_begun = ops_ended = errors = 0;
	memset(&host, 0, sizeof(host));
	host.hw = &t8132_hw;
	host.ports = PORTS;
}

static void sleep_probe(const struct apple_sleep_soc *soc, bool managed)
{
	memset(&the_sleep, 0, sizeof(the_sleep));
	the_sleep.soc = soc;
	the_sleep.dev = &dev;
	the_sleep.apcie_ports_unowned = !managed;
	apple_sleep = &the_sleep;
}

static void pcie_probe(void)
{
	apple_pcie_t8132_sleep_probe(&pdev, &host);
}

/* A driver that goes takes its devres with it. */
static void pcie_remove(void)
{
	assert(action == apple_pcie_t8132_disown);
	action(action_data);
	action = NULL;
}

/* What suspend_devices_and_enter() does around a sleep that .begin refuses, or doesn't. */
static int enter(suspend_state_t state)
{
	int ret;

	via_firmware = false;
	ret = apple_sleep_begin(state);
	apple_sleep_end();
	return ret;
}

static void refused(void)
{
	int begun = ops_begun, ended = ops_ended, arms = armed, pins = pins_saved, said = errors;

	assert(enter(PM_SUSPEND_MEM) == -EBUSY);
	/* Nothing to undo: no watchdog, no saved pin, no SoC step, no firmware sleep. */
	assert(ops_begun == begun && ops_ended == ended && armed == arms && pins_saved == pins);
	assert(!via_firmware && !ans_open && !apple_sleep_wd2_owned && !apple_sleep_wd2_deadline);
	assert(errors == said + 1);
	/* It isn't a one-off, and leaves s2idle as it was. */
	assert(enter(PM_SUSPEND_MEM) == -EBUSY);
	said = errors;
	assert(!enter(PM_SUSPEND_TO_IDLE));
	assert(errors == said && armed == arms && !via_firmware);
}

static void admitted(void)
{
	int begun = ops_begun, arms = armed, pins = pins_saved, said = errors;

	assert(!enter(PM_SUSPEND_MEM));
	assert(ops_begun == begun + 1 && armed == arms + 1 && pins_saved == pins + 1);
	assert(via_firmware && errors == said && disarmed == armed);
	assert(!enter(PM_SUSPEND_TO_IDLE));
}

static void test_registered(void)
{
	/* The host first */
	boot();
	pcie_probe();
	assert(host.t8132_sleep && apcie_ports_host_owned);
	sleep_probe(&t8132, false);
	admitted();

	/* The host later, as the J773g boots */
	boot();
	sleep_probe(&t8132, false);
	refused();
	pcie_probe();
	admitted();

	/* And gone, and back */
	pcie_remove();
	assert(!host.t8132_sleep);
	refused();
	pcie_probe();
	admitted();

	/* The choice in /sys/power/mem_sleep stays the user's, whatever the host does. */
	for (int state = PM_SUSPEND_TO_IDLE; state <= PM_SUSPEND_MEM; state += 2) {
		boot();
		sleep_probe(&t8132, false);
		mem_sleep_current = state;
		pcie_probe();
		assert(mem_sleep_current == state);
		pcie_remove();
		assert(mem_sleep_current == state);
	}
}

static void one_unregistered(bool host_first)
{
	if (host_first)
		pcie_probe();
	sleep_probe(&t8132, false);
	if (!host_first)
		pcie_probe();
	assert(!host.t8132_sleep && !apcie_ports_host_owned && !darts);
	refused();
	assert(mem_sleep_current == PM_SUSPEND_MEM);
}

static void test_unregistered(void)
{
	for (int host_first = 0; host_first < 2; host_first++) {
		for (int port = 1; port <= PORTS; port++) {
			boot();
			fail_prepare = port;
			one_unregistered(host_first);
			boot();
			fail_dart = port;
			one_unregistered(host_first);
		}
		boot();
		fail_group = 1;
		one_unregistered(host_first);
		boot();
		fail_action = 1;
		one_unregistered(host_first);
		boot();
		host.ports = 0;
		one_unregistered(host_first);
		/* Another host's data, as a tree with a compatible of its own gets */
		boot();
		host.hw = &other_hw;
		one_unregistered(host_first);
	}
	/* No driver for the host at all */
	boot();
	sleep_probe(&t8132, false);
	refused();
}

static void test_untouched(void)
{
	/* The managed radio contract (J713, J715, J604): its host refuses by itself. */
	boot();
	host.managed_sids = true;
	sleep_probe(&t8132, true);
	admitted();
	pcie_probe();
	assert(!host.t8132_sleep);
	admitted();

	/* A SoC whose wake has another way back for the ports */
	boot();
	sleep_probe(&other, false);
	admitted();

	/* No sleep driver */
	boot();
	pcie_probe();
	assert(host.t8132_sleep);

	/* A SoC that requires apple_sep refuses deep in .begin while unregistered, not s2idle. */
	boot();
	sleep_probe(&t6040, false);
	assert(enter(PM_SUSPEND_MEM) == -ENODEV);
	assert(!enter(PM_SUSPEND_TO_IDLE));
	enclave_bound = true;
	admitted();
}

int main(void)
{
	test_registered();
	test_unregistered();
	test_untouched();
	puts("T8132 deep-sleep refusal: PASS");
	return 0;
}
