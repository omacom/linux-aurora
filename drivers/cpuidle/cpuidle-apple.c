// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Copyright The Asahi Linux Contributors
 *
 * CPU idle support for Apple SoCs
 */

#include <linux/init.h>
#include <linux/cpuidle.h>
#include <linux/cpu_pm.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/smp.h>
#include <linux/soc/apple/cpuidle.h>
#include <asm/cpuidle.h>

enum idle_state {
	STATE_WFI,
	STATE_PWRDOWN,
	STATE_COUNT
};

asm(
	".pushsection .cpuidle.text, \"ax\"\n"
	".type apple_cpu_deep_wfi, @function\n"
	"apple_cpu_deep_wfi:\n"
		"str x30, [sp, #-16]!\n"
		"stp x28, x29, [sp, #-16]!\n"
		"stp x26, x27, [sp, #-16]!\n"
		"stp x24, x25, [sp, #-16]!\n"
		"stp x22, x23, [sp, #-16]!\n"
		"stp x20, x21, [sp, #-16]!\n"
		"stp x18, x19, [sp, #-16]!\n"

		"mrs x0, s3_5_c15_c5_0\n"
		"orr x0, x0, #(3L << 24)\n"
		"msr s3_5_c15_c5_0, x0\n"

	"1:\n"
		"dsb sy\n"
		"wfi\n"

		"mrs x0, ISR_EL1\n"
		"cbz x0, 1b\n"

		"mrs x0, s3_5_c15_c5_0\n"
		"bic x0, x0, #(1L << 24)\n"
		"msr s3_5_c15_c5_0, x0\n"

		"ldp x18, x19, [sp], #16\n"
		"ldp x20, x21, [sp], #16\n"
		"ldp x22, x23, [sp], #16\n"
		"ldp x24, x25, [sp], #16\n"
		"ldp x26, x27, [sp], #16\n"
		"ldp x28, x29, [sp], #16\n"
		"ldr x30, [sp], #16\n"

		"ret\n"
	".popsection\n"
);

void apple_cpu_deep_wfi(void);

static __cpuidle int apple_enter_wfi(struct cpuidle_device *dev, struct cpuidle_driver *drv, int index)
{
	cpu_do_idle();
	return index;
}

/* WFI in a state with CPUIDLE_FLAG_RCU_IDLE. */
static __cpuidle int apple_enter_wfi_rcu(struct cpuidle_device *dev,
					 struct cpuidle_driver *drv, int index)
{
	ct_cpuidle_enter();
	cpu_do_idle();
	ct_cpuidle_exit();
	return index;
}

/*
 * Cluster parking hooks, see <linux/soc/apple/cpuidle.h>. They belong to the
 * cpufreq driver, which may be a module. A CPU runs @enter, its WFI and @exit
 * with interrupts off from start to end, so a CPU that takes an interrupt is
 * outside the hooks, and reads anything stored before it was sent the next
 * time it idles: apple_cpuidle_park_sync() waits for that.
 */
static const struct apple_cpuidle_park_ops *apple_park_ops;
static DEFINE_MUTEX(apple_park_lock);

/* WFI, calling the parking hooks around it. */
static __cpuidle int apple_enter_wfi_park(struct cpuidle_device *dev,
					  struct cpuidle_driver *drv, int index)
{
	const struct apple_cpuidle_park_ops *ops;
	void *cookie = NULL;

	instrumentation_begin();
	/* Pairs with the release in apple_cpuidle_set_park_ops(). */
	ops = smp_load_acquire(&apple_park_ops);
	if (ops)
		cookie = ops->enter(dev->cpu, READ_ONCE(dev->next_hrtimer),
				    cpuidle_governor_latency_req(dev->cpu));
	instrumentation_end();

	apple_enter_wfi_rcu(dev, drv, index);

	if (cookie) {
		instrumentation_begin();
		ops->exit(cookie);
		instrumentation_end();
	}

	return index;
}

/**
 * apple_cpuidle_set_park_ops - set the cluster parking hooks
 * @ops: the hooks, see <linux/soc/apple/cpuidle.h>
 *
 * Return: 0, or -EBUSY if hooks are set already.
 */
int apple_cpuidle_set_park_ops(const struct apple_cpuidle_park_ops *ops)
{
	guard(mutex)(&apple_park_lock);
	if (apple_park_ops)
		return -EBUSY;
	/* Pairs with the acquire in apple_enter_wfi_park(). */
	smp_store_release(&apple_park_ops, ops);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_cpuidle_set_park_ops);

static void apple_cpuidle_park_nop(void *info)
{
}

/**
 * apple_cpuidle_park_sync - wait for some CPUs to leave the parking hooks
 * @cpus: the CPUs to wait for
 *
 * Interrupts each online CPU of @cpus and returns once it has taken the
 * interrupt. A CPU between the hooks takes it only once it has called @exit,
 * and the next time it idles, its @enter reads what the caller stored before
 * the call. A CPU in WFI wakes for it, so the wait is bounded. Offline CPUs
 * are outside the hooks; the caller keeps them from coming online, or stores
 * before they do.
 */
void apple_cpuidle_park_sync(const struct cpumask *cpus)
{
	on_each_cpu_mask(cpus, apple_cpuidle_park_nop, NULL, true);
}
EXPORT_SYMBOL_GPL(apple_cpuidle_park_sync);

/**
 * apple_cpuidle_clear_park_ops - clear the cluster parking hooks
 * @ops: the hooks given to apple_cpuidle_set_park_ops()
 *
 * Returns once no CPU is between the two hooks of @ops, and none calls them
 * again.
 */
void apple_cpuidle_clear_park_ops(const struct apple_cpuidle_park_ops *ops)
{
	scoped_guard(mutex, &apple_park_lock) {
		if (apple_park_ops != ops)
			return;
		WRITE_ONCE(apple_park_ops, NULL);
	}
	apple_cpuidle_park_sync(cpu_possible_mask);
}
EXPORT_SYMBOL_GPL(apple_cpuidle_clear_park_ops);

static __cpuidle int apple_enter_idle(struct cpuidle_device *dev, struct cpuidle_driver *drv, int index)
{
	/*
	 * Deep WFI will clobber FP state, among other things.
	 * The CPU PM notifier will take care of saving that and anything else
	 * that needs to be notified of the CPU powering down.
	 */
	if (cpu_pm_enter())
		return -1;

	ct_cpuidle_enter();

	switch(index) {
	case STATE_PWRDOWN:
		apple_cpu_deep_wfi();
		break;
	default:
		WARN_ON(1);
		break;
	}

	ct_cpuidle_exit();

	cpu_pm_exit();

	return index;
}

static struct cpuidle_driver apple_idle_driver = {
	.name = "apple_idle",
	.owner = THIS_MODULE,
	.states = {
		[STATE_WFI] = {
			.enter			= apple_enter_wfi,
			.enter_s2idle		= apple_enter_wfi,
			.exit_latency		= 1,
			.target_residency	= 1,
			.power_usage            = UINT_MAX,
			.name			= "WFI",
			.desc			= "CPU clock-gated",
			.flags			= 0,
		},
		/*
		 * The cluster only grants its top P-states while few of its
		 * cores are out of this state: a core idling in WFI counts as
		 * active. With a 10 ms residency the governor almost never
		 * picked CPU PD on busy systems, so a single busy M2 P core saw
		 * 2-3 "active" WFI siblings and was held at 2208-2724 MHz
		 * instead of 3204 MHz. 100 us is where the grant and the idle
		 * cluster power stop improving on T8112; shorter only adds
		 * wake latency.
		 *
		 * The exit latency is the measured cost of waking from this
		 * state over WFI: on T8112 the cyclictest p99 delta was 13-17 us
		 * on a P core and 18-26 us on an E core. PM QoS and the
		 * governor's latency limit compare against it.
		 */
		[STATE_PWRDOWN] = {
			.enter			= apple_enter_idle,
			.enter_s2idle		= apple_enter_idle,
			.exit_latency		= 30,
			.target_residency	= 100,
			.power_usage            = 0,
			.name			= "CPU PD",
			.desc			= "CPU/cluster powered down",
			.flags			= CPUIDLE_FLAG_RCU_IDLE,
		},
	},
	.safe_state_index = STATE_WFI,
	.state_count = STATE_COUNT,
};

/* SoCs whose CYC_OVRD the OS can write: M1 to M3. */
static const char *const apple_cyc_ovrd_machines[] = {
	"apple,t8103", "apple,t6000", "apple,t6001", "apple,t6002",
	"apple,t8112", "apple,t6020", "apple,t6021", "apple,t6022",
	"apple,t8122", "apple,t6030", "apple,t6031", "apple,t6032",
	"apple,t6034",
	NULL
};

static int apple_cpuidle_probe(struct platform_device *pdev)
{
	/*
	 * CPU PD writes CYC_OVRD, which only M1 to M3 let the OS write. From
	 * M4 on it is locked and the write is undefined, and WFI already
	 * power-gates an idle core, so both entries use WFI. Keep index 1:
	 * the generic s2idle selector skips fallback index 0, otherwise
	 * tick_freeze() and timekeeping suspension are never reached.
	 *
	 * Index 1 calls the cluster parking hooks, which need RCU watching:
	 * it leaves RCU itself. Its numbers stay those of WFI, so the governors
	 * and the s2idle selector pick what they did, and its s2idle entry is
	 * plain WFI.
	 */
	if (!of_machine_compatible_match(apple_cyc_ovrd_machines)) {
		struct cpuidle_state *state = &apple_idle_driver.states[STATE_PWRDOWN];

		*state = apple_idle_driver.states[STATE_WFI];
		state->enter = apple_enter_wfi_park;
		state->enter_s2idle = apple_enter_wfi_rcu;
		state->flags = CPUIDLE_FLAG_RCU_IDLE;
	}

	return cpuidle_register(&apple_idle_driver, NULL);
}

static const struct of_device_id apple_cpuidle_of_match[] = {
	{ .compatible = "apple,t6041-cpuidle" },
	{ .compatible = "apple,t8132-cpuidle" },
	{ .compatible = "apple,t8140-cpuidle" },
	{ }
};

static struct platform_driver apple_cpuidle_driver = {
	.driver = {
		.name = "cpuidle-apple",
		.of_match_table = apple_cpuidle_of_match,
	},
	.probe = apple_cpuidle_probe,
};

static int __init apple_cpuidle_init(void)
{
	struct platform_device *pdev;
	struct device_node *np;
	int ret;

	ret = platform_driver_register(&apple_cpuidle_driver);
	if (ret)
		return ret;

	/* DT-described systems are populated by the OF platform code. */
	np = of_find_matching_node(NULL, apple_cpuidle_of_match);
	if (np) {
		of_node_put(np);
		return 0;
	}

	if (!of_machine_is_compatible("apple,arm-platform"))
		return 0;

	/*
	 * The M1 to M3 machines (CPU PD) plus the M4-and-later ones that load
	 * the driver for its WFI state. The device-tree parts above are matched
	 * by their cpuidle node instead.
	 */
	if (!of_machine_compatible_match(apple_cyc_ovrd_machines) &&
	    !of_machine_is_compatible("apple,t6050") &&
	    !of_machine_is_compatible("apple,t8140") &&
	    !of_machine_is_compatible("apple,t8142") &&
	    !of_machine_is_compatible("apple,t8152"))
		return 0;

	/*
	 * T8142 and T8152 under aura's PSCI monitor idle through cpuidle-psci.
	 * Raw aura has no /psci node and would otherwise have no cpuidle
	 * driver, leaving idle cluster parking inactive and preventing s2idle
	 * from freezing the tick.
	 */
	if (of_machine_is_compatible("apple,t8142") ||
	    of_machine_is_compatible("apple,t8152")) {
		np = of_find_node_by_path("/psci");
		if (np) {
			of_node_put(np);
			return 0;
		}
	}

	pdev = platform_device_register_simple("cpuidle-apple", -1, NULL, 0);
	if (IS_ERR(pdev)) {
		platform_driver_unregister(&apple_cpuidle_driver);
		return PTR_ERR(pdev);
	}

	return 0;
}
device_initcall(apple_cpuidle_init);
