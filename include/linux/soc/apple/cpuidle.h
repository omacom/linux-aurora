/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple SoC CPU idle: hooks for cluster performance-state parking
 *
 * The deepest idle state of cpuidle-apple from M4 on calls @enter before its
 * CPU idles and, if @enter returned a cookie, @exit with it once the CPU has
 * woken, both with RCU watching, and with interrupts disabled from before
 * @enter until after @exit. s2idle calls neither. Neither may wait for the
 * hardware: the idle state keeps the exit latency of WFI.
 *
 * @enter gets the CPU, when its next timer is due (the next tick or hrtimer
 * event, as cpuidle_enter() records it in &cpuidle_device.next_hrtimer) and
 * its CPU latency limit in nanoseconds (cpuidle_governor_latency_req()). It
 * returns NULL if the CPU takes no part.
 *
 * The cpufreq driver uses them to move a cluster whose CPUs are all idle to
 * its slowest performance state, and back when the first CPU wakes. Before
 * it frees what a cookie points to, it stops @enter handing it out and calls
 * apple_cpuidle_park_sync() on the CPUs that may hold it.
 */
#ifndef __LINUX_SOC_APPLE_CPUIDLE_H
#define __LINUX_SOC_APPLE_CPUIDLE_H

#include <linux/cpumask.h>
#include <linux/errno.h>
#include <linux/ktime.h>
#include <linux/types.h>

struct apple_cpuidle_park_ops {
	void *(*enter)(unsigned int cpu, ktime_t next_wake, s64 latency_limit_ns);
	void (*exit)(void *cookie);
};

#if IS_ENABLED(CONFIG_ARM_APPLE_CPUIDLE)
int apple_cpuidle_set_park_ops(const struct apple_cpuidle_park_ops *ops);
void apple_cpuidle_clear_park_ops(const struct apple_cpuidle_park_ops *ops);
void apple_cpuidle_park_sync(const struct cpumask *cpus);
#else
static inline int apple_cpuidle_set_park_ops(const struct apple_cpuidle_park_ops *ops)
{
	return -ENODEV;
}

static inline void apple_cpuidle_clear_park_ops(const struct apple_cpuidle_park_ops *ops)
{
}

static inline void apple_cpuidle_park_sync(const struct cpumask *cpus)
{
}
#endif

#endif /* __LINUX_SOC_APPLE_CPUIDLE_H */
