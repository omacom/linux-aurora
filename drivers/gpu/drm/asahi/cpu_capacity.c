// SPDX-License-Identifier: GPL-2.0-only OR MIT
//
// CPU capacity lookups: the syncobj wait hint (wait_hint.rs) and where the G17 submit and event
// work run (g17/).

#include <linux/arch_topology.h>
#include <linux/cpumask.h>
#include <linux/minmax.h>
#include <linux/sched/topology.h>

unsigned int asahi_min_cpu_capacity(void);
unsigned int asahi_cpu_capacity(unsigned int cpu);
bool asahi_max_capacity_cpus(struct cpumask *mask);

/* The capacity of the smallest possible CPU, on the 0..1024 scale. */
unsigned int asahi_min_cpu_capacity(void)
{
	unsigned long capacity = SCHED_CAPACITY_SCALE;
	unsigned int cpu;

	for_each_possible_cpu(cpu)
		capacity = min(capacity, arch_scale_cpu_capacity(cpu));
	return capacity;
}

/*
 * The capacity of @cpu, on the 0..1024 scale. The topology code scales the capacities so that
 * the most capable CPUs have SCHED_CAPACITY_SCALE, and every CPU has it when nothing describes
 * them.
 */
unsigned int asahi_cpu_capacity(unsigned int cpu)
{
	return arch_scale_cpu_capacity(cpu);
}

/*
 * Sets @mask to the possible CPUs of the highest capacity. Returns whether that is a strict,
 * non-empty subset of the possible CPUs: false where every CPU has the same capacity.
 */
bool asahi_max_capacity_cpus(struct cpumask *mask)
{
	unsigned long max = 0;
	unsigned int cpu;

	for_each_possible_cpu(cpu)
		max = max(max, arch_scale_cpu_capacity(cpu));
	cpumask_clear(mask);
	for_each_possible_cpu(cpu)
		if (arch_scale_cpu_capacity(cpu) == max)
			cpumask_set_cpu(cpu, mask);
	return !cpumask_empty(mask) && !cpumask_equal(mask, cpu_possible_mask);
}
