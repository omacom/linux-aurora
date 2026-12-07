// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Engine-busy CPU cluster boost.
 *
 * Bandwidth-bound programs run at a speed set by the CPU cluster
 * p-states. On T8103, with a mostly-sleeping submitter at normal
 * priority, some submits run about twice as long as normal, while the
 * submitter's CPU time and run delay stay unchanged; with both clusters
 * pinned at their top p-state (performance governor, or SCHED_FIFO for
 * the submitter, which schedutil boosts the same way) the slow submits
 * disappear. A single long program slows down as well if the QoS
 * lapses before it completes, so the hold must last from submit start
 * to completion, and the idle delay counts from completion. The likely
 * mechanism is the second p-state field apple-soc-cpufreq writes with
 * the cluster p-state on T8103 only (DVFS_CMD PS2, has_ps2); the
 * memory-controller tuning its author named as unimplemented is still
 * absent from the tree. Whatever the field drives, the cure is the
 * cluster p-state, which cpufreq lets a driver request.
 *
 * So hold a min-frequency QoS at the top of every cpufreq policy while a
 * submit runs, and drop it boost_idle_ms after the last one completes.
 * The QoS goes through cpufreq's own constraint object, so it composes
 * with any governor and never touches the DVFS registers.
 */
#include <linux/cpufreq.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/pm_qos.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include "ane.h"

static unsigned int boost_idle_ms = 100;
module_param(boost_idle_ms, uint, 0644);
MODULE_PARM_DESC(boost_idle_ms,
		 "hold every CPU cluster at its top p-state while a submit runs and this long after the last one completes (0 = off)");

static bool ane_boost_policy_leader(int cpu,
				    const struct cpufreq_policy *policy)
{
	return cpu == cpumask_first(policy->cpus);
}

/* Lock held. */
static void ane_boost_set(struct ane_device *ane, bool on)
{
	struct ane_boost *b = &ane->boost;
	int cpu, n = 0;

	if (on) {
		for_each_possible_cpu(cpu) {
			struct cpufreq_policy *policy = cpufreq_cpu_get(cpu);
			int err;

			if (!policy)
				continue;
			if (!ane_boost_policy_leader(cpu, policy) ||
			    n >= b->nlegs) {
				cpufreq_cpu_put(policy);
				continue;
			}
			err = freq_qos_add_request(&policy->constraints,
						   &b->legs[n], FREQ_QOS_MIN,
						   policy->cpuinfo.max_freq);
			cpufreq_cpu_put(policy);
			if (err >= 0)
				n++;
		}
		b->held = n;
	} else {
		for (n = 0; n < b->held; n++)
			freq_qos_remove_request(&b->legs[n]);
		b->held = 0;
	}
	b->on = on;
}

static void ane_boost_off_work(struct work_struct *work)
{
	struct ane_device *ane =
		container_of(work, struct ane_device, boost.off.work);
	struct ane_boost *b = &ane->boost;
	unsigned long now, deadline;

	mutex_lock(&b->lock);
	/*
	 * A submit that began after this expiry was armed keeps the boost on
	 * until its own completion re-arms the drop. If boost_idle_ms grew or
	 * a later completion pushed b->last_end forward, re-arm for the
	 * remaining delay so the boost cannot stay pinned indefinitely.
	 */
	if (b->on && !b->busy) {
		now = jiffies;
		deadline = b->last_end +
			   msecs_to_jiffies(READ_ONCE(boost_idle_ms));
		if (time_after_eq(now, deadline))
			ane_boost_set(ane, false);
		else
			mod_delayed_work(system_dfl_wq, &b->off,
					 deadline - now);
	}
	mutex_unlock(&b->lock);
}

/* Engine lock held: submits never overlap, so busy is a flag. */
void ane_boost_begin(struct ane_device *ane)
{
	struct ane_boost *b = &ane->boost;

	if (!b->legs || !READ_ONCE(boost_idle_ms))
		return;
	mutex_lock(&b->lock);
	b->busy = true;
	if (!b->on)
		ane_boost_set(ane, true);
	mutex_unlock(&b->lock);
}

void ane_boost_end(struct ane_device *ane)
{
	struct ane_boost *b = &ane->boost;

	if (!b->legs)
		return;
	mutex_lock(&b->lock);
	b->busy = false;
	b->last_end = jiffies;
	if (b->on)
		mod_delayed_work(system_dfl_wq, &b->off,
				 msecs_to_jiffies(READ_ONCE(boost_idle_ms)));
	mutex_unlock(&b->lock);
}

int ane_boost_init(struct ane_device *ane)
{
	struct ane_boost *b = &ane->boost;

	mutex_init(&b->lock);
	INIT_DELAYED_WORK(&b->off, ane_boost_off_work);
	b->nlegs = num_possible_cpus();
	b->legs = kcalloc(b->nlegs, sizeof(*b->legs), GFP_KERNEL);
	return b->legs ? 0 : -ENOMEM;
}

void ane_boost_exit(struct ane_device *ane)
{
	struct ane_boost *b = &ane->boost;

	if (!b->legs)
		return;
	disable_delayed_work_sync(&b->off);
	mutex_lock(&b->lock);
	if (b->on)
		ane_boost_set(ane, false);
	mutex_unlock(&b->lock);
	kfree(b->legs);
	b->legs = NULL;
}

#if IS_ENABLED(CONFIG_DRM_ACCEL_ANE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
#include "ane_boost_test.c"
#endif
