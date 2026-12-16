/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _ASAHI_G17_RT_EVENTS_H
#define _ASAHI_G17_RT_EVENTS_H

#include <linux/types.h>

struct cpumask;
struct workqueue_struct;

bool asahi_max_capacity_cpus(struct cpumask *mask);
int asahi_g17_wq_restrict(struct workqueue_struct *wq, const struct cpumask *cpus);

#endif
