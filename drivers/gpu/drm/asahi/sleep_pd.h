/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef _ASAHI_SLEEP_PD_H
#define _ASAHI_SLEEP_PD_H

#include <linux/types.h>

struct device;

int asahi_sleep_pd_init(struct device *dev);
int asahi_sleep_pd_suspend_noirq(struct device *dev);
int asahi_sleep_pd_suspend_noirq_hold(struct device *dev, bool hold_firmware);
int asahi_sleep_pd_resume_noirq(struct device *dev);
void asahi_sleep_pd_hold_deep(struct device *dev, bool hold);

#endif
