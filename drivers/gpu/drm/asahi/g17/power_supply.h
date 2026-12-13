/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _ASAHI_G17_POWER_SUPPLY_H
#define _ASAHI_G17_POWER_SUPPLY_H

#include <linux/types.h>

void asahi_g17_power_supply_get(void);
void asahi_g17_power_supply_put(void);
bool asahi_g17_on_ac_power(void);

#endif /* _ASAHI_G17_POWER_SUPPLY_H */
