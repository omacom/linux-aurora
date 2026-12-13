// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Cached AC/mains power-source state for G17 idle/effort policy.
 *
 * power_supply_is_system_supplied() may take locks and issue SMC reads, so the
 * GPU event and submission paths read this atomic cache instead of calling into
 * the power_supply core under the device mutex.
 */
#include <linux/atomic.h>
#include <linux/kconfig.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/power_supply.h>
#include "power_supply.h"

static atomic_t asahi_ac_power = ATOMIC_INIT(0);

#if IS_REACHABLE(CONFIG_POWER_SUPPLY)
static DEFINE_MUTEX(asahi_psy_lock);
static DEFINE_MUTEX(asahi_psy_refresh_lock);
static unsigned int asahi_psy_users;
static bool asahi_psy_registered;

static void asahi_ac_power_refresh(void)
{
	int supplied;

	/*
	 * Serialize refreshes across asahi_g17_power_supply_get() (under
	 * asahi_psy_lock) and asahi_psy_notify() (under
	 * power_supply_notifier.rwsem) so a slower initial read cannot
	 * overwrite a newer notifier update. Lock order:
	 *   asahi_psy_lock -> asahi_psy_refresh_lock
	 *   power_supply_notifier.rwsem -> asahi_psy_refresh_lock
	 */
	mutex_lock(&asahi_psy_refresh_lock);
	/*
	 * power_supply_is_system_supplied() returns > 0 on AC/mains (including
	 * desktop systems with no system-scope power_supply devices), 0 on
	 * battery, and a negative errno on error. Preserve the previous cached
	 * state on transient errors rather than spuriously flipping to battery.
	 */
	supplied = power_supply_is_system_supplied();
	if (supplied >= 0)
		atomic_set(&asahi_ac_power, supplied > 0 ? 1 : 0);
	mutex_unlock(&asahi_psy_refresh_lock);
}

static int asahi_psy_notify(struct notifier_block *nb, unsigned long event,
			    void *data)
{
	if (event == PSY_EVENT_PROP_CHANGED)
		asahi_ac_power_refresh();
	return NOTIFY_OK;
}

static struct notifier_block asahi_psy_nb = {
	.notifier_call = asahi_psy_notify,
};

void asahi_g17_power_supply_get(void)
{
	mutex_lock(&asahi_psy_lock);
	if (asahi_psy_users++ == 0) {
		/*
		 * Register before the initial query so a concurrent power
		 * supply probe cannot slip between registration and refresh.
		 */
		if (power_supply_reg_notifier(&asahi_psy_nb) == 0)
			asahi_psy_registered = true;
		asahi_ac_power_refresh();
	}
	mutex_unlock(&asahi_psy_lock);
}

void asahi_g17_power_supply_put(void)
{
	mutex_lock(&asahi_psy_lock);
	if (asahi_psy_users > 0 && --asahi_psy_users == 0) {
		if (asahi_psy_registered) {
			power_supply_unreg_notifier(&asahi_psy_nb);
			asahi_psy_registered = false;
		}
		atomic_set(&asahi_ac_power, 0);
	}
	mutex_unlock(&asahi_psy_lock);
}
#else
void asahi_g17_power_supply_get(void)
{
	atomic_set(&asahi_ac_power, 0);
}

void asahi_g17_power_supply_put(void)
{
	atomic_set(&asahi_ac_power, 0);
}
#endif

bool asahi_g17_on_ac_power(void)
{
	return atomic_read(&asahi_ac_power) != 0;
}
