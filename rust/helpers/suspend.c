// SPDX-License-Identifier: GPL-2.0

#include <linux/suspend.h>

__rust_helper bool rust_helper_pm_suspend_via_firmware(void)
{
	return pm_suspend_via_firmware();
}

__rust_helper bool rust_helper_pm_resume_via_firmware(void)
{
	return pm_resume_via_firmware();
}

__rust_helper bool rust_helper_pm_dark_wake(void)
{
	return pm_dark_wake();
}

__rust_helper bool rust_helper_pm_suspend_no_platform(void)
{
	return pm_suspend_no_platform();
}

#ifndef CONFIG_HIBERNATION
__rust_helper bool rust_helper_pm_hibernate_is_restored(void)
{
	return pm_hibernate_is_restored();
}

__rust_helper int rust_helper_pm_hibernate_restored_cold(void)
{
	return pm_hibernate_restored_cold();
}

__rust_helper bool rust_helper_pm_hibernate_resume_pending(void)
{
	return pm_hibernate_resume_pending();
}
#endif
