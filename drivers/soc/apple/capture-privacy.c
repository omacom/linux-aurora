// SPDX-License-Identifier: GPL-2.0-only
#include <linux/cache.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/init.h>
#include <linux/panic.h>
#include <linux/printk.h>
#include <linux/soc/apple/capture-privacy.h>
#include <linux/string.h>

static bool bypass __ro_after_init;

static int __init apple_capture_privacy_setup(char *arg)
{
	if (!arg || (strcmp(arg, "0") && strcmp(arg, "1")))
		return -EINVAL;

	bypass = arg[0] == '1';
	return 0;
}
early_param("apple_privacy.dangerous_bypass", apple_capture_privacy_setup);

static int __init apple_capture_privacy_init(void)
{
	if (bypass) {
		add_taint(TAINT_USER, LOCKDEP_STILL_OK);
		pr_warn("WARNING: Apple capture privacy test bypass enabled; kernel indicators may be off during capture\n");
	}
	return 0;
}
core_initcall(apple_capture_privacy_init);

bool apple_capture_privacy_bypassed(void)
{
	return bypass;
}
EXPORT_SYMBOL_GPL(apple_capture_privacy_bypassed);
