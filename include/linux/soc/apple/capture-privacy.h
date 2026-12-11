/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SOC_APPLE_CAPTURE_PRIVACY_H_
#define _LINUX_SOC_APPLE_CAPTURE_PRIVACY_H_

#include <linux/kconfig.h>
#include <linux/types.h>

#if IS_ENABLED(CONFIG_ARCH_APPLE)
bool apple_capture_privacy_bypassed(void);
#else
static inline bool apple_capture_privacy_bypassed(void)
{
	return false;
}
#endif

#endif
