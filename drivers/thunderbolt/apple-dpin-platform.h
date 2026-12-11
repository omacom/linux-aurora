/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_DPIN_PLATFORM_H
#define _APPLE_DPIN_PLATFORM_H

#include <linux/types.h>

struct apple_dpin_policy;

const struct apple_dpin_policy *
apple_dpin_policy_select(const struct apple_dpin_policy *hw,
			 bool dual_stream);

#endif
