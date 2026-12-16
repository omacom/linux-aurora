/* SPDX-License-Identifier: GPL-2.0 OR BSD-2-Clause */
#ifndef _APPLE_ATC_TUNNEL_H
#define _APPLE_ATC_TUNNEL_H

#include <linux/errno.h>
#include <linux/of.h>
#include <linux/types.h>

#define ACIOPHY_DP_PCLK_STAT 0x7044

static inline bool apple_atc_t602x_phy(const struct device_node *np)
{
	return of_device_is_compatible(np, "apple,t6020-atcphy");
}

static inline int apple_atc_t602x_gate(bool own_wiring, u64 base, u64 size)
{
	if (!own_wiring)
		return -EOPNOTSUPP;

	/* Only the four die-0 PHYs have qualified tunnel clocks. */
	if (base != 0x703000000ULL && base != 0xb03000000ULL &&
	    base != 0xf03000000ULL && base != 0x1303000000ULL)
		return -EINVAL;

	if (size < ACIOPHY_DP_PCLK_STAT + sizeof(u32))
		return -EINVAL;

	return 0;
}

#endif
