// SPDX-License-Identifier: ISC
/*
 * Copyright (c) 2014 Broadcom Corporation
 */
#ifndef BRCMFMAC_PCIE_H
#define BRCMFMAC_PCIE_H

#include <linux/jiffies.h>
#include <linux/types.h>

struct brcmf_pciedev {
	struct brcmf_bus *bus;
	struct brcmf_pciedev_info *devinfo;
};

/* Rate-limit window for PCIe firmware resets and wedge reloads. */
struct brcmf_pcie_recovery_budget {
	u32 count;
	unsigned long window;
};

/* Whether @len bytes at @offset lie within a TCM mapping of @tcm_size bytes. */
static inline bool brcmf_pcie_tcm_range_valid(size_t tcm_size, u32 offset,
					      u32 len)
{
	return len <= tcm_size && offset <= tcm_size - len;
}

/*
 * Consume one slot in @budget at @now. Resets the window when @budget is empty
 * or @window_jiffies has elapsed since the first attempt in the window.
 * Returns the 1-based attempt number, or 0 when the budget is spent.
 */
static inline u32
brcmf_pcie_recovery_budget_take(struct brcmf_pcie_recovery_budget *budget,
				unsigned long now, u32 max_recoveries,
				unsigned long window_jiffies)
{
	if (!budget->count || time_after(now, budget->window + window_jiffies)) {
		budget->window = now;
		budget->count = 0;
	}
	if (budget->count >= max_recoveries)
		return 0;

	return ++budget->count;
}

#endif /* BRCMFMAC_PCIE_H */
