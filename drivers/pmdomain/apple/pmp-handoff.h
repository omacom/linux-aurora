/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_PMP_HANDOFF_H
#define _APPLE_PMP_HANDOFF_H

#include <linux/of.h>
#include <linux/types.h>

/*
 * Whether @pmp has the running machine's apple,board-id and
 * apple,dram-vendor-id. The PMP driver refuses to start the PMP without
 * them, and a DT that leaves them to the boot loader only has them when the
 * loader filled them in.
 */
static inline bool apple_pmp_has_board_values(const struct device_node *pmp)
{
	u32 val;

	return !of_property_read_u32(pmp, "apple,board-id", &val) &&
	       !of_property_read_u32(pmp, "apple,dram-vendor-id", &val);
}

#endif /* _APPLE_PMP_HANDOFF_H */
