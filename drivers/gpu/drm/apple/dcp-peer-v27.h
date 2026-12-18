/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef APPLE_DCP_PEER_V27_H
#define APPLE_DCP_PEER_V27_H

#include <linux/types.h>
#include <linux/kernel.h>
#include <linux/unaligned.h>

#include "dcp-peer-v26_6.h"

struct dcp_dptx_caps {
	u32 width, total_rate, active_rate;
};

/* Extra pipe count, as the T602X display crossbar computes it.
 * Caps come from the live DPTX service, never from a forced clock limit.
 */
static inline u32 dcp_peer_extra_pipes(const u8 *hints,
				     const struct dcp_dptx_caps *caps)
{
	u32 width = get_unaligned_le32(hints + 0x38);
	u32 total = get_unaligned_le32(hints + 0x40);
	u32 active = get_unaligned_le32(hints + 0x44);
	u32 extra;

	if (!(hints[0] & 1) || !width || !total || !active ||
	    !caps->width || !caps->total_rate || !caps->active_rate)
		return 0;
	extra = (width - 1) / caps->width;
	extra = max(extra, (total - 1) / caps->total_rate);
	return max(extra, (active - 1) / caps->active_rate);
}

/* Peer validity rule of the T8132 display crossbar, inherited by T6050.
 * Endpoint zero is the internal display; a peer must be on the same die.
 */
static inline bool dcp_peer_index_allowed(u32 primary, u32 peer)
{
	static const u8 masks[] = { 0, 0x1c, 0x18, 0x10, 0 };

	return primary < ARRAY_SIZE(masks) && peer < ARRAY_SIZE(masks) &&
	       (masks[primary] & BIT(peer));
}

#endif
