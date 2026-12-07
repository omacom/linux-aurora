/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/* Copyright 2026 Ryan Murray */
#ifndef __APPLE_DCP_REFRESH_H__
#define __APPLE_DCP_REFRESH_H__

#include <linux/types.h>

/* Accept nominal 120 Hz and its 1000/1001 fractional timing. */
static inline bool dcp_refresh_is_promotion(u32 rate)
{
	return rate >= (120U << 16) - (120U << 16) / 500 &&
		rate <= (120U << 16) + (120U << 16) / 500;
}

/* All rates are unsigned 16.16 Hz, including fractional fixed timings. */
static inline bool dcp_refresh_range(u32 rate, u32 minimum, u32 maximum,
				     bool internal, u32 *low, u32 *high)
{
	if (!minimum && !maximum && internal && dcp_refresh_is_promotion(rate)) {
		minimum = 24U << 16;
		maximum = rate;
	}
	/* A partial, inverted or out-of-mode range leaves a fixed timing. */
	if (minimum < (1U << 16) || minimum >= maximum ||
	    maximum > rate || maximum > (65535U << 16))
		return false;
	*low = minimum;
	*high = maximum;
	return true;
}

/*
 * A firmware 27 ProMotion panel already refreshes at the pace of the swaps:
 * each one is shown at the first 240 Hz tick after it is submitted, no sooner
 * than one 120 Hz period after the previous one, at any pace down to 2 Hz
 * (K114s flip timing), and macOS sends no refresh rate with its swaps there.
 * Report such a fixed 120 Hz timing to userspace as variable, with the 24 Hz
 * floor macOS gives these panels.  The mode itself stays fixed, so no mode set
 * sends a minimum rate: one makes the firmware 27 panel's DCP crash.
 */
static inline bool dcp_refresh_swap_paced(u32 rate, bool vrr, bool fw27_panel,
					  u32 *low, u32 *high)
{
	if (!fw27_panel || vrr || !dcp_refresh_is_promotion(rate))
		return false;
	*low = 24U << 16;
	*high = rate;
	return true;
}

/*
 * Whether swaps of a mode carry a presentation deadline: VRR modes and an
 * internal ProMotion 120 Hz timing do. A panel that scans out on its 120 Hz
 * grid at every timing (every_internal) needs it for all of its modes: a
 * swap without one completes only at the second vblank, so a fixed 48 or
 * 50 Hz timing would run at 60 Hz.
 */
static inline bool dcp_refresh_needs_deadline(u32 rate, bool vrr, bool internal,
					      bool every_internal)
{
	return vrr || (internal && (every_internal || dcp_refresh_is_promotion(rate)));
}

/*
 * Desktop 26.6 uses its own presentation clock. A deadline long past asks
 * for the next permitted refresh. ARM counter values can stall the swap.
 */
static inline u64 dcp_desktop_present_deadline(bool have_surface, bool required)
{
	return have_surface && required ? 120 : 0;
}

#endif
