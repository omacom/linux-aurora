/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * The notch geometry of the built-in panel, as the display driver scans it
 * out, for drivers whose coordinates span the whole panel (the touch screen).
 *
 * The display driver publishes the panel's active rows and the rows above
 * the picture on every frame it swaps in; a reader takes the last published
 * state whenever it needs it.  Nothing published (no display driver, or not
 * bound yet) reads as a picture covering the whole panel.
 */
#ifndef _APPLE_PANEL_NOTCH_H
#define _APPLE_PANEL_NOTCH_H

#include <linux/kconfig.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/types.h>
#include <linux/wordpart.h>

/**
 * struct apple_panel_notch - what the built-in panel scans out
 * @panel_rows: active rows of the whole panel, notch rows included; 0: unknown
 * @top: panel rows above the picture: the notch rows while they are hidden,
 *	 0 while the picture covers the whole panel
 */
struct apple_panel_notch {
	u32 panel_rows;
	u32 top;
};

/*
 * The record as one word, panel_rows high and top low, so that it is
 * written and read whole.  A geometry without a picture packs as nothing
 * published.
 */
static inline u64 apple_panel_notch_pack(u32 panel_rows, u32 top)
{
	return panel_rows && top < panel_rows ? (u64)panel_rows << 32 | top : 0;
}

static inline struct apple_panel_notch apple_panel_notch_unpack(u64 state)
{
	return (struct apple_panel_notch){
		.panel_rows = upper_32_bits(state),
		.top = lower_32_bits(state),
	};
}

#if IS_ENABLED(CONFIG_APPLE_PANEL_NOTCH)
void apple_panel_notch_publish(u32 panel_rows, u32 top);
struct apple_panel_notch apple_panel_notch_get(void);
#else
static inline void apple_panel_notch_publish(u32 panel_rows, u32 top) { }

static inline struct apple_panel_notch apple_panel_notch_get(void)
{
	return (struct apple_panel_notch){ };
}
#endif

/*
 * The hidden band at the top of an axis of @size positions that spans the
 * whole panel, in those positions; 0 if the picture covers the whole panel.
 */
static inline u32 apple_panel_notch_band(const struct apple_panel_notch *n, u32 size)
{
	u32 band;

	if (!n->panel_rows || !n->top || n->top >= n->panel_rows || size < 2)
		return 0;
	band = div_u64((u64)n->top * size + n->panel_rows / 2, n->panel_rows);
	return band < size - 1 ? band : 0;
}

/*
 * Map @y, on an axis of @size positions that spans the whole panel with 0 at
 * the top, onto the picture below a hidden band of @band positions: the
 * band's lower edge goes to 0 and the panel's bottom edge stays at
 * @size - 1, so the whole axis covers the picture alone.  Returns false for
 * a @y inside the band; *@out is then 0, the picture's top edge.
 */
static inline bool apple_panel_notch_map(u32 band, u32 size, u32 y, u32 *out)
{
	u32 span;

	if (!band || band >= size - 1) {
		*out = y;
		return true;
	}
	if (y < band) {
		*out = 0;
		return false;
	}
	y = min(y, size - 1) - band;
	span = size - 1 - band;
	*out = div_u64((u64)y * (size - 1) + span / 2, span);
	return true;
}

#endif
