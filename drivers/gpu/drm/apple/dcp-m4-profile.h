/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef APPLE_DCP_M4_PROFILE_H
#define APPLE_DCP_M4_PROFILE_H

#include <linux/array_size.h>
#include <linux/string.h>
#include <linux/types.h>

/*
 * Firmware 26.6.2 wire ABI, keyed by the handoff's firmware version. Shared by
 * internal and external T8132 DCPs independent of board or panel identity.
 */
struct dcp_m4_abi {
	u32 version[3];
	u32 swap_size;			/* A407 input */
	u32 swap_surface;		/* plane-0 surface */
	u32 swap_dva;			/* plane-0 surface DVA */
	u32 swap_nullable;		/* ten nullable surface bytes */
	u32 swap_tail;			/* final two bytes */
	u32 swap_nits;			/* binary64 brightness */
	u32 swap_intent;		/* swap intent, 0 for a present */
	u32 disabled_color;		/* background with no surface */
	u16 done_method;		/* swap completion callback */
	u32 done_size;
	u16 open_method;		/* first client open */
};

static const struct dcp_m4_abi dcp_m4_abi_26_6_2 = {
	.version = { 26, 6, 2 },
	.swap_size = 0x1bd8, .swap_surface = 0x588, .swap_dva = 0xe38,
	.swap_nullable = 0x1bcb, .swap_tail = 0x1bd6, .swap_nits = 0x35e,
	.swap_intent = 0x17c,
	.disabled_color = 0xff000000,
	.done_method = 590, .done_size = 0x730, .open_method = 457,
};

static const struct dcp_m4_abi *const dcp_m4_abis[] = {
	&dcp_m4_abi_26_6_2,
};

static inline const struct dcp_m4_abi *dcp_m4_abi_for_version(const u32 version[3])
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(dcp_m4_abis); i++) {
		const struct dcp_m4_abi *abi = dcp_m4_abis[i];

		if (abi->version[0] == version[0] &&
		    abi->version[1] == version[1] &&
		    abi->version[2] == version[2])
			return abi;
	}
	return NULL;
}

/*
 * Internal-panel geometry and qualified preferred timing, keyed by the DCP
 * child panel node's compatible string rather than the machine compatible.
 */
struct dcp_m4_panel {
	const char *name;
	const char *compatible;		/* DCP panel child node compatible */
	u32 width_mm, height_mm;	/* physical size for legacy DT fallback */
	u32 panel_width, panel_height;
	u32 notch_rows;			/* rows the boot loader may hide */
	u32 boot_stride;		/* D101: inherited framebuffer stride */
	u32 brightness_max, brightness_default;
	/*
	 * The qualified preferred timing (ID 2), horizontal then vertical:
	 * Active, Total, FrontPorch, SyncWidth, BackPorch, PreciseSyncRate,
	 * SyncPolarity, PixelRepetition. NULL: none, so the panel is not
	 * adopted.
	 */
	const u32 (*timing)[8];
	u32 timing_elements;		/* most timing elements reported */
	/*
	 * D451 may also ask for an alignment that is a power of two up to a
	 * page, besides the 4 every qualified panel firmware asks for.
	 */
	bool alloc_page_align;
};

static const u32 dcp_m4_timing_j713[2][8] = {
	{ 2560, 2640, 8, 32, 40, 6877358, 1, 0 },
	{ 1664, 1749, 33, 8, 44, 3932166, 1, 0 },
};

static const struct dcp_m4_panel dcp_m4_panel_j713 = {
	.name = "J713", .compatible = "apple,panel-j713",
	.width_mm = 290, .height_mm = 189,
	.panel_width = 2560, .panel_height = 1664, .notch_rows = 64,
	.boot_stride = 10240,
	.brightness_max = 500, .brightness_default = 120,
	.timing = dcp_m4_timing_j713, .timing_elements = 1,
};

/* The J715's panel timing, as macOS reports it (TimingElements, ID 2). */
static const u32 dcp_m4_timing_j715[2][8] = {
	{ 2880, 2960, 8, 32, 40, 7710975, 1, 0 },
	{ 1864, 1961, 47, 8, 42, 3932165, 1, 0 },
};

/* The J715: a 2880x1864 panel. */
static const struct dcp_m4_panel dcp_m4_panel_j715 = {
	.name = "J715", .compatible = "apple,panel-j715",
	.width_mm = 327, .height_mm = 211,
	.panel_width = 2880, .panel_height = 1864, .notch_rows = 64,
	.boot_stride = 11520,
	.brightness_max = 500, .brightness_default = 120,
	.timing = dcp_m4_timing_j715, .timing_elements = 1,
};

/* The J604's preferred 120 Hz timing (macOS TimingElements, ID 2). */
static const u32 dcp_m4_timing_j604[2][8] = {
	{ 3024, 3104, 8, 32, 40, 16986999, 1, 0 },
	{ 1964, 2160, 102, 8, 86, 7864351, 1, 0 },
};

/*
 * The J604: a 3024x1964 XDR panel rated 1000 nits for SDR. It reports six
 * timings; only ID 2 is adopted.
 */
static const struct dcp_m4_panel dcp_m4_panel_j604 = {
	.name = "J604", .compatible = "apple,panel-j604",
	.width_mm = 302, .height_mm = 196,
	.panel_width = 3024, .panel_height = 1964, .notch_rows = 74,
	.boot_stride = 12096,
	.brightness_max = 1000, .brightness_default = 120,
	.timing = dcp_m4_timing_j604, .timing_elements = 6,
	.alloc_page_align = true,
};

static const struct dcp_m4_panel *const dcp_m4_panels[] = {
	&dcp_m4_panel_j713,
	&dcp_m4_panel_j715,
	&dcp_m4_panel_j604,
};

static inline const struct dcp_m4_panel *dcp_m4_panel_for_compat(const char *compat)
{
	unsigned int i;

	if (!compat)
		return NULL;
	for (i = 0; i < ARRAY_SIZE(dcp_m4_panels); i++)
		if (!strcmp(dcp_m4_panels[i]->compatible, compat))
			return dcp_m4_panels[i];
	return NULL;
}

static inline const struct dcp_m4_panel *
dcp_m4_panel_for_dimensions(u32 width_mm, u32 height_mm)
{
	unsigned int i;

	if (!width_mm || !height_mm)
		return NULL;
	for (i = 0; i < ARRAY_SIZE(dcp_m4_panels); i++)
		if (dcp_m4_panels[i]->width_mm == width_mm &&
		    dcp_m4_panels[i]->height_mm == height_mm)
			return dcp_m4_panels[i];
	return NULL;
}

/* Active firmware ABI and internal panel, set before the first DCP session starts. */
extern const struct dcp_m4_abi *dcp_m4_abi;
extern const struct dcp_m4_panel *dcp_m4_panel;

#endif
