/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Capture indicator surface: pure rules, shared by the driver and its tests.
 *
 * The kernel draws the indicator into a swap surface of its own that every
 * swap of the internal panel carries (see dcp-indicator.c). It is not a DRM
 * plane: userspace can neither see nor address it. Admission policy lives in
 * the capture privacy core (drivers/misc/capture_privacy.c); this display only
 * shows what the core asks for and reports the presents that carried it.
 */
#ifndef DCP_INDICATOR_H
#define DCP_INDICATOR_H

#ifdef DCP_IND_USERSPACE
#include <stdbool.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int16_t s16;
typedef int64_t s64;
#else
#include <linux/types.h>
#endif

/* What one indicator image shows. Mask zero is no indicator. */
struct dcp_ind_presentation {
	/* The capture privacy core's generation of the request. */
	u64 gen;
	u32 mask;
	/* Resolved enum dcp_ind_shape. */
	u32 shape;
	/* The desktop's position hint, in points (capture_privacy.position). */
	s16 dx_pt, dy_pt;
};

/* What the panel geometry draws for a style; see dcp_ind_shape(). */
enum dcp_ind_shape {
	/* The outline of the panel's class: notch U, PROLED pill or top bar. */
	DCP_IND_SHAPE_OUTLINE,
	/* One dot, next to the cutout or centred in the top bar. */
	DCP_IND_SHAPE_DOT,
};

/* The panel's class, from its DT cutout geometry. */
enum dcp_ind_panel {
	/* No cutout: a bar along the top edge. */
	DCP_IND_PANEL_BASIC,
	/* A cutout open at the top edge. */
	DCP_IND_PANEL_NOTCH,
	/* A cutout closed on all sides (PROLED pill). */
	DCP_IND_PANEL_PILL,
};

/* Values of enum capture_privacy_style, kept here for the userspace build. */
#define DCP_IND_STYLE_AUTO	0
#define DCP_IND_STYLE_OUTLINE	1
#define DCP_IND_STYLE_DOT	2

/*
 * The shape a style draws on a panel class:
 *   dot     -> dot on every panel class (notch, pill, basic)
 *   outline -> that panel's own outline (notch U, pill outline, top bar)
 *   auto    -> each class's default (dot next to a notch, outline on pill/basic)
 */
static inline enum dcp_ind_shape dcp_ind_shape(unsigned int style, enum dcp_ind_panel panel)
{
	if (style == DCP_IND_STYLE_DOT)
		return DCP_IND_SHAPE_DOT;
	if (style == DCP_IND_STYLE_OUTLINE)
		return DCP_IND_SHAPE_OUTLINE;
	return panel == DCP_IND_PANEL_NOTCH ? DCP_IND_SHAPE_DOT : DCP_IND_SHAPE_OUTLINE;
}

/* The geometry an image was drawn for. A modeset that changes it needs a new image. */
struct dcp_ind_geometry {
	u16 mode_width, mode_height;
	u16 scanout_y;
	bool premultiplied;
};

static inline bool dcp_ind_same_geometry(struct dcp_ind_geometry a, struct dcp_ind_geometry b)
{
	return a.mode_width == b.mode_width && a.mode_height == b.mode_height &&
	       a.scanout_y == b.scanout_y && a.premultiplied == b.premultiplied;
}

/* Whether an image drawn as @have can be presented for the request @want (and its look). */
static inline bool dcp_ind_image_current(struct dcp_ind_presentation have,
					 struct dcp_ind_presentation want)
{
	return have.mask && have.gen == want.gen && have.mask == want.mask &&
	       have.shape == want.shape && have.dx_pt == want.dx_pt && have.dy_pt == want.dy_pt;
}

/*
 * The indicator slot of one swap. @frame: the image this swap carries (none
 * when nothing is wanted or nothing could be drawn); @presented: the panel
 * still shows an image from an earlier swap. Returns true when the swap must
 * enable the slot as a null surface, so the old image goes.
 */
static inline bool dcp_ind_slot_clears(bool frame, bool presented)
{
	return !frame && presented;
}

/*
 * A completed present that carried @shown. Returns the generation to report
 * to the capture privacy core, or 0 when it carried no indicator. Generation
 * zero is never a request: the core starts counting at one.
 */
static inline u64 dcp_ind_confirms(struct dcp_ind_presentation shown)
{
	return shown.mask ? shown.gen : 0;
}

/* Values of CAPTURE_PRIVACY_* mask bits, kept here for the userspace build. */
#define DCP_IND_MASK_CAMERA	(1U << 0)
#define DCP_IND_MASK_MIC	((1U << 1) | (1U << 2))

/* Userspace-visible state reported in /sys/class/drm/cardN-eDP-M/capture_indicator. */
enum dcp_ind_visible_state {
	DCP_IND_STATE_OFF,
	DCP_IND_STATE_CAMERA,
	DCP_IND_STATE_MIC,
	DCP_IND_STATE_BOTH,
};

/* Userspace-visible style reported in /sys/class/drm/cardN-eDP-M/capture_indicator. */
enum dcp_ind_visible_style {
	DCP_IND_VISIBLE_NONE,
	DCP_IND_VISIBLE_DOT,
	DCP_IND_VISIBLE_OUTLINE,
	DCP_IND_VISIBLE_BAR,
};

/* Snapshot of what is currently visible on the panel, in active-mode pixels. */
struct dcp_ind_visible {
	u8 state;
	u8 style;
	u16 x, y, width, height;
};

static inline struct dcp_ind_visible
dcp_ind_visible_from_frame(u32 mask, bool used_dot, enum dcp_ind_panel panel,
			   u16 scanout_y, u16 x, u16 y, u16 width, u16 height)
{
	bool cam = !!(mask & DCP_IND_MASK_CAMERA);
	bool mic = !!(mask & DCP_IND_MASK_MIC);
	u8 state, style;

	if ((!cam && !mic) || !width || !height)
		return (struct dcp_ind_visible){};

	if (cam && mic)
		state = DCP_IND_STATE_BOTH;
	else if (cam)
		state = DCP_IND_STATE_CAMERA;
	else
		state = DCP_IND_STATE_MIC;

	if (used_dot)
		style = DCP_IND_VISIBLE_DOT;
	else if (panel == DCP_IND_PANEL_BASIC || scanout_y)
		style = DCP_IND_VISIBLE_BAR;
	else
		style = DCP_IND_VISIBLE_OUTLINE;

	return (struct dcp_ind_visible){
		.state = state,
		.style = style,
		.x = x,
		.y = y,
		.width = width,
		.height = height,
	};
}

static inline bool dcp_ind_visible_equal(struct dcp_ind_visible a,
					 struct dcp_ind_visible b)
{
	return a.state == b.state && a.style == b.style &&
	       a.x == b.x && a.y == b.y &&
	       a.width == b.width && a.height == b.height;
}

static inline const char *dcp_ind_visible_state_name(u8 state)
{
	switch (state) {
	case DCP_IND_STATE_CAMERA:
		return "camera";
	case DCP_IND_STATE_MIC:
		return "mic";
	case DCP_IND_STATE_BOTH:
		return "both";
	default:
		return "off";
	}
}

static inline const char *dcp_ind_visible_style_name(u8 style)
{
	switch (style) {
	case DCP_IND_VISIBLE_DOT:
		return "dot";
	case DCP_IND_VISIBLE_OUTLINE:
		return "outline";
	case DCP_IND_VISIBLE_BAR:
		return "bar";
	default:
		return "none";
	}
}

#endif /* DCP_INDICATOR_H */
