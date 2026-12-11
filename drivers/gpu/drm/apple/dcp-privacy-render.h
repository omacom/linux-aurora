/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef APPLE_DCP_PRIVACY_RENDER_H
#define APPLE_DCP_PRIVACY_RENDER_H

#include <linux/types.h>
#ifndef DCP_IND_USERSPACE
#include <linux/math.h>
#endif

#define DCP_PRIVACY_CAMERA		(1U << 0)
#define DCP_PRIVACY_HQ_MIC		(1U << 1)
#define DCP_PRIVACY_RAW_MIC		(1U << 2)

#define DCP_PRIVACY_MIN_SURFACE		32
#define DCP_PRIVACY_MAX_WIDTH		512
#define DCP_PRIVACY_MAX_HEIGHT		192
#define DCP_PRIVACY_BAR_WIDTH		320

#define DCP_PRIVACY_UNIT		16
#define DCP_PRIVACY_LINE		2
#define DCP_PRIVACY_GLOW		4
#define DCP_PRIVACY_MARGIN		(DCP_PRIVACY_LINE + DCP_PRIVACY_GLOW + 1)
#define DCP_PRIVACY_BLEND_PERCENT	9
#define DCP_PRIVACY_TAPER		16

#define DCP_PRIVACY_GREEN		0x5fc481
#define DCP_PRIVACY_RED			0xcf5665
#define DCP_PRIVACY_ORANGE		0xd98847

struct dcp_privacy_rect {
	int x, y;
	int width, height;
	int top_radius, bottom_radius;
};

struct dcp_privacy_layout {
	int x, y;
	int width, height;
	struct dcp_privacy_rect aperture;
	int top_flat, top_arc, side_start, side_length, bottom_arc, half_length;
	bool bar, closed;
};

static inline void dcp_privacy_measure_outline(struct dcp_privacy_layout *g)
{
	const struct dcp_privacy_rect *r = &g->aperture;
	int unit = DCP_PRIVACY_UNIT;
	int half_width = r->width * unit / 2;
	int top_radius = r->top_radius * unit;
	int bottom_radius = r->bottom_radius * unit;

	g->side_start = g->closed ? r->y * unit + top_radius : -g->y * unit;
	g->side_length = (r->y + r->height) * unit - bottom_radius - g->side_start;
	/* Approximate pi / 2 in fixed point for each quarter-circle length. */
	g->top_flat = g->closed ? half_width - top_radius : 0;
	g->top_arc = g->closed ? top_radius * 1608 / 1024 : 0;
	g->bottom_arc = bottom_radius * 1608 / 1024;
	g->half_length = g->top_flat + g->top_arc + g->side_length +
			 g->bottom_arc + half_width - bottom_radius;
}

/*
 * Coordinates are in native scanout pixels. An open notch starts above the
 * visible scanout, keeping its top edge and glow outside the framebuffer.
 * For a cropped scanout, only the top strip below the aperture is visible.
 */
static inline bool
dcp_privacy_layout(int width, int height, int scanout_y, int notch_rows,
		   const struct dcp_privacy_rect *cutout, struct dcp_privacy_layout *g)
{
	int left, top, right, bottom;
	const int margin = DCP_PRIVACY_MARGIN;

	if (width < DCP_PRIVACY_MIN_SURFACE || height < DCP_PRIVACY_MIN_SURFACE ||
	    width > 16384 || height > 16384 ||
	    notch_rows < 0 || notch_rows >= height || scanout_y < 0 ||
	    (scanout_y && scanout_y != notch_rows))
		return false;

	if (cutout) {
		if (cutout->width <= 0 || cutout->height <= 0 ||
		    cutout->width > DCP_PRIVACY_MAX_WIDTH ||
		    cutout->height > DCP_PRIVACY_MAX_HEIGHT ||
		    cutout->x < 0 || cutout->x >= width || cutout->y < 0 ||
		    cutout->y >= notch_rows || cutout->width > width - cutout->x ||
		    cutout->height > notch_rows - cutout->y ||
		    cutout->top_radius < 0 || cutout->bottom_radius < 0 ||
		    cutout->top_radius > cutout->width / 2 ||
		    cutout->bottom_radius > cutout->width / 2 ||
		    cutout->top_radius > cutout->height ||
		    cutout->bottom_radius > cutout->height - cutout->top_radius ||
		    (!cutout->y && cutout->top_radius))
			return false;
		*g = (struct dcp_privacy_layout){ .aperture = *cutout, .bar = scanout_y != 0 };
	} else {
		int bar_width = width < DCP_PRIVACY_BAR_WIDTH ? width : DCP_PRIVACY_BAR_WIDTH;

		*g = (struct dcp_privacy_layout){
			.aperture = { .x = (width - bar_width) / 2, .width = bar_width },
			.bar = true,
		};
	}

	if (g->bar) {
		g->aperture.y = scanout_y ? 0 : notch_rows;
		g->aperture.height = 0;
	} else if (!g->aperture.y) {
		g->aperture.y -= margin;
		g->aperture.height += margin;
	} else {
		g->closed = true;
	}

	left = g->aperture.x - (g->bar ? 0 : margin);
	if (left < 0)
		left = 0;
	top = g->aperture.y - (g->bar ? 0 : margin);
	if (top < 0)
		top = 0;
	right = g->aperture.x + g->aperture.width;
	if (!g->bar)
		right += width - right < margin ? width - right : margin;
	bottom = g->aperture.y + g->aperture.height;
	bottom += height - bottom < margin ? height - bottom : margin;

	g->width = right - left;
	g->height = bottom - top;
	if (g->width < DCP_PRIVACY_MIN_SURFACE)
		g->width = DCP_PRIVACY_MIN_SURFACE;
	if (g->height < DCP_PRIVACY_MIN_SURFACE)
		g->height = DCP_PRIVACY_MIN_SURFACE;
	if (g->width > DCP_PRIVACY_MAX_WIDTH || g->height > DCP_PRIVACY_MAX_HEIGHT)
		return false;
	g->x = left < width - g->width ? left : width - g->width;
	g->y = top < height - g->height ? top : height - g->height;
	g->aperture.x -= g->x;
	g->aperture.y -= g->y;
	if (!g->bar)
		dcp_privacy_measure_outline(g);
	return true;
}

static inline int dcp_privacy_scale(int value, int limit)
{
	if (value <= 0)
		return 0;
	if (value >= limit)
		return 255;
	return (value * 255 + limit / 2) / limit;
}

static inline unsigned int
dcp_privacy_rgb_mix(unsigned int left, unsigned int right, unsigned int weight)
{
	unsigned int result = 0, shift;

	for (shift = 0; shift < 24; shift += 8) {
		unsigned int a = (left >> shift) & 255;
		unsigned int b = (right >> shift) & 255;

		result |= ((a * (255 - weight) + b * weight + 127) / 255) << shift;
	}
	return result;
}

static inline unsigned int
dcp_privacy_colour(unsigned int mask, int along, int length, bool closed)
{
	unsigned int colours[3], count = 0, seams, i;
	int blend;

	if (mask & DCP_PRIVACY_HQ_MIC)
		colours[count++] = DCP_PRIVACY_RED;
	if (mask & DCP_PRIVACY_RAW_MIC)
		colours[count++] = DCP_PRIVACY_ORANGE;
	if (mask & DCP_PRIVACY_CAMERA)
		colours[count++] = DCP_PRIVACY_GREEN;
	if (!count)
		return 0;
	if (count == 1)
		return colours[0];

	/* Share the transition length across the interior joins and the wrap. */
	seams = closed ? count : count - 1;
	blend = length * DCP_PRIVACY_BLEND_PERCENT / (200 * seams);

	if (closed && (along < blend || along > length - blend)) {
		int distance = along < blend ? along : along - length;

		return dcp_privacy_rgb_mix(colours[count - 1], colours[0],
					   dcp_privacy_scale(distance + blend, 2 * blend));
	}

	for (i = 1; i < count; i++) {
		int split = length * (int)i / (int)count;

		if (along <= split - blend)
			return colours[i - 1];
		if (along < split + blend)
			return dcp_privacy_rgb_mix(colours[i - 1], colours[i],
						   dcp_privacy_scale(along - split + blend, 2 * blend));
	}
	return colours[count - 1];
}

/* The table is atan(i / 16) in units of 1/1024 of a quarter turn. */
static inline int dcp_privacy_arc_offset(int a, int b, int length)
{
	static const unsigned short angle[] = {
		0, 41, 81, 121, 160, 197, 234, 269, 302,
		334, 364, 393, 419, 445, 469, 491, 512,
	};
	unsigned int ratio, index, part, turn;
	int low = a < b ? a : b, high = a > b ? a : b;

	if (!high)
		return 0;
	ratio = low * 16384U / high;
	index = ratio >> 10;
	part = ratio & 1023;
	turn = angle[index];
	if (part)
		turn += (angle[index + 1] - turn) * part / 1024;
	if (a > b)
		turn = 1024 - turn;
	return length * turn / 1024;
}

/* Follow the exposed contour from the left end or top centre. */
static inline int dcp_privacy_outline_position(const struct dcp_privacy_layout *g,
					       int x, int y)
{
	const struct dcp_privacy_rect *r = &g->aperture;
	int unit = DCP_PRIVACY_UNIT, width = r->width * unit;
	int dx = x - r->x * unit, side_end = g->side_start + g->side_length;
	int side_offset = g->top_flat + g->top_arc;
	bool right = dx > width / 2;
	int along;

	if (right)
		dx = width - dx;

	if (g->closed && y < g->side_start) {
		int radius = r->top_radius * unit;

		along = dx >= radius ? width / 2 - dx :
			g->top_flat + dcp_privacy_arc_offset(radius - dx, g->side_start - y,
							    g->top_arc);
	} else if (y <= side_end) {
		along = side_offset + (y > g->side_start ? y - g->side_start : 0);
	} else {
		int radius = r->bottom_radius * unit;

		along = dx >= radius ? g->half_length - (width / 2 - dx) :
			side_offset + g->side_length +
			dcp_privacy_arc_offset(y - side_end, radius - dx, g->bottom_arc);
	}

	return right ? 2 * g->half_length - along : along;
}

/* Signed distance to a rounded rectangle, in sixteenths of a pixel. */
static inline int dcp_privacy_distance(const struct dcp_privacy_rect *r, int x, int y)
{
	const int unit = DCP_PRIVACY_UNIT;
	int left = r->x * unit, top = r->y * unit;
	int w = r->width * unit, h = r->height * unit;
	int dx = x - left, dy = y - top;
	int radius = dy < r->top_radius * unit ? r->top_radius : r->bottom_radius;
	int qx, qy;

	radius *= unit;
	qx = (dx > w - dx ? dx : w - dx) - w + radius;
	if (dy < r->top_radius * unit)
		qy = radius - dy;
	else
		qy = dy - h + radius;
	if (qx <= 0 || qy <= 0)
		return (qx > qy ? qx : qy) - radius;

	return (int)int_sqrt((unsigned long)qx * qx + (unsigned long)qy * qy) - radius;
}

static inline unsigned int
dcp_privacy_pixel(const struct dcp_privacy_layout *g, unsigned int mask,
		  int x, int y, unsigned int intensity, bool premultiplied)
{
	const struct dcp_privacy_rect *r = &g->aperture;
	const int unit = DCP_PRIVACY_UNIT;
	const int line = DCP_PRIVACY_LINE * unit;
	const int outer = (DCP_PRIVACY_LINE + DCP_PRIVACY_GLOW) * unit;
	int sx = x * unit + unit / 2, sy = y * unit + unit / 2;
	int along = sx - r->x * unit, span = r->width * unit;
	int distance, alpha, strength;
	unsigned int rgb;

	if (!(mask & (DCP_PRIVACY_CAMERA | DCP_PRIVACY_HQ_MIC | DCP_PRIVACY_RAW_MIC)))
		return 0;
	if (g->bar) {
		if (along < 0 || along >= span || sy < r->y * unit)
			return 0;
		distance = sy - r->y * unit;
	} else {
		distance = dcp_privacy_distance(r, sx, sy);
	}

	/* The whole interior, line and glow are backed with black. */
	alpha = dcp_privacy_scale(outer + unit - distance, unit);
	if (g->bar) {
		int to_end = along < span - along ? along : span - along;

		alpha = alpha * dcp_privacy_scale(to_end, DCP_PRIVACY_TAPER * unit) / 255;
	}
	if (!alpha)
		return 0;

	if (distance < line)
		strength = dcp_privacy_scale(distance + unit / 2, unit);
	else {
		int fade = dcp_privacy_scale(outer - distance, outer - line);

		strength = (fade * fade + 127) / 255;
	}
	/* Dim the light without exposing text through the backing. */
	strength = (strength * intensity + 127) / 255;
	if (premultiplied)
		strength = (strength * alpha + 127) / 255;
	if (!strength)
		return (unsigned int)alpha << 24;
	if (!g->bar && (mask & (mask - 1))) {
		along = dcp_privacy_outline_position(g, sx, sy);
		span = 2 * g->half_length;
	}
	rgb = dcp_privacy_colour(mask, along, span, g->closed);
	return (unsigned int)alpha << 24 | dcp_privacy_rgb_mix(0, rgb, strength);
}

#endif /* APPLE_DCP_PRIVACY_RENDER_H */
