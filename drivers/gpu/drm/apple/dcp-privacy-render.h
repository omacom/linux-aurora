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
/* A crisp line with a one-pixel antialiased edge, no halo (Ryan 2026-12-10). */
#define DCP_PRIVACY_MARGIN		(DCP_PRIVACY_LINE + 1)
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
 * visible scanout, keeping its top edge outside the framebuffer.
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
	int sx = x * unit + unit / 2, sy = y * unit + unit / 2;
	int along = sx - r->x * unit, span = r->width * unit;
	int distance, alpha, strength, alpha_edge;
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

	/* The interior and the line are backed with black; nothing lies beyond the line. */
	alpha = dcp_privacy_scale(line + unit - distance, unit);
	if (g->bar) {
		int to_end = along < span - along ? along : span - along;

		alpha = alpha * dcp_privacy_scale(to_end, DCP_PRIVACY_TAPER * unit) / 255;
	}
	if (!alpha)
		return 0;

	/* Full strength across the line, antialiased one pixel at each edge. */
	strength = dcp_privacy_scale(distance + unit / 2, unit);
	alpha_edge = dcp_privacy_scale(line + unit / 2 - distance, unit);
	if (alpha_edge < strength)
		strength = alpha_edge;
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

/*
 * The dot (style dot, default next to a notch; Ryan 2026-12-09): one static
 * filled circle, 6 pt across, 8 pt right of the notch, centred in the top
 * bar. One source: solid. Two: left and right halves, a microphone left and
 * the camera right (both microphones: main left, low-power right). Three:
 * thirds of a conic from -20 degrees, main mic 0-80, low-power 120-200,
 * camera 240-320, blending between them. Colours meet in a soft band of 20 %
 * of the diameter. No glow, no backing, no outline.
 */
#define DCP_PRIVACY_DOT_PT		6
#define DCP_PRIVACY_DOT_GAP_PT		5
#define DCP_PRIVACY_DOT_BLEND_PERCENT	20
/* Pixels per point: 1 at about 110 ppi, 2 on the 2x panels (220-254 ppi). */
#define DCP_PRIVACY_PPI_PER_SCALE	110

struct dcp_privacy_dot {
	/* The image, in native scanout pixels. */
	int x, y, width, height;
	/* Centre and radius inside the image, in DCP_PRIVACY_UNIT. */
	int cx, cy, radius;
};

/* Panel pixels per point, from the panel's width in pixels and in millimetres. */
static inline int dcp_privacy_dot_scale(int width, int width_mm)
{
	int ppi, scale;

	if (width_mm <= 0)
		return 2;
	ppi = width * 254 / (width_mm * 10);
	scale = (ppi + DCP_PRIVACY_PPI_PER_SCALE / 2) / DCP_PRIVACY_PPI_PER_SCALE;
	return scale < 1 ? 1 : scale > 4 ? 4 : scale;
}

#define DCP_PRIVACY_DOT_EDGE_PT		2
#define DCP_PRIVACY_DOT_BAR_PT		32

static inline int dcp_privacy_clamp(int v, int lo, int hi)
{
	return v < lo ? lo : v > hi ? hi : v;
}

/*
 * Lay the dot out next to @cutout (notch or PROLED pill, native scanout
 * pixels, top bar @notch_rows tall) or centred in the top bar when @cutout
 * is NULL (basic panel or cropped scanout), moved by the desktop's hint
 * (@dx_pt, @dy_pt points). The hint is clamped: the dot stays wholly inside
 * the top bar, clear of any cutout and 2 pt from the panel's sides; a hint
 * into a cutout puts it beside the cutout on the nearer side. False when it
 * does not fit at all.
 */
static inline bool dcp_privacy_dot_layout(int width, int height, int notch_rows, int scale,
					  const struct dcp_privacy_rect *cutout,
					  int dx_pt, int dy_pt, struct dcp_privacy_dot *d)
{
	const int unit = DCP_PRIVACY_UNIT;
	int diameter, gap, bar, r, edge, min_cx, max_cx, cx, cy, left, top;

	if (scale < 1 || width < DCP_PRIVACY_MIN_SURFACE ||
	    height < DCP_PRIVACY_MIN_SURFACE || width > 16384 || height > 16384)
		return false;
	diameter = DCP_PRIVACY_DOT_PT * scale;
	gap = DCP_PRIVACY_DOT_GAP_PT * scale;
	if (diameter < 2)
		return false;
	r = diameter * unit / 2;
	edge = DCP_PRIVACY_DOT_EDGE_PT * scale * unit;
	min_cx = edge + r;
	max_cx = width * unit - edge - r;
	if (min_cx > max_cx)
		return false;
	if (cutout) {
		int cutout_bottom;

		if (cutout->width <= 0 || cutout->height <= 0 ||
		    cutout->x < 0 || cutout->y < 0 ||
		    cutout->x > width - cutout->width ||
		    cutout->y > height - cutout->height)
			return false;
		cutout_bottom = cutout->y + cutout->height;
		bar = notch_rows >= cutout_bottom ? notch_rows : cutout_bottom;
		if (bar > height || bar < diameter)
			return false;
		/* Centre in units, on the panel: right of the cutout, vertically centred. */
		cx = (cutout->x + cutout->width + gap) * unit + r + dx_pt * scale * unit;
		cy = (cutout->y ? (cutout->y * 2 + cutout->height) * unit / 2 : bar * unit / 2) +
		     dy_pt * scale * unit;
	} else {
		bar = notch_rows > 0 ? notch_rows : DCP_PRIVACY_DOT_BAR_PT * scale;
		if (bar > height)
			bar = height;
		if (bar < diameter)
			return false;
		/* No visible cutout: centred at the top of the panel, under the camera. */
		cx = width * unit / 2 + dx_pt * scale * unit;
		cy = bar * unit / 2 + dy_pt * scale * unit;
	}
	cy = dcp_privacy_clamp(cy, r, bar * unit - r);
	cx = dcp_privacy_clamp(cx, min_cx, max_cx);
	/* Never over a cutout: beside it, on the nearer side that has room. */
	if (cutout) {
		int lo = cutout->x * unit - r;
		int hi = (cutout->x + cutout->width) * unit + r;

		if (cx > lo && cx < hi) {
			bool left_side = cx - lo < hi - cx;

			if (left_side && lo < min_cx)
				left_side = false;
			if (!left_side && hi > max_cx)
				left_side = true;
			cx = left_side ? lo : hi;
			if (cx < min_cx || cx > max_cx)
				return false;
		}
	}
	/* One pixel of edge on each side, for the anti-aliased rim. */
	left = cx / unit - diameter / 2 - 1;
	top = cy / unit - diameter / 2 - 1;
	*d = (struct dcp_privacy_dot){
		.width = diameter + 2,
		.height = diameter + 2,
		.radius = diameter * unit / 2,
	};
	if (d->width < DCP_PRIVACY_MIN_SURFACE)
		d->width = DCP_PRIVACY_MIN_SURFACE;
	if (d->height < DCP_PRIVACY_MIN_SURFACE)
		d->height = DCP_PRIVACY_MIN_SURFACE;
	/* The image keeps its minimum size and stays on the panel; the dot sits in it. */
	left = dcp_privacy_clamp(left, 0, width - d->width);
	top = dcp_privacy_clamp(top, 0, height - d->height);
	d->x = left;
	d->y = top;
	d->cx = cx - left * unit;
	d->cy = cy - top * unit;
	return true;
}

/*
 * Visible bounding rectangle of @d in native scanout pixels, excluding any
 * DCP_PRIVACY_MIN_SURFACE transparent padding.
 */
static inline void dcp_privacy_dot_bounds(const struct dcp_privacy_dot *d,
					  int *x, int *y, int *w, int *h)
{
	int unit = DCP_PRIVACY_UNIT;
	int x0 = d->x + (d->cx - d->radius) / unit - 1;
	int y0 = d->y + (d->cy - d->radius) / unit - 1;
	int x1 = d->x + (d->cx + d->radius + unit - 1) / unit + 1;
	int y1 = d->y + (d->cy + d->radius + unit - 1) / unit + 1;

	if (x0 < d->x)
		x0 = d->x;
	if (y0 < d->y)
		y0 = d->y;
	if (x1 > d->x + d->width)
		x1 = d->x + d->width;
	if (y1 > d->y + d->height)
		y1 = d->y + d->height;
	*x = x0;
	*y = y0;
	*w = x1 - x0;
	*h = y1 - y0;
}

/*
 * atan2 in degrees (0-359), measured clockwise from straight up: the angle of
 * a CSS conic gradient. Integer only, within about 0.1 degree.
 */
static inline int dcp_privacy_conic_angle(int dx, int dy)
{
	/* Clockwise from up: x to the right, y up. */
	long long x = dy < 0 ? -(long long)dy : dy, y = dx < 0 ? -(long long)dx : dx;
	long long z, a;
	bool swap = y > x;
	int deg;

	if (!dx && !dy)
		return 0;
	/* z = min/max in Q14; atan(z) ~ 45z - z(z-1)(14.02 + 3.79z) degrees. */
	z = swap ? (x << 14) / y : (y << 14) / x;
	a = 45 * z - ((z * (z - (1 << 14))) >> 14) * (14020 + (3790 * z >> 14)) / 1000;
	deg = (int)((a + (1 << 13)) >> 14);
	if (swap)
		deg = 90 - deg;
	/* deg is the angle off the vertical axis, 0-90, towards the right. */
	if (dy > 0)
		deg = 180 - deg;	/* lower half */
	if (dx < 0)
		deg = 360 - deg;	/* left half */
	return deg % 360;
}

static inline unsigned int dcp_privacy_dot_colour(const struct dcp_privacy_dot *d,
						   unsigned int mask, int sx, int sy)
{
	unsigned int count = !!(mask & DCP_PRIVACY_CAMERA) + !!(mask & DCP_PRIVACY_HQ_MIC) +
			     !!(mask & DCP_PRIVACY_RAW_MIC);
	int band = 2 * d->radius * DCP_PRIVACY_DOT_BLEND_PERCENT / 100;

	if (count == 1)
		return mask & DCP_PRIVACY_CAMERA ? DCP_PRIVACY_GREEN :
		       mask & DCP_PRIVACY_HQ_MIC ? DCP_PRIVACY_RED : DCP_PRIVACY_ORANGE;
	if (count == 2) {
		unsigned int left, right;

		if (mask & DCP_PRIVACY_CAMERA) {
			left = mask & DCP_PRIVACY_HQ_MIC ? DCP_PRIVACY_RED : DCP_PRIVACY_ORANGE;
			right = DCP_PRIVACY_GREEN;
		} else {
			left = DCP_PRIVACY_RED;
			right = DCP_PRIVACY_ORANGE;
		}
		return dcp_privacy_rgb_mix(left, right,
					   dcp_privacy_scale(sx - d->cx + band / 2, band));
	}
	/* Three: the conic, from -20 degrees. */
	{
		static const struct { int from, to; unsigned int a, b; } stops[] = {
			{ 0, 80, DCP_PRIVACY_RED, DCP_PRIVACY_RED },
			{ 80, 120, DCP_PRIVACY_RED, DCP_PRIVACY_ORANGE },
			{ 120, 200, DCP_PRIVACY_ORANGE, DCP_PRIVACY_ORANGE },
			{ 200, 240, DCP_PRIVACY_ORANGE, DCP_PRIVACY_GREEN },
			{ 240, 320, DCP_PRIVACY_GREEN, DCP_PRIVACY_GREEN },
			{ 320, 360, DCP_PRIVACY_GREEN, DCP_PRIVACY_RED },
		};
		int angle = (dcp_privacy_conic_angle(sx - d->cx, sy - d->cy) + 20) % 360;
		unsigned int i;

		for (i = 0; i < 6; i++)
			if (angle < stops[i].to)
				return dcp_privacy_rgb_mix(stops[i].a, stops[i].b,
							   dcp_privacy_scale(angle - stops[i].from,
									     stops[i].to - stops[i].from));
		return DCP_PRIVACY_RED;
	}
}

static inline unsigned int dcp_privacy_dot_pixel(const struct dcp_privacy_dot *d,
						  unsigned int mask, int x, int y,
						  bool premultiplied)
{
	const int unit = DCP_PRIVACY_UNIT;
	int sx = x * unit + unit / 2, sy = y * unit + unit / 2;
	long long dx = sx - d->cx, dy = sy - d->cy;
	int distance, alpha;
	unsigned int rgb;

	if (!(mask & (DCP_PRIVACY_CAMERA | DCP_PRIVACY_HQ_MIC | DCP_PRIVACY_RAW_MIC)))
		return 0;
	distance = (int)int_sqrt((unsigned long)(dx * dx + dy * dy));
	alpha = dcp_privacy_scale(d->radius - distance + unit / 2, unit);
	if (!alpha)
		return 0;
	rgb = dcp_privacy_dot_colour(d, mask, sx, sy);
	if (premultiplied)
		rgb = dcp_privacy_rgb_mix(0, rgb, alpha);
	return (unsigned int)alpha << 24 | rgb;
}

static inline unsigned int dcp_privacy_luma(unsigned int r, unsigned int g,
					    unsigned int b)
{
	return (54 * r + 183 * g + 19 * b) >> 8;
}

/*
 * The CRTC colour matrix (and on desktop firmware the gamma table) apply
 * after blending, so they reach the indicator's slot too. Whether @rgb is
 * still visible through them: its luma keeps a quarter of what it had and
 * at least an eighth of full scale. @ctm is DRM's S31.32 sign-magnitude
 * matrix (NULL: identity); @lut holds @lut_len entries of 16-bit red, green,
 * blue at @lut_stride u16s apart (NULL: none).
 */
static inline bool dcp_privacy_colour_survives(unsigned int rgb, const u64 *ctm,
					       const u16 *lut, unsigned int lut_len,
					       unsigned int lut_stride)
{
	unsigned int in[3] = { (rgb >> 16) & 0xff, (rgb >> 8) & 0xff, rgb & 0xff };
	unsigned int out[3], c, k;

	for (c = 0; c < 3; c++) {
		s64 sum = 0;

		for (k = 0; k < 3 && ctm; k++) {
			u64 m = ctm[c * 3 + k];
			u64 mag = m & ~(1ULL << 63);
			s64 term;

			/* Anything past 256.0 saturates the channel anyway. */
			if (mag > (1ULL << 40))
				mag = 1ULL << 40;
			term = (s64)((mag * in[k]) >> 32);
			sum += (m >> 63) ? -term : term;
		}
		if (!ctm)
			sum = in[c];
		out[c] = sum < 0 ? 0 : sum > 255 ? 255 : (unsigned int)sum;
		if (lut && lut_len)
			out[c] = lut[(out[c] * (lut_len - 1) + 127) / 255 * lut_stride + c] >> 8;
	}
	c = dcp_privacy_luma(out[0], out[1], out[2]);
	return c * 4 >= dcp_privacy_luma(in[0], in[1], in[2]) && c >= 32;
}

/* Every colour the indicator for @mask uses survives the CRTC colour stages. */
static inline bool dcp_privacy_mask_survives(unsigned int mask, const u64 *ctm,
					     const u16 *lut, unsigned int lut_len,
					     unsigned int lut_stride)
{
	static const struct { unsigned int bit, rgb; } colours[] = {
		{ DCP_PRIVACY_CAMERA, DCP_PRIVACY_GREEN },
		{ DCP_PRIVACY_HQ_MIC, DCP_PRIVACY_RED },
		{ DCP_PRIVACY_RAW_MIC, DCP_PRIVACY_ORANGE },
	};
	unsigned int i;

	for (i = 0; i < 3; i++)
		if ((mask & colours[i].bit) &&
		    !dcp_privacy_colour_survives(colours[i].rgb, ctm, lut,
						 lut_len, lut_stride))
			return false;
	return true;
}

#endif /* APPLE_DCP_PRIVACY_RENDER_H */
