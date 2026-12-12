// SPDX-License-Identifier: GPL-2.0
/*
 * Apple MTP touch-screen (kiwi) interface.
 *
 * The kiwi interface of the dockchannel MTP carries its touches as a raw
 * report pipe. No other HID driver may claim it: the Apple wildcard entries of
 * hid-apple and hid-magicmouse make hid-generic stand off from every
 * BUS_HOST Apple device, and both reject the interface in probe. This driver
 * claims it by name, keeps the pipe on hidraw, and registers a direct
 * multi-touch input device. The interface is started (firmware, reset) when
 * the first user opens hidraw or the input device.
 *
 * The 29-byte descriptor declares one opaque Digitizer/TouchScreen input blob
 * (16384 bits), so the finger layout is not described by HID. Observed layout
 * of the 17861-byte report (see the pull request description):
 *
 *   0..60     header. Byte 0 is 0x5a, bytes 1..6 are 01 02 00 20 18 00,
 *             bytes 7..10 are a u32 LE microsecond timer (8333 us per frame)
 *   61..8916  54 rows x 82 columns of u16 LE raw capacitance, row major,
 *             row 0 at the bottom edge of the panel,
 *             idle level about 2500 (noise about 25 to 50 counts). A finger
 *             lowers the cells under it by 600..1300 counts. One cell is
 *             about 36.9 px on the 3024x1986 panel in both directions.
 *   8917..    further sections that are not decoded yet
 *
 * Every 2 s four whole-image shifts arrive (about +658, +902, -445 and -126
 * counts), each between two ordinary frames. A few cells on the top edge
 * (rows 52 and 53, columns 0, 41 and 81) move by 260 to 880 counts more than
 * the rest in each of them. Frames shifted by more than 64 counts are skipped
 * and a per-row mean is removed from the rest. The raw image has no
 * baseline, so the driver keeps one per cell, picks local maxima of
 * (baseline - raw), and centroids 3x3.
 *
 * The sensor covers the whole panel, notch rows included, and so do the ABS
 * ranges. While the display hides the notch rows the picture is shorter
 * than the panel, and a compositor maps the whole ABS range onto it: the
 * driver then maps the panel below the notch onto the whole range
 * (panel-notch.h). A contact in the notch band is not reported until it
 * first reaches the picture (an edge swipe then starts at its top edge);
 * once reported, a contact that slides into the band stays on the top edge.
 * When the geometry changes, every contact lifts and touches down again
 * under the new one.
 */

#include <linux/debugfs.h>
#include <linux/hid.h>
#include <linux/spinlock.h>
#include <linux/input/mt.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/soc/apple/panel-notch.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
#include <kunit/static_stub.h>
#endif

#include "hid-ids.h"

#define KIWI_HDR_LEN		61
#define KIWI_COLS		82
#define KIWI_ROWS		54
#define KIWI_CELLS		(KIWI_COLS * KIWI_ROWS)
#define KIWI_FRAME_SIZE		17861
#define KIWI_MAGIC		0x5a
#define KIWI_MAX_SLOTS		10
#define KIWI_FP			256
/* counts: reference frames shift the mean by 137 to 899, idle frames by under 10 */
#define KIWI_GLITCH		64
/* counts: two ordinary frames differ less than this in every cell */
#define KIWI_SAME		200
/* skipped frames in a row before the baseline is retaken */
#define KIWI_GLITCH_MAX		10
/* mismatched hot-map frames in a row before cand_hot is recaptured */
#define KIWI_HOT_RESYNC		12
#define KIWI_MISS_MAX		2
/* the static periphery outliers all live inside this ring */
#define KIWI_GATE_RING		3
#define KIWI_MATCH_D2		(4 * KIWI_FP * 4 * KIWI_FP)

/* counts below baseline that make a touch */
#define KIWI_THRESHOLD		250
/* 45 s at 120 Hz: a static contact past this is a phantom */
#define KIWI_HOLD_FRAMES	5400
/* shortcut: 6 cells from the drop, raise if a wider blob re-arms past the mark */
#define KIWI_SUP_REACH		6
/* 2 s of quiet before a hold-dropped region re-arms: the breather's fp dips
 * under the mask for a few frames at a time, a real lift stays quiet far
 * longer
 */
#define KIWI_LIFT_FRAMES	240
/* 1 s: a contact this old whose level never breathed is a phantom */
#define KIWI_STATIC_FRAMES	120
/* counts: real signal breathes far more (measured 854 on a real touch) */
#define KIWI_STILL_COUNTS	40
/* per-row mean shift that marks a whole-image reference frame */
#define KIWI_ROW_SHIFT		64

struct kiwi_contact {
	bool on;
	int miss;
	int x, y;	/* 1/KIWI_FP cell, centre of cell 0 is KIWI_FP / 2 */
	int size;
	int major, minor;	/* ellipse axes, 1/KIWI_FP cell */
	int orient;		/* major axis, degrees clockwise from the panel's vertical */
	int pressure;		/* summed signal of the blob, counts */
	u32 born;	/* accepted-frame stamp of the first sight of this blob */
	int bx, by;	/* birth position: net drift past a cell over a sane hold = phantom */
	s16 b_sig;	/* signal at the birth cell when born: flatness marks a stuck cell */
	bool lively;	/* the birth-cell signal moved more than KIWI_STILL_COUNTS */
	bool shown;	/* has reached the picture (panel-notch.h): reported */
};

struct kiwi {
	struct input_dev *input;
	int size_x, size_y;
	int res_x, res_y;
	u32 notch_band;	/* ABS_Y positions hidden above the picture, 0: none */
	spinlock_t lock;	/* serialises kiwi_raw_event() against kiwi_input_open() */
	bool input_ready;	/* protected by lock: input device is registered */
	bool have_base;
	int rowmean[KIWI_ROWS];	/* per-row mean of the last frame, pre-removal */
	u8 cand_hot[(KIWI_CELLS + 7) / 8];	/* hot-cell map of the baseline candidate */
	bool have_hot;
	u64 drop_hold, drop_still;	/* per-rule drop counters, debugfs */
	u64 skip_frames, base_retakes;	/* frame gate counters, debugfs */
	u64 rx_reports, rx_bad;		/* raw HID report counters, debugfs */
	u64 input_frames, hot_resyncs;	/* emitted frames and hot-map resyncs, debugfs */
	struct dentry *dbg;
	int bad;
	int hot_miss;		/* consecutive hot-map mismatches during retake */
	int agree;		/* agreeing pairs chained toward a baseline */
	u32 now;		/* accepted-frame counter, for the hold rule */
	bool sup;
	s16 sup_r, sup_c;	/* cell of the last hold-dropped phantom: re-arm guard */
	/* every drop masks the blob extent (2): a neighbour cell must not re-arm */
	u8 sup_rad;
	/* hold-dropped extents: every hold drop marks its blob; the map lifts
	 * only on a sustained quiet run
	 */
	u8 sup_map[(KIWI_CELLS + 7) / 8];
	bool sup_map_on;
	u16 sup_map_clear;
	bool had;		/* a contact just ended here: its hold time carries over */
	/* the last end was a stillness drop: a carry must not inherit lively */
	bool last_still;
	s16 last_r, last_c;
	u32 last_born;
	int last_bx, last_by;
	s16 last_bsig;
	u32 last_end;	/* frame of the last contact end: carry only across a miss-length gap */
	u8 cand[2 * KIWI_CELLS];	/* baseline candidate: raw frame, little endian */
	int cand_age;
	s16 sig[KIWI_CELLS];	/* baseline minus raw, positive under a finger */
	s32 base[KIWI_CELLS];
	s32 fp[KIWI_CELLS];
	struct kiwi_contact cont[KIWI_MAX_SLOTS];
};

static bool kiwi_match(struct hid_device *hdev, bool ignore_special_drivers)
{
	return hdev->bus == BUS_HOST && !strcmp(hdev->name, "Apple MTP kiwi");
}

/*
 * The chip sends four reference frames in every 2 s cycle, each between two
 * ordinary frames. They differ from the ordinary frames and from each other, so
 * a frame is a baseline only if the frame two later matches it.
 */
/* Mark cells that lift more than a touch threshold off their row mean. The
 * panel's static periphery outliers land in this set on every frame, so a
 * frame is a baseline candidate only when its hot set matches the first one:
 * a live touch adds hot cells, static texture does not.
 */
static void kiwi_hot_set(const u8 *cells, u8 *hot)
{
	int r, c, i;

	memset(hot, 0, (KIWI_CELLS + 7) / 8);
	for (r = 0; r < KIWI_ROWS; r++) {
		s64 row = 0;
		int mean;

		for (c = 0; c < KIWI_COLS; c++)
			row += get_unaligned_le16(cells + 2 * (r * KIWI_COLS + c));
		mean = (int)div_s64(row, KIWI_COLS);
		for (c = 0; c < KIWI_COLS; c++) {
			i = r * KIWI_COLS + c;
			if (abs((int)get_unaligned_le16(cells + 2 * i) - mean) > KIWI_THRESHOLD)
				hot[i / 8] |= (u8)(1 << (i % 8));
		}
	}
}

static void kiwi_drop_base(struct kiwi *k)
{
	k->have_base = false;
	k->bad = 0;
	k->cand_age = 0;
	k->agree = 0;
	k->hot_miss = 0;
	k->base_retakes++;
}

static void kiwi_take_base(struct kiwi *k, const u8 *data)
{
	const u8 *cells = data + KIWI_HDR_LEN;
	int i, r;

	if (!k->have_hot) {
		kiwi_hot_set(cells, k->cand_hot);
		k->have_hot = true;
		k->hot_miss = 0;
	} else {
		u8 hot[(KIWI_CELLS + 7) / 8];

		kiwi_hot_set(cells, hot);
		if (memcmp(hot, k->cand_hot, sizeof(hot)) != 0) {
			if (++k->hot_miss < KIWI_HOT_RESYNC)
				return;	/* wait briefly for a transient touch or reference frame */
			/*
			 * The panel's static outlier set drifted or cand_hot latched a
			 * touch/reference frame: recapture from the current panel.
			 * Interior hot cells still bake at the row's quiet level below.
			 */
			memcpy(k->cand_hot, hot, sizeof(k->cand_hot));
			k->hot_miss = 0;
			k->cand_age = 0;
			k->agree = 0;
			k->hot_resyncs++;
		} else {
			k->hot_miss = 0;
		}
	}
	if (k->cand_age == 0) {
		memcpy(k->cand, cells, sizeof(k->cand));
		k->cand_age = 1;
		return;
	}
	if (k->cand_age == 1) {
		k->cand_age = 2;
		return;
	}
	k->cand_age = 0;
	for (i = 0; i < KIWI_CELLS; i++)
		if (abs(get_unaligned_le16(cells + 2 * i) -
			get_unaligned_le16(k->cand + 2 * i)) > KIWI_SAME) {
			k->agree = 0;	/* a broken chain restarts from the first pair */
			return;
		}
	if (++k->agree < 2) {	/* baseline only from agreeing frames: two pairs in a row */
		memcpy(k->cand, cells, sizeof(k->cand));
		k->cand_age = 1;
		return;
	}
	k->agree = 0;
	/* Bake every cell from its raw value, except interior hot cells: the
	 * panel's static periphery outliers are hot in every frame and must bake,
	 * but a finger resting on the glass at open is also hot, and baking it
	 * would eat a real touch for the whole session. Interior hot cells bake
	 * at their row's quiet level instead, so they read as a touch from the
	 * first frame; a dead-still interior block is then bounded by the static
	 * rule like any other flat phantom.
	 */
	for (r = 0; r < KIWI_ROWS; r++) {
		s64 quiet = 0;
		int qn = 0, c, i2;

		for (c = 0; c < KIWI_COLS; c++) {
			i2 = r * KIWI_COLS + c;
			if (!(k->cand_hot[i2 / 8] & (u8)(1 << (i2 % 8)))) {
				quiet += get_unaligned_le16(cells + 2 * i2);
				qn++;
			}
		}
		if (qn)
			quiet = div_s64(quiet, qn);
		for (c = 0; c < KIWI_COLS; c++) {
			i2 = r * KIWI_COLS + c;
			if ((k->cand_hot[i2 / 8] & (u8)(1 << (i2 % 8))) &&
			    c >= KIWI_GATE_RING && c < KIWI_COLS - KIWI_GATE_RING &&
			    r >= KIWI_GATE_RING && r < KIWI_ROWS - KIWI_GATE_RING)
				k->base[i2] = (s32)quiet << 8;
			else
				k->base[i2] = get_unaligned_le16(cells + 2 * i2) << 8;
		}
	}
	k->have_base = true;
	k->bad = 0;
	k->hot_miss = 0;
}

/*
 * Fixed point: base and fp are in 1/256 count. fp is baseline minus raw with the
 * frame-wide shift removed, positive under a finger.
 * Returns false for a frame that must be skipped: no baseline yet, or one of the
 * four reference frames of the 2 s cycle. None may reach the baseline or the
 * peak search: a baseline taken from the -126 frame, or a -126 frame passed
 * through, turns the top edge cells into a held touch.
 */
/*
 * The common-mode shift of n cells (stride apart), in the 1/256 counts of fp[]:
 * a mean that leaves out the cells a touch moved. A plain mean is pulled by a
 * finger's own signal (several cells hundreds of counts deep), which made a
 * held touch look like a whole-image reference shift: its frames were skipped
 * and the baseline retaken with the finger in it. Cells more than a touch
 * threshold from the first-pass mean are left out of the second pass, so a
 * true reference shift (every cell moves) still shows in full.
 */
static s32 kiwi_common(const s32 *fp, int n, int stride)
{
	s64 sum = 0, sum2 = 0;
	s32 m0;
	int i, kept = 0;

	for (i = 0; i < n; i++)
		sum += fp[i * stride];
	m0 = div_s64(sum, n);
	for (i = 0; i < n; i++) {
		s32 v = fp[i * stride];

		if (abs(v - m0) < (KIWI_THRESHOLD << 8)) {
			sum2 += v;
			kept++;
		}
	}
	return kept > n / 2 ? div_s64(sum2, kept) : m0;
}

static bool kiwi_load(struct kiwi *k, const u8 *data)
{
	s32 common;
	int rowmax;
	int i, r, c;

	if (!k->have_base) {
		kiwi_take_base(k, data);
		return false;
	}
	for (i = 0; i < KIWI_CELLS; i++)
		k->fp[i] = k->base[i] - (get_unaligned_le16(data + KIWI_HDR_LEN + 2 * i) << 8);
	common = kiwi_common(k->fp, KIWI_CELLS, 1);
	if (abs(common >> 8) > KIWI_GLITCH) {
		k->skip_frames++;
		if (++k->bad >= KIWI_GLITCH_MAX)
			kiwi_drop_base(k);
		return false;
	}
	/* the shift differs a little from row to row, so remove it per row */
	rowmax = 0;
	for (r = 0; r < KIWI_ROWS; r++) {
		common = kiwi_common(&k->fp[r * KIWI_COLS], KIWI_COLS, 1);
		k->rowmean[r] = (int)common;
		if (abs(common >> 8) > rowmax)
			rowmax = abs(common >> 8);
		for (c = 0; c < KIWI_COLS; c++) {
			i = r * KIWI_COLS + c;
			k->fp[i] -= common;
			k->sig[i] = clamp(k->fp[i] >> 8, -32768, 32767);
		}
	}
	if (rowmax > KIWI_ROW_SHIFT) {
		/* a frame we cannot trust for contacts. A touch also leaves its rows
		 * a few tens of counts off (the slow adapt integrates the touch's row
		 * pressure); if skipped frames never healed, a lift would strand the
		 * row above the skip bound and blind the next touch. Heal mildly
		 * shifted rows here; true reference frames (hundreds of counts) and
		 * hot rows stay untouched.
		 */
		for (r = 0; r < KIWI_ROWS; r++) {
			int step, rr, cc, worst = 0;

			if (abs(k->rowmean[r] >> 8) > KIWI_ROW_SHIFT + 32)
				continue;
			/* heal only rows with no touch-strength cell: a lit blob is the
			 * very pressure that drifted the row, and healing under it just
			 * chases the blob
			 */
			for (rr = 0; rr < KIWI_COLS; rr++) {
				cc = k->sig[r * KIWI_COLS + rr];
				if (cc < 0)
					cc = -cc;
				if (cc > worst)
					worst = cc;
			}
			if (worst > KIWI_THRESHOLD)
				continue;
			step = k->rowmean[r] >> 10;
			for (c = 0; c < KIWI_COLS; c++)
				k->base[r * KIWI_COLS + c] -= step;
		}
		k->skip_frames++;
		if (++k->bad >= KIWI_GLITCH_MAX)
			kiwi_drop_base(k);
		return false;
	}
	k->bad = 0;
	return true;
}

/* Track the baseline: fast up when a finger left, slow drift otherwise.
 * Rows with a touch-strength cell never adapt: their idle cells would chase
 * the touch's row pressure and strand the row when the touch lifts.
 */
static void kiwi_adapt(struct kiwi *k)
{
	bool touched[KIWI_ROWS];
	int i, r, c;

	for (r = 0; r < KIWI_ROWS; r++) {
		touched[r] = false;
		for (c = 0; c < KIWI_COLS; c++)
			if (abs(k->sig[r * KIWI_COLS + c]) > KIWI_THRESHOLD / 2) {
				touched[r] = true;
				break;
			}
	}
	for (i = 0; i < KIWI_CELLS; i++) {
		int s = k->sig[i];

		if (touched[i / KIWI_COLS])
			continue;
		if (s < -100)
			k->base[i] -= k->fp[i] >> 3;
		else if (s < 100)
			k->base[i] -= k->fp[i] >> 10;
	}
}

static bool kiwi_is_peak(struct kiwi *k, int r, int c)
{
	int s = k->sig[r * KIWI_COLS + c];
	int dr, dc;

	for (dr = -1; dr <= 1; dr++) {
		for (dc = -1; dc <= 1; dc++) {
			int rr = r + dr, cc = c + dc, n;

			if ((!dr && !dc) || rr < 0 || rr >= KIWI_ROWS || cc < 0 || cc >= KIWI_COLS)
				continue;
			n = k->sig[rr * KIWI_COLS + cc];
			/* earlier in raster order must be strictly lower: one peak per plateau */
			if (((dr < 0) || (!dr && dc < 0)) ? n >= s : n > s)
				return false;
		}
	}
	return true;
}

/* atan2 in degrees (-180..180), integer only: octant reduction and a 17-entry atan(i/16) table */
static int kiwi_atan2_deg(s64 y, s64 x)
{
	static const u16 atan16[17] = {	/* atan(i / 16) in 1/256 degree */
		0, 915, 1824, 2722, 3602, 4461, 5293, 6097, 6869,
		7607, 8312, 8982, 9617, 10219, 10788, 11325, 11520,
	};
	s64 ax = abs(x), ay = abs(y), num, den;
	int deg, idx, frac;

	if (!ax && !ay)
		return 0;
	num = min(ax, ay);
	den = max(ax, ay);
	idx = (int)div64_s64(num * 16 * 256, den);	/* tan * 16, 1/256 steps */
	frac = idx & 255;
	idx >>= 8;
	deg = idx >= 16 ? atan16[16] :
	      atan16[idx] + (((int)atan16[idx + 1] - (int)atan16[idx]) * frac >> 8);
	if (ay > ax)
		deg = 90 * 256 - deg;
	if (x < 0)
		deg = 180 * 256 - deg;
	if (y < 0)
		deg = -deg;
	return deg / 256;
}

static void kiwi_centroid(struct kiwi *k, int r, int c, struct kiwi_contact *out)
{
	s64 w = 0, wx = 0, wy = 0, m = 0, mx = 0, my = 0, mxx = 0, myy = 0, mxy = 0;
	s64 sxx, syy, sxy, half, disc, l1, l2, mdx, mdy;
	int dr, dc, cells = 0;

	/* position: 3x3 centroid on the peak */
	for (dr = -1; dr <= 1; dr++) {
		for (dc = -1; dc <= 1; dc++) {
			int rr = r + dr, cc = c + dc, s;

			if (rr < 0 || rr >= KIWI_ROWS || cc < 0 || cc >= KIWI_COLS)
				continue;
			s = k->sig[rr * KIWI_COLS + cc];
			if (s <= KIWI_THRESHOLD / 4)
				continue;
			w += s;
			wx += (s64)s * cc;
			wy += (s64)s * rr;
			cells++;
		}
	}
	out->x = (int)div64_s64(wx * KIWI_FP, w) + KIWI_FP / 2;
	out->y = (int)div64_s64(wy * KIWI_FP, w) + KIWI_FP / 2;
	out->size = cells;
	out->on = true;
	out->miss = 0;
	out->shown = false;

	/* shape and pressure: weighted second moments over 5x5, cells up to the peak's level */
	for (dr = -2; dr <= 2; dr++) {
		for (dc = -2; dc <= 2; dc++) {
			int rr = r + dr, cc = c + dc, s;

			if (rr < 0 || rr >= KIWI_ROWS || cc < 0 || cc >= KIWI_COLS)
				continue;
			s = k->sig[rr * KIWI_COLS + cc];
			if (s <= KIWI_THRESHOLD / 4 || s > k->sig[r * KIWI_COLS + c])
				continue;
			m += s;
			mx += (s64)s * dc;
			my += (s64)s * dr;
			mxx += (s64)s * dc * dc;
			myy += (s64)s * dr * dr;
			mxy += (s64)s * dc * dr;
		}
	}
	out->pressure = (int)min_t(s64, m, 65535);
	/* covariance in 1/KIWI_FP^2 cell^2, plus the 1/12 cell^2 of a cell's own extent */
	mdx = div64_s64(mx * KIWI_FP, m);
	mdy = div64_s64(my * KIWI_FP, m);
	sxx = div64_s64(mxx * KIWI_FP * KIWI_FP, m) - mdx * mdx + KIWI_FP * KIWI_FP / 12;
	syy = div64_s64(myy * KIWI_FP * KIWI_FP, m) - mdy * mdy + KIWI_FP * KIWI_FP / 12;
	sxy = div64_s64(mxy * KIWI_FP * KIWI_FP, m) - mdx * mdy;
	half = (sxx + syy) / 2;
	disc = int_sqrt64((u64)(((sxx - syy) / 2) * ((sxx - syy) / 2) + sxy * sxy));
	l1 = max_t(s64, half + disc, 0);
	l2 = max_t(s64, half - disc, 0);
	/* axis = 4 sigma (the full width of the blob) */
	out->major = 4 * (int)int_sqrt64(l1);
	out->minor = 4 * (int)int_sqrt64(l2);
	/*
	 * Major axis angle from the sensor's +x (columns), then turned into
	 * degrees clockwise from the panel's vertical: sensor row 0 is the
	 * bottom edge, so screen y runs against the rows.
	 */
	{
		int a = kiwi_atan2_deg(2 * sxy, sxx - syy) / 2;	/* -90..90 from +x, ccw on screen */

		a = 90 - a;	/* clockwise from the screen's vertical, 0..180 */
		if (a > 90)
			a -= 180;
		out->orient = a;
	}
}

static int kiwi_find(struct kiwi *k, const struct kiwi_contact *c, u32 *claimed)
{
	int best = -1, best_d2 = KIWI_MATCH_D2, j;

	for (j = 0; j < KIWI_MAX_SLOTS; j++) {
		int dx = k->cont[j].x - c->x, dy = k->cont[j].y - c->y, d2;

		if (!k->cont[j].on || (*claimed & BIT(j)))
			continue;
		d2 = dx * dx + dy * dy;
		if (d2 < best_d2) {
			best_d2 = d2;
			best = j;
		}
	}
	return best;
}

/* mark the dropped blob: the centroid box, then every still-lit cell that
 * touches it. A box on the centroid leaves the far edge of a wide blob
 * unmarked, and that edge re-arms a frame later. The map is the only clock:
 * it lifts after KIWI_LIFT_FRAMES of quiet, not on a dip and not on a timer.
 */
static bool kiwi_sup_near(const struct kiwi *k, int row, int col)
{
	int a, b;

	for (a = -1; a <= 1; a++)
		for (b = -1; b <= 1; b++) {
			int r2 = row + a, c2 = col + b, i2;

			if (!a && !b)
				continue;
			if (r2 < 0 || r2 >= KIWI_ROWS || c2 < 0 || c2 >= KIWI_COLS)
				continue;
			i2 = r2 * KIWI_COLS + c2;
			if (k->sup_map[i2 / 8] & (u8)(1 << (i2 % 8)))
				return true;
		}
	return false;
}

static void kiwi_sup_mark(struct kiwi *k, int row, int col)
{
	int dr, dc, pass;

	for (dr = -2; dr <= 2; dr++)
		for (dc = -2; dc <= 2; dc++) {
			int rr = row + dr, cc = col + dc, i;

			if (rr < 0 || rr >= KIWI_ROWS || cc < 0 || cc >= KIWI_COLS)
				continue;
			i = rr * KIWI_COLS + cc;
			k->sup_map[i / 8] |= (u8)(1 << (i % 8));
		}
	/* grow into the lit blob, one ring per pass, bounded by KIWI_SUP_REACH */
	for (pass = 0; pass < KIWI_SUP_REACH; pass++)
		for (dr = -KIWI_SUP_REACH; dr <= KIWI_SUP_REACH; dr++)
			for (dc = -KIWI_SUP_REACH; dc <= KIWI_SUP_REACH; dc++) {
				int rr = row + dr, cc = col + dc, i;

				if (rr < 0 || rr >= KIWI_ROWS || cc < 0 || cc >= KIWI_COLS)
					continue;
				i = rr * KIWI_COLS + cc;
				if (k->sup_map[i / 8] & (u8)(1 << (i % 8)))
					continue;
				if (k->sig[i] < KIWI_THRESHOLD / 2)
					continue;
				if (kiwi_sup_near(k, rr, cc))
					k->sup_map[i / 8] |= (u8)(1 << (i % 8));
			}
	k->sup_map_on = true;
	k->sup_map_clear = 0;
}

static void kiwi_report(struct kiwi *k)
{
	struct apple_panel_notch notch = apple_panel_notch_get();
	struct input_dev *input = k->input;
	bool relift = false;
	u32 band;
	int j, j2;

	/* a new picture: lift every contact, they touch down again next frame */
	band = apple_panel_notch_band(&notch, k->size_y);
	if (band != k->notch_band) {
		k->notch_band = band;
		relift = true;
	}

	for (j = 0; j < KIWI_MAX_SLOTS; j++) {
		struct kiwi_contact *c = &k->cont[j];
		bool report;
		int x, y;

		if (c->on && k->now - c->born >= KIWI_STATIC_FRAMES && !c->lively) {
			/* a 1 s old contact whose birth cell never breathed is a stuck cell */
			dev_dbg(&k->input->dev,
				"f%u static-drop slot%d cell(row%d,col%d)\n",
				k->now, j, c->y / KIWI_FP, c->x / KIWI_FP);
			k->drop_still++;
			c->on = false;
			k->sup = true;
			k->sup_rad = 2;
			k->sup_r = clamp(c->y / KIWI_FP, 0, KIWI_ROWS - 1);
			k->sup_c = clamp(c->x / KIWI_FP, 0, KIWI_COLS - 1);
			/* an old flat contact dying of stillness is the stuck blob at
			 * the end of its hold life: mark the hold map, or its fp dips
			 * seed a fresh clock within frames. Young still drops keep
			 * today's burst semantics exactly.
			 */
			if (k->now - c->born > KIWI_HOLD_FRAMES - KIWI_LIFT_FRAMES) {
				kiwi_sup_mark(k, c->y / KIWI_FP, c->x / KIWI_FP);
				for (j2 = 0; j2 < KIWI_MAX_SLOTS; j2++)
					if (k->cont[j2].on && j2 != j &&
					    abs(k->cont[j2].y / KIWI_FP - k->sup_r) <= k->sup_rad &&
					    abs(k->cont[j2].x / KIWI_FP - k->sup_c) <= k->sup_rad)
						k->cont[j2].on = false;	/* one blob, one contact */
			}
			k->had = true;
			k->last_r = k->sup_r;
			k->last_c = k->sup_c;
			k->last_born = c->born;
			k->last_bx = c->bx;
			k->last_by = c->by;
			k->last_bsig = c->b_sig;
			k->last_end = k->now;
			k->last_still = true;
		} else if (c->on && k->now - c->born > KIWI_HOLD_FRAMES &&
		    abs(c->x - c->bx) + abs(c->y - c->by) < 3 * KIWI_FP) {
			/* a contact that outlives a sane hold in one spot is a phantom */
			dev_dbg(&k->input->dev,
				"f%u hold-drop slot%d cell(row%d,col%d) drift(%d,%d)\n",
				k->now, j, c->y / KIWI_FP, c->x / KIWI_FP,
				(c->y - c->by) / KIWI_FP, (c->x - c->bx) / KIWI_FP);
			k->drop_hold++;
			c->on = false;
			k->sup = true;
			k->sup_rad = 2;	/* the dropped blob still spans its cells; mask them all */
			k->sup_r = clamp(c->y / KIWI_FP, 0, KIWI_ROWS - 1);
			k->sup_c = clamp(c->x / KIWI_FP, 0, KIWI_COLS - 1);
			kiwi_sup_mark(k, c->y / KIWI_FP, c->x / KIWI_FP);
			for (j2 = 0; j2 < KIWI_MAX_SLOTS; j2++)
				if (k->cont[j2].on && j2 != j &&
				    abs(k->cont[j2].y / KIWI_FP - k->sup_r) <= k->sup_rad &&
				    abs(k->cont[j2].x / KIWI_FP - k->sup_c) <= k->sup_rad)
					k->cont[j2].on = false;	/* one blob, one contact */
			k->had = true;
			k->last_r = k->sup_r;
			k->last_c = k->sup_c;
			k->last_born = c->born;
			k->last_bx = c->bx;
			k->last_by = c->by;
			k->last_end = k->now;
		}
		input_mt_slot(input, j);
		report = c->on;
		if (c->on) {
			bool on_picture;
			u32 py;

			x = div_s64((s64)c->x * k->size_x, KIWI_COLS * KIWI_FP);
			y = div_s64((s64)c->y * k->size_y, KIWI_ROWS * KIWI_FP);
			/* Row 0 is the bottom edge of the panel. */
			x = clamp(x, 0, k->size_x - 1);
			y = clamp(k->size_y - 1 - y, 0, k->size_y - 1);
			on_picture = apple_panel_notch_map(k->notch_band, k->size_y, y, &py);
			y = py;
			if (relift)
				c->shown = false;
			else if (on_picture)
				c->shown = true;
			report = c->shown;
		}
		input_mt_report_slot_state(input, MT_TOOL_FINGER, report);
		if (!report)
			continue;
		input_report_abs(input, ABS_MT_POSITION_X, x);
		input_report_abs(input, ABS_MT_POSITION_Y, y);
		input_report_abs(input, ABS_MT_TOUCH_MAJOR,
				 div_s64((s64)c->major * k->size_x, KIWI_COLS * KIWI_FP));
		input_report_abs(input, ABS_MT_TOUCH_MINOR,
				 div_s64((s64)c->minor * k->size_x, KIWI_COLS * KIWI_FP));
		input_report_abs(input, ABS_MT_ORIENTATION, c->orient);
		input_report_abs(input, ABS_MT_PRESSURE, c->pressure);
	}
	input_mt_sync_frame(input);
	input_sync(input);
	k->input_frames++;
}

static void kiwi_track(struct kiwi *k, struct kiwi_contact *found, int n)
{
	u32 claimed = 0;
	int i, i2, j, r, c;

	for (i = 0; i < n; i++) {
		j = kiwi_find(k, &found[i], &claimed);
		if (j < 0)
			continue;
		claimed |= BIT(j);
		{
			u32 b = k->cont[j].born;
			int bx = k->cont[j].bx, by = k->cont[j].by;
			s16 bs = k->cont[j].b_sig;
			bool lv = k->cont[j].lively;
			bool shown = k->cont[j].shown;

			k->cont[j] = found[i];
			k->cont[j].born = b;
			k->cont[j].bx = bx;
			k->cont[j].by = by;
			k->cont[j].b_sig = bs;
			/* liveliness is sticky: the claim copy must not wipe it */
			k->cont[j].lively = lv;
			k->cont[j].shown = shown;	/* still the same touch */
			if (!k->cont[j].lively) {
				int d = k->sig[(by / KIWI_FP) * KIWI_COLS + (bx / KIWI_FP)] - bs;

				if (d < 0)
					d = -d;
				if (d > KIWI_STILL_COUNTS) {
					k->cont[j].lively = true;
					dev_dbg(&k->input->dev,
						"f%u lively slot%d d%d\n",
						k->now, j, d);
				}
			}
		}
		found[i].on = false;	/* consumed */
	}
	for (j = 0; j < KIWI_MAX_SLOTS; j++) {
		if (k->cont[j].on && !(claimed & BIT(j)) && ++k->cont[j].miss > KIWI_MISS_MAX) {
			k->cont[j].on = false;
			/* a contact near the hold age that dips out misses into its
			 * own drop: mark the hold map here, or the same blob seeds a
			 * fresh slot with a fresh clock one frame later. The window
			 * opens one lift-run early: measured on the breather, its
			 * last dip lands 2 frames shy of the full hold age.
			 */
			if (k->now - k->cont[j].born > KIWI_HOLD_FRAMES - KIWI_LIFT_FRAMES) {
				k->sup = true;
				k->sup_rad = 2;
				k->sup_r = clamp(k->cont[j].y / KIWI_FP, 0, KIWI_ROWS - 1);
				k->sup_c = clamp(k->cont[j].x / KIWI_FP, 0, KIWI_COLS - 1);
				kiwi_sup_mark(k, k->cont[j].y / KIWI_FP, k->cont[j].x / KIWI_FP);
				k->drop_hold++;
			}
			dev_dbg(&k->input->dev,
				"f%u miss-drop slot%d cell(row%d,col%d) held%u\n",
				k->now, j, k->cont[j].y / KIWI_FP,
				k->cont[j].x / KIWI_FP, k->now - k->cont[j].born);
			k->had = true;
			k->last_r = clamp(k->cont[j].y / KIWI_FP, 0, KIWI_ROWS - 1);
			k->last_c = clamp(k->cont[j].x / KIWI_FP, 0, KIWI_COLS - 1);
			k->last_born = k->cont[j].born;
			k->last_bx = k->cont[j].bx;
			k->last_by = k->cont[j].by;
			k->last_bsig = k->cont[j].b_sig;
			k->last_end = k->now;
			k->last_still = false;
		}
	}
	for (i = 0; i < n; i++) {
		if (!found[i].on)
			continue;
		for (j = 0; j < KIWI_MAX_SLOTS; j++) {
			int dx = k->cont[j].x - found[i].x, dy = k->cont[j].y - found[i].y;

			if (k->cont[j].on && dx * dx + dy * dy < KIWI_MATCH_D2) {
				found[i].on = false;	/* already tracked: one blob, one contact */
				break;
			}
		}
		if (!found[i].on)
			continue;
		r = found[i].x / KIWI_FP;
		c = found[i].y / KIWI_FP;
		if (k->sup && abs(c - k->sup_r) <= k->sup_rad && abs(r - k->sup_c) <= k->sup_rad)
			continue;	/* the dropped phantom's cell is still lit */
		i2 = c * KIWI_COLS + r;
		if (k->sup_map_on && (k->sup_map[i2 / 8] & (u8)(1 << (i2 % 8))))
			continue;	/* a hold-dropped region: silent until it lifts */
		for (j = 0; j < KIWI_MAX_SLOTS && k->cont[j].on; j++)
			;
		if (j < KIWI_MAX_SLOTS) {
			dev_dbg(&k->input->dev,
				"f%u open slot%d cell(row%d,col%d) carry%d\n",
				k->now, j, c, r,
				k->had && abs(c - k->last_r) <= 2 &&
				abs(r - k->last_c) <= 2);
			k->cont[j] = found[i];
			if (k->had && abs(c - k->last_r) <= 2 && abs(r - k->last_c) <= 2 &&
			    k->now - k->last_born <= KIWI_HOLD_FRAMES + KIWI_MISS_MAX &&
			    k->now - k->last_end <= KIWI_MISS_MAX) {
				k->cont[j].born = k->last_born;	/* same hold, still going */
				k->cont[j].bx = k->last_bx;
				k->cont[j].by = k->last_by;
				k->cont[j].b_sig = k->last_bsig;
				/* a carried chain has earned its breath, unless the chain
				 * just died of stillness: the same flat blob lit a
				 * neighbour
				 */
				k->cont[j].lively = !k->last_still;
			} else {
				int i2;

				k->cont[j].born = k->now;
				k->cont[j].bx = found[i].x;
				k->cont[j].by = found[i].y;
				k->cont[j].lively = false;
				i2 = (k->cont[j].by / KIWI_FP) * KIWI_COLS +
				     (k->cont[j].bx / KIWI_FP);
				k->cont[j].b_sig =
					(k->cont[j].by >= 0 &&
					 k->cont[j].by / KIWI_FP < KIWI_ROWS &&
					 k->cont[j].bx >= 0 &&
					 k->cont[j].bx / KIWI_FP < KIWI_COLS)
					? k->sig[i2] : 0;
			}
		}
	}
	/* the guard clears once its cell goes quiet, so a real finger works again */
	if (k->sup && !k->sup_map_on) {
		i = k->sup_r * KIWI_COLS + k->sup_c;
		if (k->sup_r < 0 || k->sup_r >= KIWI_ROWS || k->sup_c < 0 ||
		    k->sup_c >= KIWI_COLS || k->sig[i] < KIWI_THRESHOLD / 2)
			k->sup = false;
	}
	/* the hold map lifts only after a sustained quiet run: the blob's fp
	 * dips cannot re-arm a dropped region with a fresh clock, while a real
	 * lift (quiet well past KIWI_LIFT_FRAMES) frees the cells for the next
	 * touch
	 */
	if (k->sup_map_on) {
		bool lit = false;

		for (i2 = 0; i2 < KIWI_CELLS && !lit; i2++)
			if ((k->sup_map[i2 / 8] & (u8)(1 << (i2 % 8))) &&
			    k->sig[i2] >= KIWI_THRESHOLD / 2)
				lit = true;
		if (lit) {
			k->sup_map_clear = 0;
		} else if (++k->sup_map_clear >= KIWI_LIFT_FRAMES) {
			memset(k->sup_map, 0, sizeof(k->sup_map));
			k->sup_map_on = false;
			k->sup_map_clear = 0;
			k->sup = false;
		}
	}
}

static void kiwi_frame(struct kiwi *k, const u8 *data)
{
	struct kiwi_contact found[KIWI_MAX_SLOTS];
	int r, c, n = 0;

	if (!kiwi_load(k, data))
		return;
	k->now++;

	for (r = 0; r < KIWI_ROWS && n < KIWI_MAX_SLOTS; r++) {
		for (c = 0; c < KIWI_COLS && n < KIWI_MAX_SLOTS; c++) {
			/*
			 * Every peak is a contact, to the very edge of the panel (the top
			 * band under the camera housing included). Static outliers are
			 * baked into the baseline; telling an accidental contact from a
			 * finger is left to userspace, from the size, orientation and
			 * pressure reported with each contact.
			 */
			if (k->sig[r * KIWI_COLS + c] >= KIWI_THRESHOLD && kiwi_is_peak(k, r, c))
				kiwi_centroid(k, r, c, &found[n++]);
		}
	}
	kiwi_adapt(k);
	kiwi_track(k, found, n);
	kiwi_report(k);
}

/*
 * The descriptor declares the whole frame as one item of 0x80000 bits.
 * hid-core refuses a Report Size above 16384, so clamp it: the driver reads
 * the raw frames and never looks at the field layout.
 */
#define KIWI_MAX_REPORT_SIZE	16384

static const __u8 *kiwi_report_fixup(struct hid_device *hdev, __u8 *rdesc,
				     unsigned int *rsize)
{
	unsigned int i = 0;

	while (i < *rsize) {
		u8 prefix = rdesc[i];
		unsigned int n = prefix & 3, j;
		u32 val = 0;

		if (prefix == 0xfe) {		/* long item */
			if (i + 1 >= *rsize)
				break;
			i += 3 + rdesc[i + 1];
			continue;
		}
		if (n == 3)
			n = 4;
		if (i + 1 + n > *rsize)
			break;
		if ((prefix & 0xfc) == 0x74 && n >= 2) {	/* Global: Report Size */
			for (j = 0; j < n; j++)
				val |= (u32)rdesc[i + 1 + j] << (8 * j);
			if (val > KIWI_MAX_REPORT_SIZE) {
				hid_info(hdev, "clamping Report Size %u to %u\n",
					 val, KIWI_MAX_REPORT_SIZE);
				for (j = 0; j < n; j++)
					rdesc[i + 1 + j] = (KIWI_MAX_REPORT_SIZE >> (8 * j)) & 0xff;
			}
		}
		i += 1 + n;
	}
	return rdesc;
}

static int kiwi_raw_event(struct hid_device *hdev, struct hid_report *report,
			  u8 *data, int size)
{
	struct kiwi *k = hid_get_drvdata(hdev);
	unsigned long flags;

	spin_lock_irqsave(&k->lock, flags);
	k->rx_reports++;
	if (size == KIWI_FRAME_SIZE && data[0] == KIWI_MAGIC) {
		if (k->input_ready)
			kiwi_frame(k, data);
	} else {
		k->rx_bad++;
	}
	spin_unlock_irqrestore(&k->lock, flags);
	return 0;
}

static int kiwi_input_open(struct input_dev *input)
{
	struct kiwi *k = input_get_drvdata(input);
	unsigned long flags;

	/* the lock serialises this reset against kiwi_raw_event() -> kiwi_frame() */
	spin_lock_irqsave(&k->lock, flags);
	k->have_base = false;
	k->bad = 0;
	k->cand_age = 0;
	k->agree = 0;
	k->now = 0;
	k->sup = false;
	k->had = false;
	k->have_hot = false;
	k->hot_miss = 0;
	k->sup_map_on = false;
	k->sup_map_clear = 0;
	memset(k->sup_map, 0, sizeof(k->sup_map));
	memset(k->cont, 0, sizeof(k->cont));
	spin_unlock_irqrestore(&k->lock, flags);
	return hid_hw_open(to_hid_device(input->dev.parent));
}

static void kiwi_input_close(struct input_dev *input)
{
	hid_hw_close(to_hid_device(input->dev.parent));
}

static struct input_dev *kiwi_alloc_input(struct hid_device *hdev, struct kiwi *k)
{
	struct input_dev *input = devm_input_allocate_device(&hdev->dev);

	if (!input)
		return NULL;
	input->name = "Apple MTP touch screen";
	input->id.bustype = hdev->bus;
	input->id.vendor = hdev->vendor;
	input->id.product = hdev->product;
	input->phys = hdev->phys;
	input->dev.parent = &hdev->dev;
	input->open = kiwi_input_open;
	input->close = kiwi_input_close;
	input_set_drvdata(input, k);
	__set_bit(INPUT_PROP_DIRECT, input->propbit);
	input_set_abs_params(input, ABS_MT_POSITION_X, 0, k->size_x - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, k->size_y - 1, 0, 0);
	input_abs_set_res(input, ABS_MT_POSITION_X, k->res_x);
	input_abs_set_res(input, ABS_MT_POSITION_Y, k->res_y);
	/* in position units: the sensor cells are square, so one scale for both axes */
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, max(k->size_x, k->size_y), 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MINOR, 0, max(k->size_x, k->size_y), 0, 0);
	input_set_abs_params(input, ABS_MT_ORIENTATION, -90, 90, 0, 0);
	input_set_abs_params(input, ABS_MT_PRESSURE, 0, 65535, 0, 0);
	if (input_mt_init_slots(input, KIWI_MAX_SLOTS, INPUT_MT_DIRECT))
		return NULL;
	return input;
}

static int kiwi_hid_parse(struct hid_device *hdev)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(kiwi_hid_parse, hdev);
#endif
	return hid_parse(hdev);
}

static int kiwi_hid_hw_start(struct hid_device *hdev, unsigned int connect_mask)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(kiwi_hid_hw_start, hdev, connect_mask);
#endif
	return hid_hw_start(hdev, connect_mask);
}

static void kiwi_hid_hw_stop(struct hid_device *hdev)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(kiwi_hid_hw_stop, hdev);
#endif
	hid_hw_stop(hdev);
}

static int kiwi_input_register(struct input_dev *input)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(kiwi_input_register, input);
#endif
	return input_register_device(input);
}

static void kiwi_input_unregister(struct input_dev *input)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(kiwi_input_unregister, input);
#endif
	input_unregister_device(input);
}

static struct dentry *kiwi_debugfs_create_dir(struct hid_device *hdev)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(kiwi_debugfs_create_dir, hdev);
#endif
	return debugfs_create_dir("hid-apple-mtp-kiwi", NULL);
}

static int kiwi_probe(struct hid_device *hdev, const struct hid_device_id *id)
{
	struct kiwi *kiwi;
	unsigned long flags;
	u32 size_x, size_y, mm_x, mm_y;
	int ret;

	if (device_property_read_u32(&hdev->dev, "touchscreen-size-x", &size_x) ||
	    device_property_read_u32(&hdev->dev, "touchscreen-size-y", &size_y) ||
	    device_property_read_u32(&hdev->dev, "touchscreen-x-mm", &mm_x) ||
	    device_property_read_u32(&hdev->dev, "touchscreen-y-mm", &mm_y) ||
	    size_x < 2 || size_x > INT_MAX || size_y < 2 || size_y > INT_MAX ||
	    !mm_x || mm_x > size_x || !mm_y || mm_y > size_y)
		return dev_err_probe(&hdev->dev, -EINVAL, "invalid touchscreen geometry\n");

	kiwi = devm_kzalloc(&hdev->dev, sizeof(*kiwi), GFP_KERNEL);
	if (!kiwi)
		return -ENOMEM;
	kiwi->size_x = size_x;
	kiwi->size_y = size_y;
	kiwi->res_x = DIV_ROUND_CLOSEST(size_x, mm_x);
	kiwi->res_y = DIV_ROUND_CLOSEST(size_y, mm_y);
	spin_lock_init(&kiwi->lock);
	hid_set_drvdata(hdev, kiwi);

	ret = kiwi_hid_parse(hdev);
	if (ret)
		return ret;

	kiwi->input = kiwi_alloc_input(hdev, kiwi);
	if (!kiwi->input)
		return -ENOMEM;

	ret = kiwi_hid_hw_start(hdev, HID_CONNECT_HIDRAW);
	if (ret)
		return ret;

	ret = kiwi_input_register(kiwi->input);
	if (ret) {
		kiwi_hid_hw_stop(hdev);
		return ret;
	}

	spin_lock_irqsave(&kiwi->lock, flags);
	kiwi->input_ready = true;
	spin_unlock_irqrestore(&kiwi->lock, flags);

	kiwi->dbg = kiwi_debugfs_create_dir(hdev);
	debugfs_create_u64("drop_hold", 0444, kiwi->dbg, &kiwi->drop_hold);
	debugfs_create_u64("skip_frames", 0444, kiwi->dbg, &kiwi->skip_frames);
	debugfs_create_u64("base_retakes", 0444, kiwi->dbg, &kiwi->base_retakes);
	debugfs_create_u64("drop_still", 0444, kiwi->dbg, &kiwi->drop_still);
	debugfs_create_u64("rx_reports", 0444, kiwi->dbg, &kiwi->rx_reports);
	debugfs_create_u64("rx_bad", 0444, kiwi->dbg, &kiwi->rx_bad);
	debugfs_create_u64("input_frames", 0444, kiwi->dbg, &kiwi->input_frames);
	debugfs_create_u64("hot_resyncs", 0444, kiwi->dbg, &kiwi->hot_resyncs);

	return 0;
}

static void kiwi_remove(struct hid_device *hdev)
{
	struct kiwi *k = hid_get_drvdata(hdev);
	unsigned long flags;

	debugfs_remove_recursive(k->dbg);
	spin_lock_irqsave(&k->lock, flags);
	k->input_ready = false;
	spin_unlock_irqrestore(&k->lock, flags);
	/* stop the transport first: a frame still in flight would otherwise
	 * reach kiwi_report() on an already unregistered input device
	 */
	kiwi_hid_hw_stop(hdev);
	kiwi_input_unregister(k->input);
}

static const struct hid_device_id kiwi_devices[] = {
	{ HID_DEVICE(BUS_HOST, HID_GROUP_ANY, HOST_VENDOR_ID_APPLE, HID_ANY_ID) },
	{ }
};
MODULE_DEVICE_TABLE(hid, kiwi_devices);

static struct hid_driver kiwi_driver = {
	.name = "hid-apple-mtp-kiwi",
	.id_table = kiwi_devices,
	.match = kiwi_match,
	.probe = kiwi_probe,
	.remove = kiwi_remove,
	.report_fixup = kiwi_report_fixup,
	.raw_event = kiwi_raw_event,
};
module_hid_driver(kiwi_driver);

MODULE_DESCRIPTION("Apple MTP touch-screen (kiwi) interface");
MODULE_LICENSE("GPL");

#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
#include <kunit/test.h>
#include <linux/device/devres.h>
#include <linux/dcache.h>

struct kiwi_test_state {
	struct hid_device *hdev;
	struct dentry *dbg_parent;
	void *devres_grp;
	int parse_ret;
	int start_ret;
	int input_reg_ret;
	unsigned int seq;
	unsigned int start_seq;
	unsigned int input_reg_seq;
	unsigned int stop_seq;
	unsigned int input_unreg_seq;
	unsigned int input_reg_calls;
	unsigned int stop_calls;
	unsigned int input_unreg_calls;
	unsigned int dbg_create_calls;
	u8 *early_frame;
	bool saw_hot_at_reg;
	u64 rx_reports_at_reg;
};

static struct kiwi_test_state *kiwi_test_ctx;

static const struct property_entry kiwi_test_props[] = {
	PROPERTY_ENTRY_U32("touchscreen-size-x", 3024),
	PROPERTY_ENTRY_U32("touchscreen-size-y", 1986),
	PROPERTY_ENTRY_U32("touchscreen-x-mm", 302),
	PROPERTY_ENTRY_U32("touchscreen-y-mm", 198),
	{ }
};

static const struct software_node kiwi_test_swnode = {
	.name = "kiwi-test",
	.properties = kiwi_test_props,
};

static int kiwi_test_hid_parse(struct hid_device *hdev)
{
	struct kiwi_test_state *st = kiwi_test_ctx;

	if (!st || hdev != st->hdev)
		return hid_parse(hdev);
	return st->parse_ret;
}

static int kiwi_test_hid_hw_start(struct hid_device *hdev,
				  unsigned int connect_mask)
{
	struct kiwi_test_state *st = kiwi_test_ctx;

	if (!st || hdev != st->hdev)
		return hid_hw_start(hdev, connect_mask);
	st->start_seq = ++st->seq;
	if (!st->start_ret && st->early_frame)
		kiwi_raw_event(hdev, NULL, st->early_frame, KIWI_FRAME_SIZE);
	return st->start_ret;
}

static void kiwi_test_hid_hw_stop(struct hid_device *hdev)
{
	struct kiwi_test_state *st = kiwi_test_ctx;

	if (!st || hdev != st->hdev) {
		hid_hw_stop(hdev);
		return;
	}
	st->stop_calls++;
	st->stop_seq = ++st->seq;
}

static int kiwi_test_input_register(struct input_dev *input)
{
	struct kiwi_test_state *st = kiwi_test_ctx;
	struct kiwi *k;

	if (!st || input->dev.parent != &st->hdev->dev)
		return input_register_device(input);
	st->input_reg_calls++;
	st->input_reg_seq = ++st->seq;
	k = hid_get_drvdata(st->hdev);
	if (k) {
		st->rx_reports_at_reg = k->rx_reports;
		st->saw_hot_at_reg = k->have_hot;
	}
	return st->input_reg_ret;
}

static void kiwi_test_input_unregister(struct input_dev *input)
{
	struct kiwi_test_state *st = kiwi_test_ctx;

	if (!st || input->dev.parent != &st->hdev->dev) {
		input_unregister_device(input);
		return;
	}
	st->input_unreg_calls++;
	st->input_unreg_seq = ++st->seq;
}

static struct dentry *kiwi_test_debugfs_create_dir(struct hid_device *hdev)
{
	struct kiwi_test_state *st = kiwi_test_ctx;

	if (!st || hdev != st->hdev)
		return debugfs_create_dir("hid-apple-mtp-kiwi", NULL);
	st->dbg_create_calls++;
	if (!st->dbg_parent)
		return ERR_PTR(-ENODEV);
	return debugfs_create_dir("hid-apple-mtp-kiwi", st->dbg_parent);
}

static void kiwi_test_cleanup(void *data)
{
	struct kiwi_test_state *st = data;

	kiwi_test_ctx = NULL;
	debugfs_remove_recursive(st->dbg_parent);
	st->dbg_parent = NULL;
	if (st->hdev) {
		if (st->devres_grp) {
			devres_release_group(&st->hdev->dev, st->devres_grp);
			st->devres_grp = NULL;
		}
		device_remove_software_node(&st->hdev->dev);
		put_device(&st->hdev->dev);
		st->hdev = NULL;
	}
}

static struct kiwi_test_state *kiwi_test_setup(struct kunit *test)
{
	struct kiwi_test_state *st;
	int ret;

	st = kunit_kzalloc(test, sizeof(*st), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, st);

	st->hdev = hid_allocate_device();
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, st->hdev);
	ret = device_add_software_node(&st->hdev->dev, &kiwi_test_swnode);
	if (ret) {
		put_device(&st->hdev->dev);
		st->hdev = NULL;
		KUNIT_FAIL_AND_ABORT(test, "device_add_software_node failed: %d", ret);
	}
	st->devres_grp = devres_open_group(&st->hdev->dev, NULL, GFP_KERNEL);
	if (!st->devres_grp) {
		device_remove_software_node(&st->hdev->dev);
		put_device(&st->hdev->dev);
		st->hdev = NULL;
		KUNIT_FAIL_AND_ABORT(test, "devres_open_group failed");
	}
	if (IS_ENABLED(CONFIG_DEBUG_FS)) {
		st->dbg_parent = debugfs_create_dir(test->name, NULL);
		if (IS_ERR_OR_NULL(st->dbg_parent))
			st->dbg_parent = NULL;
	}
	kiwi_test_ctx = st;
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, kiwi_test_cleanup, st),
			0);

	kunit_activate_static_stub(test, kiwi_hid_parse, kiwi_test_hid_parse);
	kunit_activate_static_stub(test, kiwi_hid_hw_start,
				   kiwi_test_hid_hw_start);
	kunit_activate_static_stub(test, kiwi_hid_hw_stop,
				   kiwi_test_hid_hw_stop);
	kunit_activate_static_stub(test, kiwi_input_register,
				   kiwi_test_input_register);
	kunit_activate_static_stub(test, kiwi_input_unregister,
				   kiwi_test_input_unregister);
	kunit_activate_static_stub(test, kiwi_debugfs_create_dir,
				   kiwi_test_debugfs_create_dir);
	return st;
}

static void kiwi_test_probe_start_failure_no_debugfs_leak(struct kunit *test)
{
	struct kiwi_test_state *st = kiwi_test_setup(test);
	struct dentry *d;

	st->start_ret = -EIO;
	KUNIT_EXPECT_EQ(test, kiwi_probe(st->hdev, NULL), -EIO);

	/* Driver core releases devm allocations immediately on probe failure. */
	devres_release_group(&st->hdev->dev, st->devres_grp);
	st->devres_grp = NULL;

	/* No debugfs directory may survive probe failure, nor premature input reg. */
	KUNIT_EXPECT_EQ(test, st->dbg_create_calls, 0U);
	if (IS_ENABLED(CONFIG_DEBUG_FS) && st->dbg_parent) {
		d = debugfs_lookup("hid-apple-mtp-kiwi", st->dbg_parent);
		KUNIT_EXPECT_TRUE(test, IS_ERR_OR_NULL(d));
		if (!IS_ERR_OR_NULL(d))
			dput(d);
	}
	KUNIT_EXPECT_EQ(test, st->input_reg_calls, 0U);
}

static void kiwi_test_probe_orders_start_before_input(struct kunit *test)
{
	struct kiwi_test_state *st = kiwi_test_setup(test);
	struct dentry *d;

	st->input_reg_ret = -ENOMEM;
	KUNIT_EXPECT_EQ(test, kiwi_probe(st->hdev, NULL), -ENOMEM);

	/* Transport must start before input registration and stop on error. */
	KUNIT_EXPECT_GT(test, st->start_seq, 0U);
	KUNIT_EXPECT_GT(test, st->input_reg_seq, st->start_seq);
	KUNIT_EXPECT_EQ(test, st->stop_calls, 1U);
	KUNIT_EXPECT_EQ(test, st->dbg_create_calls, 0U);
	if (IS_ENABLED(CONFIG_DEBUG_FS) && st->dbg_parent) {
		d = debugfs_lookup("hid-apple-mtp-kiwi", st->dbg_parent);
		KUNIT_EXPECT_TRUE(test, IS_ERR_OR_NULL(d));
		if (!IS_ERR_OR_NULL(d))
			dput(d);
	}
}

static void kiwi_test_raw_event_gated_and_clean_remove(struct kunit *test)
{
	struct kiwi_test_state *st = kiwi_test_setup(test);
	struct dentry *d;
	struct kiwi *k;
	u8 *frame;

	frame = kunit_kzalloc(test, KIWI_FRAME_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, frame);
	frame[0] = KIWI_MAGIC;
	st->early_frame = frame;

	KUNIT_ASSERT_EQ(test, kiwi_probe(st->hdev, NULL), 0);
	k = hid_get_drvdata(st->hdev);
	KUNIT_ASSERT_NOT_NULL(test, k);

	/* Early frame during hid_hw_start() must not run kiwi_frame() before input reg. */
	KUNIT_EXPECT_GT(test, st->start_seq, 0U);
	KUNIT_EXPECT_GT(test, st->input_reg_seq, st->start_seq);
	KUNIT_EXPECT_EQ(test, st->rx_reports_at_reg, 1ULL);
	KUNIT_EXPECT_FALSE(test, st->saw_hot_at_reg);

	/* Once probe finishes, debugfs exists and frames process normally. */
	KUNIT_EXPECT_EQ(test, st->dbg_create_calls, 1U);
	if (IS_ENABLED(CONFIG_DEBUG_FS) && st->dbg_parent) {
		d = debugfs_lookup("hid-apple-mtp-kiwi", st->dbg_parent);
		KUNIT_EXPECT_FALSE(test, IS_ERR_OR_NULL(d));
		if (!IS_ERR_OR_NULL(d))
			dput(d);
	}

	kiwi_raw_event(st->hdev, NULL, frame, KIWI_FRAME_SIZE);
	KUNIT_EXPECT_EQ(test, k->rx_reports, 2ULL);
	KUNIT_EXPECT_TRUE(test, k->have_hot);
	KUNIT_EXPECT_EQ(test, k->cand_age, 1);

	/* Remove must drop debugfs, stop transport before unregistering input, and gate frames. */
	kiwi_remove(st->hdev);
	KUNIT_EXPECT_EQ(test, st->stop_calls, 1U);
	KUNIT_EXPECT_EQ(test, st->input_unreg_calls, 1U);
	KUNIT_EXPECT_LT(test, st->stop_seq, st->input_unreg_seq);
	if (IS_ENABLED(CONFIG_DEBUG_FS) && st->dbg_parent) {
		d = debugfs_lookup("hid-apple-mtp-kiwi", st->dbg_parent);
		KUNIT_EXPECT_TRUE(test, IS_ERR_OR_NULL(d));
		if (!IS_ERR_OR_NULL(d))
			dput(d);
	}

	kiwi_raw_event(st->hdev, NULL, frame, KIWI_FRAME_SIZE);
	KUNIT_EXPECT_EQ(test, k->cand_age, 1);
}

static struct kunit_case kiwi_test_cases[] = {
	KUNIT_CASE(kiwi_test_probe_start_failure_no_debugfs_leak),
	KUNIT_CASE(kiwi_test_probe_orders_start_before_input),
	KUNIT_CASE(kiwi_test_raw_event_gated_and_clean_remove),
	{}
};

static struct kunit_suite kiwi_test_suite = {
	.name = "hid-apple-mtp-kiwi",
	.test_cases = kiwi_test_cases,
};

kunit_test_suite(kiwi_test_suite);
#endif
