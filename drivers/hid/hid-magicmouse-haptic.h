/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Pure Force Touch haptic waveform and threshold scaling helpers shared by
 * hid-magicmouse and its KUnit suite.
 */

#ifndef __HID_MAGICMOUSE_HAPTIC_H__
#define __HID_MAGICMOUSE_HAPTIC_H__

#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/hid.h>
#include <linux/limits.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/soc/apple/actuator.h>
#include <linux/string.h>
#include <linux/types.h>

#define MAGICMOUSE_PRESS_THRESHOLD_DEFAULT		120
#define MAGICMOUSE_RELEASE_THRESHOLD_DEFAULT		75
#define MAGICMOUSE_DEEP_THRESHOLD_DEFAULT		500
#define MAGICMOUSE_DEEP_RELEASE_THRESHOLD_DEFAULT	350

/*
 * Multi-finger clicks distribute force across contacts, while light 3-5 finger
 * taps and swipes can sum small per-finger forces past the single-finger press
 * threshold. Sum only the two strongest non-palm contacts in a frame and
 * require 1.5x the single-finger press threshold for a collective Stage 1
 * click (180 at 120, releasing at 113 for 75). This preserves 2-finger
 * secondary clicks (including with a resting third finger), 3-finger middle
 * clicks, and 4-finger clicks while rejecting light multi-finger gestures.
 * magicmouse_haptic_force_step() also floors collective_thr above
 * 2 * eff_release_thr so releasing a single-finger click cannot bounce into a
 * collective click for any user-configured threshold pair.
 */
#define MAGICMOUSE_COLLECTIVE_THRESHOLD_NUM		3
#define MAGICMOUSE_COLLECTIVE_THRESHOLD_DEN		2

/*
 * First-order integer EMA (1/4 previous + 3/4 new, rounded) suppresses
 * single-frame (8 ms at 125 Hz) tap-impact spikes while keeping deliberate
 * presses within 1-2 frames and converging cleanly to zero on release.
 */
#define MAGICMOUSE_FORCE_EMA_PREV_NUM			1
#define MAGICMOUSE_FORCE_EMA_NEW_NUM			3
#define MAGICMOUSE_FORCE_EMA_DEN			4

#define MAGICMOUSE_SPI_PRESS_STRENGTH			0x28
#define MAGICMOUSE_SPI_PRESS_SOFTNESS			0xf0
#define MAGICMOUSE_SPI_DEEP_SOFTNESS			0xd0
#define MAGICMOUSE_MTP_FALLBACK_SOFTNESS		0x90

#define MAGICMOUSE_WF_HDR_LEN				3
#define MAGICMOUSE_WF_TONE_LEN				5

enum magicmouse_click_level {
	MAGICMOUSE_CLICK_LIGHT = 0,
	MAGICMOUSE_CLICK_MEDIUM = 1,
	MAGICMOUSE_CLICK_FIRM = 2,
};

static inline int magicmouse_parse_click_level(const char *val,
					       enum magicmouse_click_level *level)
{
	if (!val || !level)
		return -EINVAL;

	if (sysfs_streq(val, "light") || sysfs_streq(val, "0")) {
		*level = MAGICMOUSE_CLICK_LIGHT;
		return 0;
	}
	if (sysfs_streq(val, "medium") || sysfs_streq(val, "1")) {
		*level = MAGICMOUSE_CLICK_MEDIUM;
		return 0;
	}
	if (sysfs_streq(val, "firm") || sysfs_streq(val, "2")) {
		*level = MAGICMOUSE_CLICK_FIRM;
		return 0;
	}

	return -EINVAL;
}

static inline const char *
magicmouse_click_level_name(enum magicmouse_click_level level)
{
	switch (level) {
	case MAGICMOUSE_CLICK_LIGHT:
		return "light";
	case MAGICMOUSE_CLICK_FIRM:
		return "firm";
	case MAGICMOUSE_CLICK_MEDIUM:
	default:
		return "medium";
	}
}

static inline u8 magicmouse_haptic_scale(u8 base, unsigned int num,
					 unsigned int den)
{
	unsigned int scaled = DIV_ROUND_CLOSEST((unsigned int)base * num, den);

	return clamp_val(scaled, 1U, (unsigned int)U8_MAX);
}

/*
 * Deep-click strength relative to the actuator's normal press strength.
 * Across MTP and SPI Force Touch actuators a deep press sits near 1.375x of
 * the normal press rather than full-scale 0xff.
 */
static inline u8 magicmouse_haptic_deep_strength(u8 press_strength)
{
	return magicmouse_haptic_scale(press_strength, 11, 8);
}

static inline u8 magicmouse_haptic_apply_level(u8 base, u16 usage,
					       enum magicmouse_click_level level)
{
	switch (level) {
	case MAGICMOUSE_CLICK_LIGHT:
		return magicmouse_haptic_scale(base, 17, 20);
	case MAGICMOUSE_CLICK_FIRM:
		if (usage == (HID_HP_WAVEFORMRELEASE & HID_USAGE))
			return base;
		/* Firm press and deep press are 5/4 of Medium. */
		return magicmouse_haptic_scale(base, 5, 4);
	case MAGICMOUSE_CLICK_MEDIUM:
	default:
		return base;
	}
}

static inline void
magicmouse_haptic_resolve_waveform(bool spi, u16 usage,
				   const u8 *fw_usage, const u8 *fw_press,
				   enum magicmouse_click_level level,
				   u8 override_strength, u8 override_softness,
				   u8 *strength, u8 *softness)
{
	bool deep = usage == (APPLE_HP_WAVEFORMDEEPCLICK & HID_USAGE);
	u8 base_strength;
	u8 base_softness;

	if (!strength || !softness)
		return;

	if (spi) {
		base_strength = deep ?
			magicmouse_haptic_deep_strength(MAGICMOUSE_SPI_PRESS_STRENGTH) :
			MAGICMOUSE_SPI_PRESS_STRENGTH;
		base_softness = deep ? MAGICMOUSE_SPI_DEEP_SOFTNESS :
				       MAGICMOUSE_SPI_PRESS_SOFTNESS;
	} else if (fw_usage) {
		base_strength = fw_usage[1];
		base_softness = fw_usage[2];
	} else if (deep && fw_press) {
		base_strength = magicmouse_haptic_deep_strength(fw_press[1]);
		base_softness = fw_press[2];
	} else {
		base_strength = U8_MAX;
		base_softness = MAGICMOUSE_MTP_FALLBACK_SOFTNESS;
	}

	*strength = magicmouse_haptic_apply_level(base_strength, usage, level);
	*softness = base_softness;

	if (override_strength)
		*strength = override_strength;
	if (override_softness)
		*softness = override_softness;
}

/*
 * Fill the strength, duration/softness, and optional per-tone amplitudes of
 * an MTP waveform body before sending it over output report 0x53. Each tone
 * record after the 3-byte header is 5 bytes: type, amplitude, delay, duration,
 * frequency.
 *
 * When @strength is zero, all tones are muted. On Light, normal press tones
 * are silenced and deep tones halved. On Firm, tones follow the strength scaling.
 */
static inline void magicmouse_haptic_shape_body(u8 *body, size_t len, u16 usage,
						u8 strength, u8 softness,
						enum magicmouse_click_level level)
{
	size_t off;

	if (!body || len < MAGICMOUSE_WF_HDR_LEN)
		return;

	body[1] = strength;
	body[2] = softness;

	if (len <= MAGICMOUSE_WF_HDR_LEN ||
	    (len - MAGICMOUSE_WF_HDR_LEN) % MAGICMOUSE_WF_TONE_LEN != 0)
		return;

	for (off = MAGICMOUSE_WF_HDR_LEN; off < len; off += MAGICMOUSE_WF_TONE_LEN) {
		u8 amp = body[off + 1];

		if (!amp)
			continue;

		if (!strength) {
			body[off + 1] = 0;
			continue;
		}

		if (level == MAGICMOUSE_CLICK_LIGHT) {
			if (usage == (HID_HP_WAVEFORMPRESS & HID_USAGE))
				body[off + 1] = 0;
			else if (usage == (APPLE_HP_WAVEFORMDEEPCLICK & HID_USAGE))
				body[off + 1] = amp / 2;
		} else if (level == MAGICMOUSE_CLICK_FIRM) {
			body[off + 1] = magicmouse_haptic_apply_level(amp, usage, level);
		}
	}
}

static inline u16
magicmouse_haptic_threshold(u16 configured, bool explicit,
			    enum magicmouse_click_level level)
{
	unsigned int scaled;

	if (explicit || !configured)
		return configured;

	switch (level) {
	case MAGICMOUSE_CLICK_LIGHT:
		scaled = DIV_ROUND_CLOSEST((unsigned int)configured * 17, 20);
		break;
	case MAGICMOUSE_CLICK_FIRM:
		scaled = DIV_ROUND_CLOSEST((unsigned int)configured * 13, 10);
		break;
	case MAGICMOUSE_CLICK_MEDIUM:
	default:
		return configured;
	}

	return (u16)min_t(unsigned int, scaled, U16_MAX);
}

static inline u16 magicmouse_haptic_collective_threshold(u16 press_thr)
{
	unsigned int scaled;

	if (!press_thr)
		return 0;

	scaled = DIV_ROUND_CLOSEST((unsigned int)press_thr *
				   MAGICMOUSE_COLLECTIVE_THRESHOLD_NUM,
				   MAGICMOUSE_COLLECTIVE_THRESHOLD_DEN);
	return (u16)min_t(unsigned int, scaled, U16_MAX);
}

struct magicmouse_force_sample {
	u32 max_pressure;
	u32 second_pressure;
	u8 active_fingers;
	bool palm_pending;
};

struct magicmouse_force_state {
	u32 filt_max;
	u32 filt_top2;
	bool button_down;
	bool deep_down;
	bool collective;
	bool deferred_release;
};

enum magicmouse_click_event {
	MAGICMOUSE_CLICK_NONE = 0,
	MAGICMOUSE_CLICK_PRESS,
	MAGICMOUSE_CLICK_RELEASE,
	MAGICMOUSE_CLICK_DEEP_PRESS,
	MAGICMOUSE_CLICK_DEEP_RELEASE,
};

static inline void magicmouse_force_reset(struct magicmouse_force_state *st)
{
	if (!st)
		return;

	st->filt_max = 0;
	st->filt_top2 = 0;
	st->button_down = false;
	st->deep_down = false;
	st->collective = false;
	st->deferred_release = false;
}

static inline void
magicmouse_force_sample_add(struct magicmouse_force_sample *sample, int raw)
{
	u32 p = raw > 0 ? min_t(u32, (u32)raw, U16_MAX) : 0;

	if (!sample)
		return;

	if (sample->active_fingers < U8_MAX)
		sample->active_fingers++;
	if (p >= sample->max_pressure) {
		sample->second_pressure = sample->max_pressure;
		sample->max_pressure = p;
	} else if (p > sample->second_pressure) {
		sample->second_pressure = p;
	}
}

static inline u32 magicmouse_force_filter_step(u32 prev, u32 raw)
{
	u32 clamped = min_t(u32, raw, 2U * U16_MAX);

	return (MAGICMOUSE_FORCE_EMA_PREV_NUM * prev +
		MAGICMOUSE_FORCE_EMA_NEW_NUM * clamped +
		MAGICMOUSE_FORCE_EMA_DEN / 2) / MAGICMOUSE_FORCE_EMA_DEN;
}

/*
 * Advance the Force Touch click state machine by one frame.
 *
 * A single finger pressing past @press_thr enters Stage 1 and can progress to
 * Stage 2 (deep click) at @deep_thr. When two or more contacts are on the pad,
 * the sum of the two strongest contacts past 1.5x @press_thr also enters
 * Stage 1 (with 1.5x collective release hysteresis) so two-, three-, and
 * four-finger clicks work even with a resting finger, while light multi-finger
 * taps and swipes do not accumulate across three or more fingers into an
 * accidental click or deep click.
 */
static inline enum magicmouse_click_event
magicmouse_haptic_force_step(struct magicmouse_force_state *st,
			     const struct magicmouse_force_sample *sample,
			     u16 press_thr, u16 release_thr,
			     u16 deep_thr, u16 deep_release_thr)
{
	u32 max_p, top2, prev_max, prev_top2;
	bool deferred;
	u16 eff_release_thr, eff_deep_release_thr;
	u32 collective_thr, col_release_thr;

	if (!st || !sample)
		return MAGICMOUSE_CLICK_NONE;

	deferred = st->deferred_release;
	st->deferred_release = false;
	prev_max = st->filt_max;
	prev_top2 = st->filt_top2;
	max_p = min_t(u32, sample->max_pressure, U16_MAX);
	top2 = max_p + min_t(u32, sample->second_pressure, U16_MAX);

	if (!sample->active_fingers) {
		st->filt_max = 0;
		st->filt_top2 = 0;
	} else {
		/*
		 * After a gap the old force may belong to a confirmed palm.
		 * Let it smooth a rise, but never hold a lighter contact down.
		 */
		if (deferred) {
			prev_max = min(prev_max, max_p);
			prev_top2 = min(prev_top2, top2);
		}
		st->filt_max = magicmouse_force_filter_step(prev_max, max_p);
		st->filt_top2 = magicmouse_force_filter_step(prev_top2, top2);
	}

	if (!press_thr) {
		if (st->button_down) {
			st->button_down = false;
			st->deep_down = false;
			st->collective = false;
			return MAGICMOUSE_CLICK_RELEASE;
		}
		return MAGICMOUSE_CLICK_NONE;
	}

	eff_release_thr = min_t(u16, release_thr, press_thr - 1);
	collective_thr = max_t(u32,
			       magicmouse_haptic_collective_threshold(press_thr),
			       2U * eff_release_thr + 1);
	col_release_thr = min_t(u32,
				magicmouse_haptic_collective_threshold(eff_release_thr),
				collective_thr - 1);
	eff_deep_release_thr = deep_thr ?
		min_t(u16, deep_release_thr, deep_thr - 1) : 0;

	if (!st->button_down) {
		if (!sample->active_fingers)
			return MAGICMOUSE_CLICK_NONE;
		/*
		 * Motion can raise the threshold while force builds up. When
		 * it drops again, the filter can still carry force from a glide
		 * or a finger that just lifted. Require the current frame to
		 * reach the threshold too. Residual force alone cannot start a click.
		 */
		if (st->filt_max >= press_thr && max_p >= press_thr) {
			st->button_down = true;
			st->collective = false;
			return MAGICMOUSE_CLICK_PRESS;
		}
		if (sample->active_fingers >= 2 &&
		    st->filt_top2 >= collective_thr && top2 >= collective_thr) {
			st->button_down = true;
			st->collective = true;
			return MAGICMOUSE_CLICK_PRESS;
		}
		return MAGICMOUSE_CLICK_NONE;
	}

	if (st->filt_max <= eff_release_thr &&
	    (!st->collective || st->filt_top2 <= col_release_thr)) {
		/*
		 * Skip the uncertain sample entirely. Restarting the filter
		 * from zero can release a steady drag on the next report.
		 * Bound the delay even when different paths keep arriving.
		 */
		if (sample->palm_pending && !deferred) {
			st->filt_max = prev_max;
			st->filt_top2 = prev_top2;
			st->deferred_release = true;
			return MAGICMOUSE_CLICK_NONE;
		}
		st->button_down = false;
		st->deep_down = false;
		st->collective = false;
		/* Prevent stale pre-release top2 history from bouncing. */
		if (st->filt_top2 > top2)
			st->filt_top2 = top2;
		return MAGICMOUSE_CLICK_RELEASE;
	}

	if (st->collective)
		return MAGICMOUSE_CLICK_NONE;

	if (!st->deep_down) {
		if (deep_thr && st->filt_max >= deep_thr) {
			st->deep_down = true;
			return MAGICMOUSE_CLICK_DEEP_PRESS;
		}
	} else if (!deep_thr || st->filt_max <= eff_deep_release_thr) {
		st->deep_down = false;
		return MAGICMOUSE_CLICK_DEEP_RELEASE;
	}

	return MAGICMOUSE_CLICK_NONE;
}

#define MAGICMOUSE_HAPTIC_MAX_SLOTS			16
#define MAGICMOUSE_HAPTIC_PERMILLE			1000U

/*
 * Motion- and gesture-aware press-threshold elevation.
 *
 * Host-driven Force Touch clicks sum per-finger pressure against a single-finger
 * stationary baseline (120 on Medium). Without elevating that threshold during
 * finger movement and multi-finger gestures, gliding pressure or 2-4 fingers
 * scrolling/swiping easily crosses 120 and triggers an accidental click mid-
 * gesture (which causes libinput to cancel the gesture and fling the pointer).
 *
 * Matching macOS Force Touch behaviour:
 *  - Stationary 1- or 2-finger clicks keep the exact baseline (1.0x), and the
 *    first ~2-2.5 mm of travel from touchdown (or from adding a second finger
 *    after a quick single-finger move) stays at baseline so rapid click-and-
 *    drag and two-finger context-menu click-and-drag register reliably.
 *  - 3+ fingers landing together scale the stationary threshold modestly
 *    (+0.5x per finger past 2) so multi-finger touchdown does not misfire.
 *  - Single-finger gliding (after 2.0 mm of travel) ramps the threshold
 *    linearly from 1.0x at 15 mm/s up to 2.5x at 100 mm/s, decaying back to
 *    1.0x over 50 ms on stop.
 *  - Multi-finger motion (2+ fingers moving >= 8 mm/s after >= 2.5 mm of
 *    travel) raises the threshold to 3.5x-5.0x and holds across brief
 *    turnaround pauses (150 ms) until fingers stop or lift. A deliberate hard
 *    press mid-gesture still clicks.
 *  - A stationary finger (e.g. a thumb resting at the bottom while an index
 *    finger moves) pressing past the baseline on its own still clicks, and
 *    already-pressed drags are never gated by motion.
 *
 * Constant provenance: all values below are original policy heuristics (not
 * derived from macOS binaries or firmware), scaled relative to the existing
 * configured threshold defaults and empirically tuned on an M2 MacBook Air
 * (apple,j413). The 2.0-2.5 mm travel gates sit above press micro-slip and
 * libinput's 1.5 mm clickpad unpin distance; 15-100 mm/s and 8 mm/s bracket
 * pointer glides and slow reading scrolls; 50 ms / 150 ms bound stop decay
 * and scroll turnaround holdover; 100 ms / 200 mm are defensive guards
 * against idle timestamp jumps and u32 overflow in int_sqrt().
 */
#define MAGICMOUSE_MOTION_TRAVEL_MIN_10UM		200U	/* 2.0 mm */
#define MAGICMOUSE_MOTION_SPEED_MIN_MM_S		15U
#define MAGICMOUSE_MOTION_SPEED_MAX_MM_S		100U
#define MAGICMOUSE_MOTION_SINGLE_MAX_BOOST		1500U	/* +1.5x -> 2.5x */
#define MAGICMOUSE_MOTION_SINGLE_DECAY_NS		(50ULL * 1000000ULL)

#define MAGICMOUSE_GESTURE_TRAVEL_MIN_10UM		250U	/* 2.5 mm */
#define MAGICMOUSE_GESTURE_SPEED_MIN_MM_S		8U
#define MAGICMOUSE_GESTURE_BASE_BOOST			2500U	/* +2.5x -> 3.5x */
#define MAGICMOUSE_GESTURE_EXTRA_FINGER_BOOST		500U	/* +0.5x per finger > 2 */
#define MAGICMOUSE_GESTURE_MAX_BOOST			4000U	/* +4.0x -> 5.0x */
#define MAGICMOUSE_GESTURE_HOLD_NS			(150ULL * 1000000ULL)

#define MAGICMOUSE_STATIONARY_EXTRA_FINGER_BOOST	500U	/* +0.5x per finger > 2 */
#define MAGICMOUSE_STATIONARY_MAX_BOOST			2000U	/* +2.0x -> 3.0x */

#define MAGICMOUSE_FRAME_DT_MAX_NS			(100ULL * 1000000ULL)
#define MAGICMOUSE_DELTA_MAX_10UM			20000U	/* 200 mm clamp */

struct magicmouse_haptic_contact {
	u8 slot;
	s32 x;
	s32 y;
	u32 pressure;
};

struct magicmouse_haptic_motion {
	u64 last_frame_ns;
	u64 single_decay_start_ns;
	u32 single_peak_boost;
	u32 single_boost_permille;
	u64 gesture_hold_until_ns;
	u32 gesture_boost_permille;
	u32 press_boost_permille;
	u32 stationary_pressure;
	u16 active_mask;
	u8 prev_count;
	s32 prev_x[MAGICMOUSE_HAPTIC_MAX_SLOTS];
	s32 prev_y[MAGICMOUSE_HAPTIC_MAX_SLOTS];
	s32 origin_x[MAGICMOUSE_HAPTIC_MAX_SLOTS];
	s32 origin_y[MAGICMOUSE_HAPTIC_MAX_SLOTS];
};

static inline void
magicmouse_haptic_motion_reset(struct magicmouse_haptic_motion *state)
{
	memset(state, 0, sizeof(*state));
}

/*
 * Re-anchor active contact origins to their latest positions and drop motion
 * boosts so a click or release immediately gets a fresh baseline threshold
 * and micro-slip travel budget for the next click (such as a double-click
 * after a glide or drag).
 */
static inline void
magicmouse_haptic_motion_reanchor(struct magicmouse_haptic_motion *state)
{
	unsigned int i;

	if (!state)
		return;

	for (i = 0; i < MAGICMOUSE_HAPTIC_MAX_SLOTS; i++) {
		if (state->active_mask & BIT(i)) {
			state->origin_x[i] = state->prev_x[i];
			state->origin_y[i] = state->prev_y[i];
		}
	}

	state->single_boost_permille = 0;
	state->single_peak_boost = 0;
	state->single_decay_start_ns = 0;
	state->gesture_boost_permille = 0;
	state->gesture_hold_until_ns = 0;
	state->press_boost_permille = 0;
	if (state->prev_count >= 3)
		state->press_boost_permille = min_t(u32,
						    (state->prev_count - 2) *
						    MAGICMOUSE_STATIONARY_EXTRA_FINGER_BOOST,
						    MAGICMOUSE_STATIONARY_MAX_BOOST);
}

static inline u32 magicmouse_haptic_delta_10um(s32 a, s32 b, unsigned int res)
{
	u64 diff;
	u64 scaled;

	if (!res)
		return 0;

	diff = a >= b ? (u64)((s64)a - (s64)b) : (u64)((s64)b - (s64)a);
	scaled = div_u64(diff * 100ULL, res);

	return (u32)min_t(u64, scaled, MAGICMOUSE_DELTA_MAX_10UM);
}

static inline u32 magicmouse_haptic_hypot_10um(u32 dx_10um, u32 dy_10um)
{
	u32 sq = dx_10um * dx_10um + dy_10um * dy_10um;

	return int_sqrt(sq);
}

static inline void
magicmouse_haptic_update_motion(struct magicmouse_haptic_motion *state,
				const struct magicmouse_haptic_contact *contacts,
				unsigned int count, unsigned int res_x,
				unsigned int res_y, u64 now_ns)
{
	bool valid_dt, entering_multi, leaving_multi, reanchor;
	bool had_single_boost;
	u64 dt_ns = 0, prev_frame_ns = state->last_frame_ns;
	u16 new_mask = 0;
	unsigned int i, moving_gesture = 0, valid_count = 0;
	u32 max_speed = 0, max_raw_speed = 0, max_stationary_pressure = 0;
	u32 count_boost = 0, target_single = 0;

	if (!count) {
		magicmouse_haptic_motion_reset(state);
		state->last_frame_ns = now_ns;
		return;
	}

	for (i = 0; i < count; i++)
		if (contacts[i].slot < MAGICMOUSE_HAPTIC_MAX_SLOTS)
			valid_count++;

	if (!valid_count) {
		magicmouse_haptic_motion_reset(state);
		state->last_frame_ns = now_ns;
		return;
	}

	/*
	 * Transitioning between 1 finger and 2+ fingers: re-anchor origins and
	 * clear stale boosts so moving into a two-finger click-and-drag or
	 * lifting a finger out of a multi-finger gesture to click starts
	 * cleanly at the baseline threshold.
	 */
	entering_multi = state->prev_count < 2 && valid_count >= 2 &&
			 now_ns >= state->gesture_hold_until_ns;
	leaving_multi = state->prev_count >= 2 && valid_count < 2;
	reanchor = entering_multi || leaving_multi;
	if (reanchor) {
		state->single_boost_permille = 0;
		state->single_peak_boost = 0;
		state->single_decay_start_ns = 0;
	}
	if (leaving_multi) {
		state->gesture_boost_permille = 0;
		state->gesture_hold_until_ns = 0;
	}
	had_single_boost = state->single_boost_permille > 0;

	valid_dt = state->last_frame_ns && now_ns > state->last_frame_ns &&
		   (now_ns - state->last_frame_ns) <= MAGICMOUSE_FRAME_DT_MAX_NS;
	if (valid_dt)
		dt_ns = now_ns - state->last_frame_ns;
	state->last_frame_ns = now_ns;

	for (i = 0; i < count; i++) {
		const struct magicmouse_haptic_contact *c = &contacts[i];
		u32 speed_mm_s = 0, travel_10um = 0;
		bool known;

		if (c->slot >= MAGICMOUSE_HAPTIC_MAX_SLOTS)
			continue;

		new_mask |= BIT(c->slot);
		known = (state->active_mask & BIT(c->slot)) != 0;

		if (!known || reanchor) {
			state->origin_x[c->slot] = c->x;
			state->origin_y[c->slot] = c->y;
		}
		if (known && valid_dt && res_x && res_y) {
			u32 dx = magicmouse_haptic_delta_10um(c->x,
							      state->prev_x[c->slot],
							      res_x);
			u32 dy = magicmouse_haptic_delta_10um(c->y,
							      state->prev_y[c->slot],
							      res_y);
			u32 dist_10um = magicmouse_haptic_hypot_10um(dx, dy);

			speed_mm_s = (u32)min_t(u64,
						div_u64((u64)dist_10um * 10000000ULL,
							(u32)dt_ns),
						100000ULL);
		}
		if (known && !reanchor && res_x && res_y) {
			u32 tx = magicmouse_haptic_delta_10um(c->x,
							      state->origin_x[c->slot],
							      res_x);
			u32 ty = magicmouse_haptic_delta_10um(c->y,
							      state->origin_y[c->slot],
							      res_y);

			travel_10um = magicmouse_haptic_hypot_10um(tx, ty);
		}

		state->prev_x[c->slot] = c->x;
		state->prev_y[c->slot] = c->y;

		if (speed_mm_s > max_raw_speed)
			max_raw_speed = speed_mm_s;

		if (travel_10um >= MAGICMOUSE_MOTION_TRAVEL_MIN_10UM &&
		    speed_mm_s > max_speed)
			max_speed = speed_mm_s;

		if (travel_10um >= MAGICMOUSE_GESTURE_TRAVEL_MIN_10UM &&
		    speed_mm_s >= MAGICMOUSE_GESTURE_SPEED_MIN_MM_S)
			moving_gesture++;

		if (speed_mm_s < MAGICMOUSE_MOTION_SPEED_MIN_MM_S &&
		    travel_10um < MAGICMOUSE_GESTURE_TRAVEL_MIN_10UM &&
		    c->pressure > max_stationary_pressure)
			max_stationary_pressure = c->pressure;
	}

	state->active_mask = new_mask;
	state->prev_count = min_t(unsigned int, valid_count, U8_MAX);

	if (valid_count >= 3)
		count_boost = min_t(u32,
				    (valid_count - 2) *
				    MAGICMOUSE_STATIONARY_EXTRA_FINGER_BOOST,
				    MAGICMOUSE_STATIONARY_MAX_BOOST);

	if (max_speed > MAGICMOUSE_MOTION_SPEED_MIN_MM_S) {
		u32 clamped = min_t(u32, max_speed,
				    MAGICMOUSE_MOTION_SPEED_MAX_MM_S);
		u32 num = (clamped - MAGICMOUSE_MOTION_SPEED_MIN_MM_S) *
			  MAGICMOUSE_MOTION_SINGLE_MAX_BOOST;
		u32 den = MAGICMOUSE_MOTION_SPEED_MAX_MM_S -
			  MAGICMOUSE_MOTION_SPEED_MIN_MM_S;

		target_single = DIV_ROUND_CLOSEST(num, den);
	}

	if (target_single >= state->single_boost_permille) {
		state->single_boost_permille = target_single;
		state->single_peak_boost = target_single;
		state->single_decay_start_ns = 0;
	} else if (state->single_boost_permille > 0) {
		u64 elapsed;
		u32 decayed;

		if (!state->single_decay_start_ns) {
			state->single_decay_start_ns = prev_frame_ns ?
						       prev_frame_ns : now_ns;
			state->single_peak_boost = state->single_boost_permille;
		}
		elapsed = now_ns > state->single_decay_start_ns ?
			  now_ns - state->single_decay_start_ns : 0;
		if (elapsed >= MAGICMOUSE_MOTION_SINGLE_DECAY_NS) {
			decayed = 0;
		} else {
			u64 rem = MAGICMOUSE_MOTION_SINGLE_DECAY_NS - elapsed;

			decayed = (u32)div_u64((u64)state->single_peak_boost * rem,
					       (u32)MAGICMOUSE_MOTION_SINGLE_DECAY_NS);
		}
		if (target_single >= decayed) {
			state->single_boost_permille = target_single;
			state->single_peak_boost = target_single;
			state->single_decay_start_ns = 0;
		} else {
			state->single_boost_permille = decayed;
		}
	}

	if (moving_gesture >= 2) {
		u32 g_boost = min_t(u32,
				    MAGICMOUSE_GESTURE_BASE_BOOST +
				    (moving_gesture - 2) *
				    MAGICMOUSE_GESTURE_EXTRA_FINGER_BOOST,
				    MAGICMOUSE_GESTURE_MAX_BOOST);

		if (g_boost > state->gesture_boost_permille)
			state->gesture_boost_permille = g_boost;
		state->gesture_hold_until_ns = now_ns + MAGICMOUSE_GESTURE_HOLD_NS;
	} else if (valid_count < 2 || now_ns >= state->gesture_hold_until_ns) {
		state->gesture_boost_permille = 0;
		state->gesture_hold_until_ns = 0;
	}

	/*
	 * Once a single finger stops moving and any glide boost has decayed,
	 * re-anchor its origin so a subsequent press or double-click retains
	 * the 2.0 mm micro-slip buffer instead of keeping the old glide start.
	 */
	if (valid_count == 1 && !state->single_boost_permille &&
	    !state->gesture_boost_permille &&
	    (had_single_boost || max_raw_speed == 0)) {
		for (i = 0; i < count; i++) {
			u8 slot = contacts[i].slot;

			if (slot >= MAGICMOUSE_HAPTIC_MAX_SLOTS)
				continue;
			state->origin_x[slot] = contacts[i].x;
			state->origin_y[slot] = contacts[i].y;
		}
	}

	state->press_boost_permille = max3(count_boost,
					   state->single_boost_permille,
					   state->gesture_boost_permille);
	state->stationary_pressure = (!state->gesture_boost_permille &&
				      valid_count <= 2) ?
				     max_stationary_pressure : 0;
}

static inline u32
magicmouse_haptic_effective_press_threshold(u16 press_thr,
					    const struct magicmouse_haptic_motion *state)
{
	if (!press_thr || !state || !state->press_boost_permille)
		return press_thr;

	return DIV_ROUND_CLOSEST_ULL((u64)press_thr *
				     (MAGICMOUSE_HAPTIC_PERMILLE +
				      state->press_boost_permille),
				     MAGICMOUSE_HAPTIC_PERMILLE);
}

static inline bool
magicmouse_haptic_should_press(u32 pressure, u16 press_thr,
			       const struct magicmouse_haptic_motion *state)
{
	u32 eff_thr = magicmouse_haptic_effective_press_threshold(press_thr,
								  state);

	if (pressure >= eff_thr)
		return true;

	if (press_thr && state && state->stationary_pressure >= press_thr)
		return true;

	return false;
}

static inline u16
magicmouse_haptic_motion_press_threshold(u16 press_thr,
					 const struct magicmouse_haptic_motion *state)
{
	u32 eff_thr;

	if (!press_thr || !state)
		return press_thr;

	if (!state->single_boost_permille && !state->gesture_boost_permille)
		return press_thr;

	if (state->stationary_pressure >= press_thr)
		return press_thr;

	eff_thr = magicmouse_haptic_effective_press_threshold(press_thr, state);
	return (u16)min_t(u32, eff_thr, U16_MAX);
}

/*
 * Touch-ellipse size threshold in ABS_MT_TOUCH_MAJOR / ABS_MT_TOUCH_MINOR
 * units, matching libinput's Apple laptop touchpad AttrPalmSizeThreshold.
 * Contacts wider than this, or already classed as palms by the driver, are
 * excluded from the host-derived click force sum and motion tracker.
 */
#define MAGICMOUSE_HAPTIC_PALM_TOUCH_SIZE	1600

static inline bool
magicmouse_haptic_contact_is_palm(bool is_palm_tool, int touch_major,
				  int touch_minor)
{
	return is_palm_tool ||
	       max(touch_major, touch_minor) > MAGICMOUSE_HAPTIC_PALM_TOUCH_SIZE;
}

#endif /* __HID_MAGICMOUSE_HAPTIC_H__ */
