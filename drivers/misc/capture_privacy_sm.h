/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Capture privacy indicator: the pure state machine and policy.
 *
 * One state machine per panel (the display a sensor sits next to). It decides
 * whether a capture may start, when the indicator shown on that panel is
 * confirmed, and what happens when the panel or its display driver goes away.
 * No locking and no kernel objects here: capture_privacy.c drives it under its
 * locks, and capture_privacy_sm_test.c tests it, also as a plain program
 * (-DCAPTURE_PRIVACY_USERSPACE).
 */
#ifndef CAPTURE_PRIVACY_SM_H
#define CAPTURE_PRIVACY_SM_H

#ifdef CAPTURE_PRIVACY_USERSPACE
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
typedef uint32_t u32;
typedef uint64_t u64;
#else
#include <linux/errno.h>
#include <linux/types.h>
#endif

/* Values of capture_privacy.mode. Only ever raised at runtime. */
enum cp_mode {
	/* No kernel indicator, no gate: the desktop shows its own. */
	CP_MODE_OFF = 0,
	/* Capture only once the indicator is confirmed on the panel. */
	CP_MODE_STRICT = 1,
	/* Strict, with the mode and the panel-off policy locked until reboot. */
	CP_MODE_LOCKED = 2,
};

/* Values of capture_privacy.style. Free to change at any time, also when locked. */
enum cp_style {
	/* The display picks the shape of its class (notch: dot). */
	CP_STYLE_AUTO,
	CP_STYLE_OUTLINE,
	CP_STYLE_DOT,
};

/* Values of capture_privacy.panel_off: what a blank does to running captures. */
enum cp_panel_off {
	/* They run on; the indicator is confirmed again when the panel lights. */
	CP_PANEL_OFF_CONTINUE = 0,
	/* They are revoked. Only ever raised to this at runtime. */
	CP_PANEL_OFF_REVOKE = 1,
};

enum cp_sm_state {
	/* Nothing is shown and nothing is asked for. */
	CP_SM_OFF,
	/* A show() was issued; no present carrying it has completed yet. */
	CP_SM_PENDING,
	/* The present carrying the last show() completed. */
	CP_SM_LIT,
	/* The panel or its provider is gone; admitted captures may still run. */
	CP_SM_LOST,
};

/* Who covers an admitted capture, as the ownership ABI reports it. */
enum cp_cover {
	/* Mode off: nobody in the kernel; the desktop shows its own. */
	CP_COVER_NONE,
	/* The kernel indicator is confirmed on the panel. */
	CP_COVER_KERNEL,
	/* Admitted with the panel off while another display is lit (mode 1). */
	CP_COVER_DESKTOP,
};

struct cp_sm {
	enum cp_sm_state state;
	/* Generation of the last show(); a present confirms only this one. */
	u64 gen;
	/* The mask of the last show(). */
	u32 shown;
	/* Kinds admitted and not yet released. */
	u32 active;
	/* The kind being admitted (at most one at a time per panel). */
	u32 pending;
	/* Active kinds the kernel indicator does not cover (mode off, desktop). */
	u32 uncovered;
	/* Active kinds that ran on across a blank (panel-off policy continue). */
	u32 continued;
};

/* What the panel must show: every admitted kind and the one being admitted. */
static inline u32 cp_sm_want(const struct cp_sm *sm)
{
	return sm->active | sm->pending;
}

/*
 * The first gate, before any provider is asked. @have_provider: a provider is
 * registered for the panel; @can_confirm: it reports completed presents;
 * @by_design: nothing can ever show an indicator for @kind there (no display
 * driver by the user's choice, a display the firmware disabled, or for a
 * microphone a display driver that cannot draw one). Returns 0 to go on with
 * a show(), 1 to admit uncovered (mode off, or @by_design), or the refusal.
 */
static inline int cp_admission_check(enum cp_mode mode, bool have_provider,
				     bool can_confirm, bool by_design, u32 active, u32 kind)
{
	if (active & kind)
		return -EBUSY;
	if (mode == CP_MODE_OFF)
		return 1;
	/* Not applicable: admitted, reported uncovered, the desktop shows its own. */
	if (by_design && !(have_provider && can_confirm))
		return 1;
	/* Strict: the display driver is not there (yet); nothing can be shown. */
	if (!have_provider)
		return -ENODEV;
	/* Strict: a display that cannot report its presents cannot confirm. */
	if (!can_confirm)
		return -EOPNOTSUPP;
	return 0;
}

/* Ask for a new presentation of cp_sm_want(). Returns its generation. */
static inline u64 cp_sm_request(struct cp_sm *sm)
{
	sm->gen++;
	sm->shown = cp_sm_want(sm);
	sm->state = sm->shown ? CP_SM_PENDING : CP_SM_OFF;
	return sm->gen;
}

/* Begin admitting @kind. The caller then shows cp_sm_want() as cp_sm_request(). */
static inline u64 cp_sm_begin(struct cp_sm *sm, u32 kind)
{
	sm->pending = kind;
	return cp_sm_request(sm);
}

/*
 * A completed present carrying generation @gen. Only the newest request can be
 * confirmed: a present of an older generation, or one issued before the panel
 * was lost, decides nothing. Returns true when this confirmed it.
 */
static inline bool cp_sm_presented(struct cp_sm *sm, u64 gen)
{
	if (sm->state != CP_SM_PENDING || gen != sm->gen)
		return false;
	sm->state = CP_SM_LIT;
	return true;
}

/* Whether the panel shows, confirmed, exactly what is wanted now. */
static inline bool cp_sm_confirmed(const struct cp_sm *sm)
{
	return sm->state == CP_SM_LIT && sm->shown == cp_sm_want(sm);
}

/*
 * After the pending bit is cleared, the confirmed presentation must still be
 * the one that carries all running kinds plus @kind.
 */
static inline bool cp_sm_confirmed_after_finish(const struct cp_sm *sm, u32 kind)
{
	return sm->state == CP_SM_LIT && sm->shown == (sm->active | kind);
}

/*
 * End the admission of the pending kind. @ok: the caller saw it confirmed (or
 * admits it uncovered, @cover != CP_COVER_KERNEL). On a refusal the pending
 * kind is dropped and the caller shows cp_sm_want() again (a new request), so
 * the panel goes back to what the running captures need.
 * Returns true when the kind was admitted.
 */
static inline bool cp_sm_finish(struct cp_sm *sm, bool ok, enum cp_cover cover)
{
	u32 kind = sm->pending;

	sm->pending = 0;
	if (!ok || !kind)
		return false;
	if (cover == CP_COVER_KERNEL && !cp_sm_confirmed_after_finish(sm, kind))
		return false;
	sm->active |= kind;
	if (cover != CP_COVER_KERNEL)
		sm->uncovered |= kind;
	return true;
}

/* Release @kind. Returns true when the panel must be shown again (new request). */
static inline bool cp_sm_release(struct cp_sm *sm, u32 kind)
{
	if (!(sm->active & kind))
		return false;
	sm->active &= ~kind;
	sm->uncovered &= ~kind;
	sm->continued &= ~kind;
	/* A lost panel shows nothing; it is asked again when it comes back. */
	if (sm->state == CP_SM_LOST) {
		if (!cp_sm_want(sm))
			sm->state = CP_SM_OFF;
		return false;
	}
	return true;
}

/*
 * The panel went dark, or its provider went away. Running captures keep their
 * kinds (they are what the panel must show when it is back). Returns the kinds
 * the core must revoke: all running ones when @revoke (policy "revoke on
 * blank"), else none.
 */
static inline u32 cp_sm_lost(struct cp_sm *sm, bool revoke)
{
	u32 revoked = revoke ? sm->active : 0;

	sm->active &= ~revoked;
	sm->uncovered &= ~revoked;
	sm->continued = sm->active;
	sm->state = cp_sm_want(sm) ? CP_SM_LOST : CP_SM_OFF;
	return revoked;
}

/*
 * The panel lit again (relight, rebind, resume). Every relight re-arms: with
 * captures running, a new request must be confirmed again. Returns true when
 * the caller must show cp_sm_want() as a new request.
 */
static inline bool cp_sm_ready(struct cp_sm *sm)
{
	if (!cp_sm_want(sm)) {
		sm->state = CP_SM_OFF;
		return false;
	}
	/* Captures the desktop covered while the panel was off are the kernel's again. */
	sm->uncovered = 0;
	sm->continued = 0;
	return true;
}

/*
 * The panel-off policy was raised to revoke while the panel is dark: the
 * captures that ran on across the blank are revoked as the blank would have
 * revoked them. Captures admitted with the panel already off (another display
 * lit) stay. Returns the kinds to revoke.
 */
static inline u32 cp_sm_panel_off_raised(struct cp_sm *sm)
{
	u32 revoked = sm->active & sm->continued;

	sm->active &= ~revoked;
	sm->uncovered &= ~revoked;
	sm->continued = 0;
	if (sm->state == CP_SM_LOST && !cp_sm_want(sm))
		sm->state = CP_SM_OFF;
	return revoked;
}

/*
 * A re-arm (cp_sm_ready() or a mode raise) was not confirmed in time. In
 * strict mode the kernel can no longer claim the indicator is up: returns
 * the kinds to revoke (all running ones).
 */
static inline u32 cp_sm_rearm_failed(struct cp_sm *sm, enum cp_mode mode)
{
	u32 revoked;

	if (mode == CP_MODE_OFF || cp_sm_confirmed(sm))
		return 0;
	revoked = sm->active;
	sm->active = 0;
	sm->uncovered = 0;
	sm->continued = 0;
	return revoked;
}

/*
 * A lit panel presented a frame without the indicator. Every capture the
 * kernel indicator covered is revoked; those the desktop covers (panel off,
 * mode off) are not the kernel's to claim and stay. Returns the kinds to
 * revoke.
 */
static inline u32 cp_sm_uncovered(struct cp_sm *sm)
{
	u32 revoked = sm->active & ~sm->uncovered;

	sm->active &= ~revoked;
	sm->continued &= ~revoked;
	if (!cp_sm_want(sm))
		sm->state = CP_SM_OFF;
	return revoked;
}

/*
 * The mode was raised from off: captures admitted uncovered must now be
 * confirmed like a relight. Returns true when a request must be shown.
 */
static inline bool cp_sm_mode_raised(struct cp_sm *sm)
{
	if (!sm->active)
		return false;
	sm->uncovered = 0;
	return true;
}

/*
 * The new capture's panel is off (the provider's show() said -ENODEV). Mode 1
 * admits it when another display is lit: the user looks there and the
 * desktop shows its own indicator, and the panel shows the kernel's in its
 * first frame when it lights again. With nothing lit nobody could see any
 * indicator. Mode 2 admits nothing it has not confirmed.
 */
static inline bool cp_panel_off_admits(enum cp_mode mode, bool other_output_lit)
{
	return mode == CP_MODE_STRICT && other_output_lit;
}

/* The runtime knob: raise only, and nothing at all once locked. */
static inline int cp_mode_change(enum cp_mode cur, long want)
{
	if (want < CP_MODE_OFF || want > CP_MODE_LOCKED)
		return -EINVAL;
	/* Locked: every write fails, even one that would change nothing. */
	if (cur == CP_MODE_LOCKED)
		return -EPERM;
	if (want < cur)
		return -EPERM;
	return 0;
}

/*
 * The panel-off knob: like the mode, continue -> revoke only, and nothing
 * once the mode is locked. The style has no such rule: a style change never
 * leaves a frame without an indicator, so it stays free even when locked.
 */
static inline int cp_panel_off_change(enum cp_mode mode, enum cp_panel_off cur, long want)
{
	if (want < CP_PANEL_OFF_CONTINUE || want > CP_PANEL_OFF_REVOKE)
		return -EINVAL;
	if (mode == CP_MODE_LOCKED)
		return -EPERM;
	if (want < cur)
		return -EPERM;
	return 0;
}

/*
 * Cameras with their own hardware in-use light (the green LED next to the
 * lens) need no indicator on the panel: the light already shows capture.
 * They are gated only when the user opted in (capture_privacy.camera=on).
 * Cameras without one are always gated. Microphones have no such light.
 */
enum cp_camera {
	CP_CAMERA_AUTO = 0,
	/* Every camera, light or not. Only ever raised to this at runtime. */
	CP_CAMERA_ON = 1,
};

static inline bool cp_camera_gated(enum cp_camera setting, bool hw_light)
{
	return !hw_light || setting == CP_CAMERA_ON;
}

static inline int cp_camera_change(enum cp_mode mode, enum cp_camera cur, long want)
{
	if (want < CP_CAMERA_AUTO || want > CP_CAMERA_ON)
		return -EINVAL;
	if (mode == CP_MODE_LOCKED)
		return -EPERM;
	if (want < cur)
		return -EPERM;
	return 0;
}

#endif /* CAPTURE_PRIVACY_SM_H */
