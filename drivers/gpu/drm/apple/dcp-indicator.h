/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Software camera indicator: pure state and policy.
 *
 * The kernel draws the capture outline on a swap layer that userspace cannot
 * address. The software gate requires a confirmed present before capture.
 * Its protection against userspace depends on a trusted kernel.
 */
#ifndef DCP_INDICATOR_H
#define DCP_INDICATOR_H

#include <linux/types.h>
#include <linux/errno.h>
#ifndef DCP_IND_USERSPACE
#include <drm/drm_crtc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_plane.h>
#endif

enum dcp_ind_state {
	DCP_IND_OFF,
	/* Requested; no present carrying the indicator has completed yet. */
	DCP_IND_PENDING,
	/* A present carrying the indicator completed. */
	DCP_IND_LIT,
};

/* Mask zero represents an empty layer. The generation separates successive requests. */
struct dcp_ind_presentation {
	unsigned int generation;
	unsigned int mask;
};

#define DCP_IND_FADE_LEVELS 4

static inline bool dcp_ind_same_presentation(struct dcp_ind_presentation a,
					    struct dcp_ind_presentation b)
{
	return a.generation == b.generation && a.mask == b.mask;
}

struct dcp_indicator {
	enum dcp_ind_state state;
	/* The requested mask survives a DRM unbind, so the next bind can show it again. */
	struct dcp_ind_presentation request;
	unsigned int level;
	enum {
		DCP_IND_FADE_NONE,
		DCP_IND_FADE_IN,
		DCP_IND_FADE_OUT,
	} fade;
	/* A commit refused for a pending flip, and which one is being retried. */
	enum {
		DCP_IND_RETRY_NONE,
		DCP_IND_RETRY_ON,
		DCP_IND_RETRY_OFF,
	} retry;
};

/* An unchanged mask cannot reset a live request. A change keeps its brightness. */
static inline int dcp_ind_begin(struct dcp_indicator *ind, unsigned int mask)
{
	if (!mask)
		return -EINVAL;
	if (ind->state != DCP_IND_OFF && ind->request.mask == mask)
		return -EBUSY;
	/* An idle layer starts dim. A new capture can also reverse a fade-out. */
	if (ind->state == DCP_IND_OFF && ind->fade != DCP_IND_FADE_OUT)
		ind->level = 1;
	ind->fade = ind->level < DCP_IND_FADE_LEVELS ? DCP_IND_FADE_IN : DCP_IND_FADE_NONE;
	ind->state = DCP_IND_PENDING;
	ind->request.generation++;
	ind->request.mask = mask;
	/* This request shows the indicator again, so a retried off has no meaning. */
	ind->retry = DCP_IND_RETRY_NONE;
	return 0;
}

/* A swap for an older request or a different mask cannot confirm this request. */
static inline void dcp_ind_present_done(struct dcp_indicator *ind,
					struct dcp_ind_presentation shown)
{
	if (ind->state == DCP_IND_PENDING && dcp_ind_same_presentation(ind->request, shown))
		ind->state = DCP_IND_LIT;
}

static inline bool dcp_ind_confirmed(const struct dcp_indicator *ind,
				    struct dcp_ind_presentation request)
{
	return ind->state == DCP_IND_LIT && dcp_ind_same_presentation(ind->request, request);
}

static inline bool dcp_ind_capture_visible(const struct dcp_indicator *ind,
					   unsigned int active, unsigned int bit)
{
	return ind->state == DCP_IND_LIT && (active & ind->request.mask & bit);
}

/* Only the confirmed mix can add a new owner. A refusal changes no owners. */
static inline bool dcp_ind_capture_admit(const struct dcp_indicator *ind,
					struct dcp_ind_presentation request,
					unsigned int kind, unsigned int *active)
{
	if (request.mask != (*active | kind) || !dcp_ind_confirmed(ind, request))
		return false;
	*active = request.mask;
	return true;
}

/*
 * A new capture that the internal panel refused because it is off. With
 * another display lit, the user looks there and the desktop shows its own
 * indicator, so the capture is admitted, and its demand is kept like that of
 * a capture that started before the blank: the panel shows the indicator in
 * its first frame when it lights again. With no display lit nobody could see
 * any indicator: it stays refused.
 */
static inline bool dcp_ind_desktop_admits(bool internal_off, bool other_display_lit)
{
	return internal_off && other_display_lit;
}

/* The request is over: stopped, failed or withdrawn. An on retry has no request left. */
static inline void dcp_ind_end(struct dcp_indicator *ind)
{
	ind->state = DCP_IND_OFF;
	ind->request.mask = 0;
	ind->level = 0;
	ind->fade = DCP_IND_FADE_NONE;
	ind->retry = DCP_IND_RETRY_NONE;
}

/* Fade a presented layer after capture stops. An unconfirmed layer clears immediately. */
static inline bool dcp_ind_stop(struct dcp_indicator *ind)
{
	if (ind->fade == DCP_IND_FADE_OUT)
		return true;
	if (ind->state != DCP_IND_LIT) {
		dcp_ind_end(ind);
		return false;
	}
	ind->state = DCP_IND_OFF;
	ind->retry = DCP_IND_RETRY_NONE;
	ind->fade = DCP_IND_FADE_OUT;
	return true;
}

static inline bool dcp_ind_advance_fade(struct dcp_indicator *ind)
{
	if (ind->fade == DCP_IND_FADE_OUT) {
		if (!--ind->level)
			dcp_ind_end(ind);
		return true;
	}
	if (ind->fade != DCP_IND_FADE_IN || ind->state != DCP_IND_LIT)
		return false;
	if (++ind->level == DCP_IND_FADE_LEVELS)
		ind->fade = DCP_IND_FADE_NONE;
	return true;
}

/* The plane is gone (DRM unbind) but the camera may still stream: keep the request. */
static inline void dcp_ind_suspend(struct dcp_indicator *ind)
{
	if (ind->fade == DCP_IND_FADE_OUT)
		ind->request.mask = 0;
	ind->level = 0;
	ind->fade = DCP_IND_FADE_NONE;
	ind->state = DCP_IND_OFF;
	ind->retry = DCP_IND_RETRY_NONE;
}

struct dcp_ind_ops {
	int (*commit)(void *ctx, bool on, bool wait);
	void (*queue_retry)(void *ctx);
};

/* A pending flip gets one blocking commit from the work item. */
static inline int dcp_ind_commit(struct dcp_indicator *ind, bool on,
				 const struct dcp_ind_ops *ops, void *ctx, bool wait)
{
	int ret = ops->commit(ctx, on, wait);

	ind->retry = DCP_IND_RETRY_NONE;
	if (ret == -EBUSY && !wait) {
		ind->retry = on ? DCP_IND_RETRY_ON : DCP_IND_RETRY_OFF;
		ops->queue_retry(ctx);
		return 0;
	}
	if (ret == -ENODEV) {
		/* Nothing is lit, and the request (wanted) is kept. */
		ind->state = DCP_IND_OFF;
		return 0;
	}
	return ret;
}

static inline int dcp_ind_apply(struct dcp_indicator *ind, bool on,
				const struct dcp_ind_ops *ops, void *ctx)
{
	return dcp_ind_commit(ind, on, ops, ctx, false);
}

/* Do not poll or requeue if the blocking commit fails. */
static inline int dcp_ind_retry(struct dcp_indicator *ind, bool plane,
				const struct dcp_ind_ops *ops, void *ctx)
{
	if (!plane || ind->retry == DCP_IND_RETRY_NONE)
		return 0;
	return dcp_ind_commit(ind, ind->retry == DCP_IND_RETRY_ON, ops, ctx, true);
}

/*
 * The display came back (system resume) and the resume commit is done. The
 * reserved plane comes back dark: suspend disabled it, and the resume commit
 * that names the kernel's framebuffer is put back to that disabled state
 * (DCP_IND_PLANE_RESTORE). So the indicator is OFF again and a kept request asks
 * anew. A lit plane here means a set(true) landed between the resume commit
 * and this call: its commit is already on the panel, and resetting its state
 * would make the new request an unchanged plane, no swap would follow, and the
 * watch would withdraw the indicator.
 */
static inline void dcp_ind_display_resumed(struct dcp_indicator *ind, bool plane_dark)
{
	if (plane_dark)
		dcp_ind_suspend(ind);
}

/* Wanted but not on the panel: the next present after a rebind asks again. */
static inline bool dcp_ind_wants_resume(const struct dcp_indicator *ind)
{
	return ind->request.mask && ind->state == DCP_IND_OFF && ind->fade != DCP_IND_FADE_OUT;
}

/*
 * Non-H17 IOMFB templates do not retain a full per-present scanout snapshot:
 * Copy the presented and in-flight request values while the framebuffer is
 * referenced by the swap. The slot does not hold a framebuffer reference.
 */
struct dcp_ind_slot {
	struct dcp_ind_presentation presented;
	struct dcp_ind_presentation pending;
};

/*
 * Prepare a non-H17 swap for the indicator slot. Returns true when the slot
 * was not touched by the commit, still holds a presented framebuffer, and the
 * indicator is no longer wanted, so the caller must emit a null-layer update.
 */
static inline bool dcp_ind_slot_prepare(struct dcp_ind_slot *slot,
					const struct dcp_indicator *ind,
					bool touched,
					struct dcp_ind_presentation frame)
{
	if (touched) {
		slot->pending = frame;
		return false;
	}
	if (slot->presented.mask && !ind->request.mask) {
		slot->pending = (struct dcp_ind_presentation){};
		return true;
	}
	slot->pending = slot->presented;
	return false;
}

/* Complete a non-H17 swap: promote the in-flight presentation and return it. */
static inline struct dcp_ind_presentation dcp_ind_slot_complete(struct dcp_ind_slot *slot)
{
	slot->presented = slot->pending;
	return slot->presented;
}

/* Roll back a rejected or timed-out non-H17 swap without changing presented. */
static inline void dcp_ind_slot_abort(struct dcp_ind_slot *slot)
{
	slot->pending = slot->presented;
}

/* Drop both presented and in-flight state (power-off, sleep, shutdown, release). */
static inline void dcp_ind_slot_reset(struct dcp_ind_slot *slot)
{
	*slot = (struct dcp_ind_slot){};
}

enum dcp_ind_plane_action {
	DCP_IND_PLANE_PASS,
	DCP_IND_PLANE_RESTORE,
	DCP_IND_PLANE_REJECT,
};

/*
 * The reserved plane belongs to the kernel. A commit that clears it (FB_ID=0
 * and CRTC_ID=0), as the console restore does for every plane, still succeeds
 * and the plane is put back to the state it had. Any other userspace change (a
 * client's own framebuffer, a move, a property) is refused with -EINVAL, so a
 * compositor sees it in its TEST_ONLY commit and falls back instead of having
 * its buffer silently dropped. Carried unchanged, or disabled with the CRTC it
 * sits on (DPMS off, suspend, shutdown), the plane is left alone. The kernel's
 * own framebuffer is not userspace: suspend saves it and resume commits it
 * back, and refusing that would fail the resume, so it is put back like a clear
 * (the display resuming then asks for the indicator again).
 */
static inline enum dcp_ind_plane_action dcp_ind_plane_policy(bool reserved_plane,
							      bool kernel_commit, bool unchanged,
							      bool crtc_going_off, bool has_fb,
							      bool has_crtc, bool own_fb)
{
	if (!reserved_plane || kernel_commit || unchanged || crtc_going_off)
		return DCP_IND_PLANE_PASS;
	if ((!has_fb && !has_crtc) || (own_fb && has_fb))
		return DCP_IND_PLANE_RESTORE;
	return DCP_IND_PLANE_REJECT;
}

/*
 * Gathers what dcp_ind_plane_policy() needs from the plane states of a commit.
 * old_crtc_state is the new state of the CRTC the plane sat on, or NULL when the
 * commit does not touch it.
 */
static inline enum dcp_ind_plane_action
dcp_ind_plane_check(const struct drm_plane_state *old, const struct drm_plane_state *new,
		    const struct drm_crtc_state *old_crtc_state, bool kernel_commit,
		    const struct drm_framebuffer_funcs *own_fb_funcs)
{
	bool unchanged = new->fb == old->fb && new->crtc == old->crtc &&
			 new->crtc_x == old->crtc_x && new->crtc_y == old->crtc_y &&
			 new->crtc_w == old->crtc_w && new->crtc_h == old->crtc_h &&
			 new->src_x == old->src_x && new->src_y == old->src_y &&
			 new->src_w == old->src_w && new->src_h == old->src_h &&
			 new->alpha == old->alpha &&
			 new->pixel_blend_mode == old->pixel_blend_mode &&
			 new->rotation == old->rotation;
	bool going_off = !new->fb && !new->crtc && old_crtc_state && !old_crtc_state->active;

	return dcp_ind_plane_policy(true, kernel_commit, unchanged, going_off, new->fb,
				    new->crtc, new->fb && new->fb->funcs == own_fb_funcs);
}

#endif /* DCP_INDICATOR_H */
