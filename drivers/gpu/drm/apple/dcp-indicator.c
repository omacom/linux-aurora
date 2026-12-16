// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Capture indicator: a kernel-owned swap surface on the internal panel.
 *
 * The capture privacy core (drivers/misc/capture_privacy.c) decides which
 * captures run; this display is its provider. The indicator is not a DRM
 * plane. The driver draws it into an immutable buffer of its own and every
 * swap of the CRTC fills a reserved swap slot with it, whatever the
 * compositor commits, so no userspace commit can drop, move or cover it.
 * A completed swap that carried an image reports that image's request to
 * the core, which admits a capture only then.
 *
 * The gate protects against userspace with a trusted kernel. It is not the
 * hardware-composited secure layer some Apple devices have.
 */
#include <linux/jiffies.h>
#include <linux/kobject.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>
#include <linux/soc/apple/display.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_modeset_lock.h>

#include "dcp.h"
#include "dcp-internal.h"
#include "dcp-indicator.h"
#include "dcp-privacy-render.h"
#include "plane.h"
#include "trace.h"

/*
 * The swap's surface id for the indicator slot. Planes use their DRM object
 * id, which the DRM core allocates from 1 upwards: this one is far above any.
 */
#define DCP_INDICATOR_SURFACE_ID	0xfffe

static_assert(DCP_IND_STYLE_AUTO == CAPTURE_PRIVACY_STYLE_AUTO);
static_assert(DCP_IND_STYLE_OUTLINE == CAPTURE_PRIVACY_STYLE_OUTLINE);
static_assert(DCP_IND_STYLE_DOT == CAPTURE_PRIVACY_STYLE_DOT);
static_assert(DCP_PRIVACY_CAMERA == CAPTURE_PRIVACY_CAMERA);
static_assert(DCP_PRIVACY_HQ_MIC == CAPTURE_PRIVACY_MIC);
static_assert(DCP_PRIVACY_RAW_MIC == CAPTURE_PRIVACY_MIC_RAW);
static_assert(DCP_IND_MASK_CAMERA == CAPTURE_PRIVACY_CAMERA);
static_assert(DCP_IND_MASK_MIC == (CAPTURE_PRIVACY_MIC | CAPTURE_PRIVACY_MIC_RAW));

static void dcp_indicator_kick(struct work_struct *work);
static void dcp_indicator_notify(struct work_struct *work);
static enum dcp_ind_panel dcp_indicator_panel(const struct apple_dcp *dcp);

/* Its funcs mark the kernel's own images; no userspace framebuffer has them. */
static const struct drm_framebuffer_funcs dcp_indicator_fb_funcs = {
	.destroy = drm_gem_fb_destroy,
};

static struct dcp_indicator_frame *dcp_indicator_frame_of(struct drm_framebuffer *fb)
{
	if (!fb || fb->funcs != &dcp_indicator_fb_funcs)
		return NULL;
	return container_of(fb, struct dcp_indicator_frame, fb);
}

void dcp_indicator_frame_put(struct dcp_indicator_frame *frame)
{
	if (frame)
		drm_framebuffer_put(&frame->fb);
}

static struct dcp_indicator_frame *dcp_indicator_frame_get(struct dcp_indicator_frame *frame)
{
	if (frame)
		drm_framebuffer_get(&frame->fb);
	return frame;
}

/*
 * Called right after every allocation of a DCP (the pipe, iBoot and failsafe
 * probes; the M4 backend hangs off one of those), before any probe path can
 * return early: the CRTC hooks and unbind take this state on every DCP.
 */
void dcp_indicator_init(struct apple_dcp *dcp)
{
	struct dcp_camera_indicator *ci = &dcp->camera_ind;

	spin_lock_init(&ci->lock);
	mutex_init(&ci->build);
	mutex_init(&ci->notify_lock);
	INIT_WORK(&ci->kick, dcp_indicator_kick);
	INIT_WORK(&ci->notify, dcp_indicator_notify);
}

int dcp_indicator_probe(struct apple_dcp *dcp)
{
	struct dcp_camera_indicator *ci = &dcp->camera_ind;
	unsigned long top_surf = find_last_bit(dcp->iomfb_surfaces, SWAP_SURFACES);
	u32 surf;

	if (of_property_read_u32(dcp->dev->of_node, "apple,camera-indicator-surface", &surf))
		return 0;
	ci->described = true;
	/* find_last_bit is the bitmap size when no userspace slot is enabled. */
	if (surf >= SWAP_SURFACES || (top_surf != SWAP_SURFACES && surf <= top_surf))
		return dev_err_probe(dcp->dev, -EINVAL,
				     "camera indicator surface %u is not free above surface %lu\n",
				     surf, top_surf);
	ci->surf = surf;
	ci->has_surf = true;
	return 0;
}

/* Drop every image this display holds. The H17 scanout snapshots hold their own. */
static void dcp_indicator_drop_frames(struct dcp_camera_indicator *ci)
{
	struct dcp_indicator_frame *cur, *pending, *presented;
	unsigned long flags;

	spin_lock_irqsave(&ci->lock, flags);
	cur = ci->cur;
	pending = ci->pending;
	presented = ci->presented;
	ci->cur = ci->pending = ci->presented = NULL;
	spin_unlock_irqrestore(&ci->lock, flags);
	dcp_indicator_frame_put(cur);
	dcp_indicator_frame_put(pending);
	dcp_indicator_frame_put(presented);
}

static void dcp_indicator_publish(struct apple_dcp *dcp,
				  const struct dcp_indicator_frame *frame)
{
	struct dcp_camera_indicator *ci = &dcp->camera_ind;
	struct dcp_ind_visible vis = {};
	unsigned long flags;

	if (frame)
		vis = dcp_ind_visible_from_frame(frame->shown.mask, frame->used_dot,
						 dcp_indicator_panel(dcp),
						 frame->geometry.scanout_y,
						 frame->vis.x, frame->vis.y,
						 frame->vis.w, frame->vis.h);
	spin_lock_irqsave(&ci->lock, flags);
	if (ci->bound && !dcp_ind_visible_equal(ci->visible, vis)) {
		ci->visible = vis;
		schedule_work(&ci->notify);
	}
	spin_unlock_irqrestore(&ci->lock, flags);
}

static void dcp_indicator_notify(struct work_struct *work)
{
	struct dcp_camera_indicator *ci = container_of(work, struct dcp_camera_indicator, notify);
	struct dcp_ind_visible vis;
	char env_buf[96];
	char *envp[2] = { env_buf, NULL };
	unsigned long flags;

	spin_lock_irqsave(&ci->lock, flags);
	vis = ci->visible;
	spin_unlock_irqrestore(&ci->lock, flags);

	snprintf(env_buf, sizeof(env_buf), "CAPTURE_INDICATOR=%s %u %u %u %u %s",
		 dcp_ind_visible_state_name(vis.state),
		 vis.x, vis.y, vis.width, vis.height,
		 dcp_ind_visible_style_name(vis.style));

	guard(mutex)(&ci->notify_lock);
	if (!ci->kdev)
		return;
	sysfs_notify(&ci->kdev->kobj, NULL, "capture_indicator");
	kobject_uevent_env(&ci->kdev->kobj, KOBJ_CHANGE, envp);
}

void dcp_indicator_connector_register(struct apple_dcp *dcp, struct device *kdev)
{
	struct dcp_camera_indicator *ci = &dcp->camera_ind;

	guard(mutex)(&ci->notify_lock);
	ci->kdev = kdev;
}

void dcp_indicator_connector_unregister(struct apple_dcp *dcp)
{
	struct dcp_camera_indicator *ci = &dcp->camera_ind;

	scoped_guard(mutex, &ci->notify_lock)
		ci->kdev = NULL;
	cancel_work_sync(&ci->notify);
}

ssize_t dcp_indicator_sysfs_show(struct apple_dcp *dcp, char *buf)
{
	struct dcp_camera_indicator *ci = &dcp->camera_ind;
	struct dcp_ind_visible vis;
	unsigned long flags;

	spin_lock_irqsave(&ci->lock, flags);
	vis = ci->visible;
	spin_unlock_irqrestore(&ci->lock, flags);

	return sysfs_emit(buf, "%s %u %u %u %u %s\n",
			  dcp_ind_visible_state_name(vis.state),
			  vis.x, vis.y, vis.width, vis.height,
			  dcp_ind_visible_style_name(vis.style));
}

/*
 * From the DCP's component unbind, while the DCP and the drm_device are both
 * alive. The provider goes first, so the core asks nothing of a display that
 * is going away; captures it admitted are handled by the core's panel-off
 * policy, and the next bind registers again and re-arms them.
 */
void dcp_indicator_release(struct apple_dcp *dcp)
{
	struct dcp_camera_indicator *ci = &dcp->camera_ind;
	unsigned long flags;

	if (ci->cp_registered) {
		capture_privacy_provider_unregister(&ci->cp);
		ci->cp_registered = false;
	}
	spin_lock_irqsave(&ci->lock, flags);
	ci->bound = false;
	ci->lit = false;
	ci->want = (struct dcp_ind_presentation){};
	ci->visible = (struct dcp_ind_visible){};
	spin_unlock_irqrestore(&ci->lock, flags);
	cancel_work_sync(&ci->kick);
	cancel_work_sync(&ci->notify);
	dcp_indicator_drop_frames(ci);
}

static enum dcp_ind_panel dcp_indicator_panel(const struct apple_dcp *dcp)
{
	const struct dcp_panel_cutout *dt = &dcp->cutout;

	if (!dt->width)
		return DCP_IND_PANEL_BASIC;
	return dt->y ? DCP_IND_PANEL_PILL : DCP_IND_PANEL_NOTCH;
}

/* The geometry a swap of @cs scans out. */
static struct dcp_ind_geometry dcp_indicator_geometry(const struct apple_dcp *dcp,
						      const struct drm_crtc_state *cs)
{
	const struct drm_display_mode *phys = dcp_crtc_phys_mode(cs);
	u32 panel_rows = READ_ONCE(dcp->notch_panel_rows);
	u32 scanout_y = dcp->notch_height;

	if (!scanout_y)
		scanout_y = dcp_notch_offset(phys, panel_rows ?: dcp->cutout.panel_height,
					     dcp->notch_rows);
	return (struct dcp_ind_geometry){
		.mode_width = phys->hdisplay,
		.mode_height = phys->vdisplay,
		.scanout_y = scanout_y,
		/* The H17P swap surface has no is_premultiplied flag. */
		.premultiplied = dcp->fw_compat != DCP_FIRMWARE_H17P,
	};
}

/*
 * Draw @shown for @geo into a new immutable image and describe it for DCP.
 * NULL when the geometry has no room for it.
 */
static struct dcp_indicator_frame *
dcp_indicator_draw(struct apple_dcp *dcp, struct dcp_ind_presentation shown,
		   struct dcp_ind_geometry geo)
{
	struct drm_device *drm = dcp->crtc->base.dev;
	const struct dcp_panel_cutout *dt = &dcp->cutout;
	struct dcp_privacy_rect aperture, *cutout = NULL;
	struct dcp_privacy_layout g;
	struct dcp_privacy_dot dot;
	bool use_dot = false;
	int left, top, width, height;
	struct drm_mode_fb_cmd2 cmd = {
		.pixel_format = DRM_FORMAT_ARGB8888,
	};
	struct drm_gem_dma_object *obj;
	struct dcp_indicator_frame *frame;
	unsigned int x, y, stride;
	u32 *px;
	int ret;

	if (dt->width && dt->panel_width == geo.mode_width &&
	    dt->panel_height == geo.mode_height + geo.scanout_y) {
		aperture = (struct dcp_privacy_rect){
			.x = dt->x, .y = dt->y,
			.width = dt->width, .height = dt->height,
			.top_radius = dt->top_radius, .bottom_radius = dt->bottom_radius,
		};
		cutout = &aperture;
	}
	if (shown.shape == DCP_IND_SHAPE_DOT)
		use_dot = dcp_privacy_dot_layout(geo.mode_width, geo.mode_height,
						 geo.scanout_y ? 0 : dcp->notch_rows,
						 dcp_privacy_dot_scale(geo.mode_width,
								       dcp->panel.width_mm),
						 geo.scanout_y ? NULL : cutout,
						 shown.dx_pt, shown.dy_pt, &dot);
	if (use_dot) {
		left = dot.x;
		top = dot.y;
		width = dot.width;
		height = dot.height;
	} else if (dcp_privacy_layout(geo.mode_width, geo.mode_height, geo.scanout_y,
				      dcp->notch_rows, cutout, &g)) {
		left = g.x;
		top = g.y;
		width = g.width;
		height = g.height;
	} else {
		return NULL;
	}

	cmd.width = width;
	cmd.height = height;
	cmd.pitches[0] = ALIGN(width * sizeof(u32), 64);
	stride = cmd.pitches[0] / sizeof(u32);
	obj = drm_gem_dma_create(drm, PAGE_ALIGN(cmd.pitches[0] * cmd.height));
	if (IS_ERR(obj))
		return NULL;
	frame = kzalloc_obj(*frame);
	if (!frame) {
		drm_gem_object_put(&obj->base);
		return NULL;
	}
	frame->shown = shown;
	frame->geometry = geo;

	/* Static: drawn once at full brightness, never faded. */
	px = obj->vaddr;
	for (y = 0; y < cmd.height; y++)
		for (x = 0; x < cmd.width; x++)
			px[y * stride + x] = use_dot ?
				dcp_privacy_dot_pixel(&dot, shown.mask, x, y, geo.premultiplied) :
				dcp_privacy_pixel(&g, shown.mask, x, y, 255, geo.premultiplied);

	drm_helper_mode_fill_fb_struct(drm, &frame->fb,
				       drm_get_format_info(drm, cmd.pixel_format, cmd.modifier[0]),
				       &cmd);
	frame->fb.obj[0] = &obj->base;
	ret = drm_framebuffer_init(drm, &frame->fb, &dcp_indicator_fb_funcs);
	if (ret) {
		drm_gem_object_put(&obj->base);
		kfree(frame);
		return NULL;
	}
	/* Not in the framebuffer IDR: no userspace handle can name it. */
	drm_framebuffer_unregister_private(&frame->fb);

	ret = apple_surface_describe(&frame->fb, geo.premultiplied, DRM_COLOR_YCBCR_BT709,
				     DRM_COLOR_YCBCR_FULL_RANGE, DCP_INDICATOR_SURFACE_ID,
				     dcp_surface_element_geometry(dcp), &frame->surf,
				     &frame->iova);
	if (ret) {
		drm_framebuffer_put(&frame->fb);
		return NULL;
	}
	frame->src = (struct dcp_rect){ .w = width, .h = height };
	frame->dst = (struct dcp_rect){ .x = left, .y = top, .w = width, .h = height };
	if (use_dot) {
		int vis_x, vis_y, vis_w, vis_h;

		dcp_privacy_dot_bounds(&dot, &vis_x, &vis_y, &vis_w, &vis_h);
		frame->vis = (struct dcp_rect){
			.x = vis_x, .y = vis_y, .w = vis_w, .h = vis_h,
		};
	} else {
		frame->vis = frame->dst;
	}
	frame->used_dot = use_dot;
	return frame;
}

/*
 * The CRTC's colour matrix and gamma table apply after blending, to the
 * indicator's slot as to every other: a DRM master could black it out and
 * still have its presents confirmed. Such a swap carries no image and the
 * core is told the panel is uncovered.
 */
static bool dcp_indicator_colour_visible(const struct drm_crtc_state *cs, u32 mask)
{
	const struct drm_color_ctm *ctm = cs->ctm ? cs->ctm->data : NULL;
	const struct drm_color_lut *lut = cs->gamma_lut ? cs->gamma_lut->data : NULL;

	static_assert(sizeof(struct drm_color_lut) == 4 * sizeof(u16));
	return dcp_privacy_mask_survives(mask, ctm ? ctm->matrix : NULL,
					 lut ? &lut->red : NULL,
					 lut ? drm_color_lut_size(cs->gamma_lut) : 0, 4);
}

/*
 * The image the swap of @cs must carry, with a reference for the swap; NULL
 * when nothing is wanted. Called from the swap builder for every swap of the
 * CRTC. A request or geometry the current image does not match is drawn here,
 * so the first swap after a modeset or a new request already carries it.
 */
struct dcp_indicator_frame *dcp_indicator_swap_frame(struct apple_dcp *dcp,
						     const struct drm_crtc_state *cs)
{
	struct dcp_camera_indicator *ci = &dcp->camera_ind;
	struct dcp_indicator_frame *frame = NULL, *old = NULL;
	struct dcp_ind_presentation want;
	struct dcp_ind_geometry geo;
	unsigned long flags;

	if (!ci->has_surf || !cs->active)
		return NULL;
	geo = dcp_indicator_geometry(dcp, cs);

	spin_lock_irqsave(&ci->lock, flags);
	want = ci->want;
	if (ci->bound && want.mask && ci->cur &&
	    dcp_ind_image_current(ci->cur->shown, want) &&
	    dcp_ind_same_geometry(ci->cur->geometry, geo))
		frame = dcp_indicator_frame_get(ci->cur);
	spin_unlock_irqrestore(&ci->lock, flags);
	if (!want.mask) {
		dcp_indicator_frame_put(frame);
		return NULL;
	}
	if (!dcp_indicator_colour_visible(cs, want.mask)) {
		dcp_indicator_frame_put(frame);
		dev_warn_ratelimited(dcp->dev,
				     "capture indicator: hidden by the CRTC colour matrix or gamma\n");
		dcp_indicator_uncovered(dcp);
		return NULL;
	}
	if (frame)
		return frame;

	guard(mutex)(&ci->build);
	frame = dcp_indicator_draw(dcp, want, geo);
	if (!frame) {
		dev_warn_ratelimited(dcp->dev, "capture indicator: no image for %ux%u\n",
				     geo.mode_width, geo.mode_height);
		dcp_indicator_uncovered(dcp);
		return NULL;
	}
	spin_lock_irqsave(&ci->lock, flags);
	/* A newer request meanwhile: this swap still carries what it drew. */
	if (ci->bound && dcp_ind_image_current(frame->shown, ci->want)) {
		old = ci->cur;
		ci->cur = dcp_indicator_frame_get(frame);
	}
	spin_unlock_irqrestore(&ci->lock, flags);
	dcp_indicator_frame_put(old);
	trace_dcp_capture_indicator(dcp, want.gen, want.mask, false);
	return frame;
}

/*
 * This swap of a lit panel goes out without the image the core asked for: a
 * broken invariant, which the core counts and, in strict mode, revokes on.
 */
void dcp_indicator_uncovered(struct apple_dcp *dcp)
{
	struct dcp_camera_indicator *ci = &dcp->camera_ind;

	if (ci->cp_registered)
		capture_privacy_uncovered(&ci->cp);
}

/* A completed present that carried @frame (or no image): tell the core. */
static void dcp_indicator_presented(struct apple_dcp *dcp, struct dcp_indicator_frame *frame)
{
	struct dcp_camera_indicator *ci = &dcp->camera_ind;
	u64 gen;

	if (!frame)
		return;
	gen = dcp_ind_confirms(frame->shown);
	if (!gen)
		return;
	trace_dcp_capture_indicator(dcp, gen, frame->shown.mask, true);
	if (ci->cp_registered)
		capture_privacy_presented(&ci->cp, gen);
}

/*
 * Swaps without an H17P scanout snapshot (older firmware, H17G): the swap
 * about to be submitted carries @frame (the reference moves to the slot).
 * Returns true when the swap must enable the slot as a null surface to take
 * the old image off the panel.
 */
bool dcp_indicator_swap_prepare(struct apple_dcp *dcp, struct dcp_indicator_frame *frame)
{
	struct dcp_camera_indicator *ci = &dcp->camera_ind;
	struct dcp_indicator_frame *old, *stale = NULL;
	unsigned long flags;
	bool clears;

	if (!ci->has_surf) {
		dcp_indicator_frame_put(frame);
		return false;
	}
	spin_lock_irqsave(&ci->lock, flags);
	/* Drawn before an unbind cleared the request: it must not outlive it. */
	if (!ci->bound) {
		stale = frame;
		frame = NULL;
	}
	clears = dcp_ind_slot_clears(frame, ci->presented);
	old = ci->pending;
	ci->pending = frame;
	ci->pending_armed = false;
	spin_unlock_irqrestore(&ci->lock, flags);
	dcp_indicator_frame_put(old);
	dcp_indicator_frame_put(stale);
	return clears;
}

/*
 * The firmware started the prepared swap as @swap_id. Only that swap's
 * completion promotes its image: a late completion of an earlier, aborted
 * swap must not confirm what this one carries.
 */
void dcp_indicator_swap_started(struct apple_dcp *dcp, u32 swap_id)
{
	struct dcp_camera_indicator *ci = &dcp->camera_ind;
	unsigned long flags;

	if (!ci->has_surf)
		return;
	spin_lock_irqsave(&ci->lock, flags);
	ci->pending_id = swap_id;
	ci->pending_armed = true;
	spin_unlock_irqrestore(&ci->lock, flags);
}

/*
 * Swap @swap_id completed; if it is the prepared one, its image (or none) is
 * now the panel's. @displayed: the firmware reported it on screen (H17G), or
 * cannot say (older firmware, whose completions are presents). Only a
 * displayed present confirms.
 */
void dcp_indicator_swap_complete(struct apple_dcp *dcp, u32 swap_id, bool displayed)
{
	struct dcp_camera_indicator *ci = &dcp->camera_ind;
	struct dcp_indicator_frame *old, *shown;
	unsigned long flags;

	if (!ci->has_surf)
		return;
	spin_lock_irqsave(&ci->lock, flags);
	if (!ci->pending_armed || ci->pending_id != swap_id) {
		spin_unlock_irqrestore(&ci->lock, flags);
		return;
	}
	ci->pending_armed = false;
	old = ci->presented;
	ci->presented = ci->pending;
	ci->pending = NULL;
	shown = dcp_indicator_frame_get(ci->presented);
	spin_unlock_irqrestore(&ci->lock, flags);
	if (displayed) {
		dcp_indicator_publish(dcp, shown);
		dcp_indicator_presented(dcp, shown);
	}
	dcp_indicator_frame_put(shown);
	dcp_indicator_frame_put(old);
}

/* No snapshot: a rejected or timed-out swap leaves the panel as it was. */
void dcp_indicator_swap_abort(struct apple_dcp *dcp)
{
	struct dcp_camera_indicator *ci = &dcp->camera_ind;
	struct dcp_indicator_frame *old;
	unsigned long flags;

	if (!ci->has_surf)
		return;
	spin_lock_irqsave(&ci->lock, flags);
	old = ci->pending;
	ci->pending = NULL;
	ci->pending_armed = false;
	spin_unlock_irqrestore(&ci->lock, flags);
	dcp_indicator_frame_put(old);
}

/* No snapshot: power-off, sleep, shutdown: nothing is on the panel any more. */
void dcp_indicator_swap_reset(struct apple_dcp *dcp)
{
	struct dcp_camera_indicator *ci = &dcp->camera_ind;
	struct dcp_indicator_frame *pending, *presented;
	unsigned long flags;

	if (!ci->has_surf)
		return;
	spin_lock_irqsave(&ci->lock, flags);
	pending = ci->pending;
	presented = ci->presented;
	ci->pending = ci->presented = NULL;
	ci->pending_armed = false;
	spin_unlock_irqrestore(&ci->lock, flags);
	dcp_indicator_frame_put(pending);
	dcp_indicator_frame_put(presented);
	dcp_indicator_publish(dcp, NULL);
}

/* H17: a completed present whose scanout snapshot holds @slot_fb in the indicator slot. */
void dcp_indicator_swap_done(struct apple_dcp *dcp, struct drm_framebuffer *slot_fb)
{
	struct dcp_indicator_frame *frame;

	if (!dcp->camera_ind.has_surf)
		return;
	frame = dcp_indicator_frame_of(slot_fb);
	dcp_indicator_publish(dcp, frame);
	dcp_indicator_presented(dcp, frame);
}

/*
 * Present the CRTC again so that its next swap carries what is wanted now.
 * A commit of the CRTC and its planes, unchanged: the swap builder adds the
 * indicator. Runs without any indicator lock held across the commit.
 */
static void dcp_indicator_kick(struct work_struct *work)
{
	struct dcp_camera_indicator *ci = container_of(work, struct dcp_camera_indicator, kick);
	struct apple_dcp *dcp = container_of(ci, struct apple_dcp, camera_ind);
	struct drm_modeset_acquire_ctx ctx;
	struct drm_atomic_commit *state;
	struct drm_crtc_state *cs;
	struct drm_crtc *crtc;
	int ret;

	if (!READ_ONCE(ci->bound) || !dcp->crtc)
		return;
	crtc = &dcp->crtc->base;
	state = drm_atomic_commit_alloc(crtc->dev);
	if (!state)
		return;
	drm_modeset_acquire_init(&ctx, 0);
	state->acquire_ctx = &ctx;
retry:
	/*
	 * A capture can open before the DRM device's first reset gives the CRTC
	 * its state. Nothing is on the panel yet: not ready.
	 */
	ret = drm_modeset_lock(&crtc->mutex, &ctx);
	if (ret)
		goto out;
	if (!crtc->state)
		goto out;
	cs = drm_atomic_get_crtc_state(state, crtc);
	if (IS_ERR(cs)) {
		ret = PTR_ERR(cs);
		goto out;
	}
	/* Dark: the CRTC lighting again re-arms through the core. */
	ret = 0;
	if (!cs->active)
		goto out;
	/* A swap with no primary surface is dropped on H17P: present every plane again. */
	ret = drm_atomic_add_affected_planes(state, crtc);
	if (ret)
		goto out;
	ret = drm_atomic_commit(state);
out:
	if (ret == -EDEADLK) {
		drm_atomic_commit_clear(state);
		ret = drm_modeset_backoff(&ctx);
		if (!ret)
			goto retry;
	}
	if (ret)
		dev_warn(dcp->dev, "capture indicator present failed: %d\n", ret);
	drm_atomic_commit_put(state);
	drm_modeset_drop_locks(&ctx);
	drm_modeset_acquire_fini(&ctx);
}

/* ---- capture privacy provider ---- */

static struct apple_dcp *dcp_from_cp(struct capture_privacy_provider *p)
{
	return container_of(p, struct apple_dcp, camera_ind.cp);
}

/*
 * The core asks for @kinds as its request @gen, in @style. Every swap from
 * here on carries it; the kick makes sure one comes soon. A style change
 * keeps @kinds and @gen: the next swap carries the new image in place of the
 * old one, so no frame is without an indicator. Returns -ENODEV while the
 * panel is off; the request is kept and drawn in the first frame when it
 * lights.
 */
static int dcp_cp_show(struct capture_privacy_provider *p, u32 kinds, u64 gen,
		       const struct capture_privacy_look *look)
{
	enum capture_privacy_style style = look->style;

	struct apple_dcp *dcp = dcp_from_cp(p);
	struct dcp_camera_indicator *ci = &dcp->camera_ind;
	unsigned long flags;
	bool lit, bound;

	spin_lock_irqsave(&ci->lock, flags);
	ci->style = style;
	ci->want = (struct dcp_ind_presentation){
		.gen = kinds ? gen : 0,
		.mask = kinds,
		.shape = dcp_ind_shape(style, dcp_indicator_panel(dcp)),
		.dx_pt = look->dx_pt,
		.dy_pt = look->dy_pt,
	};
	lit = ci->lit;
	bound = ci->bound;
	if (bound && lit)
		schedule_work(&ci->kick);
	spin_unlock_irqrestore(&ci->lock, flags);
	if (!kinds)
		return 0;
	return ci->has_surf && bound && lit ? 0 : -ENODEV;
}

/* Whether a CRTC of this DRM device other than this display's is enabled. */
static bool dcp_cp_other_output_lit(struct capture_privacy_provider *p)
{
	struct apple_dcp *dcp = dcp_from_cp(p);
	struct drm_crtc *own = dcp->crtc ? &dcp->crtc->base : NULL;
	struct drm_crtc *crtc;
	bool lit = false;

	if (!own || !READ_ONCE(dcp->camera_ind.bound))
		return false;
	drm_for_each_crtc(crtc, own->dev) {
		if (crtc == own)
			continue;
		drm_modeset_lock(&crtc->mutex, NULL);
		lit = crtc->state && crtc->state->active;
		drm_modeset_unlock(&crtc->mutex);
		if (lit)
			break;
	}
	return lit;
}

static const struct capture_privacy_provider_ops dcp_cp_ops = {
	.show = dcp_cp_show,
	.other_output_lit = dcp_cp_other_output_lit,
};

/*
 * Whether this DCP's swaps go through the shared swap builder
 * (iomfb_template.c), the only one that fills the indicator's slot. The M4
 * backend and the native 14.7 and 26.6 backends build their own swaps.
 */
static bool dcp_indicator_backend_fills(const struct apple_dcp *dcp)
{
	return !iomfb_is_m4(dcp) && dcp->fw_compat != DCP_FIRMWARE_V_14_7 &&
	       dcp->fw_compat != DCP_FIRMWARE_V_26_6;
}

/*
 * From the DRM bind, once the CRTC exists. Every profile of the shared swap
 * builder reports its presents (H17P from the scanout snapshot, H17G and
 * older firmware from the swap completion). A display whose backend never
 * fills the slot still registers when the DT wires capture devices to it, and
 * says that it can draw no indicator: strict mode lets its microphones run
 * uncovered and refuses a gated camera. One that fills the slot but could not
 * reserve the surface is refused as unconfirmable.
 */
void dcp_indicator_bind(struct apple_dcp *dcp)
{
	struct dcp_camera_indicator *ci = &dcp->camera_ind;
	unsigned long flags;
	int ret;

	if (!ci->described || ci->cp_registered)
		return;
	/* Every allocation of a DCP must call dcp_indicator_init(). */
	if (WARN(!ci->kick.func, "%s: capture indicator not initialised\n", dev_name(dcp->dev)))
		return;
	/* Without the CRTC every capture this display serves would be refused. */
	if (WARN(!dcp->crtc, "%s: capture indicator bound before its CRTC\n", dev_name(dcp->dev)))
		return;
	spin_lock_irqsave(&ci->lock, flags);
	ci->bound = true;
	spin_unlock_irqrestore(&ci->lock, flags);
	ci->cp.panel = of_fwnode_handle(dcp->dev->of_node);
	ci->cp.ops = &dcp_cp_ops;
	if (!dcp_indicator_backend_fills(dcp))
		ci->cp.caps = CAPTURE_PRIVACY_CAP_NO_INDICATOR;
	else
		ci->cp.caps = ci->has_surf ? CAPTURE_PRIVACY_CAP_CONFIRM : 0;
	ret = capture_privacy_provider_register(&ci->cp);
	if (ret) {
		dev_warn(dcp->dev, "capture privacy provider not registered: %d\n", ret);
		return;
	}
	ci->cp_registered = true;
}

/* CRTC enable/disable: every relight re-arms the running captures in the core. */
void dcp_indicator_crtc_lit(struct apple_dcp *dcp, bool lit)
{
	struct dcp_camera_indicator *ci;
	unsigned long flags;

	if (!dcp)
		return;
	ci = &dcp->camera_ind;
	spin_lock_irqsave(&ci->lock, flags);
	ci->lit = lit;
	spin_unlock_irqrestore(&ci->lock, flags);
	if (!ci->cp_registered)
		return;
	if (lit) {
		capture_privacy_output_ready(&ci->cp);
	} else {
		dcp_indicator_publish(dcp, NULL);
		capture_privacy_output_lost(&ci->cp);
	}
}

#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
#include <kunit/test.h>

static atomic_t dcp_ind_test_notify_runs;
static atomic_t dcp_ind_test_kick_runs;

static void dcp_ind_test_notify_work(struct work_struct *work)
{
	atomic_inc(&dcp_ind_test_notify_runs);
}

static void dcp_ind_test_kick_work(struct work_struct *work)
{
	atomic_inc(&dcp_ind_test_kick_runs);
}

static void dcp_indicator_release_blocks_late_work_test(struct kunit *test)
{
	struct apple_dcp *dcp;
	struct dcp_camera_indicator *ci;
	struct dcp_indicator_frame *frame;
	struct capture_privacy_look look = {
		.style = CAPTURE_PRIVACY_STYLE_AUTO,
	};
	int ret;

	dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dcp);
	frame = kunit_kzalloc(test, sizeof(*frame), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, frame);

	dcp_indicator_init(dcp);
	ci = &dcp->camera_ind;
	INIT_WORK(&ci->notify, dcp_ind_test_notify_work);
	INIT_WORK(&ci->kick, dcp_ind_test_kick_work);

	atomic_set(&dcp_ind_test_notify_runs, 0);
	atomic_set(&dcp_ind_test_kick_runs, 0);

	frame->fb.funcs = &dcp_indicator_fb_funcs;
	frame->shown.mask = DCP_IND_MASK_CAMERA;
	frame->used_dot = true;
	frame->vis = (struct dcp_rect){ .x = 16, .y = 8, .w = 8, .h = 8 };

	/* Bound control: H17P swap completion publishes state and queues notify. */
	ci->has_surf = true;
	ci->bound = true;
	ci->lit = true;
	dcp_indicator_swap_done(dcp, &frame->fb);
	flush_work(&ci->notify);
	KUNIT_EXPECT_EQ(test, atomic_read(&dcp_ind_test_notify_runs), 1);
	KUNIT_EXPECT_EQ(test, ci->visible.state, DCP_IND_STATE_CAMERA);

	/* Unbind clears visible state and drains pending work. */
	dcp_indicator_release(dcp);
	atomic_set(&dcp_ind_test_notify_runs, 0);
	atomic_set(&dcp_ind_test_kick_runs, 0);
	KUNIT_EXPECT_FALSE(test, ci->bound);
	KUNIT_EXPECT_EQ(test, ci->visible.state, DCP_IND_STATE_OFF);

	/* Late H17P present completion after release must not publish or queue notify. */
	dcp_indicator_swap_done(dcp, &frame->fb);
	KUNIT_EXPECT_FALSE(test, work_pending(&ci->notify));
	flush_work(&ci->notify);
	KUNIT_EXPECT_EQ(test, atomic_read(&dcp_ind_test_notify_runs), 0);
	KUNIT_EXPECT_EQ(test, ci->visible.state, DCP_IND_STATE_OFF);

	/* Late direct publish (non-H17P path) after release must also stay quiet. */
	dcp_indicator_publish(dcp, frame);
	KUNIT_EXPECT_FALSE(test, work_pending(&ci->notify));
	flush_work(&ci->notify);
	KUNIT_EXPECT_EQ(test, atomic_read(&dcp_ind_test_notify_runs), 0);
	KUNIT_EXPECT_EQ(test, ci->visible.state, DCP_IND_STATE_OFF);

	/* Late dcp_cp_show() after release must not queue kick. */
	ret = dcp_cp_show(&ci->cp, DCP_IND_MASK_CAMERA, 1, &look);
	KUNIT_EXPECT_EQ(test, ret, -ENODEV);
	KUNIT_EXPECT_FALSE(test, work_pending(&ci->kick));
	flush_work(&ci->kick);
	KUNIT_EXPECT_EQ(test, atomic_read(&dcp_ind_test_kick_runs), 0);
}

static struct kunit_case dcp_indicator_release_test_cases[] = {
	KUNIT_CASE(dcp_indicator_release_blocks_late_work_test),
	{}
};

static struct kunit_suite dcp_indicator_release_test_suite = {
	.name = "apple-dcp-indicator-release",
	.test_cases = dcp_indicator_release_test_cases,
};

kunit_test_suite(dcp_indicator_release_test_suite);
#endif
