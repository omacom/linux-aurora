// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2021 Alyssa Rosenzweig */
/* Based on meson driver which is
 * Copyright (C) 2016 BayLibre, SAS
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 * Copyright (C) 2015 Amlogic, Inc. All rights reserved.
 * Copyright (C) 2014 Endless Mobile
 */

#include <linux/soc/apple/j613-display.h>
#include <kunit/visibility.h>
#include <linux/aperture.h>
#include <linux/capture_privacy.h>
#include <linux/component.h>
#include <linux/completion.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/of_graph.h>
#include <linux/of_platform.h>
#include <linux/ratelimit.h>
#include <linux/workqueue.h>
#include <linux/soc/apple/dp-tunnel.h>
#include <linux/soc/apple/display.h>
#include <linux/soc/apple/t8132.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_uapi.h>
#include <drm/drm_blend.h>
#include <drm/drm_client_event.h>
#include <drm/clients/drm_client_setup.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_crtc.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_dumb_buffers.h>
#include <drm/drm_fb_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_file.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_mode.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_module.h>
#include <drm/drm_of.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>
#include <drm/drm_fixed.h>
#include <linux/pm.h>
#include <linux/suspend.h>

#include "apple_boot_display.h"
#include "apple_resume.h"
#include "dcp-hdr-metadata.h"
#include "dcp-scale.h"
#include "dcp.h"
#include "dcp-ddc.h"
#include "dcp-hdcp-drv.h"
#include "plane.h"
#include "iomfb_m4.h"
#include "iomfb_v27.h"
#include "t8132_ext_drm.h"

#define DRIVER_NAME     "apple"
#define DRIVER_DESC     "Apple display controller DRM driver"

#define MAX_COPROCESSORS 8

struct apple_drm_private {
	struct drm_device drm;
	/*
	 * A T6041 panel refused the takeover trial: the boot framebuffer keeps
	 * the screen, the DRM device stays unregistered and its DCPs running.
	 */
	bool aborted;
	/* This suspend found every firmware already stopped. */
	bool s2r_skipped;
	/* A dark wake left the outputs as the suspend did, for the next resume. */
	bool dark_held;
	/* The "notch" connector property, on panels with notch rows (dcp-notch.h). */
	struct drm_property *notch_prop;
	/* "underscan" and its borders, on external outputs. */
	struct drm_property *underscan_prop;
	struct drm_property *underscan_hborder_prop;
	struct drm_property *underscan_vborder_prop;
	/* Re-probe after a "notch" change: userspace and the console. */
	struct work_struct notch_hotplug;
	/* The console took the display back: it re-probes its notch-free modes. */
	struct work_struct notch_console;
	/*
	 * The console's first probe ran while a DRM master was offered the
	 * full panel: its modes are not its notch-free surface's until it
	 * re-probes, which the next master drop asks for, once.
	 */
	bool notch_console_stale;
	/* On apple_drm_pm_list while bound, for the system-sleep notifier. */
	struct list_head pm_node;
	/* The notifier's output restore, run outside apple_drm_pm_lock. */
	struct work_struct pm_resume_work;
	bool hib_thaw_skipped;
};

static struct apple_drm_private *to_apple_drm(struct drm_device *drm)
{
	return container_of(drm, struct apple_drm_private, drm);
}

enum apple_underscan {
	APPLE_UNDERSCAN_OFF,
	APPLE_UNDERSCAN_ON,
	APPLE_UNDERSCAN_AUTO,	/* off: an overscanning sink is not detected */
};

/* A connector state with the "notch" and "underscan" properties. */
struct apple_connector_state {
	struct drm_connector_state base;
	u8 notch;	/* enum dcp_notch_policy */
	u8 underscan;	/* enum apple_underscan */
	u8 underscan_hborder;
	u8 underscan_vborder;
};

static struct apple_connector_state *
to_apple_connector_state(const struct drm_connector_state *state)
{
	return container_of(state, struct apple_connector_state, base);
}

static const struct drm_connector_funcs apple_connector_funcs;
static const struct drm_connector_helper_funcs apple_connector_helper_funcs;

/* The internal panel pipeline behind @connector, if present. */
static struct apple_dcp *apple_connector_panel_dcp(struct drm_connector *connector)
{
	struct platform_device *pdev;
	struct apple_dcp *dcp;

	if (connector->funcs != &apple_connector_funcs)
		return NULL;
	pdev = READ_ONCE(to_apple_connector(connector)->dcp);
	dcp = pdev ? platform_get_drvdata(pdev) : NULL;

	return connector->connector_type == DRM_MODE_CONNECTOR_eDP ? dcp : NULL;
}

/* Only the runtime notch controls require dynamic notch support. */
static struct apple_dcp *apple_connector_notch_dcp(struct drm_connector *connector)
{
	struct apple_dcp *dcp = apple_connector_panel_dcp(connector);

	return dcp && dcp->notch_rows && dcp_notch_dynamic(dcp) ? dcp : NULL;
}

static int apple_drm_pm_notify(struct notifier_block *nb, unsigned long action, void *data);
#ifdef CONFIG_PM_SLEEP
static void apple_drm_pm_resume_work(struct work_struct *work);
#endif

/*
 * One system-sleep notifier for every bound display subsystem (and for the
 * T8132 external outputs), registered at module init. Registering it from the
 * component bind would take the PM notifier chain's rwsem under
 * component_mutex, while a PM notifier that takes a lock held around a
 * component_add() (as the Apple CIO driver's does with its device lock, which
 * it holds while populating the NHI) closes a cycle: component_mutex ->
 * pm_chain_head.rwsem -> acio->lock -> component_mutex.
 *
 * apple_drm_pm_lock is a leaf: it guards apple_drm_pm_list only, and nothing
 * else is taken under it. At PM_POST_SUSPEND the notifier queues each
 * device's restore (pm_resume_work) on apple_drm_pm_wq under it; the restore
 * itself, which takes the hotplug, modeset and DCP locks, runs from the work.
 * PM_POST_SUSPEND comes after user space is thawed, as before. The next
 * PM_SUSPEND_PREPARE flushes the queue, outside the lock, so a restore never
 * overlaps the next suspend, and apple_drm_uninit() cancels its device's
 * after taking it off the list.
 */
static DEFINE_MUTEX(apple_drm_pm_lock);
static LIST_HEAD(apple_drm_pm_list);
/* Ordered, so the next suspend's PM_SUSPEND_PREPARE can wait for every restore. */
static struct workqueue_struct *apple_drm_pm_wq;
/*
 * Below the DCPs' own notifiers (dcp_s2r_pm_register(), priority 0), whatever
 * the probe order: the chain runs higher priorities first and appends equal
 * ones, and a DCP that defers past module init would otherwise come after
 * this one. At PM_POST_SUSPEND a DCPEXT's dark-wake firmware restart then
 * still finishes before the restore here is queued, and a DCP that refuses
 * PM_SUSPEND_PREPARE rolls back only the notifiers before it, as at bind.
 */
static struct notifier_block apple_drm_pm_nb = {
	.notifier_call = apple_drm_pm_notify,
	.priority = -1,
};

/* Component readiness is later than platform probe/bind. */
static DEFINE_MUTEX(apple_drm_display_lock);
#define APPLE_DRM_PUBLISHED_MAX 8
static struct device *apple_drm_published[APPLE_DRM_PUBLISHED_MAX];

static int apple_drm_display_publish(struct device *dev)
{
	int free_slot = -1;
	int i;

	if (!dev->of_node)
		return 0;
	guard(mutex)(&apple_drm_display_lock);
	for (i = 0; i < ARRAY_SIZE(apple_drm_published); i++) {
		if (apple_drm_published[i] == dev)
			return 0;
		if (apple_drm_published[i] &&
		    apple_drm_published[i]->of_node == dev->of_node)
			return -EBUSY;
		if (!apple_drm_published[i] && free_slot < 0)
			free_slot = i;
	}
	if (free_slot < 0)
		return -ENOSPC;
	apple_drm_published[free_slot] = get_device(dev);
	return 0;
}

static void apple_drm_display_withdraw(struct device *dev)
{
	struct device *old = NULL;
	int i;

	scoped_guard(mutex, &apple_drm_display_lock) {
		for (i = 0; i < ARRAY_SIZE(apple_drm_published); i++) {
			if (apple_drm_published[i] == dev) {
				old = apple_drm_published[i];
				apple_drm_published[i] = NULL;
				break;
			}
		}
	}
	put_device(old);
}

/* Initial G15/G16 firmware startup must follow successful native display setup.
 * The component's device lock does not serialize component bind/unbind, so
 * publish separately. This lock protects only publication and a device link;
 * no display calls or firmware RPC run while it is held.
 */
int apple_drm_link_device(struct device *consumer,
			  const struct device_node *display_node)
{
	struct device_link *link;
	int i;

	if (!consumer || !consumer->of_node || !display_node)
		return -EINVAL;
	guard(mutex)(&apple_drm_display_lock);
	for (i = 0; i < ARRAY_SIZE(apple_drm_published); i++) {
		if (apple_drm_published[i] &&
		    apple_drm_published[i]->of_node == display_node) {
			link = device_link_add(consumer, apple_drm_published[i],
					       DL_FLAG_AUTOREMOVE_CONSUMER);
			return link ? 0 : -EINVAL;
		}
	}
	return -EPROBE_DEFER;
}
EXPORT_SYMBOL_GPL(apple_drm_link_device);

DEFINE_DRM_GEM_DMA_FOPS(apple_fops);

#define DART_PAGE_SIZE 16384

VISIBLE_IF_KUNIT int apple_drm_size_dumb(struct drm_device *drm,
					 struct drm_mode_create_dumb *args)
{
	return drm_mode_size_dumb(drm, args, 64, PAGE_ALIGN(DART_PAGE_SIZE));
}

static int apple_drm_gem_dumb_create(struct drm_file *file_priv,
				     struct drm_device *drm,
				     struct drm_mode_create_dumb *args)
{
	int ret;

	ret = apple_drm_size_dumb(drm, args);
	if (ret)
		return ret;

	return drm_gem_dma_dumb_create_internal(file_priv, drm, args);
}

/*
 * A T8122 dcpext mirrors framebuffers into its own display DART domain.
 * Remove a buffer's mirror before its pages and its DVA are released.
 */
static void apple_drm_gem_free(struct drm_gem_object *gem)
{
	struct drm_crtc *crtc;

	drm_for_each_crtc(crtc, gem->dev) {
		if (t8132_ext_crtc(crtc))
			continue;
		dcp_fb_unmirror(to_apple_crtc(crtc)->dcp, to_drm_gem_dma_obj(gem));
	}
	drm_gem_dma_object_free(gem);
}

static const struct drm_gem_object_funcs apple_drm_gem_funcs = {
	.free		= apple_drm_gem_free,
	.print_info	= drm_gem_dma_object_print_info,
	.get_sg_table	= drm_gem_dma_object_get_sg_table,
	.vmap		= drm_gem_dma_object_vmap,
	.mmap		= drm_gem_dma_object_mmap,
	.vm_ops		= &drm_gem_dma_vm_ops,
};

static struct drm_gem_object *apple_drm_gem_create_object(struct drm_device *drm,
							  size_t size)
{
	struct drm_gem_dma_object *obj = kzalloc_obj(*obj);

	if (!obj)
		return ERR_PTR(-ENOMEM);
	obj->base.funcs = &apple_drm_gem_funcs;
	return &obj->base;
}

#ifdef CONFIG_DRM_FBDEV_EMULATION
static int apple_drm_fbdev_probe(struct drm_fb_helper *helper,
				 struct drm_fb_helper_surface_size *sizes)
{
	struct drm_crtc *crtc;

	drm_for_each_crtc(crtc, helper->dev) {
		struct apple_dcp *dcp;

		if (t8132_ext_crtc(crtc))
			continue;
		dcp = platform_get_drvdata(to_apple_crtc(crtc)->dcp);
		if (dcp->fw_compat == DCP_FIRMWARE_H17P ||
		    dcp->fw_compat == DCP_FIRMWARE_V_27_0 ||
		    iomfb_is_m4(dcp)) {
			/*
			 * H17P, firmware 27 and M4 (26.6.2) apply the stored
			 * fourth byte as straight alpha: an XRGB console with
			 * X = 0 stays black. ARGB makes fbcon write it opaque.
			 */
			sizes->surface_bpp = 32;
			sizes->surface_depth = 32;
			break;
		}
	}

	/*
	 * The console never draws under a panel's notch: its surface is the
	 * notch-free geometry, so every later probe of the fbdev client, which
	 * is bounded by its surface, picks the notch-free modes.  Its first probe
	 * normally ran with no DRM master and picked them already; this covers
	 * a boot splash that held master then.
	 */
	drm_for_each_crtc(crtc, helper->dev) {
		struct apple_dcp *dcp;
		u32 rows;

		if (t8132_ext_crtc(crtc))
			continue;
		dcp = platform_get_drvdata(to_apple_crtc(crtc)->dcp);
		rows = READ_ONCE(dcp->notch_panel_rows);
		if (!dcp->notch_rows || !dcp_notch_dynamic(dcp) || !rows ||
		    sizes->surface_height != rows)
			continue;
		sizes->surface_height -= dcp->notch_rows;
		sizes->fb_height = min(sizes->fb_height, sizes->surface_height);
		WRITE_ONCE(to_apple_drm(helper->dev)->notch_console_stale, true);
		break;
	}

	return drm_fbdev_dma_driver_fbdev_probe(helper, sizes);
}
#endif

/*
 * Who owns the display decides the notch geometry offered (dcp-notch.h): a
 * DRM master gets the policy, the console gets notch-free modes.  Every
 * probe of the console after its first is bounded by its notch-free surface
 * and so picks notch-free modes whoever owns the device; only a first probe
 * under a master offered the full panel (a boot splash) leaves it with full
 * modes, and the first master drop after that has it re-probe.  Other drops
 * (greeter to session, user switch) leave the console alone.  When a master
 * comes back, it is offered the policy's geometry at its next probe, and its
 * own mode, full or notch-free, is a fast switch either way.
 */
static void apple_drm_notch_owner(struct drm_device *drm, bool owned)
{
	struct drm_crtc *crtc;
	bool notch = false;

	drm_for_each_crtc(crtc, drm) {
		struct apple_dcp *dcp;

		if (t8132_ext_crtc(crtc))
			continue;
		dcp = platform_get_drvdata(to_apple_crtc(crtc)->dcp);
		if (!dcp || !dcp->notch_rows || !dcp_notch_dynamic(dcp))
			continue;
		WRITE_ONCE(dcp->notch_owned, owned);
		notch = true;
	}
	/* master_drop() runs under master_mutex, which the console's restore takes. */
	if (notch && !owned && !drm_dev_is_unplugged(drm) &&
	    xchg(&to_apple_drm(drm)->notch_console_stale, false))
		schedule_work(&to_apple_drm(drm)->notch_console);
}

static void apple_drm_master_set(struct drm_device *drm, struct drm_file *file,
				 bool from_open)
{
	apple_drm_notch_owner(drm, true);
}

static void apple_drm_master_drop(struct drm_device *drm, struct drm_file *file)
{
	apple_drm_notch_owner(drm, false);
}

static void apple_drm_notch_console(struct work_struct *work)
{
	struct drm_device *drm = &container_of(work, struct apple_drm_private,
					       notch_console)->drm;
	int idx;

	if (!drm_dev_enter(drm, &idx))
		return;
	drm_client_dev_hotplug(drm);
	drm_dev_exit(idx);
}

static void apple_drm_notch_hotplug(struct work_struct *work)
{
	struct drm_device *drm = &container_of(work, struct apple_drm_private,
					       notch_hotplug)->drm;
	int idx;

	if (!drm_dev_enter(drm, &idx))
		return;
	drm_kms_helper_hotplug_event(drm);
	drm_dev_exit(idx);
}

/*
 * HDR is asked for by the compositor that set it, but connector properties
 * outlive their client.  When it exits, the next client (Plymouth at
 * shutdown, the fbdev console) would inherit HDR_OUTPUT_METADATA and BT.2020
 * and have its SDR frames shown as PQ, at the panel's peak.  So when a
 * former master closes and no client has taken over, take its outputs back
 * to SDR the way an HDR-off commit from it would.  A master that only drops
 * master for a VT switch keeps its state: it comes back without resending
 * it.
 */
static void apple_drm_reset_hdr(struct drm_device *dev)
{
	struct drm_modeset_acquire_ctx ctx;
	struct drm_connector_list_iter iter;
	struct drm_atomic_commit *state;
	struct drm_connector *conn;
	bool changed;
	int ret;

	drm_modeset_acquire_init(&ctx, 0);
	state = drm_atomic_commit_alloc(dev);
	if (!state)
		goto out_ctx;
	state->acquire_ctx = &ctx;
retry:
	changed = false;
	ret = drm_modeset_lock(&dev->mode_config.connection_mutex, &ctx);
	if (ret)
		goto out;
	drm_connector_list_iter_begin(dev, &iter);
	drm_for_each_connector_iter(conn, &iter) {
		struct drm_connector_state *cs = conn->state;
		u8 default_bpc = conn->max_bpc_property ? 12 : 0;

		if (!cs->crtc || (!cs->hdr_output_metadata &&
				  cs->colorspace == DRM_MODE_COLORIMETRY_DEFAULT &&
				  cs->color_format == DRM_CONNECTOR_COLOR_FORMAT_AUTO &&
				  cs->hdmi.broadcast_rgb == DRM_HDMI_BROADCAST_RGB_AUTO &&
				  (!default_bpc || cs->max_requested_bpc == default_bpc)))
			continue;
		cs = drm_atomic_get_connector_state(state, conn);
		if (IS_ERR(cs)) {
			ret = PTR_ERR(cs);
			break;
		}
		drm_property_blob_put(cs->hdr_output_metadata);
		cs->hdr_output_metadata = NULL;
		cs->colorspace = DRM_MODE_COLORIMETRY_DEFAULT;
		cs->color_format = DRM_CONNECTOR_COLOR_FORMAT_AUTO;
		cs->hdmi.broadcast_rgb = DRM_HDMI_BROADCAST_RGB_AUTO;
		if (default_bpc)
			cs->max_requested_bpc = default_bpc;
		changed = true;
	}
	drm_connector_list_iter_end(&iter);
	if (!ret && changed)
		ret = drm_atomic_commit(state);
out:
	if (ret == -EDEADLK) {
		drm_atomic_commit_clear(state);
		drm_modeset_backoff(&ctx);
		goto retry;
	}
	if (ret)
		drm_warn(dev, "HDR output state kept after the DRM master left (%d)\n",
			 ret);
	drm_atomic_commit_put(state);
out_ctx:
	drm_modeset_drop_locks(&ctx);
	drm_modeset_acquire_fini(&ctx);
}

/*
 * A compositor or boot splash is closing the device.  drm_release() has
 * already taken its file off the file list, so the Type-C fabric can tell
 * whether any other one still has the device open.
 */
static void apple_drm_postclose(struct drm_device *drm, struct drm_file *file)
{
	bool unowned;

	if (!file->was_master)
		return;
	dcp_typec_reorder();
	mutex_lock(&drm->master_mutex);
	unowned = !drm->master;
	mutex_unlock(&drm->master_mutex);
	if (unowned)
		apple_drm_reset_hdr(drm);
}

static const struct drm_driver apple_drm_driver = {
	DRM_GEM_DMA_DRIVER_OPS_WITH_DUMB_CREATE(apple_drm_gem_dumb_create),
#ifdef CONFIG_DRM_FBDEV_EMULATION
	.fbdev_probe		= apple_drm_fbdev_probe,
#else
	DRM_FBDEV_DMA_DRIVER_OPS,
#endif
	.postclose		= apple_drm_postclose,
	.gem_create_object	= apple_drm_gem_create_object,
	.master_set		= apple_drm_master_set,
	.master_drop		= apple_drm_master_drop,
	.name			= DRIVER_NAME,
	.desc			= DRIVER_DESC,
	.major			= 1,
	.minor			= 0,
	.driver_features	= DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC | DRIVER_SYNCOBJ | DRIVER_SYNCOBJ_TIMELINE,
	.fops			= &apple_fops,
};

enum drm_connector_status
apple_connector_detect(struct drm_connector *connector, bool force)
{
	struct apple_connector *apple_connector = to_apple_connector(connector);

	if (connector->force == DRM_FORCE_ON || connector->force == DRM_FORCE_ON_DIGITAL)
		return connector_status_connected;
	if (connector->force == DRM_FORCE_OFF)
		return connector_status_disconnected;
	if (dcp_connector_connected(apple_connector)) {
		if (force)
			dcp_clamshell_probed(apple_connector, true);
		return connector_status_connected;
	}
	if (force) {
		dcp_typec_probe_dropped(apple_connector);
		dcp_clamshell_probed(apple_connector, false);
	}
	return connector_status_disconnected;
}

void apple_connector_queue_release_crtc(struct apple_connector *apple_connector)
{
	if (!apple_connector->port_encoder)
		return;
	schedule_work(&apple_connector->release_crtc_wq);
}

static void apple_connector_oob_hotplug(struct drm_connector *connector,
					enum drm_connector_status status)
{
	struct apple_connector *apple_connector = to_apple_connector(connector);

	if (status == connector_status_connected)
		dcp_dptx_connect_oob(apple_connector->dcp, 0);
	else if (status == connector_status_disconnected)
		dcp_dptx_unplug_oob(apple_connector->dcp, 0);
	else if (status == connector_status_unknown)
		dcp_retrain_oob(apple_connector);
	else
		dev_err(&apple_connector->dcp->dev, "unexpected connector status"
			":0x%x in oob_hotplug event\n", (u32)status);
}

/* The fabric hold is optional at link time, see dcp.h. */
static int apple_drm_fabric_hold(void)
{
	typeof(&apple_pmgr_fabric_hold) hold = symbol_get(apple_pmgr_fabric_hold);
	int ret;

	if (!hold)
		return 0;
	ret = hold();
	symbol_put(apple_pmgr_fabric_hold);
	return ret;
}

static void apple_drm_fabric_release(void)
{
	typeof(&apple_pmgr_fabric_release) release =
		symbol_get(apple_pmgr_fabric_release);

	if (!release)
		return;
	release();
	symbol_put(apple_pmgr_fabric_release);
}

static void apple_crtc_atomic_enable(struct drm_crtc *crtc,
				     struct drm_atomic_commit *commit)
{
	struct apple_crtc *apple_crtc = to_apple_crtc(crtc);
	struct apple_dcp *dcp = platform_get_drvdata(apple_crtc->dcp);
	struct drm_crtc_state *crtc_state;
	bool locked;
	int ret;

	crtc_state = drm_atomic_get_new_crtc_state(commit, crtc);
	locked = false;
	ret = to_apple_atomic_state(commit)->failed_routes & drm_crtc_mask(crtc) ?
		-EIO : dcp_typec_follow_crtc(crtc, commit, &locked);
	/* A failed move must never power or program another sink's pipeline. */
	if (ret || !dcp_crtc_route_ready(crtc, commit, false))
		goto failed;

	if (crtc_state->active && dcp_crtc_needs_route_start(dcp)) {
		/* Establish the link/catalog before powering the assigned IOMFB. */
		ret = dcp_typec_prepare_route(dcp);
		if (ret)
			goto failed;
	}
	if (crtc_state->active && !dcp_crtc_route_ready(crtc, commit, true))
		goto failed;
	if (crtc_state->active && !dcp->main_display && !apple_crtc->fabric_held) {
		/* Raise the fabric before external scanout starts. */
		if (apple_drm_fabric_hold())
			dev_warn(dcp->dev, "fabric raise not confirmed before scanout\n");
		apple_crtc->fabric_held = true;
	}
	if (crtc_state->active &&
	    (crtc_state->active_changed || dcp_crtc_needs_route_start(dcp) ||
	     dcp_external_pipe_off(apple_crtc->dcp))) {
		/* The HPD of the link dcp_poweron() reconnects precedes our mode set. */
		WRITE_ONCE(dcp->typec_enable_pending, true);
		ret = dcp_poweron(apple_crtc->dcp);
		if (ret)
			goto failed;
		crtc_state->color_mgmt_changed = true;
	} else if (crtc_state->active && drm_atomic_crtc_needs_modeset(crtc_state)) {
		/* A cable generation can change while the CRTC stays active. */
		ret = dcp_external_recover(to_apple_crtc(crtc)->dcp);
		if (ret)
			goto failed;
	}
	if (crtc_state->active) {
		ret = dcp_crtc_atomic_modeset(crtc, commit);
		if (ret) {
			if (dcp_is_ext26(dcp))
				goto failed;
			dcp_drm_crtc_error(apple_crtc, crtc_state, ret);
		}
	}
	/* The mode set of the enable has run: a sink still without one has a bad link. */
	WRITE_ONCE(dcp->typec_enable_pending, false);
	dcp_typec_follow_done(locked);
	/* Lit again: the capture privacy core re-arms what is running. */
	if (crtc_state->active)
		dcp_indicator_crtc_lit(dcp, true);
	return;

failed:
	if (!ret)
		ret = -EAGAIN;
	dcp_mode_invalidate(&dcp->mode_state);
	dev_err(dcp->dev, "CRTC route unavailable (%d); modeset deferred\n", ret);
	/* Flush completes any pending flip without issuing a firmware swap. */
	schedule_work(&dcp->vblank_wq);
	WRITE_ONCE(dcp->typec_enable_pending, false);
	if (dcp->connector)
		dcp_route_failure_notify(dcp->connector);
	dcp_typec_follow_done(locked);
}

static void apple_crtc_atomic_disable(struct drm_crtc *crtc,
				      struct drm_atomic_commit *commit)
{
	struct drm_crtc_state *crtc_state;
	struct apple_crtc *apple_crtc = to_apple_crtc(crtc);

	crtc_state = drm_atomic_get_new_crtc_state(commit, crtc);

	if (crtc_state->active_changed && !crtc_state->active) {
		dcp_indicator_crtc_lit(platform_get_drvdata(apple_crtc->dcp), false);
		dcp_poweroff(apple_crtc->dcp);
		if (apple_crtc->fabric_held) {
			apple_crtc->fabric_held = false;
			apple_drm_fabric_release();
		}
	}

	if (iomfb_is_m4(platform_get_drvdata(apple_crtc->dcp)) &&
	    iomfb_m4_error(platform_get_drvdata(apple_crtc->dcp))) {
		dcp_drm_crtc_error(apple_crtc, crtc_state, -EIO);
		return;
	}

	if (crtc_state->event && !crtc_state->active) {
		spin_lock_irq(&crtc->dev->event_lock);
		drm_crtc_send_vblank_event(crtc, crtc_state->event);
		spin_unlock_irq(&crtc->dev->event_lock);

		crtc_state->event = NULL;
	}
}

static void apple_crtc_atomic_begin(struct drm_crtc *crtc,
				    struct drm_atomic_commit *commit)
{
	struct apple_crtc *apple_crtc = to_apple_crtc(crtc);
	struct drm_crtc_state *new = drm_atomic_get_new_crtc_state(commit, crtc);
	unsigned long flags;

	if (new->event) {
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		apple_crtc->event = new->event;
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
		new->event = NULL;
	}
}

static void apple_crtc_cleanup(struct drm_crtc *crtc)
{
	drm_crtc_cleanup(crtc);
	kfree(to_apple_crtc(crtc));
}

static int apple_crtc_parse_crc_source(const char *source, bool *enabled)
{
	int ret = 0;

	if (!source) {
		*enabled = false;
	} else if (strcmp(source, "auto") == 0) {
		*enabled = true;
	} else {
		*enabled = false;
		ret = -EINVAL;
	}

	return ret;
}

static int apple_crtc_set_crc_source(struct drm_crtc *crtc, const char *source)
{
	bool enabled = false;

	int ret = apple_crtc_parse_crc_source(source, &enabled);

	if (!ret)
		ret = dcp_set_crc(crtc, enabled);

	return ret;
}

static int apple_crtc_verify_crc_source(struct drm_crtc *crtc,
					const char *source,
					size_t *values_cnt)
{
	bool enabled;
	struct apple_dcp *dcp = platform_get_drvdata(to_apple_crtc(crtc)->dcp);

	if (iomfb_is_m4(dcp)) {
		*values_cnt = 0;
		return source ? -EOPNOTSUPP : 0;
	}

	if (apple_crtc_parse_crc_source(source, &enabled) < 0) {
		pr_warn("dcp: Invalid CRC source name %s\n", source);
		return -EINVAL;
	}

	*values_cnt = 1;

	return 0;
}

static const char * const apple_crtc_crc_sources[] = {"auto"};

static const char *const * apple_crtc_get_crc_sources(struct drm_crtc *crtc,
						      size_t *count)
{
	struct apple_dcp *dcp = platform_get_drvdata(to_apple_crtc(crtc)->dcp);

	if (iomfb_is_m4(dcp)) {
		*count = 0;
		return NULL;
	}
	*count = ARRAY_SIZE(apple_crtc_crc_sources);
	return apple_crtc_crc_sources;
}

static const struct drm_crtc_funcs apple_crtc_funcs = {
	.atomic_destroy_state	= drm_atomic_helper_crtc_destroy_state,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.destroy		= apple_crtc_cleanup,
	.page_flip		= drm_atomic_helper_page_flip,
	.reset			= drm_atomic_helper_crtc_reset,
	.set_config             = drm_atomic_helper_set_config,
	.set_crc_source		= apple_crtc_set_crc_source,
	.verify_crc_source	= apple_crtc_verify_crc_source,
	.get_crc_sources	= apple_crtc_get_crc_sources,

};

static struct drm_atomic_commit *apple_atomic_state_alloc(struct drm_device *dev)
{
	struct apple_atomic_state *state = kzalloc_obj(*state);

	if (!state)
		return NULL;
	if (drm_atomic_commit_init(dev, &state->base)) {
		kfree(state);
		return NULL;
	}
	return &state->base;
}

static void apple_atomic_state_clear(struct drm_atomic_commit *state)
{
	drm_atomic_commit_default_clear(state);
	to_apple_atomic_state(state)->failed_routes = 0;
}

static void apple_atomic_state_free(struct drm_atomic_commit *state)
{
	drm_atomic_commit_default_release(state);
	kfree(to_apple_atomic_state(state));
}

/*
 * A plane's in-fence (its buffer's implicit write fence, or the compositor's
 * IN_FENCE_FD) is waited for at most this long per commit. The helpers wait
 * for it without a timeout: a GPU fence that never signals, after a GPU
 * recovery for example, leaves the commit worker asleep for good. No later
 * frame reaches the display, the commit's flip event never comes, and every
 * later nonblocking commit fails with -EBUSY. One second is many frames even
 * at the panel's slowest refresh; past it the buffer is scanned out as it is,
 * so a GPU bug costs a stale or torn frame instead of the panel.
 */
#define APPLE_PLANE_FENCE_TIMEOUT_MS	1000

static void apple_warn_fence_timeout(struct drm_device *dev,
				     struct drm_plane *plane,
				     struct dma_fence *fence)
{
	static DEFINE_RATELIMIT_STATE(rs, 60 * HZ, 1);
	const char __rcu *driver;
	const char __rcu *timeline;

	if (!__ratelimit(&rs))
		return;
	rcu_read_lock();
	driver = dma_fence_driver_name(fence);
	timeline = dma_fence_timeline_name(fence);
	drm_warn(dev,
		 "[PLANE:%d:%s] in-fence %s:%s seqno %llu not signalled after %u ms, scanning out without it\n",
		 plane->base.id, plane->name, rcu_dereference(driver),
		 rcu_dereference(timeline), fence->seqno,
		 APPLE_PLANE_FENCE_TIMEOUT_MS);
	rcu_read_unlock();
}

/* As the helpers do: the GPU may finish the frame sooner knowing the vblank. */
static void apple_set_fence_deadline(struct drm_atomic_commit *state)
{
	struct drm_crtc_state *new_crtc_state;
	struct drm_plane_state *new_plane_state;
	struct drm_plane *plane;
	struct drm_crtc *crtc;
	ktime_t vbltime = 0;
	int i;

	for_each_new_crtc_in_state(state, crtc, new_crtc_state, i) {
		ktime_t v;

		if (drm_atomic_crtc_needs_modeset(new_crtc_state) ||
		    !new_crtc_state->active ||
		    drm_crtc_next_vblank_start(crtc, &v))
			continue;
		if (!vbltime || ktime_before(v, vbltime))
			vbltime = v;
	}
	if (!vbltime)
		return;
	for_each_new_plane_in_state(state, plane, new_plane_state, i)
		if (new_plane_state->fence)
			dma_fence_set_deadline(new_plane_state->fence, vbltime);
}

/*
 * drm_atomic_helper_wait_for_fences() with one bound for all of the commit's
 * planes (APPLE_PLANE_FENCE_TIMEOUT_MS). A fence that does not signal in time
 * is dropped. Before the swap (blocking commits) the wait is interruptible,
 * as the helper's is.
 */
static int apple_wait_for_fences(struct drm_device *dev,
				 struct drm_atomic_commit *state,
				 bool pre_swap)
{
	unsigned long deadline =
		jiffies + msecs_to_jiffies(APPLE_PLANE_FENCE_TIMEOUT_MS);
	struct drm_plane_state *new_plane_state;
	struct drm_plane *plane;
	int i;

	apple_set_fence_deadline(state);

	for_each_new_plane_in_state(state, plane, new_plane_state, i) {
		struct dma_fence *fence = new_plane_state->fence;
		long left, ret;

		if (!fence)
			continue;

		WARN_ON(!new_plane_state->fb);

		left = max_t(long, (long)(deadline - jiffies), 0);
		ret = dma_fence_wait_timeout(fence, pre_swap, left);
		if (ret < 0)
			return ret;
		if (!ret)
			apple_warn_fence_timeout(dev, plane, fence);

		dma_fence_put(fence);
		new_plane_state->fence = NULL;
	}

	return 0;
}

/*
 * A flip DCP did not complete within the helper's 10 s
 * (drm_atomic_helper_wait_for_flip_done() gave up) leaves its event pending.
 * A compositor waits for that event before it commits again, so send it now,
 * with -ETIMEDOUT on its out-fence, and the next commit can go ahead. A swap
 * completion that still comes later finds no event.
 */
static void apple_fail_lost_flips(struct drm_atomic_commit *state)
{
	for (int i = 0; i < state->dev->mode_config.num_crtc; i++) {
		struct drm_crtc_commit *commit = state->crtcs[i].commit;
		struct drm_crtc *crtc = state->crtcs[i].ptr;

		if (!crtc || !commit || t8132_ext_crtc(crtc) ||
		    completion_done(&commit->flip_done))
			continue;
		dcp_drm_crtc_flip_lost(to_apple_crtc(crtc), &commit->flip_done,
				       -ETIMEDOUT);
	}
}

static void apple_atomic_commit_tail(struct drm_atomic_commit *state);

/* The helper's commit_tail() with the bounded fence wait. */
static void apple_commit_tail(struct drm_atomic_commit *state)
{
	apple_wait_for_fences(state->dev, state, false);
	drm_atomic_helper_wait_for_dependencies(state);
	apple_atomic_commit_tail(state);
	drm_atomic_helper_commit_cleanup_done(state);
	drm_atomic_commit_put(state);
}

static void apple_commit_work(struct work_struct *work)
{
	apple_commit_tail(container_of(work, struct drm_atomic_commit,
				       commit_work));
}

/*
 * Whether the picture on @crtc is inset, with the requested borders. Takes the
 * connector from @commit, or the committed one that @dcp drives.
 */
bool apple_commit_underscan(struct apple_dcp *dcp, struct drm_crtc *crtc,
			    struct drm_atomic_commit *commit,
			    u32 *hborder, u32 *vborder)
{
	struct drm_connector_state *new;
	struct apple_connector *aconn;
	struct drm_connector *conn;
	int i;

	for_each_new_connector_in_state(commit, conn, new, i) {
		struct apple_connector_state *s = to_apple_connector_state(new);

		if (new->crtc != crtc || conn->funcs != &apple_connector_funcs)
			continue;
		if (hborder)
			*hborder = s->underscan_hborder;
		if (vborder)
			*vborder = s->underscan_vborder;
		return s->underscan == APPLE_UNDERSCAN_ON;
	}

	aconn = dcp ? READ_ONCE(dcp->connector) : NULL;
	if (!aconn)
		return false;
	if (hborder)
		*hborder = READ_ONCE(aconn->underscan_hborder);
	if (vborder)
		*vborder = READ_ONCE(aconn->underscan_vborder);
	return READ_ONCE(aconn->underscan);
}

static void apple_commit_connector_underscan(struct drm_atomic_commit *state)
{
	struct drm_connector_state *new;
	struct drm_connector *conn;
	int i;

	for_each_new_connector_in_state(state, conn, new, i) {
		struct apple_connector_state *s = to_apple_connector_state(new);
		struct apple_connector *aconn = to_apple_connector(conn);

		if (conn->funcs != &apple_connector_funcs)
			continue;
		WRITE_ONCE(aconn->underscan_hborder, s->underscan_hborder);
		WRITE_ONCE(aconn->underscan_vborder, s->underscan_vborder);
		WRITE_ONCE(aconn->underscan, s->underscan == APPLE_UNDERSCAN_ON);
	}
}

static void apple_commit_scaling_mode(struct drm_atomic_commit *state)
{
	struct drm_connector_state *new;
	struct drm_connector *conn;
	int i;

	for_each_new_connector_in_state(state, conn, new, i) {
		struct platform_device *crtc_pdev, *owner;
		struct apple_dcp *dcp;

		if (!conn->scaling_mode_property)
			continue;
		WRITE_ONCE(to_apple_connector(conn)->scaling_mode,
			   new->scaling_mode);
		if (!new->crtc || t8132_ext_crtc(new->crtc))
			continue;
		crtc_pdev = to_apple_crtc(new->crtc)->dcp;
		dcp = crtc_pdev ? platform_get_drvdata(crtc_pdev) : NULL;
		if (!dcp || !dcp_scaling_supported(dcp))
			continue;
		owner = READ_ONCE(to_apple_connector(conn)->dcp);
		if (to_apple_connector(conn)->port_encoder && owner != crtc_pdev)
			continue;
		WRITE_ONCE(dcp->scaling_mode, new->scaling_mode);
	}
}

/*
 * A nonblocking commit reaches the DCP through two workers, the commit tail
 * and then the IOMFB queue (iomfb_queue()). On normal priority workers a
 * busy CPU can hold a frame past the refresh tick it was meant for. Both
 * run at high priority with the affinity they had: the commit tail on an
 * unbound queue like system_dfl_wq, the IOMFB queue per CPU like
 * system_percpu_wq.
 */
static struct workqueue_struct *apple_commit_wq;

struct workqueue_struct *apple_iomfb_wq(void)
{
	return system_highpri_wq;
}

/*
 * drm_atomic_helper_commit() with apple_wait_for_fences() in place of the
 * helper's unbounded wait. The driver keeps no self-refresh state, so the
 * helper's self-refresh accounting is left out.
 */
static int apple_atomic_commit(struct drm_device *dev,
			       struct drm_atomic_commit *state, bool nonblock)
{
	int ret;

	if (state->async_update) {
		ret = drm_atomic_helper_prepare_planes(dev, state);
		if (ret)
			return ret;

		drm_atomic_helper_async_commit(dev, state);
		drm_atomic_helper_unprepare_planes(dev, state);

		return 0;
	}

	ret = drm_atomic_helper_setup_commit(state, nonblock);
	if (ret)
		return ret;

	INIT_WORK(&state->commit_work, apple_commit_work);

	ret = drm_atomic_helper_prepare_planes(dev, state);
	if (ret)
		return ret;

	if (!nonblock) {
		ret = apple_wait_for_fences(dev, state, true);
		if (ret)
			goto err;
	}

	ret = drm_atomic_helper_swap_state(state, true);
	if (ret)
		goto err;

	/*
	 * Publish scaling_mode while modeset locks are still held so a
	 * back-to-back nonblocking plane-only commit never reads stale state.
	 */
	apple_commit_scaling_mode(state);
	apple_commit_connector_underscan(state);

	drm_atomic_commit_get(state);
	if (nonblock)
		queue_work(apple_commit_wq, &state->commit_work);
	else
		apple_commit_tail(state);

	return 0;

err:
	drm_atomic_helper_unprepare_planes(dev, state);
	return ret;
}

/* A Type-C port connector whose display went: it has no pipeline behind it. */
static bool apple_connector_unplugged(struct drm_connector *conn)
{
	struct apple_connector *apple_connector;

	if (conn->helper_private != &apple_connector_helper_funcs)
		return false;
	apple_connector = to_apple_connector(conn);
	return apple_connector->port_encoder && !READ_ONCE(apple_connector->dcp) &&
	       !READ_ONCE(apple_connector->connected);
}

/*
 * A Type-C port whose display went keeps its CRTC until userspace takes it
 * away (see apple_connector_atomic_best_encoder()). A commit that gives that
 * CRTC to another connector, such as the port the pipeline drives now, takes
 * it from the unplugged port, as the atomic helper takes an encoder from
 * another CRTC. Otherwise both connectors stay on the CRTC and the clone check
 * refuses the commit. A connector the commit names itself is left as asked.
 */
static int apple_drm_take_unplugged_crtcs(struct drm_atomic_commit *state)
{
	struct drm_connector_state *new_conn_state, *cs;
	struct drm_connector_list_iter iter;
	struct drm_connector *conn, *other;
	int i, ret = 0;

	for_each_new_connector_in_state(state, conn, new_conn_state, i) {
		if (!new_conn_state->crtc)
			continue;
		drm_connector_list_iter_begin(state->dev, &iter);
		drm_for_each_connector_iter(other, &iter) {
			/* connection_mutex is held: @conn's state was taken. */
			if (other == conn || !apple_connector_unplugged(other) ||
			    drm_atomic_get_new_connector_state(state, other) ||
			    !other->state || other->state->crtc != new_conn_state->crtc)
				continue;
			cs = drm_atomic_get_connector_state(state, other);
			ret = PTR_ERR_OR_ZERO(cs);
			if (!ret)
				ret = drm_atomic_set_crtc_for_connector(cs, NULL);
			if (ret)
				break;
			drm_dbg_atomic(state->dev,
				       "[CONNECTOR:%d:%s] unplugged, gives [CRTC:%d:%s] to [CONNECTOR:%d:%s]\n",
				       other->base.id, other->name,
				       new_conn_state->crtc->base.id, new_conn_state->crtc->name,
				       conn->base.id, conn->name);
		}
		drm_connector_list_iter_end(&iter);
		if (ret)
			return ret;
	}
	return 0;
}

static int apple_atomic_check(struct drm_device *dev,
			      struct drm_atomic_commit *state)
{
	struct drm_plane *plane;
	struct drm_plane_state *old_plane_state, *new_plane_state;
	struct drm_crtc *crtc;
	struct drm_crtc_state *crtc_state;
	int i, ret;

	ret = apple_drm_take_unplugged_crtcs(state);
	if (ret)
		return ret;

	ret = drm_atomic_helper_check_modeset(dev, state);
	if (ret)
		return ret;

	/*
	 * Until a displayed KMS swap retires the boot scanout, pull the CRTC
	 * and its primary plane into every commit touching that CRTC so a
	 * cursor- or overlay-only commit replays the intended slot-zero state
	 * and framebuffer reference inside the atomic transaction.
	 */
	for_each_oldnew_plane_in_state(state, plane, old_plane_state,
				       new_plane_state, i) {
		struct drm_crtc *targets[2] = {
			old_plane_state->crtc,
			new_plane_state->crtc,
		};

		for (int t = 0; t < ARRAY_SIZE(targets); t++) {
			struct drm_crtc *target = targets[t];

			if (!target || t8132_ext_crtc(target))
				continue;
			if (!dcp_boot_surface_pending(to_apple_crtc(target)->dcp))
				continue;
			crtc_state = drm_atomic_get_crtc_state(state, target);
			if (IS_ERR(crtc_state))
				return PTR_ERR(crtc_state);
		}
	}

	for_each_new_crtc_in_state(state, crtc, crtc_state, i) {
		struct drm_plane_state *plane_state;

		if (t8132_ext_crtc(crtc) || !crtc->primary)
			continue;
		if (!crtc_state->enable || !crtc_state->active)
			continue;
		if (!dcp_boot_surface_pending(to_apple_crtc(crtc)->dcp))
			continue;

		plane_state = drm_atomic_get_plane_state(state, crtc->primary);
		if (IS_ERR(plane_state))
			return PTR_ERR(plane_state);
		crtc_state->planes_changed = true;
	}

	if (dev->mode_config.normalize_zpos) {
		ret = drm_atomic_normalize_zpos(dev, state);
		if (ret)
			return ret;
	}

	ret = drm_atomic_helper_check_planes(dev, state);
	if (ret)
		return ret;

	if (state->legacy_cursor_update)
		state->async_update = !drm_atomic_helper_async_check(dev, state);

	return 0;
}

/*
 * Distinct funcs for in-kernel client framebuffers (such as unshadowed
 * fbdev / fbcon) that have no dirty callback and draw directly in place
 * without KMS commits.
 */
const struct drm_framebuffer_funcs apple_drm_client_fb_funcs = {
	.destroy	= drm_gem_fb_destroy,
	.create_handle	= drm_gem_fb_create_handle,
};

static bool apple_fb_needs_dirty(struct drm_device *dev)
{
	struct drm_crtc *crtc;

	drm_for_each_crtc(crtc, dev) {
		/* The T8132 external CRTCs are not apple_crtcs. */
		if (!t8132_ext_crtc(crtc) &&
		    dcp_caches_scanout(to_apple_crtc(crtc)->dcp))
			return true;
	}

	return false;
}

/* In-kernel DRM clients have a headless drm_file (file->filp == NULL). */
static bool apple_fb_is_client(const struct drm_file *file)
{
	return !file || !file->filp;
}

static const struct drm_framebuffer_funcs apple_ix_fb_funcs = {
	.destroy	= drm_gem_fb_destroy,
	.create_handle	= drm_gem_fb_create_handle,
};

static const struct drm_framebuffer_funcs apple_ix_fb_funcs_dirty = {
	.destroy	= drm_gem_fb_destroy,
	.create_handle	= drm_gem_fb_create_handle,
	.dirty		= drm_atomic_helper_dirtyfb,
};

/*
 * A P030 Interchange surface is one GEM object that holds each plane's
 * dense tiles and metadata. Its pitches count P030's padded block, and
 * the GEM helper, which sizes every plane as height * pitch, can refuse
 * an object that holds exactly the tiles. Check the object against the
 * tile layout the plane check uses instead.
 */
static struct drm_framebuffer *
apple_fb_create_ix_p030(struct drm_device *dev, struct drm_file *file,
			const struct drm_format_info *info,
			const struct drm_mode_fb_cmd2 *mode_cmd)
{
	struct drm_gem_object *objs[DRM_FORMAT_MAX_PLANES] = {};
	const struct drm_framebuffer_funcs *funcs;
	struct drm_framebuffer *fb;
	unsigned int i;
	u64 end;
	int ret;

	if (!drm_any_plane_has_format(dev, mode_cmd->pixel_format,
				      mode_cmd->modifier[0]))
		return ERR_PTR(-EINVAL);

	ret = apple_plane_fb_extent(info, mode_cmd, &end);
	if (ret)
		return ERR_PTR(ret);

	/*
	 * DCP reads the whole surface from one object. Planes may name it by
	 * different handles, but not name another object. A repeated handle
	 * reuses the first lookup, so a handle closed and reused meanwhile
	 * cannot give the planes different objects.
	 */
	objs[0] = drm_gem_object_lookup(file, mode_cmd->handles[0]);
	if (!objs[0])
		return ERR_PTR(-ENOENT);
	for (i = 1; i < info->num_planes; i++) {
		if (mode_cmd->handles[i] == mode_cmd->handles[0]) {
			drm_gem_object_get(objs[0]);
			objs[i] = objs[0];
			continue;
		}
		objs[i] = drm_gem_object_lookup(file, mode_cmd->handles[i]);
		if (!objs[i]) {
			ret = -ENOENT;
			goto err_put;
		}
		if (objs[i] != objs[0]) {
			ret = -EINVAL;
			goto err_put;
		}
	}
	if (end > objs[0]->size) {
		ret = -EINVAL;
		goto err_put;
	}

	fb = kzalloc_obj(*fb);
	if (!fb) {
		ret = -ENOMEM;
		goto err_put;
	}

	/* drm_gem_fb_destroy() drops one reference per plane. */
	drm_helper_mode_fill_fb_struct(dev, fb, info, mode_cmd);
	for (i = 0; i < info->num_planes; i++)
		fb->obj[i] = objs[i];

	if (apple_fb_needs_dirty(dev))
		funcs = &apple_ix_fb_funcs_dirty;
	else if (apple_fb_is_client(file))
		funcs = &apple_drm_client_fb_funcs;
	else
		funcs = &apple_ix_fb_funcs;

	ret = drm_framebuffer_init(dev, fb, funcs);
	if (ret) {
		kfree(fb);
		goto err_put;
	}

	return fb;

err_put:
	for (i = 0; i < info->num_planes; i++)
		drm_gem_object_put(objs[i]);
	return ERR_PTR(ret);
}

/*
 * A firmware interface that caches scanout (dcp_caches_scanout(): the M4 idle
 * cache or firmware 27 static-frame idle caching) keeps presenting a copy of a
 * frame that has stopped flipping, so a client that draws into the scanout
 * buffer without a flip (fbcon, a DIRTYFB caller) is not seen. Give such
 * devices framebuffers with the dirty hook: the damage becomes a commit, and
 * the fbdev emulation takes its shadowed, deferred-I/O path. Interfaces that
 * scan the buffer out already show that drawing; they keep the plain
 * framebuffers, with no shadow copy and no commit per console update.
 */
static struct drm_framebuffer *apple_fb_create(struct drm_device *dev,
					       struct drm_file *file,
					       const struct drm_format_info *info,
					       const struct drm_mode_fb_cmd2 *mode_cmd)
{
	if (info->format == DRM_FORMAT_P030 &&
	    mode_cmd->flags & DRM_MODE_FB_MODIFIERS &&
	    mode_cmd->modifier[0] == DRM_FORMAT_MOD_APPLE_INTERCHANGE)
		return apple_fb_create_ix_p030(dev, file, info, mode_cmd);

	if (apple_fb_needs_dirty(dev))
		return drm_gem_fb_create_with_dirty(dev, file, info, mode_cmd);

	/*
	 * Tag headless client framebuffers with immutable framebuffer funcs
	 * so idle-cache eligibility never dereferences dev->fb_helper during
	 * DRM unplug.
	 */
	if (apple_fb_is_client(file))
		return drm_gem_fb_create_with_funcs(dev, file, info, mode_cmd,
						    &apple_drm_client_fb_funcs);

	return drm_gem_fb_create(dev, file, info, mode_cmd);
}

#if IS_ENABLED(CONFIG_DRM_APPLE_KUNIT_TEST)
int apple_test_atomic_check(struct drm_device *dev, struct drm_atomic_commit *state)
{
	return apple_atomic_check(dev, state);
}

const struct drm_connector_helper_funcs *apple_test_connector_helper_funcs(void)
{
	return &apple_connector_helper_funcs;
}

struct drm_framebuffer *
apple_test_fb_create(struct drm_device *dev, struct drm_file *file,
		     const struct drm_format_info *info,
		     const struct drm_mode_fb_cmd2 *mode_cmd)
{
	return apple_fb_create(dev, file, info, mode_cmd);
}
#endif

static const struct drm_mode_config_funcs apple_mode_config_funcs = {
	.atomic_state_alloc	= apple_atomic_state_alloc,
	.atomic_state_clear	= apple_atomic_state_clear,
	.atomic_state_free	= apple_atomic_state_free,
	.atomic_check		= apple_atomic_check,
	.atomic_commit		= apple_atomic_commit,
	.fb_create		= apple_fb_create,
};

/*
 * Publish the committed policy before completing the commit dependencies.
 * Hotplug work runs after the hardware completion notification.
 */
static bool apple_commit_notch(struct drm_atomic_commit *state)
{
	struct drm_connector_state *old, *new;
	struct drm_connector *conn;
	bool changed = false;
	int i;

	for_each_oldnew_connector_in_state(state, conn, old, new, i) {
		struct apple_dcp *dcp = apple_connector_notch_dcp(conn);
		u8 notch;

		if (!dcp)
			continue;
		notch = to_apple_connector_state(new)->notch;
		if (notch == to_apple_connector_state(old)->notch)
			continue;
		WRITE_ONCE(dcp->notch_policy, notch);
		changed = true;
	}
	return changed;
}

static bool apple_scaling_mode_changed(struct drm_atomic_commit *state)
{
	struct drm_connector_state *old, *new;
	struct drm_connector *conn;
	int i;

	for_each_oldnew_connector_in_state(state, conn, old, new, i) {
		if (conn->scaling_mode_property &&
		    old->scaling_mode != new->scaling_mode)
			return true;
	}
	return false;
}

static void apple_atomic_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_plane *plane;
	struct drm_plane_state *old, *new;
	bool notch_changed, scaling_changed;
	int i;

	/* Retain displaced scanout even when the CRTC stays inactive. */
	for_each_oldnew_plane_in_state(state, plane, old, new, i) {
		struct apple_plane_state *apple_state;
		struct dcp_fb_reference *entry;

		if (t8132_ext_plane(plane))
			continue;
		apple_state = to_apple_plane_state(new);
		entry = apple_state->retirement;
		if (!entry)
			continue;

		apple_state->retirement = NULL;
		dcp_retain_framebuffer(to_apple_crtc(old->crtc)->dcp, entry);
	}

	drm_atomic_helper_commit_modeset_disables(state->dev, state);
	drm_atomic_helper_commit_modeset_enables(state->dev, state);
	drm_atomic_helper_commit_planes(state->dev, state,
					DRM_PLANE_COMMIT_ACTIVE_ONLY);
	notch_changed = apple_commit_notch(state);
	scaling_changed = apple_scaling_mode_changed(state);
	drm_atomic_helper_fake_vblank(state);
	if (notch_changed || scaling_changed)
		schedule_work(&to_apple_drm(state->dev)->notch_hotplug);
	drm_atomic_helper_commit_hw_done(state);
	/* Content Protection requests go to the display processors' queues. */
	dcp_hdcp_commit(state);
	drm_atomic_helper_wait_for_flip_done(state->dev, state);
	apple_fail_lost_flips(state);
	drm_atomic_helper_cleanup_planes(state->dev, state);
}

/* apple_atomic_commit() calls the tail itself; this serves other helper users. */
static const struct drm_mode_config_helper_funcs apple_mode_config_helpers = {
	.atomic_commit_tail	= apple_atomic_commit_tail,
};

static void appledrm_connector_cleanup(struct drm_connector *connector)
{
	struct apple_connector *apple_connector = to_apple_connector(connector);

	/* Queued by the last disconnect at shutdown; they use the connector. */
	cancel_work_sync(&apple_connector->release_crtc_wq);
	cancel_work_sync(&apple_connector->hotplug_wq);
	cancel_work_sync(&apple_connector->bl_sync_wq);
	cancel_work_sync(&apple_connector->bl_commit_wq);
	mutex_destroy(&apple_connector->bl_lock);
	drm_connector_cleanup(connector);
	apple_ddc_destroy(apple_connector->ddc);
	kvfree(apple_connector->color_elements.data);
	kvfree(apple_connector->timing_elements.data);
	kvfree(apple_connector->display_attributes.data);
	kvfree(apple_connector->transport.data);
	kfree(apple_connector);
}

/* Probe with the client's size limit at hand (see dcp_notch_offer()). */
static int apple_connector_fill_modes(struct drm_connector *connector,
				      u32 max_x, u32 max_y)
{
	struct drm_mode_config *config = &connector->dev->mode_config;

	to_apple_connector(connector)->probe_max_y = max_y < config->max_height ? max_y : 0;
	return drm_helper_probe_single_connector_modes(connector, max_x, max_y);
}

static void apple_connector_reset(struct drm_connector *connector)
{
	struct apple_connector_state *state = kzalloc_obj(*state);
	struct apple_dcp *dcp = apple_connector_notch_dcp(connector);

	if (connector->state) {
		__drm_atomic_helper_connector_destroy_state(connector->state);
		kfree(to_apple_connector_state(connector->state));
		connector->state = NULL;
	}
	if (!state)
		return;
	__drm_atomic_helper_connector_reset(connector, &state->base);
	if (connector->max_bpc_property) {
		state->base.max_requested_bpc = 12;
		state->base.max_bpc = 12;
	}
	if (connector->scaling_mode_property) {
		u8 def = dcp_default_scaling_mode(connector->connector_type);

		state->base.scaling_mode = def;
		WRITE_ONCE(to_apple_connector(connector)->scaling_mode, def);
	}
	state->notch = dcp ? READ_ONCE(dcp->notch_policy) : DCP_NOTCH_HIDDEN;
}

static struct drm_connector_state *
apple_connector_duplicate_state(struct drm_connector *connector)
{
	struct apple_connector_state *state;

	if (WARN_ON(!connector->state))
		return NULL;
	state = kmemdup(to_apple_connector_state(connector->state), sizeof(*state),
			GFP_KERNEL);
	if (!state)
		return NULL;
	__drm_atomic_helper_connector_duplicate_state(connector, &state->base);
	return &state->base;
}

static void apple_connector_destroy_state(struct drm_connector *connector,
					  struct drm_connector_state *state)
{
	__drm_atomic_helper_connector_destroy_state(state);
	kfree(to_apple_connector_state(state));
}

static int apple_connector_atomic_set_property(struct drm_connector *connector,
					       struct drm_connector_state *state,
					       struct drm_property *property, u64 val)
{
	struct apple_drm_private *apple = to_apple_drm(connector->dev);
	struct apple_connector_state *s = to_apple_connector_state(state);

	if (property == apple->notch_prop && val <= DCP_NOTCH_SHOWN)
		s->notch = val;
	else if (property == apple->underscan_prop && val <= APPLE_UNDERSCAN_AUTO)
		s->underscan = val;
	else if (property == apple->underscan_hborder_prop &&
		 val <= DCP_UNDERSCAN_MAX_BORDER)
		s->underscan_hborder = val;
	else if (property == apple->underscan_vborder_prop &&
		 val <= DCP_UNDERSCAN_MAX_BORDER)
		s->underscan_vborder = val;
	else
		return -EINVAL;
	return 0;
}

static int apple_connector_atomic_get_property(struct drm_connector *connector,
					       const struct drm_connector_state *state,
					       struct drm_property *property, u64 *val)
{
	struct apple_drm_private *apple = to_apple_drm(connector->dev);
	const struct apple_connector_state *s = to_apple_connector_state(state);

	if (property == apple->notch_prop)
		*val = s->notch;
	else if (property == apple->underscan_prop)
		*val = s->underscan;
	else if (property == apple->underscan_hborder_prop)
		*val = s->underscan_hborder;
	else if (property == apple->underscan_vborder_prop)
		*val = s->underscan_vborder;
	else
		return -EINVAL;
	return 0;
}

static const struct drm_prop_enum_list apple_underscan_names[] = {
	{ APPLE_UNDERSCAN_OFF, "off" },
	{ APPLE_UNDERSCAN_ON, "on" },
	{ APPLE_UNDERSCAN_AUTO, "auto" },
};

static const struct drm_prop_enum_list apple_notch_names[] = {
	{ DCP_NOTCH_HIDDEN, "hidden" },
	{ DCP_NOTCH_SHOWN, "shown" },
};

/* The sysfs words, indexed by enum dcp_notch_policy. */
static const char * const apple_notch_words[] = { "hidden", "shown" };

/* Commit @notch for @connector, as a compositor setting "notch" would. */
static int apple_connector_commit_notch(struct drm_connector *connector, u8 notch)
{
	struct drm_modeset_acquire_ctx ctx;
	struct drm_connector_state *cs;
	struct drm_atomic_commit *state;
	int ret = -ENOMEM;

	drm_modeset_acquire_init(&ctx, 0);
	state = drm_atomic_commit_alloc(connector->dev);
	if (!state)
		goto out_ctx;
	state->acquire_ctx = &ctx;
retry:
	cs = drm_atomic_get_connector_state(state, connector);
	ret = PTR_ERR_OR_ZERO(cs);
	if (!ret) {
		to_apple_connector_state(cs)->notch = notch;
		ret = drm_atomic_commit(state);
	}
	if (ret == -EDEADLK) {
		drm_atomic_commit_clear(state);
		drm_modeset_backoff(&ctx);
		goto retry;
	}
	drm_atomic_commit_put(state);
out_ctx:
	drm_modeset_drop_locks(&ctx);
	drm_modeset_acquire_fini(&ctx);
	return ret;
}

/*
 * /sys/class/drm/cardN-eDP-1/notch: "shown" or "hidden", the same policy as
 * the "notch" connector property, for scripts.
 */
static ssize_t notch_show(struct device *kdev, struct device_attribute *attr,
			  char *buf)
{
	struct drm_connector *connector = dev_get_drvdata(kdev);
	struct apple_dcp *dcp = apple_connector_notch_dcp(connector);

	if (!dcp)
		return -ENODEV;
	return sysfs_emit(buf, "%s\n", apple_notch_words[READ_ONCE(dcp->notch_policy) ==
							   DCP_NOTCH_SHOWN]);
}

static ssize_t notch_store(struct device *kdev, struct device_attribute *attr,
			   const char *buf, size_t len)
{
	struct drm_connector *connector = dev_get_drvdata(kdev);
	int ret = sysfs_match_string(apple_notch_words, buf);
	int idx;

	if (ret < 0) {
		bool on;

		if (kstrtobool(buf, &on))
			return -EINVAL;
		ret = on ? DCP_NOTCH_SHOWN : DCP_NOTCH_HIDDEN;
	}
	if (!apple_connector_notch_dcp(connector))
		return -ENODEV;
	if (!drm_dev_enter(connector->dev, &idx))
		return -ENODEV;
	ret = apple_connector_commit_notch(connector, ret);
	drm_dev_exit(idx);
	return ret ? ret : len;
}
static DEVICE_ATTR_RW(notch);

static ssize_t cutout_geometry_show(struct device *kdev, struct device_attribute *attr,
				    char *buf)
{
	struct drm_connector *connector = dev_get_drvdata(kdev);
	struct apple_dcp *dcp = apple_connector_panel_dcp(connector);
	const struct dcp_panel_cutout *c;

	if (!dcp || !dcp->cutout.width)
		return -ENODEV;
	c = &dcp->cutout;
	return sysfs_emit(buf, "%u %u %u %u %u %u %u %u %u\n",
			  c->panel_width, c->panel_height, c->x, c->y, c->width,
			  c->height, c->top_radius, c->bottom_radius, dcp->notch_rows);
}
static DEVICE_ATTR_RO(cutout_geometry);

static ssize_t corner_radius_show(struct device *kdev, struct device_attribute *attr,
				  char *buf)
{
	struct drm_connector *connector = dev_get_drvdata(kdev);
	struct apple_dcp *dcp = apple_connector_panel_dcp(connector);
	const struct dcp_panel_corner_radius *c;

	if (!dcp || !dcp->panel_geom.corners.valid)
		return -ENODEV;
	c = &dcp->panel_geom.corners;
	return sysfs_emit(buf, "%u %u %u %u\n",
			  c->top_left, c->top_right,
			  c->bottom_right, c->bottom_left);
}
static DEVICE_ATTR_RO(corner_radius);

static ssize_t panel_geometry_show(struct device *kdev, struct device_attribute *attr,
				   char *buf)
{
	struct drm_connector *connector = dev_get_drvdata(kdev);
	struct apple_dcp *dcp = apple_connector_panel_dcp(connector);
	const struct dcp_panel_geometry *g;
	const struct dcp_panel_cutout *c;
	struct dcp_panel_safe_bands bands;
	int width_mm, height_mm, adj_mm;
	u32 ppi, safe_w, safe_h, scanout_y;

	if (!dcp || !dcp->panel_geom.valid)
		return -ENODEV;
	g = &dcp->panel_geom;
	c = &dcp->cutout;
	width_mm = dcp->panel.width_mm > 0 ? dcp->panel.width_mm : 0;
	height_mm = dcp->panel.full_height_mm > 0 ? dcp->panel.full_height_mm :
		    (dcp->panel.height_mm > 0 ? dcp->panel.height_mm : 0);
	adj_mm = (dcp->notch_rows && height_mm) ?
		 dcp_notch_free_mm(height_mm, dcp->panel.adj_height_mm,
				   g->panel_height, g->panel_height - dcp->notch_rows) :
		 0;
	ppi = dcp_panel_ppi(g->panel_width, width_mm);
	safe_w = g->panel_width - g->safe_left - g->safe_right;
	safe_h = g->panel_height - g->safe_top - g->safe_bottom;
	scanout_y = dcp->notch_height ?: READ_ONCE(dcp->notch_scanout_y);
	dcp_panel_compute_safe_bands(g, c, dcp->notch_rows, scanout_y, &bands);
	return sysfs_emit(buf,
			  "panel_width %u\n"
			  "panel_height %u\n"
			  "width_mm %d\n"
			  "height_mm %d\n"
			  "adj_height_mm %d\n"
			  "ppi %u\n"
			  "corner_radius %u %u %u %u\n"
			  "corner_exponent %u\n"
			  "notch_rows %u\n"
			  "safe_area %u %u %u %u\n"
			  "safe_area_top_insets %u %u\n"
			  "safe_area_bottom_insets %u %u\n"
			  "safe_area_top_left %u %u %u %u\n"
			  "safe_area_top_right %u %u %u %u\n"
			  "cutout %u %u %u %u %u %u %u %u\n"
			  "camera_above_active_area %u\n"
			  "scanout_offset_y %u\n",
			  g->panel_width, g->panel_height,
			  width_mm, height_mm, adj_mm, ppi,
			  g->corners.valid ? g->corners.top_left : 0,
			  g->corners.valid ? g->corners.top_right : 0,
			  g->corners.valid ? g->corners.bottom_right : 0,
			  g->corners.valid ? g->corners.bottom_left : 0,
			  dcp_panel_effective_corner_exponent(g),
			  dcp->notch_rows,
			  g->safe_left, g->safe_top, safe_w, safe_h,
			  bands.top_left_inset, bands.top_right_inset,
			  bands.bottom_left_inset, bands.bottom_right_inset,
			  bands.top_left.x, bands.top_left.y,
			  bands.top_left.width, bands.top_left.height,
			  bands.top_right.x, bands.top_right.y,
			  bands.top_right.width, bands.top_right.height,
			  c->width ? c->x : 0, c->width ? c->y : 0,
			  c->width, c->width ? c->height : 0,
			  c->width ? c->top_radius : 0,
			  c->width ? c->bottom_radius : 0,
			  c->width ? g->cutout_join_left : 0,
			  c->width ? g->cutout_join_right : 0,
			  dcp->camera_above_active_area ? 1U : 0U,
			  scanout_y);
}
static DEVICE_ATTR_RO(panel_geometry);

static ssize_t camera_above_active_area_show(struct device *kdev,
					     struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "1\n");
}
static DEVICE_ATTR_RO(camera_above_active_area);

static bool apple_dcp_capture_wired(struct device_node *np, const char *prop,
				    const struct device_node *dcp)
{
	struct device_node *target = of_parse_phandle(np, prop, 0);
	bool wired = target == dcp;

	of_node_put(target);
	return wired;
}

/*
 * Microphone drivers whose card never offers a low-power microphone: the
 * array is the only built-in capture there.
 */
static const char *const apple_aop_audio_without_lpai[] = {
	"apple,t6050-aop-audio",
	"apple,t8142-aop-audio",
	"apple,t8152-aop-audio",
	NULL
};

/*
 * Whether the kernel shows the indicator for every built-in capture device
 * on this panel: the camera, the microphone array and, where the machine
 * has one, the low-power microphone must all be gated on this display.
 */
static bool apple_dcp_owns_capture_indicator(struct apple_dcp *dcp)
{
	const struct device_node *dcp_np = dcp->dev->of_node;
	bool camera = false, array = false, ungated = false;
	struct device_node *np;

	if (!dcp->camera_ind.has_surf)
		return false;
	for_each_node_with_property(np, "apple,camera-indicator")
		if (of_device_is_available(np) &&
		    apple_dcp_capture_wired(np, "apple,camera-indicator", dcp_np))
			camera = true;
	for_each_node_with_property(np, "apple,hpai-indicator") {
		if (!of_device_is_available(np) ||
		    !apple_dcp_capture_wired(np, "apple,hpai-indicator", dcp_np))
			continue;
		array = true;
		if (!apple_dcp_capture_wired(np, "apple,lpai-indicator", dcp_np) &&
		    !of_device_compatible_match(np, apple_aop_audio_without_lpai))
			ungated = true;
	}
	return camera && array && !ungated;
}

/*
 * Present when the kernel draws the capture indicator on this panel itself,
 * for every built-in capture device, so a desktop does not draw a second
 * one beside it.
 */
static ssize_t capture_privacy_indicator_show(struct device *kdev,
					      struct device_attribute *attr, char *buf)
{
	/* capture_privacy.mode=0: the desktop shows its own. */
	return sysfs_emit(buf, "%s\n", capture_privacy_enforced() ? "kernel" : "none");
}
static DEVICE_ATTR_RO(capture_privacy_indicator);

static ssize_t capture_indicator_show(struct device *kdev,
				      struct device_attribute *attr, char *buf)
{
	struct drm_connector *connector = dev_get_drvdata(kdev);
	struct apple_dcp *dcp = apple_connector_panel_dcp(connector);

	if (!dcp || !dcp->camera_ind.has_surf)
		return -ENODEV;
	return dcp_indicator_sysfs_show(dcp, buf);
}
static DEVICE_ATTR_RO(capture_indicator);

static int apple_connector_late_register(struct drm_connector *connector)
{
	struct apple_dcp *dcp = apple_connector_panel_dcp(connector);
	int ret;

	if (apple_connector_notch_dcp(connector)) {
		ret = device_create_file(connector->kdev, &dev_attr_notch);
		if (ret)
			return ret;
	}
	if (dcp && dcp->cutout.width) {
		ret = device_create_file(connector->kdev, &dev_attr_cutout_geometry);
		if (ret)
			goto remove_notch;
	}
	if (dcp && dcp->panel_geom.corners.valid) {
		ret = device_create_file(connector->kdev, &dev_attr_corner_radius);
		if (ret)
			goto remove_cutout;
	}
	if (dcp && dcp->panel_geom.valid) {
		ret = device_create_file(connector->kdev, &dev_attr_panel_geometry);
		if (ret)
			goto remove_corner_radius;
	}
	if (dcp && dcp->camera_above_active_area) {
		ret = device_create_file(connector->kdev, &dev_attr_camera_above_active_area);
		if (ret)
			goto remove_panel_geometry;
	}
	if (dcp && apple_dcp_owns_capture_indicator(dcp)) {
		ret = device_create_file(connector->kdev, &dev_attr_capture_privacy_indicator);
		if (ret)
			goto remove_camera;
	}
	if (dcp && dcp->camera_ind.has_surf) {
		ret = device_create_file(connector->kdev, &dev_attr_capture_indicator);
		if (ret)
			goto remove_privacy;
		dcp_indicator_connector_register(dcp, connector->kdev);
	}
	ret = apple_connector_backlight_late_register(to_apple_connector(connector));
	if (!ret)
		return 0;
	if (dcp && dcp->camera_ind.has_surf) {
		dcp_indicator_connector_unregister(dcp);
		device_remove_file(connector->kdev, &dev_attr_capture_indicator);
	}
remove_privacy:
	device_remove_file(connector->kdev, &dev_attr_capture_privacy_indicator);
remove_camera:
	device_remove_file(connector->kdev, &dev_attr_camera_above_active_area);
remove_panel_geometry:
	device_remove_file(connector->kdev, &dev_attr_panel_geometry);
remove_corner_radius:
	device_remove_file(connector->kdev, &dev_attr_corner_radius);
remove_cutout:
	device_remove_file(connector->kdev, &dev_attr_cutout_geometry);
remove_notch:
	device_remove_file(connector->kdev, &dev_attr_notch);
	return ret;
}

static void apple_connector_early_unregister(struct drm_connector *connector)
{
	struct apple_dcp *dcp = apple_connector_panel_dcp(connector);

	apple_connector_backlight_early_unregister(to_apple_connector(connector));
	if (dcp)
		dcp_indicator_connector_unregister(dcp);
	/* Nothing if they were never created. */
	device_remove_file(connector->kdev, &dev_attr_capture_indicator);
	device_remove_file(connector->kdev, &dev_attr_capture_privacy_indicator);
	device_remove_file(connector->kdev, &dev_attr_camera_above_active_area);
	device_remove_file(connector->kdev, &dev_attr_panel_geometry);
	device_remove_file(connector->kdev, &dev_attr_corner_radius);
	device_remove_file(connector->kdev, &dev_attr_cutout_geometry);
	device_remove_file(connector->kdev, &dev_attr_notch);
}

static const struct drm_connector_funcs apple_connector_funcs = {
	.fill_modes		= apple_connector_fill_modes,
	.destroy		= appledrm_connector_cleanup,
	.reset			= apple_connector_reset,
	.atomic_duplicate_state	= apple_connector_duplicate_state,
	.atomic_destroy_state	= apple_connector_destroy_state,
	.atomic_set_property	= apple_connector_atomic_set_property,
	.atomic_get_property	= apple_connector_atomic_get_property,
	.detect			= apple_connector_detect,
	.debugfs_init		= apple_connector_debugfs_init,
	.oob_hotplug_event	= apple_connector_oob_hotplug,
	.late_register		= apple_connector_late_register,
	.early_unregister	= apple_connector_early_unregister,
};

/*
 * A Type-C connector is attached to every pipeline that can drive its port, so
 * the atomic helper cannot pick one on its own.  Follow the fabric's choice.
 */
static struct drm_encoder *
apple_connector_atomic_best_encoder(struct drm_connector *conn,
				    struct drm_atomic_commit *state)
{
	struct apple_connector *apple_connector = to_apple_connector(conn);
	struct drm_connector_state *conn_state;
	struct drm_encoder *encoder;

	/*
	 * Type-C tunnels are routed before the modeset and cannot move here.
	 * Reject stale topology and explicit assignments to another pipeline,
	 * except for a direct route that follows its CRTC (12.3/13.5, see
	 * dcp_typec_follow_crtc()): dcp_crtc_atomic_check() decides there.
	 */
	if (apple_connector->port_encoder) {
		struct platform_device *pdev = READ_ONCE(apple_connector->dcp);
		struct drm_connector_state *old;

		conn_state = drm_atomic_get_new_connector_state(state, conn);
		if (!conn_state || !conn_state->crtc)
			return NULL;
		/*
		 * A port whose display went has no pipeline, but keeps the CRTC
		 * userspace gave it until userspace takes it away. A commit that
		 * leaves it there, such as one made before the compositor saw the
		 * hotplug, must not fail for it; the port gets no other CRTC.
		 */
		if (!pdev) {
			old = drm_atomic_get_old_connector_state(state, conn);
			return old && old->crtc == conn_state->crtc &&
			       old->best_encoder == apple_connector->port_encoder ?
			       apple_connector->port_encoder : NULL;
		}
		if (pdev != to_apple_crtc(conn_state->crtc)->dcp &&
		    !dcp_typec_follows_crtc(platform_get_drvdata(pdev)))
			return NULL;
		return apple_connector->port_encoder;
	}

	drm_connector_for_each_possible_encoder(conn, encoder)
		return encoder;

	return NULL;
}

/* The EOTF a connector state asks for, an HDMI_EOTF_* value. */
static u8 apple_connector_eotf(const struct drm_connector_state *state)
{
	const struct hdr_output_metadata *hdr;

	if (!state->hdr_output_metadata ||
	    state->hdr_output_metadata->length != sizeof(*hdr))
		return HDMI_EOTF_TRADITIONAL_GAMMA_SDR;
	hdr = state->hdr_output_metadata->data;
	return hdr->hdmi_metadata_type1.eotf;
}

static struct apple_dcp *apple_connector_scaling_dcp(struct drm_connector *conn,
						     struct drm_crtc *crtc)
{
	struct platform_device *owner = READ_ONCE(to_apple_connector(conn)->dcp);
	struct platform_device *crtc_pdev = (crtc && !t8132_ext_crtc(crtc)) ?
					    to_apple_crtc(crtc)->dcp : NULL;
	struct apple_dcp *crtc_dcp = crtc_pdev ?
				     platform_get_drvdata(crtc_pdev) : NULL;

	if (owner && crtc_dcp && dcp_typec_follows_crtc(crtc_dcp))
		return platform_get_drvdata(owner);
	if (crtc_dcp)
		return crtc_dcp;
	return owner ? platform_get_drvdata(owner) : NULL;
}

static bool apple_same_phys_mode(struct apple_dcp *dcp,
				 const struct drm_display_mode *a,
				 const struct drm_display_mode *b)
{
	return drm_mode_match(a, b, DRM_MODE_MATCH_TIMINGS |
				    DRM_MODE_MATCH_CLOCK) ||
	       (dcp->notch_rows && dcp_notch_twins(a, b, dcp->notch_rows)) ||
	       dcp_paced_fastset(dcp, a, b);
}

static enum dcp_notch_policy
apple_connector_pending_notch(struct drm_connector *conn,
			      const struct drm_connector_state *conn_state,
			      const struct apple_dcp *dcp)
{
	if (apple_connector_notch_dcp(conn))
		return (enum dcp_notch_policy)
			to_apple_connector_state(conn_state)->notch;
	return READ_ONCE(dcp->notch_policy);
}

/*
 * Avoid a full modeset when switching between notch twins, paced panel rates
 * (dcp_paced_rates()), or virtual modes that resolve onto the same active
 * physical timing.
 */
static int apple_connector_mode_fastset(struct drm_connector *conn,
					struct drm_atomic_commit *state,
					struct drm_connector_state *old,
					struct drm_connector_state *new)
{
	struct drm_crtc_state *old_cs, *new_cs;
	struct apple_dcp *dcp;
	struct drm_display_mode new_phys;
	const struct drm_display_mode *old_phys;
	unsigned int scaling_mode;
	int ret;

	if (!new->crtc || old->crtc != new->crtc || t8132_ext_crtc(new->crtc) ||
	    (to_apple_connector(conn)->port_encoder &&
	     !READ_ONCE(to_apple_connector(conn)->dcp)))
		return 0;
	old_cs = drm_atomic_get_old_crtc_state(state, new->crtc);
	new_cs = drm_atomic_get_new_crtc_state(state, new->crtc);
	if (!old_cs || !new_cs || !new_cs->mode_changed || new_cs->active_changed ||
	    new_cs->connectors_changed || !old_cs->active || !new_cs->active ||
	    old_cs->enable != new_cs->enable ||
	    drm_mode_equal(&old_cs->mode, &new_cs->mode))
		return 0;

	dcp = platform_get_drvdata(to_apple_crtc(new->crtc)->dcp);
	if (!dcp)
		return 0;

	if (old_cs->vrr_enabled != new_cs->vrr_enabled &&
	    !(dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
	      (dcp->main_display || dcp_has_panel(dcp))))
		return 0;

	if (!dcp_scaling_supported(dcp)) {
		if (!apple_connector_notch_dcp(conn) ||
		    !dcp_notch_twins(&old_cs->mode, &new_cs->mode, dcp->notch_rows) ||
		    !dcp_notch_mode_known(dcp, &new_cs->mode))
			return 0;
		new_cs->mode_changed = false;
		drm_mode_copy(&new_cs->adjusted_mode, &new_cs->mode);
		return drm_atomic_add_affected_planes(state, new->crtc);
	}

	if (!READ_ONCE(dcp->mode_state.valid) ||
	    READ_ONCE(dcp->sleep_v27_torn) ||
	    (dcp_typec_follows_crtc(dcp) &&
	     READ_ONCE(to_apple_connector(conn)->dcp) != to_apple_crtc(new->crtc)->dcp))
		return 0;

	scaling_mode = conn->scaling_mode_property ?
		       new->scaling_mode : READ_ONCE(dcp->scaling_mode);
	if (!dcp_resolve_phys_mode_for_notch(dcp, &new_cs->mode, scaling_mode,
					     apple_connector_pending_notch(conn, new, dcp),
					     &new_phys))
		return 0;

	old_phys = dcp_crtc_phys_mode(old_cs);
	if (!apple_same_phys_mode(dcp, old_phys, &new_phys))
		return 0;

	new_cs->mode_changed = false;
	drm_mode_copy(&new_cs->adjusted_mode, &new_phys);
	ret = drm_atomic_add_affected_planes(state, new->crtc);
	if (ret)
		return ret;
	new_cs->planes_changed = true;
	return 0;
}

/* The picture moves inside the same mode: the planes follow with a swap. */
static bool apple_connector_underscan_changed(const struct drm_connector_state *old,
					      const struct drm_connector_state *new)
{
	const struct apple_connector_state *a = to_apple_connector_state(old);
	const struct apple_connector_state *b = to_apple_connector_state(new);

	return a->underscan != b->underscan ||
	       a->underscan_hborder != b->underscan_hborder ||
	       a->underscan_vborder != b->underscan_vborder;
}

static int apple_connector_atomic_check(struct drm_connector *conn,
					struct drm_atomic_commit *state)
{
	struct drm_connector_state *old = drm_atomic_get_old_connector_state(state, conn);
	struct drm_connector_state *new = drm_atomic_get_new_connector_state(state, conn);
	const struct drm_property_blob *blob = new->hdr_output_metadata;
	struct drm_crtc_state *crtc_state;
	int ret;

	/* Before anything below asks for a real mode set again. */
	ret = apple_connector_mode_fastset(conn, state, old, new);
	if (ret)
		return ret;

	dcp_hdcp_atomic_check(conn, state);
	if (blob && (blob->length != sizeof(struct hdr_output_metadata) ||
		     !dcp_hdr_is_type1(blob->data)))
		return -EINVAL;

	if (!new->crtc)
		return 0;

	if (conn->scaling_mode_property && old->scaling_mode != new->scaling_mode &&
	    !(to_apple_connector(conn)->port_encoder &&
	      !READ_ONCE(to_apple_connector(conn)->dcp))) {
		struct drm_crtc_state *old_cs;
		struct apple_dcp *dcp;
		struct drm_display_mode new_phys;

		crtc_state = drm_atomic_get_crtc_state(state, new->crtc);
		if (IS_ERR(crtc_state))
			return PTR_ERR(crtc_state);
		old_cs = drm_atomic_get_old_crtc_state(state, new->crtc);
		dcp = apple_connector_scaling_dcp(conn, new->crtc);
		if (dcp && dcp_scaling_supported(dcp) && crtc_state->enable &&
		    crtc_state->mode.hdisplay && crtc_state->mode.vdisplay) {
			enum dcp_notch_policy notch =
				apple_connector_pending_notch(conn, new, dcp);

			if (!dcp_resolve_phys_mode_for_notch(dcp, &crtc_state->mode,
							     new->scaling_mode,
							     notch, &new_phys))
				return -EINVAL;
			if (!drm_atomic_crtc_needs_modeset(crtc_state) &&
			    old->crtc == new->crtc &&
			    old_cs && old_cs->active && crtc_state->active &&
			    READ_ONCE(dcp->mode_state.valid) &&
			    !READ_ONCE(dcp->sleep_v27_torn) &&
			    !(dcp_typec_follows_crtc(dcp) &&
			      READ_ONCE(to_apple_connector(conn)->dcp) !=
			      to_apple_crtc(new->crtc)->dcp) &&
			    apple_same_phys_mode(dcp, dcp_crtc_phys_mode(old_cs),
						 &new_phys)) {
				drm_mode_copy(&crtc_state->adjusted_mode, &new_phys);
				ret = drm_atomic_add_affected_planes(state, new->crtc);
				if (ret)
					return ret;
				crtc_state->planes_changed = true;
			} else {
				crtc_state->mode_changed = true;
			}
		}
	}
	if (apple_connector_underscan_changed(old, new)) {
		crtc_state = drm_atomic_get_crtc_state(state, new->crtc);
		if (IS_ERR(crtc_state))
			return PTR_ERR(crtc_state);
		ret = drm_atomic_add_affected_planes(state, new->crtc);
		if (ret)
			return ret;
		crtc_state->planes_changed = true;
	}
	if (old->colorspace == new->colorspace &&
	    old->color_format == new->color_format &&
	    old->hdmi.broadcast_rgb == new->hdmi.broadcast_rgb &&
	    old->max_requested_bpc == new->max_requested_bpc &&
	    drm_connector_atomic_hdr_metadata_equal(old, new))
		return 0;
	crtc_state = drm_atomic_get_crtc_state(state, new->crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);
	/*
	 * The output colour element follows EOTF, colorspace, format, range
	 * and bit depth, so changing any of them requires a mode set.  Where
	 * the firmware takes HDR10 static metadata on a live link, updating
	 * the metadata payload alone is sent with this commit's flush
	 * (dcp_hdr_metadata_sync()) and the colour mode stays.
	 */
	if (old->colorspace == new->colorspace &&
	    old->color_format == new->color_format &&
	    old->hdmi.broadcast_rgb == new->hdmi.broadcast_rgb &&
	    old->max_requested_bpc == new->max_requested_bpc &&
	    old->crtc == new->crtc &&
	    apple_connector_eotf(old) == apple_connector_eotf(new) &&
	    to_apple_connector(conn)->dcp &&
	    dcp_hdr_metadata_live(to_apple_connector(conn)->dcp))
		return 0;
	/*
	 * A panel that shows PQ as EDR keeps its SDR link: SDR and PQ switch
	 * with the next swap, so a compositor turning HDR on at startup does
	 * not blank it.  Other EOTFs still go through the mode set's check.
	 */
	if (old->crtc == new->crtc && to_apple_connector(conn)->dcp &&
	    dcp_edr_live(to_apple_connector(conn)->dcp) &&
	    (apple_connector_eotf(new) == HDMI_EOTF_TRADITIONAL_GAMMA_SDR ||
	     apple_connector_eotf(new) == HDMI_EOTF_SMPTE_ST2084))
		return 0;
	crtc_state->mode_changed = true;
	return 0;
}

static int apple_connector_get_modes(struct drm_connector *connector)
{
	int published = dcp_get_modes(connector);

	if (published > 0 && connector->scaling_mode_property &&
	    !to_apple_connector(connector)->probe_max_y)
		published += dcp_add_scaled_modes(connector);
	return published;
}

static const struct drm_connector_helper_funcs apple_connector_helper_funcs = {
	.get_modes		= apple_connector_get_modes,
	.mode_valid		= dcp_mode_valid,
	.atomic_best_encoder	= apple_connector_atomic_best_encoder,
	.atomic_check		= apple_connector_atomic_check,
};

static int apple_encoder_atomic_check(struct drm_encoder *encoder,
				      struct drm_crtc_state *crtc_state,
				      struct drm_connector_state *conn_state)
{
	struct drm_connector *conn = conn_state->connector;
	struct apple_dcp *dcp;
	struct drm_display_mode phys;
	unsigned int scaling_mode;

	if (!crtc_state->enable ||
	    (!crtc_state->mode_changed && !crtc_state->connectors_changed) ||
	    !crtc_state->mode.hdisplay || !crtc_state->mode.vdisplay)
		return 0;

	/*
	 * An unplugged Type-C port keeping its CRTC for a compositor commit
	 * made before hotplug has no pipeline behind it (see
	 * apple_connector_atomic_best_encoder()).
	 */
	if (to_apple_connector(conn)->port_encoder &&
	    !READ_ONCE(to_apple_connector(conn)->dcp))
		return 0;

	dcp = apple_connector_scaling_dcp(conn, crtc_state->crtc);
	if (!dcp || !dcp_scaling_supported(dcp))
		return 0;

	if (READ_ONCE(dcp->crashed) || READ_ONCE(dcp->sleep_v27_torn))
		return -EINVAL;

	scaling_mode = conn->scaling_mode_property ?
		       conn_state->scaling_mode : READ_ONCE(dcp->scaling_mode);
	if (!dcp_resolve_phys_mode_for_notch(dcp, &crtc_state->mode, scaling_mode,
					     apple_connector_pending_notch(conn, conn_state, dcp),
					     &phys))
		return -EINVAL;

	drm_mode_copy(&crtc_state->adjusted_mode, &phys);
	return 0;
}

static const struct drm_encoder_helper_funcs apple_encoder_helper_funcs = {
	.atomic_check		= apple_encoder_atomic_check,
};

/*
 * A desktop 26.x panel shows PQ as EDR (see dcp_edr_prepare()): PQ 100 cd/m²
 * lands on the white the backlight sets, and brighter levels use the
 * headroom above it, up to the panel's peak. macOS uses the panel the same
 * way. PQ_REFERENCE_LUMINANCE tells a compositor where that white is in PQ,
 * so it can put its reference white there and keep using the backlight as
 * the brightness control in PQ.
 */
#define DCP_EDR_PQ_REFERENCE_NITS	100

static int apple_connector_attach_pq_reference(struct drm_connector *connector)
{
	struct drm_property *prop;

	prop = drm_property_create_range(connector->dev, DRM_MODE_PROP_IMMUTABLE,
					 "PQ_REFERENCE_LUMINANCE", 0, 10000);
	if (!prop)
		return -ENOMEM;
	drm_object_attach_property(&connector->base, prop,
				   DCP_EDR_PQ_REFERENCE_NITS);
	return 0;
}

/*
 * External displays expose the colour properties backed by DCP's per-timing
 * ColorModes catalogue (Colorspace, HDR_OUTPUT_METADATA, Broadcast RGB,
 * color format, max bpc); dcp_crtc_atomic_check() validates each request
 * against the active timing's catalogue.  An internal panel with EDR
 * headroom (dcp_panel_edr()) exposes Colorspace (BT2020_RGB),
 * HDR_OUTPUT_METADATA and PQ_REFERENCE_LUMINANCE; an SDR panel offers no
 * HDR at all.
 */
static int apple_connector_attach_hdr(struct drm_connector *connector,
				      bool panel_edr, bool ext_color_props)
{
	static const u32 panel_colorspaces = BIT(DRM_MODE_COLORIMETRY_BT2020_RGB);
	static const u32 hdmi_colorspaces =
		BIT(DRM_MODE_COLORIMETRY_SMPTE_170M_YCC) |
		BIT(DRM_MODE_COLORIMETRY_BT709_YCC) |
		BIT(DRM_MODE_COLORIMETRY_XVYCC_601) |
		BIT(DRM_MODE_COLORIMETRY_XVYCC_709) |
		BIT(DRM_MODE_COLORIMETRY_SYCC_601) |
		BIT(DRM_MODE_COLORIMETRY_OPYCC_601) |
		BIT(DRM_MODE_COLORIMETRY_OPRGB) |
		BIT(DRM_MODE_COLORIMETRY_BT2020_CYCC) |
		BIT(DRM_MODE_COLORIMETRY_BT2020_RGB) |
		BIT(DRM_MODE_COLORIMETRY_BT2020_YCC) |
		BIT(DRM_MODE_COLORIMETRY_DCI_P3_RGB_D65) |
		BIT(DRM_MODE_COLORIMETRY_DCI_P3_RGB_THEATER);
	static const u32 dp_colorspaces =
		BIT(DRM_MODE_COLORIMETRY_RGB_WIDE_FIXED) |
		BIT(DRM_MODE_COLORIMETRY_RGB_WIDE_FLOAT) |
		BIT(DRM_MODE_COLORIMETRY_OPRGB) |
		BIT(DRM_MODE_COLORIMETRY_DCI_P3_RGB_D65) |
		BIT(DRM_MODE_COLORIMETRY_BT2020_RGB) |
		BIT(DRM_MODE_COLORIMETRY_BT601_YCC) |
		BIT(DRM_MODE_COLORIMETRY_BT709_YCC) |
		BIT(DRM_MODE_COLORIMETRY_XVYCC_601) |
		BIT(DRM_MODE_COLORIMETRY_XVYCC_709) |
		BIT(DRM_MODE_COLORIMETRY_SYCC_601) |
		BIT(DRM_MODE_COLORIMETRY_OPYCC_601) |
		BIT(DRM_MODE_COLORIMETRY_BT2020_CYCC) |
		BIT(DRM_MODE_COLORIMETRY_BT2020_YCC);
	static const unsigned long ext_color_formats =
		BIT(DRM_OUTPUT_COLOR_FORMAT_RGB444) |
		BIT(DRM_OUTPUT_COLOR_FORMAT_YCBCR444) |
		BIT(DRM_OUTPUT_COLOR_FORMAT_YCBCR422) |
		BIT(DRM_OUTPUT_COLOR_FORMAT_YCBCR420);
	int ret;

	switch (connector->connector_type) {
	case DRM_MODE_CONNECTOR_eDP:
		if (!panel_edr)
			return 0;
		ret = drm_mode_create_dp_colorspace_property(connector, panel_colorspaces);
		break;
	/* A desktop 26.x Type-C route is a pipeline output carrying DisplayPort. */
	case DRM_MODE_CONNECTOR_USB:
	case DRM_MODE_CONNECTOR_DisplayPort:
		ret = drm_mode_create_dp_colorspace_property(connector, dp_colorspaces);
		break;
	case DRM_MODE_CONNECTOR_HDMIA:
		ret = drm_mode_create_hdmi_colorspace_property(connector, hdmi_colorspaces);
		break;
	default:
		return 0;
	}
	if (ret)
		return ret;
	ret = drm_connector_attach_colorspace_property(connector);
	if (ret)
		return ret;
	drm_connector_attach_hdr_output_metadata_property(connector);
	if (connector->connector_type == DRM_MODE_CONNECTOR_eDP)
		return apple_connector_attach_pq_reference(connector);
	if (!ext_color_props)
		return 0;
	ret = drm_connector_attach_broadcast_rgb_property(connector);
	if (ret)
		return ret;
	ret = drm_connector_attach_color_format_property(connector, ext_color_formats);
	if (ret)
		return ret;
	/* drm_connector_attach_max_bpc_property() populates connector->state. */
	if (!connector->state)
		apple_connector_reset(connector);
	if (!connector->state)
		return -ENOMEM;
	return drm_connector_attach_max_bpc_property(connector, 8, 12);
}

static const struct drm_crtc_helper_funcs apple_crtc_helper_funcs = {
	.atomic_begin		= apple_crtc_atomic_begin,
	.atomic_check		= dcp_crtc_atomic_check,
	.atomic_flush		= dcp_flush,
	.atomic_enable		= apple_crtc_atomic_enable,
	.atomic_disable		= apple_crtc_atomic_disable,
	.mode_fixup		= dcp_crtc_mode_fixup,
};

/*
 * "notch" (enum: hidden, shown) on a panel with notch rows: whether a
 * compositor is offered the full panel height (dcp-notch.h).  The modes
 * follow a change; the mode a commit carries decides what is scanned out.
 */
static int apple_connector_attach_notch(struct drm_connector *connector)
{
	struct apple_drm_private *apple = to_apple_drm(connector->dev);
	struct apple_dcp *dcp = apple_connector_notch_dcp(connector);

	if (!dcp)
		return 0;
	if (!apple->notch_prop) {
		apple->notch_prop = drm_property_create_enum(connector->dev, 0, "notch",
							     apple_notch_names,
							     ARRAY_SIZE(apple_notch_names));
		if (!apple->notch_prop)
			return -ENOMEM;
	}
	drm_object_attach_property(&connector->base, apple->notch_prop,
				   READ_ONCE(dcp->notch_policy));
	if (connector->state)
		to_apple_connector_state(connector->state)->notch =
			READ_ONCE(dcp->notch_policy);
	return 0;
}

/*
 * "underscan", "underscan hborder" and "underscan vborder", as on other
 * drivers, for a TV that crops the edges of the picture: the display
 * processor scales the picture into the area inside black borders.
 */
static int apple_connector_attach_underscan(struct drm_connector *connector)
{
	struct apple_drm_private *apple = to_apple_drm(connector->dev);
	struct drm_device *drm = connector->dev;

	if (connector->connector_type != DRM_MODE_CONNECTOR_DisplayPort &&
	    connector->connector_type != DRM_MODE_CONNECTOR_HDMIA)
		return 0;
	if (!apple->underscan_prop)
		apple->underscan_prop =
			drm_property_create_enum(drm, 0, "underscan",
						 apple_underscan_names,
						 ARRAY_SIZE(apple_underscan_names));
	if (!apple->underscan_hborder_prop)
		apple->underscan_hborder_prop =
			drm_property_create_range(drm, 0, "underscan hborder", 0,
						  DCP_UNDERSCAN_MAX_BORDER);
	if (!apple->underscan_vborder_prop)
		apple->underscan_vborder_prop =
			drm_property_create_range(drm, 0, "underscan vborder", 0,
						  DCP_UNDERSCAN_MAX_BORDER);
	if (!apple->underscan_prop || !apple->underscan_hborder_prop ||
	    !apple->underscan_vborder_prop)
		return -ENOMEM;
	drm_object_attach_property(&connector->base, apple->underscan_prop,
				   APPLE_UNDERSCAN_OFF);
	drm_object_attach_property(&connector->base, apple->underscan_hborder_prop, 0);
	drm_object_attach_property(&connector->base, apple->underscan_vborder_prop, 0);
	return 0;
}

static int apple_connector_attach_scaling_mode(struct drm_connector *connector)
{
	u32 mask = dcp_scaling_mode_mask(connector->connector_type);
	u8 def = dcp_default_scaling_mode(connector->connector_type);
	int ret;

	ret = drm_connector_attach_scaling_mode_property(connector, mask);
	if (ret)
		return ret;
	WRITE_ONCE(to_apple_connector(connector)->scaling_mode, def);
	if (connector->state)
		connector->state->scaling_mode = def;
	return apple_connector_attach_underscan(connector);
}

static int apple_connector_create(struct drm_device *drm,
				  struct platform_device *dcp,
				  struct apple_crtc *crtc,
				  struct apple_encoder *encoder,
				  int connector_type, bool attach_fwnode)
{
	struct apple_connector *connector;
	int ret;

	connector = kzalloc_obj(*connector);
	if (!connector)
		return -ENOMEM;

	mutex_init(&connector->chunk_lock);
	apple_connector_edid_init(connector);
	apple_connector_backlight_init(connector);
	/* before anything can fail: cleanup cancels it */
	INIT_WORK(&connector->hotplug_wq, dcp_hotplug);
	INIT_WORK(&connector->release_crtc_wq, apple_connector_release_crtc);
	drm_connector_helper_add(&connector->base,
				 &apple_connector_helper_funcs);
	if (attach_fwnode)
		connector->base.fwnode = fwnode_handle_get(dcp->dev.fwnode);

	if (connector_type == DRM_MODE_CONNECTOR_DisplayPort ||
	    connector_type == DRM_MODE_CONNECTOR_HDMIA) {
		connector->ddc = apple_ddc_create(drm, connector, dev_name(&dcp->dev));
		if (IS_ERR(connector->ddc)) {
			ret = PTR_ERR(connector->ddc);
			connector->ddc = NULL;
			goto err_free;
		}
	}
	ret = drm_connector_init_with_ddc(drm, &connector->base, &apple_connector_funcs,
					  connector_type, connector->ddc);
	if (ret)
		goto err_free;
	ret = drm_connector_attach_vrr_capable_property(&connector->base);
	if (ret)
		goto err_cleanup;
	/* As apple_typec_port_rgb8_only(): no output contract on an RGB8 pipe. */
	if (!dcp_v14_7_is_external(dcp)) {
		ret = apple_connector_attach_hdr(&connector->base, dcp_panel_edr(dcp),
						 dcp_ext_color_props_supported(dcp));
		if (ret)
			goto err_cleanup;
	}
	if (dcp_pdev_scaling_supported(dcp)) {
		ret = apple_connector_attach_scaling_mode(&connector->base);
		if (ret)
			goto err_cleanup;
	}
	ret = dcp_hdcp_attach_connector(connector, &dcp, 1, connector_type);
	if (ret)
		goto err_cleanup;

	connector->base.polled = DRM_CONNECTOR_POLL_HPD;
	connector->connected = false;
	apple_connector_set_pipeline(connector, dcp);
	ret = apple_connector_attach_notch(&connector->base);
	if (ret)
		goto err_cleanup;

	ret = drm_connector_attach_encoder(&connector->base, &encoder->base);
	if (ret)
		goto err_cleanup;
	dcp_link(dcp, crtc, connector);

	return 0;

err_cleanup:
	drm_connector_cleanup(&connector->base);
	apple_ddc_destroy(connector->ddc);
	kfree(connector);
	return ret;
err_free:
	fwnode_handle_put(connector->base.fwnode);
	apple_ddc_destroy(connector->ddc);
	kfree(connector);
	return ret;
}

static int apple_probe_per_dcp(struct device *dev,
			       struct drm_device *drm,
			       struct platform_device *dcp,
			       int num, bool dcp_ext,
			       struct drm_encoder **encoder,
			       u32 *crtc_mask)
{
	struct apple_crtc *crtc;
	struct apple_encoder *enc;
	struct drm_plane *planes[DCP_MAX_PLANES];
	unsigned long *iomfb_surfaces = dcp_get_iomfb_surfaces(dcp);
	int ret;
	int connector_type;
	u32 surf;
	int zpos = 0;
	bool supports_l10r = !dcp_fw_compat_is_12_x(dcp);
	struct apple_dcp *dcp_data = platform_get_drvdata(dcp);
	bool supports_xrgb2101010;
	bool supports_premultiplied;
	enum drm_plane_type plane_type;
	bool interchange;
	bool supports_interchange;
	bool element_geometry = dcp_surface_element_geometry(dcp_data);

	supports_xrgb2101010 = dcp_data->fw_compat != DCP_FIRMWARE_H17P ||
		dcp_data->hw.iomfb_method_profile == DCP_IOMFB_METHODS_H17G;
	supports_interchange = dcp_supports_interchange(dcp_data);
	/* The H17P swap surface has no is_premultiplied flag. */
	supports_premultiplied = dcp_data->fw_compat != DCP_FIRMWARE_H17P;
	if (bitmap_empty(iomfb_surfaces, DCP_MAX_PLANES))
		return dev_err_probe(dev, -EINVAL, "No usable display surfaces\n");

	if (dcp_fw_compat_is_14_7(dcp)) {
		planes[0] = apple_plane_init_v14_7(drm, 1U << num, 0,
						    DRM_PLANE_TYPE_PRIMARY,
						    dcp_v14_7_is_internal(dcp));
		if (IS_ERR(planes[0]))
			return PTR_ERR(planes[0]);
		ret = drm_plane_create_zpos_immutable_property(planes[0], 0);
		if (ret)
			return ret;
		zpos = 1;
	}

	/*
	 * BUG:
	 * Some DCPs support more than two surfaces. For some reason, these
	 * will crash if the topmost layer is Interchange *and* the surface
	 * is cleared *while content is being scanned out on the middle one*.
	 * They do not do this with linear framebuffers, nor do they do this
	 * when the middle surface is not in use. Restrict Interchange to
	 * zpos <= 1 so higher planes (zpos >= 2) stay on linear framebuffers.
	 */
	for_each_set_bit(surf, iomfb_surfaces, DCP_MAX_PLANES) {
		if (dcp_fw_compat_is_14_7(dcp))
			break;
		plane_type = (zpos == 0) ? DRM_PLANE_TYPE_PRIMARY : DRM_PLANE_TYPE_OVERLAY;
		if (iomfb_is_m4(dcp_data)) {
			if (zpos || surf)
				return dev_err_probe(dev, -EINVAL,
						     "T8132 panel needs surface 0 only\n");
			planes[zpos] = apple_plane_init_v26_6(drm, 1U << num, surf);
		} else {
			interchange = supports_interchange && zpos <= 1;

			/*
			 * Primaries whose firmware blends XRGB's X byte as
			 * alpha offer only alpha formats (dcp->xrgb_alpha_only),
			 * unless the DCP sends the property that makes X opaque
			 * and its id is verified for the build
			 * (iomfb_v27_opaque_x_offers_xrgb()).
			 */
			bool xrgb_is_alpha = dcp_data->xrgb_alpha_only;
			bool xrgb_opaque_x = iomfb_v27_opaque_x_offers_xrgb(dcp_data);

			planes[zpos] = apple_plane_init(drm, 1U << num, surf,
							supports_l10r,
							supports_xrgb2101010,
							xrgb_is_alpha,
							xrgb_opaque_x,
							plane_type, interchange,
							supports_premultiplied,
							dcp_is_ext26(dcp_data),
							element_geometry);
		}
		if (IS_ERR(planes[zpos]))
			return PTR_ERR(planes[zpos]);

		ret = drm_plane_create_zpos_immutable_property(planes[zpos], zpos);
		if (ret)
			return ret;

		zpos++;
	}

	/*
	 * The indicator is a driver-internal swap surface, not a plane (see
	 * dcp-indicator.c); it binds once dcp_link() has given the DCP its CRTC.
	 */

	/*
	 * Even though we have an overlay plane, we cannot expose it to legacy
	 * userspace for cursors as we cannot make the same guarantees as ye olde
	 * hardware cursor planes such userspace would expect us to. Modern userspace
	 * knows what to do with overlays.
	 */
	crtc = kzalloc(sizeof(*crtc), GFP_KERNEL);
	if (!crtc)
		return -ENOMEM;
	ret = drm_crtc_init_with_planes(drm, &crtc->base, planes[0], NULL,
					&apple_crtc_funcs, NULL);
	if (ret)
		return ret;

	drm_crtc_helper_add(&crtc->base, &apple_crtc_helper_funcs);
	/*
	 * The M4 panel takes a colour matrix and no gamma table. A native 14.7
	 * external pipe never sends a colour matrix: offering CTM there would
	 * accept night light and show nothing, where the compositor could have
	 * applied it itself.
	 */
	if (iomfb_is_m4(dcp_data)) {
		if (iomfb_m4_has_ctm(dcp_data))
			drm_crtc_enable_color_mgmt(&crtc->base, 0, true, 0);
	} else {
		unsigned int gamma_size = dcp_gamma_lut_size(dcp);

		drm_crtc_enable_color_mgmt(&crtc->base, 0,
					   !dcp_v14_7_is_external(dcp), gamma_size);
		if (gamma_size)
			drm_mode_crtc_set_gamma_size(&crtc->base, gamma_size);
	}

	crtc->dcp = dcp;
	*crtc_mask = drm_crtc_mask(&crtc->base);
	connector_type = dcp_get_connector_type(dcp);

	/*
	 * Type-C outputs are physical ports, not pipelines: several DCPs may be
	 * able to drive one port, and which one does can change at runtime.
	 * Those connectors are created per port once every pipeline is known,
	 * so a pipeline whose only output is Type-C gets no connector here --
	 * and no encoder either, because the port's encoder spans every
	 * pipeline that can drive it.
	 */
	/* Desktop 26.x drives its Type-C route itself, as a pipeline output. */
	if (connector_type == DRM_MODE_CONNECTOR_USB &&
	    !dcp_fw_compat_is_desktop(dcp)) {
		dcp_link(dcp, crtc, NULL);
		*encoder = NULL;
		dcp_indicator_bind(dcp_data);
		return 0;
	}

	enc = drmm_simple_encoder_alloc(drm, struct apple_encoder, base,
					DRM_MODE_ENCODER_TMDS);
	if (IS_ERR(enc))
		return PTR_ERR(enc);
	drm_encoder_helper_add(&enc->base, &apple_encoder_helper_funcs);
	enc->base.possible_crtcs = *crtc_mask;
	*encoder = &enc->base;

	ret = apple_connector_create(drm, dcp, crtc, enc, connector_type,
				     dcp_ext);
	/* Once dcp_link() gave the DCP its CRTC: the provider needs it. */
	if (!ret)
		dcp_indicator_bind(dcp_data);
	return ret;
}

/*
 * A native26 pipeline scans out XRGB8888 only (see apple_plane_init()), and
 * a 14.7 external pipe scans out 8-bit RGB in its SDR color mode only (see
 * dcp_v14_7_is_external()), so a Type-C connector any of whose pipelines is
 * either offers no BT.2020/PQ output contract. Every other pipeline has a
 * 10-bit primary.
 */
VISIBLE_IF_KUNIT bool apple_typec_port_rgb8_only(struct platform_device **dcp,
						 int num_dcp,
						 struct platform_device *pipeline,
						 unsigned int port_idx)
{
	int i;

	for (i = 0; i < num_dcp; i++) {
		struct apple_dcp *d;

		if (pipeline && dcp[i] != pipeline)
			continue;
		if (!dcp_typec_port_has_candidate(port_idx, dcp[i]))
			continue;
		d = platform_get_drvdata(dcp[i]);
		if (d && (dcp_is_ext26(d) || dcp_v14_7_is_external(dcp[i])))
			return true;
	}
	return false;
}

static bool apple_typec_port_color_props(struct platform_device **dcp,
					 int num_dcp,
					 struct platform_device *pipeline,
					 unsigned int port_idx)
{
	int i;

	for (i = 0; i < num_dcp; i++) {
		if (pipeline && dcp[i] != pipeline)
			continue;
		if (!dcp_typec_port_has_candidate(port_idx, dcp[i]))
			continue;
		if (dcp_ext_color_props_supported(dcp[i]))
			return true;
	}
	return false;
}

static bool apple_typec_port_scaling_supported(struct platform_device **dcp,
					       int num_dcp,
					       struct platform_device *pipeline,
					       unsigned int port_idx)
{
	bool found = false;
	int i;

	for (i = 0; i < num_dcp; i++) {
		if (pipeline && dcp[i] != pipeline)
			continue;
		if (!dcp_typec_port_has_candidate(port_idx, dcp[i]))
			continue;
		if (!dcp_pdev_scaling_supported(dcp[i]))
			return false;
		found = true;
	}
	return found;
}

/*
 * Create a connector per physical Type-C port and attach it to every
 * pipeline that can drive it. Append the second tunnel connector
 * after the primary connectors, even when the two inputs take turns
 * using one pipeline. T6050 instead exposes one connector per port/pipeline
 * pair: tunnel allocation chooses which connector is connected, without
 * changing any encoder's advertised CRTC mask after registration. Pairs
 * whose route carries DP tunnels only come last, so adding such a route
 * does not renumber the connectors that existed before it.
 */
static int apple_probe_typec_ports(struct drm_device *drm,
				   struct platform_device **dcp,
				   u32 *crtc_mask, int num_dcp)
{
	unsigned int n, nr_ports = dcp_typec_nr_ports();
	bool fixed = dcp_typec_fixed_crtcs();
	bool dual = !fixed && dcp_typec_dual_stream();
	unsigned int slots = fixed ? num_dcp : 2;
	/*
	 * Connectors are created in passes, by connector group; on T6050, in a
	 * group, the tunnel-only port/pipeline pairs after the others.
	 */
	unsigned int passes = dcp_typec_nr_passes();
	int i, ret;

	for (n = 0; n < passes * nr_ports * slots; n++) {
		unsigned int pass = n / (nr_ports * slots);
		unsigned int idx = n % (nr_ports * slots);
		struct apple_connector *connector;
		struct apple_encoder *enc;
		struct platform_device *pipeline = fixed ? dcp[idx / nr_ports] : NULL;
		unsigned int port_idx = idx % nr_ports;
		bool secondary = idx >= nr_ports;
		char port[16];
		u32 mask = 0;

		if (secondary && !fixed && !dual && !dcp_typec_port_has_alternate(port_idx))
			continue;

		/* Only a failed T8122 dcpext could drive it: no connector. */
		if (dcp_typec_port_unusable(port_idx)) {
			if (!pass)
				drm_warn(drm, "Type-C port %u: its display pipeline is unusable\n",
					 port_idx);
			continue;
		}

		if (fixed) {
			if (!dcp_typec_port_has_candidate(port_idx, pipeline))
				continue;
			if (dcp_typec_port_pass(port_idx, pipeline) != pass)
				continue;
			mask = crtc_mask[idx / nr_ports];
			if (!mask)
				continue;
		} else {
			u32 typec_only = 0, carriers = 0;

			if (dcp_typec_port_pass(port_idx, NULL) != pass)
				continue;
			for (i = 0; i < num_dcp; i++) {
				if (!dcp_typec_port_has_candidate(port_idx, dcp[i]))
					continue;
				mask |= crtc_mask[i];
				if (dcp_is_typec_only(dcp[i]))
					typec_only |= crtc_mask[i];
				if (dcp_typec_port_carries_stream(port_idx, dcp[i], 1))
					carriers |= crtc_mask[i];
			}
			/* Ordered dual-stream docks keep the hybrid for the first stream. */
			mask = dcp_fabric_port_crtc_mask(secondary,
							 dcp_typec_ordered_dual_stream(),
							 mask, typec_only, carriers);
			if (!mask) {
				drm_warn(drm, "Type-C port %u has no display pipeline\n",
					 port_idx);
				return -ENODEV;
			}
		}

		connector = kzalloc_obj(*connector);
		if (!connector)
			return -ENOMEM;

		mutex_init(&connector->chunk_lock);
		apple_connector_edid_init(connector);
		apple_connector_backlight_init(connector);
		/* before anything can fail: cleanup cancels it */
		INIT_WORK(&connector->hotplug_wq, dcp_hotplug);
		INIT_WORK(&connector->release_crtc_wq, apple_connector_release_crtc);
		drm_connector_helper_add(&connector->base,
					 &apple_connector_helper_funcs);

		snprintf(port, sizeof(port), "typec%u%s", port_idx,
			 secondary ? "b" : "");
		connector->ddc = apple_ddc_create(drm, connector, port);
		if (IS_ERR(connector->ddc)) {
			ret = PTR_ERR(connector->ddc);
			kfree(connector);
			return ret;
		}
		ret = drm_connector_init_with_ddc(drm, &connector->base,
						  &apple_connector_funcs,
						  DRM_MODE_CONNECTOR_DisplayPort,
						  connector->ddc);
		if (ret) {
			apple_ddc_destroy(connector->ddc);
			kfree(connector);
			return ret;
		}

		ret = drm_connector_attach_vrr_capable_property(&connector->base);
		if (ret)
			return ret;
		/*
		 * A native26 or 14.7 external route scans out 8-bit RGB only:
		 * do not advertise the BT.2020/PQ output contract on it. The
		 * sink EDID remains intact; its capabilities are not the
		 * pipeline's.
		 */
		if (!apple_typec_port_rgb8_only(dcp, num_dcp, pipeline, port_idx)) {
			bool color_props = apple_typec_port_color_props(dcp, num_dcp,
									pipeline,
									port_idx);

			ret = apple_connector_attach_hdr(&connector->base, false,
							 color_props);
			if (ret)
				return ret;
		}
		if (apple_typec_port_scaling_supported(dcp, num_dcp, pipeline,
						       port_idx)) {
			ret = apple_connector_attach_scaling_mode(&connector->base);
			if (ret)
				return ret;
		}

		connector->base.polled = DRM_CONNECTOR_POLL_HPD;
		connector->connected = false;
		connector->dcp = NULL;

		/* Content Protection where a pipeline that can drive the port has HDCP. */
		for (i = 0; i < num_dcp; i++) {
			if (pipeline ? dcp[i] != pipeline :
				       !dcp_typec_port_has_candidate(port_idx, dcp[i]))
				continue;
			ret = dcp_hdcp_attach_connector(connector, &dcp[i], 1,
							DRM_MODE_CONNECTOR_DisplayPort);
			if (ret)
				return ret;
		}

		/*
		 * One encoder per connector, covering its allowed pipelines.
		 * T6050 connectors each cover exactly one. Attaching several
		 * encoders to the same connector would describe
		 * the same hardware, but userspace takes the CRTCs a connector
		 * can use to be what all of its encoders have in common, and
		 * single-pipeline encoders have nothing in common -- the port
		 * ends up with no usable CRTC and the monitor is left dark.
		 */
		enc = drmm_simple_encoder_alloc(drm, struct apple_encoder, base,
						DRM_MODE_ENCODER_TMDS);
		if (IS_ERR(enc))
			return PTR_ERR(enc);
		drm_encoder_helper_add(&enc->base, &apple_encoder_helper_funcs);
		enc->base.possible_crtcs = mask;

		ret = drm_connector_attach_encoder(&connector->base, &enc->base);
		if (ret)
			return ret;
		connector->port_encoder = &enc->base;
		connector->candidate_crtcs = mask;

		dcp_typec_port_set_connector(port_idx, secondary, connector, pipeline);
	}

	return 0;
}

static int apple_get_fb_resource(struct device *dev, const char *name,
				 struct resource *fb_r)
{
	int idx, ret = -ENODEV;
	struct device_node *node;

	idx = of_property_match_string(dev->of_node, "memory-region-names", name);

	node = of_parse_phandle(dev->of_node, "memory-region", idx);
	if (!node) {
		dev_err(dev, "reserved-memory node '%s' not found\n", name);
		return -ENODEV;
	}

	if (!of_device_is_available(node)) {
		dev_err(dev, "reserved-memory node '%s' is unavailable\n", name);
		goto err;
	}

	if (!of_device_is_compatible(node, "framebuffer")) {
		dev_err(dev, "reserved-memory node '%s' is incompatible\n",
			node->full_name);
		goto err;
	}

	ret = of_address_to_resource(node, 0, fb_r);

err:
	of_node_put(node);
	return ret;
}

/*
 * When the display subsystem has no "framebuffer" memory region, the boot
 * loader described the boot framebuffer only as a simple-framebuffer node;
 * take the aperture from that single available simple-framebuffer.
 */
static bool apple_boot_fb_only(struct device *dev)
{
	return of_property_match_string(dev->of_node, "memory-region-names",
					"framebuffer") < 0;
}

static int apple_get_boot_fb_resource(struct device *dev, struct resource *fb_r)
{
	struct device_node *np;
	int found = 0, ret = -ENODEV;

	for_each_compatible_node(np, NULL, "simple-framebuffer") {
		if (!of_device_is_available(np))
			continue;
		if (++found > 1) {
			of_node_put(np);
			dev_err(dev, "more than one boot framebuffer\n");
			return -EINVAL;
		}
		ret = of_address_to_resource(np, 0, fb_r);
	}
	if (ret)
		dev_err(dev, "no boot framebuffer aperture: %d\n", ret);
	return ret;
}

static const struct of_device_id apple_dcp_id_tbl[] = {
	{ .compatible = "apple,dcp" },
	{ .compatible = "apple,dcpext" },
	/* T6030: apple_dcp_usable() keeps its dcpext outside the DRM device. */
	{ .compatible = "apple,t6030-dcp" },
	{ .compatible = "apple,t8122-dcp" },
	{ .compatible = "apple,t6031-dcp" },
	{ .compatible = "apple,t6034-dcp" },
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8132)
	{ .compatible = "apple,t8132-dcp" },
#endif
	/* apple_dcp_usable(): only one on firmware 27.2 (apple_t8132_dcpext_v27_2()). */
	{ .compatible = "apple,t8132-dcpext" },
	{},
};

/*
 * A supported firmware-described external provider participates in component
 * matching. A T6030 external display processor is a pipe of this DRM device
 * once the display gate gave it its display DART; on the manual diagnostic
 * path it runs a separate session and never joins this DRM device.
 */
static bool apple_dcp_usable(struct device_node *np)
{
	return of_device_is_available(np) &&
	       (!of_device_is_compatible(np, "apple,t6030-dcpext") ||
		dcp_t6030_ext_native(np)) &&
	       (!of_device_is_compatible(np, "apple,t8140-dcpext") ||
		dcp_h17p_external_supported(np) ||
		dcp_h17p_external_v27(np)) &&
	       /* t6041_dcpext=0 keeps the T6041 external processors out. */
	       (!of_device_is_compatible(np, "apple,t6041-dcpext") ||
		dcp_t6041_ext_enabled()) &&
	       /*
		* The T8132 main DCP is the M4 backend's when its own node
		* carries an M4 retained handoff, and the firmware-27 backend's
		* when the boot loader handed it over with the 27.2 image and
		* its clocks, on any board (see dcp_check_firmware_version()).
		*/
	       (!of_device_is_compatible(np, "apple,t8132-dcp") ||
		apple_t8132_dcp_m4_ready(np) || apple_t8132_dcp_v27_2(np)) &&
	       /*
		* A T8132 dcpext the M4 backend adopts is no component: its
		* outputs are t8132_ext_drm.c's. One on the 27.2 image is a pipe.
		*/
	       (!of_device_is_compatible(np, "apple,t8132-dcpext") ||
		apple_t8132_dcpext_v27_2(np));
}

/*
 * Is the DCP at @np a pipeline of this DRM device?  It is when
 * add_dcp_components() matches it as a component.  A Type-C display that can
 * take one waits for the device's registration, see dcp_typec_awaits_drm();
 * one whose pipelines never join (an adopted T8132 dcpext, the manual T6030
 * external session) is routed at once.
 */
bool apple_dcp_joins_drm(struct device_node *np)
{
	return of_match_node(apple_dcp_id_tbl, np) && apple_dcp_usable(np);
}

static void apple_drm_quiesce_connectors(struct drm_device *drm)
{
	struct drm_connector_list_iter iter;
	struct drm_connector *connector;

	drm_connector_list_iter_begin(drm, &iter);
	drm_for_each_connector_iter(connector, &iter) {
		struct apple_connector *apple_connector = to_apple_connector(connector);

		/* A T8132 external output quiesces on its own. */
		if (t8132_ext_connector(connector))
			continue;
		/* DCP callbacks can still enqueue these until component unbind
		 * has drained RTKit. Stop their users before releasing endpoints,
		 * clocks and IOMMUs, and reject enqueues during that release.
		 */
		disable_work_sync(&apple_connector->release_crtc_wq);
		disable_work_sync(&apple_connector->hotplug_wq);
		disable_work_sync(&apple_connector->bl_sync_wq);
		disable_work_sync(&apple_connector->bl_commit_wq);
	}
	drm_connector_list_iter_end(&iter);
}

/* Process the hotplug reports queued while the display processors started. */
static void apple_drm_flush_start_reports(struct drm_device *drm)
{
	struct drm_connector_list_iter iter;
	struct drm_connector *connector;

	drm_connector_list_iter_begin(drm, &iter);
	drm_for_each_connector_iter(connector, &iter) {
		/* A T8132 external output has no DCP hotplug work. */
		if (t8132_ext_connector(connector))
			continue;
		flush_work(&to_apple_connector(connector)->hotplug_wq);
	}
	drm_connector_list_iter_end(&iter);
}

/*
 * Each display processor runs its own RTKit firmware, and starting one waits
 * for its firmware: a T6041 external processor takes 0.6 to 1.6 s to bring up
 * its endpoints. Started one after another, the internal panel waited for
 * every external processor before the DRM device registered. Start them all
 * at once and wait for each; shared routes and crossbars are claimed through
 * the display fabric's locking, as they are when processors hotplug.
 */
struct apple_dcp_start_work {
	struct work_struct work;
	struct platform_device *dcp;
	int ret;
};

static void apple_dcp_start_fn(struct work_struct *work)
{
	struct apple_dcp_start_work *w =
		container_of(work, struct apple_dcp_start_work, work);

	w->ret = dcp_start(w->dcp);
}

static int apple_drm_init_dcp(struct device *dev)
{
	struct apple_drm_private *apple = dev_get_drvdata(dev);
	struct platform_device *dcp[MAX_COPROCESSORS];
	struct drm_encoder *encoder[MAX_COPROCESSORS];
	u32 crtc_mask[MAX_COPROCESSORS] = {};
	int connector_type[MAX_COPROCESSORS];
	bool started[MAX_COPROCESSORS] = {};
	struct apple_dcp_start_work start[MAX_COPROCESSORS];
	bool ready[MAX_COPROCESSORS] = {};
	struct device_node *np;
	u64 timeout;
	unsigned int ready_ms;
	int i, ret, num_dcp = 0;
	int pass;

	/*
	 * The pipeline with a fixed HDMI output gets its CRTC last. A Type-C
	 * display cannot move onto that pipeline while an HDMI display is
	 * connected, also when that display is off and its CRTC is free. A
	 * compositor that gives an arriving display the first free CRTC of
	 * its connector then lands on one the display can use.
	 */
	for (pass = 0; pass < 2; pass++) {
		for_each_matching_node(np, apple_dcp_id_tbl) {
			bool dcp_ext;

			if (!apple_dcp_usable(np))
				continue;
			if (of_property_present(np, "hdmi-hpd-gpios") != !!pass)
				continue;
			dcp_ext = of_device_is_compatible(np, "apple,dcpext") ||
				  of_device_is_compatible(np, "apple,t8140-dcpext") ||
				  of_property_present(np, "phys");

			/* component_bind_all() established the matched provider lifetime. */
			if (of_device_is_compatible(np, "apple,t8140-dcpext") &&
			    !dcp_h17p_external_v27(np) &&
			    !dcp_h17p_external_ready(np)) {
				of_node_put(np);
				return -ENODEV;
			}

			dcp[num_dcp] = of_find_device_by_node(np);
			if (!dcp[num_dcp])
				continue;
			/* A failed T8122 dcpext: bound, but no pipeline. */
			if (dcp_ext_unusable(dcp[num_dcp])) {
				dev_warn(dev, "%s: external display processor unusable, skipped\n",
					 dev_name(&dcp[num_dcp]->dev));
				put_device(&dcp[num_dcp]->dev);
				continue;
			}

			device_link_add(dev, &dcp[num_dcp]->dev, DL_FLAG_AUTOREMOVE_SUPPLIER);

			ret = apple_probe_per_dcp(dev, &apple->drm, dcp[num_dcp],
						  num_dcp, dcp_ext, &encoder[num_dcp],
						  &crtc_mask[num_dcp]);
			if (ret) {
				put_device(&dcp[num_dcp]->dev);
				if (of_device_is_compatible(np, "apple,t8140-dcpext") &&
				    !dcp_h17p_external_v27(np)) {
					of_node_put(np);
					return ret;
				}
				continue;
			}

			num_dcp++;
		}
	}

	if (num_dcp < 1)
		return -ENODEV;

	/*
	 * Build the Type-C port connectors before starting any pipeline: a
	 * pipeline can be handed a route as soon as the Type-C mux notifies,
	 * and it needs somewhere to report the display.
	 */
	ret = apple_probe_typec_ports(&apple->drm, dcp, crtc_mask, num_dcp);
	if (ret)
		return ret;

	/* The J713 external outputs; the panel goes on without them. */
	ret = t8132_ext_drm_init(&apple->drm);
	if (ret)
		dev_warn(dev, "T8132 external outputs not all registered: %d\n", ret);

	for (i = 0; i < num_dcp; i++) {
		connector_type[i] = dcp_get_connector_type(dcp[i]);
		start[i].dcp = dcp[i];
		INIT_WORK_ONSTACK(&start[i].work, apple_dcp_start_fn);
		queue_work(system_dfl_wq, &start[i].work);
	}
	for (i = 0; i < num_dcp; i++) {
		flush_work(&start[i].work);
		destroy_work_on_stack(&start[i].work);
		ret = start[i].ret;
		started[i] = !ret;
		if (ret)
			dev_warn(dev, "DCP[%d] failed to start: %d\n", i, ret);
	}

	/*
	 * Starting DPTX might take some time. A processor whose match data names
	 * a longer ready wait is given that long (the T6041 panel runs its
	 * client-open, main-display and power chain inside the start).
	 */
	ready_ms = 3000;
	for (i = 0; i < num_dcp; i++) {
		struct apple_dcp *adcp = platform_get_drvdata(dcp[i]);
		unsigned int ms = adcp && adcp->hw.ready_timeout_ms ?
				  adcp->hw.ready_timeout_ms : 3000;

		if (ms > ready_ms)
			ready_ms = ms;
	}
	timeout = get_jiffies_64() + msecs_to_jiffies(ready_ms);

	for (i = 0; i < num_dcp; ++i) {
		u64 jiffies = get_jiffies_64();
		u64 wait = time_after_eq64(jiffies, timeout) ?
				   0 :
				   timeout - jiffies;

		/* A processor that did not start cannot become ready. */
		if (!started[i])
			continue;
		ret = dcp_wait_ready(dcp[i], wait);
		ready[i] = !ret;
		/*
		 * Any other processor that does not come up is left out: the
		 * driver goes on without it.
		 */
		if (ret)
			dev_warn(dev, "DCP[%d] not ready: %d\n", i, ret);
		/*
		 * The J713 panel is only taken over from a started session:
		 * without it the boot framebuffer (simpledrm) stays.
		 */
		if (ret && iomfb_is_m4(platform_get_drvdata(dcp[i])))
			return ret;
	}

	/*
	 * The caller removes the boot framebuffer next. If none of the display
	 * processors that can be showing it came up, that would leave the
	 * screen black with nothing to replace it: fail instead, so that the
	 * boot framebuffer stays.
	 */
	if (!apple_boot_display_up(connector_type, ready, num_dcp)) {
		dev_err(dev, "no display processor that can show the boot framebuffer came up; keeping the boot framebuffer\n");
		return -ENODEV;
	}

	/*
	 * What the firmware reported while its processor started (connection,
	 * modes) is processed before the device registers, so the first
	 * modeset sees it. Later reports arrive as hotplug events.
	 */
	apple_drm_flush_start_reports(&apple->drm);

	return 0;
}

static int apple_drm_init(struct device *dev)
{
	struct apple_drm_private *apple;
	struct resource fb_r;
	struct drm_crtc *crtc;
	resource_size_t fb_size;
	bool retained_modeset = false;
	int ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(42));
	if (ret)
		return ret;

	if (apple_boot_fb_only(dev))
		ret = apple_get_boot_fb_resource(dev, &fb_r);
	else
		ret = apple_get_fb_resource(dev, "framebuffer", &fb_r);
	if (ret)
		return ret;

	apple = devm_drm_dev_alloc(dev, &apple_drm_driver,
				   struct apple_drm_private, drm);
	if (IS_ERR(apple))
		return PTR_ERR(apple);

	INIT_LIST_HEAD(&apple->pm_node);
#ifdef CONFIG_PM_SLEEP
	INIT_WORK(&apple->pm_resume_work, apple_drm_pm_resume_work);
#endif
	dev_set_drvdata(dev, apple);
	INIT_WORK(&apple->notch_hotplug, apple_drm_notch_hotplug);
	INIT_WORK(&apple->notch_console, apple_drm_notch_console);

	ret = drmm_mode_config_init(&apple->drm);
	if (ret)
		return ret;

	/*
	 * IOMFB::UPPipeDCP_H13P::verify_surfaces produces the error "plane
	 * requires a minimum of 32x32 for the source buffer" if smaller
	 */
	apple->drm.mode_config.min_width = 32;
	apple->drm.mode_config.min_height = 32;

	/*
	 * TODO: this is the max framebuffer size not the maximal supported
	 * output resolution. DCP reports the maximal framebuffer size take it
	 * from there.
	 * Hardcode it for now to the M1 Max DCP reported 'MaxSrcBufferWidth'
	 * and 'MaxSrcBufferHeight' of 16384.
	 */
	apple->drm.mode_config.max_width = 16384;
	apple->drm.mode_config.max_height = 16384;

	apple->drm.mode_config.funcs = &apple_mode_config_funcs;
	apple->drm.mode_config.helper_private = &apple_mode_config_helpers;

	/*
	 * Dumb buffers are DMA memory, write-combined in the CPU's mapping:
	 * a client that renders into them in software (a compositor without
	 * a GPU driver) should draw into a cached shadow buffer and copy.
	 */
	apple->drm.mode_config.prefer_shadow = true;

	ret = component_bind_all(dev, apple);
	if (ret)
		return ret;

	ret = apple_drm_init_dcp(dev);
	if (ret)
		goto err_unbind;

	drm_mode_config_reset(&apple->drm);
	if (IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8132)) {
		drm_for_each_crtc(crtc, &apple->drm) {
			if (!t8132_ext_crtc(crtc) &&
			    iomfb_is_m4(platform_get_drvdata(to_apple_crtc(crtc)->dcp))) {
				retained_modeset = true;
				break;
			}
		}
	}

	/* Registration makes KMS visible before the first destructive T8132
	 * swap. Hold the modeset locks across activation so an early userspace
	 * commit cannot race the retained startup surface.
	 */
	/*
	 * T6041 panel: everything that can still be refused is tried while
	 * the boot framebuffer owns the screen; past the eviction there is no
	 * way back.  On refusal leave the DCP running (its shutdown sequence
	 * can crash it and blank the panel), pin the module and keep the boot
	 * framebuffer. The pin is taken before the trials, while a refusal can
	 * still unwind; it is given back if every trial passes.
	 */
	if (!try_module_get(THIS_MODULE)) {
		ret = -ENODEV;
		goto err_unbind;
	}
	drm_for_each_crtc(crtc, &apple->drm) {
		const char *reason = "none";

		if (t8132_ext_crtc(crtc))
			continue;
		ret = dcp_takeover_trial(to_apple_crtc(crtc)->dcp, &reason);
		if (!ret)
			continue;
		dev_err(dev, "display takeover refused (%s: %d); the boot framebuffer keeps the screen\n",
			reason, ret);
		/*
		 * The DCPs keep running and keep their pipelines: pin the
		 * module and the DRM device their CRTCs and connectors live
		 * in, and keep them out of shutdown and sleep. The module
		 * reference taken before the trials is kept.
		 */
		drm_dev_get(&apple->drm);
		drm_for_each_crtc(crtc, &apple->drm)
			if (!t8132_ext_crtc(crtc))
				dcp_takeover_aborted(to_apple_crtc(crtc)->dcp);
		apple->aborted = true;
		/* No sleep handling for outputs of a device never registered. */
		t8132_ext_drm_fini(&apple->drm);
		return 0;
	}
	module_put(THIS_MODULE);

	if (retained_modeset)
		drm_modeset_lock_all(&apple->drm);
	fb_size = fb_r.end - fb_r.start + 1;
	ret = aperture_remove_conflicting_devices(fb_r.start, fb_size,
						  apple_drm_driver.name);
	if (ret) {
		dev_err(dev, "Failed remove fb: %d\n", ret);
		goto err_unlock;
	}

	ret = drm_dev_register(&apple->drm, 0);
	if (ret)
		goto err_unlock;
	if (retained_modeset) {
		drm_for_each_crtc(crtc, &apple->drm) {
			if (t8132_ext_crtc(crtc))
				continue;
			ret = dcp_activate(to_apple_crtc(crtc)->dcp);
			if (ret) {
				drm_modeset_unlock_all(&apple->drm);
				t8132_ext_drm_fini(&apple->drm);
				drm_dev_unregister(&apple->drm);
				goto err_unbind;
			}
		}
	}
	if (retained_modeset)
		drm_modeset_unlock_all(&apple->drm);

	/* the fabric keeps order only once registered: catch up on probe */
	dcp_typec_reorder();

	/* A panel that publishes no level registers its backlight now. */
	drm_for_each_crtc(crtc, &apple->drm)
		if (!t8132_ext_crtc(crtc))
			dcp_backlight_takeover_registered(to_apple_crtc(crtc)->dcp);

	drm_client_setup_with_fourcc(&apple->drm, DRM_FORMAT_XRGB8888);

	/* A subsequent successful platform probe retries deferred GPU probes. */
	ret = apple_drm_display_publish(dev);
	if (ret) {
		t8132_ext_drm_fini(&apple->drm);
		drm_dev_unregister(&apple->drm);
		goto err_unbind;
	}

	mutex_lock(&apple_drm_pm_lock);
	list_add_tail(&apple->pm_node, &apple_drm_pm_list);
	mutex_unlock(&apple_drm_pm_lock);

	return 0;

err_unlock:
	if (retained_modeset)
		drm_modeset_unlock_all(&apple->drm);
err_unbind:
	disable_work_sync(&apple->notch_hotplug);
	disable_work_sync(&apple->notch_console);
	t8132_ext_drm_fini(&apple->drm);
	apple_drm_quiesce_connectors(&apple->drm);
	component_unbind_all(dev, NULL);
	dcp_unlink(&apple->drm);
	return ret;
}

static void apple_drm_uninit(struct device *dev)
{
	struct apple_drm_private *apple = dev_get_drvdata(dev);

	apple_drm_display_withdraw(dev);

	/* An aborted takeover leaves its DCPs running until the reboot. */
	if (apple->aborted)
		return;

	mutex_lock(&apple_drm_pm_lock);
	list_del_init(&apple->pm_node);
	mutex_unlock(&apple_drm_pm_lock);
#ifdef CONFIG_PM_SLEEP
	cancel_work_sync(&apple->pm_resume_work);
#endif

	/* Before anything of the DRM device is torn down. */
	t8132_ext_drm_fini(&apple->drm);
	apple_drm_quiesce_connectors(&apple->drm);
	drm_dev_unplug(&apple->drm);
	drm_atomic_helper_shutdown(&apple->drm);
	/* No sysfs write, commit or master change queues them now. */
	disable_work_sync(&apple->notch_hotplug);
	disable_work_sync(&apple->notch_console);

	component_unbind_all(dev, NULL);

	dcp_unlink(&apple->drm);
	dev_set_drvdata(dev, NULL);
}

static int apple_drm_bind(struct device *dev)
{
	return apple_drm_init(dev);
}

static void apple_drm_unbind(struct device *dev)
{
	apple_drm_uninit(dev);
}

static const struct component_master_ops apple_drm_ops = {
	.bind	= apple_drm_bind,
	.unbind	= apple_drm_unbind,
};

static int add_dcp_components(struct device *dev,
			      struct component_match **matchptr)
{
	struct device_node *np, *endpoint, *port;
	int num = 0;

	for_each_matching_node(np, apple_dcp_id_tbl) {
		if (apple_dcp_usable(np)) {
			drm_of_component_match_add(dev, matchptr,
						   component_compare_of, np);
			num++;
			for_each_endpoint_of_node(np, endpoint) {
				port = of_graph_get_remote_port_parent(endpoint);
				if (!port)
					continue;

#if !IS_ENABLED(CONFIG_DRM_APPLE_AUDIO)
				if (of_device_is_compatible(port, "apple,dpaudio")) {
					of_node_put(port);
					continue;
				}
#endif

				/*
				 * PHY providers (such as ATC PHYs) are not part of the
				 * component collection for the Apple display-subsystem, so
				 * ignore them here.
				 */
				if (of_property_present(port, "#phy-cells")) {
					of_node_put(port);
					continue;
				}

				if (of_device_is_available(port))
					drm_of_component_match_add(dev, matchptr,
							   component_compare_of,
							   port);
				of_node_put(port);
			}
		}
	}

	return num;
}

static int apple_platform_probe(struct platform_device *pdev)
{
	struct device *mdev = &pdev->dev;
	struct component_match *match = NULL;
	int num_dcp, ret;

	/*
	 * Do not bind the display subsystem in a restore kernel while a
	 * resume-from-disk attempt is still outstanding.  See
	 * pm_hibernate_resume_pending().
	 */
	if (pm_hibernate_resume_pending())
		return -EPROBE_DEFER;

	/* add DCP components, handle less than 1 as probe error */
	num_dcp = add_dcp_components(mdev, &match);
	if (num_dcp < 1)
		return -ENODEV;

	ret = component_master_add_with_match(mdev, &apple_drm_ops, match);
	if (ret)
		return ret;

	/* Consumer of every DCP via device links; never blocks unrelated devices. */
	device_enable_async_suspend(mdev);

	/*
	 * The display restores its own state across system sleep, so the PM
	 * core need not switch to the text console first (which flashes the
	 * kernel log on screen on every suspend and resume).
	 */
	pm_vt_switch_required(mdev, false);
	return 0;
}

static void apple_platform_remove(struct platform_device *pdev)
{
	pm_vt_switch_unregister(&pdev->dev);
	component_master_del(&pdev->dev, &apple_drm_ops);
}

static const struct of_device_id of_match[] = {
	{ .compatible = "apple,display-subsystem" },
	{ .compatible = "apple,t6030-display-subsystem" },
	{ .compatible = "apple,t8122-display-subsystem" },
	{ .compatible = "apple,t6031-display-subsystem" },
	{ .compatible = "apple,t6034-display-subsystem" },
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8132)
	{ .compatible = "apple,t8132-display-subsystem" },
	/* Accept the qualified handoff emitted by the existing boot loader. */
	{ .compatible = "apple,t8132-display-diagnostics" },
#endif
	{}
};
MODULE_DEVICE_TABLE(of, of_match);

#ifdef CONFIG_PM_SLEEP
/*
 * Left stopped by a suspend that never reached the commit. Nothing can commit to
 * them, and a refused sleep has to be able to try again.
 */
static bool apple_drm_firmware_stopped(struct apple_drm_private *apple)
{
	struct drm_crtc *crtc;
	bool stopped = false;

	drm_for_each_crtc(crtc, &apple->drm) {
		if (t8132_ext_crtc(crtc) ||
		    !dcp_s2r_firmware_stopped(to_apple_crtc(crtc)->dcp))
			return false;
		stopped = true;
	}

	return stopped;
}

static void apple_drm_resume_outputs(struct apple_drm_private *apple);

/* @stop: the display firmware stopped, as for a real sleep (dcp_t6041_s2r_all()). */
static int apple_drm_sleep(struct device *dev, bool stop)
{
	struct apple_drm_private *apple = dev_get_drvdata(dev);

	/* Still suspended from before a dark wake. */
	if (apple && apple->dark_held) {
		if (stop)
			return dcp_t6041_s2r_all(false);
		return 0;
	}

	if (stop) {
		int ret = dcp_t6041_s2r_all(false);

		if (ret)
			return ret;
	}

	if (apple && !apple->aborted) {
		apple->s2r_skipped = apple_drm_firmware_stopped(apple);
		if (!apple->s2r_skipped) {
			int ret = drm_mode_config_helper_suspend(&apple->drm);

			if (ret) {
				dcp_t6041_s2r_all(true);
				return ret;
			}
		}
	}

	if (!stop) {
		int ret = dcp_t6041_s2idle(false);

		if (ret) {
			if (apple && !apple->aborted && !apple->s2r_skipped)
				apple_drm_resume_outputs(apple);
			return ret;
		}
	}

	return 0;
}

static int apple_platform_suspend(struct device *dev)
{
	return apple_drm_sleep(dev, pm_suspend_via_firmware());
}

/*
 * The DCP of an external display sends the hotplug event for its CRTC
 * itself, once the modes of the new link are in; see dcp_hold_resume_event().
 * Returns false if any of @crtcs needs the event now.
 */
static bool apple_drm_hold_resume_events(struct apple_drm_private *apple, u32 crtcs)
{
	struct drm_crtc *crtc;
	bool held = true;

	drm_for_each_crtc(crtc, &apple->drm) {
		if ((crtcs & drm_crtc_mask(crtc)) && !t8132_ext_crtc(crtc))
			held &= dcp_hold_resume_event(to_apple_crtc(crtc)->dcp);
	}
	return held;
}

static void apple_drm_resume_outputs(struct apple_drm_private *apple)
{
	struct drm_crtc *crtc;
	u32 dropped = 0;

	/* Nothing if this suspend never took the display down. */
	if (dcp_t6041_s2r_all(true))
		dev_err(apple->drm.dev, "T6041 S2R display resume failed\n");
	if (dcp_t6041_s2idle(true))
		dev_err(apple->drm.dev, "T6041 s2idle display resume failed\n");

	/*
	 * dpm_complete() walks devices tail-to-head, so apple_platform_complete()
	 * can run before a dark-held DCP's .complete() if a dark re-suspend
	 * aborted early. Finish any dark-held DCP restart before restoring CRTCs.
	 */
	drm_for_each_crtc(crtc, &apple->drm) {
		if (t8132_ext_crtc(crtc))
			continue;
		dcp_dark_finish(to_apple_crtc(crtc)->dcp);
	}

	apple->dark_held = false;
	if (apple->s2r_skipped)
		return;
	if (apple->drm.mode_config.suspend_state)
		dropped = apple_drm_drop_stale_crtcs(apple->drm.mode_config.suspend_state);
	/* Have userspace set the mode of a CRTC resumed disabled again. */
	if (dropped && apple_drm_hold_resume_events(apple, dropped))
		dropped = 0;
	/* Each CRTC lit again re-arms the capture indicator (dcp_indicator_crtc_lit()). */
	drm_mode_config_helper_resume(&apple->drm);
	if (dropped)
		drm_kms_helper_hotplug_event(&apple->drm);
}

static int apple_platform_resume(struct device *dev)
{
	struct apple_drm_private *apple = dev_get_drvdata(dev);

	if (!apple || apple->aborted) {
		/* Nothing if this suspend never took the display down. */
		if (dcp_t6041_s2r_all(true))
			dev_err(dev, "T6041 S2R display resume failed\n");
		if (dcp_t6041_s2idle(true))
			dev_err(dev, "T6041 s2idle display resume failed\n");
		return 0;
	}

	/* A dark wake goes back to sleep with user space frozen: nothing is lit for it. */
	if (pm_dark_wake()) {
		apple->dark_held = true;
		dev_info(dev, "dark wake: outputs stay off\n");
		return 0;
	}

	apple_drm_resume_outputs(apple);
	return 0;
}

#ifdef CONFIG_HIBERNATION
/*
 * Hibernation (Documentation/driver-api/pm/devices.rst): the display firmware is stopped at
 * .freeze as for a real sleep, so the image holds it stopped by Linux, and stays stopped
 * through the image write: .thaw brings it back only if the hibernation failed, or if the
 * machine suspends instead of powering off, and PM_POST_HIBERNATION does once this kernel
 * goes on after anything else (as amdgpu's .thaw). .restore so starts from the state of the
 * image: a restore by the kernel that wrote it, or after a failed power-off, takes the sleep's
 * return; one through a boot finds firmware the boot loader started anew.
 */
static int apple_platform_freeze(struct device *dev)
{
	struct apple_drm_private *apple = dev_get_drvdata(dev);

	if (apple && apple->hib_thaw_skipped)
		return 0;
	return apple_drm_sleep(dev, true);
}

static int apple_platform_poweroff(struct device *dev)
{
	struct apple_drm_private *apple = dev_get_drvdata(dev);

	/* Still suspended from .freeze after .thaw kept outputs off for image write. */
	if (apple && apple->hib_thaw_skipped)
		return 0;
	return apple_drm_sleep(dev, true);
}

static int apple_platform_thaw(struct device *dev)
{
	struct apple_drm_private *apple = dev_get_drvdata(dev);

	if (!pm_hibernate_is_recovering() && !pm_hibernation_mode_is_suspend()) {
		if (apple)
			apple->hib_thaw_skipped = true;
		return 0;
	}
	return apple_platform_resume(dev);
}

static int apple_platform_restore(struct device *dev)
{
	struct apple_drm_private *apple = dev_get_drvdata(dev);

	if (apple)
		apple->hib_thaw_skipped = false;
	dcp_t6041_hib_restore();
	if (!apple || apple->aborted || apple->s2r_skipped)
		return 0;
	apple_drm_resume_outputs(apple);
	return 0;
}
#endif

/* The suspend after a dark wake failed before it suspended this device. */
static void apple_platform_complete(struct device *dev)
{
	struct apple_drm_private *apple = dev_get_drvdata(dev);

	if (apple && apple->dark_held && !pm_dark_wake())
		apple_drm_resume_outputs(apple);
}

/*
 * Queued at PM_POST_SUSPEND: the sleep failed before ->prepare() reached this
 * device, so ->complete() didn't run either.
 */
static void apple_drm_pm_resume_work(struct work_struct *work)
{
	struct apple_drm_private *apple =
		container_of(work, struct apple_drm_private, pm_resume_work);

#ifdef CONFIG_HIBERNATION
	/* The image was not entered, or was written and the power-off did not come. */
	if (apple->hib_thaw_skipped) {
		apple->hib_thaw_skipped = false;
		apple_platform_resume(apple->drm.dev);
	}
#endif
	if (apple->dark_held) {
		dev_warn(apple->drm.dev, "dark wake over without a resume: outputs back now\n");
		apple_drm_resume_outputs(apple);
	}
}

static int apple_drm_pm_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	struct apple_drm_private *apple;
	int ret;

	/* No restore queued by the last PM_POST_SUSPEND overlaps the next transition. */
	if (action == PM_SUSPEND_PREPARE || action == PM_HIBERNATION_PREPARE ||
	    action == PM_RESTORE_PREPARE)
		flush_workqueue(apple_drm_pm_wq);

	/* The T8132 external outputs' sleep handling (a no-op without them). */
	ret = t8132_ext_drm_pm_event(action);
	if (action != PM_POST_SUSPEND && action != PM_POST_HIBERNATION)
		return ret;

	mutex_lock(&apple_drm_pm_lock);
	list_for_each_entry(apple, &apple_drm_pm_list, pm_node)
		if (apple->dark_held || apple->hib_thaw_skipped)
			queue_work(apple_drm_pm_wq, &apple->pm_resume_work);
	mutex_unlock(&apple_drm_pm_lock);

	return ret;
}

static const struct dev_pm_ops apple_platform_pm_ops = {
	.suspend	= apple_platform_suspend,
	.resume		= apple_platform_resume,
#ifdef CONFIG_HIBERNATION
	.freeze		= apple_platform_freeze,
	.thaw		= apple_platform_thaw,
	.poweroff	= apple_platform_poweroff,
	.restore	= apple_platform_restore,
#endif
	.complete	= apple_platform_complete,
};
#else
static int apple_drm_pm_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	return NOTIFY_DONE;
}
#endif

static struct platform_driver apple_platform_driver = {
	.driver	= {
		.name = "apple-drm",
		.of_match_table	= of_match,
#ifdef CONFIG_PM_SLEEP
		.pm = &apple_platform_pm_ops,
#endif
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe		= apple_platform_probe,
	.remove		= apple_platform_remove,
};


static int __init appledrm_register(void)
{
	int ret;
	if (drm_firmware_drivers_only()) {
		apple_j613_display_fail();
		/* The ISP still needs the indicator API with no DCP bound. */
		return 0;
	}

	/* A refused experimental profile keeps the boot framebuffer available. */
	ret = apple_j613_25g83_coldplug();
	if (ret)
		pr_info("J613/25G83 display handoff refused: %d; keeping boot framebuffer\n", ret);

#if IS_ENABLED(CONFIG_DRM_APPLE_AUDIO)
	ret = dcp_audio_register();
	if (ret) {
		apple_j613_display_fail();
		return ret;
	}
#endif
	ret = dcp_register();
	if (ret)
		goto unregister_audio;
	apple_drm_pm_wq = alloc_ordered_workqueue("appledrm-pm", 0);
	if (!apple_drm_pm_wq) {
		ret = -ENOMEM;
		goto unregister_dcp;
	}
	apple_commit_wq = alloc_workqueue("appledrm-commit", WQ_UNBOUND | WQ_HIGHPRI, 0);
	if (!apple_commit_wq) {
		ret = -ENOMEM;
		goto destroy_wq;
	}
	ret = register_pm_notifier(&apple_drm_pm_nb);
	if (ret)
		goto destroy_commit_wq;
	ret = dcp_fabric_pm_register();
	if (ret)
		goto unregister_pm;
	ret = platform_driver_register(&apple_platform_driver);
	if (!ret)
		return 0;
	dcp_fabric_pm_unregister();
unregister_pm:
	unregister_pm_notifier(&apple_drm_pm_nb);
destroy_commit_wq:
	destroy_workqueue(apple_commit_wq);
destroy_wq:
	destroy_workqueue(apple_drm_pm_wq);
unregister_dcp:
	dcp_unregister();
unregister_audio:
	apple_j613_display_fail();
#if IS_ENABLED(CONFIG_DRM_APPLE_AUDIO)
	dcp_audio_unregister();
#endif
	return ret;
}

static void __exit appledrm_unregister(void)
{
	if (drm_firmware_drivers_only())
		return;

	apple_j613_display_fail();
#if IS_ENABLED(CONFIG_DRM_APPLE_AUDIO)
	dcp_audio_unregister();
#endif
	dcp_unregister();
	platform_driver_unregister(&apple_platform_driver);
	dcp_fabric_pm_unregister();
	unregister_pm_notifier(&apple_drm_pm_nb);
	destroy_workqueue(apple_commit_wq);
	destroy_workqueue(apple_drm_pm_wq);
}

module_init(appledrm_register);
module_exit(appledrm_unregister);

MODULE_AUTHOR("Asahi Linux contributors");
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("Dual MIT/GPL");
/*
 * The DCPs take their HDMI and Type-C route mux controls from the display
 * crossbar. Without this, initramfs generators leave it out, it loads only
 * from the root filesystem, and a DCP probe that waits past the deferred
 * probe timeout (an encrypted root's passphrase prompt) gives up its routes.
 * The same holds for the routes' PHYs: on T6050 they are the combo PHYs of
 * atc-t6050-dp, which appledrm does not otherwise depend on.
 * DCP also asks for the battery temperature once while it starts (see
 * dcp_pmu_temperature()), so have the SMC battery registered by then.
 */
MODULE_SOFTDEP("pre: mux-apple-display-crossbar atc-t6050-dp macsmc-power");

#if IS_ENABLED(CONFIG_DRM_APPLE_KUNIT_TEST)
void apple_test_connector_reset(struct drm_connector *connector)
{
	apple_connector_reset(connector);
}

struct drm_connector_state *
apple_test_connector_duplicate_state(struct drm_connector *connector)
{
	return apple_connector_duplicate_state(connector);
}

void apple_test_connector_destroy_state(struct drm_connector *connector,
					struct drm_connector_state *state)
{
	apple_connector_destroy_state(connector, state);
}
#endif
