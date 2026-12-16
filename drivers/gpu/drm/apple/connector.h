// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* "Copyright" 2021 Alyssa Rosenzweig */

#ifndef __APPLE_CONNECTOR_H__
#define __APPLE_CONNECTOR_H__

#include <linux/workqueue.h>

#include <drm/drm_atomic.h>
#include "drm/drm_connector.h"
#include "drm/drm_edid.h"

struct apple_connector;

#include "dcp-internal.h"

void dcp_hotplug(struct work_struct *work);
bool dcp_connector_connected(struct apple_connector *connector);
void dcp_queue_hotplug(struct apple_connector *connector);
void dcp_route_failure_notify(struct apple_connector *connector);
void dcp_retrain_oob(struct apple_connector *connector);
void dcp_typec_probe_dropped(struct apple_connector *connector);
enum drm_connector_status apple_connector_detect(struct drm_connector *connector, bool force);

void apple_connector_backlight_init(struct apple_connector *connector);
void apple_connector_backlight_sync(struct apple_connector *connector);
int apple_connector_backlight_late_register(struct apple_connector *connector);
void apple_connector_backlight_early_unregister(struct apple_connector *connector);

/*
 * How many DCP pipelines may offer a route to one Type-C port.  The Type-C mux
 * class caps the mode-switch providers per connector (TYPEC_MUX_MAX_DEVS) and
 * the ATC PHY already claims one of those slots, so this is generous.
 */
struct apple_connector {
	struct drm_connector base;
	bool connected;

	/* The pipeline currently driving this connector, NULL if unrouted. */
	struct platform_device *dcp;

	/* An external display's DDC bus (dcp-ddc.c), NULL for a panel. */
	struct i2c_adapter *ddc;

	/*
	 * A Type-C connector has one encoder covering its allowed pipelines.
	 * T6050 has a connector per port/pipeline pair with a single CRTC;
	 * other platforms have a connector per port or USB4 stream.
	 * One encoder per pipeline would describe the same hardware, but
	 * userspace takes the CRTCs a connector can use to be what all of its
	 * encoders have in common, and single-pipeline encoders have nothing
	 * in common.
	 */
	struct drm_encoder *port_encoder;

	/* the CRTCs of every pipeline that can drive the port */
	u32 candidate_crtcs;

	const struct drm_edid *drm_edid;
	bool drm_edid_firmware_derived;
	bool edid_invalidation_pending;
	/* The sink is live on this pipeline; a change invalidates its EDID. */
	bool edid_live;
	u64 drm_edid_generation;
	u64 drm_edid_service_epoch;
	/* The published EDID's identity, for the link report: maker, product, block 0's CRC */
	u16 edid_maker, edid_product;
	u32 edid_crc;

	/* Workqueue for sending hotplug events to the associated device */
	struct work_struct hotplug_wq;
	atomic_t hotplug_reasons;

	/*
	 * Dropping this connector's CRTC after its Type-C cable is gone.  Out
	 * of line because the cable path cannot take the modeset locks.
	 */
	struct work_struct release_crtc_wq;

	struct mutex chunk_lock;

	struct dcp_chunks color_elements;
	struct dcp_chunks timing_elements;
	struct dcp_chunks display_attributes;
	struct dcp_chunks transport;

	/*
	 * Backlight of an external display that DCP can drive, registered
	 * while such a display is connected.  bl_lock serialises
	 * registration against the connector's sysfs lifetime.
	 */
	struct mutex bl_lock;
	struct work_struct bl_sync_wq;	/* apple_connector_backlight_sync() */
	struct work_struct bl_commit_wq; /* sends a new level */
	struct backlight_device *bl_dev;
	bool bl_allowed;	/* between late_register and early_unregister */
	/*
	 * Kept across replug and applied on every power-on, once userspace has
	 * chosen one; -1 until then, and nothing is sent.
	 */
	int bl_level;
	/*
	 * The height limit of the probe in progress (fill_modes(), under
	 * mode_config.mutex): a client whose surface is shorter than the panel,
	 * the console's, is offered the notch-free modes (dcp-notch.h).
	 */
	u32 probe_max_y;

	/* Committed DRM scaling mode; read locklessly during mode probing. */
	u8 scaling_mode;

	/* Committed "underscan" properties: off, or the borders per side. */
	bool underscan;
	u8 underscan_hborder;
	u8 underscan_vborder;

	/*
	 * Content Protection (dcp-hdcp-drv.h): the property is attached, and
	 * what the last commit asked for. Written by the commit tail, read by
	 * the display processor that drives the connector.
	 */
	bool hdcp_attached;
	bool hdcp_want;
	u8 hdcp_type;
};

#define to_apple_connector(x) container_of(x, struct apple_connector, base)

void apple_connector_edid_init(struct apple_connector *connector);
void apple_connector_invalidate_edid(struct apple_connector *connector);
void apple_connector_edid_set_live(struct apple_connector *connector, bool live);
void apple_connector_set_pipeline(struct apple_connector *connector,
				  struct platform_device *pdev);

void apple_connector_debugfs_init(struct drm_connector *connector, struct dentry *root);

void dcp_connector_update_dict(struct apple_connector *connector, const char *key,
			       struct dcp_chunks *chunks);
void apple_connector_release_crtc(struct work_struct *work);
void apple_connector_queue_release_crtc(struct apple_connector *apple_connector);

#if IS_ENABLED(CONFIG_DRM_APPLE_KUNIT_TEST)
struct drm_connector_helper_funcs;
int apple_test_atomic_check(struct drm_device *dev, struct drm_atomic_commit *state);
const struct drm_connector_helper_funcs *apple_test_connector_helper_funcs(void);
void apple_test_connector_reset(struct drm_connector *connector);
struct drm_connector_state *
apple_test_connector_duplicate_state(struct drm_connector *connector);
void apple_test_connector_destroy_state(struct drm_connector *connector,
					struct drm_connector_state *state);
#endif

#endif
