// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2021 Alyssa Rosenzweig */

#ifndef __APPLE_DCP_H__
#define __APPLE_DCP_H__

#include <drm/drm_atomic.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fourcc.h>

#include "connector.h"
#include "dcp-internal.h"
#include "dcp-fabric.h"
#include "parser.h"

bool dcp_h17p_external_supported(struct device_node *np);
bool dcp_h17p_external_v27(struct device_node *np);
bool dcp_h17p_external_ready(struct device_node *np);

struct apple_atomic_state {
	struct drm_atomic_commit base;
	/* Failed route transactions suppress both CRTC enables in this commit. */
	u32 failed_routes;
};

#define to_apple_atomic_state(s) container_of(s, struct apple_atomic_state, base)
struct apple_crtc {
	struct drm_crtc base;
	struct drm_pending_vblank_event *event;
	bool vsync_disabled;

	/* Reference to the DCP device owning this CRTC */
	struct platform_device *dcp;

	/* External scanout keeps the fabric up while the CRTC is active. */
	bool fabric_held;

	/*
	 * DCP has no vblank interrupt or counter. Flip-complete events carry
	 * a sequence estimated from the flip time and the mode's refresh
	 * rate. Protected by the DRM event_lock.
	 */
	u64 flip_seq;
	ktime_t flip_seq_time;
};

#define to_apple_crtc(x) container_of(x, struct apple_crtc, base)

/*
 * The pmgr-misc fabric hold (linux/soc/apple/pmgr-misc.h, 010-soc). Declared
 * here until that header is in this tree; apple_drv.c resolves both with
 * symbol_get() and behaves as their !CONFIG_APPLE_PMGR_MISC stubs without a
 * provider.
 */
#ifndef __LINUX_SOC_APPLE_PMGR_MISC_H
int apple_pmgr_fabric_hold(void);
void apple_pmgr_fabric_release(void);
#endif

struct apple_encoder {
	struct drm_encoder base;
};

#define to_apple_encoder(x) container_of(x, struct apple_encoder, base)

/* The IOMFB queue's worker, of the commit tail's priority (apple_drv.c). */
struct workqueue_struct *apple_iomfb_wq(void);

void dcp_poweroff(struct platform_device *pdev);
bool dcp_sleep_keeps_firmware(struct device *dev);
int dcp_typec_prepare_route(struct apple_dcp *dcp);
int dcp_poweron(struct platform_device *pdev);
int dcp_external_recover(struct platform_device *pdev);
bool dcp_external_pipe_off(struct platform_device *pdev);
int dcp_peer_hints_v27(struct apple_dcp *dcp, struct dptx_port *port,
		      const void *data, size_t size, void *reply, size_t reply_size);
bool dcp_peer_tiling_state_v27(struct apple_dcp *dcp, bool write,
			      u32 event, u32 param, u32 *value);
void dcp_peer_display_ids_v27(struct apple_dcp *dcp, u32 own, u32 related);
int dcp_peer_modeset_v27(struct apple_dcp *dcp, u32 timing, u32 color, u32 min_vrr);
bool dcp_peer_needs_pair_v27(struct apple_dcp *dcp, u32 clock_khz);
bool dcp_peer_mode_limited_v27(struct apple_dcp *dcp, u32 clock_khz);
void dcp_peer_limit_update_v27(struct drm_device *drm);
int dcp_peer_check_v27(struct apple_dcp *dcp, struct drm_atomic_commit *commit,
		       struct drm_crtc_state *crtc_state);
int dcp_peer_color_v27(struct apple_dcp *dcp, struct iomfb_set_matrix_req *matrix);
int dcp_peer_stop_v27(struct apple_dcp *dcp);
int dcp_peer_stop_wait_v27(struct apple_dcp *dcp, unsigned int timeout_ms);
struct apple_dcp *dcp_peer_scanout_v27(struct apple_dcp *dcp);
void dcp_peer_swap_armed_v27(struct apple_dcp *dcp, u32 id);
void dcp_peer_swap_failed_v27(struct apple_dcp *dcp);
void dcp_peer_record_retired_v27(struct apple_dcp *dcp, u32 swap_id);
bool dcp_peer_swap_complete_v27(struct apple_dcp *dcp, u32 id, ktime_t now, bool shown,
				void (*report)(struct apple_dcp *, u32, ktime_t, bool));
int dcp_set_crc(struct drm_crtc *crtc, bool enabled);
int dcp_crtc_atomic_check(struct drm_crtc *crtc, struct drm_atomic_commit *commit);
int dcp_get_connector_type(struct platform_device *pdev);
bool dcp_fw_compat_is_12_x(struct platform_device *pdev);
bool dcp_fw_compat_is_14_7(struct platform_device *pdev);
bool dcp_v14_7_is_internal(struct platform_device *pdev);
bool dcp_v14_7_is_external(struct platform_device *pdev);
bool dcp_fw_compat_is_desktop(struct platform_device *pdev);
bool dcp_caches_scanout(struct platform_device *pdev);
bool dcp_panel_edr(struct platform_device *pdev);
bool dcp_ext_color_props_supported(struct platform_device *pdev);
bool dcp_pdev_scaling_supported(struct platform_device *pdev);
unsigned int dcp_gamma_lut_size(struct platform_device *pdev);
/* Whether a DCP reporting firmware-compat @compat runs the firmware-27 instance. */
enum dcp_v27_admission {
	DCP_V27_NOT_V27,	/* older than 27: the older interfaces decide */
	DCP_V27_NO_TABLE,	/* 27 or later, no method table for the build */
	DCP_V27_INCOMPLETE,	/* 27 or later, a method has no known ID */
	DCP_V27_ADMITTED,
};

struct dcp_method_entry;
enum dcp_v27_admission dcp_v27_admission(const char *compat,
					 const struct dcp_method_entry **methods,
					 const char **missing,
					 unsigned int *num_missing);
/* T6041 external display processors may join the DRM device. */
bool dcp_t6041_ext_enabled(void);
void dcp_backlight_takeover_registered(struct platform_device *pdev);
int dcp_takeover_trial(struct platform_device *pdev, const char **reason);
void dcp_takeover_aborted(struct platform_device *pdev);
bool dcp_ext_unusable(struct platform_device *pdev);
void dcp_clamshell_probed(struct apple_connector *connector, bool connected);
unsigned long* dcp_get_iomfb_surfaces(struct platform_device *pdev);
int dcp_start(struct platform_device *pdev);
int dcp_activate(struct platform_device *pdev);
void dcp_ext26_open_services(struct apple_dcp *dcp);
int dcp_ext26_layout_stop(struct apple_dcp *dcp);
int dcp_wait_ready(struct platform_device *pdev, u64 timeout);
void dcp_flush(struct drm_crtc *crtc, struct drm_atomic_commit *commit);
bool dcp_boot_surface_pending(struct platform_device *pdev);
bool dcp_hdr_metadata_live(struct platform_device *pdev);
bool dcp_edr_live(struct platform_device *pdev);
void dcp_retain_framebuffer(struct platform_device *pdev,
			    struct dcp_fb_reference *entry);
void dcp_arm_retained_framebuffers(struct apple_dcp *dcp, u32 swap_id);
void dcp_unarm_retained_framebuffers(struct apple_dcp *dcp, u32 swap_id);
int dcp_fb_mirror(struct apple_dcp *dcp, struct drm_framebuffer *fb);
struct drm_gem_dma_object;
void dcp_fb_unmirror(struct platform_device *pdev, struct drm_gem_dma_object *obj);
void dcp_release_retained_framebuffers(struct apple_dcp *dcp, u32 swap_id);
void dcp_release_all_retained_framebuffers(struct apple_dcp *dcp);
bool dcp_is_initialized(struct platform_device *pdev);
void apple_crtc_vblank(struct apple_crtc *apple);
void dcp_drm_crtc_vblank(struct apple_crtc *crtc);
void dcp_drm_crtc_error(struct apple_crtc *crtc,
			struct drm_crtc_state *state, int error);
void dcp_drm_crtc_flip_lost(struct apple_crtc *crtc,
			    struct completion *flip_done, int error);
int dcp_get_modes(struct drm_connector *connector);
int dcp_add_scaled_modes(struct drm_connector *connector);
enum drm_mode_status dcp_mode_valid(struct drm_connector *connector,
				    const struct drm_display_mode *mode);
int dcp_crtc_atomic_modeset(struct drm_crtc *crtc,
			    struct drm_atomic_commit *commit);
bool dcp_crtc_can_retrain(struct drm_crtc *crtc, struct apple_connector *connector);
bool dcp_crtc_needs_route_start(struct apple_dcp *dcp);
bool dcp_crtc_route_ready(struct drm_crtc *crtc, struct drm_atomic_commit *commit,
			  bool fresh);
bool dcp_has_mode(struct apple_dcp *dcp, const struct drm_display_mode *mode);
bool dcp_resolve_phys_mode_for_notch(struct apple_dcp *dcp,
				     const struct drm_display_mode *mode,
				     unsigned int scaling_mode,
				     enum dcp_notch_policy notch_policy,
				     struct drm_display_mode *out_phys);
bool dcp_resolve_phys_mode(struct apple_dcp *dcp,
			   const struct drm_display_mode *mode,
			   unsigned int scaling_mode,
			   struct drm_display_mode *out_phys);
unsigned int dcp_commit_scaling_mode(struct apple_dcp *dcp,
				     struct drm_crtc *crtc,
				     struct drm_atomic_commit *commit);
bool apple_commit_underscan(struct apple_dcp *dcp, struct drm_crtc *crtc,
			    struct drm_atomic_commit *commit,
			    u32 *hborder, u32 *vborder);
bool dcp_crtc_mode_fixup(struct drm_crtc *crtc,
			 const struct drm_display_mode *mode,
			 struct drm_display_mode *adjusted_mode);
void dcp_set_dimensions(struct apple_dcp *dcp, u64 generation);
void dcp_panel_read_dimensions(struct apple_dcp *dcp, struct device_node *panel_np);
void dcp_update_connector_dimensions(struct apple_dcp *dcp,
				     struct drm_connector *connector);
/* May sleep on 14.7/ext26 mailboxes; uses atomic sends on other firmware. */
int dcp_send_message_ret(struct apple_dcp *dcp, u8 endpoint, u64 message);
void dcp_send_message(struct apple_dcp *dcp, u8 endpoint, u64 message);

int dcp_dptx_connect_oob(struct platform_device *pdev, u32 port);
void dcp_typec_attach_deferred(struct apple_dcp *dcp);
void dcp_typec_attach_repeated(struct apple_dcp *dcp);
bool dcp_t6030_ext_native(const struct device_node *np);
bool dcp_ext_firmware_admitted(const struct device_node *np);
struct device_node *dcp_ext_cpu_domain(const struct device_node *np);
void dcp_external_ready(struct apple_dcp *dcp);
void dcp_external_retry(struct apple_dcp *dcp, const char *why, int error,
			unsigned int base_ms);
void dcp_external_retry_work(struct work_struct *work);
int dcp_dptx_sink_irq(struct apple_dcp *dcp);
void dcp_tb_event_work(struct work_struct *work);
void dcp_queue_typec_reconnect(struct apple_dcp *dcp, unsigned long delay);
int dcp_dptx_recover_irq(struct apple_dcp *dcp);
int dcp_dptx_park(struct apple_dcp *dcp);
int dcp_dptx_disconnect_oob(struct platform_device *pdev, u32 port);
int dcp_dptx_unplug_oob(struct platform_device *pdev, u32 port);
int dcp_fabric_pm_register(void);
void dcp_fabric_pm_unregister(void);
bool dcp_hold_resume_event(struct platform_device *pdev);
bool dcp_s2r_firmware_stopped(struct platform_device *pdev);
void dcp_dark_finish(struct platform_device *pdev);
int dcp_t6041_s2r_all(bool start);
bool dcp_ext_relinks(struct apple_dcp *dcp);
void dcp_t6041_hib_restore(void);
int dcp_t6041_s2idle(bool start);

int iomfb_start_rtkit(struct apple_dcp *dcp);
void iomfb_ext26_start(struct apple_dcp *dcp);
void iomfb_shutdown(struct apple_dcp *dcp);
/* rtkit message handler for IOMFB messages */
void iomfb_recv_msg(struct apple_dcp *dcp, u64 message);

int systemep_init(struct apple_dcp *dcp);
int dptxep_init(struct apple_dcp *dcp);
int dptxep_init_desktop(struct apple_dcp *dcp, u32 endpoint);
int dptx_controller_init(struct apple_dcp *dcp);
int ibootep_init(struct apple_dcp *dcp);
int dpavservep_init(struct apple_dcp *dcp);
int panelavep_init(struct apple_dcp *dcp);
int avep_init(struct apple_dcp *dcp);


int __init dcp_register(void);
void dcp_unregister(void);

int __init dcp_audio_register(void);
void dcp_audio_unregister(void);

int apple_j613_25g83_coldplug(void);
unsigned int apple_j613_25g83_clock_hz(void);
/* A J613, or a J615 whose boot loader carries the experimental opt-in. */
bool apple_t8122_25g83_board(void);

void dcp_typec_hybrid_first_dt(void);
void dcp_fabric_hdmi_unplugged(struct apple_dcp *dcp);
void dcp_hdmi_suspend(struct apple_dcp *dcp);
void dcp_hdmi_unplugged_in_sleep(struct apple_dcp *dcp);
void dcp_hdmi_disconnect(struct apple_dcp *dcp);
void dcp_fabric_hybrid_kick(struct apple_dcp *dcp, unsigned int delay_ms);
void dcp_hdmi_yield_link(struct apple_dcp *dcp);
void dcp_link_recovery_schedule(struct apple_dcp *dcp);
void dcp_ext_plug_done(struct apple_dcp *dcp, bool plug);

/* Desktop 26.6 dual-pipe peer (dcp-peer-v26_6.inc, included from dcp.c) */
struct dptx_port;
int dcp_peer_hints_26_6(struct apple_dcp *dcp, struct dptx_port *port,
			const void *data, size_t size,
			void *reply, size_t reply_size);
bool dcp_peer_tiling_state_26_6(struct apple_dcp *dcp, bool write,
				u32 event, u32 param, u32 *value);
void dcp_peer_display_ids(struct apple_dcp *dcp, u32 own, u32 related);
struct dcp_swap_submit_req_v26_6_desktop;
int dcp_peer_drm_modeset_26_6(struct apple_dcp *dcp, u32 hdisplay,
			      u32 timing, u32 color, u32 min_vrr);
void dcp_peer_swap_submit_26_6(struct apple_dcp *dcp,
			       struct dcp_swap_submit_req_v26_6_desktop *req,
			       u32 swap_id);
bool dcp_peer_swap_complete_26_6(struct apple_dcp *dcp, u32 swap_id);
int dcp_peer_stop_26_6(struct apple_dcp *dcp);
void dcp_peer_release_26_6(struct apple_dcp *dcp);
void dcp_peer_bound_26_6(struct apple_dcp *dcp);

bool dcp_notch_mode_known(struct apple_dcp *dcp, const struct drm_display_mode *mode);

struct seq_file;
struct dcp_m4_ioreport_sample;
void iomfb_ioreport_show(struct seq_file *m,
			 const struct dcp_m4_ioreport_sample *sample);

#if IS_ENABLED(CONFIG_KUNIT)
struct drm_device;
struct drm_mode_create_dumb;
int apple_drm_size_dumb(struct drm_device *drm,
			struct drm_mode_create_dumb *args);
#endif

#endif
