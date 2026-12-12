// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2021 Alyssa Rosenzweig */

#ifndef __APPLE_DCP_INTERNAL_H__
#define __APPLE_DCP_INTERNAL_H__

#include <linux/capture_privacy.h>

#include "dcp-indicator.h"
#include "dcp-notch.h"
#include "dcp-scale.h"
#include <linux/soc/apple/panel-notch.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_mode.h>
#include <linux/atomic.h>
#include <linux/backlight.h>
#include <linux/bitmap.h>
#include <linux/device.h>
#include <linux/ioport.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/xarray.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/mux/consumer.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/usb/typec_mux.h>

#include "afk-ticket.h"
#include "dcp-fabric.h"
#include "dcp-peer-v26_6.h"
#include "dcp-fabric-session.h"
#include "dcp-relink.h"
#include "dptxep.h"
#include "dcp_backlight.h"
#include "dcp-announce.h"
#include "dcp-color.h"
#include "dcp-display-metadata.h"
#include "dcp-metadata-epoch.h"
#include "dcp-180hz.h"
#include "dcp-refresh.h"
#include "iomfb.h"
#include "iomfb_h17p.h"
#include "iomfb_v27.h"
#include "iomfb-state.h"
#include "iomfb_v12_3.h"
#include "iomfb_v13_3.h"
#include "iomfb_v14_7.h"
#include "iomfb_v14_7_tpl.h"
#include "iomfb_v26_6.h"
#include "iomfb_v26_6_desktop.h"
#include "dcp-peer-frames-v27.h"
#include "epic/dpavservep.h"
#include "version_utils.h"

#define DCP_MAX_PLANES 4
/* Bounds the CRTC power cycles a rebuilt T6020 tunnel may trigger. */
#define DCP_TUNNEL_POWER_CYCLES 2

struct apple_dcp;
struct iomfb_m4;
struct ext26_control;
struct apple_dcp_afkep;
struct dcp_method_entry;

/* Snapshot of a completed present, independent of the latest DRM state. */
struct iomfb_scanout_h17p {
	struct dcp_swap_submit_req_h17p request;
	struct drm_framebuffer *fb[SWAP_SURFACES];
	/* On iomfb.dropped while the firmware may still read a dropped present. */
	struct list_head link;
};

/* One operation, including all of its nested replies and present completion. */
struct iomfb_transaction {
	struct list_head link;
	void (*start)(struct apple_dcp *dcp, struct iomfb_transaction *transaction);
	void (*release)(struct iomfb_transaction *transaction);
	struct dcp_backlight_present backlight;
	bool backlight_reserved;
	bool backlight_failed;
	bool brightness_only;
	bool presentation;
	bool completed;
	/* A paced rate's frame time (dcp_paced_rates()); 0 sends at once. */
	u32 pace_ns;
};
struct apple_dcp_typec_port;

void dcp_swap_watchdog_arm(struct apple_dcp *dcp);
void dcp_swap_watchdog_keep(struct apple_dcp *dcp);
void dcp_swap_watchdog_cancel(struct apple_dcp *dcp);
void dcp_swap_watchdog_complete(struct apple_dcp *dcp);
bool dcp_swap_lost(struct apple_dcp *dcp, u32 swap_id);
void dcp_retry_placeholder_edid(struct apple_dcp *dcp,
				const struct drm_edid *drm_edid);
bool dcp_typec_relink(struct apple_dcp *dcp);
bool dcp_typec_sink_relink(struct apple_dcp *dcp);
void dcp_typec_fw_hotplug(struct apple_dcp *dcp, bool connected);
void dcp_typec_claim(struct apple_dcp *dcp);
u32 dcp_typec_fw_unplugs(struct apple_dcp *dcp);
void dcp_typec_end_unplugged_for_sleep(struct apple_dcp *dcp);

/* The Type-C display of the CRTC's session, as the firmware reported it. */
enum dcp_typec_fw_display {
	/* Its unplug not both announced by the Type-C mux and reported */
	DCP_TYPEC_FW_SESSION,
	/* Its unplug reported, and no display since */
	DCP_TYPEC_FW_UNPLUGGED,
	/* Its unplug reported, and another display since */
	DCP_TYPEC_FW_REPLACED,
};

enum dcp_typec_fw_display dcp_typec_fw_display(struct apple_dcp *dcp);

struct dcpav_service_epic;

enum {
	SYSTEM_ENDPOINT = 0x20,
	TEST_ENDPOINT = 0x21,
	DCP_EXPERT_ENDPOINT = 0x22,
	DISP0_ENDPOINT = 0x23,
	DPTX_CONTROLLER_ENDPOINT = 0x24,
	/*
	 * The same endpoint on T6030 14.7 firmware: the DPAV controller that
	 * publishes the port service used by DPTX 0x2a.
	 */
	DPAV_CTRL_ENDPOINT = 0x24,
	/* Desktop 26.x (T6041) auxiliary endpoints, see dcp_start_desktop(). */
	EPIC25_ENDPOINT = 0x25,
	DPSAC_ENDPOINT = 0x26,
	DPDEV_ENDPOINT = 0x27,
	EPIC2C_ENDPOINT = 0x2c,
	DPAVSERV_ENDPOINT = 0x28,
	DPAVSERV_ENDPOINT_V2 = 0x2a,
	AV_ENDPOINT = 0x29,
	/* Desktop 26.x separates the audio service from AV device control. */
	AV_AUDIO_ENDPOINT_DESKTOP = 0x2b,
	DPTX_ENDPOINT = 0x2a,
	DPTX_ENDPOINT_V2 = 0x2c,
	/*
	 * Compact desktop/M4 firmware: the panel processor advertises
	 * dcpav-video-interface-epic on 0x2b, the external ones the audio
	 * service (AV_AUDIO_ENDPOINT_DESKTOP).  Nothing HDCP lives here.
	 */
	AV_VIDEO_ENDPOINT = 0x2b,
	/*
	 * 0x2d is the remote allocator for the IOMFB firmware (H17P, 27.0
	 * internal), which must be started before IOMFB.  Compact desktop/M4
	 * firmware advertises dcpdptx-hdcp-interface on it instead, one per
	 * processor (disp0, dispext0, dispext1).  Bind HDCP by service name.
	 */
	REMOTE_ALLOC_ENDPOINT = 0x2d,
	DPTX_HDCP_ENDPOINT = 0x2d,
	IOMFB_ENDPOINT = 0x37,
};

/* Temporary backing for a chunked transfer via setDCPAVPropStart/Chunk/End */
struct dcp_chunks {
	u64 modes_generation;
	size_t length;
	void *data;
	size_t received;
	bool contiguous;
	bool payload_complete;
	struct dcp_metadata_ticket metadata_ticket;
	u64 av_service_epoch; /* Captured at property start, never at publication. */
	struct dcp_metadata_ticket mode_ticket;
	u64 automatic_connection_sequence;
	bool automatic_service_pending;
};

#define DCP_MAX_MAPPINGS (128) /* should be enough */
#define MAX_DISP_REGISTERS (7)

struct dcp_mem_descriptor {
	size_t size;
	void *buf;
	dma_addr_t dva;
	struct sg_table map;
	u64 reg;
	/* live iommu mappings installed by dcpep_cb_map_piodma() */
	bool piodma_mapped;
};

/* Limit on call stack depth (arbitrary). Some nesting is required */
#define DCP_MAX_CALL_DEPTH 8

typedef void (*dcp_callback_t)(struct apple_dcp *, void *, void *);

/* The opaque-X property of a panel pipe, from power-on (iomfb.c). */
enum iomfb_opaque_x_state {
	IOMFB_OPAQUE_X_WAITING,
	IOMFB_OPAQUE_X_NEEDED,
	IOMFB_OPAQUE_X_QUEUED,
	IOMFB_OPAQUE_X_READY,
	/* Firmware 27 refused the property: X stays alpha until the next power-on. */
	IOMFB_OPAQUE_X_REFUSED,
};

struct dcp_channel {
	dcp_callback_t callbacks[DCP_MAX_CALL_DEPTH];
	void *cookies[DCP_MAX_CALL_DEPTH];
	void *output[DCP_MAX_CALL_DEPTH];
	/* Header of each pending AP command record, as dcp_push() wrote it */
	struct dcp_packet_header header[DCP_MAX_CALL_DEPTH];
	u16 end[DCP_MAX_CALL_DEPTH];
	/*
	 * True for a frame that holds an AP command waiting for its ack, false
	 * for a firmware callback waiting for ours. An ack from the firmware
	 * only completes the former, dcp_ack() only answers the latter.
	 */
	bool command[DCP_MAX_CALL_DEPTH];
	/*
	 * Callback records are copied once into a private slot in @cb_shadow
	 * for their call depth and handled only from that copy: the
	 * firmware can rewrite shared memory at any time. A callback's reply
	 * is built in the copy and written back once, to @cb_reply (in the
	 * shared record), when the callback is acked. NULL for command frames.
	 */
	u8 *cb_shadow;
	void *cb_reply[DCP_MAX_CALL_DEPTH];
	u32 cb_reply_len[DCP_MAX_CALL_DEPTH];

	/* Current depth of the call stack. Less than DCP_MAX_CALL_DEPTH */
	u8 depth;
	/* Already warned about busy channel */
	bool warned_busy;
};

struct dcp_fb_reference {
	struct list_head head;
	struct drm_framebuffer *fb;
	/*
	 * Id of the swap that unbinds @fb, i.e. the one that puts its
	 * replacement on screen.  Only meaningful once @armed is set: the
	 * firmware assigns the id in the swap_start reply, which happens after
	 * the atomic commit that displaced @fb has already queued this entry.
	 */
	u32 swap_id;
	bool armed;
};

#define MAX_NOTCH_HEIGHT 160

struct device_node;
bool dcp_boot_show_notch(const struct device_node *chosen);

/*
 * Rows of the panel behind a boot framebuffer of @fb_height rows. A board with
 * a @known_height (non-zero) already tells whether the boot loader kept the
 * @notch rows: fb_height == known_height means kept, otherwise hidden. When
 * @known_height is 0 (unsized board), trust @notch_kept (aura sets
 * chosen.asahi,show-notch=1 when it keeps the notch rows).
 */
static inline u32 dcp_boot_panel_height(u32 fb_height, u32 notch,
					u32 known_height, bool notch_kept)
{
	if (notch && (fb_height == known_height || (!known_height && notch_kept)))
		return fb_height;
	return fb_height + notch;
}

struct dcp_brightness {
	struct backlight_device *bl_dev;
	u32 maximum;
	/* apple,min-brightness: lowest level a request reaches, 0 for none. */
	u32 minimum;
	u32 dac;
	int nits;
	int scale;
	bool update;
	/* A level was written through the backlight device (desktop 26.x). */
	bool requested;
	/*
	 * Fade between levels where the firmware takes a DAC value in each
	 * swap.  level is the one set last, in nits; crtc mutex.
	 */
	struct delayed_work fade_work;
	unsigned long fade_start;
	u32 level;
	/*
	 * Level 0 was requested: the swap switches the backlight off (bl_power
	 * 0), as the poweroff swap does.
	 */
	bool off;
	u32 fade_from;
	u32 fade_to;
	bool fading;
	/*
	 * Without the present-coupled policy: the level the last present set
	 * (struct dcp_bl_presented), while nits is the firmware's report.
	 * Under the backlight lock.
	 */
	struct dcp_bl_presented presented;
};

struct audiosrv_data;

/** laptop/AiO integrated panel parameters from DT */
struct dcp_panel {
	/// panel width in millimeter
	int width_mm;
	/// panel height in millimeter (may reflect adj-height-mm if statically cropped)
	int height_mm;
	/// full uncropped panel height in millimeter
	int full_height_mm;
	/// height below the notch rows (adj-height-mm), 0 if not given
	u32 adj_height_mm;
	/// panel has a mini-LED backlight
	bool has_mini_led;
	/// peak panel luminance in nits, for EDR (0 if unknown or no EDR headroom)
	u32 peak_nits;
	/// EDR headroom ceiling x1000 from the ADT (0: the panel has no EDR headroom)
	u32 edr_ceiling;
	/// calibrated colour target from the raw ADT; NULL if not given
	const struct dcp_color_space *color_target;
	/// panel gamut parsed from the raw ADT; UNSPECIFIED if absent
	enum dcp_panel_gamut gamut;
};

/*
 * The internal display's power words for hw.s2r, see dcp_s2r_domains_off(): its domains'
 * offsets in "ps", its retention controls in "pwrgate" (the PMGR's per-device "retention"
 * words: flip-flops 3 off / 0 on, memories 0 off / 1 on), and the DART streams its firmware
 * and scanout use.
 */
struct dcp_s2r_layout {
	u32 disp_cpu;
	u32 disp_fe;
	u32 disp_sys;
	u32 ret_ff;
	u32 ret_mem;
	u32 dcp_streams;
	u32 disp_streams;
	/* "pmc-dcp" counts the powered DCPs: T8132 and T8140 only */
	bool pmc_dcp;
	/* Firmware 27 power chain from leaf to root: FE, CPU, SYS on T6031. */
	bool fe_first;
	/*
	 * From the device tree (dcp_s2r_layout_from_dt()): only the @*_mask bits of a
	 * retention word are written, @*_off while off and the value read at probe back on.
	 * Zero masks: the whole words, as above.
	 */
	u32 ret_ff_mask, ret_ff_off, ret_ff_on;
	u32 ret_mem_mask, ret_mem_off, ret_mem_on;
};

/*
 * One display power chain parsed from a child node of
 * apple,t6041-display-power. domains[] is ordered sys, fe, cpu, then child
 * sub-domains (parent-before-child; powered off in reverse).
 */
struct dcp_t6041_chain {
	const char *name;
	u32 reg;
	bool is_main;
	void __iomem *gapf;
	void __iomem *pg_a;
	void __iomem *pg_b;
	void __iomem *fabric;
	void __iomem **domains;
	u32 *child_saved;
	unsigned int num_domains;
	/* T6040: an external chain's child_saved holds what its stop found */
	bool child_valid;
	/*
	 * T6041: the external DCP this chain powers (apple,dcp), restarted after the wake as
	 * T6040's are; 0 if none, and that DCP stays off after the wake.
	 */
	phandle dcp;
};

/*
 * Mapped register windows and display power chains from apple,display-power
 * (apple,t6041-display-power) for host-driven T6041 suspend-to-RAM; mapped
 * once at probe.
 */
struct dcp_t6041_power {
	void __iomem *pmc_dcp;
	void __iomem *pwrgate;
	void __iomem *pwrgate_aux;
	void __iomem *gapf;
	void __iomem *axi2af;
	struct dcp_t6041_chain *chains;
	unsigned int num_chains;
	struct dcp_t6041_chain *main_chain;
	bool child_valid;
	u32 boot_ps[3];
	bool boot_ps_valid;
	/* From display-power match data: the external DCPs are restarted after the wake */
	bool relink_ext;
};

/*
 * Identity of a fixed internal panel, for the EDID published on its
 * connector.  Any processor with an internal panel allocates it; the boot
 * loader's ADT supplies the fallback, and firmware metadata or a raw panel
 * EDID replace that when the firmware reports one.  metadata.lock.
 */
struct dcp_panel_identity {
	/* Identity supplied by this fixed panel, independent of optional color data. */
	struct dcp_display_metadata metadata;
	struct dcp_display_metadata adt;
	u64 generation;
	bool metadata_valid;
	u8 raw_edid[4096];
	size_t raw_edid_size;
};

enum dcp_iomfb_method_profile {
	DCP_IOMFB_METHODS_DEFAULT,
	DCP_IOMFB_METHODS_H17G,
	DCP_IOMFB_METHODS_H17P_EXTERNAL,
	DCP_IOMFB_METHODS_J613_EXT26,
};

struct dcp_expected_reg {
	const char *name;
	u64 start;
	u64 size;
};

struct apple_dcp_hw_data {
	u8 firmware_dma_bits;
	u32 num_dptx_ports;
	enum dcp_iomfb_method_profile iomfb_method_profile;
	/*
	 * The bootloader leaves the coprocessor running.  Attach to it with a
	 * standard RTKit wake instead of starting or restarting the ASC.
	 */
	bool adopt_live_session;
	/* Bootloader property marking this DCP as running under iBoot. */
	const char *iboot_handoff;
	enum dcp_firmware_version firmware_compat;
	/*
	 * How this processor generation numbers its firmware 27 methods. A
	 * processor with a variant other than the common one runs firmware 27
	 * (with that variant's table) when the loader reports a 27 or later
	 * build, ahead of its @firmware_compat pin; a build with no table for
	 * the variant is not started (dcp_check_firmware_version()).
	 */
	enum dcp_v27_variant v27_variant;
	/* Firmware-visible clock aperture, independent of the AP PMGR window. */
	const struct resource *firmware_clock;
	u32 firmware_display_windows;
	u32 firmware_scratch;
	u32 firmware_request;
	/* M2 Pro/Max laptop T6020 Thunderbolt flow, from the match data */
	bool t6020_tunnel_flow;
	/* Dual-stream routes stay with this processor on either DP IN. */
	bool pinned_dual_stream;
	/*
	 * A processor Linux starts itself on 14.7 firmware through the IOMFB
	 * template whose AFK, DPTX and DPAV endpoints speak the 14.7 protocol
	 * (the T8122 dcpext), see dcp_fw_is_14_7().
	 */
	bool fw_14_7_endpoints;
	/*
	 * An external processor with no DCPAV service to read the EDID
	 * through, whose sinks' EDID is built from their firmware metadata
	 * (desktop 26.x), see dcp_sink_metadata().
	 */
	bool sink_metadata_edid;
	/*
	 * One info line per connection of an external display with its link, sink and mode,
	 * see dcp_link_report(). With it come a search of every firmware log line and the
	 * EDID's CRC at get_modes; without it none of the three is done.
	 */
	bool link_report;
	/*
	 * The endpoint the DPTX port services are announced on, where it is not
	 * the firmware's default (DPTX_ENDPOINT_V2 on firmware 27): the T8142
	 * dcpext announces them on DPTX_ENDPOINT. 0: the default, or on a
	 * firmware-27 dcpext or DCP with Type-C routes what its firmware
	 * advertises (dcp_v27_dptx_layout()).
	 */
	u8 dptx_endpoint;
	/*
	 * The endpoint the sink's DCPAV service (dcpav-service-epic) is
	 * announced on, where it is not the default: DPAVSERV_ENDPOINT_V2 on
	 * H17P external processors, otherwise DPAVSERV_ENDPOINT.
	 */
	u8 dpavserv_endpoint;
	/*
	 * Open the DPTX controller endpoint before the ports, as for H17P
	 * externals: the T8142 dcpext announces AppleDCPDPTXController there.
	 * Also set by dcp_v27_dptx_layout().
	 */
	bool dptx_controller;
	/*
	 * With H17P firmware: a firmware-driven system sleep stops the internal processor's
	 * firmware and powers it down, as DPMS off does, then restarts it warm, see
	 * dcp_s2r_suspend(). @s2r_ext: the same for an external one, see dcp_s2r_ext_suspend().
	 */
	bool s2r;
	bool s2r_ext;
	/*
	 * Firmware 13.5: a firmware-driven sleep takes the processor's power (on T6000 the
	 * external ones' too). It is stopped before the sleep and booted from scratch after
	 * it, see dcp_sleep_13_5_stop().
	 */
	bool sleep_13_5;
	/* The DP-to-HDMI converter of this output is powered down for a firmware-driven sleep. */
	bool sleep_dp2hdmi_off;
	/* An external display processor (a dcpext block), not the internal display's */
	bool external_processor;
	/* The firmware crashes on any mode but the 120 Hz boot timing, see dcp_mode_settable(). */
	bool only_120hz_modes;
	/*
	 * Firmware 27 blends the X byte of an XRGB primary as alpha
	 * (linux#4453). fw27_xrgb_alpha_only: the primary offers alpha
	 * formats only; fw27_xrgb_x_alpha: it offers XRGB all the same. Either
	 * sends the opaque-X property (iomfb_v27_opaque_x_id()).
	 */
	bool fw27_xrgb_alpha_only;
	bool fw27_xrgb_x_alpha;
	/*
	 * Firmware 27 sleep with the DCP stopped at its own suspend (T6030), see
	 * dcp_v27_early_suspend(). Needs @s2r_layout.
	 */
	bool v27_early_stop;
	/*
	 * 13.5 firmware S2R stop/restart retains RTKit context and saves/restores
	 * T8020 DART state across DISP_CPU power-off (dcp_s2r_13_5_t8103_*).
	 */
	bool s2r_13_5_retaining_context;
	/*
	 * 13.5 firmware supports cold hibernation restart: reuses IOMFB shmem,
	 * re-enables mailbox RX before RTKit wake, and recommits display/backlight.
	 */
	bool hib_restart_13_5;
	/* Required with @s2r */
	const struct dcp_s2r_layout *s2r_layout;
	/* Internal @s2r stop requires firmware 27.0. */
	bool s2r_v27_only;
	/*
	 * If set, firmware 27 may use the static layout for @s2r or @s2r_ext only if
	 * an available sleep-controller node matching this compatible carries
	 * apple,sleep-tested (matching sleep.c's per-board gate for .untested SoCs).
	 */
	const char *s2r_sleep_tested_compat;
	/*
	 * @s2r without a secure mailbox: the SoC's ADT has no dcp-exclave-mailbox (T8142, on
	 * firmware 27.0 and 27.2.1), so there is no secure port to idle before the IOP.
	 */
	bool s2r_no_secure_port;
	/*
	 * Every AFK endpoint speaks AFKv2 (see afk_init()), whatever the
	 * firmware interface: for a firmware that does so on all of them
	 * without an IOMFB interface version that implies it.
	 */
	bool afk_v2;
	/*
	 * The RTKit session is taken over without its endpoint map (see
	 * apple_rtkit_init_adopted()): afk_start() registers each endpoint
	 * with RTKit before starting it.
	 */
	bool afk_adopt_endpoints;
	/*
	 * AFK services are matched by the name in their announcement; the
	 * properties after it are not parsed (afk_recv_handle_init()).
	 */
	bool afk_announced_names;
	/* Match firmware-27 AFK services by announced name if identity is missing. */
	bool afk_name_fallback;
	/*
	 * How long AFK waits for the firmware to start or stop an endpoint
	 * and to answer a command or service call (afk_timeout_ms()); zero
	 * for one second.
	 */
	unsigned int afk_timeout_ms;
	/*
	 * Firmware 27 reaches its register windows through its DART here, so map_reg maps
	 * them there (T8103: its power-down faults on an unmapped window otherwise).
	 */
	bool map_reg_dart;
	/*
	 * The display DART goes off and on with the coprocessor's own stop and start: no
	 * D572 turns it off first, and the stop's power-down resets it (T8103).
	 */
	bool s2r_disp_dart_with_dcp;
	/*
	 * How long apple_drm_start waits for this processor to become ready after
	 * start (0: 3 s). The T6041 panel runs its client-open, main-display and
	 * power chain inside the start, so its wait has to cover that.
	 */
	unsigned int ready_timeout_ms;
	/*
	 * Keep the external processor out of runtime idle power-off
	 * (dcp_ext_idle_capable()) while hot-plug wake from idle-off is
	 * untested; system-sleep s2r_ext stop and wake still run.
	 */
	bool no_ext_idle;
	/*
	 * Save and restore display/DCP DART TTBR/TCR across this DCP's
	 * stop/wake (apple_dart_display_streams_saved()), gated in the
	 * caller so other firmware paths sharing the DART compatible stay
	 * untouched.
	 */
	bool s2r_dart_save_restore;
	/*
	 * Firmware 27 static-frame idle caching ("replay"): enabled only on
	 * shared hardware profiles where active replay (state 4) has been
	 * verified. Firmware on other platforms (such as T6050) can accept
	 * applyProperty(138, 2) and swap_intent = 8 into setup state 2 with
	 * periodic refreshes and zero transitions to active replay state 4,
	 * allocating a cache surface and retaining a live session without
	 * obtaining replay.
	 */
	bool v27_idle_cache;
	/*
	 * Qualified for single-surface DRM_FORMAT_MOD_APPLE_INTERCHANGE
	 * scanout on DCP_FIRMWARE_H17P profiles; see
	 * dcp_supports_interchange(). Other H17P targets stay linear-only
	 * until qualified on hardware.
	 */
	bool supports_interchange;
	/*
	 * Firmware reads per-element surface geometry (pix_size, pel_w, pel_h)
	 * and compressed-only has_compr_info, as on firmware 27. Qualified on
	 * internal T8140 H17P; see dcp_surface_element_geometry().
	 */
	bool surface_element_geometry;
	/* Failure to probe or bind leaves an unusable pipe instead of failing DRM bind. */
	bool ext_failsafe;
	/* Desktop external processor: route powers fixed PHY and settles converter rails. */
	bool desktop_external;
	/* Non-native 14.7 / idle-only external session policy (T6030 dcpext). */
	bool ext_session_14_7;
	/* Register windows that firmware maps by index; validated against DT at probe. */
	const struct dcp_expected_reg *expected_regs;
	size_t num_expected_regs;
	/* Firmware-27 sleep transport admitted when the method table is complete. */
	bool v27_sleep_transport;
	/* Firmware-27 dual-pipe logical peer reservation on external processors. */
	bool v27_dual_pipe_peer;
	/* External processor holds the internal DCP's pipe/power while active. */
	bool ext_holds_int_pipe;
	/* Apply firmware-27 Type-C route only after the PHY finishes its mode change. */
	bool typec_route_after_phy;
	/* Firmware-27 external processor without an apple,clock-ids provider table. */
	bool fw27_no_clock_ids;
	/* Allocate a RAM page for the PMGR bandwidth scratch window on 14.7. */
	bool bw_scratch_ram;
	/* Number of per-dcp-index entries in @s2r_layout (0 = single layout). */
	u8 s2r_indexed_layouts;
};

static inline bool dcp_hw_is_h17p_external(const struct apple_dcp_hw_data *hw)
{
	return hw->iomfb_method_profile == DCP_IOMFB_METHODS_H17P_EXTERNAL ||
	       (hw->external_processor && hw->v27_variant == DCP_V27_VARIANT_H17P);
}

enum dcp_test_point {
	DCP_TEST_ANNOUNCE_TIMER_DONE,		/* past hpd_mutex in the timeout work */
	DCP_TEST_UNBIND_ANNOUNCE_STOPPED,	/* unbind drained the timeout work */
	DCP_TEST_HOTPLUG_EVENT,			/* the hotplug worker sends its event */
};

/*
 * DCP_FIRMWARE_V_26_6_DESKTOP state, see iomfb_v26_6_desktop.c; allocated
 * for such a DCP only.
 */
struct dcp_desktop_state {
	/* Protected by backlight.lock, independent of framebuffer retirement. */
	struct dcp_backlight_swap backlight;
	bool inherited_brightness_valid;
	u32 inherited_brightness;

	/* Queued swap; too large for the shared swap union. */
	struct dcp_swap_submit_req_v26_6_desktop swap;
	/* Opaque client identity the firmware's IOMFB calls carry. */
	u64 client;
	/*
	 * A mode was set since the display last went away.  Until then the
	 * firmware's generic pipe is bootstrapped through a virtual color
	 * element before the real one is selected.
	 */
	bool mode_live;
	atomic_t identity_log_count[4];
	/* RX records an unsupported callback until the modeset RPC has drained. */
	bool modeset_active;
	bool modeset_callback_error;
	u32 present_id;
	bool present_pending;
	/*
	 * GAMMA_LUT: the firmware's own table, read before the first change;
	 * the table being sent; the LUT it is composed from, if any.
	 */
	struct iomfb_gamma_table_req *gamma_fw, *gamma_out;
	struct drm_color_lut gamma_lut[IOMFB_GAMMA_ENTRIES];
	bool gamma_fw_read, gamma_user, gamma_pending, gamma_unusable;
	/*
	 * Endpoints 0x20..0x3f this processor's start brought up beside the
	 * system endpoint (bit = endpoint - 0x20), and those it skipped.
	 */
	struct apple_dcp_afkep *graph[0x20];
	u32 graph_started, graph_skipped;
	/* DPAVCTRL (0x24): its two AV controllers and the deferred service. */
	struct apple_epic_service *dpavctrl_av_controller[2];
	struct apple_epic_service *dpavctrl_late_service;
	struct completion dpavctrl_ready;
	/*
	 * Takeover trial: power-on and a mode set ran before the boot
	 * framebuffer was evicted; the first atomic enable reuses them.
	 */
	bool trial_powered, trial_modeset_ok;
	/* The takeover kept the loader's mode without setting it. */
	bool takeover_adopted;
	u32 trial_timing_mode_id, trial_color_mode_id;
	/* Result of the last power-on: 0 ok, 1 timeout, 2 failed. */
	u8 poweron_result;
	/* The takeover was refused: leave the DCP alone until the reboot. */
	bool takeover_aborted;
	/*
	 * External processors: the firmware powered the pipe off with the
	 * display (unplug); the next swap needs a power-on and a mode set.
	 */
	bool ext_pipe_off;
};

/* TODO: move IOMFB members to its own struct */
struct t8152_display;
struct dcp_iboot;
struct dcp_hdmi;
struct dcp_cec;

bool dcp_desktop_present_complete(struct apple_dcp *dcp, u32 id);
void dcp_panel_metadata_replace(struct apple_dcp *dcp,
				const struct dcp_display_metadata *metadata);
const struct drm_edid *dcp_panel_edid_snapshot(struct apple_dcp *dcp,
					       const struct dcp_display_mode *modes,
					       unsigned int count, u64 *generation);
bool dcp_panel_metadata_current(struct apple_dcp *dcp, u64 generation);

void dcp_s2r_dart_power(struct apple_dcp *dcp, u32 on);

/*
 * One immutable indicator image, described for DCP once when it is drawn.
 * Swaps reference it while the firmware may scan it out.
 */
struct dcp_indicator_frame {
	/* drm_gem_fb_destroy() frees this allocation through fb. */
	struct drm_framebuffer fb;
	struct dcp_ind_presentation shown;
	struct dcp_ind_geometry geometry;
	struct dcp_surface surf;
	u64 iova;
	struct dcp_rect src;
	/* In native scanout coordinates; the swap adds the notch rows. */
	struct dcp_rect dst;
	/* Visible indicator bounds in native scanout coordinates (no min-surface pad). */
	struct dcp_rect vis;
	bool used_dot;
};

/* Kernel-owned capture indicator surface; see dcp-indicator.c. */
struct dcp_camera_indicator {
	/* Guards want, cur, pending, presented and visible; taken in swap paths. */
	spinlock_t lock;
	/* Serializes drawing a new image. */
	struct mutex build;
	/* Serializes sysfs/uevent notifications against connector unregister. */
	struct mutex notify_lock;
	/* A swap of the CRTC so that the panel shows what is wanted now. */
	struct work_struct kick;
	/* Notifies userspace when visible state, rect or style changes. */
	struct work_struct notify;
	/* Connector kdev while registered; NULL before late_register / after early_unregister. */
	struct device *kdev;
	/* What is currently presented on the panel for sysfs/uevent reporting. */
	struct dcp_ind_visible visible;
	/* What every swap must carry, as the capture privacy core asked. */
	struct dcp_ind_presentation want;
	unsigned int style;
	/* The image drawn for want and the current geometry; NULL: none yet. */
	struct dcp_indicator_frame *cur;
	/* Non-H17P swaps: the image of the swap in flight and the one on the panel. */
	struct dcp_indicator_frame *pending, *presented;
	/* The firmware's id for the swap carrying pending, once it started. */
	u32 pending_id;
	bool pending_armed;
	/* The CRTC is enabled; show() reports -ENODEV otherwise. */
	bool lit;
	/* Bound to a DRM device with a CRTC; cleared at unbind. */
	bool bound;
	u32 surf;
	bool has_surf;
	/* The DT wires capture devices to this display. */
	bool described;
	/* This display as a capture privacy provider; see dcp_indicator_bind(). */
	struct capture_privacy_provider cp;
	bool cp_registered;
};

struct dcp_s2r_test_ops;

/* How long HPD of a powered-off HDMI display may stay low before that is an unplug. */
#define DCP_HDMI_OFF_UNPLUG_MS	3000
/* After a failed HPD read in dcp_hdmi_off_unplug_work() */
#define DCP_HDMI_OFF_RETRY_MS	500

struct apple_dcp {
	struct dcp_camera_indicator camera_ind;
	/* Generation-specific wire/transaction state, sharing the common KMS owner. */
	struct iomfb_m4 *v26_6;
	/* An adopted session has no confirmed firmware DMA stop boundary. */
	bool retain_dma;
	/* RTKit session handed over running by a boot stage (apple,rtkit-handoff) */
	bool rtkit_adopted;
	/* Fixed-port adopted DPTX release deferred until IOMFB is active */
	bool adopted_dptx_release_pending;
	/*
	 * Allocates AFK rings where the DMA API cannot, on an adopted
	 * J713 external DCP whose DART only takes the retained allocator.
	 */
	void *(*afk_alloc)(struct apple_dcp *dcp, size_t size, dma_addr_t *dva);
	bool quiescing;
	bool drm_retained;
	/* vblank_wq and swap_watchdog_wq disabled by the last unbind */
	bool vblank_works_disabled;
	struct dcp_fabric_pipeline fabric;
	struct device *dev;
	/* Peer DCP for dual-pipe (desktop 26.6): the primary reserves an idle
	 * peer pipe; the peer records its owner.  Protected by dcp_peer_lock.
	 */
	struct apple_dcp *peer_reserved;
	struct apple_dcp *peer_owner;
	/*
	 * This pipeline's Type-C display is wider than one pipe and found no
	 * peer above it: it needs the hybrid, which was taken when it came.
	 */
	bool peer_starved;
	/*
	 * Desktop 26.x hybrid with apple,typec-hybrid-first: its HDMI display
	 * has given the pipeline to a Type-C display wider than one pipe and
	 * waits until that one fits one pipe again or leaves.
	 */
	bool hdmi_yielded;
	/* The display on this pipeline runs a mode within one pipe. */
	bool typec_narrow;
	struct delayed_work hybrid_wq;
	struct dcp_peer_tiling peer_tiling;
	bool peer_unbinding;
	/*
	 * T6050: the platform limit left this display no pair when last
	 * evaluated (dcp_peer_hints_v27(), dcp_peer_limit_update_v27()). Under
	 * dcp_peer_lock.
	 */
	bool peer_limited;
	/* Firmware-27 paired modeset/stop serialization; under dcp_peer_lock. */
	bool peer_transition_active;
	u32 peer_transition_seq;
	/* Firmware display endpoint (its Disp_Index), apple,dcp-endpoint;
	 * separate from index, which also selects the doorbell and PHY mode. */
	u32 peer_endpoint;
	/* Paired DRM scanout on the primary; under dcp_peer_lock. */
	bool peer_active, peer_failed;
	/* The DRM mode the pair was set to (timing, color mode IDs, minRR). */
	u32 peer_mode_timing, peer_mode_color, peer_min_vrr;
	/* On the peer: its first completion since the pair was set was logged. */
	bool peer_complete_logged;
	struct platform_device *piodma;
	bool piodma_created;
	struct iommu_domain *iommu_dom;
	/*
	 * J615 dcpext: a child device on the display DART stream the external
	 * pipe scans framebuffers through. Framebuffers are mirrored into its
	 * domain at the display subsystem's addresses. fb_mirrors holds the
	 * mapped length of every mirrored GEM object, indexed by the object's
	 * address, until the object is freed; fb_mirror_lock protects it and
	 * fb_dom.
	 */
	struct platform_device *fbdma;
	struct iommu_domain *fb_dom;
	struct xarray fb_mirrors;
	struct mutex fb_mirror_lock;
	/* which of the nine cumulative A031 notify-client states to send next */
	unsigned int a031_step;
	struct apple_rtkit *rtk;
	struct apple_crtc *crtc;
	struct apple_connector *connector;
	/* Protected by dcp_peer_lock; never take the physical route lock in
	 * an AFK callback (a route operation may be waiting for that reply).
	 */
	struct dcp_peer_frames_v27 peer_frames;

	struct apple_dcp_hw_data hw;
	bool external_prepared;
	/* Serializes external connection, power, and CRTC generation changes. */
	struct mutex external_lock;
	u64 external_generation;
	u64 external_crtc_generation;
	/* iomfb.lock: epoch used by receive-side deferred stop requests. */
	u64 external_rx_generation;
	u64 external_stop_generation;
	bool external_cable;
	/* RX tombstone: initially unknown; only physical OOB events change it. */
	bool external_physically_absent;
	bool external_running;
	bool external_power_attempted;
	/* iomfb.lock: replay the latest callback after activation succeeds. */
	bool external_hotplug_pending;
	bool external_hotplug_connected;
	bool external_stopped;
	/* The last stop sent nothing and stays owned; see external_stop_retry_wq. */
	bool external_stop_deferred;
	unsigned int external_stop_retries;
	int external_error;
	struct work_struct external_stop_work;
	struct delayed_work external_stop_retry_wq;


	/* firmware version and compatible firmware version */
	enum dcp_firmware_version fw_compat;
	/* T8152: the DisplayPort hardware behind the DPTX port (t8152_display.h) */
	struct t8152_display *t8152;
	/* DCP_FIRMWARE_IBOOT: the display driven through it (iomfb_iboot.h) */
	struct dcp_iboot *iboot;
	/* Bumped by every iomfb poweron; see afk_compact_slot(). */
	u32 afk_power_gen;
	/* Serializes session-wide AFK TX fence, early-RX overflow, and TX commit. */
	spinlock_t afk_tx_lock;
	bool afk_tx_closed;
	bool afk_rx_failed;
	/*
	 * AFK endpoints the bootloader left running, bit N for endpoint
	 * 0x20 + N, from its hand-off: afk_start() stops each before its
	 * INIT. Zero for a processor without such a hand-off.
	 */
	u32 afk_live_endpoints;
	/* Firmware 27.x: the method IDs of this build (iomfb_v27_methods()). */
	const struct dcp_method_entry *v27_methods;
	/*
	 * The primary plane offers only formats with alpha: the firmware blends
	 * XRGB's X byte as alpha (H17G, and T8142/T6041 on firmware 27), unless
	 * the opaque-X property is sent (iomfb_v27_opaque_x_id()).
	 */
	bool xrgb_alpha_only;
	/*
	 * This panel's firmware is known to blend XRGB's X byte as alpha: the
	 * alpha-only primaries above, and the T6050 panel on firmware 27
	 * (linux#4453). Where the opaque-X property is sent on firmware 27.
	 */
	bool xrgb_x_alpha;
	bool external;
	/*
	 * Any external processor, whatever its SoC; set at probe: apple,dcpext,
	 * or an apple,t8132-dcpext running firmware 27 (no apple,dcpext fallback).
	 */
	bool dcpext;
	/*
	 * A desktop external processor: apple,t6041-dcpext (26.x or 27.2), or
	 * the J773g's apple,t8132-dcpext on 27.2 (apple_t8132_dcpext_v27_2()),
	 * which drives the HDMI port the same way.
	 */
	bool desktop_external;
	/*
	 * A failsafe dcpext (dcp_ext_is_failsafe(): T8122's, T6041's, T6050's):
	 * the DRM device of the other displays never waits on this processor.
	 * A probe or bind failure leaves it in the device as an unusable pipe
	 * (ext_dead): no CRTC, Type-C routes disabled or ignored, RTKit
	 * messages dropped. See dcp_platform_probe().
	 */
	bool ext_failsafe;
	bool ext_dead;
	/* T6041 S2R: this external DCP's firmware stop ran in a sleep of this boot */
	bool t6041_ext_seen;
	/* T6040 S2R: this external DCP's link set up again once its firmware is back */
	struct work_struct ext_link_work;
	/*
	 * T6040 S2R: an external display's link work is through once the firmware reports the
	 * display plugged again; this bounds the wait for that.
	 */
	struct delayed_work ext_plug_wq;
	/* T6040 S2R: the link work waits for the firmware's plug of the display. */
	bool ext_plug_wait;
	/*
	 * T6040 S2R: from this external DCP's stop until its link work is through, the DRM
	 * entry points leave its firmware alone (see dcp_ext_link_down()).
	 */
	bool ext_relinking;
	/* T6040 S2R: the fixed HDMI output's DP PHY was given back for the sleep. */
	bool fixed_phy_off;
	/*
	 * A T6030 external processor in the main DRM device: the kernel starts
	 * its firmware on first use, its modes come from the attached display.
	 * Clear for the manual diagnostic path (explicit start).
	 */
	bool external_native;
	bool external_link_ready; /* Full connect/HPD handshake completed. */
	bool external_suspended; /* hpd_mutex serializes PM against explicit start */
	struct work_struct external_work;
	/* Native: retries pending connects once DPTX ports are announced. */
	struct work_struct external_ready_work;
	/* Native: the firmware's start state, see iomfb_v14_7.c. */
	unsigned int external_phase;
	/* Native: bounded recovery of a display link or mode, see dcp.c. */
	struct delayed_work external_retry_wq;
	atomic_t external_retries;
	/* typec_generation when the pending retry was queued */
	u64 external_retry_generation;
	/*
	 * Native: the connector is kept connected while the display is
	 * described again, until the pending retry, once per connection
	 * (typec_generation + 1 of the last hold); see iomfb_v14_7.c.
	 */
	atomic_t external_held;
	u64 external_held_connection;
	/*
	 * Native: DRM unbound this pipe; firmware callbacks leave its
	 * connector and CRTC alone. Set under the session lock.
	 */
	bool external_detached;
	atomic_t external_requested;
	/*
	 * Native: the DP/HDMI audio endpoint (EP 0x29) starts once per
	 * session, after the first display's EDID; see dcp_external_audio_start().
	 */
	struct work_struct external_audio_work;
	bool external_audio_started;

	/* DCP_FIRMWARE_V_14_7 state; outlives this device once RTKit runs. */
	struct apple_dcp_v14 *v14;
	/*
	 * The internal panel's pipe also has a Type-C route (J613). The driver
	 * tells its firmware the lid state, and powers the panel off with its
	 * CRTC while the lid is closed (see dcp_lid_*()).
	 */
	bool clamshell;
	struct work_struct clamshell_start_work;
	/*
	 * The lid is closed and the panel and its CRTC off: the route may
	 * drive a Type-C display (see dcp_typec_pipeline_changed()). While the
	 * lid is closed, and until a display that had the pipe let go of it,
	 * the panel's connector is reported disconnected (clamshell_panel_away;
	 * clamshell_panel_work).
	 */
	bool clamshell_free;
	bool clamshell_panel_away;
	/* The pipe's one CRTC is on (dcp_poweron() to dcp_poweroff()). */
	bool clamshell_crtc_on;
	struct work_struct clamshell_panel_work;
	/*
	 * The pipe goes back to its panel (DCP_HANDBACK_*): the connector of
	 * the display that let go, until a probe reported it disconnected,
	 * and the work that ends the hand-back.
	 */
	atomic_t clamshell_handback;
	struct apple_connector *clamshell_leaving;
	struct work_struct clamshell_handback_work;
	struct apple_dcp_v26 *v26;

	/* Coprocessor control register */
	void __iomem *coproc_reg;

	/* DCP has crashed */
	bool crashed;
	/* Native26 control/property epochs, serialized by the IOMFB owner. */
	struct completion ext26_link_ready;
	bool ext26_services_open;
	bool ext26_client_open;
	struct apple_dcp_afkep *ext26_aux[3];
	u32 ext26_stride;
	u64 ext26_edid_generation;
	bool ext26_edid_tried;
	u64 ext26_rx_ns;
	u64 ext26_power_ns;
	u64 ext26_generation;
	u64 ext26_buffer_bytes;
	bool ext26_blocked;
	bool ext26_pm_work_off;
	bool ext26_stopping;
	bool ext26_blanked;
	bool ext26_pm_preparing;
	bool ext26_control_pending;
	bool ext26_early_complete;
	u32 ext26_early_id;
	u64 ext26_early_ns;
	u32 ext26_control_id;
	struct ext26_control *ext26_control;
	struct work_struct ext26_blank_work;
	struct list_head ext26_retained;
	u64 ext26_retained_bytes;
	unsigned int ext26_epochs;
	struct drm_display_mode ext26_mode;
	DECLARE_BITMAP(ext26_released, DCP_MAX_MAPPINGS);
	bool ext26_power_sent;
	bool ext26_normal;
	struct completion ext26_ready;
	iomfb_cb_handler *ext26_handlers;
	u8 ext26_present[0x1bd8];

	/* CoreAnalytics events dumped in full (dcpep_cb_core_analytics_v27). */
	u32 analytics_dumps;

	DECLARE_BITMAP(iomfb_surfaces, DCP_MAX_PLANES);

	/************* IOMFB **************************************************
	 * everything below is mostly used inside IOMFB but it could make     *
	 * sense to keep some of the members in apple_dcp.                    *
	 **********************************************************************/

	/* clock rate request by dcp in */
	struct clk *clk;
	struct clk *clk_194;
	struct clk_bulk_data *firmware_clocks;
	unsigned int num_firmware_clocks;
	u64 disp_firmware_base[MAX_DISP_REGISTERS];
	u32 dfb_format, dfb_compression;
	u64 dfb_region_size;
	bool dfb_format_valid, dfb_compression_valid;
	struct list_head iomfb_boolean_properties;
	u32 iomfb_boolean_property_count;
	u32 external_pipes_v27, external_displays_v27, external_suppression_v27;
	struct dcp_swap_submit_req_v27 present_v27;
	/* Both paired wire records belong to the primary endpoint lock. */
	struct dcp_swap_submit_req_v27 peer_present_v27;
	/*
	 * Swaps go out as A407 with its longer request, from these records: on the J714s with
	 * the 27.0 method table, where A407 has run (v27_methods is then the J714s's copy of
	 * that table). Everywhere else A408 and the records above, as before.
	 */
	bool v27_a407;
	struct dcp_swap_submit_req_v27_a407 present_v27_a407;
	struct dcp_swap_submit_req_v27_a407 peer_present_v27_a407;

	/* DCP shared memory */
	void *shmem;

	/* Display registers mappable to the DCP */
	struct resource *disp_registers[MAX_DISP_REGISTERS];
	/* Their DART mappings with hw.map_reg_dart, made at the firmware's first map_reg */
	dma_addr_t map_reg_dva[MAX_DISP_REGISTERS];
	unsigned int nr_disp_registers;

	struct resource disp_bw_scratch_res;
	struct resource disp_bw_doorbell_res;
	u32 disp_bw_scratch_index;
	u32 disp_bw_scratch_offset;
	u32 disp_bw_doorbell_index;
	u32 disp_bw_doorbell_offset;

	u32 index;

	/* Bitmap of memory descriptors used for mappings made by the DCP */
	DECLARE_BITMAP(memdesc_map, DCP_MAX_MAPPINGS);

	/* Indexed table of memory descriptors */
	struct dcp_mem_descriptor memdesc[DCP_MAX_MAPPINGS];

	struct dcp_channel ch_cmd, ch_oobcmd;
	struct dcp_channel ch_cb, ch_oobcb, ch_async, ch_oobasync;
	/* In-flight dcp_ack() mailbox sends not yet queued to RTKit. */
	atomic_t pending_acks;
	/* Count of failed dcp_send_message() mailbox sends. */
	atomic_t tx_errors;

	/* iomfb EP callback handlers */
	const iomfb_cb_handler *cb_handlers;

	/* Active chunked transfer. There can only be one at a time. */
	struct dcp_chunks chunks;
	struct dcp_180hz_proof rate_proof;
	struct delayed_work rate_retry_wq;
	bool rate_retry_initialized;
	struct {
		/* Protects connection tickets and cached metadata snapshots. */
		spinlock_t lock;
		struct dcp_metadata_epoch epoch;
		struct dcp_display_metadata attributes;
		struct drm_display_mode preferred;
		struct dcp_metadata_ticket attributes_ticket, timing_ticket;
		/* The connection whose TimingElements filled the mode catalogue. */
		struct dcp_metadata_ticket catalog_ticket;
		u64 catalog_connection_sequence;
		bool attributes_valid, timing_valid, hpd_seen;
	} metadata;

	/* Queued swap. Owned by the DCP to avoid per-swap memory allocation */
	union {
		struct dcp_swap_submit_req_v12_3 v12_3;
		struct dcp_swap_submit_req_v13_3 v13_3;
		struct dcp_swap_submit_req_v14_7_0 v14_7_0;
		struct dcp_swap_submit_req_h17p h17p;
	} swap;

	/* swap id of the last completed swap */
	u32 last_swap_id;
	/* last_swap_id is only meaningful after the first swap completes */
	bool have_swap_complete;
	/* swap id of the last started swap */
	u32 started_swap_id;
	/*
	 * A started swap whose flip a commit gave up on
	 * (dcp_drm_crtc_flip_lost()); event_lock. Firmware that does not track
	 * its presents ignores its completion, see dcp_swap_lost().
	 */
	u32 lost_swap_id;
	bool swap_lost;
	ktime_t swap_start;
	u64 swap_submit_timestamp;

	/* Current display mode */
	struct dcp_mode_state mode_state;
	/* Active DRM_MODE_SCALE_* mode, published on commit (WRITE_ONCE/READ_ONCE). */
	u8 scaling_mode;
	/* hotplug worker: power cycles since the mode was last valid */
	unsigned int tunnel_power_cycles;
	/* One HPD pulse after a placeholder EDID, per Type-C connection. */
	bool placeholder_retried;
	u64 typec_generation;	/* hpd_mutex: identifies the current connection */
	/* hpd_mutex: Type-C display sessions released; see dcp_poweroff() */
	u64 typec_unplugs;
	/* typec_unplugs when the CRTC last claimed its display session */
	u64 crtc_unplugs;
	/*
	 * The firmware's own reports of the Type-C display, written by its
	 * receive path only (dcp_typec_fw_hotplug()), in one word so that it
	 * is read whole: the unplugs it reported, and whether its last report
	 * had a display (DCP_TYPEC_FW_CONNECTED).
	 */
	u32 typec_fw_state;
	wait_queue_head_t typec_fw_wq;
	/* The unplugs in typec_fw_state at the CRTC's claim (dcp_typec_claim()) */
	u32 crtc_fw_unplugs;
	/*
	 * The unplugs in typec_fw_state when the present in flight was begun,
	 * on the same receive path as the reports: a present begun before the
	 * last unplug report belongs to a display that went.
	 */
	u32 present_fw_unplugs;
	u64 placeholder_generation;
	struct delayed_work placeholder_edid_wq;
	/* replugs replayed for a Type-C sink that lost its link */
	spinlock_t relink_lock;
	struct dcp_relink_state relink;
	struct delayed_work typec_relink_wq;
	struct delayed_work typec_dropped_wq;
	/* The driver holds the sink HPD low itself; hpd_mutex. */
	bool typec_hpd_held;
	bool use_timestamps;
	bool vrr_enabled;
	/*
	 * The adaptive sync minimum of a VRR timing on a panel that takes
	 * VRR_ENABLED live (dcp_vrr_live()), see dcp_vrr_update().
	 */
	struct dcp_vrr_floor vrr_floor;
	/* A swap timeout or panel refusal keeps fixed refresh until reboot. */
	bool vrr_failed;
	/* DT apple,fw27-vrr-live: panel qualified for firmware 27 adaptive sync. */
	bool fw27_vrr_live;
	/* The frame's colour matrix, sent after an adaptive sync update. */
	struct iomfb_set_matrix_req vrr_matrix;
	struct {
		/* Pins the AV service and tracks HDR10 metadata for its link. */
		spinlock_t lock;
		struct apple_epic_service *service;
		u64 generation;
		u8 sent[24];
		bool sent_valid;
		bool infoframe;
	} hdr;
	/* The selected IOMFB backend programs catalogue colour IDs and PQ surfaces. */
	bool iomfb_template_pq;
	/*
	 * The mode set asks for a PQ signal; output_pq: the one set carries it;
	 * output_hdr: any non-SDR EOTF (PQ/HLG/HDR-gamma); output_edr: a panel
	 * shows the PQ content as EDR, edr_sent: swaps still carry EDR state
	 * the firmware must be told to drop.
	 */
	struct dcp_color_request color_req;
	struct dcp_color_mode active_color;
	bool pq_requested;
	/*
	 * The HDMI link runs a mode this driver set, and was not set up again
	 * since (DCP power-off, converter HPD low): see dcp_hdmi_pq_from_sdr().
	 */
	bool hdmi_link_settled;
	/* Fixed HDMI HPD fell (>2 ms) while dptxport[0] stayed connected. */
	bool hdmi_hpd_dropped;
	/* Power-cycle the CRTC in dcp_hotplug() to force a fixed HDMI retrain. */
	bool hdmi_hpd_retrain;
	bool output_pq;
	bool output_hdr;
	bool output_edr;
	bool edr_sent;
	struct dcp_v13_color *v13_color;
	atomic_t v13_color_epoch;
	atomic_t v13_color_reset_gen;
	atomic_t v13_color_retry_gen;
	/*
	 * Firmware 27.2 acked colour manager mode 0 after this PQ mode set on
	 * an unpaired external display (dcp_v27_set_cm_mode()); every mode
	 * set, power off and sleep clears it.
	 */
	bool pq_cm_mode0;
	/*
	 * The panel's layer 0 was checked for an inherited colour curve this
	 * firmware session (dcp_panel_clear_layer0_curve()); firmware start,
	 * power off and sleep clear it.
	 */
	bool panel_curve_checked;
	/*
	 * EDR headroom the panel was last given, x1000 (0: not in use), the
	 * SDR white in nits it was given for, and a power off since, after
	 * which the ramp starts again from 1.0 (see dcp_edr_prepare()), once
	 * the firmware reports the backlight on again (edr_bl_off cleared).
	 */
	u32 edr_hm;
	u32 edr_sdr;
	bool edr_restart;
	bool edr_bl_off;
	/* Firmware 27: when the headroom last moved, and short of its target. */
	ktime_t edr_step;
	bool edr_ramping;
	/* Firmware 27: wind EDR down to 1.0 at SDR white on the next swap. */
	bool edr_wind_down;
	/* SDR white in nits of the present being built (H17P backlight) */
	u32 edr_present_sdr;
	struct dcp_set_digital_out_mode_req mode;

	/* completion for active turning true */
	struct completion start_done;
	/* IOMFB has published fresh modes and acknowledged a Type-C display. */
	struct completion typec_display_ready;

	/* Is the DCP booted? */
	bool active;
	/* A successful initial enable keeps the H17P pipe running across DPMS. */
	bool pipe_enabled_h17p;
	/* External DCP runtime idle power-gating (when no display/cable attached) */
	struct mutex ext_idle_lock;
	struct delayed_work ext_idle_wq;
	enum {
		DCP_EXT_IDLE_ON,
		DCP_EXT_IDLE_STOPPING,
		DCP_EXT_IDLE_OFF,
		DCP_EXT_IDLE_FAILED,
		DCP_EXT_IDLE_CLOSED,
	} ext_idle_state;
	enum {
		DCP_EXT_POWER_ON,
		DCP_EXT_POWER_OFF,
		DCP_EXT_POWER_UNCERTAIN,
	} ext_idle_power;
	int ext_idle_err;
	unsigned int ext_idle_audio_users;
	bool ext_idle_armed;
	bool ext_idle_paused;
	bool ext_idle_domains_off;
	bool ext_idle_v27;
	bool ext_idle_disp_saved;
	bool ext_idle_unsupported;
	bool ext_idle_initialized;
	bool t6041_ext_idle; /* Runtime idle uses the host display power chain. */
	unsigned int peer_waking;
	unsigned int peer_idle_users;

	/*
	 * Idle PMP power-request withdrawal for display processors whose sole
	 * power domain is an acknowledged PMP report entry.
	 * Lock order: dcp_typec_fabric_lock -> hpd_mutex -> pmp_req_lock.
	 */
	struct device_node *pmp_req_entry;
	struct delayed_work pmp_req_wq;
	struct mutex pmp_req_lock;	/* guards pmp_req_* state */
	unsigned long pmp_req_asserted;
	u8 pmp_req_state;
	bool pmp_req_internal;
	bool pmp_req_crtc_on;

	/* Firmware 27 internal-panel static-frame idle cache ("replay") */
	spinlock_t v27_idle_lock;
	struct delayed_work v27_idle_cache_work;
	struct drm_gem_dma_object *v27_idle_obj;
	size_t v27_idle_obj_size;
	struct dcp_surface v27_idle_pending_surf;
	struct dcp_rect v27_idle_pending_src;
	struct dcp_rect v27_idle_pending_dst;
	bool v27_idle_pending_valid;
	struct dcp_surface v27_idle_template_surf;
	struct dcp_rect v27_idle_src_rect;
	struct dcp_rect v27_idle_dst_rect;
	bool v27_idle_template_valid;
	bool v27_idle_closed;
	unsigned long v27_idle_deadline;
	u64 v27_idle_gen;
	u32 v27_idle_state;
	u32 v27_idle_mem_total;
	u32 v27_idle_swap_id;
	u8 v27_idle_uses_host;
	unsigned int v27_idle_fences;
	bool v27_idle_method_set;
	bool v27_idle_registered;
	bool v27_idle_submitting;
	bool v27_idle_dma_pinned;
	bool v27_idle_swap_pending;
	u64 v27_idle_release_seq;
	bool v27_idle_unavailable;
	bool v27_idle_in_flight;
	u64 v27_idle_entries;
	u64 v27_idle_replays;

	/* Firmware 27 mini-LED BLM/PCC2D standing-frame settle before idle cache */
	struct drm_framebuffer *v27_blm_pending_fb;
	struct drm_framebuffer *v27_blm_fb;
	struct drm_framebuffer *v27_blm_inflight_fb;
	struct dcp_surface v27_blm_pending_surf;
	struct dcp_rect v27_blm_pending_src;
	struct dcp_rect v27_blm_pending_dst;
	dma_addr_t v27_blm_pending_iova;
	u32 v27_blm_pending_hz;
	bool v27_blm_pending_valid;
	struct dcp_surface v27_blm_surf;
	struct dcp_rect v27_blm_src_rect;
	struct dcp_rect v27_blm_dst_rect;
	dma_addr_t v27_blm_iova;
	u32 v27_blm_hz;
	bool v27_blm_valid;
	bool v27_blm_swap_pending;
	unsigned int v27_blm_rem;
	unsigned long v27_blm_next;
	/*
	 * The standing frame was shown with EDR: dcp_edr_prepare_v27() has put
	 * EDR state in a swap since the last frame presented with EDR off. A
	 * settle of such a frame leaves the mini-LED backlight above the level
	 * the panel shows (iomfb_v27_blm_on_displayed()).
	 */
	bool v27_blm_edr;
	u64 v27_blm_swaps;
	/* Messages from the coprocessor are held in the mailbox for sleep. */
	bool rx_held;

	/* A firmware-driven suspend stops the firmware, see dcp_s2r_suspend(). */
	struct apple_dcp_afkep *sleep_v27_ep[0x20];
	/* T6030 internal DCP: the service endpoints macOS runs (dcp_v27_early_services_start()) */
	struct apple_dcp_afkep *v27_early_svc_ep[0x20];
	/* The J714s normal method table, panel services and swap profile. */
	bool v27_j714s;
	/* Sleep endpoint inventory and control replies; not a normal RPC profile. */
	bool v27_sleep_transport;
	struct dcp_v27_sleep *sleep_v27;
	/* Stopped at its own suspend for a firmware 27 sleep, see dcp_v27_early_suspend(). */
	struct dcp_v27_early *v27_early;
	/* TEST: a T6030 dcpext on the 27.2 image, idle-only (dcp-t6030-ext272.inc) */
	struct dcp_ext272 *ext272;
	bool ext272_pipe_off;
	enum {
		DCP_V27_TX_LIVE,
		DCP_V27_TX_REPLIES,
		DCP_V27_TX_PANEL_OPEN,
	} sleep_v27_closed;
	/*
	 * Its display on a USB-C port was released for a firmware sleep and the DRM device
	 * has not resumed since: the CRTC's saved mode is not restored (it resumes disabled,
	 * and the display's return has user space set a mode again).
	 */
	bool sleep_v27_torn;
	/*
	 * Its display on the fixed HDMI output was released for a firmware sleep, as one on a
	 * USB-C port is (dcp_fabric_hdmi_sleep_release()): the sleep's end connects it again.
	 */
	bool sleep_v27_hdmi;
	/* V27 sleep: the wait for an HPD low's answer while a display that never returned is let go */
	unsigned int v27_hpd_low_ms;
	/* Unhandled application traffic permanently invalidates the sleep's inventory. */
	bool sleep_v27_unhandled;
	bool s2r_active;
	bool s2r_stopped;
	bool s2r_hdmi_irq_disabled;
	/* DPMS off stopped the firmware and lowered the domains; DPMS on brings them back. */
	bool dpms_powered_off;
	/* Firmware-27 internal panel soft-powered off on DPMS off via plain A484(0). */
	bool v27_dpms_soft_off;
	/* Firmware-27 DPMS off timed out: firmware state uncertain until A484(1) recovers it. */
	bool v27_dpms_uncertain;
	/* System PM transition in flight (prepare..complete): skip runtime DPMS soft-off. */
	bool v27_dpms_pm_suspend;
	/* Panel was soft-powered off before PM prepare; return to soft-off on complete. */
	bool v27_dpms_was_soft_off;
	/*
	 * The firmware confirmed the scanout stop of a set_power_state(0) and no power-on has
	 * started since: its D572(0) has come and gone, and a second set_power_state(0) gets none.
	 */
	bool pipe_off;
	/* The firmware took the pipe down at start (no display) and nothing has powered it on. */
	bool pipe_off_since_start;
	/* Refused its idle with the display off: the firmware still runs, the display is dark. */
	bool s2r_refused_off;
	/* The firmware's secure mailbox, where it has one. */
	struct apple_rtkit *secure_rtk;
	bool secure_answered;
	bool secure_polling;
	/* Polled every jiffy until then, see dcp_secure_poll(). */
	unsigned long secure_fast_until;
	int secure_map_ret;
	s64 secure_map_us;
	struct delayed_work secure_poll_wq;
	/* Stopped and not restarted, which outlives a suspend that gets refused. */
	bool s2r_fw_down;
	/* Stopped cold for firmware-driven sleep, with no restart until reboot. */
	bool sleep_cold_stopped;
	/* The internal 13.5 firmware idled and stopped for a deep sleep: warm-restarted at resume. */
	bool s2r_13_5_stopped;
	/* hw.sleep_13_5 on an external processor: its link was released and its route parked. */
	bool sleep_13_5_ext_released;
	/* The 13.5 link sleep's answer; outlives a timed-out wait (a late ACK). */
	struct completion s2r_13_5_a500_done;
	/* The sleep engine stops it after its last refusal, see dcp_commit_stop_arm(). */
	bool commit_stop_armed;
	/*
	 * Its last system suspend left the firmware running and its domains on
	 * (wakeup path), see dcp_sleep_keeps_firmware(). Cleared by the next
	 * suspend and resume.
	 */
	bool sleep_fw_runs;
	/* DCPEXT kept down through a dark wake, see dcp_s2r_dark_finish(). */
	bool s2r_dark_held;
	bool s2r_pm_nb_registered;
	struct notifier_block s2r_pm_nb;
	/* This driver raised the display domains, and nothing has lowered them since. */
	bool s2r_domains_up;
	/* This driver confirmed the pipe's PMC interface enables off in dcp_s2r_domains_off(). */
	bool s2r_pmc_off;
	/*
	 * A PMC interface off or partial failure left consumer state needing
	 * dcp_s2r_pmc_on() before raising DISP_FE or DISP_CPU.
	 */
	bool s2r_pmc_restore;
	/* A failed start left domains up undrained: no restart until the driver binds again. */
	bool s2r_start_stuck;
#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
	const struct dcp_s2r_test_ops *s2r_test_ops;
#endif
	/* Firmware started by the resume, panel still dark: DPMS on lights it. */
	bool s2r_prewarmed;
	struct work_struct s2r_prewarm_work;
	struct delayed_work s2r_prewarm_off_wq;
	/* DPMS off kept this DCP's firmware running for a held dcpext; dpms_ext_wq stops it. */
	bool dpms_ext_deferred;
	struct delayed_work dpms_ext_wq;
	/* A dcpext: it holds the internal DCP's display pipe on. dcp_ext_hold_lock. */
	bool ext_hold;
	/* Orders the start from the resume and its timeout against DPMS on and off. */
	struct mutex s2r_prewarm_lock;
	/* This wake lights the panel from the resume too: full wake, lid read open. */
	bool s2r_wake_light;
	/* Lit by the resume, with the CRTC still off: DPMS on has nothing left to power. */
	bool s2r_wake_lit;
	ktime_t s2r_wake_lit_at;
	/* The retained scanout is from before the sleep; with hold, no present reuses it. */
	bool s2r_scanout_stale;
	bool s2r_scanout_hold;
	/* Counted in pmc-dcp, the number of powered DCPs */
	bool pmc_up;
	bool s2r_power_on;
	bool s2r_power_oob;
	u8 s2r_step;
	struct mutex s2r_dart_lock; /* serializes D572 DART callback with s2r_active */
	struct completion s2r_dart_done;
	int s2r_dart_err;
	struct completion s2r_hpd_done;
	/* Woken when a channel's call depth or the pending ACKs fall. */
	wait_queue_head_t channels_idle_wq;
	/* Shown swap completions and the last one's id, for the commit after a wake. */
	atomic_t shown_swaps;
	u32 shown_swap_id;
	bool sleep_host_stop;
	struct dcp_t6041_power t6041_power;
	struct device *s2r_disp_dart;
	struct device *s2r_dcp_dart;
	/* hw.s2r without a layout in its hw data: the device tree's, see dcp_s2r_layout_from_dt() */
	struct dcp_s2r_layout s2r_dt_layout;
	bool s2r_dt_layout_ok;

	/* eDP display without DP-HDMI conversion */
	bool main_display;
	/*
	 * A running PMP acknowledged this processor's display request at
	 * start (apple,pmp-report); it scales the display clock.
	 */
	bool pmp_display_acked;

	/* clear all surfaces on init */
	bool surfaces_cleared;
	bool boot_surface_pending;
	bool boot_scanout_reserved;

	/* The first power-on must cycle the panel handed over lit. */
	bool panel_cold_poweron;

	/* enable CRC calculation */
	bool crc_enabled;

	/* Modes valid for the connected display */
	/* Readers copy a mode before dropping this lock. */
	struct mutex modes_lock;
	struct dcp_display_mode *modes;
	unsigned int nr_modes;
	/* Of them, notch-free twins of the panel's timings (dcp-notch.h), last. */
	unsigned int nr_notch_twins;
	u64 modes_generation;
	u64 dimensions_generation;
	struct work_struct dimensions_wq;
	bool modes_admitted;
	bool modes_provisional;

	/* Attributes of the connector */
	int connector_type;
	int fixed_connector_type;

	/* Attributes of the connected display */
	int width_mm, height_mm;
	/* an external display whose backlight DCP can drive */
	bool ext_backlight;
	/* The external backlight's range, 16.16 cd/m², 0 if not reported */
	u32 ext_bl_min, ext_bl_max;

	/*
	 * Rows hidden for the whole boot, on the pipes that keep one notch
	 * geometry (firmware 14.7/26.6 standalone pipes); 0 elsewhere.
	 */
	unsigned notch_height;
	/* The panel's notch rows (apple,notch-height), shown or not; 0: no notch. */
	u32 notch_rows;
	struct dcp_panel_cutout cutout;
	struct dcp_panel_geometry panel_geom;
	bool camera_above_active_area;
	/* Active rows of the full panel, notch rows included (from its modes). */
	u32 notch_panel_rows;
	/* enum dcp_notch_policy: the geometry asked for while a client owns the panel. */
	u8 notch_policy;
	/* A DRM master owns the device (apple_drm_master_set/drop()). */
	bool notch_owned;
	/* Panel rows above the last frame swapped in: the notch rows, or 0. */
	u32 notch_scanout_y;
	/* The same for the swap being submitted, until the firmware takes it. */
	u32 notch_swap_y;
	/* The notch-free geometry is what a compositor is offered now. */
	bool notch_free_offered;

	/* Workqueue for sending vblank events when a dcp swap is not possible */
	struct work_struct vblank_wq;

	/* Completes a Type-C swap that DCP dropped, and recovers the pipe. */
	struct delayed_work swap_watchdog_wq;
	unsigned int swap_watchdog_retrains;
	/* When the latest arm expires, in jiffies. */
	unsigned long swap_watchdog_deadline;

	/* List of referenced framebuffers pending a completed replacement swap.
	 * The commit and RTKit work queues share it under this lock.
	 */
	struct list_head swapped_out_fbs;
	/* Protects swapped_out_fbs. */
	struct mutex swapped_out_fbs_lock;

	struct dcp_brightness brightness;
	/* Workqueue for updating the initial brightness */
	struct work_struct bl_register_wq;
	struct mutex bl_register_mutex;
	/* Workqueue for updating the brightness */
	struct work_struct bl_update_wq;
	/* Registers the H17P backlight when the loader reports no level. */
	struct delayed_work bl_fallback_wq;

	/* integrated panel if present */
	struct dcp_panel panel;

	struct apple_dcp_afkep *systemep;
	struct completion systemep_done;

	struct apple_dcp_afkep *ibootep;
	struct apple_dcp_afkep *dcpavservep;
	struct dcpavserv dcpavserv;

	struct apple_dcp_afkep *avep;
	struct audiosrv_data *audiosrv;

	struct apple_dcp_afkep *dptxep;
	struct apple_dcp_afkep *dptx_controller_ep;
	struct completion dptx_controller_ready;

	struct apple_dcp_afkep *dpavctrlep;
	struct apple_epic_service *dpav_ctrl;
	struct completion dpav_ctrl_ready;
	bool dpav_ctrl_open;

	struct dptx_port dptxport[2];
	/* The last link report, and the connection it was for; DSC as the firmware last named it */
	char link_line[120];
	u64 link_line_generation;
	u8 link_dsc;
	/*
	 * hw.only_120hz_modes: the refresh rate iBoot left the panel at, from the
	 * firmware's "update_rr_index syncrate N" line before our first mode set
	 * (dcp_rtk_syslog_boot_rate()); 0 until seen.
	 */
	u32 boot_rate;

	/* V27 sleep: the panel's next mode set is the mode it already has */
	bool v27_keep_mode;
	/* Since the V27 wake: the panel's video interface opened, firmware reported the panel */
	struct completion v27_wake_video, v27_wake_hotplug;
#define V27_WAKE_VIDEO_MS	1500
#define V27_WAKE_HOTPLUG_MS	1000
	/* V27 sleep: the output area of the call being pushed holds this (an in/out word) */
	const void *push_out_prefill;

	/* firmware 27 panel: its AV and DP service endpoints, by endpoint - 0x20 */
	struct apple_dcp_afkep *panelav[0x20];
	struct workqueue_struct *panelav_wq;

	/* debugfs entries */
	struct dentry *ep_debugfs[0x20];

	/* these fields are output port specific */
	struct phy *phy;
	struct phy *fixed_phy;
	/*
	 * The crossbar control a link configuration takes up and down: the
	 * fixed output's, or on desktop 26.x the active Type-C route's.
	 */
	struct mux_control *xbar;
	/* The fixed (HDMI) output's own crossbar control, selected for it. */
	struct mux_control *fixed_xbar;
	struct typec_mux *typec_mux;
	struct apple_dcp_typec_route typec_routes[DCP_MAX_TYPEC_ROUTES];
	struct apple_dcp_typec_route *active_typec_route;
	u32 nr_typec_routes;
	bool phy_managed_by_typec;
	bool typec_cable_connected;
	/*
	 * hpd_mutex for writes: the firmware refused the release of a display
	 * unplugged; see dcp_fabric_unplug_pending().
	 */
	bool typec_unplug_pending;
	/*
	 * T8132 dcpext: a teardown call timed out; the firmware's late
	 * Activate/Deactivate belong to it until its answer is in. Firmware
	 * 27: the DPTX port is held meanwhile (dcp_t8132_port_held_locked()),
	 * set and cleared under hpd_mutex.
	 */
	bool t8132_release_late;
	/* Firmware 27: what became of the display's release (dcp_t8132_settle_locked()) */
	struct afk_ticket t8132_release;
	/* Frees a held port on the firmware's answer, then resumes its display. */
	struct work_struct t8132_port_work;
	/*
	 * A Thunderbolt tunnel's connect sends its DPTX calls under the
	 * provider's admission of the session's binding (cookie): see
	 * dcp_dptx_send_gated(). Held by the connect across them.
	 */
	struct mutex dptx_gate_lock;
	struct task_struct *dptx_gate_task;	/* dptx_gate_lock to write */
	u64 dptx_gate_cookie;			/* dptx_gate_lock */
	/*
	 * T8132 dcpext: its display was released and its route parked for a
	 * deep sleep (dcp_t8132_sleep_release()), to be connected again after it.
	 */
	bool t8132_sleep_released;
	/* DPTX feeds a Thunderbolt DP IN adapter, not the Type-C PHY lanes */
	bool dptx_tunnel;
	/* DFP port in the DPTX target: 0 = dpphy, 1 = dpin0, 2 = dpin1 */
	u8 dptx_dfp_port;
	/* wakes/sleeps the Thunderbolt DP IN adapter from DCP Activate/Deactivate */
	int (*tb_dpin_set_active)(void *ctx, bool active);
	void *tb_dpin_ctx;
	u64 tb_generation; /* tb_lock: admitted callback cookie, including attach */
	/*
	 * Serializes the Thunderbolt DP IN callback and tunnel crossbar state
	 * between DCP apcalls and tunnel teardown; never held while waiting
	 * for DCP.
	 */
	struct mutex tb_lock;
	bool tb_clock_ok;
	/*
	 * T8132 dcpext: its tunnel pixel clock was refused (the PHY runs the
	 * other DP IN at another link rate), so the tunnel cannot show.
	 * tb_lock to set; read anywhere.
	 */
	bool tb_clock_refused;
	/* tb_lock: the direct DP PHY crossbar output whose clocks run (T6030). */
	struct mux_control *direct_xbar_up;
	/*
	 * Tiled display (LG UltraFine 5K): the second Thunderbolt DP IN of the
	 * same port drives DPTX port 1 of this pipeline, so DCP sees both tiles
	 * and presents one display. Under tb_lock like the fields above.
	 */
	struct {
		bool active;
		bool ready; /* admitted second-stream setup */
		struct mux_control *xbar;	/* the port's dpin1 crossbar control */
		struct phy *phy;		/* the split route's PHY */
		int mux_state;			/* dispextN, DPTX port 1 */
		bool xbar_up;
		bool clock_ok;
		bool clock_held;		/* dpin1 pixel clock started */
		u64 generation;			/* the Thunderbolt binding's */
		int (*set_active)(void *binding, bool active);
		void *binding;
	} split;
	/* CRTC powered off while the Type-C cable stays attached */
	bool typec_crtc_off;
	/*
	 * The fixed HDMI output's CRTC is off (DPMS) with its display attached: an HPD drop
	 * meanwhile is held (dcpep_cb_hotplug()) until hdmi_off_unplug_wq finds it lasted.
	 * hdmi_off_lock orders the worker's check and report against the hold's end (DPMS
	 * wake, a new attachment); hdmi_off_unplug_disabled pairs unbind's disable with bind.
	 * hdmi_off_ready: both are set up (probe), so the helpers may touch them.
	 */
	bool hdmi_crtc_off;
	bool hdmi_off_ready;
	bool hdmi_off_unplug_disabled;
	struct mutex hdmi_off_lock;
	struct delayed_work hdmi_off_unplug_wq;
	bool typec_follow_start;
	bool typec_follow_retiring;
	u64 typec_follow_gen;
	/* dcp_poweron() reconnects DPTX; its own modeset follows the HPD */
	bool typec_poweron_hpd;
	/* A Type-C CRTC enable runs: its own mode set follows, the link is not bad */
	bool typec_enable_pending;
	/* IOMFB reports its video interface ready after DPTX link training. */
	struct completion typec_iomfb_hpd_ready;
	struct delayed_work typec_reconnect_wq;
	u32 typec_reconnect_tries; /* hpd_mutex */
	u32 typec_reconnect_generation; /* hpd_mutex; independent of the fabric session */
	struct dcp_fabric_session typec_reconnect_session; /* hpd_mutex */
	/* The queued connect must not wake a CRTC turned off (hpd_mutex). */
	bool typec_reconnect_recovery;
	/* hpd_mutex: what DRM reports for the external display, and when */
	struct dcp_announce announce;
	struct delayed_work announce_wq;
	bool typec_work_enabled; /* hpd_mutex; IRQ recovery admission */
#if IS_ENABLED(CONFIG_DRM_APPLE_KUNIT_TEST)
	/* Lets a test stop work where it races, see dcp_test_point(). */
	void (*test_point)(struct apple_dcp *dcp, enum dcp_test_point point);
	/* Lets a test answer IOMFB method calls in place of the firmware. */
	void (*test_push)(struct apple_dcp *dcp, const struct dcp_method_entry *call,
			  dcp_callback_t cb, void *cookie);
#endif
#if IS_ENABLED(CONFIG_DRM_APPLE_KUNIT_TEST) || IS_ENABLED(CONFIG_DRM_APPLE_PARSER_KUNIT_TEST)
	/* Lets a test intercept or fail mailbox sends in dcp_send_message_ret(). */
	int (*test_send)(struct apple_dcp *dcp, u8 endpoint, u64 message);
#endif

	struct gpio_desc *hdmi_hpd;
	struct gpio_desc *hdmi_pwren;
	struct gpio_desc *dp2hdmi_pwren;
	/* The converter was powered down for a firmware sleep: resume powers it up again. */
	bool dp2hdmi_sleep_off;

	struct mutex hpd_mutex;

	u32 dptx_phy;
	u32 dptx_die;
	u32 fixed_dptx_phy;
	u32 fixed_mux_index;
	bool fixed_route_selected;
	struct apple_connector *fixed_connector;
	struct apple_connector *typec_connector;
	int hdmi_hpd_irq;

	/* H17P policy shared by backlight, commit, and reply workers. */
	struct {
		/* Protects state and callback installation. */
		spinlock_t lock;
		struct dcp_backlight_state state;
		void (*kick)(struct apple_dcp *dcp);
		/* Steps a running fade; fade_start is its start in jiffies. */
		struct delayed_work fade_work;
		struct work_struct notify_work;
		struct delayed_work retry_work;
		unsigned long fade_start;
		/* Rate limit for firmware re-send requests. */
		unsigned long resent_at;
		bool resent;
	} backlight;

	/* Staging wire record; serialization never mutates the atomic inputs. */
	struct dcp_present_h17p present_h17p;
	struct dcp_present_state_h17p present_state_h17p;
	DECLARE_BITMAP(unknown_callbacks, IOMFB_MAX_CB);

	/* Serializes H17P transmit preparation with RTKit receive callbacks. */
	struct {
		/* Protects queue, channel stacks, and the current owner. */
		struct mutex lock;
		struct list_head pending;
		struct iomfb_transaction *active;
		struct task_struct *owner;
		struct work_struct work;
		spinlock_t callback_lock;
		struct list_head callbacks;
		struct work_struct callback_work;
		unsigned int callback_count;
		struct delayed_work timeout;
		struct delayed_work backlight_retry;
		/* A firmware 27 panel's EDR ramp on a still frame (iomfb_edr_tick()) */
		struct delayed_work edr_tick;
		/*
		 * A paced rate's timeline (iomfb_pace_hold()): when the next
		 * swap is due to be shown, and when the last one was.
		 */
		struct hrtimer pace_timer;
		ktime_t pace_next;
		ktime_t last_complete;
		unsigned long deadline;
		unsigned int queued;
		bool stopped;
		bool presentation_paused;
		bool peer_paused;
		bool backlight_queued;
		atomic_t opaque_x_state;
		struct iomfb_scanout_h17p *scanout;
		struct iomfb_scanout_h17p *next_scanout;
		/*
		 * Presents the firmware dropped, until it completes a later one:
		 * at most one per present retired in present_state_h17p.
		 */
		struct list_head dropped;
	} iomfb;
	/* Hardirq, resume and expiry share one generation under this lock. */
	spinlock_t hdmi_presence_lock;
	struct dcp_fabric_presence hdmi_presence;
	/* The state before the current series of HPD edges began. */
	enum dcp_fabric_presence_state hdmi_presence_prev;
	/*
	 * A desktop 26.x Type-C display that came back from system sleep with a
	 * partial mode list (the sink was not ready for its EDID yet) is
	 * connected again after a retrain found no mode.
	 */
	struct delayed_work link_recovery_wq;
	unsigned int link_recovery_tries;
	unsigned int link_recovery_snap;
	/*
	 * Kernel retrains of an active CRTC from the hotplug worker in the
	 * current window (dcp_hotplug_retrain_allowed()): a sink that answers
	 * every retrain with IRQ_HPD would otherwise loop forever.
	 */
	unsigned long hotplug_retrain_since;
	unsigned long hotplug_disconnect_at;
	unsigned int hotplug_retrains;
	bool hotplug_retrain_stopped;
	/* One retrain at the end of a stopped window, see dcp_hotplug(). */
	struct delayed_work hotplug_retrain_retry_wq;
	atomic_t modesets_done;
	unsigned long hdmi_edge_jiffies;
	bool hdmi_edge_seen;
	struct delayed_work hdmi_settle_wq;
	struct delayed_work hdmi_recheck_wq;
	/* T6030 HDMI converter service requests, see dcp-hdmi.c */
	struct dcp_hdmi *hdmi;

	/*
	 * Interrupts of a Thunderbolt DP tunnel's DP IN adapter, to pass to
	 * the DPTX port; see apple_dcp_tb_dp_event().
	 */
	struct work_struct tb_event_work;
	/* Serializes event delivery against attachment retirement. */
	struct mutex tb_event_lock;
	struct apple_dcp_typec_route *tb_event_route;
	u64 tb_event_generation;
	unsigned long tb_events;
	bool tb_event_hpd;
	unsigned int tb_irq_hpd_count;
	unsigned int tb_hpd_count;
	ktime_t tb_irq_hpd_last;

	/*
	 * Resume from disk (desktop 26.x panel and dcpext), see
	 * dcp_platform_restore():
	 * the IOMFB shared-memory iova, given again to the restarted firmware;
	 * the restore phase; RTKit receive held since freeze; the
	 * PM_POST_HIBERNATION notifier and the work that restarts the firmware.
	 */
	dma_addr_t shmem_iova;
	int hib_phase;
	bool hib_rx_held;
	bool hib_poweroff_entered;
	bool hib_nb_registered;
	/*
	 * External processors (dcpext): link work and the HDMI HPD interrupt
	 * stopped, the link and DP PHYs released, from hibernation prepare
	 * until PM_POST_HIBERNATION replays the link; this
	 * processor still counted in the restart's firmware-start and
	 * idle-pipe barriers (see dcp_hib_ext_restore()).
	 */
	bool hib_typec_disabled;
	bool hib_irq_disabled;
	/* The fixed (HDMI) DP PHY given back at prepare, see dcp.c. */
	bool hib_fixed_phy_off;
	/* Link work stopped and the link released at hibernation prepare. */
	bool hib_link_released;
	bool hib_ext_start_pending;
	bool hib_ext_idle_pending;
	struct notifier_block hib_nb;
	struct work_struct hib_restore_work;

	/* Kept last: the template instances share the layout above. */
	struct dcp_desktop_state *desktop;
	/* Internal panel identity; NULL without an internal panel. */
	struct dcp_panel_identity *panel_identity;
	struct dcp_cec *cec;
	/* HDCP 2.2 transmitter state, NULL without HDCP (dcp-hdcp.c). */
	struct dcp_hdcp *hdcp;
};

/* A DCP driven through the firmware's iBoot interface alone. */
static inline bool dcp_is_iboot(const struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_IBOOT;
}

struct apple_rtkit_shmem;
/* The common RTKit shared memory hooks, for a processor with its own RTKit ops. */
int dcp_rtk_shmem_setup(void *cookie, struct apple_rtkit_shmem *bfr);
void dcp_rtk_shmem_destroy(void *cookie, struct apple_rtkit_shmem *bfr);
/* Keep a session that cannot be stopped, its DMA and this driver until reboot. */
struct dcp_session_ref;
struct dcp_session_ref *dcp_retain_live_session_prepare(struct apple_dcp *dcp);
void dcp_retain_live_session_abort(struct dcp_session_ref *session);
bool dcp_retain_live_session_commit(struct apple_dcp *dcp,
				    struct dcp_session_ref *session);
int dcp_retain_live_session(struct apple_dcp *dcp);

/*
 * Resume-from-disk restart of the desktop 26.x panel's firmware.
 * QUIESCED: the old session is dropped on the host side, nothing goes to the
 * firmware; RESTARTING: the restart work talks to the new firmware, the DRM
 * entry points still do not; FAILED: as QUIESCED, until the reboot.
 */
enum dcp_hib_phase {
	DCP_HIB_NONE = 0,
	DCP_HIB_QUIESCED,
	DCP_HIB_RESTARTING,
	DCP_HIB_FAILED,
};

/* The DRM and backlight entry points leave the firmware alone. */
static inline bool dcp_hib_gated(const struct apple_dcp *dcp)
{
	return IS_ENABLED(CONFIG_HIBERNATION) &&
	       READ_ONCE(dcp->hib_phase) != DCP_HIB_NONE;
}

/* No message goes to or comes from the firmware at all. */
static inline bool dcp_hib_tx_gated(const struct apple_dcp *dcp)
{
	int phase = READ_ONCE(dcp->hib_phase);

	return IS_ENABLED(CONFIG_HIBERNATION) &&
	       (phase == DCP_HIB_QUIESCED || phase == DCP_HIB_FAILED);
}

/* The restart of the last resume from disk has not finished yet. */
static inline bool dcp_hib_busy(const struct apple_dcp *dcp)
{
	int phase = READ_ONCE(dcp->hib_phase);

	return IS_ENABLED(CONFIG_HIBERNATION) &&
	       (phase == DCP_HIB_QUIESCED || phase == DCP_HIB_RESTARTING);
}

/* T8132 firmware uses its own wire codec, with the common DRM/KMS owner. */
/* The display's own timings: the catalogue less the notch-free twins. */
static inline unsigned int dcp_nr_timings(const struct apple_dcp *dcp)
{
	return READ_ONCE(dcp->nr_modes) - READ_ONCE(dcp->nr_notch_twins);
}

/*
 * Pipes whose modes carry both notch geometries (dcp-notch.h).  The
 * standalone firmware 14.7/26.6 pipes build one mode from the boot
 * framebuffer and keep the boot loader's geometry for the boot.
 */
static inline bool dcp_notch_dynamic(const struct apple_dcp *dcp)
{
	return dcp->fw_compat != DCP_FIRMWARE_V_14_7 &&
	       dcp->fw_compat != DCP_FIRMWARE_V_26_6;
}

/*
 * A frame was swapped in @rows below the notch rows' top (dcp-notch.h): keep
 * it for debugfs and publish the panel's picture to the touch screen
 * (panel-notch.h), which maps its whole-panel coordinates onto it.
 */
static inline void dcp_notch_scanned_out(struct apple_dcp *dcp, u32 rows)
{
	WRITE_ONCE(dcp->notch_scanout_y, rows);
	if (dcp->notch_rows)
		apple_panel_notch_publish(READ_ONCE(dcp->notch_panel_rows), rows);
}

static inline bool iomfb_is_m4(const struct apple_dcp *dcp)
{
	return IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8132) &&
	       dcp->fw_compat == DCP_FIRMWARE_M4;
}

/* Presents carry nits; one serialized IOMFB owner. */
static inline bool dcp_presents_nits(const struct apple_dcp *dcp)
{
	return ((dcp->fw_compat == DCP_FIRMWARE_H17P ||
	         dcp->fw_compat == DCP_FIRMWARE_V_27_0) &&
		dcp->hw.iomfb_method_profile != DCP_IOMFB_METHODS_H17G) ||
	       iomfb_is_m4(dcp);
}

/* An adopted firmware session that fails stop and is never torn down. */
static inline bool dcp_fail_stop(const struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_H17P ||
	       dcp->fw_compat == DCP_FIRMWARE_V_27_0 ||
	       iomfb_is_m4(dcp);
}

bool dcp_firmware_metadata_enabled(struct apple_dcp *dcp);
void dcp_firmware_metadata_connection(struct apple_dcp *dcp, u64 generation, bool connected);
void dcp_firmware_metadata_hotplug(struct apple_dcp *dcp, bool connected);
void dcp_firmware_metadata_announced(struct apple_dcp *dcp);
void dcp_firmware_metadata_begin(struct apple_dcp *dcp);
void dcp_firmware_metadata_attributes(struct apple_dcp *dcp,
				      const struct dcp_display_metadata *attributes);
void dcp_firmware_metadata_timing(struct apple_dcp *dcp);
bool dcp_firmware_metadata_current(struct apple_dcp *dcp, u64 generation);
const struct drm_edid *dcp_firmware_edid(struct apple_dcp *dcp, u64 *generation,
					 u32 *defaults);

bool iomfb_scanout_set_indicator_h17p(struct apple_dcp *dcp,
				       struct dcp_indicator_frame *frame, bool *was_shown);
void iomfb_scanout_complete_h17p(struct apple_dcp *dcp, bool shown);
void iomfb_present_backlight_h17p(struct apple_dcp *dcp);
void iomfb_present_matrix_h17p(struct apple_dcp *dcp);
bool iomfb_present_brightness_only_h17p(struct apple_dcp *dcp);
bool iomfb_present_complete_h17p(struct apple_dcp *dcp, bool shown);
void iomfb_present_failed_h17p(struct apple_dcp *dcp);
bool iomfb_retire_dropped_present_h17p(struct apple_dcp *dcp, u64 *attachment);
bool iomfb_retire_stalled_present_h17p(struct apple_dcp *dcp);
bool iomfb_uses_queue(struct apple_dcp *dcp);
bool iomfb_present_lost(struct apple_dcp *dcp, bool poweroff);
void iomfb_present_begun_h17p(struct apple_dcp *dcp, u64 attachment);
bool iomfb_end_unplugged_session_h17p(struct apple_dcp *dcp);
void iomfb_watch_unplugged_present_h17p(struct apple_dcp *dcp);
bool iomfb_present_has_surface_h17p(const struct dcp_swap_submit_req_h17p *request);
bool iomfb_apply_backlight_h17p(struct apple_dcp *dcp,
				const struct dcp_swap_submit_req_h17p *request,
				struct dcp_present_h17p *wire);
void iomfb_apply_opaque_x_h17p(struct apple_dcp *dcp, dcp_callback_t callback,
			       void *cookie);
void iomfb_opaque_x_reset_h17p(struct apple_dcp *dcp);
u32 iomfb_v27_opaque_x_id(const struct apple_dcp *dcp);
bool iomfb_v27_opaque_x_offers_xrgb(const struct apple_dcp *dcp);
void iomfb_opaque_x_restarted(struct apple_dcp *dcp);
int iomfb_configure_backlight_h17p(struct apple_dcp *dcp, u32 maximum,
				   bool inherited_valid, u32 inherited,
				   bool default_valid, u32 default_nits);
int iomfb_queue_callback(struct apple_dcp *dcp, dcp_callback_t callback,
			 const void *data, size_t size, void *cookie);
void iomfb_queue_init(struct apple_dcp *dcp);
void iomfb_queue_stop(struct apple_dcp *dcp);
void iomfb_reset_transport(struct apple_dcp *dcp);
void iomfb_channels_reset(struct apple_dcp *dcp);
bool iomfb_queue_drain(struct apple_dcp *dcp, unsigned long timeout);
int iomfb_queue_settle(struct apple_dcp *dcp, unsigned long timeout);
void iomfb_pause_presentation(struct apple_dcp *dcp, bool pause);
void iomfb_pause_peer(struct apple_dcp *dcp, bool pause);
int iomfb_external_power_h17p(struct apple_dcp *dcp, bool on);
int iomfb_queue(struct apple_dcp *dcp, struct iomfb_transaction *transaction);
void iomfb_queue_crc_h17p(struct apple_dcp *dcp, u32 swap_id);

void dcp_drm_crtc_page_flip(struct apple_dcp *dcp, ktime_t now);
void dcp_drm_crtc_no_swap(struct apple_dcp *dcp, ktime_t now);
void dcp_handle_hotplug_actions(struct apple_dcp *dcp, unsigned int action);
bool dcp_external_hotplug(struct apple_dcp *dcp, bool connected);
void dcp_announce_arm(struct apple_dcp *dcp);
void dcp_announce_work(struct work_struct *work);
void dcp_external_crtc_released(struct apple_dcp *dcp);
bool dcp_external_has_sink(struct apple_dcp *dcp);
void dcp_external_link_fault(struct apple_dcp *dcp);
irqreturn_t dcp_desktop_dp2hdmi_hpd(struct apple_dcp *dcp);

/* A KUnit test can wait here for the work it races with. */
static inline void dcp_test_point(struct apple_dcp *dcp, enum dcp_test_point point)
{
#if IS_ENABLED(CONFIG_DRM_APPLE_KUNIT_TEST)
	void (*test_point)(struct apple_dcp *dcp, enum dcp_test_point point);

	test_point = READ_ONCE(dcp->test_point);
	if (test_point)
		test_point(dcp, point);
#endif
}

#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
struct dcp_s2r_test_ops {
	int (*map_power)(struct apple_dcp *dcp, void __iomem **ps,
			 void __iomem **pwrgate, void __iomem **pmc);
	void (*ps_sync)(struct apple_dcp *dcp, void __iomem *reg);
	int (*pmc_check)(struct apple_dcp *dcp);
	int (*pmc_off)(struct apple_dcp *dcp);
	int (*pmc_on)(struct apple_dcp *dcp);
	int (*boot)(struct apple_dcp *dcp);
	int (*display_on)(struct apple_dcp *dcp);
	/* The display DART stream stop (dcp_s2r_stop_streams()). */
	int (*stop_streams)(struct apple_dcp *dcp);
	/* The display DART's own drain in a failed start's unwind. */
	int (*disp_streams_off)(struct apple_dcp *dcp);
	/* The mailbox off of a failed start's unwind. */
	void (*mailbox_off)(struct apple_dcp *dcp);
	unsigned int d572_timeout_ms;
};
#endif

#if IS_ENABLED(CONFIG_KUNIT)
struct dcp_swap_v27;
void dcp_edr_prepare_v27(struct apple_dcp *dcp, struct dcp_swap_v27 *swap,
			 bool carries, u32 sdr);
void dcp_work_register_backlight(struct work_struct *work);
void dcp_comp_unbind(struct device *dev, struct device *main, void *data);
void dcp_platform_shutdown(struct platform_device *pdev);
void dcp_disable_typec_work(struct apple_dcp *dcp, bool release_cable);
void dcp_enable_typec_work(struct apple_dcp *dcp);
void dcp_swap_watchdog(struct work_struct *work);
void disconnected_hpd_event(struct apple_connector *con);
void iomfb_scanout_put_h17p(struct apple_dcp *dcp, struct iomfb_scanout_h17p *scanout);
bool dcp_hdmi_pq_from_sdr(struct apple_dcp *dcp, bool mode_lost);
bool dcp_vrr_reselect_due(struct apple_dcp *dcp, const struct drm_crtc_state *old,
			  const struct drm_crtc_state *new);
void iomfb_opaque_x_complete(struct apple_dcp *dcp, void *out, void *cookie);
int iomfb_opaque_x_state(struct apple_dcp *dcp);
int iomfb_enqueue_opaque_x(struct apple_dcp *dcp);
void dcp_set_xrgb_alpha(struct apple_dcp *dcp,
			enum dcp_firmware_version fw_compat);
int dcp_panel_clear_layer0_curve(struct apple_dcp *dcp);
#endif

#if IS_ENABLED(CONFIG_DRM_APPLE_KUNIT_TEST)
bool dcp_test_session_retained(struct device *dev);
void dcp_test_release_retained_session(struct device *dev);
int iomfb_test_push_context(struct apple_dcp *dcp, enum dcp_context_id context,
			    const struct dcp_method_entry *call, u32 in_len,
			    u32 out_len, void *data, dcp_callback_t cb,
			    void *cookie, bool unwind_on_err);
struct dcp_swap_v13_3;
void iomfb_test_edr_prepare_v13_5(struct apple_dcp *dcp,
				  struct dcp_swap_v13_3 *swap,
				  bool carries, u32 sdr);
void iomfb_test_v13_color_state(const struct apple_dcp *dcp,
				bool *saved, u8 *applied, u8 *fail_count);
#endif

int dcp_backlight_init(struct apple_dcp *dcp, struct device *dev);
void dcp_backlight_stop(struct apple_dcp *dcp);
void dcp_backlight_finish_fade(struct apple_dcp *dcp);
int dcp_backlight_register(struct apple_dcp *dcp);
int dcp_backlight_update(struct apple_dcp *dcp);
void dcp_backlight_s2r_restore(struct apple_dcp *dcp);
s32 dcp_ext_backlight_value(struct apple_dcp *dcp);
bool dcp_ext_backlight_nits(struct apple_dcp *dcp, u64 *nits);
void dcp_v13_color_prepare(struct apple_dcp *dcp);
void dcp_v13_color_chain(struct apple_dcp *dcp, dcp_callback_t done);
void dcp_v13_color_mark_unknown(struct apple_dcp *dcp);
void dcp_v13_color_reset(struct apple_dcp *dcp);
void dcp_v13_color_retry(struct apple_dcp *dcp);
bool dcp_has_panel(struct apple_dcp *dcp);
bool dcp_paced_rates(struct apple_dcp *dcp);
bool dcp_paced_fastset(struct apple_dcp *dcp, const struct drm_display_mode *old,
		       const struct drm_display_mode *new);
extern int fw27_panel_boot_mode;
extern int notify_clients_form;

/*
 * Desktop 26.x swaps that the watchdog follows: adaptive ones, and those on a
 * loader mode the takeover adopted until one of them completes.
 */
static inline bool dcp_desktop_swap_watched(struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP &&
	       (READ_ONCE(dcp->vrr_enabled) ||
		(dcp->desktop && READ_ONCE(dcp->desktop->takeover_adopted)));
}

static inline void dcp_takeover_adopt_proven(struct apple_dcp *dcp)
{
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP && dcp->desktop)
		WRITE_ONCE(dcp->desktop->takeover_adopted, false);
}

/*
 * Firmware interfaces whose swaps carry EDR, i.e. that the driver's EDR path
 * implements (dcp_edr_prepare() / dcp_edr_prepare_v13_5() / dcp_v14_plan_edr() /
 * dcp_m4_plan_edr()): firmware 13.5, internal 14.7 panels whose swaps carry
 * nits, M4 (26.6.2), desktop 26.x, and firmware 27.  This is the interface
 * ABI, not the panel: whether a panel has EDR headroom comes from its ADT
 * (dcp_panel_edr()).
 */
static inline bool dcp_fw_swap_has_edr(struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_V_13_5 ||
	       (dcp->fw_compat == DCP_FIRMWARE_V_14_7 && iomfb_v14_7_panel_nits(dcp)) ||
	       dcp->fw_compat == DCP_FIRMWARE_M4 ||
	       dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP ||
	       dcp->fw_compat == DCP_FIRMWARE_V_27_0;
}

/*
 * Firmware whose internal panel takes VRR_ENABLED on its live mode, through
 * the adaptive sync minimum rate (see dcp_vrr_update()): desktop 26.6, 13.5,
 * and firmware 27 panels opted in by DT (apple,fw27-vrr-live).  The external
 * processors ignore a new minimum on a live mode.  They report the range of
 * the panel's ProMotion timing as two zero fields, for the panel's own 24 Hz
 * to nominal range (see dcp_modes_replace()).
 */
static inline bool dcp_fw_vrr_live(const struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP ||
	       dcp->fw_compat == DCP_FIRMWARE_V_13_5 ||
	       (dcp->fw_compat == DCP_FIRMWARE_V_27_0 && dcp->fw27_vrr_live);
}

static inline bool dcp_vrr_live(struct apple_dcp *dcp)
{
	return dcp_fw_vrr_live(dcp) && dcp->main_display && dcp_has_panel(dcp);
}

/*
 * A firmware 27 external output takes adaptive sync only with a mode set: a
 * new minimum rate on its live mode has no effect.  Setting the same mode
 * again applies it, so a VRR_ENABLED change does that ahead of its frame
 * (dcp_vrr_reselect()) and does not ask userspace for a mode set.
 */
static inline bool dcp_vrr_reselects(struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_V_27_0 && !dcp->main_display &&
	       !dcp_has_panel(dcp);
}

/*
 * Adaptive sync is armed on a panel that takes VRR_ENABLED live.  The swap
 * watchdog follows its swaps: one that does not complete restores fixed
 * refresh (dcp_swap_watchdog()).
 */
static inline bool dcp_vrr_live_armed(struct apple_dcp *dcp)
{
	return READ_ONCE(dcp->vrr_enabled) && dcp_vrr_live(dcp);
}

static inline bool dcp_v27_idle_cache_supported(struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
	       dcp->hw.v27_idle_cache && dcp->main_display &&
	       dcp_has_panel(dcp);
}

/*
 * Mini-LED BLM/PCC2D stability threshold (firmware RuntimeProperty 128,
 * PCCStabilityThreshold): standing-frame swaps required after a static
 * transition so the BLM M3 sloper converges dark zones to full power-gating
 * before parking in idle cache (or when idle cache is not active).
 */
#define DCP_V27_PCC_STABILITY_THRESHOLD		9U

static inline bool dcp_v27_blm_settle_supported(struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
	       dcp->main_display && dcp->panel.has_mini_led;
}

static inline bool dcp_v27_idle_work_supported(struct apple_dcp *dcp)
{
	return dcp_v27_idle_cache_supported(dcp) ||
	       dcp_v27_blm_settle_supported(dcp);
}

/*
 * Does @dcp's firmware speak the 14.7 AFK, DPTX and DPAV endpoint protocol,
 * whichever IOMFB path drives it? DCP_FIRMWARE_V_14_7 is the native DCPLink
 * session; on DCP_FIRMWARE_V_14_7_TEMPLATE only the processors marked by
 * their match data (the T8122 dcpext): generic M1/M2 DCPs on 14.7.0 keep the
 * endpoint handling they had.
 */
static inline bool dcp_fw_is_14_7(const struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_V_14_7 ||
	       (dcp->fw_compat == DCP_FIRMWARE_V_14_7_TEMPLATE &&
		dcp->hw.fw_14_7_endpoints);
}

static inline bool dcp_is_ext26(const struct apple_dcp *dcp)
{
	return dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_J613_EXT26;
}

/*
 * The T6030 external processor (the J514S/J516S built-in HDMI port and
 * USB-C displays) driven natively through Aurora's DCPLink session: DCP
 * firmware 14.7's external role, whose DP/HDMI audio service differs from
 * the M1/M2 one (see av.c). The manual explicit-start path and the T8122
 * template path are not this.
 */
static inline bool dcp_is_v14_7_external(const struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_V_14_7 && dcp->external_native;
}

/*
 * Firmware 27's external processors with its own DPTX endpoint layout (the
 * T6050 and firmware-27 T6041 DCPEXTs, ports on DPTX_ENDPOINT_V2): their
 * DP/HDMI audio service is the desktop one, on endpoint 0x2b (see av.c).
 *
 * A firmware-27 DCP on the classic layout (the T8112 DCPs, whose 27.2
 * firmware advertises its ports on DPTX_ENDPOINT, dcp_v27_dptx_layout())
 * has the classic audio service on AV_ENDPOINT: there 0x2b is HDCP only.
 * The layout is read as set at probe, so that the DP audio driver, which
 * binds before the DCP starts, sees the same role as the DCP.
 */
static inline bool dcp_is_v27_external(const struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_V_27_0 && dcp->hw.num_dptx_ports &&
	       dcp->hw.dptx_endpoint == DPTX_ENDPOINT_V2;
}

/*
 * A DCP that drives an external connector: an external processor, Type-C
 * display routes, or a fixed DP/HDMI PHY in its device tree node (a primary
 * DCP can own the fixed HDMI route, as on the M2 Mac mini).
 */
static inline bool dcp_has_external_output(const struct apple_dcp *dcp)
{
	return dcp->dcpext || dcp->nr_typec_routes || dcp->fixed_phy;
}

/* The 14.7 internal panel (J514S/J516S), presented through DCPLink. */
static inline bool dcp_is_v14_7_panel(const struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_V_14_7 && !dcp->external;
}

/* Native external pipe: start its audio endpoint, once, after the first EDID. */
void dcp_external_audio_start(struct apple_dcp *dcp);
/* A panel's pipe with a Type-C route: its route took a display; the lid changed. */
void dcp_clamshell_attached(struct apple_dcp *dcp, struct device_node *connector_np);
void dcp_clamshell_changed(struct apple_dcp *dcp);
void dcp_clamshell_leaving(struct apple_dcp *dcp, struct apple_connector *connector);
bool dcp_clamshell_handback(struct apple_dcp *dcp);

/*
 * The T8122 dcpext connects its DPTX port as AsahiLinux/linux#607 does,
 * the kernel this firmware was first driven with: no validation of the
 * target, a connect without the supports-HPD attribute, GET_SUPPORTS_HPD
 * answered with 0, HPD asserted only after the link-configuration wait,
 * and tiled display hints acknowledged with 0. So does a 14.7 panel's pipe
 * on its Type-C route, whose firmware is the same image. Every other DCP
 * keeps the Type-C model of dcp_dptx_connect_session().
 */
static inline bool dcp_ext_dptx_607(const struct apple_dcp *dcp)
{
	/* Not the generic M1/M2 DCPs this tree also runs on the template. */
	return (dcp->fw_compat == DCP_FIRMWARE_V_14_7_TEMPLATE &&
		dcp->hw.fw_14_7_endpoints) || dcp->clamshell;
}

/*
 * Whether this DCP reads a surface's element geometry as the surface record
 * defines it: bytes per element (pix_size, a linear plane's tile_size), the
 * element's width and height in pixels, and compression information only for
 * a compressed plane. Qualified on firmware 27 (DCP_FIRMWARE_V_27_0) and
 * internal T8140 H17P (apple,t8140-dcp). Earlier firmware keeps the fixed
 * 1/1/1 and has_compr_info 1 it has run on: before widening further, check a
 * linear XRGB8888 and an NV12 swap, and the default framebuffer, on 12.x-26.x
 * firmware.
 */
static inline bool dcp_surface_element_geometry(const struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_V_27_0 ||
	       dcp->hw.surface_element_geometry;
}

/*
 * Whether this DCP may advertise DRM_FORMAT_MOD_APPLE_INTERCHANGE on its
 * scanout planes. Non-H17P profiles support Interchange across multi-surface
 * swaps (bounded by zpos <= 1 in apple_probe_per_dcp()). On H17P firmware
 * (DCP_FIRMWARE_H17P), submitting any second swap surface (such as the
 * reserved capture indicator slot) over an Interchange primary surface
 * triggers a per-frame display FIFO underrun (LTR monitor FIFO level 0) that
 * blanks most of the panel. Restrict H17P Interchange to single-surface
 * pipelines that opt in via hw.supports_interchange.
 */
static inline bool dcp_supports_interchange(const struct apple_dcp *dcp)
{
	if (dcp->fw_compat != DCP_FIRMWARE_H17P)
		return true;
	if (dcp->camera_ind.has_surf ||
	    bitmap_weight(dcp->iomfb_surfaces, DCP_MAX_PLANES) > 1)
		return false;
	return dcp->hw.supports_interchange;
}

/*
 * Whether @pa, a physical address the DCP firmware placed a buffer at, can be
 * DRAM. On Apple SoCs every device register window lies below DRAM, so an
 * address below all of Linux's RAM may be a device's registers and is never
 * mapped as memory. The firmware's own segments lie in DRAM beside Linux's RAM.
 */
static inline bool dcp_fw_phys_in_dram(phys_addr_t pa)
{
	return pa && region_intersects(0, pa, IORESOURCE_SYSTEM_RAM,
				       IORES_DESC_NONE) != REGION_DISJOINT;
}

#define DCP_AUDIO_MAX_CHANS 15

void dcp_trace_panel_property(struct apple_dcp *dcp, int tag, const char *key,
			      size_t key_len, const void *blob, size_t len);

void dcp_panel_edid_receive(struct apple_dcp *dcp, const void *blob, size_t len);

void dcp_indicator_init(struct apple_dcp *dcp);
int dcp_indicator_probe(struct apple_dcp *dcp);
void dcp_indicator_release(struct apple_dcp *dcp);
void dcp_indicator_bind(struct apple_dcp *dcp);
void dcp_indicator_crtc_lit(struct apple_dcp *dcp, bool lit);
struct dcp_indicator_frame *dcp_indicator_swap_frame(struct apple_dcp *dcp,
						     const struct drm_crtc_state *cs);
void dcp_indicator_frame_put(struct dcp_indicator_frame *frame);
void dcp_indicator_uncovered(struct apple_dcp *dcp);
bool dcp_indicator_swap_prepare(struct apple_dcp *dcp, struct dcp_indicator_frame *frame);
void dcp_indicator_swap_started(struct apple_dcp *dcp, u32 swap_id);
void dcp_indicator_swap_complete(struct apple_dcp *dcp, u32 swap_id, bool displayed);

void dcp_indicator_swap_abort(struct apple_dcp *dcp);
void dcp_indicator_swap_reset(struct apple_dcp *dcp);
void dcp_indicator_swap_done(struct apple_dcp *dcp, struct drm_framebuffer *slot_fb);
void dcp_indicator_connector_register(struct apple_dcp *dcp, struct device *kdev);
void dcp_indicator_connector_unregister(struct apple_dcp *dcp);
ssize_t dcp_indicator_sysfs_show(struct apple_dcp *dcp, char *buf);

/*
 * A swap the firmware completed with shown set, recorded for the commit after a T6041 wake:
 * the id first, so a reader that sees the new count sees that swap's id or a later one.
 */
static inline void dcp_note_swap_complete(struct apple_dcp *dcp, u32 swap_id, bool shown)
{
	if (!shown)
		return;
	WRITE_ONCE(dcp->shown_swap_id, swap_id);
	smp_mb__before_atomic();	/* pairs with the smp_rmb() in dcp_wake_swap_shown() */
	atomic_inc(&dcp->shown_swaps);
}

static inline u8 dcp_default_scaling_mode(int connector_type)
{
	return connector_type == DRM_MODE_CONNECTOR_eDP ?
	       DRM_MODE_SCALE_ASPECT : DRM_MODE_SCALE_NONE;
}

/*
 * External outputs have a built-in scaler and must support "None" (default)
 * per drm_connector_attach_scaling_mode_property(). Internal eDP panels have
 * no panel scaler and rely on DCP hardware scaling for non-native and
 * synthesized HiDPI modes, so omitting "None" matches i915 and prevents
 * compositors like KWin from resetting scaling_mode to None when selecting
 * kernel-advertised HiDPI modes.
 */
static inline u32 dcp_scaling_mode_mask(int connector_type)
{
	u32 mask = BIT(DRM_MODE_SCALE_FULLSCREEN) |
		   BIT(DRM_MODE_SCALE_CENTER) |
		   BIT(DRM_MODE_SCALE_ASPECT);

	if (connector_type != DRM_MODE_CONNECTOR_eDP)
		mask |= BIT(DRM_MODE_SCALE_NONE);
	return mask;
}

/*
 * Template-driven IOMFB backends submit arbitrary hardware-scaled src/dst
 * rectangles on the swap path. The H17P external method profile, M4, ext26,
 * v14_7, v26_6 and iBoot require 1:1 scanout.
 */
static inline bool dcp_scaling_supported(const struct apple_dcp *dcp)
{
	if (!dcp || dcp_is_ext26(dcp) || dcp_is_external_h17p(dcp))
		return false;
	switch (dcp->fw_compat) {
	case DCP_FIRMWARE_V_12_3:
	case DCP_FIRMWARE_V_13_5:
	case DCP_FIRMWARE_V_14_7_TEMPLATE:
	case DCP_FIRMWARE_V_26_6_DESKTOP:
	case DCP_FIRMWARE_H17P:
	case DCP_FIRMWARE_V_27_0:
		return true;
	default:
		return false;
	}
}

/*
 * Physical timing programmed on the DCP wire: adjusted_mode when populated
 * by encoder atomic_check / mode_fixup, otherwise mode.
 */
static inline const struct drm_display_mode *
dcp_crtc_phys_mode(const struct drm_crtc_state *crtc_state)
{
	if (crtc_state->adjusted_mode.hdisplay &&
	    crtc_state->adjusted_mode.vdisplay)
		return &crtc_state->adjusted_mode;
	return &crtc_state->mode;
}

static inline u32 dcp_scale_pipe_width(const struct apple_dcp *dcp)
{
	u32 w = 0;
	unsigned int i;

	if (!dcp)
		return 0;
	for (i = 0; i < ARRAY_SIZE(dcp->dptxport); i++)
		w = max(w, READ_ONCE(dcp->dptxport[i].caps.width));
	return w;
}

static inline struct dcp_scale_limits
dcp_scale_limits_for_mode(const struct apple_dcp *dcp,
			  const struct drm_display_mode *phys)
{
	return dcp_scale_limits_init(dcp_scale_pipe_width(dcp),
				     phys->hdisplay, phys->vdisplay);
}

int dcpext_verify_memory(struct apple_dcp *dcp);

#endif /* __APPLE_DCP_INTERNAL_H__ */
