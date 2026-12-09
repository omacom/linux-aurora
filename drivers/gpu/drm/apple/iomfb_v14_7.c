// SPDX-License-Identifier: GPL-2.0-only OR MIT

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/iommu.h>
#include <linux/ktime.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/apple/pmp-report.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <drm/drm_atomic.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_vblank.h>
#include <kunit/static_stub.h>

#include "afk.h"
#include "dcp.h"
#include "dcp-split-v14.h"
#include "dcp-internal.h"
#include "dcpext_scanout.h"
#include "dcp-lifecycle.h"
#include "iomfb_internal.h"
#include "iomfb_v14_7.h"
#include "iomfb_v14_7_backlight.h"
#include "iomfb_v14_7_board.h"
#include "iomfb_v14_7_plane.h"
#include "iomfb_v14_7_link.h"
#include "iomfb_v14_7_swap.h"
#include "av.h"
#include "parser.h"

#define A(n) DCP_V14_TAG('A', n)
#define D(n) DCP_V14_TAG('D', n)

/* The images whose method and callback layouts this file implements. */
#define DCP_V14_FIRMWARE_UUID	"DDF38191-93B3-324A-BC8F-643006F5AC82"	/* T6030 */
#define DCP_V14_J613_FIRMWARE_UUID "90F849E1-B422-367E-B389-50246F8DEC47" /* J613 */
#define DCP_V14_J516C_FIRMWARE_UUID "F493F03E-CC40-3D89-9A08-5F259BA2B246" /* J516C */

#define DCP_V14_CPU_CONTROL	0x44
#define DCP_V14_CPU_STATUS	0x48
#define DCP_V14_PMP_TIMEOUT	msecs_to_jiffies(30000)

/*
 * The PMP report's wait-ready entry point is optional at link time: until a
 * provider implements it, behave as its !CONFIG_APPLE_PMP_REPORT stub does.
 */
static int dcp_v14_pmp_wait_ready(struct device_node *entry,
				  unsigned long timeout)
{
	typeof(&apple_pmp_report_wait_ready) wait;
	int ret;

	wait = symbol_get(apple_pmp_report_wait_ready);
	if (!wait)
		return -ENODEV;
	ret = wait(entry, timeout);
	symbol_put(apple_pmp_report_wait_ready);
	return ret;
}
#define DCP_V14_RTKIT_RETRIES	4
#define DCP_V14_MAX_PROPERTIES	256
#define DCP_V14_MAX_RAW		32
/*
 * The size of one raw property and of all of them. An external processor
 * publishes an HDMI 2.1 (FRL) sink's TimingElements as one chunked transfer
 * of more than 1 MiB (1.38 MB for a 4K120 TV), so it keeps up to 8 MiB per
 * property and 24 MiB in all; the panel's properties stay small.
 */
#define DCP_V14_MAX_RAW_SIZE	SZ_1M
#define DCP_V14_MAX_RAW_BYTES	SZ_8M
#define DCP_V14_EXT_MAX_RAW_SIZE	SZ_8M
#define DCP_V14_EXT_MAX_RAW_BYTES	(24 * SZ_1M)
#define DCP_V14_MAX_BUFFERS	64
#define DCP_V14_MAX_BUFFER	SZ_16M
#define DCP_V14_MAX_BUFFER_BYTES SZ_64M
/* IOMFB layer of the primary plane. */
#define DCP_V14_LAYER		0
#define DCP_V14_BLACK		0xff000000

static const struct dcp_v14_board dcp_v14_board_t6030 = {
	.name = "T6030",
	.debugfs = "dcp-t6030",
	.dcp_compatible = "apple,t6030-dcp",
	.firmware_uuid = DCP_V14_FIRMWARE_UUID,
	.handoff = "apple,t6030-handoff",
	.promotion = true,
	/* Without the swap timestamps this panel presents at 60 fps. */
	.swap_timestamps = true,
	.panel_nits = true,
};

/*
 * J613 (MacBook Air 13", M3): a 2560x1664 panel at 60 Hz only, with 64 notch
 * rows above the 2560x1600 boot framebuffer.
 */
static const struct dcp_v14_board dcp_v14_board_j613 = {
	.name = "J613",
	.debugfs = "dcp-j613",
	.dcp_compatible = "apple,t8122-dcp",
	.machine = "apple,j613",
	.firmware_uuid = DCP_V14_J613_FIRMWARE_UUID,
	.handoff = "apple,t8122-handoff",
	.panel_width = 2560,
	.panel_height = 1664,
	.promotion = false,
	.panel_nits = true,
	.ctm_set = A(421),
	.ctm_get = A(420),
};

/* J615 (MacBook Air 15", M3): the same DCP image, a 2880x1864 60 Hz panel. */
static const struct dcp_v14_board dcp_v14_board_j615 = {
	.name = "J615",
	.debugfs = "dcp-j615",
	.dcp_compatible = "apple,t8122-dcp",
	.panel = "apple,panel-j615",
	.firmware_uuid = DCP_V14_J613_FIRMWARE_UUID,
	.handoff = "apple,t8122-handoff",
	.panel_width = 2880,
	.panel_height = 1864,
	.promotion = false,
	.panel_nits = true,
	.ctm_set = A(421),
	.ctm_get = A(420),
};

/*
 * J504 (MacBook Pro 14", M3): the J613 DCP image on the same T8122 DCP (the
 * J504 ADT names it), driving the 14" mini-LED panel of the J514S: 3024x1964
 * with 74 notch rows above the 3024x1890 boot framebuffer, at 60 or 120 Hz.
 * The colour matrix methods are this image's, and so is the panel level
 * block the J613 qualified (brightness in nits, 500 at most here). Its swaps
 * carry timestamps as on the other 14.7 ProMotion panels (T6030, J516C) so
 * 120 Hz presentation does not cap at 60 fps. Every panel timing and the
 * display clock are logged for the first boots. Selected by the T8122 DCP
 * and the panel node the board device tree puts under it
 * (apple,panel-j504), not by the machine.
 */
static const struct dcp_v14_board dcp_v14_board_j504 = {
	.name = "J504",
	.debugfs = "dcp-j504",
	.dcp_compatible = "apple,t8122-dcp",
	.panel = "apple,panel-j504",
	.firmware_uuid = DCP_V14_J613_FIRMWARE_UUID,
	.handoff = "apple,t8122-handoff",
	.panel_width = 3024,
	.panel_height = 1964,
	.promotion = true,
	.log_bringup = true,
	.swap_timestamps = true,
	.panel_nits = true,
	.ctm_set = A(421),
	.ctm_get = A(420),
};

/*
 * J516C (MacBook Pro 16", M3 Max): the J516S panel, 3456x2234 with 74 notch
 * rows above the 3456x2160 boot framebuffer, at 60 or 120 Hz, on the T6031
 * DCP, running this Mac's own 14.7 DCP image (the J516C ADT names it). The
 * 14.7 IOMFB interface follows the firmware version and has run unchanged on
 * the T6030 and T8122 images; this image's layouts are shown by its first
 * boots. Any other image is refused and the boot framebuffer stays. Every
 * panel timing and the display clock the firmware is told are logged: the
 * first boots on this board are read from the kernel log. The clock is the
 * T6030 rate (clk_disp0), unconfirmed on T6031.
 */
static const struct dcp_v14_board dcp_v14_board_j516c = {
	.name = "J516C",
	.debugfs = "dcp-j516c",
	.dcp_compatible = "apple,t6031-dcp",
	.machine = "apple,j516c",
	.firmware_uuid = DCP_V14_J516C_FIRMWARE_UUID,
	.handoff = "apple,t6031-handoff",
	.panel_width = 3456,
	.panel_height = 2234,
	.promotion = true,
	.log_bringup = true,
	.swap_timestamps = true,
	/*
	 * The J516S panel and this image's swap carry the level block the
	 * T6030 record uses (present byte +0x354, binary64 nits +0x35c, 500 nits
	 * at most), as the e272b67 path on this J516C presented it.
	 */
	.panel_nits = true,
	.base_edid = true,
};

/* J516M uses the T6034 handoff with the J516C 14.7 image and J516 panel. */
static const struct dcp_v14_board dcp_v14_board_j516m = {
	.name = "J516M",
	.debugfs = "dcp-j516m",
	.dcp_compatible = "apple,t6034-dcp",
	.machine = "apple,j516m",
	.soc = "apple,t6034",
	.firmware_uuid = DCP_V14_J516C_FIRMWARE_UUID,
	.handoff = "apple,t6034-handoff",
	.panel_width = 3456,
	.panel_height = 2234,
	.promotion = true,
	.log_bringup = true,
	.base_edid = true,
	/* Same pinned DCP image as J516C: zero stamps cap this panel at 60 fps. */
	.swap_timestamps = true,
	/* J516C's 14.7 image uses the bounded nits block for the J516 panel. */
	.panel_nits = true,
};

/*
 * J514C (MacBook Pro 14", M3 Max): the T6031 DCP running the J516C image
 * (the DCP image is the SoC's; its UUID is checked at probe), in the J514S
 * chassis, so the 3024x1964 J514 panel with 74 notch rows, as on the J504.
 * The board file names the J514S panel values, not yet read from a J514C.
 * Every panel timing and the display clock are logged.
 */
static const struct dcp_v14_board dcp_v14_board_j514c = {
	.name = "J514C",
	.debugfs = "dcp-j514c",
	.dcp_compatible = "apple,t6031-dcp",
	.machine = "apple,j514c",
	.firmware_uuid = DCP_V14_J516C_FIRMWARE_UUID,
	.handoff = "apple,t6031-handoff",
	.panel_width = 3024,
	.panel_height = 1964,
	.promotion = true,
	.log_bringup = true,
	.base_edid = true,
	/* The J516C image, as on the J514M: same stamps and nits block. */
	.swap_timestamps = true,
	.panel_nits = true,
};

/* J514M's 14.7 DCP image and J514 panel; the root SoC is required too. */
static const struct dcp_v14_board dcp_v14_board_j514m = {
	.name = "J514M",
	.debugfs = "dcp-j514m",
	.dcp_compatible = "apple,t6034-dcp",
	.machine = "apple,j514m",
	.soc = "apple,t6034",
	.firmware_uuid = DCP_V14_J516C_FIRMWARE_UUID,
	.handoff = "apple,t6034-handoff",
	.panel_width = 3024,
	.panel_height = 1964,
	.promotion = true,
	.log_bringup = true,
	.base_edid = true,
	/* Same pinned DCP image as J516C: zero stamps cap this panel at 60 fps. */
	.swap_timestamps = true,
	/* J516C's 14.7 image uses the bounded nits block for the J514 panel too. */
	.panel_nits = true,
};

static const struct dcp_v14_board *const dcp_v14_boards[] = {
	&dcp_v14_board_t6030,
	&dcp_v14_board_j613,
	&dcp_v14_board_j615,
	&dcp_v14_board_j504,
	&dcp_v14_board_j516c,
	&dcp_v14_board_j514c,
	&dcp_v14_board_j514m,
	&dcp_v14_board_j516m,
};

struct dcp_v14_property {
	u32 service;
	char key[64];
	u64 value;
};

struct dcp_v14_raw {
	u32 service;
	char key[64];
	void *data;
	u32 size;
	/*
	 * External: the mode catalog generation when the transfer that
	 * published it started. A reconnect does not remove a stored
	 * property; this tells which attachment it describes.
	 */
	u64 generation;
};

struct dcp_v14_buffer {
	void *cpu;
	dma_addr_t iova;
	phys_addr_t phys;
	size_t size;
	bool retired;
	bool piodma_mapped;
};

struct apple_dcp_v14 {
	struct device *dev;
	/* The internal panel's board; NULL on an external processor. */
	const struct dcp_v14_board *board;
	/* Cleared on KMS unbind and on removal; the firmware session outlives it. */
	struct apple_dcp *dcp;
	struct apple_rtkit *rtk;
	struct dcp_v14_link link;

	/* Owns the RPC stream: start, swaps and idle callbacks. */
	struct mutex lock;
	/* The colour matrix the firmware holds matches the CRTC's. */
	bool ctm_valid;
	/* The firmware refused a matrix: none is sent until reboot. */
	bool ctm_disabled;
	u64 ctm_calls;
	/* The last firmware backlight correction notification; not a nits target. */
	u32 backlight_factor;
	u64 backlight_factor_updates;
	u32 ctm_status, ctm_get_status;
	u64 ctm_readback[9];
	struct work_struct idle_work;
	/* External: reports the display gone once the session stopped. */
	struct work_struct stopped_work;
	bool failed;
	bool started;

	/*
	 * An external processor: no panel. Its modes come from the
	 * TimingElements the firmware publishes for the attached display,
	 * and the kernel sets the mode (A411) and the power state (A472).
	 */
	bool external;
	/*
	 * External, T6031 (J516C 14.7 image): timings list no ColorModes, and
	 * take theirs from the published ColorElements. The mode catalog so
	 * depends on both, and is rebuilt when either changes.
	 */
	bool shared_colors;
	/*
	 * A ColorElements change left the timings without a mode, and the
	 * display was reported withdrawn then: the TimingElements removal
	 * that follows on an unplug does not report it again.
	 */
	bool colors_withdrew;
	/* External: start signal and first client open done. */
	bool opened;
	/* External: the display is powered (A472) in the mode last set. */
	bool powered;
	/*
	 * External: the mode last set (A411 then A472(1)) runs, from a
	 * description not changed since, with these ids; and swaps with a
	 * framebuffer completed since it was set.
	 */
	bool mode_live;
	u32 mode_timing, mode_color;
	u64 mode_swaps;
	/*
	 * Internal: the panel has the locked 60 Hz mode beside the
	 * variable-refresh one, and swaps carry timing words unless the
	 * locked mode is set.
	 */
	bool locked_mode, timed;
	/* External: catalog generation when a chunked property started. */
	u64 chunk_generation;
	/* External: the parts of the display's description published now. */
	unsigned int described;
	u64 description_generation;
	wait_queue_head_t described_wait;

	/* Boot framebuffer and native panel timing (notch rows included). */
	u32 stride;
	u32 fb_width, fb_height;
	u32 panel_width, panel_height;
	/* The panel's notch rows (apple,notch-height), hidden or not. */
	u32 notch_rows;
	u64 clock_rate;

	struct dcp_v14_property properties[DCP_V14_MAX_PROPERTIES];
	u32 property_count;
	struct dcp_v14_raw raw[DCP_V14_MAX_RAW];
	u32 raw_count, raw_bytes;
	void *chunk;
	u32 chunk_size, chunk_offset;
	u64 analytics;

	struct dcp_v14_buffer buffers[DCP_V14_MAX_BUFFERS];
	u32 buffer_count;
	u64 buffer_bytes;
	struct platform_device *piodma;
	struct iommu_domain *piodma_domain;

	/* Scanned out until the next swap completes. */
	struct drm_framebuffer *active_fb;
	u64 swaps;
	u64 swap_ns_max;

	/* Immutable probe admission: only the J514S/J516S/J516C internal panel. */
	bool panel_nits;
	/* Copy of the last accepted surface; active_fb pins its DMA under lock. */
	u8 shown_surface[DCP_V14_SURFACE_SIZE];
	u64 shown_iova;
	u32 shown_width, shown_height, shown_dst_y;
	struct delayed_work backlight_work;
	/* Serializes gate transitions with queue admission. */
	spinlock_t bl_gate_lock;
	enum dcp_v14_bl_gate bl_gate;
	u32 nits_sent;
	u64 nits_presents, brightness_presents, nits_refused;

	/*
	 * Experimental (split_modeset): one display driven by two external
	 * pipes, as macOS 14 does for modes above one pipe's pixel rate.
	 * MAIN owns the link and the connector; HELPER drives the right half.
	 * split_peer is set on both while the split is live (under MAIN's lock,
	 * then HELPER's).
	 */
	enum { DCP_V14_SPLIT_NONE, DCP_V14_SPLIT_MAIN, DCP_V14_SPLIT_HELPER } split_role;
	struct apple_dcp_v14 *split_peer, *ready_peer;
	/* Reservation outlives helper boot and is released by disconnect_work. */
	struct apple_dcp *reserved_helper;
	struct iommu_domain *split_domain;
	struct drm_device *split_drm;
	struct work_struct split_wake_work, split_disconnect_work;
	bool split_closing, split_latched_off, split_disabled, split_power_uncertain;
	struct dcp_v14_split_role tiling;
	bool split_dsc, split_relay_enabled;
	struct work_struct split_work, split_normal_work;
	int split_helper_ret;
	int split_relay_ret;
	bool split_blocked, split_notify, split_off_aborted;
	bool split_keep_single; /* split_peer_lock */
	u64 split_generation, stopped_generation;
	int stop_result;
	struct list_head stop_waiters;
	u32 split_color, split_timing;	/* the +10000 IDs */
	u8 split_dsc_caps[0x20];	/* A364 reply -> A365 */
	u8 split_dsc_bpp[8];		/* A367 reply -> A368 (first 4 bytes) */
	u8 split_dsc_slice[12];		/* A369 reply -> A370 */

	/* Candidates with uncertain DMA, transferred to the blocked pipe at stop. */
	struct drm_framebuffer *split_stale[DCP_V14_SPLIT_FB_STASH];
	unsigned int split_nstale;
	/* MAIN, while leaving the split: HELPER's power-down runs alongside MAIN's. */
	struct work_struct split_off_work;
	u32 split_off_seq;
	int split_off_ret;
	bool split_off_after_main;	/* HELPER waits until MAIN's A472(0) is pending */
};

/* split_modeset: the tiling tables of both pipes are read by either callback path. */
static DEFINE_SPINLOCK(dcp_v14_split_table_lock);

static bool split_modeset;
module_param(split_modeset, bool, 0644);
MODULE_PARM_DESC(split_modeset, "Enable paired T6031 external modesets (requires split_alloc)");

bool iomfb_v14_7_split_modeset_enabled(void)
{
	return READ_ONCE(split_modeset);
}

static int split_mode_plan(struct apple_dcp *dcp, const struct drm_display_mode *mode,
			   u64 *generation, u64 *attachment);
enum split_stop_reason { SPLIT_POWER_OFF, SPLIT_FAILED, SPLIT_DEMOTE };
static int split_stop(struct apple_dcp *dcp, enum split_stop_reason reason, u64 generation);
static void iomfb_v14_7_split_withdraw(struct apple_dcp *dcp);
static void split_description_ready(struct apple_dcp *dcp);
static bool split_device_stopped(struct apple_dcp *dcp);
static void dcp_v14_split_init(struct apple_dcp_v14 *v14);
static void dcp_v14_split_unbind(struct apple_dcp *dcp);
static struct apple_dcp_v14 *dcp_v14_split_peer(struct apple_dcp_v14 *v14)
{
	guard(spinlock_irqsave)(&dcp_v14_split_table_lock);
	return v14->split_peer;
}

/*
 * The panel's DCP session; one per boot, RTKit is never started twice. The
 * manual external start waits for it, as the PMP runs once the panel's
 * request is acknowledged.
 */
static bool dcp_v14_panel_session;

static int dcp_v14_callback(void *cookie, u32 tag, const void *input, u32 in_size,
			    void *output, u32 out_size);

static void dcp_v14_backlight_work(struct work_struct *work);

/* The internal panel of a board admitted to the bounded swap level path. */
static bool dcp_v14_board_nits(const struct apple_dcp_v14 *v14)
{
	return !v14->external && v14->panel_nits && v14->board && v14->board->panel_nits;
}

bool iomfb_v14_7_panel_nits(struct apple_dcp *dcp)
{
	return dcp_is_v14_7_panel(dcp) && dcp->v14 && dcp_v14_board_nits(dcp->v14);
}

static enum dcp_v14_bl_gate dcp_v14_bl_gate_get(struct apple_dcp_v14 *v14)
{
	enum dcp_v14_bl_gate gate;
	unsigned long flags;

	spin_lock_irqsave(&v14->bl_gate_lock, flags);
	gate = v14->bl_gate;
	spin_unlock_irqrestore(&v14->bl_gate_lock, flags);
	return gate;
}

/* Queues a brightness-only present, unless the gate is shut. */
static void dcp_v14_bl_queue(struct apple_dcp_v14 *v14, unsigned long delay)
{
	unsigned long flags;

	spin_lock_irqsave(&v14->bl_gate_lock, flags);
	if (dcp_v14_bl_may_queue(v14->bl_gate))
		mod_delayed_work(system_dfl_wq, &v14->backlight_work, delay);
	spin_unlock_irqrestore(&v14->bl_gate_lock, flags);
}

/*
 * Shuts the gate, until resume or (@for_good, unbind and remove) for good,
 * then drains the work. The RPC lock waits for a running present; the
 * gate lock excludes late queueing. Cancellation runs outside the RPC lock.
 */
static void dcp_v14_bl_shut(struct apple_dcp_v14 *v14, bool for_good)
{
	unsigned long flags;

	mutex_lock(&v14->lock);
	spin_lock_irqsave(&v14->bl_gate_lock, flags);
	v14->bl_gate = for_good ? DCP_V14_BL_CLOSED : dcp_v14_bl_gate_suspend(v14->bl_gate);
	spin_unlock_irqrestore(&v14->bl_gate_lock, flags);
	mutex_unlock(&v14->lock);
	cancel_delayed_work_sync(&v14->backlight_work);
}

/* The class device may be platform devres, outside the component bind group. */
static void dcp_v14_stop_backlight(struct apple_dcp_v14 *v14)
{
	struct apple_dcp *dcp = READ_ONCE(v14->dcp);

	if (dcp)
		WRITE_ONCE(dcp->quiescing, true);
	dcp_v14_bl_shut(v14, true);
	if (!dcp)
		return;
	dcp_backlight_stop(dcp);
	cancel_work_sync(&dcp->bl_register_wq);
	cancel_work_sync(&dcp->bl_update_wq);
	/* Never hold this mutex while waiting for its registration worker. */
	guard(mutex)(&dcp->bl_register_mutex);
	if (dcp->brightness.bl_dev) {
		devm_backlight_device_unregister(dcp->dev, dcp->brightness.bl_dev);
		dcp->brightness.bl_dev = NULL;
	}
}

/* The policy's kick (dcp_backlight.c): only queues; the RPC runs in the work. */
static void dcp_v14_backlight_kick(struct apple_dcp *dcp)
{
	if (iomfb_v14_7_panel_nits(dcp) && !READ_ONCE(dcp->quiescing))
		dcp_v14_bl_queue(dcp->v14, 0);
}

/*
 * The panel's level policy, set up once the panel runs: at most 500 nits
 * (less if the panel's DT record says so), and no fades. No boot loader
 * level is known, so none is presented until userspace sets one; until
 * then the backlight reports DCP_V14_NITS_DEFAULT as its requested level
 * and no actual level (dcp_backlight.c). dcp_backlight_configure()
 * registers the device from bl_register_wq.
 */
static void dcp_v14_configure_backlight(struct apple_dcp *dcp)
{
	struct apple_dcp_v14 *v14 = dcp->v14;
	u32 maximum = DCP_V14_NITS_MAX;
	int ret;

	if (!iomfb_v14_7_panel_nits(dcp) || READ_ONCE(dcp->quiescing) ||
	    !v14->started || dcp_backlight_active(dcp) ||
	    !dcp_has_panel(dcp) || !dcp->crtc)
		return;
	/* A described panel maximum may only lower the wire bound. */
	if (dcp->brightness.maximum)
		maximum = min(maximum, dcp->brightness.maximum);
	ret = dcp_backlight_configure(dcp, maximum, false, 0, true,
				      min_t(u32, maximum, DCP_V14_NITS_DEFAULT),
				      dcp_v14_backlight_kick);
	if (ret && ret != -EBUSY)
		dev_err_once(dcp->dev, "%s backlight unavailable: %d\n", v14->board->name, ret);
}

void iomfb_v14_7_backlight_suspend(struct apple_dcp *dcp)
{
	if (iomfb_v14_7_panel_nits(dcp))
		dcp_v14_bl_shut(dcp->v14, false);
}

/* Pending levels ride the next normal CRTC restore present after admission opens. */
void iomfb_v14_7_backlight_resume(struct apple_dcp *dcp)
{
	struct apple_dcp_v14 *v14 = dcp->v14;
	unsigned long flags;

	if (!iomfb_v14_7_panel_nits(dcp))
		return;
	mutex_lock(&v14->lock);
	spin_lock_irqsave(&v14->bl_gate_lock, flags);
	v14->bl_gate = dcp_v14_bl_gate_resume(v14->bl_gate);
	spin_unlock_irqrestore(&v14->bl_gate_lock, flags);
	mutex_unlock(&v14->lock);
}

/*
 * An external session stopped on a link error, not a crash: its display is
 * gone until reboot. Report that as the crash path does, from process
 * context, so that userspace stops driving the output.
 */
static void dcp_v14_external_stopped(struct apple_dcp_v14 *v14)
{
	if (v14->external)
		schedule_work(&v14->stopped_work);
}

static void dcp_v14_stopped_work(struct work_struct *work)
{
	struct apple_dcp_v14 *v14 = container_of(work, struct apple_dcp_v14, stopped_work);
	struct apple_dcp *dcp = READ_ONCE(v14->dcp);
	struct apple_connector *connector;

	if (!dcp || READ_ONCE(dcp->external_detached))
		return;
	if (split_device_stopped(dcp))
		return;
	connector = READ_ONCE(dcp->connector);
	dev_err(v14->dev, "external display session stopped: its display is reported disconnected\n");
	dcp_mode_invalidate(&dcp->mode_state);
	if (connector) {
		WRITE_ONCE(connector->connected, false);
		apple_connector_edid_set_live(connector, false);
		dcp_queue_hotplug(connector);
	}
}

/* Called with the lock held, or from a callback. */
static int dcp_v14_call_guarded(struct apple_dcp_v14 *v14, u32 tag, const void *in, u32 in_size,
			void *out, u32 out_size, u32 completion,
			dcp_v14_admit_fn admit, void *admit_cookie)
{
	bool vetoed;
	int ret;

	KUNIT_STATIC_STUB_REDIRECT(dcp_v14_call_guarded, v14, tag, in, in_size,
				   out, out_size, completion, admit, admit_cookie);
	if (v14->failed)
		return -EIO;
	dev_dbg(v14->dev, "call %#x in %u out %u\n", tag, in_size, out_size);
	ret = dcp_v14_link_call_guarded(&v14->link, tag, in, in_size, out, out_size, completion,
				dcp_v14_callback, v14, admit, admit_cookie, &vetoed);
	if (ret && !vetoed) {
		v14->failed = true;
		dev_err(v14->dev, "DCP call %#x failed: %d; recovery requires a reboot\n",
			tag, ret);
		dcp_v14_external_stopped(v14);
	}
	return ret;
}

static int dcp_v14_call(struct apple_dcp_v14 *v14, u32 tag, const void *in, u32 in_size,
			void *out, u32 out_size, u32 completion)
{
	return dcp_v14_call_guarded(v14, tag, in, in_size, out, out_size,
				    completion, NULL, NULL);
}

/* A call with an optional u32 input of 1 and an optional u32 result to check. */
static int dcp_v14_simple_call(struct apple_dcp_v14 *v14, u32 tag, bool input, bool reply,
			       bool expected)
{
	__le32 one = cpu_to_le32(1), result = 0;
	int ret;

	ret = dcp_v14_call(v14, tag, input ? &one : NULL, input ? 4 : 0,
			   reply ? &result : NULL, reply ? 4 : 0, 0);
	if (!ret && reply && le32_to_cpu(result) != expected)
		return -EPROTO;
	return ret;
}

static struct dcp_v14_property *dcp_v14_property(struct apple_dcp_v14 *v14, u32 service,
						 const u8 *key, bool create)
{
	struct dcp_v14_property *p;
	u32 i;

	if (!memchr(key, 0, 64))
		return ERR_PTR(-EINVAL);
	for (i = 0; i < v14->property_count; i++) {
		p = &v14->properties[i];
		if (p->service == service && !strcmp(p->key, key))
			return p;
	}
	if (!create)
		return NULL;
	if (v14->property_count == DCP_V14_MAX_PROPERTIES)
		return ERR_PTR(-ENOSPC);
	p = &v14->properties[v14->property_count++];
	p->service = service;
	strscpy(p->key, key, sizeof(p->key));
	return p;
}

static u32 dcp_v14_raw_limit(const struct apple_dcp_v14 *v14)
{
	return v14->external ? DCP_V14_EXT_MAX_RAW_SIZE : DCP_V14_MAX_RAW_SIZE;
}

static u32 dcp_v14_raw_total(const struct apple_dcp_v14 *v14)
{
	return v14->external ? DCP_V14_EXT_MAX_RAW_BYTES : DCP_V14_MAX_RAW_BYTES;
}

static int dcp_v14_raw_property(struct apple_dcp_v14 *v14, u32 service, const u8 *key,
				const void *data, u32 size, u64 generation)
{
	u32 i, old_size = 0;
	void *copy;

	if (!memchr(key, 0, 64) || size > dcp_v14_raw_limit(v14))
		return -EINVAL;
	for (i = 0; i < v14->raw_count; i++)
		if (v14->raw[i].service == service && !strcmp(v14->raw[i].key, key))
			break;
	if (i == DCP_V14_MAX_RAW)
		return -ENOSPC;
	if (i < v14->raw_count)
		old_size = v14->raw[i].size;
	if (v14->raw_bytes - old_size + size > dcp_v14_raw_total(v14))
		return -ENOSPC;
	copy = kvmemdup(data, size ?: 1, GFP_KERNEL);
	if (!copy)
		return -ENOMEM;
	if (i == v14->raw_count)
		v14->raw_count++;
	kvfree(v14->raw[i].data);
	v14->raw[i].service = service;
	strscpy(v14->raw[i].key, key, sizeof(v14->raw[i].key));
	v14->raw[i].data = copy;
	v14->raw[i].size = size;
	v14->raw[i].generation = generation;
	v14->raw_bytes += size - old_size;
	return 0;
}

/* The firmware's allocate-buffer callback wants a physically contiguous buffer. */
static int dcp_v14_alloc(struct apple_dcp_v14 *v14, u64 request, u32 *id)
{
	struct dcp_v14_buffer *buf;
	struct sg_table table;
	dma_addr_t iova;
	size_t size;
	void *cpu;
	int ret;

	if (!request || request > DCP_V14_MAX_BUFFER)
		return -EINVAL;
	size = ALIGN(request, SZ_16K);
	if (v14->buffer_count == DCP_V14_MAX_BUFFERS ||
	    v14->buffer_bytes + size > DCP_V14_MAX_BUFFER_BYTES)
		return -ENOSPC;
	/*
	 * Contiguous memory comes from the CMA area first and from the page
	 * allocator when that is in use: the CMA miss is not a failure.
	 */
	cpu = dma_alloc_attrs(v14->dev, size, &iova, GFP_KERNEL | __GFP_NOWARN,
			      DMA_ATTR_FORCE_CONTIGUOUS);
	if (!cpu) {
		dev_err(v14->dev, "no contiguous memory for a %zu byte DCP buffer\n", size);
		return -ENOMEM;
	}
	ret = dma_get_sgtable_attrs(v14->dev, &table, cpu, iova, size,
				    DMA_ATTR_FORCE_CONTIGUOUS);
	if (ret)
		goto free;
	if (table.orig_nents != 1 || table.sgl->length < size) {
		sg_free_table(&table);
		ret = -ERANGE;
		goto free;
	}
	buf = &v14->buffers[v14->buffer_count];
	buf->phys = sg_phys(table.sgl);
	sg_free_table(&table);
	memset(cpu, 0, size);
	dma_wmb();
	buf->cpu = cpu;
	buf->iova = iova;
	buf->size = size;
	v14->buffer_bytes += size;
	/* The firmware takes id 0 as a failure. */
	*id = ++v14->buffer_count;
	dev_info(v14->dev, "DCP buffer %u: %zu bytes at %pad\n", *id, size, &iova);
	return 0;
free:
	dma_free_attrs(v14->dev, size, cpu, iova, DMA_ATTR_FORCE_CONTIGUOUS);
	return ret;
}

/* Maps a firmware buffer at the same address for the PIODMA stream. */
static int dcp_v14_map_piodma(struct apple_dcp_v14 *v14, u32 id)
{
	struct dcp_v14_buffer *buf = &v14->buffers[id - 1];
	struct device_node *node;
	size_t offset;
	u32 marker;
	int ret;

	if (buf->retired)
		return -EINVAL;
	if (buf->piodma_mapped)
		return 0;
	if (!v14->piodma) {
		/* The display gate adds an external pipe's piodma with its DART. */
		node = of_get_child_by_name(v14->dev->of_node, "piodma");
		if (!node || !of_device_is_available(node) ||
		    (!v14->external && !v14->board) ||
		    of_property_read_u32(node, v14->external ? "apple,t6030-dispext-handoff" :
						 v14->board->handoff, &marker) || marker != 1) {
			of_node_put(node);
			return -ENODEV;
		}
		v14->piodma = of_platform_device_create(node, NULL, v14->dev);
		if (!v14->piodma) {
			of_node_put(node);
			return -ENOMEM;
		}
		ret = dma_set_mask_and_coherent(&v14->piodma->dev, DMA_BIT_MASK(42));
		if (!ret)
			ret = of_dma_configure(&v14->piodma->dev, node, true);
		of_node_put(node);
		/* Never destroy a device attached to a locked DART stream. */
		if (ret)
			return ret;
		v14->piodma_domain = iommu_get_domain_for_dev(&v14->piodma->dev);
	}
	if (IS_ERR_OR_NULL(v14->piodma_domain))
		return -EIO;
	ret = iommu_map(v14->piodma_domain, buf->iova, buf->phys, buf->size,
			IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
	if (ret)
		return ret;
	for (offset = 0; offset < buf->size; offset += SZ_16K)
		if (iommu_iova_to_phys(v14->piodma_domain, buf->iova + offset) !=
		    buf->phys + offset)
			return -EIO;
	buf->piodma_mapped = true;
	dev_info(v14->dev, "PIODMA mapped DCP buffer %u: %zu bytes at %pad\n",
		 id, buf->size, &buf->iova);
	return 0;
}

/* Parts of an external display's description, as the firmware publishes it. */
#define DCP_V14_DESC_TIMING	BIT(0)
#define DCP_V14_DESC_COLOR	BIT(1)
#define DCP_V14_DESC_ATTRS	BIT(2)
#define DCP_V14_DESC_ALL	(DCP_V14_DESC_TIMING | DCP_V14_DESC_COLOR | DCP_V14_DESC_ATTRS)
/* How long a mode set waits for a description being (re)published. */
#define DCP_V14_DESC_TIMEOUT_MS	3000
/* A withdrawn description that is not back by then gets its link redone. */
#define DCP_V14_DESC_RELINK_MS	2000
/* An external display's timings start this soon after it is powered on. */
#define DCP_V14_NORMAL_MODE_MS	500

/* An external processor's default stride; no framebuffer is allocated for it. */
#define DCP_V14_EXT_STRIDE	(1920 * 4)
/* The display clock of every T6030 external pipe, unless the DT names one. */
#define DCP_V14_EXT_CLOCK	935000000ULL

/* Removes a raw property of service 0. */
static void dcp_v14_raw_remove(struct apple_dcp_v14 *v14, const char *key)
{
	u32 i;

	for (i = 0; i < v14->raw_count; i++) {
		if (v14->raw[i].service || strcmp(v14->raw[i].key, key))
			continue;
		v14->raw_bytes -= v14->raw[i].size;
		kvfree(v14->raw[i].data);
		v14->raw[i] = v14->raw[--v14->raw_count];
		memset(&v14->raw[v14->raw_count], 0, sizeof(v14->raw[0]));
		return;
	}
}

/* A call whose u32 answer is informational only. */
static int dcp_v14_query(struct apple_dcp_v14 *v14, u32 tag)
{
	__le32 result = 0;
	int ret;

	ret = dcp_v14_call(v14, tag, NULL, 0, &result, sizeof(result), 0);
	if (!ret)
		dev_dbg(v14->dev, "call %#x answered %u\n", tag, le32_to_cpu(result));
	return ret;
}

/*
 * The attached display came or went, as the firmware's display description
 * shows it. Mirrors the hotplug callback of the M1/M2 firmware.
 */
void dcp_v14_external_hotplug(struct apple_dcp *dcp, bool connected)
{
	struct apple_connector *connector = READ_ONCE(dcp->connector);
	unsigned int action;

	if (READ_ONCE(dcp->external_detached))
		return;

	/*
	 * Powering a Type-C CRTC off releases the link, and the firmware then
	 * withdraws the display. The cable is still in: keep the connector
	 * as it is and let the next power-on bring the link back.
	 */
	if (!connected && READ_ONCE(dcp->typec_crtc_off) &&
	    READ_ONCE(dcp->typec_cable_connected)) {
		dcp_mode_invalidate(&dcp->mode_state);
		return;
	}
	/* A description that outlives its cable is stale. */
	if (connected && dcp_is_typec_output(dcp) && !READ_ONCE(dcp->typec_cable_connected))
		return;
	/* Described again: a connector kept connected meanwhile is current. */
	if (connected) {
		split_description_ready(dcp);
		atomic_set(&dcp->external_held, 0);
	}
	if (connected && dcp_is_typec_output(dcp))
		complete_all(&dcp->typec_iomfb_hpd_ready);
	if (!connected)
		WRITE_ONCE(dcp->ext_backlight, false);
	if (!connector)
		return;
	apple_connector_edid_set_live(connector, connected);
	action = dcp_mode_hotplug(&dcp->mode_state, connected, &connector->connected);
	if (connected && !READ_ONCE(dcp->mode_state.valid) &&
	    !READ_ONCE(dcp->mode_state.changing))
		action |= DCP_HOTPLUG_NOTIFY;
	if (!dcp->crtc)
		action &= ~DCP_HOTPLUG_VBLANK;
	dcp_handle_hotplug_actions(dcp, action);
}

/*
 * The firmware withdrew the description of a connected display whose port
 * still has HPD (@hdmi_hpd for the fixed HDMI output), and a retry is queued
 * that redoes the link if the description does not come back. Reporting the
 * connector disconnected until it is back lets a compositor that found it
 * connected a moment before read it back with no modes and no EDID, keep
 * that empty output once the display is back, or drop the output and add it
 * again. Keep it connected with the modes and EDID it has, until the
 * description is back or the retry finds it is not
 * (iomfb_v14_7_external_release()). A mode set meanwhile waits for the
 * description (dcp_v14_external_settle()).
 *
 * On a direct Type-C route the firmware can do this shortly after an attach.
 * Only the first withdrawal of a Type-C connection is held; later ones
 * disconnect, so a display that keeps being withdrawn is reported as it was
 * before. On the fixed HDMI output it can do this after every connect and
 * every mode set, so each withdrawal with HPD high is held. The queued retry
 * bounds that: with no retry left, a withdrawal disconnects as before.
 */
static bool dcp_v14_external_hold(struct apple_dcp *dcp, bool hdmi_hpd)
{
	struct apple_connector *connector = READ_ONCE(dcp->connector);
	u64 connection = READ_ONCE(dcp->typec_generation) + 1;
	bool typec = dcp_is_typec_output(dcp);
	unsigned int action;

	if (!dcp->external_native || READ_ONCE(dcp->external_detached) ||
	    !connector || !READ_ONCE(connector->connected) ||
	    !delayed_work_pending(&dcp->external_retry_wq))
		return false;
	if (typec) {
		if (dcp_is_usb4_output(dcp) || !READ_ONCE(dcp->typec_cable_connected) ||
		    READ_ONCE(dcp->typec_crtc_off) ||
		    READ_ONCE(dcp->external_held_connection) == connection)
			return false;
		WRITE_ONCE(dcp->external_held_connection, connection);
	} else if (!hdmi_hpd) {
		return false;
	}
	atomic_set(&dcp->external_held, 1);
	action = dcp_mode_withdraw(&dcp->mode_state);
	if (!dcp->crtc)
		action &= ~DCP_HOTPLUG_VBLANK;
	dcp_handle_hotplug_actions(dcp, action);
	dev_info(dcp->dev, "display withdrawn on %s with HPD: kept connected until it is described again\n",
		 typec ? "a Type-C route" : "the HDMI port");
	return true;
}

/*
 * The firmware withdrew the timings of the attached display. An HPD bounce
 * withdraws the description, as can a connect or a mode set on the HDMI
 * port, and the firmware describes the display again once its link is back.
 * If that does not happen while the port still holds the display, redo the
 * link.
 */
void iomfb_v14_7_external_withdrawn(struct apple_dcp *dcp)
{
	bool hdmi_hpd;

	KUNIT_STATIC_STUB_REDIRECT(iomfb_v14_7_external_withdrawn, dcp);
	hdmi_hpd = dcp_hdmi_port_attached(dcp);

	if ((READ_ONCE(dcp->typec_cable_connected) && !READ_ONCE(dcp->typec_crtc_off)) ||
	    hdmi_hpd)
		dcp_external_retry(dcp, "display withdrawn while its port has HPD",
				   0, DCP_V14_DESC_RELINK_MS);
	if (!dcp_v14_external_hold(dcp, hdmi_hpd)) {
		if (!(READ_ONCE(dcp->typec_crtc_off) && READ_ONCE(dcp->typec_cable_connected)))
			iomfb_v14_7_split_withdraw(dcp);
		dcp_v14_external_hotplug(dcp, false);
	}
}

/*
 * The retry found the display of a connector kept connected by
 * dcp_v14_external_hold() not described again: report it disconnected.
 * Returns whether it did.
 */
bool iomfb_v14_7_external_release(struct apple_dcp *dcp)
{
	struct apple_connector *connector = READ_ONCE(dcp->connector);

	if (!atomic_xchg(&dcp->external_held, 0))
		return false;
	iomfb_v14_7_split_withdraw(dcp);
	if (!connector || !READ_ONCE(connector->connected))
		return false;
	dev_info(dcp->dev, "display not described again: reporting it disconnected\n");
	dcp_v14_external_hotplug(dcp, false);
	return true;
}

/* The published raw property @key of service 0, or NULL. */
static struct dcp_v14_raw *dcp_v14_raw_find(struct apple_dcp_v14 *v14, const char *key)
{
	u32 i;

	for (i = 0; i < v14->raw_count; i++)
		if (!v14->raw[i].service && !strcmp(v14->raw[i].key, key))
			return &v14->raw[i];
	return NULL;
}

/*
 * Builds the mode catalog from the published TimingElements and, where the
 * timings take their colors from there (shared_colors), the ColorElements
 * published now. -ENODATA without timings. -ESTALE if either was published
 * by a transfer begun before @generation's attachment: a reconnect keeps
 * them stored until the firmware replaces or removes them, and a catalog
 * for this attachment must not take the timings or colors of another.
 */
static int dcp_v14_external_catalog(struct apple_dcp_v14 *v14, struct apple_dcp *dcp,
				    u64 generation)
{
	struct dcp_v14_raw *timings = dcp_v14_raw_find(v14, "TimingElements");
	struct dcp_v14_raw *colors;
	struct dcp_parse_ctx ctx;
	int ret;

	if (!timings)
		return -ENODATA;
	colors = v14->shared_colors ? dcp_v14_raw_find(v14, "ColorElements") : NULL;
	if (timings->generation != generation ||
	    (colors && colors->generation != generation))
		return -ESTALE;
	ret = parse(timings->data, timings->size, &ctx);
	if (ret)
		return ret;
	ctx.dcp = dcp;
	ctx.shared_colors_policy = v14->shared_colors;
	if (colors && colors->size) {
		ctx.shared_colors = colors->data;
		ctx.shared_colors_len = colors->size;
	}
	return dcp_modes_replace(dcp, &ctx, generation);
}

/*
 * A display description the firmware published (or removed, @removed) on an
 * external processor: the timings and color modes of the attached display
 * (from its EDID), its attributes, and the link transport. @generation is
 * the mode catalog generation when the transfer started.
 */
static void dcp_v14_external_published(struct apple_dcp_v14 *v14, const char *key,
				       u64 generation, bool removed)
{
	struct apple_dcp *dcp = READ_ONCE(v14->dcp);
	struct apple_connector *connector;
	struct dcp_v14_raw *raw = NULL;
	struct dcp_parse_ctx ctx;
	unsigned int part = 0;
	u32 i;
	int ret;

	if (!strcmp(key, "TimingElements"))
		part = DCP_V14_DESC_TIMING;
	else if (!strcmp(key, "ColorElements"))
		part = DCP_V14_DESC_COLOR;
	else if (!strcmp(key, "DisplayAttributes"))
		part = DCP_V14_DESC_ATTRS;
	else if (strcmp(key, "Transport"))
		return;
	for (i = 0; i < v14->raw_count && !removed; i++)
		if (!v14->raw[i].service && !strcmp(v14->raw[i].key, key))
			raw = &v14->raw[i];
	if (!removed && !raw)
		return;
	WRITE_ONCE(v14->description_generation, v14->description_generation + 1);
	/* The timings count once they parse; see below. */
	if (removed)
		v14->described &= ~part;
	else if (part != DCP_V14_DESC_TIMING)
		v14->described |= part;
	/* Mode ids refer to the timings and colors described when it was set. */
	if (part == DCP_V14_DESC_TIMING || part == DCP_V14_DESC_COLOR) {
		if (v14->mode_live && v14->split_role == DCP_V14_SPLIT_HELPER) {
			struct apple_dcp_v14 *m = dcp_v14_split_peer(v14);

			/* Clearing this binding requires the HELPER lock we hold. */
			if (m && m->dcp && !READ_ONCE(m->split_closing)) {
				dcp_mode_invalidate(&m->dcp->mode_state);
				dcp_external_retry(m->dcp, "split helper description changed",
						   0, 500);
			}
		}
		v14->mode_live = false;
	}
	/* A mode set waits for the whole description; see external_settle(). */
	wake_up_all(&v14->described_wait);
	if (!dcp)
		return;
	dev_info(dcp->dev, "display %s %s, %u bytes\n", key, removed ? "withdrawn" : "published",
		 raw ? raw->size : 0);
	/* DRM unbound the pipe: its connector and the users of its modes are gone. */
	if (READ_ONCE(dcp->external_detached))
		return;

	/* The connector's debugfs keeps a copy. */
	connector = READ_ONCE(dcp->connector);
	if (raw && raw->size && connector) {
		struct dcp_chunks chunks = {
			.length = raw->size,
			.data = kmemdup(raw->data, raw->size, GFP_KERNEL),
		};

		if (chunks.data)
			dcp_connector_update_dict(connector, key, &chunks);
	}

	if (!strcmp(key, "TimingElements") && removed) {
		if (!v14->colors_withdrew)
			iomfb_v14_7_external_withdrawn(dcp);
		v14->colors_withdrew = false;
	} else if (!strcmp(key, "TimingElements") ||
		   (part == DCP_V14_DESC_COLOR && v14->shared_colors &&
		    dcp_v14_raw_find(v14, "TimingElements"))) {
		/*
		 * With shared colors the catalog depends on the timings and the
		 * colors both, published in either order: rebuild it on either.
		 * A removal has no transfer; it applies to the current attachment.
		 */
		if (removed)
			generation = dcp_modes_transfer_begin(dcp);
		ret = dcp_v14_external_catalog(v14, dcp, generation);
		if (ret == -ESTALE)
			return;
		if (v14->shared_colors &&
		    ((ret == -ENODATA &&
		      (part == DCP_V14_DESC_COLOR ||
		       (v14->described & DCP_V14_DESC_TIMING))) ||
		     (ret && ret != -ENOMEM && part == DCP_V14_DESC_COLOR))) {
			/*
			 * The replaced property no longer offers a usable pair.
			 */
			dev_warn(dcp->dev,
				 "display description leaves no usable timing: %d\n", ret);
			if (dcp_modes_withdraw(dcp, generation))
				return;
			v14->described &= ~DCP_V14_DESC_TIMING;
			wake_up_all(&v14->described_wait);
			if (!v14->colors_withdrew)
				iomfb_v14_7_external_withdrawn(dcp);
			v14->colors_withdrew = true;
			return;
		}
		if (ret) {
			dev_warn(dcp->dev, "display timings not used: %d\n", ret);
			return;
		}
		v14->colors_withdrew = false;
		if (READ_ONCE(dcp->nr_modes))
			v14->described |= DCP_V14_DESC_TIMING;
		else if (v14->shared_colors)
			v14->described &= ~DCP_V14_DESC_TIMING;
		wake_up_all(&v14->described_wait);
		dev_info(dcp->dev, "display has %u usable modes\n", READ_ONCE(dcp->nr_modes));
		dcp_v14_external_hotplug(dcp, READ_ONCE(dcp->nr_modes) > 0);
	} else if (!strcmp(key, "DisplayAttributes") && !removed) {
		ret = parse(raw->data, raw->size, &ctx);
		if (!ret) {
			ctx.dcp = dcp;
			ret = dcp_attributes_replace(dcp, &ctx, generation);
		}
		if (ret)
			dev_warn(dcp->dev, "display attributes not used: %d\n", ret);
	}
}

/*
 * Callbacks that an external processor answers differently, or sends only
 * there. -ENOENT leaves @tag to the shared handler. A display's property
 * transfer that is malformed or too large is refused with a false reply:
 * it must not end the session.
 */
static int dcp_v14_external_callback(struct apple_dcp_v14 *v14, u32 tag, const u8 *in,
				     u32 in_size, u8 *out, u32 out_size)
{
	struct dcp_v14_property *p;
	u32 count, offset, service, key_offset;
	u64 generation;
	int ret;

#define SHAPE(i, o) (in_size == (i) && out_size == (o))
	/* Will power off, and a swap the firmware made itself: nothing to retire. */
	if ((tag == D(2) && SHAPE(0, 0)) || (tag == D(591) && SHAPE(20, 0)))
		return 0;
	/* Display DART power, a bool: the DART is powered with the processor. */
	if (tag == D(574) && SHAPE(4, 4))
		return in[0] > 1 ? -EINVAL : 0;
	/* Main-display query: answered by asking the firmware. */
	if (tag == D(599) && SHAPE(0, 0))
		return dcp_v14_query(v14, A(410));
	/* Late boot: the panel's sequence; the first answer differs here. */
	if (tag == D(121) && SHAPE(0, 4)) {
		ret = dcp_v14_query(v14, A(444));
		if (!ret)
			ret = dcp_v14_simple_call(v14, A(29), false, false, false);
		if (!ret)
			ret = dcp_v14_simple_call(v14, A(466), true, false, false);
		if (!ret)
			ret = dcp_v14_simple_call(v14, A(0), true, true, true);
		if (!ret)
			ret = dcp_v14_simple_call(v14, A(463), false, true, true);
		if (!ret)
			out[0] = 1;
		return ret;
	}
	/* PMU service matching; an external display has no panel backlight. */
	if (tag == D(206) && SHAPE(0, 4)) {
		ret = dcp_v14_query(v14, A(131));
		if (!ret)
			out[0] = 1;
		return ret;
	}
	if (tag == D(207) && SHAPE(0, 4)) {
		out[0] = 1;
		return 0;
	}
	/* Chunked property transfer: start, chunk, end. */
	if (tag == D(127) && SHAPE(4, 4)) {
		count = get_unaligned_le32(in);
		ret = -EINVAL;
		/* The announced count includes one byte that is never sent. */
		if (!v14->chunk && count && count <= dcp_v14_raw_limit(v14) + 1) {
			v14->chunk_size = count - 1;
			v14->chunk_offset = 0;
			v14->chunk = kvzalloc(max_t(u32, 1, v14->chunk_size), GFP_KERNEL);
			ret = v14->chunk ? 0 : -ENOMEM;
			v14->chunk_generation = v14->dcp ?
				dcp_modes_transfer_begin(v14->dcp) : 0;
		}
		goto property_reply;
	}
	if (tag == D(128) && SHAPE(0x1008, 4)) {
		offset = get_unaligned_le32(in + 0x1000);
		count = get_unaligned_le32(in + 0x1004);
		ret = -EINVAL;
		if (v14->chunk && offset == v14->chunk_offset && count <= 4096 &&
		    offset <= v14->chunk_size && count <= v14->chunk_size - offset) {
			memcpy(v14->chunk + offset, in, count);
			v14->chunk_offset += count;
			ret = 0;
		}
		goto property_reply;
	}
	if (tag == D(129) && SHAPE(64, 4)) {
		ret = -EINVAL;
		if (v14->chunk && v14->chunk_offset == v14->chunk_size && memchr(in, 0, 64))
			ret = dcp_v14_raw_property(v14, 0, in, v14->chunk, v14->chunk_size,
						   v14->chunk_generation);
		kvfree(v14->chunk);
		v14->chunk = NULL;
		if (!ret)
			dcp_v14_external_published(v14, in, v14->chunk_generation, false);
		goto property_reply;
	}
	/* Dictionary properties, kept raw. */
	if ((tag == D(413) && SHAPE(4168, 4)) ||
	    ((tag == D(552) || tag == D(561)) && SHAPE(4164, 4)) ||
	    (tag == D(567) && SHAPE(128, 4))) {
		key_offset = tag == D(413) ? 4 : 0;
		service = key_offset ? get_unaligned_le32(in) : 0;
		if (tag != D(567) && (in[key_offset + 4160] & 1)) {
			out[0] = 1;
			return 0;
		}
		count = tag == D(567) ? strnlen(in + 64, 64) : 4096;
		generation = v14->dcp ? dcp_modes_transfer_begin(v14->dcp) : 0;
		ret = dcp_v14_raw_property(v14, service, in + key_offset, in + key_offset + 64,
					   count, generation);
		if (!ret && !service && v14->dcp)
			dcp_v14_external_published(v14, in + key_offset, generation, false);
		goto property_reply;
	}
	/* Property removal, including the display's description on unplug. */
	if (tag == D(107) && SHAPE(64, 0)) {
		if (!memchr(in, 0, 64))
			return -EINVAL;
		dcp_v14_raw_remove(v14, in);
		p = dcp_v14_property(v14, 0, in, false);
		if (IS_ERR(p))
			return PTR_ERR(p);
		if (p) {
			*p = v14->properties[--v14->property_count];
			memset(&v14->properties[v14->property_count], 0, sizeof(*p));
		}
		dcp_v14_external_published(v14, in, 0, true);
		return 0;
	}
#undef SHAPE
	return -ENOENT;

property_reply:
	if (ret) {
		dev_warn_ratelimited(v14->dev, "display property refused: %d\n", ret);
		kvfree(v14->chunk);
		v14->chunk = NULL;
	}
	/* These answer a bool: false refuses the data, not the link. */
	out[0] = !ret;
	return 0;
}

/* Runs on the thread that owns the RPC stream; the lock is held. */
/*
 * split_modeset: MAIN's firmware stored "mode set done, waiting for the
 * peer" (D116 para 10 = 2) inside MAIN's A411. Read the DSC setup MAIN
 * negotiated (nested calls: MAIN's outer slot holds the A411), then let a
 * worker give it to HELPER and set HELPER's mode while this thread keeps
 * answering MAIN's callbacks. Values are copied as macOS 14 does.
 */
static int dcp_v14_split_relay(struct apple_dcp_v14 *v14)
{
	u8 z36[0x24] = {}, z4[4] = {}, z12[12] = {};
	__le32 dsc_on = 0;
	int ret;

	ret = dcp_v14_call(v14, A(366), NULL, 0, &dsc_on, sizeof(dsc_on), 0);
	v14->split_dsc = dcp_v14_split_dsc_relay(le32_to_cpu(dsc_on));
	if (!ret && v14->split_dsc)
		ret = dcp_v14_call(v14, A(364), z36, sizeof(z36), v14->split_dsc_caps,
				   sizeof(v14->split_dsc_caps), 0);
	if (!ret && v14->split_dsc)
		ret = dcp_v14_call(v14, A(367), z4, sizeof(z4), v14->split_dsc_bpp,
				   sizeof(v14->split_dsc_bpp), 0);
	if (!ret && v14->split_dsc)
		ret = dcp_v14_call(v14, A(369), z12, sizeof(z12), v14->split_dsc_slice,
				   sizeof(v14->split_dsc_slice), 0);
	if (ret)
		return ret;
	v14->split_helper_ret = -EINPROGRESS;
	return queue_work(system_dfl_long_wq, &v14->split_work) ? 0 : -EBUSY;
}

/*
 * split_modeset: D115 reads a tiling entry (event 1: this pipe's own,
 * event 2: the peer's), D116 stores this pipe's entry. Answers as macOS 14:
 * para 1 dual pipe on, 4 pipe index, 5 slice x origin, 8 VFTG merge on,
 * 9 primary (owns the link), 11 zero; firmware-set paras are shared.
 */
static int dcp_v14_split_tiling(struct apple_dcp_v14 *v14, u32 tag, const u8 *in, u8 *out)
{
	u32 ev = get_unaligned_le32(in), para = get_unaligned_le32(in + 4);
	u32 value = 0;
	bool relay = false;
	bool in_modeset = v14->split_relay_enabled && dcp_v14_link_outer_tag(&v14->link) == A(411);
	int ret;

	if (in[12] > 1)
		return -EINVAL;
	scoped_guard(spinlock_irqsave, &dcp_v14_split_table_lock) {
		struct apple_dcp_v14 *peer = v14->split_peer;

		if (tag == D(116)) {
			ret = dcp_v14_split_d116(&v14->tiling, para, get_unaligned_le32(in + 8));
			if (!in_modeset)
				v14->tiling.relay_armed = false;
		} else {
			ret = dcp_v14_split_d115(&v14->tiling, peer ? &peer->tiling : NULL,
						 ev, para, &value, &relay);
		}
	}
	if (relay && in_modeset)
		v14->split_relay_ret = dcp_v14_split_relay(v14);
	if (tag == D(116)) {
		out[0] = !ret;
	} else {
		put_unaligned_le32(value, out);
		out[4] = !ret;
	}
	return 0;
}

static int dcp_v14_callback(void *cookie, u32 tag, const void *input, u32 in_size,
			    void *output, u32 out_size)
{
	struct apple_dcp_v14 *v14 = cookie;
	const u8 *in = input;
	u8 *out = output;
	struct dcp_v14_property *p;
	u32 count, offset, service, key_offset, id;
	int ret;

	if (v14->external) {
		ret = dcp_v14_external_callback(v14, tag, in, in_size, out, out_size);
		if (ret != -ENOENT)
			return ret;
	}

#define SHAPE(i, o) (in_size == (i) && out_size == (o))
	/*
	 * Backlight correction notification: one signed 32-bit factor, no
	 * reply payload. The firmware applies it when the colour matrix
	 * changes; it is not a host request to set the panel brightness.
	 */
	if (tag == D(208) && SHAPE(4, 0)) {
		v14->backlight_factor = get_unaligned_le32(in);
		v14->backlight_factor_updates++;
		return 0;
	}
	/* get_time */
	if (tag == D(209) && SHAPE(0, 8)) {
		put_unaligned_le64(ktime_to_ms(ktime_get_real()), out);
		return 0;
	}
	/* No default framebuffer is allocated by this host. */
	if ((tag == D(596) && SHAPE(0, 4)) || (tag == D(582) && SHAPE(8, 4)))
		return 0;
	/*
	 * Tiling state get and set: event, parameter, u32 value and a nullable
	 * byte. Like the M1/M2 hosts: no tiled display, no setter.
	 */
	if ((tag == D(115) && SHAPE(16, 8)) || (tag == D(116) && SHAPE(16, 4))) {
		if (READ_ONCE(v14->split_role) != DCP_V14_SPLIT_NONE)
			return dcp_v14_split_tiling(v14, tag, in, out);
		if (in[12] > 1)
			return -EINVAL;
		if (tag == D(115))
			out[4] = 1;
		return 0;
	}
	/*
	 * Analytics event: name[64], serialized dictionary[4096], nullable
	 * flag. The dictionary is in/out and the firmware parses it even on
	 * failure, so it is echoed back unchanged; status 0 accepts it.
	 */
	if (tag == D(114) && SHAPE(4164, 4100)) {
		if (!memchr(in, 0, 64) || in[4160] > 1 || (!in[4160] && in[64] != 'd'))
			return -EINVAL;
		if (!in[4160])
			memcpy(out, in + 64, 4096);
		put_unaligned_le32(0, out + 4096);
		v14->analytics++;
		dev_dbg(v14->dev, "analytics event %llu: %.64s\n", v14->analytics, in);
		return 0;
	}
	/* Swap information for a completed swap; the link checks its id. */
	if (tag == D(589) && SHAPE(0x6f0, 0))
		return 0;
	if ((tag == D(588) && SHAPE(8, 0)) || (tag == D(598) && SHAPE(0, 0)))
		return 0;
	/* Main-display query, answered by asking the firmware. */
	if (tag == D(599) && SHAPE(0, 0))
		return dcp_v14_simple_call(v14, A(410), false, true, true);
	/* Service creation and boot signals. */
	if ((tag == D(108) || tag == D(109) || tag == D(110) || tag == D(111) ||
	     tag == D(112) || tag == D(113) || tag == D(0) || tag == D(1)) && SHAPE(0, 4)) {
		out[0] = 1;
		return 0;
	}
	/* Hotplug: echo the tiled-display record when present. */
	if (tag == D(576) && SHAPE(88, 76)) {
		if (!(in[84] & 1))
			memcpy(out, in + 8, 76);
		return 0;
	}
	if ((tag == D(577) && SHAPE(4, 0)) || (tag == D(300) && SHAPE(16, 0)))
		return 0;
	/* Chunked property transfer: start, chunk, end. */
	if (tag == D(127) && SHAPE(4, 4)) {
		count = get_unaligned_le32(in);
		if (v14->chunk || !count || count > dcp_v14_raw_limit(v14) + 1)
			return -EINVAL;
		v14->chunk_size = count - 1;
		v14->chunk_offset = 0;
		v14->chunk = kvzalloc(max_t(u32, 1, v14->chunk_size), GFP_KERNEL);
		if (!v14->chunk)
			return -ENOMEM;
		out[0] = 1;
		return 0;
	}
	if (tag == D(128) && SHAPE(0x1008, 4)) {
		offset = get_unaligned_le32(in + 0x1000);
		count = get_unaligned_le32(in + 0x1004);
		if (!v14->chunk || offset != v14->chunk_offset || count > 4096 ||
		    offset > v14->chunk_size || count > v14->chunk_size - offset)
			return -EINVAL;
		memcpy(v14->chunk + offset, in, count);
		v14->chunk_offset += count;
		out[0] = 1;
		return 0;
	}
	if (tag == D(129) && SHAPE(64, 4)) {
		if (!v14->chunk || v14->chunk_offset != v14->chunk_size || !memchr(in, 0, 64))
			return -EINVAL;
		ret = dcp_v14_raw_property(v14, 0, in, v14->chunk, v14->chunk_size, 0);
		if (ret)
			return ret;
		kvfree(v14->chunk);
		v14->chunk = NULL;
		dev_dbg(v14->dev, "property %.64s: %u bytes\n", in, v14->chunk_size);
		out[0] = 1;
		return 0;
	}
	/*
	 * Display clock frequencies: index 0 is the display clock iBoot set
	 * up, index 1 is not used. Nothing here programs a clock.
	 */
	if (tag == D(408) && SHAPE(8, 8)) {
		count = get_unaligned_le32(in + 4);
		if (memcmp(in, "VORP", 4) || count > 1)
			return -EINVAL;
		put_unaligned_le64(count ? 0 : v14->clock_rate, out);
		if (v14->board && v14->board->log_bringup)
			dev_info(v14->dev, "display clock %u: %llu Hz\n", count,
				 get_unaligned_le64(out));
		else
			dev_dbg(v14->dev, "display clock %u: %llu Hz\n", count,
				get_unaligned_le64(out));
		return 0;
	}
	if (tag == D(125) && SHAPE(100, 36)) {
		count = get_unaligned_le32(in + 64);
		if (count > 8)
			return -EINVAL;
		memcpy(out, in + 68, count * 4);
		return 0;
	}
	/* Frame sync properties: echo them when present. */
	if (tag == D(6) && SHAPE(60, 56)) {
		if (!(in[56] & 1))
			memcpy(out, in, 56);
		return 0;
	}
	/* Dark boot and hibernation wake: no. */
	if ((tag == D(122) || tag == D(123)) && SHAPE(0, 4))
		return 0;
	/* Late boot: the calls the firmware expects from its host, in order. */
	if (tag == D(121) && SHAPE(0, 4)) {
		static const struct {
			u32 tag;
			bool input, reply, expected;
		} sequence[] = {
			{ A(444), false, true, true },
			{ A(29), false, false, false },
			{ A(466), true, false, false },
			{ A(0), true, true, true },
			{ A(463), false, true, true },
		};

		for (count = 0; count < ARRAY_SIZE(sequence); count++) {
			ret = dcp_v14_simple_call(v14, sequence[count].tag, sequence[count].input,
						  sequence[count].reply, sequence[count].expected);
			if (ret)
				return ret;
		}
		out[0] = 1;
		return 0;
	}
	/* Default stride: that of the boot framebuffer. */
	if (tag == D(101) && SHAPE(0, 4)) {
		put_unaligned_le32(v14->stride, out);
		return 0;
	}
	/* Real-time bandwidth: explicitly declined. */
	if (tag == D(3) && SHAPE(4, 60)) {
		put_unaligned_le32(1, out + 56);
		return 0;
	}
	if (tag == D(451) && SHAPE(20, 28)) {
		u32 alignment = get_unaligned_le32(in + 12);
		u64 size = get_unaligned_le64(in + 4);
		struct dcp_v14_buffer *buf;

		dev_dbg(v14->dev, "allocation flags %#x size %llu alignment %u\n",
			get_unaligned_le32(in), size, alignment);
		if (get_unaligned_le32(in) != 0x703 || !is_power_of_2(alignment) ||
		    alignment > SZ_16K || in[16] || in[17] || in[18])
			return -EINVAL;
		ret = dcp_v14_alloc(v14, size, &id);
		if (ret)
			return ret;
		buf = &v14->buffers[id - 1];
		if ((buf->phys | buf->iova) & (alignment - 1))
			return -EINVAL;
		put_unaligned_le64(buf->phys, out);
		put_unaligned_le64(buf->iova, out + 8);
		put_unaligned_le64(buf->size, out + 16);
		put_unaligned_le32(id, out + 24);
		return 0;
	}
	/* Map a buffer for PIODMA; the AP virtual address is not used. */
	if (tag == D(201) && SHAPE(12, 20)) {
		u64 buffer = get_unaligned_le64(in);

		if (!buffer || buffer > v14->buffer_count || get_unaligned_le32(in + 8) != 1)
			return -EINVAL;
		ret = dcp_v14_map_piodma(v14, buffer);
		if (ret)
			return ret;
		put_unaligned_le64(0, out);
		put_unaligned_le64(v14->buffers[buffer - 1].iova, out + 8);
		put_unaligned_le32(0, out + 16);
		return 0;
	}
	/* Release: the buffer stays allocated and mapped until reboot. */
	if (tag == D(454) && SHAPE(4, 4)) {
		id = get_unaligned_le32(in);
		if (!id || id > v14->buffer_count || v14->buffers[id - 1].retired)
			return -EINVAL;
		v14->buffers[id - 1].retired = true;
		out[0] = 1;
		return 0;
	}
	/* Raw property read. */
	if (tag == D(400) && SHAPE(76, 0xc04)) {
		count = get_unaligned_le32(in + 68);
		service = get_unaligned_le32(in);
		if (count > 0xc00 || (in[72] & 1) || !memchr(in + 4, 0, 64))
			return -EINVAL;
		for (offset = 0; offset < v14->raw_count; offset++) {
			struct dcp_v14_raw *raw = &v14->raw[offset];

			if (raw->service != service || strcmp(raw->key, in + 4))
				continue;
			if (raw->size > count)
				return -ENOSPC;
			memcpy(out, raw->data, raw->size);
			put_unaligned_le32(raw->size, out + 0xc00);
			break;
		}
		return 0;
	}
	/* Unsigned property read. */
	if (tag == D(401) && SHAPE(80, 12)) {
		/* The PMU temperature: the battery temperature in 0.1 K. */
		if (!memcmp(in, "SUMP", 4) && !strncmp(in + 4, "Temperature", 64)) {
			put_unaligned_le64(dcp_pmu_temperature(v14->dev), out);
			out[8] = 1;
			return 0;
		}
		p = dcp_v14_property(v14, get_unaligned_le32(in), in + 4, false);
		if (IS_ERR(p))
			return PTR_ERR(p);
		if (p) {
			put_unaligned_le64(p->value, out);
			out[8] = 1;
		} else {
			dev_dbg(v14->dev, "no host property %#x %.64s\n",
				get_unaligned_le32(in), in + 4);
		}
		return 0;
	}
	/* Dictionary properties, kept raw. */
	if ((tag == D(413) && SHAPE(4168, 4)) ||
	    ((tag == D(552) || tag == D(561)) && SHAPE(4164, 4)) ||
	    (tag == D(567) && SHAPE(128, 4))) {
		key_offset = tag == D(413) ? 4 : 0;
		service = key_offset ? get_unaligned_le32(in) : 0;
		if (tag != D(567) && (in[key_offset + 4160] & 1)) {
			out[0] = 1;
			return 0;
		}
		count = tag == D(567) ? strnlen(in + 64, 64) : 4096;
		ret = dcp_v14_raw_property(v14, service, in + key_offset, in + key_offset + 64,
					   count, 0);
		if (!ret)
			out[0] = 1;
		return ret;
	}
	/* Number and boolean properties. */
	if ((tag == D(563) && SHAPE(76, 4)) || (tag == D(565) && SHAPE(72, 4)) ||
	    (tag == D(414) && SHAPE(80, 4)) || (tag == D(415) && SHAPE(76, 4)) ||
	    ((tag == D(102) || tag == D(104)) && SHAPE(68, 0))) {
		key_offset = (tag == D(414) || tag == D(415)) ? 4 : 0;
		service = key_offset ? get_unaligned_le32(in) : 0;
		count = (tag == D(563) || tag == D(414)) ? 8 : 4;
		if (out_size && (in[key_offset + 64 + count] & 1)) {
			out[0] = 1;
			return 0;
		}
		p = dcp_v14_property(v14, service, in + key_offset, true);
		if (IS_ERR(p))
			return PTR_ERR(p);
		p->value = count == 8 ? get_unaligned_le64(in + key_offset + 64) :
					get_unaligned_le32(in + key_offset + 64);
		if (tag == D(104)) {
			p->value = in[64];
			if (!strcmp(p->key, "NormalModeActive"))
				v14->link.normal_sequence++;
		}
		if (out_size)
			out[0] = 1;
		return 0;
	}
	/*
	 * Property operations a host-service proxy replays when it starts
	 * with queued operations. They return nothing.
	 */
	if ((tag == D(402) && SHAPE(76, 0)) || (tag == D(404) && SHAPE(72, 0)) ||
	    (tag == D(406) && SHAPE(72, 0)) || (tag == D(407) && SHAPE(72, 0))) {
		dev_dbg(v14->dev, "proxy property callback %#x\n", tag);
		return 0;
	}
	/* Property removal. */
	if (tag == D(107) && SHAPE(64, 0)) {
		p = dcp_v14_property(v14, 0, in, false);
		if (IS_ERR(p))
			return PTR_ERR(p);
		if (p) {
			*p = v14->properties[--v14->property_count];
			memset(&v14->properties[v14->property_count], 0, sizeof(*p));
		}
		return 0;
	}
	/* PMU and backlight service matching, answered by the firmware. */
	if ((tag == D(206) || tag == D(207)) && SHAPE(0, 4)) {
		ret = dcp_v14_simple_call(v14, tag == D(206) ? A(131) : A(132), false, true,
					  false);
		if (!ret)
			out[0] = 1;
		return ret;
	}
	if (tag == D(100) && SHAPE(0, 0)) {
		__le32 result;

		return dcp_v14_call(v14, A(374), NULL, 0, &result, sizeof(result), 0);
	}
#undef SHAPE
	if (v14->external) {
		/* A zeroed reply reads as false or none; keep the display session. */
		dev_warn_ratelimited(v14->dev, "unhandled DCP callback %#x %u/%u, answered with zeros\n",
				     tag, in_size, out_size);
		return 0;
	}
	dev_err(v14->dev, "unhandled DCP callback %#x %u/%u\n", tag, in_size, out_size);
	return -EOPNOTSUPP;
}

/* Firmware notifications that arrive while no call is in progress. */
static void dcp_v14_idle(struct work_struct *work)
{
	struct apple_dcp_v14 *v14 = container_of(work, struct apple_dcp_v14, idle_work);
	int ret = 0;

	mutex_lock(&v14->lock);
	while (!v14->failed && !ret)
		ret = dcp_v14_link_pump(&v14->link, 0, dcp_v14_callback, v14);
	if (ret && ret != -ETIMEDOUT && ret != -EAGAIN) {
		v14->failed = true;
		dev_err(v14->dev, "DCP notification failed: %d; recovery requires a reboot\n", ret);
		dcp_v14_external_stopped(v14);
	}
	mutex_unlock(&v14->lock);
}

static void dcp_v14_crashed(void *cookie, const void *crashlog, size_t crashlog_size)
{
	struct apple_dcp_v14 *v14 = cookie;
	struct apple_dcp *dcp = READ_ONCE(v14->dcp);

	WRITE_ONCE(v14->failed, true);
	if (dcp) {
		WRITE_ONCE(dcp->crashed, true);
		if (dcp->external)
			dcpext_scanout_fault(dcp, -EIO);
		dcp_v14_external_stopped(v14);
	}
	dev_err(v14->dev, "DCP firmware crashed; its buffers are kept until reboot\n");
	dcp_v14_link_fail(&v14->link);
}

static void dcp_v14_recv(void *cookie, u8 endpoint, u64 message)
{
	struct apple_dcp_v14 *v14 = cookie;
	/* NULL once removal has started; removal waits for this callback. */
	struct apple_dcp *dcp = READ_ONCE(v14->dcp);

	if (endpoint == DISP0_ENDPOINT && dcp && dcp->external) {
		if (dcp->ibootep)
			afk_receive_message(dcp->ibootep, message);
		return;
	}
	if (endpoint == DPTX_ENDPOINT) {
		dev_info(v14->dev, "DPTX message %#llx\n", message);
		if (dcp && dcp->dptxep)
			afk_receive_message(dcp->dptxep, message);
		return;
	}
	if (endpoint == DPAV_CTRL_ENDPOINT) {
		dev_info(v14->dev, "DPAV message %#llx\n", message);
		if (dcp && dcp->dpavctrlep)
			afk_receive_message(dcp->dpavctrlep, message);
		return;
	}
	if (endpoint == AV_ENDPOINT) {
		dev_info(v14->dev, "AV message %#llx\n", message);
		if (dcp && dcp->avep)
			afk_receive_message(dcp->avep, message);
		return;
	}
	if (endpoint == DPAVSERV_ENDPOINT) {
		dev_info(v14->dev, "DPAVSERV message %#llx\n", message);
		if (dcp && dcp->dcpavservep)
			afk_receive_message(dcp->dcpavservep, message);
		return;
	}
	if (endpoint != APPLE_DCP_LINK_ENDPOINT) {
		dev_dbg(v14->dev, "ignored endpoint %#x message %#llx\n", endpoint, message);
		return;
	}
	dcp_v14_link_receive(&v14->link, message);
}

/*
 * Buffers the firmware already owns must lie in a reserved region the boot
 * loader described, and be mapped linearly there. The OS log is a physical
 * address, not a DART address.
 */
static int dcp_v14_shmem_setup(void *cookie, struct apple_rtkit_shmem *bfr)
{
	struct apple_dcp_v14 *v14 = cookie;
	struct device *dev = v14->dev;
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	phys_addr_t phys;
	int i;

	if (!bfr->size || bfr->size > SZ_16M || !domain)
		return -EINVAL;
	if (!bfr->iova) {
		bfr->buffer = dma_alloc_coherent(dev, bfr->size, &bfr->iova, GFP_KERNEL);
		if (!bfr->buffer)
			return -ENOMEM;
		memset(bfr->buffer, 0, bfr->size);
		dma_wmb();
		return 0;
	}
	phys = iommu_iova_to_phys(domain, bfr->iova);
	for (i = 0; ; i++) {
		struct device_node *node = of_parse_phandle(dev->of_node, "memory-region", i);
		struct resource res;
		size_t off;
		bool oslog, valid;

		if (!node)
			return -ERANGE;
		oslog = of_property_read_bool(node, "apple,dcp-os-log");
		valid = !of_address_to_resource(node, 0, &res);
		of_node_put(node);
		if (!valid)
			continue;
		if (oslog && bfr->iova == res.start)
			phys = res.start;
		if (phys < res.start || phys > res.end || bfr->size - 1 > res.end - phys)
			continue;
		if (!oslog) {
			for (off = 0; off < bfr->size; off += SZ_16K)
				if (iommu_iova_to_phys(domain, bfr->iova + off) != phys + off)
					return -ERANGE;
			if (iommu_iova_to_phys(domain, bfr->iova + bfr->size - 1) !=
			    phys + bfr->size - 1)
				return -ERANGE;
		}
		bfr->buffer = memremap(phys, bfr->size, MEMREMAP_WB);
		if (!bfr->buffer)
			return -ENOMEM;
		bfr->is_mapped = true;
		dev_dbg(dev, "RTKit buffer at %pad: %pa, %zu bytes\n", &bfr->iova, &phys,
			bfr->size);
		return 0;
	}
}

static void dcp_v14_shmem_destroy(void *cookie, struct apple_rtkit_shmem *bfr)
{
	struct apple_dcp_v14 *v14 = cookie;

	if (bfr->is_mapped)
		memunmap(bfr->buffer);
	else
		dma_free_coherent(v14->dev, bfr->size, bfr->buffer, bfr->iova);
}

static const struct apple_rtkit_ops dcp_v14_rtkit_ops = {
	.crashed = dcp_v14_crashed,
	.recv_message = dcp_v14_recv,
	.shmem_setup = dcp_v14_shmem_setup,
	.shmem_destroy = dcp_v14_shmem_destroy,
};

/* Freed only if RTKit never started: the firmware may call into it until reboot. */
static void dcp_v14_release(void *data)
{
	struct apple_dcp_v14 *v14 = data;

	if (dcp_v14_board_nits(v14))
		dcp_v14_stop_backlight(v14);
	if (!v14->rtk)
		kfree(v14);
}

/* Read only: bind maps and claims these registers. */
static int dcp_v14_cpu_running(struct device *dev, const char *name)
{
	struct resource *res;
	void __iomem *coproc;
	u32 control;

	res = platform_get_resource_byname(to_platform_device(dev), IORESOURCE_MEM, "coproc");
	if (!res)
		return -ENODEV;
	coproc = ioremap_np(res->start, resource_size(res));
	if (!coproc)
		return -ENOMEM;
	control = readl(coproc + DCP_V14_CPU_CONTROL);
	iounmap(coproc);
	if (!(control & APPLE_DCP_COPROC_CPU_CONTROL_RUN))
		return dev_err_probe(dev, -EBUSY,
				     "%s display not started: the DCP CPU is stopped (%#x); the PMP is not started for it\n",
				     name, control);
	return 0;
}

/*
 * The board of an internal 14.x DCP node: NULL if the node is not one, an
 * error if it is but this machine has no board record.
 */
const struct dcp_v14_board *dcp_v14_board_select(dcp_v14_compat_fn dcp_is,
						 dcp_v14_compat_fn machine_is,
						 dcp_v14_compat_fn panel_is,
						 const void *ctx, bool *dcp_known)
{
	const struct dcp_v14_board *board;
	unsigned int i;

	*dcp_known = false;
	for (i = 0; i < ARRAY_SIZE(dcp_v14_boards); i++) {
		board = dcp_v14_boards[i];
		if (!dcp_is(ctx, board->dcp_compatible))
			continue;
		*dcp_known = true;
		if ((board->machine && !machine_is(ctx, board->machine)) ||
		    (board->soc && !machine_is(ctx, board->soc)))
			continue;
		if (board->panel && !panel_is(ctx, board->panel))
			continue;
		return board;
	}
	return NULL;
}

bool dcp_v14_board_admits(const struct dcp_v14_board *board, const char *uuid)
{
	return uuid && !strcmp(uuid, board->firmware_uuid);
}

static bool dcp_v14_node_is(const void *np, const char *compat)
{
	return of_device_is_compatible(np, compat);
}

static bool dcp_v14_machine_is(const void *np, const char *compat)
{
	return of_machine_is_compatible(compat);
}

/* The panel the board device tree puts under the DCP node. */
static bool dcp_v14_panel_is(const void *np, const char *compat)
{
	struct device_node *panel __free(device_node) =
		of_get_child_by_name(np, "panel");

	return panel && of_device_is_compatible(panel, compat);
}

const struct dcp_v14_board *iomfb_v14_7_board(struct device *dev)
{
	const struct dcp_v14_board *board;
	bool dcp_known;

	board = dcp_v14_board_select(dcp_v14_node_is, dcp_v14_machine_is, dcp_v14_panel_is,
				     dev->of_node, &dcp_known);
	if (board)
		return board;
	if (dcp_known) {
		dev_err(dev, "display not started: no board record for this machine\n");
		return ERR_PTR(-ENODEV);
	}
	return NULL;
}

/*
 * A record selected by its panel node was matched to that panel, so its own
 * panel_nits decides; the records still selected by the machine keep their
 * machine list.
 */
static bool dcp_v14_panel_nits_admit(const struct dcp_v14_board *board,
				     dcp_v14_compat_fn machine_is, const void *ctx)
{
	return board && board->panel_nits &&
		(board->panel ||
		 machine_is(ctx, "apple,j514s") || machine_is(ctx, "apple,j516s") ||
		 machine_is(ctx, "apple,j516c") || machine_is(ctx, "apple,j613") ||
		 machine_is(ctx, "apple,j516m") || machine_is(ctx, "apple,j514m") ||
		 machine_is(ctx, "apple,j514c"));
}

const char *iomfb_v14_7_board_name(const struct dcp_v14_board *board)
{
	return board->name;
}

bool dcp_v14_board_stamps_swaps(const struct dcp_v14_board *board, bool external)
{
	return board && !external && board->swap_timestamps;
}

bool iomfb_v14_7_base_edid(const struct apple_dcp *dcp)
{
	return dcp->v14 && dcp->v14->board && dcp->v14->board->base_edid;
}

int iomfb_v14_7_probe(struct apple_dcp *dcp)
{
	struct device *dev = dcp->dev;
	struct device_node *np = dev->of_node, *entry;
	const struct dcp_v14_board *board = iomfb_v14_7_board(dev);
	struct apple_dcp_v14 *v14;
	const char *uuid = NULL;
	u32 marker = 0;
	int ret;

	if (IS_ERR_OR_NULL(board))
		return -ENODEV;
	if (of_property_read_string(np, "apple,firmware-uuid", &uuid) ||
	    !dcp_v14_board_admits(board, uuid))
		return dev_err_probe(dev, -ENODEV,
				     "%s display not started: DCP firmware %s is not supported\n",
				     board->name, uuid ?: "(unknown)");
	if (of_property_read_u32(np, board->handoff, &marker) || marker != 1)
		return dev_err_probe(dev, -ENODEV,
				     "%s display not started: no boot loader display handoff\n",
				     board->name);
	if (!iommu_get_domain_for_dev(dev))
		return dev_err_probe(dev, -ENODEV,
				     "%s display not started: the DCP has no DART domain\n",
				     board->name);
	ret = dcp_v14_cpu_running(dev, board->name);
	if (ret)
		return ret;

	entry = of_parse_phandle(np, "apple,pmp-report", 0);
	if (!entry)
		return dev_err_probe(dev, -ENODEV,
				     "%s display not started: no apple,pmp-report, the PMP is not described\n",
				     board->name);
	ret = dcp_v14_pmp_wait_ready(entry, DCP_V14_PMP_TIMEOUT);
	of_node_put(entry);
	if (ret == -EPROBE_DEFER)
		return dev_err_probe(dev, ret, "waiting for the PMP report\n");
	if (ret)
		return dev_err_probe(dev, ret,
				     "%s display not started: the PMP has not acknowledged the display request; the boot framebuffer stays\n",
				     board->name);

	v14 = kzalloc_obj(*v14);
	if (!v14)
		return -ENOMEM;
	v14->dev = dev;
	v14->board = board;
	v14->panel_nits = dcp_v14_panel_nits_admit(board, dcp_v14_machine_is, np);
	v14->dcp = dcp;
	mutex_init(&v14->lock);
	init_waitqueue_head(&v14->described_wait);
	INIT_WORK(&v14->idle_work, dcp_v14_idle);
	INIT_DELAYED_WORK(&v14->backlight_work, dcp_v14_backlight_work);
	spin_lock_init(&v14->bl_gate_lock);
	ret = devm_add_action_or_reset(dev, dcp_v14_release, v14);
	if (ret)
		return ret;
	dcp->v14 = v14;
	dev_info(dev, "PMP running with the display request acknowledged\n");
	return 0;
}

/*
 * The boot framebuffer gives the stride and the panel size. The boot loader
 * either hides the notch rows from it or keeps them and sets
 * chosen.asahi,show-notch=1; apple,notch-height is recorded either way. A
 * board with a known panel also tells the two apart by the height.
 */
static int dcp_v14_geometry(struct apple_dcp_v14 *v14)
{
	struct device_node *fb = of_find_compatible_node(NULL, NULL, "simple-framebuffer");
	u32 notch = 0;
	int ret;

	if (!fb)
		return -ENODEV;
	ret = of_property_read_u32(fb, "width", &v14->fb_width);
	if (!ret)
		ret = of_property_read_u32(fb, "height", &v14->fb_height);
	if (!ret)
		ret = of_property_read_u32(fb, "stride", &v14->stride);
	of_node_put(fb);
	if (ret)
		return ret;
	of_property_read_u32(v14->dev->of_node, "apple,notch-height", &notch);
	/* The firmware takes this stride as its default: 4 bytes per pixel. */
	if (!v14->fb_width || !v14->fb_height || v14->stride != v14->fb_width * 4 ||
	    notch > MAX_NOTCH_HEIGHT)
		return -EINVAL;
	v14->notch_rows = notch;
	v14->panel_width = v14->fb_width;
	v14->panel_height = dcp_boot_panel_height(v14->fb_height, notch,
						 v14->board->panel_height,
						 dcp_boot_show_notch(of_chosen));
	/* A board with a known panel takes no other. */
	if (v14->board->panel_width &&
	    (v14->panel_width != v14->board->panel_width ||
	     v14->panel_height != v14->board->panel_height)) {
		dev_err(v14->dev, "boot framebuffer %ux%u with %u notch rows is not the %ux%u %s panel\n",
			v14->fb_width, v14->fb_height, notch, v14->board->panel_width,
			v14->board->panel_height, v14->board->name);
		return -EINVAL;
	}
	return 0;
}

/* An external processor's firmware: once started, it runs until reboot. */
enum {
	DCPEXT_IDLE,
	DCPEXT_STARTING,
	DCPEXT_RUNNING,
	DCPEXT_FAILED,
};

static void dcpext_bringup(struct work_struct *work);

/*
 * Translate one iommu-addresses tuple, refusing a truncated one.
 * of_translate_dma_region_checked() is an ordinary exported symbol and
 * DRM_APPLE depends on OF_ADDRESS, so it is always linked: call it directly.
 * The former symbol_get() could never resolve it -- symbol_get() takes only
 * GPL-only symbols -- so the bounded check was silently skipped.
 */
static const __be32 *dcpext_translate_region(struct device_node *np,
					     const __be32 *maps, size_t cells,
					     phys_addr_t *iova, size_t *length)
{
	return of_translate_dma_region_checked(np, maps, cells, iova, length);
}

/*
 * The IOVA at which @mem's iommu-addresses map @size bytes for the device
 * @np, as the IOMMU core reads them; 0 if they do not.
 */
static u64 dcpext_region_iova(struct device_node *np, struct device_node *mem, u64 size)
{
	const __be32 *maps, *end;
	int len;

	maps = of_get_property(mem, "iommu-addresses", &len);
	if (!maps || len <= 0 || len % sizeof(*maps))
		return 0;
	end = maps + len / sizeof(*maps);
	while (maps < end) {
		struct device_node *owner = of_find_node_by_phandle(be32_to_cpup(maps++));
		phys_addr_t iova;
		size_t length;
		bool mine = owner == np;

		if (!owner)
			return 0;
		maps = dcpext_translate_region(owner, maps, end - maps, &iova, &length);
		of_node_put(owner);
		if (!maps)
			return 0;
		if (mine && length == size)
			return iova;
	}
	return 0;
}

/*
 * Verify the mappings the IOMMU core installed from the boot loader's
 * handoff, before touching the processor: each region is mapped linearly at
 * the address its iommu-addresses give this processor.
 */
static int dcpext_verify_memory(struct apple_dcp *dcp)
{
	static const char *const names[] = {"asc-firmware", "dcp_data", "heap"};
	struct device *dev = dcp->dev;
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	u32 ready;
	int i;

	if (!domain || of_property_read_u32(dev->of_node,
		"apple,t6030-dcpext-memory-ready", &ready) || ready != 1)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		struct device_node *mem;
		struct resource res;
		u64 off, size, iova;
		int idx = of_property_match_string(dev->of_node, "memory-region-names", names[i]);
		if (idx < 0)
			return idx;
		mem = of_parse_phandle(dev->of_node, "memory-region", idx);
		if (!mem)
			return -EINVAL;
		if (!of_property_present(mem, "no-map") || of_address_to_resource(mem, 0, &res)) {
			of_node_put(mem);
			return -EINVAL;
		}
		size = resource_size(&res);
		iova = dcpext_region_iova(dev->of_node, mem, size);
		of_node_put(mem);
		if (!size || size > SZ_256M || !IS_ALIGNED(res.start, SZ_16K) ||
		    !IS_ALIGNED(size, SZ_16K) || !iova || !IS_ALIGNED(iova, SZ_16K))
			return -EINVAL;
		for (off = 0; off < size; off += SZ_16K) {
			if (iommu_iova_to_phys(domain, iova + off) != res.start + off) {
				dev_err(dev, "dcpext %s mapping mismatch at %#llx; CPU untouched\n",
					names[i], iova + off);
				return -EINVAL;
			}
		}
		dev_info(dev, "dcpext verified %s: %pa + %#llx at %#llx\n",
			 names[i], &res.start, size, iova);
	}
	return 0;
}

static ssize_t dcpext_start_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);
	bool start;
	int ret = kstrtobool(buf, &start);

	if (ret || !start)
		return -EINVAL;
	/* Serialize the one-shot handoff with idle system suspend. */
	guard(mutex)(&dcp->hpd_mutex);
	if (READ_ONCE(dcp->external_suspended))
		return -EBUSY;
	if (!dcp_v14_panel_session)
		return -EAGAIN;
	if (atomic_cmpxchg(&dcp->external_requested, 0, 1))
		return -EBUSY;
	/* Keep code and firmware callbacks alive after this one-shot request. */
	if (!try_module_get(THIS_MODULE)) {
		atomic_set(&dcp->external_requested, 0);
		return -ENODEV;
	}
	schedule_work(&dcp->external_work);
	return count;
}
static DEVICE_ATTR_WO(dcpext_start);

static struct attribute *dcpext_attrs[] = { &dev_attr_dcpext_start.attr, NULL };
static const struct attribute_group dcpext_group = { .attrs = dcpext_attrs };

static void dcpext_cancel(void *data)
{
	struct apple_dcp *dcp = data;

	cancel_work_sync(&dcp->external_work);
	if (dcp->external_native) {
		cancel_work_sync(&dcp->external_ready_work);
		cancel_delayed_work_sync(&dcp->external_retry_wq);
	}
}

/* The manual diagnostic path: memory checks, then an explicit start. */
int iomfb_v14_7_external_start(struct apple_dcp *dcp)
{
	int ret;

	/* This path does not run component bind, which sets the panel's mask.
	 * The external DART window also starts above 1 TiB.
	 */
	ret = dma_set_mask_and_coherent(dcp->dev, DMA_BIT_MASK(42));
	if (ret)
		return dev_err_probe(dcp->dev, ret, "dcpext requires 42-bit DMA\n");
	ret = dcpext_verify_memory(dcp);
	if (ret)
		return ret;
	atomic_set(&dcp->external_requested, 0);
	INIT_WORK(&dcp->external_work, dcpext_bringup);
	ret = devm_add_action_or_reset(dcp->dev, dcpext_cancel, dcp);
	if (ret)
		return ret;
	ret = devm_device_add_group(dcp->dev, &dcpext_group);
	if (!ret)
		dev_info(dcp->dev, "dcpext memory verified; waiting for explicit dcpext_start\n");
	return ret;
}

static void dcpext_ready_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(work, struct apple_dcp, external_ready_work);

	dcp_external_ready(dcp);
}

/*
 * The native path, at probe: the same checks as a manual start, without a
 * start. The coprocessor registers are mapped here, once, for the start
 * work and component bind alike. A failed check leaves the pipe in the DRM
 * device, never started, so that the internal panel is not held up.
 */
int iomfb_v14_7_external_prepare(struct apple_dcp *dcp)
{
	struct device *dev = dcp->dev;
	const char *uuid = NULL;
	int ret;

	atomic_set(&dcp->external_requested, 0);
	atomic_set(&dcp->external_retries, 0);
	WRITE_ONCE(dcp->external_phase, DCPEXT_IDLE);
	init_waitqueue_head(&dcp->external_start_wait);
	INIT_WORK(&dcp->external_work, dcpext_bringup);
	INIT_WORK(&dcp->external_ready_work, dcpext_ready_work);
	INIT_DELAYED_WORK(&dcp->external_retry_wq, dcp_external_retry_work);
	/* Component bind enables it, once a connector can be retrained. */
	disable_delayed_work(&dcp->external_retry_wq);
	ret = devm_add_action_or_reset(dev, dcpext_cancel, dcp);
	if (ret)
		return ret;

	dcp->coproc_reg = devm_platform_ioremap_resource_byname(to_platform_device(dev), "coproc");
	if (IS_ERR(dcp->coproc_reg)) {
		ret = PTR_ERR(dcp->coproc_reg);
		dcp->coproc_reg = NULL;
		goto refuse;
	}
	/*
	 * T6031 exposes the native 14.7 endpoint on both display sizes.
	 * Other native external processors retain their image-specific check.
	 */
	if (!dcp_is_t6031_native_external(dcp) &&
	    (of_property_read_string(dev->of_node, "apple,firmware-uuid", &uuid) ||
	     strcmp(uuid, DCP_V14_FIRMWARE_UUID))) {
		dev_err(dev, "external display processor firmware %s is not supported\n",
			uuid ?: "(unknown)");
		ret = -ENODEV;
		goto refuse;
	}
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(42));
	if (!ret)
		ret = dcpext_verify_memory(dcp);
	if (ret)
		goto refuse;
	dev_info(dev, "external display processor ready; its firmware starts when a display is attached\n");
	return 0;
refuse:
	WRITE_ONCE(dcp->external_phase, DCPEXT_FAILED);
	dev_err(dev, "external display processor unusable: handoff check failed: %d\n", ret);
	return 0;
}

/* Probe: the pipe stays in the DRM device, never started. */
void iomfb_v14_7_external_refuse(struct apple_dcp *dcp, const char *why)
{
	WRITE_ONCE(dcp->external_phase, DCPEXT_FAILED);
	dev_err(dcp->dev, "external display processor unusable: %s\n", why);
}

/* True once DPTX can be used; asks for the start if nothing has. */
bool iomfb_v14_7_external_ready(struct apple_dcp *dcp)
{
	switch (smp_load_acquire(&dcp->external_phase)) {
	case DCPEXT_RUNNING:
		return smp_load_acquire(&dcp->dptxport[0].enabled);
	case DCPEXT_IDLE:
		/*
		 * Under the lock system sleep's prepare and suspend check the
		 * phase under: a start is requested before they look, and then
		 * refuses sleep, or not between them and complete, when the
		 * next attach starts it. The start work is frozen with tasks.
		 */
		scoped_guard(mutex, &dcp->hpd_mutex) {
			if (READ_ONCE(dcp->external_suspended) ||
			    smp_load_acquire(&dcp->external_phase) != DCPEXT_IDLE)
				return false;
			if (!atomic_cmpxchg(&dcp->external_requested, 0, 1)) {
				/* Firmware callbacks may outlive any later module removal. */
				if (!try_module_get(THIS_MODULE)) {
					atomic_set(&dcp->external_requested, 0);
					return false;
				}
				WRITE_ONCE(dcp->external_phase, DCPEXT_STARTING);
				dev_info(dcp->dev, "display attached: starting the external display processor\n");
				queue_work(system_freezable_wq, &dcp->external_work);
			}
		}
		return false;
	default:
		return false;
	}
}

/*
 * What this processor's firmware holds that system sleep would not hand
 * back, or NULL: a start in progress, or a display link or a powered
 * display. The caller also refuses sleep while a display is attached.
 */
const char *iomfb_v14_7_external_busy(struct apple_dcp *dcp)
{
	if (iomfb_v14_7_split_busy(dcp))
		return "a split display owns the pipeline";
	switch (smp_load_acquire(&dcp->external_phase)) {
	case DCPEXT_STARTING:
		return "its firmware is starting";
	case DCPEXT_RUNNING:
		/* A stopped session drives nothing, whatever it held last. */
		if (dcp->v14 && READ_ONCE(dcp->v14->failed))
			return NULL;
		if (READ_ONCE(dcp->dptxport[0].connected) ||
		    READ_ONCE(dcp->external_link_ready) ||
		    (dcp->v14 && READ_ONCE(dcp->v14->powered)))
			return "a display link is up";
		return NULL;
	default:
		return NULL;
	}
}

bool iomfb_v14_7_external_failed(struct apple_dcp *dcp)
{
	return smp_load_acquire(&dcp->external_phase) == DCPEXT_FAILED ||
	       (dcp->v14 && READ_ONCE(dcp->v14->failed));
}

/* True if @ps is a power state labelled dispext<N><suffix>. */
static bool dcpext_ps_is(struct device_node *ps, const char *suffix)
{
	const char *label;

	return ps && !of_property_read_string(ps, "label", &label) &&
	       strstarts(label, "dispext") && strlen(label) >= strlen(suffix) &&
	       !strcmp(label + strlen(label) - strlen(suffix), suffix);
}

/* Refuse startup unless both the hardware floor and PMP vote are in place. */
static int dcpext_check_power(struct apple_dcp *dcp)
{
	struct device *dev = dcp->dev;
	struct device_node *ps, *fe, *entry;
	struct regmap *map;
	u32 offset, value;
	int ret;

	ps = of_parse_phandle(dev->of_node, "power-domains", 0);
	if (!ps)
		return -ENODEV;
	/*
	 * The floor is on the pipe's CPU domain, dispext<N>_cpu. On T6031 the
	 * pipe sits on dispext<N>_fe, whose parent is the CPU domain.
	 */
	if (of_device_is_compatible(dev->of_node, "apple,t6031-dcpext")) {
		fe = ps;
		ps = dcpext_ps_is(fe, "_fe") ? of_parse_phandle(fe, "power-domains", 0) : NULL;
		of_node_put(fe);
	}
	if (!dcpext_ps_is(ps, "_cpu")) {
		of_node_put(ps);
		return -EINVAL;
	}
	ret = of_property_read_u32(ps, "reg", &offset);
	map = syscon_node_to_regmap(ps->parent);
	of_node_put(ps);
	if (ret)
		return ret;
	if (IS_ERR(map))
		return PTR_ERR(map);
	ret = regmap_read(map, offset, &value);
	if (ret)
		return ret;
	if (((value >> 16) & 0xf) != 0xf || ((value >> 4) & 0xf) != 0xf)
		return dev_err_probe(dev, -EIO,
			"dcpext power floor is not active: %#x\n", value);

	entry = of_parse_phandle(dev->of_node, "apple,pmp-report", 0);
	if (!entry)
		return -ENODEV;
	ret = dcp_v14_pmp_wait_ready(entry, DCP_V14_PMP_TIMEOUT);
	of_node_put(entry);
	return ret;
}

/*
 * Starts the processor's CPU and RTKit, then its endpoints. The native path
 * also brings up DCPLink, for the display interface opened at the first
 * attach, and the DP AV service the EDID comes from.
 */
static int dcpext_boot(struct apple_dcp *dcp)
{
	struct apple_dcp_v14 *v14;
	struct device *dev = dcp->dev;
	struct resource *res;
	struct apple_rtkit *rtk;
	u32 control;
	int ret, n;

	ret = dcpext_check_power(dcp);
	if (ret) {
		dev_err(dev, "dcpext startup refused: power prerequisites failed: %d\n", ret);
		return ret;
	}
	dev_info(dev, "dcpext CPU power floor active and PMP request acknowledged\n");

	if (!dcp->coproc_reg) {
		res = platform_get_resource_byname(to_platform_device(dev),
						   IORESOURCE_MEM, "coproc");
		if (!res) {
			dev_err(dev, "dcpext has no coproc register\n");
			return -ENODEV;
		}
		dcp->coproc_reg = devm_ioremap_resource(dev, res);
		if (IS_ERR(dcp->coproc_reg)) {
			ret = PTR_ERR(dcp->coproc_reg);
			dev_err(dev, "dcpext coproc map failed: %d\n", ret);
			dcp->coproc_reg = NULL;
			return ret;
		}
	}

	control = readl(dcp->coproc_reg + DCP_V14_CPU_CONTROL);
	dev_info(dev, "dcpext CPU control %#x\n", control);
	ret = dcpext_verify_memory(dcp);
	if (ret)
		return ret;

	v14 = kzalloc_obj(*v14);
	if (!v14)
		return -ENOMEM;
	v14->dev = dev;
	v14->dcp = dcp;
	v14->external = dcp->external_native;
	v14->shared_colors = v14->external &&
		of_device_is_compatible(dev->of_node, "apple,t6031-dcpext");
	if (v14->external) {
		struct clk *clk = clk_get_optional(dev, NULL);

		if (!IS_ERR_OR_NULL(clk)) {
			v14->clock_rate = clk_get_rate(clk);
			clk_put(clk);
		}
		if (!v14->clock_rate)
			v14->clock_rate = DCP_V14_EXT_CLOCK;
		v14->stride = DCP_V14_EXT_STRIDE;
	}
	mutex_init(&v14->lock);
	init_waitqueue_head(&v14->described_wait);
	INIT_WORK(&v14->idle_work, dcp_v14_idle);
	INIT_DELAYED_WORK(&v14->backlight_work, dcp_v14_backlight_work);
	spin_lock_init(&v14->bl_gate_lock);
	INIT_WORK(&v14->stopped_work, dcp_v14_stopped_work);
	dcp_v14_split_init(v14);
	dcp->v14 = v14;
	dcp_v14_link_init(&v14->link, dev, NULL);

	rtk = apple_rtkit_init(dev, v14, "mbox", 0, &dcp_v14_rtkit_ops);
	if (IS_ERR(rtk)) {
		dev_err(dev, "dcpext RTKit init failed: %ld\n", PTR_ERR(rtk));
		return PTR_ERR(rtk);
	}
	v14->rtk = rtk;
	v14->link.rtk = rtk;
	dcp->rtk = rtk;

	if (!(control & APPLE_DCP_COPROC_CPU_CONTROL_RUN)) {
		writel(control | APPLE_DCP_COPROC_CPU_CONTROL_RUN,
		       dcp->coproc_reg + DCP_V14_CPU_CONTROL);
		dev_info(dev, "dcpext CPU started\n");
	}
	ret = apple_rtkit_wake(rtk);
	for (n = 0; ret == -ETIME && n < DCP_V14_RTKIT_RETRIES; n++)
		ret = apple_rtkit_boot(rtk);
	if (ret) {
		dev_err(dev, "dcpext RTKit did not wake: %d\n", ret);
		return ret;
	}
	dev_info(dev, "dcpext RTKit session running\n");

	if (v14->external) {
		ret = dcp_v14_link_start(&v14->link);
		if (ret) {
			v14->failed = true;
			dev_err(dev, "dcpext DCPLink did not start: %d\n", ret);
			return ret;
		}
		/* Notifications that arrive with no call in progress. */
		dcp_v14_link_set_idle_work(&v14->link, &v14->idle_work);
	}
	if (apple_rtkit_has_endpoint(rtk, DPAV_CTRL_ENDPOINT))
		dpav_ctrl_init(dcp);
	if (apple_rtkit_has_endpoint(rtk, DPTX_ENDPOINT)) {
		ret = dptxep_init(dcp);
		if (ret)
			dev_err(dev, "dcpext DPTX endpoint failed: %d\n", ret);
	}
	if (v14->external) {
		/* The service the attached display's EDID is read from. */
		if (apple_rtkit_has_endpoint(rtk, DPAVSERV_ENDPOINT)) {
			ret = dpavservep_init(dcp);
			if (ret)
				dev_info(dev, "display EDID service not available: %d\n", ret);
		}
		return 0;
	}
	/* External mode discovery only; this does not power or modeset a display. */
	if (apple_rtkit_has_endpoint(rtk, DISP0_ENDPOINT)) {
		ret = ibootep_init(dcp);
		if (ret)
			dev_err(dev, "dcpext mode-query endpoint failed: %d\n", ret);
	}
	return 0;
}

/* Native: system sleep began after the start was requested; undo the request. */
static bool dcpext_start_deferred(struct apple_dcp *dcp)
{
	guard(mutex)(&dcp->hpd_mutex);
	if (!READ_ONCE(dcp->external_suspended))
		return false;
	WRITE_ONCE(dcp->external_phase, DCPEXT_IDLE);
	atomic_set(&dcp->external_requested, 0);
	wake_up_all(&dcp->external_start_wait);
	dev_info(dcp->dev, "system sleep began: the external display processor starts on the next attach\n");
	module_put(THIS_MODULE);
	return true;
}

static void dcpext_bringup(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(work, struct apple_dcp, external_work);
	int ret;

	if (dcp->external_native && dcpext_start_deferred(dcp))
		return;
	ret = dcpext_boot(dcp);
	if (!dcp->external_native)
		return;
	/* Pairs with external_ready(): the endpoints are published first. */
	smp_store_release(&dcp->external_phase, ret ? DCPEXT_FAILED : DCPEXT_RUNNING);
	wake_up_all(&dcp->external_start_wait);
	if (ret) {
		dev_err(dcp->dev, "external display processor did not start: %d; no retry until reboot\n",
			ret);
		return;
	}
	dev_info(dcp->dev, "external display processor running\n");
	dcp_external_ready(dcp);
}

/*
 * Opens the display interface (start signal, first client open) on a
 * running external processor, once, after its first display is attached.
 * The firmware then describes that display and every later one.
 */
int iomfb_v14_7_external_open(struct apple_dcp *dcp)
{
	struct apple_dcp_v14 *v14 = dcp->v14;
	int ret;

	if (smp_load_acquire(&dcp->external_phase) != DCPEXT_RUNNING || !v14)
		return -ENODEV;
	mutex_lock(&v14->lock);
	if (v14->opened) {
		mutex_unlock(&v14->lock);
		return 0;
	}
	ret = dcp_v14_simple_call(v14, A(401), false, true, true);
	if (!ret)
		ret = dcp_v14_simple_call(v14, A(455), false, false, false);
	if (!ret) {
		v14->opened = true;
	} else {
		v14->failed = true;
		dcp_v14_external_stopped(v14);
	}
	mutex_unlock(&v14->lock);
	if (ret) {
		dev_err(dcp->dev, "external display interface did not open: %d; no retry until reboot\n",
			ret);
		return ret;
	}
	dev_info(dcp->dev, "external display interface open\n");
	/* A display described before this could not be enabled until now. */
	if (!READ_ONCE(dcp->external_detached) && dcp->connector &&
	    READ_ONCE(dcp->connector->connected))
		dcp_queue_hotplug(dcp->connector);
	return 0;
}

int iomfb_v14_7_bind(struct apple_dcp *dcp)
{
	struct apple_dcp_v14 *v14 = dcp->v14;
	struct device *dev = dcp->dev;
	struct apple_rtkit *rtk;
	u32 control, status;
	struct clk *clk;
	int ret, n;

	/* Only an internal panel binds here, and it always has a board. */
	if (!v14 || WARN_ON_ONCE(!v14->board))
		return -ENODEV;
	if (v14->rtk || dcp_v14_panel_session)
		return dev_err_probe(dev, -EBUSY,
				     "%s display not started: an earlier DCP session is kept; reboot to restart the display\n",
				     v14->board->name);

	control = readl(dcp->coproc_reg + DCP_V14_CPU_CONTROL);
	status = readl(dcp->coproc_reg + DCP_V14_CPU_STATUS);
	dev_info(dev, "DCP CPU control %#x status %#x\n", control, status);
	if (!(control & APPLE_DCP_COPROC_CPU_CONTROL_RUN))
		return dev_err_probe(dev, -EBUSY,
				     "%s display not started: the DCP CPU is stopped, and interrupted firmware is never resumed\n",
				     v14->board->name);

	ret = dcp_v14_geometry(v14);
	if (ret)
		return dev_err_probe(dev, ret,
				     "%s display not started: no usable boot framebuffer\n",
				     v14->board->name);
	clk = clk_get(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "%s display not started: no display clock\n",
				     v14->board->name);
	v14->clock_rate = clk_get_rate(clk);
	clk_put(clk);
	if (!v14->clock_rate)
		return dev_err_probe(dev, -EINVAL,
				     "%s display not started: the display clock has no rate\n",
				     v14->board->name);

	dcp_v14_link_init(&v14->link, dev, NULL);
	/* The mailbox's callbacks need this module until reboot. */
	if (!try_module_get(THIS_MODULE))
		return dev_err_probe(dev, -ENODEV,
				     "%s display not started: the module is being removed\n",
				     v14->board->name);
	rtk = apple_rtkit_init(dev, v14, "mbox", 0, &dcp_v14_rtkit_ops);
	if (IS_ERR(rtk)) {
		module_put(THIS_MODULE);
		return dev_err_probe(dev, PTR_ERR(rtk),
				     "%s display not started: RTKit init failed\n",
				     v14->board->name);
	}
	/* From here nothing is freed and the module stays loaded. */
	v14->rtk = rtk;
	v14->link.rtk = rtk;
	dcp->rtk = rtk;
	dcp_v14_panel_session = true;

	ret = apple_rtkit_wake(rtk);
	for (n = 0; ret == -ETIME && n < DCP_V14_RTKIT_RETRIES; n++)
		ret = apple_rtkit_boot(rtk);
	if (ret) {
		v14->failed = true;
		return dev_err_probe(dev, ret,
				     "%s display not started: the DCP RTKit session did not wake; the boot framebuffer stays\n",
				     v14->board->name);
	}
	dev_info(dev, "DCP RTKit session running\n");
	/* The internal panel uses IOMFB only; dock DPTX belongs to dcpext. */
	return 0;
}

void iomfb_v14_7_unbind(struct apple_dcp *dcp)
{
	struct apple_dcp_v14 *v14 = dcp->v14;

	dcp_v14_split_unbind(dcp);
	dcp->active = false;
	dcp_mode_invalidate(&dcp->mode_state);
	if (dcp->external_native && !v14)
		WRITE_ONCE(dcp->external_detached, true);
	if (!v14)
		return;
	/*
	 * An external session keeps serving its ports; removal detaches it.
	 * Its callbacks stop using the connector and CRTC DRM frees next:
	 * the flag is set under the lock they run under, and the crash
	 * callback and pending work are drained.
	 */
	if (v14->external) {
		mutex_lock(&v14->lock);
		WRITE_ONCE(dcp->external_detached, true);
		mutex_unlock(&v14->lock);
		if (v14->rtk)
			apple_rtkit_flush_rx(v14->rtk);
		flush_work(&v14->idle_work);
		cancel_work_sync(&v14->stopped_work);
	} else {
		if (dcp_v14_board_nits(v14))
			dcp_v14_stop_backlight(v14);
		WRITE_ONCE(v14->dcp, NULL);
	}
	if (v14->rtk)
		dev_info(dcp->dev, "display unbound; the DCP session and its buffers are kept until reboot\n");
}

/* Waits for the messages dcp_v14_recv() has already queued for its endpoints. */
static void dcp_v14_flush_endpoints(struct apple_dcp *dcp)
{
	struct apple_dcp_afkep *eps[] = {
		dcp->ibootep, dcp->dptxep, dcp->dpavctrlep, dcp->avep, dcp->dcpavservep,
	};
	int i;

	/* A failed afk_init() can leave an error pointer behind. */
	for (i = 0; i < ARRAY_SIZE(eps); i++)
		if (!IS_ERR_OR_NULL(eps[i]))
			flush_workqueue(eps[i]->wq);
}

void iomfb_v14_7_remove(struct apple_dcp *dcp)
{
	struct apple_dcp_v14 *v14;

	dcp_v14_split_unbind(dcp);
	/* Bring-up creates the external session; a late start must not. */
	if (dcp->external)
		disable_work_sync(&dcp->external_work);
	if (dcp->external_native) {
		disable_work_sync(&dcp->external_ready_work);
		disable_delayed_work_sync(&dcp->external_retry_wq);
	}
	v14 = dcp->v14;
	if (!v14)
		return;
	/*
	 * devres frees the apple_dcp next, but RTKit keeps calling into v14.
	 * Callbacks that already loaded the old pointer finish before the
	 * flush returns; later ones see NULL.
	 */
	if (dcp_v14_board_nits(v14))
		dcp_v14_stop_backlight(v14);
	WRITE_ONCE(v14->dcp, NULL);
	if (v14->rtk)
		apple_rtkit_flush_rx(v14->rtk);
	/* Their endpoints are freed with the apple_dcp too; nothing queues more now. */
	dcp_v14_flush_endpoints(dcp);
	cancel_work_sync(&v14->idle_work);
	if (v14->external)
		cancel_work_sync(&v14->stopped_work);
}

static int dcp_v14_status_show(struct seq_file *m, void *unused)
{
	struct apple_dcp_v14 *v14 = m->private;
	struct drm_framebuffer *fb;
	unsigned int i;
	int ret;

	ret = mutex_lock_interruptible(&v14->lock);
	if (ret)
		return ret;
	fb = v14->active_fb;
	seq_printf(m, "started %d\nfailed %d\nswaps %llu\nswap_max_us %llu\n",
		   v14->started, v14->failed, v14->swaps, v14->swap_ns_max / NSEC_PER_USEC);
	seq_printf(m, "active_fb %u\nimported %d\n", fb ? fb->base.id : 0,
		   fb && fb->obj[0]->import_attach);
	seq_printf(m, "panel %ux%u\nboot_fb %ux%u stride %u\nclock %llu\n",
		   v14->panel_width, v14->panel_height, v14->fb_width, v14->fb_height,
		   v14->stride, v14->clock_rate);
	seq_printf(m, "backlight factor %#x updates %llu\n",
		   v14->backlight_factor, v14->backlight_factor_updates);
	seq_printf(m, "backlight nits_enabled %d sent %u presents %llu brightness_only %llu refused %llu\n",
		   dcp_v14_board_nits(v14), v14->nits_sent, v14->nits_presents,
		   v14->brightness_presents, v14->nits_refused);
	seq_printf(m, "ctm valid %d disabled %d calls %llu setter %#x getter %#x\n",
		   v14->ctm_valid, v14->ctm_disabled, v14->ctm_calls, v14->ctm_status,
		   v14->ctm_get_status);
	for (i = 0; i < 9; i++)
		seq_printf(m, "ctm_readback[%u] %#llx\n", i, v14->ctm_readback[i]);
	seq_printf(m, "buffers %u bytes %llu\nproperties %u raw %u\nanalytics %llu\n",
		   v14->buffer_count, v14->buffer_bytes, v14->property_count, v14->raw_count,
		   v14->analytics);
	mutex_unlock(&v14->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(dcp_v14_status);

/* One mode: the native timing of the boot panel, less the hidden notch rows. */
static int dcp_v14_mode(struct apple_dcp *dcp, struct apple_dcp_v14 *v14)
{
	struct dcp_display_mode *modes, *best = NULL, *selected;
	struct dcp_parse_ctx ctx;
	unsigned int count, i;
	bool split;
	void *blob = NULL;
	u32 size = 0;
	int ret;

	for (i = 0; i < v14->raw_count; i++) {
		if (!v14->raw[i].service && !strcmp(v14->raw[i].key, "PreferredTimingElements")) {
			size = v14->raw[i].size;
			blob = v14->raw[i].data;
			break;
		}
	}
	if (!blob)
		return -ENODATA;
	ret = parse(blob, size, &ctx);
	if (ret)
		return ret;
	ctx.dcp = dcp;
	ctx.zero_vrr_range_fallback = v14->board->promotion &&
		dcp_v14_board_stamps_swaps(v14->board, false);
	modes = enumerate_modes(&ctx, &count, dcp->panel.width_mm, dcp->panel.height_mm,
				dcp->notch_height, true, false);
	if (IS_ERR(modes))
		return PTR_ERR(modes);
	for (i = 0; i < count; i++) {
		struct drm_display_mode *m = &modes[i].mode;
		int hz = drm_mode_vrefresh(m);

		if (v14->board->log_bringup)
			dev_info(dcp->dev, "timing %u/%u: " DRM_MODE_FMT "%s\n", i + 1, count,
				 DRM_MODE_ARG(m), m->type & DRM_MODE_TYPE_PREFERRED ? " best" : "");
		else
			dev_dbg(dcp->dev, "timing %u/%u: " DRM_MODE_FMT "%s\n", i + 1, count,
				DRM_MODE_ARG(m), m->type & DRM_MODE_TYPE_PREFERRED ? " best" : "");
		if (m->hdisplay != v14->panel_width ||
		    m->vdisplay != v14->panel_height - dcp->notch_height ||
		    (hz != 60 && (hz != 120 || !v14->board->promotion)))
			continue;
		if (!best || (m->type & DRM_MODE_TYPE_PREFERRED))
			best = &modes[i];
	}
	if (!best) {
		dev_err(dcp->dev, "no %ux%u timing at 60%s Hz among %u\n", v14->panel_width,
			v14->panel_height - dcp->notch_height,
			v14->board->promotion ? " or 120" : "", count);
		kfree(modes);
		return -EINVAL;
	}
	best->mode.type |= DRM_MODE_TYPE_PREFERRED;
	/*
	 * On a board whose swaps carry timing words, the panel's 120 Hz
	 * ProMotion timing is offered twice, as the 26.6 path does: as the
	 * variable-refresh mode, and as a locked 60 Hz mode whose swaps carry
	 * none, which the firmware then shows at 60 Hz. The firmware keeps
	 * its boot timing either way.
	 */
	split = v14->board->promotion && best->vrr &&
		drm_mode_vrefresh(&best->mode) == 120 &&
		dcp_v14_board_stamps_swaps(v14->board, false);
	selected = kcalloc(split ? 2 : 1, sizeof(*selected), GFP_KERNEL);
	if (!selected) {
		kfree(modes);
		return -ENOMEM;
	}
	selected[0] = *best;
	kfree(modes);
	if (split) {
		selected[1] = selected[0];
		selected[1].vrr = false;
		selected[1].min_vrr = 0;
		selected[1].max_vrr = 0;
		selected[1].mode.clock = DIV_ROUND_CLOSEST(selected[1].mode.clock, 2);
		selected[1].mode.type &= ~DRM_MODE_TYPE_PREFERRED;
		drm_mode_set_name(&selected[1].mode);
	}
	v14->locked_mode = split;
	v14->timed = true;
	mutex_lock(&dcp->modes_lock);
	kfree(dcp->modes);
	dcp->modes = selected;
	dcp->nr_modes = split ? 2 : 1;
	dcp->modes_admitted = true;
	mutex_unlock(&dcp->modes_lock);
	return 0;
}

int iomfb_v14_7_start(struct apple_dcp *dcp)
{
	struct apple_dcp_v14 *v14 = dcp->v14;
	struct drm_display_mode selected;
	const struct drm_display_mode *mode = &selected;
	const char *step;
	int ret;

	if (!v14 || !v14->board || !v14->rtk || v14->failed || v14->started)
		return -ENODEV;

	step = "DCPLink";
	ret = dcp_v14_link_start(&v14->link);
	if (ret)
		goto fail;

	mutex_lock(&v14->lock);
	step = "start signal";
	ret = dcp_v14_simple_call(v14, A(401), false, true, true);
	if (!ret) {
		step = "first client open";
		ret = dcp_v14_simple_call(v14, A(455), false, false, false);
	}
	mutex_unlock(&v14->lock);
	if (ret)
		goto fail;
	dcp_v14_link_set_idle_work(&v14->link, &v14->idle_work);

	step = "panel mode";
	mutex_lock(&v14->lock);
	ret = dcp_v14_mode(dcp, v14);
	mutex_unlock(&v14->lock);
	if (ret)
		goto fail;

	v14->started = true;
	/* Never removed, like the session it describes. */
	debugfs_create_file(v14->board->debugfs, 0400, NULL, v14, &dcp_v14_status_fops);
	dcp->connector->connected = true;
	dcp_set_dimensions(dcp, dcp_modes_transfer_begin(dcp));
	scoped_guard(spinlock_irqsave, &dcp->mode_state.lock)
		dcp->mode_state.valid = true;
	dcp->active = true;
	complete(&dcp->start_done);
	dcp_v14_configure_backlight(dcp);

	mutex_lock(&dcp->modes_lock);
	selected = dcp->modes[0].mode;
	mutex_unlock(&dcp->modes_lock);
	dev_info(dcp->dev, "%s display started: %ux%u@%d, %u notch rows %s, %ux%u mm\n",
		 v14->board->name, mode->hdisplay, mode->vdisplay, drm_mode_vrefresh(mode),
		 v14->notch_rows,
		 dcp->notch_height ? "hidden" : "shown", mode->width_mm, mode->height_mm);
	return 0;
fail:
	v14->failed = true;
	dev_err(dcp->dev,
		"%s display not started: %s failed: %d; the boot framebuffer stays (reboot to retry)\n",
		v14->board->name, step, ret);
	return ret;
}

/*
 * Sends the CRTC's colour matrix, then reads it back, under the RPC lock and
 * before the swap that should show it. Only on a board whose firmware image
 * has tested matrix methods; elsewhere the matrix is not sent.
 *
 * Request: location (9) at 0, nine unaligned 64-bit coefficients at 4, a
 * null flag at 76, 3 bytes of padding (80 bytes in, 4 out). Readback: 80 in,
 * 76 out, coefficients at 0 and the status at 72. The firmware takes signed
 * two's-complement Q32 coefficients; DRM gives sign-magnitude S31.32, so
 * negative ones are converted. No matrix means identity.
 */
static int dcp_v14_ctm_locked(struct apple_dcp_v14 *v14,
			      const struct drm_crtc_state *state)
{
	u8 request[80] = {}, readback[76] = {};
	const struct drm_color_ctm *ctm;
	__le32 status = 0;
	int i, ret;

	if (!v14->board || !v14->board->ctm_set || !state || v14->ctm_disabled ||
	    (v14->ctm_valid && !state->color_mgmt_changed &&
	     !state->mode_changed && !state->active_changed))
		return 0;
	ctm = state->ctm ? state->ctm->data : NULL;
	put_unaligned_le32(9, request);
	for (i = 0; i < 9; i++) {
		u64 coefficient = ctm ? ctm->matrix[i] :
				  ((i == 0 || i == 4 || i == 8) ? 1ULL << 32 : 0);
		u64 magnitude = coefficient & ~(1ULL << 63);
		u64 signed_q32 = coefficient & (1ULL << 63) ? -magnitude : magnitude;

		put_unaligned_le64(signed_q32, request + 4 + 8 * i);
	}
	ret = dcp_v14_call(v14, v14->board->ctm_set, request, sizeof(request),
			   &status, sizeof(status), 0);
	v14->ctm_calls++;
	v14->ctm_status = le32_to_cpu(status);
	v14->ctm_valid = false;
	if (ret || v14->ctm_status) {
		dev_err(v14->dev, "CTM setter transport=%d status=%#x; colour matrix off until reboot\n",
			ret, v14->ctm_status);
		v14->ctm_disabled = true;
		return ret ? ret : -EIO;
	}
	/* Read back before the swap, under the same lock. */
	memset(request + 4, 0, 76);
	ret = dcp_v14_call(v14, v14->board->ctm_get, request, sizeof(request),
			   readback, sizeof(readback), 0);
	v14->ctm_get_status = get_unaligned_le32(readback + 72);
	for (i = 0; i < 9; i++)
		v14->ctm_readback[i] = get_unaligned_le64(readback + i * 8);
	dev_info_ratelimited(v14->dev, "CTM call %llu setter=%#x getter_transport=%d getter=%#x diagonal=%#llx,%#llx,%#llx\n",
		 v14->ctm_calls, v14->ctm_status, ret, v14->ctm_get_status,
		 v14->ctm_readback[0], v14->ctm_readback[4], v14->ctm_readback[8]);
	if (ret || v14->ctm_get_status) {
		dev_err(v14->dev, "CTM getter failed; colour matrix off until reboot\n");
		v14->ctm_disabled = true;
		return ret ? ret : -EIO;
	}
	v14->ctm_valid = true;
	return 0;
}

static bool dcp_v14_external_described(struct apple_dcp_v14 *v14);

struct dcp_v14_swap_admission {
	struct apple_dcp_v14 *v14;
	u64 generation;
};

static bool dcp_v14_swap_admit(void *cookie)
{
	struct dcp_v14_swap_admission *admission = cookie;
	struct apple_dcp_v14 *v14 = admission->v14;
	struct apple_dcp *dcp = READ_ONCE(v14->dcp);
	struct apple_connector *connector;

	if (!v14->external)
		return true;
	if (READ_ONCE(v14->split_closing) || READ_ONCE(v14->split_blocked))
		return false;
	/* split_modeset HELPER: no display of its own; follows MAIN's. */
	if (READ_ONCE(v14->split_role) == DCP_V14_SPLIT_HELPER) {
		struct apple_dcp_v14 *mv14 = dcp_v14_split_peer(v14);
		struct apple_dcp *mdcp = mv14 ? READ_ONCE(mv14->dcp) : NULL;

		if (READ_ONCE(v14->failed) || !READ_ONCE(v14->powered) ||
		    !READ_ONCE(v14->mode_live) || !mdcp)
			return false;
		connector = READ_ONCE(mdcp->connector);
		return connector && READ_ONCE(connector->connected);
	}
	if (!dcp || READ_ONCE(v14->failed) || !READ_ONCE(v14->powered) ||
	    !READ_ONCE(v14->mode_live) ||
	    admission->generation != READ_ONCE(v14->description_generation) ||
	    !dcp_v14_external_described(v14) || !READ_ONCE(dcp->mode_state.valid))
		return false;
	connector = READ_ONCE(dcp->connector);
	return connector && READ_ONCE(connector->connected);
}

static bool dcp_v14_swap_nits(struct apple_dcp_v14 *v14, u8 *swap,
			      struct dcp_backlight_present *present)
{
	struct apple_dcp *dcp = READ_ONCE(v14->dcp);

	lockdep_assert_held(&v14->lock);
	/* The policy exists only on the T6030 panel: nothing else is asked. */
	if (!dcp || !dcp_v14_board_nits(v14) || !dcp_backlight_active(dcp))
		return false;
	if (!dcp_v14_swap_takes_nits(true, v14->external, dcp_is_typec_output(dcp), true))
		return false;
	/* -EALREADY: no change; -ENODATA/-EBUSY: nothing to present now. */
	if (dcp_backlight_prepare(dcp, true, present))
		return false;
	/* The policy's maximum is at most the wire bound; never above it. */
	if (WARN_ON_ONCE(dcp_v14_encode_nits(swap, true, present->nits))) {
		dcp_backlight_complete(dcp, present->sequence, false);
		v14->nits_refused++;
		return false;
	}
	return true;
}

static void dcp_v14_swap_nits_done(struct apple_dcp_v14 *v14,
				   const struct dcp_backlight_present *present, bool accepted)
{
	struct apple_dcp *dcp = READ_ONCE(v14->dcp);

	if (!dcp)
		return;
	if (!dcp_backlight_complete(dcp, present->sequence, accepted))
		return;
	if (accepted) {
		v14->nits_sent = present->nits;
		v14->nits_presents++;
		return;
	}
	v14->nits_refused++;
	/* The internal swap failure is final: swap_locked latches failed. */
}

/*
 * Swap start, then the swap; returns once the firmware completed that swap.
 * @ctm_state, if set, carries the colour matrix to send first.
 */
static int dcp_v14_swap_locked(struct apple_dcp_v14 *v14, const u8 *surface, u64 iova,
			       u32 width, u32 height, u32 dst_y,
			       const struct drm_crtc_state *ctm_state)
{
	struct dcp_v14_swap_admission admission = { .v14 = v14 };
	__le32 start[4] = {}, started[2] = {}, result[3];
	struct dcp_backlight_present present;
	bool nits;
	u8 *swap;
	u32 id;
	int ret;

	lockdep_assert_held(&v14->lock);
	if (surface && (!iova || !width || width > v14->panel_width || !height ||
			dst_y > v14->panel_height || height > v14->panel_height - dst_y))
		return -EINVAL;
	swap = kmalloc(DCP_V14_SWAP_SIZE, GFP_KERNEL);
	if (!swap)
		return -ENOMEM;

	admission.generation = READ_ONCE(v14->description_generation);
	/*
	 * A colour matrix the firmware refuses costs night light, not the
	 * frame: present anyway, and stop sending it (ctm_disabled).
	 */
	dcp_v14_ctm_locked(v14, ctm_state);
	ret = dcp_v14_call_guarded(v14, A(406), start, sizeof(start), started, sizeof(started),
				  0, dcp_v14_swap_admit, &admission);
	if (!ret && le32_to_cpu(started[1]))
		ret = -EIO;
	id = le32_to_cpu(started[0]);
	if (!ret && !id)
		ret = -EPROTO;
	if (!ret) {
		dcp_v14_encode_swap(swap, id, DCP_V14_BLACK, surface, iova, width, height,
				    dst_y, DCP_V14_LAYER);
		if (dcp_v14_board_stamps_swaps(v14->board, v14->external) && v14->timed)
			dcp_v14_swap_timestamps(swap);
		nits = dcp_v14_swap_nits(v14, swap, &present);
		ret = dcp_v14_call_guarded(v14, A(407), swap, DCP_V14_SWAP_SIZE, result, sizeof(result),
				   id, dcp_v14_swap_admit, &admission);
		/* The swap status sits at byte 5 of the reply. */
		if (!ret && get_unaligned_le32((u8 *)result + 5))
			ret = -EIO;
		if (nits)
			dcp_v14_swap_nits_done(v14, &present, !ret);
	}
	/*
	 * An external display can go away under a swap: the firmware then
	 * refuses it, which ends nothing. Link failures stop the session in
	 * dcp_v14_call() either way.
	 */
	if (ret && !v14->external)
		v14->failed = true;

	kfree(swap);
	return ret;
}

/* Publish a successful swap while the RPC lock still pins both surfaces. */
static struct drm_framebuffer *dcp_v14_publish_surface(struct apple_dcp_v14 *v14,
						       struct drm_framebuffer *fb,
						       const u8 *surface, u64 iova,
						       u32 width, u32 height, u32 dst_y)
{
	struct drm_framebuffer *old;

	KUNIT_STATIC_STUB_REDIRECT(dcp_v14_publish_surface, v14, fb, surface, iova,
				   width, height, dst_y);
	lockdep_assert_held(&v14->lock);
	old = v14->active_fb;
	v14->active_fb = fb;
	if (fb) {
		memcpy(v14->shown_surface, surface, sizeof(v14->shown_surface));
		v14->shown_iova = iova;
		v14->shown_width = width;
		v14->shown_height = height;
		v14->shown_dst_y = dst_y;
	}
	return old;
}

/* The firmware format that scans out @format; 0: none does. */
static u32 dcp_v14_format(u32 format)
{
	switch (format) {
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
		return DCP_V14_FORMAT_BGRA;
	case DRM_FORMAT_XRGB2101010:
	case DRM_FORMAT_ARGB2101010:
		return DCP_V14_FORMAT_L10R;
	default:
		return 0;
	}
}

static bool dcp_v14_format_opaque(u32 format)
{
	return format == DRM_FORMAT_XRGB8888 || format == DRM_FORMAT_XRGB2101010;
}

/*
 * Shows the top-left @width x @height of @fb (or only the black background),
 * after the colour matrix of @ctm_state if that is set,
 * and keeps @fb until the next swap.
 */
static bool dcp_v14_present_locked(struct apple_dcp_v14 *v14, struct drm_framebuffer *fb,
				   u32 width, u32 height, u32 dst_y,
				   const struct drm_crtc_state *ctm_state,
				   struct drm_framebuffer **retired)
{
	u8 surface[DCP_V14_SURFACE_SIZE];
	struct drm_framebuffer *old;
	u64 iova = 0, start, elapsed, swaps;
	int ret;

	lockdep_assert_held(&v14->lock);
	if (READ_ONCE(v14->failed))
		return false;
	if (fb) {
		drm_framebuffer_get(fb);
		dcp_v14_encode_surface(surface, dcp_v14_format(fb->format->format),
				       fb->pitches[0], fb->width, fb->height,
				       dcp_v14_format_opaque(fb->format->format));
		iova = drm_fb_dma_get_gem_obj(fb, 0)->dma_addr;
	}
	start = ktime_get_ns();
	ret = dcp_v14_swap_locked(v14, fb ? surface : NULL, iova, fb ? width : 0,
				  fb ? height : 0, dst_y, ctm_state);
	elapsed = ktime_get_ns() - start;
	if (ret && v14->external && !READ_ONCE(v14->failed)) {
		/* Refused before it was taken: the old framebuffer stays on screen. */
		*retired = fb;
		WRITE_ONCE(v14->mode_swaps, 0);
		dev_warn_ratelimited(v14->dev, "display refused a swap: %d\n", ret);
		return false;
	}
	if (ret) {
		/* Either framebuffer may still be scanned out: keep both. */
		dev_err(v14->dev, "native DCP flip failed %d; buffers pinned until reboot\n", ret);
		return false;
	}
	old = dcp_v14_publish_surface(v14, fb, surface, iova, width, height, dst_y);
	swaps = ++v14->swaps;
	if (fb)
		v14->mode_swaps++;
	v14->swap_ns_max = max(v14->swap_ns_max, elapsed);
	*retired = old;
	if (swaps <= 3)
		dev_info(v14->dev, "swap %llu complete: surface %d, imported %d, %llu us\n",
			 swaps, !!fb, fb && fb->obj[0]->import_attach, elapsed / NSEC_PER_USEC);
	return true;
}

struct split_swap_admission {
	struct dcp_v14_swap_admission main, helper;
};

static bool split_swap_admit(void *cookie)
{
	struct split_swap_admission *pair = cookie;

	return dcp_v14_swap_admit(&pair->main) && dcp_v14_swap_admit(&pair->helper);
}

static int dcp_v14_wait_swap(struct apple_dcp_v14 *v14, u32 id)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_v14_wait_swap, v14, id);
	return dcp_v14_link_wait_swap(&v14->link, id, HZ / 2, dcp_v14_callback, v14);
}

/*
 * split_modeset: one frame on both pipes, as macOS 14 does it: A406 on MAIN,
 * A406 on HELPER with MAIN's swap ID, A407 on MAIN, A407 on HELPER. Both
 * records describe the whole framebuffer at the same IOVA (the display
 * subsystem's DMA domain spans both display DARTs); only the source rect
 * differs: MAIN (0, 0, w, h), HELPER (w, 0, w, h), dst (0, 0, w, h) on both.
 * Both locks held (MAIN outer). Returns true when both swaps were taken.
 */
static bool dcp_v14_split_present_locked(struct apple_dcp_v14 *mv14, struct apple_dcp_v14 *hv14,
					 struct drm_framebuffer *fb, u32 w, u32 h,
					 const struct drm_crtc_state *ctm_state,
					 struct drm_framebuffer **r0, struct drm_framebuffer **r1,
					 bool *submitted)
{
	struct split_swap_admission pair = { .main.v14 = mv14, .helper.v14 = hv14 };
	bool candidate_pinned = false;
	__le32 start[4] = {}, started[2] = {}, result[3];
	u8 surface[DCP_V14_SURFACE_SIZE] = {};
	u8 *mswap = NULL, *hswap = NULL;
	u64 iova = 0;
	u32 id, hid, start_sequence;
	int ret;

	lockdep_assert_held(&mv14->lock);
	lockdep_assert_held(&hv14->lock);
	*submitted = false;
	if (READ_ONCE(mv14->split_latched_off) || mv14->split_nstale >= DCP_V14_SPLIT_FB_STASH ||
	    READ_ONCE(mv14->failed) || READ_ONCE(hv14->failed))
		return false;
	if (fb && (iommu_get_domain_for_dev(drm_dev_dma_dev(fb->dev)) != mv14->split_domain ||
		   !w || !h || 2 * w > fb->width || h > fb->height ||
		   w > mv14->panel_width || w > hv14->panel_width ||
		   h > mv14->panel_height || h > hv14->panel_height))
		return false;
	mswap = kmalloc(DCP_V14_SWAP_SIZE, GFP_KERNEL);
	hswap = kmalloc(DCP_V14_SWAP_SIZE, GFP_KERNEL);
	if (!mswap || !hswap) {
		ret = -ENOMEM;
		goto out;
	}
	if (fb) {
		dcp_v14_encode_surface(surface, dcp_v14_format(fb->format->format),
				       fb->pitches[0], fb->width, fb->height,
				       dcp_v14_format_opaque(fb->format->format));
		iova = drm_fb_dma_get_gem_obj(fb, 0)->dma_addr;
	}
	start_sequence = mv14->link.start_sequence;

	pair.main.generation = READ_ONCE(mv14->description_generation);
	pair.helper.generation = READ_ONCE(hv14->description_generation);
	dcp_v14_ctm_locked(mv14, ctm_state);
	dcp_v14_ctm_locked(hv14, ctm_state);

	ret = dcp_v14_call_guarded(mv14, A(406), start, sizeof(start), started, sizeof(started),
				   0, split_swap_admit, &pair);
	*submitted = mv14->link.start_sequence != start_sequence;
	if (!ret && le32_to_cpu(started[1]))
		ret = -EIO;
	id = le32_to_cpu(started[0]);
	if (!ret && !id)
		ret = -EPROTO;
	if (ret)
		goto out;
	start[0] = cpu_to_le32(id);
	memset(started, 0, sizeof(started));
	ret = dcp_v14_call_guarded(hv14, A(406), start, sizeof(start), started, sizeof(started),
				   0, split_swap_admit, &pair);
	if (!ret && le32_to_cpu(started[1]))
		ret = -EIO;
	hid = le32_to_cpu(started[0]);
	/* Both starts are outstanding. Only a paired stop may discard them. */
	if (!ret && hid != id)
		ret = -EPROTO;
	if (ret)
		goto out;

	dcp_v14_encode_swap(mswap, id, DCP_V14_BLACK, fb ? surface : NULL, iova, w, h, 0,
			    DCP_V14_LAYER);
	dcp_v14_encode_swap(hswap, id, DCP_V14_BLACK, fb ? surface : NULL, iova, w, h, 0,
			    DCP_V14_LAYER);
	if (fb)
		dcp_v14_put_rect(hswap + DCP_V14_SWAP_SRC(DCP_V14_LAYER), w, 0, w, h);
	/* MAIN's submit is answered at once; its completion may wait for HELPER's. */
	/* A transport failure can follow DMA admission on either pipe. */
	if (fb)
		drm_framebuffer_get(fb);
	candidate_pinned = fb;
	ret = dcp_v14_call_guarded(mv14, A(407), mswap, DCP_V14_SWAP_SIZE, result, sizeof(result),
				   0, split_swap_admit, &pair);
	if (!ret && get_unaligned_le32((u8 *)result + 5))
		ret = -EIO;
	if (!ret)
		ret = dcp_v14_call_guarded(hv14, A(407), hswap, DCP_V14_SWAP_SIZE, result,
					   sizeof(result), id, split_swap_admit, &pair);
	if (!ret && get_unaligned_le32((u8 *)result + 5))
		ret = -EIO;
	if (!ret) {
		ret = dcp_v14_wait_swap(mv14, id);
		if (ret && ret != -ETIMEDOUT) {
			dcp_v14_link_fail(&mv14->link);
			WRITE_ONCE(mv14->failed, true);
			dcp_v14_external_stopped(mv14);
		}
	}
out:
	kfree(mswap);
	kfree(hswap);
	if (ret) {
		/* Both prior active_fb pins survive. The next attempt needs a proven stop. */
		if (candidate_pinned)
			mv14->split_stale[mv14->split_nstale++] = fb;
		return false;
	}
	if (fb)
		drm_framebuffer_get(fb);
	*r0 = dcp_v14_publish_surface(mv14, fb, surface, iova, w, h, 0);
	*r1 = dcp_v14_publish_surface(hv14, fb, surface, iova, w, h, 0);
	mv14->swaps++;
	hv14->swaps++;
	if (fb) {
		mv14->mode_swaps++;
		hv14->mode_swaps++;
	}
	return true;
}

static bool dcp_v14_present(struct apple_dcp_v14 *v14, struct drm_framebuffer *fb,
			    u32 width, u32 height, u32 dst_y,
			    const struct drm_crtc_state *ctm_state)
{
	struct drm_framebuffer *retired = NULL, *peer_retired = NULL;
	struct apple_dcp *dcp = v14->dcp;
	bool shown = false, stopped = false, submitted = false;
	u64 generation = 0;

	mutex_lock(&v14->lock);
	if (v14->split_role == DCP_V14_SPLIT_MAIN && !READ_ONCE(v14->split_closing)) {
		struct apple_dcp_v14 *h = dcp_v14_split_peer(v14);

		mutex_lock_nested(&h->lock, SINGLE_DEPTH_NESTING);
		shown = dcp_v14_split_present_locked(v14, h, fb, width / 2, height,
						     ctm_state, &retired, &peer_retired,
						     &submitted);
		stopped = !shown && (submitted || v14->failed || h->failed);
		generation = READ_ONCE(v14->split_generation);
		mutex_unlock(&h->lock);
		if (stopped) {
			v14->mode_live = false;
			dcp_mode_invalidate(&dcp->mode_state);
		}
	} else if (v14->split_role == DCP_V14_SPLIT_NONE && !READ_ONCE(v14->split_closing) &&
		   !READ_ONCE(v14->split_blocked)) {
		shown = dcp_v14_present_locked(v14, fb, width, height, dst_y, ctm_state, &retired);
	}
	mutex_unlock(&v14->lock);
	if (retired)
		drm_framebuffer_put(retired);
	if (peer_retired)
		drm_framebuffer_put(peer_retired);
	if (stopped)
		split_stop(dcp, SPLIT_FAILED, generation);
	return shown;
}

static void dcp_v14_backlight_work(struct work_struct *work)
{
	struct apple_dcp_v14 *v14 = container_of(to_delayed_work(work), struct apple_dcp_v14,
						 backlight_work);
	struct dcp_v14_bl_facts facts;
	struct drm_framebuffer *fb;
	struct apple_dcp *dcp;
	int ret;

	guard(mutex)(&v14->lock);
	dcp = READ_ONCE(v14->dcp);
	if (!dcp)
		return;
	fb = v14->active_fb;
	facts = (struct dcp_v14_bl_facts) {
		.gate = dcp_v14_bl_gate_get(v14),
		.panel_nits = dcp_v14_board_nits(v14),
		.external = v14->external,
		.typec = dcp_is_typec_output(dcp),
		.started = v14->started,
		.failed = READ_ONCE(v14->failed),
		.crashed = READ_ONCE(dcp->crashed),
		.quiescing = READ_ONCE(dcp->quiescing),
		.pending = dcp_v14_board_nits(v14) && dcp_backlight_active(dcp) &&
			   dcp_backlight_pending(dcp),
		.frame = !!fb,
		.mode_valid = READ_ONCE(dcp->mode_state.valid),
	};
	if (dcp_v14_bl_plan(&facts) != DCP_V14_BL_REPRESENT)
		return;
	ret = dcp_v14_swap_locked(v14, v14->shown_surface, v14->shown_iova,
				  v14->shown_width, v14->shown_height, v14->shown_dst_y, NULL);
	if (!ret)
		v14->brightness_presents++;
	else if (ret != -EAGAIN)
		dev_err(v14->dev, "brightness present failed: %d\n", ret);
}

static bool dcp_v14_bl_dpms_applies(struct apple_dcp_v14 *v14, struct apple_dcp *dcp)
{
	if (!dcp_v14_board_nits(v14) || !dcp_backlight_active(dcp))
		return false;
	return dcp_v14_bl_follow_dpms(true, true, dcp_backlight_level_known(dcp));
}

static void dcp_v14_blank(struct apple_dcp_v14 *v14, struct apple_dcp *dcp)
{
	struct drm_framebuffer *retired = NULL;
	bool shown;

	mutex_lock(&v14->lock);
	if (dcp_v14_bl_dpms_applies(v14, dcp))
		dcp_backlight_dpms(dcp, false);
	shown = dcp_v14_present_locked(v14, NULL, 0, 0, 0, NULL, &retired);
	mutex_unlock(&v14->lock);
	if (retired)
		drm_framebuffer_put(retired);
	/* Nothing is scanned out any more: the displaced framebuffers can go. */
	if (shown)
		dcp_release_all_retained_framebuffers(dcp);
}

/* Releases helper waiters without reporting a completed flip. */
static void dcp_v14_cancel_event(struct apple_dcp *dcp)
{
	struct apple_crtc *crtc = dcp->crtc;
	struct drm_pending_vblank_event *event;
	unsigned long flags;

	spin_lock_irqsave(&crtc->base.dev->event_lock, flags);
	event = crtc->event;
	crtc->event = NULL;
	spin_unlock_irqrestore(&crtc->base.dev->event_lock, flags);
	if (!event)
		return;
	if (event->base.fence) {
		dma_fence_set_error(event->base.fence, -EIO);
		dma_fence_signal(event->base.fence);
	}
	if (event->base.completion) {
		complete_all(event->base.completion);
		if (event->base.completion_release)
			event->base.completion_release(event->base.completion);
		event->base.completion = NULL;
	}
	drm_event_cancel_free(crtc->base.dev, &event->base);
}

/* Only the layout the firmware was qualified with: one full-mode linear plane. */
int iomfb_v14_7_atomic_check(struct apple_dcp *dcp, struct drm_crtc *crtc,
			     struct drm_atomic_commit *state)
{
	struct apple_dcp_v14 *v14 = dcp->v14;
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	struct drm_plane_state *p = drm_atomic_get_new_plane_state(state, crtc->primary);
	struct drm_gem_dma_object *obj;
	struct drm_framebuffer *fb;
	u32 width, height;

	if (dcp->external) {
		/* An external pipe can always be switched off, started or not. */
		if (!crtc_state || !crtc_state->active)
			return 0;
		/*
		 * A stopped native session reports its display gone. Until
		 * userspace switches the pipe off, let commits that include it
		 * through: nothing is shown on it, and other outputs must not
		 * fail with it.
		 */
		if (dcp->external_native &&
		    (dcp->crashed || (v14 && READ_ONCE(v14->failed))))
			return 0;
		if (drm_atomic_crtc_needs_modeset(crtc_state)) {
			int ret = split_mode_plan(dcp, &crtc_state->mode, NULL, NULL);

			if (ret < 0)
				return ret;
		}
		if (dcp->crashed || !v14 || READ_ONCE(v14->failed) || !v14->opened)
			return -EIO;
	} else if (dcp->crashed || !v14 || READ_ONCE(v14->failed)) {
		return -EIO;
	}
	if (!crtc_state || !crtc_state->active || !p || p->crtc != crtc || !p->visible)
		return 0;

	fb = p->fb;
	width = crtc_state->mode.hdisplay;
	height = crtc_state->mode.vdisplay;
	if (!dcp_v14_format(fb->format->format))
		return -EINVAL;
	/* 10 bits were only tested on the internal panel. */
	if (dcp->external && dcp_v14_format(fb->format->format) != DCP_V14_FORMAT_BGRA)
		return -EINVAL;
	if (fb->modifier != DRM_FORMAT_MOD_LINEAR || fb->offsets[0] ||
	    fb->pitches[0] < width * 4 || (fb->pitches[0] & 63))
		return -EINVAL;
	if (!dcp_v14_plane_fits_mode(p, width, height, dcp->external))
		return -EINVAL;
	obj = drm_fb_dma_get_gem_obj(fb, 0);
	if (!obj || !obj->dma_addr || (u64)fb->pitches[0] * height > obj->base.size)
		return -EINVAL;
	return 0;
}

/* A411: the timing and color mode of the attached display, by their ids. */
static int dcp_v14_set_mode(struct apple_dcp_v14 *v14, u32 color, u32 timing)
{
	__le32 in[2] = { cpu_to_le32(color), cpu_to_le32(timing) }, status = 0;
	int ret;

	ret = dcp_v14_call(v14, A(411), in, sizeof(in), &status, sizeof(status), 0);
	return ret ?: (le32_to_cpu(status) ? -EIO : 0);
}

/* A472: the display's power state; its status sits at byte 4 of the reply. */
static int dcp_v14_set_power(struct apple_dcp_v14 *v14, bool on)
{
	u8 in[12] = {}, out[8] = {};
	int ret;

	put_unaligned_le64(on, in);
	ret = dcp_v14_call(v14, A(472), in, sizeof(in), out, sizeof(out), 0);
	if (!ret && get_unaligned_le32(out + 4))
		ret = -EIO;
	/* A partial paired power transition needs an acknowledged stop before retiring DMA. */
	if (dcp_v14_split_peer(v14))
		v14->split_power_uncertain = !!ret;
	/* A refused power-down leaves nothing on: the display is gone already. */
	if (!ret || (!on && !READ_ONCE(v14->failed)))
		v14->powered = on;
	if (!on)
		v14->mode_live = false;
	return ret;
}

/* Handles one queued firmware callback, waiting up to @timeout for it. */
static int dcp_v14_pump(struct apple_dcp_v14 *v14, unsigned long timeout)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_v14_pump, v14, timeout);
	return dcp_v14_link_pump(&v14->link, timeout, dcp_v14_callback, v14);
}

/*
 * Waits after A472(1) until the firmware runs the display's timings. It
 * starts them in a deferred run mode change and then sets NormalModeActive
 * (D104) to 1; with a DSC mode (3840x2560@60 on the J516C 14.7 image) that
 * change ends only after A472 replied, NormalModeActive still 0. The first
 * swap of a session sent before then is dropped ("swallowed swap ID 1 as
 * timings are not enabled for External Display"), its A407 never completes
 * and the session is lost. A slower mode's change ends within A472, which is
 * why only a fast first mode failed. Later swaps sent early are held, not
 * dropped, but every power-on is waited for alike: it costs one run mode
 * change, about 20 ms.
 *
 * Firmware that has not reported NormalModeActive is not waited for.
 * Called with the RPC lock held; the callbacks are handled as by
 * dcp_v14_idle().
 */
static int dcp_v14_external_wait_normal(struct apple_dcp_v14 *v14)
{
	static const u8 key[64] = "NormalModeActive";
	unsigned long deadline = jiffies + msecs_to_jiffies(DCP_V14_NORMAL_MODE_MS);
	ktime_t start = ktime_get();
	struct dcp_v14_property *p;
	unsigned int pumped = 0;
	int ret;

	lockdep_assert_held(&v14->lock);
	for (;;) {
		if (v14->failed)
			return -EIO;
		p = dcp_v14_property(v14, 0, key, false);
		if ((!IS_ERR_OR_NULL(p) && p->value &&
		     (v14->split_role == DCP_V14_SPLIT_NONE ||
		      v14->link.normal_sequence != v14->link.modeset_normal_before)) ||
		    (IS_ERR_OR_NULL(p) && v14->split_role == DCP_V14_SPLIT_NONE)) {
			if (pumped)
				dev_dbg(v14->dev, "display timings running %lld us after power-on\n",
					ktime_us_delta(ktime_get(), start));
			return 0;
		}
		if (!time_before(jiffies, deadline))
			break;
		ret = dcp_v14_pump(v14, deadline - jiffies);
		pumped++;
		if (ret == -ETIMEDOUT)
			break;
		if (ret && ret != -EAGAIN) {
			v14->failed = true;
			dev_err(v14->dev, "DCP notification failed: %d; recovery requires a reboot\n",
				ret);
			dcp_v14_external_stopped(v14);
			return ret;
		}
	}
	dev_warn(v14->dev, "display timings not running %u ms after power-on\n",
		 DCP_V14_NORMAL_MODE_MS);
	return -ETIMEDOUT;
}

/* The display is fully described, and no description is in transfer. */
static bool dcp_v14_external_described(struct apple_dcp_v14 *v14)
{
	return READ_ONCE(v14->failed) ||
	       ((READ_ONCE(v14->described) & DCP_V14_DESC_ALL) == DCP_V14_DESC_ALL &&
		!READ_ONCE(v14->chunk));
}

/*
 * Waits, for a bounded time, until the firmware has published the whole
 * description of the attached display (timings, color modes, attributes)
 * and is not in the middle of publishing one. A hotplug bounce withdraws it
 * and publishes it again part by part; a mode set in between would use
 * timing ids that are gone, or run alongside the publication. Returns with
 * the RPC lock held, unless it fails.
 */
static int dcp_v14_external_settle(struct apple_dcp *dcp, struct apple_dcp_v14 *v14)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(DCP_V14_DESC_TIMEOUT_MS);
	bool waited = false;
	long left;

	mutex_lock(&v14->lock);
	while (!dcp_v14_external_described(v14)) {
		left = (long)(deadline - jiffies);
		if (left <= 0)
			break;
		if (!waited)
			dev_info(dcp->dev, "display description incomplete (%#x%s); waiting before the mode is set\n",
				 v14->described, v14->chunk ? ", in transfer" : "");
		waited = true;
		mutex_unlock(&v14->lock);
		wait_event_timeout(v14->described_wait, dcp_v14_external_described(v14), left);
		mutex_lock(&v14->lock);
	}
	if (v14->failed) {
		mutex_unlock(&v14->lock);
		return -EIO;
	}
	if (dcp_v14_external_described(v14)) {
		if (waited)
			dev_info(dcp->dev, "display description complete again\n");
		return 0;
	}
	/* The attributes only size the display: timings and colors suffice. */
	if ((v14->described & (DCP_V14_DESC_TIMING | DCP_V14_DESC_COLOR)) ==
	    (DCP_V14_DESC_TIMING | DCP_V14_DESC_COLOR) && !v14->chunk) {
		dev_warn(dcp->dev, "display description still incomplete (%#x) after %u ms; setting the mode anyway\n",
			 v14->described, DCP_V14_DESC_TIMEOUT_MS);
		return 0;
	}
	dev_warn(dcp->dev, "display description incomplete (%#x%s) after %u ms; mode not set\n",
		 v14->described, v14->chunk ? ", in transfer" : "", DCP_V14_DESC_TIMEOUT_MS);
	mutex_unlock(&v14->lock);
	return -EAGAIN;
}

/* Called with the lock held. */
static bool dcp_v14_external_mode_live(struct apple_dcp_v14 *v14,
				       const struct dcp_display_mode *mode)
{
	return !v14->failed && v14->powered && v14->mode_live &&
	       v14->mode_timing == mode->timing_mode_id &&
	       v14->mode_color == mode->color_mode_id && READ_ONCE(v14->mode_swaps);
}

/* MAIN owns the peer binding. Publish validity while HELPER cannot invalidate it. */
static bool dcp_v14_restore_showing(struct apple_dcp_v14 *m,
				    const struct dcp_display_mode *mode, bool restore)
{
	struct apple_dcp_v14 *h;
	bool live;

	lockdep_assert_held(&m->lock);
	if (!dcp_v14_external_mode_live(m, mode) || READ_ONCE(m->split_closing))
		return false;
	if (m->split_role == DCP_V14_SPLIT_NONE) {
		if (restore)
			dcp_mode_set_valid(&m->dcp->mode_state, true);
		return true;
	}
	h = m->ready_peer;
	if (m->split_role != DCP_V14_SPLIT_MAIN || !h || h != dcp_v14_split_peer(m))
		return false;
	mutex_lock_nested(&h->lock, SINGLE_DEPTH_NESTING);
	live = h->split_role == DCP_V14_SPLIT_HELPER && !READ_ONCE(h->failed) &&
	       h->powered && h->mode_live && h->mode_swaps &&
	       h->mode_timing == m->split_timing && h->mode_color == m->split_color;
	if (live && restore)
		dcp_mode_set_valid(&m->dcp->mode_state, true);
	mutex_unlock(&h->lock);
	return live;
}

/*
 * Whether the firmware runs @drm_mode, set last, from the description it
 * has now, and shows swaps in it.
 */
bool iomfb_v14_7_restore_showing(struct apple_dcp *dcp,
				 const struct drm_display_mode *drm_mode)
{
	struct apple_dcp_v14 *v14 = dcp->v14;
	struct dcp_display_mode *mode __free(kfree) = kzalloc_obj(*mode);
	bool live;

	if (!mode || !dcp->external_native || !v14 || !lookup_mode(dcp, drm_mode, mode))
		return false;
	mutex_lock(&v14->lock);
	live = dcp_v14_external_described(v14) && dcp_v14_restore_showing(v14, mode, true);
	mutex_unlock(&v14->lock);
	return live;
}

bool iomfb_v14_7_external_powered(struct apple_dcp *dcp)
{
	struct apple_dcp_v14 *v14 = dcp->v14;

	return dcp->external && v14 && READ_ONCE(v14->powered) && !READ_ONCE(v14->failed);
}

/* The sink's audio around an external mode set. */
static void dcp_v14_audio_off(struct apple_dcp *dcp)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_v14_audio_off, dcp);
	av_service_disconnect(dcp);
}

static void dcp_v14_audio_on(struct apple_dcp *dcp)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_v14_audio_on, dcp);
	av_service_connect(dcp);
}

#include "iomfb_v14_7_split.inc"

static int dcp_v14_external_modeset(struct apple_dcp *dcp, struct drm_crtc_state *crtc_state)
{
	struct apple_dcp_v14 *v14 = dcp->v14;
	struct dcp_display_mode *mode __free(kfree) = kzalloc_obj(*mode);
	bool audio_off = false, want_split;
	u64 attachment = 0;
	u64 generation = 0;
	int ret = 0;

	if (!mode)
		return -ENOMEM;
	if (!v14 || READ_ONCE(v14->failed) || !v14->opened)
		return -EIO;
	ret = split_mode_plan(dcp, &crtc_state->mode, &generation, &attachment);
	if (ret < 0)
		return ret;
	want_split = ret == DCP_V14_SPLIT_DUAL;
	/*
	 * The sink's audio stops before the display is powered down for the
	 * mode change (as dcp_poweroff() has it), outside the RPC lock; it is
	 * connected again once the display is on, below.
	 */
	if (READ_ONCE(v14->powered) && dcp->avep) {
		dcp_v14_audio_off(dcp);
		audio_off = true;
	}
	if (!want_split && generation) {
		ret = split_stop(dcp, SPLIT_DEMOTE, generation);
		if (ret)
			goto out;
	}
	if (want_split && READ_ONCE(v14->reserved_helper))
		flush_work(&v14->split_wake_work);
	ret = dcp_v14_external_settle(dcp, v14);
	if (ret)
		goto out;
	ret = split_recheck(dcp, generation, want_split);
	if (!ret && !want_split)
		ret = split_single_commit(dcp, attachment, false);
	if (ret) {
		mutex_unlock(&v14->lock);
		goto out;
	}
	/* Only after the wait: a new description replaces the catalog. */
	if (!lookup_mode(dcp, &crtc_state->mode, mode)) {
		mutex_unlock(&v14->lock);
		ret = -EINVAL;
		goto out;
	}
	/*
	 * The firmware already runs this mode and shows swaps in it: setting
	 * it again only restarts its timings under the display. A retry or a
	 * replayed CRTC lands here when the display came back as it was.
	 */
	if (v14->split_role == (want_split ? DCP_V14_SPLIT_MAIN : DCP_V14_SPLIT_NONE) &&
	    dcp_v14_restore_showing(v14, mode, want_split)) {
		if (!want_split)
			ret = split_single_commit(dcp, attachment, true);
		mutex_unlock(&v14->lock);
		if (ret)
			goto out;
		if (!want_split)
			split_single_end(dcp, attachment);
		dev_info(dcp->dev, "display mode " DRM_MODE_FMT " (timing %u, color %u) already active and showing\n",
			 DRM_MODE_ARG(&crtc_state->mode),
			 mode->timing_mode_id, mode->color_mode_id);
		atomic_set(&dcp->external_retries, 0);
		if (dcp->avep)
			dcp_v14_audio_on(dcp);
		return 0;
	}
	if (want_split && v14->ready_peer && !READ_ONCE(v14->split_closing)) {
		ret = dcp_v14_split_modeset_locked(v14, mode);
		if (!ret) {
			struct apple_dcp_v14 *h = v14->ready_peer;
			struct dcp_v14_split_slot *s;

			mutex_lock_nested(&h->lock, SINGLE_DEPTH_NESTING);
			scoped_guard(mutex, &split_peer_lock) {
				s = split_slot(dcp);
				if (!s || s->owner != v14 || s->granted_peer < 0 ||
				    v14->split_closing ||
				    generation != v14->split_generation ||
				    READ_ONCE(v14->failed) ||
				    READ_ONCE(v14->ready_peer->failed)) {
					ret = -ENOLINK;
				} else if (!h->mode_live) {
					ret = -EAGAIN;
				} else {
					v14->mode_timing = mode->timing_mode_id;
					v14->mode_color = mode->color_mode_id;
					v14->mode_swaps = 0;
					v14->mode_live = true;
					dcp_mode_set_valid(&dcp->mode_state, true);
				}
			}
			mutex_unlock(&h->lock);
		}
		mutex_unlock(&v14->lock);
		if (ret)
			split_stop(dcp, ret == -EAGAIN ? SPLIT_POWER_OFF : SPLIT_FAILED,
				   generation);
		goto out;
	}
	if (want_split || v14->split_role != DCP_V14_SPLIT_NONE || READ_ONCE(v14->split_closing)) {
		mutex_unlock(&v14->lock);
		ret = -EBUSY;
		goto out;
	}
	if (v14->powered && dcp_v14_set_power(v14, false))
		dev_warn(dcp->dev, "display did not power down before the mode change\n");
	if (READ_ONCE(v14->failed))
		ret = -EIO;
	if (!ret)
		ret = dcp_v14_set_mode(v14, mode->color_mode_id, mode->timing_mode_id);
	if (!ret)
		ret = dcp_v14_set_power(v14, true);
	/*
	 * The mode was set with the pipe off. A mode that needs DSC is then
	 * reset again ("pipe not enabled"), and the power-on only configures
	 * DSC: the firmware starts the timings in a mode set of its own, after
	 * the hotplug notification it sends itself, and drops a swap that
	 * reaches it before then without completing it, so A407 times out.
	 * Setting the mode once more with the pipe on starts the timings
	 * before the first swap.
	 */
	if (!ret)
		ret = dcp_v14_set_mode(v14, mode->color_mode_id, mode->timing_mode_id);
	/* No swap before the timings run; see dcp_v14_external_wait_normal(). */
	if (!ret)
		ret = dcp_v14_external_wait_normal(v14);
	if (!ret) {
		v14->panel_width = mode->mode.hdisplay;
		v14->panel_height = mode->mode.vdisplay;
		v14->mode_timing = mode->timing_mode_id;
		v14->mode_color = mode->color_mode_id;
		v14->mode_swaps = 0;
		ret = split_single_commit(dcp, attachment, true);
		v14->mode_live = !ret;
	}
	mutex_unlock(&v14->lock);
out:
	if (!want_split)
		split_single_end(dcp, attachment);
	dev_info(dcp->dev, "display mode " DRM_MODE_FMT " (timing %u, color %u): %d\n",
		 DRM_MODE_ARG(&crtc_state->mode), mode->timing_mode_id, mode->color_mode_id, ret);
	if (ret) {
		/*
		 * A mode that is gone, or a description that never settled:
		 * nothing was powered down, and the display goes on in its old
		 * mode. So does its audio; no plug event would bring it back
		 * if the retries fail too.
		 */
		if (audio_off && iomfb_v14_7_external_powered(dcp))
			dcp_v14_audio_on(dcp);
		dcp_external_retry(dcp, "display mode not set", ret, 500);
		return ret;
	}
	atomic_set(&dcp->external_retries, 0);
	/* A472 on: the sink's audio again. */
	if (dcp->avep)
		dcp_v14_audio_on(dcp);
	return 0;
}

int iomfb_v14_7_modeset(struct apple_dcp *dcp, struct drm_crtc_state *crtc_state)
{
	struct dcp_display_mode mode;

	if (dcp->external)
		return dcp_v14_external_modeset(dcp, crtc_state);
	/*
	 * The firmware keeps the timing it booted with, which every mode
	 * shares: the mode only decides whether swaps carry timing words.
	 */
	if (!lookup_mode(dcp, &crtc_state->mode, &mode))
		return -EINVAL;
	if (dcp->v14) {
		guard(mutex)(&dcp->v14->lock);
		dcp->v14->timed = !dcp->v14->locked_mode ||
				  drm_mode_vrefresh(&mode.mode) != 60;
	}
	scoped_guard(spinlock_irqsave, &dcp->mode_state.lock)
		dcp->mode_state.valid = true;
	return 0;
}

void iomfb_v14_7_flush(struct apple_dcp *dcp, struct drm_crtc *crtc,
		       struct drm_atomic_commit *state)
{
	struct drm_plane_state *p = drm_atomic_get_new_plane_state(state, crtc->primary);
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);
	struct drm_framebuffer *fb;
	u32 width = 0, height = 0;

	if (!p)
		p = crtc->primary->state;
	if (!cs)
		cs = crtc->state;
	fb = p && p->visible ? p->fb : NULL;
	if (fb)
		dcp_v14_plane_scanout_size(p, dcp->external, &width, &height);
	/*
	 * No swaps while an external display is off, unset, unplugged, or
	 * being described again.
	 */
	if (dcp->external && (!dcp->v14 || !READ_ONCE(dcp->v14->powered) ||
			      !dcp_v14_external_described(dcp->v14) ||
			      !READ_ONCE(dcp->mode_state.valid) || !dcp->connector ||
			      !READ_ONCE(dcp->connector->connected))) {
		dcp_drm_crtc_vblank(dcp->crtc);
		return;
	}
	if (!dcp->external)
		dcp_v14_configure_backlight(dcp);
	dcp->swap_start = ktime_get();
	if (dcp->v14 && dcp_v14_present(dcp->v14, fb, width, height, dcp->notch_height, cs)) {
		dcp_drm_crtc_page_flip(dcp, ktime_get());
		/*
		 * The swap completed: the framebuffers this commit and earlier
		 * ones displaced are no longer read. The session pins what it
		 * shows itself (active_fb).
		 */
		dcp_release_all_retained_framebuffers(dcp);
	} else {
		dcp_v14_cancel_event(dcp);
	}
}

void iomfb_v14_7_poweron(struct apple_dcp *dcp)
{
	/* The next present restores a level only after Linux has set one. */
	if (dcp->v14 && dcp_v14_bl_dpms_applies(dcp->v14, dcp))
		dcp_backlight_dpms(dcp, true);
}

void iomfb_v14_7_poweroff(struct apple_dcp *dcp)
{
	struct apple_dcp_v14 *v14 = dcp->v14;

	/* An external display is powered down; the next enable sets its mode again. */
	if (dcp->external) {
		split_single_cancel(dcp);
		/* Audio stops with the display, as dcp_poweroff() has it. */
		if (dcp->avep)
			av_service_disconnect(dcp);
		/* split_modeset: the helper stays on while it shows MAIN's right half. */
		if (v14 && READ_ONCE(v14->split_role) == DCP_V14_SPLIT_HELPER)
			return;
		if (v14 && v14->opened) {
			if (READ_ONCE(v14->reserved_helper) &&
			    split_stop(dcp, SPLIT_POWER_OFF, READ_ONCE(v14->split_generation)))
				return;
			mutex_lock(&v14->lock);
			if (v14->split_role == DCP_V14_SPLIT_NONE && !v14->split_power_uncertain &&
			    !READ_ONCE(v14->failed) && v14->powered &&
			    dcp_v14_set_power(v14, false))
				dev_warn(dcp->dev, "display did not power down\n");
			mutex_unlock(&v14->lock);
		}
		dcp_mode_invalidate(&dcp->mode_state);
		return;
	}
	/* Blank to black; the panel and the DCP stay powered. */
	if (v14 && v14->started)
		dcp_v14_blank(v14, dcp);
}

#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
#include "iomfb_v14_7_external_audio_test.c"
#include "iomfb_v14_7_external_modeset_test.c"
#include "iomfb_v14_7_shared_colors_test.c"
#include "iomfb_v14_7_normal_mode_test.c"
#include "iomfb_v14_7_split_rpc_test.c"
#include "iomfb_v14_7_backlight_test.c"
#include "iomfb_v14_7_backlight_lifetime_test.c"
#endif
