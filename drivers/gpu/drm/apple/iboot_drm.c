// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KMS of a DCP driven through the iBoot interface (DCP_FIRMWARE_IBOOT): a DRM
 * device of its own per DCP with one primary plane, CRTC, encoder and
 * connector. The firmware only takes width, height and refresh rate for a
 * mode and picks the timing itself; the modes come from the sink's EDID, or
 * from the firmware's list built with CVT.
 *
 * Framebuffers are shadow buffers copied by the CPU into the scanout
 * buffers, and a modeset only changes their geometry, as the bootloader
 * does. Changing the surface address between Linux buffers made later
 * modesets crash the firmware (IOMFB axi_rd_err), so the scanout buffers
 * are the only surfaces the firmware gets. There is no vblank interrupt.
 */

#include <kunit/static_stub.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/iosys-map.h>
#include <linux/module.h>
#include <linux/overflow.h>
#include <linux/slab.h>
#include <linux/soc/apple/rtkit.h>

#include <drm/display/drm_hdcp_helper.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_crtc_helper.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_format_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>
#include <drm/drm_vblank_helper.h>

#include "av.h"
#include "cec.h"
#include "dcp-hdcp-drv.h"
#include "dcp-internal.h"
#include "ibootep.h"
#include "iomfb_iboot.h"
#include "t8152_display.h"

DEFINE_DRM_GEM_DMA_FOPS(dcp_iboot_fops);

/*
 * Not the display subsystem's "apple": these DCPs take no direct scanout,
 * every frame is copied, so userspace must not treat them as that one.
 */
static const struct drm_driver dcp_iboot_drm_driver = {
	/*
	 * Frames are copied by the CPU, imported ones too: a compositor
	 * driving both displays imports one device's buffers into the other.
	 */
	DRM_GEM_DMA_DRIVER_OPS_VMAP,
	DRM_FBDEV_DMA_DRIVER_OPS,
	.name = "apple-dcpib",
	.desc = "Apple DCP (iBoot interface)",
	.major = 1,
	.minor = 0,
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &dcp_iboot_fops,
};

struct dcp_iboot *dcp_iboot_alloc(struct device *dev)
{
	return devm_drm_dev_alloc(dev, &dcp_iboot_drm_driver, struct dcp_iboot, drm);
}

const char *dcp_iboot_driver_name(void)
{
	return dcp_iboot_drm_driver.name;
}

static const u32 dcp_iboot_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
};

static int iboot_refresh(const struct iboot_timing_mode *t)
{
	return ((u64)le32_to_cpu(t->fps) + 0x8000ULL) >> 16;
}

static bool iboot_scanout_fits(const struct dcp_iboot *ib, u32 width, u32 height)
{
	u64 pitch = ALIGN((u64)width * 4, 64);
	u64 size;

	if (!width || !height)
		return false;
	if (pitch > U32_MAX || check_mul_overflow(pitch, (u64)height, &size))
		return false;
	return size <= ib->scan[0].size;
}

/*
 * Whether @t works: the link at the PHY's highest rate must carry it (24 bpp
 * plus about 12% blanking against rate x lanes x 0.8 for 8b/10b); a mode
 * beyond that only blanks the display.
 */
static bool iboot_mode_fits(struct dcp_iboot *ib, const struct iboot_timing_mode *t)
{
	const struct t8152_phy_ops *phy = ib->disp.phy;
	u32 width = le32_to_cpu(t->width);
	u32 height = le32_to_cpu(t->height);
	int refresh = iboot_refresh(t);
	/*
	 * The lanes the firmware may train, as GET_MAX_LANE_COUNT reports them:
	 * the USB-C route's. Not the last training's: a sink that replugs while
	 * the display is off is trained with a single lane.
	 */
	u32 lanes = (phy->max_lane_count ? phy->max_lane_count(&ib->disp) : 4) ?: 2;
	u64 link = (u64)phy->max_link_rate * 270000000ULL * lanes * 8 / 10;
	u64 pixels, bw;

	/* Hotplug may return modes larger than the buffers allocated at probe. */
	if (refresh <= 0 || !iboot_scanout_fits(ib, width, height))
		return false;
	if (check_mul_overflow((u64)width * height, (u64)refresh, &pixels) ||
	    check_mul_overflow(pixels, 24ULL * 112ULL, &bw))
		return false;
	return bw / 100 <= link;
}

/* @mode's refresh rate in 16.16, as drm_mode_vrefresh() computes it. */
static u32 iboot_mode_fps(const struct drm_display_mode *mode)
{
	u64 num = mul_u32_u32(mode->clock, 1000) << 16;
	u64 den = mul_u32_u32(mode->htotal, mode->vtotal);

	if (mode->flags & DRM_MODE_FLAG_INTERLACE)
		num *= 2;
	if (mode->flags & DRM_MODE_FLAG_DBLSCAN)
		den *= 2;
	if (mode->vscan > 1)
		den *= mode->vscan;
	return den ? DIV64_U64_ROUND_CLOSEST(num, den) : 0;
}

/*
 * The firmware mode for @mode: same size, refresh rate within 1 Hz (EDID's
 * 59.94 against the firmware's 60.00), the nearest one by the exact rate.
 * The firmware picks the timing from the rate, and next to the sink's
 * 2560x1440@59.951 (241.5 MHz) it lists a 60.000 standard mode that it
 * drives with CVT at 312.25 MHz, which the J873g's USB-C EV2780 rejects.
 */
static const struct iboot_timing_mode *
iboot_find_mode(struct dcp_iboot *ib, const struct drm_display_mode *mode)
{
	const struct iboot_timing_mode *best = NULL;
	u32 fps = iboot_mode_fps(mode);

	for (unsigned int i = 0; i < ib->nr_tmodes; i++) {
		const struct iboot_timing_mode *t = &ib->tmodes[i];

		if (!t->valid || le32_to_cpu(t->width) != mode->hdisplay ||
		    le32_to_cpu(t->height) != mode->vdisplay ||
		    abs_diff(le32_to_cpu(t->fps), fps) > 0x10000 ||
		    !iboot_mode_fits(ib, t))
			continue;
		if (!best || abs_diff(le32_to_cpu(t->fps), fps) <
			     abs_diff(le32_to_cpu(best->fps), fps))
			best = t;
	}
	return best;
}

/*
 * Valid, at most 32 bpp, the highest depth, then the lowest colorimetry,
 * encoding and EOTF, as the bootloader chooses. Deeper modes the HDMI
 * converter offers are refused by SET_MODE.
 */
static bool iboot_color_better(const struct iboot_color_mode *a,
			       const struct iboot_color_mode *b)
{
	u32 abpp = le32_to_cpu(a->bpp), bbpp = le32_to_cpu(b->bpp);
	bool afits = abpp <= 32, bfits = bbpp <= 32;

	if (!!a->valid != !!b->valid)
		return a->valid;
	if (afits != bfits)
		return afits;
	if (abpp != bbpp)
		return abpp > bbpp;
	if (a->colorimetry != b->colorimetry)
		return le32_to_cpu(a->colorimetry) < le32_to_cpu(b->colorimetry);
	if (a->encoding != b->encoding)
		return le32_to_cpu(a->encoding) < le32_to_cpu(b->encoding);
	return le32_to_cpu(a->eotf) < le32_to_cpu(b->eotf);
}

static const struct iboot_color_mode *iboot_find_color(struct dcp_iboot *ib)
{
	const struct iboot_color_mode *best = NULL;

	for (unsigned int i = 0; i < ib->nr_cmodes; i++)
		if (!best || iboot_color_better(&ib->cmodes[i], best))
			best = &ib->cmodes[i];
	return best && best->valid ? best : NULL;
}

static bool iboot_has_usable_modes(struct dcp_iboot *ib)
{
	const struct iboot_color_mode *c = iboot_find_color(ib);

	if (!c || le32_to_cpu(c->bpp) > 32)
		return false;

	for (unsigned int i = 0; i < ib->nr_tmodes; i++) {
		const struct iboot_timing_mode *t = &ib->tmodes[i];

		if (t->valid && iboot_mode_fits(ib, t))
			return true;
	}
	return false;
}

/*
 * A conservative console mode from 50 to 60 Hz, up to 1920x1080 on
 * USB-C. Userspace can select the larger modes, including 2560x1440@60,
 * after the sink's EDID is available.
 */
static const struct iboot_timing_mode *iboot_preferred(struct dcp_iboot *ib)
{
	const struct iboot_timing_mode *best = NULL;

	for (unsigned int i = 0; i < ib->nr_tmodes; i++) {
		const struct iboot_timing_mode *t = &ib->tmodes[i];

		/*
		 * Byte 0 bit 6 marks standard modes a converter adds on its own
		 * (the J873g PS190 lists 3840x2160 for a 2560x1440 monitor);
		 * the bootloader's largest mode skips them too.
		 */
		if (!t->valid || iboot_refresh(t) > 60 || iboot_refresh(t) < 50 ||
		    (t->flags[0] & 0x40) ||
		    (!ib->disp.hdmi && (le32_to_cpu(t->width) > 1920 ||
					le32_to_cpu(t->height) > 1080)) ||
		    !iboot_mode_fits(ib, t))
			continue;
		if (!best || (u64)le32_to_cpu(t->width) * le32_to_cpu(t->height) >
			     (u64)le32_to_cpu(best->width) * le32_to_cpu(best->height) ||
		    (t->width == best->width && t->height == best->height &&
		     le32_to_cpu(t->fps) > le32_to_cpu(best->fps)))
			best = t;
	}
	return best;
}

/*
 * The sink's EDID modes the firmware also has (mode_valid drops the rest),
 * the largest of them preferred: firmware modes the sink does not list,
 * such as 1400x1050 on the J873g EV2780, stay black.
 */
static int iboot_edid_get_modes(struct drm_connector *connector)
{
	struct dcp_iboot *ib = to_dcp_iboot(connector->dev);
	struct drm_display_mode *mode, *best = NULL;
	int count = drm_edid_connector_add_modes(connector);

	mutex_lock(&ib->lock);
	list_for_each_entry(mode, &connector->probed_modes, head) {
		mode->type &= ~DRM_MODE_TYPE_PREFERRED;
		if (!iboot_find_mode(ib, mode))
			continue;
		if (!best || mode->hdisplay * mode->vdisplay >
			     best->hdisplay * best->vdisplay ||
		    (mode->hdisplay * mode->vdisplay ==
			     best->hdisplay * best->vdisplay &&
		     drm_mode_vrefresh(mode) > drm_mode_vrefresh(best)))
			best = mode;
	}
	if (best)
		best->type |= DRM_MODE_TYPE_PREFERRED;
	mutex_unlock(&ib->lock);
	return count;
}

static int iboot_update_connector_edid(struct drm_connector *connector,
				       const struct drm_edid *edid);

static int iboot_connector_get_modes(struct drm_connector *connector)
{
	struct dcp_iboot *ib = to_dcp_iboot(connector->dev);
	const struct iboot_timing_mode *preferred;
	const struct drm_edid *edid;
	int count = 0;

	mutex_lock(&ib->lock);
	edid = drm_edid_dup(ib->edid);
	mutex_unlock(&ib->lock);

	iboot_update_connector_edid(connector, edid);
	av_audio_sink_changed(ib->dcp);
	if (edid) {
		count = iboot_edid_get_modes(connector);
		drm_edid_free(edid);
		return count;
	}

	/* Without an EDID, the firmware's list. */
	mutex_lock(&ib->lock);
	preferred = iboot_preferred(ib);
	for (unsigned int i = 0; i < ib->nr_tmodes; i++) {
		const struct iboot_timing_mode *t = &ib->tmodes[i];
		struct drm_display_mode *mode;

		if (!t->valid || !iboot_mode_fits(ib, t))
			continue;
		mode = drm_cvt_mode(connector->dev, le32_to_cpu(t->width),
				    le32_to_cpu(t->height), iboot_refresh(t),
				    false, false, false);
		if (!mode)
			continue;
		if (t == preferred)
			mode->type |= DRM_MODE_TYPE_PREFERRED;
		drm_mode_probed_add(connector, mode);
		count++;
	}
	mutex_unlock(&ib->lock);
	return count;
}

static enum drm_mode_status
iboot_connector_mode_valid(struct drm_connector *connector,
			   const struct drm_display_mode *mode)
{
	struct dcp_iboot *ib = to_dcp_iboot(connector->dev);
	bool found;

	mutex_lock(&ib->lock);
	found = !!iboot_find_mode(ib, mode);
	mutex_unlock(&ib->lock);
	return found ? MODE_OK : MODE_NOMODE;
}

static int iboot_connector_atomic_check(struct drm_connector *connector,
					struct drm_atomic_commit *state)
{
	dcp_hdcp_iboot_atomic_check(connector, state);
	return 0;
}

static const struct drm_connector_helper_funcs iboot_connector_helper = {
	.get_modes = iboot_connector_get_modes,
	.mode_valid = iboot_connector_mode_valid,
	.atomic_check = iboot_connector_atomic_check,
};

static int iboot_set_mode_locked(struct dcp_iboot *ib,
				 const struct iboot_timing_mode *t,
				 const struct iboot_color_mode *c);

/* With ib->lock held; queued work will observe the cleared pending slot. */
static void iboot_cancel_swap_locked(struct dcp_iboot *ib)
{
	hrtimer_cancel(&ib->swap_timer);
	ib->pending = -1;
}

/* Read the sink's EDID through the PHY, if it can, and keep it. */
void dcp_iboot_update_edid(struct dcp_iboot *ib)
{
	const struct drm_edid *edid = NULL;
	u8 *buf;
	int len;

	if (!ib->disp.phy->read_edid)
		return;
	buf = kzalloc(4 * EDID_LENGTH, GFP_KERNEL);
	if (!buf)
		return;
	len = ib->disp.phy->read_edid(&ib->disp, buf, 4 * EDID_LENGTH);
	if (len >= EDID_LENGTH) {
		edid = drm_edid_alloc(buf, len);
		if (edid && !drm_edid_valid(edid)) {
			drm_edid_free(edid);
			edid = NULL;
		}
	}
	if (!edid)
		dev_warn(ib->dcp->dev, "no EDID: %d\n", len);
	else
		dev_info(ib->dcp->dev, "EDID: %d bytes\n", len);
	drm_edid_free(ib->edid);
	ib->edid = edid;
	kfree(buf);
}

#define IBOOT_HDMI_REPROBE_DELAY	(2 * HZ)
#define IBOOT_HDMI_REPROBE_MAX		5

static int iboot_hpd_gpio_value(struct gpio_desc *hpd_gpio)
{
#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(iboot_hpd_gpio_value, hpd_gpio);
#endif
	return gpiod_get_value_cansleep(hpd_gpio);
}

static int iboot_dptx_disconnect(struct t8152_display *disp)
{
#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(iboot_dptx_disconnect, disp);
#endif
	return t8152_dptx_disconnect(disp, 0);
}

static int iboot_dptx_connect(struct t8152_display *disp)
{
#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(iboot_dptx_connect, disp);
#endif
	return t8152_dptx_connect(disp, 0);
}

static int iboot_dptx_set_hpd(struct t8152_display *disp, bool hpd)
{
#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(iboot_dptx_set_hpd, disp, hpd);
#endif
	return t8152_dptx_set_hpd(disp, 0, hpd);
}

static int iboot_wait_hpd(struct dcp_iboot *ib)
{
#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(iboot_wait_hpd, ib);
#endif
	return dcp_iboot_wait_hpd(ib);
}

static int iboot_get_modes(struct dcp_iboot *ib)
{
#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(iboot_get_modes, ib);
#endif
	return dcp_iboot_get_modes(ib);
}

static int iboot_set_power(struct apple_dcp *dcp, bool on)
{
#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(iboot_set_power, dcp, on);
#endif
	return ibootep_set_power(dcp, on);
}

static int iboot_wait_audio_idle(struct apple_dcp *dcp)
{
#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(iboot_wait_audio_idle, dcp);
#endif
	return dcp_iboot_wait_audio_dma_idle(dcp);
}

static void iboot_update_edid(struct dcp_iboot *ib)
{
#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(iboot_update_edid, ib);
#endif
	dcp_iboot_update_edid(ib);
}

static void iboot_cec_poll_edid(struct apple_dcp *dcp)
{
#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(iboot_cec_poll_edid, dcp);
#endif
	dcp_cec_poll_edid(dcp);
}

static void iboot_hdcp_link_changed(struct apple_dcp *dcp)
{
#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(iboot_hdcp_link_changed, dcp);
#endif
	dcp_hdcp_link_changed(dcp);
}

static void iboot_av_disconnect(struct apple_dcp *dcp)
{
#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(iboot_av_disconnect, dcp);
#endif
	av_service_disconnect(dcp);
}

static void iboot_schedule_hdmi_reprobe(struct dcp_iboot *ib,
					unsigned long delay)
{
#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(iboot_schedule_hdmi_reprobe, ib, delay);
#endif
	if (READ_ONCE(ib->ready))
		mod_delayed_work(system_freezable_wq, &ib->hpd_work, delay);
}

static void iboot_hdmi_mark_reprobe(struct dcp_iboot *ib)
{
	ib->nr_tmodes = 0;
	ib->nr_cmodes = 0;
	ib->hdmi_link_needs_recovery = true;
	ib->hdmi_reprobe_time = jiffies;
	if (ib->hdmi_reprobe_count < IBOOT_HDMI_REPROBE_MAX) {
		ib->hdmi_reprobe_count++;
		if (ib->hdmi_reprobe_count < IBOOT_HDMI_REPROBE_MAX)
			iboot_schedule_hdmi_reprobe(ib,
						    IBOOT_HDMI_REPROBE_DELAY);
	}
}

static enum drm_connector_status
iboot_connector_detect(struct drm_connector *connector, bool force)
{
	struct dcp_iboot *ib = to_dcp_iboot(connector->dev);
	struct t8152_display *disp = &ib->disp;
	struct apple_dcp *dcp = ib->dcp;
	enum drm_connector_status status;
	bool flipped = false;
	bool link_changed = false;
	bool hdmi_recover = false;
	int prev_hpd;
	int hpd;

	mutex_lock(&ib->lock);
	t8152_hdmi_port_poll(disp);
	if (disp->hpd_gpio) {
		hpd = iboot_hpd_gpio_value(disp->hpd_gpio);
	} else if (disp->phy->detect) {
		hpd = disp->phy->detect(disp, &flipped);
	} else {
		status = ib->nr_tmodes ? connector_status_connected :
					 connector_status_disconnected;
		goto out;
	}
	if (hpd < 0) {
		status = connector_status_unknown;
		goto out;
	}
	if (!hpd) {
		ib->hpd_bounce_count = 0;
		ib->hdmi_reprobe_count = 0;
		if (disp->hdmi && ib->hdmi_link_needs_recovery && !disp->hpd) {
			ib->hdmi_link_needs_recovery = false;
			ib->nr_tmodes = 0;
			ib->nr_cmodes = 0;
		}
	}
	if (disp->hpd_bounced) {
		disp->hpd_bounced = false;
		/*
		 * An asleep monitor waking up after we start driving video
		 * can emit a long HPD low->high pulse that clears its DPCD
		 * link state and expects retraining. Ignore pulses when idle
		 * (!powered || !mode_set) and rate-limit retries so a flaky
		 * sink cannot loop.
		 */
		if (hpd && disp->hpd && ib->powered && ib->mode_set) {
			if (time_after(jiffies, ib->hpd_bounce_time + 30 * HZ))
				ib->hpd_bounce_count = 0;
			if (ib->hpd_bounce_count < 2) {
				ib->hpd_bounce_count++;
				ib->hpd_bounce_time = jiffies;
				dev_info(dcp->dev,
					 "sink bounced HPD while active, reconnecting\n");
				disp->hpd = 0;
			}
		}
	}
	prev_hpd = disp->hpd;
	if (disp->hdmi && hpd && hpd != disp->hpd)
		ib->hdmi_reprobe_count = 0;
	if (disp->hdmi && hpd && ib->hdmi_link_needs_recovery) {
		if (hpd != disp->hpd || ib->hdmi_reprobe_count == 0) {
			hdmi_recover = true;
		} else if (ib->hdmi_reprobe_count < IBOOT_HDMI_REPROBE_MAX &&
			   time_after_eq(jiffies,
					 ib->hdmi_reprobe_time +
					 IBOOT_HDMI_REPROBE_DELAY)) {
			hdmi_recover = true;
		} else {
			status = connector_status_disconnected;
			goto out;
		}
	}
	if (hpd != disp->hpd || hdmi_recover) {
		dev_info(dcp->dev, "sink %s\n", hpd ? "plugged" : "unplugged");
		disp->hpd = hpd;
		link_changed = true;
		if (!hpd && disp->hdmi) {
			ib->hdmi_link_needs_recovery = false;
			ib->hdmi_reprobe_count = 0;
			ib->nr_tmodes = 0;
			ib->nr_cmodes = 0;
		}
		/*
		 * USB-C and inherited HDMI: reconnect DPTX and re-activate the
		 * PHY on plug or after deep sleep disconnected the link.
		 */
		if (disp->usbc || disp->hdmi) {
			if (!hpd || ib->powered || (disp->hdmi && prev_hpd)) {
				int pwret = 0;

				iboot_cancel_swap_locked(ib);
				if (iboot_dptx_disconnect(disp))
					dev_err(dcp->dev, "DPTX release failed\n");
				if (ib->powered || (!hpd && disp->usbc)) {
					pwret = iboot_wait_audio_idle(dcp);
					if (!pwret)
						pwret = iboot_set_power(dcp, false);
				}
				if (!pwret || !hpd) {
					int deact;

					ib->powered = false;
					ib->mode_set = false;
					deact = disp->phy->deactivate(disp);
					if (deact) {
						dev_err(dcp->dev,
							"PHY deactivate failed: %d\n",
							deact);
						if (disp->hdmi && hpd) {
							iboot_hdmi_mark_reprobe(ib);
						} else {
							disp->hpd = hpd ? 0 : 1;
							dcp_iboot_hpd_event(ib);
						}
						status = connector_status_disconnected;
						goto out;
					}
				}
			}
			/*
			 * A plug while the display stayed on (unplug and plug
			 * between two polls): start the PHY cold again, the
			 * new plug may come the other way round.
			 */
			if (hpd) {
				int deact = disp->phy->deactivate(disp);

				if (deact) {
					dev_err(dcp->dev,
						"PHY deactivate before plug failed: %d\n",
						deact);
					if (disp->hdmi) {
						iboot_hdmi_mark_reprobe(ib);
					} else {
						disp->hpd = 0;
						dcp_iboot_hpd_event(ib);
					}
					status = connector_status_disconnected;
					goto out;
				}
			}
			/* The sink may be on another port now. */
			if (hpd && disp->phy->select) {
				int sel = disp->phy->select(disp);

				if (sel) {
					dev_err(dcp->dev, "PHY select failed: %d\n", sel);
					disp->hpd = 0;
					dcp_iboot_hpd_event(ib);
					status = connector_status_disconnected;
					goto out;
				}
			}
			if (hpd && disp->phy->set_orientation)
				disp->phy->set_orientation(disp, flipped);
			/* The firmware talks AUX as soon as it sees HPD. */
			if (hpd) {
				int act = disp->phy->activate(disp);

				if (act) {
					if (act != -EBUSY)
						dev_err(dcp->dev,
							"PHY activation failed: %d\n",
							act);
					if (disp->hdmi) {
						iboot_hdmi_mark_reprobe(ib);
					} else {
						disp->hpd = 0;
						if (act == -EBUSY || act == -EAGAIN ||
						    act == -ETIMEDOUT)
							dcp_iboot_hpd_event(ib);
					}
					status = connector_status_disconnected;
					goto out;
				}
			}
			if (hpd && iboot_dptx_connect(disp))
				dev_err(dcp->dev, "DPTX connect failed\n");
			if (hpd && iboot_dptx_set_hpd(disp, true))
				dev_err(dcp->dev, "DPTX HPD update failed\n");
		}
		/* A new sink: the firmware reads its EDID, take the new lists. */
		if (hpd && (iboot_wait_hpd(ib) || iboot_get_modes(ib))) {
			dev_err(dcp->dev, "no modes from the new sink\n");
			ib->nr_tmodes = 0;
			ib->nr_cmodes = 0;
			if (disp->hdmi) {
				iboot_hdmi_mark_reprobe(ib);
			} else if (disp->usbc && !disp->on_hdmi &&
				   time_after(jiffies, ib->relink_time + 60 * HZ)) {
				/* A sleeping EIZO may need its link started anew. */
				ib->relink_time = jiffies;
				schedule_work(&ib->relink_work);
			}
		} else if (hpd && disp->hdmi) {
			if (iboot_has_usable_modes(ib)) {
				ib->hdmi_link_needs_recovery = false;
				ib->hdmi_reprobe_count = 0;
			} else {
				dev_err(dcp->dev, "incomplete mode list from the new sink\n");
				ib->nr_tmodes = 0;
				ib->nr_cmodes = 0;
				iboot_hdmi_mark_reprobe(ib);
			}
		}
		/*
		 * The EDID once the firmware has read it, so the sink's DDC
		 * answers, and before SET_MODE: reading it borrows the AUX path
		 * while the firmware does no AUX.
		 */
		if (hpd && ib->nr_tmodes) {
			iboot_update_edid(ib);
			if (disp->hdmi || disp->on_hdmi)
				iboot_cec_poll_edid(dcp);
		}
		/*
		 * A fast reconnect can finish before userspace disables the CRTC.
		 * Restore its requested state even though unplug powered it off.
		 */
		if (hpd && ib->enabled && ib->cur_mode.valid) {
			const struct iboot_timing_mode *t = NULL;
			const struct iboot_color_mode *c = iboot_find_color(ib);
			int ret = 0;

			for (unsigned int i = 0; i < ib->nr_tmodes; i++) {
				const struct iboot_timing_mode *candidate = &ib->tmodes[i];

				if (candidate->valid && candidate->width == ib->cur_mode.width &&
				    candidate->height == ib->cur_mode.height &&
				    candidate->fps == ib->cur_mode.fps) {
					t = candidate;
					if (!memcmp(candidate->flags, ib->cur_mode.flags,
						    sizeof(candidate->flags)))
						break;
				}
			}
			if (t && c && !ib->powered) {
				ret = ibootep_set_surface(dcp, ib->scan_dva[ib->front],
							  le32_to_cpu(t->width),
							  le32_to_cpu(t->height),
							  ALIGN(le32_to_cpu(t->width) * 4, 64));
				if (!ret)
					ret = iboot_set_power(dcp, true);
				ib->powered = !ret;
			}
			if (t && c && !ret)
				iboot_set_mode_locked(ib, t, c);
		}
	}
	status = hpd && (disp->hdmi ?
			 iboot_has_usable_modes(ib) && !ib->hdmi_link_needs_recovery :
			 !!ib->nr_tmodes) ?
			connector_status_connected : connector_status_disconnected;
out:
	mutex_unlock(&ib->lock);
	if (link_changed)
		iboot_hdcp_link_changed(dcp);
	if (status == connector_status_disconnected)
		iboot_av_disconnect(dcp);
	return status;
}

static const struct drm_connector_funcs iboot_connector_funcs = {
	.detect = iboot_connector_detect,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static int iboot_plane_atomic_check(struct drm_plane *plane,
				    struct drm_atomic_commit *state)
{
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	struct dcp_iboot *ib = to_dcp_iboot(plane->dev);
	struct drm_crtc_state *crtc_state = NULL;
	u32 width, height;
	int ret;

	if (new->crtc)
		crtc_state = drm_atomic_get_new_crtc_state(state, new->crtc);
	/* The surface fills the whole mode; no scaling or positioning. */
	ret = drm_atomic_helper_check_plane_state(new, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  false, false);
	if (ret || !new->visible)
		return ret;
	/* The helper clips src/dst; raw src_w/src_h may exceed the CRTC. */
	if ((new->src.x1 | new->src.y1 | new->src.x2 | new->src.y2) & 0xffff)
		return -EINVAL;
	width = drm_rect_width(&new->src) >> 16;
	height = drm_rect_height(&new->src) >> 16;
	return iboot_scanout_fits(ib, width, height) ? 0 : -EINVAL;
}

static void iboot_rect_grow(struct drm_rect *r, const struct drm_rect *add)
{
	if (!drm_rect_visible(r)) {
		*r = *add;
		return;
	}
	r->x1 = min(r->x1, add->x1);
	r->y1 = min(r->y1, add->y1);
	r->x2 = max(r->x2, add->x2);
	r->y2 = max(r->y2, add->y2);
}

/* The current mode's refresh period, from its exact 16.16 rate. */
static s64 iboot_period_ns(struct dcp_iboot *ib)
{
	u32 fps = le32_to_cpu(ib->cur_mode.fps);

	if (fps < (24 << 16))
		fps = 60 << 16;
	return div64_u64((u64)NSEC_PER_SEC << 16, fps);
}

/* Whether a frame may be shown: the display is on, set up and alive. */
static bool iboot_scanning_locked(struct dcp_iboot *ib)
{
	struct apple_rtkit *rtk = READ_ONCE(ib->dcp->rtk);

	return ib->powered && ib->mode_set && ib->disp.hpd && rtk &&
	       !apple_rtkit_is_crashed(rtk);
}

/* Show scan[buf]. Called with ib->lock held. */
static void iboot_swap_locked(struct dcp_iboot *ib, unsigned int buf, u32 w,
			      u32 h, u32 pitch)
{
	int ret;

	if (!iboot_scanning_locked(ib))
		return;

	/* The pipe must see the whole frame before it is swapped in. */
	wmb();
	ret = ibootep_set_surface(ib->dcp, ib->scan_dva[buf], w, h, pitch);
	if (ret) {
		/* Still on the old buffer, which misses this frame. */
		dev_err_ratelimited(ib->dcp->dev, "swap failed: %d\n", ret);
		ib->stale[ib->front] = DRM_RECT_INIT(0, 0, INT_MAX / 2, INT_MAX / 2);
		return;
	}
	ib->last_swap = ktime_get();
	ib->retired[ib->front] = ib->last_swap;
	ib->front = buf;
}

static void iboot_swap_work(struct work_struct *work)
{
	struct dcp_iboot *ib = container_of(work, struct dcp_iboot, swap_work);

	mutex_lock(&ib->lock);
	if (ib->pending >= 0) {
		iboot_swap_locked(ib, ib->pending, ib->pending_w,
				  ib->pending_h, ib->pending_pitch);
		ib->pending = -1;
	}
	mutex_unlock(&ib->lock);
}

static enum hrtimer_restart iboot_swap_timer(struct hrtimer *t)
{
	struct dcp_iboot *ib = container_of(t, struct dcp_iboot, swap_timer);

	queue_work(system_highpri_wq, &ib->swap_work);
	return HRTIMER_NORESTART;
}

/*
 * Copy the frame into a scanout buffer that is not on screen and show it.
 * That buffer already holds an older frame: copy this frame's damage and
 * what changed since that buffer was last written.
 *
 * SET_SURFACE returns before the pipe takes the buffer at its next frame
 * start, and there is no vblank interrupt. Several swaps within one refresh
 * let an older frame stay on screen (a cursor that jumps back), so swaps are
 * spaced one refresh apart: a frame that comes sooner waits in a pending
 * buffer, which a newer frame overwrites, and a timer swaps it in. The
 * commit itself never waits, so a client's next frame is not held up.
 */
static void iboot_plane_atomic_update(struct drm_plane *plane,
				      struct drm_atomic_commit *state)
{
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	struct drm_shadow_plane_state *shadow = to_drm_shadow_plane_state(new);
	struct dcp_iboot *ib = to_dcp_iboot(plane->dev);
	struct drm_framebuffer *fb = new->fb;
	struct drm_atomic_helper_damage_iter iter;
	struct drm_rect clip, source_clip, src, full, damage = { 0, 0, 0, 0 };
	unsigned int pitch, back;
	struct iosys_map dst;
	s64 period, since;

	if (!fb || !new->visible)
		return;
	src = DRM_RECT_INIT(new->src.x1 >> 16, new->src.y1 >> 16,
			    drm_rect_width(&new->src) >> 16,
			    drm_rect_height(&new->src) >> 16);
	full = DRM_RECT_INIT(0, 0, drm_rect_width(&src), drm_rect_height(&src));
	pitch = ALIGN(drm_rect_width(&full) * 4, 64);
	drm_atomic_helper_damage_iter_init(&iter, old, new);
	drm_atomic_for_each_plane_damage(&iter, &clip) {
		if (!drm_rect_intersect(&clip, &src))
			continue;
		drm_rect_translate(&clip, -src.x1, -src.y1);
		iboot_rect_grow(&damage, &clip);
	}
	if (!drm_rect_visible(&damage))
		return;

	mutex_lock(&ib->lock);
	if (!iboot_scanning_locked(ib))
		goto out;
	period = iboot_period_ns(ib);
	if (ib->pending >= 0) {
		back = ib->pending;
	} else {
		/* The other buffer that left the screen first. */
		unsigned int a = (ib->front + 1) % DCP_IBOOT_SCANOUT_BUFS;
		unsigned int b = (ib->front + 2) % DCP_IBOOT_SCANOUT_BUFS;
		s64 wait;

		back = ktime_before(ib->retired[a], ib->retired[b]) ? a : b;
		/* Off screen for a full refresh: only after a mode change. */
		wait = period - ktime_to_ns(ktime_sub(ktime_get(), ib->retired[back]));
		if (ib->mode_set && wait > 0)
			usleep_range(div_s64(wait, NSEC_PER_USEC),
				     div_s64(wait, NSEC_PER_USEC) + 100);
	}
	clip = ib->stale[back];
	iboot_rect_grow(&clip, &damage);
	if (drm_rect_intersect(&clip, &full)) {
		iosys_map_set_vaddr(&dst, ib->scan_wc[back]);
		iosys_map_incr(&dst, drm_fb_clip_offset(pitch, fb->format, &clip));
		source_clip = clip;
		drm_rect_translate(&source_clip, src.x1, src.y1);
		drm_fb_memcpy(&dst, &pitch, shadow->data, fb, &source_clip);
	}
	ib->stale[back] = (struct drm_rect){ 0, 0, 0, 0 };
	for (unsigned int i = 0; i < DCP_IBOOT_SCANOUT_BUFS; i++)
		if (i != back)
			iboot_rect_grow(&ib->stale[i], &damage);
	if (back == ib->front)
		goto out;

	since = ktime_to_ns(ktime_sub(ktime_get(), ib->last_swap));
	if (ib->pending < 0 && (!ib->mode_set || since >= period)) {
		iboot_swap_locked(ib, back, drm_rect_width(&full),
				  drm_rect_height(&full), pitch);
		goto out;
	}
	ib->pending_w = drm_rect_width(&full);
	ib->pending_h = drm_rect_height(&full);
	ib->pending_pitch = pitch;
	if (ib->pending < 0) {
		ib->pending = back;
		hrtimer_start(&ib->swap_timer, ktime_add_ns(ib->last_swap, period),
			      HRTIMER_MODE_ABS);
	}
out:
	mutex_unlock(&ib->lock);
}

static const struct drm_plane_helper_funcs iboot_plane_helper = {
	DRM_GEM_SHADOW_PLANE_HELPER_FUNCS,
	.atomic_check = iboot_plane_atomic_check,
	.atomic_update = iboot_plane_atomic_update,
};

static const struct drm_plane_funcs iboot_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	DRM_GEM_SHADOW_PLANE_FUNCS,
};

static int iboot_crtc_atomic_check(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	struct drm_crtc_state *new = drm_atomic_get_new_crtc_state(state, crtc);
	struct dcp_iboot *ib = to_dcp_iboot(crtc->dev);

	/*
	 * No vblank interrupt: page-flip events come from a timer at the
	 * mode's refresh rate (drm_vblank_helper), so a compositor and its
	 * clients render once per refresh instead of as fast as commits
	 * complete. A commit that leaves the CRTC off gets no flush
	 * (commit_tail_rpm flushes active CRTCs only), so its event goes out
	 * at once, as before.
	 */
	new->no_vblank = !new->active;
	if (new->enable) {
		bool found;

		mutex_lock(&ib->lock);
		found = !!iboot_find_mode(ib, &new->mode);
		mutex_unlock(&ib->lock);
		if (!found)
			return -EINVAL;
	}
	return 0;
}

/* SET_MODE, then the scanout buffer with the new mode's geometry. */
static int iboot_set_mode_locked(struct dcp_iboot *ib,
				 const struct iboot_timing_mode *t,
				 const struct iboot_color_mode *c)
{
	int ret;

	/*
	 * Right after power on the firmware may still train the link, and it
	 * fails SET_MODE with an error status until the link is up. It sends
	 * no message once it is: the DPTX calls it makes while training (link
	 * configuration, rate, lane count) have no last one, and a sink can
	 * be trained twice in a row. So SET_MODE is retried. In the traced
	 * J873g modesets the link was up 76 to 229 ms after power on; one
	 * failed SET_MODE takes about 200 ms itself, so 200 ms between tries
	 * cover a second training, and five tries give up after about two
	 * seconds. On USB-C the DP alt mode reentry below takes over then.
	 */
	for (int i = 0; i < 5; i++) {
		ret = ibootep_set_mode(ib->dcp, t, c);
		if (ret != -EIO)
			break;
		msleep(200);
	}
	if (ret) {
		dev_err(ib->dcp->dev, "set_mode failed: %d\n", ret);
		/*
		 * USB-C: a sink that no longer answers AUX (seen after the
		 * monitor's deep sleep) is connected anew: its link is
		 * released, and the plug that follows starts the PHY cold
		 * and sets the mode again. At most once a minute, so a dead
		 * sink does not loop.
		 */
		if (ib->disp.usbc && !ib->disp.on_hdmi &&
		    time_after(jiffies, ib->relink_time + 60 * HZ)) {
			ib->cur_mode = *t;
			ib->mode_failed = true;
			ib->relink_time = jiffies;
			schedule_work(&ib->relink_work);
		}
		return ret;
	}
	ib->cur_mode = *t;
	ib->mode_set = true;
	ib->mode_failed = false;
	/* The buffers hold the old geometry: the next frame is copied whole. */
	for (unsigned int i = 0; i < DCP_IBOOT_SCANOUT_BUFS; i++)
		ib->stale[i] = DRM_RECT_INIT(0, 0, INT_MAX / 2, INT_MAX / 2);
	/* A pending frame has the old geometry. */
	iboot_cancel_swap_locked(ib);
	/* As the bootloader swaps after a modeset. */
	ret = ibootep_set_surface(ib->dcp, ib->scan_dva[ib->front],
				  le32_to_cpu(t->width), le32_to_cpu(t->height),
				  ALIGN(le32_to_cpu(t->width) * 4, 64));
	if (ret)
		dev_err(ib->dcp->dev, "set_surface failed: %d\n", ret);
	return ret;
}

/*
 * The boot mode again: a display powered on without SET_MODE counts as idle
 * to the firmware's AV stack, which powers the link off after 30 s.
 */
int dcp_iboot_set_boot_mode(struct dcp_iboot *ib)
{
	const struct iboot_timing_mode *best = NULL;
	const struct iboot_color_mode *c;
	int ret = -ENOENT;

	mutex_lock(&ib->lock);
	for (unsigned int i = 0; i < ib->nr_tmodes; i++) {
		const struct iboot_timing_mode *t = &ib->tmodes[i];

		if (!t->valid || le32_to_cpu(t->width) != ib->boot_w ||
		    le32_to_cpu(t->height) != ib->boot_h ||
		    iboot_refresh(t) > 60)
			continue;
		if (!best || le32_to_cpu(t->fps) > le32_to_cpu(best->fps))
			best = t;
	}
	c = iboot_find_color(ib);
	if (best && c)
		ret = iboot_set_mode_locked(ib, best, c);
	mutex_unlock(&ib->lock);
	return ret;
}

/*
 * The DCPAV service starts the firmware's idle power off timer when its video
 * interface comes up: until a SET_MODE follows, it counts the powered-on
 * display as idle and takes the link down 30 s later. The probe's SET_MODE
 * comes before the interface starts, so one follows it here.
 */
void dcp_iboot_reset_mode(struct dcp_iboot *ib)
{
	const struct iboot_color_mode *c;

	mutex_lock(&ib->lock);
	c = iboot_find_color(ib);
	if (c && ib->powered && ib->mode_set)
		iboot_set_mode_locked(ib, &ib->cur_mode, c);
	mutex_unlock(&ib->lock);
}

/*
 * From the AFK receive work of the DPAV endpoint: let the firmware finish
 * opening the interface before the SET_MODE, which waits for a reply that
 * another endpoint's receive work completes.
 */
void dcp_iboot_av_started(struct dcp_iboot *ib)
{
	queue_delayed_work(system_percpu_wq, &ib->av_work, msecs_to_jiffies(1000));
}

static void iboot_crtc_atomic_enable(struct drm_crtc *crtc,
				     struct drm_atomic_commit *state)
{
	struct drm_crtc_state *new = drm_atomic_get_new_crtc_state(state, crtc);
	struct dcp_iboot *ib = to_dcp_iboot(crtc->dev);
	struct apple_dcp *dcp = ib->dcp;
	const struct iboot_timing_mode *t;
	const struct iboot_color_mode *c;
	bool connect_audio = false;
	int ret;

	mutex_lock(&ib->lock);
	t = iboot_find_mode(ib, &new->mode);
	c = iboot_find_color(ib);
	if (!t || !c)
		goto out;
	ib->enabled = true;
	if (!ib->powered) {
		/* The PHY starts cold first; the firmware then trains. */
		ret = ib->disp.phy->activate(&ib->disp);
		if (ret) {
			dev_err(dcp->dev, "PHY activation failed: %d\n", ret);
			goto out;
		}
		/* A pipe powered on without a surface fetches from a null base. */
		ret = ibootep_set_surface(dcp, ib->scan_dva[ib->front],
					  le32_to_cpu(t->width), le32_to_cpu(t->height),
					  ALIGN(le32_to_cpu(t->width) * 4, 64));
		if (ret) {
			dev_err(dcp->dev, "set_surface failed: %d\n", ret);
			goto out;
		}
		ret = ibootep_set_power(dcp, true);
		if (ret) {
			dev_err(dcp->dev, "set_power failed: %d\n", ret);
			goto out;
		}
		ib->powered = true;
	}
	if (ib->mode_set && !memcmp(t, &ib->cur_mode, sizeof(*t))) {
		connect_audio = true;
		goto out;
	}
	dev_info(dcp->dev, "modeset %ux%u@%d\n", le32_to_cpu(t->width),
		 le32_to_cpu(t->height), iboot_refresh(t));
	/*
	 * As the bootloader configures a display: query the sink and both mode
	 * lists again before SET_MODE, and look the mode up in the fresh list.
	 * The DPTX port stays connected; reconnecting it here drops the link
	 * and the HDMI firmware then fails SET_MODE.
	 */
	ret = ibootep_set_power(dcp, true);
	if (!ret)
		ret = ibootep_get_hpd(dcp, NULL, NULL) < 0;
	if (!ret)
		ret = dcp_iboot_get_modes(ib);
	if (ret)
		dev_err(dcp->dev, "refreshing the modes failed: %d\n", ret);
	t = iboot_find_mode(ib, &new->mode);
	c = iboot_find_color(ib);
	if (!t || !c)
		goto out;
	if (!iboot_set_mode_locked(ib, t, c)) {
		ib->hpd_bounce_count = 0;
		connect_audio = true;
	}
out:
	mutex_unlock(&ib->lock);
	if (connect_audio)
		av_service_connect(dcp);
	drm_crtc_vblank_on(crtc);
}

static void iboot_crtc_atomic_disable(struct drm_crtc *crtc,
				      struct drm_atomic_commit *state)
{
	struct drm_crtc_state *new = drm_atomic_get_new_crtc_state(state, crtc);
	struct dcp_iboot *ib = to_dcp_iboot(crtc->dev);
	int ret, idx;

	drm_crtc_vblank_off(crtc);
	/* A mode change: SET_MODE alone switches, as before. */
	if (new->active) {
		dcp_hdcp_link_changed(ib->dcp);
		return;
	}
	/*
	 * After an unbind the firmware session is retained as it is, and the
	 * shutdown commit only releases the state.
	 */
	if (!drm_dev_enter(crtc->dev, &idx))
		return;
	/*
	 * Display off (DPMS, blanking): end any active HDCP session before
	 * powering down the pipe so the monitor sleeps cleanly.
	 */
	dcp_hdcp_quiesce(ib->dcp);
	mutex_lock(&ib->lock);
	ib->enabled = false;
	iboot_cancel_swap_locked(ib);
	if (ib->powered) {
		ret = dcp_iboot_wait_audio_dma_idle(ib->dcp);
		if (!ret)
			ret = ibootep_set_power(ib->dcp, false);
		if (ret) {
			dev_err(ib->dcp->dev, "set_power off failed: %d\n", ret);
		} else {
			dev_info(ib->dcp->dev, "display off\n");
			/* Nothing scans out: power the PHY down as well. */
			{
				int deact = ib->disp.phy->deactivate(&ib->disp);

				if (deact)
					dev_err(ib->dcp->dev,
						"PHY deactivate failed: %d\n",
						deact);
				else
					ib->disp.port[0].link_rate = 0;
			}
		}
		ib->powered = !!ret;
		ib->mode_set = false;
	}
	mutex_unlock(&ib->lock);
	av_service_disconnect(ib->dcp);
	drm_dev_exit(idx);
}

static const struct drm_crtc_helper_funcs iboot_crtc_helper = {
	.atomic_check = iboot_crtc_atomic_check,
	.atomic_flush = drm_crtc_vblank_atomic_flush,
	.atomic_enable = iboot_crtc_atomic_enable,
	.atomic_disable = iboot_crtc_atomic_disable,
};

static const struct drm_crtc_funcs iboot_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	DRM_CRTC_VBLANK_TIMER_FUNCS,
};

static const struct drm_encoder_funcs iboot_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static void iboot_atomic_commit_tail(struct drm_atomic_commit *state)
{
	drm_atomic_helper_commit_tail_rpm(state);
	dcp_hdcp_iboot_commit(state);
}

/* Modeset before the plane update, which copies at the new geometry. */
static const struct drm_mode_config_helper_funcs iboot_mode_config_helpers = {
	.atomic_commit_tail = iboot_atomic_commit_tail,
};

static const struct drm_mode_config_funcs iboot_mode_config_funcs = {
	/* fbdev writes reach the scanout buffer through the dirty damage */
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/*
 * Release the link of a USB-C sink that does not answer, and have the port's
 * sink plugged again: the port's Type-C state still shows it, so the next
 * look at the ports connects it as a new one.
 */
#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
static struct dcp_iboot *iboot_test_target;
static int (*iboot_test_relink_release_hw)(struct dcp_iboot *ib);
static int (*iboot_test_update_edid_hook)(struct drm_connector *connector,
					  const struct drm_edid *edid);
#endif

static int iboot_update_connector_edid(struct drm_connector *connector,
				       const struct drm_edid *edid)
{
#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	int (*hook)(struct drm_connector *connector,
		    const struct drm_edid *edid);
	struct dcp_iboot *target;

	/* Pairs with smp_store_release() when arming the KUnit hook. */
	hook = smp_load_acquire(&iboot_test_update_edid_hook);
	target = READ_ONCE(iboot_test_target);
	if (hook && target && connector == &target->connector)
		return hook(connector, edid);
#endif
	return drm_edid_connector_update(connector, edid);
}

static int iboot_relink_release_hw(struct dcp_iboot *ib)
{
	struct t8152_display *disp = &ib->disp;
	int ret;

#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	int (*hook)(struct dcp_iboot *ib);
	struct dcp_iboot *target;

	/* Pairs with smp_store_release() when arming the KUnit hook. */
	hook = smp_load_acquire(&iboot_test_relink_release_hw);
	target = READ_ONCE(iboot_test_target);
	if (hook && ib && ib == target)
		return hook(ib);
#endif
	ret = t8152_dptx_disconnect(disp, 0);
	if (!ret)
		ret = dcp_iboot_wait_audio_dma_idle(ib->dcp);
	if (!ret)
		ret = ibootep_set_power(ib->dcp, false);
	if (!ret) {
		ib->powered = false;
		ib->mode_set = false;
		ret = disp->phy->deactivate(disp);
	}
	return ret;
}

static void iboot_notify_hotplug(struct dcp_iboot *ib)
{
#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	/* Pairs with smp_store_release() when arming the KUnit hook. */
	if (smp_load_acquire(&iboot_test_relink_release_hw) &&
	    ib && ib == READ_ONCE(iboot_test_target))
		return;
#endif
	drm_kms_helper_hotplug_event(&ib->drm);
}

static void iboot_relink_work(struct work_struct *work)
{
	struct dcp_iboot *ib = container_of(work, struct dcp_iboot, relink_work);
	struct t8152_display *disp = &ib->disp;
	int ret;

	dev_info(ib->dcp->dev, "USB-C sink does not answer, connecting it again\n");
	mutex_lock(&ib->lock);
	iboot_cancel_swap_locked(ib);
	ret = iboot_relink_release_hw(ib);
	if (ret) {
		mutex_unlock(&ib->lock);
		dev_err(ib->dcp->dev, "cannot release old DP link: %d\n", ret);
		return;
	}
	disp->hpd = 0;
	mutex_unlock(&ib->lock);
	iboot_notify_hotplug(ib);
	dcp_iboot_hpd_event(ib);
}

static void iboot_hpd_work(struct work_struct *work)
{
	struct dcp_iboot *ib = container_of(to_delayed_work(work), struct dcp_iboot,
					    hpd_work);

	if (!READ_ONCE(ib->ready))
		return;
	drm_helper_hpd_irq_event(&ib->drm);
	/*
	 * USB-C changes come from the ports' display switches. The HDMI port's
	 * HPD line has no interrupt: poll it while this DCP can take the port.
	 */
	if (READ_ONCE(ib->ready) && ib->disp.hdmi_port)
		queue_delayed_work(system_freezable_wq, &ib->hpd_work,
				   msecs_to_jiffies(250));
}

/*
 * A USB-C port's Type-C state changed: look at the ports shortly. A HPD pulse
 * the port driver learns of after the fact comes as HPD low and high at once;
 * the delay takes both together.
 */
void dcp_iboot_hpd_event(struct dcp_iboot *ib)
{
	if (READ_ONCE(ib->ready))
		mod_delayed_work(system_freezable_wq, &ib->hpd_work,
				 msecs_to_jiffies(100));
}

void dcp_iboot_kms_stop(struct dcp_iboot *ib)
{
	if (!ib->kms_work_ready)
		return;

	WRITE_ONCE(ib->ready, false);
	/*
	 * hpd_work may schedule relink_work via connector detection and
	 * relink_work invokes dcp_iboot_hpd_event(). Stop hpd_work, drain
	 * relink_work, then cancel hpd_work again so neither can remain armed.
	 */
	cancel_delayed_work_sync(&ib->hpd_work);
	cancel_work_sync(&ib->relink_work);
	cancel_delayed_work_sync(&ib->hpd_work);
	hrtimer_cancel(&ib->swap_timer);
	cancel_work_sync(&ib->swap_work);
}

static void iboot_swap_stop(void *data)
{
	dcp_iboot_kms_stop(data);
}

int dcp_iboot_kms_init(struct dcp_iboot *ib)
{
	struct drm_device *drm = &ib->drm;
	u32 max_w = 3840, max_h = 2160;
	int ret;

	ib->pending = -1;
	INIT_WORK(&ib->swap_work, iboot_swap_work);
	INIT_WORK(&ib->relink_work, iboot_relink_work);
	INIT_DELAYED_WORK(&ib->hpd_work, iboot_hpd_work);
	hrtimer_setup(&ib->swap_timer, iboot_swap_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_ABS);
	ib->kms_work_ready = true;
	ret = devm_add_action_or_reset(ib->dcp->dev, iboot_swap_stop, ib);
	if (ret)
		return ret;

	for (unsigned int i = 0; i < ib->nr_tmodes; i++) {
		max_w = max(max_w, le32_to_cpu(ib->tmodes[i].width));
		max_h = max(max_h, le32_to_cpu(ib->tmodes[i].height));
	}

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	ib->relink_time = jiffies - 61 * HZ;

	drm->mode_config.min_width = 320;
	drm->mode_config.min_height = 240;
	drm->mode_config.max_width = max_w;
	drm->mode_config.max_height = max_h;
	drm->mode_config.preferred_depth = 24;
	drm->mode_config.funcs = &iboot_mode_config_funcs;
	drm->mode_config.helper_private = &iboot_mode_config_helpers;

	ret = drm_universal_plane_init(drm, &ib->plane, 0, &iboot_plane_funcs,
				       dcp_iboot_formats, ARRAY_SIZE(dcp_iboot_formats),
				       NULL, DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&ib->plane, &iboot_plane_helper);
	drm_plane_enable_fb_damage_clips(&ib->plane);
	/* Frames go out opaque, ARGB8888 ones too. */
	ret = drm_plane_create_blend_mode_property(&ib->plane,
						   BIT(DRM_MODE_BLEND_PIXEL_NONE));
	if (ret)
		return ret;

	ret = drm_crtc_init_with_planes(drm, &ib->crtc, &ib->plane, NULL,
					&iboot_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&ib->crtc, &iboot_crtc_helper);

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;

	ret = drm_encoder_init(drm, &ib->encoder, &iboot_encoder_funcs,
			       DRM_MODE_ENCODER_TMDS, NULL);
	if (ret)
		return ret;
	ib->encoder.possible_crtcs = drm_crtc_mask(&ib->crtc);

	ret = drm_connector_init(drm, &ib->connector, &iboot_connector_funcs,
				 ib->disp.hdmi ? DRM_MODE_CONNECTOR_HDMIA :
						 DRM_MODE_CONNECTOR_DisplayPort);
	if (ret)
		return ret;
	drm_connector_helper_add(&ib->connector, &iboot_connector_helper);
	if (ib->disp.hpd_gpio || ib->disp.usbc)
		ib->connector.polled = DRM_CONNECTOR_POLL_CONNECT |
				       DRM_CONNECTOR_POLL_DISCONNECT |
				       (ib->disp.hdmi ? DRM_CONNECTOR_POLL_HPD : 0);
	if (ib->disp.usbc)
		ib->connector.polled = DRM_CONNECTOR_POLL_HPD;
	ret = drm_connector_attach_encoder(&ib->connector, &ib->encoder);
	if (ret)
		return ret;
	ret = dcp_hdcp_attach_iboot(ib);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);
	return 0;
}

#if IS_REACHABLE(CONFIG_DRM_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
/*
 * KUnit tests for Apple DCP iBoot KMS mode validation, teardown ordering,
 * and EDID/mode-list locking.
 */

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/completion.h>
#include <drm/drm_modeset_lock.h>

static u32 iboot_test_max_lanes_4(struct t8152_display *disp)
{
	return 4;
}

static const struct t8152_phy_ops iboot_test_phy_ops = {
	.max_lane_count = iboot_test_max_lanes_4,
	.max_link_rate = 40,
};

struct iboot_test_ctx {
	struct dcp_iboot *ib;
	struct apple_dcp dcp;
	struct completion relink_entered;
	struct work_struct probe_work;
	struct completion probe_done;
	struct drm_display_mode mode;
	struct drm_atomic_commit *atomic_state;
	enum drm_mode_status mode_status;
	int check_ret;
	int get_modes_ret;
	const struct drm_edid *seen_edid;
	u8 seen_edid_product_lo;
	bool saw_edid_while_locked;
	bool probe_work_init;
};

static struct iboot_test_ctx *iboot_test_active;

static void iboot_test_cleanup_ctx(void *data)
{
	struct iboot_test_ctx *tctx = data;
	struct dcp_iboot *ib = tctx->ib;

	if (tctx->probe_work_init)
		cancel_work_sync(&tctx->probe_work);
	if (ib && ib->kms_work_ready) {
		WRITE_ONCE(ib->ready, false);
		cancel_delayed_work_sync(&ib->hpd_work);
		cancel_work_sync(&ib->relink_work);
		cancel_delayed_work_sync(&ib->hpd_work);
		hrtimer_cancel(&ib->swap_timer);
		cancel_work_sync(&ib->swap_work);
	}
	if (!ib || READ_ONCE(iboot_test_target) == ib) {
		WRITE_ONCE(iboot_test_relink_release_hw, NULL);
		WRITE_ONCE(iboot_test_update_edid_hook, NULL);
		/* Ensure hooks are cleared before clearing the target pointer. */
		smp_wmb();
		WRITE_ONCE(iboot_test_target, NULL);
		WRITE_ONCE(iboot_test_active, NULL);
	}
	if (ib) {
		drm_edid_free(ib->edid);
		ib->edid = NULL;
	}
}

static struct iboot_test_ctx *iboot_test_alloc_ctx(struct kunit *test,
						   const char *name)
{
	struct iboot_test_ctx *tctx;
	struct device *dev;
	struct dcp_iboot *ib;
	int ret;

	dev = kunit_device_register(test, name);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	tctx = kunit_kzalloc(test, sizeof(*tctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, tctx);

	ib = dcp_iboot_alloc(dev);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ib);

	tctx->ib = ib;
	tctx->dcp.dev = dev;
	ib->dcp = &tctx->dcp;
	ib->disp.dev = dev;
	ib->disp.dcp = &tctx->dcp;
	ib->disp.phy = &iboot_test_phy_ops;
	mutex_init(&ib->lock);

	ret = kunit_add_action_or_reset(test, iboot_test_cleanup_ctx, tctx);
	KUNIT_ASSERT_EQ(test, ret, 0);

	return tctx;
}

static void iboot_test_refresh_u32_overflow(struct kunit *test)
{
	struct iboot_timing_mode t = {};

	t.fps = cpu_to_le32(60U << 16);
	KUNIT_EXPECT_EQ(test, iboot_refresh(&t), 60);

	t.fps = cpu_to_le32(0x003bf0a4U); /* ~59.94 Hz */
	KUNIT_EXPECT_EQ(test, iboot_refresh(&t), 60);

	/*
	 * Near-U32_MAX 16.16 fixed-point fps must round to 65536 without
	 * overflowing 32-bit addition and wrapping to 0 Hz.
	 */
	t.fps = cpu_to_le32(0xffff8000U);
	KUNIT_EXPECT_EQ(test, iboot_refresh(&t), 65536);
}

static void iboot_test_mode_fits_overflow_and_zero(struct kunit *test)
{
	struct iboot_test_ctx *tctx = iboot_test_alloc_ctx(test, "iboot-fit");
	struct dcp_iboot *ib = tctx->ib;
	struct iboot_timing_mode t = {};

	ib->scan[0].size = 3840ULL * 2160ULL * 4ULL;

	/* Sanity: a normal 2560x1440@60 mode fits scanout and link. */
	t.valid = cpu_to_le32(1);
	t.width = cpu_to_le32(2560);
	t.height = cpu_to_le32(1440);
	t.fps = cpu_to_le32(60U << 16);
	KUNIT_EXPECT_TRUE(test, iboot_mode_fits(ib, &t));

	/* u32 width * 4 wraps to 0 (0x40000000 * 4 == 0). */
	t.width = cpu_to_le32(0x40000000U);
	t.height = cpu_to_le32(1);
	t.fps = cpu_to_le32(1U << 16);
	KUNIT_EXPECT_FALSE(test, iboot_mode_fits(ib, &t));

	/* u32 width * 4 wraps to 4 -> ALIGN(4, 64) == 64. */
	t.width = cpu_to_le32(0x40000001U);
	t.height = cpu_to_le32(1);
	t.fps = cpu_to_le32(1U << 16);
	KUNIT_EXPECT_FALSE(test, iboot_mode_fits(ib, &t));

	/* Zero dimensions and zero/wrapped refresh must be rejected. */
	t.width = cpu_to_le32(0);
	t.height = cpu_to_le32(1080);
	t.fps = cpu_to_le32(60U << 16);
	KUNIT_EXPECT_FALSE(test, iboot_mode_fits(ib, &t));

	t.width = cpu_to_le32(1920);
	t.height = cpu_to_le32(0);
	t.fps = cpu_to_le32(60U << 16);
	KUNIT_EXPECT_FALSE(test, iboot_mode_fits(ib, &t));

	t.width = cpu_to_le32(1920);
	t.height = cpu_to_le32(1080);
	t.fps = cpu_to_le32(0);
	KUNIT_EXPECT_FALSE(test, iboot_mode_fits(ib, &t));

	t.fps = cpu_to_le32(0xffff8000U);
	KUNIT_EXPECT_FALSE(test, iboot_mode_fits(ib, &t));

	/*
	 * u64 bandwidth wrap: width=2^22, height=2^20, refresh=2^15 gives
	 * pixels=2^57, so pixels * 24 * 112 == 21 * 2^64 == 0 (mod 2^64).
	 */
	ib->scan[0].size = SIZE_MAX;
	t.width = cpu_to_le32(1U << 22);
	t.height = cpu_to_le32(1U << 20);
	t.fps = cpu_to_le32(32768U << 16);
	KUNIT_EXPECT_FALSE(test, iboot_mode_fits(ib, &t));
}

static int iboot_test_slow_relink_release(struct dcp_iboot *ib)
{
	struct iboot_test_ctx *tctx = READ_ONCE(iboot_test_active);

	if (tctx)
		complete(&tctx->relink_entered);
	msleep(50);
	return 0;
}

static void iboot_test_kms_stop_drains_relink_and_hpd(struct kunit *test)
{
	struct iboot_test_ctx *tctx = iboot_test_alloc_ctx(test, "iboot-stop");
	struct dcp_iboot *ib = tctx->ib;

	bool ready, hpd_pending;

	init_completion(&tctx->relink_entered);
	ib->pending = -1;
	INIT_WORK(&ib->swap_work, iboot_swap_work);
	INIT_WORK(&ib->relink_work, iboot_relink_work);
	INIT_DELAYED_WORK(&ib->hpd_work, iboot_hpd_work);
	hrtimer_setup(&ib->swap_timer, iboot_swap_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_ABS);
	ib->kms_work_ready = true;
	WRITE_ONCE(ib->ready, true);

	WRITE_ONCE(iboot_test_target, ib);
	WRITE_ONCE(iboot_test_active, tctx);
	/* Publish target and active context before arming the KUnit hook. */
	smp_store_release(&iboot_test_relink_release_hw,
			  iboot_test_slow_relink_release);

	schedule_work(&ib->relink_work);
	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&tctx->relink_entered,
						    5 * HZ),
			0UL);

	/*
	 * Stop KMS while relink_work is mid-flight and about to call
	 * dcp_iboot_hpd_event(). Teardown must clear ready and leave
	 * hpd_work unarmed.
	 */
	dcp_iboot_kms_stop(ib);

	ready = READ_ONCE(ib->ready);
	hpd_pending = delayed_work_pending(&ib->hpd_work);
	KUNIT_EXPECT_FALSE(test, ready);
	KUNIT_EXPECT_FALSE(test, hpd_pending);
}

static void iboot_test_mode_valid_worker(struct work_struct *work)
{
	struct iboot_test_ctx *tctx = container_of(work, struct iboot_test_ctx,
						   probe_work);

	tctx->mode_status = iboot_connector_mode_valid(&tctx->ib->connector,
						       &tctx->mode);
	complete(&tctx->probe_done);
}

static void iboot_test_crtc_check_worker(struct work_struct *work)
{
	struct iboot_test_ctx *tctx = container_of(work, struct iboot_test_ctx,
						   probe_work);

	tctx->check_ret = iboot_crtc_atomic_check(&tctx->ib->crtc,
						  tctx->atomic_state);
	complete(&tctx->probe_done);
}

static int iboot_test_capture_edid(struct drm_connector *connector,
				   const struct drm_edid *edid)
{
	struct iboot_test_ctx *tctx = READ_ONCE(iboot_test_active);

	if (tctx) {
		const struct edid *raw = drm_edid_raw(edid);

		tctx->seen_edid = edid;
		tctx->seen_edid_product_lo = raw ? ((const u8 *)raw)[10] : 0;
		tctx->saw_edid_while_locked = mutex_is_locked(&tctx->ib->lock);
	}
	return 0;
}

static void iboot_test_get_modes_worker(struct work_struct *work)
{
	struct iboot_test_ctx *tctx = container_of(work, struct iboot_test_ctx,
						   probe_work);

	mutex_lock(&tctx->ib->drm.mode_config.mutex);
	tctx->get_modes_ret = iboot_connector_get_modes(&tctx->ib->connector);
	mutex_unlock(&tctx->ib->drm.mode_config.mutex);
	complete(&tctx->probe_done);
}

static void iboot_test_build_valid_edid(u8 edid[EDID_LENGTH], u8 product_lo)
{
	u8 sum = 0;

	memset(edid, 0, EDID_LENGTH);
	edid[0] = 0x00;
	edid[1] = 0xff;
	edid[2] = 0xff;
	edid[3] = 0xff;
	edid[4] = 0xff;
	edid[5] = 0xff;
	edid[6] = 0xff;
	edid[7] = 0x00;
	edid[10] = product_lo;
	edid[18] = 0x01; /* EDID 1.3 */
	edid[19] = 0x03;
	for (unsigned int i = 0; i < EDID_LENGTH - 1; i++)
		sum += edid[i];
	edid[EDID_LENGTH - 1] = (u8)(0 - sum);
}

static void iboot_test_connector_and_crtc_locking(struct kunit *test)
{
	struct iboot_test_ctx *tctx = iboot_test_alloc_ctx(test, "iboot-lock");
	struct dcp_iboot *ib = tctx->ib;
	struct iboot_timing_mode tmode = {
		.valid = cpu_to_le32(1),
		.width = cpu_to_le32(1920),
		.height = cpu_to_le32(1080),
		.fps = cpu_to_le32(60U << 16),
	};
	struct drm_modeset_acquire_ctx acquire_ctx;
	struct drm_atomic_commit *state;
	struct drm_crtc_state *crtc_state;
	u8 raw_edid[EDID_LENGTH];
	const struct drm_edid *old_edid;
	const struct drm_edid *new_edid;
	unsigned long done;
	int ret;

	ib->scan[0].size = 3840ULL * 2160ULL * 4ULL;
	ib->tmodes = &tmode;
	ib->nr_tmodes = 1;

	ret = dcp_iboot_kms_init(ib);
	KUNIT_ASSERT_EQ(test, ret, 0);

	tctx->mode.hdisplay = 1920;
	tctx->mode.vdisplay = 1080;
	tctx->mode.htotal = 2200;
	tctx->mode.vtotal = 1125;
	tctx->mode.clock = 148500;

	/* 1. iboot_connector_mode_valid() must serialize with ib->lock. */
	init_completion(&tctx->probe_done);
	INIT_WORK(&tctx->probe_work, iboot_test_mode_valid_worker);
	tctx->probe_work_init = true;
	mutex_lock(&ib->lock);
	schedule_work(&tctx->probe_work);
	done = wait_for_completion_timeout(&tctx->probe_done,
					   msecs_to_jiffies(50));
	mutex_unlock(&ib->lock);
	KUNIT_EXPECT_EQ(test, done, 0UL);
	if (!done)
		KUNIT_ASSERT_NE(test,
				wait_for_completion_timeout(&tctx->probe_done,
							    5 * HZ),
				0UL);
	flush_work(&tctx->probe_work);
	KUNIT_EXPECT_EQ(test, tctx->mode_status, MODE_OK);

	/* 2. iboot_crtc_atomic_check() must serialize with ib->lock. */
	drm_modeset_acquire_init(&acquire_ctx, 0);
	state = drm_atomic_commit_alloc(&ib->drm);
	if (!state) {
		drm_modeset_acquire_fini(&acquire_ctx);
		KUNIT_FAIL(test, "drm_atomic_commit_alloc failed");
		return;
	}
	state->acquire_ctx = &acquire_ctx;
	crtc_state = drm_atomic_get_crtc_state(state, &ib->crtc);
	if (IS_ERR(crtc_state)) {
		drm_atomic_commit_put(state);
		drm_modeset_drop_locks(&acquire_ctx);
		drm_modeset_acquire_fini(&acquire_ctx);
		KUNIT_FAIL(test, "drm_atomic_get_crtc_state failed: %ld",
			   PTR_ERR(crtc_state));
		return;
	}
	crtc_state->enable = true;
	crtc_state->active = true;
	crtc_state->mode = tctx->mode;
	tctx->atomic_state = state;

	init_completion(&tctx->probe_done);
	INIT_WORK(&tctx->probe_work, iboot_test_crtc_check_worker);
	tctx->probe_work_init = true;
	mutex_lock(&ib->lock);
	schedule_work(&tctx->probe_work);
	done = wait_for_completion_timeout(&tctx->probe_done,
					   msecs_to_jiffies(50));
	mutex_unlock(&ib->lock);
	KUNIT_EXPECT_EQ(test, done, 0UL);
	if (!done)
		done = wait_for_completion_timeout(&tctx->probe_done, 5 * HZ);
	flush_work(&tctx->probe_work);
	drm_atomic_commit_put(state);
	drm_modeset_drop_locks(&acquire_ctx);
	drm_modeset_acquire_fini(&acquire_ctx);
	KUNIT_ASSERT_NE(test, done, 0UL);
	KUNIT_EXPECT_EQ(test, tctx->check_ret, 0);

	/*
	 * 3. iboot_connector_get_modes() must snapshot ib->edid under ib->lock
	 * so concurrent dcp_iboot_update_edid() cannot free ib->edid in use.
	 */
	iboot_test_build_valid_edid(raw_edid, 0x11);
	old_edid = drm_edid_alloc(raw_edid, sizeof(raw_edid));
	KUNIT_ASSERT_NOT_NULL(test, old_edid);
	iboot_test_build_valid_edid(raw_edid, 0x22);
	new_edid = drm_edid_alloc(raw_edid, sizeof(raw_edid));
	if (!new_edid) {
		drm_edid_free(old_edid);
		KUNIT_FAIL(test, "drm_edid_alloc failed");
		return;
	}
	ib->edid = old_edid;

	WRITE_ONCE(iboot_test_target, ib);
	WRITE_ONCE(iboot_test_active, tctx);
	/* Publish target and active context before arming the KUnit hook. */
	smp_store_release(&iboot_test_update_edid_hook, iboot_test_capture_edid);

	init_completion(&tctx->probe_done);
	INIT_WORK(&tctx->probe_work, iboot_test_get_modes_worker);
	tctx->probe_work_init = true;
	mutex_lock(&ib->lock);
	schedule_work(&tctx->probe_work);
	done = wait_for_completion_timeout(&tctx->probe_done,
					   msecs_to_jiffies(50));
	/* Replace and free old_edid while holding ib->lock. */
	drm_edid_free(ib->edid);
	ib->edid = new_edid;
	mutex_unlock(&ib->lock);
	KUNIT_EXPECT_EQ(test, done, 0UL);

	if (!done)
		KUNIT_ASSERT_NE(test,
				wait_for_completion_timeout(&tctx->probe_done,
							    5 * HZ),
				0UL);
	flush_work(&tctx->probe_work);

	KUNIT_EXPECT_FALSE(test, tctx->saw_edid_while_locked);
	/*
	 * Verify the captured EDID came from new_edid by content rather than
	 * comparing against freed old_edid, whose SLUB slot drm_edid_dup()
	 * may immediately reuse.
	 */
	KUNIT_EXPECT_EQ(test, tctx->seen_edid_product_lo, 0x22);
	KUNIT_EXPECT_PTR_NE(test, tctx->seen_edid, new_edid);
	KUNIT_EXPECT_NOT_NULL(test, tctx->seen_edid);

	/*
	 * 4. KUnit hooks must stay scoped to iboot_test_target so unrelated
	 * display instances continue through the production EDID path.
	 */
	{
		struct iboot_test_ctx *other_ctx =
			iboot_test_alloc_ctx(test, "iboot-other");
		struct dcp_iboot *other = other_ctx->ib;

		other->scan[0].size = 3840ULL * 2160ULL * 4ULL;
		other->tmodes = &tmode;
		other->nr_tmodes = 1;
		KUNIT_ASSERT_EQ(test, dcp_iboot_kms_init(other), 0);

		tctx->seen_edid = NULL;
		mutex_lock(&other->drm.mode_config.mutex);
		KUNIT_EXPECT_EQ(test,
				iboot_update_connector_edid(&other->connector,
							    new_edid),
				0);
		mutex_unlock(&other->drm.mode_config.mutex);
		KUNIT_EXPECT_PTR_EQ(test, tctx->seen_edid, NULL);
	}
}

#if IS_ENABLED(CONFIG_DRM_APPLE_HDCP)
static void iboot_test_hdcp_atomic_check(struct kunit *test)
{
	struct iboot_test_ctx *tctx = iboot_test_alloc_ctx(test, "iboot-hdcp");
	struct dcp_iboot *ib = tctx->ib;
	struct drm_modeset_acquire_ctx acquire_ctx;
	struct drm_atomic_commit *state;
	struct drm_connector_state *conn_state;
	int ret;

	KUNIT_ASSERT_EQ(test, dcp_iboot_kms_init(ib), 0);
	ib->hdcp_attached = true;

	drm_modeset_acquire_init(&acquire_ctx, 0);
	state = drm_atomic_commit_alloc(&ib->drm);
	KUNIT_ASSERT_NOT_NULL(test, state);
	state->acquire_ctx = &acquire_ctx;

	/* 1. Switching off the CRTC drops ENABLED -> DESIRED. */
	ib->connector.state->content_protection = DRM_MODE_CONTENT_PROTECTION_ENABLED;
	ib->connector.state->hdcp_content_type = DRM_MODE_HDCP_CONTENT_TYPE0;
	conn_state = drm_atomic_get_connector_state(state, &ib->connector);
	KUNIT_ASSERT_FALSE(test, IS_ERR(conn_state));
	conn_state->crtc = NULL;
	conn_state->content_protection = DRM_MODE_CONTENT_PROTECTION_ENABLED;
	ret = iboot_connector_atomic_check(&ib->connector, state);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, conn_state->content_protection,
			DRM_MODE_CONTENT_PROTECTION_DESIRED);

	/* 2. Changing HDCP Content Type while active drops ENABLED -> DESIRED. */
	drm_atomic_commit_clear(state);
	ib->connector.state->crtc = &ib->crtc;
	ib->connector.state->content_protection = DRM_MODE_CONTENT_PROTECTION_ENABLED;
	ib->connector.state->hdcp_content_type = DRM_MODE_HDCP_CONTENT_TYPE0;
	conn_state = drm_atomic_get_connector_state(state, &ib->connector);
	KUNIT_ASSERT_FALSE(test, IS_ERR(conn_state));
	conn_state->crtc = &ib->crtc;
	conn_state->content_protection = DRM_MODE_CONTENT_PROTECTION_ENABLED;
	conn_state->hdcp_content_type = DRM_MODE_HDCP_CONTENT_TYPE1;
	KUNIT_ASSERT_FALSE(test, IS_ERR(drm_atomic_get_crtc_state(state, &ib->crtc)));
	ret = iboot_connector_atomic_check(&ib->connector, state);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, conn_state->content_protection,
			DRM_MODE_CONTENT_PROTECTION_DESIRED);

	/* 3. Explicit UNDESIRED is never overwritten back to DESIRED. */
	drm_atomic_commit_clear(state);
	conn_state = drm_atomic_get_connector_state(state, &ib->connector);
	KUNIT_ASSERT_FALSE(test, IS_ERR(conn_state));
	conn_state->crtc = &ib->crtc;
	conn_state->content_protection = DRM_MODE_CONTENT_PROTECTION_UNDESIRED;
	conn_state->hdcp_content_type = DRM_MODE_HDCP_CONTENT_TYPE1;
	KUNIT_ASSERT_FALSE(test, IS_ERR(drm_atomic_get_crtc_state(state, &ib->crtc)));
	ret = iboot_connector_atomic_check(&ib->connector, state);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, conn_state->content_protection,
			DRM_MODE_CONTENT_PROTECTION_UNDESIRED);

	drm_atomic_commit_put(state);
	drm_modeset_drop_locks(&acquire_ctx);
	drm_modeset_acquire_fini(&acquire_ctx);
}
#endif

struct iboot_hdmi_test_state {
	int hpd_gpio_val;
	int wait_hpd_ret;
	int get_modes_ret;
	int dptx_disconnect_ret;
	int audio_idle_ret;
	int rtkit_stop_ret;
	struct iboot_timing_mode tmode;
	struct iboot_color_mode cmodes[2];
	unsigned int nr_tmodes;
	unsigned int nr_cmodes;
	unsigned int phy_activates;
	unsigned int phy_deactivates;
	unsigned int dptx_connects;
	unsigned int dptx_disconnects;
	unsigned int dptx_hpd_highs;
	unsigned int wait_hpd_calls;
	unsigned int get_modes_calls;
	unsigned int reprobe_schedules;
	unsigned int power_offs;
	unsigned int step;
	unsigned int quiesce_step;
	unsigned int darts_dark_step;
	unsigned int rtkit_stop_step;
};

static int iboot_hdmi_test_phy_activate(struct t8152_display *disp)
{
	struct iboot_hdmi_test_state *st = kunit_get_current_test()->priv;

	st->phy_activates++;
	return 0;
}

static int iboot_hdmi_test_phy_deactivate(struct t8152_display *disp)
{
	struct iboot_hdmi_test_state *st = kunit_get_current_test()->priv;

	st->phy_deactivates++;
	return 0;
}

static const struct t8152_phy_ops iboot_hdmi_test_phy_ops = {
	.activate = iboot_hdmi_test_phy_activate,
	.deactivate = iboot_hdmi_test_phy_deactivate,
	.max_lane_count = iboot_test_max_lanes_4,
	.max_link_rate = 40,
};

static int iboot_hdmi_stub_gpio(struct gpio_desc *hpd_gpio)
{
	struct iboot_hdmi_test_state *st = kunit_get_current_test()->priv;

	return st->hpd_gpio_val;
}

static int iboot_hdmi_stub_disconnect(struct t8152_display *disp)
{
	struct iboot_hdmi_test_state *st = kunit_get_current_test()->priv;

	st->dptx_disconnects++;
	return st->dptx_disconnect_ret;
}

static int iboot_hdmi_stub_connect(struct t8152_display *disp)
{
	struct iboot_hdmi_test_state *st = kunit_get_current_test()->priv;

	st->dptx_connects++;
	return 0;
}

static int iboot_hdmi_stub_set_hpd(struct t8152_display *disp, bool hpd)
{
	struct iboot_hdmi_test_state *st = kunit_get_current_test()->priv;

	if (hpd)
		st->dptx_hpd_highs++;
	return 0;
}

static int iboot_hdmi_stub_wait_hpd(struct dcp_iboot *ib)
{
	struct iboot_hdmi_test_state *st = kunit_get_current_test()->priv;

	st->wait_hpd_calls++;
	return st->wait_hpd_ret;
}

static int iboot_hdmi_stub_get_modes(struct dcp_iboot *ib)
{
	struct iboot_hdmi_test_state *st = kunit_get_current_test()->priv;

	st->get_modes_calls++;
	if (st->get_modes_ret)
		return st->get_modes_ret;
	ib->tmodes = &st->tmode;
	ib->cmodes = st->cmodes;
	ib->nr_tmodes = st->nr_tmodes;
	ib->nr_cmodes = st->nr_cmodes;
	return 0;
}

static int iboot_hdmi_stub_set_power(struct apple_dcp *dcp, bool on)
{
	struct iboot_hdmi_test_state *st = kunit_get_current_test()->priv;

	if (!on)
		st->power_offs++;
	return 0;
}

static int iboot_hdmi_stub_audio_idle(struct apple_dcp *dcp)
{
	struct iboot_hdmi_test_state *st = kunit_get_current_test()->priv;

	return st->audio_idle_ret;
}

static void iboot_hdmi_stub_update_edid(struct dcp_iboot *ib) { }
static void iboot_hdmi_stub_cec_poll(struct apple_dcp *dcp) { }
static void iboot_hdmi_stub_hdcp_changed(struct apple_dcp *dcp) { }
static void iboot_hdmi_stub_av_disconnect(struct apple_dcp *dcp) { }

static void iboot_hdmi_stub_schedule_reprobe(struct dcp_iboot *ib,
					     unsigned long delay)
{
	struct iboot_hdmi_test_state *st = kunit_get_current_test()->priv;

	st->reprobe_schedules++;
}

static bool iboot_hdmi_stub_via_fw(void) { return true; }

static void iboot_hdmi_stub_rtkit_quiesce(struct apple_rtkit *rtk)
{
	struct iboot_hdmi_test_state *st = kunit_get_current_test()->priv;

	st->quiesce_step = ++st->step;
}

static void iboot_hdmi_stub_darts_dark(struct dcp_iboot *ib, bool dark)
{
	struct iboot_hdmi_test_state *st = kunit_get_current_test()->priv;

	if (dark)
		st->darts_dark_step = ++st->step;
}

static int iboot_hdmi_stub_rtkit_stop(struct apple_rtkit *rtk,
				      void __iomem *ctrl)
{
	struct iboot_hdmi_test_state *st = kunit_get_current_test()->priv;

	st->rtkit_stop_step = ++st->step;
	return st->rtkit_stop_ret;
}

static int iboot_hdmi_stub_rtkit_return(struct apple_rtkit *rtk,
					void __iomem *ctrl)
{
	return 0;
}

static void iboot_hdmi_stub_av_work(struct work_struct *work) { }

static struct iboot_test_ctx *
iboot_hdmi_test_setup(struct kunit *test, const char *name,
		      struct iboot_hdmi_test_state **st_out)
{
	struct iboot_test_ctx *tctx = iboot_test_alloc_ctx(test, name);
	struct dcp_iboot *ib = tctx->ib;
	struct iboot_hdmi_test_state *st;

	st = kunit_kzalloc(test, sizeof(*st), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, st);
	test->priv = st;
	*st_out = st;

	st->tmode.valid = cpu_to_le32(1);
	st->tmode.width = cpu_to_le32(1920);
	st->tmode.height = cpu_to_le32(1080);
	st->tmode.fps = cpu_to_le32(60 << 16);
	st->cmodes[0].valid = cpu_to_le32(1);
	st->cmodes[0].bpp = cpu_to_le32(24);
	st->nr_tmodes = 1;
	st->nr_cmodes = 1;

	ib->connector.dev = &ib->drm;
	ib->disp.hdmi = true;
	ib->disp.usbc = false;
	ib->disp.phy = &iboot_hdmi_test_phy_ops;
	ib->scan[0].size = 32 * 1024 * 1024;
	ib->tmodes = &st->tmode;
	ib->cmodes = st->cmodes;
	/* Non-NULL sentinel; redirected via iboot_hpd_gpio_value(). */
	ib->disp.hpd_gpio = (struct gpio_desc *)st;
	ib->pending = -1;
	INIT_WORK(&ib->swap_work, iboot_swap_work);
	INIT_WORK(&ib->relink_work, iboot_relink_work);
	INIT_DELAYED_WORK(&ib->hpd_work, iboot_hpd_work);
	INIT_DELAYED_WORK(&ib->av_work, iboot_hdmi_stub_av_work);
	hrtimer_setup(&ib->swap_timer, iboot_swap_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_ABS);
	ib->kms_work_ready = true;
	WRITE_ONCE(ib->ready, true);

	kunit_activate_static_stub(test, iboot_hpd_gpio_value,
				   iboot_hdmi_stub_gpio);
	kunit_activate_static_stub(test, iboot_dptx_disconnect,
				   iboot_hdmi_stub_disconnect);
	kunit_activate_static_stub(test, iboot_dptx_connect,
				   iboot_hdmi_stub_connect);
	kunit_activate_static_stub(test, iboot_dptx_set_hpd,
				   iboot_hdmi_stub_set_hpd);
	kunit_activate_static_stub(test, iboot_wait_hpd,
				   iboot_hdmi_stub_wait_hpd);
	kunit_activate_static_stub(test, iboot_get_modes,
				   iboot_hdmi_stub_get_modes);
	kunit_activate_static_stub(test, iboot_set_power,
				   iboot_hdmi_stub_set_power);
	kunit_activate_static_stub(test, iboot_wait_audio_idle,
				   iboot_hdmi_stub_audio_idle);
	kunit_activate_static_stub(test, iboot_update_edid,
				   iboot_hdmi_stub_update_edid);
	kunit_activate_static_stub(test, iboot_cec_poll_edid,
				   iboot_hdmi_stub_cec_poll);
	kunit_activate_static_stub(test, iboot_hdcp_link_changed,
				   iboot_hdmi_stub_hdcp_changed);
	kunit_activate_static_stub(test, iboot_av_disconnect,
				   iboot_hdmi_stub_av_disconnect);
	kunit_activate_static_stub(test, iboot_schedule_hdmi_reprobe,
				   iboot_hdmi_stub_schedule_reprobe);
	kunit_activate_static_stub(test, dcp_iboot_s2r_suspend_via_firmware,
				   iboot_hdmi_stub_via_fw);
	kunit_activate_static_stub(test, dcp_iboot_s2r_resume_via_firmware,
				   iboot_hdmi_stub_via_fw);
	kunit_activate_static_stub(test, dcp_iboot_s2r_audio_idle,
				   iboot_hdmi_stub_audio_idle);
	kunit_activate_static_stub(test, dcp_iboot_s2r_dptx_disconnect,
				   iboot_hdmi_stub_disconnect);
	kunit_activate_static_stub(test, dcp_iboot_s2r_set_power,
				   iboot_hdmi_stub_set_power);
	kunit_activate_static_stub(test, dcp_iboot_s2r_rtkit_quiesce,
				   iboot_hdmi_stub_rtkit_quiesce);
	kunit_activate_static_stub(test, dcp_iboot_s2r_darts_dark,
				   iboot_hdmi_stub_darts_dark);
	kunit_activate_static_stub(test, dcp_iboot_s2r_rtkit_stop,
				   iboot_hdmi_stub_rtkit_stop);
	kunit_activate_static_stub(test, dcp_iboot_s2r_rtkit_return,
				   iboot_hdmi_stub_rtkit_return);
	return tctx;
}

static void iboot_test_hdmi_boot_lit_noop(struct kunit *test)
{
	struct iboot_hdmi_test_state *st;
	struct iboot_test_ctx *tctx = iboot_hdmi_test_setup(test, "iboot-hdmi-lit", &st);
	struct dcp_iboot *ib = tctx->ib;

	st->hpd_gpio_val = 1;
	ib->disp.hpd = 1;
	ib->powered = true;
	ib->nr_tmodes = 1;
	ib->nr_cmodes = 1;

	/* Boot-lit inherited HDMI stays connected with zero hardware reprobes. */
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, false),
			connector_status_connected);
	KUNIT_EXPECT_EQ(test, st->phy_activates, 0U);
	KUNIT_EXPECT_EQ(test, st->dptx_disconnects, 0U);
	KUNIT_EXPECT_EQ(test, st->wait_hpd_calls, 0U);
}

static void iboot_test_hdmi_slow_sink_recovery(struct kunit *test)
{
	struct iboot_hdmi_test_state *st;
	struct iboot_test_ctx *tctx = iboot_hdmi_test_setup(test, "iboot-hdmi-slow", &st);
	struct dcp_iboot *ib = tctx->ib;
	unsigned int i;

	/* 1. Slow sink: wait_hpd timeout leaves physical HPD high and schedules reprobe. */
	st->hpd_gpio_val = 1;
	st->wait_hpd_ret = -ETIMEDOUT;
	ib->disp.hpd = 0;
	ib->hdmi_link_needs_recovery = true;

	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, true),
			connector_status_disconnected);
	KUNIT_EXPECT_EQ(test, ib->disp.hpd, 1);
	KUNIT_EXPECT_TRUE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_EQ(test, st->phy_activates, 1U);
	KUNIT_EXPECT_EQ(test, st->wait_hpd_calls, 1U);
	KUNIT_EXPECT_EQ(test, st->reprobe_schedules, 1U);

	/* Immediate same-high detects are rate-limited (no tight retry loop). */
	st->wait_hpd_ret = 0;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, false),
			connector_status_disconnected);
	KUNIT_EXPECT_EQ(test, st->phy_activates, 1U);
	KUNIT_EXPECT_EQ(test, st->wait_hpd_calls, 1U);

	/* Once reprobe delay elapses and sink is ready, same-high detect connects. */
	ib->hdmi_reprobe_time = jiffies - IBOOT_HDMI_REPROBE_DELAY - 1;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, false),
			connector_status_connected);
	KUNIT_EXPECT_FALSE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_EQ(test, ib->hdmi_reprobe_count, 0U);
	KUNIT_EXPECT_EQ(test, st->phy_activates, 2U);
	KUNIT_EXPECT_EQ(test, st->wait_hpd_calls, 2U);
	KUNIT_EXPECT_EQ(test, ib->nr_tmodes, 1U);

	/* 2. Slow sink: get_modes error recovers on same-high detect after delay. */
	ib->disp.hpd = 0;
	ib->hdmi_link_needs_recovery = true;
	st->get_modes_ret = -EIO;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, true),
			connector_status_disconnected);
	KUNIT_EXPECT_EQ(test, ib->disp.hpd, 1);
	KUNIT_EXPECT_TRUE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_EQ(test, ib->nr_tmodes, 0U);

	st->get_modes_ret = 0;
	ib->hdmi_reprobe_time = jiffies - IBOOT_HDMI_REPROBE_DELAY - 1;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, false),
			connector_status_connected);
	KUNIT_EXPECT_FALSE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_EQ(test, ib->nr_tmodes, 1U);

	/*
	 * 2b. Incomplete reply: valid timing + invalid color (valid=0) stays
	 * pending and retries on unchanged HPD until a valid color arrives.
	 */
	ib->disp.hpd = 0;
	ib->hdmi_link_needs_recovery = true;
	st->cmodes[0].valid = 0;
	i = st->reprobe_schedules;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, true),
			connector_status_disconnected);
	KUNIT_EXPECT_EQ(test, ib->disp.hpd, 1);
	KUNIT_EXPECT_TRUE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_EQ(test, ib->nr_tmodes, 0U);
	KUNIT_EXPECT_EQ(test, ib->nr_cmodes, 0U);
	KUNIT_EXPECT_EQ(test, st->reprobe_schedules, i + 1);

	st->cmodes[0].valid = cpu_to_le32(1);
	ib->hdmi_reprobe_time = jiffies - IBOOT_HDMI_REPROBE_DELAY - 1;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, false),
			connector_status_connected);
	KUNIT_EXPECT_FALSE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_NOT_NULL(test, iboot_find_color(ib));
	KUNIT_EXPECT_EQ(test, ib->nr_tmodes, 1U);
	KUNIT_EXPECT_EQ(test, ib->nr_cmodes, 1U);

	/* 2c. Incomplete reply: valid timing + empty color list retries too. */
	ib->disp.hpd = 0;
	ib->hdmi_link_needs_recovery = true;
	st->nr_cmodes = 0;
	i = st->reprobe_schedules;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, true),
			connector_status_disconnected);
	KUNIT_EXPECT_EQ(test, ib->disp.hpd, 1);
	KUNIT_EXPECT_TRUE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_EQ(test, ib->nr_tmodes, 0U);
	KUNIT_EXPECT_EQ(test, st->reprobe_schedules, i + 1);

	st->nr_cmodes = 1;
	ib->hdmi_reprobe_time = jiffies - IBOOT_HDMI_REPROBE_DELAY - 1;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, false),
			connector_status_connected);
	KUNIT_EXPECT_FALSE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_NOT_NULL(test, iboot_find_color(ib));

	/* 2d. Incomplete reply: invalid timing (valid=0) + valid color retries too. */
	ib->disp.hpd = 0;
	ib->hdmi_link_needs_recovery = true;
	st->tmode.valid = 0;
	i = st->reprobe_schedules;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, true),
			connector_status_disconnected);
	KUNIT_EXPECT_EQ(test, ib->disp.hpd, 1);
	KUNIT_EXPECT_TRUE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_EQ(test, ib->nr_tmodes, 0U);
	KUNIT_EXPECT_EQ(test, st->reprobe_schedules, i + 1);

	st->tmode.valid = cpu_to_le32(1);
	ib->hdmi_reprobe_time = jiffies - IBOOT_HDMI_REPROBE_DELAY - 1;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, false),
			connector_status_connected);
	KUNIT_EXPECT_FALSE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_EQ(test, ib->nr_tmodes, 1U);

	/*
	 * 2e. Deep-color-only reply (> 32 bpp) stays pending and retries on
	 * unchanged HPD until a <= 32 bpp color arrives.
	 */
	ib->disp.hpd = 0;
	ib->hdmi_link_needs_recovery = true;
	st->cmodes[0].valid = cpu_to_le32(1);
	st->cmodes[0].bpp = cpu_to_le32(36);
	st->nr_cmodes = 1;
	i = st->reprobe_schedules;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, true),
			connector_status_disconnected);
	KUNIT_EXPECT_EQ(test, ib->disp.hpd, 1);
	KUNIT_EXPECT_TRUE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_EQ(test, ib->nr_tmodes, 0U);
	KUNIT_EXPECT_EQ(test, ib->nr_cmodes, 0U);
	KUNIT_EXPECT_EQ(test, st->reprobe_schedules, i + 1);

	st->cmodes[0].bpp = cpu_to_le32(24);
	ib->hdmi_reprobe_time = jiffies - IBOOT_HDMI_REPROBE_DELAY - 1;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, false),
			connector_status_connected);
	KUNIT_EXPECT_FALSE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_NOT_NULL(test, iboot_find_color(ib));
	KUNIT_EXPECT_EQ(test, le32_to_cpu(iboot_find_color(ib)->bpp), 24U);

	/* 2f. Mixed color list (36 bpp + 24 bpp) selects 24 bpp and connects. */
	ib->disp.hpd = 0;
	ib->hdmi_link_needs_recovery = true;
	st->cmodes[0].valid = cpu_to_le32(1);
	st->cmodes[0].bpp = cpu_to_le32(36);
	st->cmodes[1].valid = cpu_to_le32(1);
	st->cmodes[1].bpp = cpu_to_le32(24);
	st->nr_cmodes = 2;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, true),
			connector_status_connected);
	KUNIT_EXPECT_FALSE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_NOT_NULL(test, iboot_find_color(ib));
	KUNIT_EXPECT_EQ(test, le32_to_cpu(iboot_find_color(ib)->bpp), 24U);
	st->cmodes[0].bpp = cpu_to_le32(24);
	st->nr_cmodes = 1;

	/* 3. Physical HPD low while recovery is pending still releases the link. */
	ib->disp.hpd = 0;
	ib->hdmi_link_needs_recovery = true;
	st->wait_hpd_ret = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, false),
			connector_status_disconnected);
	KUNIT_EXPECT_EQ(test, ib->disp.hpd, 1);
	KUNIT_EXPECT_TRUE(test, ib->hdmi_link_needs_recovery);

	st->hpd_gpio_val = 0;
	i = st->dptx_disconnects;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, false),
			connector_status_disconnected);
	KUNIT_EXPECT_EQ(test, ib->disp.hpd, 0);
	KUNIT_EXPECT_FALSE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_EQ(test, st->dptx_disconnects, i + 1);

	/* 4. Persistent no-sink hits bounded retry limit and stops retrying. */
	st->hpd_gpio_val = 1;
	st->wait_hpd_ret = -ETIMEDOUT;
	st->phy_activates = 0;
	st->wait_hpd_calls = 0;
	st->reprobe_schedules = 0;
	for (i = 0; i < IBOOT_HDMI_REPROBE_MAX + 3; i++) {
		if (i > 0)
			ib->hdmi_reprobe_time = jiffies - IBOOT_HDMI_REPROBE_DELAY - 1;
		KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, i & 1),
				connector_status_disconnected);
	}
	KUNIT_EXPECT_EQ(test, st->phy_activates, (unsigned int)IBOOT_HDMI_REPROBE_MAX);
	KUNIT_EXPECT_EQ(test, st->wait_hpd_calls, (unsigned int)IBOOT_HDMI_REPROBE_MAX);
	KUNIT_EXPECT_EQ(test, st->reprobe_schedules,
			(unsigned int)(IBOOT_HDMI_REPROBE_MAX - 1));

	/* Low/high physical HPD edge resets budget and connects immediately. */
	st->hpd_gpio_val = 0;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, false),
			connector_status_disconnected);
	st->hpd_gpio_val = 1;
	st->wait_hpd_ret = 0;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, false),
			connector_status_connected);
	KUNIT_EXPECT_FALSE(test, ib->hdmi_link_needs_recovery);
}

static void iboot_test_hdmi_partial_disconnect_s2r(struct kunit *test)
{
	struct iboot_hdmi_test_state *st;
	struct iboot_test_ctx *tctx = iboot_hdmi_test_setup(test, "iboot-hdmi-s2r", &st);
	struct dcp_iboot *ib = tctx->ib;
	struct apple_dcp *dcp = &tctx->dcp;

	dcp->iboot = ib;
	/* Non-NULL sentinels; all MMIO/RTKit calls are stubbed above. */
	dcp->rtk = (struct apple_rtkit *)st;
	ib->coproc = (__force void __iomem *)st;
	st->hpd_gpio_val = 1;

	/* 1. Early audio-busy exit before link teardown leaves link & modes intact. */
	ib->disp.hpd = 1;
	ib->powered = true;
	ib->mode_set = true;
	ib->nr_tmodes = 1;
	ib->nr_cmodes = 1;
	st->audio_idle_ret = -EBUSY;
	KUNIT_EXPECT_EQ(test, dcp_iboot_suspend(dcp), -EBUSY);
	cancel_delayed_work_sync(&ib->hpd_work);
	KUNIT_EXPECT_FALSE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_TRUE(test, ib->powered);
	KUNIT_EXPECT_EQ(test, ib->nr_tmodes, 1U);
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, false),
			connector_status_connected);
	KUNIT_EXPECT_EQ(test, st->phy_activates, 0U);
	KUNIT_EXPECT_EQ(test, st->wait_hpd_calls, 0U);
	st->audio_idle_ret = 0;

	/* 2. Partial DPTX disconnect (HPD-low failed) + refused RTKit stop. */
	st->step = 0;
	st->quiesce_step = 0;
	st->darts_dark_step = 0;
	st->rtkit_stop_step = 0;
	st->dptx_disconnect_ret = -EIO;
	st->rtkit_stop_ret = -EBUSY;
	KUNIT_EXPECT_EQ(test, dcp_iboot_suspend(dcp), -EBUSY);
	cancel_delayed_work_sync(&ib->hpd_work);
	KUNIT_EXPECT_GT(test, st->quiesce_step, 0U);
	KUNIT_EXPECT_LT(test, st->quiesce_step, st->darts_dark_step);
	KUNIT_EXPECT_LT(test, st->darts_dark_step, st->rtkit_stop_step);
	KUNIT_EXPECT_FALSE(test, ib->s2r_stopped);
	KUNIT_EXPECT_EQ(test, ib->disp.hpd, 1);
	KUNIT_EXPECT_FALSE(test, ib->powered);
	KUNIT_EXPECT_TRUE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_EQ(test, ib->nr_tmodes, 0U);

	st->dptx_disconnect_ret = 0;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, false),
			connector_status_connected);
	KUNIT_EXPECT_FALSE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_EQ(test, st->phy_activates, 1U);
	KUNIT_EXPECT_EQ(test, st->wait_hpd_calls, 1U);

	/* 3. Partial DPTX disconnect (HPD-low failed) + full suspend & resume. */
	ib->powered = true;
	ib->mode_set = true;
	st->dptx_disconnect_ret = -EIO;
	st->rtkit_stop_ret = 0;
	KUNIT_EXPECT_EQ(test, dcp_iboot_suspend(dcp), 0);
	KUNIT_EXPECT_TRUE(test, ib->s2r_stopped);
	KUNIT_EXPECT_EQ(test, ib->disp.hpd, 1);
	KUNIT_EXPECT_TRUE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_EQ(test, ib->nr_tmodes, 0U);

	KUNIT_EXPECT_EQ(test, dcp_iboot_resume(dcp), 0);
	cancel_delayed_work_sync(&ib->hpd_work);
	KUNIT_EXPECT_FALSE(test, ib->s2r_stopped);
	st->dptx_disconnect_ret = 0;
	KUNIT_EXPECT_EQ(test, iboot_connector_detect(&ib->connector, false),
			connector_status_connected);
	KUNIT_EXPECT_FALSE(test, ib->hdmi_link_needs_recovery);
	KUNIT_EXPECT_EQ(test, st->phy_activates, 2U);
	KUNIT_EXPECT_EQ(test, st->wait_hpd_calls, 2U);
}

static struct kunit_case iboot_drm_test_cases[] = {
	KUNIT_CASE(iboot_test_refresh_u32_overflow),
	KUNIT_CASE(iboot_test_mode_fits_overflow_and_zero),
	KUNIT_CASE(iboot_test_kms_stop_drains_relink_and_hpd),
	KUNIT_CASE(iboot_test_connector_and_crtc_locking),
#if IS_ENABLED(CONFIG_DRM_APPLE_HDCP)
	KUNIT_CASE(iboot_test_hdcp_atomic_check),
#endif
	KUNIT_CASE(iboot_test_hdmi_boot_lit_noop),
	KUNIT_CASE(iboot_test_hdmi_slow_sink_recovery),
	KUNIT_CASE(iboot_test_hdmi_partial_disconnect_s2r),
	{}
};

static struct kunit_suite iboot_drm_test_suite = {
	.name = "apple-dcp-iboot-drm",
	.test_cases = iboot_drm_test_cases,
};

kunit_test_suite(iboot_drm_test_suite);
#endif
