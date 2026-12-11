/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _LINUX_SOC_APPLE_DISPLAY_H_
#define _LINUX_SOC_APPLE_DISPLAY_H_

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/string.h>
#include <linux/types.h>

struct device;

/* Initial native display admission, before starting retained GPU firmware. */
int apple_drm_link_device(struct device *consumer,
			  const struct device_node *display_node);
int apple_drm_t6030_link_device(struct device *consumer);
int apple_drm_t6031_link_device(struct device *consumer);
int apple_drm_t8132_link_device(struct device *consumer);
int apple_drm_t6034_link_device(struct device *consumer);

/* T6041 DCP image shipped with macOS 27.2 (26B123). */
#define APPLE_T6041_DCP_26B123_UUID "964EDE5B-8F78-38C2-A727-519CC9F0AF27"
/* T6041 DCP image shipped with macOS 27.2.1 (26B131). */
#define APPLE_T6041_DCP_26B131_UUID "71F140DC-F18D-31B3-9772-537A5CC8400D"

/*
 * T8132 DCP image shipped with macOS 27.2 (26B123), as the J773g's 27.2 ADT
 * names it for dcp, dcpext0 and dcpext1 alike (they share its __TEXT).
 */
#define APPLE_T8132_DCP_26B123_UUID "B3BA603C-3CA7-3E21-B393-44EB20BD2AEF"
/* T8132 DCP image shipped with macOS 27.2.1 (26B131). */
#define APPLE_T8132_DCP_26B131_UUID "11B730B3-14E7-3271-BCE4-286253FEA170"

/*
 * @np is a @compat_name display processor that the boot loader handed over
 * with the 27.2 (26B123) image @image_uuid: firmware version and
 * compatibility 27.2.0, as aura writes them from the ADT.
 */
static inline bool apple_dcp_image_v27_2(const struct device_node *np,
					 const char *compat_name,
					 const char *image_uuid)
{
	const char *uuid;
	u32 fw[3], compat[3];

	if (!np || !of_device_is_compatible(np, compat_name) ||
	    of_property_count_strings(np, "apple,firmware-uuid") != 1 ||
	    of_property_read_string(np, "apple,firmware-uuid", &uuid) ||
	    strcmp(uuid, image_uuid) ||
	    of_property_count_u32_elems(np, "apple,firmware-version") != 3 ||
	    of_property_count_u32_elems(np, "apple,firmware-compat") != 3 ||
	    of_property_read_u32_array(np, "apple,firmware-version", fw, 3) ||
	    of_property_read_u32_array(np, "apple,firmware-compat", compat, 3))
		return false;

	return fw[0] == 27 && fw[1] == 2 && fw[2] == 0 &&
	       compat[0] == 27 && compat[1] == 2 && compat[2] == 0;
}

static inline bool apple_t8132_dcp_any_v27_2(const struct device_node *np,
					     const char *compat_name)
{
	return apple_dcp_image_v27_2(np, compat_name, APPLE_T8132_DCP_26B123_UUID) ||
	       apple_dcp_image_v27_2(np, compat_name, APPLE_T8132_DCP_26B131_UUID);
}

/*
 * A T8132 internal display processor that the boot loader handed over with
 * a 27.2 image (26B123 or 26B131) and the firmware-27 clock metadata
 * (apple,clock-ids from the ADT's /arm-io/disp0): the firmware-27 backend's,
 * not the M4 26.6.2 one's. Keyed on the processor, the image and the handoff,
 * so a main DCP a boot loader leaves running idle (a Mac mini's) is never
 * adopted. If the boot loader published apple,t8132-dcp-firmware-ready,
 * require it to be 1; absent keeps compatibility with older loaders.
 */
static inline bool apple_t8132_dcp_v27_2(const struct device_node *np)
{
	u32 ready = 1;

	if (!apple_t8132_dcp_any_v27_2(np, "apple,t8132-dcp") ||
	    !of_property_present(np, "apple,clock-ids"))
		return false;
	if (of_property_present(np, "apple,t8132-dcp-firmware-ready") &&
	    (of_property_read_u32(np, "apple,t8132-dcp-firmware-ready", &ready) ||
	     ready != 1))
		return false;
	return true;
}

static inline bool apple_t6041_dcp_any_v27_2(const struct device_node *np,
					     const char *compat_name)
{
	return apple_dcp_image_v27_2(np, compat_name, APPLE_T6041_DCP_26B123_UUID) ||
	       apple_dcp_image_v27_2(np, compat_name, APPLE_T6041_DCP_26B131_UUID);
}

static inline bool apple_t6041_dcp_v27_2(const struct device_node *np)
{
	return apple_t6041_dcp_any_v27_2(np, "apple,t6041-dcp");
}

static inline bool apple_t6041_dcpext_v27_2(const struct device_node *np)
{
	return apple_t6041_dcp_any_v27_2(np, "apple,t6041-dcpext");
}

/*
 * Capture drivers own these kinds from admission through their last sample.
 * Admission succeeds only after the internal panel confirms the matching mix.
 * On camera start, -EOPNOTSUPP means there is no supported indicator provider.
 */
enum apple_dcp_capture_kind {
	APPLE_DCP_CAPTURE_CAMERA,
	APPLE_DCP_CAPTURE_HQ_MIC,
	APPLE_DCP_CAPTURE_LP_MIC,
};

/*
 * apple_dcp_capture_start() admitted the capture while the internal panel is
 * off and another display is lit. The capture is held like one admitted with
 * a confirmed indicator (stop it the same way), but until the panel lights
 * the kernel's indicator is on no lit screen: report the capture as not
 * covered by the kernel, so the desktop shows its own.
 */
#define APPLE_DCP_CAPTURE_PANEL_OFF 2

static inline bool apple_dcp_camera_indicator_described(const struct device_node *np)
{
	return of_node_name_eq(np, "dcp") &&
		of_property_present(np, "apple,camera-indicator-surface");
}

#if IS_REACHABLE(CONFIG_DRM_APPLE)
int apple_dcp_capture_indicator_set(struct device *dcp, enum apple_dcp_capture_kind kind,
				   bool on);
int apple_dcp_capture_start(struct device *dcp, enum apple_dcp_capture_kind kind);
bool apple_dcp_capture_indicator_visible(struct device *dcp, enum apple_dcp_capture_kind kind);
bool apple_dcp_camera_indicator_unsupported(const struct device_node *np);
#else
static inline int apple_dcp_capture_indicator_set(struct device *dcp,
						  enum apple_dcp_capture_kind kind, bool on)
{
	if (!on)
		return 0;
	return kind == APPLE_DCP_CAPTURE_CAMERA ? -EOPNOTSUPP : -ENODEV;
}

static inline int apple_dcp_capture_start(struct device *dcp, enum apple_dcp_capture_kind kind)
{
	return -ENODEV;
}

static inline bool apple_dcp_capture_indicator_visible(struct device *dcp,
						       enum apple_dcp_capture_kind kind)
{
	return false;
}

static inline bool apple_dcp_camera_indicator_unsupported(const struct device_node *np)
{
	return apple_dcp_camera_indicator_described(np);
}
#endif

static inline int apple_dcp_camera_indicator_set(struct device *dcp, bool on)
{
	return apple_dcp_capture_indicator_set(dcp, APPLE_DCP_CAPTURE_CAMERA, on);
}

/*
 * For a capture device whose DT property @prop names the display that confirms
 * its indicator. Starting returns what apple_dcp_capture_start() returns (0 or
 * APPLE_DCP_CAPTURE_PANEL_OFF: held until stopped), 1 when the device has no
 * such property (admitted
 * without an indicator, nothing held), or a negative error.
 */
static inline int apple_dcp_capture_gate_of(struct device *dev, const char *prop,
					    enum apple_dcp_capture_kind kind, bool on)
{
	struct platform_device *dcp;
	struct device_node *node;
	int ret;

	if (!of_property_present(dev->of_node, prop))
		return 1;

	node = of_parse_phandle(dev->of_node, prop, 0);
	if (!node)
		return on ? -ENODEV : 0;

	dcp = of_find_device_by_node(node);
	of_node_put(node);
	if (!dcp)
		return on ? -ENODEV : 0;

	ret = on ? apple_dcp_capture_start(&dcp->dev, kind) :
		   apple_dcp_capture_indicator_set(&dcp->dev, kind, false);
	put_device(&dcp->dev);
	return ret;
}

/*
 * Whether the kernel shows the indicator for every sample of a capture device
 * whose DT property @prop names its display: that display is available and
 * declares an indicator surface. The device's gate then refuses capture while
 * the display cannot confirm the indicator. A camera on a display profile
 * without a completion hook is admitted without one: callers check
 * apple_dcp_camera_indicator_unsupported() for that once the display is bound.
 */
static inline bool apple_dcp_capture_owned_of(const struct device_node *np,
					      const char *prop)
{
	struct device_node *dcp;
	bool owned;

	if (!IS_REACHABLE(CONFIG_DRM_APPLE) || !np)
		return false;
	dcp = of_parse_phandle(np, prop, 0);
	owned = dcp && of_device_is_available(dcp) &&
		of_property_present(dcp, "apple,camera-indicator-surface");
	of_node_put(dcp);
	return owned;
}

/* T8122 internal DCP image shipped with macOS 27.2 (26B123). */
#define APPLE_T8122_DCP_26B123_UUID "93FA4B31-BB97-3B2A-8673-49EA489EE9C1"
/* T8122 internal DCP image shipped with macOS 27.2.1 (26B131). */
#define APPLE_T8122_DCP_26B131_UUID "9D4EC6A2-9F08-38F9-A58B-D05FCBCE917D"

/*
 * The T8122 internal display processor, handed over on a 27.2 image
 * (26B123 or 26B131; both speak the 27.2.0 protocol).
 */
static inline bool apple_t8122_dcp_v27_2(const struct device_node *np)
{
	return apple_dcp_image_v27_2(np, "apple,t8122-dcp",
				     APPLE_T8122_DCP_26B123_UUID) ||
	       apple_dcp_image_v27_2(np, "apple,t8122-dcp",
				     APPLE_T8122_DCP_26B131_UUID);
}

/*
 * The T8122 external display processor on the 27.2 image. The boot loader
 * publishes its firmware version and compatibility but no image UUID; it
 * runs the internal processor's image (its text segment is the internal
 * DCP's region). So it qualifies when both of its own are 27.2.0 and the
 * internal DCP was handed over on the 27.2 image.
 */
static inline bool
apple_t8122_dcpext_v27_2_for_internal(const struct device_node *np,
				      const struct device_node *internal_dcp)
{
	u32 fw[3], compat[3];

	if (!np || !of_device_is_compatible(np, "apple,t8122-dcpext") ||
	    of_property_count_u32_elems(np, "apple,firmware-version") != 3 ||
	    of_property_count_u32_elems(np, "apple,firmware-compat") != 3 ||
	    of_property_read_u32_array(np, "apple,firmware-version", fw, 3) ||
	    of_property_read_u32_array(np, "apple,firmware-compat", compat, 3) ||
	    fw[0] != 27 || fw[1] != 2 || fw[2] != 0 ||
	    compat[0] != 27 || compat[1] != 2 || compat[2] != 0)
		return false;

	return apple_t8122_dcp_v27_2(internal_dcp);
}

static inline bool apple_t8122_dcpext_v27_2(const struct device_node *np)
{
	struct device_node *dcp;
	bool internal;

	if (!np || !of_device_is_compatible(np, "apple,t8122-dcpext"))
		return false;

	dcp = of_find_compatible_node(NULL, NULL, "apple,t8122-dcp");
	internal = apple_t8122_dcpext_v27_2_for_internal(np, dcp);
	of_node_put(dcp);
	return internal;
}

/* T6031 DCP image shipped with macOS 27.2 (26B123). */
#define APPLE_T6031_DCP_26B123_UUID "0C885956-0484-36CA-97D6-0255FA2D4F9E"
/* T6031 DCP image shipped with macOS 27.2.1 (26B131). */
#define APPLE_T6031_DCP_26B131_UUID "B7F1787D-D78F-323D-BDB0-028A2051089A"

/*
 * The T6031 internal display processor, handed over on a 27.2 image
 * (26B123 or 26B131; both speak the 27.2.0 protocol).
 */
static inline bool apple_t6031_dcp_v27_2(const struct device_node *np)
{
	return apple_dcp_image_v27_2(np, "apple,t6031-dcp",
				     APPLE_T6031_DCP_26B123_UUID) ||
	       apple_dcp_image_v27_2(np, "apple,t6031-dcp",
				     APPLE_T6031_DCP_26B131_UUID);
}

/*
 * A T6031 external display processor on the 27.2 image. It shares the internal
 * processor's image (__TEXT); it qualifies when its own firmware version and
 * compatibility are 27.2.0 and the internal DCP was handed over on 27.2.
 */
static inline bool
apple_t6031_dcpext_v27_2_for_internal(const struct device_node *np,
				      const struct device_node *internal_dcp)
{
	u32 fw[3], compat[3];

	if (!np || !of_device_is_compatible(np, "apple,t6031-dcpext") ||
	    of_property_count_u32_elems(np, "apple,firmware-version") != 3 ||
	    of_property_count_u32_elems(np, "apple,firmware-compat") != 3 ||
	    of_property_read_u32_array(np, "apple,firmware-version", fw, 3) ||
	    of_property_read_u32_array(np, "apple,firmware-compat", compat, 3) ||
	    fw[0] != 27 || fw[1] != 2 || fw[2] != 0 ||
	    compat[0] != 27 || compat[1] != 2 || compat[2] != 0)
		return false;

	return apple_t6031_dcp_v27_2(internal_dcp);
}

static inline bool apple_t6031_dcpext_v27_2(const struct device_node *np)
{
	struct device_node *dcp;
	bool internal;

	if (!np || !of_device_is_compatible(np, "apple,t6031-dcpext"))
		return false;

	dcp = of_find_compatible_node(NULL, NULL, "apple,t6031-dcp");
	internal = apple_t6031_dcpext_v27_2_for_internal(np, dcp);
	of_node_put(dcp);
	return internal;
}

/* T6030 DCP image shipped with macOS 27.2 (26B123). */
#define APPLE_T6030_DCP_26B123_UUID "94D7C96F-63F6-3D8A-B208-B3D8E2D3621E"
/* T6030 DCP image shipped with macOS 27.2.1 (26B131). */
#define APPLE_T6030_DCP_26B131_UUID "0E0C22D6-ED59-3FE1-A200-92B12321831B"

/* @uuid names a T6030 DCP image that speaks the 27.2.0 protocol. */
static inline bool apple_t6030_dcp_uuid_v27_2(const char *uuid)
{
	return !strcmp(uuid, APPLE_T6030_DCP_26B123_UUID) ||
	       !strcmp(uuid, APPLE_T6030_DCP_26B131_UUID);
}

/*
 * A T6030 external display processor handed over on the 27.2 image with its
 * display windows (disp-0..5) and clocks for native DRM output (not idle-only).
 */
static inline bool apple_t6030_dcpext_v27_2(const struct device_node *np)
{
	const char *uuid;
	u32 ver[3], ready, idle;

	if (!np || !of_device_is_compatible(np, "apple,t6030-dcpext") ||
	    of_property_read_u32(np, "apple,t6030-dcpext-memory-ready", &ready) ||
	    ready != 1 ||
	    (!of_property_read_u32(np, "apple,t6030-dcpext-272-idle", &idle) &&
	     idle == 1) ||
	    of_property_count_u32_elems(np, "apple,firmware-compat") != 3 ||
	    of_property_read_u32_array(np, "apple,firmware-compat", ver, 3) ||
	    ver[0] != 27 || ver[1] != 2 || ver[2] != 0 ||
	    of_property_read_string(np, "apple,firmware-uuid", &uuid) ||
	    !apple_t6030_dcp_uuid_v27_2(uuid) ||
	    of_property_match_string(np, "reg-names", "disp-0") < 0)
		return false;

	return true;
}

#endif
