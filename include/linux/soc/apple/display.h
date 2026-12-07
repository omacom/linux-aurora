/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _LINUX_SOC_APPLE_DISPLAY_H_
#define _LINUX_SOC_APPLE_DISPLAY_H_

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/of.h>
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

/*
 * A T8132 internal display processor that the boot loader handed over with
 * the 27.2 (26B123) image and the firmware-27 clock metadata (apple,clock-ids
 * from the ADT's /arm-io/disp0): the firmware-27 backend's, not the M4
 * 26.6.2 one's. Keyed on the processor, the image and the handoff, so a main
 * DCP a boot loader leaves running idle (a Mac mini's) is never adopted.
 * If the boot loader published apple,t8132-dcp-firmware-ready, require it
 * to be 1; absent keeps compatibility with older loaders.
 */
static inline bool apple_t8132_dcp_v27_2(const struct device_node *np)
{
	u32 ready = 1;

	if (!apple_dcp_image_v27_2(np, "apple,t8132-dcp",
				   APPLE_T8132_DCP_26B123_UUID) ||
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
 * Software camera indicator (interim, not the secure indicator): a
 * kernel-owned overlay on the internal panel, requested best-effort by the
 * camera driver. set(true) returns 0 once the request is committed, without
 * waiting for the present; a square no present carries within 1 s is
 * withdrawn with a warning. The camera streams regardless of the answer.
 */
#if IS_ENABLED(CONFIG_DRM_APPLE)
int apple_dcp_camera_indicator_set(struct device *dcp, bool on);
#else
static inline int apple_dcp_camera_indicator_set(struct device *dcp, bool on)
{
	return -ENODEV;
}
#endif

/* T8122 internal DCP image shipped with macOS 27.2 (26B123). */
#define APPLE_T8122_DCP_26B123_UUID "93FA4B31-BB97-3B2A-8673-49EA489EE9C1"

/* The T8122 internal display processor, handed over on the 27.2 image. */
static inline bool apple_t8122_dcp_v27_2(const struct device_node *np)
{
	return apple_dcp_image_v27_2(np, "apple,t8122-dcp",
				     APPLE_T8122_DCP_26B123_UUID);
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

/* The T6031 internal display processor, handed over on the 27.2 image. */
static inline bool apple_t6031_dcp_v27_2(const struct device_node *np)
{
	return apple_dcp_image_v27_2(np, "apple,t6031-dcp",
				     APPLE_T6031_DCP_26B123_UUID);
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

#endif
