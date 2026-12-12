/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _LINUX_SOC_APPLE_T8132_H
#define _LINUX_SOC_APPLE_T8132_H

#include <linux/of.h>
#include <linux/soc/apple/chosen.h>
#include <linux/soc/apple/display.h>
#include <linux/string.h>
#include <linux/types.h>

/*
 * The M4 MacBook Airs, J713 (13-inch) and J715 (15-inch): one board design
 * and boot loader handoff. Their ADTs differ in the panel, the speakers, the
 * radio's firmware island and per-machine trims, all of which their device
 * trees describe.
 */
static inline bool apple_t8132_air(void)
{
	return of_machine_is_compatible("apple,j713") ||
	       of_machine_is_compatible("apple,j715");
}

/*
 * The other M4 Macs: the MacBook Pro 14-inch (J604), the Mac mini (J773g)
 * and the iMacs (J623, J624). The J604 and J773g ADTs are read; the iMacs
 * have none yet.
 */
static inline bool apple_t8132_pro_mini_imac(void)
{
	return of_machine_is_compatible("apple,j604") ||
	       of_machine_is_compatible("apple,j623") ||
	       of_machine_is_compatible("apple,j624") ||
	       of_machine_is_compatible("apple,j773g");
}

/*
 * The OS firmware the M4 PMP, PMGR ownership, display and GPU paths are
 * qualified on, as the boot loader reports it: macOS 26.6.2 (iBoot
 * mBoot-18000.161.10). These paths depend on the firmware, not the board.
 */
static inline bool apple_t8132_qualified_firmware(void)
{
	const char *version;

	return of_machine_is_compatible("apple,t8132") &&
	       !aurora_chosen_read_string(of_chosen, "os-fw-version", &version) &&
	       !strcmp(version, "26.6.2");
}

/*
 * The firmware-dependent M4 paths: every M4 Mac on the qualified firmware,
 * and the Airs on any firmware, as before.
 */
static inline bool apple_t8132_firmware_path(void)
{
	return apple_t8132_air() || apple_t8132_qualified_firmware();
}

/*
 * Whether @np carries the 26.6.2 firmware version tuple on its own node.
 */
static inline bool apple_t8132_dcp_fw_26_6_2(const struct device_node *np)
{
	u32 version[3];

	return np &&
	       of_property_count_u32_elems(np, "apple,firmware-version") == 3 &&
	       !of_property_read_u32_array(np, "apple,firmware-version", version, 3) &&
	       version[0] == 26 && version[1] == 6 && version[2] == 2;
}

/*
 * Whether @np is an internal T8132 display processor handed over for the M4
 * retained backend (iomfb_m4.c), keyed on @np's own handoff properties rather
 * than a board or global /chosen check:
 * - firmware-27 clocks (apple,clock-ids) select the firmware-27 backend;
 * - the borrowed layout requires the qualified 26.6.2 firmware version on @np;
 * - if the boot loader published apple,t8132-dcp-firmware-ready, require 1
 *   (an explicit 0 refuses adoption even on 26.6.2);
 * - if the marker is absent (older loader), 26.6.2 on @np suffices.
 */
static inline bool apple_t8132_dcp_m4_ready(const struct device_node *np)
{
	u32 ready = 0;

	if (!np || !of_device_is_compatible(np, "apple,t8132-dcp") ||
	    of_property_present(np, "apple,clock-ids") ||
	    !apple_t8132_dcp_fw_26_6_2(np))
		return false;
	if (of_property_present(np, "apple,t8132-dcp-firmware-ready"))
		return !of_property_read_u32(np, "apple,t8132-dcp-firmware-ready",
					     &ready) &&
		       ready == 1;
	return true;
}

/*
 * Whether @np is an external T8132 display processor handed over for the M4
 * retained backend: no firmware-27 clocks, qualified 26.6.2 firmware on @np,
 * and apple,t8132-dcpext-firmware-ready set to 1 on @np.
 */
static inline bool apple_t8132_dcpext_m4_ready(const struct device_node *np)
{
	u32 ready = 0;

	if (!np || !of_device_is_compatible(np, "apple,t8132-dcpext") ||
	    of_property_present(np, "apple,clock-ids") ||
	    !apple_t8132_dcp_fw_26_6_2(np))
		return false;
	return !of_property_read_u32(np, "apple,t8132-dcpext-firmware-ready",
				     &ready) &&
	       ready == 1;
}

/*
 * Whether @np is an available T8132 display processor (internal or external)
 * handed over with firmware-27 clocks (apple,clock-ids). On an internal DCP,
 * an explicit apple,t8132-dcp-firmware-ready != 1 refuses adoption.
 */
static inline bool apple_t8132_dcp_v27_clocks_ready(const struct device_node *np)
{
	u32 ready = 1;

	if (!np || !of_device_is_available(np) ||
	    !of_property_present(np, "apple,clock-ids"))
		return false;
	if (of_device_is_compatible(np, "apple,t8132-dcp") &&
	    of_property_present(np, "apple,t8132-dcp-firmware-ready") &&
	    (of_property_read_u32(np, "apple,t8132-dcp-firmware-ready", &ready) ||
	     ready != 1))
		return false;
	return true;
}

/*
 * A T8132 external display processor handed over with a 27.2 image (26B123 or
 * 26B131): it runs the firmware-27 backend (iomfb_v27.c), not the M4 26.6.2
 * one (iomfb_m4.c). What decides it is what the loader handed over: the
 * processor and the pinned 27.2 image with its 27.2 firmware compat. The
 * Mac mini's (J773g) dcpext0 drives the HDMI port that way and the MacBook
 * Air's (J713) dcpext0 and dcpext1 the USB-C ports; a board whose external
 * display is not ready keeps these nodes disabled in its tree. Kept here,
 * not in display.h, whose T6041 helpers key on the processor alone.
 */
static inline bool apple_t8132_dcpext_v27_2(const struct device_node *np)
{
	return apple_t8132_dcp_any_v27_2(np, "apple,t8132-dcpext");
}

/*
 * Such a processor whose node describes a DP-to-HDMI converter on a fixed
 * PHY (its HDMI hot-plug line), as the J773g's dcpext0: a desktop external
 * processor, driven as the J575c's dcpext0 is.
 */
static inline bool apple_t8132_dcpext_hdmi_v27_2(const struct device_node *np)
{
	return apple_t8132_dcpext_v27_2(np) && of_property_present(np, "hdmi-hpd-gpios");
}

/*
 * The radio port the Airs have: reg-on on the SMC's gP13 with the same
 * template, and the radio's two ordinary streams managed on port 0 of the
 * built-in PCIe controller. The J604 and J773g ADTs match; the iMacs are
 * assumed to.
 */
static inline bool apple_t8132_managed_radio(void)
{
	return apple_t8132_air() || apple_t8132_pro_mini_imac();
}

/*
 * The Airs' USB-C host sequence: a DWC3 enters host mode before core init
 * and gets the CIO setup before xHCI starts. Every M4 Mac has these ATCs.
 */
static inline bool apple_t8132_usb_host_first(void)
{
	return apple_t8132_air() || apple_t8132_pro_mini_imac();
}

/*
 * The Airs' MTP keyboard and trackpad, which iBoot leaves running: the
 * J604 has the same.
 */
static inline bool apple_t8132_live_mtp(void)
{
	return apple_t8132_air() || of_machine_is_compatible("apple,j604");
}

/*
 * T8132 boards with USB4/Thunderbolt host routers wired for native CIO sleep
 * (DART clock-protection slices and ATC PHY CIO sleep hooks).
 */
static inline bool apple_t8132_cio_sleep(void)
{
	return apple_t8132_air() || of_machine_is_compatible("apple,j604") ||
	       of_machine_is_compatible("apple,j773g");
}

#endif
