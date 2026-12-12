/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Apple Silicon DWC3 glue: controller states and the USB2 PHY role choice,
 * kept in a header so that the choice can be tested without the hardware.
 */

#ifndef __DWC3_APPLE_STATE_H
#define __DWC3_APPLE_STATE_H

#include <linux/errno.h>
#include <linux/phy/phy.h>
#include <linux/usb/role.h>

/* See the comment at the top of dwc3-apple.c for how these states are used. */
enum dwc3_apple_state {
	DWC3_APPLE_PROBE_PENDING, /* Before first cable connection, dwc3_core_probe not called */
	DWC3_APPLE_NO_CABLE, /* No cable connected, dwc3 suspended after dwc3_core_exit */
	DWC3_APPLE_HOST, /* Cable connected, dwc3 in host mode */
	DWC3_APPLE_DEVICE, /* Cable connected, dwc3 in device mode */
};

enum dwc3_apple_sleep_phase {
	DWC3_APPLE_SLEEP_IDLE,
	DWC3_APPLE_SLEEP_PREPARING,
	DWC3_APPLE_SLEEP_PREPARED,
	DWC3_APPLE_SLEEP_FINISHING,
	DWC3_APPLE_SLEEP_REMOVING,
};

/**
 * dwc3_apple_usb2_mode_before_reset() - USB2 PHY mode to select before dwc3 leaves reset
 * @target: the state the controller is brought up in
 * @mode: set to the mode to select, or to PHY_MODE_INVALID to select none
 *
 * Device mode is selected before the reset is released, because nothing selects it
 * later. Host mode is left to the xHCI root hub, which selects it once the core is out
 * of reset: on a Type-C port the PHY is already running when the glue brings the core
 * up, and switching it to host mode while the core is held in reset leaves the USB2
 * port without a connection for the whole session.
 *
 * Return: 0, or -EINVAL if @target is not DWC3_APPLE_HOST or DWC3_APPLE_DEVICE.
 */
static inline int dwc3_apple_usb2_mode_before_reset(enum dwc3_apple_state target,
						    enum phy_mode *mode)
{
	switch (target) {
	case DWC3_APPLE_HOST:
		*mode = PHY_MODE_INVALID;
		return 0;
	case DWC3_APPLE_DEVICE:
		*mode = PHY_MODE_USB_DEVICE;
		return 0;
	default:
		*mode = PHY_MODE_INVALID;
		return -EINVAL;
	}
}

/**
 * dwc3_apple_usb3_mode_before_start() - USB3 PHY mode to select before xHCI or gadget starts
 * @target: the state the controller is brought up in
 * @pipe_reset_before_host: true if the controller pulses PHYSOFTRST before xHCI starts
 * @mode: set to the mode to select, or to PHY_MODE_INVALID to route a host once xHCI has reset
 *
 * Device mode routes the USB3 PHY before dwc3_gadget_init(). Host mode routes it while xHCI
 * sets up its SuperSpeed root hub, after xhci_reset() (USBCMD.HCRST) has completed on the
 * dummy PIPE producer and dwc3_xhci_plat_start() has enabled SUSPHY, and before xhci_run():
 * routing the live USB3 PHY before dwc3_host_init() exposes an ongoing SuperSpeed link
 * handshake to HCRST and can leave a partner hub stuck in Rx.Detect. Controllers that must
 * pulse GUSB3PIPECTL.PHYSOFTRST before xHCI starts still route the PHY beforehand.
 *
 * Return: 0, or -EINVAL if @target is not DWC3_APPLE_HOST or DWC3_APPLE_DEVICE.
 */
static inline int dwc3_apple_usb3_mode_before_start(enum dwc3_apple_state target,
						    bool pipe_reset_before_host,
						    enum phy_mode *mode)
{
	switch (target) {
	case DWC3_APPLE_HOST:
		*mode = pipe_reset_before_host ? PHY_MODE_USB_HOST : PHY_MODE_INVALID;
		return 0;
	case DWC3_APPLE_DEVICE:
		*mode = PHY_MODE_USB_DEVICE;
		return 0;
	default:
		*mode = PHY_MODE_INVALID;
		return -EINVAL;
	}
}

/**
 * dwc3_apple_state_for_role() - state a role asks for while the core is stopped for sleep
 * @role: the role asked for
 *
 * Return: the state to bring the controller up in after the sleep.
 */
static inline enum dwc3_apple_state dwc3_apple_state_for_role(enum usb_role role)
{
	switch (role) {
	case USB_ROLE_HOST:
		return DWC3_APPLE_HOST;
	case USB_ROLE_DEVICE:
		return DWC3_APPLE_DEVICE;
	default:
		return DWC3_APPLE_NO_CABLE;
	}
}

/**
 * dwc3_apple_sleep_can_cancel_start() - whether PM_SUSPEND_PREPARE may cancel
 * a pending post-resume start work and keep the controller stopped
 * @phase: current sleep epoch phase
 * @shutting_down: controller shutdown is in progress
 * @sleep_stopped: controller was stopped for the preceding sleep
 * @core_busy: core is still active, exiting, or awaiting reset completion
 * @finish_pending: in-place, tunnel, gadget-disconnect, or recovery finish owed
 * @stop_busy: previous sleep's stop work is still pending or running
 *
 * A host stopped for deep sleep delays its restart by DWC3_APPLE_SLEEP_START_MS
 * after PM_POST_SUSPEND. If a new suspend starts before that delayed work runs
 * and no other finish or teardown work is owed, the notifier can cancel the
 * pending delayed work non-blockingly and reuse the already-stopped state
 * instead of refusing the suspend with -EBUSY.
 *
 * Return: true if cancelling sleep_start_work and keeping the controller
 * stopped is safe, false otherwise.
 */
static inline bool dwc3_apple_sleep_can_cancel_start(enum dwc3_apple_sleep_phase phase,
						     bool shutting_down,
						     bool sleep_stopped,
						     bool core_busy,
						     bool finish_pending,
						     bool stop_busy)
{
	return phase == DWC3_APPLE_SLEEP_FINISHING && !shutting_down &&
	       sleep_stopped && !core_busy && !finish_pending && !stop_busy;
}

#endif /* __DWC3_APPLE_STATE_H */
