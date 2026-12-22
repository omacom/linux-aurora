// SPDX-License-Identifier: (GPL-2.0-only OR MIT) AND GPL-2.0-only
/*
 * Apple RTKit IPC library
 * Copyright (C) The Asahi Linux Contributors
 */

#include "rtkit-internal.h"
#include <linux/soc/apple/dcp-v27-sleep.h>
#include <linux/of.h>

#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/jiffies.h>
#include <linux/of.h>
#include <linux/overflow.h>
#include <linux/ktime.h>
#include <linux/delay.h>
#include <linux/sizes.h>
#include <linux/soc/apple/dart.h>
#include <linux/soc/apple/sleep.h>
#include <linux/suspend.h>

#if IS_ENABLED(CONFIG_APPLE_RTKIT_KUNIT_TEST)
#include <kunit/static_stub.h>
#endif

enum {
	APPLE_RTKIT_PWR_STATE_OFF = 0x00, /* power off, cannot be restarted */
	APPLE_RTKIT_PWR_STATE_SLEEP = 0x01, /* sleeping, can be restarted */
	APPLE_RTKIT_PWR_STATE_IDLE = 0x201, /* sleeping, retain state */
	APPLE_RTKIT_PWR_STATE_PWRGATE = 0x202,
	APPLE_RTKIT_PWR_STATE_QUIESCED = 0x10, /* running but no communication */
	APPLE_RTKIT_PWR_STATE_ON = 0x20, /* normal operating state */
	APPLE_RTKIT_PWR_STATE_INIT = 0x220, /* init after starting the coproc */
};

enum {
	APPLE_RTKIT_EP_MGMT = 0,
	APPLE_RTKIT_EP_CRASHLOG = 1,
	APPLE_RTKIT_EP_SYSLOG = 2,
	APPLE_RTKIT_EP_DEBUG = 3,
	APPLE_RTKIT_EP_IOREPORT = 4,
	APPLE_RTKIT_EP_COREANALYTICS = 7,
	APPLE_RTKIT_EP_PMP_AUX = 7,
	APPLE_RTKIT_EP_OSLOG = 8,
	APPLE_RTKIT_EP_TRACEKIT = 0xa,
};

#define APPLE_RTKIT_MGMT_TYPE GENMASK_ULL(59, 52)

enum {
	APPLE_RTKIT_MGMT_HELLO = 1,
	APPLE_RTKIT_MGMT_HELLO_REPLY = 2,
	APPLE_RTKIT_MGMT_STARTEP = 5,
	APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE = 6,
	APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE_ACK = 7,
	APPLE_RTKIT_MGMT_EPMAP = 8,
	APPLE_RTKIT_MGMT_EPMAP_REPLY = 8,
	APPLE_RTKIT_MGMT_SET_AP_PWR_STATE = 0xb,
	APPLE_RTKIT_MGMT_SET_AP_PWR_STATE_ACK = 0xb,
	/* Sent by some co-processors once idle after an IOP IDLE request, argument 0. */
	APPLE_RTKIT_MGMT_IDLE_NOTIFY = 0xc,
};

#define APPLE_RTKIT_MGMT_HELLO_MINVER GENMASK_ULL(15, 0)
#define APPLE_RTKIT_MGMT_HELLO_MAXVER GENMASK_ULL(31, 16)

#define APPLE_RTKIT_MGMT_EPMAP_LAST   BIT_ULL(51)
#define APPLE_RTKIT_MGMT_EPMAP_BASE   GENMASK_ULL(34, 32)
#define APPLE_RTKIT_MGMT_EPMAP_BITMAP GENMASK_ULL(31, 0)

#define APPLE_RTKIT_MGMT_EPMAP_REPLY_MORE BIT_ULL(0)

#define APPLE_RTKIT_MGMT_STARTEP_EP   GENMASK_ULL(39, 32)
#define APPLE_RTKIT_MGMT_STARTEP_FLAG BIT_ULL(1)

#define APPLE_RTKIT_MGMT_PWR_STATE GENMASK_ULL(15, 0)

#define APPLE_RTKIT_POLLED_STEP_US 10
#define APPLE_RTKIT_POLLED_LOOPS   20000

#define APPLE_RTKIT_CRASHLOG_CRASH 1

#define APPLE_RTKIT_BUFFER_REQUEST	1
#define APPLE_RTKIT_BUFFER_REQUEST_SIZE GENMASK_ULL(51, 44)
#define APPLE_RTKIT_BUFFER_REQUEST_IOVA GENMASK_ULL(43, 0)

#define APPLE_RTKIT_SYSLOG_TYPE GENMASK_ULL(59, 52)

/* IOReport message types: sample trigger/reply (0x4), legend/init notifications (0x8/0xc) */
#define APPLE_RTKIT_IOREPORT_SAMPLE 0x4
#define APPLE_RTKIT_IOREPORT_UNKNOWN1 0x8
#define APPLE_RTKIT_IOREPORT_UNKNOWN2 0xc
#define APPLE_RTKIT_IOREPORT_TIMEOUT_MS 1000

#define APPLE_RTKIT_SYSLOG_LOG 5

#define APPLE_RTKIT_SYSLOG_INIT	     8
#define APPLE_RTKIT_SYSLOG_N_ENTRIES GENMASK_ULL(7, 0)
#define APPLE_RTKIT_SYSLOG_MSG_SIZE  GENMASK_ULL(31, 24)

#define APPLE_RTKIT_OSLOG_TYPE GENMASK_ULL(63, 56)
#define APPLE_RTKIT_OSLOG_BUFFER_REQUEST 1
#define APPLE_RTKIT_OSLOG_LOG 2
#define APPLE_RTKIT_OSLOG_SIZE GENMASK_ULL(55, 36)
#define APPLE_RTKIT_OSLOG_IOVA GENMASK_ULL(35, 0)

#define APPLE_RTKIT_KDEBUG_TYPE GENMASK_ULL(55, 48)
#define APPLE_RTKIT_KDEBUG_DATA GENMASK_ULL(47, 0)

enum {
	APPLE_RTKIT_KDEBUG_GET_BUFFER = 1,
	APPLE_RTKIT_KDEBUG_SET_BUFFER0 = 1,
	APPLE_RTKIT_KDEBUG_SET_BUFFER1 = 2,
	APPLE_RTKIT_KDEBUG_PREALLOC_BUFFER0 = 2,
	APPLE_RTKIT_KDEBUG_PREALLOC_BUFFER1 = 3,
	APPLE_RTKIT_KDEBUG_START = 8,
};

#define APPLE_RTKIT_KDEBUG_ENTRY_SIZE 0x20
#define APPLE_RTKIT_KDEBUG_BUF_ALIGN  SZ_16K
#define APPLE_RTKIT_KDEBUG_BUF1_SIZE  SZ_8K
/* The firmware gives the entry count; cap what it can make the kernel pin. */
#define APPLE_RTKIT_KDEBUG_BUF0_MAX   SZ_4M

#define APPLE_RTKIT_CA_TYPE GENMASK_ULL(55, 54)
#define APPLE_RTKIT_CA_UNIT_1M BIT_ULL(53)
#define APPLE_RTKIT_CA_UNIT_4K BIT_ULL(52)
#define APPLE_RTKIT_CA_COUNT GENMASK_ULL(51, 44)
#define APPLE_RTKIT_CA_IOVA GENMASK_ULL(43, 0)
#define APPLE_RTKIT_CA_EVENT_ID GENMASK_ULL(47, 32)
#define APPLE_RTKIT_CA_BUFFER_REQUEST 0
#define APPLE_RTKIT_CA_BUFFER_REPLY 1
#define APPLE_RTKIT_CA_EVENT 2
#define APPLE_RTKIT_CA_EVENT_ACK 3

#define APPLE_ASC_CPU_CONTROL_RUN BIT(4)

/* From the CPU control register. Both bits wait for the firmware's last message to be read. */
#define APPLE_ASC_CPU_STATUS 4
#define APPLE_ASC_CPU_STATUS_STOPPED BIT(1)
#define APPLE_ASC_CPU_STATUS_IDLE BIT(5)
#define APPLE_ASC_CPU_STATUS_DOWN (APPLE_ASC_CPU_STATUS_STOPPED | APPLE_ASC_CPU_STATUS_IDLE)

#define APPLE_RTKIT_MIN_SUPPORTED_VERSION 11
#define APPLE_RTKIT_MAX_SUPPORTED_VERSION 12

/* Default wait for each handshake reply, see apple_rtkit_set_handshake_timeout() */
#define APPLE_RTKIT_HANDSHAKE_TIMEOUT_MS 1000

/* Keep the sleep RX hold with the RTKit allocation. */
struct apple_rtkit_private {
	struct apple_rtkit rtk;
	bool rx_held;
};

static struct apple_rtkit_private *apple_rtkit_private(struct apple_rtkit *rtk)
{
	return container_of(rtk, struct apple_rtkit_private, rtk);
}

struct apple_rtkit_rx_work {
	struct apple_rtkit *rtk;
	u8 ep;
	u64 msg;
	u64 received_ns;
	struct work_struct work;
};

bool apple_rtkit_is_running(struct apple_rtkit *rtk)
{
	if (rtk->crashed)
		return false;
	if ((rtk->iop_power_state & 0xff) != APPLE_RTKIT_PWR_STATE_ON)
		return false;
	if ((rtk->ap_power_state & 0xff) != APPLE_RTKIT_PWR_STATE_ON)
		return false;
	return true;
}
EXPORT_SYMBOL_GPL(apple_rtkit_is_running);

bool apple_rtkit_is_crashed(struct apple_rtkit *rtk)
{
	return rtk->crashed;
}
EXPORT_SYMBOL_GPL(apple_rtkit_is_crashed);

static bool apple_rtkit_coproc_places_buffers(struct apple_rtkit *rtk)
{
	return rtk->ops->flags & APPLE_RTKIT_COPROC_PLACES_BUFFERS;
}

static bool apple_rtkit_needs_coreanalytics(struct apple_rtkit *rtk)
{
	return rtk->ops->flags & APPLE_RTKIT_NEEDS_COREANALYTICS;
}

/*
 * Endpoint 7 carries CoreAnalytics, or the auxiliary buffer of registry-v2 PMP
 * firmware. The endpoint map starts it, and the dispatcher serves it, only then.
 */
static bool apple_rtkit_ep7_served(struct apple_rtkit *rtk)
{
	return rtk->pmp_registry_v2 || apple_rtkit_needs_coreanalytics(rtk);
}

static bool apple_rtkit_firmware_owns_crashlog(struct apple_rtkit *rtk)
{
	return rtk->ops->flags & APPLE_RTKIT_FIRMWARE_OWNED_CRASHLOG;
}

/*
 * Whether RTKit maps a crash log the firmware placed at its own address: one rule for
 * the buffer request on an endpoint the firmware announced and for the crash report on
 * one it left out of its map. Not when the client says the firmware owns that buffer
 * (taken unmapped) or sets placed buffers up itself (shmem_setup); otherwise it is
 * mapped if apple_dart_fw_range() accepts it (apple_rtkit_crashlog_map()).
 */
static bool apple_rtkit_maps_placed_crashlog(struct apple_rtkit *rtk)
{
	return !apple_rtkit_firmware_owns_crashlog(rtk) &&
	       !rtk->ops->shmem_setup && !rtk->ops->shmem_setup_ep;
}

static int apple_rtkit_crashlog_map(struct apple_rtkit *rtk, u64 msg);

/* The crashlog endpoint is started while the endpoint map is handled. */
static bool apple_rtkit_early_crashlog(struct apple_rtkit *rtk)
{
	return apple_rtkit_coproc_places_buffers(rtk) ||
	       (rtk->ops->flags & APPLE_RTKIT_EARLY_CRASHLOG);
}

static int apple_rtkit_management_send(struct apple_rtkit *rtk, u8 type,
					u64 msg)
{
	int ret;

	msg &= ~APPLE_RTKIT_MGMT_TYPE;
	msg |= FIELD_PREP(APPLE_RTKIT_MGMT_TYPE, type);
	ret = apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_MGMT, msg, NULL, false);

	if (ret)
		dev_err(rtk->dev,
			"RTKit: Failed to send management message type 0x%02x: %d\n",
			type, ret);

	return ret;
}

static int apple_rtkit_ans_fail(struct apple_rtkit *rtk, int error)
{
	/* Sticky until a new reversible transaction; never a buffer lifetime fence. */
	if (!READ_ONCE(rtk->ans_error))
		WRITE_ONCE(rtk->ans_error, error);
	rtk->boot_result = error;
	complete_all(&rtk->epmap_completion);
	complete_all(&rtk->iop_pwr_ack_completion);
	complete_all(&rtk->ap_pwr_ack_completion);
	return error;
}

static void apple_rtkit_management_rx_hello(struct apple_rtkit *rtk, u64 msg)
{
	u64 reply;

	int min_ver = FIELD_GET(APPLE_RTKIT_MGMT_HELLO_MINVER, msg);
	int max_ver = FIELD_GET(APPLE_RTKIT_MGMT_HELLO_MAXVER, msg);
	int want_ver = min(APPLE_RTKIT_MAX_SUPPORTED_VERSION, max_ver);
	int ret;

	if (rtk->ans_wake) {
		if (rtk->ans_hello || min_ver != 12 || max_ver != 12) {
			apple_rtkit_ans_fail(rtk, -EPROTO);
			return;
		}
		rtk->ans_hello = true;
	}

	if (rtk->ops->protocol_version)
		want_ver = rtk->ops->protocol_version;
	dev_dbg(rtk->dev, "RTKit: Min ver %d, max ver %d\n", min_ver, max_ver);

	if (min_ver > APPLE_RTKIT_MAX_SUPPORTED_VERSION) {
		dev_err(rtk->dev, "RTKit: Firmware min version %d is too new\n",
			min_ver);
		goto abort_boot;
	}

	if (max_ver < APPLE_RTKIT_MIN_SUPPORTED_VERSION) {
		dev_err(rtk->dev, "RTKit: Firmware max version %d is too old\n",
			max_ver);
		goto abort_boot;
	}
	if (want_ver < min_ver || want_ver > max_ver) {
		dev_err(rtk->dev, "RTKit: required protocol %d outside remote range %d..%d\n",
			want_ver, min_ver, max_ver);
		goto abort_boot;
	}

	dev_dbg(rtk->dev, "RTKit: Initializing (protocol version %d)\n",
		 want_ver);
	rtk->version = want_ver;

	reply = FIELD_PREP(APPLE_RTKIT_MGMT_HELLO_MINVER, want_ver);
	reply |= FIELD_PREP(APPLE_RTKIT_MGMT_HELLO_MAXVER, want_ver);
	ret = apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_HELLO_REPLY, reply);
	if (rtk->ans_wake && ret)
		apple_rtkit_ans_fail(rtk, ret);

	return;

abort_boot:
	rtk->boot_result = -EINVAL;
	complete_all(&rtk->epmap_completion);
}

/*
 * Endpoint map of a retained wake: the endpoints and their buffers are still
 * set up, so answer with the started endpoints of this part of the map, as
 * the native retained wake does, and start nothing. A started endpoint that
 * the firmware no longer offers fails the wake.
 */
static void apple_rtkit_management_rx_epmap_retained(struct apple_rtkit *rtk, u64 msg,
						     u32 base, unsigned long bitmap)
{
	unsigned long started = 0;
	u64 reply;
	int i;

	for (i = 0; i < 32 && 32 * base + i < APPLE_RTKIT_MAX_ENDPOINTS; i++)
		if (test_bit(32 * base + i, rtk->started))
			started |= BIT(i);
	if (started & ~bitmap) {
		dev_err(rtk->dev, "RTKit: retained endpoints %#lx missing from map %#lx (base %u)\n",
			started & ~bitmap, bitmap, base);
		rtk->boot_result = -EPROTO;
		complete_all(&rtk->epmap_completion);
		return;
	}
	/*
	 * Bit 0 of a reply is also MORE: a last part cannot echo endpoint
	 * 32 * base there. The DCP's map has two parts, and its endpoint 0
	 * (management) is in the first.
	 */
	if ((msg & APPLE_RTKIT_MGMT_EPMAP_LAST) && (started & APPLE_RTKIT_MGMT_EPMAP_REPLY_MORE)) {
		dev_err(rtk->dev, "RTKit: retained endpoint %u cannot be echoed in the last map part\n",
			32 * base);
		rtk->boot_result = -EPROTO;
		complete_all(&rtk->epmap_completion);
		return;
	}

	reply = FIELD_PREP(APPLE_RTKIT_MGMT_EPMAP_BASE, base) | started;
	if (msg & APPLE_RTKIT_MGMT_EPMAP_LAST)
		reply |= APPLE_RTKIT_MGMT_EPMAP_LAST;
	else
		reply |= APPLE_RTKIT_MGMT_EPMAP_REPLY_MORE;
	apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_EPMAP_REPLY, reply);

	if (msg & APPLE_RTKIT_MGMT_EPMAP_LAST) {
		rtk->boot_result = 0;
		complete_all(&rtk->epmap_completion);
	}
}

static void apple_rtkit_management_rx_epmap(struct apple_rtkit *rtk, u64 msg)
{
	int i, ep, ret;
	u64 reply;
	unsigned long bitmap = FIELD_GET(APPLE_RTKIT_MGMT_EPMAP_BITMAP, msg);
	u32 base = FIELD_GET(APPLE_RTKIT_MGMT_EPMAP_BASE, msg);

	/* ANS's wake: the endpoint map as before the sleep, no new endpoint or buffer negotiation. */
	if (rtk->ans_wake) {
		bool last = msg & APPLE_RTKIT_MGMT_EPMAP_LAST;

		if (READ_ONCE(rtk->ans_error) || !rtk->ans_hello ||
		    base != rtk->ans_map_next || base > 1 ||
		    bitmap != (base ? 0x3 : 0x51f) || last != !!base) {
			apple_rtkit_ans_fail(rtk, -EPROTO);
			return;
		}
		rtk->ans_map_next++;
	}

	dev_dbg(rtk->dev,
		"RTKit: received endpoint bitmap 0x%lx with base 0x%x\n",
		bitmap, base);

	for_each_set_bit(i, &bitmap, 32) {
		ep = 32 * base + i;
		dev_dbg(rtk->dev, "RTKit: Discovered endpoint 0x%02x\n", ep);
		set_bit(ep, rtk->endpoints);
	}

	/*
	 * Co-processors that place all buffers, and clients that explicitly
	 * request early crashlog startup, need the endpoint before the map is
	 * acknowledged: G17P can request its crash DVA right after.
	 */
	if (!rtk->warm_restart && apple_rtkit_early_crashlog(rtk) && base == 0 &&
	    test_bit(APPLE_RTKIT_EP_CRASHLOG, &bitmap)) {
		ret = apple_rtkit_start_ep(rtk, APPLE_RTKIT_EP_CRASHLOG);
		if (ret) {
			rtk->boot_result = ret;
			complete_all(&rtk->epmap_completion);
			return;
		}
	}

	/* macOS's secure side sends each part back unchanged. */
	if (rtk->port_only) {
		apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_EPMAP_REPLY, msg);
		if (msg & APPLE_RTKIT_MGMT_EPMAP_LAST) {
			rtk->boot_result = 0;
			complete_all(&rtk->epmap_completion);
		}
		return;
	}
	if (rtk->retained_wake) {
		apple_rtkit_management_rx_epmap_retained(rtk, msg, base, bitmap);
		return;
	}

	reply = FIELD_PREP(APPLE_RTKIT_MGMT_EPMAP_BASE, base);
	if (msg & APPLE_RTKIT_MGMT_EPMAP_LAST)
		reply |= APPLE_RTKIT_MGMT_EPMAP_LAST;
	else
		reply |= APPLE_RTKIT_MGMT_EPMAP_REPLY_MORE;

	/*
	 * macOS's reply to a restarted DCP echoes the map, and adds bit 1 to the
	 * first part: 0x51d becomes 0x51f. It starts no endpoints. Measured under
	 * aura, 3 of 3. Why bit 1 isn't known, but ep 1 is the crash log's.
	 */
	if (rtk->warm_restart) {
		if (msg & APPLE_RTKIT_MGMT_EPMAP_LAST)
			reply |= bitmap & rtk->warm_last_mask;
		else
			reply |= bitmap | BIT_ULL(1);
	}

	ret = apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_EPMAP_REPLY, reply);
	if (rtk->ans_wake && ret) {
		apple_rtkit_ans_fail(rtk, ret);
		return;
	}

	if (!(msg & APPLE_RTKIT_MGMT_EPMAP_LAST))
		return;

	if (rtk->warm_restart) {
		rtk->warm_restart = false;
		rtk->boot_result = 0;
		complete_all(&rtk->epmap_completion);
		return;
	}
	if (!test_bit(APPLE_RTKIT_EP_CRASHLOG, rtk->endpoints))
		dev_dbg(rtk->dev, "RTKit: crashlog endpoint not in the endpoint map\n");

	for_each_set_bit(ep, rtk->endpoints, APPLE_RTKIT_APP_ENDPOINT_START) {
		switch (ep) {
		/* the management endpoint is started by default */
		case APPLE_RTKIT_EP_MGMT:
			break;

		case APPLE_RTKIT_EP_COREANALYTICS:
			if (!apple_rtkit_ep7_served(rtk))
				break;
			fallthrough;

		/* without starting these RTKit refuses to boot */
		case APPLE_RTKIT_EP_SYSLOG:
		case APPLE_RTKIT_EP_CRASHLOG:
		case APPLE_RTKIT_EP_DEBUG:
		case APPLE_RTKIT_EP_IOREPORT:
		case APPLE_RTKIT_EP_OSLOG:
		case APPLE_RTKIT_EP_TRACEKIT:
			/* already started while handling the map */
			if (ep == APPLE_RTKIT_EP_CRASHLOG &&
			    apple_rtkit_early_crashlog(rtk))
				break;
			dev_dbg(rtk->dev,
				"RTKit: Starting system endpoint 0x%02x\n", ep);
			ret = apple_rtkit_start_ep(rtk, ep);
			/* #607: start kdebug, which then asks for its buffers. */
			if (!ret && rtk->sync_syslog_ack && ep == APPLE_RTKIT_EP_DEBUG)
				ret = apple_rtkit_send_message(rtk, ep,
							       FIELD_PREP(APPLE_RTKIT_KDEBUG_TYPE,
									  APPLE_RTKIT_KDEBUG_START),
							       NULL, false);
			if (ret) {
				rtk->boot_result = ret;
				complete_all(&rtk->epmap_completion);
				return;
			}
			break;

		default:
			dev_warn(rtk->dev,
				 "RTKit: Unknown system endpoint: 0x%02x\n",
				 ep);
		}
	}

	rtk->boot_result = 0;
	complete_all(&rtk->epmap_completion);
}

static void apple_rtkit_management_rx_iop_pwr_ack(struct apple_rtkit *rtk,
						  u64 msg)
{
	unsigned int new_state = FIELD_GET(APPLE_RTKIT_MGMT_PWR_STATE, msg);

	if (rtk->ans_wake && (!rtk->ans_hello || rtk->ans_map_next != 2 ||
			     new_state != APPLE_RTKIT_PWR_STATE_ON)) {
		apple_rtkit_ans_fail(rtk, -EPROTO);
		return;
	}

	dev_dbg(rtk->dev, "RTKit: IOP power state transition: 0x%x -> 0x%x\n",
		rtk->iop_power_state, new_state);
	WRITE_ONCE(rtk->iop_power_state, new_state);
	if (new_state == APPLE_RTKIT_PWR_STATE_ON)
		rtk->crashlog_retained = false;

	/*
	 * A retained wake: a co-processor may report QUIESCED when it starts
	 * running and wait for an ON request before its HELLO. Ask once, and
	 * wait for ON.
	 */
	if (rtk->retained_wake && new_state != APPLE_RTKIT_PWR_STATE_ON) {
		if (new_state == APPLE_RTKIT_PWR_STATE_QUIESCED && !rtk->retained_on_sent) {
			rtk->retained_on_sent = true;
			apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE,
						    FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE,
							       APPLE_RTKIT_PWR_STATE_ON));
			return;
		}
		dev_err(rtk->dev, "RTKit: unexpected IOP power state 0x%x on retained wake\n",
			new_state);
		/* Whichever wait the wake is in: the map, or IOP ON after it. */
		rtk->boot_result = -EPROTO;
		complete_all(&rtk->epmap_completion);
		complete_all(&rtk->iop_pwr_ack_completion);
		return;
	}

	complete_all(&rtk->iop_pwr_ack_completion);
}

static void apple_rtkit_management_rx_ap_pwr_ack(struct apple_rtkit *rtk,
						 u64 msg)
{
	unsigned int new_state = FIELD_GET(APPLE_RTKIT_MGMT_PWR_STATE, msg);

	/* The strict ANS transaction never accepts masked legacy encodings. */
	if (READ_ONCE(rtk->ans_wake) && new_state != APPLE_RTKIT_PWR_STATE_ON) {
		apple_rtkit_ans_fail(rtk, -EPROTO);
		return;
	}

	dev_dbg(rtk->dev, "RTKit: AP power state transition: 0x%x -> 0x%x\n",
		rtk->ap_power_state, new_state);
	rtk->ap_power_state = new_state;

	complete_all(&rtk->ap_pwr_ack_completion);
}

static void apple_rtkit_management_rx(struct apple_rtkit *rtk, u64 msg)
{
	u8 type = FIELD_GET(APPLE_RTKIT_MGMT_TYPE, msg);

	switch (type) {
	case APPLE_RTKIT_MGMT_HELLO:
		apple_rtkit_management_rx_hello(rtk, msg);
		break;
	case APPLE_RTKIT_MGMT_EPMAP:
		apple_rtkit_management_rx_epmap(rtk, msg);
		break;
	case APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE_ACK:
		apple_rtkit_management_rx_iop_pwr_ack(rtk, msg);
		break;
	case APPLE_RTKIT_MGMT_SET_AP_PWR_STATE_ACK:
		apple_rtkit_management_rx_ap_pwr_ack(rtk, msg);
		break;
	case APPLE_RTKIT_MGMT_IDLE_NOTIFY:
		if (READ_ONCE(rtk->strict_idle_waiting) && !(msg & GENMASK_ULL(51, 0)) &&
		    rtk->iop_power_state == APPLE_RTKIT_PWR_STATE_IDLE &&
		    rtk->ap_power_state == APPLE_RTKIT_PWR_STATE_IDLE)
			complete(&rtk->strict_idle_done);
		dev_dbg(rtk->dev, "RTKit: co-processor idle: 0x%llx\n", msg);
		break;
	default:
		dev_warn_ratelimited(
			rtk->dev,
			"RTKit: unknown management message: 0x%llx (type: 0x%02x)\n",
			msg, type);
	}
}

static int apple_rtkit_alloc_first_shmem(struct apple_rtkit *rtk, u8 ep,
					 struct apple_rtkit_shmem *buffer)
{
	/* The crash log's buffer is asked for only at a crash: serve it after a strict restart too. */
	if (READ_ONCE(rtk->strict_retained_buffers) && ep != APPLE_RTKIT_EP_CRASHLOG)
		return -EPROTO;

	if (rtk->ops->shmem_setup_ep)
		return rtk->ops->shmem_setup_ep(rtk->cookie, ep, buffer);
	if (rtk->ops->shmem_setup)
		return rtk->ops->shmem_setup(rtk->cookie, buffer);

	buffer->buffer = dma_alloc_coherent(rtk->dev, buffer->size,
					    &buffer->iova, GFP_KERNEL);
	return buffer->buffer ? 0 : -ENOMEM;
}

static int apple_rtkit_alloc_shmem(struct apple_rtkit *rtk, u8 ep,
				   struct apple_rtkit_shmem *buffer)
{
	if (READ_ONCE(rtk->ans_hold))
		return apple_rtkit_ans_fail(rtk, -EBUSY);
	return apple_rtkit_alloc_first_shmem(rtk, ep, buffer);
}

static void apple_rtkit_free_buffer(struct apple_rtkit *rtk,
				    struct apple_rtkit_shmem *bfr)
{
	if (bfr->size == 0)
		return;

	if (bfr == &rtk->crashlog_buffer && rtk->crashlog_placed) {
		memunmap(bfr->buffer);
		rtk->crashlog_placed = false;
	} else if (rtk->ops->shmem_destroy) {
		rtk->ops->shmem_destroy(rtk->cookie, bfr);
	} else if (bfr->buffer) {
		dma_free_coherent(rtk->dev, bfr->size, bfr->buffer, bfr->iova);
	}

	bfr->buffer = NULL;
	bfr->iomem = NULL;
	bfr->iova = 0;
	bfr->size = 0;
	bfr->is_mapped = false;
	bfr->needs_dma_sync = false;
	bfr->private = NULL;
}

static bool apple_rtkit_buffer_fits(const struct apple_rtkit *rtk, u8 ep,
				    const struct apple_rtkit_shmem *bfr)
{
	u64 iova = bfr->iova;
	u64 mask;

	if (!bfr->size)
		return false;
	if ((!bfr->is_mapped || ep == APPLE_RTKIT_EP_OSLOG) && !IS_ALIGNED(iova, SZ_4K))
		return false;

	/* OSLog sends a page number and byte count, other endpoints the reverse. */
	if (ep == APPLE_RTKIT_EP_OSLOG) {
		if (bfr->size > FIELD_MAX(APPLE_RTKIT_OSLOG_SIZE))
			return false;
		mask = (APPLE_RTKIT_OSLOG_IOVA << 12) | (SZ_4K - 1);
	} else {
		if (!IS_ALIGNED(bfr->size, SZ_4K) ||
		    (bfr->size >> 12) > FIELD_MAX(APPLE_RTKIT_BUFFER_REQUEST_SIZE))
			return false;
		mask = APPLE_RTKIT_BUFFER_REQUEST_IOVA;
	}

	/* FIELD_PREP may discard only redundant sign bits of a host VA. */
	if (!bfr->is_mapped && (rtk->ops->flags & APPLE_RTKIT_SIGNED_IOVA)) {
		if (sign_extend64(iova, fls64(mask) - 1) != iova)
			return false;
		/* A signed range cannot cross into the other VA half. */
		mask >>= 1;
	} else if (iova > mask) {
		return false;
	}

	/* The last byte must fit too, even when the full VA ends at U64_MAX. */
	return bfr->size - 1 <= mask - (iova & mask);
}

/* An inherited or undiscovered endpoint has no startup handshake left to do. */
static bool apple_rtkit_crashlog_is_report(struct apple_rtkit *rtk)
{
	return rtk->crashlog_inherited ||
	       !test_bit(APPLE_RTKIT_EP_CRASHLOG, rtk->endpoints);
}

static int apple_rtkit_ack_placed_buffer(struct apple_rtkit *rtk, u8 ep, u64 msg)
{
	int err = apple_rtkit_send_message(rtk, ep, msg, NULL, false);

	/* A failed echo cannot invalidate a report the co-processor already wrote. */
	if (err && ep == APPLE_RTKIT_EP_CRASHLOG && apple_rtkit_crashlog_is_report(rtk) &&
	    (rtk->crashlog_buffer.buffer || rtk->crashlog_buffer.iomem)) {
		dev_err(rtk->dev, "RTKit: failed to acknowledge crash report (%d)\n", err);
		return 0;
	}
	return err;
}

static int apple_rtkit_common_rx_get_buffer(struct apple_rtkit *rtk,
					    struct apple_rtkit_shmem *buffer,
					    u8 ep, u64 msg)
{
	struct apple_rtkit_shmem request = {};
	bool live = buffer->size;
	u64 reply;
	int err;

	if (READ_ONCE(rtk->strict_retained_buffers) && !buffer->size && ep != APPLE_RTKIT_EP_CRASHLOG) {
		rtk->boot_result = -EPROTO;
		complete_all(&rtk->epmap_completion);
		complete_all(&rtk->iop_pwr_ack_completion);
		return -EPROTO;
	}

	/* The different size vs. IOVA shifts look odd but are indeed correct this way */
	if (ep == APPLE_RTKIT_EP_OSLOG) {
		request.size = FIELD_GET(APPLE_RTKIT_OSLOG_SIZE, msg);
		request.iova = FIELD_GET(APPLE_RTKIT_OSLOG_IOVA, msg) << 12;
	} else {
		request.size = FIELD_GET(APPLE_RTKIT_BUFFER_REQUEST_SIZE, msg) << 12;
		request.iova = FIELD_GET(APPLE_RTKIT_BUFFER_REQUEST_IOVA, msg);
	}
	if (!request.size) {
		err = -EINVAL;
		goto error;
	}

	/*
	 * A repeated request must not retire a buffer the firmware may still be
	 * using. Re-send the reply for an identical request and refuse a changed
	 * one; a different geometry needs a confirmed firmware restart (reinit)
	 * first.
	 */
	if (live) {
		if (request.size != buffer->size ||
		    (request.iova != buffer->iova &&
		     (request.iova || buffer->is_mapped))) {
			dev_err(rtk->dev,
				"RTKit: buffer request for 0x%zx bytes at %pad while 0x%zx bytes at %pad are live\n",
				request.size, &request.iova, buffer->size,
				&buffer->iova);
			if (READ_ONCE(rtk->ans_hold))
				return apple_rtkit_ans_fail(rtk, -EBUSY);
			return -EBUSY;
		}
		goto reply;
	}

	dev_dbg(rtk->dev, "RTKit: buffer request for 0x%zx bytes at %pad\n",
		request.size, &request.iova);

	if ((rtk->ops->flags & APPLE_RTKIT_FIRMWARE_OWNED_CRASHLOG) &&
	    ep == APPLE_RTKIT_EP_CRASHLOG && request.iova) {
		err = apple_rtkit_send_message(rtk, ep, msg, NULL, false);
		if (err)
			goto error;
		*buffer = request;
		buffer->is_mapped = true;
		return 0;
	}

	if (ep == APPLE_RTKIT_EP_CRASHLOG && request.iova &&
	    apple_rtkit_maps_placed_crashlog(rtk)) {
		err = apple_rtkit_crashlog_map(rtk, msg);
		if (err)
			goto error;
		return 0;
	}

	if ((rtk->ops->flags & APPLE_RTKIT_FIRMWARE_OWNED_LOGS) && request.iova &&
	    (ep == APPLE_RTKIT_EP_SYSLOG || ep == APPLE_RTKIT_EP_OSLOG)) {
		*buffer = request;
		buffer->is_mapped = true;
		dev_dbg(rtk->dev, "RTKit: the firmware's own buffer on ep %#x: 0x%zx bytes at %pad\n",
			ep, request.size, &request.iova);
		return 0;
	}

	if (request.iova && !rtk->ops->shmem_setup && !rtk->ops->shmem_setup_ep) {
		err = -EINVAL;
		goto error;
	}

	/* The endpoint has no buffer yet: a first one replaces nothing the ANS hold protects */
	err = apple_rtkit_alloc_first_shmem(rtk, ep, &request);
	if (err)
		goto error;
	*buffer = request;
	if (!buffer->is_mapped && !apple_rtkit_buffer_fits(rtk, ep, buffer)) {
		apple_rtkit_free_buffer(rtk, buffer);
		err = -ERANGE;
		goto error;
	}

reply:
	if (!buffer->is_mapped) {
		/* oslog uses different fields and needs a shifted IOVA instead of size */
		if (ep == APPLE_RTKIT_EP_OSLOG) {
			reply = FIELD_PREP(APPLE_RTKIT_OSLOG_TYPE,
					   APPLE_RTKIT_OSLOG_BUFFER_REQUEST);
			reply |= FIELD_PREP(APPLE_RTKIT_OSLOG_SIZE, buffer->size);
			reply |= FIELD_PREP(APPLE_RTKIT_OSLOG_IOVA,
					    buffer->iova >> 12);
		} else {
			reply = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE,
					   ep == APPLE_RTKIT_EP_PMP_AUX ?
						   5 :
						   APPLE_RTKIT_BUFFER_REQUEST);
			reply |= FIELD_PREP(APPLE_RTKIT_BUFFER_REQUEST_SIZE,
					    buffer->size >> 12);
			reply |= FIELD_PREP(APPLE_RTKIT_BUFFER_REQUEST_IOVA,
					    buffer->iova);
		}
		err = apple_rtkit_send_message(rtk, ep, reply, NULL, false);
	} else if (apple_rtkit_coproc_places_buffers(rtk) ||
		   (apple_rtkit_firmware_owns_crashlog(rtk) &&
		    ep == APPLE_RTKIT_EP_CRASHLOG)) {
		err = apple_rtkit_ack_placed_buffer(rtk, ep, msg);
	} else {
		return 0;
	}

	/* A failed mailbox send wrote neither word. Keep any previously advertised buffer. */
	if (!err)
		return 0;
	if (!live)
		apple_rtkit_free_buffer(rtk, buffer);

error:
	dev_err(rtk->dev,
		"RTKit: failed buffer request ep=%#x for 0x%zx bytes at %pad msg=%#llx (%d)\n",
		ep, request.size, &request.iova, msg, err);
	return err;
}

static int apple_rtkit_kdebug_alloc_buffer(struct apple_rtkit *rtk,
					   struct apple_rtkit_shmem *buffer,
					   size_t size)
{
	int err;

	/* Firmware may still be using buffers from an earlier request. */
	if (buffer->size)
		return buffer->size == size ? 0 : -EINVAL;

	buffer->size = size;
	buffer->iova = 0;
	buffer->buffer = NULL;
	buffer->iomem = NULL;
	buffer->is_mapped = false;

	err = apple_rtkit_alloc_shmem(rtk, APPLE_RTKIT_EP_DEBUG, buffer);
	if (err) {
		memset(buffer, 0, sizeof(*buffer));
		return err;
	}
	if (!FIELD_FIT(APPLE_RTKIT_KDEBUG_DATA, buffer->iova)) {
		apple_rtkit_free_buffer(rtk, buffer);
		return -ERANGE;
	}
	return 0;
}

/*
 * kdebug buffer requests (AsahiLinux/linux#607), apple,sync-syslog-ack only.
 * A failed request is logged and left unanswered, as in #607; the firmware
 * then runs without kdebug. Buffers allocated so far stay until reinit or
 * free, and a repeated request of the same size reuses them.
 */
static void apple_rtkit_kdebug_rx(struct apple_rtkit *rtk, u64 msg)
{
	u8 type = FIELD_GET(APPLE_RTKIT_KDEBUG_TYPE, msg);
	u64 count, reply;
	size_t size;
	int err;

	switch (type) {
	case APPLE_RTKIT_KDEBUG_GET_BUFFER:
		count = FIELD_GET(APPLE_RTKIT_KDEBUG_DATA, msg);
		if (!count ||
		    check_mul_overflow((size_t)count,
				       (size_t)APPLE_RTKIT_KDEBUG_ENTRY_SIZE,
				       &size) ||
		    size > SIZE_MAX - (APPLE_RTKIT_KDEBUG_BUF_ALIGN - 1)) {
			err = -EINVAL;
			goto error;
		}

		size = ALIGN(size, APPLE_RTKIT_KDEBUG_BUF_ALIGN);
		if (size > APPLE_RTKIT_KDEBUG_BUF0_MAX) {
			err = -E2BIG;
			goto error;
		}
		err = apple_rtkit_kdebug_alloc_buffer(rtk, &rtk->kdebug_buffer0,
						      size);
		if (err)
			goto error;

		err = apple_rtkit_kdebug_alloc_buffer(rtk, &rtk->kdebug_buffer1,
						      APPLE_RTKIT_KDEBUG_BUF1_SIZE);
		if (err)
			goto error;

		reply = FIELD_PREP(APPLE_RTKIT_KDEBUG_TYPE,
				   APPLE_RTKIT_KDEBUG_SET_BUFFER0) |
			FIELD_PREP(APPLE_RTKIT_KDEBUG_DATA,
				   rtk->kdebug_buffer0.iova);
		err = apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_DEBUG, reply,
					       NULL, false);
		if (err)
			goto error;

		reply = FIELD_PREP(APPLE_RTKIT_KDEBUG_TYPE,
				   APPLE_RTKIT_KDEBUG_SET_BUFFER1) |
			FIELD_PREP(APPLE_RTKIT_KDEBUG_DATA,
				   rtk->kdebug_buffer1.iova);
		err = apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_DEBUG, reply,
					       NULL, false);
		if (err)
			goto error;
		break;
	case APPLE_RTKIT_KDEBUG_PREALLOC_BUFFER0:
	case APPLE_RTKIT_KDEBUG_PREALLOC_BUFFER1:
		break;
	default:
		dev_warn_ratelimited(rtk->dev, "RTKit: Unknown kdebug message: %llx\n", msg);
	}
	return;

error:
	dev_err_ratelimited(rtk->dev, "RTKit: kdebug buffer request failed: %d\n", err);
}

static size_t apple_rtkit_coreanalytics_size(u64 msg)
{
	size_t count = FIELD_GET(APPLE_RTKIT_CA_COUNT, msg);

	if (msg & APPLE_RTKIT_CA_UNIT_4K)
		return count * 0x1000;
	if (msg & APPLE_RTKIT_CA_UNIT_1M)
		return count * 0x100000;
	return 0;
}

static int apple_rtkit_coreanalytics_reply(size_t size, dma_addr_t iova, u64 *reply)
{
	size_t unit = size < 0x100000 ? 0x1000 : 0x100000;
	size_t count;

	if (!size || !FIELD_FIT(APPLE_RTKIT_CA_IOVA, iova))
		return -EINVAL;
	count = (size - 1) / unit + 1;
	if (!FIELD_FIT(APPLE_RTKIT_CA_COUNT, count))
		return -EINVAL;

	*reply = FIELD_PREP(APPLE_RTKIT_CA_TYPE, APPLE_RTKIT_CA_BUFFER_REPLY) |
		 FIELD_PREP(APPLE_RTKIT_CA_COUNT, count) |
		 FIELD_PREP(APPLE_RTKIT_CA_IOVA, iova) |
		 (unit == 0x1000 ? APPLE_RTKIT_CA_UNIT_4K : APPLE_RTKIT_CA_UNIT_1M);
	return 0;
}

static int apple_rtkit_coreanalytics_get_buffer(struct apple_rtkit *rtk, u64 msg)
{
	struct apple_rtkit_shmem *buffer = &rtk->coreanalytics_buffer;
	size_t size = apple_rtkit_coreanalytics_size(msg);
	dma_addr_t iova = FIELD_GET(APPLE_RTKIT_CA_IOVA, msg);
	bool mapped = iova != 0;
	u64 reply;
	int ret;

	/* Never overwrite a live allocation on a duplicate request. */
	if (buffer->size)
		return -EBUSY;
	if (!size || (iova && !rtk->ops->shmem_setup && !rtk->ops->shmem_setup_ep))
		return -EINVAL;

	buffer->size = size;
	buffer->iova = iova;
	buffer->is_mapped = mapped;
	ret = apple_rtkit_alloc_shmem(rtk, APPLE_RTKIT_EP_COREANALYTICS, buffer);
	if (ret) {
		/* A failed setup must unwind its own partial allocation. */
		memset(buffer, 0, sizeof(*buffer));
		return ret;
	}

	if (buffer->size < size || buffer->is_mapped != mapped) {
		ret = -EINVAL;
		goto free_buffer;
	}
	if (buffer->iomem) {
		memset_io(buffer->iomem, 0, buffer->size);
	} else if (buffer->buffer) {
		memset(buffer->buffer, 0, buffer->size);
	} else {
		ret = -EINVAL;
		goto free_buffer;
	}

	if (!buffer->is_mapped) {
		ret = apple_rtkit_coreanalytics_reply(buffer->size, buffer->iova, &reply);
		if (ret)
			goto free_buffer;
		ret = apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_COREANALYTICS,
					       reply, NULL, false);
		/* A full FIFO timed out before the address was sent. */
		if (ret == -ETIMEDOUT)
			goto free_buffer;
		/* Retain memory until teardown if delivery status is uncertain. */
		if (ret)
			return ret;
	}

	dev_dbg(rtk->dev, "RTKit: CoreAnalytics buffer ready (%zu bytes)\n", buffer->size);
	complete_all(&rtk->coreanalytics_completion);
	return 0;

free_buffer:
	apple_rtkit_free_buffer(rtk, buffer);
	return ret;
}

static void apple_rtkit_coreanalytics_rx(struct apple_rtkit *rtk, u64 msg)
{
	u8 type = FIELD_GET(APPLE_RTKIT_CA_TYPE, msg);
	u64 reply;
	int ret;

	switch (type) {
	case APPLE_RTKIT_CA_BUFFER_REQUEST:
		ret = apple_rtkit_coreanalytics_get_buffer(rtk, msg);
		break;
	case APPLE_RTKIT_CA_EVENT:
		reply = FIELD_PREP(APPLE_RTKIT_CA_TYPE, APPLE_RTKIT_CA_EVENT_ACK) |
			(msg & APPLE_RTKIT_CA_EVENT_ID);
		ret = apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_COREANALYTICS,
					       reply, NULL, false);
		break;
	default:
		dev_warn_ratelimited(rtk->dev, "RTKit: Unknown CoreAnalytics message: %llx\n", msg);
		return;
	}
	if (ret)
		dev_err(rtk->dev, "RTKit: CoreAnalytics message %llx failed: %d\n", msg, ret);
}

static void apple_rtkit_memcpy(struct apple_rtkit *rtk, void *dst,
			       struct apple_rtkit_shmem *bfr, size_t offset,
			       size_t len)
{
	bool sync = bfr->needs_dma_sync && !WARN_ON_ONCE(bfr->iomem);

	if (sync)
		dma_sync_single_range_for_cpu(rtk->dev, bfr->iova, offset, len,
					      DMA_FROM_DEVICE);
	if (bfr->iomem)
		memcpy_fromio(dst, bfr->iomem + offset, len);
	else
		memcpy(dst, bfr->buffer + offset, len);
	if (sync)
		dma_sync_single_range_for_device(rtk->dev, bfr->iova, offset,
						 len, DMA_FROM_DEVICE);
}

/*
 * The buffer a crashing firmware placed at its own address, mapped if its IOMMU
 * translates every page of it, through Linux's mappings or those the firmware kept
 * from the boot loader (the T8140 AOP's own slot), to one contiguous range of DRAM
 * that nothing else claims (apple_dart_fw_range()), and acknowledged as a placed
 * buffer is. The firmware doesn't run again until a reboot.
 *
 * Write-combined, not cacheable: the co-processor isn't coherent with the CPU's
 * caches, and apple_rtkit_crashlog_late() polls the buffer for a log written after
 * the request, with no cache maintenance for a placed buffer, so a cacheable
 * mapping could keep returning the header it read first.
 */
static int apple_rtkit_crashlog_map(struct apple_rtkit *rtk, u64 msg)
{
	struct apple_rtkit_shmem *bfr = &rtk->crashlog_buffer;
	dma_addr_t iova = FIELD_GET(APPLE_RTKIT_BUFFER_REQUEST_IOVA, msg);
	size_t size = FIELD_GET(APPLE_RTKIT_BUFFER_REQUEST_SIZE, msg) << 12;
	phys_addr_t phys;
	void *va;
	int ret;

	ret = apple_dart_fw_range(rtk->dev, iova, size,
				  APPLE_DART_FW_LINUX | APPLE_DART_FW_RETAINED, &phys);
	if (ret)
		return ret;
	va = memremap(phys, size, MEMREMAP_WC);
	if (!va)
		return -ENOMEM;
	bfr->buffer = va;
	bfr->size = size;
	bfr->iova = iova;
	bfr->is_mapped = true;
	rtk->crashlog_placed = true;

	ret = apple_rtkit_ack_placed_buffer(rtk, APPLE_RTKIT_EP_CRASHLOG, msg);
	if (ret)
		apple_rtkit_free_buffer(rtk, bfr);
	return ret;
}

#define APPLE_RTKIT_CRASHLOG_LATE_POLL_MS 250
#define APPLE_RTKIT_CRASHLOG_LATE_POLLS 20

/*
 * Whether the crashlog buffer holds a log: an ordinary 'CLHE' log at its
 * start, or a 'CLGH' container whose current record leads to a complete one.
 */
static bool apple_rtkit_crashlog_header_valid(struct apple_rtkit *rtk)
{
	struct apple_rtkit_crashlog_header header;
	size_t size = rtk->crashlog_buffer.size, offset;
	unsigned int depth;
	u32 id;

	if (size < sizeof(header))
		return false;
	apple_rtkit_memcpy(rtk, &header, &rtk->crashlog_buffer, 0,
			   sizeof(header));
	if (header.fourcc == APPLE_RTKIT_CRASHLOG_CONTAINER_FOURCC) {
		u8 *bfr __free(kfree) = kmalloc(size, GFP_KERNEL);

		if (!bfr)
			return false;
		apple_rtkit_memcpy(rtk, bfr, &rtk->crashlog_buffer, 0, size);
		return !apple_rtkit_crashlog_locate(bfr, size, &offset, &id,
						    &depth);
	}
	return header.fourcc == APPLE_RTKIT_CRASHLOG_HEADER_FOURCC &&
	       header.size >= sizeof(header) &&
	       header.size <= size;
}

static void apple_rtkit_crashlog_late(struct work_struct *work)
{
	struct apple_rtkit *rtk = container_of(to_delayed_work(work),
					       struct apple_rtkit,
					       crashlog_late_work);
	u8 *bfr __free(kfree) = NULL;

	if (!apple_rtkit_crashlog_header_valid(rtk)) {
		if (++rtk->crashlog_late_polls < APPLE_RTKIT_CRASHLOG_LATE_POLLS)
			queue_delayed_work(rtk->wq, &rtk->crashlog_late_work,
				msecs_to_jiffies(APPLE_RTKIT_CRASHLOG_LATE_POLL_MS));
		else
			dev_err(rtk->dev,
				"RTKit: crash reported, but no crashlog was written in %u ms\n",
				APPLE_RTKIT_CRASHLOG_LATE_POLLS *
					APPLE_RTKIT_CRASHLOG_LATE_POLL_MS);
		return;
	}

	/* The crash was reported and the client told; only dump the log. */
	dev_err(rtk->dev, "RTKit: co-processor crashed; crashlog written after %u ms\n",
		(rtk->crashlog_late_polls + 1) * APPLE_RTKIT_CRASHLOG_LATE_POLL_MS);
	bfr = kzalloc(rtk->crashlog_buffer.size, GFP_KERNEL);
	if (!bfr)
		return;
	apple_rtkit_memcpy(rtk, bfr, &rtk->crashlog_buffer, 0,
			   rtk->crashlog_buffer.size);
	apple_rtkit_crashlog_dump(rtk, bfr, rtk->crashlog_buffer.size);
}

static void apple_rtkit_crashlog_rx(struct apple_rtkit *rtk, u64 msg)
{
	u8 type = FIELD_GET(APPLE_RTKIT_SYSLOG_TYPE, msg);
	u8 *bfr __free(kfree) = NULL;
	bool reports_crash = apple_rtkit_crashlog_is_report(rtk);
	bool new_buffer = !rtk->crashlog_buffer.size;
	bool await_log = false;

	if (type != APPLE_RTKIT_CRASHLOG_CRASH) {
		dev_warn_ratelimited(rtk->dev, "RTKit: Unknown crashlog message: %llx\n",
				     msg);
		return;
	}

	/*
	 * A firmware that never announced this endpoint asks for its buffer only when
	 * it crashes, so there's no handshake to take the request for. Report the
	 * crash now, as the log may never come. A client that sets such a buffer up
	 * itself, or whose firmware owns it, takes the path below, which also reads a
	 * log written later (apple_rtkit_maps_placed_crashlog()).
	 */
	if (new_buffer && !test_bit(APPLE_RTKIT_EP_CRASHLOG, rtk->endpoints) &&
	    apple_rtkit_maps_placed_crashlog(rtk)) {
		int ret = apple_rtkit_crashlog_map(rtk, msg);

		dev_err(rtk->dev, "RTKit: co-processor has crashed: crash log buffer at %#llx %s (%d)\n",
			FIELD_GET(APPLE_RTKIT_BUFFER_REQUEST_IOVA, msg),
			ret ? "not mapped" : "mapped, waiting for its log", ret);
		/* The log may follow the acknowledgment without another message. */
		await_log = !ret;
		goto crashed;
	}

	if (new_buffer) {
		if (apple_rtkit_common_rx_get_buffer(rtk, &rtk->crashlog_buffer,
						     APPLE_RTKIT_EP_CRASHLOG, msg))
			goto no_buffer;
		/*
		 * In a session that went through the handshake, the first
		 * message on a started crashlog endpoint is the buffer request.
		 * Firmware may place that buffer in memory which still holds
		 * the log of an earlier crash, so only look for one when the
		 * message can only be a crash report.
		 */
		if (!reports_crash)
			return;
	} else if (rtk->crashlog_retained && !reports_crash &&
		   (rtk->crashlog_buffer.buffer || rtk->crashlog_buffer.iomem) &&
		   !apple_rtkit_crashlog_header_valid(rtk)) {
		/*
		 * After apple_rtkit_reinit_cold_retaining_buffers(), a freshly
		 * booted firmware re-requests its host-allocated crashlog
		 * buffer on the started endpoint. Hand back the retained
		 * mapping once, as the other system endpoints do via
		 * apple_rtkit_common_rx_get_buffer().
		 */
		rtk->crashlog_retained = false;
		if (apple_rtkit_common_rx_get_buffer(rtk, &rtk->crashlog_buffer,
						     APPLE_RTKIT_EP_CRASHLOG, msg))
			goto no_buffer;
		return;
	}
	if (reports_crash) {
		if (rtk->crashlog_buffer.size <
		    sizeof(struct apple_rtkit_crashlog_header))
			goto no_buffer;
		/* A firmware-owned buffer has no CPU mapping to read a header from. */
		if ((rtk->crashlog_buffer.buffer || rtk->crashlog_buffer.iomem) &&
		    !apple_rtkit_crashlog_header_valid(rtk))
			goto no_log;
	}

	dev_err(rtk->dev, "RTKit: co-processor has crashed\n");
	/* The log is read here, not by the poll a placed buffer started. */
	cancel_delayed_work(&rtk->crashlog_late_work);

	/* A firmware-owned crash buffer has no CPU mapping to read the log from. */
	if (!rtk->crashlog_buffer.buffer && !rtk->crashlog_buffer.iomem) {
		if (apple_rtkit_firmware_owns_crashlog(rtk))
			dev_err(rtk->dev,
				"RTKit: firmware-owned crash log at DVA %pad (0x%zx bytes)\n",
				&rtk->crashlog_buffer.iova, rtk->crashlog_buffer.size);
		goto crashed;
	}

	/*
	 * create a shadow copy here to make sure the co-processor isn't able
	 * to change the log while we're dumping it. this also ensures
	 * the buffer is in normal memory and not iomem for e.g. the SMC
	 */
	bfr = kzalloc(rtk->crashlog_buffer.size, GFP_KERNEL);
	if (bfr) {
		apple_rtkit_memcpy(rtk, bfr, &rtk->crashlog_buffer, 0,
				   rtk->crashlog_buffer.size);
		apple_rtkit_crashlog_dump(rtk, bfr, rtk->crashlog_buffer.size);
	} else {
		dev_err(rtk->dev,
			"RTKit: Couldn't allocate crashlog shadow buffer\n");
	}

	goto crashed;

no_buffer:
	/* Otherwise this was a buffer request that could not be served. */
	if (!reports_crash)
		return;
	dev_err(rtk->dev, "RTKit: co-processor crashed without a usable crashlog buffer\n");
	goto crashed;

no_log:
	/* The buffer is mapped, but holds no valid log (yet). */
	dev_err(rtk->dev, "RTKit: co-processor crashed without a readable log\n");
	/*
	 * A co-processor whose crashlog endpoint was never discovered or
	 * started (the external DCP on T6050) requests the buffer only when
	 * it crashes, and writes the log after receiving it. Read the log once
	 * it is there. A retry may supply the first mapping, but another
	 * notice for the same buffer must not restart the poll budget.
	 */
	await_log = !test_bit(APPLE_RTKIT_EP_CRASHLOG, rtk->endpoints) &&
		    (!rtk->crashed || new_buffer);

crashed:
	if (!rtk->crashed) {
		if (READ_ONCE(rtk->ans_hold))
			apple_rtkit_ans_fail(rtk, -EIO);
		rtk->crashed = true;
		apple_sleep_coproc_crashed(rtk->dev);
		if (rtk->ops->crashed)
			rtk->ops->crashed(rtk->cookie, bfr, bfr ? rtk->crashlog_buffer.size : 0);
	}

	if (await_log) {
		rtk->crashlog_late_polls = 0;
		queue_delayed_work(rtk->wq, &rtk->crashlog_late_work,
			msecs_to_jiffies(APPLE_RTKIT_CRASHLOG_LATE_POLL_MS));
	}
}

static void apple_rtkit_ioreport_sample_rx(struct apple_rtkit *rtk)
{
	unsigned long flags;

	spin_lock_irqsave(&rtk->ioreport_state_lock, flags);
	switch (rtk->ioreport_state) {
	case APPLE_RTKIT_IOREPORT_WAITING:
		rtk->ioreport_state = APPLE_RTKIT_IOREPORT_IDLE;
		complete(&rtk->ioreport_completion);
		break;
	case APPLE_RTKIT_IOREPORT_TIMED_OUT:
		/* Drain the late reply to an earlier timed-out request. */
		rtk->ioreport_state = APPLE_RTKIT_IOREPORT_IDLE;
		break;
	case APPLE_RTKIT_IOREPORT_IDLE:
		break;
	}
	spin_unlock_irqrestore(&rtk->ioreport_state_lock, flags);
}

static void apple_rtkit_ioreport_rx(struct apple_rtkit *rtk, u64 msg)
{
	u8 type = FIELD_GET(APPLE_RTKIT_SYSLOG_TYPE, msg);

	switch (type) {
	case APPLE_RTKIT_BUFFER_REQUEST:
		apple_rtkit_common_rx_get_buffer(rtk, &rtk->ioreport_buffer,
						 APPLE_RTKIT_EP_IOREPORT, msg);
		break;
	case APPLE_RTKIT_IOREPORT_SAMPLE:
		apple_rtkit_ioreport_sample_rx(rtk);
		break;
	case APPLE_RTKIT_IOREPORT_UNKNOWN1:
	case APPLE_RTKIT_IOREPORT_UNKNOWN2:
		apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_IOREPORT, msg,
					 NULL, false);
		break;
	default:
		dev_warn_ratelimited(rtk->dev, "RTKit: Unknown ioreport message: %llx\n",
				     msg);
	}
}

static void apple_rtkit_syslog_rx_init(struct apple_rtkit *rtk, u64 msg)
{
	size_t entries = FIELD_GET(APPLE_RTKIT_SYSLOG_N_ENTRIES, msg);
	size_t size = FIELD_GET(APPLE_RTKIT_SYSLOG_MSG_SIZE, msg);
	char *buffer = NULL;

	rtk->syslog_inherited = false;

	/*
	 * Firmware may send SYSLOG_INIT again after it restarts. The ordered RX
	 * worker is the only user of the message buffer, so it can simply be
	 * replaced here. A zero-sized geometry must not allocate: kzalloc(0)
	 * returns ZERO_SIZE_PTR, which the log path would then index.
	 */
	if (entries && size)
		buffer = kzalloc(size, GFP_KERNEL);
	kfree(rtk->syslog_msg_buffer);
	rtk->syslog_msg_buffer = buffer;
	rtk->syslog_n_entries = entries;
	rtk->syslog_msg_size = size;

	dev_dbg(rtk->dev,
		"RTKit: syslog initialized: entries: %zd, msg_size: %zd\n",
		entries, size);
}

static bool should_crop_syslog_char(char c)
{
	return c == '\n' || c == '\r' || c == ' ' || c == '\0';
}

static void apple_rtkit_syslog_rx_log(struct apple_rtkit *rtk, u64 msg)
{
	u8 idx = msg & 0xff;
	char log_context[24];
	size_t entry_size = 0x20 + rtk->syslog_msg_size;
	int msglen;

	/*
	 * A session inherited from the bootloader never saw SYSLOG_INIT, so the
	 * ring cannot be interpreted; the records still have to be acknowledged
	 * for the co-processor to make progress. A later INIT restores parsing.
	 */
	if (rtk->syslog_inherited)
		goto done;
	/* The firmware's own buffer, not mapped here (APPLE_RTKIT_FIRMWARE_OWNED_LOGS). */
	if (rtk->syslog_buffer.is_mapped && !rtk->syslog_buffer.buffer &&
	    !rtk->syslog_buffer.iomem)
		goto done;

	if (!rtk->syslog_msg_buffer) {
		dev_warn_ratelimited(
			rtk->dev,
			"RTKit: received syslog message but no syslog_msg_buffer\n");
		goto done;
	}
	if (!rtk->syslog_buffer.size) {
		dev_warn_ratelimited(
			rtk->dev,
			"RTKit: received syslog message but syslog_buffer.size is zero\n");
		goto done;
	}
	if (!rtk->syslog_buffer.buffer && !rtk->syslog_buffer.iomem) {
		dev_warn_ratelimited(
			rtk->dev,
			"RTKit: received syslog message but no syslog_buffer.buffer or syslog_buffer.iomem\n");
		goto done;
	}
	if (idx >= rtk->syslog_n_entries ||
	    idx >= rtk->syslog_buffer.size / entry_size) {
		dev_warn_ratelimited(rtk->dev,
				     "RTKit: syslog index %d out of range\n", idx);
		goto done;
	}

	apple_rtkit_memcpy(rtk, log_context, &rtk->syslog_buffer,
			   idx * entry_size + 8, sizeof(log_context));
	apple_rtkit_memcpy(rtk, rtk->syslog_msg_buffer, &rtk->syslog_buffer,
			   idx * entry_size + 8 + sizeof(log_context),
			   rtk->syslog_msg_size);

	log_context[sizeof(log_context) - 1] = 0;

	msglen = strnlen(rtk->syslog_msg_buffer, rtk->syslog_msg_size - 1);
	while (msglen > 0 &&
		   should_crop_syslog_char(rtk->syslog_msg_buffer[msglen - 1]))
		msglen--;

	rtk->syslog_msg_buffer[msglen] = 0;
	if (rtk->ops->syslog_is_debug &&
	    rtk->ops->syslog_is_debug(rtk->cookie, log_context, rtk->syslog_msg_buffer))
		dev_dbg(rtk->dev, "RTKit: syslog message: %s: %s\n", log_context,
			rtk->syslog_msg_buffer);
	else
		dev_info(rtk->dev, "RTKit: syslog message: %s: %s\n", log_context,
			 rtk->syslog_msg_buffer);

done:
	apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_SYSLOG, msg, NULL, false);
}

static void apple_rtkit_syslog_rx(struct apple_rtkit *rtk, u64 msg)
{
	u8 type = FIELD_GET(APPLE_RTKIT_SYSLOG_TYPE, msg);

	switch (type) {
	case APPLE_RTKIT_BUFFER_REQUEST:
		apple_rtkit_common_rx_get_buffer(rtk, &rtk->syslog_buffer,
						 APPLE_RTKIT_EP_SYSLOG, msg);
		break;
	case APPLE_RTKIT_SYSLOG_INIT:
		apple_rtkit_syslog_rx_init(rtk, msg);
		break;
	case APPLE_RTKIT_SYSLOG_LOG:
		apple_rtkit_syslog_rx_log(rtk, msg);
		break;
	default:
		dev_warn_ratelimited(rtk->dev, "RTKit: Unknown syslog message: %llx\n",
				     msg);
	}
}

static void apple_rtkit_oslog_rx(struct apple_rtkit *rtk, u64 msg)
{
	u8 type = FIELD_GET(APPLE_RTKIT_OSLOG_TYPE, msg);
	int err;

	/*
	 * A firmware counts its log writes and holds the next counter until the last is
	 * echoed, and with one outstanding takes no AP power notice: a DCP after a warm
	 * restart, the MTP and the SMC after about eight sleeps. macOS echoes every one.
	 * The counter is cumulative, so echoing the newest one acknowledges every write
	 * before it.
	 */
	if (type == APPLE_RTKIT_OSLOG_LOG && rtk->oslog_echo) {
		/* A polled idle that came first echoed it already. */
		if (cmpxchg(&rtk->oslog_owed, msg, 0) != msg)
			return;
		dev_dbg(rtk->dev, "RTKit: oslog counter %016llx, echoed\n", msg);
		err = apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_OSLOG, msg, NULL, false);
		if (err && IS_ENABLED(CONFIG_APPLE_SOC_SLEEP))
			WRITE_ONCE(rtk->v27_rx_failed, true);
		if (err)
			dev_err(rtk->dev, "RTKit: oslog echo failed: %d\n", err);
		return;
	}

	/* Where the echo is off (apple_rtkit_set_oslog_echo()), the counter is dropped. */
	if (type == APPLE_RTKIT_OSLOG_LOG) {
		dev_dbg(rtk->dev, "RTKit: oslog notification: %016llx\n", msg);
		return;
	}

	switch (type) {
	case APPLE_RTKIT_OSLOG_BUFFER_REQUEST:
		apple_rtkit_common_rx_get_buffer(rtk, &rtk->oslog_buffer,
						 APPLE_RTKIT_EP_OSLOG, msg);
		break;
	case 3 ... 5:
		/*
		 * Undocumented notifications sent during normal operation. They
		 * expect no reply, and the co-processor keeps running without
		 * one.
		 */
		dev_dbg(rtk->dev, "RTKit: oslog notification: %016llx\n", msg);
		break;
	default:
		dev_warn_ratelimited(rtk->dev, "RTKit: Unknown oslog message: %llx\n",
				     msg);
	}
}

/* Registry-v2 firmware requests one 8 KiB auxiliary buffer at endpoint 7.
 * Identical requests reuse the session buffer; changed geometry is refused.
 * On the J714s the same endpoint also carries a CoreAnalytics event with every
 * field zero, some minutes after the PMP has started; it is acknowledged with
 * an event acknowledgement whose fields are zero too, as the CoreAnalytics
 * endpoint of other coprocessors acknowledges an event
 * (apple_rtkit_coreanalytics_rx()). Any other message is refused as before.
 */
static void apple_rtkit_pmp_aux_rx(struct apple_rtkit *rtk, u64 msg)
{
	if (rtk->pmp_ca_event_ack &&
	    msg == FIELD_PREP(APPLE_RTKIT_CA_TYPE, APPLE_RTKIT_CA_EVENT)) {
		int ret = apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_PMP_AUX,
						   FIELD_PREP(APPLE_RTKIT_CA_TYPE,
							      APPLE_RTKIT_CA_EVENT_ACK),
						   NULL, false);

		if (ret)
			dev_err(rtk->dev, "RTKit: CoreAnalytics event on endpoint 7 not acknowledged: %d\n",
				ret);
		else
			dev_dbg(rtk->dev, "RTKit: CoreAnalytics event on endpoint 7 acknowledged\n");
		return;
	}
	if (!rtk->pmp_registry_v2 ||
	    msg != (FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE,
			       APPLE_RTKIT_BUFFER_REQUEST) |
		    FIELD_PREP(APPLE_RTKIT_BUFFER_REQUEST_SIZE, 2))) {
		dev_err_ratelimited(rtk->dev, "RTKit: refused auxiliary buffer request %016llx\n",
				    msg);
		return;
	}
	apple_rtkit_common_rx_get_buffer(rtk, &rtk->pmp_aux_buffer,
					 APPLE_RTKIT_EP_PMP_AUX, msg);
}

/*
 * A message to an endpoint this client doesn't serve. How often one arrives is
 * up to the firmware, which may send its events periodically, so the warning
 * is rate-limited, as every warning the receive path prints for a firmware
 * message is.
 */
static void apple_rtkit_unserved_ep_msg(struct apple_rtkit *rtk, u8 ep, u64 msg)
{
	dev_warn_ratelimited(rtk->dev,
			     "RTKit: message to unknown endpoint %02x: %llx\n",
			     ep, msg);
}

static void apple_rtkit_rx_dispatch(struct apple_rtkit *rtk, u8 ep, u64 msg,
				    bool retained, u64 received_ns)
{
	if (READ_ONCE(rtk->shutting_down)) {
		if (retained) {
			rtk->m5_saved.error = -ESHUTDOWN;
			dev_err(rtk->dev, "message retained at teardown: ep=%u msg=%#llx\n",
				ep, msg);
		}
		return;
	}

	switch (ep) {
	case APPLE_RTKIT_EP_MGMT:
		apple_rtkit_management_rx(rtk, msg);
		break;
	case APPLE_RTKIT_EP_CRASHLOG:
		apple_rtkit_crashlog_rx(rtk, msg);
		break;
	case APPLE_RTKIT_EP_SYSLOG:
		apple_rtkit_syslog_rx(rtk, msg);
		break;
	case APPLE_RTKIT_EP_IOREPORT:
		apple_rtkit_ioreport_rx(rtk, msg);
		break;
	case APPLE_RTKIT_EP_DEBUG:
		if (rtk->sync_syslog_ack)
			apple_rtkit_kdebug_rx(rtk, msg);
		else
			apple_rtkit_unserved_ep_msg(rtk, ep, msg);
		break;
	case APPLE_RTKIT_EP_COREANALYTICS:
		if (!apple_rtkit_ep7_served(rtk))
			apple_rtkit_unserved_ep_msg(rtk, ep, msg);
		else if (rtk->pmp_registry_v2)
			apple_rtkit_pmp_aux_rx(rtk, msg);
		else
			apple_rtkit_coreanalytics_rx(rtk, msg);
		break;
	case APPLE_RTKIT_EP_OSLOG:
		apple_rtkit_oslog_rx(rtk, msg);
		break;
	case APPLE_RTKIT_APP_ENDPOINT_START ... 0xff:
		/* Buffered sleep packets have no original receive timestamp. */
		if (received_ns && rtk->ops->recv_message_timed)
			rtk->ops->recv_message_timed(rtk->cookie, ep, msg, received_ns);
		else if (rtk->ops->recv_message)
			rtk->ops->recv_message(rtk->cookie, ep, msg);
		else if (rtk->ops->recv_message_timed)
			rtk->ops->recv_message_timed(rtk->cookie, ep, msg, 0);
		else
			dev_warn_ratelimited(
				rtk->dev,
				"Received unexpected message to EP%02d: %llx\n",
				ep, msg);
		break;
	default:
		apple_rtkit_unserved_ep_msg(rtk, ep, msg);
	}
}

/* Saved-lane tracking is immutable and selected by the SMC's sleep constructor.
 * This one admission/completion path also balances the optional GPU diagnostic counter.
 * Reserve before publication; acquire-zero after RX synchronization means every
 * accepted callback has returned, including shutdown-capable notifications.
 */
static void apple_rtkit_saved_queue(struct apple_rtkit *rtk,
				   struct workqueue_struct *wq, struct work_struct *work)
{
	if (rtk->m5_saved.tracked)
		atomic_inc(&rtk->m5_saved.jobs);
	if (IS_ENABLED(CONFIG_APPLE_SOC_SLEEP))
		atomic_inc(&rtk->v27_jobs);
	if (!queue_work(wq, work)) {
		if (rtk->m5_saved.tracked)
			atomic_dec_return_release(&rtk->m5_saved.jobs);
		if (IS_ENABLED(CONFIG_APPLE_SOC_SLEEP))
			atomic_dec_return_release(&rtk->v27_jobs);
	}
}

static void apple_rtkit_saved_job_done(struct apple_rtkit *rtk)
{
	if (rtk->m5_saved.tracked)
		atomic_dec_return_release(&rtk->m5_saved.jobs);
	if (IS_ENABLED(CONFIG_APPLE_SOC_SLEEP))
		atomic_dec_return_release(&rtk->v27_jobs);
}

static void apple_rtkit_rx_work(struct work_struct *work)
{
	struct apple_rtkit_rx_work *w = container_of(work, struct apple_rtkit_rx_work, work);

	apple_rtkit_rx_dispatch(w->rtk, w->ep, w->msg, false, w->received_ns);
	apple_rtkit_saved_job_done(w->rtk);
	kfree(w);
}

static void apple_rtkit_m5_saved_work(struct work_struct *work)
{
	struct apple_rtkit *rtk = container_of(work, struct apple_rtkit, m5_saved.work);
	struct apple_mbox_msg msg;

	while (kfifo_get(&rtk->m5_saved.deferred, &msg))
		apple_rtkit_rx_dispatch(rtk, msg.msg1, msg.msg0, true, 0);
	apple_rtkit_saved_job_done(rtk);
}

/* ACKs have no transaction token: never overlap requests or reuse a timed-out
 * request's completion. Only its exact target resolves pending ownership.
 */
static bool apple_rtkit_m5_saved_ap_ack(struct apple_rtkit *rtk,
				       struct apple_mbox_msg msg)
{
	unsigned int state = FIELD_GET(APPLE_RTKIT_MGMT_PWR_STATE, msg.msg0);

	if (msg.msg1 != APPLE_RTKIT_EP_MGMT ||
	    FIELD_GET(APPLE_RTKIT_MGMT_TYPE, msg.msg0) !=
		APPLE_RTKIT_MGMT_SET_AP_PWR_STATE_ACK)
		return false;
	if (!rtk->m5_saved.ap_pending || state != rtk->m5_saved.ap_target) {
		rtk->m5_saved.error = -EPROTO;
		return false;
	}
	rtk->ap_power_state = state;
	smp_store_release(&rtk->m5_saved.ap_pending, false);
	return true;
}

/* An OSLOG counter this firmware waits to see echoed. */
static bool apple_rtkit_oslog_owed_msg(struct apple_rtkit *rtk, u8 ep, u64 msg)
{
	return ep == APPLE_RTKIT_EP_OSLOG &&
	       FIELD_GET(APPLE_RTKIT_OSLOG_TYPE, msg) == APPLE_RTKIT_OSLOG_LOG && rtk->oslog_echo;
}

static bool apple_rtkit_notification_msg(u8 ep, u64 msg)
{
	u8 type = FIELD_GET(APPLE_RTKIT_SYSLOG_TYPE, msg);

	if (ep == APPLE_RTKIT_EP_SYSLOG)
		return type == APPLE_RTKIT_SYSLOG_LOG;
	if (ep == APPLE_RTKIT_EP_IOREPORT)
		return type == APPLE_RTKIT_IOREPORT_UNKNOWN1 ||
		       type == APPLE_RTKIT_IOREPORT_UNKNOWN2;
	return false;
}

static bool apple_rtkit_sync_ack_msg(struct apple_rtkit *rtk, u8 ep, u64 msg)
{
	return rtk->sync_syslog_ack && apple_rtkit_notification_msg(ep, msg);
}

static void apple_rtkit_sync_ack_work(struct work_struct *work)
{
	struct apple_rtkit *rtk =
		container_of(work, struct apple_rtkit, sync_ack_work);
	struct apple_mbox_msg msg;
	int ret;

	while (!READ_ONCE(rtk->shutting_down) &&
	       kfifo_get(&rtk->sync_ack_fifo, &msg)) {
		ret = apple_rtkit_send_message(rtk, msg.msg1, msg.msg0, NULL,
					       false);
		if (ret && IS_ENABLED(CONFIG_APPLE_SOC_SLEEP))
			WRITE_ONCE(rtk->v27_rx_failed, true);
		if (ret)
			dev_err_ratelimited(rtk->dev,
					    "RTKit: failed to acknowledge %llx on endpoint 0x%02x: %d\n",
					    msg.msg0, msg.msg1, ret);
	}
	apple_rtkit_saved_job_done(rtk);
}

static bool apple_rtkit_rx_fast(struct apple_mbox *mbox,
				struct apple_mbox_msg msg, void *cookie)
{
	struct apple_rtkit *rtk = cookie;
	u8 ep = msg.msg1;

	if (READ_ONCE(rtk->shutting_down))
		return true;
	if (smp_load_acquire(&rtk->m5_saved.ap_pending))
		return false;
	dma_rmb();
	if (ep >= APPLE_RTKIT_APP_ENDPOINT_START &&
	    test_bit(ep, rtk->endpoints) &&
	    rtk->ops->recv_message_early)
		return rtk->ops->recv_message_early(rtk->cookie, ep, msg.msg0);
	return false;
}

static void apple_rtkit_rx(struct apple_mbox *mbox, struct apple_mbox_msg msg,
			   void *cookie);

static void apple_rtkit_set_rx_locked(struct apple_rtkit *rtk,
				      void (*rx)(struct apple_mbox *,
						 struct apple_mbox_msg, void *))
{
	struct apple_mbox *mbox = rtk->mbox;
	bool allow_fast = rx == apple_rtkit_rx &&
			  (rtk->ops->flags & APPLE_RTKIT_RECV_EARLY_RAW) &&
			  rtk->ops->recv_message_early;
	unsigned long hw_flags;

	raw_spin_lock_irqsave(&mbox->rx_hw_lock, hw_flags);
	mbox->rx = rx;
	mbox->rx_fast = allow_fast ? apple_rtkit_rx_fast : NULL;
	if (!rx) {
		mbox->rx_deferred_valid = false;
		mbox->rx_flooded = false;
	}
	raw_spin_unlock_irqrestore(&mbox->rx_hw_lock, hw_flags);
}

static void apple_rtkit_rx(struct apple_mbox *mbox, struct apple_mbox_msg msg,
			   void *cookie)
{
	struct apple_rtkit *rtk = cookie;
	struct apple_rtkit_rx_work *work;
	u8 ep = msg.msg1;
	u64 received_ns = ktime_get_ns();

	if (READ_ONCE(rtk->shutting_down))
		return;

	/*
	 * The message was read from a MMIO FIFO and we have to make
	 * sure all reads from buffers sent with that message happen
	 * afterwards.
	 */
	dma_rmb();

	/* A late AP ACK belongs to the timed-out request, not to any
	 * generic completion. Mismatches retain pending and take normal dispatch
	 * for evidence, with a permanent lane error latched.
	 */
	if (smp_load_acquire(&rtk->m5_saved.ap_pending) &&
	    apple_rtkit_m5_saved_ap_ack(rtk, msg))
		return;

	/*
	 * AsahiLinux/linux#607: this firmware wants its syslog and ioreport
	 * notifications acknowledged right away, not behind other receive
	 * work on the ordered queue, which may be waiting on the firmware.
	 * The ack work sends them from process context, so it may overtake
	 * messages that arrived earlier; nothing else depends on these acks.
	 * The syslog records themselves are not printed, as in #607: the
	 * syslog message buffer belongs to the ordered receive work. Should
	 * the ring be full, the message takes the ordinary path, which
	 * acknowledges it as well.
	 */
	if (apple_rtkit_sync_ack_msg(rtk, ep, msg.msg0)) {
		if (kfifo_put(&rtk->sync_ack_fifo, msg)) {
			apple_rtkit_saved_queue(rtk, system_highpri_wq, &rtk->sync_ack_work);
			return;
		}
		dev_warn_ratelimited(rtk->dev,
				     "RTKit: acknowledgment ring full, deferring %llx\n",
				     msg.msg0);
	}

	/*
	 * Firmware that leaves the crashlog endpoint out of its map (the AOP)
	 * still reports a crash there, and apple_rtkit_crashlog_rx() says so.
	 * Warning about it here too reads as if the AP sent the message.
	 */
	if (!test_bit(ep, rtk->endpoints) && ep != APPLE_RTKIT_EP_CRASHLOG)
		dev_warn_ratelimited(rtk->dev,
				     "RTKit: Message from undiscovered endpoint 0x%02x\n",
				     ep);

	if (ep >= APPLE_RTKIT_APP_ENDPOINT_START &&
	    rtk->ops->recv_message_early &&
	    rtk->ops->recv_message_early(rtk->cookie, ep, msg.msg0))
		return;

	work = kzalloc_obj(*work, GFP_ATOMIC);
	if (!work) {
		if (IS_ENABLED(CONFIG_APPLE_SOC_SLEEP))
			WRITE_ONCE(rtk->v27_rx_failed, true);
		return;
	}

	if (apple_rtkit_oslog_owed_msg(rtk, ep, msg.msg0))
		WRITE_ONCE(rtk->oslog_owed, msg.msg0);
	work->rtk = rtk;
	work->ep = ep;
	work->msg = msg.msg0;
	work->received_ns = received_ns;
	INIT_WORK(&work->work, apple_rtkit_rx_work);
	apple_rtkit_saved_queue(rtk, rtk->wq, &work->work);
}

int apple_rtkit_send_message(struct apple_rtkit *rtk, u8 ep, u64 message,
			     struct completion *completion, bool atomic)
{
	struct apple_mbox_msg msg = {
		.msg0 = message,
		.msg1 = ep,
	};

	if (rtk->crashed) {
		dev_warn(rtk->dev,
			 "RTKit: Device is crashed, cannot send message\n");
		return -EINVAL;
	}

	if (ep >= APPLE_RTKIT_APP_ENDPOINT_START &&
	    !apple_rtkit_is_running(rtk)) {
		dev_warn(rtk->dev,
			 "RTKit: Endpoint 0x%02x is not running, cannot send message\n", ep);
		return -EINVAL;
	}

	/*
	 * The message will be sent with a MMIO write. We need the barrier
	 * here to ensure any previous writes to buffers are visible to the
	 * device before that MMIO write happens.
	 */
	dma_wmb();

#if IS_ENABLED(CONFIG_APPLE_RTKIT_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(apple_rtkit_send_message, rtk, ep, message,
				   completion, atomic);
#endif
	return apple_mbox_send(rtk->mbox, msg, atomic);
}
EXPORT_SYMBOL_GPL(apple_rtkit_send_message);

int apple_rtkit_poll(struct apple_rtkit *rtk)
{
	return apple_mbox_poll(rtk->mbox);
}
EXPORT_SYMBOL_GPL(apple_rtkit_poll);

#define APPLE_RTKIT_M5_STEP_US	10
#define APPLE_RTKIT_M5_LOOPS	50000 /* 500 ms plus bounded FIFO accesses */

int apple_rtkit_m5_saved_begin(struct apple_rtkit *rtk, u8 endpoint,
				u64 (*stamp)(void))
{
	if (rtk->m5_saved.active || !stamp || endpoint < APPLE_RTKIT_APP_ENDPOINT_START)
		return -EBUSY;
	if (!rtk->m5_saved.tracked)
		return -EOPNOTSUPP;
	/* No workqueue flush under the consumer device lock. A queued power-off
	 * notifier may need that same lock. Refuse and let it run after unwind.
	 */
	apple_mbox_hold_rx(rtk->mbox);
	if (atomic_read_acquire(&rtk->m5_saved.jobs)) {
		apple_rtkit_resume_rx(rtk);
		return -EBUSY;
	}
	if (rtk->m5_saved.error || rtk->m5_saved.ap_pending ||
	    READ_ONCE(rtk->shutting_down) || !apple_rtkit_is_running(rtk) ||
	    !test_bit(endpoint, rtk->endpoints)) {
		apple_rtkit_resume_rx(rtk);
		return rtk->m5_saved.error ?: -EIO;
	}
	rtk->m5_saved.notification = false;
	rtk->m5_saved.endpoint = endpoint;
	rtk->m5_saved.stamp = stamp;
	rtk->m5_saved.active = true;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_rtkit_m5_saved_begin);

void apple_rtkit_m5_saved_end(struct apple_rtkit *rtk)
{
	if (!rtk->m5_saved.active)
		return;
	rtk->m5_saved.active = false;
	/* Replay ahead of new IRQ RX on the same ordered queue. No allocation,
	 * no dropped accepted crash/report packet, no callback under SMC's lock.
	 */
	if (!kfifo_is_empty(&rtk->m5_saved.deferred))
		apple_rtkit_saved_queue(rtk, rtk->wq, &rtk->m5_saved.work);
	apple_rtkit_resume_rx(rtk);
}
EXPORT_SYMBOL_GPL(apple_rtkit_m5_saved_end);

bool apple_rtkit_m5_saved_notification_pending(struct apple_rtkit *rtk)
{
	return rtk->m5_saved.notification;
}
EXPORT_SYMBOL_GPL(apple_rtkit_m5_saved_notification_pending);

bool apple_rtkit_m5_saved_unresolved(struct apple_rtkit *rtk)
{
	return rtk->m5_saved.error || smp_load_acquire(&rtk->m5_saved.ap_pending) ||
		READ_ONCE(rtk->crashed) || READ_ONCE(rtk->shutting_down);
}
EXPORT_SYMBOL_GPL(apple_rtkit_m5_saved_unresolved);

/* A log word the ordinary handler answers with its echo and nothing else. */
static bool apple_rtkit_log_word(struct apple_rtkit *rtk, u8 ep, u64 msg)
{
	if (ep == APPLE_RTKIT_EP_SYSLOG)
		return apple_rtkit_notification_msg(ep, msg);
	return ep == APPLE_RTKIT_EP_OSLOG &&
	       FIELD_GET(APPLE_RTKIT_OSLOG_TYPE, msg) == APPLE_RTKIT_OSLOG_LOG && rtk->oslog_echo;
}

int apple_rtkit_m5_saved_poll(struct apple_rtkit *rtk)
{
	struct apple_mbox_msg msg;
	int ret;

	if (!rtk->m5_saved.active)
		return -EINVAL;
	if (rtk->m5_saved.error)
		return rtk->m5_saved.error;
	if (READ_ONCE(rtk->crashed) || READ_ONCE(rtk->shutting_down))
		return -EIO;
	/* Reserve a slot BEFORE consuming: overflow leaves the packet in HW. */
	if (kfifo_is_full(&rtk->m5_saved.deferred))
		return rtk->m5_saved.error = -ENOBUFS;
	ret = apple_mbox_recv_nowait(rtk->mbox, &msg);
	if (ret <= 0)
		return ret;
	dma_rmb();
	if (apple_rtkit_m5_saved_ap_ack(rtk, msg))
		return 1;
	if (msg.msg1 == rtk->m5_saved.endpoint &&
	    rtk->ops->recv_message_early &&
	    rtk->ops->recv_message_early(rtk->cookie, msg.msg1, msg.msg0))
		return 1;
	/* Echoed here, its record unread: the firmware takes no AP idle notice with one owed. */
	if (apple_rtkit_log_word(rtk, msg.msg1, msg.msg0) &&
	    !apple_mbox_send_nowait(rtk->mbox, msg))
		return 1;
	/* SMC notifications remain ordered for the ordinary notifier worker.
	 * Every other packet is retained, and refuses this attempt. In
	 * particular no crash/report message is silently eaten by polling.
	 */
	kfifo_put(&rtk->m5_saved.deferred, msg);
	/*
	 * The firmware may log before it acknowledges: a log or report word waits for the ordinary
	 * handler like a notification, and refuses nothing.
	 */
	if (msg.msg1 == APPLE_RTKIT_EP_SYSLOG || msg.msg1 == APPLE_RTKIT_EP_OSLOG ||
	    msg.msg1 == APPLE_RTKIT_EP_IOREPORT)
		return 1;
	if (msg.msg1 != rtk->m5_saved.endpoint)
		rtk->m5_saved.error = -EPROTO;
	else
		rtk->m5_saved.notification = true;
	return rtk->m5_saved.error ?: 1;
}
EXPORT_SYMBOL_GPL(apple_rtkit_m5_saved_poll);

/*
 * The AP power state's post and its ack in the saved scope have the APPLE_RTKIT_M5_LOOPS bound of
 * every other saved-scope message. Past it the call returns -ETIMEDOUT, which a committed SMC
 * notice treats as fatal. A post or an ack that takes more than APPLE_RTKIT_M5_AP_SLOW_LOOPS steps
 * (5 ms nominal) is logged with its count, so an SMC that answers late shows in the log well
 * before the bound.
 */
#define APPLE_RTKIT_M5_AP_SLOW_LOOPS	500

static int apple_rtkit_m5_saved_tx_tries(struct apple_rtkit *rtk, struct apple_mbox_msg msg,
				       u64 *sent, unsigned int *tries)
{
	int i, ret;

	*tries = 0;
	if (!rtk->m5_saved.active)
		return -EINVAL;
	for (i = 0; i < APPLE_RTKIT_M5_LOOPS; i++) {
		*tries = i;
		if (rtk->m5_saved.error)
			return rtk->m5_saved.error;
		if (READ_ONCE(rtk->crashed) || READ_ONCE(rtk->shutting_down))
			return -EIO;
		dma_wmb();
		ret = apple_mbox_send_nowait(rtk->mbox, msg);
		if (!ret) {
			if (sent)
				*sent = rtk->m5_saved.stamp();
			return 0;
		}
		if (ret != -EAGAIN && ret != -EBUSY)
			return ret;
		/* Do not recurse into RX while a not-yet-posted AP/SMC ID is
		 * reserved. The FIFO-only attempt has an independent fixed cap.
		 */
		udelay(APPLE_RTKIT_M5_STEP_US);
	}
	*tries = APPLE_RTKIT_M5_LOOPS;
	return -ETIMEDOUT;
}

static int apple_rtkit_m5_saved_tx(struct apple_rtkit *rtk, struct apple_mbox_msg msg,
				 u64 *sent)
{
	unsigned int tries;

	return apple_rtkit_m5_saved_tx_tries(rtk, msg, sent, &tries);
}

int apple_rtkit_m5_saved_send(struct apple_rtkit *rtk, u64 message)
{
	struct apple_mbox_msg msg = {
		.msg0 = message, .msg1 = rtk->m5_saved.endpoint,
	};

	if (!apple_rtkit_is_running(rtk) || rtk->m5_saved.ap_pending)
		return -EIO;
	return apple_rtkit_m5_saved_tx(rtk, msg, NULL);
}
EXPORT_SYMBOL_GPL(apple_rtkit_m5_saved_send);

static int apple_rtkit_m5_saved_wait_ap(struct apple_rtkit *rtk, u64 *ack)
{
	int i, ret;

	for (i = 0; i < APPLE_RTKIT_M5_LOOPS; i++) {
		ret = apple_rtkit_m5_saved_poll(rtk);
		if (ret < 0) {
			dev_err(rtk->dev, "RTKit: AP power state %u: poll error %d after %d polls\n",
				rtk->m5_saved.ap_target, ret, i);
			return ret;
		}
		if (!rtk->m5_saved.ap_pending) {
			if (ack)
				*ack = rtk->m5_saved.stamp();
			if (i >= APPLE_RTKIT_M5_AP_SLOW_LOOPS)
				dev_warn(rtk->dev, "RTKit: AP power state %u: acked late, after %d polls\n",
					 rtk->m5_saved.ap_target, i + 1);
			return 0;
		}
		udelay(APPLE_RTKIT_M5_STEP_US);
	}
	dev_err(rtk->dev, "RTKit: AP power state %u: no ack after %d polls\n",
		rtk->m5_saved.ap_target, i);
	return -ETIMEDOUT;
}

int apple_rtkit_m5_saved_ap_power(struct apple_rtkit *rtk, bool on,
				u64 *sent, u64 *ack)
{
	unsigned int target = on ? APPLE_RTKIT_PWR_STATE_ON : APPLE_RTKIT_PWR_STATE_IDLE;
	struct apple_mbox_msg msg = {
		.msg0 = FIELD_PREP(APPLE_RTKIT_MGMT_TYPE, APPLE_RTKIT_MGMT_SET_AP_PWR_STATE) |
			FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, target),
		.msg1 = APPLE_RTKIT_EP_MGMT,
	};
	unsigned int tries;
	int ret;

	if (!rtk->m5_saved.active)
		return -EINVAL;
	/* A timeout is not cancellation. Reconcile the old target first. */
	if (rtk->m5_saved.ap_pending) {
		ret = apple_rtkit_m5_saved_wait_ap(rtk, NULL);
		if (ret)
			return ret;
	}
	rtk->m5_saved.ap_target = target;
	smp_store_release(&rtk->m5_saved.ap_pending, true);
	ret = apple_rtkit_m5_saved_tx_tries(rtk, msg, sent, &tries);
	if (ret || tries >= APPLE_RTKIT_M5_AP_SLOW_LOOPS)
		dev_warn(rtk->dev, "RTKit: AP power state %u: posted %d after %u tries\n", target, ret,
			 tries);
	if (ret) {
		/* nowait TX guarantees a negative return means never posted. */
		smp_store_release(&rtk->m5_saved.ap_pending, false);
		return ret;
	}
	return apple_rtkit_m5_saved_wait_ap(rtk, ack);
}
EXPORT_SYMBOL_GPL(apple_rtkit_m5_saved_ap_power);

static int apple_rtkit_poll_handshake(struct apple_rtkit *rtk, unsigned int timeout_ms)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(timeout_ms);
	int ret;

	do {
		ret = apple_rtkit_poll(rtk);
		if (ret < 0)
			return ret;
		if (try_wait_for_completion(&rtk->epmap_completion))
			return rtk->boot_result;
		usleep_range(50, 100);
	} while (time_before(jiffies, timeout));

	return try_wait_for_completion(&rtk->epmap_completion) ? rtk->boot_result : -ETIME;
}

static int apple_rtkit_port_power(struct apple_rtkit *rtk, unsigned int state,
				  unsigned int timeout_ms)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(timeout_ms);
	int ret;

	reinit_completion(&rtk->ap_pwr_ack_completion);
	ret = apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_SET_AP_PWR_STATE,
					  FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, state));
	if (ret)
		return ret;

	do {
		ret = apple_rtkit_poll(rtk);
		if (ret < 0)
			return ret;
		if (try_wait_for_completion(&rtk->ap_pwr_ack_completion))
			return 0;
		usleep_range(50, 100);
	} while (time_before(jiffies, timeout));

	return -ETIME;
}

int apple_rtkit_port_map(struct apple_rtkit *rtk, unsigned int timeout_ms)
{
	rtk->port_only = true;

	return apple_rtkit_poll_handshake(rtk, timeout_ms);
}
EXPORT_SYMBOL_GPL(apple_rtkit_port_map);

int apple_rtkit_port_on(struct apple_rtkit *rtk, unsigned int timeout_ms)
{
	/* The co-processor starts its side of this port itself. */
	rtk->iop_power_state = APPLE_RTKIT_PWR_STATE_ON;

	return apple_rtkit_port_power(rtk, APPLE_RTKIT_PWR_STATE_INIT, timeout_ms);
}
EXPORT_SYMBOL_GPL(apple_rtkit_port_on);

int apple_rtkit_port_handshake(struct apple_rtkit *rtk, unsigned int timeout_ms)
{
	int ret;

	ret = apple_rtkit_port_map(rtk, timeout_ms);
	if (ret)
		return ret;

	return apple_rtkit_port_on(rtk, timeout_ms);
}
EXPORT_SYMBOL_GPL(apple_rtkit_port_handshake);

int apple_rtkit_port_idle(struct apple_rtkit *rtk, unsigned int timeout_ms)
{
	return apple_rtkit_port_power(rtk, APPLE_RTKIT_PWR_STATE_IDLE, timeout_ms);
}
EXPORT_SYMBOL_GPL(apple_rtkit_port_idle);

void apple_rtkit_hold_rx(struct apple_rtkit *rtk)
{
	apple_mbox_hold_rx(rtk->mbox);
	apple_rtkit_private(rtk)->rx_held = true;
	if (rtk->sync_syslog_ack)
		flush_work(&rtk->sync_ack_work);
}
EXPORT_SYMBOL_GPL(apple_rtkit_hold_rx);

void apple_rtkit_resume_rx(struct apple_rtkit *rtk)
{
	apple_rtkit_private(rtk)->rx_held = false;
	apple_mbox_release_rx(rtk->mbox);
}
EXPORT_SYMBOL_GPL(apple_rtkit_resume_rx);

int apple_rtkit_set_rx_util_min(struct apple_rtkit *rtk, int util_min)
{
	return apple_mbox_set_rx_util_min(rtk->mbox, util_min);
}
EXPORT_SYMBOL_GPL(apple_rtkit_set_rx_util_min);

void apple_rtkit_flush_rx(struct apple_rtkit *rtk)
{
	flush_workqueue(rtk->wq);
}
EXPORT_SYMBOL_GPL(apple_rtkit_flush_rx);

bool apple_rtkit_has_endpoint(struct apple_rtkit *rtk, u8 ep)
{
	return test_bit(ep, rtk->endpoints);
}
EXPORT_SYMBOL_GPL(apple_rtkit_has_endpoint);

bool apple_rtkit_endpoint_started(struct apple_rtkit *rtk, u8 ep)
{
	return test_bit(ep, rtk->started);
}
EXPORT_SYMBOL_GPL(apple_rtkit_endpoint_started);

bool apple_rtkit_v27_rx_drained(struct apple_rtkit *rtk)
{
	/* A point-in-time query; final use requires synchronized RX admission. */
	return IS_ENABLED(CONFIG_APPLE_SOC_SLEEP) &&
		!READ_ONCE(rtk->v27_rx_failed) && !atomic_read_acquire(&rtk->v27_jobs) &&
		kfifo_is_empty(&rtk->sync_ack_fifo) &&
		kfifo_is_empty(&rtk->m5_saved.deferred) && !READ_ONCE(rtk->oslog_owed);
}
EXPORT_SYMBOL_GPL(apple_rtkit_v27_rx_drained);
int apple_rtkit_describe_buffers(struct apple_rtkit *rtk,
				 struct apple_rtkit_buffer_desc *desc,
				 unsigned int max)
{
	const struct apple_rtkit_shmem *bufs[APPLE_RTKIT_BUF_COUNT] = {
		[APPLE_RTKIT_BUF_IOREPORT] = &rtk->ioreport_buffer,
		[APPLE_RTKIT_BUF_COREANALYTICS] = &rtk->coreanalytics_buffer,
		[APPLE_RTKIT_BUF_CRASHLOG] = &rtk->crashlog_buffer,
		[APPLE_RTKIT_BUF_OSLOG] = &rtk->oslog_buffer,
		[APPLE_RTKIT_BUF_KDEBUG0] = &rtk->kdebug_buffer0,
		[APPLE_RTKIT_BUF_KDEBUG1] = &rtk->kdebug_buffer1,
		[APPLE_RTKIT_BUF_PMP_AUX] = &rtk->pmp_aux_buffer,
		[APPLE_RTKIT_BUF_SYSLOG] = &rtk->syslog_buffer,
	};
	unsigned int i, n = 0;

	for (i = 0; i < APPLE_RTKIT_BUF_COUNT; i++) {
		if (!bufs[i]->size)
			continue;
		if (n == max)
			return -ENOSPC;
		desc[n].kind = i;
		desc[n].is_mapped = bufs[i]->is_mapped;
		desc[n].iova = bufs[i]->iova;
		desc[n].size = bufs[i]->size;
		n++;
	}
	return n;
}
EXPORT_SYMBOL_GPL(apple_rtkit_describe_buffers);

int apple_rtkit_readopt(struct apple_rtkit *rtk)
{
	/*
	 * Only a session that was running when it was left can be taken over:
	 * its endpoint map, protocol version, syslog geometry and buffers then
	 * describe the same firmware build and the same IOVAs as the instance
	 * that runs now (the caller compared the buffers).
	 */
	if (READ_ONCE(rtk->shutting_down) || !apple_rtkit_is_running(rtk))
		return -EINVAL;

	apple_mbox_hold_rx(rtk->mbox);
	/* Acknowledgments still queued belong to the instance that is gone. */
	cancel_work_sync(&rtk->sync_ack_work);
	flush_workqueue(rtk->wq);
	kfifo_reset(&rtk->sync_ack_fifo);

	reinit_completion(&rtk->iop_pwr_ack_completion);
	reinit_completion(&rtk->ap_pwr_ack_completion);

	/* Messages the other kernel left queued in the mailbox arrive now. */
	apple_mbox_release_rx(rtk->mbox);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_rtkit_readopt);

/*
 * A co-processor adopted from the bootloader has already sent its endpoint
 * map. A client that starts one of its application endpoints by hand
 * registers it here, so its messages are not reported as undiscovered.
 */
void apple_rtkit_adopt_ep(struct apple_rtkit *rtk, u8 ep)
{
	if (ep >= APPLE_RTKIT_APP_ENDPOINT_START)
		set_bit(ep, rtk->endpoints);
}
EXPORT_SYMBOL_GPL(apple_rtkit_adopt_ep);

size_t apple_rtkit_ioreport_size(struct apple_rtkit *rtk)
{
	size_t size = 0;

	if (!rtk || READ_ONCE(rtk->crashed) || READ_ONCE(rtk->shutting_down))
		return 0;

	mutex_lock(&rtk->ioreport_lock);
	if (!READ_ONCE(rtk->crashed) && !READ_ONCE(rtk->shutting_down) &&
	    (rtk->ioreport_buffer.buffer || rtk->ioreport_buffer.iomem))
		size = rtk->ioreport_buffer.size;
	mutex_unlock(&rtk->ioreport_lock);

	return size;
}
EXPORT_SYMBOL_GPL(apple_rtkit_ioreport_size);

int apple_rtkit_ioreport_snapshot(struct apple_rtkit *rtk, void *dst,
				  size_t max_size, size_t *out_size)
{
	u64 msg;
	size_t len;
	unsigned long flags, left;
	unsigned int timeout_ms;
	int ret;

	if (!rtk || !dst || !out_size || !max_size)
		return -EINVAL;
	if (!apple_rtkit_is_running(rtk) || READ_ONCE(rtk->crashed) ||
	    READ_ONCE(rtk->shutting_down))
		return -EAGAIN;

	mutex_lock(&rtk->ioreport_lock);
	if (!apple_rtkit_is_running(rtk) || READ_ONCE(rtk->crashed) ||
	    READ_ONCE(rtk->shutting_down)) {
		ret = -EAGAIN;
		goto unlock;
	}

	if (!rtk->ioreport_buffer.size ||
	    (!rtk->ioreport_buffer.buffer && !rtk->ioreport_buffer.iomem)) {
		ret = -ENODEV;
		goto unlock;
	}

	spin_lock_irqsave(&rtk->ioreport_state_lock, flags);
	if (rtk->ioreport_state != APPLE_RTKIT_IOREPORT_IDLE) {
		spin_unlock_irqrestore(&rtk->ioreport_state_lock, flags);
		ret = -EBUSY;
		goto unlock;
	}
	reinit_completion(&rtk->ioreport_completion);
	rtk->ioreport_state = APPLE_RTKIT_IOREPORT_WAITING;
	spin_unlock_irqrestore(&rtk->ioreport_state_lock, flags);

	msg = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE, APPLE_RTKIT_IOREPORT_SAMPLE);
	ret = apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_IOREPORT, msg,
				       NULL, false);
	if (ret) {
		spin_lock_irqsave(&rtk->ioreport_state_lock, flags);
		if (rtk->ioreport_state == APPLE_RTKIT_IOREPORT_WAITING)
			rtk->ioreport_state = APPLE_RTKIT_IOREPORT_IDLE;
		spin_unlock_irqrestore(&rtk->ioreport_state_lock, flags);
		goto unlock;
	}

	timeout_ms = rtk->ioreport_timeout_ms ?: APPLE_RTKIT_IOREPORT_TIMEOUT_MS;
	left = wait_for_completion_timeout(&rtk->ioreport_completion,
					   msecs_to_jiffies(timeout_ms));
	if (!left) {
		bool arrived;

		spin_lock_irqsave(&rtk->ioreport_state_lock, flags);
		if (rtk->ioreport_state == APPLE_RTKIT_IOREPORT_WAITING) {
			/*
			 * Keep the timed-out request pending until its late
			 * reply arrives so the next caller cannot accept a
			 * stale sample.
			 */
			rtk->ioreport_state = APPLE_RTKIT_IOREPORT_TIMED_OUT;
			arrived = false;
		} else {
			arrived = try_wait_for_completion(&rtk->ioreport_completion);
		}
		spin_unlock_irqrestore(&rtk->ioreport_state_lock, flags);

		if (!arrived) {
			ret = -ETIMEDOUT;
			goto unlock;
		}
	}

	if (!apple_rtkit_is_running(rtk) || READ_ONCE(rtk->crashed) ||
	    READ_ONCE(rtk->shutting_down)) {
		ret = -EAGAIN;
		goto unlock;
	}

	if (!rtk->ioreport_buffer.size ||
	    (!rtk->ioreport_buffer.buffer && !rtk->ioreport_buffer.iomem)) {
		ret = -ENODEV;
		goto unlock;
	}

	len = min(rtk->ioreport_buffer.size, max_size);
	apple_rtkit_memcpy(rtk, dst, &rtk->ioreport_buffer, 0, len);
	*out_size = len;
	ret = 0;

unlock:
	mutex_unlock(&rtk->ioreport_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_rtkit_ioreport_snapshot);

/* STARTEP for @endpoint, marked started once sent; the caller has checked that it may. */
static int apple_rtkit_send_start_ep(struct apple_rtkit *rtk, u8 endpoint)
{
	u64 msg;
	int ret;

	if (READ_ONCE(rtk->shutting_down))
		return -ESHUTDOWN;

	msg = FIELD_PREP(APPLE_RTKIT_MGMT_STARTEP_EP, endpoint);
	msg |= APPLE_RTKIT_MGMT_STARTEP_FLAG;
	ret = apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_STARTEP, msg);
	/* A mailbox FIFO timeout returns before either message word is written. */
	if (ret == -ETIMEDOUT && !READ_ONCE(rtk->shutting_down)) {
		dev_warn(rtk->dev, "RTKit: Retrying unsent endpoint start 0x%02x\n",
			 endpoint);
		ret = apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_STARTEP, msg);
	}
	if (!ret)
		set_bit(endpoint, rtk->started);
	return ret;
}

int apple_rtkit_start_ep(struct apple_rtkit *rtk, u8 endpoint)
{
	if (!test_bit(endpoint, rtk->endpoints))
		return -EINVAL;
	if (endpoint >= APPLE_RTKIT_APP_ENDPOINT_START &&
	    !apple_rtkit_is_running(rtk))
		return -EINVAL;

	return apple_rtkit_send_start_ep(rtk, endpoint);
}
EXPORT_SYMBOL_GPL(apple_rtkit_start_ep);

/* Every application endpoint that was started before, started again in endpoint order. */
static int apple_rtkit_restart_app_endpoints(struct apple_rtkit *rtk)
{
	unsigned long endpoint = APPLE_RTKIT_APP_ENDPOINT_START;
	int ret;

	for_each_set_bit_from(endpoint, rtk->started, APPLE_RTKIT_MAX_ENDPOINTS) {
		if (!test_bit(endpoint, rtk->endpoints))
			return -EINVAL;
		ret = apple_rtkit_send_start_ep(rtk, endpoint);
		if (ret)
			return ret;
	}

	return 0;
}

static void apple_rtkit_mark_running(struct apple_rtkit *rtk)
{
	static const u8 system_endpoints[] = {
		APPLE_RTKIT_EP_CRASHLOG,
		APPLE_RTKIT_EP_SYSLOG,
		APPLE_RTKIT_EP_DEBUG,
		APPLE_RTKIT_EP_IOREPORT,
		APPLE_RTKIT_EP_OSLOG,
		APPLE_RTKIT_EP_TRACEKIT,
	};
	int i;

	/*
	 * The previous owner already completed HELLO and acknowledged this
	 * EPMAP; the firmware will not repeat either for this session.
	 */
	for (i = 0; i < ARRAY_SIZE(system_endpoints); i++)
		set_bit(system_endpoints[i], rtk->endpoints);

	/* apple_rtkit_wake() must not wait for an EPMAP that already happened. */
	rtk->boot_result = 0;
	complete_all(&rtk->epmap_completion);

	rtk->iop_power_state = APPLE_RTKIT_PWR_STATE_ON;
	rtk->ap_power_state = APPLE_RTKIT_PWR_STATE_ON;
	rtk->pwrgate_wake_pending = false;
	rtk->syslog_inherited = true;
	rtk->crashlog_inherited = true;
}

static int apple_rtkit_claim_rx(struct apple_rtkit *rtk)
{
	struct apple_mbox *mbox = rtk->mbox;
	unsigned long flags;

	spin_lock_irqsave(&mbox->rx_lock, flags);
	if (mbox->rx || mbox->cookie) {
		spin_unlock_irqrestore(&mbox->rx_lock, flags);
		return -EBUSY;
	}
	mbox->cookie = rtk;
	apple_rtkit_set_rx_locked(rtk, apple_rtkit_rx);
	spin_unlock_irqrestore(&mbox->rx_lock, flags);

	return 0;
}

static void apple_rtkit_detach_rx(struct apple_rtkit *rtk)
{
	unsigned long flags;

	WRITE_ONCE(rtk->shutting_down, true);
	/* No acknowledgment may be sent once the mailbox stops. */
	if (cancel_work_sync(&rtk->sync_ack_work))
		apple_rtkit_saved_job_done(rtk);
	apple_mbox_stop(rtk->mbox);
	/*
	 * IRQ receive and explicit polling both hold rx_lock. Detach before
	 * draining the queue, but keep the cookie as an ownership reservation
	 * until all host/buffer teardown is complete.
	 */
	spin_lock_irqsave(&rtk->mbox->rx_lock, flags);
	if (rtk->mbox->cookie == rtk)
		apple_rtkit_set_rx_locked(rtk, NULL);
	spin_unlock_irqrestore(&rtk->mbox->rx_lock, flags);
	/* A receive that raced with the first cancel may have queued it again. */
	if (cancel_work_sync(&rtk->sync_ack_work))
		apple_rtkit_saved_job_done(rtk);
}

static void apple_rtkit_quiesce_rx(struct apple_rtkit *rtk)
{
	apple_rtkit_detach_rx(rtk);
	/* A crashlog message still being handled may queue the late read. */
	flush_workqueue(rtk->wq);
	cancel_delayed_work_sync(&rtk->crashlog_late_work);
}

static void apple_rtkit_stop_rx(struct apple_rtkit *rtk)
{
	apple_rtkit_quiesce_rx(rtk);
	destroy_workqueue(rtk->wq);
}

static void apple_rtkit_release_rx(struct apple_rtkit *rtk)
{
	unsigned long flags;

	spin_lock_irqsave(&rtk->mbox->rx_lock, flags);
	if (rtk->mbox->cookie == rtk)
		rtk->mbox->cookie = NULL;
	spin_unlock_irqrestore(&rtk->mbox->rx_lock, flags);
}

static int apple_rtkit_inherit_buffers(
	struct apple_rtkit *rtk,
	const struct apple_rtkit_inherited_buffer *buffers, unsigned int count)
{
	struct apple_rtkit_shmem *dst;
	unsigned int i;

	if (count > 4 || (count && !buffers))
		return -EINVAL;

	for (i = 0; i < count; i++) {
		const struct apple_rtkit_inherited_buffer *b = &buffers[i];

		switch (b->endpoint) {
		case APPLE_RTKIT_EP_CRASHLOG:
			dst = &rtk->crashlog_buffer;
			break;
		case APPLE_RTKIT_EP_SYSLOG:
			dst = &rtk->syslog_buffer;
			break;
		case APPLE_RTKIT_EP_IOREPORT:
			dst = &rtk->ioreport_buffer;
			break;
		case APPLE_RTKIT_EP_OSLOG:
			dst = &rtk->oslog_buffer;
			break;
		default:
			return -EINVAL;
		}

		if (dst->size || !b->shmem.size ||
		    (!b->shmem.buffer && !b->shmem.iomem) ||
		    (b->shmem.buffer && b->shmem.iomem))
			return -EINVAL;
		if (!apple_rtkit_buffer_fits(rtk, b->endpoint, &b->shmem))
			return -EINVAL;
		*dst = b->shmem;
	}
	return 0;
}

/*
 * The endpoint map the previous owner received for this session. Management
 * is always present; system endpoints are limited to those RTKit implements
 * here, so that an unknown one is not silently ignored.
 */
static int apple_rtkit_inherit_endpoints(
	struct apple_rtkit *rtk, const struct apple_rtkit_adopted_session *session)
{
	static const u8 system_endpoints[] = {
		APPLE_RTKIT_EP_MGMT,	 APPLE_RTKIT_EP_CRASHLOG,
		APPLE_RTKIT_EP_SYSLOG,	 APPLE_RTKIT_EP_DEBUG,
		APPLE_RTKIT_EP_IOREPORT, APPLE_RTKIT_EP_COREANALYTICS,
		APPLE_RTKIT_EP_OSLOG,	 APPLE_RTKIT_EP_TRACEKIT,
	};
	DECLARE_BITMAP(known, APPLE_RTKIT_APP_ENDPOINT_START) = {};
	DECLARE_BITMAP(map, APPLE_RTKIT_MAX_ENDPOINTS);
	unsigned int i;

	BUILD_BUG_ON(APPLE_RTKIT_ADOPTED_EPMAP_WORDS * 32 !=
		     APPLE_RTKIT_MAX_ENDPOINTS);

	if (session->protocol_version < APPLE_RTKIT_MIN_SUPPORTED_VERSION ||
	    session->protocol_version > APPLE_RTKIT_MAX_SUPPORTED_VERSION ||
	    (rtk->ops->protocol_version &&
	     session->protocol_version != rtk->ops->protocol_version))
		return -EINVAL;

	bitmap_from_arr32(map, session->epmap, APPLE_RTKIT_MAX_ENDPOINTS);
	for (i = 0; i < ARRAY_SIZE(system_endpoints); i++)
		set_bit(system_endpoints[i], known);
	if (!test_bit(APPLE_RTKIT_EP_MGMT, map))
		return -EINVAL;
	for (i = 0; i < APPLE_RTKIT_APP_ENDPOINT_START; i++)
		if (test_bit(i, map) && !test_bit(i, known))
			return -EINVAL;
	/* A retained buffer belongs to an endpoint the session has. */
	if ((rtk->crashlog_buffer.size && !test_bit(APPLE_RTKIT_EP_CRASHLOG, map)) ||
	    (rtk->syslog_buffer.size && !test_bit(APPLE_RTKIT_EP_SYSLOG, map)) ||
	    (rtk->ioreport_buffer.size && !test_bit(APPLE_RTKIT_EP_IOREPORT, map)) ||
	    (rtk->oslog_buffer.size && !test_bit(APPLE_RTKIT_EP_OSLOG, map)))
		return -EINVAL;

	bitmap_copy(rtk->endpoints, map, APPLE_RTKIT_MAX_ENDPOINTS);
	rtk->version = session->protocol_version;
	return 0;
}

static struct apple_rtkit *__apple_rtkit_init(struct device *dev, void *cookie,
					      const char *mbox_prop,
					      const char *mbox_name, int mbox_idx,
					      const struct apple_rtkit_ops *ops,
					      bool adopted,
					      const struct apple_rtkit_inherited_buffer *buffers,
					      unsigned int count, bool track_saved,
					      const struct apple_rtkit_adopted_session *session)
{
	struct apple_rtkit_private *priv;
	struct apple_rtkit *rtk;
	int ret;

	if (!ops)
		return ERR_PTR(-EINVAL);
	if (ops->protocol_version &&
	    (ops->protocol_version < APPLE_RTKIT_MIN_SUPPORTED_VERSION ||
	     ops->protocol_version > APPLE_RTKIT_MAX_SUPPORTED_VERSION))
		return ERR_PTR(-EINVAL);
	if (ops->shmem_setup && ops->shmem_setup_ep)
		return ERR_PTR(-EINVAL);

	priv = kzalloc_obj(*priv);
	if (!priv)
		return ERR_PTR(-ENOMEM);

	rtk = &priv->rtk;
	rtk->dev = dev;
	rtk->cookie = cookie;
	rtk->ops = ops;
	rtk->handshake_timeout_ms = APPLE_RTKIT_HANDSHAKE_TIMEOUT_MS;
	rtk->sync_syslog_ack =
		of_property_read_bool(dev->of_node, "apple,sync-syslog-ack");
	/*
	 * Echo every OSLOG channel-0 counter, as macOS does. This is the OSLOG protocol of
	 * every RTKit firmware that sends counters: it holds the next one until the last is
	 * echoed and takes no AP power notice while one is outstanding (T8140, and the J815
	 * MTP, whose second sleep failed at prepare with -ETIME without it). The IOP sends
	 * no version or capability for this; a firmware that does not use the protocol
	 * sends no counters, so the echo never goes out. apple,sync-syslog-ack turns it
	 * off: the dcpext that carries it (T8122) has only run with its counters
	 * unanswered; a DCP driver that restarts its DCP across a sleep turns the echo
	 * back on.
	 */
	rtk->oslog_echo = !rtk->sync_syslog_ack;
	rtk->m5_saved.tracked = track_saved;
	atomic_set(&rtk->m5_saved.jobs, 0);
	atomic_set(&rtk->v27_jobs, 0);
	rtk->v27_rx_failed = false;
	INIT_KFIFO(rtk->m5_saved.deferred);
	INIT_WORK(&rtk->m5_saved.work, apple_rtkit_m5_saved_work);
	INIT_KFIFO(rtk->sync_ack_fifo);
	INIT_WORK(&rtk->sync_ack_work, apple_rtkit_sync_ack_work);
	INIT_KFIFO(rtk->polled_echoes);

	ret = apple_rtkit_inherit_buffers(rtk, buffers, count);
	if (ret)
		goto free_rtk;
	rtk->pmp_registry_v2 =
		of_device_is_compatible(dev->of_node, "apple,t6050-pmp-v2");
	rtk->pmp_ca_event_ack = rtk->pmp_registry_v2;

	init_completion(&rtk->epmap_completion);
	init_completion(&rtk->coreanalytics_completion);
	init_completion(&rtk->ioreport_completion);
	init_completion(&rtk->iop_pwr_ack_completion);
	init_completion(&rtk->ap_pwr_ack_completion);
	init_completion(&rtk->strict_idle_done);
	mutex_init(&rtk->ioreport_lock);
	spin_lock_init(&rtk->ioreport_state_lock);
	rtk->ioreport_state = APPLE_RTKIT_IOREPORT_IDLE;
	rtk->ioreport_timeout_ms = APPLE_RTKIT_IOREPORT_TIMEOUT_MS;
	INIT_DELAYED_WORK(&rtk->crashlog_late_work, apple_rtkit_crashlog_late);

	bitmap_zero(rtk->endpoints, APPLE_RTKIT_MAX_ENDPOINTS);
	set_bit(APPLE_RTKIT_EP_MGMT, rtk->endpoints);
	set_bit(APPLE_RTKIT_EP_MGMT, rtk->started);

	if (mbox_prop)
		rtk->mbox = apple_mbox_get_prop(dev, mbox_prop, 0);
	else if (mbox_name)
		rtk->mbox = apple_mbox_get_byname(dev, mbox_name);
	else
		rtk->mbox = apple_mbox_get(dev, mbox_idx);

	if (IS_ERR(rtk->mbox)) {
		ret = PTR_ERR(rtk->mbox);
		goto free_rtk;
	}

	rtk->warm_last_mask = U32_MAX;

	rtk->wq = alloc_ordered_workqueue("rtkit-%s", WQ_HIGHPRI | WQ_MEM_RECLAIM,
					  dev_name(rtk->dev));
	if (!rtk->wq) {
		ret = -ENOMEM;
		goto free_rtk;
	}

	/* Inherited system traffic may arrive as soon as mailbox RX is armed. */
	if (adopted)
		apple_rtkit_mark_running(rtk);
	/* The firmware's own endpoint map replaces the assumed one. */
	if (session) {
		ret = apple_rtkit_inherit_endpoints(rtk, session);
		if (ret)
			goto destroy_wq;
	}

	ret = apple_rtkit_claim_rx(rtk);
	if (ret)
		goto destroy_wq;

	ret = apple_mbox_start(rtk->mbox);
	if (ret)
		goto stop_rx;

	return rtk;

stop_rx:
	apple_rtkit_stop_rx(rtk);
	apple_rtkit_release_rx(rtk);
	goto free_rtk;
destroy_wq:
	destroy_workqueue(rtk->wq);
free_rtk:
	kfree(priv);
	return ERR_PTR(ret);
}

struct apple_rtkit *apple_rtkit_init(struct device *dev, void *cookie,
					    const char *mbox_name, int mbox_idx,
					    const struct apple_rtkit_ops *ops)
{
	return __apple_rtkit_init(dev, cookie, NULL, mbox_name, mbox_idx, ops, false,
				  NULL, 0, false, NULL);
}
EXPORT_SYMBOL_GPL(apple_rtkit_init);

struct apple_rtkit *apple_rtkit_init_mbox_prop(struct device *dev, void *cookie,
					       const char *mbox_prop,
					       const struct apple_rtkit_ops *ops)
{
	return __apple_rtkit_init(dev, cookie, mbox_prop, NULL, 0, ops, false,
				  NULL, 0, false, NULL);
}
EXPORT_SYMBOL_GPL(apple_rtkit_init_mbox_prop);

struct apple_rtkit *apple_rtkit_init_adopted(struct device *dev, void *cookie,
					     const char *mbox_name, int mbox_idx,
					     const struct apple_rtkit_ops *ops)
{
	return __apple_rtkit_init(dev, cookie, NULL, mbox_name, mbox_idx, ops, true,
				  NULL, 0, false, NULL);
}
EXPORT_SYMBOL_GPL(apple_rtkit_init_adopted);

static int apple_rtkit_wait_for_completion(struct apple_rtkit *rtk,
					   struct completion *c);

/*
 * A handshake given up halfway can leave a firmware started that nothing stops. The
 * freezer signals every user task as a sleep begins, so only a fatal signal ends the
 * wait, and during a system sleep not even that. Nor does a retained wake's: it has
 * already started the co-processor's CPU, and nothing would undo that.
 */
static long apple_rtkit_wait_timeout(struct apple_rtkit *rtk, struct completion *c,
				     unsigned long timeout)
{
	if (READ_ONCE(rtk->retained_wake) || pm_suspend_target_state == PM_SUSPEND_MEM)
		return wait_for_completion_timeout(c, timeout);

	return wait_for_completion_killable_timeout(c, timeout);
}

/*
 * apple,sync-syslog-ack (AsahiLinux/linux#607): the mailbox can leave
 * messages queued without another interrupt during bootstrap, so poll it
 * while waiting. Everyone else waits as before.
 */
/*
 * How long one handshake wait may take: the handshake timeout, cut short by
 * the deadline of apple_rtkit_boot_by().
 */
static unsigned long apple_rtkit_handshake_jiffies(struct apple_rtkit *rtk)
{
	unsigned long t = msecs_to_jiffies(rtk->handshake_timeout_ms);
	long left;

	if (!rtk->handshake_deadline_set)
		return t;
	left = (long)(rtk->handshake_deadline - jiffies);
	if (left <= 0)
		return 0;
	return min_t(unsigned long, t, left);
}

/*
 * Wait for @c up to @ms, or with @ms 0 up to apple_rtkit_handshake_jiffies(). When
 * polling, a wait of its own @ms ends at its deadline: each slice is cut to what is
 * left, and nothing completed after it counts. @ms 0 keeps the handshake's slices.
 */
static int apple_rtkit_wait_ms(struct apple_rtkit *rtk, struct completion *c, unsigned int ms)
{
	unsigned long timeout, slice;
	long t;
	int ret;

	if (!rtk->sync_syslog_ack && !rtk->poll_waits) {
		if (!ms)
			return apple_rtkit_wait_for_completion(rtk, c);
		timeout = jiffies + msecs_to_jiffies(ms);
		t = apple_rtkit_wait_timeout(rtk, c, msecs_to_jiffies(ms));
		if (t < 0)
			return t;
		if (!t || time_after(jiffies, timeout))
			return -ETIME;
		return 0;
	}

	timeout = jiffies + (ms ? msecs_to_jiffies(ms) : apple_rtkit_handshake_jiffies(rtk));
	do {
		ret = apple_rtkit_poll(rtk);
		if (ret < 0)
			return ret;

		slice = msecs_to_jiffies(10);
		if (ms) {
			t = (long)(timeout - jiffies);
			if (t <= 0)
				return -ETIME;
			slice = min_t(unsigned long, slice, t);
		}
		t = apple_rtkit_wait_timeout(rtk, c, slice);
		if (t < 0)
			return t;
		if (t > 0) {
			if (ms && time_after(jiffies, timeout))
				return -ETIME;
			return 0;
		}
	} while (ms || time_before(jiffies, timeout));

	/* Completed after the last wait, before the deadline check. */
	return try_wait_for_completion(c) ? 0 : -ETIME;
}

static int apple_rtkit_wait(struct apple_rtkit *rtk, struct completion *c)
{
	return apple_rtkit_wait_ms(rtk, c, 0);
}

struct apple_rtkit *apple_rtkit_init_adopted_with_buffers(
	struct device *dev, void *cookie, const char *mbox_name, int mbox_idx,
	const struct apple_rtkit_ops *ops,
	const struct apple_rtkit_inherited_buffer *buffers, unsigned int count)
{
	return __apple_rtkit_init(dev, cookie, NULL, mbox_name, mbox_idx, ops, true,
				  buffers, count, false, NULL);
}
EXPORT_SYMBOL_GPL(apple_rtkit_init_adopted_with_buffers);

struct apple_rtkit *apple_rtkit_init_adopted_with_session(
	struct device *dev, void *cookie, const char *mbox_name, int mbox_idx,
	const struct apple_rtkit_ops *ops,
	const struct apple_rtkit_adopted_session *session)
{
	if (!session)
		return ERR_PTR(-EINVAL);

	return __apple_rtkit_init(dev, cookie, NULL, mbox_name, mbox_idx, ops, true,
				  session->buffers, session->num_buffers, false,
				  session);
}
EXPORT_SYMBOL_GPL(apple_rtkit_init_adopted_with_session);

static int apple_rtkit_wait_for_completion(struct apple_rtkit *rtk,
					   struct completion *c)
{
	unsigned long timeout = apple_rtkit_handshake_jiffies(rtk);
	long t;

	if (!timeout)
		return try_wait_for_completion(c) ? 0 : -ETIME;
	t = apple_rtkit_wait_timeout(rtk, c, timeout);
	if (t < 0)
		return t;
	else if (t == 0)
		return -ETIME;
	else
		return 0;
}

void apple_rtkit_set_handshake_timeout(struct apple_rtkit *rtk,
				       unsigned int timeout_ms)
{
	rtk->handshake_timeout_ms = timeout_ms ?: APPLE_RTKIT_HANDSHAKE_TIMEOUT_MS;
}
EXPORT_SYMBOL_GPL(apple_rtkit_set_handshake_timeout);

/*
 * Expect HELLO from a firmware being restarted warm: it keeps the buffers it was
 * given and its rings, so unlike apple_rtkit_reinit() nothing is freed, and
 * endpoints aren't started again. The caller then sets the run bit and calls
 * apple_rtkit_boot().
 *
 * With @full_handshake the firmware sends its endpoint map again: the map is cleared, and
 * the caller starts the endpoints.
 */
static int apple_rtkit_prepare_restart(struct apple_rtkit *rtk, bool full_handshake)
{
	unsigned long flags;
	int ret;

	apple_rtkit_quiesce_rx(rtk);

	reinit_completion(&rtk->epmap_completion);
	reinit_completion(&rtk->iop_pwr_ack_completion);
	reinit_completion(&rtk->ap_pwr_ack_completion);

	if (full_handshake) {
		bitmap_zero(rtk->endpoints, APPLE_RTKIT_MAX_ENDPOINTS);
		set_bit(APPLE_RTKIT_EP_MGMT, rtk->endpoints);
		rtk->boot_result = -EINPROGRESS;
	}
	rtk->crashed = false;
	rtk->warm_restart = !full_handshake;
	rtk->pwrgate_wake_pending = false;
	rtk->iop_power_state = APPLE_RTKIT_PWR_STATE_OFF;
	rtk->ap_power_state = APPLE_RTKIT_PWR_STATE_OFF;
	kfifo_reset(&rtk->sync_ack_fifo);

	spin_lock_irqsave(&rtk->mbox->rx_lock, flags);
	WRITE_ONCE(rtk->shutting_down, false);
	apple_rtkit_set_rx_locked(rtk, apple_rtkit_rx);
	spin_unlock_irqrestore(&rtk->mbox->rx_lock, flags);

	ret = apple_mbox_start(rtk->mbox);
	if (ret)
		apple_rtkit_quiesce_rx(rtk);
	else
		apple_mbox_set_recv_enabled(rtk->mbox, true);
	return ret;
}

int apple_rtkit_warm_restart(struct apple_rtkit *rtk)
{
	return apple_rtkit_prepare_restart(rtk, false);
}
EXPORT_SYMBOL_GPL(apple_rtkit_warm_restart);

void apple_rtkit_set_warm_epmap_mask(struct apple_rtkit *rtk, u32 last_mask)
{
	rtk->warm_last_mask = last_mask;
}
EXPORT_SYMBOL_GPL(apple_rtkit_set_warm_epmap_mask);

int apple_rtkit_port_restart(struct apple_rtkit *rtk)
{
	int ret = apple_rtkit_warm_restart(rtk);

	rtk->warm_restart = false;
	rtk->port_only = true;

	return ret;
}
EXPORT_SYMBOL_GPL(apple_rtkit_port_restart);

/*
 * Everything of a firmware session but the mailbox hardware and, with
 * @keep_buffers, the shared buffers and the syslog geometry. With @keep_started
 * the firmware resumes from its saved context: the endpoints it had started stay
 * started, its AP state stays the one it last acknowledged, and what it
 * announced once is not announced again.
 */
static void apple_rtkit_reset_session(struct apple_rtkit *rtk, bool keep_buffers,
				      bool keep_started)
{
	unsigned long flags;

	/* make sure we don't handle any messages while reinitializing */
	apple_rtkit_quiesce_rx(rtk);

	spin_lock_irqsave(&rtk->ioreport_state_lock, flags);
	if (rtk->ioreport_state == APPLE_RTKIT_IOREPORT_WAITING) {
		rtk->ioreport_state = APPLE_RTKIT_IOREPORT_IDLE;
		complete(&rtk->ioreport_completion);
	}
	spin_unlock_irqrestore(&rtk->ioreport_state_lock, flags);

	mutex_lock(&rtk->ioreport_lock);
	if (!keep_buffers)
		apple_rtkit_free_buffer(rtk, &rtk->ioreport_buffer);
	spin_lock_irqsave(&rtk->ioreport_state_lock, flags);
	rtk->ioreport_state = APPLE_RTKIT_IOREPORT_IDLE;
	reinit_completion(&rtk->ioreport_completion);
	spin_unlock_irqrestore(&rtk->ioreport_state_lock, flags);
	mutex_unlock(&rtk->ioreport_lock);

	if (!keep_buffers) {
		apple_rtkit_free_buffer(rtk, &rtk->coreanalytics_buffer);
		apple_rtkit_free_buffer(rtk, &rtk->crashlog_buffer);
		apple_rtkit_free_buffer(rtk, &rtk->oslog_buffer);
		apple_rtkit_free_buffer(rtk, &rtk->pmp_aux_buffer);
		apple_rtkit_free_buffer(rtk, &rtk->syslog_buffer);
		apple_rtkit_free_buffer(rtk, &rtk->kdebug_buffer0);
		apple_rtkit_free_buffer(rtk, &rtk->kdebug_buffer1);

		kfree(rtk->syslog_msg_buffer);

		rtk->syslog_msg_buffer = NULL;
		rtk->syslog_n_entries = 0;
		rtk->syslog_msg_size = 0;
		rtk->syslog_inherited = false;
		rtk->crashlog_inherited = false;
	}
	rtk->crashlog_retained = false;

	bitmap_zero(rtk->endpoints, APPLE_RTKIT_MAX_ENDPOINTS);
	set_bit(APPLE_RTKIT_EP_MGMT, rtk->endpoints);
	if (!keep_started) {
		bitmap_zero(rtk->started, APPLE_RTKIT_MAX_ENDPOINTS);
		set_bit(APPLE_RTKIT_EP_MGMT, rtk->started);
	}

	reinit_completion(&rtk->epmap_completion);
	if (!keep_started)
		reinit_completion(&rtk->coreanalytics_completion);
	reinit_completion(&rtk->iop_pwr_ack_completion);
	reinit_completion(&rtk->ap_pwr_ack_completion);

	rtk->crashed = false;
	rtk->pwrgate_wake_pending = false;
	rtk->iop_power_state = APPLE_RTKIT_PWR_STATE_OFF;
	if (!keep_started)
		rtk->ap_power_state = APPLE_RTKIT_PWR_STATE_OFF;

	/* Acknowledgements still queued belong to the old firmware session. */
	kfifo_reset(&rtk->sync_ack_fifo);

	spin_lock_irqsave(&rtk->mbox->rx_lock, flags);
	WRITE_ONCE(rtk->shutting_down, false);
	apple_rtkit_set_rx_locked(rtk, apple_rtkit_rx);
	spin_unlock_irqrestore(&rtk->mbox->rx_lock, flags);
}

static void apple_rtkit_expect_retained_crashlog(struct apple_rtkit *rtk)
{
	/*
	 * Only host-allocated crashlog buffers are re-requested by freshly
	 * booted firmware; a firmware-owned or placed buffer is never treated
	 * as a pending buffer request.
	 */
	rtk->crashlog_retained = rtk->crashlog_buffer.size &&
				 (rtk->crashlog_buffer.buffer ||
				  rtk->crashlog_buffer.iomem) &&
				 !rtk->crashlog_inherited &&
				 !rtk->crashlog_placed;
}

/* apple_rtkit_reset_session(), then the mailbox started again. */
static int apple_rtkit_reinit_session(struct apple_rtkit *rtk, bool keep_buffers,
				      bool keep_started)
{
	int ret;

	apple_rtkit_reset_session(rtk, keep_buffers, keep_started);
	ret = apple_mbox_start(rtk->mbox);
	if (!ret)
		ret = apple_mbox_restore(rtk->mbox);
	if (ret)
		apple_rtkit_quiesce_rx(rtk);
	return ret;
}

int apple_rtkit_reinit(struct apple_rtkit *rtk)
{
	return apple_rtkit_reinit_session(rtk, false, false);
}
EXPORT_SYMBOL_GPL(apple_rtkit_reinit);

int apple_rtkit_reinit_retaining_buffers(struct apple_rtkit *rtk)
{
	return apple_rtkit_reinit_session(rtk, true, false);
}
EXPORT_SYMBOL_GPL(apple_rtkit_reinit_retaining_buffers);

int apple_rtkit_reinit_cold_retaining_buffers(struct apple_rtkit *rtk)
{
	int ret;

	apple_rtkit_reset_session(rtk, true, false);
	apple_rtkit_expect_retained_crashlog(rtk);
	ret = apple_mbox_start(rtk->mbox);
	if (!ret)
		ret = apple_mbox_restore(rtk->mbox);
	if (ret)
		apple_rtkit_quiesce_rx(rtk);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_rtkit_reinit_cold_retaining_buffers);

/**
 * apple_rtkit_reinit_retaining_context() - Reset a session whose firmware resumes
 * @rtk: RTKit reference
 *
 * apple_rtkit_reinit() for a co-processor that was idled with its buffers kept
 * (apple_rtkit_detach_retaining_context()) and then lost its power: the firmware
 * resumes from its saved context, so nothing is freed, the endpoints it had
 * started stay marked started and its AP state stays the one it last
 * acknowledged. Only the mailbox and the power handshake start again; the
 * endpoint map is taken again as at a boot. Call it with the co-processor's CPU
 * stopped, then start the CPU and call apple_rtkit_wake_defer_ap().
 *
 * Context: Process context. May sleep.
 * Return: 0, or the error of starting the mailbox, which leaves it detached.
 */
int apple_rtkit_reinit_retaining_context(struct apple_rtkit *rtk)
{
	return apple_rtkit_reinit_session(rtk, true, true);
}
EXPORT_SYMBOL_GPL(apple_rtkit_reinit_retaining_context);

/**
 * apple_rtkit_detach_retaining_context() - Stop receiving from an idled co-processor
 * @rtk: RTKit reference
 *
 * After apple_rtkit_iop_idle(), before the co-processor's CPU is stopped for a
 * power cut it resumes from: stops the mailbox and drains the receive work,
 * with the shared buffers left mapped. Unlike apple_rtkit_mailbox_off() it
 * leaves the mailbox's receive enable as it is.
 * apple_rtkit_reinit_retaining_context() starts the mailbox again.
 *
 * Context: Process context. May sleep.
 */
void apple_rtkit_detach_retaining_context(struct apple_rtkit *rtk)
{
	apple_rtkit_quiesce_rx(rtk);
}
EXPORT_SYMBOL_GPL(apple_rtkit_detach_retaining_context);

/* With @ms 0, the wait is the handshake timeout's. */
static int apple_rtkit_set_ap_power_state_ms(struct apple_rtkit *rtk,
					     unsigned int state, unsigned int ms)
{
	u64 msg;
	int ret;

	reinit_completion(&rtk->ap_pwr_ack_completion);

	msg = FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, state);
	ret = apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_SET_AP_PWR_STATE,
					  msg);
	if (ret)
		return ret;

	ret = apple_rtkit_wait_ms(rtk, &rtk->ap_pwr_ack_completion, ms);
	if (ret)
		return ret;

	if (rtk->ap_power_state != state)
		return -EINVAL;
	return 0;
}

static int apple_rtkit_set_ap_power_state(struct apple_rtkit *rtk,
					  unsigned int state)
{
	return apple_rtkit_set_ap_power_state_ms(rtk, state, 0);
}

/* Ask the IOP for a power state and wait for its acknowledgment; the caller judges the state. */
static int apple_rtkit_send_iop_power_state(struct apple_rtkit *rtk,
					    unsigned int state)
{
	u64 msg;
	int ret;

	reinit_completion(&rtk->iop_pwr_ack_completion);

	msg = FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, state);
	ret = apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE,
					  msg);
	if (ret)
		return ret;

	return apple_rtkit_wait(rtk, &rtk->iop_pwr_ack_completion);
}

static int apple_rtkit_set_iop_power_state(struct apple_rtkit *rtk,
					   unsigned int state)
{
	int ret;

	ret = apple_rtkit_send_iop_power_state(rtk, state);
	if (ret)
		return ret;

	/* PWRGATE acknowledgments identify the state in the low byte. */
	if (state == APPLE_RTKIT_PWR_STATE_PWRGATE)
		return (rtk->iop_power_state & 0xff) == (state & 0xff) ? 0 : -EINVAL;

	if (rtk->iop_power_state != state)
		return -EINVAL;
	return 0;
}

static int apple_rtkit_boot_common(struct apple_rtkit *rtk, bool early_ap_power,
				   void (*before_ap)(void *data), void *data)
{
	int ret;

	if (apple_rtkit_is_running(rtk)) {
		rtk->pwrgate_wake_pending = false;
		return 0;
	}
	if (rtk->crashed)
		return -EINVAL;

	dev_dbg(rtk->dev, "RTKit: waiting for boot to finish\n");
	ret = apple_rtkit_wait(rtk, &rtk->epmap_completion);
	if (ret) {
		dev_err(rtk->dev, "RTKit: endpoint discovery failed: %d\n", ret);
		return ret;
	}
	if (rtk->boot_result)
		return rtk->boot_result;

	/* PMP waits for CoreAnalytics setup before acknowledging IOP power. */
	if (apple_rtkit_needs_coreanalytics(rtk) &&
	    test_bit(APPLE_RTKIT_EP_COREANALYTICS, rtk->endpoints)) {
		ret = apple_rtkit_wait_for_completion(rtk,
						      &rtk->coreanalytics_completion);
		if (ret) {
			dev_err(rtk->dev, "RTKit: CoreAnalytics readiness failed: %d\n", ret);
			return ret;
		}
	}

	/* Some helpers need AP readiness before acknowledging IOP power. */
	if (early_ap_power) {
		ret = apple_rtkit_set_ap_power_state(rtk, APPLE_RTKIT_PWR_STATE_ON);
		if (ret) {
			dev_err(rtk->dev, "RTKit: early AP readiness failed: %d\n", ret);
			return ret;
		}
	}

	dev_dbg(rtk->dev, "RTKit: waiting for IOP power state ACK\n");
	ret = apple_rtkit_wait(rtk, &rtk->iop_pwr_ack_completion);
	if (ret) {
		dev_err(rtk->dev, "RTKit: IOP power acknowledgment failed: %d\n", ret);
		return ret;
	}
	/* A retained wake fails on any IOP state but ON (still 0 otherwise). */
	if (rtk->boot_result)
		return rtk->boot_result;

	if (rtk->ans_wake && (READ_ONCE(rtk->ans_error) ||
			     rtk->iop_power_state != APPLE_RTKIT_PWR_STATE_ON))
		return apple_rtkit_ans_fail(rtk, -EPROTO);

	if (!early_ap_power) {
		if (before_ap)
			before_ap(data);
		ret = apple_rtkit_set_ap_power_state(rtk, APPLE_RTKIT_PWR_STATE_ON);
		if (ret == -ETIME)
			dev_err(rtk->dev, "RTKit: AP power-on timed out: %d\n", ret);
	}

	if (!ret && rtk->pwrgate_wake_pending) {
		if (!apple_rtkit_is_running(rtk))
			return -EINVAL;
		rtk->pwrgate_wake_pending = false;
	}

	return ret;
}

int apple_rtkit_boot(struct apple_rtkit *rtk)
{
	return apple_rtkit_boot_common(rtk, false, NULL, NULL);
}
EXPORT_SYMBOL_GPL(apple_rtkit_boot);

/*
 * apple_rtkit_boot(), with no handshake wait running past @deadline (jiffies):
 * a caller with an overall budget doesn't overrun it by a handshake timeout
 * at every step. Returns -ETIME once the deadline has passed.
 */
int apple_rtkit_boot_by(struct apple_rtkit *rtk, unsigned long deadline)
{
	int ret;

	rtk->handshake_deadline = deadline;
	rtk->handshake_deadline_set = true;
	ret = apple_rtkit_boot(rtk);
	rtk->handshake_deadline_set = false;
	return ret;
}
EXPORT_SYMBOL_GPL(apple_rtkit_boot_by);

int apple_rtkit_boot_with(struct apple_rtkit *rtk, void (*before_ap)(void *data), void *data)
{
	return apple_rtkit_boot_common(rtk, false, before_ap, data);
}
EXPORT_SYMBOL_GPL(apple_rtkit_boot_with);

int apple_rtkit_adopt_running(struct apple_rtkit *rtk)
{
	if (rtk->crashed)
		return -EINVAL;

	apple_rtkit_mark_running(rtk);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_rtkit_adopt_running);

int apple_rtkit_shutdown(struct apple_rtkit *rtk)
{
	int ret;

	/* if OFF is used here the co-processor will not wake up again */
	ret = apple_rtkit_set_ap_power_state(rtk,
					     APPLE_RTKIT_PWR_STATE_QUIESCED);
	if (ret)
		return ret;

	ret = apple_rtkit_set_iop_power_state(rtk, APPLE_RTKIT_PWR_STATE_SLEEP);
	if (ret)
		return ret;

	return apple_rtkit_reinit(rtk);
}
EXPORT_SYMBOL_GPL(apple_rtkit_shutdown);

int apple_rtkit_poweroff(struct apple_rtkit *rtk)
{
	int ret;

	ret = apple_rtkit_set_ap_power_state(rtk, APPLE_RTKIT_PWR_STATE_OFF);
	if (ret)
		return ret;

	ret = apple_rtkit_set_iop_power_state(rtk, APPLE_RTKIT_PWR_STATE_OFF);
	if (ret)
		return ret;

	return apple_rtkit_reinit(rtk);
}
EXPORT_SYMBOL_GPL(apple_rtkit_poweroff);

int apple_rtkit_idle_with(struct apple_rtkit *rtk, void (*after_ap)(void *data), void *data)
{
	int ret;

	/* if OFF is used here the co-processor will not wake up again */
	ret = apple_rtkit_set_ap_power_state(rtk,
					     APPLE_RTKIT_PWR_STATE_IDLE);
	if (ret) {
		dev_err(rtk->dev, "RTKit: AP idle not acknowledged: %d\n", ret);
		return ret;
	}

	if (after_ap)
		after_ap(data);

	ret = apple_rtkit_send_iop_power_state(rtk, APPLE_RTKIT_PWR_STATE_IDLE);
	if (ret) {
		dev_err(rtk->dev, "RTKit: IOP idle not acknowledged: %d\n", ret);
		return ret;
	}
	if (rtk->iop_power_state != APPLE_RTKIT_PWR_STATE_IDLE) {
		dev_dbg(rtk->dev, "RTKit: IOP acknowledged %#x instead of idle\n",
			rtk->iop_power_state);
		return APPLE_RTKIT_IDLE_RETAINED;
	}

	rtk->iop_power_state = APPLE_RTKIT_PWR_STATE_IDLE;
	rtk->ap_power_state = APPLE_RTKIT_PWR_STATE_IDLE;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_rtkit_idle_with);

void apple_rtkit_set_recv_enabled(struct apple_rtkit *rtk, bool enabled)
{
	apple_mbox_set_recv_enabled(rtk->mbox, enabled);
}
EXPORT_SYMBOL_GPL(apple_rtkit_set_recv_enabled);

int apple_rtkit_idle(struct apple_rtkit *rtk)
{
	return apple_rtkit_idle_with(rtk, NULL, NULL);
}
EXPORT_SYMBOL_GPL(apple_rtkit_idle);

int apple_rtkit_pwrgate(struct apple_rtkit *rtk)
{
	int ret;

	ret = apple_rtkit_set_iop_power_state(rtk, APPLE_RTKIT_PWR_STATE_PWRGATE);
	if (!ret)
		rtk->pwrgate_wake_pending = true;

	return ret;
}
EXPORT_SYMBOL_GPL(apple_rtkit_pwrgate);

/* For the firmware 27 sleep: both state ACKs and the firmware's final IDLE_DONE.
 * A failed request has no wire generation; prohibit retry in this lifetime.
 */
static int apple_rtkit_strict_idle_state(struct apple_rtkit *rtk, bool ap)
{
	struct completion *done = ap ? &rtk->ap_pwr_ack_completion :
		&rtk->iop_pwr_ack_completion;
	int ret;

	reinit_completion(done);
	ret = apple_rtkit_management_send(rtk, ap ? APPLE_RTKIT_MGMT_SET_AP_PWR_STATE :
		APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE,
		FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, APPLE_RTKIT_PWR_STATE_IDLE));
	if (ret)
		return ret;
	if (!wait_for_completion_timeout(done, msecs_to_jiffies(250)))
		return -ETIMEDOUT;
	return (ap ? READ_ONCE(rtk->ap_power_state) : READ_ONCE(rtk->iop_power_state)) ==
		APPLE_RTKIT_PWR_STATE_IDLE ? 0 : -EPROTO;
}

int apple_rtkit_idle_strict(struct apple_rtkit *rtk)
{
	return apple_rtkit_idle_strict_with(rtk, NULL, NULL);
}
EXPORT_SYMBOL_GPL(apple_rtkit_idle_strict);

/*
 * As apple_rtkit_idle_strict(), with a step between the AP state's and the IOP state's.
 * A failed step fails the idle: the IOP state is not sent.
 */
int apple_rtkit_idle_strict_with(struct apple_rtkit *rtk, int (*after_ap)(void *data), void *data)
{
	int ret;

	if (rtk->strict_idle_poisoned || rtk->crashed ||
	    rtk->iop_power_state != APPLE_RTKIT_PWR_STATE_ON ||
	    rtk->ap_power_state != APPLE_RTKIT_PWR_STATE_ON)
		return -EUCLEAN;
	reinit_completion(&rtk->strict_idle_done);
	WRITE_ONCE(rtk->strict_idle_waiting, true);
	ret = apple_rtkit_strict_idle_state(rtk, true);
	if (!ret && after_ap)
		ret = after_ap(data);
	if (!ret)
		ret = apple_rtkit_strict_idle_state(rtk, false);
	if (!ret && !wait_for_completion_timeout(&rtk->strict_idle_done,
						 msecs_to_jiffies(250)))
		ret = -ETIMEDOUT;
	WRITE_ONCE(rtk->strict_idle_waiting, false);
	if (!ret && READ_ONCE(rtk->crashed))
		ret = -EIO;
	if (ret)
		rtk->strict_idle_poisoned = true;
	return ret;
}
EXPORT_SYMBOL_GPL(apple_rtkit_idle_strict_with);

int apple_rtkit_warm_restart_strict(struct apple_rtkit *rtk)
{
	if (rtk->strict_idle_poisoned || rtk->crashed ||
	    rtk->iop_power_state != APPLE_RTKIT_PWR_STATE_IDLE ||
	    rtk->ap_power_state != APPLE_RTKIT_PWR_STATE_IDLE) {
		dev_err(rtk->dev, "RTKit: no restart after the sleep: poisoned %d crashed %d IOP state %#x AP state %#x\n",
			rtk->strict_idle_poisoned, rtk->crashed,
			rtk->iop_power_state, rtk->ap_power_state);
		return -EUCLEAN;
	}
	WRITE_ONCE(rtk->strict_retained_buffers, true);
	return apple_rtkit_warm_restart(rtk);
}
EXPORT_SYMBOL_GPL(apple_rtkit_warm_restart_strict);

/*
 * The caller stopped this co-processor's CPU itself in the final step of a sleep that then
 * happened, and has just read its run bit as clear. The firmware boots from its reset vector
 * next, so the power states and the crash flag tracked from messages before that stop say
 * nothing about it.
 */
int apple_rtkit_warm_restart_stopped(struct apple_rtkit *rtk)
{
	dev_warn(rtk->dev, "RTKit: restart of a stopped CPU with stale state: poisoned %d crashed %d IOP state %#x AP state %#x\n",
		 rtk->strict_idle_poisoned, rtk->crashed,
		 rtk->iop_power_state, rtk->ap_power_state);
	rtk->strict_idle_poisoned = false;
	WRITE_ONCE(rtk->strict_retained_buffers, true);
	return apple_rtkit_warm_restart(rtk);
}
EXPORT_SYMBOL_GPL(apple_rtkit_warm_restart_stopped);

void apple_rtkit_mailbox_off(struct apple_rtkit *rtk)
{
	apple_mbox_set_recv_enabled(rtk->mbox, false);
	apple_rtkit_quiesce_rx(rtk);
}
EXPORT_SYMBOL_GPL(apple_rtkit_mailbox_off);

int apple_rtkit_ap_power(struct apple_rtkit *rtk, bool on)
{
	return apple_rtkit_set_ap_power_state(rtk, on ? APPLE_RTKIT_PWR_STATE_ON :
							APPLE_RTKIT_PWR_STATE_IDLE);
}
EXPORT_SYMBOL_GPL(apple_rtkit_ap_power);

int apple_rtkit_ap_power_noirq(struct apple_rtkit *rtk, bool on)
{
	int ret;

	rtk->poll_waits = true;
	ret = apple_rtkit_ap_power(rtk, on);
	rtk->poll_waits = false;

	return ret;
}
EXPORT_SYMBOL_GPL(apple_rtkit_ap_power_noirq);

/**
 * apple_rtkit_ap_power_timeout() - Set the AP power state, with a wait of its own
 * @rtk: RTKit reference
 * @on: ON if true, IDLE if false
 * @ms: how long to wait for the acknowledgment, in milliseconds; with 0, the
 *	handshake timeout, as apple_rtkit_ap_power() waits
 *
 * apple_rtkit_ap_power() with the wait chosen by the caller, for a co-processor
 * idled before a power cut or started again after one.
 *
 * Context: Process context. May sleep.
 * Return: 0 once the co-processor has acknowledged the state asked for, -ETIME
 * if it did not answer in time, -EINVAL if it acknowledged another state, or
 * another negative error from sending the request or from the wait.
 */
int apple_rtkit_ap_power_timeout(struct apple_rtkit *rtk, bool on, unsigned int ms)
{
	unsigned int state = on ? APPLE_RTKIT_PWR_STATE_ON : APPLE_RTKIT_PWR_STATE_IDLE;
	int ret;

	ret = apple_rtkit_set_ap_power_state_ms(rtk, state, ms);
	if (ret == -ETIME)
		dev_warn(rtk->dev, "RTKit: AP power %#x not acknowledged within %u ms, state %#x\n",
			 state, ms ?: rtk->handshake_timeout_ms, rtk->ap_power_state);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_rtkit_ap_power_timeout);

/**
 * apple_rtkit_iop_idle() - Set the IOP power state IDLE alone
 * @rtk: RTKit reference
 *
 * The IOP half of apple_rtkit_idle(), as macOS sends it after the AP's to a
 * co-processor it is about to stop with its context kept.
 *
 * Context: Process context. May sleep.
 * Return: 0 once the co-processor has acknowledged IDLE, -ETIME if it did not
 * answer within the handshake timeout, -EINVAL if it acknowledged another
 * state, or another negative error from sending the request or from the wait.
 */
int apple_rtkit_iop_idle(struct apple_rtkit *rtk)
{
	return apple_rtkit_set_iop_power_state(rtk, APPLE_RTKIT_PWR_STATE_IDLE);
}
EXPORT_SYMBOL_GPL(apple_rtkit_iop_idle);

/* Power is back, the CPU is stopped, and poweroff() discarded the old session. */
int apple_rtkit_cold_restart(struct apple_rtkit *rtk, int (*start)(void *), void *ctx)
{
	int ret;

	/* A fresh boot: no warm or port-only restart may answer its endpoint map. */
	apple_rtkit_reset_session(rtk, false, false);
	rtk->warm_restart = false;
	rtk->port_only = false;
	rtk->warm_last_mask = U32_MAX;
	/* The mailbox registers may only be clocked once @start has run. */
	ret = start(ctx);
	if (!ret)
		ret = apple_mbox_start(rtk->mbox);
	if (ret) {
		apple_rtkit_quiesce_rx(rtk);
		return ret;
	}
	apple_mbox_set_recv_enabled(rtk->mbox, true);
	return apple_rtkit_boot(rtk);
}
EXPORT_SYMBOL_GPL(apple_rtkit_cold_restart);

int apple_rtkit_quiesce(struct apple_rtkit *rtk)
{
	int ret;

	ret = apple_rtkit_set_ap_power_state(rtk,
					     APPLE_RTKIT_PWR_STATE_QUIESCED);
	if (ret)
		return ret;

	ret = apple_rtkit_set_iop_power_state(rtk,
					      APPLE_RTKIT_PWR_STATE_QUIESCED);
	if (ret)
		return ret;

	ret = apple_rtkit_reinit(rtk);
	if (ret)
		return ret;

	rtk->iop_power_state = APPLE_RTKIT_PWR_STATE_QUIESCED;
	rtk->ap_power_state = APPLE_RTKIT_PWR_STATE_QUIESCED;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_rtkit_quiesce);

static int apple_rtkit_wake_common(struct apple_rtkit *rtk, bool early_ap_power,
				   bool reinit_iop_ack)
{
	u64 msg;
	int ret;

	if (apple_rtkit_is_running(rtk))
		return -EINVAL;

	if (reinit_iop_ack)
		reinit_completion(&rtk->iop_pwr_ack_completion);

	/*
	 * Use open-coded apple_rtkit_set_iop_power_state since apple_rtkit_boot
	 * will wait for the completion anyway.
	 */
	msg = FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, APPLE_RTKIT_PWR_STATE_INIT);
	ret = apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE,
					  msg);
	if (ret)
		return ret;

	return apple_rtkit_boot_common(rtk, early_ap_power, NULL, NULL);
}

int apple_rtkit_wake(struct apple_rtkit *rtk)
{
	return apple_rtkit_wake_common(rtk, false, true);
}
EXPORT_SYMBOL_GPL(apple_rtkit_wake);

/* Wait up to @ms for @c, polling the mailbox where waits poll it: true once it is done. */
static int apple_rtkit_done_within(struct apple_rtkit *rtk, struct completion *c,
				   unsigned int ms)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(ms);
	long t;

	do {
		if ((rtk->sync_syslog_ack || rtk->poll_waits) && apple_rtkit_poll(rtk) < 0)
			break;
		t = apple_rtkit_wait_timeout(rtk, c, msecs_to_jiffies(1));
		if (t < 0)
			return t;
		if (t > 0)
			return 1;
	} while (time_before(jiffies, deadline));

	return try_wait_for_completion(c);
}

/*
 * Some firmware reports in by itself once its CPU runs and then acknowledges
 * IOP power on by itself, answering no request for it after that; other
 * firmware waits to be asked. Give the firmware up to @self_ack_ms to report in
 * (its endpoint map, and CoreAnalytics where the ops need it) and again to
 * acknowledge IOP power on; ask for IOP power as apple_rtkit_wake() does if it
 * does neither.
 */
int apple_rtkit_boot_or_wake(struct apple_rtkit *rtk, unsigned int self_ack_ms)
{
	int ret;

	if (apple_rtkit_is_running(rtk))
		return -EINVAL;
	if (rtk->crashed)
		return -EINVAL;

	ret = apple_rtkit_done_within(rtk, &rtk->epmap_completion, self_ack_ms);
	if (ret < 0)
		return ret;
	if (!ret || rtk->boot_result)
		return apple_rtkit_wake(rtk);
	if (apple_rtkit_needs_coreanalytics(rtk) &&
	    test_bit(APPLE_RTKIT_EP_COREANALYTICS, rtk->endpoints)) {
		ret = apple_rtkit_wait_for_completion(rtk, &rtk->coreanalytics_completion);
		if (ret) {
			dev_err(rtk->dev, "RTKit: CoreAnalytics readiness failed: %d\n", ret);
			return ret;
		}
	}

	ret = apple_rtkit_done_within(rtk, &rtk->iop_pwr_ack_completion, self_ack_ms);
	if (ret < 0)
		return ret;
	if (READ_ONCE(rtk->iop_power_state) == APPLE_RTKIT_PWR_STATE_ON) {
		dev_dbg(rtk->dev, "RTKit: the IOP acknowledged power on by itself\n");
		return apple_rtkit_boot(rtk);
	}
	/*
	 * When !ret, iop_pwr_ack_completion was not signaled; keep it intact so
	 * a late self-ACK arriving before SET_IOP_PWR_STATE is not lost.
	 */
	return apple_rtkit_wake_common(rtk, false, ret != 0);
}
EXPORT_SYMBOL_GPL(apple_rtkit_boot_or_wake);

int apple_rtkit_wake_early_ap(struct apple_rtkit *rtk)
{
	return apple_rtkit_wake_common(rtk, true, true);
}
EXPORT_SYMBOL_GPL(apple_rtkit_wake_early_ap);

/**
 * apple_rtkit_wake_defer_ap() - Wake a co-processor that resumes, AP state left to the caller
 * @rtk: RTKit reference
 *
 * After apple_rtkit_reinit_retaining_context() and the co-processor's CPU
 * started again: INIT, then the endpoint map and the IOP's acknowledgment, as
 * apple_rtkit_wake() does, but no AP power message. The caller then starts the
 * endpoints again with apple_rtkit_restart_started_eps() and, if the AP state
 * was set IDLE before the power cut, sets it ON with
 * apple_rtkit_ap_power_timeout(). The AP state is the one the firmware last
 * acknowledged, so apple_rtkit_is_running() turns true only once both states
 * have been acknowledged ON.
 *
 * Context: Process context. May sleep.
 * Return: 0 once the IOP has acknowledged ON; -EINVAL if the session is already
 * running or has crashed, as for apple_rtkit_wake(); -EIO if the co-processor
 * crashed during the wake; -EPROTO if it acknowledged another IOP state; the
 * endpoint map's error; or another negative error from sending the request or
 * from a wait.
 */
int apple_rtkit_wake_defer_ap(struct apple_rtkit *rtk)
{
	u64 msg;
	int ret;

	if (apple_rtkit_is_running(rtk))
		return -EINVAL;
	if (rtk->crashed)
		return -EINVAL;

	reinit_completion(&rtk->iop_pwr_ack_completion);
	msg = FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, APPLE_RTKIT_PWR_STATE_INIT);
	ret = apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE, msg);
	if (ret)
		return ret;

	ret = apple_rtkit_wait(rtk, &rtk->epmap_completion);
	if (ret) {
		dev_err(rtk->dev, "RTKit: endpoint discovery failed: %d\n", ret);
		return ret;
	}
	if (rtk->boot_result)
		return rtk->boot_result;

	ret = apple_rtkit_wait(rtk, &rtk->iop_pwr_ack_completion);
	if (ret) {
		dev_err(rtk->dev, "RTKit: IOP power acknowledgment failed: %d\n", ret);
		return ret;
	}
	if (rtk->boot_result)
		return rtk->boot_result;
	if (rtk->crashed)
		return -EIO;
	if (rtk->iop_power_state != APPLE_RTKIT_PWR_STATE_ON) {
		dev_err(rtk->dev, "RTKit: IOP acknowledged power state %#x, not ON\n",
			rtk->iop_power_state);
		return -EPROTO;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(apple_rtkit_wake_defer_ap);

/**
 * apple_rtkit_restart_started_eps() - Start again the endpoints started before an idle
 * @rtk: RTKit reference
 *
 * After apple_rtkit_wake_defer_ap(): STARTEP, in ascending order, for every app
 * endpoint that was started before the co-processor was idled, before its AP
 * state is set ON, as macOS does. The IOP must have acknowledged ON; the AP
 * state may still be IDLE.
 *
 * Context: Process context. May sleep.
 * Return: 0 once every one was sent; -EIO if the co-processor has crashed;
 * -EINVAL if its IOP state is not ON or its endpoint map no longer lists one of
 * them; or the error of sending a request. Stops at the first error.
 */
int apple_rtkit_restart_started_eps(struct apple_rtkit *rtk)
{
	DECLARE_BITMAP(eps, APPLE_RTKIT_MAX_ENDPOINTS);
	unsigned int ep;
	int ret;

	if (rtk->crashed)
		return -EIO;
	if (rtk->iop_power_state != APPLE_RTKIT_PWR_STATE_ON)
		return -EINVAL;

	bitmap_copy(eps, rtk->started, APPLE_RTKIT_MAX_ENDPOINTS);
	ep = APPLE_RTKIT_APP_ENDPOINT_START;
	for_each_set_bit_from(ep, eps, APPLE_RTKIT_MAX_ENDPOINTS) {
		ret = test_bit(ep, rtk->endpoints) ? apple_rtkit_send_start_ep(rtk, ep) : -EINVAL;
		if (ret) {
			dev_err(rtk->dev, "RTKit: restarting endpoint 0x%02x failed: %d\n",
				ep, ret);
			return ret;
		}
	}
	return 0;
}
EXPORT_SYMBOL_GPL(apple_rtkit_restart_started_eps);

static int apple_rtkit_sleep_idle(struct apple_rtkit *rtk, void __iomem *cpu_control)
{
	u32 status;
	int ret;

	ret = apple_rtkit_idle(rtk);
	if (ret)
		return ret;

	ret = readl_poll_timeout(cpu_control + APPLE_ASC_CPU_STATUS, status,
				 (status & APPLE_ASC_CPU_STATUS_DOWN) == APPLE_ASC_CPU_STATUS_DOWN,
				 100, 5000);
	/* Both idles took, so it doesn't run on: stop it as if the status had shown it. */
	if (ret)
		dev_warn(rtk->dev, "RTKit: idle, but not stopped: status %#x\n", status);

	return 0;
}

/* The polled idle's mailbox access, which the tests replace with a model. */
static bool apple_rtkit_polled_ready(struct apple_rtkit *rtk)
{
#if IS_ENABLED(CONFIG_APPLE_RTKIT_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(apple_rtkit_polled_ready, rtk);
#endif
	return apple_mbox_send_ready(rtk->mbox);
}

static int apple_rtkit_polled_tx(struct apple_rtkit *rtk, struct apple_mbox_msg msg)
{
#if IS_ENABLED(CONFIG_APPLE_RTKIT_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(apple_rtkit_polled_tx, rtk, msg);
#endif
	return apple_mbox_send(rtk->mbox, msg, true);
}

static void apple_rtkit_polled_poll(struct apple_rtkit *rtk)
{
#if IS_ENABLED(CONFIG_APPLE_RTKIT_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(apple_rtkit_polled_poll, rtk);
#endif
	apple_mbox_poll(rtk->mbox);
}

static void apple_rtkit_polled_lost(struct apple_rtkit *rtk, struct apple_mbox_msg msg, int err)
{
	if (!READ_ONCE(rtk->polled_echo_err))
		dev_err(rtk->dev, "RTKit: echo of ep %#x %#llx lost while idling: %d\n",
			msg.msg1, msg.msg0, err);
	WRITE_ONCE(rtk->polled_echo_err, err);
}

/*
 * An echo owed while idling: sent now if the send FIFO has room and none is
 * queued before it, else queued for the polled wait. Never waits, so the
 * receive FIFO keeps draining while the co-processor's is full. Called with
 * rx_lock held, as the receive interrupt may still be live and queue its own.
 */
static void apple_rtkit_polled_echo(struct apple_rtkit *rtk, struct apple_mbox_msg msg)
{
	int ret;

	lockdep_assert_held(&rtk->mbox->rx_lock);
	if (kfifo_is_empty(&rtk->polled_echoes) && apple_rtkit_polled_ready(rtk)) {
		ret = apple_rtkit_polled_tx(rtk, msg);
		if (ret)
			apple_rtkit_polled_lost(rtk, msg, ret);
	} else if (!kfifo_put(&rtk->polled_echoes, msg)) {
		apple_rtkit_polled_lost(rtk, msg, -ENOSPC);
	}
}

/*
 * One step of a polled wait: what has come in is handled, then the queued
 * echoes are sent, oldest first, while the send FIFO has room.
 * Return: 0 with none owed, -EBUSY with some still queued, or the error that
 * lost one.
 */
static int apple_rtkit_polled_step(struct apple_rtkit *rtk)
{
	struct apple_mbox_msg msg;
	unsigned long flags;
	int ret, busy = 0;

	apple_rtkit_polled_poll(rtk);
	/* The receive interrupt may be live, queueing under rx_lock. */
	spin_lock_irqsave(&rtk->mbox->rx_lock, flags);
	while (!READ_ONCE(rtk->polled_echo_err) && kfifo_peek(&rtk->polled_echoes, &msg)) {
		if (!apple_rtkit_polled_ready(rtk)) {
			busy = -EBUSY;
			break;
		}
		ret = apple_rtkit_polled_tx(rtk, msg);
		kfifo_skip(&rtk->polled_echoes);
		if (ret)
			apple_rtkit_polled_lost(rtk, msg, ret);
	}
	spin_unlock_irqrestore(&rtk->mbox->rx_lock, flags);

	return READ_ONCE(rtk->polled_echo_err) ?: busy;
}

/*
 * Echoes still owed as normal receive returns, from the window after the last
 * wait or a wait that gave up, go to the acknowledgment work rather than being
 * dropped: the firmware may still be running.
 */
static void apple_rtkit_polled_handoff_locked(struct apple_rtkit *rtk)
{
	struct apple_mbox_msg msg;
	bool queued = false;

	lockdep_assert_held(&rtk->mbox->rx_lock);
	while (kfifo_get(&rtk->polled_echoes, &msg)) {
		if (kfifo_put(&rtk->sync_ack_fifo, msg))
			queued = true;
		else
			apple_rtkit_polled_lost(rtk, msg, -ENOSPC);
	}
	if (queued)
		apple_rtkit_saved_queue(rtk, system_highpri_wq, &rtk->sync_ack_work);
}

/*
 * Room to send a request, once the queued echoes have gone, draining the
 * receive FIFO meanwhile: a co-processor blocked on a full receive FIFO stops
 * reading its own. Busy-waits up to 200 ms.
 */
static int apple_rtkit_polled_room(struct apple_rtkit *rtk)
{
	int i, ret;

	for (i = 0; ; i++) {
		ret = READ_ONCE(rtk->polled_echo_err);
		if (ret)
			return ret;
		if (kfifo_is_empty(&rtk->polled_echoes) && apple_rtkit_polled_ready(rtk))
			return 0;
		if (i == APPLE_RTKIT_POLLED_LOOPS)
			return -ETIMEDOUT;
		udelay(APPLE_RTKIT_POLLED_STEP_US);
		apple_rtkit_polled_step(rtk);
	}
}

/*
 * Only what an idle needs: the state acks, notifications answered as they come, and OSLOG
 * counters echoed, without which the firmware takes no AP power notice.
 */
static void apple_rtkit_polled_rx(struct apple_mbox *mbox, struct apple_mbox_msg msg, void *cookie)
{
	struct apple_rtkit *rtk = cookie;
	u8 ep = msg.msg1;
	bool matched = rtk->polled_mask && ep == rtk->polled_ep &&
		       (msg.msg0 & rtk->polled_mask) == rtk->polled_want;

	rtk->polled_seen++;
	rtk->polled_last = msg;
	if (apple_rtkit_oslog_owed_msg(rtk, ep, msg.msg0)) {
		apple_rtkit_polled_echo(rtk, msg);
	} else if (ep == APPLE_RTKIT_EP_MGMT) {
		u8 type = FIELD_GET(APPLE_RTKIT_MGMT_TYPE, msg.msg0);
		unsigned int state = FIELD_GET(APPLE_RTKIT_MGMT_PWR_STATE, msg.msg0);

		if (type == APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE_ACK)
			rtk->iop_power_state = state;
		else if (type == APPLE_RTKIT_MGMT_SET_AP_PWR_STATE_ACK)
			rtk->ap_power_state = state;
	} else if (apple_rtkit_notification_msg(ep, msg.msg0)) {
		apple_rtkit_polled_echo(rtk, msg);
	}
	if (!matched)
		return;
	/* After the state it acknowledges: pairs with the acquire in apple_rtkit_polled_state(). */
	smp_store_release(&rtk->polled_matched, true);
}

/*
 * With @ack the caller has armed polled_matched for the acknowledgment of this
 * request: that is waited for, not a state that may read IDLE from before it,
 * and a send that failed is returned, as for ANS.
 */
static int apple_rtkit_polled_state(struct apple_rtkit *rtk, u8 type, unsigned int *state,
				    unsigned int *us, bool ack)
{
	struct apple_mbox_msg msg = {
		.msg0 = FIELD_PREP(APPLE_RTKIT_MGMT_TYPE, type) |
			FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, APPLE_RTKIT_PWR_STATE_IDLE),
		.msg1 = APPLE_RTKIT_EP_MGMT,
	};
	int i, ret;

	ret = apple_rtkit_polled_room(rtk);
	if (ret)
		return ret;
	/* An acknowledgment drained while waiting for room was not of this request. */
	if (ack)
		WRITE_ONCE(rtk->polled_matched, false);
	if (ack || READ_ONCE(rtk->ans_hold)) {
		ret = apple_rtkit_polled_tx(rtk, msg);
		if (ret)
			return ret;
	} else {
		apple_rtkit_polled_tx(rtk, msg);
	}

	/* Done once acknowledged with no echo still owed. */
	for (i = 0; i < APPLE_RTKIT_POLLED_LOOPS; i++) {
		ret = apple_rtkit_polled_step(rtk);
		if (ret && ret != -EBUSY)
			return ret;
		/* Pairs with the release in apple_rtkit_polled_rx(), which stores *state first. */
		if (!ret && ack && smp_load_acquire(&rtk->polled_matched))
			return READ_ONCE(*state) == APPLE_RTKIT_PWR_STATE_IDLE ? 0 : -EINVAL;
		if (!ret && !ack && READ_ONCE(*state) == APPLE_RTKIT_PWR_STATE_IDLE)
			return 0;
		udelay(APPLE_RTKIT_POLLED_STEP_US);
		*us += APPLE_RTKIT_POLLED_STEP_US;
	}

	return -ETIMEDOUT;
}

void apple_rtkit_polled_begin(struct apple_rtkit *rtk)
{
	unsigned long flags;
	u64 owed;

	/*
	 * Under rx_lock, with the polled callback, which a live receive interrupt
	 * may run at once: the queue's only producers hold it. The last end
	 * handed its echoes on.
	 */
	spin_lock_irqsave(&rtk->mbox->rx_lock, flags);
	kfifo_reset(&rtk->polled_echoes);
	WRITE_ONCE(rtk->polled_echo_err, 0);
	apple_rtkit_set_rx_locked(rtk, apple_rtkit_polled_rx);
	/* A counter left for the receive work, which can't run now, is older than what waits. */
	owed = xchg(&rtk->oslog_owed, 0);
	if (owed) {
		struct apple_mbox_msg echo = { .msg0 = owed, .msg1 = APPLE_RTKIT_EP_OSLOG };

		apple_rtkit_polled_echo(rtk, echo);
	}
	spin_unlock_irqrestore(&rtk->mbox->rx_lock, flags);

	/* Then what's already waiting is answered, or the firmware may not go idle. */
	apple_rtkit_polled_poll(rtk);
	rtk->polled_seen = 0;
}
EXPORT_SYMBOL_GPL(apple_rtkit_polled_begin);

void apple_rtkit_polled_end(struct apple_rtkit *rtk)
{
	unsigned long flags;

	rtk->polled_mask = 0;
	spin_lock_irqsave(&rtk->mbox->rx_lock, flags);
	apple_rtkit_set_rx_locked(rtk, apple_rtkit_rx);
	apple_rtkit_polled_handoff_locked(rtk);
	spin_unlock_irqrestore(&rtk->mbox->rx_lock, flags);
}
EXPORT_SYMBOL_GPL(apple_rtkit_polled_end);

int apple_rtkit_polled_send(struct apple_rtkit *rtk, u8 ep, u64 msg)
{
	int ret;

	/* The atomic sender waits for TX space without servicing the receive FIFO. */
	ret = apple_rtkit_polled_room(rtk);
	if (ret)
		return ret;

	return apple_rtkit_send_message(rtk, ep, msg, NULL, true);
}
EXPORT_SYMBOL_GPL(apple_rtkit_polled_send);

int apple_rtkit_polled_exchange(struct apple_rtkit *rtk, u8 ep, u64 msg, u64 mask, u64 want)
{
	struct apple_mbox_msg m = { .msg0 = msg, .msg1 = ep };
	int i, ret;

	rtk->polled_ep = ep;
	rtk->polled_want = want;
	rtk->polled_matched = false;
	rtk->polled_mask = mask;
	ret = apple_rtkit_polled_room(rtk);
	if (ret == -ETIMEDOUT)
		return -EIO;
	if (ret)
		return ret;
	WRITE_ONCE(rtk->polled_matched, false);
	if (apple_rtkit_polled_tx(rtk, m))
		return -EIO;
	for (i = 0; i < APPLE_RTKIT_POLLED_LOOPS; i++) {
		ret = apple_rtkit_polled_step(rtk);
		if (ret && ret != -EBUSY)
			return ret;
		if (!ret && READ_ONCE(rtk->polled_matched))
			return 0;
		udelay(APPLE_RTKIT_POLLED_STEP_US);
	}

	return -ETIMEDOUT;
}
EXPORT_SYMBOL_GPL(apple_rtkit_polled_exchange);

int apple_rtkit_polled_ap_idle(struct apple_rtkit *rtk, unsigned int *us)
{
	*us = 0;

	return apple_rtkit_polled_state(rtk, APPLE_RTKIT_MGMT_SET_AP_PWR_STATE,
					&rtk->ap_power_state, us, false);
}
EXPORT_SYMBOL_GPL(apple_rtkit_polled_ap_idle);

/**
 * apple_rtkit_polled_iop_idle() - Set the IOP power state IDLE with interrupts off
 * @rtk: RTKit reference
 * @us: the microseconds spent waiting are added to it. It is not zeroed, so after
 *	apple_rtkit_polled_ap_idle() it holds the time of both.
 *
 * Between apple_rtkit_polled_begin() and apple_rtkit_polled_end(), after
 * apple_rtkit_polled_ap_idle(): sends IOP IDLE and polls the mailbox for the
 * co-processor's acknowledgment of this request. An IOP state that already
 * reads IDLE does not count. The caller checks its CPU's state itself
 * afterwards.
 *
 * Context: Interrupts off, one CPU, as for apple_rtkit_polled_begin(). Does not
 * sleep; busy-waits up to 200 ms for room to send and up to 200 ms for the
 * acknowledgment.
 * Return: 0 once the co-processor has acknowledged IDLE, -EINVAL if it
 * acknowledged another state, -ETIMEDOUT if no acknowledgment came or an echo
 * was still owed, -ENOSPC if an owed echo did not fit the queue, or the error
 * of sending the request or an echo.
 */
int apple_rtkit_polled_iop_idle(struct apple_rtkit *rtk, unsigned int *us)
{
	int ret;

	/* The receive IRQ stays live through the noirq phase: only interrupts off keep it out. */
	WARN_ON_ONCE(!irqs_disabled());
	rtk->polled_ep = APPLE_RTKIT_EP_MGMT;
	rtk->polled_want = FIELD_PREP(APPLE_RTKIT_MGMT_TYPE,
				      APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE_ACK);
	rtk->polled_matched = false;
	rtk->polled_mask = APPLE_RTKIT_MGMT_TYPE;
	ret = apple_rtkit_polled_state(rtk, APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE,
				       &rtk->iop_power_state, us, true);
	rtk->polled_mask = 0;

	return ret;
}
EXPORT_SYMBOL_GPL(apple_rtkit_polled_iop_idle);

int apple_rtkit_sleep_idle_polled(struct apple_rtkit *rtk, void __iomem *cpu_control,
				  unsigned int *us)
{
	u32 status;
	int ret;

	*us = 0;
	apple_rtkit_polled_begin(rtk);
	ret = apple_rtkit_polled_state(rtk, APPLE_RTKIT_MGMT_SET_AP_PWR_STATE,
				       &rtk->ap_power_state, us, false);
	if (ret)
		dev_err(rtk->dev, "RTKit: AP IDLE not echoed (%d, AP %u): %u received, last ep %#x %#llx\n",
			ret, rtk->ap_power_state, rtk->polled_seen, rtk->polled_last.msg1,
			rtk->polled_last.msg0);
	if (!ret) {
		ret = apple_rtkit_polled_state(rtk, APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE,
					       &rtk->iop_power_state, us, false);
		if (ret)
			dev_err(rtk->dev, "RTKit: IOP IDLE not acked (%d, IOP %u): %u received, last ep %#x %#llx\n",
				ret, rtk->iop_power_state, rtk->polled_seen, rtk->polled_last.msg1,
				rtk->polled_last.msg0);
	}
	if (!ret && READ_ONCE(rtk->ans_hold)) {
		int i;

		/* The mailbox's idle status reads 0x6e before RUN is cleared.
		 * Its bits' meanings aren't known.
		 * This is never used to free DMA or claim reversible idle.
		 */
		for (i = 0; i < 500; i++) {
			ret = apple_mbox_ans_idle_status(rtk->mbox, &status);
			if (ret || status == 0x6e)
				break;
			udelay(10);
		}
		if (!ret && status != 0x6e)
			ret = -ETIMEDOUT;
	} else if (!ret && !apple_mbox_ans_idle_status(rtk->mbox, &status)) {
		int i;

		/*
		 * M5 ASC mailboxes: the idle state shows in the mailbox's +0x0 idle status, 0x6e, not
		 * in CPU_STATUS, which the PMP's does not report DOWN in.
		 */
		for (i = 0; i < 500 && status != 0x6e; i++) {
			udelay(10);
			apple_mbox_ans_idle_status(rtk->mbox, &status);
		}
		if (status != 0x6e) {
			dev_err(rtk->dev, "RTKit: idle status %#x after the idle pair\n", status);
			ret = -ETIMEDOUT;
		}
	} else if (!ret && cpu_control) {
		ret = readl_poll_timeout_atomic(cpu_control + APPLE_ASC_CPU_STATUS, status,
						(status & APPLE_ASC_CPU_STATUS_DOWN) ==
						APPLE_ASC_CPU_STATUS_DOWN,
						APPLE_RTKIT_POLLED_STEP_US, 5000);
	}

	apple_rtkit_polled_end(rtk);

	return ret;
}
EXPORT_SYMBOL_GPL(apple_rtkit_sleep_idle_polled);

/*
 * For a co-processor that stays up: its client may still be owed a reply or an event on
 * its own endpoints. Those go the usual way, to recv_message_early and, if it leaves
 * them, to the receive work, which runs again after the wake.
 */
static void apple_rtkit_ap_polled_rx(struct apple_mbox *mbox, struct apple_mbox_msg msg,
				     void *cookie)
{
	if (msg.msg1 >= APPLE_RTKIT_APP_ENDPOINT_START)
		apple_rtkit_rx(mbox, msg, cookie);
	else
		apple_rtkit_polled_rx(mbox, msg, cookie);
}

int apple_rtkit_ap_idle_polled(struct apple_rtkit *rtk, unsigned int *us)
{
	unsigned long flags;
	int ret;

	apple_rtkit_polled_begin(rtk);

	/* The client's own endpoints keep their usual path while the idle is polled for. */
	spin_lock_irqsave(&rtk->mbox->rx_lock, flags);
	rtk->mbox->rx = apple_rtkit_ap_polled_rx;
	spin_unlock_irqrestore(&rtk->mbox->rx_lock, flags);

	ret = apple_rtkit_polled_ap_idle(rtk, us);

	apple_rtkit_polled_end(rtk);

	return ret;
}
EXPORT_SYMBOL_GPL(apple_rtkit_ap_idle_polled);

void apple_rtkit_mailbox_recv_off(struct apple_rtkit *rtk)
{
	apple_mbox_set_recv_enabled(rtk->mbox, false);
}
EXPORT_SYMBOL_GPL(apple_rtkit_mailbox_recv_off);

u32 apple_rtkit_mailbox_status(struct apple_rtkit *rtk)
{
	return apple_mbox_read_status(rtk->mbox);
}
EXPORT_SYMBOL_GPL(apple_rtkit_mailbox_status);

int apple_rtkit_sleep_stop(struct apple_rtkit *rtk, void __iomem *cpu_control)
{
	int ret;

	ret = apple_rtkit_sleep_idle(rtk, cpu_control);
	if (ret)
		return ret;

	apple_rtkit_mailbox_off(rtk);

	/* Twice, each time from what it reads back. */
	writel(readl(cpu_control) & ~APPLE_ASC_CPU_CONTROL_RUN, cpu_control);
	writel(readl(cpu_control) & ~APPLE_ASC_CPU_CONTROL_RUN, cpu_control);

	return 0;
}
EXPORT_SYMBOL_GPL(apple_rtkit_sleep_stop);

int apple_rtkit_sleep_return(struct apple_rtkit *rtk, void __iomem *cpu_control)
{
	int ret;

	/*
	 * No real sleep: a firmware that idled doesn't come back from that with its power kept,
	 * and stays down until the next sleep restarts it. One whose idle failed still runs.
	 */
	if (!pm_resume_via_firmware()) {
		if (apple_rtkit_private(rtk)->rx_held)
			apple_rtkit_resume_rx(rtk);
		if ((cpu_control && !(readl(cpu_control) & APPLE_ASC_CPU_CONTROL_RUN)) ||
		    (rtk->iop_power_state & 0xff) != APPLE_RTKIT_PWR_STATE_ON)
			return -EAGAIN;
		/* Its AP idle took and its IOP idle didn't: endpoints stay shut until AP on. */
		if ((rtk->ap_power_state & 0xff) != APPLE_RTKIT_PWR_STATE_ON)
			return apple_rtkit_ap_power(rtk, true);
		return 0;
	}

	ret = apple_rtkit_warm_restart(rtk);
	if (apple_rtkit_private(rtk)->rx_held)
		apple_rtkit_resume_rx(rtk);
	if (ret)
		return ret;
	/* apple_mbox_start() skips a started mailbox: write the enables a sleep may have reset. */
	ret = apple_rtkit_mbox_restore(rtk);
	if (ret)
		return ret;

	if (cpu_control) {
		u32 ctl = readl(cpu_control);

		if (!(ctl & APPLE_ASC_CPU_CONTROL_RUN)) {
			dev_info(rtk->dev, "RTKit: sleep return: ASC control %#x, setting RUN\n",
				 ctl);
			writel(ctl | APPLE_ASC_CPU_CONTROL_RUN, cpu_control);
		}
	}

	return apple_rtkit_boot(rtk);
}
EXPORT_SYMBOL_GPL(apple_rtkit_sleep_return);

int apple_rtkit_sleep_return_with_init(struct apple_rtkit *rtk, void __iomem *cpu_control)
{
	int ret, ap_ret;
	u64 msg;

	ret = apple_rtkit_prepare_restart(rtk, true);
	if (ret)
		return ret;
	ret = apple_rtkit_mbox_restore(rtk);
	if (ret)
		return ret;

	writel(readl(cpu_control) | APPLE_ASC_CPU_CONTROL_RUN, cpu_control);
	msg = FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, APPLE_RTKIT_PWR_STATE_INIT);
	ret = apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE, msg);
	if (ret)
		return ret;

	ret = apple_rtkit_wait(rtk, &rtk->epmap_completion);
	if (ret)
		return ret;
	if (rtk->boot_result)
		return rtk->boot_result;
	ret = apple_rtkit_wait(rtk, &rtk->iop_pwr_ack_completion);
	if (ret)
		return ret;
	if ((rtk->iop_power_state & 0xff) != APPLE_RTKIT_PWR_STATE_ON)
		return -EPROTO;

	/* The AP's state goes on even if an endpoint didn't start: the first error is returned. */
	ret = apple_rtkit_restart_app_endpoints(rtk);
	ap_ret = apple_rtkit_set_ap_power_state(rtk, APPLE_RTKIT_PWR_STATE_ON);
	return ret ?: ap_ret;
}
EXPORT_SYMBOL_GPL(apple_rtkit_sleep_return_with_init);

int apple_rtkit_sleep_return_held(struct apple_rtkit *rtk)
{
	int ret;

	ret = apple_rtkit_warm_restart(rtk);
	apple_rtkit_resume_rx(rtk);
	if (ret)
		return ret;

	return apple_rtkit_boot(rtk);
}
EXPORT_SYMBOL_GPL(apple_rtkit_sleep_return_held);

int apple_rtkit_power_cycled_return(struct apple_rtkit *rtk, void __iomem *cpu_control)
{
	int ret = apple_rtkit_warm_restart(rtk);

	if (ret)
		return ret;
	writel(readl(cpu_control) | APPLE_ASC_CPU_CONTROL_RUN, cpu_control);

	return apple_rtkit_boot(rtk);
}
EXPORT_SYMBOL_GPL(apple_rtkit_power_cycled_return);

int apple_rtkit_power_cycled_return_start(struct apple_rtkit *rtk, void __iomem *cpu_control)
{
	int ret = apple_rtkit_warm_restart(rtk);

	if (ret)
		return ret;
	if (READ_ONCE(rtk->ans_hold) && READ_ONCE(rtk->ans_error))
		return READ_ONCE(rtk->ans_error);

	writel(readl(cpu_control) | APPLE_ASC_CPU_CONTROL_RUN, cpu_control);

	return 0;
}
EXPORT_SYMBOL_GPL(apple_rtkit_power_cycled_return_start);

void apple_rtkit_set_oslog_echo(struct apple_rtkit *rtk, bool echo)
{
	rtk->oslog_echo = echo;
	dev_dbg(rtk->dev, "RTKit: OSLOG counters %s\n", echo ? "echoed" : "dropped");
}
EXPORT_SYMBOL_GPL(apple_rtkit_set_oslog_echo);

int apple_rtkit_sleep_return_start(struct apple_rtkit *rtk, void __iomem *cpu_control)
{
	int ret;

	if (!pm_resume_via_firmware())
		return -EOPNOTSUPP;

	ret = apple_rtkit_warm_restart(rtk);
	if (ret)
		return ret;
	if (READ_ONCE(rtk->ans_hold) && READ_ONCE(rtk->ans_error))
		return READ_ONCE(rtk->ans_error);

	writel(readl(cpu_control) | APPLE_ASC_CPU_CONTROL_RUN, cpu_control);

	return 0;
}
EXPORT_SYMBOL_GPL(apple_rtkit_sleep_return_start);

int apple_rtkit_ans_check(struct apple_rtkit *rtk)
{
	if (!READ_ONCE(rtk->ans_hold) || READ_ONCE(rtk->ans_error) ||
	    READ_ONCE(rtk->shutting_down) || !apple_rtkit_is_running(rtk))
		return -EIO;
	if (READ_ONCE(rtk->ans_wake) &&
	    (READ_ONCE(rtk->iop_power_state) != APPLE_RTKIT_PWR_STATE_ON ||
	     READ_ONCE(rtk->ap_power_state) != APPLE_RTKIT_PWR_STATE_ON))
		return -EPROTO;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_rtkit_ans_check);

int apple_rtkit_ans_prepare(struct apple_rtkit *rtk)
{
	if (READ_ONCE(rtk->ans_hold) || !apple_rtkit_is_running(rtk))
		return -EBUSY;
	WRITE_ONCE(rtk->ans_error, 0);
	WRITE_ONCE(rtk->ans_hold, true);
	/* Earlier RX work finishes under the hold; no buffer can be replaced. */
	flush_workqueue(rtk->wq);
	return apple_rtkit_ans_check(rtk);
}
EXPORT_SYMBOL_GPL(apple_rtkit_ans_prepare);

void apple_rtkit_ans_release(struct apple_rtkit *rtk)
{
	/* Caller proved either no final-stop or a fully live rebuilt controller. */
	rtk->ans_wake = false;
	WRITE_ONCE(rtk->ans_hold, false);
}
EXPORT_SYMBOL_GPL(apple_rtkit_ans_release);

int apple_rtkit_ans_start(struct apple_rtkit *rtk, void __iomem *cpu_control)
{
	if (!READ_ONCE(rtk->ans_hold) || READ_ONCE(rtk->ans_error))
		return -EIO;
	rtk->ans_wake = true;
	rtk->ans_hello = false;
	rtk->ans_map_next = 0;
	rtk->boot_result = -EINPROGRESS;
	apple_rtkit_set_warm_epmap_mask(rtk, BIT(0));
	/* Real-wake-only helper preserves buffers and enables RX before RUN. */
	return apple_rtkit_sleep_return_start(rtk, cpu_control);
}
EXPORT_SYMBOL_GPL(apple_rtkit_ans_start);

int apple_rtkit_ans_finish(struct apple_rtkit *rtk)
{
	int ret;

	if (!READ_ONCE(rtk->ans_wake))
		return -EINVAL;
	if (READ_ONCE(rtk->ans_error))
		return READ_ONCE(rtk->ans_error);
	/* Three bounded waits at the owner's configured timeout; never retry INIT. */
	ret = apple_rtkit_boot(rtk);
	if (ret)
		return ret;
	flush_workqueue(rtk->wq);
	if (READ_ONCE(rtk->ans_error) || !rtk->ans_hello || rtk->ans_map_next != 2 ||
	    READ_ONCE(rtk->iop_power_state) != APPLE_RTKIT_PWR_STATE_ON ||
	    READ_ONCE(rtk->ap_power_state) != APPLE_RTKIT_PWR_STATE_ON ||
	    !apple_rtkit_is_running(rtk))
		return -EPROTO;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_rtkit_ans_finish);

/*
 * Wake a co-processor whose CPU was stopped after apple_rtkit_idle(), with
 * its firmware, endpoints and shared buffers kept (and its power domain
 * possibly off meanwhile). The caller holds RX since the idle; this restores
 * the mailbox, resumes RX and calls @start, which starts the CPU. The
 * firmware then says HELLO (possibly after reporting QUIESCED, which gets an
 * ON request) and sends its endpoint map, answered with the started
 * endpoints; no INIT is sent and nothing is started or allocated again.
 * Then IOP ON is awaited and AP ON requested, as for any boot.
 */
int apple_rtkit_wake_retained(struct apple_rtkit *rtk, int (*start)(void *), void *ctx)
{
	int ret;

	if (apple_rtkit_is_running(rtk) || rtk->crashed || rtk->shutting_down ||
	    rtk->iop_power_state != APPLE_RTKIT_PWR_STATE_IDLE || !start)
		return -EINVAL;

	reinit_completion(&rtk->epmap_completion);
	reinit_completion(&rtk->iop_pwr_ack_completion);
	reinit_completion(&rtk->ap_pwr_ack_completion);
	rtk->boot_result = -EINPROGRESS;
	rtk->retained_on_sent = false;
	WRITE_ONCE(rtk->retained_wake, true);

	ret = apple_mbox_restore(rtk->mbox);
	if (ret)
		goto out;
	apple_rtkit_resume_rx(rtk);
	ret = start(ctx);
	if (ret)
		goto out;
	ret = apple_rtkit_boot_common(rtk, false, NULL, NULL);
out:
	WRITE_ONCE(rtk->retained_wake, false);
	if (ret)
		dev_err(rtk->dev, "RTKit: retained wake failed: %d\n", ret);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_rtkit_wake_retained);

/*
 * After a sleep that took the co-processor's power, its mailbox's enables are gone with
 * it: set them again before the co-processor is started, or its messages never arrive.
 * The receive enable is one the boot loader sets on M1, which Linux doesn't set otherwise.
 */
int apple_rtkit_mbox_restore(struct apple_rtkit *rtk)
{
	int ret = apple_mbox_restore(rtk->mbox);

	if (!ret)
		apple_mbox_set_recv_enabled(rtk->mbox, true);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_rtkit_mbox_restore);

unsigned int apple_rtkit_rx_irq(struct apple_rtkit *rtk)
{
	if (!rtk || !rtk->mbox || rtk->mbox->irq_recv_not_empty <= 0)
		return 0;

	return rtk->mbox->irq_recv_not_empty;
}
EXPORT_SYMBOL_GPL(apple_rtkit_rx_irq);

void apple_rtkit_free(struct apple_rtkit *rtk)
{
	apple_rtkit_stop_rx(rtk);

	apple_rtkit_free_buffer(rtk, &rtk->coreanalytics_buffer);
	apple_rtkit_free_buffer(rtk, &rtk->ioreport_buffer);
	apple_rtkit_free_buffer(rtk, &rtk->crashlog_buffer);
	apple_rtkit_free_buffer(rtk, &rtk->oslog_buffer);
	apple_rtkit_free_buffer(rtk, &rtk->pmp_aux_buffer);
	apple_rtkit_free_buffer(rtk, &rtk->syslog_buffer);
	apple_rtkit_free_buffer(rtk, &rtk->kdebug_buffer0);
	apple_rtkit_free_buffer(rtk, &rtk->kdebug_buffer1);

	kfree(rtk->syslog_msg_buffer);
	apple_rtkit_release_rx(rtk);
	kfree(apple_rtkit_private(rtk));
}
EXPORT_SYMBOL_GPL(apple_rtkit_free);

void apple_rtkit_free_retaining_buffers(struct apple_rtkit *rtk)
{
	/* No callback or worker may retain the consumer's context after return. */
	apple_rtkit_stop_rx(rtk);

	/*
	 * The firmware may still be using the shared buffers, so keep them,
	 * including custom allocation contexts, rather than returning their
	 * storage to an allocator. Callers use this on purpose for firmware
	 * that cannot be stopped, and report a failed shutdown themselves.
	 */
	dev_dbg(rtk->dev,
		"RTKit: retaining the shared buffers of a running co-processor (ioreport %zu, crashlog %zu, oslog %zu, syslog %zu bytes)\n",
		rtk->ioreport_buffer.size, rtk->crashlog_buffer.size,
		rtk->oslog_buffer.size, rtk->syslog_buffer.size);
	kfree(rtk->syslog_msg_buffer);
	apple_rtkit_release_rx(rtk);
	kfree(apple_rtkit_private(rtk));
}
EXPORT_SYMBOL_GPL(apple_rtkit_free_retaining_buffers);

static void apple_rtkit_free_wrapper(void *data)
{
	apple_rtkit_free(data);
}

struct apple_rtkit *devm_apple_rtkit_init(struct device *dev, void *cookie,
					  const char *mbox_name, int mbox_idx,
					  const struct apple_rtkit_ops *ops)
{
	struct apple_rtkit *rtk;
	int ret;

	rtk = apple_rtkit_init(dev, cookie, mbox_name, mbox_idx, ops);
	if (IS_ERR(rtk))
		return rtk;

	ret = devm_add_action_or_reset(dev, apple_rtkit_free_wrapper, rtk);
	if (ret)
		return ERR_PTR(ret);

	return rtk;
}
EXPORT_SYMBOL_GPL(devm_apple_rtkit_init);

struct apple_rtkit *devm_apple_rtkit_init_m5_saved(struct device *dev, void *cookie,
						 const char *mbox_name, int mbox_idx,
						 const struct apple_rtkit_ops *ops)
{
	struct apple_rtkit *rtk;
	int ret;

	rtk = __apple_rtkit_init(dev, cookie, NULL, mbox_name, mbox_idx, ops, false,
				NULL, 0, true, NULL);
	if (IS_ERR(rtk))
		return rtk;
	ret = devm_add_action_or_reset(dev, apple_rtkit_free_wrapper, rtk);
	if (ret)
		return ERR_PTR(ret);
	return rtk;
}
EXPORT_SYMBOL_GPL(devm_apple_rtkit_init_m5_saved);

MODULE_LICENSE("Dual MIT/GPL");
MODULE_AUTHOR("Sven Peter <sven@svenpeter.dev>");
MODULE_DESCRIPTION("Apple RTKit driver");

#include "rtkit-v27-late.inc"

#if IS_ENABLED(CONFIG_APPLE_RTKIT_KUNIT_TEST)
#include "rtkit-test.c"
#endif
