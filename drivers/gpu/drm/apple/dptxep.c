// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2022 Sven Peter <sven@svenpeter.dev> */

#include <linux/unaligned.h>
#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/module.h>
#include <linux/phy/phy.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include <linux/soc/apple/dp-tunnel.h>

#include "afk.h"
#include "cec.h"
#include "dcp.h"
#include "dcp-hdmi.h"
#include "dptxep.h"
#include "dcp-180hz.h"
#include "dptx-service.h"
#include "parser.h"
#include "trace.h"
#include "iomfb_m4.h"
#include "t8132_ext_drm.h"

#include "dptx-j700-training.h"

struct dcpdptx_connection_cmd {
	__le32 unk;
	__le32 target;
} __attribute__((packed));

/* The port's HPD level: group and command of the call, and its input. */
#define DCPDPTX_HOTPLUG_GROUP	8
#define DCPDPTX_HOTPLUG_CMD	8

struct dcpdptx_hotplug_cmd {
	u8 _pad0[16];
	__le32 unk;
} __attribute__((packed));

struct dptxport_apcall_link_rate {
	__le32 retcode;
	u8 _unk0[12];
	__le32 link_rate;
	u8 _unk1[12];
} __attribute__((packed));

struct dptxport_apcall_lane_count {
	__le32 retcode;
	u8 _unk0[12];
	__le64 lane_count;
	u8 _unk1[8];
} __attribute__((packed));

struct dptxport_apcall_set_active_lane_count {
	__le32 retcode;
	u8 _unk0[12];
	__le64 lane_count;
	u8 _unk1[8];
} __packed;

struct dptxport_apcall_get_support {
	__le32 retcode;
	u8 _unk0[12];
	__le32 supported;
	u8 _unk1[12];
} __attribute__((packed));

struct dptxport_apcall_max_drive_settings {
	__le32 retcode;
	u8 _unk0[12];
	__le32 max_drive_settings[2];
	u8 _unk1[8];
};

struct dptxport_apcall_drive_settings {
	__le32 retcode;
	u8 _unk0[12];
	__le32 unk1;
	__le32 unk2;
	__le32 unk3;
	__le32 unk4;
	__le32 unk5;
	__le32 unk6;
	__le32 unk7;
};

struct dptxport_apcall_set_tiled {
	__le32 retcode;
};

#include "dptx-drive-v27.inc"

/*
 * SetTiledDisplayHints payload, as DCP sends it for an LG UltraFine 5K
 * (offsets in bytes): tile location (column, row) at 0x08/0x0c, tiles
 * across and down at 0x30/0x34, the whole display's size at 0x38/0x3c.
 */
#define DPTX_TILE_HINT_LOC_X	0x08
#define DPTX_TILE_HINT_LOC_Y	0x0c
#define DPTX_TILE_HINT_TILES_H	0x30
#define DPTX_TILE_HINT_TILES_V	0x34
#define DPTX_TILE_HINT_WIDTH	0x38
#define DPTX_TILE_HINT_HEIGHT	0x3c
#define DPTX_TILE_HINT_MIN_SIZE	0x40

/*
 * A Thunderbolt DP tunnel uses the same CORE|ATC|DIE|CONNECTED target as a
 * direct alt-mode PHY: CORE is the DFP port (0 = dpphy, 1..4 = dpin0..3)
 * and ATC the route's own ATC index. ATC2's DP IN 0 is 0x8021, its DP-alt
 * PHY 0x8020.
 */
static u32 dptxport_remote_target(struct apple_dcp *dcp, u8 core, u8 atc,
				  u8 die)
{
	return FIELD_PREP(DCPDPTX_REMOTE_PORT_CORE, core) |
	       FIELD_PREP(DCPDPTX_REMOTE_PORT_ATC, atc) |
	       FIELD_PREP(DCPDPTX_REMOTE_PORT_DIE, die) |
	       DCPDPTX_REMOTE_PORT_CONNECTED;
}

/*
 * The tunnel part of the connection attributes, none for a direct PHY. A
 * Thunderbolt/USB4 tunnel has the DP IN role (bits 7:0 = 1). On T6050 it
 * also names the host DP IN adapter the tunnel starts at, by its DFP port
 * number (the target's CORE: 1..4 for DP IN 0..3), in bits 15:13, as
 * macOS connects every tunnel. Left 0, the tunnels on all four DP INs
 * looked the same in this field.
 */
static u32 dptxport_tunnel_attrs(struct apple_dcp *dcp, u8 core)
{
	u32 attrs;

	if (!dcp_is_usb4_output(dcp))
		return 0;
	attrs = 1;
	if (of_device_is_compatible(dcp->dev->of_node, "apple,t6050-dcpext") &&
	    core >= 1 && core <= 4)
		attrs |= FIELD_PREP(DCPDPTX_REMOTE_PORT_DPIN, core);
	return attrs;
}

int dptxport_validate_connection(struct apple_epic_service *service, u8 core,
				 u8 atc, u8 die)
{
	struct dptx_port *dptx = service->cookie;
	struct dcpdptx_connection_cmd cmd, resp;
	int ret;
	u32 target = dptxport_remote_target(service->ep->dcp, core, atc, die);

	/*
	 * Attributes: role (bits 7:0; 0 = direct PHY, 1 = Thunderbolt/USB4
	 * DP IN) | supports HPD (bit 8): 0x101 for a tunnel, 0x100 for a PHY,
	 * plus a T6050 tunnel's DP IN (see dptxport_tunnel_attrs()).
	 * Without the DP IN role DCP gives up on a tunnel whose AUX channel is
	 * slower to answer than a direct PHY's.
	 */
	u32 attrs = 0x100 | dptxport_tunnel_attrs(service->ep->dcp, core);

	trace_dptxport_validate_connection(dptx, core, atc, die);

	cmd.target = cpu_to_le32(target);
	cmd.unk = cpu_to_le32(attrs);
	ret = afk_service_call(service, 0, 12, &cmd, sizeof(cmd), 40, &resp,
			       sizeof(resp), 40);
	if (ret)
		return ret;

	if (le32_to_cpu(resp.target) != target) {
		dev_warn(service->ep->dcp->dev,
			 "validate_connection: target reply 0x%x (sent 0x%x)\n",
			 le32_to_cpu(resp.target), target);
		return -EINVAL;
	}
	if (le32_to_cpu(resp.unk) != attrs) {
		/* only the Thunderbolt DP IN role is allowed to differ */
		if (!dcp_is_usb4_output(service->ep->dcp)) {
			dev_warn(service->ep->dcp->dev,
				 "validate_connection: attrs reply 0x%x (sent 0x%x), rejecting\n",
				 le32_to_cpu(resp.unk), attrs);
			return -EINVAL;
		}
		dev_dbg(service->ep->dcp->dev,
			"validate_connection: attrs reply 0x%x (sent 0x%x)\n",
			 le32_to_cpu(resp.unk), attrs);
	}

	return 0;
}

int dptxport_connect(struct apple_epic_service *service, u8 core, u8 atc,
		     u8 die, bool supports_hpd)
{
	struct dptx_port *dptx = service->cookie;
	struct dcpdptx_connection_cmd cmd, resp;
	/* same tunnel attributes as dptxport_validate_connection() above */
	u32 unk_field = (supports_hpd ? DCPDPTX_REMOTE_PORT_SUPPORTS_HPD : 0) |
			dptxport_tunnel_attrs(service->ep->dcp, core);
	int ret;
	u32 target = dptxport_remote_target(service->ep->dcp, core, atc, die);

	trace_dptxport_connect(dptx, core, atc, die);

	cmd.target = cpu_to_le32(target);
	cmd.unk = cpu_to_le32(unk_field);
	ret = afk_service_call(service, 0, 11, &cmd, sizeof(cmd), 24, &resp,
			       sizeof(resp), 24);
	if (ret)
		return ret;

	dev_dbg(service->ep->dcp->dev,
		"DPTX connect: sent target 0x%x attrs 0x%x, reply target 0x%x attrs 0x%x\n",
		target, unk_field, le32_to_cpu(resp.target), le32_to_cpu(resp.unk));

	if (le32_to_cpu(resp.target) != target) {
		dev_warn(service->ep->dcp->dev,
			 "connect: target reply 0x%x (sent 0x%x)\n",
			 le32_to_cpu(resp.target), target);
		return -EINVAL;
	}
	if (le32_to_cpu(resp.unk) != unk_field)
		dev_notice(service->ep->dcp->dev, "unexpected unk field in reply: 0x%x (0x%x)\n",
			  le32_to_cpu(resp.unk), unk_field);

	return 0;
}

int dptxport_request_display(struct apple_epic_service *service)
{
	return afk_service_call(service, 0, 6, NULL, 0, 16, NULL, 0, 16);
}

/* As dptxport_release_display(), the call followed by @ticket if set (struct afk_ticket). */
int dptxport_release_display_ticket(struct apple_epic_service *service,
				    struct afk_ticket *ticket)
{
	dcp_180hz_invalidate(service->ep->dcp);
	dcpavserv_v14_close(service->ep->dcp);
	dcp_cec_close_port(service->ep->dcp, service);
	if (!ticket)
		return afk_service_call(service, 0, 7, NULL, 0, 16, NULL, 0, 16);
	return afk_service_call_ticket(service, 0, 7, NULL, 0, 16, NULL, 0, 16,
				       afk_service_timeout_ms(service), NULL, ticket);
}

int dptxport_release_display(struct apple_epic_service *service)
{
	return dptxport_release_display_ticket(service, NULL);
}

int dptxport_set_hpd_timeout(struct apple_epic_service *service, bool hpd,
			     unsigned int timeout_ms)
{
	struct dcpdptx_hotplug_cmd cmd, resp;
	size_t received;
	int ret;

	/* Close active AV and CEC clients before telling firmware HPD went low. */
	if (!hpd) {
		dcpavserv_v14_close(service->ep->dcp);
		dcp_cec_close_port(service->ep->dcp, service);
	}
	memset(&cmd, 0, sizeof(cmd));

	if (hpd)
		cmd.unk = cpu_to_le32(1);

	/*
	 * The same HPD level went unanswered and still waits in the firmware's
	 * queue, with nothing of the port behind it. A copy would change nothing,
	 * and keep a command slot until answered. A port whose Type-C SAFE state
	 * is retried (dcp_typec_route_prepare()) repeats its HPD low, and would
	 * take every slot: the port then refuses all its calls with -ENOSPC, the
	 * HPD of the next display among them.
	 */
	if (afk_service_call_ring_unread(service, DCPDPTX_HOTPLUG_GROUP,
					 DCPDPTX_HOTPLUG_CMD, &cmd, sizeof(cmd))) {
		dev_warn_ratelimited(service->ep->dcp->dev,
				     "set_hpd(%d): the same request is still unread, only rang again\n",
				     hpd);
		return -ETIMEDOUT;
	}

	ret = afk_service_call_timeout_len(service, DCPDPTX_HOTPLUG_GROUP,
					   DCPDPTX_HOTPLUG_CMD, &cmd, sizeof(cmd), 12,
					   &resp, sizeof(resp), 12, timeout_ms,
					   &received);
	if (ret)
		return ret;
	/* Compact EPIC returns an IOReturn status in the first word instead. */
	if (READ_ONCE(service->ep->compact)) {
		u32 status = get_unaligned_le32(resp._pad0);

		if (status)
			dev_warn(service->ep->dcp->dev,
				 "set_hpd(%d): firmware status %#x\n", hpd, status);
		return status ? -EIO : 0;
	}
	/* Past the end of a short reply there is only zero fill, not an echo. */
	if (received < sizeof(resp)) {
		dev_warn(service->ep->dcp->dev,
			 "set_hpd: short reply, %zu of %zu bytes (sent hpd=%d)\n",
			 received, sizeof(resp), hpd);
		return -EPROTO;
	}
	if (le32_to_cpu(resp.unk) != hpd) {
		dev_warn(service->ep->dcp->dev,
			 "set_hpd: unk reply 0x%x (sent hpd=%d)\n",
			 le32_to_cpu(resp.unk), hpd);
		return -EINVAL;
	}
	return 0;
}

int dptxport_set_hpd(struct apple_epic_service *service, bool hpd)
{
	/*
	 * A firmware 27 plug that never reported its display answers the HPD low only once
	 * its own waits have run out (dcp_v27_ext_withdraw()).
	 */
	unsigned int ms = hpd ? 0 : READ_ONCE(service->ep->dcp->v27_hpd_low_ms);

	return dptxport_set_hpd_timeout(service, hpd, ms ?: MSEC_PER_SEC);
}

/* The sink raised IRQ_HPD: the firmware services the request as a DP source. */
int dptxport_sink_irq(struct apple_epic_service *service)
{
	return afk_service_call(service, 8, 9, NULL, 0, 16, NULL, 0, 16);
}

static int
dptxport_call_get_max_drive_settings(struct apple_epic_service *service,
				     void *reply_, size_t reply_size)
{
	struct dptxport_apcall_max_drive_settings *reply = reply_;

	if (reply_size < sizeof(*reply))
		return -EINVAL;

	reply->retcode = cpu_to_le32(0);
	if (dcp_is_external_h17p(service->ep->dcp)) {
		memset(reply, 0, reply_size);
		put_unaligned_le32(3, reply_ + 20);
		put_unaligned_le32(3, reply_ + 24);
		return 0;
	}

	reply->max_drive_settings[0] = cpu_to_le32(0x3);
	reply->max_drive_settings[1] = cpu_to_le32(0x3);
	if (service->ep->dcp->fw_compat == DCP_FIRMWARE_V_27_0) {
		/* Protocol-27 drive settings: type, voltage, pre-emphasis. */
		reply->max_drive_settings[0] = cpu_to_le32(0);
		memcpy(reply->_unk1, &reply->max_drive_settings[1], sizeof(__le32));
	}

	return 0;
}

static int
dptxport_call_get_drive_settings(struct apple_epic_service *service,
				     const void *request_, size_t request_size,
				     void *reply_, size_t reply_size)
{
	struct dptx_port *dptx = service->cookie;
	const struct dptxport_apcall_drive_settings *request = request_;
	struct dptxport_apcall_drive_settings *reply = reply_;

	if (reply_size < sizeof(*reply) || request_size < sizeof(*request))
		return -EINVAL;

	*reply = *request;

	/* Clear the rest of the buffer */
	memset(reply_ + sizeof(*reply), 0, reply_size - sizeof(*reply));

	/*
	 * retcode appears to be lane count, seeing 2 for USB-C dp alt mode
	 * with lanes splitted for DP/USB3.
	 */
	if (le32_to_cpu(reply->retcode) != dptx->lane_count)
		dev_err(service->ep->dcp->dev,
			"get_drive_settings: unexpected retcode %d\n",
			reply->retcode);

	reply->retcode = cpu_to_le32(dptx->lane_count);
	reply->unk5 = cpu_to_le32(dptx->drive_settings[0]);
	reply->unk6 = cpu_to_le32(0);
	reply->unk7 = cpu_to_le32(dptx->drive_settings[1]);

	return 0;
}

static int
dptxport_call_set_drive_settings(struct apple_epic_service *service,
				     const void *request_, size_t request_size,
				     void *reply_, size_t reply_size)
{
	struct dptx_port *dptx = service->cookie;
	const struct dptxport_apcall_drive_settings *request = request_;
	struct dptxport_apcall_drive_settings *reply = reply_;

	if (reply_size < sizeof(*reply) || request_size < sizeof(*request))
		return -EINVAL;

	*reply = *request;
	reply->retcode = cpu_to_le32(0);

	dev_info(service->ep->dcp->dev, "set_drive_settings: %d:%d:%d:%d:%d:%d:%d\n",
		 request->unk1, request->unk2, request->unk3, request->unk4,
		 request->unk5, request->unk6, request->unk7);

	dptx->drive_settings[0] = le32_to_cpu(reply->unk5);
	dptx->drive_settings[1] = le32_to_cpu(reply->unk7);

	return 0;
}

static int dptxport_call_get_max_link_rate(struct apple_epic_service *service,
					   void *reply_, size_t reply_size)
{
	struct dptxport_apcall_link_rate *reply = reply_;
	struct apple_dcp *dcp = service->ep->dcp;
	u32 link_rate = LINK_RATE_HBR3;

	if (reply_size < sizeof(*reply))
		return -EINVAL;

	/*
	 * A T6050 DP tunnel's pixel clock runs UHBR10 and UHBR20 as well
	 * (not UHBR13.5); DCP picks the 128b/132b rates the sink and the
	 * tunnel's capabilities allow, up to this one.
	 */
	if (dcp->dptx_tunnel && of_device_is_compatible(dcp->dev->of_node, "apple,t6050-dcpext"))
		link_rate = LINK_RATE_UHBR20;

	reply->retcode = cpu_to_le32(0);
	reply->link_rate = cpu_to_le32(link_rate);

	return 0;
}

static int dptxport_call_get_max_lane_count(struct apple_epic_service *service,
					   void *reply_, size_t reply_size)
{
	struct dptxport_apcall_lane_count *reply = reply_;
	struct dptx_port *dptx = service->cookie;
	struct apple_dcp *dcp = service->ep->dcp;
	union phy_configure_opts phy_ops;
	int ret;

	if (reply_size < sizeof(*reply))
		return -EINVAL;

	if (!dptx->atcphy || dcp->dptx_tunnel) {
		/*
		 * USB4 DP IN: nothing to validate. A T6050 tunnel's ATC PHY only
		 * provides its pixel clock.
		 */
		dptx->lane_count = 4;
		reply->retcode = cpu_to_le32(0);
		reply->lane_count = cpu_to_le64(4);
		dev_dbg(dcp->dev, "get_max_lane_count: USB4 DP IN, 4 lanes\n");
		return 0;
	}

	ret = phy_validate(dptx->atcphy, PHY_MODE_DP, 0, &phy_ops);
	if (ret < 0) {
		dev_err(dcp->dev, "phy_validate failed: %d\n", ret);
		reply->retcode = cpu_to_le32(1);
		reply->lane_count = cpu_to_le64(0);
	} else {
		if (phy_ops.dp.lanes < 2) {
			// phy_validate might return 0 lanes if atc phy is not
			// yet switched to DP mode
			dev_dbg(dcp->dev, "get_max_lane_count: phy lanes: %d\n",
				phy_ops.dp.lanes);
			// default to 4 lanes
			dptx->lane_count = 4;
		} else {
			dptx->lane_count = phy_ops.dp.lanes;
		}
		reply->retcode = cpu_to_le32(0);
		reply->lane_count = cpu_to_le64(dptx->lane_count);
	}

	return 0;
}

static int dptxport_call_set_active_lane_count(struct apple_epic_service *service,
					       const void *data, size_t data_size,
					       void *reply_, size_t reply_size)
{
	struct dptx_port *dptx = service->cookie;
	struct apple_dcp *dcp = service->ep->dcp;
	const struct dptxport_apcall_set_active_lane_count *request = data;
	struct dptxport_apcall_set_active_lane_count *reply = reply_;
	bool changed;
	int ret = 0;
	int retcode = 0;

	if (reply_size < sizeof(*reply))
		return -1;
	if (data_size < sizeof(*request))
		return -1;

	u64 lane_count = le64_to_cpu(request->lane_count);

	/* The released display's, not the next connect's (see dcp_dptx_release_locked()). */
	if (dcp_t8132_link_report_late(dcp, "SetActiveLaneCount")) {
		reply->retcode = cpu_to_le32(0);
		reply->lane_count = request->lane_count;
		return 0;
	}

	if (dcp_is_external_h17p(dcp)) {
		ret = dptx_j700_validate_lanes(dptx, lane_count);
		if (ret)
			return ret;
	} else if (dptx->lane_count < lane_count && !dcp_is_usb4_output(dcp) &&
		   dcp->dptx_phy <= 3) {
		/*
		 * A DP tunnel or a fixed non-ATC-PHY output (dptx_phy > 3) has
		 * no ATC PHY lanes to check: its lane count is accepted below,
		 * and lane_count holds the previous active one.
		 */
		dev_err(dcp->dev, "set_active_lane_count: unexpected lane "
			"count:%llu phy: %d\n", lane_count, dptx->lane_count);
	}

	switch (lane_count) {
	case 0 ... 2:
	case 4:
		dptx->phy_ops.dp.lanes = lane_count;
		/* USB4 DP IN has no ATC PHY; still accept the lane count. */
		dptx->phy_ops.dp.set_lanes =
			dcp_is_external_h17p(dcp) || dcp_is_usb4_output(dcp) ||
			(dcp->dptx_phy > 3);
		break;
	default:
		dev_err(dcp->dev, "set_active_lane_count: invalid lane count:%llu\n", lane_count);
		retcode = 1;
		lane_count = 0;
		break;
	}

	if (dptx->phy_ops.dp.set_lanes) {
		if (dptx->atcphy && !dcp_is_usb4_output(dcp)) {
			ret = phy_configure(dptx->atcphy, &dptx->phy_ops);
			if (ret)
				return ret;
		}
		changed = dptx->lane_count != lane_count;
		dptx->phy_ops.dp.set_lanes = 0;
		dptx->lane_count = lane_count;
		/* A T8132 external output's DRM modes follow its link (published above). */
		if (changed && dcp_is_t8132_ext(dcp))
			t8132_ext_drm_hotplug(dcp->dev);
	}

	reply->retcode = cpu_to_le32(retcode);
	reply->lane_count = cpu_to_le64(lane_count);

	if (lane_count > 0) {
		dev_dbg(dcp->dev, "USB4/DPTX: SET_ACTIVE_LANE_COUNT %llu\n",
			lane_count);
		/*
		 * dcp_dptx_connect() waits for this on alt-mode and tunnel
		 * routes alike: DCP sends no FORCE_HOTPLUG_DETECT for a tunnel.
		 */
		complete(&dptx->linkcfg_completion);
	}

	return ret;
}

static int dptxport_call_get_link_rate(struct apple_epic_service *service,
				       void *reply_, size_t reply_size)
{
	struct dptx_port *dptx = service->cookie;
	struct dptxport_apcall_link_rate *reply = reply_;

	if (reply_size < sizeof(*reply))
		return -EINVAL;

	reply->retcode = cpu_to_le32(0);
	reply->link_rate = cpu_to_le32(dptx->link_rate);

	return 0;
}

/*
 * Compact DPTX (T6041): the direct DP PHY's pixel clock is the crossbar's
 * PCLK1.  Take the crossbar link down before a link configuration change
 * and bring it up after it, the PHY rate having been set in between.
 */
static int dptxport_compact_xbar_link(struct apple_epic_service *service, bool up)
{
	struct apple_dcp *dcp = service->ep->dcp;
	struct mux_control *xbar = READ_ONCE(dcp->xbar);
	int ret;

	if (!READ_ONCE(service->ep->compact) || !xbar)
		return 0;
	ret = dcp_dpxbar_link(xbar, up);
	dev_dbg(dcp->dev, "DPTXPort: crossbar link %s: %d\n", up ? "up" : "down", ret);
	return ret;
}

static int
dptxport_call_will_change_link_config(struct apple_epic_service *service)
{
	struct dptx_port *dptx = service->cookie;

	dcp_180hz_invalidate(service->ep->dcp);
	dptx->phy_ops.dp.set_lanes = 0;
	dptx->phy_ops.dp.set_rate = 0;
	dptx->phy_ops.dp.set_voltages = 0;

	dptxport_compact_xbar_link(service, false);
	return 0;
}

static int
dptxport_call_did_change_link_config(struct apple_epic_service *service)
{
	/*
	 * dptxport_call() brings a tunnel's crossbar connection up after
	 * this; its result is never reported to DCP as a call failure.
	 */

	/* assume the link config did change and wait a little bit */
	mdelay(10);

	dptxport_compact_xbar_link(service, true);
	return 0;
}

static int dptxport_call_set_link_rate(struct apple_epic_service *service,
				       const void *data, size_t data_size,
				       void *reply_, size_t reply_size)
{
	struct dptx_port *dptx = service->cookie;
	const struct dptxport_apcall_link_rate *request = data;
	struct dptxport_apcall_link_rate *reply = reply_;
	bool changed;
	u32 link_rate, phy_link_rate;
	bool phy_set_rate = false;
	int ret;

	if (reply_size < sizeof(*reply))
		return -EINVAL;
	if (data_size < sizeof(*request))
		return -EINVAL;

	if (!dcp_is_t8132_ext(service->ep->dcp) &&
	    dcp_t8132_link_report_late(service->ep->dcp, "SetLinkRate")) {
		reply->retcode = cpu_to_le32(0);
		reply->link_rate = request->link_rate;
		return 0;
	}

	link_rate = le32_to_cpu(request->link_rate);
	trace_dptxport_call_set_link_rate(dptx, link_rate);
	dev_dbg(service->ep->dcp->dev, "DPTXPort: SET_LINK_RATE 0x%x\n",
		link_rate);

	switch (link_rate) {
	case LINK_RATE_RBR:
		phy_link_rate = 1620;
		phy_set_rate = true;
		break;
	case LINK_RATE_HBR:
		phy_link_rate = 2700;
		phy_set_rate = true;
		break;
	case LINK_RATE_HBR2:
		phy_link_rate = 5400;
		phy_set_rate = true;
		break;
	case LINK_RATE_HBR3:
		phy_link_rate = 8100;
		phy_set_rate = true;
		break;
	case LINK_RATE_UHBR10:
	case LINK_RATE_UHBR20:
		/* Only a tunnel's pixel clock takes a 128b/132b rate. */
		if (!service->ep->dcp->dptx_tunnel)
			goto unsupported;
		phy_link_rate = link_rate == LINK_RATE_UHBR10 ? 10000 : 20000;
		phy_set_rate = true;
		break;
	case 0:
		phy_link_rate = 0;
		phy_set_rate = true;
		break;
	default:
unsupported:
		dev_err(service->ep->dcp->dev,
			"DPTXPort: Unsupported link rate 0x%x requested\n",
			link_rate);
		link_rate = 0;
		phy_set_rate = false;
		break;
	}

	if (phy_set_rate) {
		/*
		 * A Thunderbolt DP tunnel starts and stops its own pixel clock
		 * instead of configuring the PHY, and never fails the call over
		 * it: a failed clock keeps the crossbar connection down, see
		 * dcp_tunnel_crossbar_up().
		 */
		if (dptx->atcphy && service->ep->dcp->dptx_tunnel) {
			ret = dcp_tunnel_set_rate(service->ep->dcp, dptx->atcphy,
						 dptx->unit, link_rate);
			/* 14.7 and 27: refuse a rate whose tunnel clock failed. */
			if (ret && (service->ep->dcp->fw_compat == DCP_FIRMWARE_V_14_7 ||
				    service->ep->dcp->fw_compat == DCP_FIRMWARE_V_27_0)) {
				reply->retcode = cpu_to_le32(1);
				reply->link_rate = cpu_to_le32(dptx->link_rate);
				return 0;
			}
		} else if (dptx->atcphy) {
			/* No clocked crossbar output across a PHY rate change. */
			if (!dcp_is_ext26(service->ep->dcp))
				dcp_direct_crossbar_link(service->ep->dcp, false);
			dptx->phy_ops.dp.link_rate = phy_link_rate;
			dptx->phy_ops.dp.set_rate = 1;
			ret = phy_configure(dptx->atcphy, &dptx->phy_ops);
			/*
			 * A dcpext takes its link down (rate 0) when its HPD goes
			 * low, and its ATC PHY may have left DP mode already: the
			 * link is down then. Refused, the firmware waits on this
			 * call and answers nothing else, the HPD low among them.
			 */
			if (ret == -EOPNOTSUPP && !phy_link_rate)
				ret = 0;
			if (ret)
				return ret;
		}

		changed = dptx->link_rate != link_rate;
		dptx->link_rate = dptx->pending_link_rate = link_rate;
		/* A T8132 external output's DRM modes follow its link (published above). */
		if (changed && dcp_is_t8132_ext(service->ep->dcp))
			t8132_ext_drm_hotplug(service->ep->dcp->dev);
	}

	//dptx->pending_link_rate = link_rate;
	reply->retcode = cpu_to_le32(0);
	reply->link_rate = cpu_to_le32(link_rate);

	return 0;
}

static int dptxport_call_get_supports_hpd(struct apple_epic_service *service,
					  void *reply_, size_t reply_size)
{
	struct apple_dcp *dcp = service->ep->dcp;
	struct dptxport_apcall_get_support *reply = reply_;

	if (reply_size < sizeof(*reply))
		return -EINVAL;

	reply->retcode = cpu_to_le32(0);
	/*
	 * Analog DPIN CORE=1 already uses AFK set_hpd (returns 0).
	 * Denying HPD here made request_display ACTIVATE then 22/24
	 * DEVICE_NOT_STARTED (~5.5s). Advertise HPD so firmware uses
	 * that path instead of waiting for a PHY start.
	 */
	reply->supported = cpu_to_le32(dcp_is_typec_output(dcp) &&
				       !dcp_ext_dptx_607(dcp) &&
				       !READ_ONCE(service->ep->compact) ? 1 : 0);
	dev_dbg(dcp->dev, "DPTXPort: GET_SUPPORTS_HPD %u usb4=%d\n",
		le32_to_cpu(reply->supported), dcp_is_usb4_output(dcp));
	return 0;
}

static int
dptxport_call_get_supports_downspread(struct apple_epic_service *service,
				      void *reply_, size_t reply_size)
{
	struct dptxport_apcall_get_support *reply = reply_;

	if (reply_size < sizeof(*reply))
		return -EINVAL;

	reply->retcode = cpu_to_le32(0);
	reply->supported = cpu_to_le32(0);
	return 0;
}

/* Remember which tile of a tiled sink this port carries (dcp_tb_split_*). */
static void dptxport_note_tile_hint(struct apple_epic_service *service,
				    const void *data, size_t data_size)
{
	struct dptx_port *dptx = service->cookie;
	const u8 *hint = data;

	if (dptx)
		smp_store_release(&dptx->tile_hint, false);
	if (dptx && data_size >= DPTX_TILE_HINT_MIN_SIZE) {
		u32 h = get_unaligned_le32(hint + DPTX_TILE_HINT_TILES_H);
		u32 v = get_unaligned_le32(hint + DPTX_TILE_HINT_TILES_V);
		u32 x = get_unaligned_le32(hint + DPTX_TILE_HINT_LOC_X);
		u32 y = get_unaligned_le32(hint + DPTX_TILE_HINT_LOC_Y);

		dptx->tiles_h = min(h, 255U);
		dptx->tiles_v = min(v, 255U);
		dptx->tile_x = min(x, 255U);
		dptx->tile_y = min(y, 255U);
		dptx->tile_width = get_unaligned_le32(hint + DPTX_TILE_HINT_WIDTH);
		dptx->tile_height = get_unaligned_le32(hint + DPTX_TILE_HINT_HEIGHT);
		/* Only the two horizontal tiles carried by these two ports fit. */
		smp_store_release(&dptx->tile_hint,
				  h == 2 && v == 1 && x == dptx->unit && y == 0 &&
				  get_unaligned_le32(hint + DPTX_TILE_HINT_WIDTH) &&
				  get_unaligned_le32(hint + DPTX_TILE_HINT_HEIGHT));
		if (h > 1 || v > 1)
			dev_info(service->ep->dcp->dev,
				 "DPTXPort: port %u carries tile (%u,%u) of a %ux%u tiled %ux%u display\n",
				 dptx->unit, x, y, h, v,
				 get_unaligned_le32(hint + DPTX_TILE_HINT_WIDTH),
				 get_unaligned_le32(hint + DPTX_TILE_HINT_HEIGHT));
	}
}

static int dptxport_call_set_tiled_display_hint(struct apple_epic_service *service,
						 const void *data, size_t data_size,
						 void *reply_, size_t reply_size)
{
	struct dptxport_apcall_set_tiled *reply = reply_;

	if (reply_size < sizeof(*reply))
		return -EINVAL;
	dptxport_note_tile_hint(service, data, data_size);
	reply->retcode = cpu_to_le32(1);
	return 0;
}

/*
 * Desktop 26.6 display allocation: the 160-byte SET_TILED_DISPLAY_HINTS
 * record carries the sink's size and pixel rates and takes the main and
 * peer endpoint IDs back (dcp_peer_hints_26_6()).  A sink wider than one
 * pipe gets the idle pipe above this one as its peer.
 */
static bool dptxport_dual_pipe_alloc(struct apple_epic_service *service,
				     const void *data, size_t data_size,
				     void *reply, size_t reply_size)
{
	struct apple_dcp *dcp = service->ep->dcp;
	struct dptx_port *dptx = service->cookie;

	if (data_size != 160 || reply_size < 160 ||
	    dcp->fw_compat != DCP_FIRMWARE_V_26_6_DESKTOP)
		return false;

	return dcp_peer_hints_26_6(dcp, dptx, data, data_size,
				   reply, reply_size) == 0;
}

static int
dptxport_call_activate(struct apple_epic_service *service,
		       const void *data, size_t data_size,
		       void *reply, size_t reply_size)
{
	struct dptx_port *dptx = service->cookie;
	struct apple_dcp *dcp = service->ep->dcp;
	int ret;

	/*
	 * No PHY mode change for a tunnel: the ATC PHY stays in USB4/TBT
	 * mode for the whole connection. The DP IN adapter may only be woken
	 * (DPTX_INACTIVE=0) from here; waking it earlier hangs the machine.
	 * Activate replies success to DCP, except that firmware 27 is told
	 * when the PHY could not switch to DisplayPort.
	 */
	if (dptx->atcphy && !dcp->phy_managed_by_typec) {
		ret = phy_set_mode_ext(dptx->atcphy, PHY_MODE_DP, dcp->index);
		if (ret && dcp->fw_compat == DCP_FIRMWARE_V_27_0)
			return ret;
	}
	if (dcp->dptx_tunnel) {
		ret = dcp_tunnel_dpin_activate(dcp, dptx->unit, true);
		if (ret)
			dev_err(dcp->dev, "DPTX tunnel activation failed: %d\n", ret);
		/* T6030 14.7 and firmware 27: report a failed tunnel activation to DCP. */
		if (ret && (dcp->fw_compat == DCP_FIRMWARE_V_14_7 ||
			    dcp->fw_compat == DCP_FIRMWARE_V_27_0)) {
			if (reply_size < sizeof(__le32))
				return -EINVAL;
			memcpy(reply, data, min(reply_size, data_size));
			put_unaligned_le32(1, reply);
			return 0;
		}
	}

	memcpy(reply, data, min(reply_size, data_size));
	if (reply_size >= 4)
		memset(reply, 0, 4);

	return 0;
}

static int
dptxport_call_deactivate(struct apple_epic_service *service,
		       const void *data, size_t data_size,
		       void *reply, size_t reply_size)
{
	struct dptx_port *dptx = service->cookie;
	struct apple_dcp *dcp = service->ep->dcp;

	dcp_180hz_invalidate(dcp);
	dev_dbg(dcp->dev, "DPTXPort: DEACTIVATE\n");
	if (dcp->dptx_tunnel)
		dcp_tunnel_dpin_activate(dcp, dptx->unit, false);
	else
		dcp_direct_crossbar_link(dcp, false);
	if (dptx->atcphy && !dcp->phy_managed_by_typec)
		phy_set_mode_ext(dptx->atcphy, PHY_MODE_INVALID, 0);

	memcpy(reply, data, min(reply_size, data_size));
	if (reply_size >= 4)
		memset(reply, 0, 4);

	return 0;
}

static int dptxport_call_link_config(struct apple_epic_service *service, bool lanes,
				     const void *data, size_t size, void *reply, size_t room)
{
	struct dcp_180hz_token token = dcp_180hz_config_begin(service, lanes);
	struct dptx_port *port = service->cookie;
	bool success = false;
	u32 value = 0;
	int ret;

	if (lanes) {
		ret = dptxport_call_set_active_lane_count(service, data, size, reply, room);
		if (!ret && size >= sizeof(struct dptxport_apcall_set_active_lane_count) &&
		    room >= sizeof(struct dptxport_apcall_set_active_lane_count)) {
			const struct dptxport_apcall_set_active_lane_count *request = data;
			const struct dptxport_apcall_set_active_lane_count *response = reply;

			value = le64_to_cpu(request->lane_count);
			success = !le32_to_cpu(response->retcode) && value == 2 && port->lane_count == 2;
		}
	} else {
		ret = dptxport_call_set_link_rate(service, data, size, reply, room);
		if (!ret && size >= sizeof(struct dptxport_apcall_link_rate) &&
		    room >= sizeof(struct dptxport_apcall_link_rate)) {
			const struct dptxport_apcall_link_rate *request = data;
			const struct dptxport_apcall_link_rate *response = reply;

			value = le32_to_cpu(request->link_rate);
			success = !le32_to_cpu(response->retcode) && value == LINK_RATE_HBR3 && port->link_rate == value;
		}
	}
	dcp_180hz_config_complete(service, lanes, token, value, success);
	return ret;
}

static int dptxport_call(struct apple_epic_service *service, u32 idx,
			 const void *data, size_t data_size, void *reply,
			 size_t reply_size)
{
	struct dptx_port *dptx = service->cookie;
	trace_dptxport_apcall(dptx, 0, idx, data_size);
	dev_dbg(service->ep->dcp->dev, "DPTXPort: APCALL %u (%zu bytes)\n",
		 idx, data_size);
	if (service->ep->dcp->external && !dcp_is_t8132_ext(service->ep->dcp))
		dev_info(service->ep->dcp->dev, "DPTX callback %u size %zu reply %zu\n",
			 idx, data_size, reply_size);
	if (data_size && service->ep->dcp->hw.iomfb_method_profile !=
	    DCP_IOMFB_METHODS_H17P_EXTERNAL)
		print_hex_dump_debug("DPTXPort: apcall data: ",
				     DUMP_PREFIX_OFFSET, 16, 1, data,
				     min(data_size, (size_t)64), true);

	/*
	 * Firmware 27: a T8132 dcpext's port held for an unanswered release
	 * (dcp_dptx_release_locked()). The firmware's link calls now are the
	 * released display's: answered as done, and nothing is acted on, not
	 * even the state they would reset for the display that comes next.
	 * The lane and rate reports keep their own checks.
	 */
	switch (idx) {
	case DPTX_APCALL_WILL_CHANGE_LINKG_CONFIG:
	case DPTX_APCALL_DID_CHANGE_LINK_CONFIG:
	case DPTX_APCALL_ACTIVATE:
	case DPTX_APCALL_DEACTIVATE:
		if (!dcp_is_t8132_ext(service->ep->dcp) &&
		    dcp_t8132_link_report_late(service->ep->dcp, "link call")) {
			memcpy(reply, data, min(reply_size, data_size));
			if (reply_size >= 4)
				memset(reply, 0, 4);
			return 0;
		}
		break;
	}

	switch (idx) {
	case DPTX_APCALL_WILL_CHANGE_LINKG_CONFIG:
		/* A re-link takes an established tunnel's crossbar down first. */
		if (service->ep->dcp->dptx_tunnel && dptx->link_rate)
			dcp_tunnel_crossbar_down(service->ep->dcp, dptx->unit);
		else if (dptx->link_rate)
			dcp_direct_crossbar_link(service->ep->dcp, false);
		return dptxport_call_will_change_link_config(service);
	case DPTX_APCALL_DID_CHANGE_LINK_CONFIG: {
		int ret = dptxport_call_did_change_link_config(service);

		if (!ret && service->ep->dcp->dptx_tunnel && dptx->link_rate) {
			int xret = dcp_tunnel_crossbar_up(service->ep->dcp, dptx->unit);

			if (xret)
				dev_err(service->ep->dcp->dev,
					"DPTX tunnel crossbar up failed: %d\n", xret);
			/* T6030 14.7 and firmware 27: fail the link config without a crossbar. */
			if (service->ep->dcp->fw_compat == DCP_FIRMWARE_V_14_7 ||
			    service->ep->dcp->fw_compat == DCP_FIRMWARE_V_27_0)
				ret = xret;
		} else if (!ret && dptx->link_rate) {
			dcp_direct_crossbar_link(service->ep->dcp, true);
		}
		if (!ret)
			dcp_hdmi_link_configured(service->ep->dcp, dptx->link_rate);
		if (ret && (service->ep->dcp->fw_compat == DCP_FIRMWARE_V_14_7 ||
			    service->ep->dcp->fw_compat == DCP_FIRMWARE_V_27_0) &&
		    service->ep->dcp->dptx_tunnel && reply_size >= sizeof(__le32)) {
			put_unaligned_le32(1, reply);
			return 0;
		}
		return ret;
	}
	case DPTX_APCALL_GET_MAX_LINK_RATE:
		return dptxport_call_get_max_link_rate(service, reply,
						       reply_size);
	case DPTX_APCALL_GET_LINK_RATE:
		return dptxport_call_get_link_rate(service, reply, reply_size);
	case DPTX_APCALL_SET_LINK_RATE:
		return dptxport_call_link_config(service, false, data, data_size,
						 reply, reply_size);
	case DPTX_APCALL_GET_MAX_LANE_COUNT:
		return dptxport_call_get_max_lane_count(service, reply, reply_size);
	case DPTX_APCALL_GET_ACTIVE_LANE_COUNT: {
		struct dptxport_apcall_lane_count *lc = reply;

		if (reply_size < sizeof(*lc))
			return -EINVAL;
		lc->retcode = cpu_to_le32(0);
		lc->lane_count = cpu_to_le64(dptx->lane_count);
		return 0;
	}
	case DPTX_APCALL_SET_ACTIVE_LANE_COUNT:
		return dptxport_call_link_config(service, true, data, data_size,
						 reply, reply_size);
	case DPTX_APCALL_GET_SUPPORTS_HPD:
		return dptxport_call_get_supports_hpd(service, reply,
						      reply_size);
	case DPTX_APCALL_GET_SUPPORTS_DOWN_SPREAD:
		return dptxport_call_get_supports_downspread(service, reply,
							     reply_size);
	case DPTX_APCALL_GET_MAX_DRIVE_SETTINGS:
		return dptxport_call_get_max_drive_settings(service, reply,
							    reply_size);
	case DPTX_APCALL_SET_RESOURCE_AVAILABLE:
		/* Firmware 27 reports that a DPTX resource is available again. */
		dev_dbg(service->ep->dcp->dev, "DPTXPort: SET_RESOURCE_AVAILABLE\n");
		memcpy(reply, data, min(reply_size, data_size));
		if (reply_size >= 4)
			memset(reply, 0, 4);
		return 0;
	case DPTX_APCALL_GET_VIRTUAL_DEVICE_MODE:
		/* Asked on every connect: a real display, no virtual device mode. */
		if (reply_size < sizeof(struct dptxport_apcall_get_support))
			return -EINVAL;
		memset(reply, 0, reply_size);
		return 0;
	case DPTX_APCALL_DEVICE_NOT_RESPONDING:
	case DPTX_APCALL_DEVICE_BUSY_TIMEOUT:
	case DPTX_APCALL_DEVICE_NOT_STARTED:
		dcp_external_link_fault(service->ep->dcp);
		/* Without a sink the firmware's probing of the port fails by design. */
		if (dcp_external_has_sink(service->ep->dcp))
			dev_warn(service->ep->dcp->dev,
				 "DPTXPort: firmware reports link fault %u on target %u:%u\n",
				 idx, service->ep->dcp->dptx_die,
				 service->ep->dcp->dptx_phy);
		else
			dev_dbg(service->ep->dcp->dev,
				"DPTXPort: link fault %u on target %u:%u without a sink\n",
				idx, service->ep->dcp->dptx_die,
				service->ep->dcp->dptx_phy);
		memcpy(reply, data, min(reply_size, data_size));
		return 0;
	case DPTX_APCALL_SET_TILED_DISPLAY_HINTS: {
		int ret;

		/*
		 * A tiled sink behind a Thunderbolt tunnel (Studio Display over
		 * TB3: two 2560x2880 tiles) takes its second tile on dpin1, so
		 * the hint is recorded on the desktop 26.6 path as well.
		 */
		if (service->ep->dcp->dptx_tunnel &&
		    service->ep->dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
			dptxport_note_tile_hint(service, data, data_size);
		if (dptxport_dual_pipe_alloc(service, data, data_size, reply,
					     reply_size))
			return 0;
		if (dcp_is_t8132_ext(service->ep->dcp) &&
		    iomfb_m4_peer_hints(service->ep->dcp, dptx->unit, data,
					data_size, reply, reply_size) == 0)
			return 0;
		if (service->ep->dcp->fw_compat == DCP_FIRMWARE_V_27_0)
			return dcp_peer_hints_v27(service->ep->dcp, dptx, data,
						  data_size, reply, reply_size);
		memcpy(reply, data, min(reply_size, data_size));
		ret = dptxport_call_set_tiled_display_hint(service, data,
							   data_size, reply,
							   reply_size);
		/* The T8122 dcpext gets 0, as from AsahiLinux/linux#607. */
		if (!ret && reply_size >= 4 && dcp_ext_dptx_607(service->ep->dcp))
			memset(reply, 0, 4);
		return ret;
	}
	case DPTX_APCALL_GET_DRIVE_SETTINGS:
		if (service->ep->dcp->fw_compat == DCP_FIRMWARE_V_27_0)
			return dptxport_call_drive_v27(service, false, data, data_size,
						     reply, reply_size);
		return dptxport_call_get_drive_settings(service, data, data_size,
							reply, reply_size);
	case DPTX_APCALL_SET_DRIVE_SETTINGS:
		if (service->ep->dcp->fw_compat == DCP_FIRMWARE_V_27_0)
			return dptxport_call_drive_v27(service, true, data, data_size,
						     reply, reply_size);
		return dptxport_call_set_drive_settings(service, data, data_size,
							reply, reply_size);
	case DPTX_APCALL_ACTIVATE:
		return dptxport_call_activate(service, data, data_size,
					      reply, reply_size);
	case DPTX_APCALL_DEACTIVATE:
		return dptxport_call_deactivate(service, data, data_size,
						reply, reply_size);
	case DPTX_APCALL_FORCE_HOTPLUG_DETECT:
		dev_dbg(service->ep->dcp->dev, "DPTXPort: FORCE_HOTPLUG_DETECT\n");
		if (!dcp_t8132_link_report_late(service->ep->dcp, "ForceHotplugDetect"))
			complete(&dptx->linkcfg_completion);
		memcpy(reply, data, min(reply_size, data_size));
		if (reply_size >= 4)
			memset(reply, 0, 4);
		return 0;
	case DPTX_APCALL_INACTIVE_SINK_DETECTED:
		/*
		 * Normal prelude to link training on USB4. Ack and wait for
		 * SET_ACTIVE_LANE_COUNT. Treating this as failure made
		 * firmware DEACTIVATE after it had already set lanes/rate.
		 */
		dev_dbg(service->ep->dcp->dev,
			"DPTXPort: INACTIVE_SINK_DETECTED (keep waiting for lanes)\n");
		memcpy(reply, data, min(reply_size, data_size));
		if (reply_size >= 4)
			memset(reply, 0, 4);
		return 0;
	default:
		if (service->ep->dcp->hw.iomfb_method_profile ==
		    DCP_IOMFB_METHODS_H17P_EXTERNAL)
			return -EOPNOTSUPP;
		/* just try to ACK and hope for the best... */
		dev_info(service->ep->dcp->dev, "DPTXPort: acking unhandled call %u\n",
			idx);
		fallthrough;
	case DPTX_APCALL_GET_DOWN_SPREAD:
	case DPTX_APCALL_SET_DOWN_SPREAD:
		memcpy(reply, data, min(reply_size, data_size));
		if (reply_size >= 4)
			memset(reply, 0, 4);
		return 0;
	}
}

static int dptxport_prepare(struct apple_epic_service *service, const char *name,
			    const char *class, s64 unit)
{
	struct apple_dcp *dcp = service->ep->dcp;
	int port;

	/* A panel's pipe with a Type-C route: the panel's own port is never bound. */
	if (dcp->clamshell && name && !strcmp(name, "dcp-lpdptx-port-epic"))
		return -ENODEV;
	/*
	 * T6030 14.7 also announces the low-power port service, and may leave
	 * its class empty.
	 */
	/*
	 * Desktop 26.x announces dcpdptx-port-epic:0 and :1 in compact EPIC,
	 * without a class.  Unit 0 is opened last, see dptxep_init_desktop().
	 */
	if (READ_ONCE(service->ep->compact)) {
		/* Bind by name: another service on this endpoint is not a port. */
		if ((unit != 0 && unit != 1) || !name || strcmp(name, "dcpdptx-port-epic"))
			return -EINVAL;
		if (!unit)
			service->defer_start = true;
		trace_dptxport_init(dcp, unit);
		return dptx_service_bind(service, &dcp->dptxport[unit], unit);
	}

	if ((dcp_fw_is_14_7(dcp) || dcp_is_ext26(dcp)) && name &&
	    (!strcmp(name, "dcpdptx-port-epic") ||
	     !strcmp(name, "dcp-lpdptx-port-epic")) &&
	    (!class || !class[0] || !strcmp(class, "AppleDCPDPTXRemotePort")))
		port = unit >= 0 && unit < 2 ? unit : -EINVAL;
	else
		port = dptx_service_port(name, class, unit, dcp_is_external_h17p(dcp),
					 dcp->index, dcp->hw.num_dptx_ports);

	if (port < 0)
		return port;
	trace_dptxport_init(dcp, unit);
	return dptx_service_bind(service, &dcp->dptxport[port], unit);
}

static void dptxport_init_props(struct apple_epic_service *service, s64 unit,
			       const void *props, size_t size)
{
	struct apple_dcp *dcp = service->ep->dcp;
	struct dcp_parse_ctx ctx;
	struct dcp_dptx_caps caps;

	if (unit < 0 || unit >= ARRAY_SIZE(dcp->dptxport) ||
	    parse(props, size, &ctx) || parse_dptx_caps(&ctx, &caps))
		return;
	WRITE_ONCE(dcp->dptxport[unit].caps.width, caps.width);
	WRITE_ONCE(dcp->dptxport[unit].caps.total_rate, caps.total_rate);
	WRITE_ONCE(dcp->dptxport[unit].caps.active_rate, caps.active_rate);
	dev_info(dcp->dev, "DPTX%lld caps: width=%u total=%u active=%u\n",
		 unit, caps.width, caps.total_rate, caps.active_rate);
}

static void dptxport_init(struct apple_epic_service *service, const char *name,
			  const char *class, s64 unit)
{
	struct dptx_port *port = service->cookie;

	if (service->defer_start || READ_ONCE(port->staged)) {
		WRITE_ONCE(port->service, service);
		complete(&port->enable_completion);
		return;
	}
	dptx_service_publish(service);
	complete(&port->enable_completion);
	/* Firmware 27 T8132: a display attached meanwhile connects now. */
	dcp_typec_attach_repeated(service->ep->dcp);
	/* A connect that found no port yet is retried from process context. */
	if (service->ep->dcp->external_native)
		schedule_work(&service->ep->dcp->external_ready_work);
	/* Publication may follow the startup wait or the bounded retry window. */
	if ((service->ep->dcp->hw.iomfb_method_profile ==
	     DCP_IOMFB_METHODS_H17P_EXTERNAL || dcp_is_ext26(service->ep->dcp)) &&
	    READ_ONCE(service->ep->dcp->typec_cable_connected) &&
	    !READ_ONCE(service->ep->dcp->quiescing) &&
	    !READ_ONCE(service->ep->dcp->external_error))
		mod_delayed_work(system_freezable_wq,
				 &service->ep->dcp->typec_reconnect_wq, 0);
}

/* Native26 USB-C callbacks use the current Type-C PHY without changing its mode. */
static int dptxport_native26_call(struct apple_epic_service *service, u16 group, u32 command,
				const void *data, size_t size, void *reply, size_t room)
{
	struct dptx_port *port = service->cookie;
	struct apple_dcp *dcp = service->ep->dcp;
	union phy_configure_opts capacity = {};
	int ret;

	if (group == 1 && (command == 3 || command == 4))
		return dptx_j700_training(service, command == 3, data, size, reply, room);
	if (group || (size && !data))
		return -EOPNOTSUPP;
	memset(reply, 0, room);
	memcpy(reply, data, min(size, room));
	if (room >= 4)
		put_unaligned_le32(0, reply);
	switch (command) {
	case DPTX_APCALL_ACTIVATE:
		if (!port->atcphy)
			return -ENODEV;
		ret = phy_validate(port->atcphy, PHY_MODE_DP, 0, &capacity);
		if (ret || capacity.dp.lanes < 2)
			return ret ?: -EINVAL;
		return dcp_direct_crossbar_link(dcp, true);
	case DPTX_APCALL_DEACTIVATE:
		return dcp_direct_crossbar_link(dcp, false);
	case DPTX_APCALL_WILL_CHANGE_LINKG_CONFIG:
		memset(reply, 0, room);
		return dcp_direct_crossbar_link(dcp, false);
	case DPTX_APCALL_DID_CHANGE_LINK_CONFIG:
		memset(reply, 0, room);
		mdelay(10);
		return port->link_rate ? dcp_direct_crossbar_link(dcp, true) : 0;
	case DPTX_APCALL_GET_MAX_DRIVE_SETTINGS:
		if (room < 28)
			return -EINVAL;
		memset(reply, 0, room);
		put_unaligned_le32(3, reply + 20);
		put_unaligned_le32(3, reply + 24);
		return 0;
	case DPTX_APCALL_SET_DRIVE_SETTINGS:
		return -EOPNOTSUPP;
	case DPTX_APCALL_GET_DRIVE_SETTINGS:
		return dptx_j700_training(service, false, data, size, reply, room);
	case DPTX_APCALL_GET_MAX_LINK_RATE:
		if (room < 32)
			return -EINVAL;
		memset(reply, 0, room);
		put_unaligned_le32(LINK_RATE_HBR2, reply + 16);
		return 0;
	case DPTX_APCALL_GET_LINK_RATE:
		if (room < 32)
			return -EINVAL;
		memset(reply, 0, room);
		put_unaligned_le32(port->link_rate, reply + 16);
		return 0;
	case DPTX_APCALL_SET_LINK_RATE:
		if (size < 32 || room < 32)
			return -EINVAL;
		switch (get_unaligned_le32(data + 16)) {
		case 0:
		case LINK_RATE_RBR:
		case LINK_RATE_HBR:
		case LINK_RATE_HBR2:
		case LINK_RATE_HBR3:
			break;
		default:
			return -EINVAL;
		}
		ret = dcp_direct_crossbar_link(dcp, false);
		if (ret)
			return ret;
		return dptxport_call_set_link_rate(service, data, size, reply, room);
	case DPTX_APCALL_GET_MAX_LANE_COUNT:
		if (room < 32 || !port->atcphy)
			return -EINVAL;
		ret = phy_validate(port->atcphy, PHY_MODE_DP, 0, &capacity);
		if (ret || capacity.dp.lanes < 2 || capacity.dp.lanes > 4)
			return ret ?: -EINVAL;
		port->native26_max_lanes = capacity.dp.lanes;
		memset(reply, 0, room);
		put_unaligned_le64(capacity.dp.lanes, reply + 16);
		return 0;
	case DPTX_APCALL_SET_ACTIVE_LANE_COUNT: {
		u64 lanes;

		if (size < 32 || room < 32)
			return -EINVAL;
		lanes = get_unaligned_le64(data + 16);
		ret = dptx_j700_validate_lanes(port, lanes);
		if (ret)
			return ret;
		port->lane_count = lanes;
		put_unaligned_le64(lanes, reply + 16);
		if (lanes)
			complete(&port->linkcfg_completion);
		return 0;
	}
	case DPTX_APCALL_GET_ACTIVE_LANE_COUNT:
		if (room < 32)
			return -EINVAL;
		memset(reply, 0, room);
		put_unaligned_le64(port->lane_count, reply + 16);
		return 0;
	case DPTX_APCALL_GET_SUPPORTS_HPD:
		if (room < 32)
			return -EINVAL;
		memset(reply, 0, room);
		put_unaligned_le32(1, reply + 16);
		return 0;
	case DPTX_APCALL_GET_SUPPORTS_DOWN_SPREAD:
		if (room < 32)
			return -EINVAL;
		memset(reply, 0, room);
		return 0;
	case DPTX_APCALL_SET_TILED_DISPLAY_HINTS:
		if (room < 4)
			return -EINVAL;
		put_unaligned_le32(1, reply);
		return 0;
	case DPTX_APCALL_GET_VIRTUAL_DEVICE_MODE:
		memset(reply, 0, room);
		return 0;
	default:
		return dptxport_call(service, command, data, size, reply, room);
	}
}

static int dptxport_v2_group_call(struct apple_epic_service *service, u16 group, u32 command,
			       const void *data, size_t size, void *reply, size_t room)
{
	if (dcp_is_ext26(service->ep->dcp))
		return dptxport_native26_call(service, group, command, data, size, reply, room);
	if (group == 1 && command == DPTX_APCALL_SET_DRIVE_SETTINGS)
		return dptx_j700_training(service, true, data, size, reply, room);
	if (group == 1 && command == DPTX_APCALL_GET_DRIVE_SETTINGS)
		return dptx_j700_training(service, false, data, size, reply, room);
	if (group)
		return -EOPNOTSUPP;
	if (command == DPTX_APCALL_SET_DRIVE_SETTINGS)
		return -EOPNOTSUPP;
	if (command == DPTX_APCALL_GET_DRIVE_SETTINGS)
		return dptx_j700_training(service, false, data, size, reply, room);
	return dptxport_call(service, command, data, size, reply, room);
}

/*
 * Group 1 calls 3 and 4 come around link (re)configuration, audio prepare
 * included. Handled as group 0's SET and GET_DRIVE_SETTINGS, which have
 * the same numbers, they stored addresses from their payload as drive
 * settings, and DCP then refused to start audio to a TV behind a USB-C to
 * HDMI adapter (M2 Pro, 13.5 firmware). Answer each with its request, with
 * +0x00..0x03 cleared for (1, 3), and +0x10..0x13 and everything from +0x20
 * cleared for (1, 4).
 */
static int dptxport_call_group1(u32 command, const void *data,
				size_t data_size, void *reply, size_t reply_size)
{
	size_t size = min(reply_size, data_size);

	memcpy(reply, data, size);
	if (command == 3) {
		memset(reply, 0, min_t(size_t, size, 0x4));
	} else if (size > 0x10) {
		memset(reply + 0x10, 0, min_t(size_t, size - 0x10, 0x4));
		if (size > 0x20)
			memset(reply + 0x20, 0, size - 0x20);
	}
	return 0;
}

static int dptxport_group_call(struct apple_epic_service *service, u16 group,
			       u32 command, const void *data, size_t size,
			       void *reply, size_t room)
{
	struct dptx_port *dptx = service->cookie;

	/*
	 * Keep the T8140 external (J700) training and its refusal policy
	 * distinct. It keys on that profile, not on the AFK v2 codec, which
	 * firmware 27 speaks with the common DPTX calls.
	 */
	if (dcp_is_external_h17p(service->ep->dcp))
		return dptxport_v2_group_call(service, group, command, data,
					     size, reply, room);

	/*
	 * Firmware 27: bit 0 of the group word only flags a variable-length
	 * payload. Both share one call table, so dispatch by command.
	 */
	if (service->ep->dcp->fw_compat == DCP_FIRMWARE_V_27_0)
		group &= ~1;

	/* Legacy dispatch is by command, except the tested 13.5 group-1 calls. */
	if (service->ep->dcp->fw_compat == DCP_FIRMWARE_V_13_5 &&
	    group == 1 && (command == 3 || command == 4))
		return dptxport_call_group1(command, data, size, reply, room);
	if (service->ep->dcp->fw_compat == DCP_FIRMWARE_V_12_3 ||
	    service->ep->dcp->fw_compat == DCP_FIRMWARE_V_13_5)
		return dptxport_call(service, command, data, size, reply, room);

	if (!group)
		return dptxport_call(service, command, data, size, reply, room);

	trace_dptxport_apcall(dptx, group, command, size);
	dev_dbg(service->ep->dcp->dev, "DPTXPort: APCALL %u:%u (%zu bytes)\n",
		group, command, size);
	if (size)
		print_hex_dump_debug("DPTXPort: apcall data: ",
				     DUMP_PREFIX_OFFSET, 16, 1, data,
				     min(size, (size_t)64), true);

	if (group == 1 && (command == 3 || command == 4))
		return dptxport_call_group1(command, data, size, reply, room);

	/*
	 * Echo it, as group 0 acks an unhandled call: no reply might stall
	 * DCP's caller.
	 */
	dev_warn_ratelimited(service->ep->dcp->dev,
			     "DPTXPort: unknown AP call %u:%u, echoing it\n",
			     group, command);
	memcpy(reply, data, min(room, size));
	return 0;
}

static void dptxport_teardown(struct apple_epic_service *service)
{
	dcp_180hz_invalidate(service->ep->dcp);
	dptx_service_unbind(service);
}

static const struct apple_epic_service_ops dptxep_ops[] = {
	{
		.name = "AppleDCPDPTXRemotePort",
		.prepare = dptxport_prepare,
		.teardown = dptxport_teardown,
		.init = dptxport_init,
		.init_props = dptxport_init_props,
		.call = dptxport_call,
		.call_v2 = dptxport_group_call,
	},
	/* T6030 14.7 announces the port by name, possibly without a class. */
	{
		.name = "dcpdptx-port-epic",
		.prepare = dptxport_prepare,
		.teardown = dptxport_teardown,
		.init = dptxport_init,
		.init_props = dptxport_init_props,
		.call = dptxport_call,
	},
	{
		.name = "dcp-lpdptx-port-epic",
		.prepare = dptxport_prepare,
		.teardown = dptxport_teardown,
		.init = dptxport_init,
		.call = dptxport_call,
	},
	{}
};

/*
 * Group 1 calls 3 and 4 of compact DPTX carry an 80-byte record: keep the
 * first 32 bytes, clear the result word (at 0 for 3, at 16 for 4) and never
 * echo the pointer-bearing tail.
 */
static int dptxport_compact_group1(u32 command, const void *data, size_t size,
				   void *reply, size_t room)
{
	size_t preserved = min_t(size_t, 32, min(size, room));
	size_t result = command == 3 ? 0 : 16;

	if (command != 3 && command != 4)
		return -EOPNOTSUPP;
	memcpy(reply, data, preserved);
	if (room > preserved)
		memset(reply + preserved, 0, room - preserved);
	if (room < result + sizeof(__le32))
		return -EINVAL;
	memset(reply + result, 0, sizeof(__le32));
	return 0;
}

static int dptxport_compact_call(struct apple_epic_service *service, u16 group,
				 u32 command, const void *data, size_t size,
				 void *reply, size_t room)
{
	if (group)
		dev_dbg(service->ep->dcp->dev, "DPTX callback group %u command %u size %zu reply %zu\n",
			group, command, size, room);
	if (group == 1)
		return dptxport_compact_group1(command, data, size, reply, room);
	if (group)
		return -EOPNOTSUPP;
	return dptxport_call(service, command, data, size, reply, room);
}

static const struct apple_epic_service_ops dptxep_compact_ops[] = {
	{
		.name = "dcpdptx-port-epic",
		.prepare = dptxport_prepare,
		.teardown = dptxport_teardown,
		.init = dptxport_init,
		.call_v2 = dptxport_compact_call,
	},
	{}
};

/*
 * The DPTX port services of a desktop 26.x external processor (T6041
 * dcpext), on EPIC2C (0x2c): wait for both ports, then open port 0.
 */
int dptxep_init_desktop(struct apple_dcp *dcp, u32 endpoint)
{
	struct apple_dcp_afkep *ep;
	unsigned long timeout = msecs_to_jiffies(1000);
	u32 port;
	int ret;

	init_completion(&dcp->dptxport[0].enable_completion);
	init_completion(&dcp->dptxport[1].enable_completion);
	init_completion(&dcp->dptxport[0].linkcfg_completion);
	init_completion(&dcp->dptxport[1].linkcfg_completion);
	for (port = 0; port < ARRAY_SIZE(dcp->dptxport); port++)
		WRITE_ONCE(dcp->dptxport[port].staged, true);

	ep = afk_init(dcp, endpoint, dptxep_compact_ops);
	if (IS_ERR(ep)) {
		for (port = 0; port < ARRAY_SIZE(dcp->dptxport); port++)
			WRITE_ONCE(dcp->dptxport[port].staged, false);
		return PTR_ERR(ep);
	}
	/*
	 * A T8132 dcpext's firmware can answer a teardown call after it
	 * timed out; keep such a call until its answer, see
	 * dcp_dptx_release_locked().
	 */
	ep->compact_keep_orphans = dcp_is_t8132_ext(dcp);
	/* Pairs with smp_load_acquire() in early RX before start replies arrive. */
	smp_store_release(&dcp->dptxep, ep);

	ret = afk_start(ep);
	if (ret)
		goto fail;

	for (port = 0; port < dcp->hw.num_dptx_ports; port++) {
		ret = wait_for_completion_timeout(&dcp->dptxport[port].enable_completion,
						  timeout);
		if (!ret) {
			dev_warn(dcp->dev, "DPTX port %u service not announced\n", port);
			ret = -ETIMEDOUT;
			goto fail;
		}
		timeout = ret;
	}

	if (READ_ONCE(ep->compact) && dcp->dptxport[0].service) {
		ret = afk_start_service(dcp->dptxport[0].service);
		if (ret)
			goto fail;
	}

	/*
	 * Serialize final validation and publication of all required ports
	 * against concurrent RX teardown by holding their service locks
	 * together in fixed index order.
	 */
	{
		u32 count = min_t(u32, dcp->hw.num_dptx_ports,
				  ARRAY_SIZE(dcp->dptxport));
		struct apple_epic_service *svcs[ARRAY_SIZE(dcp->dptxport)] = {};
		unsigned long flags = 0;
		bool ok = count > 0;

		for (port = 0; port < count; port++) {
			svcs[port] = READ_ONCE(dcp->dptxport[port].service);
			if (!svcs[port])
				ok = false;
		}
		if (!ok) {
			ret = -ENODEV;
			goto fail;
		}
		spin_lock_irqsave(&svcs[0]->lock, flags);
		for (port = 1; port < count; port++) {
			if (svcs[port] != svcs[0])
				spin_lock_nested(&svcs[port]->lock, port);
		}
		for (port = 0; port < count; port++) {
			if (!svcs[port]->enabled || svcs[port]->torndown ||
			    READ_ONCE(dcp->dptxport[port].closed) ||
			    (READ_ONCE(ep->compact) &&
			     !READ_ONCE(svcs[port]->started))) {
				ok = false;
				break;
			}
		}
		if (ok) {
			for (port = 0; port < ARRAY_SIZE(dcp->dptxport); port++)
				WRITE_ONCE(dcp->dptxport[port].staged, false);
			for (port = count; port-- > 0;)
				dptx_service_publish(svcs[port]);
		}
		for (port = count; port-- > 1;) {
			if (svcs[port] != svcs[0])
				spin_unlock(&svcs[port]->lock);
		}
		spin_unlock_irqrestore(&svcs[0]->lock, flags);
		if (!ok) {
			ret = -ENODEV;
			goto fail;
		}
	}
	return 0;

fail:
	/* Fence any late RX announcements before withdrawing staged ports. */
	afk_quiesce(ep);
	for (port = 0; port < ARRAY_SIZE(dcp->dptxport); port++) {
		WRITE_ONCE(dcp->dptxport[port].staged, false);
		if (dcp->dptxport[port].service)
			dptx_service_unbind(dcp->dptxport[port].service);
	}
	return ret;
}

static void dptx_controller_service_init(struct apple_epic_service *service,
					 const char *name, const char *class, s64 unit)
{
	complete(&service->ep->dcp->dptx_controller_ready);
	if (dcp_is_ext26(service->ep->dcp) &&
	    dptx_native_controllers_ready(service->ep->dcp)) {
		dev_dbg(service->ep->dcp->dev,
			 "native26 all four controller interfaces OPEN; port OPEN enabled\n");
		afk_service_retry(service->ep->dcp->dptxep);
	}
}

bool dptx_native_controllers_ready(struct apple_dcp *dcp)
{
	struct apple_dcp_afkep *ep = READ_ONCE(dcp->dptx_controller_ep);
	unsigned long flags, mask = 0;
	u32 i;

	if (IS_ERR_OR_NULL(ep))
		return false;
	for (i = 0; i < min_t(u32, READ_ONCE(ep->num_channels), AFK_MAX_CHANNEL); i++) {
		struct apple_epic_service *service = &ep->services[i];

		spin_lock_irqsave(&service->lock, flags);
		if (service->enabled && !service->torndown)
			mask |= (unsigned long)service->cookie;
		spin_unlock_irqrestore(&service->lock, flags);
	}
	return mask == 0xf;
}

static int dptx_native_controller_prepare(struct apple_epic_service *service,
					 const char *name, const char *class, s64 unit)
{
	unsigned int kind;

	if (!name || !class || strcmp(class, "AppleDCPDPTXController") ||
	    unit < 0 || unit > 1)
		return -EINVAL;
	if (!strcmp(name, "dcpav-controller-epic"))
		kind = 0;
	else if (!strcmp(name, "dcpdp-controller-epic"))
		kind = 1;
	else
		return -EINVAL;
	/* A bit identifies each unit's AV and DP interface, independently of channel. */
	service->cookie = (void *)(unsigned long)BIT(unit * 2 + kind);
	return 0;
}

static const struct apple_epic_service_ops dptx_native_controller_ops[] = {
	{
		.name = "AppleDCPDPTXController",
		.prepare = dptx_native_controller_prepare,
		.init = dptx_controller_service_init,
	},
	{}
};

static const struct apple_epic_service_ops dptx_controller_ops[] = {
	{
		.name = "AppleDCPDPTXController",
		.init = dptx_controller_service_init,
	},
	{}
};

int dptx_controller_init(struct apple_dcp *dcp)
{
	struct apple_dcp_afkep *ep;
	int ret;

	init_completion(&dcp->dptx_controller_ready);
	ep = afk_init(dcp, DPTX_CONTROLLER_ENDPOINT,
		      dcp_is_ext26(dcp) ? dptx_native_controller_ops : dptx_controller_ops);
	if (IS_ERR(ep))
		return PTR_ERR(ep);
	/* Controller interfaces require the same OPEN handshake as the port. */
	ep->wire_v2 = dcp_is_ext26(dcp) ||
		(dcp->hw.dptx_controller && dcp->fw_compat == DCP_FIRMWARE_V_27_0) ||
		dcp->hw.iomfb_method_profile ==
		DCP_IOMFB_METHODS_H17P_EXTERNAL;
	dcp->dptx_controller_ep = ep;

	ret = afk_start(ep);
	if (ret)
		return ret;
	if (dcp_is_ext26(dcp))
		return 0; /* Native OPEN follows A401. */
	if (!wait_for_completion_timeout(&dcp->dptx_controller_ready,
					 msecs_to_jiffies(1000)))
		return -ETIMEDOUT;

	return 0;
}

int dptxep_init(struct apple_dcp *dcp)
{
	struct apple_dcp_afkep *ep;
	bool wire_v2 = dcp_is_ext26(dcp) || dcp->fw_compat == DCP_FIRMWARE_V_27_0 ||
		dcp->hw.iomfb_method_profile ==
		DCP_IOMFB_METHODS_H17P_EXTERNAL;
	int ret;
	u32 port;
	unsigned long timeout = msecs_to_jiffies(1000);

	init_completion(&dcp->dptxport[0].enable_completion);
	init_completion(&dcp->dptxport[1].enable_completion);
	init_completion(&dcp->dptxport[0].linkcfg_completion);
	init_completion(&dcp->dptxport[1].linkcfg_completion);

	ep = afk_init(dcp, dcp->hw.dptx_endpoint ?:
		      (wire_v2 && !dcp_is_ext26(dcp) ? DPTX_ENDPOINT_V2 : DPTX_ENDPOINT),
		      dptxep_ops);
	if (IS_ERR(ep))
		return PTR_ERR(ep);
	ep->wire_v2 = wire_v2;
	/*
	 * Firmware 27 T8132: the answer to a timed-out call may free a held
	 * port (dcp_t8132_port_work()). A new endpoint has no call outstanding.
	 */
	if (dcp_t8132_ext_hw(dcp) && !dcp_is_t8132_ext(dcp)) {
		ep->late_reply_work = &dcp->t8132_port_work;
		scoped_guard(mutex, &dcp->hpd_mutex) {
			WRITE_ONCE(dcp->t8132_release_late, false);
			WRITE_ONCE(dcp->t8132_release.state, AFK_TICKET_IDLE);
		}
	}
	dcp->dptxep = ep;

	ret = afk_start(dcp->dptxep);
	if (ret)
		return ret;

	if (dcp_is_ext26(dcp))
		return 0; /* Native OPEN follows A401; publication retries discovery. */
	for (port = 0; port < dcp->hw.num_dptx_ports; port++) {
		ret = wait_for_completion_timeout(&dcp->dptxport[port].enable_completion,
						timeout);
		if (!ret) {
			/*
			 * 14.7 does not announce the port during boot. A fake
			 * channel 0 is interface_id 0, and the firmware answers
			 * kIOReturnNoDevice (0xe00002c0). Leave the endpoint
			 * up so a later announce can still bind.
			 */
			/*
			 * A firmware-27 external processor, or a firmware-27
			 * DCP with Type-C routes, whose ports are not on this
			 * endpoint announces nothing here either (a 27.2 DCP on
			 * DPTX_ENDPOINT_V2 where its firmware does not advertise
			 * DPTX_ENDPOINT, see dcp_v27_dptx_layout()).
			 */
			if (dcp_fw_is_14_7(dcp) || dcp_is_ext26(dcp) ||
			    (dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
			     dcp_has_external_output(dcp))) {
				dev_info(dcp->dev,
					 "DPTX port %u not announced yet\n", port);
				return 0;
			}
			dev_warn(dcp->dev, "DPTX transport ready but port %u service not announced\n",
				 port);
			return -ETIMEDOUT;
		} else if (ret < 0) {
			return ret;
		}
		timeout = ret;
	}

	return dcp_180hz_init(dcp);
}

static void dpav_ctrl_bind(struct apple_epic_service *service, const char *name,
			   const char *class, s64 unit)
{
	struct apple_dcp *dcp = service->ep->dcp;

	dev_info(dcp->dev,
		 "DPAV service %s class %s unit %lld channel %u\n",
		 name ? name : "", class ? class : "", unit, service->channel);
	if (name && !strcmp(name, "dcpav-controller-epic")) {
		dcp->dpav_ctrl = service;
		complete_all(&dcp->dpav_ctrl_ready);
	}
}

static const struct apple_epic_service_ops dpav_ctrl_ops[] = {
	{
		.name = "dcpav-controller-epic",
		.init = dpav_ctrl_bind,
	},
	{
		.name = "DCPAVController",
		.init = dpav_ctrl_bind,
	},
	{
		.name = "dcpdp-controller-epic",
		.init = dpav_ctrl_bind,
	},
	{}
};

int dpav_ctrl_init(struct apple_dcp *dcp)
{
	int ret;

	init_completion(&dcp->dpav_ctrl_ready);
	dcp->dpavctrlep = afk_init(dcp, DPAV_CTRL_ENDPOINT, dpav_ctrl_ops);
	if (IS_ERR(dcp->dpavctrlep))
		return PTR_ERR(dcp->dpavctrlep);

	ret = afk_start(dcp->dpavctrlep);
	if (ret) {
		dev_warn(dcp->dev, "DPAV controller endpoint failed to start: %d\n",
			 ret);
		return 0;
	}

	if (!wait_for_completion_timeout(&dcp->dpav_ctrl_ready,
					 msecs_to_jiffies(1000)))
		dev_info(dcp->dev, "DPAV controller did not announce a service\n");
	return 0;
}
