#ifndef __APPLE_DCP_DPTXEP_H__
#define __APPLE_DCP_DPTXEP_H__

#include <linux/phy/phy.h>
#include <linux/mux/consumer.h>
#include "dcp-peer-v27.h"

enum dptx_apcall {
	DPTX_APCALL_ACTIVATE = 0,
	DPTX_APCALL_DEACTIVATE = 1,
	DPTX_APCALL_GET_MAX_DRIVE_SETTINGS = 2,
	DPTX_APCALL_SET_DRIVE_SETTINGS = 3,
	DPTX_APCALL_GET_DRIVE_SETTINGS = 4,
	DPTX_APCALL_WILL_CHANGE_LINKG_CONFIG = 5,
	DPTX_APCALL_DID_CHANGE_LINK_CONFIG = 6,
	DPTX_APCALL_GET_MAX_LINK_RATE = 7,
	DPTX_APCALL_GET_LINK_RATE = 8,
	DPTX_APCALL_SET_LINK_RATE = 9,
	DPTX_APCALL_GET_MAX_LANE_COUNT = 10,
	DPTX_APCALL_GET_ACTIVE_LANE_COUNT = 11,
	DPTX_APCALL_SET_ACTIVE_LANE_COUNT = 12,
	DPTX_APCALL_GET_SUPPORTS_DOWN_SPREAD = 13,
	DPTX_APCALL_GET_DOWN_SPREAD = 14,
	DPTX_APCALL_SET_DOWN_SPREAD = 15,
	DPTX_APCALL_GET_SUPPORTS_LANE_MAPPING = 16,
	DPTX_APCALL_SET_LANE_MAP = 17,
	DPTX_APCALL_GET_SUPPORTS_HPD = 18,
	DPTX_APCALL_FORCE_HOTPLUG_DETECT = 19,
	DPTX_APCALL_INACTIVE_SINK_DETECTED = 20,
	DPTX_APCALL_SET_TILED_DISPLAY_HINTS = 21,
	DPTX_APCALL_DEVICE_NOT_RESPONDING = 22,
	DPTX_APCALL_DEVICE_BUSY_TIMEOUT = 23,
	DPTX_APCALL_DEVICE_NOT_STARTED = 24,
	DPTX_APCALL_SET_RESOURCE_AVAILABLE = 25,
	DPTX_APCALL_GET_VIRTUAL_DEVICE_MODE = 26,
};

#define DCPDPTX_REMOTE_PORT_CORE GENMASK(3, 0)
#define DCPDPTX_REMOTE_PORT_ATC GENMASK(7, 4)
#define DCPDPTX_REMOTE_PORT_DIE GENMASK(11, 8)
#define DCPDPTX_REMOTE_PORT_CONNECTED BIT(15)
#define DCPDPTX_REMOTE_PORT_SUPPORTS_HPD BIT(8)
/* Connection attributes of a T6050 tunnel: the DP IN it starts at, 1..4 */
#define DCPDPTX_REMOTE_PORT_DPIN GENMASK(15, 13)

enum dptx_link_rate {
	LINK_RATE_RBR = 0x06,
	LINK_RATE_HBR = 0x0a,
	LINK_RATE_HBR2 = 0x14,
	LINK_RATE_HBR3 = 0x1e,
	/* 128b/132b: 0x80 | the rate's DPCD 0x2215 bit */
	LINK_RATE_UHBR10 = 0x81,
	LINK_RATE_UHBR20 = 0x82,
};

struct apple_epic_service;

struct dptx_port {
	struct dcp_dptx_caps caps;
	bool enabled, connected;
	/*
	 * A display requested by a connect that failed, whose release was not
	 * sent or was refused: the next release sends it again
	 * (dcp_dptx_release_locked()), and the next connect does so first.
	 */
	bool release_owed;
	/*
	 * The last release of the display timed out. The firmware may have
	 * carried it out late, so @connected may be stale.
	 */
	bool release_timed_out;
	/* A published session closed; unlike initial discovery, this is terminal. */
	bool closed;
	/* Compact initial discovery: hold port->enabled until startup completes. */
	bool staged;
	struct completion enable_completion;
	struct completion linkcfg_completion;
	u32 unit;
	struct apple_epic_service *service;
	union phy_configure_opts phy_ops;
	struct phy *atcphy;
	struct mux_control *mux;
	u32 lane_count;
	u32 native26_max_lanes;
	u32 link_rate, pending_link_rate;
	u32 drive_settings[2];
	u32 trained_voltage[4], trained_pre[4];
	u32 drive_voltage[4], drive_pre[4];
	/*
	 * Firmware 27 on a Thunderbolt DP tunnel: the drive settings DCP last
	 * set, {mode, voltage swing, pre-emphasis} per lane, as it sent them.
	 * Nothing applies them; GetDriveSettings returns them.
	 */
	u32 tunnel_drive[4][3];
	u32 tunnel_drive_count;
	/*
	 * The sink's tile topology as DCP reports it in SetTiledDisplayHints:
	 * tiles across and down, and this stream's tile. Valid once
	 * tile_hint is set; cleared whenever the port (re)connects.
	 */
	bool tile_hint;
	u8 tiles_h, tiles_v, tile_x, tile_y;
	/* The whole tiled display's size in pixels; valid with tile_hint. */
	u32 tile_width, tile_height;
};

int dptxport_validate_connection(struct apple_epic_service *service, u8 core,
				 u8 atc, u8 die);
int dptxport_connect(struct apple_epic_service *service, u8 core, u8 atc,
		     u8 die, bool supports_hpd);
int dptxport_request_display(struct apple_epic_service *service);
int dptxport_release_display(struct apple_epic_service *service);
struct afk_ticket;
int dptxport_release_display_ticket(struct apple_epic_service *service,
				    struct afk_ticket *ticket);
int dptxport_set_hpd(struct apple_epic_service *service, bool hpd);
int dptxport_set_hpd_timeout(struct apple_epic_service *service, bool hpd,
			     unsigned int timeout_ms);
int dptxport_sink_irq(struct apple_epic_service *service);

struct apple_dcp;
bool dptx_native_controllers_ready(struct apple_dcp *dcp);
int dpav_ctrl_init(struct apple_dcp *dcp);
#endif
