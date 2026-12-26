// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2021 Alyssa Rosenzweig */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mux/driver.h>
#include <linux/of_device.h>
#include <linux/of_graph.h>
#include <linux/phy/phy.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/soc/apple/display.h>
#include <linux/soc/apple/dp-tunnel.h>
#include <linux/soc/apple/pmp-report.h>
#include <linux/soc/apple/t8132.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_dp.h>
#include <linux/workqueue.h>

#include <drm/drm_file.h>

#include <kunit/static_stub.h>
#include <kunit/visibility.h>

#include "afk.h"
#include "cec.h"
#include "dcp.h"
#include "dcp-fabric.h"
#include "dcp-fabric-effects.h"
#include "dcp-hdmi.h"
#include "ibootep.h"
#include "dcp-internal.h"
#include "dptx-service.h"
#include "iomfb_m4.h"
#include "parser.h"
#include "t8132_ext_drm.h"

static bool tiled_split = true;
module_param(tiled_split, bool, 0644);
MODULE_PARM_DESC(tiled_split,
		 "Drive both halves of a tiled Thunderbolt display (LG UltraFine 5K) on one pipeline, through its two DPTX ports (default: on)");

/*
 * The hybrid pipeline (dcpext0: fixed HDMI PHY + Type-C routes) normally
 * comes last for a Type-C port, kept for an HDMI display.  On the J616s it
 * is also the only pipe that can be the primary of a two-pipe display
 * (firmware endpoint 1; the pipes merge upwards only): with this set a
 * Type-C port takes it first, so a 7680 px sink on USB-C can pair with
 * dcpext1 as its peer.  -1 follows the device tree; a write applies at
 * once, handing the hybrid between an HDMI display and a Type-C display
 * wider than one pipe (one monitor on two inputs: the desktop's choice of
 * input, the monitor cannot tell which one it shows).
 */
static int typec_hybrid_first = -1;

static void dcp_fabric_hybrid_policy_changed(void);

static int dcp_typec_hybrid_first_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_int(val, kp);

	if (!ret)
		dcp_fabric_hybrid_policy_changed();
	return ret;
}

static const struct kernel_param_ops dcp_typec_hybrid_first_ops = {
	.set = dcp_typec_hybrid_first_set,
	.get = param_get_int,
};
module_param_cb(typec_hybrid_first, &dcp_typec_hybrid_first_ops, &typec_hybrid_first, 0644);
MODULE_PARM_DESC(typec_hybrid_first,
		 "Hybrid (HDMI) pipeline: -1 from the device tree (default), 0 HDMI display first, 1 Type-C display first (dual-pipe primary)");

/* Set by a pipeline whose device tree asks for it (apple,typec-hybrid-first). */
static bool typec_hybrid_first_dt;

void dcp_typec_hybrid_first_dt(void)
{
	WRITE_ONCE(typec_hybrid_first_dt, true);
}

static bool dcp_typec_hybrid_first(void)
{
	int policy = READ_ONCE(typec_hybrid_first);

	return policy < 0 ? READ_ONCE(typec_hybrid_first_dt) : policy > 0;
}

/* J714s: how long a tunnel's last pipeline is held for its return, in running time */
#define DCP_TB_STICKY_MS	20000

/*
 * Set from the PREPARE event of a system sleep to its POST event. A Thunderbolt
 * port that is powered off for the sleep takes its tunnels down at PREPARE,
 * before pm_suspend_target_state is set.
 */
static bool dcp_fabric_sleeping;

static int dcp_fabric_pm_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	switch (action) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
		WRITE_ONCE(dcp_fabric_sleeping, true);
		break;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
		WRITE_ONCE(dcp_fabric_sleeping, false);
		break;
	}
	return NOTIFY_DONE;
}

/* Ahead of the port drivers' notifiers; refuses nothing, so each PREPARE gets its POST. */
static struct notifier_block dcp_fabric_pm_nb = {
	.notifier_call = dcp_fabric_pm_notify,
	.priority = INT_MAX,
};

int dcp_fabric_pm_register(void)
{
	return register_pm_notifier(&dcp_fabric_pm_nb);
}

void dcp_fabric_pm_unregister(void)
{
	unregister_pm_notifier(&dcp_fabric_pm_nb);
}

struct apple_dcp_typec_port {
	struct dcp_fabric_port core;
	struct dcp_fabric_plan plan;
	struct list_head link;
	struct list_head routes;
	struct device_node *connector_np;
	/* The owner slots, as core.owner[] (see dcp_fabric_tunnel_owner()). */
	union {
		struct {
			struct apple_dcp_typec_route *owner;
			struct apple_dcp_typec_route *secondary_owner;
			/*
			 * T6050 (fixed CRTCs): each pipeline drives one DP IN,
			 * so DP IN 2 and 3 get slots of their own instead of
			 * sharing DP IN 0/1's (see dcp_tb_slot()). Always NULL
			 * elsewhere.
			 */
			struct apple_dcp_typec_route *dpin_owner[2];
		};
		struct apple_dcp_typec_route *slots[DCP_FABRIC_DPIN_MAX];
	};
	/* Keep a port on its last DCP while that pipeline remains free. */
	struct apple_dcp_typec_route *preferred_route;
	/* DRM connector for this physical port, driven by whichever DCP owns it */
	struct apple_connector *connector;
	/* A second logical stream through this port's USB4 dock. */
	struct apple_connector *secondary_connector;
	/* tiled_split: the pipeline whose DPTX port 1 carries dpin1 */
	struct apple_dcp *split_dcp;
	/* how long dpin1 waits for dpin0's tile hint before routing normally */
	unsigned long tile_hint_deadline;
	/* last mux state acted on, to collapse the per-candidate notifications */
	struct typec_altmode *applied_alt;
	unsigned long applied_mode;
	u32 applied_status;
	u32 applied_conf;
	bool applied_valid;
	/* SAFE preparation retains this owner until the set phase completes. */
	bool safe_pending;
	bool safe_finish_ready;
	bool hpd;
	/* Direct DP-alt: the port is in DP mode, routed or not, and its HPD. */
	bool dp_wanted;
	bool dp_hpd;
	/* the wait for a pipeline was logged since the port entered DP mode */
	bool busy_noted;
	/* the wait for the DRM device's registration was logged */
	bool drm_wait_noted;
	/* dcp_typec_rebalance_locked()'s plan for the port's two streams */
	struct apple_dcp_typec_route *target;
	struct apple_dcp_typec_route *secondary_target;
	/* left out of the plan: its planned pipeline is held by a tunnel */
	bool plan_dark;
	/*
	 * HDMI display first (typec_hybrid_first): the display on this port
	 * has given both pipes to an HDMI display wider than one pipe and
	 * waits, routed nowhere, until that one fits one pipe or leaves.
	 */
	bool typec_yielded;
	/*
	 * Its display was released for a firmware sleep (dcp_fabric_sleep_release()): no
	 * port state is applied until the wake, and the first one after it routes anew.
	 */
	bool sleep_held;
	/*
	 * Held because the display did not return after a wake (dcp_fabric_sleep_withdraw()):
	 * the next wake, or the cable leaving the port, ends the hold.
	 */
	bool sleep_withdrawn;
	/*
	 * J714s: each DP IN stream's last pipeline, while its tunnel came down (a router's sleep,
	 * an unplug): its tunnel goes back there for a while, so that the display keeps its
	 * connector (connectors are port/pipeline pairs here).
	 */
	struct apple_dcp_typec_route *tb_last[2];
	unsigned long tb_last_until[2];
};

static DEFINE_MUTEX(dcp_typec_fabric_lock);

static LIST_HEAD(dcp_typec_ports);
/* hybrid-first hand-over (dcp_hybrid_work()), under dcp_typec_fabric_lock: */
/* when the hybrid last changed hands, 0 if never */
static unsigned long dcp_hybrid_moved;
/* failed takes of the hybrid since the last success or Type-C DP exit */
static unsigned int dcp_hybrid_fails;
#define DCP_HYBRID_MAX_FAILS	2
/* Current DTs use the same stream policy and capacity on every physical port. */
static atomic_t dcp_ordered_dual_stream_routes = ATOMIC_INIT(0);
static atomic_t dcp_pinned_dual_stream_routes = ATOMIC_INIT(0);

static enum dcp_fabric_presence_state dcp_hdmi_presence(struct apple_dcp *dcp);
static void dcp_hdmi_update_locked(struct apple_dcp *dcp, bool from_irq);
static int dcp_hdmi_read_hpd(void *ctx);
static bool dcp_hdmi_borrowed(void *ctx);

bool dcp_is_typec_output(struct apple_dcp *dcp)
{
	return dcp->active_typec_route ||
	       dcp->fixed_connector_type == DRM_MODE_CONNECTOR_USB;
}

bool dcp_is_usb4_output(struct apple_dcp *dcp)
{
	return dcp->active_typec_route && dcp->active_typec_route->tunnel;
}

/* SoC flow support and board wiring are separate qualifications. */
bool dcp_uses_t6020_tunnel_flow(struct apple_dcp *dcp)
{
	struct apple_dcp_typec_route *route = READ_ONCE(dcp->active_typec_route);
	bool connector_wired = route && apple_dp_tunnel_dual_stream(route->port->connector_np);

	return dcp_fabric_t6020_flow(dcp_is_usb4_output(dcp),
				     dcp->hw.t6020_tunnel_flow, connector_wired);
}

bool dcp_hdmi_port_attached(struct apple_dcp *dcp)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_hdmi_port_attached, dcp);

	return dcp->hdmi_hpd && !READ_ONCE(dcp->active_typec_route) &&
	       gpiod_get_value_cansleep(dcp->hdmi_hpd) > 0;
}

bool dcp_t8132_ext_m4_node(const struct device_node *np)
{
	return of_device_is_compatible(np, "apple,t8132-dcpext") &&
	       !apple_t8132_dcpext_v27_2(np);
}

bool dcp_is_t8132_ext(const struct apple_dcp *dcp)
{
	return dcp_t8132_ext_m4_node(dcp->dev->of_node);
}

bool dcp_t8132_ext_hw(const struct apple_dcp *dcp)
{
	return of_device_is_compatible(dcp->dev->of_node, "apple,t8132-dcpext");
}

/*
 * A route of a T8132 dcpext whose PHY has no DP alt mode, whichever firmware
 * backend drives the dcpext: the crossbar's DP PHY output has nothing behind
 * it. The board marks the PHYs wired for DP alt mode (apple,dp-alt-mode).
 */
static bool dcp_typec_route_no_dp_alt(const struct apple_dcp_typec_route *route)
{
	if (!dcp_t8132_ext_hw(route->dcp))
		return false;
	return IS_ERR_OR_NULL(route->phy) ||
	       !of_property_read_bool(route->phy->dev.of_node, "apple,dp-alt-mode");
}

/*
 * Whether the device tree describes a display fabric block (@compatible),
 * looked up once. The T6030 and T6050 crossbars below stand for how their
 * ATC PHYs feed the tunnel pixel clocks and when their firmware brings a
 * tunnel up; a later SoC that reuses the block lists its compatible and gets
 * the same handling.
 */
static bool dcp_fabric_has_block(int *cache, const char *compatible)
{
	int has = READ_ONCE(*cache);

	if (has < 0) {
		struct device_node *np = of_find_compatible_node(NULL, NULL, compatible);

		has = !!np;
		of_node_put(np);
		WRITE_ONCE(*cache, has);
	}
	return has;
}

/* T6030 display crossbar: only even sources feed the DP IN pixel clocks. */
static bool dcp_fabric_t6030_xbar(void)
{
	static int cache = -1;

	return dcp_fabric_has_block(&cache, "apple,t6030-display-crossbar");
}

/*
 * T6050 display crossbar (one per ATC, the T8142 layout): its ATC PHY
 * (atc-t6050-dp.c) runs one tunnel pixel clock per DP IN.
 */
static bool dcp_fabric_t6050_xbar(void)
{
	static int cache = -1;

	return dcp_fabric_has_block(&cache, "apple,t6050-display-crossbar");
}

/*
 * DP IN outputs (bits 0/1) whose tunnel pixel clock source @route cannot be:
 * T6030 even sources only, T8132 its dcpexts (2 and 4), others any.
 */
static u8 dcp_route_tunnel_clock_blocked(const struct apple_dcp_typec_route *route)
{
	/* A panel's pipe drives a Type-C display over DP alt mode only. */
	if (route->dcp->clamshell)
		return BIT(0) | BIT(1);
	if (dcp_t8132_ext_hw(route->dcp))
		return (apple_dp_tunnel_t8132_pclk(route->mux_index, 0) < 0 ? BIT(0) : 0) |
		       (apple_dp_tunnel_t8132_pclk(route->mux_index, 1) < 0 ? BIT(1) : 0);
	return dcp_fabric_tunnel_clock_blocked(dcp_fabric_t6030_xbar(),
					       route->mux_index);
}

static bool dcp_typec_route_is_dp(const struct typec_mux_state *state)
{
	return state->alt && state->alt->svid == USB_TYPEC_DP_SID &&
	       state->mode >= TYPEC_DP_STATE_A &&
	       state->mode <= TYPEC_DP_STATE_F;
}

/* Keep a live fixed output on its own pipeline. */
static bool dcp_typec_route_fixed_output_busy(struct apple_dcp_typec_route *route)
{
	struct apple_dcp *dcp = route->dcp;

	if (dcp->fixed_connector_type == DRM_MODE_CONNECTOR_USB)
		return false;
	/* Its HDMI display gave the pipeline to a Type-C display. */
	if (READ_ONCE(dcp->hdmi_yielded))
		return false;
	/*
	 * A panel's pipe with a Type-C route drives its panel, with its first
	 * DPTX core, unless the lid is closed and the panel off
	 * (dcp->clamshell_free).
	 */
	if (dcp->clamshell)
		return !READ_ONCE(dcp->clamshell_free);
	/*
	 * The 14.7 firmware drives the internal panel on the IOMFB path.
	 * The DPTX service is a separate output, so the live panel does not
	 * occupy the Type-C route. An external processor's fixed output (a
	 * display behind the HDMI port) does, as on M1/M2.
	 */
	if (dcp->fw_compat == DCP_FIRMWARE_V_14_7 && !dcp->external)
		return false;
	return dcp_fabric_fixed_busy(false,
				     false,
				     dcp->fixed_connector && dcp->fixed_connector->connected,
				     !(dcp->fixed_connector && dcp->fixed_connector->connected) &&
				     dcp->hdmi_hpd &&
				     gpiod_get_value_cansleep(dcp->hdmi_hpd));
}

/* A port in SAFE retains this pipeline until the mux set phase completes. */
static bool dcp_typec_safe_held(struct apple_dcp *dcp)
{
	struct apple_dcp_typec_port *port;

	list_for_each_entry(port, &dcp_typec_ports, link)
		if (port->safe_pending && port->owner && port->owner->dcp == dcp)
			return true;
	return false;
}

/*
 * A pipeline that can take no Type-C display: its fixed output is live, or
 * it is a T6030 external processor that failed (handoff check, start, or a
 * stopped session), which drives nothing until reboot. Planned around and
 * passed over like a busy one, so that a healthy pipeline takes the port.
 */
static bool dcp_typec_route_busy(struct apple_dcp_typec_route *route)
{
	struct apple_dcp *dcp = route->dcp;

	return dcp_typec_route_fixed_output_busy(route) ||
	       (dcp->external_native && iomfb_v14_7_external_failed(dcp));
}

static bool dcp_typec_route_available(struct apple_dcp_typec_route *route)
{
	struct dcp_fabric_pipeline pipeline = {
		.owned = !!route->dcp->active_typec_route ||
			 dcp_typec_safe_held(route->dcp),
		.fixed_busy = dcp_typec_route_busy(route),
	};

	struct dcp_fabric_policy policy = { .dual_stream = dcp_typec_ordered_dual_stream(),
					    .hybrid_first = dcp_typec_hybrid_first() };

	pipeline.presence = dcp_hdmi_presence(route->dcp);
	return dcp_fabric_available(&pipeline, &policy);
}

/*
 * Machines whose USB4 docks carry two independent DP streams through one
 * port: DPIN0 drives the hybrid dcpext0, DPIN1 the Type-C-only dcpext1, and
 * each port has a second connector for the DPIN1 stream.
 */
bool dcp_typec_dual_stream(void)
{
	return atomic_read(&dcp_ordered_dual_stream_routes) > 0 ||
	       atomic_read(&dcp_pinned_dual_stream_routes) > 0;
}

/*
 * When the processors keep routes pinned on either DP IN, no ordering pass
 * pairs streams with pipelines.
 */
bool dcp_typec_ordered_dual_stream(void)
{
	bool wired = atomic_read(&dcp_ordered_dual_stream_routes) > 0;
	bool pinned = atomic_read(&dcp_pinned_dual_stream_routes) > 0;

	return dcp_fabric_ordered_dual_stream(wired, pinned);
}

static void dcp_typec_account_route(struct apple_dcp_typec_route *route, int delta)
{
	if (route->dual_stream)
		atomic_add(delta, route->dcp->hw.pinned_dual_stream ?
			   &dcp_pinned_dual_stream_routes : &dcp_ordered_dual_stream_routes);
}

/*
 * Do the Type-C routes of @dcp follow the CRTC a modeset pairs them with
 * (see dcp_typec_follow_crtc())? Direct routes and Thunderbolt tunnels,
 * on 12.3/13.5 only.
 */
bool dcp_typec_follows_crtc(struct apple_dcp *dcp)
{
	return dcp->nr_typec_routes &&
	       !dcp->external && !dcp->external_native &&
	       (dcp->fw_compat == DCP_FIRMWARE_V_12_3 ||
		dcp->fw_compat == DCP_FIRMWARE_V_13_5);
}

/* Do all pipelines that can drive @port let its routes follow their CRTC? */
static bool dcp_typec_port_follows(struct apple_dcp_typec_port *port)
{
	struct apple_dcp_typec_route *route;

	list_for_each_entry(route, &port->routes, port_link)
		if (!dcp_typec_follows_crtc(route->dcp))
			return false;
	return !list_empty(&port->routes);
}

static u32 dcp_typec_owner_mask(struct apple_dcp_typec_route *route,
				struct apple_connector *connector, bool tunnel)
{
	struct apple_dcp_typec_port *port = route->port;
	u32 owner = drm_crtc_mask(&route->dcp->crtc->base);

	if (!dcp_typec_follows_crtc(route->dcp))
		return owner;
	if (tunnel && connector == port->connector && port->secondary_connector &&
	    dcp_typec_ordered_dual_stream())
		return dcp_fabric_primary_tunnel_mask(connector->candidate_crtcs, owner,
						      port->secondary_connector->candidate_crtcs);
	return connector->candidate_crtcs;
}

static void dcp_typec_publish_owner(struct apple_dcp_typec_route *route,
				    struct apple_connector *connector, bool tunnel)
{
	if (connector->port_encoder && route->dcp->crtc && !dcp_typec_fixed_crtcs())
		connector->port_encoder->possible_crtcs = dcp_typec_owner_mask(route, connector, tunnel);
}

/*
 * T6050 establishes a tunnel on a processor before KMS sees its monitor.
 * Give each port/pipeline pair a connector whose capabilities stay fixed,
 * rather than publishing the current tunnel owner in possible_crtcs.
 */
bool dcp_typec_fixed_crtcs(void)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_typec_fixed_crtcs);

	return dcp_fabric_t6050_xbar();
}

static_assert(offsetof(struct apple_dcp_typec_port, dpin_owner[1]) ==
	      offsetof(struct apple_dcp_typec_port, slots[DCP_FABRIC_DPIN_MAX - 1]));

/*
 * The owner slot of a Thunderbolt DP IN. Elsewhere a port carries two
 * streams and DP IN n and n + 2 share a slot (dcp_fabric_dpin_slot()). With
 * fixed CRTCs every pipeline takes one DP IN of its own, so DP IN 2 and 3 get
 * separate slots and a third or fourth dock display can claim a free pipeline.
 */
static struct apple_dcp_typec_route **
dcp_tb_slot(struct apple_dcp_typec_port *port, unsigned int dpin)
{
	bool per_dpin = dpin < DCP_FABRIC_DPIN_MAX && dcp_typec_fixed_crtcs();

	return &port->slots[dcp_fabric_tunnel_owner(dpin, per_dpin)];
}

static bool dcp_typec_port_owned(const struct apple_dcp_typec_port *port)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(port->slots); i++)
		if (port->slots[i])
			return true;
	return false;
}

static bool dcp_typec_port_owner_is(const struct apple_dcp_typec_port *port,
				    const struct apple_dcp_typec_route *route)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(port->slots); i++)
		if (port->slots[i] == route)
			return true;
	return false;
}

/*
 * Does a Thunderbolt DP tunnel hold any of @port's slots? Its teardown is
 * its own path's, whichever DP IN went first.
 */
static bool dcp_typec_port_tunneled(const struct apple_dcp_typec_port *port)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(port->slots); i++)
		if (port->slots[i] && port->slots[i]->tunnel)
			return true;
	return false;
}

static struct apple_connector *
dcp_typec_route_connector(struct apple_dcp_typec_route *route, bool tunnel)
{
	if (dcp_typec_fixed_crtcs())
		return route->connector;
	return tunnel && dcp_fabric_dpin_slot(route->tunnel_dpin) ?
		route->port->secondary_connector : route->port->connector;
}

bool dcp_is_typec_only(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return !dcp->fixed_phy;
}

/*
 * Whether @phy's own PLL clocks the DP IN adapters of its USB4 router, so that
 * the tunnel's pixel clock is set through phy_configure(), a property of the
 * PHY: the T6040 ATC PHY (M4 Pro/Max, also on T6041) feeds DP IN 0 and 1 from
 * its AUSPLL. Such a PHY also needs no apple_atc_dp_tunnel_open().
 */
static bool dcp_phy_clocks_tunnel(struct phy *phy)
{
	return phy && of_device_is_compatible(phy->dev.of_node, "apple,t6040-atcphy");
}

/* Start the tunnel pixel clock of DP IN @dpin at link rate code @rate, or stop it (0). */
static int dcp_phy_tunnel_rate(struct phy *phy, unsigned int dpin, u8 rate)
{
	union phy_configure_opts opts = {
		.dp = {
			.set_tunnel_rate = 1,
			.tunnel_dpin = dpin,
			.tunnel_rate = rate,
		},
	};

	return phy_configure(phy, &opts);
}

static int dcp_route_clock_rate(struct apple_dcp_typec_route *route,
				struct phy *phy, unsigned int dpin, u8 rate)
{
	bool t8132 = dcp_t8132_ext_hw(route->dcp);
	int ret;

	/*
	 * T6050: DP IN n has the PHY's tunnel clock n + 1, which feeds the
	 * crossbar's pixel clock n + 1. Each clock has its own source.
	 */
	if (dcp_fabric_t6050_xbar()) {
		typeof(apple_t6050_dp_tunnel_clock) *fn =
			symbol_get(apple_t6050_dp_tunnel_clock);

		if (!fn)
			return rate ? -EOPNOTSUPP : 0;
		ret = fn(phy, dpin + 1, rate);
		symbol_put(apple_t6050_dp_tunnel_clock);
		if (!ret)
			route->tunnel_rate = rate;
		return ret;
	}

	/* A PHY whose own PLL feeds the DP IN pixel clocks takes the rate itself. */
	if (dcp_phy_clocks_tunnel(phy)) {
		ret = dcp_phy_tunnel_rate(phy, dpin, rate);
		if (!ret)
			route->tunnel_rate = rate;
		return ret;
	}

	/* A T8132 dcpext names its source (2 or 4), as T6030 does. */
	if (dcp_fabric_t6030_xbar() || t8132) {
		typeof(apple_atc_dp_tunnel_rate_source) *fn;

		if (t8132 ? apple_dp_tunnel_t8132_pclk(route->mux_index, dpin) < 0 :
			    dcp_fabric_t6030_pclk(route->mux_index, dpin) < 0)
			return -EOPNOTSUPP;
		fn = symbol_get(apple_atc_dp_tunnel_rate_source);
		if (fn) {
			ret = fn(phy, route->mux_index, dpin, rate);
			symbol_put(apple_atc_dp_tunnel_rate_source);
			return ret;
		}
		/* An older ATC provider clocks source 0 only, as before. */
		if (route->mux_index != 0)
			return -ENOENT;
	}
	{
		typeof(apple_atc_dp_tunnel_rate) *fn;

		fn = symbol_get(apple_atc_dp_tunnel_rate);
		if (!fn)
			return -ENOENT;
		ret = fn(phy, dpin, rate);
		symbol_put(apple_atc_dp_tunnel_rate);
	}
	return ret;
}

/*
 * The fabric lock excludes new event admission while a route is retired.
 * Delivery holds tb_event_lock through its RPC, drops tb_lock before the RPC,
 * and never takes the fabric lock. Drain it before changing the route or its binding.
 */
static void dcp_tb_events_retire(struct apple_dcp *dcp)
{
	lockdep_assert_held(&dcp_typec_fabric_lock);
	scoped_guard(mutex, &dcp->tb_event_lock) {
		dcp->tb_events = 0;
		dcp->tb_event_route = NULL;
		dcp->tb_event_generation = 0;
	}
	cancel_work_sync(&dcp->tb_event_work);
}

static void dcp_bind_connector(struct apple_dcp *dcp,
			       struct apple_connector *connector)
{
	WRITE_ONCE(dcp->connector, connector);
	WRITE_ONCE(dcp->scaling_mode,
		   (connector && connector->base.scaling_mode_property) ?
		   READ_ONCE(connector->scaling_mode) :
		   dcp_default_scaling_mode(dcp->fixed_connector_type));
}

static int dcp_typec_route_activate(struct apple_dcp_typec_route *route,
				    struct mux_control *xbar);
static int dcp_typec_route_deactivate(struct apple_dcp_typec_route *route);
static int dcp_dpxbar_preselect(struct mux_control *mux, int state);
static bool dcp_dpxbar_idle_unselected(struct mux_control *mux);
static int dcp_tunnel_prepare(struct apple_dcp_typec_route *route,
			      struct mux_control *xbar);
static bool dcp_xbar_t8142(struct mux_control *mux);
static bool dcp_xbar_t6041(struct mux_control *mux);

static int dcp_dpxbar_tunnel_select_source(struct mux_control *mux, int state)
{
	typeof(&apple_dpxbar_tunnel_select_source) select =
		symbol_get(apple_dpxbar_tunnel_select_source);
	int ret;

	if (!select)
		return -ENOENT;
	ret = select(mux, state);
	symbol_put(apple_dpxbar_tunnel_select_source);
	return ret;
}

/* A desktop external processor on firmware 27: T6041's, or the J773g's T8132 one. */
static bool dcp_t6041_ext_v27(const struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_V_27_0 && dcp->desktop_external;
}

/*
 * Desktop 26.x and T6041 firmware-27 external processors do not power the DP
 * PHY of a Type-C route themselves: the route does, once its crossbar points at
 * the pipeline, and gives it back before the crossbar is released.
 */
static int dcp_typec_route_phy_on(struct apple_dcp_typec_route *route)
{
	int ret;

	if ((route->dcp->fw_compat != DCP_FIRMWARE_V_26_6_DESKTOP &&
	     !dcp_t6041_ext_v27(route->dcp)) ||
	    route->phy_powered)
		return 0;
	ret = phy_init(route->phy);
	if (!ret) {
		ret = phy_power_on(route->phy);
		if (ret)
			phy_exit(route->phy);
	}
	if (ret) {
		dev_warn(route->dcp->dev, "Type-C DP PHY init/power: %d\n", ret);
		return ret;
	}
	route->phy_powered = true;
	msleep(25);
	return 0;
}

/*
 * The PHY is powered when the display connects, not when the route is
 * claimed: the port controller's mode switches run in connector order, and
 * the PHY must have seen DP alt mode and the plug orientation first.
 */
int dcp_typec_phy_on(struct apple_dcp *dcp)
{
	struct apple_dcp_typec_route *route;

	/*
	 * Ordered against dcp_typec_route_deactivate(), which powers the PHY
	 * off and releases the crossbar under tb_lock: a connect racing the
	 * release either powers the PHY first and has it taken down again, or
	 * finds the route released and powers nothing. A desktop connect does
	 * not take the fabric lock, so tb_lock is the common one.
	 */
	guard(mutex)(&dcp->tb_lock);
	route = READ_ONCE(dcp->active_typec_route);
	if (!route)
		return 0;
	/*
	 * A Thunderbolt DP tunnel does not use the PHY's DP lanes: the port is
	 * in USB4 mode and a DP-alt PHY refuses it (T6040: -EBUSY while CIO is up).
	 */
	if (route->tunnel)
		return 0;
	if ((dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP ||
	     dcp_t6041_ext_v27(dcp)) &&
	    route->deactivate_xbar_done)
		return -ENODEV;
	return dcp_typec_route_phy_on(route);
}

static void dcp_typec_route_phy_off(struct apple_dcp_typec_route *route)
{
	if (!route->phy_powered)
		return;
	route->phy_powered = false;
	phy_power_off(route->phy);
	phy_exit(route->phy);
}

/*
 * Give the active route's DP PHY back as a route deactivation does, with its link already
 * down: the PHY is shut down to its boot state. The route, its crossbar selection and the
 * cable stay; the next connect powers the PHY again through dcp_typec_phy_on(). Returns
 * whether it was powered.
 */
bool dcp_typec_phy_release(struct apple_dcp *dcp)
{
	struct apple_dcp_typec_route *route;

	guard(mutex)(&dcp->tb_lock);
	route = READ_ONCE(dcp->active_typec_route);
	if (!route || !route->phy_powered)
		return false;
	dcp_typec_route_phy_off(route);
	return true;
}

static int dcp_typec_route_activate(struct apple_dcp_typec_route *route,
				    struct mux_control *xbar)
{
	struct apple_dcp *dcp = route->dcp;
	struct apple_connector *connector =
		dcp_typec_route_connector(route, xbar != route->xbar);
	bool fixed_deselected = false;
	int ret;

	dcp_tb_events_retire(dcp);

	/* Never select a DP PHY output that has no DP PHY behind it. */
	if (xbar == route->xbar && dcp_typec_route_no_dp_alt(route))
		return -EOPNOTSUPP;

	ret = dcp_ext_idle_wake(dcp);
	if (!ret)
		ret = iomfb_m4_ext_idle_wake(dcp);
	if (ret)
		return ret;
	ret = dcp_fabric_pmp_assert(dcp, "Type-C route");
	if (ret) {
		dcp_ext_idle_kick(dcp);
		iomfb_m4_ext_idle_release(dcp);
		return ret;
	}

	dcp_firmware_metadata_connection(dcp, READ_ONCE(dcp->typec_generation), false);

	/*
	 * The fixed output's HPD handler leaves disconnects to DCP, so the port
	 * can still be marked connected to a display that is gone. Release it
	 * (a no-op otherwise), or connecting the borrowed route returns early.
	 */
	ret = dcp_dptx_disconnect(dcp, 0);
	if (ret) {
		dcp_fabric_pmp_idle(dcp);
		dcp_ext_idle_kick(dcp);
		iomfb_m4_ext_idle_release(dcp);
		return ret;
	}

	if (dcp->fixed_route_selected) {
		ret = mux_control_deselect(dcp->fixed_xbar);
		dcp->fixed_route_selected = false;
		if (ret) {
			dcp_fabric_pmp_idle(dcp);
			dcp_ext_idle_kick(dcp);
			iomfb_m4_ext_idle_release(dcp);
			return ret;
		}
		fixed_deselected = true;
	}

	/*
	 * A pipeline reserved as the peer of a display that has not paired
	 * (an HDMI display on its monitor's unselected input, or a pair whose
	 * cable went) takes this display: drop the reservation, or this
	 * display could neither pair nor ask for the hybrid.  A running pair
	 * keeps its peer (dcp_peer_release_26_6() refuses).
	 */
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP) {
		struct apple_dcp *owner = READ_ONCE(dcp->peer_owner);

		if (owner)
			dcp_peer_release_26_6(owner);
	}

	/*
	 * Thunderbolt DP IN: the crossbar connection may only be brought up
	 * once DCP has configured the link and the tunnel pixel clock runs,
	 * see dcp_tunnel_crossbar_up(). Preselect the output and wake the
	 * PHY's tunnel path here so a failure still rolls back the attach.
	 */
	if (xbar != route->xbar) {
		bool source_selected = false;

		if (route->mux_index) {
			/*
			 * The T602X crossbar must point a DP IN at its pipeline
			 * before DCP probes AUX; other crossbars select it at
			 * link-up and report -EOPNOTSUPP here.
			 */
			ret = dcp_dpxbar_tunnel_select_source(xbar,
							      route->mux_index);
			if (!ret)
				source_selected = true;
			else if (ret == -EOPNOTSUPP)
				ret = 0;
		}
		if (!ret) {
			ret = dcp_tunnel_prepare(route, xbar);
			if (ret && source_selected)
				dcp_dpxbar_tunnel_select_source(xbar, -1);
		}
	} else {
		/*
		 * The control is only ever held by a route of this port, which
		 * lets it go under the fabric lock held here: waiting for it
		 * would wait for good, with the port controller's update work
		 * and its interrupt stuck behind us.
		 */
		ret = mux_control_try_select(xbar, route->mux_index);
		if (ret == -EBUSY)
			dev_err(dcp->dev, "Type-C crossbar control still held, route not taken\n");
	}
	if (ret) {
		if (fixed_deselected && dcp->fixed_xbar) {
			int restore_ret;

			restore_ret = mux_control_select(dcp->fixed_xbar,
							 dcp->fixed_mux_index);
			if (!restore_ret) {
				dcp->fixed_route_selected = true;
				if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
					WRITE_ONCE(dcp->xbar, dcp->fixed_xbar);
			} else
				dev_err(dcp->dev,
					"failed to restore fixed display route: %d\n",
					restore_ret);
		}
		dcp_fabric_pmp_idle(dcp);
		dcp_ext_idle_kick(dcp);
		iomfb_m4_ext_idle_release(dcp);
		return ret;
	}

	/* Nothing held for the HDMI display may reach the Type-C sink. */
	dcp_hdmi_drop_hold(dcp, "a Type-C display takes the pipeline");
	dcp_modes_begin_attachment(dcp);
	apple_connector_edid_set_live(dcp->connector, false);
	dcp->phy = route->phy;
	/*
	 * Desktop 26.x compact DPTX takes the crossbar link down and up around
	 * a link configuration (dptxport_compact_xbar_link()) through dcp->xbar.
	 */
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
		WRITE_ONCE(dcp->xbar, route->xbar);
	dcp->dptx_phy = route->dptx_phy;
	dcp->connector_type = DRM_MODE_CONNECTOR_USB;
	WRITE_ONCE(dcp->ext_backlight, false);
	if (connector) {
		apple_connector_set_pipeline(connector, to_platform_device(dcp->dev));
		dcp->typec_connector = connector;
		dcp_bind_connector(dcp, connector);

		dcp_typec_publish_owner(route, connector, xbar != route->xbar);
	}
	WRITE_ONCE(dcp->active_typec_route, route);
	scoped_guard(mutex, &dcp->tb_lock) {
		route->deactivate_xbar_done = false;
		route->deactivate_error = 0;
		route->sleep_parked = false;
		route->active_xbar = xbar;
		route->tunnel = xbar != route->xbar;
		route->xbar_up = !route->tunnel;
		/* A newly selected output starts with its clocks off. */
		dcp->direct_xbar_up = NULL;
		dcp->dptx_tunnel = route->tunnel;
		/* crossbar controls are dpphy, then dpin0..3: same order as the DFP port */
		dcp->dptx_dfp_port = route->tunnel ? xbar - &route->xbar->chip->mux[0] : 0;
		dcp->tb_clock_ok = false;
	}
	route->selected = true;

	dev_info(dcp->dev, "allocated Type-C DPTX PHY %u\n", route->dptx_phy);
	if (dcp->clamshell)
		dcp_clamshell_attached(dcp, route->port->connector_np);
	return 0;
}

static int dcp_typec_route_deactivate(struct apple_dcp_typec_route *route)
{
	struct apple_dcp *dcp = route->dcp;
	struct apple_connector *connector = dcp->typec_connector;
	struct mux_control *active_xbar = route->active_xbar;
	bool was_tunnel = route->tunnel;
	bool ended_attachment;
	int ret = 0;

	dcp_tb_events_retire(dcp);

	WRITE_ONCE(dcp->peer_starved, false);
	WRITE_ONCE(dcp->typec_narrow, false);
	/* A peer reserved for this route's display is not needed any more. */
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
		dcp_peer_release_26_6(dcp);

	guard(mutex)(&dcp->external_lock);
	if (dcp_is_retained_external(dcp) &&
	    (dcp->external_error || (dcp->external_power_attempted && !dcp->external_stopped)))
		return dcp->external_error ?: -EAGAIN;

	dcp_firmware_metadata_connection(dcp, READ_ONCE(dcp->typec_generation), false);

	/*
	 * Under tb_lock so a DCP link (re)configuration can neither select the
	 * crossbar nor restart the tunnel pixel clock behind our back.
	 */
	scoped_guard(mutex, &dcp->tb_lock) {
		if (route->deactivate_error)
			return route->deactivate_error;
		if (!route->deactivate_xbar_done) {
			dcp_typec_route_phy_off(route);
			/* Parked for a sleep, its output is already down and not held. */
			if (route->sleep_parked) {
				ret = 0;
			} else if (!route->tunnel || route->xbar_up) {
				ret = mux_control_deselect(route->active_xbar ?: route->xbar);
			} else {
				ret = dcp_dpxbar_preselect(route->active_xbar, MUX_IDLE_DISCONNECT);
				/*
				 * Crossbars that write an output only when it
				 * is selected leave a never-selected output
				 * idle already: a tunnel whose Activate never
				 * came (or was refused) must still release its
				 * pipeline instead of keeping it owned for
				 * good on -EOPNOTSUPP. When route->mux_index
				 * is nonzero, dcp_dpxbar_tunnel_select_source(active_xbar, -1)
				 * below still requests the T602X tunnel
				 * source-selector reset (ignoring -EOPNOTSUPP
				 * on never-selected T6030-flow outputs).
				 */
				if (ret == -EOPNOTSUPP &&
				    (dcp_dpxbar_idle_unselected(route->active_xbar) ||
				     dcp_typec_route_no_dp_alt(route)))
					ret = 0;
			}
			/* Deselect always unlocks: never consume that selection twice. */
			route->deactivate_xbar_done = true;
			route->sleep_parked = false;
			route->xbar_up = false;
			if (ret) {
				/* Idle is unproven; retain the owner and the real error. */
				route->deactivate_error = ret;
				return ret;
			}
		}

		if (route->tunnel && dcp->phy) {
			/* the tunnel pixel clock must not outlive the tunnel */
			int err = dcp_route_clock_rate(route, dcp->phy, route->tunnel_dpin, 0);

			if (err)
				dev_warn(dcp->dev, "DP tunnel clock stop failed: %d\n", err);
		}
		route->active_xbar = NULL;
		route->tunnel = false;
		dcp->direct_xbar_up = NULL;
		dcp->dptx_tunnel = false;
		dcp->dptx_dfp_port = 0;
		dcp->tb_dpin_set_active = NULL;
		dcp->tb_dpin_ctx = NULL;
		dcp->tb_generation = 0;
		route->tunnel_generation = 0;
		dcp->tb_clock_ok = false;
		WRITE_ONCE(dcp->tb_clock_refused, false);
	}
	if (was_tunnel && route->mux_index) {
		int sel = dcp_dpxbar_tunnel_select_source(active_xbar, -1);

		if (sel && sel != -EOPNOTSUPP)
			dev_warn(dcp->dev, "DP tunnel source reset failed: %d\n", sel);
	}
	if (dcp_is_retained_external(dcp))
		dpavservep_detach(dcp);
	route->selected = false;
	ended_attachment = dcp_modes_end_typec(dcp, route);
	if (dcp->active_typec_route == route)
		WRITE_ONCE(dcp->active_typec_route, NULL);
	dcp_ext_idle_kick(dcp);

	if (connector && connector->dcp == to_platform_device(dcp->dev)) {
		/*
		 * Until the port is activated again it has no pipeline behind
		 * it, and nothing can read modes or EDID from it.  Report it
		 * disconnected for that window: leaving a connected connector
		 * whose ->dcp is NULL lets anything probing it in between --
		 * a compositor starting up while the fabric is still settling
		 * -- see an output it cannot get a mode for, and give up on
		 * it.  The new pipeline marks it connected again once the
		 * display has come back up on it.
		 */
		WRITE_ONCE(connector->connected, false);
		/* hotplug work queued before this checks for it */
		apple_connector_set_pipeline(connector, NULL);
		/* no pipeline, so no backlight */
		schedule_work(&connector->bl_sync_wq);

		/* Unrouted: the port could go to any of its pipelines again. */
		if (connector->port_encoder && !dcp_typec_fixed_crtcs())
			connector->port_encoder->possible_crtcs =
				connector->candidate_crtcs;
	}
	if (ended_attachment && dcp->fixed_connector) {
		apple_connector_set_pipeline(dcp->fixed_connector,
					     to_platform_device(dcp->dev));
	}
	dcp->typec_connector = NULL;
	dcp_bind_connector(dcp, dcp->fixed_connector);
	WRITE_ONCE(dcp->ext_backlight, false);
	if (dcp->clamshell && ended_attachment) {
		iomfb_v14_7_typec_detach(dcp);
		/* The pipe is its panel's again, if the lid is open. */
		dcp_clamshell_changed(dcp);
	}

	if (dcp->fixed_connector_type != DRM_MODE_CONNECTOR_USB) {
		dcp->connector_type = dcp->fixed_connector_type;

		/*
		 * Only hand the pipeline back to its fixed output if that output
		 * is live.  Re-targeting the DPTX endpoint at the fixed PHY while
		 * nothing is attached there leaves DCP unable to train a link on a
		 * later Type-C target: it answers DEVICE_NOT_STARTED and every
		 * following DPTX call times out.  Park on a Type-C PHY instead,
		 * for the same reason the USB-C-only case does below.
		 */
		/*
		 * A yielded hybrid stays with the Type-C display through its
		 * sink's HPD blinks; the HDMI display waits.
		 */
		if (dcp->hdmi_hpd && !READ_ONCE(dcp->hdmi_yielded) &&
		    gpiod_get_value_cansleep(dcp->hdmi_hpd)) {
			dcp->phy = dcp->fixed_phy;
			dcp->dptx_phy = dcp->fixed_dptx_phy;

			if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
				WRITE_ONCE(dcp->xbar, dcp->fixed_xbar);
			if (dcp->fixed_xbar && !dcp->fixed_route_selected) {
				ret = mux_control_select(dcp->fixed_xbar,
							 dcp->fixed_mux_index);
				if (ret)
					return ret;
				dcp->fixed_route_selected = true;
			}
		} else {
			dcp->phy = dcp->typec_routes[0].phy;
			dcp->dptx_phy = dcp->typec_routes[0].dptx_phy;
			/* The released route's control may go to another pipeline. */
			if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
				WRITE_ONCE(dcp->xbar, NULL);
		}
	} else {
		/*
		 * Keep DPTX endpoint discovery working before a cable is
		 * attached. Desktop 26.x powers the PHY with the route, so an
		 * idle pipeline must not point at one.
		 */
		dcp->phy = (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP ||
			    dcp_t6041_ext_v27(dcp)) ?
			   NULL : dcp->typec_routes[0].phy;
		if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
			WRITE_ONCE(dcp->xbar, NULL);
		dcp->dptx_phy = dcp->typec_routes[0].dptx_phy;
		dcp->connector_type = DRM_MODE_CONNECTOR_USB;
	}

	iomfb_m4_ext_idle_release(dcp);
	dcp_fabric_pmp_idle(dcp);
	return 0;
}

/*
 * The DRM device once it has bound, that is once every pipeline has its
 * CRTC and every port its connectors; NULL before.
 */
static struct drm_device *dcp_typec_drm(void)
{
	struct apple_dcp_typec_port *port;
	struct apple_dcp_typec_route *route;
	struct drm_device *drm = NULL;

	list_for_each_entry(port, &dcp_typec_ports, link) {
		if (!port->connector || !port->secondary_connector)
			return NULL;
		list_for_each_entry(route, &port->routes, port_link) {
			if (!route->dcp->crtc)
				return NULL;
			drm = route->dcp->crtc->base.dev;
		}
	}

	return drm;
}

/* The DRM device the Type-C pipelines belong to, on any machine. */
static struct drm_device *dcp_typec_any_drm(void)
{
	struct apple_dcp_typec_port *port;
	struct apple_dcp_typec_route *route;

	list_for_each_entry(port, &dcp_typec_ports, link)
		list_for_each_entry(route, &port->routes, port_link)
			if (route->dcp->crtc)
				return route->dcp->crtc->base.dev;
	return NULL;
}

/*
 * Has a compositor (or boot splash) taken the display?  It paired its
 * connectors with CRTCs when it started and keeps that pairing, also
 * across a VT switch, where it drops DRM master but keeps the device
 * open; moving routes under it would hand connectors to pipelines driving
 * other displays.  So the routes are frozen while any open file has ever
 * been master, and thaw when the last such file is closed.
 *
 * Taken under dcp_typec_fabric_lock, next to the routing it decides, so
 * the order is the fabric lock, then filelist_mutex.  Nothing nests them
 * the other way: filelist_mutex only covers list edits and walks, and
 * drm_release() drops it before drm_file_free() calls postclose, which is
 * where a close takes the fabric lock.  drm_open() makes a file master
 * before adding it here, but its owner cannot have paired anything before
 * open() returns, and it re-probes on the hotplugs the moves send.
 */
static bool dcp_typec_frozen(struct drm_device *drm)
{
	struct drm_file *file;

	guard(mutex)(&drm->filelist_mutex);
	list_for_each_entry(file, &drm->filelist, lhead) {
		/* set under master_mutex, and only ever from false to true */
		if (READ_ONCE(file->was_master))
			return true;
	}

	return false;
}

/* Has a compositor (or boot splash) taken the display @dcp's pipeline is part of? */
bool dcp_typec_compositor(struct apple_dcp *dcp)
{
	return dcp->crtc && dcp_typec_frozen(dcp->crtc->base.dev);
}

/* Are the routes kept in compositor pairing order right now? */
static bool dcp_typec_keep_order(void)
{
	struct drm_device *drm;

	if (!dcp_typec_ordered_dual_stream())
		return false;
	drm = dcp_typec_drm();
	if (!drm || !READ_ONCE(drm->registered))
		return false;
	return dcp_fabric_keep_order(true, true, dcp_typec_frozen(drm));
}

/*
 * Does a direct DP-alt display on @port wait for the DRM device to register
 * before it takes a pipeline?  It does while a pipeline the port can take is
 * a component of the apple DRM device (apple_dcp_joins_drm()) and that
 * device is not registered yet; dcp_typec_reorder() routes the waiting
 * displays once it is.  A display routed before that drives a pipeline that
 * no DRM device knows about yet; on T6000 such a pipeline was not powered off
 * before a deep sleep, as one is otherwise.  A port whose pipelines never
 * join the device (an adopted T8132 dcpext, the manual T6030 external
 * session) has nothing to wait for and is routed at once.
 */
static bool dcp_typec_awaits_drm(struct apple_dcp_typec_port *port)
{
	struct apple_dcp_typec_route *route;
	struct drm_device *drm;

	list_for_each_entry(route, &port->routes, port_link) {
		if (!apple_dcp_joins_drm(route->dcp->dev->of_node))
			continue;
		drm = dcp_typec_any_drm();
		return !drm || !READ_ONCE(drm->registered);
	}
	return false;
}

static void dcp_typec_pipeline_freed(void);
static int dcp_fixed_output_select(struct apple_dcp *dcp);
static void dcp_typec_port_attach(struct apple_dcp_typec_port *port);

static bool dcp_hdmi_settle_enabled(struct apple_dcp *dcp)
{
	return dcp->hdmi_hpd &&
	       dcp_fabric_hdmi_settle_enabled(!!dcp->fixed_phy, dcp->nr_typec_routes,
					      dcp_typec_ordered_dual_stream());
}

static enum dcp_fabric_presence_state dcp_hdmi_presence(struct apple_dcp *dcp)
{
	enum dcp_fabric_presence_state state;
	unsigned long flags;

	/* A yielded hybrid is free for Type-C, whatever HDMI shows. */
	if (!dcp_hdmi_settle_enabled(dcp) || READ_ONCE(dcp->hdmi_yielded))
		return DCP_FABRIC_ABSENT;
	spin_lock_irqsave(&dcp->hdmi_presence_lock, flags);
	state = dcp->hdmi_presence.state;
	spin_unlock_irqrestore(&dcp->hdmi_presence_lock, flags);
	return state;
}

/* The hardirq records an edge before any borrower can observe HPD low. */
static u64 dcp_hdmi_edge(struct apple_dcp *dcp)
{
	unsigned long flags;
	u64 generation;

	if (!dcp_hdmi_settle_enabled(dcp))
		return 0;
	spin_lock_irqsave(&dcp->hdmi_presence_lock, flags);
	if (dcp->hdmi_presence.state != DCP_FABRIC_SETTLING)
		dcp->hdmi_presence_prev = dcp->hdmi_presence.state;
	generation = dcp_fabric_presence_edge(&dcp->hdmi_presence, jiffies,
					      msecs_to_jiffies(DCP_HDMI_HOLD_MS));
	spin_unlock_irqrestore(&dcp->hdmi_presence_lock, flags);
	return generation;
}

static void dcp_hdmi_schedule(struct apple_dcp *dcp)
{
	unsigned long flags, delay = 0;
	bool settling;

	if (!dcp_hdmi_settle_enabled(dcp))
		return;
	spin_lock_irqsave(&dcp->hdmi_presence_lock, flags);
	settling = dcp->hdmi_presence.state == DCP_FABRIC_SETTLING;
	if (settling && time_after(dcp->hdmi_presence.deadline, jiffies))
		delay = dcp->hdmi_presence.deadline - jiffies;
	spin_unlock_irqrestore(&dcp->hdmi_presence_lock, flags);
	if (settling)
		mod_delayed_work(system_freezable_wq, &dcp->hdmi_settle_wq, delay);
	else
		cancel_delayed_work(&dcp->hdmi_settle_wq);
}

static bool dcp_hdmi_sample(struct apple_dcp *dcp, u64 generation, int level)
{
	unsigned long flags;
	bool accepted;

	if (!dcp_hdmi_settle_enabled(dcp))
		return false;
	/* A failed GPIO read cannot establish absence. Keep a full guard. */
	spin_lock_irqsave(&dcp->hdmi_presence_lock, flags);
	accepted = dcp_fabric_presence_sample(&dcp->hdmi_presence, generation,
					      level > 0, jiffies,
					      msecs_to_jiffies(DCP_HDMI_HOLD_MS));
	/*
	 * The debounce guards against a glitch after an unplug.  A sample that
	 * finds no sink where there was none before (start-up, and the sample
	 * after system sleep) has nothing to debounce: the pipeline is free
	 * now, not ten seconds later, when a Type-C port has already been
	 * planned or moved onto another pipeline.
	 */
	if (accepted && level == 0 && dcp->hdmi_presence_prev == DCP_FABRIC_ABSENT) {
		dcp->hdmi_presence.state = DCP_FABRIC_ABSENT;
		dcp->hdmi_presence.deadline = 0;
	}
	spin_unlock_irqrestore(&dcp->hdmi_presence_lock, flags);
	dcp_hdmi_schedule(dcp);
	if (!level)
		dcp_fabric_pmp_idle(dcp);
	return accepted;
}

/*
 * A Type-C display wider than one pipe sits on a Type-C-only pipeline,
 * which has no peer above it, because the hybrid was taken when it came
 * (by an HDMI display, gone since).  Move it onto the free hybrid, as a
 * replug does, so that it gets both pipes.
 */
static bool dcp_typec_move_starved_locked(void)
{
	struct apple_dcp_typec_port *port;
	bool moved = false;

	lockdep_assert_held(&dcp_typec_fabric_lock);

	list_for_each_entry(port, &dcp_typec_ports, link) {
		struct apple_dcp_typec_route *owner = port->owner, *to = NULL;
		struct apple_dcp_typec_route *route;
		struct apple_dcp *dcp;

		if (!owner || owner->tunnel || !READ_ONCE(owner->dcp->peer_starved))
			continue;
		list_for_each_entry(route, &port->routes, port_link) {
			if (route != owner && route->dcp->fixed_phy &&
			    !route->core.tunnel_only &&
			    dcp_typec_route_available(route)) {
				to = route;
				break;
			}
		}
		if (!to)
			continue;

		dcp = owner->dcp;
		dev_info(dcp->dev, "display wider than one pipe moves to the free %s\n",
			 dev_name(to->dcp->dev));
		if (dcp_dptx_disconnect_oob(to_platform_device(dcp->dev), 0))
			continue;
		port->preferred_route = to;
		port->hpd = false;
		if (dcp_typec_route_deactivate(owner))
			continue;
		port->owner = NULL;
		if (dcp_typec_route_activate(to, to->xbar)) {
			dev_warn(dcp->dev, "hybrid not taken, the display stays on its pipeline\n");
			if (dcp_typec_route_activate(owner, owner->xbar))
				continue;
			to = owner;
		}
		port->owner = to;
		dcp_typec_port_attach(port);
		moved |= to != owner;
	}
	return moved;
}

/*
 * The Type-C display on the hybrid fits one pipe again and an HDMI display
 * waits: move the Type-C display onto a free Type-C-only pipeline, as a
 * replug does, and connect the HDMI display.  The reclaim of the CRTC
 * following machines does not apply on desktop 26.x.
 */
static bool dcp_typec_move_off_hybrid_locked(struct apple_dcp_typec_port *port,
					     struct apple_dcp *hyb)
{
	struct apple_dcp_typec_route *owner = port->owner, *route, *to = NULL;

	lockdep_assert_held(&dcp_typec_fabric_lock);
	if (!owner || owner->dcp != hyb || owner->tunnel || port->safe_pending)
		return false;
	list_for_each_entry(route, &port->routes, port_link) {
		if (route != owner && !route->dcp->fixed_phy && route->dcp->crtc &&
		    !route->core.tunnel_only &&
		    dcp_typec_route_available(route)) {
			to = route;
			break;
		}
	}
	if (!to)
		return false;

	dev_info(hyb->dev, "Type-C display moves to %s, HDMI display connects\n",
		 dev_name(to->dcp->dev));
	if (dcp_dptx_disconnect_oob(to_platform_device(hyb->dev), 0))
		return false;
	port->preferred_route = to;
	port->hpd = false;
	if (dcp_typec_route_deactivate(owner))
		return false;
	port->owner = NULL;
	if (dcp_typec_route_activate(to, to->xbar)) {
		dev_warn(hyb->dev, "Type-C display not moved, it stays on the hybrid\n");
		if (dcp_typec_route_activate(owner, owner->xbar))
			return false;
		to = owner;
	}
	port->owner = to;
	dcp_typec_port_attach(port);
	if (to != owner && hyb->active && gpiod_get_value_cansleep(hyb->hdmi_hpd) > 0)
		dcp_dptx_connect(hyb, 0);
	return to != owner;
}

static void dcp_hdmi_capacity_available(void *ctx)
{
	dcp_typec_pipeline_freed();
	dcp_typec_move_starved_locked();
	dcp_fabric_hybrid_kick(ctx, 0);
}

/*
 * Desktop 26.x: the HDMI display is gone (its converter's HPD fell and
 * stayed low); its firmware reports no unplug.  Start the presence hold from
 * here, as the edge handler of other machines does, also where presence was
 * never tracked: when the hold expires, the desktop has let the HDMI CRTC go
 * and the hybrid is free for a Type-C display again.
 */
static void dcp_fabric_hdmi_unplugged_locked(struct apple_dcp *dcp)
{
	unsigned long flags;
	u64 generation;

	lockdep_assert_held(&dcp_typec_fabric_lock);
	generation = dcp_hdmi_edge(dcp);
	if (!generation)
		return;
	spin_lock_irqsave(&dcp->hdmi_presence_lock, flags);
	dcp->hdmi_presence_prev = DCP_FABRIC_PRESENT;
	spin_unlock_irqrestore(&dcp->hdmi_presence_lock, flags);
	dcp_hdmi_sample(dcp, generation, gpiod_get_value_cansleep(dcp->hdmi_hpd));
	/* A Type-C display that gave its pipes to this one takes them back. */
	dcp_fabric_hybrid_kick(dcp, 0);
}

void dcp_fabric_release_fixed_xbar_idle(struct apple_dcp *dcp)
{
	if (!dcp)
		return;
	guard(mutex)(&dcp_typec_fabric_lock);
	guard(mutex)(&dcp->ext_idle_lock);
	if (dcp->ext_idle_state != DCP_EXT_IDLE_OFF ||
	    !dcp->fixed_route_selected || !dcp->fixed_xbar ||
	    dcp->active_typec_route)
		return;
	/* Selecting this same mux again must enable the link clocks anew. */
	scoped_guard(mutex, &dcp->tb_lock)
		dcp->direct_xbar_up = NULL;
	mux_control_deselect(dcp->fixed_xbar);
	dcp->fixed_route_selected = false;
}

void dcp_fabric_hdmi_unplugged(struct apple_dcp *dcp)
{
	guard(mutex)(&dcp_typec_fabric_lock);
	dcp_fabric_hdmi_unplugged_locked(dcp);
}

static void dcp_hdmi_release_unplugged_locked(struct apple_dcp *dcp,
					      const char *log_msg)
{
	bool connected;

	lockdep_assert_held(&dcp_typec_fabric_lock);

	if (dcp->active_typec_route)
		return;

	connected = dcp->connector && READ_ONCE(dcp->connector->connected);
	if (!connected && !READ_ONCE(dcp->dptxport[0].connected))
		return;

	if (!dcp->hdmi_hpd || gpiod_get_value_cansleep(dcp->hdmi_hpd) != 0)
		return;

	if (!connected) {
		dcp_dptx_disconnect(dcp, 0);
		return;
	}

	if (log_msg)
		dev_info(dcp->dev, "%s\n", log_msg);
	dcp_hdmi_disconnect(dcp);
	dcp_fabric_hdmi_unplugged_locked(dcp);
}

/*
 * Release a fixed HDMI link on system suspend when the display is gone or
 * when a T6030 native output needs the link down for resume-side PHY and
 * crossbar reinit. Hold the fabric lock across the ownership check, port
 * release and presence update so a Type-C route cannot take the same DPTX
 * port during the release.
 */
void dcp_hdmi_suspend(struct apple_dcp *dcp)
{
	guard(mutex)(&dcp_typec_fabric_lock);

	if (dcp->active_typec_route)
		return;

	if (dcp->external_native) {
		bool unplugged = dcp->connector &&
				 READ_ONCE(dcp->connector->connected) &&
				 dcp->hdmi_hpd &&
				 gpiod_get_value_cansleep(dcp->hdmi_hpd) == 0;

		dcp_hdmi_disconnect(dcp);
		if (unplugged)
			dcp_fabric_hdmi_unplugged_locked(dcp);
		return;
	}

	dcp_hdmi_release_unplugged_locked(dcp, NULL);
}

/*
 * Release a fixed HDMI link unplugged while its HPD IRQ was masked. Hold
 * the fabric lock from the ownership check through the presence update so
 * a Type-C route cannot take the same DPTX port during the release.
 */
void dcp_hdmi_unplugged_in_sleep(struct apple_dcp *dcp)
{
	guard(mutex)(&dcp_typec_fabric_lock);

	dcp_hdmi_release_unplugged_locked(dcp, "HDMI display unplugged during sleep");
}

static void dcp_hdmi_settle_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work),
					     struct apple_dcp, hdmi_settle_wq);
	unsigned long flags;
	u64 generation;
	bool available;
	int level;

	guard(mutex)(&dcp_typec_fabric_lock);
	if (!dcp_hdmi_settle_enabled(dcp))
		return;
	spin_lock_irqsave(&dcp->hdmi_presence_lock, flags);
	generation = dcp->hdmi_presence.generation;
	spin_unlock_irqrestore(&dcp->hdmi_presence_lock, flags);
	level = gpiod_get_value_cansleep(dcp->hdmi_hpd);
	if (level < 0) {
		dcp_hdmi_sample(dcp, generation, level);
		return;
	}
	spin_lock_irqsave(&dcp->hdmi_presence_lock, flags);
	available = dcp_fabric_presence_expire(&dcp->hdmi_presence, generation,
					       level > 0, jiffies);
	spin_unlock_irqrestore(&dcp->hdmi_presence_lock, flags);
	dcp_hdmi_schedule(dcp);
	/* Notify direct ports once when HDMI capacity becomes available. */
	dcp_fabric_run_capacity(available, dcp_hdmi_capacity_available, dcp);
}

static void dcp_hdmi_recheck_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work),
					     struct apple_dcp, hdmi_recheck_wq);
	unsigned long flags;
	u64 generation;
	bool changed;
	int level;

	/* Oneshot unmask precedes thread completion. Never wait under fabric. */
	synchronize_irq(dcp->hdmi_hpd_irq);
	guard(mutex)(&dcp_typec_fabric_lock);
	if (!dcp_hdmi_settle_enabled(dcp))
		return;
	spin_lock_irqsave(&dcp->hdmi_presence_lock, flags);
	generation = dcp->hdmi_presence.generation;
	spin_unlock_irqrestore(&dcp->hdmi_presence_lock, flags);
	level = gpiod_get_value_cansleep(dcp->hdmi_hpd);
	if (level < 0) {
		dcp_hdmi_sample(dcp, generation, level);
		return;
	}
	spin_lock_irqsave(&dcp->hdmi_presence_lock, flags);
	changed = dcp_fabric_presence_recheck(&dcp->hdmi_presence, generation,
					      level > 0, jiffies,
					      msecs_to_jiffies(DCP_HDMI_HOLD_MS));
	spin_unlock_irqrestore(&dcp->hdmi_presence_lock, flags);
	if (!changed)
		return;
	dcp_hdmi_schedule(dcp);
	dcp_hdmi_update_locked(dcp, false);
	/* Catch a level change during this update's firmware/debounce waits. */
	mod_delayed_work(system_freezable_wq, &dcp->hdmi_recheck_wq, 0);
}

/*
 * Idle PMP power-request withdrawal for display processors whose only
 * power-domains entry is an acknowledged PMP report entry (e.g. T600x/T602x/
 * T8112 dcp and dcpext; M3/M4/M5 manage idle via dcp_ext_idle_* instead).
 *
 * The PMP holds the display processor's power domain active while its report
 * request bit is set. Withdrawing that request when an external pipeline has
 * no attached display — or when an internal panel's hardware pipe has powered
 * off (hard DPMS; soft-DPMS panels keep the pipe active and retain their
 * request) — lets the PMP drop the idle domain without unbinding the driver.
 * System sleep, hibernation freeze, and driver unbind restore the request
 * before handing control back to the platform or firmware.
 */
static int dcp_hdmi_hpd_value(struct apple_dcp *dcp)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_hdmi_hpd_value, dcp);
	return gpiod_get_value_cansleep(dcp->hdmi_hpd);
}

VISIBLE_IF_KUNIT int dcp_pmp_entry_request(const struct device_node *entry, bool on)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_pmp_entry_request, entry, on);
	return apple_pmp_report_entry_request(entry, on);
}

static bool dcp_pmp_busy_external(struct apple_dcp *dcp)
{
	struct apple_connector *con;

	/*
	 * A retained session whose stop is outstanding or failed stays owned
	 * (dcp_external_stop_locked()); keep the vote as route deactivation
	 * keeps the route (dcp_typec_route_deactivate()).
	 */
	if (dcp_is_retained_external(dcp) &&
	    (READ_ONCE(dcp->external_error) ||
	     (READ_ONCE(dcp->external_power_attempted) &&
	      !READ_ONCE(dcp->external_stopped))))
		return true;
	if (READ_ONCE(dcp->active_typec_route))
		return true;
	if (READ_ONCE(dcp->typec_cable_connected))
		return true;
	if (READ_ONCE(dcp->peer_reserved) || READ_ONCE(dcp->peer_owner))
		return true;
	if (dcp->hdmi_hpd) {
		if (dcp_hdmi_settle_enabled(dcp)) {
			unsigned long flags;
			enum dcp_fabric_presence_state state;

			spin_lock_irqsave(&dcp->hdmi_presence_lock, flags);
			state = dcp->hdmi_presence.state;
			spin_unlock_irqrestore(&dcp->hdmi_presence_lock, flags);
			if (state != DCP_FABRIC_ABSENT)
				return true;
		} else if (dcp_hdmi_hpd_value(dcp) != 0) {
			return true;
		}
	}
	con = READ_ONCE(dcp->connector);
	if (con && READ_ONCE(con->connected))
		return true;
	con = READ_ONCE(dcp->fixed_connector);
	if (con && READ_ONCE(con->connected))
		return true;
	return false;
}

static int dcp_pmp_write_locked(struct apple_dcp *dcp, bool on, const char *why)
{
	int ret;

	lockdep_assert_held(&dcp->pmp_req_lock);
	ret = dcp_pmp_entry_request(dcp->pmp_req_entry, on);
	if (!ret) {
		dcp->pmp_req_state = on ? DCP_PMP_ASSERTED : DCP_PMP_WITHDRAWN;
		return 0;
	}
	if (!on && ret == -EBUSY) {
		dev_dbg(dcp->dev, "PMP request withdraw skipped (%s): %d\n",
			why, ret);
		return ret;
	}
	/*
	 * A withdraw timeout means the request bit was cleared but the PMP did
	 * not acknowledge dropping it in time. Re-assert so the hardware state
	 * stays defined rather than leaving a dangling withdrawal.
	 */
	if (!on && ret == -ETIMEDOUT)
		dcp_pmp_entry_request(dcp->pmp_req_entry, true);
	dcp->pmp_req_state = DCP_PMP_UNKNOWN;
	dev_warn(dcp->dev, "PMP request %s failed (%s): %d\n",
		 on ? "assert" : "withdraw", why, ret);
	return ret;
}

static void dcp_pmp_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work),
					     struct apple_dcp, pmp_req_wq);
	unsigned long until;

	guard(mutex)(&dcp->pmp_req_lock);
	if (!dcp->pmp_req_entry || dcp->pmp_req_state == DCP_PMP_WITHDRAWN)
		return;
	if (dcp->pmp_req_crtc_on)
		return;
	if (!dcp->pmp_req_internal && dcp_pmp_busy_external(dcp))
		return;

	until = dcp->pmp_req_asserted + msecs_to_jiffies(DCP_PMP_IDLE_MS);
	if (time_before(jiffies, until)) {
		mod_delayed_work(system_freezable_wq, &dcp->pmp_req_wq,
				 until - jiffies);
		return;
	}

	if (!dcp_pmp_write_locked(dcp, false,
				  dcp->pmp_req_internal ? "display pipe off" :
							  "no display"))
		dev_dbg(dcp->dev, "PMP request withdrawn: %s\n",
			dcp->pmp_req_internal ? "display pipe off" :
						"no display");
}

static void dcp_pmp_release(void *data)
{
	struct apple_dcp *dcp = data;
	struct device_node *entry;

	disable_delayed_work_sync(&dcp->pmp_req_wq);
	scoped_guard(mutex, &dcp->pmp_req_lock) {
		entry = dcp->pmp_req_entry;
		if (entry && dcp->pmp_req_state != DCP_PMP_ASSERTED)
			dcp_pmp_write_locked(dcp, true, "driver remove");
		WRITE_ONCE(dcp->pmp_req_entry, NULL);
	}
	of_node_put(entry);
}

int dcp_fabric_pmp_probe(struct apple_dcp *dcp)
{
	bool internal = dcp->panel_identity && !dcp->dcpext;
	struct device_node *entry;
	int count, ret;

	/*
	 * Restrict to display processors whose sole power-domains entry is an
	 * acknowledged PMP report entry. Internal panels that also carry PMGR
	 * or multi-domain entries stay untouched.
	 */
	count = of_count_phandle_with_args(dcp->dev->of_node, "power-domains",
					   "#power-domain-cells");
	if (count != 1)
		return 0;

	entry = of_parse_phandle(dcp->dev->of_node, "power-domains", 0);
	if (!entry)
		return 0;
	if (!of_device_is_compatible(entry, "apple,t6000-pmp-v2-report-entry") ||
	    of_property_read_bool(entry, "apple,no-ack")) {
		of_node_put(entry);
		return 0;
	}

	scoped_guard(mutex, &dcp->pmp_req_lock) {
		WRITE_ONCE(dcp->pmp_req_entry, entry);
		dcp->pmp_req_state = DCP_PMP_ASSERTED;
		dcp->pmp_req_asserted = jiffies;
		dcp->pmp_req_internal = internal;
		dcp->pmp_req_crtc_on = internal;
	}

	ret = devm_add_action_or_reset(dcp->dev, dcp_pmp_release, dcp);
	if (ret)
		return ret;

	return 0;
}

int dcp_fabric_pmp_assert(struct apple_dcp *dcp, const char *why)
{
	int ret = 0;

	if (!READ_ONCE(dcp->pmp_req_entry))
		return 0;

	scoped_guard(mutex, &dcp->pmp_req_lock) {
		dcp->pmp_req_asserted = jiffies;
		if (dcp->pmp_req_state != DCP_PMP_ASSERTED)
			ret = dcp_pmp_write_locked(dcp, true, why);
	}
	cancel_delayed_work(&dcp->pmp_req_wq);
	return ret;
}

int dcp_fabric_pmp_withdraw(struct apple_dcp *dcp, const char *why)
{
	int ret = 0;

	if (!READ_ONCE(dcp->pmp_req_entry))
		return 0;

	cancel_delayed_work_sync(&dcp->pmp_req_wq);
	scoped_guard(mutex, &dcp->pmp_req_lock) {
		if (dcp->pmp_req_state != DCP_PMP_WITHDRAWN)
			ret = dcp_pmp_write_locked(dcp, false, why);
	}
	return ret;
}

int dcp_fabric_pmp_crtc_on(struct apple_dcp *dcp)
{
	int ret = 0;

	if (!READ_ONCE(dcp->pmp_req_entry))
		return 0;

	scoped_guard(mutex, &dcp->pmp_req_lock) {
		dcp->pmp_req_asserted = jiffies;
		if (dcp->pmp_req_state != DCP_PMP_ASSERTED)
			ret = dcp_pmp_write_locked(dcp, true, "CRTC enable");
		if (!ret)
			dcp->pmp_req_crtc_on = true;
	}
	cancel_delayed_work(&dcp->pmp_req_wq);
	return ret;
}

void dcp_fabric_pmp_crtc_off(struct apple_dcp *dcp, bool stop_confirmed)
{
	if (!READ_ONCE(dcp->pmp_req_entry))
		return;

	scoped_guard(mutex, &dcp->pmp_req_lock) {
		if (dcp->pmp_req_internal && !stop_confirmed)
			return;
		dcp->pmp_req_crtc_on = false;
	}
	dcp_fabric_pmp_idle(dcp);
}

void dcp_fabric_pmp_idle(struct apple_dcp *dcp)
{
	if (!READ_ONCE(dcp->pmp_req_entry))
		return;

	mod_delayed_work(system_freezable_wq, &dcp->pmp_req_wq,
			 msecs_to_jiffies(DCP_PMP_IDLE_MS));
}

void dcp_fabric_pmp_stop(struct apple_dcp *dcp, const char *why)
{
	if (!READ_ONCE(dcp->pmp_req_entry))
		return;

	disable_delayed_work_sync(&dcp->pmp_req_wq);
	guard(mutex)(&dcp->pmp_req_lock);
	dcp->pmp_req_asserted = jiffies;
	if (dcp->pmp_req_state != DCP_PMP_ASSERTED)
		dcp_pmp_write_locked(dcp, true, why);
}

void dcp_fabric_pmp_resume(struct apple_dcp *dcp)
{
	if (!READ_ONCE(dcp->pmp_req_entry))
		return;

	scoped_guard(mutex, &dcp->pmp_req_lock) {
		dcp->pmp_req_state = DCP_PMP_UNKNOWN;
		dcp->pmp_req_asserted = jiffies;
	}
	dcp_fabric_pmp_idle(dcp);
}

void dcp_fabric_pmp_start(struct apple_dcp *dcp)
{
	if (!READ_ONCE(dcp->pmp_req_entry))
		return;

	enable_delayed_work(&dcp->pmp_req_wq);
	dcp_fabric_pmp_idle(dcp);
}

static void dcp_hybrid_work(struct work_struct *work);

void dcp_fabric_init(struct apple_dcp *dcp)
{
	mutex_init(&dcp->pmp_req_lock);
	INIT_DELAYED_WORK(&dcp->pmp_req_wq, dcp_pmp_work);
	disable_delayed_work(&dcp->pmp_req_wq);
	spin_lock_init(&dcp->hdmi_presence_lock);
	dcp->hdmi_presence.state = DCP_FABRIC_ABSENT;
	dcp->hdmi_presence_prev = DCP_FABRIC_ABSENT;
	INIT_DELAYED_WORK(&dcp->hdmi_settle_wq, dcp_hdmi_settle_work);
	INIT_DELAYED_WORK(&dcp->hdmi_recheck_wq, dcp_hdmi_recheck_work);
	INIT_DELAYED_WORK(&dcp->hybrid_wq, dcp_hybrid_work);
	disable_delayed_work(&dcp->hdmi_settle_wq);
	disable_delayed_work(&dcp->hdmi_recheck_wq);
	disable_delayed_work(&dcp->hybrid_wq);
}

/* Caller enables the HPD IRQ first; a later edge invalidates this sample. */
static u64 dcp_resume_presence_edge(void *ctx)
{
	return dcp_hdmi_edge(ctx);
}

static bool dcp_resume_presence_sample(void *ctx, u64 generation, int level)
{
	return dcp_hdmi_sample(ctx, generation, level);
}

static const struct dcp_fabric_resume_sample_ops dcp_resume_sample_ops = {
	.edge = dcp_resume_presence_edge,
	.read_hpd = dcp_hdmi_read_hpd,
	.sample = dcp_resume_presence_sample,
};

void dcp_fabric_hdmi_resume(struct apple_dcp *dcp)
{
	if (!dcp_hdmi_settle_enabled(dcp))
		return;
	guard(mutex)(&dcp_typec_fabric_lock);
	dcp_fabric_run_resume_sample(true, &dcp_resume_sample_ops, dcp);
}

/*
 * T6030 HDMI output: the ATC PHY that runs it as four-lane DP, and the
 * crossbar it goes through, are in power domains that system sleep may
 * switch off, losing their setup, and the converter is powered through
 * GPIOs. Set them up again as probe did: converter power on, the PHY taken
 * out of DP and back into it, and the crossbar output selected again if the
 * HDMI route holds it. No HDMI link is up when this runs.
 */
static void dcp_fixed_hdmi_reinit_locked(struct apple_dcp *dcp, const char *why)
{
	int ret = 0;

	lockdep_assert_held(&dcp_typec_fabric_lock);
	if (!dcp->fixed_phy || !dcp->hdmi_hpd)
		return;
	dev_info(dcp->dev, "HDMI: setting up the output again (%s)\n", why);
	if (dcp->hdmi_pwren)
		gpiod_set_value_cansleep(dcp->hdmi_pwren, 1);
	if (dcp->dp2hdmi_pwren)
		gpiod_set_value_cansleep(dcp->dp2hdmi_pwren, 1);
	if (dcp->typec_mux && dcp->phy_managed_by_typec) {
		struct typec_altmode alt = { .svid = USB_TYPEC_DP_SID };
		struct typec_mux_state state = { .mode = TYPEC_STATE_SAFE };

		ret = typec_mux_set(dcp->typec_mux, &state);
		if (!ret) {
			state.alt = &alt;
			state.mode = TYPEC_DP_STATE_C;
			ret = typec_mux_set(dcp->typec_mux, &state);
		}
		if (ret)
			dev_warn(dcp->dev, "HDMI: PHY not set up again: %d\n", ret);
	}
	if (dcp->fixed_xbar && dcp->fixed_route_selected && !dcp->active_typec_route) {
		scoped_guard(mutex, &dcp->tb_lock)
			dcp->direct_xbar_up = NULL;
		ret = mux_control_deselect(dcp->fixed_xbar);
		dcp->fixed_route_selected = false;
		if (!ret)
			ret = dcp_fixed_output_select(dcp);
		if (ret)
			dev_warn(dcp->dev, "HDMI: crossbar output not selected again: %d\n", ret);
	}
}

void dcp_fabric_hdmi_reinit(struct apple_dcp *dcp, const char *why)
{
	guard(mutex)(&dcp_typec_fabric_lock);
	dcp_fixed_hdmi_reinit_locked(dcp, why);
}

/* A Thunderbolt tunnel holds its pipeline; direct moves never steal it. */
static bool dcp_typec_tunnel_held(struct apple_dcp *dcp)
{
	return dcp->active_typec_route && dcp->active_typec_route->tunnel;
}

static bool dcp_tb_services_ready(struct apple_dcp *dcp);

static struct apple_dcp_typec_route *
dcp_fabric_real_route(struct dcp_fabric_route *route)
{
	return route ? container_of(route, struct apple_dcp_typec_route, core) :
		       NULL;
}

static void dcp_fabric_snapshot_port(struct apple_dcp_typec_port *port,
				     bool tunnel)
{
	struct apple_dcp_typec_route *route;
	struct dcp_fabric_route **tail = &port->core.routes;

	lockdep_assert_held(&dcp_typec_fabric_lock);
	for (unsigned int i = 0; i < ARRAY_SIZE(port->slots); i++)
		port->core.owner[i] =
			port->slots[i] ? &port->slots[i]->core : NULL;
	port->core.preferred =
		port->preferred_route ? &port->preferred_route->core : NULL;
	port->core.wanted = port->dp_wanted && !port->typec_yielded;
	port->core.hpd = port->dp_hpd;
	port->core.candidate_crtcs[0] =
		port->connector ? port->connector->candidate_crtcs : 0;
	port->core.candidate_crtcs[1] =
		port->secondary_connector ?
			port->secondary_connector->candidate_crtcs :
			0;
	port->core.plan = &port->plan;
	list_for_each_entry(route, &port->routes, port_link) {
		struct apple_dcp *dcp = route->dcp;
		struct dcp_fabric_pipeline *pipeline = &dcp->fabric;

		pipeline->bound = !!dcp->crtc;
		pipeline->crtc_index =
			dcp->crtc ? drm_crtc_index(&dcp->crtc->base) : 0;
		/*
		 * The J613 internal pipe is a hybrid too, its panel being its
		 * fixed output, but not while the lid is closed and the panel
		 * off: the panel's connector reads disconnected then, and
		 * aquamarine gives a display on the left-front port the lowest
		 * free CRTC it can use, the internal pipe's (index 0, below
		 * dcpext's). Ranked as a plain pipeline, the route follows.
		 */
		pipeline->has_fixed = !!dcp->fixed_phy ||
			(dcp->clamshell && !READ_ONCE(dcp->clamshell_free));
		pipeline->fixed_busy = dcp_typec_route_busy(route);
		pipeline->owned = !!dcp->active_typec_route ||
				  dcp_typec_safe_held(dcp);
		pipeline->tunnel_held = dcp_typec_tunnel_held(dcp);
		pipeline->presence = dcp_hdmi_presence(dcp);
		pipeline->services_ready = tunnel ? dcp_tb_services_ready(dcp) :
						    !iomfb_m4_ext_failed(dcp);
		pipeline->external = dcp->external;
		route->core.pipeline = pipeline;
		route->core.tunnel = route->tunnel;
		route->core.dpin = route->tunnel_dpin;
		route->core.tunnel_clock_blocked = dcp_route_tunnel_clock_blocked(route);
		*tail = &route->core;
		tail = &route->core.next;
	}
	*tail = NULL;
}

/*
 * The pairing a compositor starting now would make, wherever the streams
 * sit at the moment: pipelines in CRTC index order, each to the first
 * stream that wants it.  A pipeline whose fixed output is live is left to
 * that output, unless a tunnel holds it: the output cannot have it back
 * then, and its connector reads disconnected.
 *
 * Tunnels are planned in connector order like any other stream, not
 * seated on the pipelines they hold: the compositor pairs their connectors
 * by order too, and seating them would plan the direct streams around
 * pairings it never makes.  A direct stream planned onto a pipeline a
 * tunnel holds cannot have it and stays dark, so it is left out and the
 * pass re-run, or every stream after it would be planned one pipeline
 * off.  Streams only ever drop out, so that settles within one pass per
 * port.  It also brings a tunnel's plan onto the pipeline it holds
 * wherever direct streams ahead of it were in the way.  A tunnel still
 * planned elsewhere cannot be brought there by any direct stream dropping
 * out, and the compositor pairs its connector wrongly whatever they do.
 */
static void dcp_typec_plan(struct drm_device *drm,
			   struct apple_dcp_typec_port *arriving, unsigned int dpin)
{
	struct apple_dcp_typec_port *port;
	struct dcp_fabric_port *ports = NULL, **port_tail = &ports;
	struct dcp_fabric_pipeline *pipelines = NULL,
				   **pipeline_tail = &pipelines;
	struct drm_crtc *crtc;

	list_for_each_entry(port, &dcp_typec_ports, link) {
		dcp_fabric_snapshot_port(port, false);
		*port_tail = &port->core;
		port_tail = &port->core.next;
	}
	*port_tail = NULL;
	drm_for_each_crtc(crtc, drm) {
		struct apple_dcp *dcp;

		if (t8132_ext_crtc(crtc))
			continue;
		dcp = platform_get_drvdata(to_apple_crtc(crtc)->dcp);
		if (!dcp->nr_typec_routes)
			continue;
		*pipeline_tail = &dcp->fabric;
		pipeline_tail = &dcp->fabric.next;
	}
	*pipeline_tail = NULL;
	dcp_fabric_plan(pipelines, ports, arriving ? &arriving->core : NULL,
			dpin);
	list_for_each_entry(port, &dcp_typec_ports, link) {
		port->target = dcp_fabric_real_route(port->plan.target[0]);
		port->secondary_target =
			dcp_fabric_real_route(port->plan.target[1]);
		port->plan_dark = port->plan.dark;
	}
}

/* Replay HPD to the pipeline a direct DP-alt port has just been given. */
static void dcp_typec_port_attach(struct apple_dcp_typec_port *port)
{
	struct apple_dcp *dcp = port->owner->dcp;

	port->hpd = port->dp_hpd;
	if (!port->hpd)
		return;

	WRITE_ONCE(dcp->typec_cable_connected, true);
	if (dcp->typec_connector)
		dcp_dptx_connect_oob(to_platform_device(dcp->dev), 0);
}

/*
 * Is a pipeline @port has a route to being handed back to its panel (the lid
 * opened)? Until a compositor was told that the panel is back, the port
 * takes no other pipeline: see dcp_typec_handback_done().
 */
static bool dcp_typec_port_handback(struct apple_dcp_typec_port *port)
{
	struct apple_dcp_typec_route *route;

	list_for_each_entry(route, &port->routes, port_link)
		if (route->dcp->clamshell && dcp_clamshell_handback(route->dcp))
			return true;
	return false;
}

/*
 * The pipeline a port without one takes: the one it last had if that is
 * free, as a compositor keeps a reconnected connector's CRTC, otherwise the
 * best-ranked free one.  Without dual-stream docks a free Type-C-only
 * pipeline comes first even when the port last had the hybrid, which an HDMI
 * display needs, unless the route would only follow its CRTC to the hybrid
 * (see dcp_fabric_score()).
 */
static struct apple_dcp_typec_route *
dcp_typec_free_route(struct apple_dcp_typec_port *port)
{
	struct dcp_fabric_policy policy = {
		.dual_stream = dcp_typec_ordered_dual_stream(),
		.follow = dcp_typec_port_follows(port),
		.hybrid_first = dcp_typec_hybrid_first(),
	};

	/* Its display would come up before the panel does. */
	if (dcp_typec_port_handback(port))
		return NULL;
	dcp_fabric_snapshot_port(port, false);
	return dcp_fabric_real_route(dcp_fabric_free_route(&port->core,
							   &policy));
}

/*
 * Route the direct DP-alt ports left waiting for a pipeline.  Their DP
 * state is not reported again while it stays the same, so nothing else
 * would.  Each goes back to the pipeline it last had if that is free, as
 * a compositor keeps a reconnected connector's CRTC, and otherwise takes
 * the lowest free one, the CRTC a compositor gives a new connector.
 */
static void dcp_typec_route_waiting(void)
{
	struct apple_dcp_typec_port *port;
	struct apple_dcp_typec_route *route;
	int ret;

	list_for_each_entry(port, &dcp_typec_ports, link) {
		struct dcp_fabric_port state = {
			.owner[0] = port->owner ? &port->owner->core : NULL,
			.wanted = port->dp_wanted && !port->typec_yielded,
			.hpd = port->dp_hpd,
		};

		if (!dcp_fabric_waiting(&state))
			continue;
		/* Not before the DRM device registers: dcp_typec_reorder() does it then. */
		if (dcp_typec_awaits_drm(port))
			continue;

		route = dcp_typec_free_route(port);
		if (!route)
			continue;
		ret = dcp_typec_route_activate(route, route->xbar);
		if (ret) {
			/* Not retried on a timer: a freed pipeline, a sink status change or a replug is. */
			dev_warn(route->dcp->dev, "display on %pOF not routed: activating the pipeline failed: %d\n",
				 port->connector_np, ret);
			continue;
		}
		port->owner = route;
		if (port->busy_noted) {
			const char *label = NULL;

			of_property_read_string(port->connector_np, "label", &label);
			dev_info(route->dcp->dev, "the display on %s takes over this pipeline\n",
				 label ?: "a USB-C port");
		}
		port->busy_noted = false;

		dcp_typec_port_attach(port);
	}
}

/*
 * Prefer connector order when placing Type-C streams before a DRM master
 * starts. This is an allocation policy, not a promise about the CRTC that
 * userspace must choose: each connected encoder advertises only its actual
 * route, and atomic encoder selection checks that ownership. Route changes
 * publish the new mask through hotplug; the plan uses candidate_crtcs so
 * narrowing the advertised mask does not remove hardware routing choices.
 *
 * Only direct DP-alt routes move: each goes to exactly its planned
 * pipeline.  A Thunderbolt tunnel never moves once set up, so where one
 * sits on a pipeline planned for a direct stream, or the plan has nothing
 * for it, that stream stays unrouted and its connector disconnected.
 * Placing it on some other pipeline would have the compositor cross both
 * displays; dark is the better failure.  @arriving/@dpin is a tunnel
 * stream asking for a pipeline, planned like any other; its route is
 * returned for apple_dcp_tb_dp_tunnel() to set up, or NULL if the plan
 * has none for it or another tunnel holds that one.
 *
 * A move is an unplug and replug.  Every route that moves is taken down
 * first, so that two never share a pipeline midway, then each goes up on
 * its new pipeline with its HPD replayed; the hotplugs this sends make
 * fbdev and userspace re-probe.
 */
struct dcp_rebalance_context {
	struct drm_device *drm;
	struct apple_dcp_typec_port *arriving;
	unsigned int dpin;
	struct apple_dcp_typec_route *planned;
};

struct dcp_deactivate_context {
	struct apple_dcp_typec_port *port;
	struct apple_dcp_typec_route *owner;
	struct apple_dcp *dcp;
};

static int dcp_rebalance_route_deactivate(void *data)
{
	struct dcp_deactivate_context *ctx = data;

	return dcp_typec_route_deactivate(ctx->owner);
}

static bool dcp_rebalance_route_selected(void *data)
{
	struct dcp_deactivate_context *ctx = data;

	return ctx->owner->selected;
}

static bool dcp_rebalance_fixed_live(void *data)
{
	struct dcp_deactivate_context *ctx = data;
	struct apple_dcp *dcp = ctx->dcp;

	return dcp->hdmi_hpd && dcp->active && gpiod_get_value_cansleep(dcp->hdmi_hpd);
}

static void dcp_rebalance_keep_owner(void *data)
{
	struct dcp_deactivate_context *ctx = data;

	dcp_typec_port_attach(ctx->port);
}

static void dcp_rebalance_clear_owner(void *data)
{
	struct dcp_deactivate_context *ctx = data;

	ctx->port->owner = NULL;
}

static void dcp_rebalance_connect_fixed(void *data)
{
	struct dcp_deactivate_context *ctx = data;

	dcp_dptx_connect(ctx->dcp, 0);
}

static const struct dcp_fabric_deactivate_ops dcp_rebalance_deactivate_ops = {
	.deactivate = dcp_rebalance_route_deactivate,
	.selected = dcp_rebalance_route_selected,
	.fixed_live = dcp_rebalance_fixed_live,
	.keep_owner = dcp_rebalance_keep_owner,
	.clear_owner = dcp_rebalance_clear_owner,
	.connect_fixed = dcp_rebalance_connect_fixed,
};

static void dcp_rebalance_plan(void *data)
{
	struct dcp_rebalance_context *ctx = data;

	dcp_typec_plan(ctx->drm, ctx->arriving, ctx->dpin);
	if (ctx->arriving) {
		ctx->planned = ctx->dpin ? ctx->arriving->secondary_target : ctx->arriving->target;
		if (ctx->planned && dcp_typec_tunnel_held(ctx->planned->dcp)) {
			ctx->planned = NULL;
			dcp_typec_plan(ctx->drm, NULL, 0);
		}
	}
}

static void *dcp_rebalance_first(void *data)
{
	return list_first_entry_or_null(&dcp_typec_ports, struct apple_dcp_typec_port, link);
}

static void *dcp_rebalance_next(void *data, void *entry)
{
	struct apple_dcp_typec_port *port = entry;

	return list_is_last(&port->link, &dcp_typec_ports) ? NULL : list_next_entry(port, link);
}

static bool dcp_rebalance_deactivate(void *data, void *entry)
{
	struct apple_dcp_typec_port *port = entry;
	struct apple_dcp_typec_route *owner = port->owner;
	struct apple_dcp *dcp;
	struct dcp_deactivate_context ctx;
	int ret;

	/* A port in SAFE keeps its owner until the set phase completes. */
	if (port->safe_pending)
		return false;
	if (!dcp_fabric_movable(owner ? &owner->core : NULL,
				port->target ? &port->target->core : NULL))
		return false;
	dcp = owner->dcp;
	dev_info(dcp->dev, "re-routing %pOF from %s to %s for Type-C connector order\n",
		 port->connector_np, dev_name(dcp->dev),
		 port->target ? dev_name(port->target->dcp->dev) : "none");
	if (port->hpd || dcp->typec_cable_connected ||
	    (dcp->typec_connector && dcp->typec_connector->connected)) {
		ret = dcp_dptx_disconnect_oob(to_platform_device(dcp->dev), 0);
		/* H17P external pipes keep their own stop recovery, as before. */
		if (ret && !dcp_is_retained_external(dcp))
			return true;
	}
	port->hpd = false;
	ctx.port = port;
	ctx.owner = owner;
	ctx.dcp = dcp;
	return dcp_fabric_run_deactivate(&dcp_rebalance_deactivate_ops, &ctx);
}

static bool dcp_rebalance_activate(void *data, void *entry)
{
	struct dcp_rebalance_context *ctx = data;
	struct apple_dcp_typec_port *port = entry;
	struct apple_dcp_typec_route *route = port->target;
	int ret;

	if (port->owner || !port->dp_wanted || !port->dp_hpd || port == ctx->arriving)
		return false;
	if (!route || !dcp_typec_route_available(route)) {
		port->applied_valid = false;
		return false;
	}
	ret = dcp_typec_route_activate(route, route->xbar);
	if (ret) {
		dev_warn(route->dcp->dev, "display on %pOF not routed: activating the pipeline failed: %d\n",
			 port->connector_np, ret);
		port->applied_valid = false;
		return true;
	}
	port->owner = route;
	port->preferred_route = route;
	dcp_typec_port_attach(port);
	return false;
}

static const struct dcp_fabric_rebalance_ops dcp_rebalance_ops = {
	.plan = dcp_rebalance_plan,
	.first = dcp_rebalance_first,
	.next = dcp_rebalance_next,
	.deactivate = dcp_rebalance_deactivate,
	.activate = dcp_rebalance_activate,
};

static struct apple_dcp_typec_route *
dcp_typec_rebalance_locked(struct apple_dcp_typec_port *arriving, unsigned int dpin)
{
	struct dcp_rebalance_context ctx = {
		.drm = dcp_typec_drm(),
		.arriving = arriving,
		.dpin = dpin,
	};

	lockdep_assert_held(&dcp_typec_fabric_lock);
	dcp_fabric_run_rebalance(&dcp_rebalance_ops, &ctx);
	return ctx.planned;
}

static bool dcp_typec_hdmi_reclaim(struct apple_dcp *dcp);

/*
 * A display is plugged into the HDMI port while its pipeline, the hybrid,
 * drives a Type-C port.  Without dual-stream docks nothing moves for it: a
 * compositor keeps its connector-to-CRTC pairing and could miss a moved
 * display's brief unplug.  The HDMI display waits and is handed the hybrid
 * when the Type-C display lets it go (see dcp_typec_route_deactivate()),
 * unless the Type-C display can be moved out of its way (see
 * dcp_typec_hdmi_reclaim()).
 */
static void dcp_typec_hdmi_waits(struct apple_dcp *dcp)
{
	struct apple_dcp_typec_route *owner = READ_ONCE(dcp->active_typec_route);

	lockdep_assert_held(&dcp_typec_fabric_lock);

	if (owner && dcp_typec_hdmi_reclaim(dcp))
		return;
	if (owner)
		dev_info(dcp->dev, "HDMI display waits: its pipeline drives the %s on %pOF\n",
			 owner->tunnel ? "Thunderbolt display" : "display",
			 owner->port->connector_np);
}

/*
 * A route has let its pipeline go.  Until a compositor owns the display of a
 * dual-stream machine the plan places everything anew; otherwise the
 * pipeline goes to a port left waiting for one.  The caller has already
 * handed a hybrid back to a live HDMI display.
 */
static void dcp_typec_pipeline_freed(void)
{
	if (dcp_fabric_capacity_action(dcp_typec_keep_order()) == DCP_FABRIC_REBALANCE)
		dcp_typec_rebalance_locked(NULL, 0);
	else
		dcp_typec_route_waiting();
}

/*
 * Re-run the pairing pass from outside the fabric: once DRM is registered,
 * as the displays waiting for that are routed now, and when the last
 * compositor or boot splash has closed the device, as the next one pairs
 * the connectors from scratch.  Where the routes keep no connector order
 * (single-stream wiring, such as T6000), or a compositor already holds the
 * device, the waiting displays take free pipelines as they do when one is
 * let go of.
 */
void dcp_typec_reorder(void)
{
	guard(mutex)(&dcp_typec_fabric_lock);

	if (dcp_typec_keep_order())
		dcp_typec_rebalance_locked(NULL, 0);
	else
		dcp_typec_route_waiting();
}

static int dcp_typec_port_busy(struct apple_dcp_typec_port *port,
			       struct apple_dcp *dcp);
static void dcp_typec_clamshell_settle(void);
static void dcp_typec_clamshell_serve_waiting(void);

/*
 * The J613 internal pipe became free for a Type-C display (lid closed, panel
 * off) or is its panel's again (the lid opens). Free: it takes a port left
 * waiting for a pipeline, as any pipeline that is let go of, ranked before
 * dcpext while it is free (see dcp_fabric_snapshot_port()); and before a
 * compositor owns the displays (boot with the lid closed), a display that
 * took dcpext on the left-front port moves to it, where the compositor will
 * pair that display (dcp_typec_clamshell_settle()); once a compositor runs,
 * that display moves only if another one waits for dcpext
 * (dcp_typec_clamshell_serve_waiting()). Its panel's again: the
 * display it drives lets go of it (powered off first), and goes to another
 * free pipeline or waits again, once a compositor has given the panel its
 * CRTC back (dcp_typec_handback_done()).
 */
void dcp_typec_pipeline_changed(struct apple_dcp *dcp)
{
	unsigned int i;

	guard(mutex)(&dcp_typec_fabric_lock);

	if (!dcp_typec_route_fixed_output_busy(&dcp->typec_routes[0])) {
		dcp_typec_pipeline_freed();
		dcp_typec_clamshell_settle();
		dcp_typec_clamshell_serve_waiting();
		return;
	}
	for (i = 0; i < dcp->nr_typec_routes; i++) {
		struct apple_dcp_typec_route *route = &dcp->typec_routes[i];
		struct apple_dcp_typec_port *port = route->port;

		if (port->owner != route || route->tunnel)
			continue;
		dcp_clamshell_leaving(dcp, port->connector);
		iomfb_v14_7_typec_power_off(dcp);
		/* The display loses this pipeline, and its CRTC, for good. */
		if (port->hpd || dcp->typec_cable_connected ||
		    (dcp->typec_connector && dcp->typec_connector->connected))
			dcp_dptx_unplug_oob(to_platform_device(dcp->dev), 0);
		port->hpd = false;
		/* Idle is unproven: the port keeps the route until it lets go of it. */
		if (dcp_typec_route_deactivate(route))
			continue;
		port->owner = NULL;
		port->applied_valid = false;
		/*
		 * Another pipeline may be free by now. While a compositor
		 * still has to give the panel its CRTC back, the display
		 * waits for dcp_typec_handback_done().
		 */
		dcp_typec_pipeline_freed();
		if (!port->owner && port->dp_wanted && port->dp_hpd) {
			port->busy_noted = false;
			dcp_typec_port_busy(port, dcp);
		}
	}
}

/*
 * A compositor was told that @dcp's panel is back, or the lid closed again:
 * the displays on the ports @dcp has a route to, which waited for that, take
 * a free pipeline now, or wait for one with the usual line.
 */
void dcp_typec_handback_done(struct apple_dcp *dcp)
{
	unsigned int i;

	guard(mutex)(&dcp_typec_fabric_lock);

	dcp_typec_pipeline_freed();
	for (i = 0; i < dcp->nr_typec_routes; i++) {
		struct apple_dcp_typec_port *port = dcp->typec_routes[i].port;

		if (!port->owner && port->dp_wanted && port->dp_hpd)
			dcp_typec_port_busy(port, dcp);
	}
}

static int dcp_typec_route_prepare(struct typec_mux_dev *mux,
				   struct typec_mux_state *state)
{
	struct apple_dcp_typec_route *route = typec_mux_get_drvdata(mux);
	struct apple_dcp_typec_port *port = route->port;
	struct apple_dcp *dcp;
	int ret;

	guard(mutex)(&dcp_typec_fabric_lock);
	if (state->mode != TYPEC_STATE_SAFE)
		return port->safe_pending ? -EAGAIN : 0;
	if (!port->owner || port->owner->tunnel)
		return 0;
	dcp = port->owner->dcp;
	/* Stop new admission, but retain the owner until the set phase succeeds. */
	if (!port->safe_pending)
		port->safe_finish_ready = false;
	port->safe_pending = true;
	port->applied_valid = false;
	port->dp_wanted = false;
	port->dp_hpd = false;
	/* HPD absence alone is not proof of a completed firmware shutdown. */
	if (dcp_is_retained_external(dcp)) {
		scoped_guard(mutex, &dcp->external_lock) {
			if (dcp->external_error)
				return dcp->external_error;
			if (!dcp->external_cable && dcp->external_stopped &&
			    !READ_ONCE(dcp->dptxport[0].connected)) {
				port->hpd = false;
				return 0;
			}
		}
	}
	ret = dcp_dptx_unplug_oob(to_platform_device(dcp->dev), 0);
	if (ret)
		return ret;
	port->hpd = false;
	return 0;
}

/*
 * A T8142 external processor (firmware 27) behind a Type-C PHY of the T8122
 * generation: the firmware probes AUX as soon as its route is offered, so the
 * route is applied only once the PHY has finished its own mode change.
 */
static bool dcp_t8142_ext(struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
	       dcp->hw.typec_route_after_phy;
}

static int dcp_typec_route_apply(struct typec_mux_dev *mux,
				 struct typec_mux_state *state);

static int dcp_typec_route_finish(struct typec_mux_dev *mux,
				  struct typec_mux_state *state)
{
	struct apple_dcp_typec_route *route = typec_mux_get_drvdata(mux);
	struct apple_dcp_typec_port *port = route->port;
	int ret;

	/* Every provider's set phase (including the PHY) has completed. */
	if (dcp_t8142_ext(route->dcp) && state->mode != TYPEC_STATE_SAFE)
		return dcp_typec_route_apply(mux, state);

	guard(mutex)(&dcp_typec_fabric_lock);
	if (state->mode != TYPEC_STATE_SAFE || !port->safe_pending ||
	    port->safe_finish_ready)
		return 0;
	ret = port->owner ? dcp_typec_route_deactivate(port->owner) : 0;
	if (ret)
		return ret;
	port->safe_finish_ready = true;
	return 0;
}

static void dcp_typec_route_commit(struct typec_mux_dev *mux,
				   struct typec_mux_state *state)
{
	struct apple_dcp_typec_port *port =
		((struct apple_dcp_typec_route *)typec_mux_get_drvdata(mux))->port;

	guard(mutex)(&dcp_typec_fabric_lock);
	if (state->mode != TYPEC_STATE_SAFE || !port->safe_pending)
		return;
	if (port->owner)
		port->preferred_route = port->owner;
	port->owner = NULL;
	port->safe_pending = false;
	port->safe_finish_ready = false;
	port->applied_alt = state->alt;
	port->applied_mode = state->mode;
	port->applied_status = 0;
	port->applied_conf = 0;
	port->applied_valid = true;
	dcp_typec_pipeline_freed();
}

/*
 * A DP display on @port gets no pipeline: every one that could drive it
 * drives another display. Say so once per plug, with the display's HPD up;
 * the port controller only logs the -ENOSPC. When one of those displays goes,
 * the freed pipeline takes a waiting display without a replug (see
 * dcp_typec_pipeline_freed()).
 */
static int dcp_typec_port_busy(struct apple_dcp_typec_port *port,
			       struct apple_dcp *dcp)
{
	const char *label = NULL;

	/* This tree reports a port without a pipeline as -ENOSPC. */
	if (port->busy_noted || dcp_typec_port_handback(port))
		return -ENOSPC;
	port->busy_noted = true;
	of_property_read_string(port->connector_np, "label", &label);
	dev_info(dcp->dev,
		 "display on %s waits for a free external display pipeline (each one drives another display or has failed); it lights up on its own when one of those displays is unplugged\n",
		 label ?: "a USB-C port");
	return -ENOSPC;
}

/*
 * Move the display on @port from @from (dcpext) to @to, the free J613
 * internal pipe: an unplug and replug, as any move. Returns whether @from
 * was let go of.
 */
static bool dcp_typec_clamshell_move(struct apple_dcp_typec_port *port,
				     struct apple_dcp_typec_route *from,
				     struct apple_dcp_typec_route *to)
{
	struct apple_dcp *dcp = from->dcp;
	int ret;

	lockdep_assert_held(&dcp_typec_fabric_lock);
	if (port->hpd || dcp->typec_cable_connected ||
	    (dcp->typec_connector && dcp->typec_connector->connected)) {
		ret = dcp_dptx_disconnect_oob(to_platform_device(dcp->dev), 0);
		if (ret)
			return false;
	}
	port->hpd = false;
	ret = dcp_typec_route_deactivate(from);
	if (ret)
		return false;
	port->owner = NULL;
	port->applied_valid = false;
	port->preferred_route = to;
	/* @from is free now, whether the internal pipe takes over or not */
	if (dcp_typec_route_activate(to, to->xbar)) {
		port->busy_noted = false;
		dcp_typec_port_busy(port, to->dcp);
		return true;
	}
	port->owner = to;
	dcp_typec_port_attach(port);
	return true;
}

/*
 * J613 with the lid closed: a display arriving on @port can only have
 * dcpext, which drives the display on the left-front port, and the internal
 * pipe, which only reaches that port, is free. Move the left-front
 * display to the internal pipe (an unplug and replug, as any move), so that
 * dcpext is free for @port. Only then: nothing moves otherwise. Returns
 * whether a pipeline @port can have was let go of.
 */
static bool dcp_typec_clamshell_make_room(struct apple_dcp_typec_port *port)
{
	struct apple_dcp_typec_port *other;
	struct apple_dcp_typec_route *route, *from, *to;
	struct apple_dcp *dcp;
	bool reachable;

	lockdep_assert_held(&dcp_typec_fabric_lock);
	if (!port->dp_hpd)
		return false;
	list_for_each_entry(other, &dcp_typec_ports, link) {
		from = other->owner;
		if (other == port || !from || from->tunnel || other->secondary_owner ||
		    from->dcp->clamshell)
			continue;
		/* @port could have the pipeline @other has... */
		reachable = false;
		list_for_each_entry(route, &port->routes, port_link)
			reachable |= route->dcp == from->dcp && !route->tunnel;
		if (!reachable)
			continue;
		/* ...and @other could have the free internal pipe instead. */
		to = NULL;
		list_for_each_entry(route, &other->routes, port_link)
			if (route->dcp->clamshell && !route->tunnel &&
			    dcp_typec_route_available(route))
				to = route;
		if (!to)
			continue;

		dcp = from->dcp;
		dev_info(dcp->dev, "lid closed: the display on %pOF moves to the internal pipe, so that this pipeline can drive the one on %pOF\n",
			 other->connector_np, port->connector_np);
		return dcp_typec_clamshell_move(other, from, to);
	}
	return false;
}

/*
 * Before a compositor owns the displays (boot with the lid closed): a
 * display on the left-front port that took dcpext before the internal pipe
 * was free moves to the internal pipe, the CRTC aquamarine will pair it
 * with (the lowest free one it can use while the panel's connector reads
 * disconnected). Once a compositor runs it keeps the CRTC it gave the
 * display, so nothing moves then.
 */
static void dcp_typec_clamshell_settle(void)
{
	struct apple_dcp_typec_port *port;
	struct apple_dcp_typec_route *route, *from, *to;
	struct drm_device *drm;
	bool moved = false;

	lockdep_assert_held(&dcp_typec_fabric_lock);
	/*
	 * Not dcp_typec_drm(): that one only answers on dual-stream machines
	 * (every port with a second connector), so on J613 it never found the
	 * device and this moved displays under a running compositor.
	 */
	drm = dcp_typec_any_drm();
	if (drm && dcp_typec_frozen(drm))
		return;
	list_for_each_entry(port, &dcp_typec_ports, link) {
		from = port->owner;
		if (!from || from->tunnel || port->secondary_owner ||
		    from->dcp->clamshell)
			continue;
		to = NULL;
		list_for_each_entry(route, &port->routes, port_link)
			if (route->dcp->clamshell && !route->tunnel &&
			    dcp_typec_route_available(route))
				to = route;
		if (!to)
			continue;
		dev_info(from->dcp->dev, "lid closed, before a compositor started: the display on %pOF moves to the internal pipe, where the compositor will pair it\n",
			 port->connector_np);
		moved |= dcp_typec_clamshell_move(port, from, to);
	}
	/* dcpext is free now: a display waiting for it takes it */
	if (moved)
		dcp_typec_route_waiting();
}

/*
 * The internal pipe became free with the lid closed while a display waits
 * for dcpext, which drives the display on the left-front port (the lid was
 * opened, both were plugged in, the second one waited): move the left-front
 * display to the internal pipe and give dcpext to the one waiting, as when
 * that display arrives with the lid already closed
 * (dcp_typec_clamshell_make_room()). Nothing moves when nothing waits: the
 * compositor keeps the display where it is.
 */
static void dcp_typec_clamshell_serve_waiting(void)
{
	struct apple_dcp_typec_port *port;
	bool moved = false;

	lockdep_assert_held(&dcp_typec_fabric_lock);
	list_for_each_entry(port, &dcp_typec_ports, link) {
		if (port->owner || port->secondary_owner || !port->dp_wanted ||
		    !port->dp_hpd || dcp_typec_free_route(port))
			continue;
		moved |= dcp_typec_clamshell_make_room(port);
	}
	if (moved)
		dcp_typec_route_waiting();
}


static int dcp_typec_unplug(void *ctx)
{
	struct apple_dcp *dcp = ctx;

	return dcp_dptx_unplug_oob(to_platform_device(dcp->dev), 0);
}

static int dcp_typec_route_apply(struct typec_mux_dev *mux,
				 struct typec_mux_state *state)
{
	struct apple_dcp_typec_route *route = typec_mux_get_drvdata(mux);
	struct apple_dcp_typec_port *port = route->port;
	struct apple_dcp_typec_route *best = NULL;
	bool is_dp = dcp_typec_route_is_dp(state);
	struct typec_displayport_data *dp_data = is_dp ? state->data : NULL;
	u32 dp_status = dp_data ? dp_data->status : 0;
	u32 dp_conf = dp_data ? dp_data->conf : 0;
	bool hpd = dp_data && (dp_data->status & DP_STATUS_HPD_STATE);
	bool was_counted;
	bool finished = false;
	int ret = 0;

	/* A failed T8122 dcpext drives nothing; USB on the port goes on. */
	if (READ_ONCE(route->dcp->ext_dead))
		return 0;

	guard(mutex)(&dcp_typec_fabric_lock);

	if (state->mode == TYPEC_STATE_SAFE && port->safe_pending)
		return 0;
	/* The previous SAFE transition has not finished; retry. */
	if (port->safe_pending)
		return -EAGAIN;

	/*
	 * Released for a firmware sleep: nothing is routed until the wake. Not recorded
	 * either, so the port controller's state after the wake is applied in full.
	 */
	if (port->sleep_held) {
		/* A withdrawn display's cable has left: what is plugged next routes anew. */
		if (port->sleep_withdrawn && !is_dp) {
			port->sleep_held = false;
			port->sleep_withdrawn = false;
		}
		port->applied_valid = false;
		return 0;
	}

	/*
	 * Every candidate route for this port is notified with the same state,
	 * so only the first to arrive does the work; the others return early.
	 * That includes a sink's IRQ_HPD request: the port controller sends a
	 * new one as a changed status, clearing IRQ_HPD first when the route
	 * still holds the previous request (cd321x_dp_send()).
	 *
	 * Deliberately not a nominated coordinator: fwnode_typec_mux_get()
	 * caps the providers one connector may have and drops the remainder
	 * without a word, so a nominated route might never be called at all --
	 * and the port would then never be routed.
	 */
	if (port->applied_valid && port->applied_alt == state->alt &&
	    port->applied_mode == state->mode &&
	    port->applied_status == dp_status && port->applied_conf == dp_conf)
		return 0;

	port->applied_alt = state->alt;
	port->applied_mode = state->mode;
	port->applied_status = dp_status;
	port->applied_conf = dp_conf;
	/* Failed route acquisition must remain retryable on the next update. */
	port->applied_valid = false;

	/* did the pairing pass count this port's direct stream so far? */
	was_counted = port->dp_wanted && port->dp_hpd;

	/* Keep a direct route until DCP acknowledges release of its display. */
	if (!hpd && port->owner && !port->owner->tunnel) {
		struct apple_dcp *dcp = port->owner->dcp;

		if (port->hpd || dcp->typec_cable_connected ||
		    (dcp->typec_connector && dcp->typec_connector->connected)) {
			ret = dcp_dptx_unplug_oob(to_platform_device(dcp->dev), 0);
			/* H17P external pipes keep their own stop recovery, as before. */
			if (ret && !dcp_is_retained_external(dcp))
				return ret;
		}
		/*
		 * Desktop 26.x, firmware 27, and 14.7 native external pipes
		 * can have fewer Type-C pipelines than USB-C ports. A sink
		 * that went away while the port stays in DP alt mode (a dock
		 * whose monitor was unplugged) must give back the pipeline,
		 * its crossbar and the PHY, or a display on another port is
		 * refused as busy. The route is taken again when HPD returns.
		 */
		if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP ||
		    dcp_is_v14_7_external(dcp) ||
		    dcp_t6041_ext_v27(dcp) ||
		    dcp_t8142_ext(dcp)) {
			port->preferred_route = port->owner;
			port->hpd = false;
			/*
			 * Not waiting for a pipeline either until HPD returns:
			 * the pipeline just freed must not route this port again.
			 */
			port->dp_hpd = false;
			ret = dcp_typec_route_deactivate(port->owner);
			if (ret)
				return ret;
			port->owner = NULL;

			/* The hybrid went back to a live HDMI display. */
			if (dcp->hdmi_hpd && dcp->active && !READ_ONCE(dcp->hdmi_yielded) &&
			    gpiod_get_value_cansleep(dcp->hdmi_hpd))
				dcp_dptx_connect(dcp, 0);
			dcp_typec_pipeline_freed();
		}
	}

	if (!is_dp) {
		struct apple_dcp_typec_route *r;

		port->dp_wanted = false;
		port->dp_hpd = false;
		port->busy_noted = false;
		/* The Type-C display is gone: a hybrid it took goes back to HDMI. */
		dcp_hybrid_fails = 0;
		port->typec_yielded = false;
		list_for_each_entry(r, &port->routes, port_link) {
			if (!READ_ONCE(r->dcp->hdmi_yielded))
				continue;
			dev_info(r->dcp->dev, "Type-C display gone: the hybrid goes back to HDMI\n");
			WRITE_ONCE(r->dcp->hdmi_yielded, false);
		}

		/* a Thunderbolt/USB4 DP tunnel is torn down by its own path */
		if (dcp_typec_port_tunneled(port)) {
			port->applied_valid = true;
			return 0;
		}
		if (port->owner) {
			struct apple_dcp *dcp = port->owner->dcp;

			port->preferred_route = port->owner;
			port->hpd = false;
			ret = dcp_typec_route_deactivate(port->owner);
			if (ret)
				return ret;
			port->owner = NULL;

			if (dcp->hdmi_hpd && dcp->active &&
			    gpiod_get_value_cansleep(dcp->hdmi_hpd))
				dcp_dptx_connect(dcp, 0);
			dcp_typec_pipeline_freed();
		} else if (was_counted && dcp_typec_keep_order()) {
			/* a stream the plan left dark is gone: plan the rest */
			dcp_typec_rebalance_locked(NULL, 0);
		}

		port->safe_pending = false;
		/* Data-only USB4 changes do not invalidate other display routes. */
		port->applied_valid = true;
		return 0;
	}

	/*
	 * A Thunderbolt DP tunnel still owns the port (its teardown is on the
	 * way): don't act on or remember this state; the tunnel teardown drops
	 * what was recorded so the next update is applied.
	 */
	if (dcp_typec_port_tunneled(port)) {
		port->applied_valid = false;
		return 0;
	}

	/*
	 * No DP alt mode on this T8132 port. The state is taken as applied and
	 * nothing is routed, as before these routes existed, so the port
	 * controller's mode change goes on. USB, USB4/TBT and safe states are
	 * handled above as on every other SoC.
	 */
	if (dcp_typec_route_no_dp_alt(route)) {
		dev_info_once(route->dcp->dev,
			      "DP alt mode display not routed: no DP alt mode PHY on this port\n");
		port->applied_valid = true;
		return 0;
	}

	port->dp_wanted = true;
	port->dp_hpd = hpd;

	/*
	 * Not before the DRM device registers: the display waits unrouted,
	 * and dcp_typec_reorder() routes it then. Unlike a wait for a busy
	 * pipeline this reports success: the port controller keeps a state
	 * it failed to set as unknown, and would then pass the first short
	 * HPD pulse after the routing on as HPD high only, without the low
	 * half that has the link trained again.
	 */
	if (!port->owner && dcp_typec_awaits_drm(port)) {
		if (!hpd) {
			port->applied_valid = true;
			return 0;
		}
		if (!port->drm_wait_noted) {
			const char *label = NULL;

			of_property_read_string(port->connector_np, "label", &label);
			dev_info(route->dcp->dev, "display on %s waits for DRM registration\n",
				 label ?: "a USB-C port");
			port->drm_wait_noted = true;
		}
		return 0;
	}

	/*
	 * Until a compositor owns the display, a direct DP-alt stream has a
	 * pipeline only while its sink asserts HPD, and the pairing pass
	 * places it: HPD coming or going is the stream connecting or
	 * disconnecting as far as a compositor can tell.  Otherwise the port
	 * takes the lowest free pipeline on DP entry, as a compositor does.
	 */
	if (dcp_typec_keep_order()) {
		struct apple_dcp_typec_route *owner = port->owner;

		/* it connects or disconnects, or is not routed as it should be */
		if (hpd != was_counted || !owner != !hpd)
			dcp_typec_rebalance_locked(NULL, 0);
		if (!port->owner) {
			if (hpd)
				return dcp_typec_port_busy(port, route->dcp);
			port->applied_valid = true;
			return 0;
		}
		/* just attached, its HPD replayed: nothing left to apply */
		if (port->owner != owner) {
			port->applied_valid = true;
			return 0;
		}
	}

	/*
	 * Only a port with a sink (HPD) takes a pipeline. A dock or cable in DP
	 * alt mode without a display behind it would otherwise hold one against
	 * a port that has a display, for as long as it stays plugged in. The
	 * port controller reports HPD as a new status when a display appears,
	 * and the port is routed then. What a port that owns a pipeline does on
	 * an HPD drop is unchanged.
	 */
	if (!port->owner && !hpd) {
		port->applied_valid = true;
		return 0;
	}

	/* It gave its pipes to an HDMI display, see dcp_hybrid_work(). */
	if (!port->owner && port->typec_yielded) {
		port->applied_valid = true;
		return 0;
	}

	if (!port->owner) {
		best = dcp_typec_free_route(port);
		if (!best && dcp_typec_clamshell_make_room(port))
			best = dcp_typec_free_route(port);
		/* Every pipeline is driving another port's display. */
		if (!best)
			return dcp_typec_port_busy(port, route->dcp);

		ret = dcp_typec_route_activate(best, best->xbar);
		if (ret)
			return ret;
		port->owner = best;
		/* a later wait of this plug is reported again */
		port->busy_noted = false;
	}

	/* An earlier HPD low left this release unacknowledged; see the !hpd case. */
	if (hpd && !port->owner->tunnel) {
		struct apple_dcp *dcp = port->owner->dcp;
		bool held = port->hpd;

		ret = dcp_fabric_finish_unplug(&port->hpd,
					       READ_ONCE(dcp->typec_unplug_pending) &&
					       !READ_ONCE(dcp->typec_cable_connected),
					       dcp_typec_unplug, dcp);
		if (ret)
			return ret;
		finished = held && !port->hpd;
	}

	if (hpd && !port->hpd) {
		struct apple_dcp *dcp = port->owner->dcp;

		WRITE_ONCE(dcp->typec_cable_connected, true);
		if (dcp->typec_connector) {
			ret = dcp_dptx_connect_oob(to_platform_device(dcp->dev), 0);
			/* The sink of a finished release is connected on the next update. */
			if (ret && finished)
				return ret;
		} else if (dcp_is_t8132_ext(dcp)) {
			/*
			 * A T8132 dcpext has no connector of its own: it connects
			 * from the Type-C reconnect work, as for a tunnel.
			 */
			dcp_queue_typec_reconnect(dcp, 0);
		}
	} else if (hpd && dp_data && (dp_data->status & DP_STATUS_IRQ_HPD)) {
		struct apple_dcp *dcp = port->owner->dcp;

		/*
		 * The request goes to the firmware's DPTX port, which reads the
		 * sink's status and services it (dcp_dptx_sink_irq()). H17P
		 * applies the active mode again. A running relink connects the
		 * sink anew; see dcp_typec_sink_relink(). A sink the firmware
		 * disconnected is recovered (dcp_dptx_recover_irq()).
		 */
		if (dcp->typec_connector && dcp->fw_compat == DCP_FIRMWARE_H17P)
			dcp_retrain_oob(dcp->typec_connector);
		else if (dcp->typec_connector && dcp->external_native)
			ret = dcp_dptx_sink_irq(dcp);
		else if (dcp->typec_connector && !dcp_typec_sink_relink(dcp))
			ret = READ_ONCE(dcp->typec_connector->connected) ?
			      dcp_dptx_sink_irq(dcp) : dcp_dptx_recover_irq(dcp);
		if (ret)
			return ret;
	}
	port->hpd = hpd;
	port->applied_valid = true;

	return 0;
}

static int dcp_typec_route_set(struct typec_mux_dev *mux,
			       struct typec_mux_state *state)
{
	struct apple_dcp_typec_route *route = typec_mux_get_drvdata(mux);

	if (dcp_t8142_ext(route->dcp) && state->mode != TYPEC_STATE_SAFE)
		return 0;
	return dcp_typec_route_apply(mux, state);
}

/* The T8142-layout crossbar (one per ATC on T6050) */
static bool dcp_xbar_t8142(struct mux_control *mux)
{
	return mux && of_device_is_compatible(mux->chip->dev.parent->of_node,
					      "apple,t8142-display-crossbar");
}

/* The T6041-layout crossbar (one per ATC on T6040/T6041) */
static bool dcp_xbar_t6041(struct mux_control *mux)
{
	return mux && of_device_is_compatible(mux->chip->dev.parent->of_node,
					      "apple,t6041-display-crossbar");
}

/*
 * Tunnel routes whose crossbar must point the DP IN output at its pipeline
 * before the firmware uses AUX through it, i.e. from DCP's Activate: the T6030
 * 14.7 pipeline on its T602X crossbar (other T602X tunnels keep their order),
 * the T6041 crossbar on every firmware (its runtime-PM path only writes the
 * mux while selected), and firmware 27 on the T8142-layout crossbar. Selecting
 * routes the output only; its clocks follow the link.
 */
static bool dcp_t602x_tunnel_route(struct apple_dcp_typec_route *route)
{
	if (!route || !route->tunnel || !route->active_xbar)
		return false;
	if (dcp_xbar_t6041(route->active_xbar))
		return true;
	if (route->dcp->fw_compat == DCP_FIRMWARE_V_27_0)
		return dcp_xbar_t8142(route->active_xbar);
	return route->dcp->fw_compat == DCP_FIRMWARE_V_14_7 &&
		of_device_is_compatible(route->active_xbar->chip->dev.parent->of_node,
					"apple,t6020-display-crossbar");
}

/*
 * Crossbar connection up/down, looked up at runtime so appledrm does not
 * require the crossbar driver to be built.
 */
int dcp_dpxbar_link(struct mux_control *mux, bool up)
{
	typeof(&apple_dpxbar_link_up) fn;
	int ret;

	fn = up ? symbol_get(apple_dpxbar_link_up) :
		  symbol_get(apple_dpxbar_link_down);
	if (!fn)
		return -ENOENT;
	ret = fn(mux);
	if (up)
		symbol_put(apple_dpxbar_link_up);
	else
		symbol_put(apple_dpxbar_link_down);
	return ret;
}

static int dcp_dpxbar_preselect(struct mux_control *mux, int state)
{
	typeof(&apple_dpxbar_preselect) fn = symbol_get(apple_dpxbar_preselect);
	int ret;

	if (!fn)
		return -ENOENT;
	ret = fn(mux, state);
	symbol_put(apple_dpxbar_preselect);
	return ret;
}

static bool dcp_dpxbar_idle_unselected(struct mux_control *mux)
{
	typeof(&apple_dpxbar_idle_unselected) fn =
		symbol_get(apple_dpxbar_idle_unselected);
	bool idle;

	if (!fn)
		return false;
	idle = fn(mux);
	symbol_put(apple_dpxbar_idle_unselected);
	return idle;
}

/*
 * Thunderbolt DP IN, before DCP hears about the display: point the DP IN
 * output at this pipeline and wake the ATC's DP clock path. The crossbar
 * connection itself still only comes up in dcp_tunnel_crossbar_up(), but an
 * output left at its idle source (dispext0) only suits the pipeline that is
 * dispext0: any other one activates the link, gets no answer from the sink
 * and gives up with DEVICE_NOT_RESPONDING before it ever sets a link rate.
 */
static int dcp_tunnel_prepare(struct apple_dcp_typec_route *route,
			      struct mux_control *xbar)
{
	typeof(&apple_atc_dp_tunnel_open) open;
	struct apple_dcp *dcp = route->dcp;
	bool preselected = false;
	int ret;

	ret = dcp_dpxbar_preselect(xbar, route->mux_index);
	if (!ret) {
		preselected = true;
	} else if (ret != -EOPNOTSUPP && ret != -ENOENT) {
		dev_warn(dcp->dev, "DP tunnel crossbar preselect failed: %d\n", ret);
		return ret;
	}

	/* The clock call starts everything on a PHY that clocks the tunnel. */
	if (dcp_phy_clocks_tunnel(route->phy))
		return 0;
	open = symbol_get(apple_atc_dp_tunnel_open);
	if (!open)
		return 0;
	ret = open(route->phy);
	symbol_put(apple_atc_dp_tunnel_open);
	if (ret && ret != -EOPNOTSUPP) {
		dev_warn(dcp->dev, "DP tunnel PHY open failed: %d\n", ret);
		if (preselected)
			dcp_dpxbar_preselect(xbar, MUX_IDLE_DISCONNECT);
		return ret;
	}
	return 0;
}

/* DP IN adapter handshake through the thunderbolt glue; tb_lock held */
static int dcp_tunnel_dpin_locked(struct apple_dcp *dcp, bool active)
{
	lockdep_assert_held(&dcp->tb_lock);
	/* Only the binding admitted for the route DCP drives is called. */
	if (!dcp->active_typec_route ||
	    !dcp_fabric_callback_valid(dcp->active_typec_route->tunnel_generation,
				       dcp->tb_generation))
		return -ESTALE;
	if (!dcp->tb_dpin_set_active)
		return -ENODEV;
	return dcp->tb_dpin_set_active(dcp->tb_dpin_ctx, active);
}

/*
 * Thunderbolt DP IN, from DCP's DidChangeLinkConfiguration once a link rate
 * is set: bring the crossbar connection up (FIFO/PCLK/ATC enables) now that
 * the tunnel pixel clock runs, and re-assert the DP IN adapter's
 * DPTX_INACTIVE=0 afterwards. The first time this is the mux selection; after
 * a re-link only the clocks are brought back (the mux selection and the ATC
 * output enable are kept, see dcp_tunnel_crossbar_down()).
 * Runs inside a DCP apcall: only tb_lock, which nobody holds across a DCP call.
 */
static int dcp_tunnel_split_up_locked(struct apple_dcp *dcp)
{
	int ret;

	lockdep_assert_held(&dcp->tb_lock);
	if (!dcp->split.active || !dcp->split.generation || !dcp->split.xbar)
		return -ENODEV;
	if (!dcp->split.clock_ok) {
		dev_warn(dcp->dev, "tiled: no DP tunnel pixel clock, dpin1 crossbar left down\n");
		return -EIO;
	}
	if (!dcp->split.xbar_up) {
		/* never block a DCP call on the mux semaphore */
		ret = mux_control_try_select(dcp->split.xbar, dcp->split.mux_state);
		if (!ret)
			dcp->split.xbar_up = true;
		/*
		 * T6041 DP IN selection reserves and routes the mux only, so
		 * the first link up also enables the connection clocks.
		 */
		if (!ret && dcp_xbar_t6041(dcp->split.xbar))
			ret = dcp_dpxbar_link(dcp->split.xbar, true);
	} else {
		ret = dcp_dpxbar_link(dcp->split.xbar, true);
	}
	if (ret) {
		dev_warn(dcp->dev, "tiled: dpin1 crossbar up failed: %d\n", ret);
		return ret;
	}
	if (!dcp->split.set_active)
		return -ENODEV;
	return dcp->split.set_active(dcp->split.binding, true);
}

static int dcp_t8132_tunnel_route_xbar(struct apple_dcp *dcp,
				       struct apple_dcp_typec_route *route);

/*
 * A T8132 dcpext with a timed-out teardown call outstanding: link callbacks
 * now are the late ones of the released display, not this tunnel's, see
 * dcp_dptx_release_locked(). The firmware makes them before it answers the
 * call. On the M4 backend, until its compact calls are answered, and the
 * next connect waits for that; on firmware 27, while the port is held for
 * the answer, which only that answer ends (dcp_t8132_settle_locked()).
 */
static bool dcp_t8132_late_release(struct apple_dcp *dcp, const char *what)
{
	if (!READ_ONCE(dcp->t8132_release_late))
		return false;
	if (dcp_is_t8132_ext(dcp) &&
	    (!dcp->dptxep || !afk_compact_orphans_pending(dcp->dptxep)))
		return false;
	dev_dbg(dcp->dev, "firmware %s belongs to an earlier release: not acted on\n",
		what);
	return true;
}

/* As dcp_t8132_late_release(), for the DPTX link reports (dptxep.c). */
bool dcp_t8132_link_report_late(struct apple_dcp *dcp, const char *what)
{
	return dcp_t8132_ext_hw(dcp) && dcp_t8132_late_release(dcp, what);
}

/*
 * T8132: as a link (re)configuration or its end takes the crossbar link
 * down: DP IN inactive, link down, DP IN active again, so the firmware keeps
 * its AUX path while it trains again. tb_lock held.
 */
static int dcp_t8132_crossbar_down_locked(struct apple_dcp *dcp,
					  struct apple_dcp_typec_route *route,
					  const char *why)
{
	int inactive, ret, active;

	lockdep_assert_held(&dcp->tb_lock);
	inactive = dcp_tunnel_dpin_locked(dcp, false);
	ret = dcp_dpxbar_link(route->active_xbar, false);
	active = dcp_tunnel_dpin_locked(dcp, true);
	dev_dbg(dcp->dev, "%s: DP IN dpin%u inactive %d, crossbar link-down %d, DP IN active again %d\n",
		why, route->tunnel_dpin, inactive, ret, active);
	return ret ?: inactive ?: active;
}

/*
 * T8132 DidChangeLinkConfiguration. The output is routed at Activate; bring
 * its link up (clock gates, PCLK selects and enables in the route's dpxbar, its
 * ATC domain held since the selection), once the tunnel pixel clock runs, then
 * the DP IN active again.
 */
static int dcp_t8132_crossbar_up_locked(struct apple_dcp *dcp, u32 unit)
{
	struct apple_dcp_typec_route *route = dcp->active_typec_route;
	int ret;

	lockdep_assert_held(&dcp->tb_lock);
	if (unit)
		return -EOPNOTSUPP;
	if (dcp_t8132_late_release(dcp, "DidChangeLinkConfiguration"))
		return -EBUSY;
	if (!route || !route->tunnel || !route->active_xbar || route->deactivate_xbar_done)
		return -ENODEV;
	if (!dcp_fabric_callback_valid(route->tunnel_generation, dcp->tb_generation))
		return -ESTALE;
	if (!dcp->tb_clock_ok) {
		dev_warn(dcp->dev, "crossbar link-up refused: no tunnel pixel clock\n");
		return -EIO;
	}
	ret = dcp_t8132_tunnel_route_xbar(dcp, route);
	if (!ret)
		ret = dcp_dpxbar_link(route->active_xbar, true);
	if (ret) {
		dev_warn(dcp->dev, "crossbar dpin%u link-up (source %u) failed: %d\n",
			 route->tunnel_dpin, route->mux_index, ret);
		return ret;
	}
	/*
	 * The T602X-map crossbar reports no link state to wait for
	 * (apple_dpxbar_link_up() only sets its enables). As after the
	 * T8142-layout crossbar's link-up (dcp_tunnel_crossbar_up()), the
	 * DP IN is set active again 5-6 ms later: the interval the T8132
	 * tunnel has run with on both firmware backends. A shorter one has
	 * not been measured.
	 */
	usleep_range(5000, 6000);
	ret = dcp_tunnel_dpin_locked(dcp, true);
	if (ret)
		dev_warn(dcp->dev, "DP IN dpin%u not active after link-up: %d\n",
			 route->tunnel_dpin, ret);
	return ret;
}

/*
 * The T8142-layout crossbar takes the pixel clock and coding of an output
 * before its link comes up: the tunnel's own clock, DP IN n + 1. A running
 * link keeps its configuration.
 */
static int dcp_tunnel_xbar_configure(struct apple_dcp_typec_route *route)
{
	typeof(&apple_dpxbar_link_configure) configure;
	int ret;

	if (!dcp_xbar_t8142(route->active_xbar))
		return 0;
	configure = symbol_get(apple_dpxbar_link_configure);
	if (!configure)
		return -ENODEV;
	ret = configure(route->active_xbar, route->tunnel_dpin + 1,
			route->tunnel_rate == 0x81 || route->tunnel_rate == 0x82);
	symbol_put(apple_dpxbar_link_configure);
	return ret == -EBUSY ? 0 : ret;
}

int dcp_tunnel_crossbar_up(struct apple_dcp *dcp, u32 unit)
{
	struct apple_dcp_typec_route *route;
	int ret;

	guard(mutex)(&dcp->tb_lock);
	if (dcp_t8132_ext_hw(dcp))
		return dcp_t8132_crossbar_up_locked(dcp, unit);
	if (unit)
		return dcp_tunnel_split_up_locked(dcp);
	route = dcp->active_typec_route;
	if (!route || !route->tunnel || !route->active_xbar ||
	    route->deactivate_xbar_done)
		return -ENODEV;
	if (!dcp_fabric_callback_valid(route->tunnel_generation, dcp->tb_generation))
		return -ESTALE;
	if (!dcp->tb_clock_ok) {
		dev_warn(dcp->dev, "no DP tunnel pixel clock, crossbar left down\n");
		return -EIO;
	}
	if (!route->xbar_up) {
		/* never block a DCP call on the mux semaphore */
		ret = mux_control_try_select(route->active_xbar, route->mux_index);
		if (!ret)
			route->xbar_up = true;
		/*
		 * T602X, T6041 and T8142 DP IN selection reserves and routes
		 * the mux only, so the first link up also enables the
		 * connection: without this its clocks stay off until a
		 * retrain, and a mode set that keeps the trained link (5K on
		 * 26.6) never gets any video.
		 */
		if (!ret && dcp_t602x_tunnel_route(route)) {
			ret = dcp_tunnel_xbar_configure(route);
			if (!ret)
				ret = dcp_dpxbar_link(route->active_xbar, true);
		}
	} else {
		ret = dcp_tunnel_xbar_configure(route);
		if (!ret)
			ret = dcp_dpxbar_link(route->active_xbar, true);
	}
	if (ret) {
		dev_warn(dcp->dev, "DP tunnel crossbar up failed: %d\n", ret);
		return ret;
	}
	/* T8142 layout: let the connection settle before the DP IN takes it. */
	if (dcp_xbar_t8142(route->active_xbar))
		usleep_range(5000, 6000);
	return dcp_tunnel_dpin_locked(dcp, true);
}

/*
 * Thunderbolt DP IN, from DCP's WillChangeLinkConfiguration on an established
 * link: DP IN inactive, crossbar clocks down (mux selection and ATC output
 * enable kept). DP IN goes active again in dcp_tunnel_crossbar_up().
 */
int dcp_tunnel_crossbar_down(struct apple_dcp *dcp, u32 unit)
{
	struct apple_dcp_typec_route *route;
	int ret;

	guard(mutex)(&dcp->tb_lock);
	/* A T8132 dcpext has no second tile. */
	if (dcp_t8132_ext_hw(dcp) &&
	    (unit || dcp_t8132_late_release(dcp, "WillChangeLinkConfiguration")))
		return 0;
	if (unit) {
		if (!dcp->split.active || !dcp->split.xbar_up)
			return 0;
		if (dcp->split.set_active)
			dcp->split.set_active(dcp->split.binding, false);
		return dcp_dpxbar_link(dcp->split.xbar, false);
	}
	route = dcp->active_typec_route;
	if (!route || !route->tunnel || !route->xbar_up)
		return 0;
	if (!dcp_fabric_callback_valid(route->tunnel_generation, dcp->tb_generation))
		return -ESTALE;
	if (dcp_t8132_ext_hw(dcp))
		return dcp_t8132_crossbar_down_locked(dcp, route, "WillChangeLinkConfiguration");
	dcp_tunnel_dpin_locked(dcp, false);
	ret = dcp_dpxbar_link(route->active_xbar, false);
	/*
	 * T8142 layout (T6050): the DP IN goes active again at once, so its
	 * AUX path is there while DCP trains the new link configuration.
	 */
	if (dcp_xbar_t8142(route->active_xbar))
		dcp_tunnel_dpin_locked(dcp, true);
	return ret;
}

/*
 * T6030 routes a direct DP PHY output of its crossbar on select and clocks
 * it only while a link runs, as it does its DP IN outputs. From DCP's link
 * configuration calls: clocks up once a link is configured at a nonzero
 * rate, down before the rate changes and when DCP deactivates the port.
 * The output is the borrowed Type-C route's, or the fixed route's. Other
 * SoCs clock it at select. Runs inside a DCP apcall: only tb_lock.
 */
static int dcp_direct_crossbar_link_t6050(struct apple_dcp *dcp, bool up)
{
	typeof(&apple_dp_phy_link_config) get_config;
	typeof(&apple_dpxbar_link_configure) configure;
	struct mux_control *xbar;
	unsigned int pclk;
	bool uhbr;
	int ret;

	guard(mutex)(&dcp->tb_lock);
	/* A borrowed Type-C route has its own mux; xbar remains the fixed
	 * output's mux (or NULL on a Type-C-only pipeline). */
	xbar = dcp->active_typec_route ?
		dcp->active_typec_route->active_xbar : dcp->xbar;
	/*
	 * T8142's Type-C PHYs are of the T8122 generation and have no link
	 * report: they always drive PCLK1 with 8b/10b coding (as on the J704).
	 */
	if (dcp_t8142_ext(dcp)) {
		if (dcp->dptx_tunnel || !xbar)
			return 0;
		if (!up)
			return dcp_dpxbar_link(xbar, false);
		configure = symbol_get(apple_dpxbar_link_configure);
		if (!configure)
			return -ENODEV;
		ret = configure(xbar, 1, false);
		symbol_put(apple_dpxbar_link_configure);
		/* A link that is already up keeps its configuration. */
		if (ret == -EBUSY)
			return 0;
		return ret ? ret : dcp_dpxbar_link(xbar, true);
	}
	if (dcp->dptx_tunnel || !dcp->phy || !xbar)
		return 0;
	get_config = symbol_get(apple_dp_phy_link_config);
	if (!get_config)
		return dcp->fw_compat == DCP_FIRMWARE_V_27_0 ? -ENODEV : 0;
	ret = get_config(dcp->phy, &pclk, &uhbr);
	symbol_put(apple_dp_phy_link_config);
	if (ret == -EOPNOTSUPP)
		return 0;
	if (!up && ret == -ENOLINK)
		ret = 0;
	if (ret)
		return ret;
	if (!up)
		return dcp_dpxbar_link(xbar, false);
	configure = symbol_get(apple_dpxbar_link_configure);
	if (!configure)
		return -ENODEV;
	ret = configure(xbar, pclk, uhbr);
	symbol_put(apple_dpxbar_link_configure);
	return ret ? ret : dcp_dpxbar_link(xbar, true);
}

/*
 * Does this pipe's direct Type-C route end on a crossbar output that only
 * routes on select and runs its clocks with the link? The crossbar says so
 * (apple_dpxbar_clocks_on_link()). An output whose clocks were brought up
 * that way is taken down the same way.
 */
static bool dcp_typec_xbar_clocks_on_link(struct apple_dcp *dcp)
{
	typeof(&apple_dpxbar_clocks_on_link) fn;
	struct apple_dcp_typec_route *route;
	struct mux_control *xbar = NULL;
	bool ret;

	guard(mutex)(&dcp->tb_lock);
	if (dcp->direct_xbar_up)
		return true;
	route = dcp->active_typec_route;
	if (route && !route->tunnel)
		xbar = route->active_xbar ?: route->xbar;
	else if (!route && dcp->fixed_route_selected)
		xbar = dcp->fixed_xbar;
	if (!xbar)
		return false;
	fn = symbol_get(apple_dpxbar_clocks_on_link);
	if (!fn)
		return false;
	ret = fn(xbar);
	symbol_put(apple_dpxbar_clocks_on_link);
	return ret;
}

int dcp_direct_crossbar_link(struct apple_dcp *dcp, bool up)
{
	struct apple_dcp_typec_route *route;
	struct mux_control *xbar = NULL;
	bool on_link = false;
	int ret;

	/*
	 * Firmware 27 drives fixed DP PHYs through the T6050 path below, which
	 * does nothing for a Type-C route: one on a crossbar whose clocks follow
	 * the link (the M4 Air's dcpexts on 27.2) must have its output brought up
	 * with the link here, as on T6030 and the M4 26.6.2 dcpext.
	 */
	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0 && !dcp_t6041_ext_v27(dcp)) {
		on_link = dcp_typec_xbar_clocks_on_link(dcp);
		if (!on_link)
			return dcp_direct_crossbar_link_t6050(dcp, up);
	}
	/*
	 * On T6030, a T6041 firmware-27 dcpext, a T8132 dcpext and the selected
	 * native26 pipeline, selecting a crossbar output only routes it;
	 * link-up enables clocks.
	 */
	if (!on_link && !dcp_fabric_t6030_xbar() &&
	    !dcp_t6041_ext_v27(dcp) &&
	    !dcp_t8132_ext_hw(dcp) && !dcp_is_ext26(dcp))
		return 0;
	guard(mutex)(&dcp->tb_lock);
	route = dcp->active_typec_route;
	if (route && !route->tunnel && route->selected)
		xbar = route->active_xbar ?: route->xbar;
	else if (!route && dcp->fixed_route_selected)
		xbar = dcp->fixed_xbar;
	/* A deselected output went idle, and its clocks with it. */
	if (dcp->direct_xbar_up && dcp->direct_xbar_up != xbar)
		dcp->direct_xbar_up = NULL;
	if (!xbar || (!!dcp->direct_xbar_up == up && (up || !dcp_is_ext26(dcp))))
		return 0;
	ret = dcp_dpxbar_link(xbar, up);
	if (ret) {
		dev_warn(dcp->dev, "DP crossbar output %s failed: %d\n", up ? "up" : "down", ret);
		/* Only a running output can be taken down again. */
		if (up)
			return ret;
	}
	dcp->direct_xbar_up = up ? xbar : NULL;
	return ret;
}

/*
 * Thunderbolt DP IN, from DCP's SetLinkRate: start (rate != 0) or stop the
 * tunnel pixel clock. A stopped clock also takes the crossbar connection down.
 */
int dcp_tunnel_set_rate(struct apple_dcp *dcp, struct phy *phy, u32 unit,
			u32 link_rate)
{
	struct apple_dcp_typec_route *route;
	bool refused;
	int ret;

	guard(mutex)(&dcp->tb_lock);
	if (!dcp->dptx_tunnel)
		return -ENODEV;
	route = dcp->active_typec_route;
	if (!route)
		return -ENODEV;
	if (!dcp_fabric_callback_valid(route->tunnel_generation, dcp->tb_generation))
		return -ESTALE;
	/*
	 * T8132: the clock of the route's own DP IN, from its own source; no
	 * second tile. Rate 0 takes the crossbar link down first.
	 */
	if (dcp_t8132_ext_hw(dcp)) {
		if (dcp_t8132_late_release(dcp, "SetLinkRate"))
			return -EBUSY;
		if (unit || dcp->dptx_dfp_port != 1 + route->tunnel_dpin ||
		    apple_dp_tunnel_t8132_pclk(route->mux_index, route->tunnel_dpin) < 0) {
			dev_warn(dcp->dev, "SetLinkRate 0x%x on unit %u, DFP port %u, dpin%u: no clock for it\n",
				 link_rate, unit, dcp->dptx_dfp_port, route->tunnel_dpin);
			return -EOPNOTSUPP;
		}
		if (!link_rate && route->xbar_up)
			dcp_t8132_crossbar_down_locked(dcp, route, "SetLinkRate 0");
		ret = dcp_route_clock_rate(route, phy, route->tunnel_dpin, link_rate);
		dcp->tb_clock_ok = !ret && link_rate;
		if (ret)
			dev_warn(dcp->dev, "tunnel pixel clock dpin%u (source %u) rate 0x%x: %d: the display cannot show\n",
				 route->tunnel_dpin, route->mux_index, link_rate, ret);
		/*
		 * The firmware is told the rate is set, as on every path but
		 * T6030 14.7: the crossbar link then stays down, and the output
		 * reads as unusable until a nonzero rate is taken again. Its
		 * connector hears of real changes only: the M4 backend's
		 * (t8132_ext_drm.c); a firmware-27 pipe's DRM connector
		 * follows the firmware's own hotplug.
		 */
		refused = dcp_fabric_clock_refused(READ_ONCE(dcp->tb_clock_refused),
						   link_rate, ret);
		if (refused != READ_ONCE(dcp->tb_clock_refused)) {
			WRITE_ONCE(dcp->tb_clock_refused, refused);
			if (dcp_is_t8132_ext(dcp))
				t8132_ext_drm_hotplug(dcp->dev);
		}
		return ret;
	}
	if (dcp_fabric_t6030_xbar() &&
	    (unit || dcp->dptx_dfp_port != 1 + route->tunnel_dpin ||
	     apple_dp_tunnel_t6030_pclk(route->mux_index,
				      route->tunnel_dpin) < 0))
		return -EOPNOTSUPP;
	if (unit) {
		/* Each DP IN owns a reference, including on a shared clock. */
		ret = 0;
		if (!dcp->split.active || !dcp->split.generation) {
			ret = -ENODEV;
		} else {
			if (!link_rate && dcp->split.xbar_up)
				dcp_dpxbar_link(dcp->split.xbar, false);
			ret = dcp_route_clock_rate(route, phy, 1, link_rate);
			if (!ret)
				dcp->split.clock_held = !!link_rate;
		}
		dcp->split.clock_ok = !ret && link_rate;
		if (ret)
			dev_warn(dcp->dev, "tiled: dpin1 pixel clock (rate 0x%x) failed: %d\n",
				 link_rate, ret);
		return ret;
	}
	if (!link_rate && route->xbar_up)
		dcp_dpxbar_link(route->active_xbar, false);
	ret = dcp_route_clock_rate(route, phy, route->tunnel_dpin, link_rate);
	dcp->tb_clock_ok = !ret && link_rate;
	if (ret == -EOPNOTSUPP)
		dev_warn(dcp->dev, "no DP tunnel pixel clock on dpin%u: link rate 0x%x refused\n",
			 route->tunnel_dpin, link_rate);
	else if (ret)
		dev_warn(dcp->dev, "DP tunnel pixel clock (rate 0x%x) failed: %d\n",
			 link_rate, ret);
	return ret;
}

/*
 * T8132: route the DP IN's crossbar output to this dcpext before the DP IN
 * handshake: the T602X crossbar must point a DP IN at its source before the
 * firmware can do AUX, and neither T8132 source (2, 4) is the crossbar's reset
 * value. The selection holds the ATC domain and writes the mux register only
 * (dpxbar +0x30); no clock is enabled. The route's deactivation deselects it.
 */
static int dcp_t8132_tunnel_route_xbar(struct apple_dcp *dcp,
				       struct apple_dcp_typec_route *route)
{
	int ret;

	lockdep_assert_held(&dcp->tb_lock);
	if (route->xbar_up || !route->active_xbar || route->deactivate_xbar_done)
		return 0;
	/* never block a DCP call on the mux semaphore */
	ret = mux_control_try_select(route->active_xbar, route->mux_index);
	dev_dbg(dcp->dev, "crossbar dpin%u output routed to source %u: %d\n",
		route->tunnel_dpin, route->mux_index, ret);
	if (!ret)
		route->xbar_up = true;
	return ret;
}

/* Thunderbolt DP IN: DCP Activate/Deactivate */
int dcp_tunnel_dpin_activate(struct apple_dcp *dcp, u32 unit, bool active)
{
	struct apple_dcp_typec_route *route;
	bool t8132 = dcp_t8132_ext_hw(dcp);
	int ret;

	guard(mutex)(&dcp->tb_lock);
	if (!dcp->dptx_tunnel)
		return 0;
	/*
	 * A T8132 dcpext with a timed-out teardown call outstanding: this is
	 * the late answer of the released display, not of this tunnel's, see
	 * dcp_dptx_release_locked().
	 */
	if (t8132 && dcp_t8132_late_release(dcp, active ? "DPTX Activate" : "DPTX Deactivate"))
		return active ? -EBUSY : 0;
	if (unit) {
		if (!dcp->split.active || !dcp->split.generation || !dcp->split.set_active)
			return 0;
		if (active && dcp_xbar_t6041(dcp->split.xbar) &&
		    !dcp->split.xbar_up) {
			ret = mux_control_try_select(dcp->split.xbar,
						     dcp->split.mux_state);
			if (ret)
				return ret;
			dcp->split.xbar_up = true;
		}
		return dcp->split.set_active(dcp->split.binding, active);
	}
	/* Route the upstream engine before firmware begins AUX negotiation.
	 * Selecting a T602X or T8142-layout DP IN output does not enable its
	 * clocks; DidChange does that later.
	 */
	route = dcp->active_typec_route;
	if (!route || !dcp_fabric_callback_valid(route->tunnel_generation, dcp->tb_generation))
		return -ESTALE;
	if (active && dcp_t602x_tunnel_route(route)) {
		if (!route->xbar_up) {
			ret = mux_control_try_select(route->active_xbar, route->mux_index);
			if (ret)
				return ret;
			route->xbar_up = true;
		}
	}
	if (active && t8132) {
		ret = dcp_t8132_tunnel_route_xbar(dcp, route);
		if (ret)
			return ret;
	}
	ret = dcp_tunnel_dpin_locked(dcp, active);
	/*
	 * A Deactivate after the tunnel went finds its DP IN idled by the
	 * tunnel's teardown already (-ESTALE): routine on every unplug.
	 */
	if (t8132 && ret && !active && ret == -ESTALE)
		dev_dbg(dcp->dev, "DPTX Deactivate: DP IN dpin%u already idled by its tunnel's teardown\n",
			route->tunnel_dpin);
	else if (t8132 && ret)
		dev_warn(dcp->dev, "DPTX %s: DP IN dpin%u handshake failed: %d\n",
			 active ? "Activate" : "Deactivate", route->tunnel_dpin, ret);
	return ret;
}

/*
 * Thunderbolt DP tunnels: the host router's DP IN adapters sit behind the
 * crossbar's dpin0/dpin1 outputs of the port's ATC. When the Thunderbolt
 * connection manager has set up a tunnel from one of them, route a free
 * display pipeline there and tell DCP a display is attached, so it trains
 * the link (and completes DPRX) through the tunnel.
 */
static bool dcp_tb_services_ready(struct apple_dcp *dcp)
{
	/*
	 * An adopted T8132 dcpext, once its IOMFB session is up. The
	 * acquire pairs with the DPTX RemotePort publication, as below.
	 */
	if (dcp_is_t8132_ext(dcp))
		return iomfb_m4_external_ready(dcp) &&
		       (dcp->v26_6 ? iomfb_m4_ext_route_ready(dcp) :
			/* Pairs with the DPTX RemotePort publication. */
			smp_load_acquire(&dcp->dptxport[0].enabled));
	if (!dcp->external || dcp->fw_compat != DCP_FIRMWARE_V_14_7)
		return true;
	/* A native processor starts for the tunnel; the tunnel retries meanwhile. */
	if (dcp->external_native)
		return iomfb_v14_7_external_ready(dcp);
	/* Pairs with DPTX RemotePort publication before tunnel acquisition. */
	return smp_load_acquire(&dcp->dptxport[0].enabled) && ibootep_is_ready(dcp);
}

struct dcp_tb_attach_context {
	u64 generation;
	struct apple_dcp_typec_port *port;
	struct apple_dcp_typec_route **slot;
	struct apple_dcp_typec_route *best;
	struct apple_dcp_typec_route *planned;
	struct mux_control *ctl;
	unsigned int dpin;
	bool active;
	int (*set_active)(void *binding, bool active);
	void *binding;
};

/* The crossbar control feeding DP IN @dpin of @route's port to its pipeline */
static struct mux_control *
dcp_typec_tunnel_ctl(struct apple_dcp_typec_route *route, unsigned int dpin)
{
	if (dpin >= DCP_FABRIC_DPIN_MAX || (dcp_route_tunnel_clock_blocked(route) & BIT(dpin)))
		return NULL;
	if (route->dpin[dpin])
		return route->dpin[dpin];
	/* Legacy DT ABI: unnamed DPIN controls share the DP-alt chip. */
	if (route->xbar != &route->xbar->chip->mux[0] ||
	    route->xbar->chip->controllers < 3 ||
	    route->xbar->chip->controllers < 2 + dpin)
		return NULL;
	return &route->xbar->chip->mux[1 + dpin];
}

static int dcp_tb_candidate(void *data)
{
	struct dcp_tb_attach_context *ctx = data;
	struct apple_dcp_typec_port *port = ctx->port;
	struct apple_dcp_typec_route *best, *planned = NULL;
	struct mux_control *ctl;
	unsigned int dpin = ctx->dpin;
	/*
	 * The stream picks the pairing order's connector and CRTC mask. Only
	 * the dual-stream policy reads them, which fixed-CRTC machines, the
	 * ones with per-DP IN owner slots, never run (see
	 * dcp_typec_ordered_dual_stream()).
	 */
	unsigned int stream = dcp_fabric_dpin_slot(dpin);
	bool ordered;
	int ret;

	/*
	 * Until a compositor owns the display, the pairing pass decides where
	 * the stream goes, moving direct DP-alt routes out of its way, and
	 * whether it gets a pipeline at all.
	 */
	ordered = dcp_typec_keep_order();
	if (ordered)
		planned = dcp_typec_rebalance_locked(port, stream);
	ctx->planned = planned;

	/*
	 * A tunnel that comes back goes back to its last pipeline while that is held for it
	 * (DCP_TB_STICKY_MS of running time from its teardown), and waits for it to be free and
	 * ready meanwhile, rather than take another: after a deep sleep the dock's dpin0 came back
	 * first, took the pipeline of a DP-alt display on another port, and both displays came
	 * back on other connectors.
	 */
	if (!ordered && port->tb_last[stream] && time_before(jiffies, port->tb_last_until[stream])) {
		struct dcp_fabric_policy policy = {
			.dual_stream = dcp_typec_ordered_dual_stream(),
			.follow = dcp_typec_port_follows(port),
			.hybrid_first = dcp_typec_hybrid_first(),
		};
		struct apple_dcp_typec_route *last = port->tb_last[stream];
		bool connector_present = stream ? !!port->secondary_connector :
						  !!port->connector;
		struct dcp_fabric_route *chosen;

		dcp_fabric_snapshot_port(port, true);
		chosen = dcp_fabric_tunnel_candidate(&port->core, &policy, &last->core, true, dpin,
						     connector_present, &ret);
		best = dcp_fabric_real_route(chosen);
		if (best) {
			ctl = dcp_typec_tunnel_ctl(best, dpin);
			if (ctl) {
				dev_info(best->dcp->dev, "DP tunnel dpin%u back on its last pipeline\n",
					 dpin);
				ctx->best = best;
				ctx->ctl = ctl;
				return 0;
			}
		} else if (ret == -EAGAIN || ret == -EBUSY) {
			dev_dbg(last->dcp->dev, "DP tunnel dpin%u waits for its last pipeline: %d\n",
				dpin, ret);
			return -EAGAIN;
		}
		port->tb_last[stream] = NULL;
	}

	{
		struct dcp_fabric_policy policy = {
			.dual_stream = dcp_typec_ordered_dual_stream(),
			.follow = dcp_typec_port_follows(port),
			.hybrid_first = dcp_typec_hybrid_first(),
		};
		struct dcp_fabric_route *chosen;
		bool connector_present = stream ? !!port->secondary_connector :
						  !!port->connector;

		dcp_fabric_snapshot_port(port, true);
		chosen = dcp_fabric_tunnel_candidate(&port->core,
						     &policy, planned ? &planned->core : NULL,
						     ordered, dpin,
						     connector_present,
						     &ret);
		best = dcp_fabric_real_route(chosen);
		if (!best) {
			/* The tunnel retries every few seconds: debug only. */
			pr_debug("%pOF: DP tunnel dpin%u has no pipeline: %d (%s, planned %s, CRTCs %#x)\n",
				 port->connector_np, dpin, ret,
				 ordered ? "connector order" : "compositor order",
				 planned ? dev_name(planned->dcp->dev) : "none",
				 port->core.candidate_crtcs[stream]);
			return ret;
		}
	}

	ctl = dcp_typec_tunnel_ctl(best, dpin);
	if (!ctl)
		return -EOPNOTSUPP;

	ctx->best = best;
	ctx->ctl = ctl;
	return 0;
}

static int dcp_tb_activate(void *data)
{
	struct dcp_tb_attach_context *ctx = data;
	struct apple_dcp *dcp = ctx->best->dcp;

	/* Admitted before the route goes live: Activate may run before we return. */
	scoped_guard(mutex, &dcp->tb_lock) {
		dcp->tb_dpin_set_active = ctx->set_active;
		dcp->tb_dpin_ctx = ctx->binding;
		dcp->tb_generation = ctx->generation;
		ctx->best->tunnel_generation = ctx->generation;
	}
	ctx->best->tunnel_dpin = ctx->dpin;
	return dcp_typec_route_activate(ctx->best, ctx->ctl);
}

static void dcp_tb_rollback(void *data)
{
	struct dcp_tb_attach_context *ctx = data;
	struct apple_dcp *dcp = ctx->best->dcp;

	dcp_tb_events_retire(dcp);
	/* The failed attempt's binding is retired before the provider hears of it. */
	guard(mutex)(&dcp->tb_lock);
	dcp->tb_dpin_set_active = NULL;
	dcp->tb_dpin_ctx = NULL;
	dcp->tb_generation = 0;
	ctx->best->tunnel_generation = 0;
}

static void dcp_tb_claim(void *data)
{
	struct dcp_tb_attach_context *ctx = data;
	struct apple_dcp_typec_route *best = ctx->best;
	struct apple_dcp_typec_port *port = ctx->port;
	struct apple_dcp *dcp = best->dcp;
	unsigned int dpin = ctx->dpin;

	port->tb_last[dcp_fabric_dpin_slot(dpin)] = NULL;

	*ctx->slot = best;
	if (dpin == 0)
		port->tile_hint_deadline = jiffies + msecs_to_jiffies(2000);
	/* the port is in USB4 mode, not DP-alt */
	port->dp_wanted = false;

	dev_info(dcp->dev, "display routed to Thunderbolt DP tunnel dpin%u\n", dpin);

	if (dcp->fw_compat == DCP_FIRMWARE_V_14_7 && dcp->dptxep &&
	    !dcp->dptxport[0].enabled)
		dev_warn(dcp->dev, "DPTX port not announced, not opening the controller\n");

	/*
	 * The DP IN adapter may only be woken (DPTX_INACTIVE=0) while DCP
	 * drives the DPTX, i.e. from DCP's Activate call; waking it earlier
	 * hangs the machine. dptxep calls set_active back from Activate and
	 * Deactivate (set above, before the route became a tunnel).
	 */
	if (!dcp->typec_connector && !dcp->external && !dcp_is_t8132_ext(dcp))
		dev_warn(dcp->dev, "no Type-C connector for the DP tunnel\n");
	WRITE_ONCE(dcp->typec_cable_connected, true);
	port->hpd = true;
}

static bool dcp_tb_external(void *data)
{
	struct dcp_tb_attach_context *ctx = data;

	/*
	 * A T8132 dcpext connects from the Type-C reconnect work, as the manual
	 * T6030 external path does: the connect waits for the firmware's link
	 * configuration, which must not hold the fabric lock, nor the tunnel's
	 * provider, which is inside this call until it returns. The dock can
	 * replace its DP IN request meanwhile (a new cookie): a connect run here
	 * would see the firmware's Activate refused for the replaced binding,
	 * and time out waiting for a link that cannot come up. The M4 backend's
	 * dcpext also has no connector of its own.
	 */
	return ctx->best->dcp->external || dcp_t8132_ext_hw(ctx->best->dcp);
}

static bool dcp_tb_has_connector(void *data)
{
	struct dcp_tb_attach_context *ctx = data;

	return !!ctx->best->dcp->typec_connector;
}

static void dcp_tb_queue_reconnect(void *data)
{
	struct dcp_tb_attach_context *ctx = data;
	struct apple_dcp *dcp = ctx->best->dcp;

	/*
	 * A pipeline of the DRM device (a firmware-27 T8132 dcpext) starts the
	 * attachment as an inline connect would, with its connector; without
	 * one it connects nothing, as dcp_fabric_run_attach() does.
	 */
	if (!dcp->external && !dcp_is_t8132_ext(dcp)) {
		if (dcp->typec_connector)
			dcp_typec_attach_deferred(dcp);
		return;
	}
	dcp_queue_typec_reconnect(dcp, 0);
}

static void dcp_tb_connect_oob(void *data)
{
	struct dcp_tb_attach_context *ctx = data;

	dcp_dptx_connect_oob(to_platform_device(ctx->best->dcp->dev), 0);
}

static const struct dcp_fabric_attach_ops dcp_tb_attach_ops = {
	.candidate = dcp_tb_candidate,
	.activate = dcp_tb_activate,
	.rollback = dcp_tb_rollback,
	.claim = dcp_tb_claim,
	.external = dcp_tb_external,
	.has_connector = dcp_tb_has_connector,
	.queue_reconnect = dcp_tb_queue_reconnect,
	.connect_oob = dcp_tb_connect_oob,
};

/*
 * Retire @dcp's Thunderbolt binding (and @route's, if given): no DCP callback,
 * crossbar or clock change reaches it once this returns, and reconnect work
 * queued or running for its session finds that session revoked. The source
 * drains with the fabric lock dropped and the pipeline reserved by
 * tb_retiring; this tree has no tb_retiring and keeps the fabric lock across
 * the wait, as dcp_dptx_disconnect_oob() always has. Neither worker takes it.
 */
static void dcp_tb_binding_retire(struct apple_dcp *dcp,
				  struct apple_dcp_typec_route *route)
{
	lockdep_assert_held(&dcp_typec_fabric_lock);
	dcp_tb_events_retire(dcp);
	scoped_guard(mutex, &dcp->tb_lock) {
		dcp->tb_generation = 0;
		if (route)
			route->tunnel_generation = 0;
		dcp->tb_dpin_set_active = NULL;
		dcp->tb_dpin_ctx = NULL;
	}
	cancel_delayed_work_sync(&dcp->typec_reconnect_wq);
}

/*
 * tiled_split: take the second half of a tiled display (dpin1) onto DPTX
 * port 1 of the pipeline that already drives dpin0 on this port. DCP pairs
 * the two tiles itself (PAVSplitDisplay) and presents one display; on its
 * own pipeline the second tile is refused ("no single tile support").
 * Fabric lock held.
 */
static int dcp_tb_split_teardown_locked(struct apple_dcp_typec_port *port,
					bool force)
{
	struct apple_dcp *dcp = port->split_dcp;
	int ret;

	lockdep_assert_held(&dcp_typec_fabric_lock);
	if (!dcp)
		return 0;
	if (dcp->dptxport[1].enabled && dcp->dptxport[1].connected) {
		ret = dptxport_set_hpd(dcp->dptxport[1].service, false);
		if (ret && !force)
			return ret;
	}
	ret = dcp_dptx_disconnect(dcp, 1);
	if (ret && !force)
		return ret;
	scoped_guard(mutex, &dcp->tb_lock) {
		/* Retire the callback before dropping its clock reference. */
		dcp->split.active = false;
		if (dcp->split.phy &&
		    (dcp->split.ready || dcp->split.clock_held ||
		     dcp->split.clock_ok)) {
			if (dcp_phy_clocks_tunnel(dcp->split.phy)) {
				dcp_phy_tunnel_rate(dcp->split.phy, 1, 0);
			} else {
				typeof(apple_atc_dp_tunnel_rate) *stop =
					symbol_get(apple_atc_dp_tunnel_rate);

				if (stop) {
					stop(dcp->split.phy, 1, 0);
					symbol_put(apple_atc_dp_tunnel_rate);
				}
			}
		}
		if (dcp->split.xbar) {
			if (dcp->split.xbar_up)
				mux_control_deselect(dcp->split.xbar);
			else
				dcp_dpxbar_preselect(dcp->split.xbar,
						     MUX_IDLE_DISCONNECT);
			dcp_dpxbar_tunnel_select_source(dcp->split.xbar, -1);
		}
		dcp->split.xbar = NULL;
		dcp->split.phy = NULL;
		dcp->split.xbar_up = false;
		dcp->split.clock_ok = false;
		dcp->split.clock_held = false;
		dcp->split.ready = false;
		dcp->split.generation = 0;
		dcp->split.set_active = NULL;
		dcp->split.binding = NULL;
	}
	port->split_dcp = NULL;
	dev_info(dcp->dev, "tiled: dpin1 released from DPTX port 1\n");
	return 0;
}

/*
 * Feed dpin1 into DPTX port 1 of @route's pipeline, with its binding. The
 * split goes live only once the crossbar carries dpin1 there; a failure is
 * undone and returned.
 */
static int dcp_tb_split_join_locked(struct apple_dcp_typec_port *port,
				    struct apple_dcp_typec_route *route,
				    struct mux_control *xbar, u64 generation,
				    int (*set_active)(void *binding, bool active),
				    void *binding)
{
	struct apple_dcp *dcp = route->dcp;
	int ret, state = route->mux_index | 1;

	if (!xbar || port->split_dcp || dcp->split.active)
		return -EBUSY;

	lockdep_assert_held(&dcp_typec_fabric_lock);
	/* T602X points the DP IN at its pipeline before DCP probes AUX */
	ret = dcp_dpxbar_tunnel_select_source(xbar, state);
	if (ret && ret != -EOPNOTSUPP) {
		dev_warn(dcp->dev, "tiled: dpin1 source select failed: %d\n", ret);
		goto unwind;
	}
	ret = dcp_dpxbar_preselect(xbar, state);
	if (ret && ret != -EOPNOTSUPP) {
		dev_warn(dcp->dev, "tiled: dpin1 crossbar preselect failed: %d\n", ret);
		goto unwind;
	}

	scoped_guard(mutex, &dcp->tb_lock) {
		dcp->split.xbar = xbar;
		dcp->split.phy = route->phy;
		dcp->split.mux_state = state;
		dcp->split.xbar_up = false;
		dcp->split.clock_ok = false;
		dcp->split.clock_held = false;
		dcp->split.generation = generation;
		dcp->split.set_active = set_active;
		dcp->split.binding = binding;
		dcp->split.ready = false;
		dcp->split.active = true;
	}
	port->split_dcp = dcp;
	dev_info(dcp->dev,
		 "tiled: dpin1 joins dpin0 on DPTX port 1 (crossbar state %d)\n",
		 state);
	return 0;

unwind:
	dcp_dpxbar_preselect(xbar, MUX_IDLE_DISCONNECT);
	dcp_dpxbar_tunnel_select_source(xbar, -1);
	return ret;
}

/*
 * Can no pipeline that drives @port take the second half of a tiled display?
 * A tile joins DPTX port 1 of the pipeline that drives dpin0, which an
 * external display processor never does (see dcp_tb_split_locked()). That is
 * fixed when the processor probes, before its routes are registered, so it
 * holds before any of its services are up. On T6030 every Type-C pipeline is
 * an external processor. A port with no routes is not judged here.
 */
/*
 * Ports whose pipelines cannot take a tile on their second DPTX port: the
 * T6030 external processors, and firmware 27 (T6050), whose pipelines drive
 * one DP IN each, so that two monitors behind a dock get two processors.
 */
static bool dcp_typec_port_untileable(struct apple_dcp_typec_port *port)
{
	struct apple_dcp_typec_route *route;

	/* No tiles on a T8132 dcpext. */
	list_for_each_entry(route, &port->routes, port_link)
		if (!route->dcp->external &&
		    !dcp_t8132_ext_hw(route->dcp) &&
		    route->dcp->fw_compat != DCP_FIRMWARE_V_27_0)
			return false;
	return !list_empty(&port->routes);
}

/* -EOPNOTSUPP: not a tile, route dpin1 as a display of its own. */
static int dcp_tb_split_locked(struct apple_dcp_typec_port *port,
			       const struct dcp_tb_attach_context *req)
{
	struct apple_dcp_typec_route *route = port->owner;
	struct mux_control *xbar;
	struct apple_dcp *dcp;
	int ret, release;

	lockdep_assert_held(&dcp_typec_fabric_lock);
	/* A retired provider leaves only hardware ownership to retry. */
	if (port->split_dcp && !port->split_dcp->split.generation) {
		ret = dcp_tb_split_teardown_locked(port, false);
		if (ret || !req->active)
			return ret;
	}
	/* Only the live cookie and binding may repeat or end a split dpin1. */
	if (port->split_dcp) {
		dcp = port->split_dcp;
		scoped_guard(mutex, &dcp->tb_lock)
			ret = dcp_fabric_binding_request(dcp->split.generation,
							 req->generation, req->active,
							 dcp->split.set_active == req->set_active &&
							 dcp->split.binding == req->binding);
		if (ret < 0)
			return ret;
		if (req->active)
			return dcp->split.ready ? 0 : -EAGAIN;
		return dcp_tb_split_teardown_locked(port, false);
	}
	if (!req->active)
		return -EOPNOTSUPP;
	/* No tile is possible here: there is no dpin0 to wait for. */
	if (dcp_typec_port_untileable(port))
		return -EOPNOTSUPP;
	/* dpin0 first: the Thunderbolt side retries on -ENODEV */
	if (!route || !route->tunnel || route->tunnel_dpin != 0)
		return -ENODEV;
	dcp = route->dcp;
	if (dcp->external || !dcp->dptxport[1].enabled)
		return -EOPNOTSUPP;
	xbar = route->dpin[1];
	if (!xbar) {
		/* Legacy DT ABI: unnamed DPIN controls share the DP-alt chip. */
		if (route->xbar != &route->xbar->chip->mux[0] ||
		    route->xbar->chip->controllers < 3)
			return -EOPNOTSUPP;
		xbar = &route->xbar->chip->mux[2];
	}
	/*
	 * Only the second half of a tiled display goes here; two separate
	 * monitors behind a dock keep their own pipelines. DCP reports the
	 * topology for dpin0 shortly after its link comes up: wait for that,
	 * but not for ever, as a sink may never send one.
	 */
	if (!smp_load_acquire(&dcp->dptxport[0].tile_hint)) {
		if (time_before(jiffies, port->tile_hint_deadline))
			return -ENODEV;
		return -EOPNOTSUPP;
	}
	ret = dcp_tb_split_join_locked(port, route, xbar, req->generation,
				       req->set_active, req->binding);
	if (ret)
		return ret;

	ret = dcp_dptx_connect(dcp, 1);
	if (ret) {
		dev_warn(dcp->dev, "tiled: DPTX port 1 connect failed: %d\n", ret);
		/* dpin0 keeps its route and stays a single-stream display */
		release = dcp_tb_split_teardown_locked(port, false);

		if (release)
			return release;
		/* This is a failed tile setup, not an independent display. */
		return ret == -EOPNOTSUPP ? -EIO : ret;
	}
	scoped_guard(mutex, &dcp->tb_lock)
		dcp->split.ready = true;
	return 0;
}

static void dcp_tb_clear_owner_locked(struct apple_dcp_typec_port *port,
                                      struct apple_dcp_typec_route **slot)
{
	lockdep_assert_held(&dcp_typec_fabric_lock);
	*slot = NULL;
	port->hpd = dcp_typec_port_owned(port);
	/* Re-apply the next Type-C mux state in full. */
	port->applied_valid = false;
}

static int dcp_tb_release_locked(struct apple_dcp_typec_port *port,
				 unsigned int dpin)
{
	struct apple_dcp_typec_route **slot = dcp_tb_slot(port, dpin);
	struct apple_dcp *dcp;
	int ret;

	/* the second tile goes before the route it shares */
	if (dpin == 0) {
		ret = dcp_tb_split_teardown_locked(port, false);
		if (ret)
			return ret;
	}
	dcp = (*slot)->dcp;
	dcp_tb_events_retire(dcp);
	/*
	 * A refused display release keeps the route and its binding owned.
	 * port->hpd is the port's, and stays set while the other DP IN
	 * still has an owner. A T8132 dcpext releases what it connected itself:
	 * its cable, or a port left connected by a release that failed.
	 */
	if (dcp_is_t8132_ext(dcp) ?
	    READ_ONCE(dcp->typec_cable_connected) || READ_ONCE(dcp->dptxport[0].connected) :
	    port->hpd || dcp->typec_cable_connected) {
		/* A system sleep takes down the tunnel of an attached display. */
		if (READ_ONCE(dcp_fabric_sleeping))
			ret = dcp_dptx_disconnect_oob(to_platform_device(dcp->dev), 0);
		else
			ret = dcp_dptx_unplug_oob(to_platform_device(dcp->dev), 0);
		if (ret)
			return ret;
	}
	ret = dcp_typec_route_deactivate(*slot);
	if (ret) {
		/*
		 * The caller's context is going away regardless: retire the
		 * binding, the route stays owned for the next request to release.
		 */
		scoped_guard(mutex, &dcp->tb_lock) {
			dcp->dptx_tunnel = false;
			dcp->tb_dpin_set_active = NULL;
			dcp->tb_dpin_ctx = NULL;
			dcp->tb_generation = 0;
			(*slot)->tunnel_generation = 0;
		}
		return ret;
	}
	/* T6050: the stream's pipeline, held for its tunnel's return */
	if (of_machine_is_compatible("apple,t6050")) {
		port->tb_last[dcp_fabric_dpin_slot(dpin)] = *slot;
		port->tb_last_until[dcp_fabric_dpin_slot(dpin)] = jiffies + msecs_to_jiffies(DCP_TB_STICKY_MS);
	}
	dcp_tb_clear_owner_locked(port, slot);
	/*
	 * A tunnel taken down at a deep sleep's entry (a USB4 router that sleeps takes its
	 * tunnels down after user space is frozen) is a display released for the sleep, as a
	 * USB-C port's display is (dcp_fabric_sleep_release()). Its CRTC is still lit for the
	 * frozen desktop; it resumes disabled (dcp_crtc_mode_fixup()), and the display's
	 * return after the wake sets its mode again. Its next connect clears the mark.
	 */
	if (pm_suspend_target_state == PM_SUSPEND_MEM && dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
	    !READ_ONCE(dcp->sleep_v27_torn)) {
		WRITE_ONCE(dcp->sleep_v27_torn, true);
		dev_info(dcp->dev, "tunnel display released for the sleep\n");
	}
	if (dcp->hdmi_hpd && dcp->active &&
	    gpiod_get_value_cansleep(dcp->hdmi_hpd))
		dcp_dptx_connect(dcp, 0);
	dcp_typec_pipeline_freed();
	return 0;
}

static int dcp_tb_dispatch_request(void *data, const struct dcp_fabric_port *found)
{
	struct dcp_tb_attach_context *ctx = data;
	struct apple_dcp_typec_port *port =
		container_of(found, struct apple_dcp_typec_port, core);
	struct apple_dcp_typec_route **slot;
	struct apple_dcp *dcp;
	unsigned int dpin = ctx->dpin;
	int ret;

	slot = dcp_tb_slot(port, dpin);

	if (dpin == 1 && (tiled_split || port->split_dcp)) {
		ret = dcp_tb_split_locked(port, ctx);
		if (ret != -EOPNOTSUPP)
			return ret;
	}
	/* A retired binding leaves only hardware ownership to retry. */
	if (*slot && (*slot)->tunnel && (*slot)->tunnel_dpin == dpin &&
	    !(*slot)->tunnel_generation) {
		ret = dcp_tb_release_locked(port, dpin);
		if (ret || !ctx->active)
			return ret;
	}
	/*
	 * Only the live cookie and binding may repeat or end a handed stream; a
	 * mismatch is -ESTALE before anything changes.
	 */
	if (*slot && (*slot)->tunnel && (*slot)->tunnel_dpin == dpin) {
		dcp = (*slot)->dcp;
		scoped_guard(mutex, &dcp->tb_lock) {
			bool same = dcp->tb_dpin_set_active == ctx->set_active &&
				    dcp->tb_dpin_ctx == ctx->binding;

			ret = dcp_fabric_binding_request((*slot)->tunnel_generation,
							 ctx->generation, ctx->active, same);
		}
		/*
		 * The same tunnel requested again: its display, if it is not
		 * connected, may be now (dcp_typec_attach_repeated()).
		 */
		if (ret > 0 && ctx->active)
			dcp_typec_attach_repeated(dcp);
		if (ret)
			return ret > 0 ? 0 : ret;
	} else if (!ctx->active) {
		return -ESTALE;
	}

	if (!ctx->active)
		return dcp_tb_release_locked(port, dpin);

	{
		struct dcp_fabric_port state = {};

		for (unsigned int i = 0; i < ARRAY_SIZE(port->slots); i++) {
			struct apple_dcp_typec_route *owner = port->slots[i];

			if (!owner)
				continue;
			owner->core.tunnel = owner->tunnel;
			owner->core.dpin = owner->tunnel_dpin;
			state.owner[i] = &owner->core;
		}
		ret = dcp_fabric_tunnel_slot(&state, dpin,
					     dcp_typec_fixed_crtcs());
		if (ret > 0)
			return 0;
		if (ret) {
			if (ret == -EADDRINUSE)
				dev_warn((*slot)->dcp->dev,
					 "port already routed, not taking DP tunnel dpin%u\n",
					 dpin);
			return ret;
		}
	}

	ctx->port = port;
	ctx->slot = slot;
	ret = dcp_fabric_run_attach(&dcp_tb_attach_ops, ctx);
	/* A failed arriving stream releases its reserved plan to the others. */
	if (ret && ret != -ESHUTDOWN && ctx->planned)
		dcp_typec_rebalance_locked(NULL, 0);
	return ret;
}

/*
 * Failed attach and every detach return before the provider frees its
 * binding: the request's own cookie (and, for an attach, its own binding) is
 * retired. A retired route keeps its hardware ownership for the next request
 * to release (see dcp_tb_dispatch_request()).
 */
static void dcp_tb_finish_request(struct apple_dcp_typec_port *port,
				  const struct dcp_tb_attach_context *request)
{
	struct apple_dcp_typec_route *route = *dcp_tb_slot(port, request->dpin);
	struct apple_dcp *dcp;
	bool matching;

	if (request->dpin == 1 && port->split_dcp) {
		dcp = port->split_dcp;
		scoped_guard(mutex, &dcp->tb_lock) {
			if (dcp->split.generation == request->generation &&
			    (!request->active ||
			     (dcp->split.binding == request->binding &&
			      dcp->split.set_active == request->set_active))) {
				dcp->split.set_active = NULL;
				dcp->split.binding = NULL;
				dcp->split.generation = 0;
				dcp->split.ready = false;
			}
		}
	}
	if (!route || !route->tunnel)
		return;
	dcp = route->dcp;
	scoped_guard(mutex, &dcp->tb_lock)
		matching = dcp->tb_generation == request->generation &&
			   (!request->active ||
			    (dcp->tb_dpin_ctx == request->binding &&
			     dcp->tb_dpin_set_active == request->set_active));
	if (matching)
		dcp_tb_binding_retire(dcp, route);
}

static int dcp_tb_dispatch(void *data, const struct dcp_fabric_port *found)
{
	struct dcp_tb_attach_context *request = data;
	struct apple_dcp_typec_port *port =
		container_of(found, struct apple_dcp_typec_port, core);
	struct apple_dcp_typec_route *owner;
	int ret = dcp_tb_dispatch_request(data, found);

	if (ret || !request->active)
		dcp_tb_finish_request(port, request);

	/* A retired binding can still hold the slot after a failed release. */
	owner = *dcp_tb_slot(port, request->dpin);
	pr_debug("%pOF: dpin%u %s generation %llu returned %d, slot %s\n",
		 port->connector_np, request->dpin, request->active ? "attach" : "detach",
		 request->generation, ret, owner ? "occupied" : "free");
	if (owner && owner->tunnel) {
		struct apple_dcp *dcp = owner->dcp;

		dev_dbg(dcp->dev, "%pOF: dpin%u owner generation %llu connector %u\n",
			port->connector_np, owner->tunnel_dpin, owner->tunnel_generation,
			dcp->typec_connector ? dcp->typec_connector->base.base.id : 0);
	}
	return ret;
}

int apple_dcp_tb_dp_tunnel(struct device_node *connector_np, unsigned int dpin,
			   u64 generation, bool active,
			   int (*set_active)(void *binding, bool active), void *binding)
{
	struct apple_dcp_typec_port *pos;
	struct dcp_fabric_port *ports = NULL, **tail = &ports;
	struct dcp_tb_attach_context request = {
		.generation = generation,
		.dpin = dpin,
		.active = active,
		.set_active = set_active,
		.binding = binding,
	};

	if (!connector_np || dpin >= DCP_FABRIC_DPIN_MAX || !generation ||
	    (active && !set_active))
		return -EINVAL;
	guard(mutex)(&dcp_typec_fabric_lock);
	list_for_each_entry(pos, &dcp_typec_ports, link) {
		pos->core.key = (unsigned long)pos->connector_np;
		*tail = &pos->core;
		tail = &pos->core.next;
	}
	*tail = NULL;
	return dcp_fabric_run_request(ports, (unsigned long)connector_np, dpin,
				      dcp_tb_dispatch, &request);
}
EXPORT_SYMBOL_GPL(apple_dcp_tb_dp_tunnel);

enum {
	DCP_TB_EVENT_IRQ_HPD,
	DCP_TB_EVENT_HPD,
};

/*
 * A DP source learns of a sink's request through IRQ_HPD and of a sink that
 * went away or came back through the HPD level. On a tunnel, both arrive at
 * the DP IN adapter: pass them to the DPTX port as its HPD input would, so
 * that DCP services the request (and retrains a link the sink lost).
 */
void dcp_tb_event_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(work, struct apple_dcp, tb_event_work);
	struct dptx_port *dptx = &dcp->dptxport[0];
	struct apple_epic_service *service;
	struct apple_dcp_typec_route *route;
	bool irq, changed, hpd, valid;
	ktime_t now = ktime_get();
	int ret;

	/* Keep the identity check and RPC ordered before attachment retirement. */
	guard(mutex)(&dcp->tb_event_lock);
	route = dcp->tb_event_route;
	irq = test_and_clear_bit(DCP_TB_EVENT_IRQ_HPD, &dcp->tb_events);
	changed = test_and_clear_bit(DCP_TB_EVENT_HPD, &dcp->tb_events);
	hpd = dcp->tb_event_hpd;
	if ((!irq && !changed) || !route)
		return;
	scoped_guard(mutex, &dcp->tb_lock)
		valid = dcp->active_typec_route == route && route->tunnel &&
			dcp_fabric_callback_valid(route->tunnel_generation,
						  dcp->tb_event_generation) &&
			dcp->tb_generation == dcp->tb_event_generation;
	if (!valid)
		return;
	service = READ_ONCE(dptx->service);
	if (!service || !dptx_service_available(dptx) || !READ_ONCE(dptx->connected)) {
		dev_info(dcp->dev, "DP tunnel:%s%s with no connected link: not passed\n",
			 irq ? " IRQ_HPD" : "", changed ? (hpd ? " HPD high" : " HPD low") : "");
		return;
	}
	if (changed) {
		dcp->tb_hpd_count++;
		ret = dptxport_set_hpd(service, hpd);
		dev_info(dcp->dev, "DP tunnel: HPD %s (#%u) passed to the firmware: %d\n",
			 hpd ? "high" : "low", dcp->tb_hpd_count, ret);
	}
	if (irq && hpd) {
		s64 since = dcp->tb_irq_hpd_count ?
			    ktime_ms_delta(now, dcp->tb_irq_hpd_last) : -1;

		dcp->tb_irq_hpd_count++;
		dcp->tb_irq_hpd_last = now;
		/*
		 * The firmware may answer the request by dropping the sink, with
		 * the tunnel and its HPD still there. Count that as a link coming
		 * up, so that the drop gets a relink; see dcp_typec_relink().
		 */
		scoped_guard(spinlock_irqsave, &dcp->relink_lock)
			dcp_relink_link_up(&dcp->relink,
					   READ_ONCE(dcp->typec_generation), jiffies);
		ret = dptxport_sink_irq(service);
		dev_info(dcp->dev, "DP tunnel: sink IRQ_HPD (#%u, %lld ms after the last) passed to the firmware: %d\n",
			 dcp->tb_irq_hpd_count, since, ret);
	}
}

int apple_dcp_tb_dp_event(struct device_node *connector_np, unsigned int dpin,
			  u64 generation, unsigned int events, bool hpd)
{
	struct apple_dcp_typec_port *pos;
	struct apple_dcp_typec_route *attachment = NULL;
	struct apple_dcp *dcp = NULL;

	if (!connector_np || dpin >= DCP_FABRIC_DPIN_MAX || !generation)
		return -EINVAL;
	guard(mutex)(&dcp_typec_fabric_lock);
	list_for_each_entry(pos, &dcp_typec_ports, link) {
		struct apple_dcp_typec_route *route;

		if (pos->connector_np != connector_np)
			continue;
		route = *dcp_tb_slot(pos, dpin);
		if (route && route->tunnel && route->tunnel_dpin == dpin &&
		    route->tunnel_generation == generation) {
			dcp = route->dcp;
			attachment = route;
			break;
		}
	}
	if (!dcp)
		return -ESTALE;
	guard(mutex)(&dcp->tb_event_lock);
	if (dcp->tb_event_route != attachment || dcp->tb_event_generation != generation)
		dcp->tb_events = 0;
	dcp->tb_event_route = attachment;
	dcp->tb_event_generation = generation;
	if (events & APPLE_DP_TUNNEL_HPD_CHANGED) {
		WRITE_ONCE(dcp->tb_event_hpd, hpd);
		set_bit(DCP_TB_EVENT_HPD, &dcp->tb_events);
	}
	if (events & APPLE_DP_TUNNEL_IRQ_HPD) {
		if (!(events & APPLE_DP_TUNNEL_HPD_CHANGED))
			WRITE_ONCE(dcp->tb_event_hpd, true);
		set_bit(DCP_TB_EVENT_IRQ_HPD, &dcp->tb_events);
	}
	queue_work(system_dfl_wq, &dcp->tb_event_work);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_dcp_tb_dp_event);

/*
 * Direct DP-alt routes and Thunderbolt tunnels follow the CRTC selected by
 * a modeset on 12.3/13.5.  A tunnel keeps its Thunderbolt binding: only the
 * crossbar output of its DP IN changes pipeline, and the binding is revoked
 * on the pipeline it leaves before it is installed on the one it joins.
 * Firmware 14.7 and native external processors keep their existing path.
 */
struct dcp_typec_follow {
	struct apple_dcp_typec_port *port;
	struct apple_dcp_typec_route *from;
	struct apple_dcp_typec_route *to;
	struct apple_dcp_typec_route *holder;
	struct apple_dcp_typec_route *holder_back;
	enum dcp_fabric_follow action;
};

/* Catalog snapshots are allocated before either route is disturbed. */
struct dcp_typec_follow_slot {
	struct apple_dcp_typec_route *from;
	struct apple_dcp_typec_route *to;
	struct apple_dcp_typec_port *port;
	struct apple_connector *connector;
	struct dcp_display_mode *modes;
	unsigned int nr_modes;
	u64 generation;
	u64 attachment_generation;
	bool was_active;
	bool restored;
	/* a tunnel's DP IN and Thunderbolt binding, carried along */
	bool tunnel;
	unsigned int dpin;
	u64 tunnel_generation;
	int (*set_active)(void *binding, bool active);
	void *binding;
	/* tiled_split: the second tile, on DPTX port 1 of the same pipeline */
	bool split;
	u64 split_generation;
	int (*split_set_active)(void *binding, bool active);
	void *split_binding;
};

/* Record @route's second tile, if it has one, for the pipeline it joins. */
static void dcp_follow_save_split(struct apple_dcp_typec_route *route,
				  struct dcp_typec_follow_slot *slot)
{
	struct apple_dcp *dcp = route->dcp;

	if (route->port->split_dcp != dcp)
		return;
	scoped_guard(mutex, &dcp->tb_lock) {
		/* A retired second stream cannot be carried into the move. */
		if (!dcp->split.generation || !dcp->split.set_active)
			return;
		slot->split = true;
		slot->split_generation = dcp->split.generation;
		slot->split_set_active = dcp->split.set_active;
		slot->split_binding = dcp->split.binding;
	}
}

/* Can @route's pipeline take a second tile? */
static bool dcp_follow_split_fits(struct apple_dcp_typec_route *route)
{
	return dcp_typec_tunnel_ctl(route, 1) && !route->dcp->external &&
	       route->dcp->dptxport[1].enabled;
}

struct dcp_typec_follow_context {
	struct dcp_typec_follow_slot slots[2];
	struct drm_atomic_commit *state;
};

/*
 * The fabric lock, from a modeset.  A holder of it can wait for the
 * modeset locks: a display that goes sends a hotplug event, and with no
 * compositor running the fbdev client answers that with a commit.  Rather
 * than deadlock with it, a modeset gives up after a while, and is then
 * refused or left on its pipeline as if the route could not follow.
 */
#define DCP_FOLLOW_LOCK_MS	3000

/* This tree serializes Thunderbolt handoffs under the fabric lock too. */
static bool dcp_typec_follow_lock(bool handoff)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(DCP_FOLLOW_LOCK_MS);

	for (;;) {
		if (mutex_trylock(&dcp_typec_fabric_lock))
			return true;
		if (time_after(jiffies, timeout))
			return false;
		msleep(20);
	}
}

static void dcp_typec_follow_unlock(bool handoff)
{
	mutex_unlock(&dcp_typec_fabric_lock);
}

static struct apple_dcp_typec_port *
dcp_typec_port_of(struct apple_connector *connector, bool *secondary)
{
	struct apple_dcp_typec_port *port;

	list_for_each_entry(port, &dcp_typec_ports, link) {
		if (port->connector != connector &&
		    port->secondary_connector != connector)
			continue;
		*secondary = port->secondary_connector == connector;
		return port;
	}
	return NULL;
}

static struct apple_dcp_typec_route *
dcp_typec_port_route(struct apple_dcp_typec_port *port, struct apple_dcp *dcp)
{
	struct apple_dcp_typec_route *route;

	list_for_each_entry(route, &port->routes, port_link)
		if (route->dcp == dcp)
			return route;
	return NULL;
}

/*
 * Is the display of @connector off in @state, or to be shown on @back's
 * pipeline, so that its route may give @crtc's pipeline up for that one?
 */
bool dcp_typec_follow_holder_off(struct drm_atomic_commit *state,
				 struct drm_crtc *crtc,
				 struct apple_connector *connector,
				 struct apple_dcp *back)
{
	struct drm_connector_state *conn_state = NULL;
	struct drm_crtc_state *crtc_state;
	struct drm_crtc *other;

	if (connector) {
		conn_state = drm_atomic_get_new_connector_state(state, &connector->base);
	}
	/* Check reserved this holder; never inspect a later commit's live state. */
	if (!conn_state)
		return false;
	other = conn_state->crtc;
	if (!other)
		return true;
	if (other == crtc)
		return false;
	if (back->crtc && other == &back->crtc->base)
		return true;
	crtc_state = drm_atomic_get_new_crtc_state(state, other);
	return crtc_state && !crtc_state->active;
}

/* May @connector's route follow @crtc to @dcp's pipeline, and how? */
static int dcp_typec_follow_decide(struct apple_dcp *dcp, struct drm_crtc *crtc,
				   struct drm_atomic_commit *state,
				   struct apple_connector *connector,
				   struct dcp_typec_follow *follow)
{
	struct dcp_fabric_policy policy = { .dual_stream = dcp_typec_ordered_dual_stream(),
					    .hybrid_first = dcp_typec_hybrid_first() };
	struct apple_dcp_typec_route *from, *to, *holder, *back = NULL;
	struct apple_dcp_typec_port *port, *other = NULL;
	bool secondary, off = false;

	lockdep_assert_held(&dcp_typec_fabric_lock);
	memset(follow, 0, sizeof(*follow));
	follow->action = DCP_FABRIC_FOLLOW_REFUSE;
	port = dcp_typec_port_of(connector, &secondary);
	if (!port)
		return -EINVAL;
	from = secondary ? port->secondary_owner : port->owner;
	to = dcp_typec_port_route(port, dcp);
	if (from && from == to) {
		follow->action = DCP_FABRIC_FOLLOW_STAY;
		return 0;
	}
	/*
	 * Not routed (yet): nothing to follow, the modeset is checked as it
	 * stands, as when resume restores a display whose tunnel is not back.
	 */
	if (!from || !READ_ONCE(connector->connected))
		return -ENOENT;
	/* A dock's second stream has one pipeline, and the plan rules first. */
	/* A port in SAFE keeps its owner until the mux set phase completes. */
	if (secondary || port->safe_pending ||
	    !dcp_typec_follows_crtc(from->dcp) || dcp_typec_keep_order())
		return -EINVAL;
	if (from->tunnel && !(dcp_typec_owner_mask(from, connector, true) & drm_crtc_mask(crtc)))
		return -EINVAL;
	holder = dcp->active_typec_route;
	if (holder) {
		other = holder->port;
		if (holder != other->owner || other->safe_pending)
			return -EINVAL;
		if (holder->tunnel && !(dcp_typec_owner_mask(holder, other->connector, true) &
					drm_crtc_mask(&from->dcp->crtc->base)))
			return -EINVAL;
		back = dcp_typec_port_route(other, from->dcp);
		off = dcp_typec_follow_holder_off(state, crtc, other->connector,
						  from->dcp);
		/* the port's own snapshot below decides for @dcp's pipeline */
		dcp_fabric_snapshot_port(other, holder->tunnel);
	}
	dcp_fabric_snapshot_port(port, from->tunnel);
	/* Follow-only reservation; arrival allocation retains its existing policy. */
	if (to)
		to->core.pipeline->fixed_recent = dcp->hdmi_hpd && dcp->fixed_phy &&
			READ_ONCE(dcp->hdmi_edge_seen) &&
			time_before(jiffies, READ_ONCE(dcp->hdmi_edge_jiffies) +
				    msecs_to_jiffies(DCP_HDMI_HOLD_MS));
	follow->action = dcp_fabric_follow(&from->core, to ? &to->core : NULL,
					   holder ? &holder->core : NULL,
					   back ? &back->core : NULL, off, &policy);
	/* A tunnel's DP IN must reach the pipeline it is given. */
	if (follow->action == DCP_FABRIC_FOLLOW_REFUSE ||
	    (from->tunnel && !dcp_typec_tunnel_ctl(to, from->tunnel_dpin)) ||
	    (port->split_dcp == from->dcp && !dcp_follow_split_fits(to)) ||
	    (follow->action == DCP_FABRIC_FOLLOW_SWAP && holder->tunnel &&
	     !dcp_typec_tunnel_ctl(back, holder->tunnel_dpin)) ||
	    (follow->action == DCP_FABRIC_FOLLOW_SWAP &&
	     holder->port->split_dcp == holder->dcp && !dcp_follow_split_fits(back)))
		return -EINVAL;
	follow->port = port;
	follow->from = from;
	follow->to = to;
	follow->holder = holder;
	follow->holder_back = back;
	return 0;
}

static int dcp_follow_prepare(void *data, unsigned int index)
{
	struct dcp_typec_follow_context *ctx = data;
	struct dcp_typec_follow_slot *slot = &ctx->slots[index];

	slot->port = slot->from->port;
	slot->connector = slot->from->dcp->typec_connector;
	slot->tunnel = slot->from->tunnel;
	slot->dpin = slot->from->tunnel_dpin;
	if (slot->tunnel) {
		struct apple_dcp *dcp = slot->from->dcp;

		scoped_guard(mutex, &dcp->tb_lock) {
			slot->tunnel_generation = slot->from->tunnel_generation;
			slot->set_active = dcp->tb_dpin_set_active;
			slot->binding = dcp->tb_dpin_ctx;
		}
		if (!slot->tunnel_generation || !slot->set_active)
			return -ESTALE;
	}
	dcp_follow_save_split(slot->from, slot);
	{
		struct drm_crtc *crtc = &slot->from->dcp->crtc->base;
		struct drm_crtc_state *old = drm_atomic_get_old_crtc_state(ctx->state, crtc);

		slot->was_active = old && old->active;
	}
	slot->modes = dcp_modes_dup(slot->from->dcp, slot->connector,
				    &slot->nr_modes, &slot->generation);
	if (IS_ERR(slot->modes)) {
		int ret = PTR_ERR(slot->modes);

		slot->modes = NULL;
		return ret;
	}
	return 0;
}

static int dcp_follow_validate(void *data, unsigned int index)
{
	struct dcp_typec_follow_context *ctx = data;
	struct dcp_typec_follow_slot *slot = &ctx->slots[index];
	struct apple_dcp *dcp = slot->from->dcp;

	guard(mutex)(&dcp->modes_lock);
	if (dcp->modes_generation != slot->generation ||
	    !dcp_modes_for_connector(dcp, slot->connector) ||
	    dcp->active_typec_route != slot->from ||
	    READ_ONCE(slot->connector->dcp) != to_platform_device(dcp->dev))
		return -ESTALE;
	return 0;
}

static int dcp_follow_release(struct apple_dcp_typec_route *route)
{
	struct apple_dcp *dcp = route->dcp;
	bool tunnel = route->tunnel;
	int ret;

	dcp_tb_events_retire(dcp);
	/* Revoked sessions cannot touch the new route after a reconnect wait. */
	ret = dcp_dptx_park(dcp);
	if (ret)
		return ret;
	if (route->port->split_dcp == dcp) {
		ret = dcp_tb_split_teardown_locked(route->port, false);
		if (ret)
			return ret;
	}
	apple_connector_edid_set_live(dcp->typec_connector, false);
	dcp_modes_begin_attachment(dcp);
	dcp->typec_connector = NULL;
	dcp_bind_connector(dcp, dcp->fixed_connector);
	/* The binding moves on: no callback may reach it through here. */
	if (tunnel) {
		scoped_guard(mutex, &dcp->tb_lock) {
			dcp->tb_generation = 0;
			route->tunnel_generation = 0;
			dcp->tb_dpin_set_active = NULL;
			dcp->tb_dpin_ctx = NULL;
		}
	}
	scoped_guard(mutex, &dcp->hpd_mutex)
		WRITE_ONCE(dcp->typec_cable_connected, false);
	ret = dcp_typec_route_deactivate(route);
	if (route->port->owner == route)
		route->port->owner = NULL;
	return ret;
}

static int dcp_follow_detach(void *data, unsigned int index, bool destination)
{
	struct dcp_typec_follow_context *ctx = data;
	struct dcp_typec_follow_slot *slot = &ctx->slots[index];

	return dcp_follow_release(destination ? slot->to : slot->from);
}

static bool dcp_follow_owned(struct apple_dcp_typec_route *route)
{
	return route->port->owner == route && route->selected &&
	       route->dcp->active_typec_route == route;
}

static bool dcp_follow_retained(void *data, unsigned int index, bool destination)
{
	struct dcp_typec_follow_context *ctx = data;
	struct dcp_typec_follow_slot *slot = &ctx->slots[index];

	return dcp_follow_owned(destination ? slot->to : slot->from);
}

/* Route @slot's display through @route, a tunnel with its binding. */
static int dcp_follow_activate(struct apple_dcp_typec_route *route,
			       struct dcp_typec_follow_slot *slot)
{
	struct apple_dcp *dcp = route->dcp;
	struct mux_control *ctl = route->xbar;
	int ret;

	/* Reserve both stream outputs before publishing the new main route. */
	if (slot->split) {
		ret = dcp_tb_split_join_locked(slot->port, route,
					       dcp_typec_tunnel_ctl(route, 1),
					       slot->split_generation,
					       slot->split_set_active,
					       slot->split_binding);
		if (ret)
			return ret;
	}
	if (slot->tunnel) {
		ctl = dcp_typec_tunnel_ctl(route, slot->dpin);
		if (!ctl) {
			if (slot->split)
				dcp_tb_split_teardown_locked(slot->port, false);
			return -EOPNOTSUPP;
		}
		scoped_guard(mutex, &dcp->tb_lock) {
			dcp->tb_dpin_set_active = slot->set_active;
			dcp->tb_dpin_ctx = slot->binding;
			dcp->tb_generation = slot->tunnel_generation;
			route->tunnel_generation = slot->tunnel_generation;
		}
		route->tunnel_dpin = slot->dpin;
	}
	ret = dcp_typec_route_activate(route, ctl);
	if (ret) {
		if (slot->split)
			dcp_tb_split_teardown_locked(slot->port, false);
		if (slot->tunnel) {
			scoped_guard(mutex, &dcp->tb_lock) {
				dcp->tb_dpin_set_active = NULL;
				dcp->tb_dpin_ctx = NULL;
				dcp->tb_generation = 0;
				route->tunnel_generation = 0;
			}
		}
		return ret;
	}
	if (slot->split) {
		scoped_guard(mutex, &dcp->tb_lock)
			dcp->split.ready = true;
	}
	slot->port->owner = route;
	slot->port->preferred_route = route;
	return 0;
}

static int dcp_follow_attach(void *data, unsigned int index, bool restore)
{
	struct dcp_typec_follow_context *ctx = data;
	struct dcp_typec_follow_slot *slot = &ctx->slots[index];
	struct apple_dcp_typec_route *route = restore ? slot->from : slot->to;
	struct apple_dcp *dcp = route->dcp;
	int ret;

	if (restore && dcp->active_typec_route && dcp->active_typec_route != route)
		return -EBUSY;
	ret = dcp_follow_activate(route, slot);
	if (ret)
		return ret;
	slot->attachment_generation = dcp_modes_transfer_begin(dcp);
	scoped_guard(mutex, &dcp->hpd_mutex) {
		WRITE_ONCE(dcp->typec_cable_connected, true);
		dcp->typec_generation++;
		dcp->typec_follow_start = true;
		dcp->typec_follow_gen = dcp->typec_generation;
		dcp->placeholder_retried = false;
		reinit_completion(&dcp->typec_iomfb_hpd_ready);
		WRITE_ONCE(dcp->typec_crtc_off, true);
	}
	return 0;
}

static void dcp_follow_publish(void *data, unsigned int index, bool restore)
{
	struct dcp_typec_follow_context *ctx = data;
	struct dcp_typec_follow_slot *slot = &ctx->slots[index];
	struct apple_dcp *dcp = (restore ? slot->from : slot->to)->dcp;

	dcp_modes_adopt(dcp, slot->connector, slot->attachment_generation, slot->modes,
			slot->nr_modes);
	slot->modes = NULL;
	slot->restored = restore;
}

static void dcp_follow_lost(void *data, unsigned int index)
{
	struct dcp_typec_follow_context *ctx = data;
	struct apple_connector *connector = ctx->slots[index].connector;

	if (connector) {
		WRITE_ONCE(connector->connected, false);
		apple_connector_set_pipeline(connector, NULL);
		dcp_queue_hotplug(connector);
	}
}

static const struct dcp_fabric_follow_ops dcp_follow_ops = {
	.prepare = dcp_follow_prepare,
	.validate = dcp_follow_validate,
	.detach = dcp_follow_detach,
	.retained = dcp_follow_retained,
	.attach = dcp_follow_attach,
	.publish = dcp_follow_publish,
	.lost = dcp_follow_lost,
};

static int dcp_typec_follow_move(struct dcp_typec_follow *follow,
				 struct drm_atomic_commit *state)
{
	struct dcp_typec_follow_context ctx = {
		.state = state,
		.slots[0] = { .from = follow->from, .to = follow->to },
		.slots[1] = { .from = follow->holder, .to = follow->holder_back },
	};
	unsigned int count = follow->action == DCP_FABRIC_FOLLOW_SWAP ? 2 : 1;
	unsigned int i;
	int ret;

	/* Keep newly queued and already waiting sessions outside the handoff. */
	for (i = 0; i < count; i++) {
		WRITE_ONCE(ctx.slots[i].from->dcp->typec_follow_retiring, true);
		WRITE_ONCE(ctx.slots[i].to->dcp->typec_follow_retiring, true);
	}
	ret = dcp_fabric_follow_execute(&dcp_follow_ops, &ctx, count);
	if (ret)
		to_apple_atomic_state(state)->failed_routes |=
			drm_crtc_mask(&follow->from->dcp->crtc->base) |
			drm_crtc_mask(&follow->to->dcp->crtc->base);
	for (i = 0; i < count; i++) {
		WRITE_ONCE(ctx.slots[i].from->dcp->typec_follow_retiring, false);
		WRITE_ONCE(ctx.slots[i].to->dcp->typec_follow_retiring, false);
	}
	for (i = 0; i < count; i++) {
		struct dcp_typec_follow_slot *slot = &ctx.slots[i];

		if (slot->restored && slot->was_active) {
			int error = dcp_dptx_connect(slot->from->dcp, 0);

			if (error)
				dev_err(slot->from->dcp->dev,
					"restored route link could not reconnect: %d\n", error);
		}
	}
	if (!ret && count == 1) {
		struct apple_dcp *freed = ctx.slots[0].from->dcp;

		if (freed->hdmi_hpd && freed->active &&
		    gpiod_get_value_cansleep(freed->hdmi_hpd))
			dcp_dptx_connect(freed, 0);
		dcp_typec_route_waiting();
	}
	kfree(ctx.slots[0].modes);
	kfree(ctx.slots[1].modes);
	if (ret) {
		for (i = 0; i < count; i++)
			if (ctx.slots[i].connector)
				dcp_route_failure_notify(ctx.slots[i].connector);
	}
	return ret;
}

/*
 * atomic_check: may the Type-C displays @state puts on @crtc be driven by
 * its pipeline @dcp? Validate the source catalog under fabric ownership;
 * commit revalidates the route before making any destructive changes.
 */
int dcp_typec_follow_check(struct apple_dcp *dcp, struct drm_crtc *crtc,
			   struct drm_atomic_commit *state,
			   const struct drm_display_mode *mode)
{
	struct drm_connector_state *conn_state;
	struct dcp_typec_follow follow;
	struct drm_connector *conn;
	int i, ret;

	for_each_new_connector_in_state(state, conn, conn_state, i) {
		struct apple_connector *connector = to_apple_connector(conn);

		if (t8132_ext_connector(conn))
			continue;
		if (conn_state->crtc != crtc || !connector->port_encoder ||
		    READ_ONCE(connector->dcp) == to_platform_device(dcp->dev))
			continue;
		if (!state->allow_modeset)
			return -EINVAL;
		/* Include both sides in DRM dependency ordering, including off holders. */
		{
			struct drm_crtc *other;

			drm_for_each_crtc(other, crtc->dev) {
				struct drm_crtc_state *other_state;

				other_state = drm_atomic_get_crtc_state(state, other);
				if (IS_ERR(other_state))
					return PTR_ERR(other_state);
			}
		}
retry_holder:
		if (!dcp_typec_follow_lock(false))
			return -EBUSY;
		if (dcp->active_typec_route) {
			struct apple_connector *holder = dcp->active_typec_route->port->connector;

			if (holder && !drm_atomic_get_new_connector_state(state, &holder->base)) {
				struct drm_connector_state *holder_state;

				drm_connector_get(&holder->base);
				dcp_typec_follow_unlock(false);
				/* Acquire DRM state without holding either fabric mutex. */
				holder_state = drm_atomic_get_connector_state(state, &holder->base);
				drm_connector_put(&holder->base);
				if (IS_ERR(holder_state))
					return PTR_ERR(holder_state);
				goto retry_holder;
			}
		}
		ret = dcp_typec_follow_decide(dcp, crtc, state, connector, &follow);
		if (!ret && !dcp_has_mode(follow.action == DCP_FABRIC_FOLLOW_STAY ?
					 dcp : follow.from->dcp, mode))
			ret = -EINVAL;
		dcp_typec_follow_unlock(false);
		if (ret == -ENOENT)
			continue;
		if (ret) {
			dev_info_ratelimited(dcp->dev, "%s cannot follow its CRTC here\n",
					     conn->name);
			return ret;
		}
		return 0;
	}
	return dcp_has_mode(dcp, mode) ? 0 : -EINVAL;
}

static bool dcp_typec_direct_commit(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	struct drm_connector_state *conn_state;
	struct drm_connector *conn;
	int i;

	for_each_new_connector_in_state(state, conn, conn_state, i) {
		struct apple_connector *connector = to_apple_connector(conn);
		struct apple_dcp_typec_route *route;
		struct platform_device *pdev;
		struct apple_dcp *source;

		if (t8132_ext_connector(conn))
			continue;
		pdev = READ_ONCE(connector->dcp);

		if (conn_state->crtc != crtc || !connector->port_encoder || !pdev)
			continue;
		source = platform_get_drvdata(pdev);
		/* The second half of a swap still needs its handoff identity held. */
		if (pdev == to_apple_crtc(crtc)->dcp) {
			if (dcp_crtc_needs_route_start(source))
				return true;
			continue;
		}
		route = READ_ONCE(source->active_typec_route);
		if (route && dcp_typec_follows_crtc(source))
			return true;
	}
	return false;
}

static void dcp_follow_fail_commit(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_connector_state *conn_state;
	struct drm_connector *conn;
	int i;

	to_apple_atomic_state(state)->failed_routes |= drm_crtc_mask(crtc);
	for_each_new_connector_in_state(state, conn, conn_state, i) {
		struct apple_connector *connector = to_apple_connector(conn);
		struct platform_device *pdev;
		struct apple_dcp *source;

		if (t8132_ext_connector(conn))
			continue;
		pdev = READ_ONCE(connector->dcp);

		if (conn_state->crtc != crtc || !connector->port_encoder || !pdev)
			continue;
		source = platform_get_drvdata(pdev);
		if (source->crtc && dcp_typec_follows_crtc(source))
			to_apple_atomic_state(state)->failed_routes |=
				drm_crtc_mask(&source->crtc->base);
	}
}

/* Hold route identity through power-on/modeset; caller releases on every exit. */
int dcp_typec_follow_crtc(struct drm_crtc *crtc, struct drm_atomic_commit *state,
			  bool *locked)
{
	struct platform_device *pdev = to_apple_crtc(crtc)->dcp;
	struct apple_dcp *dcp = platform_get_drvdata(pdev);
	struct drm_connector_state *conn_state;
	struct dcp_typec_follow follow;
	struct drm_connector *conn;
	int i, ret;

	*locked = false;
	if (!dcp_typec_follows_crtc(dcp) || !dcp_typec_direct_commit(crtc, state))
		return 0;
	if (!dcp_typec_follow_lock(true)) {
		dcp_follow_fail_commit(crtc, state);
		return -EBUSY;
	}
	*locked = true;
	for_each_new_connector_in_state(state, conn, conn_state, i) {
		struct apple_connector *connector = to_apple_connector(conn);

		if (t8132_ext_connector(conn))
			continue;
		if (conn_state->crtc != crtc || !connector->port_encoder ||
		    READ_ONCE(connector->dcp) == pdev)
			continue;
		ret = dcp_typec_follow_decide(dcp, crtc, state, connector, &follow);
		if (!ret && follow.action != DCP_FABRIC_FOLLOW_STAY) {
			struct drm_crtc_state *new = drm_atomic_get_new_crtc_state(state, crtc);

			if (!dcp_has_mode(follow.from->dcp, dcp_crtc_phys_mode(new)))
				ret = -EINVAL;
			else
				ret = dcp_typec_follow_move(&follow, state);
		}
		if (ret && ret != -ENOENT) {
			dcp_follow_fail_commit(crtc, state);
			return ret;
		}
	}
	return 0;
}

void dcp_typec_follow_done(bool locked)
{
	if (locked)
		dcp_typec_follow_unlock(true);
}

static struct apple_dcp_typec_port *
dcp_typec_port_get(struct device_node *connector_np)
{
	struct apple_dcp_typec_port *port, *pos;

	lockdep_assert_held(&dcp_typec_fabric_lock);

	list_for_each_entry(port, &dcp_typec_ports, link) {
		if (port->connector_np == connector_np) {
			of_node_put(connector_np);
			return port;
		}
	}

	port = kzalloc_obj(*port);
	if (!port) {
		of_node_put(connector_np);
		return NULL;
	}

	INIT_LIST_HEAD(&port->routes);
	port->connector_np = connector_np;

	/*
	 * Insert in device-tree order rather than DCP probe order.  The list
	 * index becomes the DRM connector index, and userspace keys its
	 * per-monitor configuration (scale, rotation, layout) on the connector
	 * name -- so it has to mean the same physical port on every boot.
	 */
	list_for_each_entry(pos, &dcp_typec_ports, link)
		if (strcmp(of_node_full_name(connector_np),
			   of_node_full_name(pos->connector_np)) < 0)
			break;
	list_add_tail(&port->link, &pos->link);
	return port;
}

static struct apple_dcp_typec_port *dcp_typec_port_by_index(unsigned int idx)
{
	struct apple_dcp_typec_port *port;
	unsigned int i = 0;

	lockdep_assert_held(&dcp_typec_fabric_lock);

	list_for_each_entry(port, &dcp_typec_ports, link)
		if (i++ == idx)
			return port;

	return NULL;
}

unsigned int dcp_typec_nr_ports(void)
{
	struct apple_dcp_typec_port *port;
	unsigned int n = 0;

	guard(mutex)(&dcp_typec_fabric_lock);

	list_for_each_entry(port, &dcp_typec_ports, link)
		n++;

	return n;
}

struct device_node *dcp_typec_port_of_node(unsigned int idx)
{
	struct apple_dcp_typec_port *port;

	guard(mutex)(&dcp_typec_fabric_lock);

	port = dcp_typec_port_by_index(idx);

	return port ? port->connector_np : NULL;
}

bool dcp_typec_port_has_candidate(unsigned int idx, struct platform_device *pdev)
{
	struct apple_dcp_typec_port *port;
	struct apple_dcp_typec_route *route;

	guard(mutex)(&dcp_typec_fabric_lock);

	port = dcp_typec_port_by_index(idx);
	if (!port)
		return false;

	list_for_each_entry(route, &port->routes, port_link)
		if (route->dcp->dev == &pdev->dev)
			return true;

	return false;
}

/*
 * A dock can keep DP IN 1 after dropping DP IN 0. A single dedicated
 * pipeline can then drive the surviving sink, but its tunnel looks up
 * the secondary connector. Require explicit wiring for both inputs and
 * leave tiled displays on their primary connector.
 */
bool dcp_typec_port_has_alternate(unsigned int idx)
{
	struct apple_dcp_typec_route *route;
	struct apple_dcp_typec_port *port;

	guard(mutex)(&dcp_typec_fabric_lock);

	port = dcp_typec_port_by_index(idx);
	if (!port || !list_is_singular(&port->routes) || !dcp_typec_port_untileable(port))
		return false;

	route = list_first_entry(&port->routes, struct apple_dcp_typec_route, port_link);
	return !route->dcp->fixed_phy && route->dpin[0] && route->dpin[1] &&
	       dcp_typec_tunnel_ctl(route, 1);
}

/*
 * Can the route of @pdev on Type-C port @idx carry a Thunderbolt DP tunnel's
 * stream @slot (dcp_fabric_dpin_slot()): a pixel clock for one of its DP INs
 * and a crossbar control feeding that DP IN to the pipeline?
 */
bool dcp_typec_port_carries_stream(unsigned int idx, struct platform_device *pdev,
				   unsigned int slot)
{
	struct apple_dcp_typec_port *port;
	struct apple_dcp_typec_route *route;
	unsigned int dpin;

	guard(mutex)(&dcp_typec_fabric_lock);

	port = dcp_typec_port_by_index(idx);
	if (!port)
		return false;

	list_for_each_entry(route, &port->routes, port_link) {
		if (route->dcp->dev != &pdev->dev)
			continue;
		for (dpin = slot; dpin < DCP_FABRIC_DPIN_MAX; dpin += 2)
			if (dcp_typec_tunnel_ctl(route, dpin))
				return true;
	}

	return false;
}

static unsigned int dcp_typec_route_pass(const struct apple_dcp_typec_route *route)
{
	return 2 * route->connector_group + (route->core.tunnel_only ? 1 : 0);
}

/*
 * The number of passes in which the connectors are created: two (the other
 * routes', then the tunnel-only ones') per apple,connector-group, up to the
 * largest group any route has.
 */
unsigned int dcp_typec_nr_passes(void)
{
	struct apple_dcp_typec_port *port;
	struct apple_dcp_typec_route *route;
	u32 groups = 1;

	guard(mutex)(&dcp_typec_fabric_lock);

	list_for_each_entry(port, &dcp_typec_ports, link)
		list_for_each_entry(route, &port->routes, port_link)
			groups = max(groups, route->connector_group + 1);

	return 2 * groups;
}

/*
 * The pass in which the connector of @pdev's route to port @idx is created:
 * connectors come group by group (apple,connector-group), and in a group a
 * tunnel-only route's (apple,tunnel-only) after the others'. A port added to
 * a board in the next group gets the next connector names, and the existing
 * connectors keep theirs. With @pdev NULL (a port whose routes share its
 * connectors), the port's: its largest group's first pass.
 */
unsigned int dcp_typec_port_pass(unsigned int idx, struct platform_device *pdev)
{
	struct apple_dcp_typec_port *port;
	struct apple_dcp_typec_route *route;
	u32 group = 0;

	guard(mutex)(&dcp_typec_fabric_lock);

	port = dcp_typec_port_by_index(idx);
	if (!port)
		return 0;

	list_for_each_entry(route, &port->routes, port_link) {
		if (!pdev)
			group = max(group, route->connector_group);
		else if (route->dcp->dev == &pdev->dev)
			return dcp_typec_route_pass(route);
	}

	return 2 * group;
}

/*
 * Is every pipeline that can drive port @idx unusable (a failed T8122
 * dcpext, or a T8132 dcpext, whose DRM outputs are its own, see
 * t8132_ext_drm.c)? Such a port gets no connector, rather than failing the
 * DRM device of the internal panel.
 */
bool dcp_typec_port_unusable(unsigned int idx)
{
	struct apple_dcp_typec_port *port;
	struct apple_dcp_typec_route *route;

	guard(mutex)(&dcp_typec_fabric_lock);

	port = dcp_typec_port_by_index(idx);
	if (!port || list_empty(&port->routes))
		return false;

	list_for_each_entry(route, &port->routes, port_link)
		if (!READ_ONCE(route->dcp->ext_dead) && !dcp_is_t8132_ext(route->dcp))
			return false;

	return true;
}

static void dcp_typec_port_bind_connector(struct apple_dcp_typec_port *port,
					  bool secondary,
					  struct apple_connector *connector,
					  struct platform_device *pipeline)
{
	struct apple_dcp_typec_route *owner;

	lockdep_assert_held(&dcp_typec_fabric_lock);

	if (pipeline) {
		struct apple_dcp *dcp = platform_get_drvdata(pipeline);
		struct apple_dcp_typec_route *route = dcp_typec_port_route(port, dcp);

		if (WARN_ON(!route))
			return;
		route->connector = connector;
		owner = dcp_typec_port_owner_is(port, route) ? route : NULL;
	} else if (secondary) {
		port->secondary_connector = connector;
		/* A primary already adopted at bind can now see its sibling's mask. */
		if (port->owner && port->connector)
			dcp_typec_publish_owner(port->owner, port->connector, port->owner->tunnel);
		owner = port->secondary_owner;
	} else {
		port->connector = connector;
		owner = port->owner;
	}

	/*
	 * The port may already have been routed, either before DRM bound or
	 * while these connectors were being created.  Adopt that owner now,
	 * otherwise its display would be reported on the pipeline's fixed
	 * connector instead of the port it is actually plugged into.
	 */
	if (owner) {
		struct apple_dcp *dcp = owner->dcp;

		dcp_typec_publish_owner(owner, connector, owner->tunnel);

		apple_connector_set_pipeline(connector, to_platform_device(dcp->dev));
		dcp->typec_connector = connector;
		dcp_bind_connector(dcp, connector);
		if (owner->tunnel)
			dev_dbg(dcp->dev, "%pOF: dpin%u generation %llu adopted connector %u\n",
				port->connector_np, owner->tunnel_dpin, owner->tunnel_generation,
				connector->base.base.id);
		dcp->connector_type = DRM_MODE_CONNECTOR_USB;
	}
}

void dcp_typec_port_set_connector(unsigned int idx, bool secondary,
				  struct apple_connector *connector,
				  struct platform_device *pipeline)
{
	struct apple_dcp_typec_port *port;

	guard(mutex)(&dcp_typec_fabric_lock);
	port = dcp_typec_port_by_index(idx);
	if (port)
		dcp_typec_port_bind_connector(port, secondary, connector, pipeline);
}

static void dcp_typec_route_unregister(void *data)
{
	struct apple_dcp_typec_route *route = data;
	struct apple_dcp_typec_port *port = route->port;

	typec_mux_unregister(route->typec_mux);

	guard(mutex)(&dcp_typec_fabric_lock);
	if (port->preferred_route == route)
		port->preferred_route = NULL;
	if (port->tb_last[0] == route)
		port->tb_last[0] = NULL;
	if (port->tb_last[1] == route)
		port->tb_last[1] = NULL;
	if (port->split_dcp == route->dcp)
		dcp_tb_split_teardown_locked(port, true);
	for (unsigned int i = 0; i < ARRAY_SIZE(port->slots); i++) {
		struct apple_dcp *dcp = route->dcp;

		if (port->slots[i] != route)
			continue;
		if (route->tunnel)
			dcp_tb_binding_retire(dcp, route);
		if (port->hpd || dcp->typec_cable_connected)
			dcp_dptx_disconnect_oob(to_platform_device(dcp->dev), 0);
		/* The primary stream's going drops the port's HPD, as before. */
		if (!i)
			port->hpd = false;
		if (dcp_typec_route_deactivate(route) && dcp_is_retained_external(dcp))
			return;
		port->slots[i] = NULL;
	}
	port->hpd = dcp_typec_port_owned(port);
	list_del(&route->port_link);
	dcp_typec_account_route(route, -1);
	if (list_empty(&port->routes)) {
		list_del(&port->link);
		of_node_put(port->connector_np);
		kfree(port);
	}
}

static unsigned int dcp_typec_route_endpoints(struct device_node *connector_np)
{
	struct device_node *port __free(device_node) =
		apple_dp_tunnel_routes_port(connector_np);
	unsigned int count = 0;

	if (!port)
		return 0;
	for_each_of_graph_port_endpoint(port, endpoint)
		count++;
	return count;
}

/* Look up capability controls without selecting or changing any mux. */
static int dcp_typec_route_wiring(struct apple_dcp_typec_route *route,
				  struct device_node *connector_np, unsigned int index)
{
	struct device *dev = route->dcp->dev;
	struct mux_control *legacy = NULL;
	enum dcp_fabric_wiring wiring;
	char name[24];
	unsigned int i;
	bool named[DCP_FABRIC_DPIN_MAX];

	/* DP IN 0/1 decide the stream wiring; DP IN 2/3 only add outputs. */
	for (i = 0; i < DCP_FABRIC_DPIN_MAX; i++) {
		snprintf(name, sizeof(name), "typec%u-dpin%u", index, i);
		named[i] = of_property_match_string(dev->of_node, "mux-control-names", name) >= 0;
		if (!named[i])
			continue;
		route->dpin[i] = devm_mux_control_get(dev, name);
		if (IS_ERR(route->dpin[i]))
			return PTR_ERR(route->dpin[i]);
		if (route->xbar != &route->xbar->chip->mux[0] ||
		    route->xbar->chip->controllers < 3 ||
		    route->xbar->chip->controllers < 2 + i ||
		    route->dpin[i] != &route->xbar->chip->mux[1 + i])
			return -EINVAL;
	}
	if ((named[2] || named[3]) && !(named[0] && named[1]))
		return -EINVAL;
	if (!named[0] && !named[1]) {
		snprintf(name, sizeof(name), "typec%u-usb4", index);
		if (of_property_match_string(dev->of_node, "mux-control-names", name) >= 0) {
			legacy = devm_mux_control_get(dev, name);
			if (IS_ERR(legacy))
				return PTR_ERR(legacy);
			if (route->xbar != &route->xbar->chip->mux[0] ||
			    route->xbar->chip->controllers < 3 ||
			    legacy != &route->xbar->chip->mux[1])
				return -EINVAL;
		}
	}
	if (!named[0] && !named[1] && !legacy &&
	    apple_dp_tunnel_t6030_legacy_mux(dev->of_node, index)) {
		if (route->xbar != &route->xbar->chip->mux[0] ||
		    route->xbar->chip->controllers < 3)
			return -EINVAL;
		legacy = &route->xbar->chip->mux[1];
	}
	wiring = dcp_fabric_wiring(named[0], named[1], !!legacy,
				   dcp_typec_route_endpoints(connector_np));
	if (wiring == DCP_FABRIC_INVALID_WIRING)
		return -EINVAL;
	route->dual_stream = wiring != DCP_FABRIC_SINGLE_STREAM;
	if (wiring == DCP_FABRIC_DUAL_LEGACY) {
		/* Old j414/j416 ESP DTBs name cell 1 but never name cell 2. */
		route->dpin[0] = legacy;
		route->dpin[1] = &route->xbar->chip->mux[2];
		dev_warn_once(dev, "implicit DPIN wiring; update the device tree\n");
	}
	return 0;
}

struct dcp_route_probe_context {
	struct apple_dcp *dcp;
	struct device_node *routes;
};

/*
 * Is the provider that @dev's @names entry @name points to in @list available?
 * A disabled one never registers, so looking it up would defer for ever. A
 * missing or malformed entry counts as available: the lookup reports it.
 */
static bool dcp_typec_route_supplier_available(struct device *dev, const char *list,
					       const char *cells, const char *names,
					       const char *name)
{
	struct of_phandle_args args;
	bool available;
	int index;

	index = of_property_match_string(dev->of_node, names, name);
	if (index < 0 || of_parse_phandle_with_args(dev->of_node, list, cells, index, &args))
		return true;
	available = of_device_is_available(args.np);
	of_node_put(args.np);
	return available;
}

/*
 * Disables @route, or every available route under @routes if @route is NULL,
 * in the device tree, in one changeset, for good. A connector passes over
 * unavailable routes when it looks for its display routes, so the port no
 * longer waits for them. Returns the applied changeset, NULL if nothing was
 * available, or an ERR_PTR. The caller must destroy and free the changeset;
 * destroying it does not revert the changes or free the live properties.
 */
static struct of_changeset *dcp_typec_routes_disable_nodes(struct device *dev,
							   struct device_node *routes,
							   struct device_node *route)
{
	struct of_changeset *cs;
	struct device_node *np;
	int ret = 0;

	if (route ? !of_device_is_available(route) : !dcp_typec_routes_available(routes))
		return NULL;

	cs = kzalloc_obj(*cs);
	if (!cs)
		return ERR_PTR(-ENOMEM);
	of_changeset_init(cs);
	if (route) {
		ret = of_changeset_update_prop_string(cs, route, "status", "disabled");
	} else {
		for_each_available_child_of_node(routes, np) {
			ret = of_changeset_update_prop_string(cs, np, "status", "disabled");
			if (ret) {
				of_node_put(np);
				break;
			}
		}
	}
	if (!ret)
		ret = of_changeset_apply(cs);
	if (ret) {
		if (route)
			dev_err(dev, "%pOF: could not disable the route: %d\n", route, ret);
		else
			dev_err(dev, "could not disable the Type-C display routes: %d\n", ret);
		of_changeset_destroy(cs);
		kfree(cs);
		return ERR_PTR(ret);
	}
	return cs;
}

static void dcp_typec_routes_disable_free(struct of_changeset *cs)
{
	if (IS_ERR_OR_NULL(cs))
		return;
	of_changeset_destroy(cs);
	kfree(cs);
}

/*
 * Which of @dev's suppliers for its Type-C route @name ("typecN") has a
 * disabled node: "DP PHY", "display crossbar", or NULL if neither. Such a
 * route is left out, here and in a failsafe dcpext's supplier preflight.
 */
const char *dcp_typec_route_supplier_disabled(struct device *dev, const char *name)
{
	if (!dcp_typec_route_supplier_available(dev, "phys", "#phy-cells", "phy-names", name))
		return "DP PHY";
	if (!dcp_typec_route_supplier_available(dev, "mux-controls", "#mux-control-cells",
						"mux-control-names", name))
		return "display crossbar";
	return NULL;
}

/*
 * A route whose PHY or crossbar node is disabled is skipped and disabled in
 * turn, so that one port's disabled PHY costs only that port's displays, not
 * every route of the processor. Returns NULL if the route is not skipped,
 * else the changeset that disabled it, or an ERR_PTR if that failed.
 */
static struct of_changeset *dcp_typec_route_skip(struct device *dev,
						 struct device_node *route_np,
						 const char *name)
{
	const char *what = dcp_typec_route_supplier_disabled(dev, name);
	struct of_changeset *cs;

	if (!what)
		return NULL;
	dev_warn(dev, "%pOF: its %s is disabled, route skipped\n", route_np, what);
	cs = dcp_typec_routes_disable_nodes(dev, NULL, route_np);
	/* A concurrent refusal may already have disabled it; still skip it. */
	return cs ?: ERR_PTR(-ENODEV);
}

static int dcp_register_typec_routes_present(void *data)
{
	struct dcp_route_probe_context *ctx = data;
	struct apple_dcp *dcp = ctx->dcp;
	struct device_node *routes = ctx->routes;
	struct device *dev = dcp->dev;
	u32 route_index;
	int ret;

	for_each_available_child_of_node_scoped(routes, route_np) {
		struct of_changeset *cs;
		struct apple_dcp_typec_route *route;
		struct device_node *endpoint __free(device_node) = NULL;
		struct device_node *connector_np;
		struct typec_mux_desc desc = {};
		const char *name, *mux_name;

		if (dcp->nr_typec_routes == DCP_MAX_TYPEC_ROUTES)
			return dev_err_probe(dev, -E2BIG, "Too many Type-C display routes\n");

		ret = of_property_read_u32(route_np, "reg", &route_index);
		if (ret)
			return dev_err_probe(dev, ret, "%pOF: missing route index\n", route_np);
		if (route_index >= DCP_MAX_TYPEC_ROUTES)
			return dev_err_probe(dev, -EINVAL, "%pOF: invalid route index %u\n",
					     route_np, route_index);

		name = devm_kasprintf(dev, GFP_KERNEL, "typec%u", route_index);
		if (!name)
			return -ENOMEM;

		/*
		 * The DT lookups above are per-DCP, but the typec_mux class is
		 * global. Several DCPs can offer a route to the same Type-C port,
		 * so the registered mux needs a name unique across all of them.
		 */
		mux_name = devm_kasprintf(dev, GFP_KERNEL, "%s-typec%u",
					  dev_name(dev), route_index);
		if (!mux_name)
			return -ENOMEM;

		/* Skipped even if disabling it failed (logged): it cannot register */
		cs = dcp_typec_route_skip(dev, route_np, name);
		if (cs) {
			dcp_typec_routes_disable_free(cs);
			continue;
		}

		route = &dcp->typec_routes[dcp->nr_typec_routes];
		route->dcp = dcp;
		INIT_LIST_HEAD(&route->port_link);
		route->phy = devm_phy_get(dev, name);
		if (IS_ERR(route->phy))
			return dev_err_probe(dev, PTR_ERR(route->phy),
					     "%pOF: failed to get DP PHY\n", route_np);

		/* A failure fails the probe, and devres puts the PHY */
		route->xbar = devm_mux_control_get(dev, name);
		if (IS_ERR(route->xbar))
			return dev_err_probe(dev, PTR_ERR(route->xbar),
					     "%pOF: failed to get display crossbar\n", route_np);

		ret = of_property_read_u32_index(dev->of_node, "apple,typec-mux-indices",
						 route_index, &route->mux_index);
		if (ret)
			return dev_err_probe(dev, ret, "%pOF: missing crossbar state\n",
					     route_np);

		/* A route for USB4 DP tunnels only is never given a DP-alt stream. */
		route->core.tunnel_only =
			of_property_read_bool(route_np, "apple,tunnel-only");
		ret = of_property_read_u32(route_np, "apple,connector-group",
					   &route->connector_group);
		if (ret == -EINVAL)
			route->connector_group = 0;
		else if (ret)
			return dev_err_probe(dev, ret, "%pOF: invalid connector group\n", route_np);
		if (route->connector_group >= DCP_TYPEC_CONNECTOR_GROUPS)
			return dev_err_probe(dev, -EINVAL, "%pOF: invalid connector group %u\n",
					     route_np, route->connector_group);

		ret = of_property_read_u32_index(dev->of_node, "apple,typec-dptx-phys",
						 route_index, &route->dptx_phy);
		if (ret)
			return dev_err_probe(dev, ret, "%pOF: missing DPTX PHY index\n",
					     route_np);

		endpoint = of_graph_get_next_endpoint(route_np, NULL);
		if (!endpoint)
			return dev_err_probe(dev, -EINVAL,
					     "%pOF: missing Type-C graph endpoint\n",
					     route_np);
		connector_np = of_graph_get_remote_port_parent(endpoint);
		if (!connector_np)
			return dev_err_probe(dev, -EINVAL,
					     "%pOF: missing Type-C connector\n",
					     route_np);

		ret = dcp_typec_route_wiring(route, connector_np, route_index);
		if (ret) {
			of_node_put(connector_np);
			return dev_err_probe(dev, ret, "%pOF: invalid DPIN wiring\n", route_np);
		}

		mutex_lock(&dcp_typec_fabric_lock);
		route->port = dcp_typec_port_get(connector_np);
		if (route->port) {
			list_add_tail(&route->port_link, &route->port->routes);
			dcp_typec_account_route(route, 1);
		}
		mutex_unlock(&dcp_typec_fabric_lock);
		if (!route->port)
			return -ENOMEM;

		desc.fwnode = of_fwnode_handle(route_np);
		desc.set = dcp_typec_route_set;
		desc.prepare = dcp_typec_route_prepare;
		desc.finish = dcp_typec_route_finish;
		desc.commit = dcp_typec_route_commit;
		desc.name = mux_name;
		desc.drvdata = route;
		route->typec_mux = typec_mux_register(dev, &desc);
		if (IS_ERR(route->typec_mux)) {
			mutex_lock(&dcp_typec_fabric_lock);
			list_del(&route->port_link);
			dcp_typec_account_route(route, -1);
			if (list_empty(&route->port->routes)) {
				list_del(&route->port->link);
				of_node_put(route->port->connector_np);
				kfree(route->port);
			}
			mutex_unlock(&dcp_typec_fabric_lock);
			return dev_err_probe(dev, PTR_ERR(route->typec_mux),
					     "%pOF: failed to register Type-C route\n", route_np);
		}

		ret = devm_add_action_or_reset(dev, dcp_typec_route_unregister, route);
		if (ret)
			return ret;

		if (!dcp->phy)
			dcp->phy = route->phy;
		dcp->nr_typec_routes++;
	}

	if (!dcp->nr_typec_routes) {
		dev_info(dev, "no usable Type-C display routes\n");
		return 0;
	}

	dcp->phy_managed_by_typec = true;
	return 0;
}

/*
 * Disables every Type-C route of @dcp in the device tree, for good. A
 * connector passes over unavailable routes when it looks for its display
 * routes, so its port no longer waits for this processor.
 */
void dcp_typec_routes_disable(struct apple_dcp *dcp)
{
	dcp_typec_routes_disable_dev(dcp->dev);
}

/* As dcp_typec_routes_disable(), for a device whose probe failed. */
void dcp_typec_routes_disable_dev(struct device *dev)
{
	struct device_node *routes __free(device_node) =
		of_get_child_by_name(dev->of_node, "typec-routes");

	if (routes)
		dcp_typec_routes_disable_free(dcp_typec_routes_disable_nodes(dev, routes, NULL));
}

int dcp_register_typec_routes(struct apple_dcp *dcp)
{
	struct device_node *routes __free(device_node) =
		of_get_child_by_name(dcp->dev->of_node, "typec-routes");
	struct dcp_route_probe_context ctx = { .dcp = dcp, .routes = routes };
	bool has_routes = dcp_typec_routes_available(routes);

	if (routes && !has_routes)
		dev_info(dcp->dev, "no usable Type-C display routes\n");

	return dcp_fabric_run_probe(has_routes, dcp_register_typec_routes_present, &ctx);
}

/*
 * A DCP whose firmware runs through a sleep keeps driving the DP PHY of its
 * output, so the PHY's power domain has to stay up with the DCP's own: cut at
 * noirq under the running firmware, it resets the SoC (J473, firmware 27.2).
 * Put the PHY devices in use on the wakeup path, as the DCP itself is.
 */
static void dcp_phy_set_wakeup_path(struct phy *phy)
{
	if (!IS_ERR_OR_NULL(phy) && phy->dev.parent)
		device_set_wakeup_path(phy->dev.parent);
}

void dcp_sleep_hold_phys(struct apple_dcp *dcp)
{
	struct apple_dcp_typec_route *route;

	guard(mutex)(&dcp_typec_fabric_lock);
	route = dcp->active_typec_route;
	dcp_phy_set_wakeup_path(dcp->phy);
	if (route)
		dcp_phy_set_wakeup_path(route->phy);
}

/*
 * A sleep that reaches its commit powers the crossbar off. Take the output of a direct
 * route down while it still has power, as a released display's is, and select it again
 * after the wake. The route stays, and with it the display on the port.
 */
void dcp_typec_route_park(struct apple_dcp *dcp)
{
	struct apple_dcp_typec_route *route;
	int ret;

	guard(mutex)(&dcp_typec_fabric_lock);
	route = dcp->active_typec_route;
	if (!route || route->tunnel || !route->selected)
		return;
	guard(mutex)(&dcp->tb_lock);
	if (route->deactivate_xbar_done || route->sleep_parked)
		return;
	/* Deselect always unlocks. */
	ret = mux_control_deselect(route->active_xbar ?: route->xbar);
	route->sleep_parked = true;
	dev_dbg(dcp->dev, "display route parked for the sleep: crossbar output down: %d\n", ret);
}

void dcp_typec_route_unpark(struct apple_dcp *dcp)
{
	struct apple_dcp_typec_route *route;
	int ret;

	guard(mutex)(&dcp_typec_fabric_lock);
	route = dcp->active_typec_route;
	if (!route)
		return;
	guard(mutex)(&dcp->tb_lock);
	if (!route->sleep_parked)
		return;
	route->sleep_parked = false;
	ret = mux_control_try_select(route->active_xbar ?: route->xbar, route->mux_index);
	if (ret) {
		/* Nothing is held, so the route's release has nothing to give back. */
		route->deactivate_xbar_done = true;
		dev_err(dcp->dev, "display route not back after the sleep: crossbar output: %d\n",
			ret);
		return;
	}
	dev_dbg(dcp->dev, "display route back after the sleep: crossbar output up\n");
}

/*
 * A firmware sleep that takes a pipeline's power: its directly attached display is released
 * as an unplugged one is (the display and its link, HPD toward the firmware, the DP PHY and
 * the crossbar output) and the port is held unrouted. The port controller applies the port's
 * state again after the wake, and the display comes back as a newly plugged one, on the
 * pipeline it had if that is free. A tunnelled display is not released here.
 *
 * Returns 1 if a display was released, 0 if the pipeline drove none, or an error with the
 * port not held. @ms: how long the display's release and the port's took.
 */
int dcp_fabric_sleep_release(struct apple_dcp *dcp, s64 ms[2])
{
	struct apple_dcp_typec_route *route;
	struct apple_dcp_typec_port *port;
	ktime_t start;
	int ret;

	ms[0] = ms[1] = 0;
	guard(mutex)(&dcp_typec_fabric_lock);
	route = dcp->active_typec_route;
	if (!route)
		return 0;
	port = route->port;
	/*
	 * A USB4 router that sleeps in place has its DP IN's display torn down
	 * at its entry (the DPTX port disconnected, the tunnel clock stopped),
	 * but the tunnel route stays owned. Release it as a DP IN detach does;
	 * the router hands the display back once the sleep is over.
	 */
	if (route->tunnel) {
		unsigned int dpin = route->tunnel_dpin;
		struct apple_dcp_typec_route **slot;

		if (READ_ONCE(dcp->dptxport[0].connected) || port->split_dcp ||
		    dpin >= DCP_FABRIC_DPIN_MAX)
			return -EBUSY;
		slot = dcp_tb_slot(port, dpin);
		if (*slot != route)
			return -EBUSY;
		/*
		 * The suspend's CRTC power-off releases the link but keeps the
		 * display attached (dcp_poweroff()): the cable stays connected
		 * and would refuse the sleep. Drop the attachment as a DP IN
		 * detach does during a system sleep (dcp_tb_release_locked()),
		 * while the route still makes this a Type-C output.
		 */
		if (READ_ONCE(dcp->typec_cable_connected)) {
			start = ktime_get();
			ret = dcp_dptx_disconnect_oob(to_platform_device(dcp->dev), 0);
			ms[0] = ktime_ms_delta(ktime_get(), start);
			if (ret)
				return ret;
		}
		dcp_tb_binding_retire(dcp, route);
		start = ktime_get();
		ret = dcp_typec_route_deactivate(route);
		ms[1] = ktime_ms_delta(ktime_get(), start);
		if (!ret)
			dcp_tb_clear_owner_locked(port, slot);
		return ret ?: 1;
	}
	if (port->owner != route || port->secondary_owner || port->split_dcp)
		return -EBUSY;
	if (port->safe_pending)
		return -EAGAIN;
	/* From here no port state routes it again before the wake. */
	port->sleep_held = true;
	start = ktime_get();
	if (port->hpd || READ_ONCE(dcp->typec_cable_connected) ||
	    (dcp->typec_connector && READ_ONCE(dcp->typec_connector->connected))) {
		ret = dcp_dptx_disconnect_oob(to_platform_device(dcp->dev), 0);
		ms[0] = ktime_ms_delta(ktime_get(), start);
		if (ret)
			goto unhold;
	}
	start = ktime_get();
	ret = dcp_typec_route_deactivate(route);
	ms[1] = ktime_ms_delta(ktime_get(), start);
	if (ret)
		goto unhold;
	port->preferred_route = route;
	port->owner = NULL;
	port->hpd = false;
	port->dp_wanted = false;
	port->dp_hpd = false;
	port->busy_noted = false;
	port->applied_valid = false;
	return 1;
unhold:
	port->sleep_held = false;
	port->applied_valid = false;
	return ret;
}

/*
 * A firmware sleep that takes the pipeline's power, with a display on the fixed HDMI output:
 * released as a USB-C port's display is (the display and its audio, the link, HPD toward the
 * firmware); the output's PHY and crossbar go down in their own suspend. The HDMI HPD stays
 * high while the display is attached, so no edge connects it again: the sleep's end does
 * (dcp_v27_hdmi_replug()).
 *
 * Returns 1 if a display was released, 0 if the output drove none, or an error (the
 * firmware refused the HPD low; the port is released and marked all the same).
 */
int dcp_fabric_hdmi_sleep_release(struct apple_dcp *dcp, s64 ms[2])
{
	ktime_t start;
	int ret;

	ms[0] = 0;
	ms[1] = 0;
	guard(mutex)(&dcp_typec_fabric_lock);
	if (!dcp->fixed_phy || !dcp->hdmi_hpd || dcp->active_typec_route ||
	    !READ_ONCE(dcp->dptxport[0].connected))
		return 0;
	start = ktime_get();
	ret = dcp_dptx_disconnect_oob(to_platform_device(dcp->dev), 0);
	/*
	 * The desktop was told of the unplug before the firmware's HPD low, which
	 * it can refuse, leaving the port connected. Its connect, which alone
	 * announces the display again, skips a connected port: the port is
	 * released all the same, as after a HPD low, and the output marked, so
	 * that the sleep's refusal connects the still attached display again
	 * from the HPD level.
	 */
	if (ret && READ_ONCE(dcp->dptxport[0].connected)) {
		int err = dcp_dptx_disconnect(dcp, 0);

		if (err)
			dev_warn(dcp->dev, "HDMI port not released after a refused HPD low: %d\n",
				 err);
	}
	ms[0] = ktime_ms_delta(ktime_get(), start);
	WRITE_ONCE(dcp->sleep_v27_hdmi, true);
	return ret ?: 1;
}

/*
 * A display released for a sleep did not return after the wake although its port was routed
 * again: the route is given up as at the sleep, so that the pipeline is an idle one at the
 * next sleep, and the port is held. The next wake applies the port's state anew, as does a
 * cable plugged in after this one has left.
 *
 * Returns 1 if a route was given up, 0 if there was none, or an error.
 */
int dcp_fabric_sleep_withdraw(struct apple_dcp *dcp, s64 ms[2])
{
	unsigned int i;
	int ret;

	ret = dcp_fabric_sleep_release(dcp, ms);
	if (ret <= 0)
		return ret;
	guard(mutex)(&dcp_typec_fabric_lock);
	for (i = 0; i < dcp->nr_typec_routes; i++) {
		struct apple_dcp_typec_port *port = dcp->typec_routes[i].port;

		if (port && port->sleep_held && port->preferred_route &&
		    port->preferred_route->dcp == dcp)
			port->sleep_withdrawn = true;
	}
	return ret;
}

/* The wake, or a refused sleep: the ports @dcp can drive take their state again. */
void dcp_fabric_sleep_done(struct apple_dcp *dcp)
{
	unsigned int i;

	guard(mutex)(&dcp_typec_fabric_lock);
	for (i = 0; i < dcp->nr_typec_routes; i++) {
		struct apple_dcp_typec_port *port = dcp->typec_routes[i].port;

		if (!port || !port->sleep_held)
			continue;
		/* Another pipeline of the port may still be on its way down or up. */
		if (port->preferred_route && port->preferred_route->dcp != dcp)
			continue;
		port->sleep_held = false;
		port->sleep_withdrawn = false;
		port->applied_valid = false;
	}
}

/*
 * A hybrid let go while its HDMI port was empty was parked on a Type-C PHY
 * (see dcp_typec_route_deactivate()).  Point it at the HDMI output again
 * before connecting a display that has arrived there.
 */
static void dcp_fixed_restore_phy(void *ctx)
{
	struct apple_dcp *dcp = ctx;

	dcp->phy = dcp->fixed_phy;
	dcp->dptx_phy = dcp->fixed_dptx_phy;
}

static int dcp_fixed_select_mux(void *ctx)
{
	struct apple_dcp *dcp = ctx;
	int ret = mux_control_select(dcp->fixed_xbar, dcp->fixed_mux_index);

	if (!ret) {
		dcp->fixed_route_selected = true;
		if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
			WRITE_ONCE(dcp->xbar, dcp->fixed_xbar);
	}
	return ret;
}

static const struct dcp_fabric_fixed_ops dcp_fixed_ops = {
	.restore_phy = dcp_fixed_restore_phy,
	.select_mux = dcp_fixed_select_mux,
};

static int dcp_fixed_output_select(struct apple_dcp *dcp)
{
	lockdep_assert_held(&dcp_typec_fabric_lock);
	return dcp_fabric_run_fixed(!!dcp->fixed_phy, !!dcp->active_typec_route,
				    dcp->fixed_xbar && !dcp->fixed_route_selected,
				    &dcp_fixed_ops, dcp);
}

void dcp_dp2hdmi_record_edge(struct apple_dcp *dcp)
{
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
		return;

	WRITE_ONCE(dcp->hdmi_edge_jiffies, jiffies);
	WRITE_ONCE(dcp->hdmi_edge_seen, true);
	dcp_hdmi_edge(dcp);
}

/*
 * Any HDMI HPD edge: a display is there or just was.  Start the hold at the
 * edge itself, before a borrower can take the fabric lock ahead of the
 * thread.  Short IRQ_HPD pulses while the link is up stay in hardirq context
 * so the IRQF_ONESHOT threaded handler does not mask the rising edge.
 */
irqreturn_t dcp_dp2hdmi_hpd_edge(int irq, void *data)
{
	struct apple_dcp *dcp = data;

	if (dcp_hdmi_hpd_edge(dcp))
		return IRQ_HANDLED;

	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
		return IRQ_WAKE_THREAD;

	dcp_dp2hdmi_record_edge(dcp);

	return IRQ_WAKE_THREAD;
}

static bool dcp_hdmi_borrowed(void *ctx)
{
	struct apple_dcp *dcp = ctx;

	return !!READ_ONCE(dcp->active_typec_route);
}

static bool dcp_hdmi_keep_order(void *ctx)
{
	return dcp_typec_keep_order();
}

static bool dcp_hdmi_dual_stream(void *ctx)
{
	return dcp_typec_ordered_dual_stream();
}

static int dcp_hdmi_read_hpd(void *ctx)
{
	struct apple_dcp *dcp = ctx;

	return dcp_hdmi_hpd_value(dcp);
}

static void dcp_hdmi_wait(void *ctx, unsigned int ms)
{
	msleep(ms);
}

static void dcp_hdmi_rebalance(void *ctx)
{
	dcp_typec_rebalance_locked(NULL, 0);
}

static void dcp_hdmi_waiting(void *ctx)
{
	dcp_typec_hdmi_waits(ctx);
}

static void dcp_hdmi_observed(void *ctx, bool high, bool debounced)
{
	struct apple_dcp *dcp = ctx;

	/* The converter starts its HDMI link again after HPD comes back. */
	if (!high) {
		WRITE_ONCE(dcp->hdmi_link_settled, false);
		if (READ_ONCE(dcp->dptxport[0].connected))
			WRITE_ONCE(dcp->hdmi_hpd_dropped, true);
	}
	if (debounced)
		dev_info(dcp->dev, "DP2HDMI HPD irq, 500ms debounce: connected:%d\n", high);
	else
		dev_info(dcp->dev, "DP2HDMI HPD irq, connected:%d\n", high);
	dcp_hdmi_hpd_observed(dcp, high, debounced);
	if (!high && dcp->t6041_ext_idle)
		dcp_ext_idle_kick(dcp);
}

/* A failed HDMI connect that a retry may fix; see dcp_fabric_hdmi_retry(). */
static void dcp_hdmi_connect_failed(struct apple_dcp *dcp, int ret)
{
	if (dcp->external_native && ret && ret != -EAGAIN && ret != -ESTALE &&
	    ret != -ESHUTDOWN)
		dcp_external_retry(dcp, "HDMI display link not set up", ret, 1000);
}

static bool dcp_hdmi_connect_fixed(void *ctx)
{
	struct apple_dcp *dcp = ctx;
	struct apple_connector *con;
	bool released_low = false;
	bool was_connected, hpd_dropped;
	int ret;

	ret = dcp_fabric_pmp_assert(dcp, "HDMI connect");
	if (ret) {
		dcp_hdmi_connect_failed(dcp, ret);
		return false;
	}
	if (dcp->t6041_ext_idle) {
		ret = dcp_ext_idle_wake(dcp);
		if (ret) {
			dcp_fabric_pmp_idle(dcp);
			return false;
		}
	}
	ret = dcp_fixed_output_select(dcp);

	/*
	 * A new HDMI attach gets its own retries. The converter's HPD pulses
	 * also land here: while a display is kept connected through a
	 * withdrawal, keep the retry that bounds that.
	 */
	if (dcp->external_native && !atomic_read(&dcp->external_held)) {
		atomic_set(&dcp->external_retries, 0);
		cancel_delayed_work(&dcp->external_retry_wq);
	}
	was_connected = READ_ONCE(dcp->dptxport[0].connected);
	if (ret) {
		dev_err(dcp->dev, "could not select the HDMI output: %d\n", ret);
		if (dcp->t6041_ext_idle)
			dcp_ext_idle_kick(dcp);
	} else {
		ret = dcp_dptx_connect_report(dcp, 0, &released_low);
	}
	dcp_hdmi_connect_failed(dcp, ret);
	if (!ret) {
		hpd_dropped = xchg(&dcp->hdmi_hpd_dropped, false);
		con = READ_ONCE(dcp->connector);
		if (!READ_ONCE(dcp->crashed) && !dcp->external &&
		    dcp_hdmi_hpd_retrain_needed(was_connected, hpd_dropped,
						READ_ONCE(dcp->mode_state.valid),
						READ_ONCE(dcp->mode_state.changing),
						con && con == dcp->fixed_connector &&
						READ_ONCE(con->connected),
						!!READ_ONCE(dcp->active_typec_route))) {
			dev_info(dcp->dev,
				 "HDMI: HPD returned after drop while link active, retraining\n");
			WRITE_ONCE(dcp->hdmi_hpd_retrain, true);
			dcp_mode_invalidate(&dcp->mode_state);
			dcp_queue_hotplug(con);
		}
	}
	return released_low && dcp->ext272 && !dcp->external;
}

/*
 * An HDMI display has arrived, and stayed, while its hybrid drives a
 * Type-C display that another free pipeline can drive too.  Where routes
 * follow their CRTC, hand the hybrid back: the Type-C display goes, the
 * HDMI display connects, and the Type-C display returns on the other
 * pipeline.  The compositor sees an unplug and a replug, drops the CRTC it
 * gave the Type-C display, and finds the HDMI display there before the
 * Type-C display is back to be paired with the other CRTC.  In the other
 * order it would pair the returning display with the hybrid's CRTC again.
 * Without such a pipeline, or on dual-stream machines, the HDMI display
 * waits as before.
 */
#define DCP_RECLAIM_HDMI_MS	3000

struct dcp_hdmi_reclaim_context {
	struct apple_dcp *from;
	struct apple_dcp_typec_route *owner;
	struct apple_dcp_typec_route *target;
	struct dcp_typec_follow_slot slot;
};

static int dcp_reclaim_release(void *data)
{
	struct dcp_hdmi_reclaim_context *ctx = data;

	return dcp_follow_release(ctx->owner);
}

static bool dcp_reclaim_retained(void *data)
{
	struct dcp_hdmi_reclaim_context *ctx = data;

	return dcp_follow_owned(ctx->owner);
}

static void dcp_reclaim_unplug(void *data)
{
	struct dcp_hdmi_reclaim_context *ctx = data;
	struct apple_connector *connector = ctx->slot.connector;

	if (connector) {
		WRITE_ONCE(connector->connected, false);
		apple_connector_set_pipeline(connector, NULL);
		dcp_queue_hotplug(connector);
	}
}

static void dcp_reclaim_connect_hdmi(void *data)
{
	struct dcp_hdmi_reclaim_context *ctx = data;
	struct apple_dcp *dcp = ctx->from;
	struct apple_connector *hdmi = dcp->fixed_connector;
	unsigned long timeout;

	/* Park revoked the old attachment before this fixed output starts. */
	WRITE_ONCE(dcp->typec_follow_retiring, false);
	dcp_hdmi_connect_fixed(dcp);
	timeout = jiffies + msecs_to_jiffies(DCP_RECLAIM_HDMI_MS);
	while (hdmi && !READ_ONCE(hdmi->connected) && time_before(jiffies, timeout))
		msleep(20);
}

static int dcp_reclaim_activate(void *data, bool restore)
{
	struct dcp_hdmi_reclaim_context *ctx = data;
	struct apple_dcp_typec_route *route = restore ? ctx->owner : ctx->target;
	int ret = dcp_follow_activate(route, &ctx->slot);

	if (ret)
		dev_err(route->dcp->dev, "could not %s display route on %pOF: %d\n",
			 restore ? "restore" : "move", ctx->slot.port->connector_np, ret);
	return ret;
}

static void dcp_reclaim_publish(void *data, bool restore)
{
	struct dcp_hdmi_reclaim_context *ctx = data;
	struct apple_dcp *to = (restore ? ctx->owner : ctx->target)->dcp;

	/* Connected on a fresh attachment; no CRTC is on yet. */
	scoped_guard(mutex, &to->hpd_mutex) {
		WRITE_ONCE(to->typec_cable_connected, true);
		to->typec_generation++;
		to->typec_follow_start = false;
		WRITE_ONCE(to->typec_crtc_off, false);
	}
	WRITE_ONCE(ctx->owner->dcp->typec_follow_retiring, false);
	WRITE_ONCE(ctx->target->dcp->typec_follow_retiring, false);
	dcp_dptx_connect_oob(to_platform_device(to->dev), 0);
}

static void dcp_reclaim_lost(void *data)
{
	struct dcp_hdmi_reclaim_context *ctx = data;

	if (ctx->slot.connector)
		dcp_route_failure_notify(ctx->slot.connector);
}

static const struct dcp_fabric_reclaim_ops dcp_reclaim_ops = {
	.release = dcp_reclaim_release,
	.retained = dcp_reclaim_retained,
	.unplug = dcp_reclaim_unplug,
	.connect_hdmi = dcp_reclaim_connect_hdmi,
	.activate = dcp_reclaim_activate,
	.publish = dcp_reclaim_publish,
	.lost = dcp_reclaim_lost,
};

static bool dcp_typec_hdmi_reclaim(struct apple_dcp *dcp)
{
	struct apple_dcp_typec_route *owner = dcp->active_typec_route;
	struct dcp_typec_follow_slot slot = {};
	struct apple_dcp_typec_route *route, *target = NULL;
	struct apple_connector *connector;
	struct apple_dcp_typec_port *port;
	struct apple_dcp *to;
	struct dcp_hdmi_reclaim_context ctx;

	lockdep_assert_held(&dcp_typec_fabric_lock);
	if (!owner || dcp_typec_ordered_dual_stream())
		return false;
	port = owner->port;
	/* A port in SAFE keeps its owner until the mux set phase completes. */
	if (port->owner != owner || port->safe_pending ||
	    !dcp_typec_port_follows(port))
		return false;
	list_for_each_entry(route, &port->routes, port_link) {
		if (route == owner || !route->dcp->crtc ||
		    (!owner->tunnel && route->core.tunnel_only) ||
		    !dcp_typec_route_available(route) ||
		    (owner->tunnel && !dcp_typec_tunnel_ctl(route, owner->tunnel_dpin)) ||
		    (port->split_dcp == dcp && !dcp_follow_split_fits(route)))
			continue;
		target = route;
		break;
	}
	if (!target)
		return false;

	/* not a blink */
	msleep(500);
	if (gpiod_get_value_cansleep(dcp->hdmi_hpd) <= 0)
		return false;

	connector = dcp->typec_connector;
	slot.port = port;
	slot.connector = connector;
	slot.tunnel = owner->tunnel;
	slot.dpin = owner->tunnel_dpin;
	if (slot.tunnel) {
		scoped_guard(mutex, &dcp->tb_lock) {
			slot.tunnel_generation = owner->tunnel_generation;
			slot.set_active = dcp->tb_dpin_set_active;
			slot.binding = dcp->tb_dpin_ctx;
		}
		if (!slot.tunnel_generation || !slot.set_active)
			return false;
	}
	dcp_follow_save_split(owner, &slot);
	to = target->dcp;
	dev_info(dcp->dev, "HDMI display takes its pipeline back, %s on %pOF moves to %s\n",
		 connector ? connector->base.name : "the display",
		 port->connector_np, dev_name(to->dev));
	ctx = (struct dcp_hdmi_reclaim_context) {
		.from = dcp, .owner = owner, .target = target, .slot = slot,
	};
	WRITE_ONCE(dcp->typec_follow_retiring, true);
	WRITE_ONCE(to->typec_follow_retiring, true);
	dcp_fabric_reclaim_execute(&dcp_reclaim_ops, &ctx);
	WRITE_ONCE(dcp->typec_follow_retiring, false);
	WRITE_ONCE(to->typec_follow_retiring, false);
	return true;
}

/*
 * The bounded retry of a native external pipe, for its HDMI output: the
 * display is attached, but its link did not come up. Set the output up
 * again, in case the PHY or crossbar lost their setup, and connect again.
 */
void dcp_fabric_hdmi_retry(struct apple_dcp *dcp)
{
	int ret;

	guard(mutex)(&dcp_typec_fabric_lock);
	if (dcp->active_typec_route || gpiod_get_value_cansleep(dcp->hdmi_hpd) <= 0) {
		dev_info(dcp->dev, "display retry: the HDMI port has no display any more\n");
		return;
	}
	dev_info(dcp->dev, "display retry: connecting the HDMI display again\n");
	ret = dcp_fabric_pmp_assert(dcp, "HDMI connect");
	if (ret) {
		dcp_hdmi_connect_failed(dcp, ret);
		return;
	}
	/* Releases a half-made connection; a no-op otherwise. */
	ret = dcp_dptx_disconnect(dcp, 0);
	if (ret) {
		dcp_hdmi_connect_failed(dcp, ret);
		return;
	}
	dcp_fixed_hdmi_reinit_locked(dcp, "its display link did not come up");
	ret = dcp_fixed_output_select(dcp);
	if (!ret)
		ret = dcp_dptx_connect(dcp, 0);
	dcp_hdmi_connect_failed(dcp, ret);
}

static const struct dcp_fabric_hdmi_ops dcp_hdmi_ops = {
	.borrowed = dcp_hdmi_borrowed,
	.keep_order = dcp_hdmi_keep_order,
	.dual_stream = dcp_hdmi_dual_stream,
	.read_hpd = dcp_hdmi_read_hpd,
	.wait = dcp_hdmi_wait,
	.rebalance = dcp_hdmi_rebalance,
	.waiting = dcp_hdmi_waiting,
	.observed = dcp_hdmi_observed,
	.connect_fixed = dcp_hdmi_connect_fixed,
};

#define DCP_HYBRID_SETTLE_MS	3000
#define DCP_HYBRID_COOLDOWN_MS	10000


void dcp_fabric_hybrid_kick(struct apple_dcp *dcp, unsigned int delay_ms)
{
	if (dcp->fw_compat != DCP_FIRMWARE_V_26_6_DESKTOP)
		return;
	mod_delayed_work(system_freezable_wq, &dcp->hybrid_wq, msecs_to_jiffies(delay_ms));
}

/* typec_hybrid_first was written: apply it now, past any cooldown. */
static void dcp_fabric_hybrid_policy_changed(void)
{
	struct apple_dcp_typec_port *port;
	struct apple_dcp_typec_route *route;

	guard(mutex)(&dcp_typec_fabric_lock);
	dcp_hybrid_moved = 0;
	dcp_hybrid_fails = 0;
	list_for_each_entry(port, &dcp_typec_ports, link)
		list_for_each_entry(route, &port->routes, port_link)
			if (route->dcp->fixed_phy && route->dcp->hdmi_hpd)
				dcp_fabric_hybrid_kick(route->dcp, 0);
}

static struct apple_dcp *dcp_typec_port_hybrid(struct apple_dcp_typec_port *port)
{
	struct apple_dcp_typec_route *route;

	list_for_each_entry(route, &port->routes, port_link)
		if (route->dcp->fixed_phy && route->dcp->hdmi_hpd)
			return route->dcp;
	return NULL;
}

/*
 * Who drives the hybrid of a desktop 26.x machine when an HDMI display and
 * a Type-C display wider than one pipe both want it (typically one monitor
 * on two inputs; it cannot tell which input it shows, so typec_hybrid_first
 * says, and the desktop may switch it):
 *  - Type-C first: the Type-C display takes the hybrid and pairs, the HDMI
 *    display waits; it gets the hybrid back while the Type-C display fits
 *    one pipe (picture by picture) or is gone.
 *  - HDMI first: an HDMI display keeps the hybrid; a Type-C display moves
 *    off it, and takes it only while no HDMI display is there.
 * A hand-over is an unplug and replug, so at most one per cooldown.
 */
static void dcp_hybrid_work(struct work_struct *work)
{
	struct apple_dcp *self = container_of(to_delayed_work(work), struct apple_dcp,
					      hybrid_wq);
	unsigned long cooldown = msecs_to_jiffies(DCP_HYBRID_COOLDOWN_MS);
	bool typec_first = dcp_typec_hybrid_first();
	struct apple_dcp_typec_port *port;
	bool unyielded = false;

	guard(mutex)(&dcp_typec_fabric_lock);
	if (dcp_hybrid_moved && time_before(jiffies, dcp_hybrid_moved + cooldown)) {
		mod_delayed_work(system_freezable_wq, &self->hybrid_wq,
				 dcp_hybrid_moved + cooldown - jiffies);
		return;
	}

	/* A display that gave its pipes to HDMI takes one again when it may. */
	list_for_each_entry(port, &dcp_typec_ports, link) {
		struct apple_dcp *hyb = dcp_typec_port_hybrid(port);

		if (!port->typec_yielded)
			continue;
		if (!typec_first && hyb && gpiod_get_value_cansleep(hyb->hdmi_hpd) > 0 &&
		    hyb->connector && READ_ONCE(hyb->connector->connected) &&
		    !READ_ONCE(hyb->typec_narrow))
			continue;
		dev_info(self->dev, "the display on %pOF takes a pipe again\n",
			 port->connector_np);
		port->typec_yielded = false;
		unyielded = true;
	}
	if (unyielded) {
		dcp_typec_route_waiting();
		dcp_hybrid_moved = jiffies ?: 1;
		return;
	}

	list_for_each_entry(port, &dcp_typec_ports, link) {
		struct apple_dcp_typec_route *owner = port->owner, *route, *hybrid = NULL;
		struct apple_dcp *hyb;
		bool hdmi;

		if (!owner || owner->tunnel)
			continue;
		list_for_each_entry(route, &port->routes, port_link) {
			if (route->dcp->fixed_phy && route->dcp->hdmi_hpd) {
				hybrid = route;
				break;
			}
		}
		if (!hybrid)
			continue;
		hyb = hybrid->dcp;
		hdmi = gpiod_get_value_cansleep(hyb->hdmi_hpd) > 0;
		if (!typec_first)
			WRITE_ONCE(hyb->hdmi_yielded, false);

		if (owner == hybrid) {
			if (!hdmi || (typec_first && !READ_ONCE(hyb->typec_narrow)))
				continue;
			dev_info(hyb->dev, "%s: the hybrid goes back to the HDMI display\n",
				 typec_first ? "Type-C display fits one pipe" : "HDMI display first");
			WRITE_ONCE(hyb->hdmi_yielded, false);
			if (dcp_typec_move_off_hybrid_locked(port, hyb))
				dcp_hybrid_moved = jiffies ?: 1;
			return;
		}

		/*
		 * HDMI first, and the HDMI display is wider than one pipe: the
		 * Type-C display on the other pipe gives it up and waits, and
		 * the HDMI display asks for both pipes again.
		 */
		if (!typec_first && hdmi && READ_ONCE(hyb->peer_starved) &&
		    hyb->connector && READ_ONCE(hyb->connector->connected)) {
			struct apple_dcp *dcp = owner->dcp;

			dev_info(hyb->dev, "the display on %pOF waits: the HDMI display takes both pipes\n",
				 port->connector_np);
			if (dcp_dptx_unplug_oob(to_platform_device(dcp->dev), 0))
				continue;
			port->hpd = false;
			if (dcp_typec_route_deactivate(owner))
				continue;
			port->owner = NULL;
			port->typec_yielded = true;
			WRITE_ONCE(hyb->peer_starved, false);
			if (!dcp_dptx_disconnect(hyb, 0))
				dcp_dptx_connect(hyb, 0);
			dcp_hybrid_moved = jiffies ?: 1;
			return;
		}

		if (!READ_ONCE(owner->dcp->peer_starved) || hyb->active_typec_route ||
		    dcp_typec_safe_held(hyb) || dcp_hybrid_fails >= DCP_HYBRID_MAX_FAILS ||
		    (!typec_first && hdmi))
			continue;
		if (typec_first && !READ_ONCE(hyb->hdmi_yielded)) {
			WRITE_ONCE(hyb->hdmi_yielded, true);
			dev_info(hyb->dev, "hybrid yielded to the Type-C display on %pOF\n",
				 port->connector_np);
			/* Also a link the firmware keeps without a described display. */
			if ((hyb->connector && READ_ONCE(hyb->connector->connected)) ||
			    hyb->dptxport[0].connected) {
				dev_info(hyb->dev, "HDMI display waits: the hybrid goes to a Type-C display wider than one pipe\n");
				dcp_hdmi_yield_link(hyb);
				/* The desktop turns the HDMI CRTC off first. */
				mod_delayed_work(system_freezable_wq, &self->hybrid_wq,
						 msecs_to_jiffies(DCP_HYBRID_SETTLE_MS));
				return;
			}
		}
		if (dcp_typec_move_starved_locked())
			dcp_hybrid_fails = 0;
		else if (++dcp_hybrid_fails >= DCP_HYBRID_MAX_FAILS)
			dev_warn(hyb->dev, "hybrid not taken %u times, waiting for the next plug\n",
				 dcp_hybrid_fails);
		dcp_hybrid_moved = jiffies ?: 1;
		return;
	}
}

static void dcp_hdmi_update_locked(struct apple_dcp *dcp, bool from_irq)
{
	unsigned long flags;
	u64 generation = 0;
	int level = 0, last, ret;
	bool changed, track = false;

	lockdep_assert_held(&dcp_typec_fabric_lock);
	if (dcp_hdmi_settle_enabled(dcp)) {
		spin_lock_irqsave(&dcp->hdmi_presence_lock, flags);
		generation = dcp->hdmi_presence.generation;
		spin_unlock_irqrestore(&dcp->hdmi_presence_lock, flags);
		level = dcp_hdmi_hpd_value(dcp);
		track = dcp_hdmi_sample(dcp, generation, level);
		if (level != 0) {
			ret = dcp_fabric_pmp_assert(dcp, "HDMI HPD");
			if (ret) {
				if (level > 0)
					dcp_hdmi_connect_failed(dcp, ret);
				return;
			}
		}
	} else if (dcp->hdmi_hpd) {
		level = dcp_hdmi_hpd_value(dcp);
		if (level == 0) {
			dcp_fabric_pmp_idle(dcp);
		} else {
			ret = dcp_fabric_pmp_assert(dcp, "HDMI HPD");
			if (ret) {
				if (level > 0)
					dcp_hdmi_connect_failed(dcp, ret);
				return;
			}
			if (level < 0)
				return;
		}
	}
	last = dcp_fabric_run_hdmi(&dcp_hdmi_ops, dcp, from_irq);
	if (!track || last < 0 || (last > 0) == (level > 0))
		return;
	/* A confirmed high already attempted the connect. Do not repeat it. */
	if (last > 0) {
		dcp_hdmi_sample(dcp, generation, last);
		return;
	}
	if (!from_irq)
		return;

	/*
	 * HPD fell after the presence sample. If it rises again while the
	 * oneshot IRQ is masked, the post-unmask recheck must compare it
	 * with the low that stopped this connect. A newer edge wins. Do
	 * this only on the IRQ pass so a bouncing sink cannot feed back
	 * through the recheck itself.
	 */
	spin_lock_irqsave(&dcp->hdmi_presence_lock, flags);
	changed = dcp_fabric_presence_recheck(&dcp->hdmi_presence, generation,
					      false, jiffies,
					      msecs_to_jiffies(DCP_HDMI_HOLD_MS));
	spin_unlock_irqrestore(&dcp->hdmi_presence_lock, flags);
	if (changed)
		dcp_hdmi_schedule(dcp);
}

irqreturn_t dcp_dp2hdmi_hpd(int irq, void *data)
{
	struct apple_dcp *dcp = data;

	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
		return dcp_desktop_dp2hdmi_hpd(dcp);

	guard(mutex)(&dcp_typec_fabric_lock);
	dcp_hdmi_update_locked(dcp, true);
	/* The GPIO edge detector is off throughout an oneshot handler. */
	if (dcp_hdmi_settle_enabled(dcp))
		mod_delayed_work(system_freezable_wq, &dcp->hdmi_recheck_wq, 0);
	return IRQ_HANDLED;
}

void dcp_link(struct platform_device *pdev, struct apple_crtc *crtc,
	      struct apple_connector *connector)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	WRITE_ONCE(dcp->crtc, crtc);

	/*
	 * Type-C connectors belong to physical ports and are bound by the
	 * display fabric when a pipeline takes a route, so a pipeline with no
	 * fixed output simply has no connector until then.
	 */
	if (!connector)
		return;

	dcp->fixed_connector = connector;
	if (!dcp->active_typec_route) {
		dcp_bind_connector(dcp, connector);
		dcp->connector_type = dcp->fixed_connector_type;
	}
	if (iomfb_is_m4(dcp))
		WRITE_ONCE(connector->connected, !iomfb_m4_error(dcp) && dcp->active);
	dcp_cec_register(dcp);
}

static void dcp_typec_port_unlink(struct apple_dcp_typec_port *port,
				  struct drm_device *drm)
{
	struct apple_dcp_typec_route *route;

	lockdep_assert_held(&dcp_typec_fabric_lock);
	list_for_each_entry(route, &port->routes, port_link)
		if (route->connector && route->connector->base.dev == drm)
			route->connector = NULL;
	if (port->connector && port->connector->base.dev == drm)
		port->connector = NULL;
	if (port->secondary_connector && port->secondary_connector->base.dev == drm)
		port->secondary_connector = NULL;
}

/* Called after component unbind has drained all firmware callbacks. The
 * platform devices and their Type-C muxes can outlive this DRM instance.
 */
void dcp_unlink(struct drm_device *drm)
{
	struct apple_dcp_typec_port *port;
	struct drm_crtc *crtc;

	drm_for_each_crtc(crtc, drm) {
		struct apple_crtc *apple_crtc = to_apple_crtc(crtc);
		struct apple_dcp *dcp;

		if (t8132_ext_crtc(crtc) || !apple_crtc->dcp)
			continue;
		dcp = platform_get_drvdata(apple_crtc->dcp);
		if (dcp->crtc == apple_crtc)
			dcp_cec_unregister(dcp);
	}

	guard(mutex)(&dcp_typec_fabric_lock);

	list_for_each_entry(port, &dcp_typec_ports, link)
		dcp_typec_port_unlink(port, drm);

	drm_for_each_crtc(crtc, drm) {
		struct apple_crtc *apple_crtc = to_apple_crtc(crtc);
		struct apple_dcp *dcp;

		if (t8132_ext_crtc(crtc) || !apple_crtc->dcp)
			continue;
		dcp = platform_get_drvdata(apple_crtc->dcp);
		if (dcp->crtc != apple_crtc)
			continue;
		/*
		 * A DCP that kept its DMA pinned this DRM device for its late
		 * firmware callbacks; its references stay valid, keep them.
		 */
		if (READ_ONCE(dcp->retain_dma))
			continue;
		dcp->crtc = NULL;
		WRITE_ONCE(dcp->connector, NULL);
		dcp->fixed_connector = NULL;
		dcp->typec_connector = NULL;
		WRITE_ONCE(dcp->ext_backlight, false);
	}
}

void dcp_fabric_shutdown_dptx(struct apple_dcp *dcp)
{
	if (dcp->dptxep) {
		/* Mux/tunnel callbacks must stop using the service before its
		 * endpoint is released. Firmware callbacks are drained by AFK.
		 */
		guard(mutex)(&dcp_typec_fabric_lock);

		afk_shutdown(dcp->dptxep);
		dcp->dptxep = NULL;
		scoped_guard(mutex, &dcp->hpd_mutex) {
			for (int i = 0; i < ARRAY_SIZE(dcp->dptxport); i++) {
				dcp->dptxport[i].enabled = false;
				dcp->dptxport[i].connected = false;
				dcp->dptxport[i].release_owed = false;
				dcp->dptxport[i].service = NULL;
			}
		}
	}
}

int dcp_typec_test_link(struct platform_device *pdev, bool enabled)
{
	guard(mutex)(&dcp_typec_fabric_lock);
	return enabled ? dcp_dptx_connect_oob(pdev, 0) :
			 dcp_dptx_disconnect_oob(pdev, 0);
}

#if IS_ENABLED(CONFIG_DRM_APPLE_KUNIT_TEST)
#include "dcp-fabric-topology-test.c"
#include "dcp-fabric-pmp-test.c"
#endif
