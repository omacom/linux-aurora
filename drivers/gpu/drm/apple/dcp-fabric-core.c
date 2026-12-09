// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/limits.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/soc/apple/dp-tunnel.h>

#include "dcp-fabric-core.h"

enum dcp_fabric_wiring dcp_fabric_wiring(bool dpin0, bool dpin1, bool legacy,
					 unsigned int endpoints)
{
	if (dpin0 != dpin1)
		return DCP_FABRIC_INVALID_WIRING;
	if (!apple_dp_tunnel_wiring_dual(endpoints, dpin0, dpin1, legacy))
		return DCP_FABRIC_SINGLE_STREAM;
	return dpin0 ? DCP_FABRIC_DUAL_NAMED : DCP_FABRIC_DUAL_LEGACY;
}
EXPORT_SYMBOL_GPL(dcp_fabric_wiring);

bool dcp_fabric_t6020_flow(bool usb4, bool soc_support, bool connector_wired)
{
	return usb4 && soc_support && connector_wired;
}
EXPORT_SYMBOL_GPL(dcp_fabric_t6020_flow);

/* A Thunderbolt/USB4 tunnel's HPD is its own path's (DP IN events). */
enum dcp_fabric_hpd_step dcp_fabric_hpd_step(bool gated, bool owned, bool tunnel,
					     bool hpd)
{
	if (!gated || hpd || tunnel)
		return DCP_FABRIC_HPD_ROUTE;
	return owned ? DCP_FABRIC_HPD_RELEASE : DCP_FABRIC_HPD_SKIP;
}
EXPORT_SYMBOL_GPL(dcp_fabric_hpd_step);

u8 dcp_fabric_tunnel_clock_blocked(enum dcp_fabric_pclk_map map, unsigned int source)
{
	switch (map) {
	case DCP_FABRIC_PCLK_T6030:
		return (dcp_fabric_t6030_pclk(source, 0) < 0 ? BIT(0) : 0) |
		       (dcp_fabric_t6030_pclk(source, 1) < 0 ? BIT(1) : 0);
	case DCP_FABRIC_PCLK_T6031:
		return (dcp_fabric_t6031_pclk(source, 0) < 0 ? BIT(0) : 0) |
		       (dcp_fabric_t6031_pclk(source, 1) < 0 ? BIT(1) : 0);
	default:
		return 0;
	}
}
EXPORT_SYMBOL_GPL(dcp_fabric_tunnel_clock_blocked);

int dcp_fabric_tunnel_request(const struct dcp_fabric_port *ports,
			      unsigned long key, unsigned int dpin,
			      const struct dcp_fabric_port **found)
{
	const struct dcp_fabric_port *port;

	*found = NULL;
	if (!key || dpin >= DCP_FABRIC_DPIN_MAX)
		return -EINVAL;
	for (port = ports; port; port = port->next) {
		if (port->key != key)
			continue;
		*found = port;
		return 0;
	}
	return -ENODEV;
}
EXPORT_SYMBOL_GPL(dcp_fabric_tunnel_request);

enum dcp_fabric_capacity_action dcp_fabric_capacity_action(bool keep_order)
{
	return keep_order ? DCP_FABRIC_REBALANCE : DCP_FABRIC_PROMOTE;
}
EXPORT_SYMBOL_GPL(dcp_fabric_capacity_action);

bool dcp_fabric_fixed_busy(bool typec_only, bool independent, bool connected,
			   bool hpd)
{
	return !typec_only && !independent && (connected || hpd);
}
EXPORT_SYMBOL_GPL(dcp_fabric_fixed_busy);

u64 dcp_fabric_presence_edge(struct dcp_fabric_presence *presence,
			     unsigned long now, unsigned long window)
{
	presence->generation++;
	presence->state = DCP_FABRIC_SETTLING;
	presence->deadline = now + window;
	return presence->generation;
}
EXPORT_SYMBOL_GPL(dcp_fabric_presence_edge);

bool dcp_fabric_presence_sample(struct dcp_fabric_presence *presence,
				u64 generation, bool high,
				unsigned long now, unsigned long window)
{
	if (generation != presence->generation)
		return false;
	presence->state = high ? DCP_FABRIC_PRESENT : DCP_FABRIC_SETTLING;
	presence->deadline = high ? 0 : now + window;
	return true;
}
EXPORT_SYMBOL_GPL(dcp_fabric_presence_sample);

bool dcp_fabric_presence_recheck(struct dcp_fabric_presence *presence,
				 u64 generation, bool high,
				 unsigned long now, unsigned long window)
{
	bool present = presence->state == DCP_FABRIC_PRESENT;

	if (generation != presence->generation || high == present)
		return false;
	/* Synthesize an edge which the masked GPIO detector could not record. */
	generation = dcp_fabric_presence_edge(presence, now, window);
	dcp_fabric_presence_sample(presence, generation, high, now, window);
	return true;
}
EXPORT_SYMBOL_GPL(dcp_fabric_presence_recheck);

bool dcp_fabric_presence_expire(struct dcp_fabric_presence *presence,
				u64 generation, bool high, unsigned long now)
{
	if (generation != presence->generation ||
	    presence->state != DCP_FABRIC_SETTLING ||
	    time_before(now, presence->deadline))
		return false;
	presence->state = high ? DCP_FABRIC_PRESENT : DCP_FABRIC_ABSENT;
	presence->deadline = 0;
	return !high;
}
EXPORT_SYMBOL_GPL(dcp_fabric_presence_expire);

bool dcp_fabric_available(const struct dcp_fabric_pipeline *pipeline,
			  const struct dcp_fabric_policy *policy)
{
	return !pipeline->owned && !pipeline->fixed_busy &&
		(policy->dual_stream || pipeline->presence == DCP_FABRIC_ABSENT);
}
EXPORT_SYMBOL_GPL(dcp_fabric_available);

unsigned int dcp_fabric_score(const struct dcp_fabric_pipeline *pipeline,
			      const struct dcp_fabric_policy *policy)
{
	if (!pipeline->bound)
		return UINT_MAX - 1;
	/*
	 * Without dual-stream docks a hybrid comes last, kept for an HDMI
	 * display arriving later.  Not where routes follow their CRTC: a
	 * compositor pairs a new display with the lowest free CRTC, and its
	 * route would only follow it there.
	 */
	return pipeline->crtc_index +
	       (!policy->dual_stream && !policy->follow && !policy->hybrid_first &&
		pipeline->has_fixed ? 100 : 0);
}
EXPORT_SYMBOL_GPL(dcp_fabric_score);

bool dcp_fabric_fits(const struct dcp_fabric_pipeline *pipeline,
		     const struct dcp_fabric_policy *policy, u32 mask,
		     bool connector_present)
{
	return !policy->dual_stream || !connector_present || !pipeline->bound ||
	       (mask & BIT(pipeline->crtc_index));
}
EXPORT_SYMBOL_GPL(dcp_fabric_fits);

bool dcp_fabric_keep_order(bool dual_stream, bool ready, bool frozen)
{
	return dual_stream && ready && !frozen;
}
EXPORT_SYMBOL_GPL(dcp_fabric_keep_order);

/* T6030 native pipelines retain their route; the encoder follows that owner. */
bool dcp_fabric_ordered_dual_stream(bool wired, bool t6030)
{
	return wired && !t6030;
}
EXPORT_SYMBOL_GPL(dcp_fabric_ordered_dual_stream);

bool dcp_fabric_waiting(const struct dcp_fabric_port *port)
{
	return !port->owner[0] && port->wanted && port->hpd;
}
EXPORT_SYMBOL_GPL(dcp_fabric_waiting);

bool dcp_fabric_movable(const struct dcp_fabric_route *owner,
			const struct dcp_fabric_route *target)
{
	return owner && !owner->tunnel && owner != target;
}
EXPORT_SYMBOL_GPL(dcp_fabric_movable);

struct dcp_fabric_route *
dcp_fabric_free_route(const struct dcp_fabric_port *port,
		      const struct dcp_fabric_policy *policy)
{
	struct dcp_fabric_route *route, *best = NULL, *last = port->preferred;
	unsigned int best_score = UINT_MAX;

	for (route = port->routes; route; route = route->next) {
		unsigned int score;

		if (route->tunnel_only ||
		    !dcp_fabric_available(route->pipeline, policy))
			continue;
		score = dcp_fabric_score(route->pipeline, policy);
		if (score < best_score) {
			best = route;
			best_score = score;
		}
	}
	if (!last || last->tunnel_only ||
	    !dcp_fabric_available(last->pipeline, policy))
		return best;
	if (!policy->dual_stream && best &&
	    best_score < dcp_fabric_score(last->pipeline, policy))
		return best;
	return last;
}
EXPORT_SYMBOL_GPL(dcp_fabric_free_route);

static struct dcp_fabric_route *
dcp_fabric_port_route(const struct dcp_fabric_port *port,
		      const struct dcp_fabric_pipeline *pipeline)
{
	struct dcp_fabric_route *route;

	for (route = port->routes; route; route = route->next)
		if (route->pipeline == pipeline)
			return route;
	return NULL;
}

/* Does a DP tunnel hold any of @port's owner slots? */
static bool dcp_fabric_port_tunneled(const struct dcp_fabric_port *port)
{
	unsigned int i;

	for (i = 0; i < DCP_FABRIC_DPIN_MAX; i++)
		if (port->owner[i] && port->owner[i]->tunnel)
			return true;
	return false;
}

static void dcp_fabric_plan_pipeline(struct dcp_fabric_pipeline *pipeline,
				     const struct dcp_fabric_port *ports,
				     const struct dcp_fabric_port *arriving,
				     unsigned int dpin)
{
	const struct dcp_fabric_port *port;
	unsigned int stream;

	for (stream = 0; stream < 2; stream++) {
		for (port = ports; port; port = port->next) {
			struct dcp_fabric_route *route;
			bool wants, tunnel;

			if (stream)
				wants = port->owner[1] ||
					(port == arriving && dpin == 1);
			else
				wants = (port->owner[0] &&
					 port->owner[0]->tunnel) ||
					(port->wanted && port->hpd &&
					 !port->plan->dark) ||
					(port == arriving && dpin == 0);
			if (!wants || port->plan->target[stream] ||
			    !(port->candidate_crtcs[stream] &
			      BIT(pipeline->crtc_index)))
				continue;
			route = dcp_fabric_port_route(port, pipeline);
			tunnel = stream || dcp_fabric_port_tunneled(port) ||
				 (port == arriving && dpin == 0);
			if (!route || (tunnel &&
				       (route->tunnel_clock_blocked & BIT(stream))) ||
			    (!tunnel && route->tunnel_only))
				continue;
			port->plan->target[stream] = route;
			return;
		}
	}
}

void dcp_fabric_plan(struct dcp_fabric_pipeline *pipelines,
		     const struct dcp_fabric_port *ports,
		     const struct dcp_fabric_port *arriving, unsigned int dpin)
{
	const struct dcp_fabric_port *port;
	struct dcp_fabric_pipeline *pipeline;
	bool again;

	for (port = ports; port; port = port->next)
		port->plan->dark = false;
	do {
		for (port = ports; port; port = port->next) {
			port->plan->target[0] = NULL;
			port->plan->target[1] = NULL;
		}
		/* The adapter supplies pipelines in CRTC index order. */
		for (pipeline = pipelines; pipeline; pipeline = pipeline->next)
			if (pipeline->tunnel_held || !pipeline->fixed_busy)
				dcp_fabric_plan_pipeline(pipeline, ports,
							 arriving, dpin);
		again = false;
		for (port = ports; port; port = port->next) {
			struct dcp_fabric_route *target = port->plan->target[0];

			if (port == arriving || !target ||
			    (port->owner[0] && port->owner[0]->tunnel) ||
			    !target->pipeline->tunnel_held)
				continue;
			port->plan->dark = true;
			again = true;
		}
	} while (again);
}
EXPORT_SYMBOL_GPL(dcp_fabric_plan);

/*
 * 1 means an already handed, matching stream; zero admits allocation.
 * @per_dpin: DP IN 2 and 3 have owner slots of their own.
 */
int dcp_fabric_tunnel_slot(const struct dcp_fabric_port *port,
			   unsigned int dpin, bool per_dpin)
{
	const struct dcp_fabric_route *slot;

	if (dpin >= DCP_FABRIC_DPIN_MAX)
		return -EINVAL;
	slot = port->owner[dcp_fabric_tunnel_owner(dpin, per_dpin)];

	if (slot)
		return slot->tunnel && slot->dpin == dpin ? 1 : -EADDRINUSE;
	if (port->owner[0] && !port->owner[0]->tunnel)
		return -EBUSY;
	return 0;
}
EXPORT_SYMBOL_GPL(dcp_fabric_tunnel_slot);

/*
 * Whether a tunnel should take one of @port's tunnel-only routes before a
 * route that can carry a DP alt mode display: once another of the pipelines
 * it reaches drives a display. A DP alt mode display can never use a
 * tunnel-only pipeline, so tunnels on every other one would leave it none
 * while that one stays idle. The first display keeps the lowest pipeline.
 */
static bool dcp_fabric_tunnel_keeps_direct(const struct dcp_fabric_port *port)
{
	const struct dcp_fabric_route *route;
	bool tunnel_only = false, owned = false;

	for (route = port->routes; route; route = route->next) {
		tunnel_only |= route->tunnel_only;
		owned |= route->pipeline->owned;
	}
	return tunnel_only && owned;
}

struct dcp_fabric_route *
dcp_fabric_tunnel_candidate(const struct dcp_fabric_port *port,
			    const struct dcp_fabric_policy *policy,
			    const struct dcp_fabric_route *planned,
			    bool ordered, unsigned int dpin,
			    bool connector_present, int *error)
{
	struct dcp_fabric_route *route, *best = NULL;
	unsigned int best_score = UINT_MAX;
	bool waiting = false, clock_blocked = false, clock_capable = false;
	bool keep_direct;

	if (dpin >= DCP_FABRIC_DPIN_MAX) {
		*error = -EINVAL;
		return NULL;
	}

	keep_direct = dcp_fabric_tunnel_keeps_direct(port);
	for (route = port->routes; route; route = route->next) {
		const struct dcp_fabric_pipeline *pipeline = route->pipeline;
		unsigned int score;

		if (route->tunnel_clock_blocked & BIT(dpin)) {
			clock_blocked = true;
			continue;
		}
		clock_capable = true;
		if ((ordered && route != planned) ||
		    !dcp_fabric_available(pipeline, policy))
			continue;
		if (!dcp_fabric_fits(pipeline, policy,
				     port->candidate_crtcs[dcp_fabric_dpin_slot(dpin)],
				     connector_present))
			continue;
		if (pipeline->terminal) {
			*error = -ESHUTDOWN;
			return NULL;
		}
		/* A preferred, unordered dock route waits for its native DPTX service. */
		if (!ordered && route == planned) {
			*error = pipeline->services_ready ? 0 : -EAGAIN;
			return pipeline->services_ready ? route : NULL;
		}
		if (!pipeline->services_ready) {
			waiting = true;
			continue;
		}
		score = dcp_fabric_score(pipeline, policy);
		if (policy->dual_stream && !dcp_fabric_dpin_slot(dpin) &&
		    !pipeline->has_fixed &&
		    score < UINT_MAX - 100)
			score += 100;
		/* below the hybrid and stream penalties, above the CRTC order (indices < 50) */
		if (keep_direct && !route->tunnel_only && score < UINT_MAX - 100)
			score += 50;
		if (score < best_score) {
			best = route;
			best_score = score;
		}
	}
	*error = best ? 0 : waiting ? -EAGAIN :
		 clock_blocked && !clock_capable ? -EOPNOTSUPP : -EBUSY;
	return best;
}
EXPORT_SYMBOL_GPL(dcp_fabric_tunnel_candidate);

/*
 * A modeset gives a Type-C stream routed through @from the CRTC of the
 * pipeline its port reaches through @to (NULL: none).  Stay, move the
 * route there, swap it with @holder, the route of another port holding
 * that pipeline, or refuse the modeset.  A move needs a pipeline that is
 * free but for its CRTC: no live fixed output and its services up, and
 * no recent HDMI edge, which may be a display coming back.  The HDMI
 * presence sample taken at probe or resume is no edge: the compositor has
 * paired the display already, and refusing would leave it dark.  Direct
 * routes and Thunderbolt tunnels follow alike; the caller checks that a
 * tunnel's DP IN can reach the pipeline.  A swap needs a holder whose own
 * display is off, or about to be shown on @from's pipeline, and that can
 * reach @from's pipeline through @holder_back.
 */
enum dcp_fabric_follow
dcp_fabric_follow(const struct dcp_fabric_route *from,
		  const struct dcp_fabric_route *to,
		  const struct dcp_fabric_route *holder,
		  const struct dcp_fabric_route *holder_back, bool holder_off,
		  const struct dcp_fabric_policy *policy)
{
	const struct dcp_fabric_pipeline *pipeline;

	if (!from || !to)
		return DCP_FABRIC_FOLLOW_REFUSE;
	if (from == to)
		return DCP_FABRIC_FOLLOW_STAY;
	if ((from->tunnel && (from->dpin >= DCP_FABRIC_DPIN_MAX ||
		(to->tunnel_clock_blocked & BIT(from->dpin)))) ||
	    (holder && holder->tunnel && holder_back &&
		(holder->dpin >= DCP_FABRIC_DPIN_MAX ||
		 (holder_back->tunnel_clock_blocked & BIT(holder->dpin)))))
		return DCP_FABRIC_FOLLOW_REFUSE;
	/* A direct stream never moves onto a tunnel-only route. */
	if ((!from->tunnel && to->tunnel_only) ||
	    (holder && !holder->tunnel && holder_back && holder_back->tunnel_only))
		return DCP_FABRIC_FOLLOW_REFUSE;
	pipeline = to->pipeline;
	if (!pipeline->bound || pipeline->fixed_busy || pipeline->terminal ||
	    !pipeline->services_ready)
		return DCP_FABRIC_FOLLOW_REFUSE;
	if (!holder)
		return pipeline->owned || pipeline->fixed_recent ? DCP_FABRIC_FOLLOW_REFUSE :
					 DCP_FABRIC_FOLLOW_MOVE;
	if (holder == from || holder->pipeline != pipeline || !holder_off ||
	    !holder_back || holder_back->pipeline != from->pipeline)
		return DCP_FABRIC_FOLLOW_REFUSE;
	return DCP_FABRIC_FOLLOW_SWAP;
}
EXPORT_SYMBOL_GPL(dcp_fabric_follow);

int dcp_fabric_follow_execute(const struct dcp_fabric_follow_ops *ops,
			      void *ctx, unsigned int count)
{
	unsigned int i, n, detached = 0, attached = 0;
	int ret;

	if (!count || count > 2)
		return -EINVAL;
	for (i = 0; i < count; i++) {
		ret = ops->prepare(ctx, i);
		if (ret)
			return ret;
	}
	for (i = 0; i < count; i++) {
		ret = ops->validate(ctx, i);
		if (ret)
			return ret;
	}
	for (i = 0; i < count; i++) {
		/* A failed release may already have relinquished ownership. */
		detached++;
		ret = ops->detach(ctx, i, false);
		if (ret)
			goto rollback;
	}
	for (i = 0; i < count; i++) {
		ret = ops->attach(ctx, i, false);
		if (ret)
			goto rollback;
		attached++;
	}
	for (i = 0; i < count; i++)
		ops->publish(ctx, i, false);
	return 0;

rollback:
	/* Only a failed original restore makes a connector terminally lost. */
	while (attached) {
		i = --attached;
		if (ops->detach(ctx, i, true) && ops->retained &&
		    ops->retained(ctx, i, true))
			ops->publish(ctx, i, false);
	}
	for (n = 0; n < detached; n++) {
		i = ops->retained ? detached - n - 1 : n;
		/* A rejected release leaves the selected route where it was. */
		if (ops->retained &&
		    (ops->retained(ctx, i, true) || ops->retained(ctx, i, false)))
			continue;
		if (ops->attach(ctx, i, true))
			ops->lost(ctx, i);
		else
			ops->publish(ctx, i, true);
	}
	return ret;
}
EXPORT_SYMBOL_GPL(dcp_fabric_follow_execute);

unsigned int dcp_fabric_deactivate_steps(int error, bool selected, bool fixed_live,
					 enum dcp_fabric_deactivate_step steps[3])
{
	unsigned int count = 0;

	if (error && selected) {
		steps[count++] = DCP_FABRIC_KEEP_OWNER;
	} else {
		steps[count++] = DCP_FABRIC_CLEAR_OWNER;
		if (fixed_live)
			steps[count++] = DCP_FABRIC_CONNECT_FIXED;
	}
	/* Preserve fixed-output effects before discarding the failed plan. */
	if (error)
		steps[count++] = DCP_FABRIC_REPLAN;
	return count;
}
EXPORT_SYMBOL_GPL(dcp_fabric_deactivate_steps);

void dcp_fabric_resume_steps(enum dcp_fabric_resume_step steps[2])
{
	steps[0] = DCP_FABRIC_ENABLE_HPD_IRQ;
	steps[1] = DCP_FABRIC_SAMPLE_HPD;
}
EXPORT_SYMBOL_GPL(dcp_fabric_resume_steps);

unsigned int dcp_fabric_fixed_steps(bool has_fixed, bool owned, bool needs_mux,
				    enum dcp_fabric_fixed_step steps[2])
{
	if (!has_fixed || owned)
		return 0;
	steps[0] = DCP_FABRIC_RESTORE_PHY;
	if (needs_mux) {
		steps[1] = DCP_FABRIC_SELECT_MUX;
		return 2;
	}
	return 1;
}
EXPORT_SYMBOL_GPL(dcp_fabric_fixed_steps);

u32 dcp_fabric_connector_mask(bool dual_stream, bool bound, bool routed,
			      unsigned int index, u32 candidates)
{
	return !dual_stream && bound && routed ? BIT(index) : candidates;
}
EXPORT_SYMBOL_GPL(dcp_fabric_connector_mask);

u32 dcp_fabric_port_crtc_mask(bool secondary, bool ordered_dual, bool typec_only,
			    u32 mask, u32 candidate)
{
	if (secondary && ordered_dual)
		return typec_only && (!mask || candidate < mask) ? candidate : mask;
	return mask | candidate;
}
EXPORT_SYMBOL_GPL(dcp_fabric_port_crtc_mask);

enum dcp_fabric_attach_action dcp_fabric_attach_action(bool external)
{
	return external ? DCP_FABRIC_ATTACH_WORK : DCP_FABRIC_ATTACH_OOB;
}
EXPORT_SYMBOL_GPL(dcp_fabric_attach_action);

bool dcp_fabric_t6030_link(bool tunnel, bool has_xbar, bool t6030_dpin)
{
	return tunnel && has_xbar && t6030_dpin;
}
EXPORT_SYMBOL_GPL(dcp_fabric_t6030_link);

bool dcp_fabric_merged_fits(unsigned int displays, unsigned int extra,
			    unsigned int engines)
{
	return displays && extra && displays < engines &&
	       extra < engines - displays;
}
EXPORT_SYMBOL_GPL(dcp_fabric_merged_fits);

MODULE_DESCRIPTION("Apple display fabric decisions");
MODULE_LICENSE("Dual MIT/GPL");
