/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef __APPLE_DCP_FABRIC_EFFECTS_H__
#define __APPLE_DCP_FABRIC_EFFECTS_H__

#include "dcp-fabric-core.h"

/* HDMI HPD is taken as settled once it has held for this long. */
#define DCP_HDMI_HPD_DEBOUNCE_MS	500

/* Effect executors shared by the driver and KUnit's fake hardware. */
static inline void dcp_fabric_run_capacity(bool available, void (*notify)(void *ctx),
					   void *ctx)
{
	if (available)
		notify(ctx);
}

static inline bool dcp_fabric_hdmi_settle_enabled(bool fixed, unsigned int routes, bool dual)
{
	return fixed && routes && !dual;
}

struct dcp_fabric_resume_ops {
	void (*enable_irq)(void *ctx);
	void (*sample)(void *ctx);
};

static inline void dcp_fabric_run_resume(const struct dcp_fabric_resume_ops *ops,
					 void *ctx)
{
	enum dcp_fabric_resume_step steps[2];
	unsigned int i;

	dcp_fabric_resume_steps(steps);
	for (i = 0; i < 2; i++) {
		switch (steps[i]) {
		case DCP_FABRIC_ENABLE_HPD_IRQ:
			ops->enable_irq(ctx);
			break;
		case DCP_FABRIC_SAMPLE_HPD:
			ops->sample(ctx);
			break;
		}
	}
}

struct dcp_fabric_resume_sample_ops {
	u64 (*edge)(void *ctx);
	int (*read_hpd)(void *ctx);
	bool (*sample)(void *ctx, u64 generation, int level);
};

static inline void
dcp_fabric_run_resume_sample(bool enabled,
			     const struct dcp_fabric_resume_sample_ops *ops, void *ctx)
{
	u64 generation;
	int level;

	if (!enabled)
		return;
	generation = ops->edge(ctx);
	level = ops->read_hpd(ctx);

	ops->sample(ctx, generation, level);
}

struct dcp_fabric_fixed_ops {
	void (*restore_phy)(void *ctx);
	int (*select_mux)(void *ctx);
};

static inline int dcp_fabric_run_fixed(bool has_fixed, bool owned, bool needs_mux,
				       const struct dcp_fabric_fixed_ops *ops, void *ctx)
{
	enum dcp_fabric_fixed_step steps[2];
	unsigned int count, i;
	int ret;

	count = dcp_fabric_fixed_steps(has_fixed, owned, needs_mux, steps);
	for (i = 0; i < count; i++) {
		switch (steps[i]) {
		case DCP_FABRIC_RESTORE_PHY:
			ops->restore_phy(ctx);
			break;
		case DCP_FABRIC_SELECT_MUX:
			ret = ops->select_mux(ctx);
			if (ret)
				return ret;
			break;
		}
	}
	return 0;
}

struct dcp_fabric_hdmi_ops {
	bool (*borrowed)(void *ctx);
	bool (*keep_order)(void *ctx);
	bool (*dual_stream)(void *ctx);
	int (*read_hpd)(void *ctx);
	void (*wait)(void *ctx, unsigned int ms);
	void (*rebalance)(void *ctx);
	void (*waiting)(void *ctx);
	void (*observed)(void *ctx, bool high, bool debounced);
	bool (*connect_fixed)(void *ctx);
};

/* Return the last fixed HPD sample, or a negative value if unavailable. */
static inline int dcp_fabric_run_hdmi(const struct dcp_fabric_hdmi_ops *ops,
				       void *ctx, bool from_irq)
{
	int connected;

	if (ops->borrowed(ctx)) {
		if (ops->keep_order(ctx) && ops->read_hpd(ctx) > 0) {
			ops->wait(ctx, DCP_HDMI_HPD_DEBOUNCE_MS);
			if (ops->read_hpd(ctx) > 0)
				ops->rebalance(ctx);
		} else if (!ops->dual_stream(ctx) && ops->read_hpd(ctx) > 0) {
			ops->waiting(ctx);
		}
		return -1;
	}
	connected = ops->read_hpd(ctx);
	if (connected < 0)
		return connected;
	ops->observed(ctx, connected, false);
	if (connected) {
		ops->wait(ctx, DCP_HDMI_HPD_DEBOUNCE_MS);
		connected = ops->read_hpd(ctx);
		if (connected < 0)
			return connected;
		ops->observed(ctx, connected, true);
	}
	/*
	 * A fixed GPIO can fall after debounce but before AP HPD.
	 * Propagate that low only if the request was released. The worker
	 * keeps the confirmed high so it cannot trigger itself on failure.
	 */
	if (connected && ops->connect_fixed(ctx) && from_irq)
		return 0;
	return connected;
}

struct dcp_fabric_deactivate_ops {
	int (*deactivate)(void *ctx);
	bool (*selected)(void *ctx);
	bool (*fixed_live)(void *ctx);
	void (*keep_owner)(void *ctx);
	void (*clear_owner)(void *ctx);
	void (*connect_fixed)(void *ctx);
};

struct dcp_fabric_reclaim_ops {
	int (*release)(void *ctx);
	bool (*retained)(void *ctx);
	void (*unplug)(void *ctx);
	void (*connect_hdmi)(void *ctx);
	int (*activate)(void *ctx, bool restore);
	void (*publish)(void *ctx, bool restore);
	void (*lost)(void *ctx);
};

/* A failed handoff must restore the old display or report its loss. */
static inline int
dcp_fabric_reclaim_execute(const struct dcp_fabric_reclaim_ops *ops, void *ctx)
{
	int ret = ops->release(ctx);

	if (ret && ops->retained && ops->retained(ctx))
		return ret;
	ops->unplug(ctx);
	if (!ret) {
		ops->connect_hdmi(ctx);
		ret = ops->activate(ctx, false);
		if (!ret) {
			ops->publish(ctx, false);
			return 0;
		}
	}
	if (!ops->activate(ctx, true))
		ops->publish(ctx, true);
	else
		ops->lost(ctx);
	return ret;
}

/* True discards the cached remainder and re-enters with a new snapshot. */
static inline bool
dcp_fabric_run_deactivate(const struct dcp_fabric_deactivate_ops *ops, void *ctx)
{
	enum dcp_fabric_deactivate_step steps[3];
	unsigned int count, i;
	int ret = ops->deactivate(ctx);
	bool selected = ops->selected(ctx);
	bool fixed_live = !(ret && selected) && ops->fixed_live(ctx);

	count = dcp_fabric_deactivate_steps(ret, selected, fixed_live, steps);
	for (i = 0; i < count; i++) {
		switch (steps[i]) {
		case DCP_FABRIC_KEEP_OWNER:
			ops->keep_owner(ctx);
			break;
		case DCP_FABRIC_CLEAR_OWNER:
			ops->clear_owner(ctx);
			break;
		case DCP_FABRIC_CONNECT_FIXED:
			ops->connect_fixed(ctx);
			break;
		case DCP_FABRIC_REPLAN:
			return true;
		}
	}
	return false;
}

struct dcp_fabric_rebalance_ops {
	void (*plan)(void *ctx);
	void *(*first)(void *ctx);
	void *(*next)(void *ctx, void *port);
	bool (*deactivate)(void *ctx, void *port);
	bool (*activate)(void *ctx, void *port);
};

static inline void
dcp_fabric_run_rebalance(const struct dcp_fabric_rebalance_ops *ops, void *ctx)
{
	unsigned int attempts;
	void *port;

	for (attempts = 0; ; attempts++) {
		ops->plan(ctx);
		if (attempts == 2)
			return;
		for (port = ops->first(ctx); port; port = ops->next(ctx, port))
			if (ops->deactivate(ctx, port))
				break;
		if (port)
			continue;
		for (port = ops->first(ctx); port; port = ops->next(ctx, port))
			if (ops->activate(ctx, port))
				break;
		if (!port)
			return;
	}
}

static inline bool dcp_fabric_has_available_routes(bool has_container,
						   unsigned int available_children)
{
	return has_container && available_children > 0;
}

static inline int dcp_fabric_run_probe(bool has_routes,
				       int (*register_routes)(void *ctx), void *ctx)
{
	return has_routes ? register_routes(ctx) : 0;
}

struct dcp_fabric_attach_ops {
	int (*candidate)(void *ctx);
	int (*activate)(void *ctx);
	void (*rollback)(void *ctx);
	void (*claim)(void *ctx);
	bool (*external)(void *ctx);
	bool (*has_connector)(void *ctx);
	void (*queue_reconnect)(void *ctx);
	void (*connect_oob)(void *ctx);
};

static inline int dcp_fabric_run_attach(const struct dcp_fabric_attach_ops *ops,
					void *ctx)
{
	int ret = ops->candidate(ctx);

	if (ret)
		return ret;
	ret = ops->activate(ctx);
	if (ret) {
		ops->rollback(ctx);
		return ret;
	}
	ops->claim(ctx);
	if (dcp_fabric_attach_action(ops->external(ctx)) == DCP_FABRIC_ATTACH_WORK)
		ops->queue_reconnect(ctx);
	else if (ops->has_connector(ctx))
		ops->connect_oob(ctx);
	return 0;
}

static inline int
dcp_fabric_run_request(const struct dcp_fabric_port *ports, unsigned long key,
		       unsigned int dpin,
		       int (*dispatch)(void *ctx, const struct dcp_fabric_port *port),
		       void *ctx)
{
	const struct dcp_fabric_port *port;
	int ret = dcp_fabric_tunnel_request(ports, key, dpin, &port);

	return ret ? ret : dispatch(ctx, port);
}

struct dcp_fabric_link_ops {
	bool (*has_xbar)(void *ctx);
	bool (*tunnel)(void *ctx);
	bool (*t6020_xbar)(void *ctx);
	bool (*t6030_soc)(void *ctx);
	void (*record_soc)(void *ctx, bool t6030);
};

static inline bool dcp_fabric_run_t6030_link(const struct dcp_fabric_link_ops *ops,
					     void *ctx)
{
	bool t6030;

	if (!ops->has_xbar(ctx))
		return false;
	t6030 = ops->t6030_soc(ctx) && ops->t6020_xbar(ctx);
	ops->record_soc(ctx, t6030);
	return dcp_fabric_t6030_link(ops->tunnel(ctx), true, t6030);
}

/*
 * HPD high on a direct route whose earlier HPD low the firmware did not
 * acknowledge: the port kept its HPD and its route, while the host already
 * let the display go (@pending). The sink is a new one. Finish that release
 * first, or the sink is never connected; until the firmware acknowledges it,
 * the port keeps its HPD and its route, and the next update tries again.
 */
static inline int dcp_fabric_finish_unplug(bool *port_hpd, bool pending,
					   int (*unplug)(void *ctx), void *ctx)
{
	int ret;

	if (!*port_hpd || !pending)
		return 0;
	ret = unplug(ctx);
	if (!ret)
		*port_hpd = false;
	return ret;
}

/*
 * Whether a release is pending after a drop that returned @ret: only a
 * physical unplug (@unplugged) the firmware refused leaves one, any drop it
 * acknowledges ends it. A logical drop it refused, such as the relink's,
 * leaves it as it was: its display stays attached.
 */
static inline bool dcp_fabric_unplug_pending(bool pending, bool unplugged, int ret)
{
	return unplugged ? ret != 0 : pending && ret;
}

/* Only the drop itself, which starts a new generation, came since @before. */
static inline bool dcp_fabric_drop_only(u64 before, u64 now)
{
	return now == before + 1;
}

struct dcp_fabric_sink_irq_ops {
	u64 (*generation)(void *ctx);
	int (*forward)(void *ctx);
	int (*drop)(void *ctx);
	/* Connect the attachment of @generation, unless it was revoked. */
	int (*connect)(void *ctx, u64 generation);
	void (*reattach)(void *ctx, u64 generation, int error);
};

/*
 * A sink's IRQ_HPD the firmware did not take: connect the display anew. If
 * the firmware keeps the link through the drop, or the connect fails, the
 * display is still attached: reattach it, unless a detach or another
 * attachment came since the IRQ, so that its recovery may release the link
 * and connect it, and report the failure. The attachment is sampled before
 * the IRQ is forwarded, so that one revoked meanwhile is not restored.
 */
static inline int dcp_fabric_run_sink_irq(const struct dcp_fabric_sink_irq_ops *ops,
					  void *ctx)
{
	u64 generation = ops->generation(ctx);
	int ret = ops->forward(ctx);

	if (!ret)
		return 0;
	ret = ops->drop(ctx);
	if (!ret)
		ret = ops->connect(ctx, generation);
	if (ret)
		ops->reattach(ctx, generation, ret);
	return ret;
}

#endif /* __APPLE_DCP_FABRIC_EFFECTS_H__ */
