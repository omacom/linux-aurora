// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Included by dcp-fabric.c to exercise its connector publication paths. */
#include <kunit/device.h>
#include <kunit/of.h>
#include <kunit/platform_device.h>
#include <kunit/test.h>

OF_OVERLAY_DECLARE(dcp_route_supplier_test);

struct dcp_topology_test {
	struct apple_dcp_typec_port port[3];
	struct apple_dcp_typec_route route[3][2];
	struct apple_connector connector[3][2];
	struct drm_encoder encoder[3][2];
	struct apple_dcp dcp[2];
	struct apple_crtc crtc[2];
	struct platform_device *pdev[2];
	struct drm_device drm;
};

static bool topology_fixed_crtcs(void)
{
	return true;
}

static void topology_noop(struct work_struct *work)
{
}

static void topology_cleanup(void *data)
{
	struct dcp_topology_test *t = data;
	unsigned int p, i;

	for (i = 0; i < 2; i++)
		cancel_work_sync(&t->dcp[i].tb_event_work);
	for (p = 0; p < 3; p++)
		for (i = 0; i < 2; i++)
			cancel_work_sync(&t->connector[p][i].bl_sync_wq);
}

static struct dcp_topology_test *topology_init(struct kunit *test)
{
	struct dcp_topology_test *t;
	unsigned int p, i;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	kunit_activate_static_stub(test, dcp_typec_fixed_crtcs, topology_fixed_crtcs);
	for (i = 0; i < 2; i++) {
		struct apple_dcp *dcp = &t->dcp[i];

		t->pdev[i] = kunit_platform_device_alloc(test, "dcp-topology",
							 PLATFORM_DEVID_AUTO);
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->pdev[i]);
		KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, t->pdev[i]), 0);
		platform_set_drvdata(t->pdev[i], dcp);
		dcp->dev = &t->pdev[i]->dev;
		dcp->crtc = &t->crtc[i];
		t->crtc[i].base.index = 1 + 2 * i;
		t->crtc[i].base.dev = &t->drm;
		dcp->fixed_connector_type = DRM_MODE_CONNECTOR_USB;
		mutex_init(&dcp->tb_event_lock);
		mutex_init(&dcp->tb_lock);
		mutex_init(&dcp->external_lock);
		mutex_init(&dcp->modes_lock);
		spin_lock_init(&dcp->metadata.lock);
		INIT_WORK(&dcp->tb_event_work, topology_noop);
	}
	for (p = 0; p < 3; p++) {
		INIT_LIST_HEAD(&t->port[p].routes);
		for (i = 0; i < 2; i++) {
			struct apple_connector *connector = &t->connector[p][i];
			struct apple_dcp_typec_route *route = &t->route[p][i];

			route->dcp = &t->dcp[i];
			route->port = &t->port[p];
			list_add_tail(&route->port_link, &t->port[p].routes);
			connector->base.dev = &t->drm;
			connector->port_encoder = &t->encoder[p][i];
			connector->candidate_crtcs = drm_crtc_mask(&t->crtc[i].base);
			t->encoder[p][i].possible_crtcs = connector->candidate_crtcs;
			apple_connector_edid_init(connector);
			INIT_WORK(&connector->bl_sync_wq, topology_noop);
		}
	}
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, topology_cleanup, t), 0);
	return t;
}

/* The DP IN ordinal must never choose the connector on fixed-CRTC ports. */
static void topology_pipeline_identity_test(struct kunit *test)
{
	struct dcp_topology_test *t = topology_init(test);
	unsigned int p, i, dpin;

	guard(mutex)(&dcp_typec_fabric_lock);
	for (p = 0; p < 3; p++) {
		for (i = 0; i < 2; i++) {
			struct apple_dcp_typec_route *route = &t->route[p][i];
			struct apple_connector *connector = &t->connector[p][i];

			dcp_typec_port_bind_connector(&t->port[p], false, connector, t->pdev[i]);
			KUNIT_EXPECT_PTR_EQ(test, connector->dcp, NULL);
			KUNIT_EXPECT_FALSE(test, dcp_typec_narrows(&t->dcp[i]));
			for (dpin = 0; dpin < DCP_FABRIC_DPIN_MAX; dpin++) {
				route->tunnel_dpin = dpin;
				KUNIT_EXPECT_PTR_EQ(test,
						    dcp_typec_route_connector(route, true),
						    connector);
				KUNIT_EXPECT_PTR_EQ(test,
						    dcp_typec_route_connector(route, false),
						    connector);
			}
		}
	}
}

/* Boot adoption and replug can put either tunnel slot on either processor. */
static void topology_adopt_release_test(struct kunit *test)
{
	struct dcp_topology_test *t = topology_init(test);
	unsigned int p, i;

	guard(mutex)(&dcp_typec_fabric_lock);
	for (p = 0; p < 3; p++) {
		for (i = 0; i < 2; i++) {
			struct apple_dcp_typec_route *route = &t->route[p][i];
			struct apple_connector *connector = &t->connector[p][i];
			u32 mask = connector->port_encoder->possible_crtcs;

			/* Opposite of the connector creation order, as after replug. */
			t->port[p].owner = &t->route[p][1];
			t->port[p].secondary_owner = &t->route[p][0];
			t->dcp[i].active_typec_route = route;
			dcp_typec_port_bind_connector(&t->port[p], false, connector, t->pdev[i]);
			KUNIT_EXPECT_PTR_EQ(test, t->dcp[i].typec_connector, connector);
			KUNIT_EXPECT_PTR_EQ(test, connector->dcp, t->pdev[i]);
			KUNIT_EXPECT_EQ(test, connector->port_encoder->possible_crtcs, mask);
			connector->connected = true;
			/* The hardware has acknowledged release before this retry. */
			route->deactivate_xbar_done = true;
			KUNIT_ASSERT_EQ(test, dcp_typec_route_deactivate(route), 0);
			KUNIT_EXPECT_FALSE(test, connector->connected);
			KUNIT_EXPECT_PTR_EQ(test, connector->dcp, NULL);
			KUNIT_EXPECT_PTR_EQ(test, t->dcp[i].typec_connector, NULL);
			KUNIT_EXPECT_EQ(test, connector->port_encoder->possible_crtcs, mask);
			KUNIT_EXPECT_PTR_EQ(test, route->connector, connector);
		}
		t->port[p].owner = NULL;
		t->port[p].secondary_owner = NULL;
	}
}

static void topology_unbind_test(struct kunit *test)
{
	struct dcp_topology_test *t = topology_init(test);
	unsigned int p, i;

	guard(mutex)(&dcp_typec_fabric_lock);
	for (p = 0; p < 3; p++) {
		for (i = 0; i < 2; i++)
			dcp_typec_port_bind_connector(&t->port[p], false,
						      &t->connector[p][i], t->pdev[i]);
		dcp_typec_port_unlink(&t->port[p], &t->drm);
		for (i = 0; i < 2; i++)
			KUNIT_EXPECT_PTR_EQ(test, t->route[p][i].connector, NULL);
	}
}

/* The J714s's display fabric: three ports, three pipelines, the second tunnel-only */
enum { TOPO_RIGHT, TOPO_LEFT_FRONT, TOPO_LEFT_BACK, TOPO_PORTS };
enum { TOPO_DCPEXT0, TOPO_DCPEXT1, TOPO_DCPEXT2, TOPO_PIPES };
#define TOPO_PAIR(port, pipe)	((port) * TOPO_PIPES + (pipe))

struct topology_j714s {
	struct apple_dcp_typec_port port[TOPO_PORTS];
	struct apple_dcp_typec_route route[TOPO_PORTS][TOPO_PIPES];
	struct apple_dcp dcp[TOPO_PIPES];
	struct platform_device *pdev[TOPO_PIPES];
	unsigned int first;
	/* The passes the ports already registered (a real J714s's) take */
	unsigned int passes;
};

static void topology_j714s_unlist(void *data)
{
	struct topology_j714s *t = data;
	unsigned int p;

	guard(mutex)(&dcp_typec_fabric_lock);
	for (p = 0; p < TOPO_PORTS; p++)
		list_del(&t->port[p].link);
}

static struct topology_j714s *topology_j714s_init(struct kunit *test)
{
	struct topology_j714s *t;
	unsigned int p, i;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	kunit_activate_static_stub(test, dcp_typec_fixed_crtcs, topology_fixed_crtcs);
	for (i = 0; i < TOPO_PIPES; i++) {
		t->pdev[i] = kunit_platform_device_alloc(test, "dcp-j714s", PLATFORM_DEVID_AUTO);
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->pdev[i]);
		t->dcp[i].dev = &t->pdev[i]->dev;
	}
	t->first = dcp_typec_nr_ports();
	t->passes = dcp_typec_nr_passes();
	scoped_guard(mutex, &dcp_typec_fabric_lock) {
		for (p = 0; p < TOPO_PORTS; p++) {
			INIT_LIST_HEAD(&t->port[p].routes);
			for (i = 0; i < TOPO_PIPES; i++) {
				struct apple_dcp_typec_route *route = &t->route[p][i];

				route->dcp = &t->dcp[i];
				route->port = &t->port[p];
				route->core.tunnel_only = i == TOPO_DCPEXT1;
				list_add_tail(&route->port_link, &t->port[p].routes);
			}
			list_add_tail(&t->port[p].link, &dcp_typec_ports);
		}
	}
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, topology_j714s_unlist, t), 0);
	return t;
}

/*
 * Lists the connectors of the first @nr_ports ports in
 * apple_probe_typec_ports()'s order, as TOPO_PAIR(port, pipeline), and
 * returns how many. It mirrors that loop: passes outermost, then pipelines
 * (dcp[idx / nr_ports]), then ports (idx % nr_ports).
 */
static unsigned int topology_connector_order(struct topology_j714s *t, unsigned int nr_ports,
					     unsigned int *order)
{
	unsigned int pass, i, p, n = 0;

	for (pass = 0; pass < dcp_typec_nr_passes(); pass++)
		for (i = 0; i < TOPO_PIPES; i++)
			for (p = 0; p < nr_ports; p++)
				if (dcp_typec_port_has_candidate(t->first + p, t->pdev[i]) &&
				    dcp_typec_port_pass(t->first + p, t->pdev[i]) == pass)
					order[n++] = TOPO_PAIR(p, i);
	return n;
}

/* The passes with @passes needed by the fixture's own routes */
static unsigned int topology_passes(struct topology_j714s *t, unsigned int passes)
{
	return max(t->passes, passes);
}

/*
 * The J714s's connector names: DP-1..DP-6 for the right and left-front ports
 * as before the left-back port was added, whose routes are in connector group
 * 1 and get DP-7..DP-9. In group 0 they would take DP-3 and push the rest on.
 */
static void topology_connector_group_test(struct kunit *test)
{
	static const unsigned int two_ports[] = {
		TOPO_PAIR(TOPO_RIGHT, TOPO_DCPEXT0),		/* DP-1 */
		TOPO_PAIR(TOPO_LEFT_FRONT, TOPO_DCPEXT0),	/* DP-2 */
		TOPO_PAIR(TOPO_RIGHT, TOPO_DCPEXT2),		/* DP-3 */
		TOPO_PAIR(TOPO_LEFT_FRONT, TOPO_DCPEXT2),	/* DP-4 */
		TOPO_PAIR(TOPO_RIGHT, TOPO_DCPEXT1),		/* DP-5 */
		TOPO_PAIR(TOPO_LEFT_FRONT, TOPO_DCPEXT1),	/* DP-6 */
	};
	static const unsigned int three_ports[] = {
		TOPO_PAIR(TOPO_RIGHT, TOPO_DCPEXT0),
		TOPO_PAIR(TOPO_LEFT_FRONT, TOPO_DCPEXT0),
		TOPO_PAIR(TOPO_RIGHT, TOPO_DCPEXT2),
		TOPO_PAIR(TOPO_LEFT_FRONT, TOPO_DCPEXT2),
		TOPO_PAIR(TOPO_RIGHT, TOPO_DCPEXT1),
		TOPO_PAIR(TOPO_LEFT_FRONT, TOPO_DCPEXT1),
		TOPO_PAIR(TOPO_LEFT_BACK, TOPO_DCPEXT0),	/* DP-7 */
		TOPO_PAIR(TOPO_LEFT_BACK, TOPO_DCPEXT2),	/* DP-8 */
		TOPO_PAIR(TOPO_LEFT_BACK, TOPO_DCPEXT1),	/* DP-9 */
	};
	struct topology_j714s *t = topology_j714s_init(test);
	unsigned int order[TOPO_PORTS * TOPO_PIPES], i, n;

	/* Everything in group 0: two passes */
	KUNIT_EXPECT_EQ(test, dcp_typec_nr_passes(), topology_passes(t, 2));
	n = topology_connector_order(t, 2, order);
	KUNIT_ASSERT_EQ(test, n, ARRAY_SIZE(two_ports));
	KUNIT_EXPECT_MEMEQ(test, order, two_ports, sizeof(two_ports));

	/* The left-back port in group 0 too: its first pair would be DP-3 */
	n = topology_connector_order(t, 3, order);
	KUNIT_ASSERT_EQ(test, n, ARRAY_SIZE(three_ports));
	KUNIT_EXPECT_EQ(test, order[2], TOPO_PAIR(TOPO_LEFT_BACK, TOPO_DCPEXT0));

	/* In group 1, as the J714s DT has it */
	for (i = 0; i < TOPO_PIPES; i++)
		t->route[TOPO_LEFT_BACK][i].connector_group = 1;
	KUNIT_EXPECT_EQ(test, dcp_typec_nr_passes(), topology_passes(t, 4));
	KUNIT_EXPECT_EQ(test, dcp_typec_port_pass(t->first + TOPO_LEFT_BACK,
						  t->pdev[TOPO_DCPEXT0]), 2);
	KUNIT_EXPECT_EQ(test, dcp_typec_port_pass(t->first + TOPO_LEFT_BACK,
						  t->pdev[TOPO_DCPEXT1]), 3);
	/* A port's shared connector (no fixed CRTCs) takes its group's first pass */
	KUNIT_EXPECT_EQ(test, dcp_typec_port_pass(t->first + TOPO_LEFT_BACK, NULL), 2);
	KUNIT_EXPECT_EQ(test, dcp_typec_port_pass(t->first + TOPO_RIGHT, NULL), 0);
	n = topology_connector_order(t, 3, order);
	KUNIT_ASSERT_EQ(test, n, ARRAY_SIZE(three_ports));
	KUNIT_EXPECT_MEMEQ(test, order, three_ports, sizeof(three_ports));

	/* A later group adds passes; the order is the same */
	for (i = 0; i < TOPO_PIPES; i++)
		t->route[TOPO_LEFT_BACK][i].connector_group = 3;
	KUNIT_EXPECT_EQ(test, dcp_typec_nr_passes(), topology_passes(t, 8));
	n = topology_connector_order(t, 3, order);
	KUNIT_ASSERT_EQ(test, n, ARRAY_SIZE(three_ports));
	KUNIT_EXPECT_MEMEQ(test, order, three_ports, sizeof(three_ports));
}

static void topology_route_supplier_put(void *data)
{
	struct device *dev = data;

	of_node_put(dev->of_node);
	dev->of_node = NULL;
}

/*
 * Only a route whose PHY or crossbar node is disabled is skipped. A missing
 * or malformed entry counts as available, so that its lookup fails the probe.
 */
static void topology_route_supplier_test(struct kunit *test)
{
	struct device *dev;

	KUNIT_ASSERT_EQ(test, 0, of_overlay_apply_kunit(test, dcp_route_supplier_test));
	dev = kunit_device_register(test, "dcp-route-supplier");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dev->of_node = of_find_node_by_path("/dcp-route-supplier-test/dcp");
	KUNIT_ASSERT_NOT_NULL(test, dev->of_node);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, topology_route_supplier_put, dev), 0);

	KUNIT_EXPECT_TRUE(test, dcp_typec_route_supplier_available(dev, "phys", "#phy-cells",
								   "phy-names", "typec0"));
	KUNIT_EXPECT_FALSE(test, dcp_typec_route_supplier_available(dev, "phys", "#phy-cells",
								    "phy-names", "typec1"));
	/* No such name, and no crossbar entry for typec2: the lookups report those */
	KUNIT_EXPECT_TRUE(test, dcp_typec_route_supplier_available(dev, "phys", "#phy-cells",
								   "phy-names", "typec4"));
	KUNIT_EXPECT_TRUE(test, dcp_typec_route_supplier_available(dev, "mux-controls",
								   "#mux-control-cells",
								   "mux-control-names", "typec2"));
	KUNIT_EXPECT_TRUE(test, dcp_typec_route_supplier_available(dev, "mux-controls",
								   "#mux-control-cells",
								   "mux-control-names", "typec1"));

	/*
	 * The per-route decision a failsafe dcpext's supplier preflight
	 * (dcp_ext_route_suppliers()) and route registration share
	 */
	KUNIT_EXPECT_NULL(test, dcp_typec_route_supplier_disabled(dev, "typec0"));
	KUNIT_EXPECT_STREQ(test, dcp_typec_route_supplier_disabled(dev, "typec1") ?: "",
			   "DP PHY");
	KUNIT_EXPECT_NULL(test, dcp_typec_route_supplier_disabled(dev, "typec2"));
	KUNIT_EXPECT_STREQ(test, dcp_typec_route_supplier_disabled(dev, "typec3") ?: "",
			   "display crossbar");

	/* Available suppliers: the route is not skipped, and nothing is changed */
	KUNIT_EXPECT_NULL(test, dcp_typec_route_skip(dev, dev->of_node, "typec0"));
	KUNIT_EXPECT_NULL(test, dcp_typec_route_skip(dev, dev->of_node, "typec2"));
	KUNIT_EXPECT_TRUE(test, of_device_is_available(dev->of_node));
}

static void topology_route_node_put(void *data)
{
	of_node_put(data);
}

/*
 * A route whose PHY is disabled is skipped and disabled itself, so its port
 * stops waiting for it. The changeset is reverted, for the overlay's removal.
 */
static void topology_route_skip_test(struct kunit *test)
{
	struct device_node *route_np;
	struct of_changeset *cs;
	struct device *dev;

	KUNIT_ASSERT_EQ(test, 0, of_overlay_apply_kunit(test, dcp_route_supplier_test));
	dev = kunit_device_register(test, "dcp-route-skip");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dev->of_node = of_find_node_by_path("/dcp-route-supplier-test/dcp");
	KUNIT_ASSERT_NOT_NULL(test, dev->of_node);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, topology_route_supplier_put, dev), 0);
	route_np = of_find_node_by_path("/dcp-route-supplier-test/dcp/typec-routes/route@1");
	KUNIT_ASSERT_NOT_NULL(test, route_np);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, topology_route_node_put, route_np), 0);
	KUNIT_ASSERT_TRUE(test, of_device_is_available(route_np));

	cs = dcp_typec_route_skip(dev, route_np, "typec1");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, cs);
	KUNIT_EXPECT_FALSE(test, of_device_is_available(route_np));

	/* A changeset still applied must not be destroyed */
	KUNIT_ASSERT_EQ(test, of_changeset_revert(cs), 0);
	of_changeset_destroy(cs);
	kfree(cs);
	KUNIT_EXPECT_TRUE(test, of_device_is_available(route_np));
}

/*
 * apple_typec_port_rgb8_only(): a Type-C port is 8-bit RGB only if one of
 * the pipelines in scope (all of them, or only @pipeline) is a candidate for
 * the port and runs the native26 (ext26) IOMFB method set.
 */
enum { RGB8_PLAIN, RGB8_EXT26, RGB8_NODATA, RGB8_PIPES };
enum { RGB8_BOTH, RGB8_PLAIN_ONLY, RGB8_NODATA_EXT26, RGB8_NONE, RGB8_PORTS };

struct topology_rgb8 {
	struct apple_dcp_typec_port port[RGB8_PORTS];
	struct apple_dcp_typec_route route[RGB8_PORTS][2];
	struct apple_dcp dcp[RGB8_PIPES];
	struct platform_device *pdev[RGB8_PIPES];
	unsigned int first;
};

static void topology_rgb8_unlist(void *data)
{
	struct topology_rgb8 *t = data;
	unsigned int p;

	guard(mutex)(&dcp_typec_fabric_lock);
	for (p = 0; p < RGB8_PORTS; p++)
		list_del(&t->port[p].link);
}

static void topology_rgb8_route(struct topology_rgb8 *t, unsigned int p,
				unsigned int slot, unsigned int pipe)
{
	struct apple_dcp_typec_route *route = &t->route[p][slot];

	route->dcp = &t->dcp[pipe];
	route->port = &t->port[p];
	list_add_tail(&route->port_link, &t->port[p].routes);
}

static struct topology_rgb8 *topology_rgb8_init(struct kunit *test)
{
	struct topology_rgb8 *t;
	unsigned int p, i;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	for (i = 0; i < RGB8_PIPES; i++) {
		t->pdev[i] = kunit_platform_device_alloc(test, "dcp-rgb8",
							 PLATFORM_DEVID_AUTO);
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->pdev[i]);
		KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, t->pdev[i]), 0);
		t->dcp[i].dev = &t->pdev[i]->dev;
		if (i != RGB8_NODATA)
			platform_set_drvdata(t->pdev[i], &t->dcp[i]);
	}
	t->dcp[RGB8_EXT26].hw.iomfb_method_profile = DCP_IOMFB_METHODS_J613_EXT26;
	/* An ext26 method set that cannot be reached: no drvdata */
	t->dcp[RGB8_NODATA].hw.iomfb_method_profile = DCP_IOMFB_METHODS_J613_EXT26;

	t->first = dcp_typec_nr_ports();
	scoped_guard(mutex, &dcp_typec_fabric_lock) {
		for (p = 0; p < RGB8_PORTS; p++)
			INIT_LIST_HEAD(&t->port[p].routes);
		topology_rgb8_route(t, RGB8_BOTH, 0, RGB8_PLAIN);
		topology_rgb8_route(t, RGB8_BOTH, 1, RGB8_EXT26);
		topology_rgb8_route(t, RGB8_PLAIN_ONLY, 0, RGB8_PLAIN);
		topology_rgb8_route(t, RGB8_NODATA_EXT26, 0, RGB8_NODATA);
		topology_rgb8_route(t, RGB8_NODATA_EXT26, 1, RGB8_EXT26);
		for (p = 0; p < RGB8_PORTS; p++)
			list_add_tail(&t->port[p].link, &dcp_typec_ports);
	}
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, topology_rgb8_unlist, t), 0);
	return t;
}

static void topology_rgb8_only_test(struct kunit *test)
{
	struct topology_rgb8 *t = topology_rgb8_init(test);
	struct platform_device *all[] = {
		t->pdev[RGB8_PLAIN], t->pdev[RGB8_EXT26], t->pdev[RGB8_NODATA],
	};
	struct platform_device *nodata_first[] = {
		t->pdev[RGB8_NODATA], t->pdev[RGB8_PLAIN], t->pdev[RGB8_EXT26],
	};
	struct platform_device *plain = t->pdev[RGB8_PLAIN];
	struct platform_device *ext26 = t->pdev[RGB8_EXT26];
	struct platform_device *nodata = t->pdev[RGB8_NODATA];
	unsigned int both = t->first + RGB8_BOTH;
	unsigned int plain_only = t->first + RGB8_PLAIN_ONLY;
	unsigned int nodata_ext26 = t->first + RGB8_NODATA_EXT26;
	unsigned int none = t->first + RGB8_NONE;

	/* No pipelines at all */
	KUNIT_EXPECT_FALSE(test, apple_typec_port_rgb8_only(all, 0, NULL, both));

	/* Any pipeline: an ext26 candidate after a 10-bit one */
	KUNIT_EXPECT_TRUE(test, apple_typec_port_rgb8_only(all, 3, NULL, both));
	KUNIT_EXPECT_TRUE(test, apple_typec_port_rgb8_only(nodata_first, 3, NULL, both));

	/* One pipeline: only its own method set counts */
	KUNIT_EXPECT_FALSE(test, apple_typec_port_rgb8_only(all, 3, plain, both));
	KUNIT_EXPECT_TRUE(test, apple_typec_port_rgb8_only(all, 3, ext26, both));
	/* A pipeline that is not a candidate for the port */
	KUNIT_EXPECT_FALSE(test, apple_typec_port_rgb8_only(all, 3, ext26, plain_only));

	/* The ext26 pipeline is not a candidate for this port */
	KUNIT_EXPECT_FALSE(test, apple_typec_port_rgb8_only(all, 3, NULL, plain_only));

	/* A candidate without drvdata is skipped, not dereferenced */
	KUNIT_EXPECT_FALSE(test, apple_typec_port_rgb8_only(all, 3, nodata, nodata_ext26));
	KUNIT_EXPECT_TRUE(test, apple_typec_port_rgb8_only(nodata_first, 3, NULL,
							   nodata_ext26));

	/* A port without routes, and one past the last port */
	KUNIT_EXPECT_FALSE(test, apple_typec_port_rgb8_only(all, 3, NULL, none));
	KUNIT_EXPECT_FALSE(test, apple_typec_port_rgb8_only(all, 3, NULL,
							    t->first + RGB8_PORTS));
}

struct topology_hdmi_split_ctx {
	struct apple_dcp dcp;
	struct device *dev;
	bool tracks_sink;
	bool draining;
	bool attached;
	bool ordered_dual_stream;
	int hpd_level;
	int hpd_seq[8];
	unsigned int hpd_seq_len;
	unsigned int hpd_seq_idx;
	int connect_ret;
	unsigned int attaches;
	unsigned int disconnects;
	unsigned int connects;
	unsigned int fixed_connects;
	unsigned int capacity_notifies;
	atomic_t recheck_runs;
};

static struct topology_hdmi_split_ctx *topology_hdmi_ctx;

static void topology_hdmi_recheck_noop(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work),
					     struct apple_dcp, hdmi_recheck_wq);
	struct topology_hdmi_split_ctx *c = container_of(dcp,
							 struct topology_hdmi_split_ctx,
							 dcp);

	atomic_inc(&c->recheck_runs);
}

static bool topology_hdmi_tracks_sink(struct apple_dcp *dcp)
{
	return topology_hdmi_ctx->tracks_sink;
}

static bool topology_hdmi_draining(struct apple_dcp *dcp)
{
	return topology_hdmi_ctx->draining;
}

static void topology_hdmi_attach(struct apple_dcp *dcp)
{
	topology_hdmi_ctx->attaches++;
}

static void topology_hdmi_disconnect(struct apple_dcp *dcp)
{
	topology_hdmi_ctx->disconnects++;
}

static int topology_hdmi_read_hpd(void *ctx)
{
	struct topology_hdmi_split_ctx *c = topology_hdmi_ctx;

	if (c->hpd_seq_idx < c->hpd_seq_len)
		return c->hpd_seq[c->hpd_seq_idx++];
	return c->hpd_level;
}

static void topology_hdmi_wait_stub(void *ctx, unsigned int ms)
{
}

static void topology_hdmi_connect_fixed_stub(void *ctx)
{
	topology_hdmi_ctx->fixed_connects++;
}

static void topology_hdmi_capacity_stub(void *ctx)
{
	topology_hdmi_ctx->capacity_notifies++;
}

static bool topology_hdmi_port_attached(struct apple_dcp *dcp)
{
	return topology_hdmi_ctx->attached;
}

static int topology_hdmi_dptx_connect(struct apple_dcp *dcp, u32 port)
{
	topology_hdmi_ctx->connects++;
	return topology_hdmi_ctx->connect_ret;
}

static bool topology_hdmi_ordered_dual_stream(void)
{
	return topology_hdmi_ctx->ordered_dual_stream;
}

static void topology_hdmi_split_cleanup(void *data)
{
	struct topology_hdmi_split_ctx *c = data;

	cancel_delayed_work_sync(&c->dcp.hdmi_settle_wq);
	cancel_delayed_work_sync(&c->dcp.hdmi_recheck_wq);
	cancel_delayed_work_sync(&c->dcp.external_retry_wq);
	c->dev->of_node = NULL;
	topology_hdmi_ctx = NULL;
}

static struct topology_hdmi_split_ctx *topology_hdmi_split_init(struct kunit *test)
{
	static struct property pipe_compat = {
		.name = "compatible", .value = "apple,t6031-dcpext",
		.length = sizeof("apple,t6031-dcpext"),
	};
	static struct device_node pipe_node = { .properties = &pipe_compat };
	struct topology_hdmi_split_ctx *c = kunit_kzalloc(test, sizeof(*c), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, c);
	c->dev = kunit_device_register(test, "dcp-hdmi-split");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, c->dev);
	c->dev->of_node = &pipe_node;
	c->dcp.dev = c->dev;
	c->dcp.fw_compat = DCP_FIRMWARE_V_14_7;
	c->dcp.external = true;
	c->dcp.external_native = true;
	c->dcp.active = true;
	c->dcp.fixed_connector_type = DRM_MODE_CONNECTOR_HDMIA;
	c->dcp.fixed_phy = (struct phy *)c;
	c->dcp.hdmi_hpd = (struct gpio_desc *)c;
	c->dcp.nr_typec_routes = 1;
	spin_lock_init(&c->dcp.hdmi_presence_lock);
	INIT_DELAYED_WORK(&c->dcp.hdmi_settle_wq, topology_noop);
	INIT_DELAYED_WORK(&c->dcp.hdmi_recheck_wq, topology_hdmi_recheck_noop);
	INIT_DELAYED_WORK(&c->dcp.external_retry_wq, topology_noop);
	topology_hdmi_ctx = c;
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, topology_hdmi_split_cleanup, c), 0);
	kunit_activate_static_stub(test, iomfb_v14_7_split_tracks_sink, topology_hdmi_tracks_sink);
	kunit_activate_static_stub(test, iomfb_v14_7_split_draining, topology_hdmi_draining);
	kunit_activate_static_stub(test, iomfb_v14_7_split_attach, topology_hdmi_attach);
	kunit_activate_static_stub(test, iomfb_v14_7_split_disconnect, topology_hdmi_disconnect);
	kunit_activate_static_stub(test, dcp_hdmi_read_hpd, topology_hdmi_read_hpd);
	kunit_activate_static_stub(test, dcp_hdmi_wait, topology_hdmi_wait_stub);
	kunit_activate_static_stub(test, dcp_hdmi_connect_fixed, topology_hdmi_connect_fixed_stub);
	kunit_activate_static_stub(test, dcp_hdmi_capacity_available, topology_hdmi_capacity_stub);
	kunit_activate_static_stub(test, dcp_hdmi_port_attached, topology_hdmi_port_attached);
	kunit_activate_static_stub(test, dcp_dptx_connect, topology_hdmi_dptx_connect);
	kunit_activate_static_stub(test, dcp_typec_ordered_dual_stream,
				   topology_hdmi_ordered_dual_stream);
	return c;
}

struct topology_hdmi_run_ctx {
	bool borrowed;
	bool keep_order;
	int levels[2];
	unsigned int reads, observed, connects, rebalances, waits;
};

static bool topology_run_borrowed(void *ctx)
{
	struct topology_hdmi_run_ctx *r = ctx;

	return r->borrowed;
}

static bool topology_run_keep_order(void *ctx)
{
	struct topology_hdmi_run_ctx *r = ctx;

	return r->keep_order;
}

static bool topology_run_false(void *ctx)
{
	return false;
}

static int topology_run_read(void *ctx)
{
	struct topology_hdmi_run_ctx *r = ctx;

	return r->levels[r->reads++];
}

static void topology_run_wait(void *ctx, unsigned int ms)
{
}

static void topology_run_rebalance(void *ctx)
{
	struct topology_hdmi_run_ctx *r = ctx;

	r->rebalances++;
}

static void topology_run_waiting(void *ctx)
{
	struct topology_hdmi_run_ctx *r = ctx;

	r->waits++;
}

static void topology_run_observed(void *ctx, bool high, bool debounced)
{
	struct topology_hdmi_run_ctx *r = ctx;

	r->observed++;
}

static void topology_run_connect(void *ctx)
{
	struct topology_hdmi_run_ctx *r = ctx;

	r->connects++;
}

static const struct dcp_fabric_hdmi_ops topology_run_ops = {
	.borrowed = topology_run_borrowed,
	.keep_order = topology_run_keep_order,
	.dual_stream = topology_run_false,
	.read_hpd = topology_run_read,
	.wait = topology_run_wait,
	.rebalance = topology_run_rebalance,
	.waiting = topology_run_waiting,
	.observed = topology_run_observed,
	.connect_fixed = topology_run_connect,
};

/* Negative GPIO reads must abort before observed(), connect_fixed(), rebalance or waiting. */
static void topology_hdmi_negative_read_test(struct kunit *test)
{
	struct topology_hdmi_run_ctx r = { .levels = { -EIO, 1 } };

	KUNIT_EXPECT_FALSE(test, dcp_fabric_run_hdmi(&topology_run_ops, &r));
	KUNIT_EXPECT_EQ(test, r.observed, 0U);
	KUNIT_EXPECT_EQ(test, r.connects, 0U);

	r = (struct topology_hdmi_run_ctx){ .levels = { 1, -EIO } };
	KUNIT_EXPECT_FALSE(test, dcp_fabric_run_hdmi(&topology_run_ops, &r));
	KUNIT_EXPECT_EQ(test, r.observed, 1U);
	KUNIT_EXPECT_EQ(test, r.connects, 0U);

	/* Borrowed branch treats negative GPIO reads as errors, never truthy. */
	r = (struct topology_hdmi_run_ctx){ .borrowed = true, .keep_order = true,
					    .levels = { -EIO, 1 } };
	KUNIT_EXPECT_FALSE(test, dcp_fabric_run_hdmi(&topology_run_ops, &r));
	KUNIT_EXPECT_EQ(test, r.rebalances, 0U);

	r = (struct topology_hdmi_run_ctx){ .borrowed = true, .keep_order = true,
					    .levels = { 1, -EIO } };
	KUNIT_EXPECT_FALSE(test, dcp_fabric_run_hdmi(&topology_run_ops, &r));
	KUNIT_EXPECT_EQ(test, r.rebalances, 0U);

	r = (struct topology_hdmi_run_ctx){ .borrowed = true, .keep_order = false,
					    .levels = { -EIO, 0 } };
	KUNIT_EXPECT_FALSE(test, dcp_fabric_run_hdmi(&topology_run_ops, &r));
	KUNIT_EXPECT_EQ(test, r.waits, 0U);

	r = (struct topology_hdmi_run_ctx){ .levels = { 1, 1 } };
	KUNIT_EXPECT_TRUE(test, dcp_fabric_run_hdmi(&topology_run_ops, &r));
	KUNIT_EXPECT_EQ(test, r.observed, 2U);
	KUNIT_EXPECT_EQ(test, r.connects, 1U);
}

/* Transient -EIO during debounce retains a pending retry even when presence is PRESENT. */
static void topology_hdmi_retry_after_error_test(struct kunit *test)
{
	struct topology_hdmi_split_ctx *c = topology_hdmi_split_init(test);
	unsigned int i;
	int before;

	dcp_hdmi_edge(&c->dcp);
	/* Sample high -> PRESENT, run_hdmi reads high then -EIO on debounce read. */
	c->hpd_seq[0] = 1;
	c->hpd_seq[1] = 1;
	c->hpd_seq[2] = -EIO;
	c->hpd_seq_len = 3;
	c->hpd_seq_idx = 0;
	scoped_guard(mutex, &dcp_typec_fabric_lock)
		KUNIT_EXPECT_FALSE(test, dcp_hdmi_update_locked(&c->dcp));
	KUNIT_EXPECT_EQ(test, c->dcp.hdmi_presence.state, DCP_FABRIC_PRESENT);
	KUNIT_EXPECT_EQ(test, c->attaches, 0U);
	KUNIT_EXPECT_EQ(test, c->fixed_connects, 0U);
	KUNIT_EXPECT_TRUE(test, c->dcp.hdmi_update_pending);

	/* Recheck sees steady high (presence unchanged) and completes the deferred connect. */
	c->hpd_seq_len = 0;
	c->hpd_seq_idx = 0;
	c->hpd_level = 1;
	dcp_hdmi_recheck_work(&c->dcp.hdmi_recheck_wq.work);
	KUNIT_EXPECT_EQ(test, c->attaches, 1U);
	KUNIT_EXPECT_EQ(test, c->fixed_connects, 1U);
	KUNIT_EXPECT_FALSE(test, c->dcp.hdmi_update_pending);
	KUNIT_EXPECT_EQ(test, c->dcp.hdmi_update_retries, 0);

	/* Persistent -EIO exhausts fast retries, then recovers at settle expiry. */
	cancel_delayed_work_sync(&c->dcp.hdmi_recheck_wq);
	dcp_hdmi_edge(&c->dcp);
	c->hpd_level = -EIO;
	scoped_guard(mutex, &dcp_typec_fabric_lock)
		KUNIT_EXPECT_FALSE(test, dcp_hdmi_update_locked(&c->dcp));
	for (i = 0; i < DCP_HDMI_UPDATE_MAX_RETRIES + 2; i++) {
		cancel_delayed_work_sync(&c->dcp.hdmi_recheck_wq);
		dcp_hdmi_recheck_work(&c->dcp.hdmi_recheck_wq.work);
	}
	KUNIT_EXPECT_EQ(test, c->dcp.hdmi_update_retries, DCP_HDMI_UPDATE_MAX_RETRIES);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&c->dcp.hdmi_recheck_wq));
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&c->dcp.hdmi_settle_wq));
	KUNIT_EXPECT_TRUE(test, c->dcp.hdmi_update_pending);

	c->dcp.hdmi_presence.deadline = jiffies - 1;
	c->hpd_level = 1;
	cancel_delayed_work_sync(&c->dcp.hdmi_settle_wq);
	dcp_hdmi_settle_work(&c->dcp.hdmi_settle_wq.work);
	KUNIT_EXPECT_EQ(test, c->dcp.hdmi_presence.state, DCP_FABRIC_PRESENT);
	KUNIT_EXPECT_EQ(test, c->attaches, 2U);
	KUNIT_EXPECT_EQ(test, c->fixed_connects, 2U);
	KUNIT_EXPECT_FALSE(test, c->dcp.hdmi_update_pending);
	KUNIT_EXPECT_EQ(test, c->dcp.hdmi_update_retries, 0);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&c->dcp.hdmi_settle_wq));
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&c->dcp.hdmi_recheck_wq));

	/* Single failed post-IRQ recheck after a masked rising edge recovers on settle expiry. */
	flush_delayed_work(&c->dcp.hdmi_recheck_wq);
	before = atomic_read(&c->recheck_runs);
	dcp_hdmi_edge(&c->dcp);
	c->hpd_level = 0;
	KUNIT_EXPECT_EQ(test, dcp_dp2hdmi_hpd(0, &c->dcp), IRQ_HANDLED);
	KUNIT_EXPECT_FALSE(test, c->dcp.hdmi_update_pending);
	flush_delayed_work(&c->dcp.hdmi_recheck_wq);
	KUNIT_EXPECT_EQ(test, atomic_read(&c->recheck_runs), before + 1);
	c->hpd_level = -EIO;
	dcp_hdmi_recheck_work(&c->dcp.hdmi_recheck_wq.work);
	KUNIT_EXPECT_TRUE(test, c->dcp.hdmi_update_pending);
	KUNIT_EXPECT_EQ(test, c->dcp.hdmi_presence.state, DCP_FABRIC_SETTLING);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&c->dcp.hdmi_recheck_wq));
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&c->dcp.hdmi_settle_wq));

	cancel_delayed_work_sync(&c->dcp.hdmi_settle_wq);
	c->dcp.hdmi_presence.deadline = jiffies - 1;
	c->hpd_level = 1;
	dcp_hdmi_settle_work(&c->dcp.hdmi_settle_wq.work);
	KUNIT_EXPECT_EQ(test, c->dcp.hdmi_presence.state, DCP_FABRIC_PRESENT);
	KUNIT_EXPECT_EQ(test, c->attaches, 3U);
	KUNIT_EXPECT_EQ(test, c->fixed_connects, 3U);
	KUNIT_EXPECT_FALSE(test, c->dcp.hdmi_update_pending);
	KUNIT_EXPECT_EQ(test, c->dcp.hdmi_update_retries, 0);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&c->dcp.hdmi_recheck_wq));

	/* Intermittent -EIO synthesizing recheck edges still respects the fast-retry cap. */
	cancel_delayed_work_sync(&c->dcp.hdmi_recheck_wq);
	dcp_hdmi_edge(&c->dcp);
	c->hpd_level = -EIO;
	scoped_guard(mutex, &dcp_typec_fabric_lock) {
		KUNIT_EXPECT_FALSE(test, dcp_hdmi_update_locked(&c->dcp));
		dcp_hdmi_schedule_retry_locked(&c->dcp);
	}
	for (i = 0; i < DCP_HDMI_UPDATE_MAX_RETRIES + 2; i++) {
		cancel_delayed_work_sync(&c->dcp.hdmi_recheck_wq);
		c->hpd_seq[0] = 1;
		c->hpd_seq[1] = -EIO;
		c->hpd_seq[2] = -EIO;
		c->hpd_seq_len = 3;
		c->hpd_seq_idx = 0;
		dcp_hdmi_recheck_work(&c->dcp.hdmi_recheck_wq.work);
	}
	KUNIT_EXPECT_EQ(test, c->dcp.hdmi_update_retries, DCP_HDMI_UPDATE_MAX_RETRIES);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&c->dcp.hdmi_recheck_wq));
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&c->dcp.hdmi_settle_wq));
	KUNIT_EXPECT_TRUE(test, c->dcp.hdmi_update_pending);

	c->hpd_seq_len = 0;
	c->hpd_seq_idx = 0;
	c->dcp.hdmi_presence.deadline = jiffies - 1;
	c->hpd_level = 1;
	cancel_delayed_work_sync(&c->dcp.hdmi_settle_wq);
	dcp_hdmi_settle_work(&c->dcp.hdmi_settle_wq.work);
	KUNIT_EXPECT_EQ(test, c->dcp.hdmi_presence.state, DCP_FABRIC_PRESENT);
	KUNIT_EXPECT_EQ(test, c->attaches, 4U);
	KUNIT_EXPECT_EQ(test, c->fixed_connects, 4U);
	KUNIT_EXPECT_FALSE(test, c->dcp.hdmi_update_pending);
	KUNIT_EXPECT_EQ(test, c->dcp.hdmi_update_retries, 0);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&c->dcp.hdmi_settle_wq));
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&c->dcp.hdmi_recheck_wq));

	/* Non-settling outputs (ordered dual-stream) also recover via delayed recheck. */
	c->ordered_dual_stream = true;
	KUNIT_EXPECT_FALSE(test, dcp_hdmi_settle_enabled(&c->dcp));
	c->hpd_level = -EIO;
	KUNIT_EXPECT_EQ(test, dcp_dp2hdmi_hpd(0, &c->dcp), IRQ_HANDLED);
	KUNIT_EXPECT_TRUE(test, c->dcp.hdmi_update_pending);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&c->dcp.hdmi_recheck_wq));
	for (i = 0; i < DCP_HDMI_UPDATE_MAX_RETRIES + 2; i++) {
		cancel_delayed_work_sync(&c->dcp.hdmi_recheck_wq);
		dcp_hdmi_recheck_work(&c->dcp.hdmi_recheck_wq.work);
	}
	KUNIT_EXPECT_EQ(test, c->dcp.hdmi_update_retries, DCP_HDMI_UPDATE_MAX_RETRIES);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&c->dcp.hdmi_recheck_wq));
	cancel_delayed_work_sync(&c->dcp.hdmi_recheck_wq);
	c->hpd_level = 1;
	dcp_hdmi_recheck_work(&c->dcp.hdmi_recheck_wq.work);
	KUNIT_EXPECT_EQ(test, c->attaches, 5U);
	KUNIT_EXPECT_EQ(test, c->fixed_connects, 5U);
	KUNIT_EXPECT_FALSE(test, c->dcp.hdmi_update_pending);
	KUNIT_EXPECT_EQ(test, c->dcp.hdmi_update_retries, 0);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&c->dcp.hdmi_recheck_wq));
}

/* Transient HDMI low stays settling while tracked; only presence expiry disconnects. */
static void topology_hdmi_split_presence_test(struct kunit *test)
{
	struct topology_hdmi_split_ctx *c = topology_hdmi_split_init(test);
	u64 gen;

	/* Untracked startup low keeps the immediate ABSENT shortcut. */
	c->tracks_sink = false;
	c->dcp.hdmi_presence_prev = DCP_FABRIC_ABSENT;
	gen = dcp_fabric_presence_edge(&c->dcp.hdmi_presence, jiffies,
				       msecs_to_jiffies(DCP_HDMI_HOLD_MS));
	KUNIT_EXPECT_TRUE(test, dcp_hdmi_sample(&c->dcp, gen, 0));
	KUNIT_EXPECT_EQ(test, c->dcp.hdmi_presence.state, DCP_FABRIC_ABSENT);
	c->attached = false;
	KUNIT_EXPECT_FALSE(test, dcp_hdmi_port_tracked_present(&c->dcp));

	/* Tracked split sink: low enters SETTLING; observed(low) does not disconnect. */
	c->tracks_sink = true;
	c->dcp.hdmi_presence_prev = DCP_FABRIC_ABSENT;
	gen = dcp_fabric_presence_edge(&c->dcp.hdmi_presence, jiffies,
				       msecs_to_jiffies(DCP_HDMI_HOLD_MS));
	KUNIT_EXPECT_TRUE(test, dcp_hdmi_sample(&c->dcp, gen, 0));
	KUNIT_EXPECT_EQ(test, c->dcp.hdmi_presence.state, DCP_FABRIC_SETTLING);
	KUNIT_EXPECT_TRUE(test, dcp_hdmi_port_tracked_present(&c->dcp));
	dcp_hdmi_observed(&c->dcp, false, false);
	KUNIT_EXPECT_EQ(test, c->disconnects, 0U);
	dcp_hdmi_observed(&c->dcp, true, false);
	KUNIT_EXPECT_EQ(test, c->attaches, 0U);
	dcp_hdmi_observed(&c->dcp, true, true);
	KUNIT_EXPECT_EQ(test, c->attaches, 1U);

	/* Presence expiry with persistent low disconnects once and clears pending HDMI. */
	c->dcp.split_hdmi_pending = true;
	c->dcp.hdmi_presence.deadline = jiffies - 1;
	c->hpd_level = 0;
	dcp_hdmi_settle_work(&c->dcp.hdmi_settle_wq.work);
	KUNIT_EXPECT_EQ(test, c->disconnects, 1U);
	KUNIT_EXPECT_EQ(test, c->capacity_notifies, 1U);
	KUNIT_EXPECT_FALSE(test, c->dcp.split_hdmi_pending);
	KUNIT_EXPECT_EQ(test, c->dcp.hdmi_presence.state, DCP_FABRIC_ABSENT);
	KUNIT_EXPECT_FALSE(test, dcp_hdmi_port_tracked_present(&c->dcp));

	/* Expiry seeing high does not disconnect or notify capacity. */
	gen = dcp_fabric_presence_edge(&c->dcp.hdmi_presence, jiffies,
				       msecs_to_jiffies(DCP_HDMI_HOLD_MS));
	KUNIT_EXPECT_TRUE(test, dcp_hdmi_sample(&c->dcp, gen, 0));
	c->dcp.hdmi_presence.deadline = jiffies - 1;
	c->hpd_level = 1;
	dcp_hdmi_settle_work(&c->dcp.hdmi_settle_wq.work);
	KUNIT_EXPECT_EQ(test, c->disconnects, 1U);
	KUNIT_EXPECT_EQ(test, c->capacity_notifies, 1U);
	KUNIT_EXPECT_EQ(test, c->dcp.hdmi_presence.state, DCP_FABRIC_PRESENT);
}

/* Handover while an old split drains queues split_hdmi_pending and retries once clear. */
static void topology_hdmi_handover_draining_test(struct kunit *test)
{
	struct topology_hdmi_split_ctx *c = topology_hdmi_split_init(test);

	c->attached = true;
	c->draining = true;
	scoped_guard(mutex, &dcp_typec_fabric_lock)
		dcp_handover_hdmi_connect(&c->dcp);
	KUNIT_EXPECT_EQ(test, c->attaches, 1U);
	KUNIT_EXPECT_TRUE(test, c->dcp.split_hdmi_pending);
	KUNIT_EXPECT_EQ(test, c->connects, 0U);

	/* Still draining: per-DCP retry step keeps pending set without touching live ports. */
	scoped_guard(mutex, &dcp_typec_fabric_lock)
		dcp_split_retry_hdmi_dcp_locked(&c->dcp);
	KUNIT_EXPECT_TRUE(test, c->dcp.split_hdmi_pending);
	KUNIT_EXPECT_EQ(test, c->connects, 0U);

	/* Drain finished: per-DCP retry step connects fixed HDMI once. */
	c->draining = false;
	c->connect_ret = 0;
	scoped_guard(mutex, &dcp_typec_fabric_lock)
		dcp_split_retry_hdmi_dcp_locked(&c->dcp);
	KUNIT_EXPECT_FALSE(test, c->dcp.split_hdmi_pending);
	KUNIT_EXPECT_EQ(test, c->attaches, 2U);
	KUNIT_EXPECT_EQ(test, c->connects, 1U);

	/* -EBUSY from dcp_dptx_connect queues bounded retry. */
	c->connect_ret = -EBUSY;
	scoped_guard(mutex, &dcp_typec_fabric_lock)
		dcp_handover_hdmi_connect(&c->dcp);
	KUNIT_EXPECT_EQ(test, c->connects, 2U);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&c->dcp.external_retry_wq));
}

static struct kunit_case dcp_topology_cases[] = {
	KUNIT_CASE(topology_pipeline_identity_test),
	KUNIT_CASE(topology_adopt_release_test),
	KUNIT_CASE(topology_unbind_test),
	KUNIT_CASE(topology_connector_group_test),
	KUNIT_CASE(topology_route_supplier_test),
	KUNIT_CASE(topology_route_skip_test),
	KUNIT_CASE(topology_rgb8_only_test),
	KUNIT_CASE(topology_hdmi_negative_read_test),
	KUNIT_CASE(topology_hdmi_retry_after_error_test),
	KUNIT_CASE(topology_hdmi_split_presence_test),
	KUNIT_CASE(topology_hdmi_handover_draining_test),
	{}
};

static struct kunit_suite dcp_topology_suite = {
	.name = "apple-dcp-topology",
	.test_cases = dcp_topology_cases,
};

kunit_test_suite(dcp_topology_suite);
