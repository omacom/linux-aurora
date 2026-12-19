// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit test of the display gate, run on test device trees instead of a
 * Mac's: the gate's own init code decides, applies its changes and adds the
 * PMP from its built-in overlay (T6030), or completes the PMP the test tree
 * describes (T6031, T8122).
 *  - T6030 (t6030-gate-test.dtso): on by default, as before. Run
 *    first: the T6031 and T8122
 *    trees describe a PMP, and the T6030 gate refuses to add a second one.
 *  - T6031 (t6031-gate-test.dtso): on with the full handoff on any board
 *    (the test tree's root is no Mac's). Nothing changed when a check
 *    fails.
 *  - T8122 (t8122-gate-test.dtso): on by default, with the full handoff,
 *    and nothing changed when a check of the handoff or of the reused PMP
 *    topology fails. Its external processor (dcpext) starts on 14.7.0, and
 *    on the 27.2 image beside an internal DCP handed over on it, with the
 *    panel's DMA window on both of its DARTs; otherwise it stays disabled.
 *  - T6041: no test tree; a PMP that binds after the deadline still
 *    starts the external display power-up, and only a failed PMP or power-up
 *    leaves the internal panel alone.
 *  - T6041 on the J616c (t6041-gate-test.dtso): no PMP; each external chain
 *    is enabled once its processor has firmware memory, one without it or
 *    already enabled stays as it is, and the chains never write the display
 *    subsystem's status. The HDMI converter's hotplug pin controller is
 *    enabled with the HDMI chain, and one already enabled does not refuse
 *    it. The tree has no dcp alias, so the internal display handoff finds
 *    nothing to adopt.
 * Included at the end of display-gate.c.
 *
 * The test trees are applied once and stay: the gate gives some properties
 * names it does not allocate, which the tree must never free. Each case
 * reverts the gate's changes and its own.
 */

#include <kunit/test.h>

extern const u8 __dtbo_t6031_gate_test_begin[];
extern const u8 __dtbo_t6031_gate_test_end[];
extern const u8 __dtbo_t6030_gate_test_begin[];
extern const u8 __dtbo_t6030_gate_test_end[];
extern const u8 __dtbo_t8122_gate_test_begin[];
extern const u8 __dtbo_t8122_gate_test_end[];
extern const u8 __dtbo_t6041_gate_test_begin[];
extern const u8 __dtbo_t6041_gate_test_end[];
extern const u8 __dtbo_t8132_gate_test_begin[];
extern const u8 __dtbo_t8132_gate_test_end[];

/* One SoC's test tree and what the gate should make of it. */
struct gt_soc {
	const struct gate_soc *soc;
	const u8 *fixture, *fixture_end;
	const char *nodes[GATE_NR_NODES];	/* what the gate enables */
	const char *dcp, *display, *values, *aic;
	const char *ps[PMP_PS_NR];		/* as PMP_PS_* */
	const char *report_compat, *disp_entry, *pmp_compat, *pmp_dart, *pmp_mbox;
	const char *pmp_uuid;			/* the PMP image of the fixture */
	/* The reused PMP topology (soc->reuse_pmp): its nodes in the test tree. */
	const char *report, *pmp, *disp, *ans;
	bool pmp_always_on;			/* the tree already keeps PMP on */
};

static const struct gt_soc gt_t6031 __initconst = {
	.soc = &gate_t6031,
	.fixture = __dtbo_t6031_gate_test_begin,
	.fixture_end = __dtbo_t6031_gate_test_end,
	.nodes = { "/soc/dcp@386c00000", "/soc/display-subsystem", "/soc/mailbox@386c08000",
		   "/soc/iommu@38530c000", "/soc/iommu@385304000" },
	.dcp = "/soc/dcp@386c00000",
	.display = "/soc/display-subsystem",
	.values = "/chosen/aurora,t6031-pmp",
	.aic = "/soc/interrupt-controller@292400000",
	.ps = {
		[PMP_PS_DISP_SYS] = "/soc/power-management@292280000/power-controller@200",
		[PMP_PS_DISP_FE] = "/soc/power-management@292280000/power-controller@298",
		[PMP_PS_DISP_CPU] = "/soc/power-management@292280000/power-controller@2a0",
		[PMP_PS_PMP] = "/soc/power-management@292800000/power-controller@550",
		[PMP_PS_PMS_SRAM] = "/soc/power-management@292800000/power-controller@560",
	},
	.report_compat = "apple,t6031-pmp-v2-report",
	.disp_entry = "report@10",
	.pmp_compat = "apple,t6031-pmp-v2",
	.pmp_dart = "iommu@290300000",
	.pmp_mbox = "mbox@290c08000",
	.pmp_uuid = "07FF4C5B-CB2E-3DE6-95FF-3B107D19B7AB",
	.report = "/soc/pmp_report@2903c0000",
	.pmp = "/soc/pmp@290700000",
	.disp = "/soc/pmp_report@2903c0000/report@10",
	.ans = "/soc/pmp_report@2903c0000/report@21",
};

static const struct gt_soc gt_t8122 __initconst = {
	.soc = &gate_t8122,
	.fixture = __dtbo_t8122_gate_test_begin,
	.fixture_end = __dtbo_t8122_gate_test_end,
	.nodes = { "/t8122-soc/dcp@28ec00000", "/t8122-soc/display-subsystem",
		   "/t8122-soc/mailbox@28ec08000", "/t8122-soc/iommu@28d30c000",
		   "/t8122-soc/iommu@28d304000" },
	.dcp = "/t8122-soc/dcp@28ec00000",
	.display = "/t8122-soc/display-subsystem",
	.values = "/chosen/aurora,t8122-pmp",
	.aic = "/t8122-soc/interrupt-controller@2d1000000",
	.ps = {
		[PMP_PS_DISP_SYS] = "/t8122-soc/power-management@2d0700000/power-controller@1d8",
		[PMP_PS_DISP_FE] = "/t8122-soc/power-management@2d0700000/power-controller@208",
		[PMP_PS_DISP_CPU] = "/t8122-soc/power-management@2d0700000/power-controller@10000",
		[PMP_PS_PMP] = "/t8122-soc/power-management@2d0700000/power-controller@450",
		[PMP_PS_PMS_SRAM] = "/t8122-soc/power-management@2d0700000/power-controller@458",
	},
	.report_compat = "apple,t8122-pmp-v2-report",
	.disp_entry = "report@7",
	.pmp_compat = "apple,t8122-pmp-v2",
	.pmp_dart = "iommu@2d0300000",
	.pmp_mbox = "mbox@2d0c08000",
	.pmp_uuid = "3B18C886-4C70-349B-B1C4-70F35DE2C5CD",
	.report = "/t8122-soc/pmp_report@2d03c0000",
	.pmp = "/t8122-soc/pmp@2d0500000",
	.disp = "/t8122-soc/pmp_report@2d03c0000/report@7",
	.ans = "/t8122-soc/pmp_report@2d03c0000/report@11",
	.pmp_always_on = true,
};

static const struct gt_soc gt_t6030 __initconst = {
	.soc = &gate_t6030,
	.fixture = __dtbo_t6030_gate_test_begin,
	.fixture_end = __dtbo_t6030_gate_test_end,
	.nodes = { "/soc/dcp@28ec00000", "/soc/display-subsystem-t6030", "/soc/mailbox@28ec08000",
		   "/soc/iommu@28d30c000", "/soc/iommu@28d304000" },
	.dcp = "/soc/dcp@28ec00000",
	.display = "/soc/display-subsystem-t6030",
	.values = "/chosen/aurora,t6030-pmp",
	.aic = "/soc/interrupt-controller@351000000",
	.ps = {
		[PMP_PS_DISP_SYS] = "/soc/power-management@350700000/power-controller@1c0",
		[PMP_PS_DISP_FE] = "/soc/power-management@350700000/power-controller@258",
		[PMP_PS_DISP_CPU] = "/soc/power-management@350700000/power-controller@10000",
		[PMP_PS_PMP] = "/soc/power-management@350700000/power-controller@4c8",
		[PMP_PS_PMS_SRAM] = "/soc/power-management@350700000/power-controller@4d0",
	},
	.report_compat = "apple,t6030-pmp-v2-report",
	.disp_entry = "report@7",
	.pmp_compat = "apple,t6030-pmp-v2",
	.pmp_dart = "iommu@350300000",
	.pmp_mbox = "mailbox@350c08000",
	.pmp_uuid = "2F4EB4C4-001B-3ACF-A9A0-68D8E42FC3A7",
};

static int gt_fixture_t6031 __initdata = -1;
static int gt_fixture_t6030 __initdata = -1;
static int gt_fixture_t8122 __initdata = -1;
static int gt_fixture_t6041 __initdata = -1;

/*
 * Whether the booted tree has its own /soc, checked before the first fixture
 * is applied (-1 until then). The fixtures disable /soc, which on a real Mac
 * would remove every SoC device, so there the suites skip instead.
 */
static int gt_live_soc __initdata = -1;

struct gate_test {
	const struct gt_soc *s;
	struct of_changeset cs;	/* this case's own edits to the test tree */
	const char *pmp_uuid;	/* the PMP image the values name: the fixture's unless set */
};

static struct device_node *__init gt_node(struct kunit *test, const char *path)
{
	struct device_node *np = of_find_node_by_path(path);

	KUNIT_ASSERT_NOT_NULL_MSG(test, np, "no %s", path);
	/* The test trees are never removed: a reference is not needed. */
	of_node_put(np);
	return np;
}

/* Edits of the test tree, applied by gt_run() before the gate runs. */
static void __init gt_remove(struct kunit *test, const char *path, const char *name)
{
	struct gate_test *t = test->priv;
	struct device_node *np = gt_node(test, path);
	struct property *prop = of_find_property(np, name, NULL);

	KUNIT_ASSERT_NOT_NULL(test, prop);
	KUNIT_ASSERT_EQ(test, of_changeset_remove_property(&t->cs, np, prop), 0);
}

static void __init gt_add_bool(struct kunit *test, const char *path, const char *name)
{
	struct gate_test *t = test->priv;

	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_bool(&t->cs, gt_node(test, path), name), 0);
}

static void __init gt_add_u32(struct kunit *test, const char *path, const char *name, u32 val)
{
	struct gate_test *t = test->priv;

	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(&t->cs, gt_node(test, path), name, val), 0);
}

static void __init gt_set_u32(struct kunit *test, const char *path, const char *name, u32 val)
{
	gt_remove(test, path, name);
	gt_add_u32(test, path, name, val);
}

static void __init gt_set_string(struct kunit *test, const char *path, const char *name,
				 const char *val)
{
	struct gate_test *t = test->priv;

	KUNIT_ASSERT_EQ(test, of_changeset_update_prop_string(&t->cs, gt_node(test, path),
							      name, val), 0);
}

static void __init gt_detach(struct kunit *test, const char *path)
{
	struct gate_test *t = test->priv;

	KUNIT_ASSERT_EQ(test, of_changeset_detach_node(&t->cs, gt_node(test, path)), 0);
}

static void __init gt_run(struct kunit *test)
{
	struct gate_test *t = test->priv;

	KUNIT_ASSERT_EQ(test, of_changeset_apply(&t->cs), 0);
	gate_run(true);
}

static bool __init gt_okay(struct kunit *test, const char *path)
{
	return of_device_is_available(gt_node(test, path));
}

static u32 __init gt_u32(struct kunit *test, const char *path, const char *name)
{
	u32 val = 0;

	KUNIT_EXPECT_EQ_MSG(test, of_property_read_u32(gt_node(test, path), name, &val), 0,
			    "%s %s", path, name);
	return val;
}

/*
 * Nothing enabled and no PMP completed, where the case itself changed the
 * reused PMP topology that gt_expect_untouched() also checks.
 */
static void __init gt_expect_refused(struct kunit *test)
{
	struct gate_test *t = test->priv;
	const struct gt_soc *s = t->s;
	int i;

	for (i = 0; i < GATE_NR_NODES; i++)
		KUNIT_EXPECT_FALSE_MSG(test, gt_okay(test, s->nodes[i]), "%s enabled", s->nodes[i]);
	KUNIT_EXPECT_FALSE(test, gate_pmp_reused);
	KUNIT_EXPECT_EQ(test, gate_pmp_ovcs, 0);
	KUNIT_EXPECT_FALSE(test, of_property_present(gt_node(test, s->ps[PMP_PS_DISP_SYS]),
						     "apple,min-state"));
}

/* Nothing enabled, no PMP added, no property of the gate's left behind. */
static void __init gt_expect_untouched(struct kunit *test)
{
	struct gate_test *t = test->priv;
	const struct gt_soc *s = t->s;
	struct device_node *report;
	int i;

	for (i = 0; i < GATE_NR_NODES; i++)
		KUNIT_EXPECT_FALSE_MSG(test, gt_okay(test, s->nodes[i]), "%s enabled", s->nodes[i]);
	if (s->soc->reuse_pmp) {
		/* The tree's own PMP topology is as described, without values. */
		KUNIT_EXPECT_FALSE(test, gate_pmp_reused);
		KUNIT_EXPECT_FALSE(test, of_property_present(gt_node(test, s->pmp),
							     "apple,tunable-uuid"));
		KUNIT_EXPECT_FALSE(test, of_property_present(gt_node(test, s->pmp),
							     "apple,board-id"));
		KUNIT_EXPECT_FALSE(test, gt_okay(test, s->pmp));
		KUNIT_EXPECT_FALSE(test, of_property_present(gt_node(test, s->ans),
							     "apple,no-ack"));
		KUNIT_EXPECT_FALSE(test, of_property_present(gt_node(test, s->ans),
							     "apple,always-on"));
		KUNIT_EXPECT_FALSE(test, of_property_present(gt_node(test, s->disp),
							     "apple,soc-device-record"));
	} else {
		report = of_find_compatible_node(NULL, NULL, s->report_compat);
		KUNIT_EXPECT_NULL(test, report);
		of_node_put(report);
		KUNIT_EXPECT_FALSE(test, of_property_present(gt_node(test, s->dcp),
							     "apple,pmp-report"));
	}
	KUNIT_EXPECT_FALSE(test, of_property_present(gt_node(test, s->ps[PMP_PS_DISP_SYS]),
						     "apple,min-state"));
	if (!s->pmp_always_on)
		KUNIT_EXPECT_FALSE(test, of_property_present(gt_node(test, s->ps[PMP_PS_PMP]),
							     "apple,always-on"));
	KUNIT_EXPECT_EQ(test, gate_pmp_ovcs, 0);
}

/* The display enabled, with the PMP of this SoC behind it. */
static void __init gt_expect_enabled(struct kunit *test)
{
	struct gate_test *t = test->priv;
	const struct gt_soc *s = t->s;
	struct device_node *entry, *report, *pmp, *dart, *mbox, *aic;
	const char *uuid = NULL;
	u32 parent = 0;
	int i;

	for (i = 0; i < GATE_NR_NODES; i++)
		KUNIT_EXPECT_TRUE_MSG(test, gt_okay(test, s->nodes[i]), "%s not enabled",
				      s->nodes[i]);
	if (s->soc->reuse_pmp) {
		KUNIT_EXPECT_EQ(test, gate_pmp_ovcs, 0);
		KUNIT_EXPECT_TRUE(test, gate_pmp_reused);
		/* Storage is requested from the start, and never acknowledged. */
		KUNIT_EXPECT_TRUE(test, of_property_read_bool(gt_node(test, s->ans),
							      "apple,always-on"));
		KUNIT_EXPECT_TRUE(test, of_property_read_bool(gt_node(test, s->ans),
							      "apple,no-ack"));
		KUNIT_EXPECT_EQ(test, of_property_read_bool(gt_node(test, s->disp),
							    "apple,soc-device-record"),
				s->soc->records);
	} else {
		KUNIT_EXPECT_NE(test, gate_pmp_ovcs, 0);
	}

	/* The DCP waits for the internal display request. */
	entry = of_parse_phandle(gt_node(test, s->dcp), "apple,pmp-report", 0);
	KUNIT_ASSERT_NOT_NULL(test, entry);
	KUNIT_EXPECT_STREQ(test, of_node_full_name(entry), s->disp_entry);
	KUNIT_EXPECT_TRUE(test, of_device_is_available(entry));
	report = of_get_parent(entry);
	of_node_put(entry);
	KUNIT_EXPECT_TRUE(test, of_device_is_compatible(report, s->report_compat));

	/* The PMP holds this Mac's values and stays halted for the report driver. */
	pmp = of_parse_phandle(report, "apple,pmp", 0);
	of_node_put(report);
	KUNIT_ASSERT_NOT_NULL(test, pmp);
	KUNIT_EXPECT_TRUE(test, of_device_is_compatible(pmp, s->pmp_compat));
	KUNIT_EXPECT_FALSE(test, of_device_is_available(pmp));
	KUNIT_ASSERT_EQ(test, of_property_read_string(pmp, "apple,tunable-uuid", &uuid), 0);
	KUNIT_EXPECT_STREQ(test, uuid, t->pmp_uuid);
	KUNIT_EXPECT_TRUE(test, of_property_present(pmp, "apple,tunable-test"));
	KUNIT_EXPECT_TRUE(test, of_property_present(pmp, "apple,board-id"));
	KUNIT_EXPECT_TRUE(test, of_property_present(pmp, "apple,dram-vendor-id"));

	/* Its DART and mailbox interrupt through the DCP mailbox's parent. */
	aic = gt_node(test, s->aic);
	dart = of_parse_phandle(pmp, "iommus", 0);
	mbox = of_parse_phandle(pmp, "mboxes", 0);
	of_node_put(pmp);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	KUNIT_ASSERT_NOT_NULL(test, mbox);
	KUNIT_EXPECT_STREQ(test, of_node_full_name(dart), s->pmp_dart);
	KUNIT_EXPECT_STREQ(test, of_node_full_name(mbox), s->pmp_mbox);
	/* The overlay's stay disabled; the reused ones stay as described. */
	if (!s->soc->reuse_pmp) {
		KUNIT_EXPECT_FALSE(test, of_device_is_available(dart));
		KUNIT_EXPECT_FALSE(test, of_device_is_available(mbox));
	}
	KUNIT_EXPECT_EQ(test, of_property_read_u32(dart, "interrupt-parent", &parent), 0);
	KUNIT_EXPECT_EQ(test, parent, aic->phandle);
	parent = 0;
	KUNIT_EXPECT_EQ(test, of_property_read_u32(mbox, "interrupt-parent", &parent), 0);
	KUNIT_EXPECT_EQ(test, parent, aic->phandle);
	of_node_put(mbox);
	of_node_put(dart);

	/* The display floors, and the PMP domains kept on. */
	for (i = PMP_PS_DISP_SYS; i <= PMP_PS_DISP_CPU; i++)
		KUNIT_EXPECT_EQ(test, gt_u32(test, s->ps[i], "apple,min-state"), PMGR_PS_ACTIVE);
	for (i = PMP_PS_PMP; i <= PMP_PS_PMS_SRAM; i++)
		KUNIT_EXPECT_TRUE(test, of_property_read_bool(gt_node(test, s->ps[i]),
							      "apple,always-on"));
}

static int __init gt_apply_fixture(const struct gt_soc *s, int *id)
{
	if (gt_live_soc < 0) {
		struct device_node *soc = of_find_node_by_path("/soc");

		gt_live_soc = !!soc;
		of_node_put(soc);
	}
	if (gt_live_soc)
		return 0;
	return of_overlay_fdt_apply(s->fixture, s->fixture_end - s->fixture, id, NULL);
}

static int __init gt_suite_init_t6031(struct kunit_suite *suite)
{
	return gt_apply_fixture(&gt_t6031, &gt_fixture_t6031);
}

static int __init gt_suite_init_t6030(struct kunit_suite *suite)
{
	return gt_apply_fixture(&gt_t6030, &gt_fixture_t6030);
}

static int __init gt_suite_init_t8122(struct kunit_suite *suite)
{
	return gt_apply_fixture(&gt_t8122, &gt_fixture_t8122);
}

static int __init gt_init(struct kunit *test, const struct gt_soc *s)
{
	struct gate_test *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);

	if (!t)
		return -ENOMEM;
	test->priv = t;
	t->s = s;
	t->pmp_uuid = s->pmp_uuid;
	of_changeset_init(&t->cs);
	gate_soc = s->soc;
	gate_pmp_values = NULL;
	gate_pmp_ovcs = 0;
	gate_pmp_reused = false;
	gate_t8122_dcpext_cs = NULL;
	if (gt_live_soc)
		kunit_skip(test, "the booted device tree has its own /soc");
	return 0;
}

static int __init gt_init_t6031(struct kunit *test)
{
	return gt_init(test, &gt_t6031);
}

static int __init gt_init_t6030(struct kunit *test)
{
	return gt_init(test, &gt_t6030);
}

static int __init gt_init_t8122(struct kunit *test)
{
	return gt_init(test, &gt_t8122);
}

static void __init gt_exit(struct kunit *test)
{
	struct gate_test *t = test->priv;

	/* The T8122 dcpext's changes build on the display's: reverted first. */
	if (gate_t8122_dcpext_cs) {
		of_changeset_revert(gate_t8122_dcpext_cs);
		gate_cs_free(gate_t8122_dcpext_cs);
		gate_t8122_dcpext_cs = NULL;
	}
	/* The gate leaves its changes applied only when it enabled the display. */
	if (gate_pmp_ovcs) {
		of_changeset_revert(&gate_pmp_cs);
		of_changeset_destroy(&gate_pmp_cs);
		of_overlay_remove(&gate_pmp_ovcs);
		gate_pmp_ovcs = 0;
		of_changeset_revert(&gate_cs);
		of_changeset_destroy(&gate_cs);
	} else if (gate_pmp_reused) {
		of_changeset_revert(&gate_pmp_cs);
		of_changeset_destroy(&gate_pmp_cs);
		gate_pmp_reused = false;
		of_changeset_revert(&gate_cs);
		of_changeset_destroy(&gate_cs);
	}
	of_changeset_revert(&t->cs);
	of_changeset_destroy(&t->cs);
	of_node_put(gate_pmp_values);
	gate_pmp_values = NULL;
	gate_soc = NULL;
}

static void __init gt_set_compat_pair(struct kunit *test, const char *path,
				      const char *compat, const char *fallback)
{
	struct gate_test *t = test->priv;
	const char * const names[] = { compat, fallback };
	struct device_node *np = gt_node(test, path);
	int ret;

	gt_remove(test, path, "compatible");
	ret = of_changeset_add_prop_string_array(&t->cs, np, "compatible",
						 names, ARRAY_SIZE(names));
	KUNIT_ASSERT_EQ(test, ret, 0);
}

/*
 * The T6034 shares the T6031 topology. Change only the nodes that differ
 * in t6034-dcp.dtsi and let the real gate complete the reused PMP.
 */
static void __init gt_use_t6034(struct kunit *test, bool marked)
{
	struct gate_test *t = test->priv;
	struct gt_soc *s = kunit_kmalloc(test, sizeof(*s), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, s);
	*s = gt_t6031;
	s->soc = &gate_t6034;
	s->values = "/chosen/aurora,t6034-pmp";
	s->report_compat = "apple,t6034-pmp-v2-report";
	s->pmp_compat = "apple,t6034-pmp-v2";
	t->s = s;
	gate_soc = s->soc;

	gt_set_compat_pair(test, s->report, s->report_compat, "apple,t6020-pmp-v2-report");
	gt_set_compat_pair(test, s->pmp, s->pmp_compat, "apple,t6000-pmp-v2");
	gt_set_string(test, s->dcp, "compatible", "apple,t6034-dcp");
	gt_set_string(test, s->display, "compatible", "apple,t6034-display-subsystem");
	if (marked) {
		gt_remove(test, s->dcp, "apple,t6031-handoff");
		gt_remove(test, s->display, "apple,t6031-handoff");
		gt_remove(test, "/soc/dcp@386c00000/piodma", "apple,t6031-handoff");
		gt_add_u32(test, s->dcp, "apple,t6034-handoff", 1);
		gt_add_u32(test, s->display, "apple,t6034-handoff", 1);
		gt_add_u32(test, "/soc/dcp@386c00000/piodma", "apple,t6034-handoff", 1);
	}
}

static void __init gate_t6034_handoff(struct kunit *test)
{
	struct gate_test *t = test->priv;

	gt_use_t6034(test, true);
	gt_run(test);
	gt_expect_enabled(test);
	KUNIT_EXPECT_EQ(test, gt_u32(test, t->s->pmp, "apple,board-id"), 0x3412U);
}

static void __init gate_t6034_t6031_markers(struct kunit *test)
{
	gt_use_t6034(test, false);
	gt_run(test);
	gt_expect_untouched(test);
}

static void __init gate_t6034_t6031_values_only(struct kunit *test)
{
	struct gate_test *t = test->priv;

	gt_use_t6034(test, true);
	gt_detach(test, t->s->values);
	gt_run(test);
	gt_expect_untouched(test);
}

static void __init gate_t6034_pmp_image_27_2(struct kunit *test)
{
	struct gate_test *t = test->priv;

	gt_use_t6034(test, true);
	gt_set_string(test, t->s->values, "apple,tunable-uuid", gate_t6031_pmp_uuid_27_2);
	gt_run(test);
	gt_expect_untouched(test);
}

/* T6031 */

/* The full handoff on a board the gate has no list for: enabled. */
static void __init gate_t6031_default_on(struct kunit *test)
{
	gt_run(test);
	gt_expect_enabled(test);
}

static void __init gate_t6031_no_dcp_marker(struct kunit *test)
{
	gt_remove(test, gt_t6031.dcp, "apple,t6031-handoff");
	gt_run(test);
	gt_expect_untouched(test);
}

static void __init gate_t6031_no_display_marker(struct kunit *test)
{
	gt_remove(test, gt_t6031.display, "apple,t6031-handoff");
	gt_run(test);
	gt_expect_untouched(test);
}

static void __init gate_t6031_marker_not_one(struct kunit *test)
{
	gt_set_u32(test, gt_t6031.dcp, "apple,t6031-handoff", 2);
	gt_run(test);
	gt_expect_untouched(test);
}

/* The T6030 marker is not the T6031 one. */
static void __init gate_t6031_t6030_marker(struct kunit *test)
{
	gt_remove(test, gt_t6031.dcp, "apple,t6031-handoff");
	gt_remove(test, gt_t6031.display, "apple,t6031-handoff");
	gt_add_u32(test, gt_t6031.dcp, "apple,t6030-handoff", 1);
	gt_add_u32(test, gt_t6031.display, "apple,t6030-handoff", 1);
	gt_run(test);
	gt_expect_untouched(test);
}

/* No fallback values on T6031. */
static void __init gate_t6031_no_pmp_values(struct kunit *test)
{
	gt_detach(test, gt_t6031.values);
	gt_run(test);
	gt_expect_untouched(test);
}

static void __init gate_t6031_incomplete_pmp_values(struct kunit *test)
{
	gt_remove(test, gt_t6031.values, "apple,board-id");
	gt_run(test);
	gt_expect_untouched(test);
}

/* The T6030 PMP image is not T6031's. */
static void __init gate_t6031_t6030_pmp_image(struct kunit *test)
{
	gt_set_string(test, gt_t6031.values, "apple,tunable-uuid",
		      "2F4EB4C4-001B-3ACF-A9A0-68D8E42FC3A7");
	gt_run(test);
	gt_expect_untouched(test);
}

static void __init gate_t6031_other_pmp_image(struct kunit *test)
{
	gt_set_string(test, gt_t6031.values, "apple,tunable-uuid",
		      "3B18C886-4C70-349B-B1C4-70F35DE2C5CD");
	gt_run(test);
	gt_expect_untouched(test);
}

/* The 27.2 (26B123) T6031 PMP image is taken as well. */
static void __init gate_t6031_pmp_image_27_2(struct kunit *test)
{
	struct gate_test *t = test->priv;

	t->pmp_uuid = "5135AF78-00F4-3217-9DA3-B33A2B9CCA70";
	gt_set_string(test, gt_t6031.values, "apple,tunable-uuid", t->pmp_uuid);
	gt_run(test);
	gt_expect_enabled(test);
}

/* The DCP on DISP_CPU, as on T6030, is not the T6031 power layout. */
static void __init gate_t6031_t6030_power_layout(struct kunit *test)
{
	gt_set_u32(test, gt_t6031.dcp, "power-domains",
		   gt_node(test, gt_t6031.ps[PMP_PS_DISP_CPU])->phandle);
	gt_run(test);
	gt_expect_untouched(test);
}

static void __init gate_t6031_not_inherited_on(struct kunit *test)
{
	gt_remove(test, gt_t6031.ps[PMP_PS_DISP_CPU], "apple,inherited-on");
	gt_run(test);
	gt_expect_untouched(test);
}

/* The reused PMP topology must be complete and unused. */
static void __init gate_t6031_no_report_pmp_link(struct kunit *test)
{
	gt_remove(test, gt_t6031.report, "apple,pmp");
	gt_run(test);
	gt_expect_untouched(test);
}

static void __init gate_t6031_pmp_enabled(struct kunit *test)
{
	gt_set_string(test, gt_t6031.pmp, "status", "okay");
	gt_run(test);
	gt_expect_refused(test);
}

static void __init gate_t6031_pmp_has_values(struct kunit *test)
{
	gt_add_u32(test, gt_t6031.pmp, "apple,board-id", 1);
	gt_run(test);
	gt_expect_refused(test);
}

static void __init gate_t6031_no_dcp_report_link(struct kunit *test)
{
	gt_remove(test, gt_t6031.dcp, "apple,pmp-report");
	gt_run(test);
	gt_expect_untouched(test);
}

/* The DCP must wait for the display request, not the storage one. */
static void __init gate_t6031_dcp_links_storage(struct kunit *test)
{
	gt_set_u32(test, gt_t6031.dcp, "apple,pmp-report",
		   gt_node(test, gt_t6031.ans)->phandle);
	gt_run(test);
	gt_expect_untouched(test);
}

static void __init gate_t6031_disp_not_always_on(struct kunit *test)
{
	gt_remove(test, gt_t6031.disp, "apple,always-on");
	gt_run(test);
	gt_expect_untouched(test);
}

static void __init gate_t6031_no_storage_request(struct kunit *test)
{
	gt_set_string(test, gt_t6031.ans, "status", "disabled");
	gt_run(test);
	gt_expect_refused(test);
}

/*
 * External display processor power-chain resolution (gate_ext_resolve()):
 * T6031/T6034 resolve dispextN_fe -> dispextN_cpu -> dispextN_sys from
 * ps_chain[0] == PMP_PS_DISP_FE while keeping DART/mbox on dispextN_cpu.
 */
static void __init gt_t6031_ext_prepare(struct kunit *test)
{
	gt_add_u32(test, "/soc/dcpext@38ac00000", "apple,t6030-dcpext-memory-ready", 1);
	gt_add_u32(test, "/soc/dcpext@38ac00000", "memory-region", 1);
	gt_add_bool(test, "/soc/pmp_report@2903c0000/report@11", "apple,always-on");
}

static void __init gate_t6031_ext_fe_before_cpu(struct kunit *test)
{
	struct gate_test *t = test->priv;
	struct gate_ext ext = {};

	gt_t6031_ext_prepare(test);
	KUNIT_ASSERT_EQ(test, of_changeset_apply(&t->cs), 0);

	ext.dcp = of_node_get(gt_node(test, "/soc/dcpext@38ac00000"));
	KUNIT_EXPECT_EQ(test, gate_ext_resolve(&ext), 0);
	KUNIT_EXPECT_EQ(test, ext.index, 0U);
	KUNIT_EXPECT_PTR_EQ(test, ext.fe,
			    gt_node(test, "/soc/power-management@292280000/power-controller@310"));
	KUNIT_EXPECT_PTR_EQ(test, ext.cpu,
			    gt_node(test, "/soc/power-management@292280000/power-controller@318"));
	KUNIT_EXPECT_PTR_EQ(test, ext.sys,
			    gt_node(test, "/soc/power-management@292280000/power-controller@300"));
	KUNIT_EXPECT_PTR_EQ(test, ext.entry,
			    gt_node(test, "/soc/pmp_report@2903c0000/report@11"));
	gate_ext_put(&ext);
}

static void __init gate_t6031_ext_cpu_first_rejected(struct kunit *test)
{
	struct gate_test *t = test->priv;
	struct gate_ext ext = {};

	gt_t6031_ext_prepare(test);
	gt_set_u32(test, "/soc/dcpext@38ac00000", "power-domains",
		   gt_node(test, "/soc/power-management@292280000/power-controller@318")->phandle);
	KUNIT_ASSERT_EQ(test, of_changeset_apply(&t->cs), 0);

	ext.dcp = of_node_get(gt_node(test, "/soc/dcpext@38ac00000"));
	KUNIT_EXPECT_EQ(test, gate_ext_resolve(&ext), -EINVAL);
	gate_ext_put(&ext);
}

static void __init gate_t6031_ext_dart_on_fe_rejected(struct kunit *test)
{
	struct gate_test *t = test->priv;
	struct gate_ext ext = {};

	gt_t6031_ext_prepare(test);
	gt_set_u32(test, "/soc/iommu@38930c000", "power-domains",
		   gt_node(test, "/soc/power-management@292280000/power-controller@310")->phandle);
	KUNIT_ASSERT_EQ(test, of_changeset_apply(&t->cs), 0);

	ext.dcp = of_node_get(gt_node(test, "/soc/dcpext@38ac00000"));
	KUNIT_EXPECT_EQ(test, gate_ext_resolve(&ext), -EINVAL);
	gate_ext_put(&ext);
}

static void __init gate_t6031_ext_cpu_before_fe(struct kunit *test)
{
	struct gate_test *t = test->priv;
	struct gate_soc cpu_first = gate_t6031;
	struct gate_ext ext = {};
	int ret;

	cpu_first.ps_chain[0] = PMP_PS_DISP_CPU;
	cpu_first.ps_chain[1] = PMP_PS_DISP_FE;
	cpu_first.ps_chain[2] = PMP_PS_DISP_SYS;

	gt_t6031_ext_prepare(test);
	/* Rewire into T6030 order: dcpext -> cpu -> fe -> sys. */
	gt_set_u32(test, "/soc/dcpext@38ac00000", "power-domains",
		   gt_node(test, "/soc/power-management@292280000/power-controller@318")->phandle);
	gt_set_u32(test, "/soc/power-management@292280000/power-controller@318", "power-domains",
		   gt_node(test, "/soc/power-management@292280000/power-controller@310")->phandle);
	gt_set_u32(test, "/soc/power-management@292280000/power-controller@310", "power-domains",
		   gt_node(test, "/soc/power-management@292280000/power-controller@300")->phandle);
	KUNIT_ASSERT_EQ(test, of_changeset_apply(&t->cs), 0);

	ext.dcp = of_node_get(gt_node(test, "/soc/dcpext@38ac00000"));
	gate_soc = &cpu_first;
	ret = gate_ext_resolve(&ext);
	gate_soc = t->s->soc;
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, ext.index, 0U);
	KUNIT_EXPECT_PTR_EQ(test, ext.cpu,
			    gt_node(test, "/soc/power-management@292280000/power-controller@318"));
	KUNIT_EXPECT_PTR_EQ(test, ext.fe,
			    gt_node(test, "/soc/power-management@292280000/power-controller@310"));
	KUNIT_EXPECT_PTR_EQ(test, ext.sys,
			    gt_node(test, "/soc/power-management@292280000/power-controller@300"));
	gate_ext_put(&ext);
}

/* Last: the enabled path again, after every refusal was undone. */
static void __init gate_t6031_enabled_again(struct kunit *test)
{
	gate_t6031_default_on(test);
}

/* T6030: on by default */

static void __init gate_t6030_default_on(struct kunit *test)
{
	gt_run(test);
	gt_expect_enabled(test);
}

static void __init gate_t6030_no_marker(struct kunit *test)
{
	gt_remove(test, gt_t6030.dcp, "apple,t6030-handoff");
	gt_run(test);
	gt_expect_untouched(test);
}

/* The DCP on DISP_FE, as on T6031, is not the T6030 power layout. */
static void __init gate_t6030_t6031_power_layout(struct kunit *test)
{
	gt_set_u32(test, gt_t6030.dcp, "power-domains",
		   gt_node(test, gt_t6030.ps[PMP_PS_DISP_FE])->phandle);
	gt_run(test);
	gt_expect_untouched(test);
}

static void __init gate_t6030_other_pmp_image(struct kunit *test)
{
	gt_set_string(test, gt_t6030.values, "apple,tunable-uuid",
		      "3B18C886-4C70-349B-B1C4-70F35DE2C5CD");
	gt_run(test);
	gt_expect_untouched(test);
}

/* The 27.2 (26B123) T6030 PMP image is taken as well. */
static void __init gate_t6030_pmp_image_27_2(struct kunit *test)
{
	struct gate_test *t = test->priv;

	t->pmp_uuid = "5D66805B-E4AD-335E-BDC3-26828C682AAC";
	gt_set_string(test, gt_t6030.values, "apple,tunable-uuid", t->pmp_uuid);
	gt_run(test);
	gt_expect_enabled(test);
}

static void __init gate_t6030_enabled_again(struct kunit *test)
{
	gt_run(test);
	gt_expect_enabled(test);
}

static void __init gate_t6030_fast_die_effort(struct kunit *test)
{
	struct device_node *cpufreq_e, *cpufreq_p, *report;
	struct of_phandle_args args;

	gt_run(test);
	gt_expect_enabled(test);

	cpufreq_e = gt_node(test, "/soc/cpufreq@210e20000");
	cpufreq_p = gt_node(test, "/soc/cpufreq@211e20000");
	if (!IS_ENABLED(CONFIG_APPLE_T6030_GPU_PMP_LINK)) {
		KUNIT_EXPECT_FALSE(test, of_property_present(cpufreq_e, "apple,fast-die-effort"));
		KUNIT_EXPECT_FALSE(test, of_property_present(cpufreq_p, "apple,fast-die-effort"));
		return;
	}

	report = of_find_compatible_node(NULL, NULL, gt_t6030.report_compat);
	KUNIT_ASSERT_NOT_NULL(test, report);

	KUNIT_ASSERT_EQ(test, of_parse_phandle_with_fixed_args(cpufreq_e,
			"apple,fast-die-effort", 1, 0, &args), 0);
	KUNIT_EXPECT_PTR_EQ(test, args.np, report);
	KUNIT_EXPECT_EQ(test, args.args[0], 0U);
	of_node_put(args.np);

	KUNIT_ASSERT_EQ(test, of_parse_phandle_with_fixed_args(cpufreq_p,
			"apple,fast-die-effort", 1, 0, &args), 0);
	KUNIT_EXPECT_PTR_EQ(test, args.np, report);
	KUNIT_EXPECT_EQ(test, args.args[0], 1U);
	of_node_put(args.np);

	of_node_put(report);
}

static void __init gate_t6030_fast_die_preserves_existing(struct kunit *test)
{
	struct gate_test *t = test->priv;
	struct device_node *cpufreq_e = gt_node(test, "/soc/cpufreq@210e20000");
	struct device_node *aic = gt_node(test, gt_t6030.aic);
	u32 existing[2] = { aic->phandle, 7 };
	struct of_phandle_args args;

	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32_array(&t->cs, cpufreq_e,
			"apple,fast-die-effort", existing, ARRAY_SIZE(existing)), 0);

	gt_run(test);
	gt_expect_enabled(test);

	KUNIT_ASSERT_EQ(test, of_parse_phandle_with_fixed_args(cpufreq_e,
			"apple,fast-die-effort", 1, 0, &args), 0);
	KUNIT_EXPECT_PTR_EQ(test, args.np, aic);
	KUNIT_EXPECT_EQ(test, args.args[0], 7U);
	of_node_put(args.np);
}

/*
 * Expects @path to list @own power domains of its own, then, where the gate
 * links engines, the T6030 report entry @entry, with @names when given.
 */
static void __init gt_expect_engine(struct kunit *test, const char *path, int own, u32 entry,
				    const char *const *names, int nnames)
{
	struct device_node *np = gt_node(test, path), *report, *child, *want = NULL;
	struct of_phandle_args args;
	const char *name;
	char full[16];
	int i;

	if (!IS_ENABLED(CONFIG_APPLE_T6030_GPU_PMP_LINK) || !entry) {
		KUNIT_EXPECT_EQ(test, of_count_phandle_with_args(np, "power-domains",
								 "#power-domain-cells"), own);
		return;
	}
	KUNIT_ASSERT_EQ(test, of_count_phandle_with_args(np, "power-domains",
							 "#power-domain-cells"), own + 1);
	report = of_find_compatible_node(NULL, NULL, gt_t6030.report_compat);
	KUNIT_ASSERT_NOT_NULL(test, report);
	snprintf(full, sizeof(full), "report@%x", entry);
	for_each_child_of_node(report, child) {
		if (!strcmp(of_node_full_name(child), full)) {
			want = child;
			break;
		}
	}
	of_node_put(report);
	KUNIT_ASSERT_NOT_NULL_MSG(test, want, "no %s", full);
	KUNIT_ASSERT_EQ(test, of_parse_phandle_with_args(np, "power-domains",
							 "#power-domain-cells", own, &args), 0);
	KUNIT_EXPECT_PTR_EQ(test, args.np, want);
	of_node_put(args.np);
	of_node_put(want);
	KUNIT_EXPECT_EQ(test, of_property_count_strings(np, "power-domain-names"),
			nnames ? nnames : -EINVAL);
	for (i = 0; i < nnames; i++) {
		KUNIT_ASSERT_EQ(test, of_property_read_string_index(np, "power-domain-names", i,
								    &name), 0);
		KUNIT_EXPECT_STREQ(test, name, names[i]);
	}
}

/*
 * The media engines, the ANE and the ISP get their PMP request after their own
 * power domains, named "perf" where the domains are named; JPEG and AVD name
 * their own "core". A disabled engine is left as it is.
 */
static void __init gate_t6030_engine_requests(struct kunit *test)
{
	static const char *const core_perf[] = { "core", "perf" };
	static const char *const ane[] = { "sys", "cpu", "mpm", "td", "base", "perf" };
	static const char *const ave[] = { "dma", "pipe4", "perf" };

	gt_run(test);
	gt_expect_enabled(test);
	gt_expect_engine(test, "/soc/t6030-jpeg0", 1, 0xd, core_perf, 2);
	gt_expect_engine(test, "/soc/t6030-jpeg1", 1, 0xd, core_perf, 2);
	gt_expect_engine(test, "/soc/t6030-ave", 2, 0xa, ave, 3);
	gt_expect_engine(test, "/soc/t6030-avd", 1, 0xb, core_perf, 2);
	gt_expect_engine(test, "/soc/t6030-scaler", 2, 0xc, NULL, 0);
	gt_expect_engine(test, "/soc/t6030-ane", 5, 0x5, ane, 6);
	gt_expect_engine(test, "/soc/t6030-ane-odd", 2, 0, NULL, 0);
	gt_expect_engine(test, "/soc/t6030-isp", 1, 0, NULL, 0);
}

/* Without the display handed over there is no PMP: the engines keep their domains. */
static void __init gate_t6030_engines_untouched(struct kunit *test)
{
	gt_remove(test, gt_t6030.dcp, "apple,t6030-handoff");
	gt_run(test);
	gt_expect_untouched(test);
	gt_expect_engine(test, "/soc/t6030-jpeg0", 1, 0, NULL, 0);
	gt_expect_engine(test, "/soc/t6030-ave", 2, 0, NULL, 0);
	gt_expect_engine(test, "/soc/t6030-ane", 5, 0, NULL, 0);
	gt_expect_engine(test, "/soc/t6030-ane-odd", 2, 0, NULL, 0);
	KUNIT_EXPECT_EQ(test, of_property_count_strings(gt_node(test, "/soc/t6030-jpeg0"),
							"power-domain-names"), -EINVAL);
}

/* T8122: on by default, with the device tree's own PMP */

static void __init gate_t8122_default_on(struct kunit *test)
{
	gt_run(test);
	gt_expect_enabled(test);
}

static void __init gate_t8122_no_marker(struct kunit *test)
{
	gt_remove(test, gt_t8122.display, "apple,t8122-handoff");
	gt_run(test);
	gt_expect_untouched(test);
}

static void __init gate_t8122_no_pmp_values(struct kunit *test)
{
	gt_detach(test, gt_t8122.values);
	gt_run(test);
	gt_expect_untouched(test);
}

static void __init gate_t8122_t6031_pmp_image(struct kunit *test)
{
	gt_set_string(test, gt_t8122.values, "apple,tunable-uuid",
		      "07FF4C5B-CB2E-3DE6-95FF-3B107D19B7AB");
	gt_run(test);
	gt_expect_untouched(test);
}

/* The 27.2 (26B123) T8122 PMP image is taken as well. */
static void __init gate_t8122_pmp_image_27_2(struct kunit *test)
{
	struct gate_test *t = test->priv;

	t->pmp_uuid = "C6CCB960-AC83-34A2-9493-C3131BD5AE4B";
	gt_set_string(test, gt_t8122.values, "apple,tunable-uuid", t->pmp_uuid);
	gt_run(test);
	gt_expect_enabled(test);
}

static void __init gate_t8122_no_report_pmp_link(struct kunit *test)
{
	gt_remove(test, gt_t8122.report, "apple,pmp");
	gt_run(test);
	gt_expect_untouched(test);
}

static void __init gate_t8122_pmp_enabled(struct kunit *test)
{
	gt_set_string(test, gt_t8122.pmp, "status", "okay");
	gt_run(test);
	gt_expect_refused(test);
}

static void __init gate_t8122_pmp_has_values(struct kunit *test)
{
	gt_add_u32(test, gt_t8122.pmp, "apple,dram-vendor-id", 6);
	gt_run(test);
	gt_expect_refused(test);
}

static void __init gate_t8122_no_pmp_dart(struct kunit *test)
{
	gt_remove(test, gt_t8122.pmp, "iommus");
	gt_run(test);
	gt_expect_untouched(test);
}

static void __init gate_t8122_no_dcp_report_link(struct kunit *test)
{
	gt_remove(test, gt_t8122.dcp, "apple,pmp-report");
	gt_run(test);
	gt_expect_untouched(test);
}

/* The display request must be acknowledged: the DCP waits for it. */
static void __init gate_t8122_disp_no_ack(struct kunit *test)
{
	struct gate_test *t = test->priv;

	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_bool(&t->cs, gt_node(test, gt_t8122.disp),
							 "apple,no-ack"), 0);
	gt_run(test);
	gt_expect_untouched(test);
}

static void __init gate_t8122_no_storage_request(struct kunit *test)
{
	gt_detach(test, gt_t8122.ans);
	gt_run(test);
	gt_expect_refused(test);
}

static void __init gate_t8122_not_inherited_on(struct kunit *test)
{
	gt_remove(test, gt_t8122.ps[PMP_PS_DISP_FE], "apple,inherited-on");
	gt_run(test);
	gt_expect_untouched(test);
}

static void __init gate_t8122_enabled_again(struct kunit *test)
{
	gt_run(test);
	gt_expect_enabled(test);
}

/* T8122 external display processor (dcpext) */

#define GT_T8122_DCPEXT		"/t8122-soc/dcp@31ac00000"
#define GT_T8122_DCPEXT_DART	"/t8122-soc/iommu@31930c000"
#define GT_T8122_DISPEXT_DART	"/t8122-soc/iommu@319304000"
#define GT_T8122_DCPEXT_MBOX	"/t8122-soc/mailbox@31ac08000"
#define GT_T8122_DCPEXT_PS	"/t8122-soc/power-management@2d0700000/power-controller@488"
#define GT_T8122_ATC0_COMMON	"/t8122-soc/power-management@2d0700000/power-controller@400"
#define GT_T8122_XBAR0		"/t8122-soc/mux@70304c000"
#define GT_T8122_DCPEXT_ENTRY	"/t8122-soc/pmp_report@2d03c0000/report@8"
#define GT_T8122_DCP_ROUTE	"/t8122-soc/dcp@28ec00000/typec-routes/route@0"

/* The device tree's 14.7 windows of the dcpext DARTs, and the panel's. */
static const u64 gt_t8122_dcpext_window[2] __initconst = { 0x800000000, 0x7ffff0000 };
static const u64 gt_t8122_dispext_window[2] __initconst = { 0x0, 0xfffff0000 };
static const u64 gt_t8122_panel_window[2] __initconst = { 0x10000000000, 0x1000000000 };

static const u32 gt_v14_7[3] __initconst = { 14, 7, 0 };
static const u32 gt_v27_0[3] __initconst = { 27, 0, 0 };
static const u32 gt_v27_2[3] __initconst = { 27, 2, 0 };

/* Sets, or adds, the u32 array @name of @path. */
static void __init gt_set_u32_array(struct kunit *test, const char *path, const char *name,
				    const u32 *val, size_t n)
{
	struct gate_test *t = test->priv;
	struct device_node *np = gt_node(test, path);

	if (of_property_present(np, name))
		gt_remove(test, path, name);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32_array(&t->cs, np, name, val, n), 0);
}

/* The dcpext as the boot loader marks it, with these firmware versions. */
static void __init gt_t8122_dcpext_firmware(struct kunit *test, const u32 version[3],
					    const u32 compat[3])
{
	gt_add_u32(test, GT_T8122_DCPEXT, "apple,t8122-dcpext-firmware-ready", 1);
	if (version)
		gt_set_u32_array(test, GT_T8122_DCPEXT, "apple,firmware-version", version, 3);
	gt_set_u32_array(test, GT_T8122_DCPEXT, "apple,firmware-compat", compat, 3);
}

/* The internal DCP handed over on the 27.2 (26B123) image. */
static void __init gt_t8122_dcp_v27_2(struct kunit *test)
{
	gt_set_string(test, gt_t8122.dcp, "apple,firmware-uuid", APPLE_T8122_DCP_26B123_UUID);
	gt_set_u32_array(test, gt_t8122.dcp, "apple,firmware-version", gt_v27_2, 3);
	gt_set_u32_array(test, gt_t8122.dcp, "apple,firmware-compat", gt_v27_2, 3);
}

static void __init gt_expect_window(struct kunit *test, const char *path, const u64 want[2])
{
	u64 window[2] = {};

	KUNIT_ASSERT_EQ_MSG(test, of_property_read_u64_array(gt_node(test, path),
							     "apple,dma-range", window, 2), 0,
			    "%s", path);
	KUNIT_EXPECT_EQ_MSG(test, window[0], want[0], "%s start", path);
	KUNIT_EXPECT_EQ_MSG(test, window[1], want[1], "%s size", path);
}

/*
 * On 14.7 the external display DART keeps no window of its own: it is the
 * PIODMA stream's alone, so scanout at the panel's is not disjoint from it.
 */
static void __init gt_expect_piodma_window(struct kunit *test, const u64 want[2])
{
	KUNIT_EXPECT_FALSE(test, of_property_present(gt_node(test, GT_T8122_DISPEXT_DART),
						     "apple,dma-range"));
	gt_expect_window(test, GT_T8122_DCPEXT "/piodma", want);
}

/*
 * The panel as gt_expect_enabled() checks it, and the dcpext enabled or not
 * with all it needs. When enabled, @shared says whether its scanout DART joins
 * the display subsystem's domain (disabling fbdma) or stays out (leaving fbdma
 * available for framebuffer mirroring). @window: the window both dcpext DARTs
 * must have, NULL for the device tree's own (the display DART's moved to the
 * PIODMA stream when enabled).
 */
static void __init gt_expect_dcpext_mode(struct kunit *test, bool enabled, bool shared,
					 const u64 *window)
{
	struct device_node *display = gt_node(test, gt_t8122.display);
	struct device_node *entry = gt_node(test, GT_T8122_DCPEXT_ENTRY);
	struct of_phandle_args args;

	gt_expect_enabled(test);
	KUNIT_EXPECT_EQ(test, gt_okay(test, GT_T8122_DCPEXT), enabled);
	KUNIT_EXPECT_EQ(test, gt_okay(test, GT_T8122_DCPEXT_DART), enabled);
	KUNIT_EXPECT_EQ(test, gt_okay(test, GT_T8122_DISPEXT_DART), enabled);
	KUNIT_EXPECT_EQ(test, gt_okay(test, GT_T8122_DCPEXT_MBOX), enabled);
	KUNIT_EXPECT_EQ(test, gt_okay(test, GT_T8122_XBAR0), enabled);
	KUNIT_EXPECT_FALSE(test, of_property_read_bool(gt_node(test, GT_T8122_ATC0_COMMON),
						       "apple,always-on"));
	KUNIT_EXPECT_EQ(test, of_property_read_bool(entry, "apple,always-on"), enabled);
	KUNIT_EXPECT_EQ(test, of_property_read_bool(entry, "apple,soc-device-record"), enabled);
	KUNIT_EXPECT_EQ(test, of_property_read_bool(entry, "apple,defer-startup-ack"), enabled);
	KUNIT_EXPECT_EQ(test, gt_u32(test, GT_T8122_DCPEXT_PS, "apple,min-state"),
			enabled ? PMGR_PS_ACTIVE : 4);
	KUNIT_EXPECT_EQ(test, of_count_phandle_with_args(display, "iommus", "#iommu-cells"),
			(enabled && shared) ? 2 : 1);
	if (enabled) {
		if (shared) {
			KUNIT_ASSERT_EQ(test, of_parse_phandle_with_args(display, "iommus",
									 "#iommu-cells", 1, &args),
					0);
			KUNIT_EXPECT_PTR_EQ(test, args.np, gt_node(test, GT_T8122_DISPEXT_DART));
			of_node_put(args.np);
		}
		KUNIT_EXPECT_EQ(test, gt_okay(test, GT_T8122_DCPEXT "/fbdma"), !shared);
	}
	gt_expect_window(test, GT_T8122_DCPEXT_DART, window ?: gt_t8122_dcpext_window);
	if (enabled && !window) {
		gt_expect_piodma_window(test, gt_t8122_dispext_window);
	} else {
		gt_expect_window(test, GT_T8122_DISPEXT_DART, window ?: gt_t8122_dispext_window);
		KUNIT_EXPECT_FALSE(test, of_property_present(gt_node(test,
								     GT_T8122_DCPEXT "/piodma"),
							     "apple,dma-range"));
	}
	/* The panel's own window stays as it is. */
	gt_expect_window(test, "/t8122-soc/iommu@28d30c000", gt_t8122_panel_window);
}

static void __init gt_expect_dcpext(struct kunit *test, bool enabled, const u64 *window)
{
	gt_expect_dcpext_mode(test, enabled, enabled, window);
}

/* Without the boot loader's firmware-ready mark the dcpext stays disabled. */
static void __init gate_t8122_dcpext_not_ready(struct kunit *test)
{
	gt_set_u32_array(test, GT_T8122_DCPEXT, "apple,firmware-compat", gt_v14_7, 3);
	gt_run(test);
	gt_expect_dcpext(test, false, NULL);
	/* Nor the internal DCP's Type-C route, which goes with it. */
	KUNIT_EXPECT_FALSE(test, gt_okay(test, GT_T8122_DCP_ROUTE));
}

/*
 * gate_t8122_dcpext_piodma_window() alone: a window the PIODMA stream already
 * has stays, and a display DART without one changes nothing.
 */
static void __init gate_t8122_dcpext_piodma_own_window(struct kunit *test)
{
	struct device_node *piodma = gt_node(test, GT_T8122_DCPEXT "/piodma");
	struct device_node *disp_dart = gt_node(test, GT_T8122_DISPEXT_DART);
	static const u32 own[4] __initconst = { 0x8, 0x0, 0x7, 0xffff0000 };
	struct gate_test *t = test->priv;
	struct of_changeset cs, none;

	gt_set_u32_array(test, GT_T8122_DCPEXT "/piodma", "apple,dma-range",
			 own, ARRAY_SIZE(own));
	KUNIT_ASSERT_EQ(test, of_changeset_apply(&t->cs), 0);
	of_changeset_init(&cs);
	KUNIT_ASSERT_EQ(test, gate_t8122_dcpext_piodma_window(&cs, piodma, disp_dart), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_apply(&cs), 0);
	gt_expect_piodma_window(test, gt_t8122_dcpext_window);

	of_changeset_init(&none);
	KUNIT_EXPECT_EQ(test, gate_t8122_dcpext_piodma_window(&none, piodma, disp_dart), 0);
	KUNIT_EXPECT_TRUE(test, list_empty(&none.entries));
	of_changeset_destroy(&none);

	KUNIT_EXPECT_EQ(test, of_changeset_revert(&cs), 0);
	of_changeset_destroy(&cs);
	gt_expect_window(test, GT_T8122_DISPEXT_DART, gt_t8122_dispext_window);
}

/* On 14.7.0 it starts with the device tree's windows. */
static void __init gate_t8122_dcpext_v14_7(struct kunit *test)
{
	gt_t8122_dcpext_firmware(test, gt_v14_7, gt_v14_7);
	gt_run(test);
	gt_expect_dcpext(test, true, NULL);
	KUNIT_EXPECT_FALSE(test, apple_t8122_dcpext_v27_2(gt_node(test, GT_T8122_DCPEXT)));
	/* And the internal DCP's Type-C route with it, for the closed lid. */
	KUNIT_EXPECT_TRUE(test, gt_okay(test, GT_T8122_DCP_ROUTE));
}

/*
 * The internal DCP's Type-C route without a display crossbar is left alone,
 * and the dcpext starts as it does without the route.
 */
static void __init gate_t8122_dcpext_panel_route_no_crossbar(struct kunit *test)
{
	gt_remove(test, gt_t8122.dcp, "mux-controls");
	gt_t8122_dcpext_firmware(test, gt_v14_7, gt_v14_7);
	gt_run(test);
	gt_expect_dcpext(test, true, NULL);
	KUNIT_EXPECT_FALSE(test, gt_okay(test, GT_T8122_DCP_ROUTE));
}

/* The boot loader's default marker (<2>) is accepted alongside <1>. */
static void __init gate_t8122_dcpext_loader_default_marker(struct kunit *test)
{
	gt_add_u32(test, GT_T8122_DCPEXT, "apple,t8122-dcpext-firmware-ready", 2);
	gt_set_u32_array(test, GT_T8122_DCPEXT, "apple,firmware-version", gt_v14_7, 3);
	gt_set_u32_array(test, GT_T8122_DCPEXT, "apple,firmware-compat", gt_v14_7, 3);
	gt_add_bool(test, GT_T8122_DCPEXT, "apple,no-shared-display-dart");
	gt_run(test);
	gt_expect_dcpext_mode(test, true, false, NULL);
}

/* Any marker value other than 1 or 2 is refused. */
static void __init gate_t8122_dcpext_other_marker(struct kunit *test)
{
	gt_add_u32(test, GT_T8122_DCPEXT, "apple,t8122-dcpext-firmware-ready", 3);
	gt_set_u32_array(test, GT_T8122_DCPEXT, "apple,firmware-compat", gt_v14_7, 3);
	gt_run(test);
	gt_expect_dcpext(test, false, NULL);
}

/* apple,no-shared-display-dart keeps dispext0_dart out and leaves fbdma on. */
static void __init gate_t8122_dcpext_board_mirrors(struct kunit *test)
{
	gt_t8122_dcpext_firmware(test, gt_v14_7, gt_v14_7);
	gt_add_bool(test, GT_T8122_DCPEXT, "apple,no-shared-display-dart");
	gt_run(test);
	gt_expect_dcpext_mode(test, true, false, NULL);
}

/* apple,no-shared-display-dart without an fbdma child is refused. */
static void __init gate_t8122_dcpext_board_no_fbdma(struct kunit *test)
{
	gt_t8122_dcpext_firmware(test, gt_v14_7, gt_v14_7);
	gt_add_bool(test, GT_T8122_DCPEXT, "apple,no-shared-display-dart");
	gt_detach(test, GT_T8122_DCPEXT "/fbdma");
	gt_run(test);
	gt_expect_dcpext(test, false, NULL);
}

/* On 27.2 with apple,no-shared-display-dart, DARTs get the panel window and fbdma stays on. */
static void __init gate_t8122_dcpext_v27_2_mirrors(struct kunit *test)
{
	gt_t8122_dcp_v27_2(test);
	gt_t8122_dcpext_firmware(test, gt_v27_2, gt_v27_2);
	gt_add_bool(test, GT_T8122_DCPEXT, "apple,no-shared-display-dart");
	gt_run(test);
	gt_expect_dcpext_mode(test, true, false, gt_t8122_panel_window);
}

/*
 * On the 27.2 image, beside an internal DCP handed over on it, it starts
 * with the panel's window on both of its DARTs.
 */
static void __init gate_t8122_dcpext_v27_2(struct kunit *test)
{
	gt_t8122_dcp_v27_2(test);
	gt_t8122_dcpext_firmware(test, gt_v27_2, gt_v27_2);
	gt_run(test);
	gt_expect_dcpext(test, true, gt_t8122_panel_window);
	KUNIT_EXPECT_TRUE(test, apple_t8122_dcpext_v27_2(gt_node(test, GT_T8122_DCPEXT)));
	/* The internal DCP itself is not the external processor. */
	KUNIT_EXPECT_FALSE(test, apple_t8122_dcpext_v27_2(gt_node(test, gt_t8122.dcp)));
	KUNIT_EXPECT_FALSE(test, apple_t8122_dcpext_v27_2(NULL));
	/* The lid is followed on the 14.7.0 firmware only. */
	KUNIT_EXPECT_FALSE(test, gt_okay(test, GT_T8122_DCP_ROUTE));
}

/* 27.2.0 next to an internal DCP on its 14.x image is not the 27.2 image. */
static void __init gate_t8122_dcpext_v27_2_internal_v14(struct kunit *test)
{
	gt_t8122_dcpext_firmware(test, gt_v27_2, gt_v27_2);
	gt_run(test);
	gt_expect_dcpext(test, false, NULL);
	KUNIT_EXPECT_FALSE(test, apple_t8122_dcpext_v27_2(gt_node(test, GT_T8122_DCPEXT)));
}

/* Both its version and its compatibility must be 27.2.0. */
static void __init gate_t8122_dcpext_v27_2_other_version(struct kunit *test)
{
	gt_t8122_dcp_v27_2(test);
	gt_t8122_dcpext_firmware(test, gt_v27_0, gt_v27_2);
	gt_run(test);
	gt_expect_dcpext(test, false, NULL);
	KUNIT_EXPECT_FALSE(test, apple_t8122_dcpext_v27_2(gt_node(test, GT_T8122_DCPEXT)));
}

static void __init gate_t8122_dcpext_v27_2_no_version(struct kunit *test)
{
	gt_t8122_dcp_v27_2(test);
	gt_t8122_dcpext_firmware(test, NULL, gt_v27_2);
	gt_run(test);
	gt_expect_dcpext(test, false, NULL);
}

static void __init gate_t8122_dcpext_other_firmware(struct kunit *test)
{
	gt_t8122_dcp_v27_2(test);
	gt_t8122_dcpext_firmware(test, gt_v27_0, gt_v27_0);
	gt_run(test);
	gt_expect_dcpext(test, false, NULL);
}

/* Without the panel's window there is none to give it: nothing changes. */
static void __init gate_t8122_dcpext_v27_2_no_panel_window(struct kunit *test)
{
	gt_t8122_dcp_v27_2(test);
	gt_t8122_dcpext_firmware(test, gt_v27_2, gt_v27_2);
	gt_remove(test, "/t8122-soc/iommu@28d30c000", "apple,dma-range");
	gt_run(test);
	gt_expect_enabled(test);
	KUNIT_EXPECT_FALSE(test, gt_okay(test, GT_T8122_DCPEXT));
	KUNIT_EXPECT_FALSE(test, gt_okay(test, GT_T8122_DCPEXT_DART));
	KUNIT_EXPECT_FALSE(test, gt_okay(test, GT_T8122_DISPEXT_DART));
	KUNIT_EXPECT_FALSE(test, of_property_read_bool(gt_node(test, GT_T8122_DCPEXT_ENTRY),
						       "apple,always-on"));
	gt_expect_window(test, GT_T8122_DCPEXT_DART, gt_t8122_dcpext_window);
	gt_expect_window(test, GT_T8122_DISPEXT_DART, gt_t8122_dispext_window);
}

/*
 * gate_t8122_dcpext_alias() alone: it copies one window (start and size)
 * onto both DARTs, and takes nothing else.
 */
static void __init gate_t8122_dcpext_alias_window(struct kunit *test)
{
	struct device_node *dart = gt_node(test, GT_T8122_DCPEXT_DART);
	struct device_node *disp_dart = gt_node(test, GT_T8122_DISPEXT_DART);
	static const u32 short_window[2] __initconst = { 0x100, 0x0 };
	struct gate_test *t = test->priv;
	struct of_changeset cs;

	of_changeset_init(&cs);
	KUNIT_ASSERT_EQ(test, gate_t8122_dcpext_alias(&cs, dart, disp_dart), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_apply(&cs), 0);
	gt_expect_window(test, GT_T8122_DCPEXT_DART, gt_t8122_panel_window);
	gt_expect_window(test, GT_T8122_DISPEXT_DART, gt_t8122_panel_window);
	KUNIT_EXPECT_EQ(test, of_changeset_revert(&cs), 0);
	of_changeset_destroy(&cs);
	gt_expect_window(test, GT_T8122_DCPEXT_DART, gt_t8122_dcpext_window);
	gt_expect_window(test, GT_T8122_DISPEXT_DART, gt_t8122_dispext_window);

	/* A window that is not one start and one size is refused. */
	gt_set_u32_array(test, "/t8122-soc/iommu@28d30c000", "apple,dma-range",
			 short_window, ARRAY_SIZE(short_window));
	KUNIT_ASSERT_EQ(test, of_changeset_apply(&t->cs), 0);
	of_changeset_init(&cs);
	KUNIT_EXPECT_EQ(test, gate_t8122_dcpext_alias(&cs, dart, disp_dart), -ENODEV);
	KUNIT_EXPECT_TRUE(test, list_empty(&cs.entries));
	of_changeset_destroy(&cs);
}

/* A legacy crossbar without runtime PM still pins ATC common on. */
static void __init gate_t8122_dcpext_xbar_legacy_common(struct kunit *test)
{
	gt_t8122_dcpext_firmware(test, gt_v14_7, gt_v14_7);
	gt_set_string(test, GT_T8122_XBAR0, "compatible", "apple,t6020-display-crossbar");
	gt_run(test);
	gt_expect_enabled(test);
	KUNIT_EXPECT_TRUE(test, gt_okay(test, GT_T8122_DCPEXT));
	KUNIT_EXPECT_TRUE(test, gt_okay(test, GT_T8122_XBAR0));
	KUNIT_EXPECT_TRUE(test, of_property_read_bool(gt_node(test, GT_T8122_ATC0_COMMON),
						      "apple,always-on"));
}

/* A T6031 crossbar uses runtime PM and does not pin ATC common on. */
static void __init gate_t8122_dcpext_xbar_t6031_common(struct kunit *test)
{
	static const char * const compat[] = {
		"apple,t6031-display-crossbar",
		"apple,t6020-display-crossbar",
	};
	struct gate_test *t = test->priv;

	gt_t8122_dcpext_firmware(test, gt_v14_7, gt_v14_7);
	gt_remove(test, GT_T8122_XBAR0, "compatible");
	KUNIT_ASSERT_EQ(test,
			of_changeset_add_prop_string_array(&t->cs,
							   gt_node(test, GT_T8122_XBAR0),
							   "compatible", compat,
							   ARRAY_SIZE(compat)),
			0);
	gt_run(test);
	gt_expect_enabled(test);
	KUNIT_EXPECT_TRUE(test, gt_okay(test, GT_T8122_DCPEXT));
	KUNIT_EXPECT_TRUE(test, gt_okay(test, GT_T8122_XBAR0));
	KUNIT_EXPECT_FALSE(test, of_property_read_bool(gt_node(test, GT_T8122_ATC0_COMMON),
						       "apple,always-on"));
}

static void __init gt_t6031_dcpext_prepare(struct kunit *test, bool ready)
{
	const char *dcpext = "/soc/dcpext@38ac00000";

	gt_set_compat_pair(test, dcpext, "apple,t6031-dcpext", "apple,dcpext");
	if (ready)
		gt_add_u32(test, dcpext, "apple,t6031-dcpext-firmware-ready", 1);
	gt_set_u32_array(test, dcpext, "apple,firmware-version", gt_v14_7, 3);
	gt_set_u32_array(test, dcpext, "apple,firmware-compat", gt_v14_7, 3);
	gt_add_u32(test, dcpext, "memory-region", 1);
}

/* T6031 dcpext0 on 14.7.0 starts with its power domains, PMP request and PIODMA window. */
static void __init gate_t6031_dcpext_v14_7(struct kunit *test)
{
	gt_t6031_dcpext_prepare(test, true);
	gt_run(test);
	gt_expect_enabled(test);
	KUNIT_EXPECT_TRUE(test, gt_okay(test, "/soc/dcpext@38ac00000"));
	KUNIT_EXPECT_TRUE(test, gt_okay(test, "/soc/iommu@38930c000"));
	KUNIT_EXPECT_TRUE(test, gt_okay(test, "/soc/iommu@389304000"));
	KUNIT_EXPECT_TRUE(test, gt_okay(test, "/soc/mailbox@38ac08000"));
	KUNIT_EXPECT_TRUE(test, gt_okay(test, "/soc/pmp_report@2903c0000/report@11"));
	KUNIT_EXPECT_EQ(test, gt_u32(test, "/soc/power-management@292280000/power-controller@310",
				     "apple,min-state"), PMGR_PS_ACTIVE);
	KUNIT_EXPECT_EQ(test, gt_u32(test, "/soc/power-management@292280000/power-controller@318",
				     "apple,min-state"), PMGR_PS_ACTIVE);
	KUNIT_EXPECT_FALSE(test, of_property_present(gt_node(test, "/soc/iommu@389304000"),
						     "apple,dma-range"));
	KUNIT_EXPECT_TRUE(test, of_property_present(gt_node(test, "/soc/dcpext@38ac00000/piodma"),
						    "apple,dma-range"));
}

/* Without the boot loader's ready marker, T6031 dcpext0 stays disabled. */
static void __init gate_t6031_dcpext_not_ready(struct kunit *test)
{
	gt_t6031_dcpext_prepare(test, false);
	gt_run(test);
	gt_expect_enabled(test);
	KUNIT_EXPECT_FALSE(test, gt_okay(test, "/soc/dcpext@38ac00000"));
	KUNIT_EXPECT_FALSE(test, gt_okay(test, "/soc/iommu@38930c000"));
	KUNIT_EXPECT_FALSE(test, gt_okay(test, "/soc/iommu@389304000"));
	KUNIT_EXPECT_FALSE(test, gt_okay(test, "/soc/mailbox@38ac08000"));
}

/* The case and suite structs outlive init: only the functions are init code. */
static struct kunit_case gate_t6031_cases[] __refdata = {
	KUNIT_CASE(gate_t6031_default_on),
	KUNIT_CASE(gate_t6031_no_dcp_marker),
	KUNIT_CASE(gate_t6031_no_display_marker),
	KUNIT_CASE(gate_t6031_marker_not_one),
	KUNIT_CASE(gate_t6031_t6030_marker),
	KUNIT_CASE(gate_t6031_no_pmp_values),
	KUNIT_CASE(gate_t6031_incomplete_pmp_values),
	KUNIT_CASE(gate_t6031_t6030_pmp_image),
	KUNIT_CASE(gate_t6031_other_pmp_image),
	KUNIT_CASE(gate_t6031_pmp_image_27_2),
	KUNIT_CASE(gate_t6031_t6030_power_layout),
	KUNIT_CASE(gate_t6031_not_inherited_on),
	KUNIT_CASE(gate_t6031_no_report_pmp_link),
	KUNIT_CASE(gate_t6031_pmp_enabled),
	KUNIT_CASE(gate_t6031_pmp_has_values),
	KUNIT_CASE(gate_t6031_no_dcp_report_link),
	KUNIT_CASE(gate_t6031_dcp_links_storage),
	KUNIT_CASE(gate_t6031_disp_not_always_on),
	KUNIT_CASE(gate_t6031_no_storage_request),
	KUNIT_CASE(gate_t6031_ext_fe_before_cpu),
	KUNIT_CASE(gate_t6031_ext_cpu_first_rejected),
	KUNIT_CASE(gate_t6031_ext_dart_on_fe_rejected),
	KUNIT_CASE(gate_t6031_ext_cpu_before_fe),
	KUNIT_CASE(gate_t6031_dcpext_v14_7),
	KUNIT_CASE(gate_t6031_dcpext_not_ready),
	KUNIT_CASE(gate_t6034_handoff),
	KUNIT_CASE(gate_t6034_t6031_markers),
	KUNIT_CASE(gate_t6034_t6031_values_only),
	KUNIT_CASE(gate_t6034_pmp_image_27_2),
	KUNIT_CASE(gate_t6031_enabled_again),
	{}
};

static struct kunit_suite gate_t6031_suite __refdata = {
	.name = "apple-display-gate-t6031",
	.suite_init = gt_suite_init_t6031,
	.init = gt_init_t6031,
	.exit = gt_exit,
	.test_cases = gate_t6031_cases,
};

static struct kunit_case gate_t6030_cases[] __refdata = {
	KUNIT_CASE(gate_t6030_default_on),
	KUNIT_CASE(gate_t6030_no_marker),
	KUNIT_CASE(gate_t6030_t6031_power_layout),
	KUNIT_CASE(gate_t6030_other_pmp_image),
	KUNIT_CASE(gate_t6030_pmp_image_27_2),
	KUNIT_CASE(gate_t6030_enabled_again),
	KUNIT_CASE(gate_t6030_fast_die_effort),
	KUNIT_CASE(gate_t6030_fast_die_preserves_existing),
	KUNIT_CASE(gate_t6030_engine_requests),
	KUNIT_CASE(gate_t6030_engines_untouched),
	{}
};

static struct kunit_suite gate_t6030_suite __refdata = {
	.name = "apple-display-gate-t6030",
	.suite_init = gt_suite_init_t6030,
	.init = gt_init_t6030,
	.exit = gt_exit,
	.test_cases = gate_t6030_cases,
};

static struct kunit_case gate_t8122_cases[] __refdata = {
	KUNIT_CASE(gate_t8122_default_on),
	KUNIT_CASE(gate_t8122_no_marker),
	KUNIT_CASE(gate_t8122_no_pmp_values),
	KUNIT_CASE(gate_t8122_t6031_pmp_image),
	KUNIT_CASE(gate_t8122_no_report_pmp_link),
	KUNIT_CASE(gate_t8122_pmp_image_27_2),
	KUNIT_CASE(gate_t8122_pmp_enabled),
	KUNIT_CASE(gate_t8122_pmp_has_values),
	KUNIT_CASE(gate_t8122_no_pmp_dart),
	KUNIT_CASE(gate_t8122_no_dcp_report_link),
	KUNIT_CASE(gate_t8122_disp_no_ack),
	KUNIT_CASE(gate_t8122_no_storage_request),
	KUNIT_CASE(gate_t8122_not_inherited_on),
	KUNIT_CASE(gate_t8122_dcpext_not_ready),
	KUNIT_CASE(gate_t8122_dcpext_v14_7),
	KUNIT_CASE(gate_t8122_dcpext_panel_route_no_crossbar),
	KUNIT_CASE(gate_t8122_dcpext_piodma_own_window),
	KUNIT_CASE(gate_t8122_dcpext_loader_default_marker),
	KUNIT_CASE(gate_t8122_dcpext_other_marker),
	KUNIT_CASE(gate_t8122_dcpext_board_mirrors),
	KUNIT_CASE(gate_t8122_dcpext_board_no_fbdma),
	KUNIT_CASE(gate_t8122_dcpext_v27_2),
	KUNIT_CASE(gate_t8122_dcpext_v27_2_mirrors),
	KUNIT_CASE(gate_t8122_dcpext_v27_2_internal_v14),
	KUNIT_CASE(gate_t8122_dcpext_v27_2_other_version),
	KUNIT_CASE(gate_t8122_dcpext_v27_2_no_version),
	KUNIT_CASE(gate_t8122_dcpext_other_firmware),
	KUNIT_CASE(gate_t8122_dcpext_v27_2_no_panel_window),
	KUNIT_CASE(gate_t8122_dcpext_alias_window),
	KUNIT_CASE(gate_t8122_dcpext_xbar_legacy_common),
	KUNIT_CASE(gate_t8122_dcpext_xbar_t6031_common),
	KUNIT_CASE(gate_t8122_enabled_again),
	{}
};

static struct kunit_suite gate_t8122_suite __refdata = {
	.name = "apple-display-gate-t8122",
	.suite_init = gt_suite_init_t8122,
	.init = gt_init_t8122,
	.exit = gt_exit,
	.test_cases = gate_t8122_cases,
};

/*
 * T6041: the steps of the external display power-up. No test tree here: the
 * steps are what decides between a late power-up and the internal panel.
 */
static void __init gate_t6041_staged_steps(struct kunit *test)
{
	static const struct {
		enum staged_state from;
		enum staged_event event;
		enum staged_state to;
	} steps[] = {
		{ STAGED_WAITING, STAGED_PMP_BOUND, STAGED_STARTED },
		{ STAGED_WAITING, STAGED_DEADLINE, STAGED_RELEASED },
		{ STAGED_WAITING, STAGED_PMP_FAILED, STAGED_FALLBACK },
		/* A PMP from an encrypted root, bound after the deadline. */
		{ STAGED_RELEASED, STAGED_PMP_BOUND, STAGED_STARTED },
		{ STAGED_RELEASED, STAGED_DEADLINE, STAGED_RELEASED },
		{ STAGED_RELEASED, STAGED_PMP_FAILED, STAGED_FALLBACK },
		/* Started and fallen back are for the rest of the boot. */
		{ STAGED_STARTED, STAGED_PMP_BOUND, STAGED_STARTED },
		{ STAGED_STARTED, STAGED_DEADLINE, STAGED_STARTED },
		{ STAGED_STARTED, STAGED_PMP_FAILED, STAGED_STARTED },
		{ STAGED_FALLBACK, STAGED_PMP_BOUND, STAGED_FALLBACK },
		{ STAGED_FALLBACK, STAGED_DEADLINE, STAGED_FALLBACK },
		{ STAGED_FALLBACK, STAGED_PMP_FAILED, STAGED_FALLBACK },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(steps); i++)
		KUNIT_EXPECT_EQ_MSG(test, staged_next(steps[i].from, steps[i].event), steps[i].to,
				    "step %u", i);
}

static struct kunit_case gate_t6041_cases[] __refdata = {
	KUNIT_CASE(gate_t6041_staged_steps),
	{}
};

static struct kunit_suite gate_t6041_suite __refdata = {
	.name = "apple-display-gate-t6041",
	.test_cases = gate_t6041_cases,
};

/*
 * T6041 on the J616c. Its test tree is at the root, so it is applied only
 * where there is no display subsystem; the chains are reverted after each
 * case, the tree stays.
 */
static const struct gt_soc gt_t6041_max __initconst = {
	.soc = &gate_t6041_max,
	.fixture = __dtbo_t6041_gate_test_begin,
	.fixture_end = __dtbo_t6041_gate_test_end,
};

static bool gt_max_live __initdata;
static struct property *gt_max_display_status __initdata;

static int __init gt_max_suite_init(struct kunit_suite *suite)
{
	struct device_node *display __free(device_node) =
		of_find_node_by_path("/display-subsystem");
	struct of_changeset cs;
	unsigned int i;
	int ret;

	gt_max_live = !!display;
	if (gt_max_live)
		return 0;
	ret = of_overlay_fdt_apply(gt_t6041_max.fixture,
				   gt_t6041_max.fixture_end - gt_t6041_max.fixture,
				   &gt_fixture_t6041, NULL);
	if (ret)
		return ret;

	/*
	 * Root children become platform devices as soon as their status
	 * changes. Claim the synthetic processors and display for the life
	 * of the overlay: a real DCP probe would disable the test routes
	 * from inside the gate's OF reconfiguration notifier.
	 */
	for (i = 0; i < ARRAY_SIZE(t6041_max_stages); i++) {
		const struct gate_staged *st = &t6041_max_stages[i];
		struct device_node *dcp __free(device_node) =
			of_find_node_by_path(st->nodes[st->nr - 1]);

		if (!dcp || !of_node_check_flag(dcp, OF_OVERLAY) || of_device_is_available(dcp))
			return -EINVAL;
		of_node_set_flag(dcp, OF_POPULATED);
	}
	display = of_find_node_by_path("/display-subsystem");
	if (!display || !of_node_check_flag(display, OF_OVERLAY) || of_device_is_available(display))
		return -EINVAL;
	of_node_set_flag(display, OF_POPULATED);
	of_changeset_init(&cs);
	ret = of_changeset_update_prop_string(&cs, display, "status", "okay");
	if (!ret)
		ret = of_changeset_apply(&cs);
	of_changeset_destroy(&cs);
	return ret;
}

static int __init gt_max_init(struct kunit *test)
{
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(t6041_max_cs); i++)
		of_changeset_init(&t6041_max_cs[i]);
	ret = gt_init(test, &gt_t6041_max);
	if (!ret && gt_max_live)
		kunit_skip(test, "the booted device tree has its own display subsystem");
	return ret;
}

static void __init gt_max_exit(struct kunit *test)
{
	unsigned int i;

	/* The later chain's iommus edit builds on the earlier one's. */
	for (i = ARRAY_SIZE(t6041_max_cs); i--;) {
		of_changeset_revert(&t6041_max_cs[i]);
		of_changeset_destroy(&t6041_max_cs[i]);
	}
	gt_exit(test);
}

/* The test's edits, then the gate; the display subsystem's status property is noted before. */
static void __init gt_max_run(struct kunit *test)
{
	struct gate_test *t = test->priv;
	unsigned int i;

	KUNIT_ASSERT_EQ(test, of_changeset_apply(&t->cs), 0);
	for (i = 0; i < ARRAY_SIZE(t6041_max_cs); i++)
		of_changeset_init(&t6041_max_cs[i]);
	gt_max_display_status = of_find_property(gt_node(test, "/display-subsystem"), "status",
						 NULL);
	gate_t6041_max_run();
}

/* The processor's data and heap regions, as the boot loader fills them. */
static void __init gt_max_fill(struct kunit *test, unsigned int i)
{
	char path[48];

	snprintf(path, sizeof(path), "/reserved-memory/dcpext%u-data", i);
	gt_set_string(test, path, "status", "okay");
	snprintf(path, sizeof(path), "/reserved-memory/dcpext%u-heap", i);
	gt_set_string(test, path, "status", "okay");
}

static void __init gt_max_expect_chain(struct kunit *test, unsigned int i, bool enabled)
{
	const struct gate_staged *st = &t6041_max_stages[i];
	struct device_node *routes, *route;
	unsigned int n, nr_routes = 0;

	for (n = 0; n < st->nr; n++)
		KUNIT_EXPECT_EQ_MSG(test, gt_okay(test, st->nodes[n]), enabled, "%s", st->nodes[n]);
	if (!st->dt_routes)
		return;
	/* A chain that takes its routes from the tree has every one of them. */
	routes = staged_routes(st);
	KUNIT_ASSERT_NOT_NULL(test, routes);
	for_each_child_of_node(routes, route) {
		KUNIT_EXPECT_EQ_MSG(test, of_device_is_available(route), enabled, "%pOF", route);
		nr_routes++;
	}
	of_node_put(routes);
	KUNIT_EXPECT_GT(test, nr_routes, 0);
}

/*
 * The display subsystem keeps its status property (the gate never wrote it)
 * and has the internal DART's entry, then the display DARTs of the chains in
 * @mask, in order.
 */
static void __init gt_max_expect_display(struct kunit *test, unsigned int mask)
{
	struct device_node *display = gt_node(test, "/display-subsystem");
	struct of_phandle_args args;
	unsigned int i, entry = 1;

	KUNIT_EXPECT_PTR_EQ(test, of_find_property(display, "status", NULL), gt_max_display_status);
	KUNIT_EXPECT_TRUE(test, of_device_is_available(display));
	KUNIT_EXPECT_EQ(test, of_count_phandle_with_args(display, "iommus", "#iommu-cells"),
			1 + hweight32(mask));
	for (i = 0; i < ARRAY_SIZE(t6041_max_stages); i++) {
		if (!(mask & BIT(i)))
			continue;
		KUNIT_ASSERT_EQ(test, of_parse_phandle_with_args(display, "iommus", "#iommu-cells",
								 entry++, &args), 0);
		KUNIT_EXPECT_PTR_EQ(test, args.np, gt_node(test, t6041_max_stages[i].dart));
		KUNIT_EXPECT_EQ(test, args.args[0], 0);
		of_node_put(args.np);
	}
}

/* Without a PMP, both chains whose processors have memory are enabled. */
static void __init gate_t6041_max_enabled(struct kunit *test)
{
	struct device_node *pmp = of_find_node_by_path("/pmp@500700000");

	KUNIT_EXPECT_NULL(test, pmp);
	of_node_put(pmp);
	gt_max_fill(test, 0);
	gt_max_fill(test, 1);
	gt_max_run(test);
	gt_max_expect_chain(test, 0, true);
	gt_max_expect_chain(test, 1, true);
	gt_max_expect_display(test, BIT(0) | BIT(1));
	/* The pin controller of the HDMI converter's hotplug input, with the chain. */
	KUNIT_EXPECT_TRUE(test, gt_okay(test, "/pinctrl@510824000"));
}

/* A boot loader that fills nothing leaves everything as it is. */
static void __init gate_t6041_max_no_memory(struct kunit *test)
{
	gt_max_run(test);
	gt_max_expect_chain(test, 0, false);
	gt_max_expect_chain(test, 1, false);
	gt_max_expect_chain(test, 2, false);
	gt_max_expect_chain(test, 3, false);
	gt_max_expect_display(test, 0);
	KUNIT_EXPECT_FALSE(test, gt_okay(test, "/pinctrl@510824000"));
}

/*
 * The hotplug pin controller is a shared supplier, not part of the chain:
 * already enabled (a board whose USB4 routers use its pins), it does not
 * refuse the HDMI chain, and it stays enabled.
 */
static void __init gate_t6041_max_shared_pins(struct kunit *test)
{
	gt_max_fill(test, 0);
	gt_max_fill(test, 1);
	gt_set_string(test, "/pinctrl@510824000", "status", "okay");
	gt_max_run(test);
	gt_max_expect_chain(test, 0, true);
	gt_max_expect_chain(test, 1, true);
	gt_max_expect_display(test, BIT(0) | BIT(1));
	KUNIT_EXPECT_TRUE(test, gt_okay(test, "/pinctrl@510824000"));
}

/* With dcpext2 filled too, the second USB-C chain comes up after dcpext1's, its DART last. */
static void __init gate_t6041_max_second_usbc(struct kunit *test)
{
	gt_max_fill(test, 0);
	gt_max_fill(test, 1);
	gt_max_fill(test, 2);
	gt_max_run(test);
	gt_max_expect_chain(test, 0, true);
	gt_max_expect_chain(test, 1, true);
	gt_max_expect_chain(test, 2, true);
	gt_max_expect_chain(test, 3, false);
	gt_max_expect_display(test, BIT(0) | BIT(1) | BIT(2));
}

static void __init gt_max_expect_no_device(struct kunit *test, const char *path)
{
	struct platform_device *pdev = of_find_device_by_node(gt_node(test, path));

	KUNIT_EXPECT_NULL_MSG(test, pdev, "%s was populated as a platform device", path);
	platform_device_put(pdev);
}

/* With all four filled, every external chain comes up, dcpext3's last. */
static void __init gate_t6041_max_all_externals(struct kunit *test)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(t6041_max_stages); i++)
		gt_max_fill(test, i);
	gt_max_run(test);
	for (i = 0; i < ARRAY_SIZE(t6041_max_stages); i++) {
		const struct gate_staged *st = &t6041_max_stages[i];

		gt_max_expect_chain(test, i, true);
		gt_max_expect_no_device(test, st->nodes[st->nr - 1]);
	}
	gt_max_expect_display(test, BIT(0) | BIT(1) | BIT(2) | BIT(3));
	gt_max_expect_no_device(test, "/display-subsystem");
}

/*
 * dcpext3 takes its routes from the tree: with a route to a fourth Type-C port,
 * as the J575c has, that route comes up with the chain too.
 */
static void __init gate_t6041_max_dt_routes(struct kunit *test)
{
	struct gate_test *t = test->priv;
	struct device_node *route;

	route = of_changeset_create_node(&t->cs, gt_node(test, "/dcp@306e00000/typec-routes"),
					 "route@3");
	KUNIT_ASSERT_NOT_NULL(test, route);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_u32(&t->cs, route, "reg", 3), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_add_prop_string(&t->cs, route, "status", "disabled"), 0);
	gt_max_fill(test, 3);
	gt_max_run(test);
	gt_max_expect_chain(test, 3, true);
	KUNIT_EXPECT_TRUE(test, gt_okay(test, "/dcp@306e00000/typec-routes/route@3"));
	gt_max_expect_display(test, BIT(3));
}

static void __init gt_max_expect_dt_routes_refused(struct kunit *test)
{
	const struct gate_staged *st = &t6041_max_stages[3];
	struct device_node *display = gt_node(test, "/display-subsystem");
	unsigned int n;

	gt_max_fill(test, 3);
	gt_max_run(test);
	for (n = 0; n < st->nr; n++)
		KUNIT_EXPECT_FALSE_MSG(test, gt_okay(test, st->nodes[n]), "%s", st->nodes[n]);
	gt_max_expect_display(test, 0);

	/* Direct application refuses it too and leaves the changeset untouched. */
	if (gt_okay(test, st->nodes[st->nr - 1]))
		return;
	KUNIT_EXPECT_EQ(test, t6041_max_apply(3, display), -ENODEV);
	for (n = 0; n < st->nr; n++)
		KUNIT_EXPECT_FALSE_MSG(test, gt_okay(test, st->nodes[n]), "%s", st->nodes[n]);
	gt_max_expect_display(test, 0);
}

/* A dt_routes stage whose typec-routes container is missing stays off whole. */
static void __init gate_t6041_max_dt_routes_missing(struct kunit *test)
{
	gt_detach(test, "/dcp@306e00000/typec-routes/route@0");
	gt_detach(test, "/dcp@306e00000/typec-routes/route@1");
	gt_detach(test, "/dcp@306e00000/typec-routes/route@2");
	gt_detach(test, "/dcp@306e00000/typec-routes");
	gt_max_expect_dt_routes_refused(test);
}

/* A dt_routes stage whose typec-routes container has no routes stays off whole. */
static void __init gate_t6041_max_dt_routes_empty(struct kunit *test)
{
	gt_detach(test, "/dcp@306e00000/typec-routes/route@0");
	gt_detach(test, "/dcp@306e00000/typec-routes/route@1");
	gt_detach(test, "/dcp@306e00000/typec-routes/route@2");
	gt_max_expect_dt_routes_refused(test);
}

/* The other processor's chain does not wait for one that was refused. */
static void __init gate_t6041_max_one_processor(struct kunit *test)
{
	gt_max_fill(test, 1);
	gt_max_run(test);
	gt_max_expect_chain(test, 0, false);
	gt_max_expect_chain(test, 1, true);
	gt_max_expect_display(test, BIT(1));
	KUNIT_EXPECT_FALSE(test, gt_okay(test, "/pinctrl@510824000"));
}

/* A region that is still a placeholder keeps the whole chain off. */
static void __init gate_t6041_max_partial_memory(struct kunit *test)
{
	gt_max_fill(test, 1);
	gt_set_string(test, "/reserved-memory/dcpext0-data", "status", "okay");
	gt_max_run(test);
	gt_max_expect_chain(test, 0, false);
	gt_max_expect_chain(test, 1, true);
	gt_max_expect_display(test, BIT(1));
}

/* A boot loader that enabled a chain itself is not enabled again, nor its DART added twice. */
static void __init gate_t6041_max_enabled_by_loader(struct kunit *test)
{
	gt_max_fill(test, 0);
	gt_max_fill(test, 1);
	gt_set_string(test, t6041_max_hdmi_nodes[0], "status", "okay");
	gt_set_string(test, t6041_max_usbc_nodes[0], "status", "okay");
	gt_max_run(test);
	KUNIT_EXPECT_TRUE(test, gt_okay(test, t6041_max_hdmi_nodes[0]));
	KUNIT_EXPECT_FALSE(test, gt_okay(test, t6041_max_hdmi_nodes[1]));
	KUNIT_EXPECT_TRUE(test, gt_okay(test, t6041_max_usbc_nodes[0]));
	KUNIT_EXPECT_FALSE(test, gt_okay(test, t6041_max_usbc_nodes[1]));
	gt_max_expect_display(test, 0);
}

/* A chain that is not all there is refused whole. */
static void __init gate_t6041_max_missing_node(struct kunit *test)
{
	gt_max_fill(test, 0);
	gt_max_fill(test, 1);
	gt_detach(test, "/phy@39aa90000");
	gt_max_run(test);
	gt_max_expect_chain(test, 1, true);
	gt_max_expect_display(test, BIT(1));
	KUNIT_EXPECT_FALSE(test, gt_okay(test, t6041_max_hdmi_nodes[0]));
}

/* Without an enabled display subsystem nothing is enabled, and it stays as it was. */
static void __init gate_t6041_max_no_display(struct kunit *test)
{
	struct device_node *display = gt_node(test, "/display-subsystem");

	gt_max_fill(test, 0);
	gt_max_fill(test, 1);
	gt_set_string(test, "/display-subsystem", "status", "disabled");
	gt_max_run(test);
	gt_max_expect_chain(test, 0, false);
	gt_max_expect_chain(test, 1, false);
	KUNIT_EXPECT_FALSE(test, of_device_is_available(display));
	KUNIT_EXPECT_EQ(test, of_count_phandle_with_args(display, "iommus", "#iommu-cells"), 1);
}

/*
 * The display subsystem's iommus with one chain's DART appended, the way the
 * M4 Pro staged path does it: dropping disabled DARTs. Returns the entry count
 * and checks the last one is @dart.
 */
static int __init gt_iommus_append_dropping(struct kunit *test, struct device_node *display,
					    struct device_node *dart)
{
	struct of_phandle_args args;
	struct of_changeset cs;
	int n;

	of_changeset_init(&cs);
	KUNIT_ASSERT_EQ(test, __gate_iommus_append(&cs, display, dart, true), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_apply(&cs), 0);
	n = of_count_phandle_with_args(display, "iommus", "#iommu-cells");
	if (n > 0 && !of_parse_phandle_with_args(display, "iommus", "#iommu-cells", n - 1,
						 &args)) {
		KUNIT_EXPECT_PTR_EQ(test, args.np, dart);
		KUNIT_EXPECT_EQ(test, args.args[0], 0);
		of_node_put(args.np);
	}
	of_changeset_revert(&cs);
	of_changeset_destroy(&cs);
	return n;
}

/*
 * A board whose ADT has no internal display (J773s) leaves the internal display
 * DART disabled: the staged path drops it from the display subsystem's iommus,
 * or of_iommu would give up on the whole list. An available one is kept.
 */
static void __init gate_t6041_iommus_drop_disabled(struct kunit *test)
{
	struct device_node *display = gt_node(test, "/display-subsystem");
	struct device_node *dart = gt_node(test, t6041_max_stages[1].dart);
	struct gate_test *t = test->priv;
	struct device_node *internal;

	internal = of_parse_phandle(display, "iommus", 0);
	KUNIT_ASSERT_NOT_NULL(test, internal);
	of_node_put(internal);
	KUNIT_EXPECT_EQ(test, gt_iommus_append_dropping(test, display, dart), 2);

	KUNIT_ASSERT_EQ(test, of_changeset_update_prop_string(&t->cs, internal, "status",
							      "disabled"), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_apply(&t->cs), 0);
	KUNIT_EXPECT_EQ(test, gt_iommus_append_dropping(test, display, dart), 1);
	/* Reverted, the display subsystem names the internal DART again. */
	KUNIT_EXPECT_EQ(test, of_count_phandle_with_args(display, "iommus", "#iommu-cells"), 1);
}

static void __init gt_set_dcp_fw(struct kunit *test, const char *path,
				 const char *uuid, const u32 compat[3])
{
	struct device_node *np = gt_node(test, path);
	struct gate_test *t = test->priv;

	KUNIT_ASSERT_EQ(test,
			of_changeset_add_prop_string(&t->cs, np, "apple,firmware-uuid", uuid),
			0);
	KUNIT_ASSERT_EQ(test,
			of_changeset_add_prop_u32_array(&t->cs, np, "apple,firmware-version",
							compat, 3),
			0);
	KUNIT_ASSERT_EQ(test,
			of_changeset_add_prop_u32_array(&t->cs, np, "apple,firmware-compat",
							compat, 3),
			0);
}

/* An arbitrary build UUID for a newer macOS 27.2.x point release. */
#define GT_T6041_OTHER_V27_UUID "00000000-0000-0000-0000-000000000027"

/* Unsupported firmware 27 version on the internal DCP leaves external chains off. */
static void __init gate_t6041_max_unapproved_firmware27(struct kunit *test)
{
	static const u32 compat_27_0[3] = { 27, 0, 0 };

	gt_max_fill(test, 0);
	gt_max_fill(test, 1);
	gt_set_dcp_fw(test, "/dcp@402e00000", GT_T6041_OTHER_V27_UUID, compat_27_0);
	gt_max_run(test);
	gt_max_expect_chain(test, 0, false);
	gt_max_expect_chain(test, 1, false);
	gt_max_expect_display(test, 0);
}

/* Headless T6041 (e.g. J575c) admits 27.2.0 regardless of UUID and refuses non-27.2.0. */
static void __init gate_t6041_max_v27_2(struct kunit *test)
{
	static const u32 compat[3] = { 27, 2, 0 };
	static const u32 compat_27_0[3] = { 27, 0, 0 };

	gt_max_fill(test, 0);
	gt_max_fill(test, 1);
	gt_max_fill(test, 2);
	gt_set_dcp_fw(test, "/dcp@402e00000", APPLE_T6041_DCP_26B123_UUID, compat);
	gt_set_dcp_fw(test, "/dcp@602e00000", GT_T6041_OTHER_V27_UUID, compat);
	gt_set_dcp_fw(test, "/dcp@606e00000", APPLE_T6041_DCP_26B131_UUID, compat_27_0);
	gt_max_run(test);
	gt_max_expect_chain(test, 0, true);
	gt_max_expect_chain(test, 1, true);
	gt_max_expect_chain(test, 2, false);
	gt_max_expect_display(test, BIT(0) | BIT(1));
}

/*
 * T6040 HDMI stage selection (shared across dcpext0 + dcpext1 and
 * dcpext1 + dcpext2 harvesting layouts such as J614s): picks the HDMI
 * processor whose firmware memory the boot loader filled, without gating
 * on a board compatible.
 */
static void __init gate_t6041_hdmi_select_dcpext0(struct kunit *test)
{
	struct gate_test *t = test->priv;
	const struct gate_staged *hdmi;

	gt_max_fill(test, 0);
	gt_max_fill(test, 1);
	KUNIT_ASSERT_EQ(test, of_changeset_apply(&t->cs), 0);
	hdmi = t6041_select_hdmi_stage();
	KUNIT_ASSERT_NOT_NULL(test, hdmi);
	KUNIT_EXPECT_PTR_EQ(test, hdmi, &t6041_hdmi_candidates[0]);
	KUNIT_EXPECT_STREQ(test, hdmi->dart, "/iommu@3a2300000");
	KUNIT_EXPECT_STREQ(test, hdmi->nodes[hdmi->nr - 1], "/dcp@3a2e00000");
}

static void __init gate_t6041_hdmi_select_dcpext2(struct kunit *test)
{
	struct gate_test *t = test->priv;
	const struct gate_staged *hdmi;

	gt_max_fill(test, 1);
	gt_max_fill(test, 2);
	KUNIT_ASSERT_EQ(test, of_changeset_apply(&t->cs), 0);
	hdmi = t6041_select_hdmi_stage();
	KUNIT_ASSERT_NOT_NULL(test, hdmi);
	KUNIT_EXPECT_PTR_EQ(test, hdmi, &t6041_hdmi_candidates[1]);
	KUNIT_EXPECT_STREQ(test, hdmi->dart, "/iommu@606300000");
	KUNIT_EXPECT_STREQ(test, hdmi->nodes[hdmi->nr - 1], "/dcp@606e00000");
}

static void __init gate_t6041_hdmi_select_none(struct kunit *test)
{
	struct gate_test *t = test->priv;

	gt_max_fill(test, 1);
	gt_set_string(test, "/reserved-memory/dcpext0-data", "status", "okay");
	KUNIT_ASSERT_EQ(test, of_changeset_apply(&t->cs), 0);
	KUNIT_EXPECT_NULL(test, t6041_select_hdmi_stage());
}

static void __init gate_t6041_hdmi_select_partial_dcpext0_falls_back(struct kunit *test)
{
	struct gate_test *t = test->priv;
	const struct gate_staged *hdmi;

	gt_set_string(test, "/reserved-memory/dcpext0-data", "status", "okay");
	gt_max_fill(test, 2);
	KUNIT_ASSERT_EQ(test, of_changeset_apply(&t->cs), 0);
	hdmi = t6041_select_hdmi_stage();
	KUNIT_ASSERT_NOT_NULL(test, hdmi);
	KUNIT_EXPECT_PTR_EQ(test, hdmi, &t6041_hdmi_candidates[1]);
}

static void __init gate_t6041_hdmi_select_both_prefers_dcpext0(struct kunit *test)
{
	struct gate_test *t = test->priv;
	const struct gate_staged *hdmi;

	gt_max_fill(test, 0);
	gt_max_fill(test, 2);
	KUNIT_ASSERT_EQ(test, of_changeset_apply(&t->cs), 0);
	hdmi = t6041_select_hdmi_stage();
	KUNIT_ASSERT_NOT_NULL(test, hdmi);
	KUNIT_EXPECT_PTR_EQ(test, hdmi, &t6041_hdmi_candidates[0]);
}

static struct kunit_case gate_t6041_max_cases[] __refdata = {
	KUNIT_CASE(gate_t6041_max_enabled),
	KUNIT_CASE(gate_t6041_max_no_memory),
	KUNIT_CASE(gate_t6041_max_shared_pins),
	KUNIT_CASE(gate_t6041_max_second_usbc),
	KUNIT_CASE(gate_t6041_max_all_externals),
	KUNIT_CASE(gate_t6041_max_dt_routes),
	KUNIT_CASE(gate_t6041_max_dt_routes_missing),
	KUNIT_CASE(gate_t6041_max_dt_routes_empty),
	KUNIT_CASE(gate_t6041_max_one_processor),
	KUNIT_CASE(gate_t6041_max_partial_memory),
	KUNIT_CASE(gate_t6041_max_enabled_by_loader),
	KUNIT_CASE(gate_t6041_max_missing_node),
	KUNIT_CASE(gate_t6041_max_no_display),
	KUNIT_CASE(gate_t6041_iommus_drop_disabled),
	KUNIT_CASE(gate_t6041_max_unapproved_firmware27),
	KUNIT_CASE(gate_t6041_max_v27_2),
	KUNIT_CASE(gate_t6041_hdmi_select_dcpext0),
	KUNIT_CASE(gate_t6041_hdmi_select_dcpext2),
	KUNIT_CASE(gate_t6041_hdmi_select_none),
	KUNIT_CASE(gate_t6041_hdmi_select_partial_dcpext0_falls_back),
	KUNIT_CASE(gate_t6041_hdmi_select_both_prefers_dcpext0),
	{}
};

static struct kunit_suite gate_t6041_max_suite __refdata = {
	.name = "apple-display-gate-t6041-max",
	.suite_init = gt_max_suite_init,
	.init = gt_max_init,
	.exit = gt_max_exit,
	.test_cases = gate_t6041_max_cases,
};

static const struct gt_soc gt_t8132 __initconst = {
	.soc = &gate_t8132,
	.fixture = __dtbo_t8132_gate_test_begin,
	.fixture_end = __dtbo_t8132_gate_test_end,
};

static int gt_fixture_t8132 __initdata = -1;

static int __init gt_t8132_suite_init(struct kunit_suite *suite)
{
	return gt_apply_fixture(&gt_t8132, &gt_fixture_t8132);
}

static int __init gt_t8132_init(struct kunit *test)
{
	return gt_init(test, &gt_t8132);
}

#define M4_TEST "/t8132-gate-test/"
#define M4_PANEL BIT(0)
#define M4_EXT0 BIT(1)
#define M4_EXT1 BIT(2)
#define M4_HYBRID BIT(3)

static void __init gt_t8132_check_uuid(struct kunit *test, unsigned int handoff,
				       bool typec_driver, const char *uuid)
{
	static const char * const pipes[] = { "panel", "hdmi", "typec" };
	static const char * const scanout[] = { "internal-dart", "fixed-dart", "typec-dart" };
	static const char * const laptop_nodes[] = { "panel", "typec", "typec-fw", "typec-dart",
						    "typec-mailbox" };
	struct device_node *display = gt_node(test, M4_TEST "display");
	struct device_node *internal = gt_node(test, M4_TEST "panel");
	struct gate_test *t = test->priv;
	bool laptop = handoff & M4_PANEL;
	bool hybrid = handoff & M4_HYBRID;
	unsigned int expected = (handoff & ~M4_HYBRID) & (typec_driver ? ~0U : ~M4_EXT1);
	unsigned int i, seen = 0;
	struct of_changeset cs;
	struct of_phandle_args args;
	bool hdmi = !laptop && !hybrid && (expected & M4_EXT0);
	bool hybrid_on = hybrid && (expected & M4_EXT0);
	char path[80];

	for (i = 0; i < ARRAY_SIZE(pipes); i++) {
		const char *pipe = pipes[i];

		if (!(handoff & BIT(i)))
			continue;
		if (i == 1)
			pipe = laptop ? "typec0" : (hybrid ? "hybrid" : pipes[i]);
		snprintf(path, sizeof(path), M4_TEST "%s", pipe);
		gt_set_dcp_fw(test, path, uuid, gt_v27_2);
	}
	if (laptop && (handoff & M4_EXT0)) {
		gt_set_string(test, M4_TEST "typec0", "status", "okay");
		gt_set_string(test, M4_TEST "fixed-mailbox", "status", "okay");
		gt_set_string(test, M4_TEST "fixed-dart", "status", "okay");
		gt_set_string(test, M4_TEST "fixed-fw", "status", "okay");
	}
	if (laptop) {
		for (i = 0; i < ARRAY_SIZE(laptop_nodes); i++) {
			snprintf(path, sizeof(path), M4_TEST "%s", laptop_nodes[i]);
			gt_set_string(test, path, "status", "okay");
		}
	}
	KUNIT_ASSERT_EQ(test, of_changeset_apply(&t->cs), 0);
	of_changeset_init(&cs);
	KUNIT_ASSERT_EQ(test, gate_t8132_prepare(&cs, display, internal, false, true,
						 typec_driver), 0);
	KUNIT_ASSERT_EQ(test, of_changeset_apply(&cs), 0);
	KUNIT_EXPECT_EQ(test, of_device_is_available(display), !!expected);
	KUNIT_EXPECT_EQ(test, gt_okay(test, M4_TEST "hdmi"), hdmi);
	KUNIT_EXPECT_EQ(test, gt_okay(test, M4_TEST "hdmi/piodma"), hdmi);
	KUNIT_EXPECT_EQ(test, gt_okay(test, M4_TEST "hybrid"), hybrid_on);
	KUNIT_EXPECT_EQ(test, gt_okay(test, M4_TEST "hybrid/piodma"), hybrid_on);
	KUNIT_EXPECT_EQ(test, gt_okay(test, M4_TEST "hybrid/typec-routes/route"),
			hybrid_on && typec_driver);
	KUNIT_EXPECT_EQ(test, gt_okay(test, M4_TEST "fixed-phy"), hdmi || hybrid_on);
	KUNIT_EXPECT_EQ(test, gt_okay(test, M4_TEST "typec/piodma"), !!(expected & M4_EXT1));
	KUNIT_EXPECT_EQ(test, gt_okay(test, M4_TEST "typec/typec-routes/route"),
			!!(expected & M4_EXT1));
	KUNIT_EXPECT_EQ(test, gt_okay(test, M4_TEST "typec0/typec-routes/route"),
			laptop && (expected & M4_EXT0));
	if (expected) {
		KUNIT_EXPECT_EQ(test, of_count_phandle_with_args(display, "iommus", "#iommu-cells"),
				(int)hweight32(expected));
		for (i = 0; !of_parse_phandle_with_args(display, "iommus", "#iommu-cells",
							i, &args); i++) {
			unsigned int j;

			KUNIT_EXPECT_TRUE(test, of_device_is_available(args.np));
			KUNIT_EXPECT_EQ(test, args.args_count, 1);
			KUNIT_EXPECT_EQ(test, args.args[0], 0);
			for (j = 0; j < ARRAY_SIZE(scanout); j++)
				if (of_node_name_eq(args.np, scanout[j]))
					seen |= BIT(j);
			of_node_put(args.np);
		}
		KUNIT_EXPECT_EQ(test, seen, expected);
	} else {
		KUNIT_EXPECT_FALSE(test, gt_okay(test, M4_TEST "internal-dart"));
	}
	of_changeset_revert(&cs);
	of_changeset_destroy(&cs);
}

static void __init gt_t8132_check(struct kunit *test, unsigned int handoff, bool typec_driver)
{
	gt_t8132_check_uuid(test, handoff, typec_driver, APPLE_T8132_DCP_26B123_UUID);
}

static void __init gate_t8132_usbc_only(struct kunit *test)
{
	gt_t8132_check(test, M4_EXT1, true);
}

static void __init gate_t8132_headless(struct kunit *test)
{
	gt_t8132_check(test, 0, true);
}

static void __init gate_t8132_hdmi_only(struct kunit *test)
{
	gt_t8132_check(test, M4_EXT0, true);
}

static void __init gate_t8132_hdmi_and_usbc(struct kunit *test)
{
	gt_t8132_check(test, M4_EXT0 | M4_EXT1, true);
}

static void __init gate_t8132_panel_and_usbc(struct kunit *test)
{
	gt_t8132_check(test, M4_PANEL | M4_EXT1, true);
}

static void __init gate_t8132_panel_and_two_usbc(struct kunit *test)
{
	gt_t8132_check(test, M4_PANEL | M4_EXT0 | M4_EXT1, true);
}

static void __init gate_t8132_panel_only(struct kunit *test)
{
	gt_t8132_check(test, M4_PANEL, true);
}

static void __init gate_t8132_no_typec_driver(struct kunit *test)
{
	gt_t8132_check(test, M4_EXT1, false);
}

static void __init gate_t8132_26b131_panel_and_two_usbc(struct kunit *test)
{
	gt_t8132_check_uuid(test, M4_PANEL | M4_EXT0 | M4_EXT1, true,
			    APPLE_T8132_DCP_26B131_UUID);
}

static void __init gate_t8132_hybrid_and_usbc(struct kunit *test)
{
	gt_t8132_check(test, M4_HYBRID | M4_EXT0 | M4_EXT1, true);
}

static void __init gate_t8132_hybrid_no_typec_driver(struct kunit *test)
{
	gt_t8132_check(test, M4_HYBRID | M4_EXT0 | M4_EXT1, false);
}

static struct kunit_case gate_t8132_cases[] __refdata = {
	KUNIT_CASE(gate_t8132_usbc_only),
	KUNIT_CASE(gate_t8132_headless),
	KUNIT_CASE(gate_t8132_hdmi_only),
	KUNIT_CASE(gate_t8132_hdmi_and_usbc),
	KUNIT_CASE(gate_t8132_panel_and_usbc),
	KUNIT_CASE(gate_t8132_panel_and_two_usbc),
	KUNIT_CASE(gate_t8132_panel_only),
	KUNIT_CASE(gate_t8132_no_typec_driver),
	KUNIT_CASE(gate_t8132_26b131_panel_and_two_usbc),
	KUNIT_CASE(gate_t8132_hybrid_and_usbc),
	KUNIT_CASE(gate_t8132_hybrid_no_typec_driver),
	{}
};

static struct kunit_suite gate_t8132_suite __refdata = {
	.name = "apple-display-gate-t8132",
	.suite_init = gt_t8132_suite_init,
	.init = gt_t8132_init,
	.exit = gt_exit,
	.test_cases = gate_t8132_cases,
};

/* T6030 first: the T6031 and T8122 trees describe a PMP, which it refuses. */
kunit_test_init_section_suites(&gate_t6030_suite, &gate_t6031_suite, &gate_t8122_suite,
			       &gate_t6041_suite, &gate_t6041_max_suite, &gate_t8132_suite);
