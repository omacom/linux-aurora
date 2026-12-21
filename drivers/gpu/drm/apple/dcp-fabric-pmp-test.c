// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Included by dcp-fabric.c to test idle PMP request withdrawal and error paths. */
#include <kunit/platform_device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>

struct dcp_pmp_stub_state {
	const struct device_node *last_entry;
	unsigned int assert_calls;
	unsigned int withdraw_calls;
	int assert_ret;
	int withdraw_ret;
	int hpd_level;
};

static struct dcp_pmp_stub_state *dcp_pmp_cur;

static int dcp_pmp_req_stub(const struct device_node *entry, bool on)
{
	struct dcp_pmp_stub_state *s = dcp_pmp_cur;

	s->last_entry = entry;
	if (on) {
		s->assert_calls++;
		return s->assert_ret;
	}
	s->withdraw_calls++;
	return s->withdraw_ret;
}

static int dcp_pmp_hpd_stub(struct apple_dcp *dcp)
{
	return dcp_pmp_cur->hpd_level;
}

static void dcp_pmp_test_noop_work(struct work_struct *work)
{
}

struct dcp_pmp_test_ctx {
	struct platform_device *pdev;
	struct apple_dcp dcp;
	struct device_node entry;
	struct dcp_pmp_stub_state stub;
};

static void dcp_pmp_test_cleanup(void *data)
{
	struct dcp_pmp_test_ctx *ctx = data;

	disable_delayed_work_sync(&ctx->dcp.pmp_req_wq);
	cancel_delayed_work_sync(&ctx->dcp.hdmi_settle_wq);
	cancel_delayed_work_sync(&ctx->dcp.hdmi_recheck_wq);
	cancel_work_sync(&ctx->dcp.tb_event_work);
	dcp_pmp_cur = NULL;
}

static struct dcp_pmp_test_ctx *dcp_pmp_test_init(struct kunit *test,
						  bool internal)
{
	struct dcp_pmp_test_ctx *ctx;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->pdev = kunit_platform_device_alloc(test, "dcp-fabric-pmp",
						PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx->pdev);
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, ctx->pdev), 0);
	platform_set_drvdata(ctx->pdev, &ctx->dcp);

	ctx->dcp.dev = &ctx->pdev->dev;
	mutex_init(&ctx->dcp.tb_event_lock);
	mutex_init(&ctx->dcp.tb_lock);
	mutex_init(&ctx->dcp.hpd_mutex);
	INIT_WORK(&ctx->dcp.tb_event_work, dcp_pmp_test_noop_work);
	dcp_fabric_init(&ctx->dcp);

	WRITE_ONCE(ctx->dcp.pmp_req_entry, &ctx->entry);
	ctx->dcp.pmp_req_state = DCP_PMP_ASSERTED;
	ctx->dcp.pmp_req_asserted = jiffies - msecs_to_jiffies(DCP_PMP_IDLE_MS + 1000);
	ctx->dcp.pmp_req_internal = internal;
	ctx->dcp.pmp_req_crtc_on = internal;

	dcp_pmp_cur = &ctx->stub;
	kunit_activate_static_stub(test, dcp_pmp_entry_request, dcp_pmp_req_stub);
	kunit_activate_static_stub(test, dcp_hdmi_hpd_value, dcp_pmp_hpd_stub);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, dcp_pmp_test_cleanup, ctx), 0);
	dcp_fabric_pmp_start(&ctx->dcp);
	cancel_delayed_work_sync(&ctx->dcp.pmp_req_wq);
	return ctx;
}

static void dcp_pmp_internal_unconfirmed_keeps_vote_test(struct kunit *test)
{
	struct dcp_pmp_test_ctx *ctx = dcp_pmp_test_init(test, true);
	struct apple_dcp *dcp = &ctx->dcp;

	/* Unconfirmed scanout stop (e.g. setPowerState(0) timeout) must keep vote asserted. */
	dcp_fabric_pmp_crtc_off(dcp, false);
	KUNIT_EXPECT_TRUE(test, dcp->pmp_req_crtc_on);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->pmp_req_wq));
	dcp_pmp_work(&dcp->pmp_req_wq.work);
	KUNIT_EXPECT_EQ(test, ctx->stub.withdraw_calls, 0U);
	KUNIT_EXPECT_EQ(test, dcp->pmp_req_state, DCP_PMP_ASSERTED);

	/* Once stop is confirmed, idle withdrawal is armed and drops the vote after the delay. */
	dcp_fabric_pmp_crtc_off(dcp, true);
	KUNIT_EXPECT_FALSE(test, dcp->pmp_req_crtc_on);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->pmp_req_wq));
	cancel_delayed_work_sync(&dcp->pmp_req_wq);
	dcp_pmp_work(&dcp->pmp_req_wq.work);
	KUNIT_EXPECT_EQ(test, ctx->stub.withdraw_calls, 1U);
	KUNIT_EXPECT_EQ(test, dcp->pmp_req_state, DCP_PMP_WITHDRAWN);
}

static void dcp_pmp_assert_error_propagation_test(struct kunit *test)
{
	struct dcp_pmp_test_ctx *ctx = dcp_pmp_test_init(test, false);
	struct apple_dcp *dcp = &ctx->dcp;
	struct apple_dcp_typec_port port = {};
	struct apple_dcp_typec_route route = {
		.dcp = dcp,
		.port = &port,
	};
	struct mux_control *dummy_xbar = (struct mux_control *)&port;

	route.xbar = dummy_xbar;
	dcp->pmp_req_state = DCP_PMP_WITHDRAWN;
	ctx->stub.assert_ret = -ETIMEDOUT;

	/* Direct assert and CRTC enable return the PMP error without marking CRTC active. */
	KUNIT_EXPECT_EQ(test, dcp_fabric_pmp_assert(dcp, "test"), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, dcp->pmp_req_state, DCP_PMP_UNKNOWN);
	KUNIT_EXPECT_EQ(test, dcp_fabric_pmp_crtc_on(dcp), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, dcp->pmp_req_crtc_on);
	KUNIT_EXPECT_EQ(test, dcp->pmp_req_state, DCP_PMP_UNKNOWN);

	/* Type-C route activation stops on failed re-assert without activating the route. */
	scoped_guard(mutex, &dcp_typec_fabric_lock)
		KUNIT_EXPECT_EQ(test, dcp_typec_route_activate(&route, dummy_xbar), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, route.selected);
	KUNIT_EXPECT_NULL(test, READ_ONCE(dcp->active_typec_route));

	/* HDMI connect and HPD update stop on failed re-assert without selecting the output. */
	dcp->hdmi_hpd = (struct gpio_desc *)dcp;
	ctx->stub.hpd_level = 1;
	scoped_guard(mutex, &dcp_typec_fabric_lock) {
		dcp_hdmi_connect_fixed(dcp);
		dcp_hdmi_update_locked(dcp, false);
	}
	KUNIT_EXPECT_FALSE(test, dcp->fixed_route_selected);

	/* Once PMP re-assert succeeds, CRTC enable marks the vote asserted and active. */
	ctx->stub.assert_ret = 0;
	KUNIT_EXPECT_EQ(test, dcp_fabric_pmp_crtc_on(dcp), 0);
	KUNIT_EXPECT_TRUE(test, dcp->pmp_req_crtc_on);
	KUNIT_EXPECT_EQ(test, dcp->pmp_req_state, DCP_PMP_ASSERTED);
}

static void dcp_pmp_hdmi_read_error_preserves_vote_test(struct kunit *test)
{
	struct dcp_pmp_test_ctx *ctx = dcp_pmp_test_init(test, false);
	struct apple_dcp *dcp = &ctx->dcp;

	dcp->hdmi_hpd = (struct gpio_desc *)dcp;
	ctx->stub.hpd_level = -EIO;

	/* Negative HPD read treats sink presence as unknown and keeps the vote asserted. */
	KUNIT_EXPECT_TRUE(test, dcp_pmp_busy_external(dcp));
	dcp_pmp_work(&dcp->pmp_req_wq.work);
	KUNIT_EXPECT_EQ(test, ctx->stub.withdraw_calls, 0U);
	KUNIT_EXPECT_EQ(test, dcp->pmp_req_state, DCP_PMP_ASSERTED);

	/* HPD update with a negative read must not schedule idle withdrawal. */
	scoped_guard(mutex, &dcp_typec_fabric_lock)
		dcp_hdmi_update_locked(dcp, false);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->pmp_req_wq));
	KUNIT_EXPECT_EQ(test, dcp->pmp_req_state, DCP_PMP_ASSERTED);

	/*
	 * A clean zero read marks the sink absent. The negative read above
	 * re-asserted the vote and restarted the idle debounce, so the first
	 * pass requeues and keeps the vote.
	 */
	ctx->stub.hpd_level = 0;
	KUNIT_EXPECT_FALSE(test, dcp_pmp_busy_external(dcp));
	dcp_pmp_work(&dcp->pmp_req_wq.work);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->pmp_req_wq));
	KUNIT_EXPECT_EQ(test, ctx->stub.withdraw_calls, 0U);
	KUNIT_EXPECT_EQ(test, dcp->pmp_req_state, DCP_PMP_ASSERTED);

	/* Once the debounce has passed, the next pass withdraws the vote. */
	cancel_delayed_work_sync(&dcp->pmp_req_wq);
	dcp->pmp_req_asserted = jiffies - msecs_to_jiffies(DCP_PMP_IDLE_MS + 1000);
	dcp_pmp_work(&dcp->pmp_req_wq.work);
	KUNIT_EXPECT_EQ(test, ctx->stub.withdraw_calls, 1U);
	KUNIT_EXPECT_EQ(test, dcp->pmp_req_state, DCP_PMP_WITHDRAWN);
}

static void dcp_pmp_retained_stop_pending_keeps_vote_test(struct kunit *test)
{
	struct dcp_pmp_test_ctx *ctx = dcp_pmp_test_init(test, false);
	struct apple_dcp *dcp = &ctx->dcp;

	/* A retained session whose stop is outstanding is still owned: keep the vote. */
	dcp->hw.iomfb_method_profile = DCP_IOMFB_METHODS_J613_EXT26;
	dcp->external_power_attempted = true;
	dcp->external_stopped = false;
	KUNIT_EXPECT_TRUE(test, dcp_pmp_busy_external(dcp));
	dcp_pmp_work(&dcp->pmp_req_wq.work);
	KUNIT_EXPECT_EQ(test, ctx->stub.withdraw_calls, 0U);
	KUNIT_EXPECT_EQ(test, dcp->pmp_req_state, DCP_PMP_ASSERTED);

	/* A failed stop holds the session even if power was never attempted. */
	dcp->external_power_attempted = false;
	dcp->external_error = -ENODEV;
	KUNIT_EXPECT_TRUE(test, dcp_pmp_busy_external(dcp));
	dcp_pmp_work(&dcp->pmp_req_wq.work);
	KUNIT_EXPECT_EQ(test, ctx->stub.withdraw_calls, 0U);
	KUNIT_EXPECT_EQ(test, dcp->pmp_req_state, DCP_PMP_ASSERTED);

	/* Once the session is stopped, idle withdrawal drops the vote. */
	dcp->external_error = 0;
	dcp->external_power_attempted = true;
	dcp->external_stopped = true;
	KUNIT_EXPECT_FALSE(test, dcp_pmp_busy_external(dcp));
	dcp_pmp_work(&dcp->pmp_req_wq.work);
	KUNIT_EXPECT_EQ(test, ctx->stub.withdraw_calls, 1U);
	KUNIT_EXPECT_EQ(test, dcp->pmp_req_state, DCP_PMP_WITHDRAWN);
}

static void dcp_pmp_direct_withdraw_test(struct kunit *test)
{
	struct dcp_pmp_test_ctx *ctx = dcp_pmp_test_init(test, true);
	struct apple_dcp *dcp = &ctx->dcp;

	/* Immediate withdrawal drops an asserted vote and cancels pending work. */
	dcp_fabric_pmp_idle(dcp);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->pmp_req_wq));
	KUNIT_EXPECT_EQ(test, dcp_fabric_pmp_withdraw(dcp, "power off"), 0);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->pmp_req_wq));
	KUNIT_EXPECT_EQ(test, ctx->stub.withdraw_calls, 1U);
	KUNIT_EXPECT_EQ(test, dcp->pmp_req_state, DCP_PMP_WITHDRAWN);

	/* Repeated withdrawal while already withdrawn is a no-op. */
	KUNIT_EXPECT_EQ(test, dcp_fabric_pmp_withdraw(dcp, "power off"), 0);
	KUNIT_EXPECT_EQ(test, ctx->stub.withdraw_calls, 1U);

	/* Re-assert restores the vote; a subsequent timeout rolls back and returns error. */
	KUNIT_EXPECT_EQ(test, dcp_fabric_pmp_assert(dcp, "power on"), 0);
	KUNIT_EXPECT_EQ(test, ctx->stub.assert_calls, 1U);
	KUNIT_EXPECT_EQ(test, dcp->pmp_req_state, DCP_PMP_ASSERTED);

	ctx->stub.withdraw_ret = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, dcp_fabric_pmp_withdraw(dcp, "power off"), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->stub.withdraw_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx->stub.assert_calls, 2U);
	KUNIT_EXPECT_EQ(test, dcp->pmp_req_state, DCP_PMP_UNKNOWN);
}

static struct kunit_case dcp_fabric_pmp_cases[] = {
	KUNIT_CASE(dcp_pmp_internal_unconfirmed_keeps_vote_test),
	KUNIT_CASE(dcp_pmp_assert_error_propagation_test),
	KUNIT_CASE(dcp_pmp_hdmi_read_error_preserves_vote_test),
	KUNIT_CASE(dcp_pmp_retained_stop_pending_keeps_vote_test),
	KUNIT_CASE(dcp_pmp_direct_withdraw_test),
	{}
};

static struct kunit_suite dcp_fabric_pmp_suite = {
	.name = "apple-dcp-fabric-pmp",
	.test_cases = dcp_fabric_pmp_cases,
};

kunit_test_suite(dcp_fabric_pmp_suite);
