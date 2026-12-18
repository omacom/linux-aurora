// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Included by dcp.c to test PMP stop-confirmation and re-assert error paths. */
#include <kunit/platform_device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>

struct dcp_pmp_dcp_stub_state {
	bool stop_confirmed;
	unsigned int poweroff_calls;
	int pmp_assert_ret;
	unsigned int pmp_assert_calls;
	int ext_disconnect_ret;
	unsigned int ext_disconnect_calls;
};

static struct dcp_pmp_dcp_stub_state *dcp_pmp_dcp_cur;

static bool dcp_pmp_poweroff_stub(struct apple_dcp *dcp, bool pipe_unplugged)
{
	dcp_pmp_dcp_cur->poweroff_calls++;
	return dcp_pmp_dcp_cur->stop_confirmed;
}

static int dcp_pmp_ext_disconnect_stub(struct apple_dcp *dcp, bool physical)
{
	dcp_pmp_dcp_cur->ext_disconnect_calls++;
	return dcp_pmp_dcp_cur->ext_disconnect_ret;
}

static int dcp_pmp_dcp_req_stub(const struct device_node *entry, bool on)
{
	if (on) {
		dcp_pmp_dcp_cur->pmp_assert_calls++;
		return dcp_pmp_dcp_cur->pmp_assert_ret;
	}
	return 0;
}

static void dcp_pmp_dcp_noop_work(struct work_struct *work)
{
}

struct dcp_pmp_dcp_test_ctx {
	struct platform_device *pdev;
	struct apple_dcp dcp;
	struct device_node entry;
	struct dcp_pmp_dcp_stub_state stub;
};

static void dcp_pmp_dcp_cleanup(void *data)
{
	struct dcp_pmp_dcp_test_ctx *ctx = data;

	disable_delayed_work_sync(&ctx->dcp.pmp_req_wq);
	cancel_work_sync(&ctx->dcp.s2r_prewarm_work);
	cancel_delayed_work_sync(&ctx->dcp.s2r_prewarm_off_wq);
	cancel_delayed_work_sync(&ctx->dcp.swap_watchdog_wq);
	cancel_work_sync(&ctx->dcp.vblank_wq);
	dcp_pmp_dcp_cur = NULL;
}

static struct dcp_pmp_dcp_test_ctx *dcp_pmp_dcp_init(struct kunit *test,
						     bool internal)
{
	struct dcp_pmp_dcp_test_ctx *ctx;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->pdev = kunit_platform_device_alloc(test, "dcp-pmp",
						PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx->pdev);
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, ctx->pdev), 0);
	platform_set_drvdata(ctx->pdev, &ctx->dcp);

	ctx->dcp.dev = &ctx->pdev->dev;
	ctx->dcp.fw_compat = DCP_FIRMWARE_V_13_5;
	mutex_init(&ctx->dcp.hpd_mutex);
	mutex_init(&ctx->dcp.iomfb.lock);
	spin_lock_init(&ctx->dcp.mode_state.lock);
	INIT_WORK(&ctx->dcp.s2r_prewarm_work, dcp_pmp_dcp_noop_work);
	INIT_DELAYED_WORK(&ctx->dcp.s2r_prewarm_off_wq, dcp_pmp_dcp_noop_work);
	INIT_DELAYED_WORK(&ctx->dcp.swap_watchdog_wq, dcp_pmp_dcp_noop_work);
	INIT_WORK(&ctx->dcp.vblank_wq, dcp_pmp_dcp_noop_work);
	dcp_fabric_init(&ctx->dcp);

	WRITE_ONCE(ctx->dcp.pmp_req_entry, &ctx->entry);
	ctx->dcp.pmp_req_state = DCP_PMP_ASSERTED;
	ctx->dcp.pmp_req_asserted = jiffies;
	ctx->dcp.pmp_req_internal = internal;
	ctx->dcp.pmp_req_crtc_on = internal;

	dcp_pmp_dcp_cur = &ctx->stub;
	kunit_activate_static_stub(test, _dcp_poweroff, dcp_pmp_poweroff_stub);
	kunit_activate_static_stub(test, dcp_pmp_entry_request, dcp_pmp_dcp_req_stub);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, dcp_pmp_dcp_cleanup, ctx), 0);
	dcp_fabric_pmp_start(&ctx->dcp);
	cancel_delayed_work_sync(&ctx->dcp.pmp_req_wq);
	return ctx;
}

static void dcp_poweroff_timeout_keeps_pmp_vote_test(struct kunit *test)
{
	struct dcp_pmp_dcp_test_ctx *ctx = dcp_pmp_dcp_init(test, true);
	struct apple_dcp *dcp = &ctx->dcp;

	/* setPowerState(0) timeout / unconfirmed stop keeps CRTC active and vote asserted. */
	ctx->stub.stop_confirmed = false;
	dcp_poweroff(ctx->pdev);
	KUNIT_EXPECT_EQ(test, ctx->stub.poweroff_calls, 1U);
	KUNIT_EXPECT_TRUE(test, dcp->pmp_req_crtc_on);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->pmp_req_wq));

	/* Confirmed stop marks CRTC idle and arms the idle withdrawal timer. */
	ctx->stub.stop_confirmed = true;
	dcp_poweroff(ctx->pdev);
	KUNIT_EXPECT_EQ(test, ctx->stub.poweroff_calls, 2U);
	KUNIT_EXPECT_FALSE(test, dcp->pmp_req_crtc_on);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->pmp_req_wq));
}

static void dcp_poweron_and_pm_assert_fail_test(struct kunit *test)
{
	struct dcp_pmp_dcp_test_ctx *ctx = dcp_pmp_dcp_init(test, true);
	struct apple_dcp *dcp = &ctx->dcp;

	dcp->pmp_req_state = DCP_PMP_WITHDRAWN;
	dcp->pmp_req_crtc_on = false;
	ctx->stub.pmp_assert_ret = -ETIMEDOUT;

	/* CRTC power-on aborts on failed PMP re-assert. */
	KUNIT_EXPECT_EQ(test, dcp_poweron(ctx->pdev), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, dcp->pmp_req_crtc_on);
	KUNIT_EXPECT_EQ(test, dcp->pmp_req_state, DCP_PMP_UNKNOWN);

#ifdef CONFIG_HIBERNATION
	/* Hibernation freeze aborts on failed PMP re-assert before touching firmware/DARTs. */
	dcp->pmp_req_state = DCP_PMP_WITHDRAWN;
	KUNIT_EXPECT_EQ(test, dcp_platform_freeze(dcp->dev), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, dcp->hib_rx_held);
#endif

	/* System suspend aborts on failed PMP re-assert and unwinds external_suspended. */
	dcp->external = true;
	dcp->pmp_req_state = DCP_PMP_WITHDRAWN;
	KUNIT_EXPECT_EQ(test, dcp_platform_suspend(dcp->dev), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->external_suspended));
}

static void dcp_retained_external_disconnect_idles_pmp_test(struct kunit *test)
{
	struct dcp_pmp_dcp_test_ctx *ctx = dcp_pmp_dcp_init(test, false);
	struct apple_dcp *dcp = &ctx->dcp;

	/* Retained external disconnect schedules idle PMP withdrawal. */
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->pmp_req_wq));
	dcp_external_report_disconnected(dcp);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->pmp_req_wq));
}

static void dcp_retained_external_stop_idles_pmp_test(struct kunit *test)
{
	struct dcp_pmp_dcp_test_ctx *ctx = dcp_pmp_dcp_init(test, false);
	struct apple_dcp *dcp = &ctx->dcp;
	int ret;

	/*
	 * An idle pass that found the stop outstanding returned without
	 * re-arming; the stop that completes later must schedule the next one.
	 */
	mutex_init(&dcp->external_lock);
	dcp->hw.iomfb_method_profile = DCP_IOMFB_METHODS_H17P_EXTERNAL;
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->pmp_req_wq));
	scoped_guard(mutex, &dcp->external_lock)
		ret = dcp_external_stop_locked(dcp, dcp->external_generation);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_TRUE(test, dcp->external_stopped);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->pmp_req_wq));
}

static void dcp_pmp_restore_pm_state(void *data)
{
	pm_suspend_target_state = (suspend_state_t)(uintptr_t)data;
}

static void dcp_retained_external_suspend_error_unwinds_test(struct kunit *test)
{
	struct dcp_pmp_dcp_test_ctx *ctx = dcp_pmp_dcp_init(test, false);
	struct apple_dcp *dcp = &ctx->dcp;
	u32 *coproc_regs;

	coproc_regs = kunit_kcalloc(test, (APPLE_DCP_COPROC_CPU_CONTROL / sizeof(u32)) + 1,
				    sizeof(u32), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, coproc_regs);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, dcp_pmp_restore_pm_state,
						  (void *)(uintptr_t)pm_suspend_target_state),
			0);
	pm_suspend_target_state = PM_SUSPEND_TO_IDLE;

	dcp->external = true;
	dcp->hw.iomfb_method_profile = DCP_IOMFB_METHODS_J613_EXT26;
	dcp->coproc_reg = (__force void __iomem *)coproc_regs;
	kunit_activate_static_stub(test, dcp_external_disconnect,
				   dcp_pmp_ext_disconnect_stub);

	/* Retained-external disconnect failure must clear external_suspended and idle PMP. */
	ctx->stub.ext_disconnect_ret = -EBUSY;
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->pmp_req_wq));
	KUNIT_EXPECT_EQ(test, dcp_platform_suspend(dcp->dev), -EBUSY);
	KUNIT_EXPECT_EQ(test, ctx->stub.ext_disconnect_calls, 1U);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->external_suspended));
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->pmp_req_wq));

	/* ext26 stopped-coprocessor (-EHOSTDOWN) abort must also unwind cleanly. */
	cancel_delayed_work_sync(&dcp->pmp_req_wq);
	ctx->stub.ext_disconnect_ret = 0;
	coproc_regs[APPLE_DCP_COPROC_CPU_CONTROL / sizeof(u32)] = 0;
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->pmp_req_wq));
	KUNIT_EXPECT_EQ(test, dcp_platform_suspend(dcp->dev), -EHOSTDOWN);
	KUNIT_EXPECT_EQ(test, ctx->stub.ext_disconnect_calls, 2U);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->external_suspended));
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->pmp_req_wq));
}

static struct kunit_case dcp_pmp_cases[] = {
	KUNIT_CASE(dcp_poweroff_timeout_keeps_pmp_vote_test),
	KUNIT_CASE(dcp_poweron_and_pm_assert_fail_test),
	KUNIT_CASE(dcp_retained_external_disconnect_idles_pmp_test),
	KUNIT_CASE(dcp_retained_external_stop_idles_pmp_test),
	KUNIT_CASE(dcp_retained_external_suspend_error_unwinds_test),
	{}
};

static struct kunit_suite dcp_pmp_suite = {
	.name = "apple-dcp-pmp",
	.test_cases = dcp_pmp_cases,
};

kunit_test_suite(dcp_pmp_suite);
