// SPDX-License-Identifier: GPL-2.0-only
/*
 * Included by dcp.c: verify DPMS power-on retry behavior when PMC interface
 * restoration or post-start boot/display-on fails on the first unblank and
 * succeeds on a subsequent unblank.
 */
#include <kunit/device.h>
#include <kunit/test.h>

#define DCP_S2R_PMC_COPROC_SIZE	(APPLE_DCP_COPROC_CPU_STATUS + sizeof(u32))

struct dcp_s2r_pmc_test_ctx {
	struct apple_dcp dcp;
	u32 ps_regs[4];
	u32 coproc_regs[DCP_S2R_PMC_COPROC_SIZE / sizeof(u32)];
	unsigned int pmc_on_calls;
	unsigned int pmc_off_calls;
	unsigned int boot_calls;
	unsigned int display_on_calls;
	unsigned int fail_pmc_until;
	unsigned int fail_boot_until;
	unsigned int fail_display_until;
	unsigned int skip_d572_until;
	unsigned int stop_streams_calls;
	unsigned int fail_stop_streams_until;
	unsigned int mailbox_off_calls;
	unsigned int disp_streams_off_calls;
	/* DISP_CPU never reports the state it is asked for. */
	bool cpu_stuck;
	/* ... and reports this one instead (0: whatever it had). */
	u32 cpu_stuck_state;
	int pmc_check_ret;
	bool pmc_check_override;
	bool fail_pmc_off;
	bool pmc_off_rollback_failed;
	int pmc_off_check_ret;
	unsigned int fail_disp_streams_off_until;
	unsigned int map_power_calls;
	/* The first map_power() call that fails, 0 for none. */
	unsigned int fail_map_power_from;
	u32 boot_cpu_control;
	u32 display_cpu_control;
};

static const struct dcp_s2r_layout dcp_s2r_pmc_test_layout = {
	.disp_sys = 0x4,
	.disp_fe = 0x8,
	.disp_cpu = 0xc,
};

static void dcp_s2r_pmc_test_noop(struct work_struct *work)
{
}

static int dcp_s2r_pmc_test_map_power(struct apple_dcp *dcp, void __iomem **ps,
				      void __iomem **pwrgate, void __iomem **pmc)
{
	struct dcp_s2r_pmc_test_ctx *ctx = container_of(dcp, struct dcp_s2r_pmc_test_ctx, dcp);

	ctx->map_power_calls++;
	if (ctx->fail_map_power_from && ctx->map_power_calls >= ctx->fail_map_power_from)
		return -ENOMEM;
	*ps = (void __iomem __force *)ctx->ps_regs;
	*pwrgate = NULL;
	*pmc = NULL;
	return 0;
}

static void dcp_s2r_pmc_test_ps_sync(struct apple_dcp *dcp, void __iomem *reg)
{
	struct dcp_s2r_pmc_test_ctx *ctx = container_of(dcp, struct dcp_s2r_pmc_test_ctx, dcp);
	u32 val = readl(reg);

	if (ctx->cpu_stuck &&
	    reg == (void __iomem __force *)&ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4]) {
		if (ctx->cpu_stuck_state)
			writel((val & ~GENMASK(7, 4)) |
			       FIELD_PREP(GENMASK(7, 4), ctx->cpu_stuck_state), reg);
		return;
	}

	val = (val & ~GENMASK(7, 4)) | FIELD_PREP(GENMASK(7, 4), val & GENMASK(3, 0));
	writel(val, reg);
}

static int dcp_s2r_pmc_test_pmc_check(struct apple_dcp *dcp)
{
	struct dcp_s2r_pmc_test_ctx *ctx = container_of(dcp, struct dcp_s2r_pmc_test_ctx, dcp);

	if (ctx->pmc_check_override || ctx->pmc_check_ret)
		return ctx->pmc_check_ret;
	return dcp->s2r_pmc_off ? -EALREADY : 0;
}

static int dcp_s2r_pmc_test_pmc_off(struct apple_dcp *dcp)
{
	struct dcp_s2r_pmc_test_ctx *ctx = container_of(dcp, struct dcp_s2r_pmc_test_ctx, dcp);

	ctx->pmc_off_calls++;
	if (ctx->fail_pmc_off) {
		if (ctx->pmc_off_rollback_failed) {
			ctx->pmc_check_override = true;
			ctx->pmc_check_ret = -EIO;
		} else if (ctx->pmc_off_check_ret) {
			ctx->pmc_check_override = true;
			ctx->pmc_check_ret = ctx->pmc_off_check_ret;
		}
		return -EIO;
	}
	ctx->pmc_check_override = false;
	return 0;
}

static int dcp_s2r_pmc_test_pmc_on(struct apple_dcp *dcp)
{
	struct dcp_s2r_pmc_test_ctx *ctx = container_of(dcp, struct dcp_s2r_pmc_test_ctx, dcp);

	ctx->pmc_on_calls++;
	if (ctx->pmc_on_calls <= ctx->fail_pmc_until)
		return -EIO;
	ctx->pmc_check_override = false;
	ctx->pmc_check_ret = 0;
	return 0;
}

static int dcp_s2r_pmc_test_boot(struct apple_dcp *dcp)
{
	struct dcp_s2r_pmc_test_ctx *ctx = container_of(dcp, struct dcp_s2r_pmc_test_ctx, dcp);

	ctx->boot_calls++;
	ctx->boot_cpu_control = ctx->coproc_regs[APPLE_DCP_COPROC_CPU_CONTROL / 4];
	if (ctx->boot_calls <= ctx->fail_boot_until)
		return -ETIMEDOUT;
	return 0;
}

static int dcp_s2r_pmc_test_display_on(struct apple_dcp *dcp)
{
	struct dcp_s2r_pmc_test_ctx *ctx = container_of(dcp, struct dcp_s2r_pmc_test_ctx, dcp);

	ctx->display_on_calls++;
	ctx->display_cpu_control = ctx->coproc_regs[APPLE_DCP_COPROC_CPU_CONTROL / 4];
	if (ctx->display_on_calls <= ctx->fail_display_until)
		return -ETIMEDOUT;
	if (ctx->display_on_calls > ctx->skip_d572_until)
		dcp_s2r_dart_power(dcp, 1);
	return 0;
}

/* The display DART streams: stopped, unless the test fails the stop. */
static int dcp_s2r_pmc_test_stop_streams(struct apple_dcp *dcp)
{
	struct dcp_s2r_pmc_test_ctx *ctx = container_of(dcp, struct dcp_s2r_pmc_test_ctx, dcp);

	ctx->stop_streams_calls++;
	if (ctx->stop_streams_calls <= ctx->fail_stop_streams_until)
		return -ETIMEDOUT;
	return 0;
}

static int dcp_s2r_pmc_test_disp_streams_off(struct apple_dcp *dcp)
{
	struct dcp_s2r_pmc_test_ctx *ctx = container_of(dcp, struct dcp_s2r_pmc_test_ctx, dcp);

	ctx->disp_streams_off_calls++;
	if (ctx->disp_streams_off_calls <= ctx->fail_disp_streams_off_until)
		return -ETIMEDOUT;
	return 0;
}

static void dcp_s2r_pmc_test_mailbox_off(struct apple_dcp *dcp)
{
	struct dcp_s2r_pmc_test_ctx *ctx = container_of(dcp, struct dcp_s2r_pmc_test_ctx, dcp);

	ctx->mailbox_off_calls++;
}

static const struct dcp_s2r_test_ops dcp_s2r_pmc_test_ops = {
	.map_power = dcp_s2r_pmc_test_map_power,
	.ps_sync = dcp_s2r_pmc_test_ps_sync,
	.pmc_check = dcp_s2r_pmc_test_pmc_check,
	.pmc_off = dcp_s2r_pmc_test_pmc_off,
	.pmc_on = dcp_s2r_pmc_test_pmc_on,
	.boot = dcp_s2r_pmc_test_boot,
	.display_on = dcp_s2r_pmc_test_display_on,
	.stop_streams = dcp_s2r_pmc_test_stop_streams,
	.mailbox_off = dcp_s2r_pmc_test_mailbox_off,
	.disp_streams_off = dcp_s2r_pmc_test_disp_streams_off,
	.d572_timeout_ms = 20,
};

static void dcp_s2r_pmc_test_teardown(void *data)
{
	struct dcp_s2r_pmc_test_ctx *ctx = data;

	iomfb_queue_stop(&ctx->dcp);
	cancel_work_sync(&ctx->dcp.s2r_prewarm_work);
	cancel_delayed_work_sync(&ctx->dcp.s2r_prewarm_off_wq);
	cancel_delayed_work_sync(&ctx->dcp.dpms_ext_wq);
}

static struct dcp_s2r_pmc_test_ctx *
dcp_s2r_pmc_test_init(struct kunit *test, unsigned int fail_pmc_until,
		      unsigned int fail_boot_until, unsigned int fail_display_until,
		      unsigned int skip_d572_until)
{
	struct dcp_s2r_pmc_test_ctx *ctx;
	struct device *dev;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	dev = kunit_device_register(test, "dcp-s2r-pmc");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	ctx->dcp.dev = dev;
	ctx->dcp.fw_compat = DCP_FIRMWARE_V_27_0;
	ctx->dcp.hw.s2r = true;
	ctx->dcp.hw.s2r_layout = &dcp_s2r_pmc_test_layout;
	ctx->dcp.coproc_reg = (void __iomem __force *)ctx->coproc_regs;
	ctx->dcp.s2r_test_ops = &dcp_s2r_pmc_test_ops;
	ctx->fail_pmc_until = fail_pmc_until;
	ctx->fail_boot_until = fail_boot_until;
	ctx->fail_display_until = fail_display_until;
	ctx->skip_d572_until = skip_d572_until;

	init_completion(&ctx->dcp.s2r_dart_done);
	mutex_init(&ctx->dcp.s2r_dart_lock);
	init_waitqueue_head(&ctx->dcp.channels_idle_wq);
	iomfb_queue_init(&ctx->dcp);
	INIT_WORK(&ctx->dcp.s2r_prewarm_work, dcp_s2r_pmc_test_noop);
	INIT_DELAYED_WORK(&ctx->dcp.s2r_prewarm_off_wq, dcp_s2r_pmc_test_noop);
	INIT_DELAYED_WORK(&ctx->dcp.dpms_ext_wq, dcp_s2r_pmc_test_noop);
	mutex_init(&ctx->dcp.s2r_prewarm_lock);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, dcp_s2r_pmc_test_teardown, ctx), 0);

	return ctx;
}

static void dcp_s2r_pmc_dpms_retry_after_failure(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 1, 0, 0, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	dcp->dpms_powered_off = true;
	dcp->s2r_fw_down = true;
	dcp->s2r_pmc_off = true;
	dcp->iomfb.presentation_paused = true;

	/* First unblank: PMC restore fails, so DPMS-off and S2R flags stay armed. */
	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->boot_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->display_on_calls, 0U);
	KUNIT_EXPECT_TRUE(test, dcp->dpms_powered_off);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_fw_down);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_pmc_off);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_TRUE(test, dcp->iomfb.presentation_paused);
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_fe / 4], 0U);
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4], 0U);
	KUNIT_EXPECT_EQ(test, ctx->coproc_regs[APPLE_DCP_COPROC_CPU_CONTROL / 4], 0U);

	/* Second unblank: retries PMC restore, raises FE/CPU, boots, and clears state. */
	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->boot_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->display_on_calls, 1U);
	KUNIT_EXPECT_FALSE(test, dcp->dpms_powered_off);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_fw_down);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_pmc_off);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_FALSE(test, dcp->crashed);
	KUNIT_EXPECT_FALSE(test, dcp->iomfb.presentation_paused);
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_fe / 4], 0xffU);
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4],
			(u32)(0xffU | BIT(28)));
	KUNIT_EXPECT_EQ(test, ctx->coproc_regs[APPLE_DCP_COPROC_CPU_CONTROL / 4],
			(u32)APPLE_DCP_COPROC_CPU_CONTROL_RUN);

	/* Third unblank: already powered on, does not re-run restore. */
	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 2U);
}

static void dcp_s2r_pmc_dpms_retry_after_boot_failure(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 0, 1, 0, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	dcp->dpms_powered_off = true;
	dcp->s2r_fw_down = true;
	dcp->s2r_pmc_off = true;
	dcp->iomfb.presentation_paused = true;

	/* First unblank: boot handshake fails after CPU RUN; unwind restores stopped state. */
	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->boot_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->display_on_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->boot_cpu_control, (u32)APPLE_DCP_COPROC_CPU_CONTROL_RUN);
	KUNIT_EXPECT_EQ(test, ctx->coproc_regs[APPLE_DCP_COPROC_CPU_CONTROL / 4], 0U);
	KUNIT_EXPECT_TRUE(test, dcp->dpms_powered_off);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_fw_down);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_pmc_off);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_TRUE(test, dcp->iomfb.presentation_paused);
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4],
			(u32)GENMASK(9, 8));
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_fe / 4],
			(u32)GENMASK(9, 8));
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4],
			(u32)GENMASK(9, 8));

	/* Second unblank: starts cleanly from stopped/off state and succeeds. */
	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx->boot_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx->display_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->boot_cpu_control, (u32)APPLE_DCP_COPROC_CPU_CONTROL_RUN);
	KUNIT_EXPECT_EQ(test, ctx->coproc_regs[APPLE_DCP_COPROC_CPU_CONTROL / 4],
			(u32)APPLE_DCP_COPROC_CPU_CONTROL_RUN);
	KUNIT_EXPECT_FALSE(test, dcp->dpms_powered_off);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_fw_down);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_pmc_off);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_FALSE(test, dcp->crashed);
	KUNIT_EXPECT_FALSE(test, dcp->iomfb.presentation_paused);
}

static void dcp_s2r_pmc_dpms_retry_after_display_on_failure(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 0, 0, 1, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	dcp->dpms_powered_off = true;
	dcp->s2r_fw_down = true;
	dcp->s2r_pmc_off = true;
	dcp->iomfb.presentation_paused = true;

	/* First unblank: display-on fails after boot; unwind stops CPU and domains. */
	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->boot_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->display_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->display_cpu_control, (u32)APPLE_DCP_COPROC_CPU_CONTROL_RUN);
	KUNIT_EXPECT_EQ(test, ctx->coproc_regs[APPLE_DCP_COPROC_CPU_CONTROL / 4], 0U);
	KUNIT_EXPECT_TRUE(test, dcp->dpms_powered_off);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_fw_down);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_pmc_off);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_TRUE(test, dcp->iomfb.presentation_paused);

	/* Second unblank: starts cleanly from stopped/off state and succeeds. */
	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx->boot_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx->display_on_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->coproc_regs[APPLE_DCP_COPROC_CPU_CONTROL / 4],
			(u32)APPLE_DCP_COPROC_CPU_CONTROL_RUN);
	KUNIT_EXPECT_FALSE(test, dcp->dpms_powered_off);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_fw_down);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_pmc_off);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_FALSE(test, dcp->crashed);
	KUNIT_EXPECT_FALSE(test, dcp->iomfb.presentation_paused);
}

static void dcp_s2r_pmc_dpms_retry_after_d572_timeout(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 0, 0, 0, 1);
	struct apple_dcp *dcp = &ctx->dcp;

	dcp->dpms_powered_off = true;
	dcp->s2r_fw_down = true;
	dcp->s2r_pmc_off = true;
	dcp->iomfb.presentation_paused = true;

	/*
	 * First unblank: set_power_state(1) succeeds but D572 never arrives;
	 * unwind and keep retry flags.
	 */
	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->boot_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->display_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->display_cpu_control, (u32)APPLE_DCP_COPROC_CPU_CONTROL_RUN);
	KUNIT_EXPECT_EQ(test, ctx->coproc_regs[APPLE_DCP_COPROC_CPU_CONTROL / 4], 0U);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_active);
	KUNIT_EXPECT_TRUE(test, dcp->dpms_powered_off);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_fw_down);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_pmc_off);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_TRUE(test, dcp->iomfb.presentation_paused);
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4],
			(u32)GENMASK(9, 8));
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_fe / 4],
			(u32)GENMASK(9, 8));
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4],
			(u32)GENMASK(9, 8));

	/* Second unblank: D572 arrives; starts cleanly from stopped/off state and succeeds. */
	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx->boot_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx->display_on_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->coproc_regs[APPLE_DCP_COPROC_CPU_CONTROL / 4],
			(u32)APPLE_DCP_COPROC_CPU_CONTROL_RUN);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_active);
	KUNIT_EXPECT_FALSE(test, dcp->dpms_powered_off);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_fw_down);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_pmc_off);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_FALSE(test, dcp->crashed);
	KUNIT_EXPECT_FALSE(test, dcp->iomfb.presentation_paused);
}

static void dcp_s2r_pmc_dpms_stream_stop_failure_keeps_domains(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 0, 0, 1, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	ctx->fail_stop_streams_until = 1;
	dcp->dpms_powered_off = true;
	dcp->s2r_fw_down = true;
	dcp->s2r_pmc_off = true;
	dcp->iomfb.presentation_paused = true;

	/*
	 * Display-on fails and the unwind cannot stop the display DART streams:
	 * the CPU is stopped, but the domains and the PMC interface stay up and
	 * the DCP is marked crashed.
	 */
	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_EQ(test, ctx->display_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->stop_streams_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->coproc_regs[APPLE_DCP_COPROC_CPU_CONTROL / 4], 0U);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_pmc_off);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_TRUE(test, dcp->dpms_powered_off);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_fw_down);
	KUNIT_EXPECT_NE(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4],
			(u32)GENMASK(9, 8));
	KUNIT_EXPECT_NE(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_fe / 4],
			(u32)GENMASK(9, 8));
}

/*
 * The resume's firmware start (dcp_s2r_prewarm_work()) fails its boot. The
 * DCP is left as DPMS off left it, stopped and powered down, and not crashed,
 * only when the unwind could stop the streams and lower the domains.
 */
static struct dcp_s2r_pmc_test_ctx *dcp_s2r_pmc_prewarm_failed_boot(struct kunit *test,
								    unsigned int fail_streams,
								    unsigned int fail_map_from)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 0, 1, 0, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	ctx->fail_stop_streams_until = fail_streams;
	ctx->fail_map_power_from = fail_map_from;
	/* Never dereferenced: the mailbox goes off through the test hook. */
	dcp->rtk = (struct apple_rtkit *)ctx;
	dcp->dpms_powered_off = true;
	dcp->s2r_fw_down = true;
	dcp->s2r_pmc_off = true;

	dcp_s2r_prewarm_work(&dcp->s2r_prewarm_work);
	KUNIT_EXPECT_EQ(test, ctx->boot_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->mailbox_off_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->stop_streams_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->coproc_regs[APPLE_DCP_COPROC_CPU_CONTROL / 4], 0U);
	KUNIT_EXPECT_TRUE(test, dcp->dpms_powered_off);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_fw_down);
	return ctx;
}

static void dcp_s2r_pmc_prewarm_failure_unwinds(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_prewarm_failed_boot(test, 0, 0);

	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 1U);
	KUNIT_EXPECT_FALSE(test, ctx->dcp.s2r_domains_up);
	KUNIT_EXPECT_TRUE(test, ctx->dcp.s2r_pmc_off);
	KUNIT_EXPECT_FALSE(test, ctx->dcp.crashed);
}

static void dcp_s2r_pmc_prewarm_stream_stop_failure_crashes(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_prewarm_failed_boot(test, 1, 0);

	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 0U);
	KUNIT_EXPECT_TRUE(test, ctx->dcp.s2r_domains_up);
	KUNIT_EXPECT_FALSE(test, ctx->dcp.s2r_pmc_off);
	KUNIT_EXPECT_TRUE(test, ctx->dcp.crashed);
}

static void dcp_s2r_pmc_prewarm_power_off_failure_crashes(struct kunit *test)
{
	/* The domains' power-on maps them first; the unwind's power-off cannot. */
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_prewarm_failed_boot(test, 0, 2);

	KUNIT_EXPECT_EQ(test, ctx->map_power_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 0U);
	KUNIT_EXPECT_TRUE(test, ctx->dcp.s2r_domains_up);
	KUNIT_EXPECT_TRUE(test, ctx->dcp.crashed);
}

/*
 * D572 turned the display DART on before the start failed: the unwind drains it
 * before the DCP's, and a failed drain leaves the domains up.
 */
static void dcp_s2r_pmc_dpms_disp_drain_before_power_off(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 0, 0, 1, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	dcp->dpms_powered_off = true;
	dcp->s2r_fw_down = true;
	dcp->s2r_pmc_off = true;

	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_EQ(test, ctx->disp_streams_off_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->stop_streams_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 1U);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_domains_up);
}

static void dcp_s2r_pmc_dpms_disp_drain_failure_keeps_domains(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 0, 0, 1, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	ctx->fail_disp_streams_off_until = 1;
	dcp->dpms_powered_off = true;
	dcp->s2r_fw_down = true;
	dcp->s2r_pmc_off = true;

	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_EQ(test, ctx->disp_streams_off_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->stop_streams_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 0U);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_pmc_off);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
}

/*
 * DISP_CPU never comes up: the power-on lowers CPU, FE, the PMC interface it
 * raised and SYS again, since s2r_domains_up stays clear and no unwind would.
 */
/* Domains a failed start left up undrained are not started over by the next unblank. */
static void dcp_s2r_pmc_dpms_no_retry_after_failed_drain(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 0, 0, 1, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	ctx->fail_disp_streams_off_until = 1;
	dcp->dpms_powered_off = true;
	dcp->s2r_fw_down = true;
	dcp->s2r_pmc_off = true;

	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_start_stuck);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);

	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->boot_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->display_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->disp_streams_off_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 0U);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_TRUE(test, dcp->dpms_powered_off);
}

static void dcp_s2r_pmc_cpu_timeout_rolls_back(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 0, 0, 0, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	ctx->cpu_stuck = true;
	dcp->s2r_pmc_off = true;
	KUNIT_EXPECT_EQ(test, dcp_s2r_domains_on(dcp), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 1U);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_pmc_off);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_start_stuck);
	KUNIT_EXPECT_FALSE(test, dcp->crashed);
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4],
			(u32)GENMASK(9, 8));
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_fe / 4],
			(u32)GENMASK(9, 8));
	KUNIT_EXPECT_FALSE(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4] &
			   (BIT(28) | GENMASK(3, 0)));
}

/* ... and when the PMC interface will not go off, SYS stays up and the DCP is crashed. */
static void dcp_s2r_pmc_cpu_timeout_rollback_failure_crashes(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 0, 0, 0, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	ctx->cpu_stuck = true;
	ctx->fail_pmc_off = true;
	dcp->s2r_pmc_off = true;
	KUNIT_ASSERT_EQ(test, dcp_s2r_warm_restart(dcp), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 1U);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_pmc_off);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_start_stuck);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_fe / 4],
			(u32)GENMASK(9, 8));
	KUNIT_EXPECT_NE(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4],
			(u32)GENMASK(9, 8));

	ctx->cpu_stuck = false;
	ctx->fail_pmc_off = false;
	KUNIT_EXPECT_EQ(test, dcp_s2r_warm_restart(dcp), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->boot_calls, 0U);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
}

/* A PMC interface already on, not raised by this power-on: SYS stays up under it. */
static void dcp_s2r_pmc_cpu_timeout_keeps_sys_under_pmc(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 0, 0, 0, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	ctx->cpu_stuck = true;
	dcp->s2r_pmc_off = false;
	KUNIT_EXPECT_EQ(test, dcp_s2r_domains_on(dcp), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 0U);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_NE(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4],
			(u32)GENMASK(9, 8));
}

/* Without a PMC interface, SYS goes down. */
static void dcp_s2r_pmc_cpu_timeout_lowers_sys_without_pmc(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 0, 0, 0, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	ctx->cpu_stuck = true;
	ctx->pmc_check_ret = -ENODEV;
	KUNIT_EXPECT_EQ(test, dcp_s2r_domains_on(dcp), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, dcp->crashed);
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4],
			(u32)GENMASK(9, 8));
}

/* A CPU stuck between states: the rollback cannot confirm it off. */
static void dcp_s2r_pmc_cpu_timeout_stuck_cpu_crashes(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 0, 0, 0, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	ctx->cpu_stuck = true;
	ctx->cpu_stuck_state = 0x5;
	dcp->s2r_pmc_off = true;
	KUNIT_EXPECT_EQ(test, dcp_s2r_domains_on(dcp), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 1U);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
}

static void dcp_s2r_pmc_dpms_fw_already_up(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 0, 0, 0, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	dcp->dpms_powered_off = true;
	dcp->s2r_fw_down = false;
	dcp->s2r_pmc_off = true;

	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 0U);
	KUNIT_EXPECT_FALSE(test, dcp->dpms_powered_off);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_pmc_off);
}

/*
 * PMC restore fails without confirming the interface off (e.g. boost stuck on):
 * DISP_SYS stays up, the failure is latched, and later restarts refuse with -EIO.
 */
static void dcp_s2r_pmc_restore_failure_keeps_sys_and_latches(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 1, 0, 0, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	dcp->s2r_pmc_off = true;
	ctx->pmc_check_ret = -EIO;

	KUNIT_ASSERT_EQ(test, dcp_s2r_warm_restart(dcp), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->boot_calls, 0U);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_pmc_off);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_start_stuck);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_NE(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4],
			(u32)GENMASK(9, 8));

	ctx->pmc_check_ret = 0;
	KUNIT_EXPECT_EQ(test, dcp_s2r_warm_restart(dcp), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->boot_calls, 0U);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
}

/*
 * When PMC restore fails while leaving the interface reported on, dcp tries to
 * turn it off before lowering SYS; if that off fails, SYS stays up and latches.
 */
static void dcp_s2r_pmc_restore_left_on_rollback_failure_latches(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 2, 0, 0, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	dcp->s2r_pmc_off = true;
	ctx->pmc_check_override = true;
	ctx->pmc_check_ret = 0;

	KUNIT_EXPECT_EQ(test, dcp_s2r_domains_on(dcp), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 1U);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_start_stuck);
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4],
			(u32)GENMASK(9, 8));

	ctx->pmc_check_override = true;
	ctx->fail_pmc_off = true;
	KUNIT_ASSERT_EQ(test, dcp_s2r_warm_restart(dcp), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 2U);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_start_stuck);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_NE(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4],
			(u32)GENMASK(9, 8));
}

/*
 * Once s2r_start_stuck is latched, neither external wake start nor the
 * refused-sleep power-cycle path clears crashed or touches the domains.
 */
static void dcp_s2r_pmc_ext_stuck_refuses_start_and_cycle(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 0, 0, 0, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	dcp->hw.s2r_ext = true;
	ctx->cpu_stuck = true;
	ctx->fail_pmc_off = true;
	dcp->s2r_pmc_off = true;

	KUNIT_ASSERT_EQ(test, dcp_s2r_domains_on(dcp), -ETIMEDOUT);
	KUNIT_ASSERT_TRUE(test, dcp->s2r_start_stuck);
	KUNIT_ASSERT_TRUE(test, dcp->crashed);

	ctx->cpu_stuck = false;
	ctx->fail_pmc_off = false;
	KUNIT_EXPECT_EQ(test, dcp_s2r_ext_start(dcp, false), -EIO);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_EQ(test, dcp_s2r_ext_start(dcp, true), -EIO);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_EQ(test, dcp_s2r_ext_cycle(dcp), -EIO);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_EQ(test, dcp_s2r_refused_domains_off(dcp), -EIO);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_EQ(test, ctx->map_power_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 1U);
}

/*
 * When clearing BWR and rolling back boost both fail during dcp_s2r_domains_off(),
 * pmc_check() returns -EIO: s2r_pmc_off stays clear (DISP_SYS is not lowered),
 * s2r_pmc_restore records the pending restoration, and the next DPMS unblank
 * restores PMC before starting FE/CPU.
 */
static void dcp_s2r_pmc_off_rollback_failure_restores_on_unblank(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 0, 0, 0, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	ctx->fail_pmc_off = true;
	ctx->pmc_off_rollback_failed = true;
	dcp->s2r_domains_up = true;
	dcp->s2r_fw_down = true;
	dcp->iomfb.presentation_paused = true;
	ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4] = 0xffU | BIT(28);
	ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_fe / 4] = 0xffU;
	ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4] = 0xffU | BIT(28);

	KUNIT_ASSERT_EQ(test, dcp_s2r_domains_off(dcp), -EIO);
	dcp->dpms_powered_off = true;
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 1U);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_pmc_off);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_pmc_restore);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_start_stuck);
	KUNIT_EXPECT_NE(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4],
			(u32)GENMASK(9, 8));
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_fe / 4],
			(u32)GENMASK(9, 8));
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4],
			(u32)GENMASK(9, 8));

	/* Repeated domains_off sees -EIO and does not lower DISP_SYS. */
	KUNIT_EXPECT_EQ(test, dcp_s2r_domains_off(dcp), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 1U);
	KUNIT_EXPECT_NE(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4],
			(u32)GENMASK(9, 8));

	/* Next unblank restores PMC before raising FE/CPU and starting display. */
	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->boot_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->display_on_calls, 1U);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_pmc_off);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_pmc_restore);
	KUNIT_EXPECT_FALSE(test, dcp->dpms_powered_off);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_fw_down);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_FALSE(test, dcp->crashed);
	KUNIT_EXPECT_FALSE(test, dcp->iomfb.presentation_paused);
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_fe / 4], 0xffU);
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4],
			(u32)(0xffU | BIT(28)));
}

/*
 * If PMC restoration fails on the unblank following a failed domains_off rollback,
 * FE and CPU remain lowered, DISP_SYS stays up, and s2r_start_stuck latches.
 */
static void dcp_s2r_pmc_off_rollback_failure_blocks_fe_cpu_if_restore_fails(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 1, 0, 0, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	ctx->fail_pmc_off = true;
	ctx->pmc_off_rollback_failed = true;
	dcp->s2r_domains_up = true;
	dcp->s2r_fw_down = true;
	dcp->iomfb.presentation_paused = true;
	ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4] = 0xffU | BIT(28);
	ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_fe / 4] = 0xffU;
	ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4] = 0xffU | BIT(28);

	KUNIT_ASSERT_EQ(test, dcp_s2r_domains_off(dcp), -EIO);
	dcp->dpms_powered_off = true;
	KUNIT_ASSERT_TRUE(test, dcp->s2r_pmc_restore);
	KUNIT_ASSERT_FALSE(test, dcp->s2r_pmc_off);

	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->boot_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->display_on_calls, 0U);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_pmc_off);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_pmc_restore);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_start_stuck);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_TRUE(test, dcp->dpms_powered_off);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_fw_down);
	KUNIT_EXPECT_NE(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4],
			(u32)GENMASK(9, 8));
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_fe / 4],
			(u32)GENMASK(9, 8));
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4],
			(u32)GENMASK(9, 8));

	/* Latched stuck: subsequent unblank does not retry or raise FE/CPU. */
	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->boot_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_fe / 4],
			(u32)GENMASK(9, 8));
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4],
			(u32)GENMASK(9, 8));
}

/*
 * Verify that when PMC off fails (with either rollback failure or immediate PMC
 * restoration) and DISP_CPU never reaches off, DISP_SYS stays up,
 * s2r_start_stuck latches, and a subsequent unblank refuses to restart.
 */
static void dcp_s2r_pmc_verify_off_cpu_timeout(struct kunit *test, bool rollback_failed,
					       int off_check_ret, bool expect_pmc_restore,
					       unsigned int expected_pmc_on)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 0, 0, 0, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	ctx->fail_pmc_off = true;
	ctx->pmc_off_rollback_failed = rollback_failed;
	ctx->pmc_off_check_ret = off_check_ret;
	ctx->cpu_stuck = true;
	dcp->s2r_domains_up = true;
	dcp->s2r_fw_down = true;
	dcp->iomfb.presentation_paused = true;
	ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4] = 0xffU | BIT(28);
	ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_fe / 4] = 0xffU;
	ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4] = 0xffU | BIT(28);

	KUNIT_ASSERT_EQ(test, dcp_s2r_domains_off(dcp), -ETIMEDOUT);
	dcp->dpms_powered_off = true;
	KUNIT_EXPECT_EQ(test, ctx->pmc_off_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, expected_pmc_on);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_pmc_off);
	KUNIT_EXPECT_EQ(test, dcp->s2r_pmc_restore, expect_pmc_restore);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_start_stuck);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_NE(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4],
			(u32)GENMASK(9, 8));
	KUNIT_EXPECT_EQ(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_fe / 4],
			(u32)GENMASK(9, 8));
	{
		u32 cpu_ps = FIELD_GET(GENMASK(7, 4),
				       ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4]);

		KUNIT_EXPECT_EQ(test, cpu_ps, 0xfU);
	}

	/* Even with PMC restoration able to succeed, unblank must not restart. */
	ctx->cpu_stuck = false;
	ctx->fail_pmc_off = false;
	dcp_dpms_power_on(dcp);
	KUNIT_EXPECT_EQ(test, ctx->pmc_on_calls, expected_pmc_on);
	KUNIT_EXPECT_EQ(test, ctx->boot_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->display_on_calls, 0U);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_start_stuck);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_TRUE(test, dcp->dpms_powered_off);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_FALSE(test, ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4] &
			   (BIT(28) | GENMASK(3, 0)));
}

static void dcp_s2r_pmc_off_rollback_failure_cpu_timeout_blocks_restart(struct kunit *test)
{
	dcp_s2r_pmc_verify_off_cpu_timeout(test, true, 0, true, 0U);
}

static void dcp_s2r_pmc_off_restore_cpu_timeout_blocks_restart(struct kunit *test)
{
	dcp_s2r_pmc_verify_off_cpu_timeout(test, false, -EALREADY, false, 1U);
}

/*
 * When a late sleep refusal happens after sleep_display_off() already lowered
 * DISP_CPU/FE/SYS (PS_ACTUAL, PS_TARGET, and auto-gating all clear),
 * dcp_s2r_refused_domains_off() must mark the domains off and return 0 without
 * touching the unpowered DART.
 */
static void dcp_s2r_pmc_refused_already_off_skips_dart(struct kunit *test)
{
	struct dcp_s2r_pmc_test_ctx *ctx = dcp_s2r_pmc_test_init(test, 0, 0, 0, 0);
	struct apple_dcp *dcp = &ctx->dcp;

	dcp->s2r_domains_up = true;
	dcp->s2r_dcp_dart = NULL;
	ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4] = 0;
	ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_fe / 4] = 0;
	ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4] = 0;

	KUNIT_EXPECT_EQ(test, dcp_s2r_refused_domains_off(dcp), 0);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_EQ(test, ctx->map_power_calls, 1U);

	/* External DCP also records its idle power state as off. */
	dcp->hw.s2r_ext = true;
	dcp->s2r_domains_up = true;
	dcp->ext_idle_domains_off = false;
	dcp->ext_idle_power = DCP_EXT_POWER_ON;

	KUNIT_EXPECT_EQ(test, dcp_s2r_refused_domains_off(dcp), 0);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_TRUE(test, dcp->ext_idle_domains_off);
	KUNIT_EXPECT_EQ(test, dcp->ext_idle_power, DCP_EXT_POWER_OFF);
	KUNIT_EXPECT_EQ(test, ctx->map_power_calls, 2U);

	/* Auto-gated idle CPU (PS_ACTUAL == 0, PS_TARGET == 0xf, BIT(28) set) must not skip. */
	dcp->s2r_domains_up = true;
	ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4] = 0x1000000fU;

	KUNIT_EXPECT_EQ(test, dcp_s2r_refused_domains_off(dcp), -ENODEV);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_EQ(test, ctx->map_power_calls, 3U);

	/* Target-on or auto-gating-only CPU words must also continue to teardown. */
	ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4] = 0x0000000fU;
	KUNIT_EXPECT_EQ(test, dcp_s2r_refused_domains_off(dcp), -ENODEV);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_EQ(test, ctx->map_power_calls, 4U);

	ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4] = 0x10000000U;
	KUNIT_EXPECT_EQ(test, dcp_s2r_refused_domains_off(dcp), -ENODEV);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_EQ(test, ctx->map_power_calls, 5U);

	/* If any display domain is still powered, continue to the DART path. */
	ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_cpu / 4] = 0;
	ctx->ps_regs[dcp_s2r_pmc_test_layout.disp_sys / 4] = 0xffU;

	KUNIT_EXPECT_EQ(test, dcp_s2r_refused_domains_off(dcp), -ENODEV);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_domains_up);
	KUNIT_EXPECT_EQ(test, ctx->map_power_calls, 6U);
}

static struct kunit_case dcp_s2r_pmc_cases[] = {
	KUNIT_CASE(dcp_s2r_pmc_dpms_retry_after_failure),
	KUNIT_CASE(dcp_s2r_pmc_dpms_retry_after_boot_failure),
	KUNIT_CASE(dcp_s2r_pmc_dpms_retry_after_display_on_failure),
	KUNIT_CASE(dcp_s2r_pmc_dpms_retry_after_d572_timeout),
	KUNIT_CASE(dcp_s2r_pmc_dpms_stream_stop_failure_keeps_domains),
	KUNIT_CASE(dcp_s2r_pmc_dpms_disp_drain_before_power_off),
	KUNIT_CASE(dcp_s2r_pmc_dpms_disp_drain_failure_keeps_domains),
	KUNIT_CASE(dcp_s2r_pmc_dpms_no_retry_after_failed_drain),
	KUNIT_CASE(dcp_s2r_pmc_cpu_timeout_rolls_back),
	KUNIT_CASE(dcp_s2r_pmc_cpu_timeout_rollback_failure_crashes),
	KUNIT_CASE(dcp_s2r_pmc_cpu_timeout_keeps_sys_under_pmc),
	KUNIT_CASE(dcp_s2r_pmc_cpu_timeout_lowers_sys_without_pmc),
	KUNIT_CASE(dcp_s2r_pmc_cpu_timeout_stuck_cpu_crashes),
	KUNIT_CASE(dcp_s2r_pmc_prewarm_failure_unwinds),
	KUNIT_CASE(dcp_s2r_pmc_prewarm_stream_stop_failure_crashes),
	KUNIT_CASE(dcp_s2r_pmc_prewarm_power_off_failure_crashes),
	KUNIT_CASE(dcp_s2r_pmc_dpms_fw_already_up),
	KUNIT_CASE(dcp_s2r_pmc_restore_failure_keeps_sys_and_latches),
	KUNIT_CASE(dcp_s2r_pmc_restore_left_on_rollback_failure_latches),
	KUNIT_CASE(dcp_s2r_pmc_ext_stuck_refuses_start_and_cycle),
	KUNIT_CASE(dcp_s2r_pmc_off_rollback_failure_restores_on_unblank),
	KUNIT_CASE(dcp_s2r_pmc_off_rollback_failure_blocks_fe_cpu_if_restore_fails),
	KUNIT_CASE(dcp_s2r_pmc_off_rollback_failure_cpu_timeout_blocks_restart),
	KUNIT_CASE(dcp_s2r_pmc_off_restore_cpu_timeout_blocks_restart),
	KUNIT_CASE(dcp_s2r_pmc_refused_already_off_skips_dart),
	{}
};

static struct kunit_suite dcp_s2r_pmc_suite = {
	.name = "apple-dcp-s2r-pmc",
	.test_cases = dcp_s2r_pmc_cases,
};

kunit_test_suite(dcp_s2r_pmc_suite);
