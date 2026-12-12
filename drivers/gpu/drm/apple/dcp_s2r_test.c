// SPDX-License-Identifier: GPL-2.0-only
/* Included by dcp.c to verify DART wake ordering on s2r_disp_dart_with_dcp pipelines. */
#include <kunit/device.h>
#include <kunit/of.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>

enum dcp_s2r_test_op {
	DCP_S2R_TEST_GAPF = 1,
	DCP_S2R_TEST_EXT_DOMAINS_ON,
	DCP_S2R_TEST_DOMAINS_OFF,
	DCP_S2R_TEST_DOMAINS_ON,
	DCP_S2R_TEST_POWER_DARK_OFF,
	DCP_S2R_TEST_DCP_STREAMS_ON,
	DCP_S2R_TEST_DISP_STREAMS_ON,
	DCP_S2R_TEST_EXT_RTKIT_CYCLED,
	DCP_S2R_TEST_EXT_RTKIT_SLEEP,
	DCP_S2R_TEST_WARM_RTKIT_BOOT,
	DCP_S2R_TEST_T8103_13_5_RTKIT_WAKE,
	DCP_S2R_TEST_EXT_WITHDRAW_DPTX,
};

struct dcp_s2r_test_ctx {
	struct apple_dcp *dcp;
	struct device dev;
	struct device dcp_dart;
	struct device disp_dart;
	struct device_node node;
	enum dcp_s2r_test_op ops[8];
	u32 coproc_regs[0x50 / sizeof(u32)];
	u32 dcp_streams;
	u32 disp_streams;
	unsigned int nops;
	unsigned int idle_calls;
	unsigned int undo_calls;
	unsigned int put_darts_calls;
	unsigned int a500_calls;
	int idle_ret;
	int streams_ret;
	int power_ret;
	unsigned int power_calls;
	bool power_d572;
	bool power_leaves_call;
	bool rtkit_crashed;
	bool domains_on_saw_up;
	bool find_darts_missing_dcp;
	bool withdraw_saw_hpd_done;
	bool withdraw_saw_crtc_off;
};

static struct dcp_s2r_test_ctx *dcp_s2r_test_current(struct kunit **out_test)
{
	struct kunit *test = kunit_get_current_test();

	if (out_test)
		*out_test = test;
	return test ? test->priv : NULL;
}

static void dcp_s2r_test_push(struct dcp_s2r_test_ctx *ctx, enum dcp_s2r_test_op op)
{
	struct kunit *test = kunit_get_current_test();

	KUNIT_ASSERT_LT(test, ctx->nops, (unsigned int)ARRAY_SIZE(ctx->ops));
	ctx->ops[ctx->nops++] = op;
}

static int dcp_s2r_test_gapf_ready(struct device *dev)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_PTR_EQ(test, dev, &ctx->dcp_dart);
	dcp_s2r_test_push(ctx, DCP_S2R_TEST_GAPF);
	return 0;
}

static int dcp_s2r_test_ext_domains_on(struct apple_dcp *dcp)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_PTR_EQ(test, dcp, ctx->dcp);
	dcp_s2r_test_push(ctx, DCP_S2R_TEST_EXT_DOMAINS_ON);
	/* As the real power-on does once the CPU reads on. */
	dcp->ext_idle_domains_off = false;
	return 0;
}

static int dcp_s2r_test_domains_off(struct apple_dcp *dcp)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_PTR_EQ(test, dcp, ctx->dcp);
	dcp->s2r_domains_up = false;
	dcp_s2r_test_push(ctx, DCP_S2R_TEST_DOMAINS_OFF);
	return 0;
}

static int dcp_s2r_test_domains_on(struct apple_dcp *dcp)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_PTR_EQ(test, dcp, ctx->dcp);
	ctx->domains_on_saw_up = dcp->s2r_domains_up;
	dcp->s2r_domains_up = true;
	dcp_s2r_test_push(ctx, DCP_S2R_TEST_DOMAINS_ON);
	return 0;
}

static int dcp_s2r_test_power_dark(struct device *dev, bool dark)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_PTR_EQ(test, dev, &ctx->disp_dart);
	KUNIT_EXPECT_FALSE(test, dark);
	dcp_s2r_test_push(ctx, DCP_S2R_TEST_POWER_DARK_OFF);
	return 0;
}

static int dcp_s2r_test_display_streams(struct device *dev, u32 streams, bool on, bool flush)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_TRUE(test, on);
	KUNIT_EXPECT_FALSE(test, flush);
	if (dev == &ctx->dcp_dart) {
		ctx->dcp_streams = streams;
		dcp_s2r_test_push(ctx, DCP_S2R_TEST_DCP_STREAMS_ON);
	} else {
		KUNIT_EXPECT_PTR_EQ(test, dev, &ctx->disp_dart);
		ctx->disp_streams = streams;
		dcp_s2r_test_push(ctx, DCP_S2R_TEST_DISP_STREAMS_ON);
	}
	return ctx->streams_ret;
}

static int dcp_s2r_test_ext_rtkit_wake(struct apple_dcp *dcp, void __iomem *control, bool cycled)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_PTR_EQ(test, dcp, ctx->dcp);
	dcp_s2r_test_push(ctx, cycled ? DCP_S2R_TEST_EXT_RTKIT_CYCLED :
					DCP_S2R_TEST_EXT_RTKIT_SLEEP);
	return 0;
}

static int dcp_s2r_test_warm_rtkit_boot(struct apple_dcp *dcp)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_PTR_EQ(test, dcp, ctx->dcp);
	dcp_s2r_test_push(ctx, DCP_S2R_TEST_WARM_RTKIT_BOOT);
	return 0;
}

static int dcp_s2r_test_t8103_13_5_rtkit_wake(struct apple_dcp *dcp)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_PTR_EQ(test, dcp, ctx->dcp);
	dcp_s2r_test_push(ctx, DCP_S2R_TEST_T8103_13_5_RTKIT_WAKE);
	return 0;
}

static void dcp_s2r_test_put_darts(struct apple_dcp *dcp)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_PTR_EQ(test, dcp, ctx->dcp);
	ctx->put_darts_calls++;
	dcp->s2r_dcp_dart = NULL;
	dcp->s2r_disp_dart = NULL;
}

static bool dcp_s2r_test_13_5_wanted(struct apple_dcp *dcp)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_PTR_EQ(test, dcp, ctx->dcp);
	return true;
}

static void dcp_s2r_test_find_darts(struct apple_dcp *dcp)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_PTR_EQ(test, dcp, ctx->dcp);
	dcp->s2r_dcp_dart = ctx->find_darts_missing_dcp ? NULL : &ctx->dcp_dart;
	dcp->s2r_disp_dart = &ctx->disp_dart;
}

static int dcp_s2r_test_13_5_a500(struct apple_dcp *dcp)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_PTR_EQ(test, dcp, ctx->dcp);
	ctx->a500_calls++;
	return 0;
}

static int dcp_s2r_test_ext_withdraw_dptx(struct apple_dcp *dcp)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_PTR_EQ(test, dcp, ctx->dcp);
	ctx->withdraw_saw_hpd_done = completion_done(&dcp->typec_iomfb_hpd_ready);
	ctx->withdraw_saw_crtc_off = READ_ONCE(dcp->typec_crtc_off);
	dcp_s2r_test_push(ctx, DCP_S2R_TEST_EXT_WITHDRAW_DPTX);
	return 0;
}

static struct dcp_s2r_test_ctx *dcp_s2r_test_setup(struct kunit *test,
						   const struct apple_dcp_hw_data *hw)
{
	struct dcp_s2r_test_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->dcp = kunit_kzalloc(test, sizeof(*ctx->dcp), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx->dcp);

	ctx->node.name = "dcp";
	ctx->node.full_name = "dcp";
	ctx->dev.init_name = "dcp-s2r-test";
	ctx->dev.of_node = &ctx->node;
	ctx->dcp_dart.init_name = "dcp-s2r-dcp-dart";
	ctx->disp_dart.init_name = "dcp-s2r-disp-dart";

	ctx->dcp->dev = &ctx->dev;
	ctx->dcp->hw = *hw;
	ctx->dcp->rtk = (struct apple_rtkit *)1;
	ctx->dcp->s2r_dcp_dart = &ctx->dcp_dart;
	ctx->dcp->s2r_disp_dart = &ctx->disp_dart;
	test->priv = ctx;

	kunit_activate_static_stub(test, dcp_s2r_dart_gapf_ready, dcp_s2r_test_gapf_ready);
	kunit_activate_static_stub(test, dcp_s2r_ext_domains_on, dcp_s2r_test_ext_domains_on);
	kunit_activate_static_stub(test, dcp_s2r_domains_on, dcp_s2r_test_domains_on);
	kunit_activate_static_stub(test, dcp_s2r_dart_power_dark, dcp_s2r_test_power_dark);
	kunit_activate_static_stub(test, dcp_s2r_dart_display_streams,
				   dcp_s2r_test_display_streams);
	kunit_activate_static_stub(test, dcp_s2r_ext_rtkit_wake, dcp_s2r_test_ext_rtkit_wake);
	kunit_activate_static_stub(test, dcp_s2r_warm_rtkit_boot, dcp_s2r_test_warm_rtkit_boot);
	kunit_activate_static_stub(test, dcp_external_withdraw_dptx_locked,
				   dcp_s2r_test_ext_withdraw_dptx);

	return ctx;
}

/*
 * T8103 DCPExt: dcp_s2r_ext_start() must not clear display_dark before
 * apple_dart_display_streams(s2r_disp_dart, ..., true, false) restores TTBR/TCR
 * and runs the post-restore TLB invalidation on dark exit.
 */
static void dcp_s2r_t8103_dcpext_wake_order(struct kunit *test)
{
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_setup(test, &apple_dcp_hw_t8103_dcpext);

	ctx->dcp->ext_idle_domains_off = true;
	KUNIT_ASSERT_EQ(test, dcp_s2r_ext_start(ctx->dcp, true), 0);
	KUNIT_EXPECT_FALSE(test, ctx->dcp->ext_idle_domains_off);
	KUNIT_EXPECT_EQ(test, ctx->nops, 5U);
	KUNIT_EXPECT_EQ(test, ctx->ops[0], DCP_S2R_TEST_GAPF);
	KUNIT_EXPECT_EQ(test, ctx->ops[1], DCP_S2R_TEST_EXT_DOMAINS_ON);
	KUNIT_EXPECT_EQ(test, ctx->ops[2], DCP_S2R_TEST_DCP_STREAMS_ON);
	KUNIT_EXPECT_EQ(test, ctx->ops[3], DCP_S2R_TEST_DISP_STREAMS_ON);
	KUNIT_EXPECT_EQ(test, ctx->ops[4], DCP_S2R_TEST_EXT_RTKIT_CYCLED);
	KUNIT_EXPECT_EQ(test, ctx->dcp_streams, dcp_s2r_t8103_ext.dcp_streams);
	KUNIT_EXPECT_EQ(test, ctx->disp_streams, dcp_s2r_t8103_ext.disp_streams);

	ctx->nops = 0;
	ctx->dcp->ext_idle_domains_off = true;
	KUNIT_ASSERT_EQ(test, dcp_s2r_ext_start(ctx->dcp, false), 0);
	KUNIT_EXPECT_FALSE(test, ctx->dcp->ext_idle_domains_off);
	KUNIT_EXPECT_EQ(test, ctx->nops, 5U);
	KUNIT_EXPECT_EQ(test, ctx->ops[2], DCP_S2R_TEST_DCP_STREAMS_ON);
	KUNIT_EXPECT_EQ(test, ctx->ops[3], DCP_S2R_TEST_DISP_STREAMS_ON);
	KUNIT_EXPECT_EQ(test, ctx->ops[4], DCP_S2R_TEST_EXT_RTKIT_SLEEP);
}

/* External DCPs without s2r_disp_dart_with_dcp clear dark mode after domain power-on. */
static void dcp_s2r_t8140_dcpext_wake_order(struct kunit *test)
{
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_setup(test, &apple_dcp_hw_t8140_external);

	KUNIT_ASSERT_EQ(test, dcp_s2r_ext_start(ctx->dcp, true), 0);
	KUNIT_EXPECT_EQ(test, ctx->nops, 5U);
	KUNIT_EXPECT_EQ(test, ctx->ops[0], DCP_S2R_TEST_GAPF);
	KUNIT_EXPECT_EQ(test, ctx->ops[1], DCP_S2R_TEST_EXT_DOMAINS_ON);
	KUNIT_EXPECT_EQ(test, ctx->ops[2], DCP_S2R_TEST_POWER_DARK_OFF);
	KUNIT_EXPECT_EQ(test, ctx->ops[3], DCP_S2R_TEST_DCP_STREAMS_ON);
	KUNIT_EXPECT_EQ(test, ctx->ops[4], DCP_S2R_TEST_EXT_RTKIT_CYCLED);
	KUNIT_EXPECT_EQ(test, ctx->dcp_streams, dcp_s2r_t8140.dcp_streams);
}

/* T8103 internal DCP warm restart keeps the same wake ordering. */
static void dcp_s2r_t8103_warm_restart_wake_order(struct kunit *test)
{
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_setup(test, &apple_dcp_hw_t8103);

	/*
	 * Only a firmware 27 panel sends the opaque-X property again after a
	 * warm restart (iomfb_opaque_x_restarted()); this pipe keeps its state.
	 */
	atomic_set(&ctx->dcp->iomfb.opaque_x_state, IOMFB_OPAQUE_X_READY);
	KUNIT_ASSERT_EQ(test, dcp_s2r_warm_restart(ctx->dcp), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->dcp->iomfb.opaque_x_state),
			IOMFB_OPAQUE_X_READY);
	KUNIT_EXPECT_EQ(test, ctx->nops, 4U);
	KUNIT_EXPECT_EQ(test, ctx->ops[0], DCP_S2R_TEST_DOMAINS_ON);
	KUNIT_EXPECT_EQ(test, ctx->ops[1], DCP_S2R_TEST_DCP_STREAMS_ON);
	KUNIT_EXPECT_EQ(test, ctx->ops[2], DCP_S2R_TEST_DISP_STREAMS_ON);
	KUNIT_EXPECT_EQ(test, ctx->ops[3], DCP_S2R_TEST_WARM_RTKIT_BOOT);
	KUNIT_EXPECT_EQ(test, ctx->dcp_streams, dcp_s2r_t8103.dcp_streams);
	KUNIT_EXPECT_EQ(test, ctx->disp_streams, dcp_s2r_t8103.disp_streams);
}

/*
 * T8142 DCPExt (V27 Type-C): DPMS power-off keeps DPTX up, so deep-sleep
 * dcp_external_stop_locked() is what drops the link. It must reinitialize
 * typec_iomfb_hpd_ready and mark typec_crtc_off before lowering HPD so
 * resume waits for IOMFB's fresh VideoInterface/HPD before powering on and
 * setting the mode, and the synthetic unplug does not drop the connector.
 */
static void dcp_s2r_t8142_dcpext_stop_rearms_hpd_ready(struct kunit *test)
{
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_setup(test, &apple_dcp_hw_t8142_dcpext);
	struct apple_dcp *dcp = ctx->dcp;

	mutex_init(&dcp->external_lock);
	mutex_init(&dcp->hpd_mutex);
	mutex_init(&dcp->iomfb.lock);
	init_completion(&dcp->typec_iomfb_hpd_ready);
	complete_all(&dcp->typec_iomfb_hpd_ready);

	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_USB;
	dcp->typec_cable_connected = true;
	dcp->dptxport[0].enabled = true;
	dcp->dptxport[0].connected = true;

	scoped_guard(mutex, &dcp->external_lock)
		KUNIT_ASSERT_EQ(test, dcp_external_stop_locked(dcp, dcp->external_generation), 0);

	KUNIT_EXPECT_EQ(test, ctx->nops, 1U);
	KUNIT_EXPECT_EQ(test, ctx->ops[0], DCP_S2R_TEST_EXT_WITHDRAW_DPTX);
	KUNIT_EXPECT_FALSE(test, ctx->withdraw_saw_hpd_done);
	KUNIT_EXPECT_TRUE(test, ctx->withdraw_saw_crtc_off);
	KUNIT_EXPECT_FALSE(test, completion_done(&dcp->typec_iomfb_hpd_ready));
	KUNIT_EXPECT_FALSE(test, dcp->dptxport[0].connected);
	KUNIT_EXPECT_TRUE(test, dcp->external_stopped);
	KUNIT_EXPECT_TRUE(test, dcp->typec_crtc_off);
}

/*
 * Retained external H17P pipes handle unplugs through dcp_external_hotplug()
 * while presentation is paused; link withdrawal must not pre-set
 * typec_crtc_off or disturb typec_iomfb_hpd_ready.
 */
static void dcp_s2r_t8140_retained_ext_stop_unchanged(struct kunit *test)
{
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_setup(test, &apple_dcp_hw_t8140_external);
	struct apple_dcp *dcp = ctx->dcp;

	mutex_init(&dcp->external_lock);
	mutex_init(&dcp->hpd_mutex);
	mutex_init(&dcp->iomfb.lock);
	init_completion(&dcp->typec_iomfb_hpd_ready);
	complete_all(&dcp->typec_iomfb_hpd_ready);

	dcp->fw_compat = DCP_FIRMWARE_H17P;
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_USB;
	dcp->typec_cable_connected = true;
	dcp->dptxport[0].enabled = true;
	dcp->dptxport[0].connected = true;

	scoped_guard(mutex, &dcp->external_lock)
		KUNIT_ASSERT_EQ(test, dcp_external_stop_locked(dcp, dcp->external_generation), 0);

	KUNIT_EXPECT_EQ(test, ctx->nops, 1U);
	KUNIT_EXPECT_EQ(test, ctx->ops[0], DCP_S2R_TEST_EXT_WITHDRAW_DPTX);
	KUNIT_EXPECT_TRUE(test, ctx->withdraw_saw_hpd_done);
	KUNIT_EXPECT_FALSE(test, ctx->withdraw_saw_crtc_off);
	KUNIT_EXPECT_TRUE(test, completion_done(&dcp->typec_iomfb_hpd_ready));
	KUNIT_EXPECT_FALSE(test, dcp->dptxport[0].connected);
	KUNIT_EXPECT_TRUE(test, dcp->external_stopped);
	KUNIT_EXPECT_TRUE(test, dcp->typec_crtc_off);
}

static int dcp_s2r_test_500(struct apple_dcp *dcp)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_PTR_EQ(test, dcp, ctx->dcp);
	ctx->a500_calls++;
	return 0;
}

/*
 * set_power_state(0)'s chain: with power_d572 the firmware's D572(0) has come by the time it
 * returns (on time, or late after a timeout), and with power_leaves_call its last call is
 * still unanswered.
 */
static int dcp_s2r_test_power(struct apple_dcp *dcp, bool on, bool named_calls, bool oob)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_PTR_EQ(test, dcp, ctx->dcp);
	KUNIT_EXPECT_FALSE(test, on);
	ctx->power_calls++;
	if (ctx->power_leaves_call)
		dcp->ch_cmd.depth = 1;
	if (ctx->power_d572)
		dcp_s2r_dart_power(dcp, 0);
	return ctx->power_ret;
}

static const struct dcp_s2r_test_ops dcp_s2r_test_short_d572 = {
	.d572_timeout_ms = 20,
};

static int dcp_s2r_test_rtkit_idle(struct apple_dcp *dcp)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_PTR_EQ(test, dcp, ctx->dcp);
	ctx->idle_calls++;
	return ctx->idle_ret;
}

static bool dcp_s2r_test_rtkit_crashed(struct apple_dcp *dcp)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_PTR_EQ(test, dcp, ctx->dcp);
	return ctx->rtkit_crashed;
}

static void dcp_s2r_test_idle_undo(struct apple_dcp *dcp)
{
	struct kunit *test;
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_current(&test);

	KUNIT_EXPECT_PTR_EQ(test, dcp, ctx->dcp);
	ctx->undo_calls++;
}

static struct dcp_s2r_test_ctx *dcp_s2r_quiesce_test_setup(struct kunit *test)
{
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_setup(test, &apple_dcp_hw_t8140);
	struct apple_dcp *dcp = ctx->dcp;

	/*
	 * dcp_s2r_quiesce() runs dcp_s2r_put_darts() on entry and error; clear
	 * the unreferenced dummy device pointers from dcp_s2r_test_setup().
	 */
	dcp->s2r_dcp_dart = NULL;
	dcp->s2r_disp_dart = NULL;
	dcp->coproc_reg = (void __iomem *)ctx->coproc_regs;
	dcp->s2r_refused_off = true;
	mutex_init(&dcp->s2r_dart_lock);
	init_completion(&dcp->s2r_dart_done);
	init_waitqueue_head(&dcp->channels_idle_wq);

	ctx->coproc_regs[APPLE_DCP_COPROC_CPU_CONTROL / sizeof(u32)] =
		APPLE_DCP_COPROC_CPU_CONTROL_RUN;
	ctx->coproc_regs[APPLE_DCP_COPROC_CPU_STATUS / sizeof(u32)] =
		APPLE_DCP_COPROC_CPU_STATUS_IDLE | APPLE_DCP_COPROC_CPU_STATUS_STOPPED;

	kunit_activate_static_stub(test, dcp_s2r_500, dcp_s2r_test_500);
	kunit_activate_static_stub(test, dcp_s2r_rtkit_idle, dcp_s2r_test_rtkit_idle);
	kunit_activate_static_stub(test, dcp_s2r_rtkit_crashed, dcp_s2r_test_rtkit_crashed);
	kunit_activate_static_stub(test, dcp_s2r_idle_undo, dcp_s2r_test_idle_undo);
	kunit_activate_static_stub(test, dcp_s2r_power, dcp_s2r_test_power);

	return ctx;
}

/* A sleep that sends set_power_state(0): the display on, the firmware not crashed. */
static struct dcp_s2r_test_ctx *dcp_s2r_quiesce_power_setup(struct kunit *test, int power_ret,
							    bool d572)
{
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_quiesce_test_setup(test);

	ctx->dcp->s2r_refused_off = false;
	ctx->dcp->s2r_test_ops = &dcp_s2r_test_short_d572;
	ctx->power_ret = power_ret;
	ctx->power_d572 = d572;
	ctx->idle_ret = 0;
	ctx->rtkit_crashed = false;
	return ctx;
}

/*
 * A refused RTKit idle must not send a second apple_rtkit_idle_with() while AP
 * power may already be idle: fail straight into the undo path and leave the
 * running firmware marked s2r_refused_off.
 */
static void dcp_s2r_quiesce_refused_idle_no_retry(struct kunit *test)
{
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_quiesce_test_setup(test);
	u32 status = 0;

	ctx->idle_ret = -ETIME;
	ctx->rtkit_crashed = false;

	KUNIT_EXPECT_EQ(test, dcp_s2r_quiesce(ctx->dcp, &status), -ETIME);
	KUNIT_EXPECT_EQ(test, ctx->idle_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->undo_calls, 1U);
	KUNIT_EXPECT_TRUE(test, ctx->dcp->s2r_refused_off);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(ctx->dcp->crashed));
}

/*
 * If RTKit reports a crash during the idle attempt, do not send AP on or leave
 * s2r_refused_off pretending the firmware is still running.
 */
static void dcp_s2r_quiesce_crashed_idle_skips_undo(struct kunit *test)
{
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_quiesce_test_setup(test);
	u32 status = 0;

	ctx->idle_ret = -ETIME;
	ctx->rtkit_crashed = true;
	ctx->dcp->s2r_refused_off = true;

	KUNIT_EXPECT_EQ(test, dcp_s2r_quiesce(ctx->dcp, &status), -ETIME);
	KUNIT_EXPECT_EQ(test, ctx->idle_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->undo_calls, 0U);
	KUNIT_EXPECT_FALSE(test, ctx->dcp->s2r_refused_off);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(ctx->dcp->crashed));
}

/*
 * set_power_state(0) answered after its time, its D572 come: the display is off as on
 * time, and the stop goes on to A500 and idle with the firmware not marked crashed.
 */
static void dcp_s2r_quiesce_late_power_off_continues(struct kunit *test)
{
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_quiesce_power_setup(test, -ETIMEDOUT, true);
	u32 status = 0;

	KUNIT_EXPECT_EQ(test, dcp_s2r_quiesce(ctx->dcp, &status), 0);
	KUNIT_EXPECT_EQ(test, ctx->power_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->a500_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->idle_calls, 1U);
	KUNIT_EXPECT_FALSE(test, ctx->dcp->s2r_refused_off);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(ctx->dcp->crashed));
}

/* Late and no D572 either: the display isn't known to be off, as before. */
static void dcp_s2r_quiesce_late_power_off_no_d572(struct kunit *test)
{
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_quiesce_power_setup(test, -ETIMEDOUT, false);
	u32 status = 0;

	KUNIT_EXPECT_EQ(test, dcp_s2r_quiesce(ctx->dcp, &status), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->a500_calls, 0U);
	KUNIT_EXPECT_FALSE(test, ctx->dcp->s2r_refused_off);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(ctx->dcp->crashed));
}

/* A firmware that crashed gets no wait. */
static void dcp_s2r_quiesce_power_off_crashed_no_wait(struct kunit *test)
{
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_quiesce_power_setup(test, -ETIMEDOUT, true);
	u32 status = 0;

	ctx->rtkit_crashed = true;
	KUNIT_EXPECT_EQ(test, dcp_s2r_quiesce(ctx->dcp, &status), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->a500_calls, 0U);
	KUNIT_EXPECT_FALSE(test, ctx->dcp->s2r_refused_off);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(ctx->dcp->crashed));
}

/*
 * D572 come but set_power_state(0) still unanswered: no A500 on the busy channel. Refused
 * with the display off and the firmware left running, so the next sleep needs no second
 * power-off.
 */
static void dcp_s2r_quiesce_late_power_off_call_pending(struct kunit *test)
{
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_quiesce_power_setup(test, -ETIMEDOUT, true);
	u32 status = 0;

	ctx->power_leaves_call = true;
	KUNIT_EXPECT_EQ(test, dcp_s2r_quiesce(ctx->dcp, &status), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->a500_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->undo_calls, 0U);
	KUNIT_EXPECT_TRUE(test, ctx->dcp->s2r_refused_off);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(ctx->dcp->crashed));
}

/* On time, as before: one wait, no late path. */
static void dcp_s2r_quiesce_power_off_on_time(struct kunit *test)
{
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_quiesce_power_setup(test, 0, true);
	u32 status = 0;

	KUNIT_EXPECT_EQ(test, dcp_s2r_quiesce(ctx->dcp, &status), 0);
	KUNIT_EXPECT_EQ(test, ctx->a500_calls, 1U);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(ctx->dcp->crashed));
}

static void dcp_s2r_quiesce_idle_success(struct kunit *test)
{
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_quiesce_test_setup(test);
	u32 status = 0;

	ctx->idle_ret = 0;
	ctx->rtkit_crashed = false;

	KUNIT_EXPECT_EQ(test, dcp_s2r_quiesce(ctx->dcp, &status), 0);
	KUNIT_EXPECT_EQ(test, ctx->idle_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->undo_calls, 0U);
	KUNIT_EXPECT_FALSE(test, ctx->dcp->s2r_refused_off);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(ctx->dcp->crashed));
	KUNIT_EXPECT_EQ(test, status,
			(u32)(APPLE_DCP_COPROC_CPU_STATUS_IDLE |
			      APPLE_DCP_COPROC_CPU_STATUS_STOPPED));
}

static bool dcp_s2r_test_sleep_tested_false(const char *compat)
{
	struct kunit *test = kunit_get_current_test();

	KUNIT_EXPECT_STREQ(test, compat, "apple,t6020-sleep");
	return false;
}

static bool dcp_s2r_test_sleep_tested_true(const char *compat)
{
	struct kunit *test = kunit_get_current_test();

	KUNIT_EXPECT_STREQ(test, compat, "apple,t6020-sleep");
	return true;
}

/* Check the board gate after selecting the external processor's layout. */
static void dcp_s2r_t6020_gated_by_sleep_tested(struct kunit *test)
{
	struct property power = { .name = "apple,display-power" };
	struct device_node node = {
		.name = "dcpext",
		.full_name = "dcpext",
		.properties = &power,
	};
	struct device dev = { .init_name = "dcp-s2r-t6020-gate-test", .of_node = &node };
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dcp->dev = &dev;
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	dcp->v27_methods = iomfb_v27_methods("27.2.0");
	KUNIT_ASSERT_NOT_NULL(test, dcp->v27_methods);
	dcp->index = 1;
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_USB;

	kunit_activate_static_stub(test, dcp_s2r_sleep_tested, dcp_s2r_test_sleep_tested_false);
	dcp->hw = apple_dcp_hw_t6020;
	dcp_s2r_gate_static_layout(dcp);
	KUNIT_EXPECT_FALSE(test, dcp->hw.s2r);
	dcp->hw = apple_dcp_hw_t6020_dcpext;
	dcp_s2r_t6020_ext_init(dcp);
	dcp_s2r_gate_static_layout(dcp);
	KUNIT_EXPECT_FALSE(test, dcp_s2r_ext_capable(dcp));
	KUNIT_EXPECT_FALSE(test, dcp_ext_idle_capable(dcp));

	/* The board gate does not apply to T8142. */
	dcp->hw = apple_dcp_hw_t8142;
	dcp_s2r_gate_static_layout(dcp);
	KUNIT_EXPECT_TRUE(test, dcp->hw.s2r);
	dcp->hw = apple_dcp_hw_t8142_dcpext;
	dcp_s2r_gate_static_layout(dcp);
	KUNIT_EXPECT_TRUE(test, dcp_s2r_ext_capable(dcp));

	kunit_activate_static_stub(test, dcp_s2r_sleep_tested, dcp_s2r_test_sleep_tested_true);
	dcp->hw = apple_dcp_hw_t6020;
	dcp_s2r_gate_static_layout(dcp);
	KUNIT_EXPECT_TRUE(test, dcp->hw.s2r);
	dcp->hw = apple_dcp_hw_t6020_dcpext;
	dcp_s2r_t6020_ext_init(dcp);
	dcp_s2r_gate_static_layout(dcp);
	KUNIT_EXPECT_TRUE(test, dcp_s2r_ext_capable(dcp));
	KUNIT_EXPECT_TRUE(test, dcp_ext_idle_capable(dcp));

	/* Keep 13.5 restart available without enabling the firmware-27 stop. */
	dcp->fw_compat = DCP_FIRMWARE_V_13_5;
	dcp->hw = apple_dcp_hw_t6020;
	dcp_s2r_gate_static_layout(dcp);
	KUNIT_EXPECT_FALSE(test, dcp->hw.s2r);
	KUNIT_EXPECT_PTR_EQ(test, dcp_s2r_13_5_layout(dcp), &dcp_s2r_t6020);

	dcp->fw_compat = DCP_FIRMWARE_H17P;
	dcp->hw = apple_dcp_hw_t8142;
	dcp_s2r_gate_static_layout(dcp);
	KUNIT_EXPECT_FALSE(test, dcp->hw.s2r);
	dcp->hw = apple_dcp_hw_t8142_dcpext;
	dcp_s2r_gate_static_layout(dcp);
	KUNIT_EXPECT_TRUE(test, dcp_s2r_ext_capable(dcp));
}

/* A phandle into the wrong PMGR must not arm a stop it cannot restart. */
static void dcp_s2r_south_pmgr_layout(struct kunit *test)
{
	static const struct {
		const char *node;
		u32 index;
		enum dcp_firmware_version fw;
		u32 cpu, fe, sys;
		bool ext_idle;
	} cases[] = {
		{ "dcp2", 3, DCP_FIRMWARE_V_13_5, 0x1e8, 0x1e0, 0x1d0 },
		{ "dcp3", 4, DCP_FIRMWARE_V_13_5, 0x238, 0x230, 0x220 },
		{ "dcp-wrong-bank", 3, DCP_FIRMWARE_V_13_5 },
		{ "dcp2", 5, DCP_FIRMWARE_V_13_5 },
		{ "dcp-wrong-bank", 3, DCP_FIRMWARE_V_27_0 },
		{ "dcp2", 3, DCP_FIRMWARE_V_27_0, 0x1e8, 0x1e0, 0x1d0, .ext_idle = true },
		{ "dcp3", 4, DCP_FIRMWARE_V_27_0, 0x238, 0x230, 0x220, .ext_idle = true },
		{ "dcp-base", 1, DCP_FIRMWARE_V_27_0, .ext_idle = true },
		{ "dcp-base", 2, DCP_FIRMWARE_V_27_0, .ext_idle = true },
	};
	struct device_node *root;
	struct device dev = { .init_name = "dcp-south-pmgr-test" };
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	u32 na, ns;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dcp->dev = &dev;
	/* The fixture has the same root cell sizes as the Apple trees and QEMU virt. */
	if (of_property_read_u32(of_root, "#address-cells", &na) || na != 2 ||
	    of_property_read_u32(of_root, "#size-cells", &ns) || ns != 2)
		kunit_skip(test, "fixture requires a 64-bit root address and size");
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_USB;
	dcp->v27_methods = iomfb_v27_methods("27.2.0");
	KUNIT_ASSERT_NOT_NULL(test, dcp->v27_methods);
	KUNIT_ASSERT_EQ(test, of_overlay_apply_kunit(test, dcp_south_pmgr_test), 0);
	root = of_find_node_by_path("/dcp-south-pmgr-test");
	KUNIT_ASSERT_NOT_NULL(test, root);
	of_node_put_kunit(test, root);

	kunit_activate_static_stub(test, dcp_s2r_sleep_tested, dcp_s2r_test_sleep_tested_true);
	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		const struct dcp_s2r_layout *l;

		dev.of_node = of_get_child_by_name(root, cases[i].node);
		KUNIT_ASSERT_NOT_NULL(test, dev.of_node);
		of_node_put_kunit(test, dev.of_node);
		dcp->hw = apple_dcp_hw_t6020_dcpext;
		dcp->fw_compat = cases[i].fw;
		dcp->index = cases[i].index;
		dcp_s2r_t6020_ext_init(dcp);
		dcp_s2r_gate_static_layout(dcp);
		dcp_s2r_check_dt(dcp);
		l = dcp_s2r_13_5_layout(dcp);
		if (cases[i].fw == DCP_FIRMWARE_V_13_5 && cases[i].cpu) {
			KUNIT_ASSERT_NOT_NULL(test, l);
			KUNIT_EXPECT_EQ(test, l->disp_cpu, cases[i].cpu);
			KUNIT_EXPECT_EQ(test, l->disp_fe, cases[i].fe);
			KUNIT_EXPECT_EQ(test, l->disp_sys, cases[i].sys);
		} else {
			KUNIT_EXPECT_NULL(test, l);
		}
		if (cases[i].fw == DCP_FIRMWARE_V_27_0 && cases[i].cpu) {
			const struct dcp_s2r_layout *s2r = dcp_s2r_layout(dcp);

			KUNIT_ASSERT_NOT_NULL(test, s2r);
			KUNIT_EXPECT_EQ(test, s2r->disp_cpu, cases[i].cpu);
			KUNIT_EXPECT_EQ(test, s2r->disp_fe, cases[i].fe);
			KUNIT_EXPECT_EQ(test, s2r->disp_sys, cases[i].sys);
			KUNIT_EXPECT_EQ(test, s2r->dcp_streams, (u32)BIT(5));
			KUNIT_EXPECT_EQ(test, s2r->disp_streams, (u32)(BIT(0) | BIT(4)));
		}
		KUNIT_EXPECT_EQ(test, dcp_s2r_ext_capable(dcp), cases[i].ext_idle);
		KUNIT_EXPECT_EQ(test, dcp_ext_idle_capable(dcp), cases[i].ext_idle);
	}

	/* Untested T602x boards keep DISPEXT2/3 firmware-27 S2R gated off. */
	kunit_activate_static_stub(test, dcp_s2r_sleep_tested, dcp_s2r_test_sleep_tested_false);
	dev.of_node = of_get_child_by_name(root, "dcp2");
	KUNIT_ASSERT_NOT_NULL(test, dev.of_node);
	of_node_put_kunit(test, dev.of_node);
	dcp->hw = apple_dcp_hw_t6020_dcpext;
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	dcp->index = 3;
	dcp_s2r_t6020_ext_init(dcp);
	dcp_s2r_gate_static_layout(dcp);
	dcp_s2r_check_dt(dcp);
	KUNIT_EXPECT_FALSE(test, dcp_s2r_ext_capable(dcp));
	KUNIT_EXPECT_FALSE(test, dcp_ext_idle_capable(dcp));
}

/* T8103 13.5 layout and external-processor selection. */
static void dcp_s2r_t8103_13_5_layout(struct kunit *test)
{
	struct device_node node = { .name = "dcp", .full_name = "dcp" };
	struct device dev = { .init_name = "dcp-t8103-13-5-test", .of_node = &node };
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	const struct dcp_s2r_layout *l;

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dcp->dev = &dev;

	dcp->hw = apple_dcp_hw_t8103;
	dcp->fw_compat = DCP_FIRMWARE_V_13_5;
	l = dcp_s2r_13_5_layout(dcp);
	KUNIT_ASSERT_PTR_EQ(test, l, &dcp_s2r_t8103);
	KUNIT_EXPECT_EQ(test, l->disp_cpu, 0x10018U);
	KUNIT_EXPECT_EQ(test, l->disp_fe, 0x360U);
	KUNIT_EXPECT_EQ(test, l->disp_sys, 0U);
	KUNIT_EXPECT_FALSE(test, dcp_s2r_13_5_is_ext(dcp));

	/* Missing apple,display-power clears hw.s2r and disables 13.5 S2R. */
	dcp->hw.s2r = false;
	KUNIT_EXPECT_NULL(test, dcp_s2r_13_5_layout(dcp));

	/* Firmware 27 does not take the 13.5 path. */
	dcp->hw = apple_dcp_hw_t8103;
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	KUNIT_EXPECT_NULL(test, dcp_s2r_13_5_layout(dcp));

	/* T8103 DCPEXT sets s2r_ext (not external_processor). */
	dcp->hw = apple_dcp_hw_t8103_dcpext;
	dcp->fw_compat = DCP_FIRMWARE_V_13_5;
	l = dcp_s2r_13_5_layout(dcp);
	KUNIT_ASSERT_PTR_EQ(test, l, &dcp_s2r_t8103_ext);
	KUNIT_EXPECT_EQ(test, l->disp_cpu, 0x378U);
	KUNIT_EXPECT_EQ(test, l->disp_fe, 0x368U);
	KUNIT_EXPECT_EQ(test, l->disp_sys, 0U);
	KUNIT_EXPECT_TRUE(test, dcp_s2r_13_5_is_ext(dcp));

	dcp->hw.s2r_ext = false;
	KUNIT_EXPECT_NULL(test, dcp_s2r_13_5_layout(dcp));
}

/* T8112 13.5 layout and external-processor selection. */
static void dcp_s2r_t8112_13_5_layout(struct kunit *test)
{
	struct device_node node = { .name = "dcp", .full_name = "dcp" };
	struct device dev = { .init_name = "dcp-t8112-13-5-test", .of_node = &node };
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	const struct dcp_s2r_layout *l;

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dcp->dev = &dev;

	dcp->hw = apple_dcp_hw_t8112;
	dcp->fw_compat = DCP_FIRMWARE_V_13_5;
	l = dcp_s2r_13_5_layout(dcp);
	KUNIT_ASSERT_PTR_EQ(test, l, &dcp_s2r_t8112);
	KUNIT_EXPECT_EQ(test, l->disp_cpu, 0x10000U);
	KUNIT_EXPECT_EQ(test, l->disp_fe, 0x378U);
	KUNIT_EXPECT_EQ(test, l->disp_sys, 0x370U);
	KUNIT_EXPECT_FALSE(test, dcp_s2r_13_5_is_ext(dcp));

	/* Primary DCP driving HDMI-A (e.g. J473) routes through the external 13.5 path. */
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_HDMIA;
	KUNIT_EXPECT_TRUE(test, dcp_s2r_13_5_is_ext(dcp));
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_Unknown;

	/* Missing apple,display-power clears hw.s2r and disables 13.5 S2R. */
	dcp->hw.s2r = false;
	KUNIT_EXPECT_NULL(test, dcp_s2r_13_5_layout(dcp));

	/* Firmware 27 does not take the 13.5 path. */
	dcp->hw = apple_dcp_hw_t8112;
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	KUNIT_EXPECT_NULL(test, dcp_s2r_13_5_layout(dcp));

	/* T8112 DCPEXT sets s2r_ext (not external_processor). */
	dcp->hw = apple_dcp_hw_t8112_dcpext;
	dcp->fw_compat = DCP_FIRMWARE_V_13_5;
	l = dcp_s2r_13_5_layout(dcp);
	KUNIT_ASSERT_PTR_EQ(test, l, &dcp_s2r_t8112_ext);
	KUNIT_EXPECT_EQ(test, l->disp_cpu, 0x3c8U);
	KUNIT_EXPECT_EQ(test, l->disp_fe, 0x388U);
	KUNIT_EXPECT_EQ(test, l->disp_sys, 0x380U);
	KUNIT_EXPECT_TRUE(test, dcp_s2r_13_5_is_ext(dcp));

	dcp->hw.s2r_ext = false;
	KUNIT_EXPECT_NULL(test, dcp_s2r_13_5_layout(dcp));
}

/*
 * T8103 13.5 resume must power-cycle domains on a refused sleep (!real), skip
 * domains_off on a real sleep, restore both T8020 DARTs before starting RTKit,
 * and run the M1 retaining-context RTKit wake handshake.
 */
static void dcp_s2r_t8103_13_5_resume_order(struct kunit *test)
{
	static const struct apple_dcp_hw_data *const hws[] = {
		&apple_dcp_hw_t8103,
		&apple_dcp_hw_t8103_dcpext,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(hws); i++) {
		static const bool seq[] = { false, true, false, true };
		struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_setup(test, hws[i]);
		struct apple_dcp *dcp = ctx->dcp;
		const struct dcp_s2r_layout *l = hws[i]->s2r_layout;
		unsigned int s;

		dcp->fw_compat = DCP_FIRMWARE_V_13_5;
		dcp->coproc_reg = (void __iomem *)ctx->coproc_regs;
		kunit_activate_static_stub(test, dcp_s2r_domains_off,
					   dcp_s2r_test_domains_off);
		kunit_activate_static_stub(test, dcp_s2r_13_5_t8103_rtkit_wake,
					   dcp_s2r_test_t8103_13_5_rtkit_wake);
		kunit_activate_static_stub(test, dcp_s2r_put_darts,
					   dcp_s2r_test_put_darts);

		/*
		 * Walk boot -> refused -> real -> refused -> real and confirm
		 * s2r_domains_up is always cleared before domains_on() and set
		 * afterwards, with domains_off() called only on refused sleeps.
		 */
		for (s = 0; s < ARRAY_SIZE(seq); s++) {
			bool real = seq[s];
			unsigned int idx = 0;

			ctx->nops = 0;
			ctx->put_darts_calls = 0;
			ctx->domains_on_saw_up = true;
			dcp->s2r_dcp_dart = &ctx->dcp_dart;
			dcp->s2r_disp_dart = &ctx->disp_dart;

			KUNIT_ASSERT_TRUE(test, dcp_s2r_13_5_t8103_resume(dcp, real));
			KUNIT_EXPECT_FALSE(test, ctx->domains_on_saw_up);
			KUNIT_EXPECT_TRUE(test, dcp->s2r_domains_up);
			KUNIT_EXPECT_EQ(test, ctx->nops, real ? 4U : 5U);
			if (!real)
				KUNIT_EXPECT_EQ(test, ctx->ops[idx++], DCP_S2R_TEST_DOMAINS_OFF);
			KUNIT_EXPECT_EQ(test, ctx->ops[idx++], DCP_S2R_TEST_DOMAINS_ON);
			KUNIT_EXPECT_EQ(test, ctx->ops[idx++], DCP_S2R_TEST_DCP_STREAMS_ON);
			KUNIT_EXPECT_EQ(test, ctx->ops[idx++], DCP_S2R_TEST_DISP_STREAMS_ON);
			KUNIT_EXPECT_EQ(test, ctx->ops[idx++], DCP_S2R_TEST_T8103_13_5_RTKIT_WAKE);
			KUNIT_EXPECT_EQ(test, ctx->dcp_streams, l->dcp_streams);
			KUNIT_EXPECT_EQ(test, ctx->disp_streams, l->disp_streams);
			KUNIT_EXPECT_EQ(test, ctx->put_darts_calls, 1U);
			KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->crashed));
			KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->sleep_cold_stopped));
		}
	}
}

/* Failed T8020 DART restore must abort before waking RTKit and mark the DCP stopped. */
static void dcp_s2r_t8103_13_5_resume_dart_fail(struct kunit *test)
{
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_setup(test, &apple_dcp_hw_t8103);
	struct apple_dcp *dcp = ctx->dcp;

	dcp->fw_compat = DCP_FIRMWARE_V_13_5;
	dcp->coproc_reg = (void __iomem *)ctx->coproc_regs;
	ctx->streams_ret = -EIO;
	kunit_activate_static_stub(test, dcp_s2r_domains_off, dcp_s2r_test_domains_off);
	kunit_activate_static_stub(test, dcp_s2r_13_5_t8103_rtkit_wake,
				   dcp_s2r_test_t8103_13_5_rtkit_wake);
	kunit_activate_static_stub(test, dcp_s2r_put_darts, dcp_s2r_test_put_darts);

	KUNIT_EXPECT_FALSE(test, dcp_s2r_13_5_t8103_resume(dcp, true));
	KUNIT_EXPECT_EQ(test, ctx->nops, 2U);
	KUNIT_EXPECT_EQ(test, ctx->ops[0], DCP_S2R_TEST_DOMAINS_ON);
	KUNIT_EXPECT_EQ(test, ctx->ops[1], DCP_S2R_TEST_DCP_STREAMS_ON);
	KUNIT_EXPECT_EQ(test, ctx->put_darts_calls, 1U);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp->crashed));
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp->sleep_cold_stopped));
}

/*
 * Missing DCP DART on T8103 13.5 suspend must refuse the sleep before
 * touching links, pipe_off/A500, or RTKit, and release any partial DART ref.
 */
static void dcp_s2r_t8103_13_5_suspend_missing_dcp_dart(struct kunit *test)
{
	static const struct apple_dcp_hw_data *const hws[] = {
		&apple_dcp_hw_t8103,
		&apple_dcp_hw_t8103_dcpext,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(hws); i++) {
		struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_setup(test, hws[i]);
		struct apple_dcp *dcp = ctx->dcp;

		dcp->fw_compat = DCP_FIRMWARE_V_13_5;
		dcp->coproc_reg = (void __iomem *)ctx->coproc_regs;
		dcp->pipe_off = false;
		ctx->coproc_regs[APPLE_DCP_COPROC_CPU_CONTROL / sizeof(u32)] =
			APPLE_DCP_COPROC_CPU_CONTROL_RUN;
		ctx->find_darts_missing_dcp = true;

		kunit_activate_static_stub(test, dcp_s2r_13_5_wanted,
					   dcp_s2r_test_13_5_wanted);
		kunit_activate_static_stub(test, dcp_s2r_find_darts,
					   dcp_s2r_test_find_darts);
		kunit_activate_static_stub(test, dcp_s2r_put_darts,
					   dcp_s2r_test_put_darts);
		kunit_activate_static_stub(test, dcp_s2r_13_5_a500,
					   dcp_s2r_test_13_5_a500);

		KUNIT_EXPECT_EQ(test, dcp_s2r_13_5_suspend(dcp), -ENODEV);
		KUNIT_EXPECT_FALSE(test, dcp->s2r_13_5_stopped);
		KUNIT_EXPECT_EQ(test, ctx->a500_calls, 0U);
		KUNIT_EXPECT_EQ(test, ctx->put_darts_calls, 1U);
		KUNIT_EXPECT_NULL(test, dcp->s2r_dcp_dart);
		KUNIT_EXPECT_NULL(test, dcp->s2r_disp_dart);
		KUNIT_EXPECT_EQ(test,
				ctx->coproc_regs[APPLE_DCP_COPROC_CPU_CONTROL / sizeof(u32)],
				(u32)APPLE_DCP_COPROC_CPU_CONTROL_RUN);
	}
}

/*
 * Missing DCP DART on T8103 13.5 resume must fail closed without starting
 * RTKit, release any partial DART ref, and mark the DCP crashed/stopped.
 */
static void dcp_s2r_t8103_13_5_resume_missing_dcp_dart(struct kunit *test)
{
	static const struct apple_dcp_hw_data *const hws[] = {
		&apple_dcp_hw_t8103,
		&apple_dcp_hw_t8103_dcpext,
	};
	static const bool modes[] = { false, true };
	unsigned int i, m;

	for (i = 0; i < ARRAY_SIZE(hws); i++) {
		for (m = 0; m < ARRAY_SIZE(modes); m++) {
			struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_setup(test, hws[i]);
			struct apple_dcp *dcp = ctx->dcp;

			dcp->fw_compat = DCP_FIRMWARE_V_13_5;
			dcp->coproc_reg = (void __iomem *)ctx->coproc_regs;
			dcp->s2r_dcp_dart = NULL;
			dcp->s2r_disp_dart = &ctx->disp_dart;

			kunit_activate_static_stub(test, dcp_s2r_domains_off,
						   dcp_s2r_test_domains_off);
			kunit_activate_static_stub(test, dcp_s2r_13_5_t8103_rtkit_wake,
						   dcp_s2r_test_t8103_13_5_rtkit_wake);
			kunit_activate_static_stub(test, dcp_s2r_put_darts,
						   dcp_s2r_test_put_darts);

			KUNIT_EXPECT_FALSE(test, dcp_s2r_13_5_t8103_resume(dcp, modes[m]));
			KUNIT_EXPECT_EQ(test, ctx->nops, 0U);
			KUNIT_EXPECT_EQ(test, ctx->put_darts_calls, 1U);
			KUNIT_EXPECT_NULL(test, dcp->s2r_dcp_dart);
			KUNIT_EXPECT_NULL(test, dcp->s2r_disp_dart);
			KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp->crashed));
			KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp->sleep_cold_stopped));
		}
	}
}

static void dcp_s2r_test_unused_work(struct work_struct *work)
{
}

/*
 * dcp_platform_remove() must unregister s2r_pm_nb (and hib_nb + cancel
 * hib_restore_work) before tearing down works or device state, and the
 * subsequent devres unwind must be an idempotent no-op.
 */
static void dcp_s2r_remove_unregisters_pm_notifiers(struct kunit *test)
{
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_setup(test, &apple_dcp_hw_t8142);
	struct apple_dcp *dcp = ctx->dcp;
	struct platform_device pdev = {};

	pdev.dev = ctx->dev;
	platform_set_drvdata(&pdev, dcp);
	dcp->dev = &pdev.dev;

	/* An external DCP without a session only needs its two works disabled. */
	dcp->external = true;
	INIT_DELAYED_WORK(&dcp->typec_reconnect_wq, dcp_s2r_test_unused_work);
	INIT_WORK(&dcp->external_work, dcp_s2r_test_unused_work);

	INIT_WORK(&dcp->s2r_prewarm_work, dcp_s2r_prewarm_work);
	INIT_WORK(&dcp->ext_link_work, dcp_ext_link_work);
	INIT_DELAYED_WORK(&dcp->ext_plug_wq, dcp_ext_plug_work);
	INIT_DELAYED_WORK(&dcp->s2r_prewarm_off_wq, dcp_s2r_prewarm_off_work);
	INIT_DELAYED_WORK(&dcp->dpms_ext_wq, dcp_dpms_ext_work);

	dcp->s2r_pm_nb.notifier_call = dcp_s2r_pm_notify;
	KUNIT_ASSERT_EQ(test, register_pm_notifier(&dcp->s2r_pm_nb), 0);
	dcp->s2r_pm_nb_registered = true;

#ifdef CONFIG_HIBERNATION
	int starting_before = atomic_read(&dcp_hib_ext_starting);
	int idle_before = atomic_read(&dcp_hib_ext_idle);

	INIT_WORK(&dcp->hib_restore_work, dcp_hib_restore_work);
	dcp->hib_nb.notifier_call = dcp_hib_pm_notify;
	dcp->hib_nb.priority = -5;
	KUNIT_ASSERT_EQ(test, register_pm_notifier(&dcp->hib_nb), 0);
	dcp->hib_nb_registered = true;
	dcp->hib_ext_start_pending = true;
	atomic_inc(&dcp_hib_ext_starting);
	dcp->hib_ext_idle_pending = true;
	atomic_inc(&dcp_hib_ext_idle);
#endif

	dcp_platform_remove(&pdev);

	KUNIT_EXPECT_FALSE(test, dcp->s2r_pm_nb_registered);
	KUNIT_EXPECT_EQ(test, unregister_pm_notifier(&dcp->s2r_pm_nb), -ENOENT);
	/* Idempotent repeat (as devm unwind runs after .remove()). */
	dcp_s2r_pm_unregister(dcp);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_pm_nb_registered);

#ifdef CONFIG_HIBERNATION
	KUNIT_EXPECT_FALSE(test, dcp->hib_nb_registered);
	KUNIT_EXPECT_FALSE(test, dcp->hib_ext_start_pending);
	KUNIT_EXPECT_FALSE(test, dcp->hib_ext_idle_pending);
	KUNIT_EXPECT_EQ(test, atomic_read(&dcp_hib_ext_starting), starting_before);
	KUNIT_EXPECT_EQ(test, atomic_read(&dcp_hib_ext_idle), idle_before);
	KUNIT_EXPECT_EQ(test, unregister_pm_notifier(&dcp->hib_nb), -ENOENT);
	/* Idempotent repeat must not double-decrement barriers or unregister twice. */
	dcp_hib_release(dcp);
	KUNIT_EXPECT_FALSE(test, dcp->hib_nb_registered);
	KUNIT_EXPECT_EQ(test, atomic_read(&dcp_hib_ext_starting), starting_before);
	KUNIT_EXPECT_EQ(test, atomic_read(&dcp_hib_ext_idle), idle_before);
#endif
}

/*
 * T6000's external DCPs lose their power in a deep sleep as the internal one does: both
 * are stopped for it (hw.sleep_13_5), and only the external one, which has no panel,
 * gives its DPTX link back first.
 */
static void dcp_s2r_t6000_dcpext_sleep_13_5(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dcp->fw_compat = DCP_FIRMWARE_V_13_5;

	dcp->hw = apple_dcp_hw_t6000_dcpext;
	KUNIT_EXPECT_TRUE(test, dcp->hw.sleep_13_5);
	KUNIT_EXPECT_TRUE(test, dcp->hw.sleep_dp2hdmi_off);
	/* Not the 13.5 restart path, which has no T6000 layout. */
	KUNIT_EXPECT_NULL(test, dcp_s2r_13_5_layout(dcp));
	KUNIT_EXPECT_TRUE(test, dcp_sleep_13_5_ext(dcp));
	/* A refused sleep power-cycles it and starts it with an IOP init, as the panel's. */
	KUNIT_EXPECT_TRUE(test, dcp_sleep_13_5_cold(dcp));

	dcp->hw = apple_dcp_hw_t6000;
	dcp->panel.width_mm = 302;
	KUNIT_EXPECT_TRUE(test, dcp->hw.sleep_13_5);
	KUNIT_EXPECT_FALSE(test, dcp_sleep_13_5_ext(dcp));
	KUNIT_EXPECT_TRUE(test, dcp_sleep_13_5_cold(dcp));
}

/* T6000 firmware-27 layout selection and indexed external layouts. */
static void dcp_s2r_t6000_layout(struct kunit *test)
{
	struct device_node node = { .name = "dcp", .full_name = "dcp" };
	struct device dev = { .init_name = "dcp-t6000-s2r-test", .of_node = &node };
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	const struct dcp_s2r_layout *l;
	static const struct {
		u32 index;
		u32 cpu;
		u32 fe;
	} ext_cases[] = {
		{ 1, 0x280, 0x258 },
		{ 2, 0x2a8, 0x260 },
		{ 3, 0x1e8, 0x1d0 },
		{ 4, 0x228, 0x210 },
	};
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dcp->dev = &dev;

	/* Internal T6000 DCP: 27.2 uses dcp_s2r_t6000; 13.5 stays on sleep_13_5. */
	dcp->hw = apple_dcp_hw_t6000;
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	dcp->v27_methods = iomfb_v27_methods("27.2.0");
	l = dcp_s2r_layout(dcp);
	KUNIT_ASSERT_PTR_EQ(test, l, &dcp_s2r_t6000);
	KUNIT_EXPECT_EQ(test, l->disp_cpu, 0x350U);
	KUNIT_EXPECT_EQ(test, l->disp_fe, 0x328U);
	KUNIT_EXPECT_EQ(test, l->disp_sys, 0U);
	KUNIT_EXPECT_EQ(test, l->dcp_streams, (u32)BIT(0));
	KUNIT_EXPECT_EQ(test, l->disp_streams, (u32)(BIT(0) | BIT(4)));
	KUNIT_EXPECT_TRUE(test, dcp_s2r_capable(dcp));

	dcp->fw_compat = DCP_FIRMWARE_V_13_5;
	KUNIT_EXPECT_FALSE(test, dcp_s2r_capable(dcp));
	KUNIT_EXPECT_NULL(test, dcp_s2r_13_5_layout(dcp));

	/* External T6000 DCPs index dcp_s2r_t6000_ext[0..3], not T8142's table. */
	dcp->hw = apple_dcp_hw_t6000_dcpext;
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	for (i = 0; i < ARRAY_SIZE(ext_cases); i++) {
		dcp->index = ext_cases[i].index;
		l = dcp_s2r_layout(dcp);
		KUNIT_ASSERT_PTR_EQ(test, l, &dcp_s2r_t6000_ext[i]);
		KUNIT_EXPECT_EQ(test, l->disp_cpu, ext_cases[i].cpu);
		KUNIT_EXPECT_EQ(test, l->disp_fe, ext_cases[i].fe);
		KUNIT_EXPECT_EQ(test, l->disp_sys, 0U);
		KUNIT_EXPECT_EQ(test, l->dcp_streams, (u32)BIT(0));
		KUNIT_EXPECT_EQ(test, l->disp_streams, (u32)(BIT(0) | BIT(4)));
	}

	/* T8142 external indexed layouts keep resolving dcp_s2r_t8142_ext[0..1]. */
	dcp->hw = apple_dcp_hw_t8142_dcpext;
	dcp->index = 1;
	KUNIT_EXPECT_PTR_EQ(test, dcp_s2r_layout(dcp), &dcp_s2r_t8142_ext[0]);
	dcp->index = 2;
	KUNIT_EXPECT_PTR_EQ(test, dcp_s2r_layout(dcp), &dcp_s2r_t8142_ext[1]);
}

/*
 * An internal DCP whose firmware took the pipe down at start-up (broken or
 * absent panel) must skip set_power_state(0)/D572 during quiesce and skip
 * set_power_state(1)/D572 after warm restart on resume.
 */
static void dcp_s2r_pipe_off_since_start(struct kunit *test)
{
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_quiesce_test_setup(test);
	struct apple_dcp *dcp = ctx->dcp;
	static const struct dcp_s2r_test_ops wake_ops = {
		.d572_timeout_ms = 20,
	};
	u32 status = 0;

	dcp->s2r_refused_off = false;
	dcp->hw = apple_dcp_hw_t6000;
	dcp->active = false;
	dcp_s2r_dart_power(dcp, 0);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp->pipe_off));
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp->pipe_off_since_start));

	ctx->idle_ret = 0;
	KUNIT_EXPECT_EQ(test, dcp_s2r_quiesce(dcp, &status), 0);
	KUNIT_EXPECT_EQ(test, ctx->power_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->a500_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->idle_calls, 1U);

	dcp->s2r_test_ops = &wake_ops;
	KUNIT_EXPECT_EQ(test, dcp_s2r_display_on(dcp), 0);
	KUNIT_EXPECT_EQ(test, ctx->power_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->nops, 1U);
	KUNIT_EXPECT_EQ(test, ctx->ops[0], DCP_S2R_TEST_DOMAINS_ON);
}

#ifdef CONFIG_HIBERNATION
struct dcp_hib_restore_test_work {
	struct apple_dcp dcp;
	atomic_t ran;
};

static void dcp_hib_restore_test_work_fn(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(work, struct apple_dcp,
					     hib_restore_work);
	struct dcp_hib_restore_test_work *tw =
		container_of(dcp, struct dcp_hib_restore_test_work, dcp);

	msleep(50);
	atomic_inc(&tw->ran);
}

/*
 * PM_RESTORE_PREPARE must mark dcp_hib_in_progress (paired with the existing
 * PM_POST_RESTORE clear) and flush any in-flight hib_restore_work before
 * hibernation_restore() quiesces devices.
 */
static void dcp_hib_restore_prepare_pm_notify(struct kunit *test)
{
	struct dcp_hib_restore_test_work *tw;
	struct apple_dcp *dcp;
	bool prev_hib = READ_ONCE(dcp_hib_in_progress);

	tw = kunit_kzalloc(test, sizeof(*tw), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, tw);
	dcp = &tw->dcp;
	INIT_WORK(&dcp->hib_restore_work, dcp_hib_restore_test_work_fn);
	dcp->hib_nb.notifier_call = dcp_hib_pm_notify;

	WRITE_ONCE(dcp_hib_in_progress, false);
	KUNIT_EXPECT_EQ(test,
			dcp_hib_global_notify(&dcp_hib_global_nb,
					      PM_RESTORE_PREPARE, NULL),
			NOTIFY_DONE);
	KUNIT_EXPECT_TRUE(test, dcp_hibernating());

	/* Queue restore work and confirm PM_RESTORE_PREPARE flushes it. */
	KUNIT_ASSERT_TRUE(test, queue_work(system_long_wq, &dcp->hib_restore_work));
	KUNIT_EXPECT_EQ(test,
			dcp_hib_pm_notify(&dcp->hib_nb, PM_RESTORE_PREPARE, NULL),
			NOTIFY_DONE);
	KUNIT_EXPECT_EQ(test, atomic_read(&tw->ran), 1);
	flush_work(&dcp->hib_restore_work);

	/*
	 * Aborted restore: PM_POST_RESTORE clears dcp_hib_in_progress and
	 * replays the external link when hib_link_released was set at prepare.
	 */
	KUNIT_EXPECT_EQ(test,
			dcp_hib_global_notify(&dcp_hib_global_nb,
					      PM_POST_RESTORE, NULL),
			NOTIFY_DONE);
	KUNIT_EXPECT_FALSE(test, dcp_hibernating());

	WRITE_ONCE(dcp->hib_phase, DCP_HIB_NONE);
	dcp->hib_link_released = true;
	KUNIT_EXPECT_EQ(test,
			dcp_hib_pm_notify(&dcp->hib_nb, PM_POST_RESTORE, NULL),
			NOTIFY_DONE);
	flush_work(&dcp->hib_restore_work);
	KUNIT_EXPECT_EQ(test, atomic_read(&tw->ran), 2);

	WRITE_ONCE(dcp_hib_in_progress, prev_hib);
}

/*
 * T8103 (13.5) internal and external DCPs support cold hibernation restart
 * without a desktop_state allocation, and freeze must hold their PMGR power
 * domains up (wakeup_path) so genpd_suspend_noirq() does not power-gate
 * disp0_cpu0/dispext_cpu0 out from under the running firmware and locked
 * T8020 display DARTs.
 */
static void dcp_hib_test_noop_work(struct work_struct *work)
{
}

static void dcp_hib_t8103_13_5_can_restart_and_freeze(struct kunit *test)
{
	static const struct apple_dcp_hw_data *const hws[] = {
		&apple_dcp_hw_t8103,
		&apple_dcp_hw_t8103_dcpext,
	};
	u32 dummy_shmem;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(hws); i++) {
		struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_setup(test, hws[i]);
		struct apple_dcp *dcp = ctx->dcp;
		struct device *dev = dcp->dev;

		dcp->fw_compat = DCP_FIRMWARE_V_13_5;
		dcp->coproc_reg = (void __iomem *)ctx->coproc_regs;
		dcp->rtk = (struct apple_rtkit *)0x1;
		dcp->shmem = &dummy_shmem;
		dcp->hib_rx_held = true;
		dev_set_drvdata(dev, dcp);
		INIT_DELAYED_WORK(&dcp->backlight.fade_work, dcp_hib_test_noop_work);
		INIT_DELAYED_WORK(&dcp->brightness.fade_work, dcp_hib_test_noop_work);
		INIT_DELAYED_WORK(&dcp->backlight.retry_work, dcp_hib_test_noop_work);
		INIT_DELAYED_WORK(&dcp->swap_watchdog_wq, dcp_swap_watchdog);

		KUNIT_EXPECT_TRUE(test, dcp_hib_is_13_5(dcp));
		KUNIT_EXPECT_EQ(test, dcp_hib_is_ext(dcp), i == 1);
		KUNIT_EXPECT_TRUE(test, dcp_hib_can_restart(dcp));

		/* Without shmem, restart capability is false. */
		dcp->shmem = NULL;
		KUNIT_EXPECT_FALSE(test, dcp_hib_can_restart(dcp));
		dcp->shmem = &dummy_shmem;

		/*
		 * Freeze marks wakeup_path when s2r_disp_dart_with_dcp && !crashed,
		 * skips it when crashed or when !s2r_disp_dart_with_dcp, and
		 * .poweroff never marks wakeup_path.
		 */
		dcp->hib_typec_disabled = true;
		dev->power.wakeup_path = false;
		KUNIT_EXPECT_EQ(test, dcp_platform_freeze(dev), 0);
		KUNIT_EXPECT_TRUE(test, device_may_wakeup(dev) ||
				  dev->power.wakeup_path);

		dev->power.wakeup_path = false;
		WRITE_ONCE(dcp->crashed, true);
		KUNIT_EXPECT_EQ(test, dcp_platform_freeze(dev), 0);
		KUNIT_EXPECT_FALSE(test, dev->power.wakeup_path);
		WRITE_ONCE(dcp->crashed, false);

		dev->power.wakeup_path = false;
		dcp->hw.s2r_disp_dart_with_dcp = false;
		KUNIT_EXPECT_EQ(test, dcp_platform_freeze(dev), 0);
		KUNIT_EXPECT_FALSE(test, dev->power.wakeup_path);
		dcp->hw.s2r_disp_dart_with_dcp = true;

		dev->power.wakeup_path = false;
		KUNIT_EXPECT_EQ(test, dcp_platform_poweroff(dev), 0);
		KUNIT_EXPECT_TRUE(test, dcp->hib_poweroff_entered);
		KUNIT_EXPECT_FALSE(test, dev->power.wakeup_path);
		dcp->hib_poweroff_entered = false;

		/*
		 * Quiescing a 13.5 DCP (desktop == NULL) must clear the live
		 * session state, pipe_off flags, channel depths, and (for a
		 * non-external DCP such as J274 HDMI) any live AV endpoint
		 * before dcp_hib_start_13_5() calls avep_init() again.
		 */
		{
			struct apple_dcp_afkep *avep = NULL;

			if (i == 0) {
				avep = kunit_kzalloc(test, sizeof(*avep), GFP_KERNEL);
				KUNIT_ASSERT_NOT_NULL(test, avep);
				spin_lock_init(&avep->lock);
				mutex_init(&avep->tx_lock);
				INIT_LIST_HEAD(&avep->compact_cmds);
				init_waitqueue_head(&avep->compact_orphan_wq);
				dcp->avep = avep;
			}
			WRITE_ONCE(dcp->active, true);
			WRITE_ONCE(dcp->mode_state.valid, true);
			WRITE_ONCE(dcp->pipe_off, true);
			WRITE_ONCE(dcp->pipe_off_since_start, true);
			dcp->ch_cmd.depth = 1;
			dcp->ch_cb.depth = 1;
			dcp_hib_quiesce(dcp);
			if (avep) {
				KUNIT_EXPECT_TRUE(test, avep->stopping);
				KUNIT_EXPECT_NULL(test, dcp->avep);
			}
		}
		KUNIT_EXPECT_EQ(test, READ_ONCE(dcp->hib_phase), DCP_HIB_QUIESCED);
		KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->active));
		KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->mode_state.valid));
		KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->pipe_off));
		KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->pipe_off_since_start));
		KUNIT_EXPECT_EQ(test, dcp->ch_cmd.depth, 0);
		KUNIT_EXPECT_EQ(test, dcp->ch_cb.depth, 0);
	}
}

#define DCP_HIB_PIODMA_TEST_SLOTS	4

struct dcp_hib_piodma_test_dom {
	struct iommu_domain domain;
	unsigned long iova[DCP_HIB_PIODMA_TEST_SLOTS];
	size_t size[DCP_HIB_PIODMA_TEST_SLOTS];
	bool used[DCP_HIB_PIODMA_TEST_SLOTS];
	bool fail_unmap;
	unsigned int unmap_calls;
};

static int dcp_hib_piodma_test_map_pages(struct iommu_domain *domain,
					 unsigned long iova, phys_addr_t paddr,
					 size_t pgsize, size_t pgcount,
					 int prot, gfp_t gfp, size_t *mapped)
{
	struct dcp_hib_piodma_test_dom *dom =
		container_of(domain, struct dcp_hib_piodma_test_dom, domain);
	size_t len = pgsize * pgcount;
	unsigned int i;
	int free_slot = -1;

	for (i = 0; i < DCP_HIB_PIODMA_TEST_SLOTS; i++) {
		if (!dom->used[i]) {
			if (free_slot < 0)
				free_slot = i;
			continue;
		}
		if (iova < dom->iova[i] + dom->size[i] &&
		    dom->iova[i] < iova + len)
			return -EEXIST;
	}
	if (free_slot < 0)
		return -ENOMEM;

	dom->used[free_slot] = true;
	dom->iova[free_slot] = iova;
	dom->size[free_slot] = len;
	*mapped = len;
	return 0;
}

static size_t dcp_hib_piodma_test_unmap_pages(struct iommu_domain *domain,
					      unsigned long iova, size_t pgsize,
					      size_t pgcount,
					      struct iommu_iotlb_gather *gather)
{
	struct dcp_hib_piodma_test_dom *dom =
		container_of(domain, struct dcp_hib_piodma_test_dom, domain);
	size_t len = pgsize * pgcount;
	unsigned int i;

	dom->unmap_calls++;
	if (dom->fail_unmap)
		return 0;
	for (i = 0; i < DCP_HIB_PIODMA_TEST_SLOTS; i++) {
		if (dom->used[i] && dom->iova[i] == iova && dom->size[i] == len) {
			dom->used[i] = false;
			return len;
		}
	}
	return 0;
}

static const struct iommu_domain_ops dcp_hib_piodma_test_ops = {
	.map_pages = dcp_hib_piodma_test_map_pages,
	.unmap_pages = dcp_hib_piodma_test_unmap_pages,
};

static void dcp_hib_release_memdescs_unmaps_piodma(struct kunit *test)
{
	const unsigned int order = get_order(SZ_16K);
	struct dcp_s2r_test_ctx *ctx = dcp_s2r_test_setup(test, &apple_dcp_hw_t8103);
	struct apple_dcp *dcp = ctx->dcp;
	struct dcp_hib_piodma_test_dom *dom;
	struct page *page;
	struct sg_table sgt = {};
	unsigned int cycle, id;

	dom = kunit_kzalloc(test, sizeof(*dom), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dom);
	page = alloc_pages(GFP_KERNEL | __GFP_ZERO, order);
	KUNIT_ASSERT_NOT_NULL(test, page);
	if (sg_alloc_table(&sgt, 1, GFP_KERNEL)) {
		__free_pages(page, order);
		KUNIT_FAIL_AND_ABORT(test, "sg_alloc_table failed");
	}
	sg_set_page(sgt.sgl, page, SZ_16K, 0);

	dom->domain.type = IOMMU_DOMAIN_UNMANAGED;
	dom->domain.pgsize_bitmap = SZ_16K;
	dom->domain.ops = &dcp_hib_piodma_test_ops;
	dcp->iommu_dom = &dom->domain;
	set_bit(0, dcp->memdesc_map);

	/*
	 * Across repeated cold hibernation restarts, releasing old session
	 * memdescs must unmap every piodma translation so the next session can
	 * map the same IOVAs again without hitting -EEXIST.
	 */
	for (cycle = 0; cycle < 4; cycle++) {
		for (id = 1; id <= DCP_HIB_PIODMA_TEST_SLOTS; id++) {
			dma_addr_t dva = 0xfbd40000 + (id - 1) * SZ_16K;
			ssize_t mapped;

			mapped = iommu_map_sgtable(dcp->iommu_dom, dva, &sgt,
						   IOMMU_READ | IOMMU_WRITE);
			KUNIT_ASSERT_EQ(test, mapped, (ssize_t)SZ_16K);
			set_bit(id, dcp->memdesc_map);
			dcp->memdesc[id].dva = dva;
			dcp->memdesc[id].size = SZ_16K;
			dcp->memdesc[id].piodma_mapped = true;
		}

		dcp_hib_release_memdescs(dcp);

		for (id = 1; id <= DCP_HIB_PIODMA_TEST_SLOTS; id++) {
			KUNIT_EXPECT_FALSE(test, test_bit(id, dcp->memdesc_map));
			KUNIT_EXPECT_FALSE(test, dcp->memdesc[id].piodma_mapped);
			KUNIT_EXPECT_EQ(test, dcp->memdesc[id].dva, (dma_addr_t)0);
			KUNIT_EXPECT_EQ(test, dcp->memdesc[id].size, (size_t)0);
			KUNIT_EXPECT_FALSE(test, dom->used[id - 1]);
		}
	}
	KUNIT_EXPECT_EQ(test, dom->unmap_calls, 4U * DCP_HIB_PIODMA_TEST_SLOTS);

	/* A failed piodma unmap keeps the descriptor pinned rather than freeing it. */
	KUNIT_ASSERT_EQ(test, iommu_map_sgtable(dcp->iommu_dom, 0xfbd40000, &sgt,
						IOMMU_READ | IOMMU_WRITE),
			(ssize_t)SZ_16K);
	set_bit(1, dcp->memdesc_map);
	dcp->memdesc[1].dva = 0xfbd40000;
	dcp->memdesc[1].size = SZ_16K;
	dcp->memdesc[1].piodma_mapped = true;

	dom->fail_unmap = true;
	dcp_hib_release_memdescs(dcp);
	KUNIT_EXPECT_TRUE(test, test_bit(1, dcp->memdesc_map));
	KUNIT_EXPECT_TRUE(test, dcp->memdesc[1].piodma_mapped);

	dom->fail_unmap = false;
	dcp_hib_release_memdescs(dcp);
	KUNIT_EXPECT_FALSE(test, test_bit(1, dcp->memdesc_map));
	KUNIT_EXPECT_FALSE(test, dcp->memdesc[1].piodma_mapped);
	KUNIT_EXPECT_FALSE(test, dom->used[0]);

	sg_free_table(&sgt);
	__free_pages(page, order);
}
#endif

/* The deep veto answers for an attached display only, by any of its signals. */
static bool dcp_s2r_test_hdmi_high;

static bool dcp_s2r_test_hdmi_attached(struct apple_dcp *dcp)
{
	return dcp_s2r_test_hdmi_high;
}

static void dcp_deep_sleep_loses_display_attached_only(struct kunit *test)
{
	struct device *dev = kunit_device_register(test, "dcp-deep-veto");
	struct apple_connector *con;
	struct apple_dcp *dcp;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	con = kunit_kzalloc(test, sizeof(*con), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dcp);
	KUNIT_ASSERT_NOT_NULL(test, con);

	KUNIT_EXPECT_FALSE(test, dcp_deep_sleep_loses_display(dev));
	dev_set_drvdata(dev, dcp);
	KUNIT_EXPECT_FALSE(test, dcp_deep_sleep_loses_display(dev));
	dcp->connector = con;
	KUNIT_EXPECT_FALSE(test, dcp_deep_sleep_loses_display(dev));
	con->connected = true;
	KUNIT_EXPECT_TRUE(test, dcp_deep_sleep_loses_display(dev));
	con->connected = false;
	dcp->typec_cable_connected = true;
	KUNIT_EXPECT_TRUE(test, dcp_deep_sleep_loses_display(dev));
	dcp->connector = NULL;
	KUNIT_EXPECT_TRUE(test, dcp_deep_sleep_loses_display(dev));
	dcp->typec_cable_connected = false;
	KUNIT_EXPECT_FALSE(test, dcp_deep_sleep_loses_display(dev));
	/* A monitor in standby: no hot plug signal, the alt-mode route still held. */
	dcp->active_typec_route = &dcp->typec_routes[0];
	KUNIT_EXPECT_TRUE(test, dcp_deep_sleep_loses_display(dev));
	dcp->active_typec_route = NULL;
	KUNIT_EXPECT_FALSE(test, dcp_deep_sleep_loses_display(dev));
	/* An HDMI display whose connector the DRM side hasn't marked yet: the hot plug line. */
	dcp_s2r_test_hdmi_high = true;
	kunit_activate_static_stub(test, dcp_deep_sleep_hdmi_attached, dcp_s2r_test_hdmi_attached);
	KUNIT_EXPECT_TRUE(test, dcp_deep_sleep_loses_display(dev));
	dcp_s2r_test_hdmi_high = false;
	KUNIT_EXPECT_FALSE(test, dcp_deep_sleep_loses_display(dev));
	kunit_deactivate_static_stub(test, dcp_deep_sleep_hdmi_attached);
	/* No hot plug line at all (a USB-C only processor): never attached by it. */
	KUNIT_EXPECT_FALSE(test, dcp_deep_sleep_hdmi_attached(dcp));
	dev_set_drvdata(dev, NULL);
}

/* Probe puts the processor on the sleep driver's deep veto list only with the property. */
static void dcp_deep_sleep_veto_registered_by_property(struct kunit *test)
{
	struct device *dev = kunit_device_register(test, "dcp-deep-veto-reg");
	struct property prop = { .name = (char *)"apple,display-lost-in-deep-sleep" };
	struct device_node np = { .name = "dcp" };
	struct apple_connector *con;
	struct apple_dcp *dcp;

	if (!IS_ENABLED(CONFIG_APPLE_SOC_SLEEP))
		kunit_skip(test, "no sleep driver: no deep veto list");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	con = kunit_kzalloc(test, sizeof(*con), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dcp);
	KUNIT_ASSERT_NOT_NULL(test, con);
	con->connected = true;
	dcp->connector = con;
	dev_set_drvdata(dev, dcp);
	dev->of_node = &np;

	KUNIT_EXPECT_FALSE(test, apple_sleep_driver_vetoes_deep(dev));
	KUNIT_EXPECT_EQ(test, dcp_deep_sleep_veto_init(dev), 0);
	KUNIT_EXPECT_FALSE(test, apple_sleep_driver_vetoes_deep(dev));

	np.properties = &prop;
	KUNIT_EXPECT_EQ(test, dcp_deep_sleep_veto_init(dev), 0);
	KUNIT_EXPECT_TRUE(test, apple_sleep_driver_vetoes_deep(dev));
	con->connected = false;
	KUNIT_EXPECT_FALSE(test, apple_sleep_driver_vetoes_deep(dev));

	/* The devm action drops the entry when the test's device goes. */
	dev->of_node = NULL;
	dev_set_drvdata(dev, NULL);
}

static struct kunit_case dcp_s2r_cases[] = {
	KUNIT_CASE(dcp_s2r_t6020_gated_by_sleep_tested),
	KUNIT_CASE(dcp_s2r_south_pmgr_layout),
	KUNIT_CASE(dcp_s2r_t6000_dcpext_sleep_13_5),
	KUNIT_CASE(dcp_s2r_t6000_layout),
	KUNIT_CASE(dcp_s2r_pipe_off_since_start),
	KUNIT_CASE(dcp_s2r_t8103_13_5_layout),
	KUNIT_CASE(dcp_s2r_t8112_13_5_layout),
	KUNIT_CASE(dcp_s2r_t8103_13_5_resume_order),
	KUNIT_CASE(dcp_s2r_t8103_13_5_resume_dart_fail),
	KUNIT_CASE(dcp_s2r_t8103_13_5_suspend_missing_dcp_dart),
	KUNIT_CASE(dcp_s2r_t8103_13_5_resume_missing_dcp_dart),
	KUNIT_CASE(dcp_s2r_t8103_dcpext_wake_order),
	KUNIT_CASE(dcp_s2r_t8140_dcpext_wake_order),
	KUNIT_CASE(dcp_s2r_t8103_warm_restart_wake_order),
	KUNIT_CASE(dcp_s2r_t8142_dcpext_stop_rearms_hpd_ready),
	KUNIT_CASE(dcp_s2r_t8140_retained_ext_stop_unchanged),
	KUNIT_CASE(dcp_s2r_quiesce_refused_idle_no_retry),
	KUNIT_CASE(dcp_s2r_quiesce_crashed_idle_skips_undo),
	KUNIT_CASE(dcp_s2r_quiesce_idle_success),
	KUNIT_CASE(dcp_s2r_quiesce_late_power_off_continues),
	KUNIT_CASE(dcp_s2r_quiesce_late_power_off_no_d572),
	KUNIT_CASE(dcp_s2r_quiesce_power_off_crashed_no_wait),
	KUNIT_CASE(dcp_s2r_quiesce_late_power_off_call_pending),
	KUNIT_CASE(dcp_s2r_quiesce_power_off_on_time),
	KUNIT_CASE(dcp_s2r_remove_unregisters_pm_notifiers),
	KUNIT_CASE(dcp_deep_sleep_loses_display_attached_only),
	KUNIT_CASE(dcp_deep_sleep_veto_registered_by_property),
#ifdef CONFIG_HIBERNATION
	KUNIT_CASE(dcp_hib_restore_prepare_pm_notify),
	KUNIT_CASE(dcp_hib_t8103_13_5_can_restart_and_freeze),
	KUNIT_CASE(dcp_hib_release_memdescs_unmaps_piodma),
#endif
	{}
};

static struct kunit_suite dcp_s2r_suite = {
	.name = "apple-dcp-s2r",
	.test_cases = dcp_s2r_cases,
};

kunit_test_suite(dcp_s2r_suite);
