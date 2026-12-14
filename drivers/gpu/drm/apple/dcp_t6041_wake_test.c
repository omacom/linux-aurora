// SPDX-License-Identifier: GPL-2.0-only OR MIT

#include <kunit/static_stub.h>
#include <kunit/test.h>

/* The plane-only commit after a T6041 wake counts only the shown completion of its own swap. */
static void dcp_t6041_wake_shown_swap(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	struct dcp_wake_swap_mark mark;
	u32 swap;

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	WRITE_ONCE(dcp->started_swap_id, 7);
	dcp_note_swap_complete(dcp, 7, true);
	dcp_wake_swap_mark(dcp, &mark);

	/* No swap started by the commit. */
	KUNIT_EXPECT_FALSE(test, dcp_wake_swap_shown(dcp, &mark, &swap));

	/* The commit's swap completes with shown clear: not counted. */
	WRITE_ONCE(dcp->started_swap_id, 8);
	dcp_note_swap_complete(dcp, 8, false);
	KUNIT_EXPECT_FALSE(test, dcp_wake_swap_shown(dcp, &mark, &swap));
	KUNIT_EXPECT_EQ(test, swap, 8U);
	KUNIT_EXPECT_EQ(test, atomic_read(&dcp->shown_swaps), 1);

	/* A late shown completion of the older swap. */
	dcp_note_swap_complete(dcp, 7, true);
	KUNIT_EXPECT_FALSE(test, dcp_wake_swap_shown(dcp, &mark, &swap));

	/* The commit's own swap shown. */
	dcp_note_swap_complete(dcp, 8, true);
	KUNIT_EXPECT_TRUE(test, dcp_wake_swap_shown(dcp, &mark, &swap));
}

/*
 * Verify T6041 s2idle no-op guards when host-stop is disabled or when the
 * internal DCP is already down, ensuring no double-stop or state corruption.
 */
static void dcp_t6041_s2idle_guards(struct kunit *test)
{
	struct apple_dcp *host = kunit_kzalloc(test, sizeof(*host), GFP_KERNEL);
	bool saved_stop = dcp_sleep_host_stop;
	struct apple_dcp *saved_host = dcp_t6041_host;
	bool saved_down = dcp_t6041_down;
	bool saved_words = dcp_t6041_words;
	bool saved_int_down = dcp_t6041_internal_down;
	bool saved_int_words = dcp_t6041_internal_words;
	bool saved_s2idle = dcp_t6041_s2idle_down;

	KUNIT_ASSERT_NOT_NULL(test, host);
	mutex_init(&host->s2r_prewarm_lock);
	host->sleep_host_stop = true;

	/* Without host-stop enabled, s2idle start/stop are clean no-ops. */
	WRITE_ONCE(dcp_sleep_host_stop, false);
	WRITE_ONCE(dcp_t6041_host, NULL);
	KUNIT_EXPECT_EQ(test, dcp_t6041_s2idle(false), 0);
	KUNIT_EXPECT_EQ(test, dcp_t6041_s2idle(true), 0);

	/* Missing main_chain or fw-27 A500 tag must bail out before stopping firmware. */
	WRITE_ONCE(dcp_sleep_host_stop, true);
	WRITE_ONCE(dcp_t6041_host, host);
	WRITE_ONCE(dcp_t6041_down, false);
	WRITE_ONCE(dcp_t6041_internal_down, false);
	dcp_t6041_internal_words = false;
	dcp_t6041_s2idle_down = false;
	host->fw_compat = DCP_FIRMWARE_V_27_0;
	KUNIT_EXPECT_EQ(test, dcp_t6041_s2idle(false), 0);
	KUNIT_EXPECT_FALSE(test, dcp_t6041_s2idle_down);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp_t6041_internal_down));

	/* When internal DCP and power words are already down, s2idle stop skips. */
	WRITE_ONCE(dcp_sleep_host_stop, true);
	WRITE_ONCE(dcp_t6041_host, host);
	WRITE_ONCE(dcp_t6041_down, false);
	dcp_t6041_words = false;
	WRITE_ONCE(dcp_t6041_internal_down, true);
	dcp_t6041_internal_words = true;
	dcp_t6041_s2idle_down = false;

	KUNIT_EXPECT_EQ(test, dcp_t6041_s2idle(false), 0);
	KUNIT_EXPECT_FALSE(test, dcp_t6041_s2idle_down);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp_t6041_internal_down));
	KUNIT_EXPECT_TRUE(test, dcp_t6041_internal_words);

	/* Resume when s2idle did not take internal down leaves it untouched. */
	KUNIT_EXPECT_EQ(test, dcp_t6041_s2idle(true), 0);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp_t6041_internal_down));
	KUNIT_EXPECT_TRUE(test, dcp_t6041_internal_words);

	/* Host release resets all T6041 power-state flags cleanly. */
	dcp_t6041_s2idle_down = true;
	WRITE_ONCE(dcp_t6041_down, true);
	dcp_t6041_words = true;
	dcp_t6041_host_release(host);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp_sleep_host_stop));
	KUNIT_EXPECT_PTR_EQ(test, READ_ONCE(dcp_t6041_host), NULL);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp_t6041_down));
	KUNIT_EXPECT_FALSE(test, dcp_t6041_words);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp_t6041_internal_down));
	KUNIT_EXPECT_FALSE(test, dcp_t6041_internal_words);
	KUNIT_EXPECT_FALSE(test, dcp_t6041_s2idle_down);

	WRITE_ONCE(dcp_sleep_host_stop, saved_stop);
	WRITE_ONCE(dcp_t6041_host, saved_host);
	WRITE_ONCE(dcp_t6041_down, saved_down);
	dcp_t6041_words = saved_words;
	WRITE_ONCE(dcp_t6041_internal_down, saved_int_down);
	dcp_t6041_internal_words = saved_int_words;
	dcp_t6041_s2idle_down = saved_s2idle;
}

static void dcp_t6041_wake_test_noop_work(struct work_struct *work)
{
}

struct dcp_t6041_start_hw_stub_ctx {
	unsigned int calls;
	int ret;
	bool clear_internal_down;
};

static struct dcp_t6041_start_hw_stub_ctx *dcp_t6041_start_hw_stub_cur;

static int dcp_t6041_start_internal_hw_stub(struct apple_dcp *dcp, bool cold)
{
	struct dcp_t6041_start_hw_stub_ctx *ctx = dcp_t6041_start_hw_stub_cur;

	ctx->calls++;
	if (!ctx->ret || ctx->clear_internal_down) {
		WRITE_ONCE(dcp->crashed, false);
		WRITE_ONCE(dcp->ext_dead, false);
		WRITE_ONCE(dcp->s2r_fw_down, false);
		WRITE_ONCE(dcp_t6041_internal_down, false);
		dcp_t6041_internal_words = false;
	}
	return ctx->ret;
}

/*
 * Verify T6041 runtime DPMS gating and suspend/resume serialization:
 * - dcp_t6041_dpms_capable() requires sleep_host_stop, main_chain, and on
 *   firmware 27.x a method table containing dcpep_unnamed_500.
 * - dcp_dpms_power_cycles() refuses while a system sleep target is active.
 * - Suspending and resuming (s2idle or deep) while dpms_powered_off stays set
 *   keeps internal DCP down until DPMS on, unless crashed is set.
 * - Runtime DPMS on clears dpms_powered_off so a later sleep does not skip
 *   resume with crashed left set.
 */
static void dcp_t6041_dpms_policy(struct kunit *test)
{
	struct apple_dcp *host = kunit_kzalloc(test, sizeof(*host), GFP_KERNEL);
	struct dcp_t6041_chain main_chain = { .is_main = true, .name = "disp0" };
	struct device dev = {};
	const struct dcp_method_entry *methods = iomfb_v27_methods("27.2.0");
	struct dcp_t6041_start_hw_stub_ctx stub_ctx = {};
	bool saved_stop = dcp_sleep_host_stop;
	struct apple_dcp *saved_host = dcp_t6041_host;
	bool saved_down = dcp_t6041_down;
	bool saved_words = dcp_t6041_words;
	bool saved_int_down = dcp_t6041_internal_down;
	bool saved_int_words = dcp_t6041_internal_words;
	bool saved_s2idle = dcp_t6041_s2idle_down;
#ifdef CONFIG_SUSPEND
	suspend_state_t saved_pm = pm_suspend_target_state;
#endif

	KUNIT_ASSERT_NOT_NULL(test, host);
	KUNIT_ASSERT_NOT_NULL(test, methods);
	mutex_init(&host->s2r_prewarm_lock);
	INIT_WORK(&host->s2r_prewarm_work, dcp_t6041_wake_test_noop_work);
	INIT_DELAYED_WORK(&host->s2r_prewarm_off_wq, dcp_t6041_wake_test_noop_work);
	INIT_DELAYED_WORK(&host->dpms_ext_wq, dcp_t6041_wake_test_noop_work);
	dev_set_drvdata(&dev, host);
	host->dev = &dev;
	host->rtk = (struct apple_rtkit *)0x1;
	host->fw_compat = DCP_FIRMWARE_V_27_0;

	dcp_t6041_start_hw_stub_cur = &stub_ctx;
	kunit_activate_static_stub(test, dcp_t6041_start_internal_hw,
				   dcp_t6041_start_internal_hw_stub);

	WRITE_ONCE(dcp_sleep_host_stop, true);
	WRITE_ONCE(dcp_t6041_host, host);
	WRITE_ONCE(dcp_t6041_down, false);
	dcp_t6041_words = false;
#ifdef CONFIG_SUSPEND
	pm_suspend_target_state = PM_SUSPEND_ON;
#endif

	/* Missing sleep_host_stop, main_chain, or v27_methods -> not capable. */
	KUNIT_EXPECT_FALSE(test, dcp_t6041_dpms_capable(host));
	host->sleep_host_stop = true;
	KUNIT_EXPECT_FALSE(test, dcp_t6041_dpms_capable(host));
	host->t6041_power.main_chain = &main_chain;
	KUNIT_EXPECT_FALSE(test, dcp_t6041_dpms_capable(host));
	host->v27_methods = methods;
	KUNIT_EXPECT_TRUE(test, dcp_t6041_dpms_capable(host));
	/* T6040 (M4 Pro) has the same display-power block: capable too. */
	host->t6041_power.relink_ext = true;
	KUNIT_EXPECT_TRUE(test, dcp_t6041_dpms_capable(host));
	host->t6041_power.relink_ext = false;
	KUNIT_EXPECT_TRUE(test, dcp_dpms_power_cycles(host));

#ifdef CONFIG_SUSPEND
	/* Active system suspend target suppresses runtime DPMS power cycling. */
	pm_suspend_target_state = PM_SUSPEND_TO_IDLE;
	KUNIT_EXPECT_FALSE(test, dcp_dpms_power_cycles(host));
	pm_suspend_target_state = PM_SUSPEND_MEM;
	KUNIT_EXPECT_FALSE(test, dcp_dpms_power_cycles(host));
	pm_suspend_target_state = PM_SUSPEND_ON;
#endif

	/* Deep-sleep and s2idle keep a healthy DPMS-off panel powered off. */
	WRITE_ONCE(host->crashed, false);
	host->dpms_powered_off = true;
	WRITE_ONCE(host->s2r_fw_down, true);
	WRITE_ONCE(dcp_t6041_internal_down, true);
	dcp_t6041_internal_words = true;
	dcp_t6041_s2idle_down = false;
	KUNIT_EXPECT_EQ(test, dcp_t6041_s2idle(false), 0);
	KUNIT_EXPECT_FALSE(test, dcp_t6041_s2idle_down);
	KUNIT_EXPECT_EQ(test, dcp_t6041_s2idle(true), 0);
	KUNIT_EXPECT_EQ(test, stub_ctx.calls, 0U);
	KUNIT_EXPECT_FALSE(test, dcp_t6041_s2idle_down);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp_t6041_internal_down));
	KUNIT_EXPECT_TRUE(test, dcp_t6041_internal_words);
	KUNIT_EXPECT_TRUE(test, host->dpms_powered_off);

	dcp_t6041_s2idle_down = true;
	KUNIT_EXPECT_EQ(test, dcp_t6041_s2idle(true), 0);
	KUNIT_EXPECT_EQ(test, stub_ctx.calls, 0U);
	KUNIT_EXPECT_FALSE(test, dcp_t6041_s2idle_down);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp_t6041_internal_down));
	KUNIT_EXPECT_TRUE(test, dcp_t6041_internal_words);
	KUNIT_EXPECT_TRUE(test, host->dpms_powered_off);

	KUNIT_EXPECT_EQ(test, dcp_t6041_start_one(&dev, NULL), 0);
	KUNIT_EXPECT_EQ(test, stub_ctx.calls, 0U);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp_t6041_internal_down));
	KUNIT_EXPECT_TRUE(test, dcp_t6041_internal_words);
	KUNIT_EXPECT_TRUE(test, host->dpms_powered_off);

	/*
	 * Firmware-27 soft DPMS must be a no-op once T6041 DPMS has powered
	 * the coprocessor off, even with crashed clear so DPMS-on can pass
	 * dcp_crtc_atomic_check().
	 */
	WRITE_ONCE(host->crashed, false);
	WRITE_ONCE(host->ext_dead, false);
	WRITE_ONCE(host->pipe_enabled_h17p, true);
	host->hw.adopt_live_session = true;
	scoped_guard(mutex, &host->s2r_prewarm_lock)
		dcp_v27_dpms_off_locked(host);
	KUNIT_EXPECT_FALSE(test, host->v27_dpms_soft_off);

	/*
	 * Runtime DPMS on restarts internal hardware and clears dpms_powered_off
	 * so a later system sleep does not stop with dpms=false (setting
	 * crashed=true) and then skip resume.
	 */
	stub_ctx.calls = 0;
	stub_ctx.ret = 0;
	stub_ctx.clear_internal_down = false;
	host->dpms_powered_off = true;
	WRITE_ONCE(host->s2r_fw_down, true);
	WRITE_ONCE(dcp_t6041_internal_down, true);
	dcp_t6041_internal_words = true;
	dcp_dpms_power_on(host);
	KUNIT_EXPECT_EQ(test, stub_ctx.calls, 1U);
	KUNIT_EXPECT_FALSE(test, host->dpms_powered_off);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp_t6041_internal_down));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(host->s2r_fw_down));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(host->crashed));

	/*
	 * If a previous DPMS on failed after warm restart (internal_down clear,
	 * ret != 0), dpms_powered_off must be cleared so the next sleep stops
	 * and restarts the running firmware instead of skipping resume.
	 */
	stub_ctx.calls = 0;
	stub_ctx.ret = -ETIMEDOUT;
	stub_ctx.clear_internal_down = true;
	host->dpms_powered_off = true;
	WRITE_ONCE(host->s2r_fw_down, true);
	WRITE_ONCE(dcp_t6041_internal_down, true);
	dcp_dpms_power_on(host);
	KUNIT_EXPECT_EQ(test, stub_ctx.calls, 1U);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(host->crashed));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp_t6041_internal_down));
	KUNIT_EXPECT_FALSE(test, host->dpms_powered_off);

	/*
	 * If crashed is set alongside dpms_powered_off and internal_down
	 * (e.g. an earlier DPMS on failed before warm restart), deep-sleep and
	 * s2idle resume must restart internal hardware and clear crashed so
	 * dcp_crtc_mode_fixup() does not reject every later modeset.
	 */
	stub_ctx.calls = 0;
	stub_ctx.ret = 0;
	stub_ctx.clear_internal_down = false;
	WRITE_ONCE(host->crashed, true);
	WRITE_ONCE(host->ext_dead, true);
	host->dpms_powered_off = true;
	WRITE_ONCE(host->s2r_fw_down, true);
	WRITE_ONCE(dcp_t6041_internal_down, true);
	dcp_t6041_internal_words = true;
	KUNIT_EXPECT_EQ(test, dcp_t6041_start_one(&dev, NULL), 0);
	KUNIT_EXPECT_EQ(test, stub_ctx.calls, 1U);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(host->crashed));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(host->ext_dead));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp_t6041_internal_down));
	KUNIT_EXPECT_FALSE(test, host->dpms_powered_off);

	/*
	 * Simulate an early DPMS-on timeout that leaves internal_down,
	 * internal_words, dpms_powered_off, and crashed set while
	 * dcp_t6041_internal_start_locked() cleared s2idle_down: the next
	 * s2idle suspend must arm recovery so s2idle resume restarts internal
	 * hardware and clears crashed.
	 */
	stub_ctx.calls = 0;
	stub_ctx.ret = -ETIMEDOUT;
	stub_ctx.clear_internal_down = false;
	WRITE_ONCE(host->crashed, false);
	WRITE_ONCE(host->ext_dead, false);
	host->dpms_powered_off = true;
	WRITE_ONCE(host->s2r_fw_down, true);
	WRITE_ONCE(dcp_t6041_internal_down, true);
	dcp_t6041_internal_words = true;
	dcp_t6041_s2idle_down = false;
	dcp_dpms_power_on(host);
	KUNIT_EXPECT_EQ(test, stub_ctx.calls, 1U);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(host->crashed));
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp_t6041_internal_down));
	KUNIT_EXPECT_TRUE(test, dcp_t6041_internal_words);
	KUNIT_EXPECT_TRUE(test, host->dpms_powered_off);
	KUNIT_EXPECT_FALSE(test, dcp_t6041_s2idle_down);

	stub_ctx.calls = 0;
	stub_ctx.ret = 0;
	WRITE_ONCE(host->ext_dead, true);
	KUNIT_EXPECT_EQ(test, dcp_t6041_s2idle(false), 0);
	KUNIT_EXPECT_TRUE(test, dcp_t6041_s2idle_down);
	KUNIT_EXPECT_EQ(test, dcp_t6041_s2idle(true), 0);
	KUNIT_EXPECT_EQ(test, stub_ctx.calls, 1U);
	KUNIT_EXPECT_FALSE(test, dcp_t6041_s2idle_down);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(host->crashed));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(host->ext_dead));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp_t6041_internal_down));
	KUNIT_EXPECT_FALSE(test, dcp_t6041_internal_words);
	KUNIT_EXPECT_FALSE(test, host->dpms_powered_off);

	dcp_t6041_start_hw_stub_cur = NULL;
#ifdef CONFIG_SUSPEND
	pm_suspend_target_state = saved_pm;
#endif
	WRITE_ONCE(dcp_sleep_host_stop, saved_stop);
	WRITE_ONCE(dcp_t6041_host, saved_host);
	WRITE_ONCE(dcp_t6041_down, saved_down);
	dcp_t6041_words = saved_words;
	WRITE_ONCE(dcp_t6041_internal_down, saved_int_down);
	dcp_t6041_internal_words = saved_int_words;
	dcp_t6041_s2idle_down = saved_s2idle;
}

static void dcp_t6041_desktop_noop_work(struct work_struct *work)
{
}

struct dcp_t6041_desktop_dpms_ctx {
	unsigned int stop_calls;
	unsigned int start_calls;
	unsigned int pipe_off_calls;
	unsigned int pipe_on_calls;
	bool last_stop_dpms;
	int stop_ret;
	bool stop_leave_fw_down;
	int start_ret;
	bool start_clear_internal_down;
};

static struct dcp_t6041_desktop_dpms_ctx *dcp_t6041_desktop_dpms_cur;

static int dcp_t6041_desktop_stop_stub(struct apple_dcp *host, bool dpms)
{
	struct dcp_t6041_desktop_dpms_ctx *ctx = dcp_t6041_desktop_dpms_cur;

	ctx->stop_calls++;
	ctx->last_stop_dpms = dpms;
	if (!ctx->stop_ret) {
		WRITE_ONCE(host->s2r_fw_down, true);
		WRITE_ONCE(dcp_t6041_internal_down, true);
		dcp_t6041_internal_words = true;
		return 0;
	}
	if (ctx->stop_leave_fw_down) {
		WRITE_ONCE(host->s2r_fw_down, true);
		WRITE_ONCE(dcp_t6041_internal_down, true);
	}
	return ctx->stop_ret;
}

static int dcp_t6041_desktop_start_stub(struct apple_dcp *host, bool cold)
{
	struct dcp_t6041_desktop_dpms_ctx *ctx = dcp_t6041_desktop_dpms_cur;

	ctx->start_calls++;
	if (!ctx->start_ret || ctx->start_clear_internal_down) {
		WRITE_ONCE(host->crashed, false);
		WRITE_ONCE(host->ext_dead, false);
		WRITE_ONCE(host->s2r_fw_down, false);
		WRITE_ONCE(dcp_t6041_internal_down, false);
		dcp_t6041_internal_words = false;
	}
	return ctx->start_ret;
}

static bool dcp_t6041_desktop_pipe_off_stub(struct apple_dcp *dcp,
					    bool pipe_unplugged)
{
	dcp_t6041_desktop_dpms_cur->pipe_off_calls++;
	return true;
}

static void dcp_t6041_desktop_pipe_on_stub(struct apple_dcp *dcp)
{
	dcp_t6041_desktop_dpms_cur->pipe_on_calls++;
}

/*
 * Verify that T604x internal panels on 26.6 desktop firmware (outside soft
 * DPMS) route runtime DPMS off/on through dcp_t6041_internal_stop_locked(...,
 * true) and dcp_t6041_start_internal_hw(), while preserving _dcp_poweroff() /
 * _dcp_poweron() fallbacks when runtime DPMS power cycling is suppressed,
 * fails and unwinds, or was not active.
 */
static void dcp_t6041_v26_6_desktop_dpms(struct kunit *test)
{
	struct apple_dcp *host = kunit_kzalloc(test, sizeof(*host), GFP_KERNEL);
	struct dcp_desktop_state *desktop =
		kunit_kzalloc(test, sizeof(*desktop), GFP_KERNEL);
	struct dcp_t6041_chain main_chain = { .is_main = true, .name = "disp0" };
	struct platform_device pdev = {};
	struct dcp_t6041_desktop_dpms_ctx ctx = {};
	bool saved_stop = dcp_sleep_host_stop;
	struct apple_dcp *saved_host = dcp_t6041_host;
	bool saved_down = dcp_t6041_down;
	bool saved_words = dcp_t6041_words;
	bool saved_int_down = dcp_t6041_internal_down;
	bool saved_int_words = dcp_t6041_internal_words;
	bool saved_s2idle = dcp_t6041_s2idle_down;
	enum system_states saved_sys = system_state;
#ifdef CONFIG_SUSPEND
	suspend_state_t saved_pm = pm_suspend_target_state;
#endif

	KUNIT_ASSERT_NOT_NULL(test, host);
	KUNIT_ASSERT_NOT_NULL(test, desktop);
	mutex_init(&host->s2r_prewarm_lock);
	INIT_WORK(&host->s2r_prewarm_work, dcp_t6041_desktop_noop_work);
	INIT_DELAYED_WORK(&host->s2r_prewarm_off_wq, dcp_t6041_desktop_noop_work);
	INIT_DELAYED_WORK(&host->dpms_ext_wq, dcp_t6041_desktop_noop_work);
	INIT_DELAYED_WORK(&host->swap_watchdog_wq, dcp_t6041_desktop_noop_work);
	platform_set_drvdata(&pdev, host);
	host->dev = &pdev.dev;
	host->rtk = (struct apple_rtkit *)0x1;
	host->fw_compat = DCP_FIRMWARE_V_26_6_DESKTOP;
	host->desktop = desktop;
	host->main_display = true;
	host->connector_type = DRM_MODE_CONNECTOR_eDP;
	host->sleep_host_stop = true;
	host->t6041_power.main_chain = &main_chain;
	host->t6041_power.relink_ext = true;

	WRITE_ONCE(dcp_sleep_host_stop, true);
	WRITE_ONCE(dcp_t6041_host, host);
	WRITE_ONCE(dcp_t6041_down, false);
	dcp_t6041_words = false;
	WRITE_ONCE(dcp_t6041_internal_down, false);
	dcp_t6041_internal_words = false;
	dcp_t6041_s2idle_down = false;
	system_state = SYSTEM_RUNNING;
#ifdef CONFIG_SUSPEND
	pm_suspend_target_state = PM_SUSPEND_ON;
#endif

	dcp_t6041_desktop_dpms_cur = &ctx;
	kunit_activate_static_stub(test, dcp_t6041_internal_stop_locked,
				   dcp_t6041_desktop_stop_stub);
	kunit_activate_static_stub(test, dcp_t6041_start_internal_hw,
				   dcp_t6041_desktop_start_stub);
	kunit_activate_static_stub(test, _dcp_poweroff,
				   dcp_t6041_desktop_pipe_off_stub);
	kunit_activate_static_stub(test, _dcp_poweron,
				   dcp_t6041_desktop_pipe_on_stub);

	/* 26.6 desktop internal panel uses classic DPMS, not soft DPMS. */
	KUNIT_EXPECT_FALSE(test, dcp_uses_soft_dpms(host));
	KUNIT_EXPECT_TRUE(test, dcp_t6041_dpms_capable(host));
	host->t6041_power.relink_ext = false;
	KUNIT_EXPECT_TRUE(test, dcp_t6041_dpms_capable(host));
	host->t6041_power.relink_ext = true;

	/* Runtime DPMS off stops host/firmware in one pass without fallback _dcp_poweroff(). */
	dcp_poweroff(&pdev);
	KUNIT_EXPECT_EQ(test, ctx.stop_calls, 1U);
	KUNIT_EXPECT_TRUE(test, ctx.last_stop_dpms);
	KUNIT_EXPECT_EQ(test, ctx.pipe_off_calls, 0U);
	KUNIT_EXPECT_TRUE(test, host->dpms_powered_off);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(host->s2r_fw_down));
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp_t6041_internal_down));
	KUNIT_EXPECT_TRUE(test, dcp_t6041_internal_words);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(host->crashed));

	/* Repeated poweroff (including reboot) while already DPMS-off skips stopped firmware. */
	dcp_poweroff(&pdev);
	system_state = SYSTEM_RESTART;
	dcp_poweroff(&pdev);
	system_state = SYSTEM_RUNNING;
	KUNIT_EXPECT_EQ(test, ctx.stop_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx.pipe_off_calls, 0U);

	/* Runtime DPMS on restarts internal hardware and avoids duplicate _dcp_poweron(). */
	dcp_poweron(&pdev);
	KUNIT_EXPECT_EQ(test, ctx.start_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx.pipe_on_calls, 0U);
	KUNIT_EXPECT_FALSE(test, host->dpms_powered_off);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(host->s2r_fw_down));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp_t6041_internal_down));
	KUNIT_EXPECT_FALSE(test, dcp_t6041_internal_words);

	/* Poweron when not DPMS-off (boot or post-sleep) takes normal _dcp_poweron(). */
	dcp_poweron(&pdev);
	KUNIT_EXPECT_EQ(test, ctx.start_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx.pipe_on_calls, 1U);

#ifdef CONFIG_SUSPEND
	/* During system sleep, runtime DPMS off is suppressed and falls back to _dcp_poweroff(). */
	pm_suspend_target_state = PM_SUSPEND_TO_IDLE;
	dcp_poweroff(&pdev);
	KUNIT_EXPECT_EQ(test, ctx.stop_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx.pipe_off_calls, 1U);
	KUNIT_EXPECT_FALSE(test, host->dpms_powered_off);

	pm_suspend_target_state = PM_SUSPEND_MEM;
	dcp_poweroff(&pdev);
	KUNIT_EXPECT_EQ(test, ctx.stop_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx.pipe_off_calls, 2U);
	KUNIT_EXPECT_FALSE(test, host->dpms_powered_off);
	pm_suspend_target_state = PM_SUSPEND_ON;
	ctx.pipe_off_calls = 0;
#endif

	/* Reboot/shutdown while display is on skips DPMS stop and falls back to _dcp_poweroff(). */
	system_state = SYSTEM_RESTART;
	dcp_poweroff(&pdev);
	system_state = SYSTEM_RUNNING;
	KUNIT_EXPECT_EQ(test, ctx.stop_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx.pipe_off_calls, 1U);
	KUNIT_EXPECT_FALSE(test, host->dpms_powered_off);

	/* Crashed DCP skips host stop and falls back to _dcp_poweroff(). */
	WRITE_ONCE(host->crashed, true);
	dcp_poweroff(&pdev);
	KUNIT_EXPECT_EQ(test, ctx.stop_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx.pipe_off_calls, 2U);
	KUNIT_EXPECT_FALSE(test, host->dpms_powered_off);
	WRITE_ONCE(host->crashed, false);

	/* Failed stop with clean unwind falls back to _dcp_poweroff() to blank the pipe. */
	ctx.stop_ret = -ETIMEDOUT;
	ctx.stop_leave_fw_down = false;
	dcp_poweroff(&pdev);
	KUNIT_EXPECT_EQ(test, ctx.stop_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx.pipe_off_calls, 3U);
	KUNIT_EXPECT_FALSE(test, host->dpms_powered_off);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(host->s2r_fw_down));

	/* Failed stop with failed unwind (s2r_fw_down left set) must not call _dcp_poweroff(). */
	ctx.stop_leave_fw_down = true;
	dcp_poweroff(&pdev);
	KUNIT_EXPECT_EQ(test, ctx.stop_calls, 3U);
	KUNIT_EXPECT_EQ(test, ctx.pipe_off_calls, 3U);
	KUNIT_EXPECT_FALSE(test, host->dpms_powered_off);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(host->s2r_fw_down));
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dcp_t6041_internal_down));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(host->crashed));

	/*
	 * Next DPMS on after a failed stop unwind must still route through
	 * dcp_t6041_internal_start_locked() and never reach
	 * _dcp_poweron() while firmware is down (both on retry failure and on
	 * eventual recovery).
	 */
	ctx.start_ret = -ETIMEDOUT;
	ctx.start_clear_internal_down = false;
	dcp_poweron(&pdev);
	KUNIT_EXPECT_EQ(test, ctx.start_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx.pipe_on_calls, 1U);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(host->crashed));
	KUNIT_EXPECT_TRUE(test, READ_ONCE(host->s2r_fw_down));

	ctx.start_ret = 0;
	dcp_poweron(&pdev);
	KUNIT_EXPECT_EQ(test, ctx.start_calls, 3U);
	KUNIT_EXPECT_EQ(test, ctx.pipe_on_calls, 1U);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(host->crashed));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(host->s2r_fw_down));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp_t6041_internal_down));
	ctx.stop_ret = 0;
	ctx.stop_leave_fw_down = false;

	/* Failed DPMS on before warm restart marks crashed and skips _dcp_poweron(). */
	dcp_poweroff(&pdev);
	KUNIT_EXPECT_TRUE(test, host->dpms_powered_off);
	ctx.start_ret = -ETIMEDOUT;
	ctx.start_clear_internal_down = false;
	dcp_poweron(&pdev);
	KUNIT_EXPECT_EQ(test, ctx.start_calls, 4U);
	KUNIT_EXPECT_EQ(test, ctx.pipe_on_calls, 1U);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(host->crashed));
	KUNIT_EXPECT_TRUE(test, host->dpms_powered_off);

	/*
	 * Partial DPMS on failure after warm restart clears dpms_powered_off
	 * and skips _dcp_poweron().
	 */
	WRITE_ONCE(host->crashed, false);
	ctx.start_clear_internal_down = true;
	dcp_poweron(&pdev);
	KUNIT_EXPECT_EQ(test, ctx.start_calls, 5U);
	KUNIT_EXPECT_EQ(test, ctx.pipe_on_calls, 1U);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(host->crashed));
	KUNIT_EXPECT_FALSE(test, host->dpms_powered_off);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp_t6041_internal_down));

	dcp_t6041_desktop_dpms_cur = NULL;
#ifdef CONFIG_SUSPEND
	pm_suspend_target_state = saved_pm;
#endif
	system_state = saved_sys;
	WRITE_ONCE(dcp_sleep_host_stop, saved_stop);
	WRITE_ONCE(dcp_t6041_host, saved_host);
	WRITE_ONCE(dcp_t6041_down, saved_down);
	dcp_t6041_words = saved_words;
	WRITE_ONCE(dcp_t6041_internal_down, saved_int_down);
	dcp_t6041_internal_words = saved_int_words;
	dcp_t6041_s2idle_down = saved_s2idle;
}

/*
 * Verify T604x host-stop external DCP relinking and pipe-off helpers:
 * - dcp_ext_relinks() follows relink_ext on T6040 and DT chain->dcp phandles on T6041.
 * - dcp_ext_chain() maps DT phandles on T6041 and peer_endpoint 1..4 on T6040.
 * - dcp_external_pipe_off() applies to both desktop-26.6 and v27 desktop-external DCPs.
 */
static void dcp_t6041_ext_relink_policy(struct kunit *test)
{
	struct apple_dcp *host = kunit_kzalloc(test, sizeof(*host), GFP_KERNEL);
	struct apple_dcp *ext = kunit_kzalloc(test, sizeof(*ext), GFP_KERNEL);
	struct dcp_desktop_state *desktop = kunit_kzalloc(test, sizeof(*desktop), GFP_KERNEL);
	struct device_node ext_node = { .phandle = 0x101 };
	struct device ext_dev = { .of_node = &ext_node };
	struct platform_device pdev = {};
	struct dcp_t6041_chain chains[] = {
		{ .name = "ext3", .dcp = 0x104 },
		{ .name = "ext2", .dcp = 0x103 },
		{ .name = "ext1", .dcp = 0x102 },
		{ .name = "ext0", .dcp = 0x101 },
		{ .name = "main", .is_main = true },
	};
	struct apple_dcp *saved_host = dcp_t6041_host;

	KUNIT_ASSERT_NOT_NULL(test, host);
	KUNIT_ASSERT_NOT_NULL(test, ext);
	KUNIT_ASSERT_NOT_NULL(test, desktop);

	ext->dev = &ext_dev;
	ext->desktop = desktop;
	host->t6041_power.chains = chains;
	host->t6041_power.num_chains = ARRAY_SIZE(chains);
	WRITE_ONCE(dcp_t6041_host, host);

	/* T6041 (!relink_ext): external relinking is driven by chain->dcp phandles. */
	KUNIT_EXPECT_FALSE(test, dcp_ext_relinks(host));
	KUNIT_EXPECT_TRUE(test, dcp_ext_relinks(ext));
	KUNIT_EXPECT_PTR_EQ(test, dcp_ext_chain(host, ext), &chains[3]);
	ext->hw.external_processor = true;
	ext->desktop_external = true;
	ext->fw_compat = DCP_FIRMWARE_V_27_0;
	KUNIT_EXPECT_FALSE(test, dcp_t6041_ext_idle_supported(ext));
	ext->v27_methods = iomfb_v27_methods("27.2.0");
	KUNIT_EXPECT_TRUE(test, dcp_t6041_ext_idle_supported(ext));
	chains[3].fabric = (void __iomem *)1;
	KUNIT_EXPECT_FALSE(test, dcp_t6041_ext_idle_supported(ext));
	chains[3].fabric = NULL;
	ext_node.phandle = 0x104;
	KUNIT_EXPECT_PTR_EQ(test, dcp_ext_chain(host, ext), &chains[0]);
	ext_node.phandle = 0x999;
	KUNIT_EXPECT_FALSE(test, dcp_t6041_ext_idle_supported(ext));
	KUNIT_EXPECT_FALSE(test, dcp_ext_relinks(ext));
	KUNIT_EXPECT_PTR_EQ(test, dcp_ext_chain(host, ext), NULL);

	/* T6040 (relink_ext): maps peer_endpoint 1..4 to ext0..ext3 and skips 0/out-of-range. */
	host->t6041_power.relink_ext = true;
	KUNIT_EXPECT_TRUE(test, dcp_ext_relinks(host));
	KUNIT_EXPECT_TRUE(test, dcp_ext_relinks(ext));

	ext->peer_endpoint = 0;
	KUNIT_EXPECT_PTR_EQ(test, dcp_ext_chain(host, ext), NULL);
	ext->peer_endpoint = 1;
	KUNIT_EXPECT_FALSE(test, dcp_t6041_ext_idle_supported(ext));
	KUNIT_EXPECT_PTR_EQ(test, dcp_ext_chain(host, ext), &chains[3]);
	ext->peer_endpoint = 2;
	KUNIT_EXPECT_PTR_EQ(test, dcp_ext_chain(host, ext), &chains[2]);
	ext->peer_endpoint = 3;
	KUNIT_EXPECT_PTR_EQ(test, dcp_ext_chain(host, ext), &chains[1]);
	ext->peer_endpoint = 4;
	KUNIT_EXPECT_PTR_EQ(test, dcp_ext_chain(host, ext), &chains[0]);
	ext->peer_endpoint = 5;
	KUNIT_EXPECT_PTR_EQ(test, dcp_ext_chain(host, ext), NULL);

	platform_set_drvdata(&pdev, ext);
	desktop->ext_pipe_off = true;
	ext->fw_compat = DCP_FIRMWARE_V_26_6_DESKTOP;
	KUNIT_EXPECT_TRUE(test, dcp_external_pipe_off(&pdev));
	ext->main_display = true;
	KUNIT_EXPECT_FALSE(test, dcp_external_pipe_off(&pdev));
	ext->main_display = false;
	ext->fw_compat = DCP_FIRMWARE_V_27_0;
	ext->ext272_pipe_off = true;
	ext->desktop_external = false;
	KUNIT_EXPECT_FALSE(test, dcp_external_pipe_off(&pdev));
	ext->desktop_external = true;
	KUNIT_EXPECT_TRUE(test, dcp_external_pipe_off(&pdev));
	ext->ext272_pipe_off = false;
	KUNIT_EXPECT_FALSE(test, dcp_external_pipe_off(&pdev));

	WRITE_ONCE(dcp_t6041_host, saved_host);
}

static void dcp_t6041_opaque_x_noop_find_darts(struct apple_dcp *dcp)
{
}

/*
 * Restarting T6041's internal DCP wipes the firmware's opaque-X property (0x4f):
 * dcp_t6041_start_internal_hw() must reset opaque_x_state back to WAITING on a
 * firmware 27.2 panel so the next completed present re-sends it, while leaving
 * non-panel and non-v27 pipes untouched.
 */
static void dcp_t6041_start_internal_hw_resets_opaque_x(struct kunit *test)
{
	struct apple_dcp *host = kunit_kzalloc(test, sizeof(*host), GFP_KERNEL);
	struct dcp_panel_identity *panel =
		kunit_kzalloc(test, sizeof(*panel), GFP_KERNEL);
	struct device dev = {};
	const struct dcp_method_entry *methods = iomfb_v27_methods("27.2.0");
	u32 rsys = 0xf0, rfe = 0xf0, rcpu = 0xf0, gapf = 0, pg_a = 0, pg_b = 0;
	u32 pmc_reg = 0;
	void __iomem *domains[3] = {
		(void __iomem *)&rsys,
		(void __iomem *)&rfe,
		(void __iomem *)&rcpu,
	};
	struct dcp_t6041_chain main_chain = {
		.name = "disp0",
		.is_main = true,
		.gapf = (void __iomem *)&gapf,
		.pg_a = (void __iomem *)&pg_a,
		.pg_b = (void __iomem *)&pg_b,
		.domains = domains,
		.num_domains = ARRAY_SIZE(domains),
	};
	bool saved_int_down = dcp_t6041_internal_down;
	bool saved_int_words = dcp_t6041_internal_words;

	KUNIT_ASSERT_NOT_NULL(test, host);
	KUNIT_ASSERT_NOT_NULL(test, panel);
	KUNIT_ASSERT_NOT_NULL(test, methods);

	iomfb_queue_init(host);
	host->dev = &dev;
	host->rtk = (struct apple_rtkit *)0x1;
	host->sleep_host_stop = true;
	host->pmc_up = true;
	host->t6041_power.main_chain = &main_chain;
	host->t6041_power.pmc_dcp = (void __iomem *)&pmc_reg;
	host->fw_compat = DCP_FIRMWARE_V_27_0;
	host->hw.iomfb_method_profile = DCP_IOMFB_METHODS_DEFAULT;
	host->v27_methods = methods;
	host->xrgb_x_alpha = true;
	host->panel_identity = panel;

	kunit_activate_static_stub(test, dcp_s2r_find_darts,
				   dcp_t6041_opaque_x_noop_find_darts);

	/* Firmware 27.2 panel: restart clears READY back to WAITING. */
	KUNIT_ASSERT_EQ(test, iomfb_v27_opaque_x_id(host), 0x4fU);
	atomic_set(&host->iomfb.opaque_x_state, IOMFB_OPAQUE_X_READY);
	KUNIT_EXPECT_EQ(test, dcp_t6041_start_internal_hw(host, true), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&host->iomfb.opaque_x_state),
			IOMFB_OPAQUE_X_WAITING);

	/* Without a panel identity: state is left untouched. */
	host->panel_identity = NULL;
	atomic_set(&host->iomfb.opaque_x_state, IOMFB_OPAQUE_X_READY);
	KUNIT_EXPECT_EQ(test, dcp_t6041_start_internal_hw(host, true), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&host->iomfb.opaque_x_state),
			IOMFB_OPAQUE_X_READY);

	/* Non-firmware-27 panel: state is left untouched. */
	host->panel_identity = panel;
	host->fw_compat = DCP_FIRMWARE_V_26_6_DESKTOP;
	atomic_set(&host->iomfb.opaque_x_state, IOMFB_OPAQUE_X_READY);
	KUNIT_EXPECT_EQ(test, dcp_t6041_start_internal_hw(host, true), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&host->iomfb.opaque_x_state),
			IOMFB_OPAQUE_X_READY);

	WRITE_ONCE(dcp_t6041_internal_down, saved_int_down);
	dcp_t6041_internal_words = saved_int_words;
}

/*
 * Runtime idle gating of the DP2HDMI converter rail requires the fixed HDMI
 * PHY to be off, no active Type-C route on the pipe, HPD definitively low,
 * and a working wake interrupt.
 */
static void dcp_t6041_dp2hdmi_idle_guards(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	void *sentinel = dcp;

	KUNIT_ASSERT_NOT_NULL(test, dcp);

	/* Missing fixed HDMI prerequisites. */
	KUNIT_EXPECT_FALSE(test, dcp_t6041_dp2hdmi_can_idle_off(dcp, 0));

	dcp->desktop_external = true;
	dcp->fixed_phy = sentinel;
	dcp->hdmi_hpd = sentinel;
	dcp->hdmi_hpd_irq = 1;
	dcp->dp2hdmi_pwren = sentinel;

	/* Never drop the converter rail while the fixed DP PHY is still powered. */
	KUNIT_EXPECT_FALSE(test, dcp_t6041_dp2hdmi_can_idle_off(dcp, 0));

	dcp->fixed_phy_off = true;

	/* Never drop when HPD is high (plugged) or unreadable (negative error). */
	KUNIT_EXPECT_FALSE(test, dcp_t6041_dp2hdmi_can_idle_off(dcp, 1));
	KUNIT_EXPECT_FALSE(test, dcp_t6041_dp2hdmi_can_idle_off(dcp, -EIO));

	/* Never drop if the pipe has been lent to a Type-C route. */
	dcp->active_typec_route = sentinel;
	KUNIT_EXPECT_FALSE(test, dcp_t6041_dp2hdmi_can_idle_off(dcp, 0));
	dcp->active_typec_route = NULL;

	/* All preconditions satisfied with HPD low. */
	KUNIT_EXPECT_TRUE(test, dcp_t6041_dp2hdmi_can_idle_off(dcp, 0));
	dcp->hdmi_hpd_irq = 0;
	KUNIT_EXPECT_FALSE(test, dcp_t6041_dp2hdmi_can_idle_off(dcp, 0));
}

static void dcp_t6041_ext_idle_refusal(struct kunit *test)
{
	u32 run = APPLE_DCP_COPROC_CPU_CONTROL_RUN;
	int refused = APPLE_RTKIT_IDLE_RETAINED;

	KUNIT_EXPECT_TRUE(test, dcp_t6041_ext_idle_can_undo(refused, run, false));
	KUNIT_EXPECT_FALSE(test, dcp_t6041_ext_idle_can_undo(refused, 0, false));
	KUNIT_EXPECT_FALSE(test, dcp_t6041_ext_idle_can_undo(refused, run, true));
	KUNIT_EXPECT_FALSE(test, dcp_t6041_ext_idle_can_undo(-ETIMEDOUT, run, false));
	KUNIT_EXPECT_FALSE(test, dcp_t6041_ext_idle_can_undo(-ETIME, run, false));
	KUNIT_EXPECT_FALSE(test, dcp_t6041_ext_idle_can_undo(-EINVAL, run, false));
	KUNIT_EXPECT_FALSE(test, dcp_t6041_ext_idle_can_undo(-EIO, run, false));
}

static void dcp_t6041_ext_idle_host_stop(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	struct device dev = {};

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dev_set_drvdata(&dev, dcp);
	mutex_init(&dcp->ext_idle_lock);
	INIT_DELAYED_WORK(&dcp->ext_idle_wq, dcp_ext_idle_off_work);
	dcp->ext_idle_initialized = true;
	dcp->ext_idle_armed = true;
	KUNIT_EXPECT_EQ(test, dcp_t6041_ext_idle_prepare_one(&dev, NULL), 0);
	KUNIT_EXPECT_TRUE(test, dcp->ext_idle_armed);

	dcp->t6041_ext_idle = true;
	KUNIT_EXPECT_EQ(test, dcp_t6041_ext_idle_prepare_one(&dev, NULL), 0);
	KUNIT_EXPECT_FALSE(test, dcp->ext_idle_armed);

	/* Unlike an independently managed pipe, a failed pipe cannot stay dark. */
	dcp->ext_idle_state = DCP_EXT_IDLE_FAILED;
	dcp->ext_idle_power = DCP_EXT_POWER_OFF;
	dcp->ext_idle_domains_off = true;
	dcp->ext_idle_err = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, dcp_t6041_ext_idle_prepare_one(&dev, NULL), -ETIMEDOUT);
	dcp->ext_idle_err = 0;
	KUNIT_EXPECT_EQ(test, dcp_t6041_ext_idle_prepare_one(&dev, NULL), -EIO);
	dcp->ext_idle_power = DCP_EXT_POWER_UNCERTAIN;
	KUNIT_EXPECT_EQ(test, dcp_t6041_ext_idle_prepare_one(&dev, NULL), -EIO);
}

static struct kunit_case dcp_t6041_wake_cases[] = {
	KUNIT_CASE(dcp_t6041_dp2hdmi_idle_guards),
	KUNIT_CASE(dcp_t6041_ext_idle_refusal),
	KUNIT_CASE(dcp_t6041_ext_idle_host_stop),
	KUNIT_CASE(dcp_t6041_wake_shown_swap),
	KUNIT_CASE(dcp_t6041_s2idle_guards),
	KUNIT_CASE(dcp_t6041_dpms_policy),
	KUNIT_CASE(dcp_t6041_v26_6_desktop_dpms),
	KUNIT_CASE(dcp_t6041_ext_relink_policy),
	KUNIT_CASE(dcp_t6041_start_internal_hw_resets_opaque_x),
	{}
};

static struct kunit_suite dcp_t6041_wake_suite = {
	.name = "apple-dcp-t6041-wake",
	.test_cases = dcp_t6041_wake_cases,
};
kunit_test_suite(dcp_t6041_wake_suite);
