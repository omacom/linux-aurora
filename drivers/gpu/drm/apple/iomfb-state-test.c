// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <kunit/test.h>
#include <linux/module.h>

#include "iomfb-state.h"
#include "iomfb_plane.h"

static void dcp_mode_success_test(struct kunit *test)
{
	struct dcp_mode_state state = { };
	bool connected = true;

	spin_lock_init(&state.lock);
	dcp_mode_begin(&state);
	KUNIT_EXPECT_FALSE(test, state.valid);
	KUNIT_EXPECT_EQ(test, dcp_mode_finish(&state, true, &connected), 0U);
	KUNIT_EXPECT_TRUE(test, state.valid);
	KUNIT_EXPECT_FALSE(test, state.changing);
}

static void dcp_mode_failure_test(struct kunit *test)
{
	struct dcp_mode_state state = { .valid = true };
	bool connected = true;

	spin_lock_init(&state.lock);
	dcp_mode_begin(&state);
	dcp_mode_finish(&state, false, &connected);
	KUNIT_EXPECT_FALSE(test, state.valid);
	KUNIT_EXPECT_FALSE(test, state.changing);
}

static void dcp_mode_deferred_disconnect_test(struct kunit *test)
{
	struct dcp_mode_state state = { };
	bool connected = true;

	spin_lock_init(&state.lock);
	dcp_mode_begin(&state);
	KUNIT_EXPECT_EQ(test, dcp_mode_hotplug(&state, false, &connected), 0U);
	KUNIT_EXPECT_TRUE(test, connected);
	KUNIT_EXPECT_EQ(test, dcp_mode_finish(&state, true, &connected),
			(unsigned int)(DCP_HOTPLUG_VBLANK | DCP_HOTPLUG_NOTIFY));
	KUNIT_EXPECT_FALSE(test, connected);
	KUNIT_EXPECT_FALSE(test, state.valid);
	KUNIT_EXPECT_FALSE(test, state.hotplug_pending);
}

static void dcp_mode_deferred_connect_test(struct kunit *test)
{
	struct dcp_mode_state state = { };
	bool connected = false;

	spin_lock_init(&state.lock);
	dcp_mode_begin(&state);
	dcp_mode_hotplug(&state, true, &connected);
	KUNIT_EXPECT_EQ(test, dcp_mode_finish(&state, true, &connected),
			(unsigned int)DCP_HOTPLUG_NOTIFY);
	KUNIT_EXPECT_TRUE(test, connected);
	KUNIT_EXPECT_FALSE(test, state.valid);
	/* A recovery modeset without another link change can now succeed. */
	dcp_mode_begin(&state);
	dcp_mode_finish(&state, true, &connected);
	KUNIT_EXPECT_TRUE(test, state.valid);
}

static void dcp_mode_transient_disconnect_test(struct kunit *test)
{
	struct dcp_mode_state state = { };
	bool connected = true;

	spin_lock_init(&state.lock);
	dcp_mode_begin(&state);
	dcp_mode_hotplug(&state, false, &connected);
	dcp_mode_hotplug(&state, true, &connected);
	KUNIT_EXPECT_EQ(test, dcp_mode_finish(&state, true, &connected),
			(unsigned int)DCP_HOTPLUG_NOTIFY);
	KUNIT_EXPECT_TRUE(test, connected);
	KUNIT_EXPECT_FALSE(test, state.valid);
}

static void dcp_mode_invalidation_order_test(struct kunit *test)
{
	struct dcp_mode_state state = { };
	bool connected = true;

	spin_lock_init(&state.lock);
	/* Invalidation just before completion must win. */
	dcp_mode_begin(&state);
	dcp_mode_invalidate(&state);
	dcp_mode_finish(&state, true, &connected);
	KUNIT_EXPECT_FALSE(test, state.valid);
	/* So must invalidation just after completion. */
	dcp_mode_begin(&state);
	dcp_mode_finish(&state, true, &connected);
	dcp_mode_invalidate(&state);
	KUNIT_EXPECT_FALSE(test, state.valid);
}

static void dcp_mode_disconnected_test(struct kunit *test)
{
	struct dcp_mode_state state = { };
	bool connected = false;

	spin_lock_init(&state.lock);
	dcp_mode_begin(&state);
	dcp_mode_finish(&state, true, &connected);
	KUNIT_EXPECT_FALSE(test, state.valid);
}

/* A withdrawn mode keeps the connector connected and flushes vblanks once. */
static void dcp_mode_withdraw_idle_test(struct kunit *test)
{
	struct dcp_mode_state state = { .valid = true };
	bool connected = true;

	spin_lock_init(&state.lock);
	KUNIT_EXPECT_EQ(test, dcp_mode_withdraw(&state), (unsigned int)DCP_HOTPLUG_VBLANK);
	KUNIT_EXPECT_TRUE(test, connected);
	KUNIT_EXPECT_FALSE(test, state.valid);
	/* Described again: no state change, so no notification from here. */
	KUNIT_EXPECT_EQ(test, dcp_mode_hotplug(&state, true, &connected), 0U);
	KUNIT_EXPECT_TRUE(test, connected);
	KUNIT_EXPECT_FALSE(test, state.valid);
	/* Not described again: the disconnect notifies once. */
	KUNIT_EXPECT_EQ(test, dcp_mode_hotplug(&state, false, &connected),
			(unsigned int)(DCP_HOTPLUG_VBLANK | DCP_HOTPLUG_NOTIFY));
	KUNIT_EXPECT_FALSE(test, connected);
	KUNIT_EXPECT_EQ(test, dcp_mode_hotplug(&state, false, &connected),
			(unsigned int)DCP_HOTPLUG_VBLANK);
}

/* During a modeset the withdrawal is deferred: one notification, mode invalid. */
static void dcp_mode_withdraw_modeset_test(struct kunit *test)
{
	struct dcp_mode_state state = { };
	bool connected = true;

	spin_lock_init(&state.lock);
	dcp_mode_begin(&state);
	KUNIT_EXPECT_EQ(test, dcp_mode_withdraw(&state), 0U);
	KUNIT_EXPECT_EQ(test, dcp_mode_finish(&state, true, &connected),
			(unsigned int)DCP_HOTPLUG_NOTIFY);
	KUNIT_EXPECT_TRUE(test, connected);
	KUNIT_EXPECT_FALSE(test, state.valid);
	/* The replay that notification asks for can then succeed. */
	dcp_mode_begin(&state);
	KUNIT_EXPECT_EQ(test, dcp_mode_finish(&state, true, &connected), 0U);
	KUNIT_EXPECT_TRUE(test, state.valid);
}

/*
 * J473 (T8112) external pipe: 360 MHz provider clock. 2560x1440 at 165 Hz
 * (666.46 MHz pixel clock) fits; 180 Hz (727.05 MHz) and 240 Hz (969.4 MHz)
 * do not. With the PMP acknowledged, or without a provider clock, nothing is
 * limited.
 */
static void dcp_panel_sdr_colorspace_test(struct kunit *test)
{
	/* firmware 27 internal panel: sRGB primaries, as macOS tags its SDR desktop */
	KUNIT_EXPECT_EQ(test, dcp_panel_sdr_colorspace(true, true, false, DCP_COLORSPACE_UNSPECIFIED),
			DCP_COLORSPACE_BT709);
	KUNIT_EXPECT_EQ(test, dcp_panel_sdr_colorspace(true, true, false, DCP_COLORSPACE_P3_D65),
			DCP_COLORSPACE_BT709);
	KUNIT_EXPECT_EQ(test, dcp_panel_sdr_colorspace(true, true, false, DCP_COLORSPACE_BT2020),
			DCP_COLORSPACE_BT2020);
	KUNIT_EXPECT_EQ(test, dcp_panel_sdr_colorspace(true, true, true, DCP_COLORSPACE_BT601),
			DCP_COLORSPACE_BT601);
	/* older firmware: the panel's own primaries, unchanged behaviour */
	KUNIT_EXPECT_EQ(test, dcp_panel_sdr_colorspace(true, false, false, DCP_COLORSPACE_UNSPECIFIED),
			DCP_COLORSPACE_P3_D65);
	KUNIT_EXPECT_EQ(test, dcp_panel_sdr_colorspace(true, false, false, DCP_COLORSPACE_BT709),
			DCP_COLORSPACE_BT709);
	/* external displays keep their tag */
	KUNIT_EXPECT_EQ(test, dcp_panel_sdr_colorspace(false, true, false, DCP_COLORSPACE_UNSPECIFIED),
			DCP_COLORSPACE_UNSPECIFIED);
}

static void dcp_h17p_ext_sdr_colorspace_test(struct kunit *test)
{
	/* H17P external SDR RGB (26.6.2 and 27.2): untag P3-D65 to sRGB */
	KUNIT_EXPECT_EQ(test,
			dcp_h17p_ext_sdr_colorspace(true, false, DCP_COLORSPACE_P3_D65, false),
			DCP_COLORSPACE_UNSPECIFIED);
	/* Explicit DCI-P3 D65 output colorimetry keeps P3-D65 */
	KUNIT_EXPECT_EQ(test,
			dcp_h17p_ext_sdr_colorspace(true, false, DCP_COLORSPACE_P3_D65, true),
			DCP_COLORSPACE_P3_D65);
	/* HDR BT.2020 and YUV surfaces stay unchanged */
	KUNIT_EXPECT_EQ(test,
			dcp_h17p_ext_sdr_colorspace(true, false, DCP_COLORSPACE_BT2020, false),
			DCP_COLORSPACE_BT2020);
	KUNIT_EXPECT_EQ(test,
			dcp_h17p_ext_sdr_colorspace(true, true, DCP_COLORSPACE_P3_D65, false),
			DCP_COLORSPACE_P3_D65);
	/* Non-H17P external and internal profiles stay unchanged */
	KUNIT_EXPECT_EQ(test,
			dcp_h17p_ext_sdr_colorspace(false, false, DCP_COLORSPACE_P3_D65, false),
			DCP_COLORSPACE_P3_D65);
}

static void dcp_provider_clock_limits_test(struct kunit *test)
{
	const unsigned long provider = 360000000;

	KUNIT_EXPECT_FALSE(test, dcp_provider_clock_limits(666460, provider, false));
	KUNIT_EXPECT_FALSE(test, dcp_provider_clock_limits(720000, provider, false));
	KUNIT_EXPECT_TRUE(test, dcp_provider_clock_limits(720001, provider, false));
	KUNIT_EXPECT_TRUE(test, dcp_provider_clock_limits(727050, provider, false));
	KUNIT_EXPECT_TRUE(test, dcp_provider_clock_limits(969400, provider, false));
	KUNIT_EXPECT_FALSE(test, dcp_provider_clock_limits(969400, provider, true));
	KUNIT_EXPECT_FALSE(test, dcp_provider_clock_limits(969400, 0, false));
}

static struct kunit_case dcp_mode_cases[] = {
	KUNIT_CASE(dcp_provider_clock_limits_test),
	KUNIT_CASE(dcp_panel_sdr_colorspace_test),
	KUNIT_CASE(dcp_h17p_ext_sdr_colorspace_test),
	KUNIT_CASE(dcp_mode_success_test),
	KUNIT_CASE(dcp_mode_failure_test),
	KUNIT_CASE(dcp_mode_deferred_disconnect_test),
	KUNIT_CASE(dcp_mode_deferred_connect_test),
	KUNIT_CASE(dcp_mode_transient_disconnect_test),
	KUNIT_CASE(dcp_mode_invalidation_order_test),
	KUNIT_CASE(dcp_mode_disconnected_test),
	KUNIT_CASE(dcp_mode_withdraw_idle_test),
	KUNIT_CASE(dcp_mode_withdraw_modeset_test),
	{ }
};

static struct kunit_suite dcp_mode_suite = {
	.name = "apple-iomfb-mode-state",
	.test_cases = dcp_mode_cases,
};

kunit_test_suite(dcp_mode_suite);
MODULE_DESCRIPTION("KUnit tests for the Apple DCP mode and connection state");
MODULE_LICENSE("Dual MIT/GPL");
